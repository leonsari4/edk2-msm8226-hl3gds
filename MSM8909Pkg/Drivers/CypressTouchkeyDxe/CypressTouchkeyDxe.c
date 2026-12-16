/** @file
  Cypress capacitive touch keys (Menu, Back) of the Samsung SM-N7502
  (Galaxy Note 3 Neo Duos, hl3gds).

  Hardware, from the stock device tree (i2c@20/cypress_touchkey@20, the same
  in all three SM-N7502 device trees of the stock boot image):
    I2C address 0x20 on a GPIO bus (i2c-gpio): SDA = GPIO 90, SCL = GPIO 56
    interrupt = GPIO 24, reset = GPIO 36 (cypress,twotouch_rst)
    chip supply = PM8226 GPIO 2 (cypress,touchkey_i2cldo-gpio)
    key lights  = PM8226 MPP 6  (cypress,touchkey_vddldo-gpio)
  Protocol, from Samsung's driver of the hl3gds kernel
  (drivers/input/keyboard/cypress_touchkey_fresco/cypress-touchkey.c):
    every access is an SMBus block transfer at register 0x00
    read 3 bytes:  [0] key data, [1] firmware version, [2] module version
    firmware >= 0x07: [0] bit 0 = Menu, bit 1 = Back (keys down now)
    older firmware:   [0] bits 2:0 = key (1 Menu, 2 Back), bit 3 = released
    write 0x10:    key lights on
  Power-up as the stock driver: interrupt line driven high, then input;
  supply on; 50 ms; read the versions; key lights on.

  Produces TOUCHKEY_STATE_PROTOCOL, read by KeypadDeviceImplLib
  (Menu = Tab, Back = Escape).

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/

#include <PiDxe.h>
#include <Library/LKEnvLib.h>
#include <Library/BaseMemoryLib.h>
#include <Library/DebugLib.h>
#include <Library/FrameBufferSerialPortLib.h>
#include <Library/TimerLib.h>
#include <Library/UefiBootServicesTableLib.h>
#include <Library/QcomGpioTlmmLib.h>
#include <Library/QcomPm8x41Lib.h>
#include <Library/GpioI2cLib.h>
#include <Protocol/TouchKeyState.h>

#define TK_I2C_ADDR         0x20
#define TK_GPIO_SDA         90
#define TK_GPIO_SCL         56
#define TK_GPIO_IRQ         24
#define TK_GPIO_RST         36

#define TK_REG              0x00
#define TK_CMD_LED_ON       0x10
#define TK_FW_KEY_BITMASK   0x07   /* firmware from 0x07 on: key bitmask */
#define TK_BIT_RELEASED     0x08
#define TK_BIT_KEYCODE      0x07

/* PM8226 (SPMI slave 0) GPIO 2 and MPP 6, qpnp-pin register layout */
#define PM_GPIO2            0xC100
#define PM_MPP6             0xA500
#define PM_REG_STATUS1      0x08
#define PM_REG_TYPE         0x04
#define PM_REG_MODE_CTL     0x40
#define PM_REG_DIG_VIN      0x41
#define PM_REG_DIG_PULL     0x42
#define PM_REG_DIG_OUT      0x45
#define PM_REG_EN_CTL       0x46

#define PM_TYPE_GPIO        0x10
#define PM_TYPE_MPP         0x11
#define PM_MODE_DIG_OUT     (1 << 4)
#define PM_SRC_CONSTANT     (0 << 1)
#define PM_SRC_FUNC1        (2 << 1)   /* qcom,src-sel = <2> of the stock DT */
#define PM_OUT_HIGH         0x01       /* "invert" bit: constant source -> 1 */
#define PM_VIN_3            3          /* qcom,vin-sel = <3> */
#define PM_PULL_NONE        5          /* qcom,pull = <5> */
#define PM_OUT_CMOS_STRONG  0x03       /* output-type CMOS, out-strength high */
#define PM_MASTER_EN        0x80

#define POLL_100NS          (30 * 10000)   /* 30 ms */
#define LOG_CHANGES         4

STATIC GPIO_I2C_BUS  mBus = { TK_GPIO_SDA, TK_GPIO_SCL, 5, TRUE };

STATIC EFI_EVENT                mPollEvent;
STATIC UINT8                    mFwVersion;
STATIC UINT8                    mLastData = 0xFF;
STATIC UINTN                    mLoggedChanges;
STATIC UINT32                   mKeysDown;
STATIC UINT32                   mKeysLatched;
STATIC TOUCHKEY_STATE_PROTOCOL  mTouchKeyState;

STATIC
UINT8
PmRead (
  IN UINT32  Address
  )
{
  return gPm8x41->pm8x41_reg_read (Address);
}

STATIC
VOID
PmWrite (
  IN UINT32  Address,
  IN UINT8   Value
  )
{
  gPm8x41->pm8x41_reg_write (Address, Value);
}

/* Chip supply: PM8226 GPIO 2 as a push-pull output at VIN 3. */
STATIC
VOID
TkSupply (
  IN BOOLEAN  On,
  IN UINT8    Source
  )
{
  PmWrite (PM_GPIO2 + PM_REG_DIG_VIN,  PM_VIN_3);
  PmWrite (PM_GPIO2 + PM_REG_DIG_PULL, PM_PULL_NONE);
  PmWrite (PM_GPIO2 + PM_REG_DIG_OUT,  PM_OUT_CMOS_STRONG);
  PmWrite (PM_GPIO2 + PM_REG_MODE_CTL,
           (UINT8)(PM_MODE_DIG_OUT | Source | (On ? PM_OUT_HIGH : 0)));
  PmWrite (PM_GPIO2 + PM_REG_EN_CTL,   PM_MASTER_EN);
}

/* Key lights: PM8226 MPP 6 as a digital output at VIN 3. */
STATIC
VOID
TkLights (
  IN BOOLEAN  On
  )
{
  PmWrite (PM_MPP6 + PM_REG_DIG_VIN,  PM_VIN_3);
  PmWrite (PM_MPP6 + PM_REG_MODE_CTL,
           (UINT8)(PM_MODE_DIG_OUT | PM_SRC_CONSTANT | (On ? PM_OUT_HIGH : 0)));
  PmWrite (PM_MPP6 + PM_REG_EN_CTL,   PM_MASTER_EN);
}

/* Lines as the stock touchkey_init_hw(): everything quiet while unpowered. */
STATIC
VOID
TkPinsIdle (
  VOID
  )
{
  gGpioTlmm->SetFunction (TK_GPIO_IRQ, 0);
  gGpioTlmm->SetPull (TK_GPIO_IRQ, GPIO_PULL_NONE);
  gGpioTlmm->DirectionInput (TK_GPIO_IRQ);

  gGpioTlmm->SetFunction (TK_GPIO_RST, 0);
  gGpioTlmm->SetDriveStrength (TK_GPIO_RST, 2);
  gGpioTlmm->DirectionOutput (TK_GPIO_RST, 0);

  gGpioTlmm->SetFunction (TK_GPIO_SCL, 0);
  gGpioTlmm->SetFunction (TK_GPIO_SDA, 0);
  gGpioTlmm->SetPull (TK_GPIO_SCL, GPIO_PULL_DOWN);
  gGpioTlmm->SetPull (TK_GPIO_SDA, GPIO_PULL_DOWN);
  gGpioTlmm->DirectionInput (TK_GPIO_SCL);
  gGpioTlmm->DirectionInput (TK_GPIO_SDA);
}

/* Stock touchkey_power_on(1): interrupt line high, then input; supply on. */
STATIC
VOID
TkPowerOn (
  IN UINT8  Source
  )
{
  gGpioTlmm->SetDriveStrength (TK_GPIO_IRQ, 2);
  gGpioTlmm->DirectionOutput (TK_GPIO_IRQ, 1);
  gGpioTlmm->SetPull (TK_GPIO_IRQ, GPIO_PULL_NONE);
  gGpioTlmm->DirectionInput (TK_GPIO_IRQ);
  TkSupply (TRUE, Source);
}

STATIC
EFI_STATUS
TkRead (
  OUT UINT8  *Data,
  IN  UINTN  Length
  )
{
  UINT8  Reg = TK_REG;

  return GpioI2cTransfer (&mBus, TK_I2C_ADDR, &Reg, 1, Data, Length);
}

STATIC
EFI_STATUS
TkWrite (
  IN UINT8  Value
  )
{
  UINT8  Buf[2];

  Buf[0] = TK_REG;
  Buf[1] = Value;
  return GpioI2cTransfer (&mBus, TK_I2C_ADDR, Buf, sizeof (Buf), NULL, 0);
}

/*
 * Power cycle with the given supply source, then read the versions.
 * The stock driver waits 50 ms after power-on; allow up to ~170 ms.
 */
STATIC
EFI_STATUS
TkPowerUpAndProbe (
  IN  UINT8  Source,
  OUT UINT8  *Data
  )
{
  EFI_STATUS  Status = EFI_DEVICE_ERROR;
  UINTN       Try;

  TkSupply (FALSE, Source);
  TkPinsIdle ();
  MicroSecondDelay (20000);

  TkPowerOn (Source);
  MicroSecondDelay (50000);
  GpioI2cInit (&mBus);

  for (Try = 0; Try < 5; Try++) {
    SetMem (Data, 3, 0);
    Status = TkRead (Data, 3);
    if (!EFI_ERROR (Status)) {
      break;
    }
    MicroSecondDelay (30000);
  }

  return Status;
}

/* One line with the bus and supply state, then which addresses answer. */
STATIC
VOID
TkReportFailure (
  IN EFI_STATUS  Status
  )
{
  UINTN  Address;
  UINTN  Found = 0;

  DEBUG ((EFI_D_ERROR,
          "Touchkey: no answer at 0x%02x (%r): SDA %u SCL %u IRQ %u, PM GPIO2 type %02x mode %02x en %02x st %02x\n",
          TK_I2C_ADDR, Status,
          (UINT32)gGpioTlmm->Get (TK_GPIO_SDA), (UINT32)gGpioTlmm->Get (TK_GPIO_SCL),
          (UINT32)gGpioTlmm->Get (TK_GPIO_IRQ),
          PmRead (PM_GPIO2 + PM_REG_TYPE), PmRead (PM_GPIO2 + PM_REG_MODE_CTL),
          PmRead (PM_GPIO2 + PM_REG_EN_CTL), PmRead (PM_GPIO2 + PM_REG_STATUS1)));

  DEBUG ((EFI_D_ERROR, "Touchkey: I2C GPIO %u/%u scan:", TK_GPIO_SDA, TK_GPIO_SCL));
  for (Address = 0x08; Address < 0x78; Address++) {
    if (!EFI_ERROR (GpioI2cProbe (&mBus, (UINT8)Address))) {
      DEBUG ((EFI_D_ERROR, " %02x", (UINT32)Address));
      Found++;
    }
  }
  DEBUG ((EFI_D_ERROR, "%a\n", (Found != 0) ? "" : " nothing answers"));
  DEBUG ((EFI_D_ERROR, FBCON_STATUS_WARN (FBCON_ROW_TOUCHKEY) "Touch keys: no answer at %02x (%r), %u on the bus\n",
          TK_I2C_ADDR, Status, (UINT32)Found));
}

/* Decode key byte 0 into TOUCHKEY_MENU / TOUCHKEY_BACK bits. */
STATIC
UINT32
TkDecode (
  IN UINT8  Data
  )
{
  UINT8  Key;

  if (mFwVersion >= TK_FW_KEY_BITMASK) {
    return (UINT32)(Data & (TOUCHKEY_MENU | TOUCHKEY_BACK));
  }

  /* Older firmware reports the last key event: key code + released bit. */
  if ((Data & TK_BIT_RELEASED) != 0) {
    return 0;
  }
  Key = Data & TK_BIT_KEYCODE;
  if (Key == 1) {
    return TOUCHKEY_MENU;
  }
  if (Key == 2) {
    return TOUCHKEY_BACK;
  }
  return 0;
}

/*
 * The stock driver reads on the falling edge of the interrupt line.  A
 * timer cannot see a short pulse, so read every poll: the key byte of a
 * firmware >= 0x07 is the current level of both keys.
 */
STATIC
VOID
EFIAPI
TkPoll (
  IN EFI_EVENT  Event,
  IN VOID       *Context
  )
{
  UINT8   Data[3];
  UINT32  Keys;

  if (EFI_ERROR (TkRead (Data, sizeof (Data)))) {
    return;
  }

  if ((Data[0] != mLastData) && (mLoggedChanges < LOG_CHANGES)) {
    mLoggedChanges++;
    DEBUG ((EFI_D_ERROR, "Touchkey: key data %02x\n", Data[0]));
  }
  mLastData = Data[0];

  /* As the stock driver: with key-bitmask firmware, a key code above 3 is noise. */
  if ((mFwVersion >= TK_FW_KEY_BITMASK) && ((Data[0] & TK_BIT_KEYCODE) > 3)) {
    return;
  }

  Keys          = TkDecode (Data[0]);
  mKeysLatched |= Keys & ~mKeysDown;
  mKeysDown     = Keys;
}

STATIC
UINT32
EFIAPI
TouchKeyGetKeys (
  IN TOUCHKEY_STATE_PROTOCOL  *This
  )
{
  UINT32   Keys;
  EFI_TPL  OldTpl;

  /*
   * KeypadDxe calls this at TPL_NOTIFY, above TkPoll (TPL_CALLBACK); the
   * raise only matters for a caller at a lower level.  TPL_HIGH_LEVEL is
   * always a valid raise, whatever the caller's level.
   */
  OldTpl = gBS->RaiseTPL (TPL_HIGH_LEVEL);
  Keys         = mKeysDown | mKeysLatched;
  mKeysLatched = 0;
  gBS->RestoreTPL (OldTpl);

  return Keys;
}

EFI_STATUS
EFIAPI
CypressTouchkeyDxeInitialize (
  IN EFI_HANDLE        ImageHandle,
  IN EFI_SYSTEM_TABLE  *SystemTable
  )
{
  EFI_STATUS  Status;
  EFI_HANDLE  Handle = NULL;
  UINT8       Data[3];
  UINT8       GpioType = PmRead (PM_GPIO2 + PM_REG_TYPE);
  UINT8       MppType  = PmRead (PM_MPP6 + PM_REG_TYPE);
  CONST CHAR8 *Supply;

  /* Never write PMIC registers that are not the expected pin blocks. */
  if ((GpioType != PM_TYPE_GPIO) || (MppType != PM_TYPE_MPP)) {
    DEBUG ((EFI_D_ERROR, "Touchkey: PM8226 GPIO2/MPP6 type %02x/%02x, expected %02x/%02x; not touched\n",
            GpioType, MppType, PM_TYPE_GPIO, PM_TYPE_MPP));
    DEBUG ((EFI_D_ERROR, FBCON_STATUS_WARN (FBCON_ROW_TOUCHKEY) "Touch keys: off (PMIC pin types %02x/%02x unexpected)\n",
            GpioType, MppType));
    return EFI_UNSUPPORTED;
  }

  TkLights (FALSE);

  /* Constant-high supply first, then the stock configuration (source 2). */
  Supply = "constant";
  Status = TkPowerUpAndProbe (PM_SRC_CONSTANT, Data);
  if (EFI_ERROR (Status)) {
    Supply = "stock src 2";
    Status = TkPowerUpAndProbe (PM_SRC_FUNC1, Data);
  }
  if (EFI_ERROR (Status)) {
    TkReportFailure (Status);
    TkSupply (FALSE, PM_SRC_CONSTANT);
    TkPinsIdle ();
    return Status;
  }

  mFwVersion = Data[1];
  mLastData  = Data[0];

  TkLights (TRUE);
  if (!EFI_ERROR (TkWrite (TK_CMD_LED_ON))) {
    MicroSecondDelay (30000);
  }

  mTouchKeyState.GetKeys = TouchKeyGetKeys;

  Status = gBS->CreateEvent (EVT_TIMER | EVT_NOTIFY_SIGNAL, TPL_CALLBACK, TkPoll,
                             NULL, &mPollEvent);
  if (!EFI_ERROR (Status)) {
    Status = gBS->SetTimer (mPollEvent, TimerPeriodic, POLL_100NS);
  }
  if (!EFI_ERROR (Status)) {
    Status = gBS->InstallMultipleProtocolInterfaces (
                    &Handle,
                    &gTouchKeyStateProtocolGuid, &mTouchKeyState,
                    NULL
                    );
  }

  DEBUG ((EFI_D_ERROR, "Touchkey: Cypress fw %02x module %02x (supply %a): %a\n",
          Data[1], Data[2], Supply,
          EFI_ERROR (Status) ? "driver setup failed" : "Menu = Tab, Back = Esc"));
  if (EFI_ERROR (Status)) {
    DEBUG ((EFI_D_ERROR, FBCON_STATUS_WARN (FBCON_ROW_TOUCHKEY) "Touch keys: found (fw %02x), setup failed: %r\n",
            Data[1], Status));
  } else {
    DEBUG ((EFI_D_ERROR, FBCON_STATUS_ONLY (FBCON_ROW_TOUCHKEY) "Touch keys: OK (fw %02x); Menu = Tab, Back = Esc\n",
            Data[1]));
  }
  return Status;
}
