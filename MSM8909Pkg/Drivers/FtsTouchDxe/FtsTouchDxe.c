/** @file
  STMicroelectronics FingerTip (FTS) touchscreen of the Samsung SM-N7502
  (Galaxy Note 3 Neo Duos, hl3gds).

  Hardware, from the stock device tree (fts_touch@49 on i2c@f9927000):
    I2C address 0x49 on BLSP1 QUP5, SDA = GPIO 18, SCL = GPIO 19
    (driven here as a bit-banged bus, see GpioI2cLib), interrupt = GPIO 17
    (low while events are waiting), power = GPIO 31 (fts,vdd_en-gpio).
  Protocol, from Samsung's driver drivers/input/touchscreen/fts_ts.c of the
  hl3gds kernel (cat12300000/android_kernel_samsung_hl3gds):
    chip id        write B6 00 07, read 5 bytes: [1] = 0x39, [2] = 0x80
    system reset   write B6 00 23 01, then read 0x85 until event 0x10
    start          0x91 sleep out, 0x93 sense on, 0xA2 calibrate,
                   0xA1 flush, B6 00 1C 41 interrupt enable
    events         write B6 00 45, read 2 bytes: count = value >> 10;
                   then 0x86 reads count * 8 bytes
    touch event    byte 0: low nibble 3 enter / 4 leave / 5 motion,
                   high nibble finger id; x = b1 | (b2 & 0x0F) << 8,
                   y = b2 >> 4 | b3 << 4 (0..720 x 0..1280, panel pixels)

  Produces EFI_ABSOLUTE_POINTER_PROTOCOL and TOUCH_STATE_PROTOCOL (read by
  TouchKeyboardDxe: on-screen keyboard, tap = Enter during boot).

  The result is shown in the pinned "Touch" status row of the screen log;
  after that, every touch updates the row (count and position), so a photo
  shows at once whether the touchscreen works.

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/

#include <PiDxe.h>
#include <Library/LKEnvLib.h>
#include <Library/BaseMemoryLib.h>
#include <Library/DebugLib.h>
#include <Library/FrameBufferSerialPortLib.h>
#include <Library/MemoryAllocationLib.h>
#include <Library/TimerLib.h>
#include <Library/UefiBootServicesTableLib.h>
#include <Library/QcomGpioTlmmLib.h>
#include <Library/GpioI2cLib.h>
#include <Protocol/AbsolutePointer.h>
#include <Protocol/TouchState.h>

#define FTS_I2C_ADDR          0x49
#define FTS_GPIO_SDA          18
#define FTS_GPIO_SCL          19
#define FTS_GPIO_IRQ          17
#define FTS_GPIO_VDD_EN       31

#define FTS_MAX_X             720
#define FTS_MAX_Y             1280

#define FTS_ID0               0x39
#define FTS_ID1               0x80

#define FTS_EVENT_SIZE        8
#define FTS_FIFO_MAX          32

#define READ_STATUS           0x84
#define READ_ONE_EVENT        0x85
#define READ_ALL_EVENT        0x86
#define SLEEPOUT              0x91
#define SENSEON               0x93
#define FLUSHBUFFER           0xA1
#define FORCECALIBRATION      0xA2

#define EVENTID_NO_EVENT          0x00
#define EVENTID_ENTER_POINTER     0x03
#define EVENTID_LEAVE_POINTER     0x04
#define EVENTID_MOTION_POINTER    0x05
#define EVENTID_ERROR             0x0F
#define EVENTID_CONTROLLER_READY  0x10

#define POLL_100NS            (20 * 10000)  /* 20 ms */
#define POLL_FORCE_READ_EVERY 25            /* read the FIFO every 0.5 s even without IRQ */
#define LOG_TOUCHES           3             /* touches also printed in the log */
#define LOG_OTHER_EVENTS      3             /* non-touch events printed on screen */
#define POWER_CYCLES          3             /* power-on attempts before giving up */

#define NO_FINGER             0xFF

/* Quiet: a missing chip would otherwise print every NACK of every retry. */
STATIC GPIO_I2C_BUS  mBus = { FTS_GPIO_SDA, FTS_GPIO_SCL, 5, TRUE };

STATIC EFI_EVENT     mPollEvent;
STATIC UINTN         mPollCount;
STATIC UINT16        mActiveMask;      /* bit n = finger id n is down */
STATIC UINT8         mPrimary = NO_FINGER;
STATIC UINT32        mCurX;
STATIC UINT32        mCurY;
STATIC BOOLEAN       mChanged;
STATIC UINTN         mLogged;
STATIC UINTN         mOtherLogged;
/* A tap shorter than one keypad poll still counts as one press */
STATIC BOOLEAN       mPressLatch;
STATIC UINT32        mLatchX;
STATIC UINT32        mLatchY;
STATIC UINT32        mTouchCount;      /* finger-down events, for the status row */
STATIC UINT8         mChipId[4];
STATIC EFI_STATUS    mResetStatus;

STATIC EFI_ABSOLUTE_POINTER_MODE      mMode;
STATIC EFI_ABSOLUTE_POINTER_PROTOCOL  mAbsPointer;
STATIC TOUCH_STATE_PROTOCOL           mTouchState;

STATIC EFI_STATUS
FtsWrite (
  IN CONST UINT8  *Buf,
  IN UINTN        Len
  )
{
  return GpioI2cTransfer (&mBus, FTS_I2C_ADDR, Buf, Len, NULL, 0);
}

STATIC EFI_STATUS
FtsRead (
  IN  CONST UINT8  *Reg,
  IN  UINTN        RegLen,
  OUT UINT8        *Buf,
  IN  UINTN        Len
  )
{
  return GpioI2cTransfer (&mBus, FTS_I2C_ADDR, Reg, RegLen, Buf, Len);
}

STATIC EFI_STATUS
FtsCommand (
  IN UINT8  Cmd
  )
{
  return FtsWrite (&Cmd, 1);
}

/* Read single events until "controller ready" (or an error event). */
STATIC EFI_STATUS
FtsWaitForReady (
  VOID
  )
{
  UINT8  Reg = READ_ONE_EVENT;
  UINT8  Ev[FTS_EVENT_SIZE];
  UINTN  Try;

  for (Try = 0; Try < 50; Try++) {
    SetMem (Ev, sizeof (Ev), 0);
    if (!EFI_ERROR (FtsRead (&Reg, 1, Ev, sizeof (Ev)))) {
      if (Ev[0] == EVENTID_CONTROLLER_READY) {
        return EFI_SUCCESS;
      }
      if (Ev[0] == EVENTID_ERROR) {
        DEBUG ((EFI_D_ERROR, "FTS: error event %02x %02x %02x %02x while waiting for ready\n",
                Ev[0], Ev[1], Ev[2], Ev[3]));
        return EFI_DEVICE_ERROR;
      }
    }
    MicroSecondDelay (10000);
  }

  return EFI_TIMEOUT;
}

STATIC VOID
FtsHandleEvent (
  IN CONST UINT8  *Ev
  )
{
  UINT8   EventId = Ev[0] & 0x0F;
  UINT8   Finger  = (Ev[0] >> 4) & 0x0F;
  UINT32  X;
  UINT32  Y;

  if (EventId == EVENTID_ENTER_POINTER || EventId == EVENTID_MOTION_POINTER) {
    X = Ev[1] | ((Ev[2] & 0x0F) << 8);
    Y = ((Ev[2] & 0xF0) >> 4) | (Ev[3] << 4);
    if (X >= FTS_MAX_X) {
      X = FTS_MAX_X - 1;
    }
    if (Y >= FTS_MAX_Y) {
      Y = FTS_MAX_Y - 1;
    }

    mActiveMask |= (UINT16)(1 << Finger);
    if (mPrimary == NO_FINGER) {
      mPrimary = Finger;
    }
    if (Finger == mPrimary) {
      mCurX = X;
      mCurY = Y;
      mChanged = TRUE;
      if (EventId == EVENTID_ENTER_POINTER) {
        mPressLatch = TRUE;
        mLatchX = X;
        mLatchY = Y;
      }
    }

    if (EventId == EVENTID_ENTER_POINTER) {
      mTouchCount++;
      DEBUG ((EFI_D_ERROR, FBCON_STATUS_ONLY (FBCON_ROW_TOUCH) "Touch: OK - %u touches seen, last x=%u y=%u\n",
              mTouchCount, X, Y));
      if (mLogged < LOG_TOUCHES) {
        mLogged++;
        DEBUG ((EFI_D_ERROR, "FTS: touch %u at x=%u y=%u\n", Finger, X, Y));
      }
    }
  } else if (EventId == EVENTID_LEAVE_POINTER) {
    mActiveMask &= (UINT16)~(1 << Finger);
    if (Finger == mPrimary) {
      mPrimary = NO_FINGER;
    }
    mChanged = TRUE;
  } else if (Ev[0] != EVENTID_NO_EVENT && mOtherLogged < LOG_OTHER_EVENTS) {
    /* Everything else (status, hover, error) is ignored; show the first few. */
    mOtherLogged++;
    DEBUG ((EFI_D_ERROR, "FTS: event %02x %02x %02x %02x %02x %02x %02x %02x\n",
            Ev[0], Ev[1], Ev[2], Ev[3], Ev[4], Ev[5], Ev[6], Ev[7]));
  }
}

STATIC VOID
EFIAPI
FtsPoll (
  IN EFI_EVENT  Event,
  IN VOID       *Context
  )
{
  STATIC UINT8  Buf[FTS_EVENT_SIZE * FTS_FIFO_MAX];
  UINT8         CountReg[3] = { 0xB6, 0x00, 0x45 };
  UINT8         AllReg = READ_ALL_EVENT;
  UINT8         Raw[2];
  UINTN         Count;
  UINTN         Index;

  mPollCount++;

  /* The interrupt line is low while events are waiting. */
  if (gGpioTlmm->Get (FTS_GPIO_IRQ) != 0 && (mPollCount % POLL_FORCE_READ_EVERY) != 0) {
    return;
  }

  if (EFI_ERROR (FtsRead (CountReg, sizeof (CountReg), Raw, sizeof (Raw)))) {
    return;
  }
  Count = (UINTN)((Raw[0] | (Raw[1] << 8)) >> 10);
  if (Count == 0) {
    return;
  }
  if (Count > FTS_FIFO_MAX) {
    Count = FTS_FIFO_MAX;
  }

  if (EFI_ERROR (FtsRead (&AllReg, 1, Buf, Count * FTS_EVENT_SIZE))) {
    return;
  }
  for (Index = 0; Index < Count; Index++) {
    FtsHandleEvent (&Buf[Index * FTS_EVENT_SIZE]);
  }
}

STATIC BOOLEAN
EFIAPI
TouchStateGetCurrent (
  IN  TOUCH_STATE_PROTOCOL  *This,
  OUT UINT32                *X,
  OUT UINT32                *Y
  )
{
  if (mActiveMask != 0) {
    *X = mCurX;
    *Y = mCurY;
    mPressLatch = FALSE;
    return TRUE;
  }
  if (mPressLatch) {
    /* finger already lifted, but this press was never seen: report it once */
    *X = mLatchX;
    *Y = mLatchY;
    mPressLatch = FALSE;
    return TRUE;
  }
  *X = mCurX;
  *Y = mCurY;
  return FALSE;
}

STATIC EFI_STATUS
EFIAPI
AbsPointerReset (
  IN EFI_ABSOLUTE_POINTER_PROTOCOL  *This,
  IN BOOLEAN                        ExtendedVerification
  )
{
  mChanged = FALSE;
  return EFI_SUCCESS;
}

STATIC EFI_STATUS
EFIAPI
AbsPointerGetState (
  IN  EFI_ABSOLUTE_POINTER_PROTOCOL  *This,
  OUT EFI_ABSOLUTE_POINTER_STATE     *State
  )
{
  if (State == NULL) {
    return EFI_INVALID_PARAMETER;
  }
  if (!mChanged) {
    return EFI_NOT_READY;
  }
  mChanged = FALSE;

  State->CurrentX = mCurX;
  State->CurrentY = mCurY;
  State->CurrentZ = 0;
  State->ActiveButtons = (mActiveMask != 0) ? EFI_ABSP_TouchActive : 0;
  return EFI_SUCCESS;
}

STATIC VOID
EFIAPI
AbsPointerWaitForInput (
  IN EFI_EVENT  Event,
  IN VOID       *Context
  )
{
  if (mChanged) {
    gBS->SignalEvent (Event);
  }
}

STATIC EFI_STATUS
FtsInitChip (
  VOID
  )
{
  UINT8       IdReg[3]    = { 0xB6, 0x00, 0x07 };
  UINT8       Reset[4]    = { 0xB6, 0x00, 0x23, 0x01 };
  UINT8       IntEn[4]    = { 0xB6, 0x00, 0x1C, 0x41 };
  UINT8       StatusReg   = READ_STATUS;
  UINT8       Id[5];
  UINT8       St[4];
  UINTN       Try;
  EFI_STATUS  Status = EFI_DEVICE_ERROR;

  /* The controller needs ~200 ms after power-on before it answers (fts_init). */
  for (Try = 0; Try < 5; Try++) {
    SetMem (Id, sizeof (Id), 0);
    Status = FtsRead (IdReg, sizeof (IdReg), Id, sizeof (Id));
    if (!EFI_ERROR (Status)) {
      break;
    }
    MicroSecondDelay (50000);
  }
  if (EFI_ERROR (Status)) {
    return Status;
  }
  if (Id[1] != FTS_ID0 || Id[2] != FTS_ID1) {
    DEBUG ((EFI_D_ERROR, FBCON_STATUS_WARN (FBCON_ROW_TOUCH) "Touch: unexpected chip id %02x %02x %02x %02x (want %02x %02x)\n",
            Id[1], Id[2], Id[3], Id[4], FTS_ID0, FTS_ID1));
    return EFI_UNSUPPORTED;
  }
  CopyMem (mChipId, &Id[1], sizeof (mChipId));

  FtsWrite (Reset, sizeof (Reset));
  MicroSecondDelay (10000);
  Status = FtsWaitForReady ();
  mResetStatus = Status;
  DEBUG ((EFI_D_ERROR, "FTS: chip id %02x %02x %02x %02x, reset %r\n",
          Id[1], Id[2], Id[3], Id[4], Status));
  /* Samsung's driver continues after an error event too; so do we. */

  FtsCommand (SLEEPOUT);
  MicroSecondDelay (10000);
  FtsCommand (SENSEON);
  FtsCommand (FORCECALIBRATION);
  FtsCommand (FLUSHBUFFER);
  FtsWrite (IntEn, sizeof (IntEn));

  SetMem (St, sizeof (St), 0);
  FtsRead (&StatusReg, 1, St, sizeof (St));
  DEBUG ((EFI_D_INFO, "FTS: status %02x %02x %02x %02x\n", St[0], St[1], St[2], St[3]));
  return EFI_SUCCESS;
}

/*
 * Why the chip does not answer: line levels, then who answers on the bus.
 * Also shown in the pinned status row.
 */
#define SCAN_SHOWN_MAX  4

STATIC VOID
FtsReportNoAnswer (
  IN EFI_STATUS  Status
  )
{
  UINTN   Address;
  UINTN   Found = 0;
  UINT32  Sda   = (UINT32)gGpioTlmm->Get (FTS_GPIO_SDA);
  UINT32  Scl   = (UINT32)gGpioTlmm->Get (FTS_GPIO_SCL);
  UINT32  Irq   = (UINT32)gGpioTlmm->Get (FTS_GPIO_IRQ);
  UINT32  Vdd   = (UINT32)gGpioTlmm->Get (FTS_GPIO_VDD_EN);
  CHAR8   Bus[32];
  UINTN   Length;

  DEBUG ((EFI_D_ERROR, "FTS: no answer at 0x%02x after %u power-ons (%r): SDA %u SCL %u IRQ %u VDD_EN %u\n",
          FTS_I2C_ADDR, POWER_CYCLES, Status, Sda, Scl, Irq, Vdd));

  Bus[0] = '\0';
  DEBUG ((EFI_D_ERROR, "FTS: I2C GPIO %u/%u scan:", FTS_GPIO_SDA, FTS_GPIO_SCL));
  for (Address = 0x08; Address < 0x78; Address++) {
    if (!EFI_ERROR (GpioI2cProbe (&mBus, (UINT8)Address))) {
      DEBUG ((EFI_D_ERROR, " %02x", (UINT32)Address));
      if (Found < SCAN_SHOWN_MAX) {
        Length = AsciiStrLen (Bus);
        AsciiSPrint (&Bus[Length], sizeof (Bus) - Length, " %02x", (UINT32)Address);
      }
      Found++;
    }
  }
  DEBUG ((EFI_D_ERROR, "%a\n", (Found != 0) ? "" : " nothing answers"));

  if (Found > SCAN_SHOWN_MAX) {
    Length = AsciiStrLen (Bus);
    AsciiSPrint (&Bus[Length], sizeof (Bus) - Length, " +%u", (UINT32)(Found - SCAN_SHOWN_MAX));
  }
  DEBUG ((EFI_D_ERROR, FBCON_STATUS_WARN (FBCON_ROW_TOUCH) "Touch: no answer; SDA%u SCL%u IRQ%u VDD%u; bus:%a\n",
          Sda, Scl, Irq, Vdd, (Found != 0) ? Bus : " none"));
}

EFI_STATUS
EFIAPI
FtsTouchDxeInitialize (
  IN EFI_HANDLE        ImageHandle,
  IN EFI_SYSTEM_TABLE  *SystemTable
  )
{
  EFI_STATUS  Status = EFI_DEVICE_ERROR;
  EFI_HANDLE  Handle = NULL;
  BOOLEAN     WasOn;
  UINTN       Cycle;

  /* Interrupt line: input without pull (fts_init_gpio). */
  gGpioTlmm->SetFunction (FTS_GPIO_IRQ, 0);
  gGpioTlmm->SetPull (FTS_GPIO_IRQ, GPIO_PULL_NONE);
  gGpioTlmm->DirectionInput (FTS_GPIO_IRQ);

  /* Power: GPIO 31 enables the touch supply (fts_vdd_on), as in fts_init_gpio. */
  WasOn = gGpioTlmm->Get (FTS_GPIO_VDD_EN) != 0;
  gGpioTlmm->SetFunction (FTS_GPIO_VDD_EN, 0);
  gGpioTlmm->SetDriveStrength (FTS_GPIO_VDD_EN, 2);
  gGpioTlmm->SetPull (FTS_GPIO_VDD_EN, GPIO_PULL_DOWN);

  for (Cycle = 0; Cycle < POWER_CYCLES; Cycle++) {
    if (Cycle != 0) {
      /* Full power cycle: supply off, let it drain, on again. */
      gGpioTlmm->DirectionOutput (FTS_GPIO_VDD_EN, 0);
      MicroSecondDelay (100000);
      WasOn = FALSE;
    }
    gGpioTlmm->DirectionOutput (FTS_GPIO_VDD_EN, 1);
    GpioI2cInit (&mBus);
    MicroSecondDelay (WasOn ? 20000 : 300000);

    Status = FtsInitChip ();
    if (Status != EFI_DEVICE_ERROR) {
      break;
    }
  }
  if (EFI_ERROR (Status)) {
    if (Status == EFI_DEVICE_ERROR) {
      FtsReportNoAnswer (Status);
    } else if (Status != EFI_UNSUPPORTED) {
      DEBUG ((EFI_D_ERROR, FBCON_STATUS_WARN (FBCON_ROW_TOUCH) "Touch: not available (%r)\n", Status));
    }
    DEBUG ((EFI_D_ERROR, "FTS: touchscreen not available (%r)\n", Status));
    return Status;
  }

  mMode.AbsoluteMinX = 0;
  mMode.AbsoluteMinY = 0;
  mMode.AbsoluteMinZ = 0;
  mMode.AbsoluteMaxX = FTS_MAX_X - 1;
  mMode.AbsoluteMaxY = FTS_MAX_Y - 1;
  mMode.AbsoluteMaxZ = 0;
  mMode.Attributes   = 0;

  mAbsPointer.Reset    = AbsPointerReset;
  mAbsPointer.GetState = AbsPointerGetState;
  mAbsPointer.Mode     = &mMode;
  mTouchState.GetCurrent = TouchStateGetCurrent;

  Status = gBS->CreateEvent (EVT_NOTIFY_WAIT, TPL_NOTIFY, AbsPointerWaitForInput,
                             NULL, &mAbsPointer.WaitForInput);
  ASSERT_EFI_ERROR (Status);

  Status = gBS->CreateEvent (EVT_TIMER | EVT_NOTIFY_SIGNAL, TPL_CALLBACK, FtsPoll,
                             NULL, &mPollEvent);
  ASSERT_EFI_ERROR (Status);
  Status = gBS->SetTimer (mPollEvent, TimerPeriodic, POLL_100NS);
  ASSERT_EFI_ERROR (Status);

  Status = gBS->InstallMultipleProtocolInterfaces (
                  &Handle,
                  &gEfiAbsolutePointerProtocolGuid, &mAbsPointer,
                  &gTouchStateProtocolGuid,         &mTouchState,
                  NULL
                  );
  ASSERT_EFI_ERROR (Status);

  DEBUG ((EFI_D_ERROR, "FTS: touch ready%a\n", (Cycle != 0) ? " (after a power cycle)" : ""));
  if (mResetStatus == EFI_SUCCESS) {
    DEBUG ((EFI_D_ERROR, FBCON_STATUS (FBCON_ROW_TOUCH) "Touch: ready (chip %02x %02x %02x %02x), touch the screen to test\n",
            mChipId[0], mChipId[1], mChipId[2], mChipId[3]));
  } else {
    DEBUG ((EFI_D_ERROR, FBCON_STATUS_WARN (FBCON_ROW_TOUCH) "Touch: chip %02x %02x, reset %r; touch to test\n",
            mChipId[0], mChipId[1], mResetStatus));
  }
  return EFI_SUCCESS;
}
