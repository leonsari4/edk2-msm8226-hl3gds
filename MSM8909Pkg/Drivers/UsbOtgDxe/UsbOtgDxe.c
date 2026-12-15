/*
 * USB OTG host mode for the Samsung SM-N7502 (Galaxy Note 3 Neo, hl3gds,
 * MSM8226): the micro-USB 2.0 port, ChipIdea HS controller usb@f9a55000 with
 * the 28nm integrated PHY (qcom,hsusb-otg-phy-type = 2).
 *
 * Ported from the SM-T550 (MSM8916) UsbHostDxe, which follows Linux
 * ci_hdrc_msm.c / phy-qcom-usb-hs.c and Qualcomm's downstream msm_otg.c.
 *
 * N7502 board facts (stock device tree, SM-N7502 EUR OPEN):
 *   PHY tuning     qcom,hsusb-otg-phy-init-seq = 44@80 68@81 24@82 13@83
 *   GCC_USB_HS_BCR     CLK_CTL_BASE + 0x480 (LK msm8226 iomap)
 *   core clock     75 MHz (usb_core_clk, msm8226-clock.c)
 *   PHY supplies   HSUSB_1p8 = PM8226 L10, HSUSB_3p3 = PM8226 L20 (RPM;
 *                  already on when lk2nd's fastboot USB was used)
 *   5V for OTG     SMB358 charger, I2C 0x6A (battery,charger_name = smb358)
 *   D+/D- switch   SM5502 MUIC, I2C 0x25, ID pin ADC
 *   both on the bit-banged bus i2c@15: SDA = GPIO 4, SCL = GPIO 5
 *
 * VBUS and routing copy Samsung's hl3gds kernel exactly:
 *   drivers/battery/smb358_charger.c  smb358_charger_otg_control()
 *   drivers/misc/sm5502.c             sm5502_set_otg()
 * The boost is only switched on when the MUIC sees an OTG adapter (ID pin
 * grounded, ADC 0x00) and no external VBUS (PC, charger) is present.  A
 * 500 ms timer handles adapters plugged in after boot (the phone is usually
 * booted from a PC with lk2nd, then the cable is swapped for the adapter).
 *
 * The controller is handed to EhciDxe (with the ChipIdea quirks) through
 * NonDiscoverablePciDeviceDxe; UsbBusDxe, UsbKbDxe and UsbMassStorageDxe
 * then provide keyboards and USB sticks.
 */

#include <PiDxe.h>
#include <Library/LKEnvLib.h>
#include <Library/UefiBootServicesTableLib.h>
#include <Library/IoLib.h>
#include <Library/TimerLib.h>
#include <Library/QcomGpioTlmmLib.h>
#include <Library/QcomPm8x41Lib.h>
#include <Library/QcomClockLib.h>
#include <Library/GpioI2cLib.h>
#include <Library/NonDiscoverableDeviceRegistrationLib.h>
#include <Protocol/Usb2HostController.h>

#define STEP(s) DEBUG((EFI_D_INFO, "UsbOtg: " s "\n"))

/* PM8226 LDOs of the USB PHY (SPMI SID 1, stock DT pm8226@1 regulator@4900/5300) */
#define PM8226_L10                 0x14900 /* HSUSB_1p8 */
#define PM8226_L20                 0x15300 /* HSUSB_3p3 */
#define LDO_STATUS                 0x08
#define LDO_VSET                   0x41
#define LDO_ENABLE                 0x46
#define   LDO_ENABLE_BIT           0x80

/* Bit-banged I2C bus i2c@15 (stock DT) */
#define PMIC_I2C_SDA               4
#define PMIC_I2C_SCL               5

/* SM5502 MUIC, drivers/misc/sm5502.c */
#define SM5502_ADDR                0x25
#define SM5502_DEVICE_ID           0x01
#define SM5502_CONTROL             0x02
#define SM5502_ADC                 0x07
#define   SM5502_ADC_MASK          0x1F
#define   SM5502_ADC_OTG           0x00 /* ID pin grounded: OTG adapter */
#define   SM5502_ADC_OPEN          0x1F
#define SM5502_DEVICE_TYPE1        0x0A
#define SM5502_DEVICE_TYPE2        0x0B
#define SM5502_MANUAL_SW1          0x13
#define SM5502_MANUAL_SW2          0x14
#define SM5502_DEVICE_TYPE3        0x15
#define SM5502_VBUSINVALID         0x1D
#define   SM5502_VBUSIN_VALID      BIT1
/* sm5502_set_otg(): attach / detach values */
#define SM5502_OTG_SW1             0x25 /* SW_DHOST: D+ and D- to USB */
#define SM5502_OTG_SW2             0x02
#define SM5502_OTG_CONTROL         0x1A /* manual switching */
#define SM5502_IDLE_SW1            0x00 /* SW_ALL_OPEN */
#define SM5502_IDLE_SW2            0x00
#define SM5502_IDLE_CONTROL        0x1E /* automatic switching */

/* SMB358 charger, drivers/battery/smb358_charger.c + smb358_charger.h */
#define SMB358_ADDR                0x6A
#define SMB358_OTHER_CONTROL_A     0x09
#define   SMB358_OTG_ID_PIN_MASK   0xC0 /* bits 7:6 = 00: OTG controlled by I2C */
#define SMB358_OTG_TLIM_THERM      0x0A
#define SMB358_COMMAND_A           0x30
#define   SMB358_CMDA_VOLATILE_WR  BIT7
#define   SMB358_CMDA_OTG_EN       BIT4
#define SMB358_COMMAND_B           0x31
#define SMB358_STATUS_A            0x3B

#define GCC_USB_HS_BCR                 0xFC400480

#define USB_BASE                   0xF9A55000
/*
 * The EHCI register file starts at the CAPLENGTH register, not at the
 * ChipIdea vendor block.  EhciDxe maps BAR0 and expects CAPLENGTH at
 * offset 0, so BAR0 has to point here (inside the DT's 0x400 window).
 */
#define USB_EHCI_BASE              (USB_BASE + 0x100)
#define USB_EHCI_SIZE              0x0300
#define USB_ID                     (USB_BASE + 0x000)
#define USB_SBUSCFG                (USB_BASE + 0x090)
#define USB_AHB_MODE               (USB_BASE + 0x098)
#define USB_GENCONFIG_2            (USB_BASE + 0x0A0)
#define   GENCONFIG_2_ULPI_TX_PKT_EN_CLR_FIX BIT19
#define   GENCONFIG_2_SESS_VLD_CTRL_EN       BIT7
#define USB_CAP                    (USB_BASE + 0x100)
#define USB_HCCPARAMS              (USB_CAP + 0x08)
#define   HCCPARAMS_LEN            BIT17
#define USB_PHY_CTRL               (USB_BASE + 0x240)
#define   PHY_POR_ASSERT           BIT0

/* Operational registers, relative to CAP + CAPLENGTH */
#define OP_USBCMD                  0x00
#define   USBCMD_RS                BIT0
#define   USBCMD_RST               BIT1
#define   USBCMD_SESS_VLD_CTRL     BIT25
#define OP_USBSTS                  0x04
#define OP_ULPI_VIEWPORT           0x30
#define   ULPI_WAKEUP              BIT31
#define   ULPI_RUN                 BIT30
#define   ULPI_WRITE               BIT29
#define OP_PORTSC                  0x44
#define   PORTSC_PP                BIT12
#define   PORTSC_PTS_MASK          (0x3U << 30 | BIT25)
#define   PORTSC_PTS_ULPI          (0x2U << 30)
/* write-1-to-clear change bits (CSC, PEC, OCC): a read-modify-write must
   write them as 0, or it throws away a connect change UsbBus still needs */
#define   PORTSC_W1C               (BIT1 | BIT3 | BIT5)
#define OP_DEVLC                   0x84
#define   DEVLC_PTS_MASK           (0x7U << 29)
#define   DEVLC_PTS_ULPI           (0x2U << 29)
#define OP_USBMODE_NOLPM           0x68
#define OP_USBMODE_LPM             0xC8
#define   USBMODE_CM_MASK          0x3
#define   USBMODE_CM_HOST          0x3

/* ULPI registers */
#define ULPI_FUNC_CTRL             0x04
#define ULPI_FUNC_CTRL_SET         0x05
#define ULPI_FUNC_CTRL_CLR         0x06
#define   ULPI_FUNC_TERMSELECT     BIT2
#define   ULPI_FUNC_SUSPENDM       BIT6
#define ULPI_OTG_CTRL_SET          0x0B
#define   ULPI_OTG_DP_PULLDOWN     BIT1
#define   ULPI_OTG_DM_PULLDOWN     BIT2
#define ULPI_USB_INT_STS           0x13
#define ULPI_DEBUG                 0x15 /* bits 1:0 = LineState */
#define ULPI_MISC_A_SET            0x97
#define   ULPI_MISC_A_VBUSVLDEXT   BIT0
#define   ULPI_MISC_A_VBUSVLDEXTSEL BIT1

/* qcom,hsusb-otg-phy-init-seq of the N7502: { register, value } */
STATIC CONST UINT8 mPhyInitSeq[][2] = {
  { 0x80, 0x44 },
  { 0x81, 0x68 },
  { 0x82, 0x24 },
  { 0x83, 0x13 },
};

#define OTG_MONITOR_100NS          (500 * 10000) /* 500 ms */

STATIC UINTN         mOp;
STATIC BOOLEAN       mLpm;
STATIC GPIO_I2C_BUS  mBus = { PMIC_I2C_SDA, PMIC_I2C_SCL, 10 };
STATIC BOOLEAN       mBusOk;
STATIC BOOLEAN       mBoostOn;
STATIC EFI_EVENT     mOtgMonitorEvent;
STATIC EFI_EVENT     mUsbStatusEvent;
STATIC UINT8         mLastAdc = 0xFF;
STATIC BOOLEAN       mAdcHandled;

STATIC BOOLEAN
WaitClear (
  IN UINTN   Reg,
  IN UINT32  Mask,
  IN UINTN   TimeoutUs
  )
{
  while (MmioRead32(Reg) & Mask) {
    if (TimeoutUs-- == 0) {
      return FALSE;
    }
    MicroSecondDelay(1);
  }
  return TRUE;
}

STATIC EFI_STATUS
UlpiWrite (
  IN UINT8  Reg,
  IN UINT8  Val
  )
{
  UINTN Viewport = mOp + OP_ULPI_VIEWPORT;

  MmioWrite32(Viewport, ULPI_WAKEUP);
  if (!WaitClear(Viewport, ULPI_WAKEUP, 10000)) {
    return EFI_TIMEOUT;
  }

  MmioWrite32(Viewport, ULPI_RUN | ULPI_WRITE | ((UINT32)Reg << 16) | Val);
  if (!WaitClear(Viewport, ULPI_RUN, 10000)) {
    return EFI_TIMEOUT;
  }

  return EFI_SUCCESS;
}

STATIC EFI_STATUS
UlpiReadChecked (
  IN  UINT8  Reg,
  OUT UINT8  *Val
  )
{
  UINTN Viewport = mOp + OP_ULPI_VIEWPORT;

  MmioWrite32(Viewport, ULPI_WAKEUP);
  if (!WaitClear(Viewport, ULPI_WAKEUP, 10000)) {
    return EFI_TIMEOUT;
  }

  MmioWrite32(Viewport, ULPI_RUN | ((UINT32)Reg << 16));
  if (!WaitClear(Viewport, ULPI_RUN, 10000)) {
    return EFI_TIMEOUT;
  }

  *Val = (UINT8)(MmioRead32(Viewport) >> 8);
  return EFI_SUCCESS;
}

STATIC UINT8
UlpiRead (
  IN UINT8  Reg
  )
{
  UINT8 Val = 0xFF;

  UlpiReadChecked(Reg, &Val);
  return Val;
}

/* Read-only report of a PHY supply; switch it on if it is off. */
STATIC VOID
CheckPhySupply (
  IN CONST CHAR8  *Name,
  IN UINT32       Ldo
  )
{
  UINT8 St   = gPm8x41->pm8x41_reg_read(Ldo + LDO_STATUS);
  UINT8 En   = gPm8x41->pm8x41_reg_read(Ldo + LDO_ENABLE);
  UINT8 Vset = gPm8x41->pm8x41_reg_read(Ldo + LDO_VSET);

  DEBUG((EFI_D_INFO, "UsbOtg: %a status %02x enable %02x vset %02x\n", Name, St, En, Vset));
  if (En & LDO_ENABLE_BIT) {
    return;
  }

  gPm8x41->pm8x41_reg_write(Ldo + LDO_ENABLE, En | LDO_ENABLE_BIT);
  MicroSecondDelay(1000);
  En = gPm8x41->pm8x41_reg_read(Ldo + LDO_ENABLE);
  DEBUG((EFI_D_ERROR, "UsbOtg: %a was off, enable now %02x%a\n", Name, En,
         (En & LDO_ENABLE_BIT) ? "" : " (write refused: RPM owns it)"));
}

STATIC EFI_STATUS
I2cReadReg (
  IN  UINT8  Addr,
  IN  UINT8  Reg,
  OUT UINT8  *Val
  )
{
  return GpioI2cTransfer(&mBus, Addr, &Reg, 1, Val, 1);
}

STATIC EFI_STATUS
I2cWriteReg (
  IN UINT8  Addr,
  IN UINT8  Reg,
  IN UINT8  Val
  )
{
  UINT8 Buf[2];

  Buf[0] = Reg;
  Buf[1] = Val;
  return GpioI2cTransfer(&mBus, Addr, Buf, 2, NULL, 0);
}

/* Read-modify-write: (old & ~Clear) | Set */
STATIC EFI_STATUS
I2cUpdateReg (
  IN UINT8  Addr,
  IN UINT8  Reg,
  IN UINT8  Clear,
  IN UINT8  Set
  )
{
  EFI_STATUS Status;
  UINT8      Val;

  Status = I2cReadReg(Addr, Reg, &Val);
  if (EFI_ERROR(Status)) {
    return Status;
  }
  return I2cWriteReg(Addr, Reg, (UINT8)((Val & ~Clear) | Set));
}

STATIC VOID
DumpMuic (
  IN CONST CHAR8  *When
  )
{
  STATIC CONST UINT8 Regs[] = {
    SM5502_DEVICE_ID, SM5502_CONTROL, SM5502_ADC, SM5502_DEVICE_TYPE1,
    SM5502_DEVICE_TYPE2, SM5502_DEVICE_TYPE3, SM5502_MANUAL_SW1,
    SM5502_MANUAL_SW2, SM5502_VBUSINVALID
  };
  UINT8 Val[ARRAY_SIZE(Regs)];
  UINTN Index;

  for (Index = 0; Index < ARRAY_SIZE(Regs); Index++) {
    if (EFI_ERROR(I2cReadReg(SM5502_ADDR, Regs[Index], &Val[Index]))) {
      Val[Index] = 0xEE;
    }
  }

  DEBUG((EFI_D_INFO,
         "UsbOtg: MUIC %a: id %02x ctrl %02x adc %02x type %02x %02x %02x sw %02x %02x vbus %02x\n",
         When, Val[0], Val[1], Val[2], Val[3], Val[4], Val[5], Val[6], Val[7], Val[8]));
}

STATIC EFI_STATUS
ReadMuicAdc (
  OUT UINT8  *Adc
  )
{
  UINT8      Val;
  EFI_STATUS Status;

  Status = I2cReadReg(SM5502_ADDR, SM5502_ADC, &Val);
  if (!EFI_ERROR(Status)) {
    *Adc = Val & SM5502_ADC_MASK;
  }
  return Status;
}

STATIC EFI_STATUS
ReadExternalVbus (
  OUT BOOLEAN  *Present
  )
{
  UINT8      Val;
  EFI_STATUS Status;

  Status = I2cReadReg(SM5502_ADDR, SM5502_VBUSINVALID, &Val);
  if (!EFI_ERROR(Status)) {
    *Present = (Val & SM5502_VBUSIN_VALID) != 0;
  }
  return Status;
}

/* sm5502_set_otg(): connect the connector's D+/D- to the SoC, or release */
STATIC EFI_STATUS
RouteMuic (
  IN BOOLEAN  Otg
  )
{
  EFI_STATUS Status;

  if (Otg) {
    Status = I2cWriteReg(SM5502_ADDR, SM5502_MANUAL_SW1, SM5502_OTG_SW1);
    if (!EFI_ERROR(Status)) {
      Status = I2cWriteReg(SM5502_ADDR, SM5502_MANUAL_SW2, SM5502_OTG_SW2);
    }
    if (!EFI_ERROR(Status)) {
      Status = I2cWriteReg(SM5502_ADDR, SM5502_CONTROL, SM5502_OTG_CONTROL);
    }
  } else {
    Status = I2cWriteReg(SM5502_ADDR, SM5502_MANUAL_SW2, SM5502_IDLE_SW2);
    if (!EFI_ERROR(Status)) {
      Status = I2cWriteReg(SM5502_ADDR, SM5502_MANUAL_SW1, SM5502_IDLE_SW1);
    }
    if (!EFI_ERROR(Status)) {
      Status = I2cWriteReg(SM5502_ADDR, SM5502_CONTROL, SM5502_IDLE_CONTROL);
    }
  }

  MicroSecondDelay(10000);
  DumpMuic(Otg ? "otg " : "idle");
  return Status;
}

/*
 * smb358_charger_otg_control(): OTG output limit to 250 mA, OTG enable,
 * COMMAND_B = 0, then OTG limit 500 mA.  Volatile write permission
 * (COMMAND_A bit 7) and "OTG controlled by I2C" (OTHER_CONTROL_A bits 7:6
 * = 00) are what Samsung's smb358_charger_init() sets up before.
 */
STATIC EFI_STATUS
SetOtgBoost (
  IN BOOLEAN  On
  )
{
  EFI_STATUS Status;
  UINT8      CmdA = 0;
  UINT8      StA  = 0;

  if (On == mBoostOn) {
    return EFI_SUCCESS;
  }

  if (On) {
    Status = I2cUpdateReg(SMB358_ADDR, SMB358_COMMAND_A, 0, SMB358_CMDA_VOLATILE_WR);
    if (!EFI_ERROR(Status)) {
      Status = I2cUpdateReg(SMB358_ADDR, SMB358_OTHER_CONTROL_A, SMB358_OTG_ID_PIN_MASK, 0);
    }
    if (!EFI_ERROR(Status)) {
      Status = I2cUpdateReg(SMB358_ADDR, SMB358_OTG_TLIM_THERM, 0x0C, 0);
    }
    if (!EFI_ERROR(Status)) {
      Status = I2cUpdateReg(SMB358_ADDR, SMB358_COMMAND_A, 0, SMB358_CMDA_OTG_EN);
    }
    if (!EFI_ERROR(Status)) {
      Status = I2cWriteReg(SMB358_ADDR, SMB358_COMMAND_B, 0x00);
    }
    if (!EFI_ERROR(Status)) {
      Status = I2cUpdateReg(SMB358_ADDR, SMB358_OTG_TLIM_THERM, 0, 0x84);
    }
  } else {
    Status = I2cUpdateReg(SMB358_ADDR, SMB358_COMMAND_A, SMB358_CMDA_OTG_EN, 0);
  }

  MicroSecondDelay(20000);
  I2cReadReg(SMB358_ADDR, SMB358_COMMAND_A, &CmdA);
  I2cReadReg(SMB358_ADDR, SMB358_STATUS_A, &StA);
  DEBUG((EFI_D_ERROR, "UsbOtg: SMB358 OTG boost %a: %r (command_a %02x status_a %02x)\n",
         On ? "on" : "off", Status, CmdA, StA));

  if (!EFI_ERROR(Status)) {
    mBoostOn = On;
  }
  return Status;
}

/*
 * Every 500 ms: an ID ADC of 0 seen twice in a row means an OTG adapter.
 * While the boost is on, VBUS reads our own 5V, so only the ADC decides
 * when to switch it off again.
 */
STATIC VOID
EFIAPI
OtgMonitorNotify (
  IN EFI_EVENT  Event,
  IN VOID       *Context
  )
{
  UINT8   Adc;
  BOOLEAN Vbus = FALSE;

  if (!mBusOk || EFI_ERROR(ReadMuicAdc(&Adc))) {
    return;
  }

  /* Act only on a value seen twice in a row (plug bounce) */
  if (Adc != mLastAdc) {
    mLastAdc    = Adc;
    mAdcHandled = FALSE;
    return;
  }
  if (mAdcHandled) {
    return;
  }
  mAdcHandled = TRUE;

  if ((Adc == SM5502_ADC_OTG) && !mBoostOn) {
    if (EFI_ERROR(ReadExternalVbus(&Vbus)) || Vbus) {
      /* Powered OTG hub / Y-cable drives VBUS itself: only route D+/D- */
      DEBUG((EFI_D_ERROR, "UsbOtg: OTG adapter with external VBUS, boost stays off\n"));
      RouteMuic(TRUE);
      return;
    }

    DEBUG((EFI_D_ERROR, "UsbOtg: OTG adapter attached (MUIC ADC %02x)\n", Adc));
    SetOtgBoost(TRUE);
    RouteMuic(TRUE);
  } else if ((Adc != SM5502_ADC_OTG) && mBoostOn) {
    DEBUG((EFI_D_ERROR, "UsbOtg: OTG adapter removed (MUIC ADC %02x)\n", Adc));
    SetOtgBoost(FALSE);
    RouteMuic(FALSE);
  }
}

STATIC VOID
StartOtgPower (
  VOID
  )
{
  UINT8      Adc  = 0xFF;
  BOOLEAN    Vbus = FALSE;
  UINT8      Id   = 0;
  EFI_STATUS AdcStatus;
  EFI_STATUS VbusStatus;
  EFI_STATUS Status;

  GpioI2cInit(&mBus);
  MicroSecondDelay(100);

  Status = I2cReadReg(SM5502_ADDR, SM5502_DEVICE_ID, &Id);
  DEBUG((EFI_D_ERROR, "UsbOtg: I2C GPIO %u/%u: SM5502 id %02x (%r)\n",
         PMIC_I2C_SDA, PMIC_I2C_SCL, Id, Status));
  if (EFI_ERROR(Status)) {
    DEBUG((EFI_D_ERROR, "UsbOtg: MUIC not answering, no OTG power control\n"));
    return;
  }
  mBusOk = TRUE;
  DumpMuic("boot");

  AdcStatus  = ReadMuicAdc(&Adc);
  VbusStatus = ReadExternalVbus(&Vbus);
  DEBUG((EFI_D_ERROR, "UsbOtg: ID ADC %02x%a, external VBUS %u\n", Adc,
         (Adc == SM5502_ADC_OTG) ? " = OTG adapter" :
         (Adc == SM5502_ADC_OPEN) ? " = no adapter" : "", Vbus));

  if (!EFI_ERROR(AdcStatus) && !EFI_ERROR(VbusStatus) && (Adc == SM5502_ADC_OTG)) {
    if (Vbus) {
      DEBUG((EFI_D_ERROR, "UsbOtg: external VBUS present, boost stays off\n"));
    } else if (!EFI_ERROR(SetOtgBoost(TRUE))) {
      /* Give attached devices time to power on */
      MicroSecondDelay(100000);
    }
    RouteMuic(TRUE);
  } else {
    DEBUG((EFI_D_ERROR, "UsbOtg: no OTG adapter yet; plug it in any time\n"));
  }

  mLastAdc    = Adc;
  mAdcHandled = TRUE;
  Status = gBS->CreateEvent(EVT_TIMER | EVT_NOTIFY_SIGNAL, TPL_CALLBACK,
                            OtgMonitorNotify, NULL, &mOtgMonitorEvent);
  if (!EFI_ERROR(Status)) {
    Status = gBS->SetTimer(mOtgMonitorEvent, TimerPeriodic, OTG_MONITOR_100NS);
  }
  DEBUG((EFI_ERROR(Status) ? EFI_D_ERROR : EFI_D_INFO, "UsbOtg: OTG plug monitor: %r\n", Status));
}

STATIC VOID
UlpiApplyTuning (
  VOID
  )
{
  UINTN Index;

  for (Index = 0; Index < ARRAY_SIZE(mPhyInitSeq); Index++) {
    UlpiWrite(mPhyInitSeq[Index][0], mPhyInitSeq[Index][1]);
  }
}

/*
 * Tuning, then a PHY power-on reset so the PHY latches it (msm_otg.c
 * msm_usb_phy_reset() for SNPS_28NM_INTEGRATED_PHY: POR for >= 10 us).
 * Rewrite the tuning if the reset dropped it.
 */
STATIC VOID
PhyTuneAndPowerOnReset (
  VOID
  )
{
  UINT8       Id = 0;
  UINTN       Ms;
  EFI_STATUS  Status = EFI_TIMEOUT;
  UINT8       T[4];
  UINTN       Index;
  BOOLEAN     Lost = FALSE;

  UlpiApplyTuning();

  MmioOr32(USB_PHY_CTRL, PHY_POR_ASSERT);
  MicroSecondDelay(12);
  MmioAnd32(USB_PHY_CTRL, ~(UINT32)PHY_POR_ASSERT);

  for (Ms = 1; Ms <= 20; Ms++) {
    MicroSecondDelay(1000);
    Status = UlpiReadChecked(0x00, &Id);
    if (!EFI_ERROR(Status)) {
      break;
    }
  }

  for (Index = 0; Index < ARRAY_SIZE(T); Index++) {
    T[Index] = UlpiRead(mPhyInitSeq[Index][0]);
    if (T[Index] != mPhyInitSeq[Index][1]) {
      Lost = TRUE;
    }
  }
  if (Lost) {
    UlpiApplyTuning();
  }

  DEBUG((EFI_ERROR(Status) ? EFI_D_ERROR : EFI_D_INFO,
         "UsbOtg: PHY reset: ULPI %r after %u ms, vendor %02x, tuning %02x %02x %02x %02x%a\n",
         Status, (UINT32)Ms, Id, T[0], T[1], T[2], T[3], Lost ? " (rewritten)" : ""));
}

/*
 * VBUS valid and session valid from software, as LK's target_usb_init() for
 * msm8226 does it (ULPI MISC_A VBUSVLDEXTSEL | VBUSVLDEXT, GENCONFIG_2
 * bit 7, USBCMD bit 25).  The VBUS is ours (SMB358 boost) or the hub's.
 */
STATIC EFI_STATUS
ConfigureHostPhy (
  VOID
  )
{
  EFI_STATUS Status;

  Status = UlpiWrite(ULPI_MISC_A_SET, ULPI_MISC_A_VBUSVLDEXTSEL | ULPI_MISC_A_VBUSVLDEXT);
  if (EFI_ERROR(Status)) {
    return Status;
  }
  MmioAnd32(USB_GENCONFIG_2, ~(UINT32)GENCONFIG_2_ULPI_TX_PKT_EN_CLR_FIX);
  MmioOr32(USB_GENCONFIG_2, GENCONFIG_2_SESS_VLD_CTRL_EN);
  MmioOr32(mOp + OP_USBCMD, USBCMD_SESS_VLD_CTRL);
  return EFI_SUCCESS;
}

STATIC VOID
SetUlpiAndHostMode (
  VOID
  )
{
  if (mLpm) {
    MmioAndThenOr32(mOp + OP_DEVLC, ~DEVLC_PTS_MASK, DEVLC_PTS_ULPI);
  } else {
    MmioAndThenOr32(mOp + OP_PORTSC, ~(UINT32)(PORTSC_PTS_MASK | PORTSC_W1C), PORTSC_PTS_ULPI);
  }
  MmioAndThenOr32(mOp + (mLpm ? OP_USBMODE_LPM : OP_USBMODE_NOLPM), ~USBMODE_CM_MASK, USBMODE_CM_HOST);
}

/*
 * Controller reset, ULPI PHY init and host mode.  A ChipIdea controller
 * reset also resets the ULPI PHY, so this whole sequence belongs together.
 */
STATIC EFI_STATUS
ResetAndConfigure (
  VOID
  )
{
  EFI_STATUS Status;

  STEP("controller reset");
  MmioOr32(mOp + OP_USBCMD, USBCMD_RST);
  if (!WaitClear(mOp + OP_USBCMD, USBCMD_RST, 100000)) {
    DEBUG((EFI_D_ERROR, "UsbOtg: controller reset timed out\n"));
    return EFI_DEVICE_ERROR;
  }

  STEP("ULPI PHY init");
  SetUlpiAndHostMode();
  PhyTuneAndPowerOnReset();

  Status = ConfigureHostPhy();
  if (EFI_ERROR(Status)) {
    DEBUG((EFI_D_ERROR, "UsbOtg: ULPI write failed: %r (PHY unpowered?)\n", Status));
    return Status;
  }

  /* Host port: no device-side 1.5k D+ pull-up (TermSelect), only the 15k pull-downs */
  UlpiWrite(ULPI_FUNC_CTRL_CLR, ULPI_FUNC_TERMSELECT);
  UlpiWrite(ULPI_FUNC_CTRL_SET, ULPI_FUNC_SUSPENDM);

  STEP("host mode");
  /* Same bus setup as LK: AHB burst off, HPROT mode */
  MmioWrite32(USB_SBUSCFG, 0);
  MmioWrite32(USB_AHB_MODE, 0x8);

  SetUlpiAndHostMode();
  Status = UlpiWrite(ULPI_OTG_CTRL_SET, ULPI_OTG_DP_PULLDOWN | ULPI_OTG_DM_PULLDOWN);
  if (EFI_ERROR(Status)) {
    DEBUG((EFI_D_ERROR, "UsbOtg: setting D+/D- pulldowns failed: %r\n", Status));
  }
  MmioAndThenOr32(mOp + OP_PORTSC, ~(UINT32)PORTSC_W1C, PORTSC_PP);

  return EFI_SUCCESS;
}

/*
 * One-shot status 3 s after start: did EhciDxe take the controller, and is
 * there a device on the port.
 */
STATIC VOID
EFIAPI
UsbStatusNotify (
  IN EFI_EVENT  Event,
  IN VOID       *Context
  )
{
  EFI_STATUS  Status;
  VOID        *Hc;
  UINT32      PortSc;
  UINT8       IntSts;

  gBS->CloseEvent(Event);
  Status = gBS->LocateProtocol(&gEfiUsb2HcProtocolGuid, NULL, &Hc);
  PortSc = MmioRead32(mOp + OP_PORTSC);
  IntSts = UlpiRead(ULPI_USB_INT_STS);
  DEBUG((EFI_D_ERROR, "UsbOtg: 3s: USB2HC %r, USBCMD %08x PORTSC %08x (device %u), PHY VBUS %u line %u, boost %a\n",
         Status, MmioRead32(mOp + OP_USBCMD), PortSc, PortSc & 1,
         (IntSts >> 1) & 1, UlpiRead(ULPI_DEBUG) & 3, mBoostOn ? "on" : "off"));
}

/*
 * Called by NonDiscoverablePciDeviceDxe when EhciDxe enables the device.
 * EhciDxe only knows generic EHCI, so keep the ChipIdea specifics in place.
 */
STATIC EFI_STATUS
EFIAPI
EhciChipIdeaInit (
  IN NON_DISCOVERABLE_DEVICE  *This
  )
{
  SetUlpiAndHostMode();
  MmioAndThenOr32(mOp + OP_PORTSC, ~(UINT32)PORTSC_W1C, PORTSC_PP);
  ConfigureHostPhy();
  UlpiWrite(ULPI_OTG_CTRL_SET, ULPI_OTG_DP_PULLDOWN | ULPI_OTG_DM_PULLDOWN);
  UlpiWrite(ULPI_FUNC_CTRL_CLR, ULPI_FUNC_TERMSELECT);
  UlpiWrite(ULPI_FUNC_CTRL_SET, ULPI_FUNC_SUSPENDM);
  UlpiApplyTuning();
  return EFI_SUCCESS;
}

EFI_STATUS
EFIAPI
UsbOtgDxeInitialize (
  IN EFI_HANDLE        ImageHandle,
  IN EFI_SYSTEM_TABLE  *SystemTable
  )
{
  EFI_STATUS  Status;
  INTN        Ret;

  STEP("OTG power (SM5502 + SMB358)");
  StartOtgPower();

  STEP("PHY supplies");
  CheckPhySupply("L10 (1.8V)", PM8226_L10);
  CheckPhySupply("L20 (3.3V)", PM8226_L20);

  STEP("clocks");
  Ret = gClock->clk_get_set_enable("usb_iface_clk", 0, 1);
  if (Ret == 0) {
    Ret = gClock->clk_get_set_enable("usb_core_clk", 75000000, 1);
  }
  if (Ret != 0) {
    DEBUG((EFI_D_ERROR, "UsbOtg: failed to enable clocks (%d)\n", Ret));
    return EFI_DEVICE_ERROR;
  }

  STEP("block reset");
  /* Clean controller (lk2nd left it in fastboot device mode) */
  MmioWrite32(GCC_USB_HS_BCR, 1);
  MicroSecondDelay(10000);
  MmioWrite32(GCC_USB_HS_BCR, 0);
  MicroSecondDelay(10000);

  mOp  = USB_CAP + (MmioRead32(USB_CAP) & 0xFF);
  mLpm = (MmioRead32(USB_HCCPARAMS) & HCCPARAMS_LEN) != 0;
  DEBUG((EFI_D_INFO, "UsbOtg: controller id %08x, caplength %02x, LPM %u\n",
         MmioRead32(USB_ID), MmioRead32(USB_CAP) & 0xFF, mLpm));

  Status = ResetAndConfigure();
  if (EFI_ERROR(Status)) {
    return Status;
  }

  Status = RegisterNonDiscoverableMmioDevice(
             NonDiscoverableDeviceTypeEhci,
             NonDiscoverableDeviceDmaTypeNonCoherent,
             EhciChipIdeaInit,
             NULL,
             1,
             (UINTN)USB_EHCI_BASE,
             (UINTN)USB_EHCI_SIZE
             );
  DEBUG((EFI_ERROR(Status) ? EFI_D_ERROR : EFI_D_INFO,
         "UsbOtg: EHCI registered at 0x%08x: %r\n", (UINT32)USB_EHCI_BASE, Status));

  if (!EFI_ERROR(Status)) {
    if (!EFI_ERROR(gBS->CreateEvent(EVT_TIMER | EVT_NOTIFY_SIGNAL, TPL_CALLBACK,
                                    UsbStatusNotify, NULL, &mUsbStatusEvent))) {
      gBS->SetTimer(mUsbStatusEvent, TimerRelative, 3 * 10000000ULL);
    }
  }

  return EFI_SUCCESS;
}
