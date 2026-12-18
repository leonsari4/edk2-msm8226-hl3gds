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
 *
 * Build 3 (build 2 set the boost bit, but no 5V reached the port) adds what
 * the stock kernel does around the boost:
 *   sm5502_reg_init()                  CHGPUMP_SET = 00, TIMING_SET1 = 04,
 *                                      interrupt masks
 *   smb358_charger_function_control()  THERM_CONTROL_A = F0 (thermistor
 *                                      monitor off), OTHER_CONTROL_A = 11,
 *                                      OTG_TLIM = 3F, before otg_control()
 *   qcom,charging-disabled (stock DT)  PM8226 charger off and running on the
 *                                      battery, so it cannot load the boost
 * and Samsung's order: MUIC route first, then the boost.  The SMB358 and
 * PM8226 registers changed for OTG are restored when the adapter goes.
 * The result is shown in the pinned "USB OTG" status row; the registers
 * that tell where the 5V stops are printed after every switch-on.
 *
 * Build 5 (build 4: boost on with Samsung's exact register values, still
 * no 5V; SMB358 interrupt status F = 0x10) reads why: bit 4 of status F is
 * the real-time state of "otg_batt_uv" (OTG battery under-voltage, Qualcomm
 * smb358-charger.c), i.e. the charger refuses the boost because the battery
 * is below its OTG limit (OTG_TLIM bits 1:0 = 11 = 3.3 V, Samsung's
 * comment).  That is decoded and shown in the status row, together with
 * the battery voltage, read from the PM8226 voltage ADC the way the hl3gds
 * kernel's qpnp-adc-voltage.c does it (VBAT_SNS, VPH_PWR, USB_IN; absolute
 * calibration against the 1.25 V and buffered 625 mV references).
 * Lines that only repeat what the status row says are no longer printed,
 * so the 13-row screen log keeps the ones that matter.
 */

#include <PiDxe.h>
#include <Library/LKEnvLib.h>
#include <Library/FrameBufferSerialPortLib.h>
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

/* PM8226 internal charger (SPMI SID 0; stock DT qcom,charger: chgr@1000,
   bat-if@1200, usb-chgpth@1300; registers from qpnp-charger.c) */
#define PM_CHGR_BASE               0x01000
#define PM_BAT_IF_BASE             0x01200
#define PM_USB_CHGPTH_BASE         0x01300
#define PM_PERPH_SUBTYPE           0x05
#define PM_INT_RT_STS              0x10
#define PM_CHGR_CHG_CTRL           0x49
#define   PM_CHGR_CHG_EN           BIT7
#define   PM_CHGR_ON_BAT_FORCE     BIT0
#define   PM_BATT_PRES             BIT0 /* BAT_IF INT_RT_STS */
#define PM_USB_CHGPTH_STATUS       0x09
#define   PM_USB_VALID             BIT7

/*
 * PM8226 voltage ADC VADC1_USR (SPMI SID 0, stock DT vadc@3100), programmed
 * as the hl3gds kernel's qpnp-adc-voltage.c does it: normal mode with both
 * trims, decimation type 2 (as its calibration), no settle delay, one
 * sample, end of conversion polled (qcom,vadc-poll-eoc).
 */
#define PMADC_BASE                 0x03100
#define PMADC_STATUS1              0x08
#define   PMADC_STATUS1_REQ_EOC    0x03 /* REQ_STS bit 1, EOC bit 0 */
#define   PMADC_STATUS1_EOC        0x01
#define PMADC_MODE_CTL             0x40
#define   PMADC_MODE_NORMAL_TRIM   0x03 /* normal mode, AMUX_TRIM_EN, ADC_TRIM_EN */
#define PMADC_EN_CTL1              0x46
#define   PMADC_EN                 BIT7
#define PMADC_CH_SEL_CTL           0x48
#define PMADC_DIG_PARAM            0x50
#define   PMADC_DECIMATION_TYPE2   (1 << 3)
#define PMADC_HW_SETTLE_DELAY      0x51
#define PMADC_CONV_REQ             0x52
#define   PMADC_CONV_REQ_SET       BIT7
#define PMADC_FAST_AVG_CTL         0x5A
#define PMADC_DATA0                0x60
#define PMADC_DATA1                0x61
#define PMADC_CODE_MIN             0x6000 /* qpnp_vadc_check_result () clamps to these */
#define PMADC_CODE_MAX             0xA800
#define PMADC_POLL_MS              40     /* the kernel: 20 polls, 2 ms apart */
#define PMADC_REF_625_UV           625000
#define PMADC_SLOPE_MIN            0x100  /* 1.25 V code - 625 mV code, sanity */
/* stock DT channels; qcom,pre-div-channel-scaling 1 = 1/3, 4 = 1/20 */
#define PMADC_CH_USB_IN            0x00   /* usb_in, 1/20 */
#define PMADC_CH_VBAT_SNS          0x06   /* vbat_sns, 1/3 */
#define PMADC_CH_VPH_PWR           0x07   /* vph_pwr, 1/3 */
#define PMADC_CH_REF_625MV         0x09   /* ref_625mv */
#define PMADC_CH_REF_1250MV        0x0A   /* ref_1250v */
#define PMADC_CH_REF_BUF_625MV     0x0C   /* ref_buf_625mv: the kernel's 625 mV
                                             reference when the DT lists it */
#define BATTERY_REFRESH_TICKS      20     /* status row battery: every 10 s */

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
/* sm5502_reg_init() (its CONTROL write is left to the routing above) */
#define SM5502_INT_MASK1           0x05
#define SM5502_INT_MASK2           0x06
#define SM5502_TIMING_SET1         0x08
#define SM5502_CHGPUMP_SET         0x3A
#define SM5502_INIT_INT_MASK1      0x5C
#define SM5502_INIT_INT_MASK2      0x20
#define SM5502_INIT_TIMING_SET1    0x04 /* ID ADC detection time 300 ms */
#define SM5502_INIT_CHGPUMP_SET    0x00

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
/* Interrupt status E / F: two bits per source, real-time status (even bit)
   and latched (odd bit); Qualcomm smb358-charger.c: IRQ_E_INPUT_UV_BIT
   BIT(0); IRQ_F_OTG_BATT_FAIL_BIT BIT(4) ("otg_batt_uv"), IRQ_F_OTG_OC_BIT
   BIT(6) ("otg_oc") */
#define SMB358_IRQ_E               0x39
#define   SMB358_IRQE_USBIN_UV     BIT0
#define SMB358_IRQ_F               0x3A
#define   SMB358_IRQF_OTG_BATT_UV  BIT4
#define   SMB358_IRQF_OTG_OC       BIT6
#define SMB358_THERM_CONTROL_A     0x07
/* smb358_charger_function_control() with a cable that is not the battery
   (OTG included), before smb358_charger_otg_control() */
#define SMB358_OTG_THERM_A         0xF0 /* thermistor monitor off */
#define SMB358_OTG_OTHER_A         0x11 /* RID off, OTG by I2C, SYSOK 2.5 V */
#define SMB358_OTG_TLIM_START      0x3F
#define SMB358_OTG_TLIM_LIMIT      0x0C /* OTG current limit; 00 = 250 mA */
#define SMB358_OTG_TLIM_500MA      0x84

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
STATIC BOOLEAN       mMuicOtg;          /* D+/D-/VBUS routed for OTG */
STATIC BOOLEAN       mControllerReady;  /* clocks on: PORTSC can be read */
STATIC BOOLEAN       mControllerFailed;
STATIC EFI_STATUS    mBoostStatus = EFI_SUCCESS;
STATIC BOOLEAN       mPortVbus;         /* MUIC sees 5V at the connector */
STATIC BOOLEAN       mPmicChecked;
STATIC BOOLEAN       mPmicOk;
STATIC BOOLEAN       mPmicHeld;
STATIC UINT8         mPmicChgCtrl;      /* CHG_CTRL before OTG */
STATIC BOOLEAN       mSmbSaved;
STATIC UINT8         mSmbSave[5];
STATIC CHAR8         mUsbRow[FBCON_COLUMNS_MAX];
STATIC BOOLEAN       mAdcCalibrated;
STATIC UINT16        mAdcRef625;
STATIC UINT16        mAdcRef1250;
STATIC UINT8         mAdcRef625Channel;
STATIC UINT32        mVbatMv;           /* last battery reading, 0 = none */
STATIC UINT32        mVbatBeforeMv;     /* battery just before the boost */
STATIC UINTN         mBatteryTicks;
STATIC BOOLEAN       mOtgBattLow;       /* SMB358: battery under the OTG limit */
STATIC BOOLEAN       mOtgOverCurrent;   /* SMB358: OTG over-current */

/* SMB358 registers changed for OTG: saved before, written back in this
   order afterwards (the non-volatile ones while writes are still allowed) */
STATIC CONST UINT8   mSmbSaveRegs[5] = {
  SMB358_OTG_TLIM_THERM, SMB358_OTHER_CONTROL_A, SMB358_THERM_CONTROL_A,
  SMB358_COMMAND_B, SMB358_COMMAND_A
};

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

/*
 * PMIC registers.  The keypad reads the power key through the same SPMI
 * arbiter from a TPL_NOTIFY timer; at TPL_NOTIFY here the two transactions
 * cannot interleave.
 */
STATIC UINT8
PmRead (
  IN UINT32  Addr
  )
{
  EFI_TPL OldTpl;
  UINT8   Val;

  OldTpl = gBS->RaiseTPL(TPL_NOTIFY);
  Val    = gPm8x41->pm8x41_reg_read(Addr);
  gBS->RestoreTPL(OldTpl);
  return Val;
}

STATIC VOID
PmWrite (
  IN UINT32  Addr,
  IN UINT8   Val
  )
{
  EFI_TPL OldTpl;

  OldTpl = gBS->RaiseTPL(TPL_NOTIFY);
  gPm8x41->pm8x41_reg_write(Addr, Val);
  gBS->RestoreTPL(OldTpl);
}

/*
 * One conversion of the PM8226 voltage ADC (qpnp_vadc_configure (), then
 * EOC polled and DATA0/DATA1 read as qpnp_vadc_read_conversion_result ()).
 */
STATIC EFI_STATUS
AdcConvert (
  IN  UINT8   Channel,
  OUT UINT16  *Code
  )
{
  UINTN   Ms;
  UINT8   Status1 = 0;
  UINT8   Lsb;
  UINT8   Msb;
  UINT16  Value;

  PmWrite(PMADC_BASE + PMADC_MODE_CTL, PMADC_MODE_NORMAL_TRIM);
  PmWrite(PMADC_BASE + PMADC_CH_SEL_CTL, Channel);
  PmWrite(PMADC_BASE + PMADC_DIG_PARAM, PMADC_DECIMATION_TYPE2);
  PmWrite(PMADC_BASE + PMADC_HW_SETTLE_DELAY, 0);
  PmWrite(PMADC_BASE + PMADC_FAST_AVG_CTL, 0);
  PmWrite(PMADC_BASE + PMADC_EN_CTL1, PMADC_EN);
  PmWrite(PMADC_BASE + PMADC_CONV_REQ, PMADC_CONV_REQ_SET);

  for (Ms = 0; Ms < PMADC_POLL_MS; Ms++) {
    MicroSecondDelay(1000);
    Status1 = PmRead(PMADC_BASE + PMADC_STATUS1) & PMADC_STATUS1_REQ_EOC;
    if (Status1 == PMADC_STATUS1_EOC) {
      break;
    }
  }
  if (Status1 != PMADC_STATUS1_EOC) {
    PmWrite(PMADC_BASE + PMADC_EN_CTL1, 0);
    return EFI_TIMEOUT;
  }

  Lsb = PmRead(PMADC_BASE + PMADC_DATA0);
  Msb = PmRead(PMADC_BASE + PMADC_DATA1);
  PmWrite(PMADC_BASE + PMADC_EN_CTL1, 0);

  Value = (UINT16)((Msb << 8) | Lsb);
  if (Value < PMADC_CODE_MIN) {
    Value = PMADC_CODE_MIN;
  } else if (Value > PMADC_CODE_MAX) {
    Value = PMADC_CODE_MAX;
  }
  *Code = Value;
  return EFI_SUCCESS;
}

/*
 * Absolute calibration once (qpnp_vadc_calib_device ()): the codes of the
 * 1.25 V reference and of the buffered 625 mV one (the plain 625 mV one if
 * the buffered one gives no usable slope).
 */
STATIC EFI_STATUS
AdcCalibrate (
  VOID
  )
{
  STATIC CONST UINT8 Ref625[2] = { PMADC_CH_REF_BUF_625MV, PMADC_CH_REF_625MV };
  EFI_STATUS Status;
  UINTN      Index;

  if (mAdcCalibrated) {
    return EFI_SUCCESS;
  }

  Status = AdcConvert(PMADC_CH_REF_1250MV, &mAdcRef1250);
  if (EFI_ERROR(Status)) {
    return Status;
  }
  for (Index = 0; Index < ARRAY_SIZE(Ref625); Index++) {
    Status = AdcConvert(Ref625[Index], &mAdcRef625);
    if (!EFI_ERROR(Status) && (mAdcRef1250 >= mAdcRef625 + PMADC_SLOPE_MIN)) {
      mAdcRef625Channel = Ref625[Index];
      mAdcCalibrated    = TRUE;
      return EFI_SUCCESS;
    }
  }
  return EFI_ERROR(Status) ? Status : EFI_DEVICE_ERROR;
}

/*
 * Millivolts at the input of a channel whose prescaler divides by
 * Prescale: qpnp_adc_scale_default () with absolute calibration,
 *   uV = (code - code625) * 625000 / (code1250 - code625) + 625000,
 * then times Prescale.
 */
STATIC EFI_STATUS
AdcReadMv (
  IN  UINT8   Channel,
  IN  UINT32  Prescale,
  OUT UINT32  *Mv
  )
{
  EFI_STATUS Status;
  UINT16     Code;
  UINT32     Span;
  UINT64     Delta;
  UINT32     Uv;

  Status = AdcCalibrate();
  if (!EFI_ERROR(Status)) {
    Status = AdcConvert(Channel, &Code);
  }
  if (EFI_ERROR(Status)) {
    return Status;
  }

  Span = (UINT32)(mAdcRef1250 - mAdcRef625);
  if (Code >= mAdcRef625) {
    Delta = DivU64x32(MultU64x32((UINT64)(Code - mAdcRef625), PMADC_REF_625_UV), Span);
    Uv    = PMADC_REF_625_UV + (UINT32)Delta;
  } else {
    Delta = DivU64x32(MultU64x32((UINT64)(mAdcRef625 - Code), PMADC_REF_625_UV), Span);
    Uv    = (Delta >= PMADC_REF_625_UV) ? 0 : (PMADC_REF_625_UV - (UINT32)Delta);
  }
  *Mv = (UINT32)DivU64x32(MultU64x32(Uv, Prescale), 1000);
  return EFI_SUCCESS;
}

/* "%u.%02u V" arguments for a millivolt value */
#define MV_TO_V(Mv)  (UINT32)((Mv) / 1000), (UINT32)(((Mv) % 1000) / 10)

STATIC EFI_STATUS
ReadBatteryMv (
  OUT UINT32  *Mv
  )
{
  return AdcReadMv(PMADC_CH_VBAT_SNS, 3, Mv);
}

/* Boot: battery, system rail (VPH_PWR) and the PM8226 USB_IN pin. */
STATIC VOID
LogSupplies (
  VOID
  )
{
  UINT32     Vbat  = 0;
  UINT32     Vph   = 0;
  UINT32     UsbIn = 0;
  EFI_STATUS Status;

  Status = ReadBatteryMv(&Vbat);
  if (!EFI_ERROR(Status)) {
    Status = AdcReadMv(PMADC_CH_VPH_PWR, 3, &Vph);
  }
  if (!EFI_ERROR(Status)) {
    Status = AdcReadMv(PMADC_CH_USB_IN, 20, &UsbIn);
  }
  DEBUG((EFI_D_INFO, "UsbOtg: ADC refs %04x (ch %02x) %04x\n",
         mAdcRef625, mAdcRef625Channel, mAdcRef1250));
  if (EFI_ERROR(Status)) {
    DEBUG((EFI_D_ERROR, "UsbOtg: PM8226 ADC failed: %r (refs %04x %04x)\n",
           Status, mAdcRef625, mAdcRef1250));
    return;
  }
  mVbatMv = Vbat;
  DEBUG((EFI_D_ERROR, "UsbOtg: battery %u.%02u V, VPH %u.%02u V, USB_IN %u.%02u V\n",
         MV_TO_V(Vbat), MV_TO_V(Vph), MV_TO_V(UsbIn)));
}

/* Read-only report of a PHY supply; switch it on if it is off. */
STATIC VOID
CheckPhySupply (
  IN CONST CHAR8  *Name,
  IN UINT32       Ldo
  )
{
  UINT8 St   = PmRead(Ldo + LDO_STATUS);
  UINT8 En   = PmRead(Ldo + LDO_ENABLE);
  UINT8 Vset = PmRead(Ldo + LDO_VSET);

  DEBUG((EFI_D_INFO, "UsbOtg: %a status %02x enable %02x vset %02x\n", Name, St, En, Vset));
  if (En & LDO_ENABLE_BIT) {
    return;
  }

  PmWrite(Ldo + LDO_ENABLE, En | LDO_ENABLE_BIT);
  MicroSecondDelay(1000);
  En = PmRead(Ldo + LDO_ENABLE);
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

  if (!EFI_ERROR(Status)) {
    mMuicOtg = Otg;
  } else {
    DEBUG((EFI_D_ERROR, "UsbOtg: MUIC %a routing failed: %r\n", Otg ? "OTG" : "idle", Status));
  }

  MicroSecondDelay(10000);
  DumpMuic(Otg ? "otg " : "idle");
  return Status;
}

/* sm5502_reg_init(), except CONTROL: switching is set when an adapter is seen */
STATIC VOID
MuicInit (
  VOID
  )
{
  UINT8      Pump   = 0xEE;
  UINT8      Timing = 0xEE;
  EFI_STATUS Status;

  I2cReadReg(SM5502_ADDR, SM5502_CHGPUMP_SET, &Pump);
  I2cReadReg(SM5502_ADDR, SM5502_TIMING_SET1, &Timing);

  Status = I2cWriteReg(SM5502_ADDR, SM5502_INT_MASK1, SM5502_INIT_INT_MASK1);
  if (!EFI_ERROR(Status)) {
    Status = I2cWriteReg(SM5502_ADDR, SM5502_INT_MASK2, SM5502_INIT_INT_MASK2);
  }
  if (!EFI_ERROR(Status)) {
    Status = I2cWriteReg(SM5502_ADDR, SM5502_TIMING_SET1, SM5502_INIT_TIMING_SET1);
  }
  if (!EFI_ERROR(Status)) {
    Status = I2cWriteReg(SM5502_ADDR, SM5502_CHGPUMP_SET, SM5502_INIT_CHGPUMP_SET);
  }
  DEBUG((EFI_ERROR(Status) ? EFI_D_ERROR : EFI_D_INFO,
         "UsbOtg: MUIC init as stock: pump %02x timing %02x -> %02x %02x: %r\n",
         Pump, Timing, SM5502_INIT_CHGPUMP_SET, SM5502_INIT_TIMING_SET1, Status));
}

/* The PM8226 charger blocks are the expected ones (qpnp-charger subtypes) */
STATIC BOOLEAN
PmicChargerKnown (
  VOID
  )
{
  UINT8 Chgr;
  UINT8 BatIf;
  UINT8 UsbPth;

  if (!mPmicChecked) {
    mPmicChecked = TRUE;
    Chgr   = PmRead(PM_CHGR_BASE + PM_PERPH_SUBTYPE);
    BatIf  = PmRead(PM_BAT_IF_BASE + PM_PERPH_SUBTYPE);
    UsbPth = PmRead(PM_USB_CHGPTH_BASE + PM_PERPH_SUBTYPE);
    mPmicOk = ((Chgr == 0x01) || (Chgr == 0x31) || (Chgr == 0x41)) &&
              ((BatIf == 0x03) || (BatIf == 0x33)) &&
              ((UsbPth == 0x04) || (UsbPth == 0x34));
    if (!mPmicOk) {
      DEBUG((EFI_D_ERROR, "UsbOtg: PM8226 charger subtypes %02x %02x %02x unexpected, left alone\n",
             Chgr, BatIf, UsbPth));
    }
  }
  return mPmicOk;
}

/*
 * Stock DT: qcom,charging-disabled.  qpnp-charger then keeps CHG_EN off and
 * ON_BAT_FORCE on (with a battery present), so the PM8226 charger never
 * draws from VBUS.  The same while our boost drives VBUS; restored after.
 */
STATIC VOID
PmicChargerHold (
  IN BOOLEAN  Hold
  )
{
  UINT8 Val;

  if (!PmicChargerKnown()) {
    return;
  }

  if (Hold && !mPmicHeld) {
    mPmicChgCtrl = PmRead(PM_CHGR_BASE + PM_CHGR_CHG_CTRL);
    Val = (UINT8)(mPmicChgCtrl & ~PM_CHGR_CHG_EN);
    if ((PmRead(PM_BAT_IF_BASE + PM_INT_RT_STS) & PM_BATT_PRES) != 0) {
      Val |= PM_CHGR_ON_BAT_FORCE;
    }
    PmWrite(PM_CHGR_BASE + PM_CHGR_CHG_CTRL, Val);
    mPmicHeld = TRUE;
    DEBUG((EFI_D_INFO, "UsbOtg: PM8226 charger off as stock: chg_ctrl %02x -> %02x\n",
           mPmicChgCtrl, PmRead(PM_CHGR_BASE + PM_CHGR_CHG_CTRL)));
  } else if (!Hold && mPmicHeld) {
    PmWrite(PM_CHGR_BASE + PM_CHGR_CHG_CTRL, mPmicChgCtrl);
    mPmicHeld = FALSE;
  }
}

/* Write back the SMB358 registers changed for OTG, with OTG off. */
STATIC VOID
SmbRestore (
  VOID
  )
{
  UINTN Index;
  UINT8 Val;

  if (!mSmbSaved) {
    return;
  }
  for (Index = 0; Index < ARRAY_SIZE(mSmbSaveRegs); Index++) {
    Val = mSmbSave[Index];
    if (mSmbSaveRegs[Index] == SMB358_COMMAND_A) {
      Val &= (UINT8)~SMB358_CMDA_OTG_EN;
    }
    I2cWriteReg(SMB358_ADDR, mSmbSaveRegs[Index], Val);
  }
  mSmbSaved = FALSE;
}

/*
 * Stock order with an OTG cable: smb358_charger_function_control() allows
 * volatile writes and sets THERM_CONTROL_A = F0, OTHER_CONTROL_A = 11 (OTG
 * controlled by I2C) and OTG_TLIM = 3F; smb358_charger_otg_control() then
 * sets the OTG limit to 250 mA, OTG enable, COMMAND_B = 0, limit 500 mA.
 * The charge settings of function_control() (charge current, float voltage
 * and so on) are not touched.
 */
STATIC EFI_STATUS
SetOtgBoost (
  IN BOOLEAN  On
  )
{
  EFI_STATUS Status = EFI_SUCCESS;
  UINTN      Index;
  UINT8      CmdA = 0;

  if (On == mBoostOn) {
    return EFI_SUCCESS;
  }

  if (On) {
    if (!mSmbSaved) {
      for (Index = 0; (Index < ARRAY_SIZE(mSmbSaveRegs)) && !EFI_ERROR(Status); Index++) {
        Status = I2cReadReg(SMB358_ADDR, mSmbSaveRegs[Index], &mSmbSave[Index]);
      }
      if (EFI_ERROR(Status)) {
        DEBUG((EFI_D_ERROR, "UsbOtg: SMB358 not answering (%r), no 5V\n", Status));
        return Status;
      }
      mSmbSaved = TRUE;
    }

    Status = I2cUpdateReg(SMB358_ADDR, SMB358_COMMAND_A, 0, SMB358_CMDA_VOLATILE_WR);
    if (!EFI_ERROR(Status)) {
      Status = I2cWriteReg(SMB358_ADDR, SMB358_THERM_CONTROL_A, SMB358_OTG_THERM_A);
    }
    if (!EFI_ERROR(Status)) {
      Status = I2cWriteReg(SMB358_ADDR, SMB358_OTHER_CONTROL_A, SMB358_OTG_OTHER_A);
    }
    if (!EFI_ERROR(Status)) {
      Status = I2cWriteReg(SMB358_ADDR, SMB358_OTG_TLIM_THERM, SMB358_OTG_TLIM_START);
    }
    if (!EFI_ERROR(Status)) {
      Status = I2cUpdateReg(SMB358_ADDR, SMB358_OTG_TLIM_THERM, SMB358_OTG_TLIM_LIMIT, 0);
    }
    if (!EFI_ERROR(Status)) {
      Status = I2cUpdateReg(SMB358_ADDR, SMB358_COMMAND_A, 0, SMB358_CMDA_OTG_EN);
    }
    if (!EFI_ERROR(Status)) {
      Status = I2cWriteReg(SMB358_ADDR, SMB358_COMMAND_B, 0x00);
    }
    if (!EFI_ERROR(Status)) {
      Status = I2cUpdateReg(SMB358_ADDR, SMB358_OTG_TLIM_THERM, 0, SMB358_OTG_TLIM_500MA);
    }
    if (EFI_ERROR(Status)) {
      /* never leave a half-done setup behind */
      I2cUpdateReg(SMB358_ADDR, SMB358_COMMAND_A, SMB358_CMDA_OTG_EN, 0);
      SmbRestore();
    }
  } else {
    Status = I2cUpdateReg(SMB358_ADDR, SMB358_COMMAND_A, SMB358_CMDA_OTG_EN, 0);
    SmbRestore();
  }

  MicroSecondDelay(20000);
  I2cReadReg(SMB358_ADDR, SMB358_COMMAND_A, &CmdA);
  DEBUG((EFI_D_ERROR, "UsbOtg: SMB358 OTG boost %a: %r (command_a %02x)\n",
         On ? "on" : "off", Status, CmdA));

  if (!EFI_ERROR(Status)) {
    mBoostOn = On;
  }
  return Status;
}

/*
 * After a switch-on: where does the 5V stop?  SMB358 settings, interrupt
 * and status registers; MUIC switches and its VBUS detector (connector
 * side); PM8226 USB_IN valid and charger control.
 */
STATIC VOID
ReportOtgPower (
  VOID
  )
{
  STATIC CONST UINT8 SmbRegs[] = {
    0x30, 0x31, 0x07, 0x09, 0x0A,              /* settings */
    0x35, 0x36, 0x37, 0x38, 0x39, 0x3A,        /* interrupt status A-F */
    0x3B, 0x3C, 0x3D, 0x3E, 0x3F               /* status A-E */
  };
  STATIC CONST UINT8 MuicRegs[] = {
    SM5502_MANUAL_SW1, SM5502_CONTROL, SM5502_VBUSINVALID, SM5502_CHGPUMP_SET
  };
  UINT8  Smb[ARRAY_SIZE(SmbRegs)];
  UINT8  Muic[ARRAY_SIZE(MuicRegs)];
  UINT8  PmUsb = 0xEE;
  UINT8  PmChg = 0xEE;
  UINTN  Index;
  UINT32 Vbat  = 0;
  UINT32 UsbIn = 0;

  for (Index = 0; Index < ARRAY_SIZE(SmbRegs); Index++) {
    if (EFI_ERROR(I2cReadReg(SMB358_ADDR, SmbRegs[Index], &Smb[Index]))) {
      Smb[Index] = 0xEE;
    }
  }
  for (Index = 0; Index < ARRAY_SIZE(MuicRegs); Index++) {
    if (EFI_ERROR(I2cReadReg(SM5502_ADDR, MuicRegs[Index], &Muic[Index]))) {
      Muic[Index] = 0xEE;
    }
  }
  if (PmicChargerKnown()) {
    PmUsb = PmRead(PM_USB_CHGPTH_BASE + PM_USB_CHGPTH_STATUS);
    PmChg = PmRead(PM_CHGR_BASE + PM_CHGR_CHG_CTRL);
  }

  mPortVbus = (Muic[2] != 0xEE) && ((Muic[2] & SM5502_VBUSIN_VALID) != 0);

  DEBUG((EFI_D_ERROR, "OTG SMB 30:%02x 31:%02x 07:%02x 09:%02x 0A:%02x\n",
         Smb[0], Smb[1], Smb[2], Smb[3], Smb[4]));
  DEBUG((EFI_D_ERROR, "OTG SMB irq %02x %02x %02x %02x %02x %02x st %02x %02x %02x %02x %02x\n",
         Smb[5], Smb[6], Smb[7], Smb[8], Smb[9], Smb[10],
         Smb[11], Smb[12], Smb[13], Smb[14], Smb[15]));
  DEBUG((EFI_D_ERROR, "OTG MUIC sw %02x ctl %02x vbus %02x pump %02x, PMIC usb %02x chg %02x\n",
         Muic[0], Muic[1], Muic[2], Muic[3], PmUsb, PmChg));

  /* Battery now (and just before the boost) and the PM8226 USB_IN pin */
  if (!EFI_ERROR(ReadBatteryMv(&Vbat)) &&
      !EFI_ERROR(AdcReadMv(PMADC_CH_USB_IN, 20, &UsbIn))) {
    mVbatMv = Vbat;
    DEBUG((EFI_D_ERROR, "OTG: battery %u.%02u V (%u.%02u V before), USB_IN %u.%02u V\n",
           MV_TO_V(Vbat), MV_TO_V(mVbatBeforeMv), MV_TO_V(UsbIn)));
  }

  /* Why the SMB358 gives no 5V: real-time bits of interrupt status F */
  mOtgBattLow     = (Smb[10] != 0xEE) && ((Smb[10] & SMB358_IRQF_OTG_BATT_UV) != 0);
  mOtgOverCurrent = (Smb[10] != 0xEE) && ((Smb[10] & SMB358_IRQF_OTG_OC) != 0);
  if (mOtgBattLow) {
    DEBUG((EFI_D_ERROR, "OTG: SMB358 refuses 5V: battery under its 3.3 V OTG limit\n"));
  }
  if (mOtgOverCurrent) {
    DEBUG((EFI_D_ERROR, "OTG: SMB358 reports OTG over-current\n"));
  }
  if (!mOtgBattLow && !mOtgOverCurrent && (Smb[9] != 0xEE) &&
      ((Smb[9] & SMB358_IRQE_USBIN_UV) != 0) && !mPortVbus) {
    DEBUG((EFI_D_ERROR, "OTG: SMB358 input under-voltage: the boost gives no 5V\n"));
  }
}

/* Pinned "USB OTG" status row; drawn only when the text changes. */
STATIC VOID
SetUsbRow (
  IN BOOLEAN      Warn,
  IN CONST CHAR8  *Text
  )
{
  if (AsciiStrCmp(Text, mUsbRow) == 0) {
    return;
  }
  AsciiStrCpyS(mUsbRow, sizeof(mUsbRow), Text);
  if (Warn) {
    DEBUG((EFI_D_ERROR, FBCON_STATUS_WARN (FBCON_ROW_USB) "%a\n", Text));
  } else {
    DEBUG((EFI_D_ERROR, FBCON_STATUS_ONLY (FBCON_ROW_USB) "%a\n", Text));
  }
}

/* Status row from the current state; ExternalVbus only with the boost off. */
STATIC VOID
UpdateUsbRow (
  IN BOOLEAN  Adapter,
  IN BOOLEAN  ExternalVbus
  )
{
  CHAR8       Text[FBCON_COLUMNS_MAX];
  CONST CHAR8 *Device = "-";

  if (mControllerFailed) {
    return;     /* that row stays */
  }
  if (mControllerReady) {
    Device = ((MmioRead32(mOp + OP_PORTSC) & BIT0) != 0) ? "yes" : "no";
  }

  if (!Adapter) {
    if ((mVbatMv != 0) && ExternalVbus) {
      AsciiSPrint(Text, sizeof(Text), "USB OTG: PC/charger cable in; battery %u.%02u V",
                  MV_TO_V(mVbatMv));
      SetUsbRow(FALSE, Text);
    } else if (mVbatMv != 0) {
      AsciiSPrint(Text, sizeof(Text), "USB OTG: no adapter (plug in any time); battery %u.%02u V",
                  MV_TO_V(mVbatMv));
      SetUsbRow(FALSE, Text);
    } else {
      SetUsbRow(FALSE, ExternalVbus ? "USB OTG: PC/charger cable in, no OTG adapter" :
                                      "USB OTG: no adapter (plug it in any time)");
    }
  } else if (!mBoostOn) {
    if (ExternalVbus) {
      AsciiSPrint(Text, sizeof(Text), "USB OTG: adapter with own 5V; device: %a", Device);
      SetUsbRow(FALSE, Text);
    } else {
      AsciiSPrint(Text, sizeof(Text), "USB OTG: adapter in, 5V boost failed (%r)", mBoostStatus);
      SetUsbRow(TRUE, Text);
    }
  } else if (mPortVbus) {
    AsciiSPrint(Text, sizeof(Text), "USB OTG: 5V on at the port; device: %a", Device);
    SetUsbRow(FALSE, Text);
  } else if (mOtgBattLow) {
    if (mVbatMv != 0) {
      AsciiSPrint(Text, sizeof(Text), "USB OTG: battery too low for OTG (%u.%02u V): charge it",
                  MV_TO_V(mVbatMv));
      SetUsbRow(TRUE, Text);
    } else {
      SetUsbRow(TRUE, "USB OTG: battery too low for OTG: charge it");
    }
  } else if (mOtgOverCurrent) {
    SetUsbRow(TRUE, "USB OTG: SMB358 OTG over-current (see log)");
  } else {
    SetUsbRow(TRUE, "USB OTG: boost on, MUIC sees no 5V (see log)");
  }
}

/* Adapter plugged in, no outside 5V: route, PM8226 charger off, boost. */
STATIC VOID
OtgPowerOn (
  VOID
  )
{
  RouteMuic(TRUE);
  if (EFI_ERROR(ReadBatteryMv(&mVbatBeforeMv))) {
    mVbatBeforeMv = 0;
  }
  PmicChargerHold(TRUE);
  mBoostStatus = SetOtgBoost(TRUE);
  if (EFI_ERROR(mBoostStatus)) {
    PmicChargerHold(FALSE);
  }
  /* attached devices power up */
  MicroSecondDelay(100000);
  ReportOtgPower();
}

STATIC VOID
OtgPowerOff (
  VOID
  )
{
  SetOtgBoost(FALSE);
  if (!mBoostOn) {
    PmicChargerHold(FALSE);
  }
  RouteMuic(FALSE);
  mPortVbus       = FALSE;
  mOtgBattLow     = FALSE;
  mOtgOverCurrent = FALSE;
}

/*
 * Every 500 ms: an ID ADC of 0 seen twice in a row means an OTG adapter.
 * While the boost is on, VBUS reads our own 5V, so only the ADC decides
 * when to switch it off again; the VBUS reading then tells whether the 5V
 * is still at the port.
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
  UINT32  Vbat;

  if (++mBatteryTicks >= BATTERY_REFRESH_TICKS) {
    mBatteryTicks = 0;
    if (!EFI_ERROR(ReadBatteryMv(&Vbat))) {
      mVbatMv = Vbat;
    }
  }

  if (!mBusOk || EFI_ERROR(ReadMuicAdc(&Adc))) {
    return;
  }
  if (EFI_ERROR(ReadExternalVbus(&Vbus))) {
    Vbus = FALSE;
  }

  /* Act only on a value seen twice in a row (plug bounce) */
  if (Adc != mLastAdc) {
    mLastAdc    = Adc;
    mAdcHandled = FALSE;
    return;
  }

  if (!mAdcHandled) {
    mAdcHandled = TRUE;
    if ((Adc == SM5502_ADC_OTG) && !mBoostOn) {
      if (Vbus) {
        /* Powered OTG hub / Y-cable drives VBUS itself: only route D+/D- */
        DEBUG((EFI_D_ERROR, "UsbOtg: OTG adapter with external VBUS, boost stays off\n"));
        RouteMuic(TRUE);
      } else {
        DEBUG((EFI_D_ERROR, "UsbOtg: OTG adapter attached (MUIC ADC %02x)\n", Adc));
        OtgPowerOn();
      }
    } else if (Adc != SM5502_ADC_OTG) {
      if (mBoostOn) {
        DEBUG((EFI_D_ERROR, "UsbOtg: OTG adapter removed (MUIC ADC %02x)\n", Adc));
        OtgPowerOff();
      } else if (mMuicOtg) {
        DEBUG((EFI_D_ERROR, "UsbOtg: OTG adapter removed (MUIC ADC %02x)\n", Adc));
        RouteMuic(FALSE);
      }
    }
  } else if (mBoostOn) {
    if (mPortVbus && !Vbus) {
      DEBUG((EFI_D_ERROR, "UsbOtg: the 5V at the port went away\n"));
      ReportOtgPower();
    } else {
      mPortVbus = Vbus;
    }
  }

  UpdateUsbRow((Adc == SM5502_ADC_OTG), mBoostOn ? FALSE : Vbus);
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

  /* PM8226 ADC, independent of the I2C bus below */
  LogSupplies();

  GpioI2cInit(&mBus);
  MicroSecondDelay(100);

  Status = I2cReadReg(SM5502_ADDR, SM5502_DEVICE_ID, &Id);
  DEBUG((EFI_ERROR(Status) ? EFI_D_ERROR : EFI_D_INFO, "UsbOtg: I2C GPIO %u/%u: SM5502 id %02x (%r)\n",
         PMIC_I2C_SDA, PMIC_I2C_SCL, Id, Status));
  if (EFI_ERROR(Status)) {
    DEBUG((EFI_D_ERROR, "UsbOtg: MUIC not answering, no OTG power control\n"));
    SetUsbRow(TRUE, "USB OTG: MUIC not answering - no 5V control");
    return;
  }
  mBusOk = TRUE;
  DumpMuic("boot");
  MuicInit();

  AdcStatus  = ReadMuicAdc(&Adc);
  VbusStatus = ReadExternalVbus(&Vbus);
  DEBUG((EFI_D_INFO, "UsbOtg: ID ADC %02x%a, external VBUS %u\n", Adc,
         (Adc == SM5502_ADC_OTG) ? " = OTG adapter" :
         (Adc == SM5502_ADC_OPEN) ? " = no adapter" : "", Vbus));

  if (!EFI_ERROR(AdcStatus) && !EFI_ERROR(VbusStatus) && (Adc == SM5502_ADC_OTG)) {
    if (Vbus) {
      DEBUG((EFI_D_ERROR, "UsbOtg: external VBUS present, boost stays off\n"));
      RouteMuic(TRUE);
    } else {
      OtgPowerOn();
    }
  } else {
    DEBUG((EFI_D_INFO, "UsbOtg: no OTG adapter yet; plug it in any time\n"));
  }
  UpdateUsbRow((Adc == SM5502_ADC_OTG), mBoostOn ? FALSE : Vbus);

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
  DEBUG(((EFI_ERROR(Status) || mBoostOn || ((PortSc & 1) != 0)) ? EFI_D_ERROR : EFI_D_INFO,
         "UsbOtg: 3s: USB2HC %r, USBCMD %08x PORTSC %08x (device %u), PHY VBUS %u line %u, boost %a\n",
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
    SetUsbRow(TRUE, "USB OTG: USB controller clocks failed");
    mControllerFailed = TRUE;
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
    SetUsbRow(TRUE, "USB OTG: USB controller setup failed (see log)");
    mControllerFailed = TRUE;
    return Status;
  }
  mControllerReady = TRUE;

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
  if (EFI_ERROR(Status)) {
    SetUsbRow(TRUE, "USB OTG: EHCI registration failed (see log)");
    mControllerFailed = TRUE;
  }

  if (!EFI_ERROR(Status)) {
    if (!EFI_ERROR(gBS->CreateEvent(EVT_TIMER | EVT_NOTIFY_SIGNAL, TPL_CALLBACK,
                                    UsbStatusNotify, NULL, &mUsbStatusEvent))) {
      gBS->SetTimer(mUsbStatusEvent, TimerRelative, 3 * 10000000ULL);
    }
  }

  return EFI_SUCCESS;
}
