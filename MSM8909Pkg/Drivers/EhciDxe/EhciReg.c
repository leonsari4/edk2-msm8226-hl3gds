/** @file

  The EHCI register operation routines.

Copyright (c) 2007 - 2017, Intel Corporation. All rights reserved.<BR>
SPDX-License-Identifier: BSD-2-Clause-Patent

**/

#include "Ehci.h"

#include <Library/IoLib.h>

#ifndef USBMODE_CM_MASK
#define USBMODE_CM_MASK  0x3
#define USBMODE_CM_HOST  0x3
#endif

#define CI_PORTSC_PTS_MASK   (0x3U << 30)
#define CI_PORTSC_PTS_ULPI   (0x2U << 30)
#define CI_PORTSC_PHCD       BIT23
#define CI_PORTSC_SUSPEND    BIT7
#define CI_USBSTS_INT_MASK   0x3FU
//
// PORTSC write-1-to-clear change bits (CSC, PEC, OCC).  A read-modify-write
// of PORTSC must leave them 0, or it acknowledges the change: a device that
// was plugged in before boot then never reached UsbBus, which enumerates a
// root port only on a connect change (until v0.53 it had to be replugged).
//
#define CI_PORTSC_W1C        (BIT1 | BIT3 | BIT5)

STATIC
BOOLEAN
EhcChipIdeaUlpiWrite (
  IN UINTN  OpBase,
  IN UINT8  Reg,
  IN UINT8  Val
  )
{
  UINTN Viewport = OpBase + 0x30;
  UINTN Timeout;

  MmioWrite32 (Viewport, BIT31);
  for (Timeout = 0; Timeout < 10000; Timeout++) {
    if ((MmioRead32 (Viewport) & BIT31) == 0) {
      break;
    }
    gBS->Stall (1);
  }
  if (Timeout == 10000) {
    DEBUG ((DEBUG_ERROR, "EhcChipIdea: ULPI wakeup timeout\n"));
    return FALSE;
  }

  MmioWrite32 (Viewport, BIT30 | BIT29 | ((UINT32)Reg << 16) | Val);
  for (Timeout = 0; Timeout < 10000; Timeout++) {
    if ((MmioRead32 (Viewport) & BIT30) == 0) {
      break;
    }
    gBS->Stall (1);
  }
  if (Timeout == 10000) {
    DEBUG ((DEBUG_ERROR, "EhcChipIdea: ULPI write %02x timeout\n", Reg));
    return FALSE;
  }
  return TRUE;
}

STATIC
INT32
EhcChipIdeaUlpiRead (
  IN UINTN  OpBase,
  IN UINT8  Reg
  )
{
  UINTN  Viewport = OpBase + 0x30;
  UINTN  Timeout;

  MmioWrite32 (Viewport, BIT31);
  for (Timeout = 0; Timeout < 10000; Timeout++) {
    if ((MmioRead32 (Viewport) & BIT31) == 0) {
      break;
    }
    gBS->Stall (1);
  }
  if (Timeout == 10000) {
    return -1;
  }

  MmioWrite32 (Viewport, BIT30 | ((UINT32)Reg << 16));
  for (Timeout = 0; Timeout < 10000; Timeout++) {
    if ((MmioRead32 (Viewport) & BIT30) == 0) {
      return (INT32)((MmioRead32 (Viewport) >> 8) & 0xFF);
    }
    gBS->Stall (1);
  }
  return -1;
}

/**
  Diagnostic: root port and ULPI PHY state (ChipIdea only, a few times).
**/
VOID
EhcChipIdeaLogPort (
  IN USB2_HC_DEV  *Ehc,
  IN CONST CHAR8  *Tag
  )
{
  STATIC UINTN  mPortLogs = 0;
  UINTN         Op;

  if (!FixedPcdGetBool (PcdUsbEhciChipIdeaQuirk) || (mPortLogs >= 12)) {
    return;
  }

  mPortLogs++;
  Op = (UINTN)FixedPcdGet32 (PcdUsbEhciVendorBase) + 0x100 + Ehc->CapLen;
  DEBUG ((
    DEBUG_INFO,
    "EhcPort %a: portsc %08x sts %08x | ulpi func %02x ifc %02x otg %02x intsts %02x line %02x miscA %02x\n",
    Tag,
    MmioRead32 (Op + 0x44),
    MmioRead32 (Op + 0x04),
    (UINT32)EhcChipIdeaUlpiRead (Op, 0x04) & 0xFF,
    (UINT32)EhcChipIdeaUlpiRead (Op, 0x07) & 0xFF,
    (UINT32)EhcChipIdeaUlpiRead (Op, 0x0A) & 0xFF,
    (UINT32)EhcChipIdeaUlpiRead (Op, 0x13) & 0xFF,
    (UINT32)EhcChipIdeaUlpiRead (Op, 0x15) & 0xFF,
    (UINT32)EhcChipIdeaUlpiRead (Op, 0x96) & 0xFF
    ));
}

/*
  Samsung's PHY tuning for this board (qcom,hsusb-otg-phy-init-seq in the
  stock SM-N7502 device tree): ULPI parameter override registers 0x80-0x83.
  Must match mPhyInitSeq in UsbOtgDxe.
*/
STATIC CONST UINT8  mEhcPhyTuning[4] = { 0x44, 0x68, 0x24, 0x13 };

/**
  PHY power-on reset, as Linux ci_hdrc_msm_por_reset() does it: HS_PHY_CTRL
  (vendor base + 0x240) bit 0 for at least 10 us.  The PHY takes the ULPI
  parameter override registers only at POR (Qualcomm phy-msm-usb.c: "It is
  required to reset USB PHY after programming the USB PHY Override
  registers to get the new values into effect").

  @return Milliseconds until the PHY answered on ULPI again, or -1.
**/
STATIC
INT32
EhcChipIdeaPhyPor (
  IN UINTN  Vendor,
  IN UINTN  Op
  )
{
  INT32  Ms;

  MmioOr32 (Vendor + 0x240, BIT0);
  gBS->Stall (12);
  MmioAnd32 (Vendor + 0x240, (UINT32)~BIT0);

  for (Ms = 1; Ms <= 20; Ms++) {
    gBS->Stall (1000);
    if (EhcChipIdeaUlpiRead (Op, 0x00) >= 0) {
      return Ms;
    }
  }

  return -1;
}

STATIC
VOID
EhcChipIdeaPostReset (
  IN USB2_HC_DEV  *Ehc
  )
{
  UINTN    Vendor;
  UINTN    Cap;
  UINTN    Op;
  UINT32   HcCap;
  UINTN    ModeOffset;
  UINTN    Index;
  INT32    PorMs;
  INT32    Tuning[4];
  BOOLEAN  TuningLost;

  if (!FixedPcdGetBool (PcdUsbEhciChipIdeaQuirk)) {
    return;
  }

  Vendor = (UINTN)FixedPcdGet32 (PcdUsbEhciVendorBase);
  Cap    = Vendor + 0x100;
  Op     = Cap + Ehc->CapLen;
  HcCap  = MmioRead32 (Cap + 0x08);
  ModeOffset = ((HcCap & BIT17) != 0) ? 0xC8 : 0x68;

  /* The ULPI PHY needs a moment after the controller reset. */
  gBS->Stall (10000);

  /*
   * Linux order (ehci_reset + tdi_reset, then the ci_hdrc_msm reset
   * event): ULPI transceiver, host mode with streaming disabled (SDIS,
   * bit 4: downstream ehci-msm writes USBMODE = 0x13, Linux ci_hdrc_msm sets
   * CI_HDRC_DISABLE_STREAMING), then the PHY tuning and a PHY power-on reset
   * so the PHY really uses it.  Until v0.51 the tuning was written but never
   * latched, so the PHY ran on its power-up defaults (44 63 0B 13).
   */
  MmioAndThenOr32 (Op + 0x44, (UINT32)~(CI_PORTSC_PTS_MASK | CI_PORTSC_W1C), CI_PORTSC_PTS_ULPI);
  MmioAndThenOr32 (Op + ModeOffset, (UINT32)~USBMODE_CM_MASK, USBMODE_CM_HOST | BIT4);

  for (Index = 0; Index < 4; Index++) {
    EhcChipIdeaUlpiWrite (Op, (UINT8)(0x80 + Index), mEhcPhyTuning[Index]);
  }

  PorMs      = EhcChipIdeaPhyPor (Vendor, Op);
  TuningLost = FALSE;
  for (Index = 0; Index < 4; Index++) {
    Tuning[Index] = EhcChipIdeaUlpiRead (Op, (UINT8)(0x80 + Index));
    if (Tuning[Index] != mEhcPhyTuning[Index]) {
      TuningLost = TRUE;
    }
  }

  if (TuningLost) {
    for (Index = 0; Index < 4; Index++) {
      EhcChipIdeaUlpiWrite (Op, (UINT8)(0x80 + Index), mEhcPhyTuning[Index]);
    }
  }

  DEBUG ((
    DEBUG_INFO,
    "EhcChipIdea: PHY POR, ULPI back after %d ms, tuning after POR %02x %02x %02x %02x%a\n",
    PorMs,
    (UINT32)Tuning[0] & 0xFF,
    (UINT32)Tuning[1] & 0xFF,
    (UINT32)Tuning[2] & 0xFF,
    (UINT32)Tuning[3] & 0xFF,
    TuningLost ? " (lost, rewritten)" : ""
    ));

  /*
   * VBUS valid and session valid from software, as lk2nd's working fastboot
   * USB does it (target_usb_init: ULPI MISC_A VBUSVLDEXTSEL|VBUSVLDEXT,
   * GENCONFIG_2 bit 7, USBCMD bit 25).  The PHY's own VBUS input sees
   * nothing on this board (ULPI USB_INT_STS 0x18: session end, no VBUS
   * valid), and without the override a low-speed keyboard's port never
   * enabled (v0.51).  GENCONFIG_2 ULPI_TX_PKT_EN_CLR_FIX cleared as Linux
   * does for a ULPI (non-HSIC) PHY.
   */
  EhcChipIdeaUlpiWrite (Op, 0x97, BIT0 | BIT1);   /* MISC_A_SET: VBUSVLDEXT(SEL) */
  MmioAnd32 (Vendor + 0xA0, (UINT32)~BIT19);      /* GENCONFIG_2: ULPI_TX_PKT_EN_CLR_FIX */
  MmioOr32 (Vendor + 0xA0, BIT7);                 /* GENCONFIG_2: SESS_VLD_CTRL_EN */
  MmioOr32 (Op + 0x00, BIT25);                    /* USBCMD: SESS_VLD_CTRL */

  /* Host-side ULPI terminations: no device pull-up, keep the PHY awake. */
  EhcChipIdeaUlpiWrite (Op, 0x0B, BIT1 | BIT2);   /* OTG_CTRL_SET: D+/D- pulldown */
  EhcChipIdeaUlpiWrite (Op, 0x06, BIT2);          /* FUNC_CTRL_CLR: TermSelect */
  EhcChipIdeaUlpiWrite (Op, 0x05, BIT6);          /* FUNC_CTRL_SET: SuspendM */

  /* Bus setup from the vendor init sequence. */
  MmioWrite32 (Vendor + 0x90, 0);                 /* SBUSCFG */
  MmioWrite32 (Vendor + 0x98, 0x8);               /* AHB_MODE */
  /*
   * GENCONFIG bit 4 (TXFIFO_IDLE_FORCE_DIS) cleared: Qualcomm's rx buffer
   * collision workaround (Linux ci_hdrc_msm controller reset event).
   */
  MmioAnd32 (Vendor + 0x9C, (UINT32)~BIT4);

  /*
   * USBCMD as Linux ehci_init/ci_platform_configure leave it: interrupt
   * threshold 1 microframe (ChipIdea resets to 8), asynchronous schedule
   * park mode off (ASPE bit 11, ASP bits 9:8).
   */
  MmioAndThenOr32 (Op + 0x00, (UINT32)~(0xFF0000U | BIT11 | BIT9 | BIT8), BIT16);

  /* Power the root port and bring the PHY out of suspend/low power. */
  MmioAnd32 (Op + 0x44, (UINT32)~(CI_PORTSC_PHCD | CI_PORTSC_SUSPEND | CI_PORTSC_W1C));
  MmioAndThenOr32 (Op + 0x44, (UINT32)~CI_PORTSC_W1C, BIT12);

  /*
   * TTCTRL.TTHA: QHs with this hub address go to the integrated TT.  Root
   * port devices use hub address 0 (EhcCreateQh), so keep it 0.
   */
  MmioAnd32 (Op + 0x1C, (UINT32)~(0x7FU << 24));

  /* Clear stale status bits before the schedules are enabled. */
  MmioWrite32 (Op + 0x04, CI_USBSTS_INT_MASK);

  /*
   * A device that is already plugged in (before power-on, or across this
   * reset) may have no connect change left for UsbBus to see: report it
   * once on each port's first status read.
   */
  Ehc->CiBootConnectPorts = (UINT32)((1U << (Ehc->HcStructParams & HCSP_NPORTS)) - 1);

  DEBUG ((
    DEBUG_INFO,
    "EhcChipIdea: mode=%08x cmd=%08x portsc=%08x sts=%08x ttctrl=%08x gencfg2=%08x miscA=%02x\n",
    MmioRead32 (Op + ModeOffset),
    MmioRead32 (Op),
    MmioRead32 (Op + 0x44),
    MmioRead32 (Op + 0x04),
    MmioRead32 (Op + 0x1C),
    MmioRead32 (Vendor + 0xA0),
    (UINT32)EhcChipIdeaUlpiRead (Op, 0x96) & 0xFF
    ));
}

/**
  ChipIdea: after a controller reset, select the ULPI PHY and host mode
  (streaming disabled) again without starting the controller.  Used at
  ExitBootServices: the reset there leaves the core in idle mode, and an OS
  EHCI driver expects a halted host controller (Windows' driver then resets
  it itself and calls the DSDT _DSM, which sets host mode after that reset).

  @param  Ehc          The EHCI device.
**/
VOID
EhcChipIdeaHostMode (
  IN USB2_HC_DEV  *Ehc
  )
{
  UINTN  Vendor;
  UINTN  Op;
  UINTN  ModeOffset;

  if (!FixedPcdGetBool (PcdUsbEhciChipIdeaQuirk)) {
    return;
  }

  Vendor     = (UINTN)FixedPcdGet32 (PcdUsbEhciVendorBase);
  Op         = Vendor + 0x100 + Ehc->CapLen;
  ModeOffset = ((MmioRead32 (Vendor + 0x100 + 0x08) & BIT17) != 0) ? 0xC8 : 0x68;

  MmioAndThenOr32 (Op + 0x44, (UINT32)~(CI_PORTSC_PTS_MASK | CI_PORTSC_W1C), CI_PORTSC_PTS_ULPI);
  MmioAndThenOr32 (Op + ModeOffset, (UINT32)~USBMODE_CM_MASK, USBMODE_CM_HOST | BIT4);
}

/**
  Read EHCI capability register.

  @param  Ehc          The EHCI device.
  @param  Offset       Capability register address.

  @return The register content read.
  @retval If err, return 0xffff.

**/
UINT32
EhcReadCapRegister (
  IN  USB2_HC_DEV  *Ehc,
  IN  UINT32       Offset
  )
{
  UINT32      Data;
  EFI_STATUS  Status;

  Status = Ehc->PciIo->Mem.Read (
                             Ehc->PciIo,
                             EfiPciIoWidthUint32,
                             EHC_BAR_INDEX,
                             (UINT64)Offset,
                             1,
                             &Data
                             );

  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "EhcReadCapRegister: Pci Io read error - %r at %d\n", Status, Offset));
    Data = 0xFFFF;
  }

  return Data;
}

/**
  Read EHCI debug port register.

  @param  Ehc          The EHCI device.
  @param  Offset       Debug port register offset.

  @return The register content read.
  @retval If err, return 0xffff.

**/
UINT32
EhcReadDbgRegister (
  IN  CONST USB2_HC_DEV  *Ehc,
  IN  UINT32             Offset
  )
{
  UINT32      Data;
  EFI_STATUS  Status;

  Status = Ehc->PciIo->Mem.Read (
                             Ehc->PciIo,
                             EfiPciIoWidthUint32,
                             Ehc->DebugPortBarNum,
                             Ehc->DebugPortOffset + Offset,
                             1,
                             &Data
                             );

  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "EhcReadDbgRegister: Pci Io read error - %r at %d\n", Status, Offset));
    Data = 0xFFFF;
  }

  return Data;
}

/**
  Check whether the host controller has an in-use debug port.

  @param[in] Ehc         The Enhanced Host Controller to query.

  @param[in] PortNumber  If PortNumber is not NULL, then query whether
                         PortNumber is an in-use debug port on Ehc. (PortNumber
                         is taken in UEFI notation, i.e., zero-based.)
                         Otherwise, query whether Ehc has any in-use debug
                         port.

  @retval TRUE   PortNumber is an in-use debug port on Ehc (if PortNumber is
                 not NULL), or some port on Ehc is an in-use debug port
                 (otherwise).

  @retval FALSE  PortNumber is not an in-use debug port on Ehc (if PortNumber
                 is not NULL), or no port on Ehc is an in-use debug port
                 (otherwise).
**/
BOOLEAN
EhcIsDebugPortInUse (
  IN CONST USB2_HC_DEV  *Ehc,
  IN CONST UINT8        *PortNumber OPTIONAL
  )
{
  UINT32  State;

  if (Ehc->DebugPortNum == 0) {
    //
    // The host controller has no debug port.
    //
    return FALSE;
  }

  //
  // The Debug Port Number field in HCSPARAMS is one-based.
  //
  if ((PortNumber != NULL) && (*PortNumber != Ehc->DebugPortNum - 1)) {
    //
    // The caller specified a port, but it's not the debug port of the host
    // controller.
    //
    return FALSE;
  }

  //
  // Deduce usage from the Control Register.
  //
  State = EhcReadDbgRegister (Ehc, 0);
  return (State & USB_DEBUG_PORT_IN_USE_MASK) == USB_DEBUG_PORT_IN_USE_MASK;
}

/**
  Read EHCI Operation register.

  @param  Ehc          The EHCI device.
  @param  Offset       The operation register offset.

  @return The register content read.
  @retval If err, return 0xffff.

**/
UINT32
EhcReadOpReg (
  IN  USB2_HC_DEV  *Ehc,
  IN  UINT32       Offset
  )
{
  UINT32      Data;
  EFI_STATUS  Status;

  ASSERT (Ehc->CapLen != 0);

  Status = Ehc->PciIo->Mem.Read (
                             Ehc->PciIo,
                             EfiPciIoWidthUint32,
                             EHC_BAR_INDEX,
                             Ehc->CapLen + Offset,
                             1,
                             &Data
                             );

  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "EhcReadOpReg: Pci Io Read error - %r at %d\n", Status, Offset));
    Data = 0xFFFF;
  }

  return Data;
}

/**
  Write  the data to the EHCI operation register.

  @param  Ehc          The EHCI device.
  @param  Offset       EHCI operation register offset.
  @param  Data         The data to write.

**/
VOID
EhcWriteOpReg (
  IN USB2_HC_DEV  *Ehc,
  IN UINT32       Offset,
  IN UINT32       Data
  )
{
  EFI_STATUS  Status;

  ASSERT (Ehc->CapLen != 0);

  Status = Ehc->PciIo->Mem.Write (
                             Ehc->PciIo,
                             EfiPciIoWidthUint32,
                             EHC_BAR_INDEX,
                             Ehc->CapLen + Offset,
                             1,
                             &Data
                             );

  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "EhcWriteOpReg: Pci Io Write error: %r at %d\n", Status, Offset));
  }
}

/**
  Set one bit of the operational register while keeping other bits.

  @param  Ehc          The EHCI device.
  @param  Offset       The offset of the operational register.
  @param  Bit          The bit mask of the register to set.

**/
VOID
EhcSetOpRegBit (
  IN USB2_HC_DEV  *Ehc,
  IN UINT32       Offset,
  IN UINT32       Bit
  )
{
  UINT32  Data;

  Data  = EhcReadOpReg (Ehc, Offset);
  Data |= Bit;
  EhcWriteOpReg (Ehc, Offset, Data);
}

/**
  Clear one bit of the operational register while keeping other bits.

  @param  Ehc          The EHCI device.
  @param  Offset       The offset of the operational register.
  @param  Bit          The bit mask of the register to clear.

**/
VOID
EhcClearOpRegBit (
  IN USB2_HC_DEV  *Ehc,
  IN UINT32       Offset,
  IN UINT32       Bit
  )
{
  UINT32  Data;

  Data  = EhcReadOpReg (Ehc, Offset);
  Data &= ~Bit;
  EhcWriteOpReg (Ehc, Offset, Data);
}

/**
  Wait the operation register's bit as specified by Bit
  to become set (or clear).

  @param  Ehc          The EHCI device.
  @param  Offset       The offset of the operation register.
  @param  Bit          The bit of the register to wait for.
  @param  WaitToSet    Wait the bit to set or clear.
  @param  Timeout      The time to wait before abort (in millisecond).

  @retval EFI_SUCCESS  The bit successfully changed by host controller.
  @retval EFI_TIMEOUT  The time out occurred.

**/
EFI_STATUS
EhcWaitOpRegBit (
  IN USB2_HC_DEV  *Ehc,
  IN UINT32       Offset,
  IN UINT32       Bit,
  IN BOOLEAN      WaitToSet,
  IN UINT32       Timeout
  )
{
  UINT32  Index;

  for (Index = 0; Index < Timeout / EHC_SYNC_POLL_INTERVAL + 1; Index++) {
    if (EHC_REG_BIT_IS_SET (Ehc, Offset, Bit) == WaitToSet) {
      return EFI_SUCCESS;
    }

    gBS->Stall (EHC_SYNC_POLL_INTERVAL);
  }

  return EFI_TIMEOUT;
}

/**
  Add support for UEFI Over Legacy (UoL) feature, stop
  the legacy USB SMI support.

  @param  Ehc          The EHCI device.

**/
VOID
EhcClearLegacySupport (
  IN USB2_HC_DEV  *Ehc
  )
{
  UINT32               ExtendCap;
  EFI_PCI_IO_PROTOCOL  *PciIo;
  UINT32               Value;
  UINT32               TimeOut;

  DEBUG ((DEBUG_INFO, "EhcClearLegacySupport: called to clear legacy support\n"));

  PciIo     = Ehc->PciIo;
  ExtendCap = (Ehc->HcCapParams >> 8) & 0xFF;

  PciIo->Pci.Read (PciIo, EfiPciIoWidthUint32, ExtendCap, 1, &Value);
  PciIo->Pci.Read (PciIo, EfiPciIoWidthUint32, ExtendCap + 0x4, 1, &Value);

  PciIo->Pci.Read (PciIo, EfiPciIoWidthUint32, ExtendCap, 1, &Value);
  Value |= (0x1 << 24);
  PciIo->Pci.Write (PciIo, EfiPciIoWidthUint32, ExtendCap, 1, &Value);

  TimeOut = 40;
  while (TimeOut-- != 0) {
    gBS->Stall (500);

    PciIo->Pci.Read (PciIo, EfiPciIoWidthUint32, ExtendCap, 1, &Value);

    if ((Value & 0x01010000) == 0x01000000) {
      break;
    }
  }

  PciIo->Pci.Read (PciIo, EfiPciIoWidthUint32, ExtendCap, 1, &Value);
  PciIo->Pci.Read (PciIo, EfiPciIoWidthUint32, ExtendCap + 0x4, 1, &Value);
}

/**
  Set door bell and wait it to be ACKed by host controller.
  This function is used to synchronize with the hardware.

  @param  Ehc          The EHCI device.
  @param  Timeout      The time to wait before abort (in millisecond, ms).

  @retval EFI_SUCCESS  Synchronized with the hardware.
  @retval EFI_TIMEOUT  Time out happened while waiting door bell to set.

**/
EFI_STATUS
EhcSetAndWaitDoorBell (
  IN  USB2_HC_DEV  *Ehc,
  IN  UINT32       Timeout
  )
{
  EFI_STATUS  Status;
  UINT32      Data;

  EhcSetOpRegBit (Ehc, EHC_USBCMD_OFFSET, USBCMD_IAAD);

  Status = EhcWaitOpRegBit (Ehc, EHC_USBSTS_OFFSET, USBSTS_IAA, TRUE, Timeout);

  //
  // ACK the IAA bit in USBSTS register. Make sure other
  // interrupt bits are not ACKed. These bits are WC (Write Clean).
  //
  Data  = EhcReadOpReg (Ehc, EHC_USBSTS_OFFSET);
  Data &= ~USBSTS_INTACK_MASK;
  Data |= USBSTS_IAA;

  EhcWriteOpReg (Ehc, EHC_USBSTS_OFFSET, Data);

  return Status;
}

/**
  Clear all the interrutp status bits, these bits
  are Write-Clean.

  @param  Ehc          The EHCI device.

**/
VOID
EhcAckAllInterrupt (
  IN  USB2_HC_DEV  *Ehc
  )
{
  EhcWriteOpReg (Ehc, EHC_USBSTS_OFFSET, USBSTS_INTACK_MASK);
}

/**
  Enable the periodic schedule then wait EHC to
  actually enable it.

  @param  Ehc          The EHCI device.
  @param  Timeout      The time to wait before abort (in millisecond, ms).

  @retval EFI_SUCCESS  The periodical schedule is enabled.
  @retval EFI_TIMEOUT  Time out happened while enabling periodic schedule.

**/
EFI_STATUS
EhcEnablePeriodSchd (
  IN USB2_HC_DEV  *Ehc,
  IN UINT32       Timeout
  )
{
  EFI_STATUS  Status;
  UINTN       Retry;

  for (Retry = 0; Retry < 5; Retry++) {
    EhcSetOpRegBit (Ehc, EHC_USBCMD_OFFSET, USBCMD_ENABLE_PERIOD);
    Status = EhcWaitOpRegBit (Ehc, EHC_USBSTS_OFFSET, USBSTS_PERIOD_ENABLED, TRUE, Timeout);
    if (!EFI_ERROR (Status)) {
      return EFI_SUCCESS;
    }

    DEBUG ((
      DEBUG_ERROR,
      "EhcEnablePeriodSchd: retry %u cmd=%08x sts=%08x frame=%08x\n",
      (UINT32)Retry,
      EhcReadOpReg (Ehc, EHC_USBCMD_OFFSET),
      EhcReadOpReg (Ehc, EHC_USBSTS_OFFSET),
      EhcReadOpReg (Ehc, EHC_FRAME_BASE_OFFSET)
      ));
  }

  return Status;
}

/**
  Enable asynchrounous schedule.

  @param  Ehc          The EHCI device.
  @param  Timeout      Time to wait before abort.

  @retval EFI_SUCCESS  The EHCI asynchronous schedule is enabled.
  @return Others       Failed to enable the asynchronous scheudle.

**/
EFI_STATUS
EhcEnableAsyncSchd (
  IN USB2_HC_DEV  *Ehc,
  IN UINT32       Timeout
  )
{
  EFI_STATUS  Status;
  UINTN       Retry;

  for (Retry = 0; Retry < 5; Retry++) {
    EhcSetOpRegBit (Ehc, EHC_USBCMD_OFFSET, USBCMD_ENABLE_ASYNC);
    Status = EhcWaitOpRegBit (Ehc, EHC_USBSTS_OFFSET, USBSTS_ASYNC_ENABLED, TRUE, Timeout);
    if (!EFI_ERROR (Status)) {
      return EFI_SUCCESS;
    }

    DEBUG ((
      DEBUG_ERROR,
      "EhcEnableAsyncSchd: retry %u cmd=%08x sts=%08x async=%08x\n",
      (UINT32)Retry,
      EhcReadOpReg (Ehc, EHC_USBCMD_OFFSET),
      EhcReadOpReg (Ehc, EHC_USBSTS_OFFSET),
      EhcReadOpReg (Ehc, EHC_ASYNC_HEAD_OFFSET)
      ));
  }

  return Status;
}

/**
  Whether Ehc is halted.

  @param  Ehc          The EHCI device.

  @retval TRUE         The controller is halted.
  @retval FALSE        It isn't halted.

**/
BOOLEAN
EhcIsHalt (
  IN USB2_HC_DEV  *Ehc
  )
{
  return EHC_REG_BIT_IS_SET (Ehc, EHC_USBSTS_OFFSET, USBSTS_HALT);
}

/**
  Whether system error occurred.

  @param  Ehc          The EHCI device.

  @return TRUE         System error happened.
  @return FALSE        No system error.

**/
BOOLEAN
EhcIsSysError (
  IN USB2_HC_DEV  *Ehc
  )
{
  return EHC_REG_BIT_IS_SET (Ehc, EHC_USBSTS_OFFSET, USBSTS_SYS_ERROR);
}

/**
  Reset the host controller.

  @param  Ehc          The EHCI device.
  @param  Timeout      Time to wait before abort (in millisecond, ms).

  @retval EFI_SUCCESS  The host controller is reset.
  @return Others       Failed to reset the host.

**/
EFI_STATUS
EhcResetHC (
  IN USB2_HC_DEV  *Ehc,
  IN UINT32       Timeout
  )
{
  EFI_STATUS  Status;

  //
  // Host can only be reset when it is halt. If not so, halt it
  //
  if (!EHC_REG_BIT_IS_SET (Ehc, EHC_USBSTS_OFFSET, USBSTS_HALT)) {
    Status = EhcHaltHC (Ehc, Timeout);

    if (EFI_ERROR (Status)) {
      return Status;
    }
  }

  EhcSetOpRegBit (Ehc, EHC_USBCMD_OFFSET, USBCMD_RESET);
  Status = EhcWaitOpRegBit (Ehc, EHC_USBCMD_OFFSET, USBCMD_RESET, FALSE, Timeout);
  return Status;
}

/**
  Halt the host controller.

  @param  Ehc          The EHCI device.
  @param  Timeout      Time to wait before abort.

  @retval EFI_SUCCESS  The EHCI is halt.
  @retval EFI_TIMEOUT  Failed to halt the controller before Timeout.

**/
EFI_STATUS
EhcHaltHC (
  IN USB2_HC_DEV  *Ehc,
  IN UINT32       Timeout
  )
{
  EFI_STATUS  Status;

  EhcClearOpRegBit (Ehc, EHC_USBCMD_OFFSET, USBCMD_RUN);
  Status = EhcWaitOpRegBit (Ehc, EHC_USBSTS_OFFSET, USBSTS_HALT, TRUE, Timeout);
  return Status;
}

/**
  Set the EHCI to run.

  @param  Ehc          The EHCI device.
  @param  Timeout      Time to wait before abort.

  @retval EFI_SUCCESS  The EHCI is running.
  @return Others       Failed to set the EHCI to run.

**/
EFI_STATUS
EhcRunHC (
  IN USB2_HC_DEV  *Ehc,
  IN UINT32       Timeout
  )
{
  EFI_STATUS  Status;

  EhcSetOpRegBit (Ehc, EHC_USBCMD_OFFSET, USBCMD_RUN);
  Status = EhcWaitOpRegBit (Ehc, EHC_USBSTS_OFFSET, USBSTS_HALT, FALSE, Timeout);
  return Status;
}

/**
  Initialize the HC hardware.
  EHCI spec lists the five things to do to initialize the hardware:
  1. Program CTRLDSSEGMENT
  2. Set USBINTR to enable interrupts
  3. Set periodic list base
  4. Set USBCMD, interrupt threshold, frame list size etc
  5. Write 1 to CONFIGFLAG to route all ports to EHCI

  @param  Ehc          The EHCI device.

  @return EFI_SUCCESS  The EHCI has come out of halt state.
  @return EFI_TIMEOUT  Time out happened.

**/
EFI_STATUS
EhcInitHC (
  IN USB2_HC_DEV  *Ehc
  )
{
  EFI_STATUS  Status;
  UINT32      Index;
  UINT32      RegVal;

  // This ASSERT crashes the BeagleBoard. There is some issue in the USB stack.
  // This ASSERT needs to be removed so the BeagleBoard will boot. When we fix
  // the USB stack we can put this ASSERT back in
  // ASSERT (EhcIsHalt (Ehc));

  //
  // Allocate the periodic frame and associated memeory
  // management facilities if not already done.
  //
  if (Ehc->PeriodFrame != NULL) {
    EhcFreeSched (Ehc);
  }

  /*
   * A controller reset clears the ChipIdea host-mode and session-valid
   * setup, so restore it before touching the frame list registers.
   */
  EhcChipIdeaPostReset (Ehc);

  Status = EhcInitSched (Ehc);

  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "EhcInitHC: failed to init schedule: %r\n", Status));
    return Status;
  }

  //
  // 1. Clear USBINTR to disable all the interrupt. UEFI works by polling
  //
  EhcWriteOpReg (Ehc, EHC_USBINTR_OFFSET, 0);

  //
  // 2. Start the Host Controller
  //
  EhcSetOpRegBit (Ehc, EHC_USBCMD_OFFSET, USBCMD_RUN);

  //
  // 3. Power up all ports if EHCI has Port Power Control (PPC) support
  //
  if (Ehc->HcStructParams & HCSP_PPC) {
    for (Index = 0; Index < (UINT8)(Ehc->HcStructParams & HCSP_NPORTS); Index++) {
      //
      // Do not clear port status bits on initialization.  Otherwise devices will
      // not enumerate properly at startup.
      //
      RegVal  = EhcReadOpReg (Ehc, (UINT32)(EHC_PORT_STAT_OFFSET + (4 * Index)));
      RegVal &= ~PORTSC_CHANGE_MASK;
      RegVal |= PORTSC_POWER;
      EhcWriteOpReg (Ehc, (UINT32)(EHC_PORT_STAT_OFFSET + (4 * Index)), RegVal);
    }
  }

  //
  // Wait roothub port power stable
  //
  gBS->Stall (EHC_ROOT_PORT_RECOVERY_STALL);

  //
  // 4. Set all ports routing to EHC
  //
  EhcSetOpRegBit (Ehc, EHC_CONFIG_FLAG_OFFSET, CONFIGFLAG_ROUTE_EHC);

  //
  // 5. Give the controller time to leave the halted state.  Some
  //    ChipIdea implementations ignore PSE until RUN has taken effect.
  //
  Status = EhcWaitOpRegBit (
             Ehc,
             EHC_USBSTS_OFFSET,
             USBSTS_HALT,
             FALSE,
             100 * EHC_1_MILLISECOND
             );
  DEBUG ((
    EFI_ERROR (Status) ? DEBUG_ERROR : DEBUG_INFO,
    "EhcInitHC: start cmd=%08x sts=%08x halt_wait=%r\n",
    EhcReadOpReg (Ehc, EHC_USBCMD_OFFSET),
    EhcReadOpReg (Ehc, EHC_USBSTS_OFFSET),
    Status
    ));
  if (EFI_ERROR (Status)) {
    Status = EhcRunHC (Ehc, 100 * EHC_1_MILLISECOND);
    DEBUG ((
      DEBUG_ERROR,
      "EhcInitHC: retry run cmd=%08x sts=%08x -> %r\n",
      EhcReadOpReg (Ehc, EHC_USBCMD_OFFSET),
      EhcReadOpReg (Ehc, EHC_USBSTS_OFFSET),
      Status
      ));
  }

  Status = EhcEnablePeriodSchd (Ehc, 100 * EHC_1_MILLISECOND);

  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "EhcInitHC: failed to enable period schedule\n"));
    return Status;
  }

  Status = EhcEnableAsyncSchd (Ehc, 100 * EHC_1_MILLISECOND);

  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "EhcInitHC: failed to enable async schedule\n"));
    return Status;
  }

  if (FixedPcdGetBool (PcdUsbEhciChipIdeaQuirk)) {
    //
    // The frame timer runs from the PHY's 60 MHz ULPI clock: 8 microframes
    // per millisecond if the PHY clock is right.
    //
    UINT32  Frame0;
    UINT32  Frame1;

    Frame0 = EhcReadOpReg (Ehc, EHC_FRINDEX_OFFSET);
    gBS->Stall (10 * EHC_1_MILLISECOND);
    Frame1 = EhcReadOpReg (Ehc, EHC_FRINDEX_OFFSET);
    //
    // Only worth a line on the screen when the PHY clock looks wrong.
    //
    DEBUG ((
      ((((Frame1 - Frame0) & 0x3FFF) < 70) || (((Frame1 - Frame0) & 0x3FFF) > 90)) ? DEBUG_ERROR : DEBUG_INFO,
      "EhcInitHC: FRINDEX +%u in 10 ms (80 expected), cmd=%08x sts=%08x\n",
      (Frame1 - Frame0) & 0x3FFF,
      EhcReadOpReg (Ehc, EHC_USBCMD_OFFSET),
      EhcReadOpReg (Ehc, EHC_USBSTS_OFFSET)
      ));
  }

  return EFI_SUCCESS;
}
