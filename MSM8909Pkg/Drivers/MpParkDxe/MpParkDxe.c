/** @file
  Start the secondary Cortex-A7 cores of the Samsung SM-N7502 (MSM8228,
  hl3gds) and park them.

  The sequence is the one of Samsung's hl3gds kernel
  (arch/arm/mach-msm/platsmp.c, arm_smp_ops of MSM8226):
    1. core count: APCS GCC (0xF9011000) + 0x30, bits 3:0 (arm_smp_init_cpus)
    2. TrustZone cold boot address of CPU1-3: legacy SCM call SCM_SVC_BOOT /
       SCM_BOOT_ADDR with flags 0x01 | 0x08 | 0x20
       (msm_platform_smp_prepare_cpus, scm-boot.c, scm.c)
    3. power-up of each core through its ACC registers at
       0xF9088000 + 0x10000 * n (arm_release_secondary)
  Every started core runs Arm/MpParkSpin.S from the reserved "MPPark Code"
  region (DeviceMemoryMap.h), marks its mailbox "ALIV" and waits there.

  Hold Volume Down while the firmware starts to leave CPU1-3 off.

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/

#include <PiDxe.h>
#include <Library/LKEnvLib.h>
#include <Library/ArmLib.h>
#include <Library/ArmSmcLib.h>
#include <Library/BaseLib.h>
#include <Library/BaseMemoryLib.h>
#include <Library/CacheMaintenanceLib.h>
#include <Library/DebugLib.h>
#include <Library/FrameBufferSerialPortLib.h>
#include <Library/IoLib.h>
#include <Library/PrintLib.h>
#include <Library/TimerLib.h>
#include <Library/UefiBootServicesTableLib.h>
#include <Library/QcomGpioTlmmLib.h>

//
// Must match DeviceMemoryMap.h ("MPPark Code", uncached, reserved).
//
#define PARK_BASE             0x00300000UL
#define PARK_SIZE             0x00040000UL
#define MAILBOX(n)            (PARK_BASE + 0x1000UL * ((n) + 1))
#define MAILBOX_SIZE          0x1000UL
#define MB_PROCESSOR_ID       0x000
#define MB_ENTRY_CPSR         0x804
#define MB_ALIVE              0x800
#define ALIVE_MAGIC           0x56494C41 /* "ALIV" */
#define SPIN_CODE_MAX         0x1000UL
#define SCM_BUFFER            (PARK_BASE + 0x8000UL)
#define SCM_BUFFER_SIZE       0x1000UL

#define MAX_CPUS              4
#define ALIVE_TIMEOUT_US      100000

#define APCS_GCC_BASE         0xF9011000UL
#define APCS_GCC_CORE_COUNT   0x30

#define ACC_BASE(n)           (0xF9088000UL + 0x10000UL * (n))
#define ACC_CPU_PWR_CTL       0x04
#define ACC_APC_PWR_GATE_CTL  0x14

#define GPIO_VOLUME_DOWN      107

//
// Legacy (buffer based) SCM interface of the hl3gds kernel (scm.c).
//
#define SCM_SVC_BOOT          0x01
#define SCM_BOOT_ADDR         0x01
#define SCM_INTERRUPTED       1
#define SCM_CMD_LEN           8       /* struct { flags; addr; } */
#define SCM_HDR_LEN           16      /* struct scm_command without buf[] */
#define SCM_RSP_LEN           12      /* struct scm_response */
#define SCM_RSP_IS_COMPLETE   8       /* offset of is_complete in the response */
#define SCM_NOT_COMPLETE      (-100)  /* our own code: no is_complete */

extern UINT8  MpParkSpinStart[];
extern UINT8  MpParkSpinEnd[];

/* scm-boot.h: SCM_FLAG_COLDBOOT_CPU1/2/3 */
STATIC CONST UINT32  mColdBootFlags[MAX_CPUS] = { 0, 0x01, 0x08, 0x20 };

/* Write a run of words to the uncached park region. */
STATIC
VOID
ParkFill (
  IN UINTN   Address,
  IN UINTN   Length,
  IN UINT32  Value
  )
{
  UINTN  Offset;

  for (Offset = 0; Offset < Length; Offset += 4) {
    MmioWrite32 (Address + Offset, Value);
  }
}

/*
 * scm_call (SCM_SVC_BOOT, SCM_BOOT_ADDR, {flags, addr}, 8, NULL, 0):
 *   buffer: scm_command { len, buf_offset, resp_hdr_offset, id, buf[2] }
 *           scm_response { len, buf_offset, is_complete }
 *   r0 = 1, r1 = &context_id, r2 = buffer; again while r0 is 1
 *   (SCM_INTERRUPTED); then wait for is_complete.
 * Returns 0 or the (negative) TrustZone error.
 */
STATIC
INT32
ScmSetBootAddress (
  IN UINT32  Address,
  IN UINT32  Flags
  )
{
  UINTN         Buf = SCM_BUFFER;
  UINTN         Rsp = SCM_BUFFER + SCM_HDR_LEN + SCM_CMD_LEN;
  ARM_SMC_ARGS  Args;
  UINT32        ContextId = 0;
  UINTN         Try;
  INT32         Ret;

  /*
   * The buffer is written uncached: first make sure no cache line holds
   * it, so nothing stale is written back over it later.
   */
  WriteBackInvalidateDataCacheRange ((VOID *)Buf, SCM_BUFFER_SIZE);
  ParkFill (Buf, SCM_BUFFER_SIZE, 0);

  MmioWrite32 (Buf + 0x00, SCM_HDR_LEN + SCM_RSP_LEN + SCM_CMD_LEN); /* len */
  MmioWrite32 (Buf + 0x04, SCM_HDR_LEN);                             /* buf_offset */
  MmioWrite32 (Buf + 0x08, SCM_HDR_LEN + SCM_CMD_LEN);               /* resp_hdr_offset */
  MmioWrite32 (Buf + 0x0C, (SCM_SVC_BOOT << 10) | SCM_BOOT_ADDR);    /* id */
  MmioWrite32 (Buf + 0x10, Flags);
  MmioWrite32 (Buf + 0x14, Address);
  ArmDataSynchronizationBarrier ();

  Ret = SCM_INTERRUPTED;
  for (Try = 0; (Try < 1000) && (Ret == SCM_INTERRUPTED); Try++) {
    ZeroMem (&Args, sizeof (Args));
    Args.Arg0 = 1;
    Args.Arg1 = (UINTN)&ContextId;
    Args.Arg2 = Buf;
    ArmCallSmc (&Args);
    Ret = (INT32)(UINT32)Args.Arg0;
  }
  if (Ret != 0) {
    return Ret;
  }

  for (Try = 0; Try < 10000; Try++) {
    InvalidateDataCacheRange ((VOID *)Rsp, SCM_RSP_LEN);
    if (MmioRead32 (Rsp + SCM_RSP_IS_COMPLETE) != 0) {
      return 0;
    }
    MicroSecondDelay (10);
  }

  return SCM_NOT_COMPLETE;
}

/* arm_release_secondary() of the hl3gds kernel, value for value. */
STATIC
VOID
AccPowerUpCore (
  IN UINTN  Cpu
  )
{
  UINTN  Base = ACC_BASE (Cpu);

  /* clamps and resets on: COREPOR_RST | CORE_RST | CORE_MEM_CLAMP | CLAMP */
  MmioWrite32 (Base + ACC_CPU_PWR_CTL, 0x00000033);
  ArmDataSynchronizationBarrier ();

  /* head switch on: BHS_EN, BHS count 16 */
  MmioWrite32 (Base + ACC_APC_PWR_GATE_CTL, 0x10000001);
  ArmDataSynchronizationBarrier ();
  MicroSecondDelay (2);

  /* core memory clamp off */
  MmioWrite32 (Base + ACC_CPU_PWR_CTL, 0x00000031);
  ArmDataSynchronizationBarrier ();

  /* L2DT_SLP */
  MmioWrite32 (Base + ACC_CPU_PWR_CTL, 0x00000039);
  ArmDataSynchronizationBarrier ();
  MicroSecondDelay (2);

  /* bit 17 on, clamp off */
  MmioWrite32 (Base + ACC_CPU_PWR_CTL, 0x00020038);
  ArmDataSynchronizationBarrier ();
  MicroSecondDelay (2);

  /* resets off */
  MmioWrite32 (Base + ACC_CPU_PWR_CTL, 0x00020008);
  ArmDataSynchronizationBarrier ();

  /* CORE_PWRD_UP */
  MmioWrite32 (Base + ACC_CPU_PWR_CTL, 0x00020088);
  ArmDataSynchronizationBarrier ();
}

STATIC
BOOLEAN
WaitForCore (
  IN UINTN  Cpu
  )
{
  UINTN  Waited;

  for (Waited = 0; Waited < ALIVE_TIMEOUT_US; Waited += 100) {
    if (MmioRead32 (MAILBOX (Cpu) + MB_ALIVE) == ALIVE_MAGIC) {
      return TRUE;
    }
    MicroSecondDelay (100);
  }

  return (BOOLEAN)(MmioRead32 (MAILBOX (Cpu) + MB_ALIVE) == ALIVE_MAGIC);
}

STATIC
BOOLEAN
VolumeDownHeld (
  VOID
  )
{
  gGpioTlmm->SetFunction (GPIO_VOLUME_DOWN, 0);
  gGpioTlmm->SetPull (GPIO_VOLUME_DOWN, GPIO_PULL_UP);
  gGpioTlmm->DirectionInput (GPIO_VOLUME_DOWN);
  MicroSecondDelay (1000);

  return (BOOLEAN)(gGpioTlmm->Get (GPIO_VOLUME_DOWN) == 0);
}

EFI_STATUS
EFIAPI
MpParkDxeInitialize (
  IN EFI_HANDLE        ImageHandle,
  IN EFI_SYSTEM_TABLE  *SystemTable
  )
{
  UINTN   SpinSize = (UINTN)(MpParkSpinEnd - MpParkSpinStart);
  UINT32  CoreReg;
  UINTN   Count;
  UINTN   Cpu;
  UINTN   Offset;
  UINTN   Up = 1;
  UINT32  Flags = 0;
  INT32   Ret;
  CHAR8   Line[160];
  UINTN   Len;

  if (VolumeDownHeld ()) {
    DEBUG ((EFI_D_ERROR, "MpPark: Volume Down held - CPU1-3 stay off\n"));
    DEBUG ((EFI_D_ERROR, FBCON_STATUS_ONLY (FBCON_ROW_CPU) "CPU: only CPU0 (Volume Down held at start)\n"));
    return EFI_SUCCESS;
  }

  CoreReg = MmioRead32 (APCS_GCC_BASE + APCS_GCC_CORE_COUNT);
  Count   = CoreReg & 0xF;
  if ((Count < 2) || (Count > MAX_CPUS)) {
    DEBUG ((EFI_D_ERROR, "MpPark: core count register %08x - only CPU0 is used\n", CoreReg));
    DEBUG ((EFI_D_ERROR, FBCON_STATUS_ONLY (FBCON_ROW_CPU) "CPU: only CPU0 (core count register %08x)\n", CoreReg));
    return EFI_SUCCESS;
  }

  if ((SpinSize == 0) || (SpinSize > SPIN_CODE_MAX) || ((SpinSize & 3) != 0)) {
    DEBUG ((EFI_D_ERROR, FBCON_STATUS_WARN (FBCON_ROW_CPU) "CPU: only CPU0 (bad park code size %u)\n", (UINT32)SpinSize));
    return EFI_SUCCESS;
  }

  //
  // Park code and mailboxes.  The region is mapped uncached: clean and
  // invalidate it first so that no cache line can be written back over it.
  //
  WriteBackInvalidateDataCacheRange ((VOID *)PARK_BASE, MAILBOX (MAX_CPUS) - PARK_BASE);
  ParkFill (PARK_BASE, MAILBOX (MAX_CPUS) - PARK_BASE, 0);
  for (Offset = 0; Offset < SpinSize; Offset += 4) {
    MmioWrite32 (PARK_BASE + Offset, ReadUnaligned32 ((CONST UINT32 *)(MpParkSpinStart + Offset)));
  }
  for (Cpu = 0; Cpu < MAX_CPUS; Cpu++) {
    MmioWrite32 (MAILBOX (Cpu) + MB_PROCESSOR_ID, 0xFFFFFFFF);
  }
  ArmDataSynchronizationBarrier ();

  for (Cpu = 1; Cpu < Count; Cpu++) {
    Flags |= mColdBootFlags[Cpu];
  }

  DEBUG ((EFI_D_ERROR, "MpPark: starting CPU1-%u (hold Volume Down at start to skip)\n",
          (UINT32)(Count - 1)));

  Ret = ScmSetBootAddress ((UINT32)PARK_BASE, Flags);
  if (Ret != 0) {
    DEBUG ((EFI_D_ERROR, FBCON_STATUS_WARN (FBCON_ROW_CPU) "CPU: only CPU0 (TrustZone boot address call failed: %d)\n", Ret));
    return EFI_SUCCESS;
  }

  Len = AsciiSPrint (Line, sizeof (Line), "MpPark:");
  for (Cpu = 1; Cpu < Count; Cpu++) {
    UINT32  PwrCtl = MmioRead32 (ACC_BASE (Cpu) + ACC_CPU_PWR_CTL);

    AccPowerUpCore (Cpu);
    if (WaitForCore (Cpu)) {
      Up++;
      Len += AsciiSPrint (Line + Len, sizeof (Line) - Len, " CPU%u up,", (UINT32)Cpu);
    } else {
      Len += AsciiSPrint (Line + Len, sizeof (Line) - Len, " CPU%u no answer (pwr %x),",
                          (UINT32)Cpu, PwrCtl);
    }
  }
  DEBUG ((EFI_D_ERROR, "%a %u of %u cores running\n", Line, (UINT32)Up, (UINT32)Count));
  if (Up == Count) {
    DEBUG ((EFI_D_ERROR, FBCON_STATUS_ONLY (FBCON_ROW_CPU) "CPU: all %u cores running\n", (UINT32)Count));
  } else {
    DEBUG ((EFI_D_ERROR, FBCON_STATUS_WARN (FBCON_ROW_CPU) "CPU: %u of %u cores running\n", (UINT32)Up, (UINT32)Count));
  }

  return EFI_SUCCESS;
}
