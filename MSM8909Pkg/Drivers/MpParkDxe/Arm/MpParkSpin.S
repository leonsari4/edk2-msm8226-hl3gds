//
// Secondary core entry for the Samsung SM-N7502 (MSM8228, Cortex-A7, ARM32).
//
// MpParkDxe copies everything between MpParkSpinStart and MpParkSpinEnd to
// the start of the reserved "MPPark Code" region (PARK_BASE) and asks
// TrustZone to cold boot CPU1-3 there (SCM_BOOT_ADDR, as the hl3gds kernel).
// TrustZone enters in ARM state, non-secure SVC, with the MMU and the data
// cache off, so every load and store here goes straight to memory.  The code
// is position independent and has no literal pool.
//
// Mailbox of CPU n:  PARK_BASE + 0x1000 * (n + 1)
//   +0x000  UINT32 ProcessorId   (0xFFFFFFFF until an OS claims the core)
//   +0x008  UINT64 JumpAddress   (low word used)
//   +0x800  UINT32 "ALIV" marker, written once the core runs this loop
//   +0x804  UINT32 CPSR at entry
//
// SPDX-License-Identifier: BSD-2-Clause-Patent
//

  .syntax unified
  .arm
  .section .text.MpParkSpin, "ax", %progbits
  .balign 16
  .global MpParkSpinStart
  .global MpParkSpinEnd

MpParkSpinStart:
.Lpark_start:                       // local label: adr needs no relocation
  mrs     r8, cpsr                  // entry mode, reported in the mailbox
  cpsid   aif

  // Instruction cache: invalidate, then on.  MMU and data cache stay off.
  mov     r0, #0
  mcr     p15, 0, r0, c7, c5, 0     // ICIALLU
  dsb
  isb
  mrc     p15, 0, r0, c1, c0, 0     // SCTLR
  bic     r0, r0, #0x5              // M (bit 0) and C (bit 2) off
  orr     r0, r0, #0x1000           // I (bit 12) on
  mcr     p15, 0, r0, c1, c0, 0
  isb

  // Generic timer event stream: an event every 2^12 counter ticks (about
  // 213 us at 19.2 MHz) wakes the WFE below, so a waiting core is idle.
  mov     r0, #0xB4                 // CNTKCTL: EVNTI = 11, EVNTEN
  mcr     p15, 0, r0, c14, c1, 0
  isb

  mrc     p15, 0, r2, c0, c0, 5     // MPIDR
  and     r2, r2, #3                // core number 0-3
  adr     r3, .Lpark_start          // PARK_BASE (this code runs from there)
  add     r4, r2, #1
  add     r4, r3, r4, lsl #12       // r4 = mailbox of this core

  str     r8, [r4, #0x804]
  movw    r0, #0x4C41               // "AL"
  movt    r0, #0x5649               // "IV"
  str     r0, [r4, #0x800]
  dsb

1:
  ldr     r5, [r4, #0]              // ProcessorId
  cmp     r5, r2
  bne     2f
  ldr     r7, [r4, #8]              // JumpAddress, low word
  cmp     r7, #0
  beq     2f
  mov     r0, #0
  str     r0, [r4, #8]
  str     r0, [r4, #12]
  dsb
  mov     r0, r4                    // r0 = mailbox address
  mov     r1, #0
  mov     r2, #0
  mov     r3, #0
  bx      r7
2:
  wfe
  b       1b

  .balign 4
MpParkSpinEnd:
