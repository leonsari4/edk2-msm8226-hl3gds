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

  Build 5 (build 4: chip found, one status event 16 CC, no touches) starts
  the chip in the complete order of Samsung's fts_init(): release info
  (fts_get_version_info), the two system status bytes (GetSystemStatus in
  fts_fwu.c), sleep out, sense on, channel info (getChannelInfo in
  fts_sec.c), force calibration, flush, interrupt enable.  Samsung's
  driver drains the event FIFO between these steps; this one does too and
  waits for the answers (sleep out: event 0x11, as Linux stmfts.c does)
  instead of sending the commands back to back.  Every command is checked.
  When the two system status bytes differ, Samsung's driver re-tunes the
  panel (fts_fw_init: CX tuning A3, self tuning A4) and saves the result
  into the chip's flash (FB, FC); here the tuning is done for this session
  only and never saved.
  An event 0x10 (controller ready) at run time means the chip restarted;
  sensing is then switched on again.  Failed I2C reads are counted and the
  bus is recovered after three in a row.

  The screen log shows three FTS lines: chip, firmware and system status;
  channels and READ_STATUS; command results and the events seen while
  starting.  Until the first touch the pinned "Touch" row shows live
  counters (polls with the interrupt line low, events read, I2C errors,
  last event); after that every touch updates the row (count and
  position), so a photo shows at once whether the touchscreen works.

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
#define CX_TUNNING            0xA3  /* mutual auto tune (RAM until FC saves it) */
#define SELF_AUTO_TUNE        0xA4  /* self auto tune (RAM until FB saves it) */
#define FTS_CMD_RELEASEINFO   0xAA

#define EVENTID_NO_EVENT          0x00
#define EVENTID_ENTER_POINTER     0x03
#define EVENTID_LEAVE_POINTER     0x04
#define EVENTID_MOTION_POINTER    0x05
#define EVENTID_ERROR             0x0F
#define EVENTID_CONTROLLER_READY  0x10
#define EVENTID_SLEEPOUT_CONTROLLER_READY  0x11
#define EVENTID_RESULT_READ_REGISTER       0x12
#define EVENTID_STATUS_EVENT               0x16
#define EVENTID_INTERNAL_RELEASE_INFO      0x19
#define EVENTID_EXTERNAL_RELEASE_INFO      0x1A

#define POLL_100NS            (20 * 10000)  /* 20 ms */
#define POLL_FORCE_READ_EVERY 25            /* read the FIFO every 0.5 s even without IRQ */
#define LOG_TOUCHES           3             /* touches also printed in the log */
#define LOG_OTHER_EVENTS      3             /* non-touch events printed on screen */
#define POWER_CYCLES          3             /* power-on attempts before giving up */
#define ROW_UPDATE_POLLS      50            /* live "Touch" row: once a second */
#define I2C_ERRORS_RECOVER    3             /* failed reads in a row before a bus recovery */
#define LOG_RECOVERIES        3
#define RESTARTS_MAX          3             /* chip restarts handled at run time */
#define INIT_EVENTS_MAX       8             /* events kept from the start sequence */
#define INIT_EVENTS_SHOWN     5
#define EVENT_WAIT_STEP_MS    5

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
/* start sequence results, for the log */
STATIC UINT8         mInitEv[INIT_EVENTS_MAX][3];
STATIC UINTN         mInitEvCount;
STATIC UINTN         mInitI2cErrors;
STATIC UINT8         mInternalRel[FTS_EVENT_SIZE];
STATIC BOOLEAN       mHaveInternalRel;
STATIC UINT16        mFwMain;
STATIC BOOLEAN       mHaveFwMain;
/* run time counters, for the live status row */
STATIC UINTN         mIrqLowPolls;
STATIC UINTN         mEventCount;
STATIC UINTN         mI2cErrors;
STATIC UINTN         mI2cErrorRun;
STATIC UINTN         mRecoveries;
STATIC UINT8         mLastOther[3];
STATIC BOOLEAN       mHaveOther;
STATIC UINTN         mRestarts;
STATIC BOOLEAN       mRestartPending;
STATIC CHAR8         mTouchRow[FBCON_COLUMNS_MAX];

/* fts_interrupt_set (INT_ENABLE) */
STATIC CONST UINT8   mIntEnable[4] = { 0xB6, 0x00, 0x1C, 0x41 };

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

/* A write the chip did not take is tried once more after 10 ms. */
STATIC EFI_STATUS
FtsWriteChecked (
  IN CONST UINT8  *Buf,
  IN UINTN        Len
  )
{
  EFI_STATUS  Status;

  Status = FtsWrite (Buf, Len);
  if (EFI_ERROR (Status)) {
    MicroSecondDelay (10000);
    Status = FtsWrite (Buf, Len);
  }
  return Status;
}

/* An event read while starting the chip that nobody waited for: kept for the log. */
STATIC VOID
FtsNoteInitEvent (
  IN CONST UINT8  *Ev
  )
{
  if (Ev[0] == EVENTID_NO_EVENT) {
    return;
  }
  if (Ev[0] == EVENTID_INTERNAL_RELEASE_INFO) {
    /* comes before the external release info (fts_get_version_info) */
    CopyMem (mInternalRel, Ev, FTS_EVENT_SIZE);
    mHaveInternalRel = TRUE;
    return;
  }
  if (mInitEvCount < INIT_EVENTS_MAX) {
    CopyMem (mInitEv[mInitEvCount], Ev, 3);
  }
  mInitEvCount++;
}

/*
 * Read single events (READ_ONE_EVENT) for up to MaxMs.  Returns TRUE at the
 * first event that starts with the WantLen bytes of Want (copied to Found);
 * with WantLen = 0 it just collects for MaxMs.  Every other event is noted.
 * Queued events are read back to back (each read counted as 1 ms, so the
 * wait stays bounded whatever the chip sends); an empty FIFO (event 00) is
 * polled every 5 ms.
 */
STATIC BOOLEAN
FtsWaitEvent (
  IN  CONST UINT8  *Want,
  IN  UINTN        WantLen,
  IN  UINTN        MaxMs,
  OUT UINT8        *Found OPTIONAL
  )
{
  UINT8  Reg = READ_ONE_EVENT;
  UINT8  Ev[FTS_EVENT_SIZE];
  UINTN  Waited = 0;

  for (;;) {
    SetMem (Ev, sizeof (Ev), 0);
    if (!EFI_ERROR (FtsRead (&Reg, 1, Ev, sizeof (Ev)))) {
      if ((WantLen != 0) && (CompareMem (Ev, Want, WantLen) == 0)) {
        if (Found != NULL) {
          CopyMem (Found, Ev, FTS_EVENT_SIZE);
        }
        return TRUE;
      }
      FtsNoteInitEvent (Ev);
      if (Ev[0] != EVENTID_NO_EVENT) {
        /* more may be queued: read again at once */
        Waited++;
        if (Waited < MaxMs) {
          continue;
        }
      }
    } else {
      mInitI2cErrors++;
    }
    if (Waited >= MaxMs) {
      return FALSE;
    }
    MicroSecondDelay (EVENT_WAIT_STEP_MS * 1000);
    Waited += EVENT_WAIT_STEP_MS;
  }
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
      FtsNoteInitEvent (Ev);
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
  } else if (Ev[0] != EVENTID_NO_EVENT) {
    /* Everything else (status, hover, error) is no touch: the last one is
       shown in the live row, the first few also in the log. */
    CopyMem (mLastOther, Ev, sizeof (mLastOther));
    mHaveOther = TRUE;
    if (Ev[0] == EVENTID_CONTROLLER_READY) {
      /* the chip restarted itself, so it is not sensing any more */
      mRestartPending = TRUE;
    }
    if (mOtherLogged < LOG_OTHER_EVENTS) {
      mOtherLogged++;
      DEBUG ((EFI_D_ERROR, "FTS: event %02x %02x %02x %02x %02x %02x %02x %02x\n",
              Ev[0], Ev[1], Ev[2], Ev[3], Ev[4], Ev[5], Ev[6], Ev[7]));
    }
  }
}

/* A failed read at run time; three in a row: free the bus (GpioI2cInit). */
STATIC VOID
FtsI2cError (
  VOID
  )
{
  mI2cErrors++;
  mI2cErrorRun++;
  if (mI2cErrorRun >= I2C_ERRORS_RECOVER) {
    GpioI2cInit (&mBus);
    mI2cErrorRun = 0;
    mRecoveries++;
    if (mRecoveries <= LOG_RECOVERIES) {
      DEBUG ((EFI_D_ERROR, "FTS: %u I2C errors, bus recovered (%u)\n",
              (UINT32)mI2cErrors, (UINT32)mRecoveries));
    }
  }
}

/* After a restart of the chip (event 0x10): sleep out and sense on again. */
STATIC VOID
FtsRestartSense (
  VOID
  )
{
  CONST UINT8  WantSleepOut = EVENTID_SLEEPOUT_CONTROLLER_READY;
  UINT8        Cmd;
  EFI_STATUS   Status;

  mRestartPending = FALSE;
  if (mRestarts >= RESTARTS_MAX) {
    return;
  }
  mRestarts++;

  Cmd    = SLEEPOUT;
  Status = FtsWriteChecked (&Cmd, 1);
  FtsWaitEvent (&WantSleepOut, 1, 300, NULL);
  if (!EFI_ERROR (Status)) {
    Cmd    = SENSEON;
    Status = FtsWriteChecked (&Cmd, 1);
  }
  if (!EFI_ERROR (Status)) {
    Cmd    = FLUSHBUFFER;
    Status = FtsWriteChecked (&Cmd, 1);
  }
  if (!EFI_ERROR (Status)) {
    Status = FtsWriteChecked (mIntEnable, sizeof (mIntEnable));
  }
  DEBUG ((EFI_D_ERROR, "FTS: chip restarted itself; sense on again: %r\n", Status));
}

/* Live "Touch" row until the first touch, at most once a second. */
STATIC VOID
FtsUpdateRow (
  VOID
  )
{
  CHAR8  Text[FBCON_COLUMNS_MAX];

  if ((mTouchCount != 0) || ((mPollCount % ROW_UPDATE_POLLS) != 0)) {
    return;
  }
  if (mHaveOther) {
    AsciiSPrint (Text, sizeof (Text), "Touch: no touch yet: irq %u, events %u (%02x%02x), I2C err %u",
                 (UINT32)mIrqLowPolls, (UINT32)mEventCount, mLastOther[0], mLastOther[1],
                 (UINT32)mI2cErrors);
  } else {
    AsciiSPrint (Text, sizeof (Text), "Touch: no touch yet: irq %u, events %u, I2C err %u",
                 (UINT32)mIrqLowPolls, (UINT32)mEventCount, (UINT32)mI2cErrors);
  }
  if (AsciiStrCmp (Text, mTouchRow) != 0) {
    AsciiStrCpyS (mTouchRow, sizeof (mTouchRow), Text);
    DEBUG ((EFI_D_ERROR, FBCON_STATUS_ONLY (FBCON_ROW_TOUCH) "%a\n", Text));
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
  BOOLEAN       IrqLow;

  mPollCount++;

  /* The interrupt line is low while events are waiting. */
  IrqLow = (gGpioTlmm->Get (FTS_GPIO_IRQ) == 0);
  if (IrqLow) {
    mIrqLowPolls++;
  }

  if (IrqLow || ((mPollCount % POLL_FORCE_READ_EVERY) == 0)) {
    if (EFI_ERROR (FtsRead (CountReg, sizeof (CountReg), Raw, sizeof (Raw)))) {
      FtsI2cError ();
    } else {
      mI2cErrorRun = 0;
      Count = (UINTN)((Raw[0] | (Raw[1] << 8)) >> 10);
      if (Count > FTS_FIFO_MAX) {
        Count = FTS_FIFO_MAX;
      }
      if (Count != 0) {
        if (EFI_ERROR (FtsRead (&AllReg, 1, Buf, Count * FTS_EVENT_SIZE))) {
          FtsI2cError ();
        } else {
          mEventCount += Count;
          for (Index = 0; Index < Count; Index++) {
            FtsHandleEvent (&Buf[Index * FTS_EVENT_SIZE]);
          }
        }
      }
    }
  }

  if (mRestartPending) {
    FtsRestartSense ();
  }
  FtsUpdateRow ();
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

/* A write of the start sequence; Label (the command byte) is listed in Failed if the chip did not take it. */
STATIC EFI_STATUS
FtsStep (
  IN     CONST UINT8  *Buf,
  IN     UINTN        Len,
  IN     UINT8        Label,
  IN OUT CHAR8        *Failed,
  IN     UINTN        FailedSize
  )
{
  EFI_STATUS  Status;
  UINTN       Length;

  Status = FtsWriteChecked (Buf, Len);
  if (EFI_ERROR (Status)) {
    Length = AsciiStrLen (Failed);
    AsciiSPrint (&Failed[Length], FailedSize - Length, " %02x", Label);
  }
  return Status;
}

STATIC EFI_STATUS
FtsCmdStep (
  IN     UINT8  Cmd,
  IN OUT CHAR8  *Failed,
  IN     UINTN  FailedSize
  )
{
  return FtsStep (&Cmd, 1, Cmd, Failed, FailedSize);
}

/*
 * Start the chip in the order of Samsung's fts_init() (see the file header)
 * and print three log lines that fit the 60 columns of the screen log.
 */
STATIC EFI_STATUS
FtsInitChip (
  VOID
  )
{
  UINT8        IdReg[3]      = { 0xB6, 0x00, 0x07 };
  UINT8        Reset[4]      = { 0xB6, 0x00, 0x23, 0x01 };
  UINT8        SysReg1[4]    = { 0xB2, 0x07, 0xFB, 0x04 };  /* GetSystemStatus () */
  UINT8        SysReg2[4]    = { 0xB2, 0x17, 0xFB, 0x04 };
  UINT8        ChanReg[4]    = { 0xB2, 0x00, 0x14, 0x02 };  /* getChannelInfo () */
  CONST UINT8  WantRelease   = EVENTID_EXTERNAL_RELEASE_INFO;
  CONST UINT8  WantSleepOut  = EVENTID_SLEEPOUT_CONTROLLER_READY;
  CONST UINT8  WantSys1[3]   = { EVENTID_RESULT_READ_REGISTER, 0x07, 0xFB };
  CONST UINT8  WantSys2[3]   = { EVENTID_RESULT_READ_REGISTER, 0x17, 0xFB };
  CONST UINT8  WantChan[3]   = { EVENTID_RESULT_READ_REGISTER, 0x00, 0x14 };
  /* fts_fw_wait_for_event (0x03) after CX tuning, (0x07) after self tuning;
     Samsung's driver reads up to 301 times, 10 ms apart (about 3 s) */
  CONST UINT8  WantCxDone[3] = { EVENTID_STATUS_EVENT, 0x0B, 0x03 };
  CONST UINT8  WantSsDone[3] = { EVENTID_STATUS_EVENT, 0x0B, 0x07 };
  UINT8        StatusReg     = READ_STATUS;
  UINT8        Id[5];
  UINT8        Ev[FTS_EVENT_SIZE];
  UINT8        St[4];
  UINT8        Sys1      = 0;
  UINT8        Sys2      = 0;
  BOOLEAN      HaveSys   = FALSE;
  UINT8        Sense     = 0;
  UINT8        Force     = 0;
  BOOLEAN      HaveChan  = FALSE;
  BOOLEAN      CxOk;
  BOOLEAN      SsOk;
  CONST CHAR8  *Tune     = "";
  CHAR8        Failed[48];
  CHAR8        Line[128];
  UINTN        Length;
  UINTN        Index;
  UINTN        Try;
  EFI_STATUS   Status = EFI_DEVICE_ERROR;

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

  Failed[0]        = '\0';
  mInitEvCount     = 0;
  mInitI2cErrors   = 0;
  mHaveInternalRel = FALSE;
  mHaveFwMain      = FALSE;

  /* System reset, then "controller ready" (fts_systemreset, fts_wait_for_ready).
     Samsung's driver continues after an error event too; so do we. */
  FtsStep (Reset, sizeof (Reset), Reset[2], Failed, sizeof (Failed));
  MicroSecondDelay (10000);
  mResetStatus = FtsWaitForReady ();

  /* Release information (fts_get_version_info): 0x19 internal, 0x1A external */
  if (!EFI_ERROR (FtsCmdStep (FTS_CMD_RELEASEINFO, Failed, sizeof (Failed))) &&
      FtsWaitEvent (&WantRelease, 1, 300, Ev)) {
    mFwMain     = (UINT16)((Ev[1] << 8) | Ev[2]);
    mHaveFwMain = TRUE;
  }

  /* The two system status bytes (GetSystemStatus); read only */
  if (!EFI_ERROR (FtsStep (SysReg1, sizeof (SysReg1), SysReg1[0], Failed, sizeof (Failed))) &&
      !EFI_ERROR (FtsStep (SysReg2, sizeof (SysReg2), SysReg2[0], Failed, sizeof (Failed))) &&
      FtsWaitEvent (WantSys1, sizeof (WantSys1), 300, Ev)) {
    Sys1 = Ev[3];
    if (FtsWaitEvent (WantSys2, sizeof (WantSys2), 300, Ev)) {
      Sys2    = Ev[3];
      HaveSys = TRUE;
    }
  }

  /*
   * Samsung's driver re-tunes when they differ and saves the result in the
   * chip's flash (fts_fw_init).  Here: the same tuning with its delays, for
   * this session only; FB / FC (save) are never sent.
   */
  if (HaveSys && (Sys1 != Sys2)) {
    Tune = " tune failed";
    if (!EFI_ERROR (FtsCmdStep (SLEEPOUT, Failed, sizeof (Failed)))) {
      MicroSecondDelay (200000);
      CxOk = !EFI_ERROR (FtsCmdStep (CX_TUNNING, Failed, sizeof (Failed)));
      MicroSecondDelay (300000);
      CxOk = FtsWaitEvent (WantCxDone, sizeof (WantCxDone), 3000, NULL) && CxOk;
      SsOk = !EFI_ERROR (FtsCmdStep (SELF_AUTO_TUNE, Failed, sizeof (Failed)));
      MicroSecondDelay (300000);
      SsOk = FtsWaitEvent (WantSsDone, sizeof (WantSsDone), 3000, NULL) && SsOk;
      Tune = (CxOk && SsOk) ? " tuned" : " tune ?";
    }
  }

  /* Sleep out; Linux stmfts.c waits for event 0x11 here */
  FtsCmdStep (SLEEPOUT, Failed, sizeof (Failed));
  FtsWaitEvent (&WantSleepOut, 1, 300, NULL);

  FtsCmdStep (SENSEON, Failed, sizeof (Failed));
  FtsWaitEvent (NULL, 0, 50, NULL);

  /* Channel lengths (getChannelInfo); also the pause Samsung's driver has here */
  if (!EFI_ERROR (FtsStep (ChanReg, sizeof (ChanReg), ChanReg[0], Failed, sizeof (Failed))) &&
      FtsWaitEvent (WantChan, sizeof (WantChan), 300, Ev)) {
    Sense    = Ev[3];
    Force    = Ev[4];
    HaveChan = TRUE;
  }

  FtsCmdStep (FORCECALIBRATION, Failed, sizeof (Failed));
  FtsWaitEvent (NULL, 0, 300, NULL);
  FtsCmdStep (FLUSHBUFFER, Failed, sizeof (Failed));
  MicroSecondDelay (10000);
  FtsStep (mIntEnable, sizeof (mIntEnable), mIntEnable[2], Failed, sizeof (Failed));

  /* READ_STATUS, as fts_init () ends */
  if (EFI_ERROR (FtsRead (&StatusReg, 1, St, sizeof (St)))) {
    SetMem (St, sizeof (St), 0xEE);
  }

  /* Line 1: chip and firmware (internal: fw, config; external: main) */
  AsciiSPrint (Line, sizeof (Line), "FTS: id %02x %02x %02x %02x",
               mChipId[0], mChipId[1], mChipId[2], mChipId[3]);
  Length = AsciiStrLen (Line);
  if (mHaveInternalRel) {
    AsciiSPrint (&Line[Length], sizeof (Line) - Length, ", fw %02x%02x cfg %02x%02x",
                 mInternalRel[3], mInternalRel[4], mInternalRel[6], mInternalRel[5]);
    Length = AsciiStrLen (Line);
  }
  if (mHaveFwMain) {
    AsciiSPrint (&Line[Length], sizeof (Line) - Length, " main %04x", (UINT32)mFwMain);
  } else {
    AsciiSPrint (&Line[Length], sizeof (Line) - Length, ", no release info");
  }
  DEBUG ((EFI_D_ERROR, "%a\n", Line));

  /* Line 2: system status bytes, channels, READ_STATUS */
  if (HaveSys) {
    AsciiSPrint (Line, sizeof (Line), "FTS: sys %02x/%02x%a", Sys1, Sys2, Tune);
  } else {
    AsciiSPrint (Line, sizeof (Line), "FTS: sys ?");
  }
  Length = AsciiStrLen (Line);
  if (HaveChan) {
    AsciiSPrint (&Line[Length], sizeof (Line) - Length, ", ch %ux%u", Sense, Force);
  } else {
    AsciiSPrint (&Line[Length], sizeof (Line) - Length, ", ch ?");
  }
  Length = AsciiStrLen (Line);
  AsciiSPrint (&Line[Length], sizeof (Line) - Length, ", status %02x %02x %02x %02x",
               St[0], St[1], St[2], St[3]);
  DEBUG ((EFI_D_ERROR, "%a\n", Line));

  /* Line 3: commands the chip did not take, reset result, other events */
  if (Failed[0] == '\0') {
    AsciiSPrint (Line, sizeof (Line), "FTS: cmds ok");
  } else {
    AsciiSPrint (Line, sizeof (Line), "FTS: not taken:%a", Failed);
  }
  Length = AsciiStrLen (Line);
  if (EFI_ERROR (mResetStatus)) {
    AsciiSPrint (&Line[Length], sizeof (Line) - Length, ", reset %r", mResetStatus);
    Length = AsciiStrLen (Line);
  }
  AsciiSPrint (&Line[Length], sizeof (Line) - Length, "; ev");
  Length = AsciiStrLen (Line);
  if (mInitEvCount == 0) {
    AsciiSPrint (&Line[Length], sizeof (Line) - Length, " none");
  }
  for (Index = 0; (Index < mInitEvCount) && (Index < INIT_EVENTS_SHOWN); Index++) {
    Length = AsciiStrLen (Line);
    AsciiSPrint (&Line[Length], sizeof (Line) - Length, " %02x%02x",
                 mInitEv[Index][0], mInitEv[Index][1]);
  }
  if (mInitEvCount > INIT_EVENTS_SHOWN) {
    Length = AsciiStrLen (Line);
    AsciiSPrint (&Line[Length], sizeof (Line) - Length, " +%u",
                 (UINT32)(mInitEvCount - INIT_EVENTS_SHOWN));
  }
  if (mInitI2cErrors != 0) {
    Length = AsciiStrLen (Line);
    AsciiSPrint (&Line[Length], sizeof (Line) - Length, ", %u I2C err", (UINT32)mInitI2cErrors);
  }
  DEBUG ((EFI_D_ERROR, "%a\n", Line));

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

  if (Cycle != 0) {
    DEBUG ((EFI_D_ERROR, "FTS: answered after %u power cycle(s)\n", (UINT32)Cycle));
  }
  /* The three FTS log lines have the details; the live row follows after a second. */
  if (mResetStatus == EFI_SUCCESS) {
    DEBUG ((EFI_D_ERROR, FBCON_STATUS_ONLY (FBCON_ROW_TOUCH) "Touch: ready, touch the screen to test\n"));
  } else {
    DEBUG ((EFI_D_ERROR, FBCON_STATUS_ONLY (FBCON_ROW_TOUCH) "Touch: reset %r; touch the screen to test\n",
            mResetStatus));
  }
  return EFI_SUCCESS;
}
