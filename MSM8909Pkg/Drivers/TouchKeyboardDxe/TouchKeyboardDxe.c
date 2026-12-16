/** @file
  On-screen touch keyboard of the SM-N7502 build (UEFI Shell, setup menu).

  The keyboard is drawn in the scrolling part of the screen log at the bottom
  of the panel (FbConGetLogArea); the pinned status rows above it and the
  console (GOP screen) above them stay as they are.  Touches come from
  FtsTouchDxe (TOUCH_STATE_PROTOCOL, panel pixels).  Keys go into a queue
  that the keypad library drains (TOUCH_KEYBOARD_PROTOCOL), so they reach
  the console and the boot manager's hot keys like the side buttons.

  Life cycle
    boot         the log is shown and the keyboard is closed; a tap anywhere
                 on the screen sends Enter, which opens the setup menu during
                 the boot countdown (the Power key does the same)
    firmware UI  when the UEFI Shell or the setup menu (UiApp) is loaded, or
                 any boot option starts (ReadyToBoot), the keyboard opens
    Log key      closes the keyboard and shows the log; a tap on the log opens
                 the keyboard again
    ExitBootServices  drawing stops

  Layout and key handling follow the SM-T550 TouchKeyboardDxe (same author),
  without its console hook: menus are used with the arrow keys here.

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/

#include <PiDxe.h>

#include <Library/BaseLib.h>
#include <Library/BaseMemoryLib.h>
#include <Library/CacheMaintenanceLib.h>
#include <Library/DebugLib.h>
#include <Library/DevicePathLib.h>
#include <Library/FrameBufferSerialPortLib.h>
#include <Library/MemoryAllocationLib.h>
#include <Library/PcdLib.h>
#include <Library/PrintLib.h>
#include <Library/UefiBootServicesTableLib.h>

#include <Guid/EventGroup.h>
#include <Protocol/DevicePath.h>
#include <Protocol/LoadedImage.h>
#include <Protocol/TouchKeyboard.h>
#include <Protocol/TouchState.h>

//
// font5x12.h defines a global table; FrameBufferSerialPortLib (linked in
// through DebugLib) defines the same symbol.  Rename this module's copy.
//
#define font5x12  mTouchKbdFont5x12
#include <Resources/font5x12.h>
#undef font5x12

#define FB_BASE               ((UINTN)FixedPcdGet32 (PcdMipiFrameBufferAddress))
#define FB_WIDTH              ((UINTN)FixedPcdGet32 (PcdMipiFrameBufferWidth))
#define FB_HEIGHT             ((UINTN)FixedPcdGet32 (PcdMipiFrameBufferHeight))

#define KBD_ROWS              5
#define KBD_UNITS_PER_ROW     15
#define KBD_MIN_ROW_HEIGHT    40
#define KBD_POLL_100NS        (20 * 10000)    /* 20 ms */
#define KBD_REPEAT_DELAY      25              /* polls: 500 ms */
#define KBD_REPEAT_RATE       4               /* polls: 80 ms */
#define KBD_KEY_GAP           3               /* pixels between keys */
#define KBD_QUEUE_SIZE        32
#define KBD_LOGGED_TAPS       6               /* screen taps printed in the log */

#define COLOR_BACKGROUND      0x00181818
#define COLOR_KEY             0x00404040
#define COLOR_KEY_SPECIAL     0x00303848
#define COLOR_KEY_PRESSED     0x002080FF
#define COLOR_KEY_LATCHED     0x00A06000
#define COLOR_LABEL           0x00FFFFFF

typedef enum {
  KeyChar,       // printable: Normal / Shifted characters
  KeyScan,       // EFI scan code in Normal
  KeyEnter,
  KeyBackspace,
  KeyTab,
  KeyShift,
  KeyCaps,
  KeyCtrl,
  KeyFn,
  KeyLog         // close the keyboard, show the log
} KEY_KIND;

typedef struct {
  UINT8          Units;
  KEY_KIND       Kind;
  CHAR16         Normal;      // KeyChar: character; KeyScan: scan code
  CHAR16         Shifted;     // KeyChar: shifted character
  UINT16         FnScan;      // scan code with Fn latched (0: none)
  CONST CHAR8    *Label;      // NULL: draw the character itself
} KEY_DEF;

//
// Every row adds up to KBD_UNITS_PER_ROW units.
//
STATIC CONST KEY_DEF  mRow0[] = {
  { 1, KeyScan,      SCAN_ESC, 0,    0,        "Esc"  },
  { 1, KeyChar,      L'1',     L'!', SCAN_F1,  NULL   },
  { 1, KeyChar,      L'2',     L'@', SCAN_F2,  NULL   },
  { 1, KeyChar,      L'3',     L'#', SCAN_F3,  NULL   },
  { 1, KeyChar,      L'4',     L'$', SCAN_F4,  NULL   },
  { 1, KeyChar,      L'5',     L'%', SCAN_F5,  NULL   },
  { 1, KeyChar,      L'6',     L'^', SCAN_F6,  NULL   },
  { 1, KeyChar,      L'7',     L'&', SCAN_F7,  NULL   },
  { 1, KeyChar,      L'8',     L'*', SCAN_F8,  NULL   },
  { 1, KeyChar,      L'9',     L'(', SCAN_F9,  NULL   },
  { 1, KeyChar,      L'0',     L')', SCAN_F10, NULL   },
  { 1, KeyChar,      L'-',     L'_', SCAN_F11, NULL   },
  { 1, KeyChar,      L'=',     L'+', SCAN_F12, NULL   },
  { 2, KeyBackspace, 0,        0,    0,        "Bksp" },
};

STATIC CONST KEY_DEF  mRow1[] = {
  { 1, KeyTab,  0,           0,    0,           "Tab" },
  { 1, KeyChar, L'q',        L'Q', 0,           NULL  },
  { 1, KeyChar, L'w',        L'W', 0,           NULL  },
  { 1, KeyChar, L'e',        L'E', 0,           NULL  },
  { 1, KeyChar, L'r',        L'R', 0,           NULL  },
  { 1, KeyChar, L't',        L'T', 0,           NULL  },
  { 1, KeyChar, L'y',        L'Y', 0,           NULL  },
  { 1, KeyChar, L'u',        L'U', 0,           NULL  },
  { 1, KeyChar, L'i',        L'I', 0,           NULL  },
  { 1, KeyChar, L'o',        L'O', 0,           NULL  },
  { 1, KeyChar, L'p',        L'P', 0,           NULL  },
  { 1, KeyChar, L'[',        L'{', 0,           NULL  },
  { 1, KeyChar, L']',        L'}', 0,           NULL  },
  { 1, KeyChar, L'\\',       L'|', 0,           NULL  },
  { 1, KeyScan, SCAN_DELETE, 0,    SCAN_INSERT, "Del" },
};

STATIC CONST KEY_DEF  mRow2[] = {
  { 2, KeyCaps,  0,     0,    0, "Caps"  },
  { 1, KeyChar,  L'a',  L'A', 0, NULL    },
  { 1, KeyChar,  L's',  L'S', 0, NULL    },
  { 1, KeyChar,  L'd',  L'D', 0, NULL    },
  { 1, KeyChar,  L'f',  L'F', 0, NULL    },
  { 1, KeyChar,  L'g',  L'G', 0, NULL    },
  { 1, KeyChar,  L'h',  L'H', 0, NULL    },
  { 1, KeyChar,  L'j',  L'J', 0, NULL    },
  { 1, KeyChar,  L'k',  L'K', 0, NULL    },
  { 1, KeyChar,  L'l',  L'L', 0, NULL    },
  { 1, KeyChar,  L';',  L':', 0, NULL    },
  { 1, KeyChar,  L'\'', L'"', 0, NULL    },
  { 2, KeyEnter, 0,     0,    0, "Enter" },
};

STATIC CONST KEY_DEF  mRow3[] = {
  { 2, KeyShift, 0,              0,    0, "Shift" },
  { 1, KeyChar,  L'z',           L'Z', 0, NULL    },
  { 1, KeyChar,  L'x',           L'X', 0, NULL    },
  { 1, KeyChar,  L'c',           L'C', 0, NULL    },
  { 1, KeyChar,  L'v',           L'V', 0, NULL    },
  { 1, KeyChar,  L'b',           L'B', 0, NULL    },
  { 1, KeyChar,  L'n',           L'N', 0, NULL    },
  { 1, KeyChar,  L'm',           L'M', 0, NULL    },
  { 1, KeyChar,  L',',           L'<', 0, NULL    },
  { 1, KeyChar,  L'.',           L'>', 0, NULL    },
  { 1, KeyChar,  L'/',           L'?', 0, NULL    },
  { 1, KeyScan,  SCAN_PAGE_UP,   0,    0, "PgU"   },
  { 1, KeyScan,  SCAN_UP,        0,    0, "Up"    },
  { 1, KeyScan,  SCAN_PAGE_DOWN, 0,    0, "PgD"   },
};

STATIC CONST KEY_DEF  mRow4[] = {
  { 2, KeyCtrl, 0,          0,    0, "Ctrl"  },
  { 2, KeyFn,   0,          0,    0, "Fn"    },
  { 1, KeyLog,  0,          0,    0, "Log"   },
  { 1, KeyChar, L'`',       L'~', 0, NULL    },
  { 4, KeyChar, L' ',       L' ', 0, "Space" },
  { 1, KeyScan, SCAN_HOME,  0,    0, "Hom"   },
  { 1, KeyScan, SCAN_LEFT,  0,    0, "<"     },
  { 1, KeyScan, SCAN_DOWN,  0,    0, "Dn"    },
  { 1, KeyScan, SCAN_RIGHT, 0,    0, ">"     },
  { 1, KeyScan, SCAN_END,   0,    0, "End"   },
};

typedef struct {
  CONST KEY_DEF  *Keys;
  UINTN          Count;
} KEY_ROW;

STATIC CONST KEY_ROW  mRows[KBD_ROWS] = {
  { mRow0, ARRAY_SIZE (mRow0) },
  { mRow1, ARRAY_SIZE (mRow1) },
  { mRow2, ARRAY_SIZE (mRow2) },
  { mRow3, ARRAY_SIZE (mRow3) },
  { mRow4, ARRAY_SIZE (mRow4) },
};

/* FILE_GUIDs of UiApp (MdeModulePkg) and the UEFI Shell (ShellPkg) */
STATIC CONST EFI_GUID  mUiAppFileGuid = {
  0x462CAA21, 0x7614, 0x4503, { 0x83, 0x6E, 0x8A, 0xB6, 0xF4, 0x66, 0x23, 0x31 }
};
STATIC CONST EFI_GUID  mShellFileGuid = {
  0x7C04A583, 0x9E3E, 0x4F1C, { 0xAD, 0x65, 0xE0, 0x52, 0x68, 0xD0, 0xB4, 0xD1 }
};

STATIC TOUCH_STATE_PROTOCOL     *mTouch;
STATIC TOUCH_KEYBOARD_PROTOCOL  mKeyboardProtocol;
STATIC EFI_EVENT                mPollEvent;
STATIC EFI_EVENT                mReadyToBootEvent;
STATIC EFI_EVENT                mExitBootServicesEvent;
STATIC EFI_EVENT                mImageLoadEvent;
STATIC VOID                     *mImageLoadRegistration;

STATIC UINT32   *mBackBuffer;      // the keyboard area
STATIC UINT32   mWidth;
STATIC UINT32   mTop;              // first panel line of the keyboard area
STATIC UINT32   mHeight;

STATIC BOOLEAN  mActive  = TRUE;   // FALSE after ExitBootServices
STATIC BOOLEAN  mPreBoot = TRUE;   // nothing started by the boot manager yet
STATIC BOOLEAN  mOpen;             // keyboard drawn, log hidden

STATIC BOOLEAN  mShift;
STATIC BOOLEAN  mCaps;
STATIC BOOLEAN  mCtrl;
STATIC BOOLEAN  mFn;

STATIC BOOLEAN  mTouching;
STATIC INTN     mPressedRow = -1;
STATIC INTN     mPressedCol = -1;
STATIC BOOLEAN  mRepeat;
STATIC UINTN    mHoldPolls;
STATIC UINTN    mLoggedTaps;

/* Key queue: the poll timer produces, the keypad (ReadKey) consumes. */
STATIC EFI_KEY_DATA     mQueue[KBD_QUEUE_SIZE];
STATIC volatile UINT32  mQueueHead;
STATIC volatile UINT32  mQueueTail;

STATIC
VOID
SendKey (
  IN UINT16  ScanCode,
  IN CHAR16  Char,
  IN UINT32  ShiftState
  )
{
  UINT32        Head = mQueueHead;
  EFI_KEY_DATA  *Entry;

  if ((UINT32)(Head - mQueueTail) >= KBD_QUEUE_SIZE) {
    return;     // full: drop the key
  }

  Entry = &mQueue[Head % KBD_QUEUE_SIZE];
  ZeroMem (Entry, sizeof (*Entry));
  Entry->Key.ScanCode           = ScanCode;
  Entry->Key.UnicodeChar        = Char;
  Entry->KeyState.KeyShiftState = ShiftState;
  MemoryFence ();
  mQueueHead = Head + 1;
}

STATIC
EFI_STATUS
EFIAPI
KbdReadKey (
  IN  TOUCH_KEYBOARD_PROTOCOL  *This,
  OUT EFI_KEY_DATA             *KeyData
  )
{
  UINT32  Tail;

  if (KeyData == NULL) {
    return EFI_INVALID_PARAMETER;
  }

  Tail = mQueueTail;
  if (Tail == mQueueHead) {
    return EFI_NOT_READY;
  }

  MemoryFence ();
  CopyMem (KeyData, &mQueue[Tail % KBD_QUEUE_SIZE], sizeof (*KeyData));
  MemoryFence ();
  mQueueTail = Tail + 1;
  return EFI_SUCCESS;
}

STATIC
VOID
KeyRect (
  IN  UINTN   Row,
  IN  UINTN   Col,
  OUT UINT32  *X0,
  OUT UINT32  *Y0,
  OUT UINT32  *X1,
  OUT UINT32  *Y1
  )
{
  UINTN  Unit = 0;
  UINTN  Index;

  for (Index = 0; Index < Col; Index++) {
    Unit += mRows[Row].Keys[Index].Units;
  }

  *X0 = (UINT32)((Unit * mWidth) / KBD_UNITS_PER_ROW);
  *X1 = (UINT32)(((Unit + mRows[Row].Keys[Col].Units) * mWidth) / KBD_UNITS_PER_ROW);
  *Y0 = (UINT32)((Row * mHeight) / KBD_ROWS);
  *Y1 = (UINT32)(((Row + 1) * mHeight) / KBD_ROWS);
}

STATIC
VOID
FillRect (
  IN UINT32  X0,
  IN UINT32  Y0,
  IN UINT32  X1,
  IN UINT32  Y1,
  IN UINT32  Color
  )
{
  UINT32  X;
  UINT32  Y;

  for (Y = Y0; (Y < Y1) && (Y < mHeight); Y++) {
    for (X = X0; (X < X1) && (X < mWidth); X++) {
      mBackBuffer[Y * mWidth + X] = Color;
    }
  }
}

STATIC
VOID
DrawGlyph (
  IN UINT32  X,
  IN UINT32  Y,
  IN CHAR8   Char,
  IN UINT32  Scale
  )
{
  CONST unsigned  *Glyph;
  UINT32          Row;
  UINT32          Col;
  UINT32          Bits;
  UINT32          Sx;
  UINT32          Sy;
  UINT32          Px;
  UINT32          Py;
  UINT8           Code = (UINT8)Char;

  if ((Code < 32) || (Code > 126)) {
    Code = '?';
  }

  Glyph = &mTouchKbdFont5x12[(Code - 32) * 2];
  for (Row = 0; Row < FONT_HEIGHT; Row++) {
    Bits = (Row < FONT_HEIGHT / 2) ? (Glyph[0] >> (Row * FONT_WIDTH))
                                   : (Glyph[1] >> ((Row - FONT_HEIGHT / 2) * FONT_WIDTH));
    for (Col = 0; Col < FONT_WIDTH; Col++) {
      if ((Bits & (1U << Col)) == 0) {
        continue;
      }
      for (Sy = 0; Sy < Scale; Sy++) {
        for (Sx = 0; Sx < Scale; Sx++) {
          Px = X + Col * Scale + Sx;
          Py = Y + Row * Scale + Sy;
          if ((Px < mWidth) && (Py < mHeight)) {
            mBackBuffer[Py * mWidth + Px] = COLOR_LABEL;
          }
        }
      }
    }
  }
}

/* Centered label: single characters large, words smaller. */
STATIC
VOID
DrawLabel (
  IN UINT32       X0,
  IN UINT32       Y0,
  IN UINT32       X1,
  IN UINT32       Y1,
  IN CONST CHAR8  *Text
  )
{
  UINT32  Len   = (UINT32)AsciiStrLen (Text);
  UINT32  Scale = (Len == 1) ? 3 : 2;
  UINT32  CharW = (FONT_WIDTH + 1) * Scale;
  UINT32  TextW = (Len * CharW > Scale) ? Len * CharW - Scale : 0;
  UINT32  TextH = FONT_HEIGHT * Scale;
  UINT32  X;
  UINT32  Y;
  UINT32  Index;

  X = (X1 - X0 > TextW) ? X0 + (X1 - X0 - TextW) / 2 : X0;
  Y = (Y1 - Y0 > TextH) ? Y0 + (Y1 - Y0 - TextH) / 2 : Y0;
  for (Index = 0; Index < Len; Index++) {
    DrawGlyph (X + Index * CharW, Y, Text[Index], Scale);
  }
}

STATIC
BOOLEAN
UpperCaseActive (
  IN CONST KEY_DEF  *Key
  )
{
  BOOLEAN  Letter = (BOOLEAN)((Key->Normal >= L'a') && (Key->Normal <= L'z'));

  return (BOOLEAN)(Letter ? (mShift != mCaps) : mShift);
}

STATIC
VOID
DrawKey (
  IN UINTN  Row,
  IN UINTN  Col
  )
{
  CONST KEY_DEF  *Key = &mRows[Row].Keys[Col];
  UINT32         X0;
  UINT32         Y0;
  UINT32         X1;
  UINT32         Y1;
  UINT32         Color;
  CHAR8          Text[8];

  KeyRect (Row, Col, &X0, &Y0, &X1, &Y1);

  Color = (Key->Kind == KeyChar) ? COLOR_KEY : COLOR_KEY_SPECIAL;
  if (((Key->Kind == KeyShift) && mShift) || ((Key->Kind == KeyCaps) && mCaps) ||
      ((Key->Kind == KeyCtrl) && mCtrl) || ((Key->Kind == KeyFn) && mFn)) {
    Color = COLOR_KEY_LATCHED;
  }
  if (((INTN)Row == mPressedRow) && ((INTN)Col == mPressedCol)) {
    Color = COLOR_KEY_PRESSED;
  }

  FillRect (X0, Y0, X1, Y1, COLOR_BACKGROUND);
  FillRect (X0 + KBD_KEY_GAP, Y0 + KBD_KEY_GAP, X1 - KBD_KEY_GAP, Y1 - KBD_KEY_GAP, Color);

  if (mFn && (Key->FnScan >= SCAN_F1) && (Key->FnScan <= SCAN_F12)) {
    AsciiSPrint (Text, sizeof (Text), "F%u", (UINT32)(Key->FnScan - SCAN_F1 + 1));
  } else if (mFn && (Key->FnScan == SCAN_INSERT)) {
    AsciiStrCpyS (Text, sizeof (Text), "Ins");
  } else if (Key->Label != NULL) {
    AsciiStrCpyS (Text, sizeof (Text), Key->Label);
  } else {
    Text[0] = (CHAR8)(UpperCaseActive (Key) ? Key->Shifted : Key->Normal);
    Text[1] = '\0';
  }

  DrawLabel (X0, Y0, X1, Y1, Text);
}

/* Copy rows [Y0, Y1) of the keyboard area to the panel. */
STATIC
VOID
Present (
  IN UINT32  Y0,
  IN UINT32  Y1
  )
{
  UINT32  Y;
  UINTN   Line;

  if (!mActive || !mOpen) {
    return;
  }
  if (Y1 > mHeight) {
    Y1 = mHeight;
  }
  if (Y0 >= Y1) {
    return;
  }

  for (Y = Y0; Y < Y1; Y++) {
    Line = FB_BASE + ((UINTN)(mTop + Y) * mWidth) * sizeof (UINT32);
    CopyMem ((VOID *)Line, &mBackBuffer[(UINTN)Y * mWidth], (UINTN)mWidth * sizeof (UINT32));
  }

  WriteBackInvalidateDataCacheRange (
    (VOID *)(FB_BASE + ((UINTN)(mTop + Y0) * mWidth) * sizeof (UINT32)),
    (UINTN)(Y1 - Y0) * mWidth * sizeof (UINT32)
    );
}

STATIC
VOID
PresentKey (
  IN UINTN  Row,
  IN UINTN  Col
  )
{
  UINT32  X0;
  UINT32  Y0;
  UINT32  X1;
  UINT32  Y1;

  KeyRect (Row, Col, &X0, &Y0, &X1, &Y1);
  Present (Y0, Y1);
}

STATIC
VOID
DrawKeyboard (
  VOID
  )
{
  UINTN  Row;
  UINTN  Col;

  FillRect (0, 0, mWidth, mHeight, COLOR_BACKGROUND);
  for (Row = 0; Row < KBD_ROWS; Row++) {
    for (Col = 0; Col < mRows[Row].Count; Col++) {
      DrawKey (Row, Col);
    }
  }

  Present (0, mHeight);
}

STATIC
VOID
OpenKeyboard (
  VOID
  )
{
  if (mOpen || !mActive) {
    return;
  }

  mShift      = FALSE;
  mCtrl       = FALSE;
  mFn         = FALSE;
  mPressedRow = -1;
  mPressedCol = -1;

  /* The log stops drawing first, then the area is ours. */
  FbConSetLogHidden (TRUE);
  mOpen = TRUE;
  DrawKeyboard ();
}

STATIC
VOID
CloseKeyboard (
  VOID
  )
{
  if (!mOpen) {
    return;
  }

  mOpen       = FALSE;
  mPressedRow = -1;
  mPressedCol = -1;
  FbConSetLogHidden (FALSE);    // draws the log over the keyboard area
  DEBUG ((EFI_D_ERROR, "Keyboard: closed; tap this log to open it again\n"));
}

/* Key under panel pixel (X, Y), if the keyboard is there. */
STATIC
BOOLEAN
HitTest (
  IN  UINT32  X,
  IN  UINT32  Y,
  OUT INTN    *Row,
  OUT INTN    *Col
  )
{
  UINTN   R;
  UINTN   C;
  UINT32  X0;
  UINT32  Y0;
  UINT32  X1;
  UINT32  Y1;
  UINT32  LocalY;

  if ((Y < mTop) || (Y >= mTop + mHeight) || (X >= mWidth)) {
    return FALSE;
  }

  LocalY = Y - mTop;
  for (R = 0; R < KBD_ROWS; R++) {
    for (C = 0; C < mRows[R].Count; C++) {
      KeyRect (R, C, &X0, &Y0, &X1, &Y1);
      if ((X >= X0) && (X < X1) && (LocalY >= Y0) && (LocalY < Y1)) {
        *Row = (INTN)R;
        *Col = (INTN)C;
        return TRUE;
      }
    }
  }

  return FALSE;
}

/**
  Act on a key press.  Returns TRUE if the key repeats while it is held.
**/
STATIC
BOOLEAN
PressKey (
  IN UINTN  Row,
  IN UINTN  Col
  )
{
  CONST KEY_DEF  *Key       = &mRows[Row].Keys[Col];
  UINT32         ShiftState = EFI_SHIFT_STATE_VALID;
  BOOLEAN        Repeat     = TRUE;
  CHAR16         Char;

  if (mCtrl) {
    ShiftState |= EFI_LEFT_CONTROL_PRESSED;
  }

  switch (Key->Kind) {
    case KeyShift:
      mShift = (BOOLEAN)!mShift;
      DrawKeyboard ();
      return FALSE;
    case KeyCaps:
      mCaps = (BOOLEAN)!mCaps;
      DrawKeyboard ();
      return FALSE;
    case KeyCtrl:
      mCtrl = (BOOLEAN)!mCtrl;
      DrawKey (Row, Col);
      PresentKey (Row, Col);
      return FALSE;
    case KeyFn:
      mFn = (BOOLEAN)!mFn;
      DrawKeyboard ();
      return FALSE;
    case KeyLog:
      CloseKeyboard ();
      return FALSE;

    case KeyEnter:
      SendKey (SCAN_NULL, CHAR_CARRIAGE_RETURN, ShiftState);
      Repeat = FALSE;
      break;
    case KeyBackspace:
      SendKey (SCAN_NULL, CHAR_BACKSPACE, ShiftState);
      break;
    case KeyTab:
      SendKey (SCAN_NULL, CHAR_TAB, ShiftState);
      Repeat = FALSE;
      break;
    case KeyScan:
      if (mFn && (Key->FnScan != 0)) {
        SendKey (Key->FnScan, CHAR_NULL, ShiftState);
        Repeat = FALSE;
      } else {
        SendKey ((UINT16)Key->Normal, CHAR_NULL, ShiftState);
        Repeat = (BOOLEAN)(Key->Normal != SCAN_ESC);
      }
      break;
    case KeyChar:
    default:
      if (mFn && (Key->FnScan != 0)) {
        SendKey (Key->FnScan, CHAR_NULL, ShiftState);
        Repeat = FALSE;
        break;
      }
      Char = UpperCaseActive (Key) ? Key->Shifted : Key->Normal;
      if (mCtrl && (((Char >= L'a') && (Char <= L'z')) || ((Char >= L'A') && (Char <= L'Z')))) {
        //
        // Ctrl+letter: control character, as UsbKbDxe reports it (the
        // Shell's Ctrl-C notify is registered for 0x03 with Ctrl state).
        //
        Char  &= 0x1F;
        Repeat = FALSE;
      }
      SendKey (SCAN_NULL, Char, ShiftState);
      break;
  }

  //
  // Shift, Ctrl and Fn apply to one key.
  //
  if (mShift || mCtrl || mFn) {
    mShift = FALSE;
    mCtrl  = FALSE;
    mFn    = FALSE;
    DrawKeyboard ();
  }

  return Repeat;
}

STATIC
VOID
EFIAPI
PollTouch (
  IN EFI_EVENT  Event,
  IN VOID       *Context
  )
{
  BOOLEAN  Touching;
  UINT32   X = 0;
  UINT32   Y = 0;
  INTN     Row;
  INTN     Col;

  if (!mActive) {
    return;
  }

  Touching = mTouch->GetCurrent (mTouch, &X, &Y);

  if (Touching && !mTouching) {
    if (mOpen) {
      if (HitTest (X, Y, &Row, &Col)) {
        mPressedRow = Row;
        mPressedCol = Col;
        mHoldPolls  = 0;
        DrawKey ((UINTN)Row, (UINTN)Col);
        PresentKey ((UINTN)Row, (UINTN)Col);
        mRepeat = PressKey ((UINTN)Row, (UINTN)Col);
      }
      /* Taps above the keyboard (console, status rows) are ignored. */
    } else if (mPreBoot) {
      /*
       * Boot countdown: a tap anywhere sends Enter, the setup hot key.
       * At most one waiting tap, so taps made during the boot log are not
       * all delivered at once later.
       */
      if (mQueueHead == mQueueTail) {
        SendKey (SCAN_NULL, CHAR_CARRIAGE_RETURN, EFI_SHIFT_STATE_VALID);
      }
      if (mLoggedTaps < KBD_LOGGED_TAPS) {
        mLoggedTaps++;
        DEBUG ((EFI_D_ERROR, "Keyboard: screen tap at %u,%u = Enter (opens Setup during the countdown)\n",
                X, Y));
      }
    } else if (Y >= mTop) {
      OpenKeyboard ();
    }
  } else if (!Touching && mTouching) {
    if (mPressedRow >= 0) {
      Row         = mPressedRow;
      Col         = mPressedCol;
      mPressedRow = -1;
      mPressedCol = -1;
      if (mOpen) {
        DrawKey ((UINTN)Row, (UINTN)Col);
        PresentKey ((UINTN)Row, (UINTN)Col);
      }
    }
  } else if (Touching && mOpen && (mPressedRow >= 0) && mRepeat) {
    mHoldPolls++;
    if ((mHoldPolls >= KBD_REPEAT_DELAY) &&
        (((mHoldPolls - KBD_REPEAT_DELAY) % KBD_REPEAT_RATE) == 0)) {
      PressKey ((UINTN)mPressedRow, (UINTN)mPressedCol);
    }
  }

  mTouching = Touching;
}

/**
  TRUE if Image was loaded from the firmware volume file of the UEFI Shell
  or UiApp.
**/
STATIC
BOOLEAN
IsFirmwareUiImage (
  IN EFI_LOADED_IMAGE_PROTOCOL  *Image
  )
{
  EFI_DEVICE_PATH_PROTOCOL  *Node;
  EFI_GUID                  FileName;
  UINTN                     Guard;

  if ((Image == NULL) || (Image->FilePath == NULL)) {
    return FALSE;
  }

  Node = Image->FilePath;
  for (Guard = 0; (Guard < 16) && !IsDevicePathEnd (Node); Guard++) {
    if (DevicePathNodeLength (Node) < sizeof (EFI_DEVICE_PATH_PROTOCOL)) {
      break;
    }
    if ((DevicePathType (Node) == MEDIA_DEVICE_PATH) &&
        (DevicePathSubType (Node) == MEDIA_PIWG_FW_FILE_DP) &&
        (DevicePathNodeLength (Node) >= sizeof (MEDIA_FW_VOL_FILEPATH_DEVICE_PATH))) {
      CopyMem (&FileName, &((MEDIA_FW_VOL_FILEPATH_DEVICE_PATH *)Node)->FvFileName,
               sizeof (FileName));
      return (BOOLEAN)(CompareGuid (&FileName, &mShellFileGuid) ||
                       CompareGuid (&FileName, &mUiAppFileGuid));
    }
    Node = NextDevicePathNode (Node);
  }

  return FALSE;
}

//
// The boot manager starts UiApp as the setup menu (hot key) without
// signalling ReadyToBoot, so image loads are watched as well.
//
STATIC
VOID
EFIAPI
OnImageLoad (
  IN EFI_EVENT  Event,
  IN VOID       *Context
  )
{
  EFI_HANDLE                 Handle;
  UINTN                      Size;
  EFI_LOADED_IMAGE_PROTOCOL  *Image;

  for ( ; ; ) {
    Size = sizeof (Handle);
    if (EFI_ERROR (gBS->LocateHandle (ByRegisterNotify, NULL, mImageLoadRegistration,
                                      &Size, &Handle))) {
      break;
    }
    if (EFI_ERROR (gBS->HandleProtocol (Handle, &gEfiLoadedImageProtocolGuid,
                                        (VOID **)&Image))) {
      continue;
    }
    if (IsFirmwareUiImage (Image)) {
      mPreBoot = FALSE;
      OpenKeyboard ();
    }
  }
}

STATIC
VOID
EFIAPI
OnReadyToBoot (
  IN EFI_EVENT  Event,
  IN VOID       *Context
  )
{
  mPreBoot = FALSE;
  OpenKeyboard ();
}

STATIC
VOID
EFIAPI
OnExitBootServices (
  IN EFI_EVENT  Event,
  IN VOID       *Context
  )
{
  //
  // Only stop drawing: the timer does not fire after ExitBootServices, and
  // the flag also covers a notification that is already queued.
  //
  mActive = FALSE;
}

EFI_STATUS
EFIAPI
TouchKeyboardDxeInitialize (
  IN EFI_HANDLE        ImageHandle,
  IN EFI_SYSTEM_TABLE  *SystemTable
  )
{
  EFI_STATUS  Status;
  EFI_HANDLE  Handle = NULL;
  UINTN       Top    = 0;
  UINTN       Height = 0;

  Status = gBS->LocateProtocol (&gTouchStateProtocolGuid, NULL, (VOID **)&mTouch);
  if (EFI_ERROR (Status)) {
    DEBUG ((EFI_D_ERROR, "Keyboard: no touchscreen, on-screen keyboard off\n"));
    return Status;
  }

  if (!FbConGetLogArea (&Top, &Height) || (Height < KBD_ROWS * KBD_MIN_ROW_HEIGHT) ||
      (Top + Height > FB_HEIGHT)) {
    DEBUG ((EFI_D_ERROR, "Keyboard: no room below the console, keyboard off\n"));
    return EFI_UNSUPPORTED;
  }

  mWidth      = (UINT32)FB_WIDTH;
  mTop        = (UINT32)Top;
  mHeight     = (UINT32)Height;
  mBackBuffer = AllocatePool ((UINTN)mWidth * mHeight * sizeof (UINT32));
  if (mBackBuffer == NULL) {
    return EFI_OUT_OF_RESOURCES;
  }

  Status = gBS->CreateEvent (EVT_TIMER | EVT_NOTIFY_SIGNAL, TPL_CALLBACK, PollTouch,
                             NULL, &mPollEvent);
  if (EFI_ERROR (Status)) {
    FreePool (mBackBuffer);
    return Status;
  }

  mKeyboardProtocol.ReadKey = KbdReadKey;
  Status = gBS->InstallMultipleProtocolInterfaces (&Handle,
                                                   &gTouchKeyboardProtocolGuid, &mKeyboardProtocol,
                                                   NULL);
  if (EFI_ERROR (Status)) {
    gBS->CloseEvent (mPollEvent);
    FreePool (mBackBuffer);
    return Status;
  }

  gBS->CreateEventEx (EVT_NOTIFY_SIGNAL, TPL_CALLBACK, OnReadyToBoot, NULL,
                      &gEfiEventReadyToBootGuid, &mReadyToBootEvent);
  gBS->CreateEventEx (EVT_NOTIFY_SIGNAL, TPL_NOTIFY, OnExitBootServices, NULL,
                      &gEfiEventExitBootServicesGuid, &mExitBootServicesEvent);
  Status = gBS->CreateEvent (EVT_NOTIFY_SIGNAL, TPL_CALLBACK, OnImageLoad, NULL,
                             &mImageLoadEvent);
  if (!EFI_ERROR (Status)) {
    gBS->RegisterProtocolNotify (&gEfiLoadedImageProtocolGuid, mImageLoadEvent,
                                 &mImageLoadRegistration);
  }

  gBS->SetTimer (mPollEvent, TimerPeriodic, KBD_POLL_100NS);

  DEBUG ((EFI_D_ERROR, "Keyboard: ready (%ux%u at line %u); opens with the Shell or Setup\n",
          mWidth, mHeight, mTop));
  return EFI_SUCCESS;
}
