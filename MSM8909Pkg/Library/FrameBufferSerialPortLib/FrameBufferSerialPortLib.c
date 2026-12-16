/*
 * SerialPortLib that draws the log into a window at the bottom of the panel.
 *
 * Layout of the window (see <Library/FrameBufferSerialPortLib.h>):
 *   separator, FBCON_STATUS_ROWS pinned status rows, separator,
 *   scrolling log rows (newest line at the bottom).
 *
 * Every module (PrePi, DxeCore, each driver) links its own copy of this
 * library, so the cursor, the log text and the status rows are kept in
 * FBCON_SHARED_STATE, where all copies see the same data.  The text is kept
 * so that the scrolling area can be lent to the on-screen keyboard and drawn
 * again when the keyboard is closed.
 *
 * All frame buffer and shared state accesses are aligned: PrePi prints
 * before the MMU is on, when unaligned accesses to memory would fault.
 */

#include <PiDxe.h>

#include <Library/ArmLib.h>
#include <Library/CacheMaintenanceLib.h>
#include <Library/PcdLib.h>
#include <Library/SerialPortLib.h>

#include <Resources/font5x12.h>
#include <Resources/FbColor.h>

#include <Library/FrameBufferSerialPortLib.h>

#define LOG_SCALE          2
#define CELL_WIDTH         ((FONT_WIDTH + 1) * LOG_SCALE)   /* 12 pixels */
#define CELL_HEIGHT        (FONT_HEIGHT * LOG_SCALE)        /* 24 pixels */
#define SEPARATOR_HEIGHT   2
#define TEXT_GAP           2

#define COLOR_TEXT         FB_BGRA8888_WHITE
#define COLOR_CRITICAL     FB_BGRA8888_YELLOW
#define COLOR_STATUS       0xff70ff90           /* light green */
#define COLOR_STATUS_WARN  FB_BGRA8888_ORANGE
#define COLOR_STATUS_NONE  0xff909090           /* grey: no result yet */
#define COLOR_BACKGROUND   FB_BGRA8888_BLACK
#define COLOR_SEPARATOR    0xff606060

#define FB_BASE        ((UINTN)FixedPcdGet32 (PcdMipiFrameBufferAddress))
#define FB_WIDTH       ((UINTN)FixedPcdGet32 (PcdMipiFrameBufferWidth))
#define FB_HEIGHT      ((UINTN)FixedPcdGet32 (PcdMipiFrameBufferHeight))
#define FB_BPP         ((UINTN)FixedPcdGet32 (PcdMipiFrameBufferPixelBpp))
#define LOG_HEIGHT     ((UINTN)FixedPcdGet32 (PcdFrameBufferLogHeight))
#define LOG_TOP        (FB_HEIGHT - LOG_HEIGHT)
#define STATUS_TOP     (LOG_TOP + SEPARATOR_HEIGHT + TEXT_GAP)
#define STATUS_BOTTOM  (STATUS_TOP + FBCON_STATUS_ROWS * CELL_HEIGHT)
#define TEXT_TOP       (STATUS_BOTTOM + SEPARATOR_HEIGHT + TEXT_GAP)
/* smallest window: header, the status rows, separator and one log row */
#define LOG_HEIGHT_MIN ((TEXT_TOP - LOG_TOP) + CELL_HEIGHT)
#define LOG_COLUMNS    MIN (FB_WIDTH / CELL_WIDTH, (UINTN)FBCON_COLUMNS_MAX)
#define LOG_ROWS       MIN ((FB_HEIGHT - TEXT_TOP) / CELL_HEIGHT, (UINTN)FBCON_LOG_ROWS_MAX)

#define mShared  ((volatile FBCON_SHARED_STATE *)(UINTN)FBCON_SHARED_STATE_ADDR)

STATIC UINT32  mColor = COLOR_TEXT;

/* Shown until the driver of the row reports (no pointers: PrePi uses it). */
STATIC CONST CHAR8  mStatusPlaceholder[FBCON_STATUS_ROWS][FBCON_COLUMNS_MAX] = {
  "Touch: no result yet",
  "Touch keys: no result yet",
  "CPU: no result yet",
  "SD card: no result yet",
  "USB OTG: no result yet",
  "Keys seen: none yet (press each button once)"
};

/* The log needs a 32 bpp frame buffer and room for at least one log row. */
STATIC
BOOLEAN
LogUsable (
  VOID
  )
{
  return (BOOLEAN)((FB_BPP == 32) &&
                   (LOG_HEIGHT <= FB_HEIGHT) &&
                   (LOG_HEIGHT >= LOG_HEIGHT_MIN) &&
                   (LOG_COLUMNS > 0));
}

STATIC
BOOLEAN
LogVisible (
  VOID
  )
{
  return (BOOLEAN)((mShared->Flags & FBCON_FLAG_LOG_HIDDEN) == 0);
}

STATIC
volatile UINT32 *
PixelAddress (
  IN UINTN  X,
  IN UINTN  Y
  )
{
  return (volatile UINT32 *)(FB_BASE + (Y * FB_WIDTH + X) * 4);
}

/* Pixel rows [Top, Bottom) in one color. */
STATIC
VOID
FillRows (
  IN UINTN   Top,
  IN UINTN   Bottom,
  IN UINT32  Color
  )
{
  volatile UINT32  *Pixel = PixelAddress (0, Top);
  UINTN            Count  = (Bottom - Top) * FB_WIDTH;

  while (Count-- != 0) {
    *Pixel++ = Color;
  }
}

/* Make pixel rows [Top, Bottom) visible to the display engine. */
STATIC
VOID
FlushRows (
  IN UINTN  Top,
  IN UINTN  Bottom
  )
{
  WriteBackInvalidateDataCacheRange ((VOID *)PixelAddress (0, Top),
                                     (Bottom - Top) * FB_WIDTH * 4);
}

STATIC
UINTN
LogRowTop (
  IN UINTN  Row
  )
{
  return TEXT_TOP + Row * CELL_HEIGHT;
}

STATIC
UINTN
StatusRowTop (
  IN UINTN  Row
  )
{
  return STATUS_TOP + Row * CELL_HEIGHT;
}

/* One character cell; anything not printable is drawn as a space. */
STATIC
VOID
DrawGlyph (
  IN UINTN   Left,
  IN UINTN   Top,
  IN CHAR8   Char,
  IN UINT32  Color
  )
{
  CONST unsigned   *Glyph;
  UINTN            GlyphY;
  UINTN            GlyphX;
  UINTN            ScaleY;
  UINTN            ScaleX;
  UINT32           Bits;
  UINT32           Pixel;
  volatile UINT32  *Line;

  if ((Char < 32) || (Char > 126)) {
    Char = ' ';
  }
  Glyph = &font5x12[((UINTN)Char - 32) * 2];

  for (GlyphY = 0; GlyphY < FONT_HEIGHT; GlyphY++) {
    /* 5 bits per glyph row, leftmost pixel in the lowest bit */
    if (GlyphY < FONT_HEIGHT / 2) {
      Bits = Glyph[0] >> (GlyphY * FONT_WIDTH);
    } else {
      Bits = Glyph[1] >> ((GlyphY - FONT_HEIGHT / 2) * FONT_WIDTH);
    }

    for (ScaleY = 0; ScaleY < LOG_SCALE; ScaleY++) {
      Line = PixelAddress (Left, Top + GlyphY * LOG_SCALE + ScaleY);
      for (GlyphX = 0; GlyphX < FONT_WIDTH + 1; GlyphX++) {
        Pixel = ((GlyphX < FONT_WIDTH) && (((Bits >> GlyphX) & 1) != 0)) ?
                Color : COLOR_BACKGROUND;
        for (ScaleX = 0; ScaleX < LOG_SCALE; ScaleX++) {
          *Line++ = Pixel;
        }
      }
    }
  }
}

/* A whole text row (log or status) from its kept characters. */
STATIC
VOID
DrawTextRow (
  IN UINTN                  Top,
  IN CONST volatile CHAR8   *Cells,
  IN UINT32                 Color
  )
{
  UINTN  Column;

  for (Column = 0; Column < LOG_COLUMNS; Column++) {
    DrawGlyph (Column * CELL_WIDTH, Top, Cells[Column], Color);
  }
  FlushRows (Top, Top + CELL_HEIGHT);
}

/* Kept text rows are FBCON_COLUMNS_MAX bytes at 4-byte aligned offsets. */
STATIC
VOID
CopyTextRow (
  OUT volatile CHAR8       *Dst,
  IN  CONST volatile CHAR8 *Src
  )
{
  volatile UINT32        *D = (volatile UINT32 *)Dst;
  CONST volatile UINT32  *S = (CONST volatile UINT32 *)Src;
  UINTN                  Index;

  for (Index = 0; Index < FBCON_COLUMNS_MAX / 4; Index++) {
    D[Index] = S[Index];
  }
}

STATIC
VOID
ClearTextRow (
  OUT volatile CHAR8  *Dst
  )
{
  volatile UINT32  *D = (volatile UINT32 *)Dst;
  UINTN            Index;

  for (Index = 0; Index < FBCON_COLUMNS_MAX / 4; Index++) {
    D[Index] = 0;
  }
}

STATIC
VOID
DrawStatusRow (
  IN UINTN  Row
  )
{
  DrawTextRow (StatusRowTop (Row), mShared->Status[Row], mShared->StatusColor[Row]);
}

/* Set a status row to Text (up to Length bytes or the line end). */
STATIC
VOID
SetStatus (
  IN UINTN        Row,
  IN CONST UINT8  *Text,
  IN UINTN        Length,
  IN UINT32       Color
  )
{
  volatile CHAR8  *Cells = mShared->Status[Row];
  UINTN           Column = 0;
  UINTN           Index;
  CHAR8           Char;

  for (Index = 0; (Index < Length) && (Column < LOG_COLUMNS); Index++) {
    Char = (CHAR8)Text[Index];
    if ((Char == '\n') || (Char == '\r') || (Char == '\0')) {
      break;
    }
    if (Char == '\t') {
      Char = ' ';
    }
    if ((Char < 32) || (Char > 126)) {
      continue;
    }
    Cells[Column++] = Char;
  }
  while (Column < FBCON_COLUMNS_MAX) {
    Cells[Column++] = 0;
  }

  mShared->StatusColor[Row] = Color;
  DrawStatusRow (Row);
}

STATIC
UINTN
AsciiLength (
  IN CONST CHAR8  *Text
  )
{
  UINTN  Length = 0;

  while (Text[Length] != '\0') {
    Length++;
  }
  return Length;
}

/* Draw all kept log rows (the area must belong to the log). */
STATIC
VOID
RedrawLog (
  VOID
  )
{
  UINTN  Row;

  FillRows (TEXT_TOP, FB_HEIGHT, COLOR_BACKGROUND);
  for (Row = 0; Row < LOG_ROWS; Row++) {
    DrawTextRow (LogRowTop (Row), mShared->Text[Row], mShared->RowColor[Row]);
  }
  FlushRows (TEXT_TOP, FB_HEIGHT);
}

/*
 * Empty window: separators, placeholder status rows, empty log; cursor to
 * the first log row.
 */
STATIC
VOID
LogReset (
  VOID
  )
{
  UINTN  Row;

  FillRows (LOG_TOP, LOG_TOP + SEPARATOR_HEIGHT, COLOR_SEPARATOR);
  FillRows (LOG_TOP + SEPARATOR_HEIGHT, STATUS_BOTTOM, COLOR_BACKGROUND);
  FillRows (STATUS_BOTTOM, STATUS_BOTTOM + SEPARATOR_HEIGHT, COLOR_SEPARATOR);
  FillRows (STATUS_BOTTOM + SEPARATOR_HEIGHT, FB_HEIGHT, COLOR_BACKGROUND);
  FlushRows (LOG_TOP, FB_HEIGHT);

  for (Row = 0; Row < FBCON_LOG_ROWS_MAX; Row++) {
    ClearTextRow (mShared->Text[Row]);
    mShared->RowColor[Row] = COLOR_TEXT;
  }

  mShared->Column = 0;
  mShared->Row    = 0;
  mShared->Flags  = 0;
  mShared->Magic  = FBCON_SHARED_MAGIC;

  for (Row = 0; Row < FBCON_STATUS_ROWS; Row++) {
    SetStatus (Row, (CONST UINT8 *)mStatusPlaceholder[Row],
               AsciiLength (mStatusPlaceholder[Row]), COLOR_STATUS_NONE);
  }
}

/*
 * TRUE if the log can be drawn.  (Re)initializes the shared state on the
 * first use in this boot, or if it does not look sane.
 */
STATIC
BOOLEAN
LogReady (
  VOID
  )
{
  if (!LogUsable ()) {
    return FALSE;
  }

  if ((mShared->Magic != FBCON_SHARED_MAGIC) ||
      (mShared->Row >= LOG_ROWS) ||
      (mShared->Column > LOG_COLUMNS)) {
    LogReset ();
  }

  return TRUE;
}

/* Move every log row up by one and clear the last one. */
STATIC
VOID
ScrollUp (
  VOID
  )
{
  volatile UINT32  *Dst;
  volatile UINT32  *Src;
  UINTN            Count;
  UINTN            Row;

  for (Row = 0; Row + 1 < LOG_ROWS; Row++) {
    CopyTextRow (mShared->Text[Row], mShared->Text[Row + 1]);
    mShared->RowColor[Row] = mShared->RowColor[Row + 1];
  }
  ClearTextRow (mShared->Text[LOG_ROWS - 1]);
  mShared->RowColor[LOG_ROWS - 1] = COLOR_TEXT;

  if (!LogVisible ()) {
    return;
  }

  Dst   = PixelAddress (0, LogRowTop (0));
  Src   = PixelAddress (0, LogRowTop (1));
  Count = (LOG_ROWS - 1) * CELL_HEIGHT * FB_WIDTH;

  /* Destination is below the source in memory: a forward copy is safe. */
  while (Count-- != 0) {
    *Dst++ = *Src++;
  }

  FillRows (LogRowTop (LOG_ROWS - 1), LogRowTop (LOG_ROWS), COLOR_BACKGROUND);
  FlushRows (LogRowTop (0), LogRowTop (LOG_ROWS));
}

STATIC
VOID
NewLine (
  VOID
  )
{
  UINT32  Row = mShared->Row;

  if (LogVisible ()) {
    FlushRows (LogRowTop (Row), LogRowTop (Row + 1));
  }
  mShared->Column = 0;

  if (Row + 1 < LOG_ROWS) {
    Row++;
    mShared->Row = Row;
    ClearTextRow (mShared->Text[Row]);
    mShared->RowColor[Row] = COLOR_TEXT;
    if (LogVisible ()) {
      FillRows (LogRowTop (Row), LogRowTop (Row + 1), COLOR_BACKGROUND);
      FlushRows (LogRowTop (Row), LogRowTop (Row + 1));
    }
  } else {
    ScrollUp ();
  }
}

STATIC
VOID
PutChar (
  IN CHAR8   Char,
  IN UINT32  Color
  )
{
  UINT32  Row;
  UINT32  Column;

  if (Char == '\n') {
    NewLine ();
    return;
  }

  if (Char == '\r') {
    mShared->Column = 0;
    return;
  }

  if (Char == '\t') {
    Char = ' ';
  }

  if ((Char < 32) || (Char > 126)) {
    return;
  }

  /* Wrap only when there is more text, so a full line ending in '\n'
     does not leave an empty row behind. */
  if (mShared->Column >= LOG_COLUMNS) {
    NewLine ();
  }

  Row    = mShared->Row;
  Column = mShared->Column;
  mShared->Text[Row][Column] = Char;
  mShared->RowColor[Row]     = Color;
  if (LogVisible ()) {
    DrawGlyph (Column * CELL_WIDTH, LogRowTop (Row), Char, Color);
  }
  mShared->Column = Column + 1;
}

STATIC
UINTN
WriteColored (
  IN UINT8   *Buffer,
  IN UINTN   NumberOfBytes,
  IN UINT32  Color
  )
{
  UINTN  Index;
  UINTN  Start = 0;
  UINTN  InterruptState;
  UINT8  Mark;

  if (Buffer == NULL) {
    return 0;
  }

  /* No timer callback may print in the middle of a line or a scroll. */
  InterruptState = ArmGetInterruptState ();
  ArmDisableInterrupts ();

  if (LogReady ()) {
    /* Status row marker (FBCON_STATUS*) at the start of the message */
    Mark = (NumberOfBytes >= 2) ? Buffer[0] : 0;
    if (((Mark == FBCON_STATUS_MARK) || (Mark == FBCON_STATUS_WARN_MARK) ||
         (Mark == FBCON_STATUS_ONLY_MARK)) &&
        (Buffer[1] >= '0') && (Buffer[1] < '0' + FBCON_STATUS_ROWS)) {
      SetStatus ((UINTN)(Buffer[1] - '0'), &Buffer[2], NumberOfBytes - 2,
                 (Mark == FBCON_STATUS_WARN_MARK) ? COLOR_STATUS_WARN : COLOR_STATUS);
      Start = (Mark == FBCON_STATUS_ONLY_MARK) ? NumberOfBytes : 2;
    }

    for (Index = Start; Index < NumberOfBytes; Index++) {
      PutChar ((CHAR8)Buffer[Index], Color);
    }
    if (LogVisible ()) {
      FlushRows (LogRowTop (mShared->Row), LogRowTop (mShared->Row + 1));
    }
  }

  if (InterruptState) {
    ArmEnableInterrupts ();
  }

  return NumberOfBytes;
}

RETURN_STATUS
EFIAPI
SerialPortInitialize (
  VOID
  )
{
  UINTN  InterruptState = ArmGetInterruptState ();

  ArmDisableInterrupts ();
  (VOID)LogReady ();
  if (InterruptState) {
    ArmEnableInterrupts ();
  }

  return RETURN_SUCCESS;
}

/* Clear the log window. */
void
ResetFb (
  void
  )
{
  UINTN  InterruptState = ArmGetInterruptState ();

  ArmDisableInterrupts ();
  if (LogUsable ()) {
    LogReset ();
  }
  if (InterruptState) {
    ArmEnableInterrupts ();
  }
}

BOOLEAN
EFIAPI
FbConGetLogArea (
  OUT UINTN  *Top,
  OUT UINTN  *Height
  )
{
  if (!LogUsable () || (Top == NULL) || (Height == NULL)) {
    return FALSE;
  }

  *Top    = TEXT_TOP;
  *Height = FB_HEIGHT - TEXT_TOP;
  return TRUE;
}

VOID
EFIAPI
FbConSetLogHidden (
  IN BOOLEAN  Hidden
  )
{
  UINTN  InterruptState = ArmGetInterruptState ();

  ArmDisableInterrupts ();
  if (LogReady ()) {
    if (Hidden) {
      mShared->Flags |= FBCON_FLAG_LOG_HIDDEN;
    } else {
      mShared->Flags &= ~(UINT32)FBCON_FLAG_LOG_HIDDEN;
      RedrawLog ();
    }
  }
  if (InterruptState) {
    ArmEnableInterrupts ();
  }
}

UINTN
EFIAPI
SerialPortWrite (
  IN UINT8  *Buffer,
  IN UINTN  NumberOfBytes
  )
{
  return WriteColored (Buffer, NumberOfBytes, mColor);
}

UINTN
EFIAPI
SerialPortWriteCritical (
  IN UINT8  *Buffer,
  IN UINTN  NumberOfBytes
  )
{
  return WriteColored (Buffer, NumberOfBytes, COLOR_CRITICAL);
}

UINTN
EFIAPI
SerialPortRead (
  OUT UINT8  *Buffer,
  IN  UINTN  NumberOfBytes
  )
{
  return 0;
}

BOOLEAN
EFIAPI
SerialPortPoll (
  VOID
  )
{
  return FALSE;
}

RETURN_STATUS
EFIAPI
SerialPortSetControl (
  IN UINT32  Control
  )
{
  return RETURN_UNSUPPORTED;
}

RETURN_STATUS
EFIAPI
SerialPortGetControl (
  OUT UINT32  *Control
  )
{
  return RETURN_UNSUPPORTED;
}

RETURN_STATUS
EFIAPI
SerialPortSetAttributes (
  IN OUT UINT64              *BaudRate,
  IN OUT UINT32              *ReceiveFifoDepth,
  IN OUT UINT32              *Timeout,
  IN OUT EFI_PARITY_TYPE     *Parity,
  IN OUT UINT8               *DataBits,
  IN OUT EFI_STOP_BITS_TYPE  *StopBits
  )
{
  return RETURN_UNSUPPORTED;
}

UINTN
SerialPortFlush (
  VOID
  )
{
  return 0;
}

VOID
EnableSynchronousSerialPortIO (
  VOID
  )
{
  // Already synchronous
}
