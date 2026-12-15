/*
 * SerialPortLib that draws the log into a window at the bottom of the panel.
 *
 * Every module (PrePi, DxeCore, each driver) links its own copy of this
 * library, so the cursor is kept in FBCON_SHARED_STATE (see
 * <Library/FrameBufferSerialPortLib.h>) where all copies see the same
 * position.  The window scrolls: the newest line is always at the bottom.
 * The GOP screen (SimpleFbDxe) ends above the window, so the console and
 * the log never overwrite each other.
 *
 * All frame buffer accesses are aligned 32-bit words: PrePi prints before
 * the MMU is on, when unaligned accesses to memory would fault.
 */

#include <PiDxe.h>

#include <Library/ArmLib.h>
#include <Library/CacheMaintenanceLib.h>
#include <Library/PcdLib.h>
#include <Library/SerialPortLib.h>

#include <Resources/font5x12.h>
#include <Resources/FbColor.h>

#include <Library/FrameBufferSerialPortLib.h>

#define LOG_SCALE         2
#define CELL_WIDTH        ((FONT_WIDTH + 1) * LOG_SCALE)   /* 12 pixels */
#define CELL_HEIGHT       (FONT_HEIGHT * LOG_SCALE)        /* 24 pixels */
#define SEPARATOR_HEIGHT  2
#define TEXT_GAP          2

#define COLOR_TEXT        FB_BGRA8888_WHITE
#define COLOR_CRITICAL    FB_BGRA8888_YELLOW
#define COLOR_BACKGROUND  FB_BGRA8888_BLACK
#define COLOR_SEPARATOR   0xFF606060

#define FB_BASE     ((UINTN)FixedPcdGet32 (PcdMipiFrameBufferAddress))
#define FB_WIDTH    ((UINTN)FixedPcdGet32 (PcdMipiFrameBufferWidth))
#define FB_HEIGHT   ((UINTN)FixedPcdGet32 (PcdMipiFrameBufferHeight))
#define FB_BPP      ((UINTN)FixedPcdGet32 (PcdMipiFrameBufferPixelBpp))
#define LOG_HEIGHT  ((UINTN)FixedPcdGet32 (PcdFrameBufferLogHeight))
#define LOG_TOP     (FB_HEIGHT - LOG_HEIGHT)
#define TEXT_TOP    (LOG_TOP + SEPARATOR_HEIGHT + TEXT_GAP)
#define LOG_COLUMNS (FB_WIDTH / CELL_WIDTH)
#define LOG_ROWS    ((LOG_HEIGHT - SEPARATOR_HEIGHT - TEXT_GAP) / CELL_HEIGHT)

#define mShared  ((volatile FBCON_SHARED_STATE *)(UINTN)FBCON_SHARED_STATE_ADDR)

STATIC UINT32  mColor = COLOR_TEXT;

/* The log needs a 32 bpp frame buffer and room for at least one text row. */
STATIC
BOOLEAN
LogUsable (
  VOID
  )
{
  return (BOOLEAN)((FB_BPP == 32) &&
                   (LOG_HEIGHT <= FB_HEIGHT) &&
                   (LOG_HEIGHT >= SEPARATOR_HEIGHT + TEXT_GAP + CELL_HEIGHT) &&
                   (LOG_COLUMNS > 0));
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
RowTop (
  IN UINTN  Row
  )
{
  return TEXT_TOP + Row * CELL_HEIGHT;
}

/* Empty window with a separator line on top; cursor to the first row. */
STATIC
VOID
LogReset (
  VOID
  )
{
  FillRows (LOG_TOP, LOG_TOP + SEPARATOR_HEIGHT, COLOR_SEPARATOR);
  FillRows (LOG_TOP + SEPARATOR_HEIGHT, FB_HEIGHT, COLOR_BACKGROUND);
  FlushRows (LOG_TOP, FB_HEIGHT);

  mShared->Column   = 0;
  mShared->Row      = 0;
  mShared->Reserved = 0;
  mShared->Magic    = FBCON_SHARED_MAGIC;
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

STATIC
VOID
DrawGlyph (
  IN UINTN   Column,
  IN UINTN   Row,
  IN CHAR8   Char,
  IN UINT32  Color
  )
{
  CONST unsigned   *Glyph = &font5x12[((UINTN)Char - 32) * 2];
  UINTN            Left   = Column * CELL_WIDTH;
  UINTN            Top    = RowTop (Row);
  UINTN            GlyphY;
  UINTN            GlyphX;
  UINTN            ScaleY;
  UINTN            ScaleX;
  UINT32           Bits;
  UINT32           Pixel;
  volatile UINT32  *Line;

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

/* Move every text row up by one and clear the last one. */
STATIC
VOID
ScrollUp (
  VOID
  )
{
  volatile UINT32  *Dst  = PixelAddress (0, RowTop (0));
  volatile UINT32  *Src  = PixelAddress (0, RowTop (1));
  UINTN            Count = (LOG_ROWS - 1) * CELL_HEIGHT * FB_WIDTH;

  /* Destination is below the source in memory: a forward copy is safe. */
  while (Count-- != 0) {
    *Dst++ = *Src++;
  }

  FillRows (RowTop (LOG_ROWS - 1), RowTop (LOG_ROWS), COLOR_BACKGROUND);
  FlushRows (RowTop (0), RowTop (LOG_ROWS));
}

STATIC
VOID
NewLine (
  VOID
  )
{
  UINT32  Row = mShared->Row;

  FlushRows (RowTop (Row), RowTop (Row + 1));
  mShared->Column = 0;

  if (Row + 1 < LOG_ROWS) {
    Row++;
    mShared->Row = Row;
    FillRows (RowTop (Row), RowTop (Row + 1), COLOR_BACKGROUND);
    FlushRows (RowTop (Row), RowTop (Row + 1));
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

  DrawGlyph (mShared->Column, mShared->Row, Char, Color);
  mShared->Column++;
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
  UINTN  InterruptState;

  if (Buffer == NULL) {
    return 0;
  }

  /* No timer callback may print in the middle of a line or a scroll. */
  InterruptState = ArmGetInterruptState ();
  ArmDisableInterrupts ();

  if (LogReady ()) {
    for (Index = 0; Index < NumberOfBytes; Index++) {
      PutChar ((CHAR8)Buffer[Index], Color);
    }
    FlushRows (RowTop (mShared->Row), RowTop (mShared->Row + 1));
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
