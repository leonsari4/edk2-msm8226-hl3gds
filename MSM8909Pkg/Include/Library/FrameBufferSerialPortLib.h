#ifndef _FRAMEBUFFER_SERIALPORT_LIB_H_
#define _FRAMEBUFFER_SERIALPORT_LIB_H_

/*
 * Screen log of the SM-N7502 build.
 *
 * The bottom PcdFrameBufferLogHeight pixels of the panel belong to the log
 * (SimpleFbDxe reports only the part above it as the GOP screen, so the
 * console never draws there):
 *
 *   separator line
 *   FBCON_STATUS_ROWS pinned status rows, one per subsystem; they never
 *   scroll, so the result of every driver stays visible
 *   separator line
 *   scrolling log: DEBUG output of every module, newest line at the bottom
 *
 * PrePi, DxeCore and every driver link their own copy of this library.  All
 * state therefore lives in memory shared by all of them: the last page of
 * the "Display Reserved" region (DeviceMemoryMap.h), after the frame buffer.
 * PrePi clears that region before the first log line, which also clears
 * the magic, so each boot starts with an empty log.
 *
 * The log text is kept there too, so the scrolling area can be lent to the
 * on-screen keyboard (FbConSetLogHidden) and drawn again afterwards.
 */
#define FBCON_SHARED_STATE_ADDR  0x00BFF000
#define FBCON_SHARED_MAGIC       0x324E4346 /* 'FCN2' */

#define FBCON_COLUMNS_MAX        64
#define FBCON_LOG_ROWS_MAX       32
#define FBCON_STATUS_ROWS        6

/* Pinned status rows, top to bottom */
#define FBCON_ROW_TOUCH          "0"
#define FBCON_ROW_TOUCHKEY       "1"
#define FBCON_ROW_CPU            "2"
#define FBCON_ROW_SD             "3"
#define FBCON_ROW_USB            "4"
#define FBCON_ROW_KEYS           "5"

/*
 * A DEBUG message that starts with one of these markers sets a pinned
 * status row to the rest of the message (up to the line end):
 *   FBCON_STATUS       result (green), also copied into the scrolling log
 *   FBCON_STATUS_WARN  problem (orange), also copied into the log
 *   FBCON_STATUS_ONLY  result (green), not copied into the log: frequent
 *                      updates (taps, keys), or a result the log already
 *                      has in more detail
 * Example:
 *   DEBUG ((EFI_D_ERROR, FBCON_STATUS (FBCON_ROW_TOUCH) "Touch: ready\n"));
 * (The marker is a separate string literal, so a following digit or letter
 * can never become part of the hex escape.)
 */
#define FBCON_STATUS_WARN_MARK   0x1D
#define FBCON_STATUS_MARK        0x1E
#define FBCON_STATUS_ONLY_MARK   0x1F
#define FBCON_STATUS_WARN(Row)   "\x1D" Row
#define FBCON_STATUS(Row)        "\x1E" Row
#define FBCON_STATUS_ONLY(Row)   "\x1F" Row

/* Flags */
#define FBCON_FLAG_LOG_HIDDEN    0x00000001  /* the keyboard owns the log area */

typedef struct _FBCON_SHARED_STATE {
  UINT32  Magic;
  UINT32  Column;    /* next character cell in the current log row */
  UINT32  Row;       /* current log row, 0 = top row of the scrolling area */
  UINT32  Flags;     /* FBCON_FLAG_* */
  UINT32  RowColor[FBCON_LOG_ROWS_MAX];
  UINT32  StatusColor[FBCON_STATUS_ROWS];
  /* characters of the log rows and status rows, 0 = empty cell */
  CHAR8   Text[FBCON_LOG_ROWS_MAX][FBCON_COLUMNS_MAX];
  CHAR8   Status[FBCON_STATUS_ROWS][FBCON_COLUMNS_MAX];
} FBCON_SHARED_STATE;

void ResetFb(void);

UINTN
EFIAPI
SerialPortWriteCritical
(
	IN UINT8     *Buffer,
	IN UINTN     NumberOfBytes
);

/*
 * Pixel rows [*Top, *Top + *Height) of the scrolling log area, the full
 * panel width.  FALSE if there is no log window.
 */
BOOLEAN
EFIAPI
FbConGetLogArea (
  OUT UINTN  *Top,
  OUT UINTN  *Height
  );

/*
 * TRUE: stop drawing the scrolling log; the caller (on-screen keyboard)
 * draws in that area now.  New lines are still kept.
 * FALSE: the area belongs to the log again; it is cleared and the kept
 * lines are drawn.
 */
VOID
EFIAPI
FbConSetLogHidden (
  IN BOOLEAN  Hidden
  );

#endif
