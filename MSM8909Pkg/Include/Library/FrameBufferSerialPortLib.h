#ifndef _FRAMEBUFFER_SERIALPORT_LIB_H_
#define _FRAMEBUFFER_SERIALPORT_LIB_H_

/*
 * Screen log of the SM-N7502 build.
 *
 * The log (DEBUG output of every module) is drawn in a window at the bottom
 * of the panel, PcdFrameBufferLogHeight pixels high.  SimpleFbDxe reports
 * only the part above it as the GOP screen, so the console (boot menu,
 * UEFI Shell) and the log never draw over each other.
 *
 * PrePi, DxeCore and every driver link their own copy of this library.
 * The cursor therefore lives in memory shared by all of them: the last page
 * of the "Display Reserved" region (DeviceMemoryMap.h), after the frame
 * buffer.  PrePi clears that region before the first log line, which also
 * clears the magic, so each boot starts with an empty log.
 */
#define FBCON_SHARED_STATE_ADDR  0x00BFF000
#define FBCON_SHARED_MAGIC       0x4E434246 /* 'FBCN' */

typedef struct _FBCON_SHARED_STATE {
  UINT32  Magic;
  UINT32  Column;    /* next character cell in the current log row */
  UINT32  Row;       /* current log row, 0 = top row of the window */
  UINT32  Reserved;
} FBCON_SHARED_STATE;

void ResetFb(void);

UINTN
EFIAPI
SerialPortWriteCritical
(
	IN UINT8     *Buffer,
	IN UINTN     NumberOfBytes
);

#endif
