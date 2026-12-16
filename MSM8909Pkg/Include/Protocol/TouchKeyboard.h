#ifndef __TOUCH_KEYBOARD_PROTOCOL_H__
#define __TOUCH_KEYBOARD_PROTOCOL_H__

#include <Protocol/SimpleTextInEx.h>

//
// Keys typed on the on-screen keyboard (TouchKeyboardDxe), and the keys a
// tap on the screen sends while the keyboard is closed.  The keypad library
// drains them, so they reach the console and the boot manager's hot keys
// like the side buttons.  While this protocol exists, the keypad's own touch
// zones are off: the keyboard driver is the only reader of the touch state.
//
#define TOUCH_KEYBOARD_PROTOCOL_GUID \
  { 0xca2a9604, 0x02f7, 0x4bb6, { 0x83, 0x08, 0x4e, 0x22, 0x4f, 0x67, 0x67, 0xcf } }

typedef struct _TOUCH_KEYBOARD_PROTOCOL TOUCH_KEYBOARD_PROTOCOL;

/*
 * Next queued key.  EFI_NOT_READY when the queue is empty.  Called by the
 * keypad at TPL_NOTIFY; one producer (the keyboard's timer) and one consumer.
 */
typedef EFI_STATUS (EFIAPI *TOUCH_KEYBOARD_READ_KEY)(
  IN  TOUCH_KEYBOARD_PROTOCOL  *This,
  OUT EFI_KEY_DATA             *KeyData
  );

struct _TOUCH_KEYBOARD_PROTOCOL {
  TOUCH_KEYBOARD_READ_KEY  ReadKey;
};

extern EFI_GUID gTouchKeyboardProtocolGuid;

#endif
