#ifndef __TOUCH_STATE_PROTOCOL_H__
#define __TOUCH_STATE_PROTOCOL_H__

//
// Current touch state, for the keypad's touch zones. Unlike
// EFI_ABSOLUTE_POINTER_PROTOCOL.GetState() this never "consumes" a change,
// so several users can read it without missing a release.
//
#define TOUCH_STATE_PROTOCOL_GUID \
  { 0x3f9c6d2e, 0x8b41, 0x4a57, { 0x9e, 0x0d, 0x6c, 0x21, 0xb5, 0x73, 0xa8, 0x14 } }

typedef struct _TOUCH_STATE_PROTOCOL TOUCH_STATE_PROTOCOL;

/* Returns TRUE while a finger is down; X/Y are panel pixels of that finger. */
typedef BOOLEAN (EFIAPI *TOUCH_STATE_GET_CURRENT)(
  IN  TOUCH_STATE_PROTOCOL  *This,
  OUT UINT32                *X,
  OUT UINT32                *Y
  );

struct _TOUCH_STATE_PROTOCOL {
  TOUCH_STATE_GET_CURRENT  GetCurrent;
};

extern EFI_GUID gTouchStateProtocolGuid;

#endif
