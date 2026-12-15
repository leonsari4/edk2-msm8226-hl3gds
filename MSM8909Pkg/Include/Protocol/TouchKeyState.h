#ifndef __TOUCHKEY_STATE_PROTOCOL_H__
#define __TOUCHKEY_STATE_PROTOCOL_H__

//
// Capacitive Menu / Back keys below the panel (CypressTouchkeyDxe), read by
// the keypad library like the side buttons.
//
#define TOUCHKEY_STATE_PROTOCOL_GUID \
  { 0x508f08af, 0x0a79, 0x4652, { 0xa6, 0xc8, 0x57, 0xcd, 0xf9, 0xb6, 0xdc, 0xff } }

#define TOUCHKEY_MENU  BIT0
#define TOUCHKEY_BACK  BIT1

typedef struct _TOUCHKEY_STATE_PROTOCOL TOUCHKEY_STATE_PROTOCOL;

/*
 * Returns the keys that are down now, plus every key that went down since
 * the previous call, so a tap shorter than one keypad poll is not lost.
 */
typedef UINT32 (EFIAPI *TOUCHKEY_STATE_GET_KEYS)(
  IN TOUCHKEY_STATE_PROTOCOL  *This
  );

struct _TOUCHKEY_STATE_PROTOCOL {
  TOUCHKEY_STATE_GET_KEYS  GetKeys;
};

extern EFI_GUID gTouchKeyStateProtocolGuid;

#endif
