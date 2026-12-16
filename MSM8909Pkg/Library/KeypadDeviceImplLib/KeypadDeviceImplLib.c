#include <PiDxe.h>

#include <Library/LKEnvLib.h>
#include <Library/QcomPm8x41Lib.h>
#include <Library/QcomGpioTlmmLib.h>
#include <Library/KeypadDeviceImplLib.h>
#include <Library/KeypadDeviceHelperLib.h>
#include <Library/UefiBootServicesTableLib.h>
#include <Library/DebugLib.h>
#include <Library/FrameBufferSerialPortLib.h>
#include <Protocol/KeypadDevice.h>
#include <Protocol/TouchKeyboard.h>
#include <Protocol/TouchState.h>
#include <Protocol/TouchKeyState.h>

//
// SM-N7502 (hl3gds) keys, from the stock device tree:
//   Power        PM8226 PON KPDPWR (qcom,pon_1, linux,code 116)   -> Enter
//   Home         TLMM GPIO 108, active low (gpio_keys/home_key)   -> Escape
//   Volume up    TLMM GPIO 106, active low (gpio_keys/vol_up)     -> Up
//   Volume down  TLMM GPIO 107, active low (gpio_keys/vol_down)   -> Down
//   Menu, Back   capacitive keys (CypressTouchkeyDxe)            -> Tab, Escape
// Every press of these keys is printed in the log window ("Key: ..."), and
// the pinned "Keys seen" status row lists the buttons seen so far.
//
// Touchscreen: TouchKeyboardDxe owns it and queues keys (on-screen keyboard;
// a tap sends Enter while the keyboard is closed during boot).  Only if that
// driver is not there, taps are read here as zones (720 x 1280 panel pixels):
//   top 40 %  -> Up,  middle 20 % -> Enter,  bottom 40 % -> Down
//
// All keys carry EFI_SHIFT_STATE_VALID: the boot manager registers its hot
// keys (Setup) with that shift state, and KeypadDxe only calls a key notify
// if the shift state of the key is the registered one.
//

#define PANEL_HEIGHT  1280
#define ZONE_UP_END   (PANEL_HEIGHT * 40 / 100)
#define ZONE_DOWN_TOP (PANEL_HEIGHT * 60 / 100)

typedef enum {
  KEY_DEVICE_TYPE_UNKNOWN,

  KEY_DEVICE_TYPE_TLMM,
  KEY_DEVICE_TYPE_PM8X41,
  KEY_DEVICE_TYPE_PM8X41_PON,
  KEY_DEVICE_TYPE_TOUCH_ZONE,
  KEY_DEVICE_TYPE_TOUCHKEY,
} KEY_DEVICE_TYPE;

typedef struct {
  KEY_CONTEXT      EfiKeyContext;
  BOOLEAN          IsValid;
  KEY_DEVICE_TYPE  DeviceType;

  // gpio
  UINT8            Gpio;
  BOOLEAN          ActiveLow;

  // pon
  UINT32           PonType;

  // touch zone: rows [ZoneTop, ZoneBottom) of the panel
  UINT32           ZoneTop;
  UINT32           ZoneBottom;

  // capacitive key: TOUCHKEY_MENU or TOUCHKEY_BACK
  UINT32           TouchKeyMask;

  // shown in the log window on every press (NULL: not logged)
  CONST CHAR8      *Name;
  BOOLEAN          WasPressed;

  // name in the "Keys seen" status row (NULL: not listed)
  CONST CHAR8      *ShortName;
  BOOLEAN          Seen;
} KEY_CONTEXT_PRIVATE;

STATIC KEY_CONTEXT_PRIVATE KeyContextPower;
STATIC KEY_CONTEXT_PRIVATE KeyContextHome;
STATIC KEY_CONTEXT_PRIVATE KeyContextVolumeUp;
STATIC KEY_CONTEXT_PRIVATE KeyContextVolumeDown;
STATIC KEY_CONTEXT_PRIVATE KeyContextTouchUp;
STATIC KEY_CONTEXT_PRIVATE KeyContextTouchEnter;
STATIC KEY_CONTEXT_PRIVATE KeyContextTouchDown;
STATIC KEY_CONTEXT_PRIVATE KeyContextMenu;
STATIC KEY_CONTEXT_PRIVATE KeyContextBack;

//
// Capacitive keys and touch zones first: the helper keeps one pressed-bit
// per key code (all characters share one), and the physical keys (processed
// last) must win, so that the Power+Volume combos still work.
//
STATIC KEY_CONTEXT_PRIVATE* KeyList[] = {
  &KeyContextMenu,
  &KeyContextBack,
  &KeyContextTouchUp,
  &KeyContextTouchEnter,
  &KeyContextTouchDown,
  &KeyContextPower,
  &KeyContextHome,
  &KeyContextVolumeUp,
  &KeyContextVolumeDown
};

//
// Order of the buttons in the "Keys seen" status row.
//
STATIC KEY_CONTEXT_PRIVATE* SeenList[] = {
  &KeyContextPower,
  &KeyContextVolumeUp,
  &KeyContextVolumeDown,
  &KeyContextHome,
  &KeyContextMenu,
  &KeyContextBack
};

#define KEYBOARD_KEYS_PER_POLL  16

STATIC TOUCH_KEYBOARD_PROTOCOL  *mTouchKeyboard = NULL;
STATIC UINTN                    mTouchKeyboardLookups = 0;
STATIC TOUCH_STATE_PROTOCOL     *mTouchState = NULL;
STATIC UINTN                    mTouchLookups = 0;
STATIC TOUCHKEY_STATE_PROTOCOL  *mTouchKeyState = NULL;
STATIC UINTN                    mTouchKeyLookups = 0;

STATIC
VOID
KeypadInitializeKeyContextPrivate (
  KEY_CONTEXT_PRIVATE  *Context
  )
{
  Context->IsValid = FALSE;
  Context->Gpio = 0;
  Context->DeviceType = KEY_DEVICE_TYPE_UNKNOWN;
  Context->ActiveLow = FALSE;
  Context->PonType = 0;
  Context->ZoneTop = 0;
  Context->ZoneBottom = 0;
  Context->TouchKeyMask = 0;
  Context->Name = NULL;
  Context->WasPressed = FALSE;
  Context->ShortName = NULL;
  Context->Seen = FALSE;
}

STATIC
KEY_CONTEXT_PRIVATE*
KeypadKeyCodeToKeyContext (
  UINT32 KeyCode
  )
{
  if (KeyCode == 114) {
    return &KeyContextVolumeDown;
  } else if (KeyCode == 115) {
    return &KeyContextVolumeUp;
  } else if (KeyCode == 116) {
    return &KeyContextPower;
  } else if (KeyCode == 102) {
    return &KeyContextHome;
  } else {
    return NULL;
  }
}

STATIC
VOID
KeypadSetupGpioKey (
  UINT32       KeyCode,
  UINT8        Gpio,
  CONST CHAR8  *Name,
  CONST CHAR8  *ShortName
  )
{
  KEY_CONTEXT_PRIVATE  *Context = KeypadKeyCodeToKeyContext (KeyCode);

  Context->DeviceType = KEY_DEVICE_TYPE_TLMM;
  Context->Gpio = Gpio;
  Context->ActiveLow = TRUE;
  Context->Name = Name;
  Context->ShortName = ShortName;
  Context->IsValid = TRUE;
}

STATIC
VOID
KeypadSetupTouchKey (
  KEY_CONTEXT_PRIVATE  *Context,
  UINT32               Mask,
  CONST CHAR8          *Name,
  CONST CHAR8          *ShortName
  )
{
  Context->DeviceType = KEY_DEVICE_TYPE_TOUCHKEY;
  Context->TouchKeyMask = Mask;
  Context->Name = Name;
  Context->ShortName = ShortName;
  Context->IsValid = TRUE;
}

STATIC
VOID
KeypadSetupTouchZone (
  KEY_CONTEXT_PRIVATE  *Context,
  UINT32               Top,
  UINT32               Bottom
  )
{
  Context->DeviceType = KEY_DEVICE_TYPE_TOUCH_ZONE;
  Context->ZoneTop = Top;
  Context->ZoneBottom = Bottom;
  Context->IsValid = TRUE;
}

RETURN_STATUS
EFIAPI
KeypadDeviceImplConstructor (
  VOID
  )
{
  UINTN                Index;
  KEY_CONTEXT_PRIVATE  *Context;

  // Reset all keys
  for (Index = 0; Index < ARRAY_SIZE (KeyList); Index++) {
    KeypadInitializeKeyContextPrivate (KeyList[Index]);
  }

  KeypadSetupGpioKey (115, 106, "Volume Up", "Vol+");
  KeypadSetupGpioKey (114, 107, "Volume Down", "Vol-");
  KeypadSetupGpioKey (102, 108, "Home", "Home");

  // Power: PM8226 PON, KPDPWR_N real-time status (PonType 0)
  Context = KeypadKeyCodeToKeyContext (116);
  Context->DeviceType = KEY_DEVICE_TYPE_PM8X41_PON;
  Context->PonType = 0x0;
  Context->Name = "Power";
  Context->ShortName = "Power";
  Context->IsValid = TRUE;

  KeypadSetupTouchKey (&KeyContextMenu, TOUCHKEY_MENU, "Menu (touch key)", "Menu");
  KeypadSetupTouchKey (&KeyContextBack, TOUCHKEY_BACK, "Back (touch key)", "Back");

  KeypadSetupTouchZone (&KeyContextTouchUp,    0,             ZONE_UP_END);
  KeypadSetupTouchZone (&KeyContextTouchEnter, ZONE_UP_END,   ZONE_DOWN_TOP);
  KeypadSetupTouchZone (&KeyContextTouchDown,  ZONE_DOWN_TOP, PANEL_HEIGHT);

  return RETURN_SUCCESS;
}

//
// Key data of a key: no key pressed yet; the shift state is valid (and
// empty), as the boot manager's hot key registrations expect.
//
STATIC
VOID
KeypadResetKey (
  KEY_CONTEXT_PRIVATE  *Context,
  UINT16               ScanCode,
  CHAR16               UnicodeChar
  )
{
  LibKeyInitializeKeyContext (&Context->EfiKeyContext);
  Context->EfiKeyContext.KeyData.Key.ScanCode = ScanCode;
  Context->EfiKeyContext.KeyData.Key.UnicodeChar = UnicodeChar;
  Context->EfiKeyContext.KeyData.KeyState.KeyShiftState = EFI_SHIFT_STATE_VALID;
}

//
// Pinned status row: the buttons seen so far, and the ones not seen yet.
//
STATIC
VOID
KeypadShowSeenKeys (
  VOID
  )
{
  CHAR8    Seen[64];
  CHAR8    Missing[64];
  UINTN    Index;
  UINTN    SeenCount = 0;

  Seen[0] = '\0';
  Missing[0] = '\0';
  for (Index = 0; Index < ARRAY_SIZE (SeenList); Index++) {
    if (SeenList[Index]->ShortName == NULL) {
      continue;
    }
    if (SeenList[Index]->Seen) {
      SeenCount++;
      AsciiStrCatS (Seen, sizeof (Seen), " ");
      AsciiStrCatS (Seen, sizeof (Seen), SeenList[Index]->ShortName);
    } else {
      AsciiStrCatS (Missing, sizeof (Missing), " ");
      AsciiStrCatS (Missing, sizeof (Missing), SeenList[Index]->ShortName);
    }
  }

  if (Missing[0] == '\0') {
    DEBUG ((EFI_D_ERROR, FBCON_STATUS (FBCON_ROW_KEYS) "Keys seen: all %u (%a)\n",
            (UINT32)SeenCount, &Seen[1]));
  } else {
    DEBUG ((EFI_D_ERROR, FBCON_STATUS_ONLY (FBCON_ROW_KEYS) "Keys seen:%a (not yet:%a)\n",
            Seen, Missing));
  }
}

EFI_STATUS EFIAPI KeypadDeviceImplReset (KEYPAD_DEVICE_PROTOCOL *This)
{
  UINTN  PinIndex;

  // Make sure the key pins are plain GPIO inputs with a pull-up
  if (gGpioTlmm != NULL) {
    for (PinIndex = 0; PinIndex < ARRAY_SIZE (KeyList); PinIndex++) {
      if (KeyList[PinIndex]->IsValid && KeyList[PinIndex]->DeviceType == KEY_DEVICE_TYPE_TLMM) {
        gGpioTlmm->SetFunction (KeyList[PinIndex]->Gpio, 0);
        gGpioTlmm->SetPull (KeyList[PinIndex]->Gpio, GPIO_PULL_UP);
        gGpioTlmm->DirectionInput (KeyList[PinIndex]->Gpio);
      }
    }
  }

  KeypadResetKey (&KeyContextPower,      SCAN_NULL, CHAR_CARRIAGE_RETURN);
  KeypadResetKey (&KeyContextHome,       SCAN_ESC,  CHAR_NULL);
  KeypadResetKey (&KeyContextVolumeUp,   SCAN_UP,   CHAR_NULL);
  KeypadResetKey (&KeyContextVolumeDown, SCAN_DOWN, CHAR_NULL);
  KeypadResetKey (&KeyContextTouchUp,    SCAN_UP,   CHAR_NULL);
  KeypadResetKey (&KeyContextTouchEnter, SCAN_NULL, CHAR_CARRIAGE_RETURN);
  KeypadResetKey (&KeyContextTouchDown,  SCAN_DOWN, CHAR_NULL);
  KeypadResetKey (&KeyContextMenu,       SCAN_NULL, CHAR_TAB);
  KeypadResetKey (&KeyContextBack,       SCAN_ESC,  CHAR_NULL);

  return EFI_SUCCESS;
}

EFI_STATUS KeypadDeviceImplGetKeys (KEYPAD_DEVICE_PROTOCOL *This, KEYPAD_RETURN_API *KeypadReturnApi, UINT64 Delta)
{
  UINT8    GpioStatus;
  BOOLEAN  IsPressed;
  INTN     RC;
  UINTN    Index;
  BOOLEAN  Touched = FALSE;
  UINT32   TouchX = 0;
  UINT32   TouchY = 0;
  UINT32   TouchKeys = 0;
  EFI_KEY_DATA  KeyboardKey;

  //
  // The on-screen keyboard driver may load after the keypad; look for it a
  // while.  When it is there it is the only reader of the touchscreen, and
  // its keys go into the key buffer like the buttons.
  //
  if (mTouchKeyboard == NULL && mTouchKeyboardLookups < 2000) {
    mTouchKeyboardLookups++;
    if (EFI_ERROR (gBS->LocateProtocol (&gTouchKeyboardProtocolGuid, NULL, (VOID **)&mTouchKeyboard))) {
      mTouchKeyboard = NULL;
    } else {
      mTouchState = NULL;     // no more touch zones
    }
  }
  if (mTouchKeyboard != NULL) {
    for (Index = 0; Index < KEYBOARD_KEYS_PER_POLL; Index++) {
      if (EFI_ERROR (mTouchKeyboard->ReadKey (mTouchKeyboard, &KeyboardKey))) {
        break;
      }
      KeypadReturnApi->PushEfikeyBufTail (KeypadReturnApi, &KeyboardKey);
    }
  } else {
    // No keyboard (yet): touch zones, from the touch driver directly.
    if (mTouchState == NULL && mTouchLookups < 2000) {
      mTouchLookups++;
      if (EFI_ERROR (gBS->LocateProtocol (&gTouchStateProtocolGuid, NULL, (VOID **)&mTouchState))) {
        mTouchState = NULL;
      }
    }
    if (mTouchState != NULL) {
      Touched = mTouchState->GetCurrent (mTouchState, &TouchX, &TouchY);
    }
  }

  // Same for the capacitive keys.
  if (mTouchKeyState == NULL && mTouchKeyLookups < 2000) {
    mTouchKeyLookups++;
    if (EFI_ERROR (gBS->LocateProtocol (&gTouchKeyStateProtocolGuid, NULL, (VOID **)&mTouchKeyState))) {
      mTouchKeyState = NULL;
    }
  }
  if (mTouchKeyState != NULL) {
    TouchKeys = mTouchKeyState->GetKeys (mTouchKeyState);
  }

  for (Index = 0; Index < ARRAY_SIZE (KeyList); Index++) {
    KEY_CONTEXT_PRIVATE *Context = KeyList[Index];

    // check if this is a valid key
    if (Context->IsValid == FALSE)
      continue;

    // get status
    if (Context->DeviceType == KEY_DEVICE_TYPE_TLMM) {
      GpioStatus = gGpioTlmm->Get (Context->Gpio);
      RC = 0;
    }
    else if (Context->DeviceType == KEY_DEVICE_TYPE_PM8X41) {
      RC = gPm8x41->pm8x41_gpio_get (Context->Gpio, &GpioStatus);
    }
    else if (Context->DeviceType == KEY_DEVICE_TYPE_PM8X41_PON) {
      if (Context->PonType == 0x1)
        GpioStatus = gPm8x41->pm8x41_resin_status ();
      else if (Context->PonType == 0x0)
        GpioStatus = gPm8x41->pm8x41_get_pwrkey_is_pressed ();
      else
        continue;

      RC = 0;
    }
    else if (Context->DeviceType == KEY_DEVICE_TYPE_TOUCH_ZONE) {
      // released (and so idle) while there is no touch to read
      GpioStatus = (Touched && TouchY >= Context->ZoneTop && TouchY < Context->ZoneBottom) ? 1 : 0;
      RC = 0;
    }
    else if (Context->DeviceType == KEY_DEVICE_TYPE_TOUCHKEY) {
      if (mTouchKeyState == NULL)
        continue;
      GpioStatus = ((TouchKeys & Context->TouchKeyMask) != 0) ? 1 : 0;
      RC = 0;
    }
    else {
      continue;
    }
    if (RC != 0)
      continue;
    // update key status
    IsPressed = (GpioStatus ? 1 : 0) ^ Context->ActiveLow;
    if (IsPressed && !Context->WasPressed && Context->Name != NULL) {
      DEBUG ((EFI_D_ERROR, "Key: %a\n", Context->Name));
      if (Context->ShortName != NULL && !Context->Seen) {
        Context->Seen = TRUE;
        KeypadShowSeenKeys ();
      }
    }
    Context->WasPressed = IsPressed;
    LibKeyUpdateKeyStatus (&Context->EfiKeyContext, KeypadReturnApi, IsPressed, Delta);
  }

  return EFI_SUCCESS;
}
