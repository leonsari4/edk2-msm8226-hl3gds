#include <PiDxe.h>

#include <Library/LKEnvLib.h>
#include <Library/QcomPm8x41Lib.h>
#include <Library/QcomGpioTlmmLib.h>
#include <Library/KeypadDeviceImplLib.h>
#include <Library/KeypadDeviceHelperLib.h>
#include <Library/UefiBootServicesTableLib.h>
#include <Library/DebugLib.h>
#include <Protocol/KeypadDevice.h>
#include <Protocol/TouchState.h>
#include <Protocol/TouchKeyState.h>

//
// SM-N7502 (hl3gds) keys, from the stock device tree:
//   Power        PM8226 PON KPDPWR (qcom,pon_1, linux,code 116)   -> Enter
//   Home         TLMM GPIO 108, active low (gpio_keys/home_key)   -> Escape
//   Volume up    TLMM GPIO 106, active low (gpio_keys/vol_up)     -> Up
//   Volume down  TLMM GPIO 107, active low (gpio_keys/vol_down)   -> Down
//   Menu, Back   capacitive keys (CypressTouchkeyDxe)            -> Tab, Escape
// Every press of these keys is printed in the log window ("Key: ...").
// Touchscreen zones (FtsTouchDxe, 720 x 1280 panel pixels):
//   top 40 %  -> Up,  middle 20 % -> Enter,  bottom 40 % -> Down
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
  CONST CHAR8  *Name
  )
{
  KEY_CONTEXT_PRIVATE  *Context = KeypadKeyCodeToKeyContext (KeyCode);

  Context->DeviceType = KEY_DEVICE_TYPE_TLMM;
  Context->Gpio = Gpio;
  Context->ActiveLow = TRUE;
  Context->Name = Name;
  Context->IsValid = TRUE;
}

STATIC
VOID
KeypadSetupTouchKey (
  KEY_CONTEXT_PRIVATE  *Context,
  UINT32               Mask,
  CONST CHAR8          *Name
  )
{
  Context->DeviceType = KEY_DEVICE_TYPE_TOUCHKEY;
  Context->TouchKeyMask = Mask;
  Context->Name = Name;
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

  KeypadSetupGpioKey (115, 106, "Volume Up");
  KeypadSetupGpioKey (114, 107, "Volume Down");
  KeypadSetupGpioKey (102, 108, "Home");

  // Power: PM8226 PON, KPDPWR_N real-time status (PonType 0)
  Context = KeypadKeyCodeToKeyContext (116);
  Context->DeviceType = KEY_DEVICE_TYPE_PM8X41_PON;
  Context->PonType = 0x0;
  Context->Name = "Power";
  Context->IsValid = TRUE;

  KeypadSetupTouchKey (&KeyContextMenu, TOUCHKEY_MENU, "Menu (touch key)");
  KeypadSetupTouchKey (&KeyContextBack, TOUCHKEY_BACK, "Back (touch key)");

  KeypadSetupTouchZone (&KeyContextTouchUp,    0,             ZONE_UP_END);
  KeypadSetupTouchZone (&KeyContextTouchEnter, ZONE_UP_END,   ZONE_DOWN_TOP);
  KeypadSetupTouchZone (&KeyContextTouchDown,  ZONE_DOWN_TOP, PANEL_HEIGHT);

  return RETURN_SUCCESS;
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

  LibKeyInitializeKeyContext (&KeyContextPower.EfiKeyContext);
  KeyContextPower.EfiKeyContext.KeyData.Key.UnicodeChar = CHAR_CARRIAGE_RETURN;

  LibKeyInitializeKeyContext (&KeyContextHome.EfiKeyContext);
  KeyContextHome.EfiKeyContext.KeyData.Key.ScanCode = SCAN_ESC;

  LibKeyInitializeKeyContext (&KeyContextVolumeUp.EfiKeyContext);
  KeyContextVolumeUp.EfiKeyContext.KeyData.Key.ScanCode = SCAN_UP;

  LibKeyInitializeKeyContext (&KeyContextVolumeDown.EfiKeyContext);
  KeyContextVolumeDown.EfiKeyContext.KeyData.Key.ScanCode = SCAN_DOWN;

  LibKeyInitializeKeyContext (&KeyContextTouchUp.EfiKeyContext);
  KeyContextTouchUp.EfiKeyContext.KeyData.Key.ScanCode = SCAN_UP;

  LibKeyInitializeKeyContext (&KeyContextTouchEnter.EfiKeyContext);
  KeyContextTouchEnter.EfiKeyContext.KeyData.Key.UnicodeChar = CHAR_CARRIAGE_RETURN;

  LibKeyInitializeKeyContext (&KeyContextTouchDown.EfiKeyContext);
  KeyContextTouchDown.EfiKeyContext.KeyData.Key.ScanCode = SCAN_DOWN;

  LibKeyInitializeKeyContext (&KeyContextMenu.EfiKeyContext);
  KeyContextMenu.EfiKeyContext.KeyData.Key.UnicodeChar = CHAR_TAB;

  LibKeyInitializeKeyContext (&KeyContextBack.EfiKeyContext);
  KeyContextBack.EfiKeyContext.KeyData.Key.ScanCode = SCAN_ESC;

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

  // The touch driver may load after the keypad; look for it a while.
  if (mTouchState == NULL && mTouchLookups < 2000) {
    mTouchLookups++;
    if (EFI_ERROR (gBS->LocateProtocol (&gTouchStateProtocolGuid, NULL, (VOID **)&mTouchState))) {
      mTouchState = NULL;
    }
  }
  if (mTouchState != NULL) {
    Touched = mTouchState->GetCurrent (mTouchState, &TouchX, &TouchY);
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
      if (mTouchState == NULL)
        continue;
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
    }
    Context->WasPressed = IsPressed;
    LibKeyUpdateKeyStatus (&Context->EfiKeyContext, KeypadReturnApi, IsPressed, Delta);
  }

  return EFI_SUCCESS;
}
