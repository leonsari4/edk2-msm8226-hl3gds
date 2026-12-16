#include <PiDxe.h>
#include <Library/KeypadDeviceHelperLib.h>

UINTN gBitmapScanCodes[BITMAP_NUM_WORDS(MAX_SCANCODE)] = {0};
UINTN gBitmapUnicodeChars[BITMAP_NUM_WORDS(MAX_UNCODE_CHAR)] = {0};

EFI_KEY_DATA gKeyDataPowerDown = {
  .Key = {
    .UnicodeChar = (CHAR16)'s',
  },
  .KeyState = {
    .KeyShiftState = EFI_SHIFT_STATE_VALID,
  }
};

EFI_KEY_DATA gKeyDataPowerUp = {
  .Key = {
    .UnicodeChar = (CHAR16)'e',
  },
  .KeyState = {
    .KeyShiftState = EFI_SHIFT_STATE_VALID,
  }
};

EFI_KEY_DATA gKeyDataPowerLongpress = {
  .Key = {
    .UnicodeChar = (CHAR16)' ',
  },
  .KeyState = {
    .KeyShiftState = EFI_SHIFT_STATE_VALID,
  }
};
