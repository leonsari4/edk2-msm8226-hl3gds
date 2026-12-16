[Defines]
  PLATFORM_NAME                  = MSM8909Pkg
  PLATFORM_GUID                  = 28f1a3bf-193a-47e3-a7b9-5a435eaab2ee
  PLATFORM_VERSION               = 0.1
  DSC_SPECIFICATION              = 0x00010019
  OUTPUT_DIRECTORY               = Build/$(PLATFORM_NAME)
  SUPPORTED_ARCHITECTURES        = ARM
  BUILD_TARGETS                  = DEBUG|RELEASE
  SKUID_IDENTIFIER               = DEFAULT
  FLASH_DEFINITION               = MSM8909Pkg/MSM8909Pkg.fdf

!include MSM8909Pkg/MSM8909Pkg.dsc

[PcdsFixedAtBuild.common]
  # System Memory (1.5GB)
  gArmTokenSpaceGuid.PcdSystemMemoryBase|0x00000000
  gArmTokenSpaceGuid.PcdSystemMemorySize|0x60000000
  
  # USB OTG: ChipIdea controller usb@f9a55000 (EhciDxe quirks)
  gQcomTokenSpaceGuid.PcdUsbEhciChipIdeaQuirk|TRUE
  gQcomTokenSpaceGuid.PcdUsbEhciVendorBase|0xF9A55000

  # Framebuffer (720x1280)
  gMSM8909PkgTokenSpaceGuid.PcdMipiFrameBufferWidth|720
  gMSM8909PkgTokenSpaceGuid.PcdMipiFrameBufferHeight|1280
  gMSM8909PkgTokenSpaceGuid.PcdMipiFrameBufferVisibleWidth|720
  gMSM8909PkgTokenSpaceGuid.PcdMipiFrameBufferVisibleHeight|1280

  # Screen split, top to bottom:
  #   lines    0-463  log window (FrameBufferSerialPortLib): 13 log rows of
  #                   24 px from the top left corner (0-311), separator,
  #                   6 pinned status rows (318-461), separator
  #   lines  464-959  GOP screen of SimpleFbDxe, 720 x 496 = 90 x 26 text
  #                   (boot logo, setup menu, UEFI Shell)
  #   lines 960-1279  on-screen keyboard (TouchKeyboardDxe), 5 rows of 64 px
  # so the log is never covered.
  gMSM8909PkgTokenSpaceGuid.PcdFrameBufferLogHeight|464
  gMSM8909PkgTokenSpaceGuid.PcdTouchKeyboardHeight|320
