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

  # Log window at the bottom (FrameBufferSerialPortLib): separator, 6 pinned
  # status rows (lines 704-847), separator, 17 log rows of 24 px from line
  # 852.  The on-screen keyboard (TouchKeyboardDxe) uses lines 852-1279
  # instead of the log while the UEFI Shell or Setup runs.
  # The GOP screen (boot menu, UEFI Shell) is the 720 x 700 part above it.
  gMSM8909PkgTokenSpaceGuid.PcdFrameBufferLogHeight|580
