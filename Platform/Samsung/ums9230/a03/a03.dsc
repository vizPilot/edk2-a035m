[Defines]
  VENDOR_NAME                    = Samsung
  PLATFORM_NAME                  = a03
  PLATFORM_GUID                  = 2396c5e6-06f3-4bbe-92db-a6d1274894ea
  PLATFORM_VERSION               = 0.1
  DSC_SPECIFICATION              = 0x00010019
  OUTPUT_DIRECTORY               = Build/$(PLATFORM_NAME)
  SUPPORTED_ARCHITECTURES        = AARCH64
  BUILD_TARGETS                  = DEBUG|RELEASE
  SKUID_IDENTIFIER               = DEFAULT
  FLASH_DEFINITION               = Platform/Spreadtrum/ums9230/ums9230.fdf
  DEVICE_DXE_FV_COMPONENTS       = Platform/Samsung/ums9230/a03/a03.fdf.inc

!include Platform/Spreadtrum/ums9230/ums9230.dsc

[BuildOptions.common]
  GCC:*_*_AARCH64_CC_FLAGS = -DENABLE_SIMPLE_INIT -DLOW_RAM

[PcdsFixedAtBuild.common]
  gSprdTokenSpaceGuid.PcdMipiFrameBufferWidth|720
  gSprdTokenSpaceGuid.PcdMipiFrameBufferHeight|1600

  gRenegadePkgTokenSpaceGuid.PcdDeviceVendor|"Samsung"
  gRenegadePkgTokenSpaceGuid.PcdDeviceProduct|"Galaxy A03"
  gRenegadePkgTokenSpaceGuid.PcdDeviceCodeName|"a03"

  gSprdTokenSpaceGuid.PcdMipiDisplayInitialized|TRUE

