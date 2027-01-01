#include <Library/BaseLib.h>
#include <Library/PlatformMemoryMapLib.h>

/*
 * Memory map verified directly against live Infinix Smart 8 (X6525)
 * Unisoc Tiger T606 (UMS9230 / QogirL6) /proc/iomem and /proc/device-tree.
 */
static ARM_MEMORY_REGION_DESCRIPTOR_EX gDeviceMemoryDescriptorEx[] = {
    /* Name                     Address       Length        HobOption  ResourceAttribute    ArmAttributes
                                                                       ResourceType         MemoryType */

    /* Register regions (MMIO) */
    {"GICD",                    0x10000000,   0x00020000,   AddDev,    MMAP_IO, UNCACHEABLE, MmIO, NS_DEVICE},
    {"GICR",                    0x10040000,   0x00100000,   AddDev,    MMAP_IO, UNCACHEABLE, MmIO, NS_DEVICE},
    {"AP_APB",                  0x20000000,   0x00010000,   AddDev,    MMAP_IO, UNCACHEABLE, MmIO, NS_DEVICE},
    {"AP_CLK",                  0x20010000,   0x00010000,   AddDev,    MMAP_IO, UNCACHEABLE, MmIO, NS_DEVICE},
    {"UART0",                   0x200A0000,   0x00001000,   AddDev,    MMAP_IO, UNCACHEABLE, MmIO, NS_DEVICE},
    {"UART1/DEBUG",             0x200B0000,   0x00001000,   AddDev,    MMAP_IO, UNCACHEABLE, MmIO, NS_DEVICE},
    {"UART2",                   0x200C0000,   0x00001000,   AddDev,    MMAP_IO, UNCACHEABLE, MmIO, NS_DEVICE},
    {"AP_I2C0_4",               0x200D0000,   0x00050000,   AddDev,    MMAP_IO, UNCACHEABLE, MmIO, NS_DEVICE},
    {"AP_SPI3",                 0x20150000,   0x00001000,   AddDev,    MMAP_IO, UNCACHEABLE, MmIO, NS_DEVICE},
    {"SDIO0/SD",                0x201A0000,   0x00001000,   AddDev,    MMAP_IO, UNCACHEABLE, MmIO, NS_DEVICE},
    {"SDIO3/EMMC",              0x201D0000,   0x00001000,   AddDev,    MMAP_IO, UNCACHEABLE, MmIO, NS_DEVICE},
    {"AP_I2C5_6",               0x20210000,   0x00020000,   AddDev,    MMAP_IO, UNCACHEABLE, MmIO, NS_DEVICE},
    {"AP_AHB",                  0x20400000,   0x00010000,   AddDev,    MMAP_IO, UNCACHEABLE, MmIO, NS_DEVICE},
    {"APMA_DMA",                0x20410000,   0x00004000,   AddDev,    MMAP_IO, UNCACHEABLE, MmIO, NS_DEVICE},
    {"GPU_APB",                 0x23000000,   0x00020000,   AddDev,    MMAP_IO, UNCACHEABLE, MmIO, NS_DEVICE},
    {"GPU",                     0x23100000,   0x00100000,   AddDev,    MMAP_IO, UNCACHEABLE, MmIO, NS_DEVICE},
    {"DPU",                     0x31000000,   0x00010000,   AddDev,    MMAP_IO, UNCACHEABLE, MmIO, NS_DEVICE},
    {"DSI",                     0x31100000,   0x00001000,   AddDev,    MMAP_IO, UNCACHEABLE, MmIO, NS_DEVICE},
    {"AGMA_DMA",                0x56580000,   0x00004000,   AddDev,    MMAP_IO, UNCACHEABLE, MmIO, NS_DEVICE},
    {"AON_APB",                 0x64000000,   0x00010000,   AddDev,    MMAP_IO, UNCACHEABLE, MmIO, NS_DEVICE},
    {"AON_CLK",                 0x64010000,   0x00010000,   AddDev,    MMAP_IO, UNCACHEABLE, MmIO, NS_DEVICE},
    {"PMU_APB",                 0x64020000,   0x00010000,   AddDev,    MMAP_IO, UNCACHEABLE, MmIO, NS_DEVICE},
    {"AP_EIC_BANKS",            0x64100000,   0x00060000,   AddDev,    MMAP_IO, UNCACHEABLE, MmIO, NS_DEVICE},
    {"AON_I2C",                 0x641A0000,   0x00001000,   AddDev,    MMAP_IO, UNCACHEABLE, MmIO, NS_DEVICE},
    {"AP_GPIO",                 0x641B0000,   0x00010000,   AddDev,    MMAP_IO, UNCACHEABLE, MmIO, NS_DEVICE},
    {"ADI",                     0x64200000,   0x00100000,   AddDev,    MMAP_IO, UNCACHEABLE, MmIO, NS_DEVICE},
    {"AP_EFUSE",                0x643D0000,   0x00010000,   AddDev,    MMAP_IO, UNCACHEABLE, MmIO, NS_DEVICE},
    {"WATCHDOG",                0x644E0000,   0x00010000,   AddDev,    MMAP_IO, UNCACHEABLE, MmIO, NS_DEVICE},
    {"PINCTRL",                 0x64710000,   0x00010000,   AddDev,    MMAP_IO, UNCACHEABLE, MmIO, NS_DEVICE},
    {"USB",                     0x64900000,   0x00002000,   AddDev,    MMAP_IO, UNCACHEABLE, MmIO, NS_DEVICE},

    /* DDR Regions (0x80000000 - 0x17FFFEFFF, 4 GiB LPDDR4X) */
    {"Sysdump/DDRBist",         0x80000000,   0x00002000,   NoHob,     MEM_RES, 0,                 Conv,   UNCACHEABLE},
    {"Low RAM",                 0x80002000,   0x056FE000,   AddMem,    SYS_MEM, SYS_MEM_CAP,       Conv,   WRITE_BACK_XN},
    {"Runtime Data",            0x85700000,   0x00080000,   AddMem,    SYS_MEM, SYS_MEM_CAP,       RtData, WRITE_BACK_XN},
    {"Runtime Code",            0x85780000,   0x00080000,   AddMem,    SYS_MEM, SYS_MEM_CAP,       RtCode, WRITE_BACK_XN},
    {"Main RAM 0",              0x85800000,   0x01800000,   AddMem,    SYS_MEM, SYS_MEM_CAP,       Conv,   WRITE_BACK_XN},
    {"WCN BTWF+SMEM (FW)",      0x87000000,   0x00500000,   NoHob,     MEM_RES, 0,                 Conv,   UNCACHEABLE},
    {"WCN Wi-Fi DMA Pool",      0x87500000,   0x00100000,   AddMem,    SYS_MEM, SYS_MEM_CAP,       Conv,   WRITE_BACK_XN},
    {"WCN GNSS+Sync (FW)",      0x87600000,   0x00200000,   NoHob,     MEM_RES, 0,                 Conv,   UNCACHEABLE},
    {"Main RAM 0b",             0x87800000,   0x00800000,   AddMem,    SYS_MEM, SYS_MEM_CAP,       Conv,   WRITE_BACK_XN},
    {"SP-DDR reserved (FW)",    0x88000000,   0x00300000,   NoHob,     MEM_RES, 0,                 Conv,   UNCACHEABLE},
    {"Main RAM 0c",             0x88300000,   0x00D00000,   AddMem,    SYS_MEM, SYS_MEM_CAP,       Conv,   WRITE_BACK_XN},
    {"AudioDSP+CP (FW)",        0x89000000,   0x04F00000,   NoHob,     MEM_RES, 0,                 Conv,   UNCACHEABLE},
    {"Main RAM 1a",             0x8DF00000,   0x00100000,   AddMem,    SYS_MEM, SYS_MEM_CAP,       Conv,   WRITE_BACK_XN},
    {"SIPC reserved (FW)",      0x8E000000,   0x00900000,   NoHob,     MEM_RES, 0,                 Conv,   UNCACHEABLE},
    {"Main RAM 1b",             0x8E900000,   0x05800000,   AddMem,    SYS_MEM, SYS_MEM_CAP,       Conv,   WRITE_BACK_XN},
    {"Audio reserved (FW)",     0x94100000,   0x00300000,   NoHob,     MEM_RES, 0,                 Conv,   UNCACHEABLE},
    {"Main RAM 2",              0x94400000,   0x09A80000,   AddMem,    SYS_MEM, SYS_MEM_CAP,       Conv,   WRITE_BACK_XN},
    {"UBoot Log reserved",      0x9DE80000,   0x00180000,   NoHob,     MEM_RES, 0,                 Conv,   UNCACHEABLE},
    {"FrameBuffer",             0x9E000000,   0x00AB0000,   AddMem,    MEM_RES, WRITE_COMBINEABLE, Reserv, WRITE_THROUGH_XN},
    {"Pre-TKV RAM",             0x9EAB0000,   0x00C77000,   AddMem,    SYS_MEM, SYS_MEM_CAP,       Conv,   WRITE_BACK_XN},
    {"TKV reserved (FW)",       0x9F727000,   0x00008000,   NoHob,     MEM_RES, 0,                 Conv,   UNCACHEABLE},
    {"Pre-FV RAM",              0x9F72F000,   0x000D1000,   AddMem,    SYS_MEM, SYS_MEM_CAP,       Conv,   WRITE_BACK_XN},
    {"FV Region",               0x9F800000,   0x00400000,   AddMem,    SYS_MEM, SYS_MEM_CAP,       BsData, WRITE_BACK_XN},
    {"UEFI FD",                 0x9FC00000,   0x00300000,   AddMem,    SYS_MEM, SYS_MEM_CAP,       BsData, WRITE_BACK},
    {"SEC Heap",                0x9FF00000,   0x0008C000,   AddMem,    SYS_MEM, SYS_MEM_CAP,       BsData, WRITE_BACK_XN},
    {"CPU Vectors",             0x9FF8C000,   0x00001000,   AddMem,    SYS_MEM, SYS_MEM_CAP,       BsData, WRITE_BACK},
    {"MMU PageTables",          0x9FF8D000,   0x00003000,   AddMem,    SYS_MEM, SYS_MEM_CAP,       BsData, WRITE_BACK_XN},
    {"UEFI Stack",              0x9FF90000,   0x00040000,   AddMem,    SYS_MEM, SYS_MEM_CAP,       BsData, WRITE_BACK_XN},
    {"Free RSRV1",              0x9FFD0000,   0x00012000,   AddMem,    SYS_MEM, SYS_MEM_CAP,       Conv,   WRITE_BACK_XN},
    {"Capsule Header",          0x9FFE2000,   0x00001000,   AddMem,    SYS_MEM, SYS_MEM_CAP,       Reserv, UNCACHED_UNBUFFERED_XN},
    {"Free RSRV2",              0x9FFE3000,   0x0001C000,   AddMem,    SYS_MEM, SYS_MEM_CAP,       Conv,   WRITE_BACK_XN},
    {"Info Blk",                0x9FFFF000,   0x00001000,   AddMem,    SYS_MEM, SYS_MEM_CAP,       Reserv, WRITE_BACK_XN},
    {"Main RAM 3",              0xA0000000,   0x10000000,   AddMem,    SYS_MEM, SYS_MEM_CAP,       Conv,   WRITE_BACK_XN},
    {"SML reserved (EL3/ATF)",  0xB0000000,   0x00060000,   NoHob,     MEM_RES, 0,                 Conv,   UNCACHEABLE},
    {"TOS reserved (Trusty)",   0xB0060000,   0x05FA0000,   NoHob,     MEM_RES, 0,                 Conv,   UNCACHEABLE},
    {"SH reserved (FW)",        0xB6000000,   0x00100000,   NoHob,     MEM_RES, 0,                 Conv,   UNCACHEABLE},
    {"Main RAM 3b",             0xB6100000,   0x01F00000,   AddMem,    SYS_MEM, SYS_MEM_CAP,       Conv,   WRITE_BACK_XN},
    {"DXE Heap",                0xB8000000,   0x16000000,   AddMem,    SYS_MEM, SYS_MEM_CAP,       Conv,   WRITE_BACK_XN},
    {"UEFI FD (High)",          0xCE000000,   0x02000000,   AddMem,    SYS_MEM, SYS_MEM_CAP,       BsData, WRITE_BACK},
    {"RAM 3G",                  0xD0000000,   0x2FF70000,   AddMem,    SYS_MEM, SYS_MEM_CAP,       Conv,   WRITE_BACK_XN},
    {"RebootEscrow+Ramoops",    0xFFF70000,   0x00090000,   NoHob,     MEM_RES, 0,                 Conv,   UNCACHEABLE},
    {"RAM 4G",                  0x100000000,  0x7FFFE000,   Mem4G,     SYS_MEM, SYS_MEM_CAP,       Conv,   WRITE_BACK_XN},
    {"RAM 6G",                  0x100000000,  0xFFFFE000,   Mem6G,     SYS_MEM, SYS_MEM_CAP,       Conv,   WRITE_BACK_XN},
    {"RAM 8G",                  0x100000000,  0x17FFFE000,  Mem8G,     SYS_MEM, SYS_MEM_CAP,       Conv,   WRITE_BACK_XN},

    /* Terminator */
    {"Terminator", 0, 0, 0, 0, 0, 0, 0}
};

ARM_MEMORY_REGION_DESCRIPTOR_EX *GetPlatformMemoryMap()
{
  return gDeviceMemoryDescriptorEx;
}
