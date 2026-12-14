/*
 * sprdaud_hw.c - Unisoc UMS9230 (Infinix Smart 8 / X6525) hardware audio layer.
 *
 * Drives the verified UMS9230 speaker playback path (v3.2.0.0):
 *   WaveRT 48 kHz 16-bit Stereo PCM (2 ms high-res feed)
 *   -> VBC v4 AP FIFO0/1 (0x56480000, VBC_DAT_L16=3, watermarks 80/160)
 *   -> AGDSP SIPC (0x94380000 + Hardware Mailbox 0x641C0000/0x641D0000 target 5)
 *      with exact doorbell payload (cmd<<16)|ch, VBC DAC0 -> IIS0 (24-bit, RIGHT_HIGH),
 *      VBC_DAC0_DP_EN=1, 0 dB DG, unmuted MDG, ap_trigger -> no-wait dsp_trigger
 *   -> AGCP Digital Codec (0x56750000, 48 kHz DAC_FS_MODE=1, SDM_L=0x9999/SDM_H=1)
 *   -> SC2730 A-die Digital AUDIF (0x0100/0x0108) + Analog Codec (0x1000..0x11B0)
 *      (with ADI FIFO wait, lrdat-sel DAL_DAT_SEL|DAR_DAT_SEL, Class-AB PA_EN -> PA_AB_DPOP_DVLD)
 *   -> External Class-K Speaker PA (AP GPIO 113, AW87xxx 13-pulse single-wire).
 *
 * Credits:
 *   - Hardware SIPC/IIS0 routing & UMS9230 playback capture reference: Kyros70/edk2_m5a.
 *   - VBC v4 / SC2730 register sequences verified against Linux kernel-sprd & X6525 DTB.
 *
 * SAFETY:
 *   - Never touches 0x56xxxxxx (AGCP) during boot/init; wakes lazily on playback.
 *   - Never uses RtlZeroMemory/RtlCopyMemory on PAGE_NOCACHE (avoids ARM64 DC ZVA).
 *   - Serializes all Start/Stop hardware transitions on a single kernel thread so
 *     rapid stream open/close/destroy can never race or use-after-free work items.
 */
#include "sprdaud_hw.h"

#define LOG_KEY             L"\\Registry\\Machine\\SOFTWARE\\SprdAud"

/* Audio SIPC shared memory (live X6525 DTB /audio-mem-mgr) */
#define AUD_SHM_PA          0x94380000ULL
#define AUD_SHM_MAP_SIZE    0x1000U
#define AUD_CMD_OFF         0x0000U
#define AUD_TX_RING_OFF     0x0400U
#define AUD_RX_RING_OFF     0x0900U
#define AUD_RING_HDR_OFF    0x0E00U
#define AUD_RING_SLOTS      64U

#define AMSG_CH_VBC_CTL              0U
#define SND_VBC_DSP_FUNC_STARTUP     4U
#define SND_VBC_DSP_FUNC_SHUTDOWN    5U
#define SND_VBC_DSP_FUNC_HW_PARAMS   6U
#define SND_VBC_DSP_FUNC_HW_TRIGGER  7U
#define SND_VBC_DSP_IO_KCTL_GET      8U
#define SND_VBC_DSP_IO_KCTL_SET      9U
#define VBC_DAI_ID_NORMAL_AP01       0U

/* SND_KCTL_TYPE_* from vbc-phy-v4.h */
#define SND_KCTL_TYPE_MDG               1U
#define SND_KCTL_TYPE_DG                3U
#define SND_KCTL_TYPE_SMTHDG            4U
#define SND_KCTL_TYPE_MIXERDG_MAIN      6U
#define SND_KCTL_TYPE_MUX_DAC_OUT       11U
#define SND_KCTL_TYPE_MUX_IIS_TX        21U
#define SND_KCTL_TYPE_IIS_PORT_DO       23U
#define SND_KCTL_TYPE_DATAPATH          27U
#define SND_KCTL_TYPE_IIS_TX_WIDTH_SEL  29U
#define SND_KCTL_TYPE_IIS_TX_LRMOD_SEL  30U

/* VBC enums from vbc-phy-v4.h */
#define DAC_OUT_FROM_IIS         0U
#define DAC_OUT_FROM_VBCIF       1U
#define ADC_SOURCE_IIS           0U
#define VBC_IIS_PORT_IIS0        0U
#define VBC_IIS_PORT_IIS1        1U
#define VBC_IIS_PORT_IIS2        2U
#define VBC_IIS_PORT_IIS3        3U
#define VBC_IIS_PORT_MST_IIS0    4U
#define IIS_DO_VAL_DAC0          0U
#define IIS_DO_VAL_DAC1          1U
#define IIS_DO_VAL_DAC2          2U
#define WD_16BIT                 0U
#define WD_24BIT                 1U
#define LEFT_HIGH                0U
#define RIGHT_HIGH               1U
#define VBC_MASTER_EXTERNAL      0U
#define VBC_DAT_L16              3U

#define VBC_MDG_DAC0_DSP         0U
#define VBC_MDG_AP01             2U
#define VBC_DG_DAC0              0U
#define VBC_DAC0_DP_EN           0U

/* AON_APB / PMU_APB / Hardware Mailbox */
#define AON_APB_PA          0x64000000ULL
#define AON_APB_EB1_SET     0x1004U
#define AON_APB_GPIO_EB     0x00000002U
#define AON_APB_MBOX_EB     0x00000004U
#define AON_APB_AUD_ACC     0x014CU
#define AON_APB_AUD_ACC_SET 0x114CU
#define AON_APB_AUD_ACC_VAL 0x00000021U

#define PMU_APB_PA          0x64020000ULL
#define PMU_AUD_PWR_STATUS  0x0544U

#define MBOX_INBOX_PA       0x641C0000ULL
#define MBOX_OUTBOX_PA      0x641D0000ULL
#define MBOX_ID_REG         0x00U
#define MBOX_MSG_LOW_REG    0x04U
#define MBOX_MSG_HIGH_REG   0x08U
#define MBOX_TRIGGER_REG    0x0CU
#define MBOX_FIFO_STS1_REG  0x14U
#define MBOX_TARGET_AGDSP   5U

/* SC2730 PMIC via ADI (slave range 0x64220000..0x64221FFF) */
#define ADI_PA                  0x64200000ULL
#define ADI_SLAVE_PHYS          0x64220000UL
#define REG_ADI_RD_CMD          0x28U
#define REG_ADI_RD_DATA         0x2CU
#define REG_ADI_ARM_FIFO_STS    0x30U
#define BIT_RD_BUSY             0x80000000UL
#define BIT_ADI_FIFO_EMPTY      (1UL << 10)
#define BIT_ADI_FIFO_FULL       (1UL << 11)
#define BIT_ADI_WR_FREQ         (1UL << 15)

/* SC2730 A-die AUD_TOPA_RF (CTL_BASE_AUD_TOPA_RF = 0x0100) */
#define SC2730_AUD_CFGA_CLK_EN      0x0100UL /* BIT(1) = CLK_AUD_TOPA_6P5M_EN */
#define SC2730_AUD_CFGA_LP_CTRL     0x0108UL /* BIT(4) = DAC_EN_R, BIT(2) = DAC_EN_L */

/* SC2730 Analog Audio Codec registers (CTL_BASE_AUD_CFGA_RF = 0x1000) */
#define SC2730_ANA_PMU0     0x1000UL /* BIT13=VB_EN, BIT9=BG_EN, BIT4=BIAS_EN, BIT3=CP_EN, BIT2=CP_AD_EN */
#define SC2730_ANA_PMU7     0x101CUL /* CP_NEG power-down bits */
#define SC2730_ANA_CLK0     0x1068UL /* BIT15=ANA_CLK, BIT13=DCL_32K, BIT12=DCL_6M5, BIT11=DIG_6M5, BIT8=DAC, BIT2=PA_32K */
#define SC2730_ANA_CDC5     0x1088UL /* BIT6=DAL_DAT_SEL, BIT5=DAR_DAT_SEL, BIT4=DAL_EN, BIT3=DAR_EN */
#define SC2730_ANA_CDC6     0x108CUL /* BIT4=DA_CCELL_PD(0!), BIT3=DAS_EN, BIT2=DAS_OS_EN, [1:0]=DAS_OS(1) */
#define SC2730_ANA_CDC7     0x1090UL /* [7:4]=HPL_G(0=max), [3:0]=HPR_G(0=max) */
#define SC2730_ANA_CDC8     0x1094UL /* [3:0]=PA_G (0..15 speaker analog gain) */
#define SC2730_ANA_CDC9     0x1098UL /* BIT4=SDAPA (SPKL), BIT3=SDALHPL, BIT2=SDARHPR */
#define SC2730_ANA_CDC10    0x109CUL /* BIT3=HPL_EN, BIT2=HPR_EN */
#define SC2730_ANA_CDC14    0x10ACUL /* BIT6=PA_EN, BIT5=PA_D_EN, BIT0=PA_DPOP_BYP_EN */
#define SC2730_ANA_CDC17    0x10B8UL /* [15:11]=PA_RSV */
#define SC2730_ANA_CDC19    0x10C0UL /* [7:6]=PA_DPOP_RC_L */
#define SC2730_ANA_DCL0     0x10FCUL /* BIT15=RSTN_DCL_32K, BIT10=DRV_SOFT, BIT9=HPDPOP, BIT2=PA_OCP, BIT1=PA_DPOP, BIT0=DIG_DCL */
#define SC2730_ANA_DCL1     0x1100UL /* BIT9=DCL_EN, BIT2=DIG_CLK_FGU, BIT1=DRV_SOFT, BIT0=DIG_CLK_PA */
#define SC2730_ANA_STS11    0x11B0UL /* BIT8=PA_AB_DPOP_DVLD */

/* SC2730 Global registers (CTL_BASE_ANA_GLB = 0x1800) */
#define SC2730_CHIP_ID_LO   0x1800UL
#define SC2730_CHIP_ID_HI   0x1804UL
#define SC2730_ARM_MOD_EN   0x1808UL /* BIT4=ANA_AUD_EN */
#define SC2730_ARM_CLK_EN   0x180CUL /* BIT7=AUD_SCLK, BIT1=AUD_IF_6P5M, BIT0=AUD_IF */
#define SC2730_XTL_WAIT     0x1B78UL /* BIT8=XTL_EN */
#define SC2730_AUD_CTRL0    0x1B94UL /* BIT1=CLK_AUD_IF_6P5M_TX_INV_EN */

/* AP GPIO controller (X6525 external speaker PA: pin 113 = bank 7, bit 1) */
#define AP_GPIO_PA          0x641B0000ULL
#define SPK_PA_BANK_OFF     (7U * 0x80U)
#define SPK_PA_BIT          (1UL << 1)
#define GPIO_DATA_OFF       0x00U
#define GPIO_DMSK_OFF       0x04U
#define GPIO_DIR_OFF        0x08U

/* AGCP audio subsystem (mapped lazily only after AGCP wake confirmed!) */
#define AGCP_AHB_PA         0x56000000ULL
#define AGCP_AHB_EB0_SET    0x1000U
#define AGCP_EB_IIS0        (1UL << 0)  /* audcp_iis0_eb (VBC DAC0 -> IIS0 -> DigCodec!) */
#define AGCP_EB_SRC48K      (1UL << 10) /* audcp_src48k_eb */
#define AGCP_EB_VBCIFD      (1UL << 13)
#define AGCP_EB_VBC         (1UL << 14)
#define AGCP_EB_AUD         (1UL << 19)
#define AGCP_EB_AUDIF_AUTO  (1UL << 20)
#define AGCP_EB_VBC_24M     (1UL << 21)

#define VBC_PA              0x56480000ULL
#define VBC_AUDPLY_FIFO_WR0 0x0000U
#define VBC_AUDPLY_FIFO_WR1 0x0004U
#define VBC_AUDPLY_FIFO_CTL 0x0020U
#define VBC_AUD_EN          0x002CU
#define VBC_AUD_CLR         0x0030U
#define VBC_AUDPLY_FIFO0_ST 0x0034U
#define VBC_AUD_DMA_EN      0x0050U
#define VBC_FIFO_FULL_BIT   (1UL << 19)

#define DIG_CODEC_PA        0x56750000ULL
#define AUD_TOP_CTL         0x0000U
#define AUD_I2S_CTL         0x0008U /* BIT1=DAC_LR_SEL */
#define AUD_DAC_CTL         0x000CU /* BIT15=DAC_MUTE_EN, [3:0]=DAC_FS_MODE (1=48kHz) */
#define AUD_SDM_CTL0        0x0010U
#define AUD_DAC_SDM_L       0x0038U /* 0x9999 per sprd_codec_sdm_init */
#define AUD_DAC_SDM_H       0x003CU /* 0x0001 per sprd_codec_sdm_init */
#define AUD_DNS_AUTOGATE_EN 0x0084U
#define AUD_DNS_SW          0x0088U

/* Exact wire-format structs matching MotorolaMobilityLLC/kernel-sprd vbc-phy-v4.h */
#pragma pack(push, 4)
typedef struct _AUD_SMSG {
    USHORT Command;
    USHORT Channel;
    ULONG  Param0;
    ULONG  Param1;
    ULONG  Param2;
    ULONG  Param3;
} AUD_SMSG;

typedef struct _VBC_PAIR {
    ULONG Id;
    ULONG Val;
} VBC_PAIR;

typedef struct _VBC_MUTE_DG_PARA {
    ULONG Reload;
    ULONG Id;
    ULONG Mute;
    ULONG Step;
} VBC_MUTE_DG_PARA;

typedef struct _VBC_DG_PARA {
    ULONG Reload;
    ULONG Id;
    ULONG Left;
    ULONG Right;
} VBC_DG_PARA;

typedef struct _VBC_SMTHDG_PARA {
    ULONG Id;
    ULONG Left;
    ULONG Right;
} VBC_SMTHDG_PARA;

typedef struct _VBC_MIXERDG_MAIN_PARA {
    ULONG Id;
    ULONG Left;
    ULONG Right;
} VBC_MIXERDG_MAIN_PARA;

typedef struct _VBC_SMTHDG_MODULE {
    ULONG Reload;
    ULONG DgId;
    ULONG Left;
    ULONG Right;
    ULONG StepId;
    ULONG Step;
} VBC_SMTHDG_MODULE;

typedef struct _VBC_MIXERDG_PARA {
    ULONG Reload;
    ULONG Id;
    ULONG MainId;
    ULONG MainLeft;
    ULONG MainRight;
    ULONG MixId;
    ULONG MixLeft;
    ULONG MixRight;
} VBC_MIXERDG_PARA;

typedef struct _VBC_MIXER_PARA {
    ULONG Reload;
    ULONG Id;
    ULONG Type;
} VBC_MIXER_PARA;

typedef struct _VBC_DP_EN_PARA {
    ULONG  Id;
    USHORT Enable;
    USHORT Pad;
} VBC_DP_EN_PARA;

typedef struct _VBC_STREAM_INFO {
    CHAR  Name[32];
    LONG  Id;
    LONG  Stream;
} VBC_STREAM_INFO;

typedef struct _VBC_STARTUP_SHUTDOWN {
    VBC_STREAM_INFO   Info;              /* 0x000 (40)  */
    ULONG             DacId;             /* 0x028 (4)   */
    ULONG             AdcId;             /* 0x02C (4)   */
    ULONG             RefAdcId;          /* 0x030 (4)   */
    VBC_PAIR          AdcSource[4];      /* 0x034 (32)  */
    VBC_PAIR          DacOut[2];         /* 0x054 (16)  */
    VBC_PAIR          MuxTx[3];          /* 0x064 (24)  */
    VBC_PAIR          MuxRx[4];          /* 0x07C (32)  */
    VBC_PAIR          IisDo[5];          /* 0x09C (40)  */
    VBC_PAIR          TxWd[3];           /* 0x0C4 (24)  */
    VBC_PAIR          TxLrMod[3];        /* 0x0DC (24)  */
    VBC_PAIR          RxWd[4];           /* 0x0F4 (32)  */
    VBC_PAIR          RxLrMod[4];        /* 0x114 (32)  */
    ULONG             Loopback[4];       /* 0x134 (16)  */
    ULONG             IisMaster[2];      /* 0x144 (8)   */
    VBC_MUTE_DG_PARA  Mdg[4];            /* 0x14C (64)  */
    VBC_SMTHDG_MODULE SmthDg[1];         /* 0x18C (24)  */
    VBC_MIXERDG_PARA  MixerDg[2];        /* 0x1A4 (64)  */
    ULONG             MixerDgStep;       /* 0x1E4 (4)   */
    VBC_MIXER_PARA    Mixer[6];          /* 0x1E8 (72)  */
    ULONG             SbcEnc[7];         /* 0x230 (28)  */
    ULONG             IvsSmtPa[2];       /* 0x24C (8)   */
    VBC_PAIR          MstSel[4];         /* 0x254 (32)  */
    USHORT            VoiceRecordType;   /* 0x274 (2)   */
    USHORT            Pad;               /* 0x276 (2)   */
} VBC_STARTUP_SHUTDOWN;
#pragma pack(pop)

C_ASSERT(sizeof(AUD_SMSG) == 20);
C_ASSERT(sizeof(VBC_STARTUP_SHUTDOWN) == 0x278);

typedef struct _SPRD_AUD_HW {
    BOOLEAN Initialized;
    BOOLEAN HwStreamActive;
    BOOLEAN AgcpReady;
    BOOLEAN DisableHwStream;
    BOOLEAN LoggedMidFifo;
    KSPIN_LOCK FeedLock;

    /* Serialized worker thread for Start/Stop transitions */
    PKTHREAD WorkerThread;
    KEVENT   StateEvent;
    volatile LONG WantRun;
    volatile LONG CurRun;
    volatile BOOLEAN WorkerStop;
    ULONG WantRate;
    ULONG WantChannels;
    ULONG WantBits;

    PUCHAR Shm;
    PUCHAR Aon;
    PUCHAR Pmu;
    PUCHAR MboxIn;
    PUCHAR MboxOut;
    PUCHAR Adi;
    PUCHAR AdiSlave;
    PUCHAR Gpio;

    PUCHAR AgcpAhb;
    PUCHAR Vbc;
    PUCHAR DigCodec;

    LONG    VolumeDb[2];    /* 16.16 fixed-point dB, -96..0 */
    ULONG   GainQ8[2];      /* 0..256 linear scale */
    BOOLEAN Muted;

    ULONG   FramesFed;
    ULONG   FifoWrites;
    ULONG   FifoFullDrops;
    ULONG   StreamStarts;
} SPRD_AUD_HW;

static SPRD_AUD_HW g_Hw;

void SprdAudLogVal(PCWSTR Name, ULONG Val)
{
    OBJECT_ATTRIBUTES oa;
    UNICODE_STRING keyPath, valName;
    HANDLE hKey = NULL;

    if (KeGetCurrentIrql() != PASSIVE_LEVEL)
        return;
    RtlInitUnicodeString(&keyPath, LOG_KEY);
    InitializeObjectAttributes(&oa, &keyPath, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    if (NT_SUCCESS(ZwCreateKey(&hKey, KEY_WRITE, &oa, 0, NULL, REG_OPTION_NON_VOLATILE, NULL))) {
        RtlInitUnicodeString(&valName, Name);
        ZwSetValueKey(hKey, &valName, 0, REG_DWORD, &Val, sizeof(Val));
        ZwFlushKey(hKey);
        ZwClose(hKey);
    }
}

static ULONG ReadSettingDword(PCWSTR Name, ULONG DefVal)
{
    OBJECT_ATTRIBUTES oa;
    UNICODE_STRING keyPath, valName;
    HANDLE hKey = NULL;
    struct { KEY_VALUE_PARTIAL_INFORMATION Info; ULONG Pad; } buf;
    ULONG len = 0, out = DefVal;

    if (KeGetCurrentIrql() != PASSIVE_LEVEL)
        return DefVal;
    RtlInitUnicodeString(&keyPath, LOG_KEY);
    InitializeObjectAttributes(&oa, &keyPath, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    if (NT_SUCCESS(ZwOpenKey(&hKey, KEY_READ, &oa))) {
        RtlInitUnicodeString(&valName, Name);
        if (NT_SUCCESS(ZwQueryValueKey(hKey, &valName, KeyValuePartialInformation, &buf, sizeof(buf), &len)) &&
            buf.Info.Type == REG_DWORD && buf.Info.DataLength == sizeof(ULONG)) {
            out = *(ULONG UNALIGNED *)buf.Info.Data;
        }
        ZwClose(hKey);
    }
    return out;
}

static void SleepMs(ULONG Ms)
{
    LARGE_INTEGER d;
    d.QuadPart = -(LONGLONG)Ms * 10000LL;
    KeDelayExecutionThread(KernelMode, FALSE, &d);
}

static __inline ULONG Rd32(PUCHAR Base, ULONG Off)
{
    return READ_REGISTER_ULONG((volatile ULONG *)(Base + Off));
}

static __inline void Wr32(PUCHAR Base, ULONG Off, ULONG Val)
{
    WRITE_REGISTER_ULONG((volatile ULONG *)(Base + Off), Val);
}

/* ARM64 PAGE_NOCACHE (Device-nGnRnE) MUST NOT use RtlZeroMemory/RtlCopyMemory
 * because memset uses DC ZVA which faults with Alignment Fault on Device memory. */
static void ShmZero32(PUCHAR Base, ULONG Off, ULONG Bytes)
{
    ULONG i;
    for (i = 0; i < Bytes; i += 4)
        Wr32(Base, Off + i, 0);
    KeMemoryBarrier();
}

static void ShmWrite32(PUCHAR Base, ULONG Off, const void *Src, ULONG Bytes)
{
    const ULONG *p = (const ULONG *)Src;
    ULONG i;
    for (i = 0; i < Bytes; i += 4)
        Wr32(Base, Off + i, p[i / 4]);
    KeMemoryBarrier();
}

static void ShmRead32(PUCHAR Base, ULONG Off, void *Dst, ULONG Bytes)
{
    ULONG *p = (ULONG *)Dst;
    ULONG i;
    for (i = 0; i < Bytes; i += 4)
        p[i / 4] = Rd32(Base, Off + i);
}

static void AdiWaitIdle(void)
{
    ULONG i, sts;
    if (g_Hw.Adi == NULL)
        return;
    for (i = 0; i < 2000; i++) {
        sts = Rd32(g_Hw.Adi, REG_ADI_ARM_FIFO_STS);
        if ((sts & BIT_ADI_FIFO_EMPTY) != 0 &&
            (sts & BIT_ADI_FIFO_FULL) == 0 &&
            (sts & BIT_ADI_WR_FREQ) == 0) {
            return;
        }
        KeStallExecutionProcessor(1);
    }
}

static BOOLEAN AdiRead16(ULONG PmicOff, USHORT *OutVal)
{
    ULONG i, val;
    if (g_Hw.Adi == NULL)
        return FALSE;
    AdiWaitIdle();
    Wr32(g_Hw.Adi, REG_ADI_RD_CMD, ADI_SLAVE_PHYS + PmicOff);
    KeMemoryBarrier();
    for (i = 0; i < 2000; i++) {
        val = Rd32(g_Hw.Adi, REG_ADI_RD_DATA);
        if ((val & BIT_RD_BUSY) == 0) {
            *OutVal = (USHORT)(val & 0xFFFFUL);
            return TRUE;
        }
        KeStallExecutionProcessor(1);
    }
    return FALSE;
}

static void AdiWrite16(ULONG PmicOff, USHORT Val)
{
    if (g_Hw.AdiSlave == NULL)
        return;
    AdiWaitIdle();
    WRITE_REGISTER_ULONG((volatile ULONG *)(g_Hw.AdiSlave + PmicOff), (ULONG)Val);
    KeMemoryBarrier();
    AdiWaitIdle();
}

static void AdiUpdate16(ULONG PmicOff, USHORT Mask, USHORT Val)
{
    USHORT cur = 0;
    if (!AdiRead16(PmicOff, &cur))
        return;
    cur = (USHORT)((cur & ~Mask) | (Val & Mask));
    AdiWrite16(PmicOff, cur);
}

static void DrainOutbox(void)
{
    ULONG i;
    if (g_Hw.MboxOut == NULL)
        return;
    for (i = 0; i < 16; i++) {
        ULONG sts = Rd32(g_Hw.MboxOut, MBOX_FIFO_STS1_REG);
        ULONG wr = (sts >> 16) & 0xFFU;
        ULONG rd = (sts >> 24) & 0xFFU;
        if (wr == rd)
            break;
        (void)Rd32(g_Hw.MboxOut, MBOX_MSG_LOW_REG);
        (void)Rd32(g_Hw.MboxOut, MBOX_MSG_HIGH_REG);
        (void)Rd32(g_Hw.MboxOut, MBOX_ID_REG);
        Wr32(g_Hw.MboxOut, MBOX_TRIGGER_REG, 1U);
        KeMemoryBarrier();
    }
}

static void MboxRingAgdsp(ULONG MsgLo, ULONG MsgHi)
{
    if (g_Hw.MboxIn == NULL)
        return;
    Wr32(g_Hw.MboxIn, MBOX_MSG_LOW_REG, MsgLo);
    Wr32(g_Hw.MboxIn, MBOX_MSG_HIGH_REG, MsgHi);
    Wr32(g_Hw.MboxIn, MBOX_ID_REG, MBOX_TARGET_AGDSP);
    KeMemoryBarrier();
    Wr32(g_Hw.MboxIn, MBOX_TRIGGER_REG, 1U);
    KeMemoryBarrier();
}

/* Matches audio-smsg.c / audio-sipc.c aud_send_cmd_no_wait:
 * doorbell payload = (command << 48) | (channel << 32) | parameter0. */
static BOOLEAN AudSipcSendNoWait(USHORT Cmd, USHORT Ch, ULONG P0, ULONG P1, ULONG P2, ULONG P3)
{
    volatile ULONG *hdr;
    ULONG txWr, slot;
    AUD_SMSG msg;

    if (g_Hw.Shm == NULL || g_Hw.MboxIn == NULL)
        return FALSE;
    hdr = (volatile ULONG *)(g_Hw.Shm + AUD_RING_HDR_OFF);

    txWr = hdr[1];
    slot = txWr % AUD_RING_SLOTS;
    msg.Command = Cmd;
    msg.Channel = Ch;
    msg.Param0 = P0;
    msg.Param1 = P1;
    msg.Param2 = P2;
    msg.Param3 = P3;
    ShmWrite32(g_Hw.Shm, AUD_TX_RING_OFF + slot * sizeof(AUD_SMSG), &msg, sizeof(msg));
    hdr[1] = txWr + 1;
    KeMemoryBarrier();

    MboxRingAgdsp(P0, (((ULONG)Cmd) << 16) | (ULONG)Ch);
    return TRUE;
}

static BOOLEAN AudSipcSendWait(USHORT Cmd, USHORT Ch, ULONG P0, ULONG P1, ULONG P2, ULONG P3, AUD_SMSG *ReplyOut)
{
    volatile ULONG *hdr;
    ULONG rxRd, rxWr, i;

    if (g_Hw.Shm == NULL || g_Hw.MboxIn == NULL)
        return FALSE;
    hdr = (volatile ULONG *)(g_Hw.Shm + AUD_RING_HDR_OFF);

    /* Drain any stale RX messages & mailbox outbox first */
    rxRd = hdr[2];
    rxWr = hdr[3];
    if (rxRd != rxWr) {
        hdr[2] = rxWr;
        KeMemoryBarrier();
    }
    DrainOutbox();

    if (!AudSipcSendNoWait(Cmd, Ch, P0, P1, P2, P3))
        return FALSE;

    for (i = 0; i < 60; i++) {
        rxRd = hdr[2];
        rxWr = hdr[3];
        if (rxWr != rxRd) {
            ULONG rslot = rxRd % AUD_RING_SLOTS;
            if (ReplyOut != NULL) {
                ShmRead32(g_Hw.Shm, AUD_RX_RING_OFF + rslot * sizeof(AUD_SMSG), ReplyOut, sizeof(AUD_SMSG));
            }
            hdr[2] = rxRd + 1;
            KeMemoryBarrier();
            DrainOutbox();
            return TRUE;
        }
        SleepMs(5);
    }
    return FALSE;
}

static BOOLEAN VbcKctlSet(ULONG KctlType, const void *Buf, ULONG Bytes)
{
    AUD_SMSG rep;
    if (g_Hw.Shm == NULL || Bytes > 0x380)
        return FALSE;
    ShmZero32(g_Hw.Shm, AUD_CMD_OFF, (Bytes + 3U) & ~3U);
    ShmWrite32(g_Hw.Shm, AUD_CMD_OFF, Buf, (Bytes + 3U) & ~3U);
    RtlZeroMemory(&rep, sizeof(rep));
    return AudSipcSendWait(SND_VBC_DSP_IO_KCTL_SET, AMSG_CH_VBC_CTL,
                           KctlType, 0xFFFFFFFFU, (ULONG)AUD_SHM_PA, 0U, &rep);
}

static BOOLEAN VbcKctlGet(ULONG KctlType, void *Buf, ULONG Bytes)
{
    AUD_SMSG rep;
    ULONG aligned = (Bytes + 3U) & ~3U;
    if (g_Hw.Shm == NULL || aligned > 0x380)
        return FALSE;
    ShmZero32(g_Hw.Shm, AUD_CMD_OFF, aligned);
    ShmWrite32(g_Hw.Shm, AUD_CMD_OFF, Buf, aligned);
    RtlZeroMemory(&rep, sizeof(rep));
    if (!AudSipcSendWait(SND_VBC_DSP_IO_KCTL_GET, AMSG_CH_VBC_CTL,
                         KctlType, 0xFFFFFFFFU, (ULONG)AUD_SHM_PA, 0U, &rep))
        return FALSE;
    ShmRead32(g_Hw.Shm, AUD_CMD_OFF, Buf, aligned);
    return TRUE;
}

static void SetExtSpeakerPa(BOOLEAN On)
{
    ULONG bank = SPK_PA_BANK_OFF;
    ULONG dmsk, dir, dat, mode, paType;
    KIRQL oldIrql;

    if (g_Hw.Gpio == NULL)
        return;

    /* Ensure AP GPIO 113 (bank 7, bit 1) is unmasked & output */
    dmsk = Rd32(g_Hw.Gpio, bank + GPIO_DMSK_OFF) | SPK_PA_BIT;
    Wr32(g_Hw.Gpio, bank + GPIO_DMSK_OFF, dmsk);
    dir = Rd32(g_Hw.Gpio, bank + GPIO_DIR_OFF) | SPK_PA_BIT;
    Wr32(g_Hw.Gpio, bank + GPIO_DIR_OFF, dir);
    KeMemoryBarrier();

    dat = Rd32(g_Hw.Gpio, bank + GPIO_DATA_OFF);
    if (!On) {
        Wr32(g_Hw.Gpio, bank + GPIO_DATA_OFF, dat & ~SPK_PA_BIT);
        KeMemoryBarrier();
        SprdAudLogVal(L"ExtPaOn", 0);
        return;
    }

    mode = ReadSettingDword(L"ExtPaMode", 13);
    paType = ReadSettingDword(L"ExtPaType", 0); /* 0=AW87xxx (2-3us), 1=FS1512N (300us+20us) */
    if (mode > 32) mode = 13;

    /* Hold low briefly to ensure clean power-down reset before pulse train */
    Wr32(g_Hw.Gpio, bank + GPIO_DATA_OFF, dat & ~SPK_PA_BIT);
    KeMemoryBarrier();
    SleepMs(paType == 1 ? 2 : 1);

    /* Raise to DISPATCH_LEVEL during microsecond pulse train so scheduling
     * cannot stretch the single-wire pulse timing. */
    KeRaiseIrql(DISPATCH_LEVEL, &oldIrql);
    dat = Rd32(g_Hw.Gpio, bank + GPIO_DATA_OFF);
    if (paType == 1 && mode >= 1) {
        /* FS1512N: T_sta (300us HIGH), then (mode-1) 20us pulses, then hold HIGH */
        Wr32(g_Hw.Gpio, bank + GPIO_DATA_OFF, dat | SPK_PA_BIT);
        KeStallExecutionProcessor(300);
        Wr32(g_Hw.Gpio, bank + GPIO_DATA_OFF, dat & ~SPK_PA_BIT);
        KeStallExecutionProcessor(20);
        for (ULONG p = 1; p < mode; p++) {
            Wr32(g_Hw.Gpio, bank + GPIO_DATA_OFF, dat | SPK_PA_BIT);
            KeStallExecutionProcessor(20);
            Wr32(g_Hw.Gpio, bank + GPIO_DATA_OFF, dat & ~SPK_PA_BIT);
            KeStallExecutionProcessor(20);
        }
        Wr32(g_Hw.Gpio, bank + GPIO_DATA_OFF, dat | SPK_PA_BIT);
    } else {
        /* AW87xxx / general Class-K: (mode-1) 2-3us pulses, then hold HIGH */
        for (ULONG p = 1; p < mode; p++) {
            Wr32(g_Hw.Gpio, bank + GPIO_DATA_OFF, dat | SPK_PA_BIT);
            KeStallExecutionProcessor(2);
            Wr32(g_Hw.Gpio, bank + GPIO_DATA_OFF, dat & ~SPK_PA_BIT);
            KeStallExecutionProcessor(2);
        }
        Wr32(g_Hw.Gpio, bank + GPIO_DATA_OFF, dat | SPK_PA_BIT);
    }
    KeMemoryBarrier();
    KeLowerIrql(oldIrql);

    /* Per Linux hook_general_spk: wait 22 ms for Class-K AMP to settle */
    SleepMs(22);
    SprdAudLogVal(L"ExtPaGpioData", Rd32(g_Hw.Gpio, bank + GPIO_DATA_OFF));
    SprdAudLogVal(L"ExtPaOn", 1);
}

static ULONG DbToGainQ8(LONG DbFixed16_16)
{
    LONG db = DbFixed16_16 >> 16;
    if (db >= 0) return 256;
    if (db <= -60) return 0;
    ULONG g = 256;
    LONG neg = -db;
    while (neg >= 6) {
        g >>= 1;
        neg -= 6;
    }
    static const ULONG fine[6] = { 256, 228, 203, 181, 161, 144 };
    return (g * fine[neg]) >> 8;
}

void SprdAudHwSetVolume(ULONG Channel, LONG DbFixed16_16)
{
    if (Channel > 1) return;
    if (DbFixed16_16 > 0) DbFixed16_16 = 0;
    if (DbFixed16_16 < (-96 * 65536)) DbFixed16_16 = -96 * 65536;
    g_Hw.VolumeDb[Channel] = DbFixed16_16;
    g_Hw.GainQ8[Channel] = DbToGainQ8(DbFixed16_16);
}

LONG SprdAudHwGetVolume(ULONG Channel)
{
    if (Channel > 1) return 0;
    return g_Hw.VolumeDb[Channel];
}

void SprdAudHwSetMute(BOOLEAN Muted)
{
    g_Hw.Muted = Muted;
}

BOOLEAN SprdAudHwGetMute(void)
{
    return g_Hw.Muted;
}

static BOOLEAN WakeAgcpAndMap(void)
{
    PHYSICAL_ADDRESS pa;
    ULONG i, pwr;

    if (g_Hw.AgcpReady)
        return TRUE;
    if (g_Hw.Aon == NULL || g_Hw.Pmu == NULL || g_Hw.MboxIn == NULL)
        return FALSE;

    /* agdsp_access_enable(): set ap_access_ena + send mailbox wake pulse 100 */
    Wr32(g_Hw.Aon, AON_APB_EB1_SET, AON_APB_GPIO_EB | AON_APB_MBOX_EB);
    Wr32(g_Hw.Aon, AON_APB_AUD_ACC_SET, AON_APB_AUD_ACC_VAL);
    KeMemoryBarrier();
    MboxRingAgdsp(100, 0);
    KeStallExecutionProcessor(50);

    pwr = 0xFFFFFFFFU;
    for (i = 0; i < 200; i++) {
        pwr = Rd32(g_Hw.Pmu, PMU_AUD_PWR_STATUS);
        if (((pwr >> 8) & 0x1FU) == 0)
            break;
        KeStallExecutionProcessor(50);
    }
    SprdAudLogVal(L"WakePwrStatus", pwr);
    if (((pwr >> 8) & 0x1FU) != 0)
        return FALSE;

    /* Map AGCP_AHB (0x56000000) and enable VBC + Digital Codec + AUDIF gates */
    pa.QuadPart = (LONGLONG)AGCP_AHB_PA;
    g_Hw.AgcpAhb = (PUCHAR)MmMapIoSpaceEx(pa, 0x2000, PAGE_READWRITE | PAGE_NOCACHE);
    if (g_Hw.AgcpAhb == NULL)
        return FALSE;

    Wr32(g_Hw.AgcpAhb, AGCP_AHB_EB0_SET,
         AGCP_EB_IIS0 | AGCP_EB_SRC48K |
         AGCP_EB_VBCIFD | AGCP_EB_VBC | AGCP_EB_AUD | AGCP_EB_AUDIF_AUTO | AGCP_EB_VBC_24M);
    KeMemoryBarrier();
    SprdAudLogVal(L"AgcpAhbEb0", Rd32(g_Hw.AgcpAhb, 0x00));

    pa.QuadPart = (LONGLONG)VBC_PA;
    g_Hw.Vbc = (PUCHAR)MmMapIoSpaceEx(pa, 0x1000, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = (LONGLONG)DIG_CODEC_PA;
    g_Hw.DigCodec = (PUCHAR)MmMapIoSpaceEx(pa, 0x1000, PAGE_READWRITE | PAGE_NOCACHE);

    g_Hw.AgcpReady = (g_Hw.Vbc != NULL && g_Hw.DigCodec != NULL);
    SprdAudLogVal(L"AgcpReady", g_Hw.AgcpReady ? 1U : 0U);
    return g_Hw.AgcpReady;
}

static void FillDefaultVbcStartup(VBC_STARTUP_SHUTDOWN *St, ULONG DacOutMux)
{
    ULONG i;
    RtlZeroMemory(St, sizeof(*St));

    St->Info.Id = VBC_DAI_ID_NORMAL_AP01;
    St->Info.Stream = 0; /* SNDRV_PCM_STREAM_PLAYBACK */
    St->DacId = 0;       /* VBC_DA0 */
    St->AdcId = 0;
    St->RefAdcId = 0;

    for (i = 0; i < 4; i++) {
        St->AdcSource[i].Id = i;
        St->AdcSource[i].Val = ADC_SOURCE_IIS;
    }
    for (i = 0; i < 2; i++) {
        St->DacOut[i].Id = i;
        St->DacOut[i].Val = DacOutMux; /* DAC_OUT_FROM_IIS (0) for SC2730 on UMS9230 */
    }

    /* Matches vbc-codec.c init_vbc_codec_data + Kyros UMS9230 Android capture */
    St->MuxTx[0].Id = 0; St->MuxTx[0].Val = VBC_IIS_PORT_IIS0;
    St->MuxTx[1].Id = 1; St->MuxTx[1].Val = VBC_IIS_PORT_IIS1;
    St->MuxTx[2].Id = 2; St->MuxTx[2].Val = VBC_IIS_PORT_IIS2;

    St->MuxRx[0].Id = 0; St->MuxRx[0].Val = VBC_IIS_PORT_IIS1;
    St->MuxRx[1].Id = 1; St->MuxRx[1].Val = VBC_IIS_PORT_IIS1;
    St->MuxRx[2].Id = 2; St->MuxRx[2].Val = VBC_IIS_PORT_IIS1;
    St->MuxRx[3].Id = 3; St->MuxRx[3].Val = VBC_IIS_PORT_IIS3;

    St->IisDo[0].Id = VBC_IIS_PORT_IIS0;     St->IisDo[0].Val = IIS_DO_VAL_DAC0;
    St->IisDo[1].Id = VBC_IIS_PORT_IIS1;     St->IisDo[1].Val = IIS_DO_VAL_DAC1;
    St->IisDo[2].Id = VBC_IIS_PORT_IIS2;     St->IisDo[2].Val = IIS_DO_VAL_DAC2;
    St->IisDo[3].Id = VBC_IIS_PORT_IIS3;     St->IisDo[3].Val = IIS_DO_VAL_DAC0;
    St->IisDo[4].Id = VBC_IIS_PORT_MST_IIS0; St->IisDo[4].Val = IIS_DO_VAL_DAC0;

    St->TxWd[0].Id = 0; St->TxWd[0].Val = WD_24BIT;
    St->TxWd[1].Id = 1; St->TxWd[1].Val = WD_16BIT;
    St->TxWd[2].Id = 2; St->TxWd[2].Val = WD_16BIT;

    /* RIGHT_HIGH matches Kyros UMS9230 Android playback capture (0x1e = RIGHT_HIGH) */
    St->TxLrMod[0].Id = 0; St->TxLrMod[0].Val = RIGHT_HIGH;
    St->TxLrMod[1].Id = 1; St->TxLrMod[1].Val = LEFT_HIGH;
    St->TxLrMod[2].Id = 2; St->TxLrMod[2].Val = LEFT_HIGH;

    St->RxWd[0].Id = 0; St->RxWd[0].Val = WD_24BIT;
    St->RxWd[1].Id = 1; St->RxWd[1].Val = WD_24BIT;
    St->RxWd[2].Id = 2; St->RxWd[2].Val = WD_16BIT;
    St->RxWd[3].Id = 3; St->RxWd[3].Val = WD_16BIT;

    for (i = 0; i < 4; i++) {
        St->RxLrMod[i].Id = i;
        St->RxLrMod[i].Val = LEFT_HIGH;
        St->Mdg[i].Reload = 0; /* Keep DSP/KCTL gains */
        St->Mdg[i].Id = i;
        St->MstSel[i].Id = i;
        St->MstSel[i].Val = VBC_MASTER_EXTERNAL;
    }
    St->SmthDg[0].Reload = 0;
    for (i = 0; i < 2; i++) {
        St->MixerDg[i].Reload = 0;
        St->MixerDg[i].Id = i;
    }
    for (i = 0; i < 6; i++) {
        St->Mixer[i].Reload = 0;
        St->Mixer[i].Id = i;
        St->Mixer[i].Type = 0; /* NOT_MIX */
    }
}

static void HwStartStreamInternal(ULONG SampleRate, ULONG Channels, ULONG BitsPerSample)
{
    AUD_SMSG rep;
    VBC_STARTUP_SHUTDOWN st;
    USHORT rd = 0;
    ULONG paClassD, dacOutMux, digLrSel, dspDgVal, kctlMask = 0, i;
    UNREFERENCED_PARAMETER(SampleRate);
    UNREFERENCED_PARAMETER(Channels);
    UNREFERENCED_PARAMETER(BitsPerSample);

    if (!g_Hw.Initialized || g_Hw.DisableHwStream)
        return;

    g_Hw.StreamStarts++;
    g_Hw.LoggedMidFifo = FALSE;
    SprdAudLogVal(L"StreamStarts", g_Hw.StreamStarts);

    if (!WakeAgcpAndMap())
        return;

    paClassD  = ReadSettingDword(L"PaClassD", 0);       /* 0=Class-AB (default for ext PA), 1=Class-D */
    dacOutMux = ReadSettingDword(L"DacOutMux", DAC_OUT_FROM_IIS); /* 0=IIS0 (SC2730), 1=VBCIF */
    digLrSel  = ReadSettingDword(L"DigCodecLrSel", 0);
    dspDgVal  = ReadSettingDword(L"DspDgVal", 63U);     /* dg_tlv(-9450, 150, 1): 63 = 0.0 dB! (0xFFFFFFFF=skip) */
    ULONG dspSmthDgVal  = ReadSettingDword(L"DspSmthDgVal", 0x1000U);  /* 0x1000 = 0 dB Q12 (0xFFFFFFFF=skip) */
    ULONG dspMixerDgVal = ReadSettingDword(L"DspMixerDgVal", 0x1000U); /* 0x1000 = 0 dB Q12 (0xFFFFFFFF=skip) */
    ULONG enableHpOut   = ReadSettingDword(L"EnableHpOut", 0);         /* 1 = also enable HPL/HPR analog path */

    /* 1. Power up SC2730 Global + A-die Digital AUDIF + Analog Speaker DAC/PA
     *    (verified against MotorolaMobilityLLC/kernel-sprd sc2730/sprd-codec.c & X6525 DTB). */
    AdiUpdate16(SC2730_ARM_MOD_EN, (1U << 4), (1U << 4));                             /* BIT_ANA_AUD_EN */
    AdiUpdate16(SC2730_ARM_CLK_EN, (1U << 7) | (1U << 1) | (1U << 0),
                                   (1U << 7) | (1U << 1) | (1U << 0));                /* SCLK | 6P5M | AUDIF */
    /* Match live Android UMS9230+SC2730 playback (0x1B94 = 0x000A: TX_INV | 6P5M_TX_INV) */
    AdiUpdate16(SC2730_AUD_CTRL0,  (1U << 3) | (1U << 1), (1U << 3) | (1U << 1));
    AdiUpdate16(SC2730_XTL_WAIT,   (1U << 8), (1U << 8));                             /* BIT_XTL_EN */
    if (AdiRead16(SC2730_AUD_CTRL0, &rd)) SprdAudLogVal(L"Sc2730AudCtrl0", rd);

    /* A-die AUD_TOPA_RF: 6.5 MHz clock + Digital DAC L/R enable */
    AdiUpdate16(SC2730_AUD_CFGA_CLK_EN,  (1U << 1), (1U << 1));                       /* CLK_AUD_TOPA_6P5M_EN */
    AdiUpdate16(SC2730_AUD_CFGA_LP_CTRL, (1U << 4) | (1U << 2), (1U << 4) | (1U << 2)); /* DAC_EN_R | DAC_EN_L */

    /* Analog Power (VB_EN | BG_EN | BIAS_EN) and Clocks */
    AdiUpdate16(SC2730_ANA_PMU0, (1U << 13) | (1U << 9) | (1U << 4),
                                 (1U << 13) | (1U << 9) | (1U << 4));
    SleepMs(2);
    AdiUpdate16(SC2730_ANA_CLK0,
                (1U << 15) | (1U << 13) | (1U << 12) | (1U << 11) | (1U << 8) | (1U << 2),
                (1U << 15) | (1U << 13) | (1U << 12) | (1U << 11) | (1U << 8) | (1U << 2));

    /* DCL digital clocks & resets (DCL_EN | FGU | DRV_SOFT | PA) */
    AdiUpdate16(SC2730_ANA_DCL1, (1U << 9) | (1U << 2) | (1U << 1) | (1U << 0),
                                 (1U << 9) | (1U << 2) | (1U << 1) | (1U << 0));
    AdiUpdate16(SC2730_ANA_DCL0,
                (1U << 15) | (1U << 10) | (1U << 9) | (1U << 2) | (1U << 1) | (1U << 0),
                (1U << 15) | (1U << 10) | (1U << 9) | (1U << 2) | (1U << 1) | (1U << 0));

    /* Speaker DAC (DACS): X6525 DTB sets lrdat-sel = <1> -> DAL_DAT_SEL|DAR_DAT_SEL (BIT6|BIT5)!
     * CLEAR DA_CCELL_PD (BIT4), SET DAS_EN|DAS_OS_EN|DAS_OS(1) per sprd-codec.c. */
    AdiUpdate16(SC2730_ANA_CDC17, (0x1FU << 11), 0);
    AdiUpdate16(SC2730_ANA_CDC5,  (1U << 6) | (1U << 5) | (1U << 4) | (1U << 3),
                                  (1U << 6) | (1U << 5) | (1U << 4) | (1U << 3));
    AdiUpdate16(SC2730_ANA_CDC6,  0x001FU, (1U << 3) | (1U << 2) | 1U);
    AdiUpdate16(SC2730_ANA_CDC19, (3U << 6), (3U << 6));
    AdiUpdate16(SC2730_ANA_CDC17, (0x1FU << 11), (8U << 11));
    SleepMs(20);
    AdiUpdate16(SC2730_ANA_CDC19, (3U << 6), 0);

    /* Route DACS -> SPKL Mixer (ANA_CDC9 BIT4 = SDAPA), set analog PA gain (ANA_CDC8 [3:0]) */
    AdiUpdate16(SC2730_ANA_CDC9,  (1U << 4), (1U << 4));
    AdiUpdate16(SC2730_ANA_CDC8,  0x000FU, 0x000DU);

    /* Optional: also enable HPL/HPR analog path if X6525 routes Ext Spk <- HP Pin */
    if (enableHpOut) {
        AdiUpdate16(SC2730_ANA_PMU0,  (1U << 3) | (1U << 2), (1U << 3) | (1U << 2)); /* CP_EN | CP_AD_EN */
        AdiUpdate16(SC2730_ANA_CDC7,  0x00FFU, 0x0000U);                             /* HPL_G=0 (max), HPR_G=0 (max) */
        AdiUpdate16(SC2730_ANA_CDC9,  (1U << 3) | (1U << 2), (1U << 3) | (1U << 2)); /* SDALHPL | SDARHPR */
        AdiUpdate16(SC2730_ANA_CDC10, (1U << 3) | (1U << 2), (1U << 3) | (1U << 2)); /* HPL_EN | HPR_EN */
    }

    /* Enable SC2730 internal Speaker PA (Class-AB by default for X6525 external Class-K PA) */
    AdiUpdate16(SC2730_ANA_CDC14, (1U << 6) | (1U << 5) | (1U << 0),
                                  (1U << 6) | (paClassD ? (1U << 5) : 0U));
    SleepMs(60);
    for (i = 0; i < 60; i++) {
        if (AdiRead16(SC2730_ANA_STS11, &rd) && (rd & (1U << 8)) != 0)
            break;
        SleepMs(1);
    }

    if (AdiRead16(SC2730_ANA_PMU0, &rd))  SprdAudLogVal(L"Sc2730Pmu0", rd);
    if (AdiRead16(SC2730_ANA_CLK0, &rd))  SprdAudLogVal(L"Sc2730Clk0", rd);
    if (AdiRead16(SC2730_ANA_CDC5, &rd))  SprdAudLogVal(L"Sc2730Cdc5", rd);
    if (AdiRead16(SC2730_ANA_CDC6, &rd))  SprdAudLogVal(L"Sc2730Cdc6", rd);
    if (AdiRead16(SC2730_ANA_CDC9, &rd))  SprdAudLogVal(L"Sc2730Cdc9", rd);
    if (AdiRead16(SC2730_ANA_CDC14, &rd)) SprdAudLogVal(L"Sc2730Cdc14", rd);
    if (AdiRead16(SC2730_ANA_STS11, &rd)) SprdAudLogVal(L"Sc2730Sts11", rd);
    if (AdiRead16(SC2730_AUD_CFGA_LP_CTRL, &rd)) SprdAudLogVal(L"Sc2730LpCtrl", rd);
    SprdAudLogVal(L"Sc2730SpkOn", 1);

    /* 2. Open Digital Audio Codec (0x56750000) per sprd_codec_digital_open (48 kHz stereo DAC) */
    if (g_Hw.DigCodec != NULL) {
        ULONG dac = Rd32(g_Hw.DigCodec, AUD_DAC_CTL);
        dac &= ~(1UL << 15);           /* clear DAC_MUTE_EN */
        dac = (dac & ~0x0FUL) | 1UL;   /* DAC_FS_MODE_48k = 1 (0 is 96 kHz!) */
        Wr32(g_Hw.DigCodec, AUD_DAC_CTL, dac);

        /* sprd_codec_sdm_init: default SDM bias required for clean DAC output */
        Wr32(g_Hw.DigCodec, AUD_DAC_SDM_L, 0x9999UL);
        Wr32(g_Hw.DigCodec, AUD_DAC_SDM_H, 0x0001UL);
        Wr32(g_Hw.DigCodec, AUD_SDM_CTL0, 0);

        if (digLrSel) {
            Wr32(g_Hw.DigCodec, AUD_I2S_CTL, Rd32(g_Hw.DigCodec, AUD_I2S_CTL) | (1UL << 1));
        } else {
            Wr32(g_Hw.DigCodec, AUD_I2S_CTL, Rd32(g_Hw.DigCodec, AUD_I2S_CTL) & ~(1UL << 1));
        }

        Wr32(g_Hw.DigCodec, AUD_DNS_AUTOGATE_EN, 0x3303UL);
        Wr32(g_Hw.DigCodec, AUD_DNS_SW, 0);

        /* Digital DACL & DACR Switch */
        Wr32(g_Hw.DigCodec, AUD_TOP_CTL, Rd32(g_Hw.DigCodec, AUD_TOP_CTL) | (1UL << 0) | (1UL << 2));
        KeMemoryBarrier();
        SprdAudLogVal(L"DigCodecTop", Rd32(g_Hw.DigCodec, AUD_TOP_CTL));
        SprdAudLogVal(L"DigCodecDac", Rd32(g_Hw.DigCodec, AUD_DAC_CTL));
        SprdAudLogVal(L"DigCodecI2s", Rd32(g_Hw.DigCodec, AUD_I2S_CTL));
    }

    /* 3. Configure AGDSP VBC v4 routing & gains via SND_VBC_DSP_IO_KCTL_SET (cmd=9)
     *    matching live Android UMS9230+SC2730 playback capture (0x15, 0x17, 0x1d, 0x1e, 0x03)
     *    + DAC_OUT mux + DAC0 datapath enable + MDG unmute. */
    if (g_Hw.Shm != NULL) {
        VBC_PAIR pair;
        VBC_DG_PARA dg;
        VBC_SMTHDG_PARA sdg;
        VBC_MIXERDG_MAIN_PARA mdgm;
        VBC_DP_EN_PARA dp;
        VBC_MUTE_DG_PARA mdg;

        /* Read initial DSP digital gains before touching them (diagnostics!) */
        RtlZeroMemory(&dg, sizeof(dg));
        dg.Id = VBC_DG_DAC0;
        if (VbcKctlGet(SND_KCTL_TYPE_DG, &dg, sizeof(dg)))
            SprdAudLogVal(L"DspDgInitL", dg.Left);

        RtlZeroMemory(&sdg, sizeof(sdg));
        sdg.Id = 0; /* VBC_SMTHDG_DAC0 */
        if (VbcKctlGet(SND_KCTL_TYPE_SMTHDG, &sdg, sizeof(sdg)))
            SprdAudLogVal(L"DspSmthDgInitL", sdg.Left);

        RtlZeroMemory(&mdgm, sizeof(mdgm));
        mdgm.Id = 0; /* VBC_MIXERDG_DAC0 */
        if (VbcKctlGet(SND_KCTL_TYPE_MIXERDG_MAIN, &mdgm, sizeof(mdgm)))
            SprdAudLogVal(L"DspMixerDgInitL", mdgm.Left);

        pair.Id = 0; pair.Val = dacOutMux;
        if (VbcKctlSet(SND_KCTL_TYPE_MUX_DAC_OUT, &pair, sizeof(pair)))      kctlMask |= (1U << 0);

        pair.Id = 0; pair.Val = VBC_IIS_PORT_IIS0;
        if (VbcKctlSet(SND_KCTL_TYPE_MUX_IIS_TX, &pair, sizeof(pair)))       kctlMask |= (1U << 1);

        pair.Id = VBC_IIS_PORT_IIS0; pair.Val = IIS_DO_VAL_DAC0;
        if (VbcKctlSet(SND_KCTL_TYPE_IIS_PORT_DO, &pair, sizeof(pair)))      kctlMask |= (1U << 2);

        pair.Id = 0; pair.Val = WD_24BIT;
        if (VbcKctlSet(SND_KCTL_TYPE_IIS_TX_WIDTH_SEL, &pair, sizeof(pair))) kctlMask |= (1U << 3);

        pair.Id = 0; pair.Val = RIGHT_HIGH;
        if (VbcKctlSet(SND_KCTL_TYPE_IIS_TX_LRMOD_SEL, &pair, sizeof(pair))) kctlMask |= (1U << 4);

        if (dspDgVal != 0xFFFFFFFFU) {
            RtlZeroMemory(&dg, sizeof(dg));
            dg.Id = VBC_DG_DAC0;
            dg.Left = dspDgVal;
            dg.Right = dspDgVal;
            if (VbcKctlSet(SND_KCTL_TYPE_DG, &dg, sizeof(dg)))               kctlMask |= (1U << 5);
        } else {
            kctlMask |= (1U << 5);
        }

        if (dspSmthDgVal != 0xFFFFFFFFU) {
            sdg.Id = 0;
            sdg.Left = dspSmthDgVal;
            sdg.Right = dspSmthDgVal;
            if (VbcKctlSet(SND_KCTL_TYPE_SMTHDG, &sdg, sizeof(sdg)))         kctlMask |= (1U << 9);
        }

        if (dspMixerDgVal != 0xFFFFFFFFU) {
            mdgm.Id = 0;
            mdgm.Left = dspMixerDgVal;
            mdgm.Right = dspMixerDgVal;
            if (VbcKctlSet(SND_KCTL_TYPE_MIXERDG_MAIN, &mdgm, sizeof(mdgm))) kctlMask |= (1U << 10);
        }

        RtlZeroMemory(&dp, sizeof(dp));
        dp.Id = VBC_DAC0_DP_EN;
        dp.Enable = 1;
        if (VbcKctlSet(SND_KCTL_TYPE_DATAPATH, &dp, sizeof(dp)))             kctlMask |= (1U << 6);

        RtlZeroMemory(&mdg, sizeof(mdg));
        mdg.Id = VBC_MDG_AP01;
        mdg.Mute = 0;
        mdg.Step = 0;
        if (VbcKctlSet(SND_KCTL_TYPE_MDG, &mdg, sizeof(mdg)))                kctlMask |= (1U << 7);

        mdg.Id = VBC_MDG_DAC0_DSP;
        if (VbcKctlSet(SND_KCTL_TYPE_MDG, &mdg, sizeof(mdg)))                kctlMask |= (1U << 8);

        SprdAudLogVal(L"DspKctlMask", kctlMask);

        /* 4. scene_normal_startup: send complete 632-byte sprd_vbc_stream_startup_shutdown */
        FillDefaultVbcStartup(&st, dacOutMux);
        ShmZero32(g_Hw.Shm, AUD_CMD_OFF, 0x400);
        ShmWrite32(g_Hw.Shm, AUD_CMD_OFF, &st, sizeof(st));

        RtlZeroMemory(&rep, sizeof(rep));
        if (AudSipcSendWait(SND_VBC_DSP_FUNC_STARTUP, AMSG_CH_VBC_CTL,
                            VBC_DAI_ID_NORMAL_AP01, 0U, (ULONG)AUD_SHM_PA, 0U, &rep)) {
            SprdAudLogVal(L"DspStartupOk", 1);
            SprdAudLogVal(L"DspStartupP1", rep.Param1);
        }
    }

    /* 5. scene_normal_hw_params + scene_normal_trigger:
     *    Linux vbc-dai.c runs ap_hw_params -> ap_trigger FIRST, then NO-WAIT dsp_trigger! */
    if (g_Hw.Vbc != NULL) {
        /* ap_hw_params: VBC_DAT_L16 (3) + full watermark 80 + empty watermark 160 */
        Wr32(g_Hw.Vbc, VBC_AUDPLY_FIFO_CTL, (80UL << 16) | (VBC_DAT_L16 << 9) | 160UL);
        /* ap_trigger(1): clear FIFO, pre-fill silence, enable FIFO0/FIFO1 */
        Wr32(g_Hw.Vbc, VBC_AUD_CLR, (1UL << 2));
        for (i = 0; i < 16; i++) {
            Wr32(g_Hw.Vbc, VBC_AUDPLY_FIFO_WR0, 0);
            Wr32(g_Hw.Vbc, VBC_AUDPLY_FIFO_WR1, 0);
        }
        Wr32(g_Hw.Vbc, VBC_AUD_EN, Rd32(g_Hw.Vbc, VBC_AUD_EN) | (1UL << 8) | (1UL << 9));
        KeMemoryBarrier();
        SprdAudLogVal(L"VbcFifoCtrl", Rd32(g_Hw.Vbc, VBC_AUDPLY_FIFO_CTL));
        SprdAudLogVal(L"VbcAudEn", Rd32(g_Hw.Vbc, VBC_AUD_EN));
        SprdAudLogVal(L"VbcFifoStsStart", Rd32(g_Hw.Vbc, VBC_AUDPLY_FIFO0_ST));
    }

    if (g_Hw.Shm != NULL) {
        /* dsp_trigger(1): aud_send_cmd_no_wait(AMSG_CH_VBC_CTL, 7, id, stream, up_down=1, 0) */
        if (AudSipcSendNoWait(SND_VBC_DSP_FUNC_HW_TRIGGER, AMSG_CH_VBC_CTL,
                              VBC_DAI_ID_NORMAL_AP01, 0U, 1U, 0U)) {
            SprdAudLogVal(L"DspTriggerSent", 1);
        }
    }

    /* 6. Turn on X6525 external Class-K speaker amplifier (AP GPIO 113) */
    SetExtSpeakerPa(TRUE);

    {
        KIRQL irql;
        KeAcquireSpinLock(&g_Hw.FeedLock, &irql);
        g_Hw.HwStreamActive = TRUE;
        KeReleaseSpinLock(&g_Hw.FeedLock, irql);
    }

    /* Brief check after 20 ms to log whether hardware FIFO read pointer advanced */
    SleepMs(20);
    if (g_Hw.Vbc != NULL) {
        SprdAudLogVal(L"VbcFifoSts20ms", Rd32(g_Hw.Vbc, VBC_AUDPLY_FIFO0_ST));
    }
}

static void HwStopStreamInternal(void)
{
    KIRQL irql;
    AUD_SMSG rep;
    VBC_STARTUP_SHUTDOWN sd;

    KeAcquireSpinLock(&g_Hw.FeedLock, &irql);
    g_Hw.HwStreamActive = FALSE;
    KeReleaseSpinLock(&g_Hw.FeedLock, irql);

    SetExtSpeakerPa(FALSE);

    if (g_Hw.Vbc != NULL) {
        /* Snapshot FIFO status BEFORE disabling FIFO so ADDR_R/ADDR_W are visible */
        SprdAudLogVal(L"VbcFifoStsStop", Rd32(g_Hw.Vbc, VBC_AUDPLY_FIFO0_ST));
        Wr32(g_Hw.Vbc, VBC_AUD_EN, Rd32(g_Hw.Vbc, VBC_AUD_EN) & ~((1UL << 8) | (1UL << 9)));
    }
    if (g_Hw.Shm != NULL && g_Hw.AgcpReady) {
        (void)AudSipcSendNoWait(SND_VBC_DSP_FUNC_HW_TRIGGER, AMSG_CH_VBC_CTL,
                                VBC_DAI_ID_NORMAL_AP01, 0U, 0U, 0U);
        SleepMs(5);
        RtlZeroMemory(&sd, sizeof(sd));
        sd.Info.Id = VBC_DAI_ID_NORMAL_AP01;
        sd.Info.Stream = 0;
        sd.DacId = 0;
        ShmZero32(g_Hw.Shm, AUD_CMD_OFF, sizeof(sd));
        ShmWrite32(g_Hw.Shm, AUD_CMD_OFF, &sd, sizeof(sd));
        (void)AudSipcSendWait(SND_VBC_DSP_FUNC_SHUTDOWN, AMSG_CH_VBC_CTL,
                              VBC_DAI_ID_NORMAL_AP01, 0U, (ULONG)AUD_SHM_PA, 0U, &rep);
    }
    SprdAudLogVal(L"FramesFed", g_Hw.FramesFed);
    SprdAudLogVal(L"FifoWrites", g_Hw.FifoWrites);
    SprdAudLogVal(L"FifoFullDrops", g_Hw.FifoFullDrops);
}

static VOID HwWorkerThread(PVOID Context)
{
    UNREFERENCED_PARAMETER(Context);
    for (;;) {
        KeWaitForSingleObject(&g_Hw.StateEvent, Executive, KernelMode, FALSE, NULL);
        if (g_Hw.WorkerStop)
            break;
        for (;;) {
            LONG want = InterlockedCompareExchange(&g_Hw.WantRun, 0, 0);
            if (g_Hw.WorkerStop)
                break;
            if (want == g_Hw.CurRun)
                break;
            if (want) {
                HwStartStreamInternal(g_Hw.WantRate, g_Hw.WantChannels, g_Hw.WantBits);
                g_Hw.CurRun = 1;
            } else {
                HwStopStreamInternal();
                g_Hw.CurRun = 0;
            }
        }
        if (g_Hw.WorkerStop)
            break;
    }
    if (g_Hw.CurRun) {
        HwStopStreamInternal();
        g_Hw.CurRun = 0;
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

void SprdAudHwRequestStream(BOOLEAN Run, ULONG SampleRate, ULONG Channels, ULONG BitsPerSample)
{
    if (!g_Hw.Initialized)
        return;
    if (Run) {
        g_Hw.WantRate = SampleRate ? SampleRate : 48000;
        g_Hw.WantChannels = Channels ? Channels : 2;
        g_Hw.WantBits = BitsPerSample ? BitsPerSample : 16;
    }
    InterlockedExchange(&g_Hw.WantRun, Run ? 1 : 0);
    KeSetEvent(&g_Hw.StateEvent, IO_NO_INCREMENT, FALSE);
}

NTSTATUS SprdAudHwInit(void)
{
    PHYSICAL_ADDRESS pa;
    USHORT idLo = 0, idHi = 0;
    HANDLE hThread = NULL;
    OBJECT_ATTRIBUTES oa;

    if (g_Hw.Initialized)
        return STATUS_SUCCESS;

    RtlZeroMemory(&g_Hw, sizeof(g_Hw));
    KeInitializeSpinLock(&g_Hw.FeedLock);
    KeInitializeEvent(&g_Hw.StateEvent, SynchronizationEvent, FALSE);
    g_Hw.VolumeDb[0] = 0;
    g_Hw.VolumeDb[1] = 0;
    g_Hw.GainQ8[0] = 256;
    g_Hw.GainQ8[1] = 256;
    g_Hw.Muted = FALSE;
    g_Hw.DisableHwStream = ReadSettingDword(L"DisableHwStream", 0) != 0;

    SprdAudLogVal(L"WaveRtVersion", 0x3030000);

    pa.QuadPart = (LONGLONG)AON_APB_PA;
    g_Hw.Aon = (PUCHAR)MmMapIoSpaceEx(pa, 0x2000, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = (LONGLONG)PMU_APB_PA;
    g_Hw.Pmu = (PUCHAR)MmMapIoSpaceEx(pa, 0x1000, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = (LONGLONG)MBOX_INBOX_PA;
    g_Hw.MboxIn = (PUCHAR)MmMapIoSpaceEx(pa, 0x1000, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = (LONGLONG)MBOX_OUTBOX_PA;
    g_Hw.MboxOut = (PUCHAR)MmMapIoSpaceEx(pa, 0x1000, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = (LONGLONG)AUD_SHM_PA;
    g_Hw.Shm = (PUCHAR)MmMapIoSpaceEx(pa, AUD_SHM_MAP_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = (LONGLONG)ADI_PA;
    g_Hw.Adi = (PUCHAR)MmMapIoSpaceEx(pa, 0x1000, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = (LONGLONG)ADI_SLAVE_PHYS;
    g_Hw.AdiSlave = (PUCHAR)MmMapIoSpaceEx(pa, 0x2000, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = (LONGLONG)AP_GPIO_PA;
    g_Hw.Gpio = (PUCHAR)MmMapIoSpaceEx(pa, 0x1000, PAGE_READWRITE | PAGE_NOCACHE);

    if (g_Hw.Aon != NULL) {
        Wr32(g_Hw.Aon, AON_APB_EB1_SET, AON_APB_GPIO_EB | AON_APB_MBOX_EB);
        Wr32(g_Hw.Aon, AON_APB_AUD_ACC_SET, AON_APB_AUD_ACC_VAL);
        KeMemoryBarrier();
        SprdAudLogVal(L"AonAudAcc", Rd32(g_Hw.Aon, AON_APB_AUD_ACC));
    }

    if (AdiRead16(SC2730_CHIP_ID_LO, &idLo) && AdiRead16(SC2730_CHIP_ID_HI, &idHi)) {
        SprdAudLogVal(L"Sc2730IdLo", idLo);
        SprdAudLogVal(L"Sc2730IdHi", idHi);
    }

    InitializeObjectAttributes(&oa, NULL, OBJ_KERNEL_HANDLE, NULL, NULL);
    if (NT_SUCCESS(PsCreateSystemThread(&hThread, THREAD_ALL_ACCESS, &oa, NULL, NULL, HwWorkerThread, NULL))) {
        if (!NT_SUCCESS(ObReferenceObjectByHandle(hThread, THREAD_ALL_ACCESS, *PsThreadType, KernelMode,
                                                  (PVOID *)&g_Hw.WorkerThread, NULL))) {
            g_Hw.WorkerThread = NULL;
        }
        ZwClose(hThread);
    }

    g_Hw.Initialized = TRUE;
    SprdAudLogVal(L"HwInitOk", 1);
    return STATUS_SUCCESS;
}

void SprdAudHwFeedPcm(const SHORT *StereoPcm, ULONG Frames)
{
    KIRQL irql;
    ULONG i, gL, gR;

    if (StereoPcm == NULL || Frames == 0)
        return;

    KeAcquireSpinLock(&g_Hw.FeedLock, &irql);
    g_Hw.FramesFed += Frames;
    if (!g_Hw.HwStreamActive || g_Hw.Vbc == NULL) {
        KeReleaseSpinLock(&g_Hw.FeedLock, irql);
        return;
    }
    gL = g_Hw.Muted ? 0 : g_Hw.GainQ8[0];
    gR = g_Hw.Muted ? 0 : g_Hw.GainQ8[1];

    for (i = 0; i < Frames; i++) {
        if ((Rd32(g_Hw.Vbc, VBC_AUDPLY_FIFO0_ST) & VBC_FIFO_FULL_BIT) != 0) {
            g_Hw.FifoFullDrops += (Frames - i);
            break;
        }
        LONG l = ((LONG)StereoPcm[2 * i]     * (LONG)gL) >> 8;
        LONG r = ((LONG)StereoPcm[2 * i + 1] * (LONG)gR) >> 8;
        Wr32(g_Hw.Vbc, VBC_AUDPLY_FIFO_WR0, (ULONG)(USHORT)(SHORT)l);
        Wr32(g_Hw.Vbc, VBC_AUDPLY_FIFO_WR1, (ULONG)(USHORT)(SHORT)r);
        g_Hw.FifoWrites++;
    }
    KeReleaseSpinLock(&g_Hw.FeedLock, irql);
}

void SprdAudHwCleanup(void)
{
    if (!g_Hw.Initialized)
        return;
    if (g_Hw.WorkerThread != NULL) {
        PKTHREAD t = g_Hw.WorkerThread;
        g_Hw.WorkerStop = TRUE;
        KeSetEvent(&g_Hw.StateEvent, IO_NO_INCREMENT, FALSE);
        KeWaitForSingleObject(t, Executive, KernelMode, FALSE, NULL);
        g_Hw.WorkerThread = NULL;
        ObDereferenceObject(t);
    } else if (g_Hw.CurRun) {
        HwStopStreamInternal();
        g_Hw.CurRun = 0;
    }
    if (g_Hw.DigCodec) { MmUnmapIoSpace(g_Hw.DigCodec, 0x1000); g_Hw.DigCodec = NULL; }
    if (g_Hw.Vbc)      { MmUnmapIoSpace(g_Hw.Vbc,      0x1000); g_Hw.Vbc = NULL; }
    if (g_Hw.AgcpAhb)  { MmUnmapIoSpace(g_Hw.AgcpAhb,  0x2000); g_Hw.AgcpAhb = NULL; }
    if (g_Hw.Gpio)     { MmUnmapIoSpace(g_Hw.Gpio,     0x1000); g_Hw.Gpio = NULL; }
    if (g_Hw.AdiSlave) { MmUnmapIoSpace(g_Hw.AdiSlave, 0x2000); g_Hw.AdiSlave = NULL; }
    if (g_Hw.Adi)      { MmUnmapIoSpace(g_Hw.Adi,      0x1000); g_Hw.Adi = NULL; }
    if (g_Hw.Shm)      { MmUnmapIoSpace(g_Hw.Shm, AUD_SHM_MAP_SIZE); g_Hw.Shm = NULL; }
    if (g_Hw.MboxOut)  { MmUnmapIoSpace(g_Hw.MboxOut,  0x1000); g_Hw.MboxOut = NULL; }
    if (g_Hw.MboxIn)   { MmUnmapIoSpace(g_Hw.MboxIn,   0x1000); g_Hw.MboxIn = NULL; }
    if (g_Hw.Pmu)      { MmUnmapIoSpace(g_Hw.Pmu,      0x1000); g_Hw.Pmu = NULL; }
    if (g_Hw.Aon)      { MmUnmapIoSpace(g_Hw.Aon,      0x2000); g_Hw.Aon = NULL; }
    g_Hw.AgcpReady = FALSE;
    g_Hw.Initialized = FALSE;
}
