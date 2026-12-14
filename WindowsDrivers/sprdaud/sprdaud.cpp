/*
 * sprdaud.cpp - Windows 11 ARM64 PortCls WaveRT Audio Driver for Unisoc UMS9230
 * (Infinix Smart 8 / X6525, ACPI\SPRD0A03).
 *
 * Exposes a real Windows Speakers playback endpoint (48 kHz 16-bit Stereo) with
 * Volume + Mute topology controls (un-greying Windows 11 Quick Settings Volume)
 * and streams circular WaveRT PCM into sprdaud_hw.c.
 */
#include <initguid.h>
#include <ntddk.h>
#include <portcls.h>
#include <ks.h>
#include <ksmedia.h>
#include "sprdaud_hw.h"

#define AUD_POOL_TAG 'duAS'

void* __cdecl operator new(size_t sz, POOL_TYPE pool, ULONG tag)
{
    UNREFERENCED_PARAMETER(pool);
    return ExAllocatePool2(POOL_FLAG_NON_PAGED, sz ? sz : 1, tag);
}

void __cdecl operator delete(void* p) noexcept
{
    if (p) ExFreePoolWithTag(p, AUD_POOL_TAG);
}

void __cdecl operator delete(void* p, size_t sz) noexcept
{
    UNREFERENCED_PARAMETER(sz);
    if (p) ExFreePoolWithTag(p, AUD_POOL_TAG);
}

extern "C" int __cdecl _purecall(void)
{
    return 0;
}

#define IMPLEMENT_IUNKNOWN(ClassName) \
    volatile LONG m_RefCount; \
    STDMETHODIMP_(ULONG) AddRef(void) { return (ULONG)InterlockedIncrement(&m_RefCount); } \
    STDMETHODIMP_(ULONG) Release(void) { \
        ULONG r = (ULONG)InterlockedDecrement(&m_RefCount); \
        if (r == 0) delete this; \
        return r; \
    }

static PDRIVER_OBJECT g_DriverObj = NULL;
static PDEVICE_OBJECT g_DevObj = NULL;
static PDRIVER_UNLOAD g_PcUnload = NULL;

/* =========================================================================
 *  Topology Miniport: WaveIn Bridge -> Master Volume -> Master Mute -> Speaker
 * ========================================================================= */

enum {
    TOPO_PIN_WAVEOUT_SRC = 0,
    TOPO_PIN_SPEAKER_OUT = 1,
    TOPO_PIN_COUNT       = 2
};

enum {
    TOPO_NODE_VOLUME = 0,
    TOPO_NODE_MUTE   = 1,
    TOPO_NODE_COUNT  = 2
};

static NTSTATUS NTAPI TopoPropertyHandler(PPCPROPERTY_REQUEST Req)
{
    if (Req == NULL)
        return STATUS_INVALID_PARAMETER;

    if (IsEqualGUIDAligned(*Req->PropertyItem->Set, KSPROPSETID_Audio)) {
        if (Req->Node == TOPO_NODE_VOLUME && Req->PropertyItem->Id == KSPROPERTY_AUDIO_VOLUMELEVEL) {
            if (Req->Verb & KSPROPERTY_TYPE_BASICSUPPORT) {
                if (Req->ValueSize < sizeof(KSPROPERTY_DESCRIPTION)) {
                    Req->ValueSize = sizeof(KSPROPERTY_DESCRIPTION) + sizeof(KSPROPERTY_MEMBERSHEADER) + sizeof(KSPROPERTY_STEPPING_LONG);
                    return STATUS_BUFFER_OVERFLOW;
                }
                ULONG fullSize = sizeof(KSPROPERTY_DESCRIPTION) + sizeof(KSPROPERTY_MEMBERSHEADER) + sizeof(KSPROPERTY_STEPPING_LONG);
                PKSPROPERTY_DESCRIPTION desc = (PKSPROPERTY_DESCRIPTION)Req->Value;
                desc->AccessFlags = KSPROPERTY_TYPE_GET | KSPROPERTY_TYPE_SET | KSPROPERTY_TYPE_BASICSUPPORT;
                desc->DescriptionSize = fullSize;
                desc->PropTypeSet.Set = KSPROPTYPESETID_General;
                desc->PropTypeSet.Id = VT_I4;
                desc->PropTypeSet.Flags = 0;
                desc->MembersListCount = 1;
                desc->Reserved = 0;
                if (Req->ValueSize >= fullSize) {
                    PKSPROPERTY_MEMBERSHEADER hdr = (PKSPROPERTY_MEMBERSHEADER)(desc + 1);
                    hdr->MembersFlags = KSPROPERTY_MEMBER_STEPPEDRANGES;
                    hdr->MembersSize = sizeof(KSPROPERTY_STEPPING_LONG);
                    hdr->MembersCount = 1;
                    hdr->Flags = 0;
                    PKSPROPERTY_STEPPING_LONG step = (PKSPROPERTY_STEPPING_LONG)(hdr + 1);
                    step->SteppingDelta = 0x8000;          /* 0.5 dB */
                    step->Reserved = 0;
                    step->Bounds.SignedMinimum = -96 * 65536;
                    step->Bounds.SignedMaximum = 0;
                    Req->ValueSize = fullSize;
                } else {
                    Req->ValueSize = sizeof(KSPROPERTY_DESCRIPTION);
                }
                return STATUS_SUCCESS;
            }
            ULONG ch = 0;
            if (Req->InstanceSize >= sizeof(LONG)) {
                LONG idx = *(PLONG)Req->Instance;
                if (idx == 1) ch = 1;
            }
            if (Req->ValueSize < sizeof(LONG))
                return STATUS_BUFFER_TOO_SMALL;
            if (Req->Verb & KSPROPERTY_TYPE_GET) {
                *(PLONG)Req->Value = SprdAudHwGetVolume(ch);
                Req->ValueSize = sizeof(LONG);
                return STATUS_SUCCESS;
            }
            if (Req->Verb & KSPROPERTY_TYPE_SET) {
                LONG db = *(PLONG)Req->Value;
                if (Req->InstanceSize >= sizeof(LONG) && *(PLONG)Req->Instance == -1) {
                    SprdAudHwSetVolume(0, db);
                    SprdAudHwSetVolume(1, db);
                } else {
                    SprdAudHwSetVolume(ch, db);
                }
                return STATUS_SUCCESS;
            }
        }
        if (Req->Node == TOPO_NODE_MUTE && Req->PropertyItem->Id == KSPROPERTY_AUDIO_MUTE) {
            if (Req->Verb & KSPROPERTY_TYPE_BASICSUPPORT) {
                if (Req->ValueSize >= sizeof(KSPROPERTY_DESCRIPTION)) {
                    PKSPROPERTY_DESCRIPTION desc = (PKSPROPERTY_DESCRIPTION)Req->Value;
                    desc->AccessFlags = KSPROPERTY_TYPE_GET | KSPROPERTY_TYPE_SET | KSPROPERTY_TYPE_BASICSUPPORT;
                    desc->DescriptionSize = sizeof(KSPROPERTY_DESCRIPTION);
                    desc->PropTypeSet.Set = KSPROPTYPESETID_General;
                    desc->PropTypeSet.Id = VT_BOOL;
                    desc->PropTypeSet.Flags = 0;
                    desc->MembersListCount = 0;
                    desc->Reserved = 0;
                    Req->ValueSize = sizeof(KSPROPERTY_DESCRIPTION);
                    return STATUS_SUCCESS;
                }
                if (Req->ValueSize >= sizeof(ULONG)) {
                    *(PULONG)Req->Value = KSPROPERTY_TYPE_GET | KSPROPERTY_TYPE_SET | KSPROPERTY_TYPE_BASICSUPPORT;
                    Req->ValueSize = sizeof(ULONG);
                    return STATUS_SUCCESS;
                }
                Req->ValueSize = sizeof(KSPROPERTY_DESCRIPTION);
                return STATUS_BUFFER_OVERFLOW;
            }
            if (Req->ValueSize < sizeof(BOOL))
                return STATUS_BUFFER_TOO_SMALL;
            if (Req->Verb & KSPROPERTY_TYPE_GET) {
                *(PBOOL)Req->Value = SprdAudHwGetMute() ? TRUE : FALSE;
                Req->ValueSize = sizeof(BOOL);
                return STATUS_SUCCESS;
            }
            if (Req->Verb & KSPROPERTY_TYPE_SET) {
                SprdAudHwSetMute((*(PBOOL)Req->Value) != 0);
                return STATUS_SUCCESS;
            }
        }
        if (Req->PropertyItem->Id == KSPROPERTY_AUDIO_CPU_RESOURCES) {
            if (Req->ValueSize < sizeof(ULONG))
                return STATUS_BUFFER_TOO_SMALL;
            *(PULONG)Req->Value = KSAUDIO_CPU_RESOURCES_NOT_HOST_CPU;
            Req->ValueSize = sizeof(ULONG);
            return STATUS_SUCCESS;
        }
    }

    if (IsEqualGUIDAligned(*Req->PropertyItem->Set, KSPROPSETID_Jack)) {
        if (Req->PropertyItem->Id == KSPROPERTY_JACK_DESCRIPTION) {
            ULONG need = sizeof(KSMULTIPLE_ITEM) + sizeof(KSJACK_DESCRIPTION);
            if (Req->ValueSize == 0) {
                Req->ValueSize = need;
                return STATUS_BUFFER_OVERFLOW;
            }
            if (Req->ValueSize < need)
                return STATUS_BUFFER_TOO_SMALL;
            PKSMULTIPLE_ITEM mi = (PKSMULTIPLE_ITEM)Req->Value;
            mi->Size = need;
            mi->Count = 1;
            PKSJACK_DESCRIPTION jd = (PKSJACK_DESCRIPTION)(mi + 1);
            RtlZeroMemory(jd, sizeof(*jd));
            jd->ChannelMapping = KSAUDIO_SPEAKER_STEREO;
            jd->Color = 0x00000000;
            jd->ConnectionType = eConnTypeAtapiInternal;
            jd->GeoLocation = eGeoLocRear;
            jd->GenLocation = eGenLocPrimaryBox;
            jd->PortConnection = ePortConnIntegratedDevice;
            jd->IsConnected = TRUE;
            Req->ValueSize = need;
            return STATUS_SUCCESS;
        }
    }

    return STATUS_INVALID_DEVICE_REQUEST;
}

static PCPROPERTY_ITEM g_TopoVolProps[] = {
    { &KSPROPSETID_Audio, KSPROPERTY_AUDIO_VOLUMELEVEL,
      KSPROPERTY_TYPE_GET | KSPROPERTY_TYPE_SET | KSPROPERTY_TYPE_BASICSUPPORT, TopoPropertyHandler },
    { &KSPROPSETID_Audio, KSPROPERTY_AUDIO_CPU_RESOURCES,
      KSPROPERTY_TYPE_GET, TopoPropertyHandler },
};
DEFINE_PCAUTOMATION_TABLE_PROP(g_TopoVolAuto, g_TopoVolProps);

static PCPROPERTY_ITEM g_TopoMuteProps[] = {
    { &KSPROPSETID_Audio, KSPROPERTY_AUDIO_MUTE,
      KSPROPERTY_TYPE_GET | KSPROPERTY_TYPE_SET | KSPROPERTY_TYPE_BASICSUPPORT, TopoPropertyHandler },
    { &KSPROPSETID_Audio, KSPROPERTY_AUDIO_CPU_RESOURCES,
      KSPROPERTY_TYPE_GET, TopoPropertyHandler },
};
DEFINE_PCAUTOMATION_TABLE_PROP(g_TopoMuteAuto, g_TopoMuteProps);

static PCPROPERTY_ITEM g_TopoFilterProps[] = {
    { &KSPROPSETID_Jack, KSPROPERTY_JACK_DESCRIPTION,
      KSPROPERTY_TYPE_GET, TopoPropertyHandler },
};
DEFINE_PCAUTOMATION_TABLE_PROP(g_TopoFilterAuto, g_TopoFilterProps);

static KSDATARANGE g_TopoBridgeRange = {
    sizeof(KSDATARANGE), 0, 0, 0,
    STATICGUIDOF(KSDATAFORMAT_TYPE_AUDIO),
    STATICGUIDOF(KSDATAFORMAT_SUBTYPE_ANALOG),
    STATICGUIDOF(KSDATAFORMAT_SPECIFIER_NONE)
};
static PKSDATARANGE g_TopoBridgeRanges[] = { &g_TopoBridgeRange };

static PCPIN_DESCRIPTOR g_TopoPins[TOPO_PIN_COUNT] = {
    {
        0, 0, 0, NULL,
        {
            0, NULL, 0, NULL,
            SIZEOF_ARRAY(g_TopoBridgeRanges), g_TopoBridgeRanges,
            KSPIN_DATAFLOW_IN, KSPIN_COMMUNICATION_NONE,
            &KSCATEGORY_AUDIO, NULL, 0
        }
    },
    {
        0, 0, 0, NULL,
        {
            0, NULL, 0, NULL,
            SIZEOF_ARRAY(g_TopoBridgeRanges), g_TopoBridgeRanges,
            KSPIN_DATAFLOW_OUT, KSPIN_COMMUNICATION_NONE,
            &KSNODETYPE_SPEAKER, NULL, 0
        }
    }
};

static PCNODE_DESCRIPTOR g_TopoNodes[TOPO_NODE_COUNT] = {
    { 0, &g_TopoVolAuto,  &KSNODETYPE_VOLUME, NULL },
    { 0, &g_TopoMuteAuto, &KSNODETYPE_MUTE,   NULL }
};

static PCCONNECTION_DESCRIPTOR g_TopoConns[] = {
    { PCFILTER_NODE,    TOPO_PIN_WAVEOUT_SRC, TOPO_NODE_VOLUME, 1 },
    { TOPO_NODE_VOLUME, 0,                    TOPO_NODE_MUTE,   1 },
    { TOPO_NODE_MUTE,   0,                    PCFILTER_NODE,    TOPO_PIN_SPEAKER_OUT }
};

static PCFILTER_DESCRIPTOR g_TopoDesc = {
    0, &g_TopoFilterAuto,
    sizeof(PCPIN_DESCRIPTOR),  SIZEOF_ARRAY(g_TopoPins),  g_TopoPins,
    sizeof(PCNODE_DESCRIPTOR), SIZEOF_ARRAY(g_TopoNodes), g_TopoNodes,
    SIZEOF_ARRAY(g_TopoConns), g_TopoConns,
    0, NULL
};

class CMiniportTopology : public IMiniportTopology
{
public:
    IMPLEMENT_IUNKNOWN(CMiniportTopology);
    CMiniportTopology() : m_RefCount(0) {}
    virtual ~CMiniportTopology() {}

    STDMETHODIMP QueryInterface(REFIID riid, PVOID *ppv)
    {
        if (IsEqualGUIDAligned(riid, IID_IUnknown) ||
            IsEqualGUIDAligned(riid, IID_IMiniport) ||
            IsEqualGUIDAligned(riid, IID_IMiniportTopology)) {
            *ppv = (IMiniportTopology *)this;
            AddRef();
            return STATUS_SUCCESS;
        }
        *ppv = NULL;
        return STATUS_NOINTERFACE;
    }

    STDMETHODIMP Init(PUNKNOWN UnknownAdapter, PRESOURCELIST ResourceList, PPORTTOPOLOGY Port)
    {
        UNREFERENCED_PARAMETER(UnknownAdapter);
        UNREFERENCED_PARAMETER(ResourceList);
        UNREFERENCED_PARAMETER(Port);
        return STATUS_SUCCESS;
    }
    STDMETHODIMP GetDescription(PPCFILTER_DESCRIPTOR *Description)
    {
        *Description = &g_TopoDesc;
        return STATUS_SUCCESS;
    }
    STDMETHODIMP DataRangeIntersection(ULONG PinId, PKSDATARANGE ClientRange,
                                       PKSDATARANGE MyRange, ULONG OutputBufferLength,
                                       PVOID ResultantFormat, PULONG ResultantFormatLength)
    {
        UNREFERENCED_PARAMETER(PinId);
        UNREFERENCED_PARAMETER(MyRange);
        if (ClientRange == NULL || ResultantFormatLength == NULL)
            return STATUS_INVALID_PARAMETER;
        if (!IsEqualGUIDAligned(ClientRange->MajorFormat, KSDATAFORMAT_TYPE_AUDIO) &&
            !IsEqualGUIDAligned(ClientRange->MajorFormat, KSDATAFORMAT_TYPE_WILDCARD))
            return STATUS_NO_MATCH;
        if (!IsEqualGUIDAligned(ClientRange->SubFormat, KSDATAFORMAT_SUBTYPE_PCM) &&
            !IsEqualGUIDAligned(ClientRange->SubFormat, KSDATAFORMAT_SUBTYPE_WILDCARD))
            return STATUS_NO_MATCH;

        ULONG need = sizeof(KSDATAFORMAT_WAVEFORMATEX);
        *ResultantFormatLength = need;
        if (OutputBufferLength == 0)
            return STATUS_BUFFER_OVERFLOW;
        if (OutputBufferLength < need || ResultantFormat == NULL)
            return STATUS_BUFFER_TOO_SMALL;

        PKSDATAFORMAT_WAVEFORMATEX out = (PKSDATAFORMAT_WAVEFORMATEX)ResultantFormat;
        RtlZeroMemory(out, need);
        out->DataFormat.FormatSize = need;
        out->DataFormat.SampleSize = 4;
        out->DataFormat.MajorFormat = KSDATAFORMAT_TYPE_AUDIO;
        out->DataFormat.SubFormat = KSDATAFORMAT_SUBTYPE_PCM;
        out->DataFormat.Specifier = KSDATAFORMAT_SPECIFIER_WAVEFORMATEX;
        out->WaveFormatEx.wFormatTag = WAVE_FORMAT_PCM;
        out->WaveFormatEx.nChannels = 2;
        out->WaveFormatEx.nSamplesPerSec = 48000;
        out->WaveFormatEx.wBitsPerSample = 16;
        out->WaveFormatEx.nBlockAlign = 4;
        out->WaveFormatEx.nAvgBytesPerSec = 48000 * 4;
        out->WaveFormatEx.cbSize = 0;
        return STATUS_SUCCESS;
    }
};

/* =========================================================================
 *  WaveRT Miniport & Stream: 48 kHz, 16-bit, Stereo PCM Circular Buffer
 * ========================================================================= */

enum {
    WAVE_PIN_HOST_IN    = 0,
    WAVE_PIN_BRIDGE_OUT = 1,
    WAVE_PIN_COUNT      = 2
};

static KSDATARANGE_AUDIO g_WavePcmRanges[] = {
    {
        {
            sizeof(KSDATARANGE_AUDIO), 0, 0, 0,
            STATICGUIDOF(KSDATAFORMAT_TYPE_AUDIO),
            STATICGUIDOF(KSDATAFORMAT_SUBTYPE_PCM),
            STATICGUIDOF(KSDATAFORMAT_SPECIFIER_WAVEFORMATEX)
        },
        2,      /* Max channels: stereo */
        16, 16, /* 16-bit PCM */
        48000, 48000 /* 48 kHz */
    }
};
static PKSDATARANGE g_WaveHostRanges[] = { (PKSDATARANGE)&g_WavePcmRanges[0] };

static PCPIN_DESCRIPTOR g_WavePins[WAVE_PIN_COUNT] = {
    {
        1, 1, 0, NULL,
        {
            0, NULL, 0, NULL,
            SIZEOF_ARRAY(g_WaveHostRanges), g_WaveHostRanges,
            KSPIN_DATAFLOW_IN, KSPIN_COMMUNICATION_SINK,
            &KSCATEGORY_AUDIO, NULL, 0
        }
    },
    {
        0, 0, 0, NULL,
        {
            0, NULL, 0, NULL,
            SIZEOF_ARRAY(g_TopoBridgeRanges), g_TopoBridgeRanges,
            KSPIN_DATAFLOW_OUT, KSPIN_COMMUNICATION_NONE,
            &KSCATEGORY_AUDIO, NULL, 0
        }
    }
};

static PCNODE_DESCRIPTOR g_WaveNodes[] = {
    { 0, NULL, &KSNODETYPE_DAC, NULL }
};

static PCCONNECTION_DESCRIPTOR g_WaveConns[] = {
    { PCFILTER_NODE, WAVE_PIN_HOST_IN, 0,             1 },
    { 0,             0,                PCFILTER_NODE, WAVE_PIN_BRIDGE_OUT }
};

static PCFILTER_DESCRIPTOR g_WaveDesc = {
    0, NULL,
    sizeof(PCPIN_DESCRIPTOR),  SIZEOF_ARRAY(g_WavePins),  g_WavePins,
    sizeof(PCNODE_DESCRIPTOR), SIZEOF_ARRAY(g_WaveNodes), g_WaveNodes,
    SIZEOF_ARRAY(g_WaveConns), g_WaveConns,
    0, NULL
};

class CMiniportWaveRTStream : public IMiniportWaveRTStream
{
private:
    KSPIN_LOCK        m_StreamLock;
    PPORTWAVERTSTREAM m_PortStream;
    PMDL              m_Mdl;
    PUCHAR            m_Buf;
    ULONG             m_BufSize;
    KSSTATE           m_State;
    PEX_TIMER         m_Timer;
    volatile LONG     m_InTimer;
    ULONG64           m_StartQpc;
    ULONG64           m_PerfFreq;
    ULONG             m_ReadPos;
    ULONG             m_SampleRate;
    ULONG             m_Channels;
    ULONG             m_BitsPerSample;

    static VOID NTAPI TimerCb(PEX_TIMER Timer, PVOID Context)
    {
        UNREFERENCED_PARAMETER(Timer);
        CMiniportWaveRTStream *s = (CMiniportWaveRTStream *)Context;
        KIRQL irql;
        BOOLEAN rearm = FALSE;

        InterlockedIncrement(&s->m_InTimer);
        KeAcquireSpinLock(&s->m_StreamLock, &irql);
        if (s->m_State == KSSTATE_RUN && s->m_Buf != NULL && s->m_BufSize >= 4) {
            ULONG curPos = s->ComputePlayOffset();
            ULONG avail = (curPos >= s->m_ReadPos)
                        ? (curPos - s->m_ReadPos)
                        : (s->m_BufSize - s->m_ReadPos + curPos);
            /* Cap per-tick feed to 240 frames (960 bytes = 5 ms), keeping well
             * inside the 256-sample VBC AP FIFO depth. */
            if (avail > 960) {
                s->m_ReadPos = (curPos + s->m_BufSize - 960) % s->m_BufSize;
                avail = 960;
            }
            avail &= ~3U;
            while (avail >= 4) {
                ULONG chunk = s->m_BufSize - s->m_ReadPos;
                if (chunk > avail) chunk = avail;
                chunk &= ~3U;
                if (chunk == 0) break;
                SprdAudHwFeedPcm((const SHORT *)(s->m_Buf + s->m_ReadPos), chunk / 4);
                s->m_ReadPos = (s->m_ReadPos + chunk) % s->m_BufSize;
                avail -= chunk;
            }
            rearm = (s->m_Timer != NULL);
        }
        KeReleaseSpinLock(&s->m_StreamLock, irql);

        if (rearm) {
            EXT_SET_PARAMETERS sp;
            ExInitializeSetTimerParameters(&sp);
            ExSetTimer(s->m_Timer, -20000LL, 0, &sp); /* next 2 ms tick (96 frames << 256-sample VBC FIFO) */
        }
        InterlockedDecrement(&s->m_InTimer);
    }

    void WaitTimerIdle(void)
    {
        if (m_Timer)
            ExCancelTimer(m_Timer, NULL);
        if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
            LARGE_INTEGER d;
            d.QuadPart = -10000LL; /* 1 ms */
            while (InterlockedCompareExchange(&m_InTimer, 0, 0) != 0)
                KeDelayExecutionThread(KernelMode, FALSE, &d);
        }
    }

    ULONG ComputePlayOffset(void)
    {
        if (m_State != KSSTATE_RUN || m_BufSize == 0 || m_PerfFreq == 0)
            return m_ReadPos;
        LARGE_INTEGER now = KeQueryPerformanceCounter(NULL);
        ULONG64 elapsed = (ULONG64)now.QuadPart - m_StartQpc;
        ULONG64 frames = (elapsed * m_SampleRate) / m_PerfFreq;
        return (ULONG)((frames * 4ULL) % m_BufSize);
    }

public:
    IMPLEMENT_IUNKNOWN(CMiniportWaveRTStream);

    CMiniportWaveRTStream() : m_RefCount(0),
        m_PortStream(NULL), m_Mdl(NULL), m_Buf(NULL), m_BufSize(0),
        m_State(KSSTATE_STOP), m_Timer(NULL), m_InTimer(0),
        m_StartQpc(0), m_PerfFreq(0), m_ReadPos(0),
        m_SampleRate(48000), m_Channels(2), m_BitsPerSample(16)
    {
        LARGE_INTEGER f;
        KeInitializeSpinLock(&m_StreamLock);
        KeQueryPerformanceCounter(&f);
        m_PerfFreq = (ULONG64)f.QuadPart;
    }

    virtual ~CMiniportWaveRTStream()
    {
        SetState(KSSTATE_STOP);
        WaitTimerIdle();
        if (m_Timer) {
            ExDeleteTimer(m_Timer, TRUE, TRUE, NULL);
            m_Timer = NULL;
        }
        if (m_PortStream) {
            m_PortStream->Release();
            m_PortStream = NULL;
        }
    }

    NTSTATUS Init(PPORTWAVERTSTREAM PortStream, PKSDATAFORMAT DataFormat)
    {
        m_PortStream = PortStream;
        m_PortStream->AddRef();

        if (DataFormat && DataFormat->FormatSize >= sizeof(KSDATAFORMAT_WAVEFORMATEX)) {
            PKSDATAFORMAT_WAVEFORMATEX wf = (PKSDATAFORMAT_WAVEFORMATEX)DataFormat;
            m_SampleRate = wf->WaveFormatEx.nSamplesPerSec;
            m_Channels = wf->WaveFormatEx.nChannels;
            m_BitsPerSample = wf->WaveFormatEx.wBitsPerSample;
        }
        m_Timer = ExAllocateTimer(TimerCb, this, EX_TIMER_HIGH_RESOLUTION);
        return STATUS_SUCCESS;
    }

    STDMETHODIMP AllocateAudioBuffer(ULONG RequestedSize, PMDL *AudioBufferMdl,
                                     ULONG *ActualSize, ULONG *OffsetFromFirstPage,
                                     MEMORY_CACHING_TYPE *CacheType)
    {
        ULONG sz = RequestedSize;
        if (sz < 16384) sz = 16384;
        if (sz > 65536) sz = 65536;
        sz = (sz + PAGE_SIZE - 1) & ~(PAGE_SIZE - 1);

        PHYSICAL_ADDRESS high;
        high.QuadPart = 0xFFFFFFFFLL;
        PMDL mdl = m_PortStream->AllocatePagesForMdl(high, sz);
        if (mdl == NULL)
            return STATUS_INSUFFICIENT_RESOURCES;

        PVOID va = m_PortStream->MapAllocatedPages(mdl, MmCached);
        if (va == NULL) {
            m_PortStream->FreePagesFromMdl(mdl);
            return STATUS_INSUFFICIENT_RESOURCES;
        }
        RtlZeroMemory(va, sz);

        m_Mdl = mdl;
        m_Buf = (PUCHAR)va;
        m_BufSize = sz;
        m_ReadPos = 0;

        *AudioBufferMdl = mdl;
        *ActualSize = sz;
        *OffsetFromFirstPage = 0;
        *CacheType = MmCached;
        return STATUS_SUCCESS;
    }

    STDMETHODIMP_(VOID) FreeAudioBuffer(PMDL AudioBufferMdl, ULONG BufferSize)
    {
        KIRQL irql;
        PUCHAR oldBuf;
        UNREFERENCED_PARAMETER(BufferSize);

        SetState(KSSTATE_STOP);
        KeAcquireSpinLock(&m_StreamLock, &irql);
        oldBuf = m_Buf;
        m_Buf = NULL;
        m_BufSize = 0;
        KeReleaseSpinLock(&m_StreamLock, irql);
        WaitTimerIdle();

        if (oldBuf && AudioBufferMdl) {
            m_PortStream->UnmapAllocatedPages(oldBuf, AudioBufferMdl);
        }
        if (AudioBufferMdl) {
            m_PortStream->FreePagesFromMdl(AudioBufferMdl);
            if (m_Mdl == AudioBufferMdl) m_Mdl = NULL;
        }
    }

    STDMETHODIMP_(VOID) GetHWLatency(PKSRTAUDIO_HWLATENCY Latency)
    {
        Latency->FifoSize = 512;
        Latency->ChipsetDelay = 0;
        Latency->CodecDelay = 5;
    }

    STDMETHODIMP GetPositionRegister(PKSRTAUDIO_HWREGISTER Register)
    {
        UNREFERENCED_PARAMETER(Register);
        return STATUS_UNSUCCESSFUL;
    }

    STDMETHODIMP GetClockRegister(PKSRTAUDIO_HWREGISTER Register)
    {
        UNREFERENCED_PARAMETER(Register);
        return STATUS_UNSUCCESSFUL;
    }

    STDMETHODIMP SetFormat(PKSDATAFORMAT DataFormat)
    {
        if (DataFormat && DataFormat->FormatSize >= sizeof(KSDATAFORMAT_WAVEFORMATEX)) {
            PKSDATAFORMAT_WAVEFORMATEX wf = (PKSDATAFORMAT_WAVEFORMATEX)DataFormat;
            if (wf->WaveFormatEx.nSamplesPerSec != 48000 ||
                wf->WaveFormatEx.nChannels != 2 ||
                wf->WaveFormatEx.wBitsPerSample != 16)
                return STATUS_INVALID_PARAMETER;
        }
        return STATUS_SUCCESS;
    }

    STDMETHODIMP SetState(KSSTATE State)
    {
        KIRQL irql;
        KSSTATE prev;

        KeAcquireSpinLock(&m_StreamLock, &irql);
        prev = m_State;
        m_State = State;
        if (State == KSSTATE_RUN && prev != KSSTATE_RUN) {
            LARGE_INTEGER now = KeQueryPerformanceCounter(NULL);
            m_StartQpc = (ULONG64)now.QuadPart;
            m_ReadPos = 0;
        }
        KeReleaseSpinLock(&m_StreamLock, irql);

        if (State == KSSTATE_RUN && prev != KSSTATE_RUN) {
            SprdAudHwRequestStream(TRUE, m_SampleRate, m_Channels, m_BitsPerSample);
            if (m_Timer) {
                EXT_SET_PARAMETERS sp;
                ExInitializeSetTimerParameters(&sp);
                ExSetTimer(m_Timer, -20000LL, 0, &sp);
            }
        } else if (State != KSSTATE_RUN && prev == KSSTATE_RUN) {
            if (m_Timer)
                ExCancelTimer(m_Timer, NULL);
            SprdAudHwRequestStream(FALSE, 0, 0, 0);
        }
        return STATUS_SUCCESS;
    }

    STDMETHODIMP GetPosition(PKSAUDIO_POSITION Position)
    {
        ULONG play = ComputePlayOffset();
        Position->PlayOffset = play;
        Position->WriteOffset = m_BufSize ? ((play + 1920) % m_BufSize) : 0;
        return STATUS_SUCCESS;
    }
    STDMETHODIMP QueryInterface(REFIID riid, PVOID *ppv)
    {
        if (IsEqualGUIDAligned(riid, IID_IUnknown) ||
            IsEqualGUIDAligned(riid, IID_IMiniportWaveRTStream)) {
            *ppv = (IMiniportWaveRTStream *)this;
            AddRef();
            return STATUS_SUCCESS;
        }
        *ppv = NULL;
        return STATUS_NOINTERFACE;
    }
};

class CMiniportWaveRT : public IMiniportWaveRT
{
public:
    IMPLEMENT_IUNKNOWN(CMiniportWaveRT);
    CMiniportWaveRT() : m_RefCount(0) {}
    virtual ~CMiniportWaveRT() {}

    STDMETHODIMP QueryInterface(REFIID riid, PVOID *ppv)
    {
        if (IsEqualGUIDAligned(riid, IID_IUnknown) ||
            IsEqualGUIDAligned(riid, IID_IMiniport) ||
            IsEqualGUIDAligned(riid, IID_IMiniportWaveRT)) {
            *ppv = (IMiniportWaveRT *)this;
            AddRef();
            return STATUS_SUCCESS;
        }
        *ppv = NULL;
        return STATUS_NOINTERFACE;
    }

    STDMETHODIMP Init(PUNKNOWN UnknownAdapter, PRESOURCELIST ResourceList, PPORTWAVERT Port)
    {
        UNREFERENCED_PARAMETER(UnknownAdapter);
        UNREFERENCED_PARAMETER(ResourceList);
        UNREFERENCED_PARAMETER(Port);
        return STATUS_SUCCESS;
    }
    STDMETHODIMP GetDescription(PPCFILTER_DESCRIPTOR *Description)
    {
        *Description = &g_WaveDesc;
        return STATUS_SUCCESS;
    }
    STDMETHODIMP DataRangeIntersection(ULONG PinId, PKSDATARANGE ClientRange,
                                       PKSDATARANGE MyRange, ULONG OutputBufferLength,
                                       PVOID ResultantFormat, PULONG ResultantFormatLength)
    {
        UNREFERENCED_PARAMETER(PinId);
        UNREFERENCED_PARAMETER(MyRange);
        if (ClientRange == NULL || ResultantFormatLength == NULL)
            return STATUS_INVALID_PARAMETER;
        if (!IsEqualGUIDAligned(ClientRange->MajorFormat, KSDATAFORMAT_TYPE_AUDIO) &&
            !IsEqualGUIDAligned(ClientRange->MajorFormat, KSDATAFORMAT_TYPE_WILDCARD))
            return STATUS_NO_MATCH;
        if (!IsEqualGUIDAligned(ClientRange->SubFormat, KSDATAFORMAT_SUBTYPE_PCM) &&
            !IsEqualGUIDAligned(ClientRange->SubFormat, KSDATAFORMAT_SUBTYPE_WILDCARD))
            return STATUS_NO_MATCH;

        ULONG need = sizeof(KSDATAFORMAT_WAVEFORMATEX);
        *ResultantFormatLength = need;
        if (OutputBufferLength == 0)
            return STATUS_BUFFER_OVERFLOW;
        if (OutputBufferLength < need || ResultantFormat == NULL)
            return STATUS_BUFFER_TOO_SMALL;

        PKSDATAFORMAT_WAVEFORMATEX out = (PKSDATAFORMAT_WAVEFORMATEX)ResultantFormat;
        RtlZeroMemory(out, need);
        out->DataFormat.FormatSize = need;
        out->DataFormat.SampleSize = 4;
        out->DataFormat.MajorFormat = KSDATAFORMAT_TYPE_AUDIO;
        out->DataFormat.SubFormat = KSDATAFORMAT_SUBTYPE_PCM;
        out->DataFormat.Specifier = KSDATAFORMAT_SPECIFIER_WAVEFORMATEX;
        out->WaveFormatEx.wFormatTag = WAVE_FORMAT_PCM;
        out->WaveFormatEx.nChannels = 2;
        out->WaveFormatEx.nSamplesPerSec = 48000;
        out->WaveFormatEx.wBitsPerSample = 16;
        out->WaveFormatEx.nBlockAlign = 4;
        out->WaveFormatEx.nAvgBytesPerSec = 48000 * 4;
        out->WaveFormatEx.cbSize = 0;
        return STATUS_SUCCESS;
    }
    STDMETHODIMP GetDeviceDescription(PDEVICE_DESCRIPTION DeviceDescription)
    {
        RtlZeroMemory(DeviceDescription, sizeof(*DeviceDescription));
        DeviceDescription->Version = DEVICE_DESCRIPTION_VERSION;
        DeviceDescription->Master = TRUE;
        DeviceDescription->ScatterGather = TRUE;
        DeviceDescription->Dma32BitAddresses = TRUE;
        DeviceDescription->InterfaceType = Internal;
        DeviceDescription->MaximumLength = 65536;
        return STATUS_SUCCESS;
    }
    STDMETHODIMP NewStream(PMINIPORTWAVERTSTREAM *OutStream, PPORTWAVERTSTREAM PortStream,
                           ULONG Pin, BOOLEAN Capture, PKSDATAFORMAT DataFormat)
    {
        UNREFERENCED_PARAMETER(Pin);
        if (Capture)
            return STATUS_NOT_SUPPORTED;
        CMiniportWaveRTStream *s = new (NonPagedPool, AUD_POOL_TAG) CMiniportWaveRTStream();
        if (s == NULL)
            return STATUS_INSUFFICIENT_RESOURCES;
        s->AddRef();
        NTSTATUS st = s->Init(PortStream, DataFormat);
        if (!NT_SUCCESS(st)) {
            s->Release();
            return st;
        }
        *OutStream = s;
        return STATUS_SUCCESS;
    }
};

/* =========================================================================
 *  PortCls Adapter Entry: StartDevice, AddDevice, DriverEntry
 * ========================================================================= */

static NTSTATUS NTAPI StartDevice(PDEVICE_OBJECT DevObj, PIRP Irp, PRESOURCELIST ResList)
{
    PPORT portWave = NULL, portTopo = NULL;
    CMiniportWaveRT *miniWave = NULL;
    CMiniportTopology *miniTopo = NULL;
    NTSTATUS st;

    g_DevObj = DevObj;
    SprdAudLogVal(L"PortClsStart", 1);
    (void)SprdAudHwInit();

    /* 1. Register WaveRT subdevice ("Wave") */
    st = PcNewPort(&portWave, CLSID_PortWaveRT);
    if (!NT_SUCCESS(st)) goto done;
    miniWave = new (NonPagedPool, AUD_POOL_TAG) CMiniportWaveRT();
    if (miniWave == NULL) { st = STATUS_INSUFFICIENT_RESOURCES; goto done; }
    miniWave->AddRef();
    st = portWave->Init(DevObj, Irp, miniWave, NULL, ResList);
    if (!NT_SUCCESS(st)) goto done;
    st = PcRegisterSubdevice(DevObj, L"Wave", portWave);
    if (!NT_SUCCESS(st)) goto done;

    /* 2. Register Topology subdevice ("Topology") */
    st = PcNewPort(&portTopo, CLSID_PortTopology);
    if (!NT_SUCCESS(st)) goto done;
    miniTopo = new (NonPagedPool, AUD_POOL_TAG) CMiniportTopology();
    if (miniTopo == NULL) { st = STATUS_INSUFFICIENT_RESOURCES; goto done; }
    miniTopo->AddRef();
    st = portTopo->Init(DevObj, Irp, miniTopo, NULL, ResList);
    if (!NT_SUCCESS(st)) goto done;
    st = PcRegisterSubdevice(DevObj, L"Topology", portTopo);
    if (!NT_SUCCESS(st)) goto done;

    /* 3. Connect WaveRT Bridge Out -> Topology WaveOut Src */
    st = PcRegisterPhysicalConnection(DevObj, portWave, WAVE_PIN_BRIDGE_OUT,
                                      portTopo, TOPO_PIN_WAVEOUT_SRC);
    SprdAudLogVal(L"PortClsStartStatus", (ULONG)st);

done:
    if (miniWave) miniWave->Release();
    if (miniTopo) miniTopo->Release();
    if (portWave) portWave->Release();
    if (portTopo) portTopo->Release();
    return st;
}

static NTSTATUS NTAPI AddDevice(PDRIVER_OBJECT DrvObj, PDEVICE_OBJECT Pdo)
{
    return PcAddAdapterDevice(DrvObj, Pdo, StartDevice, 2, 0);
}

static VOID NTAPI AudUnload(PDRIVER_OBJECT DrvObj)
{
    SprdAudHwCleanup();
    if (g_PcUnload)
        g_PcUnload(DrvObj);
}

extern "C" NTSTATUS DriverEntry(PDRIVER_OBJECT DrvObj, PUNICODE_STRING RegPath)
{
    g_DriverObj = DrvObj;
    SprdAudLogVal(L"DriverLoaded", 4);
    NTSTATUS st = PcInitializeAdapterDriver(DrvObj, RegPath, AddDevice);
    if (NT_SUCCESS(st)) {
        g_PcUnload = DrvObj->DriverUnload;
        DrvObj->DriverUnload = AudUnload;
    }
    return st;
}
