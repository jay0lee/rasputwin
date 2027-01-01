/*
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 *
 * Copyright (c) 2026, RasPutWin Project. All rights reserved.
 *
 * RasPutWin VideoCore VII Dual-HDMI Audio Driver (vc7aud.sys)
 * Shared telemetry ABI, BCM2712 DMA40 definitions, IEC60958 state,
 * and PortCls WaveRT / Topology miniport declarations.
 */

#ifndef _VC7AUD_H_
#define _VC7AUD_H_

#ifdef _KERNEL_MODE
#define _NEW_DELETE_OPERATORS_
extern "C" {
#include <ntddk.h>
}
#include <portcls.h>
#include <intrin.h>
#endif

#include "rasputwin_hw.h"

/* =========================================================================
 * 1. Shared Diagnostic KS Property Set & Telemetry Struct (Kernel <-> User)
 * ========================================================================= */

/* {8B47D271-5E6C-4C4B-9C1E-772712AD0100} */
#define STATIC_KSPROPSETID_Vc7AudDiag \
    0x8b47d271L, 0x5e6c, 0x4c4b, 0x9c, 0x1e, 0x77, 0x27, 0x12, 0xad, 0x01, 0x00

#if defined(__cplusplus) && defined(DEFINE_GUIDSTRUCT)
DEFINE_GUIDSTRUCT("8B47D271-5E6C-4C4B-9C1E-772712AD0100", KSPROPSETID_Vc7AudDiag);
#define KSPROPSETID_Vc7AudDiag DEFINE_GUIDNAMED(KSPROPSETID_Vc7AudDiag)
#endif

typedef enum _KSPROPERTY_VC7AUD_DIAG {
    KSPROPERTY_VC7AUD_DIAG_TELEMETRY   = 1, /* GET: VC7AUD_TELEMETRY_V1 */
    KSPROPERTY_VC7AUD_DIAG_RESET_STATS = 2  /* SET: resets MaxIsrUs/MaxDpcUs/Underrun/DmaError */
} KSPROPERTY_VC7AUD_DIAG;

#define VC7AUD_TELEMETRY_MAGIC            0x54413756UL /* 'V7AT' */
#define VC7AUD_TELEMETRY_VERSION          1UL

#pragma pack(push, 4)
typedef struct _VC7AUD_PORT_TELEMETRY {
    ULONG     PortId;
    ULONG     StreamState;           /* KSSTATE (0=STOP, 1=ACQUIRE, 2=PAUSE, 3=RUN) */
    ULONG     ActiveRateHz;
    ULONG     ActiveChannels;
    ULONG     ActiveValidBits;
    ULONG     ActiveContainerBits;
    ULONG     NotificationCount;
    ULONG     ScbCount;
    ULONG     ClientRingBytes;
    ULONG     ShadowRingBytes;
    ULONGLONG ShadowPhysBase;
    ULONGLONG ScbPhysBase;
    ULONG     LiveDmaCs;
    ULONG     LiveDmaCb;
    ULONG     LiveDmaSrc;
    ULONG     LiveDmaSrci;
    ULONG     LiveDmaLen;
    ULONG     LiveMaiStatus;
    ULONGLONG IrqCount;
    ULONGLONG PeriodCount;
    ULONGLONG FormattedFrames;
    ULONG     UnderrunCount;
    ULONG     DmaErrorCount;
    ULONG     LastDmaDebug;
    ULONG     MaxIsrUs;
    ULONG     MaxDpcUs;
    ULONG     JackConnected;
    ULONG     JackConfigId;
} VC7AUD_PORT_TELEMETRY, *PVC7AUD_PORT_TELEMETRY;

typedef struct _VC7AUD_TELEMETRY_V1 {
    ULONG                 Magic;
    ULONG                 Version;
    ULONG                 Size;
    ULONG                 ProviderConnected;
    ULONGLONG             QpcFreqHz;
    VC7AUD_PORT_TELEMETRY Ports[VC7_HDMI_MAX_PORTS];
} VC7AUD_TELEMETRY_V1, *PVC7AUD_TELEMETRY_V1;
#pragma pack(pop)

/* =========================================================================
 * 2. BCM2712 40-Bit DMA4 ("dma40") Hardware Register & SCB Definitions
 * ========================================================================= */

#define BCM2712_DMA0_PHYS_BASE            0x1000010000ULL
#define BCM2712_DMA1_PHYS_BASE            0x1000010600ULL
#define BCM2712_DMA1_MMIO_LEN             0x00000200UL /* Strictly channels 0 & 1; ch 5 (+0x500) is VPU-owned */

/*
 * Inside DMA1 (0x1000010600), local channel 0 (+0x000) -> HDMI0 (GIC 118),
 * local channel 1 (+0x100) -> HDMI1 (GIC 119).
 * HARD INVARIANT: Local channel 5 (+0x500, global channel 11) is VPU-owned
 * and MUST NEVER be read, written, or reset!
 */
#define VC7_DMA4_CH_STRIDE                0x00000100UL
#define VC7_DMA4_CH_OFFSET(port)          (((ULONG)(port)) * VC7_DMA4_CH_STRIDE)

#define VC7_DMA4_CS                       0x0000UL
#define VC7_DMA4_CB                       0x0004UL
/* +0x0008 is reserved/absent on DMA4 */
#define VC7_DMA4_DEBUG                    0x000CUL
#define VC7_DMA4_TI                       0x0010UL
#define VC7_DMA4_SRC                      0x0014UL
#define VC7_DMA4_SRCI                     0x0018UL
#define VC7_DMA4_DEST                     0x001CUL
#define VC7_DMA4_DESTI                    0x0020UL
#define VC7_DMA4_LEN                      0x0024UL
#define VC7_DMA4_NEXT_CB                  0x0028UL
#define VC7_DMA4_DEBUG2                   0x002CUL

/* DMA4_CS bitfields */
#define VC7_DMA4_CS_HALT                  (1UL << 31)
#define VC7_DMA4_CS_ABORT                 (1UL << 30)
#define VC7_DMA4_CS_DISDEBUG              (1UL << 29)
#define VC7_DMA4_CS_WAIT_OUTSTANDING      (1UL << 28)
#define VC7_DMA4_CS_OUTSTANDING_TXNS      (1UL << 25)
#define VC7_DMA4_CS_DMA_BUSY              (1UL << 24)
#define VC7_DMA4_CS_PANIC_QOS(x)          (((ULONG)(x) & 0xFUL) << 20)
#define VC7_DMA4_CS_QOS(x)                (((ULONG)(x) & 0xFUL) << 16)
#define VC7_DMA4_CS_ERROR                 (1UL << 10)
#define VC7_DMA4_CS_WAITING_FOR_WRITES    (1UL << 7)
#define VC7_DMA4_CS_DREQ_STOPS_DMA        (1UL << 6)
#define VC7_DMA4_CS_RD_PAUSED             (1UL << 5)
#define VC7_DMA4_CS_WR_PAUSED             (1UL << 4)
#define VC7_DMA4_CS_DREQ                  (1UL << 3)
#define VC7_DMA4_CS_INT                   (1UL << 2)
#define VC7_DMA4_CS_END                   (1UL << 1)
#define VC7_DMA4_CS_ACTIVE                (1UL << 0)

/* DMA4_DEBUG bitfields */
#define VC7_DMA4_DEBUG_RESET              (1UL << 23) /* Only when ACTIVE==0 && DMA_BUSY==0 */
#define VC7_DMA4_DEBUG_ABORT_ON_ERROR     (1UL << 10)
#define VC7_DMA4_DEBUG_HALT_ON_ERROR      (1UL << 9)
#define VC7_DMA4_DEBUG_INT_ON_ERROR       (1UL << 8)
#define VC7_DMA4_DEBUG_ERR_MASK           0x0000000FUL

/* DMA4_TI bitfields */
#define VC7_DMA4_TI_D_WAITS(waits)        (((ULONG)(waits) & 0xFFUL) << 24)
#define VC7_DMA4_TI_S_WAITS(waits)        (((ULONG)(waits) & 0xFFUL) << 16)
#define VC7_DMA4_TI_D_DREQ                (1UL << 15)
#define VC7_DMA4_TI_S_DREQ                (1UL << 14)
#define VC7_DMA4_TI_PERMAP(dreq)          (((ULONG)(dreq) & 0x1FUL) << 9)
#define VC7_DMA4_TI_WAIT_RD_RESP          (1UL << 3)
#define VC7_DMA4_TI_WAIT_RESP             (1UL << 2)
#define VC7_DMA4_TI_TDMODE                (1UL << 1)
#define VC7_DMA4_TI_INTEN                 (1UL << 0)

/* DMA4_SRCI / DMA4_DESTI bitfields */
#define VC7_DMA4_XI_SIZE_32               (0UL << 13)
#define VC7_DMA4_XI_SIZE_64               (1UL << 13)
#define VC7_DMA4_XI_SIZE_128              (2UL << 13)
#define VC7_DMA4_XI_INC                   (1UL << 12)
#define VC7_DMA4_XI_BURST_LEN(len)        (((ULONG)(len) & 0xFUL) << 8)
#define VC7_DMA4_XI_ADDR_HI(phys64)       ((ULONG)(((ULONGLONG)(phys64) >> 32) & 0xFFULL))

typedef struct _VC7_DMA4_SCB {
    ULONG Ti;
    ULONG Src;
    ULONG Srci;
    ULONG Dest;
    ULONG Desti;
    ULONG Len;
    ULONG NextCb;
    ULONG Rsvd;
} VC7_DMA4_SCB, *PVC7_DMA4_SCB;

#ifdef _KERNEL_MODE
C_ASSERT(sizeof(VC7_DMA4_SCB) == 32);

/* =========================================================================
 * 3. Kernel Constants, Pool Tags & Helper Prototypes
 * ========================================================================= */

#define VC7AUD_POOL_TAG                   'duAV'
#define VC7AUD_MAX_MINIPORTS              6UL
#define VC7AUD_MAX_SCBS                   64UL
#define VC7AUD_SUBSLICES_PER_NOTIFY       4UL
#define VC7AUD_MAX_NOTIFY_EVENTS          8UL

#define VC7AUD_WAVE_PIN_RENDER            0UL
#define VC7AUD_WAVE_PIN_BRIDGE            1UL

#define VC7AUD_TOPO_PIN_BRIDGE            0UL
#define VC7AUD_TOPO_PIN_HDMI              1UL

PVOID __cdecl operator new(size_t Size, POOL_TYPE PoolType) noexcept;
PVOID __cdecl operator new(size_t Size, POOL_TYPE PoolType, ULONG Tag) noexcept;
void __cdecl operator delete(PVOID Ptr) noexcept;
void __cdecl operator delete(PVOID Ptr, size_t Size) noexcept;
void __cdecl operator delete(PVOID Ptr, ULONG Tag) noexcept;

/* =========================================================================
 * 4. IEC 60958-1/3 Formatter State & Functions (vc7aud_iec958.cpp)
 * ========================================================================= */

typedef struct _VC7AUD_IEC958_STATE {
    ULONG   Channels;
    ULONG   SampleRateHz;
    ULONG   ValidBitsPerSample;
    ULONG   ContainerBitsPerSample;
    ULONG   FrameMod192;
    BOOLEAN SwapCh2Ch3;
    ULONG   CBitMask[192];
} VC7AUD_IEC958_STATE, *PVC7AUD_IEC958_STATE;

VOID
Vc7AudZeroUncached(
    _Out_writes_bytes_all_(Bytes) PVOID Va,
    _In_ SIZE_T Bytes
);

VOID
Vc7AudIec958Init(
    _Out_ PVC7AUD_IEC958_STATE State,
    _In_ ULONG SampleRateHz,
    _In_ ULONG Channels,
    _In_ ULONG ValidBitsPerSample,
    _In_ ULONG ContainerBitsPerSample,
    _In_ UCHAR CeaChannelAlloc
);

UCHAR
Vc7AudChannelMaskToCeaAlloc(
    _In_ ULONG Channels,
    _In_ DWORD ChannelMask
);

VOID
Vc7AudIec958FormatFrames(
    _Inout_ PVC7AUD_IEC958_STATE State,
    _In_reads_bytes_(SrcBytes) const VOID *PcmSrc,
    _In_ SIZE_T SrcBytes,
    _Out_writes_bytes_all_(DstBytes) PULONG IecDst,
    _In_ SIZE_T DstBytes,
    _In_ ULONG FrameCount
);

/* =========================================================================
 * 5. C++ Adapter, DMA40 Channel & Miniport Classes
 * ========================================================================= */

class CVc7AudAdapter;
class CMiniportWaveRT;
class CMiniportWaveRTStream;
class CMiniportTopology;

typedef struct _VC7AUD_DMA_CHANNEL {
    CVc7AudAdapter          *Adapter;
    ULONG                    PortId;
    PUCHAR                   ChRegs;          /* DMA1 + PortId * 0x100 */
    PKINTERRUPT              InterruptObj;
    KDPC                     Dpc;
    KSPIN_LOCK               StreamLock;
    CMiniportWaveRTStream   *ActiveStream;

    /* Telemetry counters */
    volatile LONG64          IrqCount;
    volatile LONG64          PeriodCount;
    volatile LONG64          FormattedFrames;
    volatile LONG            UnderrunCount;
    volatile LONG            DmaErrorCount;
    volatile LONG            LastDmaDebug;
    volatile LONG            MaxIsrUs;
    volatile LONG            MaxDpcUs;
} VC7AUD_DMA_CHANNEL, *PVC7AUD_DMA_CHANNEL;

class CVc7AudAdapter {
public:
    CVc7AudAdapter(_In_ PDEVICE_OBJECT DeviceObject, _In_ PDEVICE_OBJECT PhysicalDeviceObject);
    ~CVc7AudAdapter();

    ULONG AddRef();
    ULONG Release();

    _IRQL_requires_max_(PASSIVE_LEVEL)
    NTSTATUS Init(_In_ PRESOURCELIST ResourceList);

    _IRQL_requires_max_(PASSIVE_LEVEL)
    VOID PrepareForStopOrRemove();

    _IRQL_requires_max_(PASSIVE_LEVEL)
    VOID ShutdownHardware();

    /* vc7km callback & ELD helpers */
    VOID OnAudioCallback(_In_ ULONG EventCode, _In_opt_ PVOID Arg2);

    _IRQL_requires_max_(PASSIVE_LEVEL)
    VOID RefreshEldAndNotify(_In_ ULONG PortMask);

    VOID GetCachedEld(_In_ ULONG PortId, _Out_ PVC7_HDMI_ELD_INFO OutEld, _Out_opt_ PULONG OutConfigId);

    _IRQL_requires_max_(PASSIVE_LEVEL)
    NTSTATUS QueryLiveOrCachedEld(_In_ ULONG PortId, _Out_ PVC7_HDMI_ELD_INFO OutEld, _Out_opt_ PULONG OutConfigId);

    _IRQL_requires_max_(PASSIVE_LEVEL)
    NTSTATUS DisplaySetupStream(_In_ ULONG PortId, _In_ const VC7_HDMI_AUDIO_STREAM_CFG *Cfg);

    _IRQL_requires_max_(PASSIVE_LEVEL)
    NTSTATUS DisplayControlStream(_In_ ULONG PortId, _In_ BOOLEAN Start, _In_ BOOLEAN ResetFifo);

    _IRQL_requires_max_(DISPATCH_LEVEL)
    ULONG DisplayReadMaiStatus(_In_ ULONG PortId);

    VOID RegisterTopoPortEvents(_In_ ULONG PortId, _In_opt_ PPORTEVENTS PortEvents);
    NTSTATUS AddTopoEvent(_In_ ULONG PortId, _In_ PKSEVENT_ENTRY EventEntry);

    /* Telemetry */
    VOID FillTelemetry(_Out_ PVC7AUD_TELEMETRY_V1 OutTel);
    VOID ResetTelemetryStats();

    PVC7AUD_DMA_CHANNEL GetDmaChannel(_In_ ULONG PortId) {
        return (PortId < VC7_HDMI_MAX_PORTS) ? &m_Dma[PortId] : NULL;
    }

    ULONGLONG GetQpcFreqHz() const { return m_QpcFreqHz; }
    PDEVICE_OBJECT GetPhysicalDeviceObject() const { return m_PhysicalDeviceObject; }
    BOOLEAN IsRemoving() const { return (InterlockedCompareExchange(const_cast<volatile LONG*>(&m_Removing), 0, 0) != 0); }

private:
    static CALLBACK_FUNCTION s_AudioCallbackRoutine;
    static IO_WORKITEM_ROUTINE s_EldWorkItemRoutine;

    _Success_(return != FALSE)
    BOOLEAN AcquireProvider(_Outptr_ const VC7_HDMI_AUDIO_INTERFACE **OutIface, _Out_ PVOID *OutCtx);
    VOID ReleaseProvider(_In_ const VC7_HDMI_AUDIO_INTERFACE *Iface, _In_ PVOID Ctx);
    static ULONG ComputeEldConfigId(_In_ const VC7_HDMI_ELD_INFO *Eld);
    static ULONG ComputeSinkIdentityKey(_In_ const VC7_HDMI_ELD_INFO *Eld);

    _IRQL_requires_max_(PASSIVE_LEVEL)
    VOID RefreshPortDeviceInterfaces(_In_ ULONG PortId);
    VOID QueuePortEldRefresh(_In_ ULONG PortMask);

    volatile LONG                     m_RefCount;
    volatile LONG                     m_Removing;
    volatile LONG                     m_HwShutdownDone;
    PDEVICE_OBJECT                    m_DeviceObject;
    PDEVICE_OBJECT                    m_PhysicalDeviceObject;
    PUCHAR                            m_DmaRegs;
    SIZE_T                            m_DmaRegsLen;
    ULONGLONG                         m_QpcFreqHz;

    KSPIN_LOCK                        m_ProviderLock;
    const VC7_HDMI_AUDIO_INTERFACE   *m_ProviderIface;
    PCALLBACK_OBJECT                  m_CallbackObj;
    PVOID                             m_CallbackReg;

    KSPIN_LOCK                        m_WorkLock;
    PIO_WORKITEM                      m_EldWorkItem;
    volatile LONG                     m_WorkPendingMask;
    volatile LONG                     m_WorkQueued;
    KEVENT                            m_WorkIdleEvent;

    KSPIN_LOCK                        m_EldLock;
    VC7_HDMI_ELD_INFO                 m_CachedEld[VC7_HDMI_MAX_PORTS];
    ULONG                             m_EldConfigId[VC7_HDMI_MAX_PORTS];
    ULONG                             m_LastSinkKey[VC7_HDMI_MAX_PORTS];
    PPORTEVENTS                       m_TopoEvents[VC7_HDMI_MAX_PORTS];

    VC7AUD_DMA_CHANNEL                m_Dma[VC7_HDMI_MAX_PORTS];
};

/* DMA40 engine functions (vc7aud_dma40.cpp) */
_IRQL_requires_max_(PASSIVE_LEVEL)
PVOID
Vc7AudAllocContiguous40Bit(
    _In_ SIZE_T Bytes,
    _In_ ULONG ProtectFlags,
    _Out_ PULONGLONG OutPhysAddr
);

_IRQL_requires_max_(PASSIVE_LEVEL)
VOID
Vc7AudFreeContiguous40Bit(
    _In_ PVOID Va
);

_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS
Vc7AudDmaConnectChannel(
    _Inout_ PVC7AUD_DMA_CHANNEL Ch,
    _In_ CVc7AudAdapter *Adapter,
    _In_ ULONG PortId,
    _In_ PUCHAR Dma1Base,
    _In_ PCM_PARTIAL_RESOURCE_DESCRIPTOR IntTranslated,
    _In_ PCM_PARTIAL_RESOURCE_DESCRIPTOR IntUntranslated
);

_IRQL_requires_max_(PASSIVE_LEVEL)
VOID
Vc7AudDmaDisconnectChannel(
    _Inout_ PVC7AUD_DMA_CHANNEL Ch
);

_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS
Vc7AudDmaStartStream(
    _Inout_ PVC7AUD_DMA_CHANNEL Ch,
    _Inout_ CMiniportWaveRTStream *Stream,
    _In_ ULONG DmaDreq,
    _In_ ULONGLONG MaiDataPhysAddr
);

_IRQL_requires_max_(PASSIVE_LEVEL)
VOID
Vc7AudDmaStopStream(
    _Inout_ PVC7AUD_DMA_CHANNEL Ch,
    _Inout_ CMiniportWaveRTStream *Stream,
    _In_ KSSTATE NewState
);

_IRQL_requires_max_(DISPATCH_LEVEL)
ULONGLONG
Vc7AudDmaQueryShadowBytePos(
    _In_ PVC7AUD_DMA_CHANNEL Ch,
    _In_ const CMiniportWaveRTStream *Stream
);

_IRQL_requires_max_(DISPATCH_LEVEL)
ULONG
Vc7AudDmaQueryCurrentSlice(
    _In_ PVC7AUD_DMA_CHANNEL Ch,
    _In_ const CMiniportWaveRTStream *Stream
);

/* =========================================================================
 * 6. WaveRT Miniport & Stream Classes (vc7aud_wavert.cpp)
 * ========================================================================= */

class CMiniportWaveRT : public IMiniportWaveRT {
public:
    CMiniportWaveRT(_In_ CVc7AudAdapter *Adapter, _In_ ULONG PortId);
    virtual ~CMiniportWaveRT();

    /* IUnknown */
    STDMETHODIMP_(NTSTATUS) QueryInterface(_In_ REFIID InterfaceId, _COM_Outptr_ PVOID *Interface) override;
    STDMETHODIMP_(ULONG) AddRef() override;
    STDMETHODIMP_(ULONG) Release() override;

    /* IMiniport */
    IMP_IMiniportWaveRT;

    CVc7AudAdapter *GetAdapter() const { return m_Adapter; }
    ULONG GetPortId() const { return m_PortId; }

    NTSTATUS ValidateWaveFormat(
        _In_ PKSDATAFORMAT DataFormat,
        _Out_opt_ PULONG OutRateHz,
        _Out_opt_ PULONG OutChannels,
        _Out_opt_ PULONG OutValidBits,
        _Out_opt_ PULONG OutContainerBits,
        _Out_opt_ PDWORD OutChannelMask
    );

    LONG TryAcquireStreamSlot() {
        return InterlockedCompareExchange(&m_ActiveStreamCount, 1, 0);
    }
    VOID ReleaseStreamSlot() {
        InterlockedExchange(&m_ActiveStreamCount, 0);
    }

private:
    volatile LONG    m_RefCount;
    volatile LONG    m_ActiveStreamCount;
    CVc7AudAdapter  *m_Adapter;
    ULONG            m_PortId;
};

class CMiniportWaveRTStream : public IMiniportWaveRTStreamNotification {
public:
    CMiniportWaveRTStream(
        _In_ CMiniportWaveRT *Miniport,
        _In_ PPORTWAVERTSTREAM PortStream
    );
    virtual ~CMiniportWaveRTStream();

    NTSTATUS Init(_In_ PKSDATAFORMAT DataFormat);

    /* IUnknown */
    STDMETHODIMP_(NTSTATUS) QueryInterface(_In_ REFIID InterfaceId, _COM_Outptr_ PVOID *Interface) override;
    STDMETHODIMP_(ULONG) AddRef() override;
    STDMETHODIMP_(ULONG) Release() override;

    /* IMiniportWaveRTStream + IMiniportWaveRTStreamNotification */
    IMP_IMiniportWaveRTStream;
    IMP_IMiniportWaveRTStreamNotification;

    /* Accessed by vc7aud_dma40.cpp */
    VOID OnDmaDpc(_In_ PVC7AUD_DMA_CHANNEL Ch);
    VOID PrepareShadowRingForStart();
    VOID FormatFullShadowRing();
    VOID FormatSliceIndex(_In_ ULONG SliceIdx);
    VOID LatchPausedShadowBytePos(_In_ ULONGLONG Pos);

    ULONG GetRateHz() const { return m_SampleRateHz; }
    ULONG GetChannels() const { return m_Channels; }
    ULONG GetValidBits() const { return m_ValidBits; }
    ULONG GetContainerBits() const { return m_ContainerBits; }
    ULONG GetClientBlockAlign() const { return m_ClientBlockAlign; }
    UCHAR GetCeaChannelAlloc() const { return m_CeaChannelAlloc; }
    KSSTATE GetState() const { return m_State; }
    KSSTATE ReadStateSafe() const {
        if (m_DmaCh != NULL) {
            KIRQL oldIrql;
            KeAcquireSpinLock(&m_DmaCh->StreamLock, &oldIrql);
            KSSTATE st = m_State;
            KeReleaseSpinLock(&m_DmaCh->StreamLock, oldIrql);
            return st;
        }
        return m_State;
    }
    VOID SetStateLocked(_In_ KSSTATE State) { m_State = State; }
    ULONG GetResumeStartSlice() const { return m_ResumeStartSlice; }
    ULONG GetResumeIntraBytes() const { return m_ResumeIntraBytes; }

    ULONG GetNotificationCount() const { return m_NotificationCount; }
    ULONG GetScbCount() const { return m_ScbCount; }
    ULONG GetSubSlicesPerNotify() const { return m_SubSlicesPerNotify; }
    ULONG GetFramesPerScb() const { return m_FramesPerScb; }
    ULONG GetClientRingBytes() const { return m_ClientRingBytes; }
    ULONG GetShadowRingBytes() const { return m_ShadowRingBytes; }
    ULONG GetShadowBytesPerScb() const { return m_ShadowBytesPerScb; }

    PUCHAR GetClientVa() const { return m_ClientVa; }
    PULONG GetShadowVa() const { return m_ShadowVa; }
    ULONGLONG GetShadowPhys() const { return m_ShadowPhys; }
    PVC7_DMA4_SCB GetScbVa() const { return m_ScbVa; }
    ULONGLONG GetScbPhys() const { return m_ScbPhys; }

    VOID ResetResumePosition() {
        InterlockedExchange64(&m_LastShadowBytePos, 0);
        m_ResumeStartSlice = 0;
        m_ResumeIntraBytes = 0;
    }

    VOID ResetPositionTracking() {
        ResetResumePosition();
        m_FormattedUpToSeq   = 0;
        m_CompletedSeq       = 0;
        m_LastNotifiedPeriod = 0;
    }

    VOID SetInitialFormattedSeq(_In_ ULONGLONG Seq) {
        m_FormattedUpToSeq = Seq;
    }

private:
    NTSTATUS AllocateBuffersInternal(
        _In_ ULONG NotificationCount,
        _In_ ULONG RequestedSize,
        _Out_ PMDL *AudioBufferMdl,
        _Out_ ULONG *ActualSize,
        _Out_ ULONG *OffsetFromFirstPage,
        _Out_ MEMORY_CACHING_TYPE *CacheType
    );
    VOID FreeBuffersInternal(_In_opt_ PMDL AudioBufferMdl, _In_ ULONG BufferSize);

    volatile LONG          m_RefCount;
    CMiniportWaveRT       *m_Miniport;
    PPORTWAVERTSTREAM      m_PortStream;
    PVC7AUD_DMA_CHANNEL    m_DmaCh;

    KSSTATE                m_State;
    BOOLEAN                m_DisplayStreamConfigured;
    ULONG                  m_SampleRateHz;
    ULONG                  m_Channels;
    ULONG                  m_ValidBits;
    ULONG                  m_ContainerBits;
    ULONG                  m_ClientBlockAlign;
    DWORD                  m_ChannelMask;
    UCHAR                  m_CeaChannelAlloc;

    PMDL                   m_ClientMdl;
    PUCHAR                 m_ClientVa;
    ULONG                  m_ClientRingBytes;
    ULONG                  m_ClientRingFrames;

    PULONG                 m_ShadowVa;
    ULONGLONG              m_ShadowPhys;
    ULONG                  m_ShadowRingBytes;

    PVC7_DMA4_SCB          m_ScbVa;
    ULONGLONG              m_ScbPhys;
    ULONG                  m_NotificationCount;
    ULONG                  m_SubSlicesPerNotify;
    ULONG                  m_ScbCount;
    ULONG                  m_FramesPerScb;
    ULONG                  m_ShadowBytesPerScb;

    KSPIN_LOCK             m_EventLock;
    PKEVENT                m_NotifyEvents[VC7AUD_MAX_NOTIFY_EVENTS];

    VC7AUD_IEC958_STATE    m_IecState;
    volatile LONGLONG      m_LastShadowBytePos;
    ULONG                  m_ResumeStartSlice;
    ULONG                  m_ResumeIntraBytes;
    ULONGLONG              m_FormattedUpToSeq;
    ULONGLONG              m_CompletedSeq;
    ULONGLONG              m_LastNotifiedPeriod;
};

/* =========================================================================
 * 7. Topology Miniport Class (vc7aud_topo.cpp)
 * ========================================================================= */

class CMiniportTopology : public IMiniportTopology {
public:
    CMiniportTopology(_In_ CVc7AudAdapter *Adapter, _In_ ULONG PortId);
    virtual ~CMiniportTopology();

    /* IUnknown */
    STDMETHODIMP_(NTSTATUS) QueryInterface(_In_ REFIID InterfaceId, _COM_Outptr_ PVOID *Interface) override;
    STDMETHODIMP_(ULONG) AddRef() override;
    STDMETHODIMP_(ULONG) Release() override;

    /* IMiniport */
    IMP_IMiniportTopology;

    CVc7AudAdapter *GetAdapter() const { return m_Adapter; }
    ULONG GetPortId() const { return m_PortId; }

private:
    volatile LONG    m_RefCount;
    CVc7AudAdapter  *m_Adapter;
    ULONG            m_PortId;
};

/* Shared KS diagnostic property handler */
NTSTATUS
Vc7AudPropertyDiag(
    _In_ PPCPROPERTY_REQUEST PropertyRequest
);

#endif /* _KERNEL_MODE */

#endif /* _VC7AUD_H_ */
