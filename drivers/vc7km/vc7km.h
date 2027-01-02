/*
 * RasPutWin - BCM2712 / VideoCore VII WDDM Miniport Header (vc7km.h)
 *
 * Permanent shared device context & modular interfaces spanning M1 -> M2 -> M3 -> M4.
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 */

#ifndef _VC7KM_H_
#define _VC7KM_H_

/* Lock WDK struct layouts strictly to WDDM 2.7 (0xC004) before including dispmprt.h */
#ifndef DXGKDDI_INTERFACE_VERSION
#define DXGKDDI_INTERFACE_VERSION   0xC004
#endif

#include <ntddk.h>
#include <dispmprt.h>
#include <d3dkmddi.h>
#include <intrin.h>
#include "../include/rasputwin_hw.h"
#include "vc7_hw.h"
#include "hw_hevc_rpivid.h"
#include "vc7_escape.h"
#include "vc7_drm_cmd.h"

#define VC7_POOL_TAG                '7cVR'
#define VC7_MAX_DISPLAY_TARGETS     2UL     /* Child 0 = HDMI0, Child 1 = HDMI1 */
#define VC7_EDID_BLOCK_SIZE         128UL
#define VC7_EDID_MAX_BLOCKS         4UL
#define VC7_MAX_PARSED_MODES        24UL
#define VC7_MAX_WIDTH               3840UL
#define VC7_MAX_HEIGHT              2160UL
#define VC7_CURSOR_MAX_DIM          256UL
#define VC7_CURSOR_PITCH            (VC7_CURSOR_MAX_DIM * 4UL)
#define VC7_CURSOR_BUF_BYTES        (VC7_CURSOR_PITCH * VC7_CURSOR_MAX_DIM)

/* Per-channel 16-slot dlist ring buffer (prevents in-flight POS3/PPF/TPZ context corruption)
 * Words [0x000..0x03F] hold resident PPF filter kernel tables (Mitchell-Netravali at 0x020).
 * Ch0 ring: [64 .. 1088), Ch1 ring: [1088 .. 2112), BSOD handover slot: [2112 .. 2176). */
#define VC7_DLIST_SLOT_WORDS        64UL
#define VC7_DLIST_RING_SLOTS        16UL
#define VC7_DLIST_BSOD_SLOT_WORD    2112UL
#define VC7_DLIST_CH0_BASE_WORD     64UL
#define VC7_DLIST_CH1_BASE_WORD     1088UL
#define VC7_DLIST_MAX_PLANE_WORDS   64UL    /* Up to 3 MPO3 planes (incl. scaled YUV) + Cursor + END */

/* HVS6 Multi-Plane Overlay 3 (MPO3) limits */
#define VC7_MPO_MAX_PLANES          3UL
#define VC7_MPO_MAX_RGB_PLANES      2UL
#define VC7_MPO_MAX_YUV_PLANES      1UL
#define VC7_DXGI_FMT_R10G10B10A2_UNORM   24UL
#define VC7_DXGI_FMT_R8G8B8A8_UNORM      28UL
#define VC7_DXGI_FMT_R8G8B8A8_UNORM_SRGB 29UL
#define VC7_DXGI_FMT_B8G8R8A8_UNORM      87UL
#define VC7_DXGI_FMT_B8G8R8X8_UNORM      88UL
#define VC7_DXGI_FMT_B8G8R8A8_UNORM_SRGB 91UL
#define VC7_DXGI_FMT_B8G8R8X8_UNORM_SRGB 93UL
#define VC7_DXGI_FMT_NV12                103UL
#define VC7_DXGI_FMT_P010                104UL
#define VC7_DXGI_FMT_YUY2                107UL

/* BD-04: Cross-process GPU-timeline SAND128 runtime tag on Segment-1 MPO YUV swapchains */
#define VC7_SAND128_TAG_COOKIE_HI        0x53313238UL /* 'S128' */
#define VC7_SAND128_RUNTIME_MAGIC        0x38323153UL /* 'S128' LE */

/* BD-05: 3-tier workload-aware V3D & CORE clock governor levels */
#define VC7_GPU_CLK_LEVEL_MIN            0L
#define VC7_GPU_CLK_LEVEL_MID            1L
#define VC7_GPU_CLK_LEVEL_MAX            2L

/* Pre-allocated contiguous 4Kp60 scanout buffer per source (M1 KMDOD) */
#define VC7_SOURCE_FB_MAX_BYTES     (VC7_MAX_WIDTH * VC7_MAX_HEIGHT * 4UL)

/* WDDM 2.7 Segment 1 contiguous 40-bit AXI scanout carveout (336 MB gives >=241 MB VidMm
 * per-process LocalBudgetGroup quota so 4 concurrent 4K P010 MPO swapchains + 1 SharedImage fit) */
#define VC7_LOCAL_VRAM_PREF_BYTES   (336ULL * 1024ULL * 1024ULL)
#define VC7_LOCAL_VRAM_MIN_BYTES    (32ULL * 1024ULL * 1024ULL)
/* WDDM 2.7 Segment 2 dynamic CommitLimit (1.5 GB on <=4 GB Pi 5; 3.0 GB on >=8 GB Pi 5) */
#define VC7_SYS_APERTURE_BYTES_4GB  (1536ULL * 1024ULL * 1024ULL)
#define VC7_SYS_APERTURE_BYTES_8GB  (3072ULL * 1024ULL * 1024ULL)
#define VC7_SYS_APERTURE_BYTES      VC7_SYS_APERTURE_BYTES_4GB

#ifndef D3DDDI_ID_ALL
#define D3DDDI_ID_ALL               ((D3DDDI_VIDEO_PRESENT_SOURCE_ID)0xFFFFFFFEUL)
#endif

/* WDDM 2.7 V3D 7.1.6 31-bit GpuMmu internal GPU VA layout [0x7E000000 .. 0x7FFFF000] */
#define VC7_KMD_VA_SCRATCH          0x7E000000UL /* 128 KB: [0x7E000000 .. 0x7E020000) */
#define VC7_KMD_VA_BOUNCE           0x7E040000UL /* 4 MB:   [0x7E040000 .. 0x7E440000) */
#define VC7_KMD_VA_SCANOUT0         0x7E440000UL /* <=8 MB: [0x7E440000 .. 0x7EC40000) */
#define VC7_KMD_VA_SCANOUT1         0x7EC40000UL /* unused in FullWddmMode             */
#define VC7_KMD_VA_OVERFLOW         0x7EC80000UL /* 16 MB:  [0x7EC80000 .. 0x7FC80000) */
#define VC7_MMU_SCRATCH_BYTES       (128UL * 1024UL) /* 0x0000=illegal write sink, 0x1F000=clean RO zero page */
#define VC7_MMU_ZERO_PAGE_OFFSET    (VC7_MMU_SCRATCH_BYTES - V3D_MMU_PAGE_SIZE)

/* Pre-allocated INT_OUTOMEM binner overflow ring: up to 64 x 256 KB = 16 MB */
#define VC7_OVERFLOW_CHUNK_BYTES    (256UL * 1024UL)
#define VC7_OVERFLOW_CHUNK_COUNT    64UL
#define VC7_OVERFLOW_TOTAL_BYTES    (VC7_OVERFLOW_CHUNK_BYTES * VC7_OVERFLOW_CHUNK_COUNT)

/* Active Node 0 hardware engine hint for O(1) 1-read ISR dispatch */
#define VC7_NODE0_HW_NONE           0L
#define VC7_NODE0_HW_CORE0          1L
#define VC7_NODE0_HW_HUB            2L

/* Active Node 1 (BRCM2716 HEVC) hardware phase hint for O(1) ISR dispatch */
#define VC7_NODE1_HW_NONE           0L
#define VC7_NODE1_HW_PHASE1         1L
#define VC7_NODE1_HW_PHASE2         2L

/* Non-paged software PT phys->CPU VA tracking table & Node 0/1 ring sizes */
#define VC7_PT_MAP_CAPACITY         8192UL
#define VC7_NODE0_RING_SIZE         128UL
#define VC7_NODE1_RING_SIZE         32UL
#define VC7_L1_PDE_COUNT            512UL   /* 9 bits: 512 x 8B = 4096 B (<= 4 KB VidMm rule) */
#define VC7_L0_PTE_COUNT            1024UL  /* 10 bits: 1024 x 4B = 4096 B */
#define VC7_USER_PDE_COUNT          ((ULONG)(VC7_USER_GPU_VA_LIMIT >> 22)) /* 504 user 4-MB PDEs */
#define VC7_DETILE_PDE_MASK_WORDS   ((VC7_USER_PDE_COUNT + 63UL) / 64UL)  /* 8 x 64-bit words = 512 PDE bits */
#define VC7_HW_PDE_DIRTY_SENTINEL   (~0ULL)
#define VC7_HW_PT_SLOTS_4GB         8UL     /* 8 per-process 4-MB WC hardware MMU tables on <=4 GB */
#define VC7_HW_PT_SLOTS             16UL    /* 16 per-process 4-MB WC hardware MMU tables on >=8 GB */

typedef struct _VC7_HW_PT_SLOT {
    PVOID            AllocVirt;
    SIZE_T           AllocBytes;
    PHYSICAL_ADDRESS PtPhys;     /* 64-KB aligned 40-bit physical base */
    PULONG           PtVirt;     /* 4 MB (1,048,576 x 4B) MmWriteCombined */
    ULONGLONG        OwnerRootPdPhys;
    BOOLEAN          NeedsFullSync;
    BOOLEAN          DetileOverlayActive;
    LONG             SyncedGlobalGen;
    ULONG            SyncedPdWriteGen;
    LONG             SyncedUnscopedGen;
    ULONGLONG        LastUseTick;
    ULONGLONG        DetilePdeMask[VC7_DETILE_PDE_MASK_WORDS];
    ULONGLONG        HwPdePhys[VC7_USER_PDE_COUNT];
    ULONG            HwPdeGen[VC7_USER_PDE_COUNT];
} VC7_HW_PT_SLOT, *PVC7_HW_PT_SLOT;

typedef struct _VC7_MMIO_REGION {
    PHYSICAL_ADDRESS Phys;
    PVOID            Virt;
    ULONG            Length;
} VC7_MMIO_REGION, *PVC7_MMIO_REGION;

typedef struct _VC7_DISPLAY_TIMING {
    ULONG   HActive;
    ULONG   HFrontPorch;
    ULONG   HSyncWidth;
    ULONG   HBackPorch;
    ULONG   HTotal;
    ULONG   VActive;
    ULONG   VFrontPorch;
    ULONG   VSyncWidth;
    ULONG   VBackPorch;
    ULONG   VTotal;
    ULONG   PixelClockHz;
    ULONG   VSyncFreqNum;
    ULONG   VSyncFreqDen;
    BOOLEAN HSyncPositive;
    BOOLEAN VSyncPositive;
    BOOLEAN Interlaced;
    BOOLEAN Preferred;
    UCHAR   CeaVic;
} VC7_DISPLAY_TIMING, *PVC7_DISPLAY_TIMING;

typedef struct _VC7_TARGET_STATE {
    BOOLEAN            Connected;
    BOOLEAN            HasMonitorEdid;
    BOOLEAN            IsHdmiSink;
    BOOLEAN            SupportsScdc;
    BOOLEAN            ScramblingActive;
    BOOLEAN            PoweredOn;       /* Active mode scanning out */
    BOOLEAN            DpmsOff;         /* Target placed into D3 sleep */
    BOOLEAN            HpdForceOverride;
    BOOLEAN            VirtualConnected;/* HeadlessVirtualDisplay 1080p60 active */
    UCHAR              EdidRaw[VC7_EDID_BLOCK_SIZE * VC7_EDID_MAX_BLOCKS];
    ULONG              EdidSize;
    ULONG              LastEdidStatus;
    ULONG              LastDdcIicEnable;
    ULONG              LastEdidFailStage;
    ULONG              EdidRetryCount;
    UCHAR              LastEdidHdr[8];
    VC7_DISPLAY_TIMING Modes[VC7_MAX_PARSED_MODES];
    ULONG              ModeCount;
    VC7_DISPLAY_TIMING ActiveTiming;
    ULONG              UpmHandle[2];    /* 0 = legacy primary, 1 = cursor (fallback/BSOD) */
    ULONG              UpmBaseWord[2];
    ULONG              UpmHandleBank;   /* Ping-pong 0/1 across 8-handle banks per channel */
    ULONG              ActiveUpmHandles;
    ULONG              ActiveUpmWords;
    ULONG              ActiveLbmWords;
    volatile LONG      DlistSlotIndex;
    ULONG              LastLptrsSlot;
    volatile LONG      UpdatesSinceVsync;
    ULONG              SlotWords[VC7_DLIST_RING_SLOTS][VC7_DLIST_MAX_PLANE_WORDS];
    UCHAR              SlotWordCount[VC7_DLIST_RING_SLOTS];
    UCHAR              SlotUpmBank[VC7_DLIST_RING_SLOTS];
    ULONGLONG          SlotCtxWordMask[VC7_DLIST_RING_SLOTS];
    VC7_HDMI_ELD_INFO  EldInfo;
    VC7_HDMI_AUDIO_STREAM_CFG AudioCfg;
    BOOLEAN            AudioConfigured;
    BOOLEAN            AudioStreamActive;
} VC7_TARGET_STATE, *PVC7_TARGET_STATE;

typedef enum _VC7_SCANOUT_LAYOUT {
    Vc7LayoutLinear  = 0,
    Vc7LayoutUif     = 1,
    Vc7LayoutSand128 = 2
} VC7_SCANOUT_LAYOUT;

typedef struct _VC7_SCANOUT_SURFACE {
    ULONGLONG    PhysAddr;
    ULONG        Width;
    ULONG        Height;
    ULONG        PitchBytes;
    D3DDDIFORMAT Format;
    ULONG        Layout; /* VC7_SCANOUT_LAYOUT */
} VC7_SCANOUT_SURFACE, *PVC7_SCANOUT_SURFACE;

typedef struct _VC7_HVS_PLANE_DESC {
    BOOLEAN      Enabled;
    ULONG        LayerIndex;
    ULONGLONG    PresentId;
    ULONGLONG    PhysAddrY;
    ULONGLONG    PhysAddrUV;       /* Non-zero for 2-plane YUV420 (NV12 / P010 / P030) */
    ULONG        PitchY;           /* Linear row pitch in bytes, or SAND128 Luma ColHeight rows */
    ULONG        PitchUV;          /* Linear UV row pitch in bytes, or SAND128 Chroma ColHeight rows */
    ULONG        SurfWidth;
    ULONG        SurfHeight;
    ULONG        DxgiFormat;       /* VC7_DXGI_FMT_* */
    ULONG        TilingMode;       /* VC7_TILING_RASTER or VC7_TILING_SAND128 */
    BOOLEAN      IsP030;           /* TRUE for 10-bit 3-in-32b P030 SAND128 (fmt=17) */
    RECT         SrcRect;
    RECT         DstRect;
    RECT         ClipRect;
    BOOLEAN      AlphaBlend;       /* Per-pixel premultiplied alpha */
    BOOLEAN      HFlip;
    BOOLEAN      VFlip;
    ULONG        CscSlot;          /* 0..5 for YUV (CFC1 / PI_CMP) */
    /* Dynamically assigned by Vc7Hvs6AssignChannelResources */
    ULONG        UpmHandleY;
    ULONG        UpmBaseY;
    ULONG        UpmHandleUV;
    ULONG        UpmBaseUV;
    ULONG        LbmBase;
    ULONG        LbmWords;
} VC7_HVS_PLANE_DESC, *PVC7_HVS_PLANE_DESC;

typedef struct _VC7_SOURCE_STATE {
    BOOLEAN          Active;
    BOOLEAN          Visible;
    ULONG            Width;
    ULONG            Height;
    ULONG            Pitch;
    D3DDDIFORMAT     ColorFormat;
    PHYSICAL_ADDRESS ScanoutPhys;
    PVOID            ScanoutVirt;
    SIZE_T           ScanoutAllocBytes;
    VC7_SCANOUT_SURFACE PrimarySurface;
    PHYSICAL_ADDRESS CurrentPrimarySegOffset; /* Segment 1 offset for CrtcVsync notify */

    /* HVS6 MPO3 per-layer persistent state (Layer 0 = top-most, Layer 2 = bottom-most) */
    BOOLEAN          MpoFlipMode;
    BOOLEAN          MpoActive;
    ULONG            MpoActivePlaneCount;
    VC7_HVS_PLANE_DESC MpoPlanes[VC7_MPO_MAX_PLANES];
    ULONGLONG        MpoLastPresentId[VC7_MPO_MAX_PLANES];
    BOOLEAN          MpoLayerSeen[VC7_MPO_MAX_PLANES];

    /* Path mapping */
    ULONG            AttachedTargetMask; /* bit 0 = HDMI0, bit 1 = HDMI1 */
    D3DKMDT_VIDPN_PRESENT_PATH_ROTATION Rotation;

    /* Hardware cursor double-buffer */
    PHYSICAL_ADDRESS CursorPhys[2];
    PVOID            CursorVirt[2];
    PULONG           CursorRawPixels;
    ULONG            CursorFrontIdx;
    BOOLEAN          CursorVisible;
    BOOLEAN          CursorHasShape;
    ULONG            CursorWidth;
    ULONG            CursorHeight;
    ULONG            CursorHotX;
    ULONG            CursorHotY;
    LONG             CursorX;
    LONG             CursorY;
} VC7_SOURCE_STATE, *PVC7_SOURCE_STATE;

/* WDDM 2.7 Kernel Objects (M2.1) */
#define VC7_PT_SLOT_EMPTY           0UL
#define VC7_PT_SLOT_ACTIVE          1UL

typedef struct _VC7_PROCESS_CTX VC7_PROCESS_CTX, *PVC7_PROCESS_CTX;

typedef struct _VC7_PT_MAP_ENTRY {
    ULONGLONG        PhysAddr;  /* 4-KB aligned physical address of VidMm page table page */
    PVOID            CpuVa;     /* System-process TTBR0_EL1 pointer (valid ONLY inside UpdatePageTable) */
    PVOID            ShadowKva; /* 4-KB POOL_FLAG_NON_PAGED TTBR1_EL1 kernel mirror valid at any IRQL/process */
    PVC7_PROCESS_CTX OwnerProc; /* Owning WDDM process context when linked on OwnerProc->PtPageList */
    LIST_ENTRY       ProcLink;  /* Doubly-linked node on OwnerProc->PtPageList (valid iff OwnerProc != NULL) */
    ULONG            Level;     /* 0 = Leaf PT, 1 = Root PD */
    ULONG            InUse;     /* VC7_PT_SLOT_EMPTY / ACTIVE */
    ULONG            WriteGen;  /* Non-zero monotonic generation incremented on Level-0 PTE updates */
} VC7_PT_MAP_ENTRY, *PVC7_PT_MAP_ENTRY;

struct _VC7_PROCESS_CTX {
    LIST_ENTRY ListEntry;
    LIST_ENTRY PtPageList;
    HANDLE     DxgkProcessHandle;
    HANDLE     ProcessId;
    ULONGLONG  ProcessSeq;
    BOOLEAN    IsSystemProcess;
    BOOLEAN    MultiRootPd;
    ULONGLONG  RootPdPhys;
    PVOID      RootPdCpuVa;
    volatile LONG   Generation;
    volatile LONG64 Node0ClJobs;
};

typedef struct _VC7_DEVICE_EXTENSION VC7_DEVICE_EXTENSION, *PVC7_DEVICE_EXTENSION;

typedef struct _VC7_DEVICE_CTX {
    PVC7_DEVICE_EXTENSION Ext;
    PVC7_PROCESS_CTX      Process;
    HANDLE                DxgkDeviceHandle;
    BOOLEAN               IsSystemDevice;
    BOOLEAN               IsGdiDevice;
} VC7_DEVICE_CTX, *PVC7_DEVICE_CTX;

#define VC7_VALID_DIGEST_SLOTS      8UL
#define VC7_SUBMIT_INLINE_PKTS      32UL
#define VC7_KERNEL_PKT_CACHE_SLOTS  64UL
#define VC7_RECENT_CTX_SLOTS        4UL
#define VC7_VALID_SPAN_SLOTS        8UL

typedef struct _VC7_VALID_VA_SPAN {
    ULONGLONG BaseVa;
    ULONGLONG EndVa;
    BOOLEAN   Writeable;
} VC7_VALID_VA_SPAN;

typedef struct _VC7_VALID_DIGEST_ENTRY {
    ULONGLONG      CommandsVa;
    ULONG          CommandLength;
    LONG           MmuUnmapGen;
    ULONGLONG      Digest64;
    ULONGLONG      CmdPageGpuVa;
    SIZE_T         CmdPageVramOffset;
    ULONGLONG      CmdPageRootPd;
    BOOLEAN        HasVramPage;
    BOOLEAN        HasCachedPkts;
    ULONG          Seq;
    ULONG          CachedPktCount;
    PVC7_CMD_PACKET HeapPkts;
    VC7_CMD_PACKET CachedPkts[VC7_SUBMIT_INLINE_PKTS];
} VC7_VALID_DIGEST_ENTRY;

typedef struct _VC7_KERNEL_PKT_CACHE_ENTRY {
    ULONGLONG      EndCpuVa;
    VC7_CMD_PACKET Pkt;
} VC7_KERNEL_PKT_CACHE_ENTRY;

typedef struct _VC7_PKT_VALID_CACHE {
    ULONGLONG         LastQmaVa;
    ULONG             LastQmsBytes;
    ULONG             LastQtsVa;
    ULONGLONG         LastQtsLen;
    ULONGLONG         LastTargetVa;
    ULONGLONG         LastTargetBytes;
    ULONG             NextSpanSlot;
    VC7_VALID_VA_SPAN Spans[VC7_VALID_SPAN_SLOTS];
} VC7_PKT_VALID_CACHE, *PVC7_PKT_VALID_CACHE;

#define VC7_VALIDATE_STREAM_SCRATCH_BYTES \
    (sizeof(VC7_CMD_STREAM_HEADER) + (VC7_CMD_MAX_PACKETS * sizeof(VC7_CMD_PACKET)))

#define VC7_CMD_PAGE_CACHE_SLOTS 8UL

typedef struct _VC7_GPU_CONTEXT {
    PVC7_DEVICE_CTX        Device;
    PVC7_PROCESS_CTX       Process;
    HANDLE                 DxgkContextHandle;
    UINT                   NodeOrdinal;
    UINT                   EngineAffinity;
    BOOLEAN                IsSystemContext;
    BOOLEAN                IsGdiContext;
    BOOLEAN                IsVirtualAddressing;
    ULONGLONG              RootPdRawAddr;
    ULONGLONG              RootPdPhys;
    UINT                   RootPdNumEntries;
    volatile LONG          DigestBusy;
    ULONG                  ValidDigestCursor;
    ULONG                  ValidDigestSeq;
    VC7_VALID_DIGEST_ENTRY ValidDigests[VC7_VALID_DIGEST_SLOTS];
    LONG                   PktValidCacheUnmapGen;
    ULONGLONG              PktValidCacheRootPd;
    VC7_PKT_VALID_CACHE    PktValidCache;
    ULONG                  CmdPageNextSlot;
    ULONGLONG              CmdPageGpuVa[VC7_CMD_PAGE_CACHE_SLOTS];
    SIZE_T                 CmdPageVramOffset[VC7_CMD_PAGE_CACHE_SLOTS];
    ULONGLONG              CmdPageRootPd;
    LONG                   CmdPageUnmapGen;
    volatile LONG          ValidateScratchBusy;
    DECLSPEC_ALIGN(8) UCHAR ValidateStreamScratch[VC7_VALIDATE_STREAM_SCRATCH_BYTES];
    volatile LONG          HevcPicScratchBusy;
    PVOID                  HevcValidatePicScratch;
    SIZE_T                 HevcValidatePicScratchBytes;
} VC7_GPU_CONTEXT, *PVC7_GPU_CONTEXT;

typedef struct _VC7_CONTIG_STANDBY_ENTRY {
    PVOID               Virt;
    PHYSICAL_ADDRESS    Phys;
    SIZE_T              AlignedBytes;
    MEMORY_CACHING_TYPE CacheType;
} VC7_CONTIG_STANDBY_ENTRY;

#define VC7_HEVC_STANDBY_SLOTS      96UL
#define VC7_HEVC_STANDBY_MIN_BYTES  (256ULL * 1024ULL)
#define VC7_HEVC_STANDBY_MAX_BYTES  (448ULL * 1024ULL * 1024ULL)

typedef struct _VC7_CONTIG_SLICE {
    PVOID            Virt;
    PHYSICAL_ADDRESS Phys;
    PVOID            ChromaVirt;
    PHYSICAL_ADDRESS ChromaPhys;
    PVOID            ColMvVirt;
    PHYSICAL_ADDRESS ColMvPhys;
    SIZE_T           LumaAllocBytes;
    SIZE_T           ChromaAllocBytes;
    SIZE_T           ColMvAllocBytes;
    SIZE_T           TotalBytes;
    ULONG            LumaBytes;
    ULONG            ChromaOffset;
    ULONG            ChromaBytes;
    ULONG            ColMvOffset;
    ULONG            ColMvBytes;
    ULONG            LumaColHeight;
    ULONG            ChromaColHeight;
    ULONG            ColMvStride64B;
    BOOLEAN          Allocated;
    volatile LONG64  QueuedDecodeSeq;
    volatile LONG64  CompletedDecodeSeq;
} VC7_CONTIG_SLICE, *PVC7_CONTIG_SLICE;

static __forceinline ULONGLONG
Vc7MapSliceRelOffToPhys(
    _In_ ULONGLONG LumaPhys,
    _In_ ULONGLONG ChromaPhys,
    _In_ ULONGLONG ColMvPhys,
    _In_ ULONG ChromaOff,
    _In_ ULONG ColMvOff,
    _In_ ULONGLONG RelOff
)
{
    if (RelOff < (ULONGLONG)ChromaOff || ChromaPhys == 0ULL) {
        return LumaPhys + RelOff;
    }
    if (RelOff < (ULONGLONG)ColMvOff || ColMvPhys == 0ULL) {
        return ChromaPhys + (RelOff - (ULONGLONG)ChromaOff);
    }
    return ColMvPhys + (RelOff - (ULONGLONG)ColMvOff);
}

#define VC7_MPO_MASTER_SLOTS        512UL

typedef struct _VC7_MASTER_MPO_SLOT {
    volatile LONG     Gen;              /* Odd = allocated/live, Even = free */
    volatile LONG     IsResidentInSeg1; /* 1 = resident in Segment 1, 0 = not */
    volatile LONGLONG SegmentOffset;    /* Physical byte offset inside Segment 1 */
    ULONG             CookieHi;         /* User-mode process cookie from priv.Reserved */
    ULONG             CookieLo;         /* User-mode sequence cookie from priv.PadV1 */
    ULONGLONG         OwnerPdPhys;      /* Producer RootPdPhys */
    ULONGLONG         OwnerGpuVa;       /* Producer GpuVa */
    ULONGLONG         ReaderPdPhys;     /* Compositor/DWM RootPdPhys */
    ULONGLONG         ReaderGpuVa;      /* Compositor/DWM GpuVa */
} VC7_MASTER_MPO_SLOT;

typedef struct _VC7_ALLOCATION {
    ULONG        Magic;
    ULONG        Tier;       /* VC7_ALLOC_TIER */
    ULONG        Flags;      /* VC7_ALLOC_FLAG_* */
    SIZE_T       SizeBytes;
    ULONG        Width;
    ULONG        Height;
    ULONG        PitchBytes;
    D3DDDIFORMAT Format;
    ULONG        Layout;
    ULONG        VidPnSourceId;
    ULONG        SegmentId;  /* 1 = LocalVram, 2 = ImplicitSysMem */
    ULONGLONG    SegmentOffset;
    BOOLEAN      IsResidentInSeg1;
    USHORT       MipLevels;
    USHORT       ArraySize;
    ULONG        DxgiFormat;
    ULONG        TilingMode;
    ULONG        UifPaddedHeightBlocks;
    ULONG        LayerStrideBytes;
    ULONG        Plane1OffsetBytes;
    ULONG        Plane1PitchBytes;
    ULONG        ColorSpace;
    ULONGLONG    ModifierCookie;
    ULONG        MpoSlotIdx; /* 1..VC7_MPO_MASTER_SLOTS (0 = none) */
    ULONG        MpoSlotGen; /* Odd generation cookie matching Ext->MpoMasterSlots */

    /* HEVC-WP4: Lazy per-slice 38-bit contiguous SAND128 DPB backing (0 B boot carveout) */
    LIST_ENTRY        HevcAllocLink;
    BOOLEAN           HasContigSlices;
    BOOLEAN           HevcLinkActive;
    BOOLEAN           ZeroedOnce;
    ULONG             HevcSlotId;
    HANDLE            OwnerProcessId;
    PVC7_PROCESS_CTX  OwnerProcess;
    ULONGLONG         OwnerProcessSeq;
    ULONG             ContigSliceCount;
    PVC7_CONTIG_SLICE ContigSlices;
    PVC7_PROCESS_CTX  SharedReaders[8];
    HANDLE            SharedReaderPids[8];
    ULONGLONG         SharedReaderSeqs[8];
    ULONG             SharedReaderRefs[8];
} VC7_ALLOCATION, *PVC7_ALLOCATION;

typedef enum _VC7_NODE0_STAGE {
    Vc7StageIdle        = 0,
    Vc7StageWaitTfu     = 1,
    Vc7StageWaitBcl     = 2,
    Vc7StageWaitRcl     = 3,
    Vc7StageWaitCsd     = 4,
    Vc7StageTestHang    = 5
} VC7_NODE0_STAGE;

typedef struct _VC7_NODE0_JOB {
    BOOLEAN        InUse;
    BOOLEAN        IsPaging;
    BOOLEAN        IsFaulted;
    BOOLEAN        IsAborted;
    BOOLEAN        DeferredFetch;
    BOOLEAN        DeferredIsKernel;
    NTSTATUS       FaultStatus;
    UINT           SubmissionFenceId;
    ULONGLONG      RootPdPhys;
    PVC7_PROCESS_CTX OwnerProcess;
    HANDLE         OwnerProcessId;
    ULONGLONG      DeferredGpuVa;
    ULONGLONG      DeferredKernelEndVa;
    ULONG          DeferredSize;
    ULONG          PacketCount;
    ULONG          CurrentPacketIdx;
    ULONG          Stage;       /* VC7_NODE0_STAGE */
    LARGE_INTEGER  SubmitQpc;
    VC7_CMD_PACKET Packets[VC7_CMD_MAX_PACKETS];
} VC7_NODE0_JOB, *PVC7_NODE0_JOB;

typedef enum _VC7_NODE1_STAGE {
    Vc7Node1StageIdle         = 0,
    Vc7Node1StageWaitWork     = 1,
    Vc7Node1StageWaitPhase1   = 2,
    Vc7Node1StageWaitPhase2   = 3,
    Vc7Node1StageTestHang     = 4,
    Vc7Node1StagePrep         = 5,
    Vc7Node1StageP1DoneWaitP2 = 6
} VC7_NODE1_STAGE;

typedef struct _VC7_NODE1_P2_SNAP {
    ULONG     ScratchIdx;
    ULONGLONG PuPhys;
    ULONGLONG CoeffPhys;
    ULONG     P2CtbHeight;
    ULONG     P2PicSize;
    ULONG     P2Config;
    ULONG     P2CurrPoc;
    ULONG     P2PuStride64B;
    ULONG     P2CoeffStride64B;
    ULONGLONG P2DstYPhys;
    ULONG     P2DstYStride64B;
    ULONGLONG P2DstCPhys;
    ULONG     P2DstCStride64B;
    ULONGLONG P2ColMvWrPhys;
    ULONG     P2ColMvWrStride64B;
    ULONGLONG P2ColMvRdPhys;
    ULONG     P2ColMvRdStride64B;
    ULONGLONG P2RefYPhys[VC7_HEVC_MAX_DPB_REFS];
    ULONG     P2RefYStride64B[VC7_HEVC_MAX_DPB_REFS];
    ULONGLONG P2RefCPhys[VC7_HEVC_MAX_DPB_REFS];
    ULONG     P2RefCStride64B[VC7_HEVC_MAX_DPB_REFS];
    ULONG     OutAllocSlot;
    ULONG     OutSubslice;
    LONG64    DecodeSeq;
} VC7_NODE1_P2_SNAP, *PVC7_NODE1_P2_SNAP;

typedef struct _VC7_NODE1_JOB {
    BOOLEAN        InUse;
    BOOLEAN        IsFaulted;
    BOOLEAN        IsAborted;
    BOOLEAN        DeferredFetch;
    BOOLEAN        DeferredIsKernel;
    BOOLEAN        RetriedScratchGrow;
    BOOLEAN        Phase2Prepared;
    NTSTATUS       FaultStatus;
    UINT           SubmissionFenceId;
    ULONGLONG      RootPdPhys;
    PVC7_PROCESS_CTX OwnerProcess;
    HANDLE         OwnerProcessId;
    ULONGLONG      DeferredGpuVa;
    ULONGLONG      DeferredKernelEndVa;
    ULONG          DeferredSize;
    ULONG          PacketCount;
    ULONG          CurrentPacketIdx;
    ULONG          Stage;       /* VC7_NODE1_STAGE */
    VC7_CMD_PACKET Packets[VC7_CMD_MAX_PACKETS];

    /* Snapshot of ping-pong Phase-1 / Phase-2 parameters populated during preparation (TOCTOU-free) */
    ULONG          ScratchIdx;
    ULONGLONG      P1PuPhys;
    ULONGLONG      P1CoeffPhys;
    ULONGLONG      P1CmdBufPhys;
    ULONG          P2CtbHeight;
    ULONG          P2PicSize;
    ULONG          P2Config;
    ULONG          P2CurrPoc;
    ULONG          P2PuStride64B;
    ULONG          P2CoeffStride64B;
    ULONGLONG      P2DstYPhys;
    ULONG          P2DstYStride64B;
    ULONGLONG      P2DstCPhys;
    ULONG          P2DstCStride64B;
    ULONGLONG      P2ColMvWrPhys;
    ULONG          P2ColMvWrStride64B;
    ULONGLONG      P2ColMvRdPhys;
    ULONG          P2ColMvRdStride64B;
    ULONGLONG      P2RefYPhys[VC7_HEVC_MAX_DPB_REFS];
    ULONG          P2RefYStride64B[VC7_HEVC_MAX_DPB_REFS];
    ULONGLONG      P2RefCPhys[VC7_HEVC_MAX_DPB_REFS];
    ULONG          P2RefCStride64B[VC7_HEVC_MAX_DPB_REFS];
    ULONG          P1CmdCount;
    ULONG          OutAllocSlot;
    ULONG          OutSubslice;
    LONG64         DecodeSeq;
} VC7_NODE1_JOB, *PVC7_NODE1_JOB;

typedef struct _VC7_VSYNC_HW_POSTED {
    BOOLEAN          Valid;
    BOOLEAN          MpoFlipMode;
    BOOLEAN          LayerSeen[VC7_MPO_MAX_PLANES];
    PHYSICAL_ADDRESS PrimarySegOffset;
    ULONGLONG        PresentId[VC7_MPO_MAX_PLANES];
} VC7_VSYNC_HW_POSTED, *PVC7_VSYNC_HW_POSTED;

#define VC7_NOTIFY_PEND_VSYNC0       0x1L
#define VC7_NOTIFY_PEND_VSYNC1       0x2L
#define VC7_NOTIFY_PEND_NODE0        0x4L
#define VC7_NOTIFY_PEND_NODE1        0x8L

struct _VC7_DEVICE_EXTENSION {
    PDEVICE_OBJECT            PhysicalDeviceObject;
    HANDLE                    DxgkDeviceHandle;
    DXGKRNL_INTERFACE         DxgkInterface;

    BOOLEAN                   FullWddmMode;     /* FALSE = M1 KMDOD, TRUE = M2.1 WDDM 2.7 */
    BOOLEAN                   AllowTdrFaultInject;

    VC7_MMIO_REGION           Mmio[Vc7MmioCount];
    ULONG                     MmioMappedCount;
    ULONG                     IrqCount;

    BOOLEAN                   Started;
    BOOLEAN                   Removing;
    BOOLEAN                   IsSteppingD0;
    ULONG                     HvsVersion;
    ULONG                     HvsCxmSize;
    ULONG                     HvsLbmSize;
    ULONG                     HvsUbmSize;
    ULONG                     HsmClockHz;
    ULONG                     V3dClockHz;
    ULONG                     V3dMinClockHz;
    ULONG                     V3dMidClockHz;
    ULONG                     V3dMaxClockHz;
    ULONG                     V3dBoostClockHz;
    ULONG                     CoreClockHz;
    ULONG                     CoreMinClockHz;
    ULONG                     CoreMidClockHz;
    ULONG                     CoreMaxClockHz;
    ULONG                     CoreFloorClockHz;
    ULONG                     CoreBoostClockHz;
    ULONG                     DcacheLineBytes;

    /* Dynamic V3D & VPU (CORE) clock scaling governor (4.1 / BD-05 3-tier DVFS) */
    BOOLEAN                   DynClkEnabled;
    BOOLEAN                   StablePowerState;
    ULONG                     GpuClkIdleTicksMax;
    volatile LONG             GpuClkReady;
    volatile LONG             GpuClkDesiredBoost;
    volatile LONG             GpuClkBoosted;
    volatile LONG             GpuClkWorkQueued;
    volatile LONG             GpuClkIdleStreak;
    volatile LONG             GpuClkTimerArmed;
    ULONGLONG                 GpuClkLastSeenJobs;
    volatile LONGLONG         GpuClkLast3dSubmit100ns;
    volatile LONGLONG         GpuClkBoostUpCount;
    volatile LONGLONG         GpuClkBoostDnCount;
    PEX_TIMER                 ClkIdleTimer;
    PIO_WORKITEM              ClkWorkItem;

    /* V3D 7.1.6 silicon identification registers (read while SMS awake) */
    ULONG                     V3dHubIdent0;
    ULONG                     V3dHubIdent1;
    ULONG                     V3dHubIdent2;
    ULONG                     V3dHubIdent3;
    ULONG                     V3dHubUifCfg;
    ULONG                     V3dMmuDebugInfo;
    ULONG                     V3dCore0Ident0;
    ULONG                     V3dCore0Ident1;
    ULONG                     V3dCore0Ident2;

    /* Post display GOP handoff state & non-empty black fallback plane */
    BOOLEAN                   HasPostDisplayInfo;
    DXGK_DISPLAY_INFORMATION  PostDisplayInfo;
    PHYSICAL_ADDRESS          BlankPlanePhys;
    PVOID                     BlankPlaneVirt;

    /* Synchronization */
    KSPIN_LOCK                HvsLock;
    KSPIN_LOCK                MmuLock;
    KSPIN_LOCK                Node0Lock;
    KEVENT                    MboxLockEvent;
    KMUTEX                    ModeLock;

    /* Interrupt enables, Synthetic 60 Hz CRTC_VSYNC timer & HPD DPC/Workitem */
    volatile BOOLEAN          PvVsyncEnabled[VC7_MAX_DISPLAY_TARGETS];
    volatile BOOLEAN          DesiredPvVsync[VC7_MAX_DISPLAY_TARGETS];
    volatile BOOLEAN          OsVsyncSourceEnabled[VC7_MAX_DISPLAY_TARGETS];
    volatile BOOLEAN          PvCloneFollower[VC7_MAX_DISPLAY_TARGETS];
    volatile LONG             PendingPvIrqSync;
    volatile LONG             SynthVsyncMask;
    BOOLEAN                   SynthVsyncTimerArmed;
    LONGLONG                  SynthVsyncPeriod100ns;
    KSPIN_LOCK                SynthVsyncLock;
    PEX_TIMER                 SynthVsyncTimer;
    volatile ULONG            PvNextTargetHint;
    ULONGLONG                 QpcFrequency;
    ULONGLONG                 PvPeriodMinQpc;
    ULONGLONG                 PvPeriodMaxQpc;
    volatile ULONGLONG        PvLastVsyncQpc[VC7_MAX_DISPLAY_TARGETS];
    volatile ULONGLONG        PvRawVsyncQpc[VC7_MAX_DISPLAY_TARGETS];
    volatile ULONGLONG        PvPeriodEstQpc[VC7_MAX_DISPLAY_TARGETS];
    volatile BOOLEAN          OsVsyncInterruptEnabled;
    volatile BOOLEAN          HpdIrqEnabled;
    volatile BOOLEAN          V3dSmsAwake;
    volatile LONG             DispEofUnmaskedBits;
    volatile LONG             AonHpdUnmaskedBits;
    volatile LONG             PendingHpdWork;
    volatile LONG             HpdWorkItemQueued;
    volatile LONG             PendingHvsFlipMask;
    volatile LONG             PendingTfuDone;
    ULONG                     TfuPtShift;
    KDPC                      HpdDpc;
    KDPC                      HvsFlipDpc;
    BOOLEAN                   DisplayDoneNotified;
    PIO_WORKITEM              HpdWorkItem;

    /* Optional test hooks & V3D 7.1.6 MMU + TFU Blitter state */
    ULONG                     TestForceHpdMask;
    BOOLEAN                   HeadlessVirtualDisplay;
    BOOLEAN                   TestSimulateNoHpd;
    BOOLEAN                   TestSimulateNoEdid;
    BOOLEAN                   VisualTraceEnabled;
    NTSTATUS                  LastSyncNotifyStatus;
    const ULONG_PTR          *KiBugCheckDataPtr;
    KBUGCHECK_CALLBACK_RECORD BugCheckRecord;
    BOOLEAN                   BugCheckRegistered;
    volatile ULONG            LastQaiType;
    volatile ULONG            LastDdiId;
    BOOLEAN                   TfuReady;
    BOOLEAN                   TfuSelfTestPassed;
    BOOLEAN                   TfuWriteCoef3;
    volatile LONG             V3dMmioActive;
    ULONG                     TfuIisDiv;
    ULONG                     TfuIocDiv;
    volatile LONG             TfuBusy;
    ULONG                     TfuDiagStage;
    ULONG                     TfuDiagSmsRee;
    ULONG                     TfuDiagHubIdent1;
    ULONG                     TfuDiagMmuCtl;
    ULONG                     TfuDiagIntSts;
    ULONG                     TfuDiagDivPack;
    ULONG                     TfuDiagSampleGot;
    ULONG                     TfuDiagSampleExp;
    KEVENT                    TfuDoneEvent;
    PVOID                     MmuPtAllocVirt;
    SIZE_T                    MmuPtAllocBytes;
    PHYSICAL_ADDRESS          MmuPtPhys;
    PHYSICAL_ADDRESS          ActiveHwPtPhys;
    PULONG                    MmuPtVirt;
    PHYSICAL_ADDRESS          MmuScratchPhys;
    PVOID                     MmuScratchVirt;
    PHYSICAL_ADDRESS          TfuBouncePhys;
    PVOID                     TfuBounceVirt;
    SIZE_T                    TfuBounceBytes;

    /* WDDM 2.7 Segment 1 Local Scanout Carveout & GpuMmu Tracking (M2.1) */
    KSPIN_LOCK                MpoSlotLock;
    ULONG                     MpoSlotCursor;
    VC7_MASTER_MPO_SLOT       MpoMasterSlots[VC7_MPO_MASTER_SLOTS];
    PVOID                     LocalVramVirt;
    PHYSICAL_ADDRESS          LocalVramPhys;
    SIZE_T                    LocalVramBytes;
    SIZE_T                    SysApertureBytes;
    PVC7_PT_MAP_ENTRY         PtMapTable;
    LIST_ENTRY                ProcessList;
    ULONGLONG                 ActiveRootPdPhys;
    ULONGLONG                 PagingRootPdPhys;
    volatile LONG             MmuGlobalGen;
    volatile LONG             MmuUnscopedGen;
    volatile LONG             MmuUnmapGen;
    LONG                      ActiveMmuGen;
    ULONG                     ActivePdWriteGen;
    LONG                      ActiveUnscopedGen;
    ULONG                     PtNextWriteGen;
    BOOLEAN                   HwPtNeedsFullSync;
    PVC7_HW_PT_SLOT           HwPtSlots;
    ULONG                     HwPtSlotsAllocated;
    ULONG                     HwPtSlotCount;
    ULONGLONG                 HwPtUseCounter;

    /* WDDM 2.7 Node 0 Engine State & Pre-Allocated INT_OUTOMEM Ring (CPU 1 hot line) */
    BOOLEAN                   Node0Ready;
    PVOID                     BinnerOverflowVirt;
    PHYSICAL_ADDRESS          BinnerOverflowPhys;
    SIZE_T                    BinnerOverflowBytes;
    ULONG                     OverflowChunkCount;
    volatile LONG             OverflowNextChunk;
    volatile LONG             OverflowMaskCapped;
    PVC7_NODE0_JOB            Node0Ring;
    ULONG                     Node0Head;
    ULONG                     Node0Tail;
    ULONG                     Node0ActiveSlot;
    BOOLEAN                   Node0JobRunning;
    BOOLEAN                   Node0Notifying;
    volatile LONG             Node0ActiveHw;
    volatile LONG             V3dHubActiveIrqMask;
    volatile LONG             V3dCoreActiveIrqMask;
    volatile LONG             PendingV3dHubIrq;
    volatile LONG             PendingV3dCoreIrq;
    volatile LONG             PendingV3dFault;
    volatile ULONG            Node0LastSubmittedFence;
    volatile ULONG            Node0LastCompletedFence;
    volatile ULONG            Node0LastPreemptFence;
    volatile LONG             Node0EngineHung;
    volatile LONG             Node0DpcRescan;
    volatile LONG             Node0InReset;
    volatile LONG             PendingNotifyFlags;
    PHYSICAL_ADDRESS          PendingVsyncPhys[VC7_MAX_DISPLAY_TARGETS];
    ULONGLONG                 PendingVsyncQpc[VC7_MAX_DISPLAY_TARGETS];
    volatile LONG64           PendingVsyncCntpct[VC7_MAX_DISPLAY_TARGETS];
    BOOLEAN                   PendingVsyncUseMpo2[VC7_MAX_DISPLAY_TARGETS];
    ULONG                     PendingMpoVsyncCount[VC7_MAX_DISPLAY_TARGETS];
    VC7_VSYNC_HW_POSTED       TargetHwPosted[VC7_MAX_DISPLAY_TARGETS];
    DXGK_MULTIPLANE_OVERLAY_VSYNC_INFO2 PendingMpoVsyncInfo[VC7_MAX_DISPLAY_TARGETS][VC7_MPO_MAX_PLANES];
    volatile LONG             DeferNode0Kick;
    BOOLEAN                   PendingNotifyCompleted;
    UINT                      PendingCompletedFenceId;
    BOOLEAN                   PendingNotifyPreempt;
    BOOLEAN                   PreemptPending;
    UINT                      PendingPreemptFenceId;
    volatile LONG             ActiveProcessCount;
    ULONG                     KernelPktCursor;
    KDPC                      Node0Dpc;

    /* CPU 1 lockless ISR / Node 0 telemetry counters */
    volatile LONGLONG         IsrCount;
    volatile LONGLONG         TotalIsrTicks;
    volatile LONGLONG         VsyncCount[VC7_MAX_DISPLAY_TARGETS];
    volatile LONGLONG         HpdCount;
    volatile LONGLONG         TfuBlitCount;
    volatile LONG             MaxIsrTimeUs;
    volatile LONG             IsrOver15UsCount;
    volatile LONG             IsrCpuMask;
    volatile LONG             PrevIsrHighSample;
    volatile LONGLONG         Node0TfuJobs;
    volatile LONGLONG         Node0CsdJobs;
    volatile LONGLONG         Node0ClJobs;
    volatile LONGLONG         Node0GdiJobs;
    volatile LONGLONG         Node0PagingOps;
    volatile LONGLONG         OutomemSpillCount;
    volatile LONGLONG         MmuSyncCount;
    volatile LONGLONG         MmuFaultCount;
    volatile ULONG            LastMmuVioAddr;
    volatile ULONG            LastMmuFaultHubSts;
    volatile ULONG            LastMmuFaultVioId;
    volatile ULONG            LastMmuFaultMmuCtl;
    volatile ULONG            LastMmuFaultGmpSts;
    volatile ULONG            LastMmuFaultGmpVioAddr;
    volatile ULONG            LastMmuFaultStage;
    volatile ULONG            LastMmuFaultHwPte;
    volatile ULONG            LastMmuFaultShadowPte;
    volatile LONG             FirstMmuFaultDpcCaptured;
    volatile ULONG            FirstMmuFaultHubSts;
    volatile ULONG            FirstMmuFaultVioAddr;
    volatile ULONG            FirstMmuFaultVioId;
    volatile ULONG            FirstMmuFaultMmuCtl;
    volatile ULONG            FirstMmuFaultGmpSts;
    volatile ULONG            FirstMmuFaultGmpVioAddr;
    volatile ULONG            FirstMmuFaultStage;
    volatile ULONG            FirstMmuFaultHwPte;
    volatile ULONG            FirstMmuFaultShadowPte;
    volatile LONG             Node0TdrResetCount;
    volatile LONGLONG         CachedCleanBytes;
    volatile LONGLONG         CachedInvalBytes;

    /* 64-byte isolation pad so CPU 1 ISR/Node0 writes never false-share CPU 3 DPC cache lines */
    ULONGLONG                 CachePadCpu3Dpc[8];

    /* CPU 3 dedicated Vc7DpcRoutine / DxgkNotifyDpc state */
    volatile LONG             InDxgkDpc;
    volatile LONG             DxgkDpcPending;
    volatile LONGLONG         DpcCount;
    volatile LONG             MaxDpcTimeUs;
    volatile LONG             PrimaryFlips;
    volatile LONG             MpoFlips;
    volatile LONG             HvsMpoActivePlanes;
    volatile LONG             HvsMpoPeakPlanes;
    volatile LONG             MpoCheckCalls;
    volatile LONG             MpoCheckRejected;
    volatile LONG             LastMpoRejectInfo;
    ULONG                     TestLbmBudgetOverride;
    ULONG                     TestUpmBudgetOverride;
    PVOID volatile            LastValidCtx;
    PVOID volatile            RecentCtx[VC7_RECENT_CTX_SLOTS];
    PVOID volatile            RecentDigestPtr[VC7_RECENT_CTX_SLOTS];
    volatile LONG             RecentCtxCursor;
    PVOID volatile            RecentMpoAlloc[VC7_RECENT_CTX_SLOTS];
    volatile LONG             RecentMpoAllocCursor;
    volatile ULONGLONG        LastSignaledFenceCpuVa;
    KDPC                      DxgkNotifyDpc;

    /* Dual-display source state (hot flip fields) */
    VC7_SOURCE_STATE          Sources[VC7_MAX_DISPLAY_TARGETS];

    /* Hot Node 1 (BRCM2716 HEVC) ISR/DPC & Node 0 SAND128 detile PTE bind state in Page 0 */
    BOOLEAN                   Node1Ready;
    BOOLEAN                   HevcIrqsEnabled;
    KSPIN_LOCK                Node1Lock;
    KSPIN_LOCK                HevcAllocLock;
    volatile LONG             HevcContextCount;
    volatile LONG             HevcActiveSlices;
    PVC7_NODE1_JOB            Node1Ring;
    ULONG                     Node1Head;
    ULONG                     Node1Tail;
    ULONG                     Node1ActiveSlot;
    BOOLEAN                   Node1JobRunning;
    BOOLEAN                   Node1Notifying;
    BOOLEAN                   Node1P1Active;
    BOOLEAN                   Node1P2Active;
    ULONG                     Node1P1RingSlot;
    ULONG                     Node1P2ScratchIdx;
    ULONG                     Node1NextScratchIdx;
    ULONG                     Node1P2OutSlot;
    ULONG                     Node1P2OutSubslice;
    LONG64                    Node1P2DecodeSeq;
    volatile LONG64           HevcDecodeSeqGen;
    volatile LONG             Node0WaitHevc;
    volatile LONG             Node1ActiveHw;
    volatile LONG             PendingHevcIrq;
    volatile LONG             DeferNode1Kick;
    volatile ULONG            Node1LastSubmittedFence;
    volatile ULONG            Node1LastCompletedFence;
    volatile ULONG            Node1LastPreemptFence;
    volatile LONG             Node1EngineHung;
    volatile LONG             Node1DpcActive;
    volatile LONG             Node1InReset;
    BOOLEAN                   Node1PendingNotifyCompleted;
    UINT                      Node1PendingCompletedFenceId;
    BOOLEAN                   Node1PendingNotifyFaulted;
    UINT                      Node1PendingFaultedFenceId;
    NTSTATUS                  Node1PendingFaultStatus;
    BOOLEAN                   Node1PendingNotifyPreempt;
    BOOLEAN                   Node1PreemptPending;
    UINT                      Node1PendingPreemptFenceId;
    KDPC                      Node1Dpc;
    BOOLEAN                   ActiveDetileBindValid;
    BOOLEAN                   ActiveDetileReadOnly;
    ULONG                     ActiveDetileSrcOff;
    ULONG                     ActiveDetileChromaOff;
    ULONG                     ActiveDetileColMvOff;
    ULONGLONG                 ActiveDetileRootPd;
    ULONGLONG                 ActiveDetileTargetVa;
    ULONGLONG                 ActiveDetileByteLen;
    ULONGLONG                 ActiveDetileSlicePhys;
    ULONGLONG                 ActiveDetileChromaPhys;
    ULONGLONG                 ActiveDetileColMvPhys;

    /* Cold / multi-KB bulk tables kept past Page 0 so hot ISR/DPC state stays in 1 DTLB page */
    DXGK_MULTIPLANE_OVERLAY_VSYNC_INFO2 ActiveMpoVsyncInfo[VC7_MAX_DISPLAY_TARGETS][VC7_MPO_MAX_PLANES];
    VC7_KERNEL_PKT_CACHE_ENTRY KernelPktCache[VC7_KERNEL_PKT_CACHE_SLOTS];
    VC7_TARGET_STATE          Targets[VC7_MAX_DISPLAY_TARGETS];
    VC7_DISPLAY_TIMING        VidPnSavedTiming[VC7_MAX_DISPLAY_TARGETS];
    BOOLEAN                   HwPtDetileOverlayActive;
    ULONGLONG                 HwPtDetilePdeMask[VC7_DETILE_PDE_MASK_WORDS];
    ULONGLONG                 HwPdePhys[VC7_USER_PDE_COUNT];
    ULONG                     HwPdeGen[VC7_USER_PDE_COUNT];

    /* M3.4 Dual-HDMI Audio kernel callback seam & POR hardware state (cold tail) */
    BOOLEAN                   AudioHwVerified;
    BOOLEAN                   AudioRundownInit;
    ULONG                     TxMaiChannelMapPor[VC7_MAX_DISPLAY_TARGETS];
    volatile LONG             AudioProviderReady;
    EX_RUNDOWN_REF            AudioRundown;
    PCALLBACK_OBJECT          AudioCallbackObj;
    PVOID                     AudioCallbackReg;
    VC7_HDMI_AUDIO_INTERFACE  AudioInterface;

    /* HEVC-WP4: WDDM Node 1 PASSIVE_LEVEL / cold resource & telemetry state */
    KMUTEX                    CursorShapeMutex;
    KMUTEX                    HevcResourceMutex;
    LIST_ENTRY                HevcAllocList;
    volatile LONG             HevcNextSlotId;
    volatile LONGLONG         HevcAllocatedBytes;

    /* Lazy Phase-1 PU/COEFF scratch ring (32 MB -> 64 MB), Command-FIFO & Bitstream staging */
    PVOID                     HevcPuVirt;
    PHYSICAL_ADDRESS          HevcPuPhys;
    SIZE_T                    HevcPuBytes;
    PVOID                     HevcCoeffVirt;
    PHYSICAL_ADDRESS          HevcCoeffPhys;
    SIZE_T                    HevcCoeffBytes;
    PVOID                     HevcCmdBufVirt;
    PHYSICAL_ADDRESS          HevcCmdBufPhys;
    SIZE_T                    HevcCmdBufBytes;
    PVOID                     HevcBsVirt;
    PHYSICAL_ADDRESS          HevcBsPhys;
    SIZE_T                    HevcBsBytes;
    PVC7_HEVC_PIC_DESC        HevcPicDescScratch;
    SIZE_T                    HevcPicDescScratchBytes;

    /* Dynamic RPI_CLK_ID_HEVC clock governor (active boost -> 250 ms idle drop) */
    ULONG                     HevcClockHz;
    ULONG                     HevcMinClockHz;
    ULONG                     HevcMaxClockHz;
    volatile LONG             HevcClkReady;
    volatile LONG             HevcClkDesiredBoost;
    volatile LONG             HevcClkBoosted;
    volatile LONG             HevcClkTimerArmed;
    volatile LONG             HevcWorkQueued;
    volatile LONG             HevcWorkFlags;
    SIZE_T                    HevcWorkNeedBsBytes;
    PEX_TIMER                 HevcClkIdleTimer;
    PIO_WORKITEM              HevcWorkItem;
    volatile LONG             HpdWorkActive;
    volatile LONG             HpdWorkBiasHeld;
    KEVENT                    HpdWorkIdleEvent;
    volatile LONG             GpuClkWorkActive;
    volatile LONG             GpuClkWorkBiasHeld;
    KEVENT                    GpuClkWorkIdleEvent;
    volatile LONG             HevcWorkActive;
    volatile LONG             HevcWorkBiasHeld;
    KEVENT                    HevcWorkIdleEvent;
    volatile LONG64           NextProcessSeq;

    /* Node 1 telemetry counters */
    volatile LONGLONG         Node1FramesDecoded;
    volatile LONGLONG         Node1Phase1Errors;
    volatile LONGLONG         Node1ScratchGrows;
    volatile LONG             Node1TdrResetCount;
    volatile ULONG            Node1LastCtbCount;
    volatile ULONG            Node1LastP1Status;

    /* Preallocated 4-MB (1024-page) MDL for low-TLBI Vc7MmuCacheMaintainGpuRange */
    PVOID                     CacheMaintMdl;
    volatile LONG             CacheMaintMdlBusy;

    /* Driver-scoped >=5 MB contiguous physical block recycler (0 B at boot; 100% drained on StopDevice) */
    KSPIN_LOCK                HevcStandbyLock;
    volatile LONG             HevcStandbyEnabled;
    SIZE_T                    HevcStandbyBytes;
    ULONG                     HevcStandbyEvictCursor;
    VC7_CONTIG_STANDBY_ENTRY  HevcStandby[VC7_HEVC_STANDBY_SLOTS];
};

/* Register inline accessors */
FORCEINLINE ULONG
Vc7MmioRead32(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ VC7_MMIO_SLOT Slot,
    _In_ ULONG Offset
)
{
    if ((ULONG)Slot >= Vc7MmioCount || Ext->Mmio[Slot].Virt == NULL ||
        (Offset + sizeof(ULONG)) > Ext->Mmio[Slot].Length) {
        return 0;
    }
    return READ_REGISTER_ULONG((volatile ULONG *)((PUCHAR)Ext->Mmio[Slot].Virt + Offset));
}

FORCEINLINE VOID
Vc7MmioWrite32(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ VC7_MMIO_SLOT Slot,
    _In_ ULONG Offset,
    _In_ ULONG Value
)
{
    if ((ULONG)Slot >= Vc7MmioCount || Ext->Mmio[Slot].Virt == NULL ||
        (Offset + sizeof(ULONG)) > Ext->Mmio[Slot].Length) {
        return;
    }
    WRITE_REGISTER_ULONG((volatile ULONG *)((PUCHAR)Ext->Mmio[Slot].Virt + Offset), Value);
}

/* DIRQL-safe Device-nGnRnE MMIO accessors without full-system DSB SY stalls */
FORCEINLINE ULONGLONG
Vc7ReadCntpct(
    VOID
)
{
    return (ULONGLONG)_ReadStatusReg(ARM64_SYSREG(3, 3, 14, 0, 1));
}

FORCEINLINE ULONG
Vc7MmioRead32NoFence(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ VC7_MMIO_SLOT Slot,
    _In_ ULONG Offset
)
{
    if ((ULONG)Slot >= Vc7MmioCount || Ext->Mmio[Slot].Virt == NULL ||
        (Offset + sizeof(ULONG)) > Ext->Mmio[Slot].Length) {
        return 0;
    }
    return READ_REGISTER_NOFENCE_ULONG((volatile ULONG *)((PUCHAR)Ext->Mmio[Slot].Virt + Offset));
}

FORCEINLINE VOID
Vc7MmioWrite32NoFence(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ VC7_MMIO_SLOT Slot,
    _In_ ULONG Offset,
    _In_ ULONG Value
)
{
    if ((ULONG)Slot >= Vc7MmioCount || Ext->Mmio[Slot].Virt == NULL ||
        (Offset + sizeof(ULONG)) > Ext->Mmio[Slot].Length) {
        return;
    }
    WRITE_REGISTER_NOFENCE_ULONG((volatile ULONG *)((PUCHAR)Ext->Mmio[Slot].Virt + Offset), Value);
}

#define VC7_TRACE_YELLOW        0xFFFFFF00UL
#define VC7_TRACE_GREEN         0xFF00FF00UL
#define VC7_TRACE_RED           0xFFFF0000UL
#define VC7_TRACE_BLUE          0xFF00AAFFUL

FORCEINLINE VOID
Vc7TracePaintRect(
    _In_ PVOID BaseVa,
    _In_ ULONG PitchBytes,
    _In_ ULONG Slot,
    _In_ ULONG ColorArgb
)
{
    ULONG x0 = 8UL + (Slot * 16UL);
    for (ULONG dy = 4UL; dy < 16UL; dy++) {
        volatile ULONG *row = (volatile ULONG *)((PUCHAR)BaseVa + ((ULONGLONG)dy * PitchBytes));
        for (ULONG dx = 0; dx < 12UL; dx++) {
            row[x0 + dx] = ColorArgb;
        }
    }
}

FORCEINLINE VOID
Vc7TraceSlot(
    _In_opt_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ ULONG Slot,
    _In_ ULONG ColorArgb
)
{
    ULONG pitch;
    if (Ext == NULL || !Ext->VisualTraceEnabled || Slot >= 32UL) {
        return;
    }
    pitch = (Ext->Sources[0].Pitch >= (1280UL * 4UL)) ? Ext->Sources[0].Pitch : (1280UL * 4UL);
    if (Ext->Sources[0].ScanoutVirt != NULL &&
        ((ULONGLONG)pitch * 20ULL) <= Ext->Sources[0].ScanoutAllocBytes) {
        Vc7TracePaintRect(Ext->Sources[0].ScanoutVirt, pitch, Slot, ColorArgb);
    }
    if (Ext->LocalVramVirt != NULL && Ext->PrimaryFlips > 0) {
        ULONGLONG off = (ULONGLONG)Ext->Sources[0].CurrentPrimarySegOffset.QuadPart;
        if (off + ((ULONGLONG)pitch * 20ULL) <= Ext->LocalVramBytes) {
            Vc7TracePaintRect((PUCHAR)Ext->LocalVramVirt + off, pitch, Slot, ColorArgb);
        }
    }
    __dsb(_ARM64_BARRIER_SY);
}

FORCEINLINE VOID
Vc7DmaPrivRecordEnd(
    _Inout_opt_ PVC7_DMA_PRIV Priv,
    _In_ const VOID *EndDmaPtr,
    _In_ ULONG Flags
)
{
    if (Priv != NULL) {
        Priv->Magic        = VC7_DMA_PRIV_MAGIC;
        Priv->Flags        = VC7_DMA_PRIV_FLAG_KERNEL | Flags;
        Priv->LastEndCpuVa = (ULONGLONG)(ULONG_PTR)EndDmaPtr;
    }
}

/*
 * Lock-free +1 live-biased active reference count for PIO_WORKITEM rundown.
 * - Arm (PASSIVE_LEVEL, before opening producer gate): on the 0 -> 1 BiasHeld
 *   transition, resets Queued = 0, clears IdleEvent while Active == 0, and sets
 *   Active = 1 (no runtime KeClearEvent ever occurs; redundant Arm calls while
 *   BiasHeld == 1 are safe no-ops that preserve any in-flight Queued state).
 * - TryAcquire (any IRQL): CAS-increments Active iff Active > 0.
 * - Release (<= DISPATCH_LEVEL): decrements Active and signals IdleEvent on 0.
 * - Drain (PASSIVE_LEVEL, after closing producer gate & flushing DPCs): drops the
 *   +1 live bias (idempotent via BiasHeld) and waits on IdleEvent until Active == 0.
 */
_IRQL_requires_max_(PASSIVE_LEVEL)
FORCEINLINE VOID
Vc7WorkRundownArm(
    _Inout_ volatile LONG *Active,
    _Inout_ volatile LONG *BiasHeld,
    _Inout_ volatile LONG *Queued,
    _Inout_ PKEVENT IdleEvent
)
{
    if (InterlockedCompareExchange(BiasHeld, 1L, 0L) == 0L) {
        (VOID)InterlockedExchange(Queued, 0L);
        KeClearEvent(IdleEvent);
        (VOID)InterlockedExchange(Active, 1L);
    }
}

FORCEINLINE BOOLEAN
Vc7WorkRundownTryAcquire(
    _Inout_ volatile LONG *Active
)
{
    for (;;) {
        LONG cur = ReadAcquire(Active);
        if (cur <= 0L) {
            return FALSE;
        }
        if (InterlockedCompareExchange(Active, cur + 1L, cur) == cur) {
            return TRUE;
        }
    }
}

_IRQL_requires_max_(DISPATCH_LEVEL)
FORCEINLINE VOID
Vc7WorkRundownRelease(
    _Inout_ volatile LONG *Active,
    _Inout_ PKEVENT IdleEvent
)
{
    if (InterlockedDecrement(Active) == 0L) {
        KeSetEvent(IdleEvent, IO_NO_INCREMENT, FALSE);
    }
}

_IRQL_requires_max_(PASSIVE_LEVEL)
FORCEINLINE VOID
Vc7WorkRundownDrain(
    _Inout_ volatile LONG *Active,
    _Inout_ volatile LONG *BiasHeld,
    _Inout_ PKEVENT IdleEvent
)
{
    if (InterlockedExchange(BiasHeld, 0L) != 0L) {
        if (InterlockedDecrement(Active) != 0L) {
            (VOID)KeWaitForSingleObject(IdleEvent, Executive, KernelMode, FALSE, NULL);
        } else {
            KeSetEvent(IdleEvent, IO_NO_INCREMENT, FALSE);
        }
    } else {
        (VOID)KeWaitForSingleObject(IdleEvent, Executive, KernelMode, FALSE, NULL);
    }
}

FORCEINLINE BOOLEAN
Vc7ValidateSeg1ScanoutBounds(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ ULONGLONG SegOffset,
    _In_ ULONG Width,
    _In_ ULONG Height,
    _In_ ULONG PitchBytes
)
{
    ULONGLONG reqBytes;
    if (Ext == NULL || Ext->LocalVramBytes == 0 ||
        Width == 0 || Height == 0 || Width > 16384UL || Height > 16384UL ||
        PitchBytes < (Width * 4UL) ||
        SegOffset >= (ULONGLONG)Ext->LocalVramBytes) {
        return FALSE;
    }
    reqBytes = ((ULONGLONG)(Height - 1UL) * (ULONGLONG)PitchBytes) + ((ULONGLONG)Width * 4ULL);
    return (reqBytes <= ((ULONGLONG)Ext->LocalVramBytes - SegOffset)) ? TRUE : FALSE;
}

extern ULONG_PTR g_Vc7DriverImageBase;
extern PDRIVER_OBJECT g_Vc7DriverObject;

FORCEINLINE PDEVICE_OBJECT
Vc7GetWorkItemDeviceObject(
    _In_ PDEVICE_OBJECT FallbackPdo
)
{
    if (g_Vc7DriverObject != NULL &&
        g_Vc7DriverObject->DeviceObject != NULL &&
        g_Vc7DriverObject->DeviceObject->NextDevice == NULL) {
        return g_Vc7DriverObject->DeviceObject;
    }
    return FallbackPdo;
}

/* vc7_mbox.c */
_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Vc7MboxQueryClockRate(_In_ ULONG ClockId, _In_ ULONG TagId, _Out_ PULONG OutRateHz);

_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Vc7MboxSetClockRate(_In_ ULONG ClockId, _In_ ULONG RateHz, _Out_opt_ PULONG OutActualRateHz);

_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Vc7MboxSetV3dCoreRates(
    _In_ ULONG V3dRateHz,
    _In_ ULONG CoreRateHz,
    _Out_opt_ PULONG OutActualV3dHz,
    _Out_opt_ PULONG OutActualCoreHz
);

_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Vc7MboxSetClockState(_In_ ULONG ClockId, _In_ BOOLEAN Enable);

_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Vc7MboxSetDomainState(_In_ ULONG DomainId, _In_ BOOLEAN Enable);

_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Vc7MboxNotifyDisplayDone(VOID);

_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Vc7MboxEnsureClock(_In_ ULONG ClockId, _In_ ULONG DesiredHz, _Out_opt_ PULONG OutActualHz);

_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Vc7MboxConfigureDisplayClocks(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONG MaxPixelClockHz,
    _Out_opt_ PULONG OutHsmClockHz
);

/* Dynamic V3D & VPU (CORE) clock scaling governor (vc7_mbox.c) */
EXT_CALLBACK Vc7GpuClkIdleTimerCallback;

_IRQL_requires_max_(PASSIVE_LEVEL)
VOID Vc7GpuClkInitialize(_Inout_ PVC7_DEVICE_EXTENSION Ext);

_IRQL_requires_max_(PASSIVE_LEVEL)
VOID Vc7GpuClkShutdown(_Inout_ PVC7_DEVICE_EXTENSION Ext);

_IRQL_requires_max_(PASSIVE_LEVEL)
VOID Vc7GpuClkSuspend(_Inout_ PVC7_DEVICE_EXTENSION Ext);

_IRQL_requires_max_(PASSIVE_LEVEL)
VOID Vc7GpuClkResume(_Inout_ PVC7_DEVICE_EXTENSION Ext);

_IRQL_requires_max_(DISPATCH_LEVEL)
VOID Vc7GpuClkRequestBoost(_Inout_ PVC7_DEVICE_EXTENSION Ext);

_IRQL_requires_max_(DISPATCH_LEVEL)
VOID Vc7GpuClkRequestLevel(_Inout_ PVC7_DEVICE_EXTENSION Ext, _In_ LONG DesiredLevel);

FORCEINLINE VOID
Vc7GpuClkNotify3dActivity(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ LONG DesiredLevel
)
{
    if (ReadNoFence(&Ext->GpuClkDesiredBoost) >= DesiredLevel &&
        ReadNoFence(&Ext->GpuClkBoosted) >= DesiredLevel) {
        (VOID)InterlockedExchange(&Ext->GpuClkIdleStreak, 0L);
        return;
    }
    if (ReadNoFence(&Ext->GpuClkReady) != 0L) {
        Vc7GpuClkRequestLevel(Ext, DesiredLevel);
    }
}

FORCEINLINE VOID
Vc7GpuClkNotifyActivity(
    _Inout_ PVC7_DEVICE_EXTENSION Ext
)
{
    Vc7GpuClkNotify3dActivity(Ext, VC7_GPU_CLK_LEVEL_MID);
}

_IRQL_requires_max_(APC_LEVEL)
_Acquires_lock_(Ext->ModeLock)
FORCEINLINE VOID
Vc7AcquireModeLock(
    _Inout_ PVC7_DEVICE_EXTENSION Ext
)
{
    KeEnterCriticalRegion();
    (VOID)KeWaitForSingleObject(&Ext->ModeLock, Executive, KernelMode, FALSE, NULL);
}

_IRQL_requires_max_(APC_LEVEL)
_Releases_lock_(Ext->ModeLock)
FORCEINLINE VOID
Vc7ReleaseModeLock(
    _Inout_ PVC7_DEVICE_EXTENSION Ext
)
{
    KeReleaseMutex(&Ext->ModeLock, FALSE);
    KeLeaveCriticalRegion();
}

#define Vc7AcquireCursorShapeLock(Ext) \
    do { \
        KeEnterCriticalRegion(); \
        (VOID)KeWaitForSingleObject(&(Ext)->CursorShapeMutex, Executive, KernelMode, FALSE, NULL); \
    } while (0)

#define Vc7ReleaseCursorShapeLock(Ext) \
    do { \
        KeReleaseMutex(&(Ext)->CursorShapeMutex, FALSE); \
        KeLeaveCriticalRegion(); \
    } while (0)

/* hw_hvs6.c */
_IRQL_requires_max_(PASSIVE_LEVEL)
VOID Vc7Hvs6HwInit(_Inout_ PVC7_DEVICE_EXTENSION Ext);

VOID Vc7Hvs6StopChannel(_In_ PVC7_DEVICE_EXTENSION Ext, _In_ ULONG Channel);

VOID Vc7Hvs6InitChannel(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONG Channel,
    _In_ ULONG SourceId,
    _In_ const VC7_DISPLAY_TIMING *Timing
);

VOID Vc7Hvs6UpdateChannelPlanes(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONG TargetId,
    _In_ ULONG SourceId,
    _In_ BOOLEAN ForceBlank
);

VOID Vc7Hvs6SystemDisplaySwitch(
    _In_ PVC7_DEVICE_EXTENSION Ext,
    _In_ PHYSICAL_ADDRESS FbPhys,
    _In_ ULONG Width,
    _In_ ULONG Height,
    _In_ ULONG Pitch
);

ULONG Vc7Hvs6GetScanLine(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ ULONG Channel,
    _Out_ PBOOLEAN InVBlank
);

ULONG Vc7Hvs6GetDispStatus(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ ULONG Channel
);

BOOLEAN Vc7Hvs6CheckBudget(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ ULONG ActiveWidth0,
    _In_ ULONG ActiveWidth1,
    _In_ BOOLEAN ScaledPlane
);

ULONG Vc7Hvs6ColorSpaceToCscSlot(
    _In_ D3DDDI_COLOR_SPACE_TYPE ColorSpace,
    _In_ BOOLEAN IsYuv,
    _Out_opt_ PBOOLEAN OutSupported
);

BOOLEAN Vc7Hvs6ValidateAndEstimatePlane(
    _In_ const VC7_HVS_PLANE_DESC *Plane,
    _In_ ULONG TargetW,
    _In_ ULONG TargetH,
    _Out_ PULONG OutDlistWords,
    _Out_ PULONG OutUpmHandles,
    _Out_ PULONG OutUpmWords,
    _Out_ PULONG OutLbmWords
);

BOOLEAN Vc7Hvs6CheckSingleTargetPlanes(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ ULONG TargetId,
    _In_reads_(PlaneCount) const VC7_HVS_PLANE_DESC *Planes,
    _In_ ULONG PlaneCount,
    _Out_opt_ PULONG OutFailingIdx,
    _Out_ PULONG OutUsedHandles,
    _Out_ PULONG OutUsedUpmWords,
    _Out_ PULONG OutUsedLbmWords
);

BOOLEAN Vc7Hvs6CheckMpoBudget(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ ULONG TargetId,
    _In_reads_(PlaneCount) const VC7_HVS_PLANE_DESC *Planes,
    _In_ ULONG PlaneCount,
    _Out_opt_ PULONG OutFailingIdx
);

_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Vc7Hvs6EscapeMpoTest(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _Inout_ PVC7_MPO_ESCAPE_PACKET MpoPkt
);

/* hw_hdmi20.c */
_Success_(return != FALSE)
BOOLEAN Vc7HdmiFindTimingForMode(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ ULONG TargetId,
    _In_ ULONG Width,
    _In_ ULONG Height,
    _In_ ULONG Hz,
    _Out_ PVC7_DISPLAY_TIMING OutTiming
);
_IRQL_requires_max_(PASSIVE_LEVEL)
VOID Vc7HdmiProbeTarget(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONG TargetId,
    _In_ BOOLEAN CheckTestRegistry
);

_IRQL_requires_max_(PASSIVE_LEVEL)
VOID Vc7HdmiProbeAllTargets(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ BOOLEAN CheckTestRegistry
);

BOOLEAN Vc7HdmiReadLiveHpd(_In_ const VC7_DEVICE_EXTENSION *Ext, _In_ ULONG TargetId);

_IRQL_requires_max_(PASSIVE_LEVEL)
VOID Vc7EnableVirtualTargetMode(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONG TargetId,
    _In_ ULONG SourceId,
    _In_ const VC7_DISPLAY_TIMING *Timing
);

_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Vc7HdmiEnableMode(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONG TargetId,
    _In_ ULONG SourceId,
    _In_ const VC7_DISPLAY_TIMING *Timing
);

_IRQL_requires_max_(PASSIVE_LEVEL)
VOID Vc7HdmiDisableOutput(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONG TargetId,
    _In_ BOOLEAN PowerDownPhy
);

VOID Vc7PvSetVsyncInterrupt(_In_ PVC7_DEVICE_EXTENSION Ext, _In_ ULONG TargetId, _In_ BOOLEAN Enable);
VOID Vc7AonSetHpdInterrupt(_In_ PVC7_DEVICE_EXTENSION Ext, _In_ BOOLEAN Enable);
VOID Vc7RecomputeDesiredVsync(_Inout_ PVC7_DEVICE_EXTENSION Ext);

_IRQL_requires_max_(DISPATCH_LEVEL)
VOID Vc7SyncVsyncHwAndTimer(_Inout_ PVC7_DEVICE_EXTENSION Ext);

_IRQL_requires_max_(PASSIVE_LEVEL)
VOID Vc7HdmiAudioInitProvider(_Inout_ PVC7_DEVICE_EXTENSION Ext);

_IRQL_requires_max_(PASSIVE_LEVEL)
VOID Vc7HdmiAudioShutdownProvider(_Inout_ PVC7_DEVICE_EXTENSION Ext);

_IRQL_requires_max_(PASSIVE_LEVEL)
VOID Vc7HdmiAudioSilenceAllHw(_Inout_ PVC7_DEVICE_EXTENSION Ext);

_IRQL_requires_max_(DISPATCH_LEVEL)
VOID Vc7HdmiAudioNotifyPortEvent(
    _In_ PVC7_DEVICE_EXTENSION Ext,
    _In_ VC7_HDMI_AUDIO_EVENT Event,
    _In_ ULONG PortId
);

_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Vc7HdmiAudioEscapeTest(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _Inout_ PVC7_HDMI_AUDIO_ESCAPE_PACKET AudioPkt
);

/* vc7_vidpn.c */
_IRQL_requires_max_(PASSIVE_LEVEL)
VOID Vc7VidPnApplyAllTargets(_Inout_ PVC7_DEVICE_EXTENSION Ext);

DXGKDDI_ISSUPPORTEDVIDPN               Vc7IsSupportedVidPn;
DXGKDDI_RECOMMENDFUNCTIONALVIDPN       Vc7RecommendFunctionalVidPn;
DXGKDDI_ENUMVIDPNCOFUNCMODALITY        Vc7EnumVidPnCofuncModality;
DXGKDDI_SETVIDPNSOURCEVISIBILITY       Vc7SetVidPnSourceVisibility;
DXGKDDI_COMMITVIDPN                    Vc7CommitVidPn;
DXGKDDI_UPDATEACTIVEVIDPNPRESENTPATH   Vc7UpdateActiveVidPnPresentPath;
DXGKDDI_RECOMMENDMONITORMODES        Vc7RecommendMonitorModes;
DXGKDDI_QUERYVIDPNHWCAPABILITY         Vc7QueryVidPnHwCapability;

/* vc7_cursor.c & hw_v3d_tfu.c */
DXGKDDI_SETPOINTERSHAPE                Vc7SetPointerShape;
DXGKDDI_SETPOINTERPOSITION             Vc7SetPointerPosition;
_IRQL_requires_max_(PASSIVE_LEVEL)
VOID Vc7CursorReapplyRotation(_Inout_ PVC7_DEVICE_EXTENSION Ext, _In_ ULONG SourceId);

_IRQL_requires_max_(PASSIVE_LEVEL)
ULONG Vc7ReadServiceParamDword(_In_z_ PCWSTR ValueName, _In_ ULONG DefaultValue);

_IRQL_requires_max_(PASSIVE_LEVEL)
PVOID Vc7AllocContiguous40Bit(
    _In_ SIZE_T Bytes,
    _In_ MEMORY_CACHING_TYPE CacheType,
    _Out_ PPHYSICAL_ADDRESS OutPhys
);

VOID Vc7V3dMmuMapRange(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONG GpuVaBase,
    _In_ PHYSICAL_ADDRESS PhysBase,
    _In_ SIZE_T Bytes
);

VOID Vc7V3dMmucFlush(_In_ const VC7_DEVICE_EXTENSION *Ext);
VOID Vc7V3dMmuConfigureAndFlush(_In_ const VC7_DEVICE_EXTENSION *Ext, _In_ ULONG PtShift);
BOOLEAN Vc7V3dSmsEnsureAwake(_Inout_ PVC7_DEVICE_EXTENSION Ext);
VOID Vc7V3dSmsSleep(_Inout_ PVC7_DEVICE_EXTENSION Ext, _In_ BOOLEAN GateMboxClock);
BOOLEAN Vc7V3dSmsResetCore(_Inout_ PVC7_DEVICE_EXTENSION Ext);

_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Vc7TfuInitialize(_Inout_ PVC7_DEVICE_EXTENSION Ext);

_IRQL_requires_max_(PASSIVE_LEVEL)
VOID Vc7TfuShutdown(_Inout_ PVC7_DEVICE_EXTENSION Ext);

_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Vc7TfuPresentDisplayOnly(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ CONST DXGKARG_PRESENT_DISPLAYONLY *PresentArg
);

_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Vc7TfuEscapeBench(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONG Iterations
);

/* Shared M1/Full WDDM entry callbacks exported from dxgk_entry_m1.c */
NTSTATUS Vc7InitializeKmdod(
    _In_ PDRIVER_OBJECT DriverObject,
    _In_ PUNICODE_STRING RegistryPath
);

DXGKDDI_ADD_DEVICE                                    Vc7AddDevice;
DXGKDDI_START_DEVICE                                  Vc7StartDevice;
DXGKDDI_STOP_DEVICE                                   Vc7StopDevice;
DXGKDDI_REMOVE_DEVICE                                 Vc7RemoveDevice;
DXGKDDI_DISPATCH_IO_REQUEST                           Vc7DispatchIoRequest;
DXGKDDI_INTERRUPT_ROUTINE                             Vc7InterruptRoutine;
DXGKDDI_DPC_ROUTINE                                   Vc7DpcRoutine;
DXGKDDI_QUERY_CHILD_RELATIONS                         Vc7QueryChildRelations;
DXGKDDI_QUERY_CHILD_STATUS                            Vc7QueryChildStatus;
DXGKDDI_QUERY_DEVICE_DESCRIPTOR                       Vc7QueryDeviceDescriptor;
DXGKDDI_SET_POWER_STATE                               Vc7SetPowerState;
DXGKDDI_NOTIFY_ACPI_EVENT                             Vc7NotifyAcpiEvent;
DXGKDDI_RESET_DEVICE                                  Vc7ResetDevice;
DXGKDDI_UNLOAD                                        Vc7Unload;
DXGKDDI_QUERY_INTERFACE                               Vc7QueryInterface;
DXGKDDI_CONTROL_ETW_LOGGING                           Vc7ControlEtwLogging;
DXGKDDI_SETPALETTE                                    Vc7SetPalette;
DXGKDDI_ESCAPE                                        Vc7Escape;
DXGKDDI_COLLECTDBGINFO                                Vc7CollectDbgInfo;
DXGKDDI_GETSCANLINE                                   Vc7GetScanLine;
DXGKDDI_STOP_DEVICE_AND_RELEASE_POST_DISPLAY_OWNERSHIP Vc7StopDeviceAndReleasePostDisplayOwnership;
DXGKDDI_SYSTEM_DISPLAY_ENABLE                         Vc7SystemDisplayEnable;
DXGKDDI_SYSTEM_DISPLAY_WRITE                          Vc7SystemDisplayWrite;
DXGKDDI_GET_CHILD_CONTAINER_ID                        Vc7GetChildContainerId;
DXGKDDI_CONTROLINTERRUPT                              Vc7ControlInterrupt;
DXGKDDI_NOTIFY_SURPRISE_REMOVAL                       Vc7NotifySurpriseRemoval;

/* vc7_mmu.c (M2.1 4-KB GpuMmu + 3-Tier _CCA=0 Cache Coherency) */
_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Vc7MmuFullInitialize(_Inout_ PVC7_DEVICE_EXTENSION Ext);

_IRQL_requires_max_(PASSIVE_LEVEL)
VOID Vc7MmuFullShutdown(_Inout_ PVC7_DEVICE_EXTENSION Ext);

_IRQL_requires_max_(PASSIVE_LEVEL)
VOID Vc7MmuInitHwPtPool(_Inout_ PVC7_DEVICE_EXTENSION Ext);

_IRQL_requires_max_(PASSIVE_LEVEL)
VOID Vc7MmuFreeHwPtPool(_Inout_ PVC7_DEVICE_EXTENSION Ext);

VOID Vc7MmuRegisterPtPage(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONGLONG PhysAddr,
    _In_opt_ PVOID CpuVa,
    _In_ ULONG Level,
    _In_opt_ HANDLE hProcess,
    _In_ BOOLEAN InitialUpdate
);

VOID Vc7MmuUnregisterPtPage(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONGLONG PhysAddr
);

VOID Vc7MmuCleanupProcess(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _Inout_ PVC7_PROCESS_CTX Proc
);

ULONGLONG Vc7MmuNormalizePtAddr(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONGLONG AddrOrVa,
    _In_ ULONG Level,
    _In_opt_ HANDLE hProcess
);

_IRQL_requires_max_(DISPATCH_LEVEL)
NTSTATUS Vc7MmuUpdatePageTable(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ const DXGK_BUILDPAGINGBUFFER_UPDATEPAGETABLE *Update
);

_IRQL_requires_max_(DISPATCH_LEVEL)
VOID Vc7MmuFlushTlb(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONGLONG RootPdPhys
);

_Requires_lock_held_(Ext->MmuLock)
VOID Vc7MmuInvalidateRootPdHwSlotLocked(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONGLONG RootPdPhys
);

FORCEINLINE VOID
Vc7MmuRecordDetileOverlayPages(
    _Inout_ PBOOLEAN OverlayActive,
    _Inout_updates_(VC7_DETILE_PDE_MASK_WORDS) PULONGLONG DetilePdeMask,
    _In_ ULONG StartPage,
    _In_ ULONG EndPage
)
{
    ULONG startPde;
    ULONG endPde;

    if (EndPage <= StartPage) {
        return;
    }
    startPde = StartPage / VC7_L0_PTE_COUNT;
    endPde   = (EndPage - 1UL) / VC7_L0_PTE_COUNT;
    if (startPde >= VC7_USER_PDE_COUNT) {
        return;
    }
    if (endPde >= VC7_USER_PDE_COUNT) {
        endPde = VC7_USER_PDE_COUNT - 1UL;
    }
    *OverlayActive = TRUE;
    for (ULONG pde = startPde; pde <= endPde; pde++) {
        ULONG wordIdx = pde >> 6;
        ULONG bitIdx  = pde & 63UL;
        if (wordIdx < VC7_DETILE_PDE_MASK_WORDS) {
            DetilePdeMask[wordIdx] |= (1ULL << bitIdx);
        }
    }
}

_IRQL_requires_max_(DISPATCH_LEVEL)
BOOLEAN Vc7MmuSyncProcessToHw(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONGLONG RootPdPhys,
    _In_ BOOLEAN ForceFullSync
);

_IRQL_requires_max_(DISPATCH_LEVEL)
BOOLEAN Vc7MmuLookupGpuVa(
    _In_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONGLONG RootPdPhys,
    _In_ ULONGLONG GpuVa,
    _Out_ PULONGLONG OutPhysAddr,
    _Out_opt_ PBOOLEAN OutWriteable
);

_IRQL_requires_max_(DISPATCH_LEVEL)
BOOLEAN Vc7MmuValidateUserRange(
    _In_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONGLONG RootPdPhys,
    _In_ ULONGLONG GpuVa,
    _In_ ULONGLONG LengthBytes,
    _In_ BOOLEAN RequireWrite
);

_IRQL_requires_max_(DISPATCH_LEVEL)
BOOLEAN Vc7MmuValidateUserRangeCached(
    _In_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONGLONG RootPdPhys,
    _In_ ULONGLONG GpuVa,
    _In_ ULONGLONG LengthBytes,
    _In_ BOOLEAN RequireWrite,
    _Inout_opt_ PVC7_PKT_VALID_CACHE Cache
);

VOID Vc7CacheCleanInvalidateRange(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ PVOID Va,
    _In_ SIZE_T Bytes
);

VOID Vc7CacheInvalidateRange(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ PVOID Va,
    _In_ SIZE_T Bytes
);

_IRQL_requires_max_(DISPATCH_LEVEL)
VOID Vc7MmuCacheMaintainGpuRange(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONGLONG RootPdPhys,
    _In_ ULONGLONG GpuVa,
    _In_ ULONGLONG LengthBytes,
    _In_ BOOLEAN InvalidateOnly
);

_IRQL_requires_max_(DISPATCH_LEVEL)
NTSTATUS Vc7MmuCopyFromGpuVa(
    _In_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONGLONG RootPdPhys,
    _In_ ULONGLONG SrcGpuVa,
    _Out_writes_bytes_(Bytes) PVOID DstKernelBuf,
    _In_ SIZE_T Bytes
);

_IRQL_requires_max_(DISPATCH_LEVEL)
NTSTATUS Vc7MmuCopyToGpuVa(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONGLONG RootPdPhys,
    _In_ ULONGLONG DstGpuVa,
    _In_reads_bytes_(Bytes) CONST VOID *SrcKernelBuf,
    _In_ SIZE_T Bytes
);

_IRQL_requires_max_(DISPATCH_LEVEL)
NTSTATUS Vc7MmuFillGpuVa32(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONGLONG RootPdPhys,
    _In_ ULONGLONG DstGpuVa,
    _In_ ULONGLONG ByteCount,
    _In_ ULONG Pattern32
);

_IRQL_requires_max_(DISPATCH_LEVEL)
NTSTATUS Vc7MmuCopyGpuToGpuSw(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONGLONG RootPdPhys,
    _In_ ULONGLONG SrcGpuVa,
    _In_ ULONGLONG DstGpuVa,
    _In_ ULONGLONG ByteCount
);

_IRQL_requires_max_(DISPATCH_LEVEL)
VOID Vc7MmuInspectFaultPtes(
    _In_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONGLONG RootPdPhys,
    _In_ ULONG FaultVioReg,
    _Out_ PULONG OutHwPte,
    _Out_ PULONG OutShadowPte
);

/* vc7_node0.c (M2.1 Node 0 Engine, INT_OUTOMEM Ring, Monitored Fences & TDR) */
_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Vc7Node0Initialize(_Inout_ PVC7_DEVICE_EXTENSION Ext);

VOID Vc7Node0EnableHwIrqs(_In_ const VC7_DEVICE_EXTENSION *Ext);

_IRQL_requires_max_(PASSIVE_LEVEL)
VOID Vc7Node0Shutdown(_Inout_ PVC7_DEVICE_EXTENSION Ext);

BOOLEAN Vc7Node0HandleCoreInterrupt(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _Out_ PBOOLEAN OutQueueDpc
);

BOOLEAN Vc7Node0HandleHubInterrupt(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _Out_ PBOOLEAN OutQueueDpc
);

BOOLEAN Vc7Node0HandleInterrupt(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _Out_ PBOOLEAN OutQueueDpc
);

VOID Vc7Node0DpcProcess(_Inout_ PVC7_DEVICE_EXTENSION Ext);

_IRQL_requires_max_(DISPATCH_LEVEL)
VOID Vc7PrefetchDxgkDpcState(_In_ const VC7_DEVICE_EXTENSION *Ext);

_IRQL_requires_max_(DISPATCH_LEVEL)
VOID Vc7PumpDxgkNotify(_Inout_ PVC7_DEVICE_EXTENSION Ext);

_IRQL_requires_max_(DISPATCH_LEVEL)
VOID Vc7RecordKernelDmaPacket(
    _Inout_opt_ PVC7_DEVICE_EXTENSION Ext,
    _Inout_opt_ PVC7_DMA_PRIV Priv,
    _In_ const VOID *EndDmaPtr,
    _In_ ULONG Flags,
    _In_ const VC7_CMD_PACKET *Pkt
);

_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Vc7Node0ValidateSubmit(
    _In_ PVC7_DEVICE_EXTENSION Ext,
    _In_ CONST DXGKARG_VALIDATESUBMITCOMMAND *Args
);

_IRQL_requires_max_(DISPATCH_LEVEL)
NTSTATUS Vc7Node0SubmitVirtual(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ CONST DXGKARG_SUBMITCOMMANDVIRTUAL *Submit
);

_IRQL_requires_max_(DISPATCH_LEVEL)
NTSTATUS Vc7Node0Preempt(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ CONST DXGKARG_PREEMPTCOMMAND *Preempt
);

_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Vc7Node0ResetEngine(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _Out_opt_ PUINT OutLastAbortedFenceId
);

/* vc7_node1_hevc.c (HEVC-WP4 Node 1 BRCM2716 Engine, Lazy 38-Bit SAND128 Pool & Independent TDR) */
_IRQL_requires_max_(PASSIVE_LEVEL)
PVOID Vc7AllocContiguous38Bit(
    _Inout_opt_ PVC7_DEVICE_EXTENSION Ext,
    _In_ SIZE_T Bytes,
    _In_ MEMORY_CACHING_TYPE CacheType,
    _Out_ PPHYSICAL_ADDRESS OutPhys
);

_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Vc7Node1Initialize(_Inout_ PVC7_DEVICE_EXTENSION Ext);

VOID Vc7Node1EnableHwIrqs(_Inout_ PVC7_DEVICE_EXTENSION Ext);
VOID Vc7Node1DisableHwIrqs(_Inout_ PVC7_DEVICE_EXTENSION Ext);

_IRQL_requires_max_(PASSIVE_LEVEL)
VOID Vc7Node1Shutdown(_Inout_ PVC7_DEVICE_EXTENSION Ext);

_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Vc7Node1OnContextCreate(_Inout_ PVC7_DEVICE_EXTENSION Ext);

_IRQL_requires_max_(PASSIVE_LEVEL)
VOID Vc7Node1OnContextDestroy(_Inout_ PVC7_DEVICE_EXTENSION Ext);

_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Vc7Node1AllocContigSlices(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _Inout_ PVC7_ALLOCATION Alloc,
    _Inout_ PVC7_ALLOC_PRIV Priv
);

_IRQL_requires_max_(PASSIVE_LEVEL)
VOID Vc7Node1FreeContigSlices(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _Inout_ PVC7_ALLOCATION Alloc
);

VOID Vc7Node1BindAllocProcessBySlot(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONG AllocSlot,
    _In_opt_ PVC7_PROCESS_CTX Process
);

VOID Vc7Node1RegisterSharedOpen(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONG AllocSlot,
    _In_opt_ PVC7_PROCESS_CTX Process,
    _In_opt_ HANDLE ProcessId
);

VOID Vc7Node1UnregisterSharedOpen(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONG AllocSlot,
    _In_opt_ const VC7_PROCESS_CTX *Process,
    _In_opt_ HANDLE ProcessId
);

_IRQL_requires_max_(DISPATCH_LEVEL)
NTSTATUS Vc7Node1ExecuteDetileBind(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONGLONG RootPdPhys,
    _In_opt_ const VC7_PROCESS_CTX *OwnerProcess,
    _In_opt_ HANDLE OwnerProcessId,
    _In_ const VC7_CMD_PACKET *Pkt
);

_IRQL_requires_max_(DISPATCH_LEVEL)
NTSTATUS Vc7Node1ValidateDetileBind(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONGLONG RootPdPhys,
    _In_opt_ PVC7_PROCESS_CTX OwnerProcess,
    _In_opt_ HANDLE OwnerProcessId,
    _In_ const VC7_CMD_PACKET *Pkt
);

BOOLEAN Vc7Node1HandleInterrupt(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _Out_ PBOOLEAN OutQueueDpc
);

VOID Vc7Node1DpcProcess(_Inout_ PVC7_DEVICE_EXTENSION Ext);

_IRQL_requires_max_(DISPATCH_LEVEL)
VOID Vc7Node0RequestKick(_Inout_ PVC7_DEVICE_EXTENSION Ext);

_IRQL_requires_max_(DISPATCH_LEVEL)
VOID Vc7Node1RequestKick(_Inout_ PVC7_DEVICE_EXTENSION Ext);

_IRQL_requires_max_(DISPATCH_LEVEL)
BOOLEAN Vc7Node1ShouldDeferDetileBind(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ const VC7_CMD_PACKET *Pkt,
    _In_ LARGE_INTEGER SubmitQpc
);

_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Vc7Node1ValidateSubmit(
    _In_ PVC7_DEVICE_EXTENSION Ext,
    _In_ CONST DXGKARG_VALIDATESUBMITCOMMAND *Args
);

_IRQL_requires_max_(DISPATCH_LEVEL)
NTSTATUS Vc7Node1SubmitVirtual(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ CONST DXGKARG_SUBMITCOMMANDVIRTUAL *Submit
);

_IRQL_requires_max_(DISPATCH_LEVEL)
NTSTATUS Vc7Node1Preempt(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ CONST DXGKARG_PREEMPTCOMMAND *Preempt
);

_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Vc7Node1ResetEngine(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _Out_opt_ PUINT OutLastAbortedFenceId
);

_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Vc7Node1EscapeDiag(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _Inout_ PVC7_NODE1_ESCAPE_PACKET Pkt
);

/* vc7_gdi.c (M2.1 Hardware & Kernel GDI Accelerator) */
DXGKDDI_RENDERGDI Vc7RenderGdi;
DXGKDDI_RENDER    Vc7RenderKm;

_IRQL_requires_max_(DISPATCH_LEVEL)
NTSTATUS Vc7GdiExecutePacket(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONGLONG RootPdPhys,
    _In_ const VC7_CMD_PACKET *Pkt
);

_IRQL_requires_max_(DISPATCH_LEVEL)
VOID Vc7MpoMasterSlotBindGpuVa(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONG CookieHi,
    _In_ ULONG CookieLo,
    _In_ ULONGLONG RootPdPhys,
    _In_ ULONGLONG GpuVa,
    _In_ BOOLEAN IsReader,
    _In_ BOOLEAN InSeg1,
    _In_ ULONGLONG SegOff
);

#endif /* _VC7KM_H_ */
