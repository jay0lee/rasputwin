/*
 * RasPutWin - VideoCore VII Direct3D 11 User-Mode Driver (vc7umd11.h)
 *
 * Clean-room WDDM 2.2 / D3D11 UMD core declarations:
 *   - Adapter & WDDM 2.2 DDI version/capability negotiation
 *   - Virtual-addressed Node 0 context, 8-slot rolling WC CmdBo/ArenaBo ring & monitored fence
 *   - Persistent 512 KB chained QPU ShaderSlab allocator
 *   - Two-tier SRWLOCK + D3DWDDM2_2DDI runtime BLAKE3 shader cache
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: MIT
 */

#ifndef _VC7UMD11_H_
#define _VC7UMD11_H_

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef WIN32_NO_STATUS
#define WIN32_NO_STATUS
#endif

#include <windows.h>
#undef WIN32_NO_STATUS
#include <ntstatus.h>
#ifndef _VC7_NTSTATUS_DEFINED
#define _VC7_NTSTATUS_DEFINED
typedef LONG NTSTATUS;
#endif
#ifndef NT_SUCCESS
#define NT_SUCCESS(Status) (((NTSTATUS)(Status)) >= 0)
#endif

#include <d3d10umddi.h>
#include <intrin.h>
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifndef D3DDDIERR_DEVICEREMOVED
#define D3DDDIERR_DEVICEREMOVED ((HRESULT)0x88760870L)
#endif
#ifndef DXGI_DDI_ERR_WASSTILLDRAWING
#define DXGI_DDI_ERR_WASSTILLDRAWING ((HRESULT)0x887A000AL)
#endif
#ifndef D3DDDIERR_WASSTILLDRAWING
#define D3DDDIERR_WASSTILLDRAWING ((HRESULT)0x8876021CL)
#endif

#include "vc7_abi.h"
#include "vc7v3d.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * Frozen Ring, Arena, Slab & Cache Sizing Constants
 * ========================================================================= */

#define VC7_UMD_ADAPTER_MAGIC       0x41553756UL /* 'V7UA' */
#define VC7_UMD_DEVICE_MAGIC        0x44553756UL /* 'V7UD' */
#define VC7_UMD_RESOURCE_MAGIC      0x52553756UL /* 'V7UR' */
#define VC7_UMD_SRV_MAGIC           0x53563756UL /* 'V7VS' */
#define VC7_UMD_RTV_MAGIC           0x52563756UL /* 'V7VR' */
#define VC7_UMD_DSV_MAGIC           0x44563756UL /* 'V7VD' */
#define VC7_UMD_UAV_MAGIC           0x55563756UL /* 'V7VU' */
#define VC7_UMD_SHADER_MAGIC        0x48533756UL /* 'V7SH' */
#define VC7_UMD_LAYOUT_MAGIC        0x4C493756UL /* 'V7IL' */
#define VC7_UMD_BLEND_MAGIC         0x4C423756UL /* 'V7BL' */
#define VC7_UMD_RAST_MAGIC          0x53523756UL /* 'V7RS' */
#define VC7_UMD_DEPTH_MAGIC         0x53443756UL /* 'V7DS' */
#define VC7_UMD_SAMPLER_MAGIC       0x4D533756UL /* 'V7SM' */
#define VC7_UMD_QUERY_MAGIC         0x52513756UL /* 'V7QR' */
#define VC7_UMD_VP_ENUM_MAGIC       0x45503756UL /* 'V7PE' */
#define VC7_UMD_VP_MAGIC            0x50563756UL /* 'V7VP' */
#define VC7_UMD_VPIV_MAGIC          0x49563756UL /* 'V7VI' */
#define VC7_UMD_VPOV_MAGIC          0x4F563756UL /* 'V7VO' */
#define VC7_UMD_VDOV_MAGIC          0x44563756UL /* 'V7VD' */
#define VC7_UMD_VIDDEC_MAGIC        0x43443756UL /* 'V7DC' */

#define VC7_UMD_VP_MAX_STREAMS      8u
#define VC7_UMD_MAX_HEVC_DPB_SLICES 128u
#define VC7_UMD_HEVC_RING_SLOTS     4u

#define VC7_UMD_RING_SLOTS              8u
#define VC7_UMD_RING_EAGER_ARENAS       2u                         /* Eagerly alloc slots 0..1; lazy-alloc 2..7 on demand */
#define VC7_UMD_CMD_BO_BYTES            (64u * 1024u)              /* 64 KB command stream BO per slot */
#define VC7_UMD_ARENA_INIT_BYTES        (2u * 1024u * 1024u)       /* 2 MB initial WC arena BO per slot (avoids startup pass splits) */
#define VC7_UMD_ARENA_MID_BYTES         (4u * 1024u * 1024u)       /* 4 MB mid-tier WC arena on first overflow */
#define VC7_UMD_ARENA_MAX_BYTES         (24u * 1024u * 1024u)      /* 24 MB max WC arena (zero mid-frame flush on 1000+ fish) */
#define VC7_UMD_ARENA_BO_BYTES          VC7_UMD_ARENA_INIT_BYTES
#define VC7_UMD_QMA_BO_BYTES            (2u * 1024u * 1024u)       /* 2 MB lazy tile alloc BO (backed by 16 MB KMD INT_OUTOMEM pool) */
#define VC7_UMD_QTS_INIT_BYTES          (256u * 1024u)             /* 256 KB lazy TSDA BO (grows to 1 MB only for >2048^2 RTs) */
#define VC7_UMD_QTS_BO_BYTES            VC7_UMD_QTS_INIT_BYTES
#define VC7_UMD_SHADER_SLAB_INIT_BYTES  (128u * 1024u)             /* 128 KB initial QPU code slab (~150-400 shaders/proc) */
#define VC7_UMD_SHADER_SLAB_BYTES       (512u * 1024u)             /* 512 KB overflow QPU code slab (chains on demand) */
#define VC7_UMD_QUERY_POOL_BYTES    (64u * 1024u)              /* 64 KB cached query pool (1024 x 64B slots) */
#define VC7_UMD_QUERY_SLOT_BYTES    64u
#define VC7_UMD_QUERY_SLOT_COUNT    (VC7_UMD_QUERY_POOL_BYTES / VC7_UMD_QUERY_SLOT_BYTES)
#define VC7_UMD_DYNAMIC_DISCARD_MAX     (256u * 1024u)             /* 256 KB CB arena sub-alloc threshold */
#define VC7_UMD_DYN_ARENA_NON_CB_MAX    (64u * 1024u)              /* <= 64 KB non-CB dynamic buffers use CbShadow+Arena */
#define VC7_UMD_DYN_BO_RING             16u                        /* 16-slot persistent BO ring for > 64 KB streaming VB/IBs */
#define VC7_UMD_BO_POOL_SLOTS           256u                       /* Per-device Segment-2 standalone BO recycle pool */
#define VC7_UMD_BO_POOL_MAX_BYTES       (64ull * 1024ull * 1024ull)
#define VC7_UMD_BO_POOL_ITEM_MAX        (16ull * 1024ull * 1024ull)
#define VC7_UMD_UIF_SHADOW_MAX_BYTES    (8u * 1024u * 1024u)
#define VC7_UMD_QPU_CODE_ALIGN      16u
#define VC7_UMD_QPU_PREFETCH_PAD    16u                        /* >= 8B V3D QPU prefetch pad */

/* Dummy fallback BO offsets (68 KB WC BO: 4 KB descriptors + 64 KB zeroed D3D11 max-CB fallback) */
#define VC7_UMD_DUMMY_BO_BYTES      (68u * 1024u)
#define VC7_DUMMY_ZERO_OFF          0u     /* 256B zeroed SSBO/VB/IB fallback */
#define VC7_DUMMY_SAMP_POINT_OFF    256u   /* 32B point-clamp V3D71_SAMPLER_STATE */
#define VC7_DUMMY_SAMP_LINEAR_OFF   320u   /* 32B linear-clamp V3D71_SAMPLER_STATE */
#define VC7_DUMMY_TEX_STATE_OFF     384u   /* 32B 1x1 zeroed LINEARTILE V3D71_TEXTURE_SHADER_STATE */
#define VC7_DUMMY_TEX_DATA_OFF      2048u  /* 1x1 zeroed texture backing page */
#define VC7_DUMMY_UBO_ZERO_OFF      4096u  /* 64 KB zeroed UBO fallback for unbound/OOB CB reads */
#define VC7_UMD_MAX_PENDING_CLEARS  32u

#define VC7_UMD_CACHE_BUCKETS               256u
#define VC7_UMD_VARIANT_CACHE_SIZE          512u
#define VC7_UMD_VARIANT_CACHE_WAYS          4u
#define VC7_UMD_CACHE_SCHEMA_VER            0x0001000AUL
#define VC7_UMD_ADAPTER_PROG_MAX_ENTRIES    4096u
#define VC7_UMD_ADAPTER_PROG_MAX_BYTES      (64ull * 1024ull * 1024ull)
#define VC7_UMD_ADAPTER_STAGE_MAX_ENTRIES   2048u
#define VC7_UMD_ADAPTER_STAGE_MAX_BYTES     (32ull * 1024ull * 1024ull)
#define VC7_UMD_BUILTIN_FMT_SLOTS           64u
#define VC7_UMD_VP_SHADER_KIND_COUNT        12u

/* Pipeline state limits */
#define VC7_UMD_MAX_VB_SLOTS        16u
#define VC7_UMD_MAX_VIEWPORTS       16u
#define VC7_UMD_MAX_SCISSORS        16u
#define VC7_UMD_MAX_RTVS            8u
#define VC7_UMD_MAX_CB_SLOTS        VC7_MAX_CBVS
#define VC7_UMD_MAX_SRV_SLOTS       VC7_MAX_SRVS
#define VC7_UMD_MAX_SAMPLER_SLOTS   VC7_MAX_SAMPLERS
#define VC7_UMD_MAX_UAV_SLOTS       VC7_MAX_UAVS

/* Device pipeline dirty bitmasks */
#define VC7_DIRTY_VS                (1u << 0)
#define VC7_DIRTY_PS                (1u << 1)
#define VC7_DIRTY_CS                (1u << 2)
#define VC7_DIRTY_LAYOUT            (1u << 3)
#define VC7_DIRTY_VB                (1u << 4)
#define VC7_DIRTY_IB                (1u << 5)
#define VC7_DIRTY_TOPOLOGY          (1u << 6)
#define VC7_DIRTY_CB                (1u << 7)
#define VC7_DIRTY_SRV               (1u << 8)
#define VC7_DIRTY_SAMPLER           (1u << 9)
#define VC7_DIRTY_UAV               (1u << 10)
#define VC7_DIRTY_RT                (1u << 11)
#define VC7_DIRTY_BLEND             (1u << 12)
#define VC7_DIRTY_DEPTH_STENCIL     (1u << 13)
#define VC7_DIRTY_RASTER            (1u << 14)
#define VC7_DIRTY_VIEWPORT          (1u << 15)
#define VC7_DIRTY_SCISSOR           (1u << 16)
#define VC7_DIRTY_GS                (1u << 17)
#define VC7_DIRTY_ALL               0x0003FFFFu

/* =========================================================================
 * Core UMD Data Structures
 * ========================================================================= */

typedef struct _VC7_UMD_BO {
    D3DKMT_HANDLE          hAllocation;
    D3DGPU_VIRTUAL_ADDRESS GpuVa;
    VOID                  *CpuPtr;
    UINT64                 SizeBytes;
    VC7_ALLOC_TIER         Tier;
    BOOL                   Resident;
    BOOL                   Mapped;
    BOOL                   Locked;
} VC7_UMD_BO;

typedef struct _VC7_UMD_BO_POOL_ENTRY {
    VC7_UMD_BO             Bo;
    UINT32                 AllocFlags;
    UINT64                 RetireFence;
    UINT64                 UseSeq;
} VC7_UMD_BO_POOL_ENTRY;

struct _VC7_UMD_RESOURCE;

typedef struct _VC7_RING_SLOT {
    VC7_UMD_BO                CmdBo;
    VC7_UMD_BO                ArenaBo;
    VC7_GPU_ARENA             Arena;
    UINT32                    PacketCount;
    UINT32                    JobPacketCount;
    UINT64                    RetireFenceValue;
    struct _VC7_UMD_RESOURCE *RenamedHead;
} VC7_RING_SLOT;

typedef struct _VC7_SHADER_SLAB {
    struct _VC7_SHADER_SLAB *Next;
    VC7_UMD_BO               Bo;
    UINT32                   UsedBytes;
} VC7_SHADER_SLAB;

typedef struct _VC7_BLAKE3_HASH {
    UINT8 Bytes[32];
} VC7_BLAKE3_HASH;

typedef struct _VC7_STAGE_CACHE_ENTRY {
    struct _VC7_STAGE_CACHE_ENTRY *Next;
    VC7_BLAKE3_HASH                Key;
    UINT32                        *SpirvWords;
    UINT32                         WordCount;
    BOOL                           HeapOwned;
} VC7_STAGE_CACHE_ENTRY;

typedef struct _VC7_ADAPTER_STAGE_ENTRY {
    struct _VC7_ADAPTER_STAGE_ENTRY *Next;
    VC7_BLAKE3_HASH                  Key;
    UINT32                          *SpirvWords;
    UINT32                           WordCount;
} VC7_ADAPTER_STAGE_ENTRY;

typedef struct _VC7_PROG_CACHE_ENTRY {
    struct _VC7_PROG_CACHE_ENTRY *Next;
    VC7_BLAKE3_HASH               Key;
    BOOL                          IsCompute;
    VC7_COMPILED_GRAPHICS         Graphics;
    VC7_COMPILED_COMPUTE          Compute;
    UINT32                        CoordCodeGpuVa;
    UINT32                        VsCodeGpuVa;
    UINT32                        FsCodeGpuVa;
    UINT32                        GsBinCodeGpuVa;
    UINT32                        GsCodeGpuVa;
    UINT32                        CsCodeGpuVa;
    BOOL                          Uploaded;
} VC7_PROG_CACHE_ENTRY;

typedef struct _VC7_CODE_BO_CACHE_ENTRY {
    struct _VC7_CODE_BO_CACHE_ENTRY *Next;
    VC7_BLAKE3_HASH                  CodeHash;
    UINT32                           CodeBytes;
    UINT32                           GpuVa;
} VC7_CODE_BO_CACHE_ENTRY;

typedef struct _VC7_ADAPTER_PROG_ENTRY {
    struct _VC7_ADAPTER_PROG_ENTRY *Next;
    VC7_BLAKE3_HASH                 Key;
    BOOL                            IsCompute;
    UINT8                          *Blob;
    UINT32                          BlobBytes;
} VC7_ADAPTER_PROG_ENTRY;

typedef struct _VC7_SHADER_CACHE_SESSION {
    D3DWDDM2_2DDI_HRTCACHESESSION hRtSession;
    BOOL                          Active;
    BOOL                          ReadDisabled;
    BOOL                          WriteDisabled;
    UINT32                        ConsecutiveReadFails;
    UINT32                        ConsecutiveWriteFails;
} VC7_SHADER_CACHE_SESSION;

typedef struct _VC7_SHADER_CACHE_STATS {
    UINT64 StageHits;
    UINT64 StageMisses;
    UINT64 ProgMemHits;
    UINT64 ProgRuntimeHits;
    UINT64 ProgMisses;
    UINT64 RuntimeStores;
    UINT64 RuntimeCorruptRejects;
    UINT64 CodeBoHits;
    UINT64 CodeBoUploads;
    UINT64 AdapterHits;
} VC7_SHADER_CACHE_STATS;

typedef struct _VC7_SHADER_CACHE {
    SRWLOCK                  Lock;
    VC7_STAGE_CACHE_ENTRY   *StageBuckets[VC7_UMD_CACHE_BUCKETS];
    VC7_PROG_CACHE_ENTRY    *ProgBuckets[VC7_UMD_CACHE_BUCKETS];
    VC7_CODE_BO_CACHE_ENTRY *CodeBuckets[VC7_UMD_CACHE_BUCKETS];
    UINT32                   BuildSalt[6];
    VC7_SHADER_CACHE_STATS   Stats;
} VC7_SHADER_CACHE;

typedef struct _VC7_UMD_ADAPTER {
    UINT32                   Magic;
    D3D10DDI_HRTADAPTER      hRTAdapter;
    D3DDDI_ADAPTERCALLBACKS  Callbacks;
    UINT                     Interface;
    UINT                     Version;
    VC7_UMD_ADAPTER_INFO     Info;
    BOOL                     HasV2Info;
    BOOL                     KmdAsyncHevcGateProbed;
    BOOL                     KmdHasAsyncHevcSliceGate;
    SRWLOCK                  CompilerLock;
    PVC7_V3D_COMPILER        Compiler;
    BOOL                     ProgCacheEnabled;
    SRWLOCK                  ProgCacheLock;
    VC7_ADAPTER_PROG_ENTRY  *ProgCacheBuckets[VC7_UMD_CACHE_BUCKETS];
    UINT32                   ProgCacheCount;
    UINT64                   ProgCacheBytes;
    VC7_ADAPTER_STAGE_ENTRY *StageCacheBuckets[VC7_UMD_CACHE_BUCKETS];
    UINT32                   StageCacheCount;
    UINT64                   StageCacheBytes;
} VC7_UMD_ADAPTER;

/* =========================================================================
 * Resource, View, Shader, Pipeline State & Query Structures (M2.3-WP2)
 * ========================================================================= */

typedef struct _VC7_UMD_RESOURCE {
    UINT32                 Magic;
    D3D10DDI_HRTRESOURCE   hRTResource;
    D3DKMT_HANDLE          hKMResource;
    D3D10DDIRESOURCE_TYPE  Dimension;
    UINT32                 Usage;
    UINT32                 BindFlags;
    UINT32                 MapFlags;
    UINT32                 MiscFlags;
    DXGI_FORMAT            DxgiFormat;
    VC7_PIXEL_FORMAT       InternalFormat;
    VC7_BC_FORMAT          BcFormat;          /* 0 if uncompressed; VC7_BC1/2/3_UNORM if BC */
    UINT32                 Width;
    UINT32                 Height;
    UINT32                 Depth;
    UINT32                 MipLevels;
    UINT32                 ArraySize;
    UINT32                 SampleCount;       /* 1 or 4 (FL 10_1 native 4x MSAA) */
    UINT32                 ByteStride;
    UINT32                 RowPitch;          /* Level-0 linear row pitch (Linear/Staging/Dynamic/Primary) */
    UINT32                 DepthPitch;        /* Level-0 linear slice pitch */
    UINT64                 SizeBytes;         /* Logical byte size */
    BOOL                   IsPrimary;
    BOOL                   IsShared;
    BOOL                   IsOpened;
    BOOL                   IsCube;
    BOOL                   IsLinear;          /* TRUE = Vc7LayoutLinear, FALSE = Vc7LayoutUif */
    UINT32                 VidPnSourceId;

    /* Primary backing BO & active VA (may be arena-renamed on DYNAMIC DISCARD / CB update) */
    VC7_UMD_BO                 Bo;
    D3DGPU_VIRTUAL_ADDRESS     ActiveGpuVa;
    VOID                      *ActiveCpuPtr;
    UINT32                     ActiveRingSlot;
    BOOL                       ArenaRenamed;
    UINT8                      TrackedRingSlotPlus1; /* 0 = untracked, 1..8 = Ring[slot] + 1 */
    struct _VC7_UMD_RESOURCE  *RenamedPrev;
    struct _VC7_UMD_RESOURCE  *RenamedNext;
    UINT32                     MapRefCount;
    BOOL                       MapWasWrite;
    BOOL                       MapWasReadWrite;
    BOOL                       MappedViaCbShadow; /* TRUE when CPU writes into cached CbShadow and Unmap flushes to WC */
    BOOL                       ShadowNeedsFlush;  /* TRUE when CbShadow has unflushed writes for ActiveCpuPtr */
    BOOL                       KeepBoLocked;      /* TRUE for persistent streaming DYNAMIC VB/IB BO ring */
    UINT8                     *CbShadow;          /* Cached heap mirror for Arena-renamed CB/small dynamic buffers */
    VC7_UMD_BO                 DynBoRing[VC7_UMD_DYN_BO_RING];
    UINT64                     DynBoFence[VC7_UMD_DYN_BO_RING];
    UINT32                     DynBoCount;
    UINT32                     DynBoCurIdx;
    VC7_UMD_BO                 OrigBo;
    UINT64                     OrigBoFence;
    BOOL                       HasOrigBo;
    BOOL                       BoIsPooled;
    UINT8                     *UifShadow;
    UINT32                     UifShadowBytes;
    UINT64                     UifShadowDirtyMask;
    BOOL                       InDirtyUifShadowList;
    BOOL                       HasUnshadowedCpuData;
    BOOL                       GpuModifiedUif;
    struct _VC7_UMD_RESOURCE  *DirtyUifShadowPrev;
    struct _VC7_UMD_RESOURCE  *DirtyUifShadowNext;

    /* Rule 3: Lazy UIF shadow BO when a Linear resource is sampled via SRV */
    VC7_UMD_BO             ShadowUifBo;
    VC7_IMAGE_LAYOUT       ShadowUifLayout;
    VC7_IMAGE_LAYOUT       ShadowPlane1UifLayout;
    UINT32                 ShadowPlane1OffsetBytes;
    BOOL                   ShadowUifValid;
    BOOL                   ShadowUifDirty;
    UINT64                 ShadowUifRefreshedSeq;
    UINT64                 ShadowUifLastReadFence;
    UINT8                 *ShadowLinearMirror;
    SIZE_T                 ShadowLinearMirrorBytes;

    /* M3 Multi-Plane YUV (NV12 / P010 / YUY2) & SAND128 geometry */
    UINT32                 Plane1OffsetBytes;
    UINT32                 Plane1PitchBytes;
    UINT32                 TilingMode;
    UINT32                 SandCol128StrideRows;
    UINT32                 SandUvCol128StrideRows;
    UINT32                 SandSliceBindBytes;
    UINT32                 SandSwapMetaPage4K;      /* BD-04: 4KB page index of Segment-1 'S128' runtime tag */
    UINT32                 RuntimeSandUvOffBytes;   /* BD-04: Active SAND128 chroma offset in swapchain BO */
    UINT32                 RuntimeSandWriteSeq;
    BOOL                   RuntimeSand128Active;    /* BD-04: Swapchain BO currently holds deferred SAND128 */
    BOOL                   LinearBoStaleFromUif;    /* VLC/MPV: ShadowUifBo holds latest YUV, linear Bo deferred */
    BOOL                   Yuy2ScanoutDirty;        /* BD-06: YUY2 MPO co-located NV12 scanout needs unpack */
    BOOL                   MpoPriorityBoosted;      /* BD-09: Active MPO flip priority boosted to HIGH */
    BOOL                   MpoConfirmedSeg1;        /* BD-09: Confirmed resident in Segment 1 scanout pool */
    UINT32                 MpoSeg1CheckCountdown;   /* BD-09: Rate-limits Segment-1 promotion probes */
    BOOL                   IsOffered;               /* BD-09: Currently offered to VidMm via OfferAllocations */
    BOOL                   IsHevcDpb;
    UINT32                 HevcAllocSlot;

    /* D3D11VA Decoder Buffer cached CPU shadow (zero WC reads / zero syscall Map) */
    D3D11_1DDI_VIDEO_DECODER_BUFFER_TYPE DecoderBufferType;
    UINT8                 *DecoderSysBuf;

    /* Node 1 (HEVC) -> Node 0 / MPO3 cross-engine fence & single-slice SRV shadow tracking */
    HANDLE                 LastHevcContext;
    D3DKMT_HANDLE          LastHevcFence;
    volatile UINT64       *LastHevcFenceCpuVa;
    UINT64                 LastHevcWriteFence;
    UINT64                 SliceHevcFence[VC7_UMD_MAX_HEVC_DPB_SLICES];
    UINT32                 SliceWriteGen[VC7_UMD_MAX_HEVC_DPB_SLICES];
    UINT32                 ShadowUifCachedSlice;
    UINT32                 ShadowUifCachedGen;
    BOOL                   ShadowUifSingleSlice;
    struct _VC7_UMD_RESOURCE *HevcDpbPrev;
    struct _VC7_UMD_RESOURCE *HevcDpbNext;
    struct _VC7_UMD_RESOURCE *MpoListPrev;
    struct _VC7_UMD_RESOURCE *MpoListNext;
    BOOL                      InMpoList;

    /* Separate S8 stencil UIF plane for DXGI_FORMAT_D32_FLOAT_S8X24_UINT / R32G8X24_TYPELESS */
    VC7_UMD_BO             SeparateStencilBo;
    VC7_IMAGE_LAYOUT       SeparateStencilLayout;
    BOOL                   HasSeparateStencil;

    /* Exact V3D 7.1 image layout + frozen 96B v2 KMD/UMD metadata */
    VC7_IMAGE_LAYOUT       Layout;
    VC7_ALLOC_PRIV         AllocPriv;

    /* Deferred TBDR clears (consumed lazily on pass begin or materialized before read/copy/flush) */
    BOOL                   PendingColorClear;
    FLOAT                  PendingClearColor[4];
    UINT32                 PendingClearColorMip;
    UINT32                 PendingClearColorLayer;
    VC7_PIXEL_FORMAT       PendingClearColorFmt;
    BOOL                   PendingDepthClear;
    BOOL                   PendingStencilClear;
    FLOAT                  PendingClearDepth;
    UINT8                  PendingClearStencil;
    UINT32                 PendingClearDsMip;
    UINT32                 PendingClearDsLayer;
    VC7_PIXEL_FORMAT       PendingClearDsFmt;

    /* Synchronization & RAW hazard tracking */
    UINT64                 LastWriteFence;
    UINT64                 LastReadFence;
    UINT64                 LastWrittenPassId;
    FLOAT                  MinLod;
    BOOL                   StencilNonZero;
    BOOL                   CpuCacheDirty;           /* Tier-3 CachedReadback has CPU cache lines to clean before GPU DMA */
    BOOL                   GpuWroteNeedsCacheInval; /* Tier-3 CachedReadback needs PASSIVE_LEVEL DC CIVAC before CPU Map */
    UINT32                 DirtySubresource;        /* Single dirtied subresource index, or 0xFFFFFFFFu for whole resource */
    UINT32                 CbShadowValidBytes; /* High-water populated range of CbShadow (avoids 64 KB WC copies on partial CB updates) */
    UINT32                 ActiveAllocBytes;   /* Byte length of current ActiveCpuPtr Arena slice */
} VC7_UMD_RESOURCE;

typedef struct _VC7_UMD_SRV {
    UINT32                 Magic;
    VC7_UMD_RESOURCE      *Resource;
    DXGI_FORMAT            ViewFormat;
    VC7_PIXEL_FORMAT       InternalFormat;
    D3D10DDIRESOURCE_TYPE  Dimension;
    UINT32                 MostDetailedMip;
    UINT32                 MipLevels;
    UINT32                 FirstArraySlice;
    UINT32                 ArraySize;
    UINT32                 FirstElement;
    UINT32                 NumElements;
    UINT32                 BufferFlags;
    UINT32                 LayerOffsetBytes;
    UINT32                 PackedGpuVa;       /* Tracks Bo.GpuVa for RotateResourceIdentities refresh */
    UINT32                 CachedArenaVa;     /* Cached 32B descriptor GPU VA in active ring Arena */
    UINT64                 CachedArenaEpoch;  /* Matches Dev->ArenaEpoch while CachedArenaVa is live */
    UINT8                  TexStateBytes[32]; /* Pre-packed V3D71_TEXTURE_SHADER_STATE */
    BOOL                   TexStateValid;
    BOOL                   NeedsLinearShadow;
    BOOL                   IsStencilView;     /* TRUE for DXGI_FORMAT_X32_TYPELESS_G8X24_UINT */
    UINT32                 PlaneIndex;        /* 0 = Luma / packed, 1 = Chroma UV plane (NV12/P010) */
} VC7_UMD_SRV;

typedef struct _VC7_UMD_RTV {
    UINT32                 Magic;
    VC7_UMD_RESOURCE      *Resource;
    DXGI_FORMAT            ViewFormat;
    VC7_PIXEL_FORMAT       InternalFormat;
    D3D10DDIRESOURCE_TYPE  Dimension;
    UINT32                 MipSlice;
    UINT32                 FirstArraySlice;
    UINT32                 ArraySize;
    UINT32                 Width;
    UINT32                 Height;
    UINT32                 SliceOffsetBytes;
    UINT32                 PlaneIndex;        /* 0 = Luma / packed, 1 = Chroma UV plane (NV12/P010) */
    UINT32                 RowPitch;          /* Explicit linear row pitch for planar RTVs */
} VC7_UMD_RTV;

typedef struct _VC7_UMD_DSV {
    UINT32                 Magic;
    VC7_UMD_RESOURCE      *Resource;
    DXGI_FORMAT            ViewFormat;
    VC7_PIXEL_FORMAT       InternalFormat;
    D3D10DDIRESOURCE_TYPE  Dimension;
    UINT32                 Flags;
    UINT32                 MipSlice;
    UINT32                 FirstArraySlice;
    UINT32                 ArraySize;
    UINT32                 Width;
    UINT32                 Height;
    UINT32                 SliceOffsetBytes;
    UINT32                 StencilSliceOffsetBytes;
} VC7_UMD_DSV;

typedef struct _VC7_UMD_UAV {
    UINT32                 Magic;
    VC7_UMD_RESOURCE      *Resource;
    DXGI_FORMAT            ViewFormat;
    VC7_PIXEL_FORMAT       InternalFormat;
    D3D10DDIRESOURCE_TYPE  Dimension;
    UINT32                 FirstElement;
    UINT32                 NumElements;
    UINT32                 BufferFlags;
    UINT32                 MipSlice;
    UINT32                 FirstArraySlice;
    UINT32                 ArraySize;
    UINT32                 ByteOffset;
    UINT32                 ByteSize;
    UINT32                 LayerOffsetBytes;
    UINT32                 PackedGpuVa;
    UINT32                 CachedArenaVa;
    UINT64                 CachedArenaEpoch;
    UINT8                  TexStateBytes[32];
    BOOL                   TexStateValid;
} VC7_UMD_UAV;

typedef enum _VC7_SHADER_STAGE {
    Vc7ShaderStageUnknown  = 0,
    Vc7ShaderStageVertex   = 1,
    Vc7ShaderStagePixel    = 2,
    Vc7ShaderStageCompute  = 3,
    Vc7ShaderStageGeometry = 4
} VC7_SHADER_STAGE;

typedef struct _VC7_UMD_SHADER {
    UINT32                      Magic;
    VC7_SHADER_STAGE            Stage;
    UINT8                      *DxbcBytes;
    UINT32                      DxbcSize;
    VC7_BLAKE3_HASH             StageKey;
    const UINT32               *SpirvWords;
    UINT32                      SpirvWordCount;
    BOOL                        StageKeyValid;
    BOOL                        UsesTypedUavImages;
    const VC7_PROG_CACHE_ENTRY *CompiledCompute;     /* Default CS compilation (all ImageFormats = 0) */
    VC7_CS_COMPILE_KEY          LastCsKey;           /* 1-entry MRU format-specialized CS key */
    const VC7_PROG_CACHE_ENTRY *LastCompiledCompute; /* 1-entry MRU format-specialized CS binary */
    BOOL                        Valid;
} VC7_UMD_SHADER;

typedef struct _VC7_SHADER_VARIANT_SLOT {
    VC7_UMD_SHADER             *Vs;
    VC7_UMD_SHADER             *Gs;
    VC7_UMD_SHADER             *Ps;
    VC7_FS_COMPILE_KEY          FsKey;
    const VC7_PROG_CACHE_ENTRY *Prog;
} VC7_SHADER_VARIANT_SLOT;

typedef struct _VC7_UMD_INPUT_ELEMENT {
    UINT32            InputSlot;
    UINT32            AlignedByteOffset;
    DXGI_FORMAT       DxgiFormat;
    VC7_VERTEX_FORMAT Vc7Format;
    BOOL              PerInstance;
    UINT32            InstanceDataStepRate;
    UINT32            InputRegister;
    BOOL              IsBgra;
} VC7_UMD_INPUT_ELEMENT;

typedef struct _VC7_UMD_ELEMENT_LAYOUT {
    UINT32                Magic;
    UINT32                NumElements;
    UINT32                VaSwapRbMask;
    VC7_UMD_INPUT_ELEMENT Elements[VC7_MAX_VERTEX_ATTRIBS];
} VC7_UMD_ELEMENT_LAYOUT;

typedef struct _VC7_UMD_BLEND_STATE {
    UINT32          Magic;
    BOOL            AlphaToCoverageEnable;
    BOOL            IndependentBlendEnable;
    VC7_BLEND_STATE Rt[VC7_UMD_MAX_RTVS];
} VC7_UMD_BLEND_STATE;

typedef struct _VC7_UMD_RASTERIZER_STATE {
    UINT32           Magic;
    VC7_RASTER_STATE State;
    BOOL             ScissorEnable;
    BOOL             MultisampleEnable;
    BOOL             AntialiasedLineEnable;
} VC7_UMD_RASTERIZER_STATE;

typedef struct _VC7_UMD_DEPTH_STENCIL_STATE {
    UINT32          Magic;
    VC7_DEPTH_STATE State;
} VC7_UMD_DEPTH_STENCIL_STATE;

typedef struct _VC7_UMD_SAMPLER {
    UINT32 Magic;
    BOOL   MagNearest;
    BOOL   MinNearest;
    BOOL   MipNearest;
    BOOL   CompareEnable;
    UINT32 MaxAnisotropy;
    UINT32 CachedArenaVa;     /* Cached 32B descriptor GPU VA in active ring Arena */
    UINT64 CachedArenaEpoch;  /* Matches Dev->ArenaEpoch while CachedArenaVa is live */
    UINT8  SamplerStateBytes[32]; /* Pre-packed V3D71_SAMPLER_STATE */
} VC7_UMD_SAMPLER;

typedef struct _VC7_QUERY_SLOT_DATA {
    UINT64 Timestamp;
    UINT64 Frequency;
    UINT64 OcclusionSamples;
    UINT64 Reserved[5];
} VC7_QUERY_SLOT_DATA;

typedef struct _VC7_UMD_QUERY {
    UINT32                 Magic;
    D3D10DDI_QUERY         Type;
    UINT32                 MiscFlags;
    INT32                  PoolSlot;         /* 0..1023 index into QueryPoolBo, or -1 */
    UINT64                 TargetFenceValue;
    UINT32                 PollCount;
    BOOL                   Active;
    BOOL                   Ended;
    BOOL                   Disjoint;
    struct _VC7_UMD_QUERY *ActiveNext;
} VC7_UMD_QUERY;

typedef struct _VC7_UMD_STAGE_BINDINGS {
    VC7_UMD_RESOURCE *Cb[VC7_UMD_MAX_CB_SLOTS];
    UINT32            CbOffsetBytes[VC7_UMD_MAX_CB_SLOTS];
    UINT32            CbSizeBytes[VC7_UMD_MAX_CB_SLOTS];
    VC7_UMD_SRV      *Srv[VC7_UMD_MAX_SRV_SLOTS];
    UINT32            MaxSrvBoundPlus1;
    VC7_UMD_SAMPLER  *Sampler[VC7_UMD_MAX_SAMPLER_SLOTS];
} VC7_UMD_STAGE_BINDINGS;

typedef struct _VC7_UMD_PIPELINE_STATE {
    /* Input Assembler */
    VC7_UMD_ELEMENT_LAYOUT       *InputLayout;
    VC7_UMD_RESOURCE             *VertexBuffers[VC7_UMD_MAX_VB_SLOTS];
    UINT32                        VbStrides[VC7_UMD_MAX_VB_SLOTS];
    UINT32                        VbOffsets[VC7_UMD_MAX_VB_SLOTS];
    VC7_UMD_RESOURCE             *IndexBuffer;
    DXGI_FORMAT                   IndexFormat;
    UINT32                        IndexOffsetBytes;
    D3D10_DDI_PRIMITIVE_TOPOLOGY  Topology;

    /* Bound Shaders */
    VC7_UMD_SHADER               *Vs;
    VC7_UMD_SHADER               *Ps;
    VC7_UMD_SHADER               *Cs;
    VC7_UMD_SHADER               *Gs;

    /* Per-Stage Resource Bindings */
    VC7_UMD_STAGE_BINDINGS        VsStage;
    VC7_UMD_STAGE_BINDINGS        PsStage;
    VC7_UMD_STAGE_BINDINGS        CsStage;
    VC7_UMD_STAGE_BINDINGS        GsStage;
    VC7_UMD_UAV                  *CsUavs[VC7_UMD_MAX_UAV_SLOTS];
    VC7_UMD_UAV                  *OmUavs[VC7_UMD_MAX_UAV_SLOTS];

    /* Output Merger */
    VC7_UMD_RTV                  *Rtvs[VC7_UMD_MAX_RTVS];
    UINT32                        NumRtvs;
    VC7_UMD_DSV                  *Dsv;
    VC7_UMD_BLEND_STATE          *BlendState;
    FLOAT                         BlendFactor[4];
    UINT32                        SampleMask;
    VC7_UMD_DEPTH_STENCIL_STATE  *DepthStencilState;
    UINT32                        StencilRef;

    /* Rasterizer */
    VC7_UMD_RASTERIZER_STATE     *RasterizerState;
    D3D10_DDI_VIEWPORT            Viewports[VC7_UMD_MAX_VIEWPORTS];
    UINT32                        NumViewports;
    D3D10_DDI_RECT                ScissorRects[VC7_UMD_MAX_SCISSORS];
    UINT32                        NumScissorRects;

    /* Predication */
    VC7_UMD_QUERY                *PredicateQuery;
    BOOL                          PredicateValue;
} VC7_UMD_PIPELINE_STATE;

typedef struct _VC7_UMD_ACTIVE_PASS {
    BOOL              Active;
    UINT32            RingSlot;
    UINT64            PassId;
    UINT32            RtCount;
    VC7_UMD_RESOURCE *RtRes[VC7_MAX_RENDER_TARGETS];
    UINT32            RtMip[VC7_MAX_RENDER_TARGETS];
    UINT32            RtLayer[VC7_MAX_RENDER_TARGETS];
    VC7_PIXEL_FORMAT  RtFmt[VC7_MAX_RENDER_TARGETS];
    VC7_UMD_RESOURCE *DsRes;
    UINT32            DsMip;
    UINT32            DsLayer;
    VC7_PIXEL_FORMAT  DsFmt;
    UINT32            SampleCount;
    BOOL              TargetIsCached;
    VC7_PASS_BUILDER  Builder;
    UINT32            DrawCount;
    VC7_UMD_RESOURCE *ResolveDstRes;
    UINT32            ResolveDstMip;
    UINT64            PsUavGpuVa;
    VC7_UMD_RESOURCE *PsUavLinearRes;
    UINT32            PsUavLinearMip;
    UINT32            PsUavLinearFirstLayer;
    UINT32            PsUavLinearLayerCount;
    BOOL              DiscardedAny;
    BOOL              DsRead;
    BOOL              DsWritten;
    BOOL              ScratchDrawValid;
    BOOL              StencilKnownUniform;
    BOOL              StencilDirty;
    UINT8             KnownStencilVal;
    D3D10_DDI_RECT    StencilDirtyRect;
} VC7_UMD_ACTIVE_PASS;

typedef struct _VC7_UMD_DEVICE {
    UINT32                                Magic;
    VC7_UMD_ADAPTER                      *Adapter;
    D3D10DDI_HRTDEVICE                    hRTDevice;
    D3D10DDI_HRTCORELAYER                 hRTCoreLayer;
    UINT                                  Interface;
    UINT                                  Version;
    UINT                                  CreateFlags;

    /* Kernel-thunk, user-mode corelayer, and DXGI callbacks */
    D3DDDI_DEVICECALLBACKS                KTCallbacks;
    D3DWDDM2_2DDI_CORELAYER_DEVICECALLBACKS UMCallbacks;
    BOOL                                  HasWddm20UMCallbacks;
    BOOL                                  HasWddm22UMCallbacks;
    DXGI_DDI_BASE_CALLBACKS               DXGICallbacks;
    BOOL                                  HasDXGICallbacks;

    /* WDDM 2.0 paging queue & Node 0 virtual context */
    D3DKMT_HANDLE                         hPagingQueue;
    D3DKMT_HANDLE                         hPagingFence;
    volatile UINT64                      *pPagingFenceCpuVa;
    HANDLE                                hContext;

    /* Monitored fence for 4-slot ring retirement */
    D3DKMT_HANDLE                         hMonitoredFence;
    volatile UINT64                      *pFenceCpuVa;
    D3DGPU_VIRTUAL_ADDRESS                FenceGpuVa;
    UINT64                                NextFenceValue;

    /* 4-slot rolling WC command + arena ring */
    VC7_RING_SLOT                         Ring[VC7_UMD_RING_SLOTS];
    UINT32                                CurRingSlot;
    UINT32                                TargetArenaBytes;
    UINT64                                ArenaEpoch;

    /* Per-context TBDR binner memory & TSDA */
    VC7_UMD_BO                            QmaBo;
    VC7_UMD_BO                            QtsBo;

    /* Shared 4 KB WC dummy fallback + built-in blit sampler descriptor BO */
    VC7_UMD_BO                            DummyBo;

    /* Persistent QPU shader code slab list */
    SRWLOCK                               SlabLock;
    VC7_SHADER_SLAB                      *SlabHead;

    /* Shared 64 KB cached query pool BO (1024 x 64B slots) */
    VC7_UMD_BO                            QueryPoolBo;
    SRWLOCK                               QueryLock;
    UINT64                                QuerySlotBitmap[VC7_UMD_QUERY_SLOT_COUNT / 64u];
    VC7_UMD_QUERY                        *ActiveOcclusionHead;

    /* Two-tier BLAKE3 shader cache + active WDDM 2.2 runtime cache session */
    VC7_SHADER_CACHE                      ShaderCache;
    VC7_SHADER_CACHE_SESSION             *ActiveCacheSession;

    /* Zero-lock draw-loop program cache fast path (1-entry MRU + 64-entry 2-way variant cache) */
    VC7_UMD_SHADER                       *LastCompiledVs;
    VC7_UMD_SHADER                       *LastCompiledGs;
    VC7_UMD_SHADER                       *LastCompiledPs;
    VC7_FS_COMPILE_KEY                    LastCompiledFsKey;
    const VC7_PROG_CACHE_ENTRY           *LastCompiledProg;
    VC7_SHADER_VARIANT_SLOT               VariantCache[VC7_UMD_VARIANT_CACHE_SIZE];
    UINT32                                VariantCacheVictim;

    /* Lazily computed StageKeys & O(1) lock-free direct caches for built-in Blit/Clear/VP shaders */
    BOOL                                  BuiltinKeysValid;
    VC7_BLAKE3_HASH                       BuiltinBlitVsKey;
    VC7_BLAKE3_HASH                       BuiltinBlitPsKey;
    VC7_BLAKE3_HASH                       BuiltinClearPsKey;
    const VC7_PROG_CACHE_ENTRY           *BuiltinClearProgFast[VC7_UMD_BUILTIN_FMT_SLOTS];
    const VC7_PROG_CACHE_ENTRY           *BuiltinBlitProgFast[VC7_UMD_BUILTIN_FMT_SLOTS];
    BOOL                                  VpKeysValid;
    VC7_BLAKE3_HASH                       BuiltinVpVsKey;
    VC7_BLAKE3_HASH                       BuiltinVpNv12LinPsKey;
    VC7_BLAKE3_HASH                       BuiltinVpP010LinPsKey;
    VC7_BLAKE3_HASH                       BuiltinVpSand8PsKey;
    VC7_BLAKE3_HASH                       BuiltinVpSand30PsKey;
    VC7_BLAKE3_HASH                       BuiltinVpRgbPsKey;
    VC7_BLAKE3_HASH                       BuiltinVpYuy2PsKey;
    VC7_BLAKE3_HASH                       BuiltinDetileSand8YPsKey;
    VC7_BLAKE3_HASH                       BuiltinDetileSand8UvPsKey;
    VC7_BLAKE3_HASH                       BuiltinDetileSand30YPsKey;
    VC7_BLAKE3_HASH                       BuiltinDetileSand30UvPsKey;
    VC7_BLAKE3_HASH                       BuiltinUnpackYuy2YPsKey;
    VC7_BLAKE3_HASH                       BuiltinUnpackYuy2UvPsKey;
    const VC7_PROG_CACHE_ENTRY           *VpProgFast[VC7_UMD_VP_SHADER_KIND_COUNT][VC7_UMD_BUILTIN_FMT_SLOTS];

    /* HEVC-WP5: Lazy Node 0 GPU VA window for Vc7CmdHevcDetileBind & DPB resource list */
    VC7_UMD_BO                            HevcDetileWinBo;
    VC7_UMD_RESOURCE                     *HevcDpbListHead;
    VC7_UMD_RESOURCE                     *MpoResListHead;
    VC7_UMD_RESOURCE                     *MpoResListTail;
    HANDLE                                hHiWaitTimer;
    BOOL                                  HiWaitTimerTried;
    BOOL                                  HasHevcDecoder;
    BOOL                                  KmdHasAsyncHevcSliceGate;

    /* D3D11 pipeline state, lazy TBDR render pass & pending clears */
    VC7_UMD_PIPELINE_STATE                State;
    UINT32                                DirtyFlags;
    UINT64                                ActivePassId;
    VC7_UMD_ACTIVE_PASS                   ActivePass;
    VC7_UMD_RESOURCE                     *PendingClears[VC7_UMD_MAX_PENDING_CLEARS];
    UINT32                                PendingClearCount;
    VC7_UMD_BO_POOL_ENTRY                 BoPool[VC7_UMD_BO_POOL_SLOTS];
    UINT32                                BoPoolCount;
    UINT64                                BoPoolBytes;
    UINT64                                BoPoolUseSeq;
    VC7_UMD_RESOURCE                     *DirtyUifShadowHead;

    BOOL                                  RingInitialized;
    BOOL                                  DeviceLost;
    VC7_DRAW_CALL                         ScratchDraw;

    /* Opt-in per-present UX performance telemetry via ETW TraceLogging
     * Provider: RasPutWin.Vc7Umd11.UxPerf {8B7C4E91-5A2D-4F18-9C63-2E4D8A1B7F05}
     * Zero I/O and zero hot-path overhead when TraceEnabled == FALSE. */
    BOOL                                  TraceEnabled;
    BOOL                                  TraceRegistered;
    DWORD                                 TracePid;
    struct {
        volatile LONG64 DrawCalls;
        volatile LONG64 JobFlushes;
        volatile LONG64 FenceWaitUs;
        volatile LONG64 ShaderCompiles;
        volatile LONG64 ShaderCompileUs;
        volatile LONG64 ShaderCacheHits;
        volatile LONG64 ShaderCacheMisses;
        volatile LONG64 BoAllocs;
        volatile LONG64 BoPoolHits;
        volatile LONG64 TextureUploads;
        volatile LONG64 ReadbackWaitUs;
        volatile LONG64 BlendDualSrcDraws;
    } TraceCounters;
    UINT64                                TraceFrameIdx;
    LONGLONG                              TraceQpcFreq;
    LONGLONG                              TraceStartQpc;
    LONGLONG                              TraceLastPresentQpc;
    SRWLOCK                               TraceLock;
} VC7_UMD_DEVICE;

/* =========================================================================
 * Adapter Entry Points & Helpers (vc7umd_adapter.cpp)
 * ========================================================================= */

HRESULT APIENTRY OpenAdapter10_2(_Inout_ D3D10DDIARG_OPENADAPTER *pOpenData);

HRESULT APIENTRY Vc7CloseAdapter(D3D10DDI_HADAPTER hAdapter);
HRESULT APIENTRY Vc7GetSupportedVersions(
    D3D10DDI_HADAPTER hAdapter,
    _Inout_ UINT32 *puEntries,
    _Out_writes_opt_(*puEntries) UINT64 *pSupportedDDIInterfaceVersions
);
HRESULT APIENTRY Vc7GetCaps(
    D3D10DDI_HADAPTER hAdapter,
    _In_ CONST D3D10_2DDIARG_GETCAPS *pData
);

PVC7_V3D_COMPILER Vc7UmdAdapterGetCompiler(VC7_UMD_ADAPTER *Adapter);

/* =========================================================================
 * Device Lifecycle, BO, Ring & ShaderSlab Helpers (vc7umd_device.cpp)
 * ========================================================================= */

SIZE_T APIENTRY Vc7CalcPrivateDeviceSize(
    D3D10DDI_HADAPTER hAdapter,
    _In_ CONST D3D10DDIARG_CALCPRIVATEDEVICESIZE *pData
);
HRESULT APIENTRY Vc7CreateDevice(
    D3D10DDI_HADAPTER hAdapter,
    _Inout_ D3D10DDIARG_CREATEDEVICE *pCreateData
);
VOID APIENTRY Vc7DestroyDevice(D3D10DDI_HDEVICE hDevice);

HRESULT Vc7UmdBoCreate(
    VC7_UMD_DEVICE *Dev,
    UINT64 SizeBytes,
    VC7_ALLOC_TIER Tier,
    UINT32 AllocFlags,
    BOOL KeepLocked,
    BOOL ZeroInit,
    VC7_UMD_BO *OutBo
);
VOID Vc7UmdBoDestroy(VC7_UMD_DEVICE *Dev, VC7_UMD_BO *Bo);
VOID Vc7UmdBoReleasePooled(VC7_UMD_DEVICE *Dev, VC7_UMD_BO *Bo, UINT32 AllocFlags, UINT64 RetireFence);
VOID Vc7UmdBoPoolTrim(VC7_UMD_DEVICE *Dev, BOOL DrainAll);
BOOL Vc7UmdBoPoolCanReleaseNonBlocking(const VC7_UMD_DEVICE *Dev, UINT32 NeededFreeSlots);
BOOL Vc7UmdBoPoolAcquireNonBlocking(
    VC7_UMD_DEVICE *Dev,
    UINT64 AlignedBytes,
    VC7_ALLOC_TIER Tier,
    UINT32 AllocFlags,
    BOOL KeepLocked,
    VC7_UMD_BO *OutBo
);
BOOL Vc7UmdRotateResourceBo(VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res, UINT64 BusyFence, BOOL KeepLocked);
BOOL Vc7UmdRotateResourceBoEx(VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res, UINT64 BusyFence, BOOL KeepLocked, BOOL DoNotWait);
VOID Vc7UmdLinkDirtyUifShadow(VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res);
VOID Vc7UmdUnlinkDirtyUifShadow(VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res);
VOID Vc7UmdDropUifShadow(VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res, BOOL FlushPendingFirst);
VOID Vc7UmdFlushDirtyUifShadows(VC7_UMD_DEVICE *Dev);

static __inline UINT32 Vc7UmdDirtyFlagsForResource(const VC7_UMD_RESOURCE *Res)
{
    UINT32 flags = 0u;
    if (!Res) {
        return 0u;
    }
    if ((Res->BindFlags & D3D10_DDI_BIND_SHADER_RESOURCE) != 0u)  flags |= VC7_DIRTY_SRV;
    if ((Res->BindFlags & D3D11_DDI_BIND_UNORDERED_ACCESS) != 0u) flags |= VC7_DIRTY_UAV;
    if ((Res->BindFlags & D3D10_DDI_BIND_VERTEX_BUFFER) != 0u)    flags |= VC7_DIRTY_VB;
    if ((Res->BindFlags & D3D10_DDI_BIND_INDEX_BUFFER) != 0u)     flags |= VC7_DIRTY_IB;
    if ((Res->BindFlags & D3D10_DDI_BIND_CONSTANT_BUFFER) != 0u)  flags |= VC7_DIRTY_CB;
    return flags;
}

HRESULT Vc7UmdEnsureBoResident(VC7_UMD_DEVICE *Dev, VC7_UMD_BO *Bo);

HRESULT Vc7UmdWaitPagingFence(VC7_UMD_DEVICE *Dev, UINT64 TargetValue);
HRESULT Vc7UmdWaitFenceValue(VC7_UMD_DEVICE *Dev, UINT64 TargetValue);
VOID    Vc7UmdYieldShortWait(VC7_UMD_DEVICE *Dev);

HRESULT Vc7UmdEnsurePacketHeadroom(VC7_UMD_DEVICE *Dev, UINT32 NeededPackets);

/* Opt-in per-present UX telemetry lifecycle & zero-overhead inline counters (vc7umd_telemetry.cpp) */
HRESULT Vc7UmdWaitFenceValueEx(VC7_UMD_DEVICE *Dev, UINT64 TargetValue, BOOL CountAsReadback);
VOID Vc7UmdTraceInit(VC7_UMD_DEVICE *Dev);
VOID Vc7UmdTraceDestroy(VC7_UMD_DEVICE *Dev);
VOID Vc7UmdTraceOnPresent(VC7_UMD_DEVICE *Dev);
BOOL Vc7UmdTraceIsProviderEnabled(void);

static __inline VOID Vc7UmdTracePresentIfEnabled(VC7_UMD_DEVICE *Dev)
{
    if (Dev && (Dev->TraceEnabled || Vc7UmdTraceIsProviderEnabled())) {
        Vc7UmdTraceOnPresent(Dev);
    }
}

static __inline UINT64 Vc7UmdTraceTicksToUs(LONGLONG DeltaTicks, LONGLONG Freq)
{
    UINT64 ticks;
    UINT64 f;
    if (DeltaTicks <= 0LL || Freq <= 0LL) {
        return 0ULL;
    }
    ticks = (UINT64)DeltaTicks;
    f     = (UINT64)Freq;
    return (ticks / f) * 1000000ULL + ((ticks % f) * 1000000ULL) / f;
}

static __inline LONGLONG Vc7UmdTraceQpcNow(void)
{
    LARGE_INTEGER li;
    if (QueryPerformanceCounter(&li)) {
        return li.QuadPart;
    }
    return 0LL;
}

static __inline VOID Vc7UmdTraceRecordDraw(VC7_UMD_DEVICE *Dev, BOOL DualSrcBlend)
{
    InterlockedIncrement64(&Dev->TraceCounters.DrawCalls);
    if (DualSrcBlend) {
        InterlockedIncrement64(&Dev->TraceCounters.BlendDualSrcDraws);
    }
}

static __inline VOID Vc7UmdTraceAddJobFlushes(VC7_UMD_DEVICE *Dev, UINT32 Count)
{
    if (Count > 0u) {
        InterlockedExchangeAdd64(&Dev->TraceCounters.JobFlushes, (LONG64)Count);
    }
}

static __inline VOID Vc7UmdTraceAddFenceWaitTicks(VC7_UMD_DEVICE *Dev, LONGLONG DeltaTicks)
{
    UINT64 us = Vc7UmdTraceTicksToUs(DeltaTicks, Dev->TraceQpcFreq);
    if (us > 0ULL) {
        InterlockedExchangeAdd64(&Dev->TraceCounters.FenceWaitUs, (LONG64)us);
    }
}

static __inline VOID Vc7UmdTraceAddReadbackWaitTicks(VC7_UMD_DEVICE *Dev, LONGLONG DeltaTicks)
{
    UINT64 us = Vc7UmdTraceTicksToUs(DeltaTicks, Dev->TraceQpcFreq);
    if (us > 0ULL) {
        InterlockedExchangeAdd64(&Dev->TraceCounters.ReadbackWaitUs, (LONG64)us);
    }
}

static __inline VOID Vc7UmdTraceAddShaderCompileTicks(
    VC7_UMD_DEVICE *Dev, LONGLONG DeltaTicks, BOOL CountCompile)
{
    UINT64 us = Vc7UmdTraceTicksToUs(DeltaTicks, Dev->TraceQpcFreq);
    if (CountCompile) {
        InterlockedIncrement64(&Dev->TraceCounters.ShaderCompiles);
    }
    if (us > 0ULL) {
        InterlockedExchangeAdd64(&Dev->TraceCounters.ShaderCompileUs, (LONG64)us);
    }
}

static __inline VOID Vc7UmdTraceIncShaderCacheHit(VC7_UMD_DEVICE *Dev)
{
    InterlockedIncrement64(&Dev->TraceCounters.ShaderCacheHits);
}

static __inline VOID Vc7UmdTraceIncShaderCacheMiss(VC7_UMD_DEVICE *Dev)
{
    InterlockedIncrement64(&Dev->TraceCounters.ShaderCacheMisses);
}

static __inline VOID Vc7UmdTraceIncBoAllocs(VC7_UMD_DEVICE *Dev)
{
    InterlockedIncrement64(&Dev->TraceCounters.BoAllocs);
}

static __inline VOID Vc7UmdTraceIncBoPoolHits(VC7_UMD_DEVICE *Dev)
{
    InterlockedIncrement64(&Dev->TraceCounters.BoPoolHits);
}

static __inline VOID Vc7UmdTraceIncTextureUploads(VC7_UMD_DEVICE *Dev)
{
    InterlockedIncrement64(&Dev->TraceCounters.TextureUploads);
}

HRESULT Vc7UmdAppendPacket(VC7_UMD_DEVICE *Dev, const VC7_CMD_PACKET *Packet);
HRESULT Vc7UmdFlushCommandStream(VC7_UMD_DEVICE *Dev, BOOL WaitForIdle);
HRESULT Vc7UmdFlushAndGrowArena(VC7_UMD_DEVICE *Dev, UINT32 MinNeededBytes);
UINT8 *Vc7UmdArenaAlloc(VC7_UMD_DEVICE *Dev, UINT32 Bytes, UINT32 Align, UINT32 *OutGpuVa);
VOID Vc7UmdTrackArenaRenamed(VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res, UINT32 SlotIdx);
VOID Vc7UmdUntrackArenaRenamed(VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res);
VOID Vc7UmdFlushRenamedBufferShadow(VC7_UMD_RESOURCE *Res);
BOOL Vc7UmdPromoteArenaRenamedToBo(VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res);

HRESULT Vc7UmdShaderSlabUpload(
    VC7_UMD_DEVICE *Dev,
    const VOID *CodePtr,
    UINT32 CodeBytes,
    UINT32 *OutGpuVa
);

/* =========================================================================
 * BLAKE3 & Two-Tier D3DWDDM2_2DDI Shader Cache (vc7umd_cache.cpp)
 * ========================================================================= */

VOID Vc7UmdBlake3Hash(const VOID *Data, SIZE_T Len, VC7_BLAKE3_HASH *OutHash);

VOID Vc7UmdShaderCacheInit(VC7_SHADER_CACHE *Cache, const VC7_UMD_ADAPTER_INFO *Info);
VOID Vc7UmdShaderCacheDestroy(VC7_SHADER_CACHE *Cache);
VOID Vc7UmdAdapterProgCacheDestroy(VC7_UMD_ADAPTER *Adapter);

VOID Vc7UmdShaderCacheComputeStageKey(
    const VC7_SHADER_CACHE *Cache,
    UINT32 StageTag,
    const VOID *DxbcData,
    UINT32 DxbcSize,
    VC7_BLAKE3_HASH *OutStageKey
);

BOOL Vc7UmdShaderCacheGetOrTranslateDxbc(
    VC7_SHADER_CACHE *Cache,
    UINT32 StageTag,
    const VOID *DxbcData,
    UINT32 DxbcSize,
    VC7_BLAKE3_HASH *OutStageKey,
    const UINT32 **OutSpirvWords,
    UINT32 *OutWordCount,
    char *ErrBuf,
    SIZE_T ErrBufSize
);

BOOL Vc7UmdShaderCacheGetOrTranslateDxbcEx(
    VC7_UMD_ADAPTER *Adapter,
    VC7_SHADER_CACHE *Cache,
    UINT32 StageTag,
    const VOID *DxbcData,
    UINT32 DxbcSize,
    VC7_BLAKE3_HASH *OutStageKey,
    const UINT32 **OutSpirvWords,
    UINT32 *OutWordCount,
    char *ErrBuf,
    SIZE_T ErrBufSize
);

const VC7_PROG_CACHE_ENTRY *Vc7UmdShaderCacheGetOrCompileGraphicsPrehashed(
    VC7_UMD_DEVICE *Dev,
    const VC7_BLAKE3_HASH *VsStageKey,
    const VOID *VsDxbc,
    UINT32 VsDxbcSize,
    const UINT32 *VsSpirv,
    UINT32 VsSpirvWords,
    const VC7_BLAKE3_HASH *GsStageKey,
    const VOID *GsDxbc,
    UINT32 GsDxbcSize,
    const UINT32 *GsSpirv,
    UINT32 GsSpirvWords,
    const VC7_BLAKE3_HASH *FsStageKey,
    const VOID *FsDxbc,
    UINT32 FsDxbcSize,
    const UINT32 *FsSpirv,
    UINT32 FsSpirvWords,
    const VC7_FS_COMPILE_KEY *Key,
    char *ErrBuf,
    SIZE_T ErrBufSize
);

const VC7_PROG_CACHE_ENTRY *Vc7UmdShaderCacheGetOrCompileGraphicsEx(
    VC7_UMD_DEVICE *Dev,
    const VOID *VsDxbc,
    UINT32 VsDxbcSize,
    const VOID *GsDxbc,
    UINT32 GsDxbcSize,
    const VOID *FsDxbc,
    UINT32 FsDxbcSize,
    const VC7_FS_COMPILE_KEY *Key,
    char *ErrBuf,
    SIZE_T ErrBufSize
);

const VC7_PROG_CACHE_ENTRY *Vc7UmdShaderCacheGetOrCompileGraphics(
    VC7_UMD_DEVICE *Dev,
    const VOID *VsDxbc,
    UINT32 VsDxbcSize,
    const VOID *FsDxbc,
    UINT32 FsDxbcSize,
    const VC7_FS_COMPILE_KEY *Key,
    char *ErrBuf,
    SIZE_T ErrBufSize
);

const VC7_PROG_CACHE_ENTRY *Vc7UmdShaderCacheGetOrCompileComputeEx(
    VC7_UMD_DEVICE *Dev,
    const VC7_BLAKE3_HASH *CsStageKey,
    const VOID *CsDxbc,
    UINT32 CsDxbcSize,
    const UINT32 *CsSpirv,
    UINT32 CsSpirvWords,
    const VC7_CS_COMPILE_KEY *Key,
    char *ErrBuf,
    SIZE_T ErrBufSize
);

const VC7_PROG_CACHE_ENTRY *Vc7UmdShaderCacheGetOrCompileCompute(
    VC7_UMD_DEVICE *Dev,
    const VOID *CsDxbc,
    UINT32 CsDxbcSize,
    char *ErrBuf,
    SIZE_T ErrBufSize
);

/* WDDM 2.2 ShaderCache session DDI entry points */
SIZE_T APIENTRY Vc7CalcPrivateShaderCacheSessionSize(D3D10DDI_HDEVICE hDevice);
VOID APIENTRY Vc7CreateShaderCacheSession(
    D3D10DDI_HDEVICE hDevice,
    D3DWDDM2_2DDI_HCACHESESSION hCacheSession,
    D3DWDDM2_2DDI_HRTCACHESESSION hRtCacheSession
);
VOID APIENTRY Vc7DestroyShaderCacheSession(
    D3D10DDI_HDEVICE hDevice,
    D3DWDDM2_2DDI_HCACHESESSION hCacheSession
);
VOID APIENTRY Vc7SetShaderCacheSession(
    D3D10DDI_HDEVICE hDevice,
    D3DWDDM2_2DDI_HCACHESESSION hCacheSession
);

/* =========================================================================
 * Device Error & Helper Utilities
 * ========================================================================= */

static inline BOOL Vc7UmdIsPendingHr(HRESULT Hr)
{
    return (Hr == E_PENDING || Hr == (HRESULT)0x00000103L /* STATUS_PENDING */) ? TRUE : FALSE;
}

static inline BOOL Vc7UmdIsDeviceRemovedHr(HRESULT Hr)
{
    return (Hr == D3DDDIERR_DEVICEREMOVED ||
            Hr == (HRESULT)0x887A0005L /* DXGI_ERROR_DEVICE_REMOVED */ ||
            Hr == (HRESULT)0x887A0006L /* DXGI_ERROR_DEVICE_HUNG */ ||
            Hr == (HRESULT)0x887A0007L /* DXGI_ERROR_DEVICE_RESET */ ||
            Hr == (HRESULT)0x887A0020L /* DXGI_ERROR_DRIVER_INTERNAL_ERROR */ ||
            Hr == (HRESULT)0xC00002B6L /* STATUS_DEVICE_REMOVED */ ||
            Hr == (HRESULT)0xD00002B6L /* HRESULT_FROM_NT(STATUS_DEVICE_REMOVED) */ ||
            Hr == (HRESULT)0xC01E0200L /* STATUS_GRAPHICS_GPU_EXCEPTION_ON_DEVICE */ ||
            Hr == (HRESULT)0xD01E0200L /* HRESULT_FROM_NT(STATUS_GRAPHICS_GPU_EXCEPTION_ON_DEVICE) */ ||
            Hr == (HRESULT)0xC01E0201L /* STATUS_GRAPHICS_ADAPTER_MUST_BE_RESET */ ||
            Hr == (HRESULT)0xD01E0201L) ? TRUE : FALSE;
}

static inline HRESULT Vc7UmdNormalizeDdiError(VC7_UMD_DEVICE *Dev, HRESULT Hr)
{
    if (Vc7UmdIsDeviceRemovedHr(Hr)) {
        if (Dev) {
            Dev->DeviceLost = TRUE;
        }
        return D3DDDIERR_DEVICEREMOVED;
    }
    if (Hr == E_INVALIDARG) {
        return E_INVALIDARG;
    }
    if (Dev && Dev->DeviceLost) {
        return D3DDDIERR_DEVICEREMOVED;
    }
    if (Hr == DXGI_DDI_ERR_WASSTILLDRAWING || Hr == D3DDDIERR_WASSTILLDRAWING) {
        return DXGI_DDI_ERR_WASSTILLDRAWING;
    }
    if (Hr == E_OUTOFMEMORY) {
        return Hr;
    }
    return E_OUTOFMEMORY;
}

static inline VOID Vc7UmdSetError(VC7_UMD_DEVICE *Dev, HRESULT Hr)
{
    if (Dev && Dev->UMCallbacks.pfnSetErrorCb) {
        HRESULT normHr = Vc7UmdNormalizeDdiError(Dev, Hr);
        Dev->UMCallbacks.pfnSetErrorCb(Dev->hRTCoreLayer, normHr);
    }
}

/* =========================================================================
 * Resource Manager, Format Support & Views (vc7umd_resource.cpp)
 * ========================================================================= */

VC7_PIXEL_FORMAT Vc7UmdDxgiToPixelFormat(DXGI_FORMAT Fmt, UINT32 BindFlags, VC7_BC_FORMAT *OutBc);
UINT32 Vc7UmdDxgiFormatBpp(DXGI_FORMAT Fmt);
BOOL Vc7UmdIsPlanarYuvFormat(DXGI_FORMAT Fmt);
VOID Vc7UmdComputePlanarYuvLayout(
    DXGI_FORMAT Fmt,
    UINT32 Width,
    UINT32 Height,
    UINT32 ArraySize,
    UINT32 *OutRowPitch,
    UINT32 *OutPlane1Offset,
    UINT32 *OutPlane1Pitch,
    UINT32 *OutLayerStride,
    UINT64 *OutTotalBytes);
BOOL Vc7UmdDxgiToVertexFormat(DXGI_FORMAT Fmt, VC7_VERTEX_FORMAT *OutFmt, BOOL *OutIsBgra);
ULONG Vc7UmdDxgiToD3dddiFormat(DXGI_FORMAT Fmt);
DXGI_FORMAT Vc7UmdD3dddiToDxgiFormat(ULONG D3dddiFmt);
UINT32 Vc7UmdProbeOrSyncMpoBoSeg(
    VC7_UMD_DEVICE *Dev,
    UINT64 GpuVa,
    UINT32 CookieHi,
    UINT32 CookieLo,
    BOOL IsReader);

VOID APIENTRY Vc7CheckFormatSupport(
    D3D10DDI_HDEVICE hDevice, DXGI_FORMAT Format, _Out_ UINT *pFormatCaps);
VOID APIENTRY Vc7CheckMultisampleQualityLevels(
    D3D10DDI_HDEVICE hDevice, DXGI_FORMAT Format, UINT SampleCount, UINT Flags,
    _Out_ UINT *pNumQualityLevels);
VOID APIENTRY Vc7CheckMultisampleQualityLevels10(
    D3D10DDI_HDEVICE hDevice, DXGI_FORMAT Format, UINT SampleCount,
    _Out_ UINT *pNumQualityLevels);
VOID APIENTRY Vc7CheckCounterInfo(
    D3D10DDI_HDEVICE hDevice, _Out_ D3D10DDI_COUNTER_INFO *pCounterInfo);
VOID APIENTRY Vc7CheckCounter(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_QUERY Query,
    _Out_ D3D10DDI_COUNTER_TYPE *pCounterType, _Out_ UINT *pActiveCounters,
    _Out_writes_to_opt_(*pNameLength, *pNameLength) LPSTR pName, _Inout_opt_ UINT *pNameLength,
    _Out_writes_to_opt_(*pUnitsLength, *pUnitsLength) LPSTR pUnits, _Inout_opt_ UINT *pUnitsLength,
    _Out_writes_to_opt_(*pDescriptionLength, *pDescriptionLength) LPSTR pDescription,
    _Inout_opt_ UINT *pDescriptionLength);

SIZE_T APIENTRY Vc7CalcPrivateResourceSize11(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11DDIARG_CREATERESOURCE *pCreateResource);
VOID APIENTRY Vc7CreateResource11(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11DDIARG_CREATERESOURCE *pCreateResource,
    D3D10DDI_HRESOURCE hResource, D3D10DDI_HRTRESOURCE hRTResource);
SIZE_T APIENTRY Vc7CalcPrivateResourceSize10(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10DDIARG_CREATERESOURCE *pCreateResource);
VOID APIENTRY Vc7CreateResource10(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10DDIARG_CREATERESOURCE *pCreateResource,
    D3D10DDI_HRESOURCE hResource, D3D10DDI_HRTRESOURCE hRTResource);
SIZE_T APIENTRY Vc7CalcPrivateOpenedResourceSize(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10DDIARG_OPENRESOURCE *pOpenResource);
VOID APIENTRY Vc7OpenResource(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10DDIARG_OPENRESOURCE *pOpenResource,
    D3D10DDI_HRESOURCE hResource, D3D10DDI_HRTRESOURCE hRTResource);
VOID APIENTRY Vc7DestroyResource(D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hResource);
VOID APIENTRY Vc7SetResourceMinLod(D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hResource, FLOAT MinLod);

VOID APIENTRY Vc7ResourceMap(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hResource, UINT SubResource,
    D3D10_DDI_MAP MapType, UINT MapFlags, _Out_ D3D10DDI_MAPPED_SUBRESOURCE *pMappedSubResource);
VOID APIENTRY Vc7ResourceUnmap(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hResource, UINT SubResource);
VOID APIENTRY Vc7DynamicBufferMapDiscard(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hResource, UINT SubResource,
    D3D10_DDI_MAP MapType, UINT MapFlags, _Out_ D3D10DDI_MAPPED_SUBRESOURCE *pMappedSubResource);
VOID APIENTRY Vc7DynamicBufferMapNoOverwrite(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hResource, UINT SubResource,
    D3D10_DDI_MAP MapType, UINT MapFlags, _Out_ D3D10DDI_MAPPED_SUBRESOURCE *pMappedSubResource);
VOID APIENTRY Vc7DynamicBufferUnmap(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hResource, UINT SubResource);
BOOL APIENTRY Vc7ResourceIsStagingBusy(D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hResource);

SIZE_T APIENTRY Vc7CalcPrivateShaderResourceViewSize20(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3DWDDM2_0DDIARG_CREATESHADERRESOURCEVIEW *pCreate);
VOID APIENTRY Vc7CreateShaderResourceView20(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3DWDDM2_0DDIARG_CREATESHADERRESOURCEVIEW *pCreate,
    D3D10DDI_HSHADERRESOURCEVIEW hView, D3D10DDI_HRTSHADERRESOURCEVIEW hRTView);
SIZE_T APIENTRY Vc7CalcPrivateShaderResourceViewSize11(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11DDIARG_CREATESHADERRESOURCEVIEW *pCreate);
VOID APIENTRY Vc7CreateShaderResourceView11(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11DDIARG_CREATESHADERRESOURCEVIEW *pCreate,
    D3D10DDI_HSHADERRESOURCEVIEW hView, D3D10DDI_HRTSHADERRESOURCEVIEW hRTView);
SIZE_T APIENTRY Vc7CalcPrivateShaderResourceViewSize10_1(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10_1DDIARG_CREATESHADERRESOURCEVIEW *pCreate);
VOID APIENTRY Vc7CreateShaderResourceView10_1(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10_1DDIARG_CREATESHADERRESOURCEVIEW *pCreate,
    D3D10DDI_HSHADERRESOURCEVIEW hView, D3D10DDI_HRTSHADERRESOURCEVIEW hRTView);
SIZE_T APIENTRY Vc7CalcPrivateShaderResourceViewSize10(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10DDIARG_CREATESHADERRESOURCEVIEW *pCreate);
VOID APIENTRY Vc7CreateShaderResourceView10(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10DDIARG_CREATESHADERRESOURCEVIEW *pCreate,
    D3D10DDI_HSHADERRESOURCEVIEW hView, D3D10DDI_HRTSHADERRESOURCEVIEW hRTView);
VOID APIENTRY Vc7DestroyShaderResourceView(D3D10DDI_HDEVICE hDevice, D3D10DDI_HSHADERRESOURCEVIEW hView);

SIZE_T APIENTRY Vc7CalcPrivateRenderTargetViewSize20(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3DWDDM2_0DDIARG_CREATERENDERTARGETVIEW *pCreate);
VOID APIENTRY Vc7CreateRenderTargetView20(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3DWDDM2_0DDIARG_CREATERENDERTARGETVIEW *pCreate,
    D3D10DDI_HRENDERTARGETVIEW hView, D3D10DDI_HRTRENDERTARGETVIEW hRTView);
SIZE_T APIENTRY Vc7CalcPrivateRenderTargetViewSize10(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10DDIARG_CREATERENDERTARGETVIEW *pCreate);
VOID APIENTRY Vc7CreateRenderTargetView10(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10DDIARG_CREATERENDERTARGETVIEW *pCreate,
    D3D10DDI_HRENDERTARGETVIEW hView, D3D10DDI_HRTRENDERTARGETVIEW hRTView);
VOID APIENTRY Vc7DestroyRenderTargetView(D3D10DDI_HDEVICE hDevice, D3D10DDI_HRENDERTARGETVIEW hView);

SIZE_T APIENTRY Vc7CalcPrivateDepthStencilViewSize11(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11DDIARG_CREATEDEPTHSTENCILVIEW *pCreate);
VOID APIENTRY Vc7CreateDepthStencilView11(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11DDIARG_CREATEDEPTHSTENCILVIEW *pCreate,
    D3D10DDI_HDEPTHSTENCILVIEW hView, D3D10DDI_HRTDEPTHSTENCILVIEW hRTView);
SIZE_T APIENTRY Vc7CalcPrivateDepthStencilViewSize10(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10DDIARG_CREATEDEPTHSTENCILVIEW *pCreate);
VOID APIENTRY Vc7CreateDepthStencilView10(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10DDIARG_CREATEDEPTHSTENCILVIEW *pCreate,
    D3D10DDI_HDEPTHSTENCILVIEW hView, D3D10DDI_HRTDEPTHSTENCILVIEW hRTView);
VOID APIENTRY Vc7DestroyDepthStencilView(D3D10DDI_HDEVICE hDevice, D3D10DDI_HDEPTHSTENCILVIEW hView);

SIZE_T APIENTRY Vc7CalcPrivateUnorderedAccessViewSize20(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3DWDDM2_0DDIARG_CREATEUNORDEREDACCESSVIEW *pCreate);
VOID APIENTRY Vc7CreateUnorderedAccessView20(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3DWDDM2_0DDIARG_CREATEUNORDEREDACCESSVIEW *pCreate,
    D3D11DDI_HUNORDEREDACCESSVIEW hView, D3D11DDI_HRTUNORDEREDACCESSVIEW hRTView);
SIZE_T APIENTRY Vc7CalcPrivateUnorderedAccessViewSize11(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11DDIARG_CREATEUNORDEREDACCESSVIEW *pCreate);
VOID APIENTRY Vc7CreateUnorderedAccessView11(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11DDIARG_CREATEUNORDEREDACCESSVIEW *pCreate,
    D3D11DDI_HUNORDEREDACCESSVIEW hView, D3D11DDI_HRTUNORDEREDACCESSVIEW hRTView);
VOID APIENTRY Vc7DestroyUnorderedAccessView(D3D10DDI_HDEVICE hDevice, D3D11DDI_HUNORDEREDACCESSVIEW hView);

/* =========================================================================
 * Shaders, Pipeline States, Bindings & Queries (vc7umd_state.cpp)
 * ========================================================================= */

SIZE_T APIENTRY Vc7CalcPrivateShaderSize11_1(
    D3D10DDI_HDEVICE hDevice, _In_reads_(pCode[1]) CONST UINT *pCode,
    _In_ CONST D3D11_1DDIARG_STAGE_IO_SIGNATURES *pSignatures);
SIZE_T APIENTRY Vc7CalcPrivateShaderSize10(
    D3D10DDI_HDEVICE hDevice, _In_reads_(pCode[1]) CONST UINT *pCode,
    _In_ CONST D3D10DDIARG_STAGE_IO_SIGNATURES *pSignatures);
VOID APIENTRY Vc7CreateVertexShader11_1(
    D3D10DDI_HDEVICE hDevice, _In_reads_(pCode[1]) CONST UINT *pCode,
    D3D10DDI_HSHADER hShader, D3D10DDI_HRTSHADER hRTShader,
    _In_ CONST D3D11_1DDIARG_STAGE_IO_SIGNATURES *pSignatures);
VOID APIENTRY Vc7CreateVertexShader10(
    D3D10DDI_HDEVICE hDevice, _In_reads_(pCode[1]) CONST UINT *pCode,
    D3D10DDI_HSHADER hShader, D3D10DDI_HRTSHADER hRTShader,
    _In_ CONST D3D10DDIARG_STAGE_IO_SIGNATURES *pSignatures);
VOID APIENTRY Vc7CreatePixelShader11_1(
    D3D10DDI_HDEVICE hDevice, _In_reads_(pCode[1]) CONST UINT *pCode,
    D3D10DDI_HSHADER hShader, D3D10DDI_HRTSHADER hRTShader,
    _In_ CONST D3D11_1DDIARG_STAGE_IO_SIGNATURES *pSignatures);
VOID APIENTRY Vc7CreatePixelShader10(
    D3D10DDI_HDEVICE hDevice, _In_reads_(pCode[1]) CONST UINT *pCode,
    D3D10DDI_HSHADER hShader, D3D10DDI_HRTSHADER hRTShader,
    _In_ CONST D3D10DDIARG_STAGE_IO_SIGNATURES *pSignatures);
VOID APIENTRY Vc7CreateGeometryShader11_1(
    D3D10DDI_HDEVICE hDevice, _In_reads_(pCode[1]) CONST UINT *pCode,
    D3D10DDI_HSHADER hShader, D3D10DDI_HRTSHADER hRTShader,
    _In_ CONST D3D11_1DDIARG_STAGE_IO_SIGNATURES *pSignatures);
VOID APIENTRY Vc7CreateGeometryShader10(
    D3D10DDI_HDEVICE hDevice, _In_reads_(pCode[1]) CONST UINT *pCode,
    D3D10DDI_HSHADER hShader, D3D10DDI_HRTSHADER hRTShader,
    _In_ CONST D3D10DDIARG_STAGE_IO_SIGNATURES *pSignatures);
SIZE_T APIENTRY Vc7CalcPrivateGeometryShaderWithStreamOutput11_1(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11DDIARG_CREATEGEOMETRYSHADERWITHSTREAMOUTPUT *pCreate,
    _In_ CONST D3D11_1DDIARG_STAGE_IO_SIGNATURES *pSignatures);
VOID APIENTRY Vc7CreateGeometryShaderWithStreamOutput11_1(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11DDIARG_CREATEGEOMETRYSHADERWITHSTREAMOUTPUT *pCreate,
    D3D10DDI_HSHADER hShader, D3D10DDI_HRTSHADER hRTShader,
    _In_ CONST D3D11_1DDIARG_STAGE_IO_SIGNATURES *pSignatures);
SIZE_T APIENTRY Vc7CalcPrivateGeometryShaderWithStreamOutput11(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11DDIARG_CREATEGEOMETRYSHADERWITHSTREAMOUTPUT *pCreate,
    _In_ CONST D3D10DDIARG_STAGE_IO_SIGNATURES *pSignatures);
VOID APIENTRY Vc7CreateGeometryShaderWithStreamOutput11(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11DDIARG_CREATEGEOMETRYSHADERWITHSTREAMOUTPUT *pCreate,
    D3D10DDI_HSHADER hShader, D3D10DDI_HRTSHADER hRTShader,
    _In_ CONST D3D10DDIARG_STAGE_IO_SIGNATURES *pSignatures);
VOID APIENTRY Vc7CreateComputeShader(
    D3D10DDI_HDEVICE hDevice, _In_reads_(pCode[1]) CONST UINT *pCode,
    D3D10DDI_HSHADER hShader, D3D10DDI_HRTSHADER hRTShader);
VOID APIENTRY Vc7DestroyShader(D3D10DDI_HDEVICE hDevice, D3D10DDI_HSHADER hShader);

SIZE_T APIENTRY Vc7CalcPrivateElementLayoutSize(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10DDIARG_CREATEELEMENTLAYOUT *pCreate);
VOID APIENTRY Vc7CreateElementLayout(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10DDIARG_CREATEELEMENTLAYOUT *pCreate,
    D3D10DDI_HELEMENTLAYOUT hLayout, D3D10DDI_HRTELEMENTLAYOUT hRTLayout);
VOID APIENTRY Vc7DestroyElementLayout(D3D10DDI_HDEVICE hDevice, D3D10DDI_HELEMENTLAYOUT hLayout);

SIZE_T APIENTRY Vc7CalcPrivateBlendStateSize11_1(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11_1_DDI_BLEND_DESC *pDesc);
VOID APIENTRY Vc7CreateBlendState11_1(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11_1_DDI_BLEND_DESC *pDesc,
    D3D10DDI_HBLENDSTATE hState, D3D10DDI_HRTBLENDSTATE hRTState);
SIZE_T APIENTRY Vc7CalcPrivateBlendStateSize10_1(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10_1_DDI_BLEND_DESC *pDesc);
VOID APIENTRY Vc7CreateBlendState10_1(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10_1_DDI_BLEND_DESC *pDesc,
    D3D10DDI_HBLENDSTATE hState, D3D10DDI_HRTBLENDSTATE hRTState);
SIZE_T APIENTRY Vc7CalcPrivateBlendStateSize10(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10_DDI_BLEND_DESC *pDesc);
VOID APIENTRY Vc7CreateBlendState10(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10_DDI_BLEND_DESC *pDesc,
    D3D10DDI_HBLENDSTATE hState, D3D10DDI_HRTBLENDSTATE hRTState);
VOID APIENTRY Vc7DestroyBlendState(D3D10DDI_HDEVICE hDevice, D3D10DDI_HBLENDSTATE hState);

SIZE_T APIENTRY Vc7CalcPrivateDepthStencilStateSize(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10_DDI_DEPTH_STENCIL_DESC *pDesc);
VOID APIENTRY Vc7CreateDepthStencilState(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10_DDI_DEPTH_STENCIL_DESC *pDesc,
    D3D10DDI_HDEPTHSTENCILSTATE hState, D3D10DDI_HRTDEPTHSTENCILSTATE hRTState);
VOID APIENTRY Vc7DestroyDepthStencilState(D3D10DDI_HDEVICE hDevice, D3D10DDI_HDEPTHSTENCILSTATE hState);

SIZE_T APIENTRY Vc7CalcPrivateRasterizerStateSize20(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3DWDDM2_0DDI_RASTERIZER_DESC *pDesc);
VOID APIENTRY Vc7CreateRasterizerState20(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3DWDDM2_0DDI_RASTERIZER_DESC *pDesc,
    D3D10DDI_HRASTERIZERSTATE hState, D3D10DDI_HRTRASTERIZERSTATE hRTState);
SIZE_T APIENTRY Vc7CalcPrivateRasterizerStateSize11_1(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11_1_DDI_RASTERIZER_DESC *pDesc);
VOID APIENTRY Vc7CreateRasterizerState11_1(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11_1_DDI_RASTERIZER_DESC *pDesc,
    D3D10DDI_HRASTERIZERSTATE hState, D3D10DDI_HRTRASTERIZERSTATE hRTState);
SIZE_T APIENTRY Vc7CalcPrivateRasterizerStateSize10(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10_DDI_RASTERIZER_DESC *pDesc);
VOID APIENTRY Vc7CreateRasterizerState10(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10_DDI_RASTERIZER_DESC *pDesc,
    D3D10DDI_HRASTERIZERSTATE hState, D3D10DDI_HRTRASTERIZERSTATE hRTState);
VOID APIENTRY Vc7DestroyRasterizerState(D3D10DDI_HDEVICE hDevice, D3D10DDI_HRASTERIZERSTATE hState);

SIZE_T APIENTRY Vc7CalcPrivateSamplerSize(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10_DDI_SAMPLER_DESC *pDesc);
VOID APIENTRY Vc7CreateSampler(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10_DDI_SAMPLER_DESC *pDesc,
    D3D10DDI_HSAMPLER hSampler, D3D10DDI_HRTSAMPLER hRTSampler);
VOID APIENTRY Vc7DestroySampler(D3D10DDI_HDEVICE hDevice, D3D10DDI_HSAMPLER hSampler);

SIZE_T APIENTRY Vc7CalcPrivateQuerySize20(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3DWDDM2_0DDIARG_CREATEQUERY *pCreate);
VOID APIENTRY Vc7CreateQuery20(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3DWDDM2_0DDIARG_CREATEQUERY *pCreate,
    D3D10DDI_HQUERY hQuery, D3D10DDI_HRTQUERY hRTQuery);
SIZE_T APIENTRY Vc7CalcPrivateQuerySize10(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10DDIARG_CREATEQUERY *pCreate);
VOID APIENTRY Vc7CreateQuery10(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10DDIARG_CREATEQUERY *pCreate,
    D3D10DDI_HQUERY hQuery, D3D10DDI_HRTQUERY hRTQuery);
VOID APIENTRY Vc7DestroyQuery(D3D10DDI_HDEVICE hDevice, D3D10DDI_HQUERY hQuery);
VOID APIENTRY Vc7QueryBegin(D3D10DDI_HDEVICE hDevice, D3D10DDI_HQUERY hQuery);
VOID APIENTRY Vc7QueryEnd(D3D10DDI_HDEVICE hDevice, D3D10DDI_HQUERY hQuery);
VOID APIENTRY Vc7QueryGetData(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HQUERY hQuery,
    _Out_writes_bytes_all_opt_(DataSize) VOID *pData, UINT DataSize, UINT Flags);

/* Pipeline State-Binding DDIs */
VOID APIENTRY Vc7IaSetInputLayout(D3D10DDI_HDEVICE hDevice, D3D10DDI_HELEMENTLAYOUT hLayout);
VOID APIENTRY Vc7IaSetVertexBuffers(
    D3D10DDI_HDEVICE hDevice, UINT StartBuffer, UINT NumBuffers,
    _In_reads_(NumBuffers) CONST D3D10DDI_HRESOURCE *phBuffers,
    _In_reads_(NumBuffers) CONST UINT *pStrides,
    _In_reads_(NumBuffers) CONST UINT *pOffsets);
VOID APIENTRY Vc7IaSetIndexBuffer(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hBuffer, DXGI_FORMAT Format, UINT Offset);
VOID APIENTRY Vc7IaSetTopology(D3D10DDI_HDEVICE hDevice, D3D10_DDI_PRIMITIVE_TOPOLOGY Topology);

VOID APIENTRY Vc7VsSetShader(D3D10DDI_HDEVICE hDevice, D3D10DDI_HSHADER hShader);
VOID APIENTRY Vc7PsSetShader(D3D10DDI_HDEVICE hDevice, D3D10DDI_HSHADER hShader);
VOID APIENTRY Vc7CsSetShader(D3D10DDI_HDEVICE hDevice, D3D10DDI_HSHADER hShader);
VOID APIENTRY Vc7GsSetShader(D3D10DDI_HDEVICE hDevice, D3D10DDI_HSHADER hShader);
VOID APIENTRY Vc7VsSetShaderWithIfaces(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HSHADER hShader, UINT NumClassInstances,
    _In_reads_(NumClassInstances) CONST UINT *pIfaces,
    _In_reads_(NumClassInstances) CONST D3D11DDIARG_POINTERDATA *pPointerData);
VOID APIENTRY Vc7PsSetShaderWithIfaces(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HSHADER hShader, UINT NumClassInstances,
    _In_reads_(NumClassInstances) CONST UINT *pIfaces,
    _In_reads_(NumClassInstances) CONST D3D11DDIARG_POINTERDATA *pPointerData);
VOID APIENTRY Vc7CsSetShaderWithIfaces(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HSHADER hShader, UINT NumClassInstances,
    _In_reads_(NumClassInstances) CONST UINT *pIfaces,
    _In_reads_(NumClassInstances) CONST D3D11DDIARG_POINTERDATA *pPointerData);
VOID APIENTRY Vc7GsSetShaderWithIfaces(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HSHADER hShader, UINT NumClassInstances,
    _In_reads_(NumClassInstances) CONST UINT *pIfaces,
    _In_reads_(NumClassInstances) CONST D3D11DDIARG_POINTERDATA *pPointerData);

VOID APIENTRY Vc7VsSetConstantBuffers11_1(
    D3D10DDI_HDEVICE hDevice, UINT StartSlot, UINT NumBuffers,
    _In_reads_(NumBuffers) CONST D3D10DDI_HRESOURCE *phBuffers,
    _In_reads_opt_(NumBuffers) CONST UINT *pFirstConstant,
    _In_reads_opt_(NumBuffers) CONST UINT *pNumConstants);
VOID APIENTRY Vc7PsSetConstantBuffers11_1(
    D3D10DDI_HDEVICE hDevice, UINT StartSlot, UINT NumBuffers,
    _In_reads_(NumBuffers) CONST D3D10DDI_HRESOURCE *phBuffers,
    _In_reads_opt_(NumBuffers) CONST UINT *pFirstConstant,
    _In_reads_opt_(NumBuffers) CONST UINT *pNumConstants);
VOID APIENTRY Vc7CsSetConstantBuffers11_1(
    D3D10DDI_HDEVICE hDevice, UINT StartSlot, UINT NumBuffers,
    _In_reads_(NumBuffers) CONST D3D10DDI_HRESOURCE *phBuffers,
    _In_reads_opt_(NumBuffers) CONST UINT *pFirstConstant,
    _In_reads_opt_(NumBuffers) CONST UINT *pNumConstants);
VOID APIENTRY Vc7GsSetConstantBuffers11_1(
    D3D10DDI_HDEVICE hDevice, UINT StartSlot, UINT NumBuffers,
    _In_reads_(NumBuffers) CONST D3D10DDI_HRESOURCE *phBuffers,
    _In_reads_opt_(NumBuffers) CONST UINT *pFirstConstant,
    _In_reads_opt_(NumBuffers) CONST UINT *pNumConstants);
VOID APIENTRY Vc7VsSetConstantBuffers10(
    D3D10DDI_HDEVICE hDevice, UINT StartSlot, UINT NumBuffers,
    _In_reads_(NumBuffers) CONST D3D10DDI_HRESOURCE *phBuffers);
VOID APIENTRY Vc7PsSetConstantBuffers10(
    D3D10DDI_HDEVICE hDevice, UINT StartSlot, UINT NumBuffers,
    _In_reads_(NumBuffers) CONST D3D10DDI_HRESOURCE *phBuffers);
VOID APIENTRY Vc7CsSetConstantBuffers10(
    D3D10DDI_HDEVICE hDevice, UINT StartSlot, UINT NumBuffers,
    _In_reads_(NumBuffers) CONST D3D10DDI_HRESOURCE *phBuffers);
VOID APIENTRY Vc7GsSetConstantBuffers10(
    D3D10DDI_HDEVICE hDevice, UINT StartSlot, UINT NumBuffers,
    _In_reads_(NumBuffers) CONST D3D10DDI_HRESOURCE *phBuffers);

VOID APIENTRY Vc7VsSetShaderResources(
    D3D10DDI_HDEVICE hDevice, UINT Offset, UINT NumViews,
    _In_reads_(NumViews) CONST D3D10DDI_HSHADERRESOURCEVIEW *phViews);
VOID APIENTRY Vc7PsSetShaderResources(
    D3D10DDI_HDEVICE hDevice, UINT Offset, UINT NumViews,
    _In_reads_(NumViews) CONST D3D10DDI_HSHADERRESOURCEVIEW *phViews);
VOID APIENTRY Vc7CsSetShaderResources(
    D3D10DDI_HDEVICE hDevice, UINT Offset, UINT NumViews,
    _In_reads_(NumViews) CONST D3D10DDI_HSHADERRESOURCEVIEW *phViews);
VOID APIENTRY Vc7GsSetShaderResources(
    D3D10DDI_HDEVICE hDevice, UINT Offset, UINT NumViews,
    _In_reads_(NumViews) CONST D3D10DDI_HSHADERRESOURCEVIEW *phViews);

VOID APIENTRY Vc7VsSetSamplers(
    D3D10DDI_HDEVICE hDevice, UINT Offset, UINT NumSamplers,
    _In_reads_(NumSamplers) CONST D3D10DDI_HSAMPLER *phSamplers);
VOID APIENTRY Vc7PsSetSamplers(
    D3D10DDI_HDEVICE hDevice, UINT Offset, UINT NumSamplers,
    _In_reads_(NumSamplers) CONST D3D10DDI_HSAMPLER *phSamplers);
VOID APIENTRY Vc7CsSetSamplers(
    D3D10DDI_HDEVICE hDevice, UINT Offset, UINT NumSamplers,
    _In_reads_(NumSamplers) CONST D3D10DDI_HSAMPLER *phSamplers);
VOID APIENTRY Vc7GsSetSamplers(
    D3D10DDI_HDEVICE hDevice, UINT Offset, UINT NumSamplers,
    _In_reads_(NumSamplers) CONST D3D10DDI_HSAMPLER *phSamplers);

VOID APIENTRY Vc7CsSetUnorderedAccessViews(
    D3D10DDI_HDEVICE hDevice, UINT Offset, UINT NumViews,
    _In_reads_(NumViews) CONST D3D11DDI_HUNORDEREDACCESSVIEW *phViews,
    _In_reads_(NumViews) CONST UINT *pUAVInitialCounts);

VOID APIENTRY Vc7SetRenderTargets11(
    D3D10DDI_HDEVICE hDevice,
    _In_reads_(NumRTVs) CONST D3D10DDI_HRENDERTARGETVIEW *phRTVs,
    UINT NumRTVs, UINT ClearSlots, D3D10DDI_HDEPTHSTENCILVIEW hDSV,
    _In_reads_(NumUAVs) CONST D3D11DDI_HUNORDEREDACCESSVIEW *phUAVs,
    _In_reads_(NumUAVs) CONST UINT *pUAVInitialCounts,
    UINT UAVIndex, UINT NumUAVs, UINT UAVFirsttoSet, UINT UAVNumberUpdated);
VOID APIENTRY Vc7SetRenderTargets10(
    D3D10DDI_HDEVICE hDevice,
    _In_reads_(NumRTVs) CONST D3D10DDI_HRENDERTARGETVIEW *phRTVs,
    UINT NumRTVs, UINT ClearSlots, D3D10DDI_HDEPTHSTENCILVIEW hDSV);

VOID APIENTRY Vc7SetBlendState(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HBLENDSTATE hState,
    CONST FLOAT BlendFactor[4], UINT SampleMask);
VOID APIENTRY Vc7SetDepthStencilState(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HDEPTHSTENCILSTATE hState, UINT StencilRef);
VOID APIENTRY Vc7SetRasterizerState(D3D10DDI_HDEVICE hDevice, D3D10DDI_HRASTERIZERSTATE hState);
VOID APIENTRY Vc7SetViewports(
    D3D10DDI_HDEVICE hDevice, UINT NumViewports, UINT ClearViewports,
    _In_reads_(NumViewports) CONST D3D10_DDI_VIEWPORT *pViewports);
VOID APIENTRY Vc7SetScissorRects(
    D3D10DDI_HDEVICE hDevice, UINT NumRects, UINT ClearRects,
    _In_reads_(NumRects) CONST D3D10_DDI_RECT *pRects);
VOID APIENTRY Vc7SetPredication(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HQUERY hQuery, BOOL PredicateValue);

/* =========================================================================
 * TBDR Render Pass, Draw, Clear, Copy, Blit & Compute DDIs (vc7umd_draw.cpp)
 * ========================================================================= */

HRESULT Vc7UmdEndPass(VC7_UMD_DEVICE *Dev);
VOID    Vc7UmdEndPassIfReferencing(VC7_UMD_DEVICE *Dev, const VC7_UMD_RESOURCE *Res);
VOID    Vc7UmdMaterializePendingClear(VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res);
VOID    Vc7UmdFlushAllPendingClears(VC7_UMD_DEVICE *Dev);
VOID    Vc7UmdForgetPendingClear(VC7_UMD_DEVICE *Dev, const VC7_UMD_RESOURCE *Res);
BOOL    Vc7UmdEnsureLinearResourceShadowUif(VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res);
UINT32  Vc7UmdEstimateQtsBytes(UINT32 Width, UINT32 Height, UINT32 RtCount, UINT32 SampleCount);
BOOL    Vc7UmdEnsureQtsCapacity(VC7_UMD_DEVICE *Dev, UINT32 ReqBytes);
VOID    Vc7UmdClampPacketTargetBytes(const VC7_UMD_RESOURCE *RtRes, UINT32 RtMip, VC7_CMD_PACKET *Pkt);
VOID    Vc7UmdEnsureBuiltinStageKeys(VC7_UMD_DEVICE *Dev);
HRESULT Vc7UmdMaintainStagingCache(VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res);
HRESULT Vc7UmdMaintainStagingCacheRange(
    VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res, UINT64 ByteOffset, UINT64 ByteLength);

HRESULT Vc7UmdGpuBlitSubresource(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_RESOURCE *DstRes,
    UINT32 DstSubresource,
    const D3D10_DDI_RECT *DstRect,
    VC7_UMD_RESOURCE *SrcRes,
    UINT32 SrcSubresource,
    const D3D10_DDI_RECT *SrcRect,
    DXGI_DDI_MODE_ROTATION Rotate,
    BOOL LinearFilter,
    BOOL PreserveRawBits
);
HRESULT Vc7UmdGpuBlitSubresourceRects(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_RESOURCE *DstRes,
    UINT32 DstSubresource,
    VC7_UMD_RESOURCE *SrcRes,
    UINT32 SrcSubresource,
    _In_reads_(RectCount) const D3D10_DDI_RECT *Rects,
    UINT32 RectCount,
    BOOL PreserveRawBits
);

VOID APIENTRY Vc7Draw(D3D10DDI_HDEVICE hDevice, UINT VertexCount, UINT StartVertexLocation);
VOID APIENTRY Vc7DrawIndexed(
    D3D10DDI_HDEVICE hDevice, UINT IndexCount, UINT StartIndexLocation, INT BaseVertexLocation);
VOID APIENTRY Vc7DrawInstanced(
    D3D10DDI_HDEVICE hDevice, UINT VertexCountPerInstance, UINT InstanceCount,
    UINT StartVertexLocation, UINT StartInstanceLocation);
VOID APIENTRY Vc7DrawIndexedInstanced(
    D3D10DDI_HDEVICE hDevice, UINT IndexCountPerInstance, UINT InstanceCount,
    UINT StartIndexLocation, INT BaseVertexLocation, UINT StartInstanceLocation);
VOID APIENTRY Vc7DrawAuto(D3D10DDI_HDEVICE hDevice);
VOID APIENTRY Vc7Dispatch(
    D3D10DDI_HDEVICE hDevice, UINT ThreadGroupCountX, UINT ThreadGroupCountY, UINT ThreadGroupCountZ);

VOID APIENTRY Vc7ClearRenderTargetView(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRENDERTARGETVIEW hView, FLOAT ColorRGBA[4]);
VOID APIENTRY Vc7ClearDepthStencilView(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HDEPTHSTENCILVIEW hView,
    UINT ClearFlags, FLOAT Depth, UINT8 Stencil);
VOID APIENTRY Vc7ClearView(
    D3D10DDI_HDEVICE hDevice, D3D11DDI_HANDLETYPE ViewType, VOID *pView,
    CONST FLOAT Color[4], _In_reads_opt_(NumRects) CONST D3D10_DDI_RECT *pRects, UINT NumRects);
VOID APIENTRY Vc7ClearUnorderedAccessViewUint(
    D3D10DDI_HDEVICE hDevice, D3D11DDI_HUNORDEREDACCESSVIEW hView, CONST UINT Values[4]);
VOID APIENTRY Vc7ClearUnorderedAccessViewFloat(
    D3D10DDI_HDEVICE hDevice, D3D11DDI_HUNORDEREDACCESSVIEW hView, CONST FLOAT Values[4]);
VOID APIENTRY Vc7Discard(
    D3D10DDI_HDEVICE hDevice, D3D11DDI_HANDLETYPE HandleType, VOID *hResourceOrView,
    _In_reads_opt_(NumRects) CONST D3D10_DDI_RECT *pRects, UINT NumRects);

VOID APIENTRY Vc7ResourceCopy(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hDstResource, D3D10DDI_HRESOURCE hSrcResource);
VOID APIENTRY Vc7ResourceCopyRegion11_1(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hDstResource, UINT DstSubresource,
    UINT DstX, UINT DstY, UINT DstZ,
    D3D10DDI_HRESOURCE hSrcResource, UINT SrcSubresource,
    _In_opt_ CONST D3D10_DDI_BOX *pSrcBox, UINT CopyFlags);
VOID APIENTRY Vc7ResourceCopyRegion10(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hDstResource, UINT DstSubresource,
    UINT DstX, UINT DstY, UINT DstZ,
    D3D10DDI_HRESOURCE hSrcResource, UINT SrcSubresource,
    _In_opt_ CONST D3D10_DDI_BOX *pSrcBox);
VOID APIENTRY Vc7ResourceResolveSubresource(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hDstResource, UINT DstSubresource,
    D3D10DDI_HRESOURCE hSrcResource, UINT SrcSubresource, DXGI_FORMAT ResolveFormat);
VOID APIENTRY Vc7ResourceUpdateSubresourceUP11_1(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hDstResource, UINT DstSubresource,
    _In_opt_ CONST D3D10_DDI_BOX *pDstBox, _In_ CONST VOID *pSysMemUP,
    UINT RowPitch, UINT DepthPitch, UINT CopyFlags);
VOID APIENTRY Vc7ResourceUpdateSubresourceUP10(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hDstResource, UINT DstSubresource,
    _In_opt_ CONST D3D10_DDI_BOX *pDstBox, _In_ CONST VOID *pSysMemUP,
    UINT RowPitch, UINT DepthPitch);
VOID APIENTRY Vc7GenMips(D3D10DDI_HDEVICE hDevice, D3D10DDI_HSHADERRESOURCEVIEW hView);
VOID APIENTRY Vc7SrvReadAfterWriteHazard(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HSHADERRESOURCEVIEW hView, D3D10DDI_HRESOURCE hResource);
VOID APIENTRY Vc7ResourceReadAfterWriteHazard(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hResource);

/* =========================================================================
 * D3D11VA Video Device, Views & Node 0 Hardware VideoProcessor (vc7umd_video.cpp)
 * ========================================================================= */

/* Private stream extension GUID for explicit SAND128 / P030 test/diagnostic tagging:
 * {7C563731-5341-4E44-3132-385030333000} */
static const GUID VC7_VP_STREAM_EXT_SAND128_GUID = {
    0x7C563731u, 0x5341u, 0x4E44u,
    { 0x31u, 0x32u, 0x38u, 0x50u, 0x30u, 0x33u, 0x30u, 0x00u }
};

typedef struct _VC7_VP_STREAM_EXT_SAND128 {
    UINT32 TilingMode;         /* 0 = auto/linear, VC7_TILING_SAND128 (128) = SAND128 */
    UINT32 IsP030;             /* 0 = 8-bit sand8, 1 = 10-bit P030 3-in-32b sand30 */
    UINT32 YColStrideRows;     /* 128B column stride in rows for Plane 0 (0 = Height) */
    UINT32 UVColStrideRows;    /* 128B column stride in rows for Plane 1 (0 = Height/2) */
    UINT32 Plane1OffsetBytes;  /* Byte offset of Plane 1 UV from slice base (0 = auto) */
} VC7_VP_STREAM_EXT_SAND128;

typedef struct _VC7_UMD_VDOV {
    UINT32            Magic;
    VC7_UMD_RESOURCE *Resource;
    GUID              DecodeProfile;
    UINT              MipSlice;
    UINT              FirstArraySlice;
    UINT              ArraySize;
} VC7_UMD_VDOV;

HRESULT APIENTRY Vc7RetrieveSubObject(
    D3D10DDI_HDEVICE hDevice,
    _In_ UINT32 SubDeviceID,
    _In_ SIZE_T ParamSize,
    _In_reads_bytes_opt_(ParamSize) void *pParams,
    _In_ SIZE_T OutputParamSize,
    _Out_writes_bytes_(OutputParamSize) void *pOutputParamsBuffer);

HRESULT Vc7UmdDetileSandToLinear(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_RESOURCE *DstRes,
    UINT32 DstSlice,
    VC7_UMD_RESOURCE *SrcRes,
    UINT32 SrcSlice);

HRESULT Vc7UmdDetileSandToShadowUif(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_RESOURCE *Res,
    UINT32 SliceIndex);

HRESULT Vc7UmdCopySandToMpoSwapchain(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_RESOURCE *DstRes,
    VC7_UMD_RESOURCE *SrcRes,
    UINT32 SrcSlice);

HRESULT Vc7UmdMaterializeDeferredSandLinear(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_RESOURCE *Res);

VOID Vc7UmdClearSandRuntimeTag(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_RESOURCE *Res);

BOOL Vc7UmdSyncSharedSandRuntimeTag(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_RESOURCE *Res);

HRESULT Vc7UmdSyncYuy2MpoScanout(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_RESOURCE *Res);

HRESULT Vc7UmdSyncStaleLinearYuvFromUif(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_RESOURCE *Res);

/* =========================================================================
 * HEVC-WP5: D3D11VA Stateless HEVC Main & Main10 Decoder (vc7umd_hevc_dec.cpp)
 * ========================================================================= */

HRESULT Vc7UmdEnsureHevcDetileWindow(VC7_UMD_DEVICE *Dev, UINT64 MinBytes);
HRESULT Vc7UmdWaitHevcFenceOnNode0(VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res, UINT32 SliceIndex);
HRESULT Vc7UmdWaitHevcFenceCpu(VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res, UINT32 SliceIndex);
VOID    Vc7UmdQueryHevcDecoderCaps(VC7_UMD_DEVICE *Dev, D3DWDDM2_0DDI_VIDEO_CAPABILITY_DECODER_CAPS *Caps);

VOID APIENTRY Vc7HevcGetVideoDecoderProfileCount(D3D10DDI_HDEVICE hDevice, UINT *pCount);
VOID APIENTRY Vc7HevcGetVideoDecoderProfile(D3D10DDI_HDEVICE hDevice, UINT Index, GUID *pGuid);
VOID APIENTRY Vc7HevcCheckVideoDecoderFormat(
    D3D10DDI_HDEVICE hDevice, CONST GUID *pGuid, DXGI_FORMAT Format, BOOL *pSupported);
VOID APIENTRY Vc7HevcGetVideoDecoderConfigCount(
    D3D10DDI_HDEVICE hDevice, CONST D3D11_1DDI_VIDEO_DECODER_DESC *pDesc, UINT *pCount);
VOID APIENTRY Vc7HevcGetVideoDecoderConfig(
    D3D10DDI_HDEVICE hDevice, CONST D3D11_1DDI_VIDEO_DECODER_DESC *pDesc,
    UINT Index, D3D11_1DDI_VIDEO_DECODER_CONFIG *pConfig);
VOID APIENTRY Vc7HevcGetVideoDecoderBufferTypeCount(
    D3D10DDI_HDEVICE hDevice, CONST D3D11_1DDI_VIDEO_DECODER_DESC *pDesc, UINT *pCount);
VOID APIENTRY Vc7HevcGetVideoDecoderBufferInfo(
    D3D10DDI_HDEVICE hDevice, CONST D3D11_1DDI_VIDEO_DECODER_DESC *pDesc,
    UINT Index, D3D11_1DDI_VIDEO_DECODER_BUFFER_INFO *pInfo);
SIZE_T APIENTRY Vc7HevcCalcPrivateVideoDecoderSize(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11_1DDIARG_CREATEVIDEODECODER *pCreate);
HRESULT APIENTRY Vc7HevcCreateVideoDecoder(
    D3D10DDI_HDEVICE hDevice, CONST D3D11_1DDIARG_CREATEVIDEODECODER *pCreate,
    D3D11_1DDI_HDECODE hDecode, D3D11_1DDI_HRTDECODE hRTDecode);
VOID APIENTRY Vc7HevcDestroyVideoDecoder(D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HDECODE hDecode);
HRESULT APIENTRY Vc7HevcVideoDecoderBeginFrame11_1(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HDECODE hDecode,
    CONST D3D11_1DDIARG_VIDEODECODERBEGINFRAME *pBegin);
HRESULT APIENTRY Vc7HevcVideoDecoderBeginFrame24Rs4(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HDECODE hDecode,
    CONST D3DWDDM2_4DDIARG_VIDEODECODERBEGINFRAME_RS4_0 *pBegin);
HRESULT APIENTRY Vc7HevcVideoDecoderBeginFrame24(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HDECODE hDecode,
    CONST D3DWDDM2_4DDIARG_VIDEODECODERBEGINFRAME *pBegin);
VOID APIENTRY Vc7HevcVideoDecoderEndFrame(D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HDECODE hDecode);
HRESULT APIENTRY Vc7HevcVideoDecoderSubmitBuffers(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HDECODE hDecode,
    UINT BufferCount, CONST D3D11_1DDI_VIDEO_DECODER_BUFFER_DESC *pBufs);
HRESULT APIENTRY Vc7HevcVideoDecoderSubmitBuffers1(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HDECODE hDecode,
    UINT BufferCount, CONST D3DWDDM2_0DDI_VIDEO_DECODER_BUFFER_DESC1 *pBufs);
HRESULT APIENTRY Vc7HevcVideoDecoderSubmitBuffers2(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HDECODE hDecode,
    UINT BufferCount, CONST D3DWDDM2_4DDI_VIDEO_DECODER_BUFFER_DESC *pBufs);

/* =========================================================================
 * DXGI Swapchain Presentation & Blt DDIs (vc7umd_dxgi.cpp)
 * ========================================================================= */

VOID Vc7UmdPopulateDxgiBaseFuncs(D3D10DDIARG_CREATEDEVICE *pCreateData);

#ifdef __cplusplus
}
#endif

#endif /* _VC7UMD11_H_ */
