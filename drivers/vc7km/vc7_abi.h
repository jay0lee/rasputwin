/*
 * RasPutWin - Frozen WDDM 2.7 Kernel/User ABI Contract (vc7_abi.h)
 *
 * Shared clean-room binary contract between:
 *   - vc7km.sys        (WDDM 2.7 KMD: Node 0 V3D 7.1.6 + M3.3 Node 1 HEVC)
 *   - vc7umd11.dll     (M2.3 D3D11 + M3.1/M3.3 D3D11VA UMD)
 *   - vc7vk64.dll      (M4 Vulkan 1.3 v3dv Windows WSI ICD)
 *   - vc7_m2_test.exe / vc7_d3d11_test.exe
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 */

#ifndef _VC7_ABI_H_
#define _VC7_ABI_H_

#ifdef _KERNEL_MODE
#include <ntddk.h>
#else
#include <windows.h>
#endif

#ifndef VC7_STATIC_ASSERT
#define VC7_STATIC_ASSERT(cond, msg) typedef char vc7_static_assert_##msg[(cond) ? 1 : -1]
#endif

#define VC7_UMD_INFO_MAGIC          0x49563756UL /* 'V7VI' */
#define VC7_UMD_INFO_VERSION_1      1UL
#define VC7_UMD_INFO_VERSION_2      2UL
#define VC7_UMD_INFO_VERSION        VC7_UMD_INFO_VERSION_1 /* v1 prefix magic; v2 fields checked via AbiMinor >= 2 */

#define VC7_ALLOC_PRIV_MAGIC        0x41563756UL /* 'V7VA' */
#define VC7_ALLOC_PRIV_VERSION_1    1UL          /* 56-byte M2.1 layout */
#define VC7_ALLOC_PRIV_VERSION_2    2UL          /* 96-byte M2.2..M4 layout */
#define VC7_ALLOC_PRIV_VERSION      VC7_ALLOC_PRIV_VERSION_2

#define VC7_CTX_PRIV_MAGIC          0x43563756UL /* 'V7VC' */
#define VC7_CTX_PRIV_VERSION        1UL

#define VC7_CMD_STREAM_MAGIC        0x53433756UL /* 'V7CS' */
#define VC7_CMD_STREAM_VERSION      1UL
#define VC7_CMD_MAX_PACKETS         96UL

/* 31-bit per-process GPU VA layout (2 GB total; top 32 MB reserved for KMD) */
#define VC7_GPU_VA_BITS             31UL
#define VC7_USER_GPU_VA_MIN         0x00010000ULL
#define VC7_USER_GPU_VA_LIMIT       0x7E000000ULL
#define VC7_KMD_GPU_VA_START        0x7E000000ULL
#define VC7_KMD_GPU_VA_END          0x7FFFF000ULL

/* WDDM Node & Engine Ordinal Assignments (M2 -> M4) */
#define VC7_NODE_V3D                0UL          /* V3D 7.1.6: BCL/RCL + CSD + TFU + Paging + GDI */
#define VC7_NODE_HEVC               1UL          /* M3.3: BRCM2716 Stateless 4Kp60 HEVC Decoder   */

#define VC7_ENGINE_MASK_V3D         (1UL << 0)
#define VC7_ENGINE_MASK_HEVC        (1UL << 1)

/* Mandatory 3-tier _CCA=0 allocation coherency policy */
typedef enum _VC7_ALLOC_TIER {
    Vc7TierWriteCombined  = 0,  /* Tier 1: CPU->GPU upload, command rings, UIF RTs/textures, Seg 1 primaries (MmWriteCombined + DSB) */
    Vc7TierNonCached      = 1,  /* Tier 2: Small uncached control/fence pages (MmNonCached) */
    Vc7TierCachedReadback = 2   /* Tier 3: CPU-readable staging/query readback buffers (MmCached + KMD DC CIVAC/IVAC) */
} VC7_ALLOC_TIER;

/* Surface memory tiling modes (superset of VC7_SCANOUT_LAYOUT & Mesa enum v3d_tiling_mode) */
#define VC7_TILING_RASTER           0UL  /* Linear pitch-aligned (HVS6 linear scanout, RCL raster store, Staging/Dynamic) */
#define VC7_TILING_LINEARTILE       1UL  /* Broadcom V3D sub-UIF linear tile (<= 4 utiles) */
#define VC7_TILING_UBLINEAR_1_COL   2UL  /* Broadcom V3D 1-column UB-linear */
#define VC7_TILING_UBLINEAR_2_COL   3UL  /* Broadcom V3D 2-column UB-linear */
#define VC7_TILING_UIF_NO_XOR       4UL  /* Broadcom V3D UIF without XOR */
#define VC7_TILING_UIF_XOR          5UL  /* Broadcom V3D UIF with XOR (standard >= 128px 2D/Cube/RT/DS) */
#define VC7_TILING_SAND128          128UL /* M3.3: Broadcom 128-byte column YUV420 8/10-bit (HEVC -> HVS6 zero-copy) */

/* Adapter capability flags in VC7_UMD_ADAPTER_INFO.FeatureFlags */
#define VC7_FEAT_V3D_71_TBDR        (1UL << 0)
#define VC7_FEAT_V3D_71_CSD         (1UL << 1)
#define VC7_FEAT_V3D_71_TFU         (1UL << 2)
#define VC7_FEAT_ABI_V2_SEAMS       (1UL << 3)
#define VC7_FEAT_HVS6_MPO_NV12_P010 (1UL << 4) /* Set in M3.2 when MPO3 DDIs activate */
#define VC7_FEAT_HEVC_NODE1         (1UL << 5) /* Set in M3.3 when Node 1 activates   */
#define VC7_FEAT_IFLIP_WSI          (1UL << 6) /* Set in M2.3/M4 for independent flip */

#define VC7_UMD_ADAPTER_INFO_V1_SIZE 72UL

typedef struct _VC7_UMD_ADAPTER_INFO {
    /* --- Frozen v1 prefix [0x00 .. 0x47] (72 bytes) --- */
    ULONG     Magic;             /* +0x00: VC7_UMD_INFO_MAGIC */
    ULONG     Version;           /* +0x04: 1 (preserved for M2.1 test compatibility) */
    ULONG     WddmMode;          /* +0x08: 0 = KMDOD, 1 = Full WDDM 2.7 */
    ULONG     HvsVersion;        /* +0x0C: 0x53 (C1) or 0x54 (D0) */
    ULONG     V3dHubIdent0;      /* +0x10 */
    ULONG     V3dHubIdent1;      /* +0x14 */
    ULONG     V3dHubIdent2;      /* +0x18 */
    ULONG     V3dHubIdent3;      /* +0x1C */
    ULONG     V3dCore0Ident0;    /* +0x20 */
    ULONG     V3dCore0Ident1;    /* +0x24 */
    ULONG     V3dCore0Ident2;    /* +0x28 */
    ULONG     V3dClockHz;        /* +0x2C */
    ULONG     CleReadaheadBytes; /* +0x30: 1024 on V3D 7.1.6 */
    ULONG     MaxTextureDim;     /* +0x34: 4096 on V3D 7.1.6 */
    ULONGLONG LocalVramBytes;    /* +0x38: Segment 1 contiguous 40-bit AXI carveout size */
    ULONGLONG UserGpuVaLimit;    /* +0x40: 0x7E000000 */

    /* --- Extended v2 seam block [0x48 .. 0x7F] (56 bytes -> 128 bytes total) --- */
    ULONG     AbiMinorVersion;   /* +0x48: 2 */
    ULONG     FeatureFlags;      /* +0x4C: VC7_FEAT_* */
    ULONG     ActiveNodeCount;   /* +0x50: 1 in M2.2-M2.3, 2 in M3.3+ */
    ULONG     DcacheLineBytes;   /* +0x54: 64 on Cortex-A76 */
    ULONG     HvsLbmBytes;       /* +0x58: HVS6 LBM budget capacity for M3 MPO */
    ULONG     HvsUbmBytes;       /* +0x5C: HVS6 UPM/UBM prefetch buffer bytes  */
    ULONG     OverflowPoolBytes; /* +0x60: 4 MB KMD pre-allocated INT_OUTOMEM pool */
    ULONG     DriverBuildNumber; /* +0x64: e.g. 0x00030100 for 0.3.1.0 (invalidates stale shader cache) */
    ULONGLONG SysApertureBytes;  /* +0x68: Segment 2 CommitLimit (1 GB) */
    ULONGLONG HevcCarveoutBytes; /* +0x70: Reserved 0 until M3.3 contiguous DPB pool */
    ULONGLONG ReservedTail;      /* +0x78: Must be 0 */
} VC7_UMD_ADAPTER_INFO, *PVC7_UMD_ADAPTER_INFO;

VC7_STATIC_ASSERT(sizeof(VC7_UMD_ADAPTER_INFO) == 128, umd_adapter_info_size);

/* Allocation flags in VC7_ALLOC_PRIV.Flags */
#define VC7_ALLOC_FLAG_PRIMARY          (1UL << 0)  /* Segment 1 HVS6 scanout primary (Linear) */
#define VC7_ALLOC_FLAG_RENDER_TARGET    (1UL << 1)
#define VC7_ALLOC_FLAG_CPU_READBACK     (1UL << 2)  /* Tier 3 MmCached */
#define VC7_ALLOC_FLAG_GDI_SURFACE      (1UL << 3)
#define VC7_ALLOC_FLAG_STANDARD_ALLOC   (1UL << 4)
#define VC7_ALLOC_FLAG_SHADOW           (1UL << 5)
#define VC7_ALLOC_FLAG_STAGING          (1UL << 6)
#define VC7_ALLOC_FLAG_DEPTH_STENCIL    (1UL << 7)  /* UIF D24S8 / D32F / D16 */
#define VC7_ALLOC_FLAG_SHADER_RESOURCE  (1UL << 8)  /* Sampled by V3D 7.1 TMU */
#define VC7_ALLOC_FLAG_SHARED           (1UL << 9)  /* Cross-process DXGI / Vulkan Win32 shared */
#define VC7_ALLOC_FLAG_CUBEMAP          (1UL << 10) /* ArraySize == 6 cube faces */
#define VC7_ALLOC_FLAG_VIDEO_MPO        (1UL << 11) /* M3: NV12 / P010 / SAND128 HVS6 overlay */
#define VC7_ALLOC_FLAG_CONTIGUOUS_40BIT (1UL << 12) /* M3.3: Physically contiguous 40-bit AXI for BRCM2716 HEVC */

#define VC7_ALLOC_PRIV_V1_SIZE          56UL

typedef struct _VC7_ALLOC_PRIV {
    /* --- Frozen v1 prefix [0x00 .. 0x37] (56 bytes) --- */
    ULONG     Magic;                   /* +0x00: VC7_ALLOC_PRIV_MAGIC */
    ULONG     Version;                 /* +0x04: 1 (56B) or 2 (96B) */
    ULONG     Tier;                    /* +0x08: VC7_ALLOC_TIER */
    ULONG     Flags;                   /* +0x0C: VC7_ALLOC_FLAG_* */
    ULONGLONG SizeBytes;               /* +0x10: Total padded byte size */
    ULONG     Width;                   /* +0x18: Base mip texel width */
    ULONG     Height;                  /* +0x1C: Base mip texel height */
    ULONG     PitchBytes;              /* +0x20: Level-0 row pitch (linear) or UIF stride */
    ULONG     Format;                  /* +0x24: D3DDDIFORMAT (for KMD DescribeAllocation) */
    ULONG     Layout;                  /* +0x28: VC7_SCANOUT_LAYOUT (0=Linear, 1=Uif, 2=Sand128) */
    ULONG     VidPnSourceId;           /* +0x2C */
    ULONG     Reserved;                /* +0x30 (preserves exact v1 field identifier) */
    ULONG     PadV1;                   /* +0x34: Completes exact 56-byte v1 footprint */

    /* --- Extended v2 cross-process & M3/M4 metadata [0x38 .. 0x5F] (40 bytes -> 96 bytes total) --- */
    USHORT    MipLevels;               /* +0x38: 1..13 */
    USHORT    ArraySize;               /* +0x3A: 1, or 6 for TextureCube, or N for 2DArray/DPB */
    ULONG     DxgiFormat;              /* +0x3C: Exact DXGI_FORMAT (preserves BC1..3, SRGB, FP16, P010, NV12) */
    ULONG     TilingMode;              /* +0x40: VC7_TILING_* (exact level-0 V3D tiling mode) */
    ULONG     UifPaddedHeightBlocks;   /* +0x44: Level-0 PaddedHeightUifBlocks for shared UIF RT/SRV */
    ULONG     LayerStrideBytes;        /* +0x48: 64B-aligned per-face/layer byte stride */
    ULONG     Plane1OffsetBytes;       /* +0x4C: M3 NV12/P010/SAND128 UV chroma byte offset */
    ULONG     Plane1PitchBytes;        /* +0x50: M3 UV pitch or SAND128 column stride */
    ULONG     ColorSpace;              /* +0x54: M3 DXGI_COLOR_SPACE_TYPE (BT.601/709/2020) */
    ULONGLONG ModifierCookie;          /* +0x58: M4 DRM/Vulkan format modifier / external memory validation cookie */
} VC7_ALLOC_PRIV, *PVC7_ALLOC_PRIV;

VC7_STATIC_ASSERT(sizeof(VC7_ALLOC_PRIV) == 96, alloc_priv_v2_size);

typedef struct _VC7_CONTEXT_PRIV {
    ULONG Magic;      /* VC7_CTX_PRIV_MAGIC */
    ULONG Version;    /* VC7_CTX_PRIV_VERSION */
    ULONG EngineMask; /* VC7_ENGINE_MASK_V3D (Node 0) or VC7_ENGINE_MASK_HEVC (Node 1) */
    ULONG Flags;      /* Bit 0 = VulkanContext, Bit 1 = VideoDecodeContext */
} VC7_CONTEXT_PRIV, *PVC7_CONTEXT_PRIV;

VC7_STATIC_ASSERT(sizeof(VC7_CONTEXT_PRIV) == 16, ctx_priv_size);

typedef enum _VC7_CMD_OPCODE {
    Vc7CmdNop          = 0,
    Vc7CmdTfuBlit      = 1,
    Vc7CmdFill32       = 2,
    Vc7CmdCsdDispatch  = 3,
    Vc7CmdClSubmit     = 4,
    Vc7CmdGdiOp        = 5,
    Vc7CmdTestHang     = 6,  /* Gated by AllowTdrFaultInject registry flag */
    Vc7CmdPagingCopy   = 7,  /* KMD-internal ONLY (rejected from user mode) */
    Vc7CmdPagingFill   = 8,  /* KMD-internal ONLY (rejected from user mode) */
    Vc7CmdSignalFence    = 9,  /* KMD-internal ONLY (rejected from user mode) */
    Vc7CmdTimestamp      = 10, /* M2.3/M4: Write 64-bit QPC GPU timestamp to validated 8B user GPU VA */
    Vc7CmdHevcDecode     = 11, /* HEVC-WP4: Node 1 BRCM2716 stateless HEVC frame decode */
    Vc7CmdHevcDetileBind = 12  /* HEVC-WP4: Node 0 KMD ContigSlice -> Segment 2 GPU VA PTE bind helper */
} VC7_CMD_OPCODE;

typedef enum _VC7_GDI_SUBOP {
    Vc7GdiBitBlt         = 1,
    Vc7GdiColorFill      = 2,
    Vc7GdiAlphaBlend     = 3,
    Vc7GdiStretchBlt     = 4,
    Vc7GdiTransparentBlt = 5,
    Vc7GdiClearTypeBlend = 6
} VC7_GDI_SUBOP;

#define VC7_CMD_FLAG_DST_CACHED   (1UL << 0) /* Pre-DMA DC CIVAC + Post-DMA DC IVAC on destination */
#define VC7_CMD_FLAG_SRC_CACHED   (1UL << 1) /* Pre-DMA DC CIVAC on source */
#define VC7_CMD_FLAG_TEST_OOM     (1UL << 2) /* Exercise INT_OUTOMEM binner overflow ring */

typedef struct _VC7_CMD_PACKET {
    ULONG Opcode;       /* +0x00: VC7_CMD_OPCODE */
    ULONG Flags;        /* +0x04: VC7_CMD_FLAG_* */
    ULONG SizeBytes;    /* +0x08: MUST equal sizeof(VC7_CMD_PACKET) == 96 */
    ULONG Reserved;     /* +0x0C: Must be 0 */

    union {
        struct {
            ULONGLONG SrcGpuVa;
            ULONGLONG DstGpuVa;
            ULONG     WidthPx;
            ULONG     HeightPx;
            ULONG     SrcPitchBytes;
            ULONG     DstPitchBytes;
            ULONG     IcfgFormat;       /* 0 = default RGBA8UI raster */
            ULONG     IocFormat;        /* 0 = default raster; supports UIF output */
            /* v2 tail extensions inside existing 80B union [offset +40..+79] */
            ULONGLONG SrcBytesOverride; /* 0 = SrcPitchBytes * HeightPx; >0 = exact UIF byte span */
            ULONGLONG DstBytesOverride; /* 0 = DstPitchBytes * HeightPx; >0 = exact UIF byte span */
            ULONG     Coef[4];          /* Optional TFU COEF0..3 for UIF / format parameters */
            ULONG     IuaOffset;        /* Optional UV plane offset for 2-plane TFU ops */
            ULONG     ReservedTfu;
        } TfuBlit;

        struct {
            ULONGLONG DstGpuVa;
            ULONGLONG ByteCount;
            ULONG     FillPattern;
            ULONG     Reserved0;
        } Fill32;

        struct {
            ULONG     Cfg[8];           /* V3D 7.1.6 CSD QUEUED_CFG0..7 */
            ULONGLONG OutputGpuVa;      /* Validated writable output buffer (0 if none) */
            ULONGLONG OutputBytes;
            ULONGLONG ShaderGpuVa;      /* Validated readable QPU code VA */
            ULONGLONG ShaderBytes;      /* Must include +8B V3D_QPU_PREFETCH_PAD */
            /* v2 tail extensions inside existing 80B union [offset +64..+79] */
            ULONGLONG InputGpuVa;       /* Optional Tier-3 cached input buffer (for VC7_CMD_FLAG_SRC_CACHED) */
            ULONGLONG InputBytes;
        } Csd;

        struct {
            ULONGLONG BclStartVa;       /* 0 if RCL-only */
            ULONGLONG BclEndVa;
            ULONGLONG RclStartVa;       /* 0 if BCL-only */
            ULONGLONG RclEndVa;
            ULONGLONG QmaVa;            /* Tile allocation memory VA */
            ULONG     QmsBytes;         /* Tile allocation memory byte size */
            ULONG     QtsVa;            /* Tile state data array (TSDA) 31-bit GPU VA */
            ULONGLONG TargetGpuVa;      /* Primary render target VA for validation & post-RCL DC IVAC */
            ULONGLONG TargetBytes;      /* Full padded RT byte span */
            /* v2 tail extensions inside existing 80B union [offset +64..+79] */
            ULONG     QtsBytes;         /* TSDA byte size (0 = legacy 4096B; >0 = validated writable span) */
            ULONG     ClExtraFlags;     /* Reserved 0 (M4 MRT / occlusion flags) */
            ULONGLONG AuxTargetGpuVa;   /* Optional secondary MRT / occlusion counter VA */
        } Cl;

        struct {
            ULONG     SubOp;
            ULONG     Rop;
            ULONGLONG SrcGpuVa;
            ULONGLONG DstGpuVa;
            ULONG     SrcPitch;
            ULONG     DstPitch;
            LONG      SrcLeft;
            LONG      SrcTop;
            LONG      SrcRight;
            LONG      SrcBottom;
            LONG      DstLeft;
            LONG      DstTop;
            LONG      DstRight;
            LONG      DstBottom;
            ULONG     Color;
            UCHAR     ConstAlpha;
            UCHAR     HasAlpha;
            USHORT    Flags;
        } Gdi;

        struct {
            ULONGLONG SrcGpuVa;
            ULONGLONG DstGpuVa;
            ULONGLONG ByteCount;
            ULONG     Direction;
            ULONG     Reserved0;
        } PagingCopy;

        struct {
            ULONGLONG MonitoredFenceGpuVa;
            ULONGLONG MonitoredFenceValue;
            ULONGLONG MonitoredFenceCpuVa;
        } SignalFence;

        struct {
            ULONGLONG DstGpuVa;         /* 8-byte aligned writable user GPU VA for QPC writeback */
            ULONGLONG FrequencyGpuVa;   /* Optional 8-byte aligned writable user GPU VA for QPC frequency (0 = skip) */
        } Timestamp;

        struct {
            ULONG     DurationMs;
            ULONG     Cookie;
        } TestHang;

        struct {
            ULONGLONG PicDescGpuVa;     /* +0x00: Validated GPU VA of VC7_HEVC_PIC_DESC */
            ULONGLONG BitstreamGpuVa;   /* +0x08: Validated GPU VA of slice NAL bitstream buffer */
            ULONG     BitstreamBytes;   /* +0x10: Total byte length of bitstream buffer */
            ULONG     PicDescBytes;     /* +0x14: Byte length of VC7_HEVC_PIC_DESC (header + slices) */
            ULONG     OutputAllocSlot;  /* +0x18: Process-scoped contiguous SAND128 DPB allocation slot */
            ULONG     OutputSubslice;   /* +0x1C: Subslice index (< Alloc->ArraySize) */
            ULONGLONG ReservedHevc[4];  /* +0x20..+0x3F: Must be 0 from user mode; ReservedHevc[3] is KMD-internal scratch for monotonic QueuedDecodeSeq */
        } HevcDecode;

        struct {
            ULONGLONG TargetGpuVa;      /* +0x00: 4KB-aligned user Segment 2 GPU VA window */
            ULONGLONG ByteLength;       /* +0x08: 4KB-aligned byte span to map */
            ULONG     SourceAllocSlot;  /* +0x10: Process-scoped contiguous SAND128 DPB allocation slot */
            ULONG     SourceSubslice;   /* +0x14: Subslice index (< Alloc->ArraySize) */
            ULONG     SourceByteOffset; /* +0x18: 4KB-aligned offset inside ContigSlice */
            ULONG     BindFlags;        /* +0x1C: VC7_HEVC_BIND_FLAG_* */
            ULONGLONG ReservedBind[4];  /* +0x20..+0x3F: Reserved 0 (total 64B <= 80B union) */
        } HevcDetileBind;

        ULONGLONG Raw[10];
    } u;
} VC7_CMD_PACKET, *PVC7_CMD_PACKET;

VC7_STATIC_ASSERT(sizeof(VC7_CMD_PACKET) == 96, cmd_packet_frozen_96b);

typedef struct _VC7_CMD_STREAM_HEADER {
    ULONG Magic;        /* VC7_CMD_STREAM_MAGIC */
    ULONG Version;      /* VC7_CMD_STREAM_VERSION */
    ULONG PacketCount;  /* <= VC7_CMD_MAX_PACKETS */
    ULONG TotalBytes;   /* sizeof(HEADER) + PacketCount * sizeof(VC7_CMD_PACKET) */
} VC7_CMD_STREAM_HEADER, *PVC7_CMD_STREAM_HEADER;

VC7_STATIC_ASSERT(sizeof(VC7_CMD_STREAM_HEADER) == 16, cmd_stream_hdr_16b);

#define VC7_DMA_PRIV_MAGIC          0x50443756UL /* 'V7DP' */
#define VC7_DMA_PRIV_FLAG_PAGING    (1UL << 0)
#define VC7_DMA_PRIV_FLAG_KERNEL    (1UL << 1)
#define VC7_DMA_PRIV_FLAG_FENCE     (1UL << 2)
#define VC7_DMA_PRIV_FLAG_GDI       (1UL << 3)

typedef struct _VC7_DMA_PRIV {
    ULONG     Magic;
    ULONG     Flags;
    ULONGLONG LastEndCpuVa;
} VC7_DMA_PRIV, *PVC7_DMA_PRIV;

/* =========================================================================
 * HEVC-WP4: Node 1 (BRCM2716) Picture & Slice Descriptor Contract
 * ========================================================================= */

#define VC7_HEVC_PIC_DESC_MAGIC                 0x50483756UL /* 'V7HP' */
#define VC7_HEVC_PIC_DESC_VERSION               1UL
#define VC7_HEVC_MAX_DPB_REFS                   16UL
#define VC7_HEVC_MAX_SLICES                     600UL
#define VC7_HEVC_MAX_TILE_COLS                  20UL
#define VC7_HEVC_MAX_TILE_ROWS                  22UL
#define VC7_HEVC_MAX_SLICE_REFS                 15UL

#define VC7_HEVC_BIND_FLAG_READONLY             (1UL << 0)
#define VC7_HEVC_BIND_FLAG_UNBIND               (1UL << 1)

/* Picture-level SPS/PPS flags in VC7_HEVC_PIC_DESC.PicFlags */
#define VC7_HEVC_PIC_FLAG_AMP_ENABLED               (1UL << 0)
#define VC7_HEVC_PIC_FLAG_PCM_ENABLED               (1UL << 1)
#define VC7_HEVC_PIC_FLAG_SCALING_LIST_ENABLED      (1UL << 2)
#define VC7_HEVC_PIC_FLAG_STRONG_INTRA_SMOOTHING    (1UL << 3)
#define VC7_HEVC_PIC_FLAG_CU_QP_DELTA_ENABLED       (1UL << 4)
#define VC7_HEVC_PIC_FLAG_TRANSQUANT_BYPASS_ENABLED (1UL << 5)
#define VC7_HEVC_PIC_FLAG_TRANSFORM_SKIP_ENABLED    (1UL << 6)
#define VC7_HEVC_PIC_FLAG_SIGN_DATA_HIDING_ENABLED  (1UL << 7)
#define VC7_HEVC_PIC_FLAG_CONSTRAINED_INTRA_PRED    (1UL << 8)
#define VC7_HEVC_PIC_FLAG_TILES_ENABLED             (1UL << 9)
#define VC7_HEVC_PIC_FLAG_ENTROPY_CODING_SYNC       (1UL << 10)
#define VC7_HEVC_PIC_FLAG_LOOP_FILTER_ACROSS_TILES  (1UL << 11)
#define VC7_HEVC_PIC_FLAG_IS_REFERENCE              (1UL << 12)
#define VC7_HEVC_PIC_FLAG_TEMPORAL_MVP_ENABLED      (1UL << 13)

/* Flags in VC7_HEVC_DPB_REF.Flags */
#define VC7_HEVC_REF_FLAG_VALID                 (1UL << 0)
#define VC7_HEVC_REF_FLAG_LONG_TERM             (1UL << 1)

typedef struct _VC7_HEVC_DPB_REF {
    ULONG     AllocSlot;    /* Process-scoped contiguous SAND128 DPB allocation slot */
    ULONG     Subslice;     /* Array slice index (< Alloc->ArraySize) */
    LONG      Poc;          /* 32-bit signed PicOrderCntVal */
    ULONG     Flags;        /* VC7_HEVC_REF_FLAG_* */
} VC7_HEVC_DPB_REF, *PVC7_HEVC_DPB_REF;

typedef struct _VC7_HEVC_SCALING_MATRIX {
    UCHAR     ScalingList4x4[6][16];    /* Raster order */
    UCHAR     ScalingList8x8[6][64];    /* Raster order */
    UCHAR     ScalingList16x16[6][64];  /* 8x8 raster base (expanded 2x2 by KMD) */
    UCHAR     ScalingList32x32[2][64];  /* 8x8 raster base [0]=IntraY, [1]=InterY (expanded 4x4) */
    UCHAR     ScalingListDc16x16[6];
    UCHAR     ScalingListDc32x32[2];
} VC7_HEVC_SCALING_MATRIX, *PVC7_HEVC_SCALING_MATRIX;

typedef struct _VC7_HEVC_WP_ENTRY {
    SHORT     LumaWeight;
    SHORT     LumaOffset;
    SHORT     CbWeight;
    SHORT     CbOffset;
    SHORT     CrWeight;
    SHORT     CrOffset;
    UCHAR     LumaPresent;
    UCHAR     ChromaPresent;
    UCHAR     Reserved[2];
} VC7_HEVC_WP_ENTRY, *PVC7_HEVC_WP_ENTRY;

/* Per-slice flags in VC7_HEVC_SLICE_DESC.Flags */
#define VC7_HEVC_SLICE_FLAG_DEPENDENT           (1UL << 0)
#define VC7_HEVC_SLICE_FLAG_SAO_LUMA            (1UL << 1)
#define VC7_HEVC_SLICE_FLAG_SAO_CHROMA          (1UL << 2)
#define VC7_HEVC_SLICE_FLAG_CABAC_INIT          (1UL << 3)
#define VC7_HEVC_SLICE_FLAG_COLLOCATED_FROM_L0  (1UL << 4)
#define VC7_HEVC_SLICE_FLAG_DEBLOCK_DISABLED    (1UL << 5)
#define VC7_HEVC_SLICE_FLAG_LOOP_ACROSS_SLICES  (1UL << 6)
#define VC7_HEVC_SLICE_FLAG_MVD_L1_ZERO         (1UL << 7)
#define VC7_HEVC_SLICE_FLAG_WEIGHTED_PRED       (1UL << 8)

typedef struct _VC7_HEVC_SLICE_DESC {
    ULONG     BitstreamOffset;     /* Byte offset in BitstreamGpuVa to 2-byte NAL header (no start code) */
    ULONG     BitstreamLength;     /* Byte length of slice NAL payload */
    ULONG     CabacByteOffset;     /* Byte offset from BitstreamOffset to byte-aligned CABAC start */
    ULONG     SliceSegmentAddr;    /* slice_segment_address (CTB raster index) */
    ULONG     Flags;               /* VC7_HEVC_SLICE_FLAG_* */
    UCHAR     SliceType;           /* 0 = B, 1 = P, 2 = I */
    UCHAR     NumRefIdxL0Active;   /* 0..15 */
    UCHAR     NumRefIdxL1Active;   /* 0..15 */
    UCHAR     MaxNumMergeCand;     /* 0 (I) or 1..5 (P/B) */
    CHAR      SliceQpY;            /* Unclamped/clamped SliceQpY (without QpBdOffsetY) */
    CHAR      SliceCbQpOffset;     /* -12..+12 */
    CHAR      SliceCrQpOffset;     /* -12..+12 */
    CHAR      TcOffsetDiv2;        /* -6..+6 */
    CHAR      BetaOffsetDiv2;      /* -6..+6 */
    UCHAR     LumaLog2WeightDenom; /* 0..7 */
    UCHAR     ChromaLog2WeightDenom; /* 0..7 */
    UCHAR     Reserved0;
    UCHAR     RefIdxL0[VC7_HEVC_MAX_SLICE_REFS]; /* DPB slot index 0..15 */
    UCHAR     RefIdxL1[VC7_HEVC_MAX_SLICE_REFS]; /* DPB slot index 0..15 */
    USHORT    Reserved1;
    VC7_HEVC_WP_ENTRY WpL0[VC7_HEVC_MAX_SLICE_REFS];
    VC7_HEVC_WP_ENTRY WpL1[VC7_HEVC_MAX_SLICE_REFS];
} VC7_HEVC_SLICE_DESC, *PVC7_HEVC_SLICE_DESC;

typedef struct _VC7_HEVC_PIC_DESC {
    ULONG     Magic;                   /* VC7_HEVC_PIC_DESC_MAGIC ('V7HP') */
    ULONG     Version;                 /* VC7_HEVC_PIC_DESC_VERSION (1) */
    ULONG     TotalBytes;              /* sizeof(VC7_HEVC_PIC_DESC) + (SliceCount - 1) * sizeof(VC7_HEVC_SLICE_DESC) */
    ULONG     PicFlags;                /* VC7_HEVC_PIC_FLAG_* */

    ULONG     PicWidth;                /* Pixels (16..4096, even) */
    ULONG     PicHeight;               /* Pixels (16..4096, even) */
    UCHAR     Log2MinLumaCbSize;       /* 3..6 */
    UCHAR     Log2MaxLumaCbSize;       /* 4..6 (CTB size = 16, 32, or 64) */
    UCHAR     Log2MinLumaTbSize;       /* 2..5 */
    UCHAR     Log2MaxLumaTbSize;       /* 2..5 */
    UCHAR     BitDepthLuma;            /* 8 or 10 */
    UCHAR     BitDepthChroma;          /* 8 or 10 */
    UCHAR     MaxTransformHierarchyDepthIntra; /* 0..4 */
    UCHAR     MaxTransformHierarchyDepthInter; /* 0..4 */
    UCHAR     PcmBitDepthLuma;         /* 8 or 10 */
    UCHAR     PcmBitDepthChroma;       /* 8 or 10 */
    UCHAR     Log2MinPcmCbSize;        /* 3..5 */
    UCHAR     Log2MaxPcmCbSize;        /* 3..5 */
    UCHAR     Log2MinCuQpDeltaSize;    /* 3..6 */
    CHAR      PpsCbQpOffset;           /* -12..+12 */
    CHAR      PpsCrQpOffset;           /* -12..+12 */
    UCHAR     NumTileColumns;          /* 1..20 */
    UCHAR     NumTileRows;             /* 1..22 */
    UCHAR     CollocatedRefDpbIdx;     /* 0..15, or 0xFF if none */
    USHORT    Reserved0;
    LONG      CurrPoc;                 /* 32-bit signed PicOrderCntVal */
    ULONG     SliceCount;              /* 1..VC7_HEVC_MAX_SLICES */

    USHORT    TileColWidthCtb[VC7_HEVC_MAX_TILE_COLS];
    USHORT    TileRowHeightCtb[VC7_HEVC_MAX_TILE_ROWS];

    VC7_HEVC_DPB_REF DpbRefs[VC7_HEVC_MAX_DPB_REFS];
    VC7_HEVC_SCALING_MATRIX ScalingMatrix;

    VC7_HEVC_SLICE_DESC Slices[1];     /* Variable-length: SliceCount entries */
} VC7_HEVC_PIC_DESC, *PVC7_HEVC_PIC_DESC;

#endif /* _VC7_ABI_H_ */
