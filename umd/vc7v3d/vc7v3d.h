/*
 * RasPutWin - Shared V3D 7.1.6 (ver=71) Shader Compiler & TBDR/CSD Core (vc7v3d.h)
 *
 * Clean C ABI consumed by vc7_m2_test.exe (M2.2), vc7umd11.dll (M2.3/M3), and vc7vk64.dll (M4).
 * Uses permissive MIT-licensed dxbc-spirv + Mesa 26.3.2 (NIR + SPIR-V->NIR + Broadcom V3D 7.1).
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: MIT
 */

#ifndef _VC7V3D_H_
#define _VC7V3D_H_

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Forward declaration of KMD adapter info from drivers/vc7km/vc7_drm_cmd.h */
struct _VC7_UMD_ADAPTER_INFO;
struct _VC7_CMD_PACKET;

typedef struct _VC7_V3D_COMPILER VC7_V3D_COMPILER, *PVC7_V3D_COMPILER;

/* Deterministic SPIR-V descriptor binding spaces (Set 0) produced by our dxbc-spirv mapper */
#define VC7_BIND_CBV_BASE       0u   /* 0..15   (16 constant buffers per stage) */
#define VC7_BIND_SRV_BASE       16u  /* 16..47  (32 textures/SRVs per stage)    */
#define VC7_BIND_SAMPLER_BASE   48u  /* 48..63  (16 samplers per stage)         */
#define VC7_BIND_UAV_BASE       64u  /* 64..79  (16 UAVs/SSBOs per stage)       */
#define VC7_MAX_CBVS            16u
#define VC7_MAX_SRVS            32u
#define VC7_MAX_SAMPLERS        16u
#define VC7_MAX_UAVS            16u
#define VC7_MAX_SSBOS           (VC7_MAX_UAVS + VC7_MAX_SRVS)
#define VC7_SSBO_SRV_FLAG       0x80u
#define VC7_MAX_VERTEX_ATTRIBS  16u
#define VC7_MAX_RENDER_TARGETS  8u
#define VC7_MAX_MIP_LEVELS      13u  /* up to 4096x4096 */

typedef enum _VC7_PIXEL_FORMAT {
    VC7_FMT_UNKNOWN = 0,
    VC7_FMT_B8G8R8A8_UNORM = 1,
    VC7_FMT_B8G8R8A8_SRGB  = 2,
    VC7_FMT_R8G8B8A8_UNORM = 3,
    VC7_FMT_R8G8B8A8_SRGB  = 4,
    VC7_FMT_B8G8R8X8_UNORM = 5,
    VC7_FMT_R10G10B10A2_UNORM = 6,
    VC7_FMT_R16G16B16A16_FLOAT = 7,
    VC7_FMT_R8_UNORM = 8,
    VC7_FMT_R8G8_UNORM = 9,
    VC7_FMT_R32_FLOAT = 10,
    VC7_FMT_D24_UNORM_S8_UINT = 11,
    VC7_FMT_D32_FLOAT = 12,
    VC7_FMT_D16_UNORM = 13,
    VC7_FMT_R16_FLOAT = 14,
    VC7_FMT_R32G32B32A32_FLOAT = 15,
    VC7_FMT_R32G32_FLOAT = 16,
    VC7_FMT_R32_UINT = 17,
    VC7_FMT_A8_UNORM = 18,
    /* FL 10_0 integer, snorm, half-float & packed formats */
    VC7_FMT_R32_SINT = 19,
    VC7_FMT_R32G32_UINT = 20,
    VC7_FMT_R32G32_SINT = 21,
    VC7_FMT_R32G32B32A32_UINT = 22,
    VC7_FMT_R32G32B32A32_SINT = 23,
    VC7_FMT_R16G16B16A16_UINT = 24,
    VC7_FMT_R16G16B16A16_SINT = 25,
    VC7_FMT_R16G16B16A16_UNORM = 26,
    VC7_FMT_R16G16B16A16_SNORM = 27,
    VC7_FMT_R16G16_FLOAT = 28,
    VC7_FMT_R16G16_UNORM = 29,
    VC7_FMT_R16G16_SNORM = 30,
    VC7_FMT_R16G16_UINT = 31,
    VC7_FMT_R16G16_SINT = 32,
    VC7_FMT_R16_UNORM = 33,
    VC7_FMT_R16_SNORM = 34,
    VC7_FMT_R16_UINT = 35,
    VC7_FMT_R16_SINT = 36,
    VC7_FMT_R8G8B8A8_SNORM = 37,
    VC7_FMT_R8G8B8A8_UINT = 38,
    VC7_FMT_R8G8B8A8_SINT = 39,
    VC7_FMT_R8G8_SNORM = 40,
    VC7_FMT_R8G8_UINT = 41,
    VC7_FMT_R8G8_SINT = 42,
    VC7_FMT_R8_SNORM = 43,
    VC7_FMT_R8_UINT = 44,
    VC7_FMT_R8_SINT = 45,
    VC7_FMT_R11G11B10_FLOAT = 46,
    VC7_FMT_R10G10B10A2_UINT = 47,
    VC7_FMT_R9G9B9E5_SHAREDEXP = 48,
    VC7_FMT_B5G6R5_UNORM = 49,
    VC7_FMT_B5G5R5A1_UNORM = 50,
    /* FL 10_1 / ANGLE ES 3.0 packed & separate-stencil formats */
    VC7_FMT_B4G4R4A4_UNORM = 51,
    VC7_FMT_D32_FLOAT_S8X24_UINT = 52
} VC7_PIXEL_FORMAT;

typedef enum _VC7_VERTEX_FORMAT {
    VC7_VFMT_R32_FLOAT = 0,
    VC7_VFMT_R32G32_FLOAT = 1,
    VC7_VFMT_R32G32B32_FLOAT = 2,
    VC7_VFMT_R32G32B32A32_FLOAT = 3,
    VC7_VFMT_R8G8B8A8_UNORM = 4,
    VC7_VFMT_B8G8R8A8_UNORM = 5,
    VC7_VFMT_R8G8B8A8_UINT = 6,
    VC7_VFMT_R16G16_FLOAT = 7,
    VC7_VFMT_R16G16B16A16_FLOAT = 8,
    VC7_VFMT_R16G16_UNORM = 9,
    VC7_VFMT_R16G16B16A16_UNORM = 10,
    VC7_VFMT_R16G16_SNORM = 11,
    VC7_VFMT_R16G16B16A16_SNORM = 12,
    VC7_VFMT_R32_UINT = 13,
    VC7_VFMT_R32_SINT = 14,
    /* FL 10_0 / WebGL expanded vertex attribute formats */
    VC7_VFMT_R8_UNORM = 15,
    VC7_VFMT_R8_SNORM = 16,
    VC7_VFMT_R8_UINT = 17,
    VC7_VFMT_R8_SINT = 18,
    VC7_VFMT_R8G8_UNORM = 19,
    VC7_VFMT_R8G8_SNORM = 20,
    VC7_VFMT_R8G8_UINT = 21,
    VC7_VFMT_R8G8_SINT = 22,
    VC7_VFMT_R8G8B8A8_SNORM = 23,
    VC7_VFMT_R8G8B8A8_SINT = 24,
    VC7_VFMT_R16_FLOAT = 25,
    VC7_VFMT_R16_UNORM = 26,
    VC7_VFMT_R16_SNORM = 27,
    VC7_VFMT_R16_UINT = 28,
    VC7_VFMT_R16_SINT = 29,
    VC7_VFMT_R16G16_UINT = 30,
    VC7_VFMT_R16G16_SINT = 31,
    VC7_VFMT_R16G16B16A16_UINT = 32,
    VC7_VFMT_R16G16B16A16_SINT = 33,
    VC7_VFMT_R32G32_UINT = 34,
    VC7_VFMT_R32G32_SINT = 35,
    VC7_VFMT_R32G32B32_UINT = 36,
    VC7_VFMT_R32G32B32_SINT = 37,
    VC7_VFMT_R32G32B32A32_UINT = 38,
    VC7_VFMT_R32G32B32A32_SINT = 39,
    VC7_VFMT_R10G10B10A2_UNORM = 40,
    VC7_VFMT_R10G10B10A2_UINT  = 41
} VC7_VERTEX_FORMAT;

typedef enum _VC7_COMPARE_FUNC {
    VC7_CMP_NEVER = 0,
    VC7_CMP_LESS = 1,
    VC7_CMP_EQUAL = 2,
    VC7_CMP_LEQUAL = 3,
    VC7_CMP_GREATER = 4,
    VC7_CMP_NOTEQUAL = 5,
    VC7_CMP_GEQUAL = 6,
    VC7_CMP_ALWAYS = 7
} VC7_COMPARE_FUNC;

typedef enum _VC7_STENCIL_OP {
    VC7_SOP_ZERO     = 0,
    VC7_SOP_KEEP     = 1,
    VC7_SOP_REPLACE  = 2,
    VC7_SOP_INCR_SAT = 3,
    VC7_SOP_DECR_SAT = 4,
    VC7_SOP_INVERT   = 5,
    VC7_SOP_INCR     = 6,
    VC7_SOP_DECR     = 7
} VC7_STENCIL_OP;

typedef enum _VC7_BLEND_FACTOR {
    VC7_BF_ZERO = 0,
    VC7_BF_ONE = 1,
    VC7_BF_SRC_COLOR = 2,
    VC7_BF_INV_SRC_COLOR = 3,
    VC7_BF_DST_COLOR = 4,
    VC7_BF_INV_DST_COLOR = 5,
    VC7_BF_SRC_ALPHA = 6,
    VC7_BF_INV_SRC_ALPHA = 7,
    VC7_BF_DST_ALPHA = 8,
    VC7_BF_INV_DST_ALPHA = 9,
    VC7_BF_CONST_COLOR = 10,
    VC7_BF_INV_CONST_COLOR = 11,
    VC7_BF_CONST_ALPHA = 12,
    VC7_BF_INV_CONST_ALPHA = 13,
    VC7_BF_SRC_ALPHA_SAT = 14,
    VC7_BF_SRC1_COLOR = 15,
    VC7_BF_INV_SRC1_COLOR = 16,
    VC7_BF_SRC1_ALPHA = 17,
    VC7_BF_INV_SRC1_ALPHA = 18
} VC7_BLEND_FACTOR;

typedef enum _VC7_BLEND_OP {
    VC7_BOP_ADD = 0,
    VC7_BOP_SUB = 1,
    VC7_BOP_REV_SUB = 2,
    VC7_BOP_MIN = 3,
    VC7_BOP_MAX = 4
} VC7_BLEND_OP;

typedef enum _VC7_CULL_MODE {
    VC7_CULL_NONE = 0,
    VC7_CULL_FRONT = 1,
    VC7_CULL_BACK = 2
} VC7_CULL_MODE;

typedef enum _VC7_PRIM_TOPOLOGY {
    VC7_PRIM_POINTS = 0,
    VC7_PRIM_LINES = 1,
    VC7_PRIM_LINE_STRIP = 3,
    VC7_PRIM_TRIANGLES = 4,
    VC7_PRIM_TRIANGLE_STRIP = 5,
    VC7_PRIM_TRIANGLE_FAN = 6,
    VC7_PRIM_LINES_ADJ = 10,
    VC7_PRIM_LINE_STRIP_ADJ = 11,
    VC7_PRIM_TRIANGLES_ADJ = 12,
    VC7_PRIM_TRIANGLE_STRIP_ADJ = 13
} VC7_PRIM_TOPOLOGY;

typedef enum _VC7_WRAP_MODE {
    VC7_WRAP_REPEAT = 0,
    VC7_WRAP_CLAMP = 1,
    VC7_WRAP_MIRROR = 2,
    VC7_WRAP_BORDER = 3,
    VC7_WRAP_MIRROR_ONCE = 4
} VC7_WRAP_MODE;

typedef enum _VC7_BC_FORMAT {
    VC7_BC1_UNORM = 1,
    VC7_BC2_UNORM = 2,
    VC7_BC3_UNORM = 3
} VC7_BC_FORMAT;

/* Unwrapped D3D11 UMD DDI signature entry (mirrors D3D11_1DDIARG_SIGNATURE_ENTRY) */
typedef struct _VC7_D3D11_SIG_ENTRY {
    uint32_t SystemValue;      /* D3D10_SB_NAME (0=UNDEFINED, 1=POSITION, 6=VERTEX_ID, 8=INSTANCE_ID, etc.) */
    uint32_t Register;
    uint8_t  Mask;
    uint8_t  RegisterComponentType; /* 1=UINT, 2=SINT, 3=FLOAT */
    uint8_t  MinPrecision;
    uint8_t  Reserved;
} VC7_D3D11_SIG_ENTRY;

/* Single compiled QPU shader stage (self-contained, serializable) */
typedef struct _VC7_QPU_BINARY {
    uint64_t *Code;
    uint32_t  CodeBytes;          /* Byte length of QPU instructions (caller pads +8B V3D_QPU_PREFETCH_PAD on GPU) */
    uint32_t  UniformCount;
    uint32_t *UniformContents;    /* enum quniform_contents[] */
    uint32_t *UniformData;        /* uint32_t[] */

    /* Common v3d_prog_data fields */
    uint8_t   Threads;
    bool      SingleSeg;
    bool      TmuDirtyRcl;
    uint32_t  SpillSize;

    /* VS/CS/GS-specific metadata */
    uint32_t  VpmInputSize;
    uint32_t  VpmOutputSize;
    uint8_t   VattrSizes[VC7_MAX_VERTEX_ATTRIBS];
    bool      UsesVid;
    bool      UsesIid;
    bool      UsesBiid;
    bool      WritesPsiz;
    uint8_t   GsOutPrimType;
    uint8_t   GsNumInvocations;
    bool      GsUsesPid;

    /* FS-specific metadata */
    uint8_t   FsNumInputs;
    bool      FsWritesZ;
    bool      FsDisableEz;
    bool      FsUsesCenterW;
    bool      FsUsesImplicitPointLine;
    bool      FsLockScoreboardOnFirstThrsw;
    bool      FsUsesPid;
    bool      FsSoftwareBlend;
    uint32_t  FsFlatShadeFlags[4];
    uint32_t  FsNoperspectiveFlags[4];
    uint32_t  FsCentroidFlags[4];

    /* Compute-specific metadata */
    uint16_t  CsLocalSize[3];
    uint32_t  CsSharedSize;
    bool      CsCanUseSupergroups;

    /* Resource binding maps (NIR index -> D3D/SPIR-V slot) */
    uint8_t   UboSlotMap[VC7_MAX_CBVS];
    uint8_t   UboCount;
    uint8_t   TexSlotMap[VC7_MAX_SRVS];
    uint8_t   TexCount;
    uint8_t   SampSlotMap[VC7_MAX_SAMPLERS];
    uint8_t   SampCount;
    uint8_t   SsboSlotMap[VC7_MAX_SSBOS];
    uint8_t   SsboCount;
    uint8_t   ImgSlotMap[VC7_MAX_UAVS];
    uint8_t   ImgCount;
} VC7_QPU_BINARY;

typedef struct _VC7_COMPILED_GRAPHICS {
    VC7_QPU_BINARY Coord;   /* Coordinate shader (BCL binning) */
    VC7_QPU_BINARY Vs;      /* Vertex shader (RCL rendering) */
    VC7_QPU_BINARY Fs;      /* Fragment shader (RCL rendering) */
    bool           HasGs;
    VC7_QPU_BINARY GsBin;   /* Geometry shader (BCL binning) */
    VC7_QPU_BINARY Gs;      /* Geometry shader (RCL rendering) */
    /* Precomputed VPM config for V3D 7.1 */
    uint32_t VpmBinAs, VpmBinVc, VpmBinVe;
    uint32_t VpmVsAs,  VpmVsVc,  VpmVsVe;
    uint32_t VpmBinGsWidth, VpmBinGd, VpmBinGv;
    uint32_t VpmGsWidth,    VpmGd,    VpmGv;
} VC7_COMPILED_GRAPHICS;

typedef struct _VC7_COMPILED_COMPUTE {
    VC7_QPU_BINARY Cs;
} VC7_COMPILED_COMPUTE;

typedef struct _VC7_FS_COMPILE_KEY {
    uint8_t          CbufMask;        /* Bitmask of bound RTs (bit 0 = RT0..bit 7 = RT7) */
    uint8_t          SwapColorRbMask; /* Bitmask of BGRA RTs needing R<->B swap */
    uint8_t          F32ColorRbMask;  /* Bitmask of 32-bit float / pure-int / 16-bit norm RTs */
    uint8_t          Norm16Mask;      /* Bitmask of 16-bit unorm/snorm RTs */
    uint8_t          SnormMask;       /* Bitmask of 8/16-bit snorm RTs */
    uint8_t          AlphaOnlyMask;   /* Bitmask of A8_UNORM RTs routing FS .a -> TLB .r */
    uint8_t          Pad0[2];         /* Explicit zeroed padding (no uninitialized hash bytes) */
    uint32_t         VaSwapRbMask;    /* Vertex attribute BGRA R<->B swap mask */
    uint32_t         SamplerIs32b;    /* Bitmask of 32-bit return samplers (default 0xFFFFFFFF) */
    bool             IsPoints;
    bool             IsLines;
    bool             ClampColor;
    bool             Msaa;                  /* 4x MSAA tile buffer active */
    bool             SampleAlphaToCoverage; /* Blend state AlphaToCoverageEnable */
    bool             HasGs;                 /* Geometry shader stage active */
    bool             SoftwareBlend;         /* QPU tile-buffer dual-source blend active on RT0 */
    uint8_t          Pad1;                  /* Explicit zeroed padding (no uninitialized hash bytes) */
    VC7_PIXEL_FORMAT Rt0Format;
    VC7_BLEND_OP     BlendColorOp;
    VC7_BLEND_FACTOR BlendSrcColor;
    VC7_BLEND_FACTOR BlendDstColor;
    VC7_BLEND_OP     BlendAlphaOp;
    VC7_BLEND_FACTOR BlendSrcAlpha;
    VC7_BLEND_FACTOR BlendDstAlpha;
    uint8_t          ImageFormats[VC7_MAX_UAVS]; /* VC7_PIXEL_FORMAT per UAV slot u0..u15 (0 when unused) */
} VC7_FS_COMPILE_KEY;

typedef char _vc7_assert_fs_compile_key_size[(sizeof(VC7_FS_COMPILE_KEY) == 68) ? 1 : -1];

typedef struct _VC7_CS_COMPILE_KEY {
    uint8_t ImageFormats[VC7_MAX_UAVS]; /* VC7_PIXEL_FORMAT per UAV slot u0..u15 (0 when unused) */
} VC7_CS_COMPILE_KEY;

/* Image slice layout (exact Broadcom UIF / LT / UBLINEAR / RASTER geometry) */
typedef struct _VC7_IMAGE_SLICE {
    uint32_t Offset;
    uint32_t Stride;
    uint32_t PaddedHeight;
    uint32_t PaddedHeightUifBlocks;
    uint32_t Tiling; /* enum v3d_tiling_mode: 0=RASTER, 1=LT, 2=UB1, 3=UB2, 4=UIF_NO_XOR, 5=UIF_XOR */
    uint32_t UbPad;
    uint32_t SizeBytes;
} VC7_IMAGE_SLICE;

typedef struct _VC7_IMAGE_LAYOUT {
    uint32_t         Width;
    uint32_t         Height;
    uint32_t         Depth;
    uint32_t         MipLevels;
    uint32_t         ArraySize;
    bool             IsCube;
    bool             Is3D;
    uint32_t         SampleCount; /* 1 or 4 (0 treated as 1) */
    uint32_t         LayerStrideBytes;
    uint32_t         Cpp;
    VC7_PIXEL_FORMAT Format;
    bool             Tiled;
    uint32_t         TotalBytes;
    VC7_IMAGE_SLICE  Slices[VC7_MAX_MIP_LEVELS];
} VC7_IMAGE_LAYOUT;

/* GPU dynamic linear sub-allocator (caller provides WC buffer + base GPU VA) */
typedef struct _VC7_GPU_ARENA {
    uint8_t  *CpuBase;
    uint32_t  GpuVaBase;
    uint32_t  Capacity;
    uint32_t  Offset;
} VC7_GPU_ARENA;

/* Render target & depth/stencil attachment descriptors for a TBDR pass */
typedef struct _VC7_RT_DESC {
    uint32_t         GpuVa;
    uint32_t         Width;
    uint32_t         Height;
    uint32_t         StrideBytes;      /* Row pitch for RASTER, or PaddedHeightUifBlocks for UIF */
    uint32_t         PaddedHeightUifBlocks;
    uint32_t         Tiling;           /* 0 = RASTER, 4 = UIF_NO_XOR, 5 = UIF_XOR */
    VC7_PIXEL_FORMAT Format;
    uint32_t         SampleCount;      /* 0/1 = 1x, 4 = 4x MSAA */
    bool             LoadExisting;     /* false = clear, true = load from memory */
    bool             StoreResult;      /* true = store tile buffer to memory */
    uint32_t         ClearColorRgba;   /* Packed RGBA8 / raw clear word */
    float            ClearColorFloat[4];
    bool             UseRawClearWords; /* true = use ClearColorWords[0..3] for 32/64/128-bpp TLB clear */
    uint32_t         ClearColorWords[4];
} VC7_RT_DESC;

typedef struct _VC7_DS_DESC {
    bool             Enabled;
    uint32_t         GpuVa;
    uint32_t         PaddedHeightUifBlocks;
    uint32_t         Tiling;           /* 4 = UIF_NO_XOR or 5 = UIF_XOR (or 0 for internal-only) */
    VC7_PIXEL_FORMAT Format;           /* D24S8 / D32F / D16 / D32FS8 */
    uint32_t         SampleCount;      /* 0/1 = 1x, 4 = 4x MSAA */
    bool             LoadExisting;
    bool             StoreResult;
    float            ClearDepth;
    uint8_t          ClearStencil;
    bool             SeparateClearFlags;  /* true = LoadExisting controls Z, LoadStencilExisting controls S */
    bool             LoadStencilExisting;
    bool             HasSeparateStencil;  /* true for D32_FLOAT_S8X24_UINT separate S8 UIF BO */
    uint32_t         StencilGpuVa;
    uint32_t         StencilTiling;
    uint32_t         StencilPaddedHeightUifBlocks;
} VC7_DS_DESC;

typedef struct _VC7_VIEWPORT {
    float TopLeftX;
    float TopLeftY;
    float Width;
    float Height;
    float MinDepth;
    float MaxDepth;
    bool  FlipYForD3d; /* true: D3D11 clip +Y up -> screen +Y down (negates half-height) */
} VC7_VIEWPORT;

typedef struct _VC7_SCISSOR {
    uint32_t Left;
    uint32_t Top;
    uint32_t Right;
    uint32_t Bottom;
} VC7_SCISSOR;

typedef struct _VC7_VERTEX_ATTR {
    uint32_t          Location;
    uint32_t          BufferGpuVa;
    uint32_t          BufferSizeBytes;
    uint32_t          OffsetBytes;
    uint32_t          StrideBytes;
    uint32_t          InstanceDivisor; /* 0 = per-vertex, >0 = per-instance step */
    VC7_VERTEX_FORMAT Format;
} VC7_VERTEX_ATTR;

typedef struct _VC7_BLEND_STATE {
    bool             Enabled;
    VC7_BLEND_OP     ColorOp;
    VC7_BLEND_FACTOR SrcColor;
    VC7_BLEND_FACTOR DstColor;
    VC7_BLEND_OP     AlphaOp;
    VC7_BLEND_FACTOR SrcAlpha;
    VC7_BLEND_FACTOR DstAlpha;
    uint8_t          WriteMask; /* bit0=R, bit1=G, bit2=B, bit3=A (default 0xF) */
    bool             DisableColorWrites; /* true = disable R/G/B/A via COLOR_WRITE_MASKS */
    float            BlendFactor[4];
} VC7_BLEND_STATE;

typedef struct _VC7_RASTER_STATE {
    VC7_CULL_MODE CullMode;
    bool          FrontCounterClockwise;
    bool          DepthClipEnable;
    bool          Wireframe;
    bool          MultisampleEnable;
    float         DepthBias;
    float         SlopeScaledDepthBias;
    float         DepthBiasClamp;
} VC7_RASTER_STATE;

typedef struct _VC7_STENCIL_FACE_OP {
    VC7_STENCIL_OP   FailOp;
    VC7_STENCIL_OP   DepthFailOp;
    VC7_STENCIL_OP   PassOp;
    VC7_COMPARE_FUNC Func;
} VC7_STENCIL_FACE_OP;

typedef struct _VC7_DEPTH_STATE {
    bool                DepthTestEnable;
    bool                DepthWriteEnable;
    VC7_COMPARE_FUNC    DepthFunc;
    bool                StencilEnable;
    uint8_t             StencilReadMask;
    uint8_t             StencilWriteMask;
    uint8_t             StencilRef;
    VC7_STENCIL_FACE_OP Front;
    VC7_STENCIL_FACE_OP Back;
} VC7_DEPTH_STATE;

typedef struct _VC7_BOUND_TEXTURE {
    uint32_t StateGpuVa;     /* 32-byte aligned V3D71_TEXTURE_SHADER_STATE GPU VA */
    uint32_t Width;
    uint32_t Height;
    uint32_t Depth;
    uint32_t MipLevels;
    uint32_t SampleCount;    /* 0/1 = 1x, 4 = 4x MSAA */
} VC7_BOUND_TEXTURE;

typedef struct _VC7_BOUND_SAMPLER {
    uint32_t StateGpuVa;     /* 32-byte aligned V3D71_SAMPLER_STATE GPU VA */
} VC7_BOUND_SAMPLER;

typedef struct _VC7_RESOURCE_BINDINGS {
    uint32_t          DummyZeroGpuVa; /* 64 KB zeroed fallback BO for OOB static UBO offsets */
    uint32_t          UboGpuVa[VC7_MAX_CBVS];
    uint32_t          UboSize[VC7_MAX_CBVS];
    uint32_t          SsboGpuVa[VC7_MAX_UAVS];
    uint32_t          SsboSize[VC7_MAX_UAVS];
    uint32_t          SrvSsboGpuVa[VC7_MAX_SRVS];
    uint32_t          SrvSsboSize[VC7_MAX_SRVS];
    VC7_BOUND_TEXTURE Textures[VC7_MAX_SRVS];
    VC7_BOUND_SAMPLER Samplers[VC7_MAX_SAMPLERS];
    VC7_BOUND_TEXTURE Images[VC7_MAX_UAVS];
} VC7_RESOURCE_BINDINGS;

#define VC7_DRAW_DIRTY_CLIP       (1u << 0)
#define VC7_DRAW_DIRTY_VIEWPORT   (1u << 1)
#define VC7_DRAW_DIRTY_RASTER_DS  (1u << 2)
#define VC7_DRAW_DIRTY_BLEND      (1u << 3)
#define VC7_DRAW_DIRTY_SHADE_VCM  (1u << 4)
#define VC7_DRAW_DIRTY_ALL        0x0000001Fu

#define VC7_UNIF_CACHE_MAX_WORDS  64u

typedef struct _VC7_UNIF_STREAM_CACHE {
    bool                  Valid;
    const VC7_QPU_BINARY *Bin;
    uint32_t              GpuVa;
    uint32_t              Count;
    uint32_t              Words[VC7_UNIF_CACHE_MAX_WORDS];
} VC7_UNIF_STREAM_CACHE;

typedef struct _VC7_DRAW_CALL {
    const VC7_COMPILED_GRAPHICS *Program;
    uint32_t                     CoordCodeGpuVa;
    uint32_t                     VsCodeGpuVa;
    uint32_t                     FsCodeGpuVa;
    uint32_t                     GsBinCodeGpuVa;
    uint32_t                     GsCodeGpuVa;

    VC7_VIEWPORT                 Viewport;
    VC7_SCISSOR                  Scissor;
    VC7_RASTER_STATE             Raster;
    VC7_DEPTH_STATE              Depth;
    VC7_BLEND_STATE              Blend;
    VC7_BLEND_STATE              MrtBlends[VC7_MAX_RENDER_TARGETS];
    uint32_t                     MrtCount; /* 0 = single RT using Blend; 1..8 = use MrtBlends[0..MrtCount-1] */
    bool                         HasSampleMask;
    uint32_t                     SampleMask;

    VC7_VERTEX_ATTR              Attrs[VC7_MAX_VERTEX_ATTRIBS];
    uint32_t                     AttrCount;

    VC7_RESOURCE_BINDINGS        VsBindings;
    VC7_RESOURCE_BINDINGS        FsBindings;
    VC7_RESOURCE_BINDINGS        GsBindings;

    VC7_PRIM_TOPOLOGY            Topology;
    bool                         Indexed;
    bool                         Index32Bit;     /* false = uint16_t, true = uint32_t */
    uint32_t                     IndexBufferGpuVa;
    uint32_t                     IndexBufferSizeBytes;
    uint32_t                     IndexOrVertexCount;
    uint32_t                     StartIndexOrVertex;
    int32_t                      BaseVertex;
    uint32_t                     InstanceCount;  /* >= 1 */
    uint32_t                     StartInstance;
    bool                         PipelineClean;  /* Steps 1..6 unchanged since previous draw in Pass */
    bool                         AttrsClean;     /* Vertex attribute records unchanged since previous draw in Pass */
    uint32_t                     StateDirtyMask; /* 0 = check all VC7_DRAW_DIRTY_*; nonzero = granular subset */
} VC7_DRAW_CALL;

typedef struct _VC7_PASS_BUILDER {
    VC7_GPU_ARENA *Arena;
    VC7_RT_DESC    Rt;
    VC7_RT_DESC    Rts[VC7_MAX_RENDER_TARGETS];
    uint32_t       RtCount;
    VC7_DS_DESC    Ds;
    uint32_t       TileW;
    uint32_t       TileH;
    uint32_t       TilesX;
    uint32_t       TilesY;
    uint32_t       BclStartOff;
    uint32_t       BclPos;
    uint32_t       BclCap;
    uint8_t       *BclBuf;      /* Points inside Arena or scratch, finalized into Arena */
    bool           HasDraws;
    bool           Overflow;
    bool           Msaa4x;
    uint32_t       LastSampleMask;

    /* Per-pass BCL pipeline state deduplication cache (zeroed by Vc7V3dPassBeginMrt) */
    bool             HasClipWindow;
    uint8_t          LastClipWindow[12];
    bool             HasViewport;
    VC7_VIEWPORT     LastViewport;
    bool             HasCfgBits;
    uint8_t          LastCfgBits[8];
    bool             HasStencilCfg;
    uint8_t          LastStencilCfg[16];
    bool             HasDepthOffset;
    uint8_t          LastDepthOffset[12];
    bool             HasShadeFlags;
    uint32_t         LastFlatShadeFlags[4];
    uint32_t         LastNoperspFlags[4];
    uint32_t         LastCentroidFlags[4];
    bool             HasBlendState;
    uint32_t         LastBlendEnableMask;
    uint32_t         LastBlendRtCount;
    VC7_BLEND_STATE  LastMrtBlends[VC7_MAX_RENDER_TARGETS];
    float            LastBlendFactor[4];
    bool             HasWriteMask;
    uint32_t         LastWriteDisableMask;
    bool             HasVcmCache;
    uint32_t         LastVcmBin;
    uint32_t         LastVcmRen;
    bool             HasIndexBuffer;
    uint32_t         LastIndexBufferGpuVa;
    uint32_t         LastIndexBufferSizeBytes;
    bool             HasAttrRecCache;
    uint32_t         LastAttrRecCount;
    const VC7_COMPILED_GRAPHICS *LastAttrRecProg;
    uint8_t          LastAttrRecBytes[VC7_MAX_VERTEX_ATTRIBS * 16];
    bool             HasShaderRecCache;
    uint32_t         LastShaderRecVa;
    const VC7_COMPILED_GRAPHICS *LastShaderRecProg;
    uint32_t         LastShaderRecCoordCodeVa;
    uint32_t         LastShaderRecVsCodeVa;
    uint32_t         LastShaderRecFsCodeVa;
    uint32_t         LastShaderRecCoordUnifVa;
    uint32_t         LastShaderRecVsUnifVa;
    uint32_t         LastShaderRecFsUnifVa;
    bool             LastShaderRecTurnOffEz;
    uint32_t         LastShaderRecAttrCount;
    VC7_UNIF_STREAM_CACHE LastUnif[3]; /* 0 = Coord, 1 = Vs, 2 = Fs */
    uint32_t         ZeroUnifGpuVa;
    bool             HasResolveRt0;
    VC7_RT_DESC      ResolveRt0;
    uint32_t         SpillGpuVa;
    uint32_t         SpillBytesPerThread;
} VC7_PASS_BUILDER;

/* =========================================================================
 * Public C API
 * ========================================================================= */

void Vc7V3dSetDeviceIdent(uint32_t Core0Ident0, uint32_t Core0Ident1, uint32_t HubIdent3);
bool Vc7V3dHasDrawIndex(void);

bool Vc7V3dCompilerCreate(
    const struct _VC7_UMD_ADAPTER_INFO *AdapterInfo,
    PVC7_V3D_COMPILER *OutCompiler
);
void Vc7V3dCompilerDestroy(PVC7_V3D_COMPILER Compiler);

/* Wrap unwrapped D3D11 UMD DDI tokens (pCode + ISGN/OSGN) into a valid DXBC container */
bool Vc7V3dWrapD3d11TokensToDxbc(
    const uint32_t *CodeTokens,
    uint32_t CodeDwordCount,
    const VC7_D3D11_SIG_ENTRY *InputSig,
    uint32_t InputCount,
    const VC7_D3D11_SIG_ENTRY *OutputSig,
    uint32_t OutputCount,
    uint8_t **OutDxbcBytes,
    uint32_t *OutDxbcSize
);

/* Translate full DXBC container -> SPIR-V words via doitsujin/dxbc-spirv */
bool Vc7V3dDxbcToSpirv(
    const void *DxbcData,
    uint32_t DxbcSize,
    uint32_t **OutSpirvWords,
    uint32_t *OutWordCount,
    char *ErrBuf,
    size_t ErrBufSize
);

/* Compile SPIR-V graphics VS+(optional GS)+FS -> V3D 7.1.6 QPU binaries */
bool Vc7V3dCompileGraphicsSpirvEx(
    PVC7_V3D_COMPILER Compiler,
    const uint32_t *VsSpirv, uint32_t VsWords, const char *VsEntry,
    const uint32_t *GsSpirv, uint32_t GsWords, const char *GsEntry,
    const uint32_t *FsSpirv, uint32_t FsWords, const char *FsEntry,
    const VC7_FS_COMPILE_KEY *Key,
    VC7_COMPILED_GRAPHICS *OutProg,
    char *ErrBuf,
    size_t ErrBufSize
);

/* Compile SPIR-V graphics VS+FS -> V3D 7.1.6 QPU binaries (coord + vs + fs) */
bool Vc7V3dCompileGraphicsSpirv(
    PVC7_V3D_COMPILER Compiler,
    const uint32_t *VsSpirv, uint32_t VsWords, const char *VsEntry,
    const uint32_t *FsSpirv, uint32_t FsWords, const char *FsEntry,
    const VC7_FS_COMPILE_KEY *Key,
    VC7_COMPILED_GRAPHICS *OutProg,
    char *ErrBuf,
    size_t ErrBufSize
);

/* Compile DXBC graphics VS+(optional GS)+FS -> V3D 7.1.6 QPU binaries */
bool Vc7V3dCompileGraphicsDxbcEx(
    PVC7_V3D_COMPILER Compiler,
    const void *VsDxbc, uint32_t VsDxbcSize,
    const void *GsDxbc, uint32_t GsDxbcSize,
    const void *FsDxbc, uint32_t FsDxbcSize,
    const VC7_FS_COMPILE_KEY *Key,
    VC7_COMPILED_GRAPHICS *OutProg,
    char *ErrBuf,
    size_t ErrBufSize
);

/* Compile DXBC graphics VS+FS -> V3D 7.1.6 QPU binaries */
bool Vc7V3dCompileGraphicsDxbc(
    PVC7_V3D_COMPILER Compiler,
    const void *VsDxbc, uint32_t VsDxbcSize,
    const void *FsDxbc, uint32_t FsDxbcSize,
    const VC7_FS_COMPILE_KEY *Key,
    VC7_COMPILED_GRAPHICS *OutProg,
    char *ErrBuf,
    size_t ErrBufSize
);

/* Inspect SPIR-V binary for read/write OpTypeImage (Sampled == 2) storage image/texel-buffer types */
bool Vc7V3dSpirvUsesStorageImages(
    const uint32_t *SpirvWords,
    uint32_t WordCount
);

/* Compile SPIR-V or DXBC compute shader -> V3D 7.1.6 CSD QPU binary */
bool Vc7V3dCompileComputeSpirvEx(
    PVC7_V3D_COMPILER Compiler,
    const uint32_t *CsSpirv, uint32_t CsWords, const char *CsEntry,
    const VC7_CS_COMPILE_KEY *Key,
    VC7_COMPILED_COMPUTE *OutProg,
    char *ErrBuf,
    size_t ErrBufSize
);
bool Vc7V3dCompileComputeSpirv(
    PVC7_V3D_COMPILER Compiler,
    const uint32_t *CsSpirv, uint32_t CsWords, const char *CsEntry,
    VC7_COMPILED_COMPUTE *OutProg,
    char *ErrBuf,
    size_t ErrBufSize
);
bool Vc7V3dCompileComputeDxbcEx(
    PVC7_V3D_COMPILER Compiler,
    const void *CsDxbc, uint32_t CsDxbcSize,
    const VC7_CS_COMPILE_KEY *Key,
    VC7_COMPILED_COMPUTE *OutProg,
    char *ErrBuf,
    size_t ErrBufSize
);
bool Vc7V3dCompileComputeDxbc(
    PVC7_V3D_COMPILER Compiler,
    const void *CsDxbc, uint32_t CsDxbcSize,
    VC7_COMPILED_COMPUTE *OutProg,
    char *ErrBuf,
    size_t ErrBufSize
);

/* Validate SPIR-V geometry shader via Mesa spirv_to_nir(MESA_SHADER_GEOMETRY) */
bool Vc7V3dValidateGeometrySpirv(
    PVC7_V3D_COMPILER Compiler,
    const uint32_t *GsSpirv, uint32_t GsWords, const char *GsEntry,
    char *ErrBuf,
    size_t ErrBufSize
);

void Vc7V3dFreeGraphics(VC7_COMPILED_GRAPHICS *Prog);
void Vc7V3dFreeCompute(VC7_COMPILED_COMPUTE *Prog);
void Vc7V3dFreeBuffer(void *Ptr);

/* Flat CRC32-protected binary serialization for D3DWDDM2_2DDI ShaderCache callbacks */
bool Vc7V3dSerializeGraphics(const VC7_COMPILED_GRAPHICS *Prog, uint8_t **OutBlob, uint32_t *OutBytes);
bool Vc7V3dDeserializeGraphics(const void *Blob, uint32_t Bytes, VC7_COMPILED_GRAPHICS *OutProg);
bool Vc7V3dSerializeCompute(const VC7_COMPILED_COMPUTE *Prog, uint8_t **OutBlob, uint32_t *OutBytes);
bool Vc7V3dDeserializeCompute(const void *Blob, uint32_t Bytes, VC7_COMPILED_COMPUTE *OutProg);

/* Arena sub-allocator helper */
uint8_t *Vc7V3dArenaAlloc(VC7_GPU_ARENA *Arena, uint32_t Bytes, uint32_t Align, uint32_t *OutGpuVa);

/* Image layout & ARM64 NEON UIF tiling (backed by Mesa v3d_tiling.c) */
bool Vc7V3dComputeImageLayout3DMsaa(
    uint32_t Width, uint32_t Height, uint32_t Depth, uint32_t MipLevels,
    uint32_t ArraySize, bool IsCube, bool Is3D, uint32_t SampleCount,
    VC7_PIXEL_FORMAT Format, bool Tiled,
    VC7_IMAGE_LAYOUT *OutLayout
);
bool Vc7V3dComputeImageLayoutEx(
    uint32_t Width, uint32_t Height, uint32_t MipLevels,
    uint32_t ArraySize, bool IsCube,
    VC7_PIXEL_FORMAT Format, bool Tiled,
    VC7_IMAGE_LAYOUT *OutLayout
);
bool Vc7V3dComputeImageLayout(
    uint32_t Width, uint32_t Height, uint32_t MipLevels,
    VC7_PIXEL_FORMAT Format, bool Tiled,
    VC7_IMAGE_LAYOUT *OutLayout
);
void Vc7V3dUploadTiledLayer(
    void *DstTiled, const VC7_IMAGE_LAYOUT *Layout, uint32_t MipLevel, uint32_t ArrayLayer,
    const void *SrcLinear, uint32_t SrcRowPitch
);
void Vc7V3dUploadTiledLayerIncremental(
    void *DstTiled, const VC7_IMAGE_LAYOUT *Layout, uint32_t MipLevel, uint32_t ArrayLayer,
    const void *SrcLinear, uint32_t SrcRowPitch,
    void *MirrorLinear, bool ForceFull
);
void Vc7V3dUploadTiledTexture(
    void *DstTiled, const VC7_IMAGE_LAYOUT *Layout, uint32_t MipLevel,
    const void *SrcLinear, uint32_t SrcRowPitch
);
void Vc7V3dDownloadTiledLayer(
    void *DstLinear, uint32_t DstRowPitch,
    const void *SrcTiled, const VC7_IMAGE_LAYOUT *Layout, uint32_t MipLevel, uint32_t ArrayLayer
);
void Vc7V3dDownloadTiledTexture(
    void *DstLinear, uint32_t DstRowPitch,
    const void *SrcTiled, const VC7_IMAGE_LAYOUT *Layout, uint32_t MipLevel
);

/* Lockless upload-time BC1/BC2/BC3 -> UIF mip/layer transcoder */
bool Vc7V3dTranscodeBcToTiledUif(
    void *DstTiled,
    const VC7_IMAGE_LAYOUT *Layout,
    uint32_t MipLevel,
    uint32_t ArrayLayer,
    VC7_BC_FORMAT BcFormat,
    const void *SrcBcBlocks,
    uint32_t SrcRowPitchBytes
);

/* V3D 7.1 TMU texture, texel buffer & sampler descriptor packing */
bool Vc7V3dPackTextureState71(
    const VC7_IMAGE_LAYOUT *Layout,
    uint32_t ImageGpuVa,
    uint32_t BaseMip,
    uint32_t MipCount,
    uint8_t OutStateBytes[32]
);
bool Vc7V3dPackBufferTextureState71(
    VC7_PIXEL_FORMAT Format,
    uint32_t BufferGpuVa,
    uint32_t NumElements,
    uint8_t OutStateBytes[32]
);
bool Vc7V3dPackSamplerState71Ex(
    bool MagNearest, bool MinNearest, bool MipNearest,
    VC7_WRAP_MODE WrapU, VC7_WRAP_MODE WrapV, VC7_WRAP_MODE WrapW,
    float MinLod, float MaxLod, float LodBias,
    uint32_t MaxAnisotropy,
    bool CompareEnable, VC7_COMPARE_FUNC CompareFunc,
    const float BorderColor[4],
    uint8_t OutSamplerBytes[32]
);
bool Vc7V3dPackSamplerState71(
    bool MagNearest, bool MinNearest, bool MipNearest,
    VC7_WRAP_MODE WrapU, VC7_WRAP_MODE WrapV, VC7_WRAP_MODE WrapW,
    float MinLod, float MaxLod, float LodBias,
    const float BorderColor[4],
    uint8_t OutSamplerBytes[32]
);

/* V3D 7.1 TBDR Render Pass Builder -> populates VC7_CMD_PACKET (Vc7CmdClSubmit) */
uint32_t Vc7V3dPassRequiredQtsBytes(const VC7_PASS_BUILDER *Pass);
bool Vc7V3dPassBeginMrt(
    VC7_PASS_BUILDER *Pass,
    VC7_GPU_ARENA *Arena,
    const VC7_RT_DESC *Rts,
    uint32_t RtCount,
    const VC7_DS_DESC *Ds,
    uint32_t BclCapBytes
);
bool Vc7V3dPassBeginEx(
    VC7_PASS_BUILDER *Pass,
    VC7_GPU_ARENA *Arena,
    const VC7_RT_DESC *Rt,
    const VC7_DS_DESC *Ds,
    uint32_t BclCapBytes
);
bool Vc7V3dPassBegin(
    VC7_PASS_BUILDER *Pass,
    VC7_GPU_ARENA *Arena,
    const VC7_RT_DESC *Rt,
    const VC7_DS_DESC *Ds
);
uint32_t Vc7V3dEstimateMaxQtsBytes(
    uint32_t Width,
    uint32_t Height,
    uint32_t RtCount,
    uint32_t SampleCount
);
uint32_t Vc7V3dPassRequiredQtsBytes(
    const VC7_PASS_BUILDER *Pass
);
bool Vc7V3dPassEmitDraw(
    VC7_PASS_BUILDER *Pass,
    const VC7_DRAW_CALL *Draw
);
bool Vc7V3dPassEndEx(
    VC7_PASS_BUILDER *Pass,
    uint32_t QmaGpuVa,
    uint32_t QmsBytes,
    uint32_t QtsGpuVa,
    uint32_t QtsBytes,
    bool TargetIsCached,
    struct _VC7_CMD_PACKET *OutPacket
);
bool Vc7V3dPassEnd(
    VC7_PASS_BUILDER *Pass,
    uint32_t QmaGpuVa,
    uint32_t QmsBytes,
    uint32_t QtsGpuVa,
    bool TargetIsCached,
    struct _VC7_CMD_PACKET *OutPacket
);

/* V3D 7.1 Hardware TLB 4x MSAA -> 1x Resolve Pass (RCL-only) */
bool Vc7V3dEmitMsaaResolve(
    VC7_GPU_ARENA *Arena,
    const VC7_RT_DESC *SrcMsaa,
    const VC7_RT_DESC *DstSingle,
    uint32_t QmaGpuVa,
    uint32_t QmsBytes,
    uint32_t QtsGpuVa,
    uint32_t QtsBytes,
    bool TargetIsCached,
    struct _VC7_CMD_PACKET *OutPacket
);

/* V3D 7.1.6 CSD Compute Dispatch Builder -> populates VC7_CMD_PACKET (Vc7CmdCsdDispatch) */
bool Vc7V3dBuildCsdDispatch(
    VC7_GPU_ARENA *Arena,
    const VC7_COMPILED_COMPUTE *Prog,
    uint32_t CsCodeGpuVa,
    const VC7_RESOURCE_BINDINGS *Bindings,
    uint32_t GroupsX, uint32_t GroupsY, uint32_t GroupsZ,
    uint32_t OutputGpuVa, uint32_t OutputBytes, bool OutputIsCached,
    struct _VC7_CMD_PACKET *OutPacket
);

/* Built-in V3D 7.1 CSD BC1/BC2/BC3 -> RGBA8 hardware compute kernel helpers */
bool Vc7V3dCompileBuiltInBcDecodeCs(
    PVC7_V3D_COMPILER Compiler,
    VC7_BC_FORMAT BcFormat,
    VC7_COMPILED_COMPUTE *OutProg,
    char *ErrBuf,
    size_t ErrBufSize
);

#ifdef __cplusplus
}
#endif

#endif /* _VC7V3D_H_ */
