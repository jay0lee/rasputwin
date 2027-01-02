/*
 * RasPutWin - VideoCore VII D3D11 UMD TBDR Draw, Clear, Copy & Compute (vc7umd_draw.cpp)
 *
 * Implements:
 *   - Lazy TBDR render pass batcher (Vc7UmdEnsurePass / Vc7UmdEndPass) with
 *     deferred clear merging, mid-pass BCL/arena flush-and-continue, and dynamic
 *     QtsBo growth for 4096x4096 64/128bpp targets
 *   - RAW hazard tracking (SRV vs active RT/DS) & Rule 3 Linear->UIF shadow bridge
 *   - Built-in GPU FullscreenBlit / SolidClear pipelines (zero CPU WC reads!)
 *   - Draw, DrawIndexed, DrawInstanced, DrawIndexedInstanced, DrawAuto, Dispatch
 *   - ClearRenderTargetView, ClearDepthStencilView, ClearView (rect-level hardware clear)
 *   - ResourceCopy, ResourceCopyRegion, ResourceResolveSubresource, GenMips
 *   - ResourceUpdateSubresourceUP with zero-syscall Arena CB renaming (prevents TBDR
 *     uniform clobbering across batched draws) and sub-box NEON UIF texture uploads
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: MIT
 */

#include "vc7umd11.h"
#include "vc7umd_builtin_shaders_gen.h"
#include <string.h>
#include <stddef.h>
#include <math.h>

/* Direct Mesa NEON partial-box UIF tiler symbol from libmesa_v3d71_arm64.lib */
extern "C" {
struct vc7_mesa_pipe_box {
    int32_t x;
    int32_t width;
    int32_t y;
    int32_t height;
    int16_t z;
    int16_t depth;
};

void v3d_store_tiled_image(
    void *dst,
    uint32_t dst_stride,
    void *src,
    uint32_t src_stride,
    int tiling_format,
    int cpp,
    uint32_t image_h,
    const struct vc7_mesa_pipe_box *box
);
}

namespace {

static inline UINT32 AlignUp32(UINT32 Val, UINT32 Align)
{
    return (Val + Align - 1u) & ~(Align - 1u);
}

static inline UINT64 AlignUp64(UINT64 Val, UINT64 Align)
{
    return (Val + Align - 1ull) & ~(Align - 1ull);
}

static inline UINT32 MinifyDim(UINT32 Dim, UINT32 Mip)
{
    UINT32 d = (Mip < 31u) ? (Dim >> Mip) : 1u;
    return (d > 0u) ? d : 1u;
}

static inline void DrawWcBarrier(void)
{
    _WriteBarrier();
#if defined(_M_ARM64)
    __dmb(_ARM64_BARRIER_OSHST);
#else
    MemoryBarrier();
#endif
}

static inline FLOAT Clamp01(FLOAT v)
{
    if (v <= 0.0f) return 0.0f;
    if (v >= 1.0f) return 1.0f;
    return v;
}

static inline UINT32 LinearToSrgbByte(FLOAT c)
{
    FLOAT v = Clamp01(c);
    FLOAT s = (v <= 0.0031308f) ? (v * 12.92f) : (1.055f * powf(v, 1.0f / 2.4f) - 0.055f);
    FLOAT scaled = Clamp01(s) * 255.0f + 0.5f;
    UINT32 b = (UINT32)scaled;
    return (b > 255u) ? 255u : b;
}

static inline UINT32 UnormByte(FLOAT c)
{
    FLOAT scaled = Clamp01(c) * 255.0f + 0.5f;
    UINT32 b = (UINT32)scaled;
    return (b > 255u) ? 255u : b;
}

static UINT16 FloatToHalf(FLOAT f)
{
    UINT32 bits = 0u;
    memcpy(&bits, &f, 4u);
    UINT32 sign = (bits >> 16) & 0x8000u;
    INT32 exp   = (INT32)((bits >> 23) & 0xFFu) - 127;
    UINT32 mant = bits & 0x007FFFFFu;

    if (exp == 128) {
        return (UINT16)(sign | 0x7C00u | (mant ? 0x0200u : 0u));
    }
    if (exp > 15) {
        return (UINT16)(sign | 0x7C00u);
    }
    if (exp >= -14) {
        UINT32 hExp  = (UINT32)(exp + 15) << 10;
        UINT32 hMant = (mant + 0x00001000u) >> 13;
        return (UINT16)(sign | (hExp + hMant));
    }
    if (exp >= -24) {
        UINT32 shift = (UINT32)(-14 - exp) + 13u;
        UINT32 hMant = (mant | 0x00800000u) >> shift;
        return (UINT16)(sign | hMant);
    }
    return (UINT16)sign;
}

static BOOL IsFloat32PixelFormat(VC7_PIXEL_FORMAT Fmt)
{
    return (Fmt == VC7_FMT_R32_FLOAT ||
            Fmt == VC7_FMT_R32G32_FLOAT ||
            Fmt == VC7_FMT_R32G32B32A32_FLOAT ||
            Fmt == VC7_FMT_R32_UINT ||
            Fmt == VC7_FMT_R32_SINT ||
            Fmt == VC7_FMT_R32G32_UINT ||
            Fmt == VC7_FMT_R32G32_SINT ||
            Fmt == VC7_FMT_R32G32B32A32_UINT ||
            Fmt == VC7_FMT_R32G32B32A32_SINT);
}

static BOOL IsPureIntPixelFormat(VC7_PIXEL_FORMAT Fmt)
{
    switch (Fmt) {
    case VC7_FMT_R8_UINT:
    case VC7_FMT_R8_SINT:
    case VC7_FMT_R8G8_UINT:
    case VC7_FMT_R8G8_SINT:
    case VC7_FMT_R8G8B8A8_UINT:
    case VC7_FMT_R8G8B8A8_SINT:
    case VC7_FMT_R10G10B10A2_UINT:
    case VC7_FMT_R16_UINT:
    case VC7_FMT_R16_SINT:
    case VC7_FMT_R16G16_UINT:
    case VC7_FMT_R16G16_SINT:
    case VC7_FMT_R16G16B16A16_UINT:
    case VC7_FMT_R16G16B16A16_SINT:
    case VC7_FMT_R32_UINT:
    case VC7_FMT_R32_SINT:
    case VC7_FMT_R32G32_UINT:
    case VC7_FMT_R32G32_SINT:
    case VC7_FMT_R32G32B32A32_UINT:
    case VC7_FMT_R32G32B32A32_SINT:
        return TRUE;
    default:
        return FALSE;
    }
}

static BOOL IsNorm16PixelFormat(VC7_PIXEL_FORMAT Fmt)
{
    return (Fmt == VC7_FMT_R16_UNORM ||
            Fmt == VC7_FMT_R16_SNORM ||
            Fmt == VC7_FMT_R16G16_UNORM ||
            Fmt == VC7_FMT_R16G16_SNORM ||
            Fmt == VC7_FMT_R16G16B16A16_UNORM ||
            Fmt == VC7_FMT_R16G16B16A16_SNORM);
}

static BOOL IsSnormPixelFormat(VC7_PIXEL_FORMAT Fmt)
{
    return (Fmt == VC7_FMT_R8_SNORM ||
            Fmt == VC7_FMT_R8G8_SNORM ||
            Fmt == VC7_FMT_R8G8B8A8_SNORM ||
            Fmt == VC7_FMT_R16_SNORM ||
            Fmt == VC7_FMT_R16G16_SNORM ||
            Fmt == VC7_FMT_R16G16B16A16_SNORM);
}

static BOOL IsDualSourceBlendFactor(VC7_BLEND_FACTOR Bf)
{
    return (Bf == VC7_BF_SRC1_COLOR ||
            Bf == VC7_BF_INV_SRC1_COLOR ||
            Bf == VC7_BF_SRC1_ALPHA ||
            Bf == VC7_BF_INV_SRC1_ALPHA);
}

static VC7_PIXEL_FORMAT StripSrgbFormat(VC7_PIXEL_FORMAT Fmt)
{
    if (Fmt == VC7_FMT_B8G8R8A8_SRGB) return VC7_FMT_B8G8R8A8_UNORM;
    if (Fmt == VC7_FMT_R8G8B8A8_SRGB) return VC7_FMT_R8G8B8A8_UNORM;
    if (Fmt == VC7_FMT_B8G8R8X8_UNORM) return VC7_FMT_B8G8R8A8_UNORM;
    return Fmt;
}

static UINT32 PixelFormatCpp(VC7_PIXEL_FORMAT Fmt)
{
    switch (Fmt) {
    case VC7_FMT_R8_UNORM:
    case VC7_FMT_R8_SNORM:
    case VC7_FMT_R8_UINT:
    case VC7_FMT_R8_SINT:
    case VC7_FMT_A8_UNORM:           return 1u;
    case VC7_FMT_R8G8_UNORM:
    case VC7_FMT_R8G8_SNORM:
    case VC7_FMT_R8G8_UINT:
    case VC7_FMT_R8G8_SINT:
    case VC7_FMT_R16_FLOAT:
    case VC7_FMT_R16_UNORM:
    case VC7_FMT_R16_SNORM:
    case VC7_FMT_R16_UINT:
    case VC7_FMT_R16_SINT:
    case VC7_FMT_B5G6R5_UNORM:
    case VC7_FMT_B5G5R5A1_UNORM:
    case VC7_FMT_B4G4R4A4_UNORM:
    case VC7_FMT_D16_UNORM:          return 2u;
    case VC7_FMT_R16G16B16A16_FLOAT:
    case VC7_FMT_R16G16B16A16_UNORM:
    case VC7_FMT_R16G16B16A16_SNORM:
    case VC7_FMT_R16G16B16A16_UINT:
    case VC7_FMT_R16G16B16A16_SINT:
    case VC7_FMT_R32G32_FLOAT:
    case VC7_FMT_R32G32_UINT:
    case VC7_FMT_R32G32_SINT:        return 8u;
    case VC7_FMT_R32G32B32A32_FLOAT:
    case VC7_FMT_R32G32B32A32_UINT:
    case VC7_FMT_R32G32B32A32_SINT:  return 16u;
    default:                         return 4u;
    }
}

static UINT32 PackClearColor32(VC7_PIXEL_FORMAT Fmt, const FLOAT Col[4])
{
    switch (Fmt) {
    case VC7_FMT_B8G8R8A8_UNORM:
    case VC7_FMT_B8G8R8X8_UNORM: {
        UINT32 r = UnormByte(Col[0]);
        UINT32 g = UnormByte(Col[1]);
        UINT32 b = UnormByte(Col[2]);
        UINT32 a = (Fmt == VC7_FMT_B8G8R8X8_UNORM) ? 255u : UnormByte(Col[3]);
        return (a << 24) | (r << 16) | (g << 8) | b;
    }
    case VC7_FMT_B8G8R8A8_SRGB: {
        UINT32 r = LinearToSrgbByte(Col[0]);
        UINT32 g = LinearToSrgbByte(Col[1]);
        UINT32 b = LinearToSrgbByte(Col[2]);
        UINT32 a = UnormByte(Col[3]);
        return (a << 24) | (r << 16) | (g << 8) | b;
    }
    case VC7_FMT_R8G8B8A8_UNORM: {
        UINT32 r = UnormByte(Col[0]);
        UINT32 g = UnormByte(Col[1]);
        UINT32 b = UnormByte(Col[2]);
        UINT32 a = UnormByte(Col[3]);
        return (a << 24) | (b << 16) | (g << 8) | r;
    }
    case VC7_FMT_R8G8B8A8_SRGB: {
        UINT32 r = LinearToSrgbByte(Col[0]);
        UINT32 g = LinearToSrgbByte(Col[1]);
        UINT32 b = LinearToSrgbByte(Col[2]);
        UINT32 a = UnormByte(Col[3]);
        return (a << 24) | (b << 16) | (g << 8) | r;
    }
    case VC7_FMT_R10G10B10A2_UNORM: {
        UINT32 r = (UINT32)(Clamp01(Col[0]) * 1023.0f + 0.5f);
        UINT32 g = (UINT32)(Clamp01(Col[1]) * 1023.0f + 0.5f);
        UINT32 b = (UINT32)(Clamp01(Col[2]) * 1023.0f + 0.5f);
        UINT32 a = (UINT32)(Clamp01(Col[3]) * 3.0f + 0.5f);
        if (r > 1023u) r = 1023u;
        if (g > 1023u) g = 1023u;
        if (b > 1023u) b = 1023u;
        if (a > 3u)    a = 3u;
        return r | (g << 10) | (b << 20) | (a << 30);
    }
    case VC7_FMT_R8_UNORM:
        return UnormByte(Col[0]);
    case VC7_FMT_A8_UNORM:
        return UnormByte(Col[3]);
    case VC7_FMT_R8G8_UNORM:
        return UnormByte(Col[0]) | (UnormByte(Col[1]) << 8);
    case VC7_FMT_R16_FLOAT:
        return (UINT32)FloatToHalf(Col[0]);
    case VC7_FMT_R16G16_FLOAT:
        return (UINT32)FloatToHalf(Col[0]) | ((UINT32)FloatToHalf(Col[1]) << 16);
    case VC7_FMT_B5G6R5_UNORM:
    case VC7_FMT_B5G5R5A1_UNORM: {
        UINT32 r = UnormByte(Col[0]);
        UINT32 g = UnormByte(Col[1]);
        UINT32 b = UnormByte(Col[2]);
        UINT32 a = (Fmt == VC7_FMT_B5G6R5_UNORM) ? 255u : UnormByte(Col[3]);
        return (a << 24) | (b << 16) | (g << 8) | r;
    }
    case VC7_FMT_B4G4R4A4_UNORM: {
        UINT32 r = UnormByte(Col[0]);
        UINT32 g = UnormByte(Col[1]);
        UINT32 b = UnormByte(Col[2]);
        UINT32 a = UnormByte(Col[3]);
        return (a << 24) | (r << 16) | (g << 8) | b;
    }
    case VC7_FMT_R32_FLOAT:
    case VC7_FMT_R32_UINT:
    case VC7_FMT_R32_SINT: {
        UINT32 w = 0u;
        memcpy(&w, &Col[0], 4u);
        return w;
    }
    default:
        return 0u;
    }
}

static void PackClearColorForRt(VC7_RT_DESC *Rt, VC7_PIXEL_FORMAT Fmt, const FLOAT Col[4])
{
    memcpy(Rt->ClearColorFloat, Col, 4u * sizeof(FLOAT));
    memset(Rt->ClearColorWords, 0, sizeof(Rt->ClearColorWords));
    Rt->UseRawClearWords = false;
    Rt->ClearColorRgba   = 0u;

    switch (Fmt) {
    case VC7_FMT_R16G16B16A16_FLOAT:
    case VC7_FMT_R10G10B10A2_UNORM:
    case VC7_FMT_R11G11B10_FLOAT:
        Rt->ClearColorWords[0] = (UINT32)FloatToHalf(Col[0]) | ((UINT32)FloatToHalf(Col[1]) << 16);
        Rt->ClearColorWords[1] = (UINT32)FloatToHalf(Col[2]) | ((UINT32)FloatToHalf(Col[3]) << 16);
        Rt->UseRawClearWords   = true;
        break;
    case VC7_FMT_R16_UNORM:
    case VC7_FMT_R16G16_UNORM:
    case VC7_FMT_R16G16B16A16_UNORM: {
        UINT32 r = (UINT32)(Clamp01(Col[0]) * 65535.0f + 0.5f);
        UINT32 g = (UINT32)(Clamp01(Col[1]) * 65535.0f + 0.5f);
        UINT32 b = (UINT32)(Clamp01(Col[2]) * 65535.0f + 0.5f);
        UINT32 a = (UINT32)(Clamp01(Col[3]) * 65535.0f + 0.5f);
        if (r > 65535u) r = 65535u;
        if (g > 65535u) g = 65535u;
        if (b > 65535u) b = 65535u;
        if (a > 65535u) a = 65535u;
        Rt->ClearColorWords[0] = r | (g << 16);
        Rt->ClearColorWords[1] = b | (a << 16);
        Rt->UseRawClearWords   = true;
        break;
    }
    case VC7_FMT_R32_FLOAT:
    case VC7_FMT_R32_UINT:
    case VC7_FMT_R32_SINT:
        memcpy(&Rt->ClearColorWords[0], &Col[0], 4u);
        Rt->UseRawClearWords = true;
        break;
    case VC7_FMT_R32G32_FLOAT:
    case VC7_FMT_R32G32_UINT:
    case VC7_FMT_R32G32_SINT:
        memcpy(&Rt->ClearColorWords[0], &Col[0], 4u);
        memcpy(&Rt->ClearColorWords[1], &Col[1], 4u);
        Rt->UseRawClearWords = true;
        break;
    case VC7_FMT_R32G32B32A32_FLOAT:
    case VC7_FMT_R32G32B32A32_UINT:
    case VC7_FMT_R32G32B32A32_SINT:
        memcpy(&Rt->ClearColorWords[0], &Col[0], 4u);
        memcpy(&Rt->ClearColorWords[1], &Col[1], 4u);
        memcpy(&Rt->ClearColorWords[2], &Col[2], 4u);
        memcpy(&Rt->ClearColorWords[3], &Col[3], 4u);
        Rt->UseRawClearWords = true;
        break;
    case VC7_FMT_R8_UINT:
    case VC7_FMT_R8_SINT:
        Rt->ClearColorWords[0] = ((UINT32)(INT32)Col[0]) & 0xFFu;
        Rt->UseRawClearWords   = true;
        break;
    case VC7_FMT_R8G8_UINT:
    case VC7_FMT_R8G8_SINT:
        Rt->ClearColorWords[0] = (((UINT32)(INT32)Col[0]) & 0xFFu) |
                                 ((((UINT32)(INT32)Col[1]) & 0xFFu) << 8);
        Rt->UseRawClearWords   = true;
        break;
    case VC7_FMT_R8G8B8A8_UINT:
    case VC7_FMT_R8G8B8A8_SINT:
        Rt->ClearColorWords[0] = (((UINT32)(INT32)Col[0]) & 0xFFu) |
                                 ((((UINT32)(INT32)Col[1]) & 0xFFu) << 8) |
                                 ((((UINT32)(INT32)Col[2]) & 0xFFu) << 16) |
                                 ((((UINT32)(INT32)Col[3]) & 0xFFu) << 24);
        Rt->UseRawClearWords   = true;
        break;
    case VC7_FMT_R16_UINT:
    case VC7_FMT_R16_SINT:
        Rt->ClearColorWords[0] = ((UINT32)(INT32)Col[0]) & 0xFFFFu;
        Rt->UseRawClearWords   = true;
        break;
    case VC7_FMT_R16G16_UINT:
    case VC7_FMT_R16G16_SINT:
        Rt->ClearColorWords[0] = (((UINT32)(INT32)Col[0]) & 0xFFFFu) |
                                 ((((UINT32)(INT32)Col[1]) & 0xFFFFu) << 16);
        Rt->UseRawClearWords   = true;
        break;
    case VC7_FMT_R16G16B16A16_UINT:
    case VC7_FMT_R16G16B16A16_SINT:
    case VC7_FMT_R10G10B10A2_UINT:
        Rt->ClearColorWords[0] = (((UINT32)(INT32)Col[0]) & 0xFFFFu) |
                                 ((((UINT32)(INT32)Col[1]) & 0xFFFFu) << 16);
        Rt->ClearColorWords[1] = (((UINT32)(INT32)Col[2]) & 0xFFFFu) |
                                 ((((UINT32)(INT32)Col[3]) & 0xFFFFu) << 16);
        Rt->UseRawClearWords   = true;
        break;
    default:
        Rt->ClearColorRgba = PackClearColor32(Fmt, Col);
        break;
    }
}

static BOOL IsBcDxgiFormatLocal(DXGI_FORMAT Fmt, UINT32 *OutBlockBytes)
{
    switch (Fmt) {
    case DXGI_FORMAT_BC1_TYPELESS:
    case DXGI_FORMAT_BC1_UNORM:
    case DXGI_FORMAT_BC1_UNORM_SRGB:
        if (OutBlockBytes) { *OutBlockBytes = 8u; }
        return TRUE;
    case DXGI_FORMAT_BC2_TYPELESS:
    case DXGI_FORMAT_BC2_UNORM:
    case DXGI_FORMAT_BC2_UNORM_SRGB:
    case DXGI_FORMAT_BC3_TYPELESS:
    case DXGI_FORMAT_BC3_UNORM:
    case DXGI_FORMAT_BC3_UNORM_SRGB:
        if (OutBlockBytes) { *OutBlockBytes = 16u; }
        return TRUE;
    default:
        if (OutBlockBytes) { *OutBlockBytes = 0u; }
        return FALSE;
    }
}

static void ComputeLinearSubInfoLocal(
    const VC7_UMD_RESOURCE *Res,
    UINT32 Mip,
    UINT32 Layer,
    UINT64 *OutOffset,
    UINT32 *OutRowPitch,
    UINT32 *OutDepthPitch)
{
    if (Vc7UmdIsPlanarYuvFormat(Res->DxgiFormat)) {
        UINT32 rp = 0u, p1Off = 0u, p1Pitch = 0u, layerStride = 0u;
        UINT32 mw = MinifyDim(Res->Width, Mip);
        UINT32 mh = MinifyDim(Res->Height, Mip);
        UINT32 layers = (Res->ArraySize > 0u) ? Res->ArraySize : 1u;
        Vc7UmdComputePlanarYuvLayout(Res->DxgiFormat, mw, mh, layers,
                                     &rp, &p1Off, &p1Pitch, &layerStride, NULL);
        if (OutOffset)     { *OutOffset     = (UINT64)Layer * (UINT64)layerStride; }
        if (OutRowPitch)   { *OutRowPitch   = rp; }
        if (OutDepthPitch) { *OutDepthPitch = layerStride; }
        return;
    }

    UINT32 blockBytes = 0u;
    BOOL isBc = IsBcDxgiFormatLocal(Res->DxgiFormat, &blockBytes);
    UINT32 bpp = isBc ? 0u : Vc7UmdDxgiFormatBpp(Res->DxgiFormat);
    if (!isBc && bpp == 0u) {
        bpp = 4u;
    }

    UINT32 mips = (Res->MipLevels > 0u) ? Res->MipLevels : 1u;
    UINT64 layerBytes = 0ull;
    UINT64 targetOff = 0ull;
    UINT32 targetRowPitch = 0u;
    UINT32 targetDepthPitch = 0u;

    for (UINT32 m = 0u; m < mips; ++m) {
        UINT32 mw = MinifyDim(Res->Width, m);
        UINT32 mh = MinifyDim(Res->Height, m);
        UINT32 md = MinifyDim(Res->Depth, m);
        UINT32 rowPitch = 0u;
        UINT32 rows = 0u;

        if (isBc) {
            UINT32 bx = (mw + 3u) / 4u;
            UINT32 by = (mh + 3u) / 4u;
            rowPitch = AlignUp32(bx * blockBytes, 64u);
            rows = by;
        } else {
            UINT32 rawRow = mw * bpp;
            if (m == 0u && Res->RowPitch >= rawRow) {
                rowPitch = Res->RowPitch;
            } else if (Res->IsPrimary && m == 0u && (rawRow & 63u) == 0u) {
                rowPitch = rawRow;
            } else {
                rowPitch = AlignUp32(rawRow, 64u);
            }
            rows = mh;
        }

        UINT32 slicePitch = rowPitch * rows;
        UINT64 mipTotal = (UINT64)slicePitch * (UINT64)md;
        if (m == Mip) {
            targetOff        = layerBytes;
            targetRowPitch   = rowPitch;
            targetDepthPitch = slicePitch;
        }
        layerBytes += AlignUp64(mipTotal, 64ull);
    }

    if (OutOffset)     { *OutOffset     = (UINT64)Layer * layerBytes + targetOff; }
    if (OutRowPitch)   { *OutRowPitch   = targetRowPitch; }
    if (OutDepthPitch) { *OutDepthPitch = targetDepthPitch; }
}

static VC7_PRIM_TOPOLOGY ConvertTopology(D3D10_DDI_PRIMITIVE_TOPOLOGY Topo)
{
    switch (Topo) {
    case D3D10_DDI_PRIMITIVE_TOPOLOGY_POINTLIST:         return VC7_PRIM_POINTS;
    case D3D10_DDI_PRIMITIVE_TOPOLOGY_LINELIST:          return VC7_PRIM_LINES;
    case D3D10_DDI_PRIMITIVE_TOPOLOGY_LINESTRIP:         return VC7_PRIM_LINE_STRIP;
    case D3D10_DDI_PRIMITIVE_TOPOLOGY_TRIANGLELIST:      return VC7_PRIM_TRIANGLES;
    case D3D10_DDI_PRIMITIVE_TOPOLOGY_TRIANGLESTRIP:     return VC7_PRIM_TRIANGLE_STRIP;
    case D3D10_DDI_PRIMITIVE_TOPOLOGY_LINELIST_ADJ:      return VC7_PRIM_LINES_ADJ;
    case D3D10_DDI_PRIMITIVE_TOPOLOGY_LINESTRIP_ADJ:     return VC7_PRIM_LINE_STRIP_ADJ;
    case D3D10_DDI_PRIMITIVE_TOPOLOGY_TRIANGLELIST_ADJ:  return VC7_PRIM_TRIANGLES_ADJ;
    case D3D10_DDI_PRIMITIVE_TOPOLOGY_TRIANGLESTRIP_ADJ: return VC7_PRIM_TRIANGLE_STRIP_ADJ;
    default:                                             return VC7_PRIM_TRIANGLES;
    }
}

static HRESULT LockBoLocal(VC7_UMD_DEVICE *Dev, VC7_UMD_BO *Bo)
{
    if (!Dev || !Bo || !Bo->hAllocation || !Dev->KTCallbacks.pfnLock2Cb) {
        return E_INVALIDARG;
    }
    if (Bo->Locked && Bo->CpuPtr) {
        return S_OK;
    }
    if (Dev->DeviceLost) {
        return D3DDDIERR_DEVICEREMOVED;
    }
    D3DDDICB_LOCK2 lk;
    memset(&lk, 0, sizeof(lk));
    lk.hAllocation = Bo->hAllocation;
    HRESULT hr = Dev->KTCallbacks.pfnLock2Cb(Dev->hRTDevice.handle, &lk);
    if ((FAILED(hr) || !lk.pData) && !Dev->DeviceLost && !Vc7UmdIsDeviceRemovedHr(hr) &&
        (hr == (HRESULT)0xC01E010CL || hr == E_OUTOFMEMORY || hr == (HRESULT)0xC0000017L)) {
        for (UINT32 retry = 0u; retry < 4u && (FAILED(hr) || !lk.pData) && !Dev->DeviceLost; ++retry) {
            Sleep(2u + retry * 2u);
            memset(&lk, 0, sizeof(lk));
            lk.hAllocation = Bo->hAllocation;
            hr = Dev->KTCallbacks.pfnLock2Cb(Dev->hRTDevice.handle, &lk);
            if (Vc7UmdIsDeviceRemovedHr(hr)) {
                break;
            }
        }
    }
    if (FAILED(hr) || !lk.pData) {
        if (Vc7UmdIsDeviceRemovedHr(hr) || Dev->DeviceLost) {
            Dev->DeviceLost = TRUE;
            return D3DDDIERR_DEVICEREMOVED;
        }
        return E_OUTOFMEMORY;
    }
    Bo->CpuPtr = lk.pData;
    Bo->Locked = TRUE;
    return S_OK;
}

static void UnlockBoLocal(VC7_UMD_DEVICE *Dev, VC7_UMD_BO *Bo)
{
    if (!Dev || !Bo || !Bo->Locked || !Bo->hAllocation || !Dev->KTCallbacks.pfnUnlock2Cb) {
        return;
    }
    D3DDDICB_UNLOCK2 ulk;
    memset(&ulk, 0, sizeof(ulk));
    ulk.hAllocation = Bo->hAllocation;
    (void)Dev->KTCallbacks.pfnUnlock2Cb(Dev->hRTDevice.handle, &ulk);
    Bo->CpuPtr = NULL;
    Bo->Locked = FALSE;
}

static void TrackPendingClear(VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res)
{
    if (!Dev || !Res) return;
    for (UINT32 i = 0u; i < Dev->PendingClearCount; ++i) {
        if (Dev->PendingClears[i] == Res) {
            return;
        }
    }
    if (Dev->PendingClearCount >= VC7_UMD_MAX_PENDING_CLEARS) {
        Vc7UmdFlushAllPendingClears(Dev);
    }
    if (Dev->PendingClearCount < VC7_UMD_MAX_PENDING_CLEARS) {
        Dev->PendingClears[Dev->PendingClearCount++] = Res;
    }
}

static void UntrackPendingClear(VC7_UMD_DEVICE *Dev, const VC7_UMD_RESOURCE *Res)
{
    if (!Dev || !Res) return;
    for (UINT32 i = 0u; i < Dev->PendingClearCount; ++i) {
        if (Dev->PendingClears[i] == Res) {
            Dev->PendingClears[i] = Dev->PendingClears[Dev->PendingClearCount - 1u];
            Dev->PendingClears[Dev->PendingClearCount - 1u] = NULL;
            Dev->PendingClearCount--;
            return;
        }
    }
}

static UINT32 EstimateQtsBytes(UINT32 Width, UINT32 Height, UINT32 RtCount, UINT32 SampleCount)
{
    UINT32 req = Vc7V3dEstimateMaxQtsBytes(Width, Height, RtCount, SampleCount);
    return (req > VC7_UMD_QTS_INIT_BYTES) ? req : VC7_UMD_QTS_INIT_BYTES;
}

static BOOL EnsureQtsCapacity(VC7_UMD_DEVICE *Dev, UINT32 ReqBytes)
{
    if (!Dev || ReqBytes == 0u) return FALSE;

    /* Lazy QmaBo (2 MB, backed by KMD 16 MB INT_OUTOMEM pool) on first TBDR pass */
    if (Dev->QmaBo.hAllocation == 0) {
        if (FAILED(Vc7UmdBoCreate(Dev, VC7_UMD_QMA_BO_BYTES, Vc7TierWriteCombined,
                                  0, FALSE, TRUE, &Dev->QmaBo))) {
            return FALSE;
        }
    }

    UINT32 wantBytes = (ReqBytes > VC7_UMD_QTS_INIT_BYTES) ? ReqBytes : VC7_UMD_QTS_INIT_BYTES;
    if (Dev->QtsBo.hAllocation != 0 && Dev->QtsBo.SizeBytes >= (UINT64)wantBytes) {
        return TRUE;
    }

    /* Close any open pass BEFORE flushing/rotating command ring slots */
    if (Dev->ActivePass.Active) {
        (void)Vc7UmdEndPass(Dev);
        if (Dev->QtsBo.hAllocation != 0 && Dev->QtsBo.SizeBytes >= (UINT64)wantBytes) {
            return TRUE;
        }
    }

    /* Grow QtsBo cleanly after retiring in-flight commands */
    if (Dev->QtsBo.hAllocation != 0) {
        (void)Vc7UmdFlushCommandStream(Dev, TRUE);
        Vc7UmdBoDestroy(Dev, &Dev->QtsBo);
    }
    UINT64 newSize = AlignUp64((UINT64)wantBytes, 4096ull);
    return SUCCEEDED(Vc7UmdBoCreate(Dev, newSize, Vc7TierWriteCombined, 0, FALSE, TRUE, &Dev->QtsBo));
}

static void ClampPacketTargetBytes(const VC7_UMD_RESOURCE *RtRes, UINT32 RtMip, VC7_CMD_PACKET *Pkt)
{
    if (!RtRes || !Pkt || Pkt->u.Cl.TargetGpuVa == 0ull) {
        return;
    }
    if (Pkt->u.Cl.TargetGpuVa < RtRes->Bo.GpuVa ||
        Pkt->u.Cl.TargetGpuVa >= RtRes->Bo.GpuVa + RtRes->Bo.SizeBytes) {
        return;
    }
    UINT64 maxAvail = (RtRes->Bo.GpuVa + RtRes->Bo.SizeBytes) - Pkt->u.Cl.TargetGpuVa;
    UINT64 exactSlice = 0ull;
    if (RtRes->IsLinear) {
        UINT32 rp = 0u, dp = 0u;
        ComputeLinearSubInfoLocal(RtRes, RtMip, 0u, NULL, &rp, &dp);
        exactSlice = (UINT64)dp;
    } else if (RtMip < RtRes->Layout.MipLevels) {
        exactSlice = (UINT64)RtRes->Layout.Slices[RtMip].SizeBytes;
    }
    UINT64 cap = (exactSlice > 0ull && exactSlice <= maxAvail) ? exactSlice : maxAvail;
    if (Pkt->u.Cl.TargetBytes > cap || Pkt->u.Cl.TargetBytes == 0ull) {
        Pkt->u.Cl.TargetBytes = cap;
    }
}

/* =========================================================================
 * Built-In GPU Blit / Solid-Clear Program Helpers
 * ========================================================================= */

typedef struct _VC7_BLIT_VERTEX {
    FLOAT x, y, z;
    FLOAT u, v;
} VC7_BLIT_VERTEX;

static VOID EnsureBuiltinStageKeys(VC7_UMD_DEVICE *Dev)
{
    if (!Dev || Dev->BuiltinKeysValid) {
        return;
    }
    Vc7UmdShaderCacheComputeStageKey(
        &Dev->ShaderCache, 0x53563756u,
        g_Vc7BuiltinBlitVsDxbc, (UINT32)sizeof(g_Vc7BuiltinBlitVsDxbc),
        &Dev->BuiltinBlitVsKey);
    Vc7UmdShaderCacheComputeStageKey(
        &Dev->ShaderCache, 0x53463756u,
        g_Vc7BuiltinBlitPsDxbc, (UINT32)sizeof(g_Vc7BuiltinBlitPsDxbc),
        &Dev->BuiltinBlitPsKey);
    Vc7UmdShaderCacheComputeStageKey(
        &Dev->ShaderCache, 0x53463756u,
        g_Vc7BuiltinClearPsDxbc, (UINT32)sizeof(g_Vc7BuiltinClearPsDxbc),
        &Dev->BuiltinClearPsKey);
    Dev->BuiltinKeysValid = TRUE;
}

static inline UINT32 HashVariantSlotIndex(
    const VC7_UMD_SHADER *Vs,
    const VC7_UMD_SHADER *Gs,
    const VC7_UMD_SHADER *Ps,
    const VC7_FS_COMPILE_KEY *Key)
{
    UINT64 vsWord = 0ull;
    UINT64 psWord = 0ull;
    UINT64 gsWord = 0ull;
    if (Vs) {
        if (Vs->StageKeyValid) memcpy(&vsWord, &Vs->StageKey, sizeof(vsWord));
        else vsWord = ((UINT64)(ULONG_PTR)Vs >> 4) * 0x9E3779B97F4A7C15ull;
    }
    if (Ps) {
        if (Ps->StageKeyValid) memcpy(&psWord, &Ps->StageKey, sizeof(psWord));
        else psWord = ((UINT64)(ULONG_PTR)Ps >> 4) * 0xBF58476D1CE4E5B9ull;
    }
    if (Gs) {
        if (Gs->StageKeyValid) memcpy(&gsWord, &Gs->StageKey, sizeof(gsWord));
        else gsWord = ((UINT64)(ULONG_PTR)Gs >> 4) * 0x94D049BB133111EBull;
    }
    UINT64 h = vsWord * 0x9E3779B97F4A7C15ull;
    h ^= (psWord + 0xBF58476D1CE4E5B9ull) * 0x94D049BB133111EBull;
    h ^= gsWord * 0xD6E8FEB86659FD93ull;

    UINT64 masks = (UINT64)Key->CbufMask |
                   ((UINT64)Key->SwapColorRbMask << 8) |
                   ((UINT64)Key->F32ColorRbMask << 16) |
                   ((UINT64)Key->Norm16Mask << 24) |
                   ((UINT64)Key->SnormMask << 32) |
                   ((UINT64)Key->AlphaOnlyMask << 40) |
                   (((UINT64)(Key->VaSwapRbMask ^ Key->SamplerIs32b)) << 48);
    h ^= masks * 0xD6E8FEB86659FD93ull;

    UINT64 blendAndFlags =
        (UINT64)(Key->IsPoints ? 1u : 0u) |
        ((UINT64)(Key->IsLines ? 1u : 0u) << 1) |
        ((UINT64)(Key->Msaa ? 1u : 0u) << 2) |
        ((UINT64)(Key->SampleAlphaToCoverage ? 1u : 0u) << 3) |
        ((UINT64)(Key->SoftwareBlend ? 1u : 0u) << 4) |
        ((UINT64)(Key->HasGs ? 1u : 0u) << 5) |
        ((UINT64)Key->Rt0Format << 8) |
        ((UINT64)Key->BlendColorOp << 16) |
        ((UINT64)Key->BlendSrcColor << 21) |
        ((UINT64)Key->BlendDstColor << 27) |
        ((UINT64)Key->BlendAlphaOp << 33) |
        ((UINT64)Key->BlendSrcAlpha << 38) |
        ((UINT64)Key->BlendDstAlpha << 44);
    h ^= blendAndFlags * 0xA0761D6478BD642Full;

    UINT64 imgLo = 0ull, imgHi = 0ull;
    memcpy(&imgLo, Key->ImageFormats, 8u);
    memcpy(&imgHi, Key->ImageFormats + 8, 8u);
    if ((imgLo | imgHi) != 0ull) {
        h ^= (imgLo * 0xE7037ED1A0B428DBull) ^ (imgHi * 0x8EBC6AF09C88C6E3ull);
    }

    h ^= h >> 30;
    h *= 0xBF58476D1CE4E5B9ull;
    h ^= h >> 27;
    h *= 0x94D049BB133111EBull;
    h ^= h >> 31;
    const UINT32 numSets = VC7_UMD_VARIANT_CACHE_SIZE / VC7_UMD_VARIANT_CACHE_WAYS;
    return (((UINT32)h) & (numSets - 1u)) * VC7_UMD_VARIANT_CACHE_WAYS;
}

static inline const VC7_PROG_CACHE_ENTRY *LookupVariantCache4Way(
    const VC7_UMD_DEVICE *Dev,
    const VC7_UMD_SHADER *Vs,
    const VC7_UMD_SHADER *Gs,
    const VC7_UMD_SHADER *Ps,
    const VC7_FS_COMPILE_KEY *Key,
    UINT32 *OutSetBase)
{
    UINT32 setBase = HashVariantSlotIndex(Vs, Gs, Ps, Key);
    if (OutSetBase) {
        *OutSetBase = setBase;
    }
    for (UINT32 w = 0u; w < VC7_UMD_VARIANT_CACHE_WAYS; ++w) {
        const VC7_SHADER_VARIANT_SLOT *s = &Dev->VariantCache[setBase + w];
        if (s->Prog != NULL &&
            s->Vs == Vs && s->Ps == Ps && s->Gs == Gs &&
            memcmp(&s->FsKey, Key, sizeof(*Key)) == 0) {
            return s->Prog;
        }
    }
    return NULL;
}

static const VC7_PROG_CACHE_ENTRY *GetBuiltinClearProgram(VC7_UMD_DEVICE *Dev, VC7_PIXEL_FORMAT RtFmt)
{
    if (!Dev) {
        return NULL;
    }
    if ((UINT32)RtFmt < VC7_UMD_BUILTIN_FMT_SLOTS) {
        const VC7_PROG_CACHE_ENTRY *fast = Dev->BuiltinClearProgFast[(UINT32)RtFmt];
        if (fast != NULL) {
            return fast;
        }
    }

    EnsureBuiltinStageKeys(Dev);
    VC7_FS_COMPILE_KEY key;
    memset(&key, 0, sizeof(key));
    key.CbufMask       = 1u;
    key.F32ColorRbMask = (IsFloat32PixelFormat(RtFmt) ||
                          IsPureIntPixelFormat(RtFmt) ||
                          IsNorm16PixelFormat(RtFmt)) ? 1u : 0u;
    key.Norm16Mask     = IsNorm16PixelFormat(RtFmt) ? 1u : 0u;
    key.SnormMask      = IsSnormPixelFormat(RtFmt) ? 1u : 0u;
    key.AlphaOnlyMask  = (RtFmt == VC7_FMT_A8_UNORM) ? 1u : 0u;
    key.SamplerIs32b   = 0xFFFFFFFFu;
    char errBuf[256] = { 0 };
    const VC7_PROG_CACHE_ENTRY *prog = Vc7UmdShaderCacheGetOrCompileGraphicsPrehashed(
        Dev,
        &Dev->BuiltinBlitVsKey, g_Vc7BuiltinBlitVsDxbc, (UINT32)sizeof(g_Vc7BuiltinBlitVsDxbc), NULL, 0u,
        NULL, NULL, 0u, NULL, 0u,
        &Dev->BuiltinClearPsKey, g_Vc7BuiltinClearPsDxbc, (UINT32)sizeof(g_Vc7BuiltinClearPsDxbc), NULL, 0u,
        &key, errBuf, sizeof(errBuf));
    if (prog && prog->Uploaded && (UINT32)RtFmt < VC7_UMD_BUILTIN_FMT_SLOTS) {
        Dev->BuiltinClearProgFast[(UINT32)RtFmt] = prog;
    }
    return prog;
}

static const VC7_PROG_CACHE_ENTRY *GetBuiltinBlitProgram(VC7_UMD_DEVICE *Dev, VC7_PIXEL_FORMAT RtFmt)
{
    if (!Dev) {
        return NULL;
    }
    if ((UINT32)RtFmt < VC7_UMD_BUILTIN_FMT_SLOTS) {
        const VC7_PROG_CACHE_ENTRY *fast = Dev->BuiltinBlitProgFast[(UINT32)RtFmt];
        if (fast != NULL) {
            return fast;
        }
    }

    EnsureBuiltinStageKeys(Dev);
    VC7_FS_COMPILE_KEY key;
    memset(&key, 0, sizeof(key));
    key.CbufMask       = 1u;
    key.F32ColorRbMask = (IsFloat32PixelFormat(RtFmt) ||
                          IsPureIntPixelFormat(RtFmt) ||
                          IsNorm16PixelFormat(RtFmt)) ? 1u : 0u;
    key.Norm16Mask     = IsNorm16PixelFormat(RtFmt) ? 1u : 0u;
    key.SnormMask      = IsSnormPixelFormat(RtFmt) ? 1u : 0u;
    key.AlphaOnlyMask  = (RtFmt == VC7_FMT_A8_UNORM) ? 1u : 0u;
    key.SamplerIs32b   = 0xFFFFFFFFu;
    char errBuf[256] = { 0 };
    const VC7_PROG_CACHE_ENTRY *prog = Vc7UmdShaderCacheGetOrCompileGraphicsPrehashed(
        Dev,
        &Dev->BuiltinBlitVsKey, g_Vc7BuiltinBlitVsDxbc, (UINT32)sizeof(g_Vc7BuiltinBlitVsDxbc), NULL, 0u,
        NULL, NULL, 0u, NULL, 0u,
        &Dev->BuiltinBlitPsKey, g_Vc7BuiltinBlitPsDxbc, (UINT32)sizeof(g_Vc7BuiltinBlitPsDxbc), NULL, 0u,
        &key, errBuf, sizeof(errBuf));
    if (prog && prog->Uploaded && (UINT32)RtFmt < VC7_UMD_BUILTIN_FMT_SLOTS) {
        Dev->BuiltinBlitProgFast[(UINT32)RtFmt] = prog;
    }
    return prog;
}

/* Emit a solid-color / depth / stencil quad directly into an already-open VC7_PASS_BUILDER */
static BOOL EmitQuadClearIntoPass(
    VC7_UMD_DEVICE *Dev,
    VC7_PASS_BUILDER *Pass,
    UINT32 RtW,
    UINT32 RtH,
    VC7_PIXEL_FORMAT RtFmt,
    const D3D10_DDI_RECT *Rect,
    BOOL WriteColor,
    const FLOAT Color[4],
    BOOL WriteDepth,
    FLOAT DepthVal,
    BOOL WriteStencil,
    UINT8 StencilVal)
{
    const VC7_PROG_CACHE_ENTRY *prog = GetBuiltinClearProgram(Dev, RtFmt);
    if (!prog || !Pass || !Pass->Arena) {
        return FALSE;
    }

    UINT32 x0 = 0u, y0 = 0u, x1 = RtW, y1 = RtH;
    if (Rect) {
        x0 = (Rect->left > 0) ? (UINT32)Rect->left : 0u;
        y0 = (Rect->top  > 0) ? (UINT32)Rect->top  : 0u;
        x1 = (Rect->right  > 0) ? (UINT32)Rect->right  : 0u;
        y1 = (Rect->bottom > 0) ? (UINT32)Rect->bottom : 0u;
        if (x1 > RtW) x1 = RtW;
        if (y1 > RtH) y1 = RtH;
        if (x0 >= x1 || y0 >= y1) {
            return TRUE;
        }
    }

    FLOAT z = WriteDepth ? Clamp01(DepthVal) : 0.0f;
    UINT32 vbVa = 0u;
    VC7_BLIT_VERTEX *verts = (VC7_BLIT_VERTEX *)Vc7V3dArenaAlloc(
        Pass->Arena, 4u * sizeof(VC7_BLIT_VERTEX), 64u, &vbVa);
    if (!verts) {
        return FALSE;
    }
    FLOAT nx0 = (2.0f * (FLOAT)x0 / (FLOAT)RtW) - 1.0f;
    FLOAT nx1 = (2.0f * (FLOAT)x1 / (FLOAT)RtW) - 1.0f;
    FLOAT ny0 = 1.0f - (2.0f * (FLOAT)y0 / (FLOAT)RtH);
    FLOAT ny1 = 1.0f - (2.0f * (FLOAT)y1 / (FLOAT)RtH);

    verts[0] = { nx0, ny0, z, 0.0f, 0.0f };
    verts[1] = { nx1, ny0, z, 1.0f, 0.0f };
    verts[2] = { nx0, ny1, z, 0.0f, 1.0f };
    verts[3] = { nx1, ny1, z, 1.0f, 1.0f };

    UINT32 cbVa = 0u;
    FLOAT *cb = (FLOAT *)Vc7V3dArenaAlloc(Pass->Arena, 16u, 64u, &cbVa);
    if (!cb) {
        return FALSE;
    }
    if (Color) {
        cb[0] = Color[0]; cb[1] = Color[1]; cb[2] = Color[2]; cb[3] = Color[3];
    } else {
        cb[0] = cb[1] = cb[2] = cb[3] = 0.0f;
    }

    VC7_DRAW_CALL draw;
    memset(&draw, 0, sizeof(draw));
    draw.Program        = &prog->Graphics;
    draw.CoordCodeGpuVa = prog->CoordCodeGpuVa;
    draw.VsCodeGpuVa    = prog->VsCodeGpuVa;
    draw.FsCodeGpuVa    = prog->FsCodeGpuVa;

    draw.Viewport.TopLeftX    = 0.0f;
    draw.Viewport.TopLeftY    = 0.0f;
    draw.Viewport.Width       = (FLOAT)RtW;
    draw.Viewport.Height      = (FLOAT)RtH;
    draw.Viewport.MinDepth    = 0.0f;
    draw.Viewport.MaxDepth    = 1.0f;
    draw.Viewport.FlipYForD3d = true;

    draw.Scissor.Left   = x0;
    draw.Scissor.Top    = y0;
    draw.Scissor.Right  = x1;
    draw.Scissor.Bottom = y1;

    draw.Raster.CullMode          = VC7_CULL_NONE;
    draw.Raster.DepthClipEnable   = true;
    draw.Raster.MultisampleEnable = Pass->Msaa4x;
    draw.HasSampleMask            = true;
    draw.SampleMask               = 0xFu;

    if (WriteColor) {
        draw.Blend.Enabled            = false;
        draw.Blend.WriteMask          = 0xFu;
        draw.Blend.DisableColorWrites = false;
    } else {
        /* BD-07: Use native V3D COLOR_WRITE_MASKS across all bound MRTs (0 TLB color blend/RMW) */
        draw.Blend.Enabled            = false;
        draw.Blend.WriteMask          = 0u;
        draw.Blend.DisableColorWrites = true;
        if (Pass->RtCount > 1u && Pass->RtCount <= VC7_MAX_RENDER_TARGETS) {
            draw.MrtCount = Pass->RtCount;
            for (UINT32 ri = 0u; ri < Pass->RtCount; ++ri) {
                draw.MrtBlends[ri].Enabled            = false;
                draw.MrtBlends[ri].WriteMask          = 0u;
                draw.MrtBlends[ri].DisableColorWrites = true;
            }
        }
    }

    draw.Depth.DepthTestEnable  = WriteDepth ? true : false;
    draw.Depth.DepthWriteEnable = WriteDepth ? true : false;
    draw.Depth.DepthFunc        = VC7_CMP_ALWAYS;
    if (WriteStencil) {
        draw.Depth.StencilEnable     = true;
        draw.Depth.StencilReadMask   = 0xFFu;
        draw.Depth.StencilWriteMask  = 0xFFu;
        draw.Depth.StencilRef        = StencilVal;
        draw.Depth.Front.Func        = VC7_CMP_ALWAYS;
        draw.Depth.Front.FailOp      = VC7_SOP_REPLACE;
        draw.Depth.Front.DepthFailOp = VC7_SOP_REPLACE;
        draw.Depth.Front.PassOp      = VC7_SOP_REPLACE;
        draw.Depth.Back              = draw.Depth.Front;
    }

    draw.AttrCount = 2u;
    draw.Attrs[0].Location        = 0u;
    draw.Attrs[0].BufferGpuVa     = vbVa;
    draw.Attrs[0].BufferSizeBytes = 4u * sizeof(VC7_BLIT_VERTEX);
    draw.Attrs[0].OffsetBytes     = 0u;
    draw.Attrs[0].StrideBytes     = sizeof(VC7_BLIT_VERTEX);
    draw.Attrs[0].Format          = VC7_VFMT_R32G32B32_FLOAT;
    draw.Attrs[1].Location        = 1u;
    draw.Attrs[1].BufferGpuVa     = vbVa;
    draw.Attrs[1].BufferSizeBytes = 4u * sizeof(VC7_BLIT_VERTEX);
    draw.Attrs[1].OffsetBytes     = 12u;
    draw.Attrs[1].StrideBytes     = sizeof(VC7_BLIT_VERTEX);
    draw.Attrs[1].Format          = VC7_VFMT_R32G32_FLOAT;

    draw.FsBindings.UboGpuVa[0] = cbVa;
    draw.FsBindings.UboSize[0]  = 16u;

    draw.Topology           = VC7_PRIM_TRIANGLE_STRIP;
    draw.Indexed            = false;
    draw.IndexOrVertexCount = 4u;
    draw.InstanceCount      = 1u;

    if (Pass == &Dev->ActivePass.Builder) {
        Dev->ActivePass.ScratchDrawValid = FALSE;
        if (WriteDepth || WriteStencil) {
            Dev->ActivePass.DsRead    = TRUE;
            Dev->ActivePass.DsWritten = TRUE;
        }
    }
    return Vc7V3dPassEmitDraw(Pass, &draw) ? TRUE : FALSE;
}

/* =========================================================================
 * Cached UifShadow Atlas Sub-Box Tracking &Rule 3 Linear -> UIF Shadow Refresh
 * ========================================================================= */

extern "C" VOID Vc7UmdLinkDirtyUifShadow(VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res)
{
    if (!Dev || !Res || Res->InDirtyUifShadowList) {
        return;
    }
    Res->DirtyUifShadowPrev = NULL;
    Res->DirtyUifShadowNext = Dev->DirtyUifShadowHead;
    if (Dev->DirtyUifShadowHead) {
        Dev->DirtyUifShadowHead->DirtyUifShadowPrev = Res;
    }
    Dev->DirtyUifShadowHead   = Res;
    Res->InDirtyUifShadowList = TRUE;
}

extern "C" VOID Vc7UmdUnlinkDirtyUifShadow(VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res)
{
    if (!Dev || !Res || !Res->InDirtyUifShadowList) {
        return;
    }
    if (Res->DirtyUifShadowPrev) {
        Res->DirtyUifShadowPrev->DirtyUifShadowNext = Res->DirtyUifShadowNext;
    } else if (Dev->DirtyUifShadowHead == Res) {
        Dev->DirtyUifShadowHead = Res->DirtyUifShadowNext;
    }
    if (Res->DirtyUifShadowNext) {
        Res->DirtyUifShadowNext->DirtyUifShadowPrev = Res->DirtyUifShadowPrev;
    }
    Res->DirtyUifShadowPrev   = NULL;
    Res->DirtyUifShadowNext   = NULL;
    Res->InDirtyUifShadowList = FALSE;
}

static BOOL FlushSingleUifShadowBands(VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res)
{
    if (!Dev || !Res || !Res->UifShadow || Res->UifShadowBytes == 0u || Res->UifShadowDirtyMask == 0ull) {
        return FALSE;
    }
    if (FAILED(LockBoLocal(Dev, &Res->Bo)) || !Res->Bo.CpuPtr) {
        return FALSE;
    }
    const UINT64 mask      = Res->UifShadowDirtyMask;
    const UINT32 bandBytes = AlignUp32((Res->UifShadowBytes + 63u) / 64u, 64u);
    BOOL wrote             = FALSE;
    UINT32 bit             = 0u;
    while (bit < 64u && (mask >> bit) != 0ull) {
        while (bit < 64u && ((mask >> bit) & 1ull) == 0ull) {
            ++bit;
        }
        UINT32 runStart = bit;
        while (bit < 64u && ((mask >> bit) & 1ull) != 0ull) {
            ++bit;
        }
        UINT32 start = (runStart * bandBytes) & ~63u;
        UINT32 end   = AlignUp32(bit * bandBytes, 64u);
        if (end > Res->UifShadowBytes) {
            end = Res->UifShadowBytes;
        }
        if (end > start) {
            memcpy((UINT8 *)Res->Bo.CpuPtr + start, Res->UifShadow + start, end - start);
            wrote = TRUE;
        }
    }
    if (wrote) {
        Res->KeepBoLocked = TRUE;
    }
    Res->UifShadowDirtyMask = 0ull;
    return wrote;
}

extern "C" VOID Vc7UmdFlushDirtyUifShadows(VC7_UMD_DEVICE *Dev)
{
    if (!Dev || !Dev->DirtyUifShadowHead) {
        return;
    }
    BOOL wroteAny = FALSE;
    while (Dev->DirtyUifShadowHead != NULL) {
        VC7_UMD_RESOURCE *r = Dev->DirtyUifShadowHead;
        Vc7UmdUnlinkDirtyUifShadow(Dev, r);
        if (FlushSingleUifShadowBands(Dev, r)) {
            wroteAny = TRUE;
        } else {
            r->UifShadowDirtyMask = 0ull;
        }
    }
    if (wroteAny) {
        DrawWcBarrier();
    }
}

extern "C" VOID Vc7UmdDropUifShadow(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_RESOURCE *Res,
    BOOL FlushPendingFirst)
{
    if (!Res) {
        return;
    }
    if (FlushPendingFirst && Dev && FlushSingleUifShadowBands(Dev, Res)) {
        DrawWcBarrier();
    }
    if (Dev) {
        Vc7UmdUnlinkDirtyUifShadow(Dev, Res);
    }
    if (Res->UifShadow) {
        HeapFree(GetProcessHeap(), 0, Res->UifShadow);
        Res->UifShadow = NULL;
    }
    Res->UifShadowBytes     = 0u;
    Res->UifShadowDirtyMask = 0ull;
}

static void ExpandUifShadowDirtyBox(
    VC7_UMD_RESOURCE *Res,
    UINT32 Bx0,
    UINT32 By0,
    UINT32 Bx1,
    UINT32 By1)
{
    if (!Res || !Res->UifShadow || Res->UifShadowBytes == 0u) {
        return;
    }
    const VC7_IMAGE_SLICE *sl = &Res->Layout.Slices[0];
    UINT32 start = 0u;
    UINT32 end   = Res->UifShadowBytes;
    if (Bx0 == 0u && By0 == 0u && Bx1 >= Res->Width && By1 >= Res->Height) {
        Res->UifShadowDirtyMask = ~0ull;
        return;
    }
    if (sl->Tiling == VC7_TILING_RASTER) {
        start = By0 * sl->Stride;
        end   = By1 * sl->Stride;
    } else if ((sl->Tiling == VC7_TILING_UIF_NO_XOR || sl->Tiling == VC7_TILING_UIF_XOR) &&
               sl->PaddedHeightUifBlocks > 0u && Res->Layout.Cpp > 0u && Bx1 > Bx0 && By1 > By0) {
        UINT32 uifBlockH = sl->PaddedHeight / sl->PaddedHeightUifBlocks;
        UINT32 denom     = uifBlockH * Res->Layout.Cpp;
        UINT32 uifBlockW = (denom > 0u) ? (256u / denom) : 0u;
        if (uifBlockH > 0u && uifBlockW > 0u) {
            UINT32 mbH      = sl->PaddedHeightUifBlocks;
            UINT32 groupMin = (Bx0 / uifBlockW) >> 2;
            UINT32 groupMax = ((Bx1 - 1u) / uifBlockW) >> 2;
            if (groupMin == groupMax && sl->Tiling == VC7_TILING_UIF_NO_XOR) {
                UINT32 mbYMin = By0 / uifBlockH;
                UINT32 mbYMax = (By1 - 1u) / uifBlockH;
                start = (groupMin * mbH + mbYMin) * 1024u;
                end   = (groupMin * mbH + mbYMax + 1u) * 1024u;
            } else {
                start = groupMin * mbH * 1024u;
                end   = (groupMax + 1u) * mbH * 1024u;
            }
        }
    }
    if (end > Res->UifShadowBytes) {
        end = Res->UifShadowBytes;
    }
    if (start >= end) {
        return;
    }
    UINT32 bandBytes = AlignUp32((Res->UifShadowBytes + 63u) / 64u, 64u);
    UINT32 b0        = start / bandBytes;
    UINT32 b1        = (end - 1u) / bandBytes;
    if (b0 > 63u) b0 = 63u;
    if (b1 > 63u) b1 = 63u;
    UINT32 count     = b1 - b0 + 1u;
    UINT64 bits      = (count >= 64u) ? ~0ull : (((1ull << count) - 1ull) << b0);
    Res->UifShadowDirtyMask |= bits;
}

static BOOL CanRefreshLinearShadowDuringActivePass(
    const VC7_UMD_DEVICE *Dev,
    const VC7_UMD_RESOURCE *Res)
{
    if (!Dev || !Res || !Res->IsLinear || !Dev->RingInitialized) {
        return FALSE;
    }
    if (Dev->Ring[Dev->CurRingSlot].PacketCount + 3u >= VC7_CMD_MAX_PACKETS) {
        return FALSE;
    }
    if (Res->Dimension == D3D10DDIRESOURCE_TEXTURE3D ||
        Res->MipLevels != 1u || Res->ArraySize != 1u ||
        Res->BcFormat != (VC7_BC_FORMAT)0 ||
        Res->Width == 0u || Res->Width > 16384u ||
        Res->Height == 0u || Res->Height > 16384u) {
        return FALSE;
    }
    if (Res->Bo.Tier == Vc7TierCachedReadback) {
        UINT64 doneFence = Dev->pFenceCpuVa ? *(volatile UINT64 *)Dev->pFenceCpuVa : 0ull;
        return (Res->LastWriteFence <= doneFence) ? TRUE : FALSE;
    }
    if (Vc7UmdIsPlanarYuvFormat(Res->DxgiFormat)) {
        UINT32 p0Cpp = (Res->DxgiFormat == DXGI_FORMAT_P010) ? 2u : 1u;
        UINT32 p1Cpp = (Res->DxgiFormat == DXGI_FORMAT_P010) ? 4u : 2u;
        UINT32 cw    = (Res->Width + 1u) / 2u;
        return (Res->Width >= 2u && Res->Height >= 2u &&
                (Res->RowPitch % p0Cpp) == 0u && (Res->RowPitch / p0Cpp) >= Res->Width &&
                (Res->Plane1PitchBytes % p1Cpp) == 0u && (Res->Plane1PitchBytes / p1Cpp) >= cw)
                   ? TRUE : FALSE;
    }
    UINT32 bpp = Vc7UmdDxgiFormatBpp(Res->DxgiFormat);
    if (bpp == 0u) bpp = 4u;
    if (Res->DxgiFormat == DXGI_FORMAT_YUY2) {
        return ((Res->RowPitch & 3u) == 0u && Res->RowPitch >= (((Res->Width + 1u) / 2u) * 4u)) ? TRUE : FALSE;
    }
    return ((bpp == 1u || bpp == 2u || bpp == 4u) &&
            (Res->RowPitch % bpp) == 0u &&
            (Res->RowPitch / bpp) >= Res->Width)
               ? TRUE : FALSE;
}

static BOOL EnsureLinearResourceShadowUif(VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res)
{
    if (!Dev || !Res || !Res->IsLinear) {
        return FALSE;
    }
    if (Res->LinearBoStaleFromUif && Res->ShadowUifValid) {
        Res->ShadowUifDirty = FALSE;
        return TRUE;
    }

    Vc7UmdMaterializePendingClear(Dev, Res);
    Vc7UmdEndPassIfReferencing(Dev, Res);

    const UINT kCrossProcShareMask =
        D3D10_DDI_RESOURCE_MISC_SHARED | 0x100u | 0x800u | 0x1000u | 0x2000u;
    if ((Res->IsOpened || (Res->MiscFlags & kCrossProcShareMask) != 0u) &&
        Res->ShadowUifRefreshedSeq != (Dev->NextFenceValue + 1ull)) {
        Res->ShadowUifDirty = TRUE;
    }

    if (Res->ShadowUifValid && !Res->ShadowUifDirty) {
        return TRUE;
    }

    if (Dev->ActivePass.Active) {
        if (!CanRefreshLinearShadowDuringActivePass(Dev, Res)) {
            if (Res->ShadowUifValid) {
                return TRUE;
            }
            (void)Vc7UmdEndPass(Dev);
        } else if (Res->ShadowUifValid && Res->ShadowUifLastReadFence == (Dev->NextFenceValue + 1ull)) {
            /* Earlier draw in ActivePass sampled the previous ShadowUifBo; rotate to a pooled
             * ShadowUifBo so pre-pass TFU DMA refreshes the new BO without closing ActivePass! */
            Vc7UmdBoReleasePooled(Dev, &Res->ShadowUifBo, 0u, Res->ShadowUifLastReadFence);
            Res->ShadowUifValid         = FALSE;
            Res->ShadowUifLastReadFence = 0ull;
        }
    }

    BOOL isPlanarYuv = Vc7UmdIsPlanarYuvFormat(Res->DxgiFormat);
    if (!Res->ShadowUifValid) {
        BOOL is3D = (Res->Dimension == D3D10DDIRESOURCE_TEXTURE3D) ? TRUE : FALSE;
        if (isPlanarYuv) {
            VC7_PIXEL_FORMAT p0Fmt = (Res->DxgiFormat == DXGI_FORMAT_P010) ? VC7_FMT_R16_UNORM : VC7_FMT_R8_UNORM;
            VC7_PIXEL_FORMAT p1Fmt = (Res->DxgiFormat == DXGI_FORMAT_P010) ? VC7_FMT_R16G16_UNORM : VC7_FMT_R8G8_UNORM;
            UINT32 cw = (Res->Width + 1u) / 2u;
            UINT32 ch = (Res->Height + 1u) / 2u;
            UINT32 shadowLayers = Res->ShadowUifSingleSlice ? 1u : Res->ArraySize;
            if (!Vc7V3dComputeImageLayout3DMsaa(
                    Res->Width, Res->Height, 1u, 1u, shadowLayers, false, false, 1u,
                    p0Fmt, true, &Res->ShadowUifLayout) ||
                !Vc7V3dComputeImageLayout3DMsaa(
                    cw, ch, 1u, 1u, shadowLayers, false, false, 1u,
                    p1Fmt, true, &Res->ShadowPlane1UifLayout)) {
                return FALSE;
            }
            Res->ShadowPlane1OffsetBytes = AlignUp32(Res->ShadowUifLayout.TotalBytes, 4096u);
            UINT64 totalShadow = AlignUp64(
                (UINT64)Res->ShadowPlane1OffsetBytes + (UINT64)Res->ShadowPlane1UifLayout.TotalBytes,
                4096ull);
            if (FAILED(Vc7UmdBoCreate(Dev, totalShadow, Vc7TierWriteCombined, 0,
                                      Res->ShadowUifSingleSlice ? FALSE : TRUE, FALSE, &Res->ShadowUifBo))) {
                return FALSE;
            }
        } else {
            UINT32 shadowW = (Res->DxgiFormat == DXGI_FORMAT_YUY2) ? ((Res->Width + 1u) / 2u) : Res->Width;
            if (!Vc7V3dComputeImageLayout3DMsaa(
                    shadowW, Res->Height, Res->Depth, Res->MipLevels,
                    Res->ArraySize, Res->IsCube ? true : false,
                    is3D ? true : false, 1u,
                    Res->InternalFormat, true, &Res->ShadowUifLayout)) {
                return FALSE;
            }
            if (FAILED(Vc7UmdBoCreate(
                    Dev, AlignUp64((UINT64)Res->ShadowUifLayout.TotalBytes, 4096ull),
                    Vc7TierWriteCombined, 0, TRUE, FALSE, &Res->ShadowUifBo))) {
                return FALSE;
            }
        }
        Res->ShadowUifValid        = TRUE;
        Res->ShadowUifDirty        = TRUE;
        Res->ShadowUifRefreshedSeq = 0ull;
    }

    BOOL is3D   = (Res->Dimension == D3D10DDIRESOURCE_TEXTURE3D) ? TRUE : FALSE;
    UINT32 layers = is3D ? 1u : Res->ArraySize;
    UINT32 bpp    = Vc7UmdDxgiFormatBpp(Res->DxgiFormat);
    if (bpp == 0u) bpp = 4u;

    if (Res->Bo.Tier == Vc7TierCachedReadback) {
        /* Direct 11 GB/s cached CPU read -> NEON UIF tile store (zero WC reads!) */
        if (Res->LastWriteFence > 0ull) {
            (void)Vc7UmdWaitFenceValue(Dev, Res->LastWriteFence);
        }
        BOOL boWasLocked = Res->Bo.Locked;
        if (FAILED(LockBoLocal(Dev, &Res->Bo))) return FALSE;
        if (FAILED(LockBoLocal(Dev, &Res->ShadowUifBo))) {
            if (!boWasLocked && !Res->KeepBoLocked && Res->MapRefCount == 0u) {
                UnlockBoLocal(Dev, &Res->Bo);
            }
            return FALSE;
        }
        if (isPlanarYuv) {
            UINT8 *p0Dst = (UINT8 *)Res->ShadowUifBo.CpuPtr;
            UINT8 *p1Dst = p0Dst + Res->ShadowPlane1OffsetBytes;
            for (UINT32 l = 0u; l < layers; ++l) {
                UINT64 sliceBase = (UINT64)l * (UINT64)Res->DepthPitch;
                const UINT8 *srcY  = (const UINT8 *)Res->Bo.CpuPtr + sliceBase;
                const UINT8 *srcUV = srcY + Res->Plane1OffsetBytes;
                Vc7V3dUploadTiledLayer(p0Dst, &Res->ShadowUifLayout, 0u, l, srcY, Res->RowPitch);
                Vc7V3dUploadTiledLayer(p1Dst, &Res->ShadowPlane1UifLayout, 0u, l, srcUV, Res->Plane1PitchBytes);
            }
        } else if (is3D) {
            for (UINT32 m = 0u; m < Res->MipLevels; ++m) {
                UINT64 subOff = 0ull;
                UINT32 rp = 0u, dp = 0u;
                ComputeLinearSubInfoLocal(Res, m, 0u, &subOff, &rp, &dp);
                UINT32 md = MinifyDim(Res->Depth, m);
                for (UINT32 z = 0u; z < md; ++z) {
                    Vc7V3dUploadTiledLayer(
                        Res->ShadowUifBo.CpuPtr, &Res->ShadowUifLayout, m, z,
                        (const UINT8 *)Res->Bo.CpuPtr + subOff + (SIZE_T)z * dp, rp);
                }
            }
        } else if (Res->MipLevels == 1u && layers == 1u && bpp == 4u) {
            UINT64 subOff = 0ull;
            UINT32 rp = 0u, dp = 0u;
            ComputeLinearSubInfoLocal(Res, 0u, 0u, &subOff, &rp, &dp);
            bool forceFull = (Res->ShadowUifRefreshedSeq == 0ull);
            SIZE_T needMir = (SIZE_T)Res->Width * 4u * (SIZE_T)Res->Height;
            if ((Res->IsOpened || Res->IsShared) && needMir > 0 && needMir <= (32u * 1024u * 1024u)) {
                if (!Res->ShadowLinearMirror || Res->ShadowLinearMirrorBytes < needMir) {
                    if (Res->ShadowLinearMirror) {
                        HeapFree(GetProcessHeap(), 0, Res->ShadowLinearMirror);
                    }
                    Res->ShadowLinearMirror      = (UINT8 *)HeapAlloc(GetProcessHeap(), 0, needMir);
                    Res->ShadowLinearMirrorBytes = Res->ShadowLinearMirror ? needMir : 0;
                    forceFull                    = true;
                }
            }
            Vc7V3dUploadTiledLayerIncremental(
                Res->ShadowUifBo.CpuPtr, &Res->ShadowUifLayout, 0u, 0u,
                (const UINT8 *)Res->Bo.CpuPtr + subOff, rp,
                Res->ShadowLinearMirror, forceFull);
        } else {
            for (UINT32 l = 0u; l < layers; ++l) {
                for (UINT32 m = 0u; m < Res->MipLevels; ++m) {
                    UINT64 subOff = 0ull;
                    UINT32 rp = 0u, dp = 0u;
                    ComputeLinearSubInfoLocal(Res, m, l, &subOff, &rp, &dp);
                    Vc7V3dUploadTiledLayer(
                        Res->ShadowUifBo.CpuPtr, &Res->ShadowUifLayout, m, l,
                        (const UINT8 *)Res->Bo.CpuPtr + subOff, rp);
                }
            }
        }
        DrawWcBarrier();
        UnlockBoLocal(Dev, &Res->ShadowUifBo);
        if (!boWasLocked && !Res->IsOpened && !Res->IsShared &&
            !Res->KeepBoLocked && Res->MapRefCount == 0u) {
            UnlockBoLocal(Dev, &Res->Bo);
        }
    } else if (isPlanarYuv && !is3D && Res->MipLevels == 1u && layers == 1u &&
               Res->Width >= 2u && Res->Width <= 16384u &&
               Res->Height >= 2u && Res->Height <= 16384u &&
               Res->ShadowUifLayout.Slices[0].Tiling >= VC7_TILING_LINEARTILE &&
               Res->ShadowUifLayout.Slices[0].Tiling <= VC7_TILING_UIF_XOR &&
               Res->ShadowPlane1UifLayout.Slices[0].Tiling >= VC7_TILING_LINEARTILE &&
               Res->ShadowPlane1UifLayout.Slices[0].Tiling <= VC7_TILING_UIF_XOR) {
        /* Zero-stall V3D 7.1 Hardware TFU RASTER -> UIF conversion for NV12 & P010 planes
         * (matches MIT Mesa 26.3.2 v3dx_tfu.c: R8=0, R16F=16, R32F=29; zero tmpCached BO,
         * zero VC7_CMD_FLAG_DST_CACHED DPC cost, zero synchronous CPU wait!). */
        const UINT32 p0Cpp = (Res->DxgiFormat == DXGI_FORMAT_P010) ? 2u : 1u;
        const UINT32 p1Cpp = (Res->DxgiFormat == DXGI_FORMAT_P010) ? 4u : 2u;
        const UINT32 cw    = (Res->Width + 1u) / 2u;
        const UINT32 ch    = (Res->Height + 1u) / 2u;
        if ((Res->RowPitch % p0Cpp) != 0u || (Res->RowPitch / p0Cpp) < Res->Width ||
            (Res->Plane1PitchBytes % p1Cpp) != 0u || (Res->Plane1PitchBytes / p1Cpp) < cw) {
            return FALSE;
        }

        const UINT32 dstTiling0 = Res->ShadowUifLayout.Slices[0].Tiling;
        const UINT32 iocFmt0    = 3u + (dstTiling0 - VC7_TILING_LINEARTILE);
        const UINT32 iocStride0 = (dstTiling0 >= VC7_TILING_UIF_NO_XOR)
            ? Res->ShadowUifLayout.Slices[0].PaddedHeightUifBlocks : 0u;

        VC7_CMD_PACKET pktY;
        memset(&pktY, 0, sizeof(pktY));
        pktY.Opcode                       = Vc7CmdTfuBlit;
        pktY.Flags                        = 0u;
        pktY.SizeBytes                    = sizeof(pktY);
        pktY.u.TfuBlit.SrcGpuVa           = Res->Bo.GpuVa;
        pktY.u.TfuBlit.DstGpuVa           = Res->ShadowUifBo.GpuVa;
        pktY.u.TfuBlit.WidthPx            = Res->Width;
        pktY.u.TfuBlit.HeightPx           = Res->Height;
        pktY.u.TfuBlit.SrcPitchBytes      = (Res->RowPitch / p0Cpp) * 4u;
        pktY.u.TfuBlit.DstPitchBytes      = Res->Width * 4u;
        pktY.u.TfuBlit.IcfgFormat         = (p0Cpp == 2u) ? ((16u << 16) | 1u) : 1u; /* R16F or R8=0 + IOC */
        pktY.u.TfuBlit.IocFormat          = (iocFmt0 << 12) | (iocStride0 << 16);
        pktY.u.TfuBlit.SrcBytesOverride   = (UINT64)(Res->Height - 1u) * (UINT64)Res->RowPitch +
                                            (UINT64)Res->Width * (UINT64)p0Cpp;
        pktY.u.TfuBlit.DstBytesOverride   = Res->ShadowUifLayout.TotalBytes;

        const UINT32 dstTiling1 = Res->ShadowPlane1UifLayout.Slices[0].Tiling;
        const UINT32 iocFmt1    = 3u + (dstTiling1 - VC7_TILING_LINEARTILE);
        const UINT32 iocStride1 = (dstTiling1 >= VC7_TILING_UIF_NO_XOR)
            ? Res->ShadowPlane1UifLayout.Slices[0].PaddedHeightUifBlocks : 0u;

        VC7_CMD_PACKET pktUV;
        memset(&pktUV, 0, sizeof(pktUV));
        pktUV.Opcode                       = Vc7CmdTfuBlit;
        pktUV.Flags                        = 0u;
        pktUV.SizeBytes                    = sizeof(pktUV);
        pktUV.u.TfuBlit.SrcGpuVa           = Res->Bo.GpuVa + Res->Plane1OffsetBytes;
        pktUV.u.TfuBlit.DstGpuVa           = Res->ShadowUifBo.GpuVa + Res->ShadowPlane1OffsetBytes;
        pktUV.u.TfuBlit.WidthPx            = cw;
        pktUV.u.TfuBlit.HeightPx           = ch;
        pktUV.u.TfuBlit.SrcPitchBytes      = (Res->Plane1PitchBytes / p1Cpp) * 4u;
        pktUV.u.TfuBlit.DstPitchBytes      = cw * 4u;
        pktUV.u.TfuBlit.IcfgFormat         = (p1Cpp == 4u) ? ((29u << 16) | 1u) : ((16u << 16) | 1u); /* R32F or R16F + IOC */
        pktUV.u.TfuBlit.IocFormat          = (iocFmt1 << 12) | (iocStride1 << 16);
        pktUV.u.TfuBlit.SrcBytesOverride   = (UINT64)(ch - 1u) * (UINT64)Res->Plane1PitchBytes +
                                             (UINT64)cw * (UINT64)p1Cpp;
        pktUV.u.TfuBlit.DstBytesOverride   = Res->ShadowPlane1UifLayout.TotalBytes;

        if (FAILED(Vc7UmdAppendPacket(Dev, &pktY)) ||
            FAILED(Vc7UmdAppendPacket(Dev, &pktUV))) {
            return FALSE;
        }
        UINT64 pendingFence = Dev->NextFenceValue + 1ull;
        Res->LastReadFence  = pendingFence;
    } else if (!is3D && Res->MipLevels == 1u && layers == 1u &&
               (bpp == 1u || bpp == 2u || bpp == 4u || Res->DxgiFormat == DXGI_FORMAT_YUY2) &&
               Res->BcFormat == (VC7_BC_FORMAT)0 &&
               Res->Width > 0u && Res->Width <= 16384u &&
               Res->Height > 0u && Res->Height <= 16384u &&
               ((Res->DxgiFormat == DXGI_FORMAT_YUY2)
                    ? ((Res->RowPitch & 3u) == 0u && Res->RowPitch >= (((Res->Width + 1u) / 2u) * 4u))
                    : ((Res->RowPitch % bpp) == 0u && (Res->RowPitch / bpp) >= Res->Width)) &&
               Res->ShadowUifLayout.Slices[0].Tiling >= VC7_TILING_LINEARTILE &&
               Res->ShadowUifLayout.Slices[0].Tiling <= VC7_TILING_UIF_XOR) {
        /* Zero-stall V3D 7.1 Hardware TFU RASTER -> UIF conversion directly in command stream
         * for 1bpp (R8/A8), 2bpp (RG8/R16), 4bpp (RGBA8/BGRA8), and YUY2 (0 BO alloc, 0 CPU wait!). */
        BOOL isYuy2      = (Res->DxgiFormat == DXGI_FORMAT_YUY2);
        UINT32 tfuW      = isYuy2 ? ((Res->Width + 1u) / 2u) : Res->Width;
        UINT32 dstTiling = Res->ShadowUifLayout.Slices[0].Tiling;
        UINT32 iocFmt    = 3u + (dstTiling - VC7_TILING_LINEARTILE); /* V3D71_TFU_IOC_FORMAT_LINEARTILE..UIF_XOR */
        UINT32 iocStride = (dstTiling >= VC7_TILING_UIF_NO_XOR)
            ? Res->ShadowUifLayout.Slices[0].PaddedHeightUifBlocks
            : 0u;
        UINT32 icfgFmt   = (isYuy2 || bpp == 4u) ? 0u : ((bpp == 2u) ? ((16u << 16) | 1u) : 1u);

        VC7_CMD_PACKET pkt;
        memset(&pkt, 0, sizeof(pkt));
        pkt.Opcode                       = Vc7CmdTfuBlit;
        pkt.Flags                        = 0u;
        pkt.SizeBytes                    = sizeof(pkt);
        pkt.u.TfuBlit.SrcGpuVa           = Res->Bo.GpuVa;
        pkt.u.TfuBlit.DstGpuVa           = Res->ShadowUifBo.GpuVa;
        pkt.u.TfuBlit.WidthPx            = tfuW;
        pkt.u.TfuBlit.HeightPx           = Res->Height;
        pkt.u.TfuBlit.SrcPitchBytes      = isYuy2 ? Res->RowPitch : ((Res->RowPitch / bpp) * 4u);
        pkt.u.TfuBlit.DstPitchBytes      = tfuW * 4u;
        pkt.u.TfuBlit.IcfgFormat         = icfgFmt;
        pkt.u.TfuBlit.IocFormat          = (iocFmt << 12) | (iocStride << 16);
        pkt.u.TfuBlit.SrcBytesOverride   = (!isYuy2 && bpp < 4u)
            ? ((UINT64)(Res->Height - 1u) * (UINT64)Res->RowPitch + (UINT64)Res->Width * (UINT64)bpp)
            : 0ull;
        pkt.u.TfuBlit.DstBytesOverride   = Res->ShadowUifLayout.TotalBytes;
        if (FAILED(Vc7UmdAppendPacket(Dev, &pkt))) {
            return FALSE;
        }
        UINT64 pendingFence = Dev->NextFenceValue + 1ull;
        Res->LastReadFence  = pendingFence;
    } else {
        /* WC Linear source -> GPU TFU DMA into transient Tier-3 Cached BO -> NEON UIF store */
        VC7_UMD_BO tmpCached;
        memset(&tmpCached, 0, sizeof(tmpCached));
        UINT64 copySize = AlignUp64(Res->SizeBytes, 4096ull);
        if (FAILED(Vc7UmdBoCreate(
                Dev, copySize, Vc7TierCachedReadback, VC7_ALLOC_FLAG_CPU_READBACK,
                TRUE, FALSE, &tmpCached))) {
            return FALSE;
        }

        /* Issue 1.2 GB/s TFU DMA for each subresource (or whole 4-byte-aligned linear span) */
        UINT64 totalDwords = Res->SizeBytes / 4ull;
        if (totalDwords == 0ull) totalDwords = 1ull;
        UINT64 offBytes = 0ull;
        UINT64 remDwords = totalDwords;
        while (remDwords > 0ull) {
            UINT32 w = (remDwords >= 1024ull) ? 1024u : (UINT32)remDwords;
            UINT32 h = (remDwords >= 1024ull) ? (UINT32)(remDwords / 1024ull) : 1u;
            if (h > 4096u) h = 4096u;
            VC7_CMD_PACKET pkt;
            memset(&pkt, 0, sizeof(pkt));
            pkt.Opcode                  = Vc7CmdTfuBlit;
            pkt.Flags                   = VC7_CMD_FLAG_DST_CACHED;
            pkt.SizeBytes               = sizeof(pkt);
            pkt.u.TfuBlit.SrcGpuVa      = Res->Bo.GpuVa + offBytes;
            pkt.u.TfuBlit.DstGpuVa      = tmpCached.GpuVa + offBytes;
            pkt.u.TfuBlit.WidthPx       = w;
            pkt.u.TfuBlit.HeightPx      = h;
            pkt.u.TfuBlit.SrcPitchBytes = w * 4u;
            pkt.u.TfuBlit.DstPitchBytes = w * 4u;
            if (FAILED(Vc7UmdAppendPacket(Dev, &pkt))) {
                Vc7UmdBoDestroy(Dev, &tmpCached);
                return FALSE;
            }
            UINT64 movedDwords = (UINT64)w * (UINT64)h;
            offBytes  += movedDwords * 4ull;
            remDwords -= movedDwords;
        }
        (void)Vc7UmdFlushCommandStream(Dev, TRUE);

        if (FAILED(LockBoLocal(Dev, &Res->ShadowUifBo))) {
            Vc7UmdBoDestroy(Dev, &tmpCached);
            return FALSE;
        }
        if (isPlanarYuv) {
            UINT8 *p0Dst = (UINT8 *)Res->ShadowUifBo.CpuPtr;
            UINT8 *p1Dst = p0Dst + Res->ShadowPlane1OffsetBytes;
            for (UINT32 l = 0u; l < layers; ++l) {
                UINT64 sliceBase = (UINT64)l * (UINT64)Res->DepthPitch;
                const UINT8 *srcY  = (const UINT8 *)tmpCached.CpuPtr + sliceBase;
                const UINT8 *srcUV = srcY + Res->Plane1OffsetBytes;
                Vc7V3dUploadTiledLayer(p0Dst, &Res->ShadowUifLayout, 0u, l, srcY, Res->RowPitch);
                Vc7V3dUploadTiledLayer(p1Dst, &Res->ShadowPlane1UifLayout, 0u, l, srcUV, Res->Plane1PitchBytes);
            }
        } else if (is3D) {
            for (UINT32 m = 0u; m < Res->MipLevels; ++m) {
                UINT64 subOff = 0ull;
                UINT32 rp = 0u, dp = 0u;
                ComputeLinearSubInfoLocal(Res, m, 0u, &subOff, &rp, &dp);
                UINT32 md = MinifyDim(Res->Depth, m);
                for (UINT32 z = 0u; z < md; ++z) {
                    Vc7V3dUploadTiledLayer(
                        Res->ShadowUifBo.CpuPtr, &Res->ShadowUifLayout, m, z,
                        (const UINT8 *)tmpCached.CpuPtr + subOff + (SIZE_T)z * dp, rp);
                }
            }
        } else {
            for (UINT32 l = 0u; l < layers; ++l) {
                for (UINT32 m = 0u; m < Res->MipLevels; ++m) {
                    UINT64 subOff = 0ull;
                    UINT32 rp = 0u, dp = 0u;
                    ComputeLinearSubInfoLocal(Res, m, l, &subOff, &rp, &dp);
                    Vc7V3dUploadTiledLayer(
                        Res->ShadowUifBo.CpuPtr, &Res->ShadowUifLayout, m, l,
                        (const UINT8 *)tmpCached.CpuPtr + subOff, rp);
                }
            }
        }
        DrawWcBarrier();
        UnlockBoLocal(Dev, &Res->ShadowUifBo);
        Vc7UmdBoDestroy(Dev, &tmpCached);
    }

    if (Dev->TraceEnabled) {
        Vc7UmdTraceIncTextureUploads(Dev);
    }
    Res->ShadowUifDirty        = FALSE;
    Res->ShadowUifRefreshedSeq = Dev->NextFenceValue + 1ull;
    return TRUE;
}

static BOOL RefreshSrvTextureState(VC7_UMD_DEVICE *Dev, VC7_UMD_SRV *Srv)
{
    if (!Dev || !Srv || !Srv->Resource) {
        return FALSE;
    }
    VC7_UMD_RESOURCE *res = Srv->Resource;
    if (Srv->Dimension == D3D10DDIRESOURCE_BUFFER ||
        Srv->Dimension == D3D11DDIRESOURCE_BUFFEREX) {
        return FALSE;
    }

    if (res->IsLinear) {
        if (res->IsOpened && res->SandSwapMetaPage4K != 0u && !Dev->ActivePass.Active) {
            (void)Vc7UmdSyncSharedSandRuntimeTag(Dev, res);
        }
        if ((res->IsHevcDpb && res->TilingMode == VC7_TILING_SAND128) || res->RuntimeSand128Active) {
            /* HEVC-WP5 / BD-04: Single-slice GPU-only SAND128 -> UIF shadow detile (0 CPU waits/copies!) */
            UINT32 sliceIdx = res->RuntimeSand128Active
                ? 0u
                : ((Srv->FirstArraySlice < res->ArraySize) ? Srv->FirstArraySlice : 0u);
            UINT32 curGen = res->RuntimeSand128Active
                ? res->RuntimeSandWriteSeq
                : ((sliceIdx < VC7_UMD_MAX_HEVC_DPB_SLICES) ? res->SliceWriteGen[sliceIdx] : 0u);
            if (!res->ShadowUifValid) {
                res->ShadowUifSingleSlice = TRUE;
                VC7_PIXEL_FORMAT p0Fmt = (res->DxgiFormat == DXGI_FORMAT_P010) ? VC7_FMT_R16_UNORM : VC7_FMT_R8_UNORM;
                VC7_PIXEL_FORMAT p1Fmt = (res->DxgiFormat == DXGI_FORMAT_P010) ? VC7_FMT_R16G16_UNORM : VC7_FMT_R8G8_UNORM;
                UINT32 cw = (res->Width + 1u) / 2u;
                UINT32 ch = (res->Height + 1u) / 2u;
                if (!Vc7V3dComputeImageLayout3DMsaa(res->Width, res->Height, 1u, 1u, 1u, false, false, 1u,
                                                   p0Fmt, true, &res->ShadowUifLayout) ||
                    !Vc7V3dComputeImageLayout3DMsaa(cw, ch, 1u, 1u, 1u, false, false, 1u,
                                                   p1Fmt, true, &res->ShadowPlane1UifLayout)) {
                    return FALSE;
                }
                res->ShadowPlane1OffsetBytes = AlignUp32(res->ShadowUifLayout.TotalBytes, 4096u);
                UINT64 totalShadow = AlignUp64(
                    (UINT64)res->ShadowPlane1OffsetBytes + (UINT64)res->ShadowPlane1UifLayout.TotalBytes,
                    4096ull);
                if (FAILED(Vc7UmdBoCreate(Dev, totalShadow, Vc7TierWriteCombined, 0u, FALSE, FALSE, &res->ShadowUifBo))) {
                    return FALSE;
                }
                res->ShadowUifValid       = TRUE;
                res->ShadowUifCachedSlice = 0xFFFFFFFFu;
            }
            BOOL forceSharedRefresh = (res->IsOpened &&
                                       res->ShadowUifRefreshedSeq != (Dev->NextFenceValue + 1ull));
            if (!Dev->ActivePass.Active &&
                (forceSharedRefresh ||
                 res->ShadowUifCachedSlice != sliceIdx ||
                 res->ShadowUifCachedGen != curGen)) {
                if (FAILED(Vc7UmdDetileSandToShadowUif(Dev, res, sliceIdx))) {
                    return FALSE;
                }
                res->ShadowUifCachedSlice  = sliceIdx;
                res->ShadowUifCachedGen    = curGen;
                res->ShadowUifRefreshedSeq = Dev->NextFenceValue + 1ull;
            }
            BOOL isPlane1 = (Srv->PlaneIndex == 1u);
            const VC7_IMAGE_LAYOUT *srcLay = isPlane1 ? &res->ShadowPlane1UifLayout : &res->ShadowUifLayout;
            UINT32 basePlaneOff = isPlane1 ? res->ShadowPlane1OffsetBytes : 0u;
            UINT32 gpuVa = (UINT32)(res->ShadowUifBo.GpuVa + basePlaneOff);
            if (!Srv->TexStateValid || Srv->PackedGpuVa != gpuVa) {
                VC7_IMAGE_LAYOUT viewLayout = *srcLay;
                viewLayout.Format    = Srv->InternalFormat;
                viewLayout.ArraySize = 1u;
                viewLayout.IsCube    = false;
                if (!Vc7V3dPackTextureState71(&viewLayout, gpuVa, 0u, 1u, Srv->TexStateBytes)) {
                    return FALSE;
                }
                Srv->LayerOffsetBytes = basePlaneOff;
                Srv->PackedGpuVa      = gpuVa;
                Srv->CachedArenaVa    = 0u;
                Srv->CachedArenaEpoch = 0ull;
                Srv->TexStateValid    = TRUE;
            }
            return TRUE;
        }
        if (!EnsureLinearResourceShadowUif(Dev, res)) {
            return FALSE;
        }
        res->ShadowUifLastReadFence = Dev->NextFenceValue + 1ull;
        BOOL is3D = (Srv->Dimension == D3D10DDIRESOURCE_TEXTURE3D ||
                     res->Dimension == D3D10DDIRESOURCE_TEXTURE3D);
        BOOL isPlane1 = (Vc7UmdIsPlanarYuvFormat(res->DxgiFormat) && Srv->PlaneIndex == 1u);
        const VC7_IMAGE_LAYOUT *srcLay = isPlane1 ? &res->ShadowPlane1UifLayout : &res->ShadowUifLayout;
        UINT32 basePlaneOff = isPlane1 ? res->ShadowPlane1OffsetBytes : 0u;
        UINT32 layerOff = is3D ? 0u : (Srv->FirstArraySlice * srcLay->LayerStrideBytes);
        UINT32 gpuVa    = (UINT32)(res->ShadowUifBo.GpuVa + basePlaneOff + layerOff);
        if (!Srv->TexStateValid || Srv->PackedGpuVa != gpuVa) {
            VC7_IMAGE_LAYOUT viewLayout = *srcLay;
            viewLayout.Format    = Srv->InternalFormat;
            viewLayout.ArraySize = Srv->ArraySize;
            viewLayout.IsCube    = (Srv->Dimension == D3D10DDIRESOURCE_TEXTURECUBE) ? true : res->IsCube;
            if (is3D) {
                viewLayout.Is3D  = true;
                viewLayout.Depth = res->Depth;
            }
            if (!Vc7V3dPackTextureState71(&viewLayout, gpuVa, Srv->MostDetailedMip, Srv->MipLevels, Srv->TexStateBytes)) {
                return FALSE;
            }
            Srv->LayerOffsetBytes = basePlaneOff + layerOff;
            Srv->PackedGpuVa      = gpuVa;
            Srv->CachedArenaVa    = 0u;
            Srv->CachedArenaEpoch = 0ull;
            Srv->TexStateValid    = TRUE;
        }
        return TRUE;
    }

    if (Srv->IsStencilView && res->HasSeparateStencil) {
        UINT32 expectedVa = (UINT32)(res->SeparateStencilBo.GpuVa + Srv->LayerOffsetBytes);
        if (!Srv->TexStateValid || Srv->PackedGpuVa != expectedVa) {
            VC7_IMAGE_LAYOUT viewLayout = res->SeparateStencilLayout;
            viewLayout.Format      = VC7_FMT_R8_UINT;
            viewLayout.ArraySize   = Srv->ArraySize;
            viewLayout.SampleCount = res->SampleCount;
            viewLayout.IsCube      = (Srv->Dimension == D3D10DDIRESOURCE_TEXTURECUBE) ? true : res->IsCube;
            if (!Vc7V3dPackTextureState71(&viewLayout, expectedVa, Srv->MostDetailedMip, Srv->MipLevels, Srv->TexStateBytes)) {
                return FALSE;
            }
            Srv->PackedGpuVa      = expectedVa;
            Srv->CachedArenaVa    = 0u;
            Srv->CachedArenaEpoch = 0ull;
            Srv->TexStateValid    = TRUE;
        }
        return TRUE;
    }

    UINT32 expectedVa = (UINT32)(res->Bo.GpuVa + Srv->LayerOffsetBytes);
    if (!Srv->TexStateValid || Srv->PackedGpuVa != expectedVa) {
        VC7_IMAGE_LAYOUT viewLayout = res->Layout;
        viewLayout.Format      = Srv->InternalFormat;
        viewLayout.ArraySize   = Srv->ArraySize;
        viewLayout.SampleCount = res->SampleCount;
        viewLayout.IsCube      = (Srv->Dimension == D3D10DDIRESOURCE_TEXTURECUBE) ? true : res->IsCube;
        if (Srv->Dimension == D3D10DDIRESOURCE_TEXTURE3D || res->Dimension == D3D10DDIRESOURCE_TEXTURE3D) {
            viewLayout.Is3D  = true;
            viewLayout.Depth = res->Depth;
        }
        if (!Vc7V3dPackTextureState71(&viewLayout, expectedVa, Srv->MostDetailedMip, Srv->MipLevels, Srv->TexStateBytes)) {
            return FALSE;
        }
        Srv->PackedGpuVa      = expectedVa;
        Srv->CachedArenaVa    = 0u;
        Srv->CachedArenaEpoch = 0ull;
        Srv->TexStateValid    = TRUE;
    }
    return TRUE;
}

static BOOL RefreshUavTextureState(VC7_UMD_DEVICE *Dev, VC7_UMD_UAV *Uav)
{
    if (!Dev || !Uav || !Uav->Resource) {
        return FALSE;
    }
    VC7_UMD_RESOURCE *res = Uav->Resource;
    BOOL is3D = (Uav->Dimension == D3D10DDIRESOURCE_TEXTURE3D ||
                 res->Dimension == D3D10DDIRESOURCE_TEXTURE3D) ? TRUE : FALSE;

    if (res->IsLinear) {
        if (Vc7UmdIsPlanarYuvFormat(res->DxgiFormat) || res->IsHevcDpb) {
            return FALSE;
        }
        if (!EnsureLinearResourceShadowUif(Dev, res)) {
            return FALSE;
        }
        res->ShadowUifLastReadFence = Dev->NextFenceValue + 1ull;
        const VC7_IMAGE_LAYOUT *srcLay = &res->ShadowUifLayout;
        UINT32 layerOff = is3D ? 0u : (Uav->FirstArraySlice * srcLay->LayerStrideBytes);
        UINT32 expectedVa = (UINT32)(res->ShadowUifBo.GpuVa + layerOff);
        if (!Uav->TexStateValid || Uav->PackedGpuVa != expectedVa) {
            VC7_IMAGE_LAYOUT viewLayout = *srcLay;
            viewLayout.Format      = Uav->InternalFormat;
            viewLayout.ArraySize   = Uav->ArraySize;
            viewLayout.SampleCount = res->SampleCount;
            viewLayout.IsCube      = false;
            if (is3D) {
                viewLayout.Is3D  = true;
                viewLayout.Depth = res->Depth;
            }
            if (!Vc7V3dPackTextureState71(&viewLayout, expectedVa, Uav->MipSlice, 1u, Uav->TexStateBytes)) {
                return FALSE;
            }
            Uav->LayerOffsetBytes = layerOff;
            Uav->PackedGpuVa      = expectedVa;
            Uav->CachedArenaVa    = 0u;
            Uav->CachedArenaEpoch = 0ull;
            Uav->TexStateValid    = TRUE;
        }
        return TRUE;
    }

    UINT32 expectedVa = (UINT32)(res->Bo.GpuVa + Uav->LayerOffsetBytes);
    if (!Uav->TexStateValid || Uav->PackedGpuVa != expectedVa) {
        VC7_IMAGE_LAYOUT viewLayout = res->Layout;
        viewLayout.Format      = Uav->InternalFormat;
        viewLayout.ArraySize   = Uav->ArraySize;
        viewLayout.SampleCount = res->SampleCount;
        viewLayout.IsCube      = false;
        if (is3D) {
            viewLayout.Is3D  = true;
            viewLayout.Depth = res->Depth;
        }
        if (!Vc7V3dPackTextureState71(&viewLayout, expectedVa, Uav->MipSlice, 1u, Uav->TexStateBytes)) {
            return FALSE;
        }
        Uav->PackedGpuVa      = expectedVa;
        Uav->CachedArenaVa    = 0u;
        Uav->CachedArenaEpoch = 0ull;
        Uav->TexStateValid    = TRUE;
    }
    return TRUE;
}

static HRESULT SyncLinearRgbFromShadowUif(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_RESOURCE *Res,
    UINT32 MipSlice,
    UINT32 FirstLayer,
    UINT32 LayerCount)
{
    if (!Dev || !Res || !Res->IsLinear || !Res->ShadowUifValid || !Dev->RingInitialized ||
        Vc7UmdIsPlanarYuvFormat(Res->DxgiFormat) || Res->IsHevcDpb) {
        return S_OK;
    }

    UINT32 mip = (MipSlice < Res->MipLevels) ? MipSlice : 0u;
    UINT32 pw  = MinifyDim(Res->Width, mip);
    UINT32 ph  = MinifyDim(Res->Height, mip);
    UINT32 maxLayers = (Res->Dimension == D3D10DDIRESOURCE_TEXTURE3D)
        ? MinifyDim(Res->Depth, mip) : Res->ArraySize;
    UINT32 firstL = (FirstLayer < maxLayers) ? FirstLayer : 0u;
    UINT32 countL = (LayerCount > 0u && firstL + LayerCount <= maxLayers)
        ? LayerCount : (maxLayers - firstL);
    VC7_PIXEL_FORMAT fmt = StripSrgbFormat(Res->InternalFormat);

    const VC7_PROG_CACHE_ENTRY *prog = GetBuiltinBlitProgram(Dev, fmt);
    if (!prog || !prog->Uploaded) {
        return E_FAIL;
    }
    if (!EnsureQtsCapacity(Dev, EstimateQtsBytes(pw, ph, 1u, 1u))) {
        return E_OUTOFMEMORY;
    }

    for (UINT32 li = 0u; li < countL; ++li) {
        UINT32 layer = firstL + li;
        VC7_RING_SLOT *slot = &Dev->Ring[Dev->CurRingSlot];
        if (slot->PacketCount + 2u > VC7_CMD_MAX_PACKETS) {
            HRESULT hrF = Vc7UmdFlushCommandStream(Dev, FALSE);
            if (FAILED(hrF)) return hrF;
            slot = &Dev->Ring[Dev->CurRingSlot];
        }
        if (slot->Arena.Capacity - slot->Arena.Offset < 128u * 1024u) {
            HRESULT hrG = Vc7UmdFlushAndGrowArena(Dev, 128u * 1024u);
            if (FAILED(hrG)) return hrG;
            slot = &Dev->Ring[Dev->CurRingSlot];
        }

        VC7_IMAGE_LAYOUT viewLay = Res->ShadowUifLayout;
        viewLay.Format    = fmt;
        viewLay.ArraySize = 1u;
        viewLay.IsCube    = false;
        UINT32 srcLayerOff = (Res->ShadowUifLayout.Is3D)
            ? (layer * Res->ShadowUifLayout.Slices[mip].SizeBytes)
            : (layer * Res->ShadowUifLayout.LayerStrideBytes);
        UINT32 srcVa = (UINT32)(Res->ShadowUifBo.GpuVa + srcLayerOff);

        UINT64 dstSubOff = 0ull;
        UINT32 dstRp = 0u;
        ComputeLinearSubInfoLocal(Res, mip, layer, &dstSubOff, &dstRp, NULL);
        UINT32 dstVa = (UINT32)(Res->Bo.GpuVa + dstSubOff);

        UINT32 texStateVa = 0u, vbVa = 0u, cbVa = 0u;
        UINT8 *texStateCpu = Vc7V3dArenaAlloc(&slot->Arena, 32u, 32u, &texStateVa);
        VC7_BLIT_VERTEX *verts = (VC7_BLIT_VERTEX *)Vc7V3dArenaAlloc(
            &slot->Arena, 4u * sizeof(VC7_BLIT_VERTEX), 64u, &vbVa);
        FLOAT *cb = (FLOAT *)Vc7V3dArenaAlloc(&slot->Arena, 16u, 64u, &cbVa);
        if (!texStateCpu || !verts || !cb ||
            !Vc7V3dPackTextureState71(&viewLay, srcVa, mip, 1u, texStateCpu)) {
            return E_OUTOFMEMORY;
        }
        memset(cb, 0, 16u);
        verts[0] = { -1.0f,  1.0f, 0.0f, 0.0f, 0.0f };
        verts[1] = {  1.0f,  1.0f, 0.0f, 1.0f, 0.0f };
        verts[2] = { -1.0f, -1.0f, 0.0f, 0.0f, 1.0f };
        verts[3] = {  1.0f, -1.0f, 0.0f, 1.0f, 1.0f };

        VC7_RT_DESC rt;
        memset(&rt, 0, sizeof(rt));
        rt.GpuVa        = dstVa;
        rt.Width        = pw;
        rt.Height       = ph;
        rt.Format       = fmt;
        rt.SampleCount  = 1u;
        rt.Tiling       = VC7_TILING_RASTER;
        rt.StrideBytes  = dstRp;
        rt.LoadExisting = false;
        rt.StoreResult  = true;

        VC7_PASS_BUILDER pass;
        if (!Vc7V3dPassBeginEx(&pass, &slot->Arena, &rt, NULL, 16384u)) {
            return E_FAIL;
        }

        VC7_DRAW_CALL draw;
        memset(&draw, 0, sizeof(draw));
        draw.Program                       = &prog->Graphics;
        draw.CoordCodeGpuVa                = prog->CoordCodeGpuVa;
        draw.VsCodeGpuVa                   = prog->VsCodeGpuVa;
        draw.FsCodeGpuVa                   = prog->FsCodeGpuVa;
        draw.Viewport                      = { 0.0f, 0.0f, (FLOAT)pw, (FLOAT)ph, 0.0f, 1.0f, true };
        draw.Scissor                       = { 0u, 0u, pw, ph };
        draw.Raster.CullMode               = VC7_CULL_NONE;
        draw.Raster.DepthClipEnable        = true;
        draw.Blend.Enabled                 = false;
        draw.Blend.WriteMask               = 0xFu;
        draw.AttrCount                     = 2u;
        draw.Attrs[0]                      = { 0u, vbVa, 4u * sizeof(VC7_BLIT_VERTEX), 0u,  sizeof(VC7_BLIT_VERTEX), 0u, VC7_VFMT_R32G32B32_FLOAT };
        draw.Attrs[1]                      = { 1u, vbVa, 4u * sizeof(VC7_BLIT_VERTEX), 12u, sizeof(VC7_BLIT_VERTEX), 0u, VC7_VFMT_R32G32_FLOAT };
        draw.FsBindings.UboGpuVa[0]        = cbVa;
        draw.FsBindings.UboSize[0]         = 16u;
        draw.FsBindings.Textures[0].StateGpuVa = texStateVa;
        draw.FsBindings.Textures[0].Width      = pw;
        draw.FsBindings.Textures[0].Height     = ph;
        draw.FsBindings.Textures[0].Depth      = 1u;
        draw.FsBindings.Textures[0].MipLevels  = 1u;
        draw.FsBindings.Samplers[0].StateGpuVa = (UINT32)(Dev->DummyBo.GpuVa + VC7_DUMMY_SAMP_POINT_OFF);
        draw.Topology                      = VC7_PRIM_TRIANGLE_STRIP;
        draw.IndexOrVertexCount            = 4u;
        draw.InstanceCount                 = 1u;

        if (!Vc7V3dPassEmitDraw(&pass, &draw)) {
            return E_FAIL;
        }
        UINT32 reqQts = Vc7V3dPassRequiredQtsBytes(&pass);
        if (Dev->QtsBo.hAllocation == 0 || Dev->QtsBo.SizeBytes < (UINT64)reqQts) {
            return E_OUTOFMEMORY;
        }
        VC7_CMD_PACKET pkt;
        if (!Vc7V3dPassEndEx(
                &pass,
                (UINT32)Dev->QmaBo.GpuVa, (UINT32)Dev->QmaBo.SizeBytes,
                (UINT32)Dev->QtsBo.GpuVa, (UINT32)Dev->QtsBo.SizeBytes,
                (Res->Bo.Tier == Vc7TierCachedReadback),
                &pkt)) {
            return E_FAIL;
        }
        pkt.u.Cl.TargetBytes = (UINT64)dstRp * (UINT64)ph;
        HRESULT hr = Vc7UmdAppendPacket(Dev, &pkt);
        if (FAILED(hr)) {
            return hr;
        }
    }

    if (Res->Bo.Tier == Vc7TierCachedReadback) {
        Res->GpuWroteNeedsCacheInval = TRUE;
    }
    Res->ShadowUifDirty = FALSE;
    Res->LastWriteFence = Dev->NextFenceValue + 1ull;
    return S_OK;
}

/* =========================================================================
 * Lazy TBDR Render Pass Open / Close
 * ========================================================================= */

static BOOL EnsureActivePassForCurrentTargets(VC7_UMD_DEVICE *Dev)
{
    if (!Dev || !Dev->RingInitialized) {
        return FALSE;
    }

    /* Count active MRTs (1..VC7_MAX_RENDER_TARGETS) */
    UINT32 rtCount = 0u;
    for (UINT32 i = 0u; i < VC7_MAX_RENDER_TARGETS; ++i) {
        if (Dev->State.Rtvs[i] != NULL) {
            rtCount = i + 1u;
        }
    }
    VC7_UMD_DSV *dsv = Dev->State.Dsv;
    if (rtCount == 0u && !dsv) {
        return FALSE;
    }

    VC7_UMD_RESOURCE *rtRes[VC7_MAX_RENDER_TARGETS];
    UINT32 rtMip[VC7_MAX_RENDER_TARGETS];
    UINT32 rtLayer[VC7_MAX_RENDER_TARGETS];
    VC7_PIXEL_FORMAT rtFmt[VC7_MAX_RENDER_TARGETS];
    memset(rtRes, 0, sizeof(rtRes));
    memset(rtMip, 0, sizeof(rtMip));
    memset(rtLayer, 0, sizeof(rtLayer));
    for (UINT32 i = 0u; i < VC7_MAX_RENDER_TARGETS; ++i) {
        rtFmt[i] = VC7_FMT_R8G8B8A8_UNORM;
    }
    UINT32 passSampleCount = 1u;
    for (UINT32 i = 0u; i < rtCount; ++i) {
        VC7_UMD_RTV *v = Dev->State.Rtvs[i];
        if (v && v->Resource) {
            rtRes[i]   = v->Resource;
            rtMip[i]   = v->MipSlice;
            rtLayer[i] = v->FirstArraySlice;
            rtFmt[i]   = v->InternalFormat;
            if (v->Resource->SampleCount > 1u) {
                passSampleCount = v->Resource->SampleCount;
            }
        }
    }

    VC7_UMD_RESOURCE *dsRes = dsv ? dsv->Resource : NULL;
    if (dsRes && dsRes->SampleCount > 1u) {
        passSampleCount = dsRes->SampleCount;
    }
    UINT32 dsMip            = dsv ? dsv->MipSlice : 0u;
    UINT32 dsLayer          = dsv ? dsv->FirstArraySlice : 0u;
    VC7_PIXEL_FORMAT dsFmt  = dsv ? dsv->InternalFormat : VC7_FMT_D24_UNORM_S8_UINT;
    UINT32 effectiveRtCount = (rtCount > 0u) ? rtCount : 1u;

    /* Reuse active pass if all bound targets match and both BCL and Arena have comfortable headroom */
    if (Dev->ActivePass.Active) {
        VC7_RING_SLOT *slot = &Dev->Ring[Dev->CurRingSlot];
        UINT32 arenaAvail = (slot->Arena.Capacity > slot->Arena.Offset)
            ? (slot->Arena.Capacity - slot->Arena.Offset) : 0u;
        BOOL targetsMatch = (!Dev->ActivePass.Builder.HasResolveRt0 &&
                             !Dev->ActivePass.DiscardedAny &&
                             Dev->ActivePass.RingSlot    == Dev->CurRingSlot &&
                             Dev->ActivePass.RtCount     == effectiveRtCount &&
                             Dev->ActivePass.SampleCount == passSampleCount &&
                             Dev->ActivePass.DsRes       == dsRes &&
                             Dev->ActivePass.DsMip       == dsMip &&
                             Dev->ActivePass.DsLayer     == dsLayer &&
                             Dev->ActivePass.DsFmt       == dsFmt);
        for (UINT32 i = 0u; targetsMatch && i < effectiveRtCount; ++i) {
            if (Dev->ActivePass.RtRes[i]   != rtRes[i] ||
                Dev->ActivePass.RtMip[i]   != rtMip[i] ||
                Dev->ActivePass.RtLayer[i] != rtLayer[i] ||
                Dev->ActivePass.RtFmt[i]   != rtFmt[i]) {
                targetsMatch = FALSE;
            }
        }
        UINT32 minActiveHeadroom = (slot->Arena.Capacity >= 4u * 1024u * 1024u)
                                       ? (384u * 1024u)
                                       : (96u * 1024u);
        BOOL hasHeadroom = (arenaAvail >= minActiveHeadroom &&
                            Dev->ActivePass.Builder.BclPos + 1024u < Dev->ActivePass.Builder.BclCap - 1024u);
        if (targetsMatch && hasHeadroom) {
            return TRUE;
        }
        BOOL splitForHeadroom = (targetsMatch && !hasHeadroom);
        (void)Vc7UmdEndPass(Dev);
        if (splitForHeadroom && slot->Arena.Capacity < VC7_UMD_ARENA_MAX_BYTES) {
            if (FAILED(Vc7UmdFlushAndGrowArena(Dev, 0u))) {
                return FALSE;
            }
        }
    }

    /* Rotate & dynamically grow arena tier if headroom is exhausted mid-frame */
    VC7_RING_SLOT *slot = &Dev->Ring[Dev->CurRingSlot];
    UINT32 minPassHeadroom = (slot->Arena.Capacity >= 4u * 1024u * 1024u)
                                 ? (768u * 1024u)
                                 : (256u * 1024u);
    if (slot->Arena.Capacity - slot->Arena.Offset < minPassHeadroom) {
        if (FAILED(Vc7UmdFlushAndGrowArena(Dev, minPassHeadroom))) {
            return FALSE;
        }
        slot = &Dev->Ring[Dev->CurRingSlot];
    }

    VC7_RT_DESC rts[VC7_MAX_RENDER_TARGETS];
    memset(rts, 0, sizeof(rts));

    /* Determine canonical pass dimensions from first bound RTV or DSV */
    UINT32 passW = dsv ? dsv->Width : 1u;
    UINT32 passH = dsv ? dsv->Height : 1u;
    for (UINT32 i = 0u; i < rtCount; ++i) {
        if (Dev->State.Rtvs[i]) {
            passW = Dev->State.Rtvs[i]->Width;
            passH = Dev->State.Rtvs[i]->Height;
            break;
        }
    }

    if (Dev->DirtyUifShadowHead != NULL) {
        Vc7UmdFlushDirtyUifShadows(Dev);
    }
    for (UINT32 i = 0u; i < effectiveRtCount; ++i) {
        VC7_UMD_RTV *rtv = (i < rtCount) ? Dev->State.Rtvs[i] : NULL;
        VC7_UMD_RESOURCE *r = rtRes[i];
        if (rtv && r) {
            r->GpuModifiedUif = TRUE;
            if (r->UifShadow) {
                Vc7UmdDropUifShadow(Dev, r, FALSE);
            }
            rts[i].GpuVa       = (UINT32)(r->Bo.GpuVa + rtv->SliceOffsetBytes);
            rts[i].Width       = rtv->Width;
            rts[i].Height      = rtv->Height;
            rts[i].Format      = rtFmt[i];
            rts[i].SampleCount = r->SampleCount;
            if (r->IsLinear) {
                UINT32 rp = Vc7UmdIsPlanarYuvFormat(r->DxgiFormat) ? rtv->RowPitch : 0u;
                if (rp == 0u) {
                    ComputeLinearSubInfoLocal(r, rtMip[i], rtLayer[i], NULL, &rp, NULL);
                }
                rts[i].Tiling                = VC7_TILING_RASTER;
                rts[i].StrideBytes           = rp;
                rts[i].PaddedHeightUifBlocks = 0u;
            } else {
                rts[i].Tiling                = r->Layout.Slices[rtMip[i]].Tiling;
                rts[i].StrideBytes           = r->Layout.Slices[rtMip[i]].Stride;
                rts[i].PaddedHeightUifBlocks = r->Layout.Slices[rtMip[i]].PaddedHeightUifBlocks;
            }
            rts[i].StoreResult = true;

            if (r->PendingColorClear &&
                r->PendingClearColorMip == rtMip[i] &&
                r->PendingClearColorLayer == rtLayer[i]) {
                r->PendingColorClear      = FALSE;
                r->LinearBoStaleFromUif   = FALSE;
                if (!r->PendingDepthClear && !r->PendingStencilClear) {
                    UntrackPendingClear(Dev, r);
                }
                rts[i].LoadExisting = false;
                PackClearColorForRt(&rts[i], rtFmt[i], r->PendingClearColor);
            } else {
                if (r->LinearBoStaleFromUif) {
                    (void)Vc7UmdSyncStaleLinearYuvFromUif(Dev, r);
                }
                rts[i].LoadExisting = true;
            }
        } else {
            /* Depth-only pass or unbound MRT hole: no color store */
            rts[i].GpuVa        = 0u;
            rts[i].Width        = passW;
            rts[i].Height       = passH;
            rts[i].Format       = VC7_FMT_R8G8B8A8_UNORM;
            rts[i].SampleCount  = passSampleCount;
            rts[i].Tiling       = VC7_TILING_RASTER;
            rts[i].StrideBytes  = AlignUp32(passW * 4u, 64u);
            rts[i].LoadExisting = false;
            rts[i].StoreResult  = false;
        }
    }

    VC7_DS_DESC ds;
    memset(&ds, 0, sizeof(ds));
    BOOL needPartialDepthClear   = FALSE;
    BOOL needPartialStencilClear = FALSE;
    FLOAT partialClearDepth      = 1.0f;
    UINT8 partialClearStencil    = 0u;

    if (dsv && dsRes) {
        dsRes->GpuModifiedUif = TRUE;
        if (dsRes->UifShadow) {
            Vc7UmdDropUifShadow(Dev, dsRes, FALSE);
        }
        ds.Enabled     = true;
        ds.GpuVa       = (UINT32)(dsRes->Bo.GpuVa + dsv->SliceOffsetBytes);
        ds.Format      = dsFmt;
        ds.SampleCount = dsRes->SampleCount;
        ds.StoreResult = true;
        if (dsRes->IsLinear) {
            ds.Tiling                = VC7_TILING_RASTER;
            ds.PaddedHeightUifBlocks = 0u;
        } else {
            ds.Tiling                = dsRes->Layout.Slices[dsMip].Tiling;
            ds.PaddedHeightUifBlocks = dsRes->Layout.Slices[dsMip].PaddedHeightUifBlocks;
        }
        if (dsRes->HasSeparateStencil) {
            ds.HasSeparateStencil          = true;
            ds.StencilGpuVa                = (UINT32)(dsRes->SeparateStencilBo.GpuVa + dsv->StencilSliceOffsetBytes);
            ds.StencilTiling               = dsRes->SeparateStencilLayout.Slices[dsMip].Tiling;
            ds.StencilPaddedHeightUifBlocks = dsRes->SeparateStencilLayout.Slices[dsMip].PaddedHeightUifBlocks;
        }

        BOOL matchesDs = (dsRes->PendingClearDsMip == dsMip && dsRes->PendingClearDsLayer == dsLayer);
        BOOL hasD = matchesDs && dsRes->PendingDepthClear;
        BOOL hasS = matchesDs && dsRes->PendingStencilClear;
        if (dsRes->HasSeparateStencil) {
            /* Separate D32F + S8 planes: hardware loads/clears Z and S completely independently! */
            ds.SeparateClearFlags  = true;
            ds.LoadExisting        = hasD ? false : true;
            ds.LoadStencilExisting = hasS ? false : true;
            ds.ClearDepth          = dsRes->PendingClearDepth;
            ds.ClearStencil        = dsRes->PendingClearStencil;
            if (hasD || hasS) {
                dsRes->PendingDepthClear   = FALSE;
                dsRes->PendingStencilClear = FALSE;
                if (!dsRes->PendingColorClear) {
                    UntrackPendingClear(Dev, dsRes);
                }
            }
        } else if (hasD && (dsFmt != VC7_FMT_D24_UNORM_S8_UINT || hasS || !dsRes->StencilNonZero)) {
            ds.LoadExisting = false;
            ds.ClearDepth   = dsRes->PendingClearDepth;
            ds.ClearStencil = hasS ? dsRes->PendingClearStencil : 0u;
            if (hasS) {
                if (ds.ClearStencil != 0u) {
                    dsRes->StencilNonZero = TRUE;
                } else if (dsRes->MipLevels <= 1u && dsRes->ArraySize <= 1u) {
                    dsRes->StencilNonZero = FALSE;
                }
            }
            dsRes->PendingDepthClear   = FALSE;
            dsRes->PendingStencilClear = FALSE;
            if (!dsRes->PendingColorClear) {
                UntrackPendingClear(Dev, dsRes);
            }
        } else if (hasD || hasS) {
            ds.LoadExisting         = true;
            needPartialDepthClear   = hasD;
            needPartialStencilClear = hasS;
            partialClearDepth       = dsRes->PendingClearDepth;
            partialClearStencil     = dsRes->PendingClearStencil;
            if (hasS) {
                if (partialClearStencil != 0u) {
                    dsRes->StencilNonZero = TRUE;
                } else if (dsRes->MipLevels <= 1u && dsRes->ArraySize <= 1u) {
                    dsRes->StencilNonZero = FALSE;
                }
            }
            dsRes->PendingDepthClear   = FALSE;
            dsRes->PendingStencilClear = FALSE;
            if (!dsRes->PendingColorClear) {
                UntrackPendingClear(Dev, dsRes);
            }
        } else {
            ds.LoadExisting = true;
        }
    }

    /* Lazy-allocate QmaBo (2 MB) & QtsBo (256 KB -> 1 MB) before opening the pass */
    if (!EnsureQtsCapacity(Dev, EstimateQtsBytes(passW, passH, effectiveRtCount, passSampleCount))) {
        return FALSE;
    }
    if (FAILED(Vc7UmdEnsurePacketHeadroom(Dev, 1u))) {
        return FALSE;
    }
    slot = &Dev->Ring[Dev->CurRingSlot];

    UINT32 bclCap = (slot->Arena.Capacity >= 4u * 1024u * 1024u) ? 0u : (128u * 1024u);
    VC7_UMD_ACTIVE_PASS *ap = &Dev->ActivePass;
    memset(ap, 0, sizeof(*ap));
    if (!Vc7V3dPassBeginMrt(&ap->Builder, &slot->Arena, rts, effectiveRtCount, dsv ? &ds : NULL, bclCap)) {
        /* Try once more after rotating & growing arena tier */
        if (FAILED(Vc7UmdFlushAndGrowArena(Dev, 0u))) {
            return FALSE;
        }
        slot = &Dev->Ring[Dev->CurRingSlot];
        bclCap = (slot->Arena.Capacity >= 4u * 1024u * 1024u) ? 0u : (128u * 1024u);
        if (!Vc7V3dPassBeginMrt(&ap->Builder, &slot->Arena, rts, effectiveRtCount, dsv ? &ds : NULL, bclCap)) {
            return FALSE;
        }
    }

    Dev->ActivePassId++;
    ap->Active         = TRUE;
    ap->RingSlot       = Dev->CurRingSlot;
    ap->PassId         = Dev->ActivePassId;
    ap->RtCount        = effectiveRtCount;
    ap->SampleCount    = passSampleCount;
    ap->TargetIsCached = FALSE;
    for (UINT32 i = 0u; i < effectiveRtCount; ++i) {
        ap->RtRes[i]   = rtRes[i];
        ap->RtMip[i]   = rtMip[i];
        ap->RtLayer[i] = rtLayer[i];
        ap->RtFmt[i]   = rtFmt[i];
        if (rtRes[i]) {
            rtRes[i]->LastWrittenPassId = ap->PassId;
            if (rtRes[i]->Bo.Tier == Vc7TierCachedReadback) {
                ap->TargetIsCached = TRUE;
            }
        }
    }
    ap->DsRes     = dsRes;
    ap->DsMip     = dsMip;
    ap->DsLayer   = dsLayer;
    ap->DsFmt     = dsFmt;
    ap->DrawCount = 0u;

    if (dsRes) {
        dsRes->LastWrittenPassId = ap->PassId;
        BOOL stencilClearedInHdr = ds.SeparateClearFlags ? (!ds.LoadStencilExisting) : (!ds.LoadExisting);
        if (stencilClearedInHdr) {
            ap->StencilKnownUniform = TRUE;
            ap->KnownStencilVal     = ds.ClearStencil;
            ap->StencilDirty        = FALSE;
        }
    }

    if (needPartialDepthClear || needPartialStencilClear) {
        if (EmitQuadClearIntoPass(
                Dev, &ap->Builder, passW, passH, rtFmt[0], NULL,
                FALSE, NULL, needPartialDepthClear, partialClearDepth,
                needPartialStencilClear, partialClearStencil) &&
            needPartialStencilClear) {
            ap->StencilKnownUniform = TRUE;
            ap->KnownStencilVal     = partialClearStencil;
            ap->StencilDirty        = FALSE;
        }
    }

    return TRUE;
}

static void CheckAndResolveStageSrvHazards(VC7_UMD_DEVICE *Dev, const VC7_UMD_STAGE_BINDINGS *Stage)
{
    if (!Dev || !Stage || Stage->MaxSrvBoundPlus1 == 0u) return;
    const UINT32 limit = (Stage->MaxSrvBoundPlus1 <= VC7_UMD_MAX_SRV_SLOTS)
        ? Stage->MaxSrvBoundPlus1 : VC7_UMD_MAX_SRV_SLOTS;
    for (UINT32 i = 0u; i < limit; ++i) {
        VC7_UMD_SRV *srv = Stage->Srv[i];
        if (!srv || srv->Magic != VC7_UMD_SRV_MAGIC || !srv->Resource) {
            continue;
        }
        VC7_UMD_RESOURCE *res = srv->Resource;
        if (res->PendingColorClear || res->PendingDepthClear || res->PendingStencilClear) {
            Vc7UmdMaterializePendingClear(Dev, res);
        }
        if (Dev->ActivePass.Active) {
            BOOL hazard = (Dev->ActivePass.DsRes == res ||
                           Dev->ActivePass.ResolveDstRes == res ||
                           (res->LastWrittenPassId != 0ull && res->LastWrittenPassId == Dev->ActivePass.PassId));
            for (UINT32 ri = 0u; !hazard && ri < Dev->ActivePass.RtCount; ++ri) {
                if (Dev->ActivePass.RtRes[ri] == res) {
                    hazard = TRUE;
                }
            }
            if (hazard) {
                (void)Vc7UmdEndPass(Dev);
            }
        }
        if (res->IsLinear && srv->Dimension != D3D10DDIRESOURCE_BUFFER &&
            srv->Dimension != D3D11DDIRESOURCE_BUFFEREX) {
            if (Dev->ActivePass.Active) {
                const UINT kCrossProcShareMask =
                    D3D10_DDI_RESOURCE_MISC_SHARED | 0x100u | 0x800u | 0x1000u | 0x2000u;
                BOOL needGpuRefresh = FALSE;
                if (res->IsHevcDpb && res->TilingMode == VC7_TILING_SAND128) {
                    UINT32 sliceIdx = (srv->FirstArraySlice < res->ArraySize) ? srv->FirstArraySlice : 0u;
                    UINT32 curGen   = (sliceIdx < VC7_UMD_MAX_HEVC_DPB_SLICES) ? res->SliceWriteGen[sliceIdx] : 0u;
                    needGpuRefresh  = (!res->ShadowUifValid ||
                                       res->ShadowUifCachedSlice != sliceIdx ||
                                       res->ShadowUifCachedGen != curGen ||
                                       (res->IsOpened && res->ShadowUifRefreshedSeq != (Dev->NextFenceValue + 1ull)));
                } else {
                    needGpuRefresh = ((!res->ShadowUifValid ||
                                       res->ShadowUifDirty ||
                                       ((res->IsOpened || (res->MiscFlags & kCrossProcShareMask) != 0u) &&
                                        res->ShadowUifRefreshedSeq != (Dev->NextFenceValue + 1ull))) &&
                                      !CanRefreshLinearShadowDuringActivePass(Dev, res));
                }
                if (needGpuRefresh) {
                    (void)Vc7UmdEndPass(Dev);
                }
            }
            (void)RefreshSrvTextureState(Dev, srv);
        }
    }
}

static BOOL EnsureLiveBufferVa(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_RESOURCE *Res,
    VC7_GPU_ARENA *Arena)
{
    if (!Dev || !Res || !Res->ArenaRenamed) {
        return TRUE;
    }
    if (Res->ActiveRingSlot == Dev->CurRingSlot) {
        return TRUE;
    }

    /* Static / infrequently-updated buffer from an earlier ring slot:
     * If its permanent backing BO is idle and unmapped, promote once to Res->Bo so
     * this frame and all subsequent frames read Res->Bo with zero copies! */
    BOOL boWriteIdle = (Res->LastWriteFence == 0ull) ||
                       (Dev->pFenceCpuVa && *(volatile UINT64 *)Dev->pFenceCpuVa >= Res->LastWriteFence);
    BOOL boReadIdle  = (Res->LastReadFence == 0ull) ||
                       (Dev->pFenceCpuVa && *(volatile UINT64 *)Dev->pFenceCpuVa >= Res->LastReadFence);
    if (Res->MapRefCount == 0u && boWriteIdle && boReadIdle) {
        if (Vc7UmdPromoteArenaRenamedToBo(Dev, Res)) {
            return TRUE;
        }
    }

    /* Backing BO still busy on an older fence: re-materialize into CurRingSlot's Arena
     * so commands in CurRingSlot NEVER reference an earlier ring slot's Arena! */
    VC7_GPU_ARENA *targetArena = Arena ? Arena : &Dev->Ring[Dev->CurRingSlot].Arena;
    UINT32 sz = (UINT32)Res->SizeBytes;
    if (sz == 0u) {
        return TRUE;
    }
    UINT32 copySz = sz;
    if (Res->CbShadow != NULL && Res->CbShadowValidBytes > 0u && Res->CbShadowValidBytes < sz) {
        UINT32 minSlice = (Res->CbShadowValidBytes > 256u) ? Res->CbShadowValidBytes : 256u;
        copySz          = AlignUp32(minSlice, 64u);
        if (copySz > sz) {
            copySz = sz;
        }
    }
    /* Guarantee at least sz bytes of mapped Arena VA ahead so even out-of-range UBO offsets stay mapped */
    UINT32 alignedOff = (targetArena->Offset + 63u) & ~63u;
    if (alignedOff > targetArena->Capacity || sz > (targetArena->Capacity - alignedOff)) {
        return FALSE;
    }
    UINT32 newGpuVa = 0u;
    UINT8 *dst = Vc7V3dArenaAlloc(targetArena, copySz, 64u, &newGpuVa);
    if (!dst) {
        return FALSE;
    }
    /* Never read from MmWriteCombined ActiveCpuPtr on _CCA=0 ARM64: source strictly from cached CbShadow */
    if (Res->CbShadow) {
        memcpy(dst, Res->CbShadow, copySz);
    } else {
        memset(dst, 0, copySz);
    }
    Res->ShadowNeedsFlush = FALSE;
    Res->ActiveGpuVa      = (D3DGPU_VIRTUAL_ADDRESS)newGpuVa;
    Res->ActiveCpuPtr     = dst;
    Res->ActiveAllocBytes = copySz;
    Res->ActiveRingSlot   = Dev->CurRingSlot;
    Res->ArenaRenamed     = TRUE;
    Vc7UmdTrackArenaRenamed(Dev, Res, Dev->CurRingSlot);
    return TRUE;
}

static BOOL BuildStageResourceBindings(
    VC7_UMD_DEVICE *Dev,
    VC7_GPU_ARENA *Arena,
    const VC7_UMD_STAGE_BINDINGS *Stage,
    VC7_UMD_UAV *const *Uavs,
    const VC7_QPU_BINARY *BinA,
    const VC7_QPU_BINARY *BinB,
    VC7_RESOURCE_BINDINGS *OutBindings)
{
    UINT32 dummyZeroVa    = (UINT32)(Dev->DummyBo.GpuVa + VC7_DUMMY_ZERO_OFF);
    UINT32 dummyUboZeroVa = (UINT32)(Dev->DummyBo.GpuVa + VC7_DUMMY_UBO_ZERO_OFF);
    UINT32 dummySampVa    = (UINT32)(Dev->DummyBo.GpuVa + VC7_DUMMY_SAMP_POINT_OFF);
    UINT32 dummyTexVa     = (UINT32)(Dev->DummyBo.GpuVa + VC7_DUMMY_TEX_STATE_OFF);
    UINT64 pendingFence   = Dev->NextFenceValue + 1ull;
    BOOL canCacheArena    = (Dev->ArenaEpoch != 0ull && Arena == &Dev->Ring[Dev->CurRingSlot].Arena);

    /* Safe slot-0 & OOB UBO fallback without zeroing 4.6 KB of unused slots */
    OutBindings->DummyZeroGpuVa = dummyUboZeroVa;
    OutBindings->UboGpuVa[0]    = dummyUboZeroVa;
    OutBindings->UboSize[0]     = 65536u;

    const VC7_QPU_BINARY *bins[2] = { BinA, BinB };
    UINT32 uboDoneMask          = 0u;
    UINT64 texDoneMask[2]       = { 0ull, 0ull };
    UINT32 sampDoneMask         = 0u;
    UINT32 uavDoneMask          = 0u;
    UINT32 imgDoneMask          = 0u;
    UINT64 srvSsboDoneMask[2]   = { 0ull, 0ull };

    for (UINT32 bi = 0u; bi < 2u; ++bi) {
        const VC7_QPU_BINARY *bin = bins[bi];
        if (!bin) {
            continue;
        }

        /* 1. Constant Buffers (UBOs) referenced by this compiled stage */
        for (UINT32 u = 0u; u < bin->UboCount; ++u) {
            UINT32 i = bin->UboSlotMap[u];
            if (i >= VC7_MAX_CBVS || (uboDoneMask & (1u << i)) != 0u) {
                continue;
            }
            uboDoneMask |= (1u << i);

            VC7_UMD_RESOURCE *cb = Stage ? Stage->Cb[i] : NULL;
            if (cb && cb->Magic == VC7_UMD_RESOURCE_MAGIC && cb->ActiveGpuVa != 0ull) {
                if (!EnsureLiveBufferVa(Dev, cb, Arena)) {
                    return FALSE;
                }
                UINT32 off = Stage->CbOffsetBytes[i];
                UINT32 sz  = Stage->CbSizeBytes[i];
                if (off >= cb->SizeBytes) {
                    off = 0u;
                }
                if (sz == 0u || (UINT64)off + (UINT64)sz > cb->SizeBytes) {
                    sz = (UINT32)(cb->SizeBytes - off);
                }
                OutBindings->UboGpuVa[i] = (UINT32)(cb->ActiveGpuVa + off);
                OutBindings->UboSize[i]  = sz;
                if (!cb->ArenaRenamed) {
                    cb->LastReadFence = pendingFence;
                }
            } else {
                OutBindings->UboGpuVa[i] = dummyUboZeroVa;
                OutBindings->UboSize[i]  = 65536u;
            }
        }

        /* 2. Texture / Typed-Buffer SRVs referenced by this compiled stage */
        for (UINT32 t = 0u; t < bin->TexCount; ++t) {
            UINT32 i = bin->TexSlotMap[t];
            if (i >= VC7_MAX_SRVS) {
                continue;
            }
            UINT64 bit = 1ull << (i & 63u);
            if ((texDoneMask[i >> 6] & bit) != 0ull) {
                continue;
            }
            texDoneMask[i >> 6] |= bit;

            VC7_UMD_SRV *srv = Stage ? Stage->Srv[i] : NULL;
            if (srv && srv->Magic == VC7_UMD_SRV_MAGIC && srv->Resource) {
                VC7_UMD_RESOURCE *sres = srv->Resource;
                if ((srv->Dimension == D3D10DDIRESOURCE_BUFFER ||
                     srv->Dimension == D3D11DDIRESOURCE_BUFFEREX) &&
                    sres->ActiveGpuVa != 0ull) {
                    if (!EnsureLiveBufferVa(Dev, sres, Arena)) {
                        return FALSE;
                    }
                    BOOL isRaw = ((srv->BufferFlags & D3D11_DDI_BUFFEREX_SRV_FLAG_RAW) != 0u);
                    BOOL isStruct = !isRaw &&
                                    ((sres->MiscFlags & D3D11_DDI_RESOURCE_MISC_BUFFER_STRUCTURED) != 0u) &&
                                    (sres->ByteStride > 0u);
                    UINT32 elemStride = isRaw ? 4u
                                      : isStruct ? sres->ByteStride
                                                 : Vc7UmdDxgiFormatBpp(srv->ViewFormat);
                    if (elemStride == 0u) {
                        elemStride = 4u;
                    }
                    UINT64 byteOff  = (UINT64)srv->FirstElement * (UINT64)elemStride;
                    UINT64 maxBytes = (byteOff < sres->SizeBytes) ? (sres->SizeBytes - byteOff) : 0ull;
                    UINT32 numElems = srv->NumElements;
                    if (numElems == 0u || (UINT64)numElems * (UINT64)elemStride > maxBytes) {
                        numElems = (UINT32)(maxBytes / elemStride);
                    }
                    UINT32 byteSize = numElems * elemStride;
                    if (byteSize > 0u && !isRaw && !isStruct && srv->InternalFormat != VC7_FMT_UNKNOWN) {
                        UINT32 bufVa   = (UINT32)(sres->ActiveGpuVa + byteOff);
                        UINT32 stateVa = 0u;
                        UINT8 *dst = Vc7V3dArenaAlloc(Arena, 32u, 32u, &stateVa);
                        if (!dst) {
                            return FALSE;
                        }
                        if (Vc7V3dPackBufferTextureState71(srv->InternalFormat, bufVa, numElems, dst)) {
                            if (!sres->ArenaRenamed) {
                                sres->LastReadFence = pendingFence;
                            }
                            OutBindings->Textures[i].StateGpuVa  = stateVa;
                            OutBindings->Textures[i].Width       = numElems;
                            OutBindings->Textures[i].Height      = 1u;
                            OutBindings->Textures[i].Depth       = 1u;
                            OutBindings->Textures[i].MipLevels   = 1u;
                            OutBindings->Textures[i].SampleCount = 1u;
                            continue;
                        }
                    }
                } else if (RefreshSrvTextureState(Dev, srv)) {
                    UINT32 stateVa = (canCacheArena && srv->CachedArenaEpoch == Dev->ArenaEpoch)
                        ? srv->CachedArenaVa : 0u;
                    if (stateVa == 0u) {
                        UINT8 *dst = Vc7V3dArenaAlloc(Arena, 32u, 32u, &stateVa);
                        if (!dst) {
                            return FALSE;
                        }
                        memcpy(dst, srv->TexStateBytes, 32u);
                        if (canCacheArena) {
                            srv->CachedArenaVa    = stateVa;
                            srv->CachedArenaEpoch = Dev->ArenaEpoch;
                        }
                    }
                    OutBindings->Textures[i].StateGpuVa  = stateVa;
                    OutBindings->Textures[i].Width       = MinifyDim(sres->Width, srv->MostDetailedMip);
                    OutBindings->Textures[i].Height      = MinifyDim(sres->Height, srv->MostDetailedMip);
                    OutBindings->Textures[i].Depth       = (srv->Dimension == D3D10DDIRESOURCE_TEXTURE3D ||
                                                            sres->Dimension == D3D10DDIRESOURCE_TEXTURE3D)
                        ? MinifyDim(sres->Depth, srv->MostDetailedMip) : srv->ArraySize;
                    OutBindings->Textures[i].MipLevels   = srv->MipLevels;
                    OutBindings->Textures[i].SampleCount = sres->SampleCount;
                    sres->LastReadFence                  = pendingFence;
                    continue;
                }
            }
            OutBindings->Textures[i].StateGpuVa  = dummyTexVa;
            OutBindings->Textures[i].Width       = 1u;
            OutBindings->Textures[i].Height      = 1u;
            OutBindings->Textures[i].Depth       = 1u;
            OutBindings->Textures[i].MipLevels   = 1u;
            OutBindings->Textures[i].SampleCount = 1u;
        }

        /* 3. Samplers referenced by this compiled stage */
        for (UINT32 s = 0u; s < bin->SampCount; ++s) {
            UINT32 i = bin->SampSlotMap[s];
            if (i >= VC7_MAX_SAMPLERS || (sampDoneMask & (1u << i)) != 0u) {
                continue;
            }
            sampDoneMask |= (1u << i);

            VC7_UMD_SAMPLER *samp = Stage ? Stage->Sampler[i] : NULL;
            if (samp && samp->Magic == VC7_UMD_SAMPLER_MAGIC) {
                UINT32 sampVa = (canCacheArena && samp->CachedArenaEpoch == Dev->ArenaEpoch)
                    ? samp->CachedArenaVa : 0u;
                if (sampVa == 0u) {
                    UINT8 *dst = Vc7V3dArenaAlloc(Arena, 32u, 32u, &sampVa);
                    if (!dst) {
                        return FALSE;
                    }
                    memcpy(dst, samp->SamplerStateBytes, 32u);
                    if (canCacheArena) {
                        samp->CachedArenaVa    = sampVa;
                        samp->CachedArenaEpoch = Dev->ArenaEpoch;
                    }
                }
                OutBindings->Samplers[i].StateGpuVa = sampVa;
            } else {
                OutBindings->Samplers[i].StateGpuVa = dummySampVa;
            }
        }

        /* 4. Raw / Structured Buffer SRVs & UAV SSBOs referenced by this compiled stage */
        for (UINT32 sb = 0u; sb < bin->SsboCount; ++sb) {
            UINT32 rawSlot = bin->SsboSlotMap[sb];
            if ((rawSlot & VC7_SSBO_SRV_FLAG) != 0u) {
                UINT32 i = rawSlot & ~VC7_SSBO_SRV_FLAG;
                if (i >= VC7_MAX_SRVS) {
                    continue;
                }
                UINT64 bit = 1ull << (i & 63u);
                if ((srvSsboDoneMask[i >> 6] & bit) != 0ull) {
                    continue;
                }
                srvSsboDoneMask[i >> 6] |= bit;

                OutBindings->SrvSsboGpuVa[i] = dummyZeroVa;
                OutBindings->SrvSsboSize[i]  = 256u;

                VC7_UMD_SRV *srv = Stage ? Stage->Srv[i] : NULL;
                if (srv && srv->Magic == VC7_UMD_SRV_MAGIC && srv->Resource &&
                    (srv->Dimension == D3D10DDIRESOURCE_BUFFER ||
                     srv->Dimension == D3D11DDIRESOURCE_BUFFEREX) &&
                    srv->Resource->ActiveGpuVa != 0ull) {
                    VC7_UMD_RESOURCE *sres = srv->Resource;
                    if (!EnsureLiveBufferVa(Dev, sres, Arena)) {
                        return FALSE;
                    }
                    BOOL isRaw = ((srv->BufferFlags & D3D11_DDI_BUFFEREX_SRV_FLAG_RAW) != 0u);
                    BOOL isStruct = !isRaw &&
                                    ((sres->MiscFlags & D3D11_DDI_RESOURCE_MISC_BUFFER_STRUCTURED) != 0u) &&
                                    (sres->ByteStride > 0u);
                    UINT32 elemStride = isRaw ? 4u
                                      : isStruct ? sres->ByteStride
                                                 : Vc7UmdDxgiFormatBpp(srv->ViewFormat);
                    if (elemStride == 0u) {
                        elemStride = 4u;
                    }
                    UINT64 byteOff  = (UINT64)srv->FirstElement * (UINT64)elemStride;
                    UINT64 maxBytes = (byteOff < sres->SizeBytes) ? (sres->SizeBytes - byteOff) : 0ull;
                    UINT32 numElems = srv->NumElements;
                    if (numElems == 0u || (UINT64)numElems * (UINT64)elemStride > maxBytes) {
                        numElems = (UINT32)(maxBytes / elemStride);
                    }
                    UINT32 byteSize = numElems * elemStride;
                    if (byteSize > 0u) {
                        OutBindings->SrvSsboGpuVa[i] = (UINT32)(sres->ActiveGpuVa + byteOff);
                        OutBindings->SrvSsboSize[i]  = byteSize;
                        if (!sres->ArenaRenamed) {
                            sres->LastReadFence = pendingFence;
                        }
                    }
                }
            } else {
                UINT32 i = rawSlot;
                if (i >= VC7_MAX_UAVS || (uavDoneMask & (1u << i)) != 0u) {
                    continue;
                }
                uavDoneMask |= (1u << i);

                const VC7_UMD_UAV *uav = Uavs ? Uavs[i] : NULL;
                if (uav && uav->Magic == VC7_UMD_UAV_MAGIC && uav->Resource && uav->Resource->ActiveGpuVa != 0ull) {
                    VC7_UMD_RESOURCE *ures = uav->Resource;
                    if (!EnsureLiveBufferVa(Dev, ures, Arena)) {
                        return FALSE;
                    }
                    if (ures->Bo.Tier == Vc7TierCachedReadback) {
                        if (ures->CpuCacheDirty && SUCCEEDED(Vc7UmdMaintainStagingCache(Dev, ures))) {
                            ures->CpuCacheDirty    = FALSE;
                            ures->DirtySubresource = 0xFFFFFFFFu;
                        }
                        ures->GpuWroteNeedsCacheInval = TRUE;
                    }
                    if (ures->IsLinear) {
                        ures->ShadowUifDirty = TRUE;
                    }
                    OutBindings->SsboGpuVa[i] = (UINT32)(ures->ActiveGpuVa + uav->ByteOffset);
                    OutBindings->SsboSize[i]  = uav->ByteSize;
                    ures->LastWriteFence      = pendingFence;
                } else {
                    OutBindings->SsboGpuVa[i] = dummyZeroVa;
                    OutBindings->SsboSize[i]  = 256u;
                }
            }
        }

        /* 5. Storage Images / Typed-Buffer UAVs (BD-08: V3D 7.1 TMU image_load_store) */
        for (UINT32 im = 0u; im < bin->ImgCount; ++im) {
            UINT32 i = bin->ImgSlotMap[im];
            if (i >= VC7_MAX_UAVS || (imgDoneMask & (1u << i)) != 0u) {
                continue;
            }
            imgDoneMask |= (1u << i);

            VC7_UMD_UAV *uav = Uavs ? Uavs[i] : NULL;
            if (uav && uav->Magic == VC7_UMD_UAV_MAGIC && uav->Resource) {
                VC7_UMD_RESOURCE *ures = uav->Resource;
                if ((uav->Dimension == D3D10DDIRESOURCE_BUFFER ||
                     uav->Dimension == D3D11DDIRESOURCE_BUFFEREX) &&
                    ures->ActiveGpuVa != 0ull) {
                    if (!EnsureLiveBufferVa(Dev, ures, Arena)) {
                        return FALSE;
                    }
                    UINT32 elemStride = Vc7UmdDxgiFormatBpp(uav->ViewFormat);
                    if (elemStride == 0u) {
                        elemStride = 4u;
                    }
                    UINT32 numElems = (uav->NumElements > 0u)
                        ? uav->NumElements
                        : (uav->ByteSize / elemStride);
                    if (numElems > 0u && uav->InternalFormat != VC7_FMT_UNKNOWN) {
                        UINT32 bufVa   = (UINT32)(ures->ActiveGpuVa + uav->ByteOffset);
                        UINT32 stateVa = 0u;
                        UINT8 *dst = Vc7V3dArenaAlloc(Arena, 32u, 32u, &stateVa);
                        if (!dst) {
                            return FALSE;
                        }
                        if (Vc7V3dPackBufferTextureState71(uav->InternalFormat, bufVa, numElems, dst)) {
                            if (ures->Bo.Tier == Vc7TierCachedReadback) {
                                if (ures->CpuCacheDirty && SUCCEEDED(Vc7UmdMaintainStagingCache(Dev, ures))) {
                                    ures->CpuCacheDirty    = FALSE;
                                    ures->DirtySubresource = 0xFFFFFFFFu;
                                }
                                ures->GpuWroteNeedsCacheInval = TRUE;
                            }
                            ures->LastWriteFence                = pendingFence;
                            OutBindings->Images[i].StateGpuVa   = stateVa;
                            OutBindings->Images[i].Width        = numElems;
                            OutBindings->Images[i].Height       = 1u;
                            OutBindings->Images[i].Depth        = 1u;
                            OutBindings->Images[i].MipLevels    = 1u;
                            OutBindings->Images[i].SampleCount  = 1u;
                            continue;
                        }
                    }
                } else if (RefreshUavTextureState(Dev, uav)) {
                    UINT32 stateVa = (canCacheArena && uav->CachedArenaEpoch == Dev->ArenaEpoch)
                        ? uav->CachedArenaVa : 0u;
                    if (stateVa == 0u) {
                        UINT8 *dst = Vc7V3dArenaAlloc(Arena, 32u, 32u, &stateVa);
                        if (!dst) {
                            return FALSE;
                        }
                        memcpy(dst, uav->TexStateBytes, 32u);
                        if (canCacheArena) {
                            uav->CachedArenaVa    = stateVa;
                            uav->CachedArenaEpoch = Dev->ArenaEpoch;
                        }
                    }
                    if (ures->Bo.Tier == Vc7TierCachedReadback) {
                        if (ures->CpuCacheDirty && SUCCEEDED(Vc7UmdMaintainStagingCache(Dev, ures))) {
                            ures->CpuCacheDirty    = FALSE;
                            ures->DirtySubresource = 0xFFFFFFFFu;
                        }
                        ures->GpuWroteNeedsCacheInval = TRUE;
                    }
                    OutBindings->Images[i].StateGpuVa  = stateVa;
                    OutBindings->Images[i].Width       = MinifyDim(ures->Width, uav->MipSlice);
                    OutBindings->Images[i].Height      = MinifyDim(ures->Height, uav->MipSlice);
                    OutBindings->Images[i].Depth       = (uav->Dimension == D3D10DDIRESOURCE_TEXTURE3D ||
                                                          ures->Dimension == D3D10DDIRESOURCE_TEXTURE3D)
                        ? MinifyDim(ures->Depth, uav->MipSlice) : uav->ArraySize;
                    OutBindings->Images[i].MipLevels   = 1u;
                    OutBindings->Images[i].SampleCount = ures->SampleCount;
                    ures->GpuModifiedUif               = TRUE;
                    if (ures->UifShadow) {
                        Vc7UmdDropUifShadow(Dev, ures, FALSE);
                    }
                    ures->LastWriteFence               = pendingFence;
                    continue;
                }
            }
            OutBindings->Images[i].StateGpuVa  = dummyTexVa;
            OutBindings->Images[i].Width       = 1u;
            OutBindings->Images[i].Height      = 1u;
            OutBindings->Images[i].Depth       = 1u;
            OutBindings->Images[i].MipLevels   = 1u;
            OutBindings->Images[i].SampleCount = 1u;
        }
    }
    return TRUE;
}

static BOOL UpdateStageUbosOnly(
    VC7_UMD_DEVICE *Dev,
    VC7_GPU_ARENA *Arena,
    const VC7_UMD_STAGE_BINDINGS *Stage,
    const VC7_QPU_BINARY *BinA,
    const VC7_QPU_BINARY *BinB,
    VC7_RESOURCE_BINDINGS *OutBindings)
{
    UINT32 dummyUboZeroVa       = (UINT32)(Dev->DummyBo.GpuVa + VC7_DUMMY_UBO_ZERO_OFF);
    UINT64 pendingFence         = Dev->NextFenceValue + 1ull;
    const VC7_QPU_BINARY *bins[2] = { BinA, BinB };
    UINT32 uboDoneMask          = 0u;

    OutBindings->DummyZeroGpuVa = dummyUboZeroVa;
    OutBindings->UboGpuVa[0]    = dummyUboZeroVa;
    OutBindings->UboSize[0]     = 65536u;

    for (UINT32 bi = 0u; bi < 2u; ++bi) {
        const VC7_QPU_BINARY *bin = bins[bi];
        if (!bin) {
            continue;
        }
        for (UINT32 u = 0u; u < bin->UboCount; ++u) {
            UINT32 i = bin->UboSlotMap[u];
            if (i >= VC7_MAX_CBVS || (uboDoneMask & (1u << i)) != 0u) {
                continue;
            }
            uboDoneMask |= (1u << i);

            VC7_UMD_RESOURCE *cb = Stage ? Stage->Cb[i] : NULL;
            if (cb && cb->Magic == VC7_UMD_RESOURCE_MAGIC && cb->ActiveGpuVa != 0ull) {
                if (!EnsureLiveBufferVa(Dev, cb, Arena)) {
                    return FALSE;
                }
                UINT32 off = Stage->CbOffsetBytes[i];
                UINT32 sz  = Stage->CbSizeBytes[i];
                if (off >= cb->SizeBytes) {
                    off = 0u;
                }
                if (sz == 0u || (UINT64)off + (UINT64)sz > cb->SizeBytes) {
                    sz = (UINT32)(cb->SizeBytes - off);
                }
                OutBindings->UboGpuVa[i] = (UINT32)(cb->ActiveGpuVa + off);
                OutBindings->UboSize[i]  = sz;
                if (!cb->ArenaRenamed) {
                    cb->LastReadFence = pendingFence;
                }
            } else {
                OutBindings->UboGpuVa[i] = dummyUboZeroVa;
                OutBindings->UboSize[i]  = 65536u;
            }
        }
    }
    return TRUE;
}

static void RecordOcclusionDraw(VC7_UMD_DEVICE *Dev)
{
    if (!Dev || !Dev->ActiveOcclusionHead || !Dev->QueryPoolBo.CpuPtr) {
        return;
    }
    for (VC7_UMD_QUERY *q = Dev->ActiveOcclusionHead; q != NULL; q = q->ActiveNext) {
        if (q->Active && q->PoolSlot >= 0 && (UINT32)q->PoolSlot < VC7_UMD_QUERY_SLOT_COUNT) {
            VC7_QUERY_SLOT_DATA *slot = (VC7_QUERY_SLOT_DATA *)((UINT8 *)Dev->QueryPoolBo.CpuPtr +
                (SIZE_T)(UINT32)q->PoolSlot * VC7_UMD_QUERY_SLOT_BYTES);
            slot->OcclusionSamples++;
        }
    }
}

static BOOL IsPredicatedOut(VC7_UMD_DEVICE *Dev)
{
    VC7_UMD_QUERY *pred = Dev->State.PredicateQuery;
    if (!pred || pred->Magic != VC7_UMD_QUERY_MAGIC) {
        return FALSE;
    }
    if (pred->Type == D3D10DDI_QUERY_OCCLUSIONPREDICATE ||
        pred->Type == D3D10DDI_QUERY_OCCLUSION) {
        /* When PredicateValue == FALSE, skip if 0 samples; TRUE skips if > 0 samples */
        if (pred->PoolSlot >= 0 && Dev->QueryPoolBo.CpuPtr) {
            VC7_QUERY_SLOT_DATA *slot = (VC7_QUERY_SLOT_DATA *)((UINT8 *)Dev->QueryPoolBo.CpuPtr +
                (SIZE_T)(UINT32)pred->PoolSlot * VC7_UMD_QUERY_SLOT_BYTES);
            BOOL passed = (slot->OcclusionSamples != 0ull);
            return (passed == Dev->State.PredicateValue) ? TRUE : FALSE;
        }
    }
    return FALSE;
}

static void EmitDrawCommon(
    VC7_UMD_DEVICE *Dev,
    BOOL Indexed,
    UINT32 IndexOrVertexCount,
    UINT32 StartIndexOrVertex,
    INT32 BaseVertex,
    UINT32 InstanceCount,
    UINT32 StartInstance)
{
    if (!Dev || Dev->Magic != VC7_UMD_DEVICE_MAGIC || !Dev->RingInitialized) {
        return;
    }
    if (IndexOrVertexCount == 0u || InstanceCount == 0u || IsPredicatedOut(Dev)) {
        return;
    }

    VC7_UMD_SHADER *vs = Dev->State.Vs;
    VC7_UMD_SHADER *gs = Dev->State.Gs;
    VC7_UMD_SHADER *ps = Dev->State.Ps;
    if (!vs || !vs->Valid || !vs->DxbcBytes) {
        return;
    }
    if (Dev->DirtyUifShadowHead != NULL) {
        Vc7UmdFlushDirtyUifShadows(Dev);
    }
    const BOOL hasGs = (gs != NULL && gs->Valid && gs->DxbcBytes != NULL && gs->DxbcSize > 0u);

    /* Ultra-fast same-pass hot-draw path (WebGL Aquarium, DWM/Skia scissor-clipped UI, Dolphin):
     * When ActivePass & ScratchDraw are validated for CurRingSlot and RTs/GS/OM-UAVs are unchanged,
     * resolve same-pass VS/PS/InputLayout/Blend/Topology switches via the 4-way VariantCache and
     * update only dirty bindings and fixed-function state in-place! */
    const UINT32 kHardPipelineDirtyMask =
        VC7_DIRTY_GS | VC7_DIRTY_RT | VC7_DIRTY_UAV;
    VC7_UMD_ACTIVE_PASS *hotAp = &Dev->ActivePass;
    if (hotAp->Active &&
        hotAp->ScratchDrawValid &&
        hotAp->DrawCount > 0u &&
        hotAp->RingSlot == Dev->CurRingSlot &&
        !hotAp->Builder.HasResolveRt0 &&
        !hotAp->DiscardedAny &&
        Dev->PendingClearCount == 0u &&
        Dev->LastCompiledProg != NULL &&
        (Dev->DirtyFlags & kHardPipelineDirtyMask) == 0u) {
        const UINT32 dirty        = Dev->DirtyFlags;
        const BOOL hotShaderOrLayoutDirty =
            ((dirty & (VC7_DIRTY_VS | VC7_DIRTY_PS | VC7_DIRTY_LAYOUT)) != 0u);
        const BOOL canHotResolve  =
            !hotShaderOrLayoutDirty ||
            (!hasGs && !Dev->LastCompiledFsKey.HasGs && !(ps && ps->Valid && ps->UsesTypedUavImages));

        VC7_PRIM_TOPOLOGY hotTopo = ConvertTopology(Dev->State.Topology);
        BOOL hotPoints            = (hotTopo == VC7_PRIM_POINTS);
        BOOL hotLines             = (hotTopo == VC7_PRIM_LINES || hotTopo == VC7_PRIM_LINE_STRIP ||
                                     hotTopo == VC7_PRIM_LINES_ADJ || hotTopo == VC7_PRIM_LINE_STRIP_ADJ);

        const VC7_PROG_CACHE_ENTRY *hotProg = NULL;
        VC7_FS_COMPILE_KEY hotFsKey         = Dev->LastCompiledFsKey;
        VC7_UMD_SHADER *prevVs              = Dev->LastCompiledVs;
        VC7_UMD_SHADER *prevPs              = Dev->LastCompiledPs;
        BOOL progChanged                    = FALSE;

        if (canHotResolve) {
            if ((dirty & VC7_DIRTY_LAYOUT) != 0u) {
                hotFsKey.VaSwapRbMask = Dev->State.InputLayout ? Dev->State.InputLayout->VaSwapRbMask : 0u;
            }
            if ((dirty & VC7_DIRTY_TOPOLOGY) != 0u) {
                hotFsKey.IsPoints = hotPoints ? true : false;
                hotFsKey.IsLines  = hotLines ? true : false;
            }
            if ((dirty & (VC7_DIRTY_BLEND | VC7_DIRTY_PS)) != 0u) {
                hotFsKey.SampleAlphaToCoverage =
                    (Dev->State.BlendState && Dev->State.BlendState->AlphaToCoverageEnable) ? true : false;
                hotFsKey.SoftwareBlend = false;
                hotFsKey.Rt0Format     = (VC7_PIXEL_FORMAT)0;
                hotFsKey.BlendColorOp  = (VC7_BLEND_OP)0;
                hotFsKey.BlendSrcColor = (VC7_BLEND_FACTOR)0;
                hotFsKey.BlendDstColor = (VC7_BLEND_FACTOR)0;
                hotFsKey.BlendAlphaOp  = (VC7_BLEND_OP)0;
                hotFsKey.BlendSrcAlpha = (VC7_BLEND_FACTOR)0;
                hotFsKey.BlendDstAlpha = (VC7_BLEND_FACTOR)0;
                if (Dev->State.Rtvs[0] != NULL && Dev->State.BlendState != NULL && ps != NULL && ps->Valid) {
                    const VC7_BLEND_STATE *rt0B = &Dev->State.BlendState->Rt[0];
                    if (rt0B->Enabled && rt0B->WriteMask != 0u &&
                        (IsDualSourceBlendFactor(rt0B->SrcColor) ||
                         IsDualSourceBlendFactor(rt0B->DstColor) ||
                         IsDualSourceBlendFactor(rt0B->SrcAlpha) ||
                         IsDualSourceBlendFactor(rt0B->DstAlpha))) {
                        hotFsKey.SoftwareBlend = true;
                        hotFsKey.Rt0Format     = Dev->State.Rtvs[0]->InternalFormat;
                        hotFsKey.BlendColorOp  = rt0B->ColorOp;
                        hotFsKey.BlendSrcColor = rt0B->SrcColor;
                        hotFsKey.BlendDstColor = rt0B->DstColor;
                        hotFsKey.BlendAlphaOp  = rt0B->AlphaOp;
                        hotFsKey.BlendSrcAlpha = rt0B->SrcAlpha;
                        hotFsKey.BlendDstAlpha = rt0B->DstAlpha;
                    }
                }
            }

            if (prevVs == vs && prevPs == ps &&
                memcmp(&Dev->LastCompiledFsKey, &hotFsKey, sizeof(hotFsKey)) == 0) {
                hotProg = Dev->LastCompiledProg;
            } else {
                hotProg = LookupVariantCache4Way(Dev, vs, hasGs ? gs : NULL, ps, &hotFsKey, NULL);
                if (hotProg != NULL) {
                    progChanged = TRUE;
                }
            }
        }

        if (hotProg != NULL) {
            if ((dirty & (VC7_DIRTY_SRV | VC7_DIRTY_VS | VC7_DIRTY_PS)) != 0u) {
                if ((dirty & (VC7_DIRTY_SRV | VC7_DIRTY_VS)) != 0u) {
                    CheckAndResolveStageSrvHazards(Dev, &Dev->State.VsStage);
                }
                if (hasGs && (dirty & VC7_DIRTY_SRV) != 0u) {
                    CheckAndResolveStageSrvHazards(Dev, &Dev->State.GsStage);
                }
                if ((dirty & (VC7_DIRTY_SRV | VC7_DIRTY_PS)) != 0u) {
                    CheckAndResolveStageSrvHazards(Dev, &Dev->State.PsStage);
                }
            }
            VC7_RING_SLOT *hotSlot = &Dev->Ring[Dev->CurRingSlot];
            UINT32 arenaAvail = (hotSlot->Arena.Capacity > hotSlot->Arena.Offset)
                ? (hotSlot->Arena.Capacity - hotSlot->Arena.Offset) : 0u;
            UINT32 minHotHeadroom = (hotSlot->Arena.Capacity >= 4u * 1024u * 1024u)
                ? (384u * 1024u) : (96u * 1024u);
            if (hotAp->Active &&
                hotAp->ScratchDrawValid &&
                hotAp->RingSlot == Dev->CurRingSlot &&
                arenaAvail >= minHotHeadroom &&
                hotAp->Builder.BclPos + 1024u < hotAp->Builder.BclCap - 1024u) {
                VC7_DRAW_CALL &draw  = Dev->ScratchDraw;
                BOOL hotOk           = TRUE;
                UINT64 pendingFence  = Dev->NextFenceValue + 1ull;

                /* Validate & stage Viewport/Scissor/Raster into locals first so an empty scissor
                 * returns early without corrupting ScratchDraw, LastCompiled*, or DirtyFlags. */
                if ((dirty & (VC7_DIRTY_VIEWPORT | VC7_DIRTY_SCISSOR | VC7_DIRTY_RASTER)) != 0u) {
                    UINT32 rtW = hotAp->Builder.Rt.Width;
                    UINT32 rtH = hotAp->Builder.Rt.Height;
                    VC7_VIEWPORT newVp = {};
                    if (Dev->State.NumViewports > 0u) {
                        const D3D10_DDI_VIEWPORT *vp = &Dev->State.Viewports[0];
                        newVp.TopLeftX    = vp->TopLeftX;
                        newVp.TopLeftY    = vp->TopLeftY;
                        newVp.Width       = vp->Width;
                        newVp.Height      = vp->Height;
                        newVp.MinDepth    = vp->MinDepth;
                        newVp.MaxDepth    = vp->MaxDepth;
                        newVp.FlipYForD3d = true;
                    } else {
                        newVp.TopLeftX    = 0.0f;
                        newVp.TopLeftY    = 0.0f;
                        newVp.Width       = (FLOAT)rtW;
                        newVp.Height      = (FLOAT)rtH;
                        newVp.MinDepth    = 0.0f;
                        newVp.MaxDepth    = 1.0f;
                        newVp.FlipYForD3d = true;
                    }

                    INT32 scL = 0, scT = 0, scR = (INT32)rtW, scB = (INT32)rtH;
                    if (Dev->State.RasterizerState && Dev->State.RasterizerState->ScissorEnable) {
                        if (Dev->State.NumScissorRects > 0u) {
                            scL = Dev->State.ScissorRects[0].left;
                            scT = Dev->State.ScissorRects[0].top;
                            scR = Dev->State.ScissorRects[0].right;
                            scB = Dev->State.ScissorRects[0].bottom;
                        } else {
                            return;
                        }
                    } else if (Dev->State.NumViewports > 0u) {
                        INT32 vpL = (INT32)floorf(newVp.TopLeftX);
                        INT32 vpT = (INT32)floorf(newVp.TopLeftY);
                        INT32 vpR = (INT32)ceilf(newVp.TopLeftX + newVp.Width);
                        INT32 vpB = (INT32)ceilf(newVp.TopLeftY + newVp.Height);
                        if (vpL > scL) scL = vpL;
                        if (vpT > scT) scT = vpT;
                        if (vpR < scR) scR = vpR;
                        if (vpB < scB) scB = vpB;
                    }
                    if (scL < 0) scL = 0;
                    if (scT < 0) scT = 0;
                    if (scR > (INT32)rtW) scR = (INT32)rtW;
                    if (scB > (INT32)rtH) scB = (INT32)rtH;
                    if (scL >= scR || scT >= scB) {
                        return;
                    }

                    draw.Viewport       = newVp;
                    draw.Scissor.Left   = (UINT32)scL;
                    draw.Scissor.Top    = (UINT32)scT;
                    draw.Scissor.Right  = (UINT32)scR;
                    draw.Scissor.Bottom = (UINT32)scB;
                    if (Dev->State.RasterizerState) {
                        draw.Raster = Dev->State.RasterizerState->State;
                    } else {
                        memset(&draw.Raster, 0, sizeof(draw.Raster));
                        draw.Raster.CullMode              = VC7_CULL_BACK;
                        draw.Raster.FrontCounterClockwise = false;
                        draw.Raster.DepthClipEnable       = true;
                        draw.Raster.Wireframe             = false;
                    }
                }

                if (progChanged) {
                    draw.Program           = &hotProg->Graphics;
                    draw.CoordCodeGpuVa    = hotProg->CoordCodeGpuVa;
                    draw.VsCodeGpuVa       = hotProg->VsCodeGpuVa;
                    draw.FsCodeGpuVa       = hotProg->FsCodeGpuVa;
                    draw.GsBinCodeGpuVa    = hotProg->GsBinCodeGpuVa;
                    draw.GsCodeGpuVa       = hotProg->GsCodeGpuVa;
                    Dev->LastCompiledVs    = vs;
                    Dev->LastCompiledGs    = hasGs ? gs : NULL;
                    Dev->LastCompiledPs    = ps;
                    Dev->LastCompiledFsKey = hotFsKey;
                    Dev->LastCompiledProg  = hotProg;
                }

                if ((dirty & VC7_DIRTY_DEPTH_STENCIL) != 0u) {
                    VC7_UMD_DSV *hotDsv = Dev->State.Dsv;
                    if (Dev->State.DepthStencilState) {
                        draw.Depth            = Dev->State.DepthStencilState->State;
                        draw.Depth.StencilRef = (UINT8)(Dev->State.StencilRef & 0xFFu);
                    } else {
                        memset(&draw.Depth, 0, sizeof(draw.Depth));
                        draw.Depth.DepthTestEnable  = (hotDsv != NULL);
                        draw.Depth.DepthWriteEnable = (hotDsv != NULL);
                        draw.Depth.DepthFunc        = VC7_CMP_LESS;
                        draw.Depth.StencilEnable    = false;
                    }
                    if (!hotDsv) {
                        draw.Depth.DepthTestEnable  = false;
                        draw.Depth.DepthWriteEnable = false;
                        draw.Depth.StencilEnable    = false;
                    } else if (hotDsv->Resource && draw.Depth.StencilEnable && draw.Depth.StencilWriteMask != 0u) {
                        hotDsv->Resource->StencilNonZero = TRUE;
                    }
                }

                const BOOL psNullToggled    = ((prevPs != NULL) != (ps != NULL));
                const BOOL needBlendRefresh = ((dirty & VC7_DIRTY_BLEND) != 0u) || psNullToggled;
                if (needBlendRefresh) {
                    UINT32 drawRtCnt = (hotAp->RtCount > 0u && hotAp->RtCount <= VC7_MAX_RENDER_TARGETS)
                        ? hotAp->RtCount : 1u;
                    draw.MrtCount = drawRtCnt;
                    for (UINT32 ri = 0u; ri < drawRtCnt; ++ri) {
                        VC7_BLEND_STATE *dstB = &draw.MrtBlends[ri];
                        if (Dev->State.BlendState) {
                            *dstB = Dev->State.BlendState->Rt[ri];
                            memcpy(dstB->BlendFactor, Dev->State.BlendFactor, sizeof(dstB->BlendFactor));
                        } else {
                            memset(dstB, 0, sizeof(*dstB));
                            dstB->Enabled   = false;
                            dstB->WriteMask = 0xFu;
                        }
                        const BOOL writeMaskedOut = (hotAp->RtFmt[ri] == VC7_FMT_A8_UNORM)
                            ? ((dstB->WriteMask & 0x8u) == 0u)
                            : (dstB->WriteMask == 0u);
                        if (!ps || writeMaskedOut) {
                            dstB->Enabled            = false;
                            dstB->WriteMask          = 0u;
                            dstB->DisableColorWrites = true;
                        }
                    }
                    draw.Blend         = draw.MrtBlends[0];
                    draw.HasSampleMask = true;
                    draw.SampleMask    = Dev->State.SampleMask;
                }

                if ((dirty & (VC7_DIRTY_VB | VC7_DIRTY_LAYOUT)) != 0u) {
                    VC7_UMD_ELEMENT_LAYOUT *il = Dev->State.InputLayout;
                    if (il && il->NumElements > 0u) {
                        UINT32 maxReg = 0u;
                        for (UINT32 i = 0u; i < il->NumElements; ++i) {
                            if (il->Elements[i].InputRegister < VC7_MAX_VERTEX_ATTRIBS &&
                                il->Elements[i].InputRegister > maxReg) {
                                maxReg = il->Elements[i].InputRegister;
                            }
                        }
                        UINT32 dummyZeroVa = (UINT32)(Dev->DummyBo.GpuVa + VC7_DUMMY_ZERO_OFF);
                        for (UINT32 r = 0u; r <= maxReg; ++r) {
                            draw.Attrs[r].Location        = r;
                            draw.Attrs[r].BufferGpuVa     = dummyZeroVa;
                            draw.Attrs[r].BufferSizeBytes = 256u;
                            draw.Attrs[r].OffsetBytes     = 0u;
                            draw.Attrs[r].StrideBytes     = 0u;
                            draw.Attrs[r].InstanceDivisor = 0u;
                            draw.Attrs[r].Format          = VC7_VFMT_R32G32B32A32_FLOAT;
                        }
                        for (UINT32 i = 0u; i < il->NumElements; ++i) {
                            const VC7_UMD_INPUT_ELEMENT *el = &il->Elements[i];
                            if (el->InputRegister >= VC7_MAX_VERTEX_ATTRIBS ||
                                el->InputSlot >= VC7_UMD_MAX_VB_SLOTS) {
                                continue;
                            }
                            VC7_UMD_RESOURCE *vb = Dev->State.VertexBuffers[el->InputSlot];
                            if (!vb || vb->ActiveGpuVa == 0ull) {
                                continue;
                            }
                            UINT64 vbByteOff = (UINT64)Dev->State.VbOffsets[el->InputSlot] +
                                               (UINT64)el->AlignedByteOffset;
                            if (vbByteOff >= vb->SizeBytes) {
                                continue;
                            }
                            if (!EnsureLiveBufferVa(Dev, vb, hotAp->Builder.Arena)) {
                                hotOk = FALSE;
                                break;
                            }
                            UINT32 loc                      = el->InputRegister;
                            draw.Attrs[loc].Location        = loc;
                            draw.Attrs[loc].BufferGpuVa     = (UINT32)vb->ActiveGpuVa;
                            draw.Attrs[loc].BufferSizeBytes = (UINT32)vb->SizeBytes;
                            draw.Attrs[loc].OffsetBytes     = (UINT32)vbByteOff;
                            draw.Attrs[loc].StrideBytes     = Dev->State.VbStrides[el->InputSlot];
                            draw.Attrs[loc].InstanceDivisor = el->PerInstance
                                ? (el->InstanceDataStepRate ? el->InstanceDataStepRate : 1u)
                                : 0u;
                            draw.Attrs[loc].Format          = el->Vc7Format;
                            if (!vb->ArenaRenamed) {
                                vb->LastReadFence = pendingFence;
                            }
                        }
                        draw.AttrCount = maxReg + 1u;
                    } else {
                        draw.AttrCount = 0u;
                    }
                }

                if (hotOk) {
                    const BOOL srvOrSampDirty = ((dirty & (VC7_DIRTY_SRV | VC7_DIRTY_SAMPLER)) != 0u);
                    const BOOL cbDirty        = ((dirty & VC7_DIRTY_CB) != 0u);
                    const BOOL rebuildVs      = srvOrSampDirty || (progChanged && (prevVs != vs));
                    const BOOL rebuildGs      = hasGs && srvOrSampDirty;
                    const BOOL rebuildFs      = srvOrSampDirty || progChanged;

                    if (rebuildVs) {
                        if (!BuildStageResourceBindings(Dev, hotAp->Builder.Arena, &Dev->State.VsStage, NULL,
                                                        &hotProg->Graphics.Vs, &hotProg->Graphics.Coord, &draw.VsBindings)) {
                            hotOk = FALSE;
                        }
                    } else if (cbDirty) {
                        if (!UpdateStageUbosOnly(Dev, hotAp->Builder.Arena, &Dev->State.VsStage,
                                                 &hotProg->Graphics.Vs, &hotProg->Graphics.Coord, &draw.VsBindings)) {
                            hotOk = FALSE;
                        }
                    }

                    if (hotOk && hasGs) {
                        if (rebuildGs) {
                            if (!BuildStageResourceBindings(Dev, hotAp->Builder.Arena, &Dev->State.GsStage, NULL,
                                                            &hotProg->Graphics.Gs, &hotProg->Graphics.GsBin, &draw.GsBindings)) {
                                hotOk = FALSE;
                            }
                        } else if (cbDirty) {
                            if (!UpdateStageUbosOnly(Dev, hotAp->Builder.Arena, &Dev->State.GsStage,
                                                     &hotProg->Graphics.Gs, &hotProg->Graphics.GsBin, &draw.GsBindings)) {
                                hotOk = FALSE;
                            }
                        }
                    }

                    if (hotOk) {
                        if (rebuildFs) {
                            if (!BuildStageResourceBindings(Dev, hotAp->Builder.Arena, &Dev->State.PsStage, Dev->State.OmUavs,
                                                            &hotProg->Graphics.Fs, NULL, &draw.FsBindings)) {
                                hotOk = FALSE;
                            }
                        } else if (cbDirty) {
                            if (!UpdateStageUbosOnly(Dev, hotAp->Builder.Arena, &Dev->State.PsStage,
                                                     &hotProg->Graphics.Fs, NULL, &draw.FsBindings)) {
                                hotOk = FALSE;
                            }
                        }
                    }
                }

                if (hotOk) {
                    bool wantIndexed = Indexed ? true : false;
                    if (wantIndexed) {
                        if (!draw.Indexed || (dirty & VC7_DIRTY_IB) != 0u) {
                            VC7_UMD_RESOURCE *ib = Dev->State.IndexBuffer;
                            if (!ib || ib->ActiveGpuVa == 0ull ||
                                (UINT64)Dev->State.IndexOffsetBytes >= ib->SizeBytes) {
                                return;
                            }
                            if (!EnsureLiveBufferVa(Dev, ib, hotAp->Builder.Arena)) {
                                hotOk = FALSE;
                            } else {
                                draw.Indexed              = true;
                                draw.Index32Bit           = (Dev->State.IndexFormat == DXGI_FORMAT_R32_UINT);
                                draw.IndexBufferGpuVa     = (UINT32)(ib->ActiveGpuVa + Dev->State.IndexOffsetBytes);
                                draw.IndexBufferSizeBytes = (ib->SizeBytes > Dev->State.IndexOffsetBytes)
                                    ? (UINT32)(ib->SizeBytes - Dev->State.IndexOffsetBytes)
                                    : 0u;
                                if (!ib->ArenaRenamed) {
                                    ib->LastReadFence = pendingFence;
                                }
                            }
                        }
                    } else {
                        draw.Indexed              = false;
                        draw.Index32Bit           = false;
                        draw.IndexBufferGpuVa     = 0u;
                        draw.IndexBufferSizeBytes = 0u;
                    }
                }

                if (hotOk) {
                    UINT32 v3dDirty = 0u;
                    if ((dirty & (VC7_DIRTY_SCISSOR | VC7_DIRTY_VIEWPORT | VC7_DIRTY_RASTER)) != 0u) {
                        v3dDirty |= VC7_DRAW_DIRTY_CLIP;
                    }
                    if ((dirty & VC7_DIRTY_VIEWPORT) != 0u) {
                        v3dDirty |= VC7_DRAW_DIRTY_VIEWPORT;
                    }
                    if ((dirty & (VC7_DIRTY_RASTER | VC7_DIRTY_DEPTH_STENCIL | VC7_DIRTY_TOPOLOGY)) != 0u) {
                        v3dDirty |= VC7_DRAW_DIRTY_RASTER_DS;
                    }
                    if (needBlendRefresh) {
                        v3dDirty |= VC7_DRAW_DIRTY_BLEND;
                    }
                    if (progChanged) {
                        v3dDirty |= VC7_DRAW_DIRTY_SHADE_VCM;
                    }

                    draw.Topology           = hotTopo;
                    draw.IndexOrVertexCount = IndexOrVertexCount;
                    draw.StartIndexOrVertex = StartIndexOrVertex;
                    draw.BaseVertex         = BaseVertex;
                    draw.InstanceCount      = InstanceCount;
                    draw.StartInstance      = StartInstance;
                    draw.PipelineClean      = (v3dDirty == 0u);
                    draw.StateDirtyMask     = v3dDirty;
                    draw.AttrsClean         = ((dirty & (VC7_DIRTY_VB | VC7_DIRTY_LAYOUT)) == 0u);

                    if (Vc7V3dPassEmitDraw(&hotAp->Builder, &draw)) {
                        draw.PipelineClean  = false;
                        draw.AttrsClean     = false;
                        draw.StateDirtyMask = 0u;
                        if (draw.Depth.DepthTestEnable) {
                            hotAp->DsRead = TRUE;
                            if (draw.Depth.DepthWriteEnable) {
                                hotAp->DsWritten              = TRUE;
                                hotAp->Builder.Ds.StoreResult = true;
                            }
                        }
                        if (draw.Depth.StencilEnable) {
                            hotAp->DsRead = TRUE;
                            if (draw.Depth.StencilWriteMask != 0u) {
                                hotAp->DsWritten              = TRUE;
                                hotAp->Builder.Ds.StoreResult = true;
                            }
                        }
                        if (hotProg->Graphics.Fs.SsboCount > 0u || hotProg->Graphics.Fs.ImgCount > 0u) {
                            for (UINT32 u = 0u; u < VC7_UMD_MAX_UAV_SLOTS; ++u) {
                                VC7_UMD_UAV *ou = Dev->State.OmUavs[u];
                                if (ou && ou->Magic == VC7_UMD_UAV_MAGIC && ou->Resource &&
                                    ou->Resource->ActiveGpuVa != 0ull) {
                                    ou->Resource->GpuModifiedUif    = TRUE;
                                    if (ou->Resource->UifShadow) {
                                        Vc7UmdDropUifShadow(Dev, ou->Resource, FALSE);
                                    }
                                    ou->Resource->LastWrittenPassId = hotAp->PassId;
                                    ou->Resource->LastWriteFence    = pendingFence;
                                    if (ou->Resource->Bo.Tier == Vc7TierCachedReadback) {
                                        ou->Resource->GpuWroteNeedsCacheInval = TRUE;
                                    }
                                    BOOL isTexUav = (ou->Dimension != D3D10DDIRESOURCE_BUFFER &&
                                                     ou->Dimension != D3D11DDIRESOURCE_BUFFEREX);
                                    if (isTexUav && ou->Resource->IsLinear && ou->Resource->ShadowUifValid) {
                                        if (hotAp->PsUavGpuVa == 0ull) {
                                            hotAp->PsUavGpuVa = ou->Resource->ShadowUifBo.GpuVa;
                                        }
                                        if (hotAp->PsUavLinearRes == NULL) {
                                            hotAp->PsUavLinearRes        = ou->Resource;
                                            hotAp->PsUavLinearMip        = ou->MipSlice;
                                            hotAp->PsUavLinearFirstLayer = ou->FirstArraySlice;
                                            hotAp->PsUavLinearLayerCount = ou->ArraySize;
                                        }
                                    } else if (hotAp->PsUavGpuVa == 0ull) {
                                        hotAp->PsUavGpuVa = ou->Resource->ActiveGpuVa;
                                    }
                                }
                            }
                        }
                        if (draw.Depth.StencilEnable && draw.Depth.StencilWriteMask != 0u) {
                            LONG dL = (LONG)draw.Scissor.Left;
                            LONG dT = (LONG)draw.Scissor.Top;
                            LONG dR = (LONG)draw.Scissor.Right;
                            LONG dB = (LONG)draw.Scissor.Bottom;
                            if (Dev->State.NumViewports > 0u) {
                                LONG vpL = (LONG)floorf(draw.Viewport.TopLeftX);
                                LONG vpT = (LONG)floorf(draw.Viewport.TopLeftY);
                                LONG vpR = (LONG)ceilf(draw.Viewport.TopLeftX + draw.Viewport.Width);
                                LONG vpB = (LONG)ceilf(draw.Viewport.TopLeftY + draw.Viewport.Height);
                                if (vpL > dL) dL = vpL;
                                if (vpT > dT) dT = vpT;
                                if (vpR < dR) dR = vpR;
                                if (vpB < dB) dB = vpB;
                            }
                            if (dL < dR && dT < dB) {
                                if (!hotAp->StencilDirty) {
                                    hotAp->StencilDirtyRect.left   = dL;
                                    hotAp->StencilDirtyRect.top    = dT;
                                    hotAp->StencilDirtyRect.right  = dR;
                                    hotAp->StencilDirtyRect.bottom = dB;
                                    hotAp->StencilDirty            = TRUE;
                                } else {
                                    if (dL < hotAp->StencilDirtyRect.left)   hotAp->StencilDirtyRect.left   = dL;
                                    if (dT < hotAp->StencilDirtyRect.top)    hotAp->StencilDirtyRect.top    = dT;
                                    if (dR > hotAp->StencilDirtyRect.right)  hotAp->StencilDirtyRect.right  = dR;
                                    if (dB > hotAp->StencilDirtyRect.bottom) hotAp->StencilDirtyRect.bottom = dB;
                                }
                            }
                        }
                        hotAp->DrawCount++;
                        if (Dev->TraceEnabled) {
                            Vc7UmdTraceIncShaderCacheHit(Dev);
                            Vc7UmdTraceRecordDraw(Dev, Dev->LastCompiledFsKey.SoftwareBlend ? TRUE : FALSE);
                        }
                        RecordOcclusionDraw(Dev);
                        Dev->DirtyFlags = 0u;
                        return;
                    }
                    draw.PipelineClean  = false;
                    draw.AttrsClean     = false;
                    draw.StateDirtyMask = 0u;
                    hotAp->ScratchDrawValid = FALSE;
                }
            }
        }
    }

    UINT32 boundRtCount = 0u;
    UINT8 cbufMask      = 0u;
    UINT8 f32Mask       = 0u;
    UINT8 norm16Mask    = 0u;
    UINT8 snormMask     = 0u;
    UINT8 alphaOnlyMask = 0u;
    BOOL passMsaa4x     = FALSE;
    for (UINT32 i = 0u; i < VC7_MAX_RENDER_TARGETS; ++i) {
        VC7_UMD_RTV *v = Dev->State.Rtvs[i];
        if (v) {
            boundRtCount = i + 1u;
            cbufMask |= (UINT8)(1u << i);
            if (IsFloat32PixelFormat(v->InternalFormat) ||
                IsPureIntPixelFormat(v->InternalFormat) ||
                IsNorm16PixelFormat(v->InternalFormat)) {
                f32Mask |= (UINT8)(1u << i);
            }
            if (IsNorm16PixelFormat(v->InternalFormat)) {
                norm16Mask |= (UINT8)(1u << i);
            }
            if (IsSnormPixelFormat(v->InternalFormat)) {
                snormMask |= (UINT8)(1u << i);
            }
            if (v->InternalFormat == VC7_FMT_A8_UNORM) {
                alphaOnlyMask |= (UINT8)(1u << i);
            }
            if (v->Resource && v->Resource->SampleCount == 4u) {
                passMsaa4x = TRUE;
            }
        }
    }
    VC7_UMD_DSV *dsv = Dev->State.Dsv;
    if (dsv && dsv->Resource && dsv->Resource->SampleCount == 4u) {
        passMsaa4x = TRUE;
    }
    if (boundRtCount == 0u && !dsv) {
        return;
    }

    /* 1. Resolve any SRV RAW hazards & Rule 3 linear shadows BEFORE opening/continuing pass */
    CheckAndResolveStageSrvHazards(Dev, &Dev->State.VsStage);
    if (hasGs) {
        CheckAndResolveStageSrvHazards(Dev, &Dev->State.GsStage);
    }
    CheckAndResolveStageSrvHazards(Dev, &Dev->State.PsStage);
    if (ps && ps->Valid) {
        for (UINT32 u = 0u; u < VC7_UMD_MAX_UAV_SLOTS; ++u) {
            VC7_UMD_UAV *ou = Dev->State.OmUavs[u];
            if (ou && ou->Magic == VC7_UMD_UAV_MAGIC && ou->Resource) {
                Vc7UmdMaterializePendingClear(Dev, ou->Resource);
            }
        }
    }

    /* 2. Compile / fetch cached V3D 7.1 QPU graphics program (zero-lock fast path for hot draws) */
    VC7_PRIM_TOPOLOGY topo = ConvertTopology(Dev->State.Topology);
    VC7_FS_COMPILE_KEY fsKey;
    memset(&fsKey, 0, sizeof(fsKey));
    fsKey.CbufMask              = cbufMask;
    fsKey.SwapColorRbMask       = 0u; /* V3D STORE_TILE_BUFFER_GENERAL.r_b_swap handles BGRA */
    fsKey.F32ColorRbMask        = f32Mask;
    fsKey.Norm16Mask            = norm16Mask;
    fsKey.SnormMask             = snormMask;
    fsKey.AlphaOnlyMask         = alphaOnlyMask;
    fsKey.VaSwapRbMask          = Dev->State.InputLayout ? Dev->State.InputLayout->VaSwapRbMask : 0u;
    fsKey.SamplerIs32b          = 0xFFFFFFFFu;
    fsKey.IsPoints              = (topo == VC7_PRIM_POINTS);
    fsKey.IsLines               = (topo == VC7_PRIM_LINES || topo == VC7_PRIM_LINE_STRIP ||
                                   topo == VC7_PRIM_LINES_ADJ || topo == VC7_PRIM_LINE_STRIP_ADJ);
    fsKey.Msaa                  = passMsaa4x ? true : false;
    fsKey.SampleAlphaToCoverage = (Dev->State.BlendState && Dev->State.BlendState->AlphaToCoverageEnable)
        ? true : false;
    fsKey.HasGs                 = hasGs ? true : false;
    if (ps && ps->Valid && ps->UsesTypedUavImages) {
        for (UINT32 u = 0u; u < VC7_UMD_MAX_UAV_SLOTS; ++u) {
            VC7_UMD_UAV *ou = Dev->State.OmUavs[u];
            if (ou && ou->Magic == VC7_UMD_UAV_MAGIC) {
                fsKey.ImageFormats[u] = (uint8_t)ou->InternalFormat;
            }
        }
    }

    if (Dev->State.Rtvs[0] != NULL && Dev->State.BlendState != NULL && ps != NULL && ps->Valid) {
        const VC7_BLEND_STATE *rt0B = &Dev->State.BlendState->Rt[0];
        if (rt0B->Enabled && rt0B->WriteMask != 0u &&
            (IsDualSourceBlendFactor(rt0B->SrcColor) ||
             IsDualSourceBlendFactor(rt0B->DstColor) ||
             IsDualSourceBlendFactor(rt0B->SrcAlpha) ||
             IsDualSourceBlendFactor(rt0B->DstAlpha))) {
            fsKey.SoftwareBlend = true;
            fsKey.Rt0Format     = Dev->State.Rtvs[0]->InternalFormat;
            fsKey.BlendColorOp  = rt0B->ColorOp;
            fsKey.BlendSrcColor = rt0B->SrcColor;
            fsKey.BlendDstColor = rt0B->DstColor;
            fsKey.BlendAlphaOp  = rt0B->AlphaOp;
            fsKey.BlendSrcAlpha = rt0B->SrcAlpha;
            fsKey.BlendDstAlpha = rt0B->DstAlpha;
        }
    }

    VC7_UMD_SHADER *gsKeyPtr = hasGs ? gs : NULL;
    const VC7_PROG_CACHE_ENTRY *prog = NULL;
    if (Dev->LastCompiledProg != NULL &&
        Dev->LastCompiledVs == vs &&
        Dev->LastCompiledGs == gsKeyPtr &&
        Dev->LastCompiledPs == ps &&
        memcmp(&Dev->LastCompiledFsKey, &fsKey, sizeof(fsKey)) == 0) {
        prog = Dev->LastCompiledProg;
        if (Dev->TraceEnabled) {
            Vc7UmdTraceIncShaderCacheHit(Dev);
        }
    } else {
        /* 4-way zero-lock shader-variant cache (eliminates BLAKE3 & SRWLOCK on shader switches) */
        UINT32 setBase = 0u;
        prog = LookupVariantCache4Way(Dev, vs, gsKeyPtr, ps, &fsKey, &setBase);
        if (prog != NULL) {
            if (Dev->TraceEnabled) {
                Vc7UmdTraceIncShaderCacheHit(Dev);
            }
        } else {
            BOOL variantEvict = TRUE;
            for (UINT32 w = 0u; w < VC7_UMD_VARIANT_CACHE_WAYS; ++w) {
                if (Dev->VariantCache[setBase + w].Prog == NULL) {
                    variantEvict = FALSE;
                    break;
                }
            }
            LONG64 prevCompiles = Dev->TraceEnabled ? Dev->TraceCounters.ShaderCompiles : 0LL;
            BOOL useCustomPs = (ps && ps->Valid && ps->DxbcBytes);
            const VOID *psDxbc = useCustomPs ? ps->DxbcBytes : g_Vc7BuiltinClearPsDxbc;
            UINT32 psDxbcSize  = useCustomPs ? ps->DxbcSize  : (UINT32)sizeof(g_Vc7BuiltinClearPsDxbc);
            if (!useCustomPs) {
                EnsureBuiltinStageKeys(Dev);
            }
            const VC7_BLAKE3_HASH *vsKeyPtr = vs->StageKeyValid ? &vs->StageKey : NULL;
            const VC7_BLAKE3_HASH *gsKeyHash = (hasGs && gs->StageKeyValid) ? &gs->StageKey : NULL;
            const VC7_BLAKE3_HASH *psKeyHash = useCustomPs
                ? (ps->StageKeyValid ? &ps->StageKey : NULL)
                : &Dev->BuiltinClearPsKey;

            char errBuf[256] = { 0 };
            prog = Vc7UmdShaderCacheGetOrCompileGraphicsPrehashed(
                Dev,
                vsKeyPtr, vs->DxbcBytes, vs->DxbcSize, vs->SpirvWords, vs->SpirvWordCount,
                gsKeyHash, hasGs ? gs->DxbcBytes : NULL, hasGs ? gs->DxbcSize : 0u,
                hasGs ? gs->SpirvWords : NULL, hasGs ? gs->SpirvWordCount : 0u,
                psKeyHash, psDxbc, psDxbcSize,
                useCustomPs ? ps->SpirvWords : NULL, useCustomPs ? ps->SpirvWordCount : 0u,
                &fsKey, errBuf, sizeof(errBuf));
            if (!prog || !prog->Uploaded) {
                return;
            }
            if (Dev->TraceEnabled && variantEvict && Dev->TraceCounters.ShaderCompiles == prevCompiles) {
                Vc7UmdTraceIncShaderCacheMiss(Dev);
            }
            VC7_SHADER_VARIANT_SLOT *dstSlot = NULL;
            for (UINT32 w = 0u; w < VC7_UMD_VARIANT_CACHE_WAYS; ++w) {
                if (Dev->VariantCache[setBase + w].Prog == NULL) {
                    dstSlot = &Dev->VariantCache[setBase + w];
                    break;
                }
            }
            if (dstSlot == NULL) {
                UINT32 victimWay = (Dev->VariantCacheVictim++) & (VC7_UMD_VARIANT_CACHE_WAYS - 1u);
                dstSlot = &Dev->VariantCache[setBase + victimWay];
            }
            dstSlot->Vs    = vs;
            dstSlot->Gs    = gsKeyPtr;
            dstSlot->Ps    = ps;
            dstSlot->FsKey = fsKey;
            dstSlot->Prog  = prog;
        }
        Dev->LastCompiledVs    = vs;
        Dev->LastCompiledGs    = gsKeyPtr;
        Dev->LastCompiledPs    = ps;
        Dev->LastCompiledFsKey = fsKey;
        Dev->LastCompiledProg  = prog;
    }

    /* 3. Ensure active TBDR pass (retry once on mid-pass BCL/Arena overflow) */
    for (int attempt = 0; attempt < 2; ++attempt) {
        if (!EnsureActivePassForCurrentTargets(Dev)) {
            return;
        }
        VC7_UMD_ACTIVE_PASS *ap = &Dev->ActivePass;
        UINT32 rtW = ap->Builder.Rt.Width;
        UINT32 rtH = ap->Builder.Rt.Height;

        VC7_DRAW_CALL &draw = Dev->ScratchDraw;
        memset(&draw, 0, offsetof(VC7_DRAW_CALL, Attrs));
        draw.AttrCount            = 0u;
        draw.Program              = &prog->Graphics;
        draw.CoordCodeGpuVa       = prog->CoordCodeGpuVa;
        draw.VsCodeGpuVa          = prog->VsCodeGpuVa;
        draw.FsCodeGpuVa          = prog->FsCodeGpuVa;
        draw.GsBinCodeGpuVa       = prog->GsBinCodeGpuVa;
        draw.GsCodeGpuVa          = prog->GsCodeGpuVa;

        /* Viewport */
        if (Dev->State.NumViewports > 0u) {
            const D3D10_DDI_VIEWPORT *vp = &Dev->State.Viewports[0];
            draw.Viewport.TopLeftX    = vp->TopLeftX;
            draw.Viewport.TopLeftY    = vp->TopLeftY;
            draw.Viewport.Width       = vp->Width;
            draw.Viewport.Height      = vp->Height;
            draw.Viewport.MinDepth    = vp->MinDepth;
            draw.Viewport.MaxDepth    = vp->MaxDepth;
            draw.Viewport.FlipYForD3d = true;
        } else {
            draw.Viewport.TopLeftX    = 0.0f;
            draw.Viewport.TopLeftY    = 0.0f;
            draw.Viewport.Width       = (FLOAT)rtW;
            draw.Viewport.Height      = (FLOAT)rtH;
            draw.Viewport.MinDepth    = 0.0f;
            draw.Viewport.MaxDepth    = 1.0f;
            draw.Viewport.FlipYForD3d = true;
        }

        /* Scissor (intersected with RT bounds; skip draw if empty) */
        INT32 scL = 0, scT = 0, scR = (INT32)rtW, scB = (INT32)rtH;
        if (Dev->State.RasterizerState && Dev->State.RasterizerState->ScissorEnable) {
            if (Dev->State.NumScissorRects > 0u) {
                scL = Dev->State.ScissorRects[0].left;
                scT = Dev->State.ScissorRects[0].top;
                scR = Dev->State.ScissorRects[0].right;
                scB = Dev->State.ScissorRects[0].bottom;
            } else {
                return;
            }
        } else if (Dev->State.NumViewports > 0u) {
            INT32 vpL = (INT32)floorf(draw.Viewport.TopLeftX);
            INT32 vpT = (INT32)floorf(draw.Viewport.TopLeftY);
            INT32 vpR = (INT32)ceilf(draw.Viewport.TopLeftX + draw.Viewport.Width);
            INT32 vpB = (INT32)ceilf(draw.Viewport.TopLeftY + draw.Viewport.Height);
            if (vpL > scL) scL = vpL;
            if (vpT > scT) scT = vpT;
            if (vpR < scR) scR = vpR;
            if (vpB < scB) scB = vpB;
        }
        if (scL < 0) scL = 0;
        if (scT < 0) scT = 0;
        if (scR > (INT32)rtW) scR = (INT32)rtW;
        if (scB > (INT32)rtH) scB = (INT32)rtH;
        if (scL >= scR || scT >= scB) {
            return;
        }
        draw.Scissor.Left   = (UINT32)scL;
        draw.Scissor.Top    = (UINT32)scT;
        draw.Scissor.Right  = (UINT32)scR;
        draw.Scissor.Bottom = (UINT32)scB;

        /* Rasterizer */
        if (Dev->State.RasterizerState) {
            draw.Raster = Dev->State.RasterizerState->State;
        } else {
            draw.Raster.CullMode              = VC7_CULL_BACK;
            draw.Raster.FrontCounterClockwise = false;
            draw.Raster.DepthClipEnable       = true;
            draw.Raster.Wireframe             = false;
        }

        /* Depth / Stencil */
        if (Dev->State.DepthStencilState) {
            draw.Depth = Dev->State.DepthStencilState->State;
            draw.Depth.StencilRef = (UINT8)(Dev->State.StencilRef & 0xFFu);
        } else {
            draw.Depth.DepthTestEnable  = (dsv != NULL);
            draw.Depth.DepthWriteEnable = (dsv != NULL);
            draw.Depth.DepthFunc        = VC7_CMP_LESS;
            draw.Depth.StencilEnable    = false;
        }
        if (!dsv) {
            draw.Depth.DepthTestEnable  = false;
            draw.Depth.DepthWriteEnable = false;
            draw.Depth.StencilEnable    = false;
        } else if (dsv->Resource && draw.Depth.StencilEnable && draw.Depth.StencilWriteMask != 0u) {
            dsv->Resource->StencilNonZero = TRUE;
        }

        /* Blend (supports 1..4 MRTs) */
        UINT32 drawRtCnt = (ap->RtCount > 0u && ap->RtCount <= VC7_MAX_RENDER_TARGETS) ? ap->RtCount : 1u;
        draw.MrtCount = drawRtCnt;
        for (UINT32 ri = 0u; ri < drawRtCnt; ++ri) {
            VC7_BLEND_STATE *dstB = &draw.MrtBlends[ri];
            if (Dev->State.BlendState) {
                *dstB = Dev->State.BlendState->Rt[ri];
                memcpy(dstB->BlendFactor, Dev->State.BlendFactor, sizeof(dstB->BlendFactor));
            } else {
                dstB->Enabled   = false;
                dstB->WriteMask = 0xFu;
            }
            const BOOL writeMaskedOut = (ap->RtFmt[ri] == VC7_FMT_A8_UNORM)
                ? ((dstB->WriteMask & 0x8u) == 0u)
                : (dstB->WriteMask == 0u);
            if (!ps || writeMaskedOut) {
                dstB->Enabled            = false;
                dstB->WriteMask          = 0u;
                dstB->DisableColorWrites = true;
            }
        }
        draw.Blend         = draw.MrtBlends[0];
        draw.HasSampleMask = true;
        draw.SampleMask    = Dev->State.SampleMask;

        /* Vertex Attributes (ordered strictly by InputRegister == V3D location) */
        BOOL arenaExhausted = FALSE;
        UINT64 pendingFence = Dev->NextFenceValue + 1ull;
        VC7_UMD_ELEMENT_LAYOUT *il = Dev->State.InputLayout;
        if (il && il->NumElements > 0u) {
            UINT32 maxReg = 0u;
            for (UINT32 i = 0u; i < il->NumElements; ++i) {
                if (il->Elements[i].InputRegister < VC7_MAX_VERTEX_ATTRIBS &&
                    il->Elements[i].InputRegister > maxReg) {
                    maxReg = il->Elements[i].InputRegister;
                }
            }
            UINT32 dummyZeroVa = (UINT32)(Dev->DummyBo.GpuVa + VC7_DUMMY_ZERO_OFF);
            for (UINT32 r = 0u; r <= maxReg; ++r) {
                draw.Attrs[r].Location        = r;
                draw.Attrs[r].BufferGpuVa     = dummyZeroVa;
                draw.Attrs[r].BufferSizeBytes = 256u;
                draw.Attrs[r].OffsetBytes     = 0u;
                draw.Attrs[r].StrideBytes     = 0u;
                draw.Attrs[r].InstanceDivisor = 0u;
                draw.Attrs[r].Format          = VC7_VFMT_R32G32B32A32_FLOAT;
            }
            for (UINT32 i = 0u; i < il->NumElements; ++i) {
                const VC7_UMD_INPUT_ELEMENT *el = &il->Elements[i];
                if (el->InputRegister >= VC7_MAX_VERTEX_ATTRIBS ||
                    el->InputSlot >= VC7_UMD_MAX_VB_SLOTS) {
                    continue;
                }
                VC7_UMD_RESOURCE *vb = Dev->State.VertexBuffers[el->InputSlot];
                if (!vb || vb->ActiveGpuVa == 0ull) {
                    continue;
                }
                UINT64 vbByteOff = (UINT64)Dev->State.VbOffsets[el->InputSlot] +
                                   (UINT64)el->AlignedByteOffset;
                if (vbByteOff >= vb->SizeBytes) {
                    continue;
                }
                if (!EnsureLiveBufferVa(Dev, vb, ap->Builder.Arena)) {
                    arenaExhausted = TRUE;
                    break;
                }
                UINT32 loc = el->InputRegister;
                draw.Attrs[loc].Location        = loc;
                draw.Attrs[loc].BufferGpuVa     = (UINT32)vb->ActiveGpuVa;
                draw.Attrs[loc].BufferSizeBytes = (UINT32)vb->SizeBytes;
                draw.Attrs[loc].OffsetBytes     = (UINT32)vbByteOff;
                draw.Attrs[loc].StrideBytes     = Dev->State.VbStrides[el->InputSlot];
                draw.Attrs[loc].InstanceDivisor = el->PerInstance
                    ? (el->InstanceDataStepRate ? el->InstanceDataStepRate : 1u)
                    : 0u;
                draw.Attrs[loc].Format          = el->Vc7Format;
                if (!vb->ArenaRenamed) {
                    vb->LastReadFence = pendingFence;
                }
            }
            draw.AttrCount = maxReg + 1u;
        }

        /* Resource Bindings (sparse shader-referenced slots only for VS+Coord, optional GS+GsBin, PS) */
        if (!arenaExhausted) {
            if (!BuildStageResourceBindings(Dev, ap->Builder.Arena, &Dev->State.VsStage, NULL,
                                            &prog->Graphics.Vs, &prog->Graphics.Coord, &draw.VsBindings) ||
                (hasGs && !BuildStageResourceBindings(Dev, ap->Builder.Arena, &Dev->State.GsStage, NULL,
                                                      &prog->Graphics.Gs, &prog->Graphics.GsBin, &draw.GsBindings)) ||
                !BuildStageResourceBindings(Dev, ap->Builder.Arena, &Dev->State.PsStage, Dev->State.OmUavs,
                                            &prog->Graphics.Fs, NULL, &draw.FsBindings)) {
                arenaExhausted = TRUE;
            }
        }

        /* Index Buffer & Topology */
        draw.Topology             = topo;
        draw.Indexed              = Indexed ? true : false;
        draw.Index32Bit           = false;
        draw.IndexBufferGpuVa     = 0u;
        draw.IndexBufferSizeBytes = 0u;
        draw.IndexOrVertexCount   = IndexOrVertexCount;
        draw.StartIndexOrVertex   = StartIndexOrVertex;
        draw.BaseVertex           = BaseVertex;
        draw.InstanceCount        = InstanceCount;
        draw.StartInstance        = StartInstance;

        if (!arenaExhausted && Indexed) {
            VC7_UMD_RESOURCE *ib = Dev->State.IndexBuffer;
            if (!ib || ib->ActiveGpuVa == 0ull ||
                (UINT64)Dev->State.IndexOffsetBytes >= ib->SizeBytes) {
                return;
            }
            if (!EnsureLiveBufferVa(Dev, ib, ap->Builder.Arena)) {
                arenaExhausted = TRUE;
            } else {
                draw.Index32Bit           = (Dev->State.IndexFormat == DXGI_FORMAT_R32_UINT);
                draw.IndexBufferGpuVa     = (UINT32)(ib->ActiveGpuVa + Dev->State.IndexOffsetBytes);
                draw.IndexBufferSizeBytes = (ib->SizeBytes > Dev->State.IndexOffsetBytes)
                    ? (UINT32)(ib->SizeBytes - Dev->State.IndexOffsetBytes)
                    : 0u;
                if (!ib->ArenaRenamed) {
                    ib->LastReadFence = pendingFence;
                }
            }
        }

        draw.PipelineClean = false;
        draw.AttrsClean    = false;

        if (!arenaExhausted && Vc7V3dPassEmitDraw(&ap->Builder, &draw)) {
            if (draw.Depth.DepthTestEnable) {
                ap->DsRead = TRUE;
                if (draw.Depth.DepthWriteEnable) {
                    ap->DsWritten                 = TRUE;
                    ap->Builder.Ds.StoreResult    = true;
                }
            }
            if (draw.Depth.StencilEnable) {
                ap->DsRead = TRUE;
                if (draw.Depth.StencilWriteMask != 0u) {
                    ap->DsWritten                 = TRUE;
                    ap->Builder.Ds.StoreResult    = true;
                }
            }
            if (prog->Graphics.Fs.SsboCount > 0u || prog->Graphics.Fs.ImgCount > 0u) {
                for (UINT32 u = 0u; u < VC7_UMD_MAX_UAV_SLOTS; ++u) {
                    VC7_UMD_UAV *ou = Dev->State.OmUavs[u];
                    if (ou && ou->Magic == VC7_UMD_UAV_MAGIC && ou->Resource &&
                        ou->Resource->ActiveGpuVa != 0ull) {
                        ou->Resource->GpuModifiedUif    = TRUE;
                        if (ou->Resource->UifShadow) {
                            Vc7UmdDropUifShadow(Dev, ou->Resource, FALSE);
                        }
                        ou->Resource->LastWrittenPassId = ap->PassId;
                        ou->Resource->LastWriteFence    = pendingFence;
                        if (ou->Resource->Bo.Tier == Vc7TierCachedReadback) {
                            ou->Resource->GpuWroteNeedsCacheInval = TRUE;
                        }
                        BOOL isTexUav = (ou->Dimension != D3D10DDIRESOURCE_BUFFER &&
                                         ou->Dimension != D3D11DDIRESOURCE_BUFFEREX);
                        if (isTexUav && ou->Resource->IsLinear && ou->Resource->ShadowUifValid) {
                            if (ap->PsUavGpuVa == 0ull) {
                                ap->PsUavGpuVa = ou->Resource->ShadowUifBo.GpuVa;
                            }
                            if (ap->PsUavLinearRes == NULL) {
                                ap->PsUavLinearRes        = ou->Resource;
                                ap->PsUavLinearMip        = ou->MipSlice;
                                ap->PsUavLinearFirstLayer = ou->FirstArraySlice;
                                ap->PsUavLinearLayerCount = ou->ArraySize;
                            }
                        } else if (ap->PsUavGpuVa == 0ull) {
                            ap->PsUavGpuVa = ou->Resource->ActiveGpuVa;
                        }
                    }
                }
            }
            if (draw.Depth.StencilEnable && draw.Depth.StencilWriteMask != 0u) {
                LONG dL = (LONG)draw.Scissor.Left;
                LONG dT = (LONG)draw.Scissor.Top;
                LONG dR = (LONG)draw.Scissor.Right;
                LONG dB = (LONG)draw.Scissor.Bottom;
                if (Dev->State.NumViewports > 0u) {
                    LONG vpL = (LONG)floorf(draw.Viewport.TopLeftX);
                    LONG vpT = (LONG)floorf(draw.Viewport.TopLeftY);
                    LONG vpR = (LONG)ceilf(draw.Viewport.TopLeftX + draw.Viewport.Width);
                    LONG vpB = (LONG)ceilf(draw.Viewport.TopLeftY + draw.Viewport.Height);
                    if (vpL > dL) dL = vpL;
                    if (vpT > dT) dT = vpT;
                    if (vpR < dR) dR = vpR;
                    if (vpB < dB) dB = vpB;
                }
                if (dL < dR && dT < dB) {
                    if (!ap->StencilDirty) {
                        ap->StencilDirtyRect.left   = dL;
                        ap->StencilDirtyRect.top    = dT;
                        ap->StencilDirtyRect.right  = dR;
                        ap->StencilDirtyRect.bottom = dB;
                        ap->StencilDirty            = TRUE;
                    } else {
                        if (dL < ap->StencilDirtyRect.left)   ap->StencilDirtyRect.left   = dL;
                        if (dT < ap->StencilDirtyRect.top)    ap->StencilDirtyRect.top    = dT;
                        if (dR > ap->StencilDirtyRect.right)  ap->StencilDirtyRect.right  = dR;
                        if (dB > ap->StencilDirtyRect.bottom) ap->StencilDirtyRect.bottom = dB;
                    }
                }
            }
            ap->DrawCount++;
            if (Dev->TraceEnabled) {
                Vc7UmdTraceRecordDraw(Dev, fsKey.SoftwareBlend ? TRUE : FALSE);
            }
            RecordOcclusionDraw(Dev);
            ap->ScratchDrawValid = TRUE;
            Dev->DirtyFlags      = 0u;
            return;
        }
        ap->ScratchDrawValid = FALSE;

        /* Mid-pass BCL or Arena overflow -> close & store current pass, step arena tier, and retry */
        ap->Builder.Overflow = false;
        (void)Vc7UmdEndPass(Dev);
        (void)Vc7UmdFlushAndGrowArena(Dev, 0u);
    }
}

/* =========================================================================
 * Linear -> Linear TFU Copy Helper (4-byte-aligned 1D Buffers & 2D Surfaces)
 * ========================================================================= */

static HRESULT TfuCopyLinearBytes(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_RESOURCE *DstRes,
    UINT64 DstByteOff,
    VC7_UMD_RESOURCE *SrcRes,
    UINT64 SrcByteOff,
    UINT64 ByteCount)
{
    if (ByteCount == 0ull) return S_OK;
    if ((ByteCount & 3ull) != 0ull || (DstByteOff & 3ull) != 0ull || (SrcByteOff & 3ull) != 0ull) {
        return E_INVALIDARG;
    }
    if (DstRes->ArenaRenamed) {
        (void)Vc7UmdPromoteArenaRenamedToBo(Dev, DstRes);
        if (DstRes->CbShadow) {
            HeapFree(GetProcessHeap(), 0, DstRes->CbShadow);
            DstRes->CbShadow = NULL;
        }
        DstRes->CbShadowValidBytes = 0u;
    }

    UINT32 flags = 0u;
    if (SrcRes->Bo.Tier == Vc7TierCachedReadback && SrcRes->CpuCacheDirty) {
        if (SUCCEEDED(Vc7UmdMaintainStagingCache(Dev, SrcRes))) {
            SrcRes->CpuCacheDirty    = FALSE;
            SrcRes->DirtySubresource = 0xFFFFFFFFu;
        } else {
            flags |= VC7_CMD_FLAG_SRC_CACHED;
        }
    }
    if (DstRes->Bo.Tier == Vc7TierCachedReadback) {
        flags |= VC7_CMD_FLAG_DST_CACHED;
        DstRes->GpuWroteNeedsCacheInval = TRUE;
    }

    UINT64 remDwords = ByteCount / 4ull;
    UINT64 off = 0ull;
    while (remDwords > 0ull) {
        HRESULT hrHead = Vc7UmdEnsurePacketHeadroom(Dev, 1u);
        if (FAILED(hrHead)) {
            return hrHead;
        }
        if (SrcRes->ArenaRenamed && !EnsureLiveBufferVa(Dev, SrcRes, NULL)) {
            if (FAILED(Vc7UmdFlushCommandStream(Dev, FALSE)) ||
                FAILED(Vc7UmdEnsurePacketHeadroom(Dev, 1u)) ||
                !EnsureLiveBufferVa(Dev, SrcRes, NULL)) {
                return E_OUTOFMEMORY;
            }
        }
        UINT32 w = (remDwords >= 1024ull) ? 1024u : (UINT32)remDwords;
        UINT32 h = (remDwords >= 1024ull) ? (UINT32)(remDwords / 1024ull) : 1u;
        if (h > 4096u) h = 4096u;

        VC7_CMD_PACKET pkt;
        memset(&pkt, 0, sizeof(pkt));
        pkt.Opcode                  = Vc7CmdTfuBlit;
        pkt.Flags                   = flags;
        pkt.SizeBytes               = sizeof(pkt);
        pkt.u.TfuBlit.SrcGpuVa      = SrcRes->ActiveGpuVa + SrcByteOff + off;
        pkt.u.TfuBlit.DstGpuVa      = DstRes->ActiveGpuVa + DstByteOff + off;
        pkt.u.TfuBlit.WidthPx       = w;
        pkt.u.TfuBlit.HeightPx      = h;
        pkt.u.TfuBlit.SrcPitchBytes = w * 4u;
        pkt.u.TfuBlit.DstPitchBytes = w * 4u;

        HRESULT hr = Vc7UmdAppendPacket(Dev, &pkt);
        if (FAILED(hr)) {
            return hr;
        }
        UINT64 moved = (UINT64)w * (UINT64)h;
        off       += moved * 4ull;
        remDwords -= moved;
    }

    UINT64 pendingFence = Dev->NextFenceValue + 1ull;
    DstRes->LastWriteFence = pendingFence;
    SrcRes->LastReadFence  = pendingFence;
    if (DstRes->IsLinear) {
        DstRes->ShadowUifDirty = TRUE;
    }
    return S_OK;
}

} /* anonymous namespace */

/* =========================================================================
 * Public Internal Pass & Pending-Clear Control Helpers
 * ========================================================================= */

extern "C" HRESULT Vc7UmdEndPass(VC7_UMD_DEVICE *Dev)
{
    if (!Dev || Dev->Magic != VC7_UMD_DEVICE_MAGIC || !Dev->ActivePass.Active) {
        return S_OK;
    }

    VC7_UMD_ACTIVE_PASS ap = Dev->ActivePass;
    Dev->ActivePass.Active = FALSE;

    if (ap.Builder.Ds.Enabled && !ap.DiscardedAny) {
        const BOOL hdrCleared = (!ap.Builder.Ds.LoadExisting) ||
                                (ap.Builder.Ds.SeparateClearFlags && !ap.Builder.Ds.LoadStencilExisting);
        if (!hdrCleared && !ap.DsWritten) {
            /* Elide redundant Z/S store when unmodified, and Z/S load when completely unread */
            ap.Builder.Ds.StoreResult = false;
            if (!ap.DsRead) {
                ap.Builder.Ds.LoadExisting        = false;
                ap.Builder.Ds.LoadStencilExisting = false;
                if (!ap.Builder.Msaa4x) {
                    ap.Builder.Ds.Enabled = false;
                }
            }
        }
    }

    UINT32 reqQts = ap.Builder.HasDraws ? Vc7V3dPassRequiredQtsBytes(&ap.Builder) : 0u;
    if (reqQts > 0u && (Dev->QtsBo.hAllocation == 0 || Dev->QtsBo.SizeBytes < (UINT64)reqQts)) {
        return E_OUTOFMEMORY;
    }

    VC7_CMD_PACKET pkt;
    memset(&pkt, 0, sizeof(pkt));
    if (!Vc7V3dPassEndEx(
            &ap.Builder,
            (UINT32)Dev->QmaBo.GpuVa,
            (UINT32)Dev->QmaBo.SizeBytes,
            (UINT32)Dev->QtsBo.GpuVa,
            reqQts,
            ap.TargetIsCached ? true : false,
            &pkt)) {
        return E_FAIL;
    }

    ClampPacketTargetBytes(ap.RtRes[0], ap.RtMip[0], &pkt);
    if (ap.PsUavGpuVa != 0ull) {
        pkt.u.Cl.AuxTargetGpuVa = ap.PsUavGpuVa;
    }

    HRESULT hr = Vc7UmdAppendPacket(Dev, &pkt);
    if (FAILED(hr)) {
        return hr;
    }

    UINT64 pendingFence = Dev->NextFenceValue + 1ull;
    for (UINT32 ri = 0u; ri < ap.RtCount && ri < VC7_MAX_RENDER_TARGETS; ++ri) {
        if (ap.RtRes[ri]) {
            ap.RtRes[ri]->LastWriteFence = pendingFence;
            if (ap.RtRes[ri]->IsLinear) {
                ap.RtRes[ri]->ShadowUifDirty = TRUE;
            }
        }
    }
    if (ap.DsRes) {
        if (ap.Builder.Ds.StoreResult) {
            ap.DsRes->LastWriteFence = pendingFence;
        } else if (ap.Builder.Ds.LoadExisting ||
                   (ap.Builder.Ds.SeparateClearFlags && ap.Builder.Ds.LoadStencilExisting)) {
            ap.DsRes->LastReadFence = pendingFence;
        }
    }
    if (ap.ResolveDstRes) {
        ap.ResolveDstRes->LastWriteFence = pendingFence;
        if (ap.ResolveDstRes->IsLinear) {
            ap.ResolveDstRes->ShadowUifDirty = TRUE;
        }
    }
    if (ap.PsUavLinearRes != NULL) {
        (void)SyncLinearRgbFromShadowUif(
            Dev, ap.PsUavLinearRes, ap.PsUavLinearMip,
            ap.PsUavLinearFirstLayer, ap.PsUavLinearLayerCount);
    }
    return S_OK;
}

extern "C" VOID Vc7UmdEndPassIfReferencing(VC7_UMD_DEVICE *Dev, const VC7_UMD_RESOURCE *Res)
{
    if (!Dev || !Res || !Dev->ActivePass.Active) {
        return;
    }
    if (Dev->ActivePass.DsRes == Res || Dev->ActivePass.ResolveDstRes == Res ||
        (Res->LastWrittenPassId != 0ull && Res->LastWrittenPassId == Dev->ActivePass.PassId)) {
        (void)Vc7UmdEndPass(Dev);
        return;
    }
    for (UINT32 ri = 0u; ri < Dev->ActivePass.RtCount && ri < VC7_MAX_RENDER_TARGETS; ++ri) {
        if (Dev->ActivePass.RtRes[ri] == Res) {
            (void)Vc7UmdEndPass(Dev);
            return;
        }
    }
}

extern "C" VOID Vc7UmdForgetPendingClear(VC7_UMD_DEVICE *Dev, const VC7_UMD_RESOURCE *Res)
{
    UntrackPendingClear(Dev, Res);
}

extern "C" VOID Vc7UmdMaterializePendingClear(VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res)
{
    if (!Dev || !Res || !Dev->RingInitialized) {
        return;
    }
    if (!Res->PendingColorClear && !Res->PendingDepthClear && !Res->PendingStencilClear) {
        UntrackPendingClear(Dev, Res);
        return;
    }

    (void)Vc7UmdEndPass(Dev);

    auto EstimateClearArenaReq = [](UINT32 cw, UINT32 ch, UINT32 samp) -> UINT32 {
        UINT32 minTile = (samp >= 4u) ? 16u : 32u;
        UINT32 tx      = (cw + minTile - 1u) / minTile;
        UINT32 ty      = (ch + minTile - 1u) / minTile;
        UINT32 req     = AlignUp32(20480u + tx * ty * 2u, 4096u);
        return (req >= 65536u) ? req : 65536u;
    };

    VC7_RING_SLOT *slot = &Dev->Ring[Dev->CurRingSlot];

    if (Res->PendingColorClear) {
        Res->GpuModifiedUif = TRUE;
        if (Res->UifShadow) {
            Vc7UmdDropUifShadow(Dev, Res, FALSE);
        }
        UINT32 mip   = Res->PendingClearColorMip;
        UINT32 layer = Res->PendingClearColorLayer;
        VC7_PIXEL_FORMAT fmt = Res->PendingClearColorFmt;
        FLOAT col[4];
        memcpy(col, Res->PendingClearColor, sizeof(col));
        Res->PendingColorClear = FALSE;

        VC7_RT_DESC rt;
        memset(&rt, 0, sizeof(rt));
        rt.Width        = MinifyDim(Res->Width, mip);
        rt.Height       = MinifyDim(Res->Height, mip);
        rt.Format       = fmt;
        rt.SampleCount  = Res->SampleCount;
        rt.LoadExisting = false;
        rt.StoreResult  = true;

        UINT32 clearReq = EstimateClearArenaReq(rt.Width, rt.Height, rt.SampleCount);
        if (FAILED(Vc7UmdEnsurePacketHeadroom(Dev, 1u))) {
            return;
        }
        slot = &Dev->Ring[Dev->CurRingSlot];
        if (slot->Arena.Capacity - slot->Arena.Offset < clearReq) {
            if (FAILED(Vc7UmdFlushAndGrowArena(Dev, clearReq))) {
                return;
            }
            slot = &Dev->Ring[Dev->CurRingSlot];
        }

        if (Res->IsLinear) {
            UINT64 off = 0ull;
            UINT32 rp  = 0u;
            ComputeLinearSubInfoLocal(Res, mip, layer, &off, &rp, NULL);
            rt.GpuVa       = (UINT32)(Res->Bo.GpuVa + off);
            rt.Tiling      = VC7_TILING_RASTER;
            rt.StrideBytes = rp;
        } else {
            UINT32 layerStride = Res->Layout.Is3D
                ? Res->Layout.Slices[mip].SizeBytes
                : Res->Layout.LayerStrideBytes;
            UINT32 off = Res->Layout.Slices[mip].Offset + layer * layerStride;
            rt.GpuVa                 = (UINT32)(Res->Bo.GpuVa + off);
            rt.Tiling                = Res->Layout.Slices[mip].Tiling;
            rt.StrideBytes           = Res->Layout.Slices[mip].Stride;
            rt.PaddedHeightUifBlocks = Res->Layout.Slices[mip].PaddedHeightUifBlocks;
        }

        PackClearColorForRt(&rt, fmt, col);

        VC7_PASS_BUILDER pass;
        if (Vc7V3dPassBeginEx(&pass, &slot->Arena, &rt, NULL, 8192u)) {
            VC7_CMD_PACKET pkt;
            if (Vc7V3dPassEndEx(&pass, 0u, 0u, 0u, 0u,
                                (Res->Bo.Tier == Vc7TierCachedReadback), &pkt)) {
                ClampPacketTargetBytes(Res, mip, &pkt);
                if (SUCCEEDED(Vc7UmdAppendPacket(Dev, &pkt))) {
                    Res->LastWriteFence = Dev->NextFenceValue + 1ull;
                    if (Res->IsLinear) {
                        Res->ShadowUifDirty = TRUE;
                    }
                }
            }
        }
    }

    if (Res->PendingDepthClear || Res->PendingStencilClear) {
        Res->GpuModifiedUif = TRUE;
        if (Res->UifShadow) {
            Vc7UmdDropUifShadow(Dev, Res, FALSE);
        }
        UINT32 mip   = Res->PendingClearDsMip;
        UINT32 layer = Res->PendingClearDsLayer;
        VC7_PIXEL_FORMAT fmt = Res->PendingClearDsFmt;
        BOOL hasD = Res->PendingDepthClear;
        BOOL hasS = Res->PendingStencilClear;
        FLOAT dVal = Res->PendingClearDepth;
        UINT8 sVal = Res->PendingClearStencil;
        Res->PendingDepthClear   = FALSE;
        Res->PendingStencilClear = FALSE;

        UINT32 w = MinifyDim(Res->Width, mip);
        UINT32 h = MinifyDim(Res->Height, mip);
        BOOL fullDsClear = Res->HasSeparateStencil ||
                           (hasD && (fmt != VC7_FMT_D24_UNORM_S8_UINT || hasS || !Res->StencilNonZero));
        UINT32 dsArenaReq = fullDsClear
            ? EstimateClearArenaReq(w, h, Res->SampleCount)
            : (256u * 1024u);

        if (FAILED(Vc7UmdEnsurePacketHeadroom(Dev, 1u))) {
            return;
        }
        slot = &Dev->Ring[Dev->CurRingSlot];
        if (slot->Arena.Capacity - slot->Arena.Offset < dsArenaReq) {
            (void)Vc7UmdFlushAndGrowArena(Dev, dsArenaReq);
            slot = &Dev->Ring[Dev->CurRingSlot];
        }

        VC7_RT_DESC rt;
        memset(&rt, 0, sizeof(rt));
        rt.Width        = w;
        rt.Height       = h;
        rt.Format       = VC7_FMT_R8G8B8A8_UNORM;
        rt.SampleCount  = Res->SampleCount;
        rt.Tiling       = VC7_TILING_RASTER;
        rt.StrideBytes  = AlignUp32(w * 4u, 64u);
        rt.LoadExisting = false;
        rt.StoreResult  = false;

        VC7_DS_DESC ds;
        memset(&ds, 0, sizeof(ds));
        ds.Enabled      = true;
        ds.Format       = fmt;
        ds.SampleCount  = Res->SampleCount;
        ds.StoreResult  = true;
        ds.ClearDepth   = dVal;
        ds.ClearStencil = sVal;
        if (Res->IsLinear) {
            UINT64 off = 0ull;
            ComputeLinearSubInfoLocal(Res, mip, layer, &off, NULL, NULL);
            ds.GpuVa  = (UINT32)(Res->Bo.GpuVa + off);
            ds.Tiling = VC7_TILING_RASTER;
        } else {
            UINT32 off = Res->Layout.Slices[mip].Offset + layer * Res->Layout.LayerStrideBytes;
            ds.GpuVa                 = (UINT32)(Res->Bo.GpuVa + off);
            ds.Tiling                = Res->Layout.Slices[mip].Tiling;
            ds.PaddedHeightUifBlocks = Res->Layout.Slices[mip].PaddedHeightUifBlocks;
        }
        if (Res->HasSeparateStencil) {
            UINT32 sOff = Res->SeparateStencilLayout.Slices[mip].Offset +
                          layer * Res->SeparateStencilLayout.LayerStrideBytes;
            ds.HasSeparateStencil           = true;
            ds.StencilGpuVa                 = (UINT32)(Res->SeparateStencilBo.GpuVa + sOff);
            ds.StencilTiling                = Res->SeparateStencilLayout.Slices[mip].Tiling;
            ds.StencilPaddedHeightUifBlocks = Res->SeparateStencilLayout.Slices[mip].PaddedHeightUifBlocks;
            ds.SeparateClearFlags           = true;
            ds.LoadExisting                 = hasD ? false : true;
            ds.LoadStencilExisting          = hasS ? false : true;
        }

        if (!Res->HasSeparateStencil) {
            ds.LoadExisting = fullDsClear ? false : true;
            if (fullDsClear && !hasS) {
                ds.ClearStencil = 0u;
            }
        }
        if (hasS) {
            if (sVal != 0u) {
                Res->StencilNonZero = TRUE;
            } else if (Res->MipLevels <= 1u && Res->ArraySize <= 1u) {
                Res->StencilNonZero = FALSE;
            }
        }

        if (fullDsClear) {
            VC7_PASS_BUILDER pass;
            if (Vc7V3dPassBeginEx(&pass, &slot->Arena, &rt, &ds, 8192u)) {
                VC7_CMD_PACKET pkt;
                if (Vc7V3dPassEndEx(&pass, 0u, 0u, 0u, 0u, false, &pkt)) {
                    if (SUCCEEDED(Vc7UmdAppendPacket(Dev, &pkt))) {
                        Res->LastWriteFence = Dev->NextFenceValue + 1ull;
                    }
                }
            }
        } else if (EnsureQtsCapacity(Dev, EstimateQtsBytes(w, h, 1u, ds.SampleCount))) {
            slot = &Dev->Ring[Dev->CurRingSlot];
            VC7_PASS_BUILDER pass;
            if (Vc7V3dPassBeginEx(&pass, &slot->Arena, &rt, &ds, 16384u)) {
                (void)EmitQuadClearIntoPass(Dev, &pass, w, h, VC7_FMT_R8G8B8A8_UNORM, NULL,
                                            FALSE, NULL, hasD, dVal, hasS, sVal);
                UINT32 reqQts = Vc7V3dPassRequiredQtsBytes(&pass);
                VC7_CMD_PACKET pkt;
                if (Dev->QtsBo.hAllocation != 0 && Dev->QtsBo.SizeBytes >= (UINT64)reqQts &&
                    Vc7V3dPassEndEx(&pass, (UINT32)Dev->QmaBo.GpuVa, (UINT32)Dev->QmaBo.SizeBytes,
                                    (UINT32)Dev->QtsBo.GpuVa, reqQts, false, &pkt)) {
                    if (SUCCEEDED(Vc7UmdAppendPacket(Dev, &pkt))) {
                        Res->LastWriteFence = Dev->NextFenceValue + 1ull;
                    }
                }
            }
        }
    }

    UntrackPendingClear(Dev, Res);
}

extern "C" VOID Vc7UmdFlushAllPendingClears(VC7_UMD_DEVICE *Dev)
{
    if (!Dev) return;
    while (Dev->PendingClearCount > 0u) {
        VC7_UMD_RESOURCE *res = Dev->PendingClears[0];
        if (!res) {
            Dev->PendingClears[0] = Dev->PendingClears[Dev->PendingClearCount - 1u];
            Dev->PendingClearCount--;
            continue;
        }
        Vc7UmdMaterializePendingClear(Dev, res);
    }
}

/* =========================================================================
 * Built-In GPU Blit / Copy Engine (UIF<->UIF, UIF->Linear, Linear->Linear)
 * ========================================================================= */

static BOOL IsResourceBusyInActivePassOrRing(
    const VC7_UMD_DEVICE *Dev,
    const VC7_UMD_RESOURCE *Res,
    BOOL CheckReads)
{
    if (!Dev || !Res) {
        return FALSE;
    }
    if (Res->LastWriteFence > Dev->NextFenceValue) {
        return TRUE;
    }
    if (CheckReads && Res->LastReadFence > Dev->NextFenceValue) {
        return TRUE;
    }
    if (!Dev->ActivePass.Active) {
        return FALSE;
    }
    const VC7_UMD_ACTIVE_PASS *ap = &Dev->ActivePass;
    if (ap->DsRes == Res || ap->ResolveDstRes == Res || ap->PsUavLinearRes == Res ||
        (Res->LastWrittenPassId != 0ull && Res->LastWrittenPassId == ap->PassId) ||
        (ap->PsUavGpuVa != 0ull && Res->ActiveGpuVa != 0ull && ap->PsUavGpuVa == Res->ActiveGpuVa)) {
        return TRUE;
    }
    for (UINT32 ri = 0u; ri < ap->RtCount && ri < VC7_MAX_RENDER_TARGETS; ++ri) {
        if (ap->RtRes[ri] == Res) {
            return TRUE;
        }
    }
    return FALSE;
}

static BOOL TryCpuNeonUploadStagingToUif(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_RESOURCE *DstRes,
    UINT32 DstMip,
    UINT32 DstLayer,
    UINT32 DstFullW,
    UINT32 DstFullH,
    UINT32 Dx0,
    UINT32 Dy0,
    VC7_UMD_RESOURCE *SrcRes,
    UINT32 SrcMip,
    UINT32 SrcLayer,
    UINT32 SrcBpp,
    UINT32 Sx0,
    UINT32 Sy0,
    UINT32 CopyW,
    UINT32 CopyH,
    BOOL ClearPendingColorOnSuccess)
{
    UINT64 doneFenceNow = Dev->pFenceCpuVa ? *(volatile UINT64 *)Dev->pFenceCpuVa : 0ull;
    if (SrcRes->LastWriteFence > doneFenceNow) {
        (void)Vc7UmdWaitFenceValue(Dev, SrcRes->LastWriteFence);
    }
    if (SrcRes->GpuWroteNeedsCacheInval) {
        if (SUCCEEDED(Vc7UmdMaintainStagingCache(Dev, SrcRes))) {
            SrcRes->GpuWroteNeedsCacheInval = FALSE;
        }
    }
    UINT64 dstFence = (DstRes->LastWriteFence > DstRes->LastReadFence)
        ? DstRes->LastWriteFence : DstRes->LastReadFence;
    if (dstFence > doneFenceNow) {
        if (Dx0 == 0u && Dy0 == 0u && CopyW == DstFullW && CopyH == DstFullH &&
            DstRes->MipLevels == 1u && DstRes->ArraySize == 1u && !DstRes->Layout.Is3D &&
            DstRes->MapRefCount == 0u &&
            Vc7UmdRotateResourceBo(Dev, DstRes, dstFence, TRUE)) {
            dstFence = 0ull;
        } else {
            (void)Vc7UmdWaitFenceValue(Dev, dstFence);
        }
    }

    BOOL srcWasLocked = SrcRes->Bo.Locked;
    BOOL dstWasLocked = DstRes->Bo.Locked;
    if (SUCCEEDED(LockBoLocal(Dev, &SrcRes->Bo)) && SUCCEEDED(LockBoLocal(Dev, &DstRes->Bo))) {
        Vc7UmdDropUifShadow(
            Dev, DstRes,
            !(Dx0 == 0u && Dy0 == 0u && CopyW == DstFullW && CopyH == DstFullH));
        if (ClearPendingColorOnSuccess && DstRes->PendingColorClear) {
            DstRes->PendingColorClear = FALSE;
            UntrackPendingClear(Dev, DstRes);
        }
        DstRes->HasUnshadowedCpuData = TRUE;
        DstRes->GpuModifiedUif       = FALSE;
        UINT64 srcSubOff = 0ull;
        UINT32 srcRp     = 0u;
        ComputeLinearSubInfoLocal(SrcRes, SrcMip, SrcLayer, &srcSubOff, &srcRp, NULL);
        const UINT8 *srcPtr = (const UINT8 *)SrcRes->Bo.CpuPtr + srcSubOff +
                              (SIZE_T)Sy0 * srcRp + (SIZE_T)Sx0 * SrcBpp;
        if (DstRes->BcFormat != (VC7_BC_FORMAT)0 &&
            Sx0 == 0u && Sy0 == 0u && Dx0 == 0u && Dy0 == 0u &&
            CopyW == DstFullW && CopyH == DstFullH) {
            (void)Vc7V3dTranscodeBcToTiledUif(
                DstRes->Bo.CpuPtr, &DstRes->Layout, DstMip, DstLayer,
                DstRes->BcFormat, srcPtr, srcRp);
        } else {
            const VC7_IMAGE_SLICE *sl = &DstRes->Layout.Slices[DstMip];
            SIZE_T dstSliceOff = (SIZE_T)sl->Offset + (SIZE_T)DstLayer * DstRes->Layout.LayerStrideBytes;
            if (sl->Tiling == VC7_TILING_RASTER) {
                UINT8 *dBase = (UINT8 *)DstRes->Bo.CpuPtr + dstSliceOff +
                               (SIZE_T)Dy0 * sl->Stride + (SIZE_T)Dx0 * DstRes->Layout.Cpp;
                UINT32 rowB = CopyW * DstRes->Layout.Cpp;
                for (UINT32 y = 0u; y < CopyH; ++y) {
                    memcpy(dBase + (SIZE_T)y * sl->Stride, srcPtr + (SIZE_T)y * srcRp, rowB);
                }
            } else if (!DstRes->Layout.Is3D &&
                       Dx0 == 0u && Dy0 == 0u &&
                       CopyW == DstFullW && CopyH == DstFullH) {
                Vc7V3dUploadTiledLayer(
                    DstRes->Bo.CpuPtr, &DstRes->Layout, DstMip, DstLayer, srcPtr, srcRp);
            } else {
                struct vc7_mesa_pipe_box box = {
                    (int32_t)Dx0, (int32_t)CopyW,
                    (int32_t)Dy0, (int32_t)CopyH,
                    0, 1
                };
                v3d_store_tiled_image(
                    (UINT8 *)DstRes->Bo.CpuPtr + dstSliceOff,
                    sl->Stride,
                    (void *)srcPtr,
                    srcRp,
                    (int)sl->Tiling,
                    (int)DstRes->Layout.Cpp,
                    sl->PaddedHeight,
                    &box);
            }
        }
        DrawWcBarrier();
        if (Dev->TraceEnabled) {
            Vc7UmdTraceIncTextureUploads(Dev);
        }
        if (!dstWasLocked && !DstRes->KeepBoLocked && DstRes->MapRefCount == 0u) {
            UnlockBoLocal(Dev, &DstRes->Bo);
        }
        if (!srcWasLocked && !SrcRes->KeepBoLocked && SrcRes->MapRefCount == 0u) {
            UnlockBoLocal(Dev, &SrcRes->Bo);
        }
        return TRUE;
    }
    if (!dstWasLocked && !DstRes->KeepBoLocked && DstRes->MapRefCount == 0u) {
        UnlockBoLocal(Dev, &DstRes->Bo);
    }
    if (!srcWasLocked && !SrcRes->KeepBoLocked && SrcRes->MapRefCount == 0u) {
        UnlockBoLocal(Dev, &SrcRes->Bo);
    }
    return FALSE;
}

extern "C" HRESULT Vc7UmdGpuBlitSubresource(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_RESOURCE *DstRes,
    UINT32 DstSubresource,
    const D3D10_DDI_RECT *DstRect,
    VC7_UMD_RESOURCE *SrcRes,
    UINT32 SrcSubresource,
    const D3D10_DDI_RECT *SrcRect,
    DXGI_DDI_MODE_ROTATION Rotate,
    BOOL LinearFilter,
    BOOL PreserveRawBits)
{
    if (!Dev || !DstRes || !SrcRes || !Dev->RingInitialized) {
        return E_INVALIDARG;
    }

    if (Dev->DirtyUifShadowHead != NULL) {
        Vc7UmdFlushDirtyUifShadows(Dev);
    }
    DstRes->GpuModifiedUif = TRUE;
    if (DstRes->UifShadow) {
        Vc7UmdDropUifShadow(Dev, DstRes, FALSE);
    }

    (void)Vc7UmdEnsureBoResident(Dev, &SrcRes->Bo);
    (void)Vc7UmdEnsureBoResident(Dev, &DstRes->Bo);

    UINT32 srcMips  = (SrcRes->MipLevels > 0u) ? SrcRes->MipLevels : 1u;
    UINT32 srcMip   = SrcSubresource % srcMips;
    UINT32 srcLayer = SrcSubresource / srcMips;
    UINT32 dstMips  = (DstRes->MipLevels > 0u) ? DstRes->MipLevels : 1u;
    UINT32 dstMip   = DstSubresource % dstMips;
    UINT32 dstLayer = DstSubresource / dstMips;

    UINT32 srcFullW = MinifyDim(SrcRes->Width, srcMip);
    UINT32 srcFullH = MinifyDim(SrcRes->Height, srcMip);
    UINT32 dstFullW = MinifyDim(DstRes->Width, dstMip);
    UINT32 dstFullH = MinifyDim(DstRes->Height, dstMip);

    UINT32 sx0 = 0u, sy0 = 0u, sx1 = srcFullW, sy1 = srcFullH;
    if (SrcRect) {
        sx0 = (SrcRect->left   > 0) ? (UINT32)SrcRect->left   : 0u;
        sy0 = (SrcRect->top    > 0) ? (UINT32)SrcRect->top    : 0u;
        sx1 = (SrcRect->right  > 0) ? (UINT32)SrcRect->right  : 0u;
        sy1 = (SrcRect->bottom > 0) ? (UINT32)SrcRect->bottom : 0u;
        if (sx1 > srcFullW) sx1 = srcFullW;
        if (sy1 > srcFullH) sy1 = srcFullH;
    }
    UINT32 dx0 = 0u, dy0 = 0u, dx1 = dstFullW, dy1 = dstFullH;
    if (DstRect) {
        dx0 = (DstRect->left   > 0) ? (UINT32)DstRect->left   : 0u;
        dy0 = (DstRect->top    > 0) ? (UINT32)DstRect->top    : 0u;
        dx1 = (DstRect->right  > 0) ? (UINT32)DstRect->right  : 0u;
        dy1 = (DstRect->bottom > 0) ? (UINT32)DstRect->bottom : 0u;
        if (dx1 > dstFullW) dx1 = dstFullW;
        if (dy1 > dstFullH) dy1 = dstFullH;
    }
    if (sx0 >= sx1 || sy0 >= sy1 || dx0 >= dx1 || dy0 >= dy1) {
        return S_OK;
    }

    UINT32 copyW  = sx1 - sx0;
    UINT32 copyH  = sy1 - sy0;
    UINT32 dstW   = dx1 - dx0;
    UINT32 dstH   = dy1 - dy0;
    UINT64 doneFenceNow = Dev->pFenceCpuVa ? *(volatile UINT64 *)Dev->pFenceCpuVa : 0ull;
    UINT64 pendFenceNow = Dev->NextFenceValue + 1ull;
    UINT32 srcBpp = (SrcRes->DxgiFormat == DXGI_FORMAT_YUY2) ? 2u : PixelFormatCpp(SrcRes->InternalFormat);
    UINT32 dstBpp = (DstRes->DxgiFormat == DXGI_FORMAT_YUY2) ? 2u : PixelFormatCpp(DstRes->InternalFormat);

    /* Zero-Pass-Split Fast Path: Cached Linear Staging -> Idle UIF Default Texture (NEON UIF Tiler).
     * When neither SrcRes nor DstRes has pending clears, active-pass RT/DS/UAV/SRV references, or
     * unsubmitted ring fences, tile directly via CPU NEON while keeping Dev->ActivePass open! */
    BOOL isStagingToUifFast =
        (SrcRes != DstRes &&
         SrcRes->IsLinear && SrcRes->Bo.Tier == Vc7TierCachedReadback && !DstRes->IsLinear &&
         Rotate == DXGI_DDI_MODE_ROTATION_IDENTITY &&
         copyW == dstW && copyH == dstH &&
         StripSrgbFormat(SrcRes->InternalFormat) == StripSrgbFormat(DstRes->InternalFormat));
    BOOL srcHasPendingClear = (SrcRes->PendingColorClear || SrcRes->PendingDepthClear || SrcRes->PendingStencilClear);
    BOOL dstNeedsClearFlush = (DstRes->PendingDepthClear || DstRes->PendingStencilClear) ||
                              (DstRes->PendingColorClear &&
                               (DstRect != NULL ||
                                DstRes->PendingClearColorMip != dstMip ||
                                DstRes->PendingClearColorLayer != dstLayer));
    if (isStagingToUifFast &&
        !srcHasPendingClear &&
        !dstNeedsClearFlush &&
        !IsResourceBusyInActivePassOrRing(Dev, SrcRes, FALSE) &&
        !IsResourceBusyInActivePassOrRing(Dev, DstRes, TRUE)) {
        if (TryCpuNeonUploadStagingToUif(
                Dev, DstRes, dstMip, dstLayer, dstFullW, dstFullH, dx0, dy0,
                SrcRes, srcMip, srcLayer, srcBpp, sx0, sy0, copyW, copyH,
                (DstRect == NULL) ? TRUE : FALSE)) {
            return S_OK;
        }
    }

    /* Zero-Pass-Split Fast Path 1b: Idle Linear -> Linear 1:1 unrotated 32bpp / YUY2 TFU DMA.
     * Preserves Dev->ActivePass when neither SrcRes nor DstRes is referenced by ActivePass/CurRingSlot! */
    BOOL isYuy2Pair = (SrcRes->DxgiFormat == DXGI_FORMAT_YUY2 &&
                       DstRes->DxgiFormat == DXGI_FORMAT_YUY2 &&
                       ((sx0 | dx0 | copyW) & 1u) == 0u);
    BOOL isLinearTfuEligible =
        (SrcRes->IsLinear && DstRes->IsLinear &&
         Rotate == DXGI_DDI_MODE_ROTATION_IDENTITY &&
         copyW == dstW && copyH == dstH &&
         (isYuy2Pair ||
          (srcBpp == 4u && dstBpp == 4u &&
           StripSrgbFormat(SrcRes->InternalFormat) == StripSrgbFormat(DstRes->InternalFormat))));
    if (isLinearTfuEligible &&
        !srcHasPendingClear &&
        !dstNeedsClearFlush &&
        !IsResourceBusyInActivePassOrRing(Dev, SrcRes, FALSE) &&
        !IsResourceBusyInActivePassOrRing(Dev, DstRes, TRUE)) {
        UINT64 srcSubOff = 0ull, dstSubOff = 0ull;
        UINT32 srcRp = 0u, dstRp = 0u;
        ComputeLinearSubInfoLocal(SrcRes, srcMip, srcLayer, &srcSubOff, &srcRp, NULL);
        ComputeLinearSubInfoLocal(DstRes, dstMip, dstLayer, &dstSubOff, &dstRp, NULL);
        if ((srcRp & 3u) == 0u && (dstRp & 3u) == 0u) {
            HRESULT hrHead = Vc7UmdEnsurePacketHeadroom(Dev, 1u);
            if (FAILED(hrHead)) {
                return hrHead;
            }
            if (DstRect == NULL && DstRes->PendingColorClear) {
                DstRes->PendingColorClear = FALSE;
                UntrackPendingClear(Dev, DstRes);
            }
            UINT32 flags = 0u;
            if (SrcRes->Bo.Tier == Vc7TierCachedReadback && SrcRes->CpuCacheDirty) {
                if (SUCCEEDED(Vc7UmdMaintainStagingCache(Dev, SrcRes))) {
                    SrcRes->CpuCacheDirty    = FALSE;
                    SrcRes->DirtySubresource = 0xFFFFFFFFu;
                } else {
                    flags |= VC7_CMD_FLAG_SRC_CACHED;
                }
            }
            if (DstRes->Bo.Tier == Vc7TierCachedReadback) {
                flags |= VC7_CMD_FLAG_DST_CACHED;
                DstRes->GpuWroteNeedsCacheInval = TRUE;
            }
            VC7_CMD_PACKET pkt;
            memset(&pkt, 0, sizeof(pkt));
            pkt.Opcode                  = Vc7CmdTfuBlit;
            pkt.Flags                   = flags;
            pkt.SizeBytes               = sizeof(pkt);
            pkt.u.TfuBlit.SrcGpuVa      = SrcRes->Bo.GpuVa + srcSubOff + (UINT64)sy0 * srcRp + (UINT64)sx0 * srcBpp;
            pkt.u.TfuBlit.DstGpuVa      = DstRes->Bo.GpuVa + dstSubOff + (UINT64)dy0 * dstRp + (UINT64)dx0 * dstBpp;
            pkt.u.TfuBlit.WidthPx       = isYuy2Pair ? (copyW / 2u) : copyW;
            pkt.u.TfuBlit.HeightPx      = copyH;
            pkt.u.TfuBlit.SrcPitchBytes = srcRp;
            pkt.u.TfuBlit.DstPitchBytes = dstRp;
            HRESULT hr = Vc7UmdAppendPacket(Dev, &pkt);
            if (SUCCEEDED(hr)) {
                UINT64 pf = Dev->NextFenceValue + 1ull;
                DstRes->LastWriteFence = pf;
                SrcRes->LastReadFence  = pf;
                DstRes->ShadowUifDirty = TRUE;
                if (DstRes->DxgiFormat == DXGI_FORMAT_YUY2 && DstRes->Plane1OffsetBytes > 0u) {
                    DstRes->Yuy2ScanoutDirty = TRUE;
                }
                Dev->DirtyFlags       |= VC7_DIRTY_SRV;
                if (Dev->TraceEnabled &&
                    (SrcRes->Usage == D3D10_DDI_USAGE_STAGING || SrcRes->Usage == D3D10_DDI_USAGE_DYNAMIC) &&
                    DstRes->Usage == D3D10_DDI_USAGE_DEFAULT) {
                    Vc7UmdTraceIncTextureUploads(Dev);
                }
            }
            return hr;
        }
    }

    Vc7UmdMaterializePendingClear(Dev, SrcRes);
    if (DstRect != NULL || dstNeedsClearFlush) {
        Vc7UmdMaterializePendingClear(Dev, DstRes);
    } else {
        DstRes->PendingColorClear = FALSE;
        UntrackPendingClear(Dev, DstRes);
    }
    Vc7UmdEndPassIfReferencing(Dev, SrcRes);
    Vc7UmdEndPassIfReferencing(Dev, DstRes);
    if (Dev->ActivePass.Active &&
        (DstRes->LastReadFence == pendFenceNow || DstRes->LastWriteFence == pendFenceNow)) {
        if (!DstRes->IsLinear &&
            DstRes->MipLevels == 1u && DstRes->ArraySize == 1u && !DstRes->Layout.Is3D &&
            dx0 == 0u && dy0 == 0u && copyW == dstFullW && copyH == dstFullH &&
            Rotate == DXGI_DDI_MODE_ROTATION_IDENTITY &&
            DstRes->MapRefCount == 0u &&
            Vc7UmdRotateResourceBo(Dev, DstRes, pendFenceNow, FALSE)) {
            Dev->DirtyFlags |= Vc7UmdDirtyFlagsForResource(DstRes);
        } else {
            (void)Vc7UmdEndPass(Dev);
        }
    }

    /* Fast Path 1: Linear -> Linear 1:1 unrotated 32bpp (or even-width YUY2) -> V3D TFU Hardware DMA */
    if (isLinearTfuEligible) {
        UINT64 srcSubOff = 0ull, dstSubOff = 0ull;
        UINT32 srcRp = 0u, dstRp = 0u;
        ComputeLinearSubInfoLocal(SrcRes, srcMip, srcLayer, &srcSubOff, &srcRp, NULL);
        ComputeLinearSubInfoLocal(DstRes, dstMip, dstLayer, &dstSubOff, &dstRp, NULL);
        if ((srcRp & 3u) == 0u && (dstRp & 3u) == 0u) {
            if (Dev->ActivePass.Active &&
                Dev->Ring[Dev->CurRingSlot].PacketCount + 2u >= VC7_CMD_MAX_PACKETS) {
                (void)Vc7UmdEndPass(Dev);
            }
            UINT32 flags = 0u;
            if (SrcRes->Bo.Tier == Vc7TierCachedReadback && SrcRes->CpuCacheDirty) {
                if (SUCCEEDED(Vc7UmdMaintainStagingCache(Dev, SrcRes))) {
                    SrcRes->CpuCacheDirty    = FALSE;
                    SrcRes->DirtySubresource = 0xFFFFFFFFu;
                } else {
                    flags |= VC7_CMD_FLAG_SRC_CACHED;
                }
            }
            if (DstRes->Bo.Tier == Vc7TierCachedReadback) {
                flags |= VC7_CMD_FLAG_DST_CACHED;
                DstRes->GpuWroteNeedsCacheInval = TRUE;
            }
            VC7_CMD_PACKET pkt;
            memset(&pkt, 0, sizeof(pkt));
            pkt.Opcode                  = Vc7CmdTfuBlit;
            pkt.Flags                   = flags;
            pkt.SizeBytes               = sizeof(pkt);
            pkt.u.TfuBlit.SrcGpuVa      = SrcRes->Bo.GpuVa + srcSubOff + (UINT64)sy0 * srcRp + (UINT64)sx0 * srcBpp;
            pkt.u.TfuBlit.DstGpuVa      = DstRes->Bo.GpuVa + dstSubOff + (UINT64)dy0 * dstRp + (UINT64)dx0 * dstBpp;
            pkt.u.TfuBlit.WidthPx       = isYuy2Pair ? (copyW / 2u) : copyW;
            pkt.u.TfuBlit.HeightPx      = copyH;
            pkt.u.TfuBlit.SrcPitchBytes = srcRp;
            pkt.u.TfuBlit.DstPitchBytes = dstRp;
            HRESULT hr = Vc7UmdAppendPacket(Dev, &pkt);
            if (SUCCEEDED(hr)) {
                UINT64 pf = Dev->NextFenceValue + 1ull;
                DstRes->LastWriteFence = pf;
                SrcRes->LastReadFence  = pf;
                DstRes->ShadowUifDirty = TRUE;
                if (DstRes->DxgiFormat == DXGI_FORMAT_YUY2 && DstRes->Plane1OffsetBytes > 0u) {
                    DstRes->Yuy2ScanoutDirty = TRUE;
                }
                Dev->DirtyFlags       |= VC7_DIRTY_SRV;
                if (Dev->TraceEnabled &&
                    (SrcRes->Usage == D3D10_DDI_USAGE_STAGING || SrcRes->Usage == D3D10_DDI_USAGE_DYNAMIC) &&
                    DstRes->Usage == D3D10_DDI_USAGE_DEFAULT) {
                    Vc7UmdTraceIncTextureUploads(Dev);
                }
            }
            return hr;
        }
    }

    /* Fast Path 1b: WC Linear (or GPU-written Staging) -> UIF Default Texture via V3D 7.1 Hardware TFU
     * Keep CPU-written CachedReadback staging on Fast Path 2 so L1/L2/L3-hot staging copies avoid
     * D3DDDICB_ESCAPE DC CVAC syscalls and never mark SrcRes->LastReadFence busy! */
    if (SrcRes->IsLinear && !DstRes->IsLinear &&
        (SrcRes->Bo.Tier != Vc7TierCachedReadback || SrcRes->LastWriteFence > doneFenceNow) &&
        Rotate == DXGI_DDI_MODE_ROTATION_IDENTITY &&
        !DstRes->Layout.Is3D && DstRes->SampleCount == 1u &&
        DstRes->BcFormat == (VC7_BC_FORMAT)0 &&
        dstMip == 0u && dx0 == 0u && dy0 == 0u &&
        copyW == dstFullW && copyH == dstFullH &&
        copyW > 0u && copyW <= 16384u && copyH > 0u && copyH <= 16384u &&
        (srcBpp == 1u || srcBpp == 2u || srcBpp == 4u) && srcBpp == dstBpp &&
        StripSrgbFormat(SrcRes->InternalFormat) == StripSrgbFormat(DstRes->InternalFormat)) {
        const VC7_IMAGE_SLICE *dstSl = &DstRes->Layout.Slices[0];
        UINT64 srcSubOff = 0ull;
        UINT32 srcRp     = 0u;
        ComputeLinearSubInfoLocal(SrcRes, srcMip, srcLayer, &srcSubOff, &srcRp, NULL);
        UINT64 srcStartOff  = srcSubOff + (UINT64)sy0 * (UINT64)srcRp + (UINT64)sx0 * (UINT64)srcBpp;
        UINT64 srcSpanBytes = (UINT64)(copyH - 1u) * (UINT64)srcRp + (UINT64)copyW * (UINT64)srcBpp;
        UINT64 dstSliceOff  = (UINT64)dstSl->Offset + (UINT64)dstLayer * (UINT64)DstRes->Layout.LayerStrideBytes;
        if (dstSl->Tiling >= VC7_TILING_LINEARTILE &&
            dstSl->Tiling <= VC7_TILING_UIF_XOR &&
            (srcRp % srcBpp) == 0u && (srcRp / srcBpp) >= copyW &&
            srcStartOff + srcSpanBytes <= SrcRes->Bo.SizeBytes &&
            dstSliceOff + dstSl->SizeBytes <= DstRes->Bo.SizeBytes &&
            (((SrcRes->Bo.GpuVa + srcStartOff) | (DstRes->Bo.GpuVa + dstSliceOff)) & 63ull) == 0ull) {
            if (Dev->ActivePass.Active &&
                Dev->Ring[Dev->CurRingSlot].PacketCount + 2u >= VC7_CMD_MAX_PACKETS) {
                (void)Vc7UmdEndPass(Dev);
            }
            UINT32 flags = 0u;
            if (SrcRes->Bo.Tier == Vc7TierCachedReadback && SrcRes->CpuCacheDirty) {
                if (SUCCEEDED(Vc7UmdMaintainStagingCacheRange(Dev, SrcRes, srcStartOff, srcSpanBytes))) {
                    if (srcStartOff == 0ull && srcSpanBytes >= SrcRes->SizeBytes) {
                        SrcRes->CpuCacheDirty    = FALSE;
                        SrcRes->DirtySubresource = 0xFFFFFFFFu;
                    }
                } else {
                    flags |= VC7_CMD_FLAG_SRC_CACHED;
                }
            }
            UINT32 iocFmt    = 3u + (dstSl->Tiling - VC7_TILING_LINEARTILE);
            UINT32 iocStride = (dstSl->Tiling >= VC7_TILING_UIF_NO_XOR)
                ? dstSl->PaddedHeightUifBlocks : 0u;
            UINT32 icfgFmt   = (srcBpp == 4u) ? 0u : ((srcBpp == 2u) ? ((16u << 16) | 1u) : 1u);

            VC7_CMD_PACKET pkt;
            memset(&pkt, 0, sizeof(pkt));
            pkt.Opcode                     = Vc7CmdTfuBlit;
            pkt.Flags                      = flags;
            pkt.SizeBytes                  = sizeof(pkt);
            pkt.u.TfuBlit.SrcGpuVa         = SrcRes->Bo.GpuVa + srcStartOff;
            pkt.u.TfuBlit.DstGpuVa         = DstRes->Bo.GpuVa + dstSliceOff;
            pkt.u.TfuBlit.WidthPx          = copyW;
            pkt.u.TfuBlit.HeightPx         = copyH;
            pkt.u.TfuBlit.SrcPitchBytes    = (srcRp / srcBpp) * 4u;
            pkt.u.TfuBlit.DstPitchBytes    = copyW * 4u;
            pkt.u.TfuBlit.IcfgFormat       = icfgFmt;
            pkt.u.TfuBlit.IocFormat        = (iocFmt << 12) | (iocStride << 16);
            pkt.u.TfuBlit.SrcBytesOverride = (srcBpp < 4u) ? srcSpanBytes : 0ull;
            pkt.u.TfuBlit.DstBytesOverride = dstSl->SizeBytes;
            HRESULT hr = Vc7UmdAppendPacket(Dev, &pkt);
            if (SUCCEEDED(hr)) {
                UINT64 pf              = Dev->NextFenceValue + 1ull;
                DstRes->LastWriteFence = pf;
                SrcRes->LastReadFence  = pf;
                Dev->DirtyFlags       |= Vc7UmdDirtyFlagsForResource(DstRes);
                if (Dev->TraceEnabled) {
                    Vc7UmdTraceIncTextureUploads(Dev);
                }
            }
            return hr;
        }
    }

    /* Fast Path 2: Cached Linear Staging -> UIF Default Texture (NEON UIF Tiler, 0 WC reads!) */
    if (isStagingToUifFast) {
        if (TryCpuNeonUploadStagingToUif(
                Dev, DstRes, dstMip, dstLayer, dstFullW, dstFullH, dx0, dy0,
                SrcRes, srcMip, srcLayer, srcBpp, sx0, sy0, copyW, copyH, FALSE)) {
            return S_OK;
        }
    }

    /* Universal GPU Path: V3D 7.1 RCL FullscreenBlit (UIF -> UIF / UIF -> Linear / UIF -> Cached Staging) */
    (void)Vc7UmdEndPass(Dev);
    const VC7_IMAGE_LAYOUT *srcLayout = NULL;
    UINT64 srcBaseVa = 0ull;
    if (SrcRes->IsLinear) {
        if (!EnsureLinearResourceShadowUif(Dev, SrcRes)) {
            return E_FAIL;
        }
        srcLayout = &SrcRes->ShadowUifLayout;
        srcBaseVa = SrcRes->ShadowUifBo.GpuVa;
    } else {
        srcLayout = &SrcRes->Layout;
        srcBaseVa = SrcRes->Bo.GpuVa;
    }

    VC7_PIXEL_FORMAT srcFmt = PreserveRawBits ? StripSrgbFormat(SrcRes->InternalFormat) : SrcRes->InternalFormat;
    VC7_PIXEL_FORMAT dstFmt = PreserveRawBits ? StripSrgbFormat(DstRes->InternalFormat) : DstRes->InternalFormat;

    /* For non-color-renderable 32bpp formats (e.g. D24S8/D32F raw copy), alias as RGBA8 for bit-exact copy */
    if (PreserveRawBits &&
        (srcFmt == VC7_FMT_D24_UNORM_S8_UINT || srcFmt == VC7_FMT_D32_FLOAT || srcFmt == VC7_FMT_R32_UINT)) {
        srcFmt = VC7_FMT_R8G8B8A8_UNORM;
        dstFmt = VC7_FMT_R8G8B8A8_UNORM;
    }

    const VC7_PROG_CACHE_ENTRY *prog = GetBuiltinBlitProgram(Dev, dstFmt);
    if (!prog || !prog->Uploaded) {
        return E_FAIL;
    }

    if (!EnsureQtsCapacity(Dev, EstimateQtsBytes(dstFullW, dstFullH, 1u, 1u))) {
        return E_OUTOFMEMORY;
    }
    HRESULT hrHead = Vc7UmdEnsurePacketHeadroom(Dev, 1u);
    if (FAILED(hrHead)) {
        return hrHead;
    }

    VC7_RING_SLOT *slot = &Dev->Ring[Dev->CurRingSlot];
    if (slot->Arena.Capacity - slot->Arena.Offset < 256u * 1024u) {
        HRESULT hr = Vc7UmdFlushAndGrowArena(Dev, 256u * 1024u);
        if (FAILED(hr)) return hr;
        slot = &Dev->Ring[Dev->CurRingSlot];
    }

    /* Pack 32B V3D71_TEXTURE_SHADER_STATE into Arena for exact (srcLayer, srcMip) */
    VC7_IMAGE_LAYOUT viewLayout = *srcLayout;
    viewLayout.Format    = srcFmt;
    viewLayout.ArraySize = 1u;
    viewLayout.IsCube    = false;
    UINT32 texStateVa = 0u;
    UINT8 *texStateCpu = Vc7V3dArenaAlloc(&slot->Arena, 32u, 32u, &texStateVa);
    if (!texStateCpu) {
        return E_OUTOFMEMORY;
    }
    UINT32 srcLayerVa = (UINT32)(srcBaseVa + (UINT64)srcLayer * srcLayout->LayerStrideBytes);
    if (!Vc7V3dPackTextureState71(&viewLayout, srcLayerVa, srcMip, 1u, texStateCpu)) {
        return E_FAIL;
    }

    /* Setup destination RT descriptor (with sub-window RASTER fast-path for 64B-aligned sub-box readbacks) */
    BOOL fullDstCover     = (dx0 == 0u && dy0 == 0u && dx1 == dstFullW && dy1 == dstFullH);
    UINT32 rtW            = dstFullW;
    UINT32 rtH            = dstFullH;
    UINT32 subDx0         = dx0;
    UINT32 subDy0         = dy0;
    UINT32 subDx1         = dx1;
    UINT32 subDy1         = dy1;
    UINT64 rasterSubBytes = 0ull;
    VC7_RT_DESC rt;
    memset(&rt, 0, sizeof(rt));
    rt.Format       = dstFmt;
    rt.LoadExisting = fullDstCover ? false : true;
    rt.StoreResult  = true;
    if (DstRes->IsLinear) {
        UINT64 dstSubOff = 0ull;
        UINT32 dstRp = 0u;
        ComputeLinearSubInfoLocal(DstRes, dstMip, dstLayer, &dstSubOff, &dstRp, NULL);
        UINT32 fmtBpp    = PixelFormatCpp(dstFmt);
        UINT64 subWinOff = dstSubOff + (UINT64)dy0 * (UINT64)dstRp + (UINT64)dx0 * (UINT64)fmtBpp;
        UINT32 rowSpanB  = dstW * fmtBpp;
        if (!fullDstCover && fmtBpp > 0u &&
            ((subWinOff & 63ull) == 0ull) &&
            ((dstRp & 63u) == 0u) &&
            (((rowSpanB & 63u) == 0u) || dx1 == dstFullW)) {
            rt.GpuVa        = (UINT32)(DstRes->Bo.GpuVa + subWinOff);
            rtW             = dstW;
            rtH             = dstH;
            subDx0          = 0u;
            subDy0          = 0u;
            subDx1          = dstW;
            subDy1          = dstH;
            rt.LoadExisting = false;
            rasterSubBytes  = (UINT64)(dstH - 1u) * (UINT64)dstRp + (UINT64)rowSpanB;
        } else {
            rt.GpuVa = (UINT32)(DstRes->Bo.GpuVa + dstSubOff);
        }
        rt.Tiling      = VC7_TILING_RASTER;
        rt.StrideBytes = dstRp;
    } else {
        UINT32 dstOff = DstRes->Layout.Slices[dstMip].Offset + dstLayer * DstRes->Layout.LayerStrideBytes;
        rt.GpuVa                 = (UINT32)(DstRes->Bo.GpuVa + dstOff);
        rt.Tiling                = DstRes->Layout.Slices[dstMip].Tiling;
        rt.StrideBytes           = DstRes->Layout.Slices[dstMip].Stride;
        rt.PaddedHeightUifBlocks = DstRes->Layout.Slices[dstMip].PaddedHeightUifBlocks;
    }
    rt.Width  = rtW;
    rt.Height = rtH;

    VC7_PASS_BUILDER pass;
    if (!Vc7V3dPassBeginEx(&pass, &slot->Arena, &rt, NULL, 16384u)) {
        return E_FAIL;
    }

    /* Build 4-vertex quad with exact UV corners + rotation support */
    UINT32 vbVa = 0u;
    VC7_BLIT_VERTEX *verts = (VC7_BLIT_VERTEX *)Vc7V3dArenaAlloc(
        &slot->Arena, 4u * sizeof(VC7_BLIT_VERTEX), 64u, &vbVa);
    UINT32 cbVa = 0u;
    FLOAT *cb = (FLOAT *)Vc7V3dArenaAlloc(&slot->Arena, 16u, 64u, &cbVa);
    if (!verts || !cb) {
        return E_OUTOFMEMORY;
    }
    cb[0] = 0.0f; cb[1] = 0.0f; cb[2] = 0.0f; cb[3] = 0.0f;

    FLOAT nx0 = (2.0f * (FLOAT)subDx0 / (FLOAT)rtW) - 1.0f;
    FLOAT nx1 = (2.0f * (FLOAT)subDx1 / (FLOAT)rtW) - 1.0f;
    FLOAT ny0 = 1.0f - (2.0f * (FLOAT)subDy0 / (FLOAT)rtH);
    FLOAT ny1 = 1.0f - (2.0f * (FLOAT)subDy1 / (FLOAT)rtH);

    FLOAT u0 = (FLOAT)sx0 / (FLOAT)srcFullW;
    FLOAT u1 = (FLOAT)sx1 / (FLOAT)srcFullW;
    FLOAT v0 = (FLOAT)sy0 / (FLOAT)srcFullH;
    FLOAT v1 = (FLOAT)sy1 / (FLOAT)srcFullH;

    FLOAT uv[4][2]; /* TL, TR, BL, BR */
    switch (Rotate) {
    case DXGI_DDI_MODE_ROTATION_ROTATE90:
        uv[0][0] = u0; uv[0][1] = v1;
        uv[1][0] = u0; uv[1][1] = v0;
        uv[2][0] = u1; uv[2][1] = v1;
        uv[3][0] = u1; uv[3][1] = v0;
        break;
    case DXGI_DDI_MODE_ROTATION_ROTATE180:
        uv[0][0] = u1; uv[0][1] = v1;
        uv[1][0] = u0; uv[1][1] = v1;
        uv[2][0] = u1; uv[2][1] = v0;
        uv[3][0] = u0; uv[3][1] = v0;
        break;
    case DXGI_DDI_MODE_ROTATION_ROTATE270:
        uv[0][0] = u1; uv[0][1] = v0;
        uv[1][0] = u1; uv[1][1] = v1;
        uv[2][0] = u0; uv[2][1] = v0;
        uv[3][0] = u0; uv[3][1] = v1;
        break;
    case DXGI_DDI_MODE_ROTATION_IDENTITY:
    default:
        uv[0][0] = u0; uv[0][1] = v0;
        uv[1][0] = u1; uv[1][1] = v0;
        uv[2][0] = u0; uv[2][1] = v1;
        uv[3][0] = u1; uv[3][1] = v1;
        break;
    }

    verts[0] = { nx0, ny0, 0.0f, uv[0][0], uv[0][1] };
    verts[1] = { nx1, ny0, 0.0f, uv[1][0], uv[1][1] };
    verts[2] = { nx0, ny1, 0.0f, uv[2][0], uv[2][1] };
    verts[3] = { nx1, ny1, 0.0f, uv[3][0], uv[3][1] };

    VC7_DRAW_CALL draw;
    memset(&draw, 0, sizeof(draw));
    draw.Program        = &prog->Graphics;
    draw.CoordCodeGpuVa = prog->CoordCodeGpuVa;
    draw.VsCodeGpuVa    = prog->VsCodeGpuVa;
    draw.FsCodeGpuVa    = prog->FsCodeGpuVa;

    draw.Viewport.TopLeftX    = 0.0f;
    draw.Viewport.TopLeftY    = 0.0f;
    draw.Viewport.Width       = (FLOAT)rtW;
    draw.Viewport.Height      = (FLOAT)rtH;
    draw.Viewport.MinDepth    = 0.0f;
    draw.Viewport.MaxDepth    = 1.0f;
    draw.Viewport.FlipYForD3d = true;

    draw.Scissor.Left   = subDx0;
    draw.Scissor.Top    = subDy0;
    draw.Scissor.Right  = subDx1;
    draw.Scissor.Bottom = subDy1;

    draw.Raster.CullMode        = VC7_CULL_NONE;
    draw.Raster.DepthClipEnable = true;
    draw.Blend.Enabled          = false;
    draw.Blend.WriteMask        = 0xFu;

    draw.AttrCount = 2u;
    draw.Attrs[0].Location        = 0u;
    draw.Attrs[0].BufferGpuVa     = vbVa;
    draw.Attrs[0].BufferSizeBytes = 4u * sizeof(VC7_BLIT_VERTEX);
    draw.Attrs[0].OffsetBytes     = 0u;
    draw.Attrs[0].StrideBytes     = sizeof(VC7_BLIT_VERTEX);
    draw.Attrs[0].Format          = VC7_VFMT_R32G32B32_FLOAT;
    draw.Attrs[1].Location        = 1u;
    draw.Attrs[1].BufferGpuVa     = vbVa;
    draw.Attrs[1].BufferSizeBytes = 4u * sizeof(VC7_BLIT_VERTEX);
    draw.Attrs[1].OffsetBytes     = 12u;
    draw.Attrs[1].StrideBytes     = sizeof(VC7_BLIT_VERTEX);
    draw.Attrs[1].Format          = VC7_VFMT_R32G32_FLOAT;

    draw.FsBindings.UboGpuVa[0]             = cbVa;
    draw.FsBindings.UboSize[0]              = 16u;
    draw.FsBindings.Textures[0].StateGpuVa  = texStateVa;
    draw.FsBindings.Textures[0].Width       = srcFullW;
    draw.FsBindings.Textures[0].Height      = srcFullH;
    draw.FsBindings.Textures[0].Depth       = 1u;
    draw.FsBindings.Textures[0].MipLevels   = 1u;
    draw.FsBindings.Samplers[0].StateGpuVa  = (UINT32)(Dev->DummyBo.GpuVa +
        (LinearFilter ? VC7_DUMMY_SAMP_LINEAR_OFF : VC7_DUMMY_SAMP_POINT_OFF));

    draw.Topology           = VC7_PRIM_TRIANGLE_STRIP;
    draw.Indexed            = false;
    draw.IndexOrVertexCount = 4u;
    draw.InstanceCount      = 1u;

    if (!Vc7V3dPassEmitDraw(&pass, &draw)) {
        return E_FAIL;
    }

    UINT32 reqQts = Vc7V3dPassRequiredQtsBytes(&pass);
    if (Dev->QtsBo.hAllocation == 0 || Dev->QtsBo.SizeBytes < (UINT64)reqQts) {
        return E_OUTOFMEMORY;
    }

    VC7_CMD_PACKET pkt;
    if (!Vc7V3dPassEndEx(
            &pass,
            (UINT32)Dev->QmaBo.GpuVa,
            (UINT32)Dev->QmaBo.SizeBytes,
            (UINT32)Dev->QtsBo.GpuVa,
            reqQts,
            (DstRes->Bo.Tier == Vc7TierCachedReadback),
            &pkt)) {
        return E_FAIL;
    }

    if (rasterSubBytes > 0ull) {
        pkt.u.Cl.TargetBytes = rasterSubBytes;
    }
    ClampPacketTargetBytes(DstRes, dstMip, &pkt);

    HRESULT hr = Vc7UmdAppendPacket(Dev, &pkt);
    if (SUCCEEDED(hr)) {
        UINT64 pf = Dev->NextFenceValue + 1ull;
        DstRes->LastWriteFence = pf;
        SrcRes->LastReadFence  = pf;
        if (DstRes->IsLinear) {
            DstRes->ShadowUifDirty = TRUE;
            Dev->DirtyFlags       |= VC7_DIRTY_SRV;
        }
        if (DstRes->InternalFormat == VC7_FMT_D24_UNORM_S8_UINT || DstRes->HasSeparateStencil) {
            DstRes->StencilNonZero = TRUE;
        }
    }
    return hr;
}

extern "C" HRESULT Vc7UmdGpuBlitSubresourceRects(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_RESOURCE *DstRes,
    UINT32 DstSubresource,
    VC7_UMD_RESOURCE *SrcRes,
    UINT32 SrcSubresource,
    _In_reads_(RectCount) const D3D10_DDI_RECT *Rects,
    UINT32 RectCount,
    BOOL PreserveRawBits)
{
    if (!Dev || !DstRes || !SrcRes || !Dev->RingInitialized) {
        return E_INVALIDARG;
    }
    if (RectCount == 0u || !Rects) {
        return S_OK;
    }

    /* Single rect or hardware TFU Linear->Linear / NEON Staging->UIF paths: dispatch directly */
    if (RectCount == 1u ||
        (SrcRes->IsLinear && DstRes->IsLinear) ||
        (SrcRes->IsLinear && SrcRes->Bo.Tier == Vc7TierCachedReadback && !DstRes->IsLinear)) {
        for (UINT32 k = 0u; k < RectCount; ++k) {
            HRESULT hr = Vc7UmdGpuBlitSubresource(
                Dev, DstRes, DstSubresource, &Rects[k], SrcRes, SrcSubresource, &Rects[k],
                DXGI_DDI_MODE_ROTATION_IDENTITY, FALSE, PreserveRawBits);
            if (FAILED(hr)) {
                return hr;
            }
        }
        return S_OK;
    }

    /* Batched Single-Pass V3D 7.1 RCL Blit for 2..N dirty rects (e.g. windowed Present1 UIF->Linear) */
    if (Dev->DirtyUifShadowHead != NULL) {
        Vc7UmdFlushDirtyUifShadows(Dev);
    }
    DstRes->GpuModifiedUif = TRUE;
    if (DstRes->UifShadow) {
        Vc7UmdDropUifShadow(Dev, DstRes, FALSE);
    }
    (void)Vc7UmdEnsureBoResident(Dev, &SrcRes->Bo);
    (void)Vc7UmdEnsureBoResident(Dev, &DstRes->Bo);
    Vc7UmdMaterializePendingClear(Dev, SrcRes);
    Vc7UmdMaterializePendingClear(Dev, DstRes);
    (void)Vc7UmdEndPass(Dev);

    UINT32 srcMips  = (SrcRes->MipLevels > 0u) ? SrcRes->MipLevels : 1u;
    UINT32 srcMip   = SrcSubresource % srcMips;
    UINT32 srcLayer = SrcSubresource / srcMips;
    UINT32 dstMips  = (DstRes->MipLevels > 0u) ? DstRes->MipLevels : 1u;
    UINT32 dstMip   = DstSubresource % dstMips;
    UINT32 dstLayer = DstSubresource / dstMips;

    UINT32 srcFullW = MinifyDim(SrcRes->Width, srcMip);
    UINT32 srcFullH = MinifyDim(SrcRes->Height, srcMip);
    UINT32 dstFullW = MinifyDim(DstRes->Width, dstMip);
    UINT32 dstFullH = MinifyDim(DstRes->Height, dstMip);
    if (srcFullW == 0u || srcFullH == 0u || dstFullW == 0u || dstFullH == 0u) {
        return S_OK;
    }

    const VC7_IMAGE_LAYOUT *srcLayout = NULL;
    UINT64 srcBaseVa = 0ull;
    if (SrcRes->IsLinear) {
        if (!EnsureLinearResourceShadowUif(Dev, SrcRes)) {
            return E_FAIL;
        }
        srcLayout = &SrcRes->ShadowUifLayout;
        srcBaseVa = SrcRes->ShadowUifBo.GpuVa;
    } else {
        srcLayout = &SrcRes->Layout;
        srcBaseVa = SrcRes->Bo.GpuVa;
    }

    VC7_PIXEL_FORMAT srcFmt = PreserveRawBits ? StripSrgbFormat(SrcRes->InternalFormat) : SrcRes->InternalFormat;
    VC7_PIXEL_FORMAT dstFmt = PreserveRawBits ? StripSrgbFormat(DstRes->InternalFormat) : DstRes->InternalFormat;
    if (PreserveRawBits &&
        (srcFmt == VC7_FMT_D24_UNORM_S8_UINT || srcFmt == VC7_FMT_D32_FLOAT || srcFmt == VC7_FMT_R32_UINT)) {
        srcFmt = VC7_FMT_R8G8B8A8_UNORM;
        dstFmt = VC7_FMT_R8G8B8A8_UNORM;
    }

    const VC7_PROG_CACHE_ENTRY *prog = GetBuiltinBlitProgram(Dev, dstFmt);
    if (!prog || !prog->Uploaded) {
        return E_FAIL;
    }
    if (!EnsureQtsCapacity(Dev, EstimateQtsBytes(dstFullW, dstFullH, 1u, 1u))) {
        return E_OUTOFMEMORY;
    }
    HRESULT hrHead = Vc7UmdEnsurePacketHeadroom(Dev, 1u);
    if (FAILED(hrHead)) {
        return hrHead;
    }

    VC7_RING_SLOT *slot = &Dev->Ring[Dev->CurRingSlot];
    if (slot->Arena.Capacity - slot->Arena.Offset < 256u * 1024u) {
        HRESULT hrG = Vc7UmdFlushAndGrowArena(Dev, 256u * 1024u);
        if (FAILED(hrG)) {
            return hrG;
        }
        slot = &Dev->Ring[Dev->CurRingSlot];
    }

    VC7_IMAGE_LAYOUT viewLayout = *srcLayout;
    viewLayout.Format    = srcFmt;
    viewLayout.ArraySize = 1u;
    viewLayout.IsCube    = false;
    UINT32 texStateVa = 0u, cbVa = 0u;
    UINT8 *texStateCpu = Vc7V3dArenaAlloc(&slot->Arena, 32u, 32u, &texStateVa);
    FLOAT *cb          = (FLOAT *)Vc7V3dArenaAlloc(&slot->Arena, 16u, 64u, &cbVa);
    if (!texStateCpu || !cb) {
        return E_OUTOFMEMORY;
    }
    cb[0] = cb[1] = cb[2] = cb[3] = 0.0f;
    UINT32 srcLayerVa = (UINT32)(srcBaseVa + (UINT64)srcLayer * srcLayout->LayerStrideBytes);
    if (!Vc7V3dPackTextureState71(&viewLayout, srcLayerVa, srcMip, 1u, texStateCpu)) {
        return E_FAIL;
    }

    VC7_RT_DESC rt;
    memset(&rt, 0, sizeof(rt));
    rt.Width        = dstFullW;
    rt.Height       = dstFullH;
    rt.Format       = dstFmt;
    rt.LoadExisting = true;
    rt.StoreResult  = true;
    if (DstRes->IsLinear) {
        UINT64 dstSubOff = 0ull;
        UINT32 dstRp     = 0u;
        ComputeLinearSubInfoLocal(DstRes, dstMip, dstLayer, &dstSubOff, &dstRp, NULL);
        rt.GpuVa       = (UINT32)(DstRes->Bo.GpuVa + dstSubOff);
        rt.Tiling      = VC7_TILING_RASTER;
        rt.StrideBytes = dstRp;
    } else {
        UINT32 dstOff = DstRes->Layout.Slices[dstMip].Offset + dstLayer * DstRes->Layout.LayerStrideBytes;
        rt.GpuVa                 = (UINT32)(DstRes->Bo.GpuVa + dstOff);
        rt.Tiling                = DstRes->Layout.Slices[dstMip].Tiling;
        rt.StrideBytes           = DstRes->Layout.Slices[dstMip].Stride;
        rt.PaddedHeightUifBlocks = DstRes->Layout.Slices[dstMip].PaddedHeightUifBlocks;
    }

    VC7_PASS_BUILDER pass;
    if (!Vc7V3dPassBeginEx(&pass, &slot->Arena, &rt, NULL, 32768u)) {
        return E_FAIL;
    }

    VC7_DRAW_CALL draw;
    memset(&draw, 0, sizeof(draw));
    draw.Program                            = &prog->Graphics;
    draw.CoordCodeGpuVa                     = prog->CoordCodeGpuVa;
    draw.VsCodeGpuVa                        = prog->VsCodeGpuVa;
    draw.FsCodeGpuVa                        = prog->FsCodeGpuVa;
    draw.Viewport.Width                     = (FLOAT)dstFullW;
    draw.Viewport.Height                    = (FLOAT)dstFullH;
    draw.Viewport.MaxDepth                  = 1.0f;
    draw.Viewport.FlipYForD3d               = true;
    draw.Raster.CullMode                    = VC7_CULL_NONE;
    draw.Raster.DepthClipEnable             = true;
    draw.Blend.Enabled                      = false;
    draw.Blend.WriteMask                    = 0xFu;
    draw.AttrCount                          = 2u;
    draw.Attrs[0].Location                  = 0u;
    draw.Attrs[0].BufferSizeBytes           = 4u * sizeof(VC7_BLIT_VERTEX);
    draw.Attrs[0].OffsetBytes               = 0u;
    draw.Attrs[0].StrideBytes               = sizeof(VC7_BLIT_VERTEX);
    draw.Attrs[0].Format                    = VC7_VFMT_R32G32B32_FLOAT;
    draw.Attrs[1].Location                  = 1u;
    draw.Attrs[1].BufferSizeBytes           = 4u * sizeof(VC7_BLIT_VERTEX);
    draw.Attrs[1].OffsetBytes               = 12u;
    draw.Attrs[1].StrideBytes               = sizeof(VC7_BLIT_VERTEX);
    draw.Attrs[1].Format                    = VC7_VFMT_R32G32_FLOAT;
    draw.FsBindings.UboGpuVa[0]             = cbVa;
    draw.FsBindings.UboSize[0]              = 16u;
    draw.FsBindings.Textures[0].StateGpuVa  = texStateVa;
    draw.FsBindings.Textures[0].Width       = srcFullW;
    draw.FsBindings.Textures[0].Height      = srcFullH;
    draw.FsBindings.Textures[0].Depth       = 1u;
    draw.FsBindings.Textures[0].MipLevels   = 1u;
    draw.FsBindings.Samplers[0].StateGpuVa  = (UINT32)(Dev->DummyBo.GpuVa + VC7_DUMMY_SAMP_POINT_OFF);
    draw.Topology                           = VC7_PRIM_TRIANGLE_STRIP;
    draw.IndexOrVertexCount                 = 4u;
    draw.InstanceCount                      = 1u;

    UINT32 emittedRects = 0u;
    UINT32 maxX = (srcFullW < dstFullW) ? srcFullW : dstFullW;
    UINT32 maxY = (srcFullH < dstFullH) ? srcFullH : dstFullH;
    for (UINT32 k = 0u; k < RectCount; ++k) {
        UINT32 rx0 = (Rects[k].left   > 0) ? (UINT32)Rects[k].left   : 0u;
        UINT32 ry0 = (Rects[k].top    > 0) ? (UINT32)Rects[k].top    : 0u;
        UINT32 rx1 = (Rects[k].right  > 0) ? (UINT32)Rects[k].right  : 0u;
        UINT32 ry1 = (Rects[k].bottom > 0) ? (UINT32)Rects[k].bottom : 0u;
        if (rx1 > maxX) rx1 = maxX;
        if (ry1 > maxY) ry1 = maxY;
        if (rx0 >= rx1 || ry0 >= ry1) {
            continue;
        }

        UINT32 vbVa = 0u;
        VC7_BLIT_VERTEX *verts = (VC7_BLIT_VERTEX *)Vc7V3dArenaAlloc(
            &slot->Arena, 4u * sizeof(VC7_BLIT_VERTEX), 64u, &vbVa);
        if (!verts) {
            return E_OUTOFMEMORY;
        }
        FLOAT nx0 = (2.0f * (FLOAT)rx0 / (FLOAT)dstFullW) - 1.0f;
        FLOAT nx1 = (2.0f * (FLOAT)rx1 / (FLOAT)dstFullW) - 1.0f;
        FLOAT ny0 = 1.0f - (2.0f * (FLOAT)ry0 / (FLOAT)dstFullH);
        FLOAT ny1 = 1.0f - (2.0f * (FLOAT)ry1 / (FLOAT)dstFullH);
        FLOAT u0  = (FLOAT)rx0 / (FLOAT)srcFullW;
        FLOAT u1  = (FLOAT)rx1 / (FLOAT)srcFullW;
        FLOAT v0  = (FLOAT)ry0 / (FLOAT)srcFullH;
        FLOAT v1  = (FLOAT)ry1 / (FLOAT)srcFullH;

        verts[0] = { nx0, ny0, 0.0f, u0, v0 };
        verts[1] = { nx1, ny0, 0.0f, u1, v0 };
        verts[2] = { nx0, ny1, 0.0f, u0, v1 };
        verts[3] = { nx1, ny1, 0.0f, u1, v1 };

        draw.Attrs[0].BufferGpuVa = vbVa;
        draw.Attrs[1].BufferGpuVa = vbVa;
        draw.Scissor.Left         = rx0;
        draw.Scissor.Top          = ry0;
        draw.Scissor.Right        = rx1;
        draw.Scissor.Bottom       = ry1;
        if (!Vc7V3dPassEmitDraw(&pass, &draw)) {
            return E_FAIL;
        }
        emittedRects++;
    }

    if (emittedRects == 0u) {
        return S_OK;
    }

    UINT32 reqQts = Vc7V3dPassRequiredQtsBytes(&pass);
    if (Dev->QtsBo.hAllocation == 0 || Dev->QtsBo.SizeBytes < (UINT64)reqQts) {
        return E_OUTOFMEMORY;
    }

    VC7_CMD_PACKET pkt;
    if (!Vc7V3dPassEndEx(
            &pass,
            (UINT32)Dev->QmaBo.GpuVa,
            (UINT32)Dev->QmaBo.SizeBytes,
            (UINT32)Dev->QtsBo.GpuVa,
            reqQts,
            (DstRes->Bo.Tier == Vc7TierCachedReadback),
            &pkt)) {
        return E_FAIL;
    }

    ClampPacketTargetBytes(DstRes, dstMip, &pkt);

    HRESULT hr = Vc7UmdAppendPacket(Dev, &pkt);
    if (SUCCEEDED(hr)) {
        UINT64 pf = Dev->NextFenceValue + 1ull;
        DstRes->LastWriteFence = pf;
        SrcRes->LastReadFence  = pf;
        if (DstRes->IsLinear) {
            DstRes->ShadowUifDirty = TRUE;
            Dev->DirtyFlags       |= VC7_DIRTY_SRV;
        }
        if (DstRes->InternalFormat == VC7_FMT_D24_UNORM_S8_UINT || DstRes->HasSeparateStencil) {
            DstRes->StencilNonZero = TRUE;
        }
    }
    return hr;
}

/* =========================================================================
 * D3D11 Draw & Compute Dispatch DDIs
 * ========================================================================= */

extern "C" VOID APIENTRY Vc7Draw(
    D3D10DDI_HDEVICE hDevice, UINT VertexCount, UINT StartVertexLocation)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    EmitDrawCommon(dev, FALSE, VertexCount, StartVertexLocation, 0, 1u, 0u);
}

extern "C" VOID APIENTRY Vc7DrawIndexed(
    D3D10DDI_HDEVICE hDevice, UINT IndexCount, UINT StartIndexLocation, INT BaseVertexLocation)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    EmitDrawCommon(dev, TRUE, IndexCount, StartIndexLocation, BaseVertexLocation, 1u, 0u);
}

extern "C" VOID APIENTRY Vc7DrawInstanced(
    D3D10DDI_HDEVICE hDevice, UINT VertexCountPerInstance, UINT InstanceCount,
    UINT StartVertexLocation, UINT StartInstanceLocation)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    EmitDrawCommon(dev, FALSE, VertexCountPerInstance, StartVertexLocation, 0,
                   InstanceCount, StartInstanceLocation);
}

extern "C" VOID APIENTRY Vc7DrawIndexedInstanced(
    D3D10DDI_HDEVICE hDevice, UINT IndexCountPerInstance, UINT InstanceCount,
    UINT StartIndexLocation, INT BaseVertexLocation, UINT StartInstanceLocation)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    EmitDrawCommon(dev, TRUE, IndexCountPerInstance, StartIndexLocation,
                   BaseVertexLocation, InstanceCount, StartInstanceLocation);
}

extern "C" VOID APIENTRY Vc7DrawAuto(D3D10DDI_HDEVICE hDevice)
{
    (void)hDevice; /* Stream Output is unsupported at FL 9_3 */
}

extern "C" VOID APIENTRY Vc7Dispatch(
    D3D10DDI_HDEVICE hDevice, UINT ThreadGroupCountX, UINT ThreadGroupCountY, UINT ThreadGroupCountZ)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC || !dev->RingInitialized) {
        return;
    }
    if (ThreadGroupCountX == 0u || ThreadGroupCountY == 0u || ThreadGroupCountZ == 0u ||
        IsPredicatedOut(dev)) {
        return;
    }
    VC7_UMD_SHADER *cs = dev->State.Cs;
    if (!cs || !cs->Valid || !cs->CompiledCompute || !cs->CompiledCompute->Uploaded) {
        return;
    }
    if (dev->DirtyUifShadowHead != NULL) {
        Vc7UmdFlushDirtyUifShadows(dev);
    }

    const VC7_PROG_CACHE_ENTRY *csProg = cs->CompiledCompute;
    if (cs->UsesTypedUavImages) {
        VC7_CS_COMPILE_KEY csKey;
        memset(&csKey, 0, sizeof(csKey));
        for (UINT32 i = 0u; i < VC7_UMD_MAX_UAV_SLOTS; ++i) {
            VC7_UMD_UAV *uav = dev->State.CsUavs[i];
            if (uav && uav->Magic == VC7_UMD_UAV_MAGIC) {
                csKey.ImageFormats[i] = (uint8_t)uav->InternalFormat;
            }
        }
        if (cs->LastCompiledCompute != NULL &&
            memcmp(&cs->LastCsKey, &csKey, sizeof(csKey)) == 0) {
            csProg = cs->LastCompiledCompute;
            if (dev->TraceEnabled) {
                Vc7UmdTraceIncShaderCacheHit(dev);
            }
        } else {
            char errBuf[256] = { 0 };
            csProg = Vc7UmdShaderCacheGetOrCompileComputeEx(
                dev,
                cs->StageKeyValid ? &cs->StageKey : NULL,
                cs->DxbcBytes, cs->DxbcSize,
                cs->SpirvWords, cs->SpirvWordCount,
                &csKey, errBuf, sizeof(errBuf));
            if (!csProg || !csProg->Uploaded) {
                return;
            }
            cs->LastCsKey           = csKey;
            cs->LastCompiledCompute = csProg;
        }
    } else if (dev->TraceEnabled) {
        Vc7UmdTraceIncShaderCacheHit(dev);
    }

    (void)Vc7UmdEndPass(dev);
    CheckAndResolveStageSrvHazards(dev, &dev->State.CsStage);
    for (UINT32 i = 0u; i < VC7_UMD_MAX_UAV_SLOTS; ++i) {
        VC7_UMD_UAV *uav = dev->State.CsUavs[i];
        if (uav && uav->Magic == VC7_UMD_UAV_MAGIC && uav->Resource) {
            Vc7UmdMaterializePendingClear(dev, uav->Resource);
        }
    }

    if (FAILED(Vc7UmdEnsurePacketHeadroom(dev, 1u))) {
        return;
    }
    VC7_RING_SLOT *slot = &dev->Ring[dev->CurRingSlot];
    if (slot->Arena.Capacity - slot->Arena.Offset < 64u * 1024u) {
        if (FAILED(Vc7UmdFlushAndGrowArena(dev, 64u * 1024u))) {
            return;
        }
        slot = &dev->Ring[dev->CurRingSlot];
    }

    VC7_RESOURCE_BINDINGS bindings;
    const VC7_QPU_BINARY *csBin = &csProg->Compute.Cs;
    if (!BuildStageResourceBindings(dev, &slot->Arena, &dev->State.CsStage, dev->State.CsUavs, csBin, NULL, &bindings)) {
        if (FAILED(Vc7UmdFlushAndGrowArena(dev, 64u * 1024u))) {
            return;
        }
        slot = &dev->Ring[dev->CurRingSlot];
        if (!BuildStageResourceBindings(dev, &slot->Arena, &dev->State.CsStage, dev->State.CsUavs, csBin, NULL, &bindings)) {
            return;
        }
    }

    UINT32 outGpuVa  = 0u;
    UINT32 outBytes  = 0u;
    BOOL outIsCached = FALSE;
    VC7_UMD_UAV *linearTexUavs[VC7_UMD_MAX_UAV_SLOTS];
    UINT32 linearTexUavCount = 0u;
    for (UINT32 i = 0u; i < VC7_UMD_MAX_UAV_SLOTS; ++i) {
        VC7_UMD_UAV *uav = dev->State.CsUavs[i];
        if (uav && uav->Magic == VC7_UMD_UAV_MAGIC && uav->Resource) {
            VC7_UMD_RESOURCE *ures = uav->Resource;
            ures->GpuModifiedUif = TRUE;
            if (ures->UifShadow || ures->InDirtyUifShadowList) {
                Vc7UmdDropUifShadow(dev, ures, FALSE);
            }
            BOOL isTexUav = (uav->Dimension != D3D10DDIRESOURCE_BUFFER &&
                             uav->Dimension != D3D11DDIRESOURCE_BUFFEREX);
            if (ures->Bo.Tier == Vc7TierCachedReadback) {
                if (ures->CpuCacheDirty && SUCCEEDED(Vc7UmdMaintainStagingCache(dev, ures))) {
                    ures->CpuCacheDirty    = FALSE;
                    ures->DirtySubresource = 0xFFFFFFFFu;
                }
                ures->GpuWroteNeedsCacheInval = TRUE;
            }
            if (isTexUav && ures->IsLinear && ures->ShadowUifValid) {
                if (outGpuVa == 0u) {
                    outGpuVa    = (UINT32)ures->ShadowUifBo.GpuVa;
                    outBytes    = (UINT32)ures->ShadowUifBo.SizeBytes;
                    outIsCached = FALSE;
                }
                linearTexUavs[linearTexUavCount++] = uav;
            } else {
                if (outGpuVa == 0u) {
                    if (!ures->IsLinear) {
                        outGpuVa = (UINT32)ures->Bo.GpuVa;
                        outBytes = (UINT32)ures->Bo.SizeBytes;
                    } else {
                        outGpuVa = (UINT32)(ures->ActiveGpuVa + uav->ByteOffset);
                        outBytes = uav->ByteSize;
                    }
                    outIsCached = (ures->Bo.Tier == Vc7TierCachedReadback && ures->CpuCacheDirty);
                }
                if (ures->IsLinear) {
                    ures->ShadowUifDirty = TRUE;
                    dev->DirtyFlags     |= VC7_DIRTY_SRV;
                }
            }
        }
    }

    VC7_CMD_PACKET pkt;
    if (Vc7V3dBuildCsdDispatch(
            &slot->Arena,
            &csProg->Compute,
            csProg->CsCodeGpuVa,
            &bindings,
            ThreadGroupCountX, ThreadGroupCountY, ThreadGroupCountZ,
            outGpuVa, outBytes, outIsCached ? true : false,
            &pkt)) {
        if (SUCCEEDED(Vc7UmdAppendPacket(dev, &pkt))) {
            if (dev->TraceEnabled) {
                Vc7UmdTraceRecordDraw(dev, FALSE);
            }
            for (UINT32 li = 0u; li < linearTexUavCount; ++li) {
                VC7_UMD_UAV *lu = linearTexUavs[li];
                (void)SyncLinearRgbFromShadowUif(
                    dev, lu->Resource, lu->MipSlice, lu->FirstArraySlice, lu->ArraySize);
            }
        }
    }
}

/* =========================================================================
 * ClearRenderTargetView / ClearDepthStencilView / ClearView DDIs
 * ========================================================================= */

extern "C" VOID APIENTRY Vc7ClearRenderTargetView(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRENDERTARGETVIEW hView, FLOAT ColorRGBA[4])
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_RTV *rtv    = (VC7_UMD_RTV *)hView.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC || !rtv ||
        rtv->Magic != VC7_UMD_RTV_MAGIC || !rtv->Resource || !ColorRGBA) {
        return;
    }

    VC7_UMD_RESOURCE *res = rtv->Resource;
    (void)Vc7UmdEnsureBoResident(dev, &res->Bo);

    /* If an active pass is already open on this exact single-RT, fold clear directly */
    if (dev->ActivePass.Active &&
        dev->ActivePass.RtCount == 1u &&
        dev->ActivePass.RtRes[0] == res &&
        dev->ActivePass.RtMip[0] == rtv->MipSlice &&
        dev->ActivePass.RtLayer[0] == rtv->FirstArraySlice &&
        dev->ActivePass.RingSlot == dev->CurRingSlot &&
        !dev->ActivePass.Builder.HasResolveRt0) {
        if (dev->ActivePass.DrawCount == 0u) {
            dev->ActivePass.Builder.Rt.LoadExisting  = false;
            dev->ActivePass.Builder.Rt.StoreResult   = true;
            PackClearColorForRt(&dev->ActivePass.Builder.Rt, rtv->InternalFormat, ColorRGBA);
            dev->ActivePass.Builder.Rts[0]           = dev->ActivePass.Builder.Rt;
            dev->ActivePass.DiscardedAny             = FALSE;
            res->PendingColorClear                   = FALSE;
            return;
        }
        VC7_RING_SLOT *apSlot = &dev->Ring[dev->CurRingSlot];
        UINT32 apAvail = (apSlot->Arena.Capacity > apSlot->Arena.Offset)
            ? (apSlot->Arena.Capacity - apSlot->Arena.Offset) : 0u;
        if (apAvail >= 16384u &&
            dev->ActivePass.Builder.BclPos + 1024u < dev->ActivePass.Builder.BclCap - 1024u &&
            EmitQuadClearIntoPass(
                dev, &dev->ActivePass.Builder, rtv->Width, rtv->Height,
                rtv->InternalFormat, NULL, TRUE, ColorRGBA, FALSE, 1.0f, FALSE, 0u)) {
            dev->ActivePass.Builder.Rt.StoreResult     = true;
            dev->ActivePass.Builder.Rts[0].StoreResult = true;
            dev->ActivePass.DiscardedAny               = FALSE;
            dev->ActivePass.ScratchDrawValid           = FALSE;
            dev->ActivePass.DrawCount++;
            res->PendingColorClear                     = FALSE;
            res->LastWrittenPassId                     = dev->ActivePass.PassId;
            res->LastWriteFence                        = dev->NextFenceValue + 1ull;
            return;
        }
    }

    /* If an active pass is open on this resource with draws, finish it before clearing */
    Vc7UmdEndPassIfReferencing(dev, res);

    /* Multi-plane YUV (NV12 / P010) planar RTVs address independent Luma (Plane 0) and
     * Chroma (Plane 1) regions of the same resource: emit hardware TLB clear immediately
     * so back-to-back ClearRenderTargetView(rtvY) + ClearRenderTargetView(rtvUV) never collide. */
    if (Vc7UmdIsPlanarYuvFormat(res->DxgiFormat) && dev->RingInitialized) {
        Vc7UmdMaterializePendingClear(dev, res);
        if (res->LinearBoStaleFromUif) {
            (void)Vc7UmdSyncStaleLinearYuvFromUif(dev, res);
        }
        (void)Vc7UmdEndPass(dev);
        UINT32 yuvClearReq = AlignUp32(
            20480u + ((rtv->Width + 31u) / 32u) * ((rtv->Height + 31u) / 32u) * 2u, 4096u);
        if (yuvClearReq < 65536u) {
            yuvClearReq = 65536u;
        }
        if (FAILED(Vc7UmdEnsurePacketHeadroom(dev, 1u))) {
            return;
        }
        VC7_RING_SLOT *slot = &dev->Ring[dev->CurRingSlot];
        if (slot->Arena.Capacity - slot->Arena.Offset < yuvClearReq) {
            (void)Vc7UmdFlushAndGrowArena(dev, yuvClearReq);
            slot = &dev->Ring[dev->CurRingSlot];
        }
        VC7_RT_DESC rt;
        memset(&rt, 0, sizeof(rt));
        rt.GpuVa        = (UINT32)(res->Bo.GpuVa + rtv->SliceOffsetBytes);
        rt.Width        = rtv->Width;
        rt.Height       = rtv->Height;
        rt.Format       = rtv->InternalFormat;
        rt.SampleCount  = 1u;
        rt.Tiling       = VC7_TILING_RASTER;
        rt.StrideBytes  = (rtv->RowPitch > 0u) ? rtv->RowPitch : res->RowPitch;
        rt.LoadExisting = false;
        rt.StoreResult  = true;
        PackClearColorForRt(&rt, rtv->InternalFormat, ColorRGBA);

        VC7_PASS_BUILDER pass;
        if (Vc7V3dPassBeginEx(&pass, &slot->Arena, &rt, NULL, 8192u)) {
            VC7_CMD_PACKET pkt;
            if (Vc7V3dPassEndEx(
                    &pass, 0u, 0u, 0u, 0u,
                    (res->Bo.Tier == Vc7TierCachedReadback),
                    &pkt)) {
                ClampPacketTargetBytes(res, rtv->MipSlice, &pkt);
                if (SUCCEEDED(Vc7UmdAppendPacket(dev, &pkt))) {
                    res->LastWriteFence = dev->NextFenceValue + 1ull;
                    res->ShadowUifDirty = TRUE;
                    dev->DirtyFlags    |= VC7_DIRTY_SRV;
                    return;
                }
            }
        }
    }

    /* If a different subresource of the same resource had a pending clear, materialize it first */
    if (res->PendingColorClear &&
        (res->PendingClearColorMip != rtv->MipSlice ||
         res->PendingClearColorLayer != rtv->FirstArraySlice)) {
        Vc7UmdMaterializePendingClear(dev, res);
    }
    if (res->UifShadow || res->InDirtyUifShadowList) {
        Vc7UmdDropUifShadow(dev, res, FALSE);
    }

    res->PendingColorClear      = TRUE;
    memcpy(res->PendingClearColor, ColorRGBA, 4u * sizeof(FLOAT));
    res->PendingClearColorMip   = rtv->MipSlice;
    res->PendingClearColorLayer = rtv->FirstArraySlice;
    res->PendingClearColorFmt   = rtv->InternalFormat;
    TrackPendingClear(dev, res);
}

extern "C" VOID APIENTRY Vc7ClearDepthStencilView(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HDEPTHSTENCILVIEW hView,
    UINT ClearFlags, FLOAT Depth, UINT8 Stencil)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_DSV *dsv    = (VC7_UMD_DSV *)hView.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC || !dsv ||
        dsv->Magic != VC7_UMD_DSV_MAGIC || !dsv->Resource) {
        return;
    }

    BOOL clearD = ((ClearFlags & D3D10_DDI_CLEAR_DEPTH) != 0u);
    BOOL clearS = ((ClearFlags & D3D10_DDI_CLEAR_STENCIL) != 0u);
    if (!clearD && !clearS) {
        return;
    }

    VC7_UMD_RESOURCE *res = dsv->Resource;
    if (dev->ActivePass.Active && dev->ActivePass.DsRes == res) {
        /* BD-07: Fold mid-pass stencil/depth clears (e.g. Skia GaneshGL / ANGLE dynamic SVG
         * stencil-then-cover) directly into dev->ActivePass instead of flushing RCL per path! */
        if (dev->ActivePass.DsMip == dsv->MipSlice &&
            dev->ActivePass.DsLayer == dsv->FirstArraySlice &&
            dev->ActivePass.RingSlot == dev->CurRingSlot &&
            !dev->ActivePass.DiscardedAny &&
            !dev->ActivePass.Builder.Overflow) {
            VC7_UMD_ACTIVE_PASS *ap = &dev->ActivePass;
            if (!ap->Builder.HasDraws) {
                if (res->HasSeparateStencil) {
                    ap->Builder.Ds.SeparateClearFlags = true;
                    if (clearD) {
                        ap->Builder.Ds.LoadExisting = false;
                        ap->Builder.Ds.ClearDepth   = Depth;
                    }
                    if (clearS) {
                        ap->Builder.Ds.LoadStencilExisting = false;
                        ap->Builder.Ds.ClearStencil        = Stencil;
                        ap->StencilKnownUniform            = TRUE;
                        ap->KnownStencilVal                = Stencil;
                        ap->StencilDirty                   = FALSE;
                        if (Stencil != 0u) {
                            res->StencilNonZero = TRUE;
                        } else if (res->MipLevels <= 1u && res->ArraySize <= 1u) {
                            res->StencilNonZero = FALSE;
                        }
                    }
                    if (res->PendingClearDsMip == dsv->MipSlice &&
                        res->PendingClearDsLayer == dsv->FirstArraySlice) {
                        if (clearD) res->PendingDepthClear = FALSE;
                        if (clearS) res->PendingStencilClear = FALSE;
                        if (!res->PendingColorClear && !res->PendingDepthClear && !res->PendingStencilClear) {
                            UntrackPendingClear(dev, res);
                        }
                    }
                    res->LastWrittenPassId          = ap->PassId;
                    ap->Builder.Ds.StoreResult      = true;
                    return;
                }
                if (clearD && (ap->DsFmt != VC7_FMT_D24_UNORM_S8_UINT || clearS || !res->StencilNonZero)) {
                    ap->Builder.Ds.LoadExisting = false;
                    ap->Builder.Ds.ClearDepth   = Depth;
                    ap->Builder.Ds.ClearStencil = clearS ? Stencil : 0u;
                    ap->StencilKnownUniform     = TRUE;
                    ap->KnownStencilVal         = ap->Builder.Ds.ClearStencil;
                    ap->StencilDirty            = FALSE;
                    if (clearS) {
                        if (Stencil != 0u) {
                            res->StencilNonZero = TRUE;
                        } else if (res->MipLevels <= 1u && res->ArraySize <= 1u) {
                            res->StencilNonZero = FALSE;
                        }
                    }
                    if (res->PendingClearDsMip == dsv->MipSlice &&
                        res->PendingClearDsLayer == dsv->FirstArraySlice) {
                        res->PendingDepthClear   = FALSE;
                        res->PendingStencilClear = FALSE;
                        if (!res->PendingColorClear) {
                            UntrackPendingClear(dev, res);
                        }
                    }
                    res->LastWrittenPassId          = ap->PassId;
                    ap->Builder.Ds.StoreResult      = true;
                    return;
                }
            }

            /* Redundant stencil-only clear when no draw has dirtied stencil since last clear to Stencil */
            if (!clearD && clearS && ap->StencilKnownUniform &&
                !ap->StencilDirty && ap->KnownStencilVal == Stencil) {
                return;
            }

            const D3D10_DDI_RECT *clearRect =
                (!clearD && clearS && ap->StencilKnownUniform &&
                 ap->StencilDirty && ap->KnownStencilVal == Stencil)
                    ? &ap->StencilDirtyRect
                    : NULL;

            VC7_RING_SLOT *slot = &dev->Ring[dev->CurRingSlot];
            UINT32 arenaAvail = (slot->Arena.Capacity > slot->Arena.Offset)
                ? (slot->Arena.Capacity - slot->Arena.Offset) : 0u;
            if (arenaAvail >= 16384u &&
                ap->Builder.BclPos + 1024u < ap->Builder.BclCap - 1024u &&
                EmitQuadClearIntoPass(
                    dev, &ap->Builder, ap->Builder.Rt.Width, ap->Builder.Rt.Height,
                    ap->RtFmt[0], clearRect, FALSE, NULL, clearD, Depth, clearS, Stencil)) {
                if (clearS) {
                    ap->StencilKnownUniform = TRUE;
                    ap->KnownStencilVal     = Stencil;
                    ap->StencilDirty        = FALSE;
                    if (Stencil != 0u) {
                        res->StencilNonZero = TRUE;
                    } else if (res->MipLevels <= 1u && res->ArraySize <= 1u) {
                        res->StencilNonZero = FALSE;
                    }
                }
                if (res->PendingClearDsMip == dsv->MipSlice &&
                    res->PendingClearDsLayer == dsv->FirstArraySlice) {
                    if (clearD) res->PendingDepthClear = FALSE;
                    if (clearS) res->PendingStencilClear = FALSE;
                    if (!res->PendingColorClear && !res->PendingDepthClear && !res->PendingStencilClear) {
                        UntrackPendingClear(dev, res);
                    }
                }
                ap->Builder.Ds.StoreResult = true;
                ap->ScratchDrawValid       = FALSE;
                ap->DrawCount++;
                res->LastWrittenPassId = ap->PassId;
                res->LastWriteFence    = dev->NextFenceValue + 1ull;
                return;
            }
            /* BCL or Arena headroom exhausted mid-pass: end pass and step Arena tier (512 KB -> 24 MB) */
            (void)Vc7UmdEndPass(dev);
            if (slot->Arena.Capacity < VC7_UMD_ARENA_MAX_BYTES) {
                (void)Vc7UmdFlushAndGrowArena(dev, 0u);
            }
        } else {
            (void)Vc7UmdEndPass(dev);
        }
    }
    if ((res->PendingDepthClear || res->PendingStencilClear) &&
        (res->PendingClearDsMip != dsv->MipSlice ||
         res->PendingClearDsLayer != dsv->FirstArraySlice)) {
        Vc7UmdMaterializePendingClear(dev, res);
    }

    if (clearD) {
        res->PendingDepthClear = TRUE;
        res->PendingClearDepth = Depth;
    }
    if (clearS) {
        res->PendingStencilClear = TRUE;
        res->PendingClearStencil = Stencil;
    }
    res->PendingClearDsMip   = dsv->MipSlice;
    res->PendingClearDsLayer = dsv->FirstArraySlice;
    res->PendingClearDsFmt   = dsv->InternalFormat;
    TrackPendingClear(dev, res);
}

extern "C" VOID APIENTRY Vc7ClearView(
    D3D10DDI_HDEVICE hDevice, D3D11DDI_HANDLETYPE ViewType, VOID *pView,
    CONST FLOAT Color[4], _In_reads_opt_(NumRects) CONST D3D10_DDI_RECT *pRects, UINT NumRects)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC || !pView || !Color) {
        return;
    }
    if (ViewType != D3D10DDI_HT_RENDERTARGETVIEW) {
        return;
    }

    VC7_UMD_RTV *rtv = (VC7_UMD_RTV *)pView;
    if (rtv->Magic != VC7_UMD_RTV_MAGIC || !rtv->Resource) {
        return;
    }

    if (NumRects == 0u || pRects == NULL ||
        (NumRects == 1u && pRects[0].left <= 0 && pRects[0].top <= 0 &&
         pRects[0].right >= (LONG)rtv->Width && pRects[0].bottom >= (LONG)rtv->Height)) {
        D3D10DDI_HRENDERTARGETVIEW hRtv;
        hRtv.pDrvPrivate = pView;
        FLOAT colCopy[4] = { Color[0], Color[1], Color[2], Color[3] };
        Vc7ClearRenderTargetView(hDevice, hRtv, colCopy);
        return;
    }

    VC7_UMD_RESOURCE *res = rtv->Resource;

    /* Fast path: when rtv is already bound as the sole active render target (even with a DSV
     * bound, since EmitQuadClearIntoPass disables depth/stencil test & write!), merge dirty-rect
     * ClearView quads directly into dev->ActivePass instead of splitting into 3 RCL passes! */
    BOOL boundAsSoleRt = (NumRects <= 64u && dev->State.Rtvs[0] == rtv);
    for (UINT32 s = 1u; boundAsSoleRt && s < VC7_UMD_MAX_RTVS; ++s) {
        if (dev->State.Rtvs[s] != NULL) {
            boundAsSoleRt = FALSE;
        }
    }
    if (boundAsSoleRt) {
        if (res->PendingColorClear &&
            (res->PendingClearColorMip != rtv->MipSlice ||
             res->PendingClearColorLayer != rtv->FirstArraySlice)) {
            Vc7UmdMaterializePendingClear(dev, res);
        }
        if (EnsureActivePassForCurrentTargets(dev) &&
            dev->ActivePass.Builder.BclPos + (NumRects * 128u) < dev->ActivePass.Builder.BclCap - 512u) {
            BOOL allOk = TRUE;
            for (UINT i = 0u; i < NumRects; ++i) {
                if (!EmitQuadClearIntoPass(
                        dev, &dev->ActivePass.Builder, rtv->Width, rtv->Height,
                        rtv->InternalFormat, &pRects[i], TRUE, Color, FALSE, 1.0f, FALSE, 0u)) {
                    allOk = FALSE;
                    break;
                }
            }
            if (allOk) {
                dev->ActivePass.ScratchDrawValid           = FALSE;
                dev->ActivePass.Builder.Rt.StoreResult     = true;
                dev->ActivePass.Builder.Rts[0].StoreResult = true;
                dev->ActivePass.DiscardedAny               = FALSE;
                dev->ActivePass.DrawCount += NumRects;
                res->LastWrittenPassId     = dev->ActivePass.PassId;
                res->LastWriteFence        = dev->NextFenceValue + 1ull;
                if (res->IsLinear) {
                    res->ShadowUifDirty = TRUE;
                    dev->DirtyFlags    |= VC7_DIRTY_SRV;
                }
                return;
            }
        }
    }

    /* Standalone fallback pass(es) when rtv is not the sole bound OM render target (chunked 64 rects/pass) */
    if (dev->DirtyUifShadowHead != NULL) {
        Vc7UmdFlushDirtyUifShadows(dev);
    }
    res->GpuModifiedUif = TRUE;
    if (res->UifShadow || res->InDirtyUifShadowList) {
        Vc7UmdDropUifShadow(dev, res, FALSE);
    }
    Vc7UmdMaterializePendingClear(dev, res);
    (void)Vc7UmdEndPass(dev);

    VC7_RT_DESC rt;
    memset(&rt, 0, sizeof(rt));
    rt.GpuVa        = (UINT32)(res->Bo.GpuVa + rtv->SliceOffsetBytes);
    rt.Width        = rtv->Width;
    rt.Height       = rtv->Height;
    rt.Format       = rtv->InternalFormat;
    rt.SampleCount  = res->SampleCount;
    rt.LoadExisting = true;
    rt.StoreResult  = true;
    if (res->IsLinear) {
        UINT32 rp = Vc7UmdIsPlanarYuvFormat(res->DxgiFormat) ? rtv->RowPitch : 0u;
        if (rp == 0u) {
            ComputeLinearSubInfoLocal(res, rtv->MipSlice, rtv->FirstArraySlice, NULL, &rp, NULL);
        }
        rt.Tiling      = VC7_TILING_RASTER;
        rt.StrideBytes = rp;
    } else {
        rt.Tiling                = res->Layout.Slices[rtv->MipSlice].Tiling;
        rt.StrideBytes           = res->Layout.Slices[rtv->MipSlice].Stride;
        rt.PaddedHeightUifBlocks = res->Layout.Slices[rtv->MipSlice].PaddedHeightUifBlocks;
    }

    if (!EnsureQtsCapacity(dev, EstimateQtsBytes(rt.Width, rt.Height, 1u, rt.SampleCount))) {
        return;
    }

    for (UINT base = 0u; base < NumRects; base += 64u) {
        UINT batchCount = ((NumRects - base) > 64u) ? 64u : (NumRects - base);
        if (FAILED(Vc7UmdEnsurePacketHeadroom(dev, 1u))) {
            return;
        }
        VC7_RING_SLOT *slot = &dev->Ring[dev->CurRingSlot];
        if (slot->Arena.Capacity - slot->Arena.Offset < 256u * 1024u) {
            if (FAILED(Vc7UmdFlushAndGrowArena(dev, 256u * 1024u))) return;
            slot = &dev->Ring[dev->CurRingSlot];
        }

        VC7_PASS_BUILDER pass;
        if (!Vc7V3dPassBeginEx(&pass, &slot->Arena, &rt, NULL, 32768u)) {
            return;
        }
        for (UINT i = 0u; i < batchCount; ++i) {
            (void)EmitQuadClearIntoPass(
                dev, &pass, rt.Width, rt.Height, rtv->InternalFormat, &pRects[base + i],
                TRUE, Color, FALSE, 1.0f, FALSE, 0u);
        }

        UINT32 reqQts = Vc7V3dPassRequiredQtsBytes(&pass);
        VC7_CMD_PACKET pkt;
        if (dev->QtsBo.hAllocation != 0 && dev->QtsBo.SizeBytes >= (UINT64)reqQts &&
            Vc7V3dPassEndEx(&pass, (UINT32)dev->QmaBo.GpuVa, (UINT32)dev->QmaBo.SizeBytes,
                            (UINT32)dev->QtsBo.GpuVa, reqQts,
                            (res->Bo.Tier == Vc7TierCachedReadback), &pkt)) {
            ClampPacketTargetBytes(res, rtv->MipSlice, &pkt);
            if (SUCCEEDED(Vc7UmdAppendPacket(dev, &pkt))) {
                res->LastWriteFence = dev->NextFenceValue + 1ull;
                if (res->IsLinear) {
                    res->ShadowUifDirty = TRUE;
                    dev->DirtyFlags    |= VC7_DIRTY_SRV;
                }
            }
        }
    }
}

static void ClearUavCommon(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_UAV *Uav,
    BOOL IsFloat,
    const UINT UintVals[4],
    const FLOAT FloatVals[4])
{
    if (!Dev || Dev->Magic != VC7_UMD_DEVICE_MAGIC || !Dev->RingInitialized ||
        !Uav || Uav->Magic != VC7_UMD_UAV_MAGIC || !Uav->Resource) {
        return;
    }

    VC7_UMD_RESOURCE *res = Uav->Resource;
    if (Dev->DirtyUifShadowHead != NULL) {
        Vc7UmdFlushDirtyUifShadows(Dev);
    }
    res->GpuModifiedUif = TRUE;
    if (res->UifShadow) {
        Vc7UmdDropUifShadow(Dev, res, FALSE);
    }
    Vc7UmdMaterializePendingClear(Dev, res);
    Vc7UmdEndPassIfReferencing(Dev, res);

    BOOL isBuf = (Uav->Dimension == D3D10DDIRESOURCE_BUFFER ||
                  Uav->Dimension == D3D11DDIRESOURCE_BUFFEREX ||
                  res->Dimension == D3D10DDIRESOURCE_BUFFER ||
                  res->Dimension == D3D11DDIRESOURCE_BUFFEREX);
    if (isBuf) {
        if (Uav->ByteSize == 0u || (UINT64)Uav->ByteOffset >= res->SizeBytes) {
            return;
        }
        UINT64 syncFence = (res->LastWriteFence > res->LastReadFence)
            ? res->LastWriteFence : res->LastReadFence;
        if (syncFence > 0ull) {
            (void)Vc7UmdWaitFenceValue(Dev, syncFence);
        }
        if (res->ArenaRenamed) {
            (void)Vc7UmdPromoteArenaRenamedToBo(Dev, res);
        }
        BOOL wasLocked = res->Bo.Locked;
        if (FAILED(LockBoLocal(Dev, &res->Bo))) {
            return;
        }

        UINT64 maxBytes = res->SizeBytes - (UINT64)Uav->ByteOffset;
        SIZE_T clearBytes = ((UINT64)Uav->ByteSize <= maxBytes) ? (SIZE_T)Uav->ByteSize : (SIZE_T)maxBytes;
        UINT8 *dst = (UINT8 *)res->Bo.CpuPtr + Uav->ByteOffset;

        UINT8 pat[16];
        memset(pat, 0, sizeof(pat));
        SIZE_T patBytes = 4u;

        if ((Uav->BufferFlags & D3D11_DDI_BUFFER_UAV_FLAG_RAW) != 0u || res->ByteStride > 0u) {
            UINT32 w0 = 0u;
            if (IsFloat) {
                memcpy(&w0, &FloatVals[0], 4u);
            } else {
                w0 = UintVals[0];
            }
            memcpy(pat, &w0, 4u);
            patBytes = 4u;
        } else {
            VC7_PIXEL_FORMAT vfmt = Vc7UmdDxgiToPixelFormat(
                Uav->ViewFormat, D3D10_DDI_BIND_SHADER_RESOURCE, NULL);
            patBytes = PixelFormatCpp(vfmt);
            if (patBytes == 0u || patBytes > 16u) {
                patBytes = 4u;
            }
            if (!IsFloat) {
                if (patBytes == 1u) {
                    pat[0] = (UINT8)(UintVals[0] & 0xFFu);
                } else if (patBytes == 2u) {
                    UINT16 v0 = (UINT16)(UintVals[0] & 0xFFFFu);
                    if (vfmt == VC7_FMT_R8G8_UINT || vfmt == VC7_FMT_R8G8_SINT ||
                        vfmt == VC7_FMT_R8G8_UNORM || vfmt == VC7_FMT_R8G8_SNORM) {
                        v0 = (UINT16)((UintVals[0] & 0xFFu) | ((UintVals[1] & 0xFFu) << 8));
                    }
                    memcpy(pat, &v0, 2u);
                } else if (patBytes == 4u) {
                    UINT32 w0 = UintVals[0];
                    if (vfmt == VC7_FMT_R8G8B8A8_UINT || vfmt == VC7_FMT_R8G8B8A8_SINT ||
                        vfmt == VC7_FMT_R8G8B8A8_UNORM || vfmt == VC7_FMT_R8G8B8A8_SNORM) {
                        w0 = (UintVals[0] & 0xFFu) | ((UintVals[1] & 0xFFu) << 8) |
                             ((UintVals[2] & 0xFFu) << 16) | ((UintVals[3] & 0xFFu) << 24);
                    } else if (vfmt == VC7_FMT_B8G8R8A8_UNORM || vfmt == VC7_FMT_B8G8R8X8_UNORM) {
                        w0 = (UintVals[2] & 0xFFu) | ((UintVals[1] & 0xFFu) << 8) |
                             ((UintVals[0] & 0xFFu) << 16) | ((UintVals[3] & 0xFFu) << 24);
                    } else if (vfmt == VC7_FMT_R16G16_UINT || vfmt == VC7_FMT_R16G16_SINT ||
                               vfmt == VC7_FMT_R16G16_UNORM || vfmt == VC7_FMT_R16G16_SNORM ||
                               vfmt == VC7_FMT_R16G16_FLOAT) {
                        w0 = (UintVals[0] & 0xFFFFu) | ((UintVals[1] & 0xFFFFu) << 16);
                    } else if (vfmt == VC7_FMT_R10G10B10A2_UINT || vfmt == VC7_FMT_R10G10B10A2_UNORM) {
                        w0 = (UintVals[0] & 0x3FFu) | ((UintVals[1] & 0x3FFu) << 10) |
                             ((UintVals[2] & 0x3FFu) << 20) | ((UintVals[3] & 0x3u) << 30);
                    }
                    memcpy(pat, &w0, 4u);
                } else if (patBytes == 8u) {
                    if (vfmt == VC7_FMT_R32G32_UINT || vfmt == VC7_FMT_R32G32_SINT ||
                        vfmt == VC7_FMT_R32G32_FLOAT) {
                        memcpy(pat + 0, &UintVals[0], 4u);
                        memcpy(pat + 4, &UintVals[1], 4u);
                    } else {
                        UINT32 lo = (UintVals[0] & 0xFFFFu) | ((UintVals[1] & 0xFFFFu) << 16);
                        UINT32 hi = (UintVals[2] & 0xFFFFu) | ((UintVals[3] & 0xFFFFu) << 16);
                        memcpy(pat + 0, &lo, 4u);
                        memcpy(pat + 4, &hi, 4u);
                    }
                } else {
                    memcpy(pat, UintVals, 16u);
                }
            } else {
                VC7_RT_DESC tmpRt;
                memset(&tmpRt, 0, sizeof(tmpRt));
                PackClearColorForRt(&tmpRt, vfmt, FloatVals);
                if (tmpRt.UseRawClearWords) {
                    memcpy(pat, tmpRt.ClearColorWords, 16u);
                } else {
                    memcpy(pat, &tmpRt.ClearColorRgba, 4u);
                }
            }
        }

        if (patBytes == 1u) {
            memset(dst, pat[0], clearBytes);
        } else {
            SIZE_T off = 0u;
            while (off + patBytes <= clearBytes) {
                memcpy(dst + off, pat, patBytes);
                off += patBytes;
            }
        }
        if (res->CbShadow) {
            HeapFree(GetProcessHeap(), 0, res->CbShadow);
            res->CbShadow           = NULL;
            res->CbShadowValidBytes = 0u;
        }
        DrawWcBarrier();
        if (!wasLocked && !res->KeepBoLocked && res->MapRefCount == 0u) {
            UnlockBoLocal(Dev, &res->Bo);
        }
        if (res->IsLinear) {
            res->ShadowUifDirty = TRUE;
            Dev->DirtyFlags    |= VC7_DIRTY_SRV;
        }
        return;
    }

    /* 2D / Array / 3D Texture UAV: clear target mip/slice(s) via hardware TBDR clear pass */
    VC7_PIXEL_FORMAT fmt = Vc7UmdDxgiToPixelFormat(
        Uav->ViewFormat, D3D10_DDI_BIND_RENDER_TARGET, NULL);
    if (fmt == VC7_FMT_UNKNOWN) {
        fmt = res->InternalFormat;
    }
    UINT32 mip = (Uav->MipSlice < res->MipLevels) ? Uav->MipSlice : 0u;
    UINT32 w   = MinifyDim(res->Width, mip);
    UINT32 h   = MinifyDim(res->Height, mip);
    UINT32 maxLayers = (res->Dimension == D3D10DDIRESOURCE_TEXTURE3D)
        ? MinifyDim(res->Depth, mip) : res->ArraySize;
    UINT32 firstLayer = (Uav->FirstArraySlice < maxLayers) ? Uav->FirstArraySlice : 0u;
    UINT32 layerCount = (Uav->ArraySize > 0u && firstLayer + Uav->ArraySize <= maxLayers)
        ? Uav->ArraySize : (maxLayers - firstLayer);

    UINT32 uavMinTile = (res->SampleCount >= 4u) ? 16u : 32u;
    UINT32 uavClearReq = AlignUp32(
        20480u + ((w + uavMinTile - 1u) / uavMinTile) * ((h + uavMinTile - 1u) / uavMinTile) * 2u,
        4096u);
    if (uavClearReq < 65536u) {
        uavClearReq = 65536u;
    }

    for (UINT32 li = 0u; li < layerCount; ++li) {
        UINT32 layer = firstLayer + li;
        if (FAILED(Vc7UmdEnsurePacketHeadroom(Dev, 1u))) {
            return;
        }
        VC7_RING_SLOT *slot = &Dev->Ring[Dev->CurRingSlot];
        if (slot->Arena.Capacity - slot->Arena.Offset < uavClearReq) {
            if (FAILED(Vc7UmdFlushAndGrowArena(Dev, uavClearReq))) {
                return;
            }
            slot = &Dev->Ring[Dev->CurRingSlot];
        }

        VC7_RT_DESC rt;
        memset(&rt, 0, sizeof(rt));
        rt.Width        = w;
        rt.Height       = h;
        rt.Format       = fmt;
        rt.SampleCount  = res->SampleCount;
        rt.LoadExisting = false;
        rt.StoreResult  = true;
        if (res->IsLinear) {
            UINT64 off = 0ull;
            UINT32 rp  = 0u;
            ComputeLinearSubInfoLocal(res, mip, layer, &off, &rp, NULL);
            rt.GpuVa       = (UINT32)(res->Bo.GpuVa + off);
            rt.Tiling      = VC7_TILING_RASTER;
            rt.StrideBytes = rp;
        } else {
            UINT32 layerStride = res->Layout.Is3D
                ? res->Layout.Slices[mip].SizeBytes
                : res->Layout.LayerStrideBytes;
            UINT32 off = res->Layout.Slices[mip].Offset + layer * layerStride;
            rt.GpuVa                 = (UINT32)(res->Bo.GpuVa + off);
            rt.Tiling                = res->Layout.Slices[mip].Tiling;
            rt.StrideBytes           = res->Layout.Slices[mip].Stride;
            rt.PaddedHeightUifBlocks = res->Layout.Slices[mip].PaddedHeightUifBlocks;
        }

        if (IsFloat) {
            PackClearColorForRt(&rt, fmt, FloatVals);
        } else {
            FLOAT asFloat[4] = {
                (FLOAT)UintVals[0], (FLOAT)UintVals[1],
                (FLOAT)UintVals[2], (FLOAT)UintVals[3]
            };
            if (fmt == VC7_FMT_R32_UINT || fmt == VC7_FMT_R32_SINT || fmt == VC7_FMT_R32_FLOAT) {
                rt.ClearColorWords[0] = UintVals[0];
                rt.UseRawClearWords   = true;
            } else if (fmt == VC7_FMT_R32G32_UINT || fmt == VC7_FMT_R32G32_SINT || fmt == VC7_FMT_R32G32_FLOAT) {
                rt.ClearColorWords[0] = UintVals[0];
                rt.ClearColorWords[1] = UintVals[1];
                rt.UseRawClearWords   = true;
            } else if (fmt == VC7_FMT_R32G32B32A32_UINT || fmt == VC7_FMT_R32G32B32A32_SINT ||
                       fmt == VC7_FMT_R32G32B32A32_FLOAT) {
                memcpy(rt.ClearColorWords, UintVals, 16u);
                rt.UseRawClearWords = true;
            } else {
                PackClearColorForRt(&rt, fmt, asFloat);
            }
        }

        VC7_PASS_BUILDER pass;
        if (Vc7V3dPassBeginEx(&pass, &slot->Arena, &rt, NULL, 8192u)) {
            VC7_CMD_PACKET pkt;
            if (Vc7V3dPassEndEx(&pass, 0u, 0u, 0u, 0u,
                                (res->Bo.Tier == Vc7TierCachedReadback), &pkt)) {
                ClampPacketTargetBytes(res, mip, &pkt);
                if (SUCCEEDED(Vc7UmdAppendPacket(Dev, &pkt))) {
                    res->LastWriteFence = Dev->NextFenceValue + 1ull;
                    if (res->IsLinear) {
                        res->ShadowUifDirty = TRUE;
                        Dev->DirtyFlags    |= VC7_DIRTY_SRV;
                    }
                }
            }
        }
    }
}

extern "C" VOID APIENTRY Vc7ClearUnorderedAccessViewUint(
    D3D10DDI_HDEVICE hDevice, D3D11DDI_HUNORDEREDACCESSVIEW hView, CONST UINT Values[4])
{
    if (!Values) return;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_UAV *uav    = (VC7_UMD_UAV *)hView.pDrvPrivate;
    ClearUavCommon(dev, uav, FALSE, Values, NULL);
}

extern "C" VOID APIENTRY Vc7ClearUnorderedAccessViewFloat(
    D3D10DDI_HDEVICE hDevice, D3D11DDI_HUNORDEREDACCESSVIEW hView, CONST FLOAT Values[4])
{
    if (!Values) return;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_UAV *uav    = (VC7_UMD_UAV *)hView.pDrvPrivate;
    ClearUavCommon(dev, uav, TRUE, NULL, Values);
}

extern "C" VOID APIENTRY Vc7Discard(
    D3D10DDI_HDEVICE hDevice, D3D11DDI_HANDLETYPE HandleType, VOID *hResourceOrView,
    _In_reads_opt_(NumRects) CONST D3D10_DDI_RECT *pRects, UINT NumRects)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC || !hResourceOrView) {
        return;
    }

    auto IsFullRectDiscard = [&](UINT32 w, UINT32 h) -> BOOL {
        if (NumRects == 0u || pRects == NULL) {
            return TRUE;
        }
        if (NumRects == 1u &&
            pRects[0].left <= 0 && pRects[0].top <= 0 &&
            pRects[0].right >= (LONG)w && pRects[0].bottom >= (LONG)h) {
            return TRUE;
        }
        return FALSE;
    };

    if (HandleType == D3D10DDI_HT_RENDERTARGETVIEW) {
        VC7_UMD_RTV *rtv = (VC7_UMD_RTV *)hResourceOrView;
        if (rtv->Magic != VC7_UMD_RTV_MAGIC || !rtv->Resource) {
            return;
        }
        if (!IsFullRectDiscard(rtv->Width, rtv->Height)) {
            return;
        }
        VC7_UMD_RESOURCE *res = rtv->Resource;
        if (dev->ActivePass.Active &&
            dev->ActivePass.RtCount == 1u &&
            dev->ActivePass.RtRes[0] == res &&
            dev->ActivePass.RtMip[0] == rtv->MipSlice &&
            dev->ActivePass.RtLayer[0] == rtv->FirstArraySlice) {
            if (dev->ActivePass.DrawCount == 0u && !dev->ActivePass.Builder.HasResolveRt0) {
                dev->ActivePass.Builder.Rt.LoadExisting     = false;
                dev->ActivePass.Builder.Rts[0].LoadExisting = false;
            } else {
                dev->ActivePass.Builder.Rt.StoreResult     = false;
                dev->ActivePass.Builder.Rts[0].StoreResult = false;
                dev->ActivePass.DiscardedAny               = TRUE;
            }
        }
    } else if (HandleType == D3D10DDI_HT_DEPTHSTENCILVIEW) {
        VC7_UMD_DSV *dsv = (VC7_UMD_DSV *)hResourceOrView;
        if (dsv->Magic != VC7_UMD_DSV_MAGIC || !dsv->Resource) {
            return;
        }
        if (!IsFullRectDiscard(dsv->Width, dsv->Height)) {
            return;
        }
        VC7_UMD_RESOURCE *res = dsv->Resource;
        if (res->MipLevels <= 1u && res->ArraySize <= 1u) {
            res->StencilNonZero = FALSE;
        }
        if (dev->ActivePass.Active &&
            dev->ActivePass.DsRes == res &&
            dev->ActivePass.DsMip == dsv->MipSlice &&
            dev->ActivePass.DsLayer == dsv->FirstArraySlice) {
            dev->ActivePass.StencilKnownUniform = FALSE;
            if (dev->ActivePass.DrawCount == 0u) {
                dev->ActivePass.Builder.Ds.LoadExisting        = false;
                dev->ActivePass.Builder.Ds.LoadStencilExisting = false;
            } else {
                dev->ActivePass.Builder.Ds.StoreResult = false;
            }
        }
    } else if (HandleType == D3D10DDI_HT_RESOURCE) {
        VC7_UMD_RESOURCE *res = (VC7_UMD_RESOURCE *)hResourceOrView;
        if (res->Magic != VC7_UMD_RESOURCE_MAGIC || res->MipLevels > 1u || res->ArraySize > 1u) {
            return;
        }
        if (!IsFullRectDiscard(res->Width, res->Height)) {
            return;
        }
        res->StencilNonZero = FALSE;
        if (dev->ActivePass.Active) {
            if (dev->ActivePass.RtCount == 1u && dev->ActivePass.RtRes[0] == res) {
                if (dev->ActivePass.DrawCount == 0u && !dev->ActivePass.Builder.HasResolveRt0) {
                    dev->ActivePass.Builder.Rt.LoadExisting     = false;
                    dev->ActivePass.Builder.Rts[0].LoadExisting = false;
                } else {
                    dev->ActivePass.Builder.Rt.StoreResult     = false;
                    dev->ActivePass.Builder.Rts[0].StoreResult = false;
                    dev->ActivePass.DiscardedAny               = TRUE;
                }
            }
            if (dev->ActivePass.DsRes == res) {
                if (dev->ActivePass.DrawCount == 0u) {
                    dev->ActivePass.Builder.Ds.LoadExisting        = false;
                    dev->ActivePass.Builder.Ds.LoadStencilExisting = false;
                } else {
                    dev->ActivePass.Builder.Ds.StoreResult = false;
                }
            }
        }
    }
}

/* =========================================================================
 * ResourceCopy / CopyRegion / Resolve / UpdateSubresourceUP / GenMips DDIs
 * ========================================================================= */

static BOOL CopyPlanarYuvRegion(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_RESOURCE *Dst,
    UINT32 DstSubresource,
    UINT32 DstX,
    UINT32 DstY,
    VC7_UMD_RESOURCE *Src,
    UINT32 SrcSubresource,
    const D3D10_DDI_BOX *pSrcBox)
{
    if (!Dev || !Dst || !Src ||
        !Vc7UmdIsPlanarYuvFormat(Src->DxgiFormat) ||
        Src->DxgiFormat != Dst->DxgiFormat) {
        return FALSE;
    }

    UINT32 srcMips  = (Src->MipLevels > 0u) ? Src->MipLevels : 1u;
    UINT32 srcLayer = SrcSubresource / srcMips;
    UINT32 dstMips  = (Dst->MipLevels > 0u) ? Dst->MipLevels : 1u;
    UINT32 dstLayer = DstSubresource / dstMips;

    /* SAND128 -> MPO Swapchain (BD-04 zero-3D-copy TFU) or Linear detile path */
    BOOL topLeftSrcBox = (pSrcBox == NULL ||
                          (pSrcBox->left == 0 && pSrcBox->top == 0 &&
                           (UINT32)pSrcBox->right >= Dst->Width &&
                           (UINT32)pSrcBox->bottom >= Dst->Height));
    if (Src->TilingMode == VC7_TILING_SAND128 && Dst->TilingMode == VC7_TILING_RASTER &&
        topLeftSrcBox && DstX == 0u && DstY == 0u &&
        Dst->Width <= Src->Width && Dst->Height <= Src->Height) {
        if (Dst->SandSwapMetaPage4K != 0u && dstLayer == 0u && Dst->ArraySize == 1u &&
            SUCCEEDED(Vc7UmdCopySandToMpoSwapchain(Dev, Dst, Src, srcLayer))) {
            return TRUE;
        }
        if (Dst->RuntimeSand128Active) {
            Vc7UmdClearSandRuntimeTag(Dev, Dst);
        }
        return SUCCEEDED(Vc7UmdDetileSandToLinear(Dev, Dst, dstLayer, Src, srcLayer));
    }

    if (Src->RuntimeSand128Active) {
        (void)Vc7UmdMaterializeDeferredSandLinear(Dev, Src);
    }
    if (Src->LinearBoStaleFromUif) {
        (void)Vc7UmdSyncStaleLinearYuvFromUif(Dev, Src);
    }
    if (Dst->RuntimeSand128Active) {
        if (pSrcBox != NULL || DstX != 0u || DstY != 0u) {
            (void)Vc7UmdMaterializeDeferredSandLinear(Dev, Dst);
        } else {
            Vc7UmdClearSandRuntimeTag(Dev, Dst);
        }
    }
    if (Dst->LinearBoStaleFromUif) {
        if (pSrcBox != NULL || DstX != 0u || DstY != 0u) {
            (void)Vc7UmdSyncStaleLinearYuvFromUif(Dev, Dst);
        } else {
            Dst->LinearBoStaleFromUif = FALSE;
        }
    }

    Vc7UmdMaterializePendingClear(Dev, Src);
    if (pSrcBox != NULL || DstX != 0u || DstY != 0u) {
        Vc7UmdMaterializePendingClear(Dev, Dst);
    } else {
        Dst->PendingColorClear = FALSE;
        UntrackPendingClear(Dev, Dst);
    }
    (void)Vc7UmdEndPass(Dev);

    UINT32 sx0 = 0u, sy0 = 0u, sx1 = Src->Width, sy1 = Src->Height;
    if (pSrcBox) {
        if (pSrcBox->left < 0 || pSrcBox->top < 0 ||
            pSrcBox->right <= pSrcBox->left || pSrcBox->bottom <= pSrcBox->top) {
            return TRUE;
        }
        sx0 = (UINT32)pSrcBox->left;
        sy0 = (UINT32)pSrcBox->top;
        sx1 = (UINT32)pSrcBox->right;
        sy1 = (UINT32)pSrcBox->bottom;
        if (sx1 > Src->Width)  sx1 = Src->Width;
        if (sy1 > Src->Height) sy1 = Src->Height;
    }
    if (sx0 >= sx1 || sy0 >= sy1 || DstX >= Dst->Width || DstY >= Dst->Height) {
        return TRUE;
    }
    UINT32 copyW = sx1 - sx0;
    UINT32 copyH = sy1 - sy0;
    if (DstX + copyW > Dst->Width)  copyW = Dst->Width - DstX;
    if (DstY + copyH > Dst->Height) copyH = Dst->Height - DstY;

    UINT32 plane0Bpp = (Src->DxgiFormat == DXGI_FORMAT_P010) ? 2u : 1u;
    UINT32 p0Bytes   = copyW * plane0Bpp;
    UINT32 p0SrcXOff = sx0 * plane0Bpp;
    UINT32 p0DstXOff = DstX * plane0Bpp;
    UINT32 p1CopyW   = (copyW + 1u) / 2u;
    UINT32 p1CopyH   = (copyH + 1u) / 2u;
    UINT32 p1Bytes   = p1CopyW * (plane0Bpp * 2u);
    UINT32 p1SrcXOff = (sx0 / 2u) * (plane0Bpp * 2u);
    UINT32 p1DstXOff = (DstX / 2u) * (plane0Bpp * 2u);
    UINT32 p1SrcY    = sy0 / 2u;
    UINT32 p1DstY    = DstY / 2u;

    UINT64 srcSliceBase = (UINT64)srcLayer * (UINT64)Src->DepthPitch;
    UINT64 dstSliceBase = (UINT64)dstLayer * (UINT64)Dst->DepthPitch;

    /* Fast GPU TFU Hardware DMA when both planes are 4-byte aligned */
    if (((p0Bytes | p0SrcXOff | p0DstXOff | p1Bytes | p1SrcXOff | p1DstXOff |
          Src->RowPitch | Dst->RowPitch | Src->Plane1PitchBytes | Dst->Plane1PitchBytes) & 3u) == 0u &&
        p0Bytes > 0u && copyH > 0u && p1Bytes > 0u && p1CopyH > 0u &&
        SUCCEEDED(Vc7UmdEnsurePacketHeadroom(Dev, 2u))) {
        UINT32 flags = 0u;
        if (Src->Bo.Tier == Vc7TierCachedReadback && Src->CpuCacheDirty) {
            if (SUCCEEDED(Vc7UmdMaintainStagingCache(Dev, Src))) {
                Src->CpuCacheDirty    = FALSE;
                Src->DirtySubresource = 0xFFFFFFFFu;
            } else {
                flags |= VC7_CMD_FLAG_SRC_CACHED;
            }
        }
        if (Dst->Bo.Tier == Vc7TierCachedReadback) {
            flags |= VC7_CMD_FLAG_DST_CACHED;
            Dst->GpuWroteNeedsCacheInval = TRUE;
        }

        VC7_CMD_PACKET pktY;
        memset(&pktY, 0, sizeof(pktY));
        pktY.Opcode                  = Vc7CmdTfuBlit;
        pktY.Flags                   = flags;
        pktY.SizeBytes               = sizeof(pktY);
        pktY.u.TfuBlit.SrcGpuVa      = Src->Bo.GpuVa + srcSliceBase + (UINT64)sy0 * Src->RowPitch + p0SrcXOff;
        pktY.u.TfuBlit.DstGpuVa      = Dst->Bo.GpuVa + dstSliceBase + (UINT64)DstY * Dst->RowPitch + p0DstXOff;
        pktY.u.TfuBlit.WidthPx       = p0Bytes / 4u;
        pktY.u.TfuBlit.HeightPx      = copyH;
        pktY.u.TfuBlit.SrcPitchBytes = Src->RowPitch;
        pktY.u.TfuBlit.DstPitchBytes = Dst->RowPitch;

        VC7_CMD_PACKET pktUV;
        memset(&pktUV, 0, sizeof(pktUV));
        pktUV.Opcode                  = Vc7CmdTfuBlit;
        pktUV.Flags                   = flags;
        pktUV.SizeBytes               = sizeof(pktUV);
        pktUV.u.TfuBlit.SrcGpuVa      = Src->Bo.GpuVa + srcSliceBase + Src->Plane1OffsetBytes +
                                        (UINT64)p1SrcY * Src->Plane1PitchBytes + p1SrcXOff;
        pktUV.u.TfuBlit.DstGpuVa      = Dst->Bo.GpuVa + dstSliceBase + Dst->Plane1OffsetBytes +
                                        (UINT64)p1DstY * Dst->Plane1PitchBytes + p1DstXOff;
        pktUV.u.TfuBlit.WidthPx       = p1Bytes / 4u;
        pktUV.u.TfuBlit.HeightPx      = p1CopyH;
        pktUV.u.TfuBlit.SrcPitchBytes = Src->Plane1PitchBytes;
        pktUV.u.TfuBlit.DstPitchBytes = Dst->Plane1PitchBytes;

        if (SUCCEEDED(Vc7UmdAppendPacket(Dev, &pktY)) &&
            SUCCEEDED(Vc7UmdAppendPacket(Dev, &pktUV))) {
            UINT64 pf = Dev->NextFenceValue + 1ull;
            Dst->LastWriteFence = pf;
            Src->LastReadFence  = pf;
            Dst->ShadowUifDirty = TRUE;
            Dev->DirtyFlags    |= VC7_DIRTY_SRV;
            return TRUE;
        }
    }

    /* Fallback for narrow unaligned sub-boxes: fence wait + CPU memcpy of both planes */
    if (Src->LastWriteFence > 0ull) (void)Vc7UmdWaitFenceValue(Dev, Src->LastWriteFence);
    UINT64 dstFence = (Dst->LastWriteFence > Dst->LastReadFence) ? Dst->LastWriteFence : Dst->LastReadFence;
    if (dstFence > 0ull) (void)Vc7UmdWaitFenceValue(Dev, dstFence);
    if (SUCCEEDED(LockBoLocal(Dev, &Src->Bo)) && SUCCEEDED(LockBoLocal(Dev, &Dst->Bo))) {
        const UINT8 *sY = (const UINT8 *)Src->Bo.CpuPtr + srcSliceBase + (SIZE_T)sy0 * Src->RowPitch + p0SrcXOff;
        UINT8 *dY       = (UINT8 *)Dst->Bo.CpuPtr + dstSliceBase + (SIZE_T)DstY * Dst->RowPitch + p0DstXOff;
        for (UINT32 y = 0u; y < copyH; ++y) {
            memcpy(dY + (SIZE_T)y * Dst->RowPitch, sY + (SIZE_T)y * Src->RowPitch, p0Bytes);
        }
        const UINT8 *sUV = (const UINT8 *)Src->Bo.CpuPtr + srcSliceBase + Src->Plane1OffsetBytes +
                           (SIZE_T)p1SrcY * Src->Plane1PitchBytes + p1SrcXOff;
        UINT8 *dUV       = (UINT8 *)Dst->Bo.CpuPtr + dstSliceBase + Dst->Plane1OffsetBytes +
                           (SIZE_T)p1DstY * Dst->Plane1PitchBytes + p1DstXOff;
        for (UINT32 y = 0u; y < p1CopyH; ++y) {
            memcpy(dUV + (SIZE_T)y * Dst->Plane1PitchBytes, sUV + (SIZE_T)y * Src->Plane1PitchBytes, p1Bytes);
        }
        DrawWcBarrier();
        Dst->ShadowUifDirty = TRUE;
        Dev->DirtyFlags    |= VC7_DIRTY_SRV;
    }
    if (!Dst->KeepBoLocked && Dst->MapRefCount == 0u) UnlockBoLocal(Dev, &Dst->Bo);
    if (!Src->KeepBoLocked && Src->MapRefCount == 0u) UnlockBoLocal(Dev, &Src->Bo);
    return TRUE;
}

extern "C" BOOL Vc7UmdEnsureLinearResourceShadowUif(VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res)
{
    return EnsureLinearResourceShadowUif(Dev, Res);
}

extern "C" HRESULT Vc7UmdSyncStaleLinearYuvFromUif(VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res)
{
    if (!Dev || !Res || !Res->LinearBoStaleFromUif) {
        return S_OK;
    }
    Res->LinearBoStaleFromUif = FALSE;
    if (!Res->ShadowUifValid || !Vc7UmdIsPlanarYuvFormat(Res->DxgiFormat) || !Dev->RingInitialized) {
        return S_OK;
    }

    (void)Vc7UmdEndPass(Dev);
    BOOL isP010 = (Res->DxgiFormat == DXGI_FORMAT_P010);

    for (UINT32 p = 0u; p < 2u; ++p) {
        UINT32 pw = (p == 0u) ? Res->Width  : ((Res->Width  + 1u) / 2u);
        UINT32 ph = (p == 0u) ? Res->Height : ((Res->Height + 1u) / 2u);
        VC7_PIXEL_FORMAT fmt = (p == 0u)
            ? (isP010 ? VC7_FMT_R16_UNORM   : VC7_FMT_R8_UNORM)
            : (isP010 ? VC7_FMT_R16G16_UNORM : VC7_FMT_R8G8_UNORM);
        const VC7_IMAGE_LAYOUT *srcLay = (p == 0u) ? &Res->ShadowUifLayout : &Res->ShadowPlane1UifLayout;
        UINT32 srcVa = (UINT32)(Res->ShadowUifBo.GpuVa + ((p == 0u) ? 0u : Res->ShadowPlane1OffsetBytes));
        UINT32 dstVa = (UINT32)(Res->Bo.GpuVa + ((p == 0u) ? 0u : Res->Plane1OffsetBytes));
        UINT32 dstRp = (p == 0u) ? Res->RowPitch : Res->Plane1PitchBytes;

        const VC7_PROG_CACHE_ENTRY *prog = GetBuiltinBlitProgram(Dev, fmt);
        if (!prog || !prog->Uploaded) {
            return E_FAIL;
        }
        if (!EnsureQtsCapacity(Dev, EstimateQtsBytes(pw, ph, 1u, 1u))) {
            return E_OUTOFMEMORY;
        }
        VC7_RING_SLOT *slot = &Dev->Ring[Dev->CurRingSlot];
        if (slot->PacketCount + 4u > VC7_CMD_MAX_PACKETS) {
            HRESULT hrF = Vc7UmdFlushCommandStream(Dev, FALSE);
            if (FAILED(hrF)) return hrF;
            slot = &Dev->Ring[Dev->CurRingSlot];
        }
        if (slot->Arena.Capacity - slot->Arena.Offset < 128u * 1024u) {
            HRESULT hrG = Vc7UmdFlushAndGrowArena(Dev, 128u * 1024u);
            if (FAILED(hrG)) return hrG;
            slot = &Dev->Ring[Dev->CurRingSlot];
        }

        VC7_IMAGE_LAYOUT viewLay = *srcLay;
        viewLay.Format    = fmt;
        viewLay.ArraySize = 1u;
        viewLay.IsCube    = false;
        UINT32 texStateVa = 0u, vbVa = 0u, cbVa = 0u;
        UINT8 *texStateCpu = Vc7V3dArenaAlloc(&slot->Arena, 32u, 32u, &texStateVa);
        VC7_BLIT_VERTEX *verts = (VC7_BLIT_VERTEX *)Vc7V3dArenaAlloc(&slot->Arena, 4u * sizeof(VC7_BLIT_VERTEX), 64u, &vbVa);
        FLOAT *cb = (FLOAT *)Vc7V3dArenaAlloc(&slot->Arena, 16u, 64u, &cbVa);
        if (!texStateCpu || !verts || !cb ||
            !Vc7V3dPackTextureState71(&viewLay, srcVa, 0u, 1u, texStateCpu)) {
            return E_OUTOFMEMORY;
        }
        memset(cb, 0, 16u);
        verts[0] = { -1.0f,  1.0f, 0.0f, 0.0f, 0.0f };
        verts[1] = {  1.0f,  1.0f, 0.0f, 1.0f, 0.0f };
        verts[2] = { -1.0f, -1.0f, 0.0f, 0.0f, 1.0f };
        verts[3] = {  1.0f, -1.0f, 0.0f, 1.0f, 1.0f };

        VC7_RT_DESC rt;
        memset(&rt, 0, sizeof(rt));
        rt.GpuVa        = dstVa;
        rt.Width        = pw;
        rt.Height       = ph;
        rt.Format       = fmt;
        rt.SampleCount  = 1u;
        rt.Tiling       = VC7_TILING_RASTER;
        rt.StrideBytes  = dstRp;
        rt.LoadExisting = false;
        rt.StoreResult  = true;

        VC7_PASS_BUILDER pass;
        if (!Vc7V3dPassBeginEx(&pass, &slot->Arena, &rt, NULL, 16384u)) {
            return E_FAIL;
        }

        VC7_DRAW_CALL draw;
        memset(&draw, 0, sizeof(draw));
        draw.Program                       = &prog->Graphics;
        draw.CoordCodeGpuVa                = prog->CoordCodeGpuVa;
        draw.VsCodeGpuVa                   = prog->VsCodeGpuVa;
        draw.FsCodeGpuVa                   = prog->FsCodeGpuVa;
        draw.Viewport                      = { 0.0f, 0.0f, (FLOAT)pw, (FLOAT)ph, 0.0f, 1.0f, true };
        draw.Scissor                       = { 0u, 0u, pw, ph };
        draw.Raster.CullMode               = VC7_CULL_NONE;
        draw.Raster.DepthClipEnable        = true;
        draw.Blend.Enabled                 = false;
        draw.Blend.WriteMask               = 0xFu;
        draw.AttrCount                     = 2u;
        draw.Attrs[0]                      = { 0u, vbVa, 4u * sizeof(VC7_BLIT_VERTEX), 0u,  sizeof(VC7_BLIT_VERTEX), 0u, VC7_VFMT_R32G32B32_FLOAT };
        draw.Attrs[1]                      = { 1u, vbVa, 4u * sizeof(VC7_BLIT_VERTEX), 12u, sizeof(VC7_BLIT_VERTEX), 0u, VC7_VFMT_R32G32_FLOAT };
        draw.FsBindings.UboGpuVa[0]        = cbVa;
        draw.FsBindings.UboSize[0]         = 16u;
        draw.FsBindings.Textures[0].StateGpuVa = texStateVa;
        draw.FsBindings.Textures[0].Width      = pw;
        draw.FsBindings.Textures[0].Height     = ph;
        draw.FsBindings.Textures[0].Depth      = 1u;
        draw.FsBindings.Textures[0].MipLevels  = 1u;
        draw.FsBindings.Samplers[0].StateGpuVa = (UINT32)(Dev->DummyBo.GpuVa + VC7_DUMMY_SAMP_POINT_OFF);
        draw.Topology                      = VC7_PRIM_TRIANGLE_STRIP;
        draw.IndexOrVertexCount            = 4u;
        draw.InstanceCount                 = 1u;

        if (!Vc7V3dPassEmitDraw(&pass, &draw)) {
            return E_FAIL;
        }
        UINT32 reqQts = Vc7V3dPassRequiredQtsBytes(&pass);
        if (Dev->QtsBo.hAllocation == 0 || Dev->QtsBo.SizeBytes < (UINT64)reqQts) {
            return E_OUTOFMEMORY;
        }
        VC7_CMD_PACKET pkt;
        if (!Vc7V3dPassEndEx(
                &pass,
                (UINT32)Dev->QmaBo.GpuVa, (UINT32)Dev->QmaBo.SizeBytes,
                (UINT32)Dev->QtsBo.GpuVa, (UINT32)Dev->QtsBo.SizeBytes,
                (Res->Bo.Tier == Vc7TierCachedReadback),
                &pkt)) {
            return E_FAIL;
        }
        pkt.u.Cl.TargetBytes = (UINT64)dstRp * (UINT64)ph;
        HRESULT hr = Vc7UmdAppendPacket(Dev, &pkt);
        if (FAILED(hr)) {
            return hr;
        }
    }

    if (Res->Bo.Tier == Vc7TierCachedReadback) {
        Res->GpuWroteNeedsCacheInval = TRUE;
    }
    Res->LastWriteFence = Dev->NextFenceValue + 1ull;
    return S_OK;
}

extern "C" UINT32 Vc7UmdEstimateQtsBytes(UINT32 Width, UINT32 Height, UINT32 RtCount, UINT32 SampleCount)
{
    return EstimateQtsBytes(Width, Height, RtCount, SampleCount);
}

extern "C" BOOL Vc7UmdEnsureQtsCapacity(VC7_UMD_DEVICE *Dev, UINT32 ReqBytes)
{
    return EnsureQtsCapacity(Dev, ReqBytes);
}

extern "C" VOID Vc7UmdClampPacketTargetBytes(const VC7_UMD_RESOURCE *RtRes, UINT32 RtMip, VC7_CMD_PACKET *Pkt)
{
    ClampPacketTargetBytes(RtRes, RtMip, Pkt);
}

extern "C" VOID Vc7UmdEnsureBuiltinStageKeys(VC7_UMD_DEVICE *Dev)
{
    EnsureBuiltinStageKeys(Dev);
}

extern "C" VOID APIENTRY Vc7ResourceCopy(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hDstResource, D3D10DDI_HRESOURCE hSrcResource)
{
    VC7_UMD_DEVICE *dev   = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_RESOURCE *dst = (VC7_UMD_RESOURCE *)hDstResource.pDrvPrivate;
    VC7_UMD_RESOURCE *src = (VC7_UMD_RESOURCE *)hSrcResource.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC ||
        !dst || dst->Magic != VC7_UMD_RESOURCE_MAGIC ||
        !src || src->Magic != VC7_UMD_RESOURCE_MAGIC ||
        dst == src) {
        return;
    }

    BOOL isBuf = (src->Dimension == D3D10DDIRESOURCE_BUFFER ||
                  src->Dimension == D3D11DDIRESOURCE_BUFFEREX);
    if (isBuf) {
        UINT64 bytes = (dst->SizeBytes < src->SizeBytes) ? dst->SizeBytes : src->SizeBytes;
        if (IsResourceBusyInActivePassOrRing(dev, src, FALSE) ||
            IsResourceBusyInActivePassOrRing(dev, dst, TRUE)) {
            (void)Vc7UmdEndPass(dev);
        }
        if ((bytes & 3ull) == 0ull && bytes > 0ull) {
            (void)TfuCopyLinearBytes(dev, dst, 0ull, src, 0ull, bytes);
        } else if (bytes > 0ull) {
            /* Tiny non-4B-aligned tail fallback */
            if (src->LastWriteFence > 0ull) (void)Vc7UmdWaitFenceValue(dev, src->LastWriteFence);
            if (dst->LastWriteFence > 0ull) (void)Vc7UmdWaitFenceValue(dev, dst->LastWriteFence);
            if (SUCCEEDED(LockBoLocal(dev, &src->Bo)) && SUCCEEDED(LockBoLocal(dev, &dst->Bo))) {
                memcpy(dst->Bo.CpuPtr, src->Bo.CpuPtr, (size_t)bytes);
                DrawWcBarrier();
            }
            if (!dst->KeepBoLocked && dst->MapRefCount == 0u) UnlockBoLocal(dev, &dst->Bo);
            if (!src->KeepBoLocked && src->MapRefCount == 0u) UnlockBoLocal(dev, &src->Bo);
        }
        return;
    }

    UINT32 layers = (src->ArraySize < dst->ArraySize) ? src->ArraySize : dst->ArraySize;
    UINT32 mips   = (src->MipLevels < dst->MipLevels) ? src->MipLevels : dst->MipLevels;
    for (UINT32 l = 0u; l < layers; ++l) {
        for (UINT32 m = 0u; m < mips; ++m) {
            UINT32 srcSub = l * src->MipLevels + m;
            UINT32 dstSub = l * dst->MipLevels + m;
            if (Vc7UmdIsPlanarYuvFormat(src->DxgiFormat) && src->DxgiFormat == dst->DxgiFormat) {
                (void)CopyPlanarYuvRegion(dev, dst, dstSub, 0u, 0u, src, srcSub, NULL);
            } else {
                (void)Vc7UmdGpuBlitSubresource(
                    dev, dst, dstSub, NULL, src, srcSub, NULL,
                    DXGI_DDI_MODE_ROTATION_IDENTITY, FALSE, TRUE);
            }
        }
    }
}

extern "C" VOID APIENTRY Vc7ResourceCopyRegion11_1(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hDstResource, UINT DstSubresource,
    UINT DstX, UINT DstY, UINT DstZ,
    D3D10DDI_HRESOURCE hSrcResource, UINT SrcSubresource,
    _In_opt_ CONST D3D10_DDI_BOX *pSrcBox, UINT CopyFlags)
{
    (void)DstZ;
    (void)CopyFlags;
    VC7_UMD_DEVICE *dev   = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_RESOURCE *dst = (VC7_UMD_RESOURCE *)hDstResource.pDrvPrivate;
    VC7_UMD_RESOURCE *src = (VC7_UMD_RESOURCE *)hSrcResource.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC ||
        !dst || dst->Magic != VC7_UMD_RESOURCE_MAGIC ||
        !src || src->Magic != VC7_UMD_RESOURCE_MAGIC) {
        return;
    }

    BOOL isBuf = (src->Dimension == D3D10DDIRESOURCE_BUFFER ||
                  src->Dimension == D3D11DDIRESOURCE_BUFFEREX);
    if (isBuf) {
        if (pSrcBox && (pSrcBox->left < 0 || pSrcBox->right <= pSrcBox->left)) {
            return;
        }
        UINT64 srcOff = pSrcBox ? (UINT64)pSrcBox->left : 0ull;
        UINT64 bytes  = pSrcBox ? (UINT64)(pSrcBox->right - pSrcBox->left) : src->SizeBytes;
        UINT64 dstOff = (UINT64)DstX;
        if (bytes == 0ull || srcOff > src->SizeBytes || bytes > (src->SizeBytes - srcOff) ||
            dstOff > dst->SizeBytes || bytes > (dst->SizeBytes - dstOff)) {
            return;
        }
        if (IsResourceBusyInActivePassOrRing(dev, src, FALSE) ||
            IsResourceBusyInActivePassOrRing(dev, dst, TRUE)) {
            (void)Vc7UmdEndPass(dev);
        }
        if (((srcOff | dstOff | bytes) & 3ull) == 0ull) {
            (void)TfuCopyLinearBytes(dev, dst, dstOff, src, srcOff, bytes);
        } else {
            if (src->LastWriteFence > 0ull) (void)Vc7UmdWaitFenceValue(dev, src->LastWriteFence);
            if (dst->LastWriteFence > 0ull) (void)Vc7UmdWaitFenceValue(dev, dst->LastWriteFence);
            if (SUCCEEDED(LockBoLocal(dev, &src->Bo)) && SUCCEEDED(LockBoLocal(dev, &dst->Bo))) {
                memcpy((UINT8 *)dst->Bo.CpuPtr + dstOff, (const UINT8 *)src->Bo.CpuPtr + srcOff, (size_t)bytes);
                DrawWcBarrier();
            }
            if (!dst->KeepBoLocked && dst->MapRefCount == 0u) UnlockBoLocal(dev, &dst->Bo);
            if (!src->KeepBoLocked && src->MapRefCount == 0u) UnlockBoLocal(dev, &src->Bo);
        }
        return;
    }

    if (Vc7UmdIsPlanarYuvFormat(src->DxgiFormat) && src->DxgiFormat == dst->DxgiFormat) {
        (void)CopyPlanarYuvRegion(dev, dst, DstSubresource, DstX, DstY, src, SrcSubresource, pSrcBox);
        return;
    }

    UINT32 srcMips = (src->MipLevels > 0u) ? src->MipLevels : 1u;
    UINT32 srcMip  = SrcSubresource % srcMips;
    UINT32 srcW    = MinifyDim(src->Width, srcMip);
    UINT32 srcH    = MinifyDim(src->Height, srcMip);

    D3D10_DDI_RECT sRect;
    if (pSrcBox) {
        if (pSrcBox->left < 0 || pSrcBox->top < 0 || pSrcBox->front < 0 ||
            pSrcBox->right <= pSrcBox->left || pSrcBox->bottom <= pSrcBox->top) {
            return;
        }
        sRect.left   = pSrcBox->left;
        sRect.top    = pSrcBox->top;
        sRect.right  = pSrcBox->right;
        sRect.bottom = pSrcBox->bottom;
    } else {
        sRect.left   = 0;
        sRect.top    = 0;
        sRect.right  = (LONG)srcW;
        sRect.bottom = (LONG)srcH;
    }

    D3D10_DDI_RECT dRect;
    dRect.left   = (LONG)DstX;
    dRect.top    = (LONG)DstY;
    dRect.right  = (LONG)(DstX + (UINT32)(sRect.right - sRect.left));
    dRect.bottom = (LONG)(DstY + (UINT32)(sRect.bottom - sRect.top));

    (void)Vc7UmdGpuBlitSubresource(
        dev, dst, DstSubresource, &dRect, src, SrcSubresource, &sRect,
        DXGI_DDI_MODE_ROTATION_IDENTITY, FALSE, TRUE);
}

extern "C" VOID APIENTRY Vc7ResourceCopyRegion10(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hDstResource, UINT DstSubresource,
    UINT DstX, UINT DstY, UINT DstZ,
    D3D10DDI_HRESOURCE hSrcResource, UINT SrcSubresource,
    _In_opt_ CONST D3D10_DDI_BOX *pSrcBox)
{
    Vc7ResourceCopyRegion11_1(hDevice, hDstResource, DstSubresource, DstX, DstY, DstZ,
                              hSrcResource, SrcSubresource, pSrcBox, 0u);
}

extern "C" VOID APIENTRY Vc7ResourceResolveSubresource(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hDstResource, UINT DstSubresource,
    D3D10DDI_HRESOURCE hSrcResource, UINT SrcSubresource, DXGI_FORMAT ResolveFormat)
{
    VC7_UMD_DEVICE *dev   = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_RESOURCE *dst = (VC7_UMD_RESOURCE *)hDstResource.pDrvPrivate;
    VC7_UMD_RESOURCE *src = (VC7_UMD_RESOURCE *)hSrcResource.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC || !dev->RingInitialized ||
        !dst || dst->Magic != VC7_UMD_RESOURCE_MAGIC ||
        !src || src->Magic != VC7_UMD_RESOURCE_MAGIC) {
        return;
    }

    if (dev->DirtyUifShadowHead != NULL) {
        Vc7UmdFlushDirtyUifShadows(dev);
    }
    dst->GpuModifiedUif = TRUE;
    if (dst->UifShadow) {
        Vc7UmdDropUifShadow(dev, dst, FALSE);
    }
    if (src->SampleCount == 4u && !src->IsLinear) {
        UINT32 srcMips  = (src->MipLevels > 0u) ? src->MipLevels : 1u;
        UINT32 srcMip   = SrcSubresource % srcMips;
        UINT32 srcLayer = SrcSubresource / srcMips;
        UINT32 dstMips  = (dst->MipLevels > 0u) ? dst->MipLevels : 1u;
        UINT32 dstMip   = DstSubresource % dstMips;
        UINT32 dstLayer = DstSubresource / dstMips;

        VC7_PIXEL_FORMAT resFmt = (ResolveFormat != DXGI_FORMAT_UNKNOWN)
            ? Vc7UmdDxgiToPixelFormat(ResolveFormat, D3D10_DDI_BIND_RENDER_TARGET, NULL)
            : dst->InternalFormat;
        if (resFmt == VC7_FMT_UNKNOWN) {
            resFmt = dst->InternalFormat;
        }

        VC7_RT_DESC dstDesc;
        memset(&dstDesc, 0, sizeof(dstDesc));
        dstDesc.Width       = MinifyDim(dst->Width, dstMip);
        dstDesc.Height      = MinifyDim(dst->Height, dstMip);
        dstDesc.Format      = resFmt;
        dstDesc.SampleCount = 1u;
        dstDesc.StoreResult = true;
        if (dst->IsLinear) {
            UINT64 dOff = 0ull;
            UINT32 dRp  = 0u;
            ComputeLinearSubInfoLocal(dst, dstMip, dstLayer, &dOff, &dRp, NULL);
            dstDesc.GpuVa       = (UINT32)(dst->Bo.GpuVa + dOff);
            dstDesc.Tiling      = VC7_TILING_RASTER;
            dstDesc.StrideBytes = dRp;
        } else {
            UINT32 dLayerStride = dst->Layout.Is3D
                ? dst->Layout.Slices[dstMip].SizeBytes
                : dst->Layout.LayerStrideBytes;
            UINT32 dOff = dst->Layout.Slices[dstMip].Offset + dstLayer * dLayerStride;
            dstDesc.GpuVa                 = (UINT32)(dst->Bo.GpuVa + dOff);
            dstDesc.Tiling                = dst->Layout.Slices[dstMip].Tiling;
            dstDesc.StrideBytes           = dst->Layout.Slices[dstMip].Stride;
            dstDesc.PaddedHeightUifBlocks = dst->Layout.Slices[dstMip].PaddedHeightUifBlocks;
        }

        /* Fast path: fuse V3D 7.1 native TLB 4x MSAA -> 1x decimate store directly into ActivePass
         * (zero 4x MSAA tile reload pass; keeps ActivePass open so a trailing DiscardView can also
         * elide storing the transient 4x MSAA color/depth attachments). */
        if (dst != src &&
            dst->Bo.Tier != Vc7TierCachedReadback &&
            dstDesc.GpuVa != 0u &&
            dev->ActivePass.Active &&
            dev->ActivePass.RtCount == 1u &&
            dev->ActivePass.RtRes[0] == src &&
            dev->ActivePass.RtMip[0] == srcMip &&
            dev->ActivePass.RtLayer[0] == srcLayer &&
            !dev->ActivePass.Builder.HasResolveRt0 &&
            dev->ActivePass.DsRes != dst &&
            dstDesc.Width == dev->ActivePass.Builder.Rt.Width &&
            dstDesc.Height == dev->ActivePass.Builder.Rt.Height) {
            dst->PendingColorClear = FALSE;
            UntrackPendingClear(dev, dst);
            dev->ActivePass.Builder.HasResolveRt0 = true;
            dev->ActivePass.Builder.ResolveRt0    = dstDesc;
            dev->ActivePass.ResolveDstRes         = dst;
            dev->ActivePass.ResolveDstMip         = dstMip;
            dst->LastWrittenPassId                = dev->ActivePass.PassId;
            return;
        }

        Vc7UmdMaterializePendingClear(dev, src);
        dst->PendingColorClear = FALSE;
        UntrackPendingClear(dev, dst);
        (void)Vc7UmdEndPass(dev);
        if (FAILED(Vc7UmdEnsurePacketHeadroom(dev, 1u))) {
            return;
        }

        VC7_RING_SLOT *slot = &dev->Ring[dev->CurRingSlot];
        if (slot->Arena.Capacity - slot->Arena.Offset < 256u * 1024u) {
            if (FAILED(Vc7UmdFlushAndGrowArena(dev, 256u * 1024u))) {
                return;
            }
            slot = &dev->Ring[dev->CurRingSlot];
        }

        VC7_RT_DESC srcDesc;
        memset(&srcDesc, 0, sizeof(srcDesc));
        UINT32 srcOff = src->Layout.Slices[srcMip].Offset + srcLayer * src->Layout.LayerStrideBytes;
        srcDesc.GpuVa                 = (UINT32)(src->Bo.GpuVa + srcOff);
        srcDesc.Width                 = MinifyDim(src->Width, srcMip);
        srcDesc.Height                = MinifyDim(src->Height, srcMip);
        srcDesc.Format                = resFmt;
        srcDesc.SampleCount           = 4u;
        srcDesc.Tiling                = src->Layout.Slices[srcMip].Tiling;
        srcDesc.StrideBytes           = src->Layout.Slices[srcMip].Stride;
        srcDesc.PaddedHeightUifBlocks = src->Layout.Slices[srcMip].PaddedHeightUifBlocks;
        srcDesc.LoadExisting          = true;

        if (!EnsureQtsCapacity(dev, EstimateQtsBytes(dstDesc.Width, dstDesc.Height, 1u, 4u))) {
            return;
        }
        slot = &dev->Ring[dev->CurRingSlot];

        VC7_CMD_PACKET pkt;
        if (Vc7V3dEmitMsaaResolve(
                &slot->Arena, &srcDesc, &dstDesc,
                (UINT32)dev->QmaBo.GpuVa, (UINT32)dev->QmaBo.SizeBytes,
                (UINT32)dev->QtsBo.GpuVa, (UINT32)dev->QtsBo.SizeBytes,
                (dst->Bo.Tier == Vc7TierCachedReadback), &pkt)) {
            ClampPacketTargetBytes(dst, dstMip, &pkt);
            if (SUCCEEDED(Vc7UmdAppendPacket(dev, &pkt))) {
                UINT64 pf = dev->NextFenceValue + 1ull;
                dst->LastWriteFence = pf;
                src->LastReadFence  = pf;
                if (dst->IsLinear) {
                    dst->ShadowUifDirty = TRUE;
                }
            }
        }
        return;
    }

    /* SampleCount == 1 -> exact subresource blit */
    (void)Vc7UmdGpuBlitSubresource(
        dev, dst, DstSubresource, NULL, src, SrcSubresource, NULL,
        DXGI_DDI_MODE_ROTATION_IDENTITY, FALSE, TRUE);
}

extern "C" VOID APIENTRY Vc7ResourceUpdateSubresourceUP11_1(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hDstResource, UINT DstSubresource,
    _In_opt_ CONST D3D10_DDI_BOX *pDstBox, _In_ CONST VOID *pSysMemUP,
    UINT RowPitch, UINT DepthPitch, UINT CopyFlags)
{
    (void)DepthPitch;
    (void)CopyFlags;
    VC7_UMD_DEVICE *dev   = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_RESOURCE *res = (VC7_UMD_RESOURCE *)hDstResource.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC ||
        !res || res->Magic != VC7_UMD_RESOURCE_MAGIC || !pSysMemUP) {
        return;
    }

    BOOL isBuf = (res->Dimension == D3D10DDIRESOURCE_BUFFER ||
                  res->Dimension == D3D11DDIRESOURCE_BUFFEREX);

    /*
     * CRITICAL TBDR HAZARD MITIGATION & ZERO-STALL BUFFER RENAMING (DWM, ANGLE & Dolphin):
     * Never overwrite a <= 64 KB constant buffer (or full-overwrite a clean non-shared DEFAULT
     * VB/IB/SRV buffer with no UAV/SO/RT/DrawIndirect/in-flight-write hazards) in-place while
     * draws are batched in a deferred TBDR pass! Sub-allocate a fresh 64B-aligned Arena slice
     * (0 syscalls, 0 TBDR pass breaks, 0 CPU fence stalls, 0 WC reads via cached CbShadow).
     */
    const UINT32 kSafeRenameBinds =
        D3D10_DDI_BIND_VERTEX_BUFFER |
        D3D10_DDI_BIND_INDEX_BUFFER |
        D3D10_DDI_BIND_CONSTANT_BUFFER |
        D3D10_DDI_BIND_SHADER_RESOURCE;
    BOOL isCbRename = (isBuf &&
                       (res->BindFlags & D3D10_DDI_BIND_CONSTANT_BUFFER) != 0u &&
                       res->SizeBytes > 0ull &&
                       res->SizeBytes <= 65536ull &&
                       dev->RingInitialized);
    BOOL isFullCleanBufRename = (!isCbRename &&
                                 isBuf &&
                                 pDstBox == NULL &&
                                 res->Usage == D3D10_DDI_USAGE_DEFAULT &&
                                 !res->IsShared && !res->IsOpened && !res->IsPrimary &&
                                 res->MapRefCount == 0u &&
                                 res->Bo.Tier != Vc7TierCachedReadback &&
                                 (res->MiscFlags & D3D11_DDI_RESOURCE_MISC_DRAWINDIRECT_ARGS) == 0u &&
                                 (res->BindFlags & kSafeRenameBinds) != 0u &&
                                 (res->BindFlags & ~kSafeRenameBinds) == 0u &&
                                 (res->LastWriteFence == 0ull ||
                                  (dev->pFenceCpuVa && *(volatile UINT64 *)dev->pFenceCpuVa >= res->LastWriteFence)) &&
                                 res->SizeBytes > 0ull &&
                                 res->SizeBytes <= 65536ull &&
                                 dev->RingInitialized);
    if (isCbRename || isFullCleanBufRename) {
        UINT32 sz = (UINT32)res->SizeBytes;
        Vc7UmdFlushRenamedBufferShadow(res);
        if (!res->CbShadow) {
            res->CbShadow = (UINT8 *)HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, sz);
        }

        if (pDstBox) {
            if (pDstBox->left < 0 || pDstBox->right <= pDstBox->left || (UINT32)pDstBox->left >= sz) {
                return;
            }
            UINT32 off   = (UINT32)pDstBox->left;
            UINT32 copyN = (UINT32)(pDstBox->right - pDstBox->left);
            if (off + copyN > sz) copyN = sz - off;
            if (res->CbShadow) {
                memcpy(res->CbShadow + off, pSysMemUP, copyN);
            }
            if (off + copyN > res->CbShadowValidBytes) {
                res->CbShadowValidBytes = off + copyN;
            }
        } else {
            if (res->CbShadow) {
                memcpy(res->CbShadow, pSysMemUP, sz);
            }
            res->CbShadowValidBytes = sz;
        }

        UINT32 sliceBytes = sz;
        if (isCbRename && res->CbShadow != NULL && res->CbShadowValidBytes < sz) {
            UINT32 minSlice = (res->CbShadowValidBytes > 256u) ? res->CbShadowValidBytes : 256u;
            sliceBytes      = AlignUp32(minSlice, 64u);
            if (sliceBytes > sz) {
                sliceBytes = sz;
            }
        }

        /* Ensure mapped Arena VA covers [newGpuVa .. newGpuVa + sz) even when sub-allocating sliceBytes */
        VC7_RING_SLOT *curSlot = &dev->Ring[dev->CurRingSlot];
        UINT32 alignedOff      = (curSlot->Arena.Offset + 63u) & ~63u;
        if (alignedOff > curSlot->Arena.Capacity || sz > (curSlot->Arena.Capacity - alignedOff)) {
            (void)Vc7UmdFlushAndGrowArena(dev, sz + 64u);
        }

        UINT32 newGpuVa = 0u;
        UINT8 *arenaPtr = Vc7UmdArenaAlloc(dev, sliceBytes, 64u, &newGpuVa);
        if (arenaPtr) {
            res->ActiveGpuVa      = (D3DGPU_VIRTUAL_ADDRESS)newGpuVa;
            res->ActiveCpuPtr     = arenaPtr;
            res->ActiveAllocBytes = sliceBytes;
            res->ActiveRingSlot   = dev->CurRingSlot;
            res->ArenaRenamed     = TRUE;
            Vc7UmdTrackArenaRenamed(dev, res, dev->CurRingSlot);
            if (res->CbShadow) {
                res->ShadowNeedsFlush = TRUE;
            } else {
                memcpy(arenaPtr, pSysMemUP, sliceBytes);
                res->ShadowNeedsFlush = FALSE;
            }
            if (res->BindFlags & D3D10_DDI_BIND_CONSTANT_BUFFER) {
                dev->DirtyFlags |= VC7_DIRTY_CB;
            }
            if (res->BindFlags & D3D10_DDI_BIND_VERTEX_BUFFER) {
                dev->DirtyFlags |= VC7_DIRTY_VB;
            }
            if (res->BindFlags & D3D10_DDI_BIND_INDEX_BUFFER) {
                dev->DirtyFlags |= VC7_DIRTY_IB;
            }
            if ((res->BindFlags & D3D10_DDI_BIND_SHADER_RESOURCE) != 0u &&
                (dev->State.VsStage.MaxSrvBoundPlus1 > 0u ||
                 dev->State.PsStage.MaxSrvBoundPlus1 > 0u ||
                 dev->State.GsStage.MaxSrvBoundPlus1 > 0u)) {
                dev->DirtyFlags |= VC7_DIRTY_SRV;
            }
            return;
        }
    }

    /* Non-CB update: materialize pending clears & wait for GPU references before CPU write */
    if (res->InternalFormat == VC7_FMT_D24_UNORM_S8_UINT || res->HasSeparateStencil) {
        res->StencilNonZero = TRUE;
    }

    BOOL isFullResOverwrite   = FALSE;
    BOOL isVideoPlaneOverwrite = FALSE;
    UINT32 boxW = res->Width;
    UINT32 boxH = res->Height;
    if (isBuf) {
        isFullResOverwrite = (!pDstBox ||
                              (pDstBox->left <= 0 && pDstBox->right > 0 &&
                               (UINT64)pDstBox->right >= res->SizeBytes));
    } else {
        UINT32 px0 = pDstBox ? (UINT32)((pDstBox->left   > 0) ? pDstBox->left   : 0) : 0u;
        UINT32 py0 = pDstBox ? (UINT32)((pDstBox->top    > 0) ? pDstBox->top    : 0) : 0u;
        UINT32 px1 = pDstBox ? (UINT32)((pDstBox->right  > 0) ? pDstBox->right  : 0) : res->Width;
        UINT32 py1 = pDstBox ? (UINT32)((pDstBox->bottom > 0) ? pDstBox->bottom : 0) : res->Height;
        if (px1 > res->Width)  px1 = res->Width;
        if (py1 > res->Height) py1 = res->Height;
        boxW = (px1 > px0) ? (px1 - px0) : 0u;
        boxH = (py1 > py0) ? (py1 - py0) : 0u;

        if (res->MipLevels == 1u && res->ArraySize == 1u && !res->HasSeparateStencil &&
            (res->Dimension != D3D10DDIRESOURCE_TEXTURE3D || res->Depth == 1u)) {
            isFullResOverwrite = (!pDstBox ||
                                  (px0 == 0u && py0 == 0u &&
                                   px1 >= res->Width && py1 >= res->Height &&
                                   (res->Dimension != D3D10DDIRESOURCE_TEXTURE3D ||
                                    (pDstBox->front <= 0 && pDstBox->back > 0 &&
                                     (UINT32)pDstBox->back >= res->Depth))));
            if (!isFullResOverwrite && !res->IsLinear && !res->Layout.Is3D &&
                res->SampleCount == 1u && res->BcFormat == (VC7_BC_FORMAT)0 &&
                (res->Layout.Cpp == 1u || res->Layout.Cpp == 2u) &&
                px0 == 0u && py0 == 0u && px1 == res->Width && boxH > 0u &&
                (res->Height - boxH) <= 16u &&
                ((UINT64)boxW * (UINT64)boxH * (UINT64)res->Layout.Cpp) >= (128ull * 1024ull)) {
                isVideoPlaneOverwrite = TRUE;
            }
        }
    }

    /* Gate UifShadow bypass specifically on near-full-mip overwrites (>= 94% of mip area, such as
     * 1920x1080 in 1920x1088 / 960x540 in 960x544 video planes) so 51-93% RGBA8 Skia/DWM sub-box
     * updates stay on the zero-fence-wait 64-band UifShadow fast path! */
    BOOL isTruePartialSubBox =
        (!isBuf && pDstBox != NULL && !isFullResOverwrite && !isVideoPlaneOverwrite &&
         boxW > 0u && boxH > 0u &&
         ((UINT64)boxW * (UINT64)boxH * 100ull < (UINT64)res->Width * (UINT64)res->Height * 94ull));

    BOOL canUseUifShadow =
        (isTruePartialSubBox && !res->IsLinear &&
         !res->IsShared && !res->IsPrimary && !res->IsOpened && !res->IsHevcDpb &&
         res->MapRefCount == 0u && !res->HasSeparateStencil &&
         res->MipLevels == 1u && res->ArraySize == 1u && !res->Layout.Is3D &&
         res->SampleCount == 1u && res->BcFormat == (VC7_BC_FORMAT)0 &&
         (res->BindFlags & D3D10_DDI_BIND_DEPTH_STENCIL) == 0u &&
         res->Layout.TotalBytes > 0u &&
         res->Layout.TotalBytes <= VC7_UMD_UIF_SHADOW_MAX_BYTES);

    /* Absorb pending {0,0,0,0} clear (e.g. Chrome ANGLE robustResourceInit or Skia atlas reset)
     * directly into cached UifShadow on CPU with zero pass splits, zero RCL clears, and zero waits! */
    if (canUseUifShadow &&
        res->PendingColorClear && !res->PendingDepthClear && !res->PendingStencilClear) {
        VC7_RT_DESC probeRt;
        memset(&probeRt, 0, sizeof(probeRt));
        PackClearColorForRt(&probeRt, res->PendingClearColorFmt, res->PendingClearColor);
        BOOL isZeroByteClear = probeRt.UseRawClearWords
            ? (probeRt.ClearColorWords[0] == 0u && probeRt.ClearColorWords[1] == 0u &&
               probeRt.ClearColorWords[2] == 0u && probeRt.ClearColorWords[3] == 0u)
            : (probeRt.ClearColorRgba == 0u);
        if (isZeroByteClear) {
            if (!res->UifShadow) {
                res->UifShadow = (UINT8 *)HeapAlloc(
                    GetProcessHeap(), HEAP_ZERO_MEMORY, res->Layout.TotalBytes);
                if (res->UifShadow) {
                    res->UifShadowBytes = res->Layout.TotalBytes;
                }
            } else {
                memset(res->UifShadow, 0, res->UifShadowBytes);
            }
            if (res->UifShadow) {
                res->PendingColorClear    = FALSE;
                UntrackPendingClear(dev, res);
                res->GpuModifiedUif       = FALSE;
                res->HasUnshadowedCpuData = FALSE;
                res->UifShadowDirtyMask   = ~0ull;
                Vc7UmdLinkDirtyUifShadow(dev, res);
            }
        }
    }

    if (pDstBox != NULL && !isFullResOverwrite && !isVideoPlaneOverwrite) {
        Vc7UmdMaterializePendingClear(dev, res);
    } else if (!isBuf) {
        res->PendingColorClear = FALSE;
        UntrackPendingClear(dev, res);
    }

    Vc7UmdEndPassIfReferencing(dev, res);
    UINT64 syncFence = (res->LastWriteFence > res->LastReadFence)
        ? res->LastWriteFence : res->LastReadFence;
    UINT64 doneFence = (dev->pFenceCpuVa != NULL) ? *(volatile UINT64 *)dev->pFenceCpuVa : 0ull;

    BOOL tryHwTfuUpload =
        (!isBuf && !res->IsLinear && (isFullResOverwrite || isVideoPlaneOverwrite) &&
         dev->RingInitialized && !res->Layout.Is3D &&
         res->MipLevels == 1u && res->ArraySize == 1u &&
         res->SampleCount == 1u && res->BcFormat == (VC7_BC_FORMAT)0 &&
         (res->Layout.Cpp == 1u || res->Layout.Cpp == 2u) &&
         res->Width > 0u && res->Width <= 16384u &&
         res->Height > 0u && res->Height <= 16384u &&
         res->Layout.Slices[0].Tiling >= VC7_TILING_LINEARTILE &&
         res->Layout.Slices[0].Tiling <= VC7_TILING_UIF_XOR &&
         ((UINT64)boxW * (UINT64)boxH * (UINT64)res->Layout.Cpp) >= (384ull * 1024ull) &&
         ((UINT64)AlignUp32(res->Width * res->Layout.Cpp, 64u) * (UINT64)res->Height) <= VC7_UMD_BO_POOL_ITEM_MAX);

    if (isFullResOverwrite || isVideoPlaneOverwrite) {
        if (res->UifShadow) {
            Vc7UmdDropUifShadow(dev, res, FALSE);
        }
        res->GpuModifiedUif       = FALSE;
        res->HasUnshadowedCpuData = TRUE;
        if (syncFence > doneFence && res->MapRefCount == 0u &&
            Vc7UmdRotateResourceBo(dev, res, syncFence, !tryHwTfuUpload)) {
            syncFence = 0ull;
        }
    } else if (canUseUifShadow && !res->GpuModifiedUif && !res->HasUnshadowedCpuData) {
        if (!res->UifShadow) {
            res->UifShadow = (UINT8 *)HeapAlloc(
                GetProcessHeap(), HEAP_ZERO_MEMORY, res->Layout.TotalBytes);
            if (res->UifShadow) {
                res->UifShadowBytes     = res->Layout.TotalBytes;
                res->UifShadowDirtyMask = 0ull;
            }
        }
        if (res->UifShadow && syncFence > doneFence) {
            if (Vc7UmdRotateResourceBo(dev, res, syncFence, TRUE)) {
                res->UifShadowDirtyMask = ~0ull;
                Vc7UmdLinkDirtyUifShadow(dev, res);
                syncFence = 0ull;
            }
        }
    } else if (res->UifShadow || res->InDirtyUifShadowList) {
        Vc7UmdDropUifShadow(dev, res, TRUE);
        res->HasUnshadowedCpuData = TRUE;
    }

    /* Zero-Stall Hardware TFU RASTER -> UIF Fallback for GPU-busy full-mip 32bpp 2D UIF textures
     * that could not rotate via BoPool (e.g. mipmapped MipLevels > 1 or shared textures >= 384 KB): */
    if (!tryHwTfuUpload &&
        dev->RingInitialized &&
        syncFence > doneFence &&
        !isBuf &&
        !res->IsLinear &&
        pDstBox == NULL &&
        res->Dimension == D3D10DDIRESOURCE_TEXTURE2D &&
        res->SampleCount <= 1u &&
        res->BcFormat == (VC7_BC_FORMAT)0 &&
        res->Bo.Tier != Vc7TierCachedReadback &&
        res->Bo.GpuVa != 0ull &&
        !res->HasSeparateStencil &&
        res->InternalFormat != VC7_FMT_D24_UNORM_S8_UINT &&
        res->InternalFormat != VC7_FMT_D32_FLOAT &&
        res->InternalFormat != VC7_FMT_D16_UNORM &&
        res->InternalFormat != VC7_FMT_D32_FLOAT_S8X24_UINT &&
        PixelFormatCpp(res->InternalFormat) == 4u) {
        UINT32 mipsTfu  = (res->MipLevels > 0u) ? res->MipLevels : 1u;
        UINT32 mipTfu   = DstSubresource % mipsTfu;
        UINT32 layerTfu = DstSubresource / mipsTfu;
        if (mipTfu == 0u && layerTfu < res->ArraySize) {
            const VC7_IMAGE_SLICE *slTfu = &res->Layout.Slices[0];
            UINT32 mwTfu = res->Width;
            UINT32 mhTfu = res->Height;
            UINT64 sliceOff = (UINT64)slTfu->Offset +
                              (UINT64)layerTfu * (UINT64)res->Layout.LayerStrideBytes;
            if ((slTfu->Tiling == VC7_TILING_UIF_NO_XOR || slTfu->Tiling == VC7_TILING_UIF_XOR) &&
                slTfu->PaddedHeightUifBlocks > 0u &&
                mwTfu >= 32u && mhTfu >= 128u &&
                mwTfu <= 4096u && mhTfu <= 4096u &&
                (sliceOff & 4095ull) == 0ull &&
                slTfu->SizeBytes > 0u) {
                UINT32 rowBytes   = mwTfu * 4u;
                UINT32 stagePitch = AlignUp32(rowBytes, 64u);
                UINT64 totalStage = (UINT64)stagePitch * (UINT64)mhTfu;
                if (totalStage >= (384ull * 1024ull) && totalStage <= (2ull * 1024ull * 1024ull)) {
                    (void)Vc7UmdEnsureBoResident(dev, &res->Bo);
                    if (syncFence > dev->NextFenceValue ||
                        IsResourceBusyInActivePassOrRing(dev, res, TRUE)) {
                        (void)Vc7UmdEndPass(dev);
                    }
                    UINT32 stageGpuVa = 0u;
                    UINT8 *stagePtr   = SUCCEEDED(Vc7UmdEnsurePacketHeadroom(dev, 1u))
                        ? Vc7UmdArenaAlloc(dev, (UINT32)totalStage, 64u, &stageGpuVa)
                        : NULL;
                    if (stagePtr) {
                        const UINT8 *srcBytes = (const UINT8 *)pSysMemUP;
                        UINT32 srcRp          = (RowPitch >= rowBytes) ? RowPitch : rowBytes;
                        for (UINT32 y = 0u; y < mhTfu; ++y) {
                            memcpy(stagePtr + (SIZE_T)y * stagePitch,
                                   srcBytes + (SIZE_T)y * srcRp,
                                   rowBytes);
                        }
                        DrawWcBarrier();

                        UINT32 iocFmt = 3u + (slTfu->Tiling - VC7_TILING_LINEARTILE);
                        VC7_CMD_PACKET pkt;
                        memset(&pkt, 0, sizeof(pkt));
                        pkt.Opcode                     = Vc7CmdTfuBlit;
                        pkt.Flags                      = 0u;
                        pkt.SizeBytes                  = sizeof(pkt);
                        pkt.u.TfuBlit.SrcGpuVa         = stageGpuVa;
                        pkt.u.TfuBlit.DstGpuVa         = res->Bo.GpuVa + sliceOff;
                        pkt.u.TfuBlit.WidthPx          = mwTfu;
                        pkt.u.TfuBlit.HeightPx         = mhTfu;
                        pkt.u.TfuBlit.SrcPitchBytes    = stagePitch;
                        pkt.u.TfuBlit.DstPitchBytes    = rowBytes;
                        pkt.u.TfuBlit.IcfgFormat       = 0u;
                        pkt.u.TfuBlit.IocFormat        = (iocFmt << 12) | (slTfu->PaddedHeightUifBlocks << 16);
                        pkt.u.TfuBlit.DstBytesOverride = slTfu->SizeBytes;
                        if (SUCCEEDED(Vc7UmdAppendPacket(dev, &pkt))) {
                            res->LastWriteFence   = dev->NextFenceValue + 1ull;
                            res->GpuModifiedUif   = TRUE;
                            dev->DirtyFlags      |= Vc7UmdDirtyFlagsForResource(res);
                            if (dev->TraceEnabled) {
                                Vc7UmdTraceIncTextureUploads(dev);
                            }
                            return;
                        }
                    }
                }
            }
        }
    }

    if (syncFence > doneFence) {
        (void)Vc7UmdWaitFenceValue(dev, syncFence);
    }

    if (res->RuntimeSand128Active) {
        Vc7UmdClearSandRuntimeTag(dev, res);
    }
    if (res->LinearBoStaleFromUif) {
        if (pDstBox != NULL) {
            (void)Vc7UmdSyncStaleLinearYuvFromUif(dev, res);
            if (res->LastWriteFence > 0ull) {
                (void)Vc7UmdWaitFenceValue(dev, res->LastWriteFence);
            }
        } else {
            res->LinearBoStaleFromUif = FALSE;
        }
    }
    if (res->DxgiFormat == DXGI_FORMAT_YUY2 && res->Plane1OffsetBytes > 0u) {
        res->Yuy2ScanoutDirty = TRUE;
    }

    BOOL usedHwTfuUpload = FALSE;
    if (tryHwTfuUpload) {
        const UINT32 cpp        = res->Layout.Cpp;
        const UINT32 rowBytes   = res->Width * cpp;
        const UINT32 stagePitch = AlignUp32(rowBytes, 64u);
        const UINT64 stageBytes = (UINT64)stagePitch * (UINT64)res->Height;
        VC7_UMD_BO stageBo;
        memset(&stageBo, 0, sizeof(stageBo));
        if (SUCCEEDED(Vc7UmdBoCreate(dev, stageBytes, Vc7TierWriteCombined, 0u, TRUE, FALSE, &stageBo)) &&
            stageBo.CpuPtr != NULL &&
            SUCCEEDED(Vc7UmdEnsureBoResident(dev, &res->Bo))) {
            const UINT8 *srcBytesPtr = (const UINT8 *)pSysMemUP;
            UINT8 *dstBytesPtr       = (UINT8 *)stageBo.CpuPtr;
            const UINT32 copyRows    = (boxH < res->Height) ? boxH : res->Height;
            if (RowPitch == stagePitch && stagePitch == rowBytes) {
                memcpy(dstBytesPtr, srcBytesPtr, (SIZE_T)stagePitch * copyRows);
            } else {
                const UINT32 srcStep = (RowPitch >= rowBytes) ? RowPitch : rowBytes;
                for (UINT32 y = 0u; y < copyRows; ++y) {
                    memcpy(dstBytesPtr + (SIZE_T)y * stagePitch,
                           srcBytesPtr + (SIZE_T)y * srcStep,
                           rowBytes);
                }
            }
            if (copyRows < res->Height) {
                memset(dstBytesPtr + (SIZE_T)copyRows * stagePitch,
                       0,
                       (SIZE_T)(res->Height - copyRows) * stagePitch);
            }
            DrawWcBarrier();

            if (dev->ActivePass.Active &&
                dev->Ring[dev->CurRingSlot].PacketCount + 2u >= VC7_CMD_MAX_PACKETS) {
                (void)Vc7UmdEndPass(dev);
            }
            const VC7_IMAGE_SLICE *dstSl = &res->Layout.Slices[0];
            const UINT32 iocFmt          = 3u + (dstSl->Tiling - VC7_TILING_LINEARTILE);
            const UINT32 iocStride       = (dstSl->Tiling >= VC7_TILING_UIF_NO_XOR)
                ? dstSl->PaddedHeightUifBlocks : 0u;
            const UINT32 icfgFmt         = (cpp == 4u) ? 0u : ((cpp == 2u) ? ((16u << 16) | 1u) : 1u);

            VC7_CMD_PACKET pkt;
            memset(&pkt, 0, sizeof(pkt));
            pkt.Opcode                     = Vc7CmdTfuBlit;
            pkt.SizeBytes                  = sizeof(pkt);
            pkt.u.TfuBlit.SrcGpuVa         = stageBo.GpuVa;
            pkt.u.TfuBlit.DstGpuVa         = res->Bo.GpuVa;
            pkt.u.TfuBlit.WidthPx          = res->Width;
            pkt.u.TfuBlit.HeightPx         = res->Height;
            pkt.u.TfuBlit.SrcPitchBytes    = (stagePitch / cpp) * 4u;
            pkt.u.TfuBlit.DstPitchBytes    = res->Width * 4u;
            pkt.u.TfuBlit.IcfgFormat       = icfgFmt;
            pkt.u.TfuBlit.IocFormat        = (iocFmt << 12) | (iocStride << 16);
            pkt.u.TfuBlit.SrcBytesOverride = (cpp < 4u)
                ? ((UINT64)(res->Height - 1u) * (UINT64)stagePitch + (UINT64)rowBytes)
                : 0ull;
            pkt.u.TfuBlit.DstBytesOverride = dstSl->SizeBytes;
            if (SUCCEEDED(Vc7UmdAppendPacket(dev, &pkt))) {
                UINT64 pf             = dev->NextFenceValue + 1ull;
                res->LastWriteFence   = pf;
                res->GpuModifiedUif   = TRUE;
                dev->DirtyFlags      |= Vc7UmdDirtyFlagsForResource(res);
                Vc7UmdBoReleasePooled(dev, &stageBo, 0u, pf);
                usedHwTfuUpload       = TRUE;
                if (dev->TraceEnabled) {
                    Vc7UmdTraceIncTextureUploads(dev);
                }
            } else {
                Vc7UmdBoReleasePooled(dev, &stageBo, 0u, 0ull);
            }
        } else if (stageBo.hAllocation) {
            Vc7UmdBoReleasePooled(dev, &stageBo, 0u, 0ull);
        }
    }

    if (!usedHwTfuUpload && res->UifShadow == NULL && FAILED(LockBoLocal(dev, &res->Bo))) {
        /* Shareable Segment-1 surfaces have CpuVisible=0:
         * Fast Path (BD-01): Sub-allocate only the updated sub-box directly from the persistent
         * WC ring Arena (0 syscalls, 0 BO churn) and pipeline TFU DMA without stalling the GPU. */
        if (!isBuf && res->IsLinear && res->SizeBytes > 0ull) {
            UINT32 mipsFast  = (res->MipLevels > 0u) ? res->MipLevels : 1u;
            UINT32 mipFast   = DstSubresource % mipsFast;
            UINT32 layerFast = DstSubresource / mipsFast;
            UINT32 mwFast    = MinifyDim(res->Width, mipFast);
            UINT32 mhFast    = MinifyDim(res->Height, mipFast);
            UINT32 fx0       = pDstBox ? (UINT32)((pDstBox->left   > 0) ? pDstBox->left   : 0) : 0u;
            UINT32 fy0       = pDstBox ? (UINT32)((pDstBox->top    > 0) ? pDstBox->top    : 0) : 0u;
            UINT32 fx1       = pDstBox ? (UINT32)((pDstBox->right  > 0) ? pDstBox->right  : 0) : mwFast;
            UINT32 fy1       = pDstBox ? (UINT32)((pDstBox->bottom > 0) ? pDstBox->bottom : 0) : mhFast;
            if (fx1 > mwFast) fx1 = mwFast;
            if (fy1 > mhFast) fy1 = mhFast;

            if (fx0 < fx1 && fy0 < fy1 && dev->RingInitialized) {
                UINT32 fbw = fx1 - fx0;
                UINT32 fbh = fy1 - fy0;
                const UINT8 *srcSliceFast = (const UINT8 *)pSysMemUP;

                if (Vc7UmdIsPlanarYuvFormat(res->DxgiFormat)) {
                    UINT32 plane0Bpp  = (res->DxgiFormat == DXGI_FORMAT_P010) ? 2u : 1u;
                    UINT32 p0RowBytes = fbw * plane0Bpp;
                    UINT32 p0DstXOff  = fx0 * plane0Bpp;
                    UINT32 p1W        = fbw / 2u;
                    UINT32 p1H        = fbh / 2u;
                    UINT32 p1RowBytes = p1W * (plane0Bpp * 2u);
                    UINT32 p1DstXOff  = (fx0 / 2u) * (plane0Bpp * 2u);
                    if (((fx0 | fbw | fy0 | fbh) & 1u) == 0u &&
                        ((p0RowBytes | p0DstXOff | p1RowBytes | p1DstXOff |
                          res->RowPitch | res->Plane1PitchBytes) & 3u) == 0u &&
                        p0RowBytes > 0u && p1RowBytes > 0u && p1H > 0u) {
                        UINT32 yStagePitch  = AlignUp32(p0RowBytes, 64u);
                        UINT32 uvStagePitch = AlignUp32(p1RowBytes, 64u);
                        UINT64 yStageBytes  = AlignUp64((UINT64)yStagePitch * fbh, 64ull);
                        UINT64 totalStage   = yStageBytes + (UINT64)uvStagePitch * p1H;
                        if (totalStage <= 16ull * 1024ull * 1024ull &&
                            SUCCEEDED(Vc7UmdEnsurePacketHeadroom(dev, 2u))) {
                            UINT32 stageGpuVa = 0u;
                            UINT8 *stagePtr   = Vc7UmdArenaAlloc(dev, (UINT32)totalStage, 64u, &stageGpuVa);
                            if (stagePtr) {
                                UINT32 srcRp = (RowPitch >= p0RowBytes) ? RowPitch : p0RowBytes;
                                for (UINT32 y = 0u; y < fbh; ++y) {
                                    memcpy(stagePtr + (SIZE_T)y * yStagePitch, srcSliceFast + (SIZE_T)y * srcRp, p0RowBytes);
                                }
                                const UINT8 *srcUV = srcSliceFast + (SIZE_T)fbh * srcRp;
                                UINT8 *dstUV       = stagePtr + (SIZE_T)yStageBytes;
                                for (UINT32 y = 0u; y < p1H; ++y) {
                                    memcpy(dstUV + (SIZE_T)y * uvStagePitch, srcUV + (SIZE_T)y * srcRp, p1RowBytes);
                                }
                                DrawWcBarrier();

                                UINT64 sliceBase = (UINT64)layerFast * (UINT64)res->DepthPitch;
                                VC7_CMD_PACKET pktY, pktUV;
                                memset(&pktY, 0, sizeof(pktY));
                                pktY.Opcode                  = Vc7CmdTfuBlit;
                                pktY.SizeBytes               = sizeof(pktY);
                                pktY.u.TfuBlit.SrcGpuVa      = stageGpuVa;
                                pktY.u.TfuBlit.DstGpuVa      = res->Bo.GpuVa + sliceBase + (UINT64)fy0 * res->RowPitch + p0DstXOff;
                                pktY.u.TfuBlit.WidthPx       = p0RowBytes / 4u;
                                pktY.u.TfuBlit.HeightPx      = fbh;
                                pktY.u.TfuBlit.SrcPitchBytes = yStagePitch;
                                pktY.u.TfuBlit.DstPitchBytes = res->RowPitch;

                                memset(&pktUV, 0, sizeof(pktUV));
                                pktUV.Opcode                  = Vc7CmdTfuBlit;
                                pktUV.SizeBytes               = sizeof(pktUV);
                                pktUV.u.TfuBlit.SrcGpuVa      = (UINT64)stageGpuVa + yStageBytes;
                                pktUV.u.TfuBlit.DstGpuVa      = res->Bo.GpuVa + sliceBase + res->Plane1OffsetBytes +
                                                                (UINT64)(fy0 / 2u) * res->Plane1PitchBytes + p1DstXOff;
                                pktUV.u.TfuBlit.WidthPx       = p1RowBytes / 4u;
                                pktUV.u.TfuBlit.HeightPx      = p1H;
                                pktUV.u.TfuBlit.SrcPitchBytes = uvStagePitch;
                                pktUV.u.TfuBlit.DstPitchBytes = res->Plane1PitchBytes;

                                if (SUCCEEDED(Vc7UmdAppendPacket(dev, &pktY)) &&
                                    SUCCEEDED(Vc7UmdAppendPacket(dev, &pktUV))) {
                                    res->LastWriteFence = dev->NextFenceValue + 1ull;
                                    res->ShadowUifDirty = TRUE;
                                    dev->DirtyFlags    |= VC7_DIRTY_SRV;
                                    if (dev->TraceEnabled) {
                                        Vc7UmdTraceIncTextureUploads(dev);
                                    }
                                    return;
                                }
                            }
                        }
                    }
                } else {
                    UINT32 blockBytes = 0u;
                    BOOL isBc         = IsBcDxgiFormatLocal(res->DxgiFormat, &blockBytes);
                    UINT32 bpp        = isBc ? 0u : Vc7UmdDxgiFormatBpp(res->DxgiFormat);
                    if (!isBc && bpp == 0u) bpp = 4u;
                    UINT64 subOff = 0ull;
                    UINT32 dstRp  = 0u;
                    ComputeLinearSubInfoLocal(res, mipFast, layerFast, &subOff, &dstRp, NULL);
                    UINT32 rows     = isBc ? ((fbh + 3u) / 4u) : fbh;
                    UINT32 rowBytes = isBc ? (((fbw + 3u) / 4u) * blockBytes) : (fbw * bpp);
                    UINT32 xByteOff = isBc ? ((fx0 / 4u) * blockBytes) : (fx0 * bpp);
                    UINT32 yRowOff  = isBc ? (fy0 / 4u) : fy0;
                    if (rows > 0u && rowBytes > 0u && ((rowBytes | xByteOff | dstRp) & 3u) == 0u) {
                        UINT32 stagePitch = AlignUp32(rowBytes, 64u);
                        UINT64 totalStage = (UINT64)stagePitch * rows;
                        if (totalStage <= 16ull * 1024ull * 1024ull &&
                            SUCCEEDED(Vc7UmdEnsurePacketHeadroom(dev, 1u))) {
                            UINT32 stageGpuVa = 0u;
                            UINT8 *stagePtr   = Vc7UmdArenaAlloc(dev, (UINT32)totalStage, 64u, &stageGpuVa);
                            if (stagePtr) {
                                UINT32 srcRp = (RowPitch >= rowBytes) ? RowPitch : rowBytes;
                                for (UINT32 y = 0u; y < rows; ++y) {
                                    memcpy(stagePtr + (SIZE_T)y * stagePitch, srcSliceFast + (SIZE_T)y * srcRp, rowBytes);
                                }
                                DrawWcBarrier();

                                VC7_CMD_PACKET pkt;
                                memset(&pkt, 0, sizeof(pkt));
                                pkt.Opcode                  = Vc7CmdTfuBlit;
                                pkt.SizeBytes               = sizeof(pkt);
                                pkt.u.TfuBlit.SrcGpuVa      = stageGpuVa;
                                pkt.u.TfuBlit.DstGpuVa      = res->Bo.GpuVa + subOff + (UINT64)yRowOff * dstRp + xByteOff;
                                pkt.u.TfuBlit.WidthPx       = rowBytes / 4u;
                                pkt.u.TfuBlit.HeightPx      = rows;
                                pkt.u.TfuBlit.SrcPitchBytes = stagePitch;
                                pkt.u.TfuBlit.DstPitchBytes = dstRp;
                                if (SUCCEEDED(Vc7UmdAppendPacket(dev, &pkt))) {
                                    res->LastWriteFence = dev->NextFenceValue + 1ull;
                                    res->ShadowUifDirty = TRUE;
                                    dev->DirtyFlags    |= VC7_DIRTY_SRV;
                                    if (dev->TraceEnabled) {
                                        Vc7UmdTraceIncTextureUploads(dev);
                                    }
                                    return;
                                }
                            }
                        }
                    }
                }
            }

            UINT64 tmpBytes = (res->SizeBytes + 4095ull) & ~4095ull;
            VC7_UMD_RESOURCE tmpRes;
            memset(&tmpRes, 0, sizeof(tmpRes));
            tmpRes.Magic     = VC7_UMD_RESOURCE_MAGIC;
            tmpRes.IsLinear  = TRUE;
            tmpRes.SizeBytes = tmpBytes;
            if (SUCCEEDED(Vc7UmdBoCreate(dev, tmpBytes, Vc7TierWriteCombined, 0u, TRUE, TRUE, &tmpRes.Bo)) &&
                tmpRes.Bo.CpuPtr) {
                tmpRes.ActiveGpuVa = tmpRes.Bo.GpuVa;
                if (pDstBox != NULL && (tmpBytes & 3ull) == 0ull) {
                    (void)TfuCopyLinearBytes(dev, &tmpRes, 0ull, res, 0ull, (res->SizeBytes + 3ull) & ~3ull);
                    (void)Vc7UmdFlushCommandStream(dev, TRUE);
                }
                UINT32 mips  = (res->MipLevels > 0u) ? res->MipLevels : 1u;
                UINT32 mip   = DstSubresource % mips;
                UINT32 layer = DstSubresource / mips;
                UINT32 mw    = MinifyDim(res->Width, mip);
                UINT32 mh    = MinifyDim(res->Height, mip);
                UINT32 bx0   = pDstBox ? (UINT32)((pDstBox->left > 0) ? pDstBox->left : 0) : 0u;
                UINT32 by0   = pDstBox ? (UINT32)((pDstBox->top  > 0) ? pDstBox->top  : 0) : 0u;
                UINT32 bx1   = pDstBox ? (UINT32)((pDstBox->right  > 0) ? pDstBox->right  : 0) : mw;
                UINT32 by1   = pDstBox ? (UINT32)((pDstBox->bottom > 0) ? pDstBox->bottom : 0) : mh;
                if (bx1 > mw) bx1 = mw;
                if (by1 > mh) by1 = mh;
                if (bx0 < bx1 && by0 < by1) {
                    UINT32 bw = bx1 - bx0;
                    UINT32 bh = by1 - by0;
                    const UINT8 *srcSlice = (const UINT8 *)pSysMemUP;
                    if (Vc7UmdIsPlanarYuvFormat(res->DxgiFormat)) {
                        UINT32 plane0Bpp  = (res->DxgiFormat == DXGI_FORMAT_P010) ? 2u : 1u;
                        UINT64 sliceBase  = (UINT64)layer * (UINT64)res->DepthPitch;
                        UINT32 p0RowBytes = bw * plane0Bpp;
                        UINT32 srcRp      = (RowPitch >= p0RowBytes) ? RowPitch : p0RowBytes;
                        UINT8 *dstY       = (UINT8 *)tmpRes.Bo.CpuPtr + sliceBase +
                                            (SIZE_T)by0 * res->RowPitch + (SIZE_T)bx0 * plane0Bpp;
                        for (UINT32 y = 0u; y < bh; ++y) {
                            memcpy(dstY + (SIZE_T)y * res->RowPitch, srcSlice + (SIZE_T)y * srcRp, p0RowBytes);
                        }
                        UINT32 p1Rows     = (bh + 1u) / 2u;
                        UINT32 p1RowBytes = ((bw + 1u) / 2u) * (plane0Bpp * 2u);
                        const UINT8 *srcUV = srcSlice + (SIZE_T)bh * srcRp;
                        UINT8 *dstUV       = (UINT8 *)tmpRes.Bo.CpuPtr + sliceBase + res->Plane1OffsetBytes +
                                             (SIZE_T)(by0 / 2u) * res->Plane1PitchBytes +
                                             (SIZE_T)(bx0 / 2u) * (plane0Bpp * 2u);
                        for (UINT32 y = 0u; y < p1Rows; ++y) {
                            memcpy(dstUV + (SIZE_T)y * res->Plane1PitchBytes, srcUV + (SIZE_T)y * srcRp, p1RowBytes);
                        }
                    } else {
                        UINT32 blockBytes = 0u;
                        BOOL isBc = IsBcDxgiFormatLocal(res->DxgiFormat, &blockBytes);
                        UINT32 bpp = isBc ? 0u : Vc7UmdDxgiFormatBpp(res->DxgiFormat);
                        if (!isBc && bpp == 0u) bpp = 4u;
                        UINT64 subOff = 0ull;
                        UINT32 dstRp  = 0u;
                        ComputeLinearSubInfoLocal(res, mip, layer, &subOff, &dstRp, NULL);
                        UINT32 rows     = isBc ? ((bh + 3u) / 4u) : bh;
                        UINT32 rowBytes = isBc ? (((bw + 3u) / 4u) * blockBytes) : (bw * bpp);
                        UINT32 srcRp    = (RowPitch >= rowBytes) ? RowPitch : rowBytes;
                        UINT32 xByteOff = isBc ? ((bx0 / 4u) * blockBytes) : (bx0 * bpp);
                        UINT32 yRowOff  = isBc ? (by0 / 4u) : by0;
                        UINT8 *dstBase  = (UINT8 *)tmpRes.Bo.CpuPtr + subOff + (SIZE_T)yRowOff * dstRp + xByteOff;
                        for (UINT32 y = 0u; y < rows; ++y) {
                            memcpy(dstBase + (SIZE_T)y * dstRp, srcSlice + (SIZE_T)y * srcRp, rowBytes);
                        }
                    }
                    DrawWcBarrier();
                    (void)TfuCopyLinearBytes(dev, res, 0ull, &tmpRes, 0ull, (res->SizeBytes + 3ull) & ~3ull);
                    (void)Vc7UmdFlushCommandStream(dev, TRUE);
                    res->ShadowUifDirty = TRUE;
                    dev->DirtyFlags    |= VC7_DIRTY_SRV;
                    if (dev->TraceEnabled) {
                        Vc7UmdTraceIncTextureUploads(dev);
                    }
                }
                Vc7UmdBoDestroy(dev, &tmpRes.Bo);
            }
        }
        return;
    }

    if (isBuf) {
        if (pDstBox && (pDstBox->left < 0 || pDstBox->right <= pDstBox->left)) {
            if (!res->KeepBoLocked && res->MapRefCount == 0u) UnlockBoLocal(dev, &res->Bo);
            return;
        }
        UINT64 dstOff = pDstBox ? (UINT64)pDstBox->left : 0ull;
        UINT64 copyN  = pDstBox ? (UINT64)(pDstBox->right - pDstBox->left) : res->SizeBytes;
        if (dstOff < res->SizeBytes && copyN > 0ull) {
            if (dstOff + copyN > res->SizeBytes) copyN = res->SizeBytes - dstOff;
            if (res->ArenaRenamed) {
                (void)Vc7UmdPromoteArenaRenamedToBo(dev, res);
            }
            memcpy((UINT8 *)res->Bo.CpuPtr + dstOff, pSysMemUP, (size_t)copyN);
            if (res->CbShadow) {
                HeapFree(GetProcessHeap(), 0, res->CbShadow);
                res->CbShadow = NULL;
            }
            res->CbShadowValidBytes = 0u;
            res->ActiveAllocBytes   = 0u;
            Vc7UmdUntrackArenaRenamed(dev, res);
            res->ArenaRenamed = FALSE;
            res->ActiveGpuVa  = res->Bo.GpuVa;
            if (res->BindFlags & D3D10_DDI_BIND_CONSTANT_BUFFER) dev->DirtyFlags |= VC7_DIRTY_CB;
            if (res->BindFlags & D3D10_DDI_BIND_VERTEX_BUFFER)   dev->DirtyFlags |= VC7_DIRTY_VB;
            if (res->BindFlags & D3D10_DDI_BIND_INDEX_BUFFER)    dev->DirtyFlags |= VC7_DIRTY_IB;
        }
    } else {
        UINT32 mips  = (res->MipLevels > 0u) ? res->MipLevels : 1u;
        UINT32 mip   = DstSubresource % mips;
        UINT32 layer = DstSubresource / mips;
        UINT32 mw    = MinifyDim(res->Width, mip);
        UINT32 mh    = MinifyDim(res->Height, mip);
        UINT32 md    = (res->Dimension == D3D10DDIRESOURCE_TEXTURE3D) ? MinifyDim(res->Depth, mip) : 1u;

        UINT32 bx0 = pDstBox ? (UINT32)((pDstBox->left > 0) ? pDstBox->left : 0) : 0u;
        UINT32 by0 = pDstBox ? (UINT32)((pDstBox->top  > 0) ? pDstBox->top  : 0) : 0u;
        UINT32 bx1 = pDstBox ? (UINT32)((pDstBox->right  > 0) ? pDstBox->right  : 0) : mw;
        UINT32 by1 = pDstBox ? (UINT32)((pDstBox->bottom > 0) ? pDstBox->bottom : 0) : mh;
        UINT32 bz0 = (res->Dimension == D3D10DDIRESOURCE_TEXTURE3D && pDstBox)
            ? (UINT32)((pDstBox->front > 0) ? pDstBox->front : 0) : 0u;
        UINT32 bz1 = (res->Dimension == D3D10DDIRESOURCE_TEXTURE3D && pDstBox)
            ? (UINT32)((pDstBox->back  > 0) ? pDstBox->back  : 0) : md;
        if (bx1 > mw) bx1 = mw;
        if (by1 > mh) by1 = mh;
        if (bz1 > md) bz1 = md;

        if (bx0 < bx1 && by0 < by1 && bz0 < bz1) {
            UINT32 bw = bx1 - bx0;
            UINT32 bh = by1 - by0;
            UINT32 numZ = (res->Dimension == D3D10DDIRESOURCE_TEXTURE3D) ? (bz1 - bz0) : 1u;
            for (UINT32 zi = 0u; !usedHwTfuUpload && zi < numZ; ++zi) {
                UINT32 curLayer = (res->Dimension == D3D10DDIRESOURCE_TEXTURE3D) ? (bz0 + zi) : layer;
                const UINT8 *srcSlice = (const UINT8 *)pSysMemUP +
                    ((res->Dimension == D3D10DDIRESOURCE_TEXTURE3D) ? ((SIZE_T)zi * DepthPitch) : 0u);
                if (!res->IsLinear) {
                    VOID *uifDst = (res->UifShadow != NULL) ? (VOID *)res->UifShadow : res->Bo.CpuPtr;
                    if (!res->UifShadow) {
                        res->HasUnshadowedCpuData = TRUE;
                    }
                    if (res->BcFormat != (VC7_BC_FORMAT)0) {
                        if (bx0 == 0u && by0 == 0u && bw == mw && bh == mh) {
                            (void)Vc7V3dTranscodeBcToTiledUif(
                                uifDst, &res->Layout, mip, curLayer,
                                res->BcFormat, srcSlice, RowPitch);
                        }
                    } else if (bx0 == 0u && by0 == 0u && bw == mw && bh == mh) {
                        Vc7V3dUploadTiledLayer(uifDst, &res->Layout, mip, curLayer, srcSlice, RowPitch);
                    } else {
                        /* Sub-rectangle NEON UIF store (cached UifShadow for active atlases!) */
                        const VC7_IMAGE_SLICE *sl = &res->Layout.Slices[mip];
                        UINT32 sliceStride = res->Layout.Is3D ? sl->SizeBytes : res->Layout.LayerStrideBytes;
                        SIZE_T sliceOff = (SIZE_T)sl->Offset + (SIZE_T)curLayer * sliceStride;
                        if (sl->Tiling == VC7_TILING_RASTER) {
                            UINT8 *dBase = (UINT8 *)uifDst + sliceOff +
                                           (SIZE_T)by0 * sl->Stride + (SIZE_T)bx0 * res->Layout.Cpp;
                            UINT32 rowB = bw * res->Layout.Cpp;
                            for (UINT32 y = 0u; y < bh; ++y) {
                                memcpy(dBase + (SIZE_T)y * sl->Stride, srcSlice + (SIZE_T)y * RowPitch, rowB);
                            }
                        } else {
                            struct vc7_mesa_pipe_box box = {
                                (int32_t)bx0, (int32_t)bw,
                                (int32_t)by0, (int32_t)bh,
                                0, 1
                            };
                            v3d_store_tiled_image(
                                (UINT8 *)uifDst + sliceOff,
                                sl->Stride,
                                (void *)srcSlice,
                                RowPitch,
                                (int)sl->Tiling,
                                (int)res->Layout.Cpp,
                                sl->PaddedHeight,
                                &box);
                        }
                    }
                    if (res->UifShadow != NULL) {
                        ExpandUifShadowDirtyBox(res, bx0, by0, bx1, by1);
                        Vc7UmdLinkDirtyUifShadow(dev, res);
                    }
                } else if (Vc7UmdIsPlanarYuvFormat(res->DxgiFormat)) {
                    UINT32 plane0Bpp = (res->DxgiFormat == DXGI_FORMAT_P010) ? 2u : 1u;
                    UINT64 sliceBase = (UINT64)curLayer * (UINT64)res->DepthPitch;
                    UINT32 p0RowBytes = bw * plane0Bpp;
                    UINT32 srcRp = (RowPitch >= p0RowBytes) ? RowPitch : p0RowBytes;
                    UINT8 *dstY = (UINT8 *)res->Bo.CpuPtr + sliceBase +
                                  (SIZE_T)by0 * res->RowPitch + (SIZE_T)bx0 * plane0Bpp;
                    for (UINT32 y = 0u; y < bh; ++y) {
                        memcpy(dstY + (SIZE_T)y * res->RowPitch, srcSlice + (SIZE_T)y * srcRp, p0RowBytes);
                    }
                    UINT32 p1Rows = (bh + 1u) / 2u;
                    UINT32 p1RowBytes = ((bw + 1u) / 2u) * (plane0Bpp * 2u);
                    const UINT8 *srcUV = srcSlice + (SIZE_T)bh * srcRp;
                    UINT8 *dstUV = (UINT8 *)res->Bo.CpuPtr + sliceBase + res->Plane1OffsetBytes +
                                   (SIZE_T)(by0 / 2u) * res->Plane1PitchBytes +
                                   (SIZE_T)(bx0 / 2u) * (plane0Bpp * 2u);
                    for (UINT32 y = 0u; y < p1Rows; ++y) {
                        memcpy(dstUV + (SIZE_T)y * res->Plane1PitchBytes, srcUV + (SIZE_T)y * srcRp, p1RowBytes);
                    }
                    res->ShadowUifDirty = TRUE;
                    dev->DirtyFlags    |= VC7_DIRTY_SRV;
                } else {
                    UINT32 blockBytes = 0u;
                    BOOL isBc = IsBcDxgiFormatLocal(res->DxgiFormat, &blockBytes);
                    UINT32 bpp = isBc ? 0u : Vc7UmdDxgiFormatBpp(res->DxgiFormat);
                    if (!isBc && bpp == 0u) bpp = 4u;
                    UINT64 subOff = 0ull;
                    UINT32 dstRp = 0u;
                    ComputeLinearSubInfoLocal(res, mip, curLayer, &subOff, &dstRp, NULL);
                    UINT32 rows = isBc ? ((bh + 3u) / 4u) : bh;
                    UINT32 rowBytes = isBc ? (((bw + 3u) / 4u) * blockBytes) : (bw * bpp);
                    UINT32 srcRp = (RowPitch >= rowBytes) ? RowPitch : rowBytes;
                    UINT32 xByteOff = isBc ? ((bx0 / 4u) * blockBytes) : (bx0 * bpp);
                    UINT32 yRowOff  = isBc ? (by0 / 4u) : by0;
                    UINT8 *dstBase = (UINT8 *)res->Bo.CpuPtr + subOff + (SIZE_T)yRowOff * dstRp + xByteOff;
                    for (UINT32 y = 0u; y < rows; ++y) {
                        memcpy(dstBase + (SIZE_T)y * dstRp, srcSlice + (SIZE_T)y * srcRp, rowBytes);
                    }
                    res->ShadowUifDirty = TRUE;
                    dev->DirtyFlags    |= VC7_DIRTY_SRV;
                }
            }
            if (!usedHwTfuUpload && dev->TraceEnabled) {
                Vc7UmdTraceIncTextureUploads(dev);
            }
        }
    }

    if (!usedHwTfuUpload && res->UifShadow == NULL) {
        DrawWcBarrier();
    }
    if (!usedHwTfuUpload && res->Bo.Tier == Vc7TierCachedReadback) {
        res->CpuCacheDirty    = TRUE;
        res->DirtySubresource = 0xFFFFFFFFu;
    }
    if (!usedHwTfuUpload && !res->IsPrimary && !res->IsShared && res->Bo.SizeBytes <= (16ull * 1024ull * 1024ull)) {
        res->KeepBoLocked = TRUE;
    }
    if (!res->KeepBoLocked && res->MapRefCount == 0u) {
        UnlockBoLocal(dev, &res->Bo);
    }
}

extern "C" VOID APIENTRY Vc7ResourceUpdateSubresourceUP10(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hDstResource, UINT DstSubresource,
    _In_opt_ CONST D3D10_DDI_BOX *pDstBox, _In_ CONST VOID *pSysMemUP,
    UINT RowPitch, UINT DepthPitch)
{
    Vc7ResourceUpdateSubresourceUP11_1(hDevice, hDstResource, DstSubresource, pDstBox,
                                       pSysMemUP, RowPitch, DepthPitch, 0u);
}

extern "C" VOID APIENTRY Vc7GenMips(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HSHADERRESOURCEVIEW hView)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_SRV *srv    = (VC7_UMD_SRV *)hView.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC ||
        !srv || srv->Magic != VC7_UMD_SRV_MAGIC || !srv->Resource) {
        return;
    }

    VC7_UMD_RESOURCE *res = srv->Resource;
    if (res->MipLevels <= 1u) {
        return;
    }

    UINT32 firstLayer = srv->FirstArraySlice;
    UINT32 layerEnd   = firstLayer + srv->ArraySize;
    if (layerEnd > res->ArraySize) layerEnd = res->ArraySize;
    UINT32 mipEnd = srv->MostDetailedMip + srv->MipLevels;
    if (mipEnd > res->MipLevels) mipEnd = res->MipLevels;
    if (firstLayer >= layerEnd || srv->MostDetailedMip + 1u >= mipEnd) {
        return;
    }

    /* Pre-warm QtsBo once for the largest destination mip (MostDetailedMip + 1) */
    UINT32 m1W = MinifyDim(res->Width, srv->MostDetailedMip + 1u);
    UINT32 m1H = MinifyDim(res->Height, srv->MostDetailedMip + 1u);
    if (!EnsureQtsCapacity(dev, EstimateQtsBytes(m1W, m1H, 1u, 1u))) {
        return;
    }

    for (UINT32 l = firstLayer; l < layerEnd; ++l) {
        for (UINT32 m = srv->MostDetailedMip + 1u; m < mipEnd; ++m) {
            UINT32 srcSub = l * res->MipLevels + (m - 1u);
            UINT32 dstSub = l * res->MipLevels + m;
            (void)Vc7UmdGpuBlitSubresource(
                dev, res, dstSub, NULL, res, srcSub, NULL,
                DXGI_DDI_MODE_ROTATION_IDENTITY, TRUE, FALSE);
        }
    }
}

extern "C" VOID APIENTRY Vc7SrvReadAfterWriteHazard(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HSHADERRESOURCEVIEW hView, D3D10DDI_HRESOURCE hResource)
{
    (void)hView;
    VC7_UMD_DEVICE *dev   = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_RESOURCE *res = (VC7_UMD_RESOURCE *)hResource.pDrvPrivate;
    if (dev && dev->Magic == VC7_UMD_DEVICE_MAGIC && res && res->Magic == VC7_UMD_RESOURCE_MAGIC) {
        Vc7UmdEndPassIfReferencing(dev, res);
    }
}

extern "C" VOID APIENTRY Vc7ResourceReadAfterWriteHazard(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hResource)
{
    VC7_UMD_DEVICE *dev   = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_RESOURCE *res = (VC7_UMD_RESOURCE *)hResource.pDrvPrivate;
    if (dev && dev->Magic == VC7_UMD_DEVICE_MAGIC && res && res->Magic == VC7_UMD_RESOURCE_MAGIC) {
        Vc7UmdEndPassIfReferencing(dev, res);
    }
}
