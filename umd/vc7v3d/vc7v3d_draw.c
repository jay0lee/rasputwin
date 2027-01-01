/*
 * RasPutWin - V3D 7.1.6 (ver=71) Hardware BCL/RCL/TMU/Uniform/CSD Emitter (vc7v3d_draw.c)
 *
 * Uses Mesa 26.3.2 MIT-generated v3d_packet_v71_pack.h, v3d_tiling.c (NEON UIF),
 * and v3d_csd.h to pack bit-exact V3D 7.1.6 command lists for vc7km.sys Node 0.
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: MIT
 */

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

#include "vc7v3d.h"
#include "../../drivers/vc7km/vc7_drm_cmd.h"

#include <stdlib.h>
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <math.h>

/* Direct 32-bit GPU VA packing hooks for v3d_packet_v71_pack.h */
typedef struct _VC7_PACK_DUMMY {
    uint32_t Unused;
} VC7_PACK_DUMMY;

static volatile LONG g_Vc7V3dHasDrawIndex = 0;

void
Vc7V3dSetDeviceIdent(uint32_t Core0Ident0, uint32_t Core0Ident1, uint32_t HubIdent3)
{
    uint32_t major = (Core0Ident0 >> 24) & 0xffu;
    uint32_t minor = Core0Ident1 & 0xfu;
    uint32_t ver   = (Core0Ident0 != 0u) ? (major * 10u + minor) : 71u;
    uint32_t rev   = (HubIdent3 >> 8) & 0xffu;
    /* Per Mesa v3d_device_has_draw_index(): BCM2712 D0 (V3D 7.1.10, rev >= 10)
     * added cs/vs basevertex & drawindex fields to GL_SHADER_STATE_RECORD,
     * requiring GL_SHADER_STATE_RECORD_DRAW_INDEX. */
    LONG hasDrawIndex = (ver > 71u || (ver == 71u && rev >= 10u)) ? 1L : 0L;
    InterlockedExchange(&g_Vc7V3dHasDrawIndex, hasDrawIndex);
}

bool
Vc7V3dHasDrawIndex(void)
{
    return (InterlockedCompareExchange(&g_Vc7V3dHasDrawIndex, 0L, 0L) != 0L);
}

typedef uint32_t __gen_address_type;
typedef VC7_PACK_DUMMY __gen_user_data;

static inline uint32_t
__gen_address_offset(const __gen_address_type *addr)
{
    return *addr;
}

static inline void
__gen_emit_reloc(__gen_user_data *data, const __gen_address_type *addr)
{
    (void)data;
    (void)addr;
}

#define V3D_VERSION 71
#include "util/u_math.h"
#include "util/half_float.h"
#include "util/bitpack_helpers.h"
#include "gallium/include/pipe/p_state.h"
#include "broadcom/common/v3d_tiling.h"
#include "broadcom/common/v3d_csd.h"
#include "broadcom/common/v3d_util.h"
#include "broadcom/compiler/v3d_compiler.h"
#include "broadcom/cle/v3d_packet_v71_pack.h"

/* Win32 futex implementation for Mesa util/simple_mtx.c (Synchronization.lib) */
int
futex_wake(uint32_t *addr, int32_t count)
{
    if (count == 1) {
        WakeByAddressSingle(addr);
    } else {
        WakeByAddressAll(addr);
    }
    return 0;
}

int
futex_wait(uint32_t *addr, int32_t value, const struct timespec *timeout)
{
    DWORD ms = INFINITE;
    if (timeout != NULL) {
        int64_t totalMs = (int64_t)timeout->tv_sec * 1000LL + (int64_t)(timeout->tv_nsec / 1000000L);
        if (totalMs < 0) totalMs = 0;
        if (totalMs > 0x7FFFFFFFLL) totalMs = 0x7FFFFFFFLL;
        ms = (DWORD)totalMs;
    }
    return WaitOnAddress(addr, &value, sizeof(value), ms) ? 0 : -1;
}

/* Win32 vasprintf/asprintf shims for Mesa broadcom/compiler/vir.c */
int
vasprintf(char **strp, const char *fmt, va_list ap)
{
    va_list ap2;
    va_copy(ap2, ap);
    int len = _vscprintf(fmt, ap2);
    va_end(ap2);
    if (len < 0) {
        *strp = NULL;
        return -1;
    }
    char *buf = (char *)malloc((size_t)len + 1u);
    if (!buf) {
        *strp = NULL;
        return -1;
    }
    int r = vsnprintf(buf, (size_t)len + 1u, fmt, ap);
    *strp = buf;
    return r;
}

int
asprintf(char **strp, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int r = vasprintf(strp, fmt, ap);
    va_end(ap);
    return r;
}

/* Convenience macro matching Mesa's cl_emit() into a raw byte cursor */
#define VC7_PACK(dst_ptr, pkt_name, var_name)                                   \
    for (struct V3D71_##pkt_name var_name = { V3D71_##pkt_name##_header },      \
         *_vc7_once = &var_name;                                                \
         _vc7_once != NULL;                                                     \
         V3D71_##pkt_name##_pack(NULL, (dst_ptr), &var_name),                   \
         _vc7_once = NULL)

#define VC7_EMIT(buf_ptr, pos_var, cap_val, pkt_name, var_name)                 \
    for (struct V3D71_##pkt_name var_name = { V3D71_##pkt_name##_header },      \
         *_vc7_once = ((pos_var) + V3D71_##pkt_name##_length <= (cap_val)) ? &var_name : NULL; \
         _vc7_once != NULL;                                                     \
         V3D71_##pkt_name##_pack(NULL, (buf_ptr) + (pos_var), &var_name),       \
         (pos_var) += V3D71_##pkt_name##_length,                                \
         _vc7_once = NULL)

/* =========================================================================
 * Arena Allocator
 * ========================================================================= */

uint8_t *
Vc7V3dArenaAlloc(
    VC7_GPU_ARENA *Arena,
    uint32_t Bytes,
    uint32_t Align,
    uint32_t *OutGpuVa
)
{
    uint32_t aligned;
    if (!Arena || !Arena->CpuBase || Bytes == 0) {
        return NULL;
    }
    if (Align < 1) Align = 1;
    aligned = (Arena->Offset + (Align - 1u)) & ~(Align - 1u);
    if (aligned > Arena->Capacity || Bytes > (Arena->Capacity - aligned)) {
        return NULL;
    }
    Arena->Offset = aligned + Bytes;
    if (OutGpuVa) {
        *OutGpuVa = Arena->GpuVaBase + aligned;
    }
    return Arena->CpuBase + aligned;
}

/* =========================================================================
 * Format Helpers
 * ========================================================================= */

static uint32_t
Vc7FormatCpp(VC7_PIXEL_FORMAT Fmt)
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
    case VC7_FMT_D16_UNORM:
    case VC7_FMT_R16_FLOAT:
    case VC7_FMT_R16_UNORM:
    case VC7_FMT_R16_SNORM:
    case VC7_FMT_R16_UINT:
    case VC7_FMT_R16_SINT:
    case VC7_FMT_B5G6R5_UNORM:
    case VC7_FMT_B5G5R5A1_UNORM:
    case VC7_FMT_B4G4R4A4_UNORM:     return 2u;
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

static bool
Vc7FormatIsBgra(VC7_PIXEL_FORMAT Fmt)
{
    return (Fmt == VC7_FMT_B8G8R8A8_UNORM ||
            Fmt == VC7_FMT_B8G8R8A8_SRGB  ||
            Fmt == VC7_FMT_B8G8R8X8_UNORM ||
            Fmt == VC7_FMT_B4G4R4A4_UNORM);
}

static bool
Vc7FormatIsInteger(VC7_PIXEL_FORMAT Fmt)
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
        return true;
    default:
        return false;
    }
}

static bool
Vc7FormatIsSrgb(VC7_PIXEL_FORMAT Fmt)
{
    return (Fmt == VC7_FMT_B8G8R8A8_SRGB || Fmt == VC7_FMT_R8G8B8A8_SRGB);
}

static bool
Vc7FormatHasNoAlpha(VC7_PIXEL_FORMAT Fmt)
{
    switch (Fmt) {
    case VC7_FMT_B8G8R8X8_UNORM:
    case VC7_FMT_B5G6R5_UNORM:
    case VC7_FMT_R11G11B10_FLOAT:
    case VC7_FMT_R8_UNORM:
    case VC7_FMT_R8_SNORM:
    case VC7_FMT_R8G8_UNORM:
    case VC7_FMT_R8G8_SNORM:
    case VC7_FMT_R16_FLOAT:
    case VC7_FMT_R16_UNORM:
    case VC7_FMT_R16_SNORM:
    case VC7_FMT_R16G16_FLOAT:
    case VC7_FMT_R16G16_UNORM:
    case VC7_FMT_R16G16_SNORM:
        return true;
    default:
        return false;
    }
}

static enum V3D71_Blend_Factor
Vc7MapBlendFactor(VC7_BLEND_FACTOR Bf, bool DstAlphaOne)
{
    if (DstAlphaOne) {
        if (Bf == VC7_BF_DST_ALPHA)     return (enum V3D71_Blend_Factor)VC7_BF_ONE;
        if (Bf == VC7_BF_INV_DST_ALPHA) return (enum V3D71_Blend_Factor)VC7_BF_ZERO;
        if (Bf == VC7_BF_SRC_ALPHA_SAT) return (enum V3D71_Blend_Factor)VC7_BF_ZERO;
    }
    return (enum V3D71_Blend_Factor)Bf;
}

static enum V3D71_Blend_Factor
Vc7MapBlendFactorForA8Rt(VC7_BLEND_FACTOR Bf)
{
    /* V3D TLB stores A8_UNORM in channel 0 (R8) and our FS splats .a across all 4 channels. */
    switch (Bf) {
    case VC7_BF_ZERO:            return (enum V3D71_Blend_Factor)VC7_BF_ZERO;
    case VC7_BF_ONE:             return (enum V3D71_Blend_Factor)VC7_BF_ONE;
    case VC7_BF_SRC_COLOR:
    case VC7_BF_SRC_ALPHA:       return (enum V3D71_Blend_Factor)VC7_BF_SRC_ALPHA;
    case VC7_BF_INV_SRC_COLOR:
    case VC7_BF_INV_SRC_ALPHA:   return (enum V3D71_Blend_Factor)VC7_BF_INV_SRC_ALPHA;
    case VC7_BF_DST_COLOR:
    case VC7_BF_DST_ALPHA:       return (enum V3D71_Blend_Factor)VC7_BF_DST_COLOR;
    case VC7_BF_INV_DST_COLOR:
    case VC7_BF_INV_DST_ALPHA:   return (enum V3D71_Blend_Factor)VC7_BF_INV_DST_COLOR;
    case VC7_BF_CONST_COLOR:
    case VC7_BF_CONST_ALPHA:     return (enum V3D71_Blend_Factor)VC7_BF_CONST_ALPHA;
    case VC7_BF_INV_CONST_COLOR:
    case VC7_BF_INV_CONST_ALPHA: return (enum V3D71_Blend_Factor)VC7_BF_INV_CONST_ALPHA;
    case VC7_BF_SRC_ALPHA_SAT:   return (enum V3D71_Blend_Factor)VC7_BF_ONE;
    default:                     return (enum V3D71_Blend_Factor)Bf;
    }
}

static enum V3D71_Output_Image_Format
Vc7ToOutputImageFormat(VC7_PIXEL_FORMAT Fmt)
{
    switch (Fmt) {
    case VC7_FMT_R8G8B8A8_SRGB:
    case VC7_FMT_B8G8R8A8_SRGB:      return V3D_OUTPUT_IMAGE_FORMAT_SRGB8_ALPHA8;
    case VC7_FMT_R10G10B10A2_UNORM:  return V3D_OUTPUT_IMAGE_FORMAT_RGB10_A2;
    case VC7_FMT_R10G10B10A2_UINT:   return V3D_OUTPUT_IMAGE_FORMAT_RGB10_A2UI;
    case VC7_FMT_R11G11B10_FLOAT:    return V3D_OUTPUT_IMAGE_FORMAT_R11F_G11F_B10F;
    case VC7_FMT_B5G6R5_UNORM:       return V3D_OUTPUT_IMAGE_FORMAT_BGR565;
    case VC7_FMT_B5G5R5A1_UNORM:     return V3D_OUTPUT_IMAGE_FORMAT_ABGR1555;
    case VC7_FMT_B4G4R4A4_UNORM:     return V3D_OUTPUT_IMAGE_FORMAT_ABGR4444;
    case VC7_FMT_R16G16B16A16_FLOAT: return V3D_OUTPUT_IMAGE_FORMAT_RGBA16F;
    case VC7_FMT_R16G16B16A16_UNORM:
    case VC7_FMT_R16G16B16A16_UINT:  return V3D_OUTPUT_IMAGE_FORMAT_RGBA16UI;
    case VC7_FMT_R16G16B16A16_SNORM:
    case VC7_FMT_R16G16B16A16_SINT:  return V3D_OUTPUT_IMAGE_FORMAT_RGBA16I;
    case VC7_FMT_R16G16_FLOAT:       return V3D_OUTPUT_IMAGE_FORMAT_RG16F;
    case VC7_FMT_R16G16_UNORM:
    case VC7_FMT_R16G16_UINT:        return V3D_OUTPUT_IMAGE_FORMAT_RG16UI;
    case VC7_FMT_R16G16_SNORM:
    case VC7_FMT_R16G16_SINT:        return V3D_OUTPUT_IMAGE_FORMAT_RG16I;
    case VC7_FMT_R16_FLOAT:          return V3D_OUTPUT_IMAGE_FORMAT_R16F;
    case VC7_FMT_R16_UNORM:
    case VC7_FMT_R16_UINT:           return V3D_OUTPUT_IMAGE_FORMAT_R16UI;
    case VC7_FMT_R16_SNORM:
    case VC7_FMT_R16_SINT:           return V3D_OUTPUT_IMAGE_FORMAT_R16I;
    case VC7_FMT_R8_UNORM:
    case VC7_FMT_R8_SNORM:
    case VC7_FMT_A8_UNORM:           return V3D_OUTPUT_IMAGE_FORMAT_R8;
    case VC7_FMT_R8_UINT:            return V3D_OUTPUT_IMAGE_FORMAT_R8UI;
    case VC7_FMT_R8_SINT:            return V3D_OUTPUT_IMAGE_FORMAT_R8I;
    case VC7_FMT_R8G8_UNORM:
    case VC7_FMT_R8G8_SNORM:         return V3D_OUTPUT_IMAGE_FORMAT_RG8;
    case VC7_FMT_R8G8_UINT:          return V3D_OUTPUT_IMAGE_FORMAT_RG8UI;
    case VC7_FMT_R8G8_SINT:          return V3D_OUTPUT_IMAGE_FORMAT_RG8I;
    case VC7_FMT_R8G8B8A8_UINT:      return V3D_OUTPUT_IMAGE_FORMAT_RGBA8UI;
    case VC7_FMT_R8G8B8A8_SINT:      return V3D_OUTPUT_IMAGE_FORMAT_RGBA8I;
    case VC7_FMT_R32_FLOAT:          return V3D_OUTPUT_IMAGE_FORMAT_R32F;
    case VC7_FMT_R32_UINT:           return V3D_OUTPUT_IMAGE_FORMAT_R32UI;
    case VC7_FMT_R32_SINT:           return V3D_OUTPUT_IMAGE_FORMAT_R32I;
    case VC7_FMT_R32G32_FLOAT:       return V3D_OUTPUT_IMAGE_FORMAT_RG32F;
    case VC7_FMT_R32G32_UINT:        return V3D_OUTPUT_IMAGE_FORMAT_RG32UI;
    case VC7_FMT_R32G32_SINT:        return V3D_OUTPUT_IMAGE_FORMAT_RG32I;
    case VC7_FMT_R32G32B32A32_FLOAT: return V3D_OUTPUT_IMAGE_FORMAT_RGBA32F;
    case VC7_FMT_R32G32B32A32_UINT:  return V3D_OUTPUT_IMAGE_FORMAT_RGBA32UI;
    case VC7_FMT_R32G32B32A32_SINT:  return V3D_OUTPUT_IMAGE_FORMAT_RGBA32I;
    case VC7_FMT_D24_UNORM_S8_UINT:  return V3D_OUTPUT_IMAGE_FORMAT_D24S8;
    case VC7_FMT_D32_FLOAT:
    case VC7_FMT_D32_FLOAT_S8X24_UINT: return V3D_OUTPUT_IMAGE_FORMAT_D32F;
    case VC7_FMT_D16_UNORM:          return V3D_OUTPUT_IMAGE_FORMAT_D16;
    case VC7_FMT_R8G8B8A8_UNORM:
    case VC7_FMT_R8G8B8A8_SNORM:
    case VC7_FMT_B8G8R8A8_UNORM:
    case VC7_FMT_B8G8R8X8_UNORM:
    default:                         return V3D_OUTPUT_IMAGE_FORMAT_RGBA8;
    }
}

static enum V3D71_Render_Target_Type_Clamp
Vc7ToRtTypeClamp(VC7_PIXEL_FORMAT Fmt)
{
    switch (Fmt) {
    case VC7_FMT_R16_FLOAT:
    case VC7_FMT_R16G16_FLOAT:
    case VC7_FMT_R16G16B16A16_FLOAT:
    case VC7_FMT_R10G10B10A2_UNORM:
    case VC7_FMT_R11G11B10_FLOAT:    return V3D_RENDER_TARGET_TYPE_CLAMP_16F;
    case VC7_FMT_R32_FLOAT:
    case VC7_FMT_R32G32_FLOAT:
    case VC7_FMT_R32G32B32A32_FLOAT: return V3D_RENDER_TARGET_TYPE_CLAMP_32F;
    case VC7_FMT_R8_UINT:
    case VC7_FMT_R8G8_UINT:
    case VC7_FMT_R8G8B8A8_UINT:      return V3D_RENDER_TARGET_TYPE_CLAMP_8UI;
    case VC7_FMT_R8_SINT:
    case VC7_FMT_R8G8_SINT:
    case VC7_FMT_R8G8B8A8_SINT:      return V3D_RENDER_TARGET_TYPE_CLAMP_8I;
    case VC7_FMT_R16_UNORM:
    case VC7_FMT_R16G16_UNORM:
    case VC7_FMT_R16G16B16A16_UNORM:
    case VC7_FMT_R16_UINT:
    case VC7_FMT_R16G16_UINT:
    case VC7_FMT_R16G16B16A16_UINT:
    case VC7_FMT_R10G10B10A2_UINT:   return V3D_RENDER_TARGET_TYPE_CLAMP_16UI;
    case VC7_FMT_R16_SNORM:
    case VC7_FMT_R16G16_SNORM:
    case VC7_FMT_R16G16B16A16_SNORM:
    case VC7_FMT_R16_SINT:
    case VC7_FMT_R16G16_SINT:
    case VC7_FMT_R16G16B16A16_SINT:  return V3D_RENDER_TARGET_TYPE_CLAMP_16I;
    case VC7_FMT_R32_UINT:
    case VC7_FMT_R32G32_UINT:
    case VC7_FMT_R32G32B32A32_UINT:  return V3D_RENDER_TARGET_TYPE_CLAMP_32UI;
    case VC7_FMT_R32_SINT:
    case VC7_FMT_R32G32_SINT:
    case VC7_FMT_R32G32B32A32_SINT:  return V3D_RENDER_TARGET_TYPE_CLAMP_32I;
    default:                         return V3D_RENDER_TARGET_TYPE_CLAMP_8;
    }
}

static enum V3D71_Internal_BPP
Vc7ToInternalBpp(VC7_PIXEL_FORMAT Fmt)
{
    switch (Fmt) {
    case VC7_FMT_R16G16B16A16_FLOAT:
    case VC7_FMT_R16G16B16A16_UNORM:
    case VC7_FMT_R16G16B16A16_SNORM:
    case VC7_FMT_R16G16B16A16_UINT:
    case VC7_FMT_R16G16B16A16_SINT:
    case VC7_FMT_R10G10B10A2_UNORM:
    case VC7_FMT_R11G11B10_FLOAT:
    case VC7_FMT_R10G10B10A2_UINT:
    case VC7_FMT_R32G32_FLOAT:
    case VC7_FMT_R32G32_UINT:
    case VC7_FMT_R32G32_SINT:        return V3D_INTERNAL_BPP_64;
    case VC7_FMT_R32G32B32A32_FLOAT:
    case VC7_FMT_R32G32B32A32_UINT:
    case VC7_FMT_R32G32B32A32_SINT:  return V3D_INTERNAL_BPP_128;
    default:                         return V3D_INTERNAL_BPP_32;
    }
}

static uint32_t
Vc7ToTextureDataFormat(VC7_PIXEL_FORMAT Fmt)
{
    switch (Fmt) {
    case VC7_FMT_R8_UNORM:
    case VC7_FMT_A8_UNORM:           return TEXTURE_DATA_FORMAT_R8;
    case VC7_FMT_R8_SNORM:           return TEXTURE_DATA_FORMAT_R8_SNORM;
    case VC7_FMT_R8_UINT:            return TEXTURE_DATA_FORMAT_R8UI;
    case VC7_FMT_R8_SINT:            return TEXTURE_DATA_FORMAT_R8I;
    case VC7_FMT_R8G8_UNORM:         return TEXTURE_DATA_FORMAT_RG8;
    case VC7_FMT_R8G8_SNORM:         return TEXTURE_DATA_FORMAT_RG8_SNORM;
    case VC7_FMT_R8G8_UINT:          return TEXTURE_DATA_FORMAT_RG8UI;
    case VC7_FMT_R8G8_SINT:          return TEXTURE_DATA_FORMAT_RG8I;
    case VC7_FMT_R8G8B8A8_SNORM:     return TEXTURE_DATA_FORMAT_RGBA8_SNORM;
    case VC7_FMT_R8G8B8A8_UINT:      return TEXTURE_DATA_FORMAT_RGBA8UI;
    case VC7_FMT_R8G8B8A8_SINT:      return TEXTURE_DATA_FORMAT_RGBA8I;
    case VC7_FMT_R10G10B10A2_UNORM:  return TEXTURE_DATA_FORMAT_RGB10_A2;
    case VC7_FMT_R10G10B10A2_UINT:   return TEXTURE_DATA_FORMAT_RGB10_A2UI;
    case VC7_FMT_R11G11B10_FLOAT:    return TEXTURE_DATA_FORMAT_R11F_G11F_B10F;
    case VC7_FMT_R9G9B9E5_SHAREDEXP: return TEXTURE_DATA_FORMAT_RGB9_E5;
    case VC7_FMT_B5G6R5_UNORM:       return TEXTURE_DATA_FORMAT_RGB565;
    case VC7_FMT_B5G5R5A1_UNORM:     return TEXTURE_DATA_FORMAT_RGB5_A1;
    case VC7_FMT_B4G4R4A4_UNORM:     return TEXTURE_DATA_FORMAT_RGBA4;
    case VC7_FMT_R16_UNORM:          return TEXTURE_DATA_FORMAT_R16;
    case VC7_FMT_R16_SNORM:          return TEXTURE_DATA_FORMAT_R16_SNORM;
    case VC7_FMT_R16_FLOAT:          return TEXTURE_DATA_FORMAT_R16F;
    case VC7_FMT_R16_UINT:           return TEXTURE_DATA_FORMAT_R16UI;
    case VC7_FMT_R16_SINT:           return TEXTURE_DATA_FORMAT_R16I;
    case VC7_FMT_R16G16_UNORM:       return TEXTURE_DATA_FORMAT_RG16;
    case VC7_FMT_R16G16_SNORM:       return TEXTURE_DATA_FORMAT_RG16_SNORM;
    case VC7_FMT_R16G16_FLOAT:       return TEXTURE_DATA_FORMAT_RG16F;
    case VC7_FMT_R16G16_UINT:        return TEXTURE_DATA_FORMAT_RG16UI;
    case VC7_FMT_R16G16_SINT:        return TEXTURE_DATA_FORMAT_RG16I;
    case VC7_FMT_R16G16B16A16_UNORM: return TEXTURE_DATA_FORMAT_RGBA16;
    case VC7_FMT_R16G16B16A16_SNORM: return TEXTURE_DATA_FORMAT_RGBA16_SNORM;
    case VC7_FMT_R16G16B16A16_FLOAT: return TEXTURE_DATA_FORMAT_RGBA16F;
    case VC7_FMT_R16G16B16A16_UINT:  return TEXTURE_DATA_FORMAT_RGBA16UI;
    case VC7_FMT_R16G16B16A16_SINT:  return TEXTURE_DATA_FORMAT_RGBA16I;
    case VC7_FMT_R32_FLOAT:          return TEXTURE_DATA_FORMAT_R32F;
    case VC7_FMT_R32_UINT:           return TEXTURE_DATA_FORMAT_R32UI;
    case VC7_FMT_R32_SINT:           return TEXTURE_DATA_FORMAT_R32I;
    case VC7_FMT_R32G32_FLOAT:       return TEXTURE_DATA_FORMAT_RG32F;
    case VC7_FMT_R32G32_UINT:        return TEXTURE_DATA_FORMAT_RG32UI;
    case VC7_FMT_R32G32_SINT:        return TEXTURE_DATA_FORMAT_RG32I;
    case VC7_FMT_R32G32B32A32_FLOAT: return TEXTURE_DATA_FORMAT_RGBA32F;
    case VC7_FMT_R32G32B32A32_UINT:  return TEXTURE_DATA_FORMAT_RGBA32UI;
    case VC7_FMT_R32G32B32A32_SINT:  return TEXTURE_DATA_FORMAT_RGBA32I;
    case VC7_FMT_D16_UNORM:          return TEXTURE_DATA_FORMAT_DEPTH_COMP16;
    case VC7_FMT_D32_FLOAT:
    case VC7_FMT_D32_FLOAT_S8X24_UINT: return TEXTURE_DATA_FORMAT_DEPTH_COMP32F;
    case VC7_FMT_D24_UNORM_S8_UINT:  return TEXTURE_DATA_FORMAT_DEPTH24_X8;
    default:                         return TEXTURE_DATA_FORMAT_RGBA8;
    }
}

/* =========================================================================
 * Image Layout & ARM64 NEON UIF Tiling (Exact Match to Mesa v3dv_image.c)
 * ========================================================================= */

#define VC7_UIFCFG_BANKS              8u
#define VC7_UIFCFG_PAGE_SIZE          4096u
#define VC7_PAGE_CACHE_SIZE           (VC7_UIFCFG_PAGE_SIZE * VC7_UIFCFG_BANKS)
#define VC7_UBLOCK_SIZE               64u
#define VC7_UIFBLOCK_SIZE             (4u * VC7_UBLOCK_SIZE)
#define VC7_UIFBLOCK_ROW_SIZE         (4u * VC7_UIFBLOCK_SIZE)
#define VC7_PAGE_UB_ROWS              (VC7_UIFCFG_PAGE_SIZE / VC7_UIFBLOCK_ROW_SIZE)
#define VC7_PAGE_UB_ROWS_TIMES_1_5    ((VC7_PAGE_UB_ROWS * 3u) >> 1)
#define VC7_PAGE_CACHE_UB_ROWS        (VC7_PAGE_CACHE_SIZE / VC7_UIFBLOCK_ROW_SIZE)
#define VC7_PAGE_CACHE_MINUS_1_5_ROWS (VC7_PAGE_CACHE_UB_ROWS - VC7_PAGE_UB_ROWS_TIMES_1_5)

static uint32_t
Vc7Minify(uint32_t Dim, uint32_t Level)
{
    uint32_t v = Dim >> Level;
    return v ? v : 1u;
}

static uint32_t
Vc7GetUbPad(uint32_t Cpp, uint32_t Height)
{
    uint32_t utileH = v3d_utile_height((int)Cpp);
    uint32_t uifBlockH = utileH * 2u;
    uint32_t heightUb = Height / uifBlockH;
    uint32_t heightOffInPc = heightUb % VC7_PAGE_CACHE_UB_ROWS;

    if (heightOffInPc == 0u) {
        return 0u;
    }
    if (heightOffInPc < VC7_PAGE_UB_ROWS_TIMES_1_5) {
        if (heightUb < VC7_PAGE_CACHE_UB_ROWS) {
            return 0u;
        }
        return VC7_PAGE_UB_ROWS_TIMES_1_5 - heightOffInPc;
    }
    if (heightOffInPc > VC7_PAGE_CACHE_MINUS_1_5_ROWS) {
        return VC7_PAGE_CACHE_UB_ROWS - heightOffInPc;
    }
    return 0u;
}

bool
Vc7V3dComputeImageLayout3DMsaa(
    uint32_t Width, uint32_t Height, uint32_t Depth, uint32_t MipLevels,
    uint32_t ArraySize, bool IsCube, bool Is3D, uint32_t SampleCount,
    VC7_PIXEL_FORMAT Format, bool Tiled,
    VC7_IMAGE_LAYOUT *OutLayout
)
{
    uint32_t cpp;
    uint32_t utileW, utileH, uifBlockW, uifBlockH;
    uint32_t offset = 0;

    if (SampleCount == 0u) SampleCount = 1u;
    if (Depth == 0u) Depth = 1u;
    if (Is3D) {
        ArraySize = 1u;
        IsCube = false;
    }

    if (!OutLayout || Width == 0 || Height == 0 || Width > 4096u || Height > 4096u ||
        Depth > 2048u || MipLevels == 0 || MipLevels > VC7_MAX_MIP_LEVELS ||
        ArraySize == 0 || ArraySize > 2048u) {
        return false;
    }
    if (SampleCount != 1u && SampleCount != 4u) {
        return false;
    }
    if (SampleCount == 4u && (MipLevels != 1u || Is3D || !Tiled)) {
        return false;
    }
    if (IsCube && (ArraySize % 6u) != 0u) {
        return false;
    }

    bool msaa = (SampleCount == 4u);
    bool uifTop = msaa;

    memset(OutLayout, 0, sizeof(*OutLayout));
    cpp = Vc7FormatCpp(Format);
    utileW = v3d_utile_width((int)cpp);
    utileH = v3d_utile_height((int)cpp);
    uifBlockW = utileW * 2u;
    uifBlockH = utileH * 2u;

    OutLayout->Width       = Width;
    OutLayout->Height      = Height;
    OutLayout->Depth       = Depth;
    OutLayout->MipLevels   = MipLevels;
    OutLayout->ArraySize   = ArraySize;
    OutLayout->IsCube      = IsCube;
    OutLayout->Is3D        = Is3D;
    OutLayout->SampleCount = SampleCount;
    OutLayout->Cpp         = cpp;
    OutLayout->Format      = Format;
    OutLayout->Tiled       = Tiled;

    if (!Tiled) {
        for (uint32_t level = 0; level < MipLevels; level++) {
            VC7_IMAGE_SLICE *sl = &OutLayout->Slices[level];
            uint32_t lw = Vc7Minify(Width, level);
            uint32_t lh = Vc7Minify(Height, level);
            uint32_t ld = Is3D ? Vc7Minify(Depth, level) : 1u;
            uint32_t stride = align(lw * cpp, 64u);
            sl->Offset                = offset;
            sl->Stride                = stride;
            sl->PaddedHeight          = lh;
            sl->PaddedHeightUifBlocks = 0;
            sl->Tiling                = V3D_TILING_RASTER;
            sl->UbPad                 = 0;
            sl->SizeBytes             = stride * lh;
            offset                    = align(offset + sl->SizeBytes * ld, 64u);
        }
        OutLayout->LayerStrideBytes = Is3D ? OutLayout->Slices[0].SizeBytes : align(offset, 64u);
        uint64_t total64 = Is3D
            ? (uint64_t)offset
            : ((uint64_t)OutLayout->LayerStrideBytes * (uint64_t)ArraySize);
        if (total64 > 0x7FFFF000ULL) {
            return false;
        }
        OutLayout->TotalBytes = align((uint32_t)total64, 4096u);
        return true;
    }

    /* Exact Broadcom V3D mipmap, 3D Z-slice, 4x MSAA & UIF padding rules (Mesa v3dv_image.c) */
    uint32_t potW = 2u * util_next_power_of_two(Vc7Minify(Width, 1u));
    uint32_t potH = 2u * util_next_power_of_two(Vc7Minify(Height, 1u));
    uint32_t potD = 2u * util_next_power_of_two(Vc7Minify(Depth, 1u));

    for (int32_t i = (int32_t)MipLevels - 1; i >= 0; i--) {
        VC7_IMAGE_SLICE *sl = &OutLayout->Slices[i];
        uint32_t lw = (i < 2) ? Vc7Minify(Width,  (uint32_t)i) : Vc7Minify(potW, (uint32_t)i);
        uint32_t lh = (i < 2) ? Vc7Minify(Height, (uint32_t)i) : Vc7Minify(potH, (uint32_t)i);
        uint32_t ld = Is3D
            ? ((i < 1) ? Vc7Minify(Depth, (uint32_t)i) : Vc7Minify(potD, (uint32_t)i))
            : 1u;

        if (msaa) {
            lw *= 2u;
            lh *= 2u;
        }

        if ((i != 0 || !uifTop) && (lw <= utileW || lh <= utileH)) {
            sl->Tiling = V3D_TILING_LINEARTILE;
            lw = align(lw, utileW);
            lh = align(lh, utileH);
        } else if ((i != 0 || !uifTop) && lw <= uifBlockW) {
            sl->Tiling = V3D_TILING_UBLINEAR_1_COLUMN;
            lw = align(lw, uifBlockW);
            lh = align(lh, uifBlockH);
        } else if ((i != 0 || !uifTop) && lw <= 2u * uifBlockW) {
            sl->Tiling = V3D_TILING_UBLINEAR_2_COLUMN;
            lw = align(lw, 2u * uifBlockW);
            lh = align(lh, uifBlockH);
        } else {
            lw = align(lw, 4u * uifBlockW);
            lh = align(lh, uifBlockH);
            sl->UbPad = Vc7GetUbPad(cpp, lh);
            lh += sl->UbPad * uifBlockH;
            if ((lh / uifBlockH) % VC7_PAGE_CACHE_UB_ROWS == 0u) {
                sl->Tiling = V3D_TILING_UIF_XOR;
            } else {
                sl->Tiling = V3D_TILING_UIF_NO_XOR;
            }
        }

        sl->Offset = offset;
        sl->Stride = lw * cpp;
        sl->PaddedHeight = lh;
        if (sl->Tiling == V3D_TILING_UIF_NO_XOR || sl->Tiling == V3D_TILING_UIF_XOR) {
            sl->PaddedHeightUifBlocks = lh / uifBlockH;
        }
        sl->SizeBytes = lh * sl->Stride;

        uint32_t sliceTotal = sl->SizeBytes * ld;
        if (i == 1 &&
            lw > 4u * uifBlockW &&
            lh > VC7_PAGE_CACHE_MINUS_1_5_ROWS * uifBlockH) {
            sliceTotal = align(sliceTotal, VC7_UIFCFG_PAGE_SIZE);
        }
        offset += sliceTotal;
    }

    /* Shift all mip offsets uniformly so Level 0 sits on a 4096-byte page boundary
     * and lower mips sit at the exact negative offsets below Level 0 expected by V3D TMU! */
    uint32_t alignOff = align(OutLayout->Slices[0].Offset, VC7_UIFCFG_PAGE_SIZE) - OutLayout->Slices[0].Offset;
    if (alignOff != 0u) {
        for (uint32_t level = 0; level < MipLevels; level++) {
            OutLayout->Slices[level].Offset += alignOff;
        }
        offset += alignOff;
    }

    if (Is3D) {
        /* For 3D textures, V3D TMU expects cube_map_stride == level-0 single Z-slice size */
        uint64_t total64 = (uint64_t)OutLayout->Slices[0].Offset +
                           (uint64_t)OutLayout->Slices[0].SizeBytes * (uint64_t)Depth;
        if (total64 > 0x7FFFF000ULL) {
            return false;
        }
        OutLayout->LayerStrideBytes = OutLayout->Slices[0].SizeBytes;
        OutLayout->TotalBytes       = align((uint32_t)total64, VC7_UIFCFG_PAGE_SIZE);
    } else {
        /* Page-align per-layer stride so every cube face / array layer keeps Level 0 4KB-aligned
         * (and automatically satisfies V3D's 64-byte array_stride_64_byte_aligned granularity). */
        uint32_t singleLayerEnd = OutLayout->Slices[0].Offset + OutLayout->Slices[0].SizeBytes;
        OutLayout->LayerStrideBytes = align(singleLayerEnd, VC7_UIFCFG_PAGE_SIZE);
        uint64_t total64 = (uint64_t)OutLayout->LayerStrideBytes * (uint64_t)ArraySize;
        if (total64 > 0x7FFFF000ULL) {
            return false;
        }
        OutLayout->TotalBytes = (uint32_t)total64;
    }
    return true;
}

bool
Vc7V3dComputeImageLayoutEx(
    uint32_t Width, uint32_t Height, uint32_t MipLevels,
    uint32_t ArraySize, bool IsCube,
    VC7_PIXEL_FORMAT Format, bool Tiled,
    VC7_IMAGE_LAYOUT *OutLayout
)
{
    return Vc7V3dComputeImageLayout3DMsaa(
        Width, Height, 1u, MipLevels, ArraySize, IsCube, false, 1u, Format, Tiled, OutLayout);
}

bool
Vc7V3dComputeImageLayout(
    uint32_t Width, uint32_t Height, uint32_t MipLevels,
    VC7_PIXEL_FORMAT Format, bool Tiled,
    VC7_IMAGE_LAYOUT *OutLayout
)
{
    return Vc7V3dComputeImageLayoutEx(Width, Height, MipLevels, 1u, false, Format, Tiled, OutLayout);
}

void
Vc7V3dUploadTiledLayerIncremental(
    void *DstTiled, const VC7_IMAGE_LAYOUT *Layout, uint32_t MipLevel, uint32_t ArrayLayer,
    const void *SrcLinear, uint32_t SrcRowPitch,
    void *MirrorLinear, bool ForceFull
)
{
    if (!DstTiled || !Layout || !SrcLinear || MipLevel >= Layout->MipLevels) return;
    const VC7_IMAGE_SLICE *sl = &Layout->Slices[MipLevel];
    size_t sliceOff;
    if (Layout->Is3D) {
        uint32_t md = Vc7Minify(Layout->Depth ? Layout->Depth : 1u, MipLevel);
        if (ArrayLayer >= md) return;
        sliceOff = (size_t)sl->Offset + (size_t)ArrayLayer * (size_t)sl->SizeBytes;
    } else {
        uint32_t layers = Layout->ArraySize ? Layout->ArraySize : 1u;
        if (ArrayLayer >= layers) return;
        sliceOff = (size_t)sl->Offset + (size_t)ArrayLayer * (size_t)Layout->LayerStrideBytes;
    }

    uint32_t lw = Vc7Minify(Layout->Width,  MipLevel);
    uint32_t lh = Vc7Minify(Layout->Height, MipLevel);

    if (sl->Tiling == V3D_TILING_RASTER) {
        uint8_t *d = (uint8_t *)DstTiled + sliceOff;
        const uint8_t *s = (const uint8_t *)SrcLinear;
        uint32_t rowBytes = lw * Layout->Cpp;
        for (uint32_t y = 0; y < lh; y++) {
            memcpy(d + (size_t)y * sl->Stride, s + (size_t)y * SrcRowPitch, rowBytes);
        }
        return;
    }

    if (Layout->Cpp == 4u &&
        (lw & 3u) == 0u && (lh & 3u) == 0u &&
        (sl->Tiling == V3D_TILING_UIF_XOR || sl->Tiling == V3D_TILING_UIF_NO_XOR)) {
        const bool doXor         = (sl->Tiling == V3D_TILING_UIF_XOR);
        const uint32_t mbH       = (sl->PaddedHeight + 7u) >> 3;
        const uint32_t colStride = (mbH > 0u) ? ((mbH - 1u) * 4u) : 0u;
        const size_t rowBytes    = (size_t)lw * 4u;
        uint8_t *dstBase         = (uint8_t *)DstTiled + sliceOff;
        const uint8_t *sBase     = (const uint8_t *)SrcLinear;
        uint8_t *mBase           = (uint8_t *)MirrorLinear;

        for (uint32_t y = 0u; y < lh; y += 4u) {
            const uint8_t *r0 = sBase + (size_t)y * SrcRowPitch;
            const uint8_t *r1 = r0 + SrcRowPitch;
            const uint8_t *r2 = r1 + SrcRowPitch;
            const uint8_t *r3 = r2 + SrcRowPitch;

            if (mBase != NULL) {
                uint8_t *m0 = mBase + (size_t)y * rowBytes;
                uint8_t *m1 = m0 + rowBytes;
                uint8_t *m2 = m1 + rowBytes;
                uint8_t *m3 = m2 + rowBytes;
                if (!ForceFull &&
                    memcmp(m0, r0, rowBytes) == 0 &&
                    memcmp(m1, r1, rowBytes) == 0 &&
                    memcmp(m2, r2, rowBytes) == 0 &&
                    memcmp(m3, r3, rowBytes) == 0) {
                    continue;
                }
                memcpy(m0, r0, rowBytes);
                memcpy(m1, r1, rowBytes);
                memcpy(m2, r2, rowBytes);
                memcpy(m3, r3, rowBytes);
            }

            const uint32_t mbY0   = y >> 3;
            const uint32_t topOff = (y & 4u) ? 128u : 0u;

            for (uint32_t x = 0u; x < lw; x += 4u) {
                const uint32_t mbX     = x >> 3;
                const uint32_t mbGroup = mbX >> 2;
                const uint32_t mbY     = (doXor && (mbGroup & 1u)) ? (mbY0 ^ 0x10u) : mbY0;
                const uint32_t mbId    = (mbGroup * colStride) + mbX + (mbY * 4u);
                const uint32_t leftOff = (x & 4u) ? 64u : 0u;
                uint8_t *dstUtile      = dstBase + (size_t)(mbId * 256u + topOff + leftOff);
                const size_t xOff      = (size_t)x * 4u;
                memcpy(dstUtile + 0,  r0 + xOff, 16);
                memcpy(dstUtile + 16, r1 + xOff, 16);
                memcpy(dstUtile + 32, r2 + xOff, 16);
                memcpy(dstUtile + 48, r3 + xOff, 16);
            }
        }
        return;
    }

    struct pipe_box box = { .x = 0, .y = 0, .z = 0, .width = (int32_t)lw, .height = (int32_t)lh, .depth = 1 };
    v3d_store_tiled_image(
        (uint8_t *)DstTiled + sliceOff,
        sl->Stride,
        (void *)SrcLinear,
        SrcRowPitch,
        (enum v3d_tiling_mode)sl->Tiling,
        (int)Layout->Cpp,
        sl->PaddedHeight,
        &box
    );
}

void
Vc7V3dUploadTiledLayer(
    void *DstTiled, const VC7_IMAGE_LAYOUT *Layout, uint32_t MipLevel, uint32_t ArrayLayer,
    const void *SrcLinear, uint32_t SrcRowPitch
)
{
    Vc7V3dUploadTiledLayerIncremental(DstTiled, Layout, MipLevel, ArrayLayer, SrcLinear, SrcRowPitch, NULL, true);
}

void
Vc7V3dUploadTiledTexture(
    void *DstTiled, const VC7_IMAGE_LAYOUT *Layout, uint32_t MipLevel,
    const void *SrcLinear, uint32_t SrcRowPitch
)
{
    Vc7V3dUploadTiledLayer(DstTiled, Layout, MipLevel, 0u, SrcLinear, SrcRowPitch);
}

void
Vc7V3dDownloadTiledLayer(
    void *DstLinear, uint32_t DstRowPitch,
    const void *SrcTiled, const VC7_IMAGE_LAYOUT *Layout, uint32_t MipLevel, uint32_t ArrayLayer
)
{
    if (!DstLinear || !Layout || !SrcTiled || MipLevel >= Layout->MipLevels) return;
    const VC7_IMAGE_SLICE *sl = &Layout->Slices[MipLevel];
    size_t sliceOff;
    if (Layout->Is3D) {
        uint32_t md = Vc7Minify(Layout->Depth ? Layout->Depth : 1u, MipLevel);
        if (ArrayLayer >= md) return;
        sliceOff = (size_t)sl->Offset + (size_t)ArrayLayer * (size_t)sl->SizeBytes;
    } else {
        uint32_t layers = Layout->ArraySize ? Layout->ArraySize : 1u;
        if (ArrayLayer >= layers) return;
        sliceOff = (size_t)sl->Offset + (size_t)ArrayLayer * (size_t)Layout->LayerStrideBytes;
    }

    uint32_t lw = Vc7Minify(Layout->Width,  MipLevel);
    uint32_t lh = Vc7Minify(Layout->Height, MipLevel);

    if (sl->Tiling == V3D_TILING_RASTER) {
        uint8_t *d = (uint8_t *)DstLinear;
        const uint8_t *s = (const uint8_t *)SrcTiled + sliceOff;
        uint32_t rowBytes = lw * Layout->Cpp;
        for (uint32_t y = 0; y < lh; y++) {
            memcpy(d + (size_t)y * DstRowPitch, s + (size_t)y * sl->Stride, rowBytes);
        }
        return;
    }

    struct pipe_box box = { .x = 0, .y = 0, .z = 0, .width = (int32_t)lw, .height = (int32_t)lh, .depth = 1 };
    v3d_load_tiled_image(
        DstLinear,
        DstRowPitch,
        (uint8_t *)SrcTiled + sliceOff,
        sl->Stride,
        (enum v3d_tiling_mode)sl->Tiling,
        (int)Layout->Cpp,
        sl->PaddedHeight,
        &box
    );
}

void
Vc7V3dDownloadTiledTexture(
    void *DstLinear, uint32_t DstRowPitch,
    const void *SrcTiled, const VC7_IMAGE_LAYOUT *Layout, uint32_t MipLevel
)
{
    Vc7V3dDownloadTiledLayer(DstLinear, DstRowPitch, SrcTiled, Layout, MipLevel, 0u);
}

/* =========================================================================
 * Lockless Upload-Time BC1 / BC2 / BC3 -> UIF Transcoder
 * ========================================================================= */

static inline void
Vc7UnpackRgb565(uint16_t C, uint32_t *R, uint32_t *G, uint32_t *B)
{
    uint32_t r5 = (C >> 11) & 31u;
    uint32_t g6 = (C >> 5)  & 63u;
    uint32_t b5 = C & 31u;
    *R = (r5 << 3) | (r5 >> 2);
    *G = (g6 << 2) | (g6 >> 4);
    *B = (b5 << 3) | (b5 >> 2);
}

bool
Vc7V3dTranscodeBcToTiledUif(
    void *DstTiled,
    const VC7_IMAGE_LAYOUT *Layout,
    uint32_t MipLevel,
    uint32_t ArrayLayer,
    VC7_BC_FORMAT BcFormat,
    const void *SrcBcBlocks,
    uint32_t SrcRowPitchBytes
)
{
    if (!DstTiled || !Layout || !SrcBcBlocks || MipLevel >= Layout->MipLevels || Layout->Cpp != 4u) {
        return false;
    }
    uint32_t layers = Layout->ArraySize ? Layout->ArraySize : 1u;
    if (ArrayLayer >= layers) {
        return false;
    }
    bool isBc1 = (BcFormat == VC7_BC1_UNORM);
    bool isBc2 = (BcFormat == VC7_BC2_UNORM);
    bool isBc3 = (BcFormat == VC7_BC3_UNORM);
    if (!isBc1 && !isBc2 && !isBc3) {
        return false;
    }

    uint32_t lw = Vc7Minify(Layout->Width,  MipLevel);
    uint32_t lh = Vc7Minify(Layout->Height, MipLevel);
    uint32_t bxCount = (lw + 3u) / 4u;
    uint32_t byCount = (lh + 3u) / 4u;
    uint32_t blkBytes = isBc1 ? 8u : 16u;
    uint32_t minPitch = bxCount * blkBytes;
    uint32_t srcPitch = (SrcRowPitchBytes >= minPitch) ? SrcRowPitchBytes : minPitch;
    bool isBgra = Vc7FormatIsBgra(Layout->Format);

    uint32_t *linear = (uint32_t *)malloc((size_t)lw * (size_t)lh * 4u);
    if (!linear) {
        return false;
    }

    const uint8_t *srcBase = (const uint8_t *)SrcBcBlocks;
    for (uint32_t by = 0; by < byCount; by++) {
        const uint8_t *rowPtr = srcBase + (size_t)by * srcPitch;
        for (uint32_t bx = 0; bx < bxCount; bx++) {
            const uint8_t *bptr = rowPtr + (size_t)bx * blkBytes;
            uint32_t blk[4] = { 0, 0, 0, 0 };
            memcpy(blk, bptr, blkBytes);

            bool hasAlpha = (isBc2 || isBc3);
            uint32_t alphaLo = hasAlpha ? blk[0] : 0u;
            uint32_t alphaHi = hasAlpha ? blk[1] : 0u;
            uint32_t cWord0  = hasAlpha ? blk[2] : blk[0];
            uint32_t cWord1  = hasAlpha ? blk[3] : blk[1];
            uint16_t c0 = (uint16_t)(cWord0 & 0xFFFFu);
            uint16_t c1 = (uint16_t)(cWord0 >> 16);
            bool gt = hasAlpha ? true : (c0 > c1);

            uint32_t r[4], g[4], b[4];
            Vc7UnpackRgb565(c0, &r[0], &g[0], &b[0]);
            Vc7UnpackRgb565(c1, &r[1], &g[1], &b[1]);
            if (gt) {
                r[2] = (2u * r[0] + r[1] + 1u) / 3u;
                g[2] = (2u * g[0] + g[1] + 1u) / 3u;
                b[2] = (2u * b[0] + b[1] + 1u) / 3u;
                r[3] = (r[0] + 2u * r[1] + 1u) / 3u;
                g[3] = (g[0] + 2u * g[1] + 1u) / 3u;
                b[3] = (b[0] + 2u * b[1] + 1u) / 3u;
            } else {
                r[2] = (r[0] + r[1]) / 2u;
                g[2] = (g[0] + g[1]) / 2u;
                b[2] = (b[0] + b[1]) / 2u;
                r[3] = 0u; g[3] = 0u; b[3] = 0u;
            }

            uint32_t aPal[8] = { 255u, 255u, 255u, 255u, 255u, 255u, 255u, 255u };
            if (isBc3) {
                uint32_t a0 = alphaLo & 0xFFu;
                uint32_t a1 = (alphaLo >> 8) & 0xFFu;
                aPal[0] = a0;
                aPal[1] = a1;
                if (a0 > a1) {
                    aPal[2] = (6u * a0 + 1u * a1 + 3u) / 7u;
                    aPal[3] = (5u * a0 + 2u * a1 + 3u) / 7u;
                    aPal[4] = (4u * a0 + 3u * a1 + 3u) / 7u;
                    aPal[5] = (3u * a0 + 4u * a1 + 3u) / 7u;
                    aPal[6] = (2u * a0 + 5u * a1 + 3u) / 7u;
                    aPal[7] = (1u * a0 + 6u * a1 + 3u) / 7u;
                } else {
                    aPal[2] = (4u * a0 + 1u * a1 + 2u) / 5u;
                    aPal[3] = (3u * a0 + 2u * a1 + 2u) / 5u;
                    aPal[4] = (2u * a0 + 3u * a1 + 2u) / 5u;
                    aPal[5] = (1u * a0 + 4u * a1 + 2u) / 5u;
                    aPal[6] = 0u;
                    aPal[7] = 255u;
                }
            }

            for (uint32_t ty = 0; ty < 4u; ty++) {
                uint32_t py = by * 4u + ty;
                if (py >= lh) continue;
                uint32_t *dstRow = linear + (size_t)py * lw;
                for (uint32_t tx = 0; tx < 4u; tx++) {
                    uint32_t px = bx * 4u + tx;
                    if (px >= lw) continue;
                    uint32_t ti = ty * 4u + tx;
                    uint32_t ci = (cWord1 >> (ti * 2u)) & 3u;
                    uint32_t pa;
                    if (isBc1) {
                        pa = (!gt && ci == 3u) ? 0u : 255u;
                    } else if (isBc2) {
                        uint32_t a4 = (ti < 8u)
                            ? ((alphaLo >> (ti * 4u)) & 0xFu)
                            : ((alphaHi >> ((ti - 8u) * 4u)) & 0xFu);
                        pa = (a4 << 4) | a4;
                    } else {
                        uint32_t bp = 16u + ti * 3u;
                        uint32_t ai;
                        if (bp + 3u <= 32u) ai = (alphaLo >> bp) & 7u;
                        else if (bp >= 32u) ai = (alphaHi >> (bp - 32u)) & 7u;
                        else                ai = (alphaLo >> 31) | ((alphaHi & 3u) << 1);
                        pa = aPal[ai];
                    }
                    if (isBgra) {
                        dstRow[px] = b[ci] | (g[ci] << 8) | (r[ci] << 16) | (pa << 24);
                    } else {
                        dstRow[px] = r[ci] | (g[ci] << 8) | (b[ci] << 16) | (pa << 24);
                    }
                }
            }
        }
    }

    Vc7V3dUploadTiledLayer(DstTiled, Layout, MipLevel, ArrayLayer, linear, lw * 4u);
    free(linear);
    return true;
}

/* =========================================================================
 * V3D 7.1 TMU Texture & Sampler Descriptor Packing
 * ========================================================================= */

bool
Vc7V3dPackTextureState71(
    const VC7_IMAGE_LAYOUT *Layout,
    uint32_t ImageGpuVa,
    uint32_t BaseMip,
    uint32_t MipCount,
    uint8_t OutStateBytes[32]
)
{
    if (!Layout || !OutStateBytes || !Layout->Tiled || BaseMip >= Layout->MipLevels) {
        return false;
    }
    if (MipCount == 0 || BaseMip + MipCount > Layout->MipLevels) {
        MipCount = Layout->MipLevels - BaseMip;
    }
    memset(OutStateBytes, 0, 32);

    const VC7_IMAGE_SLICE *sl0 = &Layout->Slices[0];
    bool isUif  = (sl0->Tiling == V3D_TILING_UIF_NO_XOR || sl0->Tiling == V3D_TILING_UIF_XOR);
    bool isBgra = Vc7FormatIsBgra(Layout->Format);
    bool isBgrx = (Layout->Format == VC7_FMT_B8G8R8X8_UNORM);
    bool isSrgb = Vc7FormatIsSrgb(Layout->Format);
    bool isA8   = (Layout->Format == VC7_FMT_A8_UNORM);
    uint32_t layers = Layout->ArraySize ? Layout->ArraySize : 1u;
    uint32_t depth  = Layout->Depth ? Layout->Depth : 1u;
    uint32_t msaaScale = (Layout->SampleCount == 4u) ? 2u : 1u;
    uint32_t layerStride = Layout->Is3D
        ? sl0->SizeBytes
        : (Layout->LayerStrideBytes ? Layout->LayerStrideBytes : Layout->TotalBytes);
    /* V3D TMU walks mipmaps backwards from Level 0's base address! */
    uint32_t basePtr = ImageGpuVa + sl0->Offset;

    VC7_PACK(OutStateBytes, TEXTURE_SHADER_STATE, tex) {
        tex.level_0_is_strictly_uif = isUif;
        tex.level_0_xor_enable      = (sl0->Tiling == V3D_TILING_UIF_XOR);
        if (isUif) {
            tex.level_0_ub_pad = sl0->UbPad;
            tex.extended       = true;
        }
        tex.base_level = BaseMip;
        tex.max_level  = BaseMip + MipCount - 1u;

        if (isA8) {
            tex.swizzle_r = SWIZZLE_ZERO;
            tex.swizzle_g = SWIZZLE_ZERO;
            tex.swizzle_b = SWIZZLE_ZERO;
            tex.swizzle_a = SWIZZLE_RED;
        } else {
            tex.r_b_swap  = isBgra;
            tex.swizzle_r = SWIZZLE_RED;
            tex.swizzle_g = SWIZZLE_GREEN;
            tex.swizzle_b = SWIZZLE_BLUE;
            tex.swizzle_a = isBgrx ? SWIZZLE_ONE : SWIZZLE_ALPHA;
        }

        tex.texture_type  = Vc7ToTextureDataFormat(Layout->Format);
        tex.image_width   = (Layout->Width  * msaaScale) & ((1u << 14) - 1u);
        tex.image_height  = (Layout->Height * msaaScale) & ((1u << 14) - 1u);
        tex.image_depth   = Layout->Is3D ? depth : ((Layout->IsCube && layers > 6u) ? (layers / 6u) : layers);
        tex.array_stride_64_byte_aligned = layerStride / 64u;
        tex.transfer_func = isSrgb ? TRANSFER_FUNC_SRGB : TRANSFER_FUNC_NONE;
        tex.texture_base_pointer    = basePtr;
        tex.chroma_offset_x         = 1;
        tex.chroma_offset_y         = 1;
        tex.texture_base_pointer_cb = basePtr >> 6;
        tex.texture_base_pointer_cr = basePtr >> 6;
    }
    return true;
}

bool
Vc7V3dPackBufferTextureState71(
    VC7_PIXEL_FORMAT Format,
    uint32_t BufferGpuVa,
    uint32_t NumElements,
    uint8_t OutStateBytes[32]
)
{
    if (!OutStateBytes || BufferGpuVa == 0u) {
        return false;
    }
    memset(OutStateBytes, 0, 32);

    uint32_t elems = (NumElements > 0u) ? NumElements : 1u;
    if (elems > 0x0FFFFFFFu) {
        elems = 0x0FFFFFFFu;
    }
    bool isBgra = Vc7FormatIsBgra(Format);
    bool isBgrx = (Format == VC7_FMT_B8G8R8X8_UNORM);
    bool isSrgb = Vc7FormatIsSrgb(Format);
    bool isA8   = (Format == VC7_FMT_A8_UNORM);

    /* V3D 7.1 1D texel buffer view: 28-bit element count split across 14-bit width & height */
    VC7_PACK(OutStateBytes, TEXTURE_SHADER_STATE, tex) {
        if (isA8) {
            tex.swizzle_r = SWIZZLE_ZERO;
            tex.swizzle_g = SWIZZLE_ZERO;
            tex.swizzle_b = SWIZZLE_ZERO;
            tex.swizzle_a = SWIZZLE_RED;
        } else {
            tex.r_b_swap  = isBgra;
            tex.swizzle_r = SWIZZLE_RED;
            tex.swizzle_g = SWIZZLE_GREEN;
            tex.swizzle_b = SWIZZLE_BLUE;
            tex.swizzle_a = isBgrx ? SWIZZLE_ONE : SWIZZLE_ALPHA;
        }
        tex.texture_type            = Vc7ToTextureDataFormat(Format);
        tex.image_width             = elems & ((1u << 14) - 1u);
        tex.image_height            = (elems >> 14) & ((1u << 14) - 1u);
        tex.image_depth             = 1u;
        tex.transfer_func           = isSrgb ? TRANSFER_FUNC_SRGB : TRANSFER_FUNC_NONE;
        tex.texture_base_pointer    = BufferGpuVa;
        tex.chroma_offset_x         = 1;
        tex.chroma_offset_y         = 1;
        tex.texture_base_pointer_cb = BufferGpuVa >> 6;
        tex.texture_base_pointer_cr = BufferGpuVa >> 6;
    }
    return true;
}

bool
Vc7V3dPackSamplerState71Ex(
    bool MagNearest, bool MinNearest, bool MipNearest,
    VC7_WRAP_MODE WrapU, VC7_WRAP_MODE WrapV, VC7_WRAP_MODE WrapW,
    float MinLod, float MaxLod, float LodBias,
    uint32_t MaxAnisotropy,
    bool CompareEnable, VC7_COMPARE_FUNC CompareFunc,
    const float BorderColor[4],
    uint8_t OutSamplerBytes[32]
)
{
    if (!OutSamplerBytes) return false;
    memset(OutSamplerBytes, 0, 32);

    VC7_PACK(OutSamplerBytes, SAMPLER_STATE, s) {
        s.mag_filter_nearest     = MagNearest;
        s.min_filter_nearest     = MinNearest;
        s.mip_filter_nearest     = MipNearest;
        if (MaxAnisotropy > 1u) {
            s.anisotropy_enable  = true;
            s.maximum_anisotropy = (MaxAnisotropy >= 16u) ? 3u
                                 : (MaxAnisotropy >= 8u)  ? 2u
                                 : (MaxAnisotropy >= 4u)  ? 1u : 0u;
        }
        s.depth_compare_function = (enum V3D71_Compare_Function)(CompareEnable ? CompareFunc : VC7_CMP_NEVER);
        s.wrap_s                 = (enum V3D71_Wrap_Mode)WrapU;
        s.wrap_t                 = (enum V3D71_Wrap_Mode)WrapV;
        s.wrap_r                 = (enum V3D71_Wrap_Mode)WrapW;
        s.min_level_of_detail    = CLAMP(MinLod, 0.0f, 15.0f);
        s.max_level_of_detail    = CLAMP(MaxLod, 0.0f, 15.0f);
        s.fixed_bias             = CLAMP(LodBias, -16.0f, 15.99f);
        s.border_color_mode      = V3D_BORDER_COLOR_FOLLOWS;
        if (BorderColor) {
            memcpy(&s.border_color_word_0, &BorderColor[0], 4);
            memcpy(&s.border_color_word_1, &BorderColor[1], 4);
            memcpy(&s.border_color_word_2, &BorderColor[2], 4);
            memcpy(&s.border_color_word_3, &BorderColor[3], 4);
        }
    }
    return true;
}

bool
Vc7V3dPackSamplerState71(
    bool MagNearest, bool MinNearest, bool MipNearest,
    VC7_WRAP_MODE WrapU, VC7_WRAP_MODE WrapV, VC7_WRAP_MODE WrapW,
    float MinLod, float MaxLod, float LodBias,
    const float BorderColor[4],
    uint8_t OutSamplerBytes[32]
)
{
    return Vc7V3dPackSamplerState71Ex(
        MagNearest, MinNearest, MipNearest,
        WrapU, WrapV, WrapW,
        MinLod, MaxLod, LodBias,
        1u, false, VC7_CMP_NEVER,
        BorderColor, OutSamplerBytes
    );
}

/* =========================================================================
 * Uniform Stream Writer (coord / vs / fs / cs)
 * ========================================================================= */

static uint32_t
WriteUniformStream(
    VC7_GPU_ARENA *Arena,
    VC7_PASS_BUILDER *Pass,
    const VC7_QPU_BINARY *Bin,
    const VC7_VIEWPORT *Vp,
    const VC7_RESOURCE_BINDINGS *Bindings,
    const float *BlendFactor,
    uint32_t BaseInstance,
    uint32_t DrawId,
    const uint32_t CsGroups[3],
    uint32_t CsSharedGpuVa,
    uint32_t *InOutZeroUnifGpuVa,
    VC7_UNIF_STREAM_CACHE *UnifCache
)
{
    (void)BaseInstance;
    uint32_t count = Bin->UniformCount;
    uint32_t gpuVa = 0;
    uint32_t *out = NULL;
    float halfW = Vp ? (Vp->Width * 0.5f) : 0.0f;
    float halfH = Vp ? (Vp->FlipYForD3d ? (-Vp->Height * 0.5f) : (Vp->Height * 0.5f)) : 0.0f;
    float zScale = Vp ? (Vp->MaxDepth - Vp->MinDepth) : 1.0f;
    float zOff   = Vp ? Vp->MinDepth : 0.0f;

    if (count == 0) {
        if (InOutZeroUnifGpuVa && *InOutZeroUnifGpuVa != 0u) {
            return *InOutZeroUnifGpuVa;
        }
        /* Always provide a valid mapped 4-byte address (cached once per pass) */
        out = (uint32_t *)Vc7V3dArenaAlloc(Arena, 16u, 16u, &gpuVa);
        if (out) {
            out[0] = 0;
            if (InOutZeroUnifGpuVa) {
                *InOutZeroUnifGpuVa = gpuVa;
            }
        }
        return gpuVa;
    }

    uint32_t stackUnifs[128];
    uint32_t *dstWords = NULL;
    if (count <= 128u) {
        dstWords = stackUnifs;
    } else {
        out = (uint32_t *)Vc7V3dArenaAlloc(Arena, count * 4u, 16u, &gpuVa);
        if (!out) return 0;
        dstWords = out;
    }

    /* Scratch spill area (Mesa v3dv: 4 threads * qpu_count * spill_size, qpu_count = 16 on V3D 7.1.6).
     * Share one spill region across all draws in the pass to avoid exhausting Arena on Ubershaders. */
    uint32_t spillVa     = 0u;
    uint32_t spillStride = Bin->SpillSize;
    if (Bin->SpillSize > 0u) {
        if (Pass != NULL) {
            if (Pass->SpillGpuVa == 0u || Pass->SpillBytesPerThread < Bin->SpillSize) {
                uint32_t perThread = align((Bin->SpillSize < 4096u) ? 4096u : Bin->SpillSize, 256u);
                uint32_t newSpillVa = 0u;
                if (!Vc7V3dArenaAlloc(Arena, 4u * 16u * perThread, 256u, &newSpillVa)) {
                    return 0;
                }
                Pass->SpillGpuVa          = newSpillVa;
                Pass->SpillBytesPerThread = perThread;
            }
            spillVa     = Pass->SpillGpuVa;
            spillStride = Pass->SpillBytesPerThread;
        } else {
            if (!Vc7V3dArenaAlloc(Arena, 4u * 16u * Bin->SpillSize, 256u, &spillVa)) {
                return 0;
            }
        }
    }

#if defined(VC7_ENABLE_DEBUG_DUMPS) && VC7_ENABLE_DEBUG_DUMPS
    static int s_dumpUniforms = -1;
    if (s_dumpUniforms < 0) {
        s_dumpUniforms = (getenv("VC7_DUMP_UNIFORMS") != NULL) ? 1 : 0;
    }
#endif
    bool failed = false;

    for (uint32_t i = 0; i < count; i++) {
        enum quniform_contents c = (enum quniform_contents)Bin->UniformContents[i];
        uint32_t d = Bin->UniformData[i];
        uint32_t word = 0;
        bool isAddress = false;

        switch (c) {
        case QUNIFORM_CONSTANT:
            word = d;
            break;

        case QUNIFORM_UBO_ADDR: {
            uint32_t unit = v3d_unit_data_get_unit(d);
            uint32_t off  = v3d_unit_data_get_offset(d);
            uint32_t uboIdx = (unit > 0) ? (unit - 1u) : 0u;
            uint32_t d3dSlot = (uboIdx < Bin->UboCount) ? Bin->UboSlotMap[uboIdx] : uboIdx;
            if (Bindings && d3dSlot < VC7_MAX_CBVS && Bindings->UboGpuVa[d3dSlot] != 0) {
                uint32_t uboSz = Bindings->UboSize[d3dSlot];
                if (uboSz == 0u || off < uboSz) {
                    word = Bindings->UboGpuVa[d3dSlot] + off;
                } else {
                    word = (Bindings->DummyZeroGpuVa != 0u)
                               ? Bindings->DummyZeroGpuVa
                               : Bindings->UboGpuVa[d3dSlot];
                }
            }
            isAddress = true;
            break;
        }

        case QUNIFORM_GET_UBO_SIZE: {
            /* Mesa nir_to_vir.c emits QUNIFORM_GET_UBO_SIZE with raw 0-based uboIdx */
            uint32_t d3dSlot = (d < Bin->UboCount) ? Bin->UboSlotMap[d] : d;
            if (Bindings && d3dSlot < VC7_MAX_CBVS) {
                word = Bindings->UboSize[d3dSlot];
            }
            break;
        }

        case QUNIFORM_SSBO_OFFSET: {
            uint32_t rawSlot = (d < Bin->SsboCount) ? Bin->SsboSlotMap[d] : d;
            if (Bindings) {
                if ((rawSlot & VC7_SSBO_SRV_FLAG) != 0u) {
                    uint32_t srvSlot = rawSlot & ~VC7_SSBO_SRV_FLAG;
                    if (srvSlot < VC7_MAX_SRVS) {
                        word = Bindings->SrvSsboGpuVa[srvSlot];
                    }
                } else if (rawSlot < VC7_MAX_UAVS) {
                    word = Bindings->SsboGpuVa[rawSlot];
                }
            }
            isAddress = true;
            break;
        }

        case QUNIFORM_GET_SSBO_SIZE: {
            uint32_t rawSlot = (d < Bin->SsboCount) ? Bin->SsboSlotMap[d] : d;
            if (Bindings) {
                if ((rawSlot & VC7_SSBO_SRV_FLAG) != 0u) {
                    uint32_t srvSlot = rawSlot & ~VC7_SSBO_SRV_FLAG;
                    if (srvSlot < VC7_MAX_SRVS) {
                        word = Bindings->SrvSsboSize[srvSlot];
                    }
                } else if (rawSlot < VC7_MAX_UAVS) {
                    word = Bindings->SsboSize[rawSlot];
                }
            }
            break;
        }

        case QUNIFORM_TMU_CONFIG_P0: {
            uint32_t unit = v3d_unit_data_get_unit(d);
            uint32_t flags = v3d_unit_data_get_offset(d);
            uint32_t d3dSlot = (unit < Bin->TexCount) ? Bin->TexSlotMap[unit] : unit;
            if (Bindings && d3dSlot < VC7_MAX_SRVS && Bindings->Textures[d3dSlot].StateGpuVa != 0) {
                word = Bindings->Textures[d3dSlot].StateGpuVa + flags;
            }
            isAddress = true;
            break;
        }

        case QUNIFORM_TMU_CONFIG_P1: {
            uint32_t unit = v3d_unit_data_get_unit(d);
            uint32_t flags = v3d_unit_data_get_offset(d);
            uint32_t d3dSlot = (unit < Bin->SampCount) ? Bin->SampSlotMap[unit] : unit;
            if (Bindings && d3dSlot < VC7_MAX_SAMPLERS && Bindings->Samplers[d3dSlot].StateGpuVa != 0) {
                word = Bindings->Samplers[d3dSlot].StateGpuVa + flags;
            }
            isAddress = true;
            break;
        }

        case QUNIFORM_IMAGE_TMU_CONFIG_P0: {
            uint32_t unit = v3d_unit_data_get_unit(d);
            uint32_t flags = v3d_unit_data_get_offset(d);
            uint32_t d3dSlot = (unit < Bin->ImgCount) ? Bin->ImgSlotMap[unit] : unit;
            if (Bindings && d3dSlot < VC7_MAX_UAVS && Bindings->Images[d3dSlot].StateGpuVa != 0) {
                word = Bindings->Images[d3dSlot].StateGpuVa + flags;
            }
            isAddress = true;
            break;
        }

        case QUNIFORM_IMAGE_WIDTH: {
            uint32_t d3dSlot = (d < Bin->ImgCount) ? Bin->ImgSlotMap[d] : d;
            word = (Bindings && d3dSlot < VC7_MAX_UAVS && Bindings->Images[d3dSlot].Width > 0u)
                       ? Bindings->Images[d3dSlot].Width : 1u;
            break;
        }
        case QUNIFORM_IMAGE_HEIGHT: {
            uint32_t d3dSlot = (d < Bin->ImgCount) ? Bin->ImgSlotMap[d] : d;
            word = (Bindings && d3dSlot < VC7_MAX_UAVS && Bindings->Images[d3dSlot].Height > 0u)
                       ? Bindings->Images[d3dSlot].Height : 1u;
            break;
        }
        case QUNIFORM_IMAGE_DEPTH:
        case QUNIFORM_IMAGE_ARRAY_SIZE: {
            uint32_t d3dSlot = (d < Bin->ImgCount) ? Bin->ImgSlotMap[d] : d;
            word = (Bindings && d3dSlot < VC7_MAX_UAVS && Bindings->Images[d3dSlot].Depth > 0u)
                       ? Bindings->Images[d3dSlot].Depth : 1u;
            break;
        }

        case QUNIFORM_TEXTURE_WIDTH: {
            uint32_t d3dSlot = (d < Bin->TexCount) ? Bin->TexSlotMap[d] : d;
            word = (Bindings && d3dSlot < VC7_MAX_SRVS) ? Bindings->Textures[d3dSlot].Width : 1u;
            break;
        }
        case QUNIFORM_TEXTURE_HEIGHT: {
            uint32_t d3dSlot = (d < Bin->TexCount) ? Bin->TexSlotMap[d] : d;
            word = (Bindings && d3dSlot < VC7_MAX_SRVS) ? Bindings->Textures[d3dSlot].Height : 1u;
            break;
        }
        case QUNIFORM_TEXTURE_DEPTH: {
            uint32_t d3dSlot = (d < Bin->TexCount) ? Bin->TexSlotMap[d] : d;
            word = (Bindings && d3dSlot < VC7_MAX_SRVS) ? Bindings->Textures[d3dSlot].Depth : 1u;
            break;
        }
        case QUNIFORM_TEXTURE_LEVELS: {
            uint32_t d3dSlot = (d < Bin->TexCount) ? Bin->TexSlotMap[d] : d;
            word = (Bindings && d3dSlot < VC7_MAX_SRVS) ? Bindings->Textures[d3dSlot].MipLevels : 1u;
            break;
        }

        case QUNIFORM_VIEWPORT_X_SCALE: {
            float v = halfW * 64.0f; /* V3D 7.1 clipper_xy_granularity = 64.0f */
            memcpy(&word, &v, 4);
            break;
        }
        case QUNIFORM_VIEWPORT_Y_SCALE: {
            float v = halfH * 64.0f;
            memcpy(&word, &v, 4);
            break;
        }
        case QUNIFORM_VIEWPORT_Z_OFFSET:
            memcpy(&word, &zOff, 4);
            break;
        case QUNIFORM_VIEWPORT_Z_SCALE:
            memcpy(&word, &zScale, 4);
            break;

        case QUNIFORM_DRAW_ID:
            word = DrawId;
            break;
        case QUNIFORM_NUM_WORK_GROUPS:
            word = (CsGroups && d < 3u) ? CsGroups[d] : 1u;
            break;
        case QUNIFORM_SHARED_OFFSET:
            word = CsSharedGpuVa;
            isAddress = true;
            break;
        case QUNIFORM_SHARED_SIZE:
            word = Bin->CsSharedSize;
            break;
        case QUNIFORM_WORK_GROUP_BASE:
            word = 0u;
            break;
        case QUNIFORM_WORK_GROUP_SIZE:
            word = (uint32_t)Bin->CsLocalSize[0] * Bin->CsLocalSize[1] * Bin->CsLocalSize[2];
            break;
        case QUNIFORM_SPILL_OFFSET:
            word = spillVa;
            isAddress = true;
            break;
        case QUNIFORM_SPILL_SIZE_PER_THREAD:
            word = spillStride;
            break;
        case QUNIFORM_TEXTURE_FIRST_LEVEL:
            word = 0u;
            break;
        case QUNIFORM_TEXTURE_ARRAY_SIZE: {
            uint32_t d3dSlot = (d < Bin->TexCount) ? Bin->TexSlotMap[d] : d;
            word = (Bindings && d3dSlot < VC7_MAX_SRVS && Bindings->Textures[d3dSlot].Depth > 0u)
                       ? Bindings->Textures[d3dSlot].Depth : 1u;
            break;
        }
        case QUNIFORM_TEXTURE_SAMPLES: {
            uint32_t d3dSlot = (d < Bin->TexCount) ? Bin->TexSlotMap[d] : d;
            word = (Bindings && d3dSlot < VC7_MAX_SRVS && Bindings->Textures[d3dSlot].SampleCount > 0u)
                       ? Bindings->Textures[d3dSlot].SampleCount : 1u;
            break;
        }
        case QUNIFORM_FB_LAYERS:
            word = 1u;
            break;
        case QUNIFORM_VIEW_INDEX:
            word = 0u;
            break;
        case QUNIFORM_LINE_WIDTH:
        case QUNIFORM_AA_LINE_WIDTH: {
            float one = 1.0f;
            memcpy(&word, &one, 4);
            break;
        }
        case QUNIFORM_BLEND_CONSTANT_R:
        case QUNIFORM_BLEND_CONSTANT_G:
        case QUNIFORM_BLEND_CONSTANT_B:
        case QUNIFORM_BLEND_CONSTANT_A: {
            uint32_t ch = (uint32_t)(c - QUNIFORM_BLEND_CONSTANT_R);
            float val = (BlendFactor && ch < 4u) ? BlendFactor[ch] : 0.0f;
            memcpy(&word, &val, 4);
            break;
        }

        default:
#if defined(VC7_ENABLE_DEBUG_DUMPS) && VC7_ENABLE_DEBUG_DUMPS
            fprintf(stderr, "vc7v3d: unsupported quniform_contents=%u data=0x%08X (uniform %u)\n",
                    (unsigned)c, d, i);
#endif
            failed = true;
            break;
        }

        if (isAddress && word == 0u) {
#if defined(VC7_ENABLE_DEBUG_DUMPS) && VC7_ENABLE_DEBUG_DUMPS
            fprintf(stderr, "vc7v3d: uniform %u (contents=%u data=0x%08X) resolved to NULL GPU address\n",
                    i, (unsigned)c, d);
#endif
            failed = true;
        }
#if defined(VC7_ENABLE_DEBUG_DUMPS) && VC7_ENABLE_DEBUG_DUMPS
        if (s_dumpUniforms) {
            fprintf(stderr, "  unif[%u]: contents=%u data=0x%08X -> 0x%08X\n", i, (unsigned)c, d, word);
        }
#endif
        dstWords[i] = word;
    }

    if (failed) {
        return 0u;
    }

    if (dstWords == stackUnifs) {
        const bool canCache = (UnifCache != NULL && Bin->SpillSize == 0u && count <= VC7_UNIF_CACHE_MAX_WORDS);
        if (canCache &&
            UnifCache->Valid &&
            UnifCache->Bin == Bin &&
            UnifCache->Count == count &&
            memcmp(UnifCache->Words, stackUnifs, (size_t)count * sizeof(uint32_t)) == 0) {
            return UnifCache->GpuVa;
        }
        out = (uint32_t *)Vc7V3dArenaAlloc(Arena, count * 4u, 16u, &gpuVa);
        if (!out) {
            return 0u;
        }
        memcpy(out, stackUnifs, (size_t)count * sizeof(uint32_t));
        if (canCache) {
            UnifCache->Bin   = Bin;
            UnifCache->GpuVa = gpuVa;
            UnifCache->Count = count;
            memcpy(UnifCache->Words, stackUnifs, (size_t)count * sizeof(uint32_t));
            UnifCache->Valid = true;
        }
    }

    return gpuVa;
}

/* =========================================================================
 * TBDR Render Pass Builder (V3D 7.1 BCL + Indirect Generic Tile List + RCL)
 * ========================================================================= */

static uint32_t
PackClearColorCanonical(const VC7_RT_DESC *Rt)
{
    uint32_t c = Rt->ClearColorRgba;
    /* Tile buffer stores canonical RGBA8 (R in low byte); if caller passed BGRA8 0xAARRGGBB,
     * swap R and B when storing to canonical tile buffer so STORE_TILE_BUFFER_GENERAL.r_b_swap
     * writes the exact BGRA8 bytes back out! */
    if (Vc7FormatIsBgra(Rt->Format)) {
        uint32_t b = (c & 0x000000FFu);
        uint32_t g = (c & 0x0000FF00u);
        uint32_t r = (c & 0x00FF0000u) >> 16;
        uint32_t a = (c & 0xFF000000u);
        return r | g | (b << 16) | a;
    }
    return c;
}

uint32_t
Vc7V3dEstimateMaxQtsBytes(
    uint32_t Width,
    uint32_t Height,
    uint32_t RtCount,
    uint32_t SampleCount
)
{
    struct v3d_device_info devInfo = { 0 };
    uint32_t effRts = (RtCount == 0u) ? 1u : ((RtCount > VC7_MAX_RENDER_TARGETS) ? VC7_MAX_RENDER_TARGETS : RtCount);
    uint32_t w = (Width  > 0u) ? Width  : 1u;
    uint32_t h = (Height > 0u) ? Height : 1u;
    uint32_t tileW = 32u, tileH = 32u;
    uint32_t tilesX, tilesY;

    devInfo.ver = 71;
    /* Size QTS conservatively for V3D_INTERNAL_BPP_128 (16 B/px) so 64-bpp/128-bpp
     * (FP16, RGB10A2, RGBA32F) passes never trigger mid-pass QtsBo growth after PassBegin! */
    v3d_choose_tile_size(
        &devInfo,
        effRts,
        (uint32_t)V3D_INTERNAL_BPP_128,
        effRts * 16u,
        (SampleCount == 4u),
        false,
        &tileW,
        &tileH
    );
    tilesX = (w + tileW - 1u) / tileW;
    tilesY = (h + tileH - 1u) / tileH;
    return align(tilesX * tilesY * 256u, 4096u);
}

uint32_t
Vc7V3dPassRequiredQtsBytes(const VC7_PASS_BUILDER *Pass)
{
    if (!Pass || Pass->TilesX == 0u || Pass->TilesY == 0u) {
        return 4096u;
    }
    return align(Pass->TilesX * Pass->TilesY * 256u, 4096u);
}

static uint32_t
Vc7TileWidthLog2(uint32_t TileW)
{
    if (TileW >= 64u) return TILE_WIDTH_64_PIXELS;
    if (TileW >= 32u) return TILE_WIDTH_32_PIXELS;
    if (TileW >= 16u) return TILE_WIDTH_16_PIXELS;
    return TILE_WIDTH_8_PIXELS;
}

static uint32_t
Vc7TileHeightLog2(uint32_t TileH)
{
    if (TileH >= 64u) return TILE_HEIGHT_64_PIXELS;
    if (TileH >= 32u) return TILE_HEIGHT_32_PIXELS;
    if (TileH >= 16u) return TILE_HEIGHT_16_PIXELS;
    return TILE_HEIGHT_8_PIXELS;
}

bool
Vc7V3dPassBeginMrt(
    VC7_PASS_BUILDER *Pass,
    VC7_GPU_ARENA *Arena,
    const VC7_RT_DESC *Rts,
    uint32_t RtCount,
    const VC7_DS_DESC *Ds,
    uint32_t BclCapBytes
)
{
    if (!Pass || !Arena || !Rts || RtCount == 0u || RtCount > VC7_MAX_RENDER_TARGETS ||
        Rts[0].Width == 0 || Rts[0].Height == 0) {
        return false;
    }
    memset(Pass, 0, sizeof(*Pass));
    Pass->Arena   = Arena;
    Pass->Rt      = Rts[0];
    Pass->RtCount = RtCount;
    for (uint32_t i = 0; i < RtCount; i++) {
        Pass->Rts[i] = Rts[i];
    }
    if (Ds) {
        Pass->Ds = *Ds;
    }

    /* Choose exact V3D 7.1 hardware tile dimensions using Mesa v3d_choose_tile_size */
    struct v3d_device_info devInfo = { 0 };
    devInfo.ver = 71;
    uint32_t maxInternalBpp = 0u;
    uint32_t totalColorBpp = 0u;
    bool msaa4x = false;
    for (uint32_t i = 0; i < RtCount; i++) {
        if (Rts[i].GpuVa != 0u && Rts[i].SampleCount == 4u) {
            msaa4x = true;
        }
        if (Rts[i].GpuVa == 0u && !Rts[i].StoreResult && !Rts[i].LoadExisting) {
            continue;
        }
        enum V3D71_Internal_BPP ibpp = Vc7ToInternalBpp(Rts[i].Format);
        if ((uint32_t)ibpp > maxInternalBpp) {
            maxInternalBpp = (uint32_t)ibpp;
        }
        uint32_t words = (ibpp == V3D_INTERNAL_BPP_128) ? 4u : (ibpp == V3D_INTERNAL_BPP_64) ? 2u : 1u;
        totalColorBpp += words * 4u;
    }
    if (Ds && Ds->Enabled && Ds->SampleCount == 4u) {
        msaa4x = true;
    }
    if (totalColorBpp == 0u) {
        totalColorBpp = 4u;
    }
    Pass->Msaa4x = msaa4x;
    Pass->LastSampleMask = 0xFu;
    v3d_choose_tile_size(&devInfo, RtCount, maxInternalBpp, totalColorBpp,
                         msaa4x, false, &Pass->TileW, &Pass->TileH);
    Pass->TilesX = (Rts[0].Width  + Pass->TileW - 1u) / Pass->TileW;
    Pass->TilesY = (Rts[0].Height + Pass->TileH - 1u) / Pass->TileH;

    /* Reserve dynamic BCL buffer inside the arena (384 KB when >= 1 MB free holds >2,400 draws
     * in a single TBDR pass; 256 KB when >= 320 KB free; 64 KB fallback on tiny arenas). */
    uint32_t avail = (Arena->Capacity > Arena->Offset) ? (Arena->Capacity - Arena->Offset) : 0u;
    if (BclCapBytes > 0u) {
        uint32_t minCap = (BclCapBytes < 4096u) ? 4096u : BclCapBytes;
        Pass->BclCap = align(minCap, 64u);
    } else if (Arena->Capacity >= 4u * 1024u * 1024u && avail >= 2u * 1024u * 1024u) {
        Pass->BclCap = 786432u;
    } else if (Arena->Capacity >= 1024u * 1024u && avail >= 512u * 1024u) {
        Pass->BclCap = 393216u;
    } else if (Arena->Capacity >= 512u * 1024u && avail >= 320u * 1024u) {
        Pass->BclCap = 262144u;
    } else {
        Pass->BclCap = 65536u;
    }
    uint32_t bclVa = 0;
    Pass->BclBuf = Vc7V3dArenaAlloc(Arena, Pass->BclCap, 64u, &bclVa);
    if (!Pass->BclBuf) {
        return false;
    }
    Pass->BclStartOff = bclVa - Arena->GpuVaBase;
    Pass->BclPos = 0;

    uint32_t log2W = Vc7TileWidthLog2(Pass->TileW);
    uint32_t log2H = Vc7TileHeightLog2(Pass->TileH);

    VC7_EMIT(Pass->BclBuf, Pass->BclPos, Pass->BclCap, NUMBER_OF_LAYERS, l) {
        l.number_of_layers = 1;
    }
    VC7_EMIT(Pass->BclBuf, Pass->BclPos, Pass->BclCap, TILE_BINNING_MODE_CFG, cfg) {
        cfg.width_in_pixels  = Rts[0].Width;
        cfg.height_in_pixels = Rts[0].Height;
        cfg.log2_tile_width  = log2W;
        cfg.log2_tile_height = log2H;
        cfg.tile_allocation_block_size         = TILE_ALLOCATION_BLOCK_SIZE_64B;
        cfg.tile_allocation_initial_block_size = TILE_ALLOCATION_INITIAL_BLOCK_SIZE_64B;
    }
    /* Disable any leftover occlusion query state and flush VCD cache before binning
     * (Mesa v3dvx_cmd_buffer.c:115 / v3dx_draw.c:105: SLCACTL does NOT flush VCD!). */
    VC7_EMIT(Pass->BclBuf, Pass->BclPos, Pass->BclCap, FLUSH_VCD_CACHE, fvc) {
        (void)fvc;
    }
    VC7_EMIT(Pass->BclBuf, Pass->BclPos, Pass->BclCap, OCCLUSION_QUERY_COUNTER, oq) {
        oq.address = 0;
    }
    VC7_EMIT(Pass->BclBuf, Pass->BclPos, Pass->BclCap, START_TILE_BINNING, s) {
        (void)s;
    }

    /* Default raster state the hardware does NOT reset for us: without SAMPLE_STATE the
     * coverage mask is 0 and every fragment is discarded at the TLB. */
    VC7_EMIT(Pass->BclBuf, Pass->BclPos, Pass->BclCap, SAMPLE_STATE, ss) {
        ss.coverage = 1.0f;
        ss.mask     = 0xFu; /* (1 << V3D_MAX_SAMPLES) - 1 */
    }
    VC7_EMIT(Pass->BclBuf, Pass->BclPos, Pass->BclCap, LINE_WIDTH, lw) {
        lw.line_width = 1.0f;
    }
    VC7_EMIT(Pass->BclBuf, Pass->BclPos, Pass->BclCap, POINT_SIZE, ps) {
        ps.point_size = 1.0f;
    }

    return true;
}

bool
Vc7V3dPassBeginEx(
    VC7_PASS_BUILDER *Pass,
    VC7_GPU_ARENA *Arena,
    const VC7_RT_DESC *Rt,
    const VC7_DS_DESC *Ds,
    uint32_t BclCapBytes
)
{
    return Vc7V3dPassBeginMrt(Pass, Arena, Rt, 1u, Ds, BclCapBytes);
}

bool
Vc7V3dPassBegin(
    VC7_PASS_BUILDER *Pass,
    VC7_GPU_ARENA *Arena,
    const VC7_RT_DESC *Rt,
    const VC7_DS_DESC *Ds
)
{
    return Vc7V3dPassBeginEx(Pass, Arena, Rt, Ds, 0u);
}

static bool
EmitVaryingFlags(
    VC7_PASS_BUILDER *Pass,
    const uint32_t Flags[4],
    int Kind /* 0 = Flat, 1 = NoPerspective, 2 = Centroid */
)
{
    bool emittedAny = false;
    for (uint32_t i = 0; i < 4u; i++) {
        if (Flags[i] == 0u) {
            continue;
        }
        enum V3D71_Varying_Flags_Action lower = emittedAny ? V3D_VARYING_FLAGS_ACTION_UNCHANGED
                                              : (i == 0u)  ? V3D_VARYING_FLAGS_ACTION_UNCHANGED
                                                           : V3D_VARYING_FLAGS_ACTION_ZEROED;
        enum V3D71_Varying_Flags_Action higher = emittedAny ? V3D_VARYING_FLAGS_ACTION_UNCHANGED
                                                            : V3D_VARYING_FLAGS_ACTION_ZEROED;
        if (Kind == 0) {
            VC7_EMIT(Pass->BclBuf, Pass->BclPos, Pass->BclCap, FLAT_SHADE_FLAGS, f) {
                f.varying_offset_v0 = i;
                f.flat_shade_flags_for_varyings_v024 = Flags[i];
                f.action_for_flat_shade_flags_of_lower_numbered_varyings  = lower;
                f.action_for_flat_shade_flags_of_higher_numbered_varyings = higher;
            }
        } else if (Kind == 1) {
            VC7_EMIT(Pass->BclBuf, Pass->BclPos, Pass->BclCap, NON_PERSPECTIVE_FLAGS, f) {
                f.varying_offset_v0 = i;
                f.non_perspective_flags_for_varyings_v024 = Flags[i];
                f.action_for_non_perspective_flags_of_lower_numbered_varyings  = lower;
                f.action_for_non_perspective_flags_of_higher_numbered_varyings = higher;
            }
        } else {
            VC7_EMIT(Pass->BclBuf, Pass->BclPos, Pass->BclCap, CENTROID_FLAGS, f) {
                f.varying_offset_v0 = i;
                f.centroid_flags_for_varyings_v024 = Flags[i];
                f.action_for_centroid_flags_of_lower_numbered_varyings  = lower;
                f.action_for_centroid_flags_of_higher_numbered_varyings = higher;
            }
        }
        emittedAny = true;
    }
    return emittedAny;
}

static void
FillVertexAttrType(VC7_VERTEX_FORMAT Fmt, struct V3D71_GL_SHADER_STATE_ATTRIBUTE_RECORD *Attr)
{
    Attr->signed_int_type     = false;
    Attr->normalized_int_type = false;
    Attr->read_as_int_uint    = false;

    switch (Fmt) {
    case VC7_VFMT_R32_FLOAT:
        Attr->type = ATTRIBUTE_FLOAT; Attr->vec_size = 1; break;
    case VC7_VFMT_R32G32_FLOAT:
        Attr->type = ATTRIBUTE_FLOAT; Attr->vec_size = 2; break;
    case VC7_VFMT_R32G32B32_FLOAT:
        Attr->type = ATTRIBUTE_FLOAT; Attr->vec_size = 3; break;
    case VC7_VFMT_R32G32B32A32_FLOAT:
        Attr->type = ATTRIBUTE_FLOAT; Attr->vec_size = 0; break; /* V3D: 0 means 4 components */
    case VC7_VFMT_R8G8B8A8_UNORM:
    case VC7_VFMT_B8G8R8A8_UNORM:
        Attr->type = ATTRIBUTE_BYTE; Attr->vec_size = 0; Attr->normalized_int_type = true; break;
    case VC7_VFMT_R8G8B8A8_UINT:
        Attr->type = ATTRIBUTE_BYTE; Attr->vec_size = 0; Attr->read_as_int_uint = true; break;
    case VC7_VFMT_R16G16_FLOAT:
        Attr->type = ATTRIBUTE_HALF_FLOAT; Attr->vec_size = 2; break;
    case VC7_VFMT_R16G16B16A16_FLOAT:
        Attr->type = ATTRIBUTE_HALF_FLOAT; Attr->vec_size = 0; break;
    case VC7_VFMT_R16G16_UNORM:
        Attr->type = ATTRIBUTE_SHORT; Attr->vec_size = 2; Attr->normalized_int_type = true; break;
    case VC7_VFMT_R16G16B16A16_UNORM:
        Attr->type = ATTRIBUTE_SHORT; Attr->vec_size = 0; Attr->normalized_int_type = true; break;
    case VC7_VFMT_R16G16_SNORM:
        Attr->type = ATTRIBUTE_SHORT; Attr->vec_size = 2; Attr->signed_int_type = true; Attr->normalized_int_type = true; break;
    case VC7_VFMT_R16G16B16A16_SNORM:
        Attr->type = ATTRIBUTE_SHORT; Attr->vec_size = 0; Attr->signed_int_type = true; Attr->normalized_int_type = true; break;
    case VC7_VFMT_R32_UINT:
        Attr->type = ATTRIBUTE_INT; Attr->vec_size = 1; Attr->read_as_int_uint = true; break;
    case VC7_VFMT_R32_SINT:
        Attr->type = ATTRIBUTE_INT; Attr->vec_size = 1; Attr->signed_int_type = true; Attr->read_as_int_uint = true; break;
    case VC7_VFMT_R8_UNORM:
        Attr->type = ATTRIBUTE_BYTE; Attr->vec_size = 1; Attr->normalized_int_type = true; break;
    case VC7_VFMT_R8_SNORM:
        Attr->type = ATTRIBUTE_BYTE; Attr->vec_size = 1; Attr->signed_int_type = true; Attr->normalized_int_type = true; break;
    case VC7_VFMT_R8_UINT:
        Attr->type = ATTRIBUTE_BYTE; Attr->vec_size = 1; Attr->read_as_int_uint = true; break;
    case VC7_VFMT_R8_SINT:
        Attr->type = ATTRIBUTE_BYTE; Attr->vec_size = 1; Attr->signed_int_type = true; Attr->read_as_int_uint = true; break;
    case VC7_VFMT_R8G8_UNORM:
        Attr->type = ATTRIBUTE_BYTE; Attr->vec_size = 2; Attr->normalized_int_type = true; break;
    case VC7_VFMT_R8G8_SNORM:
        Attr->type = ATTRIBUTE_BYTE; Attr->vec_size = 2; Attr->signed_int_type = true; Attr->normalized_int_type = true; break;
    case VC7_VFMT_R8G8_UINT:
        Attr->type = ATTRIBUTE_BYTE; Attr->vec_size = 2; Attr->read_as_int_uint = true; break;
    case VC7_VFMT_R8G8_SINT:
        Attr->type = ATTRIBUTE_BYTE; Attr->vec_size = 2; Attr->signed_int_type = true; Attr->read_as_int_uint = true; break;
    case VC7_VFMT_R8G8B8A8_SNORM:
        Attr->type = ATTRIBUTE_BYTE; Attr->vec_size = 0; Attr->signed_int_type = true; Attr->normalized_int_type = true; break;
    case VC7_VFMT_R8G8B8A8_SINT:
        Attr->type = ATTRIBUTE_BYTE; Attr->vec_size = 0; Attr->signed_int_type = true; Attr->read_as_int_uint = true; break;
    case VC7_VFMT_R16_FLOAT:
        Attr->type = ATTRIBUTE_HALF_FLOAT; Attr->vec_size = 1; break;
    case VC7_VFMT_R16_UNORM:
        Attr->type = ATTRIBUTE_SHORT; Attr->vec_size = 1; Attr->normalized_int_type = true; break;
    case VC7_VFMT_R16_SNORM:
        Attr->type = ATTRIBUTE_SHORT; Attr->vec_size = 1; Attr->signed_int_type = true; Attr->normalized_int_type = true; break;
    case VC7_VFMT_R16_UINT:
        Attr->type = ATTRIBUTE_SHORT; Attr->vec_size = 1; Attr->read_as_int_uint = true; break;
    case VC7_VFMT_R16_SINT:
        Attr->type = ATTRIBUTE_SHORT; Attr->vec_size = 1; Attr->signed_int_type = true; Attr->read_as_int_uint = true; break;
    case VC7_VFMT_R16G16_UINT:
        Attr->type = ATTRIBUTE_SHORT; Attr->vec_size = 2; Attr->read_as_int_uint = true; break;
    case VC7_VFMT_R16G16_SINT:
        Attr->type = ATTRIBUTE_SHORT; Attr->vec_size = 2; Attr->signed_int_type = true; Attr->read_as_int_uint = true; break;
    case VC7_VFMT_R16G16B16A16_UINT:
        Attr->type = ATTRIBUTE_SHORT; Attr->vec_size = 0; Attr->read_as_int_uint = true; break;
    case VC7_VFMT_R16G16B16A16_SINT:
        Attr->type = ATTRIBUTE_SHORT; Attr->vec_size = 0; Attr->signed_int_type = true; Attr->read_as_int_uint = true; break;
    case VC7_VFMT_R32G32_UINT:
        Attr->type = ATTRIBUTE_INT; Attr->vec_size = 2; Attr->read_as_int_uint = true; break;
    case VC7_VFMT_R32G32_SINT:
        Attr->type = ATTRIBUTE_INT; Attr->vec_size = 2; Attr->signed_int_type = true; Attr->read_as_int_uint = true; break;
    case VC7_VFMT_R32G32B32_UINT:
        Attr->type = ATTRIBUTE_INT; Attr->vec_size = 3; Attr->read_as_int_uint = true; break;
    case VC7_VFMT_R32G32B32_SINT:
        Attr->type = ATTRIBUTE_INT; Attr->vec_size = 3; Attr->signed_int_type = true; Attr->read_as_int_uint = true; break;
    case VC7_VFMT_R32G32B32A32_UINT:
        Attr->type = ATTRIBUTE_INT; Attr->vec_size = 0; Attr->read_as_int_uint = true; break;
    case VC7_VFMT_R32G32B32A32_SINT:
        Attr->type = ATTRIBUTE_INT; Attr->vec_size = 0; Attr->signed_int_type = true; Attr->read_as_int_uint = true; break;
    case VC7_VFMT_R10G10B10A2_UNORM:
        Attr->type = ATTRIBUTE_INT2_10_10_10; Attr->vec_size = 0; Attr->normalized_int_type = true; break;
    case VC7_VFMT_R10G10B10A2_UINT:
        Attr->type = ATTRIBUTE_INT2_10_10_10; Attr->vec_size = 0; Attr->read_as_int_uint = true; break;
    default:
        Attr->type = ATTRIBUTE_FLOAT; Attr->vec_size = 0; break;
    }
}

static uint8_t
Vc7GsOutputPrimitive(uint8_t MesaPrim)
{
    switch (MesaPrim) {
    case MESA_PRIM_POINTS:         return GEOMETRY_SHADER_POINTS;
    case MESA_PRIM_LINE_STRIP:     return GEOMETRY_SHADER_LINE_STRIP;
    case MESA_PRIM_TRIANGLE_STRIP:
    default:                       return GEOMETRY_SHADER_TRI_STRIP;
    }
}

static enum V3D71_Pack_Mode
Vc7SimdWidthToGsPackMode(uint32_t Width)
{
    switch (Width) {
    case 16u: return V3D_PACK_MODE_16_WAY;
    case 8u:  return V3D_PACK_MODE_8_WAY;
    case 4u:  return V3D_PACK_MODE_4_WAY;
    case 1u:  return V3D_PACK_MODE_1_WAY;
    default:  return V3D_PACK_MODE_16_WAY;
    }
}

static void
Vc7PackTesGsShaderParams(
    uint8_t *DstPtr,
    uint32_t GsSimd,
    uint32_t GsVpmOutputSize,
    uint32_t GsMaxVpmInputSizePerBatch
)
{
    VC7_PACK(DstPtr, TESSELLATION_GEOMETRY_SHADER_PARAMS, sp) {
        sp.tcs_batch_flush_mode                                = V3D_TCS_FLUSH_MODE_FULLY_PACKED;
        sp.per_patch_data_column_depth                         = 1;
        sp.tcs_output_segment_size_in_sectors                  = 1;
        sp.tcs_output_segment_pack_mode                        = V3D_PACK_MODE_16_WAY;
        sp.tes_output_segment_size_in_sectors                  = 1;
        sp.tes_output_segment_pack_mode                        = V3D_PACK_MODE_16_WAY;
        sp.gs_output_segment_size_in_sectors                   = GsVpmOutputSize;
        sp.gs_output_segment_pack_mode                         = Vc7SimdWidthToGsPackMode(GsSimd);
        sp.tbg_max_patches_per_tcs_batch                       = 1;
        sp.tbg_max_extra_vertex_segs_for_patches_after_first   = 0;
        sp.tbg_min_tcs_output_segments_required_in_play        = 1;
        sp.tbg_min_per_patch_data_segments_required_in_play    = 1;
        sp.tpg_max_patches_per_tes_batch                       = 1;
        sp.tpg_max_vertex_segments_per_tes_batch               = 0;
        sp.tpg_max_tcs_output_segments_per_tes_batch           = 1;
        sp.tpg_min_tes_output_segments_required_in_play        = 1;
        sp.gbg_max_tes_output_vertex_segments_per_gs_batch     = GsMaxVpmInputSizePerBatch;
        sp.gbg_min_gs_output_segments_required_in_play         = 1;
    }
}

bool
Vc7V3dPassEmitDraw(
    VC7_PASS_BUILDER *Pass,
    const VC7_DRAW_CALL *Draw
)
{
    if (!Pass || !Draw || !Draw->Program || Pass->Overflow) {
        return false;
    }
    if (Pass->BclPos + 512u >= Pass->BclCap - 1024u) {
        Pass->Overflow = true;
        return false;
    }

    const VC7_COMPILED_GRAPHICS *prog = Draw->Program;
    uint32_t instCount = (Draw->InstanceCount > 0) ? Draw->InstanceCount : 1u;
    bool hasStencil    = (Pass->Ds.Format == VC7_FMT_D24_UNORM_S8_UINT) ||
                         (Pass->Ds.Format == VC7_FMT_D32_FLOAT_S8X24_UINT && Pass->Ds.HasSeparateStencil);
    bool stencilEn     = Pass->Ds.Enabled && hasStencil && Draw->Depth.StencilEnable;

    const uint32_t stateMask = (Draw->StateDirtyMask != 0u) ? Draw->StateDirtyMask : VC7_DRAW_DIRTY_ALL;

    if (Draw->PipelineClean &&
        Pass->HasClipWindow &&
        Pass->HasViewport &&
        Pass->HasCfgBits &&
        Pass->HasShadeFlags &&
        Pass->HasBlendState &&
        Pass->HasWriteMask &&
        Pass->HasVcmCache) {
        goto emit_draw_packets;
    }

    /* 1. Scissor (CLIP_WINDOW) — deduplicate identical packed bytes across draws in pass */
    if (!Pass->HasClipWindow || (stateMask & VC7_DRAW_DIRTY_CLIP) != 0u) {
        uint32_t scL = Draw->Scissor.Left;
        uint32_t scT = Draw->Scissor.Top;
        uint32_t scR = (Draw->Scissor.Right  > scL) ? Draw->Scissor.Right  : Pass->Rt.Width;
        uint32_t scB = (Draw->Scissor.Bottom > scT) ? Draw->Scissor.Bottom : Pass->Rt.Height;
        if (scR > Pass->Rt.Width)  scR = Pass->Rt.Width;
        if (scB > Pass->Rt.Height) scB = Pass->Rt.Height;

        uint8_t cwPkt[V3D71_CLIP_WINDOW_length] = { 0 };
        VC7_PACK(cwPkt, CLIP_WINDOW, cw) {
            cw.clip_window_left_pixel_coordinate   = scL;
            cw.clip_window_bottom_pixel_coordinate = scT;
            cw.clip_window_width_in_pixels         = (scR > scL) ? (scR - scL) : 1u;
            cw.clip_window_height_in_pixels        = (scB > scT) ? (scB - scT) : 1u;
        }
        if (!Pass->HasClipWindow || memcmp(cwPkt, Pass->LastClipWindow, sizeof(cwPkt)) != 0) {
            if (Pass->BclPos + sizeof(cwPkt) <= Pass->BclCap) {
                memcpy(Pass->BclBuf + Pass->BclPos, cwPkt, sizeof(cwPkt));
                Pass->BclPos += (uint32_t)sizeof(cwPkt);
                memcpy(Pass->LastClipWindow, cwPkt, sizeof(cwPkt));
                Pass->HasClipWindow = true;
            }
        }
    }

    /* 2. Viewport & Clipper scaling (V3D 7.1 uses 1/64th pixel granularity!) */
    if (!Pass->HasViewport ||
        ((stateMask & VC7_DRAW_DIRTY_VIEWPORT) != 0u &&
         (Draw->Viewport.TopLeftX != Pass->LastViewport.TopLeftX ||
          Draw->Viewport.TopLeftY != Pass->LastViewport.TopLeftY ||
          Draw->Viewport.Width != Pass->LastViewport.Width ||
          Draw->Viewport.Height != Pass->LastViewport.Height ||
          Draw->Viewport.MinDepth != Pass->LastViewport.MinDepth ||
          Draw->Viewport.MaxDepth != Pass->LastViewport.MaxDepth ||
          Draw->Viewport.FlipYForD3d != Pass->LastViewport.FlipYForD3d))) {
        float vpHalfW = Draw->Viewport.Width * 0.5f;
        float vpHalfH = Draw->Viewport.FlipYForD3d ? (-Draw->Viewport.Height * 0.5f) : (Draw->Viewport.Height * 0.5f);
        float vpCenterX = Draw->Viewport.TopLeftX + Draw->Viewport.Width  * 0.5f;
        float vpCenterY = Draw->Viewport.TopLeftY + Draw->Viewport.Height * 0.5f;
        float zMin = Draw->Viewport.MinDepth;
        float zMax = Draw->Viewport.MaxDepth;

        VC7_EMIT(Pass->BclBuf, Pass->BclPos, Pass->BclCap, CLIPPER_XY_SCALING, cxy) {
            cxy.viewport_half_width_in_1_64th_of_pixel  = vpHalfW * 64.0f;
            cxy.viewport_half_height_in_1_64th_of_pixel = vpHalfH * 64.0f;
        }
        VC7_EMIT(Pass->BclBuf, Pass->BclPos, Pass->BclCap, CLIPPER_Z_SCALE_AND_OFFSET, cz) {
            cz.viewport_z_scale_zc_to_zs  = (zMax - zMin);
            cz.viewport_z_offset_zc_to_zs = zMin;
        }
        VC7_EMIT(Pass->BclBuf, Pass->BclPos, Pass->BclCap, CLIPPER_Z_MIN_MAX_CLIPPING_PLANES, czmm) {
            czmm.minimum_zw = fminf(zMin, zMax);
            czmm.maximum_zw = fmaxf(zMin, zMax);
        }
        VC7_EMIT(Pass->BclBuf, Pass->BclPos, Pass->BclCap, VIEWPORT_OFFSET, vpo) {
            float fineX = vpCenterX;
            float fineY = vpCenterY;
            int32_t coarseX = 0;
            int32_t coarseY = 0;
            if (fineX < 0.0f) {
                int32_t blk = (int32_t)(((-fineX) + 63.9999f) / 64.0f);
                fineX += 64.0f * (float)blk;
                coarseX -= blk;
            }
            if (fineY < 0.0f) {
                int32_t blk = (int32_t)(((-fineY) + 63.9999f) / 64.0f);
                fineY += 64.0f * (float)blk;
                coarseY -= blk;
            }
            vpo.coarse_x = coarseX;
            vpo.fine_x   = fineX;
            vpo.coarse_y = coarseY;
            vpo.fine_y   = fineY;
        }
        Pass->LastViewport = Draw->Viewport;
        Pass->HasViewport  = true;
    }

    /* 3. Rasterizer, Depth, Stencil, Sample Mask & Depth Offset */
    uint32_t rtCnt = (Pass->RtCount > 0u && Pass->RtCount <= VC7_MAX_RENDER_TARGETS) ? Pass->RtCount : 1u;
    const bool checkCfg   = !Pass->HasCfgBits ||
                            (stateMask & (VC7_DRAW_DIRTY_RASTER_DS | VC7_DRAW_DIRTY_BLEND |
                                          VC7_DRAW_DIRTY_VIEWPORT | VC7_DRAW_DIRTY_SHADE_VCM)) != 0u;
    const bool checkBlend = !Pass->HasBlendState || !Pass->HasWriteMask ||
                            (stateMask & (VC7_DRAW_DIRTY_BLEND | VC7_DRAW_DIRTY_SHADE_VCM)) != 0u;
    uint32_t blendEnableMask  = Pass->LastBlendEnableMask;
    uint32_t writeDisableMask = Pass->LastWriteDisableMask;
    if (checkCfg || checkBlend) {
        blendEnableMask  = 0u;
        writeDisableMask = 0u;
        for (uint32_t ri = 0; ri < rtCnt; ri++) {
            const VC7_BLEND_STATE *bs = (Draw->MrtCount > ri) ? &Draw->MrtBlends[ri] : &Draw->Blend;
            uint8_t wm = bs->DisableColorWrites ? 0u : (bs->WriteMask ? bs->WriteMask : 0xFu);
            if (!bs->DisableColorWrites && bs->Enabled && !(ri == 0u && prog->Fs.FsSoftwareBlend)) {
                blendEnableMask |= (1u << ri);
            }
            if (Pass->Rts[ri].Format == VC7_FMT_A8_UNORM) {
                wm = (wm & 0x8u) ? 0xFu : 0x0u;
            }
            writeDisableMask |= ((uint32_t)(~wm & 0xFu)) << (ri * 4u);
        }
    }

    if (checkBlend && Draw->HasSampleMask) {
        uint32_t sm = Draw->SampleMask & 0xFu;
        if (sm != Pass->LastSampleMask) {
            VC7_EMIT(Pass->BclBuf, Pass->BclPos, Pass->BclCap, SAMPLE_STATE, ss) {
                ss.coverage = 1.0f;
                ss.mask     = sm;
            }
            Pass->LastSampleMask = sm;
        }
    }

    if (checkCfg) {
        bool nonTriPrim = prog->HasGs
            ? (prog->Gs.GsOutPrimType == MESA_PRIM_POINTS ||
               prog->Gs.GsOutPrimType == MESA_PRIM_LINES  ||
               prog->Gs.GsOutPrimType == MESA_PRIM_LINE_STRIP)
            : (Draw->Topology == VC7_PRIM_POINTS ||
               Draw->Topology == VC7_PRIM_LINES  ||
               Draw->Topology == VC7_PRIM_LINE_STRIP ||
               Draw->Topology == VC7_PRIM_LINES_ADJ ||
               Draw->Topology == VC7_PRIM_LINE_STRIP_ADJ);
        bool enableFront = nonTriPrim || (Draw->Raster.CullMode != VC7_CULL_FRONT);
        bool enableBack  = nonTriPrim || (Draw->Raster.CullMode != VC7_CULL_BACK);
        /* V3D hardware treats visually-CW (+Y-down window det > 0) as forward-facing when
         * clockwise_primitives == false, and visually-CCW when clockwise_primitives == true
         * (Mesa v3dvx_cmd_buffer.c:2087). Both D3D11 (+Y-up clip + FlipYForD3d) and Vulkan
         * (+Y-down clip) map CW front-faces to det > 0 unless Viewport.Height < 0. */
        bool cwFront     = Draw->Raster.FrontCounterClockwise ^ (Draw->Viewport.Height < 0.0f);
        bool depthBiasEn = (Draw->Raster.DepthBias != 0.0f || Draw->Raster.SlopeScaledDepthBias != 0.0f);

        {
            uint8_t cfgPkt[V3D71_CFG_BITS_length] = { 0 };
            VC7_PACK(cfgPkt, CFG_BITS, cfg) {
                cfg.enable_forward_facing_primitive   = enableFront;
                cfg.enable_reverse_facing_primitive   = enableBack;
                cfg.clockwise_primitives              = cwFront;
                cfg.direct3d_provoking_vertex         = true;
                cfg.direct3d_point_fill_mode          = false;
                cfg.direct3d_wireframe_triangles_mode = Draw->Raster.Wireframe;
                cfg.rasterizer_oversample_mode        = (Pass->Msaa4x && Draw->Raster.MultisampleEnable) ? 1u : 0u;
                cfg.enable_depth_offset               = depthBiasEn;
                cfg.line_rasterization                = V3D_LINE_RASTERIZATION_PERP_END_CAPS;
                cfg.blend_enable                      = (blendEnableMask != 0u);
                cfg.stencil_enable                    = stencilEn;
                cfg.z_updates_enable                  = (Pass->Ds.Enabled && Draw->Depth.DepthTestEnable && Draw->Depth.DepthWriteEnable);
                cfg.depth_test_function               = (Pass->Ds.Enabled && Draw->Depth.DepthTestEnable)
                                                            ? (enum V3D71_Compare_Function)Draw->Depth.DepthFunc
                                                            : V3D_COMPARE_FUNC_ALWAYS;
                cfg.z_clipping_mode                   = Draw->Raster.DepthClipEnable
                                                            ? V3D_Z_CLIP_MODE_ZERO_TO_ONE
                                                            : V3D_Z_CLIP_MODE_NONE;
                cfg.z_clamp_mode                      = !Draw->Raster.DepthClipEnable;
            }
            if (!Pass->HasCfgBits || memcmp(cfgPkt, Pass->LastCfgBits, sizeof(cfgPkt)) != 0) {
                if (Pass->BclPos + sizeof(cfgPkt) <= Pass->BclCap) {
                    memcpy(Pass->BclBuf + Pass->BclPos, cfgPkt, sizeof(cfgPkt));
                    Pass->BclPos += (uint32_t)sizeof(cfgPkt);
                    memcpy(Pass->LastCfgBits, cfgPkt, sizeof(cfgPkt));
                    Pass->HasCfgBits = true;
                }
            }
        }

        if (stencilEn) {
            uint8_t stPkts[2u * V3D71_STENCIL_CFG_length] = { 0 };
            VC7_PACK(stPkts, STENCIL_CFG, sc) {
                sc.front_config          = true;
                sc.back_config           = false;
                sc.stencil_test_mask     = Draw->Depth.StencilReadMask;
                sc.stencil_write_mask    = Draw->Depth.StencilWriteMask;
                sc.stencil_ref_value     = Draw->Depth.StencilRef;
                sc.stencil_test_function = (enum V3D71_Compare_Function)Draw->Depth.Front.Func;
                sc.stencil_pass_op       = (enum V3D71_Stencil_Op)Draw->Depth.Front.PassOp;
                sc.depth_test_fail_op    = (enum V3D71_Stencil_Op)Draw->Depth.Front.DepthFailOp;
                sc.stencil_test_fail_op  = (enum V3D71_Stencil_Op)Draw->Depth.Front.FailOp;
            }
            VC7_PACK(stPkts + V3D71_STENCIL_CFG_length, STENCIL_CFG, sc) {
                sc.front_config          = false;
                sc.back_config           = true;
                sc.stencil_test_mask     = Draw->Depth.StencilReadMask;
                sc.stencil_write_mask    = Draw->Depth.StencilWriteMask;
                sc.stencil_ref_value     = Draw->Depth.StencilRef;
                sc.stencil_test_function = (enum V3D71_Compare_Function)Draw->Depth.Back.Func;
                sc.stencil_pass_op       = (enum V3D71_Stencil_Op)Draw->Depth.Back.PassOp;
                sc.depth_test_fail_op    = (enum V3D71_Stencil_Op)Draw->Depth.Back.DepthFailOp;
                sc.stencil_test_fail_op  = (enum V3D71_Stencil_Op)Draw->Depth.Back.FailOp;
            }
            if (!Pass->HasStencilCfg || memcmp(stPkts, Pass->LastStencilCfg, sizeof(stPkts)) != 0) {
                if (Pass->BclPos + sizeof(stPkts) <= Pass->BclCap) {
                    memcpy(Pass->BclBuf + Pass->BclPos, stPkts, sizeof(stPkts));
                    Pass->BclPos += (uint32_t)sizeof(stPkts);
                    memcpy(Pass->LastStencilCfg, stPkts, sizeof(stPkts));
                    Pass->HasStencilCfg = true;
                }
            }
        }

        if (depthBiasEn) {
            uint8_t dbPkt[V3D71_DEPTH_OFFSET_length] = { 0 };
            VC7_PACK(dbPkt, DEPTH_OFFSET, bias) {
                bias.depth_offset_factor = Draw->Raster.SlopeScaledDepthBias;
                bias.depth_offset_units  = Draw->Raster.DepthBias;
                bias.limit               = Draw->Raster.DepthBiasClamp;
            }
            if (!Pass->HasDepthOffset || memcmp(dbPkt, Pass->LastDepthOffset, sizeof(dbPkt)) != 0) {
                if (Pass->BclPos + sizeof(dbPkt) <= Pass->BclCap) {
                    memcpy(Pass->BclBuf + Pass->BclPos, dbPkt, sizeof(dbPkt));
                    Pass->BclPos += (uint32_t)sizeof(dbPkt);
                    memcpy(Pass->LastDepthOffset, dbPkt, sizeof(dbPkt));
                    Pass->HasDepthOffset = true;
                }
            }
        }
    }

    /* 4. Shading interpolation flags (flat / noperspective / centroid from compiled FS) */
    if (!Pass->HasShadeFlags ||
        ((stateMask & VC7_DRAW_DIRTY_SHADE_VCM) != 0u &&
         (memcmp(prog->Fs.FsFlatShadeFlags, Pass->LastFlatShadeFlags, sizeof(Pass->LastFlatShadeFlags)) != 0 ||
          memcmp(prog->Fs.FsNoperspectiveFlags, Pass->LastNoperspFlags, sizeof(Pass->LastNoperspFlags)) != 0 ||
          memcmp(prog->Fs.FsCentroidFlags, Pass->LastCentroidFlags, sizeof(Pass->LastCentroidFlags)) != 0))) {
        if (!EmitVaryingFlags(Pass, prog->Fs.FsFlatShadeFlags, 0)) {
            VC7_EMIT(Pass->BclBuf, Pass->BclPos, Pass->BclCap, ZERO_ALL_FLAT_SHADE_FLAGS, zf) { (void)zf; }
        }
        if (!EmitVaryingFlags(Pass, prog->Fs.FsNoperspectiveFlags, 1)) {
            VC7_EMIT(Pass->BclBuf, Pass->BclPos, Pass->BclCap, ZERO_ALL_NON_PERSPECTIVE_FLAGS, zn) { (void)zn; }
        }
        if (!EmitVaryingFlags(Pass, prog->Fs.FsCentroidFlags, 2)) {
            VC7_EMIT(Pass->BclBuf, Pass->BclPos, Pass->BclCap, ZERO_ALL_CENTROID_FLAGS, zc) { (void)zc; }
        }
        memcpy(Pass->LastFlatShadeFlags, prog->Fs.FsFlatShadeFlags, sizeof(Pass->LastFlatShadeFlags));
        memcpy(Pass->LastNoperspFlags, prog->Fs.FsNoperspectiveFlags, sizeof(Pass->LastNoperspFlags));
        memcpy(Pass->LastCentroidFlags, prog->Fs.FsCentroidFlags, sizeof(Pass->LastCentroidFlags));
        Pass->HasShadeFlags = true;
    }

    /* 5. Blend state (supports 1..8 MRTs; masks computed above for CFG_BITS) */
    if (checkBlend) {
        bool blendSame = Pass->HasBlendState &&
                         Pass->LastBlendEnableMask == blendEnableMask &&
                         Pass->LastBlendRtCount == rtCnt;
        if (blendSame && blendEnableMask != 0u) {
            if (memcmp(Draw->Blend.BlendFactor, Pass->LastBlendFactor, sizeof(Pass->LastBlendFactor)) != 0) {
                blendSame = false;
            }
            for (uint32_t ri = 0; blendSame && ri < rtCnt; ri++) {
                if ((blendEnableMask & (1u << ri)) == 0u) continue;
                const VC7_BLEND_STATE *bs = (Draw->MrtCount > ri) ? &Draw->MrtBlends[ri] : &Draw->Blend;
                const VC7_BLEND_STATE *prev = &Pass->LastMrtBlends[ri];
                if (bs->ColorOp != prev->ColorOp || bs->SrcColor != prev->SrcColor || bs->DstColor != prev->DstColor ||
                    bs->AlphaOp != prev->AlphaOp || bs->SrcAlpha != prev->SrcAlpha || bs->DstAlpha != prev->DstAlpha) {
                    blendSame = false;
                }
            }
        }
        if (!blendSame) {
            VC7_EMIT(Pass->BclBuf, Pass->BclPos, Pass->BclCap, BLEND_ENABLES, be) {
                be.mask = blendEnableMask;
            }
            if (blendEnableMask != 0u) {
                for (uint32_t ri = 0; ri < rtCnt; ri++) {
                    if ((blendEnableMask & (1u << ri)) == 0u) continue;
                    const VC7_BLEND_STATE *bs = (Draw->MrtCount > ri) ? &Draw->MrtBlends[ri] : &Draw->Blend;
                    const VC7_PIXEL_FORMAT rtFmt = Pass->Rts[ri].Format;
                    if (rtFmt == VC7_FMT_A8_UNORM) {
                        VC7_EMIT(Pass->BclBuf, Pass->BclPos, Pass->BclCap, BLEND_CFG, bc) {
                            bc.render_target_mask     = (1u << ri);
                            bc.color_blend_mode       = (enum V3D71_Blend_Mode)bs->AlphaOp;
                            bc.color_blend_src_factor = Vc7MapBlendFactorForA8Rt(bs->SrcAlpha);
                            bc.color_blend_dst_factor = Vc7MapBlendFactorForA8Rt(bs->DstAlpha);
                            bc.alpha_blend_mode       = (enum V3D71_Blend_Mode)bs->AlphaOp;
                            bc.alpha_blend_src_factor = (enum V3D71_Blend_Factor)VC7_BF_ONE;
                            bc.alpha_blend_dst_factor = (enum V3D71_Blend_Factor)VC7_BF_ZERO;
                        }
                    } else {
                        const bool dstAlphaOne = Vc7FormatHasNoAlpha(rtFmt);
                        VC7_EMIT(Pass->BclBuf, Pass->BclPos, Pass->BclCap, BLEND_CFG, bc) {
                            bc.render_target_mask     = (1u << ri);
                            bc.color_blend_mode       = (enum V3D71_Blend_Mode)bs->ColorOp;
                            bc.color_blend_src_factor = Vc7MapBlendFactor(bs->SrcColor, dstAlphaOne);
                            bc.color_blend_dst_factor = Vc7MapBlendFactor(bs->DstColor, dstAlphaOne);
                            bc.alpha_blend_mode       = (enum V3D71_Blend_Mode)bs->AlphaOp;
                            bc.alpha_blend_src_factor = Vc7MapBlendFactor(bs->SrcAlpha, dstAlphaOne);
                            bc.alpha_blend_dst_factor = Vc7MapBlendFactor(bs->DstAlpha, dstAlphaOne);
                        }
                    }
                    Pass->LastMrtBlends[ri] = *bs;
                }
                VC7_EMIT(Pass->BclBuf, Pass->BclPos, Pass->BclCap, BLEND_CONSTANT_COLOR, bcc) {
                    bcc.red_f16   = _mesa_float_to_half(Draw->Blend.BlendFactor[0]);
                    bcc.green_f16 = _mesa_float_to_half(Draw->Blend.BlendFactor[1]);
                    bcc.blue_f16  = _mesa_float_to_half(Draw->Blend.BlendFactor[2]);
                    bcc.alpha_f16 = _mesa_float_to_half(Draw->Blend.BlendFactor[3]);
                }
                memcpy(Pass->LastBlendFactor, Draw->Blend.BlendFactor, sizeof(Pass->LastBlendFactor));
            }
            Pass->LastBlendEnableMask = blendEnableMask;
            Pass->LastBlendRtCount    = rtCnt;
            Pass->HasBlendState       = true;
        }

        if (!Pass->HasWriteMask || Pass->LastWriteDisableMask != writeDisableMask) {
            VC7_EMIT(Pass->BclBuf, Pass->BclPos, Pass->BclCap, COLOR_WRITE_MASKS, cwm) {
                cwm.mask = writeDisableMask; /* V3D bit=1 disables write */
            }
            Pass->LastWriteDisableMask = writeDisableMask;
            Pass->HasWriteMask         = true;
        }
    }

    /* 6. VCM cache size */
    if (!Pass->HasVcmCache || (stateMask & VC7_DRAW_DIRTY_SHADE_VCM) != 0u) {
        uint32_t vcmBin = prog->VpmBinVc ? prog->VpmBinVc : 1u;
        uint32_t vcmRen = prog->VpmVsVc  ? prog->VpmVsVc  : 1u;
        if (!Pass->HasVcmCache || Pass->LastVcmBin != vcmBin || Pass->LastVcmRen != vcmRen) {
            VC7_EMIT(Pass->BclBuf, Pass->BclPos, Pass->BclCap, VCM_CACHE_SIZE, vcm) {
                vcm.number_of_16_vertex_batches_for_binning   = vcmBin;
                vcm.number_of_16_vertex_batches_for_rendering = vcmRen;
            }
            Pass->LastVcmBin  = vcmBin;
            Pass->LastVcmRen  = vcmRen;
            Pass->HasVcmCache = true;
        }
    }

emit_draw_packets:
    /* 7. Emit draw packet(s) with V3D 7.1 native BASE_VERTEX_BASE_INSTANCE, byte-addressed
     *    INDEXED_PRIM_LIST.index_offset, D3D11 strip-cut primitive restart, and hardware instancing! */
    const uint32_t attrCount = (Draw->AttrCount <= VC7_MAX_VERTEX_ATTRIBS)
        ? Draw->AttrCount
        : VC7_MAX_VERTEX_ATTRIBS;
    bool canHwInstance = true;
    for (uint32_t a = 0; a < attrCount; a++) {
        uint32_t div = Draw->Attrs[a].InstanceDivisor;
        if (div > 0xFFFFu || (Draw->StartInstance > 0u && div > 1u)) {
            canHwInstance = false;
            break;
        }
    }
    uint32_t loopCount   = canHwInstance ? 1u : instCount;
    uint32_t hwInstCount = canHwInstance ? instCount : 1u;
    uint32_t firstVertexOrBase = Draw->Indexed ? (uint32_t)Draw->BaseVertex : Draw->StartIndexOrVertex;
    bool primRestart = (Draw->Topology == VC7_PRIM_TRIANGLE_STRIP ||
                        Draw->Topology == VC7_PRIM_LINE_STRIP);

    for (uint32_t inst = 0; inst < loopCount; inst++) {
        uint32_t curInst = Draw->StartInstance + inst;

        uint32_t coordUnifVa = WriteUniformStream(Pass->Arena, Pass, &prog->Coord, &Draw->Viewport, &Draw->VsBindings, NULL,                   curInst, firstVertexOrBase, NULL, 0, &Pass->ZeroUnifGpuVa, &Pass->LastUnif[0]);
        uint32_t vsUnifVa    = WriteUniformStream(Pass->Arena, Pass, &prog->Vs,    &Draw->Viewport, &Draw->VsBindings, NULL,                   curInst, firstVertexOrBase, NULL, 0, &Pass->ZeroUnifGpuVa, &Pass->LastUnif[1]);
        uint32_t fsUnifVa    = WriteUniformStream(Pass->Arena, Pass, &prog->Fs,    &Draw->Viewport, &Draw->FsBindings, Draw->Blend.BlendFactor, curInst, firstVertexOrBase, NULL, 0, &Pass->ZeroUnifGpuVa, &Pass->LastUnif[2]);
        uint32_t gsBinUnifVa = 0u;
        uint32_t gsUnifVa    = 0u;
        if (prog->HasGs) {
            gsBinUnifVa = WriteUniformStream(Pass->Arena, Pass, &prog->GsBin, &Draw->Viewport, &Draw->GsBindings, NULL, curInst, firstVertexOrBase, NULL, 0, &Pass->ZeroUnifGpuVa, NULL);
            gsUnifVa    = WriteUniformStream(Pass->Arena, Pass, &prog->Gs,    &Draw->Viewport, &Draw->GsBindings, NULL, curInst, firstVertexOrBase, NULL, 0, &Pass->ZeroUnifGpuVa, NULL);
        }
        if (!coordUnifVa || !vsUnifVa || !fsUnifVa || (prog->HasGs && (!gsBinUnifVa || !gsUnifVa))) {
            Pass->Overflow = true;
            return false;
        }

        const bool turnOffEz = prog->Fs.FsDisableEz || !(Pass->Ds.Enabled && Draw->Depth.DepthTestEnable) || stencilEn;
        uint32_t emitAttrCount = (attrCount > 0) ? attrCount : 1u;
        uint32_t shaderRecVa = 0;

        const bool canReuseShaderRec =
            !prog->HasGs &&
            canHwInstance &&
            Pass->HasShaderRecCache &&
            Pass->LastShaderRecProg == prog &&
            Pass->LastShaderRecCoordCodeVa == Draw->CoordCodeGpuVa &&
            Pass->LastShaderRecVsCodeVa == Draw->VsCodeGpuVa &&
            Pass->LastShaderRecFsCodeVa == Draw->FsCodeGpuVa &&
            Pass->LastShaderRecCoordUnifVa == coordUnifVa &&
            Pass->LastShaderRecVsUnifVa == vsUnifVa &&
            Pass->LastShaderRecFsUnifVa == fsUnifVa &&
            Pass->LastShaderRecTurnOffEz == turnOffEz &&
            Pass->LastShaderRecAttrCount == attrCount &&
            (attrCount == 0u ||
             (Draw->AttrsClean &&
              Pass->HasAttrRecCache &&
              Pass->LastAttrRecCount == attrCount &&
              Pass->LastAttrRecProg == prog));

        if (canReuseShaderRec) {
            shaderRecVa = Pass->LastShaderRecVa;
        } else {
            const bool hasDrawIndex = Vc7V3dHasDrawIndex();
            const uint32_t glShaderRecLen = hasDrawIndex
                ? V3D71_GL_SHADER_STATE_RECORD_DRAW_INDEX_length
                : V3D71_GL_SHADER_STATE_RECORD_length;
            uint32_t gsPrefixBytes = prog->HasGs
                ? (V3D71_GEOMETRY_SHADER_STATE_RECORD_length +
                   V3D71_TESSELLATION_GEOMETRY_COMMON_PARAMS_length +
                   2u * V3D71_TESSELLATION_GEOMETRY_SHADER_PARAMS_length)
                : 0u;
            uint32_t recBytes = gsPrefixBytes +
                                glShaderRecLen +
                                emitAttrCount * V3D71_GL_SHADER_STATE_ATTRIBUTE_RECORD_length;
            uint8_t *shaderRec = Vc7V3dArenaAlloc(Pass->Arena, recBytes, 32u, &shaderRecVa);
            if (!shaderRec) {
                Pass->Overflow = true;
                return false;
            }

            /* Pack shader & attribute state records in L1-cached stack memory first so VC7_PACK
             * bitfields and LastAttrRecBytes caching never read from MmWriteCombined Pass->Arena! */
            uint8_t stackShaderRec[640];
            uint8_t *workRec  = (recBytes <= sizeof(stackShaderRec)) ? stackShaderRec : shaderRec;
            uint8_t *glRecPtr = workRec;
            if (prog->HasGs) {
                VC7_PACK(glRecPtr, GEOMETRY_SHADER_STATE_RECORD, gsr) {
                    gsr.geometry_bin_mode_shader_code_address                  = Draw->GsBinCodeGpuVa;
                    gsr.geometry_bin_mode_shader_4_way_threadable              = (prog->GsBin.Threads == 4);
                    gsr.geometry_bin_mode_shader_start_in_final_thread_section = prog->GsBin.SingleSeg;
                    gsr.geometry_bin_mode_shader_uniforms_address              = gsBinUnifVa;
                    gsr.geometry_render_mode_shader_code_address               = Draw->GsCodeGpuVa;
                    gsr.geometry_render_mode_shader_4_way_threadable           = (prog->Gs.Threads == 4);
                    gsr.geometry_render_mode_shader_start_in_final_thread_section = prog->Gs.SingleSeg;
                    gsr.geometry_render_mode_shader_uniforms_address           = gsUnifVa;
                }
                glRecPtr += V3D71_GEOMETRY_SHADER_STATE_RECORD_length;

                VC7_PACK(glRecPtr, TESSELLATION_GEOMETRY_COMMON_PARAMS, gcp) {
                    gcp.tessellation_type             = TESSELLATION_TYPE_TRIANGLE;
                    gcp.tessellation_point_mode       = false;
                    gcp.tessellation_edge_spacing     = TESSELLATION_EDGE_SPACING_EVEN;
                    gcp.tessellation_clockwise        = true;
                    gcp.tessellation_invocations      = 1;
                    gcp.geometry_shader_output_format = Vc7GsOutputPrimitive(prog->Gs.GsOutPrimType);
                    gcp.geometry_shader_instances     = prog->Gs.GsNumInvocations & 0x1Fu;
                }
                glRecPtr += V3D71_TESSELLATION_GEOMETRY_COMMON_PARAMS_length;

                Vc7PackTesGsShaderParams(glRecPtr, prog->VpmBinGsWidth, prog->VpmBinGd, prog->VpmBinGv);
                glRecPtr += V3D71_TESSELLATION_GEOMETRY_SHADER_PARAMS_length;

                Vc7PackTesGsShaderParams(glRecPtr, prog->VpmGsWidth, prog->VpmGd, prog->VpmGv);
                glRecPtr += V3D71_TESSELLATION_GEOMETRY_SHADER_PARAMS_length;
            }

            /* 2712D0 (V3D 7.1.10, rev >= 10) added cs/vs basevertex & drawindex fields,
             * shuffling bits 5..23 in GL_SHADER_STATE_RECORD (Mesa v3dx_draw.c / v3dvx_pipeline.c). */
            if (hasDrawIndex) {
                VC7_PACK(glRecPtr, GL_SHADER_STATE_RECORD_DRAW_INDEX, sh) {
                    sh.enable_clipping = true;
                    sh.point_size_in_shaded_vertex_data = prog->HasGs ? prog->Gs.WritesPsiz : prog->Vs.WritesPsiz;
                    sh.fragment_shader_does_z_writes = prog->Fs.FsWritesZ;
                    sh.turn_off_early_z_test         = turnOffEz;
                    sh.fragment_shader_uses_real_pixel_centre_w_in_addition_to_centroid_w2 = prog->Fs.FsUsesCenterW;
                    sh.do_scoreboard_wait_on_first_thread_switch = prog->Fs.FsLockScoreboardOnFirstThrsw;
                    sh.disable_implicit_point_line_varyings      = !prog->Fs.FsUsesImplicitPointLine;
                    sh.number_of_varyings_in_fragment_shader     = prog->Fs.FsNumInputs;

                    sh.any_shader_reads_hardware_written_primitive_id =
                        (prog->HasGs && prog->Gs.GsUsesPid) || prog->Fs.FsUsesPid;
                    sh.insert_primitive_id_as_first_varying_to_fragment_shader =
                        !prog->HasGs && prog->Fs.FsUsesPid;

                    sh.vertex_id_read_by_coordinate_shader        = prog->Coord.UsesVid;
                    sh.base_instance_id_read_by_coordinate_shader = prog->Coord.UsesBiid;
                    sh.instance_id_read_by_coordinate_shader      = prog->Coord.UsesIid;
                    sh.vertex_id_read_by_vertex_shader            = prog->Vs.UsesVid;
                    sh.base_instance_id_read_by_vertex_shader     = prog->Vs.UsesBiid;
                    sh.instance_id_read_by_vertex_shader          = prog->Vs.UsesIid;

                    sh.coordinate_shader_input_vpm_segment_size  = prog->Coord.VpmInputSize;
                    sh.vertex_shader_input_vpm_segment_size      = prog->Vs.VpmInputSize;
                    sh.coordinate_shader_output_vpm_segment_size = prog->Coord.VpmOutputSize;
                    sh.vertex_shader_output_vpm_segment_size     = prog->Vs.VpmOutputSize;

                    sh.min_coord_shader_input_segments_required_in_play = prog->VpmBinAs ? prog->VpmBinAs : 1u;
                    sh.min_vertex_shader_input_segments_required_in_play = prog->VpmVsAs ? prog->VpmVsAs : 1u;
                    sh.min_coord_shader_output_segments_required_in_play_in_addition_to_vcm_cache_size  = prog->VpmBinVe;
                    sh.min_vertex_shader_output_segments_required_in_play_in_addition_to_vcm_cache_size = prog->VpmVsVe;

                    sh.coordinate_shader_4_way_threadable = (prog->Coord.Threads == 4);
                    sh.vertex_shader_4_way_threadable     = (prog->Vs.Threads == 4);
                    sh.fragment_shader_4_way_threadable   = (prog->Fs.Threads == 4);
                    sh.coordinate_shader_start_in_final_thread_section = prog->Coord.SingleSeg;
                    sh.vertex_shader_start_in_final_thread_section     = prog->Vs.SingleSeg;
                    sh.fragment_shader_start_in_final_thread_section   = prog->Fs.SingleSeg;

                    sh.coordinate_shader_code_address     = Draw->CoordCodeGpuVa;
                    sh.vertex_shader_code_address         = Draw->VsCodeGpuVa;
                    sh.fragment_shader_code_address       = Draw->FsCodeGpuVa;
                    sh.coordinate_shader_uniforms_address = coordUnifVa;
                    sh.vertex_shader_uniforms_address     = vsUnifVa;
                    sh.fragment_shader_uniforms_address   = fsUnifVa;
                }
            } else {
                VC7_PACK(glRecPtr, GL_SHADER_STATE_RECORD, sh) {
                    sh.enable_clipping = true;
                    sh.point_size_in_shaded_vertex_data = prog->HasGs ? prog->Gs.WritesPsiz : prog->Vs.WritesPsiz;
                    sh.fragment_shader_does_z_writes = prog->Fs.FsWritesZ;
                    sh.turn_off_early_z_test         = turnOffEz;
                    sh.fragment_shader_uses_real_pixel_centre_w_in_addition_to_centroid_w2 = prog->Fs.FsUsesCenterW;
                    sh.do_scoreboard_wait_on_first_thread_switch = prog->Fs.FsLockScoreboardOnFirstThrsw;
                    sh.disable_implicit_point_line_varyings      = !prog->Fs.FsUsesImplicitPointLine;
                    sh.number_of_varyings_in_fragment_shader     = prog->Fs.FsNumInputs;

                    sh.any_shader_reads_hardware_written_primitive_id =
                        (prog->HasGs && prog->Gs.GsUsesPid) || prog->Fs.FsUsesPid;
                    sh.insert_primitive_id_as_first_varying_to_fragment_shader =
                        !prog->HasGs && prog->Fs.FsUsesPid;

                    sh.vertex_id_read_by_coordinate_shader        = prog->Coord.UsesVid;
                    sh.base_instance_id_read_by_coordinate_shader = prog->Coord.UsesBiid;
                    sh.instance_id_read_by_coordinate_shader      = prog->Coord.UsesIid;
                    sh.vertex_id_read_by_vertex_shader            = prog->Vs.UsesVid;
                    sh.base_instance_id_read_by_vertex_shader     = prog->Vs.UsesBiid;
                    sh.instance_id_read_by_vertex_shader          = prog->Vs.UsesIid;

                    sh.coordinate_shader_input_vpm_segment_size  = prog->Coord.VpmInputSize;
                    sh.vertex_shader_input_vpm_segment_size      = prog->Vs.VpmInputSize;
                    sh.coordinate_shader_output_vpm_segment_size = prog->Coord.VpmOutputSize;
                    sh.vertex_shader_output_vpm_segment_size     = prog->Vs.VpmOutputSize;

                    sh.min_coord_shader_input_segments_required_in_play = prog->VpmBinAs ? prog->VpmBinAs : 1u;
                    sh.min_vertex_shader_input_segments_required_in_play = prog->VpmVsAs ? prog->VpmVsAs : 1u;
                    sh.min_coord_shader_output_segments_required_in_play_in_addition_to_vcm_cache_size  = prog->VpmBinVe;
                    sh.min_vertex_shader_output_segments_required_in_play_in_addition_to_vcm_cache_size = prog->VpmVsVe;

                    sh.coordinate_shader_4_way_threadable = (prog->Coord.Threads == 4);
                    sh.vertex_shader_4_way_threadable     = (prog->Vs.Threads == 4);
                    sh.fragment_shader_4_way_threadable   = (prog->Fs.Threads == 4);
                    sh.coordinate_shader_start_in_final_thread_section = prog->Coord.SingleSeg;
                    sh.vertex_shader_start_in_final_thread_section     = prog->Vs.SingleSeg;
                    sh.fragment_shader_start_in_final_thread_section   = prog->Fs.SingleSeg;

                    sh.coordinate_shader_code_address     = Draw->CoordCodeGpuVa;
                    sh.vertex_shader_code_address         = Draw->VsCodeGpuVa;
                    sh.fragment_shader_code_address       = Draw->FsCodeGpuVa;
                    sh.coordinate_shader_uniforms_address = coordUnifVa;
                    sh.vertex_shader_uniforms_address     = vsUnifVa;
                    sh.fragment_shader_uniforms_address   = fsUnifVa;
                }
            }

            uint8_t *attrPtr = glRecPtr + glShaderRecLen;
            if (attrCount > 0) {
                uint32_t attrBytes = attrCount * V3D71_GL_SHADER_STATE_ATTRIBUTE_RECORD_length;
                if (Draw->AttrsClean &&
                    canHwInstance &&
                    Pass->HasAttrRecCache &&
                    Pass->LastAttrRecCount == attrCount &&
                    Pass->LastAttrRecProg == prog &&
                    attrBytes <= sizeof(Pass->LastAttrRecBytes)) {
                    memcpy(attrPtr, Pass->LastAttrRecBytes, attrBytes);
                } else {
                    bool csLoadedAny = false;
                    bool vsLoadedAny = false;
                    bool csUsesBuiltins = prog->Coord.UsesIid || prog->Coord.UsesBiid || prog->Coord.UsesVid;
                    bool vsUsesBuiltins = prog->Vs.UsesIid || prog->Vs.UsesBiid || prog->Vs.UsesVid;
                    for (uint32_t a = 0; a < attrCount; a++) {
                        const VC7_VERTEX_ATTR *va = &Draw->Attrs[a];
                        uint32_t loc = (va->Location < VC7_MAX_VERTEX_ATTRIBS) ? va->Location : a;
                        uint32_t origCsVals = prog->Coord.VattrSizes[loc];
                        uint32_t origVsVals = prog->Vs.VattrSizes[loc];
                        uint32_t csVals = origCsVals;
                        uint32_t vsVals = origVsVals;
                        if (csVals > 0) csLoadedAny = true;
                        if (vsVals > 0) vsLoadedAny = true;
                        /* GFXH-930 / GFXH-1602: both CS and VS must read >= 1 attribute, and
                         * attribute 0 must be active when builtins (VertexID/InstanceID) are used. */
                        if (a == 0 && csUsesBuiltins && !csLoadedAny) {
                            csVals = 1; csLoadedAny = true;
                        } else if (a == attrCount - 1u && !csLoadedAny) {
                            csVals = 1; csLoadedAny = true;
                        }
                        if (a == 0 && vsUsesBuiltins && !vsLoadedAny) {
                            vsVals = 1; vsLoadedAny = true;
                        } else if (a == attrCount - 1u && !vsLoadedAny) {
                            vsVals = 1; vsLoadedAny = true;
                        }

                        if (origCsVals == 0u && origVsVals == 0u) {
                            VC7_PACK(attrPtr + a * V3D71_GL_SHADER_STATE_ATTRIBUTE_RECORD_length,
                                     GL_SHADER_STATE_ATTRIBUTE_RECORD, rec) {
                                rec.address          = shaderRecVa;
                                rec.type             = ATTRIBUTE_FLOAT;
                                rec.vec_size         = 1;
                                rec.stride           = 0u;
                                rec.instance_divisor = 0u;
                                rec.maximum_index    = 0xFFFFFFu;
                                rec.number_of_values_read_by_coordinate_shader = csVals;
                                rec.number_of_values_read_by_vertex_shader     = vsVals;
                            }
                            continue;
                        }

                        uint32_t elemAddr  = va->BufferGpuVa + va->OffsetBytes;
                        uint32_t stride    = va->StrideBytes;
                        uint32_t hwDivisor = 0u;
                        if (va->InstanceDivisor > 0u) {
                            if (canHwInstance) {
                                /* V3D 7.1 BASE_VERTEX_BASE_INSTANCE adds base_instance * stride in hardware;
                                 * never pre-add curInst * stride here or per-instance data double-offsets! */
                                hwDivisor = va->InstanceDivisor;
                            } else {
                                /* StartInstance > 0 && divisor > 1 software-unrolled fallback */
                                uint32_t instStep = curInst / va->InstanceDivisor;
                                elemAddr += instStep * stride;
                                stride    = 0u;
                                hwDivisor = 0u;
                            }
                        }

                        VC7_PACK(attrPtr + a * V3D71_GL_SHADER_STATE_ATTRIBUTE_RECORD_length,
                                 GL_SHADER_STATE_ATTRIBUTE_RECORD, rec) {
                            FillVertexAttrType(va->Format, &rec);
                            rec.address          = elemAddr;
                            rec.stride           = stride;
                            rec.instance_divisor = hwDivisor;
                            rec.maximum_index    = 0xFFFFFFu;
                            rec.number_of_values_read_by_coordinate_shader = csVals;
                            rec.number_of_values_read_by_vertex_shader     = vsVals;
                        }
                    }
                    if (canHwInstance && attrBytes <= sizeof(Pass->LastAttrRecBytes)) {
                        memcpy(Pass->LastAttrRecBytes, attrPtr, attrBytes);
                        Pass->LastAttrRecCount = attrCount;
                        Pass->LastAttrRecProg  = prog;
                        Pass->HasAttrRecCache  = true;
                    } else {
                        Pass->HasAttrRecCache = false;
                    }
                }
            } else {
                /* GFXH-930 / GFXH-1602 dummy attribute for SV_VertexID-only shaders */
                VC7_PACK(attrPtr, GL_SHADER_STATE_ATTRIBUTE_RECORD, rec) {
                    rec.address  = shaderRecVa;
                    rec.type     = ATTRIBUTE_FLOAT;
                    rec.vec_size = 1;
                    rec.stride   = 0;
                    rec.maximum_index = 0xFFFFFFu;
                    rec.number_of_values_read_by_coordinate_shader = 1;
                    rec.number_of_values_read_by_vertex_shader     = 1;
                }
            }
            if (workRec == stackShaderRec) {
                memcpy(shaderRec, stackShaderRec, recBytes);
            }

            if (!prog->HasGs && canHwInstance) {
                Pass->HasShaderRecCache        = true;
                Pass->LastShaderRecVa          = shaderRecVa;
                Pass->LastShaderRecProg        = prog;
                Pass->LastShaderRecCoordCodeVa = Draw->CoordCodeGpuVa;
                Pass->LastShaderRecVsCodeVa    = Draw->VsCodeGpuVa;
                Pass->LastShaderRecFsCodeVa    = Draw->FsCodeGpuVa;
                Pass->LastShaderRecCoordUnifVa = coordUnifVa;
                Pass->LastShaderRecVsUnifVa    = vsUnifVa;
                Pass->LastShaderRecFsUnifVa    = fsUnifVa;
                Pass->LastShaderRecTurnOffEz   = turnOffEz;
                Pass->LastShaderRecAttrCount   = attrCount;
            } else {
                Pass->HasShaderRecCache = false;
            }
        }

        uint8_t localBcl[64];
        uint32_t localBclPos = 0u;
        const uint32_t localBclCap = sizeof(localBcl);

        if (prog->HasGs) {
            VC7_EMIT(localBcl, localBclPos, localBclCap, GL_SHADER_STATE_INCLUDING_GS, gs) {
                gs.address                    = shaderRecVa;
                gs.number_of_attribute_arrays = emitAttrCount;
            }
        } else {
            VC7_EMIT(localBcl, localBclPos, localBclCap, GL_SHADER_STATE, gs) {
                gs.address                    = shaderRecVa;
                gs.number_of_attribute_arrays = emitAttrCount;
            }
        }

        /* V3D 7.1 BASE_VERTEX_BASE_INSTANCE applies signed BaseVertex & BaseInstance to the next draw call */
        uint32_t hwBaseInstance = canHwInstance ? curInst : 0u;
        if ((Draw->Indexed && Draw->BaseVertex != 0) || hwBaseInstance != 0u) {
            VC7_EMIT(localBcl, localBclPos, localBclCap, BASE_VERTEX_BASE_INSTANCE, base) {
                base.base_instance = hwBaseInstance;
                base.base_vertex   = Draw->Indexed ? (uint32_t)Draw->BaseVertex : 0u;
            }
        }

        bool useInstancedPacket = canHwInstance &&
            (hwInstCount > 1u || hwBaseInstance > 0u || prog->Vs.UsesIid || prog->Coord.UsesIid);

        if (Draw->Indexed) {
            uint32_t indexByteOffset = Draw->StartIndexOrVertex * (Draw->Index32Bit ? 4u : 2u);
            if (!Pass->HasIndexBuffer ||
                Pass->LastIndexBufferGpuVa != Draw->IndexBufferGpuVa ||
                Pass->LastIndexBufferSizeBytes != Draw->IndexBufferSizeBytes) {
                VC7_EMIT(localBcl, localBclPos, localBclCap, INDEX_BUFFER_SETUP, ib) {
                    ib.address = Draw->IndexBufferGpuVa;
                    ib.size    = Draw->IndexBufferSizeBytes;
                }
                Pass->HasIndexBuffer           = true;
                Pass->LastIndexBufferGpuVa     = Draw->IndexBufferGpuVa;
                Pass->LastIndexBufferSizeBytes = Draw->IndexBufferSizeBytes;
            }
            if (useInstancedPacket) {
                VC7_EMIT(localBcl, localBclPos, localBclCap, INDEXED_INSTANCED_PRIM_LIST, ip) {
                    ip.mode                      = (enum V3D71_Primitive)Draw->Topology;
                    ip.index_type                = Draw->Index32Bit ? INDEX_TYPE_32_BIT : INDEX_TYPE_16_BIT;
                    ip.instance_length           = Draw->IndexOrVertexCount;
                    ip.number_of_instances       = hwInstCount;
                    ip.index_offset              = indexByteOffset;
                    ip.enable_primitive_restarts = primRestart;
                }
            } else {
                VC7_EMIT(localBcl, localBclPos, localBclCap, INDEXED_PRIM_LIST, ip) {
                    ip.mode                      = (enum V3D71_Primitive)Draw->Topology;
                    ip.index_type                = Draw->Index32Bit ? INDEX_TYPE_32_BIT : INDEX_TYPE_16_BIT;
                    ip.length                    = Draw->IndexOrVertexCount;
                    ip.index_offset              = indexByteOffset;
                    ip.enable_primitive_restarts = primRestart;
                }
            }
        } else {
            if (useInstancedPacket) {
                VC7_EMIT(localBcl, localBclPos, localBclCap, VERTEX_ARRAY_INSTANCED_PRIMS, vp) {
                    vp.mode                  = (enum V3D71_Primitive)Draw->Topology;
                    vp.instance_length       = Draw->IndexOrVertexCount;
                    vp.number_of_instances   = hwInstCount;
                    vp.index_of_first_vertex = Draw->StartIndexOrVertex;
                }
            } else {
                VC7_EMIT(localBcl, localBclPos, localBclCap, VERTEX_ARRAY_PRIMS, vp) {
                    vp.mode                  = (enum V3D71_Primitive)Draw->Topology;
                    vp.length                = Draw->IndexOrVertexCount;
                    vp.index_of_first_vertex = Draw->StartIndexOrVertex;
                }
            }
        }
        if (Pass->BclPos + localBclPos <= Pass->BclCap) {
            memcpy(Pass->BclBuf + Pass->BclPos, localBcl, localBclPos);
            Pass->BclPos += localBclPos;
        } else {
            Pass->Overflow = true;
            return false;
        }
    }

    Pass->HasDraws = true;
    return true;
}

bool
Vc7V3dPassEndEx(
    VC7_PASS_BUILDER *Pass,
    uint32_t QmaGpuVa,
    uint32_t QmsBytes,
    uint32_t QtsGpuVa,
    uint32_t QtsBytes,
    bool TargetIsCached,
    struct _VC7_CMD_PACKET *OutPacket
)
{
    if (!Pass || !OutPacket || Pass->Overflow || !Pass->Arena) {
        return false;
    }
    const bool hasDraws = Pass->HasDraws;
    if (hasDraws) {
        uint32_t reqQts = Vc7V3dPassRequiredQtsBytes(Pass);
        if (QtsBytes < reqQts) {
            return false;
        }
    }

    uint32_t bclLen = 0u;
    if (hasDraws) {
        /* 1. Terminate BCL with FLUSH (4) + 1024-byte cle_readahead zero tail */
        VC7_EMIT(Pass->BclBuf, Pass->BclPos, Pass->BclCap, FLUSH, fl) { (void)fl; }
        bclLen = Pass->BclPos;
        if (bclLen + 1024u <= Pass->BclCap) {
            memset(Pass->BclBuf + bclLen, 0, 1024u);
        }
    } else if (Pass->Arena->Offset == Pass->BclStartOff + Pass->BclCap) {
        /* RCL-only 0-draw clear pass: reclaim unused BCL reservation before allocating indBuf + rclBuf */
        Pass->Arena->Offset = Pass->BclStartOff;
    }

    /* Keep Pass->Rts[0] synchronized if caller mutated Pass->Rt directly */
    uint32_t rtCnt = (Pass->RtCount > 0u && Pass->RtCount <= VC7_MAX_RENDER_TARGETS) ? Pass->RtCount : 1u;
    Pass->Rts[0] = Pass->Rt;

    /* 2. Build Indirect Per-Tile Generic Tile List (supports up to 8 MRTs + separate Z/S + 4x MSAA) */
    uint32_t indAlloc = (rtCnt <= 2u && !Pass->Ds.HasSeparateStencil) ? 256u : 512u;
    uint32_t indVa = 0;
    uint8_t *indBuf = Vc7V3dArenaAlloc(Pass->Arena, indAlloc, 64u, &indVa);
    if (!indBuf) return false;
    uint32_t indPos = 0;
    const uint32_t indCap = indAlloc - 64u;
    enum V3D71_Decimate_Mode decMode = Pass->Msaa4x ? V3D_DECIMATE_MODE_ALL_SAMPLES : V3D_DECIMATE_MODE_SAMPLE_0;

    VC7_EMIT(indBuf, indPos, indCap, TILE_COORDINATES_IMPLICIT, tc) { (void)tc; }

    /* Optional load existing RTs (0..rtCnt-1) / Depth / Separate Stencil before executing binned primitives */
    for (uint32_t ri = 0; ri < rtCnt; ri++) {
        const VC7_RT_DESC *rt = &Pass->Rts[ri];
        if (rt->LoadExisting && rt->GpuVa != 0) {
            VC7_EMIT(indBuf, indPos, indCap, LOAD_TILE_BUFFER_GENERAL, ld) {
                ld.buffer_to_load         = RENDER_TARGET_0 + ri;
                ld.memory_format          = (enum V3D71_Memory_Format)rt->Tiling;
                ld.input_image_format     = Vc7ToOutputImageFormat(rt->Format);
                ld.decimate_mode          = decMode;
                ld.r_b_swap               = Vc7FormatIsBgra(rt->Format);
                ld.address                = rt->GpuVa;
                ld.height_in_ub_or_stride = (rt->Tiling == V3D_TILING_RASTER)
                                                ? rt->StrideBytes
                                                : rt->PaddedHeightUifBlocks;
                ld.height                 = rt->Height;
            }
        }
    }
    if (Pass->Ds.Enabled) {
        if (Pass->Ds.Format == VC7_FMT_D32_FLOAT_S8X24_UINT && Pass->Ds.HasSeparateStencil) {
            bool loadZ = Pass->Ds.LoadExisting;
            bool loadS = Pass->Ds.SeparateClearFlags ? Pass->Ds.LoadStencilExisting : Pass->Ds.LoadExisting;
            if (loadZ && Pass->Ds.GpuVa != 0) {
                VC7_EMIT(indBuf, indPos, indCap, LOAD_TILE_BUFFER_GENERAL, ldz) {
                    ldz.buffer_to_load         = Z;
                    ldz.memory_format          = (enum V3D71_Memory_Format)Pass->Ds.Tiling;
                    ldz.input_image_format     = V3D_OUTPUT_IMAGE_FORMAT_D32F;
                    ldz.decimate_mode          = decMode;
                    ldz.address                = Pass->Ds.GpuVa;
                    ldz.height_in_ub_or_stride = Pass->Ds.PaddedHeightUifBlocks;
                    ldz.height                 = Pass->Rt.Height;
                }
            }
            if (loadS && Pass->Ds.StencilGpuVa != 0) {
                VC7_EMIT(indBuf, indPos, indCap, LOAD_TILE_BUFFER_GENERAL, lds) {
                    lds.buffer_to_load         = STENCIL;
                    lds.memory_format          = (enum V3D71_Memory_Format)Pass->Ds.StencilTiling;
                    lds.input_image_format     = V3D_OUTPUT_IMAGE_FORMAT_S8;
                    lds.decimate_mode          = decMode;
                    lds.address                = Pass->Ds.StencilGpuVa;
                    lds.height_in_ub_or_stride = Pass->Ds.StencilPaddedHeightUifBlocks;
                    lds.height                 = Pass->Rt.Height;
                }
            }
        } else if (Pass->Ds.LoadExisting && Pass->Ds.GpuVa != 0) {
            VC7_EMIT(indBuf, indPos, indCap, LOAD_TILE_BUFFER_GENERAL, ldz) {
                ldz.buffer_to_load         = ZSTENCIL;
                ldz.memory_format          = (enum V3D71_Memory_Format)Pass->Ds.Tiling;
                ldz.input_image_format     = Vc7ToOutputImageFormat(Pass->Ds.Format);
                ldz.decimate_mode          = decMode;
                ldz.address                = Pass->Ds.GpuVa;
                ldz.height_in_ub_or_stride = Pass->Ds.PaddedHeightUifBlocks;
                ldz.height                 = Pass->Rt.Height;
            }
        }
    }

    VC7_EMIT(indBuf, indPos, indCap, END_OF_LOADS, eol) { (void)eol; }

    if (hasDraws) {
        /* Binner assumes initial primitive type is triangles and instance_id is 0 */
        VC7_EMIT(indBuf, indPos, indCap, PRIM_LIST_FORMAT, plf) {
            plf.primitive_type = LIST_TRIANGLES;
        }
        VC7_EMIT(indBuf, indPos, indCap, SET_INSTANCEID, si) {
            si.instance_id = 0;
        }

        VC7_EMIT(indBuf, indPos, indCap, BRANCH_TO_IMPLICIT_TILE_LIST, br) {
            br.tile_list_set_number = 0;
        }
    }

    /* Store Color RTs (0..rtCnt-1), with optional fused 4x MSAA -> 1x TLB decimate resolve on RT0 */
    bool storedAnyRt = false;
    bool clearedAnyUnstored = false;
    if (Pass->HasResolveRt0 && Pass->Msaa4x && rtCnt == 1u && Pass->ResolveRt0.GpuVa != 0u) {
        const VC7_RT_DESC *rrt = &Pass->ResolveRt0;
        bool alsoStoreMsaa = (Pass->Rts[0].StoreResult && Pass->Rts[0].GpuVa != 0u);
        VC7_EMIT(indBuf, indPos, indCap, STORE_TILE_BUFFER_GENERAL, rst) {
            rst.buffer_to_store           = RENDER_TARGET_0;
            rst.memory_format             = (enum V3D71_Memory_Format)rrt->Tiling;
            rst.output_image_format       = Vc7ToOutputImageFormat(rrt->Format);
            rst.decimate_mode             = Vc7FormatIsInteger(rrt->Format)
                                                ? V3D_DECIMATE_MODE_SAMPLE_0
                                                : V3D_DECIMATE_MODE_4X;
            rst.r_b_swap                  = Vc7FormatIsBgra(rrt->Format);
            rst.clear_buffer_being_stored = (!alsoStoreMsaa && !Pass->Rts[0].LoadExisting);
            rst.address                   = rrt->GpuVa;
            rst.height_in_ub_or_stride    = (rrt->Tiling == V3D_TILING_RASTER)
                                                ? rrt->StrideBytes
                                                : rrt->PaddedHeightUifBlocks;
            rst.height                    = rrt->Height;
        }
        storedAnyRt = true;
    }
    for (uint32_t ri = 0; ri < rtCnt; ri++) {
        const VC7_RT_DESC *rt = &Pass->Rts[ri];
        if (rt->StoreResult && rt->GpuVa != 0) {
            VC7_EMIT(indBuf, indPos, indCap, STORE_TILE_BUFFER_GENERAL, st) {
                st.buffer_to_store           = RENDER_TARGET_0 + ri;
                st.memory_format             = (enum V3D71_Memory_Format)rt->Tiling;
                st.output_image_format       = Vc7ToOutputImageFormat(rt->Format);
                st.decimate_mode             = decMode;
                st.r_b_swap                  = Vc7FormatIsBgra(rt->Format);
                st.clear_buffer_being_stored = !rt->LoadExisting;
                st.address                   = rt->GpuVa;
                st.height_in_ub_or_stride    = (rt->Tiling == V3D_TILING_RASTER)
                                                   ? rt->StrideBytes
                                                   : rt->PaddedHeightUifBlocks;
                st.height                    = rt->Height;
            }
            storedAnyRt = true;
        } else if (!rt->LoadExisting) {
            clearedAnyUnstored = true;
        }
    }
    if (!storedAnyRt && clearedAnyUnstored) {
        VC7_EMIT(indBuf, indPos, indCap, CLEAR_RENDER_TARGETS, crt) { (void)crt; }
    }

    /* Optional Store Depth/Stencil (V3D 7.1 auto-clears Z/S between tiles so clear_buffer_being_stored=false) */
    if (Pass->Ds.Enabled && Pass->Ds.StoreResult) {
        if (Pass->Ds.Format == VC7_FMT_D32_FLOAT_S8X24_UINT && Pass->Ds.HasSeparateStencil) {
            if (Pass->Ds.GpuVa != 0) {
                VC7_EMIT(indBuf, indPos, indCap, STORE_TILE_BUFFER_GENERAL, stz) {
                    stz.buffer_to_store           = Z;
                    stz.memory_format             = (enum V3D71_Memory_Format)Pass->Ds.Tiling;
                    stz.output_image_format       = V3D_OUTPUT_IMAGE_FORMAT_D32F;
                    stz.decimate_mode             = decMode;
                    stz.clear_buffer_being_stored = false;
                    stz.address                   = Pass->Ds.GpuVa;
                    stz.height_in_ub_or_stride    = Pass->Ds.PaddedHeightUifBlocks;
                    stz.height                    = Pass->Rt.Height;
                }
            }
            if (Pass->Ds.StencilGpuVa != 0) {
                VC7_EMIT(indBuf, indPos, indCap, STORE_TILE_BUFFER_GENERAL, sts) {
                    sts.buffer_to_store           = STENCIL;
                    sts.memory_format             = (enum V3D71_Memory_Format)Pass->Ds.StencilTiling;
                    sts.output_image_format       = V3D_OUTPUT_IMAGE_FORMAT_S8;
                    sts.decimate_mode             = decMode;
                    sts.clear_buffer_being_stored = false;
                    sts.address                   = Pass->Ds.StencilGpuVa;
                    sts.height_in_ub_or_stride    = Pass->Ds.StencilPaddedHeightUifBlocks;
                    sts.height                    = Pass->Rt.Height;
                }
            }
        } else if (Pass->Ds.GpuVa != 0) {
            VC7_EMIT(indBuf, indPos, indCap, STORE_TILE_BUFFER_GENERAL, stz) {
                stz.buffer_to_store           = ZSTENCIL;
                stz.memory_format             = (enum V3D71_Memory_Format)Pass->Ds.Tiling;
                stz.output_image_format       = Vc7ToOutputImageFormat(Pass->Ds.Format);
                stz.decimate_mode             = decMode;
                stz.clear_buffer_being_stored = false;
                stz.address                   = Pass->Ds.GpuVa;
                stz.height_in_ub_or_stride    = Pass->Ds.PaddedHeightUifBlocks;
                stz.height                    = Pass->Rt.Height;
            }
        }
    }

    VC7_EMIT(indBuf, indPos, indCap, END_OF_TILE_MARKER, eot) { (void)eot; }
    VC7_EMIT(indBuf, indPos, indCap, RETURN_FROM_SUB_LIST, ret) { (void)ret; }
    if (indPos + 64u <= indAlloc) {
        memset(indBuf + indPos, 0, 64u);
    }
    uint32_t indEndVa = indVa + indPos;

    /* 3. Build RCL dynamically sized for up to 4096x4096 (with >= 1024-byte cle_readahead zero tail) */
    uint32_t rclVa = 0;
    uint32_t rclCap = align(512u + (Pass->TilesX * Pass->TilesY * (uint32_t)V3D71_SUPERTILE_COORDINATES_length) + 1024u, 4096u);
    uint8_t *rclBuf = Vc7V3dArenaAlloc(Pass->Arena, rclCap, 64u, &rclVa);
    if (!rclBuf) return false;
    uint32_t rclPos = 0;

    uint32_t log2W = Vc7TileWidthLog2(Pass->TileW);
    uint32_t log2H = Vc7TileHeightLog2(Pass->TileH);
    bool gfxh1918 = ((Pass->Rt.Width & 1u) != 0u) || ((Pass->Rt.Height & 1u) != 0u) ||
                    (Pass->Msaa4x && Pass->Ds.Format == VC7_FMT_D16_UNORM);
    bool dsLoadAny = Pass->Ds.LoadExisting ||
                     (Pass->Ds.SeparateClearFlags && Pass->Ds.LoadStencilExisting);

    VC7_EMIT(rclBuf, rclPos, rclCap, TILE_RENDERING_MODE_CFG_COMMON, cfg) {
        cfg.image_width_pixels         = Pass->Rt.Width;
        cfg.image_height_pixels        = Pass->Rt.Height;
        cfg.number_of_render_targets   = rtCnt;
        cfg.multisample_mode_4x        = Pass->Msaa4x;
        cfg.log2_tile_width            = log2W;
        cfg.log2_tile_height           = log2H;
        cfg.early_depth_stencil_clear  = Pass->Ds.Enabled && !dsLoadAny && !Pass->Ds.StoreResult;
        cfg.early_z_disable            = !Pass->Ds.Enabled || gfxh1918;
        cfg.early_z_test_and_update_direction = EARLY_Z_DIRECTION_LT_LE;
        cfg.internal_depth_type        = (Pass->Ds.Format == VC7_FMT_D32_FLOAT ||
                                          Pass->Ds.Format == VC7_FMT_D32_FLOAT_S8X24_UINT)
                                             ? V3D_INTERNAL_TYPE_DEPTH_32F
                                             : (Pass->Ds.Format == VC7_FMT_D16_UNORM)
                                                   ? V3D_INTERNAL_TYPE_DEPTH_16
                                                   : V3D_INTERNAL_TYPE_DEPTH_24;
    }

    uint32_t baseAddr = 0u;
    for (uint32_t ri = 0; ri < rtCnt; ri++) {
        const VC7_RT_DESC *rt = &Pass->Rts[ri];
        if (rt->GpuVa == 0u && !rt->StoreResult && !rt->LoadExisting) {
            VC7_EMIT(rclBuf, rclPos, rclCap, TILE_RENDERING_MODE_CFG_RENDER_TARGET_PART1, rt1) {
                rt1.render_target_number = ri;
                rt1.stride               = 1; /* Unused MRT hole / depth-only pass (v3dvx_cmd_buffer.c:1104) */
            }
            continue;
        }
        uint32_t clearWords[4] = { 0u, 0u, 0u, 0u };
        if (rt->UseRawClearWords) {
            clearWords[0] = rt->ClearColorWords[0];
            clearWords[1] = rt->ClearColorWords[1];
            clearWords[2] = rt->ClearColorWords[2];
            clearWords[3] = rt->ClearColorWords[3];
        } else {
            clearWords[0] = PackClearColorCanonical(rt);
        }
        enum V3D71_Internal_BPP intBpp = Vc7ToInternalBpp(rt->Format);
        uint32_t bppWords = (intBpp == V3D_INTERNAL_BPP_128) ? 4u : (intBpp == V3D_INTERNAL_BPP_64) ? 2u : 1u;
        uint32_t rtStride = v3d_compute_rt_row_row_stride_128_bits(Pass->TileW, bppWords);
        VC7_EMIT(rclBuf, rclPos, rclCap, TILE_RENDERING_MODE_CFG_RENDER_TARGET_PART1, rt1) {
            rt1.render_target_number       = ri;
            rt1.internal_bpp               = intBpp;
            rt1.internal_type_and_clamping = Vc7ToRtTypeClamp(rt->Format);
            rt1.stride                     = rtStride;
            rt1.base_address               = baseAddr;
            rt1.clear_color_low_bits       = clearWords[0];
        }
        if (intBpp >= V3D_INTERNAL_BPP_64) {
            VC7_EMIT(rclBuf, rclPos, rclCap, TILE_RENDERING_MODE_CFG_RENDER_TARGET_PART2, rt2) {
                rt2.render_target_number = ri;
                rt2.clear_color_mid_bits =
                    ((uint64_t)clearWords[1]) | (((uint64_t)(clearWords[2] & 0xFFu)) << 32);
            }
        }
        if (intBpp >= V3D_INTERNAL_BPP_128) {
            VC7_EMIT(rclBuf, rclPos, rclCap, TILE_RENDERING_MODE_CFG_RENDER_TARGET_PART3, rt3) {
                rt3.render_target_number = ri;
                rt3.clear_color_top_bits =
                    (((uint64_t)(clearWords[2] & 0xFFFFFF00u)) >> 8) | (((uint64_t)clearWords[3]) << 24);
            }
        }
        baseAddr += (Pass->TileH * rtStride) / 8u;
    }

    VC7_EMIT(rclBuf, rclPos, rclCap, TILE_RENDERING_MODE_CFG_ZS_CLEAR_VALUES, zs) {
        zs.z_clear_value       = Pass->Ds.Enabled ? Pass->Ds.ClearDepth : 1.0f;
        zs.stencil_clear_value = Pass->Ds.Enabled ? Pass->Ds.ClearStencil : 0u;
    }

    if (hasDraws) {
        VC7_EMIT(rclBuf, rclPos, rclCap, TILE_LIST_INITIAL_BLOCK_SIZE, ibs) {
            ibs.use_auto_chained_tile_lists = true;
            ibs.size_of_first_block_in_chained_tile_lists = TILE_ALLOCATION_BLOCK_SIZE_64B;
        }
    }

    /* Supertile config: 1x1 supertile per tile for clean universal coverage up to 4096x4096 */
    VC7_EMIT(rclBuf, rclPos, rclCap, MULTICORE_RENDERING_SUPERTILE_CFG, stc) {
        stc.number_of_bin_tile_lists     = 1;
        stc.total_frame_width_in_tiles   = Pass->TilesX;
        stc.total_frame_height_in_tiles  = Pass->TilesY;
        stc.supertile_width_in_tiles     = 1;
        stc.supertile_height_in_tiles    = 1;
        stc.total_frame_width_in_supertiles  = Pass->TilesX;
        stc.total_frame_height_in_supertiles = Pass->TilesY;
    }

    /* Hardware dummy clear of tile buffers before supertile loop (2x for GFXH-1742) */
    for (int d = 0; d < 2; d++) {
        VC7_EMIT(rclBuf, rclPos, rclCap, TILE_COORDINATES, tc) {
            tc.tile_column_number = 0;
            tc.tile_row_number    = 0;
        }
        VC7_EMIT(rclBuf, rclPos, rclCap, END_OF_LOADS, eol) { (void)eol; }
        VC7_EMIT(rclBuf, rclPos, rclCap, STORE_TILE_BUFFER_GENERAL, st) {
            st.buffer_to_store = NONE;
        }
        if (d == 0) {
            VC7_EMIT(rclBuf, rclPos, rclCap, CLEAR_RENDER_TARGETS, clr) { (void)clr; }
        }
        VC7_EMIT(rclBuf, rclPos, rclCap, END_OF_TILE_MARKER, eot) { (void)eot; }
    }

    if (hasDraws) {
        VC7_EMIT(rclBuf, rclPos, rclCap, FLUSH_VCD_CACHE, fvc) { (void)fvc; }

        VC7_EMIT(rclBuf, rclPos, rclCap, MULTICORE_RENDERING_TILE_LIST_SET_BASE, base) {
            base.address = QmaGpuVa;
        }
    }

    /* Set generic per-tile list pointer (vc7km already waits for BCL BFC before kicking RCL, so NO WAIT_ON_SEMAPHORE!) */
    VC7_EMIT(rclBuf, rclPos, rclCap, START_ADDRESS_OF_GENERIC_TILE_LIST, gtl) {
        gtl.start = indVa;
        gtl.end   = indEndVa;
    }

    /* Emit SUPERTILE_COORDINATES for every tile in raster order */
    for (uint32_t ty = 0; ty < Pass->TilesY; ty++) {
        for (uint32_t tx = 0; tx < Pass->TilesX; tx++) {
            if (rclPos + 16u + 1024u > rclCap) {
                return false;
            }
            VC7_EMIT(rclBuf, rclPos, rclCap, SUPERTILE_COORDINATES, sc) {
                sc.column_number_in_supertiles = tx;
                sc.row_number_in_supertiles    = ty;
            }
        }
    }

    VC7_EMIT(rclBuf, rclPos, rclCap, END_OF_RENDERING, eor) { (void)eor; }
    uint32_t rclLen = rclPos;
    memset(rclBuf + rclLen, 0, 1024u);

    /* Populate KMD VC7_CMD_PACKET */
    uint64_t targetBytes;
    if (Pass->Rt.Tiling == V3D_TILING_RASTER) {
        targetBytes = (uint64_t)Pass->Rt.StrideBytes * Pass->Rt.Height;
    } else {
        uint32_t cpp = Vc7FormatCpp(Pass->Rt.Format);
        uint32_t stride = Pass->Rt.StrideBytes;
        if (stride == 0u) {
            stride = align(Pass->Rt.Width, 4u * 2u * v3d_utile_width((int)cpp)) * cpp;
        }
        uint32_t paddedH = (Pass->Rt.PaddedHeightUifBlocks > 0u)
                               ? (Pass->Rt.PaddedHeightUifBlocks * 2u * v3d_utile_height((int)cpp))
                               : align(Pass->Rt.Height, v3d_utile_height((int)cpp));
        targetBytes = (uint64_t)paddedH * stride;
    }

    memset(OutPacket, 0, sizeof(*OutPacket));
    OutPacket->Opcode           = Vc7CmdClSubmit;
    OutPacket->Flags            = TargetIsCached ? VC7_CMD_FLAG_DST_CACHED : 0u;
    OutPacket->SizeBytes        = sizeof(*OutPacket);
    if (hasDraws) {
        OutPacket->u.Cl.BclStartVa = Pass->Arena->GpuVaBase + Pass->BclStartOff;
        OutPacket->u.Cl.BclEndVa   = OutPacket->u.Cl.BclStartVa + bclLen;
        OutPacket->u.Cl.QmaVa      = QmaGpuVa;
        OutPacket->u.Cl.QmsBytes   = QmsBytes;
        OutPacket->u.Cl.QtsVa      = QtsGpuVa;
        OutPacket->u.Cl.QtsBytes   = QtsBytes;
    }
    OutPacket->u.Cl.RclStartVa  = rclVa;
    OutPacket->u.Cl.RclEndVa    = rclVa + rclLen;
    OutPacket->u.Cl.TargetGpuVa = Pass->Rt.GpuVa;
    OutPacket->u.Cl.TargetBytes = targetBytes;
    return true;
}

bool
Vc7V3dPassEnd(
    VC7_PASS_BUILDER *Pass,
    uint32_t QmaGpuVa,
    uint32_t QmsBytes,
    uint32_t QtsGpuVa,
    bool TargetIsCached,
    struct _VC7_CMD_PACKET *OutPacket
)
{
    return Vc7V3dPassEndEx(
        Pass, QmaGpuVa, QmsBytes, QtsGpuVa,
        Vc7V3dPassRequiredQtsBytes(Pass),
        TargetIsCached, OutPacket
    );
}

/* =========================================================================
 * V3D 7.1 Hardware TLB 4x MSAA -> 1x Resolve Pass (RCL-Only, Zero Shader)
 * ========================================================================= */

bool
Vc7V3dEmitMsaaResolve(
    VC7_GPU_ARENA *Arena,
    const VC7_RT_DESC *SrcMsaa,
    const VC7_RT_DESC *DstSingle,
    uint32_t QmaGpuVa,
    uint32_t QmsBytes,
    uint32_t QtsGpuVa,
    uint32_t QtsBytes,
    bool TargetIsCached,
    struct _VC7_CMD_PACKET *OutPacket
)
{
    (void)QmaGpuVa;
    (void)QmsBytes;
    (void)QtsGpuVa;
    (void)QtsBytes;
    if (!Arena || !SrcMsaa || !DstSingle || !OutPacket ||
        SrcMsaa->GpuVa == 0u || DstSingle->GpuVa == 0u ||
        SrcMsaa->Width == 0u || SrcMsaa->Height == 0u) {
        return false;
    }

    struct v3d_device_info devInfo = { 0 };
    devInfo.ver = 71;
    enum V3D71_Internal_BPP intBpp = Vc7ToInternalBpp(DstSingle->Format);
    uint32_t bppWords = (intBpp == V3D_INTERNAL_BPP_128) ? 4u : (intBpp == V3D_INTERNAL_BPP_64) ? 2u : 1u;
    uint32_t tileW = 32u, tileH = 32u;
    v3d_choose_tile_size(&devInfo, 1u, (uint32_t)intBpp, bppWords * 4u, true, false, &tileW, &tileH);
    uint32_t tilesX = (DstSingle->Width  + tileW - 1u) / tileW;
    uint32_t tilesY = (DstSingle->Height + tileH - 1u) / tileH;

    uint32_t indVa = 0u;
    uint8_t *indBuf = Vc7V3dArenaAlloc(Arena, 256u, 64u, &indVa);
    if (!indBuf) return false;
    uint32_t indPos = 0u;
    const uint32_t indCap = 192u;

    VC7_EMIT(indBuf, indPos, indCap, TILE_COORDINATES_IMPLICIT, tc) { (void)tc; }
    VC7_EMIT(indBuf, indPos, indCap, LOAD_TILE_BUFFER_GENERAL, ld) {
        ld.buffer_to_load         = RENDER_TARGET_0;
        ld.memory_format          = (enum V3D71_Memory_Format)SrcMsaa->Tiling;
        ld.input_image_format     = Vc7ToOutputImageFormat(SrcMsaa->Format);
        ld.decimate_mode          = V3D_DECIMATE_MODE_ALL_SAMPLES;
        ld.r_b_swap               = Vc7FormatIsBgra(SrcMsaa->Format);
        ld.address                = SrcMsaa->GpuVa;
        ld.height_in_ub_or_stride = (SrcMsaa->Tiling == V3D_TILING_RASTER)
                                        ? SrcMsaa->StrideBytes
                                        : SrcMsaa->PaddedHeightUifBlocks;
        ld.height                 = SrcMsaa->Height;
    }
    VC7_EMIT(indBuf, indPos, indCap, END_OF_LOADS, eol) { (void)eol; }
    VC7_EMIT(indBuf, indPos, indCap, STORE_TILE_BUFFER_GENERAL, st) {
        st.buffer_to_store           = RENDER_TARGET_0;
        st.memory_format             = (enum V3D71_Memory_Format)DstSingle->Tiling;
        st.output_image_format       = Vc7ToOutputImageFormat(DstSingle->Format);
        st.decimate_mode             = Vc7FormatIsInteger(DstSingle->Format)
                                           ? V3D_DECIMATE_MODE_SAMPLE_0
                                           : V3D_DECIMATE_MODE_4X;
        st.r_b_swap                  = Vc7FormatIsBgra(DstSingle->Format);
        st.clear_buffer_being_stored = false;
        st.address                   = DstSingle->GpuVa;
        st.height_in_ub_or_stride    = (DstSingle->Tiling == V3D_TILING_RASTER)
                                           ? DstSingle->StrideBytes
                                           : DstSingle->PaddedHeightUifBlocks;
        st.height                    = DstSingle->Height;
    }
    VC7_EMIT(indBuf, indPos, indCap, END_OF_TILE_MARKER, eot) { (void)eot; }
    VC7_EMIT(indBuf, indPos, indCap, RETURN_FROM_SUB_LIST, ret) { (void)ret; }
    if (indPos + 64u <= 256u) {
        memset(indBuf + indPos, 0, 64u);
    }
    uint32_t indEndVa = indVa + indPos;

    uint32_t rclVa = 0u;
    uint32_t rclCap = align(512u + (tilesX * tilesY * (uint32_t)V3D71_SUPERTILE_COORDINATES_length) + 1024u, 4096u);
    uint8_t *rclBuf = Vc7V3dArenaAlloc(Arena, rclCap, 64u, &rclVa);
    if (!rclBuf) return false;
    uint32_t rclPos = 0u;

    VC7_EMIT(rclBuf, rclPos, rclCap, TILE_RENDERING_MODE_CFG_COMMON, cfg) {
        cfg.image_width_pixels         = DstSingle->Width;
        cfg.image_height_pixels        = DstSingle->Height;
        cfg.number_of_render_targets   = 1;
        cfg.multisample_mode_4x        = true;
        cfg.log2_tile_width            = Vc7TileWidthLog2(tileW);
        cfg.log2_tile_height           = Vc7TileHeightLog2(tileH);
        cfg.early_z_disable            = true;
        cfg.early_z_test_and_update_direction = EARLY_Z_DIRECTION_LT_LE;
        cfg.internal_depth_type        = V3D_INTERNAL_TYPE_DEPTH_24;
    }

    uint32_t rtStride = v3d_compute_rt_row_row_stride_128_bits(tileW, bppWords);
    VC7_EMIT(rclBuf, rclPos, rclCap, TILE_RENDERING_MODE_CFG_RENDER_TARGET_PART1, rt1) {
        rt1.render_target_number       = 0;
        rt1.internal_bpp               = intBpp;
        rt1.internal_type_and_clamping = Vc7ToRtTypeClamp(DstSingle->Format);
        rt1.stride                     = rtStride;
        rt1.base_address               = 0u;
        rt1.clear_color_low_bits       = 0u;
    }

    VC7_EMIT(rclBuf, rclPos, rclCap, TILE_RENDERING_MODE_CFG_ZS_CLEAR_VALUES, zs) {
        zs.z_clear_value       = 1.0f;
        zs.stencil_clear_value = 0u;
    }

    VC7_EMIT(rclBuf, rclPos, rclCap, MULTICORE_RENDERING_SUPERTILE_CFG, stc) {
        stc.number_of_bin_tile_lists     = 1;
        stc.total_frame_width_in_tiles   = tilesX;
        stc.total_frame_height_in_tiles  = tilesY;
        stc.supertile_width_in_tiles     = 1;
        stc.supertile_height_in_tiles    = 1;
        stc.total_frame_width_in_supertiles  = tilesX;
        stc.total_frame_height_in_supertiles = tilesY;
    }

    VC7_EMIT(rclBuf, rclPos, rclCap, START_ADDRESS_OF_GENERIC_TILE_LIST, gtl) {
        gtl.start = indVa;
        gtl.end   = indEndVa;
    }

    for (uint32_t ty = 0; ty < tilesY; ty++) {
        for (uint32_t tx = 0; tx < tilesX; tx++) {
            if (rclPos + 16u + 1024u > rclCap) {
                return false;
            }
            VC7_EMIT(rclBuf, rclPos, rclCap, SUPERTILE_COORDINATES, sc) {
                sc.column_number_in_supertiles = tx;
                sc.row_number_in_supertiles    = ty;
            }
        }
    }

    VC7_EMIT(rclBuf, rclPos, rclCap, END_OF_RENDERING, eor) { (void)eor; }
    uint32_t rclLen = rclPos;
    memset(rclBuf + rclLen, 0, 1024u);

    uint64_t targetBytes;
    if (DstSingle->Tiling == V3D_TILING_RASTER) {
        targetBytes = (uint64_t)DstSingle->StrideBytes * DstSingle->Height;
    } else {
        uint32_t cpp = Vc7FormatCpp(DstSingle->Format);
        uint32_t stride = DstSingle->StrideBytes;
        if (stride == 0u) {
            stride = align(DstSingle->Width, 4u * 2u * v3d_utile_width((int)cpp)) * cpp;
        }
        uint32_t paddedH = (DstSingle->PaddedHeightUifBlocks > 0u)
                               ? (DstSingle->PaddedHeightUifBlocks * 2u * v3d_utile_height((int)cpp))
                               : align(DstSingle->Height, v3d_utile_height((int)cpp));
        targetBytes = (uint64_t)paddedH * stride;
    }

    memset(OutPacket, 0, sizeof(*OutPacket));
    OutPacket->Opcode           = Vc7CmdClSubmit;
    OutPacket->Flags            = TargetIsCached ? VC7_CMD_FLAG_DST_CACHED : 0u;
    OutPacket->SizeBytes        = sizeof(*OutPacket);
    OutPacket->u.Cl.BclStartVa  = 0u;
    OutPacket->u.Cl.BclEndVa    = 0u;
    OutPacket->u.Cl.RclStartVa  = rclVa;
    OutPacket->u.Cl.RclEndVa    = rclVa + rclLen;
    OutPacket->u.Cl.TargetGpuVa = DstSingle->GpuVa;
    OutPacket->u.Cl.TargetBytes = targetBytes;
    return true;
}

/* =========================================================================
 * V3D 7.1.6 CSD Compute Dispatch Builder (Exact V3D 7.1.6 CFG0..7 Rules!)
 * ========================================================================= */

bool
Vc7V3dBuildCsdDispatch(
    VC7_GPU_ARENA *Arena,
    const VC7_COMPILED_COMPUTE *Prog,
    uint32_t CsCodeGpuVa,
    const VC7_RESOURCE_BINDINGS *Bindings,
    uint32_t GroupsX, uint32_t GroupsY, uint32_t GroupsZ,
    uint32_t OutputGpuVa, uint32_t OutputBytes, bool OutputIsCached,
    struct _VC7_CMD_PACKET *OutPacket
)
{
    if (!Arena || !Prog || !OutPacket || !CsCodeGpuVa ||
        GroupsX == 0 || GroupsY == 0 || GroupsZ == 0 ||
        GroupsX > 65535u || GroupsY > 65535u || GroupsZ > 65535u) {
        return false;
    }

    const VC7_QPU_BINARY *cs = &Prog->Cs;
    uint32_t wgSize = (uint32_t)cs->CsLocalSize[0] * (uint32_t)cs->CsLocalSize[1] * (uint32_t)cs->CsLocalSize[2];
    if (wgSize == 0) wgSize = 1u;

    uint64_t numWgs64 = (uint64_t)GroupsX * (uint64_t)GroupsY * (uint64_t)GroupsZ;
    if (numWgs64 == 0ull || numWgs64 > 0xFFFFFFFFull) {
        return false;
    }
    uint32_t numWgs = (uint32_t)numWgs64;
    uint32_t sharedVa = 0;
    if (cs->CsSharedSize > 0) {
        uint64_t sharedBytes64 = (uint64_t)cs->CsSharedSize * numWgs64;
        if (sharedBytes64 > 0x7FFFFFFFull ||
            !Vc7V3dArenaAlloc(Arena, (uint32_t)sharedBytes64, 64u, &sharedVa)) {
            return false;
        }
    }

    uint32_t groups[3] = { GroupsX, GroupsY, GroupsZ };
    uint32_t unifVa = WriteUniformStream(Arena, NULL, cs, NULL, Bindings, NULL, 0, 0, groups, sharedVa, NULL, NULL);
    if (!unifVa) return false;

    uint32_t wgsPerSg = 1u;
    uint32_t batchesPerSg = (wgSize + 15u) / 16u;
    if (batchesPerSg == 0) batchesPerSg = 1u;
    uint32_t wholeSgs = numWgs / wgsPerSg;
    uint32_t remWgs   = numWgs - wholeSgs * wgsPerSg;
    uint64_t numBatches64 = (uint64_t)batchesPerSg * (uint64_t)wholeSgs +
                            (((uint64_t)remWgs * (uint64_t)wgSize + 15ull) / 16ull);
    if (numBatches64 == 0ull || numBatches64 > 0xFFFFFFFFull) {
        return false;
    }
    uint32_t numBatches = (uint32_t)numBatches64;

    memset(OutPacket, 0, sizeof(*OutPacket));
    OutPacket->Opcode          = Vc7CmdCsdDispatch;
    OutPacket->Flags           = OutputIsCached ? VC7_CMD_FLAG_DST_CACHED : 0u;
    OutPacket->SizeBytes       = sizeof(*OutPacket);
    OutPacket->u.Csd.ShaderGpuVa = CsCodeGpuVa;
    OutPacket->u.Csd.ShaderBytes = cs->CodeBytes + 8u;
    OutPacket->u.Csd.OutputGpuVa = OutputGpuVa;
    OutPacket->u.Csd.OutputBytes = OutputBytes;

    OutPacket->u.Csd.Cfg[0] = (GroupsX << V3D_CSD_CFG012_WG_COUNT_SHIFT);
    OutPacket->u.Csd.Cfg[1] = (GroupsY << V3D_CSD_CFG012_WG_COUNT_SHIFT);
    OutPacket->u.Csd.Cfg[2] = (GroupsZ << V3D_CSD_CFG012_WG_COUNT_SHIFT);
    OutPacket->u.Csd.Cfg[3] = ((wgsPerSg & 0xFu) << V3D_CSD_CFG3_WGS_PER_SG_SHIFT) |
                              (((batchesPerSg - 1u) & 0xFFu) << V3D_CSD_CFG3_BATCHES_PER_SG_M1_SHIFT) |
                              ((wgSize & 0xFFu) << V3D_CSD_CFG3_WG_SIZE_SHIFT);
    /* V3D 7.1.6+ takes exact numBatches (NOT numBatches - 1!) */
    OutPacket->u.Csd.Cfg[4] = numBatches;
    /* V3D 7.1: PROPAGATE_NANS bit in CFG5 is reserved (do NOT set!) */
    OutPacket->u.Csd.Cfg[5] = CsCodeGpuVa |
                              (cs->SingleSeg ? V3D_CSD_CFG5_SINGLE_SEG : 0u) |
                              ((cs->Threads == 4) ? V3D_CSD_CFG5_THREADING : 0u);
    OutPacket->u.Csd.Cfg[6] = unifVa;
    OutPacket->u.Csd.Cfg[7] = 0u;

    return true;
}
