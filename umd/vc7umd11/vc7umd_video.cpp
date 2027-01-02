/*
 * RasPutWin - VideoCore VII D3D11VA Video Device & Node 0 Hardware VideoProcessor
 *
 * Implements:
 *   - Vc7RetrieveSubObject (SubDeviceIDs 2, 3, 5, 6, 7: D3D11.1 .. WDDM 2.4 video tables)
 *   - VideoProcessorEnum, CheckVideoProcessorFormat, CheckVideoProcessorFormatConversion,
 *     GetVideoProcessorCaps, GetVideoProcessorRateConversionCaps, CreateVideoProcessor
 *   - VideoProcessorInputView (VPIV), VideoProcessorOutputView (VPOV),
 *     VideoDecoderOutputView (VDOV shell; decoder profile count = 0 until HEVC-WP5)
 *   - Full Node 0 (V3D 7.1.6) hardware VideoProcessorBlt:
 *       * Linear NV12 / P010, Broadcom SAND128 8-bit (sand8), P030 10-bit 3-in-32b (sand30)
 *       * Exact BT.601 / BT.709 / BT.2020 studio & full-range CSC (YUV->RGB, RGB->YUV, YUV->YUV, RGB->RGB)
 *       * Bilinear scaling, source crop, destination rect, output TargetRect letterbox & bg fill
 *       * 0/90/180/270 rotation, H/V mirror, planar + per-pixel alpha substream compositing
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: MIT
 */

#include "vc7umd11.h"
#include "vc7umd_vp_shaders_gen.h"
#include <string.h>
#include <math.h>

static HRESULT AppendLinearTfuSpan(
    VC7_UMD_DEVICE *Dev,
    UINT64 DstGpuVa,
    UINT64 SrcGpuVa,
    UINT64 ByteCount);

namespace {

typedef enum _VC7_VP_CSC_MATRIX {
    Vc7CscBt601  = 0,
    Vc7CscBt709  = 1,
    Vc7CscBt2020 = 2
} VC7_VP_CSC_MATRIX;

typedef struct _VC7_VP_CS_INFO {
    BOOL              IsYCbCr;
    BOOL              IsFullRange;
    VC7_VP_CSC_MATRIX Matrix;
} VC7_VP_CS_INFO;

typedef struct _VC7_VP_STREAM_STATE {
    D3D11_1DDI_VIDEO_FRAME_FORMAT       FrameFormat;
    BOOL                                ColorSpaceExplicit;
    VC7_VP_CS_INFO                      ColorSpace;
    BOOL                                SourceRectEnabled;
    RECT                                SourceRect;
    BOOL                                DestRectEnabled;
    RECT                                DestRect;
    BOOL                                AlphaEnabled;
    FLOAT                               PlanarAlpha;
    BOOL                                RotationEnabled;
    D3D11_1DDI_VIDEO_PROCESSOR_ROTATION Rotation;
    BOOL                                MirrorEnabled;
    BOOL                                FlipHorizontal;
    BOOL                                FlipVertical;
    VC7_VP_STREAM_EXT_SAND128           SandExt;
} VC7_VP_STREAM_STATE;

typedef struct _VC7_UMD_VP_ENUM {
    UINT32                                   Magic;
    D3D11_1DDI_VIDEO_PROCESSOR_CONTENT_DESC  Desc;
} VC7_UMD_VP_ENUM;

typedef struct _VC7_UMD_VP {
    UINT32                                      Magic;
    D3D11_1DDI_VIDEO_PROCESSOR_CONTENT_DESC     ContentDesc;
    BOOL                                        TargetRectEnabled;
    RECT                                        TargetRect;
    BOOL                                        BackgroundIsYCbCr;
    D3D11_1DDI_VIDEO_COLOR                      BackgroundColor;
    BOOL                                        OutputCsExplicit;
    VC7_VP_CS_INFO                              OutputColorSpace;
    D3D11_1DDI_VIDEO_PROCESSOR_ALPHA_FILL_MODE  AlphaFillMode;
    UINT                                        AlphaFillStreamIdx;
    BOOL                                        ShaderUsage;
    VC7_VP_STREAM_STATE                         Streams[VC7_UMD_VP_MAX_STREAMS];
} VC7_UMD_VP;

typedef struct _VC7_UMD_VPIV {
    UINT32            Magic;
    VC7_UMD_RESOURCE *Resource;
    UINT              FourCC;
    UINT              MipSlice;
    UINT              FirstArraySlice;
    UINT              ArraySize;
} VC7_UMD_VPIV;

typedef struct _VC7_UMD_VPOV {
    UINT32            Magic;
    VC7_UMD_RESOURCE *Resource;
    UINT              MipSlice;
    UINT              FirstArraySlice;
    UINT              ArraySize;
} VC7_UMD_VPOV;

typedef struct _VC7_VP_VERTEX {
    FLOAT x, y, z;
    FLOAT u, v;
} VC7_VP_VERTEX;

typedef struct _VC7_VP_CB_PARAMS {
    FLOAT  MatR[4];
    FLOAT  MatG[4];
    FLOAT  MatB[4];
    FLOAT  SrcRect[4];
    FLOAT  ClampRect[4];
    FLOAT  ChromaClamp[4];
    FLOAT  AlphaOut[4];
    UINT32 Layout[4];
} VC7_VP_CB_PARAMS;

static inline FLOAT Clamp01F(FLOAT v)
{
    if (v <= 0.0f) return 0.0f;
    if (v >= 1.0f) return 1.0f;
    return v;
}

static BOOL IsSupportedVpFormat(DXGI_FORMAT Fmt)
{
    switch (Fmt) {
    case DXGI_FORMAT_NV12:
    case DXGI_FORMAT_P010:
    case DXGI_FORMAT_YUY2:
    case DXGI_FORMAT_B8G8R8A8_UNORM:
    case DXGI_FORMAT_R8G8B8A8_UNORM:
    case DXGI_FORMAT_B8G8R8X8_UNORM:
    case DXGI_FORMAT_R10G10B10A2_UNORM:
    case DXGI_FORMAT_R16G16B16A16_FLOAT:
    case DXGI_FORMAT_B8G8R8A8_UNORM_SRGB:
    case DXGI_FORMAT_R8G8B8A8_UNORM_SRGB:
        return TRUE;
    default:
        return FALSE;
    }
}

static BOOL IsFormatWithAlpha(DXGI_FORMAT Fmt)
{
    switch (Fmt) {
    case DXGI_FORMAT_B8G8R8A8_UNORM:
    case DXGI_FORMAT_B8G8R8A8_UNORM_SRGB:
    case DXGI_FORMAT_R8G8B8A8_UNORM:
    case DXGI_FORMAT_R8G8B8A8_UNORM_SRGB:
    case DXGI_FORMAT_R10G10B10A2_UNORM:
    case DXGI_FORMAT_R16G16B16A16_FLOAT:
        return TRUE;
    default:
        return FALSE;
    }
}

static BOOL IsNorm16Fmt(VC7_PIXEL_FORMAT Fmt)
{
    return (Fmt == VC7_FMT_R16_UNORM ||
            Fmt == VC7_FMT_R16_SNORM ||
            Fmt == VC7_FMT_R16G16_UNORM ||
            Fmt == VC7_FMT_R16G16_SNORM ||
            Fmt == VC7_FMT_R16G16B16A16_UNORM ||
            Fmt == VC7_FMT_R16G16B16A16_SNORM);
}

static BOOL IsFloat32OrIntFmt(VC7_PIXEL_FORMAT Fmt)
{
    return (Fmt == VC7_FMT_R32_FLOAT ||
            Fmt == VC7_FMT_R32G32_FLOAT ||
            Fmt == VC7_FMT_R32G32B32A32_FLOAT ||
            IsNorm16Fmt(Fmt));
}

static void DecodeDdiColorSpace(D3DDDI_COLOR_SPACE_TYPE Cs, VC7_VP_CS_INFO *Out)
{
    Out->IsYCbCr     = FALSE;
    Out->IsFullRange = TRUE;
    Out->Matrix      = Vc7CscBt709;

    switch ((UINT32)Cs) {
    case 0u:  /* RGB_FULL_G22_NONE_P709 */
    case 1u:  /* RGB_FULL_G10_NONE_P709 */
        Out->IsYCbCr = FALSE; Out->IsFullRange = TRUE;  Out->Matrix = Vc7CscBt709;  break;
    case 2u:  /* RGB_STUDIO_G22_NONE_P709 */
    case 20u: /* RGB_STUDIO_G24_NONE_P709 */
        Out->IsYCbCr = FALSE; Out->IsFullRange = FALSE; Out->Matrix = Vc7CscBt709;  break;
    case 3u:  /* RGB_STUDIO_G22_NONE_P2020 */
    case 14u: /* RGB_STUDIO_G2084_NONE_P2020 */
    case 21u: /* RGB_STUDIO_G24_NONE_P2020 */
        Out->IsYCbCr = FALSE; Out->IsFullRange = FALSE; Out->Matrix = Vc7CscBt2020; break;
    case 12u: /* RGB_FULL_G2084_NONE_P2020 */
    case 17u: /* RGB_FULL_G22_NONE_P2020 */
        Out->IsYCbCr = FALSE; Out->IsFullRange = TRUE;  Out->Matrix = Vc7CscBt2020; break;
    case 5u:  /* YCBCR_FULL_G22_NONE_P709_X601 */
    case 7u:  /* YCBCR_FULL_G22_LEFT_P601 */
        Out->IsYCbCr = TRUE;  Out->IsFullRange = TRUE;  Out->Matrix = Vc7CscBt601;  break;
    case 6u:  /* YCBCR_STUDIO_G22_LEFT_P601 */
        Out->IsYCbCr = TRUE;  Out->IsFullRange = FALSE; Out->Matrix = Vc7CscBt601;  break;
    case 8u:  /* YCBCR_STUDIO_G22_LEFT_P709 */
    case 22u: /* YCBCR_STUDIO_G24_LEFT_P709 */
        Out->IsYCbCr = TRUE;  Out->IsFullRange = FALSE; Out->Matrix = Vc7CscBt709;  break;
    case 9u:  /* YCBCR_FULL_G22_LEFT_P709 */
        Out->IsYCbCr = TRUE;  Out->IsFullRange = TRUE;  Out->Matrix = Vc7CscBt709;  break;
    case 10u: /* YCBCR_STUDIO_G22_LEFT_P2020 */
    case 13u: /* YCBCR_STUDIO_G2084_LEFT_P2020 */
    case 15u: /* YCBCR_STUDIO_G22_TOPLEFT_P2020 */
    case 16u: /* YCBCR_STUDIO_G2084_TOPLEFT_P2020 */
    case 18u: /* YCBCR_STUDIO_GHLG_TOPLEFT_P2020 */
    case 23u: /* YCBCR_STUDIO_G24_LEFT_P2020 */
    case 24u: /* YCBCR_STUDIO_G24_TOPLEFT_P2020 */
        Out->IsYCbCr = TRUE;  Out->IsFullRange = FALSE; Out->Matrix = Vc7CscBt2020; break;
    case 11u: /* YCBCR_FULL_G22_LEFT_P2020 */
    case 19u: /* YCBCR_FULL_GHLG_TOPLEFT_P2020 */
        Out->IsYCbCr = TRUE;  Out->IsFullRange = TRUE;  Out->Matrix = Vc7CscBt2020; break;
    default:
        break;
    }
}

static void DecodeLegacyColorSpace(
    const D3D11_1DDI_VIDEO_PROCESSOR_COLOR_SPACE *Cs,
    BOOL DefaultIsYCbCr,
    VC7_VP_CS_INFO *Out)
{
    Out->IsYCbCr = DefaultIsYCbCr;
    Out->Matrix  = (Cs->YCbCr_Matrix != 0u) ? Vc7CscBt709 : Vc7CscBt601;
    if (DefaultIsYCbCr) {
        Out->IsFullRange = (Cs->Nominal_Range == D3D11_1DDI_VIDEO_PROCESSOR_NOMINAL_RANGE_0_255)
            ? TRUE : FALSE;
    } else {
        Out->IsFullRange = (Cs->RGB_Range == 0u) ? TRUE : FALSE;
    }
}

static void GetKrKb(VC7_VP_CSC_MATRIX Mat, double *OutKr, double *OutKb)
{
    switch (Mat) {
    case Vc7CscBt601:  *OutKr = 0.2990; *OutKb = 0.1140; break;
    case Vc7CscBt2020: *OutKr = 0.2627; *OutKb = 0.0593; break;
    case Vc7CscBt709:
    default:           *OutKr = 0.2126; *OutKb = 0.0722; break;
    }
}

/* Compose 3x4 affine matrix: Out = B * A (where each row is [m0, m1, m2, bias]) */
static void ComposeAffine3x4(
    const double B[3][4],
    const double A[3][4],
    double Out[3][4])
{
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            Out[r][c] = B[r][0] * A[0][c] + B[r][1] * A[1][c] + B[r][2] * A[2][c];
        }
        Out[r][3] = B[r][0] * A[0][3] + B[r][1] * A[1][3] + B[r][2] * A[2][3] + B[r][3];
    }
}

/* Build exact 3x4 affine matrix converting normalized input [0,1] -> normalized output [0,1] */
static void BuildCscMatrix(
    BOOL SrcIsYuv,
    BOOL SrcIs10Bit,
    const VC7_VP_CS_INFO *SrcCs,
    BOOL DstIsYuv,
    BOOL DstIs10Bit,
    const VC7_VP_CS_INFO *DstCs,
    FLOAT OutMatR[4],
    FLOAT OutMatG[4],
    FLOAT OutMatB[4])
{
    /* Step 1: Input [0,1] -> full-range linear-coded R'G'B' [0,1] */
    double toRgb[3][4];
    memset(toRgb, 0, sizeof(toRgb));

    if (SrcIsYuv) {
        double kr = 0.2126, kb = 0.0722;
        GetKrKb(SrcCs->Matrix, &kr, &kb);
        double kg = 1.0 - kr - kb;

        double yScale, yOff, cScale, cOff;
        if (SrcIs10Bit) {
            if (SrcCs->IsFullRange) {
                yScale = 1.0;              yOff = 0.0;
                cScale = 1.0;              cOff = 512.0 / 1023.0;
            } else {
                yScale = 1023.0 / 876.0;   yOff = 64.0 / 1023.0;
                cScale = 1023.0 / 896.0;   cOff = 512.0 / 1023.0;
            }
        } else {
            if (SrcCs->IsFullRange) {
                yScale = 1.0;              yOff = 0.0;
                cScale = 1.0;              cOff = 128.0 / 255.0;
            } else {
                yScale = 255.0 / 219.0;    yOff = 16.0 / 255.0;
                cScale = 255.0 / 224.0;    cOff = 128.0 / 255.0;
            }
        }

        double crToR =  2.0 * (1.0 - kr);
        double cbToG = -2.0 * kb * (1.0 - kb) / kg;
        double crToG = -2.0 * kr * (1.0 - kr) / kg;
        double cbToB =  2.0 * (1.0 - kb);

        toRgb[0][0] = yScale;
        toRgb[0][1] = 0.0;
        toRgb[0][2] = crToR * cScale;
        toRgb[0][3] = -yScale * yOff - (crToR * cScale) * cOff;

        toRgb[1][0] = yScale;
        toRgb[1][1] = cbToG * cScale;
        toRgb[1][2] = crToG * cScale;
        toRgb[1][3] = -yScale * yOff - (cbToG * cScale + crToG * cScale) * cOff;

        toRgb[2][0] = yScale;
        toRgb[2][1] = cbToB * cScale;
        toRgb[2][2] = 0.0;
        toRgb[2][3] = -yScale * yOff - (cbToB * cScale) * cOff;
    } else {
        if (SrcCs->IsFullRange) {
            toRgb[0][0] = 1.0; toRgb[1][1] = 1.0; toRgb[2][2] = 1.0;
        } else {
            double s = SrcIs10Bit ? (1023.0 / 876.0) : (255.0 / 219.0);
            double o = SrcIs10Bit ? (64.0 / 1023.0)  : (16.0 / 255.0);
            toRgb[0][0] = s; toRgb[0][3] = -s * o;
            toRgb[1][1] = s; toRgb[1][3] = -s * o;
            toRgb[2][2] = s; toRgb[2][3] = -s * o;
        }
    }

    /* Step 2: Full-range R'G'B' [0,1] -> Output [0,1] */
    double fromRgb[3][4];
    memset(fromRgb, 0, sizeof(fromRgb));

    if (DstIsYuv) {
        double kr = 0.2126, kb = 0.0722;
        GetKrKb(DstCs->Matrix, &kr, &kb);
        double kg = 1.0 - kr - kb;

        double yScale, yOff, cScale, cOff;
        if (DstIs10Bit) {
            if (DstCs->IsFullRange) {
                yScale = 1.0;              yOff = 0.0;
                cScale = 1.0;              cOff = 512.0 / 1023.0;
            } else {
                yScale = 876.0 / 1023.0;   yOff = 64.0 / 1023.0;
                cScale = 896.0 / 1023.0;   cOff = 512.0 / 1023.0;
            }
        } else {
            if (DstCs->IsFullRange) {
                yScale = 1.0;              yOff = 0.0;
                cScale = 1.0;              cOff = 128.0 / 255.0;
            } else {
                yScale = 219.0 / 255.0;    yOff = 16.0 / 255.0;
                cScale = 224.0 / 255.0;    cOff = 128.0 / 255.0;
            }
        }

        double invCb = 0.5 / (1.0 - kb);
        double invCr = 0.5 / (1.0 - kr);

        fromRgb[0][0] = yScale * kr;
        fromRgb[0][1] = yScale * kg;
        fromRgb[0][2] = yScale * kb;
        fromRgb[0][3] = yOff;

        fromRgb[1][0] = cScale * (-kr * invCb);
        fromRgb[1][1] = cScale * (-kg * invCb);
        fromRgb[1][2] = cScale * (0.5);
        fromRgb[1][3] = cOff;

        fromRgb[2][0] = cScale * (0.5);
        fromRgb[2][1] = cScale * (-kg * invCr);
        fromRgb[2][2] = cScale * (-kb * invCr);
        fromRgb[2][3] = cOff;
    } else {
        if (DstCs->IsFullRange) {
            fromRgb[0][0] = 1.0; fromRgb[1][1] = 1.0; fromRgb[2][2] = 1.0;
        } else {
            double s = DstIs10Bit ? (876.0 / 1023.0) : (219.0 / 255.0);
            double o = DstIs10Bit ? (64.0 / 1023.0)  : (16.0 / 255.0);
            fromRgb[0][0] = s; fromRgb[0][3] = o;
            fromRgb[1][1] = s; fromRgb[1][3] = o;
            fromRgb[2][2] = s; fromRgb[2][3] = o;
        }
    }

    double finalMat[3][4];
    if (SrcIsYuv && DstIsYuv &&
        SrcIs10Bit == DstIs10Bit &&
        SrcCs->Matrix == DstCs->Matrix &&
        SrcCs->IsFullRange == DstCs->IsFullRange) {
        /* Exact identity for same-space YUV->YUV (including SAND128 -> Linear detile) */
        memset(finalMat, 0, sizeof(finalMat));
        finalMat[0][0] = 1.0;
        finalMat[1][1] = 1.0;
        finalMat[2][2] = 1.0;
    } else {
        ComposeAffine3x4(fromRgb, toRgb, finalMat);
    }

    for (int i = 0; i < 4; ++i) {
        OutMatR[i] = (FLOAT)finalMat[0][i];
        OutMatG[i] = (FLOAT)finalMat[1][i];
        OutMatB[i] = (FLOAT)finalMat[2][i];
    }
}

static void EnsureVpStageKeys(VC7_UMD_DEVICE *Dev)
{
    if (!Dev || Dev->VpKeysValid) {
        return;
    }
    Vc7UmdEnsureBuiltinStageKeys(Dev);
    Vc7UmdShaderCacheComputeStageKey(
        &Dev->ShaderCache, 0x53463756u,
        g_Vc7BuiltinVpNv12LinPsDxbc, (UINT32)sizeof(g_Vc7BuiltinVpNv12LinPsDxbc),
        &Dev->BuiltinVpNv12LinPsKey);
    Vc7UmdShaderCacheComputeStageKey(
        &Dev->ShaderCache, 0x53463756u,
        g_Vc7BuiltinVpP010LinPsDxbc, (UINT32)sizeof(g_Vc7BuiltinVpP010LinPsDxbc),
        &Dev->BuiltinVpP010LinPsKey);
    Vc7UmdShaderCacheComputeStageKey(
        &Dev->ShaderCache, 0x53463756u,
        g_Vc7BuiltinVpSand8PsDxbc, (UINT32)sizeof(g_Vc7BuiltinVpSand8PsDxbc),
        &Dev->BuiltinVpSand8PsKey);
    Vc7UmdShaderCacheComputeStageKey(
        &Dev->ShaderCache, 0x53463756u,
        g_Vc7BuiltinVpSand30PsDxbc, (UINT32)sizeof(g_Vc7BuiltinVpSand30PsDxbc),
        &Dev->BuiltinVpSand30PsKey);
    Vc7UmdShaderCacheComputeStageKey(
        &Dev->ShaderCache, 0x53463756u,
        g_Vc7BuiltinVpRgbPsDxbc, (UINT32)sizeof(g_Vc7BuiltinVpRgbPsDxbc),
        &Dev->BuiltinVpRgbPsKey);
    Vc7UmdShaderCacheComputeStageKey(
        &Dev->ShaderCache, 0x53463756u,
        g_Vc7BuiltinVpYuy2PsDxbc, (UINT32)sizeof(g_Vc7BuiltinVpYuy2PsDxbc),
        &Dev->BuiltinVpYuy2PsKey);
    Vc7UmdShaderCacheComputeStageKey(
        &Dev->ShaderCache, 0x53463756u,
        g_Vc7BuiltinDetileSand8YPsDxbc, (UINT32)sizeof(g_Vc7BuiltinDetileSand8YPsDxbc),
        &Dev->BuiltinDetileSand8YPsKey);
    Vc7UmdShaderCacheComputeStageKey(
        &Dev->ShaderCache, 0x53463756u,
        g_Vc7BuiltinDetileSand8UvPsDxbc, (UINT32)sizeof(g_Vc7BuiltinDetileSand8UvPsDxbc),
        &Dev->BuiltinDetileSand8UvPsKey);
    Vc7UmdShaderCacheComputeStageKey(
        &Dev->ShaderCache, 0x53463756u,
        g_Vc7BuiltinDetileSand30YPsDxbc, (UINT32)sizeof(g_Vc7BuiltinDetileSand30YPsDxbc),
        &Dev->BuiltinDetileSand30YPsKey);
    Vc7UmdShaderCacheComputeStageKey(
        &Dev->ShaderCache, 0x53463756u,
        g_Vc7BuiltinDetileSand30UvPsDxbc, (UINT32)sizeof(g_Vc7BuiltinDetileSand30UvPsDxbc),
        &Dev->BuiltinDetileSand30UvPsKey);
    Vc7UmdShaderCacheComputeStageKey(
        &Dev->ShaderCache, 0x53463756u,
        g_Vc7BuiltinUnpackYuy2YPsDxbc, (UINT32)sizeof(g_Vc7BuiltinUnpackYuy2YPsDxbc),
        &Dev->BuiltinUnpackYuy2YPsKey);
    Vc7UmdShaderCacheComputeStageKey(
        &Dev->ShaderCache, 0x53463756u,
        g_Vc7BuiltinUnpackYuy2UvPsDxbc, (UINT32)sizeof(g_Vc7BuiltinUnpackYuy2UvPsDxbc),
        &Dev->BuiltinUnpackYuy2UvPsKey);
    Vc7UmdShaderCacheComputeStageKey(
        &Dev->ShaderCache, 0x53563756u,
        g_Vc7BuiltinVpVsDxbc, (UINT32)sizeof(g_Vc7BuiltinVpVsDxbc),
        &Dev->BuiltinVpVsKey);
    Dev->VpKeysValid = TRUE;
}

typedef enum _VC7_VP_SHADER_KIND {
    Vc7VpShaderNv12Lin        = 0,
    Vc7VpShaderP010Lin        = 1,
    Vc7VpShaderSand8          = 2,
    Vc7VpShaderSand30         = 3,
    Vc7VpShaderRgb            = 4,
    Vc7VpShaderDetileSand8Y   = 5,
    Vc7VpShaderDetileSand8Uv  = 6,
    Vc7VpShaderDetileSand30Y  = 7,
    Vc7VpShaderDetileSand30Uv = 8,
    Vc7VpShaderYuy2           = 9,
    Vc7VpShaderUnpackYuy2Y    = 10,
    Vc7VpShaderUnpackYuy2Uv   = 11
} VC7_VP_SHADER_KIND;

static const VC7_PROG_CACHE_ENTRY *GetVpProgram(
    VC7_UMD_DEVICE *Dev,
    VC7_VP_SHADER_KIND Kind,
    VC7_PIXEL_FORMAT RtFmt)
{
    if (!Dev) {
        return NULL;
    }
    if ((UINT32)Kind < VC7_UMD_VP_SHADER_KIND_COUNT && (UINT32)RtFmt < VC7_UMD_BUILTIN_FMT_SLOTS) {
        const VC7_PROG_CACHE_ENTRY *fast = Dev->VpProgFast[(UINT32)Kind][(UINT32)RtFmt];
        if (fast != NULL) {
            return fast;
        }
    }

    EnsureVpStageKeys(Dev);

    const VC7_BLAKE3_HASH *psKey = NULL;
    const VOID *psDxbc = NULL;
    UINT32 psSize = 0u;

    switch (Kind) {
    case Vc7VpShaderNv12Lin:
        psKey  = &Dev->BuiltinVpNv12LinPsKey;
        psDxbc = g_Vc7BuiltinVpNv12LinPsDxbc;
        psSize = (UINT32)sizeof(g_Vc7BuiltinVpNv12LinPsDxbc);
        break;
    case Vc7VpShaderP010Lin:
        psKey  = &Dev->BuiltinVpP010LinPsKey;
        psDxbc = g_Vc7BuiltinVpP010LinPsDxbc;
        psSize = (UINT32)sizeof(g_Vc7BuiltinVpP010LinPsDxbc);
        break;
    case Vc7VpShaderSand8:
        psKey  = &Dev->BuiltinVpSand8PsKey;
        psDxbc = g_Vc7BuiltinVpSand8PsDxbc;
        psSize = (UINT32)sizeof(g_Vc7BuiltinVpSand8PsDxbc);
        break;
    case Vc7VpShaderSand30:
        psKey  = &Dev->BuiltinVpSand30PsKey;
        psDxbc = g_Vc7BuiltinVpSand30PsDxbc;
        psSize = (UINT32)sizeof(g_Vc7BuiltinVpSand30PsDxbc);
        break;
    case Vc7VpShaderDetileSand8Y:
        psKey  = &Dev->BuiltinDetileSand8YPsKey;
        psDxbc = g_Vc7BuiltinDetileSand8YPsDxbc;
        psSize = (UINT32)sizeof(g_Vc7BuiltinDetileSand8YPsDxbc);
        break;
    case Vc7VpShaderDetileSand8Uv:
        psKey  = &Dev->BuiltinDetileSand8UvPsKey;
        psDxbc = g_Vc7BuiltinDetileSand8UvPsDxbc;
        psSize = (UINT32)sizeof(g_Vc7BuiltinDetileSand8UvPsDxbc);
        break;
    case Vc7VpShaderDetileSand30Y:
        psKey  = &Dev->BuiltinDetileSand30YPsKey;
        psDxbc = g_Vc7BuiltinDetileSand30YPsDxbc;
        psSize = (UINT32)sizeof(g_Vc7BuiltinDetileSand30YPsDxbc);
        break;
    case Vc7VpShaderDetileSand30Uv:
        psKey  = &Dev->BuiltinDetileSand30UvPsKey;
        psDxbc = g_Vc7BuiltinDetileSand30UvPsDxbc;
        psSize = (UINT32)sizeof(g_Vc7BuiltinDetileSand30UvPsDxbc);
        break;
    case Vc7VpShaderYuy2:
        psKey  = &Dev->BuiltinVpYuy2PsKey;
        psDxbc = g_Vc7BuiltinVpYuy2PsDxbc;
        psSize = (UINT32)sizeof(g_Vc7BuiltinVpYuy2PsDxbc);
        break;
    case Vc7VpShaderUnpackYuy2Y:
        psKey  = &Dev->BuiltinUnpackYuy2YPsKey;
        psDxbc = g_Vc7BuiltinUnpackYuy2YPsDxbc;
        psSize = (UINT32)sizeof(g_Vc7BuiltinUnpackYuy2YPsDxbc);
        break;
    case Vc7VpShaderUnpackYuy2Uv:
        psKey  = &Dev->BuiltinUnpackYuy2UvPsKey;
        psDxbc = g_Vc7BuiltinUnpackYuy2UvPsDxbc;
        psSize = (UINT32)sizeof(g_Vc7BuiltinUnpackYuy2UvPsDxbc);
        break;
    case Vc7VpShaderRgb:
    default:
        psKey  = &Dev->BuiltinVpRgbPsKey;
        psDxbc = g_Vc7BuiltinVpRgbPsDxbc;
        psSize = (UINT32)sizeof(g_Vc7BuiltinVpRgbPsDxbc);
        break;
    }

    VC7_FS_COMPILE_KEY key;
    memset(&key, 0, sizeof(key));
    key.CbufMask       = 1u;
    key.F32ColorRbMask = IsFloat32OrIntFmt(RtFmt) ? 1u : 0u;
    key.Norm16Mask     = IsNorm16Fmt(RtFmt) ? 1u : 0u;
    key.SamplerIs32b   = 0xFFFFFFFFu;
    key.Rt0Format      = RtFmt;

    char errBuf[256] = { 0 };
    const VC7_PROG_CACHE_ENTRY *prog = Vc7UmdShaderCacheGetOrCompileGraphicsPrehashed(
        Dev,
        &Dev->BuiltinVpVsKey, g_Vc7BuiltinVpVsDxbc, (UINT32)sizeof(g_Vc7BuiltinVpVsDxbc), NULL, 0u,
        NULL, NULL, 0u, NULL, 0u,
        psKey, psDxbc, psSize, NULL, 0u,
        &key, errBuf, sizeof(errBuf));
    if (prog && prog->Uploaded &&
        (UINT32)Kind < VC7_UMD_VP_SHADER_KIND_COUNT &&
        (UINT32)RtFmt < VC7_UMD_BUILTIN_FMT_SLOTS) {
        Dev->VpProgFast[(UINT32)Kind][(UINT32)RtFmt] = prog;
    }
    return prog;
}

static void ComputeTransformedQuadUvs(
    D3D11_1DDI_VIDEO_PROCESSOR_ROTATION Rot,
    BOOL FlipH,
    BOOL FlipV,
    FLOAT OutU[4],
    FLOAT OutV[4])
{
    /* Quad corners in screen space: 0=TL(0,0), 1=TR(1,0), 2=BL(0,1), 3=BR(1,1) */
    const FLOAT bx[4] = { 0.0f, 1.0f, 0.0f, 1.0f };
    const FLOAT by[4] = { 0.0f, 0.0f, 1.0f, 1.0f };

    for (int i = 0; i < 4; ++i) {
        FLOAT x = bx[i];
        FLOAT y = by[i];
        FLOAT u = x, v = y;
        switch (Rot) {
        case D3D11_1DDI_VIDEO_PROCESSOR_ROTATION_90:
            u = y;
            v = 1.0f - x;
            break;
        case D3D11_1DDI_VIDEO_PROCESSOR_ROTATION_180:
            u = 1.0f - x;
            v = 1.0f - y;
            break;
        case D3D11_1DDI_VIDEO_PROCESSOR_ROTATION_270:
            u = 1.0f - y;
            v = x;
            break;
        case D3D11_1DDI_VIDEO_PROCESSOR_ROTATION_IDENTITY:
        default:
            u = x;
            v = y;
            break;
        }
        if (FlipH) { u = 1.0f - u; }
        if (FlipV) { v = 1.0f - v; }
        OutU[i] = u;
        OutV[i] = v;
    }
}

static UINT16 VpFloatToHalf(FLOAT f)
{
    UINT32 bits = 0u;
    memcpy(&bits, &f, 4u);
    UINT32 sign = (bits >> 16) & 0x8000u;
    INT32 exp   = (INT32)((bits >> 23) & 0xFFu) - 127;
    UINT32 mant = bits & 0x007FFFFFu;
    if (exp == 128) return (UINT16)(sign | 0x7C00u | (mant ? 0x0200u : 0u));
    if (exp > 15)   return (UINT16)(sign | 0x7C00u);
    if (exp >= -14) return (UINT16)(sign | (((UINT32)(exp + 15) << 10) + ((mant + 0x00001000u) >> 13)));
    if (exp >= -24) return (UINT16)(sign | ((mant | 0x00800000u) >> ((UINT32)(-14 - exp) + 13u)));
    return (UINT16)sign;
}

static void PackRtClear(VC7_RT_DESC *Rt, VC7_PIXEL_FORMAT Fmt, const FLOAT Col[4])
{
    Rt->ClearColorFloat[0] = Col[0];
    Rt->ClearColorFloat[1] = Col[1];
    Rt->ClearColorFloat[2] = Col[2];
    Rt->ClearColorFloat[3] = Col[3];

    if (Fmt == VC7_FMT_R10G10B10A2_UNORM || Fmt == VC7_FMT_R16G16B16A16_FLOAT) {
        FLOAT c0 = (Fmt == VC7_FMT_R10G10B10A2_UNORM) ? Clamp01F(Col[0]) : Col[0];
        FLOAT c1 = (Fmt == VC7_FMT_R10G10B10A2_UNORM) ? Clamp01F(Col[1]) : Col[1];
        FLOAT c2 = (Fmt == VC7_FMT_R10G10B10A2_UNORM) ? Clamp01F(Col[2]) : Col[2];
        FLOAT c3 = (Fmt == VC7_FMT_R10G10B10A2_UNORM) ? Clamp01F(Col[3]) : Col[3];
        Rt->UseRawClearWords   = true;
        Rt->ClearColorWords[0] = (UINT32)VpFloatToHalf(c0) | ((UINT32)VpFloatToHalf(c1) << 16);
        Rt->ClearColorWords[1] = (UINT32)VpFloatToHalf(c2) | ((UINT32)VpFloatToHalf(c3) << 16);
        Rt->ClearColorWords[2] = 0u;
        Rt->ClearColorWords[3] = 0u;
    } else if (Fmt == VC7_FMT_R16_UNORM || Fmt == VC7_FMT_R16G16_UNORM) {
        UINT32 r16 = (UINT32)(Clamp01F(Col[0]) * 65535.0f + 0.5f) & 0xFFFFu;
        UINT32 g16 = (UINT32)(Clamp01F(Col[1]) * 65535.0f + 0.5f) & 0xFFFFu;
        Rt->UseRawClearWords   = true;
        Rt->ClearColorWords[0] = r16 | (g16 << 16);
        Rt->ClearColorWords[1] = 0u;
        Rt->ClearColorWords[2] = 0u;
        Rt->ClearColorWords[3] = 0u;
    } else {
        UINT32 r = (UINT32)(Clamp01F(Col[0]) * 255.0f + 0.5f) & 0xFFu;
        UINT32 g = (UINT32)(Clamp01F(Col[1]) * 255.0f + 0.5f) & 0xFFu;
        UINT32 b = (UINT32)(Clamp01F(Col[2]) * 255.0f + 0.5f) & 0xFFu;
        UINT32 a = (UINT32)(Clamp01F(Col[3]) * 255.0f + 0.5f) & 0xFFu;
        Rt->ClearColorRgba = r | (g << 8) | (b << 16) | (a << 24);
    }
}

static void ComputeBackgroundClearColor(
    const VC7_UMD_VP *Vp,
    BOOL DstIsYuv,
    BOOL DstIs10Bit,
    const VC7_VP_CS_INFO *DstCs,
    FLOAT OutRgbaOrYuv[4])
{
    FLOAT raw[4];
    if (Vp->BackgroundIsYCbCr) {
        raw[0] = Vp->BackgroundColor.YCbCr.Y;
        raw[1] = Vp->BackgroundColor.YCbCr.Cb;
        raw[2] = Vp->BackgroundColor.YCbCr.Cr;
        raw[3] = Vp->BackgroundColor.YCbCr.A;
    } else {
        raw[0] = Vp->BackgroundColor.RGBA.R;
        raw[1] = Vp->BackgroundColor.RGBA.G;
        raw[2] = Vp->BackgroundColor.RGBA.B;
        raw[3] = Vp->BackgroundColor.RGBA.A;
    }

    VC7_VP_CS_INFO bgCs;
    bgCs.IsYCbCr     = Vp->BackgroundIsYCbCr;
    bgCs.IsFullRange = TRUE;
    bgCs.Matrix      = DstCs->Matrix;

    FLOAT mR[4], mG[4], mB[4];
    BuildCscMatrix(Vp->BackgroundIsYCbCr, FALSE, &bgCs, DstIsYuv, DstIs10Bit, DstCs, mR, mG, mB);
    OutRgbaOrYuv[0] = Clamp01F(mR[0] * raw[0] + mR[1] * raw[1] + mR[2] * raw[2] + mR[3]);
    OutRgbaOrYuv[1] = Clamp01F(mG[0] * raw[0] + mG[1] * raw[1] + mG[2] * raw[2] + mG[3]);
    OutRgbaOrYuv[2] = Clamp01F(mB[0] * raw[0] + mB[1] * raw[1] + mB[2] * raw[2] + mB[3]);
    OutRgbaOrYuv[3] = (Vp->AlphaFillMode == D3D11_1DDI_VIDEO_PROCESSOR_ALPHA_FILL_MODE_OPAQUE)
        ? 1.0f : Clamp01F(raw[3]);
}

/* Execute one TBDR pass (either full RGBA output, or Plane 0 Luma / Plane 1 Chroma of NV12/P010) */
static HRESULT ExecuteVpPlanePass(
    VC7_UMD_DEVICE *Dev,
    const VC7_UMD_VP *Vp,
    VC7_UMD_RESOURCE *DstRes,
    UINT32 DstSlice,
    UINT32 DstMip,
    UINT32 OutPlaneMode, /* 0 = RGBA, 1 = Y plane, 2 = UV plane */
    UINT StreamCount,
    const D3D11_1DDI_VIDEO_PROCESSOR_STREAM *pStreams)
{
    BOOL dstIsYuv   = Vc7UmdIsPlanarYuvFormat(DstRes->DxgiFormat);
    BOOL dstIsP010  = (DstRes->DxgiFormat == DXGI_FORMAT_P010);
    BOOL dstIs10Bit = (dstIsP010 || DstRes->DxgiFormat == DXGI_FORMAT_R10G10B10A2_UNORM);

    VC7_VP_CS_INFO dstCs = Vp->OutputColorSpace;
    if (!Vp->OutputCsExplicit) {
        dstCs.IsYCbCr     = dstIsYuv;
        dstCs.IsFullRange = dstIsYuv ? FALSE : TRUE;
        dstCs.Matrix      = Vc7CscBt709;
    }

    UINT32 fullW = (DstRes->Width  >> DstMip); if (fullW == 0u) fullW = 1u;
    UINT32 fullH = (DstRes->Height >> DstMip); if (fullH == 0u) fullH = 1u;
    UINT32 rtW   = (OutPlaneMode == 2u) ? ((fullW + 1u) / 2u) : fullW;
    UINT32 rtH   = (OutPlaneMode == 2u) ? ((fullH + 1u) / 2u) : fullH;

    VC7_PIXEL_FORMAT rtFmt = DstRes->InternalFormat;
    if (OutPlaneMode == 1u) {
        rtFmt = dstIsP010 ? VC7_FMT_R16_UNORM : VC7_FMT_R8_UNORM;
    } else if (OutPlaneMode == 2u) {
        rtFmt = dstIsP010 ? VC7_FMT_R16G16_UNORM : VC7_FMT_R8G8_UNORM;
    }

    /* Compute TargetRect in RT coordinates early so pure full-cover YUV/SAND128 passes
     * skip compiling/looking up the unused Vc7VpShaderRgb background program. */
    UINT32 trX0 = 0u, trY0 = 0u, trX1 = rtW, trY1 = rtH;
    if (Vp->TargetRectEnabled) {
        LONG l = Vp->TargetRect.left;
        LONG t = Vp->TargetRect.top;
        LONG r = Vp->TargetRect.right;
        LONG b = Vp->TargetRect.bottom;
        if (OutPlaneMode == 2u) { l /= 2; t /= 2; r = (r + 1) / 2; b = (b + 1) / 2; }
        trX0 = (l > 0) ? (UINT32)l : 0u;
        trY0 = (t > 0) ? (UINT32)t : 0u;
        trX1 = (r > 0) ? (UINT32)r : 0u;
        trY1 = (b > 0) ? (UINT32)b : 0u;
        if (trX1 > rtW) trX1 = rtW;
        if (trY1 > rtH) trY1 = rtH;
        if (trX0 >= trX1 || trY0 >= trY1) {
            return S_OK;
        }
    }
    BOOL fullTargetCover = (trX0 == 0u && trY0 == 0u && trX1 == rtW && trY1 == rtH);

    /* Resolve any RGB Linear shadow UIFs, pre-upload VP shaders, and prepare Node 1 HEVC DPB detile-bind
     * BEFORE emitting Vc7CmdHevcDetileBind (so ShaderSlab MapGpuVirtualAddressCb never bumps MmuGlobalGen
     * between DetileBind and ClSubmit!). */
    const VC7_PROG_CACHE_ENTRY *bgProg = !fullTargetCover
        ? GetVpProgram(Dev, Vc7VpShaderRgb, rtFmt)
        : NULL;
    const VC7_PROG_CACHE_ENTRY *streamProgs[VC7_UMD_VP_MAX_STREAMS];
    VC7_VP_SHADER_KIND          streamKinds[VC7_UMD_VP_MAX_STREAMS];
    memset(streamProgs, 0, sizeof(streamProgs));
    memset(streamKinds, 0, sizeof(streamKinds));

    VC7_UMD_RESOURCE *boundHevcRes = NULL;
    UINT32 boundHevcSlice = 0u;
    for (UINT si = 0u; si < StreamCount && si < VC7_UMD_VP_MAX_STREAMS; ++si) {
        if (!pStreams[si].Enable || !pStreams[si].hInputSurface.pDrvPrivate) {
            continue;
        }
        VC7_UMD_VPIV *vpiv = (VC7_UMD_VPIV *)pStreams[si].hInputSurface.pDrvPrivate;
        if (!vpiv || vpiv->Magic != VC7_UMD_VPIV_MAGIC || !vpiv->Resource) {
            continue;
        }
        VC7_UMD_RESOURCE *srcRes = vpiv->Resource;
        if (srcRes->IsOpened && srcRes->SandSwapMetaPage4K != 0u) {
            (void)Vc7UmdSyncSharedSandRuntimeTag(Dev, srcRes);
        }
        if (srcRes->LinearBoStaleFromUif) {
            (void)Vc7UmdSyncStaleLinearYuvFromUif(Dev, srcRes);
        }
        const VC7_VP_STREAM_STATE *ssPre = &Vp->Streams[si];
        BOOL preSand128 = (srcRes->TilingMode == VC7_TILING_SAND128 ||
                           srcRes->RuntimeSand128Active ||
                           ssPre->SandExt.TilingMode == VC7_TILING_SAND128);
        BOOL preP030 = (preSand128 &&
                        (srcRes->DxgiFormat == DXGI_FORMAT_P010 || ssPre->SandExt.IsP030 != 0u));
        VC7_VP_SHADER_KIND preKind = preSand128
            ? (preP030 ? Vc7VpShaderSand30 : Vc7VpShaderSand8)
            : ((srcRes->DxgiFormat == DXGI_FORMAT_NV12) ? Vc7VpShaderNv12Lin
               : ((srcRes->DxgiFormat == DXGI_FORMAT_P010) ? Vc7VpShaderP010Lin
                  : ((srcRes->DxgiFormat == DXGI_FORMAT_YUY2) ? Vc7VpShaderYuy2 : Vc7VpShaderRgb)));
        streamKinds[si] = preKind;
        streamProgs[si] = GetVpProgram(Dev, preKind, rtFmt);

        Vc7UmdMaterializePendingClear(Dev, srcRes);
        if (srcRes->IsHevcDpb && srcRes->HevcAllocSlot != 0u) {
            UINT32 sSlice = (vpiv->FirstArraySlice < srcRes->ArraySize) ? vpiv->FirstArraySlice : 0u;
            HRESULT hrW = Vc7UmdWaitHevcFenceOnNode0(Dev, srcRes, sSlice);
            if (FAILED(hrW)) return hrW;
            HRESULT hrWin = Vc7UmdEnsureHevcDetileWindow(Dev, srcRes->SandSliceBindBytes);
            if (FAILED(hrWin)) return hrWin;
            boundHevcRes   = srcRes;
            boundHevcSlice = sSlice;
        } else if (!Vc7UmdIsPlanarYuvFormat(srcRes->DxgiFormat) &&
                   srcRes->DxgiFormat != DXGI_FORMAT_YUY2 &&
                   srcRes->IsLinear) {
            if (!Vc7UmdEnsureLinearResourceShadowUif(Dev, srcRes)) {
                return E_FAIL;
            }
        }
    }

    UINT32 qtsRtScale = (rtFmt == VC7_FMT_R10G10B10A2_UNORM || rtFmt == VC7_FMT_R16G16B16A16_FLOAT) ? 2u : 1u;
    if ((StreamCount > 0u || !fullTargetCover) &&
        !Vc7UmdEnsureQtsCapacity(Dev, Vc7UmdEstimateQtsBytes(rtW, rtH, qtsRtScale, 1u))) {
        return E_OUTOFMEMORY;
    }

    VC7_RING_SLOT *slot = &Dev->Ring[Dev->CurRingSlot];
    if (slot->PacketCount + 4u > VC7_CMD_MAX_PACKETS) {
        HRESULT hrF = Vc7UmdFlushCommandStream(Dev, FALSE);
        if (FAILED(hrF)) return hrF;
        slot = &Dev->Ring[Dev->CurRingSlot];
    }
    if (slot->Arena.Capacity - slot->Arena.Offset < 256u * 1024u) {
        HRESULT hr = Vc7UmdFlushAndGrowArena(Dev, 256u * 1024u);
        if (FAILED(hr)) return hr;
        slot = &Dev->Ring[Dev->CurRingSlot];
    }

    /* Emit Node 0 Vc7CmdHevcDetileBind (READONLY) before TBDR pass if sampling a ContigSlice DPB */
    if (boundHevcRes != NULL) {
        VC7_CMD_PACKET bp;
        memset(&bp, 0, sizeof(bp));
        bp.Opcode                            = Vc7CmdHevcDetileBind;
        bp.SizeBytes                         = sizeof(bp);
        bp.u.HevcDetileBind.TargetGpuVa      = Dev->HevcDetileWinBo.GpuVa;
        bp.u.HevcDetileBind.ByteLength       = boundHevcRes->SandSliceBindBytes;
        bp.u.HevcDetileBind.SourceAllocSlot  = boundHevcRes->HevcAllocSlot;
        bp.u.HevcDetileBind.SourceSubslice   = boundHevcSlice;
        bp.u.HevcDetileBind.SourceByteOffset = 0u;
        bp.u.HevcDetileBind.BindFlags        = VC7_HEVC_BIND_FLAG_READONLY;
        HRESULT hrB = Vc7UmdAppendPacket(Dev, &bp);
        if (FAILED(hrB)) return hrB;
    }

    if (DstRes->LinearBoStaleFromUif) {
        if (!fullTargetCover) {
            (void)Vc7UmdSyncStaleLinearYuvFromUif(Dev, DstRes);
        } else {
            DstRes->LinearBoStaleFromUif = FALSE;
        }
    }

    /* Configure destination RT */
    VC7_RT_DESC rt;
    memset(&rt, 0, sizeof(rt));
    rt.Width       = rtW;
    rt.Height      = rtH;
    rt.Format      = rtFmt;
    rt.SampleCount = 1u;
    rt.StoreResult = true;

    if (dstIsYuv) {
        UINT64 sliceBase = (UINT64)DstSlice * (UINT64)DstRes->DepthPitch;
        if (OutPlaneMode == 2u) {
            rt.GpuVa       = (UINT32)(DstRes->Bo.GpuVa + sliceBase + DstRes->Plane1OffsetBytes);
            rt.StrideBytes = DstRes->Plane1PitchBytes;
        } else {
            rt.GpuVa       = (UINT32)(DstRes->Bo.GpuVa + sliceBase);
            rt.StrideBytes = DstRes->RowPitch;
        }
        rt.Tiling = VC7_TILING_RASTER;
    } else if (DstRes->IsLinear) {
        UINT64 sliceBase = (UINT64)DstSlice * (UINT64)DstRes->DepthPitch;
        rt.GpuVa       = (UINT32)(DstRes->Bo.GpuVa + sliceBase);
        rt.Tiling      = VC7_TILING_RASTER;
        rt.StrideBytes = DstRes->RowPitch;
    } else {
        UINT32 dstOff = DstRes->Layout.Slices[DstMip].Offset + DstSlice * DstRes->Layout.LayerStrideBytes;
        rt.GpuVa                 = (UINT32)(DstRes->Bo.GpuVa + dstOff);
        rt.Tiling                = DstRes->Layout.Slices[DstMip].Tiling;
        rt.StrideBytes           = DstRes->Layout.Slices[DstMip].Stride;
        rt.PaddedHeightUifBlocks = DstRes->Layout.Slices[DstMip].PaddedHeightUifBlocks;
    }

    FLOAT bgCol[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
    ComputeBackgroundClearColor(Vp, dstIsYuv, dstIs10Bit, &dstCs, bgCol);
    FLOAT rtClear[4] = { bgCol[0], bgCol[1], bgCol[2], bgCol[3] };
    if (OutPlaneMode == 1u) {
        FLOAT y = dstIsP010 ? (floorf(bgCol[0] * 1023.0f + 0.5f) * (64.0f / 65535.0f)) : bgCol[0];
        rtClear[0] = y; rtClear[1] = 0.0f; rtClear[2] = 0.0f; rtClear[3] = 1.0f;
    } else if (OutPlaneMode == 2u) {
        FLOAT u = dstIsP010 ? (floorf(bgCol[1] * 1023.0f + 0.5f) * (64.0f / 65535.0f)) : bgCol[1];
        FLOAT v = dstIsP010 ? (floorf(bgCol[2] * 1023.0f + 0.5f) * (64.0f / 65535.0f)) : bgCol[2];
        rtClear[0] = u; rtClear[1] = v; rtClear[2] = 0.0f; rtClear[3] = 1.0f;
    }

    rt.LoadExisting = fullTargetCover ? false : true;
    PackRtClear(&rt, rtFmt, rtClear);

    VC7_PASS_BUILDER pass;
    if (!Vc7V3dPassBeginEx(&pass, &slot->Arena, &rt, NULL, 32768u)) {
        return E_FAIL;
    }

    /* If TargetRect is a sub-rect, fill background inside TargetRect first via RGB shader */
    if (!fullTargetCover) {
        if (bgProg && bgProg->Uploaded) {
            UINT32 vbVa = 0u, cbVa = 0u;
            VC7_VP_VERTEX *verts = (VC7_VP_VERTEX *)Vc7V3dArenaAlloc(&slot->Arena, 4u * sizeof(VC7_VP_VERTEX), 64u, &vbVa);
            VC7_VP_CB_PARAMS *cb = (VC7_VP_CB_PARAMS *)Vc7V3dArenaAlloc(&slot->Arena, sizeof(VC7_VP_CB_PARAMS), 64u, &cbVa);
            if (verts && cb) {
                memset(cb, 0, sizeof(*cb));
                cb->MatR[3] = bgCol[0];
                cb->MatG[3] = bgCol[1];
                cb->MatB[3] = bgCol[2];
                cb->ClampRect[0] = 1.0f;
                cb->ClampRect[1] = 1.0f;
                cb->AlphaOut[0]  = bgCol[3];
                cb->AlphaOut[1]  = 0.0f;
                cb->AlphaOut[2]  = (FLOAT)OutPlaneMode;
                cb->AlphaOut[3]  = dstIsP010 ? 2.0f : 1.0f;

                verts[0] = { -1.0f,  1.0f, 0.0f, 0.0f, 0.0f };
                verts[1] = {  1.0f,  1.0f, 0.0f, 1.0f, 0.0f };
                verts[2] = { -1.0f, -1.0f, 0.0f, 0.0f, 1.0f };
                verts[3] = {  1.0f, -1.0f, 0.0f, 1.0f, 1.0f };

                VC7_DRAW_CALL &draw = Dev->ScratchDraw;
                Dev->ActivePass.ScratchDrawValid = FALSE;
                memset(&draw, 0, sizeof(draw));
                draw.Program        = &bgProg->Graphics;
                draw.CoordCodeGpuVa = bgProg->CoordCodeGpuVa;
                draw.VsCodeGpuVa    = bgProg->VsCodeGpuVa;
                draw.FsCodeGpuVa    = bgProg->FsCodeGpuVa;
                draw.Viewport       = { (FLOAT)trX0, (FLOAT)trY0, (FLOAT)(trX1 - trX0), (FLOAT)(trY1 - trY0), 0.0f, 1.0f, true };
                draw.Scissor        = { trX0, trY0, trX1, trY1 };
                draw.Raster.CullMode = VC7_CULL_NONE;
                draw.Blend.Enabled   = false;
                draw.Blend.WriteMask = 0xFu;
                draw.AttrCount       = 2u;
                draw.Attrs[0] = { 0u, vbVa, 4u * sizeof(VC7_VP_VERTEX), 0u, sizeof(VC7_VP_VERTEX), 0u, VC7_VFMT_R32G32B32_FLOAT };
                draw.Attrs[1] = { 1u, vbVa, 4u * sizeof(VC7_VP_VERTEX), 12u, sizeof(VC7_VP_VERTEX), 0u, VC7_VFMT_R32G32_FLOAT };
                draw.FsBindings.UboGpuVa[0]           = cbVa;
                draw.FsBindings.UboSize[0]            = sizeof(VC7_VP_CB_PARAMS);
                draw.FsBindings.Textures[1].StateGpuVa = (UINT32)(Dev->DummyBo.GpuVa + VC7_DUMMY_TEX_STATE_OFF);
                draw.FsBindings.Textures[1].Width      = 1u;
                draw.FsBindings.Textures[1].Height     = 1u;
                draw.FsBindings.Textures[1].Depth      = 1u;
                draw.FsBindings.Textures[1].MipLevels  = 1u;
                draw.FsBindings.Samplers[0].StateGpuVa = (UINT32)(Dev->DummyBo.GpuVa + VC7_DUMMY_SAMP_POINT_OFF);
                draw.Topology             = VC7_PRIM_TRIANGLE_STRIP;
                draw.IndexOrVertexCount   = 4u;
                draw.InstanceCount        = 1u;
                (void)Vc7V3dPassEmitDraw(&pass, &draw);
            }
        }
    }

    /* Emit each enabled input stream in order (Stream 0 = main video, Stream 1+ = alpha substreams) */
    for (UINT si = 0u; si < StreamCount && si < VC7_UMD_VP_MAX_STREAMS; ++si) {
        const D3D11_1DDI_VIDEO_PROCESSOR_STREAM *st = &pStreams[si];
        if (!st->Enable || !st->hInputSurface.pDrvPrivate) {
            continue;
        }
        VC7_UMD_VPIV *vpiv = (VC7_UMD_VPIV *)st->hInputSurface.pDrvPrivate;
        if (!vpiv || vpiv->Magic != VC7_UMD_VPIV_MAGIC || !vpiv->Resource ||
            vpiv->Resource->Magic != VC7_UMD_RESOURCE_MAGIC) {
            continue;
        }
        VC7_UMD_RESOURCE *srcRes = vpiv->Resource;
        const VC7_VP_STREAM_STATE *ss = &Vp->Streams[si];

        UINT32 srcMip   = (vpiv->MipSlice < srcRes->MipLevels) ? vpiv->MipSlice : 0u;
        UINT32 srcSlice = (vpiv->FirstArraySlice < srcRes->ArraySize) ? vpiv->FirstArraySlice : 0u;
        UINT32 srcW     = (srcRes->Width  >> srcMip); if (srcW == 0u) srcW = 1u;
        UINT32 srcH     = (srcRes->Height >> srcMip); if (srcH == 0u) srcH = 1u;

        /* Source crop rect */
        FLOAT sx0 = 0.0f, sy0 = 0.0f, sx1 = (FLOAT)srcW, sy1 = (FLOAT)srcH;
        if (ss->SourceRectEnabled) {
            sx0 = (FLOAT)((ss->SourceRect.left   > 0) ? ss->SourceRect.left   : 0);
            sy0 = (FLOAT)((ss->SourceRect.top    > 0) ? ss->SourceRect.top    : 0);
            sx1 = (FLOAT)((ss->SourceRect.right  > 0) ? ss->SourceRect.right  : 0);
            sy1 = (FLOAT)((ss->SourceRect.bottom > 0) ? ss->SourceRect.bottom : 0);
            if (sx1 > (FLOAT)srcW) sx1 = (FLOAT)srcW;
            if (sy1 > (FLOAT)srcH) sy1 = (FLOAT)srcH;
            if (sx0 >= sx1 || sy0 >= sy1) continue;
        }

        /* Destination rect (in RT coordinates) */
        FLOAT dx0 = 0.0f, dy0 = 0.0f, dx1 = (FLOAT)rtW, dy1 = (FLOAT)rtH;
        if (ss->DestRectEnabled) {
            LONG dl = ss->DestRect.left;
            LONG dt = ss->DestRect.top;
            LONG dr = ss->DestRect.right;
            LONG db = ss->DestRect.bottom;
            if (OutPlaneMode == 2u) { dl /= 2; dt /= 2; dr = (dr + 1) / 2; db = (db + 1) / 2; }
            dx0 = (FLOAT)dl;
            dy0 = (FLOAT)dt;
            dx1 = (FLOAT)dr;
            dy1 = (FLOAT)db;
            if (dx0 >= dx1 || dy0 >= dy1) continue;
        }

        /* Determine shader kind & SAND128 parameters */
        BOOL srcIsYuv = (Vc7UmdIsPlanarYuvFormat(srcRes->DxgiFormat) || srcRes->DxgiFormat == DXGI_FORMAT_YUY2);
        BOOL isSand128 = (srcRes->TilingMode == VC7_TILING_SAND128 ||
                          srcRes->RuntimeSand128Active ||
                          ss->SandExt.TilingMode == VC7_TILING_SAND128);
        BOOL isP030 = (isSand128 &&
                       (srcRes->DxgiFormat == DXGI_FORMAT_P010 || ss->SandExt.IsP030 != 0u));
        BOOL srcIs10Bit = (srcRes->DxgiFormat == DXGI_FORMAT_P010 ||
                           srcRes->DxgiFormat == DXGI_FORMAT_R10G10B10A2_UNORM ||
                           isP030);

        VC7_VP_SHADER_KIND kind = Vc7VpShaderRgb;
        if (isSand128) {
            kind = isP030 ? Vc7VpShaderSand30 : Vc7VpShaderSand8;
        } else if (srcRes->DxgiFormat == DXGI_FORMAT_NV12) {
            kind = Vc7VpShaderNv12Lin;
        } else if (srcRes->DxgiFormat == DXGI_FORMAT_P010) {
            kind = Vc7VpShaderP010Lin;
        } else if (srcRes->DxgiFormat == DXGI_FORMAT_YUY2) {
            kind = Vc7VpShaderYuy2;
        }

        const VC7_PROG_CACHE_ENTRY *prog = (streamProgs[si] != NULL && streamKinds[si] == kind)
            ? streamProgs[si]
            : GetVpProgram(Dev, kind, rtFmt);
        if (!prog || !prog->Uploaded) {
            return E_FAIL;
        }

        VC7_VP_CS_INFO srcCs = ss->ColorSpace;
        if (!ss->ColorSpaceExplicit) {
            srcCs.IsYCbCr     = srcIsYuv || isSand128;
            srcCs.IsFullRange = srcCs.IsYCbCr ? FALSE : TRUE;
            srcCs.Matrix      = Vc7CscBt709;
        }

        /* Allocate VB + CB in Arena */
        UINT32 vbVa = 0u, cbVa = 0u;
        VC7_VP_VERTEX *verts = (VC7_VP_VERTEX *)Vc7V3dArenaAlloc(&slot->Arena, 4u * sizeof(VC7_VP_VERTEX), 64u, &vbVa);
        VC7_VP_CB_PARAMS *cb = (VC7_VP_CB_PARAMS *)Vc7V3dArenaAlloc(&slot->Arena, sizeof(VC7_VP_CB_PARAMS), 64u, &cbVa);
        if (!verts || !cb) {
            return E_OUTOFMEMORY;
        }
        memset(cb, 0, sizeof(*cb));

        BuildCscMatrix(srcIsYuv || isSand128, srcIs10Bit, &srcCs,
                       dstIsYuv, dstIs10Bit, &dstCs,
                       cb->MatR, cb->MatG, cb->MatB);

        cb->SrcRect[0] = sx0;
        cb->SrcRect[1] = sy0;
        cb->SrcRect[2] = sx1 - sx0;
        cb->SrcRect[3] = sy1 - sy0;

        FLOAT planarAlpha = ss->AlphaEnabled ? Clamp01F(ss->PlanarAlpha) : 1.0f;
        BOOL usePerPixelAlpha = (!srcIsYuv && !isSand128 && IsFormatWithAlpha(srcRes->DxgiFormat)) ? TRUE : FALSE;

        cb->AlphaOut[0] = planarAlpha;
        cb->AlphaOut[1] = usePerPixelAlpha ? 1.0f : 0.0f;
        cb->AlphaOut[2] = (FLOAT)OutPlaneMode;
        cb->AlphaOut[3] = dstIsP010 ? 2.0f : 1.0f;

        if (kind == Vc7VpShaderRgb) {
            cb->ClampRect[0] = 1.0f / (FLOAT)srcW;
            cb->ClampRect[1] = 1.0f / (FLOAT)srcH;
        } else {
            cb->ClampRect[0]    = sx0;
            cb->ClampRect[1]    = sy0;
            cb->ClampRect[2]    = (sx1 > sx0 + 1.0f) ? (sx1 - 1.0f) : sx0;
            cb->ClampRect[3]    = (sy1 > sy0 + 1.0f) ? (sy1 - 1.0f) : sy0;
            FLOAT cxMin = floorf(sx0 * 0.5f);
            FLOAT cyMin = floorf(sy0 * 0.5f);
            FLOAT cxMax = floorf((sx1 - 1.0f) * 0.5f);
            FLOAT cyMax = floorf((sy1 - 1.0f) * 0.5f);
            if (cxMax < cxMin) cxMax = cxMin;
            if (cyMax < cyMin) cyMax = cyMin;
            cb->ChromaClamp[0]  = cxMin;
            cb->ChromaClamp[1]  = cyMin;
            cb->ChromaClamp[2]  = cxMax;
            cb->ChromaClamp[3]  = cyMax;

            if (isSand128) {
                UINT32 yStride = (ss->SandExt.YColStrideRows > 0u)
                    ? ss->SandExt.YColStrideRows
                    : ((srcRes->SandCol128StrideRows > 0u) ? srcRes->SandCol128StrideRows : srcH);
                UINT32 uvStride = (ss->SandExt.UVColStrideRows > 0u)
                    ? ss->SandExt.UVColStrideRows
                    : ((srcRes->SandUvCol128StrideRows > 0u)
                       ? srcRes->SandUvCol128StrideRows
                       : ((srcRes->SandCol128StrideRows > 0u) ? srcRes->SandCol128StrideRows : ((srcH + 1u) / 2u)));
                UINT32 uvBase = ss->SandExt.Plane1OffsetBytes;
                if (uvBase == 0u) {
                    UINT32 numCols = isP030 ? ((srcW + 95u) / 96u) : ((srcW + 127u) / 128u);
                    uvBase = (srcRes->RuntimeSand128Active && srcRes->RuntimeSandUvOffBytes > 0u)
                        ? srcRes->RuntimeSandUvOffBytes
                        : ((srcRes->Plane1OffsetBytes > 0u && srcRes->TilingMode == VC7_TILING_SAND128)
                               ? srcRes->Plane1OffsetBytes
                               : (numCols * yStride * 128u));
                }
                cb->Layout[0] = 0u;
                cb->Layout[1] = yStride;
                cb->Layout[2] = uvBase;
                cb->Layout[3] = uvStride;
            } else {
                cb->Layout[0] = 0u;
                cb->Layout[1] = srcRes->RowPitch;
                cb->Layout[2] = srcRes->Plane1OffsetBytes;
                cb->Layout[3] = srcRes->Plane1PitchBytes;
            }
        }

        /* Build quad vertices with rotation & H/V flip */
        FLOAT qu[4], qv[4];
        ComputeTransformedQuadUvs(
            ss->RotationEnabled ? ss->Rotation : D3D11_1DDI_VIDEO_PROCESSOR_ROTATION_IDENTITY,
            ss->MirrorEnabled ? ss->FlipHorizontal : FALSE,
            ss->MirrorEnabled ? ss->FlipVertical : FALSE,
            qu, qv);

        verts[0] = { -1.0f,  1.0f, 0.0f, qu[0], qv[0] };
        verts[1] = {  1.0f,  1.0f, 0.0f, qu[1], qv[1] };
        verts[2] = { -1.0f, -1.0f, 0.0f, qu[2], qv[2] };
        verts[3] = {  1.0f, -1.0f, 0.0f, qu[3], qv[3] };

        VC7_DRAW_CALL &draw = Dev->ScratchDraw;
        Dev->ActivePass.ScratchDrawValid = FALSE;
        memset(&draw, 0, sizeof(draw));
        draw.Program        = &prog->Graphics;
        draw.CoordCodeGpuVa = prog->CoordCodeGpuVa;
        draw.VsCodeGpuVa    = prog->VsCodeGpuVa;
        draw.FsCodeGpuVa    = prog->FsCodeGpuVa;
        draw.Viewport       = { dx0, dy0, dx1 - dx0, dy1 - dy0, 0.0f, 1.0f, true };
        draw.Scissor        = { trX0, trY0, trX1, trY1 };
        draw.Raster.CullMode = VC7_CULL_NONE;

        /* Hardware blend for alpha substreams or fractional planar alpha */
        BOOL needBlend = (si > 0u || usePerPixelAlpha || planarAlpha < 0.9999f) && (OutPlaneMode == 0u);
        draw.Blend.Enabled   = needBlend ? true : false;
        draw.Blend.ColorOp   = VC7_BOP_ADD;
        draw.Blend.SrcColor  = VC7_BF_SRC_ALPHA;
        draw.Blend.DstColor  = VC7_BF_INV_SRC_ALPHA;
        draw.Blend.AlphaOp   = VC7_BOP_ADD;
        if (Vp->AlphaFillMode == D3D11_1DDI_VIDEO_PROCESSOR_ALPHA_FILL_MODE_OPAQUE) {
            draw.Blend.SrcAlpha = VC7_BF_ZERO;
            draw.Blend.DstAlpha = VC7_BF_ONE;
        } else {
            draw.Blend.SrcAlpha = VC7_BF_ONE;
            draw.Blend.DstAlpha = VC7_BF_INV_SRC_ALPHA;
        }
        draw.Blend.WriteMask = 0xFu;

        draw.AttrCount = 2u;
        draw.Attrs[0] = { 0u, vbVa, 4u * sizeof(VC7_VP_VERTEX), 0u,  sizeof(VC7_VP_VERTEX), 0u, VC7_VFMT_R32G32B32_FLOAT };
        draw.Attrs[1] = { 1u, vbVa, 4u * sizeof(VC7_VP_VERTEX), 12u, sizeof(VC7_VP_VERTEX), 0u, VC7_VFMT_R32G32_FLOAT };

        draw.FsBindings.UboGpuVa[0] = cbVa;
        draw.FsBindings.UboSize[0]  = sizeof(VC7_VP_CB_PARAMS);

        if (kind == Vc7VpShaderRgb) {
            const VC7_IMAGE_LAYOUT *srcLay = srcRes->IsLinear ? &srcRes->ShadowUifLayout : &srcRes->Layout;
            UINT64 srcBaseVa = srcRes->IsLinear ? srcRes->ShadowUifBo.GpuVa : srcRes->Bo.GpuVa;
            VC7_IMAGE_LAYOUT viewLay = *srcLay;
            viewLay.Format    = srcRes->InternalFormat;
            viewLay.ArraySize = 1u;
            viewLay.IsCube    = false;

            UINT32 texStateVa = 0u;
            UINT8 *texStateCpu = Vc7V3dArenaAlloc(&slot->Arena, 32u, 32u, &texStateVa);
            if (!texStateCpu) return E_OUTOFMEMORY;
            UINT32 layerVa = (UINT32)(srcBaseVa + (UINT64)srcSlice * srcLay->LayerStrideBytes);
            if (!Vc7V3dPackTextureState71(&viewLay, layerVa, srcMip, 1u, texStateCpu)) {
                return E_FAIL;
            }
            draw.FsBindings.Textures[1].StateGpuVa = texStateVa;
            draw.FsBindings.Textures[1].Width      = srcW;
            draw.FsBindings.Textures[1].Height     = srcH;
            draw.FsBindings.Textures[1].Depth      = 1u;
            draw.FsBindings.Textures[1].MipLevels  = 1u;
            draw.FsBindings.Samplers[0].StateGpuVa = (UINT32)(Dev->DummyBo.GpuVa + VC7_DUMMY_SAMP_LINEAR_OFF);
        } else {
            if (srcRes->IsHevcDpb && srcRes == boundHevcRes) {
                draw.FsBindings.SrvSsboGpuVa[0] = (UINT32)Dev->HevcDetileWinBo.GpuVa;
                draw.FsBindings.SrvSsboSize[0]  = srcRes->SandSliceBindBytes;
            } else {
                UINT64 sliceBase = (UINT64)srcSlice * (UINT64)srcRes->DepthPitch;
                UINT64 remain = (sliceBase < srcRes->Bo.SizeBytes) ? (srcRes->Bo.SizeBytes - sliceBase) : 0ull;
                draw.FsBindings.SrvSsboGpuVa[0] = (UINT32)(srcRes->Bo.GpuVa + sliceBase);
                draw.FsBindings.SrvSsboSize[0]  = (remain <= 0xFFFFFFFFull) ? (UINT32)remain : 0xFFFFFFFFu;
            }
        }

        draw.Topology           = VC7_PRIM_TRIANGLE_STRIP;
        draw.IndexOrVertexCount = 4u;
        draw.InstanceCount      = 1u;

        if (!Vc7V3dPassEmitDraw(&pass, &draw)) {
            return E_FAIL;
        }
    }

    VC7_CMD_PACKET pkt;
    if (!Vc7V3dPassEndEx(
            &pass,
            pass.HasDraws ? (UINT32)Dev->QmaBo.GpuVa : 0u,
            pass.HasDraws ? (UINT32)Dev->QmaBo.SizeBytes : 0u,
            pass.HasDraws ? (UINT32)Dev->QtsBo.GpuVa : 0u,
            pass.HasDraws ? (UINT32)Dev->QtsBo.SizeBytes : 0u,
            (DstRes->Bo.Tier == Vc7TierCachedReadback),
            &pkt)) {
        return E_FAIL;
    }
    Vc7UmdClampPacketTargetBytes(DstRes, DstMip, &pkt);

    HRESULT hr = Vc7UmdAppendPacket(Dev, &pkt);
    if (boundHevcRes != NULL) {
        VC7_CMD_PACKET ub;
        memset(&ub, 0, sizeof(ub));
        ub.Opcode                            = Vc7CmdHevcDetileBind;
        ub.SizeBytes                         = sizeof(ub);
        ub.u.HevcDetileBind.TargetGpuVa      = Dev->HevcDetileWinBo.GpuVa;
        ub.u.HevcDetileBind.ByteLength       = boundHevcRes->SandSliceBindBytes;
        ub.u.HevcDetileBind.SourceAllocSlot  = boundHevcRes->HevcAllocSlot;
        ub.u.HevcDetileBind.SourceSubslice   = boundHevcSlice;
        ub.u.HevcDetileBind.SourceByteOffset = 0u;
        ub.u.HevcDetileBind.BindFlags        = VC7_HEVC_BIND_FLAG_UNBIND;
        (void)Vc7UmdAppendPacket(Dev, &ub);
    }
    if (SUCCEEDED(hr)) {
        UINT64 pf = Dev->NextFenceValue + 1ull;
        DstRes->LastWriteFence = pf;
        if (DstRes->IsLinear) {
            DstRes->ShadowUifDirty = TRUE;
            Dev->DirtyFlags       |= VC7_DIRTY_SRV;
        }
        for (UINT si = 0u; si < StreamCount && si < VC7_UMD_VP_MAX_STREAMS; ++si) {
            if (pStreams[si].Enable && pStreams[si].hInputSurface.pDrvPrivate) {
                VC7_UMD_VPIV *vpiv = (VC7_UMD_VPIV *)pStreams[si].hInputSurface.pDrvPrivate;
                if (vpiv && vpiv->Magic == VC7_UMD_VPIV_MAGIC && vpiv->Resource) {
                    vpiv->Resource->LastReadFence = pf;
                }
            }
        }
    }
    return hr;
}

/* =========================================================================
 * Video Decoder DDIs (HEVC-WP5: Delegated to vc7umd_hevc_dec.cpp)
 * ========================================================================= */

static HRESULT APIENTRY Vc7VideoDecoderExtension(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HDECODE hDecode,
    CONST D3D11_1DDIARG_VIDEODECODEREXTENSION *pExt)
{
    (void)hDevice; (void)hDecode; (void)pExt;
    return E_NOTIMPL;
}

static HRESULT APIENTRY Vc7VideoDecoderGetHandle(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HDECODE hDecode, HANDLE *pHandle)
{
    (void)hDevice; (void)hDecode;
    if (pHandle) { *pHandle = NULL; }
    return E_NOTIMPL;
}

static HRESULT APIENTRY Vc7VideoDecoderEnableDownsampling(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HDECODE hDecode,
    D3DDDI_COLOR_SPACE_TYPE InputCs, CONST D3D11_1DDI_VIDEO_DECODER_DESC *pOutDesc,
    D3DDDI_COLOR_SPACE_TYPE OutputCs, UINT RefCount)
{
    (void)hDevice; (void)hDecode; (void)InputCs; (void)pOutDesc; (void)OutputCs; (void)RefCount;
    return E_NOTIMPL;
}

static HRESULT APIENTRY Vc7VideoDecoderUpdateDownsampling(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HDECODE hDecode,
    CONST D3D11_1DDI_VIDEO_DECODER_DESC *pOutDesc, D3DDDI_COLOR_SPACE_TYPE OutputCs)
{
    (void)hDevice; (void)hDecode; (void)pOutDesc; (void)OutputCs;
    return E_NOTIMPL;
}

/* =========================================================================
 * VideoProcessorEnum, Caps & VideoProcessor Lifecycle DDIs
 * ========================================================================= */

static SIZE_T APIENTRY Vc7CalcPrivateVideoProcessorEnumSize(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11_1DDIARG_CREATEVIDEOPROCESSORENUM *pCreate)
{
    (void)hDevice; (void)pCreate;
    return sizeof(VC7_UMD_VP_ENUM);
}

static HRESULT APIENTRY Vc7CreateVideoProcessorEnum(
    D3D10DDI_HDEVICE hDevice, CONST D3D11_1DDIARG_CREATEVIDEOPROCESSORENUM *pCreate,
    D3D11_1DDI_HVIDEOPROCESSORENUM hEnum, D3D11_1DDI_HRTVIDEOPROCESSORENUM hRTEnum)
{
    (void)hRTEnum;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_VP_ENUM *vpe = (VC7_UMD_VP_ENUM *)hEnum.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC || !vpe || !pCreate) {
        return E_INVALIDARG;
    }
    if (pCreate->Desc.InputWidth == 0u || pCreate->Desc.InputHeight == 0u ||
        pCreate->Desc.OutputWidth == 0u || pCreate->Desc.OutputHeight == 0u ||
        pCreate->Desc.InputWidth > 4096u || pCreate->Desc.InputHeight > 4096u ||
        pCreate->Desc.OutputWidth > 4096u || pCreate->Desc.OutputHeight > 4096u) {
        return E_INVALIDARG;
    }
    memset(vpe, 0, sizeof(*vpe));
    vpe->Magic = VC7_UMD_VP_ENUM_MAGIC;
    vpe->Desc  = pCreate->Desc;
    return S_OK;
}

static VOID APIENTRY Vc7DestroyVideoProcessorEnum(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSORENUM hEnum)
{
    (void)hDevice;
    VC7_UMD_VP_ENUM *vpe = (VC7_UMD_VP_ENUM *)hEnum.pDrvPrivate;
    if (vpe) { vpe->Magic = 0u; }
}

static VOID APIENTRY Vc7CheckVideoProcessorFormat(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSORENUM hEnum,
    DXGI_FORMAT Format, UINT *pSupported)
{
    (void)hDevice; (void)hEnum;
    if (!pSupported) { return; }
    if (IsSupportedVpFormat(Format)) {
        *pSupported = D3D11_1DDI_VIDEO_PROCESSOR_FORMAT_SUPPORT_INPUT |
                      D3D11_1DDI_VIDEO_PROCESSOR_FORMAT_SUPPORT_OUTPUT;
    } else {
        *pSupported = 0u;
    }
}

static VOID APIENTRY Vc7CheckVideoProcessorFormatConversion(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSORENUM hEnum,
    D3DWDDM2_0DDI_CHECK_VIDEO_PROCESSOR_FORMAT_CONVERSION *pConv)
{
    (void)hDevice; (void)hEnum;
    if (!pConv) { return; }
    pConv->Supported = (IsSupportedVpFormat(pConv->InputFormat) &&
                        IsSupportedVpFormat(pConv->OutputFormat))
                           ? TRUE : FALSE;
}

static VOID APIENTRY Vc7GetVideoProcessorCaps(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSORENUM hEnum,
    D3D11_1DDI_VIDEO_PROCESSOR_CAPS *pCaps)
{
    (void)hDevice; (void)hEnum;
    if (!pCaps) { return; }
    memset(pCaps, 0, sizeof(*pCaps));
    pCaps->DeviceCaps =
        D3D11_1DDI_VIDEO_PROCESSOR_DEVICE_CAPS_RGB_RANGE_CONVERSION |
        D3D11_1DDI_VIDEO_PROCESSOR_DEVICE_CAPS_YCbCr_MATRIX_CONVERSION |
        D3D11_1DDI_VIDEO_PROCESSOR_DEVICE_CAPS_NOMINAL_RANGE;
    pCaps->FeatureCaps =
        D3D11_1DDI_VIDEO_PROCESSOR_FEATURE_CAPS_ALPHA_FILL |
        D3D11_1DDI_VIDEO_PROCESSOR_FEATURE_CAPS_ROTATION |
        D3D11_1DDI_VIDEO_PROCESSOR_FEATURE_CAPS_ALPHA_STREAM |
        D3D11_1DDI_VIDEO_PROCESSOR_FEATURE_CAPS_MIRROR |
        D3D11_1DDI_VIDEO_PROCESSOR_FEATURE_CAPS_SHADER_USAGE;
    pCaps->FilterCaps              = 0u;
    pCaps->InputFormatCaps         = 0u;
    pCaps->AutoStreamCaps          = 0u;
    pCaps->StereoCaps              = 0u;
    pCaps->RateConversionCapsCount = 1u;
    pCaps->MaxInputStreams         = VC7_UMD_VP_MAX_STREAMS;
    pCaps->MaxStreamStates         = VC7_UMD_VP_MAX_STREAMS;
}

static VOID APIENTRY Vc7GetVideoProcessorRateConversionCaps(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSORENUM hEnum,
    UINT RateConversionIndex, D3D11_1DDI_VIDEO_PROCESSOR_RATE_CONVERSION_CAPS *pCaps)
{
    (void)hDevice; (void)hEnum; (void)RateConversionIndex;
    if (!pCaps) { return; }
    memset(pCaps, 0, sizeof(*pCaps));
    pCaps->ConversionCaps = D3D11_1DDI_VIDEO_PROCESSOR_CONVERSION_CAPS_DEINTERLACE_BOB;
}

static VOID APIENTRY Vc7GetVideoProcessorCustomRate(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSORENUM hEnum,
    UINT RateConversionIndex, UINT CustomRateIndex,
    D3D11_1DDI_VIDEO_PROCESSOR_CUSTOM_RATE *pRate)
{
    (void)hDevice; (void)hEnum; (void)RateConversionIndex; (void)CustomRateIndex;
    if (pRate) { memset(pRate, 0, sizeof(*pRate)); }
}

static VOID APIENTRY Vc7GetVideoProcessorFilterRange(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSORENUM hEnum,
    D3D11_1DDI_VIDEO_PROCESSOR_FILTER Filter, D3D11_1DDI_VIDEO_PROCESSOR_FILTER_RANGE *pRange)
{
    (void)hDevice; (void)hEnum; (void)Filter;
    if (pRange) {
        pRange->Minimum    = -100;
        pRange->Maximum    = 100;
        pRange->Default    = 0;
        pRange->Multiplier = 0.01f;
    }
}

static SIZE_T APIENTRY Vc7CalcPrivateVideoProcessorSize(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11_1DDIARG_CREATEVIDEOPROCESSOR *pCreate)
{
    (void)hDevice; (void)pCreate;
    return sizeof(VC7_UMD_VP);
}

static HRESULT APIENTRY Vc7CreateVideoProcessor(
    D3D10DDI_HDEVICE hDevice, CONST D3D11_1DDIARG_CREATEVIDEOPROCESSOR *pCreate,
    D3D11_1DDI_HVIDEOPROCESSOR hVp, D3D11_1DDI_HRTVIDEOPROCESSOR hRTVp)
{
    (void)hRTVp;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_VP *vp = (VC7_UMD_VP *)hVp.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC || !vp || !pCreate) {
        return E_INVALIDARG;
    }
    VC7_UMD_VP_ENUM *vpe = (VC7_UMD_VP_ENUM *)pCreate->hVideoProcessorEnum.pDrvPrivate;
    if (!vpe || vpe->Magic != VC7_UMD_VP_ENUM_MAGIC) {
        return E_INVALIDARG;
    }

    memset(vp, 0, sizeof(*vp));
    vp->Magic                      = VC7_UMD_VP_MAGIC;
    vp->ContentDesc                = vpe->Desc;
    vp->BackgroundIsYCbCr          = FALSE;
    vp->BackgroundColor.RGBA.A     = 1.0f;
    vp->OutputColorSpace.IsYCbCr   = FALSE;
    vp->OutputColorSpace.IsFullRange = TRUE;
    vp->OutputColorSpace.Matrix    = Vc7CscBt709;
    vp->AlphaFillMode              = D3D11_1DDI_VIDEO_PROCESSOR_ALPHA_FILL_MODE_OPAQUE;
    for (UINT i = 0u; i < VC7_UMD_VP_MAX_STREAMS; ++i) {
        vp->Streams[i].PlanarAlpha = 1.0f;
        vp->Streams[i].ColorSpace.IsYCbCr     = TRUE;
        vp->Streams[i].ColorSpace.IsFullRange = FALSE;
        vp->Streams[i].ColorSpace.Matrix      = Vc7CscBt709;
    }
    return S_OK;
}

static VOID APIENTRY Vc7DestroyVideoProcessor(D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOR hVp)
{
    (void)hDevice;
    VC7_UMD_VP *vp = (VC7_UMD_VP *)hVp.pDrvPrivate;
    if (vp) { vp->Magic = 0u; }
}

/* =========================================================================
 * VideoProcessor Output & Stream State Setters
 * ========================================================================= */

static VOID APIENTRY Vc7VpSetOutputTargetRect(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOR hVp, BOOL Enable, CONST RECT *pRect)
{
    (void)hDevice;
    VC7_UMD_VP *vp = (VC7_UMD_VP *)hVp.pDrvPrivate;
    if (!vp || vp->Magic != VC7_UMD_VP_MAGIC) { return; }
    vp->TargetRectEnabled = (Enable && pRect != NULL) ? TRUE : FALSE;
    if (vp->TargetRectEnabled) { vp->TargetRect = *pRect; }
}

static VOID APIENTRY Vc7VpSetOutputBackgroundColor(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOR hVp,
    BOOL YCbCr, CONST D3D11_1DDI_VIDEO_COLOR *pColor)
{
    (void)hDevice;
    VC7_UMD_VP *vp = (VC7_UMD_VP *)hVp.pDrvPrivate;
    if (!vp || vp->Magic != VC7_UMD_VP_MAGIC || !pColor) { return; }
    vp->BackgroundIsYCbCr = YCbCr ? TRUE : FALSE;
    vp->BackgroundColor   = *pColor;
}

static VOID APIENTRY Vc7VpSetOutputColorSpace(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOR hVp,
    CONST D3D11_1DDI_VIDEO_PROCESSOR_COLOR_SPACE *pColorSpace)
{
    (void)hDevice;
    VC7_UMD_VP *vp = (VC7_UMD_VP *)hVp.pDrvPrivate;
    if (!vp || vp->Magic != VC7_UMD_VP_MAGIC || !pColorSpace) { return; }
    DecodeLegacyColorSpace(pColorSpace, FALSE, &vp->OutputColorSpace);
    vp->OutputCsExplicit = TRUE;
}

static VOID APIENTRY Vc7VpSetOutputColorSpace1(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOR hVp,
    D3DDDI_COLOR_SPACE_TYPE ColorSpace)
{
    (void)hDevice;
    VC7_UMD_VP *vp = (VC7_UMD_VP *)hVp.pDrvPrivate;
    if (!vp || vp->Magic != VC7_UMD_VP_MAGIC) { return; }
    DecodeDdiColorSpace(ColorSpace, &vp->OutputColorSpace);
    vp->OutputCsExplicit = TRUE;
}

static VOID APIENTRY Vc7VpSetOutputAlphaFillMode(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOR hVp,
    D3D11_1DDI_VIDEO_PROCESSOR_ALPHA_FILL_MODE Mode, UINT StreamIndex)
{
    (void)hDevice;
    VC7_UMD_VP *vp = (VC7_UMD_VP *)hVp.pDrvPrivate;
    if (!vp || vp->Magic != VC7_UMD_VP_MAGIC) { return; }
    vp->AlphaFillMode      = Mode;
    vp->AlphaFillStreamIdx = StreamIndex;
}

static VOID APIENTRY Vc7VpSetOutputConstriction(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOR hVp, BOOL Enable, SIZE ConstrictonSize)
{
    (void)hDevice; (void)hVp; (void)Enable; (void)ConstrictonSize;
}

static VOID APIENTRY Vc7VpSetOutputStereoMode(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOR hVp, BOOL Enable)
{
    (void)hDevice; (void)hVp; (void)Enable;
}

static VOID APIENTRY Vc7VpSetOutputShaderUsage(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOR hVp, BOOL ShaderUsage)
{
    (void)hDevice;
    VC7_UMD_VP *vp = (VC7_UMD_VP *)hVp.pDrvPrivate;
    if (vp && vp->Magic == VC7_UMD_VP_MAGIC) { vp->ShaderUsage = ShaderUsage ? TRUE : FALSE; }
}

static VOID APIENTRY Vc7VpSetOutputHdrMetaData(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOR hVp,
    D3DDDI_HDR_METADATA_TYPE Type, UINT Size, CONST VOID *pMetaData)
{
    (void)hDevice; (void)hVp; (void)Type; (void)Size; (void)pMetaData;
}

static HRESULT APIENTRY Vc7VpSetOutputExtension(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOR hVp,
    CONST GUID *pGuid, UINT DataSize, void *pData)
{
    (void)hDevice; (void)hVp; (void)pGuid; (void)DataSize; (void)pData;
    return S_OK;
}

static HRESULT APIENTRY Vc7VpGetOutputExtension(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOR hVp,
    CONST GUID *pGuid, UINT DataSize, void *pData)
{
    (void)hDevice; (void)hVp; (void)pGuid; (void)DataSize; (void)pData;
    return E_NOTIMPL;
}

static VOID APIENTRY Vc7VpSetStreamFrameFormat(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOR hVp,
    UINT StreamIndex, D3D11_1DDI_VIDEO_FRAME_FORMAT Format)
{
    (void)hDevice;
    VC7_UMD_VP *vp = (VC7_UMD_VP *)hVp.pDrvPrivate;
    if (!vp || vp->Magic != VC7_UMD_VP_MAGIC || StreamIndex >= VC7_UMD_VP_MAX_STREAMS) { return; }
    vp->Streams[StreamIndex].FrameFormat = Format;
}

static VOID APIENTRY Vc7VpSetStreamColorSpace(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOR hVp,
    UINT StreamIndex, CONST D3D11_1DDI_VIDEO_PROCESSOR_COLOR_SPACE *pColorSpace)
{
    (void)hDevice;
    VC7_UMD_VP *vp = (VC7_UMD_VP *)hVp.pDrvPrivate;
    if (!vp || vp->Magic != VC7_UMD_VP_MAGIC || !pColorSpace || StreamIndex >= VC7_UMD_VP_MAX_STREAMS) { return; }
    DecodeLegacyColorSpace(pColorSpace, TRUE, &vp->Streams[StreamIndex].ColorSpace);
    vp->Streams[StreamIndex].ColorSpaceExplicit = TRUE;
}

static VOID APIENTRY Vc7VpSetStreamColorSpace1(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOR hVp,
    UINT StreamIndex, D3DDDI_COLOR_SPACE_TYPE ColorSpace)
{
    (void)hDevice;
    VC7_UMD_VP *vp = (VC7_UMD_VP *)hVp.pDrvPrivate;
    if (!vp || vp->Magic != VC7_UMD_VP_MAGIC || StreamIndex >= VC7_UMD_VP_MAX_STREAMS) { return; }
    DecodeDdiColorSpace(ColorSpace, &vp->Streams[StreamIndex].ColorSpace);
    vp->Streams[StreamIndex].ColorSpaceExplicit = TRUE;
}

static VOID APIENTRY Vc7VpSetStreamOutputRate(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOR hVp,
    UINT StreamIndex, D3D11_1DDI_VIDEO_PROCESSOR_OUTPUT_RATE Rate,
    BOOL RepeatFrame, CONST DXGI_RATIONAL *pCustomRate)
{
    (void)hDevice; (void)hVp; (void)StreamIndex; (void)Rate; (void)RepeatFrame; (void)pCustomRate;
}

static VOID APIENTRY Vc7VpSetStreamSourceRect(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOR hVp,
    UINT StreamIndex, BOOL Enable, CONST RECT *pRect)
{
    (void)hDevice;
    VC7_UMD_VP *vp = (VC7_UMD_VP *)hVp.pDrvPrivate;
    if (!vp || vp->Magic != VC7_UMD_VP_MAGIC || StreamIndex >= VC7_UMD_VP_MAX_STREAMS) { return; }
    vp->Streams[StreamIndex].SourceRectEnabled = (Enable && pRect != NULL) ? TRUE : FALSE;
    if (vp->Streams[StreamIndex].SourceRectEnabled) {
        vp->Streams[StreamIndex].SourceRect = *pRect;
    }
}

static VOID APIENTRY Vc7VpSetStreamDestRect(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOR hVp,
    UINT StreamIndex, BOOL Enable, CONST RECT *pRect)
{
    (void)hDevice;
    VC7_UMD_VP *vp = (VC7_UMD_VP *)hVp.pDrvPrivate;
    if (!vp || vp->Magic != VC7_UMD_VP_MAGIC || StreamIndex >= VC7_UMD_VP_MAX_STREAMS) { return; }
    vp->Streams[StreamIndex].DestRectEnabled = (Enable && pRect != NULL) ? TRUE : FALSE;
    if (vp->Streams[StreamIndex].DestRectEnabled) {
        vp->Streams[StreamIndex].DestRect = *pRect;
    }
}

static VOID APIENTRY Vc7VpSetStreamAlpha(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOR hVp,
    UINT StreamIndex, BOOL Enable, FLOAT Alpha)
{
    (void)hDevice;
    VC7_UMD_VP *vp = (VC7_UMD_VP *)hVp.pDrvPrivate;
    if (!vp || vp->Magic != VC7_UMD_VP_MAGIC || StreamIndex >= VC7_UMD_VP_MAX_STREAMS) { return; }
    vp->Streams[StreamIndex].AlphaEnabled = Enable ? TRUE : FALSE;
    vp->Streams[StreamIndex].PlanarAlpha  = Enable ? Clamp01F(Alpha) : 1.0f;
}

static VOID APIENTRY Vc7VpSetStreamPalette(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOR hVp,
    UINT StreamIndex, UINT EntryCount, CONST UINT *pEntries)
{
    (void)hDevice; (void)hVp; (void)StreamIndex; (void)EntryCount; (void)pEntries;
}

static VOID APIENTRY Vc7VpSetStreamPixelAspectRatio(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOR hVp,
    UINT StreamIndex, BOOL Enable, CONST DXGI_RATIONAL *pSrcPar, CONST DXGI_RATIONAL *pDstPar)
{
    (void)hDevice; (void)hVp; (void)StreamIndex; (void)Enable; (void)pSrcPar; (void)pDstPar;
}

static VOID APIENTRY Vc7VpSetStreamLumaKey(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOR hVp,
    UINT StreamIndex, BOOL Enable, FLOAT Lower, FLOAT Upper)
{
    (void)hDevice; (void)hVp; (void)StreamIndex; (void)Enable; (void)Lower; (void)Upper;
}

static VOID APIENTRY Vc7VpSetStreamStereoFormat(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOR hVp,
    UINT StreamIndex, BOOL Enable, D3D11_1DDI_VIDEO_PROCESSOR_STEREO_FORMAT Format,
    BOOL LeftViewFrame0, BOOL BaseViewFrame0,
    D3D11_1DDI_VIDEO_PROCESSOR_STEREO_FLIP_MODE FlipMode, int MonoOffset)
{
    (void)hDevice; (void)hVp; (void)StreamIndex; (void)Enable; (void)Format;
    (void)LeftViewFrame0; (void)BaseViewFrame0; (void)FlipMode; (void)MonoOffset;
}

static VOID APIENTRY Vc7VpSetStreamAutoProcessingMode(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOR hVp, UINT StreamIndex, BOOL Enable)
{
    (void)hDevice; (void)hVp; (void)StreamIndex; (void)Enable;
}

static VOID APIENTRY Vc7VpSetStreamFilter(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOR hVp,
    UINT StreamIndex, D3D11_1DDI_VIDEO_PROCESSOR_FILTER Filter, BOOL Enable, int Level)
{
    (void)hDevice; (void)hVp; (void)StreamIndex; (void)Filter; (void)Enable; (void)Level;
}

static VOID APIENTRY Vc7VpSetStreamRotation(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOR hVp,
    UINT StreamIndex, BOOL Enable, D3D11_1DDI_VIDEO_PROCESSOR_ROTATION Rotation)
{
    (void)hDevice;
    VC7_UMD_VP *vp = (VC7_UMD_VP *)hVp.pDrvPrivate;
    if (!vp || vp->Magic != VC7_UMD_VP_MAGIC || StreamIndex >= VC7_UMD_VP_MAX_STREAMS) { return; }
    vp->Streams[StreamIndex].RotationEnabled = Enable ? TRUE : FALSE;
    vp->Streams[StreamIndex].Rotation        = Enable ? Rotation : D3D11_1DDI_VIDEO_PROCESSOR_ROTATION_IDENTITY;
}

static VOID APIENTRY Vc7VpSetStreamMirror(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOR hVp,
    UINT StreamIndex, BOOL Enable, BOOL FlipHorizontal, BOOL FlipVertical)
{
    (void)hDevice;
    VC7_UMD_VP *vp = (VC7_UMD_VP *)hVp.pDrvPrivate;
    if (!vp || vp->Magic != VC7_UMD_VP_MAGIC || StreamIndex >= VC7_UMD_VP_MAX_STREAMS) { return; }
    vp->Streams[StreamIndex].MirrorEnabled  = Enable ? TRUE : FALSE;
    vp->Streams[StreamIndex].FlipHorizontal = (Enable && FlipHorizontal) ? TRUE : FALSE;
    vp->Streams[StreamIndex].FlipVertical   = (Enable && FlipVertical)   ? TRUE : FALSE;
}

static VOID APIENTRY Vc7VpSetStreamHdrMetaData(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOR hVp,
    UINT StreamIndex, D3DDDI_HDR_METADATA_TYPE Type, UINT Size, CONST VOID *pMetaData)
{
    (void)hDevice; (void)hVp; (void)StreamIndex; (void)Type; (void)Size; (void)pMetaData;
}

static HRESULT APIENTRY Vc7VpSetStreamExtension(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOR hVp,
    UINT StreamIndex, CONST GUID *pGuid, UINT DataSize, void *pData)
{
    (void)hDevice;
    VC7_UMD_VP *vp = (VC7_UMD_VP *)hVp.pDrvPrivate;
    if (!vp || vp->Magic != VC7_UMD_VP_MAGIC || StreamIndex >= VC7_UMD_VP_MAX_STREAMS || !pGuid) {
        return E_INVALIDARG;
    }
    if (memcmp(pGuid, &VC7_VP_STREAM_EXT_SAND128_GUID, sizeof(GUID)) == 0) {
        if (!pData || DataSize < sizeof(VC7_VP_STREAM_EXT_SAND128)) {
            return E_INVALIDARG;
        }
        memcpy(&vp->Streams[StreamIndex].SandExt, pData, sizeof(VC7_VP_STREAM_EXT_SAND128));
        return S_OK;
    }
    return S_OK;
}

static HRESULT APIENTRY Vc7VpGetStreamExtension(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOR hVp,
    UINT StreamIndex, CONST GUID *pGuid, UINT DataSize, void *pData)
{
    (void)hDevice; (void)hVp; (void)StreamIndex; (void)pGuid; (void)DataSize; (void)pData;
    return E_NOTIMPL;
}

static HRESULT APIENTRY Vc7VpGetBehaviorHints(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOR hVp,
    UINT OutputWidth, UINT OutputHeight, DXGI_FORMAT OutputFormat,
    UINT StreamCount, const D3DWDDM2_0DDI_VIDEO_PROCESSOR_STREAM_BEHAVIOR_HINT *pStreams,
    UINT *pBehaviorHints)
{
    (void)hDevice; (void)hVp; (void)OutputWidth; (void)OutputHeight;
    (void)OutputFormat; (void)StreamCount; (void)pStreams;
    if (pBehaviorHints) { *pBehaviorHints = 0u; }
    return S_OK;
}

/* =========================================================================
 * Node 0 Hardware VideoProcessorBlt
 * ========================================================================= */

static HRESULT APIENTRY Vc7VideoProcessorBlt(
    D3D10DDI_HDEVICE hDevice,
    D3D11_1DDI_HVIDEOPROCESSOR hVp,
    D3D11_1DDI_HVIDEOPROCESSOROUTPUTVIEW hOutputView,
    UINT OutputFrame,
    UINT StreamCount,
    CONST D3D11_1DDI_VIDEO_PROCESSOR_STREAM *pStreams)
{
    (void)OutputFrame;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_VP *vp      = (VC7_UMD_VP *)hVp.pDrvPrivate;
    VC7_UMD_VPOV *vpov  = (VC7_UMD_VPOV *)hOutputView.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC || !dev->RingInitialized ||
        !vp || vp->Magic != VC7_UMD_VP_MAGIC ||
        !vpov || vpov->Magic != VC7_UMD_VPOV_MAGIC ||
        !vpov->Resource || vpov->Resource->Magic != VC7_UMD_RESOURCE_MAGIC) {
        return E_INVALIDARG;
    }
    if (StreamCount > 0u && !pStreams) {
        return E_INVALIDARG;
    }

    VC7_UMD_RESOURCE *dstRes = vpov->Resource;
    UINT32 dstMip   = (vpov->MipSlice < dstRes->MipLevels) ? vpov->MipSlice : 0u;
    UINT32 dstSlice = (vpov->FirstArraySlice < dstRes->ArraySize) ? vpov->FirstArraySlice : 0u;

    /* Flush any open 3D TBDR pass, dirty UifShadows, or pending clear on output before VP pass */
    if (dev->DirtyUifShadowHead != NULL) {
        Vc7UmdFlushDirtyUifShadows(dev);
    }
    dstRes->GpuModifiedUif = TRUE;
    if (dstRes->UifShadow || dstRes->InDirtyUifShadowList) {
        Vc7UmdDropUifShadow(dev, dstRes, FALSE);
    }
    if (vp->TargetRectEnabled) {
        Vc7UmdMaterializePendingClear(dev, dstRes);
    } else {
        dstRes->PendingColorClear = FALSE;
        Vc7UmdForgetPendingClear(dev, dstRes);
    }
    (void)Vc7UmdEndPass(dev);

    if (Vc7UmdIsPlanarYuvFormat(dstRes->DxgiFormat)) {
        /* BD-04: Zero-3D-copy SAND128/P030 deferred-detile fast path when Chrome SwapChainPresenter
         * calls 1:1 VideoProcessorBlt from a Node 1 HEVC DPB slice into a Segment-1 MPO swapchain. */
        if (StreamCount == 1u && pStreams[0].Enable && pStreams[0].hInputSurface.pDrvPrivate &&
            dstRes->SandSwapMetaPage4K != 0u && dstRes->ArraySize == 1u && dstSlice == 0u && dstMip == 0u &&
            (!vp->TargetRectEnabled ||
             (vp->TargetRect.left == 0 && vp->TargetRect.top == 0 &&
              (UINT32)vp->TargetRect.right == dstRes->Width &&
              (UINT32)vp->TargetRect.bottom == dstRes->Height))) {
            VC7_UMD_VPIV *vpiv0 = (VC7_UMD_VPIV *)pStreams[0].hInputSurface.pDrvPrivate;
            const VC7_VP_STREAM_STATE *ss0 = &vp->Streams[0];
            if (vpiv0->Magic == VC7_UMD_VPIV_MAGIC && vpiv0->Resource &&
                vpiv0->Resource->IsHevcDpb && vpiv0->Resource->TilingMode == VC7_TILING_SAND128 &&
                vpiv0->Resource->DxgiFormat == dstRes->DxgiFormat &&
                (!ss0->RotationEnabled || ss0->Rotation == D3D11_1DDI_VIDEO_PROCESSOR_ROTATION_IDENTITY) &&
                (!ss0->MirrorEnabled || (!ss0->FlipHorizontal && !ss0->FlipVertical)) &&
                (!ss0->AlphaEnabled || ss0->PlanarAlpha >= 0.999f) &&
                (!ss0->DestRectEnabled ||
                 (ss0->DestRect.left == 0 && ss0->DestRect.top == 0 &&
                  (UINT32)ss0->DestRect.right == dstRes->Width &&
                  (UINT32)ss0->DestRect.bottom == dstRes->Height)) &&
                (!ss0->SourceRectEnabled ||
                 (ss0->SourceRect.left == 0 && ss0->SourceRect.top == 0 &&
                  (UINT32)ss0->SourceRect.right == dstRes->Width &&
                  (UINT32)ss0->SourceRect.bottom == dstRes->Height))) {
                VC7_VP_CS_INFO sCs = ss0->ColorSpace;
                if (!ss0->ColorSpaceExplicit) { sCs.IsYCbCr = TRUE; sCs.IsFullRange = FALSE; sCs.Matrix = Vc7CscBt709; }
                VC7_VP_CS_INFO dCs = vp->OutputColorSpace;
                if (!vp->OutputCsExplicit) { dCs = sCs; }
                if (sCs.IsYCbCr && dCs.IsYCbCr && sCs.IsFullRange == dCs.IsFullRange && sCs.Matrix == dCs.Matrix) {
                    UINT32 sSlice0 = (vpiv0->FirstArraySlice < vpiv0->Resource->ArraySize) ? vpiv0->FirstArraySlice : 0u;
                    if (SUCCEEDED(Vc7UmdCopySandToMpoSwapchain(dev, dstRes, vpiv0->Resource, sSlice0))) {
                        return S_OK;
                    }
                }
            }
        }

        /* Zero-3D-copy Linear NV12/P010 -> Linear NV12/P010 TFU fast path (e.g. Chrome software
         * H.264 SwapChainPresenter::UploadVideoImage -> DirectComposition NV12 MPO swapchain):
         * copies Y and UV planes directly via Node 0 TFU without running two 3D TBDR passes. */
        if (StreamCount == 1u && pStreams[0].Enable && pStreams[0].hInputSurface.pDrvPrivate &&
            dstRes->IsLinear && dstRes->TilingMode == VC7_TILING_RASTER &&
            dstRes->Bo.Tier != Vc7TierCachedReadback &&
            dstRes->ArraySize == 1u && dstSlice == 0u && dstMip == 0u &&
            (!vp->TargetRectEnabled ||
             (vp->TargetRect.left == 0 && vp->TargetRect.top == 0 &&
              (UINT32)vp->TargetRect.right == dstRes->Width &&
              (UINT32)vp->TargetRect.bottom == dstRes->Height))) {
            VC7_UMD_VPIV *vpiv0 = (VC7_UMD_VPIV *)pStreams[0].hInputSurface.pDrvPrivate;
            const VC7_VP_STREAM_STATE *ss0 = &vp->Streams[0];
            VC7_UMD_RESOURCE *src0 = (vpiv0->Magic == VC7_UMD_VPIV_MAGIC) ? vpiv0->Resource : NULL;
            if (src0 && src0 != dstRes && src0->Magic == VC7_UMD_RESOURCE_MAGIC &&
                vpiv0->MipSlice == 0u &&
                !src0->IsHevcDpb && src0->IsLinear && src0->TilingMode == VC7_TILING_RASTER &&
                src0->Bo.Tier != Vc7TierCachedReadback &&
                !(src0->IsOpened && src0->SandSwapMetaPage4K != 0u) &&
                ss0->SandExt.TilingMode != VC7_TILING_SAND128 &&
                !src0->RuntimeSand128Active && !src0->LinearBoStaleFromUif &&
                src0->DxgiFormat == dstRes->DxgiFormat &&
                src0->Width == dstRes->Width && src0->Height == dstRes->Height &&
                src0->RowPitch == dstRes->RowPitch &&
                src0->Plane1PitchBytes == dstRes->Plane1PitchBytes &&
                (!ss0->RotationEnabled || ss0->Rotation == D3D11_1DDI_VIDEO_PROCESSOR_ROTATION_IDENTITY) &&
                (!ss0->MirrorEnabled || (!ss0->FlipHorizontal && !ss0->FlipVertical)) &&
                (!ss0->AlphaEnabled || ss0->PlanarAlpha >= 0.999f) &&
                (!ss0->DestRectEnabled ||
                 (ss0->DestRect.left == 0 && ss0->DestRect.top == 0 &&
                  (UINT32)ss0->DestRect.right == dstRes->Width &&
                  (UINT32)ss0->DestRect.bottom == dstRes->Height)) &&
                (!ss0->SourceRectEnabled ||
                 (ss0->SourceRect.left == 0 && ss0->SourceRect.top == 0 &&
                  (UINT32)ss0->SourceRect.right == dstRes->Width &&
                  (UINT32)ss0->SourceRect.bottom == dstRes->Height))) {
                VC7_VP_CS_INFO sCs = ss0->ColorSpace;
                if (!ss0->ColorSpaceExplicit) { sCs.IsYCbCr = TRUE; sCs.IsFullRange = FALSE; sCs.Matrix = Vc7CscBt709; }
                VC7_VP_CS_INFO dCs = vp->OutputColorSpace;
                if (!vp->OutputCsExplicit) { dCs = sCs; }
                if (sCs.IsYCbCr && dCs.IsYCbCr && sCs.IsFullRange == dCs.IsFullRange && sCs.Matrix == dCs.Matrix) {
                    UINT32 sSlice0 = (vpiv0->FirstArraySlice < src0->ArraySize) ? vpiv0->FirstArraySlice : 0u;
                    UINT64 srcBase = src0->Bo.GpuVa + (UINT64)sSlice0 * (UINT64)src0->DepthPitch;
                    UINT64 yBytes  = (UINT64)dstRes->RowPitch * (UINT64)dstRes->Height;
                    UINT64 uvBytes = (UINT64)dstRes->Plane1PitchBytes * (UINT64)((dstRes->Height + 1u) / 2u);
                    if ((yBytes & 3ull) == 0ull && (uvBytes & 3ull) == 0ull &&
                        yBytes > 0ull && uvBytes > 0ull &&
                        (yBytes <= dstRes->Plane1OffsetBytes) &&
                        ((UINT64)dstRes->Plane1OffsetBytes + uvBytes <= dstRes->Bo.SizeBytes) &&
                        (srcBase + (UINT64)src0->Plane1OffsetBytes + uvBytes <= src0->Bo.GpuVa + src0->Bo.SizeBytes)) {
                        if (src0->PendingColorClear) {
                            Vc7UmdMaterializePendingClear(dev, src0);
                        }
                        if (dstRes->RuntimeSand128Active) {
                            Vc7UmdClearSandRuntimeTag(dev, dstRes);
                        }
                        (void)Vc7UmdEnsureBoResident(dev, &src0->Bo);
                        (void)Vc7UmdEnsureBoResident(dev, &dstRes->Bo);
                        HRESULT hrTfu = AppendLinearTfuSpan(dev, dstRes->Bo.GpuVa, srcBase, yBytes);
                        if (SUCCEEDED(hrTfu)) {
                            hrTfu = AppendLinearTfuSpan(
                                dev,
                                dstRes->Bo.GpuVa + (UINT64)dstRes->Plane1OffsetBytes,
                                srcBase + (UINT64)src0->Plane1OffsetBytes,
                                uvBytes);
                        }
                        if (SUCCEEDED(hrTfu)) {
                            UINT64 pf = dev->NextFenceValue + 1ull;
                            src0->LastReadFence          = pf;
                            dstRes->LastWriteFence       = pf;
                            dstRes->LinearBoStaleFromUif = FALSE;
                            dstRes->ShadowUifDirty       = TRUE;
                            dev->DirtyFlags             |= VC7_DIRTY_SRV;
                            return S_OK;
                        }
                    }
                }
            }
        }

        if (dstRes->RuntimeSand128Active) {
            Vc7UmdClearSandRuntimeTag(dev, dstRes);
        }
        HRESULT hr = ExecuteVpPlanePass(dev, vp, dstRes, dstSlice, dstMip, 1u, StreamCount, pStreams);
        if (FAILED(hr)) { return hr; }
        return ExecuteVpPlanePass(dev, vp, dstRes, dstSlice, dstMip, 2u, StreamCount, pStreams);
    }

    return ExecuteVpPlanePass(dev, vp, dstRes, dstSlice, dstMip, 0u, StreamCount, pStreams);
}

/* =========================================================================
 * Video Views: VDOV, VPIV, VPOV
 * ========================================================================= */

static SIZE_T APIENTRY Vc7CalcPrivateVdovSize(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11_1DDIARG_CREATEVIDEODECODEROUTPUTVIEW *pCreate)
{
    (void)hDevice; (void)pCreate;
    return sizeof(VC7_UMD_VDOV);
}

static HRESULT APIENTRY Vc7CreateVdov(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11_1DDIARG_CREATEVIDEODECODEROUTPUTVIEW *pCreate,
    D3D11_1DDI_HVIDEODECODEROUTPUTVIEW hView, D3D11_1DDI_HRTVIDEODECODEROUTPUTVIEW hRTView)
{
    (void)hRTView;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_VDOV *vdov  = (VC7_UMD_VDOV *)hView.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC || !vdov || !pCreate) {
        return E_INVALIDARG;
    }
    VC7_UMD_RESOURCE *res = (VC7_UMD_RESOURCE *)pCreate->hDrvResource.pDrvPrivate;
    if (!res || res->Magic != VC7_UMD_RESOURCE_MAGIC ||
        !res->IsHevcDpb || res->HevcAllocSlot == 0u ||
        pCreate->FirstArraySlice >= res->ArraySize) {
        return E_INVALIDARG;
    }
    memset(vdov, 0, sizeof(*vdov));
    vdov->Magic           = VC7_UMD_VDOV_MAGIC;
    vdov->Resource        = res;
    vdov->DecodeProfile   = pCreate->DecodeProfile;
    vdov->MipSlice        = pCreate->MipSlice;
    vdov->FirstArraySlice = pCreate->FirstArraySlice;
    vdov->ArraySize       = (pCreate->ArraySize > 0u) ? pCreate->ArraySize : 1u;
    return S_OK;
}

static VOID APIENTRY Vc7DestroyVdov(D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEODECODEROUTPUTVIEW hView)
{
    (void)hDevice;
    VC7_UMD_VDOV *vdov = (VC7_UMD_VDOV *)hView.pDrvPrivate;
    if (vdov) { vdov->Magic = 0u; }
}

static SIZE_T APIENTRY Vc7CalcPrivateVpivSize(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11_1DDIARG_CREATEVIDEOPROCESSORINPUTVIEW *pCreate)
{
    (void)hDevice; (void)pCreate;
    return sizeof(VC7_UMD_VPIV);
}

static HRESULT APIENTRY Vc7CreateVpiv(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11_1DDIARG_CREATEVIDEOPROCESSORINPUTVIEW *pCreate,
    D3D11_1DDI_HVIDEOPROCESSORINPUTVIEW hView, D3D11_1DDI_HRTVIDEOPROCESSORINPUTVIEW hRTView)
{
    (void)hRTView;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_VPIV *vpiv  = (VC7_UMD_VPIV *)hView.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC || !vpiv || !pCreate) {
        return E_INVALIDARG;
    }
    VC7_UMD_RESOURCE *res = (VC7_UMD_RESOURCE *)pCreate->hDrvResource.pDrvPrivate;
    if (!res || res->Magic != VC7_UMD_RESOURCE_MAGIC || !IsSupportedVpFormat(res->DxgiFormat)) {
        return E_INVALIDARG;
    }
    memset(vpiv, 0, sizeof(*vpiv));
    vpiv->Magic           = VC7_UMD_VPIV_MAGIC;
    vpiv->Resource        = res;
    vpiv->FourCC          = pCreate->FourCC;
    vpiv->MipSlice        = pCreate->MipSlice;
    vpiv->FirstArraySlice = pCreate->FirstArraySlice;
    vpiv->ArraySize       = (pCreate->ArraySize > 0u) ? pCreate->ArraySize : 1u;
    return S_OK;
}

static VOID APIENTRY Vc7DestroyVpiv(D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSORINPUTVIEW hView)
{
    (void)hDevice;
    VC7_UMD_VPIV *vpiv = (VC7_UMD_VPIV *)hView.pDrvPrivate;
    if (vpiv) { vpiv->Magic = 0u; }
}

static SIZE_T APIENTRY Vc7CalcPrivateVpovSize(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11_1DDIARG_CREATEVIDEOPROCESSOROUTPUTVIEW *pCreate)
{
    (void)hDevice; (void)pCreate;
    return sizeof(VC7_UMD_VPOV);
}

static HRESULT APIENTRY Vc7CreateVpov(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11_1DDIARG_CREATEVIDEOPROCESSOROUTPUTVIEW *pCreate,
    D3D11_1DDI_HVIDEOPROCESSOROUTPUTVIEW hView, D3D11_1DDI_HRTVIDEOPROCESSOROUTPUTVIEW hRTView)
{
    (void)hRTView;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_VPOV *vpov  = (VC7_UMD_VPOV *)hView.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC || !vpov || !pCreate) {
        return E_INVALIDARG;
    }
    VC7_UMD_RESOURCE *res = (VC7_UMD_RESOURCE *)pCreate->hDrvResource.pDrvPrivate;
    if (!res || res->Magic != VC7_UMD_RESOURCE_MAGIC || !IsSupportedVpFormat(res->DxgiFormat)) {
        return E_INVALIDARG;
    }
    memset(vpov, 0, sizeof(*vpov));
    vpov->Magic           = VC7_UMD_VPOV_MAGIC;
    vpov->Resource        = res;
    vpov->MipSlice        = pCreate->MipSlice;
    vpov->FirstArraySlice = pCreate->FirstArraySlice;
    vpov->ArraySize       = (pCreate->ArraySize > 0u) ? pCreate->ArraySize : 1u;
    return S_OK;
}

static VOID APIENTRY Vc7DestroyVpov(D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSOROUTPUTVIEW hView)
{
    (void)hDevice;
    VC7_UMD_VPOV *vpov = (VC7_UMD_VPOV *)hView.pDrvPrivate;
    if (vpov) { vpov->Magic = 0u; }
}

static VOID APIENTRY Vc7VpivReadAfterWriteHazard(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HVIDEOPROCESSORINPUTVIEW hView, D3D10DDI_HRESOURCE hResource)
{
    (void)hView;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_RESOURCE *res = (VC7_UMD_RESOURCE *)hResource.pDrvPrivate;
    if (dev && dev->Magic == VC7_UMD_DEVICE_MAGIC && res && res->Magic == VC7_UMD_RESOURCE_MAGIC) {
        Vc7UmdEndPassIfReferencing(dev, res);
    }
}

/* =========================================================================
 * Content Protection, Crypto, Auth Channel, Capture & Capability Queries
 * ========================================================================= */

static VOID APIENTRY Vc7QueryVideoCapabilities(
    D3D10DDI_HDEVICE hDevice, D3DWDDM2_0DDI_VIDEO_CAPABILITY_QUERY QueryType,
    UINT DataSize, VOID *pData)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!pData || DataSize == 0u) { return; }
    switch (QueryType) {
    case D3DWDDM2_0DDI_VIDEO_CAPABILITY_QUERY_DECODER_CAPS:
        if (DataSize >= sizeof(D3DWDDM2_0DDI_VIDEO_CAPABILITY_DECODER_CAPS)) {
            Vc7UmdQueryHevcDecoderCaps(dev, (D3DWDDM2_0DDI_VIDEO_CAPABILITY_DECODER_CAPS *)pData);
        }
        break;
    case D3DWDDM2_0DDI_VIDEO_CAPABILITY_QUERY_DECODER_DOWNSAMPLING:
        if (DataSize >= sizeof(D3DWDDM2_0DDI_VIDEO_CAPABILITY_DECODER_DOWNSAMPLING)) {
            D3DWDDM2_0DDI_VIDEO_CAPABILITY_DECODER_DOWNSAMPLING *d =
                (D3DWDDM2_0DDI_VIDEO_CAPABILITY_DECODER_DOWNSAMPLING *)pData;
            d->Supported = FALSE;
            d->RealTime  = FALSE;
        }
        break;
    case D3DWDDM2_0DDI_VIDEO_CAPABILITY_QUERY_DECODER_DOWNSAMPLE_OUTPUT_FORMAT:
        if (DataSize >= sizeof(D3DWDDM2_0DDI_VIDEO_CAPABILITY_DECODER_DOWNSAMPLE_OUTPUT_FORMAT)) {
            ((D3DWDDM2_0DDI_VIDEO_CAPABILITY_DECODER_DOWNSAMPLE_OUTPUT_FORMAT *)pData)->Supported = FALSE;
        }
        break;
    default:
        memset(pData, 0, DataSize);
        break;
    }
}

static HRESULT APIENTRY Vc7GetContentProtectionCaps(
    D3D10DDI_HDEVICE hDevice, CONST GUID *pCryptoType, CONST GUID *pDecodeProfile,
    D3D11_1DDI_VIDEO_CONTENT_PROTECTION_CAPS *pCaps)
{
    (void)hDevice; (void)pCryptoType; (void)pDecodeProfile;
    if (pCaps) { memset(pCaps, 0, sizeof(*pCaps)); }
    return S_OK;
}

static HRESULT APIENTRY Vc7GetCryptoKeyExchangeType(
    D3D10DDI_HDEVICE hDevice, CONST GUID *pCryptoType, CONST GUID *pDecodeProfile,
    UINT Index, GUID *pKeyExchangeType)
{
    (void)hDevice; (void)pCryptoType; (void)pDecodeProfile; (void)Index;
    if (pKeyExchangeType) { memset(pKeyExchangeType, 0, sizeof(*pKeyExchangeType)); }
    return E_NOTIMPL;
}

static SIZE_T APIENTRY Vc7CalcPrivateCryptoSessionSize(
    D3D10DDI_HDEVICE hDevice, CONST D3D11_1DDIARG_CREATECRYPTOSESSION *pCreate)
{
    (void)hDevice; (void)pCreate; return sizeof(UINT64);
}

static HRESULT APIENTRY Vc7CreateCryptoSession(
    D3D10DDI_HDEVICE hDevice, CONST D3D11_1DDIARG_CREATECRYPTOSESSION *pCreate,
    D3D11_1DDI_HCRYPTOSESSION hCs, D3D11_1DDI_HRTCRYPTOSESSION hRTCs)
{
    (void)hDevice; (void)pCreate; (void)hCs; (void)hRTCs; return E_NOTIMPL;
}

static VOID APIENTRY Vc7DestroyCryptoSession(D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HCRYPTOSESSION hCs)
{
    (void)hDevice; (void)hCs;
}

static VOID APIENTRY Vc7GetCertificateSize(
    D3D10DDI_HDEVICE hDevice, CONST D3D11_1DDI_CERTIFICATE_INFO *pInfo, UINT *pSize)
{
    (void)hDevice; (void)pInfo;
    if (pSize) { *pSize = 0u; }
}

static VOID APIENTRY Vc7GetCertificate(
    D3D10DDI_HDEVICE hDevice, CONST D3D11_1DDI_CERTIFICATE_INFO *pInfo,
    UINT Size, _Out_writes_bytes_(Size) BYTE *pCert)
{
    (void)hDevice; (void)pInfo;
    if (pCert && Size > 0u) { memset(pCert, 0, Size); }
}

static HRESULT APIENTRY Vc7NegotiateCryptoKeyExchange11_1(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HCRYPTOSESSION hCs, UINT DataSize, BYTE *pData)
{
    (void)hDevice; (void)hCs; (void)DataSize; (void)pData; return E_NOTIMPL;
}

static HRESULT APIENTRY Vc7NegotiateCryptoKeyExchange24(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HCRYPTOSESSION hCs,
    D3DWDDM2_4DDI_CRYPTO_SESSION_KEY_EXCHANGE_FLAGS Flags, UINT DataSize, BYTE *pData)
{
    (void)hDevice; (void)hCs; (void)Flags; (void)DataSize; (void)pData; return E_NOTIMPL;
}

static VOID APIENTRY Vc7EncryptionBlt(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HCRYPTOSESSION hCs,
    D3D10DDI_HRESOURCE hSrc, D3D10DDI_HRESOURCE hDst, UINT IVSize, CONST VOID *pIV)
{
    (void)hDevice; (void)hCs; (void)hSrc; (void)hDst; (void)IVSize; (void)pIV;
}

static VOID APIENTRY Vc7DecryptionBlt(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HCRYPTOSESSION hCs,
    D3D10DDI_HRESOURCE hSrc, D3D10DDI_HRESOURCE hDst,
    CONST D3D11_1DDI_ENCRYPTED_BLOCK_INFO *pInfo, UINT KeySize, CONST VOID *pKey,
    UINT IVSize, CONST VOID *pIV)
{
    (void)hDevice; (void)hCs; (void)hSrc; (void)hDst; (void)pInfo;
    (void)KeySize; (void)pKey; (void)IVSize; (void)pIV;
}

static VOID APIENTRY Vc7StartSessionKeyRefresh(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HCRYPTOSESSION hCs, UINT RandSize, VOID *pRand)
{
    (void)hDevice; (void)hCs; (void)RandSize; (void)pRand;
}

static VOID APIENTRY Vc7FinishSessionKeyRefresh(D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HCRYPTOSESSION hCs)
{
    (void)hDevice; (void)hCs;
}

static VOID APIENTRY Vc7GetEncryptionBltKey(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HCRYPTOSESSION hCs, UINT KeySize, VOID *pKey)
{
    (void)hDevice; (void)hCs;
    if (pKey && KeySize > 0u) { memset(pKey, 0, KeySize); }
}

static SIZE_T APIENTRY Vc7CalcPrivateAuthChannelSize(
    D3D10DDI_HDEVICE hDevice, CONST D3D11_1DDIARG_CREATEAUTHENTICATEDCHANNEL *pCreate)
{
    (void)hDevice; (void)pCreate; return sizeof(UINT64);
}

static HRESULT APIENTRY Vc7CreateAuthChannel(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDIARG_CREATEAUTHENTICATEDCHANNEL *pCreate,
    D3D11_1DDI_HAUTHCHANNEL hAc, D3D11_1DDI_HRTAUTHCHANNEL hRTAc)
{
    (void)hDevice; (void)pCreate; (void)hAc; (void)hRTAc; return E_NOTIMPL;
}

static VOID APIENTRY Vc7DestroyAuthChannel(D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HAUTHCHANNEL hAc)
{
    (void)hDevice; (void)hAc;
}

static HRESULT APIENTRY Vc7NegotiateAuthKeyExchange(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HAUTHCHANNEL hAc, UINT DataSize, VOID *pData)
{
    (void)hDevice; (void)hAc; (void)DataSize; (void)pData; return E_NOTIMPL;
}

static HRESULT APIENTRY Vc7QueryAuthChannel(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HAUTHCHANNEL hAc,
    UINT InSize, CONST VOID *pIn, UINT OutSize, VOID *pOut)
{
    (void)hDevice; (void)hAc; (void)InSize; (void)pIn; (void)OutSize; (void)pOut; return E_NOTIMPL;
}

static HRESULT APIENTRY Vc7ConfigureAuthChannel(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HAUTHCHANNEL hAc,
    UINT InSize, CONST VOID *pIn, D3D11_1DDI_AUTHENTICATED_CONFIGURE_OUTPUT *pOut)
{
    (void)hDevice; (void)hAc; (void)InSize; (void)pIn; (void)pOut; return E_NOTIMPL;
}

static HRESULT APIENTRY Vc7CryptoSessionGetHandle(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HCRYPTOSESSION hCs, HANDLE *pHandle)
{
    (void)hDevice; (void)hCs;
    if (pHandle) { *pHandle = NULL; }
    return E_NOTIMPL;
}

static VOID APIENTRY Vc7GetCaptureHandle(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_GETCAPTUREHANDLEDATA *pData)
{
    (void)hDevice;
    if (pData) { pData->hAllocation = 0; pData->DataOffset = 0; pData->DataSize = 0; }
}

static HRESULT APIENTRY Vc7GetDataForNewHardwareKey(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HCRYPTOSESSION hCs,
    UINT InSize, const void *pIn, UINT64 *pOut)
{
    (void)hDevice; (void)hCs; (void)InSize; (void)pIn;
    if (pOut) { *pOut = 0ull; }
    return E_NOTIMPL;
}

static VOID APIENTRY Vc7CheckCryptoSessionStatus(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HCRYPTOSESSION hCs,
    D3DWDDM2_0DDI_CRYPTO_SESSION_STATUS *pStatus)
{
    (void)hDevice; (void)hCs;
    if (pStatus) { *pStatus = D3DWDDM2_0DDI_CRYPTO_SESSION_STATUS_OK; }
}

static VOID APIENTRY Vc7GetCryptoSessionPrivateDataSize(
    D3D10DDI_HDEVICE hDevice, CONST GUID *pCryptoType, CONST GUID *pDecodeProfile,
    CONST GUID *pKeyExchangeType, UINT *pPrivateIn, UINT *pPrivateOut)
{
    (void)hDevice; (void)pCryptoType; (void)pDecodeProfile; (void)pKeyExchangeType;
    if (pPrivateIn)  { *pPrivateIn  = 0u; }
    if (pPrivateOut) { *pPrivateOut = 0u; }
}

/* Populate common D3D11.1 base prefix across all 5 video tables */
template <typename TTable>
static void PopulateVideoFuncsBase(TTable *f)
{
    f->pfnGetVideoDecoderProfileCount                 = Vc7HevcGetVideoDecoderProfileCount;
    f->pfnGetVideoDecoderProfile                      = Vc7HevcGetVideoDecoderProfile;
    f->pfnCheckVideoDecoderFormat                     = Vc7HevcCheckVideoDecoderFormat;
    f->pfnGetVideoDecoderConfigCount                  = Vc7HevcGetVideoDecoderConfigCount;
    f->pfnGetVideoDecoderConfig                       = Vc7HevcGetVideoDecoderConfig;
    f->pfnGetVideoDecoderBufferTypeCount              = Vc7HevcGetVideoDecoderBufferTypeCount;
    f->pfnGetVideoDecoderBufferInfo                   = Vc7HevcGetVideoDecoderBufferInfo;
    f->pfnCalcPrivateVideoDecoderSize                 = Vc7HevcCalcPrivateVideoDecoderSize;
    f->pfnCreateVideoDecoder                          = Vc7HevcCreateVideoDecoder;
    f->pfnDestroyVideoDecoder                         = Vc7HevcDestroyVideoDecoder;
    f->pfnVideoDecoderExtension                       = Vc7VideoDecoderExtension;
    f->pfnVideoDecoderEndFrame                        = Vc7HevcVideoDecoderEndFrame;
    f->pfnVideoDecoderSubmitBuffers                   = Vc7HevcVideoDecoderSubmitBuffers;
    f->pfnCalcPrivateVideoProcessorEnumSize           = Vc7CalcPrivateVideoProcessorEnumSize;
    f->pfnCreateVideoProcessorEnum                    = Vc7CreateVideoProcessorEnum;
    f->pfnDestroyVideoProcessorEnum                   = Vc7DestroyVideoProcessorEnum;
    f->pfnCheckVideoProcessorFormat                   = Vc7CheckVideoProcessorFormat;
    f->pfnGetVideoProcessorCaps                       = Vc7GetVideoProcessorCaps;
    f->pfnGetVideoProcessorRateConversionCaps         = Vc7GetVideoProcessorRateConversionCaps;
    f->pfnGetVideoProcessorCustomRate                 = Vc7GetVideoProcessorCustomRate;
    f->pfnGetVideoProcessorFilterRange                = Vc7GetVideoProcessorFilterRange;
    f->pfnCalcPrivateVideoProcessorSize               = Vc7CalcPrivateVideoProcessorSize;
    f->pfnCreateVideoProcessor                        = Vc7CreateVideoProcessor;
    f->pfnDestroyVideoProcessor                       = Vc7DestroyVideoProcessor;
    f->pfnVideoProcessorSetOutputTargetRect           = Vc7VpSetOutputTargetRect;
    f->pfnVideoProcessorSetOutputBackgroundColor      = Vc7VpSetOutputBackgroundColor;
    f->pfnVideoProcessorSetOutputColorSpace           = Vc7VpSetOutputColorSpace;
    f->pfnVideoProcessorSetOutputAlphaFillMode        = Vc7VpSetOutputAlphaFillMode;
    f->pfnVideoProcessorSetOutputConstriction         = Vc7VpSetOutputConstriction;
    f->pfnVideoProcessorSetOutputStereoMode           = Vc7VpSetOutputStereoMode;
    f->pfnVideoProcessorSetOutputExtension            = Vc7VpSetOutputExtension;
    f->pfnVideoProcessorGetOutputExtension            = Vc7VpGetOutputExtension;
    f->pfnVideoProcessorSetStreamFrameFormat          = Vc7VpSetStreamFrameFormat;
    f->pfnVideoProcessorSetStreamColorSpace           = Vc7VpSetStreamColorSpace;
    f->pfnVideoProcessorSetStreamOutputRate           = Vc7VpSetStreamOutputRate;
    f->pfnVideoProcessorSetStreamSourceRect           = Vc7VpSetStreamSourceRect;
    f->pfnVideoProcessorSetStreamDestRect             = Vc7VpSetStreamDestRect;
    f->pfnVideoProcessorSetStreamAlpha                = Vc7VpSetStreamAlpha;
    f->pfnVideoProcessorSetStreamPalette              = Vc7VpSetStreamPalette;
    f->pfnVideoProcessorSetStreamPixelAspectRatio     = Vc7VpSetStreamPixelAspectRatio;
    f->pfnVideoProcessorSetStreamLumaKey              = Vc7VpSetStreamLumaKey;
    f->pfnVideoProcessorSetStreamStereoFormat         = Vc7VpSetStreamStereoFormat;
    f->pfnVideoProcessorSetStreamAutoProcessingMode   = Vc7VpSetStreamAutoProcessingMode;
    f->pfnVideoProcessorSetStreamFilter               = Vc7VpSetStreamFilter;
    f->pfnVideoProcessorSetStreamExtension            = Vc7VpSetStreamExtension;
    f->pfnVideoProcessorGetStreamExtension            = Vc7VpGetStreamExtension;
    f->pfnVideoProcessorBlt                           = Vc7VideoProcessorBlt;
    f->pfnCalcPrivateVideoDecoderOutputViewSize       = Vc7CalcPrivateVdovSize;
    f->pfnCreateVideoDecoderOutputView                = Vc7CreateVdov;
    f->pfnDestroyVideoDecoderOutputView               = Vc7DestroyVdov;
    f->pfnCalcPrivateVideoProcessorInputViewSize      = Vc7CalcPrivateVpivSize;
    f->pfnCreateVideoProcessorInputView               = Vc7CreateVpiv;
    f->pfnDestroyVideoProcessorInputView              = Vc7DestroyVpiv;
    f->pfnCalcPrivateVideoProcessorOutputViewSize     = Vc7CalcPrivateVpovSize;
    f->pfnCreateVideoProcessorOutputView              = Vc7CreateVpov;
    f->pfnDestroyVideoProcessorOutputView             = Vc7DestroyVpov;
    f->pfnVideoProcessorInputViewReadAfterWriteHazard = Vc7VpivReadAfterWriteHazard;
    f->pfnGetContentProtectionCaps                    = Vc7GetContentProtectionCaps;
    f->pfnGetCryptoKeyExchangeType                    = Vc7GetCryptoKeyExchangeType;
    f->pfnCalcPrivateCryptoSessionSize                = Vc7CalcPrivateCryptoSessionSize;
    f->pfnCreateCryptoSession                         = Vc7CreateCryptoSession;
    f->pfnDestroyCryptoSession                        = Vc7DestroyCryptoSession;
    f->pfnGetCertificateSize                          = Vc7GetCertificateSize;
    f->pfnGetCertificate                              = Vc7GetCertificate;
    f->pfnEncryptionBlt                               = Vc7EncryptionBlt;
    f->pfnDecryptionBlt                               = Vc7DecryptionBlt;
    f->pfnStartSessionKeyRefresh                      = Vc7StartSessionKeyRefresh;
    f->pfnFinishSessionKeyRefresh                     = Vc7FinishSessionKeyRefresh;
    f->pfnGetEncryptionBltKey                         = Vc7GetEncryptionBltKey;
    f->pfnCalcPrivateAuthenticatedChannelSize         = Vc7CalcPrivateAuthChannelSize;
    f->pfnCreateAuthenticatedChannel                  = Vc7CreateAuthChannel;
    f->pfnDestroyAuthenticatedChannel                 = Vc7DestroyAuthChannel;
    f->pfnNegotiateAuthenticatedChannelKeyExchange    = Vc7NegotiateAuthKeyExchange;
    f->pfnQueryAuthenticatedChannel                   = Vc7QueryAuthChannel;
    f->pfnConfigureAuthenticatedChannel               = Vc7ConfigureAuthChannel;
    f->pfnVideoDecoderGetHandle                       = Vc7VideoDecoderGetHandle;
    f->pfnCryptoSessionGetHandle                      = Vc7CryptoSessionGetHandle;
    f->pfnVideoProcessorSetStreamRotation             = Vc7VpSetStreamRotation;
    f->pfnGetCaptureHandle                            = Vc7GetCaptureHandle;
}

template <typename TTable>
static void PopulateVideoFuncs20Ext(TTable *f)
{
    f->pfnGetDataForNewHardwareKey            = Vc7GetDataForNewHardwareKey;
    f->pfnCheckCryptoSessionStatus            = Vc7CheckCryptoSessionStatus;
    f->pfnQueryVideoCapabilities              = Vc7QueryVideoCapabilities;
    f->pfnCheckVideoProcessorFormatConversion = Vc7CheckVideoProcessorFormatConversion;
    f->pfnVideoDecoderEnableDownsampling      = Vc7VideoDecoderEnableDownsampling;
    f->pfnVideoDecoderUpdateDownsampling      = Vc7VideoDecoderUpdateDownsampling;
    f->pfnVideoProcessorSetStreamMirror       = Vc7VpSetStreamMirror;
    f->pfnVideoProcessorSetOutputColorSpace1  = Vc7VpSetOutputColorSpace1;
    f->pfnVideoProcessorSetStreamColorSpace1  = Vc7VpSetStreamColorSpace1;
    f->pfnVideoProcessorSetOutputShaderUsage  = Vc7VpSetOutputShaderUsage;
    f->pfnVideoProcessorGetBehaviorHints      = Vc7VpGetBehaviorHints;
    f->pfnGetCryptoSessionPrivateDataSize     = Vc7GetCryptoSessionPrivateDataSize;
}

} /* anonymous namespace */

/* =========================================================================
 * Public Entry Points: Vc7RetrieveSubObject & Vc7UmdDetileSandToLinear
 * ========================================================================= */

extern "C" HRESULT APIENTRY Vc7RetrieveSubObject(
    D3D10DDI_HDEVICE hDevice,
    _In_ UINT32 SubDeviceID,
    _In_ SIZE_T ParamSize,
    _In_reads_bytes_opt_(ParamSize) void *pParams,
    _In_ SIZE_T OutputParamSize,
    _Out_writes_bytes_(OutputParamSize) void *pOutputParamsBuffer)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC || !pParams) {
        return E_INVALIDARG;
    }

    if (pOutputParamsBuffer && OutputParamSize > 0u) {
        memset(pOutputParamsBuffer, 0, OutputParamSize);
    }

    switch (SubDeviceID) {
    case D3D11_1DDI_VIDEO_FUNCTIONS: { /* 2 */
        if (ParamSize < sizeof(D3D11_1DDI_VIDEO_INPUT)) {
            return E_INVALIDARG;
        }
        D3D11_1DDI_VIDEO_INPUT *in = (D3D11_1DDI_VIDEO_INPUT *)pParams;
        if (!in->p11VideoDeviceFuncs) { return E_INVALIDARG; }
        D3D11_1DDI_VIDEODEVICEFUNCS *f = in->p11VideoDeviceFuncs;
        memset(f, 0, sizeof(*f));
        PopulateVideoFuncsBase(f);
        f->pfnVideoDecoderBeginFrame             = Vc7HevcVideoDecoderBeginFrame11_1;
        f->pfnNegotiateCryptoSessionKeyExchange  = Vc7NegotiateCryptoKeyExchange11_1;
        return S_OK;
    }

    case D3DWDDM2_0DDI_VIDEO_FUNCTIONS: { /* 3 */
        if (ParamSize < sizeof(D3DWDDM2_0DDI_VIDEO_INPUT)) {
            return E_INVALIDARG;
        }
        D3DWDDM2_0DDI_VIDEO_INPUT *in = (D3DWDDM2_0DDI_VIDEO_INPUT *)pParams;
        if (!in->pWDDM2_0VideoDeviceFuncs) { return E_INVALIDARG; }
        D3DWDDM2_0DDI_VIDEODEVICEFUNCS *f = in->pWDDM2_0VideoDeviceFuncs;
        memset(f, 0, sizeof(*f));
        PopulateVideoFuncsBase(f);
        f->pfnVideoDecoderBeginFrame             = Vc7HevcVideoDecoderBeginFrame11_1;
        f->pfnNegotiateCryptoSessionKeyExchange  = Vc7NegotiateCryptoKeyExchange11_1;
        PopulateVideoFuncs20Ext(f);
        f->pfnVideoDecoderSubmitBuffers1         = Vc7HevcVideoDecoderSubmitBuffers1;
        return S_OK;
    }

    case D3DWDDM2_1DDI_VIDEO_FUNCTIONS: { /* 5 */
        if (ParamSize < sizeof(D3DWDDM2_1DDI_VIDEO_INPUT)) {
            return E_INVALIDARG;
        }
        D3DWDDM2_1DDI_VIDEO_INPUT *in = (D3DWDDM2_1DDI_VIDEO_INPUT *)pParams;
        if (!in->pWDDM2_1VideoDeviceFuncs) { return E_INVALIDARG; }
        D3DWDDM2_1DDI_VIDEODEVICEFUNCS *f = in->pWDDM2_1VideoDeviceFuncs;
        memset(f, 0, sizeof(*f));
        PopulateVideoFuncsBase(f);
        f->pfnVideoDecoderBeginFrame             = Vc7HevcVideoDecoderBeginFrame11_1;
        f->pfnNegotiateCryptoSessionKeyExchange  = Vc7NegotiateCryptoKeyExchange11_1;
        PopulateVideoFuncs20Ext(f);
        f->pfnVideoDecoderSubmitBuffers1         = Vc7HevcVideoDecoderSubmitBuffers1;
        f->pfnVideoProcessorSetOutputHDRMetaData = Vc7VpSetOutputHdrMetaData;
        f->pfnVideoProcessorSetStreamHDRMetaData = Vc7VpSetStreamHdrMetaData;
        return S_OK;
    }

    case D3DWDDM2_4DDI_VIDEO_FUNCTIONS_RS4_0: { /* 6 */
        if (ParamSize < sizeof(D3DWDDM2_4DDI_VIDEO_INPUT_RS4_0)) {
            return E_INVALIDARG;
        }
        D3DWDDM2_4DDI_VIDEO_INPUT_RS4_0 *in = (D3DWDDM2_4DDI_VIDEO_INPUT_RS4_0 *)pParams;
        if (!in->pWDDM2_4VideoDeviceFuncs) { return E_INVALIDARG; }
        D3DWDDM2_4DDI_VIDEODEVICEFUNCS_RS4_0 *f = in->pWDDM2_4VideoDeviceFuncs;
        memset(f, 0, sizeof(*f));
        PopulateVideoFuncsBase(f);
        f->pfnVideoDecoderBeginFrame             = Vc7HevcVideoDecoderBeginFrame24Rs4;
        f->pfnNegotiateCryptoSessionKeyExchange  = Vc7NegotiateCryptoKeyExchange11_1;
        PopulateVideoFuncs20Ext(f);
        f->pfnVideoDecoderSubmitBuffers2         = Vc7HevcVideoDecoderSubmitBuffers2;
        f->pfnVideoProcessorSetOutputHDRMetaData = Vc7VpSetOutputHdrMetaData;
        f->pfnVideoProcessorSetStreamHDRMetaData = Vc7VpSetStreamHdrMetaData;
        return S_OK;
    }

    case D3DWDDM2_4DDI_VIDEO_FUNCTIONS: { /* 7 */
        if (ParamSize < sizeof(D3DWDDM2_4DDI_VIDEO_INPUT)) {
            return E_INVALIDARG;
        }
        D3DWDDM2_4DDI_VIDEO_INPUT *in = (D3DWDDM2_4DDI_VIDEO_INPUT *)pParams;
        if (!in->pWDDM2_4VideoDeviceFuncs) { return E_INVALIDARG; }
        D3DWDDM2_4DDI_VIDEODEVICEFUNCS *f = in->pWDDM2_4VideoDeviceFuncs;
        memset(f, 0, sizeof(*f));
        PopulateVideoFuncsBase(f);
        f->pfnVideoDecoderBeginFrame              = Vc7HevcVideoDecoderBeginFrame24;
        f->pfnNegotiateCryptoSessionKeyExchange   = Vc7NegotiateCryptoKeyExchange24;
        PopulateVideoFuncs20Ext(f);
        f->pfnVideoDecoderSubmitBuffers2          = Vc7HevcVideoDecoderSubmitBuffers2;
        f->pfnVideoProcessorSetOutputHDRMetaData  = Vc7VpSetOutputHdrMetaData;
        f->pfnVideoProcessorSetStreamHDRMetaData  = Vc7VpSetStreamHdrMetaData;
        f->pfnNegotiateCryptoSessionKeyExchangeMT = Vc7NegotiateCryptoKeyExchange24;
        return S_OK;
    }

    default:
        return E_NOINTERFACE;
    }
}

static HRESULT EmitFastSandDetilePass(
    VC7_UMD_DEVICE *Dev,
    const VC7_RT_DESC *RtY,
    const VC7_RT_DESC *RtUv,
    BOOL DstIsCached,
    VC7_UMD_RESOURCE *DstResForClamp,
    VC7_UMD_RESOURCE *SrcRes,
    UINT32 SrcSlice)
{
    if (!Dev || !RtY || !RtUv || !SrcRes || !Dev->RingInitialized) {
        return E_INVALIDARG;
    }
    BOOL isP030 = (SrcRes->DxgiFormat == DXGI_FORMAT_P010);

    (void)Vc7UmdEndPass(Dev);

    /* Pre-compile & upload both Y and UV detile programs BEFORE issuing Vc7CmdHevcDetileBind!
     * On first use in a process, GetVpProgram() allocates/uploads QPU machine code into
     * ShaderSlab via MapGpuVirtualAddressCb, which increments MmuGlobalGen and causes Node 0's
     * Vc7MmuSyncProcessToHw to re-copy leaf ShadowKva PTEs over TargetGpuVa if DetileBind was
     * already appended earlier in the command stream! */
    const VC7_RT_DESC *rts[2] = { RtY, RtUv };
    VC7_VP_SHADER_KIND kinds[2] = {
        isP030 ? Vc7VpShaderDetileSand30Y  : Vc7VpShaderDetileSand8Y,
        isP030 ? Vc7VpShaderDetileSand30Uv : Vc7VpShaderDetileSand8Uv
    };
    const VC7_PROG_CACHE_ENTRY *progs[2] = { NULL, NULL };
    for (UINT32 p = 0u; p < 2u; ++p) {
        progs[p] = GetVpProgram(Dev, kinds[p], rts[p]->Format);
        if (!progs[p] || !progs[p]->Uploaded) {
            return E_FAIL;
        }
    }

    if (SrcRes->IsHevcDpb && SrcRes->HevcAllocSlot != 0u) {
        HRESULT hrW = Vc7UmdWaitHevcFenceOnNode0(Dev, SrcRes, SrcSlice);
        if (FAILED(hrW)) return hrW;
        HRESULT hrWin = Vc7UmdEnsureHevcDetileWindow(Dev, SrcRes->SandSliceBindBytes);
        if (FAILED(hrWin)) return hrWin;
    }

    if (!Vc7UmdEnsureQtsCapacity(Dev, Vc7UmdEstimateQtsBytes(RtY->Width, RtY->Height, 1u, 1u))) {
        return E_OUTOFMEMORY;
    }

    VC7_RING_SLOT *slot = &Dev->Ring[Dev->CurRingSlot];
    if (slot->PacketCount + 5u > VC7_CMD_MAX_PACKETS) {
        HRESULT hrF = Vc7UmdFlushCommandStream(Dev, FALSE);
        if (FAILED(hrF)) return hrF;
        slot = &Dev->Ring[Dev->CurRingSlot];
    }
    if (slot->Arena.Capacity - slot->Arena.Offset < 256u * 1024u) {
        HRESULT hrG = Vc7UmdFlushAndGrowArena(Dev, 256u * 1024u);
        if (FAILED(hrG)) return hrG;
        slot = &Dev->Ring[Dev->CurRingSlot];
    }

    UINT32 srcGpuVa = 0u;
    UINT32 srcBytes = 0u;
    if (SrcRes->IsHevcDpb && SrcRes->HevcAllocSlot != 0u) {
        VC7_CMD_PACKET bp;
        memset(&bp, 0, sizeof(bp));
        bp.Opcode                            = Vc7CmdHevcDetileBind;
        bp.SizeBytes                         = sizeof(bp);
        bp.u.HevcDetileBind.TargetGpuVa      = Dev->HevcDetileWinBo.GpuVa;
        bp.u.HevcDetileBind.ByteLength       = SrcRes->SandSliceBindBytes;
        bp.u.HevcDetileBind.SourceAllocSlot  = SrcRes->HevcAllocSlot;
        bp.u.HevcDetileBind.SourceSubslice   = SrcSlice;
        bp.u.HevcDetileBind.SourceByteOffset = 0u;
        bp.u.HevcDetileBind.BindFlags        = VC7_HEVC_BIND_FLAG_READONLY;
        HRESULT hrB = Vc7UmdAppendPacket(Dev, &bp);
        if (FAILED(hrB)) return hrB;
        srcGpuVa = (UINT32)Dev->HevcDetileWinBo.GpuVa;
        srcBytes = SrcRes->SandSliceBindBytes;
    } else {
        UINT64 sliceBase = (UINT64)SrcSlice * (UINT64)SrcRes->DepthPitch;
        UINT64 remain = (sliceBase < SrcRes->Bo.SizeBytes) ? (SrcRes->Bo.SizeBytes - sliceBase) : 0ull;
        srcGpuVa = (UINT32)(SrcRes->Bo.GpuVa + sliceBase);
        srcBytes = (remain <= 0xFFFFFFFFull) ? (UINT32)remain : 0xFFFFFFFFu;
    }

    UINT32 yStride  = (SrcRes->SandCol128StrideRows > 0u) ? SrcRes->SandCol128StrideRows : SrcRes->Height;
    UINT32 uvStride = (SrcRes->SandUvCol128StrideRows > 0u)
        ? SrcRes->SandUvCol128StrideRows
        : ((SrcRes->SandCol128StrideRows > 0u) ? SrcRes->SandCol128StrideRows : ((SrcRes->Height + 1u) / 2u));
    UINT32 numCols  = isP030 ? ((SrcRes->Width + 95u) / 96u) : ((SrcRes->Width + 127u) / 128u);
    UINT32 uvBase   = (SrcRes->RuntimeSand128Active && SrcRes->RuntimeSandUvOffBytes > 0u)
        ? SrcRes->RuntimeSandUvOffBytes
        : ((SrcRes->Plane1OffsetBytes > 0u && SrcRes->TilingMode == VC7_TILING_SAND128)
               ? SrcRes->Plane1OffsetBytes
               : (numCols * yStride * 128u));

    HRESULT hr = S_OK;
    for (UINT32 p = 0u; p < 2u; ++p) {
        const VC7_PROG_CACHE_ENTRY *prog = progs[p];
        slot = &Dev->Ring[Dev->CurRingSlot];
        UINT32 vbVa = 0u, cbVa = 0u;
        VC7_VP_VERTEX *verts = (VC7_VP_VERTEX *)Vc7V3dArenaAlloc(&slot->Arena, 4u * sizeof(VC7_VP_VERTEX), 64u, &vbVa);
        VC7_VP_CB_PARAMS *cb = (VC7_VP_CB_PARAMS *)Vc7V3dArenaAlloc(&slot->Arena, sizeof(VC7_VP_CB_PARAMS), 64u, &cbVa);
        if (!verts || !cb) {
            hr = E_OUTOFMEMORY;
            break;
        }
        memset(cb, 0, sizeof(*cb));
        cb->Layout[0] = 0u;
        cb->Layout[1] = yStride;
        cb->Layout[2] = uvBase;
        cb->Layout[3] = uvStride;

        verts[0] = { -1.0f,  1.0f, 0.0f, 0.0f, 0.0f };
        verts[1] = {  1.0f,  1.0f, 0.0f, 1.0f, 0.0f };
        verts[2] = { -1.0f, -1.0f, 0.0f, 0.0f, 1.0f };
        verts[3] = {  1.0f, -1.0f, 0.0f, 1.0f, 1.0f };

        VC7_PASS_BUILDER pass;
        if (!Vc7V3dPassBeginEx(&pass, &slot->Arena, rts[p], NULL, 16384u)) {
            hr = E_FAIL;
            break;
        }

        VC7_DRAW_CALL &draw = Dev->ScratchDraw;
        Dev->ActivePass.ScratchDrawValid = FALSE;
        memset(&draw, 0, sizeof(draw));
        draw.Program                 = &prog->Graphics;
        draw.CoordCodeGpuVa          = prog->CoordCodeGpuVa;
        draw.VsCodeGpuVa             = prog->VsCodeGpuVa;
        draw.FsCodeGpuVa             = prog->FsCodeGpuVa;
        draw.Viewport                = { 0.0f, 0.0f, (FLOAT)rts[p]->Width, (FLOAT)rts[p]->Height, 0.0f, 1.0f, true };
        draw.Scissor                 = { 0u, 0u, rts[p]->Width, rts[p]->Height };
        draw.Raster.CullMode         = VC7_CULL_NONE;
        draw.Blend.Enabled           = false;
        draw.Blend.WriteMask         = 0xFu;
        draw.AttrCount               = 2u;
        draw.Attrs[0]                = { 0u, vbVa, 4u * sizeof(VC7_VP_VERTEX), 0u,  sizeof(VC7_VP_VERTEX), 0u, VC7_VFMT_R32G32B32_FLOAT };
        draw.Attrs[1]                = { 1u, vbVa, 4u * sizeof(VC7_VP_VERTEX), 12u, sizeof(VC7_VP_VERTEX), 0u, VC7_VFMT_R32G32_FLOAT };
        draw.FsBindings.UboGpuVa[0]  = cbVa;
        draw.FsBindings.UboSize[0]   = sizeof(VC7_VP_CB_PARAMS);
        draw.FsBindings.SrvSsboGpuVa[0] = srcGpuVa;
        draw.FsBindings.SrvSsboSize[0]  = srcBytes;
        draw.Topology                = VC7_PRIM_TRIANGLE_STRIP;
        draw.IndexOrVertexCount      = 4u;
        draw.InstanceCount           = 1u;

        if (!Vc7V3dPassEmitDraw(&pass, &draw)) {
            hr = E_FAIL;
            break;
        }

        VC7_CMD_PACKET pkt;
        if (!Vc7V3dPassEndEx(
                &pass,
                (UINT32)Dev->QmaBo.GpuVa, (UINT32)Dev->QmaBo.SizeBytes,
                (UINT32)Dev->QtsBo.GpuVa, (UINT32)Dev->QtsBo.SizeBytes,
                DstIsCached ? true : false,
                &pkt)) {
            hr = E_FAIL;
            break;
        }
        if (DstResForClamp) {
            Vc7UmdClampPacketTargetBytes(DstResForClamp, 0u, &pkt);
        }
        hr = Vc7UmdAppendPacket(Dev, &pkt);
        if (FAILED(hr)) {
            break;
        }
    }

    if (SrcRes->IsHevcDpb && SrcRes->HevcAllocSlot != 0u) {
        VC7_CMD_PACKET ub;
        memset(&ub, 0, sizeof(ub));
        ub.Opcode                            = Vc7CmdHevcDetileBind;
        ub.SizeBytes                         = sizeof(ub);
        ub.u.HevcDetileBind.TargetGpuVa      = Dev->HevcDetileWinBo.GpuVa;
        ub.u.HevcDetileBind.ByteLength       = SrcRes->SandSliceBindBytes;
        ub.u.HevcDetileBind.SourceAllocSlot  = SrcRes->HevcAllocSlot;
        ub.u.HevcDetileBind.SourceSubslice   = SrcSlice;
        ub.u.HevcDetileBind.SourceByteOffset = 0u;
        ub.u.HevcDetileBind.BindFlags        = VC7_HEVC_BIND_FLAG_UNBIND;
        (void)Vc7UmdAppendPacket(Dev, &ub);
    }

    if (SUCCEEDED(hr)) {
        UINT64 pf = Dev->NextFenceValue + 1ull;
        SrcRes->LastReadFence = pf;
        if (DstResForClamp) {
            DstResForClamp->LastWriteFence = pf;
            if (DstResForClamp->IsLinear) {
                DstResForClamp->ShadowUifDirty = TRUE;
                Dev->DirtyFlags               |= VC7_DIRTY_SRV;
            }
        }
    }
    return hr;
}

extern "C" HRESULT Vc7UmdDetileSandToLinear(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_RESOURCE *DstRes,
    UINT32 DstSlice,
    VC7_UMD_RESOURCE *SrcRes,
    UINT32 SrcSlice)
{
    if (!Dev || !DstRes || !SrcRes || !Dev->RingInitialized) {
        return E_INVALIDARG;
    }

    BOOL isP010 = (DstRes->DxgiFormat == DXGI_FORMAT_P010);
    UINT64 sliceBase = (UINT64)DstSlice * (UINT64)DstRes->DepthPitch;

    /* Fast Path: Private single-slice DEFAULT YUV destination with SHADER_RESOURCE (including
     * VLC's D3D11_BIND_SHADER_RESOURCE | D3D11_BIND_RENDER_TARGET intermediate quad texture and
     * mpv's hwdec_d3d11va subtexture):
     * Detile SAND128 -> ShadowUifBo ONCE directly on GPU (2 passes instead of 4, saving ~3.0 GB/s
     * at 4Kp60 10-bit!) and mark LinearBoStaleFromUif=TRUE so linear Bo is only materialized if
     * a caller ever binds DstRes as an RTV/VPOV or maps/copies it linearly. */
    const UINT kCrossProcShareMask =
        D3D10_DDI_RESOURCE_MISC_SHARED | 0x100u | 0x800u | 0x1000u | 0x2000u;
    if ((DstRes->BindFlags & D3D10_DDI_BIND_SHADER_RESOURCE) != 0u &&
        (DstRes->BindFlags & (D3D11_DDI_BIND_UNORDERED_ACCESS | D3D11_DDI_BIND_DECODER)) == 0u &&
        DstRes->Usage == D3D10_DDI_USAGE_DEFAULT &&
        (DstRes->MiscFlags & kCrossProcShareMask) == 0u && !DstRes->IsOpened &&
        DstRes->SandSwapMetaPage4K == 0u &&
        (DstRes->AllocPriv.Flags & VC7_ALLOC_FLAG_PRIMARY) == 0u &&
        DstSlice == 0u && DstRes->ArraySize == 1u) {
        if (!DstRes->ShadowUifValid) {
            VC7_PIXEL_FORMAT p0Fmt = isP010 ? VC7_FMT_R16_UNORM   : VC7_FMT_R8_UNORM;
            VC7_PIXEL_FORMAT p1Fmt = isP010 ? VC7_FMT_R16G16_UNORM : VC7_FMT_R8G8_UNORM;
            UINT32 cw = (DstRes->Width + 1u) / 2u;
            UINT32 ch = (DstRes->Height + 1u) / 2u;
            if (Vc7V3dComputeImageLayout3DMsaa(DstRes->Width, DstRes->Height, 1u, 1u, 1u, false, false, 1u,
                                               p0Fmt, true, &DstRes->ShadowUifLayout) &&
                Vc7V3dComputeImageLayout3DMsaa(cw, ch, 1u, 1u, 1u, false, false, 1u,
                                               p1Fmt, true, &DstRes->ShadowPlane1UifLayout)) {
                DstRes->ShadowPlane1OffsetBytes = (DstRes->ShadowUifLayout.TotalBytes + 4095u) & ~4095u;
                UINT64 totalShadow =
                    (((UINT64)DstRes->ShadowPlane1OffsetBytes + (UINT64)DstRes->ShadowPlane1UifLayout.TotalBytes) + 4095ull) & ~4095ull;
                if (SUCCEEDED(Vc7UmdBoCreate(Dev, totalShadow, Vc7TierWriteCombined, 0u, FALSE, FALSE,
                                             &DstRes->ShadowUifBo))) {
                    DstRes->ShadowUifValid = TRUE;
                }
            }
        }
        if (DstRes->ShadowUifValid) {
            VC7_RT_DESC uifY, uifUv;
            memset(&uifY, 0, sizeof(uifY));
            memset(&uifUv, 0, sizeof(uifUv));

            uifY.GpuVa                 = (UINT32)DstRes->ShadowUifBo.GpuVa;
            uifY.Width                 = DstRes->Width;
            uifY.Height                = DstRes->Height;
            uifY.Format                = isP010 ? VC7_FMT_R16_UNORM : VC7_FMT_R8_UNORM;
            uifY.SampleCount           = 1u;
            uifY.Tiling                = DstRes->ShadowUifLayout.Slices[0].Tiling;
            uifY.StrideBytes           = DstRes->ShadowUifLayout.Slices[0].Stride;
            uifY.PaddedHeightUifBlocks = DstRes->ShadowUifLayout.Slices[0].PaddedHeightUifBlocks;
            uifY.LoadExisting          = false;
            uifY.StoreResult           = true;

            uifUv.GpuVa                 = (UINT32)(DstRes->ShadowUifBo.GpuVa + DstRes->ShadowPlane1OffsetBytes);
            uifUv.Width                 = (DstRes->Width + 1u) / 2u;
            uifUv.Height                = (DstRes->Height + 1u) / 2u;
            uifUv.Format                = isP010 ? VC7_FMT_R16G16_UNORM : VC7_FMT_R8G8_UNORM;
            uifUv.SampleCount           = 1u;
            uifUv.Tiling                = DstRes->ShadowPlane1UifLayout.Slices[0].Tiling;
            uifUv.StrideBytes           = DstRes->ShadowPlane1UifLayout.Slices[0].Stride;
            uifUv.PaddedHeightUifBlocks = DstRes->ShadowPlane1UifLayout.Slices[0].PaddedHeightUifBlocks;
            uifUv.LoadExisting          = false;
            uifUv.StoreResult           = true;

            HRESULT hrUif = EmitFastSandDetilePass(Dev, &uifY, &uifUv, FALSE, NULL, SrcRes, SrcSlice);
            if (SUCCEEDED(hrUif)) {
                UINT64 pf = Dev->NextFenceValue + 1ull;
                DstRes->LastWriteFence        = pf;
                DstRes->LinearBoStaleFromUif  = TRUE;
                DstRes->ShadowUifDirty        = FALSE;
                DstRes->ShadowUifRefreshedSeq = pf;
                Dev->DirtyFlags              |= VC7_DIRTY_SRV;
                return S_OK;
            }
        }
    }

    VC7_RT_DESC rtY, rtUv;
    memset(&rtY, 0, sizeof(rtY));
    memset(&rtUv, 0, sizeof(rtUv));

    rtY.GpuVa        = (UINT32)(DstRes->Bo.GpuVa + sliceBase);
    rtY.Width        = DstRes->Width;
    rtY.Height       = DstRes->Height;
    rtY.Format       = isP010 ? VC7_FMT_R16_UNORM : VC7_FMT_R8_UNORM;
    rtY.SampleCount  = 1u;
    rtY.Tiling       = VC7_TILING_RASTER;
    rtY.StrideBytes  = DstRes->RowPitch;
    rtY.LoadExisting = false;
    rtY.StoreResult  = true;

    rtUv.GpuVa        = (UINT32)(DstRes->Bo.GpuVa + sliceBase + DstRes->Plane1OffsetBytes);
    rtUv.Width        = (DstRes->Width + 1u) / 2u;
    rtUv.Height       = (DstRes->Height + 1u) / 2u;
    rtUv.Format       = isP010 ? VC7_FMT_R16G16_UNORM : VC7_FMT_R8G8_UNORM;
    rtUv.SampleCount  = 1u;
    rtUv.Tiling       = VC7_TILING_RASTER;
    rtUv.StrideBytes  = DstRes->Plane1PitchBytes;
    rtUv.LoadExisting = false;
    rtUv.StoreResult  = true;

    BOOL dpcDstCached = FALSE;
    if (DstRes->Bo.Tier == Vc7TierCachedReadback) {
        if (DstRes->CpuCacheDirty) {
            if (SUCCEEDED(Vc7UmdMaintainStagingCache(Dev, DstRes))) {
                DstRes->CpuCacheDirty = FALSE;
            } else {
                dpcDstCached = TRUE;
            }
        }
    }

    HRESULT hr = EmitFastSandDetilePass(
        Dev, &rtY, &rtUv,
        dpcDstCached,
        DstRes, SrcRes, SrcSlice);
    if (SUCCEEDED(hr) && DstRes->Bo.Tier == Vc7TierCachedReadback && !dpcDstCached) {
        DstRes->GpuWroteNeedsCacheInval = TRUE;
    }
    if (SUCCEEDED(hr) && DstRes->ShadowUifValid && DstSlice == 0u && DstRes->ArraySize == 1u) {
        /* Keep active planar-SRV shadow UIF fresh directly on V3D 7.1 GPU (0 CPU copies) */
        VC7_RT_DESC uifY, uifUv;
        memset(&uifY, 0, sizeof(uifY));
        memset(&uifUv, 0, sizeof(uifUv));

        uifY.GpuVa                 = (UINT32)DstRes->ShadowUifBo.GpuVa;
        uifY.Width                 = DstRes->Width;
        uifY.Height                = DstRes->Height;
        uifY.Format                = isP010 ? VC7_FMT_R16_UNORM : VC7_FMT_R8_UNORM;
        uifY.SampleCount           = 1u;
        uifY.Tiling                = DstRes->ShadowUifLayout.Slices[0].Tiling;
        uifY.StrideBytes           = DstRes->ShadowUifLayout.Slices[0].Stride;
        uifY.PaddedHeightUifBlocks = DstRes->ShadowUifLayout.Slices[0].PaddedHeightUifBlocks;
        uifY.LoadExisting          = false;
        uifY.StoreResult           = true;

        uifUv.GpuVa                 = (UINT32)(DstRes->ShadowUifBo.GpuVa + DstRes->ShadowPlane1OffsetBytes);
        uifUv.Width                 = (DstRes->Width + 1u) / 2u;
        uifUv.Height                = (DstRes->Height + 1u) / 2u;
        uifUv.Format                = isP010 ? VC7_FMT_R16G16_UNORM : VC7_FMT_R8G8_UNORM;
        uifUv.SampleCount           = 1u;
        uifUv.Tiling                = DstRes->ShadowPlane1UifLayout.Slices[0].Tiling;
        uifUv.StrideBytes           = DstRes->ShadowPlane1UifLayout.Slices[0].Stride;
        uifUv.PaddedHeightUifBlocks = DstRes->ShadowPlane1UifLayout.Slices[0].PaddedHeightUifBlocks;
        uifUv.LoadExisting          = false;
        uifUv.StoreResult           = true;

        if (SUCCEEDED(EmitFastSandDetilePass(Dev, &uifY, &uifUv, FALSE, NULL, SrcRes, SrcSlice))) {
            DstRes->ShadowUifDirty        = FALSE;
            DstRes->ShadowUifRefreshedSeq = Dev->NextFenceValue + 1ull;
        }
    }
    return hr;
}

extern "C" HRESULT Vc7UmdDetileSandToShadowUif(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_RESOURCE *Res,
    UINT32 SliceIndex)
{
    if (!Dev || !Res || !Res->ShadowUifValid || !Dev->RingInitialized) {
        return E_INVALIDARG;
    }

    BOOL isP010 = (Res->DxgiFormat == DXGI_FORMAT_P010);

    VC7_RT_DESC rtY, rtUv;
    memset(&rtY, 0, sizeof(rtY));
    memset(&rtUv, 0, sizeof(rtUv));

    rtY.GpuVa                 = (UINT32)Res->ShadowUifBo.GpuVa;
    rtY.Width                 = Res->Width;
    rtY.Height                = Res->Height;
    rtY.Format                = isP010 ? VC7_FMT_R16_UNORM : VC7_FMT_R8_UNORM;
    rtY.SampleCount           = 1u;
    rtY.Tiling                = Res->ShadowUifLayout.Slices[0].Tiling;
    rtY.StrideBytes           = Res->ShadowUifLayout.Slices[0].Stride;
    rtY.PaddedHeightUifBlocks = Res->ShadowUifLayout.Slices[0].PaddedHeightUifBlocks;
    rtY.LoadExisting          = false;
    rtY.StoreResult           = true;

    rtUv.GpuVa                 = (UINT32)(Res->ShadowUifBo.GpuVa + Res->ShadowPlane1OffsetBytes);
    rtUv.Width                 = (Res->Width + 1u) / 2u;
    rtUv.Height                = (Res->Height + 1u) / 2u;
    rtUv.Format                = isP010 ? VC7_FMT_R16G16_UNORM : VC7_FMT_R8G8_UNORM;
    rtUv.SampleCount           = 1u;
    rtUv.Tiling                = Res->ShadowPlane1UifLayout.Slices[0].Tiling;
    rtUv.StrideBytes           = Res->ShadowPlane1UifLayout.Slices[0].Stride;
    rtUv.PaddedHeightUifBlocks = Res->ShadowPlane1UifLayout.Slices[0].PaddedHeightUifBlocks;
    rtUv.LoadExisting          = false;
    rtUv.StoreResult           = true;

    return EmitFastSandDetilePass(Dev, &rtY, &rtUv, FALSE, NULL, Res, SliceIndex);
}

static void WriteSeg1SandTagEscape(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_RESOURCE *Res,
    UINT32 MagicWord,
    UINT32 ColH,
    UINT32 UvOff,
    UINT32 UvColH)
{
    if (!Dev || !Res || !Dev->Adapter || !Dev->KTCallbacks.pfnEscapeCb || Res->SandSwapMetaPage4K == 0u) {
        return;
    }
    struct {
        UINT32 Magic;
        UINT32 Version;
        UINT32 Op;
        UINT32 Reserved;
        UINT64 MetaGpuVa;
        UINT32 TagWords[4];
    } pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.Magic       = 0x56433745u; /* VC7_ESCAPE_MAGIC */
    pkt.Version     = 1u;
    pkt.Op          = 13u;         /* Vc7EscapeQuerySeg1SandTag */
    pkt.Reserved    = 1u;          /* Write mode (verified writable PTE in KMD) */
    pkt.MetaGpuVa   = Res->Bo.GpuVa + ((UINT64)Res->SandSwapMetaPage4K << 12);
    pkt.TagWords[0] = MagicWord;
    pkt.TagWords[1] = ColH;
    pkt.TagWords[2] = UvOff;
    pkt.TagWords[3] = UvColH;

    D3DDDICB_ESCAPE esc;
    memset(&esc, 0, sizeof(esc));
    esc.hDevice               = Dev->hRTDevice.handle;
    esc.pPrivateDriverData    = &pkt;
    esc.PrivateDriverDataSize = sizeof(pkt);
    (void)Dev->KTCallbacks.pfnEscapeCb(Dev->Adapter->hRTAdapter.handle, &esc);
}

extern "C" BOOL Vc7UmdSyncSharedSandRuntimeTag(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_RESOURCE *Res)
{
    if (!Dev || !Res || !Dev->Adapter || !Dev->KTCallbacks.pfnEscapeCb || Res->SandSwapMetaPage4K == 0u) {
        return FALSE;
    }
    struct {
        UINT32 Magic;
        UINT32 Version;
        UINT32 Op;
        UINT32 Reserved;
        UINT64 MetaGpuVa;
        UINT32 TagWords[4];
    } pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.Magic     = 0x56433745u; /* VC7_ESCAPE_MAGIC */
    pkt.Version   = 1u;
    pkt.Op        = 13u;         /* Vc7EscapeQuerySeg1SandTag */
    pkt.Reserved  = 0u;          /* Read-only query */
    pkt.MetaGpuVa = Res->Bo.GpuVa + ((UINT64)Res->SandSwapMetaPage4K << 12);

    D3DDDICB_ESCAPE esc;
    memset(&esc, 0, sizeof(esc));
    esc.hDevice               = Dev->hRTDevice.handle;
    esc.pPrivateDriverData    = &pkt;
    esc.PrivateDriverDataSize = sizeof(pkt);
    if (FAILED(Dev->KTCallbacks.pfnEscapeCb(Dev->Adapter->hRTAdapter.handle, &esc))) {
        return FALSE;
    }
    if (pkt.TagWords[0] == 0x38323153u /* 'S128' LE */ && pkt.TagWords[1] >= Res->Height) {
        Res->RuntimeSand128Active  = TRUE;
        Res->SandCol128StrideRows  = pkt.TagWords[1];
        Res->RuntimeSandUvOffBytes = pkt.TagWords[2];
        Res->SandUvCol128StrideRows = pkt.TagWords[3];
        return TRUE;
    }
    Res->RuntimeSand128Active = FALSE;
    return FALSE;
}

extern "C" VOID Vc7UmdClearSandRuntimeTag(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_RESOURCE *Res)
{
    if (!Dev || !Res) {
        return;
    }
    if (Res->RuntimeSand128Active || Res->SandSwapMetaPage4K != 0u) {
        if (Res->RuntimeSand128Active && Res->SandSwapMetaPage4K != 0u) {
            WriteSeg1SandTagEscape(Dev, Res, 0u, 0u, 0u, 0u);
            if (Dev->RingInitialized) {
                VC7_CMD_PACKET fp;
                memset(&fp, 0, sizeof(fp));
                fp.Opcode             = Vc7CmdFill32;
                fp.SizeBytes          = sizeof(fp);
                fp.u.Fill32.DstGpuVa  = Res->Bo.GpuVa + ((UINT64)Res->SandSwapMetaPage4K << 12);
                fp.u.Fill32.ByteCount = 16ull;
                (void)Vc7UmdAppendPacket(Dev, &fp);
            }
        }
        Res->RuntimeSand128Active  = FALSE;
        Res->RuntimeSandUvOffBytes = 0u;
    }
}

static HRESULT AppendLinearTfuSpan(
    VC7_UMD_DEVICE *Dev,
    UINT64 DstGpuVa,
    UINT64 SrcGpuVa,
    UINT64 ByteCount)
{
    UINT64 remDwords = ByteCount / 4ull;
    UINT64 off       = 0ull;
    while (remDwords > 0ull) {
        UINT32 w = (remDwords >= 1024ull) ? 1024u : (UINT32)remDwords;
        UINT32 h = (remDwords >= 1024ull) ? (UINT32)(remDwords / 1024ull) : 1u;
        if (h > 4096u) h = 4096u;
        VC7_CMD_PACKET pkt;
        memset(&pkt, 0, sizeof(pkt));
        pkt.Opcode                  = Vc7CmdTfuBlit;
        pkt.SizeBytes               = sizeof(pkt);
        pkt.u.TfuBlit.SrcGpuVa      = SrcGpuVa + off;
        pkt.u.TfuBlit.DstGpuVa      = DstGpuVa + off;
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
    return S_OK;
}

static inline UINT32 AlignUp32(UINT32 V, UINT32 A)
{
    return (V + A - 1u) & ~(A - 1u);
}

static inline UINT64 AlignUp64(UINT64 V, UINT64 A)
{
    return (V + A - 1ull) & ~(A - 1ull);
}

extern "C" HRESULT Vc7UmdCopySandToMpoSwapchain(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_RESOURCE *DstRes,
    VC7_UMD_RESOURCE *SrcRes,
    UINT32 SrcSlice)
{
    if (!Dev || !DstRes || !SrcRes || !Dev->RingInitialized ||
        DstRes->SandSwapMetaPage4K == 0u || DstRes->ArraySize != 1u ||
        !SrcRes->IsHevcDpb || SrcRes->HevcAllocSlot == 0u ||
        SrcRes->TilingMode != VC7_TILING_SAND128 ||
        DstRes->DxgiFormat != SrcRes->DxgiFormat ||
        DstRes->Width > SrcRes->Width || DstRes->Height > SrcRes->Height) {
        return E_INVALIDARG;
    }

    BOOL isP030     = (DstRes->DxgiFormat == DXGI_FORMAT_P010);
    UINT32 dstCols  = isP030 ? ((DstRes->Width + 95u) / 96u) : ((DstRes->Width + 127u) / 128u);
    UINT32 srcCols  = isP030 ? ((SrcRes->Width + 95u) / 96u) : ((SrcRes->Width + 127u) / 128u);
    UINT32 colH     = (SrcRes->SandCol128StrideRows > 0u) ? SrcRes->SandCol128StrideRows : AlignUp32(SrcRes->Height, 64u);
    UINT32 uvColH   = (SrcRes->SandUvCol128StrideRows > 0u) ? SrcRes->SandUvCol128StrideRows : (colH / 2u);
    UINT32 srcUvOff = (SrcRes->Plane1OffsetBytes > 0u) ? SrcRes->Plane1OffsetBytes : AlignUp32(srcCols * 128u * colH, 4096u);
    UINT64 lumaBytes   = (UINT64)dstCols * 128ull * (UINT64)colH;
    UINT32 dstUvOff    = AlignUp32((UINT32)lumaBytes, 4096u);
    UINT64 chromaBytes = (UINT64)dstCols * 128ull * (UINT64)uvColH;
    UINT64 metaOff     = (UINT64)DstRes->SandSwapMetaPage4K << 12;

    if (dstCols == 0u || dstCols > srcCols ||
        ((UINT64)dstUvOff + chromaBytes) > metaOff ||
        ((UINT64)srcUvOff + chromaBytes) > (UINT64)SrcRes->SandSliceBindBytes) {
        return E_FAIL;
    }

    DstRes->PendingColorClear = FALSE;
    Vc7UmdForgetPendingClear(Dev, DstRes);
    (void)Vc7UmdEndPass(Dev);

    HRESULT hrW = Vc7UmdWaitHevcFenceOnNode0(Dev, SrcRes, SrcSlice);
    if (FAILED(hrW)) return hrW;
    HRESULT hrWin = Vc7UmdEnsureHevcDetileWindow(Dev, SrcRes->SandSliceBindBytes);
    if (FAILED(hrWin)) return hrWin;

    VC7_RING_SLOT *slot = &Dev->Ring[Dev->CurRingSlot];
    if (slot->PacketCount + 12u > VC7_CMD_MAX_PACKETS) {
        HRESULT hrF = Vc7UmdFlushCommandStream(Dev, FALSE);
        if (FAILED(hrF)) return hrF;
    }

    VC7_CMD_PACKET bp;
    memset(&bp, 0, sizeof(bp));
    bp.Opcode                            = Vc7CmdHevcDetileBind;
    bp.SizeBytes                         = sizeof(bp);
    bp.u.HevcDetileBind.TargetGpuVa      = Dev->HevcDetileWinBo.GpuVa;
    bp.u.HevcDetileBind.ByteLength       = SrcRes->SandSliceBindBytes;
    bp.u.HevcDetileBind.SourceAllocSlot  = SrcRes->HevcAllocSlot;
    bp.u.HevcDetileBind.SourceSubslice   = SrcSlice;
    bp.u.HevcDetileBind.SourceByteOffset = 0u;
    bp.u.HevcDetileBind.BindFlags        = VC7_HEVC_BIND_FLAG_READONLY;
    HRESULT hr = Vc7UmdAppendPacket(Dev, &bp);
    if (FAILED(hr)) return hr;

    hr = AppendLinearTfuSpan(Dev, DstRes->Bo.GpuVa, Dev->HevcDetileWinBo.GpuVa, lumaBytes);
    if (SUCCEEDED(hr)) {
        hr = AppendLinearTfuSpan(Dev, DstRes->Bo.GpuVa + dstUvOff, Dev->HevcDetileWinBo.GpuVa + srcUvOff, chromaBytes);
    }

    /* Update GPU-timeline runtime SAND128 tag page in lockstep with TFU copy */
    if (SUCCEEDED(hr)) {
        UINT32 tagGpuVa = 0u;
        UINT32 *tagCpu  = (UINT32 *)Vc7V3dArenaAlloc(&Dev->Ring[Dev->CurRingSlot].Arena, 64u, 64u, &tagGpuVa);
        if (tagCpu) {
            memset(tagCpu, 0, 64u);
            tagCpu[0] = 0x38323153u; /* 'S128' LE */
            tagCpu[1] = colH;
            tagCpu[2] = dstUvOff;
            tagCpu[3] = uvColH;
            MemoryBarrier();
            VC7_CMD_PACKET tp;
            memset(&tp, 0, sizeof(tp));
            tp.Opcode                  = Vc7CmdTfuBlit;
            tp.SizeBytes               = sizeof(tp);
            tp.u.TfuBlit.SrcGpuVa      = tagGpuVa;
            tp.u.TfuBlit.DstGpuVa      = DstRes->Bo.GpuVa + metaOff;
            tp.u.TfuBlit.WidthPx       = 4u;
            tp.u.TfuBlit.HeightPx      = 1u;
            tp.u.TfuBlit.SrcPitchBytes = 16u;
            tp.u.TfuBlit.DstPitchBytes = 16u;
            (void)Vc7UmdAppendPacket(Dev, &tp);
        }
    }

    VC7_CMD_PACKET ub;
    memset(&ub, 0, sizeof(ub));
    ub.Opcode                            = Vc7CmdHevcDetileBind;
    ub.SizeBytes                         = sizeof(ub);
    ub.u.HevcDetileBind.TargetGpuVa      = Dev->HevcDetileWinBo.GpuVa;
    ub.u.HevcDetileBind.ByteLength       = SrcRes->SandSliceBindBytes;
    ub.u.HevcDetileBind.SourceAllocSlot  = SrcRes->HevcAllocSlot;
    ub.u.HevcDetileBind.SourceSubslice   = SrcSlice;
    ub.u.HevcDetileBind.SourceByteOffset = 0u;
    ub.u.HevcDetileBind.BindFlags        = VC7_HEVC_BIND_FLAG_UNBIND;
    (void)Vc7UmdAppendPacket(Dev, &ub);

    if (FAILED(hr)) {
        return hr;
    }

    if (!DstRes->RuntimeSand128Active ||
        DstRes->SandCol128StrideRows != colH ||
        DstRes->RuntimeSandUvOffBytes != dstUvOff ||
        DstRes->SandUvCol128StrideRows != uvColH) {
        WriteSeg1SandTagEscape(Dev, DstRes, 0x38323153u, colH, dstUvOff, uvColH);
    }

    UINT64 pf = Dev->NextFenceValue + 1ull;
    SrcRes->LastReadFence         = pf;
    DstRes->LastWriteFence        = pf;
    DstRes->RuntimeSand128Active  = TRUE;
    DstRes->SandCol128StrideRows  = colH;
    DstRes->RuntimeSandUvOffBytes = dstUvOff;
    DstRes->SandUvCol128StrideRows = uvColH;
    DstRes->RuntimeSandWriteSeq++;
    DstRes->ShadowUifDirty        = TRUE;
    Dev->DirtyFlags              |= VC7_DIRTY_SRV;
    return S_OK;
}

extern "C" HRESULT Vc7UmdMaterializeDeferredSandLinear(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_RESOURCE *Res)
{
    if (!Dev || !Res || !Res->RuntimeSand128Active) {
        return S_OK;
    }
    UINT64 linBytes = AlignUp64(Res->SizeBytes, 4096ull);
    VC7_UMD_RESOURCE tmpLin;
    memset(&tmpLin, 0, sizeof(tmpLin));
    tmpLin.Magic             = VC7_UMD_RESOURCE_MAGIC;
    tmpLin.Dimension         = D3D10DDIRESOURCE_TEXTURE2D;
    tmpLin.DxgiFormat        = Res->DxgiFormat;
    tmpLin.InternalFormat    = Res->InternalFormat;
    tmpLin.Width             = Res->Width;
    tmpLin.Height            = Res->Height;
    tmpLin.Depth             = 1u;
    tmpLin.MipLevels         = 1u;
    tmpLin.ArraySize         = 1u;
    tmpLin.SampleCount       = 1u;
    tmpLin.IsLinear          = TRUE;
    tmpLin.TilingMode        = VC7_TILING_RASTER;
    tmpLin.RowPitch          = Res->RowPitch;
    tmpLin.Plane1OffsetBytes = Res->Plane1OffsetBytes;
    tmpLin.Plane1PitchBytes  = Res->Plane1PitchBytes;
    tmpLin.DepthPitch        = Res->DepthPitch;
    tmpLin.SizeBytes         = Res->SizeBytes;

    HRESULT hr = Vc7UmdBoCreate(Dev, linBytes, Vc7TierWriteCombined, 0u, FALSE, FALSE, &tmpLin.Bo);
    if (FAILED(hr)) {
        return hr;
    }

    VC7_RT_DESC rtY, rtUv;
    memset(&rtY, 0, sizeof(rtY));
    memset(&rtUv, 0, sizeof(rtUv));
    BOOL isP010 = (Res->DxgiFormat == DXGI_FORMAT_P010);

    rtY.GpuVa        = (UINT32)tmpLin.Bo.GpuVa;
    rtY.Width        = Res->Width;
    rtY.Height       = Res->Height;
    rtY.Format       = isP010 ? VC7_FMT_R16_UNORM : VC7_FMT_R8_UNORM;
    rtY.SampleCount  = 1u;
    rtY.Tiling       = VC7_TILING_RASTER;
    rtY.StrideBytes  = Res->RowPitch;
    rtY.LoadExisting = false;
    rtY.StoreResult  = true;

    rtUv.GpuVa        = (UINT32)(tmpLin.Bo.GpuVa + Res->Plane1OffsetBytes);
    rtUv.Width        = (Res->Width + 1u) / 2u;
    rtUv.Height       = (Res->Height + 1u) / 2u;
    rtUv.Format       = isP010 ? VC7_FMT_R16G16_UNORM : VC7_FMT_R8G8_UNORM;
    rtUv.SampleCount  = 1u;
    rtUv.Tiling       = VC7_TILING_RASTER;
    rtUv.StrideBytes  = Res->Plane1PitchBytes;
    rtUv.LoadExisting = false;
    rtUv.StoreResult  = true;

    hr = EmitFastSandDetilePass(Dev, &rtY, &rtUv, FALSE, &tmpLin, Res, 0u);
    if (SUCCEEDED(hr)) {
        Vc7UmdClearSandRuntimeTag(Dev, Res);
        hr = AppendLinearTfuSpan(Dev, Res->Bo.GpuVa, tmpLin.Bo.GpuVa, Res->SizeBytes);
        if (SUCCEEDED(hr)) {
            hr = Vc7UmdFlushCommandStream(Dev, TRUE);
        }
    }
    Vc7UmdBoDestroy(Dev, &tmpLin.Bo);
    return hr;
}

extern "C" HRESULT Vc7UmdSyncYuy2MpoScanout(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_RESOURCE *Res)
{
    if (!Dev || !Res || !Dev->RingInitialized) {
        return E_INVALIDARG;
    }
    if (Res->DxgiFormat != DXGI_FORMAT_YUY2 || Res->Plane1OffsetBytes == 0u || !Res->Yuy2ScanoutDirty) {
        return S_OK;
    }

    (void)Vc7UmdEndPass(Dev);

    UINT32 nv12Pitch = (Res->Plane1PitchBytes >= Res->Width) ? Res->Plane1PitchBytes : AlignUp32(Res->Width, 64u);
    UINT32 evenH     = AlignUp32(Res->Height, 2u);
    UINT32 yOff      = Res->Plane1OffsetBytes;
    UINT32 uvOff     = yOff + nv12Pitch * evenH;

    VC7_RT_DESC rtY, rtUv;
    memset(&rtY, 0, sizeof(rtY));
    memset(&rtUv, 0, sizeof(rtUv));

    rtY.GpuVa        = (UINT32)(Res->Bo.GpuVa + yOff);
    rtY.Width        = Res->Width;
    rtY.Height       = Res->Height;
    rtY.Format       = VC7_FMT_R8_UNORM;
    rtY.SampleCount  = 1u;
    rtY.Tiling       = VC7_TILING_RASTER;
    rtY.StrideBytes  = nv12Pitch;
    rtY.LoadExisting = false;
    rtY.StoreResult  = true;

    rtUv.GpuVa        = (UINT32)(Res->Bo.GpuVa + uvOff);
    rtUv.Width        = (Res->Width + 1u) / 2u;
    rtUv.Height       = (Res->Height + 1u) / 2u;
    rtUv.Format       = VC7_FMT_R8G8_UNORM;
    rtUv.SampleCount  = 1u;
    rtUv.Tiling       = VC7_TILING_RASTER;
    rtUv.StrideBytes  = nv12Pitch;
    rtUv.LoadExisting = false;
    rtUv.StoreResult  = true;

    const VC7_RT_DESC *rts[2] = { &rtY, &rtUv };
    VC7_VP_SHADER_KIND kinds[2] = { Vc7VpShaderUnpackYuy2Y, Vc7VpShaderUnpackYuy2Uv };
    const VC7_PROG_CACHE_ENTRY *progs[2] = { NULL, NULL };
    for (UINT32 p = 0u; p < 2u; ++p) {
        progs[p] = GetVpProgram(Dev, kinds[p], rts[p]->Format);
        if (!progs[p] || !progs[p]->Uploaded) {
            return E_FAIL;
        }
    }

    if (!Vc7UmdEnsureQtsCapacity(Dev, Vc7UmdEstimateQtsBytes(rtY.Width, rtY.Height, 1u, 1u))) {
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

    for (UINT32 p = 0u; p < 2u; ++p) {
        const VC7_PROG_CACHE_ENTRY *prog = progs[p];
        slot = &Dev->Ring[Dev->CurRingSlot];
        UINT32 vbVa = 0u, cbVa = 0u;
        VC7_VP_VERTEX *verts = (VC7_VP_VERTEX *)Vc7V3dArenaAlloc(&slot->Arena, 4u * sizeof(VC7_VP_VERTEX), 64u, &vbVa);
        VC7_VP_CB_PARAMS *cb = (VC7_VP_CB_PARAMS *)Vc7V3dArenaAlloc(&slot->Arena, sizeof(VC7_VP_CB_PARAMS), 64u, &cbVa);
        if (!verts || !cb) {
            return E_OUTOFMEMORY;
        }
        memset(cb, 0, sizeof(*cb));
        cb->Layout[0] = 0u;
        cb->Layout[1] = Res->RowPitch;
        cb->Layout[2] = Res->Height;
        cb->Layout[3] = 0u;

        verts[0] = { -1.0f,  1.0f, 0.0f, 0.0f, 0.0f };
        verts[1] = {  1.0f,  1.0f, 0.0f, 1.0f, 0.0f };
        verts[2] = { -1.0f, -1.0f, 0.0f, 0.0f, 1.0f };
        verts[3] = {  1.0f, -1.0f, 0.0f, 1.0f, 1.0f };

        VC7_PASS_BUILDER pass;
        if (!Vc7V3dPassBeginEx(&pass, &slot->Arena, rts[p], NULL, 16384u)) {
            return E_FAIL;
        }

        VC7_DRAW_CALL &draw = Dev->ScratchDraw;
        Dev->ActivePass.ScratchDrawValid = FALSE;
        memset(&draw, 0, sizeof(draw));
        draw.Program                    = &prog->Graphics;
        draw.CoordCodeGpuVa             = prog->CoordCodeGpuVa;
        draw.VsCodeGpuVa                = prog->VsCodeGpuVa;
        draw.FsCodeGpuVa                = prog->FsCodeGpuVa;
        draw.Viewport                   = { 0.0f, 0.0f, (FLOAT)rts[p]->Width, (FLOAT)rts[p]->Height, 0.0f, 1.0f, true };
        draw.Scissor                    = { 0u, 0u, rts[p]->Width, rts[p]->Height };
        draw.Raster.CullMode            = VC7_CULL_NONE;
        draw.Blend.Enabled              = false;
        draw.Blend.WriteMask            = 0xFu;
        draw.AttrCount                  = 2u;
        draw.Attrs[0]                   = { 0u, vbVa, 4u * sizeof(VC7_VP_VERTEX), 0u,  sizeof(VC7_VP_VERTEX), 0u, VC7_VFMT_R32G32B32_FLOAT };
        draw.Attrs[1]                   = { 1u, vbVa, 4u * sizeof(VC7_VP_VERTEX), 12u, sizeof(VC7_VP_VERTEX), 0u, VC7_VFMT_R32G32_FLOAT };
        draw.FsBindings.UboGpuVa[0]     = cbVa;
        draw.FsBindings.UboSize[0]      = sizeof(VC7_VP_CB_PARAMS);
        draw.FsBindings.SrvSsboGpuVa[0] = (UINT32)Res->Bo.GpuVa;
        draw.FsBindings.SrvSsboSize[0]  = (UINT32)Res->SizeBytes;
        draw.Topology                   = VC7_PRIM_TRIANGLE_STRIP;
        draw.IndexOrVertexCount         = 4u;
        draw.InstanceCount              = 1u;

        if (!Vc7V3dPassEmitDraw(&pass, &draw)) {
            return E_FAIL;
        }

        VC7_CMD_PACKET pkt;
        if (!Vc7V3dPassEndEx(
                &pass,
                (UINT32)Dev->QmaBo.GpuVa, (UINT32)Dev->QmaBo.SizeBytes,
                (UINT32)Dev->QtsBo.GpuVa, (UINT32)Dev->QtsBo.SizeBytes,
                false,
                &pkt)) {
            return E_FAIL;
        }
        pkt.u.Cl.TargetBytes = (p == 0u) ? ((UINT64)nv12Pitch * evenH) : ((UINT64)nv12Pitch * (evenH / 2u));
        HRESULT hr = Vc7UmdAppendPacket(Dev, &pkt);
        if (FAILED(hr)) {
            return hr;
        }
    }

    Res->Yuy2ScanoutDirty = FALSE;
    Res->LastWriteFence   = Dev->NextFenceValue + 1ull;
    return S_OK;
}
