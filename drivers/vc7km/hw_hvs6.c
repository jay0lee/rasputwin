/*
 * RasPutWin - BCM2712 HVS6 (SCALER6 C1 / D0) Display Compositor & MPO3 (hw_hvs6.c)
 *
 * Implements:
 *   - SCALER6 hardware initialization (25-bit C1 CFC1 & D0 PI_CMP BT.601/709/2020
 *     Limited & Full CSC tables, resident PPF filter kernels at dlist[0x000..0x033],
 *     arbiter priority)
 *   - Per-channel 16-slot display list ring (64 words/slot) with dynamic per-slot
 *     SlotCtxWordMask delta updates (eliminating POS3 / PPF / TPZ context corruption)
 *   - Deterministic DIRQL-safe dynamic 32-handle UPM + LBM SRAM allocator across
 *     both HDMI0 and HDMI1 channels (Ch0 upward, Ch1 downward, ping-pong handle banks)
 *   - Multi-format HVS6 MPO3 plane builder supporting RGBA8888/BGRA8888, NV12 linear,
 *     NV12 SAND128, P030 SAND128 (10-bit 3-in-32b), and native P010 linear with
 *     PPF/TPZ scaling, HFlip/VFlip, per-pixel premultiplied alpha, and CSC slot selection
 *   - Lock-free HIGH_LEVEL BSOD SystemDisplay handover
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 */

#include "vc7km.h"

#define CFC1_N_NL_CSC_CTRL(x)        (0xA000UL + ((x) * 0x3000UL))
#define CFC1_N_MA_CSC_COEFF(x, r, c) (0xA008UL + ((x) * 0x3000UL) + (((r) * 5UL + (c)) * 4UL))
#define CFC1_COEFF_MASK_25BIT        0x01FFFFFFUL

#define PI_CMP_CSC_RED0(x)           (0x0200UL + ((x) * 0x40UL))
#define PI_CMP_CSC_RED1(x)           (0x0204UL + ((x) * 0x40UL))
#define PI_CMP_CSC_RED_CLAMP(x)      (0x0208UL + ((x) * 0x40UL))
#define PI_CMP_CSC_CFG(x)            (0x020CUL + ((x) * 0x40UL))
#define PI_CMP_CSC_GREEN0(x)         (0x0210UL + ((x) * 0x40UL))
#define PI_CMP_CSC_GREEN1(x)         (0x0214UL + ((x) * 0x40UL))
#define PI_CMP_CSC_GREEN_CLAMP(x)    (0x0218UL + ((x) * 0x40UL))
#define PI_CMP_CSC_BLUE0(x)          (0x0220UL + ((x) * 0x40UL))
#define PI_CMP_CSC_BLUE1(x)          (0x0224UL + ((x) * 0x40UL))
#define PI_CMP_CSC_BLUE_CLAMP(x)     (0x0228UL + ((x) * 0x40UL))

/* Empirically verified 25-bit signed C1 (0x53) CFC1 YCbCr->RGB matrices (BCM2712_VIDEO_HW_SPEC.md 1.5) */
static const ULONG g_Vc7Cfc1Tables[6][3][5] = {
    /* Slot 0: BT.601 Limited */
    {
        { 0x004A8542UL, 0x00000000UL, 0x0066254AUL, 0x00000000UL, 0x01908A0DUL },
        { 0x004A8542UL, 0x01E6ED5DUL, 0x01CBF856UL, 0x00000000UL, 0x0043C9A3UL },
        { 0x004A8542UL, 0x00811A54UL, 0x00000000UL, 0x00000000UL, 0x01759502UL }
    },
    /* Slot 1: BT.709 Limited */
    {
        { 0x004A8542UL, 0x00000000UL, 0x0072BC44UL, 0x00000000UL, 0x0183F312UL },
        { 0x004A8542UL, 0x01F25A22UL, 0x01DDE4D0UL, 0x00000000UL, 0x00267064UL },
        { 0x004A8542UL, 0x00873197UL, 0x00000000UL, 0x00000000UL, 0x016F7DC0UL }
    },
    /* Slot 2: BT.2020 Limited */
    {
        { 0x004A8542UL, 0x00000000UL, 0x006B4A17UL, 0x00000000UL, 0x018B653FUL },
        { 0x004A8542UL, 0x01F402D9UL, 0x01DDE4D0UL, 0x00000000UL, 0x0024C7AEUL },
        { 0x004A8542UL, 0x008912CCUL, 0x00000000UL, 0x00000000UL, 0x016D9C8BUL }
    },
    /* Slot 3: BT.601 Full */
    {
        { 0x00400000UL, 0x00000000UL, 0x0059BA5EUL, 0x00000000UL, 0x01A645A1UL },
        { 0x00400000UL, 0x01E9F9ACUL, 0x01D24B97UL, 0x00000000UL, 0x0043BABBUL },
        { 0x00400000UL, 0x00716872UL, 0x00000000UL, 0x00000000UL, 0x018E978DUL }
    },
    /* Slot 4: BT.709 Full */
    {
        { 0x00400000UL, 0x00000000UL, 0x0064C985UL, 0x00000000UL, 0x019B367AUL },
        { 0x00400000UL, 0x01F402E1UL, 0x01E20A40UL, 0x00000000UL, 0x0029F2DEUL },
        { 0x00400000UL, 0x0076C226UL, 0x00000000UL, 0x00000000UL, 0x01893DD9UL }
    },
    /* Slot 5: BT.2020 Full */
    {
        { 0x00400000UL, 0x00000000UL, 0x005E3F14UL, 0x00000000UL, 0x01A1C0EBUL },
        { 0x00400000UL, 0x01F577F6UL, 0x01DB580FUL, 0x00000000UL, 0x002F2FFAUL },
        { 0x00400000UL, 0x007868DBUL, 0x00000000UL, 0x00000000UL, 0x01879724UL }
    }
};

/* Resident PPF filter kernel tables in HVS6 Dlist SRAM [0x000..0x033] (BCM2712_VIDEO_HW_SPEC.md 1.5) */
static const ULONG g_Vc7KernelSymCubic[11] = {
    0x07EBFC00UL, 0x07E3EDF8UL, 0x004805FDUL, 0x01DCA432UL,
    0x0355769BUL, 0x0001C6E3UL, 0x0355769BUL, 0x01DCA432UL,
    0x004805FDUL, 0x07E3EDF8UL, 0x07EBFC00UL
};

static const ULONG g_Vc7KernelMitchell[11] = {
    0x07F3FE00UL, 0x07DFEFF9UL, 0x003803FAUL, 0x01948424UL,
    0x03215689UL, 0x0001C8DCUL, 0x037190ABUL, 0x0224CA42UL,
    0x00901C01UL, 0x07EBEFF7UL, 0x07E7F9FFUL
};

static const ULONG g_Vc7KernelNearest[7] = {
    0x00040000UL, 0x00040201UL, 0x03FDFEFFUL, 0x0001FEFFUL,
    0x03FDFEFFUL, 0x00040201UL, 0x00040000UL
};

/*
 * Program D0 (0x54) PI_CMP CSC slot using clean-room ITU-R BT.601/709/2020
 * S3.13 fixed-point coefficients and 12-bit input offsets (Limited: Y=-256/0x1F00,
 * Cb/Cr=-2048/0x1800; Full: Y=0, Cb/Cr=-2048/0x1800).
 */
static VOID
Vc7HvsProgramPiCmpSlot(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ ULONG SlotIndex,
    _In_ LONGLONG Kr1e4,
    _In_ LONGLONG Kb1e4,
    _In_ BOOLEAN LimitedRange
)
{
    const LONGLONG oneS3_13 = 1LL << 13; /* 8192 */
    const LONGLONG kg1e4    = 10000LL - Kr1e4 - Kb1e4;
    LONGLONG cy, crR, cbG, crG, cbB;
    ULONG yOff, cOff;

    if (LimitedRange) {
        LONGLONG denG = 10000LL * kg1e4 * 896LL;
        LONGLONG denC = 10000LL * 896LL;
        cy   = (oneS3_13 * 1024LL + 438LL) / 876LL;
        crR  = (2LL * (10000LL - Kr1e4) * oneS3_13 * 1024LL + (denC / 2LL)) / denC;
        cbG  = -((2LL * Kb1e4 * (10000LL - Kb1e4) * oneS3_13 * 1024LL + (denG / 2LL)) / denG);
        crG  = -((2LL * Kr1e4 * (10000LL - Kr1e4) * oneS3_13 * 1024LL + (denG / 2LL)) / denG);
        cbB  = (2LL * (10000LL - Kb1e4) * oneS3_13 * 1024LL + (denC / 2LL)) / denC;
        yOff = 0x1F00UL;
        cOff = 0x1800UL;
    } else {
        LONGLONG denG = 10000LL * kg1e4;
        cy   = oneS3_13;
        crR  = (2LL * (10000LL - Kr1e4) * oneS3_13 + 5000LL) / 10000LL;
        cbG  = -((2LL * Kb1e4 * (10000LL - Kb1e4) * oneS3_13 + (denG / 2LL)) / denG);
        crG  = -((2LL * Kr1e4 * (10000LL - Kr1e4) * oneS3_13 + (denG / 2LL)) / denG);
        cbB  = (2LL * (10000LL - Kb1e4) * oneS3_13 + 5000LL) / 10000LL;
        yOff = 0x0000UL;
        cOff = 0x1800UL;
    }

    Vc7MmioWrite32(Ext, Vc7MmioHvs, PI_CMP_CSC_RED0(SlotIndex),
                   (yOff << 16) | ((ULONG)cy & 0xFFFFUL));
    Vc7MmioWrite32(Ext, Vc7MmioHvs, PI_CMP_CSC_RED1(SlotIndex),
                   ((ULONG)crR & 0xFFFFUL));
    Vc7MmioWrite32(Ext, Vc7MmioHvs, PI_CMP_CSC_RED_CLAMP(SlotIndex), 0xFFF00000UL);
    Vc7MmioWrite32(Ext, Vc7MmioHvs, PI_CMP_CSC_CFG(SlotIndex), 0x00000001UL);

    Vc7MmioWrite32(Ext, Vc7MmioHvs, PI_CMP_CSC_GREEN0(SlotIndex),
                   (cOff << 16) | ((ULONG)cy & 0xFFFFUL));
    Vc7MmioWrite32(Ext, Vc7MmioHvs, PI_CMP_CSC_GREEN1(SlotIndex),
                   (((ULONG)cbG & 0xFFFFUL) << 16) | ((ULONG)crG & 0xFFFFUL));
    Vc7MmioWrite32(Ext, Vc7MmioHvs, PI_CMP_CSC_GREEN_CLAMP(SlotIndex), 0xFFF00000UL);

    Vc7MmioWrite32(Ext, Vc7MmioHvs, PI_CMP_CSC_BLUE0(SlotIndex),
                   (cOff << 16) | ((ULONG)cy & 0xFFFFUL));
    Vc7MmioWrite32(Ext, Vc7MmioHvs, PI_CMP_CSC_BLUE1(SlotIndex),
                   (((ULONG)cbB & 0xFFFFUL) << 16));
    Vc7MmioWrite32(Ext, Vc7MmioHvs, PI_CMP_CSC_BLUE_CLAMP(SlotIndex), 0xFFF00000UL);
}

static VOID
Vc7HvsProgramCfc1Slot(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ ULONG SlotIndex
)
{
    if (SlotIndex >= 6UL) {
        return;
    }
    for (ULONG r = 0; r < 3UL; r++) {
        for (ULONG c = 0; c < 5UL; c++) {
            Vc7MmioWrite32(
                Ext,
                Vc7MmioHvs,
                CFC1_N_MA_CSC_COEFF(SlotIndex, r, c),
                g_Vc7Cfc1Tables[SlotIndex][r][c] & CFC1_COEFF_MASK_25BIT
            );
        }
    }
    Vc7MmioWrite32(Ext, Vc7MmioHvs, CFC1_N_NL_CSC_CTRL(SlotIndex), 0x00008000UL);
}

FORCEINLINE ULONG
Vc7HvsChanOffset(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ ULONG Channel,
    _In_ ULONG RegIndex /* 0=CTRL0,1=CTRL1,2=BGND,3=LPTRS,4=COB,5=STATUS,6=DL */
)
{
    static const ULONG c1Off[7] = { 0x30, 0x34, 0x38, 0x3C, 0x40, 0x44, 0x48 };
    static const ULONG d0Off[7] = { 0x100, 0x104, 0x108, 0x110, 0x114, 0x118, 0x11C };

    if (Ext->IsSteppingD0) {
        return d0Off[RegIndex] + (Channel * SCALER6D0_CH_STRIDE);
    }
    return c1Off[RegIndex] + (Channel * SCALER6_C_CH_STRIDE);
}

FORCEINLINE VOID
Vc7HvsWriteChannelBgnd(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ ULONG Channel,
    _In_ ULONG BgndLo
)
{
    ULONG bgndOff = Vc7HvsChanOffset(Ext, Channel, 2);
    Vc7MmioWrite32(Ext, Vc7MmioHvs, bgndOff, BgndLo);
    if (Ext->IsSteppingD0) {
        /* On BCM2712 D0 (SCALER6D 0x54), channel background is widened across BGND0 (+0x08) and BGND1 (+0x0C) */
        Vc7MmioWrite32(Ext, Vc7MmioHvs, bgndOff + 4UL, 0x00000000UL);
    }
}

FORCEINLINE VOID
Vc7HvsWriteDlistWord(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ ULONG WordIndex,
    _In_ ULONG Value
)
{
    Vc7MmioWrite32(Ext, Vc7MmioHvs, SCALER6_DLIST_OFFSET + (WordIndex * 4UL), Value);
}

FORCEINLINE VOID
Vc7HvsWriteDlistWordNoFence(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ ULONG WordIndex,
    _In_ ULONG Value
)
{
    Vc7MmioWrite32NoFence(Ext, Vc7MmioHvs, SCALER6_DLIST_OFFSET + (WordIndex * 4UL), Value);
}

FORCEINLINE BOOLEAN
Vc7HvsIsYuvDxgiFormat(
    _In_ ULONG DxgiFormat
)
{
    return (DxgiFormat == VC7_DXGI_FMT_NV12 || DxgiFormat == VC7_DXGI_FMT_P010) ? TRUE : FALSE;
}

FORCEINLINE BOOLEAN
Vc7HvsIsRgbDxgiFormat(
    _In_ ULONG DxgiFormat
)
{
    switch (DxgiFormat) {
    case VC7_DXGI_FMT_B8G8R8A8_UNORM:
    case VC7_DXGI_FMT_B8G8R8X8_UNORM:
    case VC7_DXGI_FMT_B8G8R8A8_UNORM_SRGB:
    case VC7_DXGI_FMT_B8G8R8X8_UNORM_SRGB:
    case VC7_DXGI_FMT_R8G8B8A8_UNORM:
    case VC7_DXGI_FMT_R8G8B8A8_UNORM_SRGB:
    case VC7_DXGI_FMT_R10G10B10A2_UNORM:
        return TRUE;
    default:
        return FALSE;
    }
}

_Use_decl_annotations_
ULONG
Vc7Hvs6ColorSpaceToCscSlot(
    D3DDDI_COLOR_SPACE_TYPE ColorSpace,
    BOOLEAN IsYuv,
    PBOOLEAN OutSupported
)
{
    BOOLEAN ok = TRUE;
    ULONG slot = 1UL; /* Default: BT.709 Limited */

    if (!IsYuv) {
        switch ((ULONG)ColorSpace) {
        case 0UL:  /* D3DDDI_COLOR_SPACE_RGB_FULL_G22_NONE_P709 */
        case 1UL:  /* D3DDDI_COLOR_SPACE_RGB_FULL_G10_NONE_P709 */
        case 2UL:  /* D3DDDI_COLOR_SPACE_RGB_STUDIO_G22_NONE_P709 */
        case 3UL:  /* D3DDDI_COLOR_SPACE_RGB_STUDIO_G22_NONE_P2020 */
        case 12UL: /* D3DDDI_COLOR_SPACE_RGB_FULL_G2084_NONE_P2020 */
        case 14UL: /* D3DDDI_COLOR_SPACE_RGB_STUDIO_G2084_NONE_P2020 */
        case 17UL: /* D3DDDI_COLOR_SPACE_RGB_FULL_G22_NONE_P2020 */
        case 20UL: /* D3DDDI_COLOR_SPACE_RGB_STUDIO_G24_NONE_P709 */
        case 21UL: /* D3DDDI_COLOR_SPACE_RGB_STUDIO_G24_NONE_P2020 */
            ok   = TRUE;
            slot = 0UL;
            break;
        default:
            ok   = FALSE;
            slot = 0UL;
            break;
        }
    } else {
        switch ((ULONG)ColorSpace) {
        case 6UL:  /* D3DDDI_COLOR_SPACE_YCBCR_STUDIO_G22_LEFT_P601 */
            slot = 0UL;
            break;
        case 8UL:  /* D3DDDI_COLOR_SPACE_YCBCR_STUDIO_G22_LEFT_P709 */
        case 22UL: /* D3DDDI_COLOR_SPACE_YCBCR_STUDIO_G24_LEFT_P709 */
            slot = 1UL;
            break;
        case 10UL: /* D3DDDI_COLOR_SPACE_YCBCR_STUDIO_G22_LEFT_P2020 */
        case 13UL: /* D3DDDI_COLOR_SPACE_YCBCR_STUDIO_G2084_LEFT_P2020 */
        case 15UL: /* D3DDDI_COLOR_SPACE_YCBCR_STUDIO_G22_TOPLEFT_P2020 */
        case 16UL: /* D3DDDI_COLOR_SPACE_YCBCR_STUDIO_G2084_TOPLEFT_P2020 */
        case 18UL: /* D3DDDI_COLOR_SPACE_YCBCR_STUDIO_GHLG_TOPLEFT_P2020 */
        case 23UL: /* D3DDDI_COLOR_SPACE_YCBCR_STUDIO_G24_LEFT_P2020 */
        case 24UL: /* D3DDDI_COLOR_SPACE_YCBCR_STUDIO_G24_TOPLEFT_P2020 */
            slot = 2UL;
            break;
        case 5UL:  /* D3DDDI_COLOR_SPACE_YCBCR_FULL_G22_NONE_P709_X601 */
        case 7UL:  /* D3DDDI_COLOR_SPACE_YCBCR_FULL_G22_LEFT_P601 */
            slot = 3UL;
            break;
        case 9UL:  /* D3DDDI_COLOR_SPACE_YCBCR_FULL_G22_LEFT_P709 */
            slot = 4UL;
            break;
        case 11UL: /* D3DDDI_COLOR_SPACE_YCBCR_FULL_G22_LEFT_P2020 */
        case 19UL: /* D3DDDI_COLOR_SPACE_YCBCR_FULL_GHLG_TOPLEFT_P2020 */
            slot = 5UL;
            break;
        default:
            ok   = FALSE;
            slot = 1UL;
            break;
        }
    }

    if (OutSupported != NULL) {
        *OutSupported = ok;
    }
    return slot;
}

typedef struct _VC7_CLIPPED_PLANE_GEOM {
    BOOLEAN Visible;
    ULONG   SrcX;
    ULONG   SrcY;
    ULONG   SrcW;
    ULONG   SrcH;
    ULONG   DstX;
    ULONG   DstY;
    ULONG   DstW;
    ULONG   DstH;
    BOOLEAN IsYuv;
    BOOLEAN IsUnity;
    BOOLEAN YUseTpz;
    BOOLEAN CUseTpz;
    ULONG   Scl0Mode;
    ULONG   Scl1Mode;
} VC7_CLIPPED_PLANE_GEOM;

/* Pure integer, DIRQL-safe plane rectangle clipping and scaler mode solver */
static BOOLEAN
Vc7HvsResolvePlaneGeometry(
    _In_ const VC7_HVS_PLANE_DESC *Plane,
    _In_ ULONG TargetW,
    _In_ ULONG TargetH,
    _Out_ VC7_CLIPPED_PLANE_GEOM *Out
)
{
    LONG dstL, dstT, dstR, dstB;
    LONG visL, visT, visR, visB;
    LONG srcL, srcT, srcR, srcB;
    LONG dstOrigW, dstOrigH, srcOrigW, srcOrigH;
    ULONG sx, sy, sw, sh, dw, dh;
    BOOLEAN isYuv;

    RtlZeroMemory(Out, sizeof(*Out));
    if (Plane == NULL || !Plane->Enabled || TargetW == 0UL || TargetH == 0UL) {
        return TRUE;
    }

    isYuv = Vc7HvsIsYuvDxgiFormat(Plane->DxgiFormat);
    if (!isYuv && !Vc7HvsIsRgbDxgiFormat(Plane->DxgiFormat)) {
        return FALSE;
    }
    if (Plane->TilingMode != VC7_TILING_RASTER &&
        !(isYuv && Plane->TilingMode == VC7_TILING_SAND128)) {
        return FALSE;
    }
    if (Plane->SurfWidth == 0UL || Plane->SurfHeight == 0UL || Plane->PitchY == 0UL) {
        return FALSE;
    }
    if (isYuv && Plane->PitchUV == 0UL) {
        return FALSE;
    }

    srcL = Plane->SrcRect.left;
    srcT = Plane->SrcRect.top;
    srcR = Plane->SrcRect.right;
    srcB = Plane->SrcRect.bottom;
    dstL = Plane->DstRect.left;
    dstT = Plane->DstRect.top;
    dstR = Plane->DstRect.right;
    dstB = Plane->DstRect.bottom;

    if (srcL < 0 || srcT < 0 || srcR <= srcL || srcB <= srcT ||
        (ULONG)srcR > Plane->SurfWidth || (ULONG)srcB > Plane->SurfHeight ||
        dstR <= dstL || dstB <= dstT) {
        return FALSE;
    }

    visL = dstL;
    visT = dstT;
    visR = dstR;
    visB = dstB;

    if (Plane->ClipRect.right > Plane->ClipRect.left &&
        Plane->ClipRect.bottom > Plane->ClipRect.top) {
        if (visL < Plane->ClipRect.left)   { visL = Plane->ClipRect.left; }
        if (visT < Plane->ClipRect.top)    { visT = Plane->ClipRect.top; }
        if (visR > Plane->ClipRect.right)  { visR = Plane->ClipRect.right; }
        if (visB > Plane->ClipRect.bottom) { visB = Plane->ClipRect.bottom; }
    }

    if (visL < 0)               { visL = 0; }
    if (visT < 0)               { visT = 0; }
    if (visR > (LONG)TargetW)   { visR = (LONG)TargetW; }
    if (visB > (LONG)TargetH)   { visB = (LONG)TargetH; }

    if (visR <= visL || visB <= visT) {
        /* Fully clipped offscreen: valid but emits 0 dlist words */
        Out->Visible = FALSE;
        return TRUE;
    }

    dstOrigW = dstR - dstL;
    dstOrigH = dstB - dstT;
    srcOrigW = srcR - srcL;
    srcOrigH = srcB - srcT;

    if (visL != dstL || visR != dstR) {
        LONGLONG newL = (LONGLONG)srcL + ((((LONGLONG)visL - (LONGLONG)dstL) * (LONGLONG)srcOrigW) / (LONGLONG)dstOrigW);
        LONGLONG newR = (LONGLONG)srcL + ((((LONGLONG)visR - (LONGLONG)dstL) * (LONGLONG)srcOrigW + (LONGLONG)dstOrigW - 1LL) / (LONGLONG)dstOrigW);
        if (newL < srcL) { newL = srcL; }
        if (newR > srcR) { newR = srcR; }
        if (newR <= newL) { newR = newL + 1LL; }
        srcL = (LONG)newL;
        srcR = (LONG)newR;
    }
    if (visT != dstT || visB != dstB) {
        LONGLONG newT = (LONGLONG)srcT + ((((LONGLONG)visT - (LONGLONG)dstT) * (LONGLONG)srcOrigH) / (LONGLONG)dstOrigH);
        LONGLONG newB = (LONGLONG)srcT + ((((LONGLONG)visB - (LONGLONG)dstT) * (LONGLONG)srcOrigH + (LONGLONG)dstOrigH - 1LL) / (LONGLONG)dstOrigH);
        if (newT < srcT) { newT = srcT; }
        if (newB > srcB) { newB = srcB; }
        if (newB <= newT) { newB = newT + 1LL; }
        srcT = (LONG)newT;
        srcB = (LONG)newB;
    }

    sx = (ULONG)srcL;
    sy = (ULONG)srcT;
    sw = (ULONG)(srcR - srcL);
    sh = (ULONG)(srcB - srcT);
    dw = (ULONG)(visR - visL);
    dh = (ULONG)(visB - visT);

    if (isYuv) {
        sx &= ~1UL;
        sy &= ~1UL;
        sw &= ~1UL;
        sh &= ~1UL;
        if (sw < 2UL || sh < 2UL || (sx + sw) > Plane->SurfWidth || (sy + sh) > Plane->SurfHeight) {
            return FALSE;
        }
        if (Plane->TilingMode == VC7_TILING_SAND128 && Plane->IsP030 && (sx % 96UL) != 0UL) {
            return FALSE;
        }
    }

    /* Validate scale ratio bounds [0.125x .. 4.0x] purely in integer math (HVS6 TPZ handles <= 8x shrink) */
    if ((ULONGLONG)dw > ((ULONGLONG)sw * 4ULL) ||
        (ULONGLONG)dh > ((ULONGLONG)sh * 4ULL) ||
        (ULONGLONG)sw > ((ULONGLONG)dw * 8ULL) ||
        (ULONGLONG)sh > ((ULONGLONG)dh * 8ULL)) {
        return FALSE;
    }

    Out->Visible = TRUE;
    Out->SrcX    = sx;
    Out->SrcY    = sy;
    Out->SrcW    = sw;
    Out->SrcH    = sh;
    Out->DstX    = (ULONG)visL;
    Out->DstY    = (ULONG)visT;
    Out->DstW    = dw;
    Out->DstH    = dh;
    Out->IsYuv   = isYuv;
    Out->IsUnity = (sw == dw && sh == dh) ? TRUE : FALSE;

    if (!Out->IsUnity) {
        ULONGLONG yScaleH = ((ULONGLONG)sw << 16) / (ULONGLONG)dw;
        ULONGLONG yScaleV = ((ULONGLONG)sh << 16) / (ULONGLONG)dh;
        Out->YUseTpz = (yScaleH > 0x18000ULL || yScaleV > 0x18000ULL) ? TRUE : FALSE;
        if (isYuv) {
            ULONGLONG cScaleH = ((ULONGLONG)(sw >> 1) << 16) / (ULONGLONG)dw;
            ULONGLONG cScaleV = ((ULONGLONG)(sh >> 1) << 16) / (ULONGLONG)dh;
            Out->CUseTpz  = (cScaleH > 0x18000ULL || cScaleV > 0x18000ULL) ? TRUE : FALSE;
            Out->Scl0Mode = Out->CUseTpz ? HVS_SCL_MODE_TPZ : HVS_SCL_MODE_PPF;
            if (Out->YUseTpz) {
                Out->Scl1Mode = HVS_SCL_MODE_TPZ;
            } else if (sh == dh) {
                Out->Scl1Mode = HVS_SCL_MODE_PPF_H;
            } else if (sw == dw) {
                Out->Scl1Mode = HVS_SCL_MODE_PPF_V;
            } else {
                Out->Scl1Mode = HVS_SCL_MODE_PPF;
            }
        } else {
            Out->CUseTpz  = FALSE;
            Out->Scl1Mode = Out->YUseTpz ? HVS_SCL_MODE_TPZ : HVS_SCL_MODE_PPF;
            Out->Scl0Mode = Out->YUseTpz ? HVS_SCL_MODE_TPZ : HVS_SCL_MODE_PPF;
        }
    } else {
        Out->YUseTpz  = FALSE;
        Out->CUseTpz  = FALSE;
        Out->Scl0Mode = HVS_SCL_MODE_PPF;
        Out->Scl1Mode = HVS_SCL_MODE_PPF;
    }

    return TRUE;
}

static ULONG
Vc7HvsComputePlaneUpmWords(
    _In_ const VC7_HVS_PLANE_DESC *Plane,
    _In_ ULONG SrcW,
    _Out_ PULONG OutYWords,
    _Out_ PULONG OutUvWords
)
{
    ULONG yRowBytes;
    ULONG uvRowBytes = 0UL;
    ULONG yWords;
    ULONG uvWords = 0UL;

    if (Plane->DxgiFormat == VC7_DXGI_FMT_NV12) {
        yRowBytes  = SrcW;
        uvRowBytes = SrcW;
    } else if (Plane->DxgiFormat == VC7_DXGI_FMT_P010) {
        if (Plane->TilingMode == VC7_TILING_SAND128 && Plane->IsP030) {
            ULONG cols = (SrcW + 95UL) / 96UL;
            yRowBytes  = cols * 128UL;
            uvRowBytes = cols * 128UL;
        } else {
            yRowBytes  = SrcW * 2UL;
            uvRowBytes = SrcW * 2UL;
        }
    } else {
        yRowBytes = SrcW * 4UL;
    }

    yWords = (yRowBytes / 128UL) + 2UL;
    if (uvRowBytes > 0UL) {
        uvWords = (uvRowBytes / 128UL) + 2UL;
    }

    *OutYWords  = yWords;
    *OutUvWords = uvWords;
    return yWords + uvWords;
}

static ULONG
Vc7HvsComputePlaneLbmWords(
    _In_ const VC7_CLIPPED_PLANE_GEOM *Geom
)
{
    ULONG baseWords;
    if (!Geom->Visible) {
        return 0UL;
    }
    if (!Geom->IsYuv && Geom->IsUnity) {
        return 0UL;
    }
    baseWords = (Geom->SrcW + 15UL) / 16UL;
    if (!Geom->IsUnity) {
        /* 4-line PPF / TPZ scaled planes reserve 2x LBM margin */
        return baseWords * 2UL;
    }
    return baseWords;
}

static ULONG
Vc7HvsComputePlaneDlistWordCount(
    _In_ const VC7_CLIPPED_PLANE_GEOM *Geom
)
{
    if (!Geom->Visible) {
        return 0UL;
    }
    if (!Geom->IsYuv) {
        if (Geom->IsUnity) {
            return 9UL;
        }
        return Geom->YUseTpz ? 16UL : 18UL;
    }
    if (Geom->IsUnity) {
        return 20UL;
    }
    if (Geom->YUseTpz && Geom->CUseTpz) {
        return 24UL;
    }
    if (Geom->YUseTpz && !Geom->CUseTpz) {
        return 26UL;
    }
    if (Geom->Scl1Mode == HVS_SCL_MODE_PPF_H) {
        return 22UL;
    }
    if (Geom->Scl1Mode == HVS_SCL_MODE_PPF_V) {
        return 23UL;
    }
    return 24UL;
}

_Use_decl_annotations_
BOOLEAN
Vc7Hvs6ValidateAndEstimatePlane(
    const VC7_HVS_PLANE_DESC *Plane,
    ULONG TargetW,
    ULONG TargetH,
    PULONG OutDlistWords,
    PULONG OutUpmHandles,
    PULONG OutUpmWords,
    PULONG OutLbmWords
)
{
    VC7_CLIPPED_PLANE_GEOM geom;
    ULONG yW = 0UL, uvW = 0UL;

    *OutDlistWords = 0UL;
    *OutUpmHandles = 0UL;
    *OutUpmWords   = 0UL;
    *OutLbmWords   = 0UL;

    if (!Vc7HvsResolvePlaneGeometry(Plane, TargetW, TargetH, &geom)) {
        return FALSE;
    }
    if (!geom.Visible) {
        return TRUE;
    }

    *OutDlistWords = Vc7HvsComputePlaneDlistWordCount(&geom);
    *OutUpmHandles = geom.IsYuv ? 2UL : 1UL;
    *OutUpmWords   = Vc7HvsComputePlaneUpmWords(Plane, geom.SrcW, &yW, &uvW);
    *OutLbmWords   = Vc7HvsComputePlaneLbmWords(&geom);
    return TRUE;
}

_Use_decl_annotations_
BOOLEAN
Vc7Hvs6CheckSingleTargetPlanes(
    const VC7_DEVICE_EXTENSION *Ext,
    ULONG TargetId,
    const VC7_HVS_PLANE_DESC *Planes,
    ULONG PlaneCount,
    PULONG OutFailingIdx,
    PULONG OutUsedHandles,
    PULONG OutUsedUpmWords,
    PULONG OutUsedLbmWords
)
{
    ULONG targetW, targetH;
    ULONG totalDlist = 1UL; /* SCALER6_CTL0_END */
    ULONG chHandles  = 1UL; /* Reserve 1 handle for 256x256 hardware cursor */
    ULONG chUpmWords = 10UL; /* Reserve 10 UPM words (256*4/128 + 2) for cursor */
    ULONG chLbmWords = 0UL;
    ULONG totalUpm   = (Ext != NULL && Ext->HvsUbmSize > 0UL) ? Ext->HvsUbmSize : HVS_UBM_WORDS_TOTAL;
    ULONG bankUpmCap = (totalUpm >= 2048UL) ? 512UL : totalUpm;
    ULONG rgbCount = 0UL, yuvCount = 0UL;

    if (OutFailingIdx != NULL) {
        *OutFailingIdx = 0UL;
    }
    *OutUsedHandles  = 0UL;
    *OutUsedUpmWords = 0UL;
    *OutUsedLbmWords = 0UL;

    if (Ext == NULL || TargetId >= VC7_MAX_DISPLAY_TARGETS ||
        Planes == NULL || PlaneCount == 0UL || PlaneCount > VC7_MPO_MAX_PLANES) {
        return FALSE;
    }

    targetW = Ext->Targets[TargetId].ActiveTiming.HActive;
    targetH = Ext->Targets[TargetId].ActiveTiming.VActive;
    if (targetW == 0UL || targetH == 0UL) {
        ULONG sid = TargetId;
        if ((Ext->Sources[0].AttachedTargetMask & (1UL << TargetId)) != 0UL) {
            sid = 0UL;
        } else if ((Ext->Sources[1].AttachedTargetMask & (1UL << TargetId)) != 0UL) {
            sid = 1UL;
        }
        targetW = (Ext->Sources[sid].Width > 0UL) ? Ext->Sources[sid].Width : 1920UL;
        targetH = (Ext->Sources[sid].Height > 0UL) ? Ext->Sources[sid].Height : 1080UL;
    }

    /* Reserve 9 dlist words for hardware cursor plane */
    totalDlist += 9UL;

    for (ULONG i = 0UL; i < PlaneCount; i++) {
        ULONG dw = 0UL, uh = 0UL, uw = 0UL, lw = 0UL;
        if (!Planes[i].Enabled) {
            continue;
        }
        if (Vc7HvsIsYuvDxgiFormat(Planes[i].DxgiFormat)) {
            yuvCount++;
            if (yuvCount > VC7_MPO_MAX_YUV_PLANES) {
                if (OutFailingIdx != NULL) { *OutFailingIdx = i; }
                return FALSE;
            }
        } else if (Vc7HvsIsRgbDxgiFormat(Planes[i].DxgiFormat)) {
            rgbCount++;
            if (rgbCount > VC7_MPO_MAX_RGB_PLANES) {
                if (OutFailingIdx != NULL) { *OutFailingIdx = i; }
                return FALSE;
            }
        } else {
            if (OutFailingIdx != NULL) { *OutFailingIdx = i; }
            return FALSE;
        }

        if (!Vc7Hvs6ValidateAndEstimatePlane(&Planes[i], targetW, targetH, &dw, &uh, &uw, &lw)) {
            if (OutFailingIdx != NULL) { *OutFailingIdx = i; }
            return FALSE;
        }
        totalDlist += dw;
        chHandles  += uh;
        chUpmWords += uw;
        chLbmWords += lw;
    }

    if (totalDlist > VC7_DLIST_SLOT_WORDS || chHandles > 8UL || chUpmWords > bankUpmCap) {
        if (OutFailingIdx != NULL) { *OutFailingIdx = PlaneCount - 1UL; }
        return FALSE;
    }

    *OutUsedHandles  = chHandles;
    *OutUsedUpmWords = chUpmWords;
    *OutUsedLbmWords = chLbmWords;
    return TRUE;
}

_Use_decl_annotations_
BOOLEAN
Vc7Hvs6CheckMpoBudget(
    const VC7_DEVICE_EXTENSION *Ext,
    ULONG TargetId,
    const VC7_HVS_PLANE_DESC *Planes,
    ULONG PlaneCount,
    PULONG OutFailingIdx
)
{
    ULONG chHandles = 0UL, chUpmWords = 0UL, chLbmWords = 0UL;
    ULONG otherHandles = 0UL, otherUpm = 0UL, otherLbm = 0UL;
    ULONG maxUpmWords, maxLbmWords;

    if (!Vc7Hvs6CheckSingleTargetPlanes(
            Ext, TargetId, Planes, PlaneCount, OutFailingIdx,
            &chHandles, &chUpmWords, &chLbmWords)) {
        return FALSE;
    }

    {
        ULONG otherT = TargetId ^ 1UL;
        if (Ext->Targets[otherT].PoweredOn) {
            otherHandles = Ext->Targets[otherT].ActiveUpmHandles;
            otherUpm     = Ext->Targets[otherT].ActiveUpmWords;
            otherLbm     = Ext->Targets[otherT].ActiveLbmWords;
        }
    }

    maxUpmWords = (Ext->TestUpmBudgetOverride > 0UL)
                      ? Ext->TestUpmBudgetOverride
                      : ((Ext->HvsUbmSize > 0UL) ? Ext->HvsUbmSize : HVS_UBM_WORDS_TOTAL);
    maxLbmWords = (Ext->TestLbmBudgetOverride > 0UL)
                      ? Ext->TestLbmBudgetOverride
                      : ((Ext->HvsLbmSize > 0UL) ? Ext->HvsLbmSize : 2048UL);

    if ((chHandles + otherHandles) > HVS_UPM_HANDLES_MAX ||
        (chUpmWords + otherUpm) > maxUpmWords ||
        (chLbmWords + otherLbm) > maxLbmWords) {
        if (OutFailingIdx != NULL) { *OutFailingIdx = PlaneCount - 1UL; }
        return FALSE;
    }

    return TRUE;
}

FORCEINLINE ULONG
Vc7HvsEncodePpf(
    _In_ ULONG SrcDim,
    _In_ ULONG DstDim,
    _In_ BOOLEAN CositedZeroPhase
)
{
    ULONG scale = (ULONG)(((ULONGLONG)SrcDim << 16) / (ULONGLONG)DstDim);
    ULONG phase = CositedZeroPhase ? 0UL : (((scale >> 11) - 0x20UL) & 0x7FUL);
    return (1UL << 30) | ((scale & 0x3FFFFFUL) << 8) | (phase & 0xFFUL);
}

FORCEINLINE VOID
Vc7HvsEncodeTpz(
    _In_ ULONG SrcDim,
    _In_ ULONG DstDim,
    _Out_ PULONG OutW0,
    _Out_ PULONG OutW1
)
{
    ULONGLONG scale = ((ULONGLONG)SrcDim << 16) / (ULONGLONG)DstDim;
    ULONGLONG recip = (scale > 0ULL) ? ((0x100000000ULL / scale) >> 16) : 0xFFFFULL;
    if (recip > 0ULL && scale > 0ULL && ((0x100000000ULL % scale) == 0ULL)) {
        recip -= 1ULL;
    }
    if (recip > 0xFFFFULL) {
        recip = 0xFFFFULL;
    }
    *OutW0 = ((ULONG)scale & 0xFFFFFFUL) << 8;
    *OutW1 = (ULONG)recip & 0xFFFFUL;
}

static ULONG
Vc7HvsBuildMpoPlaneWords(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ const VC7_HVS_PLANE_DESC *Plane,
    _In_ ULONG TargetW,
    _In_ ULONG TargetH,
    _Out_writes_(MaxWords) PULONG OutWords,
    _In_ ULONG MaxWords,
    _Out_ PULONGLONG OutPlaneCtxMask
)
{
    VC7_CLIPPED_PLANE_GEOM g;
    ULONG idx = 0UL;
    ULONGLONG ctxMask = 0ULL;
    ULONG pixFmt, orderRgba, addrMode;
    ULONG ctl0, ctl2, pos0;
    ULONGLONG yAddr, uvAddr = 0ULL;
    ULONG yPtr0, yPtr2, uvPtr0 = 0UL, uvPtr2 = 0UL;
    BOOLEAN needKern;

    *OutPlaneCtxMask = 0ULL;

    if (!Vc7HvsResolvePlaneGeometry(Plane, TargetW, TargetH, &g) || !g.Visible) {
        return 0UL;
    }
    if (Vc7HvsComputePlaneDlistWordCount(&g) > MaxWords) {
        return 0UL;
    }

    if (Plane->DxgiFormat == VC7_DXGI_FMT_NV12) {
        pixFmt    = HVS_PIXEL_FORMAT_YCBCR_YUV420_2PLANE;
        orderRgba = 0UL;
        addrMode  = (Plane->TilingMode == VC7_TILING_SAND128) ? SCALER6_CTL0_ADDR_128B : SCALER6_CTL0_ADDR_LINEAR;
    } else if (Plane->DxgiFormat == VC7_DXGI_FMT_P010) {
        orderRgba = 0UL;
        if (Plane->TilingMode == VC7_TILING_SAND128 && Plane->IsP030) {
            pixFmt   = HVS_PIXEL_FORMAT_YCBCR_10BIT;
            addrMode = SCALER6_CTL0_ADDR_128B;
        } else {
            pixFmt   = HVS_PIXEL_FORMAT_YCBCR_P010;
            addrMode = SCALER6_CTL0_ADDR_LINEAR;
        }
    } else if (Plane->DxgiFormat == VC7_DXGI_FMT_R10G10B10A2_UNORM) {
        pixFmt    = HVS_PIXEL_FORMAT_RGBA1010102;
        orderRgba = HVS_PIXEL_ORDER_ABGR; /* [9:0]=R, [19:10]=G, [29:20]=B, [31:30]=A */
        addrMode  = SCALER6_CTL0_ADDR_LINEAR;
    } else {
        pixFmt    = HVS_PIXEL_FORMAT_RGBA8888;
        orderRgba = (Plane->DxgiFormat == VC7_DXGI_FMT_R8G8B8A8_UNORM ||
                     Plane->DxgiFormat == VC7_DXGI_FMT_R8G8B8A8_UNORM_SRGB)
                        ? HVS_PIXEL_ORDER_ABGR
                        : HVS_PIXEL_ORDER_ARGB;
        addrMode  = SCALER6_CTL0_ADDR_LINEAR;
    }

    /* Word 0: CTL0 (NEXT backfilled at end) */
    ctl0 = SCALER6_CTL0_VALID |
           addrMode |
           (g.IsUnity ? SCALER6_CTL0_UNITY : 0UL) |
           SCALER6_CTL0_ORDERRGBA(orderRgba) |
           SCALER6_CTL0_SCL1_MODE(g.Scl1Mode) |
           SCALER6_CTL0_SCL0_MODE(g.Scl0Mode) |
           SCALER6_CTL0_PIXEL_FORMAT(pixFmt);

    /* Word 1: POS0 */
    pos0 = SCALER6_POS0_START_Y(g.DstY) |
           (Plane->HFlip ? SCALER6_POS0_HFLIP : 0UL) |
           SCALER6_POS0_START_X(g.DstX);

    /* Word 2: CTL2 */
    if (Ext->IsSteppingD0) {
        if (!Plane->AlphaBlend || g.IsYuv) {
            ctl0 |= SCALER6_CTL0_ALPHA_MASK_FIXED;
            ctl2  = SCALER6_CTL2_ALPHA(0xFFFUL);
        } else {
            ctl2  = SCALER6_CTL2_ALPHA_PREMULT | SCALER6_CTL2_ALPHA(0xFFFUL);
        }
    } else {
        if (Plane->AlphaBlend && !g.IsYuv) {
            ctl2 = SCALER6_CTL2_ALPHA_MODE_PIPE |
                   SCALER6_CTL2_ALPHA_PREMULT |
                   SCALER6_CTL2_ALPHA(0xFFFUL);
        } else {
            ctl2 = SCALER6_CTL2_ALPHA_MODE_FIXED |
                   SCALER6_CTL2_ALPHA(0xFFFUL);
        }
    }
    if (g.IsYuv) {
        ctl2 |= SCALER6_CTL2_CSC_ENABLE | SCALER6_CTL2_CSC_INDEX(Plane->CscSlot % 6UL);
    }

    OutWords[idx++] = ctl0;
    OutWords[idx++] = pos0;
    OutWords[idx++] = ctl2;

    /* POS1 emitted ONLY when UNITY == 0 */
    if (!g.IsUnity) {
        OutWords[idx++] = SCALER6_POS1_SCL_LINES(g.DstH - 1UL) | SCALER6_POS1_SCL_WIDTH(g.DstW - 1UL);
    }

    /* POS2 */
    OutWords[idx++] = SCALER6_POS2_SRC_LINES(g.SrcH - 1UL) | SCALER6_POS2_SRC_WIDTH(g.SrcW - 1UL);

    /* POS3 (hardware-mutated context word: must initialize bits [31:30]=0b11 per 0.3.7.0) */
    ctxMask |= (1ULL << idx);
    OutWords[idx++] = 0xC0C0C0C0UL;

    /* Compute PTR0/1/2 for Luma/RGB (and Chroma for YUV420) */
    if (addrMode == SCALER6_CTL0_ADDR_LINEAR) {
        ULONG bppY  = g.IsYuv ? ((Plane->DxgiFormat == VC7_DXGI_FMT_P010) ? 2UL : 1UL) : 4UL;
        ULONG bppUV = (Plane->DxgiFormat == VC7_DXGI_FMT_P010) ? 4UL : 2UL;
        ULONG yRow  = Plane->VFlip ? (g.SrcY + g.SrcH - 1UL) : g.SrcY;
        yAddr = Plane->PhysAddrY + ((ULONGLONG)yRow * (ULONGLONG)Plane->PitchY) + ((ULONGLONG)g.SrcX * (ULONGLONG)bppY);
        yPtr2 = SCALER6_PTR2_PITCH(Plane->PitchY);
        if (g.IsYuv) {
            ULONG uvRow = Plane->VFlip ? (((g.SrcY + g.SrcH) >> 1) - 1UL) : (g.SrcY >> 1);
            uvAddr = Plane->PhysAddrUV + ((ULONGLONG)uvRow * (ULONGLONG)Plane->PitchUV) + ((ULONGLONG)(g.SrcX >> 1) * (ULONGLONG)bppUV);
            uvPtr2 = SCALER6_PTR2_PITCH(Plane->PitchUV);
        }
    } else if (!Plane->IsP030) {
        /* NV12 SAND128 (128-byte columns, 1 byte/luma) */
        ULONG col    = g.SrcX / 128UL;
        ULONG xInCol = g.SrcX % 128UL;
        ULONG yRow   = Plane->VFlip ? (g.SrcY + g.SrcH - 1UL) : g.SrcY;
        ULONG uvRow  = Plane->VFlip ? (((g.SrcY + g.SrcH) >> 1) - 1UL) : (g.SrcY >> 1);
        ULONG fetch  = (((g.SrcX % 32UL) + g.SrcW + 31UL) / 32UL) - 1UL;
        yAddr  = Plane->PhysAddrY  + (((ULONGLONG)col * (ULONGLONG)Plane->PitchY  + (ULONGLONG)yRow)  << 7) + (ULONGLONG)xInCol;
        uvAddr = Plane->PhysAddrUV + (((ULONGLONG)col * (ULONGLONG)Plane->PitchUV + (ULONGLONG)uvRow) << 7) + (ULONGLONG)(xInCol & ~1UL);
        yPtr2  = SCALER6_PTR2_SAND(fetch, Plane->PitchY);
        uvPtr2 = SCALER6_PTR2_SAND(fetch, Plane->PitchUV);
    } else {
        /* P030 SAND128 (128-byte columns, 96 luma px / 48 UV pairs per column row) */
        ULONG col   = g.SrcX / 96UL;
        ULONG yRow  = Plane->VFlip ? (g.SrcY + g.SrcH - 1UL) : g.SrcY;
        ULONG uvRow = Plane->VFlip ? (((g.SrcY + g.SrcH) >> 1) - 1UL) : (g.SrcY >> 1);
        ULONG fetch = (((g.SrcX % 24UL) + g.SrcW + 23UL) / 24UL) - 1UL;
        yAddr  = Plane->PhysAddrY  + (((ULONGLONG)col * (ULONGLONG)Plane->PitchY  + (ULONGLONG)yRow)  << 7);
        uvAddr = Plane->PhysAddrUV + (((ULONGLONG)col * (ULONGLONG)Plane->PitchUV + (ULONGLONG)uvRow) << 7);
        yPtr2  = SCALER6_PTR2_SAND(fetch, Plane->PitchY);
        uvPtr2 = SCALER6_PTR2_SAND(fetch, Plane->PitchUV);
    }

    yPtr0 = (Plane->VFlip ? SCALER6_PTR0_VFLIP : 0UL) |
            SCALER6_PTR0_UPM_BASE(Plane->UpmBaseY) |
            SCALER6_PTR0_UPM_HANDLE(Plane->UpmHandleY) |
            SCALER6_PTR0_UPM_BUFF_2LINES |
            SCALER6_PTR0_UPPER_ADDR(yAddr);

    OutWords[idx++] = yPtr0;
    OutWords[idx++] = (ULONG)(yAddr & 0xFFFFFFFFULL);
    OutWords[idx++] = yPtr2;

    if (g.IsYuv) {
        uvPtr0 = (Plane->VFlip ? SCALER6_PTR0_VFLIP : 0UL) |
                 SCALER6_PTR0_UPM_BASE(Plane->UpmBaseUV) |
                 SCALER6_PTR0_UPM_HANDLE(Plane->UpmHandleUV) |
                 SCALER6_PTR0_UPM_BUFF_2LINES |
                 SCALER6_PTR0_UPPER_ADDR(uvAddr);
        OutWords[idx++] = uvPtr0;
        OutWords[idx++] = (ULONG)(uvAddr & 0xFFFFFFFFULL);
        OutWords[idx++] = uvPtr2;
    }

    /* LBM + Scaler words (required for all YUV420 planes and all scaled RGB planes) */
    if (g.IsYuv || !g.IsUnity) {
        OutWords[idx++] = Plane->LbmBase & 0xFFFFUL;

        /* 1. Chroma (SCL0) scaler words ALWAYS precede Luma (SCL1) scaler words */
        if (g.IsYuv) {
            ULONG cSrcW = g.SrcW >> 1;
            ULONG cSrcH = g.SrcH >> 1;
            if (g.CUseTpz) {
                ULONG w0, w1;
                Vc7HvsEncodeTpz(cSrcW, g.DstW, &w0, &w1);
                OutWords[idx++] = w0;
                OutWords[idx++] = w1;
                Vc7HvsEncodeTpz(cSrcH, g.DstH, &w0, &w1);
                OutWords[idx++] = w0;
                OutWords[idx++] = w1;
                ctxMask |= (1ULL << idx);
                OutWords[idx++] = 0UL; /* C_V_TPZ_CTX */
            } else {
                OutWords[idx++] = Vc7HvsEncodePpf(cSrcW, g.DstW, g.IsUnity);
                OutWords[idx++] = Vc7HvsEncodePpf(cSrcH, g.DstH, FALSE);
                ctxMask |= (1ULL << idx);
                OutWords[idx++] = 0UL; /* C_V_PPF_CTX */
            }
        }

        /* 2. Luma / RGB (SCL1) scaler words (omitted when UNITY == 1) */
        if (!g.IsUnity) {
            if (g.YUseTpz) {
                ULONG w0, w1;
                Vc7HvsEncodeTpz(g.SrcW, g.DstW, &w0, &w1);
                OutWords[idx++] = w0;
                OutWords[idx++] = w1;
                Vc7HvsEncodeTpz(g.SrcH, g.DstH, &w0, &w1);
                OutWords[idx++] = w0;
                OutWords[idx++] = w1;
                ctxMask |= (1ULL << idx);
                OutWords[idx++] = 0UL; /* Y_V_TPZ_CTX */
            } else if (g.IsYuv && g.Scl1Mode == HVS_SCL_MODE_PPF_H) {
                OutWords[idx++] = Vc7HvsEncodePpf(g.SrcW, g.DstW, FALSE);
            } else if (g.IsYuv && g.Scl1Mode == HVS_SCL_MODE_PPF_V) {
                OutWords[idx++] = Vc7HvsEncodePpf(g.SrcH, g.DstH, FALSE);
                ctxMask |= (1ULL << idx);
                OutWords[idx++] = 0UL; /* Y_V_PPF_CTX */
            } else {
                OutWords[idx++] = Vc7HvsEncodePpf(g.SrcW, g.DstW, FALSE);
                OutWords[idx++] = Vc7HvsEncodePpf(g.SrcH, g.DstH, FALSE);
                ctxMask |= (1ULL << idx);
                OutWords[idx++] = 0UL; /* Y_V_PPF_CTX */
            }
        }

        /* 3. PPF filter kernel pointers (omitted only when ALL active scalers use TPZ) */
        needKern = ((g.IsYuv && !g.CUseTpz) || (!g.IsUnity && !g.YUseTpz)) ? TRUE : FALSE;
        if (needKern) {
            OutWords[idx++] = VC7_DLIST_KERNEL_MITCHELL;
            OutWords[idx++] = VC7_DLIST_KERNEL_MITCHELL;
            OutWords[idx++] = VC7_DLIST_KERNEL_MITCHELL;
            OutWords[idx++] = VC7_DLIST_KERNEL_MITCHELL;
        }
    }

    /* Trailing context/pad word (HVS6 mutates word[idx-1] in place; always refresh in delta path) */
    ctxMask |= (1ULL << idx);
    OutWords[idx++] = 0UL;
    OutWords[0] |= SCALER6_CTL0_NEXT(idx);

    *OutPlaneCtxMask = ctxMask;
    return idx;
}

static ULONG
Vc7HvsAppendSimpleRgbPlaneDlist(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ ULONG BaseWord,
    _In_ LONG DestX,
    _In_ LONG DestY,
    _In_ ULONG Width,
    _In_ ULONG Height,
    _In_ ULONG PitchBytes,
    _In_ ULONGLONG PhysAddr,
    _In_ ULONG UpmBaseWord,
    _In_ ULONG UpmHandle,
    _In_ BOOLEAN UsePerPixelAlpha
)
{
    VC7_HVS_PLANE_DESC p;
    ULONG words[16];
    ULONGLONG ctxMask = 0ULL;
    ULONG count;

    if (Width == 0UL || Height == 0UL) {
        return 0UL;
    }

    RtlZeroMemory(&p, sizeof(p));
    p.Enabled        = TRUE;
    p.PhysAddrY      = PhysAddr;
    p.PitchY         = PitchBytes;
    p.SurfWidth      = Width;
    p.SurfHeight     = Height;
    p.DxgiFormat     = VC7_DXGI_FMT_B8G8R8A8_UNORM;
    p.TilingMode     = VC7_TILING_RASTER;
    p.SrcRect.left   = 0;
    p.SrcRect.top    = 0;
    p.SrcRect.right  = (LONG)Width;
    p.SrcRect.bottom = (LONG)Height;
    p.DstRect.left   = DestX;
    p.DstRect.top    = DestY;
    p.DstRect.right  = DestX + (LONG)Width;
    p.DstRect.bottom = DestY + (LONG)Height;
    p.AlphaBlend     = UsePerPixelAlpha;
    p.UpmBaseY       = UpmBaseWord;
    p.UpmHandleY     = UpmHandle;

    count = Vc7HvsBuildMpoPlaneWords(
        Ext, &p,
        (ULONG)(DestX + (LONG)Width),
        (ULONG)(DestY + (LONG)Height),
        words, RTL_NUMBER_OF(words), &ctxMask
    );
    for (ULONG i = 0UL; i < count; i++) {
        Vc7HvsWriteDlistWord(Ext, BaseWord + i, words[i]);
    }
    return count;
}

_Use_decl_annotations_
VOID
Vc7Hvs6HwInit(
    PVC7_DEVICE_EXTENSION Ext
)
{
    ULONG i;

    /* Default fallback UPM handles/bases for BSOD SystemDisplay handover (Ch0) */
    Ext->Targets[0].UpmHandle[0]   = 0UL;
    Ext->Targets[0].UpmBaseWord[0] = 0UL;
    Ext->Targets[0].UpmHandle[1]   = 1UL;
    Ext->Targets[0].UpmBaseWord[1] = 128UL;

    Ext->Targets[1].UpmHandle[0]   = 16UL;
    Ext->Targets[1].UpmBaseWord[0] = 1792UL;
    Ext->Targets[1].UpmHandle[1]   = 17UL;
    Ext->Targets[1].UpmBaseWord[1] = 1920UL;

    for (i = 0UL; i < VC7_MAX_DISPLAY_TARGETS; i++) {
        Ext->Targets[i].UpmHandleBank       = 0UL;
        Ext->Targets[i].ActiveUpmHandles    = 0UL;
        Ext->Targets[i].ActiveUpmWords      = 0UL;
        Ext->Targets[i].ActiveLbmWords      = 0UL;
        Ext->Targets[i].ActiveContentPlanes = 0UL;
        (VOID)InterlockedExchange(&Ext->Targets[i].UpdatesSinceVsync, (LONG)VC7_DLIST_RING_SLOTS);
        RtlZeroMemory(Ext->Targets[i].SlotWordCount, sizeof(Ext->Targets[i].SlotWordCount));
        RtlZeroMemory(Ext->Targets[i].SlotUpmBank, sizeof(Ext->Targets[i].SlotUpmBank));
        RtlZeroMemory(Ext->Targets[i].SlotCtxWordMask, sizeof(Ext->Targets[i].SlotCtxWordMask));
    }
    (VOID)InterlockedExchange(&Ext->HvsMpoActivePlanes, 0L);

    /* Program resident PPF filter kernels in low Dlist SRAM [0x000..0x033] */
    Vc7HvsWriteDlistWord(Ext, 0x000UL, SCALER6_CTL0_END);
    for (i = 0UL; i < RTL_NUMBER_OF(g_Vc7KernelSymCubic); i++) {
        Vc7HvsWriteDlistWord(Ext, VC7_DLIST_KERNEL_SYMCUBIC + i, g_Vc7KernelSymCubic[i]);
    }
    for (i = 0UL; i < RTL_NUMBER_OF(g_Vc7KernelMitchell); i++) {
        Vc7HvsWriteDlistWord(Ext, VC7_DLIST_KERNEL_MITCHELL + i, g_Vc7KernelMitchell[i]);
    }
    for (i = 0UL; i < RTL_NUMBER_OF(g_Vc7KernelNearest); i++) {
        Vc7HvsWriteDlistWord(Ext, VC7_DLIST_KERNEL_NEAREST + i, g_Vc7KernelNearest[i]);
    }

    Vc7MmioWrite32(
        Ext,
        Vc7MmioHvs,
        SCALER6_CONTROL,
        SCALER6_CONTROL_HVS_EN | SCALER6_CONTROL_PF_LINES(8) | SCALER6_CONTROL_MAX_REQS(15)
    );

    if (Ext->IsSteppingD0) {
        Vc7MmioWrite32(Ext, Vc7MmioHvs, SCALER6D0_PRI_MAP0, 0xFFFFFFFFUL);
        Vc7MmioWrite32(Ext, Vc7MmioHvs, SCALER6D0_PRI_MAP1, 0xFFFFFFFFUL);

        Vc7HvsProgramPiCmpSlot(Ext, 0UL, 2990LL, 1140LL, TRUE);  /* BT.601 Limited */
        Vc7HvsProgramPiCmpSlot(Ext, 1UL, 2126LL,  722LL, TRUE);  /* BT.709 Limited */
        Vc7HvsProgramPiCmpSlot(Ext, 2UL, 2627LL,  593LL, TRUE);  /* BT.2020 Limited */
        Vc7HvsProgramPiCmpSlot(Ext, 3UL, 2990LL, 1140LL, FALSE); /* BT.601 Full */
        Vc7HvsProgramPiCmpSlot(Ext, 4UL, 2126LL,  722LL, FALSE); /* BT.709 Full */
        Vc7HvsProgramPiCmpSlot(Ext, 5UL, 2627LL,  593LL, FALSE); /* BT.2020 Full */
        Vc7HvsProgramPiCmpSlot(Ext, 6UL, 2126LL,  722LL, TRUE);
        Vc7HvsProgramPiCmpSlot(Ext, 7UL, 2126LL,  722LL, TRUE);
    } else {
        Vc7MmioWrite32(Ext, Vc7MmioHvs, SCALER6_PRI_MAP0, 0xFFFFFFFFUL);
        Vc7MmioWrite32(Ext, Vc7MmioHvs, SCALER6_PRI_MAP1, 0xFFFFFFFFUL);

        for (i = 0UL; i < 6UL; i++) {
            Vc7HvsProgramCfc1Slot(Ext, i);
        }
    }

    /* Program COB only for inactive channels so live GOP on Ch0 doesn't glitch */
    if ((Vc7MmioRead32(Ext, Vc7MmioHvs, Vc7HvsChanOffset(Ext, 2, 0)) & SCALER6_DISPX_CTRL0_ENB) == 0) {
        Vc7MmioWrite32(Ext, Vc7MmioHvs, Vc7HvsChanOffset(Ext, 2, 4), SCALER6_DISPX_COB_VAL(3840, 0));
    }
    if ((Vc7MmioRead32(Ext, Vc7MmioHvs, Vc7HvsChanOffset(Ext, 1, 0)) & SCALER6_DISPX_CTRL0_ENB) == 0) {
        Vc7MmioWrite32(Ext, Vc7MmioHvs, Vc7HvsChanOffset(Ext, 1, 4), SCALER6_DISPX_COB_VAL(19200, 3856));
    } else {
        Vc7HvsWriteChannelBgnd(Ext, 1, 0x00000000UL);
        Vc7MmioWrite32(Ext, Vc7MmioHvs, Vc7HvsChanOffset(Ext, 1, 1),
                       Vc7MmioRead32(Ext, Vc7MmioHvs, Vc7HvsChanOffset(Ext, 1, 1)) | SCALER6_DISPX_CTRL1_BGENB);
    }
    if ((Vc7MmioRead32(Ext, Vc7MmioHvs, Vc7HvsChanOffset(Ext, 0, 0)) & SCALER6_DISPX_CTRL0_ENB) == 0) {
        Vc7MmioWrite32(Ext, Vc7MmioHvs, Vc7HvsChanOffset(Ext, 0, 4), SCALER6_DISPX_COB_VAL(34560, 19216));
    } else {
        Vc7HvsWriteChannelBgnd(Ext, 0, 0x00000000UL);
        Vc7MmioWrite32(Ext, Vc7MmioHvs, Vc7HvsChanOffset(Ext, 0, 1),
                       Vc7MmioRead32(Ext, Vc7MmioHvs, Vc7HvsChanOffset(Ext, 0, 1)) | SCALER6_DISPX_CTRL1_BGENB);
    }
}

_Use_decl_annotations_
VOID
Vc7Hvs6StopChannel(
    PVC7_DEVICE_EXTENSION Ext,
    ULONG Channel
)
{
    ULONG ctrl0Off = Vc7HvsChanOffset(Ext, Channel, 0);
    ULONG statusOff = Vc7HvsChanOffset(Ext, Channel, 5);
    ULONG val = Vc7MmioRead32(Ext, Vc7MmioHvs, ctrl0Off);

    if (Channel < VC7_MAX_DISPLAY_TARGETS) {
        ULONG maxActive = 0UL;
        Ext->Targets[Channel].ActiveUpmHandles    = 0UL;
        Ext->Targets[Channel].ActiveUpmWords      = 0UL;
        Ext->Targets[Channel].ActiveLbmWords      = 0UL;
        Ext->Targets[Channel].ActiveContentPlanes = 0UL;
        Ext->TargetHwPosted[Channel].Valid     = FALSE;
        (VOID)InterlockedExchange(&Ext->Targets[Channel].UpdatesSinceVsync, (LONG)VC7_DLIST_RING_SLOTS);
        RtlZeroMemory(Ext->Targets[Channel].SlotWordCount, sizeof(Ext->Targets[Channel].SlotWordCount));
        RtlZeroMemory(Ext->Targets[Channel].SlotUpmBank, sizeof(Ext->Targets[Channel].SlotUpmBank));
        RtlZeroMemory(Ext->Targets[Channel].SlotCtxWordMask, sizeof(Ext->Targets[Channel].SlotCtxWordMask));
        for (ULONG ti = 0UL; ti < VC7_MAX_DISPLAY_TARGETS; ti++) {
            if (Ext->Targets[ti].PoweredOn && Ext->Targets[ti].ActiveContentPlanes > maxActive) {
                maxActive = Ext->Targets[ti].ActiveContentPlanes;
            }
        }
        (VOID)InterlockedExchange(&Ext->HvsMpoActivePlanes, (LONG)maxActive);
    }

    if ((val & SCALER6_DISPX_CTRL0_ENB) == 0) {
        return;
    }

    Vc7MmioWrite32(Ext, Vc7MmioHvs, ctrl0Off, val | SCALER6_DISPX_CTRL0_RESET);
    Vc7MmioWrite32(Ext, Vc7MmioHvs, ctrl0Off, (val & ~SCALER6_DISPX_CTRL0_ENB));

    for (ULONG tries = 0; tries < 400; tries++) {
        ULONG st = Vc7MmioRead32(Ext, Vc7MmioHvs, statusOff);
        if (((st & SCALER6_DISPX_STATUS_MODE_MASK) >> SCALER6_DISPX_STATUS_MODE_SHIFT) ==
            SCALER6_DISPX_STATUS_MODE_DISABLED) {
            break;
        }
        KeStallExecutionProcessor(50);
    }
}

_Use_decl_annotations_
VOID
Vc7Hvs6InitChannel(
    PVC7_DEVICE_EXTENSION Ext,
    ULONG Channel,
    ULONG SourceId,
    const VC7_DISPLAY_TIMING *Timing
)
{
    ULONG ctrl0Off = Vc7HvsChanOffset(Ext, Channel, 0);
    ULONG ctrl1Off = Vc7HvsChanOffset(Ext, Channel, 1);
    ULONG cobOff   = Vc7HvsChanOffset(Ext, Channel, 4);
    ULONG ctrl1;

    Vc7Hvs6StopChannel(Ext, Channel);
    if (Channel < VC7_MAX_DISPLAY_TARGETS) {
        (VOID)InterlockedExchange(&Ext->Targets[Channel].UpdatesSinceVsync, (LONG)VC7_DLIST_RING_SLOTS);
        RtlZeroMemory(Ext->Targets[Channel].SlotWordCount, sizeof(Ext->Targets[Channel].SlotWordCount));
        RtlZeroMemory(Ext->Targets[Channel].SlotUpmBank, sizeof(Ext->Targets[Channel].SlotUpmBank));
        RtlZeroMemory(Ext->Targets[Channel].SlotCtxWordMask, sizeof(Ext->Targets[Channel].SlotCtxWordMask));
    }

    if (Channel == 0) {
        Vc7MmioWrite32(Ext, Vc7MmioHvs, cobOff, SCALER6_DISPX_COB_VAL(34560, 19216));
    } else if (Channel == 1) {
        Vc7MmioWrite32(Ext, Vc7MmioHvs, cobOff, SCALER6_DISPX_COB_VAL(19200, 3856));
    }

    /* Pulse CTRL0_RESET and deassert it BEFORE writing LPTRS: holding CTRL0_RESET (bit 30)
     * high discards SCALER6_DISPX_LPTRS writes and leaves the channel starting at dlist[0]
     * (SCALER6_CTL0_END / STATUS_EMPTY), causing vertical phase offset against PixelValve. */
    Vc7MmioWrite32(Ext, Vc7MmioHvs, ctrl0Off, SCALER6_DISPX_CTRL0_RESET);
    KeStallExecutionProcessor(5);
    Vc7MmioWrite32(Ext, Vc7MmioHvs, ctrl0Off, 0UL);
    Vc7HvsWriteChannelBgnd(Ext, Channel, 0x00000000UL);

    ctrl1 = Vc7MmioRead32(Ext, Vc7MmioHvs, ctrl1Off);
    ctrl1 |= SCALER6_DISPX_CTRL1_BGENB;
    if (Timing->Interlaced) {
        ctrl1 |= SCALER6_DISPX_CTRL1_INTLACE;
    } else {
        ctrl1 &= ~SCALER6_DISPX_CTRL1_INTLACE;
    }
    Vc7MmioWrite32(Ext, Vc7MmioHvs, ctrl1Off, ctrl1);

    if (Channel < VC7_MAX_DISPLAY_TARGETS && SourceId < VC7_MAX_DISPLAY_TARGETS) {
        Vc7Hvs6UpdateChannelPlanes(Ext, Channel, SourceId, FALSE);
    }

    Vc7MmioWrite32(
        Ext,
        Vc7MmioHvs,
        ctrl0Off,
        SCALER6_DISPX_CTRL0_ENB |
        SCALER6_DISPX_CTRL0_FWIDTH(Timing->HActive - 1) |
        SCALER6_DISPX_CTRL0_LINES(Timing->VActive - 1)
    );

    if (Channel < VC7_MAX_DISPLAY_TARGETS) {
        ULONG baseW = (Channel == 0UL) ? VC7_DLIST_CH0_BASE_WORD : VC7_DLIST_CH1_BASE_WORD;
        ULONG slotW = baseW + ((Ext->Targets[Channel].LastLptrsSlot % VC7_DLIST_RING_SLOTS) * VC7_DLIST_SLOT_WORDS);
        Vc7MmioWrite32(Ext, Vc7MmioHvs, Vc7HvsChanOffset(Ext, Channel, 3), slotW);
    }
}

static VOID
Vc7TransformCursorToTarget(
    _In_ const VC7_SOURCE_STATE *Src,
    _In_ const VC7_TARGET_STATE *Tgt,
    _Out_ PLONG OutX,
    _Out_ PLONG OutY,
    _Out_ PULONG OutW,
    _Out_ PULONG OutH
)
{
    LONG tx = Src->CursorX;
    LONG ty = Src->CursorY;
    ULONG tw = Src->CursorWidth;
    ULONG th = Src->CursorHeight;
    LONG dw = (LONG)Tgt->ActiveTiming.HActive;
    LONG dh = (LONG)Tgt->ActiveTiming.VActive;

    switch (Src->Rotation) {
    case D3DKMDT_VPPR_ROTATE90:
        tx = Src->CursorY;
        ty = dh - (Src->CursorX + (LONG)Src->CursorWidth);
        tw = Src->CursorHeight;
        th = Src->CursorWidth;
        break;
    case D3DKMDT_VPPR_ROTATE180:
        tx = dw - (Src->CursorX + (LONG)Src->CursorWidth);
        ty = dh - (Src->CursorY + (LONG)Src->CursorHeight);
        break;
    case D3DKMDT_VPPR_ROTATE270:
        tx = dw - (Src->CursorY + (LONG)Src->CursorHeight);
        ty = Src->CursorX;
        tw = Src->CursorHeight;
        th = Src->CursorWidth;
        break;
    default:
        break;
    }

    *OutX = tx;
    *OutY = ty;
    *OutW = tw;
    *OutH = th;
}

static VOID
Vc7AtomicMaxLongHvs(
    _Inout_ volatile LONG *Target,
    _In_ LONG Val
)
{
    for (;;) {
        LONG cur = *Target;
        if (Val <= cur) {
            break;
        }
        if (InterlockedCompareExchange(Target, Val, cur) == cur) {
            break;
        }
    }
}

/*
 * Dynamic DIRQL-safe UPM (32 handles, HvsUbmSize words) & LBM (HvsLbmSize words)
 * resource assigner for a single channel's plane list:
 *   - Ch0 Bank 0: Handles [0..7],   UPM words [0..512)
 *   - Ch0 Bank 1: Handles [8..15],  UPM words [512..1024)
 *   - Ch1 Bank 0: Handles [16..23], UPM words [1536..2048) (downward)
 *   - Ch1 Bank 1: Handles [24..31], UPM words [1024..1536) (downward)
 * Guarantees zero inter-channel AND zero intra-channel PF_LINES(8) prefetch overlap!
 */
static BOOLEAN
Vc7HvsAssignChannelResources(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ ULONG TargetId,
    _In_ ULONG UpmBank,
    _Inout_updates_(PlaneCount) VC7_HVS_PLANE_DESC *Planes,
    _In_ ULONG PlaneCount,
    _In_ ULONG TargetW,
    _In_ ULONG TargetH,
    _Out_ PULONG OutUsedHandles,
    _Out_ PULONG OutUsedUpmWords,
    _Out_ PULONG OutUsedLbmWords
)
{
    ULONG totalUpm = (Ext->HvsUbmSize > 0UL) ? Ext->HvsUbmSize : HVS_UBM_WORDS_TOTAL;
    ULONG totalLbm = (Ext->HvsLbmSize > 0UL) ? Ext->HvsLbmSize : 2048UL;
    ULONG bankBit  = UpmBank & 1UL;
    ULONG handleBase = (TargetId * 16UL) + (bankBit * 8UL);
    ULONG nextHandle = handleBase;
    BOOLEAN splitBanks = (totalUpm >= 2048UL);
    ULONG bankUpmCap   = splitBanks ? 512UL : totalUpm;
    ULONG ch0UpmBase   = splitBanks ? (bankBit * 512UL) : 0UL;
    ULONG ch1UpmTop    = splitBanks ? (totalUpm - (bankBit * 512UL)) : totalUpm;
    BOOLEAN splitLbm   = (totalLbm >= 2048UL);
    ULONG ch0LbmBase   = splitLbm ? (bankBit * 512UL) : 0UL;
    ULONG ch1LbmTop    = splitLbm ? (totalLbm - (bankBit * 512UL)) : totalLbm;
    ULONG upmUsed = 0UL;
    ULONG lbmUsed = 0UL;
    ULONG otherT = TargetId ^ 1UL;
    ULONG otherUpm = Ext->Targets[otherT].PoweredOn ? Ext->Targets[otherT].ActiveUpmWords : 0UL;
    ULONG otherLbm = Ext->Targets[otherT].PoweredOn ? Ext->Targets[otherT].ActiveLbmWords : 0UL;

    *OutUsedHandles  = 0UL;
    *OutUsedUpmWords = 0UL;
    *OutUsedLbmWords = 0UL;

    for (ULONG i = 0UL; i < PlaneCount; i++) {
        VC7_CLIPPED_PLANE_GEOM g;
        ULONG yW = 0UL, uvW = 0UL, lw = 0UL;

        if (!Planes[i].Enabled) {
            continue;
        }
        if (!Vc7HvsResolvePlaneGeometry(&Planes[i], TargetW, TargetH, &g) || !g.Visible) {
            Planes[i].Enabled = FALSE;
            continue;
        }

        (VOID)Vc7HvsComputePlaneUpmWords(&Planes[i], g.SrcW, &yW, &uvW);
        lw = Vc7HvsComputePlaneLbmWords(&g);

        if ((nextHandle - handleBase) + (g.IsYuv ? 2UL : 1UL) > 8UL ||
            (upmUsed + yW + uvW) > bankUpmCap ||
            (upmUsed + yW + uvW + otherUpm) > totalUpm ||
            (lbmUsed + lw + otherLbm) > totalLbm) {
            return FALSE;
        }

        Planes[i].UpmHandleY = nextHandle++;
        if (TargetId == 0UL) {
            Planes[i].UpmBaseY = ch0UpmBase + upmUsed;
        } else {
            Planes[i].UpmBaseY = ch1UpmTop - (upmUsed + yW);
        }
        upmUsed += yW;

        if (g.IsYuv) {
            Planes[i].UpmHandleUV = nextHandle++;
            if (TargetId == 0UL) {
                Planes[i].UpmBaseUV = ch0UpmBase + upmUsed;
            } else {
                Planes[i].UpmBaseUV = ch1UpmTop - (upmUsed + uvW);
            }
            upmUsed += uvW;
        } else {
            Planes[i].UpmHandleUV = 0UL;
            Planes[i].UpmBaseUV   = 0UL;
        }

        if (lw > 0UL) {
            if (splitLbm && (lbmUsed + lw) <= 512UL) {
                if (TargetId == 0UL) {
                    Planes[i].LbmBase = ch0LbmBase + lbmUsed;
                } else {
                    Planes[i].LbmBase = ch1LbmTop - (lbmUsed + lw);
                }
            } else {
                if (TargetId == 0UL) {
                    Planes[i].LbmBase = lbmUsed;
                } else {
                    Planes[i].LbmBase = totalLbm - (lbmUsed + lw);
                }
            }
            Planes[i].LbmWords = lw;
            lbmUsed += lw;
        } else {
            Planes[i].LbmBase  = 0UL;
            Planes[i].LbmWords = 0UL;
        }
    }

    *OutUsedHandles  = nextHandle - handleBase;
    *OutUsedUpmWords = upmUsed;
    *OutUsedLbmWords = lbmUsed;
    return TRUE;
}

_Use_decl_annotations_
VOID
Vc7Hvs6UpdateChannelPlanes(
    PVC7_DEVICE_EXTENSION Ext,
    ULONG TargetId,
    ULONG SourceId,
    BOOLEAN ForceBlank
)
{
    KIRQL oldIrql = PASSIVE_LEVEL;
    BOOLEAN locked = FALSE;
    PVC7_TARGET_STATE tgt;
    PVC7_SOURCE_STATE src;
    ULONG baseWord;
    ULONG slotBase;
    ULONG dlistWords[VC7_DLIST_MAX_PLANE_WORDS];
    ULONGLONG slotCtxMask = 0ULL;
    ULONG wordCount = 0UL;
    ULONG chosenSlot;
    LONG updCount;
    ULONG targetW, targetH;
    VC7_HVS_PLANE_DESC orderedPlanes[VC7_MPO_MAX_PLANES + 1UL]; /* Up to 3 MPO + 1 Cursor */
    ULONG orderedCount = 0UL;
    ULONG activeContentPlanes = 0UL;
    ULONG usedHandles = 0UL, usedUpm = 0UL, usedLbm = 0UL;

    if (TargetId >= VC7_MAX_DISPLAY_TARGETS || SourceId >= VC7_MAX_DISPLAY_TARGETS) {
        return;
    }

    if (KeGetCurrentIrql() <= DISPATCH_LEVEL) {
        KeAcquireSpinLock(&Ext->HvsLock, &oldIrql);
        locked = TRUE;
    }

    tgt     = &Ext->Targets[TargetId];
    src     = &Ext->Sources[SourceId];
    targetW = tgt->ActiveTiming.HActive;
    targetH = tgt->ActiveTiming.VActive;

    baseWord   = (TargetId == 0UL) ? VC7_DLIST_CH0_BASE_WORD : VC7_DLIST_CH1_BASE_WORD;
    updCount   = InterlockedIncrement(&tgt->UpdatesSinceVsync);
    UNREFERENCED_PARAMETER(updCount);
    chosenSlot = (ULONG)InterlockedIncrement(&tgt->DlistSlotIndex) % VC7_DLIST_RING_SLOTS;

    /* Always read active hardware DL + pending LPTRS (2 fast 32b MMIO reads) so chosenSlot
     * and chosenBank are strictly disjoint from live scanout even when VSync IRQs are masked
     * or multiple flips arrive within one VSync interval. */
    {
        ULONG activeDl = Vc7MmioRead32(Ext, Vc7MmioHvs, Vc7HvsChanOffset(Ext, TargetId, 6)) & SCALER6_DISPX_DL_MASK;
        ULONG lptrsHw  = Vc7MmioRead32(Ext, Vc7MmioHvs, Vc7HvsChanOffset(Ext, TargetId, 3)) & SCALER6_DISPX_LPTRS_MASK;
        ULONG ringEnd  = baseWord + (VC7_DLIST_RING_SLOTS * VC7_DLIST_SLOT_WORDS);
        for (ULONG step = 0UL; step < VC7_DLIST_RING_SLOTS; step++) {
            ULONG candidateSlot = (chosenSlot + step) % VC7_DLIST_RING_SLOTS;
            ULONG startW = baseWord + (candidateSlot * VC7_DLIST_SLOT_WORDS);
            ULONG endW   = startW + VC7_DLIST_SLOT_WORDS;
            if (!((activeDl >= startW && activeDl < endW) || (lptrsHw >= startW && lptrsHw < endW))) {
                chosenSlot = candidateSlot;
                (VOID)InterlockedExchange(&tgt->DlistSlotIndex, (LONG)chosenSlot);
                break;
            }
        }
        if (activeDl >= baseWord && activeDl < ringEnd) {
            ULONG activeSlot = (activeDl - baseWord) / VC7_DLIST_SLOT_WORDS;
            tgt->UpmHandleBank = (ULONG)(tgt->SlotUpmBank[activeSlot] ^ 1U);
        } else {
            tgt->UpmHandleBank ^= 1UL;
        }
    }

    slotBase = baseWord + (chosenSlot * VC7_DLIST_SLOT_WORDS);

    if (!ForceBlank && src->Visible && targetW > 0UL && targetH > 0UL) {
        if (src->MpoActive) {
            /* WDDM MPO3 Z-order: LayerIndex 0 is top-most, LayerIndex 2 is bottom-most.
             * HVS6 Dlist is composited bottom-to-top -> emit descending LayerIndex (2 -> 1 -> 0). */
            for (LONG layer = (LONG)VC7_MPO_MAX_PLANES - 1L; layer >= 0L; layer--) {
                if (src->MpoPlanes[layer].Enabled && src->MpoPlanes[layer].PhysAddrY != 0ULL) {
                    orderedPlanes[orderedCount++] = src->MpoPlanes[layer];
                    activeContentPlanes++;
                }
            }
        } else if (src->PrimarySurface.PhysAddr != 0ULL ||
                   (!Ext->FullWddmMode && src->ScanoutPhys.QuadPart != 0LL)) {
            ULONGLONG primaryPhys = (src->PrimarySurface.PhysAddr != 0ULL)
                                        ? src->PrimarySurface.PhysAddr
                                        : (ULONGLONG)src->ScanoutPhys.QuadPart;
            ULONG primaryW  = (src->PrimarySurface.Width > 0UL) ? src->PrimarySurface.Width : targetW;
            ULONG primaryH  = (src->PrimarySurface.Height > 0UL) ? src->PrimarySurface.Height : targetH;
            ULONG basePitch = (src->PrimarySurface.PitchBytes > 0UL) ? src->PrimarySurface.PitchBytes : src->Pitch;
            ULONG stride    = (!Ext->FullWddmMode &&
                               (src->Rotation == D3DKMDT_VPPR_ROTATE90 || src->Rotation == D3DKMDT_VPPR_ROTATE270))
                                  ? (targetW * 4UL)
                                  : basePitch;
            VC7_HVS_PLANE_DESC p;
            RtlZeroMemory(&p, sizeof(p));
            p.Enabled        = TRUE;
            p.LayerIndex     = 0UL;
            p.PhysAddrY      = primaryPhys;
            p.PitchY         = stride;
            p.SurfWidth      = primaryW;
            p.SurfHeight     = primaryH;
            p.DxgiFormat     = VC7_DXGI_FMT_B8G8R8A8_UNORM;
            p.TilingMode     = VC7_TILING_RASTER;
            p.SrcRect.right  = (LONG)primaryW;
            p.SrcRect.bottom = (LONG)primaryH;
            p.DstRect.right  = (LONG)primaryW;
            p.DstRect.bottom = (LONG)primaryH;
            p.AlphaBlend     = FALSE;
            orderedPlanes[orderedCount++] = p;
            activeContentPlanes = 1UL;
        }

        /* Append 256x256 hardware cursor on top of all content planes */
        if (activeContentPlanes > 0UL && src->CursorVisible && src->CursorHasShape) {
            LONG cx, cy;
            ULONG cw, ch;
            Vc7TransformCursorToTarget(src, tgt, &cx, &cy, &cw, &ch);
            {
                LONG clipLeft = (cx < 0) ? -cx : 0;
                LONG clipTop  = (cy < 0) ? -cy : 0;
                LONG dstX     = (cx < 0) ? 0 : cx;
                LONG dstY     = (cy < 0) ? 0 : cy;
                LONG visW     = (LONG)cw - clipLeft;
                LONG visH     = (LONG)ch - clipTop;

                if (dstX + visW > (LONG)targetW) {
                    visW = (LONG)targetW - dstX;
                }
                if (dstY + visH > (LONG)targetH) {
                    visH = (LONG)targetH - dstY;
                }

                if (visW > 0 && visH > 0) {
                    VC7_HVS_PLANE_DESC cp;
                    RtlZeroMemory(&cp, sizeof(cp));
                    cp.Enabled        = TRUE;
                    cp.PhysAddrY      = (ULONGLONG)src->CursorPhys[src->CursorFrontIdx].QuadPart +
                                        ((ULONGLONG)clipTop * VC7_CURSOR_PITCH) +
                                        ((ULONGLONG)clipLeft * 4ULL);
                    cp.PitchY         = VC7_CURSOR_PITCH;
                    cp.SurfWidth      = (ULONG)visW;
                    cp.SurfHeight     = (ULONG)visH;
                    cp.DxgiFormat     = VC7_DXGI_FMT_B8G8R8A8_UNORM;
                    cp.TilingMode     = VC7_TILING_RASTER;
                    cp.SrcRect.right  = visW;
                    cp.SrcRect.bottom = visH;
                    cp.DstRect.left   = dstX;
                    cp.DstRect.top    = dstY;
                    cp.DstRect.right  = dstX + visW;
                    cp.DstRect.bottom = dstY + visH;
                    cp.AlphaBlend     = TRUE;
                    orderedPlanes[orderedCount++] = cp;
                }
            }
        }
    }

    /* Never emit a 0-plane SCALER6_CTL0_END (SCALER6_DISPX_STATUS_EMPTY) display list while
     * PixelValve is actively clocking video (e.g. WDDM NULL flip during DirectFlip handoff or
     * transient SetVidPnSourceVisibility(FALSE)): halting SCALER6 in EMPTY mode starves COB
     * and permanently shifts HVS6 vs PV vertical scanline phase. Scan out an opaque black
     * fallback plane instead while keeping activeContentPlanes == 0. */
    if (orderedCount == 0UL && targetW > 0UL && targetH > 0UL &&
        Ext->BlankPlanePhys.QuadPart != 0LL) {
        VC7_HVS_PLANE_DESC bp;
        ULONG bw = (targetW <= 1920UL) ? targetW : 1920UL;
        ULONG bh = (targetH <= 1080UL) ? targetH : 1080UL;
        RtlZeroMemory(&bp, sizeof(bp));
        bp.Enabled        = TRUE;
        bp.LayerIndex     = 0UL;
        bp.PhysAddrY      = (ULONGLONG)Ext->BlankPlanePhys.QuadPart;
        bp.PitchY         = bw * 4UL;
        bp.SurfWidth      = bw;
        bp.SurfHeight     = bh;
        bp.DxgiFormat     = VC7_DXGI_FMT_B8G8R8A8_UNORM;
        bp.TilingMode     = VC7_TILING_RASTER;
        bp.SrcRect.right  = (LONG)bw;
        bp.SrcRect.bottom = (LONG)bh;
        bp.DstRect.right  = (LONG)targetW;
        bp.DstRect.bottom = (LONG)targetH;
        bp.AlphaBlend     = FALSE;
        orderedPlanes[orderedCount++] = bp;
    }

    if (orderedCount > 0UL) {
        ULONG chosenBank = tgt->UpmHandleBank & 1UL;
        if (Vc7HvsAssignChannelResources(Ext, TargetId, chosenBank, orderedPlanes, orderedCount,
                                         targetW, targetH, &usedHandles, &usedUpm, &usedLbm)) {
            tgt->SlotUpmBank[chosenSlot] = (UCHAR)chosenBank;
            for (ULONG i = 0UL; i < orderedCount; i++) {
                ULONGLONG pMask = 0ULL;
                ULONG rem = (wordCount < (VC7_DLIST_MAX_PLANE_WORDS - 1UL))
                                ? (VC7_DLIST_MAX_PLANE_WORDS - 1UL - wordCount)
                                : 0UL;
                if (rem == 0UL) {
                    break;
                }
                {
                    ULONG n = Vc7HvsBuildMpoPlaneWords(
                        Ext, &orderedPlanes[i], targetW, targetH,
                        &dlistWords[wordCount], rem, &pMask
                    );
                    if (n > 0UL && (wordCount + n) < VC7_DLIST_MAX_PLANE_WORDS) {
                        slotCtxMask |= (pMask << wordCount);
                        wordCount += n;
                    }
                }
            }
        } else {
            /* Safety fallback: emit 1-plane BlankPlanePhys rather than bare SCALER6_CTL0_END
             * (STATUS_EMPTY) so HVS6 FIFO stays lock-stepped with PixelValve without BAD_LBM/UPM. */
            activeContentPlanes = 0UL;
            usedHandles = 0UL;
            usedUpm     = 0UL;
            usedLbm     = 0UL;
            if (targetW > 0UL && targetH > 0UL && Ext->BlankPlanePhys.QuadPart != 0LL) {
                VC7_HVS_PLANE_DESC bp;
                ULONG bw = (targetW <= 1920UL) ? targetW : 1920UL;
                ULONG bh = (targetH <= 1080UL) ? targetH : 1080UL;
                RtlZeroMemory(&bp, sizeof(bp));
                bp.Enabled        = TRUE;
                bp.LayerIndex     = 0UL;
                bp.PhysAddrY      = (ULONGLONG)Ext->BlankPlanePhys.QuadPart;
                bp.PitchY         = bw * 4UL;
                bp.SurfWidth      = bw;
                bp.SurfHeight     = bh;
                bp.DxgiFormat     = VC7_DXGI_FMT_B8G8R8A8_UNORM;
                bp.TilingMode     = VC7_TILING_RASTER;
                bp.SrcRect.right  = (LONG)bw;
                bp.SrcRect.bottom = (LONG)bh;
                bp.DstRect.right  = (LONG)targetW;
                bp.DstRect.bottom = (LONG)targetH;
                bp.AlphaBlend     = FALSE;
                if (Vc7HvsAssignChannelResources(Ext, TargetId, chosenBank, &bp, 1UL,
                                                 targetW, targetH, &usedHandles, &usedUpm, &usedLbm)) {
                    ULONGLONG pMask = 0ULL;
                    ULONG rem = VC7_DLIST_MAX_PLANE_WORDS - 1UL;
                    ULONG n = Vc7HvsBuildMpoPlaneWords(Ext, &bp, targetW, targetH,
                                                       &dlistWords[0], rem, &pMask);
                    if (n > 0UL && n < VC7_DLIST_MAX_PLANE_WORDS) {
                        tgt->SlotUpmBank[chosenSlot] = (UCHAR)chosenBank;
                        slotCtxMask = pMask;
                        wordCount   = n;
                    } else {
                        usedHandles = 0UL;
                        usedUpm     = 0UL;
                        usedLbm     = 0UL;
                    }
                }
            }
        }
    }

    dlistWords[wordCount++] = SCALER6_CTL0_END;

    tgt->ActiveUpmHandles    = usedHandles;
    tgt->ActiveUpmWords      = usedUpm;
    tgt->ActiveLbmWords      = usedLbm;
    tgt->ActiveContentPlanes = activeContentPlanes;

    {
        ULONG maxActive = activeContentPlanes;
        for (ULONG ti = 0UL; ti < VC7_MAX_DISPLAY_TARGETS; ti++) {
            if (Ext->Targets[ti].PoweredOn && Ext->Targets[ti].ActiveContentPlanes > maxActive) {
                maxActive = Ext->Targets[ti].ActiveContentPlanes;
            }
        }
        (VOID)InterlockedExchange(&Ext->HvsMpoActivePlanes, (LONG)maxActive);
        Vc7AtomicMaxLongHvs(&Ext->HvsMpoPeakPlanes, (LONG)maxActive);
    }

    /* Dynamic SlotCtxWordMask delta DLIST SRAM update on C1 (0x53); full slot write on D0 (0x54)
     * where SCALER6D in-place context word offsets have not been hardware-mutation-scanned. */
    if (!Ext->IsSteppingD0 &&
        tgt->SlotWordCount[chosenSlot] == (UCHAR)wordCount &&
        tgt->SlotCtxWordMask[chosenSlot] == slotCtxMask) {
        for (ULONG wi = 0UL; wi < wordCount; wi++) {
            BOOLEAN isCtxWord = ((slotCtxMask & (1ULL << wi)) != 0ULL);
            if (isCtxWord || tgt->SlotWords[chosenSlot][wi] != dlistWords[wi]) {
                Vc7HvsWriteDlistWordNoFence(Ext, slotBase + wi, dlistWords[wi]);
                tgt->SlotWords[chosenSlot][wi] = dlistWords[wi];
            }
        }
    } else {
        for (ULONG wi = 0UL; wi < wordCount; wi++) {
            Vc7HvsWriteDlistWordNoFence(Ext, slotBase + wi, dlistWords[wi]);
            tgt->SlotWords[chosenSlot][wi] = dlistWords[wi];
        }
        tgt->SlotWordCount[chosenSlot]   = (UCHAR)wordCount;
        tgt->SlotCtxWordMask[chosenSlot] = slotCtxMask;
    }
    tgt->LastLptrsSlot = chosenSlot;

    __dsb(_ARM64_BARRIER_SY);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioHvs, Vc7HvsChanOffset(Ext, TargetId, 3), slotBase);
    __dmb(_ARM64_BARRIER_OSH);

    /* Record exact PresentId & PrimarySegOffset committed into SCALER6_DISPX_LPTRS so PV VSync ISR
     * never prematurely retires a deferred flip that is still queued in PendingHvsFlipMask. */
    {
        PVC7_VSYNC_HW_POSTED hp = &Ext->TargetHwPosted[TargetId];
        hp->PrimarySegOffset = src->CurrentPrimarySegOffset;
        hp->MpoFlipMode      = src->MpoFlipMode;
        for (ULONG l = 0UL; l < VC7_MPO_MAX_PLANES; l++) {
            hp->PresentId[l] = src->MpoLastPresentId[l];
            hp->LayerSeen[l] = (src->MpoLayerSeen[l] || src->MpoPlanes[l].Enabled) ? TRUE : FALSE;
        }
        __dmb(_ARM64_BARRIER_ISHST);
        hp->Valid = TRUE;
    }

    if (locked) {
        KeReleaseSpinLock(&Ext->HvsLock, oldIrql);
    }
}

_Use_decl_annotations_
VOID
Vc7Hvs6SystemDisplaySwitch(
    PVC7_DEVICE_EXTENSION Ext,
    PHYSICAL_ADDRESS FbPhys,
    ULONG Width,
    ULONG Height,
    ULONG Pitch
)
{
    ULONG cursor = VC7_DLIST_BSOD_SLOT_WORD;

    cursor += Vc7HvsAppendSimpleRgbPlaneDlist(
        Ext,
        cursor,
        0,
        0,
        Width,
        Height,
        Pitch,
        (ULONGLONG)FbPhys.QuadPart,
        Ext->Targets[0].UpmBaseWord[0],
        Ext->Targets[0].UpmHandle[0],
        FALSE
    );
    Vc7HvsWriteDlistWord(Ext, cursor, SCALER6_CTL0_END);
    __dsb(_ARM64_BARRIER_SY);
    Vc7MmioWrite32(Ext, Vc7MmioHvs, Vc7HvsChanOffset(Ext, 0, 3), VC7_DLIST_BSOD_SLOT_WORD);
}

_Use_decl_annotations_
ULONG
Vc7Hvs6GetScanLine(
    const VC7_DEVICE_EXTENSION *Ext,
    ULONG Channel,
    PBOOLEAN InVBlank
)
{
    ULONG status;
    ULONG yLine;
    ULONG vActive;

    if (Channel >= VC7_MAX_DISPLAY_TARGETS) {
        *InVBlank = TRUE;
        return 0;
    }

    status  = Vc7MmioRead32(Ext, Vc7MmioHvs, Vc7HvsChanOffset(Ext, Channel, 5));
    yLine   = status & SCALER6_DISPX_STATUS_YLINE_MASK;
    vActive = Ext->Targets[Channel].ActiveTiming.VActive;

    *InVBlank = (vActive == 0 || yLine >= vActive) ? TRUE : FALSE;
    return yLine;
}

_Use_decl_annotations_
ULONG
Vc7Hvs6GetDispStatus(
    const VC7_DEVICE_EXTENSION *Ext,
    ULONG Channel
)
{
    if (Channel >= VC7_MAX_DISPLAY_TARGETS) {
        return 0;
    }
    return Vc7MmioRead32(Ext, Vc7MmioHvs, Vc7HvsChanOffset(Ext, Channel, 5));
}

_Use_decl_annotations_
BOOLEAN
Vc7Hvs6CheckBudget(
    const VC7_DEVICE_EXTENSION *Ext,
    ULONG ActiveWidth0,
    ULONG ActiveWidth1,
    BOOLEAN ScaledPlane
)
{
    ULONG upmTotalWords = (Ext->HvsUbmSize > 0UL) ? Ext->HvsUbmSize : HVS_UBM_WORDS_TOTAL;
    ULONG lbmTotalWords = (Ext->HvsLbmSize > 0UL) ? Ext->HvsLbmSize : 2048UL;
    ULONG upmNeeded = 0UL;
    ULONG lbmNeeded = 0UL;

    if (ActiveWidth0 > 0UL) {
        upmNeeded += ((ActiveWidth0 * 4UL) / 128UL) + 2UL;
        if (ScaledPlane) {
            lbmNeeded += ((ActiveWidth0 + 15UL) / 16UL) * 2UL;
        }
    }
    if (ActiveWidth1 > 0UL) {
        upmNeeded += ((ActiveWidth1 * 4UL) / 128UL) + 2UL;
        if (ScaledPlane) {
            lbmNeeded += ((ActiveWidth1 + 15UL) / 16UL) * 2UL;
        }
    }
    /* Reserve 20 words for dual hardware cursor sprite planes */
    upmNeeded += 20UL;
    return (upmNeeded <= upmTotalWords && lbmNeeded <= lbmTotalWords) ? TRUE : FALSE;
}

static VOID
Vc7HvsFillMpoTelemetry(
    _In_ PVC7_DEVICE_EXTENSION Ext,
    _Inout_ PVC7_MPO_ESCAPE_PACKET Pkt
)
{
    Pkt->HvsLbmSize         = Ext->HvsLbmSize;
    Pkt->HvsUbmSize         = Ext->HvsUbmSize;
    Pkt->HvsMpoActivePlanes = (ULONG)InterlockedCompareExchange(&Ext->HvsMpoActivePlanes, 0L, 0L);
    Pkt->HvsMpoPeakPlanes   = (ULONG)InterlockedCompareExchange(&Ext->HvsMpoPeakPlanes, 0L, 0L);
    Pkt->MpoFlips           = (ULONG)InterlockedCompareExchange(&Ext->MpoFlips, 0L, 0L);
    Pkt->MpoCheckCalls      = (ULONG)InterlockedCompareExchange(&Ext->MpoCheckCalls, 0L, 0L);
    Pkt->MpoCheckRejected   = (ULONG)InterlockedCompareExchange(&Ext->MpoCheckRejected, 0L, 0L);
    if (Pkt->SubOp == Vc7MpoEscQueryTelemetry) {
        Pkt->TestFailingPlane = (ULONG)InterlockedCompareExchange(&Ext->LastMpoRejectInfo, 0L, 0L);
    }
    Pkt->ActiveLbmWords[0]  = Ext->Targets[0].ActiveLbmWords;
    Pkt->ActiveLbmWords[1]  = Ext->Targets[1].ActiveLbmWords;
    Pkt->ActiveUpmWords[0]  = Ext->Targets[0].ActiveUpmWords;
    Pkt->ActiveUpmWords[1]  = Ext->Targets[1].ActiveUpmWords;
    Pkt->ActiveUpmHandles[0]= Ext->Targets[0].ActiveUpmHandles;
    Pkt->ActiveUpmHandles[1]= Ext->Targets[1].ActiveUpmHandles;
    if (Ext->IsSteppingD0) {
        /* On D0 (SCALER6D 0x54), HVS+0x0200..0x03FF is PI_CMP_CSC[0..7], not C1 SCALER6_BAD_* */
        Pkt->BadCob = 0UL;
        Pkt->BadLbm = 0UL;
        Pkt->BadUpm = 0UL;
        Pkt->BadAxi = 0UL;
    } else {
        Pkt->BadCob = Vc7MmioRead32(Ext, Vc7MmioHvs, SCALER6_BAD_COB);
        Pkt->BadLbm = Vc7MmioRead32(Ext, Vc7MmioHvs, SCALER6_BAD_LBM);
        Pkt->BadUpm = Vc7MmioRead32(Ext, Vc7MmioHvs, SCALER6_BAD_UPM);
        Pkt->BadAxi = Vc7MmioRead32(Ext, Vc7MmioHvs, SCALER6_BAD_AXI);
    }
    Pkt->HandleError        = Vc7MmioRead32(Ext, Vc7MmioHvs, SCALER6_HANDLE_ERROR);
    Pkt->PrimaryFlips       = (ULONG)InterlockedCompareExchange(&Ext->PrimaryFlips, 0L, 0L);
    Pkt->LegacyFlips        = (Pkt->PrimaryFlips >= Pkt->MpoFlips) ? (Pkt->PrimaryFlips - Pkt->MpoFlips) : 0UL;
    Pkt->MpoFlipModeActive  = Ext->Sources[0].MpoFlipMode ? 1UL : 0UL;
}

/*
 * Privileged PASSIVE_LEVEL HVS6 MPO3 silicon verification helper (SeLoadDriverPrivilege
 * gated in Vc7Escape): exercises live HVS6 scanout across NV12 linear, NV12 SAND128,
 * P030 SAND128, and P010 linear at 1:1 / 0.5x / 2.0x with per-pixel alpha RGB overlay
 * and deliberate LBM/UPM over-budget rejection, then restores normal scanout cleanly.
 */
_Use_decl_annotations_
NTSTATUS
Vc7Hvs6EscapeMpoTest(
    PVC7_DEVICE_EXTENSION Ext,
    PVC7_MPO_ESCAPE_PACKET MpoPkt
)
{
    ULONG tid;
    ULONG sid = 0UL;

    if (Ext == NULL || MpoPkt == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    tid = (MpoPkt->Base.TargetId < VC7_MAX_DISPLAY_TARGETS) ? MpoPkt->Base.TargetId : 0UL;
    if ((Ext->Sources[0].AttachedTargetMask & (1UL << tid)) != 0UL) {
        sid = 0UL;
    } else if ((Ext->Sources[1].AttachedTargetMask & (1UL << tid)) != 0UL) {
        sid = 1UL;
    }

    if (MpoPkt->SubOp == Vc7MpoEscQueryTelemetry) {
        Vc7HvsFillMpoTelemetry(Ext, MpoPkt);
        return STATUS_SUCCESS;
    }

    if (MpoPkt->SubOp == Vc7MpoEscTestOverBudget) {
        VC7_HVS_PLANE_DESC testPlanes[2];
        ULONG failIdx = 0UL;
        BOOLEAN supported;
        ULONG targetW = (Ext->Targets[tid].ActiveTiming.HActive > 0UL) ? Ext->Targets[tid].ActiveTiming.HActive : 1920UL;
        ULONG targetH = (Ext->Targets[tid].ActiveTiming.VActive > 0UL) ? Ext->Targets[tid].ActiveTiming.VActive : 1080UL;

        RtlZeroMemory(testPlanes, sizeof(testPlanes));
        testPlanes[0].Enabled        = TRUE;
        testPlanes[0].LayerIndex     = 0UL;
        testPlanes[0].PhysAddrY      = 0x100000000ULL;
        testPlanes[0].PitchY         = targetW * 4UL;
        testPlanes[0].SurfWidth      = targetW;
        testPlanes[0].SurfHeight     = targetH;
        testPlanes[0].DxgiFormat     = VC7_DXGI_FMT_B8G8R8A8_UNORM;
        testPlanes[0].TilingMode     = VC7_TILING_RASTER;
        testPlanes[0].SrcRect.right  = (LONG)targetW;
        testPlanes[0].SrcRect.bottom = (LONG)targetH;
        testPlanes[0].DstRect.right  = (LONG)targetW;
        testPlanes[0].DstRect.bottom = (LONG)targetH;
        testPlanes[0].AlphaBlend     = TRUE;

        testPlanes[1].Enabled        = TRUE;
        testPlanes[1].LayerIndex     = 1UL;
        testPlanes[1].PhysAddrY      = 0x101000000ULL;
        testPlanes[1].PhysAddrUV     = 0x101200000ULL;
        testPlanes[1].PitchY         = 1920UL;
        testPlanes[1].PitchUV        = 1920UL;
        testPlanes[1].SurfWidth      = 1920UL;
        testPlanes[1].SurfHeight     = 1080UL;
        testPlanes[1].DxgiFormat     = VC7_DXGI_FMT_NV12;
        testPlanes[1].TilingMode     = VC7_TILING_RASTER;
        testPlanes[1].SrcRect.right  = 1920L;
        testPlanes[1].SrcRect.bottom = 1080L;
        testPlanes[1].DstRect.right  = (LONG)(targetW / 2UL);
        testPlanes[1].DstRect.bottom = (LONG)(targetH / 2UL);
        testPlanes[1].CscSlot        = 1UL;

        Vc7AcquireModeLock(Ext);
        Ext->TestLbmBudgetOverride = 64UL; /* Deliberately below 1920px scaled YUV LBM need (240 words) */
        supported = Vc7Hvs6CheckMpoBudget(Ext, tid, testPlanes, 2UL, &failIdx);
        Ext->TestLbmBudgetOverride = 0UL;
        Vc7ReleaseModeLock(Ext);

        (VOID)InterlockedIncrement(&Ext->MpoCheckCalls);
        if (!supported) {
            (VOID)InterlockedIncrement(&Ext->MpoCheckRejected);
        }

        MpoPkt->TestSupported    = supported ? 1UL : 0UL;
        MpoPkt->TestFailingPlane = failIdx;
        Vc7HvsFillMpoTelemetry(Ext, MpoPkt);
        return STATUS_SUCCESS;
    }

    if (MpoPkt->SubOp == Vc7MpoEscTestLiveScanout) {
        ULONG fmtCase   = MpoPkt->Base.Param1;       /* 0=NV12_Lin, 1=NV12_S128, 2=P030_S128, 3=P010_Lin, 4=RGB10A2_Lin, 5=YUY2_Mpo */
        ULONG scaleMode = MpoPkt->Base.Param2 & 0xFFUL; /* 0=1:1, 1=0.5x, 2=2.0x */
        ULONG cscSlot   = (MpoPkt->Base.Param2 >> 8) & 0xFUL;
        ULONG targetW   = Ext->Targets[tid].ActiveTiming.HActive;
        ULONG targetH   = Ext->Targets[tid].ActiveTiming.VActive;
        ULONG srcW, srcH, dstW, dstH;
        ULONG yPitch, uvPitch, uvOff;
        SIZE_T yuvBytes, rgbBytes;
        PHYSICAL_ADDRESS yuvPhys = { 0 }, rgbPhys = { 0 };
        PVOID yuvVirt = NULL, rgbVirt = NULL;
        VC7_HVS_PLANE_DESC planes[2];
        VC7_HVS_PLANE_DESC savedPlanes[VC7_MPO_MAX_PLANES];
        BOOLEAN savedMpoActive;
        ULONG failIdx = 0UL;
        BOOLEAN supported;
        LONGLONG vs0, vs1;
        KIRQL oldIrql;

        if (!Ext->Targets[tid].PoweredOn || targetW < 640UL || targetH < 480UL) {
            return STATUS_DEVICE_NOT_READY;
        }
        if (cscSlot >= 6UL) {
            cscSlot = 1UL;
        }

        /* Choose source & destination dimensions fitting target bounds */
        if (scaleMode == 1UL) {
            /* 0.5x downscale (Luma TPZ, Chroma PPF) */
            srcW = (fmtCase == 2UL) ? 1152UL : 1280UL; /* 1152 = 12 * 96 for P030 */
            srcH = 720UL;
            dstW = srcW / 2UL;
            dstH = srcH / 2UL;
        } else if (scaleMode == 2UL) {
            /* 2.0x upscale (PPF + PPF) */
            srcW = (fmtCase == 2UL) ? 576UL : 640UL;   /* 576 = 6 * 96 for P030 */
            srcH = 360UL;
            dstW = srcW * 2UL;
            dstH = srcH * 2UL;
        } else {
            /* 1:1 unity */
            srcW = (fmtCase == 2UL) ? 576UL : 640UL;
            srcH = 360UL;
            dstW = srcW;
            dstH = srcH;
        }
        if (dstW > targetW) { dstW = targetW & ~1UL; }
        if (dstH > targetH) { dstH = targetH & ~1UL; }

        if (fmtCase == 0UL || fmtCase == 5UL) {
            /* NV12 Linear or YUY2 co-located NV12 MPO scanout */
            yPitch   = (srcW + 63UL) & ~63UL;
            uvPitch  = yPitch;
            uvOff    = yPitch * srcH;
            yuvBytes = ((SIZE_T)uvOff + ((SIZE_T)uvPitch * (SIZE_T)(srcH / 2UL)) + 4095ULL) & ~4095ULL;
        } else if (fmtCase == 1UL) {
            /* NV12 SAND128 */
            ULONG cols = (srcW + 127UL) / 128UL;
            yPitch   = srcH;
            uvPitch  = srcH / 2UL;
            uvOff    = cols * yPitch * 128UL;
            yuvBytes = ((SIZE_T)uvOff + ((SIZE_T)cols * (SIZE_T)uvPitch * 128ULL) + 4095ULL) & ~4095ULL;
        } else if (fmtCase == 2UL) {
            /* P030 SAND128 */
            ULONG cols = (srcW + 95UL) / 96UL;
            yPitch   = srcH;
            uvPitch  = srcH / 2UL;
            uvOff    = cols * yPitch * 128UL;
            yuvBytes = ((SIZE_T)uvOff + ((SIZE_T)cols * (SIZE_T)uvPitch * 128ULL) + 4095ULL) & ~4095ULL;
        } else if (fmtCase == 4UL) {
            /* R10G10B10A2_UNORM Linear */
            yPitch   = ((srcW * 4UL) + 63UL) & ~63UL;
            uvPitch  = 0UL;
            uvOff    = 0UL;
            yuvBytes = ((SIZE_T)yPitch * (SIZE_T)srcH + 4095ULL) & ~4095ULL;
        } else {
            /* P010 Linear */
            yPitch   = ((srcW * 2UL) + 63UL) & ~63UL;
            uvPitch  = yPitch;
            uvOff    = yPitch * srcH;
            yuvBytes = ((SIZE_T)uvOff + ((SIZE_T)uvPitch * (SIZE_T)(srcH / 2UL)) + 4095ULL) & ~4095ULL;
        }

        rgbBytes = ((SIZE_T)dstW * (SIZE_T)dstH * 4ULL + 4095ULL) & ~4095ULL;
        {
            BOOLEAN borrowedReserve = FALSE;
            Vc7AcquireModeLock(Ext);
            if (Ext->FullWddmMode &&
                Ext->Sources[0].PrimarySurface.PhysAddr != 0ULL &&
                Ext->Sources[0].ScanoutVirt != NULL &&
                Ext->Sources[0].ScanoutPhys.QuadPart != 0LL &&
                (yuvBytes + rgbBytes) <= Ext->Sources[0].ScanoutAllocBytes) {
                /* Reuse idle WDDM GOP/BSOD reserve buffer under ModeLock to avoid 64x
                 * MmAllocateContiguousMemorySpecifyCache cross-CPU TLBI/DC CIVAC stalls! */
                borrowedReserve  = TRUE;
                yuvVirt          = Ext->Sources[0].ScanoutVirt;
                yuvPhys          = Ext->Sources[0].ScanoutPhys;
                rgbVirt          = (PUCHAR)Ext->Sources[0].ScanoutVirt + yuvBytes;
                rgbPhys.QuadPart = Ext->Sources[0].ScanoutPhys.QuadPart + (LONGLONG)yuvBytes;
            } else {
                for (ULONG sp = 0UL; sp < 512UL && InterlockedCompareExchange(&Ext->InDxgkDpc, 0L, 0L) != 0L; sp++) { __yield(); }
                yuvVirt = Vc7AllocContiguous40Bit(yuvBytes, MmWriteCombined, &yuvPhys);
                for (ULONG sp = 0UL; sp < 512UL && InterlockedCompareExchange(&Ext->InDxgkDpc, 0L, 0L) != 0L; sp++) { __yield(); }
                rgbVirt = Vc7AllocContiguous40Bit(rgbBytes, MmWriteCombined, &rgbPhys);
                if (yuvVirt == NULL || rgbVirt == NULL) {
                    if (yuvVirt != NULL) { MmFreeContiguousMemorySpecifyCache(yuvVirt, yuvBytes, MmWriteCombined); }
                    if (rgbVirt != NULL) { MmFreeContiguousMemorySpecifyCache(rgbVirt, rgbBytes, MmWriteCombined); }
                    Vc7ReleaseModeLock(Ext);
                    return STATUS_INSUFFICIENT_RESOURCES;
                }
            }

            /* Fill deterministic test pattern + premultiplied alpha RGB border cutout */
            if (fmtCase == 4UL) {
                PULONG p10 = (PULONG)yuvVirt;
                ULONG strideDW = yPitch / 4UL;
                for (ULONG y = 0UL; y < srcH; y++) {
                    for (ULONG x = 0UL; x < srcW; x++) {
                        /* [9:0]=R, [19:10]=G, [29:20]=B, [31:30]=A */
                        p10[(SIZE_T)y * strideDW + x] = (3UL << 30) | (768UL << 20) | (512UL << 10) | 256UL;
                    }
                }
            } else {
                RtlFillMemory(yuvVirt, yuvBytes, 0x80);
                if (fmtCase == 2UL && uvOff <= yuvBytes) {
                    RtlFillMemory(yuvVirt, uvOff, 0x20);
                }
            }
            {
                PULONG px = (PULONG)rgbVirt;
                for (ULONG y = 0UL; y < dstH; y++) {
                    for (ULONG x = 0UL; x < dstW; x++) {
                        BOOLEAN border = (x < 16UL || x >= (dstW - 16UL) || y < 16UL || y >= (dstH - 16UL));
                        px[(SIZE_T)y * dstW + x] = border ? 0xC00060C0UL : 0x00000000UL;
                    }
                }
            }
            __dsb(_ARM64_BARRIER_SY);

            RtlZeroMemory(planes, sizeof(planes));
            /* Layer 0 (top): Per-pixel alpha RGBA cutout overlay */
            planes[0].Enabled        = TRUE;
            planes[0].LayerIndex     = 0UL;
            planes[0].PhysAddrY      = (ULONGLONG)rgbPhys.QuadPart;
            planes[0].PitchY         = dstW * 4UL;
            planes[0].SurfWidth      = dstW;
            planes[0].SurfHeight     = dstH;
            planes[0].DxgiFormat     = VC7_DXGI_FMT_B8G8R8A8_UNORM;
            planes[0].TilingMode     = VC7_TILING_RASTER;
            planes[0].SrcRect.right  = (LONG)dstW;
            planes[0].SrcRect.bottom = (LONG)dstH;
            planes[0].DstRect.left   = (LONG)((targetW - dstW) / 2UL);
            planes[0].DstRect.top    = (LONG)((targetH - dstH) / 2UL);
            planes[0].DstRect.right  = planes[0].DstRect.left + (LONG)dstW;
            planes[0].DstRect.bottom = planes[0].DstRect.top + (LONG)dstH;
            planes[0].AlphaBlend     = TRUE;

            /* Layer 1 (underlay): YUV or RGB10A2 video/HDR plane */
            planes[1].Enabled        = TRUE;
            planes[1].LayerIndex     = 1UL;
            planes[1].PhysAddrY      = (ULONGLONG)yuvPhys.QuadPart;
            planes[1].PhysAddrUV     = (fmtCase == 4UL) ? 0ULL : ((ULONGLONG)yuvPhys.QuadPart + (ULONGLONG)uvOff);
            planes[1].PitchY         = yPitch;
            planes[1].PitchUV        = uvPitch;
            planes[1].SurfWidth      = srcW;
            planes[1].SurfHeight     = srcH;
            planes[1].DxgiFormat     = (fmtCase == 4UL)
                                           ? VC7_DXGI_FMT_R10G10B10A2_UNORM
                                           : ((fmtCase == 2UL || fmtCase == 3UL) ? VC7_DXGI_FMT_P010 : VC7_DXGI_FMT_NV12);
            planes[1].TilingMode     = (fmtCase == 1UL || fmtCase == 2UL) ? VC7_TILING_SAND128 : VC7_TILING_RASTER;
            planes[1].IsP030         = (fmtCase == 2UL) ? TRUE : FALSE;
            planes[1].SrcRect.right  = (LONG)srcW;
            planes[1].SrcRect.bottom = (LONG)srcH;
            planes[1].DstRect        = planes[0].DstRect;
            planes[1].AlphaBlend     = FALSE;
            planes[1].CscSlot        = (fmtCase == 4UL) ? 0UL : cscSlot;

            supported = Vc7Hvs6CheckMpoBudget(Ext, tid, planes, 2UL, &failIdx);
            MpoPkt->TestSupported    = supported ? 1UL : 0UL;
            MpoPkt->TestFailingPlane = failIdx;

            if (supported) {
                ULONG hd0, hd1;
                for (ULONG sp = 0UL; sp < 512UL && InterlockedCompareExchange(&Ext->InDxgkDpc, 0L, 0L) != 0L; sp++) { __yield(); }
                KeAcquireSpinLock(&Ext->HvsLock, &oldIrql);
                savedMpoActive = Ext->Sources[sid].MpoActive;
                RtlCopyMemory(savedPlanes, Ext->Sources[sid].MpoPlanes, sizeof(savedPlanes));
                RtlZeroMemory(Ext->Sources[sid].MpoPlanes, sizeof(Ext->Sources[sid].MpoPlanes));
                Ext->Sources[sid].MpoPlanes[0] = planes[0];
                Ext->Sources[sid].MpoPlanes[1] = planes[1];
                Ext->Sources[sid].MpoActive    = TRUE;
                KeReleaseSpinLock(&Ext->HvsLock, oldIrql);

                vs0 = InterlockedCompareExchange64(&Ext->VsyncCount[tid], 0LL, 0LL);
                hd0 = Vc7MmioRead32(Ext, Vc7MmioMaiHd, HD_FRAME_COUNT(tid));
                for (ULONG sp = 0UL; sp < 512UL && InterlockedCompareExchange(&Ext->InDxgkDpc, 0L, 0L) != 0L; sp++) { __yield(); }
                Vc7Hvs6UpdateChannelPlanes(Ext, tid, sid, FALSE);
                (VOID)InterlockedIncrement(&Ext->MpoFlips);

                /* Let HVS6 scan out >= 2..3 complete hardware frames (~48 ms at 60 Hz) */
                {
                    LARGE_INTEGER delay;
                    delay.QuadPart = -480000LL;
                    (VOID)KeDelayExecutionThread(KernelMode, FALSE, &delay);
                }
                vs1 = InterlockedCompareExchange64(&Ext->VsyncCount[tid], 0LL, 0LL);
                hd1 = Vc7MmioRead32(Ext, Vc7MmioMaiHd, HD_FRAME_COUNT(tid));

                MpoPkt->TestPlanesActive = (ULONG)InterlockedCompareExchange(&Ext->HvsMpoActivePlanes, 0L, 0L);
                {
                    ULONG vsDelta = (vs1 >= vs0) ? (ULONG)(vs1 - vs0) : 0UL;
                    ULONG hdDelta = hd1 - hd0; /* Hardware HDMI frame counter increments even when VidSch masks PV_INTEN */
                    MpoPkt->TestVsyncDelta = (hdDelta > vsDelta && hdDelta < 1000UL) ? hdDelta : vsDelta;
                }
                {
                    ULONG slotIdx = Ext->Targets[tid].LastLptrsSlot % VC7_DLIST_RING_SLOTS;
                    MpoPkt->TestDlistWords  = Ext->Targets[tid].SlotWordCount[slotIdx];
                    MpoPkt->TestCtxWordMask = Ext->Targets[tid].SlotCtxWordMask[slotIdx];
                }

                /* Restore original desktop scanout cleanly BEFORE releasing reserve / freeing buffers.
                 * Preserve Layer 0 if DWM concurrently flipped a newer surface during the test window. */
                for (ULONG sp = 0UL; sp < 512UL && InterlockedCompareExchange(&Ext->InDxgkDpc, 0L, 0L) != 0L; sp++) { __yield(); }
                KeAcquireSpinLock(&Ext->HvsLock, &oldIrql);
                if (Ext->Sources[sid].MpoPlanes[0].PhysAddrY == (ULONGLONG)rgbPhys.QuadPart) {
                    Ext->Sources[sid].MpoActive = savedMpoActive;
                    RtlCopyMemory(Ext->Sources[sid].MpoPlanes, savedPlanes, sizeof(savedPlanes));
                } else {
                    Ext->Sources[sid].MpoPlanes[1] = savedPlanes[1];
                    if (!savedMpoActive && !Ext->Sources[sid].MpoPlanes[0].Enabled) {
                        Ext->Sources[sid].MpoActive = FALSE;
                    }
                }
                KeReleaseSpinLock(&Ext->HvsLock, oldIrql);
                for (ULONG sp = 0UL; sp < 512UL && InterlockedCompareExchange(&Ext->InDxgkDpc, 0L, 0L) != 0L; sp++) { __yield(); }
                Vc7Hvs6UpdateChannelPlanes(Ext, tid, sid, !Ext->Sources[sid].Visible);
                {
                    /* Wait 2 hardware frames (~36 ms) so HVS6 latches restored desktop dlist before freeing buffers */
                    LARGE_INTEGER settle;
                    settle.QuadPart = -360000LL;
                    (VOID)KeDelayExecutionThread(KernelMode, FALSE, &settle);
                }
            }

            if (!borrowedReserve) {
                for (ULONG sp = 0UL; sp < 512UL && InterlockedCompareExchange(&Ext->InDxgkDpc, 0L, 0L) != 0L; sp++) { __yield(); }
                MmFreeContiguousMemorySpecifyCache(rgbVirt, rgbBytes, MmWriteCombined);
                for (ULONG sp = 0UL; sp < 512UL && InterlockedCompareExchange(&Ext->InDxgkDpc, 0L, 0L) != 0L; sp++) { __yield(); }
                MmFreeContiguousMemorySpecifyCache(yuvVirt, yuvBytes, MmWriteCombined);
            }
            Vc7ReleaseModeLock(Ext);
        }

        Vc7HvsFillMpoTelemetry(Ext, MpoPkt);
        return STATUS_SUCCESS;
    }

    return STATUS_INVALID_PARAMETER;
}
