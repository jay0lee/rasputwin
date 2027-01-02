/*
 * RasPutWin - VideoCore VII D3D11VA Stateless HEVC Main & Main10 Decoder
 *
 * Clean-room Room B implementation strictly from:
 *   - docs/blueprints/BCM2712_VIDEO_HW_SPEC.md (Section 2: BRCM2716)
 *   - drivers/vc7km/vc7_abi.h (VC7_HEVC_PIC_DESC & Vc7CmdHevcDecode)
 *   - ITU-T Rec. H.265 (08/2021) §6.5.3, §7.3.6, §7.4.5, §7.4.7, §8.3.2, §8.3.4
 *   - Microsoft WDK 10.0.26100.0 (dxva.h, d3d10umddi.h, d3dumddi.h)
 *
 * Features:
 *   - D3D11_DECODER_PROFILE_HEVC_VLD_MAIN (NV12) & MAIN10 (P010 + NV12), up to 4096x4096
 *   - Lazy per-decoder Node 1 virtual context + monitored fence + rolling 4-slot WC ring
 *   - Cross-engine GPU fence wait (Node 1 -> Node 0 / MPO3)
 *   - Full DXVA_PicParams_HEVC + DXVA_Qmatrix_HEVC (diagonal->raster unscan + ITU-T Table 7-5/7-6 defaults)
 *   - Complete clean-room ITU-T H.265 RBSP slice-segment header parser:
 *       I/P/B slices, dependent slices, short-term & long-term RPS skip/parse,
 *       RefPicList0/1 active construction + ref_pic_list_modification(),
 *       pred_weight_table() full parse, tiles (uniform & explicit), WPP, collocated MV,
 *       SAO & deblocking overrides, and exact raw CabacByteOffset tracking.
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: MIT
 */

#include "vc7umd11.h"
#include <dxva.h>
#include <string.h>

#ifndef STATUS_PENDING
#define STATUS_PENDING ((HRESULT)0x00000103L)
#endif

namespace {

/* Exact WDK dxva.h GUIDs (defined locally to avoid initguid.h symbol collisions) */
static const GUID kGuidHevcVldMain = {
    0x5b11d51bu, 0x2f4cu, 0x4452u,
    { 0xbcu, 0xc3u, 0x09u, 0xf2u, 0xa1u, 0x16u, 0x0cu, 0xc0u }
};

static const GUID kGuidHevcVldMain10 = {
    0x107af0e0u, 0xef1au, 0x4d19u,
    { 0xabu, 0xa8u, 0x67u, 0xa1u, 0x63u, 0x07u, 0x3du, 0x13u }
};

static const GUID kGuidDxvaNoEncrypt = {
    0x1b81bed0u, 0xa0c7u, 0x11d3u,
    { 0xb9u, 0x84u, 0x00u, 0xc0u, 0x4fu, 0x2eu, 0x73u, 0xc5u }
};

static const GUID kGuidNull = {
    0u, 0u, 0u, { 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u }
};

/* ITU-T Rec. H.265 Table 7-6 Default 8x8 Intra & Inter scaling lists (up-right diagonal scan order) */
static const UCHAR kDefaultScaling8x8IntraDiag[64] = {
    16, 16, 16, 16, 16, 16, 16, 16,
    16, 16, 17, 16, 17, 16, 17, 18,
    17, 18, 18, 17, 18, 21, 19, 20,
    21, 20, 19, 21, 24, 22, 22, 24,
    24, 22, 22, 24, 25, 25, 27, 30,
    27, 25, 25, 29, 31, 35, 35, 31,
    29, 36, 41, 44, 41, 36, 47, 54,
    54, 47, 65, 70, 65, 88, 88, 115
};

static const UCHAR kDefaultScaling8x8InterDiag[64] = {
    16, 16, 16, 16, 16, 16, 16, 16,
    16, 16, 17, 17, 17, 17, 17, 18,
    18, 18, 18, 18, 18, 20, 20, 20,
    20, 20, 20, 20, 24, 24, 24, 24,
    24, 24, 24, 24, 25, 25, 25, 25,
    25, 25, 25, 28, 28, 28, 28, 28,
    28, 33, 33, 33, 33, 33, 41, 41,
    41, 41, 54, 54, 54, 71, 71, 91
};

#define VC7_HEVC_CMD_BO_BYTES        (4u * 1024u)
#define VC7_HEVC_PIC_BO_INIT_BYTES   (64u * 1024u)
#define VC7_HEVC_PIC_BO_MAX_BYTES    (512u * 1024u)
#define VC7_HEVC_BS_BO_INIT_BYTES    (1u * 1024u * 1024u)   /* 1 MB/slot x 4 = 4 MB initial */
#define VC7_HEVC_BS_BO_MAX_BYTES     (4u * 1024u * 1024u)   /* 4 MB/slot x 4 = 16 MB max    */
#define VC7_HEVC_SCRATCH_SLICES      16u
#define VC7_HEVC_SCRATCH_PIC_BYTES   (sizeof(VC7_HEVC_PIC_DESC) + (VC7_HEVC_SCRATCH_SLICES - 1u) * sizeof(VC7_HEVC_SLICE_DESC))

typedef struct _VC7_HEVC_RING_SLOT {
    VC7_UMD_BO CmdBo;
    VC7_UMD_BO PicDescBo;
    VC7_UMD_BO BitstreamBo;
    UINT64     RetireFenceValue;
} VC7_HEVC_RING_SLOT;

typedef struct _VC7_HEVC_SURFACE_ENTRY {
    UINT32 AllocSlot;
    UINT32 Subslice;
    BOOL   Valid;
} VC7_HEVC_SURFACE_ENTRY;

typedef struct _VC7_UMD_HEVC_DECODER {
    UINT32                        Magic;
    VC7_UMD_DEVICE               *Dev;
    GUID                          Profile;
    DXGI_FORMAT                   OutputFormat;
    UINT32                        SampleWidth;
    UINT32                        SampleHeight;
    BOOL                          IsMain10;

    /* Per-decoder Node 1 virtual context & monitored fence */
    HANDLE                        hHevcContext;
    D3DKMT_HANDLE                 hHevcFence;
    volatile UINT64              *pHevcFenceCpuVa;
    D3DGPU_VIRTUAL_ADDRESS        HevcFenceGpuVa;
    UINT64                        NextHevcFenceValue;

    /* 4-slot rolling WC ring */
    VC7_HEVC_RING_SLOT            Ring[VC7_UMD_HEVC_RING_SLOTS];
    UINT32                        CurSlot;

    /* DXVA Index7Bits (0..126) -> process-scoped (AllocSlot, Subslice) map */
    VC7_HEVC_SURFACE_ENTRY        SurfaceMap[128];

    /* Per-frame staging accumulated between BeginFrame..SubmitBuffers..EndFrame */
    BOOL                          InFrame;
    VC7_UMD_RESOURCE             *CurOutputRes;
    UINT32                        CurOutputSlice;
    BOOL                          HasPicParams;
    DXVA_PicParams_HEVC           PicParams;
    BOOL                          HasQmatrix;
    DXVA_Qmatrix_HEVC             Qmatrix;
    UINT32                        NumSlices;
    DXVA_Slice_HEVC_Short         Slices[VC7_HEVC_MAX_SLICES];
    UINT8                        *StageBs;
    UINT32                        StageBsCap;
    UINT32                        StageBsBytes;
    const UINT8                  *DirectBsPtr;
    UINT32                        DirectBsBytes;
    UINT64                        ScratchPicDesc[(VC7_HEVC_SCRATCH_PIC_BYTES + 7u) / 8u];
    VC7_HEVC_PIC_DESC            *PicDescBuf;
    UINT32                        PicDescCap;
} VC7_UMD_HEVC_DECODER;

static inline UINT32 AlignUp32(UINT32 Val, UINT32 Align)
{
    return (Val + Align - 1u) & ~(Align - 1u);
}

static inline UINT64 AlignUp64(UINT64 Val, UINT64 Align)
{
    return (Val + Align - 1ull) & ~(Align - 1ull);
}

static inline void HevcWcBarrier(void)
{
    _WriteBarrier();
#if defined(_M_ARM64)
    __dmb(_ARM64_BARRIER_OSHST);
#else
    MemoryBarrier();
#endif
}

static inline BOOL GuidEqual(const GUID *a, const GUID *b)
{
    return (a && b && memcmp(a, b, sizeof(GUID)) == 0) ? TRUE : FALSE;
}

static inline BOOL HasHevcNode1(const VC7_UMD_DEVICE *Dev)
{
    return (Dev && Dev->Magic == VC7_UMD_DEVICE_MAGIC &&
            Dev->Adapter && (Dev->Adapter->Info.FeatureFlags & VC7_FEAT_HEVC_NODE1) != 0u)
               ? TRUE : FALSE;
}

static inline BOOL IsSupportedHevcProfile(const GUID *Guid, BOOL *OutIsMain10)
{
    if (GuidEqual(Guid, &kGuidHevcVldMain)) {
        if (OutIsMain10) *OutIsMain10 = FALSE;
        return TRUE;
    }
    if (GuidEqual(Guid, &kGuidHevcVldMain10)) {
        if (OutIsMain10) *OutIsMain10 = TRUE;
        return TRUE;
    }
    return FALSE;
}

static inline BOOL IsSupportedHevcOutputFormat(BOOL IsMain10, DXGI_FORMAT Format)
{
    if (Format == DXGI_FORMAT_NV12) return TRUE;
    if (IsMain10 && Format == DXGI_FORMAT_P010) return TRUE;
    return FALSE;
}

static inline UINT32 CeilLog2U32(UINT32 v)
{
    if (v <= 1u) return 0u;
    UINT32 bits = 0u;
    UINT32 x = v - 1u;
    while (x > 0u) {
        x >>= 1;
        bits++;
    }
    return bits;
}

static inline INT32 Clip3I32(INT32 lo, INT32 hi, INT32 v)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* ITU-T Rec. H.265 §6.5.3 up-right diagonal scan -> raster order */
static void UnscanDiagToRaster(UCHAR *DstRaster, const UCHAR *SrcDiag, UINT32 N)
{
    UINT32 idx = 0u;
    for (UINT32 d = 0u; d < 2u * N - 1u; ++d) {
        UINT32 x = (d < N) ? 0u : (d - N + 1u);
        UINT32 y = (d < N) ? d  : (N - 1u);
        while (x < N && y < N) {
            DstRaster[y * N + x] = SrcDiag[idx++];
            x++;
            if (y == 0u) break;
            y--;
        }
    }
}

static void FillDefaultScalingMatrix(VC7_HEVC_SCALING_MATRIX *Mat)
{
    for (UINT32 m = 0u; m < 6u; ++m) {
        memset(Mat->ScalingList4x4[m], 16, 16u);
    }
    UCHAR intra8[64], inter8[64];
    UnscanDiagToRaster(intra8, kDefaultScaling8x8IntraDiag, 8u);
    UnscanDiagToRaster(inter8, kDefaultScaling8x8InterDiag, 8u);
    for (UINT32 m = 0u; m < 3u; ++m) {
        memcpy(Mat->ScalingList8x8[m], intra8, 64u);
        memcpy(Mat->ScalingList16x16[m], intra8, 64u);
        Mat->ScalingListDc16x16[m] = 16u;
    }
    for (UINT32 m = 3u; m < 6u; ++m) {
        memcpy(Mat->ScalingList8x8[m], inter8, 64u);
        memcpy(Mat->ScalingList16x16[m], inter8, 64u);
        Mat->ScalingListDc16x16[m] = 16u;
    }
    memcpy(Mat->ScalingList32x32[0], intra8, 64u);
    memcpy(Mat->ScalingList32x32[1], inter8, 64u);
    Mat->ScalingListDc32x32[0] = 16u;
    Mat->ScalingListDc32x32[1] = 16u;
}

static void TranslateQmatrixToRaster(const DXVA_Qmatrix_HEVC *Qm, VC7_HEVC_SCALING_MATRIX *Mat)
{
    for (UINT32 m = 0u; m < 6u; ++m) {
        UnscanDiagToRaster(Mat->ScalingList4x4[m], Qm->ucScalingLists0[m], 4u);
        UnscanDiagToRaster(Mat->ScalingList8x8[m], Qm->ucScalingLists1[m], 8u);
        UnscanDiagToRaster(Mat->ScalingList16x16[m], Qm->ucScalingLists2[m], 8u);
        Mat->ScalingListDc16x16[m] = Qm->ucScalingListDCCoefSizeID2[m];
    }
    for (UINT32 m = 0u; m < 2u; ++m) {
        UnscanDiagToRaster(Mat->ScalingList32x32[m], Qm->ucScalingLists3[m], 8u);
        Mat->ScalingListDc32x32[m] = Qm->ucScalingListDCCoefSizeID3[m];
    }
}

/* =========================================================================
 * Clean-Room ITU-T Rec. H.265 RBSP Bitreader (with 0x00 0x00 0x03 EPB skip)
 * ========================================================================= */

typedef struct _HEVC_RBSP_READER {
    const UINT8 *Data;
    SIZE_T       Len;
    SIZE_T       RawPos;
    UINT32       Zeros;
    UINT8        CurByte;
    UINT32       BitsLeft;
    BOOL         Overflow;
} HEVC_RBSP_READER;

static inline void RbspInit(HEVC_RBSP_READER *Br, const UINT8 *Data, SIZE_T Len)
{
    Br->Data     = Data;
    Br->Len      = Len;
    Br->RawPos   = 0u;
    Br->Zeros    = 0u;
    Br->CurByte  = 0u;
    Br->BitsLeft = 0u;
    Br->Overflow = FALSE;
}

static inline UINT8 RbspNextByte(HEVC_RBSP_READER *Br)
{
    while (Br->RawPos < Br->Len) {
        UINT8 b = Br->Data[Br->RawPos++];
        if (Br->Zeros >= 2u && b == 0x03u) {
            Br->Zeros = 0u;
            continue;
        }
        Br->Zeros = (b == 0x00u) ? (Br->Zeros + 1u) : 0u;
        return b;
    }
    Br->Overflow = TRUE;
    return 0u;
}

static inline UINT32 RbspReadBit(HEVC_RBSP_READER *Br)
{
    if (Br->BitsLeft == 0u) {
        Br->CurByte  = RbspNextByte(Br);
        Br->BitsLeft = 8u;
    }
    Br->BitsLeft--;
    return (UINT32)((Br->CurByte >> Br->BitsLeft) & 1u);
}

static UINT32 RbspReadBits(HEVC_RBSP_READER *Br, UINT32 NumBits)
{
    UINT32 val = 0u;
    while (NumBits > 0u) {
        if (Br->BitsLeft == 0u) {
            Br->CurByte  = RbspNextByte(Br);
            Br->BitsLeft = 8u;
        }
        UINT32 take = (NumBits < Br->BitsLeft) ? NumBits : Br->BitsLeft;
        Br->BitsLeft -= take;
        UINT32 mask = (1u << take) - 1u;
        val = (val << take) | (((UINT32)Br->CurByte >> Br->BitsLeft) & mask);
        NumBits -= take;
    }
    return val;
}

static void RbspSkipBits(HEVC_RBSP_READER *Br, UINT32 NumBits)
{
    while (NumBits > 0u) {
        UINT32 chunk = (NumBits > 32u) ? 32u : NumBits;
        (void)RbspReadBits(Br, chunk);
        NumBits -= chunk;
    }
}

static UINT32 RbspReadUe(HEVC_RBSP_READER *Br)
{
    UINT32 lz = 0u;
    while (lz < 31u && !Br->Overflow && RbspReadBit(Br) == 0u) {
        lz++;
    }
    if (lz == 0u) return 0u;
    UINT32 suffix = RbspReadBits(Br, lz);
    return ((1u << lz) - 1u) + suffix;
}

static INT32 RbspReadSe(HEVC_RBSP_READER *Br)
{
    UINT32 code = RbspReadUe(Br);
    if ((code & 1u) != 0u) {
        return (INT32)((code + 1u) >> 1);
    }
    return -(INT32)(code >> 1);
}

static void RbspByteAlign(HEVC_RBSP_READER *Br)
{
    /* ITU-T §7.3.2.11: alignment_bit_equal_to_one followed by 0..7 zero bits to byte boundary */
    (void)RbspReadBit(Br);
    Br->BitsLeft = 0u;
}

/* =========================================================================
 * Clean-Room ITU-T Rec. H.265 §7.3.6.1 Slice-Segment Header Parser
 * ========================================================================= */

typedef struct _HEVC_PARSED_SLICE_OUT {
    UINT32 NalUnitType;
    BOOL   IsReferencePic;
    BOOL   TemporalMvpEnabled;
    UINT32 CollocatedRefDpbIdx; /* 0..14 or 0xFF */
} HEVC_PARSED_SLICE_OUT;

static BOOL ParseHevcSliceHeader(
    const DXVA_PicParams_HEVC *Pp,
    const UINT8 *NalData,
    UINT32 NalLen,
    UINT32 PicCtbW,
    UINT32 PicCtbH,
    const VC7_HEVC_SLICE_DESC *PrevIndepSlice,
    VC7_HEVC_SLICE_DESC *OutSlice,
    HEVC_PARSED_SLICE_OUT *OutMeta)
{
    if (!Pp || !NalData || NalLen < 3u || !OutSlice || !OutMeta) {
        return FALSE;
    }

    HEVC_RBSP_READER br;
    RbspInit(&br, NalData, NalLen);

    /* 16-bit NAL unit header (§7.3.1.2) */
    (void)RbspReadBit(&br);                       /* forbidden_zero_bit */
    UINT32 nalType = RbspReadBits(&br, 6u);       /* nal_unit_type */
    (void)RbspReadBits(&br, 6u);                  /* nuh_layer_id */
    (void)RbspReadBits(&br, 3u);                  /* nuh_temporal_id_plus1 */

    OutMeta->NalUnitType         = nalType;
    OutMeta->IsReferencePic      = (nalType != 0u && nalType != 2u && nalType != 4u &&
                                    nalType != 6u && nalType != 8u) ? TRUE : FALSE;
    OutMeta->TemporalMvpEnabled  = FALSE;
    OutMeta->CollocatedRefDpbIdx = 0xFFu;

    UINT32 firstSliceInPic = RbspReadBit(&br);
    if (nalType >= 16u && nalType <= 23u) {
        (void)RbspReadBit(&br);                   /* no_output_of_prior_pics_flag */
    }
    (void)RbspReadUe(&br);                        /* slice_pic_parameter_set_id */

    BOOL dependentSlice = FALSE;
    UINT32 sliceSegAddr = 0u;
    if (!firstSliceInPic) {
        if (Pp->dependent_slice_segments_enabled_flag) {
            dependentSlice = (RbspReadBit(&br) != 0u) ? TRUE : FALSE;
        }
        UINT32 picSizeInCtbs = PicCtbW * PicCtbH;
        UINT32 addrBits = CeilLog2U32(picSizeInCtbs);
        if (addrBits > 0u) {
            sliceSegAddr = RbspReadBits(&br, addrBits);
        }
    }

    if (dependentSlice) {
        if (PrevIndepSlice) {
            *OutSlice = *PrevIndepSlice;
        }
        OutSlice->SliceSegmentAddr = sliceSegAddr;
        OutSlice->Flags |= VC7_HEVC_SLICE_FLAG_DEPENDENT;
    } else {
        memset(OutSlice, 0, sizeof(*OutSlice));
        OutSlice->SliceSegmentAddr = sliceSegAddr;

        if (Pp->num_extra_slice_header_bits > 0u) {
            RbspSkipBits(&br, Pp->num_extra_slice_header_bits);
        }

        UINT32 sliceType = RbspReadUe(&br);       /* 0 = B, 1 = P, 2 = I */
        if (sliceType > 2u) {
            return FALSE;
        }
        OutSlice->SliceType = (UCHAR)sliceType;

        if (Pp->output_flag_present_flag) {
            (void)RbspReadBit(&br);               /* pic_output_flag */
        }
        if (Pp->separate_colour_plane_flag) {
            (void)RbspReadBits(&br, 2u);          /* colour_plane_id */
        }

        BOOL sliceTemporalMvp = FALSE;
        if (nalType != 19u && nalType != 20u) {   /* Not IDR_W_RADL / IDR_N_LP */
            UINT32 pocLsbBits = (UINT32)Pp->log2_max_pic_order_cnt_lsb_minus4 + 4u;
            RbspSkipBits(&br, pocLsbBits);        /* slice_pic_order_cnt_lsb */

            UINT32 stRpsSpsFlag = RbspReadBit(&br);
            if (!stRpsSpsFlag) {
                /* Always parse ITU-T §7.3.7 st_ref_pic_set(num_short_term_ref_pic_sets) directly
                 * from the RBSP so slice header alignment never depends on caller-specific
                 * wNumBitsForShortTermRPSInSlice conventions (e.g. inclusive vs exclusive flag bit). */
                UINT32 interPred = (Pp->num_short_term_ref_pic_sets != 0u) ? RbspReadBit(&br) : 0u;
                if (interPred) {
                    (void)RbspReadUe(&br);    /* delta_idx_minus1 */
                    (void)RbspReadBit(&br);   /* delta_rps_sign */
                    (void)RbspReadUe(&br);    /* abs_delta_rps_minus1 */
                    for (UINT32 j = 0u; j <= (UINT32)Pp->ucNumDeltaPocsOfRefRpsIdx && !br.Overflow; ++j) {
                        UINT32 used = RbspReadBit(&br);
                        if (!used) {
                            (void)RbspReadBit(&br); /* use_delta_flag */
                        }
                    }
                } else {
                    UINT32 numNeg = RbspReadUe(&br);
                    UINT32 numPos = RbspReadUe(&br);
                    for (UINT32 j = 0u; j < numNeg && !br.Overflow; ++j) {
                        (void)RbspReadUe(&br);
                        (void)RbspReadBit(&br);
                    }
                    for (UINT32 j = 0u; j < numPos && !br.Overflow; ++j) {
                        (void)RbspReadUe(&br);
                        (void)RbspReadBit(&br);
                    }
                }
            } else if (Pp->num_short_term_ref_pic_sets > 1u) {
                UINT32 idxBits = CeilLog2U32(Pp->num_short_term_ref_pic_sets);
                RbspSkipBits(&br, idxBits);       /* short_term_ref_pic_set_idx */
            }

            if (Pp->long_term_ref_pics_present_flag) {
                UINT32 numLtSps = (Pp->num_long_term_ref_pics_sps > 0u) ? RbspReadUe(&br) : 0u;
                UINT32 numLtPics = RbspReadUe(&br);
                UINT32 totalLt = numLtSps + numLtPics;
                UINT32 ltSpsBits = (Pp->num_long_term_ref_pics_sps > 1u)
                    ? CeilLog2U32(Pp->num_long_term_ref_pics_sps) : 0u;
                for (UINT32 i = 0u; i < totalLt && !br.Overflow; ++i) {
                    if (i < numLtSps) {
                        if (ltSpsBits > 0u) {
                            RbspSkipBits(&br, ltSpsBits);
                        }
                    } else {
                        RbspSkipBits(&br, pocLsbBits);
                        (void)RbspReadBit(&br);   /* used_by_curr_pic_lt_flag */
                    }
                    UINT32 deltaMsbPresent = RbspReadBit(&br);
                    if (deltaMsbPresent) {
                        (void)RbspReadUe(&br);    /* delta_poc_msb_cycle_lt */
                    }
                }
            }

            if (Pp->sps_temporal_mvp_enabled_flag) {
                sliceTemporalMvp = (RbspReadBit(&br) != 0u) ? TRUE : FALSE;
            }
        }

        BOOL saoLuma = FALSE, saoChroma = FALSE;
        if (Pp->sample_adaptive_offset_enabled_flag) {
            saoLuma = (RbspReadBit(&br) != 0u) ? TRUE : FALSE;
            if (Pp->chroma_format_idc != 0u) {
                saoChroma = (RbspReadBit(&br) != 0u) ? TRUE : FALSE;
            }
        }
        if (saoLuma)   OutSlice->Flags |= VC7_HEVC_SLICE_FLAG_SAO_LUMA;
        if (saoChroma) OutSlice->Flags |= VC7_HEVC_SLICE_FLAG_SAO_CHROMA;

        UINT32 numL0 = 0u, numL1 = 0u;
        if (sliceType == 1u || sliceType == 0u) { /* P or B */
            numL0 = (UINT32)Pp->num_ref_idx_l0_default_active_minus1 + 1u;
            numL1 = (sliceType == 0u) ? ((UINT32)Pp->num_ref_idx_l1_default_active_minus1 + 1u) : 0u;

            UINT32 overrideFlag = RbspReadBit(&br);
            if (overrideFlag) {
                numL0 = RbspReadUe(&br) + 1u;
                if (sliceType == 0u) {
                    numL1 = RbspReadUe(&br) + 1u;
                }
            }
            if (numL0 > VC7_HEVC_MAX_SLICE_REFS) numL0 = VC7_HEVC_MAX_SLICE_REFS;
            if (numL1 > VC7_HEVC_MAX_SLICE_REFS) numL1 = VC7_HEVC_MAX_SLICE_REFS;
            OutSlice->NumRefIdxL0Active = (UCHAR)numL0;
            OutSlice->NumRefIdxL1Active = (UCHAR)numL1;

            /* ITU-T §8.3.4 Reference picture list construction */
            UCHAR stBefore[8], stAfter[8], ltCurr[8];
            UINT32 nBefore = 0u, nAfter = 0u, nLt = 0u;
            for (UINT32 i = 0u; i < 8u; ++i) {
                if (Pp->RefPicSetStCurrBefore[i] < 15u) stBefore[nBefore++] = Pp->RefPicSetStCurrBefore[i];
                if (Pp->RefPicSetStCurrAfter[i]  < 15u) stAfter[nAfter++]   = Pp->RefPicSetStCurrAfter[i];
                if (Pp->RefPicSetLtCurr[i]       < 15u) ltCurr[nLt++]       = Pp->RefPicSetLtCurr[i];
            }
            UINT32 numPicTotalCurr = nBefore + nAfter + nLt;

            UCHAR rplTemp0[32];
            UCHAR rplTemp1[32];
            UINT32 tempLen0 = 0u, tempLen1 = 0u;
            if (numPicTotalCurr > 0u) {
                while (tempLen0 < numL0 || tempLen0 < numPicTotalCurr) {
                    for (UINT32 i = 0u; i < nBefore && tempLen0 < 32u; ++i) rplTemp0[tempLen0++] = stBefore[i];
                    for (UINT32 i = 0u; i < nAfter  && tempLen0 < 32u; ++i) rplTemp0[tempLen0++] = stAfter[i];
                    for (UINT32 i = 0u; i < nLt     && tempLen0 < 32u; ++i) rplTemp0[tempLen0++] = ltCurr[i];
                    if (tempLen0 >= 32u) break;
                }
                if (sliceType == 0u) {
                    while (tempLen1 < numL1 || tempLen1 < numPicTotalCurr) {
                        for (UINT32 i = 0u; i < nAfter  && tempLen1 < 32u; ++i) rplTemp1[tempLen1++] = stAfter[i];
                        for (UINT32 i = 0u; i < nBefore && tempLen1 < 32u; ++i) rplTemp1[tempLen1++] = stBefore[i];
                        for (UINT32 i = 0u; i < nLt     && tempLen1 < 32u; ++i) rplTemp1[tempLen1++] = ltCurr[i];
                        if (tempLen1 >= 32u) break;
                    }
                }
            } else {
                memset(rplTemp0, 0, sizeof(rplTemp0));
                memset(rplTemp1, 0, sizeof(rplTemp1));
                tempLen0 = 16u;
                tempLen1 = 16u;
            }

            /* Default unmodified lists */
            for (UINT32 i = 0u; i < numL0; ++i) {
                OutSlice->RefIdxL0[i] = rplTemp0[i];
            }
            for (UINT32 i = 0u; i < numL1; ++i) {
                OutSlice->RefIdxL1[i] = rplTemp1[i];
            }

            /* ITU-T §7.3.6.2 ref_pic_list_modification() */
            if (Pp->lists_modification_present_flag && numPicTotalCurr > 1u) {
                UINT32 entryBits = CeilLog2U32(numPicTotalCurr);
                UINT32 modL0 = RbspReadBit(&br);
                if (modL0) {
                    for (UINT32 i = 0u; i < numL0; ++i) {
                        UINT32 le = RbspReadBits(&br, entryBits);
                        OutSlice->RefIdxL0[i] = (le < tempLen0) ? rplTemp0[le] : rplTemp0[0];
                    }
                }
                if (sliceType == 0u) {
                    UINT32 modL1 = RbspReadBit(&br);
                    if (modL1) {
                        for (UINT32 i = 0u; i < numL1; ++i) {
                            UINT32 le = RbspReadBits(&br, entryBits);
                            OutSlice->RefIdxL1[i] = (le < tempLen1) ? rplTemp1[le] : rplTemp1[0];
                        }
                    }
                }
            }

            if (sliceType == 0u) {
                if (RbspReadBit(&br) != 0u) {
                    OutSlice->Flags |= VC7_HEVC_SLICE_FLAG_MVD_L1_ZERO;
                }
            }
            if (Pp->cabac_init_present_flag) {
                if (RbspReadBit(&br) != 0u) {
                    OutSlice->Flags |= VC7_HEVC_SLICE_FLAG_CABAC_INIT;
                }
            }

            BOOL colFromL0 = TRUE;
            UINT32 colRefIdx = 0u;
            if (sliceTemporalMvp) {
                if (sliceType == 0u) {
                    colFromL0 = (RbspReadBit(&br) != 0u) ? TRUE : FALSE;
                }
                if ((colFromL0 && numL0 > 1u) || (!colFromL0 && numL1 > 1u)) {
                    colRefIdx = RbspReadUe(&br);
                }
                OutMeta->TemporalMvpEnabled = TRUE;
                if (colFromL0) {
                    OutMeta->CollocatedRefDpbIdx = (colRefIdx < numL0) ? OutSlice->RefIdxL0[colRefIdx] : OutSlice->RefIdxL0[0];
                } else {
                    OutMeta->CollocatedRefDpbIdx = (colRefIdx < numL1) ? OutSlice->RefIdxL1[colRefIdx] : OutSlice->RefIdxL1[0];
                }
            }
            if (colFromL0) {
                OutSlice->Flags |= VC7_HEVC_SLICE_FLAG_COLLOCATED_FROM_L0;
            }

            /* ITU-T §7.3.6.3 pred_weight_table() */
            if ((Pp->weighted_pred_flag && sliceType == 1u) ||
                (Pp->weighted_bipred_flag && sliceType == 0u)) {
                OutSlice->Flags |= VC7_HEVC_SLICE_FLAG_WEIGHTED_PRED;
                UINT32 lumaDenom = RbspReadUe(&br);
                if (lumaDenom > 7u) lumaDenom = 7u;
                INT32 chromaDenom = (INT32)lumaDenom;
                if (Pp->chroma_format_idc != 0u) {
                    chromaDenom += RbspReadSe(&br);
                }
                chromaDenom = Clip3I32(0, 7, chromaDenom);
                OutSlice->LumaLog2WeightDenom   = (UCHAR)lumaDenom;
                OutSlice->ChromaLog2WeightDenom = (UCHAR)chromaDenom;

                const INT32 lumaDefW   = (1 << lumaDenom);
                const INT32 chromaDefW = (1 << chromaDenom);

                UCHAR lumaFlag0[VC7_HEVC_MAX_SLICE_REFS] = { 0 };
                UCHAR chrmFlag0[VC7_HEVC_MAX_SLICE_REFS] = { 0 };
                for (UINT32 i = 0u; i < numL0; ++i) lumaFlag0[i] = (UCHAR)RbspReadBit(&br);
                if (Pp->chroma_format_idc != 0u) {
                    for (UINT32 i = 0u; i < numL0; ++i) chrmFlag0[i] = (UCHAR)RbspReadBit(&br);
                }
                for (UINT32 i = 0u; i < numL0; ++i) {
                    VC7_HEVC_WP_ENTRY *wp = &OutSlice->WpL0[i];
                    wp->LumaWeight    = (SHORT)lumaDefW;
                    wp->LumaOffset    = 0;
                    wp->CbWeight      = (SHORT)chromaDefW;
                    wp->CbOffset      = 0;
                    wp->CrWeight      = (SHORT)chromaDefW;
                    wp->CrOffset      = 0;
                    wp->LumaPresent   = lumaFlag0[i];
                    wp->ChromaPresent = chrmFlag0[i];
                    if (lumaFlag0[i]) {
                        INT32 dw = RbspReadSe(&br);
                        INT32 of = RbspReadSe(&br);
                        wp->LumaWeight = (SHORT)(lumaDefW + dw);
                        wp->LumaOffset = (SHORT)of;
                    }
                    if (chrmFlag0[i]) {
                        INT32 dwCb = RbspReadSe(&br);
                        INT32 doCb = RbspReadSe(&br);
                        INT32 wCb  = chromaDefW + dwCb;
                        INT32 oCb  = Clip3I32(-128, 127, doCb - ((128 * wCb) >> chromaDenom) + 128);
                        wp->CbWeight = (SHORT)wCb;
                        wp->CbOffset = (SHORT)oCb;

                        INT32 dwCr = RbspReadSe(&br);
                        INT32 doCr = RbspReadSe(&br);
                        INT32 wCr  = chromaDefW + dwCr;
                        INT32 oCr  = Clip3I32(-128, 127, doCr - ((128 * wCr) >> chromaDenom) + 128);
                        wp->CrWeight = (SHORT)wCr;
                        wp->CrOffset = (SHORT)oCr;
                    }
                }

                if (sliceType == 0u) {
                    UCHAR lumaFlag1[VC7_HEVC_MAX_SLICE_REFS] = { 0 };
                    UCHAR chrmFlag1[VC7_HEVC_MAX_SLICE_REFS] = { 0 };
                    for (UINT32 i = 0u; i < numL1; ++i) lumaFlag1[i] = (UCHAR)RbspReadBit(&br);
                    if (Pp->chroma_format_idc != 0u) {
                        for (UINT32 i = 0u; i < numL1; ++i) chrmFlag1[i] = (UCHAR)RbspReadBit(&br);
                    }
                    for (UINT32 i = 0u; i < numL1; ++i) {
                        VC7_HEVC_WP_ENTRY *wp = &OutSlice->WpL1[i];
                        wp->LumaWeight    = (SHORT)lumaDefW;
                        wp->LumaOffset    = 0;
                        wp->CbWeight      = (SHORT)chromaDefW;
                        wp->CbOffset      = 0;
                        wp->CrWeight      = (SHORT)chromaDefW;
                        wp->CrOffset      = 0;
                        wp->LumaPresent   = lumaFlag1[i];
                        wp->ChromaPresent = chrmFlag1[i];
                        if (lumaFlag1[i]) {
                            INT32 dw = RbspReadSe(&br);
                            INT32 of = RbspReadSe(&br);
                            wp->LumaWeight = (SHORT)(lumaDefW + dw);
                            wp->LumaOffset = (SHORT)of;
                        }
                        if (chrmFlag1[i]) {
                            INT32 dwCb = RbspReadSe(&br);
                            INT32 doCb = RbspReadSe(&br);
                            INT32 wCb  = chromaDefW + dwCb;
                            INT32 oCb  = Clip3I32(-128, 127, doCb - ((128 * wCb) >> chromaDenom) + 128);
                            wp->CbWeight = (SHORT)wCb;
                            wp->CbOffset = (SHORT)oCb;

                            INT32 dwCr = RbspReadSe(&br);
                            INT32 doCr = RbspReadSe(&br);
                            INT32 wCr  = chromaDefW + dwCr;
                            INT32 oCr  = Clip3I32(-128, 127, doCr - ((128 * wCr) >> chromaDenom) + 128);
                            wp->CrWeight = (SHORT)wCr;
                            wp->CrOffset = (SHORT)oCr;
                        }
                    }
                }
            }

            UINT32 fiveMinusMerge = RbspReadUe(&br);
            UINT32 maxMerge = (fiveMinusMerge <= 4u) ? (5u - fiveMinusMerge) : 1u;
            OutSlice->MaxNumMergeCand = (UCHAR)maxMerge;
        } else {
            OutSlice->NumRefIdxL0Active = 0u;
            OutSlice->NumRefIdxL1Active = 0u;
            OutSlice->MaxNumMergeCand   = 0u;
        }

        INT32 sliceQpDelta = RbspReadSe(&br);
        INT32 sliceQpY = 26 + (INT32)Pp->init_qp_minus26 + sliceQpDelta;
        OutSlice->SliceQpY = (CHAR)Clip3I32(-12, 51, sliceQpY);

        INT32 cbQpOff = 0, crQpOff = 0;
        if (Pp->pps_slice_chroma_qp_offsets_present_flag) {
            cbQpOff = RbspReadSe(&br);
            crQpOff = RbspReadSe(&br);
        }
        OutSlice->SliceCbQpOffset = (CHAR)Clip3I32(-12, 12, cbQpOff);
        OutSlice->SliceCrQpOffset = (CHAR)Clip3I32(-12, 12, crQpOff);

        BOOL deblockDisabled = (Pp->pps_deblocking_filter_disabled_flag != 0u) ? TRUE : FALSE;
        INT32 betaOff = Pp->pps_beta_offset_div2;
        INT32 tcOff   = Pp->pps_tc_offset_div2;
        if (Pp->deblocking_filter_override_enabled_flag) {
            if (RbspReadBit(&br) != 0u) {
                deblockDisabled = (RbspReadBit(&br) != 0u) ? TRUE : FALSE;
                if (!deblockDisabled) {
                    betaOff = RbspReadSe(&br);
                    tcOff   = RbspReadSe(&br);
                }
            }
        }
        if (deblockDisabled) {
            OutSlice->Flags |= VC7_HEVC_SLICE_FLAG_DEBLOCK_DISABLED;
        }
        OutSlice->BetaOffsetDiv2 = (CHAR)Clip3I32(-6, 6, betaOff);
        OutSlice->TcOffsetDiv2   = (CHAR)Clip3I32(-6, 6, tcOff);

        BOOL loopAcrossSlices = (Pp->pps_loop_filter_across_slices_enabled_flag != 0u) ? TRUE : FALSE;
        if (Pp->pps_loop_filter_across_slices_enabled_flag &&
            (saoLuma || saoChroma || !deblockDisabled)) {
            loopAcrossSlices = (RbspReadBit(&br) != 0u) ? TRUE : FALSE;
        }
        if (loopAcrossSlices) {
            OutSlice->Flags |= VC7_HEVC_SLICE_FLAG_LOOP_ACROSS_SLICES;
        }
    }

    /* Entry point offsets (present for BOTH independent & dependent slice segments) */
    if (Pp->tiles_enabled_flag || Pp->entropy_coding_sync_enabled_flag) {
        UINT32 numEntryPoints = RbspReadUe(&br);
        if (numEntryPoints > 0u) {
            UINT32 offsetLenMinus1 = RbspReadUe(&br);
            UINT32 entryBits = offsetLenMinus1 + 1u;
            if (entryBits > 32u) return FALSE;
            for (UINT32 i = 0u; i < numEntryPoints && !br.Overflow; ++i) {
                (void)RbspReadBits(&br, entryBits);
            }
        }
    }

    /* Slice segment header extension */
    if (Pp->slice_segment_header_extension_present_flag) {
        UINT32 extLen = RbspReadUe(&br);
        for (UINT32 i = 0u; i < extLen && !br.Overflow; ++i) {
            (void)RbspReadBits(&br, 8u);
        }
    }

    /* byte_alignment() -> exact raw byte offset of CABAC payload */
    RbspByteAlign(&br);
    if (br.Overflow || br.RawPos >= NalLen) {
        return FALSE;
    }

    OutSlice->CabacByteOffset = (ULONG)br.RawPos;
    return TRUE;
}

/* =========================================================================
 * Node 1 Monitored Fence CPU Wait & Ring Helpers
 * ========================================================================= */

static HRESULT WaitHevcFenceValueCpu(
    VC7_UMD_DEVICE *Dev,
    D3DKMT_HANDLE hFence,
    volatile UINT64 *pFenceCpuVa,
    UINT64 TargetValue)
{
    if (!Dev || hFence == 0 || TargetValue == 0ull) {
        return S_OK;
    }
    if (pFenceCpuVa && *pFenceCpuVa >= TargetValue) {
        return S_OK;
    }
    if (Dev->DeviceLost) {
        return D3DDDIERR_DEVICEREMOVED;
    }

    const BOOL trace  = Dev->TraceEnabled;
    const LONGLONG t0 = trace ? Vc7UmdTraceQpcNow() : 0LL;

    /* Spin-poll up to 200 us for micro-frame bursts, then Sleep(1)-poll up to 250 ms before
     * kernel wait so 4K playback stays < 1% decode CPU without registering VidSch wait blocks
     * inside Vc7DpcRoutine; settle 80 us on wakeup so CPU 3 retires DMA_COMPLETED first. */
    if (pFenceCpuVa) {
        LARGE_INTEGER freq, tSpin0, tNow;
        if (QueryPerformanceFrequency(&freq) && freq.QuadPart > 0LL &&
            QueryPerformanceCounter(&tSpin0)) {
            LONGLONG spinTicks   = (freq.QuadPart * 200LL)    / 1000000LL;
            LONGLONG maxTicks    = (freq.QuadPart * 250000LL) / 1000000LL;
            LONGLONG settleTicks = (freq.QuadPart * 80LL)     / 1000000LL;
            if (spinTicks < 1LL) spinTicks = 1LL;
            if (maxTicks < spinTicks) maxTicks = spinTicks;
            if (settleTicks < 1LL) settleTicks = 1LL;
            do {
                if (Dev->DeviceLost) {
                    return D3DDDIERR_DEVICEREMOVED;
                }
                for (UINT32 s = 0u; s < 64u; ++s) {
                    if (*pFenceCpuVa >= TargetValue) {
                        LARGE_INTEGER tDone, tCur;
                        if (QueryPerformanceCounter(&tDone)) {
                            while (QueryPerformanceCounter(&tCur) &&
                                   (tCur.QuadPart - tDone.QuadPart) < settleTicks) {
                                YieldProcessor();
                            }
                        }
                        if (trace) {
                            Vc7UmdTraceAddFenceWaitTicks(Dev, Vc7UmdTraceQpcNow() - t0);
                        }
                        return S_OK;
                    }
                    YieldProcessor();
                }
                if (!QueryPerformanceCounter(&tNow)) break;
                if ((tNow.QuadPart - tSpin0.QuadPart) >= spinTicks) {
                    Vc7UmdYieldShortWait(Dev);
                    if (!QueryPerformanceCounter(&tNow)) break;
                }
            } while ((tNow.QuadPart - tSpin0.QuadPart) < maxTicks);
        }
        if (*pFenceCpuVa >= TargetValue) {
            if (trace) {
                Vc7UmdTraceAddFenceWaitTicks(Dev, Vc7UmdTraceQpcNow() - t0);
            }
            return S_OK;
        }
        if (Dev->DeviceLost) {
            return D3DDDIERR_DEVICEREMOVED;
        }
    }

    if (!Dev->KTCallbacks.pfnWaitForSynchronizationObjectFromCpuCb) {
        return E_FAIL;
    }

    D3DDDICB_WAITFORSYNCHRONIZATIONOBJECTFROMCPU wait;
    memset(&wait, 0, sizeof(wait));
    wait.ObjectCount       = 1;
    wait.ObjectHandleArray = &hFence;
    wait.FenceValueArray   = &TargetValue;
    wait.hAsyncEvent       = NULL;
    HRESULT hrWait = Dev->KTCallbacks.pfnWaitForSynchronizationObjectFromCpuCb(Dev->hRTDevice.handle, &wait);
    if (trace) {
        Vc7UmdTraceAddFenceWaitTicks(Dev, Vc7UmdTraceQpcNow() - t0);
    }
    if (Vc7UmdIsDeviceRemovedHr(hrWait)) {
        Dev->DeviceLost = TRUE;
        return D3DDDIERR_DEVICEREMOVED;
    }
    return hrWait;
}

static BOOL EnsureStageBsCapacity(VC7_UMD_HEVC_DECODER *Dec, UINT32 NeededBytes)
{
    if (NeededBytes <= Dec->StageBsCap && Dec->StageBs != NULL) {
        return TRUE;
    }
    if (NeededBytes == 0u) {
        NeededBytes = 4096u;
    }
    UINT32 newCap = (Dec->StageBsCap > 0u) ? Dec->StageBsCap : (512u * 1024u);
    while (newCap < NeededBytes) {
        if (newCap > (8u * 1024u * 1024u)) {
            newCap = NeededBytes;
            break;
        }
        newCap *= 2u;
    }
    UINT8 *nb = (UINT8 *)HeapAlloc(GetProcessHeap(), 0, (SIZE_T)newCap);
    if (!nb) return FALSE;
    if (Dec->StageBs && Dec->StageBsBytes > 0u) {
        SIZE_T copyBytes = (Dec->StageBsBytes <= newCap) ? (SIZE_T)Dec->StageBsBytes : (SIZE_T)newCap;
        memcpy(nb, Dec->StageBs, copyBytes);
    }
    if (Dec->StageBs) {
        HeapFree(GetProcessHeap(), 0, Dec->StageBs);
    }
    Dec->StageBs    = nb;
    Dec->StageBsCap = newCap;
    return TRUE;
}

static BOOL EnsureSlotBoCapacity(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_BO *Bo,
    UINT32 NeededBytes,
    UINT32 MaxBytes)
{
    if (NeededBytes <= Bo->SizeBytes) {
        return TRUE;
    }
    if (NeededBytes > MaxBytes) {
        return FALSE;
    }
    UINT64 newSize = AlignUp64((UINT64)NeededBytes, 65536ull);
    if (newSize > MaxBytes) newSize = MaxBytes;
    VC7_UMD_BO newBo;
    memset(&newBo, 0, sizeof(newBo));
    if (FAILED(Vc7UmdBoCreate(Dev, newSize, Vc7TierCachedReadback, 0u, TRUE, FALSE, &newBo))) {
        return FALSE;
    }
    Vc7UmdBoDestroy(Dev, Bo);
    *Bo = newBo;
    return TRUE;
}

static const UINT8 *MapDecoderBufferForRead(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_RESOURCE *Res,
    BOOL *OutNeedUnlock)
{
    *OutNeedUnlock = FALSE;
    if (!Res || Res->Magic != VC7_UMD_RESOURCE_MAGIC) {
        return NULL;
    }
    if (Res->DecoderSysBuf != NULL) {
        return Res->DecoderSysBuf;
    }
    if (Res->CbShadow != NULL) {
        return Res->CbShadow;
    }
    if (Res->Bo.Locked && Res->Bo.CpuPtr) {
        return (const UINT8 *)Res->Bo.CpuPtr;
    }
    if (Dev && Res->Bo.hAllocation && Dev->KTCallbacks.pfnLock2Cb) {
        D3DDDICB_LOCK2 lk;
        memset(&lk, 0, sizeof(lk));
        lk.hAllocation = Res->Bo.hAllocation;
        if (SUCCEEDED(Dev->KTCallbacks.pfnLock2Cb(Dev->hRTDevice.handle, &lk)) && lk.pData) {
            Res->Bo.CpuPtr = lk.pData;
            Res->Bo.Locked = TRUE;
            *OutNeedUnlock = TRUE;
            return (const UINT8 *)lk.pData;
        }
    }
    return NULL;
}

static void UnmapDecoderBufferAfterRead(VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res, BOOL NeedUnlock)
{
    if (NeedUnlock && Dev && Res && Res->Bo.Locked && !Res->KeepBoLocked &&
        Res->MapRefCount == 0u && Dev->KTCallbacks.pfnUnlock2Cb) {
        D3DDDICB_UNLOCK2 ulk;
        memset(&ulk, 0, sizeof(ulk));
        ulk.hAllocation = Res->Bo.hAllocation;
        (void)Dev->KTCallbacks.pfnUnlock2Cb(Dev->hRTDevice.handle, &ulk);
        Res->Bo.CpuPtr = NULL;
        Res->Bo.Locked = FALSE;
    }
}

static HRESULT BeginFrameCommon(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_HEVC_DECODER *Dec,
    D3D11_1DDI_HVIDEODECODEROUTPUTVIEW hOutputView)
{
    if (!Dev || Dev->Magic != VC7_UMD_DEVICE_MAGIC ||
        !Dec || Dec->Magic != VC7_UMD_VIDDEC_MAGIC) {
        return E_INVALIDARG;
    }
    VC7_UMD_VDOV *vdov = (VC7_UMD_VDOV *)hOutputView.pDrvPrivate;
    if (!vdov || vdov->Magic != VC7_UMD_VDOV_MAGIC ||
        !vdov->Resource || vdov->Resource->Magic != VC7_UMD_RESOURCE_MAGIC) {
        return E_INVALIDARG;
    }
    VC7_UMD_RESOURCE *outRes = vdov->Resource;
    if (!outRes->IsHevcDpb || outRes->HevcAllocSlot == 0u) {
        return E_INVALIDARG;
    }

    Dec->InFrame        = TRUE;
    Dec->CurOutputRes   = outRes;
    Dec->CurOutputSlice = (vdov->FirstArraySlice < outRes->ArraySize) ? vdov->FirstArraySlice : 0u;
    Dec->HasPicParams   = FALSE;
    Dec->HasQmatrix     = FALSE;
    Dec->NumSlices      = 0u;
    Dec->StageBsBytes   = 0u;
    Dec->DirectBsPtr    = NULL;
    Dec->DirectBsBytes  = 0u;
    return S_OK;
}

static HRESULT SubmitOneDecoderBuffer(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_HEVC_DECODER *Dec,
    D3D10DDI_HRESOURCE hRes,
    D3D11_1DDI_VIDEO_DECODER_BUFFER_TYPE BufType,
    UINT DataOffset,
    UINT DataSize,
    UINT32 BatchBsBase)
{
    if (DataSize == 0u) {
        return S_OK;
    }
    VC7_UMD_RESOURCE *res = (VC7_UMD_RESOURCE *)hRes.pDrvPrivate;
    if (!res || res->Magic != VC7_UMD_RESOURCE_MAGIC) {
        return E_INVALIDARG;
    }
    if ((UINT64)DataOffset + (UINT64)DataSize > res->SizeBytes) {
        if (DataOffset >= res->SizeBytes) return E_INVALIDARG;
        DataSize = (UINT)(res->SizeBytes - DataOffset);
    }

    BOOL needUnlock = FALSE;
    const UINT8 *base = MapDecoderBufferForRead(Dev, res, &needUnlock);
    if (!base) {
        return E_FAIL;
    }
    const UINT8 *ptr = base + DataOffset;
    HRESULT hr = S_OK;

    switch (BufType) {
    case D3D11_1DDI_VIDEO_DECODER_BUFFER_PICTURE_PARAMETERS:
        if (DataSize < sizeof(DXVA_PicParams_HEVC)) {
            hr = E_INVALIDARG;
        } else {
            const DXVA_PicParams_HEVC *inPp = (const DXVA_PicParams_HEVC *)ptr;
            UINT32 log2MinCb  = (UINT32)inPp->log2_min_luma_coding_block_size_minus3 + 3u;
            UINT32 log2MaxCb  = log2MinCb + (UINT32)inPp->log2_diff_max_min_luma_coding_block_size;
            UINT32 log2MinTb  = (UINT32)inPp->log2_min_transform_block_size_minus2 + 2u;
            UINT32 log2MaxTb  = log2MinTb + (UINT32)inPp->log2_diff_max_min_transform_block_size;
            UINT32 picW       = (log2MinCb <= 6u) ? ((UINT32)inPp->PicWidthInMinCbsY  << log2MinCb) : 0u;
            UINT32 picH       = (log2MinCb <= 6u) ? ((UINT32)inPp->PicHeightInMinCbsY << log2MinCb) : 0u;
            UINT32 lumaBits   = (UINT32)inPp->bit_depth_luma_minus8 + 8u;
            UINT32 chromaBits = (UINT32)inPp->bit_depth_chroma_minus8 + 8u;
            if (log2MinCb < 3u || log2MaxCb < 4u || log2MaxCb > 6u ||
                log2MinTb < 2u || log2MaxTb > 5u ||
                picW < 16u || picH < 16u || picW > 4096u || picH > 4096u ||
                (picW & 1u) != 0u || (picH & 1u) != 0u ||
                inPp->chroma_format_idc != 1u ||
                (lumaBits != 8u && lumaBits != 10u) ||
                chromaBits != lumaBits) {
                hr = E_INVALIDARG;
            } else {
                memcpy(&Dec->PicParams, ptr, sizeof(DXVA_PicParams_HEVC));
                Dec->HasPicParams = TRUE;
            }
        }
        break;

    case D3D11_1DDI_VIDEO_DECODER_BUFFER_INVERSE_QUANTIZATION_MATRIX:
        if (DataSize < sizeof(DXVA_Qmatrix_HEVC)) {
            hr = E_INVALIDARG;
        } else {
            memcpy(&Dec->Qmatrix, ptr, sizeof(DXVA_Qmatrix_HEVC));
            Dec->HasQmatrix = TRUE;
        }
        break;

    case D3D11_1DDI_VIDEO_DECODER_BUFFER_SLICE_CONTROL: {
        UINT32 count = DataSize / (UINT32)sizeof(DXVA_Slice_HEVC_Short);
        const DXVA_Slice_HEVC_Short *inSl = (const DXVA_Slice_HEVC_Short *)ptr;
        for (UINT32 i = 0u; i < count && Dec->NumSlices < VC7_HEVC_MAX_SLICES; ++i) {
            DXVA_Slice_HEVC_Short s = inSl[i];
            /* Support multi-chunk SubmitBuffers calls without shifting when BITSTREAM precedes SLICE_CONTROL in the same call */
            s.BSNALunitDataLocation += BatchBsBase;
            Dec->Slices[Dec->NumSlices++] = s;
        }
        break;
    }

    case D3D11_1DDI_VIDEO_DECODER_BUFFER_BITSTREAM: {
        if (res->DecoderSysBuf != NULL && Dec->StageBsBytes == 0u && Dec->DirectBsPtr == NULL) {
            /* Fast zero-staging-copy path for single DecoderSysBuf bitstream submissions */
            Dec->DirectBsPtr   = ptr;
            Dec->DirectBsBytes = DataSize;
        } else {
            if (Dec->DirectBsPtr != NULL) {
                if (!EnsureStageBsCapacity(Dec, Dec->DirectBsBytes + DataSize)) {
                    hr = E_OUTOFMEMORY;
                    break;
                }
                memcpy(Dec->StageBs, Dec->DirectBsPtr, Dec->DirectBsBytes);
                Dec->StageBsBytes  = Dec->DirectBsBytes;
                Dec->DirectBsPtr   = NULL;
                Dec->DirectBsBytes = 0u;
            }
            UINT32 newTotal = Dec->StageBsBytes + DataSize;
            if (!EnsureStageBsCapacity(Dec, newTotal)) {
                hr = E_OUTOFMEMORY;
            } else {
                memcpy(Dec->StageBs + Dec->StageBsBytes, ptr, DataSize);
                Dec->StageBsBytes = newTotal;
            }
        }
        break;
    }

    default:
        break;
    }

    UnmapDecoderBufferAfterRead(Dev, res, needUnlock);
    return hr;
}

static VOID DestroyHevcDecoderInternal(VC7_UMD_DEVICE *Dev, VC7_UMD_HEVC_DECODER *Dec)
{
    if (!Dec) return;

    if (Dev && Dec->hHevcFence != 0 && Dec->NextHevcFenceValue > 0ull) {
        (void)WaitHevcFenceValueCpu(Dev, Dec->hHevcFence, Dec->pHevcFenceCpuVa, Dec->NextHevcFenceValue);
        Sleep(1);
    }

    /* Detach our monitored fence handle from any live HEVC DPB resources on this device */
    if (Dev && Dec->hHevcFence != 0) {
        for (VC7_UMD_RESOURCE *r = Dev->HevcDpbListHead; r != NULL; r = r->HevcDpbNext) {
            if (r->LastHevcFence == Dec->hHevcFence) {
                r->LastHevcContext    = NULL;
                r->LastHevcFence      = 0;
                r->LastHevcFenceCpuVa = NULL;
                r->LastHevcWriteFence = 0ull;
                memset(r->SliceHevcFence, 0, sizeof(r->SliceHevcFence));
            }
        }
    }

    if (Dec->StageBs) {
        HeapFree(GetProcessHeap(), 0, Dec->StageBs);
        Dec->StageBs    = NULL;
        Dec->StageBsCap = 0u;
    }
    if (Dec->PicDescBuf) {
        HeapFree(GetProcessHeap(), 0, Dec->PicDescBuf);
        Dec->PicDescBuf = NULL;
        Dec->PicDescCap = 0u;
    }

    if (Dev) {
        for (UINT32 i = 0u; i < VC7_UMD_HEVC_RING_SLOTS; ++i) {
            Vc7UmdBoDestroy(Dev, &Dec->Ring[i].BitstreamBo);
            Vc7UmdBoDestroy(Dev, &Dec->Ring[i].PicDescBo);
            Vc7UmdBoDestroy(Dev, &Dec->Ring[i].CmdBo);
        }
        if (Dec->hHevcFence != 0 && Dev->KTCallbacks.pfnDestroySynchronizationObjectCb) {
            D3DDDICB_DESTROYSYNCHRONIZATIONOBJECT dso;
            memset(&dso, 0, sizeof(dso));
            dso.hSyncObject = Dec->hHevcFence;
            (void)Dev->KTCallbacks.pfnDestroySynchronizationObjectCb(Dev->hRTDevice.handle, &dso);
            Dec->hHevcFence      = 0;
            Dec->pHevcFenceCpuVa = NULL;
        }
        if (Dec->hHevcContext != NULL && Dev->KTCallbacks.pfnDestroyContextCb) {
            D3DDDICB_DESTROYCONTEXT dc;
            memset(&dc, 0, sizeof(dc));
            dc.hContext = Dec->hHevcContext;
            (void)Dev->KTCallbacks.pfnDestroyContextCb(Dev->hRTDevice.handle, &dc);
            Dec->hHevcContext = NULL;
        }
    }
    Dec->Magic = 0u;
}

} /* anonymous namespace */

/* =========================================================================
 * Public Cross-Engine Fence & Node 0 Detile Window Helpers
 * ========================================================================= */

extern "C" HRESULT Vc7UmdEnsureHevcDetileWindow(VC7_UMD_DEVICE *Dev, UINT64 MinBytes)
{
    if (!Dev || Dev->Magic != VC7_UMD_DEVICE_MAGIC || MinBytes == 0ull) {
        return E_INVALIDARG;
    }
    UINT64 aligned = AlignUp64(MinBytes, 65536ull);
    if (Dev->HevcDetileWinBo.hAllocation != 0 && Dev->HevcDetileWinBo.SizeBytes >= aligned) {
        return S_OK;
    }
    if (Dev->HevcDetileWinBo.hAllocation != 0) {
        (void)Vc7UmdFlushCommandStream(Dev, TRUE);
        Vc7UmdBoDestroy(Dev, &Dev->HevcDetileWinBo);
    }
    /* ZeroInit = TRUE forces synchronous Lock2/Unlock2 so VidMm commits leaf PTEs before
     * DxgkDdiValidateSubmitCommand inspects TargetGpuVa on Frame 0. */
    return Vc7UmdBoCreate(Dev, aligned, Vc7TierWriteCombined, 0u, FALSE, TRUE, &Dev->HevcDetileWinBo);
}

extern "C" HRESULT Vc7UmdWaitHevcFenceOnNode0(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_RESOURCE *Res,
    UINT32 SliceIndex)
{
    if (!Dev || !Res || Res->LastHevcFence == 0) {
        return S_OK;
    }
    if (Dev->KmdHasAsyncHevcSliceGate) {
        /* KMD >= 0.4.12.0 (VC7_DIAG_CAP_HEVC_ASYNC_SLICE_GATE): Vc7CmdHevcDetileBind
         * gates Node 0 execution on per-slice QueuedDecodeSeq completion in DPC. */
        return S_OK;
    }
    UINT64 targetVal = (SliceIndex < VC7_UMD_MAX_HEVC_DPB_SLICES)
        ? Res->SliceHevcFence[SliceIndex]
        : Res->LastHevcWriteFence;
    if (targetVal == 0ull) {
        return S_OK;
    }
    return WaitHevcFenceValueCpu(Dev, Res->LastHevcFence, Res->LastHevcFenceCpuVa, targetVal);
}

extern "C" HRESULT Vc7UmdWaitHevcFenceCpu(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_RESOURCE *Res,
    UINT32 SliceIndex)
{
    if (!Dev || !Res || Res->LastHevcFence == 0) {
        return S_OK;
    }
    UINT64 targetVal = (SliceIndex < VC7_UMD_MAX_HEVC_DPB_SLICES)
        ? Res->SliceHevcFence[SliceIndex]
        : Res->LastHevcWriteFence;
    if (targetVal == 0ull) {
        return S_OK;
    }
    return WaitHevcFenceValueCpu(Dev, Res->LastHevcFence, Res->LastHevcFenceCpuVa, targetVal);
}

extern "C" VOID Vc7UmdQueryHevcDecoderCaps(
    VC7_UMD_DEVICE *Dev,
    D3DWDDM2_0DDI_VIDEO_CAPABILITY_DECODER_CAPS *Caps)
{
    if (!Caps) return;
    BOOL isMain10 = FALSE;
    BOOL cryptoOk = (Caps->pCryptoType == NULL ||
                     GuidEqual(Caps->pCryptoType, &kGuidDxvaNoEncrypt) ||
                     GuidEqual(Caps->pCryptoType, &kGuidNull));
    if (HasHevcNode1(Dev) &&
        IsSupportedHevcProfile(&Caps->DecodeProfile, &isMain10) &&
        cryptoOk &&
        Caps->SampleWidth >= 16u && Caps->SampleWidth <= 4096u &&
        Caps->SampleHeight >= 16u && Caps->SampleHeight <= 4096u &&
        (Caps->SampleWidth & 1u) == 0u && (Caps->SampleHeight & 1u) == 0u) {
        /* 0 == Supported, real-time, no downsampling required */
        Caps->Caps = 0u;
    } else {
        Caps->Caps = D3DWDDM2_0DDI_VIDEO_DECODER_CAP_UNSUPPORTED;
    }
}

/* =========================================================================
 * D3D11VA Video Decoder DDIs
 * ========================================================================= */

extern "C" VOID APIENTRY Vc7HevcGetVideoDecoderProfileCount(D3D10DDI_HDEVICE hDevice, UINT *pCount)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (pCount) {
        *pCount = HasHevcNode1(dev) ? 2u : 0u;
    }
}

extern "C" VOID APIENTRY Vc7HevcGetVideoDecoderProfile(D3D10DDI_HDEVICE hDevice, UINT Index, GUID *pGuid)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!pGuid) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }
    if (!HasHevcNode1(dev)) {
        memset(pGuid, 0, sizeof(*pGuid));
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }
    if (Index == 0u) {
        *pGuid = kGuidHevcVldMain;
    } else if (Index == 1u) {
        *pGuid = kGuidHevcVldMain10;
    } else {
        memset(pGuid, 0, sizeof(*pGuid));
        Vc7UmdSetError(dev, E_INVALIDARG);
    }
}

extern "C" VOID APIENTRY Vc7HevcCheckVideoDecoderFormat(
    D3D10DDI_HDEVICE hDevice, CONST GUID *pGuid, DXGI_FORMAT Format, BOOL *pSupported)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!pSupported) return;
    BOOL isMain10 = FALSE;
    if (HasHevcNode1(dev) && IsSupportedHevcProfile(pGuid, &isMain10) &&
        IsSupportedHevcOutputFormat(isMain10, Format)) {
        *pSupported = TRUE;
    } else {
        *pSupported = FALSE;
    }
}

extern "C" VOID APIENTRY Vc7HevcGetVideoDecoderConfigCount(
    D3D10DDI_HDEVICE hDevice, CONST D3D11_1DDI_VIDEO_DECODER_DESC *pDesc, UINT *pCount)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!pCount) return;
    BOOL isMain10 = FALSE;
    if (HasHevcNode1(dev) && pDesc &&
        IsSupportedHevcProfile(&pDesc->Guid, &isMain10) &&
        IsSupportedHevcOutputFormat(isMain10, pDesc->OutputFormat) &&
        pDesc->SampleWidth >= 16u && pDesc->SampleWidth <= 4096u &&
        pDesc->SampleHeight >= 16u && pDesc->SampleHeight <= 4096u &&
        (pDesc->SampleWidth & 1u) == 0u && (pDesc->SampleHeight & 1u) == 0u) {
        *pCount = 1u;
    } else {
        *pCount = 0u;
    }
}

extern "C" VOID APIENTRY Vc7HevcGetVideoDecoderConfig(
    D3D10DDI_HDEVICE hDevice, CONST D3D11_1DDI_VIDEO_DECODER_DESC *pDesc,
    UINT Index, D3D11_1DDI_VIDEO_DECODER_CONFIG *pConfig)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!pConfig) return;
    memset(pConfig, 0, sizeof(*pConfig));
    BOOL isMain10 = FALSE;
    if (!HasHevcNode1(dev) || !pDesc || Index != 0u ||
        !IsSupportedHevcProfile(&pDesc->Guid, &isMain10) ||
        !IsSupportedHevcOutputFormat(isMain10, pDesc->OutputFormat) ||
        pDesc->SampleWidth < 16u || pDesc->SampleWidth > 4096u ||
        pDesc->SampleHeight < 16u || pDesc->SampleHeight > 4096u ||
        (pDesc->SampleWidth & 1u) != 0u || (pDesc->SampleHeight & 1u) != 0u) {
        return;
    }

    pConfig->guidConfigBitstreamEncryption  = kGuidDxvaNoEncrypt;
    pConfig->guidConfigMBcontrolEncryption  = kGuidDxvaNoEncrypt;
    pConfig->guidConfigResidDiffEncryption  = kGuidDxvaNoEncrypt;
    pConfig->ConfigBitstreamRaw             = 1u; /* DXVA_Slice_HEVC_Short + raw bitstream */
    pConfig->ConfigMBcontrolRasterOrder     = 1u;
    pConfig->ConfigResidDiffHost            = 0u;
    pConfig->ConfigSpatialResid8            = 0u;
    pConfig->ConfigResid8Subtraction        = 0u;
    pConfig->ConfigSpatialHost8or9Clipping  = 0u;
    pConfig->ConfigSpatialResidInterleaved  = 0u;
    pConfig->ConfigIntraResidUnsigned       = 0u;
    pConfig->ConfigResidDiffAccelerator     = 0u;
    pConfig->ConfigHostInverseScan          = 0u;
    pConfig->ConfigSpecificIDCT             = 0u;
    pConfig->Config4GroupedCoefs            = 0u;
    pConfig->ConfigMinRenderTargetBuffCount = 4u;
    pConfig->ConfigDecoderSpecific          = 0u;
}

extern "C" VOID APIENTRY Vc7HevcGetVideoDecoderBufferTypeCount(
    D3D10DDI_HDEVICE hDevice, CONST D3D11_1DDI_VIDEO_DECODER_DESC *pDesc, UINT *pCount)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!pCount) return;
    BOOL isMain10 = FALSE;
    if (HasHevcNode1(dev) && pDesc &&
        IsSupportedHevcProfile(&pDesc->Guid, &isMain10) &&
        IsSupportedHevcOutputFormat(isMain10, pDesc->OutputFormat) &&
        pDesc->SampleWidth >= 16u && pDesc->SampleWidth <= 4096u &&
        pDesc->SampleHeight >= 16u && pDesc->SampleHeight <= 4096u &&
        (pDesc->SampleWidth & 1u) == 0u && (pDesc->SampleHeight & 1u) == 0u) {
        *pCount = 4u;
    } else {
        *pCount = 0u;
    }
}

extern "C" VOID APIENTRY Vc7HevcGetVideoDecoderBufferInfo(
    D3D10DDI_HDEVICE hDevice, CONST D3D11_1DDI_VIDEO_DECODER_DESC *pDesc,
    UINT Index, D3D11_1DDI_VIDEO_DECODER_BUFFER_INFO *pInfo)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!pInfo) return;
    memset(pInfo, 0, sizeof(*pInfo));
    if (!HasHevcNode1(dev) || !pDesc) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }

    switch (Index) {
    case 0u:
        pInfo->Type  = D3D11_1DDI_VIDEO_DECODER_BUFFER_PICTURE_PARAMETERS;
        pInfo->Size  = 256u; /* Covers DXVA_PicParams_HEVC & DXVA_PicParams_HEVC_RangeExt */
        pInfo->Usage = D3D10_DDI_USAGE_DYNAMIC;
        break;
    case 1u:
        pInfo->Type  = D3D11_1DDI_VIDEO_DECODER_BUFFER_INVERSE_QUANTIZATION_MATRIX;
        pInfo->Size  = 1024u; /* Covers sizeof(DXVA_Qmatrix_HEVC) == 1000 */
        pInfo->Usage = D3D10_DDI_USAGE_DYNAMIC;
        break;
    case 2u:
        pInfo->Type  = D3D11_1DDI_VIDEO_DECODER_BUFFER_SLICE_CONTROL;
        pInfo->Size  = 8192u; /* Covers 600+ DXVA_Slice_HEVC_Short entries */
        pInfo->Usage = D3D10_DDI_USAGE_DYNAMIC;
        break;
    case 3u:
        pInfo->Type  = D3D11_1DDI_VIDEO_DECODER_BUFFER_BITSTREAM;
        pInfo->Size  = (pDesc->SampleWidth > 1920u || pDesc->SampleHeight > 1088u)
            ? (4u * 1024u * 1024u)
            : (2u * 1024u * 1024u);
        pInfo->Usage = D3D10_DDI_USAGE_DYNAMIC;
        break;
    default:
        Vc7UmdSetError(dev, E_INVALIDARG);
        break;
    }
}

extern "C" SIZE_T APIENTRY Vc7HevcCalcPrivateVideoDecoderSize(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11_1DDIARG_CREATEVIDEODECODER *pCreate)
{
    (void)hDevice; (void)pCreate;
    return sizeof(VC7_UMD_HEVC_DECODER);
}

extern "C" HRESULT APIENTRY Vc7HevcCreateVideoDecoder(
    D3D10DDI_HDEVICE hDevice, CONST D3D11_1DDIARG_CREATEVIDEODECODER *pCreate,
    D3D11_1DDI_HDECODE hDecode, D3D11_1DDI_HRTDECODE hRTDecode)
{
    (void)hRTDecode;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_HEVC_DECODER *dec = (VC7_UMD_HEVC_DECODER *)hDecode.pDrvPrivate;
    if (!HasHevcNode1(dev) || !dev->RingInitialized || !pCreate || !dec) {
        return E_INVALIDARG;
    }

    BOOL isMain10 = FALSE;
    if (!IsSupportedHevcProfile(&pCreate->Desc.Guid, &isMain10) ||
        !IsSupportedHevcOutputFormat(isMain10, pCreate->Desc.OutputFormat) ||
        pCreate->Desc.SampleWidth < 16u || pCreate->Desc.SampleWidth > 4096u ||
        pCreate->Desc.SampleHeight < 16u || pCreate->Desc.SampleHeight > 4096u ||
        (pCreate->Desc.SampleWidth & 1u) != 0u || (pCreate->Desc.SampleHeight & 1u) != 0u) {
        return E_INVALIDARG;
    }

    memset(dec, 0, sizeof(*dec));
    dec->Magic        = VC7_UMD_VIDDEC_MAGIC;
    dec->Dev          = dev;
    dec->Profile      = pCreate->Desc.Guid;
    dec->OutputFormat = pCreate->Desc.OutputFormat;
    dec->SampleWidth  = pCreate->Desc.SampleWidth;
    dec->SampleHeight = pCreate->Desc.SampleHeight;
    dec->IsMain10     = isMain10;

    /* 1. Lazily create per-decoder Node 1 (BRCM2716) virtual context */
    VC7_CONTEXT_PRIV ctxPriv;
    ctxPriv.Magic      = VC7_CTX_PRIV_MAGIC;
    ctxPriv.Version    = VC7_CTX_PRIV_VERSION;
    ctxPriv.EngineMask = VC7_ENGINE_MASK_HEVC;
    ctxPriv.Flags      = 2u; /* VideoDecodeContext */

    HRESULT hr = E_NOTIMPL;
    if (dev->HasWddm20UMCallbacks && dev->UMCallbacks.pfnCreateContextVirtualCb) {
        D3DWDDM2_0DDICB_CREATECONTEXTVIRTUAL ccv;
        memset(&ccv, 0, sizeof(ccv));
        ccv.NodeOrdinal           = VC7_NODE_HEVC;
        ccv.EngineAffinity        = 1u; /* Engine 0 on Node 1 */
        ccv.ContextTypeFlags      = D3DWDDM2_0DDI_CONTEXTTYPE_VIDEO;
        ccv.pPrivateDriverData    = &ctxPriv;
        ccv.PrivateDriverDataSize = sizeof(ctxPriv);
        hr = dev->UMCallbacks.pfnCreateContextVirtualCb(dev->hRTCoreLayer, &ccv);
        if (SUCCEEDED(hr)) {
            dec->hHevcContext = ccv.hContext;
        }
    } else if (dev->KTCallbacks.pfnCreateContextVirtualCb) {
        D3DDDICB_CREATECONTEXTVIRTUAL ccv;
        memset(&ccv, 0, sizeof(ccv));
        ccv.NodeOrdinal           = VC7_NODE_HEVC;
        ccv.EngineAffinity        = 1u; /* Engine 0 on Node 1 */
        ccv.pPrivateDriverData    = &ctxPriv;
        ccv.PrivateDriverDataSize = sizeof(ctxPriv);
        hr = dev->KTCallbacks.pfnCreateContextVirtualCb(dev->hRTDevice.handle, &ccv);
        if (SUCCEEDED(hr)) {
            dec->hHevcContext = ccv.hContext;
        }
    }
    if (FAILED(hr) || !dec->hHevcContext) {
        DestroyHevcDecoderInternal(dev, dec);
        return FAILED(hr) ? hr : E_FAIL;
    }

    /* 2. Per-decoder Node 1 monitored fence */
    D3DDDICB_CREATESYNCHRONIZATIONOBJECT2 cso;
    memset(&cso, 0, sizeof(cso));
    cso.Info.Type                             = D3DDDI_MONITORED_FENCE;
    cso.Info.MonitoredFence.InitialFenceValue = 0ull;
    cso.Info.MonitoredFence.EngineAffinity    = 0u;
    hr = dev->KTCallbacks.pfnCreateSynchronizationObject2Cb(dev->hRTDevice.handle, &cso);
    if (FAILED(hr) || !cso.hSyncObject) {
        DestroyHevcDecoderInternal(dev, dec);
        return FAILED(hr) ? hr : E_FAIL;
    }
    dec->hHevcFence      = cso.hSyncObject;
    dec->pHevcFenceCpuVa = (volatile UINT64 *)cso.Info.MonitoredFence.FenceValueCPUVirtualAddress;
    dec->HevcFenceGpuVa  = cso.Info.MonitoredFence.FenceValueGPUVirtualAddress;

    /* 3. Rolling 4-slot cached CPU->KMD ring (CmdBo + PicDescBo + BitstreamBo: 4 MB initial -> 16 MB max).
     *    Node 1 KMD snapshots these via Vc7MmuCopyFromGpuVa into contiguous 38-bit DMA memory;
     *    using Vc7TierCachedReadback (MmCached) avoids ~32 MB/s uncached WC CPU reads on 120 Mbps streams. */
    for (UINT32 i = 0u; i < VC7_UMD_HEVC_RING_SLOTS; ++i) {
        hr = Vc7UmdBoCreate(dev, VC7_HEVC_CMD_BO_BYTES, Vc7TierWriteCombined,
                            VC7_ALLOC_FLAG_CONTIGUOUS_40BIT, TRUE, TRUE, &dec->Ring[i].CmdBo);
        if (FAILED(hr)) {
            hr = Vc7UmdBoCreate(dev, VC7_HEVC_CMD_BO_BYTES, Vc7TierCachedReadback, 0u, TRUE, TRUE,
                                &dec->Ring[i].CmdBo);
        }
        if (FAILED(hr)) { DestroyHevcDecoderInternal(dev, dec); return hr; }
        hr = Vc7UmdBoCreate(dev, VC7_HEVC_PIC_BO_INIT_BYTES, Vc7TierWriteCombined,
                            VC7_ALLOC_FLAG_CONTIGUOUS_40BIT, TRUE, FALSE, &dec->Ring[i].PicDescBo);
        if (FAILED(hr)) {
            hr = Vc7UmdBoCreate(dev, VC7_HEVC_PIC_BO_INIT_BYTES, Vc7TierCachedReadback, 0u, TRUE, FALSE,
                                &dec->Ring[i].PicDescBo);
        }
        if (FAILED(hr)) { DestroyHevcDecoderInternal(dev, dec); return hr; }
        hr = Vc7UmdBoCreate(dev, VC7_HEVC_BS_BO_INIT_BYTES, Vc7TierCachedReadback, 0u, TRUE, FALSE,
                            &dec->Ring[i].BitstreamBo);
        if (FAILED(hr)) { DestroyHevcDecoderInternal(dev, dec); return hr; }
    }

    dev->HasHevcDecoder = TRUE;
    return S_OK;
}

extern "C" VOID APIENTRY Vc7HevcDestroyVideoDecoder(D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HDECODE hDecode)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_HEVC_DECODER *dec = (VC7_UMD_HEVC_DECODER *)hDecode.pDrvPrivate;
    if (!dec || dec->Magic != VC7_UMD_VIDDEC_MAGIC) {
        return;
    }
    DestroyHevcDecoderInternal(dev, dec);
}

extern "C" HRESULT APIENTRY Vc7HevcVideoDecoderBeginFrame11_1(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HDECODE hDecode,
    CONST D3D11_1DDIARG_VIDEODECODERBEGINFRAME *pBegin)
{
    if (!pBegin) return E_INVALIDARG;
    return BeginFrameCommon(
        (VC7_UMD_DEVICE *)hDevice.pDrvPrivate,
        (VC7_UMD_HEVC_DECODER *)hDecode.pDrvPrivate,
        pBegin->hOutputView);
}

extern "C" HRESULT APIENTRY Vc7HevcVideoDecoderBeginFrame24Rs4(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HDECODE hDecode,
    CONST D3DWDDM2_4DDIARG_VIDEODECODERBEGINFRAME_RS4_0 *pBegin)
{
    if (!pBegin) return E_INVALIDARG;
    return BeginFrameCommon(
        (VC7_UMD_DEVICE *)hDevice.pDrvPrivate,
        (VC7_UMD_HEVC_DECODER *)hDecode.pDrvPrivate,
        pBegin->hOutputView);
}

extern "C" HRESULT APIENTRY Vc7HevcVideoDecoderBeginFrame24(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HDECODE hDecode,
    CONST D3DWDDM2_4DDIARG_VIDEODECODERBEGINFRAME *pBegin)
{
    if (!pBegin) return E_INVALIDARG;
    return BeginFrameCommon(
        (VC7_UMD_DEVICE *)hDevice.pDrvPrivate,
        (VC7_UMD_HEVC_DECODER *)hDecode.pDrvPrivate,
        pBegin->hOutputView);
}

extern "C" HRESULT APIENTRY Vc7HevcVideoDecoderSubmitBuffers(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HDECODE hDecode,
    UINT BufferCount, CONST D3D11_1DDI_VIDEO_DECODER_BUFFER_DESC *pBufs)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_HEVC_DECODER *dec = (VC7_UMD_HEVC_DECODER *)hDecode.pDrvPrivate;
    if (!dev || !dec || dec->Magic != VC7_UMD_VIDDEC_MAGIC || !dec->InFrame) {
        return E_INVALIDARG;
    }
    if (BufferCount > 0u && !pBufs) return E_INVALIDARG;
    UINT32 batchBsBase = (dec->DirectBsPtr != NULL) ? dec->DirectBsBytes : dec->StageBsBytes;
    for (UINT i = 0u; i < BufferCount; ++i) {
        HRESULT hr = SubmitOneDecoderBuffer(dev, dec, pBufs[i].hResource, pBufs[i].BufferType,
                                            pBufs[i].DataOffset, pBufs[i].DataSize, batchBsBase);
        if (FAILED(hr)) return hr;
    }
    return S_OK;
}

extern "C" HRESULT APIENTRY Vc7HevcVideoDecoderSubmitBuffers1(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HDECODE hDecode,
    UINT BufferCount, CONST D3DWDDM2_0DDI_VIDEO_DECODER_BUFFER_DESC1 *pBufs)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_HEVC_DECODER *dec = (VC7_UMD_HEVC_DECODER *)hDecode.pDrvPrivate;
    if (!dev || !dec || dec->Magic != VC7_UMD_VIDDEC_MAGIC || !dec->InFrame) {
        return E_INVALIDARG;
    }
    if (BufferCount > 0u && !pBufs) return E_INVALIDARG;
    UINT32 batchBsBase = (dec->DirectBsPtr != NULL) ? dec->DirectBsBytes : dec->StageBsBytes;
    for (UINT i = 0u; i < BufferCount; ++i) {
        HRESULT hr = SubmitOneDecoderBuffer(dev, dec, pBufs[i].hResource, pBufs[i].BufferType,
                                            pBufs[i].DataOffset, pBufs[i].DataSize, batchBsBase);
        if (FAILED(hr)) return hr;
    }
    return S_OK;
}

extern "C" HRESULT APIENTRY Vc7HevcVideoDecoderSubmitBuffers2(
    D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HDECODE hDecode,
    UINT BufferCount, CONST D3DWDDM2_4DDI_VIDEO_DECODER_BUFFER_DESC *pBufs)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_HEVC_DECODER *dec = (VC7_UMD_HEVC_DECODER *)hDecode.pDrvPrivate;
    if (!dev || !dec || dec->Magic != VC7_UMD_VIDDEC_MAGIC || !dec->InFrame) {
        return E_INVALIDARG;
    }
    if (BufferCount > 0u && !pBufs) return E_INVALIDARG;
    UINT32 batchBsBase = (dec->DirectBsPtr != NULL) ? dec->DirectBsBytes : dec->StageBsBytes;
    for (UINT i = 0u; i < BufferCount; ++i) {
        HRESULT hr = SubmitOneDecoderBuffer(dev, dec, pBufs[i].hResource, pBufs[i].BufferType,
                                            pBufs[i].DataOffset, pBufs[i].DataSize, batchBsBase);
        if (FAILED(hr)) return hr;
    }
    return S_OK;
}

extern "C" VOID APIENTRY Vc7HevcVideoDecoderEndFrame(D3D10DDI_HDEVICE hDevice, D3D11_1DDI_HDECODE hDecode)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_HEVC_DECODER *dec = (VC7_UMD_HEVC_DECODER *)hDecode.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC ||
        !dec || dec->Magic != VC7_UMD_VIDDEC_MAGIC || !dec->InFrame) {
        return;
    }
    dec->InFrame = FALSE;

    VC7_UMD_RESOURCE *outRes = dec->CurOutputRes;
    UINT32 outSlice = dec->CurOutputSlice;
    const UINT8 *srcBs = (dec->DirectBsPtr != NULL) ? dec->DirectBsPtr : dec->StageBs;
    UINT32 srcBsBytes  = (dec->DirectBsPtr != NULL) ? dec->DirectBsBytes : dec->StageBsBytes;
    if (!outRes || outRes->Magic != VC7_UMD_RESOURCE_MAGIC || !outRes->IsHevcDpb ||
        !dec->HasPicParams || dec->NumSlices == 0u || srcBsBytes == 0u || !srcBs) {
        return;
    }

    const DXVA_PicParams_HEVC *pp = &dec->PicParams;

    /* 1. Register CurrPic.Index7Bits -> (outRes->HevcAllocSlot, outSlice) in DPB map */
    if (pp->CurrPic.bPicEntry != 0xFFu && pp->CurrPic.Index7Bits < 127u) {
        dec->SurfaceMap[pp->CurrPic.Index7Bits].AllocSlot = outRes->HevcAllocSlot;
        dec->SurfaceMap[pp->CurrPic.Index7Bits].Subslice  = outSlice;
        dec->SurfaceMap[pp->CurrPic.Index7Bits].Valid     = TRUE;
    }

    /* 2. Wait for the active ring slot to retire from Node 1 */
    VC7_HEVC_RING_SLOT *slot = &dec->Ring[dec->CurSlot];
    if (slot->RetireFenceValue > 0ull) {
        if (FAILED(WaitHevcFenceValueCpu(dev, dec->hHevcFence, dec->pHevcFenceCpuVa,
                                         slot->RetireFenceValue))) {
            Vc7UmdSetError(dev, E_FAIL);
            return;
        }
    }

    /* 3. Compute exact PicDesc & Bitstream BO requirements and grow lazily if needed */
    UINT32 log2MinCb = (UINT32)pp->log2_min_luma_coding_block_size_minus3 + 3u;
    UINT32 log2MaxCb = log2MinCb + (UINT32)pp->log2_diff_max_min_luma_coding_block_size;
    UINT32 log2MinTb = (UINT32)pp->log2_min_transform_block_size_minus2 + 2u;
    UINT32 log2MaxTb = log2MinTb + (UINT32)pp->log2_diff_max_min_transform_block_size;
    if (log2MinCb < 3u || log2MaxCb < 4u || log2MaxCb > 6u || log2MinTb < 2u || log2MaxTb > 5u) {
        return;
    }

    UINT32 picW = (UINT32)pp->PicWidthInMinCbsY << log2MinCb;
    UINT32 picH = (UINT32)pp->PicHeightInMinCbsY << log2MinCb;
    UINT32 lumaBits   = (UINT32)pp->bit_depth_luma_minus8 + 8u;
    UINT32 chromaBits = (UINT32)pp->bit_depth_chroma_minus8 + 8u;
    if (picW < 16u || picH < 16u || picW > 4096u || picH > 4096u ||
        (picW & 1u) != 0u || (picH & 1u) != 0u ||
        pp->chroma_format_idc != 1u ||
        (lumaBits != 8u && lumaBits != 10u) ||
        chromaBits != lumaBits) {
        return;
    }
    UINT32 ctbSize = 1u << log2MaxCb;
    UINT32 picCtbW = (picW + ctbSize - 1u) / ctbSize;
    UINT32 picCtbH = (picH + ctbSize - 1u) / ctbSize;

    /* Count valid slices and worst-case 64B-aligned bitstream span */
    UINT32 estBsBytes = 64u;
    for (UINT32 i = 0u; i < dec->NumSlices; ++i) {
        estBsBytes += AlignUp32(dec->Slices[i].SliceBytesInBuffer, 64u) + 64u;
    }
    UINT32 picDescBytes = (UINT32)(sizeof(VC7_HEVC_PIC_DESC) +
                                   (SIZE_T)(dec->NumSlices - 1u) * sizeof(VC7_HEVC_SLICE_DESC));

    if (!EnsureSlotBoCapacity(dev, &slot->PicDescBo, picDescBytes, VC7_HEVC_PIC_BO_MAX_BYTES) ||
        !EnsureSlotBoCapacity(dev, &slot->BitstreamBo, estBsBytes, VC7_HEVC_BS_BO_MAX_BYTES)) {
        Vc7UmdSetError(dev, E_OUTOFMEMORY);
        return;
    }

    /* Build PicDesc in embedded decoder scratch (<= 16 slices, zero HeapAlloc) or persistent
     * cached PicDescBuf for multi-slice (> 16) frames (zero per-frame HeapAlloc/HeapFree, zero WC reads!) */
    VC7_HEVC_PIC_DESC *pic = NULL;
    if (dec->NumSlices <= VC7_HEVC_SCRATCH_SLICES &&
        picDescBytes <= (UINT32)sizeof(dec->ScratchPicDesc)) {
        memset(dec->ScratchPicDesc, 0, picDescBytes);
        pic = (VC7_HEVC_PIC_DESC *)dec->ScratchPicDesc;
    } else {
        if (!dec->PicDescBuf || dec->PicDescCap < picDescBytes) {
            UINT32 newCap = (picDescBytes > 65536u) ? AlignUp32(picDescBytes, 65536u) : 65536u;
            VC7_HEVC_PIC_DESC *newBuf = (VC7_HEVC_PIC_DESC *)HeapAlloc(GetProcessHeap(), 0, newCap);
            if (!newBuf) {
                Vc7UmdSetError(dev, E_OUTOFMEMORY);
                return;
            }
            if (dec->PicDescBuf) {
                HeapFree(GetProcessHeap(), 0, dec->PicDescBuf);
            }
            dec->PicDescBuf = newBuf;
            dec->PicDescCap = newCap;
        }
        pic = dec->PicDescBuf;
        memset(pic, 0, picDescBytes);
    }

    pic->Magic     = VC7_HEVC_PIC_DESC_MAGIC;
    pic->Version   = VC7_HEVC_PIC_DESC_VERSION;
    pic->PicWidth  = picW;
    pic->PicHeight = picH;

    pic->Log2MinLumaCbSize               = (UCHAR)log2MinCb;
    pic->Log2MaxLumaCbSize               = (UCHAR)log2MaxCb;
    pic->Log2MinLumaTbSize               = (UCHAR)log2MinTb;
    pic->Log2MaxLumaTbSize               = (UCHAR)log2MaxTb;
    pic->BitDepthLuma                    = (UCHAR)(pp->bit_depth_luma_minus8 + 8u);
    pic->BitDepthChroma                  = (UCHAR)(pp->bit_depth_chroma_minus8 + 8u);
    pic->MaxTransformHierarchyDepthIntra = pp->max_transform_hierarchy_depth_intra;
    pic->MaxTransformHierarchyDepthInter = pp->max_transform_hierarchy_depth_inter;
    if (pp->pcm_enabled_flag) {
        pic->PcmBitDepthLuma   = (UCHAR)(pp->pcm_sample_bit_depth_luma_minus1 + 1u);
        pic->PcmBitDepthChroma = (UCHAR)(pp->pcm_sample_bit_depth_chroma_minus1 + 1u);
        pic->Log2MinPcmCbSize  = (UCHAR)(pp->log2_min_pcm_luma_coding_block_size_minus3 + 3u);
        pic->Log2MaxPcmCbSize  = (UCHAR)(pic->Log2MinPcmCbSize + pp->log2_diff_max_min_pcm_luma_coding_block_size);
    } else {
        pic->PcmBitDepthLuma   = 1u;
        pic->PcmBitDepthChroma = 1u;
        pic->Log2MinPcmCbSize  = 3u;
        pic->Log2MaxPcmCbSize  = 3u;
    }
    pic->Log2MinCuQpDeltaSize = (UCHAR)(pp->cu_qp_delta_enabled_flag
        ? (log2MaxCb - ((pp->diff_cu_qp_delta_depth <= (log2MaxCb - log2MinCb))
                        ? pp->diff_cu_qp_delta_depth : 0u))
        : log2MaxCb);
    pic->PpsCbQpOffset = pp->pps_cb_qp_offset;
    pic->PpsCrQpOffset = pp->pps_cr_qp_offset;
    pic->CurrPoc       = (LONG)pp->CurrPicOrderCntVal;
    pic->CollocatedRefDpbIdx = 0xFFu;

    ULONG picFlags = 0u;
    if (pp->amp_enabled_flag)                      picFlags |= VC7_HEVC_PIC_FLAG_AMP_ENABLED;
    if (pp->pcm_enabled_flag)                      picFlags |= VC7_HEVC_PIC_FLAG_PCM_ENABLED;
    if (pp->scaling_list_enabled_flag)             picFlags |= VC7_HEVC_PIC_FLAG_SCALING_LIST_ENABLED;
    if (pp->strong_intra_smoothing_enabled_flag)   picFlags |= VC7_HEVC_PIC_FLAG_STRONG_INTRA_SMOOTHING;
    if (pp->cu_qp_delta_enabled_flag)              picFlags |= VC7_HEVC_PIC_FLAG_CU_QP_DELTA_ENABLED;
    if (pp->transquant_bypass_enabled_flag)        picFlags |= VC7_HEVC_PIC_FLAG_TRANSQUANT_BYPASS_ENABLED;
    if (pp->transform_skip_enabled_flag)           picFlags |= VC7_HEVC_PIC_FLAG_TRANSFORM_SKIP_ENABLED;
    if (pp->sign_data_hiding_enabled_flag)         picFlags |= VC7_HEVC_PIC_FLAG_SIGN_DATA_HIDING_ENABLED;
    if (pp->constrained_intra_pred_flag)           picFlags |= VC7_HEVC_PIC_FLAG_CONSTRAINED_INTRA_PRED;
    if (pp->tiles_enabled_flag)                    picFlags |= VC7_HEVC_PIC_FLAG_TILES_ENABLED;
    if (pp->entropy_coding_sync_enabled_flag)      picFlags |= VC7_HEVC_PIC_FLAG_ENTROPY_CODING_SYNC;
    if (pp->loop_filter_across_tiles_enabled_flag) picFlags |= VC7_HEVC_PIC_FLAG_LOOP_FILTER_ACROSS_TILES;

    /* 4. Tiles geometry (ITU-T Eq. 6-3 / 6-4) */
    if (pp->tiles_enabled_flag) {
        UINT32 nCols = (UINT32)pp->num_tile_columns_minus1 + 1u;
        UINT32 nRows = (UINT32)pp->num_tile_rows_minus1 + 1u;
        if (nCols > VC7_HEVC_MAX_TILE_COLS) nCols = VC7_HEVC_MAX_TILE_COLS;
        if (nRows > VC7_HEVC_MAX_TILE_ROWS) nRows = VC7_HEVC_MAX_TILE_ROWS;
        pic->NumTileColumns = (UCHAR)nCols;
        pic->NumTileRows    = (UCHAR)nRows;

        if (pp->uniform_spacing_flag) {
            for (UINT32 i = 0u; i < nCols; ++i) {
                pic->TileColWidthCtb[i] = (USHORT)(((i + 1u) * picCtbW) / nCols - (i * picCtbW) / nCols);
            }
            for (UINT32 j = 0u; j < nRows; ++j) {
                pic->TileRowHeightCtb[j] = (USHORT)(((j + 1u) * picCtbH) / nRows - (j * picCtbH) / nRows);
            }
        } else {
            UINT32 sumW = 0u;
            for (UINT32 i = 0u; i + 1u < nCols; ++i) {
                UINT32 w = (UINT32)pp->column_width_minus1[i] + 1u;
                pic->TileColWidthCtb[i] = (USHORT)w;
                sumW += w;
            }
            pic->TileColWidthCtb[nCols - 1u] = (USHORT)((picCtbW > sumW) ? (picCtbW - sumW) : 1u);

            UINT32 sumH = 0u;
            for (UINT32 j = 0u; j + 1u < nRows; ++j) {
                UINT32 h = (UINT32)pp->row_height_minus1[j] + 1u;
                pic->TileRowHeightCtb[j] = (USHORT)h;
                sumH += h;
            }
            pic->TileRowHeightCtb[nRows - 1u] = (USHORT)((picCtbH > sumH) ? (picCtbH - sumH) : 1u);
        }
    } else {
        pic->NumTileColumns      = 1u;
        pic->NumTileRows         = 1u;
        pic->TileColWidthCtb[0]  = (USHORT)picCtbW;
        pic->TileRowHeightCtb[0] = (USHORT)picCtbH;
    }

    /* 5. DPB Reference Table (15 slots from DXVA_PicParams_HEVC.RefPicList[0..14]) */
    for (UINT32 i = 0u; i < 15u; ++i) {
        if (pp->RefPicList[i].bPicEntry == 0xFFu) {
            continue;
        }
        UINT32 idx7 = pp->RefPicList[i].Index7Bits;
        UINT32 refSlot = 0u, refSub = 0u;
        BOOL found = FALSE;
        if (idx7 < 127u && dec->SurfaceMap[idx7].Valid) {
            refSlot = dec->SurfaceMap[idx7].AllocSlot;
            refSub  = dec->SurfaceMap[idx7].Subslice;
            found   = TRUE;
        } else if (idx7 < outRes->ArraySize) {
            refSlot = outRes->HevcAllocSlot;
            refSub  = idx7;
            found   = TRUE;
        }
        if (found && refSlot != 0u) {
            pic->DpbRefs[i].AllocSlot = refSlot;
            pic->DpbRefs[i].Subslice  = refSub;
            pic->DpbRefs[i].Poc       = (LONG)pp->PicOrderCntValList[i];
            pic->DpbRefs[i].Flags     = VC7_HEVC_REF_FLAG_VALID |
                                        (pp->RefPicList[i].AssociatedFlag ? VC7_HEVC_REF_FLAG_LONG_TERM : 0u);
        }
    }

    /* 6. Scaling Lists (un-scan diagonal -> raster, or ITU-T Table 7-5/7-6 defaults) */
    if (pp->scaling_list_enabled_flag) {
        if (dec->HasQmatrix) {
            TranslateQmatrixToRaster(&dec->Qmatrix, &pic->ScalingMatrix);
        } else {
            FillDefaultScalingMatrix(&pic->ScalingMatrix);
        }
    }

    /* 7. Copy slice NAL payloads (start-code stripped, 64B-aligned) & parse RBSP slice headers */
    UINT8 *bsDst = (UINT8 *)slot->BitstreamBo.CpuPtr;
    UINT32 bsWritePos = 0u;
    UINT32 validSlices = 0u;
    BOOL anyRefPic = FALSE;
    BOOL anyTemporalMvp = FALSE;
    UINT32 colDpbIdx = 0xFFu;
    const VC7_HEVC_SLICE_DESC *lastIndep = NULL;

    for (UINT32 si = 0u; si < dec->NumSlices; ++si) {
        const DXVA_Slice_HEVC_Short *sh = &dec->Slices[si];
        if (sh->SliceBytesInBuffer == 0u ||
            sh->BSNALunitDataLocation >= srcBsBytes) {
            continue;
        }
        UINT32 avail = srcBsBytes - sh->BSNALunitDataLocation;
        UINT32 rawLen = (sh->SliceBytesInBuffer <= avail) ? sh->SliceBytesInBuffer : avail;
        const UINT8 *nalPtr = srcBs + sh->BSNALunitDataLocation;

        /* Strip optional Annex-B start code (00 00 00 01 or 00 00 01) */
        if (rawLen >= 4u && nalPtr[0] == 0u && nalPtr[1] == 0u && nalPtr[2] == 0u && nalPtr[3] == 1u) {
            nalPtr += 4u;
            rawLen -= 4u;
        } else if (rawLen >= 3u && nalPtr[0] == 0u && nalPtr[1] == 0u && nalPtr[2] == 1u) {
            nalPtr += 3u;
            rawLen -= 3u;
        }
        if (rawLen < 3u) {
            continue;
        }

        VC7_HEVC_SLICE_DESC *dstSl = &pic->Slices[validSlices];
        HEVC_PARSED_SLICE_OUT meta;
        if (!ParseHevcSliceHeader(pp, nalPtr, rawLen, picCtbW, picCtbH, lastIndep, dstSl, &meta)) {
            Vc7UmdSetError(dev, E_FAIL);
            return;
        }

        /* Ensure every active L0/L1 ref slot points to a valid DPB entry (graceful seek fallback) */
        for (UINT32 r = 0u; r < dstSl->NumRefIdxL0Active; ++r) {
            UINT32 di = dstSl->RefIdxL0[r];
            if (di >= 15u || (pic->DpbRefs[di].Flags & VC7_HEVC_REF_FLAG_VALID) == 0u) {
                pic->DpbRefs[0].AllocSlot = outRes->HevcAllocSlot;
                pic->DpbRefs[0].Subslice  = outSlice;
                pic->DpbRefs[0].Flags    |= VC7_HEVC_REF_FLAG_VALID;
                dstSl->RefIdxL0[r] = 0u;
            }
        }
        for (UINT32 r = 0u; r < dstSl->NumRefIdxL1Active; ++r) {
            UINT32 di = dstSl->RefIdxL1[r];
            if (di >= 15u || (pic->DpbRefs[di].Flags & VC7_HEVC_REF_FLAG_VALID) == 0u) {
                pic->DpbRefs[0].AllocSlot = outRes->HevcAllocSlot;
                pic->DpbRefs[0].Subslice  = outSlice;
                pic->DpbRefs[0].Flags    |= VC7_HEVC_REF_FLAG_VALID;
                dstSl->RefIdxL1[r] = 0u;
            }
        }

        /* Node 1 KMD folds (cabacPhys & ~63ULL) into HEVC_P1_BS_BASE (0x0040) and passes
         * (cabacPhys & 63ULL) in HEVC_P1_BS_CTRL[5:0] (0x0048), so pass full CabacByteOffset >= 2 intact. */
        bsWritePos = AlignUp32(bsWritePos, 64u);
        if ((UINT64)bsWritePos + (UINT64)rawLen + 64ull > slot->BitstreamBo.SizeBytes) {
            Vc7UmdSetError(dev, E_OUTOFMEMORY);
            return;
        }

        memcpy(bsDst + bsWritePos, nalPtr, rawLen);
        memset(bsDst + bsWritePos + rawLen, 0, 64u);

        dstSl->BitstreamOffset = bsWritePos;
        dstSl->BitstreamLength = rawLen;
        bsWritePos += rawLen;

        if ((dstSl->Flags & VC7_HEVC_SLICE_FLAG_DEPENDENT) == 0u) {
            lastIndep = dstSl;
        }
        if (meta.IsReferencePic) {
            anyRefPic = TRUE;
        }
        if (meta.TemporalMvpEnabled && meta.CollocatedRefDpbIdx < 15u &&
            (pic->DpbRefs[meta.CollocatedRefDpbIdx].Flags & VC7_HEVC_REF_FLAG_VALID) != 0u) {
            anyTemporalMvp = TRUE;
            colDpbIdx      = meta.CollocatedRefDpbIdx;
        }
        validSlices++;
    }

    if (validSlices == 0u) {
        return;
    }

    if (anyRefPic) {
        picFlags |= VC7_HEVC_PIC_FLAG_IS_REFERENCE;
    }
    if (anyTemporalMvp && colDpbIdx < 15u) {
        picFlags |= VC7_HEVC_PIC_FLAG_TEMPORAL_MVP_ENABLED;
        pic->CollocatedRefDpbIdx = (UCHAR)colDpbIdx;
    } else {
        pic->CollocatedRefDpbIdx = 0xFFu;
    }

    UINT32 finalPicDescBytes = (UINT32)(sizeof(VC7_HEVC_PIC_DESC) +
                                        (SIZE_T)(validSlices - 1u) * sizeof(VC7_HEVC_SLICE_DESC));
    pic->PicFlags   = picFlags;
    pic->SliceCount = validSlices;
    pic->TotalBytes = finalPicDescBytes;

    memcpy(slot->PicDescBo.CpuPtr, pic, finalPicDescBytes);

    /* 8. Emit Vc7CmdHevcDecode on Node 1 & signal per-decoder monitored fence */
    VC7_CMD_STREAM_HEADER *hdr = (VC7_CMD_STREAM_HEADER *)slot->CmdBo.CpuPtr;
    VC7_CMD_PACKET *pkt = (VC7_CMD_PACKET *)((UINT8 *)slot->CmdBo.CpuPtr + sizeof(VC7_CMD_STREAM_HEADER));
    hdr->Magic       = VC7_CMD_STREAM_MAGIC;
    hdr->Version     = VC7_CMD_STREAM_VERSION;
    hdr->PacketCount = 1u;
    hdr->TotalBytes  = sizeof(VC7_CMD_STREAM_HEADER) + sizeof(VC7_CMD_PACKET);

    UINT32 finalBsBytes = AlignUp32(bsWritePos + 64u, 64u);
    if (finalBsBytes > (UINT32)slot->BitstreamBo.SizeBytes) {
        finalBsBytes = (UINT32)slot->BitstreamBo.SizeBytes;
    }

    memset(pkt, 0, sizeof(*pkt));
    pkt->Opcode                       = Vc7CmdHevcDecode;
    pkt->Flags                        = 0u;
    pkt->SizeBytes                    = sizeof(VC7_CMD_PACKET);
    pkt->u.HevcDecode.PicDescGpuVa    = slot->PicDescBo.GpuVa;
    pkt->u.HevcDecode.BitstreamGpuVa  = slot->BitstreamBo.GpuVa;
    pkt->u.HevcDecode.BitstreamBytes  = finalBsBytes;
    pkt->u.HevcDecode.PicDescBytes    = finalPicDescBytes;
    pkt->u.HevcDecode.OutputAllocSlot = outRes->HevcAllocSlot;
    pkt->u.HevcDecode.OutputSubslice  = outSlice;

    /* Mandatory _CCA=0 WC store-buffer drain before Node 1 KMD/BRCM2716 fetch */
    HevcWcBarrier();

    if (!dev->KTCallbacks.pfnSubmitCommandCb ||
        !dev->KTCallbacks.pfnSignalSynchronizationObjectFromGpu2Cb) {
        Vc7UmdSetError(dev, E_NOTIMPL);
        return;
    }

    D3DDDICB_SUBMITCOMMAND sub;
    memset(&sub, 0, sizeof(sub));
    sub.Commands              = slot->CmdBo.GpuVa;
    sub.CommandLength         = hdr->TotalBytes;
    sub.BroadcastContextCount = 1u;
    sub.BroadcastContext[0]   = dec->hHevcContext;

    HRESULT hr = dev->KTCallbacks.pfnSubmitCommandCb(dev->hRTDevice.handle, &sub);
    if (FAILED(hr)) {
        Vc7UmdSetError(dev, (hr == D3DDDIERR_DEVICEREMOVED) ? hr : E_OUTOFMEMORY);
        return;
    }
    if (dev->TraceEnabled) {
        Vc7UmdTraceAddJobFlushes(dev, 1u);
    }

    UINT64 fenceVal = ++dec->NextHevcFenceValue;
    slot->RetireFenceValue = fenceVal;

    D3DDDICB_SIGNALSYNCHRONIZATIONOBJECTFROMGPU2 sig;
    memset(&sig, 0, sizeof(sig));
    sig.ObjectCount              = 1u;
    sig.ObjectHandleArray        = &dec->hHevcFence;
    sig.BroadcastContextCount    = 1u;
    sig.BroadcastContextArray    = &dec->hHevcContext;
    sig.MonitoredFenceValueArray = &fenceVal;

    hr = dev->KTCallbacks.pfnSignalSynchronizationObjectFromGpu2Cb(dev->hRTDevice.handle, &sig);
    if (FAILED(hr)) {
        Vc7UmdSetError(dev, (hr == D3DDDIERR_DEVICEREMOVED) ? hr : E_OUTOFMEMORY);
        return;
    }

    /* Record cross-engine fence & bump slice generation on target DPB resource */
    outRes->LastHevcContext    = dec->hHevcContext;
    outRes->LastHevcFence      = dec->hHevcFence;
    outRes->LastHevcFenceCpuVa = dec->pHevcFenceCpuVa;
    outRes->LastHevcWriteFence = fenceVal;
    if (outSlice < VC7_UMD_MAX_HEVC_DPB_SLICES) {
        outRes->SliceHevcFence[outSlice] = fenceVal;
        outRes->SliceWriteGen[outSlice]++;
    }
    if (outRes->ShadowUifCachedSlice == outSlice) {
        outRes->ShadowUifCachedSlice = 0xFFFFFFFFu;
    }
    dev->DirtyFlags |= VC7_DIRTY_SRV;

    dec->CurSlot = (dec->CurSlot + 1u) & (VC7_UMD_HEVC_RING_SLOTS - 1u);

    if (!dev->KmdHasAsyncHevcSliceGate) {
        /* Fallback when loaded against <= 0.4.11.0 vc7km.sys without QueuedDecodeSeq gating:
         * retire Phase-2 DRAM reconstruction on cross-process shared surfaces before returning. */
        const UINT kCrossProcShareMask =
            D3D10_DDI_RESOURCE_MISC_SHARED | 0x100u | 0x800u | 0x1000u | 0x2000u;
        if ((outRes->MiscFlags & kCrossProcShareMask) != 0u) {
            (void)WaitHevcFenceValueCpu(dev, dec->hHevcFence, dec->pHevcFenceCpuVa, fenceVal);
        }
    }
}
