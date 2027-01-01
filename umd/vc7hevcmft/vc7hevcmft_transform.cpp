/*
 * RasPutWin - VideoCore VII Hardware HEVC Media Foundation Transform
 *
 * Clean-room Room B implementation strictly from:
 *   - ITU-T Rec. H.265 (08/2021) §7.3.2, §7.3.3, §7.3.4, §7.3.6, §7.3.7, §8.3.1, §8.3.2, §C.5.2.2
 *   - ISO/IEC 14496-15 §8.3.3.1.2 (HEVCDecoderConfigurationRecord / hvcC)
 *   - Microsoft WDK 10.0.26100.0 (mftransform.h, mfapi.h, mfidl.h, dxva.h, evr.h)
 *   - umd/vc7umd11/vc7umd_hevc_dec.cpp (DXVA_PicParams_HEVC / DXVA_Slice_HEVC_Short contract)
 *
 * Implements an Asynchronous D3D11-Aware Hardware Decoder IMFTransform:
 *   - Input:  MFVideoFormat_HEVC (Annex-B) & MFVideoFormat_HEVC_ES (hvcC / length-prefixed)
 *   - Output: MFVideoFormat_NV12 (Main 8-bit) & MFVideoFormat_P010 (Main 10 10-bit)
 *   - Zero-copy GPU Texture2DArray DPB slices wrapped via MFCreateVideoSampleFromSurface +
 *     MFCreateDXGISurfaceBuffer + IMFTrackedSample slice lifecycle tracking.
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: MIT
 */

#include "vc7hevcmft.h"
#include <new>
#include <string.h>

#ifndef MF_E_DXGI_NEW_VIDEO_DEVICE
#define MF_E_DXGI_NEW_VIDEO_DEVICE ((HRESULT)0x80041000L)
#endif

namespace {

/* Exact WDK dxva.h decoder profile GUIDs */
static const GUID kGuidHevcVldMain = {
    0x5b11d51bu, 0x2f4cu, 0x4452u,
    { 0xbcu, 0xc3u, 0x09u, 0xf2u, 0xa1u, 0x16u, 0x0cu, 0xc0u }
};

static const GUID kGuidHevcVldMain10 = {
    0x107af0e0u, 0xef1au, 0x4d19u,
    { 0xabu, 0xa8u, 0x67u, 0xa1u, 0x63u, 0x07u, 0x3du, 0x13u }
};

/* ITU-T Rec. H.265 Table 7-6 Default 8x8 Intra & Inter scaling lists (up-right diagonal scan) */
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

#define VC7_MFT_MAX_DPB_POOL        28u
#define VC7_MFT_MAX_READY_QUEUE     64u
#define VC7_MFT_MAX_FRAME_SLICES    600u
#define VC7_MFT_MAX_NALUS_PER_AU    664u
#define VC7_MFT_MAX_MARKERS         16u

static inline BOOL IsMftDeviceLostHr(HRESULT Hr)
{
    return (Hr == (HRESULT)0x887A0005L /* DXGI_ERROR_DEVICE_REMOVED */ ||
            Hr == (HRESULT)0x887A0006L /* DXGI_ERROR_DEVICE_HUNG */ ||
            Hr == (HRESULT)0x887A0007L /* DXGI_ERROR_DEVICE_RESET */ ||
            Hr == (HRESULT)0x887A0020L /* DXGI_ERROR_DRIVER_INTERNAL_ERROR */ ||
            Hr == (HRESULT)0x88760870L /* D3DDDIERR_DEVICEREMOVED */ ||
            Hr == MF_E_DXGI_NEW_VIDEO_DEVICE) ? TRUE : FALSE;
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

static BOOL IsVc7AdapterDesc(const DXGI_ADAPTER_DESC *Desc)
{
    if (!Desc) return FALSE;
    if (Desc->VendorId == 0x14E4u ||
        Desc->VendorId == 0x4252434Du ||
        Desc->VendorId == 0x4D435242u) {
        return TRUE;
    }
    if (wcsstr(Desc->Description, L"VideoCore") != NULL ||
        wcsstr(Desc->Description, L"RasPutWin") != NULL ||
        wcsstr(Desc->Description, L"BCM2712") != NULL ||
        wcsstr(Desc->Description, L"BRCM2720") != NULL) {
        return TRUE;
    }
    return FALSE;
}

static BOOL VerifyVc7D3d11Device(ID3D11Device *Dev)
{
    if (!Dev) return FALSE;

    IDXGIDevice *dxgiDev = NULL;
    if (FAILED(Dev->QueryInterface(__uuidof(IDXGIDevice), (void **)&dxgiDev)) || !dxgiDev) {
        return FALSE;
    }

    IDXGIAdapter *adapter = NULL;
    HRESULT hr = dxgiDev->GetAdapter(&adapter);
    dxgiDev->Release();
    if (FAILED(hr) || !adapter) {
        return FALSE;
    }

    DXGI_ADAPTER_DESC desc;
    memset(&desc, 0, sizeof(desc));
    hr = adapter->GetDesc(&desc);

    IDXGIAdapter1 *adapter1 = NULL;
    BOOL isSoftware = FALSE;
    if (SUCCEEDED(adapter->QueryInterface(__uuidof(IDXGIAdapter1), (void **)&adapter1)) && adapter1) {
        DXGI_ADAPTER_DESC1 desc1;
        if (SUCCEEDED(adapter1->GetDesc1(&desc1))) {
            isSoftware = ((desc1.Flags & DXGI_ADAPTER_FLAG_SOFTWARE) != 0u) ? TRUE : FALSE;
        }
        adapter1->Release();
    }
    adapter->Release();

    if (FAILED(hr) || isSoftware || !IsVc7AdapterDesc(&desc)) {
        return FALSE;
    }

    ID3D11VideoDevice *vdev = NULL;
    if (FAILED(Dev->QueryInterface(__uuidof(ID3D11VideoDevice), (void **)&vdev)) || !vdev) {
        return FALSE;
    }
    UINT profCount = vdev->GetVideoDecoderProfileCount();
    vdev->Release();
    return (profCount > 0u) ? TRUE : FALSE;
}

/* =========================================================================
 * Clean-Room ITU-T Rec. H.265 RBSP Bitreader (with 0x00 0x00 0x03 EPB skip)
 * ========================================================================= */

struct HevcRbspReader {
    const UINT8 *Data;
    SIZE_T       Len;
    SIZE_T       RawPos;
    UINT32       Zeros;
    UINT8        CurByte;
    UINT32       BitsLeft;
    BOOL         Overflow;
};

static inline void RbspInit(HevcRbspReader *Br, const UINT8 *Data, SIZE_T Len)
{
    Br->Data     = Data;
    Br->Len      = Len;
    Br->RawPos   = 0u;
    Br->Zeros    = 0u;
    Br->CurByte  = 0u;
    Br->BitsLeft = 0u;
    Br->Overflow = FALSE;
}

static inline UINT8 RbspNextByte(HevcRbspReader *Br)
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

static inline UINT32 RbspReadBit(HevcRbspReader *Br)
{
    if (Br->BitsLeft == 0u) {
        Br->CurByte  = RbspNextByte(Br);
        Br->BitsLeft = 8u;
    }
    Br->BitsLeft--;
    return (UINT32)((Br->CurByte >> Br->BitsLeft) & 1u);
}

static UINT32 RbspReadBits(HevcRbspReader *Br, UINT32 NumBits)
{
    UINT32 val = 0u;
    while (NumBits > 0u) {
        if (Br->BitsLeft == 0u) {
            Br->CurByte  = RbspNextByte(Br);
            Br->BitsLeft = 8u;
        }
        UINT32 take = (NumBits < Br->BitsLeft) ? NumBits : Br->BitsLeft;
        Br->BitsLeft -= take;
        UINT32 mask = (take == 32u) ? 0xFFFFFFFFu : ((1u << take) - 1u);
        val = (val << take) | (((UINT32)Br->CurByte >> Br->BitsLeft) & mask);
        NumBits -= take;
    }
    return val;
}

static void RbspSkipBits(HevcRbspReader *Br, UINT32 NumBits)
{
    while (NumBits > 0u && !Br->Overflow) {
        UINT32 chunk = (NumBits > 24u) ? 24u : NumBits;
        (void)RbspReadBits(Br, chunk);
        NumBits -= chunk;
    }
}

static UINT32 RbspReadUe(HevcRbspReader *Br)
{
    UINT32 lz = 0u;
    while (lz < 31u && !Br->Overflow && RbspReadBit(Br) == 0u) {
        lz++;
    }
    if (lz == 0u) return 0u;
    UINT32 suffix = RbspReadBits(Br, lz);
    return ((1u << lz) - 1u) + suffix;
}

static INT32 RbspReadSe(HevcRbspReader *Br)
{
    UINT32 code = RbspReadUe(Br);
    if ((code & 1u) != 0u) {
        return (INT32)((code + 1u) >> 1);
    }
    return -(INT32)(code >> 1);
}

/* =========================================================================
 * Clean-Room ITU-T Rec. H.265 Parameter Sets (VPS / SPS / PPS / RPS / QMatrix)
 * ========================================================================= */

struct HevcShortTermRps {
    UINT32 NumNegativePics;
    UINT32 NumPositivePics;
    UINT32 NumDeltaPocs;
    INT32  DeltaPocS0[16];
    UCHAR  UsedByCurrPicS0[16];
    INT32  DeltaPocS1[16];
    UCHAR  UsedByCurrPicS1[16];
};

struct HevcVps {
    BOOL   Valid;
    UINT32 VpsId;
    UINT32 MaxSubLayersMinus1;
};

struct HevcSps {
    BOOL              Valid;
    UINT32            SpsId;
    UINT32            VpsId;
    UINT32            MaxSubLayersMinus1;
    UINT32            TemporalIdNestingFlag;
    UINT32            ProfileIdc;
    UINT32            LevelIdc;
    UINT32            ChromaFormatIdc;
    UINT32            SeparateColourPlaneFlag;
    UINT32            PicWidthInLumaSamples;
    UINT32            PicHeightInLumaSamples;
    UINT32            ConfWinLeftOffset;
    UINT32            ConfWinRightOffset;
    UINT32            ConfWinTopOffset;
    UINT32            ConfWinBottomOffset;
    UINT32            BitDepthLumaMinus8;
    UINT32            BitDepthChromaMinus8;
    UINT32            Log2MaxPicOrderCntLsbMinus4;
    UINT32            MaxDecPicBufferingMinus1[8];
    UINT32            MaxNumReorderPics[8];
    UINT32            MaxLatencyIncreasePlus1[8];
    UINT32            Log2MinLumaCodingBlockSizeMinus3;
    UINT32            Log2DiffMaxMinLumaCodingBlockSize;
    UINT32            Log2MinLumaTransformBlockSizeMinus2;
    UINT32            Log2DiffMaxMinLumaTransformBlockSize;
    UINT32            MaxTransformHierarchyDepthInter;
    UINT32            MaxTransformHierarchyDepthIntra;
    UINT32            ScalingListEnabledFlag;
    UINT32            SpsScalingListDataPresentFlag;
    DXVA_Qmatrix_HEVC ScalingList;
    UINT32            AmpEnabledFlag;
    UINT32            SampleAdaptiveOffsetEnabledFlag;
    UINT32            PcmEnabledFlag;
    UINT32            PcmSampleBitDepthLumaMinus1;
    UINT32            PcmSampleBitDepthChromaMinus1;
    UINT32            Log2MinPcmLumaCodingBlockSizeMinus3;
    UINT32            Log2DiffMaxMinPcmLumaCodingBlockSize;
    UINT32            PcmLoopFilterDisabledFlag;
    UINT32            NumShortTermRefPicSets;
    HevcShortTermRps  StRps[65];
    UINT32            LongTermRefPicsPresentFlag;
    UINT32            NumLongTermRefPicsSps;
    UINT32            LtRefPicPocLsbSps[32];
    UCHAR             UsedByCurrPicLtSpsFlag[32];
    UINT32            SpsTemporalMvpEnabledFlag;
    UINT32            StrongIntraSmoothingEnabledFlag;
    /* VUI metadata */
    BOOL              HasColorDesc;
    UINT32            ColourPrimaries;
    UINT32            TransferCharacteristics;
    UINT32            MatrixCoeffs;
    BOOL              HasVideoFullRange;
    BOOL              VideoFullRangeFlag;
    BOOL              HasTimingInfo;
    UINT32            NumUnitsInTick;
    UINT32            TimeScale;
};

struct HevcPps {
    BOOL              Valid;
    UINT32            PpsId;
    UINT32            SpsId;
    UINT32            DependentSliceSegmentsEnabledFlag;
    UINT32            OutputFlagPresentFlag;
    UINT32            NumExtraSliceHeaderBits;
    UINT32            SignDataHidingEnabledFlag;
    UINT32            CabacInitPresentFlag;
    UINT32            NumRefIdxL0DefaultActiveMinus1;
    UINT32            NumRefIdxL1DefaultActiveMinus1;
    INT32             InitQpMinus26;
    UINT32            ConstrainedIntraPredFlag;
    UINT32            TransformSkipEnabledFlag;
    UINT32            CuQpDeltaEnabledFlag;
    UINT32            DiffCuQpDeltaDepth;
    INT32             PpsCbQpOffset;
    INT32             PpsCrQpOffset;
    UINT32            PpsSliceChromaQpOffsetsPresentFlag;
    UINT32            WeightedPredFlag;
    UINT32            WeightedBipredFlag;
    UINT32            TransquantBypassEnabledFlag;
    UINT32            TilesEnabledFlag;
    UINT32            EntropyCodingSyncEnabledFlag;
    UINT32            NumTileColumnsMinus1;
    UINT32            NumTileRowsMinus1;
    UINT32            UniformSpacingFlag;
    USHORT            ColumnWidthMinus1[19];
    USHORT            RowHeightMinus1[21];
    UINT32            LoopFilterAcrossTilesEnabledFlag;
    UINT32            PpsLoopFilterAcrossSlicesEnabledFlag;
    UINT32            DeblockingFilterControlPresentFlag;
    UINT32            DeblockingFilterOverrideEnabledFlag;
    UINT32            PpsDeblockingFilterDisabledFlag;
    INT32             PpsBetaOffsetDiv2;
    INT32             PpsTcOffsetDiv2;
    UINT32            PpsScalingListDataPresentFlag;
    DXVA_Qmatrix_HEVC ScalingList;
    UINT32            ListsModificationPresentFlag;
    UINT32            Log2ParallelMergeLevelMinus2;
    UINT32            SliceSegmentHeaderExtensionPresentFlag;
};

static void InitDefaultDxvaQmatrix(DXVA_Qmatrix_HEVC *Qm)
{
    memset(Qm, 0, sizeof(*Qm));
    for (UINT32 m = 0u; m < 6u; ++m) {
        memset(Qm->ucScalingLists0[m], 16, 16u);
    }
    for (UINT32 m = 0u; m < 3u; ++m) {
        memcpy(Qm->ucScalingLists1[m], kDefaultScaling8x8IntraDiag, 64u);
        memcpy(Qm->ucScalingLists2[m], kDefaultScaling8x8IntraDiag, 64u);
        Qm->ucScalingListDCCoefSizeID2[m] = 16u;
    }
    for (UINT32 m = 3u; m < 6u; ++m) {
        memcpy(Qm->ucScalingLists1[m], kDefaultScaling8x8InterDiag, 64u);
        memcpy(Qm->ucScalingLists2[m], kDefaultScaling8x8InterDiag, 64u);
        Qm->ucScalingListDCCoefSizeID2[m] = 16u;
    }
    memcpy(Qm->ucScalingLists3[0], kDefaultScaling8x8IntraDiag, 64u);
    memcpy(Qm->ucScalingLists3[1], kDefaultScaling8x8InterDiag, 64u);
    Qm->ucScalingListDCCoefSizeID3[0] = 16u;
    Qm->ucScalingListDCCoefSizeID3[1] = 16u;
}

/* ITU-T Rec. H.265 §7.3.4 scaling_list_data() */
static BOOL ParseScalingListData(HevcRbspReader *Br, DXVA_Qmatrix_HEVC *Qm)
{
    InitDefaultDxvaQmatrix(Qm);
    for (UINT32 sizeId = 0u; sizeId < 4u; ++sizeId) {
        UINT32 step = (sizeId == 3u) ? 3u : 1u;
        for (UINT32 matrixId = 0u; matrixId < 6u; matrixId += step) {
            if (Br->Overflow) return FALSE;
            UINT32 predModeFlag = RbspReadBit(Br);
            UINT32 dstIdx32 = (sizeId == 3u) ? (matrixId / 3u) : matrixId;
            if (!predModeFlag) {
                UINT32 delta = RbspReadUe(Br);
                if (delta == 0u) {
                    /* Keep ITU-T Table 7-5 / 7-6 default already populated by InitDefaultDxvaQmatrix */
                } else {
                    UINT32 sub = delta * step;
                    if (sub > matrixId) return FALSE;
                    UINT32 refMatrixId = matrixId - sub;
                    if (sizeId == 0u) {
                        memcpy(Qm->ucScalingLists0[matrixId], Qm->ucScalingLists0[refMatrixId], 16u);
                    } else if (sizeId == 1u) {
                        memcpy(Qm->ucScalingLists1[matrixId], Qm->ucScalingLists1[refMatrixId], 64u);
                    } else if (sizeId == 2u) {
                        memcpy(Qm->ucScalingLists2[matrixId], Qm->ucScalingLists2[refMatrixId], 64u);
                        Qm->ucScalingListDCCoefSizeID2[matrixId] = Qm->ucScalingListDCCoefSizeID2[refMatrixId];
                    } else {
                        UINT32 refIdx32 = refMatrixId / 3u;
                        memcpy(Qm->ucScalingLists3[dstIdx32], Qm->ucScalingLists3[refIdx32], 64u);
                        Qm->ucScalingListDCCoefSizeID3[dstIdx32] = Qm->ucScalingListDCCoefSizeID3[refIdx32];
                    }
                }
            } else {
                INT32 nextCoef = 8;
                UINT32 coefNum = (sizeId == 0u) ? 16u : 64u;
                if (sizeId > 1u) {
                    INT32 dcMinus8 = RbspReadSe(Br);
                    nextCoef = (dcMinus8 + 8) & 255;
                    if (sizeId == 2u) {
                        Qm->ucScalingListDCCoefSizeID2[matrixId] = (UCHAR)nextCoef;
                    } else {
                        Qm->ucScalingListDCCoefSizeID3[dstIdx32] = (UCHAR)nextCoef;
                    }
                }
                UCHAR *dst = (sizeId == 0u) ? Qm->ucScalingLists0[matrixId]
                           : (sizeId == 1u) ? Qm->ucScalingLists1[matrixId]
                           : (sizeId == 2u) ? Qm->ucScalingLists2[matrixId]
                                            : Qm->ucScalingLists3[dstIdx32];
                for (UINT32 i = 0u; i < coefNum; ++i) {
                    INT32 deltaCoef = RbspReadSe(Br);
                    nextCoef = (nextCoef + deltaCoef + 256) & 255;
                    dst[i] = (UCHAR)nextCoef;
                }
            }
        }
    }
    return !Br->Overflow;
}

/* ITU-T Rec. H.265 §7.3.3 profile_tier_level() */
static void ParseProfileTierLevel(
    HevcRbspReader *Br,
    BOOL ProfilePresentFlag,
    UINT32 MaxNumSubLayersMinus1,
    UINT32 *OutProfileIdc,
    UINT32 *OutLevelIdc)
{
    if (ProfilePresentFlag) {
        (void)RbspReadBits(Br, 2u); /* general_profile_space */
        (void)RbspReadBit(Br);      /* general_tier_flag */
        UINT32 profIdc = RbspReadBits(Br, 5u);
        UINT32 compat  = RbspReadBits(Br, 16u);
        compat = (compat << 16u) | RbspReadBits(Br, 16u);
        if (profIdc == 0u) {
            if ((compat & (1u << 30u)) != 0u) profIdc = 1u;      /* Main (bit 1 from MSB) */
            else if ((compat & (1u << 29u)) != 0u) profIdc = 2u; /* Main 10 (bit 2 from MSB) */
        }
        RbspSkipBits(Br, 48u);      /* 48 constraint/reserved bits */
        if (OutProfileIdc) *OutProfileIdc = profIdc;
    }
    UINT32 levelIdc = RbspReadBits(Br, 8u);
    if (OutLevelIdc) *OutLevelIdc = levelIdc;

    UCHAR subProfPresent[8] = { 0 };
    UCHAR subLvlPresent[8]  = { 0 };
    for (UINT32 i = 0u; i < MaxNumSubLayersMinus1 && i < 7u; ++i) {
        subProfPresent[i] = (UCHAR)RbspReadBit(Br);
        subLvlPresent[i]  = (UCHAR)RbspReadBit(Br);
    }
    if (MaxNumSubLayersMinus1 > 0u) {
        for (UINT32 i = MaxNumSubLayersMinus1; i < 8u; ++i) {
            (void)RbspReadBits(Br, 2u); /* reserved_zero_2bits */
        }
    }
    for (UINT32 i = 0u; i < MaxNumSubLayersMinus1 && i < 7u; ++i) {
        if (subProfPresent[i]) {
            RbspSkipBits(Br, 88u);
        }
        if (subLvlPresent[i]) {
            RbspSkipBits(Br, 8u);
        }
    }
}

/* ITU-T Rec. H.265 §7.3.7 st_ref_pic_set(stRpsIdx) & Eq. (7-59), (7-60) */
static BOOL ParseStRefPicSet(
    HevcRbspReader *Br,
    const HevcShortTermRps *SpsRpsTable,
    UINT32 NumShortTermRefPicSets,
    UINT32 StRpsIdx,
    HevcShortTermRps *OutRps,
    UINT32 *OutNumDeltaPocsOfRefRpsIdx)
{
    memset(OutRps, 0, sizeof(*OutRps));
    if (OutNumDeltaPocsOfRefRpsIdx) {
        *OutNumDeltaPocsOfRefRpsIdx = 0u;
    }

    UINT32 interPredFlag = (StRpsIdx != 0u) ? RbspReadBit(Br) : 0u;
    if (interPredFlag) {
        UINT32 deltaIdxMinus1 = (StRpsIdx == NumShortTermRefPicSets) ? RbspReadUe(Br) : 0u;
        if (deltaIdxMinus1 + 1u > StRpsIdx) return FALSE;
        UINT32 refRpsIdx = StRpsIdx - (deltaIdxMinus1 + 1u);
        if (refRpsIdx >= 64u) return FALSE;

        const HevcShortTermRps *ref = &SpsRpsTable[refRpsIdx];
        if (OutNumDeltaPocsOfRefRpsIdx) {
            *OutNumDeltaPocsOfRefRpsIdx = ref->NumDeltaPocs;
        }
        if (ref->NumDeltaPocs > 16u) return FALSE;

        UINT32 deltaRpsSign     = RbspReadBit(Br);
        UINT32 absDeltaRpsMinus1 = RbspReadUe(Br);
        INT32  deltaRps = (1 - 2 * (INT32)deltaRpsSign) * ((INT32)absDeltaRpsMinus1 + 1);

        UCHAR usedFlag[17]     = { 0 };
        UCHAR useDeltaFlag[17] = { 0 };
        for (UINT32 j = 0u; j <= ref->NumDeltaPocs; ++j) {
            usedFlag[j] = (UCHAR)RbspReadBit(Br);
            if (!usedFlag[j]) {
                useDeltaFlag[j] = (UCHAR)RbspReadBit(Br);
            } else {
                useDeltaFlag[j] = 1u;
            }
        }

        /* Eq. (7-59): negative delta POCs in strictly decreasing order */
        UINT32 i = 0u;
        for (INT32 j = (INT32)ref->NumPositivePics - 1; j >= 0; --j) {
            INT32 dPoc = ref->DeltaPocS1[j] + deltaRps;
            UINT32 rIdx = ref->NumNegativePics + (UINT32)j;
            if (dPoc < 0 && useDeltaFlag[rIdx] && i < 16u) {
                OutRps->DeltaPocS0[i]      = dPoc;
                OutRps->UsedByCurrPicS0[i] = usedFlag[rIdx];
                i++;
            }
        }
        if (deltaRps < 0 && useDeltaFlag[ref->NumDeltaPocs] && i < 16u) {
            OutRps->DeltaPocS0[i]      = deltaRps;
            OutRps->UsedByCurrPicS0[i] = usedFlag[ref->NumDeltaPocs];
            i++;
        }
        for (UINT32 j = 0u; j < ref->NumNegativePics; ++j) {
            INT32 dPoc = ref->DeltaPocS0[j] + deltaRps;
            if (dPoc < 0 && useDeltaFlag[j] && i < 16u) {
                OutRps->DeltaPocS0[i]      = dPoc;
                OutRps->UsedByCurrPicS0[i] = usedFlag[j];
                i++;
            }
        }
        OutRps->NumNegativePics = i;

        /* Eq. (7-60): positive delta POCs in strictly increasing order */
        i = 0u;
        for (INT32 j = (INT32)ref->NumNegativePics - 1; j >= 0; --j) {
            INT32 dPoc = ref->DeltaPocS0[j] + deltaRps;
            if (dPoc > 0 && useDeltaFlag[j] && i < 16u) {
                OutRps->DeltaPocS1[i]      = dPoc;
                OutRps->UsedByCurrPicS1[i] = usedFlag[j];
                i++;
            }
        }
        if (deltaRps > 0 && useDeltaFlag[ref->NumDeltaPocs] && i < 16u) {
            OutRps->DeltaPocS1[i]      = deltaRps;
            OutRps->UsedByCurrPicS1[i] = usedFlag[ref->NumDeltaPocs];
            i++;
        }
        for (UINT32 j = 0u; j < ref->NumPositivePics; ++j) {
            INT32 dPoc = ref->DeltaPocS1[j] + deltaRps;
            UINT32 rIdx = ref->NumNegativePics + j;
            if (dPoc > 0 && useDeltaFlag[rIdx] && i < 16u) {
                OutRps->DeltaPocS1[i]      = dPoc;
                OutRps->UsedByCurrPicS1[i] = usedFlag[rIdx];
                i++;
            }
        }
        OutRps->NumPositivePics = i;
        OutRps->NumDeltaPocs    = OutRps->NumNegativePics + OutRps->NumPositivePics;
    } else {
        UINT32 numNeg = RbspReadUe(Br);
        UINT32 numPos = RbspReadUe(Br);
        if (numNeg > 16u || numPos > 16u || (numNeg + numPos) > 16u) {
            return FALSE;
        }
        OutRps->NumNegativePics = numNeg;
        OutRps->NumPositivePics = numPos;
        OutRps->NumDeltaPocs    = numNeg + numPos;

        INT32 prev = 0;
        for (UINT32 i = 0u; i < numNeg; ++i) {
            UINT32 deltaPocS0Minus1 = RbspReadUe(Br);
            UINT32 used             = RbspReadBit(Br);
            prev -= (INT32)(deltaPocS0Minus1 + 1u);
            OutRps->DeltaPocS0[i]      = prev;
            OutRps->UsedByCurrPicS0[i] = (UCHAR)used;
        }
        prev = 0;
        for (UINT32 i = 0u; i < numPos; ++i) {
            UINT32 deltaPocS1Minus1 = RbspReadUe(Br);
            UINT32 used             = RbspReadBit(Br);
            prev += (INT32)(deltaPocS1Minus1 + 1u);
            OutRps->DeltaPocS1[i]      = prev;
            OutRps->UsedByCurrPicS1[i] = (UCHAR)used;
        }
    }
    return !Br->Overflow;
}

static BOOL ParseVpsNal(const UINT8 *Nal, UINT32 Len, HevcVps *VpsTable)
{
    if (Len < 6u) return FALSE;
    HevcRbspReader br;
    RbspInit(&br, Nal, Len);
    (void)RbspReadBits(&br, 16u); /* NAL unit header */

    UINT32 vpsId = RbspReadBits(&br, 4u);
    (void)RbspReadBits(&br, 2u);  /* base_layer_internal/available */
    (void)RbspReadBits(&br, 6u);  /* max_layers_minus1 */
    UINT32 maxSubMinus1 = RbspReadBits(&br, 3u);
    (void)RbspReadBit(&br);       /* temporal_id_nesting_flag */
    (void)RbspReadBits(&br, 16u); /* reserved 0xffff */
    ParseProfileTierLevel(&br, TRUE, maxSubMinus1, NULL, NULL);
    if (br.Overflow || vpsId >= 16u) return FALSE;

    VpsTable[vpsId].Valid              = TRUE;
    VpsTable[vpsId].VpsId              = vpsId;
    VpsTable[vpsId].MaxSubLayersMinus1 = maxSubMinus1;
    return TRUE;
}

static void ParseVuiParameters(HevcRbspReader *Br, HevcSps *Sps)
{
    if (RbspReadBit(Br)) { /* aspect_ratio_info_present_flag */
        UINT32 arIdc = RbspReadBits(Br, 8u);
        if (arIdc == 255u) {
            (void)RbspReadBits(Br, 16u);
            (void)RbspReadBits(Br, 16u);
        }
    }
    if (RbspReadBit(Br)) { /* overscan_info_present_flag */
        (void)RbspReadBit(Br);
    }
    if (RbspReadBit(Br)) { /* video_signal_type_present_flag */
        (void)RbspReadBits(Br, 3u); /* video_format */
        Sps->HasVideoFullRange  = TRUE;
        Sps->VideoFullRangeFlag = (RbspReadBit(Br) != 0u) ? TRUE : FALSE;
        if (RbspReadBit(Br)) { /* colour_description_present_flag */
            Sps->HasColorDesc            = TRUE;
            Sps->ColourPrimaries         = RbspReadBits(Br, 8u);
            Sps->TransferCharacteristics = RbspReadBits(Br, 8u);
            Sps->MatrixCoeffs            = RbspReadBits(Br, 8u);
        }
    }
    if (RbspReadBit(Br)) { /* chroma_loc_info_present_flag */
        (void)RbspReadUe(Br);
        (void)RbspReadUe(Br);
    }
    (void)RbspReadBit(Br); /* neutral_chroma_indication_flag */
    (void)RbspReadBit(Br); /* field_seq_flag */
    (void)RbspReadBit(Br); /* frame_field_info_present_flag */
    if (RbspReadBit(Br)) { /* default_display_window_flag */
        (void)RbspReadUe(Br);
        (void)RbspReadUe(Br);
        (void)RbspReadUe(Br);
        (void)RbspReadUe(Br);
    }
    if (RbspReadBit(Br)) { /* vui_timing_info_present_flag */
        UINT32 units = (RbspReadBits(Br, 16u) << 16u) | RbspReadBits(Br, 16u);
        UINT32 scale = (RbspReadBits(Br, 16u) << 16u) | RbspReadBits(Br, 16u);
        if (!Br->Overflow && units > 0u && scale > 0u) {
            Sps->HasTimingInfo  = TRUE;
            Sps->NumUnitsInTick = units;
            Sps->TimeScale      = scale;
        }
    }
}

static BOOL ParseSpsNal(
    const UINT8 *Nal,
    UINT32 Len,
    HevcSps *SpsTable,
    HevcSps *ScratchSps,
    UINT32 *OutParsedSpsId)
{
    if (Len < 8u || !SpsTable || !ScratchSps) return FALSE;
    HevcRbspReader br;
    RbspInit(&br, Nal, Len);
    (void)RbspReadBits(&br, 16u); /* NAL unit header */

    HevcSps &sps = *ScratchSps;
    memset(&sps, 0, sizeof(sps));

    sps.VpsId                = RbspReadBits(&br, 4u);
    sps.MaxSubLayersMinus1   = RbspReadBits(&br, 3u);
    sps.TemporalIdNestingFlag = RbspReadBit(&br);
    if (sps.MaxSubLayersMinus1 > 6u) return FALSE;

    ParseProfileTierLevel(&br, TRUE, sps.MaxSubLayersMinus1, &sps.ProfileIdc, &sps.LevelIdc);

    sps.SpsId = RbspReadUe(&br);
    if (sps.SpsId >= 16u) return FALSE;

    sps.ChromaFormatIdc = RbspReadUe(&br);
    if (sps.ChromaFormatIdc == 3u) {
        sps.SeparateColourPlaneFlag = RbspReadBit(&br);
    }
    if (sps.ChromaFormatIdc != 1u) {
        /* VideoCore VII BRCM2716 supports 4:2:0 Main & Main 10 */
        return FALSE;
    }

    sps.PicWidthInLumaSamples  = RbspReadUe(&br);
    sps.PicHeightInLumaSamples = RbspReadUe(&br);
    if (sps.PicWidthInLumaSamples < 16u || sps.PicWidthInLumaSamples > 4096u ||
        sps.PicHeightInLumaSamples < 16u || sps.PicHeightInLumaSamples > 4096u) {
        return FALSE;
    }

    if (RbspReadBit(&br)) {
        sps.ConfWinLeftOffset   = RbspReadUe(&br);
        sps.ConfWinRightOffset  = RbspReadUe(&br);
        sps.ConfWinTopOffset    = RbspReadUe(&br);
        sps.ConfWinBottomOffset = RbspReadUe(&br);
    }

    sps.BitDepthLumaMinus8   = RbspReadUe(&br);
    sps.BitDepthChromaMinus8 = RbspReadUe(&br);
    if ((sps.BitDepthLumaMinus8 != 0u && sps.BitDepthLumaMinus8 != 2u) ||
        sps.BitDepthChromaMinus8 != sps.BitDepthLumaMinus8) {
        return FALSE;
    }

    sps.Log2MaxPicOrderCntLsbMinus4 = RbspReadUe(&br);
    if (sps.Log2MaxPicOrderCntLsbMinus4 > 12u) return FALSE;

    UINT32 subOrderingPresent = RbspReadBit(&br);
    UINT32 firstLayer = subOrderingPresent ? 0u : sps.MaxSubLayersMinus1;
    for (UINT32 i = firstLayer; i <= sps.MaxSubLayersMinus1; ++i) {
        sps.MaxDecPicBufferingMinus1[i] = RbspReadUe(&br);
        sps.MaxNumReorderPics[i]        = RbspReadUe(&br);
        sps.MaxLatencyIncreasePlus1[i]  = RbspReadUe(&br);
        if (sps.MaxDecPicBufferingMinus1[i] > 15u) sps.MaxDecPicBufferingMinus1[i] = 15u;
        if (sps.MaxNumReorderPics[i] > sps.MaxDecPicBufferingMinus1[i]) {
            sps.MaxNumReorderPics[i] = sps.MaxDecPicBufferingMinus1[i];
        }
    }
    if (!subOrderingPresent) {
        for (UINT32 i = 0u; i < sps.MaxSubLayersMinus1; ++i) {
            sps.MaxDecPicBufferingMinus1[i] = sps.MaxDecPicBufferingMinus1[sps.MaxSubLayersMinus1];
            sps.MaxNumReorderPics[i]        = sps.MaxNumReorderPics[sps.MaxSubLayersMinus1];
            sps.MaxLatencyIncreasePlus1[i]  = sps.MaxLatencyIncreasePlus1[sps.MaxSubLayersMinus1];
        }
    }

    sps.Log2MinLumaCodingBlockSizeMinus3     = RbspReadUe(&br);
    sps.Log2DiffMaxMinLumaCodingBlockSize    = RbspReadUe(&br);
    sps.Log2MinLumaTransformBlockSizeMinus2  = RbspReadUe(&br);
    sps.Log2DiffMaxMinLumaTransformBlockSize = RbspReadUe(&br);
    sps.MaxTransformHierarchyDepthInter      = RbspReadUe(&br);
    sps.MaxTransformHierarchyDepthIntra      = RbspReadUe(&br);

    InitDefaultDxvaQmatrix(&sps.ScalingList);
    sps.ScalingListEnabledFlag = RbspReadBit(&br);
    if (sps.ScalingListEnabledFlag) {
        sps.SpsScalingListDataPresentFlag = RbspReadBit(&br);
        if (sps.SpsScalingListDataPresentFlag) {
            if (!ParseScalingListData(&br, &sps.ScalingList)) return FALSE;
        }
    }

    sps.AmpEnabledFlag                  = RbspReadBit(&br);
    sps.SampleAdaptiveOffsetEnabledFlag = RbspReadBit(&br);
    sps.PcmEnabledFlag                  = RbspReadBit(&br);
    if (sps.PcmEnabledFlag) {
        sps.PcmSampleBitDepthLumaMinus1        = RbspReadBits(&br, 4u);
        sps.PcmSampleBitDepthChromaMinus1      = RbspReadBits(&br, 4u);
        sps.Log2MinPcmLumaCodingBlockSizeMinus3 = RbspReadUe(&br);
        sps.Log2DiffMaxMinPcmLumaCodingBlockSize = RbspReadUe(&br);
        sps.PcmLoopFilterDisabledFlag          = RbspReadBit(&br);
    }

    sps.NumShortTermRefPicSets = RbspReadUe(&br);
    if (sps.NumShortTermRefPicSets > 64u) return FALSE;
    for (UINT32 i = 0u; i < sps.NumShortTermRefPicSets; ++i) {
        if (!ParseStRefPicSet(&br, sps.StRps, sps.NumShortTermRefPicSets, i, &sps.StRps[i], NULL)) {
            return FALSE;
        }
    }

    sps.LongTermRefPicsPresentFlag = RbspReadBit(&br);
    if (sps.LongTermRefPicsPresentFlag) {
        sps.NumLongTermRefPicsSps = RbspReadUe(&br);
        if (sps.NumLongTermRefPicsSps > 32u) return FALSE;
        UINT32 ltBits = sps.Log2MaxPicOrderCntLsbMinus4 + 4u;
        for (UINT32 i = 0u; i < sps.NumLongTermRefPicsSps; ++i) {
            sps.LtRefPicPocLsbSps[i]       = RbspReadBits(&br, ltBits);
            sps.UsedByCurrPicLtSpsFlag[i] = (UCHAR)RbspReadBit(&br);
        }
    }

    sps.SpsTemporalMvpEnabledFlag      = RbspReadBit(&br);
    sps.StrongIntraSmoothingEnabledFlag = RbspReadBit(&br);

    if (RbspReadBit(&br)) {
        ParseVuiParameters(&br, &sps);
    }
    if (br.Overflow) return FALSE;

    sps.Valid = TRUE;
    SpsTable[sps.SpsId] = sps;
    if (OutParsedSpsId) *OutParsedSpsId = sps.SpsId;
    return TRUE;
}

static BOOL ParsePpsNal(const UINT8 *Nal, UINT32 Len, const HevcSps *SpsTable, HevcPps *PpsTable)
{
    if (Len < 4u) return FALSE;
    HevcRbspReader br;
    RbspInit(&br, Nal, Len);
    (void)RbspReadBits(&br, 16u); /* NAL unit header */

    HevcPps pps;
    memset(&pps, 0, sizeof(pps));

    pps.PpsId = RbspReadUe(&br);
    pps.SpsId = RbspReadUe(&br);
    if (pps.PpsId >= 64u || pps.SpsId >= 16u) return FALSE;

    pps.DependentSliceSegmentsEnabledFlag = RbspReadBit(&br);
    pps.OutputFlagPresentFlag             = RbspReadBit(&br);
    pps.NumExtraSliceHeaderBits           = RbspReadBits(&br, 3u);
    pps.SignDataHidingEnabledFlag         = RbspReadBit(&br);
    pps.CabacInitPresentFlag              = RbspReadBit(&br);
    pps.NumRefIdxL0DefaultActiveMinus1    = RbspReadUe(&br);
    pps.NumRefIdxL1DefaultActiveMinus1    = RbspReadUe(&br);
    pps.InitQpMinus26                     = RbspReadSe(&br);
    pps.ConstrainedIntraPredFlag          = RbspReadBit(&br);
    pps.TransformSkipEnabledFlag          = RbspReadBit(&br);
    pps.CuQpDeltaEnabledFlag              = RbspReadBit(&br);
    if (pps.CuQpDeltaEnabledFlag) {
        pps.DiffCuQpDeltaDepth = RbspReadUe(&br);
    }
    pps.PpsCbQpOffset                      = RbspReadSe(&br);
    pps.PpsCrQpOffset                      = RbspReadSe(&br);
    pps.PpsSliceChromaQpOffsetsPresentFlag = RbspReadBit(&br);
    pps.WeightedPredFlag                   = RbspReadBit(&br);
    pps.WeightedBipredFlag                 = RbspReadBit(&br);
    pps.TransquantBypassEnabledFlag        = RbspReadBit(&br);
    pps.TilesEnabledFlag                   = RbspReadBit(&br);
    pps.EntropyCodingSyncEnabledFlag       = RbspReadBit(&br);

    pps.LoopFilterAcrossTilesEnabledFlag = 1u;
    if (pps.TilesEnabledFlag) {
        pps.NumTileColumnsMinus1 = RbspReadUe(&br);
        pps.NumTileRowsMinus1    = RbspReadUe(&br);
        if (pps.NumTileColumnsMinus1 > 19u || pps.NumTileRowsMinus1 > 21u) return FALSE;
        pps.UniformSpacingFlag = RbspReadBit(&br);
        if (!pps.UniformSpacingFlag) {
            for (UINT32 i = 0u; i < pps.NumTileColumnsMinus1; ++i) {
                pps.ColumnWidthMinus1[i] = (USHORT)RbspReadUe(&br);
            }
            for (UINT32 j = 0u; j < pps.NumTileRowsMinus1; ++j) {
                pps.RowHeightMinus1[j] = (USHORT)RbspReadUe(&br);
            }
        }
        pps.LoopFilterAcrossTilesEnabledFlag = RbspReadBit(&br);
    }

    pps.PpsLoopFilterAcrossSlicesEnabledFlag = RbspReadBit(&br);
    pps.DeblockingFilterControlPresentFlag   = RbspReadBit(&br);
    if (pps.DeblockingFilterControlPresentFlag) {
        pps.DeblockingFilterOverrideEnabledFlag = RbspReadBit(&br);
        pps.PpsDeblockingFilterDisabledFlag     = RbspReadBit(&br);
        if (!pps.PpsDeblockingFilterDisabledFlag) {
            pps.PpsBetaOffsetDiv2 = RbspReadSe(&br);
            pps.PpsTcOffsetDiv2   = RbspReadSe(&br);
        }
    }

    if (SpsTable[pps.SpsId].Valid) {
        pps.ScalingList = SpsTable[pps.SpsId].ScalingList;
    } else {
        InitDefaultDxvaQmatrix(&pps.ScalingList);
    }
    pps.PpsScalingListDataPresentFlag = RbspReadBit(&br);
    if (pps.PpsScalingListDataPresentFlag) {
        if (!ParseScalingListData(&br, &pps.ScalingList)) return FALSE;
    }

    pps.ListsModificationPresentFlag           = RbspReadBit(&br);
    pps.Log2ParallelMergeLevelMinus2           = RbspReadUe(&br);
    pps.SliceSegmentHeaderExtensionPresentFlag = RbspReadBit(&br);
    if (br.Overflow) return FALSE;

    pps.Valid = TRUE;
    PpsTable[pps.PpsId] = pps;
    return TRUE;
}

/* First-slice picture header metadata needed by MFT for POC & RPS DPB management */
struct HevcFirstSliceInfo {
    UINT32           NalUnitType;
    UINT32           TemporalId;
    UINT32           PpsId;
    UINT32           SliceType; /* 0=B, 1=P, 2=I */
    BOOL             NoOutputOfPriorPicsFlag;
    BOOL             PicOutputFlag;
    UINT32           PicOrderCntLsb;
    HevcShortTermRps ActiveStRps;
    UINT32           NumDeltaPocsOfRefRpsIdx;
    UINT32           NumLtPicsTotal;
    INT32            LtPocLsb[16];
    BOOL             LtUsedByCurr[16];
    BOOL             LtDeltaPocMsbPresent[16];
    UINT32           LtDeltaPocMsbCycle[16];
};

static BOOL ParseFirstSliceHeaderForDpb(
    const UINT8 *Nal,
    UINT32 Len,
    const HevcSps *SpsTable,
    const HevcPps *PpsTable,
    HevcFirstSliceInfo *Out)
{
    if (Len < 3u) return FALSE;
    memset(Out, 0, sizeof(*Out));
    Out->PicOutputFlag = TRUE;

    HevcRbspReader br;
    RbspInit(&br, Nal, Len);

    if (RbspReadBit(&br) != 0u) return FALSE; /* forbidden_zero_bit */
    UINT32 nalType = RbspReadBits(&br, 6u);
    (void)RbspReadBits(&br, 6u);              /* nuh_layer_id */
    UINT32 tidPlus1 = RbspReadBits(&br, 3u);
    if (tidPlus1 == 0u) return FALSE;

    Out->NalUnitType = nalType;
    Out->TemporalId  = tidPlus1 - 1u;

    UINT32 firstSliceFlag = RbspReadBit(&br);
    if (nalType >= 16u && nalType <= 23u) {
        Out->NoOutputOfPriorPicsFlag = (RbspReadBit(&br) != 0u) ? TRUE : FALSE;
    }

    UINT32 ppsId = RbspReadUe(&br);
    if (ppsId >= 64u || !PpsTable[ppsId].Valid) return FALSE;
    const HevcPps *pps = &PpsTable[ppsId];
    if (pps->SpsId >= 16u || !SpsTable[pps->SpsId].Valid) return FALSE;
    const HevcSps *sps = &SpsTable[pps->SpsId];
    Out->PpsId = ppsId;

    if (!firstSliceFlag) {
        if (pps->DependentSliceSegmentsEnabledFlag) {
            if (RbspReadBit(&br) != 0u) return FALSE;
        }
        UINT32 log2MinCb = sps->Log2MinLumaCodingBlockSizeMinus3 + 3u;
        UINT32 log2Ctb   = log2MinCb + sps->Log2DiffMaxMinLumaCodingBlockSize;
        UINT32 ctbSize   = 1u << log2Ctb;
        UINT32 ctbW      = (sps->PicWidthInLumaSamples + ctbSize - 1u) / ctbSize;
        UINT32 ctbH      = (sps->PicHeightInLumaSamples + ctbSize - 1u) / ctbSize;
        UINT32 addrBits  = CeilLog2U32(ctbW * ctbH);
        if (addrBits > 0u) (void)RbspReadBits(&br, addrBits);
    }

    if (pps->NumExtraSliceHeaderBits > 0u) {
        RbspSkipBits(&br, pps->NumExtraSliceHeaderBits);
    }

    Out->SliceType = RbspReadUe(&br);
    if (Out->SliceType > 2u) return FALSE;

    if (pps->OutputFlagPresentFlag) {
        Out->PicOutputFlag = (RbspReadBit(&br) != 0u) ? TRUE : FALSE;
    }
    if (sps->SeparateColourPlaneFlag) {
        (void)RbspReadBits(&br, 2u);
    }

    if (nalType != 19u && nalType != 20u) {
        UINT32 pocLsbBits = sps->Log2MaxPicOrderCntLsbMinus4 + 4u;
        Out->PicOrderCntLsb = RbspReadBits(&br, pocLsbBits);

        UINT32 stRpsSpsFlag = RbspReadBit(&br);
        if (!stRpsSpsFlag) {
            if (!ParseStRefPicSet(&br, sps->StRps, sps->NumShortTermRefPicSets,
                                  sps->NumShortTermRefPicSets, &Out->ActiveStRps,
                                  &Out->NumDeltaPocsOfRefRpsIdx)) {
                return FALSE;
            }
        } else {
            UINT32 stIdx = 0u;
            if (sps->NumShortTermRefPicSets > 1u) {
                UINT32 idxBits = CeilLog2U32(sps->NumShortTermRefPicSets);
                stIdx = RbspReadBits(&br, idxBits);
            }
            if (stIdx >= sps->NumShortTermRefPicSets) return FALSE;
            Out->ActiveStRps = sps->StRps[stIdx];
        }

        if (sps->LongTermRefPicsPresentFlag) {
            UINT32 numLtSps  = (sps->NumLongTermRefPicsSps > 0u) ? RbspReadUe(&br) : 0u;
            UINT32 numLtPics = RbspReadUe(&br);
            UINT32 totalLt   = numLtSps + numLtPics;
            if (totalLt > 16u) return FALSE;
            Out->NumLtPicsTotal = totalLt;

            UINT32 ltSpsBits = (sps->NumLongTermRefPicsSps > 1u)
                ? CeilLog2U32(sps->NumLongTermRefPicsSps) : 0u;
            UINT32 prevDeltaMsb = 0u;
            for (UINT32 i = 0u; i < totalLt; ++i) {
                if (i < numLtSps) {
                    UINT32 ltIdxSps = (ltSpsBits > 0u) ? RbspReadBits(&br, ltSpsBits) : 0u;
                    if (ltIdxSps >= sps->NumLongTermRefPicsSps) return FALSE;
                    Out->LtPocLsb[i]     = (INT32)sps->LtRefPicPocLsbSps[ltIdxSps];
                    Out->LtUsedByCurr[i] = sps->UsedByCurrPicLtSpsFlag[ltIdxSps] ? TRUE : FALSE;
                } else {
                    Out->LtPocLsb[i]     = (INT32)RbspReadBits(&br, pocLsbBits);
                    Out->LtUsedByCurr[i] = (RbspReadBit(&br) != 0u) ? TRUE : FALSE;
                }
                UINT32 deltaMsbPresent = RbspReadBit(&br);
                Out->LtDeltaPocMsbPresent[i] = deltaMsbPresent ? TRUE : FALSE;
                if (deltaMsbPresent) {
                    UINT32 cycle = RbspReadUe(&br);
                    if (i != 0u && i != numLtSps) {
                        cycle += prevDeltaMsb;
                    }
                    Out->LtDeltaPocMsbCycle[i] = cycle;
                    prevDeltaMsb = cycle;
                }
            }
        }
    }

    return !br.Overflow;
}

/* =========================================================================
 * Tracked Sample Release Bridge (Zero Circular MFT References)
 * ========================================================================= */

struct Vc7DpbPoolBridge {
    volatile LONG       RefCount;
    volatile LONG       PoolGen;
    volatile LONG       ShutdownFlag;
    volatile LONG       DeferredNeedInput;
    volatile LONG       PendingNeedInputCount;
    volatile LONG       DisplayRefs[VC7_MFT_MAX_DPB_POOL];
    IMFMediaEventQueue *EventQueue;

    static Vc7DpbPoolBridge *Create(IMFMediaEventQueue *Queue)
    {
        Vc7DpbPoolBridge *b = (Vc7DpbPoolBridge *)HeapAlloc(
            GetProcessHeap(), HEAP_ZERO_MEMORY, sizeof(Vc7DpbPoolBridge));
        if (!b) return NULL;
        b->RefCount = 1;
        b->PoolGen  = 1;
        b->EventQueue = Queue;
        if (b->EventQueue) b->EventQueue->AddRef();
        return b;
    }

    void AddRef(void)
    {
        InterlockedIncrement(&RefCount);
    }

    void Release(void)
    {
        if (InterlockedDecrement(&RefCount) == 0) {
            if (EventQueue) {
                EventQueue->Release();
                EventQueue = NULL;
            }
            HeapFree(GetProcessHeap(), 0, this);
        }
    }

    void MarkShutdown(void)
    {
        InterlockedExchange(&ShutdownFlag, 1);
        InterlockedExchange(&DeferredNeedInput, 0);
    }

    void ResetPoolGeneration(UINT32 NewGen)
    {
        InterlockedExchange(&PoolGen, (LONG)NewGen);
        for (UINT32 i = 0u; i < VC7_MFT_MAX_DPB_POOL; ++i) {
            InterlockedExchange(&DisplayRefs[i], 0);
        }
    }
};

class Vc7SliceReleaseCallback final : public IMFAsyncCallback {
public:
    static Vc7SliceReleaseCallback *Create(Vc7DpbPoolBridge *Bridge, UINT32 PoolGen, UINT32 SliceIdx)
    {
        void *mem = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, sizeof(Vc7SliceReleaseCallback));
        if (!mem) return NULL;
        return new (mem) Vc7SliceReleaseCallback(Bridge, PoolGen, SliceIdx);
    }

    STDMETHODIMP QueryInterface(REFIID riid, void **ppv) override
    {
        if (!ppv) return E_POINTER;
        if (IsEqualIID(riid, IID_IUnknown) || IsEqualIID(riid, IID_IMFAsyncCallback)) {
            *ppv = static_cast<IMFAsyncCallback *>(this);
            AddRef();
            return S_OK;
        }
        *ppv = NULL;
        return E_NOINTERFACE;
    }

    STDMETHODIMP_(ULONG) AddRef(void) override
    {
        return (ULONG)InterlockedIncrement(&m_RefCount);
    }

    STDMETHODIMP_(ULONG) Release(void) override
    {
        ULONG r = (ULONG)InterlockedDecrement(&m_RefCount);
        if (r == 0u) {
            this->~Vc7SliceReleaseCallback();
            HeapFree(GetProcessHeap(), 0, this);
        }
        return r;
    }

    STDMETHODIMP GetParameters(DWORD *pdwFlags, DWORD *pdwQueue) override
    {
        if (!pdwFlags || !pdwQueue) return E_POINTER;
        *pdwFlags = MFASYNC_FAST_IO_PROCESSING_CALLBACK;
        *pdwQueue = MFASYNC_CALLBACK_QUEUE_MULTITHREADED;
        return S_OK;
    }

    STDMETHODIMP Invoke(IMFAsyncResult *pAsyncResult) override;

private:
    Vc7SliceReleaseCallback(Vc7DpbPoolBridge *Bridge, UINT32 PoolGen, UINT32 SliceIdx)
        : m_RefCount(1), m_pBridge(Bridge), m_PoolGen(PoolGen), m_SliceIdx(SliceIdx)
    {
        if (m_pBridge) m_pBridge->AddRef();
        Vc7MftModuleAddRef();
    }

    ~Vc7SliceReleaseCallback()
    {
        if (m_pBridge) m_pBridge->Release();
        Vc7MftModuleRelease();
    }

    volatile LONG     m_RefCount;
    Vc7DpbPoolBridge *m_pBridge;
    UINT32            m_PoolGen;
    UINT32            m_SliceIdx;
};

/* =========================================================================
 * Asynchronous D3D11-Aware Hardware HEVC Decoder MFT Implementation
 * ========================================================================= */

struct Vc7DpbSlot {
    BOOL     IsRef;
    BOOL     IsLongTerm;
    BOOL     OutputNeeded;
    BOOL     InReadyQueue;
    UINT32   OutputEpoch;
    INT32    Poc;
    BOOL     HasSampleTime;
    LONGLONG SampleTime;
    BOOL     HasSampleDuration;
    LONGLONG SampleDuration;
    BOOL     IsCleanPoint;
};

struct Vc7ReadyFrame {
    ID3D11Texture2D *pDpbTex;
    UINT32           PoolGen;
    UINT32           SliceIdx;
    UINT32           Width;
    UINT32           Height;
    UINT32           BitDepth;
    BOOL             HasSampleTime;
    LONGLONG         SampleTime;
    BOOL             HasSampleDuration;
    LONGLONG         SampleDuration;
    BOOL             IsCleanPoint;
    BOOL             HasMarkerAfter;
    ULONG_PTR        MarkerContext;
};

struct HevcNalSpan {
    const UINT8 *Ptr;
    UINT32       Len;
    UINT32       NalType;
};

class Vc7HevcMft final :
    public IMFTransform,
    public IMFMediaEventGenerator,
    public IMFShutdown {
public:
    Vc7HevcMft()
        : m_RefCount(1),
          m_bShutdown(FALSE),
          m_pAttributes(NULL),
          m_pInputAttributes(NULL),
          m_pOutputAttributes(NULL),
          m_pEventQueue(NULL),
          m_pBridge(NULL),
          m_pInputType(NULL),
          m_pOutputType(NULL),
          m_bInputTypeSet(FALSE),
          m_bOutputTypeSet(FALSE),
          m_InputSubtype(MFVideoFormat_HEVC),
          m_OutputSubtype(MFVideoFormat_NV12),
          m_OutputCodedWidth(0u),
          m_OutputCodedHeight(0u),
          m_HasHvccConfig(FALSE),
          m_NalLengthSize(4u),
          m_ActiveSpsId(0xFFFFFFFFu),
          m_CodedWidth(1920u),
          m_CodedHeight(1080u),
          m_DisplayWidth(1920u),
          m_DisplayHeight(1080u),
          m_CropLeft(0u),
          m_CropTop(0u),
          m_BitDepth(8u),
          m_BitDepthKnown(FALSE),
          m_FrameRateNum(60u),
          m_FrameRateDen(1u),
          m_bStreaming(FALSE),
          m_bDraining(FALSE),
          m_bEndOfStream(FALSE),
          m_PendingFormatChange(FALSE),
          m_ReadyHead(0u),
          m_ReadyCount(0u),
          m_HasPrevTid0(FALSE),
          m_PrevTid0PocLsb(0),
          m_PrevTid0PocMsb(0),
          m_SkipRaslBeforePoc(MININT32),
          m_OutputEpoch(1u),
          m_NextFallbackPts(0ll),
          m_StatusFeedback(1u),
          m_pDxgiManager(NULL),
          m_hDxgiDevice(NULL),
          m_pInternalDev(NULL),
          m_pInternalCtx(NULL),
          m_pStagingTex(NULL),
          m_StagingWidth(0u),
          m_StagingHeight(0u),
          m_StagingBitDepth(0u),
          m_pVideoDecoder(NULL),
          m_pDpbTex(NULL),
          m_DpbPoolSize(0u),
          m_PoolGeneration(1u),
          m_DecoderWidth(0u),
          m_DecoderHeight(0u),
          m_DecoderBitDepth(0u),
          m_AllocCursor(0u)
    {
        InitializeCriticalSection(&m_Lock);
        memset(m_Vps, 0, sizeof(m_Vps));
        memset(m_Sps, 0, sizeof(m_Sps));
        memset(&m_ScratchSps, 0, sizeof(m_ScratchSps));
        memset(m_Pps, 0, sizeof(m_Pps));
        memset(m_NalSpans, 0, sizeof(m_NalSpans));
        memset(m_VclSlices, 0, sizeof(m_VclSlices));
        memset(m_SliceShort, 0, sizeof(m_SliceShort));
        memset(m_Dpb, 0, sizeof(m_Dpb));
        memset(m_ReadyQueue, 0, sizeof(m_ReadyQueue));
        memset(m_pSliceVdov, 0, sizeof(m_pSliceVdov));
        Vc7MftModuleAddRef();
    }

    ~Vc7HevcMft()
    {
        (void)Shutdown();
        ClearReadyQueueLocked();
        if (m_pBridge) {
            m_pBridge->MarkShutdown();
            m_pBridge->Release();
            m_pBridge = NULL;
        }
        ReleaseDecoderResourcesLocked();
        CloseDxgiManagerLocked();
        ReleaseInternalDeviceLocked();
        if (m_pInputType)  { m_pInputType->Release();  m_pInputType = NULL; }
        if (m_pOutputType) { m_pOutputType->Release(); m_pOutputType = NULL; }
        if (m_pAttributes)       { m_pAttributes->Release();       m_pAttributes = NULL; }
        if (m_pInputAttributes)  { m_pInputAttributes->Release();  m_pInputAttributes = NULL; }
        if (m_pOutputAttributes) { m_pOutputAttributes->Release(); m_pOutputAttributes = NULL; }
        if (m_pEventQueue)       { m_pEventQueue->Release();       m_pEventQueue = NULL; }
        DeleteCriticalSection(&m_Lock);
        Vc7MftModuleRelease();
    }

    HRESULT Initialize(void)
    {
        HRESULT hr = MFCreateEventQueue(&m_pEventQueue);
        if (FAILED(hr)) return hr;

        m_pBridge = Vc7DpbPoolBridge::Create(m_pEventQueue);
        if (!m_pBridge) return E_OUTOFMEMORY;

        hr = MFCreateAttributes(&m_pAttributes, 10u);
        if (FAILED(hr)) return hr;
        (void)m_pAttributes->SetUINT32(MF_TRANSFORM_ASYNC, TRUE);
        (void)m_pAttributes->SetUINT32(MFT_SUPPORT_DYNAMIC_FORMAT_CHANGE, TRUE);
        (void)m_pAttributes->SetUINT32(MF_SA_D3D11_AWARE, TRUE);
        (void)m_pAttributes->SetUINT32(MF_SA_D3D_AWARE, TRUE);
        (void)m_pAttributes->SetString(MFT_ENUM_HARDWARE_URL_Attribute, VC7_HEVC_MFT_HW_URL);
        (void)m_pAttributes->SetString(MFT_ENUM_HARDWARE_VENDOR_ID_Attribute, VC7_HEVC_MFT_VENDOR_ID);
        (void)m_pAttributes->SetUINT32(MFT_DECODER_EXPOSE_OUTPUT_TYPES_IN_NATIVE_ORDER, 1u);

        hr = MFCreateAttributes(&m_pInputAttributes, 4u);
        if (FAILED(hr)) return hr;

        hr = MFCreateAttributes(&m_pOutputAttributes, 8u);
        if (FAILED(hr)) return hr;
        (void)m_pOutputAttributes->SetUINT32(MF_SA_D3D11_BINDFLAGS, D3D11_BIND_DECODER);
        (void)m_pOutputAttributes->SetUINT32(MF_SA_D3D11_USAGE, D3D11_USAGE_DEFAULT);
        (void)m_pOutputAttributes->SetUINT32(MF_SA_BUFFERS_PER_SAMPLE, 1u);
        return S_OK;
    }

    /* ==================== IUnknown ==================== */
    STDMETHODIMP QueryInterface(REFIID riid, void **ppvObject) override
    {
        if (!ppvObject) return E_POINTER;
        if (IsEqualIID(riid, IID_IUnknown) || IsEqualIID(riid, IID_IMFTransform)) {
            *ppvObject = static_cast<IMFTransform *>(this);
        } else if (IsEqualIID(riid, IID_IMFMediaEventGenerator)) {
            *ppvObject = static_cast<IMFMediaEventGenerator *>(this);
        } else if (IsEqualIID(riid, IID_IMFShutdown)) {
            *ppvObject = static_cast<IMFShutdown *>(this);
        } else {
            *ppvObject = NULL;
            return E_NOINTERFACE;
        }
        AddRef();
        return S_OK;
    }

    STDMETHODIMP_(ULONG) AddRef(void) override
    {
        return (ULONG)InterlockedIncrement(&m_RefCount);
    }

    STDMETHODIMP_(ULONG) Release(void) override
    {
        ULONG r = (ULONG)InterlockedDecrement(&m_RefCount);
        if (r == 0u) {
            this->~Vc7HevcMft();
            HeapFree(GetProcessHeap(), 0, this);
        }
        return r;
    }

    /* ==================== IMFMediaEventGenerator ==================== */
    STDMETHODIMP GetEvent(DWORD dwFlags, IMFMediaEvent **ppEvent) override
    {
        IMFMediaEventQueue *q = NULL;
        EnterCriticalSection(&m_Lock);
        if (m_bShutdown || !m_pEventQueue) {
            LeaveCriticalSection(&m_Lock);
            return MF_E_SHUTDOWN;
        }
        q = m_pEventQueue;
        q->AddRef();
        LeaveCriticalSection(&m_Lock);
        HRESULT hr = q->GetEvent(dwFlags, ppEvent);
        q->Release();
        return hr;
    }

    STDMETHODIMP BeginGetEvent(IMFAsyncCallback *pCallback, IUnknown *punkState) override
    {
        IMFMediaEventQueue *q = NULL;
        EnterCriticalSection(&m_Lock);
        if (m_bShutdown || !m_pEventQueue) {
            LeaveCriticalSection(&m_Lock);
            return MF_E_SHUTDOWN;
        }
        q = m_pEventQueue;
        q->AddRef();
        LeaveCriticalSection(&m_Lock);
        HRESULT hr = q->BeginGetEvent(pCallback, punkState);
        q->Release();
        return hr;
    }

    STDMETHODIMP EndGetEvent(IMFAsyncResult *pResult, IMFMediaEvent **ppEvent) override
    {
        IMFMediaEventQueue *q = NULL;
        EnterCriticalSection(&m_Lock);
        if (m_bShutdown || !m_pEventQueue) {
            LeaveCriticalSection(&m_Lock);
            return MF_E_SHUTDOWN;
        }
        q = m_pEventQueue;
        q->AddRef();
        LeaveCriticalSection(&m_Lock);
        HRESULT hr = q->EndGetEvent(pResult, ppEvent);
        q->Release();
        return hr;
    }

    STDMETHODIMP QueueEvent(MediaEventType met, REFGUID guidExtendedType,
                            HRESULT hrStatus, const PROPVARIANT *pvValue) override
    {
        IMFMediaEventQueue *q = NULL;
        EnterCriticalSection(&m_Lock);
        if (m_bShutdown || !m_pEventQueue) {
            LeaveCriticalSection(&m_Lock);
            return MF_E_SHUTDOWN;
        }
        q = m_pEventQueue;
        q->AddRef();
        LeaveCriticalSection(&m_Lock);
        HRESULT hr = q->QueueEventParamVar(met, guidExtendedType, hrStatus, pvValue);
        q->Release();
        return hr;
    }

    /* ==================== IMFShutdown ==================== */
    STDMETHODIMP Shutdown(void) override
    {
        EnterCriticalSection(&m_Lock);
        if (!m_bShutdown) {
            m_bShutdown = TRUE;
            if (m_pBridge) {
                m_pBridge->MarkShutdown();
            }
            if (m_pEventQueue) {
                (void)m_pEventQueue->Shutdown();
            }
            FlushStreamStateLocked();
            ReleaseDecoderResourcesLocked();
            CloseDxgiManagerLocked();
            ReleaseInternalDeviceLocked();
        }
        LeaveCriticalSection(&m_Lock);
        return S_OK;
    }

    STDMETHODIMP GetShutdownStatus(MFSHUTDOWN_STATUS *pStatus) override
    {
        if (!pStatus) return E_POINTER;
        EnterCriticalSection(&m_Lock);
        BOOL sd = m_bShutdown;
        LeaveCriticalSection(&m_Lock);
        if (!sd) return MF_E_INVALIDREQUEST;
        *pStatus = MFSHUTDOWN_COMPLETED;
        return S_OK;
    }

    /* ==================== IMFTransform ==================== */
    STDMETHODIMP GetStreamLimits(DWORD *pdwInputMinimum, DWORD *pdwInputMaximum,
                                 DWORD *pdwOutputMinimum, DWORD *pdwOutputMaximum) override
    {
        if (!pdwInputMinimum || !pdwInputMaximum || !pdwOutputMinimum || !pdwOutputMaximum) {
            return E_POINTER;
        }
        *pdwInputMinimum  = 1u;
        *pdwInputMaximum  = 1u;
        *pdwOutputMinimum = 1u;
        *pdwOutputMaximum = 1u;
        return S_OK;
    }

    STDMETHODIMP GetStreamCount(DWORD *pcInputStreams, DWORD *pcOutputStreams) override
    {
        if (!pcInputStreams || !pcOutputStreams) {
            return E_POINTER;
        }
        *pcInputStreams  = 1u;
        *pcOutputStreams = 1u;
        return S_OK;
    }

    STDMETHODIMP GetStreamIDs(DWORD dwInputIDArraySize, DWORD *pdwInputIDs,
                              DWORD dwOutputIDArraySize, DWORD *pdwOutputIDs) override
    {
        (void)dwInputIDArraySize;
        (void)pdwInputIDs;
        (void)dwOutputIDArraySize;
        (void)pdwOutputIDs;
        return E_NOTIMPL;
    }

    STDMETHODIMP GetInputStreamInfo(DWORD dwInputStreamID, MFT_INPUT_STREAM_INFO *pStreamInfo) override
    {
        if (!pStreamInfo) return E_POINTER;
        if (dwInputStreamID != 0u) return MF_E_INVALIDSTREAMNUMBER;

        memset(pStreamInfo, 0, sizeof(*pStreamInfo));
        pStreamInfo->hnsMaxLatency  = 0;
        pStreamInfo->dwFlags        = MFT_INPUT_STREAM_WHOLE_SAMPLES |
                                      MFT_INPUT_STREAM_SINGLE_SAMPLE_PER_BUFFER;
        pStreamInfo->cbSize         = 0u;
        pStreamInfo->cbMaxLookahead = 0u;
        pStreamInfo->cbAlignment    = 0u;
        return S_OK;
    }

    STDMETHODIMP GetOutputStreamInfo(DWORD dwOutputStreamID, MFT_OUTPUT_STREAM_INFO *pStreamInfo) override
    {
        if (!pStreamInfo) return E_POINTER;
        if (dwOutputStreamID != 0u) return MF_E_INVALIDSTREAMNUMBER;

        EnterCriticalSection(&m_Lock);
        UINT32 w = m_CodedWidth;
        UINT32 h = m_CodedHeight;
        GUID sub = m_OutputSubtype;
        BOOL d3dMode = (m_pDxgiManager != NULL) ? TRUE : FALSE;
        LeaveCriticalSection(&m_Lock);

        memset(pStreamInfo, 0, sizeof(*pStreamInfo));
        pStreamInfo->dwFlags     = MFT_OUTPUT_STREAM_WHOLE_SAMPLES |
                                   MFT_OUTPUT_STREAM_SINGLE_SAMPLE_PER_BUFFER |
                                   MFT_OUTPUT_STREAM_FIXED_SAMPLE_SIZE |
                                   MFT_OUTPUT_STREAM_PROVIDES_SAMPLES;
        pStreamInfo->cbSize      = d3dMode ? 0u : CalcLinearImageSize(sub, w, h);
        pStreamInfo->cbAlignment = 0u;
        return S_OK;
    }

    STDMETHODIMP GetAttributes(IMFAttributes **ppAttributes) override
    {
        if (!ppAttributes) return E_POINTER;
        EnterCriticalSection(&m_Lock);
        if (!m_pAttributes) {
            LeaveCriticalSection(&m_Lock);
            return E_UNEXPECTED;
        }
        *ppAttributes = m_pAttributes;
        (*ppAttributes)->AddRef();
        LeaveCriticalSection(&m_Lock);
        return S_OK;
    }

    STDMETHODIMP GetInputStreamAttributes(DWORD dwInputStreamID, IMFAttributes **ppAttributes) override
    {
        if (!ppAttributes) return E_POINTER;
        if (dwInputStreamID != 0u) return MF_E_INVALIDSTREAMNUMBER;
        EnterCriticalSection(&m_Lock);
        *ppAttributes = m_pInputAttributes;
        (*ppAttributes)->AddRef();
        LeaveCriticalSection(&m_Lock);
        return S_OK;
    }

    STDMETHODIMP GetOutputStreamAttributes(DWORD dwOutputStreamID, IMFAttributes **ppAttributes) override
    {
        if (!ppAttributes) return E_POINTER;
        if (dwOutputStreamID != 0u) return MF_E_INVALIDSTREAMNUMBER;
        EnterCriticalSection(&m_Lock);
        *ppAttributes = m_pOutputAttributes;
        (*ppAttributes)->AddRef();
        LeaveCriticalSection(&m_Lock);
        return S_OK;
    }

    STDMETHODIMP DeleteInputStream(DWORD dwStreamID) override
    {
        (void)dwStreamID;
        return E_NOTIMPL;
    }

    STDMETHODIMP AddInputStreams(DWORD cStreams, DWORD *adwStreamIDs) override
    {
        (void)cStreams;
        (void)adwStreamIDs;
        return E_NOTIMPL;
    }

    STDMETHODIMP GetInputAvailableType(DWORD dwInputStreamID, DWORD dwTypeIndex,
                                       IMFMediaType **ppType) override
    {
        if (!ppType) return E_POINTER;
        *ppType = NULL;
        if (dwInputStreamID != 0u) return MF_E_INVALIDSTREAMNUMBER;
        if (dwTypeIndex >= 2u) return MF_E_NO_MORE_TYPES;

        IMFMediaType *mt = NULL;
        HRESULT hr = MFCreateMediaType(&mt);
        if (FAILED(hr)) return hr;

        hr = mt->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video);
        if (SUCCEEDED(hr)) {
            hr = mt->SetGUID(MF_MT_SUBTYPE,
                             (dwTypeIndex == 0u) ? MFVideoFormat_HEVC : MFVideoFormat_HEVC_ES);
        }
        if (FAILED(hr)) {
            mt->Release();
            return hr;
        }
        *ppType = mt;
        return S_OK;
    }

    STDMETHODIMP GetOutputAvailableType(DWORD dwOutputStreamID, DWORD dwTypeIndex,
                                        IMFMediaType **ppType) override
    {
        if (!ppType) return E_POINTER;
        *ppType = NULL;
        if (dwOutputStreamID != 0u) return MF_E_INVALIDSTREAMNUMBER;

        EnterCriticalSection(&m_Lock);
        if (!m_bInputTypeSet) {
            LeaveCriticalSection(&m_Lock);
            return MF_E_TRANSFORM_TYPE_NOT_SET;
        }

        GUID sub = MFVideoFormat_NV12;
        if (m_BitDepthKnown) {
            if (dwTypeIndex > 0u) {
                LeaveCriticalSection(&m_Lock);
                return MF_E_NO_MORE_TYPES;
            }
            sub = (m_BitDepth == 10u) ? MFVideoFormat_P010 : MFVideoFormat_NV12;
        } else {
            if (dwTypeIndex == 0u) {
                sub = (m_BitDepth == 10u) ? MFVideoFormat_P010 : MFVideoFormat_NV12;
            } else if (dwTypeIndex == 1u) {
                sub = (m_BitDepth == 10u) ? MFVideoFormat_NV12 : MFVideoFormat_P010;
            } else {
                LeaveCriticalSection(&m_Lock);
                return MF_E_NO_MORE_TYPES;
            }
        }

        HRESULT hr = BuildOutputMediaTypeLocked(sub, ppType);
        LeaveCriticalSection(&m_Lock);
        return hr;
    }

    STDMETHODIMP SetInputType(DWORD dwInputStreamID, IMFMediaType *pType, DWORD dwFlags) override
    {
        if (dwInputStreamID != 0u) return MF_E_INVALIDSTREAMNUMBER;

        if (!pType) {
            if ((dwFlags & MFT_SET_TYPE_TEST_ONLY) == 0u) {
                EnterCriticalSection(&m_Lock);
                if (m_pInputType) { m_pInputType->Release(); m_pInputType = NULL; }
                m_bInputTypeSet = FALSE;
                LeaveCriticalSection(&m_Lock);
            }
            return S_OK;
        }

        GUID major = GUID_NULL, sub = GUID_NULL;
        if (FAILED(pType->GetGUID(MF_MT_MAJOR_TYPE, &major)) ||
            FAILED(pType->GetGUID(MF_MT_SUBTYPE, &sub)) ||
            !IsEqualGUID(major, MFMediaType_Video) ||
            (!IsEqualGUID(sub, MFVideoFormat_HEVC) && !IsEqualGUID(sub, MFVideoFormat_HEVC_ES))) {
            return MF_E_INVALIDMEDIATYPE;
        }

        UINT32 w = 0u, h = 0u;
        if (SUCCEEDED(MFGetAttributeSize(pType, MF_MT_FRAME_SIZE, &w, &h))) {
            if (w < 16u || w > 4096u || h < 16u || h > 4096u) {
                return MF_E_INVALIDMEDIATYPE;
            }
        }

        UINT32 profile = 0u;
        if (SUCCEEDED(pType->GetUINT32(MF_MT_VIDEO_PROFILE, &profile))) {
            /* HEVC Main=1, Main 10=2, Main Still Picture=3 */
            if (profile != 0u && profile != 1u && profile != 2u && profile != 3u) {
                return MF_E_INVALIDMEDIATYPE;
            }
        }

        if ((dwFlags & MFT_SET_TYPE_TEST_ONLY) != 0u) {
            return S_OK;
        }

        IMFMediaType *cloned = NULL;
        HRESULT hr = MFCreateMediaType(&cloned);
        if (FAILED(hr)) return hr;
        hr = pType->CopyAllItems(cloned);
        if (FAILED(hr)) {
            cloned->Release();
            return hr;
        }

        EnterCriticalSection(&m_Lock);
        if (m_pInputType) m_pInputType->Release();
        m_pInputType    = cloned;
        m_bInputTypeSet = TRUE;
        m_InputSubtype  = sub;
        m_HasHvccConfig = FALSE;
        m_NalLengthSize = 4u;

        if (w >= 16u && h >= 16u) {
            m_CodedWidth    = w;
            m_CodedHeight   = h;
            m_DisplayWidth  = w;
            m_DisplayHeight = h;
            m_CropLeft      = 0u;
            m_CropTop       = 0u;
        }

        UINT32 frNum = 0u, frDen = 0u;
        if (SUCCEEDED(MFGetAttributeRatio(pType, MF_MT_FRAME_RATE, &frNum, &frDen)) &&
            frNum > 0u && frDen > 0u) {
            m_FrameRateNum = frNum;
            m_FrameRateDen = frDen;
        }

        if (profile == 2u) {
            m_BitDepth      = 10u;
            m_BitDepthKnown = TRUE;
        } else if (profile == 1u) {
            m_BitDepth      = 8u;
            m_BitDepthKnown = TRUE;
        } else {
            m_BitDepthKnown = FALSE;
        }

        /* Parse optional MF_MT_MPEG_SEQUENCE_HEADER (Annex-B or hvcC) immediately */
        UINT8 *seqBlob = NULL;
        UINT32 seqLen  = 0u;
        if (SUCCEEDED(MFGetAttributeSize(pType, MF_MT_FRAME_SIZE, &w, &h))) {
            (void)w; (void)h;
        }
        if (SUCCEEDED(pType->GetAllocatedBlob(MF_MT_MPEG_SEQUENCE_HEADER, &seqBlob, &seqLen))) {
            if (seqBlob && seqLen > 0u) {
                ParseSequenceHeaderLocked(seqBlob, seqLen);
            }
            CoTaskMemFree(seqBlob);
        }

        LeaveCriticalSection(&m_Lock);
        return S_OK;
    }

    STDMETHODIMP SetOutputType(DWORD dwOutputStreamID, IMFMediaType *pType, DWORD dwFlags) override
    {
        if (dwOutputStreamID != 0u) return MF_E_INVALIDSTREAMNUMBER;

        EnterCriticalSection(&m_Lock);
        if (!pType) {
            if ((dwFlags & MFT_SET_TYPE_TEST_ONLY) == 0u) {
                if (m_pOutputType) { m_pOutputType->Release(); m_pOutputType = NULL; }
                m_bOutputTypeSet    = FALSE;
                m_OutputCodedWidth  = 0u;
                m_OutputCodedHeight = 0u;
            }
            LeaveCriticalSection(&m_Lock);
            return S_OK;
        }

        if (!m_bInputTypeSet) {
            LeaveCriticalSection(&m_Lock);
            return MF_E_TRANSFORM_TYPE_NOT_SET;
        }

        GUID major = GUID_NULL, sub = GUID_NULL;
        if (FAILED(pType->GetGUID(MF_MT_MAJOR_TYPE, &major)) ||
            FAILED(pType->GetGUID(MF_MT_SUBTYPE, &sub)) ||
            !IsEqualGUID(major, MFMediaType_Video)) {
            LeaveCriticalSection(&m_Lock);
            return MF_E_INVALIDMEDIATYPE;
        }

        BOOL validSub = FALSE;
        if (m_BitDepthKnown) {
            GUID expected = (m_BitDepth == 10u) ? MFVideoFormat_P010 : MFVideoFormat_NV12;
            validSub = IsEqualGUID(sub, expected) ? TRUE : FALSE;
        } else {
            validSub = (IsEqualGUID(sub, MFVideoFormat_NV12) ||
                        IsEqualGUID(sub, MFVideoFormat_P010)) ? TRUE : FALSE;
        }
        if (!validSub) {
            LeaveCriticalSection(&m_Lock);
            return MF_E_INVALIDMEDIATYPE;
        }

        UINT32 w = 0u, h = 0u;
        if (SUCCEEDED(MFGetAttributeSize(pType, MF_MT_FRAME_SIZE, &w, &h))) {
            if ((w != m_CodedWidth && w != m_DisplayWidth) ||
                (h != m_CodedHeight && h != m_DisplayHeight)) {
                LeaveCriticalSection(&m_Lock);
                return MF_E_INVALIDMEDIATYPE;
            }
        }

        if ((dwFlags & MFT_SET_TYPE_TEST_ONLY) != 0u) {
            LeaveCriticalSection(&m_Lock);
            return S_OK;
        }

        IMFMediaType *cloned = NULL;
        HRESULT hr = MFCreateMediaType(&cloned);
        if (FAILED(hr)) {
            LeaveCriticalSection(&m_Lock);
            return hr;
        }
        hr = pType->CopyAllItems(cloned);
        if (FAILED(hr)) {
            cloned->Release();
            LeaveCriticalSection(&m_Lock);
            return hr;
        }

        if (m_pOutputType) m_pOutputType->Release();
        m_pOutputType       = cloned;
        m_bOutputTypeSet    = TRUE;
        m_OutputSubtype     = sub;
        m_OutputCodedWidth  = m_CodedWidth;
        m_OutputCodedHeight = m_CodedHeight;

        BOOL wasPendingFmtChange = m_PendingFormatChange;
        m_PendingFormatChange = FALSE;

        if (wasPendingFmtChange && m_pEventQueue && !m_bShutdown) {
            /* Emit HaveOutput for any frames already queued after format switch */
            for (UINT32 i = 0u; i < m_ReadyCount; ++i) {
                (void)m_pEventQueue->QueueEventParamVar(METransformHaveOutput, GUID_NULL, S_OK, NULL);
            }
            if (m_bStreaming && !m_bDraining && !m_bEndOfStream && m_pBridge &&
                InterlockedCompareExchange(&m_pBridge->PendingNeedInputCount, 0, 0) == 0 &&
                InterlockedCompareExchange(&m_pBridge->DeferredNeedInput, 0, 0) == 0) {
                RequestNextInputLocked();
            }
        }

        LeaveCriticalSection(&m_Lock);
        return S_OK;
    }

    STDMETHODIMP GetInputCurrentType(DWORD dwInputStreamID, IMFMediaType **ppType) override
    {
        if (!ppType) return E_POINTER;
        *ppType = NULL;
        if (dwInputStreamID != 0u) return MF_E_INVALIDSTREAMNUMBER;

        EnterCriticalSection(&m_Lock);
        if (!m_bInputTypeSet || !m_pInputType) {
            LeaveCriticalSection(&m_Lock);
            return MF_E_TRANSFORM_TYPE_NOT_SET;
        }
        HRESULT hr = MFCreateMediaType(ppType);
        if (SUCCEEDED(hr)) {
            hr = m_pInputType->CopyAllItems(*ppType);
            if (FAILED(hr)) { (*ppType)->Release(); *ppType = NULL; }
        }
        LeaveCriticalSection(&m_Lock);
        return hr;
    }

    STDMETHODIMP GetOutputCurrentType(DWORD dwOutputStreamID, IMFMediaType **ppType) override
    {
        if (!ppType) return E_POINTER;
        *ppType = NULL;
        if (dwOutputStreamID != 0u) return MF_E_INVALIDSTREAMNUMBER;

        EnterCriticalSection(&m_Lock);
        if (!m_bOutputTypeSet || !m_pOutputType) {
            LeaveCriticalSection(&m_Lock);
            return MF_E_TRANSFORM_TYPE_NOT_SET;
        }
        HRESULT hr = MFCreateMediaType(ppType);
        if (SUCCEEDED(hr)) {
            hr = m_pOutputType->CopyAllItems(*ppType);
            if (FAILED(hr)) { (*ppType)->Release(); *ppType = NULL; }
        }
        LeaveCriticalSection(&m_Lock);
        return hr;
    }

    STDMETHODIMP GetInputStatus(DWORD dwInputStreamID, DWORD *pdwFlags) override
    {
        if (!pdwFlags) return E_POINTER;
        if (dwInputStreamID != 0u) return MF_E_INVALIDSTREAMNUMBER;

        EnterCriticalSection(&m_Lock);
        if (!IsUnlockedLocked()) {
            LeaveCriticalSection(&m_Lock);
            return MF_E_TRANSFORM_ASYNC_LOCKED;
        }
        if (!m_bInputTypeSet) {
            LeaveCriticalSection(&m_Lock);
            return MF_E_TRANSFORM_TYPE_NOT_SET;
        }
        *pdwFlags = (m_pBridge &&
                     InterlockedCompareExchange(&m_pBridge->PendingNeedInputCount, 0, 0) > 0 &&
                     !m_bDraining && !m_PendingFormatChange)
            ? MFT_INPUT_STATUS_ACCEPT_DATA : 0u;
        LeaveCriticalSection(&m_Lock);
        return S_OK;
    }

    STDMETHODIMP GetOutputStatus(DWORD *pdwFlags) override
    {
        if (!pdwFlags) return E_POINTER;

        EnterCriticalSection(&m_Lock);
        if (!IsUnlockedLocked()) {
            LeaveCriticalSection(&m_Lock);
            return MF_E_TRANSFORM_ASYNC_LOCKED;
        }
        *pdwFlags = (m_ReadyCount > 0u || m_PendingFormatChange)
            ? MFT_OUTPUT_STATUS_SAMPLE_READY : 0u;
        LeaveCriticalSection(&m_Lock);
        return S_OK;
    }

    STDMETHODIMP SetOutputBounds(LONGLONG hnsLowerBound, LONGLONG hnsUpperBound) override
    {
        (void)hnsLowerBound;
        (void)hnsUpperBound;
        return E_NOTIMPL;
    }

    STDMETHODIMP ProcessEvent(DWORD dwInputStreamID, IMFMediaEvent *pEvent) override
    {
        (void)dwInputStreamID;
        (void)pEvent;
        return E_NOTIMPL;
    }

    STDMETHODIMP ProcessMessage(MFT_MESSAGE_TYPE eMessage, ULONG_PTR ulParam) override
    {
        EnterCriticalSection(&m_Lock);
        if (m_bShutdown) {
            LeaveCriticalSection(&m_Lock);
            return MF_E_SHUTDOWN;
        }

        HRESULT hr = S_OK;
        switch (eMessage) {
        case MFT_MESSAGE_SET_D3D_MANAGER:
            hr = SetD3dManagerLocked(reinterpret_cast<IUnknown *>(ulParam));
            break;

        case MFT_MESSAGE_NOTIFY_BEGIN_STREAMING:
            if (!m_bInputTypeSet) {
                hr = MF_E_TRANSFORM_TYPE_NOT_SET;
            }
            break;

        case MFT_MESSAGE_NOTIFY_START_OF_STREAM:
            if (!m_bInputTypeSet) {
                hr = MF_E_TRANSFORM_TYPE_NOT_SET;
                break;
            }
            m_bStreaming   = TRUE;
            m_bDraining    = FALSE;
            m_bEndOfStream = FALSE;
            if (m_pBridge &&
                InterlockedCompareExchange(&m_pBridge->PendingNeedInputCount, 0, 0) == 0 &&
                InterlockedCompareExchange(&m_pBridge->DeferredNeedInput, 0, 0) == 0 &&
                !m_PendingFormatChange) {
                RequestNextInputLocked();
            }
            break;

        case MFT_MESSAGE_NOTIFY_END_OF_STREAM:
            m_bEndOfStream = TRUE;
            if (m_pBridge) {
                InterlockedExchange(&m_pBridge->PendingNeedInputCount, 0);
                InterlockedExchange(&m_pBridge->DeferredNeedInput, 0);
            }
            break;

        case MFT_MESSAGE_NOTIFY_END_STREAMING:
            m_bStreaming = FALSE;
            if (m_pBridge) {
                InterlockedExchange(&m_pBridge->PendingNeedInputCount, 0);
                InterlockedExchange(&m_pBridge->DeferredNeedInput, 0);
            }
            break;

        case MFT_MESSAGE_COMMAND_FLUSH:
            FlushStreamStateLocked();
            m_bStreaming = FALSE;
            break;

        case MFT_MESSAGE_COMMAND_DRAIN:
            m_bDraining = TRUE;
            if (m_pBridge) {
                InterlockedExchange(&m_pBridge->PendingNeedInputCount, 0);
                InterlockedExchange(&m_pBridge->DeferredNeedInput, 0);
            }
            DrainReorderBufferLocked();
            if (CountDpbOutputNeededLocked() == 0u) {
                ResetPostDrainStreamRefsLocked();
            }
            if (m_ReadyCount == 0u && CountDpbOutputNeededLocked() == 0u && !m_PendingFormatChange) {
                m_bDraining = FALSE;
                if (m_pEventQueue) {
                    (void)m_pEventQueue->QueueEventParamVar(
                        METransformDrainComplete, GUID_NULL, S_OK, NULL);
                }
            }
            break;

        case MFT_MESSAGE_COMMAND_MARKER:
            if (m_ReadyCount > 0u) {
                UINT32 tailIdx = (m_ReadyHead + m_ReadyCount - 1u) % VC7_MFT_MAX_READY_QUEUE;
                m_ReadyQueue[tailIdx].HasMarkerAfter = TRUE;
                m_ReadyQueue[tailIdx].MarkerContext  = ulParam;
            } else {
                QueueMarkerEventLocked(ulParam);
            }
            break;

        case MFT_MESSAGE_NOTIFY_RELEASE_RESOURCES:
            FlushStreamStateLocked();
            ReleaseDecoderResourcesLocked();
            break;

        case MFT_MESSAGE_NOTIFY_REACQUIRE_RESOURCES:
        case MFT_MESSAGE_DROP_SAMPLES:
        case MFT_MESSAGE_COMMAND_TICK:
        case MFT_MESSAGE_COMMAND_SET_OUTPUT_STREAM_STATE:
        case MFT_MESSAGE_COMMAND_FLUSH_OUTPUT_STREAM:
        default:
            hr = S_OK;
            break;
        }

        LeaveCriticalSection(&m_Lock);
        return hr;
    }

    STDMETHODIMP ProcessInput(DWORD dwInputStreamID, IMFSample *pSample, DWORD dwFlags) override
    {
        if (!pSample) return E_POINTER;
        if (dwInputStreamID != 0u) return MF_E_INVALIDSTREAMNUMBER;
        if (dwFlags != 0u) return E_INVALIDARG;

        EnterCriticalSection(&m_Lock);
        if (m_bShutdown) {
            LeaveCriticalSection(&m_Lock);
            return MF_E_SHUTDOWN;
        }
        if (!IsUnlockedLocked()) {
            LeaveCriticalSection(&m_Lock);
            return MF_E_TRANSFORM_ASYNC_LOCKED;
        }
        if (!m_bInputTypeSet) {
            LeaveCriticalSection(&m_Lock);
            return MF_E_TRANSFORM_TYPE_NOT_SET;
        }
        if (m_bDraining || m_bEndOfStream || !m_pBridge ||
            InterlockedCompareExchange(&m_pBridge->PendingNeedInputCount, 0, 0) <= 0) {
            LeaveCriticalSection(&m_Lock);
            return MF_E_NOTACCEPTING;
        }

        InterlockedDecrement(&m_pBridge->PendingNeedInputCount);

        LONGLONG sampleTime = 0ll, sampleDur = 0ll;
        BOOL hasTime = SUCCEEDED(pSample->GetSampleTime(&sampleTime)) ? TRUE : FALSE;
        BOOL hasDur  = SUCCEEDED(pSample->GetSampleDuration(&sampleDur)) ? TRUE : FALSE;

        IMFMediaBuffer *contigBuf = NULL;
        HRESULT hr = pSample->ConvertToContiguousBuffer(&contigBuf);
        if (FAILED(hr) || !contigBuf) {
            RequestNextInputLocked();
            LeaveCriticalSection(&m_Lock);
            return FAILED(hr) ? hr : E_FAIL;
        }

        BYTE *rawPtr = NULL;
        DWORD rawLen = 0u;
        hr = contigBuf->Lock(&rawPtr, NULL, &rawLen);
        if (SUCCEEDED(hr) && rawPtr && rawLen > 0u) {
            hr = ProcessCompressedAccessUnitLocked(rawPtr, (UINT32)rawLen, hasTime, sampleTime, hasDur, sampleDur);
            (void)contigBuf->Unlock();
        } else if (SUCCEEDED(hr)) {
            (void)contigBuf->Unlock();
        } else {
            /* Keep async NeedInput armed on unreadable/empty buffers so pipeline does not stall */
            if (m_bStreaming && !m_bDraining && !m_bEndOfStream && !m_PendingFormatChange) {
                RequestNextInputLocked();
            }
        }
        contigBuf->Release();

        if (SUCCEEDED(hr) && m_bStreaming && !m_bDraining && !m_bEndOfStream && !m_PendingFormatChange) {
            RequestNextInputLocked();
        }

        LeaveCriticalSection(&m_Lock);
        return hr;
    }

    STDMETHODIMP ProcessOutput(DWORD dwFlags, DWORD cOutputBufferCount,
                               MFT_OUTPUT_DATA_BUFFER *pOutputSamples, DWORD *pdwStatus) override
    {
        if (!pOutputSamples || !pdwStatus) return E_POINTER;
        if (cOutputBufferCount < 1u) return E_INVALIDARG;
        *pdwStatus = 0u;
        pOutputSamples[0].dwStatus = 0u;

        EnterCriticalSection(&m_Lock);
        if (m_bShutdown) {
            LeaveCriticalSection(&m_Lock);
            return MF_E_SHUTDOWN;
        }
        if (!IsUnlockedLocked()) {
            LeaveCriticalSection(&m_Lock);
            return MF_E_TRANSFORM_ASYNC_LOCKED;
        }

        if (m_PendingFormatChange) {
            BOOL canDrainPreSwitchFrame = FALSE;
            if (m_bOutputTypeSet && m_ReadyCount > 0u) {
                const Vc7ReadyFrame &headRf = m_ReadyQueue[m_ReadyHead];
                GUID headSub = (headRf.BitDepth == 10u) ? MFVideoFormat_P010 : MFVideoFormat_NV12;
                if (headRf.Width == m_OutputCodedWidth &&
                    headRf.Height == m_OutputCodedHeight &&
                    IsEqualGUID(headSub, m_OutputSubtype)) {
                    canDrainPreSwitchFrame = TRUE;
                }
            }
            if (!canDrainPreSwitchFrame) {
                pOutputSamples[0].dwStatus = MFT_PROCESS_OUTPUT_STATUS_NEW_STREAMS;
                *pdwStatus                 = MFT_PROCESS_OUTPUT_STATUS_NEW_STREAMS;
                LeaveCriticalSection(&m_Lock);
                return MF_E_TRANSFORM_STREAM_CHANGE;
            }
        }

        if (!m_bOutputTypeSet) {
            LeaveCriticalSection(&m_Lock);
            return MF_E_TRANSFORM_TYPE_NOT_SET;
        }

        if (m_ReadyCount == 0u) {
            LeaveCriticalSection(&m_Lock);
            return MF_E_TRANSFORM_NEED_MORE_INPUT;
        }

        Vc7ReadyFrame rf = m_ReadyQueue[m_ReadyHead];
        m_ReadyQueue[m_ReadyHead].pDpbTex = NULL;
        m_ReadyHead = (m_ReadyHead + 1u) % VC7_MFT_MAX_READY_QUEUE;
        m_ReadyCount--;
        if (rf.PoolGen == m_PoolGeneration && rf.SliceIdx < m_DpbPoolSize) {
            m_Dpb[rf.SliceIdx].InReadyQueue = FALSE;
        }

        HRESULT hr = S_OK;
        IMFSample *outSample = NULL;
        if ((dwFlags & MFT_PROCESS_OUTPUT_DISCARD_WHEN_NO_BUFFER) == 0u) {
            hr = BuildOutputSampleForSliceLocked(&rf, &outSample);
            if (SUCCEEDED(hr)) {
                if (pOutputSamples[0].pSample) {
                    pOutputSamples[0].pSample->Release();
                }
                pOutputSamples[0].pSample = outSample;
            }
        }
        if (rf.pDpbTex) {
            rf.pDpbTex->Release();
            rf.pDpbTex = NULL;
        }

        if (rf.HasMarkerAfter) {
            QueueMarkerEventLocked(rf.MarkerContext);
        }

        if (m_bDraining) {
            if (CountDpbOutputNeededLocked() > 0u) {
                DrainReorderBufferLocked();
                if (CountDpbOutputNeededLocked() == 0u) {
                    ResetPostDrainStreamRefsLocked();
                }
            }
            if (m_ReadyCount == 0u && CountDpbOutputNeededLocked() == 0u && !m_PendingFormatChange) {
                m_bDraining = FALSE;
                if (m_pEventQueue) {
                    (void)m_pEventQueue->QueueEventParamVar(
                        METransformDrainComplete, GUID_NULL, S_OK, NULL);
                }
            }
        } else {
            MaybeQueueDeferredNeedInputLocked();
        }

        LeaveCriticalSection(&m_Lock);
        return hr;
    }

private:
    static UINT32 CalcLinearImageSize(REFGUID Subtype, UINT32 W, UINT32 H)
    {
        if (IsEqualGUID(Subtype, MFVideoFormat_P010)) {
            return W * H * 3u;
        }
        return (W * H * 3u) / 2u;
    }

    BOOL IsUnlockedLocked(void) const
    {
        if (!m_pAttributes) return FALSE;
        return (MFGetAttributeUINT32(m_pAttributes, MF_TRANSFORM_ASYNC_UNLOCK, FALSE) != FALSE)
            ? TRUE : FALSE;
    }

    BOOL IsSliceDisplayBusyLocked(UINT32 Idx) const
    {
        if (!m_pBridge || Idx >= VC7_MFT_MAX_DPB_POOL) return FALSE;
        return (InterlockedCompareExchange(
                    const_cast<volatile LONG *>(&m_pBridge->DisplayRefs[Idx]), 0, 0) > 0)
            ? TRUE : FALSE;
    }

    UINT32 CountAvailableDpbSlicesLocked(void) const
    {
        if (m_DpbPoolSize == 0u) {
            return VC7_MFT_MAX_DPB_POOL;
        }
        UINT32 freeSlices = 0u;
        for (UINT32 i = 0u; i < m_DpbPoolSize; ++i) {
            if (!m_Dpb[i].IsRef && !m_Dpb[i].OutputNeeded &&
                !m_Dpb[i].InReadyQueue && !IsSliceDisplayBusyLocked(i)) {
                freeSlices++;
            }
        }
        return freeSlices;
    }

    void RequestNextInputLocked(void)
    {
        if (!m_bStreaming || m_bDraining || m_bEndOfStream || m_PendingFormatChange ||
            m_bShutdown || !m_pEventQueue || !m_pBridge) {
            return;
        }
        if (m_ReadyCount >= 8u ||
            CountAvailableDpbSlicesLocked() < 2u) {
            InterlockedExchange(&m_pBridge->DeferredNeedInput, 1);
            return;
        }
        InterlockedExchange(&m_pBridge->DeferredNeedInput, 0);
        InterlockedIncrement(&m_pBridge->PendingNeedInputCount);
        (void)m_pEventQueue->QueueEventParamVar(METransformNeedInput, GUID_NULL, S_OK, NULL);
    }

    void MaybeQueueDeferredNeedInputLocked(void)
    {
        if (m_pBridge &&
            InterlockedCompareExchange(&m_pBridge->DeferredNeedInput, 0, 0) != 0 &&
            InterlockedCompareExchange(&m_pBridge->PendingNeedInputCount, 0, 0) == 0) {
            RequestNextInputLocked();
        }
    }

    void QueueMarkerEventLocked(ULONG_PTR Context)
    {
        if (!m_pEventQueue || m_bShutdown) return;
        IMFMediaEvent *ev = NULL;
        if (SUCCEEDED(MFCreateMediaEvent(METransformMarker, GUID_NULL, S_OK, NULL, &ev)) && ev) {
            (void)ev->SetUINT64(MF_EVENT_MFT_CONTEXT, (UINT64)Context);
            (void)m_pEventQueue->QueueEvent(ev);
            ev->Release();
        }
    }

    void ClearReadyQueueLocked(void)
    {
        for (UINT32 i = 0u; i < VC7_MFT_MAX_READY_QUEUE; ++i) {
            if (m_ReadyQueue[i].pDpbTex) {
                m_ReadyQueue[i].pDpbTex->Release();
                m_ReadyQueue[i].pDpbTex = NULL;
            }
        }
        memset(m_ReadyQueue, 0, sizeof(m_ReadyQueue));
        m_ReadyHead  = 0u;
        m_ReadyCount = 0u;
    }

    void FlushStreamStateLocked(void)
    {
        ClearReadyQueueLocked();
        m_bDraining           = FALSE;
        m_bEndOfStream        = FALSE;
        m_PendingFormatChange = FALSE;
        if (m_pBridge) {
            InterlockedExchange(&m_pBridge->PendingNeedInputCount, 0);
            InterlockedExchange(&m_pBridge->DeferredNeedInput, 0);
        }
        m_HasPrevTid0         = FALSE;
        m_PrevTid0PocLsb      = 0;
        m_PrevTid0PocMsb      = 0;
        m_SkipRaslBeforePoc   = MININT32;
        m_NextFallbackPts     = 0ll;
        m_OutputEpoch++;

        for (UINT32 i = 0u; i < VC7_MFT_MAX_DPB_POOL; ++i) {
            m_Dpb[i].IsRef        = FALSE;
            m_Dpb[i].IsLongTerm   = FALSE;
            m_Dpb[i].OutputNeeded = FALSE;
            m_Dpb[i].InReadyQueue = FALSE;
            /* Bridge->DisplayRefs[i] stays intact for any slice still held downstream */
        }
    }

    HRESULT BuildOutputMediaTypeLocked(REFGUID Subtype, IMFMediaType **ppType)
    {
        IMFMediaType *mt = NULL;
        HRESULT hr = MFCreateMediaType(&mt);
        if (FAILED(hr)) return hr;

        UINT32 w = m_CodedWidth;
        UINT32 h = m_CodedHeight;
        UINT32 stride = IsEqualGUID(Subtype, MFVideoFormat_P010) ? (w * 2u) : w;
        UINT32 sampleSize = CalcLinearImageSize(Subtype, w, h);

        (void)mt->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video);
        (void)mt->SetGUID(MF_MT_SUBTYPE, Subtype);
        (void)MFSetAttributeSize(mt, MF_MT_FRAME_SIZE, w, h);
        (void)MFSetAttributeRatio(mt, MF_MT_FRAME_RATE, m_FrameRateNum, m_FrameRateDen);
        (void)mt->SetUINT32(MF_MT_INTERLACE_MODE, MFVideoInterlace_Progressive);
        (void)mt->SetUINT32(MF_MT_ALL_SAMPLES_INDEPENDENT, TRUE);
        (void)mt->SetUINT32(MF_MT_FIXED_SIZE_SAMPLES, TRUE);
        (void)mt->SetUINT32(MF_MT_SAMPLE_SIZE, sampleSize);
        (void)mt->SetUINT32(MF_MT_DEFAULT_STRIDE, stride);

        UINT32 parX = 1u, parY = 1u;
        if (m_pInputType) {
            (void)MFGetAttributeRatio(m_pInputType, MF_MT_PIXEL_ASPECT_RATIO, &parX, &parY);
            if (parX == 0u || parY == 0u) { parX = 1u; parY = 1u; }
        }
        (void)MFSetAttributeRatio(mt, MF_MT_PIXEL_ASPECT_RATIO, parX, parY);

        if (m_CropLeft > 0u || m_CropTop > 0u ||
            m_DisplayWidth != m_CodedWidth || m_DisplayHeight != m_CodedHeight) {
            MFVideoArea area;
            memset(&area, 0, sizeof(area));
            area.OffsetX.value = (SHORT)m_CropLeft;
            area.OffsetY.value = (SHORT)m_CropTop;
            area.Area.cx       = (LONG)m_DisplayWidth;
            area.Area.cy       = (LONG)m_DisplayHeight;
            (void)mt->SetBlob(MF_MT_MINIMUM_DISPLAY_APERTURE, (const UINT8 *)&area, sizeof(area));
            (void)mt->SetBlob(MF_MT_GEOMETRIC_APERTURE, (const UINT8 *)&area, sizeof(area));
        }

        /* Propagate VUI or input container colorimetry */
        if (m_ActiveSpsId < 16u && m_Sps[m_ActiveSpsId].Valid) {
            const HevcSps &s = m_Sps[m_ActiveSpsId];
            if (s.HasVideoFullRange) {
                (void)mt->SetUINT32(MF_MT_VIDEO_NOMINAL_RANGE,
                                    s.VideoFullRangeFlag ? MFNominalRange_0_255 : MFNominalRange_16_235);
            }
            if (s.HasColorDesc) {
                if (s.MatrixCoeffs == 1u)       (void)mt->SetUINT32(MF_MT_YUV_MATRIX, MFVideoTransferMatrix_BT709);
                else if (s.MatrixCoeffs == 5u || s.MatrixCoeffs == 6u) (void)mt->SetUINT32(MF_MT_YUV_MATRIX, MFVideoTransferMatrix_BT601);
                else if (s.MatrixCoeffs == 9u || s.MatrixCoeffs == 10u) (void)mt->SetUINT32(MF_MT_YUV_MATRIX, MFVideoTransferMatrix_BT2020_10);

                if (s.ColourPrimaries == 1u)    (void)mt->SetUINT32(MF_MT_VIDEO_PRIMARIES, MFVideoPrimaries_BT709);
                else if (s.ColourPrimaries == 9u) (void)mt->SetUINT32(MF_MT_VIDEO_PRIMARIES, MFVideoPrimaries_BT2020);

                if (s.TransferCharacteristics == 1u)      (void)mt->SetUINT32(MF_MT_TRANSFER_FUNCTION, MFVideoTransFunc_709);
                else if (s.TransferCharacteristics == 16u) (void)mt->SetUINT32(MF_MT_TRANSFER_FUNCTION, MFVideoTransFunc_2084);
                else if (s.TransferCharacteristics == 18u) (void)mt->SetUINT32(MF_MT_TRANSFER_FUNCTION, MFVideoTransFunc_HLG);
            }
        }
        if (m_pInputType) {
            UINT32 v = 0u;
            if (FAILED(mt->GetUINT32(MF_MT_YUV_MATRIX, &v)) &&
                SUCCEEDED(m_pInputType->GetUINT32(MF_MT_YUV_MATRIX, &v))) {
                (void)mt->SetUINT32(MF_MT_YUV_MATRIX, v);
            }
            if (FAILED(mt->GetUINT32(MF_MT_VIDEO_PRIMARIES, &v)) &&
                SUCCEEDED(m_pInputType->GetUINT32(MF_MT_VIDEO_PRIMARIES, &v))) {
                (void)mt->SetUINT32(MF_MT_VIDEO_PRIMARIES, v);
            }
            if (FAILED(mt->GetUINT32(MF_MT_TRANSFER_FUNCTION, &v)) &&
                SUCCEEDED(m_pInputType->GetUINT32(MF_MT_TRANSFER_FUNCTION, &v))) {
                (void)mt->SetUINT32(MF_MT_TRANSFER_FUNCTION, v);
            }
            if (FAILED(mt->GetUINT32(MF_MT_VIDEO_NOMINAL_RANGE, &v)) &&
                SUCCEEDED(m_pInputType->GetUINT32(MF_MT_VIDEO_NOMINAL_RANGE, &v))) {
                (void)mt->SetUINT32(MF_MT_VIDEO_NOMINAL_RANGE, v);
            }
        }

        *ppType = mt;
        return S_OK;
    }

    /* ==================== D3D11 Device & DPB Management ==================== */
    void ReleaseDecoderResourcesLocked(void)
    {
        m_PoolGeneration++;
        if (m_pBridge) {
            m_pBridge->ResetPoolGeneration(m_PoolGeneration);
        }
        /* Destroy Node 1 video decoder context first so in-flight fences retire before DPB unmap */
        if (m_pVideoDecoder) {
            m_pVideoDecoder->Release();
            m_pVideoDecoder = NULL;
        }
        for (UINT32 i = 0u; i < VC7_MFT_MAX_DPB_POOL; ++i) {
            if (m_pSliceVdov[i]) {
                m_pSliceVdov[i]->Release();
                m_pSliceVdov[i] = NULL;
            }
            memset(&m_Dpb[i], 0, sizeof(m_Dpb[i]));
        }
        if (m_pStagingTex) {
            m_pStagingTex->Release();
            m_pStagingTex = NULL;
        }
        m_StagingWidth    = 0u;
        m_StagingHeight   = 0u;
        m_StagingBitDepth = 0u;
        if (m_pDpbTex) {
            m_pDpbTex->Release();
            m_pDpbTex = NULL;
        }
        m_DpbPoolSize     = 0u;
        m_DecoderWidth    = 0u;
        m_DecoderHeight   = 0u;
        m_DecoderBitDepth = 0u;
        m_AllocCursor     = 0u;
    }

    void CloseDxgiManagerLocked(void)
    {
        if (m_pDxgiManager && m_hDxgiDevice) {
            (void)m_pDxgiManager->CloseDeviceHandle(m_hDxgiDevice);
            m_hDxgiDevice = NULL;
        }
        if (m_pDxgiManager) {
            m_pDxgiManager->Release();
            m_pDxgiManager = NULL;
        }
    }

    void ReleaseInternalDeviceLocked(void)
    {
        if (m_pInternalCtx) {
            m_pInternalCtx->Release();
            m_pInternalCtx = NULL;
        }
        if (m_pInternalDev) {
            m_pInternalDev->Release();
            m_pInternalDev = NULL;
        }
    }

    HRESULT SetD3dManagerLocked(IUnknown *pUnkManager)
    {
        ReleaseDecoderResourcesLocked();
        CloseDxgiManagerLocked();

        if (!pUnkManager) {
            return S_OK;
        }

        IMFDXGIDeviceManager *mgr = NULL;
        HRESULT hr = pUnkManager->QueryInterface(__uuidof(IMFDXGIDeviceManager), (void **)&mgr);
        if (FAILED(hr) || !mgr) {
            return MF_E_UNSUPPORTED_D3D_TYPE;
        }

        HANDLE hDev = NULL;
        hr = mgr->OpenDeviceHandle(&hDev);
        if (FAILED(hr) || !hDev) {
            mgr->Release();
            return FAILED(hr) ? hr : MF_E_UNSUPPORTED_D3D_TYPE;
        }

        ID3D11Device *d3dDev = NULL;
        hr = mgr->LockDevice(hDev, __uuidof(ID3D11Device), (void **)&d3dDev, TRUE);
        if (FAILED(hr) || !d3dDev) {
            (void)mgr->CloseDeviceHandle(hDev);
            mgr->Release();
            return MF_E_UNSUPPORTED_D3D_TYPE;
        }

        BOOL isVc7 = VerifyVc7D3d11Device(d3dDev);
        if (isVc7) {
            ID3D10Multithread *mt = NULL;
            if (SUCCEEDED(d3dDev->QueryInterface(__uuidof(ID3D10Multithread), (void **)&mt)) && mt) {
                (void)mt->SetMultithreadProtected(TRUE);
                mt->Release();
            }
        }
        d3dDev->Release();
        (void)mgr->UnlockDevice(hDev, FALSE);

        if (!isVc7) {
            (void)mgr->CloseDeviceHandle(hDev);
            mgr->Release();
            return MF_E_UNSUPPORTED_D3D_TYPE;
        }

        ReleaseInternalDeviceLocked();
        m_pDxgiManager = mgr;
        m_hDxgiDevice  = hDev;
        return S_OK;
    }

    HRESULT EnsureInternalVc7DeviceLocked(ID3D11Device **ppDev, ID3D11DeviceContext **ppCtx)
    {
        if (m_pInternalDev && FAILED(m_pInternalDev->GetDeviceRemovedReason())) {
            ClearReadyQueueLocked();
            ReleaseDecoderResourcesLocked();
            ReleaseInternalDeviceLocked();
        }
        if (!m_pInternalDev || !m_pInternalCtx) {
            IDXGIFactory1 *fac = NULL;
            HRESULT hr = CreateDXGIFactory1(__uuidof(IDXGIFactory1), (void **)&fac);
            if (FAILED(hr) || !fac) return FAILED(hr) ? hr : E_FAIL;

            IDXGIAdapter1 *vc7Adapter = NULL;
            for (UINT i = 0u; ; ++i) {
                IDXGIAdapter1 *cand = NULL;
                if (fac->EnumAdapters1(i, &cand) == DXGI_ERROR_NOT_FOUND) break;
                DXGI_ADAPTER_DESC desc;
                if (SUCCEEDED(cand->GetDesc(&desc)) && IsVc7AdapterDesc(&desc)) {
                    vc7Adapter = cand;
                    break;
                }
                cand->Release();
            }
            fac->Release();
            if (!vc7Adapter) return MF_E_UNSUPPORTED_D3D_TYPE;

            D3D_FEATURE_LEVEL flReq[] = { D3D_FEATURE_LEVEL_11_0, D3D_FEATURE_LEVEL_10_1, D3D_FEATURE_LEVEL_10_0 };
            D3D_FEATURE_LEVEL flGot   = D3D_FEATURE_LEVEL_10_0;
            hr = D3D11CreateDevice(vc7Adapter, D3D_DRIVER_TYPE_UNKNOWN, NULL,
                                   D3D11_CREATE_DEVICE_VIDEO_SUPPORT, flReq, 3u,
                                   D3D11_SDK_VERSION, &m_pInternalDev, &flGot, &m_pInternalCtx);
            vc7Adapter->Release();
            if (FAILED(hr) || !m_pInternalDev || !m_pInternalCtx) {
                ReleaseInternalDeviceLocked();
                return FAILED(hr) ? hr : E_FAIL;
            }
            ID3D10Multithread *mt = NULL;
            if (SUCCEEDED(m_pInternalDev->QueryInterface(__uuidof(ID3D10Multithread), (void **)&mt)) && mt) {
                (void)mt->SetMultithreadProtected(TRUE);
                mt->Release();
            }
        }
        *ppDev = m_pInternalDev;
        (*ppDev)->AddRef();
        *ppCtx = m_pInternalCtx;
        (*ppCtx)->AddRef();
        return S_OK;
    }

    HRESULT AcquireD3dDeviceLocked(ID3D11Device **ppDev, ID3D11DeviceContext **ppCtx, BOOL *OutUnlockMgr)
    {
        *ppDev        = NULL;
        *ppCtx        = NULL;
        *OutUnlockMgr = FALSE;

        if (m_pDxgiManager) {
            HRESULT hrTest = m_pDxgiManager->TestDevice(m_hDxgiDevice);
            if (hrTest == MF_E_DXGI_NEW_VIDEO_DEVICE || FAILED(hrTest)) {
                ClearReadyQueueLocked();
                ReleaseDecoderResourcesLocked();
                if (m_hDxgiDevice) {
                    (void)m_pDxgiManager->CloseDeviceHandle(m_hDxgiDevice);
                    m_hDxgiDevice = NULL;
                }
                HRESULT hrOpen = m_pDxgiManager->OpenDeviceHandle(&m_hDxgiDevice);
                if (FAILED(hrOpen) || !m_hDxgiDevice) {
                    return FAILED(hrOpen) ? hrOpen : E_FAIL;
                }
            }

            ID3D11Device *dev = NULL;
            HRESULT hr = m_pDxgiManager->LockDevice(
                m_hDxgiDevice, __uuidof(ID3D11Device), (void **)&dev, TRUE);
            if (FAILED(hr) || !dev) {
                return FAILED(hr) ? hr : E_FAIL;
            }
            if (!VerifyVc7D3d11Device(dev)) {
                dev->Release();
                (void)m_pDxgiManager->UnlockDevice(m_hDxgiDevice, FALSE);
                return MF_E_UNSUPPORTED_D3D_TYPE;
            }
            ID3D11DeviceContext *ctx = NULL;
            dev->GetImmediateContext(&ctx);
            if (!ctx) {
                dev->Release();
                (void)m_pDxgiManager->UnlockDevice(m_hDxgiDevice, FALSE);
                return E_FAIL;
            }
            *ppDev        = dev;
            *ppCtx        = ctx;
            *OutUnlockMgr = TRUE;
            return S_OK;
        }

        return EnsureInternalVc7DeviceLocked(ppDev, ppCtx);
    }

    void ReleaseAcquiredD3dDeviceLocked(ID3D11Device *Dev, ID3D11DeviceContext *Ctx, BOOL UnlockMgr)
    {
        if (Ctx) Ctx->Release();
        if (Dev) Dev->Release();
        if (UnlockMgr && m_pDxgiManager && m_hDxgiDevice) {
            (void)m_pDxgiManager->UnlockDevice(m_hDxgiDevice, FALSE);
        }
    }

    HRESULT EnsureDecoderAndDpbReadyLocked(
        ID3D11Device *Dev,
        UINT32 Width,
        UINT32 Height,
        UINT32 BitDepth,
        UINT32 SpsMaxDpb)
    {
        UINT32 poolSlices = SpsMaxDpb + 10u;
        if (poolSlices < 16u) {
            poolSlices = 16u;
        }
        if (poolSlices > VC7_MFT_MAX_DPB_POOL) {
            poolSlices = VC7_MFT_MAX_DPB_POOL;
        }

        if (m_pVideoDecoder && m_pDpbTex &&
            m_DecoderWidth == Width && m_DecoderHeight == Height &&
            m_DecoderBitDepth == BitDepth && m_DpbPoolSize >= poolSlices) {
            return S_OK;
        }

        ReleaseDecoderResourcesLocked();

        ID3D11VideoDevice *vdev = NULL;
        HRESULT hr = Dev->QueryInterface(__uuidof(ID3D11VideoDevice), (void **)&vdev);
        if (FAILED(hr) || !vdev) return FAILED(hr) ? hr : E_FAIL;

        const GUID &profGuid = (BitDepth == 10u) ? kGuidHevcVldMain10 : kGuidHevcVldMain;
        DXGI_FORMAT dxgiFmt  = (BitDepth == 10u) ? DXGI_FORMAT_P010 : DXGI_FORMAT_NV12;

        D3D11_VIDEO_DECODER_DESC desc;
        memset(&desc, 0, sizeof(desc));
        desc.Guid         = profGuid;
        desc.SampleWidth  = Width;
        desc.SampleHeight = Height;
        desc.OutputFormat = dxgiFmt;

        UINT cfgCount = 0u;
        hr = vdev->GetVideoDecoderConfigCount(&desc, &cfgCount);
        if (FAILED(hr) || cfgCount == 0u) {
            vdev->Release();
            return FAILED(hr) ? hr : MF_E_UNSUPPORTED_D3D_TYPE;
        }

        D3D11_VIDEO_DECODER_CONFIG chosenCfg;
        memset(&chosenCfg, 0, sizeof(chosenCfg));
        BOOL foundCfg = FALSE;
        for (UINT i = 0u; i < cfgCount; ++i) {
            D3D11_VIDEO_DECODER_CONFIG c;
            if (SUCCEEDED(vdev->GetVideoDecoderConfig(&desc, i, &c)) && c.ConfigBitstreamRaw == 1u) {
                chosenCfg = c;
                foundCfg  = TRUE;
                break;
            }
        }
        if (!foundCfg) {
            vdev->Release();
            return MF_E_UNSUPPORTED_D3D_TYPE;
        }

        hr = vdev->CreateVideoDecoder(&desc, &chosenCfg, &m_pVideoDecoder);
        if (FAILED(hr) || !m_pVideoDecoder) {
            vdev->Release();
            return FAILED(hr) ? hr : E_FAIL;
        }

        /* Slices 1..N-1 are lazily backed on first decode use in KMD; sizing poolSlices to
         * clamp(SpsMaxDpb + 10, 16, 28) gives B-pyramid reorder + async display queues full
         * headroom while avoiding >350 MB of unnecessary <38-bit contiguous slice churn on 4K10. */

        D3D11_TEXTURE2D_DESC td;
        memset(&td, 0, sizeof(td));
        td.Width            = Width;
        td.Height           = Height;
        td.MipLevels        = 1u;
        td.ArraySize        = poolSlices;
        td.Format           = dxgiFmt;
        td.SampleDesc.Count = 1u;
        td.Usage            = D3D11_USAGE_DEFAULT;
        td.BindFlags        = D3D11_BIND_DECODER;

        hr = Dev->CreateTexture2D(&td, NULL, &m_pDpbTex);
        if (FAILED(hr) || !m_pDpbTex) {
            vdev->Release();
            ReleaseDecoderResourcesLocked();
            return FAILED(hr) ? hr : E_OUTOFMEMORY;
        }

        for (UINT32 s = 0u; s < poolSlices; ++s) {
            D3D11_VIDEO_DECODER_OUTPUT_VIEW_DESC vdovDesc;
            memset(&vdovDesc, 0, sizeof(vdovDesc));
            vdovDesc.DecodeProfile        = profGuid;
            vdovDesc.ViewDimension        = D3D11_VDOV_DIMENSION_TEXTURE2D;
            vdovDesc.Texture2D.ArraySlice = s;
            hr = vdev->CreateVideoDecoderOutputView(m_pDpbTex, &vdovDesc, &m_pSliceVdov[s]);
            if (FAILED(hr) || !m_pSliceVdov[s]) {
                vdev->Release();
                ReleaseDecoderResourcesLocked();
                return FAILED(hr) ? hr : E_FAIL;
            }
        }

        vdev->Release();
        m_DpbPoolSize     = poolSlices;
        m_DecoderWidth    = Width;
        m_DecoderHeight   = Height;
        m_DecoderBitDepth = BitDepth;
        return S_OK;
    }

    /* ==================== Parameter Set & Access Unit Processing ==================== */
    void ApplyActiveSpsGeometryLocked(UINT32 SpsId)
    {
        if (SpsId >= 16u || !m_Sps[SpsId].Valid) return;
        const HevcSps &s = m_Sps[SpsId];
        m_ActiveSpsId = SpsId;

        UINT32 newW     = s.PicWidthInLumaSamples;
        UINT32 newH     = s.PicHeightInLumaSamples;
        UINT32 newDepth = s.BitDepthLumaMinus8 + 8u;

        UINT32 subW = (s.ChromaFormatIdc == 1u || s.ChromaFormatIdc == 2u) ? 2u : 1u;
        UINT32 subH = (s.ChromaFormatIdc == 1u) ? 2u : 1u;
        UINT32 cropL = s.ConfWinLeftOffset * subW;
        UINT32 cropR = s.ConfWinRightOffset * subW;
        UINT32 cropT = s.ConfWinTopOffset * subH;
        UINT32 cropB = s.ConfWinBottomOffset * subH;

        m_CropLeft      = (cropL < newW) ? cropL : 0u;
        m_CropTop       = (cropT < newH) ? cropT : 0u;
        m_DisplayWidth  = ((cropL + cropR) < newW) ? (newW - cropL - cropR) : newW;
        m_DisplayHeight = ((cropT + cropB) < newH) ? (newH - cropT - cropB) : newH;

        if (s.HasTimingInfo && s.NumUnitsInTick > 0u && s.TimeScale > 0u && m_FrameRateNum == 0u) {
            m_FrameRateNum = s.TimeScale;
            m_FrameRateDen = s.NumUnitsInTick;
        }

        GUID reqSubtype = (newDepth == 10u) ? MFVideoFormat_P010 : MFVideoFormat_NV12;
        BOOL fmtChanged = FALSE;
        if (m_bOutputTypeSet) {
            UINT32 curW = (m_OutputCodedWidth  > 0u) ? m_OutputCodedWidth  : m_CodedWidth;
            UINT32 curH = (m_OutputCodedHeight > 0u) ? m_OutputCodedHeight : m_CodedHeight;
            if (newW != curW || newH != curH ||
                !IsEqualGUID(m_OutputSubtype, reqSubtype)) {
                fmtChanged = TRUE;
            }
        }

        m_CodedWidth    = newW;
        m_CodedHeight   = newH;
        m_BitDepth      = newDepth;
        m_BitDepthKnown = TRUE;

        if (fmtChanged && !m_PendingFormatChange) {
            DrainReorderBufferLocked();
            m_PendingFormatChange = TRUE;
            if (m_pEventQueue && !m_bShutdown) {
                (void)m_pEventQueue->QueueEventParamVar(
                    METransformHaveOutput, GUID_NULL, S_OK, NULL);
            }
        }
    }

    void ProcessNonVclNalLocked(UINT32 NalType, const UINT8 *Ptr, UINT32 Len)
    {
        if (NalType == 32u) {
            (void)ParseVpsNal(Ptr, Len, m_Vps);
        } else if (NalType == 33u) {
            UINT32 parsedSpsId = 0u;
            if (ParseSpsNal(Ptr, Len, m_Sps, &m_ScratchSps, &parsedSpsId)) {
                ApplyActiveSpsGeometryLocked(parsedSpsId);
            }
        } else if (NalType == 34u) {
            (void)ParsePpsNal(Ptr, Len, m_Sps, m_Pps);
        }
    }

    void ParseSequenceHeaderLocked(const UINT8 *Data, UINT32 Len)
    {
        if (!Data || Len < 4u) return;

        /* Check Annex-B start code first */
        if ((Data[0] == 0u && Data[1] == 0u && Data[2] == 1u) ||
            (Data[0] == 0u && Data[1] == 0u && Data[2] == 0u && Data[3] == 1u)) {
            HevcNalSpan spans[64];
            UINT32 count = SplitAnnexBNalus(Data, Len, spans, 64u);
            for (UINT32 i = 0u; i < count; ++i) {
                ProcessNonVclNalLocked(spans[i].NalType, spans[i].Ptr, spans[i].Len);
            }
            return;
        }

        /* ISO/IEC 14496-15 §8.3.3.1.2 HEVCDecoderConfigurationRecord (configurationVersion == 1) */
        if (Len >= 23u && Data[0] == 1u) {
            m_NalLengthSize = (UINT32)(Data[21] & 0x03u) + 1u;
            m_HasHvccConfig = TRUE;

            UINT32 hvccBitDepth = (UINT32)(Data[17] & 0x07u) + 8u;
            if (hvccBitDepth == 8u || hvccBitDepth == 10u) {
                m_BitDepth      = hvccBitDepth;
                m_BitDepthKnown = TRUE;
            }

            UINT32 numArrays = Data[22];
            UINT32 pos = 23u;
            for (UINT32 a = 0u; a < numArrays && pos + 3u <= Len; ++a) {
                UINT32 arrayNalType = Data[pos] & 0x3Fu;
                UINT32 numNalus     = ((UINT32)Data[pos + 1u] << 8u) | (UINT32)Data[pos + 2u];
                pos += 3u;
                for (UINT32 n = 0u; n < numNalus && pos + 2u <= Len; ++n) {
                    UINT32 nalLen = ((UINT32)Data[pos] << 8u) | (UINT32)Data[pos + 1u];
                    pos += 2u;
                    if (pos + nalLen > Len) return;
                    if (nalLen >= 2u) {
                        UINT32 hdrType = (Data[pos] >> 1u) & 0x3Fu;
                        ProcessNonVclNalLocked(hdrType ? hdrType : arrayNalType, Data + pos, nalLen);
                    }
                    pos += nalLen;
                }
            }
        }
    }

    static UINT32 SplitAnnexBNalus(
        const UINT8 *Buf,
        UINT32 Len,
        HevcNalSpan *OutSpans,
        UINT32 MaxSpans)
    {
        UINT32 count = 0u;
        UINT32 i = 0u;

        /* Advance to first 00 00 01 start code */
        while (i + 3u <= Len) {
            if (Buf[i] == 0u && Buf[i + 1u] == 0u && Buf[i + 2u] == 1u) {
                i += 3u;
                break;
            }
            i++;
        }
        if (i >= Len) return 0u;

        while (i < Len && count < MaxSpans) {
            UINT32 nalStart = i;
            UINT32 nextStart = Len;
            UINT32 nalEnd    = Len;

            while (i + 3u <= Len) {
                if (Buf[i] == 0u && Buf[i + 1u] == 0u && Buf[i + 2u] == 1u) {
                    nalEnd    = (i > nalStart && Buf[i - 1u] == 0u) ? (i - 1u) : i;
                    nextStart = i + 3u;
                    break;
                }
                i++;
            }

            /* Trim trailing zero_byte padding */
            while (nalEnd > nalStart && Buf[nalEnd - 1u] == 0u) {
                nalEnd--;
            }

            UINT32 nalLen = nalEnd - nalStart;
            if (nalLen >= 2u && (Buf[nalStart] & 0x80u) == 0u) {
                OutSpans[count].Ptr     = Buf + nalStart;
                OutSpans[count].Len     = nalLen;
                OutSpans[count].NalType = (Buf[nalStart] >> 1u) & 0x3Fu;
                count++;
            }

            if (nextStart >= Len) break;
            i = nextStart;
        }
        return count;
    }

    static BOOL TrySplitLengthPrefixedNalus(
        const UINT8 *Buf,
        UINT32 Len,
        UINT32 LengthBytes,
        HevcNalSpan *OutSpans,
        UINT32 MaxSpans,
        UINT32 *OutCount)
    {
        *OutCount = 0u;
        if (LengthBytes == 0u || LengthBytes > 4u || Len <= LengthBytes) {
            return FALSE;
        }

        UINT32 pos = 0u;
        UINT32 count = 0u;
        while (pos < Len) {
            if (pos + LengthBytes > Len) return FALSE;
            UINT32 nalLen = 0u;
            for (UINT32 b = 0u; b < LengthBytes; ++b) {
                nalLen = (nalLen << 8u) | (UINT32)Buf[pos + b];
            }
            pos += LengthBytes;
            if (nalLen == 0u) continue;
            if (nalLen < 2u || pos + nalLen > Len) {
                return FALSE;
            }
            /* Validate HEVC 2-byte NAL header: forbidden_zero_bit == 0, temporal_id_plus1 != 0 */
            if ((Buf[pos] & 0x80u) != 0u || (Buf[pos + 1u] & 0x07u) == 0u) {
                return FALSE;
            }
            if (count < MaxSpans) {
                OutSpans[count].Ptr     = Buf + pos;
                OutSpans[count].Len     = nalLen;
                OutSpans[count].NalType = (Buf[pos] >> 1u) & 0x3Fu;
                count++;
            }
            pos += nalLen;
        }
        *OutCount = count;
        return (pos == Len && count > 0u) ? TRUE : FALSE;
    }

    /* ==================== ITU-T §C.5.2.2 DPB Bumping & Reorder Queue ==================== */
    void PushSliceToReadyQueueLocked(UINT32 SliceIdx)
    {
        if (SliceIdx >= m_DpbPoolSize || !m_Dpb[SliceIdx].OutputNeeded || !m_pDpbTex ||
            m_ReadyCount >= VC7_MFT_MAX_READY_QUEUE) {
            return;
        }
        m_Dpb[SliceIdx].OutputNeeded = FALSE;

        LONGLONG pts = m_Dpb[SliceIdx].SampleTime;
        LONGLONG dur = m_Dpb[SliceIdx].SampleDuration;
        if (!m_Dpb[SliceIdx].HasSampleTime) {
            pts = m_NextFallbackPts;
        }
        LONGLONG defDur = (m_FrameRateNum > 0u)
            ? ((10000000ll * (LONGLONG)m_FrameRateDen) / (LONGLONG)m_FrameRateNum)
            : 166667ll;
        if (!m_Dpb[SliceIdx].HasSampleDuration || dur <= 0ll) {
            dur = defDur;
        }
        m_NextFallbackPts = pts + dur;

        UINT32 tail = (m_ReadyHead + m_ReadyCount) % VC7_MFT_MAX_READY_QUEUE;
        Vc7ReadyFrame &rf     = m_ReadyQueue[tail];
        if (rf.pDpbTex) {
            rf.pDpbTex->Release();
            rf.pDpbTex = NULL;
        }
        rf.pDpbTex            = m_pDpbTex;
        rf.pDpbTex->AddRef();
        rf.PoolGen            = m_PoolGeneration;
        rf.SliceIdx           = SliceIdx;
        rf.Width              = m_DecoderWidth;
        rf.Height             = m_DecoderHeight;
        rf.BitDepth           = m_DecoderBitDepth;
        rf.HasSampleTime      = TRUE;
        rf.SampleTime         = pts;
        rf.HasSampleDuration  = TRUE;
        rf.SampleDuration     = dur;
        rf.IsCleanPoint       = m_Dpb[SliceIdx].IsCleanPoint;
        rf.HasMarkerAfter     = FALSE;
        rf.MarkerContext      = 0u;

        m_Dpb[SliceIdx].InReadyQueue = TRUE;
        m_ReadyCount++;

        if (!m_PendingFormatChange && m_pEventQueue && !m_bShutdown) {
            (void)m_pEventQueue->QueueEventParamVar(METransformHaveOutput, GUID_NULL, S_OK, NULL);
        }
    }

    BOOL BumpEarliestOutputPictureLocked(void)
    {
        if (m_ReadyCount >= VC7_MFT_MAX_READY_QUEUE) {
            return FALSE;
        }
        UINT32 bestIdx = 0xFFFFFFFFu;
        for (UINT32 i = 0u; i < m_DpbPoolSize; ++i) {
            if (!m_Dpb[i].OutputNeeded) continue;
            if (bestIdx == 0xFFFFFFFFu ||
                m_Dpb[i].OutputEpoch < m_Dpb[bestIdx].OutputEpoch ||
                (m_Dpb[i].OutputEpoch == m_Dpb[bestIdx].OutputEpoch &&
                 m_Dpb[i].Poc < m_Dpb[bestIdx].Poc)) {
                bestIdx = i;
            }
        }
        if (bestIdx == 0xFFFFFFFFu) {
            return FALSE;
        }
        PushSliceToReadyQueueLocked(bestIdx);
        return TRUE;
    }

    void DrainReorderBufferLocked(void)
    {
        while (BumpEarliestOutputPictureLocked()) {
        }
    }

    void ResetPostDrainStreamRefsLocked(void)
    {
        m_HasPrevTid0       = FALSE;
        m_PrevTid0PocLsb    = 0;
        m_PrevTid0PocMsb    = 0;
        m_SkipRaslBeforePoc = MININT32;
        m_OutputEpoch++;
        for (UINT32 i = 0u; i < VC7_MFT_MAX_DPB_POOL; ++i) {
            m_Dpb[i].IsRef      = FALSE;
            m_Dpb[i].IsLongTerm = FALSE;
            /* InReadyQueue and Bridge->DisplayRefs stay intact for queued frames */
        }
    }

    UINT32 CountDpbOutputNeededLocked(void) const
    {
        UINT32 n = 0u;
        for (UINT32 i = 0u; i < m_DpbPoolSize; ++i) {
            if (m_Dpb[i].OutputNeeded) n++;
        }
        return n;
    }

    UINT32 CountDpbActiveLocked(void) const
    {
        UINT32 n = 0u;
        for (UINT32 i = 0u; i < m_DpbPoolSize; ++i) {
            if (m_Dpb[i].IsRef || m_Dpb[i].OutputNeeded) n++;
        }
        return n;
    }

    UINT32 AllocateFreeDpbSliceLocked(void)
    {
        /* Prefer lowest free slice index first so KMD's lazy per-slice allocator backs only
         * the active DPB + display working set instead of cycling through all 16 slots. */
        for (UINT32 idx = 0u; idx < m_DpbPoolSize; ++idx) {
            if (!m_Dpb[idx].IsRef && !m_Dpb[idx].OutputNeeded &&
                !m_Dpb[idx].InReadyQueue && !IsSliceDisplayBusyLocked(idx)) {
                return idx;
            }
        }
        /* Reclaim oldest unreferenced OutputNeeded picture if pool is saturated */
        if (BumpEarliestOutputPictureLocked()) {
            for (UINT32 i = 0u; i < m_DpbPoolSize; ++i) {
                if (!m_Dpb[i].IsRef && !m_Dpb[i].OutputNeeded &&
                    !m_Dpb[i].InReadyQueue && !IsSliceDisplayBusyLocked(i)) {
                    return i;
                }
            }
        }
        return 0xFFFFFFFFu;
    }

    /* ==================== Full Frame Decode Submission (Node 1 D3D11VA) ==================== */
    HRESULT ProcessCompressedAccessUnitLocked(
        const UINT8 *Buf,
        UINT32 Len,
        BOOL HasSampleTime,
        LONGLONG SampleTime,
        BOOL HasSampleDuration,
        LONGLONG SampleDuration)
    {
        HevcNalSpan *spans = m_NalSpans;
        UINT32 nalCount = 0u;

        BOOL startsWith4ByteSc = (Len >= 4u && Buf[0] == 0u && Buf[1] == 0u &&
                                  Buf[2] == 0u && Buf[3] == 1u) ? TRUE : FALSE;
        if (!startsWith4ByteSc && m_HasHvccConfig &&
            TrySplitLengthPrefixedNalus(Buf, Len, m_NalLengthSize,
                                        spans, VC7_MFT_MAX_NALUS_PER_AU, &nalCount)) {
            /* Parsed length-prefixed hvcC access unit */
        } else if (!startsWith4ByteSc &&
                   TrySplitLengthPrefixedNalus(Buf, Len, 4u,
                                               spans, VC7_MFT_MAX_NALUS_PER_AU, &nalCount)) {
            /* Parsed 4-byte length-prefixed access unit */
        } else {
            nalCount = SplitAnnexBNalus(Buf, Len, spans, VC7_MFT_MAX_NALUS_PER_AU);
        }

        if (nalCount == 0u) {
            return S_OK;
        }

        HevcNalSpan *vclSlices = m_VclSlices;
        UINT32 vclCount = 0u;
        for (UINT32 i = 0u; i < nalCount; ++i) {
            UINT32 nt = spans[i].NalType;
            if (nt == 32u || nt == 33u || nt == 34u) {
                ProcessNonVclNalLocked(nt, spans[i].Ptr, spans[i].Len);
            } else if (nt <= 9u || (nt >= 16u && nt <= 21u)) {
                if (vclCount < VC7_MFT_MAX_FRAME_SLICES) {
                    vclSlices[vclCount++] = spans[i];
                }
            }
        }

        if (vclCount == 0u) {
            return S_OK;
        }

        HevcFirstSliceInfo fsi;
        if (!ParseFirstSliceHeaderForDpb(vclSlices[0].Ptr, vclSlices[0].Len, m_Sps, m_Pps, &fsi)) {
            return S_OK;
        }

        const HevcPps &pps = m_Pps[fsi.PpsId];
        const HevcSps &sps = m_Sps[pps.SpsId];
        ApplyActiveSpsGeometryLocked(pps.SpsId);

        UINT32 nalType     = fsi.NalUnitType;
        BOOL isIdr         = (nalType == 19u || nalType == 20u) ? TRUE : FALSE;
        BOOL isBla         = (nalType >= 16u && nalType <= 18u) ? TRUE : FALSE;
        BOOL isCra         = (nalType == 21u) ? TRUE : FALSE;
        BOOL isIrap        = (nalType >= 16u && nalType <= 23u) ? TRUE : FALSE;
        BOOL isRasl        = (nalType == 8u || nalType == 9u) ? TRUE : FALSE;
        BOOL isRadl        = (nalType == 6u || nalType == 7u) ? TRUE : FALSE;
        BOOL isSlnr        = (nalType == 0u || nalType == 2u || nalType == 4u) ? TRUE : FALSE;
        BOOL isRefPic      = (!isSlnr && nalType != 6u && nalType != 8u) ? TRUE : FALSE;
        BOOL noRaslOutput  = (isIdr || isBla || (isCra && !m_HasPrevTid0)) ? TRUE : FALSE;

        /* 1. ITU-T §8.3.1 Picture Order Count (POC) derivation */
        const INT32 maxPocLsb = 1 << (sps.Log2MaxPicOrderCntLsbMinus4 + 4u);
        INT32 pocMsb = 0;
        INT32 currPoc = 0;

        if (isIdr || isBla) {
            if (fsi.NoOutputOfPriorPicsFlag) {
                for (UINT32 i = 0u; i < m_DpbPoolSize; ++i) {
                    m_Dpb[i].OutputNeeded = FALSE;
                }
            } else {
                DrainReorderBufferLocked();
            }
            for (UINT32 i = 0u; i < m_DpbPoolSize; ++i) {
                m_Dpb[i].IsRef      = FALSE;
                m_Dpb[i].IsLongTerm = FALSE;
            }
            m_OutputEpoch++;
            pocMsb  = 0;
            currPoc = isIdr ? 0 : (INT32)fsi.PicOrderCntLsb;
        } else if (!m_HasPrevTid0) {
            pocMsb  = 0;
            currPoc = (INT32)fsi.PicOrderCntLsb;
        } else {
            INT32 pocLsb = (INT32)fsi.PicOrderCntLsb;
            if ((pocLsb < m_PrevTid0PocLsb) && ((m_PrevTid0PocLsb - pocLsb) >= (maxPocLsb / 2))) {
                pocMsb = m_PrevTid0PocMsb + maxPocLsb;
            } else if ((pocLsb > m_PrevTid0PocLsb) && ((pocLsb - m_PrevTid0PocLsb) > (maxPocLsb / 2))) {
                pocMsb = m_PrevTid0PocMsb - maxPocLsb;
            } else {
                pocMsb = m_PrevTid0PocMsb;
            }
            currPoc = pocMsb + pocLsb;
        }

        if (noRaslOutput) {
            m_SkipRaslBeforePoc = currPoc;
        }
        if (isRasl && currPoc < m_SkipRaslBeforePoc) {
            /* Skip undecodable open-GOP RASL picture after CRA/BLA start or seek */
            return S_OK;
        }

        if (fsi.TemporalId == 0u && !isRasl && !isRadl && !isSlnr) {
            m_PrevTid0PocLsb = isIdr ? 0 : (INT32)fsi.PicOrderCntLsb;
            m_PrevTid0PocMsb = pocMsb;
            m_HasPrevTid0    = TRUE;
        }

        /* 2. Ensure decoder + SAND128 DPB pool are initialized; on steady-state frames skip
         *    IMFDXGIDeviceManager::LockDevice until CPU RPS/DPB/PicParams setup completes so
         *    IMFMediaEngine::TransferVideoFrame on the render thread never stalls behind CPU prep. */
        UINT32 maxSubIdx  = sps.MaxSubLayersMinus1;
        UINT32 spsMaxDpb  = sps.MaxDecPicBufferingMinus1[maxSubIdx] + 1u;
        UINT32 maxReorder = sps.MaxNumReorderPics[maxSubIdx];
        UINT32 reqPoolSlices = spsMaxDpb + 10u;
        if (reqPoolSlices < 16u) reqPoolSlices = 16u;
        if (reqPoolSlices > VC7_MFT_MAX_DPB_POOL) reqPoolSlices = VC7_MFT_MAX_DPB_POOL;

        BOOL d3dHealthy = FALSE;
        if (m_pDxgiManager) {
            d3dHealthy = (m_hDxgiDevice != NULL && SUCCEEDED(m_pDxgiManager->TestDevice(m_hDxgiDevice)))
                ? TRUE : FALSE;
        } else if (m_pInternalDev) {
            d3dHealthy = SUCCEEDED(m_pInternalDev->GetDeviceRemovedReason()) ? TRUE : FALSE;
        }
        BOOL poolReady = (d3dHealthy && m_pVideoDecoder != NULL && m_pDpbTex != NULL &&
                          m_DecoderWidth == m_CodedWidth && m_DecoderHeight == m_CodedHeight &&
                          m_DecoderBitDepth == m_BitDepth && m_DpbPoolSize >= reqPoolSlices)
            ? TRUE : FALSE;

        if (!poolReady) {
            ID3D11Device *initDev = NULL;
            ID3D11DeviceContext *initCtx = NULL;
            BOOL initUnlock = FALSE;
            HRESULT hrInit = AcquireD3dDeviceLocked(&initDev, &initCtx, &initUnlock);
            if (FAILED(hrInit)) {
                return hrInit;
            }
            hrInit = EnsureDecoderAndDpbReadyLocked(
                initDev, m_CodedWidth, m_CodedHeight, m_BitDepth, spsMaxDpb);
            ReleaseAcquiredD3dDeviceLocked(initDev, initCtx, initUnlock);
            if (FAILED(hrInit)) {
                return hrInit;
            }
        }

        /* 3. ITU-T §8.3.2 Reference Picture Set (RPS) marking & RefPicList construction */
        UCHAR stCurrBeforeSlot[8];
        UCHAR stCurrAfterSlot[8];
        UCHAR ltCurrSlot[8];
        memset(stCurrBeforeSlot, 0xFF, sizeof(stCurrBeforeSlot));
        memset(stCurrAfterSlot,  0xFF, sizeof(stCurrAfterSlot));
        memset(ltCurrSlot,       0xFF, sizeof(ltCurrSlot));
        UINT32 nStBefore = 0u, nStAfter = 0u, nLtCurr = 0u;

        if (!isIdr && !isBla) {
            BOOL keepRef[VC7_MFT_MAX_DPB_POOL] = { FALSE };
            BOOL keepLt[VC7_MFT_MAX_DPB_POOL]  = { FALSE };

            /* Long-term RPS matching */
            for (UINT32 i = 0u; i < fsi.NumLtPicsTotal; ++i) {
                INT32 targetPoc = fsi.LtPocLsb[i];
                BOOL exactPoc   = fsi.LtDeltaPocMsbPresent[i];
                if (exactPoc) {
                    INT32 currMsb = currPoc - (currPoc & (maxPocLsb - 1));
                    targetPoc = currMsb - (INT32)fsi.LtDeltaPocMsbCycle[i] * maxPocLsb + fsi.LtPocLsb[i];
                }
                for (UINT32 s = 0u; s < m_DpbPoolSize; ++s) {
                    if (!m_Dpb[s].IsRef || m_Dpb[s].OutputEpoch != m_OutputEpoch) continue;
                    BOOL match = exactPoc
                        ? (m_Dpb[s].Poc == targetPoc)
                        : ((m_Dpb[s].Poc & (maxPocLsb - 1)) == targetPoc);
                    if (match) {
                        keepRef[s] = TRUE;
                        keepLt[s]  = TRUE;
                        if (fsi.LtUsedByCurr[i] && nLtCurr < 8u) {
                            ltCurrSlot[nLtCurr++] = (UCHAR)s;
                        }
                        break;
                    }
                }
            }

            /* Short-term S0 (negative delta -> StCurrBefore / StFoll) */
            for (UINT32 i = 0u; i < fsi.ActiveStRps.NumNegativePics; ++i) {
                INT32 refPoc = currPoc + fsi.ActiveStRps.DeltaPocS0[i];
                for (UINT32 s = 0u; s < m_DpbPoolSize; ++s) {
                    if (m_Dpb[s].IsRef && !keepLt[s] &&
                        m_Dpb[s].OutputEpoch == m_OutputEpoch && m_Dpb[s].Poc == refPoc) {
                        keepRef[s] = TRUE;
                        if (fsi.ActiveStRps.UsedByCurrPicS0[i] && nStBefore < 8u) {
                            stCurrBeforeSlot[nStBefore++] = (UCHAR)s;
                        }
                        break;
                    }
                }
            }

            /* Short-term S1 (positive delta -> StCurrAfter / StFoll) */
            for (UINT32 i = 0u; i < fsi.ActiveStRps.NumPositivePics; ++i) {
                INT32 refPoc = currPoc + fsi.ActiveStRps.DeltaPocS1[i];
                for (UINT32 s = 0u; s < m_DpbPoolSize; ++s) {
                    if (m_Dpb[s].IsRef && !keepLt[s] &&
                        m_Dpb[s].OutputEpoch == m_OutputEpoch && m_Dpb[s].Poc == refPoc) {
                        keepRef[s] = TRUE;
                        if (fsi.ActiveStRps.UsedByCurrPicS1[i] && nStAfter < 8u) {
                            stCurrAfterSlot[nStAfter++] = (UCHAR)s;
                        }
                        break;
                    }
                }
            }

            for (UINT32 s = 0u; s < m_DpbPoolSize; ++s) {
                m_Dpb[s].IsRef      = keepRef[s];
                m_Dpb[s].IsLongTerm = keepLt[s];
            }
        }

        /* ITU-T §C.5.2.2 pre-decode DPB fullness bumping */
        while (CountDpbActiveLocked() >= spsMaxDpb && CountDpbOutputNeededLocked() > 0u) {
            if (!BumpEarliestOutputPictureLocked()) break;
        }

        UINT32 dstSlice = AllocateFreeDpbSliceLocked();
        if (dstSlice >= m_DpbPoolSize) {
            return E_OUTOFMEMORY;
        }

        /* 4. Populate DXVA_PicParams_HEVC */
        DXVA_PicParams_HEVC pp;
        memset(&pp, 0, sizeof(pp));

        UINT32 log2MinCb = sps.Log2MinLumaCodingBlockSizeMinus3 + 3u;
        pp.PicWidthInMinCbsY  = (USHORT)(sps.PicWidthInLumaSamples >> log2MinCb);
        pp.PicHeightInMinCbsY = (USHORT)(sps.PicHeightInLumaSamples >> log2MinCb);

        pp.chroma_format_idc                       = sps.ChromaFormatIdc;
        pp.separate_colour_plane_flag              = sps.SeparateColourPlaneFlag;
        pp.bit_depth_luma_minus8                   = sps.BitDepthLumaMinus8;
        pp.bit_depth_chroma_minus8                 = sps.BitDepthChromaMinus8;
        pp.log2_max_pic_order_cnt_lsb_minus4       = sps.Log2MaxPicOrderCntLsbMinus4;
        pp.NoPicReorderingFlag                     = (maxReorder == 0u) ? 1u : 0u;
        pp.NoBiPredFlag                            = 0u;

        pp.CurrPic.Index7Bits     = (UCHAR)dstSlice;
        pp.CurrPic.AssociatedFlag = 0u;

        pp.sps_max_dec_pic_buffering_minus1         = (UCHAR)sps.MaxDecPicBufferingMinus1[maxSubIdx];
        pp.log2_min_luma_coding_block_size_minus3   = (UCHAR)sps.Log2MinLumaCodingBlockSizeMinus3;
        pp.log2_diff_max_min_luma_coding_block_size = (UCHAR)sps.Log2DiffMaxMinLumaCodingBlockSize;
        pp.log2_min_transform_block_size_minus2     = (UCHAR)sps.Log2MinLumaTransformBlockSizeMinus2;
        pp.log2_diff_max_min_transform_block_size   = (UCHAR)sps.Log2DiffMaxMinLumaTransformBlockSize;
        pp.max_transform_hierarchy_depth_inter      = (UCHAR)sps.MaxTransformHierarchyDepthInter;
        pp.max_transform_hierarchy_depth_intra      = (UCHAR)sps.MaxTransformHierarchyDepthIntra;
        pp.num_short_term_ref_pic_sets              = (UCHAR)sps.NumShortTermRefPicSets;
        pp.num_long_term_ref_pics_sps               = (UCHAR)sps.NumLongTermRefPicsSps;

        pp.num_ref_idx_l0_default_active_minus1     = (UCHAR)pps.NumRefIdxL0DefaultActiveMinus1;
        pp.num_ref_idx_l1_default_active_minus1     = (UCHAR)pps.NumRefIdxL1DefaultActiveMinus1;
        pp.init_qp_minus26                          = (CHAR)Clip3I32(-64, 63, pps.InitQpMinus26);
        pp.ucNumDeltaPocsOfRefRpsIdx                = (UCHAR)fsi.NumDeltaPocsOfRefRpsIdx;

        pp.scaling_list_enabled_flag                    = sps.ScalingListEnabledFlag;
        pp.amp_enabled_flag                             = sps.AmpEnabledFlag;
        pp.sample_adaptive_offset_enabled_flag          = sps.SampleAdaptiveOffsetEnabledFlag;
        pp.pcm_enabled_flag                             = sps.PcmEnabledFlag;
        pp.pcm_sample_bit_depth_luma_minus1             = sps.PcmSampleBitDepthLumaMinus1;
        pp.pcm_sample_bit_depth_chroma_minus1           = sps.PcmSampleBitDepthChromaMinus1;
        pp.log2_min_pcm_luma_coding_block_size_minus3   = sps.Log2MinPcmLumaCodingBlockSizeMinus3;
        pp.log2_diff_max_min_pcm_luma_coding_block_size = sps.Log2DiffMaxMinPcmLumaCodingBlockSize;
        pp.pcm_loop_filter_disabled_flag                = sps.PcmLoopFilterDisabledFlag;
        pp.long_term_ref_pics_present_flag              = sps.LongTermRefPicsPresentFlag;
        pp.sps_temporal_mvp_enabled_flag                = sps.SpsTemporalMvpEnabledFlag;
        pp.strong_intra_smoothing_enabled_flag          = sps.StrongIntraSmoothingEnabledFlag;

        pp.dependent_slice_segments_enabled_flag        = pps.DependentSliceSegmentsEnabledFlag;
        pp.output_flag_present_flag                     = pps.OutputFlagPresentFlag;
        pp.num_extra_slice_header_bits                  = pps.NumExtraSliceHeaderBits;
        pp.sign_data_hiding_enabled_flag                = pps.SignDataHidingEnabledFlag;
        pp.cabac_init_present_flag                      = pps.CabacInitPresentFlag;
        pp.constrained_intra_pred_flag                  = pps.ConstrainedIntraPredFlag;
        pp.transform_skip_enabled_flag                  = pps.TransformSkipEnabledFlag;
        pp.cu_qp_delta_enabled_flag                     = pps.CuQpDeltaEnabledFlag;
        pp.pps_slice_chroma_qp_offsets_present_flag     = pps.PpsSliceChromaQpOffsetsPresentFlag;
        pp.weighted_pred_flag                           = pps.WeightedPredFlag;
        pp.weighted_bipred_flag                         = pps.WeightedBipredFlag;
        pp.transquant_bypass_enabled_flag               = pps.TransquantBypassEnabledFlag;
        pp.tiles_enabled_flag                           = pps.TilesEnabledFlag;
        pp.entropy_coding_sync_enabled_flag             = pps.EntropyCodingSyncEnabledFlag;
        pp.uniform_spacing_flag                         = pps.UniformSpacingFlag;
        pp.loop_filter_across_tiles_enabled_flag        = pps.LoopFilterAcrossTilesEnabledFlag;
        pp.pps_loop_filter_across_slices_enabled_flag   = pps.PpsLoopFilterAcrossSlicesEnabledFlag;
        pp.deblocking_filter_override_enabled_flag      = pps.DeblockingFilterOverrideEnabledFlag;
        pp.pps_deblocking_filter_disabled_flag          = pps.PpsDeblockingFilterDisabledFlag;
        pp.lists_modification_present_flag              = pps.ListsModificationPresentFlag;
        pp.slice_segment_header_extension_present_flag  = pps.SliceSegmentHeaderExtensionPresentFlag;
        pp.IrapPicFlag                                  = isIrap ? 1u : 0u;
        pp.IdrPicFlag                                   = isIdr ? 1u : 0u;
        pp.IntraPicFlag                                 = (isIrap || fsi.SliceType == 2u) ? 1u : 0u;

        pp.pps_cb_qp_offset                 = (CHAR)Clip3I32(-12, 12, pps.PpsCbQpOffset);
        pp.pps_cr_qp_offset                 = (CHAR)Clip3I32(-12, 12, pps.PpsCrQpOffset);
        pp.num_tile_columns_minus1          = (UCHAR)pps.NumTileColumnsMinus1;
        pp.num_tile_rows_minus1             = (UCHAR)pps.NumTileRowsMinus1;
        memcpy(pp.column_width_minus1, pps.ColumnWidthMinus1, sizeof(pp.column_width_minus1));
        memcpy(pp.row_height_minus1,   pps.RowHeightMinus1,   sizeof(pp.row_height_minus1));
        pp.diff_cu_qp_delta_depth           = (UCHAR)pps.DiffCuQpDeltaDepth;
        pp.pps_beta_offset_div2             = (CHAR)Clip3I32(-6, 6, pps.PpsBetaOffsetDiv2);
        pp.pps_tc_offset_div2               = (CHAR)Clip3I32(-6, 6, pps.PpsTcOffsetDiv2);
        pp.log2_parallel_merge_level_minus2 = (UCHAR)pps.Log2ParallelMergeLevelMinus2;
        pp.CurrPicOrderCntVal               = currPoc;

        for (UINT32 i = 0u; i < 15u; ++i) {
            pp.RefPicList[i].bPicEntry = 0xFFu;
        }
        for (UINT32 i = 0u; i < 8u; ++i) {
            pp.RefPicSetStCurrBefore[i] = 0xFFu;
            pp.RefPicSetStCurrAfter[i]  = 0xFFu;
            pp.RefPicSetLtCurr[i]       = 0xFFu;
        }

        UCHAR slotToRefListIdx[VC7_MFT_MAX_DPB_POOL];
        memset(slotToRefListIdx, 0xFF, sizeof(slotToRefListIdx));
        UINT32 refIdx = 0u;
        for (UINT32 s = 0u; s < m_DpbPoolSize && refIdx < 15u; ++s) {
            if (!m_Dpb[s].IsRef) continue;
            pp.RefPicList[refIdx].Index7Bits     = (UCHAR)s;
            pp.RefPicList[refIdx].AssociatedFlag = m_Dpb[s].IsLongTerm ? 1u : 0u;
            pp.PicOrderCntValList[refIdx]        = m_Dpb[s].Poc;
            slotToRefListIdx[s]                  = (UCHAR)refIdx;
            refIdx++;
        }

        for (UINT32 i = 0u; i < nStBefore && i < 8u; ++i) {
            pp.RefPicSetStCurrBefore[i] = slotToRefListIdx[stCurrBeforeSlot[i]];
        }
        for (UINT32 i = 0u; i < nStAfter && i < 8u; ++i) {
            pp.RefPicSetStCurrAfter[i] = slotToRefListIdx[stCurrAfterSlot[i]];
        }
        for (UINT32 i = 0u; i < nLtCurr && i < 8u; ++i) {
            pp.RefPicSetLtCurr[i] = slotToRefListIdx[ltCurrSlot[i]];
        }
        pp.StatusReportFeedbackNumber = (m_StatusFeedback++ | 1u);

        /* 5. Acquire D3D11Device solely around ID3D11VideoContext submission (minimal LockDevice hold) */
        ID3D11Device *dev = NULL;
        ID3D11DeviceContext *ctx = NULL;
        BOOL unlockMgr = FALSE;
        HRESULT hr = AcquireD3dDeviceLocked(&dev, &ctx, &unlockMgr);
        if (FAILED(hr)) {
            return hr;
        }
        if (!m_pVideoDecoder || !m_pDpbTex ||
            dstSlice >= m_DpbPoolSize || dstSlice >= VC7_MFT_MAX_DPB_POOL ||
            !m_pSliceVdov[dstSlice]) {
            hr = EnsureDecoderAndDpbReadyLocked(dev, m_CodedWidth, m_CodedHeight, m_BitDepth, spsMaxDpb);
            if (SUCCEEDED(hr)) {
                dstSlice = AllocateFreeDpbSliceLocked();
                pp.CurrPic.Index7Bits = (UCHAR)dstSlice;
                for (UINT32 i = 0u; i < 15u; ++i) {
                    pp.RefPicList[i].bPicEntry = 0xFFu;
                }
                for (UINT32 i = 0u; i < 8u; ++i) {
                    pp.RefPicSetStCurrBefore[i] = 0xFFu;
                    pp.RefPicSetStCurrAfter[i]  = 0xFFu;
                    pp.RefPicSetLtCurr[i]       = 0xFFu;
                }
            }
            if (FAILED(hr) || dstSlice >= m_DpbPoolSize || dstSlice >= VC7_MFT_MAX_DPB_POOL ||
                !m_pSliceVdov[dstSlice]) {
                ReleaseAcquiredD3dDeviceLocked(dev, ctx, unlockMgr);
                return FAILED(hr) ? hr : E_FAIL;
            }
        }

        ID3D11VideoContext *vctx = NULL;
        hr = ctx->QueryInterface(__uuidof(ID3D11VideoContext), (void **)&vctx);
        if (FAILED(hr) || !vctx) {
            ReleaseAcquiredD3dDeviceLocked(dev, ctx, unlockMgr);
            return FAILED(hr) ? hr : E_FAIL;
        }

        hr = vctx->DecoderBeginFrame(m_pVideoDecoder, m_pSliceVdov[dstSlice], 0u, NULL);
        if (SUCCEEDED(hr)) {
            D3D11_VIDEO_DECODER_BUFFER_DESC bds[4];
            memset(bds, 0, sizeof(bds));
            UINT numBufs = 0u;

            void *pBuf = NULL;
            UINT bufSz = 0u;

            /* Picture Parameters */
            hr = vctx->GetDecoderBuffer(m_pVideoDecoder, D3D11_VIDEO_DECODER_BUFFER_PICTURE_PARAMETERS,
                                        &bufSz, &pBuf);
            if (SUCCEEDED(hr) && pBuf && bufSz >= sizeof(pp)) {
                memcpy(pBuf, &pp, sizeof(pp));
                (void)vctx->ReleaseDecoderBuffer(m_pVideoDecoder,
                                                 D3D11_VIDEO_DECODER_BUFFER_PICTURE_PARAMETERS);
                bds[numBufs].BufferType = D3D11_VIDEO_DECODER_BUFFER_PICTURE_PARAMETERS;
                bds[numBufs].DataSize   = sizeof(pp);
                numBufs++;
            } else if (SUCCEEDED(hr)) {
                (void)vctx->ReleaseDecoderBuffer(m_pVideoDecoder,
                                                 D3D11_VIDEO_DECODER_BUFFER_PICTURE_PARAMETERS);
                hr = E_FAIL;
            }

            /* Inverse Quantization Matrix */
            if (SUCCEEDED(hr) && sps.ScalingListEnabledFlag) {
                hr = vctx->GetDecoderBuffer(m_pVideoDecoder,
                                            D3D11_VIDEO_DECODER_BUFFER_INVERSE_QUANTIZATION_MATRIX,
                                            &bufSz, &pBuf);
                if (SUCCEEDED(hr) && pBuf && bufSz >= sizeof(DXVA_Qmatrix_HEVC)) {
                    memcpy(pBuf, &pps.ScalingList, sizeof(DXVA_Qmatrix_HEVC));
                    (void)vctx->ReleaseDecoderBuffer(
                        m_pVideoDecoder, D3D11_VIDEO_DECODER_BUFFER_INVERSE_QUANTIZATION_MATRIX);
                    bds[numBufs].BufferType = D3D11_VIDEO_DECODER_BUFFER_INVERSE_QUANTIZATION_MATRIX;
                    bds[numBufs].DataSize   = sizeof(DXVA_Qmatrix_HEVC);
                    numBufs++;
                } else if (SUCCEEDED(hr)) {
                    (void)vctx->ReleaseDecoderBuffer(
                        m_pVideoDecoder, D3D11_VIDEO_DECODER_BUFFER_INVERSE_QUANTIZATION_MATRIX);
                    hr = E_FAIL;
                }
            }

            /* Bitstream + Slice Control (stored in Vc7HevcMft member to keep worker stack < 2 KB) */
            DXVA_Slice_HEVC_Short *sliceShort = m_SliceShort;
            UINT32 writtenSlices = 0u;
            UINT32 totalBsBytes  = 0u;

            if (SUCCEEDED(hr)) {
                hr = vctx->GetDecoderBuffer(m_pVideoDecoder, D3D11_VIDEO_DECODER_BUFFER_BITSTREAM,
                                            &bufSz, &pBuf);
                if (SUCCEEDED(hr) && pBuf && bufSz >= 3u) {
                    UINT8 *dstBs = (UINT8 *)pBuf;
                    for (UINT32 si = 0u; si < vclCount && writtenSlices < VC7_MFT_MAX_FRAME_SLICES; ++si) {
                        UINT32 nalLen = vclSlices[si].Len;
                        if (totalBsBytes > bufSz || 3u > (bufSz - totalBsBytes) ||
                            nalLen > (bufSz - totalBsBytes - 3u)) {
                            break;
                        }
                        UINT32 chunkBytes = 3u + nalLen;
                        dstBs[totalBsBytes + 0u] = 0x00u;
                        dstBs[totalBsBytes + 1u] = 0x00u;
                        dstBs[totalBsBytes + 2u] = 0x01u;
                        memcpy(dstBs + totalBsBytes + 3u, vclSlices[si].Ptr, nalLen);

                        sliceShort[writtenSlices].BSNALunitDataLocation = totalBsBytes;
                        sliceShort[writtenSlices].SliceBytesInBuffer    = chunkBytes;
                        sliceShort[writtenSlices].wBadSliceChopping     = 0u;
                        writtenSlices++;
                        totalBsBytes += chunkBytes;
                    }
                    (void)vctx->ReleaseDecoderBuffer(m_pVideoDecoder,
                                                     D3D11_VIDEO_DECODER_BUFFER_BITSTREAM);
                    if (writtenSlices == 0u) {
                        hr = E_OUTOFMEMORY;
                    } else {
                        bds[numBufs].BufferType = D3D11_VIDEO_DECODER_BUFFER_BITSTREAM;
                        bds[numBufs].DataSize   = totalBsBytes;
                        numBufs++;
                    }
                } else if (SUCCEEDED(hr)) {
                    (void)vctx->ReleaseDecoderBuffer(m_pVideoDecoder,
                                                     D3D11_VIDEO_DECODER_BUFFER_BITSTREAM);
                    hr = E_OUTOFMEMORY;
                }
            }

            if (SUCCEEDED(hr)) {
                UINT32 scBytes = writtenSlices * (UINT32)sizeof(DXVA_Slice_HEVC_Short);
                hr = vctx->GetDecoderBuffer(m_pVideoDecoder, D3D11_VIDEO_DECODER_BUFFER_SLICE_CONTROL,
                                            &bufSz, &pBuf);
                if (SUCCEEDED(hr) && pBuf && bufSz >= scBytes) {
                    memcpy(pBuf, sliceShort, scBytes);
                    (void)vctx->ReleaseDecoderBuffer(m_pVideoDecoder,
                                                     D3D11_VIDEO_DECODER_BUFFER_SLICE_CONTROL);
                    bds[numBufs].BufferType = D3D11_VIDEO_DECODER_BUFFER_SLICE_CONTROL;
                    bds[numBufs].DataSize   = scBytes;
                    numBufs++;
                } else if (SUCCEEDED(hr)) {
                    (void)vctx->ReleaseDecoderBuffer(m_pVideoDecoder,
                                                     D3D11_VIDEO_DECODER_BUFFER_SLICE_CONTROL);
                    hr = E_OUTOFMEMORY;
                }
            }

            if (SUCCEEDED(hr)) {
                hr = vctx->SubmitDecoderBuffers(m_pVideoDecoder, numBufs, bds);
            }
            HRESULT hrEnd = vctx->DecoderEndFrame(m_pVideoDecoder);
            if (SUCCEEDED(hr)) hr = hrEnd;
        }

        vctx->Release();
        ReleaseAcquiredD3dDeviceLocked(dev, ctx, unlockMgr);
        if (FAILED(hr)) {
            if (IsMftDeviceLostHr(hr)) {
                ClearReadyQueueLocked();
                ReleaseDecoderResourcesLocked();
                if (!m_pDxgiManager) {
                    ReleaseInternalDeviceLocked();
                }
            }
            return hr;
        }

        /* 6. Record decoded frame in DPB & perform ITU-T §C.5.2.2 reorder bumping */
        Vc7DpbSlot &slot      = m_Dpb[dstSlice];
        slot.IsRef            = isRefPic;
        slot.IsLongTerm       = FALSE;
        slot.OutputNeeded     = fsi.PicOutputFlag;
        slot.InReadyQueue     = FALSE;
        slot.OutputEpoch      = m_OutputEpoch;
        slot.Poc              = currPoc;
        slot.HasSampleTime    = HasSampleTime;
        slot.SampleTime       = SampleTime;
        slot.HasSampleDuration = HasSampleDuration;
        slot.SampleDuration   = SampleDuration;
        slot.IsCleanPoint     = isIrap;

        while (CountDpbOutputNeededLocked() > maxReorder) {
            if (!BumpEarliestOutputPictureLocked()) break;
        }
        while (CountDpbActiveLocked() > spsMaxDpb && CountDpbOutputNeededLocked() > 0u) {
            if (!BumpEarliestOutputPictureLocked()) break;
        }

        return S_OK;
    }

    /* ==================== Output Sample Construction ==================== */
    HRESULT BuildOutputSampleForSliceLocked(const Vc7ReadyFrame *Rf, IMFSample **ppSample)
    {
        *ppSample = NULL;
        ID3D11Texture2D *dpbTex = Rf->pDpbTex ? Rf->pDpbTex : m_pDpbTex;
        if (!dpbTex || Rf->SliceIdx >= VC7_MFT_MAX_DPB_POOL) {
            return E_UNEXPECTED;
        }

        IMFSample *sample = NULL;
        HRESULT hr = S_OK;

        if (m_pDxgiManager != NULL) {
            /* Zero-copy D3D11 Texture2DArray slice wrapped in MFCreateVideoSampleFromSurface */
            IMFMediaBuffer *dxgiBuf = NULL;
            hr = MFCreateDXGISurfaceBuffer(__uuidof(ID3D11Texture2D), dpbTex,
                                           Rf->SliceIdx, FALSE, &dxgiBuf);
            if (FAILED(hr) || !dxgiBuf) {
                return FAILED(hr) ? hr : E_FAIL;
            }

            hr = MFCreateVideoSampleFromSurface(NULL, &sample);
            if (FAILED(hr) || !sample) {
                hr = MFCreateSample(&sample);
            }
            if (FAILED(hr) || !sample) {
                dxgiBuf->Release();
                return FAILED(hr) ? hr : E_OUTOFMEMORY;
            }

            hr = sample->AddBuffer(dxgiBuf);
            dxgiBuf->Release();
            if (FAILED(hr)) {
                sample->Release();
                return hr;
            }

            /* Track downstream display lifetime lock-free for active-generation DPB slices */
            IMFTrackedSample *tracked = NULL;
            if (m_pBridge && Rf->PoolGen == m_PoolGeneration &&
                SUCCEEDED(sample->QueryInterface(__uuidof(IMFTrackedSample), (void **)&tracked)) && tracked) {
                Vc7SliceReleaseCallback *cb = Vc7SliceReleaseCallback::Create(
                    m_pBridge, Rf->PoolGen, Rf->SliceIdx);
                if (cb) {
                    InterlockedIncrement(&m_pBridge->DisplayRefs[Rf->SliceIdx]);
                    if (FAILED(tracked->SetAllocator(cb, NULL))) {
                        InterlockedDecrement(&m_pBridge->DisplayRefs[Rf->SliceIdx]);
                    }
                    cb->Release();
                }
                tracked->Release();
            }
        } else {
            /* System-memory fallback (when caller did not supply IMFDXGIDeviceManager) */
            ID3D11Device *dev = NULL;
            ID3D11DeviceContext *ctx = NULL;
            BOOL unlockMgr = FALSE;
            hr = AcquireD3dDeviceLocked(&dev, &ctx, &unlockMgr);
            if (FAILED(hr)) return hr;

            DXGI_FORMAT dxgiFmt = (Rf->BitDepth == 10u) ? DXGI_FORMAT_P010 : DXGI_FORMAT_NV12;
            if (m_pStagingTex &&
                (m_StagingWidth != Rf->Width ||
                 m_StagingHeight != Rf->Height ||
                 m_StagingBitDepth != Rf->BitDepth)) {
                m_pStagingTex->Release();
                m_pStagingTex     = NULL;
                m_StagingWidth    = 0u;
                m_StagingHeight   = 0u;
                m_StagingBitDepth = 0u;
            }
            if (!m_pStagingTex) {
                D3D11_TEXTURE2D_DESC sd;
                memset(&sd, 0, sizeof(sd));
                sd.Width            = Rf->Width;
                sd.Height           = Rf->Height;
                sd.MipLevels        = 1u;
                sd.ArraySize        = 1u;
                sd.Format           = dxgiFmt;
                sd.SampleDesc.Count = 1u;
                sd.Usage            = D3D11_USAGE_STAGING;
                sd.CPUAccessFlags   = D3D11_CPU_ACCESS_READ;
                hr = dev->CreateTexture2D(&sd, NULL, &m_pStagingTex);
                if (SUCCEEDED(hr) && m_pStagingTex) {
                    m_StagingWidth    = Rf->Width;
                    m_StagingHeight   = Rf->Height;
                    m_StagingBitDepth = Rf->BitDepth;
                }
            }

            UINT32 rowBytes = (Rf->BitDepth == 10u) ? (Rf->Width * 2u) : Rf->Width;
            UINT32 imgBytes = (rowBytes * Rf->Height * 3u) / 2u;
            IMFMediaBuffer *memBuf = NULL;
            if (SUCCEEDED(hr)) {
                hr = MFCreateAlignedMemoryBuffer(imgBytes, MF_16_BYTE_ALIGNMENT, &memBuf);
            }
            if (SUCCEEDED(hr) && memBuf && m_pStagingTex) {
                ctx->CopySubresourceRegion(m_pStagingTex, 0u, 0u, 0u, 0u,
                                           dpbTex, Rf->SliceIdx, NULL);
                D3D11_MAPPED_SUBRESOURCE mr;
                memset(&mr, 0, sizeof(mr));
                hr = ctx->Map(m_pStagingTex, 0u, D3D11_MAP_READ, 0u, &mr);
                if (SUCCEEDED(hr)) {
                    BYTE *dst = NULL;
                    if (SUCCEEDED(memBuf->Lock(&dst, NULL, NULL)) && dst) {
                        const UINT8 *srcY  = (const UINT8 *)mr.pData;
                        const UINT8 *srcUV = srcY + (SIZE_T)Rf->Height * mr.RowPitch;
                        UINT8 *dstY  = dst;
                        UINT8 *dstUV = dst + (SIZE_T)Rf->Height * rowBytes;
                        for (UINT32 y = 0u; y < Rf->Height; ++y) {
                            memcpy(dstY + (SIZE_T)y * rowBytes, srcY + (SIZE_T)y * mr.RowPitch, rowBytes);
                        }
                        for (UINT32 cy = 0u; cy < Rf->Height / 2u; ++cy) {
                            memcpy(dstUV + (SIZE_T)cy * rowBytes, srcUV + (SIZE_T)cy * mr.RowPitch, rowBytes);
                        }
                        (void)memBuf->Unlock();
                        (void)memBuf->SetCurrentLength(imgBytes);
                    }
                    ctx->Unmap(m_pStagingTex, 0u);
                }
            }
            ReleaseAcquiredD3dDeviceLocked(dev, ctx, unlockMgr);

            if (SUCCEEDED(hr)) {
                hr = MFCreateSample(&sample);
                if (SUCCEEDED(hr) && sample) {
                    hr = sample->AddBuffer(memBuf);
                }
            }
            if (memBuf) memBuf->Release();
            if (FAILED(hr)) {
                if (sample) sample->Release();
                return hr;
            }
        }

        if (Rf->HasSampleTime) {
            (void)sample->SetSampleTime(Rf->SampleTime);
        }
        if (Rf->HasSampleDuration) {
            (void)sample->SetSampleDuration(Rf->SampleDuration);
        }
        (void)sample->SetUINT32(MFSampleExtension_CleanPoint, Rf->IsCleanPoint ? TRUE : FALSE);
        (void)sample->SetUINT32(MFSampleExtension_Interlaced, FALSE);

        *ppSample = sample;
        return S_OK;
    }

private:
    volatile LONG                 m_RefCount;
    CRITICAL_SECTION              m_Lock;
    BOOL                          m_bShutdown;

    IMFAttributes                *m_pAttributes;
    IMFAttributes                *m_pInputAttributes;
    IMFAttributes                *m_pOutputAttributes;
    IMFMediaEventQueue           *m_pEventQueue;
    Vc7DpbPoolBridge             *m_pBridge;

    IMFMediaType                 *m_pInputType;
    IMFMediaType                 *m_pOutputType;
    BOOL                          m_bInputTypeSet;
    BOOL                          m_bOutputTypeSet;
    GUID                          m_InputSubtype;
    GUID                          m_OutputSubtype;
    UINT32                        m_OutputCodedWidth;
    UINT32                        m_OutputCodedHeight;

    BOOL                          m_HasHvccConfig;
    UINT32                        m_NalLengthSize;
    HevcVps                       m_Vps[16];
    HevcSps                       m_Sps[16];
    HevcSps                       m_ScratchSps;
    HevcPps                       m_Pps[64];
    HevcNalSpan                   m_NalSpans[VC7_MFT_MAX_NALUS_PER_AU];
    HevcNalSpan                   m_VclSlices[VC7_MFT_MAX_FRAME_SLICES];
    DXVA_Slice_HEVC_Short         m_SliceShort[VC7_MFT_MAX_FRAME_SLICES];
    UINT32                        m_ActiveSpsId;

    UINT32                        m_CodedWidth;
    UINT32                        m_CodedHeight;
    UINT32                        m_DisplayWidth;
    UINT32                        m_DisplayHeight;
    UINT32                        m_CropLeft;
    UINT32                        m_CropTop;
    UINT32                        m_BitDepth;
    BOOL                          m_BitDepthKnown;
    UINT32                        m_FrameRateNum;
    UINT32                        m_FrameRateDen;

    BOOL                          m_bStreaming;
    BOOL                          m_bDraining;
    BOOL                          m_bEndOfStream;
    BOOL                          m_PendingFormatChange;

    Vc7ReadyFrame                 m_ReadyQueue[VC7_MFT_MAX_READY_QUEUE];
    UINT32                        m_ReadyHead;
    UINT32                        m_ReadyCount;

    BOOL                          m_HasPrevTid0;
    INT32                         m_PrevTid0PocLsb;
    INT32                         m_PrevTid0PocMsb;
    INT32                         m_SkipRaslBeforePoc;
    UINT32                        m_OutputEpoch;
    LONGLONG                      m_NextFallbackPts;
    UINT32                        m_StatusFeedback;

    IMFDXGIDeviceManager         *m_pDxgiManager;
    HANDLE                        m_hDxgiDevice;
    ID3D11Device                 *m_pInternalDev;
    ID3D11DeviceContext          *m_pInternalCtx;
    ID3D11Texture2D              *m_pStagingTex;
    UINT32                        m_StagingWidth;
    UINT32                        m_StagingHeight;
    UINT32                        m_StagingBitDepth;

    ID3D11VideoDecoder           *m_pVideoDecoder;
    ID3D11Texture2D              *m_pDpbTex;
    ID3D11VideoDecoderOutputView *m_pSliceVdov[VC7_MFT_MAX_DPB_POOL];
    Vc7DpbSlot                    m_Dpb[VC7_MFT_MAX_DPB_POOL];
    UINT32                        m_DpbPoolSize;
    UINT32                        m_PoolGeneration;
    UINT32                        m_DecoderWidth;
    UINT32                        m_DecoderHeight;
    UINT32                        m_DecoderBitDepth;
    UINT32                        m_AllocCursor;
};

STDMETHODIMP Vc7SliceReleaseCallback::Invoke(IMFAsyncResult *pAsyncResult)
{
    (void)pAsyncResult;
    if (m_pBridge && m_SliceIdx < VC7_MFT_MAX_DPB_POOL) {
        if ((UINT32)InterlockedCompareExchange(&m_pBridge->PoolGen, 0, 0) == m_PoolGen &&
            InterlockedCompareExchange(&m_pBridge->ShutdownFlag, 0, 0) == 0) {
            LONG rem = InterlockedDecrement(&m_pBridge->DisplayRefs[m_SliceIdx]);
            if (rem < 0) {
                InterlockedExchange(&m_pBridge->DisplayRefs[m_SliceIdx], 0);
            }
            if (InterlockedCompareExchange(&m_pBridge->DeferredNeedInput, 0, 1) == 1) {
                if (InterlockedCompareExchange(&m_pBridge->ShutdownFlag, 0, 0) == 0 &&
                    m_pBridge->EventQueue) {
                    InterlockedIncrement(&m_pBridge->PendingNeedInputCount);
                    (void)m_pBridge->EventQueue->QueueEventParamVar(
                        METransformNeedInput, GUID_NULL, S_OK, NULL);
                }
            }
        }
    }
    return S_OK;
}

} /* anonymous namespace */

HRESULT Vc7HevcMftCreateInstance(REFIID riid, void **ppvObject)
{
    if (!ppvObject) {
        return E_POINTER;
    }
    *ppvObject = NULL;

    void *mem = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, sizeof(Vc7HevcMft));
    if (!mem) {
        return E_OUTOFMEMORY;
    }
    Vc7HevcMft *mft = new (mem) Vc7HevcMft();
    HRESULT hr = mft->Initialize();
    if (SUCCEEDED(hr)) {
        hr = mft->QueryInterface(riid, ppvObject);
    }
    mft->Release();
    return hr;
}
