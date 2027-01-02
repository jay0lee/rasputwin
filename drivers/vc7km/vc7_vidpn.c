/*
 * RasPutWin - WDDM VidPN Topology, Modeset & Multi-Monitor Manager (vc7_vidpn.c)
 *
 * Implements:
 *   - Dual-source / dual-HDMI VidPN validation, cofactor modality & commits
 *   - 0 / 90 / 180 / 270 degree desktop rotation support
 *   - Clone & Extended dual-monitor modesetting up to 4Kp60
 *   - EDID monitor mode recommendation with safe fallbacks
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 */

#include "vc7km.h"

/* Fallback list used only when monitor source mode set is empty */
static const VC7_DISPLAY_TIMING g_FallbackMonitorModes[] = {
    { 1280, 110, 40, 220, 1650,  720,  5, 5, 20,  750,  74250000, 60000, 1000, TRUE, TRUE, FALSE, TRUE,  4 },
    { 1920,  88, 44, 148, 2200, 1080,  4, 5, 36, 1125, 148500000, 60000, 1000, TRUE, TRUE, FALSE, FALSE, 16 },
    { 1024,  24, 136, 160, 1344,  768,  3, 6, 29,  806,  65000000, 60000, 1000, FALSE, FALSE, FALSE, FALSE, 0 },
    {  800,  40, 128,  88, 1056,  600,  1, 4, 23,  628,  40000000, 60000, 1000, TRUE, TRUE, FALSE, FALSE, 0 },
    {  640,  16,  96,  48,  800,  480, 10, 2, 33,  525,  25175000, 60000, 1000, FALSE, FALSE, FALSE, FALSE, 1 }
};

static VOID
Vc7FillVideoSignalInfo(
    _In_ const VC7_DISPLAY_TIMING *Timing,
    _Out_ D3DKMDT_VIDEO_SIGNAL_INFO *Sig
)
{
    ULONGLONG hSyncNum;

    RtlZeroMemory(Sig, sizeof(*Sig));
    Sig->VideoStandard      = D3DKMDT_VSS_OTHER;
    Sig->TotalSize.cx       = Timing->HTotal;
    Sig->TotalSize.cy       = Timing->VTotal;
    Sig->ActiveSize.cx      = Timing->HActive;
    Sig->ActiveSize.cy      = Timing->VActive;
    ULONG vsyncDen = (Timing->VSyncFreqDen != 0UL) ? Timing->VSyncFreqDen : 1000UL;
    Sig->VSyncFreq.Numerator   = Timing->VSyncFreqNum;
    Sig->VSyncFreq.Denominator = vsyncDen;
    hSyncNum = ((ULONGLONG)Timing->VSyncFreqNum * Timing->VTotal) / (ULONGLONG)vsyncDen;
    Sig->HSyncFreq.Numerator   = (UINT)hSyncNum;
    Sig->HSyncFreq.Denominator = 1;
    Sig->PixelRate             = Timing->PixelClockHz;
    Sig->AdditionalSignalInfo.ScanLineOrdering = D3DDDI_VSSLO_PROGRESSIVE;
    Sig->AdditionalSignalInfo.VSyncFreqDivider = 0;
}

_Success_(return != FALSE)
static BOOLEAN
Vc7LookupTargetTimingForSignal(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ ULONG TargetId,
    _In_ const D3DKMDT_VIDEO_SIGNAL_INFO *Sig,
    _Out_ PVC7_DISPLAY_TIMING OutTiming
)
{
    const VC7_TARGET_STATE *tgt = &Ext->Targets[TargetId];
    ULONG wantHz = (Sig->VSyncFreq.Denominator != 0)
                       ? (ULONG)(((ULONGLONG)Sig->VSyncFreq.Numerator * 1000ULL + (Sig->VSyncFreq.Denominator / 2)) /
                                 Sig->VSyncFreq.Denominator)
                       : 60000UL;

    RtlZeroMemory(OutTiming, sizeof(*OutTiming));

    for (ULONG i = 0; i < tgt->ModeCount; i++) {
        const VC7_DISPLAY_TIMING *m = &tgt->Modes[i];
        if (m->HActive == Sig->ActiveSize.cx && m->VActive == Sig->ActiveSize.cy) {
            ULONG mHz = (m->VSyncFreqDen != 0)
                            ? (ULONG)(((ULONGLONG)m->VSyncFreqNum * 1000ULL) / m->VSyncFreqDen)
                            : 60000UL;
            ULONG diffHz = (mHz >= wantHz) ? (mHz - wantHz) : (wantHz - mHz);
            if (diffHz <= 1500UL) {
                *OutTiming = *m;
                return TRUE;
            }
        }
    }

    /* Fall back to matching HActive/VActive if exact refresh wasn't matched */
    for (ULONG i = 0; i < tgt->ModeCount; i++) {
        if (tgt->Modes[i].HActive == Sig->ActiveSize.cx &&
            tgt->Modes[i].VActive == Sig->ActiveSize.cy) {
            *OutTiming = tgt->Modes[i];
            return TRUE;
        }
    }

    /* Reconstruct clean progressive timing from VidPn signal info if OS supplied CVT/DMT directly */
    if (Sig->ActiveSize.cx >= 640 && Sig->ActiveSize.cx <= VC7_MAX_WIDTH &&
        Sig->ActiveSize.cy >= 480 && Sig->ActiveSize.cy <= VC7_MAX_HEIGHT &&
        Sig->TotalSize.cx > Sig->ActiveSize.cx + 16 &&
        Sig->TotalSize.cy > Sig->ActiveSize.cy + 4 &&
        Sig->PixelRate > 0 && Sig->PixelRate <= 600000000ULL) {
        ULONG hBlank = Sig->TotalSize.cx - Sig->ActiveSize.cx;
        ULONG vBlank = Sig->TotalSize.cy - Sig->ActiveSize.cy;
        RtlZeroMemory(OutTiming, sizeof(*OutTiming));
        OutTiming->HActive       = Sig->ActiveSize.cx;
        OutTiming->HSyncWidth    = max(16UL, min(hBlank / 4UL, 136UL));
        OutTiming->HFrontPorch   = max(8UL,  hBlank / 5UL);
        OutTiming->HBackPorch    = hBlank - OutTiming->HSyncWidth - OutTiming->HFrontPorch;
        OutTiming->HTotal        = Sig->TotalSize.cx;
        OutTiming->VActive       = Sig->ActiveSize.cy;
        OutTiming->VSyncWidth    = max(2UL, min(vBlank / 5UL, 10UL));
        OutTiming->VFrontPorch   = max(1UL, vBlank / 6UL);
        OutTiming->VBackPorch    = vBlank - OutTiming->VSyncWidth - OutTiming->VFrontPorch;
        OutTiming->VTotal        = Sig->TotalSize.cy;
        OutTiming->PixelClockHz  = (ULONG)Sig->PixelRate;
        OutTiming->VSyncFreqNum  = Sig->VSyncFreq.Numerator;
        OutTiming->VSyncFreqDen  = (Sig->VSyncFreq.Denominator != 0) ? Sig->VSyncFreq.Denominator : 1;
        OutTiming->HSyncPositive = TRUE;
        OutTiming->VSyncPositive = TRUE;
        return TRUE;
    }

    return FALSE;
}

static NTSTATUS
Vc7AddSourceModeHelper(
    _In_ D3DKMDT_HVIDPNSOURCEMODESET ModeSet,
    _In_ const DXGK_VIDPNSOURCEMODESET_INTERFACE *Ifc,
    _In_ ULONG Width,
    _In_ ULONG Height
)
{
    D3DKMDT_VIDPN_SOURCE_MODE *mode = NULL;
    D3DKMDT_VIDEO_PRESENT_SOURCE_MODE_ID savedId;
    NTSTATUS status = Ifc->pfnCreateNewModeInfo(ModeSet, &mode);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    savedId = mode->Id;
    RtlZeroMemory(&mode->Format, sizeof(mode->Format));
    mode->Id   = savedId;
    mode->Type = D3DKMDT_RMT_GRAPHICS;
    mode->Format.Graphics.PrimSurfSize.cx        = Width;
    mode->Format.Graphics.PrimSurfSize.cy        = Height;
    mode->Format.Graphics.VisibleRegionSize.cx   = Width;
    mode->Format.Graphics.VisibleRegionSize.cy   = Height;
    mode->Format.Graphics.Stride                 = Width * 4UL;
    mode->Format.Graphics.PixelFormat            = D3DDDIFMT_A8R8G8B8;
    mode->Format.Graphics.ColorBasis             = D3DKMDT_CB_SRGB;
    mode->Format.Graphics.PixelValueAccessMode   = D3DKMDT_PVAM_DIRECT;

    status = Ifc->pfnAddMode(ModeSet, mode);
    if (status == STATUS_GRAPHICS_MODE_ALREADY_IN_MODESET) {
        (VOID)Ifc->pfnReleaseModeInfo(ModeSet, mode);
        return STATUS_SUCCESS;
    }
    if (!NT_SUCCESS(status)) {
        (VOID)Ifc->pfnReleaseModeInfo(ModeSet, mode);
    }
    return status;
}

static NTSTATUS
Vc7AddTargetModeHelper(
    _In_ D3DKMDT_HVIDPNTARGETMODESET ModeSet,
    _In_ const DXGK_VIDPNTARGETMODESET_INTERFACE *Ifc,
    _In_ const VC7_DISPLAY_TIMING *Timing,
    _In_ BOOLEAN Preferred
)
{
    D3DKMDT_VIDPN_TARGET_MODE *mode = NULL;
    NTSTATUS status = Ifc->pfnCreateNewModeInfo(ModeSet, &mode);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    Vc7FillVideoSignalInfo(Timing, &mode->VideoSignalInfo);
    mode->Preference = Preferred ? D3DKMDT_MP_PREFERRED : D3DKMDT_MP_NOTPREFERRED;

    status = Ifc->pfnAddMode(ModeSet, mode);
    if (status == STATUS_GRAPHICS_MODE_ALREADY_IN_MODESET) {
        (VOID)Ifc->pfnReleaseModeInfo(ModeSet, mode);
        return STATUS_SUCCESS;
    }
    if (!NT_SUCCESS(status)) {
        (VOID)Ifc->pfnReleaseModeInfo(ModeSet, mode);
    }
    return status;
}

static VOID
Vc7PopulateSourceModesFromTargets(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ D3DKMDT_HVIDPNSOURCEMODESET NewSet,
    _In_ const DXGK_VIDPNSOURCEMODESET_INTERFACE *Ifc
)
{
    ULONG addedW[VC7_MAX_PARSED_MODES];
    ULONG addedH[VC7_MAX_PARSED_MODES];
    ULONG addedCnt = 0;

    for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
        const VC7_TARGET_STATE *tgt = &Ext->Targets[t];
        for (ULONG m = 0; m < tgt->ModeCount; m++) {
            ULONG w = tgt->Modes[m].HActive;
            ULONG h = tgt->Modes[m].VActive;
            BOOLEAN dup = FALSE;
            for (ULONG k = 0; k < addedCnt; k++) {
                if (addedW[k] == w && addedH[k] == h) {
                    dup = TRUE;
                    break;
                }
            }
            if (!dup && addedCnt < RTL_NUMBER_OF(addedW)) {
                addedW[addedCnt] = w;
                addedH[addedCnt] = h;
                addedCnt++;
                (VOID)Vc7AddSourceModeHelper(NewSet, Ifc, w, h);
            }
        }
    }

    if (addedCnt == 0) {
        for (ULONG i = 0; i < RTL_NUMBER_OF(g_FallbackMonitorModes); i++) {
            (VOID)Vc7AddSourceModeHelper(NewSet, Ifc, g_FallbackMonitorModes[i].HActive, g_FallbackMonitorModes[i].VActive);
        }
    }
}

_Use_decl_annotations_
NTSTATUS
Vc7IsSupportedVidPn(
    VOID *MiniportDeviceContext,
    DXGKARG_ISSUPPORTEDVIDPN *pIsSupportedVidPn
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)MiniportDeviceContext;
    const DXGK_VIDPN_INTERFACE *vidPnIfc = NULL;
    D3DKMDT_HVIDPNTOPOLOGY topo = NULL;
    const DXGK_VIDPNTOPOLOGY_INTERFACE *topoIfc = NULL;
    const D3DKMDT_VIDPN_PRESENT_PATH *path = NULL;
    const D3DKMDT_VIDPN_PRESENT_PATH *nextPath = NULL;
    BOOLEAN targetUsed[VC7_MAX_DISPLAY_TARGETS] = { FALSE, FALSE };
    NTSTATUS status;

    if (ext == NULL || pIsSupportedVidPn == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    pIsSupportedVidPn->IsVidPnSupported = FALSE;

    if (pIsSupportedVidPn->hDesiredVidPn == NULL) {
        pIsSupportedVidPn->IsVidPnSupported = TRUE;
        return STATUS_SUCCESS;
    }

    status = ext->DxgkInterface.DxgkCbQueryVidPnInterface(
        pIsSupportedVidPn->hDesiredVidPn,
        DXGK_VIDPN_INTERFACE_VERSION_V1,
        &vidPnIfc
    );
    if (!NT_SUCCESS(status)) {
        return status;
    }

    status = vidPnIfc->pfnGetTopology(pIsSupportedVidPn->hDesiredVidPn, &topo, &topoIfc);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    status = topoIfc->pfnAcquireFirstPathInfo(topo, &path);
    if (status == STATUS_GRAPHICS_DATASET_IS_EMPTY ||
        status == STATUS_GRAPHICS_NO_MORE_ELEMENTS_IN_DATASET) {
        pIsSupportedVidPn->IsVidPnSupported = TRUE;
        return STATUS_SUCCESS;
    }
    if (status != STATUS_SUCCESS || path == NULL) {
        return NT_SUCCESS(status) ? STATUS_UNSUCCESSFUL : status;
    }

    pIsSupportedVidPn->IsVidPnSupported = TRUE;
    while (path != NULL) {
        if (path->VidPnSourceId >= VC7_MAX_DISPLAY_TARGETS ||
            path->VidPnTargetId >= VC7_MAX_DISPLAY_TARGETS ||
            targetUsed[path->VidPnTargetId]) {
            pIsSupportedVidPn->IsVidPnSupported = FALSE;
        } else {
            targetUsed[path->VidPnTargetId] = TRUE;
            if (path->ContentTransformation.Rotation != D3DKMDT_VPPR_UNINITIALIZED &&
                path->ContentTransformation.Rotation != D3DKMDT_VPPR_IDENTITY &&
                path->ContentTransformation.Rotation != D3DKMDT_VPPR_ROTATE90 &&
                path->ContentTransformation.Rotation != D3DKMDT_VPPR_ROTATE180 &&
                path->ContentTransformation.Rotation != D3DKMDT_VPPR_ROTATE270 &&
                path->ContentTransformation.Rotation != D3DKMDT_VPPR_UNPINNED &&
                path->ContentTransformation.Rotation != D3DKMDT_VPPR_NOTSPECIFIED) {
                pIsSupportedVidPn->IsVidPnSupported = FALSE;
            }
            if (path->ContentTransformation.Scaling != D3DKMDT_VPPS_UNINITIALIZED &&
                path->ContentTransformation.Scaling != D3DKMDT_VPPS_IDENTITY &&
                path->ContentTransformation.Scaling != D3DKMDT_VPPS_UNPINNED &&
                path->ContentTransformation.Scaling != D3DKMDT_VPPS_NOTSPECIFIED) {
                pIsSupportedVidPn->IsVidPnSupported = FALSE;
            }
        }

        nextPath = NULL;
        status = topoIfc->pfnAcquireNextPathInfo(topo, path, &nextPath);
        (VOID)topoIfc->pfnReleasePathInfo(topo, path);
        path = NT_SUCCESS(status) ? nextPath : NULL;
    }

    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Vc7RecommendFunctionalVidPn(
    VOID *MiniportDeviceContext,
    CONST DXGKARG_RECOMMENDFUNCTIONALVIDPN *CONST pRecommendFunctionalVidPn
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)MiniportDeviceContext;
    const DXGK_VIDPN_INTERFACE *vidPnIfc = NULL;
    D3DKMDT_HVIDPNTOPOLOGY topo = NULL;
    const DXGK_VIDPNTOPOLOGY_INTERFACE *topoIfc = NULL;
    NTSTATUS status;
    BOOLEAN addedAny = FALSE;

    if (ext == NULL || pRecommendFunctionalVidPn == NULL || pRecommendFunctionalVidPn->hRecommendedFunctionalVidPn == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    status = ext->DxgkInterface.DxgkCbQueryVidPnInterface(
        pRecommendFunctionalVidPn->hRecommendedFunctionalVidPn,
        DXGK_VIDPN_INTERFACE_VERSION_V1,
        &vidPnIfc
    );
    if (!NT_SUCCESS(status)) {
        return status;
    }

    status = vidPnIfc->pfnGetTopology(pRecommendFunctionalVidPn->hRecommendedFunctionalVidPn, &topo, &topoIfc);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
        D3DKMDT_VIDPN_PRESENT_PATH *path = NULL;
        D3DKMDT_HVIDPNSOURCEMODESET srcSet = NULL;
        const DXGK_VIDPNSOURCEMODESET_INTERFACE *srcIfc = NULL;
        D3DKMDT_HVIDPNTARGETMODESET tgtSet = NULL;
        const DXGK_VIDPNTARGETMODESET_INTERFACE *tgtIfc = NULL;
        const D3DKMDT_VIDPN_SOURCE_MODE *firstSrc = NULL;
        const D3DKMDT_VIDPN_TARGET_MODE *firstTgt = NULL;
        VC7_DISPLAY_TIMING chosen;

        if (!ext->Targets[t].Connected) {
            continue;
        }

        chosen = (ext->Targets[t].ModeCount > 0) ? ext->Targets[t].Modes[0] : g_FallbackMonitorModes[0];
        if (t == 0 && !ext->Targets[0].VirtualConnected &&
            ext->HasPostDisplayInfo && ext->PostDisplayInfo.Width > 0) {
            for (ULONG i = 0; i < ext->Targets[0].ModeCount; i++) {
                if (ext->Targets[0].Modes[i].HActive == ext->PostDisplayInfo.Width &&
                    ext->Targets[0].Modes[i].VActive == ext->PostDisplayInfo.Height) {
                    chosen = ext->Targets[0].Modes[i];
                    break;
                }
            }
        }

        status = topoIfc->pfnCreateNewPathInfo(topo, &path);
        if (!NT_SUCCESS(status)) {
            continue;
        }
        path->VidPnSourceId = t;
        path->VidPnTargetId = t;
        path->ImportanceOrdinal = (t == 0) ? D3DKMDT_VPPI_PRIMARY : D3DKMDT_VPPI_SECONDARY;
        path->ContentTransformation.Scaling  = D3DKMDT_VPPS_IDENTITY;
        path->ContentTransformation.Rotation = D3DKMDT_VPPR_IDENTITY;
        path->ContentTransformation.ScalingSupport.Identity = 1;
        path->ContentTransformation.RotationSupport.Identity  = 1;
        path->ContentTransformation.RotationSupport.Rotate90  = 1;
        path->ContentTransformation.RotationSupport.Rotate180 = 1;
        path->ContentTransformation.RotationSupport.Rotate270 = 1;
        path->ContentTransformation.RotationSupport.Offset0   = 1;
        path->VidPnTargetColorBasis = D3DKMDT_CB_SRGB;
        path->VidPnTargetColorCoeffDynamicRanges.FirstChannel  = 8;
        path->VidPnTargetColorCoeffDynamicRanges.SecondChannel = 8;
        path->VidPnTargetColorCoeffDynamicRanges.ThirdChannel  = 8;
        path->VidPnTargetColorCoeffDynamicRanges.FourthChannel = 0;

        status = topoIfc->pfnAddPath(topo, path);
        if (!NT_SUCCESS(status)) {
            (VOID)topoIfc->pfnReleasePathInfo(topo, path);
            continue;
        }
        addedAny = TRUE;

        if (NT_SUCCESS(vidPnIfc->pfnCreateNewSourceModeSet(pRecommendFunctionalVidPn->hRecommendedFunctionalVidPn, t, &srcSet, &srcIfc))) {
            (VOID)Vc7AddSourceModeHelper(srcSet, srcIfc, chosen.HActive, chosen.VActive);
            firstSrc = NULL;
            if (srcIfc->pfnAcquireFirstModeInfo(srcSet, &firstSrc) == STATUS_SUCCESS && firstSrc != NULL) {
                D3DKMDT_VIDEO_PRESENT_SOURCE_MODE_ID id = firstSrc->Id;
                (VOID)srcIfc->pfnReleaseModeInfo(srcSet, firstSrc);
                (VOID)srcIfc->pfnPinMode(srcSet, id);
            }
            (VOID)vidPnIfc->pfnAssignSourceModeSet(pRecommendFunctionalVidPn->hRecommendedFunctionalVidPn, t, srcSet);
        }

        if (NT_SUCCESS(vidPnIfc->pfnCreateNewTargetModeSet(pRecommendFunctionalVidPn->hRecommendedFunctionalVidPn, t, &tgtSet, &tgtIfc))) {
            (VOID)Vc7AddTargetModeHelper(tgtSet, tgtIfc, &chosen, TRUE);
            firstTgt = NULL;
            if (tgtIfc->pfnAcquireFirstModeInfo(tgtSet, &firstTgt) == STATUS_SUCCESS && firstTgt != NULL) {
                D3DKMDT_VIDEO_PRESENT_TARGET_MODE_ID id = firstTgt->Id;
                (VOID)tgtIfc->pfnReleaseModeInfo(tgtSet, firstTgt);
                (VOID)tgtIfc->pfnPinMode(tgtSet, id);
            }
            (VOID)vidPnIfc->pfnAssignTargetModeSet(pRecommendFunctionalVidPn->hRecommendedFunctionalVidPn, t, tgtSet);
        }
    }

    return addedAny ? STATUS_SUCCESS : STATUS_GRAPHICS_NO_RECOMMENDED_FUNCTIONAL_VIDPN;
}

_Use_decl_annotations_
NTSTATUS
Vc7EnumVidPnCofuncModality(
    VOID *MiniportDeviceContext,
    CONST DXGKARG_ENUMVIDPNCOFUNCMODALITY *CONST pEnumCofuncModality
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)MiniportDeviceContext;
    const DXGK_VIDPN_INTERFACE *vidPnIfc = NULL;
    D3DKMDT_HVIDPNTOPOLOGY topo = NULL;
    const DXGK_VIDPNTOPOLOGY_INTERFACE *topoIfc = NULL;
    const D3DKMDT_VIDPN_PRESENT_PATH *path = NULL;
    const D3DKMDT_VIDPN_PRESENT_PATH *nextPath = NULL;
    NTSTATUS status;

    if (ext == NULL || pEnumCofuncModality == NULL || pEnumCofuncModality->hConstrainingVidPn == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    status = ext->DxgkInterface.DxgkCbQueryVidPnInterface(
        pEnumCofuncModality->hConstrainingVidPn,
        DXGK_VIDPN_INTERFACE_VERSION_V1,
        &vidPnIfc
    );
    if (!NT_SUCCESS(status)) {
        return status;
    }

    status = vidPnIfc->pfnGetTopology(pEnumCofuncModality->hConstrainingVidPn, &topo, &topoIfc);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    status = topoIfc->pfnAcquireFirstPathInfo(topo, &path);
    if (status == STATUS_GRAPHICS_DATASET_IS_EMPTY ||
        status == STATUS_GRAPHICS_NO_MORE_ELEMENTS_IN_DATASET) {
        return STATUS_SUCCESS;
    }
    if (status != STATUS_SUCCESS || path == NULL) {
        return NT_SUCCESS(status) ? STATUS_UNSUCCESSFUL : status;
    }

    while (path != NULL) {
        BOOLEAN srcIsPivot = (pEnumCofuncModality->EnumPivotType == D3DKMDT_EPT_VIDPNSOURCE &&
                              pEnumCofuncModality->EnumPivot.VidPnSourceId == path->VidPnSourceId);
        BOOLEAN tgtIsPivot = (pEnumCofuncModality->EnumPivotType == D3DKMDT_EPT_VIDPNTARGET &&
                              pEnumCofuncModality->EnumPivot.VidPnTargetId == path->VidPnTargetId);
        BOOLEAN sclIsPivot = (pEnumCofuncModality->EnumPivotType == D3DKMDT_EPT_SCALING &&
                              pEnumCofuncModality->EnumPivot.VidPnSourceId == path->VidPnSourceId &&
                              pEnumCofuncModality->EnumPivot.VidPnTargetId == path->VidPnTargetId);
        BOOLEAN rotIsPivot = (pEnumCofuncModality->EnumPivotType == D3DKMDT_EPT_ROTATION &&
                              pEnumCofuncModality->EnumPivot.VidPnSourceId == path->VidPnSourceId &&
                              pEnumCofuncModality->EnumPivot.VidPnTargetId == path->VidPnTargetId);

        if (path->VidPnSourceId < VC7_MAX_DISPLAY_TARGETS && path->VidPnTargetId < VC7_MAX_DISPLAY_TARGETS) {
            D3DKMDT_HVIDPNTARGETMODESET curTgtSet = NULL;
            const DXGK_VIDPNTARGETMODESET_INTERFACE *curTgtIfc = NULL;
            const D3DKMDT_VIDPN_TARGET_MODE *pinnedTgt = NULL;
            BOOLEAN tgtHasPinned = FALSE;
            ULONG tgtPinnedW = 0;
            ULONG tgtPinnedH = 0;

            D3DKMDT_HVIDPNSOURCEMODESET curSrcSet = NULL;
            const DXGK_VIDPNSOURCEMODESET_INTERFACE *curSrcIfc = NULL;
            const D3DKMDT_VIDPN_SOURCE_MODE *pinnedSrc = NULL;
            BOOLEAN srcHasPinned = FALSE;
            ULONG srcPinnedW = 0;
            ULONG srcPinnedH = 0;

            /* 1. Snapshot Target pinned state and immediately release Target mode set */
            if (vidPnIfc->pfnAcquireTargetModeSet(pEnumCofuncModality->hConstrainingVidPn,
                                                  path->VidPnTargetId, &curTgtSet, &curTgtIfc) == STATUS_SUCCESS &&
                curTgtSet != NULL && curTgtIfc != NULL) {
                if (curTgtIfc->pfnAcquirePinnedModeInfo(curTgtSet, &pinnedTgt) == STATUS_SUCCESS &&
                    pinnedTgt != NULL) {
                    tgtHasPinned = TRUE;
                    tgtPinnedW   = pinnedTgt->VideoSignalInfo.ActiveSize.cx;
                    tgtPinnedH   = pinnedTgt->VideoSignalInfo.ActiveSize.cy;
                    (VOID)curTgtIfc->pfnReleaseModeInfo(curTgtSet, pinnedTgt);
                    pinnedTgt = NULL;
                }
                (VOID)vidPnIfc->pfnReleaseTargetModeSet(pEnumCofuncModality->hConstrainingVidPn, curTgtSet);
                curTgtSet = NULL;
            }

            /* 2. Snapshot Source pinned state and immediately release Source mode set */
            if (vidPnIfc->pfnAcquireSourceModeSet(pEnumCofuncModality->hConstrainingVidPn,
                                                  path->VidPnSourceId, &curSrcSet, &curSrcIfc) == STATUS_SUCCESS &&
                curSrcSet != NULL && curSrcIfc != NULL) {
                if (curSrcIfc->pfnAcquirePinnedModeInfo(curSrcSet, &pinnedSrc) == STATUS_SUCCESS &&
                    pinnedSrc != NULL) {
                    srcHasPinned = TRUE;
                    srcPinnedW   = pinnedSrc->Format.Graphics.PrimSurfSize.cx;
                    srcPinnedH   = pinnedSrc->Format.Graphics.PrimSurfSize.cy;
                    (VOID)curSrcIfc->pfnReleaseModeInfo(curSrcSet, pinnedSrc);
                    pinnedSrc = NULL;
                }
                (VOID)vidPnIfc->pfnReleaseSourceModeSet(pEnumCofuncModality->hConstrainingVidPn, curSrcSet);
                curSrcSet = NULL;
            }

            /* 3. Populate cofunctional Source modes if neither pivot nor already pinned */
            if (!srcIsPivot && !srcHasPinned) {
                D3DKMDT_HVIDPNSOURCEMODESET newSrcSet = NULL;
                const DXGK_VIDPNSOURCEMODESET_INTERFACE *newSrcIfc = NULL;
                if (NT_SUCCESS(vidPnIfc->pfnCreateNewSourceModeSet(pEnumCofuncModality->hConstrainingVidPn,
                                                                   path->VidPnSourceId, &newSrcSet, &newSrcIfc))) {
                    if (tgtHasPinned && tgtPinnedW > 0 && tgtPinnedH > 0) {
                        (VOID)Vc7AddSourceModeHelper(newSrcSet, newSrcIfc, tgtPinnedW, tgtPinnedH);
                    } else {
                        Vc7PopulateSourceModesFromTargets(ext, newSrcSet, newSrcIfc);
                    }
                    status = vidPnIfc->pfnAssignSourceModeSet(pEnumCofuncModality->hConstrainingVidPn,
                                                              path->VidPnSourceId, newSrcSet);
                    if (!NT_SUCCESS(status)) {
                        (VOID)vidPnIfc->pfnReleaseSourceModeSet(pEnumCofuncModality->hConstrainingVidPn, newSrcSet);
                    }
                }
            }

            /* 4. Populate cofunctional Target modes if neither pivot nor already pinned */
            if (!tgtIsPivot && !tgtHasPinned) {
                D3DKMDT_HVIDPNTARGETMODESET newTgtSet = NULL;
                const DXGK_VIDPNTARGETMODESET_INTERFACE *newTgtIfc = NULL;
                const VC7_TARGET_STATE *tgt = &ext->Targets[path->VidPnTargetId];
                ULONG added = 0;

                if (NT_SUCCESS(vidPnIfc->pfnCreateNewTargetModeSet(pEnumCofuncModality->hConstrainingVidPn,
                                                                   path->VidPnTargetId, &newTgtSet, &newTgtIfc))) {
                    for (ULONG i = 0; i < tgt->ModeCount; i++) {
                        const VC7_DISPLAY_TIMING *m = &tgt->Modes[i];
                        if (srcHasPinned && (m->HActive != srcPinnedW || m->VActive != srcPinnedH)) {
                            continue;
                        }
                        if (NT_SUCCESS(Vc7AddTargetModeHelper(newTgtSet, newTgtIfc, m, (added == 0) ? TRUE : FALSE))) {
                            added++;
                        }
                    }
                    if (added == 0 && srcHasPinned) {
                        for (ULONG i = 0; i < RTL_NUMBER_OF(g_FallbackMonitorModes); i++) {
                            if (g_FallbackMonitorModes[i].HActive == srcPinnedW &&
                                g_FallbackMonitorModes[i].VActive == srcPinnedH) {
                                if (NT_SUCCESS(Vc7AddTargetModeHelper(newTgtSet, newTgtIfc,
                                                                      &g_FallbackMonitorModes[i], TRUE))) {
                                    added++;
                                }
                            }
                        }
                    }
                    if (added == 0) {
                        const VC7_DISPLAY_TIMING *def = (tgt->ModeCount > 0) ? &tgt->Modes[0] : &g_FallbackMonitorModes[0];
                        (VOID)Vc7AddTargetModeHelper(newTgtSet, newTgtIfc, def, TRUE);
                    }
                    status = vidPnIfc->pfnAssignTargetModeSet(pEnumCofuncModality->hConstrainingVidPn,
                                                              path->VidPnTargetId, newTgtSet);
                    if (!NT_SUCCESS(status)) {
                        (VOID)vidPnIfc->pfnReleaseTargetModeSet(pEnumCofuncModality->hConstrainingVidPn, newTgtSet);
                    }
                }
            }

            /* 5. Update path Scaling/Rotation support only after releasing all mode-set handles */
            {
                D3DKMDT_VIDPN_PRESENT_PATH updatedPath = *path;
                BOOLEAN supportModified = FALSE;

                if (!sclIsPivot && path->ContentTransformation.Scaling == D3DKMDT_VPPS_UNPINNED) {
                    RtlZeroMemory(&updatedPath.ContentTransformation.ScalingSupport,
                                  sizeof(updatedPath.ContentTransformation.ScalingSupport));
                    updatedPath.ContentTransformation.ScalingSupport.Identity = 1;
                    supportModified = TRUE;
                }
                if (!rotIsPivot && path->ContentTransformation.Rotation == D3DKMDT_VPPR_UNPINNED) {
                    RtlZeroMemory(&updatedPath.ContentTransformation.RotationSupport,
                                  sizeof(updatedPath.ContentTransformation.RotationSupport));
                    updatedPath.ContentTransformation.RotationSupport.Identity  = 1;
                    updatedPath.ContentTransformation.RotationSupport.Rotate90  = 1;
                    updatedPath.ContentTransformation.RotationSupport.Rotate180 = 1;
                    updatedPath.ContentTransformation.RotationSupport.Rotate270 = 1;
                    updatedPath.ContentTransformation.RotationSupport.Offset0   = 1;
                    supportModified = TRUE;
                }
                if (supportModified) {
                    (VOID)topoIfc->pfnUpdatePathSupportInfo(topo, &updatedPath);
                }
            }
        }

        nextPath = NULL;
        status = topoIfc->pfnAcquireNextPathInfo(topo, path, &nextPath);
        (VOID)topoIfc->pfnReleasePathInfo(topo, path);
        path = (status == STATUS_SUCCESS) ? nextPath : NULL;
    }

    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Vc7RecommendMonitorModes(
    VOID *MiniportDeviceContext,
    CONST DXGKARG_RECOMMENDMONITORMODES *CONST pRecommendMonitorModes
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)MiniportDeviceContext;
    SIZE_T numModes = 0;
    const VC7_TARGET_STATE *tgt;
    NTSTATUS status;

    if (ext == NULL || pRecommendMonitorModes == NULL ||
        pRecommendMonitorModes->VideoPresentTargetId >= VC7_MAX_DISPLAY_TARGETS ||
        pRecommendMonitorModes->pMonitorSourceModeSetInterface == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    tgt = &ext->Targets[pRecommendMonitorModes->VideoPresentTargetId];
    status = pRecommendMonitorModes->pMonitorSourceModeSetInterface->pfnGetNumModes(
        pRecommendMonitorModes->hMonitorSourceModeSet,
        &numModes
    );
    if (!NT_SUCCESS(status)) {
        return status;
    }

    /* If monitor.sys already populated EDID modes (when QueryDeviceDescriptor succeeded), leave intact;
     * otherwise inject safe parsed / fallback modes so headless or test monitors always work.
     */
    if (numModes > 0 && tgt->HasMonitorEdid) {
        return STATUS_SUCCESS;
    }

    {
        ULONG count = (tgt->ModeCount > 0) ? tgt->ModeCount : RTL_NUMBER_OF(g_FallbackMonitorModes);
        const VC7_DISPLAY_TIMING *list = (tgt->ModeCount > 0) ? tgt->Modes : g_FallbackMonitorModes;
        for (ULONG i = 0; i < count; i++) {
            D3DKMDT_MONITOR_SOURCE_MODE *monMode = NULL;
            D3DKMDT_MONITOR_SOURCE_MODE_ID savedId;
            if (!NT_SUCCESS(pRecommendMonitorModes->pMonitorSourceModeSetInterface->pfnCreateNewModeInfo(
                    pRecommendMonitorModes->hMonitorSourceModeSet, &monMode))) {
                continue;
            }
            savedId = monMode->Id;
            RtlZeroMemory(monMode, sizeof(*monMode));
            monMode->Id = savedId;
            Vc7FillVideoSignalInfo(&list[i], &monMode->VideoSignalInfo);
            monMode->ColorBasis = D3DKMDT_CB_SRGB;
            monMode->ColorCoeffDynamicRanges.FirstChannel  = 8;
            monMode->ColorCoeffDynamicRanges.SecondChannel = 8;
            monMode->ColorCoeffDynamicRanges.ThirdChannel  = 8;
            monMode->ColorCoeffDynamicRanges.FourthChannel = 0;
            monMode->Origin     = D3DKMDT_MCO_DRIVER;
            monMode->Preference = (i == 0 && numModes == 0) ? D3DKMDT_MP_PREFERRED : D3DKMDT_MP_NOTPREFERRED;
            if (!NT_SUCCESS(pRecommendMonitorModes->pMonitorSourceModeSetInterface->pfnAddMode(
                    pRecommendMonitorModes->hMonitorSourceModeSet, monMode))) {
                (VOID)pRecommendMonitorModes->pMonitorSourceModeSetInterface->pfnReleaseModeInfo(
                    pRecommendMonitorModes->hMonitorSourceModeSet, monMode);
            }
        }
    }

    return STATUS_SUCCESS;
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static VOID
Vc7WaitTargetVBlank(
    _In_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONG TargetId
)
{
    if (Ext == NULL || TargetId >= VC7_MAX_DISPLAY_TARGETS ||
        KeGetCurrentIrql() != PASSIVE_LEVEL ||
        !Ext->Targets[TargetId].PoweredOn ||
        Ext->Targets[TargetId].ActiveTiming.VActive == 0UL) {
        return;
    }
    for (ULONG tries = 0UL; tries < 400UL; tries++) {
        BOOLEAN inVBlank = FALSE;
        (VOID)Vc7Hvs6GetScanLine(Ext, TargetId, &inVBlank);
        if (inVBlank) {
            break;
        }
        KeStallExecutionProcessor(50);
    }
}

_Use_decl_annotations_
NTSTATUS
Vc7SetVidPnSourceVisibility(
    VOID *MiniportDeviceContext,
    CONST DXGKARG_SETVIDPNSOURCEVISIBILITY *pSetVidPnSourceVisibility
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)MiniportDeviceContext;

    if (ext == NULL || pSetVidPnSourceVisibility == NULL ||
        (pSetVidPnSourceVisibility->VidPnSourceId >= VC7_MAX_DISPLAY_TARGETS &&
         pSetVidPnSourceVisibility->VidPnSourceId != D3DDDI_ID_ALL)) {
        return STATUS_INVALID_PARAMETER;
    }

    Vc7TraceSlot(ext, 17, VC7_TRACE_YELLOW);
    Vc7AcquireModeLock(ext);
    if (pSetVidPnSourceVisibility->VidPnSourceId == D3DDDI_ID_ALL) {
        BOOLEAN vis = pSetVidPnSourceVisibility->Visible ? TRUE : FALSE;
        for (ULONG sid = 0; sid < VC7_MAX_DISPLAY_TARGETS; sid++) {
            if (ext->Sources[sid].Active || !vis) {
                ext->Sources[sid].Visible = vis;
                for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
                    if ((ext->Sources[sid].AttachedTargetMask & (1UL << t)) != 0 && ext->Targets[t].PoweredOn) {
                        Vc7WaitTargetVBlank(ext, t);
                        Vc7Hvs6UpdateChannelPlanes(ext, t, sid, !ext->Sources[sid].Visible);
                    }
                }
            }
        }
    } else {
        ULONG sid = pSetVidPnSourceVisibility->VidPnSourceId;
        ext->Sources[sid].Visible = pSetVidPnSourceVisibility->Visible ? TRUE : FALSE;

        for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
            if ((ext->Sources[sid].AttachedTargetMask & (1UL << t)) != 0 && ext->Targets[t].PoweredOn) {
                Vc7WaitTargetVBlank(ext, t);
                Vc7Hvs6UpdateChannelPlanes(ext, t, sid, !ext->Sources[sid].Visible);
            }
        }
    }
    Vc7ReleaseModeLock(ext);

    Vc7TraceSlot(ext, 17, VC7_TRACE_GREEN);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Vc7CommitVidPn(
    VOID *MiniportDeviceContext,
    CONST DXGKARG_COMMITVIDPN *CONST pCommitVidPn
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)MiniportDeviceContext;
    const DXGK_VIDPN_INTERFACE *vidPnIfc = NULL;
    D3DKMDT_HVIDPNTOPOLOGY topo = NULL;
    const DXGK_VIDPNTOPOLOGY_INTERFACE *topoIfc = NULL;
    const D3DKMDT_VIDPN_PRESENT_PATH *path = NULL;
    const D3DKMDT_VIDPN_PRESENT_PATH *nextPath = NULL;
    BOOLEAN targetKeepAlive[VC7_MAX_DISPLAY_TARGETS] = { FALSE, FALSE };
    ULONG targetSourceMap[VC7_MAX_DISPLAY_TARGETS]   = { 0, 0 };
    VC7_DISPLAY_TIMING targetTimingMap[VC7_MAX_DISPLAY_TARGETS];
    D3DKMDT_VIDPN_PRESENT_PATH_ROTATION sourceRot[VC7_MAX_DISPLAY_TARGETS] = {
        D3DKMDT_VPPR_IDENTITY, D3DKMDT_VPPR_IDENTITY
    };
    ULONG srcW[VC7_MAX_DISPLAY_TARGETS] = { 0, 0 };
    ULONG srcH[VC7_MAX_DISPLAY_TARGETS] = { 0, 0 };
    ULONG srcStride[VC7_MAX_DISPLAY_TARGETS] = { 0, 0 };
    D3DDDIFORMAT srcFmt[VC7_MAX_DISPLAY_TARGETS] = { D3DDDIFMT_A8R8G8B8, D3DDDIFMT_A8R8G8B8 };
    NTSTATUS status;

    if (ext == NULL || pCommitVidPn == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    Vc7TraceSlot(ext, 16, VC7_TRACE_YELLOW);
    RtlZeroMemory(targetTimingMap, sizeof(targetTimingMap));

    Vc7AcquireModeLock(ext);

    if (pCommitVidPn->hFunctionalVidPn == NULL || pCommitVidPn->Flags.PathPoweredOff) {
        if (pCommitVidPn->AffectedVidPnSourceId == D3DDDI_ID_ALL) {
            for (ULONG sid = 0; sid < VC7_MAX_DISPLAY_TARGETS; sid++) {
                ext->Sources[sid].Visible            = FALSE;
                ext->Sources[sid].MpoFlipMode        = FALSE;
                ext->Sources[sid].MpoActive          = FALSE;
                ext->Sources[sid].MpoActivePlaneCount = 0UL;
                RtlZeroMemory(ext->Sources[sid].MpoPlanes, sizeof(ext->Sources[sid].MpoPlanes));
                RtlZeroMemory(ext->Sources[sid].MpoLayerSeen, sizeof(ext->Sources[sid].MpoLayerSeen));
                for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
                    if ((ext->Sources[sid].AttachedTargetMask & (1UL << t)) != 0) {
                        ext->PendingVsyncUseMpo2[t] = FALSE;
                        Vc7HdmiDisableOutput(ext, t, TRUE);
                    }
                }
                ext->Sources[sid].AttachedTargetMask = 0;
                ext->Sources[sid].Active             = FALSE;
            }
        } else if (pCommitVidPn->AffectedVidPnSourceId < VC7_MAX_DISPLAY_TARGETS) {
            ULONG sid = pCommitVidPn->AffectedVidPnSourceId;
            ext->Sources[sid].Visible            = FALSE;
            ext->Sources[sid].MpoFlipMode        = FALSE;
            ext->Sources[sid].MpoActive          = FALSE;
            ext->Sources[sid].MpoActivePlaneCount = 0UL;
            RtlZeroMemory(ext->Sources[sid].MpoPlanes, sizeof(ext->Sources[sid].MpoPlanes));
            RtlZeroMemory(ext->Sources[sid].MpoLayerSeen, sizeof(ext->Sources[sid].MpoLayerSeen));
            for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
                if ((ext->Sources[sid].AttachedTargetMask & (1UL << t)) != 0) {
                    ext->PendingVsyncUseMpo2[t] = FALSE;
                    Vc7HdmiDisableOutput(ext, t, TRUE);
                }
            }
            ext->Sources[sid].AttachedTargetMask = 0;
            ext->Sources[sid].Active             = FALSE;
        }
        Vc7SyncVsyncHwAndTimer(ext);
        Vc7ReleaseModeLock(ext);
        return STATUS_SUCCESS;
    }

    status = ext->DxgkInterface.DxgkCbQueryVidPnInterface(
        pCommitVidPn->hFunctionalVidPn,
        DXGK_VIDPN_INTERFACE_VERSION_V1,
        &vidPnIfc
    );
    if (!NT_SUCCESS(status)) {
        Vc7ReleaseModeLock(ext);
        return status;
    }

    status = vidPnIfc->pfnGetTopology(pCommitVidPn->hFunctionalVidPn, &topo, &topoIfc);
    if (!NT_SUCCESS(status)) {
        Vc7ReleaseModeLock(ext);
        return status;
    }

    status = topoIfc->pfnAcquireFirstPathInfo(topo, &path);
    if (status == STATUS_GRAPHICS_DATASET_IS_EMPTY ||
        status == STATUS_GRAPHICS_NO_MORE_ELEMENTS_IN_DATASET) {
        for (ULONG s = 0; s < VC7_MAX_DISPLAY_TARGETS; s++) {
            ext->Sources[s].Active             = FALSE;
            ext->Sources[s].Visible            = FALSE;
            ext->Sources[s].AttachedTargetMask = 0;
        }
        for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
            Vc7HdmiDisableOutput(ext, t, TRUE);
        }
        Vc7SyncVsyncHwAndTimer(ext);
        Vc7ReleaseModeLock(ext);
        return STATUS_SUCCESS;
    }
    if (status != STATUS_SUCCESS || path == NULL) {
        Vc7ReleaseModeLock(ext);
        return NT_SUCCESS(status) ? STATUS_UNSUCCESSFUL : status;
    }

    while (path != NULL) {
        ULONG sid = path->VidPnSourceId;
        ULONG tid = path->VidPnTargetId;

        if (sid < VC7_MAX_DISPLAY_TARGETS && tid < VC7_MAX_DISPLAY_TARGETS) {
            D3DKMDT_HVIDPNSOURCEMODESET srcSet = NULL;
            const DXGK_VIDPNSOURCEMODESET_INTERFACE *srcIfc = NULL;
            const D3DKMDT_VIDPN_SOURCE_MODE *pinnedSrc = NULL;
            D3DKMDT_HVIDPNTARGETMODESET tgtSet = NULL;
            const DXGK_VIDPNTARGETMODESET_INTERFACE *tgtIfc = NULL;
            const D3DKMDT_VIDPN_TARGET_MODE *pinnedTgt = NULL;

            if (NT_SUCCESS(vidPnIfc->pfnAcquireSourceModeSet(pCommitVidPn->hFunctionalVidPn, sid, &srcSet, &srcIfc))) {
                pinnedSrc = NULL;
                if (srcIfc->pfnAcquirePinnedModeInfo(srcSet, &pinnedSrc) == STATUS_SUCCESS && pinnedSrc != NULL) {
                    srcW[sid]      = pinnedSrc->Format.Graphics.PrimSurfSize.cx;
                    srcH[sid]      = pinnedSrc->Format.Graphics.PrimSurfSize.cy;
                    srcStride[sid] = pinnedSrc->Format.Graphics.Stride;
                    srcFmt[sid]    = pinnedSrc->Format.Graphics.PixelFormat;
                    (VOID)srcIfc->pfnReleaseModeInfo(srcSet, pinnedSrc);
                }
                (VOID)vidPnIfc->pfnReleaseSourceModeSet(pCommitVidPn->hFunctionalVidPn, srcSet);
            }

            if (NT_SUCCESS(vidPnIfc->pfnAcquireTargetModeSet(pCommitVidPn->hFunctionalVidPn, tid, &tgtSet, &tgtIfc))) {
                pinnedTgt = NULL;
                if (tgtIfc->pfnAcquirePinnedModeInfo(tgtSet, &pinnedTgt) == STATUS_SUCCESS && pinnedTgt != NULL) {
                    if (Vc7LookupTargetTimingForSignal(ext, tid, &pinnedTgt->VideoSignalInfo, &targetTimingMap[tid])) {
                        targetKeepAlive[tid] = TRUE;
                        targetSourceMap[tid] = sid;
                        sourceRot[sid] = (path->ContentTransformation.Rotation >= D3DKMDT_VPPR_IDENTITY &&
                                          path->ContentTransformation.Rotation <= D3DKMDT_VPPR_ROTATE270)
                                             ? path->ContentTransformation.Rotation
                                             : D3DKMDT_VPPR_IDENTITY;
                    }
                    (VOID)tgtIfc->pfnReleaseModeInfo(tgtSet, pinnedTgt);
                }
                (VOID)vidPnIfc->pfnReleaseTargetModeSet(pCommitVidPn->hFunctionalVidPn, tgtSet);
            }
        }

        nextPath = NULL;
        status = topoIfc->pfnAcquireNextPathInfo(topo, path, &nextPath);
        (VOID)topoIfc->pfnReleasePathInfo(topo, path);
        path = (status == STATUS_SUCCESS) ? nextPath : NULL;
    }

    if (!Vc7Hvs6CheckBudget(
            ext,
            targetKeepAlive[0] ? targetTimingMap[0].HActive : 0UL,
            targetKeepAlive[1] ? targetTimingMap[1].HActive : 0UL,
            FALSE)) {
        Vc7ReleaseModeLock(ext);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    {
        ULONG newAttachedMask[VC7_MAX_DISPLAY_TARGETS] = { 0, 0 };
        for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
            if (targetKeepAlive[t] && targetSourceMap[t] < VC7_MAX_DISPLAY_TARGETS) {
                newAttachedMask[targetSourceMap[t]] |= (1UL << t);
            }
        }

        for (ULONG s = 0; s < VC7_MAX_DISPLAY_TARGETS; s++) {
            ext->Sources[s].AttachedTargetMask = newAttachedMask[s];
            if (srcW[s] > 0 && srcH[s] > 0) {
                BOOLEAN geomChanged = (ext->Sources[s].Width != srcW[s] ||
                                       ext->Sources[s].Height != srcH[s] ||
                                       ext->Sources[s].Rotation != sourceRot[s]);
                BOOLEAN clearMpo = (geomChanged ||
                                    s == pCommitVidPn->AffectedVidPnSourceId ||
                                    pCommitVidPn->AffectedVidPnSourceId == D3DDDI_ID_ALL)
                                       ? TRUE
                                       : FALSE;
                {
                    KIRQL hvsIrql;
                    KeAcquireSpinLock(&ext->HvsLock, &hvsIrql);
                    if (clearMpo) {
                        ext->Sources[s].MpoFlipMode         = FALSE;
                        ext->Sources[s].MpoActive           = FALSE;
                        ext->Sources[s].MpoActivePlaneCount = 0UL;
                        RtlZeroMemory(ext->Sources[s].MpoPlanes, sizeof(ext->Sources[s].MpoPlanes));
                        RtlZeroMemory(ext->Sources[s].MpoLayerSeen, sizeof(ext->Sources[s].MpoLayerSeen));
                        for (ULONG t = 0UL; t < VC7_MAX_DISPLAY_TARGETS; t++) {
                            if ((newAttachedMask[s] & (1UL << t)) != 0UL) {
                                ext->TargetHwPosted[t].Valid       = FALSE;
                                ext->TargetHwPosted[t].MpoFlipMode = FALSE;
                            }
                        }
                    }
                    ext->Sources[s].Active      = TRUE;
                    ext->Sources[s].Visible     = TRUE;
                    ext->Sources[s].Width       = srcW[s];
                    ext->Sources[s].Height      = srcH[s];
                    ext->Sources[s].Pitch       = (srcStride[s] != 0) ? srcStride[s] : (srcW[s] * 4UL);
                    ext->Sources[s].ColorFormat = srcFmt[s];
                    ext->Sources[s].Rotation    = sourceRot[s];
                    if (ext->FullWddmMode) {
                        if (pCommitVidPn->hPrimaryAllocation != NULL) {
                            PVC7_ALLOCATION prim = (PVC7_ALLOCATION)pCommitVidPn->hPrimaryAllocation;
                            if (prim->Magic == VC7_ALLOC_PRIV_MAGIC && prim->IsResidentInSeg1 &&
                                (s == pCommitVidPn->AffectedVidPnSourceId ||
                                 (pCommitVidPn->AffectedVidPnSourceId == D3DDDI_ID_ALL && prim->VidPnSourceId == s)) &&
                                Vc7ValidateSeg1ScanoutBounds(ext, prim->SegmentOffset, srcW[s], srcH[s], ext->Sources[s].Pitch)) {
                                ext->Sources[s].PrimarySurface.PhysAddr =
                                    (ULONGLONG)ext->LocalVramPhys.QuadPart + prim->SegmentOffset;
                                ext->Sources[s].CurrentPrimarySegOffset.QuadPart = (LONGLONG)prim->SegmentOffset;
                            }
                        }
                        if (ext->Sources[s].PrimarySurface.PhysAddr == 0 &&
                            InterlockedCompareExchange(&ext->PrimaryFlips, 0L, 0L) == 0L &&
                            ext->Sources[s].ScanoutPhys.QuadPart != 0) {
                            ext->Sources[s].PrimarySurface.PhysAddr = (ULONGLONG)ext->Sources[s].ScanoutPhys.QuadPart;
                        }
                    } else {
                        ext->Sources[s].PrimarySurface.PhysAddr = (ULONGLONG)ext->Sources[s].ScanoutPhys.QuadPart;
                    }
                    ext->Sources[s].PrimarySurface.Width      = srcW[s];
                    ext->Sources[s].PrimarySurface.Height     = srcH[s];
                    ext->Sources[s].PrimarySurface.PitchBytes = ext->Sources[s].Pitch;
                    ext->Sources[s].PrimarySurface.Format     = srcFmt[s];
                    ext->Sources[s].PrimarySurface.Layout     = Vc7LayoutLinear;
                    KeReleaseSpinLock(&ext->HvsLock, hvsIrql);
                }
                if (!ext->FullWddmMode && geomChanged && ext->Sources[s].ScanoutVirt != NULL) {
                    RtlZeroMemory(ext->Sources[s].ScanoutVirt, ext->Sources[s].ScanoutAllocBytes);
                    __dsb(_ARM64_BARRIER_SY);
                }
                if (geomChanged && ext->Sources[s].CursorHasShape) {
                    Vc7CursorReapplyRotation(ext, s);
                }
            } else {
                KIRQL hvsIrql;
                KeAcquireSpinLock(&ext->HvsLock, &hvsIrql);
                ext->Sources[s].Active  = FALSE;
                ext->Sources[s].Visible = FALSE;
                KeReleaseSpinLock(&ext->HvsLock, hvsIrql);
            }
        }
    }

    /* 1. Quiesce disabled / DPMS-off targets first and pre-configure max display clocks
     *    before starting any target so enabling Target 1 never shifts Target 0 scanout.
     *    Temporarily mask AON HPD across DVP/PHY modeset so transient TMDS/SCDC glitches
     *    cannot fire a slow 27 MHz AON_INTC IRQ while PV0 VSync is armed. */
    {
        BOOLEAN rearmHpdIrq = (ext->Started && !ext->Removing && ext->HpdIrqEnabled) ? TRUE : FALSE;
        ULONG maxClk = 0UL;
        ULONG hsmHz  = 0UL;
        if (rearmHpdIrq) {
            Vc7AonSetHpdInterrupt(ext, FALSE);
        }
        for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
            if (!targetKeepAlive[t]) {
                RtlZeroMemory(&ext->VidPnSavedTiming[t], sizeof(ext->VidPnSavedTiming[t]));
                Vc7HdmiDisableOutput(ext, t, TRUE);
                continue;
            }
            if (ext->Targets[t].DpmsOff && !ext->Targets[t].VirtualConnected && ext->Targets[t].Connected) {
                ext->VidPnSavedTiming[t] = targetTimingMap[t];
                ext->Targets[t].ActiveTiming = targetTimingMap[t];
                Vc7HdmiDisableOutput(ext, t, TRUE);
                continue;
            }
            if (!ext->Targets[t].VirtualConnected && ext->Targets[t].Connected &&
                targetTimingMap[t].PixelClockHz > maxClk) {
                maxClk = targetTimingMap[t].PixelClockHz;
            }
        }
        if (maxClk > 0UL) {
            (VOID)Vc7MboxConfigureDisplayClocks(ext, maxClk, &hsmHz);
            if (hsmHz > 0UL) {
                ext->HsmClockHz = hsmHz;
            }
        }

        for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
            if (!targetKeepAlive[t]) {
                continue;
            }
            ULONG sid = targetSourceMap[t];
            if (sid >= VC7_MAX_DISPLAY_TARGETS) {
                continue;
            }
            ext->VidPnSavedTiming[t] = targetTimingMap[t];
            if (ext->Targets[t].VirtualConnected || !ext->Targets[t].Connected) {
                Vc7EnableVirtualTargetMode(ext, t, sid, &targetTimingMap[t]);
            } else if (ext->Targets[t].DpmsOff) {
                continue;
            } else if (ext->Targets[t].PoweredOn &&
                RtlCompareMemory(&ext->Targets[t].ActiveTiming, &targetTimingMap[t], sizeof(VC7_DISPLAY_TIMING)) ==
                    sizeof(VC7_DISPLAY_TIMING)) {
                Vc7WaitTargetVBlank(ext, t);
                Vc7Hvs6UpdateChannelPlanes(ext, t, sid, !ext->Sources[sid].Visible);
            } else {
                (VOID)Vc7HdmiEnableMode(ext, t, sid, &targetTimingMap[t]);
            }
        }

        Vc7SyncVsyncHwAndTimer(ext);

        if (!ext->DisplayDoneNotified) {
            ext->DisplayDoneNotified = TRUE;
            (VOID)Vc7MboxNotifyDisplayDone();
            rearmHpdIrq = (ext->Started && !ext->Removing) ? TRUE : FALSE;
        }
        if (rearmHpdIrq && ext->Started && !ext->Removing &&
            InterlockedCompareExchange(&ext->PendingHpdWork, 0L, 0L) == 0L &&
            InterlockedCompareExchange(&ext->HpdWorkItemQueued, 0L, 0L) == 0L) {
            Vc7AonSetHpdInterrupt(ext, TRUE);
        }
    }

    Vc7ReleaseModeLock(ext);
    Vc7TraceSlot(ext, 16, VC7_TRACE_GREEN);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Vc7UpdateActiveVidPnPresentPath(
    VOID *MiniportDeviceContext,
    CONST DXGKARG_UPDATEACTIVEVIDPNPRESENTPATH *CONST pUpdateActiveVidPnPresentPath
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)MiniportDeviceContext;
    const D3DKMDT_VIDPN_PRESENT_PATH *path;
    ULONG sid, tid;

    if (ext == NULL || pUpdateActiveVidPnPresentPath == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    path = &pUpdateActiveVidPnPresentPath->VidPnPresentPathInfo;
    sid  = path->VidPnSourceId;
    tid  = path->VidPnTargetId;
    if (sid >= VC7_MAX_DISPLAY_TARGETS || tid >= VC7_MAX_DISPLAY_TARGETS) {
        return STATUS_INVALID_PARAMETER;
    }

    Vc7AcquireModeLock(ext);
    if (path->ContentTransformation.Rotation >= D3DKMDT_VPPR_IDENTITY &&
        path->ContentTransformation.Rotation <= D3DKMDT_VPPR_ROTATE270 &&
        ext->Sources[sid].Rotation != path->ContentTransformation.Rotation) {
        KIRQL hvsIrql;
        KeAcquireSpinLock(&ext->HvsLock, &hvsIrql);
        ext->Sources[sid].Rotation = path->ContentTransformation.Rotation;
        KeReleaseSpinLock(&ext->HvsLock, hvsIrql);
        Vc7CursorReapplyRotation(ext, sid);
    }
    if (ext->Targets[tid].PoweredOn) {
        Vc7WaitTargetVBlank(ext, tid);
        Vc7Hvs6UpdateChannelPlanes(ext, tid, sid, !ext->Sources[sid].Visible);
    }
    Vc7ReleaseModeLock(ext);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Vc7QueryVidPnHwCapability(
    VOID *MiniportDeviceContext,
    DXGKARG_QUERYVIDPNHWCAPABILITY *pVidPnHwCapability
)
{
    UNREFERENCED_PARAMETER(MiniportDeviceContext);
    if (pVidPnHwCapability == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    RtlZeroMemory(&pVidPnHwCapability->VidPnHWCaps, sizeof(pVidPnHwCapability->VidPnHWCaps));
    pVidPnHwCapability->VidPnHWCaps.DriverRotation     = 1;
    pVidPnHwCapability->VidPnHWCaps.DriverCloning      = 1;
    pVidPnHwCapability->VidPnHWCaps.DriverColorConvert = 1;
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
VOID
Vc7VidPnApplyAllTargets(
    PVC7_DEVICE_EXTENSION Ext
)
{
    Vc7AcquireModeLock(Ext);
    for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
        if (Ext->Targets[t].PoweredOn && Ext->Targets[t].Connected && !Ext->Targets[t].VirtualConnected) {
            ULONG sid = VC7_MAX_DISPLAY_TARGETS;
            if ((Ext->Sources[0].AttachedTargetMask & (1UL << t)) != 0UL) {
                sid = 0UL;
            } else if ((Ext->Sources[1].AttachedTargetMask & (1UL << t)) != 0UL) {
                sid = 1UL;
            }
            if (sid < VC7_MAX_DISPLAY_TARGETS && Ext->Sources[sid].Active) {
                Vc7WaitTargetVBlank(Ext, t);
                Vc7Hvs6UpdateChannelPlanes(Ext, t, sid, !Ext->Sources[sid].Visible);
            }
        }
    }
    Vc7ReleaseModeLock(Ext);
}
