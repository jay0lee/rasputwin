/*
 * RasPutWin - Full WDDM 2.7 (HwSchMode = 0) Miniport Entry & DDIs (dxgk_entry_full.c)
 *
 * Implements:
 *   - Unified DriverEntry dispatching WddmMode=0 (M1 KMDOD) vs WddmMode=1 (M2.1 Full WDDM 2.7)
 *   - DXGKDDI_INTERFACE_VERSION_WDDM2_7 (0xC004) DRIVER_INITIALIZATION_DATA
 *   - VidMm Segments (Seg 1: 64 MB 40-bit AXI DirectFlip carveout; Seg 2: 1 GB Implicit SysMem)
 *   - 31-bit 2-level 4-KB GpuMmu (PageTableSegmentId=0, <= 4 KB per level, CPU_VIRTUAL)
 *   - Allocation/Device/Context/Process lifecycle & StandardAllocations (SharedPrimary/Shadow/Staging/GDI)
 *   - BuildPagingBuffer (UpdatePageTable, FlushTlb, TransferVirtual, FillVirtual, SignalMonitoredFence)
 *   - DIRQL-safe SetVidPnSourceAddress, ControlInterrupt2/3, Monitored Fences, and Per-Engine TDR
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 */

#include "vc7km.h"

ULONG_PTR g_Vc7DriverImageBase = 0;
PDRIVER_OBJECT g_Vc7DriverObject = NULL;

static DXGKDDI_QUERYADAPTERINFO                  Vc7QueryAdapterInfoFull;
static DXGKDDI_GETNODEMETADATA                   Vc7GetNodeMetadata;
static DXGKDDI_CREATEPROCESS                     Vc7CreateProcess;
static DXGKDDI_DESTROYPROCESS                    Vc7DestroyProcess;
static DXGKDDI_GETROOTPAGETABLESIZE              Vc7GetRootPageTableSize;
static DXGKDDI_SETROOTPAGETABLE                  Vc7SetRootPageTable;
static DXGKDDI_CREATEDEVICE                      Vc7CreateDevice;
static DXGKDDI_DESTROYDEVICE                     Vc7DestroyDevice;
static DXGKDDI_CREATECONTEXT                     Vc7CreateContext;
static DXGKDDI_DESTROYCONTEXT                    Vc7DestroyContext;
static DXGKDDI_GETSTANDARDALLOCATIONDRIVERDATA   Vc7GetStandardAllocationDriverData;
static DXGKDDI_CREATEALLOCATION                  Vc7CreateAllocation;
static DXGKDDI_DESTROYALLOCATION                 Vc7DestroyAllocation;
static DXGKDDI_DESCRIBEALLOCATION                Vc7DescribeAllocation;
static DXGKDDI_OPENALLOCATIONINFO                Vc7OpenAllocation;
static DXGKDDI_CLOSEALLOCATION                   Vc7CloseAllocation;
static DXGKDDI_BUILDPAGINGBUFFER                 Vc7BuildPagingBuffer;
static DXGKDDI_SIGNALMONITOREDFENCE              Vc7SignalMonitoredFence;
static DXGKDDI_SUBMITCOMMANDVIRTUAL              Vc7SubmitCommandVirtual;
static DXGKDDI_VALIDATESUBMITCOMMAND             Vc7ValidateSubmitCommand;
static DXGKDDI_PREEMPTCOMMAND                    Vc7PreemptCommand;
static DXGKDDI_CANCELCOMMAND                     Vc7CancelCommand;
static DXGKDDI_QUERYCURRENTFENCE                 Vc7QueryCurrentFence;
static DXGKDDI_RENDER                            Vc7Render;
static DXGKDDI_PRESENT                           Vc7Present;
static DXGKDDI_PATCH                             Vc7Patch;
static DXGKDDI_SUBMITCOMMAND                     Vc7SubmitCommandLegacy;
static DXGKDDI_ACQUIRESWIZZLINGRANGE             Vc7AcquireSwizzlingRange;
static DXGKDDI_RELEASESWIZZLINGRANGE             Vc7ReleaseSwizzlingRange;
static DXGKDDI_QUERYDEPENDENTENGINEGROUP         Vc7QueryDependentEngineGroup;
static DXGKDDI_QUERYENGINESTATUS                 Vc7QueryEngineStatus;
static DXGKDDI_RESETENGINE                       Vc7ResetEngine;
static DXGKDDI_RESETFROMTIMEOUT                  Vc7ResetFromTimeout;
static DXGKDDI_RESTARTFROMTIMEOUT                Vc7RestartFromTimeout;
static DXGKDDI_CALIBRATEGPUCLOCK                 Vc7CalibrateGpuClock;
static DXGKDDI_SETSTABLEPOWERSTATE               Vc7SetStablePowerState;
static DXGKDDI_FORMATHISTORYBUFFER               Vc7FormatHistoryBuffer;
static DXGKDDI_SETVIDPNSOURCEADDRESS                               Vc7SetVidPnSourceAddress;
static DXGKDDI_SETVIDPNSOURCEADDRESSWITHMULTIPLANEOVERLAY          Vc7SetVidPnSourceAddressMpo1;
static DXGKDDI_SETVIDPNSOURCEADDRESSWITHMULTIPLANEOVERLAY2         Vc7SetVidPnSourceAddressMpo2;
static DXGKDDI_SETVIDPNSOURCEADDRESSWITHMULTIPLANEOVERLAY3         Vc7SetVidPnSourceAddressMpo3;
static DXGKDDI_CHECKMULTIPLANEOVERLAYSUPPORT3                      Vc7CheckMultiPlaneOverlaySupport3;
static DXGKDDI_GETMULTIPLANEOVERLAYCAPS                            Vc7GetMultiPlaneOverlayCaps;
static DXGKDDI_GETPOSTCOMPOSITIONCAPS                              Vc7GetPostCompositionCaps;
static DXGKDDI_POSTMULTIPLANEOVERLAYPRESENT                        Vc7PostMultiPlaneOverlayPresent;
static DXGKDDI_CONTROLINTERRUPT2                                   Vc7ControlInterrupt2;
static DXGKDDI_CONTROLINTERRUPT3                 Vc7ControlInterrupt3;
static DXGKDDI_RECOMMENDVIDPNTOPOLOGY            Vc7RecommendVidPnTopology;
static DXGKDDI_UPDATEMONITORLINKINFO             Vc7UpdateMonitorLinkInfo;
static DXGKDDI_STOPCAPTURE                       Vc7StopCapture;
static DXGKDDI_QUERYDIAGNOSTICTYPESSUPPORT       Vc7QueryDiagnosticTypesSupport;
static DXGKDDI_CONTROLDIAGNOSTICREPORTING        Vc7ControlDiagnosticReporting;
static DXGKDDI_COLLECTDIAGNOSTICINFO             Vc7CollectDiagnosticInfo;
static DXGKDDI_BEGINEXCLUSIVEACCESS              Vc7BeginExclusiveAccess;
static DXGKDDI_ENDEXCLUSIVEACCESS                Vc7EndExclusiveAccess;

/* =========================================================================
 * QueryAdapterInfo (WDDM 2.7)
 * ========================================================================= */

_Use_decl_annotations_
static NTSTATUS
Vc7QueryAdapterInfoFull(
    VOID *MiniportDeviceContext,
    CONST DXGKARG_QUERYADAPTERINFO *pQueryAdapterInfo
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)MiniportDeviceContext;

    if (ext == NULL || pQueryAdapterInfo == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    ext->LastQaiType = (ULONG)pQueryAdapterInfo->Type;
    ext->LastDdiId   = 0x100UL;

    switch (pQueryAdapterInfo->Type) {
    case DXGKQAITYPE_WDDMDEVICECAPS: {
        /* Queried AFTER AddDevice and BEFORE StartDevice on WDDM 2.6+ */
        DXGK_WDDMDEVICECAPS *caps = (DXGK_WDDMDEVICECAPS *)pQueryAdapterInfo->pOutputData;
        Vc7TraceSlot(ext, 0, VC7_TRACE_YELLOW);
        if (caps == NULL || pQueryAdapterInfo->OutputDataSize < sizeof(DXGK_WDDMDEVICECAPS)) {
            Vc7TraceSlot(ext, 0, VC7_TRACE_RED);
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(caps, pQueryAdapterInfo->OutputDataSize);
        caps->WDDMVersion = DXGKDDI_WDDMv2_7;
        Vc7TraceSlot(ext, 0, VC7_TRACE_GREEN);
        return STATUS_SUCCESS;
    }

    case DXGKQAITYPE_DRIVERCAPS: {
        DXGK_DRIVERCAPS *caps = (DXGK_DRIVERCAPS *)pQueryAdapterInfo->pOutputData;
        Vc7TraceSlot(ext, 5, VC7_TRACE_YELLOW);
        if (caps == NULL || pQueryAdapterInfo->OutputDataSize < sizeof(DXGK_DRIVERCAPS)) {
            Vc7TraceSlot(ext, 5, VC7_TRACE_RED);
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(caps, pQueryAdapterInfo->OutputDataSize);
        caps->HighestAcceptableAddress.QuadPart            = 0xFFFFFFFFFFULL;
        caps->MaxAllocationListSlotId                      = 256;
        caps->ApertureSegmentCommitLimit                   = (ext->SysApertureBytes != 0)
                                                                 ? ext->SysApertureBytes
                                                                 : (SIZE_T)VC7_SYS_APERTURE_BYTES;
        caps->MaxPointerWidth                              = VC7_CURSOR_MAX_DIM;
        caps->MaxPointerHeight                             = VC7_CURSOR_MAX_DIM;
        caps->PointerCaps.Monochrome                       = 1;
        caps->PointerCaps.Color                            = 1;
        caps->PointerCaps.MaskedColor                      = 0;
        caps->MaxQueuedFlipOnVSync                         = 1;
        caps->FlipCaps.FlipOnVSyncMmIo                     = 1;
        caps->FlipCaps.FlipImmediateMmIo                   = 0; /* HVS6 LPTRS is VSync-latched (PF_LINES=8, 2-bank UPM) */
        caps->FlipCaps.FlipIndependent                     = 1;
        caps->PresentationCaps.SupportKernelModeCommandBuffer = 0; /* M2.1: WARP into Segment 1 until M2.3 UMD ships */
        caps->PresentationCaps.SupportSoftwareDeviceBitmaps   = 1;
        caps->PresentationCaps.NoCacheCoherentApertureMemory  = 1;
        caps->PresentationCaps.AlignmentShift                 = 2; /* 4-byte pitch alignment */
        caps->PresentationCaps.MaxTextureWidthShift           = 2; /* 2^(2+10) = 4096 */
        caps->PresentationCaps.MaxTextureHeightShift          = 2; /* 4096 */
        caps->SchedulingCaps.MultiEngineAware              = 1;
        caps->SchedulingCaps.VSyncPowerSaveAware           = 1;
        caps->SchedulingCaps.PreemptionAware               = 1;
        caps->SchedulingCaps.NoDmaPatching                 = 1;
        caps->SchedulingCaps.CancelCommandAware            = 1;
        caps->MemoryManagementCaps.OutOfOrderLock          = 1;
        caps->MemoryManagementCaps.VirtualAddressingSupported = 1;
        caps->MemoryManagementCaps.GpuMmuSupported         = 1;
        caps->MemoryManagementCaps.PagingNode              = 0;
        caps->GpuEngineTopology.NbAsymetricProcessingNodes = 2; /* Node 0 = V3D 7.1.6, Node 1 = BRCM2716 HEVC */
        caps->WDDMVersion                                  = DXGKDDI_WDDMv2_7;
        caps->PreemptionCaps.GraphicsPreemptionGranularity = D3DKMDT_GRAPHICS_PREEMPTION_DMA_BUFFER_BOUNDARY;
        caps->PreemptionCaps.ComputePreemptionGranularity  = D3DKMDT_COMPUTE_PREEMPTION_DMA_BUFFER_BOUNDARY;
        caps->SupportNonVGA                                = TRUE;
        caps->SupportSmoothRotation                        = TRUE;
        caps->SupportPerEngineTDR                          = TRUE;
        caps->SupportDirectFlip                            = TRUE;
        caps->SupportMultiPlaneOverlay                     = TRUE; /* HEVC-WP3: HVS6 3-plane MPO3 (RGB/NV12/P010/SAND128) */
        caps->MaxOverlayPlanes                             = VC7_MPO_MAX_PLANES;
        caps->SupportMultiPlaneOverlayImmediateFlip        = FALSE;
        caps->MaxQueuedMultiPlaneOverlayFlipVSync          = 1;
        caps->SupportSurpriseRemoval                       = TRUE;
        caps->InternalGpuVirtualAddressRangeStart          = VC7_KMD_GPU_VA_START;
        caps->InternalGpuVirtualAddressRangeEnd            = VC7_KMD_GPU_VA_END;
        Vc7TraceSlot(ext, 5, VC7_TRACE_GREEN);
        return STATUS_SUCCESS;
    }

    case DXGKQAITYPE_PHYSICALADAPTERCAPS: {
        DXGK_PHYSICALADAPTERCAPS *paCaps = (DXGK_PHYSICALADAPTERCAPS *)pQueryAdapterInfo->pOutputData;
        Vc7TraceSlot(ext, 21, VC7_TRACE_YELLOW);
        if (paCaps == NULL || pQueryAdapterInfo->OutputDataSize < sizeof(DXGK_PHYSICALADAPTERCAPS)) {
            Vc7TraceSlot(ext, 21, VC7_TRACE_RED);
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(paCaps, pQueryAdapterInfo->OutputDataSize);
        paCaps->NumExecutionNodes         = 2;
        paCaps->PagingNodeIndex           = 0;
        paCaps->DxgkPhysicalAdapterHandle = ext->DxgkDeviceHandle;
        paCaps->Flags.GpuMmuSupported     = 1;
        paCaps->Flags.MovePagingSupported = 0;
        Vc7TraceSlot(ext, 21, VC7_TRACE_GREEN);
        return STATUS_SUCCESS;
    }

    case DXGKQAITYPE_GPUMMUCAPS: {
        DXGK_GPUMMUCAPS *mmu = (DXGK_GPUMMUCAPS *)pQueryAdapterInfo->pOutputData;
        Vc7TraceSlot(ext, 22, VC7_TRACE_YELLOW);
        if (mmu == NULL || pQueryAdapterInfo->OutputDataSize < sizeof(DXGK_GPUMMUCAPS)) {
            Vc7TraceSlot(ext, 22, VC7_TRACE_RED);
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(mmu, pQueryAdapterInfo->OutputDataSize);
        mmu->ReadOnlyMemorySupported       = 1;
        mmu->ZeroInPteSupported            = 1;
        mmu->ExplicitPageTableInvalidation = 1;
        mmu->CacheCoherentMemorySupported  = 0; /* BCM2712 _CCA=0 non-coherent */
        mmu->PageTableUpdateMode           = DXGK_PAGETABLEUPDATE_CPU_VIRTUAL;
        mmu->VirtualAddressBitCount        = VC7_GPU_VA_BITS; /* 31-bit (2 GB) */
        mmu->PageTableLevelCount           = 2;
        Vc7TraceSlot(ext, 22, VC7_TRACE_GREEN);
        return STATUS_SUCCESS;
    }

    case DXGKQAITYPE_PAGETABLELEVELDESC: {
        const DXGK_QUERYPAGETABLELEVELDESCIN *inDesc =
            (const DXGK_QUERYPAGETABLELEVELDESCIN *)pQueryAdapterInfo->pInputData;
        DXGK_PAGE_TABLE_LEVEL_DESC *outDesc =
            (DXGK_PAGE_TABLE_LEVEL_DESC *)pQueryAdapterInfo->pOutputData;
        Vc7TraceSlot(ext, 23, VC7_TRACE_YELLOW);
        if (inDesc == NULL || outDesc == NULL ||
            pQueryAdapterInfo->InputDataSize < sizeof(DXGK_QUERYPAGETABLELEVELDESCIN) ||
            pQueryAdapterInfo->OutputDataSize < sizeof(DXGK_PAGE_TABLE_LEVEL_DESC)) {
            Vc7TraceSlot(ext, 23, VC7_TRACE_RED);
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(outDesc, sizeof(*outDesc));
        if (inDesc->LevelIndex == 0) {
            /* Leaf PT: 10 bits = 1024 x 4-byte V3D PTEs = 4096 bytes (<= 4 KB VidMm sysmem rule) */
            outDesc->PageTableIndexBitCount          = 10;
            outDesc->PageTableSegmentId              = 0;
            outDesc->PagingProcessPageTableSegmentId = 0;
            outDesc->PageTableSizeInBytes            = 4096;
            outDesc->PageTableAlignmentInBytes       = 4096;
            Vc7TraceSlot(ext, 23, VC7_TRACE_GREEN);
            return STATUS_SUCCESS;
        } else if (inDesc->LevelIndex == 1) {
            /* Root PD: 9 bits = 512 x 8-byte leaf PT entries = 4096 bytes (<= 4 KB VidMm sysmem rule) */
            outDesc->PageTableIndexBitCount          = 9;
            outDesc->PageTableSegmentId              = 0;
            outDesc->PagingProcessPageTableSegmentId = 0;
            outDesc->PageTableSizeInBytes            = 4096;
            outDesc->PageTableAlignmentInBytes       = 4096;
            Vc7TraceSlot(ext, 23, VC7_TRACE_GREEN);
            return STATUS_SUCCESS;
        }
        Vc7TraceSlot(ext, 23, VC7_TRACE_RED);
        return STATUS_INVALID_PARAMETER;
    }

    case DXGKQAITYPE_QUERYSEGMENT4: {
        DXGK_QUERYSEGMENTOUT4 *segOut = (DXGK_QUERYSEGMENTOUT4 *)pQueryAdapterInfo->pOutputData;
        Vc7TraceSlot(ext, 6, VC7_TRACE_YELLOW);
        if (segOut == NULL || pQueryAdapterInfo->OutputDataSize < sizeof(DXGK_QUERYSEGMENTOUT4)) {
            Vc7TraceSlot(ext, 6, VC7_TRACE_RED);
            return STATUS_BUFFER_TOO_SMALL;
        }
        if (segOut->pSegmentDescriptor == NULL) {
            segOut->NbSegment                   = 2;
            segOut->PagingBufferSegmentId       = 0; /* Contiguous write-combined sysmem paging buffer */
            segOut->PagingBufferSize            = 8192;
            segOut->PagingBufferPrivateDataSize = 4096;
            segOut->SegmentDescriptorStride     = sizeof(DXGK_SEGMENTDESCRIPTOR4);
            Vc7TraceSlot(ext, 6, VC7_TRACE_GREEN);
            return STATUS_SUCCESS;
        }
        if (segOut->NbSegment < 2 || segOut->SegmentDescriptorStride < sizeof(DXGK_SEGMENTDESCRIPTOR4)) {
            return STATUS_BUFFER_TOO_SMALL;
        }

        /* Segment 1 (index 0, bitmask 0x1): 64 MB 40-bit AXI contiguous scanout/DirectFlip carveout */
        {
            DXGK_SEGMENTDESCRIPTOR4 *s1 = (DXGK_SEGMENTDESCRIPTOR4 *)segOut->pSegmentDescriptor;
            RtlZeroMemory(s1, sizeof(*s1));
            s1->Flags.CpuVisible                = 1;
            s1->Flags.PopulatedFromSystemMemory = 1;
            s1->Flags.PreservedDuringStandby    = 1;
            s1->Flags.PreservedDuringHibernate  = 1;
            s1->Flags.DirectFlip                = 1;
            s1->Flags.LocalBudgetGroup          = 1;
            s1->Flags.CacheCoherent             = 0;
            s1->BaseAddress.QuadPart            = 0;
            s1->CpuTranslatedAddress            = ext->LocalVramPhys;
            s1->Size                            = ext->LocalVramBytes;
        }

        /* Segment 2 (index 1, bitmask 0x2): dynamic aperture-upgraded implicit system memory segment */
        {
            SIZE_T seg2Bytes = (ext->SysApertureBytes != 0)
                                   ? ext->SysApertureBytes
                                   : (SIZE_T)VC7_SYS_APERTURE_BYTES;
            DXGK_SEGMENTDESCRIPTOR4 *s2 =
                (DXGK_SEGMENTDESCRIPTOR4 *)(segOut->pSegmentDescriptor + segOut->SegmentDescriptorStride);
            RtlZeroMemory(s2, sizeof(*s2));
            s2->Flags.Aperture            = 1;
            s2->Flags.NonLocalBudgetGroup = 1;
            s2->Flags.CacheCoherent       = 0;
            s2->BaseAddress.QuadPart      = 0;
            s2->Size                      = seg2Bytes;
            s2->CommitLimit               = seg2Bytes;
        }

        segOut->NbSegment                   = 2;
        segOut->PagingBufferSegmentId       = 0;
        segOut->PagingBufferSize            = 8192;
        segOut->PagingBufferPrivateDataSize = 4096;
        Vc7TraceSlot(ext, 6, VC7_TRACE_GREEN);
        return STATUS_SUCCESS;
    }

    case DXGKQAITYPE_UMDRIVERPRIVATE: {
        VC7_UMD_ADAPTER_INFO full;
        SIZE_T copyLen;
        if (pQueryAdapterInfo->pOutputData == NULL ||
            pQueryAdapterInfo->OutputDataSize < VC7_UMD_ADAPTER_INFO_V1_SIZE) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(&full, sizeof(full));
        full.Magic             = VC7_UMD_INFO_MAGIC;
        full.Version           = VC7_UMD_INFO_VERSION;
        full.WddmMode          = ext->FullWddmMode ? 1UL : 0UL;
        full.HvsVersion        = ext->HvsVersion;
        full.V3dHubIdent0      = ext->V3dHubIdent0;
        full.V3dHubIdent1      = ext->V3dHubIdent1;
        full.V3dHubIdent2      = ext->V3dHubIdent2;
        full.V3dHubIdent3      = ext->V3dHubIdent3;
        full.V3dCore0Ident0    = ext->V3dCore0Ident0;
        full.V3dCore0Ident1    = ext->V3dCore0Ident1;
        full.V3dCore0Ident2    = ext->V3dCore0Ident2;
        full.V3dClockHz        = ext->V3dClockHz;
        full.CleReadaheadBytes = V3D_V71_CLE_READAHEAD;
        full.MaxTextureDim     = 4096UL;
        full.LocalVramBytes    = (ULONGLONG)ext->LocalVramBytes;
        full.UserGpuVaLimit    = VC7_USER_GPU_VA_LIMIT;
        full.AbiMinorVersion   = 2UL;
        full.FeatureFlags      = VC7_FEAT_V3D_71_TBDR | VC7_FEAT_V3D_71_CSD |
                                 VC7_FEAT_V3D_71_TFU  | VC7_FEAT_ABI_V2_SEAMS |
                                 VC7_FEAT_HVS6_MPO_NV12_P010 |
                                 (ext->Node1Ready ? VC7_FEAT_HEVC_NODE1 : 0UL);
        full.ActiveNodeCount   = ext->Node1Ready ? 2UL : 1UL;
        full.DcacheLineBytes   = ext->DcacheLineBytes;
        full.HvsLbmBytes       = ext->HvsLbmSize;
        full.HvsUbmBytes       = ext->HvsUbmSize;
        full.OverflowPoolBytes = (ULONG)ext->BinnerOverflowBytes;
#ifndef VC7_DRIVER_BUILD_HEX
#error "VC7_DRIVER_BUILD_HEX must be supplied from vc7km.inf DriverVer by build_vc7_gpu.ps1"
#endif
        full.DriverBuildNumber = VC7_DRIVER_BUILD_HEX;
        full.SysApertureBytes  = (ULONGLONG)((ext->SysApertureBytes != 0)
                                                 ? ext->SysApertureBytes
                                                 : (SIZE_T)VC7_SYS_APERTURE_BYTES);
        copyLen = ((SIZE_T)pQueryAdapterInfo->OutputDataSize < sizeof(full))
                      ? (SIZE_T)pQueryAdapterInfo->OutputDataSize
                      : sizeof(full);
        RtlCopyMemory(pQueryAdapterInfo->pOutputData, &full, copyLen);
        return STATUS_SUCCESS;
    }

    case DXGKQAITYPE_DISPLAY_DRIVERCAPS_EXTENSION: {
        DXGK_DISPLAY_DRIVERCAPS_EXTENSION *dExt =
            (DXGK_DISPLAY_DRIVERCAPS_EXTENSION *)pQueryAdapterInfo->pOutputData;
        if (dExt == NULL || pQueryAdapterInfo->OutputDataSize < sizeof(DXGK_DISPLAY_DRIVERCAPS_EXTENSION)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(dExt, pQueryAdapterInfo->OutputDataSize);
        return STATUS_SUCCESS;
    }

    case DXGKQAITYPE_HISTORYBUFFERPRECISION: {
        UINT *prec = (UINT *)pQueryAdapterInfo->pOutputData;
        if (prec == NULL || pQueryAdapterInfo->OutputDataSize < sizeof(UINT)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        *prec = 64;
        return STATUS_SUCCESS;
    }

    case DXGKQAITYPE_GPUVERSION: {
        DXGK_GPUVERSION *gv = (DXGK_GPUVERSION *)pQueryAdapterInfo->pOutputData;
        if (gv == NULL || pQueryAdapterInfo->OutputDataSize < sizeof(DXGK_GPUVERSION)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(gv, sizeof(*gv));
        RtlCopyMemory(gv->BiosVersion, L"BCM2712-VC7", sizeof(L"BCM2712-VC7"));
        RtlCopyMemory(gv->GpuArchitecture, L"Broadcom V3D 7.1.6", sizeof(L"Broadcom V3D 7.1.6"));
        return STATUS_SUCCESS;
    }

    case DXGKQAITYPE_NODEPERFDATA: {
        DXGK_NODE_PERFDATA *np = (DXGK_NODE_PERFDATA *)pQueryAdapterInfo->pOutputData;
        UINT32 nodeOrd = 0U;
        if (np == NULL || pQueryAdapterInfo->OutputDataSize < sizeof(DXGK_NODE_PERFDATA)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        if (pQueryAdapterInfo->pInputData != NULL &&
            pQueryAdapterInfo->InputDataSize >= sizeof(UINT32)) {
            nodeOrd = *(const UINT32 *)pQueryAdapterInfo->pInputData;
        }
        RtlZeroMemory(np, sizeof(*np));
        if (nodeOrd == VC7_NODE_HEVC) {
            np->Frequency    = (ext->HevcClockHz != 0UL) ? (ULONGLONG)ext->HevcClockHz : 500000000ULL;
            np->MaxFrequency = (ext->HevcMaxClockHz != 0UL) ? (ULONGLONG)ext->HevcMaxClockHz : 500000000ULL;
        } else {
            np->Frequency    = (ext->V3dClockHz != 0UL) ? (ULONGLONG)ext->V3dClockHz : 500000000ULL;
            np->MaxFrequency = (ext->V3dMaxClockHz != 0UL) ? (ULONGLONG)ext->V3dMaxClockHz : 960000000ULL;
        }
        return STATUS_SUCCESS;
    }

    case DXGKQAITYPE_ADAPTERPERFDATA: {
        DXGK_ADAPTER_PERFDATA *ap = (DXGK_ADAPTER_PERFDATA *)pQueryAdapterInfo->pOutputData;
        if (ap == NULL || pQueryAdapterInfo->OutputDataSize < sizeof(DXGK_ADAPTER_PERFDATA)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(ap, sizeof(*ap));
        ap->MemoryFrequency    = 4267000000ULL;
        ap->MaxMemoryFrequency = 4267000000ULL;
        ap->MemoryBandwidth    = 17000000000ULL;
        return STATUS_SUCCESS;
    }

    case DXGKQAITYPE_ADAPTERPERFDATA_CAPS: {
        DXGK_ADAPTER_PERFDATACAPS *ac = (DXGK_ADAPTER_PERFDATACAPS *)pQueryAdapterInfo->pOutputData;
        if (ac == NULL || pQueryAdapterInfo->OutputDataSize < sizeof(DXGK_ADAPTER_PERFDATACAPS)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(ac, sizeof(*ac));
        ac->MaxMemoryBandwidth = 17000000000ULL;
        return STATUS_SUCCESS;
    }

    case DXGKQAITYPE_DEVICE_TYPE_CAPS: {
        DXGK_DEVICE_TYPE_CAPS *dt = (DXGK_DEVICE_TYPE_CAPS *)pQueryAdapterInfo->pOutputData;
        if (dt == NULL || pQueryAdapterInfo->OutputDataSize < sizeof(DXGK_DEVICE_TYPE_CAPS)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(dt, sizeof(*dt));
        return STATUS_SUCCESS;
    }

    default:
        return STATUS_NOT_SUPPORTED;
    }
}

/* =========================================================================
 * Node Metadata, Process, Device, Context & Root Page Table DDIs
 * ========================================================================= */

_Use_decl_annotations_
static NTSTATUS
Vc7GetNodeMetadata(
    IN_CONST_HANDLE hAdapter,
    UINT NodeOrdinal,
    OUT_PDXGKARG_GETNODEMETADATA pGetNodeMetadata
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)hAdapter;
    if (ext != NULL) {
        ext->LastDdiId = 0x101UL;
    }
    Vc7TraceSlot(ext, 24, VC7_TRACE_YELLOW);
    if (pGetNodeMetadata == NULL || NodeOrdinal >= 2U) {
        Vc7TraceSlot(ext, 24, VC7_TRACE_RED);
        return STATUS_INVALID_PARAMETER;
    }
    RtlZeroMemory(pGetNodeMetadata, sizeof(*pGetNodeMetadata));
    if (NodeOrdinal == VC7_NODE_HEVC) {
        pGetNodeMetadata->EngineType      = DXGK_ENGINE_TYPE_VIDEO_DECODE;
        pGetNodeMetadata->GpuMmuSupported = TRUE;
        pGetNodeMetadata->IoMmuSupported  = FALSE;
        pGetNodeMetadata->Flags.ContextSchedulingSupported = 0; /* HwSchMode = 0 */
        RtlCopyMemory(
            pGetNodeMetadata->FriendlyName,
            L"VideoCore VII HEVC",
            sizeof(L"VideoCore VII HEVC")
        );
    } else {
        pGetNodeMetadata->EngineType      = DXGK_ENGINE_TYPE_3D;
        pGetNodeMetadata->GpuMmuSupported = TRUE;
        pGetNodeMetadata->IoMmuSupported  = FALSE;
        pGetNodeMetadata->Flags.ContextSchedulingSupported = 0; /* HwSchMode = 0 */
        RtlCopyMemory(
            pGetNodeMetadata->FriendlyName,
            L"V3D 7.1.6 3D/Compute/TFU",
            sizeof(L"V3D 7.1.6 3D/Compute/TFU")
        );
    }
    Vc7TraceSlot(ext, 24, VC7_TRACE_GREEN);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7CreateProcess(
    IN_CONST_HANDLE hAdapter,
    INOUT_PDXGKARG_CREATEPROCESS pArgs
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)hAdapter;
    PVC7_PROCESS_CTX proc;

    if (ext == NULL || pArgs == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    ext->LastDdiId = 0x105UL;
    Vc7TraceSlot(ext, 7, VC7_TRACE_YELLOW);
    proc = (PVC7_PROCESS_CTX)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(VC7_PROCESS_CTX), VC7_POOL_TAG);
    if (proc == NULL) {
        Vc7TraceSlot(ext, 7, VC7_TRACE_RED);
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    proc->DxgkProcessHandle = pArgs->hDxgkProcess;
    proc->ProcessId         = PsGetCurrentProcessId();
    proc->ProcessSeq        = (ULONGLONG)InterlockedIncrement64(&ext->NextProcessSeq);
    proc->IsSystemProcess   = pArgs->Flags.SystemProcess ? TRUE : FALSE;
    InitializeListHead(&proc->PtPageList);
    {
        KIRQL oldIrql;
        KeAcquireSpinLock(&ext->MmuLock, &oldIrql);
        InsertTailList(&ext->ProcessList, &proc->ListEntry);
        KeReleaseSpinLock(&ext->MmuLock, oldIrql);
    }
    pArgs->hKmdProcess      = proc;
    (VOID)InterlockedIncrement(&ext->ActiveProcessCount);
    Vc7TraceSlot(ext, 7, VC7_TRACE_GREEN);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7DestroyProcess(
    IN_CONST_HANDLE hAdapter,
    IN_CONST_HANDLE hKmdProcess
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)hAdapter;
    PVC7_PROCESS_CTX proc = (PVC7_PROCESS_CTX)hKmdProcess;

    if (proc != NULL) {
        if (ext != NULL) {
            KIRQL oldIrql;
            KeAcquireSpinLock(&ext->MmuLock, &oldIrql);
            RemoveEntryList(&proc->ListEntry);
            if (proc->RootPdPhys != 0 && ext->ActiveRootPdPhys == proc->RootPdPhys) {
                ext->ActiveRootPdPhys = 0;
            }
            KeReleaseSpinLock(&ext->MmuLock, oldIrql);
            if (proc->RootPdPhys != 0) {
                KIRQL sIrql;
                KeAcquireSpinLock(&ext->MpoSlotLock, &sIrql);
                for (ULONG mi = 0UL; mi < VC7_MPO_MASTER_SLOTS; mi++) {
                    VC7_MASTER_MPO_SLOT *ms = &ext->MpoMasterSlots[mi];
                    if (ms->OwnerPdPhys == proc->RootPdPhys) {
                        ms->OwnerPdPhys = 0ULL;
                        ms->OwnerGpuVa  = 0ULL;
                    }
                    if (ms->ReaderPdPhys == proc->RootPdPhys) {
                        ms->ReaderPdPhys = 0ULL;
                        ms->ReaderGpuVa  = 0ULL;
                    }
                }
                KeReleaseSpinLock(&ext->MpoSlotLock, sIrql);
            }
            Vc7MmuCleanupProcess(ext, proc);
            (VOID)InterlockedIncrement(&ext->MmuUnmapGen);
            (VOID)InterlockedIncrement(&ext->MmuGlobalGen);

            /* Scrub raw PVC7_PROCESS_CTX references from HevcAllocList & Node 0/1 rings
             * before freeing proc so shared allocations or queued slots never UAF or ABA-match. */
            if (ext->FullWddmMode && ext->HevcAllocList.Flink != NULL) {
                KIRQL hIrql;
                PLIST_ENTRY entry;
                KeAcquireSpinLock(&ext->HevcAllocLock, &hIrql);
                for (entry = ext->HevcAllocList.Flink;
                     entry != NULL && entry != &ext->HevcAllocList;
                     entry = entry->Flink) {
                    PVC7_ALLOCATION a = CONTAINING_RECORD(entry, VC7_ALLOCATION, HevcAllocLink);
                    if (a->OwnerProcess == proc) {
                        a->OwnerProcess    = NULL;
                        a->OwnerProcessId  = NULL;
                        a->OwnerProcessSeq = ~0ULL;
                    }
                    for (ULONG r = 0UL; r < RTL_NUMBER_OF(a->SharedReaderRefs); r++) {
                        if (a->SharedReaderRefs[r] > 0UL && a->SharedReaders[r] == proc) {
                            a->SharedReaders[r]    = NULL;
                            a->SharedReaderPids[r] = NULL;
                            a->SharedReaderSeqs[r] = 0ULL;
                            a->SharedReaderRefs[r] = 0UL;
                        }
                    }
                }
                KeReleaseSpinLock(&ext->HevcAllocLock, hIrql);
            }
            if (ext->FullWddmMode && ext->Node0Ring != NULL) {
                KIRQL n0Irql;
                KeAcquireSpinLock(&ext->Node0Lock, &n0Irql);
                for (ULONG s = 0UL; s < VC7_NODE0_RING_SIZE; s++) {
                    if (ext->Node0Ring[s].OwnerProcess == proc) {
                        ext->Node0Ring[s].OwnerProcess   = NULL;
                        ext->Node0Ring[s].OwnerProcessId = NULL;
                    }
                }
                KeReleaseSpinLock(&ext->Node0Lock, n0Irql);
            }
            if (ext->FullWddmMode && ext->Node1Ring != NULL) {
                KIRQL n1Irql;
                KeAcquireSpinLock(&ext->Node1Lock, &n1Irql);
                for (ULONG s = 0UL; s < VC7_NODE1_RING_SIZE; s++) {
                    if (ext->Node1Ring[s].OwnerProcess == proc) {
                        ext->Node1Ring[s].OwnerProcess   = NULL;
                        ext->Node1Ring[s].OwnerProcessId = NULL;
                    }
                }
                KeReleaseSpinLock(&ext->Node1Lock, n1Irql);
            }
        }
        ExFreePoolWithTag(proc, VC7_POOL_TAG);
        if (ext != NULL) {
            (VOID)InterlockedDecrement(&ext->ActiveProcessCount);
        }
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static SIZE_T
Vc7GetRootPageTableSize(
    IN_CONST_HANDLE hAdapter,
    INOUT_PDXGKARG_GETROOTPAGETABLESIZE pArgs
)
{
    UNREFERENCED_PARAMETER(hAdapter);
    if (pArgs != NULL) {
        /* Always allocate the full 512-entry (4 KB) Root PD upfront so VidMm never resizes Root PDs */
        pArgs->NumberOfPte = VC7_L1_PDE_COUNT;
    }
    return 4096;
}

_Use_decl_annotations_
static VOID
Vc7SetRootPageTable(
    IN_CONST_HANDLE hAdapter,
    IN_CONST_PDXGKARG_SETROOTPAGETABLE pSetPageTable
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)hAdapter;
    PVC7_GPU_CONTEXT ctx;
    ULONGLONG rawAligned;
    ULONGLONG resolvedPhys = 0ULL;
    BOOLEAN fastSame = FALSE;
    BOOLEAN multiPd = FALSE;
    KIRQL oldIrql;

    if (ext == NULL || pSetPageTable == NULL || pSetPageTable->hContext == NULL) {
        return;
    }

    ext->LastDdiId = 0x107UL;
    Vc7TraceSlot(ext, 8, VC7_TRACE_YELLOW);
    ctx        = (PVC7_GPU_CONTEXT)pSetPageTable->hContext;
    rawAligned = pSetPageTable->Address.SegmentOffset & ~0xFFFULL;

    KeAcquireSpinLock(&ext->MmuLock, &oldIrql);
    if (rawAligned != 0ULL &&
        ctx->RootPdRawAddr == rawAligned &&
        ctx->RootPdPhys != 0ULL &&
        ctx->RootPdNumEntries == pSetPageTable->NumEntries) {
        fastSame = TRUE;
    } else if (rawAligned >= 0xFFFF000000000000ULL &&
               ctx->Device != NULL &&
               ctx->Device->Process != NULL &&
               ctx->Device->Process->RootPdCpuVa == (PVOID)(ULONG_PTR)rawAligned &&
               ctx->Device->Process->RootPdPhys != 0ULL) {
        resolvedPhys = ctx->Device->Process->RootPdPhys;
    }
    KeReleaseSpinLock(&ext->MmuLock, oldIrql);

    if (fastSame) {
        Vc7TraceSlot(ext, 8, VC7_TRACE_GREEN);
        return;
    }

    if (resolvedPhys == 0ULL) {
        HANDLE hOwner = (ctx->Process != NULL)
                            ? (HANDLE)ctx->Process
                            : ((ctx->Device != NULL) ? (HANDLE)ctx->Device->Process : NULL);
        resolvedPhys = Vc7MmuNormalizePtAddr(ext, pSetPageTable->Address.SegmentOffset, 1, hOwner);
    }

    KeAcquireSpinLock(&ext->MmuLock, &oldIrql);
    ctx->RootPdPhys       = resolvedPhys;
    ctx->RootPdRawAddr    = rawAligned;
    ctx->RootPdNumEntries = pSetPageTable->NumEntries;
    if (resolvedPhys != 0ULL && ctx->Device != NULL && ctx->Device->Process != NULL) {
        if (ctx->Device->Process->RootPdPhys != 0ULL &&
            ctx->Device->Process->RootPdPhys != resolvedPhys) {
            ctx->Device->Process->MultiRootPd = TRUE;
            multiPd                           = TRUE;
        }
        ctx->Device->Process->RootPdPhys = resolvedPhys;
    }
    if (ctx->IsSystemContext && resolvedPhys != 0ULL) {
        ext->PagingRootPdPhys = resolvedPhys;
    }
    KeReleaseSpinLock(&ext->MmuLock, oldIrql);

    if (multiPd) {
        (VOID)InterlockedIncrement(&ext->MmuUnscopedGen);
    }
    if (ctx->Device != NULL && ctx->Device->Process != NULL) {
        (VOID)InterlockedIncrement(&ctx->Device->Process->Generation);
    } else {
        (VOID)InterlockedIncrement(&ext->MmuUnmapGen);
    }
    Vc7MmuFlushTlb(ext, resolvedPhys);
    Vc7TraceSlot(ext, 8, VC7_TRACE_GREEN);
}

_Use_decl_annotations_
static NTSTATUS
Vc7CreateDevice(
    IN_CONST_HANDLE hAdapter,
    INOUT_PDXGKARG_CREATEDEVICE pCreateDevice
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)hAdapter;
    PVC7_DEVICE_CTX dev;

    if (ext == NULL || pCreateDevice == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    dev = (PVC7_DEVICE_CTX)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(VC7_DEVICE_CTX), VC7_POOL_TAG);
    if (dev == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    dev->Ext              = ext;
    dev->Process          = (PVC7_PROCESS_CTX)pCreateDevice->hKmdProcess;
    dev->DxgkDeviceHandle = pCreateDevice->hDevice;
    dev->IsSystemDevice   = pCreateDevice->Flags.SystemDevice ? TRUE : FALSE;
    dev->IsGdiDevice      = pCreateDevice->Flags.GdiDevice ? TRUE : FALSE;
    if (!dev->IsSystemDevice && dev->Process != NULL && !dev->Process->IsSystemProcess) {
        dev->Process->ProcessId = PsGetCurrentProcessId();
    }
    pCreateDevice->hDevice = dev;
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7DestroyDevice(
    IN_CONST_HANDLE hDevice
)
{
    PVC7_DEVICE_CTX dev = (PVC7_DEVICE_CTX)hDevice;
    if (dev != NULL) {
        ExFreePoolWithTag(dev, VC7_POOL_TAG);
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7CreateContext(
    IN_CONST_HANDLE hDevice,
    INOUT_PDXGKARG_CREATECONTEXT pCreateContext
)
{
    PVC7_DEVICE_CTX dev = (PVC7_DEVICE_CTX)hDevice;
    PVC7_GPU_CONTEXT ctx;

    if (dev == NULL || pCreateContext == NULL || pCreateContext->NodeOrdinal >= 2U) {
        return STATUS_INVALID_PARAMETER;
    }

    if (pCreateContext->NodeOrdinal == VC7_NODE_HEVC) {
        NTSTATUS hevcSt;
        if (dev->Ext == NULL || !dev->Ext->Node1Ready) {
            return STATUS_DEVICE_NOT_READY;
        }
        hevcSt = Vc7Node1OnContextCreate(dev->Ext);
        if (!NT_SUCCESS(hevcSt)) {
            return hevcSt;
        }
    }

    ctx = (PVC7_GPU_CONTEXT)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(VC7_GPU_CONTEXT), VC7_POOL_TAG);
    if (ctx == NULL) {
        if (pCreateContext->NodeOrdinal == VC7_NODE_HEVC && dev->Ext != NULL) {
            Vc7Node1OnContextDestroy(dev->Ext);
        }
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    ctx->Device              = dev;
    ctx->Process             = dev->Process;
    ctx->RootPdPhys          = (dev->Process != NULL) ? dev->Process->RootPdPhys : 0ULL;
    ctx->DxgkContextHandle   = pCreateContext->hContext;
    ctx->NodeOrdinal         = pCreateContext->NodeOrdinal;
    ctx->EngineAffinity      = pCreateContext->EngineAffinity;
    ctx->IsSystemContext     = pCreateContext->Flags.SystemContext ? TRUE : FALSE;
    ctx->IsGdiContext        = pCreateContext->Flags.GdiContext ? TRUE : FALSE;
    ctx->IsVirtualAddressing = pCreateContext->Flags.VirtualAddressing ? TRUE : FALSE;
    ctx->DigestBusy          = 0L;

    if (pCreateContext->NodeOrdinal == VC7_NODE_HEVC) {
        SIZE_T picScratchBytes = sizeof(VC7_HEVC_PIC_DESC) +
                                 ((SIZE_T)(VC7_HEVC_MAX_SLICES - 1UL) * sizeof(VC7_HEVC_SLICE_DESC));
        ctx->HevcValidatePicScratch = ExAllocatePool2(POOL_FLAG_NON_PAGED, picScratchBytes, VC7_POOL_TAG);
        if (ctx->HevcValidatePicScratch != NULL) {
            ctx->HevcValidatePicScratchBytes = picScratchBytes;
        }
    }

    RtlZeroMemory(&pCreateContext->ContextInfo, sizeof(pCreateContext->ContextInfo));
    pCreateContext->ContextInfo.DmaBufferSize            = 8192;
    pCreateContext->ContextInfo.DmaBufferSegmentSet      = 0x2; /* Segment 2: 1 GB GpuMmu VIDMM_SYSMEM_SEGMENT */
    pCreateContext->ContextInfo.DmaBufferPrivateDataSize = sizeof(VC7_DMA_PRIV);
    pCreateContext->ContextInfo.AllocationListSize       = 64;
    pCreateContext->ContextInfo.PatchLocationListSize    = 0;
    pCreateContext->ContextInfo.Caps.NoPatchingRequired  = 1;
    pCreateContext->hContext                             = ctx;
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7DestroyContext(
    IN_CONST_HANDLE hContext
)
{
    PVC7_GPU_CONTEXT ctx = (PVC7_GPU_CONTEXT)hContext;
    if (ctx != NULL) {
        if (ctx->Device != NULL && ctx->Device->Ext != NULL) {
            PVC7_DEVICE_EXTENSION ext = ctx->Device->Ext;
            if (ctx->NodeOrdinal == VC7_NODE_HEVC) {
                Vc7Node1OnContextDestroy(ext);
            }
            (VOID)InterlockedCompareExchangePointer(&ext->LastValidCtx, NULL, ctx);
            for (ULONG i = 0UL; i < VC7_RECENT_CTX_SLOTS; i++) {
                if (InterlockedCompareExchangePointer(&ext->RecentCtx[i], NULL, ctx) == ctx) {
                    (VOID)InterlockedExchangePointer(&ext->RecentDigestPtr[i], NULL);
                }
            }
        }
        for (ULONG s = 0UL; s < VC7_VALID_DIGEST_SLOTS; s++) {
            if (ctx->ValidDigests[s].HeapPkts != NULL) {
                ExFreePoolWithTag(ctx->ValidDigests[s].HeapPkts, VC7_POOL_TAG);
                ctx->ValidDigests[s].HeapPkts = NULL;
            }
        }
        if (ctx->HevcValidatePicScratch != NULL) {
            ExFreePoolWithTag(ctx->HevcValidatePicScratch, VC7_POOL_TAG);
            ctx->HevcValidatePicScratch      = NULL;
            ctx->HevcValidatePicScratchBytes = 0;
        }
        ExFreePoolWithTag(ctx, VC7_POOL_TAG);
    }
    return STATUS_SUCCESS;
}

/* =========================================================================
 * Allocation & StandardAllocation DDIs (3-Tier _CCA=0 Policy)
 * ========================================================================= */

_Use_decl_annotations_
static NTSTATUS
Vc7GetStandardAllocationDriverData(
    IN_CONST_HANDLE hAdapter,
    INOUT_PDXGKARG_GETSTANDARDALLOCATIONDRIVERDATA pArgs
)
{
    PVC7_ALLOC_PRIV priv;
    UNREFERENCED_PARAMETER(hAdapter);

    if (pArgs == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    pArgs->AllocationPrivateDriverDataSize = sizeof(VC7_ALLOC_PRIV);
    pArgs->ResourcePrivateDriverDataSize   = 0;

    if (pArgs->pAllocationPrivateDriverData == NULL) {
        return STATUS_SUCCESS;
    }

    priv = (PVC7_ALLOC_PRIV)pArgs->pAllocationPrivateDriverData;
    RtlZeroMemory(priv, sizeof(*priv));
    priv->Magic      = VC7_ALLOC_PRIV_MAGIC;
    priv->Version    = VC7_ALLOC_PRIV_VERSION;
    priv->Flags      = VC7_ALLOC_FLAG_STANDARD_ALLOC;
    priv->Layout     = Vc7LayoutLinear;
    priv->MipLevels  = 1;
    priv->ArraySize  = 1;
    priv->TilingMode = VC7_TILING_RASTER;

    switch (pArgs->StandardAllocationType) {
    case D3DKMDT_STANDARDALLOCATION_SHAREDPRIMARYSURFACE: {
        const D3DKMDT_SHAREDPRIMARYSURFACEDATA *d = pArgs->pCreateSharedPrimarySurfaceData;
        if (d == NULL || d->Width == 0 || d->Height == 0 || d->Width > VC7_MAX_WIDTH || d->Height > VC7_MAX_HEIGHT) {
            return STATUS_INVALID_PARAMETER;
        }
        priv->Flags        |= VC7_ALLOC_FLAG_PRIMARY;
        priv->Tier          = Vc7TierWriteCombined;
        priv->Width         = d->Width;
        priv->Height        = d->Height;
        priv->PitchBytes    = d->Width * 4UL;
        priv->SizeBytes     = ((ULONGLONG)priv->PitchBytes * d->Height + 4095ULL) & ~4095ULL;
        priv->Format        = d->Format;
        priv->VidPnSourceId = d->VidPnSourceId;
        return STATUS_SUCCESS;
    }

    case D3DKMDT_STANDARDALLOCATION_SHADOWSURFACE: {
        D3DKMDT_SHADOWSURFACEDATA *d = pArgs->pCreateShadowSurfaceData;
        if (d == NULL || d->Width == 0 || d->Height == 0 || d->Width > 16384UL || d->Height > 16384UL) {
            return STATUS_INVALID_PARAMETER;
        }
        d->Pitch          = (d->Width * 4UL + 63UL) & ~63UL;
        priv->Flags      |= VC7_ALLOC_FLAG_SHADOW;
        priv->Tier        = Vc7TierWriteCombined;
        priv->Width       = d->Width;
        priv->Height      = d->Height;
        priv->PitchBytes  = d->Pitch;
        priv->SizeBytes   = ((ULONGLONG)d->Pitch * d->Height + 4095ULL) & ~4095ULL;
        priv->Format      = d->Format;
        return STATUS_SUCCESS;
    }

    case D3DKMDT_STANDARDALLOCATION_STAGINGSURFACE: {
        D3DKMDT_STAGINGSURFACEDATA *d = pArgs->pCreateStagingSurfaceData;
        if (d == NULL || d->Width == 0 || d->Height == 0 || d->Width > 16384UL || d->Height > 16384UL) {
            return STATUS_INVALID_PARAMETER;
        }
        d->Pitch          = (d->Width * 4UL + 63UL) & ~63UL;
        priv->Flags      |= VC7_ALLOC_FLAG_STAGING | VC7_ALLOC_FLAG_CPU_READBACK;
        priv->Tier        = Vc7TierCachedReadback;
        priv->Width       = d->Width;
        priv->Height      = d->Height;
        priv->PitchBytes  = d->Pitch;
        priv->SizeBytes   = ((ULONGLONG)d->Pitch * d->Height + 4095ULL) & ~4095ULL;
        priv->Format      = D3DDDIFMT_A8R8G8B8;
        return STATUS_SUCCESS;
    }

    case D3DKMDT_STANDARDALLOCATION_GDISURFACE: {
        D3DKMDT_GDISURFACEDATA *d = pArgs->pCreateGdiSurfaceData;
        if (d == NULL || d->Width == 0 || d->Height == 0 || d->Width > 16384UL || d->Height > 16384UL) {
            return STATUS_INVALID_PARAMETER;
        }
        d->Pitch          = (d->Width * 4UL + 63UL) & ~63UL;
        priv->Flags      |= VC7_ALLOC_FLAG_GDI_SURFACE;
        priv->Tier        = (d->Type == D3DKMDT_GDISURFACE_STAGING_CPUVISIBLE ||
                             d->Type == D3DKMDT_GDISURFACE_TEXTURE_CPUVISIBLE)
                                ? Vc7TierCachedReadback
                                : Vc7TierWriteCombined;
        priv->Width       = d->Width;
        priv->Height      = d->Height;
        priv->PitchBytes  = d->Pitch;
        priv->SizeBytes   = ((ULONGLONG)d->Pitch * d->Height + 4095ULL) & ~4095ULL;
        priv->Format      = D3DDDIFMT_A8R8G8B8;
        return STATUS_SUCCESS;
    }

    default:
        return STATUS_NOT_SUPPORTED;
    }
}

static VOID
Vc7MpoMasterSlotAssign(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _Inout_ PVC7_ALLOCATION Alloc,
    _Inout_ PVC7_ALLOC_PRIV Priv
)
{
    KIRQL oldIrql;
    if (Ext == NULL || Alloc == NULL || Priv == NULL) {
        return;
    }
    KeAcquireSpinLock(&Ext->MpoSlotLock, &oldIrql);
    for (ULONG step = 0UL; step < VC7_MPO_MASTER_SLOTS; step++) {
        ULONG idx = (Ext->MpoSlotCursor + step) % VC7_MPO_MASTER_SLOTS;
        VC7_MASTER_MPO_SLOT *ms = &Ext->MpoMasterSlots[idx];
        LONG curGen = InterlockedCompareExchange(&ms->Gen, 0L, 0L);
        if ((curGen & 1L) == 0L) {
            LONG newGen = curGen + 1L;
            if (newGen <= 0L) {
                newGen = 1L;
            }
            (VOID)InterlockedExchange(&ms->IsResidentInSeg1, 0L);
            (VOID)InterlockedExchange64(&ms->SegmentOffset, 0LL);
            ms->CookieHi     = (Priv->PadV1 != 0UL) ? Priv->Reserved : 0UL;
            ms->CookieLo     = Priv->PadV1;
            ms->OwnerPdPhys  = 0ULL;
            ms->OwnerGpuVa   = 0ULL;
            ms->ReaderPdPhys = 0ULL;
            ms->ReaderGpuVa  = 0ULL;
            (VOID)InterlockedExchange(&ms->Gen, newGen);
            Ext->MpoSlotCursor = (idx + 1UL) % VC7_MPO_MASTER_SLOTS;
            Alloc->MpoSlotIdx  = idx + 1UL;
            Alloc->MpoSlotGen  = (ULONG)newGen;
            if (Priv->PadV1 == 0UL) {
                Priv->Reserved = Alloc->MpoSlotIdx;
                Priv->PadV1    = Alloc->MpoSlotGen;
            }
            break;
        }
    }
    KeReleaseSpinLock(&Ext->MpoSlotLock, oldIrql);
}

static VOID
Vc7MpoMasterSlotRelease(
    _Inout_opt_ PVC7_DEVICE_EXTENSION Ext,
    _Inout_opt_ PVC7_ALLOCATION Alloc
)
{
    KIRQL oldIrql;
    if (Ext == NULL || Alloc == NULL ||
        Alloc->MpoSlotIdx < 1UL || Alloc->MpoSlotIdx > VC7_MPO_MASTER_SLOTS) {
        return;
    }
    KeAcquireSpinLock(&Ext->MpoSlotLock, &oldIrql);
    {
        VC7_MASTER_MPO_SLOT *ms = &Ext->MpoMasterSlots[Alloc->MpoSlotIdx - 1UL];
        LONG curGen = InterlockedCompareExchange(&ms->Gen, 0L, 0L);
        if ((ULONG)curGen == Alloc->MpoSlotGen && (curGen & 1L) != 0L) {
            (VOID)InterlockedExchange(&ms->IsResidentInSeg1, 0L);
            (VOID)InterlockedExchange64(&ms->SegmentOffset, 0LL);
            ms->CookieHi     = 0UL;
            ms->CookieLo     = 0UL;
            ms->OwnerPdPhys  = 0ULL;
            ms->OwnerGpuVa   = 0ULL;
            ms->ReaderPdPhys = 0ULL;
            ms->ReaderGpuVa  = 0ULL;
            (VOID)InterlockedExchange(&ms->Gen, curGen + 1L);
        }
    }
    Alloc->MpoSlotIdx = 0UL;
    Alloc->MpoSlotGen = 0UL;
    KeReleaseSpinLock(&Ext->MpoSlotLock, oldIrql);
}

static BOOLEAN
Vc7MpoMasterSlotLookupByCookie(
    _In_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONG CookieHi,
    _In_ ULONG CookieLo,
    _Out_ PULONG OutSlotIdx,
    _Out_ PULONG OutSlotGen
)
{
    KIRQL oldIrql;
    BOOLEAN found = FALSE;
    *OutSlotIdx = 0UL;
    *OutSlotGen = 0UL;
    if (Ext == NULL || CookieLo == 0UL) {
        return FALSE;
    }
    KeAcquireSpinLock(&Ext->MpoSlotLock, &oldIrql);
    for (ULONG idx = 0UL; idx < VC7_MPO_MASTER_SLOTS; idx++) {
        const VC7_MASTER_MPO_SLOT *ms = &Ext->MpoMasterSlots[idx];
        LONG curGen = InterlockedCompareExchange((volatile LONG *)&ms->Gen, 0L, 0L);
        if ((curGen & 1L) != 0L && ms->CookieLo == CookieLo && ms->CookieHi == CookieHi) {
            *OutSlotIdx = idx + 1UL;
            *OutSlotGen = (ULONG)curGen;
            found = TRUE;
            break;
        }
    }
    KeReleaseSpinLock(&Ext->MpoSlotLock, oldIrql);
    return found;
}

_Use_decl_annotations_
VOID
Vc7MpoMasterSlotBindGpuVa(
    PVC7_DEVICE_EXTENSION Ext,
    ULONG CookieHi,
    ULONG CookieLo,
    ULONGLONG RootPdPhys,
    ULONGLONG GpuVa,
    BOOLEAN IsReader,
    BOOLEAN InSeg1,
    ULONGLONG SegOff
)
{
    KIRQL oldIrql;
    if (Ext == NULL || CookieLo == 0UL || RootPdPhys == 0ULL || GpuVa == 0ULL) {
        return;
    }
    KeAcquireSpinLock(&Ext->MpoSlotLock, &oldIrql);
    for (ULONG idx = 0UL; idx < VC7_MPO_MASTER_SLOTS; idx++) {
        VC7_MASTER_MPO_SLOT *ms = &Ext->MpoMasterSlots[idx];
        LONG curGen = InterlockedCompareExchange(&ms->Gen, 0L, 0L);
        if ((curGen & 1L) != 0L && ms->CookieLo == CookieLo && ms->CookieHi == CookieHi) {
            if (IsReader) {
                ms->ReaderPdPhys = RootPdPhys;
                ms->ReaderGpuVa  = GpuVa;
            } else {
                ms->OwnerPdPhys = RootPdPhys;
                ms->OwnerGpuVa  = GpuVa;
            }
            (VOID)InterlockedExchange64(&ms->SegmentOffset, InSeg1 ? (LONGLONG)SegOff : 0LL);
            (VOID)InterlockedExchange(&ms->IsResidentInSeg1, InSeg1 ? 1L : 0L);
            break;
        }
    }
    KeReleaseSpinLock(&Ext->MpoSlotLock, oldIrql);
}

static VOID
Vc7ResolveAllocSeg1Residency(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ const VC7_ALLOCATION *Alloc,
    _Out_ PBOOLEAN OutInSeg1,
    _Out_ PULONGLONG OutSegOff
)
{
    *OutInSeg1 = FALSE;
    *OutSegOff = 0ULL;
    if (Ext == NULL || Alloc == NULL || Alloc->Magic != VC7_ALLOC_PRIV_MAGIC) {
        return;
    }
    if (Alloc->IsResidentInSeg1) {
        *OutInSeg1 = TRUE;
        *OutSegOff = Alloc->SegmentOffset;
        return;
    }
    if (Alloc->MpoSlotIdx >= 1UL && Alloc->MpoSlotIdx <= VC7_MPO_MASTER_SLOTS) {
        VC7_MASTER_MPO_SLOT *ms = &((PVC7_DEVICE_EXTENSION)Ext)->MpoMasterSlots[Alloc->MpoSlotIdx - 1UL];
        if (KeGetCurrentIrql() == PASSIVE_LEVEL &&
            InterlockedCompareExchange((volatile LONG *)&Ext->InDxgkDpc, 0L, 0L) == 0L &&
            Ext->LocalVramPhys.QuadPart != 0LL &&
            Ext->LocalVramBytes >= 4096U) {
            KIRQL sIrql;
            ULONGLONG pd0 = 0ULL, va0 = 0ULL, pd1 = 0ULL, va1 = 0ULL;
            BOOLEAN slotMatch = FALSE;
            KeAcquireSpinLock(&((PVC7_DEVICE_EXTENSION)Ext)->MpoSlotLock, &sIrql);
            {
                LONG curGen = InterlockedCompareExchange(&ms->Gen, 0L, 0L);
                if ((ULONG)curGen == Alloc->MpoSlotGen && (curGen & 1L) != 0L) {
                    slotMatch = TRUE;
                    pd0       = ms->OwnerPdPhys;
                    va0       = ms->OwnerGpuVa;
                    pd1       = ms->ReaderPdPhys;
                    va1       = ms->ReaderGpuVa;
                }
            }
            KeReleaseSpinLock(&((PVC7_DEVICE_EXTENSION)Ext)->MpoSlotLock, sIrql);
            if (!slotMatch) {
                return;
            }
            if ((pd0 != 0ULL && va0 != 0ULL) || (pd1 != 0ULL && va1 != 0ULL)) {
                ULONGLONG usePd   = 0ULL, useVa = 0ULL;
                ULONGLONG phys0   = 0ULL;
                BOOLEAN   wr0     = FALSE;
                ULONGLONG vramBase = (ULONGLONG)Ext->LocalVramPhys.QuadPart;
                ULONGLONG vramEnd  = vramBase + (ULONGLONG)Ext->LocalVramBytes;
                ULONGLONG szBytes  = (Alloc->SizeBytes >= 4096U)
                                         ? ((ULONGLONG)Alloc->SizeBytes & ~0xFFFULL)
                                         : 4096ULL;
                if (pd0 != 0ULL && va0 != 0ULL &&
                    Vc7MmuLookupGpuVa((PVC7_DEVICE_EXTENSION)Ext, pd0, va0, &phys0, &wr0)) {
                    usePd = pd0;
                    useVa = va0;
                } else if (pd1 != 0ULL && va1 != 0ULL &&
                           Vc7MmuLookupGpuVa((PVC7_DEVICE_EXTENSION)Ext, pd1, va1, &phys0, &wr0)) {
                    usePd = pd1;
                    useVa = va1;
                }
                if (usePd != 0ULL &&
                    phys0 >= vramBase &&
                    szBytes <= (vramEnd - phys0)) {
                    ULONGLONG lastOff  = szBytes - 4096ULL;
                    ULONGLONG physLast = phys0;
                    BOOLEAN   wrLast   = FALSE;
                    BOOLEAN   contigOk = TRUE;
                    if (lastOff > 0ULL) {
                        contigOk = Vc7MmuLookupGpuVa(
                                       (PVC7_DEVICE_EXTENSION)Ext,
                                       usePd,
                                       useVa + lastOff,
                                       &physLast,
                                       &wrLast) &&
                                   (physLast == (phys0 + lastOff));
                    }
                    if (contigOk) {
                        ULONGLONG segOff = phys0 - vramBase;
                        if ((ULONG)InterlockedCompareExchange(&ms->Gen, 0L, 0L) == Alloc->MpoSlotGen) {
                            (VOID)InterlockedExchange64(&ms->SegmentOffset, (LONGLONG)segOff);
                            (VOID)InterlockedExchange(&ms->IsResidentInSeg1, 1L);
                        }
                        *OutInSeg1 = TRUE;
                        *OutSegOff = segOff;
                        return;
                    }
                }
                if ((ULONG)InterlockedCompareExchange(&ms->Gen, 0L, 0L) == Alloc->MpoSlotGen) {
                    (VOID)InterlockedExchange(&ms->IsResidentInSeg1, 0L);
                }
                return;
            }
        }
        for (ULONG retry = 0UL; retry < 3UL; retry++) {
            LONG g1 = InterlockedCompareExchange((volatile LONG *)&ms->Gen, 0L, 0L);
            if ((ULONG)g1 != Alloc->MpoSlotGen || (g1 & 1L) == 0L) {
                return;
            }
            {
                LONG resFlag = InterlockedCompareExchange((volatile LONG *)&ms->IsResidentInSeg1, 0L, 0L);
                LONGLONG off = InterlockedCompareExchange64((volatile LONGLONG *)&ms->SegmentOffset, 0LL, 0LL);
                LONG g2      = InterlockedCompareExchange((volatile LONG *)&ms->Gen, 0L, 0L);
                if (g1 == g2) {
                    if (resFlag != 0L) {
                        *OutInSeg1 = TRUE;
                        *OutSegOff = (ULONGLONG)off;
                    }
                    return;
                }
            }
        }
    }
}

_Use_decl_annotations_
static NTSTATUS
Vc7CreateAllocation(
    IN_CONST_HANDLE hAdapter,
    INOUT_PDXGKARG_CREATEALLOCATION pCreateAllocation
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)hAdapter;

    if (ext == NULL || pCreateAllocation == NULL || pCreateAllocation->pAllocationInfo == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    ext->LastDdiId = 0x10AUL;
    Vc7TraceSlot(ext, 9, VC7_TRACE_YELLOW);

    for (UINT i = 0; i < pCreateAllocation->NumAllocations; i++) {
        DXGK_ALLOCATIONINFO *info = &pCreateAllocation->pAllocationInfo[i];
        PVC7_ALLOCATION alloc;
        VC7_ALLOC_PRIV priv;
        BOOLEAN validPriv = FALSE;
        BOOLEAN isPrimary = FALSE;
        SIZE_T allocBytes = 4096;

        RtlZeroMemory(&priv, sizeof(priv));
        if (info->pPrivateDriverData != NULL && info->PrivateDriverDataSize >= VC7_ALLOC_PRIV_V1_SIZE) {
            SIZE_T copySz = ((SIZE_T)info->PrivateDriverDataSize < sizeof(VC7_ALLOC_PRIV))
                                ? (SIZE_T)info->PrivateDriverDataSize
                                : sizeof(VC7_ALLOC_PRIV);
            RtlCopyMemory(&priv, info->pPrivateDriverData, copySz);
            if (priv.Magic == VC7_ALLOC_PRIV_MAGIC) {
                if (priv.Version == VC7_ALLOC_PRIV_VERSION_1) {
                    RtlZeroMemory((PUCHAR)&priv + VC7_ALLOC_PRIV_V1_SIZE,
                                  sizeof(priv) - VC7_ALLOC_PRIV_V1_SIZE);
                    validPriv = TRUE;
                } else if (priv.Version == VC7_ALLOC_PRIV_VERSION_2 &&
                           info->PrivateDriverDataSize >= sizeof(VC7_ALLOC_PRIV)) {
                    validPriv = TRUE;
                }
            }
        }

        if (validPriv) {
            BOOLEAN is2dSurface = (priv.Height > 1UL || (priv.Flags & VC7_ALLOC_FLAG_PRIMARY) != 0);
            if (priv.SizeBytes > (ULONGLONG)VC7_USER_GPU_VA_LIMIT ||
                priv.Height > 16384UL ||
                (is2dSurface && priv.Width > 16384UL) ||
                (!is2dSurface && (ULONGLONG)priv.Width > (ULONGLONG)VC7_USER_GPU_VA_LIMIT)) {
                for (UINT j = 0; j < i; j++) {
                    if (pCreateAllocation->pAllocationInfo[j].hAllocation != NULL) {
                        PVC7_ALLOCATION prevAlloc = (PVC7_ALLOCATION)pCreateAllocation->pAllocationInfo[j].hAllocation;
                        for (ULONG s = 0UL; s < VC7_RECENT_CTX_SLOTS; s++) {
                            (VOID)InterlockedCompareExchangePointer(&ext->RecentMpoAlloc[s], NULL, prevAlloc);
                        }
                        Vc7MpoMasterSlotRelease(ext, prevAlloc);
                        Vc7Node1FreeContigSlices(ext, prevAlloc);
                        prevAlloc->Magic = 0UL;
                        ExFreePoolWithTag(prevAlloc, VC7_POOL_TAG);
                        pCreateAllocation->pAllocationInfo[j].hAllocation = NULL;
                    }
                }
                return STATUS_INVALID_PARAMETER;
            }
            allocBytes = (SIZE_T)((priv.SizeBytes + 4095ULL) & ~4095ULL);
            if (allocBytes == 0) {
                allocBytes = 4096;
            }
            if ((priv.Flags & VC7_ALLOC_FLAG_PRIMARY) != 0) {
                ULONG minBpp = (priv.DxgiFormat == VC7_DXGI_FMT_NV12)
                                   ? 1UL
                                   : ((priv.DxgiFormat == VC7_DXGI_FMT_P010 ||
                                       priv.DxgiFormat == VC7_DXGI_FMT_YUY2)
                                          ? 2UL : 4UL);
                ULONG minPitch = (priv.PitchBytes > 0) ? priv.PitchBytes : (priv.Width * minBpp);
                if (priv.Width == 0 || priv.Height == 0 || minPitch < (priv.Width * minBpp) ||
                    ((ULONGLONG)minPitch * (ULONGLONG)priv.Height) > (ULONGLONG)allocBytes ||
                    (ext->LocalVramBytes > 0 && allocBytes > ext->LocalVramBytes)) {
                    for (UINT j = 0; j < i; j++) {
                        if (pCreateAllocation->pAllocationInfo[j].hAllocation != NULL) {
                            PVC7_ALLOCATION prevAlloc = (PVC7_ALLOCATION)pCreateAllocation->pAllocationInfo[j].hAllocation;
                            for (ULONG s = 0UL; s < VC7_RECENT_CTX_SLOTS; s++) {
                                (VOID)InterlockedCompareExchangePointer(&ext->RecentMpoAlloc[s], NULL, prevAlloc);
                            }
                            Vc7MpoMasterSlotRelease(ext, prevAlloc);
                            Vc7Node1FreeContigSlices(ext, prevAlloc);
                            prevAlloc->Magic = 0UL;
                            ExFreePoolWithTag(prevAlloc, VC7_POOL_TAG);
                            pCreateAllocation->pAllocationInfo[j].hAllocation = NULL;
                        }
                    }
                    return STATUS_INVALID_PARAMETER;
                }
                isPrimary = TRUE;
            }
        } else {
            /* Generic allocation without valid VC7_ALLOC_PRIV */
            RtlZeroMemory(&priv, sizeof(priv));
            priv.Magic      = VC7_ALLOC_PRIV_MAGIC;
            priv.Version    = VC7_ALLOC_PRIV_VERSION;
            priv.Tier       = Vc7TierWriteCombined;
            priv.SizeBytes  = 4096;
            priv.Format     = D3DDDIFMT_A8R8G8B8;
            priv.Layout     = Vc7LayoutLinear;
            priv.MipLevels  = 1;
            priv.ArraySize  = 1;
            priv.TilingMode = VC7_TILING_RASTER;
        }

        alloc = (PVC7_ALLOCATION)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(VC7_ALLOCATION), VC7_POOL_TAG);
        if (alloc == NULL) {
            for (UINT j = 0; j < i; j++) {
                if (pCreateAllocation->pAllocationInfo[j].hAllocation != NULL) {
                    PVC7_ALLOCATION prevAlloc = (PVC7_ALLOCATION)pCreateAllocation->pAllocationInfo[j].hAllocation;
                    for (ULONG s = 0UL; s < VC7_RECENT_CTX_SLOTS; s++) {
                        (VOID)InterlockedCompareExchangePointer(&ext->RecentMpoAlloc[s], NULL, prevAlloc);
                    }
                    Vc7MpoMasterSlotRelease(ext, prevAlloc);
                    Vc7Node1FreeContigSlices(ext, prevAlloc);
                    prevAlloc->Magic = 0UL;
                    ExFreePoolWithTag(prevAlloc, VC7_POOL_TAG);
                    pCreateAllocation->pAllocationInfo[j].hAllocation = NULL;
                }
            }
            return STATUS_INSUFFICIENT_RESOURCES;
        }

        alloc->Magic                 = VC7_ALLOC_PRIV_MAGIC;
        alloc->Tier                  = priv.Tier;
        alloc->Flags                 = priv.Flags;
        alloc->SizeBytes             = allocBytes;
        alloc->Width                 = priv.Width;
        alloc->Height                = priv.Height;
        alloc->PitchBytes            = priv.PitchBytes;
        alloc->Format                = (D3DDDIFORMAT)priv.Format;
        alloc->Layout                = priv.Layout;
        alloc->VidPnSourceId         = priv.VidPnSourceId;
        alloc->MipLevels             = (priv.MipLevels > 0) ? priv.MipLevels : 1;
        alloc->ArraySize             = (priv.ArraySize > 0) ? priv.ArraySize : 1;
        alloc->DxgiFormat            = priv.DxgiFormat;
        alloc->TilingMode            = priv.TilingMode;
        alloc->UifPaddedHeightBlocks = priv.UifPaddedHeightBlocks;
        alloc->LayerStrideBytes      = priv.LayerStrideBytes;
        alloc->Plane1OffsetBytes     = priv.Plane1OffsetBytes;
        alloc->Plane1PitchBytes      = priv.Plane1PitchBytes;
        alloc->ColorSpace            = priv.ColorSpace;
        alloc->ModifierCookie        = priv.ModifierCookie;

        info->Alignment        = 4096;
        info->Size             = allocBytes;
        info->PitchAlignedSize = 0;
        info->HintedBank.Value = 0;
        info->PreferredSegment.Value = 0;
        info->Flags.Value      = 0;
        info->AllocationPriority = D3DDDI_ALLOCATIONPRIORITY_NORMAL;
        info->hAllocation      = alloc;

        if ((priv.Flags & VC7_ALLOC_FLAG_CONTIGUOUS_40BIT) != 0UL &&
            priv.TilingMode == VC7_TILING_SAND128 &&
            !isPrimary) {
            /* HEVC-WP4: Lazy per-slice 38-bit contiguous SAND128 DPB backing behind a 4-KB
             * Segment 2 handle wrapper (0 B boot carveout, 0 duplicate Segment 2 DRAM) */
            NTSTATUS hevcSt = Vc7Node1AllocContigSlices(ext, alloc, &priv);
            if (!NT_SUCCESS(hevcSt)) {
                alloc->Magic = 0UL;
                ExFreePoolWithTag(alloc, VC7_POOL_TAG);
                info->hAllocation = NULL;
                for (UINT j = 0; j < i; j++) {
                    if (pCreateAllocation->pAllocationInfo[j].hAllocation != NULL) {
                        PVC7_ALLOCATION prevAlloc = (PVC7_ALLOCATION)pCreateAllocation->pAllocationInfo[j].hAllocation;
                        for (ULONG s = 0UL; s < VC7_RECENT_CTX_SLOTS; s++) {
                            (VOID)InterlockedCompareExchangePointer(&ext->RecentMpoAlloc[s], NULL, prevAlloc);
                        }
                        Vc7MpoMasterSlotRelease(ext, prevAlloc);
                        Vc7Node1FreeContigSlices(ext, prevAlloc);
                        prevAlloc->Magic = 0UL;
                        ExFreePoolWithTag(prevAlloc, VC7_POOL_TAG);
                        pCreateAllocation->pAllocationInfo[j].hAllocation = NULL;
                    }
                }
                return hevcSt;
            }
            if (info->pPrivateDriverData != NULL && info->PrivateDriverDataSize >= sizeof(VC7_ALLOC_PRIV)) {
                RtlCopyMemory(info->pPrivateDriverData, &priv, sizeof(VC7_ALLOC_PRIV));
            }
            alloc->SegmentId                         = 2;
            info->Size                               = 4096;
            info->SupportedReadSegmentSet            = 0x2;
            info->SupportedWriteSegmentSet           = 0x2;
            info->EvictionSegmentSet                 = 0;
            info->PreferredSegment.SegmentId0        = 2;
            info->FlagsWddm2.CpuVisible              = 1;
            info->FlagsWddm2.Cached                  = 0;
            info->FlagsWddm2.AccessedPhysically      = 0;
        } else if (isPrimary ||
            ((priv.Flags & VC7_ALLOC_FLAG_CONTIGUOUS_40BIT) != 0 &&
             priv.Tier == Vc7TierWriteCombined &&
             ext->LocalVramVirt != NULL)) {
            /* Segment 1 (0x1): Physically contiguous 40-bit AXI Write-Combined carveout
             * (permanently mapped at Ext->LocalVramVirt -> O(1) zero-TLBI DPC command fetch!).
             * Non-primary MPO surfaces (including shared FLIP_DISCARD swapchains) prefer Segment 1
             * (HVS6 MPO3) and allow VidMm eviction/demotion to Segment 2 (0x3U) under pool pressure. */
            BOOLEAN isMpoCand = ((priv.Flags & VC7_ALLOC_FLAG_VIDEO_MPO) != 0UL);
            BOOLEAN isSharedSurf = ((priv.Flags & VC7_ALLOC_FLAG_SHARED) != 0UL);
            BOOLEAN isRgb8Primary = (isPrimary &&
                                     priv.DxgiFormat != VC7_DXGI_FMT_NV12 &&
                                     priv.DxgiFormat != VC7_DXGI_FMT_P010 &&
                                     priv.DxgiFormat != VC7_DXGI_FMT_YUY2 &&
                                     priv.DxgiFormat != VC7_DXGI_FMT_R10G10B10A2_UNORM);
            BOOLEAN isDesktopPrimary = (isPrimary && (!isMpoCand || (isRgb8Primary && !isSharedSurf)));
            BOOLEAN allowSeg2Fallback = (!isDesktopPrimary && isMpoCand);
            alloc->SegmentId                         = 1;
            info->SupportedReadSegmentSet            = allowSeg2Fallback ? 0x3U : 0x1U;
            info->SupportedWriteSegmentSet           = allowSeg2Fallback ? 0x3U : 0x1U;
            info->EvictionSegmentSet                 = allowSeg2Fallback ? 0x2U : 0U;
            info->PreferredSegment.SegmentId0        = 1;
            info->PreferredSegment.SegmentId1        = allowSeg2Fallback ? 2U : 0U;
            /* WDDM VidMm VerifySupportedSegmentSetAndAdjustFlags forbids CpuVisible=1 on
             * Shareable allocations whose SupportedSegmentSet includes non-aperture Segment 1. */
            info->FlagsWddm2.CpuVisible                    = isSharedSurf ? 0U : 1U;
            info->FlagsWddm2.Cached                        = 0;
            info->FlagsWddm2.ExplicitResidencyNotification = 1U;
            if (isPrimary || isMpoCand) {
                ULONG slot = (ULONG)InterlockedIncrement(&ext->RecentMpoAllocCursor) & (VC7_RECENT_CTX_SLOTS - 1UL);
                (VOID)InterlockedExchangePointer(&ext->RecentMpoAlloc[slot], alloc);
                Vc7MpoMasterSlotAssign(ext, alloc, &priv);
                if (info->pPrivateDriverData != NULL &&
                    info->PrivateDriverDataSize >= VC7_ALLOC_PRIV_V1_SIZE) {
                    PVC7_ALLOC_PRIV outPriv = (PVC7_ALLOC_PRIV)info->pPrivateDriverData;
                    outPriv->Reserved = priv.Reserved;
                    outPriv->PadV1    = priv.PadV1;
                }
            }
        } else {
            /* Segment 2 (0x2): Aperture-upgraded Implicit System Memory Segment (4 KB GpuMmu pages) */
            alloc->SegmentId                         = 2;
            info->SupportedReadSegmentSet            = 0x2;
            info->SupportedWriteSegmentSet           = 0x2;
            info->EvictionSegmentSet                 = 0;
            info->PreferredSegment.SegmentId0        = 2;
            info->FlagsWddm2.CpuVisible              = 1;
            /* Tier 3 readback allocations use MmCached (+ explicit DC CIVAC/IVAC); Tier 1 uses MmWriteCombined */
            info->FlagsWddm2.Cached                  = (priv.Tier == Vc7TierCachedReadback) ? 1U : 0U;
            info->FlagsWddm2.AccessedPhysically      = 0;
        }
    }

    Vc7TraceSlot(ext, 9, VC7_TRACE_GREEN);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7DestroyAllocation(
    IN_CONST_HANDLE hAdapter,
    IN_CONST_PDXGKARG_DESTROYALLOCATION pDestroyAllocation
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)hAdapter;
    if (pDestroyAllocation != NULL && pDestroyAllocation->pAllocationList != NULL) {
        for (UINT i = 0; i < pDestroyAllocation->NumAllocations; i++) {
            HANDLE hAlloc = pDestroyAllocation->pAllocationList[i];
            _Analysis_assume_(hAlloc != NULL || hAlloc == NULL);
            if (hAlloc != NULL) {
                if (ext != NULL) {
                    for (ULONG s = 0UL; s < VC7_RECENT_CTX_SLOTS; s++) {
                        (VOID)InterlockedCompareExchangePointer(&ext->RecentMpoAlloc[s], NULL, hAlloc);
                    }
                    Vc7MpoMasterSlotRelease(ext, (PVC7_ALLOCATION)hAlloc);
                    Vc7Node1FreeContigSlices(ext, (PVC7_ALLOCATION)hAlloc);
                }
                ExFreePoolWithTag(hAlloc, VC7_POOL_TAG);
            }
        }
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7DescribeAllocation(
    IN_CONST_HANDLE hAdapter,
    INOUT_PDXGKARG_DESCRIBEALLOCATION pDescribeAllocation
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)hAdapter;
    PVC7_ALLOCATION alloc;
    UINT refreshNum = 60000U;
    UINT refreshDen = 1000U;
    D3DDDI_ROTATION rot = D3DDDI_ROTATION_IDENTITY;

    if (pDescribeAllocation == NULL || pDescribeAllocation->hAllocation == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    alloc = (PVC7_ALLOCATION)pDescribeAllocation->hAllocation;
    if (alloc->Magic != VC7_ALLOC_PRIV_MAGIC) {
        return STATUS_INVALID_PARAMETER;
    }

    if (ext != NULL && (alloc->Flags & VC7_ALLOC_FLAG_PRIMARY) != 0 &&
        alloc->VidPnSourceId < VC7_MAX_DISPLAY_TARGETS) {
        ULONG sid = alloc->VidPnSourceId;
        switch (ext->Sources[sid].Rotation) {
        case D3DKMDT_VPPR_ROTATE90:  rot = D3DDDI_ROTATION_90;       break;
        case D3DKMDT_VPPR_ROTATE180: rot = D3DDDI_ROTATION_180;      break;
        case D3DKMDT_VPPR_ROTATE270: rot = D3DDDI_ROTATION_270;      break;
        case D3DKMDT_VPPR_IDENTITY:
        default:                     rot = D3DDDI_ROTATION_IDENTITY; break;
        }
        for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
            if ((ext->Sources[sid].AttachedTargetMask & (1UL << t)) != 0 &&
                ext->Targets[t].ActiveTiming.VSyncFreqNum != 0 &&
                ext->Targets[t].ActiveTiming.VSyncFreqDen != 0) {
                refreshNum = ext->Targets[t].ActiveTiming.VSyncFreqNum;
                refreshDen = ext->Targets[t].ActiveTiming.VSyncFreqDen;
                break;
            }
        }
    }

    pDescribeAllocation->Width                                = (alloc->Width > 0) ? alloc->Width : 1;
    pDescribeAllocation->Height                               = (alloc->Height > 0) ? alloc->Height : 1;
    pDescribeAllocation->Format                               = (alloc->Format != 0) ? alloc->Format : D3DDDIFMT_A8R8G8B8;
    pDescribeAllocation->MultisampleMethod.NumSamples         = 1;
    pDescribeAllocation->MultisampleMethod.NumQualityLevels   = 0;
    pDescribeAllocation->RefreshRate.Numerator                = refreshNum;
    pDescribeAllocation->RefreshRate.Denominator              = refreshDen;
    pDescribeAllocation->PrivateDriverFormatAttribute         = 0;
    pDescribeAllocation->Rotation                             = rot;
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7OpenAllocation(
    IN_CONST_HANDLE hDevice,
    IN_CONST_PDXGKARG_OPENALLOCATION pOpenAllocation
)
{
    PVC7_DEVICE_CTX dev = (PVC7_DEVICE_CTX)hDevice;
    if (pOpenAllocation == NULL || pOpenAllocation->pOpenAllocation == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    for (UINT i = 0; i < pOpenAllocation->NumAllocations; i++) {
        DXGK_OPENALLOCATIONINFO *oi = &pOpenAllocation->pOpenAllocation[i];
        PVC7_ALLOCATION openObj = (PVC7_ALLOCATION)ExAllocatePool2(
            POOL_FLAG_NON_PAGED,
            sizeof(VC7_ALLOCATION),
            VC7_POOL_TAG
        );
        if (openObj == NULL) {
            for (UINT j = 0; j < i; j++) {
                if (pOpenAllocation->pOpenAllocation[j].hDeviceSpecificAllocation != NULL) {
                    PVC7_ALLOCATION prevOpen =
                        (PVC7_ALLOCATION)pOpenAllocation->pOpenAllocation[j].hDeviceSpecificAllocation;
                    if (dev != NULL && dev->Ext != NULL &&
                        prevOpen->Magic == VC7_ALLOC_PRIV_MAGIC &&
                        prevOpen->HevcSlotId != 0UL) {
                        Vc7Node1UnregisterSharedOpen(
                            dev->Ext,
                            prevOpen->HevcSlotId,
                            prevOpen->OwnerProcess,
                            prevOpen->OwnerProcessId
                        );
                    }
                    prevOpen->Magic = 0UL;
                    ExFreePoolWithTag(prevOpen, VC7_POOL_TAG);
                    pOpenAllocation->pOpenAllocation[j].hDeviceSpecificAllocation = NULL;
                }
            }
            return STATUS_INSUFFICIENT_RESOURCES;
        }
        openObj->Magic = VC7_ALLOC_PRIV_MAGIC;
        if (oi->pPrivateDriverData != NULL && oi->PrivateDriverDataSize >= VC7_ALLOC_PRIV_V1_SIZE) {
            VC7_ALLOC_PRIV priv;
            SIZE_T copySz = ((SIZE_T)oi->PrivateDriverDataSize < sizeof(VC7_ALLOC_PRIV))
                                ? (SIZE_T)oi->PrivateDriverDataSize
                                : sizeof(VC7_ALLOC_PRIV);
            BOOLEAN validPriv = FALSE;
            RtlZeroMemory(&priv, sizeof(priv));
            RtlCopyMemory(&priv, oi->pPrivateDriverData, copySz);
            if (priv.Magic == VC7_ALLOC_PRIV_MAGIC) {
                if (priv.Version == VC7_ALLOC_PRIV_VERSION_1) {
                    RtlZeroMemory((PUCHAR)&priv + VC7_ALLOC_PRIV_V1_SIZE,
                                  sizeof(priv) - VC7_ALLOC_PRIV_V1_SIZE);
                    validPriv = TRUE;
                } else if (priv.Version == VC7_ALLOC_PRIV_VERSION_2 &&
                           oi->PrivateDriverDataSize >= sizeof(VC7_ALLOC_PRIV)) {
                    validPriv = TRUE;
                }
            }
            if (validPriv) {
                openObj->Tier                  = priv.Tier;
                openObj->Flags                 = priv.Flags;
                openObj->SizeBytes             = (SIZE_T)priv.SizeBytes;
                openObj->Width                 = priv.Width;
                openObj->Height                = priv.Height;
                openObj->PitchBytes            = priv.PitchBytes;
                openObj->Format                = (D3DDDIFORMAT)priv.Format;
                openObj->Layout                = priv.Layout;
                openObj->VidPnSourceId         = priv.VidPnSourceId;
                openObj->MipLevels             = (priv.MipLevels > 0) ? priv.MipLevels : 1;
                openObj->ArraySize             = (priv.ArraySize > 0) ? priv.ArraySize : 1;
                openObj->DxgiFormat            = priv.DxgiFormat;
                openObj->TilingMode            = priv.TilingMode;
                openObj->UifPaddedHeightBlocks = priv.UifPaddedHeightBlocks;
                openObj->LayerStrideBytes      = priv.LayerStrideBytes;
                openObj->Plane1OffsetBytes     = priv.Plane1OffsetBytes;
                openObj->Plane1PitchBytes      = priv.Plane1PitchBytes;
                openObj->ColorSpace            = priv.ColorSpace;
                openObj->ModifierCookie        = priv.ModifierCookie;
                if (priv.PadV1 != 0UL) {
                    ULONG slotIdx = 0UL, slotGen = 0UL;
                    if (dev != NULL && dev->Ext != NULL &&
                        Vc7MpoMasterSlotLookupByCookie(dev->Ext, priv.Reserved, priv.PadV1, &slotIdx, &slotGen)) {
                        openObj->MpoSlotIdx = slotIdx;
                        openObj->MpoSlotGen = slotGen;
                    } else if (priv.Reserved >= 1UL && priv.Reserved <= VC7_MPO_MASTER_SLOTS &&
                               (priv.PadV1 & 1UL) != 0UL) {
                        openObj->MpoSlotIdx = priv.Reserved;
                        openObj->MpoSlotGen = priv.PadV1;
                    }
                }
                openObj->SegmentId             = (((priv.Flags & VC7_ALLOC_FLAG_PRIMARY) != 0UL) ||
                                                  ((priv.Flags & VC7_ALLOC_FLAG_CONTIGUOUS_40BIT) != 0UL &&
                                                   priv.TilingMode != VC7_TILING_SAND128 &&
                                                   priv.Tier == Vc7TierWriteCombined))
                                                     ? 1UL : 2UL;
                if (dev != NULL && dev->Ext != NULL &&
                    (priv.Flags & VC7_ALLOC_FLAG_CONTIGUOUS_40BIT) != 0UL &&
                    priv.TilingMode == VC7_TILING_SAND128 &&
                    priv.ModifierCookie != 0ULL) {
                    HANDLE curPid = PsGetCurrentProcessId();
                    Vc7Node1RegisterSharedOpen(dev->Ext, (ULONG)priv.ModifierCookie, dev->Process, curPid);
                    openObj->HevcSlotId     = (ULONG)priv.ModifierCookie;
                    openObj->OwnerProcess   = dev->Process;
                    openObj->OwnerProcessId = curPid;
                }
            }
        }
        oi->hDeviceSpecificAllocation = openObj;
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7CloseAllocation(
    IN_CONST_HANDLE hDevice,
    IN_CONST_PDXGKARG_CLOSEALLOCATION pCloseAllocation
)
{
    PVC7_DEVICE_CTX dev = (PVC7_DEVICE_CTX)hDevice;
    if (pCloseAllocation != NULL && pCloseAllocation->pOpenHandleList != NULL) {
        for (UINT i = 0; i < pCloseAllocation->NumAllocations; i++) {
            HANDLE hOpen = pCloseAllocation->pOpenHandleList[i];
            _Analysis_assume_(hOpen != NULL || hOpen == NULL);
            if (hOpen != NULL) {
                PVC7_ALLOCATION openObj = (PVC7_ALLOCATION)hOpen;
                if (dev != NULL && dev->Ext != NULL &&
                    openObj->Magic == VC7_ALLOC_PRIV_MAGIC &&
                    openObj->HevcSlotId != 0UL) {
                    Vc7Node1UnregisterSharedOpen(
                        dev->Ext,
                        openObj->HevcSlotId,
                        openObj->OwnerProcess,
                        openObj->OwnerProcessId
                    );
                }
                ExFreePoolWithTag(hOpen, VC7_POOL_TAG);
            }
        }
    }
    return STATUS_SUCCESS;
}

/* =========================================================================
 * Paging, Command Submission, Monitored Fences & TDR DDIs
 * ========================================================================= */

_Use_decl_annotations_
static NTSTATUS
Vc7BuildPagingBuffer(
    IN_CONST_HANDLE hAdapter,
    IN_PDXGKARG_BUILDPAGINGBUFFER pBuildPagingBuffer
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)hAdapter;

    if (ext == NULL || pBuildPagingBuffer == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    ext->LastDdiId = 0x10BUL;

    switch (pBuildPagingBuffer->Operation) {
    case DXGK_OPERATION_UPDATE_PAGE_TABLE: {
        NTSTATUS st;
        Vc7TraceSlot(ext, 10, VC7_TRACE_YELLOW);
        st = Vc7MmuUpdatePageTable(ext, &pBuildPagingBuffer->UpdatePageTable);
        Vc7TraceSlot(ext, 10, NT_SUCCESS(st) ? VC7_TRACE_GREEN : VC7_TRACE_RED);
        return st;
    }

    case DXGK_OPERATION_FLUSH_TLB:
        Vc7TraceSlot(ext, 10, VC7_TRACE_YELLOW);
        Vc7MmuFlushTlb(
            ext,
            Vc7MmuNormalizePtAddr(
                ext,
                pBuildPagingBuffer->FlushTlb.RootPageTableAddress.SegmentOffset,
                1,
                pBuildPagingBuffer->FlushTlb.hProcess
            )
        );
        Vc7TraceSlot(ext, 10, VC7_TRACE_GREEN);
        return STATUS_SUCCESS;

    case DXGK_OPERATION_NOTIFY_RESIDENCY: {
        PVC7_ALLOCATION alloc = (PVC7_ALLOCATION)pBuildPagingBuffer->NotifyResidency.hAllocation;
        Vc7TraceSlot(ext, 11, VC7_TRACE_YELLOW);
        if (alloc != NULL && alloc->Magic == VC7_ALLOC_PRIV_MAGIC) {
            if (pBuildPagingBuffer->NotifyResidency.Resident &&
                pBuildPagingBuffer->NotifyResidency.PhysicalAddress.SegmentId == 1) {
                ULONGLONG segOff = pBuildPagingBuffer->NotifyResidency.PhysicalAddress.SegmentOffset;
                ULONG effW = (alloc->Width > 0) ? alloc->Width : 1UL;
                ULONG effH = (alloc->Height > 0) ? alloc->Height : 1UL;
                ULONG effP = (alloc->PitchBytes > 0) ? alloc->PitchBytes : (effW * 4UL);
                if (segOff >= (ULONGLONG)ext->LocalVramBytes ||
                    (ULONGLONG)alloc->SizeBytes > ((ULONGLONG)ext->LocalVramBytes - segOff)) {
                    alloc->IsResidentInSeg1 = FALSE;
                    if (alloc->MpoSlotIdx >= 1UL && alloc->MpoSlotIdx <= VC7_MPO_MASTER_SLOTS) {
                        VC7_MASTER_MPO_SLOT *ms = &ext->MpoMasterSlots[alloc->MpoSlotIdx - 1UL];
                        if ((ULONG)InterlockedCompareExchange(&ms->Gen, 0L, 0L) == alloc->MpoSlotGen) {
                            (VOID)InterlockedExchange(&ms->IsResidentInSeg1, 0L);
                        }
                    }
                    return STATUS_INVALID_PARAMETER;
                }
                alloc->SegmentId        = 1UL;
                alloc->SegmentOffset    = segOff;
                alloc->IsResidentInSeg1 = TRUE;
                if (alloc->MpoSlotIdx >= 1UL && alloc->MpoSlotIdx <= VC7_MPO_MASTER_SLOTS) {
                    VC7_MASTER_MPO_SLOT *ms = &ext->MpoMasterSlots[alloc->MpoSlotIdx - 1UL];
                    if ((ULONG)InterlockedCompareExchange(&ms->Gen, 0L, 0L) == alloc->MpoSlotGen) {
                        (VOID)InterlockedExchange64(&ms->SegmentOffset, (LONGLONG)segOff);
                        (VOID)InterlockedExchange(&ms->IsResidentInSeg1, 1L);
                    }
                }
                if (!alloc->ZeroedOnce &&
                    (alloc->Flags & VC7_ALLOC_FLAG_PRIMARY) != 0 &&
                    KeGetCurrentIrql() == PASSIVE_LEVEL &&
                    ext->LocalVramVirt != NULL &&
                    alloc->SizeBytes > 0 &&
                    alloc->SizeBytes <= (32ULL * 1024ULL * 1024ULL)) {
                    RtlZeroMemory((PUCHAR)ext->LocalVramVirt + segOff, alloc->SizeBytes);
                    __dsb(_ARM64_BARRIER_OSHST);
                    alloc->ZeroedOnce = TRUE;
                }
                if ((alloc->Flags & VC7_ALLOC_FLAG_PRIMARY) != 0 &&
                    (alloc->Flags & VC7_ALLOC_FLAG_VIDEO_MPO) == 0 &&
                    alloc->VidPnSourceId < VC7_MAX_DISPLAY_TARGETS &&
                    ext->LocalVramPhys.QuadPart != 0 &&
                    Vc7ValidateSeg1ScanoutBounds(ext, segOff, effW, effH, effP)) {
                    ULONG sid = alloc->VidPnSourceId;
                    ULONGLONG curPrimPhys = (ULONGLONG)ReadNoFence64(
                        (const volatile LONG64 *)&ext->Sources[sid].PrimarySurface.PhysAddr);
                    if (curPrimPhys == 0ULL ||
                        curPrimPhys == (ULONGLONG)ext->Sources[sid].ScanoutPhys.QuadPart) {
                        BOOLEAN updatedPrim = FALSE;
                        KIRQL hvsIrql = PASSIVE_LEVEL;
                        BOOLEAN lockHvs = (KeGetCurrentIrql() <= DISPATCH_LEVEL) ? TRUE : FALSE;
                        if (lockHvs) {
                            KeAcquireSpinLock(&ext->HvsLock, &hvsIrql);
                        }
                        if (ext->Sources[sid].PrimarySurface.PhysAddr == 0ULL ||
                            ext->Sources[sid].PrimarySurface.PhysAddr ==
                                (ULONGLONG)ext->Sources[sid].ScanoutPhys.QuadPart) {
                            ext->Sources[sid].PrimarySurface.PhysAddr =
                                (ULONGLONG)ext->LocalVramPhys.QuadPart + alloc->SegmentOffset;
                            ext->Sources[sid].CurrentPrimarySegOffset.QuadPart = (LONGLONG)alloc->SegmentOffset;
                            if (alloc->Width > 0 && alloc->Height > 0) {
                                ext->Sources[sid].PrimarySurface.Width      = alloc->Width;
                                ext->Sources[sid].PrimarySurface.Height     = alloc->Height;
                                ext->Sources[sid].PrimarySurface.PitchBytes =
                                    (alloc->PitchBytes > 0) ? alloc->PitchBytes : (alloc->Width * 4UL);
                                ext->Sources[sid].PrimarySurface.Format     = alloc->Format;
                                ext->Sources[sid].PrimarySurface.Layout     = alloc->Layout;
                            }
                            updatedPrim = TRUE;
                        }
                        if (lockHvs) {
                            KeReleaseSpinLock(&ext->HvsLock, hvsIrql);
                        }
                        if (updatedPrim && ext->Sources[sid].Active) {
                            if (InterlockedCompareExchange(&ext->InDxgkDpc, 0L, 0L) != 0L) {
                                (VOID)InterlockedOr(&ext->PendingHvsFlipMask, (LONG)(1UL << sid));
                            } else {
                                for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
                                    if ((ext->Sources[sid].AttachedTargetMask & (1UL << t)) != 0 &&
                                        ext->Targets[t].PoweredOn) {
                                        Vc7Hvs6UpdateChannelPlanes(ext, t, sid, !ext->Sources[sid].Visible);
                                    }
                                }
                            }
                        }
                    }
                }
            } else {
                if (pBuildPagingBuffer->NotifyResidency.Resident &&
                    pBuildPagingBuffer->NotifyResidency.PhysicalAddress.SegmentId == 2) {
                    alloc->SegmentId = 2UL;
                } else if (!pBuildPagingBuffer->NotifyResidency.Resident) {
                    alloc->SegmentId = 0UL;
                }
                alloc->IsResidentInSeg1 = FALSE;
                if (alloc->MpoSlotIdx >= 1UL && alloc->MpoSlotIdx <= VC7_MPO_MASTER_SLOTS) {
                    VC7_MASTER_MPO_SLOT *ms = &ext->MpoMasterSlots[alloc->MpoSlotIdx - 1UL];
                    if ((ULONG)InterlockedCompareExchange(&ms->Gen, 0L, 0L) == alloc->MpoSlotGen) {
                        (VOID)InterlockedExchange(&ms->IsResidentInSeg1, 0L);
                    }
                }
            }
        }
        Vc7TraceSlot(ext, 11, VC7_TRACE_GREEN);
        return STATUS_SUCCESS;
    }

    case DXGK_OPERATION_VIRTUAL_FILL: {
        VC7_CMD_PACKET pkt;
        PVOID startPtr = pBuildPagingBuffer->pDmaBuffer;
        PVOID endPtr;
        Vc7TraceSlot(ext, 11, VC7_TRACE_YELLOW);
        if (startPtr == NULL ||
            pBuildPagingBuffer->DmaSize < sizeof(VC7_CMD_PACKET) ||
            pBuildPagingBuffer->pDmaBufferPrivateData == NULL ||
            pBuildPagingBuffer->DmaBufferPrivateDataSize < sizeof(VC7_DMA_PRIV)) {
            return STATUS_GRAPHICS_INSUFFICIENT_DMA_BUFFER;
        }
        RtlZeroMemory(&pkt, sizeof(pkt));
        pkt.Opcode               = Vc7CmdPagingFill;
        pkt.SizeBytes            = sizeof(pkt);
        pkt.u.Fill32.DstGpuVa    = pBuildPagingBuffer->FillVirtual.DestinationVirtualAddress;
        pkt.u.Fill32.ByteCount   = pBuildPagingBuffer->FillVirtual.FillSizeInBytes;
        pkt.u.Fill32.FillPattern = pBuildPagingBuffer->FillVirtual.FillPattern;
        RtlCopyMemory(startPtr, &pkt, sizeof(pkt));
        endPtr = (PUCHAR)startPtr + sizeof(pkt);
        Vc7RecordKernelDmaPacket(
            ext,
            (PVC7_DMA_PRIV)pBuildPagingBuffer->pDmaBufferPrivateData,
            endPtr,
            VC7_DMA_PRIV_FLAG_PAGING,
            &pkt
        );
        pBuildPagingBuffer->pDmaBuffer                = endPtr;
        pBuildPagingBuffer->DmaSize                  -= sizeof(pkt);
        pBuildPagingBuffer->pDmaBufferPrivateData     = (PUCHAR)pBuildPagingBuffer->pDmaBufferPrivateData + sizeof(VC7_DMA_PRIV);
        pBuildPagingBuffer->DmaBufferPrivateDataSize -= sizeof(VC7_DMA_PRIV);
        Vc7TraceSlot(ext, 11, VC7_TRACE_GREEN);
        return STATUS_SUCCESS;
    }

    case DXGK_OPERATION_VIRTUAL_TRANSFER: {
        VC7_CMD_PACKET pkt;
        PVOID startPtr = pBuildPagingBuffer->pDmaBuffer;
        PVOID endPtr;
        Vc7TraceSlot(ext, 11, VC7_TRACE_YELLOW);
        if (startPtr == NULL ||
            pBuildPagingBuffer->DmaSize < sizeof(VC7_CMD_PACKET) ||
            pBuildPagingBuffer->pDmaBufferPrivateData == NULL ||
            pBuildPagingBuffer->DmaBufferPrivateDataSize < sizeof(VC7_DMA_PRIV)) {
            return STATUS_GRAPHICS_INSUFFICIENT_DMA_BUFFER;
        }
        RtlZeroMemory(&pkt, sizeof(pkt));
        pkt.Opcode                  = Vc7CmdPagingCopy;
        {
            PVC7_ALLOCATION xferAlloc = (PVC7_ALLOCATION)pBuildPagingBuffer->TransferVirtual.hAllocation;
            if (xferAlloc == NULL ||
                xferAlloc->Magic != VC7_ALLOC_PRIV_MAGIC ||
                xferAlloc->Tier == Vc7TierCachedReadback) {
                pkt.Flags |= VC7_CMD_FLAG_SRC_CACHED | VC7_CMD_FLAG_DST_CACHED;
            }
        }
        pkt.SizeBytes               = sizeof(pkt);
        pkt.u.PagingCopy.SrcGpuVa   = pBuildPagingBuffer->TransferVirtual.SourceVirtualAddress;
        pkt.u.PagingCopy.DstGpuVa   = pBuildPagingBuffer->TransferVirtual.DestinationVirtualAddress;
        pkt.u.PagingCopy.ByteCount  = pBuildPagingBuffer->TransferVirtual.TransferSizeInBytes;
        pkt.u.PagingCopy.Direction  = (ULONG)pBuildPagingBuffer->TransferVirtual.TransferDirection;
        RtlCopyMemory(startPtr, &pkt, sizeof(pkt));
        endPtr = (PUCHAR)startPtr + sizeof(pkt);
        Vc7RecordKernelDmaPacket(
            ext,
            (PVC7_DMA_PRIV)pBuildPagingBuffer->pDmaBufferPrivateData,
            endPtr,
            VC7_DMA_PRIV_FLAG_PAGING,
            &pkt
        );
        pBuildPagingBuffer->pDmaBuffer                = endPtr;
        pBuildPagingBuffer->DmaSize                  -= sizeof(pkt);
        pBuildPagingBuffer->pDmaBufferPrivateData     = (PUCHAR)pBuildPagingBuffer->pDmaBufferPrivateData + sizeof(VC7_DMA_PRIV);
        pBuildPagingBuffer->DmaBufferPrivateDataSize -= sizeof(VC7_DMA_PRIV);
        Vc7TraceSlot(ext, 11, VC7_TRACE_GREEN);
        return STATUS_SUCCESS;
    }

    case DXGK_OPERATION_SIGNAL_MONITORED_FENCE: {
        VC7_CMD_PACKET pkt;
        PVOID startPtr = pBuildPagingBuffer->pDmaBuffer;
        PVOID endPtr;
        Vc7TraceSlot(ext, 11, VC7_TRACE_YELLOW);
        if (startPtr == NULL ||
            pBuildPagingBuffer->DmaSize < sizeof(VC7_CMD_PACKET) ||
            pBuildPagingBuffer->pDmaBufferPrivateData == NULL ||
            pBuildPagingBuffer->DmaBufferPrivateDataSize < sizeof(VC7_DMA_PRIV)) {
            return STATUS_GRAPHICS_INSUFFICIENT_DMA_BUFFER;
        }
        RtlZeroMemory(&pkt, sizeof(pkt));
        pkt.Opcode                            = Vc7CmdSignalFence;
        pkt.SizeBytes                         = sizeof(pkt);
        pkt.u.SignalFence.MonitoredFenceGpuVa = pBuildPagingBuffer->SignalMonitoredFence.MonitoredFenceGpuVa;
        pkt.u.SignalFence.MonitoredFenceValue = pBuildPagingBuffer->SignalMonitoredFence.MonitoredFenceValue;
        pkt.u.SignalFence.MonitoredFenceCpuVa = 0;
        RtlCopyMemory(startPtr, &pkt, sizeof(pkt));
        endPtr = (PUCHAR)startPtr + sizeof(pkt);
        Vc7RecordKernelDmaPacket(
            ext,
            (PVC7_DMA_PRIV)pBuildPagingBuffer->pDmaBufferPrivateData,
            endPtr,
            VC7_DMA_PRIV_FLAG_PAGING | VC7_DMA_PRIV_FLAG_FENCE,
            &pkt
        );
        pBuildPagingBuffer->pDmaBuffer                = endPtr;
        pBuildPagingBuffer->DmaSize                  -= sizeof(pkt);
        pBuildPagingBuffer->pDmaBufferPrivateData     = (PUCHAR)pBuildPagingBuffer->pDmaBufferPrivateData + sizeof(VC7_DMA_PRIV);
        pBuildPagingBuffer->DmaBufferPrivateDataSize -= sizeof(VC7_DMA_PRIV);
        Vc7TraceSlot(ext, 11, VC7_TRACE_GREEN);
        return STATUS_SUCCESS;
    }

    case DXGK_OPERATION_MAP_APERTURE_SEGMENT:
    case DXGK_OPERATION_UNMAP_APERTURE_SEGMENT:
    case DXGK_OPERATION_INIT_CONTEXT_RESOURCE:
    case DXGK_OPERATION_UPDATE_CONTEXT_ALLOCATION:
    case DXGK_OPERATION_COPY_PAGE_TABLE_ENTRIES:
        return STATUS_SUCCESS;

    default:
        return STATUS_SUCCESS;
    }
}

_Use_decl_annotations_
static NTSTATUS
Vc7SignalMonitoredFence(
    IN_CONST_HANDLE hContext,
    INOUT_PDXGKARG_SIGNALMONITOREDFENCE pSignal
)
{
    PVC7_GPU_CONTEXT ctx = (PVC7_GPU_CONTEXT)hContext;
    PVC7_DEVICE_EXTENSION ext = (ctx != NULL && ctx->Device != NULL) ? ctx->Device->Ext : NULL;
    VC7_CMD_PACKET pkt;
    PVOID startPtr;
    PVOID endPtr;

    Vc7TraceSlot(ext, 12, VC7_TRACE_YELLOW);
    if (pSignal == NULL || pSignal->pDmaBuffer == NULL || pSignal->DmaSize < sizeof(VC7_CMD_PACKET)) {
        return STATUS_GRAPHICS_INSUFFICIENT_DMA_BUFFER;
    }
    if (ctx != NULL && ctx->IsSystemContext &&
        (pSignal->pDmaBufferPrivateData == NULL ||
         pSignal->DmaBufferPrivateDataSize < sizeof(VC7_DMA_PRIV))) {
        return STATUS_GRAPHICS_INSUFFICIENT_DMA_BUFFER;
    }

    startPtr = pSignal->pDmaBuffer;

    RtlZeroMemory(&pkt, sizeof(pkt));
    pkt.Opcode                            = Vc7CmdSignalFence;
    pkt.SizeBytes                         = sizeof(pkt);
    pkt.u.SignalFence.MonitoredFenceGpuVa = pSignal->MonitoredFenceGpuVa;
    pkt.u.SignalFence.MonitoredFenceValue = pSignal->MonitoredFenceValue;
    pkt.u.SignalFence.MonitoredFenceCpuVa = (ULONGLONG)(ULONG_PTR)pSignal->MonitoredFenceCpuVa;

    RtlCopyMemory(startPtr, &pkt, sizeof(pkt));
    endPtr = (PUCHAR)startPtr + sizeof(pkt);
    if (ctx != NULL && ctx->IsSystemContext) {
        Vc7RecordKernelDmaPacket(
            ext,
            (PVC7_DMA_PRIV)pSignal->pDmaBufferPrivateData,
            endPtr,
            VC7_DMA_PRIV_FLAG_PAGING | VC7_DMA_PRIV_FLAG_FENCE,
            &pkt
        );
        pSignal->pDmaBufferPrivateData     = (PUCHAR)pSignal->pDmaBufferPrivateData + sizeof(VC7_DMA_PRIV);
        pSignal->DmaBufferPrivateDataSize -= sizeof(VC7_DMA_PRIV);
    } else {
        Vc7RecordKernelDmaPacket(
            ext,
            (pSignal->DmaBufferPrivateDataSize >= sizeof(VC7_DMA_PRIV))
                ? (PVC7_DMA_PRIV)pSignal->pDmaBufferPrivateData
                : NULL,
            endPtr,
            VC7_DMA_PRIV_FLAG_FENCE,
            &pkt
        );
    }
    pSignal->pDmaBuffer = endPtr;
    pSignal->DmaSize   -= sizeof(pkt);
    Vc7TraceSlot(ext, 12, VC7_TRACE_GREEN);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7SubmitCommandVirtual(
    IN_CONST_HANDLE hAdapter,
    IN_CONST_PDXGKARG_SUBMITCOMMANDVIRTUAL pSubmitCommand
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)hAdapter;
    if (ext == NULL || pSubmitCommand == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (pSubmitCommand->NodeOrdinal == VC7_NODE_HEVC) {
        return Vc7Node1SubmitVirtual(ext, pSubmitCommand);
    }
    return Vc7Node0SubmitVirtual(ext, pSubmitCommand);
}

_Use_decl_annotations_
static NTSTATUS
Vc7ValidateSubmitCommand(
    IN_CONST_HANDLE hAdapter,
    INOUT_PDXGKARG_VALIDATESUBMITCOMMAND pArgs
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)hAdapter;
    if (ext == NULL || pArgs == NULL) {
        return STATUS_INVALID_USER_BUFFER;
    }
    if (pArgs->ContextCount > 0U && pArgs->Context[0] != NULL) {
        PVC7_GPU_CONTEXT ctx = (PVC7_GPU_CONTEXT)pArgs->Context[0];
        if (ctx->NodeOrdinal == VC7_NODE_HEVC) {
            return Vc7Node1ValidateSubmit(ext, pArgs);
        }
    }
    return Vc7Node0ValidateSubmit(ext, pArgs);
}

_Use_decl_annotations_
static NTSTATUS
Vc7PreemptCommand(
    IN_CONST_HANDLE hAdapter,
    IN_CONST_PDXGKARG_PREEMPTCOMMAND pPreemptCommand
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)hAdapter;
    if (ext == NULL || pPreemptCommand == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (pPreemptCommand->NodeOrdinal == VC7_NODE_HEVC) {
        return Vc7Node1Preempt(ext, pPreemptCommand);
    }
    return Vc7Node0Preempt(ext, pPreemptCommand);
}

_Use_decl_annotations_
static NTSTATUS
Vc7CancelCommand(
    IN_CONST_HANDLE hAdapter,
    IN_CONST_PDXGKARG_CANCELCOMMAND pCancelCommand
)
{
    UNREFERENCED_PARAMETER(hAdapter);
    UNREFERENCED_PARAMETER(pCancelCommand);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7QueryCurrentFence(
    IN_CONST_HANDLE hAdapter,
    INOUT_PDXGKARG_QUERYCURRENTFENCE pCurrentFence
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)hAdapter;
    if (ext == NULL || pCurrentFence == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    pCurrentFence->CurrentFence = (pCurrentFence->NodeOrdinal == VC7_NODE_HEVC)
                                      ? ext->Node1LastCompletedFence
                                      : ext->Node0LastCompletedFence;
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7Render(
    IN_CONST_HANDLE hContext,
    INOUT_PDXGKARG_RENDER pRender
)
{
    UNREFERENCED_PARAMETER(hContext);
    UNREFERENCED_PARAMETER(pRender);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7Present(
    IN_CONST_HANDLE hContext,
    INOUT_PDXGKARG_PRESENT pPresent
)
{
    PVC7_GPU_CONTEXT ctx = (PVC7_GPU_CONTEXT)hContext;
    PVC7_DEVICE_EXTENSION ext = (ctx != NULL && ctx->Device != NULL) ? ctx->Device->Ext : NULL;

    if (ext != NULL && pPresent != NULL &&
        pPresent->Flags.Blt && !pPresent->Flags.Flip &&
        !pPresent->Flags.FlipWithMultiPlaneOverlay &&
        pPresent->pAllocationInfo != NULL &&
        ext->LocalVramPhys.QuadPart != 0) {
        const DXGK_PRESENTALLOCATIONINFO *dstInfo =
            &pPresent->pAllocationInfo[DXGK_PRESENT_DESTINATION_INDEX];
        PVC7_ALLOCATION dstAlloc = (PVC7_ALLOCATION)dstInfo->hDeviceSpecificAllocation;
        if (dstInfo->SegmentId == 1 && dstAlloc != NULL &&
            dstAlloc->Magic == VC7_ALLOC_PRIV_MAGIC &&
            (dstAlloc->Flags & VC7_ALLOC_FLAG_PRIMARY) != 0 &&
            dstAlloc->VidPnSourceId < VC7_MAX_DISPLAY_TARGETS) {
            ULONG sid = dstAlloc->VidPnSourceId;
            ULONGLONG segOff = (ULONGLONG)dstInfo->PhysicalAddress.QuadPart;
            ULONG effW = (dstAlloc->Width > 0) ? dstAlloc->Width : ext->Sources[sid].Width;
            ULONG effH = (dstAlloc->Height > 0) ? dstAlloc->Height : ext->Sources[sid].Height;
            ULONG effP = (dstAlloc->PitchBytes > 0) ? dstAlloc->PitchBytes : (effW * 4UL);
            if (!Vc7ValidateSeg1ScanoutBounds(ext, segOff, effW, effH, effP)) {
                return STATUS_INVALID_PARAMETER;
            }
            ULONGLONG newPhys = (ULONGLONG)ext->LocalVramPhys.QuadPart + segOff;
            if ((ULONGLONG)ReadNoFence64(
                    (const volatile LONG64 *)&ext->Sources[sid].PrimarySurface.PhysAddr) != newPhys) {
                BOOLEAN changed = FALSE;
                KIRQL hvsIrql = PASSIVE_LEVEL;
                BOOLEAN lockHvs = (KeGetCurrentIrql() <= DISPATCH_LEVEL) ? TRUE : FALSE;
                if (lockHvs) {
                    KeAcquireSpinLock(&ext->HvsLock, &hvsIrql);
                }
                if (ext->Sources[sid].PrimarySurface.PhysAddr != newPhys) {
                    ext->Sources[sid].PrimarySurface.PhysAddr = newPhys;
                    ext->Sources[sid].CurrentPrimarySegOffset = dstInfo->PhysicalAddress;
                    if (dstAlloc->Width > 0 && dstAlloc->Height > 0) {
                        ext->Sources[sid].PrimarySurface.Width      = dstAlloc->Width;
                        ext->Sources[sid].PrimarySurface.Height     = dstAlloc->Height;
                        ext->Sources[sid].PrimarySurface.PitchBytes =
                            (dstAlloc->PitchBytes > 0) ? dstAlloc->PitchBytes : (dstAlloc->Width * 4UL);
                        ext->Sources[sid].PrimarySurface.Format     = dstAlloc->Format;
                        ext->Sources[sid].PrimarySurface.Layout     = dstAlloc->Layout;
                    }
                    changed = TRUE;
                }
                if (lockHvs) {
                    KeReleaseSpinLock(&ext->HvsLock, hvsIrql);
                }
                if (changed) {
                    if (InterlockedCompareExchange(&ext->InDxgkDpc, 0L, 0L) != 0L) {
                        (VOID)InterlockedOr(&ext->PendingHvsFlipMask, (LONG)(1UL << sid));
                    } else {
                        for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
                            if ((ext->Sources[sid].AttachedTargetMask & (1UL << t)) != 0 &&
                                ext->Targets[t].PoweredOn) {
                                Vc7Hvs6UpdateChannelPlanes(ext, t, sid, !ext->Sources[sid].Visible);
                            }
                        }
                    }
                }
            }
            (VOID)InterlockedIncrement(&ext->PrimaryFlips);
        }
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7Patch(
    IN_CONST_HANDLE hAdapter,
    IN_CONST_PDXGKARG_PATCH pPatch
)
{
    UNREFERENCED_PARAMETER(hAdapter);
    UNREFERENCED_PARAMETER(pPatch);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7SubmitCommandLegacy(
    IN_CONST_HANDLE hAdapter,
    IN_CONST_PDXGKARG_SUBMITCOMMAND pSubmitCommand
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)hAdapter;
    DXGKARG_SUBMITCOMMANDVIRTUAL virt;
    if (ext == NULL || pSubmitCommand == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    RtlZeroMemory(&virt, sizeof(virt));
    virt.hContext          = pSubmitCommand->hContext;
    virt.DmaBufferSize     = 0;
    virt.NodeOrdinal       = pSubmitCommand->NodeOrdinal;
    virt.EngineOrdinal     = pSubmitCommand->EngineOrdinal;
    virt.SubmissionFenceId = pSubmitCommand->SubmissionFenceId;
    if (pSubmitCommand->NodeOrdinal == VC7_NODE_HEVC) {
        return Vc7Node1SubmitVirtual(ext, &virt);
    }
    return Vc7Node0SubmitVirtual(ext, &virt);
}

_Use_decl_annotations_
static NTSTATUS
Vc7AcquireSwizzlingRange(
    IN_CONST_HANDLE hAdapter,
    INOUT_PDXGKARG_ACQUIRESWIZZLINGRANGE pAcquire
)
{
    UNREFERENCED_PARAMETER(hAdapter);
    UNREFERENCED_PARAMETER(pAcquire);
    return STATUS_NOT_SUPPORTED;
}

_Use_decl_annotations_
static NTSTATUS
Vc7ReleaseSwizzlingRange(
    IN_CONST_HANDLE hAdapter,
    IN_CONST_PDXGKARG_RELEASESWIZZLINGRANGE pRelease
)
{
    UNREFERENCED_PARAMETER(hAdapter);
    UNREFERENCED_PARAMETER(pRelease);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7QueryDependentEngineGroup(
    IN_CONST_HANDLE hAdapter,
    INOUT_DXGKARG_QUERYDEPENDENTENGINEGROUP pArgs
)
{
    UNREFERENCED_PARAMETER(hAdapter);
    if (pArgs == NULL || pArgs->NodeOrdinal >= 2U || pArgs->EngineOrdinal != 0U) {
        return STATUS_INVALID_PARAMETER;
    }
    /* Node 0 (V3D) and Node 1 (BRCM2716 HEVC) are 100% independent hardware reset domains */
    pArgs->DependentNodeOrdinalMask = (1ULL << pArgs->NodeOrdinal);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7QueryEngineStatus(
    IN_CONST_HANDLE hAdapter,
    INOUT_PDXGKARG_QUERYENGINESTATUS pArgs
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)hAdapter;
    if (ext == NULL || pArgs == NULL || pArgs->NodeOrdinal >= 2U) {
        return STATUS_INVALID_PARAMETER;
    }
    pArgs->EngineStatus.Value = 0;
    if (pArgs->NodeOrdinal == VC7_NODE_HEVC) {
        pArgs->EngineStatus.Responsive = (InterlockedCompareExchange(&ext->Node1EngineHung, 0, 0) == 0) ? 1U : 0U;
    } else {
        pArgs->EngineStatus.Responsive = (InterlockedCompareExchange(&ext->Node0EngineHung, 0, 0) == 0) ? 1U : 0U;
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7ResetEngine(
    IN_CONST_HANDLE hAdapter,
    INOUT_PDXGKARG_RESETENGINE pResetEngine
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)hAdapter;
    if (ext == NULL || pResetEngine == NULL || pResetEngine->NodeOrdinal >= 2U) {
        return STATUS_INVALID_PARAMETER;
    }
    if (pResetEngine->NodeOrdinal == VC7_NODE_HEVC) {
        return Vc7Node1ResetEngine(ext, &pResetEngine->LastAbortedFenceId);
    }
    return Vc7Node0ResetEngine(ext, &pResetEngine->LastAbortedFenceId);
}

_Use_decl_annotations_
static NTSTATUS
Vc7ResetFromTimeout(
    IN_CONST_HANDLE hAdapter
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)hAdapter;
    NTSTATUS st = Vc7Node0ResetEngine(ext, NULL);
    if (ext != NULL && ext->Node1Ready) {
        (VOID)Vc7Node1ResetEngine(ext, NULL);
    }
    return st;
}

_Use_decl_annotations_
static NTSTATUS
Vc7RestartFromTimeout(
    IN_CONST_HANDLE hAdapter
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)hAdapter;
    if (ext != NULL && ext->Started) {
        if (ext->TfuReady && ext->Node0Ready) {
            Vc7Node0EnableHwIrqs(ext);
        }
        if (ext->Node1Ready && ext->HevcContextCount > 0L) {
            Vc7Node1EnableHwIrqs(ext);
        }
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7CalibrateGpuClock(
    IN_CONST_HANDLE hAdapter,
    UINT32 NodeOrdinal,
    UINT32 EngineOrdinal,
    OUT_PDXGKARG_CALIBRATEGPUCLOCK pClockCalibration
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)hAdapter;
    LARGE_INTEGER freq, qpc;
    UNREFERENCED_PARAMETER(NodeOrdinal);
    UNREFERENCED_PARAMETER(EngineOrdinal);

    Vc7TraceSlot(ext, 25, VC7_TRACE_YELLOW);
    if (pClockCalibration == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    qpc = KeQueryPerformanceCounter(&freq);
    pClockCalibration->GpuFrequency    = (freq.QuadPart > 0) ? (ULONGLONG)freq.QuadPart : 54000000ULL;
    pClockCalibration->GpuClockCounter = (ULONGLONG)qpc.QuadPart;
    pClockCalibration->CpuClockCounter = (ULONGLONG)qpc.QuadPart;
    pClockCalibration->Flags.Value     = 0;
    Vc7TraceSlot(ext, 25, VC7_TRACE_GREEN);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static VOID
Vc7SetStablePowerState(
    IN_CONST_HANDLE hAdapter,
    IN_CONST_PDXGKARG_SETSTABLEPOWERSTATE pArgs
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)hAdapter;
    if (ext == NULL || pArgs == NULL) {
        return;
    }
    ext->StablePowerState = pArgs->Enabled ? TRUE : FALSE;
    if (ext->StablePowerState) {
        Vc7GpuClkRequestBoost(ext);
    }
}

_Use_decl_annotations_
static NTSTATUS
Vc7QueryDiagnosticTypesSupport(
    IN_CONST_PVOID MiniportDeviceContext,
    INOUT_PDXGKARG_QUERYDIAGNOSTICTYPESSUPPORT pArgs
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)MiniportDeviceContext;
    if (ext != NULL) {
        ext->LastDdiId = 0x102UL;
    }
    Vc7TraceSlot(ext, 20, VC7_TRACE_YELLOW);
    if (pArgs == NULL) {
        Vc7TraceSlot(ext, 20, VC7_TRACE_RED);
        return STATUS_INVALID_PARAMETER;
    }
    RtlZeroMemory(&pArgs->NoninvasiveTypes, sizeof(pArgs->NoninvasiveTypes));
    RtlZeroMemory(&pArgs->InvasiveTypes, sizeof(pArgs->InvasiveTypes));
    Vc7TraceSlot(ext, 20, VC7_TRACE_GREEN);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7ControlDiagnosticReporting(
    IN_CONST_PVOID MiniportDeviceContext,
    IN_PDXGKARG_CONTROLDIAGNOSTICREPORTING pArgs
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)MiniportDeviceContext;
    UNREFERENCED_PARAMETER(pArgs);
    Vc7TraceSlot(ext, 20, VC7_TRACE_GREEN);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7CollectDiagnosticInfo(
    IN_CONST_PDEVICE_OBJECT PhysicalDeviceObject,
    INOUT_PDXGKARG_COLLECTDIAGNOSTICINFO pCollectDiagnosticInfo
)
{
    UNREFERENCED_PARAMETER(PhysicalDeviceObject);
    if (pCollectDiagnosticInfo != NULL) {
        pCollectDiagnosticInfo->BufferSizeOut = 0;
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7BeginExclusiveAccess(
    IN_CONST_HANDLE hAdapter,
    IN_PDXGKARG_BEGINEXCLUSIVEACCESS pBeginExclusiveAccess
)
{
    UNREFERENCED_PARAMETER(hAdapter);
    UNREFERENCED_PARAMETER(pBeginExclusiveAccess);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7EndExclusiveAccess(
    IN_CONST_HANDLE hAdapter,
    IN_PDXGKARG_ENDEXCLUSIVEACCESS pEndExclusiveAccess
)
{
    UNREFERENCED_PARAMETER(hAdapter);
    UNREFERENCED_PARAMETER(pEndExclusiveAccess);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7FormatHistoryBuffer(
    IN_CONST_HANDLE hContext,
    IN DXGKARG_FORMATHISTORYBUFFER *pFormatData
)
{
    UNREFERENCED_PARAMETER(hContext);
    UNREFERENCED_PARAMETER(pFormatData);
    return STATUS_SUCCESS;
}

/* =========================================================================
 * Full WDDM Display Scanout & Interrupt Control DDIs
 * ========================================================================= */

_Use_decl_annotations_
static NTSTATUS
Vc7SetVidPnSourceAddress(
    IN_CONST_HANDLE hAdapter,
    IN_CONST_PDXGKARG_SETVIDPNSOURCEADDRESS pSetAddr
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)hAdapter;
    ULONG sid;
    ULONGLONG physAddr;
    PHYSICAL_ADDRESS segOffset = { 0 };
    BOOLEAN hasSegOffset = FALSE;

    if (ext == NULL || pSetAddr == NULL || pSetAddr->VidPnSourceId >= VC7_MAX_DISPLAY_TARGETS) {
        return STATUS_INVALID_PARAMETER;
    }

    Vc7TraceSlot(ext, 18, VC7_TRACE_YELLOW);
    sid = pSetAddr->VidPnSourceId;
    if (pSetAddr->PrimarySegment == 1 && ext->LocalVramPhys.QuadPart != 0) {
        ULONGLONG segOff = (ULONGLONG)pSetAddr->PrimaryAddress.QuadPart;
        PVC7_ALLOCATION alloc = (PVC7_ALLOCATION)pSetAddr->hAllocation;
        ULONG effW = (alloc != NULL && alloc->Magic == VC7_ALLOC_PRIV_MAGIC && alloc->Width > 0)
                         ? alloc->Width : ext->Sources[sid].Width;
        ULONG effH = (alloc != NULL && alloc->Magic == VC7_ALLOC_PRIV_MAGIC && alloc->Height > 0)
                         ? alloc->Height : ext->Sources[sid].Height;
        ULONG effP = (alloc != NULL && alloc->Magic == VC7_ALLOC_PRIV_MAGIC && alloc->PitchBytes > 0)
                         ? alloc->PitchBytes
                         : ((effW > 0) ? (effW * 4UL) : ext->Sources[sid].Pitch);
        if (effW > 0 && effH > 0 && !Vc7ValidateSeg1ScanoutBounds(ext, segOff, effW, effH, effP)) {
            Vc7TraceSlot(ext, 18, VC7_TRACE_RED);
            return STATUS_INVALID_PARAMETER;
        }
        physAddr     = (ULONGLONG)ext->LocalVramPhys.QuadPart + segOff;
        segOffset    = pSetAddr->PrimaryAddress;
        hasSegOffset = TRUE;
    } else if (ext->FullWddmMode &&
               pSetAddr->PrimarySegment == 0 &&
               pSetAddr->PrimaryAddress.QuadPart == 0) {
        /* WDDM NULL flip (VidSchiSetFlipDevice / VidSchFlushPresentReferencesAndDisableOverlays):
         * Blank HVS6 plane cleanly and update CurrentPrimarySegOffset to 0 so the next
         * DXGK_INTERRUPT_CRTC_VSYNC notifies PhysicalAddress=0 and unblocks VidSchiFlushPendingFlips. */
        physAddr           = 0ULL;
        segOffset.QuadPart = 0LL;
        hasSegOffset       = TRUE;
    } else if (!ext->FullWddmMode && pSetAddr->PrimaryAddress.QuadPart != 0) {
        physAddr     = (ULONGLONG)pSetAddr->PrimaryAddress.QuadPart;
        segOffset    = pSetAddr->PrimaryAddress;
        hasSegOffset = TRUE;
    } else if (!ext->FullWddmMode && ext->Sources[sid].ScanoutPhys.QuadPart != 0) {
        physAddr = (ULONGLONG)ext->Sources[sid].ScanoutPhys.QuadPart;
    } else {
        Vc7TraceSlot(ext, 18, VC7_TRACE_RED);
        return STATUS_INVALID_PARAMETER;
    }

    {
        BOOLEAN atSafeIrql = (KeGetCurrentIrql() <= DISPATCH_LEVEL) ? TRUE : FALSE;
        BOOLEAN deferHw    = (!atSafeIrql ||
                              InterlockedCompareExchange(&ext->InDxgkDpc, 0L, 0L) != 0L)
                                 ? TRUE
                                 : FALSE;
        KIRQL oldIrql = PASSIVE_LEVEL;

        if (atSafeIrql) {
            KeAcquireSpinLock(&ext->HvsLock, &oldIrql);
        }
        if (hasSegOffset) {
            ext->Sources[sid].CurrentPrimarySegOffset = segOffset;
        }
        ext->Sources[sid].MpoFlipMode         = FALSE;
        ext->Sources[sid].MpoActive           = FALSE;
        ext->Sources[sid].MpoActivePlaneCount = 0UL;
        for (ULONG l = 0UL; l < VC7_MPO_MAX_PLANES; l++) {
            ext->Sources[sid].MpoPlanes[l].Enabled = FALSE;
        }
        ext->Sources[sid].PrimarySurface.PhysAddr = physAddr;
        if (pSetAddr->hAllocation != NULL) {
            PVC7_ALLOCATION alloc = (PVC7_ALLOCATION)pSetAddr->hAllocation;
            if (alloc->Magic == VC7_ALLOC_PRIV_MAGIC && alloc->Width > 0 && alloc->Height > 0) {
                ext->Sources[sid].PrimarySurface.Width      = alloc->Width;
                ext->Sources[sid].PrimarySurface.Height     = alloc->Height;
                ext->Sources[sid].PrimarySurface.PitchBytes = (alloc->PitchBytes > 0) ? alloc->PitchBytes : (alloc->Width * 4UL);
                ext->Sources[sid].PrimarySurface.Format     = alloc->Format;
                ext->Sources[sid].PrimarySurface.Layout     = alloc->Layout;
            }
        }
        __dmb(_ARM64_BARRIER_ISHST);
        if (atSafeIrql) {
            KeReleaseSpinLock(&ext->HvsLock, oldIrql);
        }

        if (deferHw) {
            if ((ext->Targets[0].PoweredOn && (ext->Sources[sid].AttachedTargetMask & 1UL) != 0UL) ||
                (ext->Targets[1].PoweredOn && (ext->Sources[sid].AttachedTargetMask & 2UL) != 0UL)) {
                (VOID)InterlockedOr(&ext->PendingHvsFlipMask, (LONG)(1UL << sid));
                if (InterlockedCompareExchange(&ext->InDxgkDpc, 0L, 0L) == 0L &&
                    ext->Started && !ext->Removing) {
                    (VOID)KeInsertQueueDpc(&ext->HvsFlipDpc, NULL, NULL);
                }
            }
        } else {
            for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
                if ((ext->Sources[sid].AttachedTargetMask & (1UL << t)) != 0 && ext->Targets[t].PoweredOn) {
                    Vc7Hvs6UpdateChannelPlanes(ext, t, sid, !ext->Sources[sid].Visible);
                }
            }
        }
    }

    (VOID)InterlockedIncrement(&ext->PrimaryFlips);
    Vc7TraceSlot(ext, 18, VC7_TRACE_GREEN);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7SetVidPnSourceAddressMpo1(
    IN_CONST_HANDLE hAdapter,
    IN_CONST_PDXGKARG_SETVIDPNSOURCEADDRESSWITHMULTIPLANEOVERLAY pSetMpo
)
{
    DXGKARG_SETVIDPNSOURCEADDRESS legacy;

    if (hAdapter == NULL || pSetMpo == NULL || pSetMpo->VidPnSourceId >= VC7_MAX_DISPLAY_TARGETS) {
        return STATUS_INVALID_PARAMETER;
    }

    RtlZeroMemory(&legacy, sizeof(legacy));
    legacy.VidPnSourceId = pSetMpo->VidPnSourceId;
    legacy.Flags         = pSetMpo->Flags;

    if (pSetMpo->pPlanes != NULL) {
        for (UINT i = 0; i < pSetMpo->PlaneCount; i++) {
            if (pSetMpo->pPlanes[i].Enabled) {
                legacy.PrimarySegment = pSetMpo->pPlanes[i].AllocationSegment;
                legacy.PrimaryAddress = pSetMpo->pPlanes[i].AllocationAddress;
                legacy.hAllocation    = pSetMpo->pPlanes[i].hAllocation;
                break;
            }
        }
    }

    return Vc7SetVidPnSourceAddress(hAdapter, &legacy);
}

_Use_decl_annotations_
static NTSTATUS
Vc7SetVidPnSourceAddressMpo2(
    IN_CONST_HANDLE hAdapter,
    IN_CONST_PDXGKARG_SETVIDPNSOURCEADDRESSWITHMULTIPLANEOVERLAY2 pSetMpo2
)
{
    DXGKARG_SETVIDPNSOURCEADDRESS legacy;

    if (hAdapter == NULL || pSetMpo2 == NULL || pSetMpo2->VidPnSourceId >= VC7_MAX_DISPLAY_TARGETS) {
        return STATUS_INVALID_PARAMETER;
    }

    RtlZeroMemory(&legacy, sizeof(legacy));
    legacy.VidPnSourceId = pSetMpo2->VidPnSourceId;
    legacy.Flags         = pSetMpo2->Flags;

    if (pSetMpo2->pPlanes != NULL) {
        for (UINT i = 0; i < pSetMpo2->PlaneCount; i++) {
            if (pSetMpo2->pPlanes[i].Enabled) {
                legacy.PrimarySegment = pSetMpo2->pPlanes[i].AllocationSegment;
                legacy.PrimaryAddress = pSetMpo2->pPlanes[i].AllocationAddress;
                legacy.hAllocation    = pSetMpo2->pPlanes[i].hAllocation;
                break;
            }
        }
    }

    return Vc7SetVidPnSourceAddress(hAdapter, &legacy);
}

static ULONG
Vc7InferDxgiFormatFromAlloc(
    _In_ const VC7_ALLOCATION *Alloc
)
{
    if (Alloc->DxgiFormat != 0UL) {
        return Alloc->DxgiFormat;
    }
    if ((ULONG)Alloc->Format == 0x32595559UL /* 'YUY2' */) {
        return VC7_DXGI_FMT_YUY2;
    }
    switch (Alloc->Format) {
    case D3DDDIFMT_A2B10G10R10:
        return VC7_DXGI_FMT_R10G10B10A2_UNORM;
    case D3DDDIFMT_A8B8G8R8:
    case D3DDDIFMT_X8B8G8R8:
        return VC7_DXGI_FMT_R8G8B8A8_UNORM;
    case D3DDDIFMT_X8R8G8B8:
        return VC7_DXGI_FMT_B8G8R8X8_UNORM;
    case D3DDDIFMT_A8R8G8B8:
    default:
        return VC7_DXGI_FMT_B8G8R8A8_UNORM;
    }
}

static BOOLEAN
Vc7BuildPlaneDescFromAlloc(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ const VC7_ALLOCATION *Alloc,
    _In_ ULONG SegmentId,
    _In_ ULONGLONG SegOffset,
    _In_ ULONG LayerIndex,
    _In_ ULONGLONG PresentId,
    _In_ const DXGK_MULTIPLANE_OVERLAY_ATTRIBUTES3 *Attrs,
    _In_ BOOLEAN StrictCheck,
    _Out_ PVC7_HVS_PLANE_DESC OutDesc
)
{
    ULONG dxgiFmt;
    ULONG hvsDxgiFmt;
    ULONG effTiling;
    BOOLEAN isYuv;
    BOOLEAN isYuy2;
    BOOLEAN csOk = FALSE;
    ULONG cscSlot;
    ULONGLONG physY;
    ULONGLONG physUV = 0ULL;
    ULONG pitchY, pitchUV = 0UL;
    ULONGLONG reqBytes;

    RtlZeroMemory(OutDesc, sizeof(*OutDesc));
    if (Ext == NULL || Alloc == NULL || Attrs == NULL ||
        Alloc->Magic != VC7_ALLOC_PRIV_MAGIC ||
        Alloc->Width == 0UL || Alloc->Height == 0UL) {
        return FALSE;
    }

    /* HVS6 requires physically contiguous 40-bit AXI memory (Segment 1) */
    if (SegmentId != 1UL || Ext->LocalVramPhys.QuadPart == 0LL ||
        Ext->LocalVramBytes == 0 || SegOffset >= (ULONGLONG)Ext->LocalVramBytes) {
        return FALSE;
    }

    /* HVS6 supports identity + HFlip/VFlip (no hardware 90/270 rotation) */
    if (StrictCheck &&
        Attrs->Rotation != D3DDDI_ROTATION_IDENTITY &&
        (ULONG)Attrs->Rotation != 0UL) {
        return FALSE;
    }

    dxgiFmt    = Vc7InferDxgiFormatFromAlloc(Alloc);
    hvsDxgiFmt = dxgiFmt;
    effTiling  = Alloc->TilingMode;
    isYuy2     = (dxgiFmt == VC7_DXGI_FMT_YUY2) ? TRUE : FALSE;
    isYuv      = (dxgiFmt == VC7_DXGI_FMT_NV12 || dxgiFmt == VC7_DXGI_FMT_P010 || isYuy2) ? TRUE : FALSE;

    if (!isYuv &&
        dxgiFmt != VC7_DXGI_FMT_B8G8R8A8_UNORM &&
        dxgiFmt != VC7_DXGI_FMT_B8G8R8X8_UNORM &&
        dxgiFmt != VC7_DXGI_FMT_B8G8R8A8_UNORM_SRGB &&
        dxgiFmt != VC7_DXGI_FMT_B8G8R8X8_UNORM_SRGB &&
        dxgiFmt != VC7_DXGI_FMT_R8G8B8A8_UNORM &&
        dxgiFmt != VC7_DXGI_FMT_R8G8B8A8_UNORM_SRGB &&
        dxgiFmt != VC7_DXGI_FMT_R10G10B10A2_UNORM) {
        return FALSE;
    }

    if (effTiling != VC7_TILING_RASTER &&
        !((dxgiFmt == VC7_DXGI_FMT_NV12 || dxgiFmt == VC7_DXGI_FMT_P010) &&
          effTiling == VC7_TILING_SAND128)) {
        return FALSE;
    }

    cscSlot = Vc7Hvs6ColorSpaceToCscSlot(Attrs->ColorSpaceType, isYuv, &csOk);
    if (StrictCheck && !csOk) {
        return FALSE;
    }

    physY = (ULONGLONG)Ext->LocalVramPhys.QuadPart + SegOffset;

    if (!isYuv) {
        pitchY   = (Alloc->PitchBytes > 0UL) ? Alloc->PitchBytes : (Alloc->Width * 4UL);
        if (pitchY < (Alloc->Width * 4UL)) {
            return FALSE;
        }
        reqBytes = ((ULONGLONG)(Alloc->Height - 1UL) * (ULONGLONG)pitchY) + ((ULONGLONG)Alloc->Width * 4ULL);
        if (reqBytes > ((ULONGLONG)Ext->LocalVramBytes - SegOffset)) {
            return FALSE;
        }
    } else if (isYuy2) {
        /* BD-06: YUY2 MPO plane scans out via co-located NV12 region at Plane1OffsetBytes */
        ULONG nv12Off   = Alloc->Plane1OffsetBytes;
        ULONG nv12Pitch = (Alloc->Plane1PitchBytes >= Alloc->Width) ? Alloc->Plane1PitchBytes : ((Alloc->Width + 63UL) & ~63UL);
        ULONG evenH     = (Alloc->Height + 1UL) & ~1UL;
        ULONG uvOffRel  = nv12Pitch * evenH;
        if ((Alloc->Width & 1UL) != 0UL || nv12Off == 0UL || (nv12Pitch & 3UL) != 0UL) {
            return FALSE;
        }
        reqBytes = (ULONGLONG)nv12Off + (ULONGLONG)uvOffRel + ((ULONGLONG)nv12Pitch * (ULONGLONG)(evenH >> 1));
        if (reqBytes > ((ULONGLONG)Ext->LocalVramBytes - SegOffset)) {
            return FALSE;
        }
        hvsDxgiFmt = VC7_DXGI_FMT_NV12;
        effTiling  = VC7_TILING_RASTER;
        pitchY     = nv12Pitch;
        pitchUV    = nv12Pitch;
        physY     += (ULONGLONG)nv12Off;
        physUV     = physY + (ULONGLONG)uvOffRel;
    } else {
        /* BD-04: Detect GPU-timeline SAND128 runtime tag on Segment-1 MPO YUV swapchains */
        ULONG rtColH = 0UL, rtUvOff = 0UL, rtUvColH = 0UL;
        if (effTiling == VC7_TILING_RASTER &&
            (ULONG)(Alloc->ModifierCookie >> 32) == VC7_SAND128_TAG_COOKIE_HI &&
            Ext->LocalVramVirt != NULL) {
            ULONGLONG metaOff = (Alloc->ModifierCookie & 0xFFFFFFFFULL) << 12;
            if (metaOff >= 4096ULL &&
                metaOff <= ((ULONGLONG)Ext->LocalVramBytes - SegOffset) &&
                (SegOffset + metaOff + 32ULL) <= (ULONGLONG)Ext->LocalVramBytes) {
                const volatile ULONG *tag =
                    (const volatile ULONG *)((const UCHAR *)Ext->LocalVramVirt + (SIZE_T)(SegOffset + metaOff));
                if (tag[0] == VC7_SAND128_RUNTIME_MAGIC) {
                    ULONG candColH   = tag[1];
                    ULONG candUvOff  = tag[2];
                    ULONG candUvColH = tag[3];
                    ULONG cols = (dxgiFmt == VC7_DXGI_FMT_P010)
                                     ? ((Alloc->Width + 95UL) / 96UL)
                                     : ((Alloc->Width + 127UL) / 128UL);
                    if (candColH >= Alloc->Height && candColH <= 8192UL &&
                        candUvColH >= ((Alloc->Height + 1UL) >> 1) && candUvColH <= 4096UL &&
                        ((ULONGLONG)candUvOff + (ULONGLONG)cols * (ULONGLONG)candUvColH * 128ULL) <= metaOff) {
                        effTiling = VC7_TILING_SAND128;
                        rtColH    = candColH;
                        rtUvOff   = candUvOff;
                        rtUvColH  = candUvColH;
                    }
                }
            }
        }

        if (effTiling == VC7_TILING_SAND128) {
            ULONG uvOff  = (rtUvOff  > 0UL) ? rtUvOff  : Alloc->Plane1OffsetBytes;
            ULONG colH   = (rtColH   > 0UL) ? rtColH   : ((Alloc->PitchBytes > 0UL) ? Alloc->PitchBytes : Alloc->Height);
            ULONG uvColH = (rtUvColH > 0UL) ? rtUvColH : ((Alloc->Plane1PitchBytes > 0UL) ? Alloc->Plane1PitchBytes : (colH >> 1));
            ULONG cols   = (dxgiFmt == VC7_DXGI_FMT_P010)
                               ? ((Alloc->Width + 95UL) / 96UL)
                               : ((Alloc->Width + 127UL) / 128UL);
            if (uvOff == 0UL) {
                uvOff = cols * colH * 128UL;
            }
            reqBytes = (ULONGLONG)uvOff + ((ULONGLONG)cols * (ULONGLONG)uvColH * 128ULL);
            if (colH == 0UL || uvColH == 0UL || reqBytes > ((ULONGLONG)Ext->LocalVramBytes - SegOffset)) {
                return FALSE;
            }
            pitchY  = colH;
            pitchUV = uvColH;
            physUV  = physY + (ULONGLONG)uvOff;
        } else {
            /* Linear NV12 or Linear P010 */
            ULONG bpp   = (dxgiFmt == VC7_DXGI_FMT_P010) ? 2UL : 1UL;
            ULONG uvOff = Alloc->Plane1OffsetBytes;
            pitchY      = (Alloc->PitchBytes > 0UL) ? Alloc->PitchBytes : (Alloc->Width * bpp);
            pitchUV     = (Alloc->Plane1PitchBytes > 0UL) ? Alloc->Plane1PitchBytes : pitchY;
            if (pitchY < (Alloc->Width * bpp) || pitchUV < (Alloc->Width * bpp)) {
                return FALSE;
            }
            if (uvOff == 0UL) {
                uvOff = pitchY * Alloc->Height;
            }
            reqBytes = (ULONGLONG)uvOff + ((ULONGLONG)pitchUV * (ULONGLONG)((Alloc->Height + 1UL) >> 1));
            if (reqBytes > ((ULONGLONG)Ext->LocalVramBytes - SegOffset)) {
                return FALSE;
            }
            physUV = physY + (ULONGLONG)uvOff;
        }
    }

    OutDesc->Enabled    = TRUE;
    OutDesc->LayerIndex = LayerIndex;
    OutDesc->PresentId  = PresentId;
    OutDesc->PhysAddrY  = physY;
    OutDesc->PhysAddrUV = physUV;
    OutDesc->PitchY     = pitchY;
    OutDesc->PitchUV    = pitchUV;
    OutDesc->SurfWidth  = Alloc->Width;
    OutDesc->SurfHeight = Alloc->Height;
    OutDesc->DxgiFormat = hvsDxgiFmt;
    OutDesc->TilingMode = effTiling;
    OutDesc->IsP030     = (hvsDxgiFmt == VC7_DXGI_FMT_P010 && effTiling == VC7_TILING_SAND128) ? TRUE : FALSE;
    OutDesc->SrcRect    = Attrs->SrcRect;
    OutDesc->DstRect    = Attrs->DstRect;
    OutDesc->ClipRect   = Attrs->ClipRect;
    if (!StrictCheck) {
        if (OutDesc->SrcRect.right <= OutDesc->SrcRect.left ||
            OutDesc->SrcRect.bottom <= OutDesc->SrcRect.top) {
            OutDesc->SrcRect.left   = 0;
            OutDesc->SrcRect.top    = 0;
            OutDesc->SrcRect.right  = (LONG)Alloc->Width;
            OutDesc->SrcRect.bottom = (LONG)Alloc->Height;
        }
        if (OutDesc->DstRect.right <= OutDesc->DstRect.left ||
            OutDesc->DstRect.bottom <= OutDesc->DstRect.top) {
            OutDesc->DstRect = OutDesc->SrcRect;
        }
    }
    {
        BOOLEAN hasAlphaChan = (!isYuv &&
                                dxgiFmt != VC7_DXGI_FMT_B8G8R8X8_UNORM &&
                                dxgiFmt != VC7_DXGI_FMT_B8G8R8X8_UNORM_SRGB)
                                   ? TRUE
                                   : FALSE;
        OutDesc->AlphaBlend = (Attrs->Blend.AlphaBlend != 0U && hasAlphaChan) ? TRUE : FALSE;
    }
    OutDesc->HFlip      = (Attrs->Flags.HorizontalFlip != 0U) ? TRUE : FALSE;
    OutDesc->VFlip      = (Attrs->Flags.VerticalFlip != 0U) ? TRUE : FALSE;
    OutDesc->CscSlot    = cscSlot;
    return TRUE;
}

_Use_decl_annotations_
static NTSTATUS
Vc7GetMultiPlaneOverlayCaps(
    IN_CONST_HANDLE hAdapter,
    IN_OUT_PDXGKARG_GETMULTIPLANEOVERLAYCAPS pCaps
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)hAdapter;
    if (ext == NULL || pCaps == NULL || pCaps->VidPnSourceId >= VC7_MAX_DISPLAY_TARGETS) {
        return STATUS_INVALID_PARAMETER;
    }

    pCaps->MaxPlanes                  = VC7_MPO_MAX_PLANES;
    pCaps->MaxRGBPlanes               = VC7_MPO_MAX_RGB_PLANES;
    pCaps->MaxYUVPlanes               = VC7_MPO_MAX_YUV_PLANES;
    pCaps->OverlayCaps.Value          = 0U;
    pCaps->OverlayCaps.VerticalFlip   = 1U;
    pCaps->OverlayCaps.HorizontalFlip = 1U;
    pCaps->OverlayCaps.StretchRGB     = 1U;
    pCaps->OverlayCaps.StretchYUV     = 1U;
    pCaps->OverlayCaps.BilinearFilter = 1U;
    pCaps->OverlayCaps.HighFilter     = 1U;
    pCaps->OverlayCaps.Shared         = 1U;
    pCaps->OverlayCaps.Immediate      = 0U; /* HVS6 LPTRS latches at VSync; pace flips 1:1 with VSync */
    pCaps->MaxStretchFactor           = 4.0f;
    pCaps->MaxShrinkFactor            = 0.125f;
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7GetPostCompositionCaps(
    IN_CONST_HANDLE hAdapter,
    IN_OUT_PDXGKARG_GETPOSTCOMPOSITIONCAPS pCaps
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)hAdapter;
    if (ext == NULL || pCaps == NULL || pCaps->VidPnSourceId >= VC7_MAX_DISPLAY_TARGETS) {
        return STATUS_INVALID_PARAMETER;
    }
    pCaps->MaxStretchFactor = 1.0f;
    pCaps->MaxShrinkFactor  = 1.0f;
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7PostMultiPlaneOverlayPresent(
    IN_CONST_HANDLE hAdapter,
    IN_CONST_PDXGKARG_POSTMULTIPLANEOVERLAYPRESENT pPostPresent
)
{
    UNREFERENCED_PARAMETER(hAdapter);
    UNREFERENCED_PARAMETER(pPostPresent);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7CheckMultiPlaneOverlaySupport3(
    IN_CONST_HANDLE hAdapter,
    IN_OUT_PDXGKARG_CHECKMULTIPLANEOVERLAYSUPPORT3 pCheck
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)hAdapter;
    VC7_HVS_PLANE_DESC perSource[VC7_MAX_DISPLAY_TARGETS][VC7_MPO_MAX_PLANES];
    ULONG perSourceCount[VC7_MAX_DISPLAY_TARGETS] = { 0UL, 0UL };
    ULONG perSourceLayerMask[VC7_MAX_DISPLAY_TARGETS] = { 0UL, 0UL };
    ULONG perSourceMapIdx[VC7_MAX_DISPLAY_TARGETS][VC7_MPO_MAX_PLANES];

    if (ext == NULL || pCheck == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    (VOID)InterlockedIncrement(&ext->MpoCheckCalls);
    pCheck->Supported        = FALSE;
    pCheck->ReturnInfo.Value = 0U;

    if (pCheck->PlaneCount == 0U || pCheck->ppPlanes == NULL) {
        (VOID)InterlockedExchange(&ext->LastMpoRejectInfo, 0x0100L);
        (VOID)InterlockedIncrement(&ext->MpoCheckRejected);
        return STATUS_SUCCESS;
    }

    /* Post-composition scaling/rotation is not performed by HVS6 */
    if (pCheck->PostCompositionCount > 0U && pCheck->ppPostComposition != NULL) {
        for (UINT pc = 0U; pc < pCheck->PostCompositionCount; pc++) {
            const DXGK_MULTIPLANE_OVERLAY_POST_COMPOSITION_WITH_SOURCE *p = pCheck->ppPostComposition[pc];
            if (p != NULL &&
                (p->PostComposition.Rotation != D3DDDI_ROTATION_IDENTITY ||
                 p->PostComposition.Flags.Value != 0U ||
                 (p->PostComposition.SrcRect.right - p->PostComposition.SrcRect.left) !=
                     (p->PostComposition.DstRect.right - p->PostComposition.DstRect.left) ||
                 (p->PostComposition.SrcRect.bottom - p->PostComposition.SrcRect.top) !=
                     (p->PostComposition.DstRect.bottom - p->PostComposition.DstRect.top))) {
                (VOID)InterlockedExchange(&ext->LastMpoRejectInfo, 0x0200L | (LONG)(pc & 0xFFU));
                (VOID)InterlockedIncrement(&ext->MpoCheckRejected);
                return STATUS_SUCCESS;
            }
        }
    }

    RtlZeroMemory(perSource, sizeof(perSource));
    RtlZeroMemory(perSourceMapIdx, sizeof(perSourceMapIdx));

    for (UINT i = 0U; i < pCheck->PlaneCount; i++) {
        const DXGK_MULTIPLANE_OVERLAY_PLANE_WITH_SOURCE2 *pl = pCheck->ppPlanes[i];
        const VC7_ALLOCATION *alloc;
        ULONG sid;
        ULONG layer;

        if (pl == NULL || pl->VidPnSourceId >= VC7_MAX_DISPLAY_TARGETS ||
            pl->LayerIndex >= VC7_MPO_MAX_PLANES ||
            (pl->hAllocation == NULL &&
             !(pCheck->PlaneCount >= 2U && ext->Sources[pl->VidPnSourceId].Active))) {
            pCheck->ReturnInfo.FailingPlane = i & 0xFU;
            (VOID)InterlockedExchange(&ext->LastMpoRejectInfo, 0x0300L | (LONG)(i & 0xFFU));
            (VOID)InterlockedIncrement(&ext->MpoCheckRejected);
            return STATUS_SUCCESS;
        }

        sid   = pl->VidPnSourceId;
        layer = pl->LayerIndex;

        /* Reject duplicate LayerIndex on same source or rotated active VidPN source */
        if ((perSourceLayerMask[sid] & (1UL << layer)) != 0UL ||
            ext->Sources[sid].Rotation != D3DKMDT_VPPR_IDENTITY) {
            pCheck->ReturnInfo.FailingPlane = i & 0xFU;
            (VOID)InterlockedExchange(&ext->LastMpoRejectInfo, 0x0400L | (LONG)(i & 0xFFU));
            (VOID)InterlockedIncrement(&ext->MpoCheckRejected);
            return STATUS_SUCCESS;
        }
        perSourceLayerMask[sid] |= (1UL << layer);

        {
            VC7_ALLOCATION synthPrimary;
            DXGK_MULTIPLANE_OVERLAY_ATTRIBUTES3 synthAttrs;
            const DXGK_MULTIPLANE_OVERLAY_ATTRIBUTES3 *useAttrs = &pl->PlaneAttributes;
            BOOLEAN inSeg1;
            ULONGLONG checkOff;

            if (pl->hAllocation != NULL) {
                BOOLEAN isRgb8Primary;
                BOOLEAN isDesktopPrimary;
                BOOLEAN liveSeg1 = FALSE;
                ULONGLONG liveSegOff = 0ULL;
                alloc = (const VC7_ALLOCATION *)pl->hAllocation;
                Vc7ResolveAllocSeg1Residency(ext, alloc, &liveSeg1, &liveSegOff);
                isRgb8Primary =
                    (alloc->Magic == VC7_ALLOC_PRIV_MAGIC) &&
                    ((alloc->Flags & VC7_ALLOC_FLAG_PRIMARY) != 0UL) &&
                    alloc->DxgiFormat != VC7_DXGI_FMT_NV12 &&
                    alloc->DxgiFormat != VC7_DXGI_FMT_P010 &&
                    alloc->DxgiFormat != VC7_DXGI_FMT_YUY2 &&
                    alloc->DxgiFormat != VC7_DXGI_FMT_R10G10B10A2_UNORM;
                isDesktopPrimary =
                    (alloc->Magic == VC7_ALLOC_PRIV_MAGIC) &&
                    ((alloc->Flags & VC7_ALLOC_FLAG_PRIMARY) != 0UL) &&
                    (((alloc->Flags & VC7_ALLOC_FLAG_VIDEO_MPO) == 0UL) ||
                     (isRgb8Primary && (alloc->Flags & VC7_ALLOC_FLAG_SHARED) == 0UL));
                /* Desktop RGB8 primaries have SupportedReadSegmentSet=0x1U (Segment 1 ONLY);
                 * cross-process DWM opened MPO surfaces resolve live Segment-1 residency via MpoMasterSlots. */
                inSeg1   = (alloc->Magic == VC7_ALLOC_PRIV_MAGIC) &&
                           (liveSeg1 || isDesktopPrimary);
                checkOff = liveSeg1 ? liveSegOff : 0ULL;
            } else {
                /* DWM probes desktop plane with hResource=0 (LayerIndex=0 punch-through or LayerIndex>=1 underlay) */
                RtlZeroMemory(&synthPrimary, sizeof(synthPrimary));
                synthPrimary.Magic            = VC7_ALLOC_PRIV_MAGIC;
                synthPrimary.Flags            = VC7_ALLOC_FLAG_PRIMARY;
                synthPrimary.SegmentId        = 1UL;
                synthPrimary.IsResidentInSeg1 = TRUE;
                synthPrimary.SegmentOffset    = (ULONGLONG)ext->Sources[sid].CurrentPrimarySegOffset.QuadPart;
                if (synthPrimary.SegmentOffset >= (ULONGLONG)ext->LocalVramBytes) {
                    synthPrimary.SegmentOffset = 0ULL;
                }
                synthPrimary.Width      = (ext->Sources[sid].Width > 0UL) ? ext->Sources[sid].Width : 1920UL;
                synthPrimary.Height     = (ext->Sources[sid].Height > 0UL) ? ext->Sources[sid].Height : 1080UL;
                synthPrimary.PitchBytes = (ext->Sources[sid].Pitch >= synthPrimary.Width * 4UL)
                                              ? ext->Sources[sid].Pitch
                                              : (synthPrimary.Width * 4UL);
                synthPrimary.SizeBytes  = (SIZE_T)synthPrimary.PitchBytes * (SIZE_T)synthPrimary.Height;
                synthPrimary.Format     = D3DDDIFMT_A8R8G8B8;
                synthPrimary.DxgiFormat = VC7_DXGI_FMT_B8G8R8A8_UNORM;
                synthPrimary.TilingMode = VC7_TILING_RASTER;
                synthAttrs              = pl->PlaneAttributes;
                if (synthAttrs.SrcRect.right <= synthAttrs.SrcRect.left ||
                    synthAttrs.SrcRect.bottom <= synthAttrs.SrcRect.top) {
                    synthAttrs.SrcRect.left   = 0;
                    synthAttrs.SrcRect.top    = 0;
                    synthAttrs.SrcRect.right  = (LONG)synthPrimary.Width;
                    synthAttrs.SrcRect.bottom = (LONG)synthPrimary.Height;
                }
                if (synthAttrs.DstRect.right <= synthAttrs.DstRect.left ||
                    synthAttrs.DstRect.bottom <= synthAttrs.DstRect.top) {
                    synthAttrs.DstRect = synthAttrs.SrcRect;
                }
                useAttrs                = &synthAttrs;
                alloc                   = &synthPrimary;
                inSeg1                  = TRUE;
                checkOff                = synthPrimary.SegmentOffset;
            }

            if (!inSeg1) {
                /* Non-contiguous Segment 2 or evicted surface: cleanly fall back to WP2 VideoProcessorBlt */
                ULONG diagFlags = (alloc != NULL && alloc->Magic == VC7_ALLOC_PRIV_MAGIC) ? (alloc->Flags & 0xFFUL) : 0xFFUL;
                ULONG diagFmt   = (alloc != NULL && alloc->Magic == VC7_ALLOC_PRIV_MAGIC) ? (alloc->DxgiFormat & 0xFFUL) : 0xFFUL;
                pCheck->ReturnInfo.FailingPlane = i & 0xFU;
                (VOID)InterlockedExchange(
                    &ext->LastMpoRejectInfo,
                    (LONG)((diagFlags << 24) | (diagFmt << 16) | 0x0500UL | ((layer & 0xFUL) << 4) | (i & 0xFU)));
                (VOID)InterlockedIncrement(&ext->MpoCheckRejected);
                return STATUS_SUCCESS;
            }

            if (!Vc7BuildPlaneDescFromAlloc(
                    ext, alloc, 1UL, checkOff, layer, 0ULL,
                    useAttrs, TRUE, &perSource[sid][perSourceCount[sid]])) {
                pCheck->ReturnInfo.FailingPlane = i & 0xFU;
                (VOID)InterlockedExchange(
                    &ext->LastMpoRejectInfo,
                    0x0600L | ((LONG)((ULONG)useAttrs->ColorSpaceType & 0xFFUL) << 16) | (LONG)(i & 0xFFU));
                (VOID)InterlockedIncrement(&ext->MpoCheckRejected);
                return STATUS_SUCCESS;
            }
        }
        perSourceMapIdx[sid][perSourceCount[sid]] = i;
        perSourceCount[sid]++;
    }

    /* Validate combined per-channel and dual-channel HVS6 UPM + LBM + 64-word dlist budgets
     * across every attached target (including Mirror Mode where AttachedTargetMask == 0x3). */
    {
        ULONG combinedHandles = 0UL;
        ULONG combinedUpm     = 0UL;
        ULONG combinedLbm     = 0UL;
        ULONG attachedUnion   = ext->Sources[0].AttachedTargetMask | ext->Sources[1].AttachedTargetMask;
        ULONG maxUpm = (ext->TestUpmBudgetOverride > 0UL)
                           ? ext->TestUpmBudgetOverride
                           : ((ext->HvsUbmSize > 0UL) ? ext->HvsUbmSize : HVS_UBM_WORDS_TOTAL);
        ULONG maxLbm = (ext->TestLbmBudgetOverride > 0UL)
                           ? ext->TestLbmBudgetOverride
                           : ((ext->HvsLbmSize > 0UL) ? ext->HvsLbmSize : 2048UL);

        for (ULONG tid = 0UL; tid < VC7_MAX_DISPLAY_TARGETS; tid++) {
            ULONG sid = VC7_MAX_DISPLAY_TARGETS;
            if ((ext->Sources[0].AttachedTargetMask & (1UL << tid)) != 0UL) {
                sid = 0UL;
            } else if ((ext->Sources[1].AttachedTargetMask & (1UL << tid)) != 0UL) {
                sid = 1UL;
            } else if (attachedUnion == 0UL && tid == 0UL) {
                sid = 0UL;
            } else {
                continue;
            }

            if (perSourceCount[sid] > 0UL) {
                ULONG failLocal = 0UL;
                ULONG chHandles = 0UL, chUpm = 0UL, chLbm = 0UL;
                if (!Vc7Hvs6CheckSingleTargetPlanes(
                        ext, tid, perSource[sid], perSourceCount[sid],
                        &failLocal, &chHandles, &chUpm, &chLbm)) {
                    pCheck->ReturnInfo.FailingPlane = perSourceMapIdx[sid][failLocal] & 0xFU;
                    (VOID)InterlockedExchange(&ext->LastMpoRejectInfo, 0x0700L | (LONG)(failLocal & 0xFFUL));
                    (VOID)InterlockedIncrement(&ext->MpoCheckRejected);
                    return STATUS_SUCCESS;
                }
                combinedHandles += chHandles;
                combinedUpm     += chUpm;
                combinedLbm     += chLbm;
            } else if (ext->Targets[tid].PoweredOn) {
                combinedHandles += ext->Targets[tid].ActiveUpmHandles;
                combinedUpm     += ext->Targets[tid].ActiveUpmWords;
                combinedLbm     += ext->Targets[tid].ActiveLbmWords;
            }
        }

        /* Also validate any unattached source explicitly included in pCheck->ppPlanes */
        for (ULONG sid = 0UL; sid < VC7_MAX_DISPLAY_TARGETS; sid++) {
            if (perSourceCount[sid] > 0UL && ext->Sources[sid].AttachedTargetMask == 0UL &&
                !(attachedUnion == 0UL && sid == 0UL)) {
                ULONG failLocal = 0UL;
                ULONG chHandles = 0UL, chUpm = 0UL, chLbm = 0UL;
                if (!Vc7Hvs6CheckSingleTargetPlanes(
                        ext, sid, perSource[sid], perSourceCount[sid],
                        &failLocal, &chHandles, &chUpm, &chLbm)) {
                    pCheck->ReturnInfo.FailingPlane = perSourceMapIdx[sid][failLocal] & 0xFU;
                    (VOID)InterlockedIncrement(&ext->MpoCheckRejected);
                    return STATUS_SUCCESS;
                }
                combinedHandles += chHandles;
                combinedUpm     += chUpm;
                combinedLbm     += chLbm;
            }
        }

        if (combinedHandles > HVS_UPM_HANDLES_MAX ||
            combinedUpm > maxUpm ||
            combinedLbm > maxLbm) {
            pCheck->ReturnInfo.FailingPlane = (pCheck->PlaneCount - 1U) & 0xFU;
            (VOID)InterlockedExchange(&ext->LastMpoRejectInfo, 0x0800L);
            (VOID)InterlockedIncrement(&ext->MpoCheckRejected);
            return STATUS_SUCCESS;
        }
    }

    pCheck->Supported = TRUE;
    return STATUS_SUCCESS;
}

/*
 * 100% DIRQL-safe (zero paged code/pool, <= 15 us ISR / <= 50 us DPC) HVS6 MPO3 flip.
 * Updates only the LayerIndex slots present in ppPlanes (preserving untouched active layers
 * on independent plane flips), validates Segment 1 physical bounds, and defers dlist SRAM
 * programming to HighImportance HvsFlipDpc.
 */
_Use_decl_annotations_
static NTSTATUS
Vc7SetVidPnSourceAddressMpo3(
    IN_CONST_HANDLE hAdapter,
    IN_OUT_PDXGKARG_SETVIDPNSOURCEADDRESSWITHMULTIPLANEOVERLAY3 pSetMpo3
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)hAdapter;
    PVC7_SOURCE_STATE src;
    ULONG sid;
    VC7_HVS_PLANE_DESC staged[VC7_MPO_MAX_PLANES];
    BOOLEAN touched[VC7_MPO_MAX_PLANES] = { FALSE, FALSE, FALSE };
    ULONGLONG stagedPresentId[VC7_MPO_MAX_PLANES] = { 0ULL, 0ULL, 0ULL };
    BOOLEAN hasLayer0SegOff = FALSE;
    PHYSICAL_ADDRESS layer0SegOff = { 0 };
    ULONGLONG layer0Phys = 0ULL;
    ULONG activeCount = 0UL;

    if (ext == NULL || pSetMpo3 == NULL || pSetMpo3->VidPnSourceId >= VC7_MAX_DISPLAY_TARGETS) {
        return STATUS_INVALID_PARAMETER;
    }

    pSetMpo3->OutputFlags.Value = 0U;
    sid = pSetMpo3->VidPnSourceId;
    src = &ext->Sources[sid];

    if (pSetMpo3->PlaneCount == 0U || pSetMpo3->ppPlanes == NULL) {
        return STATUS_SUCCESS;
    }

    for (UINT i = 0U; i < pSetMpo3->PlaneCount; i++) {
        DXGK_MULTIPLANE_OVERLAY_PLANE3 *plane = pSetMpo3->ppPlanes[i];
        ULONG layer;

        if (plane == NULL) {
            return STATUS_INVALID_PARAMETER;
        }
        plane->OutputFlags.Value = 0U;
        layer = plane->LayerIndex;
        if (layer >= VC7_MPO_MAX_PLANES) {
            return STATUS_INVALID_PARAMETER;
        }

        touched[layer]         = TRUE;
        stagedPresentId[layer] = plane->PresentId;

        if (!plane->InputFlags.Enabled) {
            RtlZeroMemory(&staged[layer], sizeof(staged[layer]));
            staged[layer].Enabled    = FALSE;
            staged[layer].LayerIndex = layer;
            staged[layer].PresentId  = plane->PresentId;
            if (layer == 0UL) {
                hasLayer0SegOff       = TRUE;
                layer0SegOff.QuadPart = 0LL;
                layer0Phys            = 0ULL;
            }
            continue;
        }

        if (plane->ContextCount == 0U ||
            plane->ppContextData == NULL ||
            plane->ppContextData[0] == NULL ||
            plane->ppContextData[0]->hAllocation == NULL) {
            if (src->Active && ext->LocalVramPhys.QuadPart != 0LL) {
                VC7_ALLOCATION synthPrimary;
                ULONGLONG curOff = (ULONGLONG)src->CurrentPrimarySegOffset.QuadPart;
                if (curOff >= (ULONGLONG)ext->LocalVramBytes) {
                    curOff = 0ULL;
                }
                RtlZeroMemory(&synthPrimary, sizeof(synthPrimary));
                synthPrimary.Magic            = VC7_ALLOC_PRIV_MAGIC;
                synthPrimary.Flags            = VC7_ALLOC_FLAG_PRIMARY;
                synthPrimary.SegmentId        = 1UL;
                synthPrimary.IsResidentInSeg1 = TRUE;
                synthPrimary.SegmentOffset    = curOff;
                synthPrimary.Width            = (src->Width > 0UL) ? src->Width : 1920UL;
                synthPrimary.Height           = (src->Height > 0UL) ? src->Height : 1080UL;
                synthPrimary.PitchBytes       = (src->Pitch >= synthPrimary.Width * 4UL)
                                                    ? src->Pitch
                                                    : (synthPrimary.Width * 4UL);
                synthPrimary.SizeBytes        = (SIZE_T)synthPrimary.PitchBytes * (SIZE_T)synthPrimary.Height;
                synthPrimary.Format           = D3DDDIFMT_A8R8G8B8;
                synthPrimary.DxgiFormat       = VC7_DXGI_FMT_B8G8R8A8_UNORM;
                synthPrimary.TilingMode       = VC7_TILING_RASTER;
                if (!Vc7BuildPlaneDescFromAlloc(
                        ext, &synthPrimary, 1UL, curOff,
                        layer, plane->PresentId, &plane->PlaneAttributes,
                        FALSE, &staged[layer])) {
                    return STATUS_INVALID_PARAMETER;
                }
                if (layer == 0UL) {
                    hasLayer0SegOff       = TRUE;
                    layer0SegOff.QuadPart = (LONGLONG)curOff;
                    layer0Phys            = staged[0].PhysAddrY;
                }
                continue;
            }
            return STATUS_INVALID_PARAMETER;
        }

        {
            const DXGK_PRIMARYCONTEXTDATA *cd = plane->ppContextData[0];
            const VC7_ALLOCATION *alloc = (const VC7_ALLOCATION *)cd->hAllocation;
            BOOLEAN cachedAlloc = FALSE;
            ULONG effSegId;
            ULONGLONG effSegOff;

            if (alloc == NULL || alloc->Magic != VC7_ALLOC_PRIV_MAGIC) {
                return STATUS_INVALID_PARAMETER;
            }
            /* On GpuMmu adapters, DXGK_PRIMARYCONTEXTDATA is a union of {SegmentId, SegmentAddress}
             * and {MmuId, VirtualAddress}: GpuMmu-mapped Segment 1 MPO surfaces arrive with MmuId==0.
             * Resolve physical Segment 1 residency and byte offset from DXGK_OPERATION_NOTIFY_RESIDENCY. */
            {
                BOOLEAN liveSeg1 = FALSE;
                ULONGLONG liveSegOff = 0ULL;
                Vc7ResolveAllocSeg1Residency(ext, alloc, &liveSeg1, &liveSegOff);
                effSegId  = (liveSeg1 || cd->SegmentId == 1U) ? 1UL : (ULONG)cd->SegmentId;
                effSegOff = liveSeg1 ? liveSegOff : (ULONGLONG)cd->SegmentAddress.QuadPart;
            }

            for (ULONG s = 0UL; s < VC7_RECENT_CTX_SLOTS; s++) {
                if (ext->RecentMpoAlloc[s] == (PVOID)alloc) {
                    cachedAlloc = TRUE;
                    break;
                }
            }
            if (!cachedAlloc) {
                ULONG slot = (ULONG)InterlockedIncrement(&ext->RecentMpoAllocCursor) & (VC7_RECENT_CTX_SLOTS - 1UL);
                (VOID)InterlockedExchangePointer(&ext->RecentMpoAlloc[slot], (PVOID)alloc);
            }
            if (!Vc7BuildPlaneDescFromAlloc(
                    ext, alloc, effSegId, effSegOff,
                    layer, plane->PresentId, &plane->PlaneAttributes,
                    FALSE, &staged[layer])) {
                return STATUS_INVALID_PARAMETER;
            }
            if (layer == 0UL) {
                hasLayer0SegOff          = TRUE;
                layer0SegOff.QuadPart    = (LONGLONG)effSegOff;
                layer0Phys               = staged[layer].PhysAddrY;
            }
        }
    }

    /* Commit staged layer deltas atomically under HvsLock when <= DISPATCH_LEVEL, and write
     * HVS6 LPTRS immediately whenever not inside Vc7DpcRoutine (avoiding deferred flip lag). */
    {
        BOOLEAN atSafeIrql = (KeGetCurrentIrql() <= DISPATCH_LEVEL) ? TRUE : FALSE;
        BOOLEAN deferHw    = (!atSafeIrql ||
                              InterlockedCompareExchange(&ext->InDxgkDpc, 0L, 0L) != 0L)
                                 ? TRUE
                                 : FALSE;
        KIRQL oldIrql = PASSIVE_LEVEL;
        if (atSafeIrql) {
            KeAcquireSpinLock(&ext->HvsLock, &oldIrql);
        }

        for (ULONG l = 0UL; l < VC7_MPO_MAX_PLANES; l++) {
            if (touched[l]) {
                src->MpoPlanes[l]        = staged[l];
                src->MpoLastPresentId[l] = stagedPresentId[l];
                src->MpoLayerSeen[l]     = TRUE;
            }
            if (src->MpoPlanes[l].Enabled) {
                activeCount++;
            }
        }
        src->MpoFlipMode         = TRUE;
        src->MpoActive           = TRUE;
        src->MpoActivePlaneCount = activeCount;
        if (hasLayer0SegOff) {
            src->CurrentPrimarySegOffset = layer0SegOff;
            src->PrimarySurface.PhysAddr = layer0Phys;
            if (staged[0].Enabled) {
                src->PrimarySurface.Width      = staged[0].SurfWidth;
                src->PrimarySurface.Height     = staged[0].SurfHeight;
                src->PrimarySurface.PitchBytes = staged[0].PitchY;
            }
        }
        __dmb(_ARM64_BARRIER_ISHST);

        if (atSafeIrql) {
            KeReleaseSpinLock(&ext->HvsLock, oldIrql);
        }

        if (!deferHw && InterlockedCompareExchange(&ext->InDxgkDpc, 0L, 0L) == 0L) {
            for (ULONG t = 0UL; t < VC7_MAX_DISPLAY_TARGETS; t++) {
                if ((src->AttachedTargetMask & (1UL << t)) != 0UL && ext->Targets[t].PoweredOn) {
                    Vc7Hvs6UpdateChannelPlanes(ext, t, sid, !src->Visible);
                }
            }
        } else {
            if ((ext->Targets[0].PoweredOn && (src->AttachedTargetMask & 1UL) != 0UL) ||
                (ext->Targets[1].PoweredOn && (src->AttachedTargetMask & 2UL) != 0UL)) {
                (VOID)InterlockedOr(&ext->PendingHvsFlipMask, (LONG)(1UL << sid));
                if (InterlockedCompareExchange(&ext->InDxgkDpc, 0L, 0L) == 0L &&
                    ext->Started && !ext->Removing) {
                    (VOID)KeInsertQueueDpc(&ext->HvsFlipDpc, NULL, NULL);
                }
            }
        }
    }

    (VOID)InterlockedIncrement(&ext->MpoFlips);
    (VOID)InterlockedIncrement(&ext->PrimaryFlips);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7ControlInterrupt2(
    IN_CONST_HANDLE hAdapter,
    IN_CONST_DXGKARG_CONTROLINTERRUPT2 InterruptControl
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)hAdapter;
    BOOLEAN enable;

    if (ext == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    Vc7TraceSlot(ext, 19, VC7_TRACE_YELLOW);
    if (InterruptControl.InterruptType == DXGK_INTERRUPT_CRTC_VSYNC ||
        InterruptControl.InterruptType == DXGK_INTERRUPT_DISPLAYONLY_VSYNC ||
        InterruptControl.InterruptType == DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY ||
        InterruptControl.InterruptType == DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2) {
        enable = (InterruptControl.CrtcVsyncState == DXGK_VSYNC_ENABLE) ? TRUE : FALSE;
        ext->OsVsyncSourceEnabled[0] = enable;
        ext->OsVsyncSourceEnabled[1] = enable;
        Vc7RecomputeDesiredVsync(ext);
        if (KeGetCurrentIrql() >= DISPATCH_LEVEL ||
            (ext->FullWddmMode && ext->Started && !ext->Removing)) {
            (VOID)InterlockedExchange(&ext->PendingPvIrqSync, 1L);
            if (InterlockedCompareExchange(&ext->InDxgkDpc, 0L, 0L) == 0L &&
                ext->Started && !ext->Removing) {
                (VOID)KeInsertQueueDpc(&ext->HvsFlipDpc, NULL, NULL);
            }
        } else {
            Vc7SyncVsyncHwAndTimer(ext);
            if (InterlockedExchange(&ext->DeferNode0Kick, 0L) != 0L && ext->Node0Ready) {
                (VOID)KeInsertQueueDpc(&ext->Node0Dpc, NULL, NULL);
            }
        }
    }
    Vc7TraceSlot(ext, 19, VC7_TRACE_GREEN);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7ControlInterrupt3(
    IN_CONST_HANDLE hAdapter,
    IN_CONST_PDXGKARG_CONTROLINTERRUPT3 InterruptControl
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)hAdapter;
    BOOLEAN enable;

    if (ext == NULL || InterruptControl == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    Vc7TraceSlot(ext, 19, VC7_TRACE_YELLOW);
    if (InterruptControl->InterruptType == DXGK_INTERRUPT_CRTC_VSYNC ||
        InterruptControl->InterruptType == DXGK_INTERRUPT_DISPLAYONLY_VSYNC ||
        InterruptControl->InterruptType == DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY ||
        InterruptControl->InterruptType == DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2) {
        BOOLEAN deferSync;
        enable = (InterruptControl->CrtcVsyncState == DXGK_VSYNC_ENABLE) ? TRUE : FALSE;
        deferSync = (KeGetCurrentIrql() >= DISPATCH_LEVEL ||
                     (ext->FullWddmMode && ext->Started && !ext->Removing));
        if (InterruptControl->VidPnSourceId < VC7_MAX_DISPLAY_TARGETS) {
            ext->OsVsyncSourceEnabled[InterruptControl->VidPnSourceId] = enable;
        } else {
            ext->OsVsyncSourceEnabled[0] = enable;
            ext->OsVsyncSourceEnabled[1] = enable;
        }
        Vc7RecomputeDesiredVsync(ext);
        if (deferSync) {
            (VOID)InterlockedExchange(&ext->PendingPvIrqSync, 1L);
            if (InterlockedCompareExchange(&ext->InDxgkDpc, 0L, 0L) == 0L &&
                ext->Started && !ext->Removing) {
                (VOID)KeInsertQueueDpc(&ext->HvsFlipDpc, NULL, NULL);
            }
        } else {
            Vc7SyncVsyncHwAndTimer(ext);
            if (InterlockedExchange(&ext->DeferNode0Kick, 0L) != 0L && ext->Node0Ready) {
                (VOID)KeInsertQueueDpc(&ext->Node0Dpc, NULL, NULL);
            }
        }
    }
    Vc7TraceSlot(ext, 19, VC7_TRACE_GREEN);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7RecommendVidPnTopology(
    IN_CONST_HANDLE hAdapter,
    IN_CONST_PDXGKARG_RECOMMENDVIDPNTOPOLOGY_CONST pArgs
)
{
    UNREFERENCED_PARAMETER(hAdapter);
    UNREFERENCED_PARAMETER(pArgs);
    return STATUS_GRAPHICS_NO_RECOMMENDED_VIDPN_TOPOLOGY;
}

_Use_decl_annotations_
static NTSTATUS
Vc7UpdateMonitorLinkInfo(
    IN_CONST_HANDLE hAdapter,
    INOUT_PDXGKARG_UPDATEMONITORLINKINFO pUpdateMonitorLinkInfoArg
)
{
    UNREFERENCED_PARAMETER(hAdapter);
    if (pUpdateMonitorLinkInfoArg == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    pUpdateMonitorLinkInfoArg->MonitorLinkInfo.Capabilities.Value     = 0;
    pUpdateMonitorLinkInfoArg->MonitorLinkInfo.DitheringSupport.Value = 0;
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7StopCapture(
    IN_CONST_HANDLE hAdapter,
    IN_CONST_PDXGKARG_STOPCAPTURE pStopCapture
)
{
    UNREFERENCED_PARAMETER(hAdapter);
    UNREFERENCED_PARAMETER(pStopCapture);
    return STATUS_SUCCESS;
}

/* =========================================================================
 * Full WDDM 2.7 Initialization & Unified DriverEntry Dispatcher
 * ========================================================================= */

static NTSTATUS
Vc7InitializeFullWddm(
    _In_ PDRIVER_OBJECT DriverObject,
    _In_ PUNICODE_STRING RegistryPath
)
{
    DRIVER_INITIALIZATION_DATA initData;

    RtlZeroMemory(&initData, sizeof(initData));
    initData.Version                                       = DXGKDDI_INTERFACE_VERSION_WDDM2_7;

    /* Shared PnP, Display, VidPN, Cursor, Child, Power, Escape & BSOD SystemDisplay core */
    initData.DxgkDdiAddDevice                              = Vc7AddDevice;
    initData.DxgkDdiStartDevice                            = Vc7StartDevice;
    initData.DxgkDdiStopDevice                             = Vc7StopDevice;
    initData.DxgkDdiRemoveDevice                           = Vc7RemoveDevice;
    initData.DxgkDdiDispatchIoRequest                      = Vc7DispatchIoRequest;
    initData.DxgkDdiInterruptRoutine                       = Vc7InterruptRoutine;
    initData.DxgkDdiDpcRoutine                             = Vc7DpcRoutine;
    initData.DxgkDdiQueryChildRelations                    = Vc7QueryChildRelations;
    initData.DxgkDdiQueryChildStatus                       = Vc7QueryChildStatus;
    initData.DxgkDdiQueryDeviceDescriptor                  = Vc7QueryDeviceDescriptor;
    initData.DxgkDdiSetPowerState                          = Vc7SetPowerState;
    initData.DxgkDdiNotifyAcpiEvent                        = Vc7NotifyAcpiEvent;
    initData.DxgkDdiResetDevice                            = Vc7ResetDevice;
    initData.DxgkDdiUnload                                 = Vc7Unload;
    initData.DxgkDdiQueryInterface                         = Vc7QueryInterface;
    initData.DxgkDdiControlEtwLogging                      = Vc7ControlEtwLogging;
    initData.DxgkDdiSetPalette                             = Vc7SetPalette;
    initData.DxgkDdiSetPointerPosition                     = Vc7SetPointerPosition;
    initData.DxgkDdiSetPointerShape                        = Vc7SetPointerShape;
    initData.DxgkDdiEscape                                 = Vc7Escape;
    initData.DxgkDdiCollectDbgInfo                         = Vc7CollectDbgInfo;
    initData.DxgkDdiIsSupportedVidPn                       = Vc7IsSupportedVidPn;
    initData.DxgkDdiRecommendFunctionalVidPn               = Vc7RecommendFunctionalVidPn;
    initData.DxgkDdiEnumVidPnCofuncModality                = Vc7EnumVidPnCofuncModality;
    initData.DxgkDdiSetVidPnSourceVisibility               = Vc7SetVidPnSourceVisibility;
    initData.DxgkDdiCommitVidPn                            = Vc7CommitVidPn;
    initData.DxgkDdiUpdateActiveVidPnPresentPath           = Vc7UpdateActiveVidPnPresentPath;
    initData.DxgkDdiRecommendMonitorModes                  = Vc7RecommendMonitorModes;
    initData.DxgkDdiRecommendVidPnTopology                 = Vc7RecommendVidPnTopology;
    initData.DxgkDdiUpdateMonitorLinkInfo                  = Vc7UpdateMonitorLinkInfo;
    initData.DxgkDdiGetScanLine                            = Vc7GetScanLine;
    initData.DxgkDdiStopCapture                            = Vc7StopCapture;
    initData.DxgkDdiQueryVidPnHWCapability                 = Vc7QueryVidPnHwCapability;
    initData.DxgkDdiStopDeviceAndReleasePostDisplayOwnership = Vc7StopDeviceAndReleasePostDisplayOwnership;
    initData.DxgkDdiSystemDisplayEnable                    = Vc7SystemDisplayEnable;
    initData.DxgkDdiSystemDisplayWrite                     = Vc7SystemDisplayWrite;
    initData.DxgkDdiGetChildContainerId                    = Vc7GetChildContainerId;
    initData.DxgkDdiNotifySurpriseRemoval                  = Vc7NotifySurpriseRemoval;

    /* Full WDDM 2.7 (HwSchMode = 0) Display + VidMm + VidSch + GpuMmu + Node 0 + TDR DDIs */
    initData.DxgkDdiQueryAdapterInfo                       = Vc7QueryAdapterInfoFull;
    initData.DxgkDdiCreateDevice                           = Vc7CreateDevice;
    initData.DxgkDdiDestroyDevice                          = Vc7DestroyDevice;
    initData.DxgkDdiCreateAllocation                       = Vc7CreateAllocation;
    initData.DxgkDdiDestroyAllocation                      = Vc7DestroyAllocation;
    initData.DxgkDdiDescribeAllocation                     = Vc7DescribeAllocation;
    initData.DxgkDdiGetStandardAllocationDriverData        = Vc7GetStandardAllocationDriverData;
    initData.DxgkDdiOpenAllocation                         = Vc7OpenAllocation;
    initData.DxgkDdiCloseAllocation                        = Vc7CloseAllocation;
    initData.DxgkDdiAcquireSwizzlingRange                  = Vc7AcquireSwizzlingRange;
    initData.DxgkDdiReleaseSwizzlingRange                  = Vc7ReleaseSwizzlingRange;
    initData.DxgkDdiPatch                                  = Vc7Patch;
    initData.DxgkDdiSubmitCommand                          = Vc7SubmitCommandLegacy;
    initData.DxgkDdiSubmitCommandVirtual                   = Vc7SubmitCommandVirtual;
    initData.DxgkDdiValidateSubmitCommand                  = Vc7ValidateSubmitCommand;
    initData.DxgkDdiPreemptCommand                         = Vc7PreemptCommand;
    initData.DxgkDdiCancelCommand                          = Vc7CancelCommand;
    initData.DxgkDdiBuildPagingBuffer                      = Vc7BuildPagingBuffer;
    initData.DxgkDdiSignalMonitoredFence                   = Vc7SignalMonitoredFence;
    initData.DxgkDdiQueryCurrentFence                      = Vc7QueryCurrentFence;
    initData.DxgkDdiRender                                 = Vc7Render;
    initData.DxgkDdiRenderKm                               = Vc7RenderKm;
    initData.DxgkDdiRenderGdi                              = Vc7RenderGdi;
    initData.DxgkDdiPresent                                = Vc7Present;
    initData.DxgkDdiCreateContext                          = Vc7CreateContext;
    initData.DxgkDdiDestroyContext                         = Vc7DestroyContext;
    initData.DxgkDdiCreateProcess                          = Vc7CreateProcess;
    initData.DxgkDdiDestroyProcess                         = Vc7DestroyProcess;
    initData.DxgkDdiGetRootPageTableSize                   = Vc7GetRootPageTableSize;
    initData.DxgkDdiSetRootPageTable                       = Vc7SetRootPageTable;
    initData.DxgkDdiSetVidPnSourceAddress                  = Vc7SetVidPnSourceAddress;
    initData.DxgkDdiSetVidPnSourceAddressWithMultiPlaneOverlay  = Vc7SetVidPnSourceAddressMpo1;
    initData.DxgkDdiSetVidPnSourceAddressWithMultiPlaneOverlay2 = Vc7SetVidPnSourceAddressMpo2;
    initData.DxgkDdiSetVidPnSourceAddressWithMultiPlaneOverlay3 = Vc7SetVidPnSourceAddressMpo3;
    initData.DxgkDdiCheckMultiPlaneOverlaySupport3              = Vc7CheckMultiPlaneOverlaySupport3;
    initData.DxgkDdiGetMultiPlaneOverlayCaps                    = Vc7GetMultiPlaneOverlayCaps;
    initData.DxgkDdiGetPostCompositionCaps                      = Vc7GetPostCompositionCaps;
    initData.DxgkDdiPostMultiPlaneOverlayPresent                = Vc7PostMultiPlaneOverlayPresent;
    initData.DxgkDdiControlInterrupt                       = Vc7ControlInterrupt;
    initData.DxgkDdiControlInterrupt2                      = Vc7ControlInterrupt2;
    initData.DxgkDdiControlInterrupt3                      = Vc7ControlInterrupt3;
    initData.DxgkDdiGetNodeMetadata                        = Vc7GetNodeMetadata;
    initData.DxgkDdiCalibrateGpuClock                      = Vc7CalibrateGpuClock;
    initData.DxgkDdiSetStablePowerState                    = Vc7SetStablePowerState;
    initData.DxgkDdiFormatHistoryBuffer                    = Vc7FormatHistoryBuffer;
    initData.DxgkDdiQueryDependentEngineGroup              = Vc7QueryDependentEngineGroup;
    initData.DxgkDdiQueryEngineStatus                      = Vc7QueryEngineStatus;
    initData.DxgkDdiResetEngine                            = Vc7ResetEngine;
    initData.DxgkDdiResetFromTimeout                       = Vc7ResetFromTimeout;
    initData.DxgkDdiRestartFromTimeout                     = Vc7RestartFromTimeout;
    initData.DxgkDdiQueryDiagnosticTypesSupport            = Vc7QueryDiagnosticTypesSupport;
    initData.DxgkDdiControlDiagnosticReporting             = Vc7ControlDiagnosticReporting;
    initData.DxgkDdiCollectDiagnosticInfo                  = Vc7CollectDiagnosticInfo;
    initData.DxgkDdiBeginExclusiveAccess                   = Vc7BeginExclusiveAccess;
    initData.DxgkDdiEndExclusiveAccess                     = Vc7EndExclusiveAccess;

    return DxgkInitialize(DriverObject, RegistryPath, &initData);
}

DRIVER_INITIALIZE DriverEntry;

_Use_decl_annotations_
NTSTATUS
DriverEntry(
    PDRIVER_OBJECT DriverObject,
    PUNICODE_STRING RegistryPath
)
{
    ULONG wddmMode;
    if (DriverObject != NULL) {
        g_Vc7DriverObject    = DriverObject;
        g_Vc7DriverImageBase = (ULONG_PTR)DriverObject->DriverStart;
    }
    wddmMode = Vc7ReadServiceParamDword(L"WddmMode", 1UL);
    if (wddmMode != 0UL) {
        return Vc7InitializeFullWddm(DriverObject, RegistryPath);
    }
    return Vc7InitializeKmdod(DriverObject, RegistryPath);
}
