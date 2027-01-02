/*
 * RasPutWin - WDDM 2.7 Node 1 (BRCM2716 Stateless 4Kp60 HEVC Decoder) Engine (vc7_node1_hevc.c)
 *
 * Strictly clean-room Room B implementation derived solely from:
 *   - docs/blueprints/BCM2712_VIDEO_HW_SPEC.md Section 2 (BRCM2716 & HEVC_INTC)
 *   - ITU-T Rec. H.265 (08/2021) Section 9.3.2.2 CABAC initialization tables
 *   - WDK 10.0.26100.0 WDDM 2.7 DDI contracts
 *
 * Implements:
 *   - Lazy per-slice 38-bit (<= 0x3FFFFFFFFF, preferring >= 4 GB) contiguous SAND128 DPB pool
 *     (0 B boot carveout, 100% freed in DestroyAllocation) + Node 0 PTE bind helper
 *   - Lazy Phase-1 PU/COEFF contiguous scratch ring (32 MB initial -> 64 MB auto-grow on overflow)
 *     + contiguous Command-FIFO (256 KB) & Bitstream staging (4 MB -> 16 MB), freed when last Node 1 ctx closes
 *   - Single-copy TOCTOU-free VC7_HEVC_PIC_DESC & slice/ref/allocation validation (0 Event 494)
 *   - Two-phase GIC 130 (Vc7IrqHevc) state machine (Phase-1 CABAC DMA -> Phase-2 SAND128/ColMV)
 *   - Dynamic RPI_CLK_ID_HEVC (11) turbo boost on active -> 250 ms idle downclock (gated off on StopDevice)
 *   - Granular Node 1 TDR reset independent of Node 0 (V3D 7.1.6) and HVS6 display scanout
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 */

#include "vc7km.h"

#define VC7_HEVC_CLK_IDLE_TICK_100NS    (-2500000LL) /* 250 ms one-shot idle downclock */

#define VC7_HEVC_WORK_CLK_BOOST         0x01L
#define VC7_HEVC_WORK_CLK_DROP          0x02L
#define VC7_HEVC_WORK_GROW_SCRATCH      0x04L
#define VC7_HEVC_WORK_GROW_BITSTREAM    0x08L
#define VC7_HEVC_WORK_PREPARE_JOB       0x10L

/* =========================================================================
 * ITU-T Rec. H.265 (08/2021) Section 9.3.2.2 CABAC Context Init Tables
 * Ordered strictly per BCM2712_VIDEO_HW_SPEC.md Section 2.5A (154 bytes)
 * initType: 0 = I-slice, 1 = P-slice (or B w/ cabac_init), 2 = B-slice (or P w/ cabac_init)
 * ========================================================================= */
static const UCHAR g_HevcCabacInit[3][HEVC_P1_SRAM_CABAC_BYTES] = {
    /* initType = 0 (I-slice) */
    {
        /* 0..1: sao_merge, sao_type_idx */
        153, 200,
        /* 2..4: split_cu_flag[0..2] */
        139, 141, 157,
        /* 5..7: cu_skip_flag[0..2] */
        154, 154, 154,
        /* 8: cu_transquant_bypass_flag */
        154,
        /* 9: pred_mode_flag */
        154,
        /* 10..13: part_mode[0..3] */
        184, 154, 154, 154,
        /* 14: prev_intra_luma_pred_flag */
        184,
        /* 15: intra_chroma_pred_mode */
        63,
        /* 16..17: merge_flag, merge_idx */
        154, 154,
        /* 18..22: inter_pred_idc[0..4] */
        154, 154, 154, 154, 154,
        /* 23..24: ref_idx_l0/l1[0..1] */
        154, 154,
        /* 25: mvp_l0/l1_flag */
        154,
        /* 26..27: abs_mvd_greater0/1_flag */
        154, 154,
        /* 28: rqt_root_cbf */
        154,
        /* 29..31: split_transform_flag[0..2] */
        153, 138, 138,
        /* 32..33: cbf_luma[0..1] */
        111, 141,
        /* 34..37: cbf_cb/cr[0..3] */
        94, 138, 182, 154,
        /* 38..39: cu_qp_delta_abs[0..1] */
        154, 154,
        /* 40..63: coeff_abs_level_greater1_flag[0..23] */
        140, 92, 137, 138, 140, 152, 138, 139, 153, 74, 149, 92,
        139, 107, 122, 152, 140, 179, 166, 182, 140, 227, 122, 197,
        /* 64..81: last_sig_coeff_x_prefix[0..17] */
        110, 110, 124, 125, 140, 153, 125, 127, 140, 109, 111, 143,
        127, 111, 79, 108, 123, 63,
        /* 82..99: last_sig_coeff_y_prefix[0..17] */
        110, 110, 124, 125, 140, 153, 125, 127, 140, 109, 111, 143,
        127, 111, 79, 108, 123, 63,
        /* 100..103: coded_sub_block_flag[0..3] */
        91, 171, 134, 141,
        /* 104..109: coeff_abs_level_greater2_flag[0..5] */
        138, 153, 136, 167, 152, 152,
        /* 110..111: transform_skip_flag[0..1] */
        139, 139,
        /* 112..153: sig_coeff_flag[0..41] */
        111, 111, 125, 110, 110, 94, 124, 108, 124, 107, 125, 141,
        179, 153, 125, 107, 125, 141, 179, 153, 125, 107, 125, 141,
        179, 153, 125, 140, 139, 182, 182, 152, 136, 152, 136, 153,
        136, 139, 111, 136, 139, 111
    },
    /* initType = 1 (P-slice / B-slice with cabac_init_flag=1) */
    {
        153, 185,
        107, 139, 126,
        197, 185, 201,
        154,
        149,
        154, 139, 154, 154,
        154,
        152,
        110, 122,
        95, 79, 63, 31, 31,
        153, 153,
        168,
        140, 198,
        79,
        124, 138, 94,
        153, 111,
        149, 107, 167, 154,
        154, 154,
        154, 196, 196, 167, 154, 152, 167, 182, 182, 134, 149, 136,
        153, 121, 136, 137, 169, 194, 166, 167, 154, 167, 137, 182,
        125, 110, 94, 110, 95, 79, 125, 111, 110, 78, 110, 111,
        111, 95, 94, 108, 123, 108,
        125, 110, 94, 110, 95, 79, 125, 111, 110, 78, 110, 111,
        111, 95, 94, 108, 123, 108,
        121, 140, 61, 154,
        107, 167, 91, 122, 107, 167,
        139, 139,
        155, 154, 139, 153, 139, 123, 123, 63, 153, 166, 183, 140,
        136, 153, 154, 166, 183, 140, 136, 153, 154, 166, 183, 140,
        136, 153, 154, 170, 153, 123, 123, 107, 121, 107, 121, 167,
        151, 183, 140, 151, 183, 140
    },
    /* initType = 2 (B-slice / P-slice with cabac_init_flag=1) */
    {
        153, 160,
        107, 139, 126,
        197, 185, 201,
        154,
        134,
        154, 139, 154, 154,
        183,
        152,
        154, 137,
        95, 79, 63, 31, 31,
        153, 153,
        168,
        169, 198,
        79,
        224, 167, 122,
        153, 111,
        149, 92, 167, 154,
        154, 154,
        154, 196, 167, 167, 154, 152, 167, 182, 182, 134, 149, 136,
        153, 121, 136, 122, 169, 208, 166, 167, 154, 152, 167, 182,
        125, 110, 124, 110, 95, 94, 125, 111, 111, 79, 125, 126,
        111, 111, 79, 108, 123, 93,
        125, 110, 124, 110, 95, 94, 125, 111, 111, 79, 125, 126,
        111, 111, 79, 108, 123, 93,
        121, 140, 61, 154,
        107, 167, 91, 107, 107, 167,
        139, 139,
        170, 154, 139, 153, 139, 123, 123, 63, 124, 166, 183, 140,
        136, 153, 154, 166, 183, 140, 136, 153, 154, 166, 183, 140,
        136, 153, 154, 170, 153, 138, 138, 122, 121, 122, 121, 167,
        151, 183, 140, 151, 183, 140
    }
};

static KDEFERRED_ROUTINE Vc7Node1DpcRoutine;
static EXT_CALLBACK Vc7HevcClkIdleTimerCallback;
static IO_WORKITEM_ROUTINE Vc7Node1WorkItemRoutine;

/* =========================================================================
 * 38-Bit Contiguous Memory Helper (<= 0x3FFFFFFFFF, Preferring >= 4 GB)
 * ========================================================================= */

#define VC7_MAX_MDL_CONTIG_TRACK 1024UL

typedef struct _VC7_CONTIG_MDL_ENTRY {
    PVOID volatile Virt;
    PMDL  volatile Mdl;
} VC7_CONTIG_MDL_ENTRY;

static VC7_CONTIG_MDL_ENTRY g_Vc7ContigMdlTrack[VC7_MAX_MDL_CONTIG_TRACK];

_IRQL_requires_max_(PASSIVE_LEVEL)
static PVOID
Vc7TryAllocContigMdl(
    _In_ PHYSICAL_ADDRESS LowAddr,
    _In_ PHYSICAL_ADDRESS HighAddr,
    _In_ SIZE_T Bytes,
    _In_ MEMORY_CACHING_TYPE CacheType,
    _Out_ PPHYSICAL_ADDRESS OutPhys
)
{
    SIZE_T alignedBytes = (Bytes + (SIZE_T)(PAGE_SIZE - 1)) & ~(SIZE_T)(PAGE_SIZE - 1);
    PHYSICAL_ADDRESS skip;
    PMDL mdl;
    PVOID ptr;
    PHYSICAL_ADDRESS phys;
    ULONG nPages;
    const PFN_NUMBER *pfns;
    ULONG trackSlot = VC7_MAX_MDL_CONTIG_TRACK;

    OutPhys->QuadPart = 0;
    if (alignedBytes == 0) {
        return NULL;
    }
    /* SkipBytes == 0 with MM_ALLOCATE_REQUIRE_CONTIGUOUS_CHUNKS allocates a single
     * physically contiguous span of alignedBytes (including non-power-of-two sizes
     * like 6 MB PU, 10.625 MB 4K10 Luma, and 26 MB COEFF). */
    skip.QuadPart = 0;
    mdl = MmAllocatePagesForMdlEx(
        LowAddr,
        HighAddr,
        skip,
        alignedBytes,
        CacheType,
        MM_ALLOCATE_REQUIRE_CONTIGUOUS_CHUNKS |
        MM_ALLOCATE_FULLY_REQUIRED |
        MM_ALLOCATE_TRIM_IF_NECESSARY
    );
    if (mdl == NULL) {
        return NULL;
    }
    if (MmGetMdlByteCount(mdl) < alignedBytes) {
        MmFreePagesFromMdl(mdl);
        ExFreePool(mdl);
        return NULL;
    }

    nPages = (ULONG)(alignedBytes >> PAGE_SHIFT);
    pfns   = MmGetMdlPfnArray(mdl);
    for (ULONG p = 1UL; p < nPages; p++) {
        if (pfns[p] != (pfns[0] + (PFN_NUMBER)p)) {
            MmFreePagesFromMdl(mdl);
            ExFreePool(mdl);
            return NULL;
        }
    }

    for (ULONG i = 0UL; i < VC7_MAX_MDL_CONTIG_TRACK; i++) {
        if (InterlockedCompareExchangePointer((PVOID volatile *)&g_Vc7ContigMdlTrack[i].Mdl, mdl, NULL) == NULL) {
            trackSlot = i;
            break;
        }
    }
    if (trackSlot >= VC7_MAX_MDL_CONTIG_TRACK) {
        MmFreePagesFromMdl(mdl);
        ExFreePool(mdl);
        return NULL;
    }

    ptr = MmMapLockedPagesSpecifyCache(
        mdl,
        KernelMode,
        CacheType,
        NULL,
        FALSE,
        NormalPagePriority | MdlMappingNoExecute
    );
    if (ptr == NULL) {
        (VOID)InterlockedExchangePointer((PVOID volatile *)&g_Vc7ContigMdlTrack[trackSlot].Mdl, NULL);
        MmFreePagesFromMdl(mdl);
        ExFreePool(mdl);
        return NULL;
    }

    phys = MmGetPhysicalAddress(ptr);
    if ((ULONGLONG)phys.QuadPart > VC7_HEVC_PHYS_LIMIT_38BIT ||
        ((ULONGLONG)phys.QuadPart + (ULONGLONG)Bytes - 1ULL) > VC7_HEVC_PHYS_LIMIT_38BIT ||
        ((ULONGLONG)phys.QuadPart & 63ULL) != 0ULL) {
        MmUnmapLockedPages(ptr, mdl);
        (VOID)InterlockedExchangePointer((PVOID volatile *)&g_Vc7ContigMdlTrack[trackSlot].Mdl, NULL);
        MmFreePagesFromMdl(mdl);
        ExFreePool(mdl);
        return NULL;
    }

    /* Note: MmAllocatePagesForMdlEx zeroes all allocated pages when MM_DONT_ZERO_ALLOCATION is omitted. */
    (VOID)InterlockedExchangePointer((PVOID volatile *)&g_Vc7ContigMdlTrack[trackSlot].Virt, ptr);
    *OutPhys = phys;
    __dsb(_ARM64_BARRIER_SY);
    return ptr;
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static VOID
Vc7FreeContiguous38BitRaw(
    _In_ PVOID Virt,
    _In_ SIZE_T Bytes,
    _In_ MEMORY_CACHING_TYPE CacheType
)
{
    if (Virt == NULL) {
        return;
    }
    for (ULONG i = 0UL; i < VC7_MAX_MDL_CONTIG_TRACK; i++) {
        if (g_Vc7ContigMdlTrack[i].Virt == Virt) {
            if (InterlockedCompareExchangePointer((PVOID volatile *)&g_Vc7ContigMdlTrack[i].Virt, NULL, Virt) == Virt) {
                PMDL mdl = (PMDL)InterlockedExchangePointer((PVOID volatile *)&g_Vc7ContigMdlTrack[i].Mdl, NULL);
                if (mdl != NULL) {
                    MmUnmapLockedPages(Virt, mdl);
                    MmFreePagesFromMdl(mdl);
                    ExFreePool(mdl);
                }
                return;
            }
        }
    }
    UNREFERENCED_PARAMETER(Bytes);
    UNREFERENCED_PARAMETER(CacheType);
    MmFreeContiguousMemory(Virt);
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static VOID
Vc7WaitSafeForContigFree(
    _In_ const VC7_DEVICE_EXTENSION *Ext
);

_IRQL_requires_max_(PASSIVE_LEVEL)
static BOOLEAN
Vc7DrainContigStandbySelective(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ SIZE_T KeepAlignedBytes,
    _In_ ULONG MaxEvictCount
)
{
    ULONG evictedCount = 0UL;

    if (Ext == NULL || MaxEvictCount == 0UL) {
        return FALSE;
    }
    while (evictedCount < MaxEvictCount) {
        VC7_CONTIG_STANDBY_ENTRY popped = { 0 };
        KIRQL oldIrql;

        KeAcquireSpinLock(&Ext->HevcStandbyLock, &oldIrql);
        for (ULONG step = 0UL; step < VC7_HEVC_STANDBY_SLOTS; step++) {
            ULONG i = (Ext->HevcStandbyEvictCursor + step) % VC7_HEVC_STANDBY_SLOTS;
            if (Ext->HevcStandby[i].Virt != NULL &&
                (KeepAlignedBytes == 0 || Ext->HevcStandby[i].AlignedBytes != KeepAlignedBytes)) {
                popped = Ext->HevcStandby[i];
                RtlZeroMemory(&Ext->HevcStandby[i], sizeof(Ext->HevcStandby[i]));
                if (Ext->HevcStandbyBytes >= popped.AlignedBytes) {
                    Ext->HevcStandbyBytes -= popped.AlignedBytes;
                } else {
                    Ext->HevcStandbyBytes = 0;
                }
                Ext->HevcStandbyEvictCursor = (i + 1UL) % VC7_HEVC_STANDBY_SLOTS;
                break;
            }
        }
        KeReleaseSpinLock(&Ext->HevcStandbyLock, oldIrql);

        if (popped.Virt == NULL) {
            break;
        }
        evictedCount++;
        Vc7WaitSafeForContigFree(Ext);
        Vc7FreeContiguous38BitRaw(popped.Virt, popped.AlignedBytes, popped.CacheType);
    }
    return (evictedCount > 0UL) ? TRUE : FALSE;
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static VOID
Vc7DrainContigStandby(
    _Inout_ PVC7_DEVICE_EXTENSION Ext
)
{
    (VOID)Vc7DrainContigStandbySelective(Ext, 0, VC7_HEVC_STANDBY_SLOTS);
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static VOID
Vc7FreeContiguous38Bit(
    _Inout_opt_ PVC7_DEVICE_EXTENSION Ext,
    _In_ PVOID Virt,
    _In_ SIZE_T Bytes,
    _In_ MEMORY_CACHING_TYPE CacheType
)
{
    SIZE_T alignedBytes;

    if (Virt == NULL) {
        return;
    }

    alignedBytes = (Bytes + (SIZE_T)(PAGE_SIZE - 1)) & ~(SIZE_T)(PAGE_SIZE - 1);
    if (Ext != NULL &&
        ReadAcquire(&Ext->HevcStandbyEnabled) != 0L &&
        !Ext->Removing &&
        KeGetCurrentIrql() == PASSIVE_LEVEL &&
        alignedBytes >= (SIZE_T)VC7_HEVC_STANDBY_MIN_BYTES &&
        alignedBytes <= (SIZE_T)(64ULL * 1024ULL * 1024ULL)) {
        PHYSICAL_ADDRESS phys = MmGetPhysicalAddress(Virt);
        VC7_CONTIG_STANDBY_ENTRY evicted[8];
        ULONG evictCount = 0UL;
        BOOLEAN parked = FALSE;
        KIRQL oldIrql;

        RtlZeroMemory(evicted, sizeof(evicted));
        KeAcquireSpinLock(&Ext->HevcStandbyLock, &oldIrql);
        if (ReadAcquire(&Ext->HevcStandbyEnabled) != 0L && !Ext->Removing) {
            while ((Ext->HevcStandbyBytes + alignedBytes) > (SIZE_T)VC7_HEVC_STANDBY_MAX_BYTES &&
                   evictCount < RTL_NUMBER_OF(evicted)) {
                BOOLEAN foundEvict = FALSE;
                for (ULONG step = 0UL; step < VC7_HEVC_STANDBY_SLOTS; step++) {
                    ULONG idx = (Ext->HevcStandbyEvictCursor + step) % VC7_HEVC_STANDBY_SLOTS;
                    if (Ext->HevcStandby[idx].Virt != NULL) {
                        evicted[evictCount++] = Ext->HevcStandby[idx];
                        if (Ext->HevcStandbyBytes >= Ext->HevcStandby[idx].AlignedBytes) {
                            Ext->HevcStandbyBytes -= Ext->HevcStandby[idx].AlignedBytes;
                        } else {
                            Ext->HevcStandbyBytes = 0;
                        }
                        RtlZeroMemory(&Ext->HevcStandby[idx], sizeof(Ext->HevcStandby[idx]));
                        Ext->HevcStandbyEvictCursor = (idx + 1UL) % VC7_HEVC_STANDBY_SLOTS;
                        foundEvict = TRUE;
                        break;
                    }
                }
                if (!foundEvict) {
                    break;
                }
            }

            if ((Ext->HevcStandbyBytes + alignedBytes) <= (SIZE_T)VC7_HEVC_STANDBY_MAX_BYTES) {
                LONG freeIdx = -1L;
                for (ULONG i = 0UL; i < VC7_HEVC_STANDBY_SLOTS; i++) {
                    if (Ext->HevcStandby[i].Virt == NULL) {
                        freeIdx = (LONG)i;
                        break;
                    }
                }
                if (freeIdx < 0L && evictCount < RTL_NUMBER_OF(evicted)) {
                    ULONG idx = Ext->HevcStandbyEvictCursor % VC7_HEVC_STANDBY_SLOTS;
                    if (Ext->HevcStandby[idx].Virt != NULL) {
                        evicted[evictCount++] = Ext->HevcStandby[idx];
                        if (Ext->HevcStandbyBytes >= Ext->HevcStandby[idx].AlignedBytes) {
                            Ext->HevcStandbyBytes -= Ext->HevcStandby[idx].AlignedBytes;
                        } else {
                            Ext->HevcStandbyBytes = 0;
                        }
                        RtlZeroMemory(&Ext->HevcStandby[idx], sizeof(Ext->HevcStandby[idx]));
                        Ext->HevcStandbyEvictCursor = (idx + 1UL) % VC7_HEVC_STANDBY_SLOTS;
                        freeIdx = (LONG)idx;
                    }
                }
                if (freeIdx >= 0L) {
                    Ext->HevcStandby[freeIdx].Virt         = Virt;
                    Ext->HevcStandby[freeIdx].Phys         = phys;
                    Ext->HevcStandby[freeIdx].AlignedBytes = alignedBytes;
                    Ext->HevcStandby[freeIdx].CacheType    = CacheType;
                    Ext->HevcStandbyBytes                 += alignedBytes;
                    parked                                 = TRUE;
                }
            }
        }
        KeReleaseSpinLock(&Ext->HevcStandbyLock, oldIrql);

        for (ULONG e = 0UL; e < evictCount; e++) {
            Vc7WaitSafeForContigFree(Ext);
            Vc7FreeContiguous38BitRaw(evicted[e].Virt, evicted[e].AlignedBytes, evicted[e].CacheType);
        }
        if (parked) {
            return;
        }
    }

    if (Ext != NULL) {
        Vc7WaitSafeForContigFree(Ext);
    }
    Vc7FreeContiguous38BitRaw(Virt, Bytes, CacheType);
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static PVOID
Vc7AllocContiguous38BitRaw(
    _In_ SIZE_T Bytes,
    _In_ MEMORY_CACHING_TYPE CacheType,
    _Out_ PPHYSICAL_ADDRESS OutPhys
)
{
    PHYSICAL_ADDRESS low4G;
    PHYSICAL_ADDRESS low3G;
    PHYSICAL_ADDRESS low1G;
    PHYSICAL_ADDRESS low0 = { 0 };
    PHYSICAL_ADDRESS high38;
    PHYSICAL_ADDRESS boundary = { 0 };
    PVOID ptr = NULL;

    OutPhys->QuadPart = 0;
    if (Bytes == 0) {
        return NULL;
    }

    low4G.QuadPart  = 0x100000000ULL;
    low3G.QuadPart  = 0xC0000000ULL;
    low1G.QuadPart  = 0x40000000ULL;
    high38.QuadPart = (LONGLONG)VC7_HEVC_PHYS_LIMIT_38BIT;

    {
        ULONG maxAttempts = (KeGetCurrentIrql() == PASSIVE_LEVEL) ? 3UL : 1UL;
        for (ULONG attempt = 0UL; attempt < maxAttempts; attempt++) {
            ptr = MmAllocateContiguousMemorySpecifyCache(Bytes, low4G, high38, boundary, CacheType);
            if (ptr == NULL) {
                ptr = MmAllocateContiguousMemorySpecifyCache(Bytes, low3G, high38, boundary, CacheType);
            }
            if (ptr == NULL) {
                ptr = MmAllocateContiguousMemorySpecifyCache(Bytes, low1G, high38, boundary, CacheType);
            }
            if (ptr == NULL) {
                ptr = MmAllocateContiguousMemorySpecifyCache(Bytes, low0, high38, boundary, CacheType);
            }

            /* Windows 11 physical page compaction/migration path (Flags == 0, omitting FAST_ONLY):
             * actively relocates movable user & Standby File Cache pages to coalesce multi-MB runs. */
            if (ptr == NULL && KeGetCurrentIrql() == PASSIVE_LEVEL) {
                ULONG protect = PAGE_READWRITE;
                SIZE_T reqBytes;
                if (CacheType == MmWriteCombined) {
                    protect |= PAGE_WRITECOMBINE;
                } else if (CacheType == MmNonCached) {
                    protect |= PAGE_NOCACHE;
                }
                reqBytes = (Bytes + (SIZE_T)(PAGE_SIZE - 1)) & ~(SIZE_T)(PAGE_SIZE - 1);
                if (!NT_SUCCESS(MmAllocateContiguousMemoryEx(
                        &reqBytes, low4G, high38, boundary, MM_ANY_NODE_OK,
                        protect, NULL, 0x56633743UL /* 'C7cV' */, 0UL, &ptr))) {
                    ptr = NULL;
                }
                if (ptr == NULL) {
                    reqBytes = (Bytes + (SIZE_T)(PAGE_SIZE - 1)) & ~(SIZE_T)(PAGE_SIZE - 1);
                    if (!NT_SUCCESS(MmAllocateContiguousMemoryEx(
                            &reqBytes, low3G, high38, boundary, MM_ANY_NODE_OK,
                            protect, NULL, 0x56633743UL /* 'C7cV' */, 0UL, &ptr))) {
                        ptr = NULL;
                    }
                }
                if (ptr == NULL) {
                    reqBytes = (Bytes + (SIZE_T)(PAGE_SIZE - 1)) & ~(SIZE_T)(PAGE_SIZE - 1);
                    if (!NT_SUCCESS(MmAllocateContiguousMemoryEx(
                            &reqBytes, low1G, high38, boundary, MM_ANY_NODE_OK,
                            protect, NULL, 0x56633743UL /* 'C7cV' */, 0UL, &ptr))) {
                        ptr = NULL;
                    }
                }
                if (ptr == NULL) {
                    reqBytes = (Bytes + (SIZE_T)(PAGE_SIZE - 1)) & ~(SIZE_T)(PAGE_SIZE - 1);
                    if (!NT_SUCCESS(MmAllocateContiguousMemoryEx(
                            &reqBytes, low0, high38, boundary, MM_ANY_NODE_OK,
                            protect, NULL, 0x56633743UL /* 'C7cV' */, 0UL, &ptr))) {
                        ptr = NULL;
                    }
                }
            }

            if (ptr != NULL) {
                PHYSICAL_ADDRESS phys = MmGetPhysicalAddress(ptr);
                if ((ULONGLONG)phys.QuadPart > VC7_HEVC_PHYS_LIMIT_38BIT ||
                    ((ULONGLONG)phys.QuadPart + (ULONGLONG)Bytes - 1ULL) > VC7_HEVC_PHYS_LIMIT_38BIT ||
                    ((ULONGLONG)phys.QuadPart & 63ULL) != 0ULL) {
                    MmFreeContiguousMemory(ptr);
                    OutPhys->QuadPart = 0;
                    ptr = NULL;
                } else {
                    *OutPhys = phys;
                    if (CacheType == MmNonCached) {
                        volatile UCHAR *b = (volatile UCHAR *)ptr;
                        for (SIZE_T i = 0; i < Bytes; i++) {
                            b[i] = 0;
                        }
                    } else {
                        RtlZeroMemory(ptr, Bytes);
                    }
                    __dsb(_ARM64_BARRIER_SY);
                    return ptr;
                }
            }

            /* Fallback: reclaim/repurpose Standby List pages via MmAllocatePagesForMdlEx when
             * clean file-cache pages from repeated 4K media reads fragment multi-MB physical runs. */
            ptr = Vc7TryAllocContigMdl(low4G, high38, Bytes, CacheType, OutPhys);
            if (ptr == NULL) {
                ptr = Vc7TryAllocContigMdl(low3G, high38, Bytes, CacheType, OutPhys);
            }
            if (ptr == NULL) {
                ptr = Vc7TryAllocContigMdl(low1G, high38, Bytes, CacheType, OutPhys);
            }
            if (ptr == NULL) {
                ptr = Vc7TryAllocContigMdl(low0, high38, Bytes, CacheType, OutPhys);
            }
            if (ptr != NULL) {
                return ptr;
            }

            if ((attempt + 1UL) < maxAttempts && KeGetCurrentIrql() == PASSIVE_LEVEL) {
                LARGE_INTEGER delay;
                delay.QuadPart = -20000LL; /* 2 ms settle for PFN buddy coalescing after PnP/process teardown */
                (VOID)KeDelayExecutionThread(KernelMode, FALSE, &delay);
            }
        }
    }
    return NULL;
}

_Use_decl_annotations_
PVOID
Vc7AllocContiguous38Bit(
    PVC7_DEVICE_EXTENSION Ext,
    SIZE_T Bytes,
    MEMORY_CACHING_TYPE CacheType,
    PPHYSICAL_ADDRESS OutPhys
)
{
    SIZE_T alignedBytes;
    PVOID ptr;

    OutPhys->QuadPart = 0;
    if (Bytes == 0) {
        return NULL;
    }

    alignedBytes = (Bytes + (SIZE_T)(PAGE_SIZE - 1)) & ~(SIZE_T)(PAGE_SIZE - 1);
    if (Ext != NULL &&
        ReadAcquire(&Ext->HevcStandbyEnabled) != 0L &&
        alignedBytes >= (SIZE_T)VC7_HEVC_STANDBY_MIN_BYTES) {
        VC7_CONTIG_STANDBY_ENTRY hit = { 0 };
        KIRQL oldIrql;

        KeAcquireSpinLock(&Ext->HevcStandbyLock, &oldIrql);
        for (ULONG i = 0UL; i < VC7_HEVC_STANDBY_SLOTS; i++) {
            if (Ext->HevcStandby[i].Virt != NULL &&
                Ext->HevcStandby[i].AlignedBytes == alignedBytes &&
                Ext->HevcStandby[i].CacheType == CacheType) {
                hit = Ext->HevcStandby[i];
                RtlZeroMemory(&Ext->HevcStandby[i], sizeof(Ext->HevcStandby[i]));
                if (Ext->HevcStandbyBytes >= hit.AlignedBytes) {
                    Ext->HevcStandbyBytes -= hit.AlignedBytes;
                } else {
                    Ext->HevcStandbyBytes = 0;
                }
                break;
            }
        }
        KeReleaseSpinLock(&Ext->HevcStandbyLock, oldIrql);

        if (hit.Virt != NULL) {
            if (CacheType == MmNonCached) {
                volatile UCHAR *b = (volatile UCHAR *)hit.Virt;
                for (SIZE_T k = 0; k < Bytes; k++) {
                    b[k] = 0;
                }
            } else {
                RtlZeroMemory(hit.Virt, Bytes);
            }
            __dsb(_ARM64_BARRIER_SY);
            *OutPhys = hit.Phys;
            return hit.Virt;
        }
    }

    ptr = Vc7AllocContiguous38BitRaw(Bytes, CacheType, OutPhys);
    if (ptr == NULL && Ext != NULL && Ext->HevcStandbyBytes > 0) {
        while (ptr == NULL && Vc7DrainContigStandbySelective(Ext, alignedBytes, 24UL)) {
            ptr = Vc7AllocContiguous38BitRaw(Bytes, CacheType, OutPhys);
        }
        if (ptr == NULL && Ext->HevcStandbyBytes > 0) {
            Vc7DrainContigStandby(Ext);
            ptr = Vc7AllocContiguous38BitRaw(Bytes, CacheType, OutPhys);
        }
    }
    return ptr;
}

/* =========================================================================
 * Lazy Per-Slice 38-Bit Contiguous SAND128 DPB Allocation Pool
 * ========================================================================= */

/* Coordinate PASSIVE_LEVEL contiguous-memory unmaps (MmFreeContiguousMemorySpecifyCache)
 * outside active Vc7DpcRoutine / 60 Hz VSync notification windows so cross-CPU IPI_LEVEL
 * TLBI shootdowns on multi-MB DPB/scratch teardowns do not preempt CPU 3 mid-DPC. */
_IRQL_requires_max_(PASSIVE_LEVEL)
static VOID
Vc7WaitSafeForContigFree(
    _In_ const VC7_DEVICE_EXTENSION *Ext
)
{
    ULONGLONG freq;
    ULONGLONG startCnt;
    ULONGLONG maxWaitTicks;
    ULONGLONG guardPreTicks;
    ULONGLONG guardPostTicks;

    if (Ext == NULL || !Ext->Started || Ext->Removing || KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return;
    }

    freq           = (Ext->QpcFrequency > 0ULL) ? Ext->QpcFrequency : 54000000ULL;
    maxWaitTicks   = (freq * 1200ULL) / 1000000ULL;
    guardPreTicks  = (freq * 450ULL)  / 1000000ULL;
    guardPostTicks = (freq * 250ULL)  / 1000000ULL;
    startCnt       = Vc7ReadCntpct();

    for (;;) {
        ULONGLONG nowCnt = Vc7ReadCntpct();
        BOOLEAN busy;

        if ((nowCnt - startCnt) >= maxWaitTicks) {
            break;
        }

        busy = (ReadAcquire(&Ext->InDxgkDpc) != 0L) ||
               (ReadAcquire(&Ext->DxgkDpcPending) != 0L) ||
               (ReadAcquire(&Ext->PendingNotifyFlags) != 0L) ||
               (ReadAcquire(&Ext->Node0ActiveHw) != VC7_NODE0_HW_NONE) ||
               (ReadAcquire(&Ext->Node1ActiveHw) != VC7_NODE1_HW_NONE);

        if (!busy) {
            for (ULONG t = 0UL; t < VC7_MAX_DISPLAY_TARGETS; t++) {
                if (Ext->PvVsyncEnabled[t]) {
                    ULONGLONG lastVs = Ext->PvLastVsyncQpc[t];
                    ULONGLONG per    = (Ext->PvPeriodEstQpc[t] > 0ULL)
                                           ? Ext->PvPeriodEstQpc[t]
                                           : (freq / 60ULL);
                    if (lastVs != 0ULL && nowCnt >= lastVs) {
                        ULONGLONG elapsed = nowCnt - lastVs;
                        if (elapsed <= guardPostTicks ||
                            (per > guardPreTicks &&
                             elapsed >= (per - guardPreTicks) &&
                             elapsed <= (per + guardPostTicks))) {
                            busy = TRUE;
                            break;
                        }
                    }
                }
            }
        }

        if (!busy) {
            break;
        }
        KeStallExecutionProcessor(15);
    }
}

_IRQL_requires_max_(DISPATCH_LEVEL)
static PVC7_ALLOCATION
Vc7Node1FindAllocAnyLocked(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ ULONG AllocSlot
)
{
    const LIST_ENTRY *entry;
    if (AllocSlot == 0UL) {
        return NULL;
    }
    for (entry = Ext->HevcAllocList.Flink; entry != &Ext->HevcAllocList; entry = entry->Flink) {
        PVC7_ALLOCATION a = CONTAINING_RECORD(entry, VC7_ALLOCATION, HevcAllocLink);
        if (a->Magic == VC7_ALLOC_PRIV_MAGIC && a->HasContigSlices && a->HevcSlotId == AllocSlot) {
            return a;
        }
    }
    return NULL;
}

_IRQL_requires_max_(DISPATCH_LEVEL)
static PVC7_ALLOCATION
Vc7Node1FindAllocAuthorizedLocked(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ ULONG AllocSlot,
    _In_opt_ const VC7_PROCESS_CTX *OwnerProcess,
    _In_opt_ HANDLE OwnerProcessId,
    _In_ BOOLEAN AllowSharedRead
)
{
    const LIST_ENTRY *entry;
    if (AllocSlot == 0UL) {
        return NULL;
    }
    for (entry = Ext->HevcAllocList.Flink; entry != &Ext->HevcAllocList; entry = entry->Flink) {
        PVC7_ALLOCATION a = CONTAINING_RECORD(entry, VC7_ALLOCATION, HevcAllocLink);
        if (a->Magic == VC7_ALLOC_PRIV_MAGIC && a->HasContigSlices && a->HevcSlotId == AllocSlot) {
            BOOLEAN procMatch = FALSE;
            if (OwnerProcess != NULL && a->OwnerProcess != NULL && a->OwnerProcess == OwnerProcess &&
                a->OwnerProcessSeq != ~0ULL &&
                (a->OwnerProcessSeq == 0ULL || OwnerProcess->ProcessSeq == 0ULL ||
                 a->OwnerProcessSeq == OwnerProcess->ProcessSeq)) {
                procMatch = TRUE;
            } else if (OwnerProcess != NULL && OwnerProcess->ProcessId != NULL &&
                       a->OwnerProcessId == OwnerProcess->ProcessId &&
                       a->OwnerProcessSeq != ~0ULL &&
                       (a->OwnerProcessSeq == 0ULL || OwnerProcess->ProcessSeq == 0ULL ||
                        a->OwnerProcessSeq == OwnerProcess->ProcessSeq)) {
                procMatch = TRUE;
            } else if ((OwnerProcess == NULL || (a->OwnerProcess == NULL && a->OwnerProcessSeq == 0ULL)) &&
                       a->OwnerProcessSeq != ~0ULL &&
                       OwnerProcessId != NULL && a->OwnerProcessId == OwnerProcessId) {
                procMatch = TRUE;
            } else if (AllowSharedRead && (a->Flags & VC7_ALLOC_FLAG_SHARED) != 0UL) {
                for (ULONG r = 0UL; r < RTL_NUMBER_OF(a->SharedReaderRefs); r++) {
                    if (a->SharedReaderRefs[r] > 0UL && a->SharedReaderSeqs[r] != ~0ULL) {
                        BOOLEAN seqOk = (OwnerProcess == NULL ||
                                         a->SharedReaderSeqs[r] == 0ULL ||
                                         OwnerProcess->ProcessSeq == 0ULL ||
                                         a->SharedReaderSeqs[r] == OwnerProcess->ProcessSeq);
                        if ((OwnerProcess != NULL && a->SharedReaders[r] == OwnerProcess && seqOk) ||
                            (OwnerProcess != NULL && OwnerProcess->ProcessId != NULL &&
                             a->SharedReaderPids[r] == OwnerProcess->ProcessId && seqOk) ||
                            ((OwnerProcess == NULL || (a->SharedReaders[r] == NULL && a->SharedReaderSeqs[r] == 0ULL)) &&
                             OwnerProcessId != NULL && a->SharedReaderPids[r] == OwnerProcessId)) {
                            procMatch = TRUE;
                            break;
                        }
                    }
                }
            }
            if (procMatch) {
                return a;
            }
        }
    }
    return NULL;
}

_IRQL_requires_max_(DISPATCH_LEVEL)
static PVC7_ALLOCATION
Vc7Node1FindAllocLocked(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ ULONG AllocSlot,
    _In_opt_ const VC7_PROCESS_CTX *OwnerProcess,
    _In_opt_ HANDLE OwnerProcessId
)
{
    return Vc7Node1FindAllocAuthorizedLocked(Ext, AllocSlot, OwnerProcess, OwnerProcessId, FALSE);
}

_Use_decl_annotations_
NTSTATUS
Vc7Node1AllocContigSlices(
    PVC7_DEVICE_EXTENSION Ext,
    PVC7_ALLOCATION Alloc,
    PVC7_ALLOC_PRIV Priv
)
{
    BOOLEAN is10Bit;
    ULONG arraySize;
    ULONG width, height;
    ULONG colH, uvColH, numCols;
    ULONG lumaBytes, chromaOffset, chromaBytes;
    ULONG colMvOffset, ctbH, paddedSandW, colMvStride64B, colMvBytes;
    SIZE_T totalSliceBytes;
    PVC7_CONTIG_SLICE slices;
    ULONG slotId;
    KIRQL oldIrql;

    if (Ext == NULL || Alloc == NULL || Priv == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    width     = Priv->Width;
    height    = Priv->Height;
    arraySize = (Priv->ArraySize > 0U) ? (ULONG)Priv->ArraySize : 1UL;
    if (width < 16UL || width > 4096UL || height < 16UL || height > 4096UL ||
        (width & 1UL) != 0UL || (height & 1UL) != 0UL ||
        arraySize == 0UL || arraySize > VC7_HEVC_MAX_DPB_ARRAY_SLICES) {
        return STATUS_INVALID_PARAMETER;
    }

    is10Bit = (Priv->DxgiFormat == VC7_DXGI_FMT_P010) ? TRUE : FALSE;
    colH    = (Priv->PitchBytes >= height && (Priv->PitchBytes & 15UL) == 0UL)
                  ? Priv->PitchBytes
                  : ((height + 63UL) & ~63UL);
    if (colH < 16UL) {
        colH = 16UL;
    }
    if ((colH & 1UL) != 0UL) {
        colH++;
    }
    uvColH  = colH >> 1;
    numCols = is10Bit ? ((width + 95UL) / 96UL) : ((width + 127UL) / 128UL);
    if (numCols == 0UL) {
        numCols = 1UL;
    }

    lumaBytes = numCols * 128UL * colH;
    if (Priv->Plane1OffsetBytes >= lumaBytes && (Priv->Plane1OffsetBytes & 4095UL) == 0UL) {
        chromaOffset = Priv->Plane1OffsetBytes;
    } else {
        chromaOffset = (lumaBytes + 4095UL) & ~4095UL;
    }
    chromaBytes     = numCols * 128UL * uvColH;
    colMvOffset     = (chromaOffset + chromaBytes + 4095UL) & ~4095UL;
    ctbH            = (colH + 15UL) / 16UL; /* Worst-case CTB=16 over padded colH guarantees ColMV bounds for CTB 16/32/64 */
    paddedSandW     = is10Bit ? (numCols * 96UL) : (numCols * 128UL);
    colMvStride64B  = (paddedSandW + 63UL) / 64UL;
    colMvBytes      = colMvStride64B * 64UL * ctbH;
    totalSliceBytes = ((SIZE_T)colMvOffset + (SIZE_T)colMvBytes + 4095ULL) & ~4095ULL;

    slices = (PVC7_CONTIG_SLICE)ExAllocatePool2(
        POOL_FLAG_NON_PAGED,
        (SIZE_T)arraySize * sizeof(VC7_CONTIG_SLICE),
        VC7_POOL_TAG
    );
    if (slices == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    for (ULONG s = 0UL; s < arraySize; s++) {
        slices[s].Virt                   = NULL;
        slices[s].Phys.QuadPart          = 0LL;
        slices[s].ChromaVirt             = NULL;
        slices[s].ChromaPhys.QuadPart    = 0LL;
        slices[s].ColMvVirt              = NULL;
        slices[s].ColMvPhys.QuadPart     = 0LL;
        slices[s].LumaAllocBytes         = (SIZE_T)chromaOffset;
        slices[s].ChromaAllocBytes       = (SIZE_T)(colMvOffset - chromaOffset);
        slices[s].ColMvAllocBytes        = totalSliceBytes - (SIZE_T)colMvOffset;
        slices[s].TotalBytes             = totalSliceBytes;
        slices[s].LumaBytes              = lumaBytes;
        slices[s].ChromaOffset           = chromaOffset;
        slices[s].ChromaBytes            = chromaBytes;
        slices[s].ColMvOffset            = colMvOffset;
        slices[s].ColMvBytes             = colMvBytes;
        slices[s].LumaColHeight          = colH;
        slices[s].ChromaColHeight        = uvColH;
        slices[s].ColMvStride64B         = colMvStride64B;
        slices[s].Allocated              = FALSE;
    }

    /* Eagerly back Slice 0 upfront using independent <=12 MB plane allocations (Luma, Chroma,
     * ColMV) so 4Kp60 10-bit never requires >16 MB contiguous physical runs; slices 1..N-1
     * are allocated lazily on demand at PASSIVE_LEVEL. */
    slices[0].Virt = Vc7AllocContiguous38Bit(Ext, slices[0].LumaAllocBytes, MmWriteCombined, &slices[0].Phys);
    if (slices[0].Virt != NULL && slices[0].ChromaAllocBytes > 0) {
        slices[0].ChromaVirt = Vc7AllocContiguous38Bit(Ext, slices[0].ChromaAllocBytes, MmWriteCombined, &slices[0].ChromaPhys);
    }
    if (slices[0].Virt != NULL &&
        (slices[0].ChromaAllocBytes == 0 || slices[0].ChromaVirt != NULL) &&
        slices[0].ColMvAllocBytes > 0) {
        slices[0].ColMvVirt = Vc7AllocContiguous38Bit(Ext, slices[0].ColMvAllocBytes, MmWriteCombined, &slices[0].ColMvPhys);
    }
    if (slices[0].Virt == NULL ||
        (slices[0].ChromaAllocBytes > 0 && slices[0].ChromaVirt == NULL) ||
        (slices[0].ColMvAllocBytes > 0 && slices[0].ColMvVirt == NULL)) {
        if (slices[0].ColMvVirt != NULL) {
            Vc7FreeContiguous38Bit(Ext, slices[0].ColMvVirt, slices[0].ColMvAllocBytes, MmWriteCombined);
        }
        if (slices[0].ChromaVirt != NULL) {
            Vc7FreeContiguous38Bit(Ext, slices[0].ChromaVirt, slices[0].ChromaAllocBytes, MmWriteCombined);
        }
        if (slices[0].Virt != NULL) {
            Vc7FreeContiguous38Bit(Ext, slices[0].Virt, slices[0].LumaAllocBytes, MmWriteCombined);
        }
        ExFreePoolWithTag(slices, VC7_POOL_TAG);
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    slices[0].Allocated = TRUE;

    {
        HANDLE curPid = PsGetCurrentProcessId();
        slotId = (ULONG)Priv->ModifierCookie;

        KeAcquireSpinLock(&Ext->HevcAllocLock, &oldIrql);
        if (slotId == 0UL ||
            Vc7Node1FindAllocAnyLocked(Ext, slotId) != NULL) {
            do {
                slotId = (ULONG)InterlockedIncrement(&Ext->HevcNextSlotId);
            } while (slotId == 0UL ||
                     Vc7Node1FindAllocAnyLocked(Ext, slotId) != NULL);
        }

        Alloc->PitchBytes        = colH;
        Alloc->Plane1OffsetBytes = chromaOffset;
        Alloc->Plane1PitchBytes  = uvColH;
        Alloc->LayerStrideBytes  = (ULONG)totalSliceBytes;
        Alloc->HasContigSlices   = TRUE;
        Alloc->HevcSlotId        = slotId;
        Alloc->OwnerProcessId    = curPid;
        Alloc->OwnerProcess      = NULL;
        Alloc->ContigSliceCount  = arraySize;
        Alloc->ContigSlices      = slices;
        Alloc->ModifierCookie    = (ULONGLONG)slotId;

        InsertTailList(&Ext->HevcAllocList, &Alloc->HevcAllocLink);
        Alloc->HevcLinkActive = TRUE;
        KeReleaseSpinLock(&Ext->HevcAllocLock, oldIrql);
    }

    /* Reflect authoritative KMD layout & SlotId back into VC7_ALLOC_PRIV at PASSIVE_LEVEL */
    Priv->PitchBytes        = colH;
    Priv->Plane1OffsetBytes = chromaOffset;
    Priv->Plane1PitchBytes  = uvColH;
    Priv->LayerStrideBytes  = (ULONG)totalSliceBytes;
    Priv->ModifierCookie    = (ULONGLONG)slotId;

    (VOID)InterlockedIncrement(&Ext->HevcActiveSlices);
    (VOID)InterlockedAdd64(&Ext->HevcAllocatedBytes, (LONGLONG)totalSliceBytes);
    return STATUS_SUCCESS;
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static NTSTATUS
Vc7Node1EnsureSliceAllocated(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONG AllocSlot,
    _In_ ULONG Subslice,
    _In_opt_ PVC7_PROCESS_CTX OwnerProcess,
    _In_opt_ HANDLE OwnerProcessId,
    _In_ BOOLEAN AllowSharedRead
)
{
    KIRQL oldIrql;
    PVC7_ALLOCATION alloc;
    SIZE_T needBytes   = 0;
    SIZE_T lumaAlloc   = 0;
    SIZE_T chromaAlloc = 0;
    SIZE_T colMvAlloc  = 0;
    PVOID newVirt       = NULL;
    PVOID newChromaVirt = NULL;
    PVOID newColMvVirt  = NULL;
    PHYSICAL_ADDRESS newPhys       = { 0 };
    PHYSICAL_ADDRESS newChromaPhys = { 0 };
    PHYSICAL_ADDRESS newColMvPhys  = { 0 };
    BOOLEAN installed   = FALSE;
    BOOLEAN validTarget = FALSE;

    if (Ext == NULL || AllocSlot == 0UL) {
        return STATUS_INVALID_USER_BUFFER;
    }

    KeAcquireSpinLock(&Ext->HevcAllocLock, &oldIrql);
    alloc = Vc7Node1FindAllocAuthorizedLocked(Ext, AllocSlot, OwnerProcess, OwnerProcessId, AllowSharedRead);
    if (alloc != NULL) {
        if (alloc->OwnerProcess == NULL && OwnerProcess != NULL &&
            alloc->OwnerProcessId == OwnerProcessId) {
            alloc->OwnerProcess    = OwnerProcess;
            alloc->OwnerProcessSeq = OwnerProcess->ProcessSeq;
        }
        if (Subslice < alloc->ContigSliceCount && alloc->ContigSlices != NULL) {
            if (alloc->ContigSlices[Subslice].Allocated &&
                alloc->ContigSlices[Subslice].Virt != NULL) {
                KeReleaseSpinLock(&Ext->HevcAllocLock, oldIrql);
                return STATUS_SUCCESS;
            }
            needBytes   = alloc->ContigSlices[Subslice].TotalBytes;
            lumaAlloc   = alloc->ContigSlices[Subslice].LumaAllocBytes;
            chromaAlloc = alloc->ContigSlices[Subslice].ChromaAllocBytes;
            colMvAlloc  = alloc->ContigSlices[Subslice].ColMvAllocBytes;
            validTarget = (needBytes > 0 && lumaAlloc > 0) ? TRUE : FALSE;
        }
    }
    KeReleaseSpinLock(&Ext->HevcAllocLock, oldIrql);

    if (!validTarget) {
        return STATUS_INVALID_USER_BUFFER;
    }

    newVirt = Vc7AllocContiguous38Bit(Ext, lumaAlloc, MmWriteCombined, &newPhys);
    if (newVirt != NULL && chromaAlloc > 0) {
        newChromaVirt = Vc7AllocContiguous38Bit(Ext, chromaAlloc, MmWriteCombined, &newChromaPhys);
    }
    if (newVirt != NULL && (chromaAlloc == 0 || newChromaVirt != NULL) && colMvAlloc > 0) {
        newColMvVirt = Vc7AllocContiguous38Bit(Ext, colMvAlloc, MmWriteCombined, &newColMvPhys);
    }
    if (newVirt == NULL ||
        (chromaAlloc > 0 && newChromaVirt == NULL) ||
        (colMvAlloc > 0 && newColMvVirt == NULL)) {
        if (newColMvVirt != NULL) {
            Vc7FreeContiguous38Bit(Ext, newColMvVirt, colMvAlloc, MmWriteCombined);
        }
        if (newChromaVirt != NULL) {
            Vc7FreeContiguous38Bit(Ext, newChromaVirt, chromaAlloc, MmWriteCombined);
        }
        if (newVirt != NULL) {
            Vc7FreeContiguous38Bit(Ext, newVirt, lumaAlloc, MmWriteCombined);
        }
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    validTarget = FALSE;
    KeAcquireSpinLock(&Ext->HevcAllocLock, &oldIrql);
    alloc = Vc7Node1FindAllocAuthorizedLocked(Ext, AllocSlot, OwnerProcess, OwnerProcessId, AllowSharedRead);
    if (alloc != NULL && Subslice < alloc->ContigSliceCount && alloc->ContigSlices != NULL) {
        validTarget = TRUE;
        if (alloc->OwnerProcess == NULL && OwnerProcess != NULL &&
            alloc->OwnerProcessId == OwnerProcessId) {
            alloc->OwnerProcess    = OwnerProcess;
            alloc->OwnerProcessSeq = OwnerProcess->ProcessSeq;
        }
        if (!alloc->ContigSlices[Subslice].Allocated) {
            alloc->ContigSlices[Subslice].Virt       = newVirt;
            alloc->ContigSlices[Subslice].Phys       = newPhys;
            alloc->ContigSlices[Subslice].ChromaVirt = newChromaVirt;
            alloc->ContigSlices[Subslice].ChromaPhys = newChromaPhys;
            alloc->ContigSlices[Subslice].ColMvVirt  = newColMvVirt;
            alloc->ContigSlices[Subslice].ColMvPhys  = newColMvPhys;
            alloc->ContigSlices[Subslice].Allocated  = TRUE;
            newVirt       = NULL;
            newChromaVirt = NULL;
            newColMvVirt  = NULL;
            installed     = TRUE;
        }
    }
    KeReleaseSpinLock(&Ext->HevcAllocLock, oldIrql);

    if (installed) {
        (VOID)InterlockedIncrement(&Ext->HevcActiveSlices);
        (VOID)InterlockedAdd64(&Ext->HevcAllocatedBytes, (LONGLONG)needBytes);
    }
    if (newVirt != NULL || newChromaVirt != NULL || newColMvVirt != NULL) {
        Vc7WaitSafeForContigFree(Ext);
        if (newColMvVirt != NULL) {
            Vc7FreeContiguous38Bit(Ext, newColMvVirt, colMvAlloc, MmWriteCombined);
        }
        if (newChromaVirt != NULL) {
            Vc7FreeContiguous38Bit(Ext, newChromaVirt, chromaAlloc, MmWriteCombined);
        }
        if (newVirt != NULL) {
            Vc7FreeContiguous38Bit(Ext, newVirt, lumaAlloc, MmWriteCombined);
        }
    }
    return validTarget ? STATUS_SUCCESS : STATUS_INVALID_USER_BUFFER;
}

_Use_decl_annotations_
VOID
Vc7Node1BindAllocProcessBySlot(
    PVC7_DEVICE_EXTENSION Ext,
    ULONG AllocSlot,
    PVC7_PROCESS_CTX Process
)
{
    KIRQL oldIrql;
    PVC7_ALLOCATION alloc;
    if (Ext == NULL || AllocSlot == 0UL || Process == NULL) {
        return;
    }
    KeAcquireSpinLock(&Ext->HevcAllocLock, &oldIrql);
    alloc = Vc7Node1FindAllocLocked(Ext, AllocSlot, Process, PsGetCurrentProcessId());
    if (alloc != NULL && alloc->OwnerProcess == NULL) {
        alloc->OwnerProcess    = Process;
        alloc->OwnerProcessSeq = Process->ProcessSeq;
    }
    KeReleaseSpinLock(&Ext->HevcAllocLock, oldIrql);
}

_Use_decl_annotations_
VOID
Vc7Node1RegisterSharedOpen(
    PVC7_DEVICE_EXTENSION Ext,
    ULONG AllocSlot,
    PVC7_PROCESS_CTX Process,
    HANDLE ProcessId
)
{
    KIRQL oldIrql;
    PVC7_ALLOCATION alloc;
    HANDLE effPid = (ProcessId != NULL)
                        ? ProcessId
                        : ((Process != NULL) ? Process->ProcessId : NULL);

    if (Ext == NULL || AllocSlot == 0UL || (Process == NULL && effPid == NULL)) {
        return;
    }

    KeAcquireSpinLock(&Ext->HevcAllocLock, &oldIrql);
    alloc = Vc7Node1FindAllocAnyLocked(Ext, AllocSlot);
    if (alloc != NULL) {
        if ((Process != NULL && alloc->OwnerProcess == Process) ||
            (effPid != NULL && alloc->OwnerProcessId == effPid)) {
            if (alloc->OwnerProcess == NULL && Process != NULL) {
                alloc->OwnerProcess    = Process;
                alloc->OwnerProcessSeq = Process->ProcessSeq;
            }
        } else if ((alloc->Flags & VC7_ALLOC_FLAG_SHARED) != 0UL) {
            ULONG freeSlot = RTL_NUMBER_OF(alloc->SharedReaderRefs);
            BOOLEAN matched = FALSE;
            for (ULONG r = 0UL; r < RTL_NUMBER_OF(alloc->SharedReaderRefs); r++) {
                if (alloc->SharedReaderRefs[r] > 0UL) {
                    if ((Process != NULL && alloc->SharedReaders[r] == Process) ||
                        (effPid != NULL && alloc->SharedReaderPids[r] == effPid)) {
                        if (alloc->SharedReaders[r] == NULL && Process != NULL) {
                            alloc->SharedReaders[r]    = Process;
                            alloc->SharedReaderSeqs[r] = Process->ProcessSeq;
                        }
                        if (alloc->SharedReaderPids[r] == NULL && effPid != NULL) {
                            alloc->SharedReaderPids[r] = effPid;
                        }
                        alloc->SharedReaderRefs[r]++;
                        matched = TRUE;
                        break;
                    }
                } else if (freeSlot == RTL_NUMBER_OF(alloc->SharedReaderRefs)) {
                    freeSlot = r;
                }
            }
            if (!matched && freeSlot < RTL_NUMBER_OF(alloc->SharedReaderRefs)) {
                alloc->SharedReaders[freeSlot]    = Process;
                alloc->SharedReaderPids[freeSlot] = effPid;
                alloc->SharedReaderSeqs[freeSlot] = (Process != NULL) ? Process->ProcessSeq : 0ULL;
                alloc->SharedReaderRefs[freeSlot] = 1UL;
            }
        }
    }
    KeReleaseSpinLock(&Ext->HevcAllocLock, oldIrql);
}

_Use_decl_annotations_
VOID
Vc7Node1UnregisterSharedOpen(
    PVC7_DEVICE_EXTENSION Ext,
    ULONG AllocSlot,
    const VC7_PROCESS_CTX *Process,
    HANDLE ProcessId
)
{
    KIRQL oldIrql;
    PVC7_ALLOCATION alloc;
    HANDLE effPid = (ProcessId != NULL)
                        ? ProcessId
                        : ((Process != NULL) ? Process->ProcessId : NULL);

    if (Ext == NULL || AllocSlot == 0UL || (Process == NULL && effPid == NULL)) {
        return;
    }

    KeAcquireSpinLock(&Ext->HevcAllocLock, &oldIrql);
    alloc = Vc7Node1FindAllocAnyLocked(Ext, AllocSlot);
    if (alloc != NULL && (alloc->Flags & VC7_ALLOC_FLAG_SHARED) != 0UL) {
        for (ULONG r = 0UL; r < RTL_NUMBER_OF(alloc->SharedReaderRefs); r++) {
            if (alloc->SharedReaderRefs[r] > 0UL &&
                ((Process != NULL && alloc->SharedReaders[r] == Process) ||
                 (effPid != NULL && alloc->SharedReaderPids[r] == effPid))) {
                alloc->SharedReaderRefs[r]--;
                if (alloc->SharedReaderRefs[r] == 0UL) {
                    alloc->SharedReaders[r]    = NULL;
                    alloc->SharedReaderPids[r] = NULL;
                    alloc->SharedReaderSeqs[r] = 0ULL;
                }
                break;
            }
        }
    }
    KeReleaseSpinLock(&Ext->HevcAllocLock, oldIrql);
}

/* Drain any in-flight Node 1 (BRCM2716) / Node 0 (V3D detile) hardware DMA and
 * invalidate lookahead-prepared physical addresses before returning contiguous
 * SAND128 DPB pages to ntoskrnl. */
_IRQL_requires_max_(PASSIVE_LEVEL)
static VOID
Vc7Node1QuiesceBeforeContigFree(
    _Inout_ PVC7_DEVICE_EXTENSION Ext
)
{
    KIRQL oldIrql;

    if (Ext == NULL) {
        return;
    }

    KeAcquireSpinLock(&Ext->Node1Lock, &oldIrql);
    if (Ext->Node1Ring != NULL) {
        for (ULONG rs = 0UL; rs < VC7_NODE1_RING_SIZE; rs++) {
            if (Ext->Node1Ring[rs].InUse && Ext->Node1Ring[rs].Stage == Vc7Node1StageIdle) {
                Ext->Node1Ring[rs].Phase2Prepared = FALSE;
            }
        }
    }
    KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);

    if (!Ext->Started || Ext->Removing || KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return;
    }

    for (ULONG waitMs = 0UL; waitMs < 500UL; waitMs++) {
        BOOLEAN node1Busy = Ext->Node1JobRunning ||
                            Ext->Node1P1Active ||
                            Ext->Node1P2Active ||
                            (Ext->Node1Head != Ext->Node1Tail) ||
                            (ReadAcquire(&Ext->Node1ActiveHw) != VC7_NODE1_HW_NONE);
        BOOLEAN node0Busy = (ReadAcquire(&Ext->Node0ActiveHw) != VC7_NODE0_HW_NONE);
        if (!node1Busy && !node0Busy) {
            break;
        }
        {
            LARGE_INTEGER delay;
            delay.QuadPart = -10000LL; /* 1 ms */
            (VOID)KeDelayExecutionThread(KernelMode, FALSE, &delay);
        }
    }

    if (Ext->Node1P1Active ||
        Ext->Node1P2Active ||
        (ReadAcquire(&Ext->Node1ActiveHw) != VC7_NODE1_HW_NONE)) {
        (VOID)Vc7Node1ResetEngine(Ext, NULL);
    }
}

_Use_decl_annotations_
VOID
Vc7Node1FreeContigSlices(
    PVC7_DEVICE_EXTENSION Ext,
    PVC7_ALLOCATION Alloc
)
{
    PVC7_CONTIG_SLICE slices = NULL;
    ULONG count = 0UL;
    ULONGLONG totalFreed = 0ULL;
    KIRQL oldIrql;

    if (Ext == NULL || Alloc == NULL || !Alloc->HasContigSlices) {
        return;
    }

    KeAcquireSpinLock(&Ext->HevcAllocLock, &oldIrql);
    if (Alloc->HevcLinkActive) {
        RemoveEntryList(&Alloc->HevcAllocLink);
        Alloc->HevcLinkActive = FALSE;
    }
    slices                  = Alloc->ContigSlices;
    count                   = Alloc->ContigSliceCount;
    Alloc->ContigSlices     = NULL;
    Alloc->ContigSliceCount = 0UL;
    Alloc->HasContigSlices  = FALSE;
    KeReleaseSpinLock(&Ext->HevcAllocLock, oldIrql);

    /* Ensure any Node 0 HwPtSlot that overlaid a detile range marks ONLY those
     * overlaid 4-MB PDEs dirty under MmuLock (< 2 us, 0 WC writes) without touching
     * non-overlaid slots (e.g. dwm.exe) or V3D Hub MMIO at PASSIVE_LEVEL. */
    KeAcquireSpinLock(&Ext->MmuLock, &oldIrql);
    if (Ext->ActiveDetileBindValid) {
        BOOLEAN matchesActive = (slices == NULL) ? TRUE : FALSE;
        if (slices != NULL) {
            for (ULONG s = 0UL; s < count; s++) {
                if (slices[s].Allocated &&
                    (ULONGLONG)slices[s].Phys.QuadPart == Ext->ActiveDetileSlicePhys) {
                    matchesActive = TRUE;
                    break;
                }
            }
        }
        if (matchesActive) {
            Ext->ActiveDetileBindValid = FALSE;
        }
    }
    Vc7MmuInvalidateRootPdHwSlotLocked(Ext, 0ULL);
    KeReleaseSpinLock(&Ext->MmuLock, oldIrql);

    if (slices != NULL) {
        ULONG allocatedCount = 0UL;
        Vc7Node1QuiesceBeforeContigFree(Ext);
        for (ULONG s = 0UL; s < count; s++) {
            if (slices[s].Allocated) {
                allocatedCount++;
                totalFreed += (ULONGLONG)slices[s].TotalBytes;
                Vc7WaitSafeForContigFree(Ext);
                if (slices[s].ColMvVirt != NULL) {
                    Vc7FreeContiguous38Bit(Ext, slices[s].ColMvVirt, slices[s].ColMvAllocBytes, MmWriteCombined);
                    slices[s].ColMvVirt = NULL;
                }
                if (slices[s].ChromaVirt != NULL) {
                    Vc7FreeContiguous38Bit(Ext, slices[s].ChromaVirt, slices[s].ChromaAllocBytes, MmWriteCombined);
                    slices[s].ChromaVirt = NULL;
                }
                if (slices[s].Virt != NULL) {
                    Vc7FreeContiguous38Bit(Ext, slices[s].Virt, slices[s].LumaAllocBytes, MmWriteCombined);
                    slices[s].Virt = NULL;
                }
                slices[s].Allocated = FALSE;
            }
        }
        ExFreePoolWithTag(slices, VC7_POOL_TAG);
        if (allocatedCount > 0UL) {
            (VOID)InterlockedAdd(&Ext->HevcActiveSlices, -(LONG)allocatedCount);
        }
    }

    if (totalFreed > 0ULL) {
        (VOID)InterlockedAdd64(&Ext->HevcAllocatedBytes, -(LONGLONG)totalFreed);
    }
}

/* =========================================================================
 * Node 0 Fast PTE Bind Helper (Vc7CmdHevcDetileBind = 12, 0 Duplicate DRAM)
 * ========================================================================= */

_Use_decl_annotations_
NTSTATUS
Vc7Node1ValidateDetileBind(
    PVC7_DEVICE_EXTENSION Ext,
    ULONGLONG RootPdPhys,
    PVC7_PROCESS_CTX OwnerProcess,
    HANDLE OwnerProcessId,
    const VC7_CMD_PACKET *Pkt
)
{
    KIRQL oldIrql;
    PVC7_ALLOCATION alloc;
    ULONGLONG targetVa;
    ULONGLONG byteLen;
    ULONG srcOff;
    BOOLEAN ok = FALSE;

    if (Ext == NULL || Pkt == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    targetVa = Pkt->u.HevcDetileBind.TargetGpuVa;
    byteLen  = Pkt->u.HevcDetileBind.ByteLength;
    srcOff   = Pkt->u.HevcDetileBind.SourceByteOffset;

    if (targetVa < VC7_USER_GPU_VA_MIN || targetVa >= VC7_USER_GPU_VA_LIMIT ||
        (targetVa & (V3D_MMU_PAGE_SIZE - 1ULL)) != 0ULL ||
        byteLen == 0ULL || byteLen > VC7_USER_GPU_VA_LIMIT ||
        (byteLen & (V3D_MMU_PAGE_SIZE - 1ULL)) != 0ULL ||
        (targetVa + byteLen) > VC7_USER_GPU_VA_LIMIT ||
        (srcOff & (V3D_MMU_PAGE_SIZE - 1UL)) != 0UL) {
        return STATUS_INVALID_PARAMETER;
    }

    if (!Vc7MmuValidateUserRange(Ext, RootPdPhys, targetVa, byteLen, FALSE)) {
        return STATUS_ACCESS_VIOLATION;
    }

    if ((Pkt->u.HevcDetileBind.BindFlags & VC7_HEVC_BIND_FLAG_UNBIND) != 0UL) {
        return STATUS_SUCCESS;
    }

    {
        ULONG srcSlot = Pkt->u.HevcDetileBind.SourceAllocSlot;
        ULONG srcSub  = Pkt->u.HevcDetileBind.SourceSubslice;
        BOOLEAN readOnlyBind = ((Pkt->u.HevcDetileBind.BindFlags & VC7_HEVC_BIND_FLAG_READONLY) != 0UL);
        HANDLE effPid = (OwnerProcessId != NULL)
                            ? OwnerProcessId
                            : ((KeGetCurrentIrql() < DISPATCH_LEVEL) ? PsGetCurrentProcessId() : NULL);
        BOOLEAN needEnsure = FALSE;

        KeAcquireSpinLock(&Ext->HevcAllocLock, &oldIrql);
        alloc = Vc7Node1FindAllocAuthorizedLocked(Ext, srcSlot, OwnerProcess, effPid, readOnlyBind);
        if (alloc != NULL) {
            if (alloc->OwnerProcess == NULL && OwnerProcess != NULL &&
                alloc->OwnerProcessId == effPid) {
                alloc->OwnerProcess    = OwnerProcess;
                alloc->OwnerProcessSeq = OwnerProcess->ProcessSeq;
            }
            if (srcSub < alloc->ContigSliceCount &&
                alloc->ContigSlices != NULL &&
                alloc->ContigSlices[srcSub].Allocated &&
                alloc->ContigSlices[srcSub].Virt != NULL) {
                const VC7_CONTIG_SLICE *sl = &alloc->ContigSlices[srcSub];
                if ((ULONGLONG)srcOff <= (ULONGLONG)sl->TotalBytes &&
                    byteLen <= ((ULONGLONG)sl->TotalBytes - (ULONGLONG)srcOff)) {
                    ok = TRUE;
                }
            } else if (srcSub < alloc->ContigSliceCount && alloc->ContigSlices != NULL) {
                needEnsure = TRUE;
            }
        }
        KeReleaseSpinLock(&Ext->HevcAllocLock, oldIrql);

        if (!ok && needEnsure && KeGetCurrentIrql() == PASSIVE_LEVEL &&
            NT_SUCCESS(Vc7Node1EnsureSliceAllocated(Ext, srcSlot, srcSub, OwnerProcess, effPid, readOnlyBind))) {
            KeAcquireSpinLock(&Ext->HevcAllocLock, &oldIrql);
            alloc = Vc7Node1FindAllocAuthorizedLocked(Ext, srcSlot, OwnerProcess, effPid, readOnlyBind);
            if (alloc != NULL &&
                srcSub < alloc->ContigSliceCount &&
                alloc->ContigSlices != NULL &&
                alloc->ContigSlices[srcSub].Allocated &&
                alloc->ContigSlices[srcSub].Virt != NULL) {
                const VC7_CONTIG_SLICE *sl = &alloc->ContigSlices[srcSub];
                if ((ULONGLONG)srcOff <= (ULONGLONG)sl->TotalBytes &&
                    byteLen <= ((ULONGLONG)sl->TotalBytes - (ULONGLONG)srcOff)) {
                    ok = TRUE;
                }
            }
            KeReleaseSpinLock(&Ext->HevcAllocLock, oldIrql);
        }
    }

    return ok ? STATUS_SUCCESS : STATUS_ACCESS_VIOLATION;
}

_Use_decl_annotations_
NTSTATUS
Vc7Node1ExecuteDetileBind(
    PVC7_DEVICE_EXTENSION Ext,
    ULONGLONG RootPdPhys,
    const VC7_PROCESS_CTX *OwnerProcess,
    HANDLE OwnerProcessId,
    const VC7_CMD_PACKET *Pkt
)
{
    ULONGLONG targetVa;
    ULONGLONG byteLen;
    ULONG srcOff;
    ULONGLONG slicePhys = 0ULL;
    ULONGLONG chromaPhys = 0ULL;
    ULONGLONG colMvPhys = 0ULL;
    ULONG chromaOff = 0UL;
    ULONG colMvOff = 0UL;
    KIRQL oldIrql;
    BOOLEAN found = FALSE;
    BOOLEAN readOnly;
    PULONG ptVirt = NULL;
    const ULONG maxPages = VC7_USER_PDE_COUNT * VC7_L0_PTE_COUNT;

    if (Ext == NULL || Pkt == NULL || RootPdPhys == 0ULL) {
        return STATUS_INVALID_PARAMETER;
    }

    targetVa = Pkt->u.HevcDetileBind.TargetGpuVa;
    byteLen  = Pkt->u.HevcDetileBind.ByteLength;
    srcOff   = Pkt->u.HevcDetileBind.SourceByteOffset;
    readOnly = ((Pkt->u.HevcDetileBind.BindFlags & VC7_HEVC_BIND_FLAG_READONLY) != 0UL);

    if ((Pkt->u.HevcDetileBind.BindFlags & VC7_HEVC_BIND_FLAG_UNBIND) != 0UL) {
        KeAcquireSpinLock(&Ext->MmuLock, &oldIrql);
        if (Ext->ActiveDetileBindValid && Ext->ActiveDetileRootPd == RootPdPhys) {
            Ext->ActiveDetileBindValid = FALSE;
        }
        Vc7MmuInvalidateRootPdHwSlotLocked(Ext, RootPdPhys);
        KeReleaseSpinLock(&Ext->MmuLock, oldIrql);
        (VOID)Vc7MmuSyncProcessToHw(Ext, RootPdPhys, FALSE);
        return STATUS_SUCCESS;
    }

    KeAcquireSpinLock(&Ext->HevcAllocLock, &oldIrql);
    {
        PVC7_ALLOCATION a = Vc7Node1FindAllocAuthorizedLocked(
            Ext,
            Pkt->u.HevcDetileBind.SourceAllocSlot,
            OwnerProcess,
            OwnerProcessId,
            readOnly
        );
        if (a != NULL &&
            Pkt->u.HevcDetileBind.SourceSubslice < a->ContigSliceCount &&
            a->ContigSlices != NULL) {
            const VC7_CONTIG_SLICE *sl = &a->ContigSlices[Pkt->u.HevcDetileBind.SourceSubslice];
            if (sl->Allocated && sl->Phys.QuadPart != 0LL &&
                (ULONGLONG)srcOff <= (ULONGLONG)sl->TotalBytes &&
                byteLen <= ((ULONGLONG)sl->TotalBytes - (ULONGLONG)srcOff)) {
                slicePhys  = (ULONGLONG)sl->Phys.QuadPart;
                chromaPhys = (ULONGLONG)sl->ChromaPhys.QuadPart;
                colMvPhys  = (ULONGLONG)sl->ColMvPhys.QuadPart;
                chromaOff  = sl->ChromaOffset;
                colMvOff   = sl->ColMvOffset;
                found      = TRUE;
            }
        }
    }
    KeReleaseSpinLock(&Ext->HevcAllocLock, oldIrql);

    if (!found || slicePhys == 0ULL) {
        return STATUS_ACCESS_VIOLATION;
    }

    KeAcquireSpinLock(&Ext->MmuLock, &oldIrql);
    if (Ext->ActiveDetileBindValid &&
        (Ext->ActiveDetileRootPd != RootPdPhys ||
         Ext->ActiveDetileTargetVa != targetVa ||
         Ext->ActiveDetileByteLen != byteLen)) {
        ULONGLONG prevDetileRootPd = Ext->ActiveDetileRootPd;
        Ext->ActiveDetileBindValid = FALSE;
        Vc7MmuInvalidateRootPdHwSlotLocked(Ext, prevDetileRootPd);
    }
    KeReleaseSpinLock(&Ext->MmuLock, oldIrql);

    if (!Vc7MmuSyncProcessToHw(Ext, RootPdPhys, FALSE)) {
        return STATUS_UNSUCCESSFUL;
    }

    {
        PVC7_HW_PT_SLOT boundSlot = NULL;
        KeAcquireSpinLock(&Ext->MmuLock, &oldIrql);
        if (Ext->HwPtSlots != NULL) {
            for (ULONG i = 0UL; i < Ext->HwPtSlotCount; i++) {
                if (Ext->HwPtSlots[i].OwnerRootPdPhys == RootPdPhys &&
                    Ext->HwPtSlots[i].PtVirt != NULL) {
                    boundSlot = &Ext->HwPtSlots[i];
                    ptVirt    = boundSlot->PtVirt;
                    break;
                }
            }
        }
        if (ptVirt == NULL && Ext->ActiveRootPdPhys == RootPdPhys) {
            ptVirt = Ext->MmuPtVirt;
        }
        if (ptVirt != NULL) {
            ULONG pteFlags  = V3D_PTE_VALID | (readOnly ? 0UL : V3D_PTE_WRITEABLE);
            ULONG pageCount = (ULONG)(byteLen >> V3D_MMU_PAGE_SHIFT);
            ULONG startPage = (ULONG)(targetVa >> V3D_MMU_PAGE_SHIFT);
            if (pageCount == 0UL || startPage >= maxPages || pageCount > (maxPages - startPage)) {
                ptVirt = NULL;
            } else {
                ULONG endPage = startPage + pageCount;
                if (boundSlot != NULL) {
                    Vc7MmuRecordDetileOverlayPages(
                        &boundSlot->DetileOverlayActive,
                        boundSlot->DetilePdeMask,
                        startPage,
                        endPage
                    );
                } else {
                    Vc7MmuRecordDetileOverlayPages(
                        &Ext->HwPtDetileOverlayActive,
                        Ext->HwPtDetilePdeMask,
                        startPage,
                        endPage
                    );
                }
                Ext->ActiveDetileBindValid  = TRUE;
                Ext->ActiveDetileReadOnly   = readOnly;
                Ext->ActiveDetileSrcOff     = srcOff;
                Ext->ActiveDetileChromaOff  = chromaOff;
                Ext->ActiveDetileColMvOff   = colMvOff;
                Ext->ActiveDetileRootPd     = RootPdPhys;
                Ext->ActiveDetileTargetVa   = targetVa;
                Ext->ActiveDetileByteLen    = byteLen;
                Ext->ActiveDetileSlicePhys  = slicePhys;
                Ext->ActiveDetileChromaPhys = chromaPhys;
                Ext->ActiveDetileColMvPhys  = colMvPhys;
                for (ULONG idx = startPage; idx < endPage && idx < maxPages; idx++) {
                    ULONGLONG relOff = (ULONGLONG)srcOff + ((ULONGLONG)(idx - startPage) << V3D_MMU_PAGE_SHIFT);
                    ULONGLONG pa = Vc7MapSliceRelOffToPhys(
                        slicePhys, chromaPhys, colMvPhys, chromaOff, colMvOff, relOff);
                    ptVirt[idx] = (ULONG)(pa >> V3D_MMU_PAGE_SHIFT) | pteFlags;
                }
                __dsb(_ARM64_BARRIER_SY);
            }
        }
        KeReleaseSpinLock(&Ext->MmuLock, oldIrql);
    }

    if (ptVirt == NULL) {
        return STATUS_UNSUCCESSFUL;
    }

    if (InterlockedCompareExchange(&Ext->V3dMmioActive, 0, 0) != 0) {
        Vc7V3dMmuConfigureAndFlush(Ext, V3D_MMU_PAGE_SHIFT);
    }
    return STATUS_SUCCESS;
}

/* =========================================================================
 * Lazy Phase-1 PU/COEFF Scratch Ring (32 MB -> 64 MB), CmdBuf & Bitstream
 * ========================================================================= */

_IRQL_requires_max_(PASSIVE_LEVEL)
static NTSTATUS
Vc7Node1AllocScratchResourcesLocked(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ BOOLEAN GrowTo64Mb
)
{
    SIZE_T puNeed    = GrowTo64Mb ? (SIZE_T)VC7_HEVC_SCRATCH_MAX_PU_BYTES : (SIZE_T)VC7_HEVC_SCRATCH_INIT_PU_BYTES;
    SIZE_T coeffNeed = GrowTo64Mb ? (SIZE_T)VC7_HEVC_SCRATCH_MAX_COEFF_BYTES : (SIZE_T)VC7_HEVC_SCRATCH_INIT_COEFF_BYTES;
    PVOID newPuVirt = NULL, newCoeffVirt = NULL;
    PHYSICAL_ADDRESS newPuPhys = { 0 }, newCoeffPhys = { 0 };

    if (Ext->HevcPuVirt != NULL && Ext->HevcPuBytes >= puNeed &&
        Ext->HevcCoeffVirt != NULL && Ext->HevcCoeffBytes >= coeffNeed &&
        Ext->HevcCmdBufVirt != NULL && Ext->HevcBsVirt != NULL &&
        Ext->HevcPicDescScratch != NULL) {
        return STATUS_SUCCESS;
    }

    if (Ext->HevcPuVirt == NULL || Ext->HevcPuBytes < puNeed) {
        static const SIZE_T s_PuLadderInit[] = {
            (SIZE_T)VC7_HEVC_SCRATCH_INIT_PU_BYTES,
            (SIZE_T)(4ULL * 1024ULL * 1024ULL)
        };
        static const SIZE_T s_PuLadderGrow[] = {
            (SIZE_T)VC7_HEVC_SCRATCH_MAX_PU_BYTES,
            (SIZE_T)(8ULL * 1024ULL * 1024ULL),
            (SIZE_T)(6ULL * 1024ULL * 1024ULL)
        };
        const SIZE_T *puLadder = GrowTo64Mb ? s_PuLadderGrow : s_PuLadderInit;
        ULONG nPuLadder        = GrowTo64Mb ? RTL_NUMBER_OF(s_PuLadderGrow) : RTL_NUMBER_OF(s_PuLadderInit);

        for (ULONG li = 0UL; li < nPuLadder; li++) {
            if (Ext->HevcPuVirt != NULL && puLadder[li] <= Ext->HevcPuBytes) {
                break;
            }
            newPuVirt = Vc7AllocContiguous38Bit(Ext, puLadder[li], MmWriteCombined, &newPuPhys);
            if (newPuVirt != NULL) {
                puNeed = puLadder[li];
                break;
            }
        }
        if (newPuVirt == NULL) {
            return STATUS_INSUFFICIENT_RESOURCES;
        }
    }

    if (Ext->HevcCoeffVirt == NULL || Ext->HevcCoeffBytes < coeffNeed) {
        static const SIZE_T s_CoeffLadderInit[] = {
            (SIZE_T)(26ULL * 1024ULL * 1024ULL),
            (SIZE_T)(16ULL * 1024ULL * 1024ULL),
            (SIZE_T)(12ULL * 1024ULL * 1024ULL),
            (SIZE_T)(8ULL  * 1024ULL * 1024ULL)
        };
        static const SIZE_T s_CoeffLadderGrow[] = {
            (SIZE_T)(52ULL * 1024ULL * 1024ULL),
            (SIZE_T)(32ULL * 1024ULL * 1024ULL),
            (SIZE_T)(24ULL * 1024ULL * 1024ULL)
        };
        const SIZE_T *ladder = GrowTo64Mb ? s_CoeffLadderGrow : s_CoeffLadderInit;
        ULONG nLadder        = GrowTo64Mb ? RTL_NUMBER_OF(s_CoeffLadderGrow) : RTL_NUMBER_OF(s_CoeffLadderInit);

        for (ULONG li = 0UL; li < nLadder; li++) {
            if (Ext->HevcCoeffVirt != NULL && ladder[li] <= Ext->HevcCoeffBytes) {
                break;
            }
            newCoeffVirt = Vc7AllocContiguous38Bit(Ext, ladder[li], MmWriteCombined, &newCoeffPhys);
            if (newCoeffVirt != NULL) {
                coeffNeed = ladder[li];
                break;
            }
        }
        if (newCoeffVirt == NULL) {
            if (newPuVirt != NULL) {
                Vc7FreeContiguous38Bit(Ext, newPuVirt, puNeed, MmWriteCombined);
            }
            return STATUS_INSUFFICIENT_RESOURCES;
        }
    }

    if (Ext->HevcCmdBufVirt == NULL) {
        Ext->HevcCmdBufVirt = Vc7AllocContiguous38Bit(
            Ext,
            (SIZE_T)VC7_HEVC_CMDBUF_BYTES,
            MmWriteCombined,
            &Ext->HevcCmdBufPhys
        );
        if (Ext->HevcCmdBufVirt == NULL) {
            if (newPuVirt != NULL) {
                Vc7FreeContiguous38Bit(Ext, newPuVirt, puNeed, MmWriteCombined);
            }
            if (newCoeffVirt != NULL) {
                Vc7FreeContiguous38Bit(Ext, newCoeffVirt, coeffNeed, MmWriteCombined);
            }
            return STATUS_INSUFFICIENT_RESOURCES;
        }
        Ext->HevcCmdBufBytes = (SIZE_T)VC7_HEVC_CMDBUF_BYTES;
    }

    if (Ext->HevcBsVirt == NULL) {
        static const SIZE_T s_BsLadderInit[] = {
            (SIZE_T)VC7_HEVC_BS_INIT_BYTES,
            (SIZE_T)(2ULL * 1024ULL * 1024ULL)
        };
        SIZE_T bsChosen = 0;

        for (ULONG li = 0UL; li < RTL_NUMBER_OF(s_BsLadderInit); li++) {
            Ext->HevcBsVirt = Vc7AllocContiguous38Bit(
                Ext,
                s_BsLadderInit[li],
                MmWriteCombined,
                &Ext->HevcBsPhys
            );
            if (Ext->HevcBsVirt != NULL) {
                bsChosen = s_BsLadderInit[li];
                break;
            }
        }
        if (Ext->HevcBsVirt == NULL) {
            if (newPuVirt != NULL) {
                Vc7FreeContiguous38Bit(Ext, newPuVirt, puNeed, MmWriteCombined);
            }
            if (newCoeffVirt != NULL) {
                Vc7FreeContiguous38Bit(Ext, newCoeffVirt, coeffNeed, MmWriteCombined);
            }
            return STATUS_INSUFFICIENT_RESOURCES;
        }
        Ext->HevcBsBytes = bsChosen;
    }

    if (Ext->HevcPicDescScratch == NULL) {
        SIZE_T pdMax = sizeof(VC7_HEVC_PIC_DESC) +
                       ((SIZE_T)(VC7_HEVC_MAX_SLICES - 1UL) * sizeof(VC7_HEVC_SLICE_DESC));
        Ext->HevcPicDescScratch = (PVC7_HEVC_PIC_DESC)ExAllocatePool2(
            POOL_FLAG_NON_PAGED,
            pdMax,
            VC7_POOL_TAG
        );
        if (Ext->HevcPicDescScratch == NULL) {
            if (newPuVirt != NULL) {
                Vc7FreeContiguous38Bit(Ext, newPuVirt, puNeed, MmWriteCombined);
            }
            if (newCoeffVirt != NULL) {
                Vc7FreeContiguous38Bit(Ext, newCoeffVirt, coeffNeed, MmWriteCombined);
            }
            return STATUS_INSUFFICIENT_RESOURCES;
        }
        Ext->HevcPicDescScratchBytes = pdMax;
    }

    if (newPuVirt != NULL) {
        if (Ext->HevcPuVirt != NULL) {
            Vc7WaitSafeForContigFree(Ext);
            Vc7FreeContiguous38Bit(Ext, Ext->HevcPuVirt, Ext->HevcPuBytes, MmWriteCombined);
        }
        Ext->HevcPuVirt  = newPuVirt;
        Ext->HevcPuPhys  = newPuPhys;
        Ext->HevcPuBytes = puNeed;
    }
    if (newCoeffVirt != NULL) {
        if (Ext->HevcCoeffVirt != NULL) {
            Vc7WaitSafeForContigFree(Ext);
            Vc7FreeContiguous38Bit(Ext, Ext->HevcCoeffVirt, Ext->HevcCoeffBytes, MmWriteCombined);
        }
        Ext->HevcCoeffVirt  = newCoeffVirt;
        Ext->HevcCoeffPhys  = newCoeffPhys;
        Ext->HevcCoeffBytes = coeffNeed;
    }

    if (GrowTo64Mb) {
        (VOID)InterlockedIncrement64(&Ext->Node1ScratchGrows);
    }
    return STATUS_SUCCESS;
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static VOID
Vc7Node1FreeScratchResourcesLocked(
    _Inout_ PVC7_DEVICE_EXTENSION Ext
)
{
    if (Ext->HevcPuVirt != NULL) {
        Vc7WaitSafeForContigFree(Ext);
        Vc7FreeContiguous38Bit(Ext, Ext->HevcPuVirt, Ext->HevcPuBytes, MmWriteCombined);
        Ext->HevcPuVirt          = NULL;
        Ext->HevcPuPhys.QuadPart = 0;
        Ext->HevcPuBytes         = 0;
    }
    if (Ext->HevcCoeffVirt != NULL) {
        Vc7WaitSafeForContigFree(Ext);
        Vc7FreeContiguous38Bit(Ext, Ext->HevcCoeffVirt, Ext->HevcCoeffBytes, MmWriteCombined);
        Ext->HevcCoeffVirt          = NULL;
        Ext->HevcCoeffPhys.QuadPart = 0;
        Ext->HevcCoeffBytes         = 0;
    }
    if (Ext->HevcCmdBufVirt != NULL) {
        Vc7WaitSafeForContigFree(Ext);
        Vc7FreeContiguous38Bit(Ext, Ext->HevcCmdBufVirt, Ext->HevcCmdBufBytes, MmWriteCombined);
        Ext->HevcCmdBufVirt          = NULL;
        Ext->HevcCmdBufPhys.QuadPart = 0;
        Ext->HevcCmdBufBytes         = 0;
    }
    if (Ext->HevcBsVirt != NULL) {
        Vc7WaitSafeForContigFree(Ext);
        Vc7FreeContiguous38Bit(Ext, Ext->HevcBsVirt, Ext->HevcBsBytes, MmWriteCombined);
        Ext->HevcBsVirt          = NULL;
        Ext->HevcBsPhys.QuadPart = 0;
        Ext->HevcBsBytes         = 0;
    }
    if (Ext->HevcPicDescScratch != NULL) {
        ExFreePoolWithTag(Ext->HevcPicDescScratch, VC7_POOL_TAG);
        Ext->HevcPicDescScratch      = NULL;
        Ext->HevcPicDescScratchBytes = 0;
    }
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static NTSTATUS
Vc7Node1GrowBitstreamLocked(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ SIZE_T NeededBytes
)
{
    SIZE_T newBytes = (NeededBytes + 65535ULL) & ~65535ULL;
    PVOID newVirt;
    PHYSICAL_ADDRESS newPhys = { 0 };

    if (newBytes > (2ULL * (SIZE_T)VC7_HEVC_BS_MAX_BYTES)) {
        return STATUS_INVALID_PARAMETER;
    }
    if (Ext->HevcBsVirt != NULL && Ext->HevcBsBytes >= newBytes) {
        return STATUS_SUCCESS;
    }
    if (newBytes < (SIZE_T)VC7_HEVC_BS_INIT_BYTES) {
        newBytes = (SIZE_T)VC7_HEVC_BS_INIT_BYTES;
    }

    newVirt = Vc7AllocContiguous38Bit(Ext, newBytes, MmWriteCombined, &newPhys);
    if (newVirt == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    if (Ext->HevcBsVirt != NULL) {
        Vc7WaitSafeForContigFree(Ext);
        Vc7FreeContiguous38Bit(Ext, Ext->HevcBsVirt, Ext->HevcBsBytes, MmWriteCombined);
    }
    Ext->HevcBsVirt  = newVirt;
    Ext->HevcBsPhys  = newPhys;
    Ext->HevcBsBytes = newBytes;
    return STATUS_SUCCESS;
}

/* =========================================================================
 * Dynamic RPI_CLK_ID_HEVC (11) Clock Governor (Active Turbo <-> 250 ms Idle)
 * ========================================================================= */

_IRQL_requires_max_(PASSIVE_LEVEL)
static VOID
Vc7HevcClkApplyTarget(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ BOOLEAN Boost
)
{
    ULONG targetHz;
    ULONG actualHz = 0UL;
    NTSTATUS st;

    if (Ext == NULL) {
        return;
    }

    KeEnterCriticalRegion();
    (VOID)KeWaitForSingleObject(&Ext->MboxLockEvent, Executive, KernelMode, FALSE, NULL);

    targetHz = Boost ? Ext->HevcMaxClockHz : Ext->HevcMinClockHz;
    if (targetHz == 0UL) {
        targetHz = 500000000UL;
    }

    (VOID)Vc7MboxSetClockState(RPI_CLK_ID_HEVC, TRUE);
    st = Vc7MboxSetClockRate(RPI_CLK_ID_HEVC, targetHz, &actualHz);
    if (NT_SUCCESS(st) && actualHz != 0UL) {
        (VOID)InterlockedExchange((volatile LONG *)&Ext->HevcClockHz, (LONG)actualHz);
    } else if (NT_SUCCESS(st)) {
        (VOID)InterlockedExchange((volatile LONG *)&Ext->HevcClockHz, (LONG)targetHz);
    }
    (VOID)InterlockedExchange(&Ext->HevcClkBoosted, Boost ? 1L : 0L);

    (VOID)KeSetEvent(&Ext->MboxLockEvent, 0, FALSE);
    KeLeaveCriticalRegion();
}

_IRQL_requires_max_(DISPATCH_LEVEL)
static VOID
Vc7Node1QueueWork(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ LONG Flags
)
{
    if (Ext == NULL || Ext->HevcWorkItem == NULL ||
        !Ext->Node1Ready || !Ext->Started || Ext->Removing) {
        return;
    }
    if (!Vc7WorkRundownTryAcquire(&Ext->HevcWorkActive)) {
        return;
    }
    if (!Ext->Node1Ready || !Ext->Started || Ext->Removing) {
        Vc7WorkRundownRelease(&Ext->HevcWorkActive, &Ext->HevcWorkIdleEvent);
        return;
    }
    (VOID)InterlockedOr(&Ext->HevcWorkFlags, Flags);
    if (InterlockedCompareExchange(&Ext->HevcWorkQueued, 1L, 0L) == 0L) {
        IoQueueWorkItem(Ext->HevcWorkItem, Vc7Node1WorkItemRoutine, CriticalWorkQueue, Ext);
    } else {
        Vc7WorkRundownRelease(&Ext->HevcWorkActive, &Ext->HevcWorkIdleEvent);
    }
}

_Use_decl_annotations_
static VOID
Vc7HevcClkIdleTimerCallback(
    PEX_TIMER Timer,
    PVOID Context
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)Context;
    BOOLEAN busy;
    UNREFERENCED_PARAMETER(Timer);

    if (ext == NULL) {
        return;
    }

    (VOID)InterlockedExchange(&ext->HevcClkTimerArmed, 0L);
    if (ReadAcquire(&ext->HevcClkReady) == 0L || !ext->Started || ext->Removing) {
        return;
    }

    busy = (ReadNoFence(&ext->Node1ActiveHw) != VC7_NODE1_HW_NONE) ||
           (ext->Node1JobRunning != FALSE) ||
           (ext->Node1Head != ext->Node1Tail);

    if (busy) {
        if (ext->HevcClkIdleTimer != NULL &&
            InterlockedCompareExchange(&ext->HevcClkTimerArmed, 1L, 0L) == 0L) {
            (VOID)ExSetTimer(ext->HevcClkIdleTimer, VC7_HEVC_CLK_IDLE_TICK_100NS, 0LL, NULL);
        }
        return;
    }

    (VOID)InterlockedExchange(&ext->HevcClkDesiredBoost, 0L);
    Vc7Node1QueueWork(ext, VC7_HEVC_WORK_CLK_DROP);
}

static VOID
Vc7HevcClkTouchActive(
    _Inout_ PVC7_DEVICE_EXTENSION Ext
)
{
    if (Ext == NULL || ReadNoFence(&Ext->HevcClkReady) == 0L) {
        return;
    }
    if (InterlockedExchange(&Ext->HevcClkDesiredBoost, 1L) == 0L ||
        ReadNoFence(&Ext->HevcClkBoosted) == 0L) {
        Vc7Node1QueueWork(Ext, VC7_HEVC_WORK_CLK_BOOST);
    }
    if (Ext->HevcClkIdleTimer != NULL &&
        InterlockedCompareExchange(&Ext->HevcClkTimerArmed, 1L, 0L) == 0L) {
        (VOID)ExSetTimer(Ext->HevcClkIdleTimer, VC7_HEVC_CLK_IDLE_TICK_100NS, 0LL, NULL);
    }
}

/* =========================================================================
 * Node 1 Context Lifecycle (Lazy 32 MB Scratch Alloc / 100% Free on Last Close)
 * ========================================================================= */

_Use_decl_annotations_
NTSTATUS
Vc7Node1OnContextCreate(
    PVC7_DEVICE_EXTENSION Ext
)
{
    NTSTATUS status = STATUS_SUCCESS;

    if (Ext == NULL || !Ext->Node1Ready) {
        return STATUS_DEVICE_NOT_READY;
    }

    KeEnterCriticalRegion();
    (VOID)KeWaitForSingleObject(&Ext->HevcResourceMutex, Executive, KernelMode, FALSE, NULL);

    if (Ext->HevcContextCount == 0L) {
        status = Vc7Node1AllocScratchResourcesLocked(Ext, FALSE);
        if (NT_SUCCESS(status)) {
            /* Boost RPI_CLK_ID_HEVC synchronously at PASSIVE_LEVEL before enabling IRQs / DMA */
            (VOID)InterlockedExchange(&Ext->HevcClkDesiredBoost, 1L);
            Vc7HevcClkApplyTarget(Ext, TRUE);
            Vc7Node1EnableHwIrqs(Ext);
        }
    }
    if (NT_SUCCESS(status)) {
        (VOID)InterlockedIncrement(&Ext->HevcContextCount);
    }

    KeReleaseMutex(&Ext->HevcResourceMutex, FALSE);
    KeLeaveCriticalRegion();
    return status;
}

_Use_decl_annotations_
VOID
Vc7Node1OnContextDestroy(
    PVC7_DEVICE_EXTENSION Ext
)
{
    LONG rem;
    if (Ext == NULL) {
        return;
    }

    KeEnterCriticalRegion();
    (VOID)KeWaitForSingleObject(&Ext->HevcResourceMutex, Executive, KernelMode, FALSE, NULL);

    rem = InterlockedDecrement(&Ext->HevcContextCount);
    if (rem <= 0L) {
        (VOID)InterlockedExchange(&Ext->HevcContextCount, 0L);

        /* Wait for any in-flight hardware decode to drain before freeing scratch buffers */
        for (ULONG waitMs = 0UL; waitMs < 200UL; waitMs++) {
            if (!Ext->Node1JobRunning && !Ext->Node1P1Active && !Ext->Node1P2Active &&
                Ext->Node1Head == Ext->Node1Tail &&
                ReadAcquire(&Ext->Node1ActiveHw) == VC7_NODE1_HW_NONE) {
                break;
            }
            {
                LARGE_INTEGER delay;
                delay.QuadPart = -10000LL; /* 1 ms */
                (VOID)KeDelayExecutionThread(KernelMode, FALSE, &delay);
            }
        }
        if (Ext->Node1P1Active || Ext->Node1P2Active ||
            ReadAcquire(&Ext->Node1ActiveHw) != VC7_NODE1_HW_NONE) {
            (VOID)Vc7Node1ResetEngine(Ext, NULL);
        }
        Vc7Node1DisableHwIrqs(Ext);
        (VOID)InterlockedAnd(&Ext->HevcWorkFlags, ~(VC7_HEVC_WORK_GROW_SCRATCH |
                                                    VC7_HEVC_WORK_GROW_BITSTREAM |
                                                    VC7_HEVC_WORK_CLK_BOOST));
        /* Quiesce any in-flight Node1Dpc across all cores BEFORE freeing scratch/bitstream buffers */
        (VOID)InterlockedExchange(&Ext->Node1InReset, 1L);
        (VOID)KeRemoveQueueDpc(&Ext->Node1Dpc);
        KeFlushQueuedDpcs();
        for (ULONG spin = 0UL; spin < 2000UL && ReadAcquire(&Ext->Node1DpcActive) != 0L; spin++) {
            KeStallExecutionProcessor(1);
        }
        Vc7Node1FreeScratchResourcesLocked(Ext);
        (VOID)InterlockedExchange(&Ext->Node1InReset, 0L);
        (VOID)InterlockedExchange(&Ext->HevcClkDesiredBoost, 0L);
        if (Ext->HevcClkIdleTimer != NULL) {
            (VOID)ExCancelTimer(Ext->HevcClkIdleTimer, NULL);
            (VOID)InterlockedExchange(&Ext->HevcClkTimerArmed, 0L);
        }
        if (ReadAcquire(&Ext->HevcClkBoosted) != 0L && Ext->Started && !Ext->Removing) {
            Vc7HevcClkApplyTarget(Ext, FALSE);
        }
    }

    KeReleaseMutex(&Ext->HevcResourceMutex, FALSE);
    KeLeaveCriticalRegion();
}

/* =========================================================================
 * Strict Validation of VC7_HEVC_PIC_DESC (Single-Copy, TOCTOU-Free)
 * ========================================================================= */

_IRQL_requires_max_(DISPATCH_LEVEL)
static NTSTATUS
Vc7Node1ValidatePicDescContent(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ const VC7_HEVC_PIC_DESC *Pic,
    _In_ ULONG PicDescBytes,
    _In_ ULONG BitstreamBytes,
    _In_ ULONG OutputAllocSlot,
    _In_ ULONG OutputSubslice,
    _In_opt_ const VC7_PROCESS_CTX *OwnerProcess,
    _In_opt_ HANDLE OwnerProcessId
)
{
    ULONG ctbSize, picCtbW, picCtbH, totalCtbs;
    ULONGLONG expectedBytes;
    BOOLEAN is10Bit;
    BOOLEAN refValid[VC7_HEVC_MAX_DPB_REFS];
    KIRQL oldIrql;

    if (Pic == NULL || PicDescBytes < sizeof(VC7_HEVC_PIC_DESC) ||
        BitstreamBytes == 0UL || BitstreamBytes > (ULONG)VC7_HEVC_BS_MAX_BYTES) {
        return STATUS_INVALID_USER_BUFFER;
    }

    if (Pic->Magic != VC7_HEVC_PIC_DESC_MAGIC ||
        Pic->Version != VC7_HEVC_PIC_DESC_VERSION ||
        Pic->SliceCount == 0UL || Pic->SliceCount > VC7_HEVC_MAX_SLICES) {
        return STATUS_INVALID_USER_BUFFER;
    }

    expectedBytes = (ULONGLONG)sizeof(VC7_HEVC_PIC_DESC) +
                    ((ULONGLONG)(Pic->SliceCount - 1UL) * (ULONGLONG)sizeof(VC7_HEVC_SLICE_DESC));
    if (expectedBytes > (ULONGLONG)PicDescBytes || (ULONGLONG)Pic->TotalBytes != expectedBytes) {
        return STATUS_INVALID_USER_BUFFER;
    }

    if (Pic->PicWidth < 16UL || Pic->PicWidth > 4096UL ||
        Pic->PicHeight < 16UL || Pic->PicHeight > 4096UL ||
        (Pic->PicWidth & 1UL) != 0UL || (Pic->PicHeight & 1UL) != 0UL) {
        return STATUS_INVALID_USER_BUFFER;
    }

    if ((Pic->BitDepthLuma != 8U && Pic->BitDepthLuma != 10U) ||
        Pic->BitDepthChroma != Pic->BitDepthLuma) {
        return STATUS_INVALID_USER_BUFFER;
    }
    is10Bit = (Pic->BitDepthLuma == 10U) ? TRUE : FALSE;

    if (Pic->Log2MinLumaCbSize < 3U || Pic->Log2MinLumaCbSize > 6U ||
        Pic->Log2MaxLumaCbSize < 4U || Pic->Log2MaxLumaCbSize > 6U ||
        Pic->Log2MinLumaCbSize > Pic->Log2MaxLumaCbSize ||
        Pic->Log2MinLumaTbSize < 2U || Pic->Log2MinLumaTbSize > 5U ||
        Pic->Log2MaxLumaTbSize < Pic->Log2MinLumaTbSize ||
        Pic->Log2MaxLumaTbSize > 5U ||
        Pic->Log2MaxLumaTbSize > Pic->Log2MaxLumaCbSize ||
        Pic->MaxTransformHierarchyDepthIntra > 4U ||
        Pic->MaxTransformHierarchyDepthInter > 4U) {
        return STATUS_INVALID_USER_BUFFER;
    }

    ctbSize   = 1UL << Pic->Log2MaxLumaCbSize;
    picCtbW   = (Pic->PicWidth + ctbSize - 1UL) / ctbSize;
    picCtbH   = (Pic->PicHeight + ctbSize - 1UL) / ctbSize;
    totalCtbs = picCtbW * picCtbH;
    if (totalCtbs == 0UL) {
        return STATUS_INVALID_USER_BUFFER;
    }

    /* Validate tile grid when tiles enabled */
    if ((Pic->PicFlags & VC7_HEVC_PIC_FLAG_TILES_ENABLED) != 0UL) {
        ULONG sumW = 0UL, sumH = 0UL;
        if (Pic->NumTileColumns == 0U || Pic->NumTileColumns > VC7_HEVC_MAX_TILE_COLS ||
            Pic->NumTileRows == 0U || Pic->NumTileRows > VC7_HEVC_MAX_TILE_ROWS) {
            return STATUS_INVALID_USER_BUFFER;
        }
        for (ULONG c = 0UL; c < Pic->NumTileColumns; c++) {
            if (Pic->TileColWidthCtb[c] == 0U) {
                return STATUS_INVALID_USER_BUFFER;
            }
            sumW += Pic->TileColWidthCtb[c];
        }
        for (ULONG r = 0UL; r < Pic->NumTileRows; r++) {
            if (Pic->TileRowHeightCtb[r] == 0U) {
                return STATUS_INVALID_USER_BUFFER;
            }
            sumH += Pic->TileRowHeightCtb[r];
        }
        if (sumW != picCtbW || sumH != picCtbH) {
            return STATUS_INVALID_USER_BUFFER;
        }
    }

    /* Validate output & DPB reference allocations belong to submitting process */
    RtlZeroMemory(refValid, sizeof(refValid));
    KeAcquireSpinLock((PKSPIN_LOCK)&Ext->HevcAllocLock, &oldIrql);
    {
        PVC7_ALLOCATION outAlloc = Vc7Node1FindAllocLocked(Ext, OutputAllocSlot, OwnerProcess, OwnerProcessId);
        BOOLEAN outOk = FALSE;
        if (outAlloc != NULL && OutputSubslice < outAlloc->ContigSliceCount &&
            outAlloc->ContigSlices != NULL &&
            outAlloc->ContigSlices[OutputSubslice].Allocated &&
            outAlloc->ContigSlices[OutputSubslice].Virt != NULL &&
            outAlloc->Width >= Pic->PicWidth && outAlloc->Height >= Pic->PicHeight &&
            ((is10Bit && outAlloc->DxgiFormat == VC7_DXGI_FMT_P010) ||
             (!is10Bit && outAlloc->DxgiFormat == VC7_DXGI_FMT_NV12))) {
            outOk = TRUE;
        }
        if (!outOk) {
            KeReleaseSpinLock((PKSPIN_LOCK)&Ext->HevcAllocLock, oldIrql);
            return STATUS_INVALID_USER_BUFFER;
        }

        for (ULONG i = 0UL; i < VC7_HEVC_MAX_DPB_REFS; i++) {
            if ((Pic->DpbRefs[i].Flags & VC7_HEVC_REF_FLAG_VALID) != 0UL) {
                PVC7_ALLOCATION refAlloc = Vc7Node1FindAllocLocked(
                    Ext, Pic->DpbRefs[i].AllocSlot, OwnerProcess, OwnerProcessId);
                if (refAlloc == NULL ||
                    Pic->DpbRefs[i].Subslice >= refAlloc->ContigSliceCount ||
                    refAlloc->ContigSlices == NULL ||
                    !refAlloc->ContigSlices[Pic->DpbRefs[i].Subslice].Allocated ||
                    refAlloc->ContigSlices[Pic->DpbRefs[i].Subslice].Virt == NULL) {
                    KeReleaseSpinLock((PKSPIN_LOCK)&Ext->HevcAllocLock, oldIrql);
                    return STATUS_INVALID_USER_BUFFER;
                }
                refValid[i] = TRUE;
            }
        }
    }
    KeReleaseSpinLock((PKSPIN_LOCK)&Ext->HevcAllocLock, oldIrql);

    if (Pic->CollocatedRefDpbIdx != 0xFFU &&
        (Pic->CollocatedRefDpbIdx >= VC7_HEVC_MAX_DPB_REFS || !refValid[Pic->CollocatedRefDpbIdx])) {
        return STATUS_INVALID_USER_BUFFER;
    }

    /* Validate every slice descriptor (overflow-safe bounds + ref indices) */
    for (ULONG s = 0UL; s < Pic->SliceCount; s++) {
        const VC7_HEVC_SLICE_DESC *sl = &Pic->Slices[s];
        if (sl->SliceType > 2U ||
            sl->BitstreamLength < 3UL ||
            sl->BitstreamOffset > BitstreamBytes ||
            sl->BitstreamLength > (BitstreamBytes - sl->BitstreamOffset) ||
            sl->CabacByteOffset < 2UL ||
            sl->CabacByteOffset >= sl->BitstreamLength ||
            sl->SliceSegmentAddr >= totalCtbs ||
            sl->NumRefIdxL0Active > VC7_HEVC_MAX_SLICE_REFS ||
            sl->NumRefIdxL1Active > VC7_HEVC_MAX_SLICE_REFS ||
            sl->MaxNumMergeCand > 5U) {
            return STATUS_INVALID_USER_BUFFER;
        }
        if (s > 0UL && sl->SliceSegmentAddr <= Pic->Slices[s - 1UL].SliceSegmentAddr) {
            return STATUS_INVALID_USER_BUFFER;
        }
        if (sl->SliceType != 2U) {
            for (ULONG r = 0UL; r < sl->NumRefIdxL0Active; r++) {
                if (sl->RefIdxL0[r] >= VC7_HEVC_MAX_DPB_REFS || !refValid[sl->RefIdxL0[r]]) {
                    return STATUS_INVALID_USER_BUFFER;
                }
            }
            if (sl->SliceType == 0U) {
                for (ULONG r = 0UL; r < sl->NumRefIdxL1Active; r++) {
                    if (sl->RefIdxL1[r] >= VC7_HEVC_MAX_DPB_REFS || !refValid[sl->RefIdxL1[r]]) {
                        return STATUS_INVALID_USER_BUFFER;
                    }
                }
            }
        }
    }

    return STATUS_SUCCESS;
}

/* =========================================================================
 * Phase-1 Command-FIFO Builder & Phase-2 Parameter Snapshot (BCM2712 Spec §2)
 * ========================================================================= */

FORCEINLINE BOOLEAN
Vc7HevcCmdEmit(
    _Inout_ PBRCM2716_CMD_ENTRY Buf,
    _Inout_ PULONG Count,
    _In_ ULONG MaxCount,
    _In_ ULONG MmioOffset,
    _In_ ULONG Value
)
{
    if (*Count >= MaxCount) {
        return FALSE;
    }
    Buf[*Count].MmioOffset = MmioOffset;
    Buf[*Count].Value      = Value;
    (*Count)++;
    return TRUE;
}

static BOOLEAN
Vc7HevcEmitCabacSram(
    _Inout_ PBRCM2716_CMD_ENTRY CmdBuf,
    _Inout_ PULONG CmdCount,
    _In_ ULONG MaxCmds,
    _In_ ULONG InitType,
    _In_ LONG SliceQpY
)
{
    UCHAR sram[HEVC_P1_SRAM_CABAC_WORDS * 4UL];
    LONG qp = SliceQpY;

    if (qp < 0L) {
        qp = 0L;
    } else if (qp > 51L) {
        qp = 51L;
    }
    if (InitType > 2UL) {
        InitType = 0UL;
    }

    RtlZeroMemory(sram, sizeof(sram));
    for (ULONG i = 0UL; i < HEVC_P1_SRAM_CABAC_BYTES; i++) {
        LONG initVal     = (LONG)g_HevcCabacInit[InitType][i];
        LONG m           = (initVal >> 4) * 5L - 45L;
        LONG n           = ((initVal & 15L) << 3) - 16L;
        LONG preCtxState = ((m * qp) >> 4) + n;
        ULONG valMps;
        ULONG pStateIdx;
        if (preCtxState < 1L) {
            preCtxState = 1L;
        } else if (preCtxState > 126L) {
            preCtxState = 126L;
        }
        if (preCtxState <= 63L) {
            pStateIdx = (ULONG)(63L - preCtxState);
            valMps    = 0UL;
        } else {
            pStateIdx = (ULONG)(preCtxState - 64L);
            valMps    = 1UL;
        }
        sram[i] = (UCHAR)((pStateIdx << 1) | valMps);
    }

    for (ULONG w = 0UL; w < HEVC_P1_SRAM_CABAC_WORDS; w++) {
        ULONG word = ((ULONG)sram[w * 4UL + 0UL]) |
                     ((ULONG)sram[w * 4UL + 1UL] << 8) |
                     ((ULONG)sram[w * 4UL + 2UL] << 16) |
                     ((ULONG)sram[w * 4UL + 3UL] << 24);
        if (!Vc7HevcCmdEmit(CmdBuf, CmdCount, MaxCmds, HEVC_P1_SRAM_CABAC + (w * 4UL), word)) {
            return FALSE;
        }
    }
    return TRUE;
}

static BOOLEAN
Vc7HevcEmitScalingSram(
    _Inout_ PBRCM2716_CMD_ENTRY CmdBuf,
    _Inout_ PULONG CmdCount,
    _In_ ULONG MaxCmds,
    _In_ const VC7_HEVC_SCALING_MATRIX *Sm
)
{
    ULONG off = HEVC_P1_SRAM_SCALING;

    /* 0x2000..0x205c: 6 x 16B (4x4 raster) */
    for (ULONG m = 0UL; m < 6UL; m++) {
        for (ULONG k = 0UL; k < 16UL; k += 4UL) {
            ULONG w = ((ULONG)Sm->ScalingList4x4[m][k + 0UL]) |
                      ((ULONG)Sm->ScalingList4x4[m][k + 1UL] << 8) |
                      ((ULONG)Sm->ScalingList4x4[m][k + 2UL] << 16) |
                      ((ULONG)Sm->ScalingList4x4[m][k + 3UL] << 24);
            if (!Vc7HevcCmdEmit(CmdBuf, CmdCount, MaxCmds, off, w)) {
                return FALSE;
            }
            off += 4UL;
        }
    }

    /* 0x2060..0x21dc: 6 x 64B (8x8 raster) */
    for (ULONG m = 0UL; m < 6UL; m++) {
        for (ULONG k = 0UL; k < 64UL; k += 4UL) {
            ULONG w = ((ULONG)Sm->ScalingList8x8[m][k + 0UL]) |
                      ((ULONG)Sm->ScalingList8x8[m][k + 1UL] << 8) |
                      ((ULONG)Sm->ScalingList8x8[m][k + 2UL] << 16) |
                      ((ULONG)Sm->ScalingList8x8[m][k + 3UL] << 24);
            if (!Vc7HevcCmdEmit(CmdBuf, CmdCount, MaxCmds, off, w)) {
                return FALSE;
            }
            off += 4UL;
        }
    }

    /* 0x21e0..0x27dc: 6 x 256B (16x16 expanded 2x2 from 8x8, out[0][0] = dc) */
    for (ULONG m = 0UL; m < 6UL; m++) {
        for (ULONG y = 0UL; y < 16UL; y++) {
            for (ULONG x = 0UL; x < 16UL; x += 4UL) {
                UCHAR b[4];
                for (ULONG j = 0UL; j < 4UL; j++) {
                    ULONG xx = x + j;
                    b[j] = (y == 0UL && xx == 0UL)
                               ? Sm->ScalingListDc16x16[m]
                               : Sm->ScalingList16x16[m][(y >> 1) * 8UL + (xx >> 1)];
                }
                {
                    ULONG w = ((ULONG)b[0]) | ((ULONG)b[1] << 8) | ((ULONG)b[2] << 16) | ((ULONG)b[3] << 24);
                    if (!Vc7HevcCmdEmit(CmdBuf, CmdCount, MaxCmds, off, w)) {
                        return FALSE;
                    }
                    off += 4UL;
                }
            }
        }
    }

    /* 0x27e0..0x2fdc: 2 x 1024B (32x32 IntraY & InterY expanded 4x4 from 8x8, out[0][0] = dc) */
    for (ULONG m = 0UL; m < 2UL; m++) {
        for (ULONG y = 0UL; y < 32UL; y++) {
            for (ULONG x = 0UL; x < 32UL; x += 4UL) {
                UCHAR b[4];
                for (ULONG j = 0UL; j < 4UL; j++) {
                    ULONG xx = x + j;
                    b[j] = (y == 0UL && xx == 0UL)
                               ? Sm->ScalingListDc32x32[m]
                               : Sm->ScalingList32x32[m][(y >> 2) * 8UL + (xx >> 2)];
                }
                {
                    ULONG w = ((ULONG)b[0]) | ((ULONG)b[1] << 8) | ((ULONG)b[2] << 16) | ((ULONG)b[3] << 24);
                    if (!Vc7HevcCmdEmit(CmdBuf, CmdCount, MaxCmds, off, w)) {
                        return FALSE;
                    }
                    off += 4UL;
                }
            }
        }
    }

    return TRUE;
}

static BOOLEAN
Vc7HevcEmitSliceSram4000(
    _Inout_ PBRCM2716_CMD_ENTRY CmdBuf,
    _Inout_ PULONG CmdCount,
    _In_ ULONG MaxCmds,
    _In_ ULONG SliceIdx,
    _In_ const VC7_HEVC_PIC_DESC *Pic,
    _In_ const VC7_HEVC_SLICE_DESC *Sl
)
{
    ULONG words[256];
    ULONG n = 0UL;
    ULONG sliceCode = (Sl->SliceType == 2U) ? 1UL : ((Sl->SliceType == 1U) ? 2UL : 3UL);
    ULONG numL0     = (Sl->SliceType == 2U) ? 0UL : (ULONG)Sl->NumRefIdxL0Active;
    ULONG numL1     = (Sl->SliceType == 0U) ? (ULONG)Sl->NumRefIdxL1Active : 0UL;
    ULONG mergeCnt  = (Sl->SliceType == 2U) ? 0UL : (ULONG)Sl->MaxNumMergeCand;
    BOOLEAN hasWp   = ((Sl->Flags & VC7_HEVC_SLICE_FLAG_WEIGHTED_PRED) != 0UL);
    ULONG hdr;

    hdr = (sliceCode & 0x3UL) |
          ((numL0 & 0xFUL) << 2) |
          ((numL1 & 0xFUL) << 6) |
          (((Sl->Flags & VC7_HEVC_SLICE_FLAG_COLLOCATED_FROM_L0) != 0UL) ? (1UL << 10) : 0UL) |
          ((mergeCnt & 0x7UL) << 11) |
          ((Sl->SliceType != 0U) ? (1UL << 14) : 0UL);
    words[n++] = hdr;

    /* L0 references followed by L1 references */
    for (ULONG list = 0UL; list < 2UL; list++) {
        ULONG cnt = (list == 0UL) ? numL0 : numL1;
        const UCHAR *refIdx = (list == 0UL) ? Sl->RefIdxL0 : Sl->RefIdxL1;
        const VC7_HEVC_WP_ENTRY *wpArr = (list == 0UL) ? Sl->WpL0 : Sl->WpL1;
        for (ULONG r = 0UL; r < cnt; r++) {
            ULONG dpbSlot = refIdx[r] & 0xFUL;
            const VC7_HEVC_DPB_REF *ref = &Pic->DpbRefs[dpbSlot];
            const VC7_HEVC_WP_ENTRY *wp = &wpArr[r];
            ULONG w0 = dpbSlot;
            if ((ref->Flags & VC7_HEVC_REF_FLAG_LONG_TERM) != 0UL) {
                w0 |= 0x10UL;
            }
            if (((SIZE_T)n + 10ULL) >= RTL_NUMBER_OF(words)) {
                return FALSE;
            }
            if (hasWp) {
                ULONG lumaDenom   = (ULONG)Sl->LumaLog2WeightDenom & 0x7UL;
                ULONG chromaDenom = (ULONG)Sl->ChromaLog2WeightDenom & 0x7UL;
                ULONG lumaW = wp->LumaPresent ? ((ULONG)(USHORT)wp->LumaWeight & 0x1FFUL) : (1UL << lumaDenom);
                ULONG lumaO = wp->LumaPresent ? ((ULONG)(UCHAR)wp->LumaOffset & 0xFFUL)   : 0UL;
                ULONG cbW   = wp->ChromaPresent ? ((ULONG)(USHORT)wp->CbWeight & 0x1FFUL) : (1UL << chromaDenom);
                ULONG cbO   = wp->ChromaPresent ? ((ULONG)(UCHAR)wp->CbOffset & 0xFFUL)   : 0UL;
                ULONG crW   = wp->ChromaPresent ? ((ULONG)(USHORT)wp->CrWeight & 0x1FFUL) : (1UL << chromaDenom);
                ULONG crO   = wp->ChromaPresent ? ((ULONG)(UCHAR)wp->CrOffset & 0xFFUL)   : 0UL;

                w0 |= 0x60UL;
                words[n++] = w0;
                words[n++] = (ULONG)ref->Poc;
                words[n++] = (lumaW << 3) | lumaDenom;
                words[n++] = lumaO;
                words[n++] = (cbW << 3) | chromaDenom;
                words[n++] = cbO;
                words[n++] = (crW << 3) | chromaDenom;
                words[n++] = crO;
            } else {
                words[n++] = w0;
                words[n++] = (ULONG)ref->Poc;
            }
        }
    }

    /* 2-word slice tail: deblocking/filter boundaries + slice chroma QP offsets */
    {
        ULONG tail0 = ((ULONG)(UCHAR)Sl->TcOffsetDiv2 & 0xFUL) |
                      (((ULONG)(UCHAR)Sl->BetaOffsetDiv2 & 0xFUL) << 4) |
                      (((Sl->Flags & VC7_HEVC_SLICE_FLAG_DEBLOCK_DISABLED) != 0UL) ? 0x0100UL : 0UL) |
                      (((Sl->Flags & VC7_HEVC_SLICE_FLAG_LOOP_ACROSS_SLICES) != 0UL) ? 0x0200UL : 0UL) |
                      (((Pic->PicFlags & VC7_HEVC_PIC_FLAG_LOOP_FILTER_ACROSS_TILES) != 0UL) ? 0x0400UL : 0UL);
        ULONG tail1 = ((ULONG)(UCHAR)Sl->SliceCbQpOffset & 0x1FUL) |
                      (((ULONG)(UCHAR)Sl->SliceCrQpOffset & 0x1FUL) << 5);
        words[n++] = tail0;
        words[n++] = tail1;
    }

    if (!Vc7HevcCmdEmit(CmdBuf, CmdCount, MaxCmds, HEVC_P1_SRAM4000_CTL, ((SliceIdx & 0xFFUL) << 8) | (n & 0xFFUL))) {
        return FALSE;
    }
    for (ULONG i = 0UL; i < n; i++) {
        if (!Vc7HevcCmdEmit(CmdBuf, CmdCount, MaxCmds, HEVC_P1_SRAM_SLICE + (i * 4UL), words[i])) {
            return FALSE;
        }
    }
    return TRUE;
}

_IRQL_requires_max_(DISPATCH_LEVEL)
static NTSTATUS
Vc7Node1PrepareDecodeJob(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _Inout_ PVC7_NODE1_JOB Job,
    _In_ const VC7_CMD_PACKET *Pkt,
    _In_ ULONG ScratchIdx
)
{
    PVC7_HEVC_PIC_DESC pic;
    ULONG picDescBytes;
    ULONG bsBytes;
    NTSTATUS st;
    ULONG ctbSize, picCtbW, picCtbH, lastCtbW, lastCtbH;
    ULONG spsCfg0, spsCfg1;
    LONG qpBdOffsetY;
    PBRCM2716_CMD_ENTRY cmdBuf;
    ULONG cmdCount = 0UL;
    ULONG cmdMax;
    SIZE_T puHalf, coeffHalf, cmdHalf, bsHalf;
    ULONGLONG bsPhysBase;
    PUCHAR bsDstVirt;
    BOOLEAN is10Bit;
    KIRQL oldIrql;

    if (Ext == NULL || Job == NULL || Pkt == NULL ||
        Ext->HevcPicDescScratch == NULL || Ext->HevcCmdBufVirt == NULL ||
        Ext->HevcBsVirt == NULL || Ext->HevcPuVirt == NULL || Ext->HevcCoeffVirt == NULL) {
        return STATUS_DEVICE_NOT_READY;
    }

    ScratchIdx &= 1UL;
    puHalf    = (Ext->HevcPuBytes / 2ULL) & ~63ULL;
    coeffHalf = (Ext->HevcCoeffBytes / 2ULL) & ~63ULL;
    cmdHalf   = (Ext->HevcCmdBufBytes / 2ULL) & ~63ULL;
    bsHalf    = (Ext->HevcBsBytes / 2ULL) & ~63ULL;
    cmdMax    = (ULONG)(cmdHalf / sizeof(BRCM2716_CMD_ENTRY));
    if (puHalf == 0ULL || coeffHalf == 0ULL || cmdMax == 0UL || bsHalf == 0ULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    picDescBytes = Pkt->u.HevcDecode.PicDescBytes;
    bsBytes      = Pkt->u.HevcDecode.BitstreamBytes;
    if (picDescBytes < sizeof(VC7_HEVC_PIC_DESC) || picDescBytes > (ULONG)Ext->HevcPicDescScratchBytes ||
        bsBytes == 0UL || bsBytes > (ULONG)bsHalf) {
        return STATUS_INVALID_USER_BUFFER;
    }

    /* Single-copy TOCTOU-free snapshot of VC7_HEVC_PIC_DESC and slice bitstream from user GPU VA */
    pic = Ext->HevcPicDescScratch;
    st = Vc7MmuCopyFromGpuVa(Ext, Job->RootPdPhys, Pkt->u.HevcDecode.PicDescGpuVa, pic, picDescBytes);
    if (!NT_SUCCESS(st)) {
        return STATUS_INVALID_USER_BUFFER;
    }

    st = Vc7Node1ValidatePicDescContent(
        Ext,
        pic,
        picDescBytes,
        bsBytes,
        Pkt->u.HevcDecode.OutputAllocSlot,
        Pkt->u.HevcDecode.OutputSubslice,
        Job->OwnerProcess,
        Job->OwnerProcessId
    );
    if (!NT_SUCCESS(st)) {
        return st;
    }

    bsDstVirt = (PUCHAR)Ext->HevcBsVirt + (ScratchIdx ? bsHalf : 0ULL);
    st = Vc7MmuCopyFromGpuVa(Ext, Job->RootPdPhys, Pkt->u.HevcDecode.BitstreamGpuVa, bsDstVirt, bsBytes);
    if (!NT_SUCCESS(st)) {
        return STATUS_INVALID_USER_BUFFER;
    }
    __dsb(_ARM64_BARRIER_SY);

    /* Snapshot Phase-2 output & 16 DPB physical addresses under HevcAllocLock */
    is10Bit  = (pic->BitDepthLuma == 10U) ? TRUE : FALSE;
    ctbSize  = 1UL << pic->Log2MaxLumaCbSize;
    picCtbW  = (pic->PicWidth + ctbSize - 1UL) / ctbSize;
    picCtbH  = (pic->PicHeight + ctbSize - 1UL) / ctbSize;
    lastCtbW = ((pic->PicWidth - 1UL) % ctbSize) + 1UL;
    lastCtbH = ((pic->PicHeight - 1UL) % ctbSize) + 1UL;

    KeAcquireSpinLock(&Ext->HevcAllocLock, &oldIrql);
    {
        PVC7_ALLOCATION outAlloc = Vc7Node1FindAllocLocked(
            Ext, Pkt->u.HevcDecode.OutputAllocSlot, Job->OwnerProcess, Job->OwnerProcessId);
        if (outAlloc == NULL || Pkt->u.HevcDecode.OutputSubslice >= outAlloc->ContigSliceCount ||
            outAlloc->ContigSlices == NULL ||
            !outAlloc->ContigSlices[Pkt->u.HevcDecode.OutputSubslice].Allocated ||
            outAlloc->ContigSlices[Pkt->u.HevcDecode.OutputSubslice].Phys.QuadPart == 0LL) {
            KeReleaseSpinLock(&Ext->HevcAllocLock, oldIrql);
            return STATUS_INVALID_USER_BUFFER;
        }
        {
            const VC7_CONTIG_SLICE *outSl = &outAlloc->ContigSlices[Pkt->u.HevcDecode.OutputSubslice];
            Job->OutAllocSlot       = Pkt->u.HevcDecode.OutputAllocSlot;
            Job->OutSubslice        = Pkt->u.HevcDecode.OutputSubslice;
            Job->DecodeSeq          = (Pkt->u.HevcDecode.ReservedHevc[3] != 0ULL)
                                          ? (LONG64)Pkt->u.HevcDecode.ReservedHevc[3]
                                          : ReadNoFence64(&outSl->QueuedDecodeSeq);
            Job->P2DstYPhys         = (ULONGLONG)outSl->Phys.QuadPart;
            Job->P2DstYStride64B    = outSl->LumaColHeight * 2UL;
            Job->P2DstCPhys         = (ULONGLONG)outSl->ChromaPhys.QuadPart;
            Job->P2DstCStride64B    = outSl->LumaColHeight;
            Job->P2ColMvWrPhys      = ((pic->PicFlags & VC7_HEVC_PIC_FLAG_IS_REFERENCE) != 0UL)
                                          ? (ULONGLONG)outSl->ColMvPhys.QuadPart
                                          : 0ULL;
            Job->P2ColMvWrStride64B = outSl->ColMvStride64B;
            Job->P2ColMvRdPhys      = 0ULL;
            Job->P2ColMvRdStride64B = outSl->ColMvStride64B;

            for (ULONG i = 0UL; i < VC7_HEVC_MAX_DPB_REFS; i++) {
                /* Default unused slots to current output buffer so speculative fetches never fault */
                Job->P2RefYPhys[i]      = Job->P2DstYPhys;
                Job->P2RefYStride64B[i] = Job->P2DstYStride64B;
                Job->P2RefCPhys[i]      = Job->P2DstCPhys;
                Job->P2RefCStride64B[i] = Job->P2DstCStride64B;

                if ((pic->DpbRefs[i].Flags & VC7_HEVC_REF_FLAG_VALID) != 0UL) {
                    PVC7_ALLOCATION refAlloc = Vc7Node1FindAllocLocked(
                        Ext, pic->DpbRefs[i].AllocSlot, Job->OwnerProcess, Job->OwnerProcessId);
                    if (refAlloc == NULL || pic->DpbRefs[i].Subslice >= refAlloc->ContigSliceCount ||
                        refAlloc->ContigSlices == NULL ||
                        !refAlloc->ContigSlices[pic->DpbRefs[i].Subslice].Allocated ||
                        refAlloc->ContigSlices[pic->DpbRefs[i].Subslice].Phys.QuadPart == 0LL ||
                        refAlloc->ContigSlices[pic->DpbRefs[i].Subslice].ChromaPhys.QuadPart == 0LL) {
                        KeReleaseSpinLock(&Ext->HevcAllocLock, oldIrql);
                        return STATUS_INVALID_USER_BUFFER;
                    }
                    {
                        const VC7_CONTIG_SLICE *refSl = &refAlloc->ContigSlices[pic->DpbRefs[i].Subslice];
                        Job->P2RefYPhys[i]      = (ULONGLONG)refSl->Phys.QuadPart;
                        Job->P2RefYStride64B[i] = refSl->LumaColHeight * 2UL;
                        Job->P2RefCPhys[i]      = (ULONGLONG)refSl->ChromaPhys.QuadPart;
                        Job->P2RefCStride64B[i] = refSl->LumaColHeight;
                        if (pic->CollocatedRefDpbIdx == (UCHAR)i) {
                            Job->P2ColMvRdPhys      = (ULONGLONG)refSl->ColMvPhys.QuadPart;
                            Job->P2ColMvRdStride64B = refSl->ColMvStride64B;
                        }
                    }
                }
            }
        }
    }
    KeReleaseSpinLock(&Ext->HevcAllocLock, oldIrql);

    /* Phase-2 config & geometry registers (clamp per-row 64B strides to safe 15-bit range on tiny frames) */
    Job->ScratchIdx       = ScratchIdx;
    Job->P1PuPhys         = (ULONGLONG)Ext->HevcPuPhys.QuadPart + (ScratchIdx ? puHalf : 0ULL);
    Job->P1CoeffPhys      = (ULONGLONG)Ext->HevcCoeffPhys.QuadPart + (ScratchIdx ? coeffHalf : 0ULL);
    Job->P1CmdBufPhys     = (ULONGLONG)Ext->HevcCmdBufPhys.QuadPart + (ScratchIdx ? cmdHalf : 0ULL);
    Job->P2CtbHeight      = picCtbH;
    Job->P2PicSize        = ((pic->PicHeight & 0xFFFFUL) << 16) | (pic->PicWidth & 0xFFFFUL);
    Job->P2CurrPoc        = (ULONG)pic->CurrPoc;
    Job->P2PuStride64B    = (ULONG)((puHalf / picCtbH) >> VC7_HEVC_ADDR_SHIFT);
    Job->P2CoeffStride64B = (ULONG)((coeffHalf / picCtbH) >> VC7_HEVC_ADDR_SHIFT);
    if (Job->P2PuStride64B > 0x3FFFUL) {
        Job->P2PuStride64B = 0x3FFFUL;
    }
    if (Job->P2CoeffStride64B > 0x7FFFUL) {
        Job->P2CoeffStride64B = 0x7FFFUL;
    }
    if (Job->P2PuStride64B == 0UL || Job->P2CoeffStride64B == 0UL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    {
        ULONG p2Cfg = ((ULONG)pic->BitDepthLuma & 0xFUL) |
                      (((ULONG)pic->BitDepthChroma & 0xFUL) << 4) |
                      (is10Bit ? HEVC_P2_CFG_P030_10BIT : 0UL) |
                      (((ULONG)pic->Log2MaxLumaCbSize & 0x7UL) << 10) |
                      HEVC_P2_CFG_CONST_EN |
                      (((ULONG)(UCHAR)pic->PpsCbQpOffset & 0x1FUL) << 21) |
                      (((ULONG)(UCHAR)pic->PpsCrQpOffset & 0x1FUL) << 26);
        if ((pic->PicFlags & VC7_HEVC_PIC_FLAG_CONSTRAINED_INTRA_PRED) != 0UL) {
            p2Cfg |= HEVC_P2_CFG_CONSTR_INTRA;
        }
        if ((pic->PicFlags & VC7_HEVC_PIC_FLAG_STRONG_INTRA_SMOOTHING) != 0UL) {
            p2Cfg |= HEVC_P2_CFG_STRONG_SMOOTH;
        }
        if ((pic->PicFlags & VC7_HEVC_PIC_FLAG_IS_REFERENCE) != 0UL && Job->P2ColMvWrPhys != 0ULL) {
            p2Cfg |= HEVC_P2_CFG_COLMV_WR_EN;
        }
        if ((pic->PicFlags & VC7_HEVC_PIC_FLAG_TEMPORAL_MVP_ENABLED) != 0UL && Job->P2ColMvRdPhys != 0ULL) {
            p2Cfg |= HEVC_P2_CFG_COLMV_RD_EN;
        }
        Job->P2Config = p2Cfg;
    }

    /* Build Phase-1 DRAM Command-FIFO buffer in ping-pong ScratchIdx half */
    cmdBuf     = (PBRCM2716_CMD_ENTRY)((PUCHAR)Ext->HevcCmdBufVirt + (ScratchIdx ? cmdHalf : 0ULL));
    bsPhysBase = (ULONGLONG)Ext->HevcBsPhys.QuadPart + (ScratchIdx ? bsHalf : 0ULL);
    qpBdOffsetY = 6L * ((LONG)pic->BitDepthLuma - 8L);

    spsCfg0 = ((ULONG)pic->Log2MinLumaCbSize & 0xFUL) |
              (((ULONG)pic->Log2MaxLumaCbSize & 0xFUL) << 4) |
              (((ULONG)pic->Log2MinLumaTbSize & 0xFUL) << 8) |
              (((ULONG)pic->Log2MaxLumaTbSize & 0xFUL) << 12) |
              (((ULONG)pic->BitDepthLuma & 0xFUL) << 16) |
              (((ULONG)pic->BitDepthChroma & 0xFUL) << 20) |
              (((ULONG)pic->MaxTransformHierarchyDepthIntra & 0xFUL) << 24) |
              (((ULONG)pic->MaxTransformHierarchyDepthInter & 0xFUL) << 28);

    {
        BOOLEAN pcmEn = ((pic->PicFlags & VC7_HEVC_PIC_FLAG_PCM_ENABLED) != 0UL);
        spsCfg1 = ((pcmEn ? (ULONG)pic->PcmBitDepthLuma : 1UL) & 0xFUL) |
                  (((pcmEn ? (ULONG)pic->PcmBitDepthChroma : 1UL) & 0xFUL) << 4) |
                  (((pcmEn ? (ULONG)pic->Log2MinPcmCbSize : 3UL) & 0xFUL) << 8) |
                  (((pcmEn ? (ULONG)pic->Log2MaxPcmCbSize : 3UL) & 0xFUL) << 12) |
                  HEVC_P1_SPS1_CHROMA_420;
        if ((pic->PicFlags & VC7_HEVC_PIC_FLAG_AMP_ENABLED) != 0UL) {
            spsCfg1 |= HEVC_P1_SPS1_AMP_EN;
        }
        if (pcmEn) {
            spsCfg1 |= HEVC_P1_SPS1_PCM_EN;
        }
        if ((pic->PicFlags & VC7_HEVC_PIC_FLAG_SCALING_LIST_ENABLED) != 0UL) {
            spsCfg1 |= HEVC_P1_SPS1_SCALING_LIST_EN;
        }
        if ((pic->PicFlags & VC7_HEVC_PIC_FLAG_STRONG_INTRA_SMOOTHING) != 0UL) {
            spsCfg1 |= HEVC_P1_SPS1_STRONG_SMOOTH_EN;
        }
    }

    for (ULONG s = 0UL; s < pic->SliceCount; s++) {
        const VC7_HEVC_SLICE_DESC *sl = &pic->Slices[s];
        BOOLEAN isLastSlice = (s == (pic->SliceCount - 1UL));
        ULONG sliceStartX   = sl->SliceSegmentAddr % picCtbW;
        ULONG sliceStartY   = sl->SliceSegmentAddr / picCtbW;
        ULONG endAddr       = isLastSlice ? ((picCtbW * picCtbH) - 1UL)
                                          : (pic->Slices[s + 1UL].SliceSegmentAddr - 1UL);
        ULONG sliceEndX     = endAddr % picCtbW;
        ULONG sliceEndY     = endAddr / picCtbW;
        ULONGLONG slicePhys = bsPhysBase + (ULONGLONG)sl->BitstreamOffset;
        ULONGLONG cabacPhys = slicePhys + (ULONGLONG)sl->CabacByteOffset;
        ULONGLONG alignedBs = cabacPhys & ~63ULL;
        ULONG bsOff         = (ULONG)(cabacPhys & 63ULL);
        ULONG bsLen         = (ULONG)((slicePhys + (ULONGLONG)sl->BitstreamLength) - alignedBs);
        ULONG initType;
        ULONG ppsCfg, sliceCfgBase, sliceQpReg;
        BOOLEAN useWpp   = ((pic->PicFlags & VC7_HEVC_PIC_FLAG_ENTROPY_CODING_SYNC) != 0UL) && (picCtbW >= 2UL);
        BOOLEAN useTiles = ((pic->PicFlags & VC7_HEVC_PIC_FLAG_TILES_ENABLED) != 0UL) &&
                           ((pic->NumTileColumns > 1U) || (pic->NumTileRows > 1U));

        /* 1. Bitstream DMA address/len & reset+start */
        if (!Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_BS_BASE, (ULONG)(alignedBs >> VC7_HEVC_ADDR_SHIFT)) ||
            !Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_BS_LEN, bsLen) ||
            !Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_BS_CTRL, HEVC_P1_BS_CTRL_RESET | bsOff) ||
            !Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_BS_CTRL, HEVC_P1_BS_CTRL_START | bsOff)) {
            return STATUS_INSUFFICIENT_RESOURCES;
        }

        /* 2. CABAC 154-byte context table (0x1000..0x1098) */
        if (sl->SliceType == 2U) {
            initType = 0UL;
        } else if (sl->SliceType == 1U) {
            initType = ((sl->Flags & VC7_HEVC_SLICE_FLAG_CABAC_INIT) != 0UL) ? 2UL : 1UL;
        } else {
            initType = ((sl->Flags & VC7_HEVC_SLICE_FLAG_CABAC_INIT) != 0UL) ? 1UL : 2UL;
        }
        if (!Vc7HevcEmitCabacSram(cmdBuf, &cmdCount, cmdMax, initType, (LONG)sl->SliceQpY)) {
            return STATUS_INSUFFICIENT_RESOURCES;
        }

        /* 3. Wait for bitstream/CABAC ready */
        if (!Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_CMD_WAIT, HEVC_P1_WAIT_BS_CABAC)) {
            return STATUS_INSUFFICIENT_RESOURCES;
        }

        /* 4. Slice/Ref/WP/Deblock SRAM (0x0060 + 0x4000..) */
        if (!Vc7HevcEmitSliceSram4000(cmdBuf, &cmdCount, cmdMax, s, pic, sl)) {
            return STATUS_INSUFFICIENT_RESOURCES;
        }

        /* 5. Optional expanded Scaling-List SRAM (0x2000..0x2fdc) on slice 0 */
        if (s == 0UL && (pic->PicFlags & VC7_HEVC_PIC_FLAG_SCALING_LIST_ENABLED) != 0UL) {
            if (!Vc7HevcEmitScalingSram(cmdBuf, &cmdCount, cmdMax, &pic->ScalingMatrix)) {
                return STATUS_INSUFFICIENT_RESOURCES;
            }
        }

        /* 6. PPS & Slice configuration registers */
        {
            ULONG cbOff = (ULONG)((LONG)pic->PpsCbQpOffset + (LONG)sl->SliceCbQpOffset) & 0xFFUL;
            ULONG crOff = (ULONG)((LONG)pic->PpsCrQpOffset + (LONG)sl->SliceCrQpOffset) & 0xFFUL;
            ULONG minQpSize = ((pic->PicFlags & VC7_HEVC_PIC_FLAG_CU_QP_DELTA_ENABLED) != 0UL)
                                  ? (ULONG)pic->Log2MinCuQpDeltaSize
                                  : (ULONG)pic->Log2MaxLumaCbSize;
            ppsCfg = (minQpSize & 0xFUL) | (cbOff << 8) | (crOff << 16);
            if ((pic->PicFlags & VC7_HEVC_PIC_FLAG_CU_QP_DELTA_ENABLED) != 0UL) {
                ppsCfg |= HEVC_P1_PPS_CU_QP_DELTA_EN;
            }
            if ((pic->PicFlags & VC7_HEVC_PIC_FLAG_TRANSQUANT_BYPASS_ENABLED) != 0UL) {
                ppsCfg |= HEVC_P1_PPS_TRANSQUANT_BYPASS;
            }
            if ((pic->PicFlags & VC7_HEVC_PIC_FLAG_TRANSFORM_SKIP_ENABLED) != 0UL) {
                ppsCfg |= HEVC_P1_PPS_TRANSFORM_SKIP_EN;
            }
            if ((pic->PicFlags & VC7_HEVC_PIC_FLAG_SIGN_DATA_HIDING_ENABLED) != 0UL) {
                ppsCfg |= HEVC_P1_PPS_SIGN_DATA_HIDING;
            }
            if ((pic->PicFlags & VC7_HEVC_PIC_FLAG_CONSTRAINED_INTRA_PRED) != 0UL) {
                ppsCfg |= HEVC_P1_PPS_CONSTRAINED_INTRA;
            }
        }

        {
            ULONG mergeCnt = (sl->SliceType == 2U) ? 0UL : (ULONG)sl->MaxNumMergeCand;
            ULONG numL0    = (sl->SliceType == 2U) ? 0UL : (ULONG)sl->NumRefIdxL0Active;
            ULONG numL1    = (sl->SliceType == 0U) ? (ULONG)sl->NumRefIdxL1Active : 0UL;
            sliceCfgBase = (mergeCnt & 0xFUL) |
                           ((numL0 & 0xFUL) << 4) |
                           ((numL1 & 0xFUL) << 8) |
                           (((ULONG)sl->SliceType & 0x3UL) << 12) |
                           (((sl->Flags & VC7_HEVC_SLICE_FLAG_SAO_LUMA) != 0UL) ? HEVC_P1_SLICE_SAO_LUMA : 0UL) |
                           (((sl->Flags & VC7_HEVC_SLICE_FLAG_SAO_CHROMA) != 0UL) ? HEVC_P1_SLICE_SAO_CHROMA : 0UL);
        }

        {
            LONG qpY = (LONG)sl->SliceQpY + qpBdOffsetY;
            if (qpY < 0L) {
                qpY = 0L;
            }
            sliceQpReg = (ULONG)qpY & 0x7FUL;
        }

        if (!Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_SPS_CFG0, spsCfg0) ||
            !Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_SPS_CFG1, spsCfg1) ||
            !Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_PPS_CFG, ppsCfg) ||
            !Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_SLICE_START, (sliceStartY << 16) | sliceStartX)) {
            return STATUS_INSUFFICIENT_RESOURCES;
        }

        if (useTiles) {
            ULONG ty0 = 0UL;
            BOOLEAN emittedFirst = FALSE;
            for (ULONG tr = 0UL; tr < pic->NumTileRows; tr++) {
                ULONG ty1 = ty0 + pic->TileRowHeightCtb[tr] - 1UL;
                ULONG tx0 = 0UL;
                for (ULONG tc = 0UL; tc < pic->NumTileColumns; tc++) {
                    ULONG tx1 = tx0 + pic->TileColWidthCtb[tc] - 1UL;
                    ULONG tStartAddr = (ty0 * picCtbW) + tx0;
                    ULONG tEndAddr   = (ty1 * picCtbW) + tx1;
                    if (tEndAddr >= sl->SliceSegmentAddr && tStartAddr <= endAddr) {
                        BOOLEAN isLastTile = (tEndAddr >= endAddr) ||
                                             ((tr == (ULONG)(pic->NumTileRows - 1U)) &&
                                              (tc == (ULONG)(pic->NumTileColumns - 1U)));
                        ULONG tileCtbW = (tx1 == (picCtbW - 1UL)) ? lastCtbW : ctbSize;
                        ULONG tileCtbH = (ty1 == (picCtbH - 1UL)) ? lastCtbH : ctbSize;
                        ULONG tileSliceCfg = sliceCfgBase |
                                             ((tileCtbW & 0x7FUL) << 17) |
                                             ((tileCtbH & 0xFFUL) << 24);
                        ULONG edgeBits = (((tx1 == (picCtbW - 1UL)) ? 2UL : 0UL) |
                                          ((ty1 == (picCtbH - 1UL)) ? 4UL : 0UL)) << 16;
                        if (emittedFirst) {
                            if (!Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_CMD_WAIT, HEVC_P1_WAIT_SUBSTREAM)) {
                                return STATUS_INSUFFICIENT_RESOURCES;
                            }
                        }
                        if (!Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_TILE_START, (ty0 << 16) | tx0) ||
                            !Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_TILE_END, (ty1 << 16) | tx1) ||
                            !Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_PIC_CTB_MAX, (ty1 << 16) | tx1) ||
                            !Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_SLICE_CFG, tileSliceCfg) ||
                            !Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_SLICE_QP, sliceQpReg) ||
                            !Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_SYNC_EDGE, edgeBits | 0xFFFFUL) ||
                            !Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_SEG_START, (ty0 << 16) | tx0) ||
                            !Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_SEG_TRIGGER,
                                            (ty1 << 18) | (tx1 << 5) | (isLastTile ? HEVC_P1_TRIG_END_SLICE : HEVC_P1_TRIG_END_SEG))) {
                            return STATUS_INSUFFICIENT_RESOURCES;
                        }
                        emittedFirst = TRUE;
                    }
                    tx0 = tx1 + 1UL;
                }
                ty0 = ty1 + 1UL;
            }
        } else if (useWpp) {
            for (ULONG y = sliceStartY; y <= sliceEndY; y++) {
                BOOLEAN isLastRow = (y == sliceEndY);
                ULONG rowEnd      = (y << 16) | (picCtbW - 1UL);
                ULONG rowCtbH     = (y == (picCtbH - 1UL)) ? lastCtbH : ctbSize;
                ULONG rowSliceCfg = sliceCfgBase |
                                    ((lastCtbW & 0x7FUL) << 17) |
                                    ((rowCtbH & 0xFFUL) << 24);
                ULONG edgeHead    = (((y == (picCtbH - 1UL)) ? 6UL : 2UL) << 16) | 0x0001UL;
                ULONG edgeTail    = (((y == (picCtbH - 1UL)) ? 7UL : 3UL) << 16) | 0x0000UL;
                if (y > sliceStartY) {
                    if (!Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_CMD_WAIT, HEVC_P1_WAIT_SUBSTREAM)) {
                        return STATUS_INSUFFICIENT_RESOURCES;
                    }
                }
                if (!Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_TILE_START, 0UL) ||
                    !Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_TILE_END, rowEnd)) {
                    return STATUS_INSUFFICIENT_RESOURCES;
                }
                if (y == sliceStartY) {
                    if (!Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_PIC_CTB_MAX, rowEnd)) {
                        return STATUS_INSUFFICIENT_RESOURCES;
                    }
                }
                if (!Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_SLICE_CFG, rowSliceCfg) ||
                    !Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_SLICE_QP, sliceQpReg) ||
                    !Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_SYNC_EDGE, edgeHead) ||
                    !Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_SEG_START, (y << 16) | 0UL)) {
                    return STATUS_INSUFFICIENT_RESOURCES;
                }
                if (picCtbW > 2UL) {
                    if (!Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_SEG_TRIGGER, (y << 18) | (1UL << 5) | HEVC_P1_TRIG_WPP_SAVE) ||
                        !Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_CMD_WAIT, HEVC_P1_WAIT_BS_CABAC) ||
                        !Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_SYNC_EDGE, edgeTail) ||
                        !Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_SEG_START, (y << 16) | 2UL) ||
                        !Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_SEG_TRIGGER,
                                        (y << 18) | ((picCtbW - 1UL) << 5) | (isLastRow ? HEVC_P1_TRIG_END_SLICE : HEVC_P1_TRIG_END_SEG))) {
                        return STATUS_INSUFFICIENT_RESOURCES;
                    }
                } else {
                    ULONG wpp2Trig = (1UL << 2) | (isLastRow ? HEVC_P1_TRIG_END_SLICE : HEVC_P1_TRIG_END_SEG);
                    if (!Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_SEG_TRIGGER, (y << 18) | (1UL << 5) | wpp2Trig)) {
                        return STATUS_INSUFFICIENT_RESOURCES;
                    }
                    if (!isLastRow) {
                        if (!Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_CMD_WAIT, HEVC_P1_WAIT_BS_CABAC)) {
                            return STATUS_INSUFFICIENT_RESOURCES;
                        }
                    }
                }
            }
        } else {
            /* Single-tile non-WPP slice */
            ULONG picMax   = ((picCtbH - 1UL) << 16) | (picCtbW - 1UL);
            ULONG sliceCfg = sliceCfgBase |
                             ((lastCtbW & 0x7FUL) << 17) |
                             ((lastCtbH & 0xFFUL) << 24);
            if (!Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_TILE_START, 0UL) ||
                !Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_TILE_END, picMax) ||
                !Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_PIC_CTB_MAX, picMax) ||
                !Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_SLICE_CFG, sliceCfg) ||
                !Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_SLICE_QP, sliceQpReg) ||
                !Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_SYNC_EDGE, 0x0006FFFFUL) ||
                !Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_SEG_START, (sliceStartY << 16) | sliceStartX) ||
                !Vc7HevcCmdEmit(cmdBuf, &cmdCount, cmdMax, HEVC_P1_SEG_TRIGGER,
                                (sliceEndY << 18) | (sliceEndX << 5) | HEVC_P1_TRIG_END_SLICE)) {
                return STATUS_INSUFFICIENT_RESOURCES;
            }
        }
    }

    __dsb(_ARM64_BARRIER_SY);
    Job->P1CmdCount     = cmdCount;
    Job->Phase2Prepared = TRUE;
    return STATUS_SUCCESS;
}

FORCEINLINE VOID
Vc7Node1SyncActiveHwLocked(
    _Inout_ PVC7_DEVICE_EXTENSION Ext
)
{
    LONG hw = (Ext->Node1P1Active ? VC7_NODE1_HW_PHASE1 : 0L) |
              (Ext->Node1P2Active ? VC7_NODE1_HW_PHASE2 : 0L);
    (VOID)InterlockedExchange(&Ext->Node1ActiveHw, hw);
}

static VOID
Vc7Node1CaptureP2Snap(
    _In_ const VC7_NODE1_JOB *Job,
    _Out_ PVC7_NODE1_P2_SNAP Snap
)
{
    Snap->ScratchIdx         = Job->ScratchIdx;
    Snap->PuPhys             = Job->P1PuPhys;
    Snap->CoeffPhys          = Job->P1CoeffPhys;
    Snap->P2CtbHeight        = Job->P2CtbHeight;
    Snap->P2PicSize          = Job->P2PicSize;
    Snap->P2Config           = Job->P2Config;
    Snap->P2CurrPoc          = Job->P2CurrPoc;
    Snap->P2PuStride64B      = Job->P2PuStride64B;
    Snap->P2CoeffStride64B   = Job->P2CoeffStride64B;
    Snap->P2DstYPhys         = Job->P2DstYPhys;
    Snap->P2DstYStride64B    = Job->P2DstYStride64B;
    Snap->P2DstCPhys         = Job->P2DstCPhys;
    Snap->P2DstCStride64B    = Job->P2DstCStride64B;
    Snap->P2ColMvWrPhys      = Job->P2ColMvWrPhys;
    Snap->P2ColMvWrStride64B = Job->P2ColMvWrStride64B;
    Snap->P2ColMvRdPhys      = Job->P2ColMvRdPhys;
    Snap->P2ColMvRdStride64B = Job->P2ColMvRdStride64B;
    RtlCopyMemory(Snap->P2RefYPhys, Job->P2RefYPhys, sizeof(Snap->P2RefYPhys));
    RtlCopyMemory(Snap->P2RefYStride64B, Job->P2RefYStride64B, sizeof(Snap->P2RefYStride64B));
    RtlCopyMemory(Snap->P2RefCPhys, Job->P2RefCPhys, sizeof(Snap->P2RefCPhys));
    RtlCopyMemory(Snap->P2RefCStride64B, Job->P2RefCStride64B, sizeof(Snap->P2RefCStride64B));
    Snap->OutAllocSlot       = Job->OutAllocSlot;
    Snap->OutSubslice        = Job->OutSubslice;
    Snap->DecodeSeq          = Job->DecodeSeq;
}

static VOID
Vc7Node1RetireSliceDecode(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONG AllocSlot,
    _In_ ULONG Subslice,
    _In_ LONG64 DecodeSeq
)
{
    KIRQL oldIrql;

    if (Ext == NULL || AllocSlot == 0UL) {
        return;
    }

    KeAcquireSpinLock(&Ext->HevcAllocLock, &oldIrql);
    {
        PVC7_ALLOCATION alloc = Vc7Node1FindAllocAnyLocked(Ext, AllocSlot);
        if (alloc != NULL && Subslice < alloc->ContigSliceCount && alloc->ContigSlices != NULL) {
            PVC7_CONTIG_SLICE sl = &alloc->ContigSlices[Subslice];
            LONG64 targetSeq = (DecodeSeq > 0LL) ? DecodeSeq : sl->QueuedDecodeSeq;
            if (targetSeq > sl->CompletedDecodeSeq) {
                (VOID)InterlockedExchange64(&sl->CompletedDecodeSeq, targetSeq);
            }
        }
    }
    KeReleaseSpinLock(&Ext->HevcAllocLock, oldIrql);

    if (InterlockedExchange(&Ext->Node0WaitHevc, 0L) != 0L &&
        Ext->Node0Ready && Ext->Started && !Ext->Removing) {
        Vc7Node0RequestKick(Ext);
    }
}

static VOID
Vc7Node1RetireJobDecodes(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ const VC7_NODE1_JOB *Job
)
{
    if (Ext == NULL || Job == NULL) {
        return;
    }
    if (Job->OutAllocSlot != 0UL) {
        Vc7Node1RetireSliceDecode(Ext, Job->OutAllocSlot, Job->OutSubslice, Job->DecodeSeq);
    }
    for (ULONG i = 0UL; i < Job->PacketCount && i < VC7_CMD_MAX_PACKETS; i++) {
        const VC7_CMD_PACKET *p = &Job->Packets[i];
        if (p->Opcode == Vc7CmdHevcDecode && p->u.HevcDecode.OutputAllocSlot != 0UL) {
            Vc7Node1RetireSliceDecode(
                Ext,
                p->u.HevcDecode.OutputAllocSlot,
                p->u.HevcDecode.OutputSubslice,
                (LONG64)p->u.HevcDecode.ReservedHevc[3]
            );
        }
    }
}

_Use_decl_annotations_
BOOLEAN
Vc7Node1ShouldDeferDetileBind(
    PVC7_DEVICE_EXTENSION Ext,
    const VC7_CMD_PACKET *Pkt,
    PLARGE_INTEGER FirstDeferQpc
)
{
    KIRQL oldIrql;
    BOOLEAN defer = FALSE;
    ULONG srcSlot;
    ULONG srcSub;

    if (Ext == NULL || Pkt == NULL ||
        (Pkt->u.HevcDetileBind.BindFlags & VC7_HEVC_BIND_FLAG_UNBIND) != 0UL ||
        !Ext->Node1Ready || !Ext->Started || Ext->Removing ||
        Ext->PreemptPending ||
        ReadAcquire(&Ext->Node1InReset) != 0L ||
        ReadAcquire(&Ext->HevcContextCount) <= 0L) {
        return FALSE;
    }

    srcSlot = Pkt->u.HevcDetileBind.SourceAllocSlot;
    srcSub  = Pkt->u.HevcDetileBind.SourceSubslice;
    if (srcSlot == 0UL) {
        return FALSE;
    }

    if (FirstDeferQpc != NULL && FirstDeferQpc->QuadPart > 0LL) {
        LARGE_INTEGER freq = { 0 };
        LARGE_INTEGER now  = KeQueryPerformanceCounter(&freq);
        if (freq.QuadPart > 0LL && now.QuadPart > FirstDeferQpc->QuadPart &&
            (now.QuadPart - FirstDeferQpc->QuadPart) >= (freq.QuadPart / 40LL)) {
            /* 25 ms anti-TDR safety cap measured strictly from when DetileBind first deferred */
            return FALSE;
        }
    }

    KeAcquireSpinLock(&Ext->HevcAllocLock, &oldIrql);
    {
        PVC7_ALLOCATION alloc = Vc7Node1FindAllocAnyLocked(Ext, srcSlot);
        if (alloc != NULL && srcSub < alloc->ContigSliceCount && alloc->ContigSlices != NULL) {
            const VC7_CONTIG_SLICE *sl = &alloc->ContigSlices[srcSub];
            if (ReadNoFence64(&sl->CompletedDecodeSeq) < ReadNoFence64(&sl->QueuedDecodeSeq)) {
                (VOID)InterlockedExchange(&Ext->Node0WaitHevc, 1L);
                if (ReadNoFence64(&sl->CompletedDecodeSeq) < ReadNoFence64(&sl->QueuedDecodeSeq) &&
                    ReadAcquire(&Ext->Node1InReset) == 0L) {
                    defer = TRUE;
                } else {
                    (VOID)InterlockedExchange(&Ext->Node0WaitHevc, 0L);
                }
            }
        }
    }
    KeReleaseSpinLock(&Ext->HevcAllocLock, oldIrql);

    if (defer && FirstDeferQpc != NULL && FirstDeferQpc->QuadPart == 0LL) {
        LARGE_INTEGER startQpc = KeQueryPerformanceCounter(NULL);
        FirstDeferQpc->QuadPart = (startQpc.QuadPart != 0LL) ? startQpc.QuadPart : 1LL;
    }
    return defer;
}

static VOID
Vc7Node1KickPhase1Hw(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONGLONG PuPhys,
    _In_ ULONG PuStride64B,
    _In_ ULONGLONG CoeffPhys,
    _In_ ULONG CoeffStride64B,
    _In_ ULONGLONG CmdBufPhys,
    _In_ ULONG CmdCount
)
{
    Vc7MmioWrite32NoFence(Ext, Vc7MmioHevcDec, HEVC_P1_PU_BASE, (ULONG)(PuPhys >> VC7_HEVC_ADDR_SHIFT));
    Vc7MmioWrite32NoFence(Ext, Vc7MmioHevcDec, HEVC_P1_PU_STRIDE, PuStride64B);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioHevcDec, HEVC_P1_COEFF_BASE, (ULONG)(CoeffPhys >> VC7_HEVC_ADDR_SHIFT));
    Vc7MmioWrite32NoFence(Ext, Vc7MmioHevcDec, HEVC_P1_COEFF_STRIDE, CoeffStride64B);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioHevcDec, HEVC_P1_CMD_LEN, CmdCount);
    __dsb(_ARM64_BARRIER_SY);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioHevcDec, HEVC_P1_CMD_BASE, (ULONG)(CmdBufPhys >> VC7_HEVC_ADDR_SHIFT));
    __dsb(_ARM64_BARRIER_SY);
}

static VOID
Vc7Node1KickPhase2Hw(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ const VC7_NODE1_P2_SNAP *Snap
)
{
    Vc7MmioWrite32NoFence(Ext, Vc7MmioHevcDec, HEVC_P2_PU_BASE, (ULONG)(Snap->PuPhys >> VC7_HEVC_ADDR_SHIFT));
    Vc7MmioWrite32NoFence(Ext, Vc7MmioHevcDec, HEVC_P2_PU_STRIDE, Snap->P2PuStride64B);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioHevcDec, HEVC_P2_COEFF_BASE, (ULONG)(Snap->CoeffPhys >> VC7_HEVC_ADDR_SHIFT));
    Vc7MmioWrite32NoFence(Ext, Vc7MmioHevcDec, HEVC_P2_COEFF_STRIDE, Snap->P2CoeffStride64B);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioHevcDec, HEVC_P2_DST_Y_BASE, (ULONG)(Snap->P2DstYPhys >> VC7_HEVC_ADDR_SHIFT));
    Vc7MmioWrite32NoFence(Ext, Vc7MmioHevcDec, HEVC_P2_DST_Y_STRIDE, Snap->P2DstYStride64B);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioHevcDec, HEVC_P2_DST_C_BASE, (ULONG)(Snap->P2DstCPhys >> VC7_HEVC_ADDR_SHIFT));
    Vc7MmioWrite32NoFence(Ext, Vc7MmioHevcDec, HEVC_P2_DST_C_STRIDE, Snap->P2DstCStride64B);

    for (ULONG i = 0UL; i < VC7_HEVC_MAX_DPB_REFS; i++) {
        ULONG slotOff = HEVC_P2_DPB_BASE + (i * HEVC_P2_DPB_SLOT_STRIDE);
        Vc7MmioWrite32NoFence(Ext, Vc7MmioHevcDec, slotOff + 0x0UL, (ULONG)(Snap->P2RefYPhys[i] >> VC7_HEVC_ADDR_SHIFT));
        Vc7MmioWrite32NoFence(Ext, Vc7MmioHevcDec, slotOff + 0x4UL, Snap->P2RefYStride64B[i]);
        Vc7MmioWrite32NoFence(Ext, Vc7MmioHevcDec, slotOff + 0x8UL, (ULONG)(Snap->P2RefCPhys[i] >> VC7_HEVC_ADDR_SHIFT));
        Vc7MmioWrite32NoFence(Ext, Vc7MmioHevcDec, slotOff + 0xCUL, Snap->P2RefCStride64B[i]);
    }

    Vc7MmioWrite32NoFence(Ext, Vc7MmioHevcDec, HEVC_P2_CONFIG, Snap->P2Config);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioHevcDec, HEVC_P2_PIC_SIZE, Snap->P2PicSize);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioHevcDec, HEVC_P2_COLMV_WR_BASE, (ULONG)(Snap->P2ColMvWrPhys >> VC7_HEVC_ADDR_SHIFT));
    Vc7MmioWrite32NoFence(Ext, Vc7MmioHevcDec, HEVC_P2_COLMV_WR_STRIDE, Snap->P2ColMvWrStride64B);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioHevcDec, HEVC_P2_COLMV_RD_BASE, (ULONG)(Snap->P2ColMvRdPhys >> VC7_HEVC_ADDR_SHIFT));
    Vc7MmioWrite32NoFence(Ext, Vc7MmioHevcDec, HEVC_P2_COLMV_RD_STRIDE, Snap->P2ColMvRdStride64B);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioHevcDec, HEVC_P2_CURR_POC, Snap->P2CurrPoc);
    __dsb(_ARM64_BARRIER_SY);

    /* Writing HEVC_P2_START_CTB_ROWS kicks Phase 2 hardware reconstruction */
    Vc7MmioWrite32NoFence(Ext, Vc7MmioHevcDec, HEVC_P2_START_CTB_ROWS, Snap->P2CtbHeight);
    __dsb(_ARM64_BARRIER_SY);
}

/* =========================================================================
 * Node 1 PASSIVE_LEVEL WorkItem (Clock Boost/Drop, 32->64 MB Grow, BS Grow)
 * ========================================================================= */

_Use_decl_annotations_
static VOID
Vc7Node1WorkItemRoutine(
    PDEVICE_OBJECT DeviceObject,
    PVOID Context
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)Context;
    PKEVENT idleEvt;
    UNREFERENCED_PARAMETER(DeviceObject);

    if (ext == NULL) {
        return;
    }
    idleEvt = &ext->HevcWorkIdleEvent;

    for (;;) {
        LONG flags = InterlockedExchange(&ext->HevcWorkFlags, 0L);
        if (flags == 0L || !ext->Node1Ready || !ext->Started || ext->Removing) {
            (VOID)InterlockedExchange(&ext->HevcWorkQueued, 0L);
            if (!ext->Started || ext->Removing || !ext->Node1Ready ||
                ReadAcquire(&ext->HevcWorkFlags) == 0L) {
                break;
            }
            if (InterlockedCompareExchange(&ext->HevcWorkQueued, 1L, 0L) != 0L) {
                break;
            }
            continue;
        }

        if ((flags & VC7_HEVC_WORK_CLK_BOOST) != 0L && ReadAcquire(&ext->HevcClkDesiredBoost) != 0L) {
            Vc7HevcClkApplyTarget(ext, TRUE);
            if ((flags & (VC7_HEVC_WORK_GROW_SCRATCH | VC7_HEVC_WORK_GROW_BITSTREAM)) == 0L) {
                KIRQL oldIrql;
                BOOLEAN wakeDpc = FALSE;
                KeAcquireSpinLock(&ext->Node1Lock, &oldIrql);
                if (ext->Node1JobRunning && ext->Node1Ring != NULL) {
                    PVC7_NODE1_JOB job = &ext->Node1Ring[ext->Node1ActiveSlot];
                    if (job->Stage == Vc7Node1StageWaitWork) {
                        job->Stage = Vc7Node1StageIdle;
                        wakeDpc    = TRUE;
                    }
                }
                KeReleaseSpinLock(&ext->Node1Lock, oldIrql);
                if (wakeDpc) {
                    Vc7Node1RequestKick(ext);
                }
            }
        } else if ((flags & VC7_HEVC_WORK_CLK_DROP) != 0L && ReadAcquire(&ext->HevcClkDesiredBoost) == 0L) {
            Vc7HevcClkApplyTarget(ext, FALSE);
        }

        if ((flags & VC7_HEVC_WORK_GROW_SCRATCH) != 0L) {
            NTSTATUS st;
            /* Halt Phase-1 bitstream/command engine BEFORE unmapping old PU/COEFF scratch */
            Vc7MmioWrite32(ext, Vc7MmioHevcDec, HEVC_P1_CMD_LEN, 0UL);
            Vc7MmioWrite32(ext, Vc7MmioHevcDec, HEVC_P1_BS_CTRL, HEVC_P1_BS_CTRL_RESET);
            KeStallExecutionProcessor(50);

            KeEnterCriticalRegion();
            (VOID)KeWaitForSingleObject(&ext->HevcResourceMutex, Executive, KernelMode, FALSE, NULL);
            if (ReadAcquire(&ext->HevcContextCount) > 0L && ext->Node1Ready && ext->Started && !ext->Removing) {
                st = Vc7Node1AllocScratchResourcesLocked(ext, TRUE);
                if (NT_SUCCESS(st)) {
                    Vc7MmioWrite32(ext, Vc7MmioHevcDec, HEVC_P1_BS_CTRL, HEVC_P1_BS_CTRL_RESET);
                    KeStallExecutionProcessor(20);
                    Vc7Node1EnableHwIrqs(ext);
                }
            } else {
                st = STATUS_INVALID_DEVICE_STATE;
            }
            KeReleaseMutex(&ext->HevcResourceMutex, FALSE);
            KeLeaveCriticalRegion();
            {
                KIRQL oldIrql;
                KeAcquireSpinLock(&ext->Node1Lock, &oldIrql);
                if (ext->Node1Ring != NULL) {
                    for (ULONG rs = 0UL; rs < VC7_NODE1_RING_SIZE; rs++) {
                        if (ext->Node1Ring[rs].InUse && ext->Node1Ring[rs].Stage == Vc7Node1StageIdle) {
                            ext->Node1Ring[rs].Phase2Prepared = FALSE;
                        }
                    }
                }
                if (ext->Node1JobRunning && ext->Node1Ring != NULL) {
                    PVC7_NODE1_JOB job = &ext->Node1Ring[ext->Node1ActiveSlot];
                    if (job->Stage == Vc7Node1StageWaitWork) {
                        if (NT_SUCCESS(st)) {
                            job->Phase2Prepared = FALSE;
                            job->Stage          = Vc7Node1StageIdle;
                        } else {
                            job->IsFaulted   = TRUE;
                            job->FaultStatus = STATUS_INSUFFICIENT_RESOURCES;
                            job->Stage       = Vc7Node1StageIdle;
                        }
                    }
                }
                KeReleaseSpinLock(&ext->Node1Lock, oldIrql);
                Vc7Node1RequestKick(ext);
            }
        }

        if ((flags & VC7_HEVC_WORK_GROW_BITSTREAM) != 0L) {
            SIZE_T needBytes = ext->HevcWorkNeedBsBytes;
            NTSTATUS st;
            KeEnterCriticalRegion();
            (VOID)KeWaitForSingleObject(&ext->HevcResourceMutex, Executive, KernelMode, FALSE, NULL);
            if (ReadAcquire(&ext->HevcContextCount) > 0L && ext->Node1Ready && ext->Started && !ext->Removing) {
                st = Vc7Node1GrowBitstreamLocked(ext, needBytes);
            } else {
                st = STATUS_INVALID_DEVICE_STATE;
            }
            KeReleaseMutex(&ext->HevcResourceMutex, FALSE);
            KeLeaveCriticalRegion();

            {
                KIRQL oldIrql;
                KeAcquireSpinLock(&ext->Node1Lock, &oldIrql);
                if (ext->Node1Ring != NULL) {
                    for (ULONG rs = 0UL; rs < VC7_NODE1_RING_SIZE; rs++) {
                        if (ext->Node1Ring[rs].InUse && ext->Node1Ring[rs].Stage == Vc7Node1StageIdle) {
                            ext->Node1Ring[rs].Phase2Prepared = FALSE;
                        }
                    }
                }
                if (ext->Node1JobRunning && ext->Node1Ring != NULL) {
                    PVC7_NODE1_JOB job = &ext->Node1Ring[ext->Node1ActiveSlot];
                    if (job->Stage == Vc7Node1StageWaitWork) {
                        if (NT_SUCCESS(st)) {
                            job->Phase2Prepared = FALSE;
                            job->Stage          = Vc7Node1StageIdle;
                        } else {
                            job->IsFaulted   = TRUE;
                            job->FaultStatus = st;
                            job->Stage       = Vc7Node1StageIdle;
                        }
                    }
                }
                KeReleaseSpinLock(&ext->Node1Lock, oldIrql);
                Vc7Node1RequestKick(ext);
            }
        }
    }

    Vc7WorkRundownRelease(&ext->HevcWorkActive, idleEvt);
}

/* =========================================================================
 * Hardware IRQ Control & DIRQL ISR Handler (GIC 130 / Vc7IrqHevc, <= 5 us)
 * ========================================================================= */

_Use_decl_annotations_
VOID
Vc7Node1EnableHwIrqs(
    PVC7_DEVICE_EXTENSION Ext
)
{
    if (Ext == NULL || Ext->Mmio[Vc7MmioHevcIntc].Virt == NULL) {
        return;
    }
    Vc7MmioWrite32(Ext, Vc7MmioHevcIntc, HEVC_INTC_ICTRL, HEVC_INTC_ENABLE_ALL | HEVC_INTC_CLEAR_ALL);
    Ext->HevcIrqsEnabled = TRUE;
}

_Use_decl_annotations_
VOID
Vc7Node1DisableHwIrqs(
    PVC7_DEVICE_EXTENSION Ext
)
{
    if (Ext == NULL || Ext->Mmio[Vc7MmioHevcIntc].Virt == NULL) {
        return;
    }
    Ext->HevcIrqsEnabled = FALSE;
    Vc7MmioWrite32(Ext, Vc7MmioHevcIntc, HEVC_INTC_ICTRL, HEVC_INTC_CLEAR_ALL);
    Vc7MmioWrite32(Ext, Vc7MmioHevcIntc, HEVC_INTC_ICTRL, 0UL);
}

_Use_decl_annotations_
BOOLEAN
Vc7Node1HandleInterrupt(
    PVC7_DEVICE_EXTENSION Ext,
    PBOOLEAN OutQueueDpc
)
{
    ULONG intc;
    ULONG pend;

    *OutQueueDpc = FALSE;
    if (Ext == NULL || !Ext->Node1Ready || !Ext->HevcIrqsEnabled ||
        Ext->Mmio[Vc7MmioHevcIntc].Virt == NULL) {
        return FALSE;
    }

    intc = Vc7MmioRead32NoFence(Ext, Vc7MmioHevcIntc, HEVC_INTC_ICTRL);
    pend = intc & HEVC_INTC_CLEAR_ALL;
    if (pend == 0UL) {
        return FALSE;
    }

    /* W1C pending bit(s) while preserving enable bits 0x44 */
    Vc7MmioWrite32NoFence(Ext, Vc7MmioHevcIntc, HEVC_INTC_ICTRL, intc);

    (VOID)InterlockedOr(&Ext->PendingHevcIrq, (LONG)pend);
    *OutQueueDpc = TRUE;
    return TRUE;
}

/* =========================================================================
 * Node 1 DPC Scheduler (CPU 2) — Phase 1 -> Phase 2 -> Monitored Fence
 * ========================================================================= */

_Use_decl_annotations_
VOID
Vc7Node1RequestKick(
    PVC7_DEVICE_EXTENSION Ext
)
{
    if (Ext == NULL || !Ext->Node1Ready || !Ext->Started || Ext->Removing) {
        return;
    }
    if (InterlockedCompareExchange(&Ext->InDxgkDpc, 0L, 0L) != 0L) {
        (VOID)InterlockedExchange(&Ext->DeferNode1Kick, 1L);
        if (InterlockedCompareExchange(&Ext->InDxgkDpc, 0L, 0L) != 0L) {
            return;
        }
        if (InterlockedExchange(&Ext->DeferNode1Kick, 0L) == 0L) {
            return;
        }
    }
    (VOID)KeInsertQueueDpc(&Ext->Node1Dpc, NULL, NULL);
}

static VOID
Vc7Node1SignalMonitoredFencePkt(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONGLONG RootPdPhys,
    _In_ const VC7_CMD_PACKET *Pkt
)
{
    ULONGLONG val = Pkt->u.SignalFence.MonitoredFenceValue;

    /* Mandatory _CCA=0 outer-shareable barrier before CPU/GPU fence visibility */
    __dsb(_ARM64_BARRIER_SY);
    if (Pkt->u.SignalFence.MonitoredFenceCpuVa >= 0xFFFF000000000000ULL) {
        volatile ULONGLONG *fPtr = (volatile ULONGLONG *)(ULONG_PTR)Pkt->u.SignalFence.MonitoredFenceCpuVa;
        *fPtr = val;
        Ext->LastSignaledFenceCpuVa = Pkt->u.SignalFence.MonitoredFenceCpuVa;
        __dsb(_ARM64_BARRIER_SY);
    } else if (Pkt->u.SignalFence.MonitoredFenceGpuVa != 0ULL && RootPdPhys != 0ULL) {
        (VOID)Vc7MmuCopyToGpuVa(Ext, RootPdPhys, Pkt->u.SignalFence.MonitoredFenceGpuVa, &val, sizeof(val));
        __dsb(_ARM64_BARRIER_SY);
    }
}

static VOID
Vc7Node1ResolveDeferredJob(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _Inout_ PVC7_NODE1_JOB Job
)
{
    if (!Job->DeferredFetch) {
        return;
    }
    Job->DeferredFetch = FALSE;

    if (Job->DeferredIsKernel) {
        ULONG kCount = Job->DeferredSize / (ULONG)sizeof(VC7_CMD_PACKET);
        if (kCount > 0UL && kCount <= VC7_CMD_MAX_PACKETS &&
            (kCount * (ULONG)sizeof(VC7_CMD_PACKET)) == Job->DeferredSize &&
            Job->DeferredKernelEndVa >= (ULONGLONG)Job->DeferredSize &&
            Job->DeferredKernelEndVa >= 0xFFFF000000000000ULL) {
            const VC7_CMD_PACKET *src = (const VC7_CMD_PACKET *)(ULONG_PTR)(Job->DeferredKernelEndVa - (ULONGLONG)Job->DeferredSize);
            RtlCopyMemory(Job->Packets, src, Job->DeferredSize);
            Job->PacketCount = kCount;
            return;
        }
        Job->PacketCount = 0UL;
        return;
    }

    if (Job->RootPdPhys != 0ULL && Job->DeferredGpuVa != 0ULL &&
        Job->DeferredSize >= sizeof(VC7_CMD_STREAM_HEADER)) {
        VC7_CMD_STREAM_HEADER hdr;
        RtlZeroMemory(&hdr, sizeof(hdr));
        if (NT_SUCCESS(Vc7MmuCopyFromGpuVa(Ext, Job->RootPdPhys, Job->DeferredGpuVa, &hdr, sizeof(hdr))) &&
            hdr.Magic == VC7_CMD_STREAM_MAGIC &&
            hdr.Version == VC7_CMD_STREAM_VERSION &&
            hdr.PacketCount <= VC7_CMD_MAX_PACKETS) {
            ULONG pktBytes = hdr.PacketCount * (ULONG)sizeof(VC7_CMD_PACKET);
            if (hdr.TotalBytes == (sizeof(VC7_CMD_STREAM_HEADER) + pktBytes) &&
                hdr.TotalBytes <= Job->DeferredSize) {
                if (hdr.PacketCount == 0UL ||
                    NT_SUCCESS(Vc7MmuCopyFromGpuVa(
                        Ext,
                        Job->RootPdPhys,
                        Job->DeferredGpuVa + sizeof(VC7_CMD_STREAM_HEADER),
                        Job->Packets,
                        pktBytes))) {
                    KIRQL seqIrql;
                    Job->PacketCount = hdr.PacketCount;
                    /* DeferredFetch reads raw user GPU VA where ReservedHevc[3] was never stamped (or
                     * could hold stale user bytes): sanitize and bind/stamp monotonic QueuedDecodeSeq. */
                    KeAcquireSpinLock(&Ext->HevcAllocLock, &seqIrql);
                    for (ULONG pi = 0UL; pi < Job->PacketCount; pi++) {
                        if (Job->Packets[pi].Opcode == Vc7CmdHevcDecode) {
                            PVC7_ALLOCATION outA = Vc7Node1FindAllocLocked(
                                Ext,
                                Job->Packets[pi].u.HevcDecode.OutputAllocSlot,
                                Job->OwnerProcess,
                                Job->OwnerProcessId
                            );
                            ULONG sub = Job->Packets[pi].u.HevcDecode.OutputSubslice;
                            Job->Packets[pi].u.HevcDecode.ReservedHevc[3] = 0ULL;
                            if (outA != NULL && sub < outA->ContigSliceCount && outA->ContigSlices != NULL) {
                                PVC7_CONTIG_SLICE sl = &outA->ContigSlices[sub];
                                LONG64 qSeq = ReadNoFence64(&sl->QueuedDecodeSeq);
                                if (ReadNoFence64(&sl->CompletedDecodeSeq) >= qSeq) {
                                    qSeq = InterlockedIncrement64(&Ext->HevcDecodeSeqGen);
                                    (VOID)InterlockedExchange64(&sl->QueuedDecodeSeq, qSeq);
                                }
                                Job->Packets[pi].u.HevcDecode.ReservedHevc[3] = (ULONGLONG)qSeq;
                            }
                        }
                    }
                    KeReleaseSpinLock(&Ext->HevcAllocLock, seqIrql);
                    return;
                }
            }
        }
    }

    Job->IsFaulted   = TRUE;
    Job->FaultStatus = STATUS_INVALID_USER_BUFFER;
    Job->PacketCount = 0UL;
}

static VOID
Vc7Node1DpcProcessInner(
    _Inout_ PVC7_DEVICE_EXTENSION Ext
)
{
    KIRQL oldIrql;

    if (Ext == NULL || !Ext->Node1Ready || !Ext->Started || Ext->Removing ||
        Ext->Node1Ring == NULL || ReadAcquire(&Ext->Node1InReset) != 0L) {
        return;
    }

    for (;;) {
        LONG irqBits;
        BOOLEAN queueNotifyDpc = FALSE;

        if (ReadAcquire(&Ext->Node1InReset) != 0L || !Ext->Node1Ready || !Ext->Started || Ext->Removing) {
            return;
        }

        /* Yield Node1Lock & Node1Ring cache lines while CPU 3 is inside Vc7DpcRoutine (~12 us);
         * Vc7DpcRoutine automatically drains Ext->DeferNode1Kick on exit. */
        if (InterlockedCompareExchange(&Ext->InDxgkDpc, 0L, 0L) != 0L) {
            (VOID)InterlockedExchange(&Ext->DeferNode1Kick, 1L);
            if (InterlockedCompareExchange(&Ext->InDxgkDpc, 0L, 0L) != 0L) {
                return;
            }
            (VOID)InterlockedExchange(&Ext->DeferNode1Kick, 0L);
        }

        KeAcquireSpinLock(&Ext->Node1Lock, &oldIrql);

        if (InterlockedCompareExchange(&Ext->Node1EngineHung, 0L, 0L) != 0L) {
            KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
            return;
        }

        /* 1. Process any pending Phase-2 & Phase-1 IRQ completions (2-stage ping-pong pipeline) */
        irqBits = InterlockedExchange(&Ext->PendingHevcIrq, 0L);
        if (irqBits != 0L) {
            ULONG p2DoneSlot   = 0UL;
            ULONG p2DoneSub    = 0UL;
            LONG64 p2DoneSeq   = 0LL;
            ULONG p1ErrSlot    = 0UL;
            ULONG p1ErrSub     = 0UL;
            LONG64 p1ErrSeq    = 0LL;

            /* 1a. Retire Phase-2 reconstruction first so any blocked SignalFence or ready P1 unblocks immediately */
            if ((irqBits & (LONG)HEVC_INTC_P2_PEND) != 0L && Ext->Node1P2Active) {
                ULONG ctbDone = Vc7MmioRead32NoFence(Ext, Vc7MmioHevcDec, HEVC_P2_STATUS_CTB);
                Ext->Node1LastCtbCount = ctbDone;
                Ext->Node1P2Active     = FALSE;
                p2DoneSlot             = Ext->Node1P2OutSlot;
                p2DoneSub              = Ext->Node1P2OutSubslice;
                p2DoneSeq              = Ext->Node1P2DecodeSeq;
                Ext->Node1P2OutSlot    = 0UL;
                Vc7Node1SyncActiveHwLocked(Ext);
                (VOID)InterlockedIncrement64(&Ext->Node1FramesDecoded);
                if (Ext->Node1JobRunning) {
                    PVC7_NODE1_JOB cur = &Ext->Node1Ring[Ext->Node1ActiveSlot];
                    if (cur->Stage == Vc7Node1StageWaitPhase2) {
                        cur->Stage = Vc7Node1StageIdle;
                    }
                }
            }

            /* 1b. Retire Phase-1 CABAC DMA (either foreground slot or lookahead slot) */
            if ((irqBits & (LONG)HEVC_INTC_P1_PEND) != 0L && Ext->Node1P1Active) {
                ULONG p1Slot = Ext->Node1P1RingSlot % VC7_NODE1_RING_SIZE;
                PVC7_NODE1_JOB p1Job = &Ext->Node1Ring[p1Slot];
                ULONG rd = Vc7MmioRead32NoFence(Ext, Vc7MmioHevcDec, HEVC_P1_CMD_RDPTR);
                ULONG wr = Vc7MmioRead32NoFence(Ext, Vc7MmioHevcDec, HEVC_P1_CMD_LEN);
                ULONG st = Vc7MmioRead32NoFence(Ext, Vc7MmioHevcDec, HEVC_P1_SEG_TRIGGER);
                Ext->Node1LastP1Status = st;
                Ext->Node1P1Active     = FALSE;
                Vc7Node1SyncActiveHwLocked(Ext);

                if (p1Job->InUse && !p1Job->IsAborted && p1Job->Stage == Vc7Node1StageWaitPhase1) {
                    if (rd != wr || (st & HEVC_P1_STATUS_ERROR) != 0UL || (st & HEVC_P1_STATUS_IDLE_OK) == 0UL) {
                        if (!p1Job->RetriedScratchGrow &&
                            (Ext->HevcPuBytes + Ext->HevcCoeffBytes) < (SIZE_T)VC7_HEVC_SCRATCH_MAX_TOTAL_BYTES) {
                            if (!Ext->Node1P2Active && Ext->Node1JobRunning && Ext->Node1ActiveSlot == p1Slot) {
                                p1Job->RetriedScratchGrow = TRUE;
                                p1Job->Stage              = Vc7Node1StageWaitWork;
                                KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                                if (p2DoneSlot != 0UL) {
                                    Vc7Node1RetireSliceDecode(Ext, p2DoneSlot, p2DoneSub, p2DoneSeq);
                                }
                                Vc7Node1QueueWork(Ext, VC7_HEVC_WORK_GROW_SCRATCH);
                                return;
                            }
                            /* Lookahead P1 hit scratch limit while earlier P2 active: reset P1 & retry once foreground */
                            Vc7MmioWrite32NoFence(Ext, Vc7MmioHevcDec, HEVC_P1_BS_CTRL, HEVC_P1_BS_CTRL_RESET);
                            __dsb(_ARM64_BARRIER_SY);
                            p1Job->Phase2Prepared = FALSE;
                            p1Job->Stage          = Vc7Node1StageIdle;
                        } else {
                            (VOID)InterlockedIncrement64(&Ext->Node1Phase1Errors);
                            p1ErrSlot = p1Job->OutAllocSlot;
                            p1ErrSub  = p1Job->OutSubslice;
                            p1ErrSeq  = p1Job->DecodeSeq;
                            p1Job->CurrentPacketIdx++;
                            p1Job->Stage = Vc7Node1StageIdle;
                        }
                    } else if (!Ext->Node1P2Active && Ext->Node1JobRunning && Ext->Node1ActiveSlot == p1Slot) {
                        /* Phase-1 succeeded & Phase-2 is free: kick Phase-2 outside Node1Lock, then loop to retire */
                        VC7_NODE1_P2_SNAP p2Snap;
                        Vc7Node1CaptureP2Snap(p1Job, &p2Snap);
                        Ext->Node1P2Active      = TRUE;
                        Ext->Node1P2ScratchIdx  = p2Snap.ScratchIdx;
                        Ext->Node1P2OutSlot     = p2Snap.OutAllocSlot;
                        Ext->Node1P2OutSubslice = p2Snap.OutSubslice;
                        Ext->Node1P2DecodeSeq   = p2Snap.DecodeSeq;
                        Vc7Node1SyncActiveHwLocked(Ext);
                        p1Job->CurrentPacketIdx++;
                        p1Job->Stage = Vc7Node1StageIdle;
                        KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                        if (p2DoneSlot != 0UL) {
                            Vc7Node1RetireSliceDecode(Ext, p2DoneSlot, p2DoneSub, p2DoneSeq);
                        }
                        Vc7Node1KickPhase2Hw(Ext, &p2Snap);
                        continue;
                    } else {
                        /* Hold prepared PU/COEFF in p1Job->ScratchIdx until earlier Phase-2 + SignalFence complete */
                        p1Job->Stage = Vc7Node1StageP1DoneWaitP2;
                    }
                }
            }

            if (p2DoneSlot != 0UL || p1ErrSlot != 0UL) {
                KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                if (p2DoneSlot != 0UL) {
                    Vc7Node1RetireSliceDecode(Ext, p2DoneSlot, p2DoneSub, p2DoneSeq);
                }
                if (p1ErrSlot != 0UL) {
                    Vc7Node1RetireSliceDecode(Ext, p1ErrSlot, p1ErrSub, p1ErrSeq);
                }
                continue;
            }
        }

        /* 2. Lookahead Phase-1 overlap: while foreground job (e.g. SignalFence) waits on Phase-2,
         *    kick the next queued frame's Phase-1 into the alternate ping-pong scratch half! */
        if (Ext->Node1JobRunning && Ext->Node1P2Active && !Ext->Node1P1Active &&
            Ext->Node1Ring[Ext->Node1ActiveSlot].Stage == Vc7Node1StageWaitPhase2) {
            ULONG lookSlot = (Ext->Node1ActiveSlot + 1UL) % VC7_NODE1_RING_SIZE;
            if (lookSlot != Ext->Node1Tail) {
                PVC7_NODE1_JOB lookJob = &Ext->Node1Ring[lookSlot];
                if (lookJob->InUse && !lookJob->IsAborted && !lookJob->IsFaulted &&
                    lookJob->Stage == Vc7Node1StageIdle) {
                    if (lookJob->DeferredFetch) {
                        lookJob->Stage = Vc7Node1StagePrep;
                        KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                        Vc7Node1ResolveDeferredJob(Ext, lookJob);
                        KeAcquireSpinLock(&Ext->Node1Lock, &oldIrql);
                        if (!lookJob->InUse || lookJob->IsAborted || lookJob->Stage != Vc7Node1StagePrep) {
                            KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                            return;
                        }
                        lookJob->Stage = Vc7Node1StageIdle;
                    }
                    if (!lookJob->IsFaulted &&
                        lookJob->CurrentPacketIdx < lookJob->PacketCount &&
                        lookJob->Packets[lookJob->CurrentPacketIdx].Opcode == Vc7CmdHevcDecode &&
                        !Ext->Node1P1Active && Ext->Node1P2Active &&
                        ReadAcquire(&Ext->HevcClkBoosted) != 0L) {
                        VC7_CMD_PACKET lpkt = lookJob->Packets[lookJob->CurrentPacketIdx];
                        SIZE_T bsHalf = (Ext->HevcBsBytes / 2ULL) & ~63ULL;
                        if (lpkt.u.HevcDecode.BitstreamBytes > 0UL &&
                            lpkt.u.HevcDecode.BitstreamBytes <= (ULONG)bsHalf) {
                            ULONG p1Scratch = 1UL - (Ext->Node1P2ScratchIdx & 1UL);
                            NTSTATUS prepSt = STATUS_SUCCESS;
                            Ext->Node1NextScratchIdx = p1Scratch ^ 1UL;
                            if (!lookJob->Phase2Prepared || lookJob->ScratchIdx != p1Scratch) {
                                lookJob->Phase2Prepared = FALSE;
                                lookJob->Stage          = Vc7Node1StagePrep;
                                KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                                prepSt = Vc7Node1PrepareDecodeJob(Ext, lookJob, &lpkt, p1Scratch);
                                KeAcquireSpinLock(&Ext->Node1Lock, &oldIrql);
                                if (!lookJob->InUse || lookJob->IsAborted || lookJob->Stage != Vc7Node1StagePrep) {
                                    KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                                    return;
                                }
                            }
                            if (NT_SUCCESS(prepSt) && !Ext->Node1P1Active &&
                                (!Ext->Node1P2Active || Ext->Node1P2ScratchIdx != p1Scratch)) {
                                ULONGLONG puPhys  = lookJob->P1PuPhys;
                                ULONGLONG cfPhys  = lookJob->P1CoeffPhys;
                                ULONGLONG cmdPhys = lookJob->P1CmdBufPhys;
                                ULONG puStr       = lookJob->P2PuStride64B;
                                ULONG cfStr       = lookJob->P2CoeffStride64B;
                                ULONG cmdCnt      = lookJob->P1CmdCount;
                                Vc7HevcClkTouchActive(Ext);
                                lookJob->Stage       = Vc7Node1StageWaitPhase1;
                                Ext->Node1P1Active   = TRUE;
                                Ext->Node1P1RingSlot = lookSlot;
                                Vc7Node1SyncActiveHwLocked(Ext);
                                KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                                Vc7Node1KickPhase1Hw(Ext, puPhys, puStr, cfPhys, cfStr, cmdPhys, cmdCnt);
                                continue;
                            } else if (!NT_SUCCESS(prepSt)) {
                                lookJob->IsFaulted   = TRUE;
                                lookJob->FaultStatus = prepSt;
                                lookJob->Stage       = Vc7Node1StageIdle;
                            } else {
                                lookJob->Stage = Vc7Node1StageIdle;
                            }
                        }
                    }
                }
            }
        }

        /* 2b. Pre-prepare next queued Vc7CmdHevcDecode into idle Bs/CmdBuf half while P1 HW is busy:
         *     Vc7Node1PrepareDecodeJob writes ONLY to HevcPicDescScratch, HevcBsVirt[nextScratch], and
         *     HevcCmdBufVirt[nextScratch] (never touching PU/COEFF, and Phase-2 never reads Bs/CmdBuf),
         *     hiding 100% of 500 KB MDL/bitstream copy latency behind Phase-1 hardware CABAC execution! */
        if (Ext->Node1P1Active && ReadAcquire(&Ext->HevcClkBoosted) != 0L) {
            ULONG p1Slot      = Ext->Node1P1RingSlot % VC7_NODE1_RING_SIZE;
            ULONG nextScratch = (Ext->Node1Ring[p1Slot].ScratchIdx & 1UL) ^ 1UL;
            ULONG scanSlot    = (p1Slot + 1UL) % VC7_NODE1_RING_SIZE;
            ULONG targetSlot  = VC7_NODE1_RING_SIZE;

            for (ULONG step = 0UL; step < 3UL && scanSlot != Ext->Node1Tail; step++) {
                PVC7_NODE1_JOB sj = &Ext->Node1Ring[scanSlot];
                if (!sj->InUse || sj->IsAborted || sj->IsFaulted) {
                    break;
                }
                if (sj->Stage == Vc7Node1StageIdle && sj->DeferredFetch) {
                    targetSlot = scanSlot;
                    break;
                }
                if (sj->CurrentPacketIdx < sj->PacketCount &&
                    sj->Packets[sj->CurrentPacketIdx].Opcode == Vc7CmdHevcDecode) {
                    targetSlot = scanSlot;
                    break;
                }
                scanSlot = (scanSlot + 1UL) % VC7_NODE1_RING_SIZE;
            }

            if (targetSlot < VC7_NODE1_RING_SIZE) {
                PVC7_NODE1_JOB nextJob = &Ext->Node1Ring[targetSlot];
                if (nextJob->Stage == Vc7Node1StageIdle && nextJob->DeferredFetch) {
                    nextJob->Stage = Vc7Node1StagePrep;
                    KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                    Vc7Node1ResolveDeferredJob(Ext, nextJob);
                    KeAcquireSpinLock(&Ext->Node1Lock, &oldIrql);
                    if (!nextJob->InUse || nextJob->IsAborted || nextJob->Stage != Vc7Node1StagePrep) {
                        KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                        return;
                    }
                    nextJob->Stage = Vc7Node1StageIdle;
                    KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                    continue;
                }
                if (!nextJob->IsFaulted &&
                    nextJob->Stage == Vc7Node1StageIdle &&
                    nextJob->CurrentPacketIdx < nextJob->PacketCount &&
                    nextJob->Packets[nextJob->CurrentPacketIdx].Opcode == Vc7CmdHevcDecode &&
                    (!nextJob->Phase2Prepared || nextJob->ScratchIdx != nextScratch) &&
                    Ext->Node1P1Active &&
                    (Ext->Node1P1RingSlot % VC7_NODE1_RING_SIZE) == p1Slot) {
                    VC7_CMD_PACKET npkt = nextJob->Packets[nextJob->CurrentPacketIdx];
                    SIZE_T bsHalf = (Ext->HevcBsBytes / 2ULL) & ~63ULL;
                    if (npkt.u.HevcDecode.BitstreamBytes > 0UL &&
                        npkt.u.HevcDecode.BitstreamBytes <= (ULONG)bsHalf) {
                        NTSTATUS prepSt;
                        nextJob->Phase2Prepared = FALSE;
                        nextJob->Stage          = Vc7Node1StagePrep;
                        KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                        prepSt = Vc7Node1PrepareDecodeJob(Ext, nextJob, &npkt, nextScratch);
                        KeAcquireSpinLock(&Ext->Node1Lock, &oldIrql);
                        if (!nextJob->InUse || nextJob->IsAborted || nextJob->Stage != Vc7Node1StagePrep) {
                            KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                            return;
                        }
                        nextJob->Stage = Vc7Node1StageIdle;
                        if (!NT_SUCCESS(prepSt)) {
                            nextJob->IsFaulted   = TRUE;
                            nextJob->FaultStatus = prepSt;
                        }
                        KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                        continue;
                    }
                }
            }
        }

        /* 3. If currently waiting on notify or active foreground job stage, yield */
        if (Ext->Node1Notifying) {
            KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
            return;
        }
        if (!Ext->Node1JobRunning) {
            if (Ext->Node1Head == Ext->Node1Tail) {
                if (Ext->Node1PreemptPending && !Ext->Node1P1Active && !Ext->Node1P2Active) {
                    Ext->Node1PendingNotifyPreempt = TRUE;
                    Ext->Node1Notifying            = TRUE;
                    (VOID)InterlockedOr(&Ext->PendingNotifyFlags, VC7_NOTIFY_PEND_NODE1);
                    queueNotifyDpc = TRUE;
                }
                KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                if (queueNotifyDpc && InterlockedCompareExchange(&Ext->InDxgkDpc, 0L, 0L) == 0L) {
                    (VOID)KeInsertQueueDpc(&Ext->DxgkNotifyDpc, NULL, NULL);
                }
                return;
            }

            Ext->Node1ActiveSlot = Ext->Node1Head;
            Ext->Node1JobRunning = TRUE;
        }

        {
            PVC7_NODE1_JOB cur = &Ext->Node1Ring[Ext->Node1ActiveSlot];
            if (cur->Stage == Vc7Node1StageP1DoneWaitP2) {
                if (Ext->Node1P2Active) {
                    KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                    return;
                }
                {
                    VC7_NODE1_P2_SNAP p2Snap;
                    Vc7Node1CaptureP2Snap(cur, &p2Snap);
                    Ext->Node1P2Active      = TRUE;
                    Ext->Node1P2ScratchIdx  = p2Snap.ScratchIdx;
                    Ext->Node1P2OutSlot     = p2Snap.OutAllocSlot;
                    Ext->Node1P2OutSubslice = p2Snap.OutSubslice;
                    Ext->Node1P2DecodeSeq   = p2Snap.DecodeSeq;
                    Vc7Node1SyncActiveHwLocked(Ext);
                    cur->CurrentPacketIdx++;
                    cur->Stage = Vc7Node1StageIdle;
                    KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                    Vc7Node1KickPhase2Hw(Ext, &p2Snap);
                    continue;
                }
            }
            if (cur->Stage == Vc7Node1StagePrep ||
                cur->Stage == Vc7Node1StageWaitPhase1 ||
                cur->Stage == Vc7Node1StageWaitPhase2 ||
                cur->Stage == Vc7Node1StageWaitWork ||
                cur->Stage == Vc7Node1StageTestHang) {
                KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                return;
            }
        }

        /* 4. Advance packets of active foreground job (releasing Node1Lock around MDL/MMU mappings) */
        {
            PVC7_NODE1_JOB job = &Ext->Node1Ring[Ext->Node1ActiveSlot];
            ULONGLONG rootPd   = job->RootPdPhys;

            if (job->DeferredFetch) {
                job->Stage = Vc7Node1StagePrep;
                KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                Vc7Node1ResolveDeferredJob(Ext, job);
                KeAcquireSpinLock(&Ext->Node1Lock, &oldIrql);
                if (!job->InUse || job->IsAborted || job->Stage != Vc7Node1StagePrep) {
                    KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                    return;
                }
                job->Stage = Vc7Node1StageIdle;
            }

            while (!job->IsFaulted && job->Stage == Vc7Node1StageIdle && job->CurrentPacketIdx < job->PacketCount) {
                VC7_CMD_PACKET pkt = job->Packets[job->CurrentPacketIdx];
                switch (pkt.Opcode) {
                case Vc7CmdNop:
                    job->CurrentPacketIdx++;
                    break;

                case Vc7CmdSignalFence:
                    if (Ext->Node1P2Active) {
                        /* Hold monitored fence until Phase-2 reconstruction completes; loop back for lookahead P1 */
                        job->Stage = Vc7Node1StageWaitPhase2;
                        break;
                    }
                    job->Stage = Vc7Node1StagePrep;
                    KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                    Vc7Node1SignalMonitoredFencePkt(Ext, rootPd, &pkt);
                    KeAcquireSpinLock(&Ext->Node1Lock, &oldIrql);
                    if (!job->InUse || job->IsAborted || job->Stage != Vc7Node1StagePrep) {
                        KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                        return;
                    }
                    job->Stage = Vc7Node1StageIdle;
                    job->CurrentPacketIdx++;
                    break;

                case Vc7CmdTestHang:
                    if (Ext->AllowTdrFaultInject) {
                        if (Ext->Node1P2Active) {
                            job->Stage = Vc7Node1StageWaitPhase2;
                            break;
                        }
                        (VOID)InterlockedExchange(&Ext->Node1EngineHung, 1L);
                        job->Stage = Vc7Node1StageTestHang;
                        KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                        return;
                    }
                    job->IsFaulted   = TRUE;
                    job->FaultStatus = STATUS_ACCESS_DENIED;
                    break;

                case Vc7CmdHevcDecode: {
                    SIZE_T bsHalf = (Ext->HevcBsBytes / 2ULL) & ~63ULL;
                    ULONG p1Scratch;

                    if (Ext->Node1P1Active) {
                        KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                        return;
                    }

                    Vc7HevcClkTouchActive(Ext);

                    /* Ensure RPI_CLK_ID_HEVC is already boosted before kicking BRCM2716 AXI DMA */
                    if (ReadAcquire(&Ext->HevcClkReady) != 0L &&
                        ReadAcquire(&Ext->HevcClkBoosted) == 0L) {
                        (VOID)InterlockedExchange(&Ext->HevcClkDesiredBoost, 1L);
                        job->Stage = Vc7Node1StageWaitWork;
                        KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                        Vc7Node1QueueWork(Ext, VC7_HEVC_WORK_CLK_BOOST);
                        return;
                    }

                    /* If bitstream needs larger ping-pong half, drain any active P2 then grow at PASSIVE_LEVEL */
                    if (pkt.u.HevcDecode.BitstreamBytes > (ULONG)bsHalf &&
                        pkt.u.HevcDecode.BitstreamBytes <= (ULONG)VC7_HEVC_BS_MAX_BYTES) {
                        if (Ext->Node1P2Active) {
                            job->Stage = Vc7Node1StageWaitPhase2;
                            break;
                        }
                        Ext->HevcWorkNeedBsBytes = (SIZE_T)pkt.u.HevcDecode.BitstreamBytes * 2ULL;
                        job->Stage = Vc7Node1StageWaitWork;
                        KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                        Vc7Node1QueueWork(Ext, VC7_HEVC_WORK_GROW_BITSTREAM);
                        return;
                    }

                    p1Scratch = Ext->Node1P2Active
                                    ? (1UL - (Ext->Node1P2ScratchIdx & 1UL))
                                    : (job->Phase2Prepared ? (job->ScratchIdx & 1UL) : (Ext->Node1NextScratchIdx & 1UL));
                    Ext->Node1NextScratchIdx = p1Scratch ^ 1UL;

                    if (!job->Phase2Prepared || job->ScratchIdx != p1Scratch) {
                        NTSTATUS prepSt;
                        job->Phase2Prepared = FALSE;
                        job->Stage          = Vc7Node1StagePrep;
                        KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                        prepSt = Vc7Node1PrepareDecodeJob(Ext, job, &pkt, p1Scratch);
                        KeAcquireSpinLock(&Ext->Node1Lock, &oldIrql);
                        if (!job->InUse || job->IsAborted || job->Stage != Vc7Node1StagePrep) {
                            KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                            return;
                        }
                        job->Stage = Vc7Node1StageIdle;
                        if (!NT_SUCCESS(prepSt)) {
                            job->IsFaulted   = TRUE;
                            job->FaultStatus = prepSt;
                            break;
                        }
                    }

                    if (Ext->Node1P1Active || (Ext->Node1P2Active && Ext->Node1P2ScratchIdx == p1Scratch)) {
                        KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                        return;
                    }

                    {
                        ULONGLONG puPhys  = job->P1PuPhys;
                        ULONGLONG cfPhys  = job->P1CoeffPhys;
                        ULONGLONG cmdPhys = job->P1CmdBufPhys;
                        ULONG puStr       = job->P2PuStride64B;
                        ULONG cfStr       = job->P2CoeffStride64B;
                        ULONG cmdCnt      = job->P1CmdCount;

                        job->Stage           = Vc7Node1StageWaitPhase1;
                        Ext->Node1P1Active   = TRUE;
                        Ext->Node1P1RingSlot = Ext->Node1ActiveSlot;
                        Vc7Node1SyncActiveHwLocked(Ext);
                        KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                        Vc7Node1KickPhase1Hw(Ext, puPhys, puStr, cfPhys, cfStr, cmdPhys, cmdCnt);
                        return;
                    }
                }

                default:
                    job->IsFaulted   = TRUE;
                    job->FaultStatus = STATUS_ACCESS_DENIED;
                    break;
                }
            }

            if (job->Stage != Vc7Node1StageIdle) {
                /* E.g. SignalFence just transitioned to Vc7Node1StageWaitPhase2: loop back for Step 2 lookahead! */
                KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                continue;
            }

            /* If job faulted mid-stream, still honor any trailing SignalFence packets (after any in-flight P2) */
            if (job->IsFaulted) {
                if (Ext->Node1P2Active) {
                    job->Stage = Vc7Node1StageWaitPhase2;
                    KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                    continue;
                }
                job->Stage = Vc7Node1StagePrep;
                KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                Vc7Node1RetireJobDecodes(Ext, job);
                KeAcquireSpinLock(&Ext->Node1Lock, &oldIrql);
                if (!job->InUse || job->IsAborted || job->Stage != Vc7Node1StagePrep) {
                    KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                    return;
                }
                job->Stage = Vc7Node1StageIdle;
                while (job->CurrentPacketIdx < job->PacketCount) {
                    VC7_CMD_PACKET fpkt = job->Packets[job->CurrentPacketIdx];
                    job->CurrentPacketIdx++;
                    if (fpkt.Opcode == Vc7CmdSignalFence) {
                        job->Stage = Vc7Node1StagePrep;
                        KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                        Vc7Node1SignalMonitoredFencePkt(Ext, rootPd, &fpkt);
                        KeAcquireSpinLock(&Ext->Node1Lock, &oldIrql);
                        if (!job->InUse || job->IsAborted || job->Stage != Vc7Node1StagePrep) {
                            KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
                            return;
                        }
                        job->Stage = Vc7Node1StageIdle;
                    }
                }
            }

            /* Retire job cleanly via DMA_COMPLETED on CPU 3 DxgkNotifyDpc (matching Node 0) */
            {
                UINT doneFence                  = job->SubmissionFenceId;
                job->InUse                      = FALSE;
                job->IsAborted                  = FALSE;
                Ext->Node1JobRunning            = FALSE;
                Ext->Node1Head                  = (Ext->Node1Head + 1UL) % VC7_NODE1_RING_SIZE;
                Ext->Node1LastCompletedFence    = doneFence;
                Ext->Node1PendingCompletedFenceId = doneFence;
                Ext->Node1PendingNotifyCompleted = TRUE;
                Ext->Node1Notifying             = TRUE;
                (VOID)InterlockedOr(&Ext->PendingNotifyFlags, VC7_NOTIFY_PEND_NODE1);
                queueNotifyDpc                  = TRUE;
            }
        }

        KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
        if (queueNotifyDpc && InterlockedCompareExchange(&Ext->InDxgkDpc, 0L, 0L) == 0L) {
            (VOID)KeInsertQueueDpc(&Ext->DxgkNotifyDpc, NULL, NULL);
        }
        return;
    }
}

_Use_decl_annotations_
VOID
Vc7Node1DpcProcess(
    PVC7_DEVICE_EXTENSION Ext
)
{
    if (Ext == NULL || !Ext->Node1Ready || !Ext->Started || Ext->Removing ||
        Ext->Node1Ring == NULL || ReadAcquire(&Ext->Node1InReset) != 0L) {
        return;
    }

    /* SMP serialization & reset/last-close drain gate across dropped-lock prep windows */
    if (InterlockedIncrement(&Ext->Node1DpcActive) > 1L) {
        return;
    }

    do {
        if (ReadAcquire(&Ext->Node1InReset) == 0L &&
            Ext->Node1Ready && Ext->Started && !Ext->Removing) {
            Vc7Node1DpcProcessInner(Ext);
        }
    } while (InterlockedDecrement(&Ext->Node1DpcActive) > 0L);
}

_Use_decl_annotations_
static VOID
Vc7Node1DpcRoutine(
    PKDPC Dpc,
    PVOID DeferredContext,
    PVOID SystemArgument1,
    PVOID SystemArgument2
)
{
    UNREFERENCED_PARAMETER(Dpc);
    UNREFERENCED_PARAMETER(SystemArgument1);
    UNREFERENCED_PARAMETER(SystemArgument2);
    if (DeferredContext != NULL) {
        Vc7Node1DpcProcess((PVC7_DEVICE_EXTENSION)DeferredContext);
    }
}

/* =========================================================================
 * WDDM 2.7 Node 1 Submission, Validation, Preemption & Independent TDR DDIs
 * ========================================================================= */

static LONG
Vc7Node1ReadContextUnmapGen(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_opt_ const VC7_GPU_CONTEXT *Ctx
)
{
    LONG gen = ReadAcquire(&Ext->MmuUnmapGen);
    if (Ctx != NULL) {
        if (Ctx->Process != NULL) {
            gen = (LONG)((ULONG)gen + (ULONG)ReadAcquire(&Ctx->Process->Generation));
        } else if (Ctx->Device != NULL && Ctx->Device->Process != NULL) {
            gen = (LONG)((ULONG)gen + (ULONG)ReadAcquire(&Ctx->Device->Process->Generation));
        }
    }
    return gen;
}

static ULONGLONG
Vc7Node1ResolveContextRootPd(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_opt_ const VC7_GPU_CONTEXT *Ctx
)
{
    if (Ctx != NULL) {
        if (Ctx->RootPdPhys != 0ULL) {
            return Ctx->RootPdPhys;
        }
        if (Ctx->Process != NULL && Ctx->Process->RootPdPhys != 0ULL) {
            return Ctx->Process->RootPdPhys;
        }
        if (Ctx->Device != NULL && Ctx->Device->Process != NULL &&
            Ctx->Device->Process->RootPdPhys != 0ULL) {
            return Ctx->Device->Process->RootPdPhys;
        }
        if (Ctx->IsSystemContext) {
            return Ext->PagingRootPdPhys;
        }
    }
    return 0ULL;
}

_Use_decl_annotations_
NTSTATUS
Vc7Node1ValidateSubmit(
    PVC7_DEVICE_EXTENSION Ext,
    CONST DXGKARG_VALIDATESUBMITCOMMAND *Args
)
{
    PVC7_GPU_CONTEXT ctx;
    ULONGLONG rootPdPhys;
    DECLSPEC_ALIGN(8) VC7_CMD_STREAM_HEADER hdr;
    ULONG pktBytes = 0UL;
    ULONG expectBytes = 0UL;
    NTSTATUS st;

    /* ADAPTER_RENDER::DdiValidateSubmitCommand ONLY permits STATUS_SUCCESS or STATUS_INVALID_USER_BUFFER */
    if (Ext == NULL || Args == NULL ||
        Args->Flags.HardwareQueueSubmission ||
        Args->ContextCount == 0U) {
        return STATUS_INVALID_USER_BUFFER;
    }

    ctx = (PVC7_GPU_CONTEXT)Args->Context[0];
    if (ctx == NULL || ctx->NodeOrdinal != VC7_NODE_HEVC) {
        return STATUS_INVALID_USER_BUFFER;
    }
    if (ctx->IsSystemContext) {
        return STATUS_SUCCESS;
    }

    rootPdPhys = Vc7Node1ResolveContextRootPd(Ext, ctx);
    if (rootPdPhys == 0ULL ||
        Args->Commands < VC7_USER_GPU_VA_MIN ||
        Args->Commands >= VC7_USER_GPU_VA_LIMIT ||
        Args->CommandLength < sizeof(VC7_CMD_STREAM_HEADER) ||
        (ULONGLONG)Args->CommandLength > (VC7_USER_GPU_VA_LIMIT - Args->Commands)) {
        return STATUS_INVALID_USER_BUFFER;
    }

    {
        BOOLEAN claimedScratch = (InterlockedCompareExchange(&ctx->ValidateScratchBusy, 1L, 0L) == 0L);
        BOOLEAN singleCopyDone = FALSE;
        PVC7_CMD_PACKET preCopiedPkts = NULL;

        RtlZeroMemory(&hdr, sizeof(hdr));
        if (claimedScratch && Args->CommandLength <= (ULONG)sizeof(ctx->ValidateStreamScratch)) {
            BOOLEAN vramCmdDone = FALSE;
            LONG unmapGenInit = ReadAcquire(&Ext->MmuUnmapGen);
            ULONGLONG cmdPageInit = Args->Commands & ~0xFFFULL;
            ULONG cmdOffInit = (ULONG)(Args->Commands & 0xFFFULL);
            if (ctx->Process != NULL) {
                unmapGenInit = (LONG)((ULONG)unmapGenInit + (ULONG)ReadAcquire(&ctx->Process->Generation));
            } else if (ctx->Device != NULL && ctx->Device->Process != NULL) {
                unmapGenInit = (LONG)((ULONG)unmapGenInit + (ULONG)ReadAcquire(&ctx->Device->Process->Generation));
            }
            if (Ext->LocalVramVirt != NULL &&
                ctx->CmdPageRootPd == rootPdPhys &&
                ctx->CmdPageUnmapGen == unmapGenInit &&
                ((ULONGLONG)cmdOffInit + (ULONGLONG)Args->CommandLength) <= (ULONGLONG)V3D_MMU_PAGE_SIZE) {
                for (ULONG ci = 0UL; ci < VC7_CMD_PAGE_CACHE_SLOTS; ci++) {
                    SIZE_T vramOff = ctx->CmdPageVramOffset[ci];
                    if (cmdPageInit != 0ULL &&
                        ctx->CmdPageGpuVa[ci] == cmdPageInit &&
                        (vramOff + (SIZE_T)V3D_MMU_PAGE_SIZE) <= Ext->LocalVramBytes) {
                        RtlCopyMemory(
                            ctx->ValidateStreamScratch,
                            (const UCHAR *)Ext->LocalVramVirt + vramOff + cmdOffInit,
                            Args->CommandLength
                        );
                        LONG unmapGenPost = ReadAcquire(&Ext->MmuUnmapGen);
                        if (ctx->Process != NULL) {
                            unmapGenPost = (LONG)((ULONG)unmapGenPost + (ULONG)ReadAcquire(&ctx->Process->Generation));
                        } else if (ctx->Device != NULL && ctx->Device->Process != NULL) {
                            unmapGenPost = (LONG)((ULONG)unmapGenPost + (ULONG)ReadAcquire(&ctx->Device->Process->Generation));
                        }
                        if (unmapGenPost == unmapGenInit) {
                            vramCmdDone = TRUE;
                        }
                        break;
                    }
                }
            }
            if (!vramCmdDone) {
                st = Vc7MmuCopyFromGpuVa(
                    Ext,
                    rootPdPhys,
                    Args->Commands,
                    ctx->ValidateStreamScratch,
                    Args->CommandLength
                );
                if (!NT_SUCCESS(st)) {
                    (VOID)InterlockedExchange(&ctx->ValidateScratchBusy, 0L);
                    return STATUS_INVALID_USER_BUFFER;
                }
                if (Ext->LocalVramVirt != NULL &&
                    ((ULONGLONG)cmdOffInit + (ULONGLONG)Args->CommandLength) <= (ULONGLONG)V3D_MMU_PAGE_SIZE) {
                    ULONGLONG pa0 = 0ULL;
                    BOOLEAN w0 = FALSE;
                    ULONGLONG vramBase = (ULONGLONG)Ext->LocalVramPhys.QuadPart;
                    if (Vc7MmuLookupGpuVa(Ext, rootPdPhys, cmdPageInit, &pa0, &w0) &&
                        pa0 >= vramBase &&
                        (pa0 + V3D_MMU_PAGE_SIZE) <= (vramBase + (ULONGLONG)Ext->LocalVramBytes)) {
                        if (ctx->CmdPageRootPd != rootPdPhys || ctx->CmdPageUnmapGen != unmapGenInit) {
                            RtlZeroMemory(ctx->CmdPageGpuVa, sizeof(ctx->CmdPageGpuVa));
                            ctx->CmdPageRootPd   = rootPdPhys;
                            ctx->CmdPageUnmapGen = unmapGenInit;
                        }
                        ULONG ps = ctx->CmdPageNextSlot % VC7_CMD_PAGE_CACHE_SLOTS;
                        ctx->CmdPageNextSlot       = ps + 1UL;
                        ctx->CmdPageVramOffset[ps] = (SIZE_T)(pa0 - vramBase);
                        __dmb(_ARM64_BARRIER_ISHST);
                        ctx->CmdPageGpuVa[ps]      = cmdPageInit;
                    }
                }
            }
            RtlCopyMemory(&hdr, ctx->ValidateStreamScratch, sizeof(hdr));
            preCopiedPkts  = (PVC7_CMD_PACKET)(ctx->ValidateStreamScratch + sizeof(VC7_CMD_STREAM_HEADER));
            singleCopyDone = TRUE;
        } else {
            if (!Vc7MmuValidateUserRange(Ext, rootPdPhys, Args->Commands, Args->CommandLength, FALSE)) {
                if (claimedScratch) {
                    (VOID)InterlockedExchange(&ctx->ValidateScratchBusy, 0L);
                }
                return STATUS_INVALID_USER_BUFFER;
            }
            st = Vc7MmuCopyFromGpuVa(Ext, rootPdPhys, Args->Commands, &hdr, sizeof(hdr));
            if (!NT_SUCCESS(st)) {
                if (claimedScratch) {
                    (VOID)InterlockedExchange(&ctx->ValidateScratchBusy, 0L);
                }
                return STATUS_INVALID_USER_BUFFER;
            }
        }

        if (hdr.Magic != VC7_CMD_STREAM_MAGIC ||
            hdr.Version != VC7_CMD_STREAM_VERSION ||
            hdr.PacketCount > VC7_CMD_MAX_PACKETS) {
            if (claimedScratch) {
                (VOID)InterlockedExchange(&ctx->ValidateScratchBusy, 0L);
            }
            return STATUS_INVALID_USER_BUFFER;
        }

        pktBytes    = hdr.PacketCount * (ULONG)sizeof(VC7_CMD_PACKET);
        expectBytes = (ULONG)sizeof(VC7_CMD_STREAM_HEADER) + pktBytes;
        if (hdr.TotalBytes != expectBytes || expectBytes > Args->CommandLength) {
            if (claimedScratch) {
                (VOID)InterlockedExchange(&ctx->ValidateScratchBusy, 0L);
            }
            return STATUS_INVALID_USER_BUFFER;
        }

        if (hdr.PacketCount > 0UL) {
            VC7_CMD_PACKET stackPkts[8];
            BOOLEAN heapPkts = FALSE;
            PVC7_CMD_PACKET pkts = NULL;
            LONG unmapGenBefore = ReadAcquire(&Ext->MmuUnmapGen);
            VC7_PKT_VALID_CACHE validCache;

            if (ctx->Process != NULL) {
                unmapGenBefore = (LONG)((ULONG)unmapGenBefore + (ULONG)ReadAcquire(&ctx->Process->Generation));
            } else if (ctx->Device != NULL && ctx->Device->Process != NULL) {
                unmapGenBefore = (LONG)((ULONG)unmapGenBefore + (ULONG)ReadAcquire(&ctx->Device->Process->Generation));
            }

            if (singleCopyDone) {
                pkts = preCopiedPkts;
                st   = STATUS_SUCCESS;
            } else if (claimedScratch) {
                pkts = (PVC7_CMD_PACKET)(ctx->ValidateStreamScratch + sizeof(VC7_CMD_STREAM_HEADER));
                st = Vc7MmuCopyFromGpuVa(
                    Ext,
                    rootPdPhys,
                    Args->Commands + sizeof(VC7_CMD_STREAM_HEADER),
                    pkts,
                    pktBytes
                );
            } else if (hdr.PacketCount <= RTL_NUMBER_OF(stackPkts)) {
                pkts = stackPkts;
                st = Vc7MmuCopyFromGpuVa(
                    Ext,
                    rootPdPhys,
                    Args->Commands + sizeof(VC7_CMD_STREAM_HEADER),
                    pkts,
                    pktBytes
                );
            } else {
                heapPkts = TRUE;
                pkts = (PVC7_CMD_PACKET)ExAllocatePool2(
                    POOL_FLAG_NON_PAGED,
                    pktBytes,
                    VC7_POOL_TAG
                );
                if (pkts == NULL) {
                    return STATUS_INVALID_USER_BUFFER;
                }
                st = Vc7MmuCopyFromGpuVa(
                    Ext,
                    rootPdPhys,
                    Args->Commands + sizeof(VC7_CMD_STREAM_HEADER),
                    pkts,
                    pktBytes
                );
            }

            RtlZeroMemory(&validCache, sizeof(validCache));
            if (NT_SUCCESS(st) && claimedScratch &&
                ctx->PktValidCacheUnmapGen == unmapGenBefore &&
                ctx->PktValidCacheRootPd == rootPdPhys) {
                validCache = ctx->PktValidCache;
            }

            if (NT_SUCCESS(st)) {
                PVC7_PROCESS_CTX ownerProc = (ctx->Process != NULL)
                                                 ? ctx->Process
                                                 : ((ctx->Device != NULL) ? ctx->Device->Process : NULL);
                HANDLE ownerPid = PsGetCurrentProcessId();

                for (ULONG i = 0UL; i < hdr.PacketCount; i++) {
                    const VC7_CMD_PACKET *p = &pkts[i];
                    if (p->SizeBytes != sizeof(VC7_CMD_PACKET) || p->Reserved != 0UL) {
                        st = STATUS_INVALID_USER_BUFFER;
                        break;
                    }

                    switch (p->Opcode) {
                    case Vc7CmdNop:
                        st = STATUS_SUCCESS;
                        break;

                    case Vc7CmdTestHang:
                        st = Ext->AllowTdrFaultInject ? STATUS_SUCCESS : STATUS_INVALID_USER_BUFFER;
                        break;

                    case Vc7CmdHevcDecode: {
                        ULONG pdBytes = p->u.HevcDecode.PicDescBytes;
                        ULONG bsBytes = p->u.HevcDecode.BitstreamBytes;
                        SIZE_T maxPd  = sizeof(VC7_HEVC_PIC_DESC) +
                                        ((SIZE_T)(VC7_HEVC_MAX_SLICES - 1UL) * sizeof(VC7_HEVC_SLICE_DESC));
                        PVC7_HEVC_PIC_DESC tmpPic = NULL;
                        BOOLEAN claimedPicScratch = FALSE;
                        BOOLEAN heapPic = FALSE;

                        /* Sanitize KMD-internal ReservedHevc[3] scratch and reject non-zero ReservedHevc[0..2] */
                        pkts[i].u.HevcDecode.ReservedHevc[3] = 0ULL;
                        if (p->u.HevcDecode.ReservedHevc[0] != 0ULL ||
                            p->u.HevcDecode.ReservedHevc[1] != 0ULL ||
                            p->u.HevcDecode.ReservedHevc[2] != 0ULL ||
                            pdBytes < sizeof(VC7_HEVC_PIC_DESC) || (SIZE_T)pdBytes > maxPd ||
                            bsBytes == 0UL || bsBytes > (ULONG)VC7_HEVC_BS_MAX_BYTES ||
                            p->u.HevcDecode.PicDescGpuVa < VC7_USER_GPU_VA_MIN ||
                            p->u.HevcDecode.PicDescGpuVa >= VC7_USER_GPU_VA_LIMIT ||
                            (ULONGLONG)pdBytes > (VC7_USER_GPU_VA_LIMIT - p->u.HevcDecode.PicDescGpuVa) ||
                            p->u.HevcDecode.BitstreamGpuVa < VC7_USER_GPU_VA_MIN ||
                            p->u.HevcDecode.BitstreamGpuVa >= VC7_USER_GPU_VA_LIMIT ||
                            (ULONGLONG)bsBytes > (VC7_USER_GPU_VA_LIMIT - p->u.HevcDecode.BitstreamGpuVa)) {
                            st = STATUS_INVALID_USER_BUFFER;
                            break;
                        }
                        if (!Vc7MmuValidateUserRangeCached(
                                Ext, rootPdPhys, p->u.HevcDecode.BitstreamGpuVa, bsBytes, FALSE, &validCache)) {
                            st = STATUS_INVALID_USER_BUFFER;
                            break;
                        }

                        if (ctx->HevcValidatePicScratch != NULL &&
                            (SIZE_T)pdBytes <= ctx->HevcValidatePicScratchBytes &&
                            InterlockedCompareExchange(&ctx->HevcPicScratchBusy, 1L, 0L) == 0L) {
                            tmpPic            = (PVC7_HEVC_PIC_DESC)ctx->HevcValidatePicScratch;
                            claimedPicScratch = TRUE;
                        } else {
                            tmpPic = (PVC7_HEVC_PIC_DESC)ExAllocatePool2(POOL_FLAG_NON_PAGED, pdBytes, VC7_POOL_TAG);
                            if (tmpPic == NULL) {
                                st = STATUS_INVALID_USER_BUFFER;
                                break;
                            }
                            heapPic = TRUE;
                        }

                        {
                            BOOLEAN picFastDone = FALSE;
                            ULONGLONG picPage = p->u.HevcDecode.PicDescGpuVa & ~0xFFFULL;
                            ULONG picOff = (ULONG)(p->u.HevcDecode.PicDescGpuVa & 0xFFFULL);
                            if (claimedScratch &&
                                Ext->LocalVramVirt != NULL &&
                                ctx->CmdPageRootPd == rootPdPhys &&
                                ctx->CmdPageUnmapGen == unmapGenBefore &&
                                ((ULONGLONG)picOff + (ULONGLONG)pdBytes) <= (ULONGLONG)V3D_MMU_PAGE_SIZE) {
                                for (ULONG ci = 0UL; ci < VC7_CMD_PAGE_CACHE_SLOTS; ci++) {
                                    SIZE_T vramOff = ctx->CmdPageVramOffset[ci];
                                    if (picPage != 0ULL &&
                                        ctx->CmdPageGpuVa[ci] == picPage &&
                                        (vramOff + (SIZE_T)V3D_MMU_PAGE_SIZE) <= Ext->LocalVramBytes) {
                                        RtlCopyMemory(
                                            tmpPic,
                                            (const UCHAR *)Ext->LocalVramVirt + vramOff + picOff,
                                            pdBytes
                                        );
                                        if (Vc7Node1ReadContextUnmapGen(Ext, ctx) == unmapGenBefore) {
                                            picFastDone = TRUE;
                                            st          = STATUS_SUCCESS;
                                        }
                                        break;
                                    }
                                }
                            }
                            if (!picFastDone) {
                                st = Vc7MmuCopyFromGpuVa(Ext, rootPdPhys, p->u.HevcDecode.PicDescGpuVa, tmpPic, pdBytes);
                                if (NT_SUCCESS(st) &&
                                    claimedScratch &&
                                    Ext->LocalVramVirt != NULL &&
                                    ((ULONGLONG)picOff + (ULONGLONG)pdBytes) <= (ULONGLONG)V3D_MMU_PAGE_SIZE) {
                                    ULONGLONG paP = 0ULL;
                                    BOOLEAN wP = FALSE;
                                    ULONGLONG vramBase = (ULONGLONG)Ext->LocalVramPhys.QuadPart;
                                    if (Vc7MmuLookupGpuVa(Ext, rootPdPhys, picPage, &paP, &wP) &&
                                        paP >= vramBase &&
                                        (paP + V3D_MMU_PAGE_SIZE) <= (vramBase + (ULONGLONG)Ext->LocalVramBytes)) {
                                        if (ctx->CmdPageRootPd != rootPdPhys || ctx->CmdPageUnmapGen != unmapGenBefore) {
                                            RtlZeroMemory(ctx->CmdPageGpuVa, sizeof(ctx->CmdPageGpuVa));
                                            ctx->CmdPageRootPd   = rootPdPhys;
                                            ctx->CmdPageUnmapGen = unmapGenBefore;
                                        }
                                        ULONG ps = ctx->CmdPageNextSlot % VC7_CMD_PAGE_CACHE_SLOTS;
                                        ctx->CmdPageNextSlot       = ps + 1UL;
                                        ctx->CmdPageVramOffset[ps] = (SIZE_T)(paP - vramBase);
                                        __dmb(_ARM64_BARRIER_ISHST);
                                        ctx->CmdPageGpuVa[ps]      = picPage;
                                    }
                                }
                            }
                        }
                        if (NT_SUCCESS(st)) {
                            /* Fast path: validate output + DPB refs + slice syntax under a single HevcAllocLock
                             * when DPB slices are already allocated (100% of steady-state frames after GOP 0). */
                            st = Vc7Node1ValidatePicDescContent(
                                Ext,
                                tmpPic,
                                pdBytes,
                                bsBytes,
                                p->u.HevcDecode.OutputAllocSlot,
                                p->u.HevcDecode.OutputSubslice,
                                ownerProc,
                                ownerPid
                            );
                            if (!NT_SUCCESS(st)) {
                                NTSTATUS ensSt = Vc7Node1EnsureSliceAllocated(
                                    Ext,
                                    p->u.HevcDecode.OutputAllocSlot,
                                    p->u.HevcDecode.OutputSubslice,
                                    ownerProc,
                                    ownerPid,
                                    FALSE
                                );
                                if (NT_SUCCESS(ensSt) &&
                                    tmpPic->Magic == VC7_HEVC_PIC_DESC_MAGIC &&
                                    tmpPic->Version == VC7_HEVC_PIC_DESC_VERSION) {
                                    for (ULONG ri = 0UL; ri < VC7_HEVC_MAX_DPB_REFS; ri++) {
                                        if ((tmpPic->DpbRefs[ri].Flags & VC7_HEVC_REF_FLAG_VALID) != 0UL) {
                                            ensSt = Vc7Node1EnsureSliceAllocated(
                                                Ext,
                                                tmpPic->DpbRefs[ri].AllocSlot,
                                                tmpPic->DpbRefs[ri].Subslice,
                                                ownerProc,
                                                ownerPid,
                                                FALSE
                                            );
                                            if (!NT_SUCCESS(ensSt)) {
                                                break;
                                            }
                                        }
                                    }
                                }
                                if (NT_SUCCESS(ensSt)) {
                                    st = Vc7Node1ValidatePicDescContent(
                                        Ext,
                                        tmpPic,
                                        pdBytes,
                                        bsBytes,
                                        p->u.HevcDecode.OutputAllocSlot,
                                        p->u.HevcDecode.OutputSubslice,
                                        ownerProc,
                                        ownerPid
                                    );
                                }
                            }
                        } else {
                            st = STATUS_INVALID_USER_BUFFER;
                        }

                        if (claimedPicScratch) {
                            (VOID)InterlockedExchange(&ctx->HevcPicScratchBusy, 0L);
                        } else if (heapPic) {
                            ExFreePoolWithTag(tmpPic, VC7_POOL_TAG);
                        }
                        break;
                    }

                    /* Strictly reject all Node 0 / kernel-internal opcodes on Node 1 */
                    default:
                        st = STATUS_INVALID_USER_BUFFER;
                        break;
                    }

                    if (!NT_SUCCESS(st)) {
                        break;
                    }
                }
            }

            if (NT_SUCCESS(st)) {
                /* Stamp monotonic per-slice QueuedDecodeSeq so Node 0 DetileBind awaits Phase-2 without user CPU spin */
                {
                    KIRQL seqIrql;
                    PVC7_PROCESS_CTX seqProc = (ctx->Process != NULL)
                                                   ? ctx->Process
                                                   : ((ctx->Device != NULL) ? ctx->Device->Process : NULL);
                    HANDLE seqPid = PsGetCurrentProcessId();
                    KeAcquireSpinLock(&Ext->HevcAllocLock, &seqIrql);
                    for (ULONG pi = 0UL; pi < hdr.PacketCount; pi++) {
                        if (pkts[pi].Opcode == Vc7CmdHevcDecode) {
                            PVC7_ALLOCATION outA = Vc7Node1FindAllocLocked(
                                Ext,
                                pkts[pi].u.HevcDecode.OutputAllocSlot,
                                seqProc,
                                seqPid
                            );
                            ULONG sub = pkts[pi].u.HevcDecode.OutputSubslice;
                            if (outA != NULL && sub < outA->ContigSliceCount && outA->ContigSlices != NULL) {
                                LONG64 dSeq = InterlockedIncrement64(&Ext->HevcDecodeSeqGen);
                                (VOID)InterlockedExchange64(&outA->ContigSlices[sub].QueuedDecodeSeq, dSeq);
                                pkts[pi].u.HevcDecode.ReservedHevc[3] = (ULONGLONG)dSeq;
                            }
                        }
                    }
                    KeReleaseSpinLock(&Ext->HevcAllocLock, seqIrql);
                }

                /* Cache validated packets in ctx->ValidDigests for O(1) SubmitCommandVirtual.
                 * Note: Vc7Node1ValidateSubmit NEVER short-circuits validation on ValidDigests;
                 * every submission validates afresh and stamps a fresh monotonic QueuedDecodeSeq
                 * into pkts[pi].u.HevcDecode.ReservedHevc[3], and Vc7Node1SubmitVirtual consumes
                 * each ValidDigests entry at most once (HasCachedPkts = FALSE) in FIFO Seq order. */
                ULONGLONG cmdsVa = Args->Commands;
                ULONG cmdLen     = Args->CommandLength;
                LONG unmapGenNow = Vc7Node1ReadContextUnmapGen(Ext, ctx);
                PVC7_CMD_PACKET heapCopy = NULL;
                PVC7_CMD_PACKET oldHeapToFree = NULL;
                ULONG evictedSlot   = 0UL;
                ULONG evictedSub    = 0UL;
                LONG64 evictedSeq   = 0LL;
                BOOLEAN gotDigestLock = FALSE;

                if (hdr.PacketCount > VC7_SUBMIT_INLINE_PKTS) {
                    heapCopy = (PVC7_CMD_PACKET)ExAllocatePool2(POOL_FLAG_NON_PAGED, pktBytes, VC7_POOL_TAG);
                    if (heapCopy != NULL) {
                        RtlCopyMemory(heapCopy, pkts, pktBytes);
                    }
                }
                if (claimedScratch && unmapGenNow == unmapGenBefore) {
                    ctx->PktValidCacheUnmapGen = unmapGenBefore;
                    ctx->PktValidCacheRootPd   = rootPdPhys;
                    ctx->PktValidCache         = validCache;
                }
                for (ULONG sp = 0UL; sp < 64UL; sp++) {
                    if (InterlockedCompareExchange(&ctx->DigestBusy, 1L, 0L) == 0L) {
                        gotDigestLock = TRUE;
                        break;
                    }
                    YieldProcessor();
                }
                if (gotDigestLock) {
                    ULONG slot = ctx->ValidDigestCursor % VC7_VALID_DIGEST_SLOTS;
                    if (ctx->ValidDigests[slot].HasCachedPkts) {
                        /* If an older validated submission was aborted before SubmitVirtual consumed it,
                         * capture its stranded sequence so Node 0 DetileBind cannot stall on it. */
                        ULONG evCnt = ctx->ValidDigests[slot].CachedPktCount;
                        const VC7_CMD_PACKET *evPkts = (evCnt <= VC7_SUBMIT_INLINE_PKTS)
                                                           ? ctx->ValidDigests[slot].CachedPkts
                                                           : ctx->ValidDigests[slot].HeapPkts;
                        if (evPkts != NULL && evCnt <= VC7_CMD_MAX_PACKETS) {
                            for (ULONG ei = 0UL; ei < evCnt; ei++) {
                                if (evPkts[ei].Opcode == Vc7CmdHevcDecode &&
                                    evPkts[ei].u.HevcDecode.OutputAllocSlot != 0UL &&
                                    evPkts[ei].u.HevcDecode.ReservedHevc[3] != 0ULL) {
                                    evictedSlot = evPkts[ei].u.HevcDecode.OutputAllocSlot;
                                    evictedSub  = evPkts[ei].u.HevcDecode.OutputSubslice;
                                    evictedSeq  = (LONG64)evPkts[ei].u.HevcDecode.ReservedHevc[3];
                                }
                            }
                        }
                    }
                    oldHeapToFree = ctx->ValidDigests[slot].HeapPkts;
                    ctx->ValidDigests[slot].HeapPkts      = NULL;
                    {
                        ULONG trackedIdx = VC7_RECENT_CTX_SLOTS;
                        for (ULONG ri = 0UL; ri < VC7_RECENT_CTX_SLOTS; ri++) {
                            if (Ext->RecentCtx[ri] == ctx) {
                                trackedIdx = ri;
                                break;
                            }
                        }
                        if (trackedIdx >= VC7_RECENT_CTX_SLOTS) {
                            trackedIdx = ((ULONG)InterlockedIncrement(&Ext->RecentCtxCursor) - 1UL) &
                                         (VC7_RECENT_CTX_SLOTS - 1UL);
                            Ext->RecentCtx[trackedIdx] = ctx;
                        }
                        Ext->RecentDigestPtr[trackedIdx] = &ctx->ValidDigests[slot];
                    }
                    ctx->ValidDigestCursor                = slot + 1UL;
                    ctx->ValidDigestSeq++;
                    ctx->ValidDigests[slot].CommandsVa    = cmdsVa;
                    ctx->ValidDigests[slot].CommandLength = cmdLen;
                    ctx->ValidDigests[slot].MmuUnmapGen   = unmapGenNow;
                    ctx->ValidDigests[slot].Seq           = ctx->ValidDigestSeq;
                    if (hdr.PacketCount <= VC7_SUBMIT_INLINE_PKTS) {
                        RtlCopyMemory(ctx->ValidDigests[slot].CachedPkts, pkts, pktBytes);
                        ctx->ValidDigests[slot].CachedPktCount = hdr.PacketCount;
                        ctx->ValidDigests[slot].HasCachedPkts  = TRUE;
                    } else if (heapCopy != NULL) {
                        ctx->ValidDigests[slot].HeapPkts       = heapCopy;
                        ctx->ValidDigests[slot].CachedPktCount = hdr.PacketCount;
                        ctx->ValidDigests[slot].HasCachedPkts  = TRUE;
                        heapCopy                               = NULL;
                    } else {
                        ctx->ValidDigests[slot].CachedPktCount = 0UL;
                        ctx->ValidDigests[slot].HasCachedPkts  = FALSE;
                    }
                    (VOID)InterlockedExchange(&ctx->DigestBusy, 0L);
                }
                if (evictedSlot != 0UL && evictedSeq > 0LL) {
                    KIRQL evIrql;
                    KeAcquireSpinLock(&Ext->HevcAllocLock, &evIrql);
                    {
                        PVC7_ALLOCATION evA = Vc7Node1FindAllocAnyLocked(Ext, evictedSlot);
                        if (evA != NULL && evictedSub < evA->ContigSliceCount && evA->ContigSlices != NULL) {
                            PVC7_CONTIG_SLICE evSl = &evA->ContigSlices[evictedSub];
                            if (ReadNoFence64(&evSl->QueuedDecodeSeq) == evictedSeq &&
                                evictedSeq > ReadNoFence64(&evSl->CompletedDecodeSeq)) {
                                (VOID)InterlockedExchange64(&evSl->CompletedDecodeSeq, evictedSeq);
                            }
                        }
                    }
                    KeReleaseSpinLock(&Ext->HevcAllocLock, evIrql);
                }
                if (oldHeapToFree != NULL) {
                    ExFreePoolWithTag(oldHeapToFree, VC7_POOL_TAG);
                }
                if (heapCopy != NULL) {
                    ExFreePoolWithTag(heapCopy, VC7_POOL_TAG);
                }
            }

            if (heapPkts) {
                ExFreePoolWithTag(pkts, VC7_POOL_TAG);
            }
            if (claimedScratch) {
                (VOID)InterlockedExchange(&ctx->ValidateScratchBusy, 0L);
            }
            if (!NT_SUCCESS(st)) {
                return STATUS_INVALID_USER_BUFFER;
            }
        } else if (claimedScratch) {
            (VOID)InterlockedExchange(&ctx->ValidateScratchBusy, 0L);
        }
    }

    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Vc7Node1SubmitVirtual(
    PVC7_DEVICE_EXTENSION Ext,
    CONST DXGKARG_SUBMITCOMMANDVIRTUAL *Submit
)
{
    PVC7_GPU_CONTEXT ctx;
    PVC7_DMA_PRIV priv = NULL;
    BOOLEAN isKernelBuf = FALSE;
    BOOLEAN atDpc;
    BOOLEAN inDxgkDpc;
    BOOLEAN needKickNow = FALSE;
    ULONGLONG rootPdPhys;
    ULONGLONG kernelEndVa = 0ULL;
    KIRQL oldIrql = PASSIVE_LEVEL;
    ULONG nextTail;
    PVC7_NODE1_JOB dstJob;

    if (Ext == NULL || Submit == NULL || Ext->Node1Ring == NULL ||
        Submit->NodeOrdinal != VC7_NODE_HEVC) {
        return STATUS_INVALID_PARAMETER;
    }

    atDpc      = (KeGetCurrentIrql() == DISPATCH_LEVEL);
    inDxgkDpc  = (atDpc && InterlockedCompareExchange(&Ext->InDxgkDpc, 0L, 0L) != 0L);
    ctx        = (PVC7_GPU_CONTEXT)Submit->hContext;
    rootPdPhys = Vc7Node1ResolveContextRootPd(Ext, ctx);

    if (Submit->pDmaBufferPrivateData != NULL &&
        Submit->DmaBufferPrivateDataSize >= sizeof(VC7_DMA_PRIV)) {
        ULONG privCount = Submit->DmaBufferPrivateDataSize / (ULONG)sizeof(VC7_DMA_PRIV);
        priv = &((PVC7_DMA_PRIV)Submit->pDmaBufferPrivateData)[privCount - 1UL];
        if (priv->Magic == VC7_DMA_PRIV_MAGIC && (priv->Flags & VC7_DMA_PRIV_FLAG_KERNEL) != 0UL) {
            isKernelBuf = TRUE;
            kernelEndVa = priv->LastEndCpuVa;
        }
    }

    if (atDpc) {
        KeAcquireSpinLockAtDpcLevel(&Ext->Node1Lock);
    } else {
        KeAcquireSpinLock(&Ext->Node1Lock, &oldIrql);
    }

    nextTail = (Ext->Node1Tail + 1UL) % VC7_NODE1_RING_SIZE;
    if (nextTail == Ext->Node1Head) {
        if (atDpc) {
            KeReleaseSpinLockFromDpcLevel(&Ext->Node1Lock);
        } else {
            KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
        }
        return STATUS_INVALID_PARAMETER;
    }

    dstJob                     = &Ext->Node1Ring[Ext->Node1Tail];
    dstJob->InUse              = TRUE;
    dstJob->IsFaulted          = FALSE;
    dstJob->IsAborted          = FALSE;
    dstJob->DeferredFetch      = FALSE;
    dstJob->DeferredIsKernel   = FALSE;
    dstJob->RetriedScratchGrow = FALSE;
    dstJob->Phase2Prepared     = FALSE;
    dstJob->FaultStatus        = STATUS_SUCCESS;
    dstJob->SubmissionFenceId  = Submit->SubmissionFenceId;
    dstJob->RootPdPhys         = rootPdPhys;
    dstJob->OwnerProcess       = (ctx != NULL)
                                     ? ((ctx->Process != NULL)
                                            ? ctx->Process
                                            : ((ctx->Device != NULL) ? ctx->Device->Process : NULL))
                                     : NULL;
    dstJob->OwnerProcessId     = (dstJob->OwnerProcess != NULL && dstJob->OwnerProcess->ProcessId != NULL)
                                     ? dstJob->OwnerProcess->ProcessId
                                     : (!atDpc ? PsGetCurrentProcessId() : NULL);
    dstJob->DeferredGpuVa      = 0ULL;
    dstJob->DeferredKernelEndVa = 0ULL;
    dstJob->DeferredSize       = 0UL;
    dstJob->PacketCount        = 0UL;
    dstJob->CurrentPacketIdx   = 0UL;
    dstJob->Stage              = Vc7Node1StageIdle;
    dstJob->OutAllocSlot       = 0UL;
    dstJob->OutSubslice        = 0UL;
    dstJob->DecodeSeq          = 0LL;

    if (Submit->DmaBufferSize == 0UL) {
        dstJob->Packets[0].Opcode    = Vc7CmdNop;
        dstJob->Packets[0].SizeBytes = sizeof(VC7_CMD_PACKET);
        dstJob->PacketCount          = 1UL;
    } else if (isKernelBuf) {
        BOOLEAN hitKernelCache = FALSE;
        ULONG kCount = Submit->DmaBufferSize / (ULONG)sizeof(VC7_CMD_PACKET);
        ULONG maxSteps = inDxgkDpc ? 8UL : VC7_KERNEL_PKT_CACHE_SLOTS;
        if (kCount > 0UL && kCount <= 8UL &&
            (kCount * (ULONG)sizeof(VC7_CMD_PACKET)) == Submit->DmaBufferSize &&
            kernelEndVa >= (ULONGLONG)Submit->DmaBufferSize) {
            BOOLEAN allMatched = TRUE;
            ULONGLONG curEnd   = kernelEndVa;
            ULONG curCursor    = (ULONG)InterlockedCompareExchange((volatile LONG *)&Ext->KernelPktCursor, 0L, 0L);

            for (ULONG rem = kCount; rem > 0UL; rem--) {
                BOOLEAN foundOne = FALSE;
                for (ULONG step = 1UL; step <= maxSteps; step++) {
                    ULONG s = (curCursor - step) & (VC7_KERNEL_PKT_CACHE_SLOTS - 1UL);
                    if (Ext->KernelPktCache[s].EndCpuVa == curEnd) {
                        __dmb(_ARM64_BARRIER_ISHLD);
                        dstJob->Packets[rem - 1UL] = Ext->KernelPktCache[s].Pkt;
                        foundOne                   = TRUE;
                        break;
                    }
                }
                if (!foundOne) {
                    allMatched = FALSE;
                    break;
                }
                curEnd -= (ULONGLONG)sizeof(VC7_CMD_PACKET);
            }
            if (allMatched) {
                dstJob->PacketCount = kCount;
                hitKernelCache      = TRUE;
            }
        }
        if (!hitKernelCache) {
            dstJob->DeferredFetch       = TRUE;
            dstJob->DeferredIsKernel    = TRUE;
            dstJob->DeferredKernelEndVa = kernelEndVa;
            dstJob->DeferredSize        = Submit->DmaBufferSize;
        }
    } else {
        BOOLEAN hitInline = FALSE;
        LONG curUnmapGen  = Vc7Node1ReadContextUnmapGen(Ext, ctx);
        if (ctx != NULL && InterlockedCompareExchange(&ctx->DigestBusy, 1L, 0L) == 0L) {
            if (Vc7Node1ReadContextUnmapGen(Ext, ctx) == curUnmapGen) {
                VC7_VALID_DIGEST_ENTRY *bestVe = NULL;
                for (ULONG s = 0UL; s < VC7_VALID_DIGEST_SLOTS; s++) {
                    VC7_VALID_DIGEST_ENTRY *ve = &ctx->ValidDigests[s];
                    if (ve->HasCachedPkts &&
                        ve->CachedPktCount > 0UL &&
                        ve->CachedPktCount <= VC7_CMD_MAX_PACKETS &&
                        (ve->CachedPktCount <= VC7_SUBMIT_INLINE_PKTS || ve->HeapPkts != NULL) &&
                        ve->MmuUnmapGen == curUnmapGen &&
                        ve->CommandsVa == Submit->DmaBufferVirtualAddress &&
                        ve->CommandLength == Submit->DmaBufferSize) {
                        if (bestVe == NULL || (LONG)(ve->Seq - bestVe->Seq) < 0L) {
                            bestVe = ve;
                        }
                    }
                }
                if (bestVe != NULL) {
                    ULONG cnt = bestVe->CachedPktCount;
                    const VC7_CMD_PACKET *srcPkts = (cnt <= VC7_SUBMIT_INLINE_PKTS)
                                                        ? bestVe->CachedPkts
                                                        : bestVe->HeapPkts;
                    RtlCopyMemory(dstJob->Packets, srcPkts, (SIZE_T)cnt * sizeof(VC7_CMD_PACKET));
                    bestVe->HasCachedPkts = FALSE;
                    if (Vc7Node1ReadContextUnmapGen(Ext, ctx) == curUnmapGen) {
                        dstJob->PacketCount = cnt;
                        hitInline           = TRUE;
                    }
                }
            }
            (VOID)InterlockedExchange(&ctx->DigestBusy, 0L);
        }
        if (!hitInline) {
            dstJob->DeferredFetch = TRUE;
            dstJob->DeferredGpuVa = Submit->DmaBufferVirtualAddress;
            dstJob->DeferredSize  = Submit->DmaBufferSize;
        }
    }

    Ext->Node1Tail               = nextTail;
    Ext->Node1LastSubmittedFence = Submit->SubmissionFenceId;
    needKickNow                  = ((!Ext->Node1JobRunning || (Ext->Node1P2Active && !Ext->Node1P1Active)) &&
                                    !Ext->Node1Notifying);

    if (atDpc) {
        KeReleaseSpinLockFromDpcLevel(&Ext->Node1Lock);
    } else {
        KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
    }

    if (needKickNow) {
        Vc7Node1RequestKick(Ext);
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Vc7Node1Preempt(
    PVC7_DEVICE_EXTENSION Ext,
    CONST DXGKARG_PREEMPTCOMMAND *Preempt
)
{
    KIRQL oldIrql;
    BOOLEAN needKick;

    if (Ext == NULL || Preempt == NULL || Preempt->NodeOrdinal != VC7_NODE_HEVC) {
        return STATUS_INVALID_PARAMETER;
    }

    (VOID)InterlockedExchange((volatile LONG *)&Ext->Node1LastPreemptFence, (LONG)Preempt->PreemptionFenceId);

    KeAcquireSpinLock(&Ext->Node1Lock, &oldIrql);
    if (InterlockedCompareExchange(&Ext->Node1EngineHung, 0L, 0L) != 0L) {
        /* Deliberately hung for Node 1 TDR test: withhold DMA_PREEMPTED so VidSch invokes ResetEngine(1) */
        KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
        return STATUS_SUCCESS;
    }

    Ext->Node1PendingPreemptFenceId = Preempt->PreemptionFenceId;
    Ext->Node1PreemptPending        = TRUE;
    needKick                        = (!Ext->Node1JobRunning && !Ext->Node1P1Active && !Ext->Node1P2Active && !Ext->Node1Notifying);
    KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);

    if (needKick) {
        Vc7Node1RequestKick(Ext);
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Vc7Node1ResetEngine(
    PVC7_DEVICE_EXTENSION Ext,
    PUINT OutLastAbortedFenceId
)
{
    KIRQL oldIrql;
    UINT abortedFence = 0U;
    ULONG actualHz = 0UL;

    if (Ext == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    /* 1. Independent Node 1 hardware reset (BRCM2716 + HEVC_INTC ONLY; <= 15 us fast MMIO path!)
     *    Node 0 (V3D 7.1.6) and HVS6 display scanout are 100% untouched, and avoiding slow
     *    VideoCore mailbox stalls unless BRCM2716 fails MMIO reset prevents VidSch lock hold spikes! */
    (VOID)InterlockedExchange(&Ext->Node1InReset, 1L);
    Vc7Node1DisableHwIrqs(Ext);
    (VOID)KeRemoveQueueDpc(&Ext->Node1Dpc);
    if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
        KeFlushQueuedDpcs();
    }
    for (ULONG spin = 0UL; spin < 2000UL && ReadAcquire(&Ext->Node1DpcActive) != 0L; spin++) {
        KeStallExecutionProcessor(1);
    }

    {
        BOOLEAN needMboxCycle = TRUE;
        if (Ext->Mmio[Vc7MmioHevcDec].Virt != NULL) {
            Vc7MmioWrite32(Ext, Vc7MmioHevcDec, HEVC_P1_CMD_LEN, 0UL);
            Vc7MmioWrite32(Ext, Vc7MmioHevcDec, HEVC_P1_BS_CTRL, HEVC_P1_BS_CTRL_RESET);
            KeStallExecutionProcessor(10);
            Ext->Node1LastP1Status = Vc7MmioRead32(Ext, Vc7MmioHevcDec, HEVC_P1_SEG_TRIGGER);
            if (!Ext->Node1P2Active &&
                (Ext->Node1LastP1Status & HEVC_P1_STATUS_IDLE_OK) != 0UL &&
                (Ext->Node1LastP1Status & HEVC_P1_STATUS_ERROR) == 0UL) {
                needMboxCycle = FALSE;
            }
        }
        if (needMboxCycle) {
            KeEnterCriticalRegion();
            (VOID)KeWaitForSingleObject(&Ext->MboxLockEvent, Executive, KernelMode, FALSE, NULL);
            (VOID)Vc7MboxSetClockState(RPI_CLK_ID_HEVC, FALSE);
            KeStallExecutionProcessor(50);
            (VOID)Vc7MboxSetClockState(RPI_CLK_ID_HEVC, TRUE);
            {
                ULONG restoreHz = (ReadAcquire(&Ext->HevcClkBoosted) != 0L && Ext->HevcMaxClockHz > 0UL)
                                      ? Ext->HevcMaxClockHz
                                      : ((Ext->HevcMinClockHz > 0UL) ? Ext->HevcMinClockHz : 500000000UL);
                (VOID)Vc7MboxSetClockRate(RPI_CLK_ID_HEVC, restoreHz, &actualHz);
                if (actualHz != 0UL) {
                    (VOID)InterlockedExchange((volatile LONG *)&Ext->HevcClockHz, (LONG)actualHz);
                }
            }
            (VOID)KeSetEvent(&Ext->MboxLockEvent, 0, FALSE);
            KeLeaveCriticalRegion();

            if (Ext->Mmio[Vc7MmioHevcDec].Virt != NULL) {
                Vc7MmioWrite32(Ext, Vc7MmioHevcDec, HEVC_P1_BS_CTRL, HEVC_P1_BS_CTRL_RESET);
                KeStallExecutionProcessor(10);
                Ext->Node1LastP1Status = Vc7MmioRead32(Ext, Vc7MmioHevcDec, HEVC_P1_SEG_TRIGGER);
            }
        }
    }
    if (Ext->HevcContextCount > 0L) {
        Vc7Node1EnableHwIrqs(Ext);
    }

    /* 2. Abort ONLY Node 1 hung job & flush active ring slots (without thrashing 416 KB of L2 cache) */
    KeAcquireSpinLock(&Ext->Node1Lock, &oldIrql);
    if ((Ext->Node1JobRunning || Ext->Node1P1Active || Ext->Node1P2Active || Ext->Node1Head != Ext->Node1Tail) && Ext->Node1Ring != NULL) {
        ULONG headSlot = (Ext->Node1JobRunning ? Ext->Node1ActiveSlot : Ext->Node1Head) % VC7_NODE1_RING_SIZE;
        abortedFence = Ext->Node1Ring[headSlot].InUse
                           ? Ext->Node1Ring[headSlot].SubmissionFenceId
                           : Ext->Node1LastCompletedFence;
        Ext->Node1Ring[headSlot].InUse     = FALSE;
        Ext->Node1Ring[headSlot].IsAborted = TRUE;
        Ext->Node1Ring[headSlot].Stage     = Vc7Node1StageIdle;
        if (Ext->Node1P1Active) {
            ULONG p1s = Ext->Node1P1RingSlot % VC7_NODE1_RING_SIZE;
            Ext->Node1Ring[p1s].InUse     = FALSE;
            Ext->Node1Ring[p1s].IsAborted = TRUE;
            Ext->Node1Ring[p1s].Stage     = Vc7Node1StageIdle;
        }
        for (ULONG s = Ext->Node1Head; s != Ext->Node1Tail; s = (s + 1UL) % VC7_NODE1_RING_SIZE) {
            Ext->Node1Ring[s].InUse     = FALSE;
            Ext->Node1Ring[s].IsAborted = TRUE;
            Ext->Node1Ring[s].Stage     = Vc7Node1StageIdle;
        }
    } else {
        abortedFence = Ext->Node1LastSubmittedFence;
    }
    Ext->Node1JobRunning              = FALSE;
    Ext->Node1Notifying               = FALSE;
    Ext->Node1P1Active                = FALSE;
    Ext->Node1P2Active                = FALSE;
    Ext->Node1P1RingSlot              = 0UL;
    Ext->Node1P2ScratchIdx            = 0UL;
    Ext->Node1NextScratchIdx          = 0UL;
    Ext->Node1P2OutSlot               = 0UL;
    Ext->Node1P2OutSubslice           = 0UL;
    Ext->Node1P2DecodeSeq             = 0LL;
    Ext->Node1PendingNotifyCompleted  = FALSE;
    Ext->Node1PendingCompletedFenceId = 0U;
    Ext->Node1PendingNotifyFaulted   = FALSE;
    Ext->Node1PendingFaultedFenceId  = 0U;
    Ext->Node1PendingNotifyPreempt   = FALSE;
    Ext->Node1PreemptPending         = FALSE;
    (VOID)InterlockedAnd(&Ext->PendingNotifyFlags, ~VC7_NOTIFY_PEND_NODE1);
    (VOID)InterlockedExchange(&Ext->Node1ActiveHw, VC7_NODE1_HW_NONE);
    (VOID)InterlockedExchange(&Ext->PendingHevcIrq, 0L);
    (VOID)InterlockedExchange(&Ext->DeferNode1Kick, 0L);
    (VOID)InterlockedExchange(&Ext->Node1EngineHung, 0L);
    (VOID)InterlockedExchange((volatile LONG *)&Ext->Node1LastPreemptFence, 0L);
    Ext->Node1Head               = 0UL;
    Ext->Node1Tail               = 0UL;
    Ext->Node1LastSubmittedFence = abortedFence;
    Ext->Node1LastCompletedFence = abortedFence;
    KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);

    /* Drain any queued per-slice decode sequence gates so Node 0 DetileBind never stalls across reset */
    KeAcquireSpinLock(&Ext->HevcAllocLock, &oldIrql);
    if (Ext->HevcAllocList.Flink != NULL) {
        for (PLIST_ENTRY le = Ext->HevcAllocList.Flink; le != &Ext->HevcAllocList; le = le->Flink) {
            PVC7_ALLOCATION a = CONTAINING_RECORD(le, VC7_ALLOCATION, HevcAllocLink);
            if (a->ContigSlices != NULL) {
                for (ULONG s = 0UL; s < a->ContigSliceCount; s++) {
                    a->ContigSlices[s].CompletedDecodeSeq = a->ContigSlices[s].QueuedDecodeSeq;
                }
            }
        }
    }
    KeReleaseSpinLock(&Ext->HevcAllocLock, oldIrql);
    if (InterlockedExchange(&Ext->Node0WaitHevc, 0L) != 0L &&
        Ext->Node0Ready && Ext->Started && !Ext->Removing) {
        Vc7Node0RequestKick(Ext);
    }

    (VOID)InterlockedExchange(&Ext->Node1InReset, 0L);
    if (Ext->Started && !Ext->Removing &&
        InterlockedCompareExchange(&Ext->PendingNotifyFlags, 0L, 0L) != 0L &&
        InterlockedCompareExchange(&Ext->DxgkDpcPending, 0L, 0L) == 0L &&
        InterlockedCompareExchange(&Ext->InDxgkDpc, 0L, 0L) == 0L) {
        (VOID)KeInsertQueueDpc(&Ext->DxgkNotifyDpc, NULL, NULL);
    }

    (VOID)InterlockedIncrement(&Ext->Node1TdrResetCount);

    if (OutLastAbortedFenceId != NULL) {
        *OutLastAbortedFenceId = abortedFence;
    }
    return STATUS_SUCCESS;
}

/* =========================================================================
 * Node 1 Initialize & Shutdown (0 B Boot Carveout; 100% Clean PnP Teardown)
 * ========================================================================= */

_Use_decl_annotations_
NTSTATUS
Vc7Node1Initialize(
    PVC7_DEVICE_EXTENSION Ext
)
{
    ULONG minHz = 0UL, maxHz = 0UL, curHz = 0UL;

    if (Ext == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (Ext->Mmio[Vc7MmioHevcDec].Virt == NULL || Ext->Mmio[Vc7MmioHevcIntc].Virt == NULL) {
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    KeInitializeSpinLock(&Ext->Node1Lock);
    KeInitializeSpinLock(&Ext->HevcAllocLock);
    KeInitializeSpinLock(&Ext->HevcStandbyLock);
    KeInitializeMutex(&Ext->HevcResourceMutex, 0);
    InitializeListHead(&Ext->HevcAllocList);
    Ext->HevcStandbyBytes       = 0;
    Ext->HevcStandbyEvictCursor = 0UL;
    RtlZeroMemory(Ext->HevcStandby, sizeof(Ext->HevcStandby));
    (VOID)InterlockedExchange(&Ext->HevcStandbyEnabled, 1L);

    Ext->Node1Ring = (PVC7_NODE1_JOB)ExAllocatePool2(
        POOL_FLAG_NON_PAGED,
        sizeof(VC7_NODE1_JOB) * VC7_NODE1_RING_SIZE,
        VC7_POOL_TAG
    );
    if (Ext->Node1Ring == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    Ext->HevcClkIdleTimer = ExAllocateTimer(Vc7HevcClkIdleTimerCallback, Ext, 0);
    if (Ext->HevcClkIdleTimer == NULL) {
        ExFreePoolWithTag(Ext->Node1Ring, VC7_POOL_TAG);
        Ext->Node1Ring = NULL;
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    Ext->HevcWorkItem = IoAllocateWorkItem(Vc7GetWorkItemDeviceObject(Ext->PhysicalDeviceObject));
    if (Ext->HevcWorkItem == NULL) {
        (VOID)ExDeleteTimer(Ext->HevcClkIdleTimer, TRUE, TRUE, NULL);
        Ext->HevcClkIdleTimer = NULL;
        ExFreePoolWithTag(Ext->Node1Ring, VC7_POOL_TAG);
        Ext->Node1Ring = NULL;
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    KeInitializeDpc(&Ext->Node1Dpc, Vc7Node1DpcRoutine, Ext);
    KeSetImportanceDpc(&Ext->Node1Dpc, HighImportance);
    if (KeQueryActiveProcessorCountEx(ALL_PROCESSOR_GROUPS) >= 4UL) {
        PROCESSOR_NUMBER procNum = { 0 };
        procNum.Group  = 0;
        procNum.Number = 2; /* Isolate Node 1 DPC onto CPU 2 (Node 0 = CPU 1, DxgkNotify = CPU 3) */
        (VOID)KeSetTargetProcessorDpcEx(&Ext->Node1Dpc, &procNum);
    }

    /* Query RPI_CLK_ID_HEVC bounds & leave clock at min/idle (0 B boot carveout!) */
    KeEnterCriticalRegion();
    (VOID)KeWaitForSingleObject(&Ext->MboxLockEvent, Executive, KernelMode, FALSE, NULL);
    (VOID)Vc7MboxQueryClockRate(RPI_CLK_ID_HEVC, RPI_FIRMWARE_TAG_GET_MIN_CLOCK_RATE, &minHz);
    (VOID)Vc7MboxQueryClockRate(RPI_CLK_ID_HEVC, RPI_FIRMWARE_TAG_GET_MAX_CLOCK_RATE, &maxHz);
    (VOID)Vc7MboxQueryClockRate(RPI_CLK_ID_HEVC, RPI_FIRMWARE_TAG_GET_CLOCK_RATE, &curHz);
    if (curHz == 0UL) {
        (VOID)Vc7MboxQueryClockRate(RPI_CLK_ID_HEVC, RPI_FIRMWARE_TAG_GET_CLOCK_MEASURED, &curHz);
    }
    if (minHz == 0UL) {
        minHz = (curHz != 0UL) ? curHz : 250000000UL;
    }
    if (maxHz < minHz) {
        maxHz = (curHz >= minHz) ? curHz : 500000000UL;
    }
    (VOID)Vc7MboxSetClockState(RPI_CLK_ID_HEVC, TRUE);
    (VOID)Vc7MboxSetClockRate(RPI_CLK_ID_HEVC, minHz, &curHz);
    (VOID)KeSetEvent(&Ext->MboxLockEvent, 0, FALSE);
    KeLeaveCriticalRegion();

    Ext->HevcMinClockHz = minHz;
    Ext->HevcMaxClockHz = maxHz;
    Ext->HevcClockHz    = (curHz != 0UL) ? curHz : minHz;

    /* Leave HEVC_INTC masked until first Node 1 context opens (zero spurious IRQs at boot) */
    Vc7Node1DisableHwIrqs(Ext);

    Ext->Node1Head                   = 0UL;
    Ext->Node1Tail                   = 0UL;
    Ext->Node1JobRunning             = FALSE;
    Ext->Node1Notifying              = FALSE;
    Ext->Node1P1Active               = FALSE;
    Ext->Node1P2Active               = FALSE;
    Ext->Node1P1RingSlot             = 0UL;
    Ext->Node1P2ScratchIdx           = 0UL;
    Ext->Node1NextScratchIdx         = 0UL;
    Ext->Node1PendingNotifyCompleted = FALSE;
    Ext->Node1PendingNotifyFaulted   = FALSE;
    Ext->Node1PendingNotifyPreempt   = FALSE;
    Ext->Node1PreemptPending         = FALSE;
    Ext->Node1ActiveHw               = VC7_NODE1_HW_NONE;
    Ext->PendingHevcIrq              = 0L;
    Ext->DeferNode1Kick              = 0L;
    Ext->Node1EngineHung             = 0L;
    Ext->Node1DpcActive              = 0L;
    Ext->Node1InReset                = 0L;
    Ext->HevcContextCount            = 0L;
    Ext->HevcActiveSlices            = 0L;
    Ext->HevcAllocatedBytes          = 0LL;
    Ext->HevcClkDesiredBoost         = 0L;
    Ext->HevcClkBoosted              = 0L;
    Ext->HevcClkTimerArmed           = 0L;
    Ext->HevcWorkFlags               = 0L;
    Vc7WorkRundownArm(
        &Ext->HevcWorkActive,
        &Ext->HevcWorkBiasHeld,
        &Ext->HevcWorkQueued,
        &Ext->HevcWorkIdleEvent
    );
    Ext->HevcClkReady                = 1L;
    Ext->Node1Ready                  = TRUE;
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
VOID
Vc7Node1Shutdown(
    PVC7_DEVICE_EXTENSION Ext
)
{
    if (Ext == NULL) {
        return;
    }

    Ext->Node1Ready = FALSE;
    (VOID)InterlockedExchange(&Ext->HevcStandbyEnabled, 0L);
    (VOID)InterlockedExchange(&Ext->HevcClkReady, 0L);
    (VOID)InterlockedExchange(&Ext->HevcClkDesiredBoost, 0L);
    (VOID)InterlockedExchange(&Ext->Node1ActiveHw, VC7_NODE1_HW_NONE);
    (VOID)InterlockedExchange(&Ext->PendingHevcIrq, 0L);
    (VOID)InterlockedAnd(&Ext->PendingNotifyFlags, ~VC7_NOTIFY_PEND_NODE1);

    Vc7Node1DisableHwIrqs(Ext);

    if (Ext->HevcClkIdleTimer != NULL) {
        (VOID)ExCancelTimer(Ext->HevcClkIdleTimer, NULL);
        (VOID)InterlockedExchange(&Ext->HevcClkTimerArmed, 0L);
    }

    (VOID)KeRemoveQueueDpc(&Ext->Node1Dpc);
    KeFlushQueuedDpcs();
    Vc7WorkRundownDrain(&Ext->HevcWorkActive, &Ext->HevcWorkBiasHeld, &Ext->HevcWorkIdleEvent);

    if (Ext->HevcClkIdleTimer != NULL) {
        (VOID)ExDeleteTimer(Ext->HevcClkIdleTimer, TRUE, TRUE, NULL);
        Ext->HevcClkIdleTimer = NULL;
    }
    if (Ext->HevcWorkItem != NULL) {
        IoFreeWorkItem(Ext->HevcWorkItem);
        Ext->HevcWorkItem = NULL;
    }

    Vc7Node1FreeScratchResourcesLocked(Ext);

    /* Drain any residual ContigSlices still linked on Ext->HevcAllocList before
     * StopDevice completes (and before a subsequent StartDevice re-initializes
     * Ext->HevcAllocList), detaching ContigSlices under HevcAllocLock so the
     * owning VC7_ALLOCATION is never dereferenced after releasing the spinlock. */
    for (;;) {
        PVC7_CONTIG_SLICE orphanSlices = NULL;
        ULONG orphanCount = 0UL;
        BOOLEAN poppedAny = FALSE;
        KIRQL oldIrql;

        KeAcquireSpinLock(&Ext->HevcAllocLock, &oldIrql);
        if (!IsListEmpty(&Ext->HevcAllocList)) {
            PLIST_ENTRY entry      = RemoveHeadList(&Ext->HevcAllocList);
            PVC7_ALLOCATION orphan = CONTAINING_RECORD(entry, VC7_ALLOCATION, HevcAllocLink);
            InitializeListHead(&orphan->HevcAllocLink);
            orphan->HevcLinkActive   = FALSE;
            orphanSlices             = orphan->ContigSlices;
            orphanCount              = orphan->ContigSliceCount;
            orphan->ContigSlices     = NULL;
            orphan->ContigSliceCount = 0UL;
            orphan->HasContigSlices  = FALSE;
            poppedAny                = TRUE;
        }
        KeReleaseSpinLock(&Ext->HevcAllocLock, oldIrql);

        if (!poppedAny) {
            break;
        }
        if (orphanSlices != NULL) {
            ULONG freedSlices = 0UL;
            ULONGLONG freedBytes = 0ULL;
            for (ULONG s = 0UL; s < orphanCount; s++) {
                if (orphanSlices[s].Allocated) {
                    freedSlices++;
                    freedBytes += (ULONGLONG)orphanSlices[s].TotalBytes;
                    if (orphanSlices[s].ColMvVirt != NULL) {
                        Vc7FreeContiguous38BitRaw(orphanSlices[s].ColMvVirt, orphanSlices[s].ColMvAllocBytes, MmWriteCombined);
                        orphanSlices[s].ColMvVirt = NULL;
                    }
                    if (orphanSlices[s].ChromaVirt != NULL) {
                        Vc7FreeContiguous38BitRaw(orphanSlices[s].ChromaVirt, orphanSlices[s].ChromaAllocBytes, MmWriteCombined);
                        orphanSlices[s].ChromaVirt = NULL;
                    }
                    if (orphanSlices[s].Virt != NULL) {
                        Vc7FreeContiguous38BitRaw(orphanSlices[s].Virt, orphanSlices[s].LumaAllocBytes, MmWriteCombined);
                        orphanSlices[s].Virt = NULL;
                    }
                    orphanSlices[s].Allocated = FALSE;
                }
            }
            ExFreePoolWithTag(orphanSlices, VC7_POOL_TAG);
            if (freedSlices > 0UL) {
                (VOID)InterlockedAdd(&Ext->HevcActiveSlices, -(LONG)freedSlices);
            }
            if (freedBytes > 0ULL) {
                (VOID)InterlockedAdd64(&Ext->HevcAllocatedBytes, -(LONGLONG)freedBytes);
            }
        }
    }

    Vc7DrainContigStandby(Ext);

    if (Ext->Node1Ring != NULL) {
        ExFreePoolWithTag(Ext->Node1Ring, VC7_POOL_TAG);
        Ext->Node1Ring = NULL;
    }

    /* Gate RPI_CLK_ID_HEVC off cleanly on StopDevice */
    if (Ext->MmioMappedCount > 0UL) {
        KeEnterCriticalRegion();
        (VOID)KeWaitForSingleObject(&Ext->MboxLockEvent, Executive, KernelMode, FALSE, NULL);
        (VOID)Vc7MboxSetClockState(RPI_CLK_ID_HEVC, FALSE);
        (VOID)KeSetEvent(&Ext->MboxLockEvent, 0, FALSE);
        KeLeaveCriticalRegion();
    }
}

/* =========================================================================
 * Node 1 Escape Diagnostic & Process-Scoped Slice Readback Helper
 * ========================================================================= */

_Use_decl_annotations_
NTSTATUS
Vc7Node1EscapeDiag(
    PVC7_DEVICE_EXTENSION Ext,
    PVC7_NODE1_ESCAPE_PACKET Pkt
)
{
    if (Ext == NULL || Pkt == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    Pkt->Node1Ready          = Ext->Node1Ready ? 1UL : 0UL;
    Pkt->HevcClockHz         = (ULONG)ReadAcquire((volatile LONG *)&Ext->HevcClockHz);
    Pkt->HevcMinClockHz      = Ext->HevcMinClockHz;
    Pkt->HevcMaxClockHz      = Ext->HevcMaxClockHz;
    Pkt->HevcClkBoosted      = (ULONG)ReadAcquire(&Ext->HevcClkBoosted);
    Pkt->HevcContextCount    = (ULONG)ReadAcquire(&Ext->HevcContextCount);
    Pkt->HevcActiveSlices    = (ULONG)ReadAcquire(&Ext->HevcActiveSlices);
    Pkt->Node1SubmittedFence = Ext->Node1LastSubmittedFence;
    Pkt->Node1CompletedFence = Ext->Node1LastCompletedFence;
    Pkt->Node1LastCtbCount   = Ext->Node1LastCtbCount;
    Pkt->Node1LastP1Status   = Ext->Node1LastP1Status;
    Pkt->HevcIntcReg         = (Ext->Mmio[Vc7MmioHevcIntc].Virt != NULL)
                                   ? Vc7MmioRead32(Ext, Vc7MmioHevcIntc, HEVC_INTC_ICTRL)
                                   : 0UL;
    Pkt->HevcP1StatusReg     = (Ext->Mmio[Vc7MmioHevcDec].Virt != NULL)
                                   ? Vc7MmioRead32(Ext, Vc7MmioHevcDec, HEVC_P1_SEG_TRIGGER)
                                   : 0UL;
    Pkt->Node1TdrResetCount  = (ULONG)ReadAcquire(&Ext->Node1TdrResetCount);
    Pkt->Node0TdrResetCount  = (ULONG)ReadAcquire(&Ext->Node0TdrResetCount);
    Pkt->HevcAllocatedBytes  = (ULONGLONG)ReadNoFence64(&Ext->HevcAllocatedBytes);
    Pkt->HevcScratchBytes    = (ULONGLONG)(Ext->HevcPuBytes + Ext->HevcCoeffBytes);
    Pkt->HevcBitstreamBytes  = (ULONGLONG)Ext->HevcBsBytes;
    Pkt->Node1FramesDecoded  = (ULONGLONG)ReadNoFence64(&Ext->Node1FramesDecoded);
    Pkt->Node1Phase1Errors   = (ULONGLONG)ReadNoFence64(&Ext->Node1Phase1Errors);
    Pkt->Node1ScratchGrows   = (ULONGLONG)ReadNoFence64(&Ext->Node1ScratchGrows);
    Pkt->MmuFaultCount       = (ULONGLONG)ReadNoFence64(&Ext->MmuFaultCount);

    if (Pkt->SubOp == Vc7Node1EscQueryTelemetry) {
        return STATUS_SUCCESS;
    }

    if (Pkt->SubOp == Vc7Node1EscQueryAllocInfo || Pkt->SubOp == Vc7Node1EscReadSlice) {
        /* NOTE: dxgkrnl passes pEscape->pPrivateDriverData (Pkt) in PAGED POOL!
         * Never read or write Pkt while holding HevcAllocLock at DISPATCH_LEVEL
         * (Driver Verifier Force IRQL Checking immediately bugchecks 0xD1!). */
        ULONG subOp     = Pkt->SubOp;
        ULONG allocSlot = Pkt->AllocSlot;
        ULONG subslice  = Pkt->Subslice;
        ULONG byteOff   = Pkt->ByteOffset;
        ULONG reqLen    = Pkt->ByteCount;
        HANDLE curPid   = PsGetCurrentProcessId();
        PUCHAR tmpBuf   = NULL;
        ULONGLONG snapPhys = 0ULL;
        ULONG snapTotal = 0UL, snapLuma = 0UL, snapChromaOff = 0UL;
        ULONG snapChroma = 0UL, snapColMvOff = 0UL, snapColMv = 0UL, snapColH = 0UL;
        ULONG bytesRead = 0UL;
        KIRQL oldIrql;
        PVC7_ALLOCATION alloc;
        NTSTATUS st = STATUS_NOT_FOUND;

        if (subOp == Vc7Node1EscReadSlice) {
            if (reqLen > VC7_NODE1_ESC_READ_MAX_BYTES) {
                reqLen = VC7_NODE1_ESC_READ_MAX_BYTES;
            }
            if (reqLen > 0UL) {
                tmpBuf = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, reqLen, VC7_POOL_TAG);
                if (tmpBuf == NULL) {
                    return STATUS_INSUFFICIENT_RESOURCES;
                }
            }
        }

        KeAcquireSpinLock(&Ext->HevcAllocLock, &oldIrql);
        alloc = Vc7Node1FindAllocLocked(Ext, allocSlot, NULL, curPid);
        if (alloc != NULL && subslice < alloc->ContigSliceCount && alloc->ContigSlices != NULL) {
            const VC7_CONTIG_SLICE *sl = &alloc->ContigSlices[subslice];
            snapPhys      = (ULONGLONG)sl->Phys.QuadPart;
            snapTotal     = (ULONG)sl->TotalBytes;
            snapLuma      = sl->LumaBytes;
            snapChromaOff = sl->ChromaOffset;
            snapChroma    = sl->ChromaBytes;
            snapColMvOff  = sl->ColMvOffset;
            snapColMv     = sl->ColMvBytes;
            snapColH      = sl->LumaColHeight;
            if (subOp == Vc7Node1EscReadSlice) {
                if ((ULONGLONG)byteOff <= (ULONGLONG)sl->TotalBytes &&
                    (ULONGLONG)reqLen <= ((ULONGLONG)sl->TotalBytes - (ULONGLONG)byteOff) &&
                    sl->Virt != NULL) {
                    __dsb(_ARM64_BARRIER_SY);
                    if (reqLen > 0UL && tmpBuf != NULL) {
                        PUCHAR dstBytes = (PUCHAR)tmpBuf;
                        for (ULONG pos = 0UL; pos < reqLen; pos++) {
                            ULONG curOff = byteOff + pos;
                            if (curOff < sl->ChromaOffset) {
                                dstBytes[pos] = ((const UCHAR *)sl->Virt)[curOff];
                            } else if (curOff < sl->ColMvOffset && sl->ChromaVirt != NULL) {
                                dstBytes[pos] = ((const UCHAR *)sl->ChromaVirt)[curOff - sl->ChromaOffset];
                            } else if (sl->ColMvVirt != NULL) {
                                dstBytes[pos] = ((const UCHAR *)sl->ColMvVirt)[curOff - sl->ColMvOffset];
                            } else {
                                dstBytes[pos] = 0U;
                            }
                        }
                    }
                    bytesRead = reqLen;
                    st        = STATUS_SUCCESS;
                } else {
                    st = STATUS_INVALID_PARAMETER;
                }
            } else {
                st = STATUS_SUCCESS;
            }
        }
        KeReleaseSpinLock(&Ext->HevcAllocLock, oldIrql);

        if (st == STATUS_SUCCESS || st == STATUS_INVALID_PARAMETER) {
            Pkt->SlicePhysAddr     = snapPhys;
            Pkt->SliceTotalBytes   = snapTotal;
            Pkt->SliceLumaBytes    = snapLuma;
            Pkt->SliceChromaOffset = snapChromaOff;
            Pkt->SliceChromaBytes  = snapChroma;
            Pkt->SliceColMvOffset  = snapColMvOff;
            Pkt->SliceColMvBytes   = snapColMv;
            Pkt->SliceColHeight    = snapColH;
            Pkt->SliceBytesRead    = bytesRead;
            if (subOp == Vc7Node1EscReadSlice && NT_SUCCESS(st) && bytesRead > 0UL && tmpBuf != NULL) {
                RtlCopyMemory(Pkt->Data, tmpBuf, bytesRead);
            }
        }
        if (tmpBuf != NULL) {
            ExFreePoolWithTag(tmpBuf, VC7_POOL_TAG);
        }
        return st;
    }

    return STATUS_NOT_SUPPORTED;
}
