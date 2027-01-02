/*
 * RasPutWin - BCM2712 / VideoCore VII WDDM Display Miniport Entry (dxgk_entry_m1.c)
 *
 * Permanent KMDOD front-end for Milestone 1 spanning:
 *   - Pre-StartDevice level-IRQ storm mitigation in AddDevice
 *   - Unified ACPI\BRCM2720 33-MMIO / 8-IRQ mapping & clean teardown
 *   - UEFI GOP takeover & dual-layer BSOD safety (StopDeviceAndReleasePostDisplayOwnership
 *     + lock-free HIGH_LEVEL SystemDisplayEnable / SystemDisplayWrite)
 *   - Interrupts / DPC / HPD workitem / DPMS / DDC EDID reporting
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 */

#include "vc7km.h"

static DXGKDDI_QUERYADAPTERINFO                              Vc7QueryAdapterInfoM1;
static DXGKDDI_PRESENTDISPLAYONLY                            Vc7PresentDisplayOnly;

static VOID
Vc7MaskStaleDisplayIrqsBeforeConnect(
    VOID
)
{
    PHYSICAL_ADDRESS phys;
    PVOID va;

    /* 1. DISP L2 INTC (mask all & clear pending bits before dxgkrnl connects SPI 129) */
    phys.QuadPart = (LONGLONG)VC7_PHYS_DISP_INTC;
    va = MmMapIoSpaceEx(phys, VC7_LEN_DISP_INTC, PAGE_READWRITE | PAGE_NOCACHE);
    if (va != NULL) {
        WRITE_REGISTER_ULONG((volatile ULONG *)((PUCHAR)va + L2_2711_CPU_MASK_SET), 0xFFFFFFFFUL);
        WRITE_REGISTER_ULONG((volatile ULONG *)((PUCHAR)va + L2_2711_CPU_CLEAR), 0xFFFFFFFFUL);
        MmUnmapIoSpace(va, VC7_LEN_DISP_INTC);
    }

    /* 2. PV0 & PV1 (disable VFP/VSync IRQ & ack stale pending status) */
    phys.QuadPart = (LONGLONG)VC7_PHYS_PV0;
    va = MmMapIoSpaceEx(phys, VC7_LEN_PV, PAGE_READWRITE | PAGE_NOCACHE);
    if (va != NULL) {
        WRITE_REGISTER_ULONG((volatile ULONG *)((PUCHAR)va + PV_INTEN), 0);
        WRITE_REGISTER_ULONG((volatile ULONG *)((PUCHAR)va + PV_INTSTAT), 0xFFFFFFFFUL);
        MmUnmapIoSpace(va, VC7_LEN_PV);
    }

    phys.QuadPart = (LONGLONG)VC7_PHYS_PV1;
    va = MmMapIoSpaceEx(phys, VC7_LEN_PV, PAGE_READWRITE | PAGE_NOCACHE);
    if (va != NULL) {
        WRITE_REGISTER_ULONG((volatile ULONG *)((PUCHAR)va + PV_INTEN), 0);
        WRITE_REGISTER_ULONG((volatile ULONG *)((PUCHAR)va + PV_INTSTAT), 0xFFFFFFFFUL);
        MmUnmapIoSpace(va, VC7_LEN_PV);
    }

    /* 3. AON INTC (HDMI HPD/CEC L2) */
    phys.QuadPart = (LONGLONG)VC7_PHYS_AON_INTC;
    va = MmMapIoSpaceEx(phys, VC7_LEN_AON_INTC, PAGE_READWRITE | PAGE_NOCACHE);
    if (va != NULL) {
        WRITE_REGISTER_ULONG((volatile ULONG *)((PUCHAR)va + L2_2711_CPU_MASK_SET), 0xFFFFFFFFUL);
        WRITE_REGISTER_ULONG((volatile ULONG *)((PUCHAR)va + L2_2711_CPU_CLEAR), 0xFFFFFFFFUL);
        MmUnmapIoSpace(va, VC7_LEN_AON_INTC);
    }

    /* 4. BSC INTC (DDC I2C L2, bcm7271-l2-intc layout) */
    phys.QuadPart = (LONGLONG)VC7_PHYS_BSC_INTC;
    va = MmMapIoSpaceEx(phys, VC7_LEN_BSC_INTC, PAGE_READWRITE | PAGE_NOCACHE);
    if (va != NULL) {
        WRITE_REGISTER_ULONG((volatile ULONG *)((PUCHAR)va + L2_7271_CPU_MASK_SET), 0xFFFFFFFFUL);
        MmUnmapIoSpace(va, VC7_LEN_BSC_INTC);
    }

    /* 5. HEVC L2 INTC (GIC 130) */
    phys.QuadPart = (LONGLONG)VC7_PHYS_HEVC_INTC;
    va = MmMapIoSpaceEx(phys, VC7_LEN_HEVC_INTC, PAGE_READWRITE | PAGE_NOCACHE);
    if (va != NULL) {
        WRITE_REGISTER_ULONG((volatile ULONG *)va, 0);
        MmUnmapIoSpace(va, VC7_LEN_HEVC_INTC);
    }
}

static VOID
Vc7SafeCopyFb(
    _Out_writes_bytes_(Bytes) PVOID Dst,
    _In_reads_bytes_(Bytes) CONST VOID *Src,
    _In_ SIZE_T Bytes,
    _In_ BOOLEAN WordAlignedMmio
)
{
    if (!WordAlignedMmio || ((Bytes & 3ULL) != 0) ||
        (((ULONG_PTR)Dst & 3ULL) != 0) || (((ULONG_PTR)Src & 3ULL) != 0)) {
        RtlCopyMemory(Dst, Src, Bytes);
        return;
    }

    {
        SIZE_T words = Bytes / sizeof(ULONG);
        volatile ULONG *d = (volatile ULONG *)Dst;
        const volatile ULONG *s = (const volatile ULONG *)Src;
        for (SIZE_T i = 0; i < words; i++) {
            WRITE_REGISTER_NOFENCE_ULONG(&d[i], READ_REGISTER_NOFENCE_ULONG((volatile ULONG *)&s[i]));
        }
        __dsb(_ARM64_BARRIER_SY);
    }
}

static VOID
Vc7UnmapAllMmio(
    _Inout_ PVC7_DEVICE_EXTENSION Ext
)
{
    for (ULONG i = 0; i < Vc7MmioCount; i++) {
        if (Ext->Mmio[i].Virt != NULL) {
            if (Ext->DxgkInterface.DxgkCbUnmapMemory != NULL) {
                (VOID)Ext->DxgkInterface.DxgkCbUnmapMemory(
                    Ext->DxgkInterface.DeviceHandle,
                    Ext->Mmio[i].Virt
                );
            } else {
                MmUnmapIoSpace(Ext->Mmio[i].Virt, Ext->Mmio[i].Length);
            }
            Ext->Mmio[i].Virt   = NULL;
            Ext->Mmio[i].Length = 0;
        }
    }
    Ext->MmioMappedCount = 0;
}

_Use_decl_annotations_
PVOID
Vc7AllocContiguous40Bit(
    SIZE_T Bytes,
    MEMORY_CACHING_TYPE CacheType,
    PPHYSICAL_ADDRESS OutPhys
)
{
    PHYSICAL_ADDRESS low4G;
    PHYSICAL_ADDRESS low0 = { 0 };
    PHYSICAL_ADDRESS high40;
    PHYSICAL_ADDRESS boundary = { 0 };
    PVOID ptr;

    low4G.QuadPart  = 0x100000000ULL; /* Prefer >= 4 GB so < 4 GB RAM stays free for _CCA=0 RP1 USBXHCI/SDHCI */
    high40.QuadPart = 0xFFFFFFFFFFULL; /* 40-bit AXI space supported natively by HVS6 & V3D 7.1.6 MMU */

    ptr = MmAllocateContiguousMemorySpecifyCache(Bytes, low4G, high40, boundary, CacheType);
    if (ptr == NULL) {
        ptr = MmAllocateContiguousMemorySpecifyCache(Bytes, low0, high40, boundary, CacheType);
    }

    if (ptr != NULL) {
        *OutPhys = MmGetPhysicalAddress(ptr);
        if (CacheType == MmNonCached && ((Bytes & 3ULL) == 0)) {
            SIZE_T words = Bytes / sizeof(ULONG);
            volatile ULONG *p = (volatile ULONG *)ptr;
            for (SIZE_T i = 0; i < words; i++) {
                p[i] = 0UL;
            }
        } else {
            RtlZeroMemory(ptr, Bytes);
        }
        __dsb(_ARM64_BARRIER_SY);
    } else {
        OutPhys->QuadPart = 0;
    }
    return ptr;
}

static VOID
Vc7FreeSourceScanoutBuffers(
    _Inout_ PVC7_DEVICE_EXTENSION Ext
)
{
    if (Ext->BlankPlaneVirt != NULL) {
        MmFreeContiguousMemorySpecifyCache(
            Ext->BlankPlaneVirt,
            1920ULL * 1080ULL * 4ULL,
            MmWriteCombined
        );
        Ext->BlankPlaneVirt          = NULL;
        Ext->BlankPlanePhys.QuadPart = 0;
    }
    for (ULONG s = 0; s < VC7_MAX_DISPLAY_TARGETS; s++) {
        if (Ext->Sources[s].ScanoutVirt != NULL) {
            MmFreeContiguousMemorySpecifyCache(
                Ext->Sources[s].ScanoutVirt,
                Ext->Sources[s].ScanoutAllocBytes,
                MmWriteCombined
            );
            Ext->Sources[s].ScanoutVirt          = NULL;
            Ext->Sources[s].ScanoutPhys.QuadPart = 0;
            Ext->Sources[s].ScanoutAllocBytes    = 0;
        }
        for (ULONG c = 0; c < 2; c++) {
            if (Ext->Sources[s].CursorVirt[c] != NULL) {
                MmFreeContiguousMemorySpecifyCache(
                    Ext->Sources[s].CursorVirt[c],
                    VC7_CURSOR_BUF_BYTES,
                    MmWriteCombined
                );
                Ext->Sources[s].CursorVirt[c]          = NULL;
                Ext->Sources[s].CursorPhys[c].QuadPart = 0;
            }
        }
        if (Ext->Sources[s].CursorRawPixels != NULL) {
            ExFreePoolWithTag(Ext->Sources[s].CursorRawPixels, VC7_POOL_TAG);
            Ext->Sources[s].CursorRawPixels = NULL;
        }
    }
}

static VOID
Vc7AtomicMaxLong(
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

static IO_WORKITEM_ROUTINE Vc7HpdWorkItemRoutine;
static KDEFERRED_ROUTINE Vc7HpdDpcRoutine;
static KDEFERRED_ROUTINE Vc7HvsFlipDpcRoutine;
static EXT_CALLBACK Vc7SynthVsyncTimerCallback;
static KSYNCHRONIZE_ROUTINE Vc7DisplayOnlySynthVsyncSyncCallback;

typedef struct _VC7_DISPLAYONLY_VSYNC_SYNC_CTX {
    PVC7_DEVICE_EXTENSION Ext;
    ULONG                 TargetId;
} VC7_DISPLAYONLY_VSYNC_SYNC_CTX;

_Use_decl_annotations_
static BOOLEAN
Vc7DisplayOnlySynthVsyncSyncCallback(
    PVOID Context
)
{
    VC7_DISPLAYONLY_VSYNC_SYNC_CTX *ctx = (VC7_DISPLAYONLY_VSYNC_SYNC_CTX *)Context;
    DXGKARGCB_NOTIFY_INTERRUPT_DATA notify;

    if (ctx == NULL || ctx->Ext == NULL || !ctx->Ext->Started || ctx->Ext->Removing ||
        ctx->TargetId >= VC7_MAX_DISPLAY_TARGETS ||
        !ctx->Ext->OsVsyncInterruptEnabled || !ctx->Ext->DesiredPvVsync[ctx->TargetId]) {
        return FALSE;
    }

    RtlZeroMemory(&notify, sizeof(notify));
    notify.InterruptType                  = DXGK_INTERRUPT_DISPLAYONLY_VSYNC;
    notify.DisplayOnlyVsync.VidPnTargetId = ctx->TargetId;
    (VOID)InterlockedExchange(&ctx->Ext->DxgkDpcPending, 1L);
    ctx->Ext->DxgkInterface.DxgkCbNotifyInterrupt(ctx->Ext->DxgkDeviceHandle, &notify);
    ctx->Ext->DxgkInterface.DxgkCbQueueDpc(ctx->Ext->DxgkDeviceHandle);
    return TRUE;
}

_Use_decl_annotations_
VOID
Vc7RecomputeDesiredVsync(
    PVC7_DEVICE_EXTENSION Ext
)
{
    ULONG attachedAny;

    if (Ext == NULL) {
        return;
    }
    if (!Ext->Started || Ext->Removing) {
        Ext->DesiredPvVsync[0]       = FALSE;
        Ext->DesiredPvVsync[1]       = FALSE;
        Ext->OsVsyncInterruptEnabled = FALSE;
        return;
    }

    attachedAny = Ext->Sources[0].AttachedTargetMask | Ext->Sources[1].AttachedTargetMask;
    for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
        BOOLEAN want = FALSE;
        LONG vsBit = (t == 0UL) ? VC7_NOTIFY_PEND_VSYNC0 : VC7_NOTIFY_PEND_VSYNC1;
        for (ULONG s = 0; s < VC7_MAX_DISPLAY_TARGETS; s++) {
            if ((Ext->Sources[s].AttachedTargetMask & (1UL << t)) != 0UL &&
                Ext->OsVsyncSourceEnabled[s]) {
                want = TRUE;
                break;
            }
        }
        if (!want && attachedAny == 0UL && t == 0UL && Ext->OsVsyncSourceEnabled[0] &&
            (Ext->Targets[0].PoweredOn || Ext->Targets[0].VirtualConnected || Ext->Targets[0].DpmsOff)) {
            want = TRUE;
        }
        Ext->DesiredPvVsync[t] = want;
        if (!want) {
            (VOID)InterlockedAnd(&Ext->PendingNotifyFlags, ~vsBit);
        }
    }
    Ext->OsVsyncInterruptEnabled = (Ext->DesiredPvVsync[0] || Ext->DesiredPvVsync[1]) ? TRUE : FALSE;
}

static ULONGLONG
Vc7ResolveTargetPeriodQpc(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONG TargetId
)
{
    ULONGLONG qpcFreq;
    const VC7_DISPLAY_TIMING *tm;
    ULONGLONG est;

    if (Ext == NULL || TargetId >= VC7_MAX_DISPLAY_TARGETS) {
        return 0ULL;
    }

    qpcFreq = (Ext->QpcFrequency > 0ULL) ? Ext->QpcFrequency : 54000000ULL;
    tm      = &Ext->Targets[TargetId].ActiveTiming;
    est     = Ext->PvPeriodEstQpc[TargetId];

    if (tm->PixelClockHz > 0UL && tm->HTotal > 0UL && tm->VTotal > 0UL) {
        ULONGLONG framePixels = (ULONGLONG)tm->HTotal * (ULONGLONG)tm->VTotal;
        ULONGLONG fromTiming  = (qpcFreq * framePixels) / (ULONGLONG)tm->PixelClockHz;
        if (fromTiming > 0ULL) {
            if (est == 0ULL) {
                Ext->PvPeriodEstQpc[TargetId] = fromTiming;
            }
            return fromTiming;
        }
    }
    if (tm->VSyncFreqNum > 0UL && tm->VSyncFreqDen > 0UL) {
        ULONGLONG fromHz = (qpcFreq * (ULONGLONG)tm->VSyncFreqDen) / (ULONGLONG)tm->VSyncFreqNum;
        if (fromHz > 0ULL) {
            if (est == 0ULL) {
                Ext->PvPeriodEstQpc[TargetId] = fromHz;
            }
            return fromHz;
        }
    }
    if (est == 0ULL) {
        est = qpcFreq / 60ULL;
        Ext->PvPeriodEstQpc[TargetId] = est;
    }
    return est;
}

_Use_decl_annotations_
VOID
Vc7SyncVsyncHwAndTimer(
    PVC7_DEVICE_EXTENSION Ext
)
{
    KIRQL oldIrql;
    LONG synthMask = 0L;
    LONGLONG period100ns = 166667LL; /* 60.00 Hz default */

    if (Ext == NULL) {
        return;
    }

    KeAcquireSpinLock(&Ext->SynthVsyncLock, &oldIrql);
    Vc7RecomputeDesiredVsync(Ext);

    {
        BOOLEAN want0 = (Ext->Started && !Ext->Removing && Ext->DesiredPvVsync[0]) ? TRUE : FALSE;
        BOOLEAN want1 = (Ext->Started && !Ext->Removing && Ext->DesiredPvVsync[1]) ? TRUE : FALSE;
        BOOLEAN hwPv0 = (want0 && Ext->Targets[0].PoweredOn) ? TRUE : FALSE;
        BOOLEAN hwPv1 = (want1 && Ext->Targets[1].PoweredOn) ? TRUE : FALSE;
        ULONGLONG per0 = Vc7ResolveTargetPeriodQpc(Ext, 0UL);
        ULONGLONG per1 = Vc7ResolveTargetPeriodQpc(Ext, 1UL);
        ULONGLONG perDiff = (per0 > per1) ? (per0 - per1) : (per1 - per0);
        BOOLEAN periodsMatch = (per0 > 0ULL && per1 > 0ULL && perDiff <= (per0 >> 5)) ? TRUE : FALSE;
        BOOLEAN coalesceCloneOnPv0 =
            (Ext->FullWddmMode && Ext->Node0Ready &&
             hwPv0 && hwPv1 && periodsMatch)
                ? TRUE
                : FALSE;

        Ext->PvCloneFollower[0] = FALSE;
        if (coalesceCloneOnPv0) {
            /* Dual-HDMI at matching refresh (Clone or dual-60Hz Extended cold start): drive both
             * CRTC_VSYNC targets from PV0 (masking PV1 hardware VFP_START first) so Vc7InterruptRoutine
             * never polls both slow 27 MHz PixelValve APB bridges back-to-back in a single ISR. */
            Vc7PvSetVsyncInterrupt(Ext, 1UL, FALSE);
            Ext->PvCloneFollower[1] = TRUE;
            __dmb(_ARM64_BARRIER_ISHST);
            Vc7PvSetVsyncInterrupt(Ext, 0UL, TRUE);
            Ext->PvNextTargetHint = 0UL;
        } else {
            Ext->PvCloneFollower[1] = FALSE;
            __dmb(_ARM64_BARRIER_ISHST);
            Vc7PvSetVsyncInterrupt(Ext, 0UL, hwPv0);
            Vc7PvSetVsyncInterrupt(Ext, 1UL, hwPv1);
            if (hwPv0 && hwPv1) {
                ULONGLONG b0 = (Ext->PvRawVsyncQpc[0] != 0ULL) ? Ext->PvRawVsyncQpc[0] : Ext->PvLastVsyncQpc[0];
                ULONGLONG b1 = (Ext->PvRawVsyncQpc[1] != 0ULL) ? Ext->PvRawVsyncQpc[1] : Ext->PvLastVsyncQpc[1];
                if (b0 != 0ULL && b1 != 0ULL && per0 > 0ULL && per1 > 0ULL) {
                    Ext->PvNextTargetHint = ((b1 + per1) < (b0 + per0)) ? 1UL : 0UL;
                }
            } else if (hwPv1) {
                Ext->PvNextTargetHint = 1UL;
            } else {
                Ext->PvNextTargetHint = 0UL;
            }
        }

        for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
            BOOLEAN want = (t == 0UL) ? want0 : want1;
            if (want && !Ext->Targets[t].PoweredOn) {
                const VC7_DISPLAY_TIMING *tm = &Ext->Targets[t].ActiveTiming;
                synthMask |= (LONG)(1UL << t);
                if (tm->PixelClockHz > 0UL && tm->HTotal > 0UL && tm->VTotal > 0UL) {
                    ULONGLONG framePx = (ULONGLONG)tm->HTotal * (ULONGLONG)tm->VTotal;
                    LONGLONG p = (LONGLONG)((10000000ULL * framePx + (tm->PixelClockHz / 2UL)) /
                                            (ULONGLONG)tm->PixelClockHz);
                    if (p >= 83333LL && p <= 333333LL && (synthMask == (LONG)(1UL << t) || p < period100ns)) {
                        period100ns = p;
                    }
                }
            }
        }
    }

    if (!Ext->Started || Ext->Removing) {
        synthMask = 0L;
    }
    (VOID)InterlockedExchange(&Ext->SynthVsyncMask, synthMask);
    if (Ext->SynthVsyncTimer != NULL) {
        if (synthMask != 0L) {
            if (!Ext->SynthVsyncTimerArmed || Ext->SynthVsyncPeriod100ns != period100ns) {
                LONGLONG due100ns = -period100ns;
                /* Preserve VSync phase across D0->D3 transitions when PvLastVsyncQpc is fresh */
                for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
                    if ((synthMask & (LONG)(1UL << t)) != 0L &&
                        Ext->PvLastVsyncQpc[t] != 0ULL && Ext->QpcFrequency > 0ULL) {
                        ULONGLONG nowQpc = Vc7ReadCntpct();
                        ULONGLONG perQpc = (Ext->PvPeriodEstQpc[t] > 0ULL)
                                               ? Ext->PvPeriodEstQpc[t]
                                               : (Ext->QpcFrequency / 60ULL);
                        if (nowQpc >= Ext->PvLastVsyncQpc[t] && (nowQpc - Ext->PvLastVsyncQpc[t]) < perQpc) {
                            ULONGLONG remQpc = perQpc - (nowQpc - Ext->PvLastVsyncQpc[t]);
                            LONGLONG rem100ns = (LONGLONG)((remQpc * 10000000ULL) / Ext->QpcFrequency);
                            if (rem100ns >= 5000LL && rem100ns <= period100ns) {
                                due100ns = -rem100ns;
                            }
                        }
                        break;
                    }
                }
                Ext->SynthVsyncPeriod100ns = period100ns;
                Ext->SynthVsyncTimerArmed  = TRUE;
                (VOID)ExSetTimer(Ext->SynthVsyncTimer, due100ns, period100ns, NULL);
            }
        } else if (Ext->SynthVsyncTimerArmed) {
            (VOID)ExCancelTimer(Ext->SynthVsyncTimer, NULL);
            Ext->SynthVsyncTimerArmed = FALSE;
        }
    }
    KeReleaseSpinLock(&Ext->SynthVsyncLock, oldIrql);
}

_Use_decl_annotations_
static VOID
Vc7SynthVsyncTimerCallback(
    PEX_TIMER Timer,
    PVOID Context
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)Context;
    LONG mask;
    ULONGLONG nowQpc;
    BOOLEAN queueNotifyDpc = FALSE;
    UNREFERENCED_PARAMETER(Timer);

    if (ext == NULL || !ext->Started || ext->Removing) {
        return;
    }

    mask = InterlockedCompareExchange(&ext->SynthVsyncMask, 0L, 0L);
    if (mask == 0L) {
        return;
    }

    __isb(_ARM64_BARRIER_SY);
    nowQpc = Vc7ReadCntpct();

    for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
        ULONG sid = 0UL;
        if ((mask & (LONG)(1UL << t)) == 0L ||
            ext->Targets[t].PoweredOn ||
            !ext->OsVsyncInterruptEnabled ||
            !ext->DesiredPvVsync[t]) {
            continue;
        }

        if ((ext->Sources[0].AttachedTargetMask & (1UL << t)) != 0UL) {
            sid = 0UL;
        } else if ((ext->Sources[1].AttachedTargetMask & (1UL << t)) != 0UL) {
            sid = 1UL;
        } else if ((ext->Sources[0].AttachedTargetMask | ext->Sources[1].AttachedTargetMask) == 0UL &&
                   t == 0UL && ext->Sources[0].Active) {
            sid = 0UL;
        } else {
            continue;
        }

        (VOID)InterlockedExchange(&ext->Targets[t].UpdatesSinceVsync, 0L);
        ext->PvRawVsyncQpc[t]  = nowQpc;
        ext->PvLastVsyncQpc[t] = nowQpc;
        (VOID)InterlockedIncrement64(&ext->VsyncCount[t]);

        if (ext->FullWddmMode && ext->Node0Ready) {
            LONG vsBit = (t == 0UL) ? VC7_NOTIFY_PEND_VSYNC0 : VC7_NOTIFY_PEND_VSYNC1;
            ext->PendingVsyncPhys[t] = ext->Sources[sid].CurrentPrimarySegOffset;
            ext->PendingVsyncQpc[t]  = (ULONGLONG)KeQueryPerformanceCounter(NULL).QuadPart;
            if (ext->Sources[sid].MpoFlipMode) {
                ULONG n = 0UL;
                for (ULONG l = 0UL; l < VC7_MPO_MAX_PLANES; l++) {
                    if (ext->Sources[sid].MpoLayerSeen[l] || ext->Sources[sid].MpoPlanes[l].Enabled) {
                        ext->PendingMpoVsyncInfo[t][n].LayerIndex  = l;
                        ext->PendingMpoVsyncInfo[t][n].PresentId   = ext->Sources[sid].MpoLastPresentId[l];
                        ext->PendingMpoVsyncInfo[t][n].Flags.Value = 0U;
                        n++;
                    }
                }
                if (n == 0UL) {
                    ext->PendingMpoVsyncInfo[t][0].LayerIndex  = 0UL;
                    ext->PendingMpoVsyncInfo[t][0].PresentId   = ext->Sources[sid].MpoLastPresentId[0];
                    ext->PendingMpoVsyncInfo[t][0].Flags.Value = 0U;
                    n = 1UL;
                }
                ext->PendingMpoVsyncCount[t] = n;
                ext->PendingVsyncUseMpo2[t]  = TRUE;
            } else {
                ext->PendingVsyncUseMpo2[t] = FALSE;
            }
            __dmb(_ARM64_BARRIER_ISHST);
            (VOID)InterlockedOr(&ext->PendingNotifyFlags, vsBit);
            queueNotifyDpc = TRUE;
        } else if (!ext->FullWddmMode && ext->DxgkInterface.DxgkCbSynchronizeExecution != NULL) {
            VC7_DISPLAYONLY_VSYNC_SYNC_CTX syncCtx;
            BOOLEAN retVal = FALSE;
            syncCtx.Ext      = ext;
            syncCtx.TargetId = t;
            (VOID)ext->DxgkInterface.DxgkCbSynchronizeExecution(
                ext->DxgkDeviceHandle,
                Vc7DisplayOnlySynthVsyncSyncCallback,
                &syncCtx,
                0,
                &retVal
            );
        }
    }

    if (queueNotifyDpc &&
        InterlockedCompareExchange(&ext->InDxgkDpc, 0L, 0L) == 0L) {
        (VOID)KeInsertQueueDpc(&ext->DxgkNotifyDpc, NULL, NULL);
    }
}

_Use_decl_annotations_
static VOID
Vc7HvsFlipDpcRoutine(
    PKDPC Dpc,
    PVOID DeferredContext,
    PVOID SystemArgument1,
    PVOID SystemArgument2
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)DeferredContext;
    LONG mask;
    UNREFERENCED_PARAMETER(Dpc);
    UNREFERENCED_PARAMETER(SystemArgument1);
    UNREFERENCED_PARAMETER(SystemArgument2);

    if (ext == NULL || !ext->Started || ext->Removing) {
        return;
    }

    if (InterlockedCompareExchange(&ext->InDxgkDpc, 0L, 0L) != 0L) {
        /* Defer slow 27 MHz Display APB MMIO & HvsLock until Vc7DpcRoutine finishes;
         * Vc7DpcRoutine's epilogue re-queues HvsFlipDpc when InDxgkDpc reaches 0. */
        return;
    }

    if (InterlockedExchange(&ext->PendingPvIrqSync, 0L) != 0L) {
        Vc7SyncVsyncHwAndTimer(ext);
        if (InterlockedExchange(&ext->DeferNode0Kick, 0L) != 0L && ext->Node0Ready) {
            (VOID)KeInsertQueueDpc(&ext->Node0Dpc, NULL, NULL);
        }
    }

    mask = InterlockedExchange(&ext->PendingHvsFlipMask, 0L);
    for (ULONG sid = 0; sid < VC7_MAX_DISPLAY_TARGETS; sid++) {
        if ((mask & (1L << sid)) != 0L) {
            for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
                if ((ext->Sources[sid].AttachedTargetMask & (1UL << t)) != 0 && ext->Targets[t].PoweredOn) {
                    Vc7Hvs6UpdateChannelPlanes(ext, t, sid, !ext->Sources[sid].Visible);
                }
            }
        }
    }
}

_Use_decl_annotations_
static VOID
Vc7HpdDpcRoutine(
    PKDPC Dpc,
    PVOID DeferredContext,
    PVOID SystemArgument1,
    PVOID SystemArgument2
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)DeferredContext;
    UNREFERENCED_PARAMETER(Dpc);
    UNREFERENCED_PARAMETER(SystemArgument1);
    UNREFERENCED_PARAMETER(SystemArgument2);

    if (ext == NULL || !ext->Started || ext->Removing || ext->HpdWorkItem == NULL) {
        return;
    }

    if (InterlockedCompareExchange(&ext->PendingHpdWork, 0, 0) != 0) {
        if (!Vc7WorkRundownTryAcquire(&ext->HpdWorkActive)) {
            return;
        }
        if (!ext->Started || ext->Removing) {
            Vc7WorkRundownRelease(&ext->HpdWorkActive, &ext->HpdWorkIdleEvent);
            return;
        }
        if (InterlockedCompareExchange(&ext->HpdWorkItemQueued, 1, 0) == 0) {
            IoQueueWorkItem(ext->HpdWorkItem, Vc7HpdWorkItemRoutine, DelayedWorkQueue, ext);
        } else {
            Vc7WorkRundownRelease(&ext->HpdWorkActive, &ext->HpdWorkIdleEvent);
        }
    }
}

static ULONG
Vc7HashTargetEdid(
    _In_ const VC7_TARGET_STATE *Tgt
)
{
    ULONG hash = 2166136261UL;
    ULONG len;

    if (Tgt == NULL || !Tgt->HasMonitorEdid || Tgt->EdidSize == 0UL) {
        return 0UL;
    }
    len = (Tgt->EdidSize <= sizeof(Tgt->EdidRaw)) ? Tgt->EdidSize : (ULONG)sizeof(Tgt->EdidRaw);
    for (ULONG i = 0; i < len; i++) {
        hash ^= (ULONG)Tgt->EdidRaw[i];
        hash *= 16777619UL;
    }
    return (hash != 0UL) ? hash : 1UL;
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static VOID
Vc7ProcessHpdChanges(
    _Inout_ PVC7_DEVICE_EXTENSION Ext
)
{
    BOOLEAN oldConn[VC7_MAX_DISPLAY_TARGETS];
    BOOLEAN oldVirt[VC7_MAX_DISPLAY_TARGETS];
    BOOLEAN oldEdid[VC7_MAX_DISPLAY_TARGETS];
    ULONG   oldEdidHash[VC7_MAX_DISPLAY_TARGETS];
    ULONG   reconnectMask = 0UL;
    ULONG   audioNotifyMask = 0UL;

    Vc7AcquireModeLock(Ext);
    if (!Ext->Started || Ext->Removing) {
        Vc7ReleaseModeLock(Ext);
        return;
    }

    for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
        oldConn[t]     = Ext->Targets[t].Connected;
        oldVirt[t]     = Ext->Targets[t].VirtualConnected;
        oldEdid[t]     = Ext->Targets[t].HasMonitorEdid;
        oldEdidHash[t] = Vc7HashTargetEdid(&Ext->Targets[t]);
    }

    Vc7HdmiProbeAllTargets(Ext, TRUE);

    for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
        BOOLEAN newConn     = Ext->Targets[t].Connected;
        BOOLEAN newVirt     = Ext->Targets[t].VirtualConnected;
        BOOLEAN newEdid     = Ext->Targets[t].HasMonitorEdid;
        ULONG   newEdidHash = Vc7HashTargetEdid(&Ext->Targets[t]);
        BOOLEAN edidChanged = (oldEdid[t] != newEdid) ||
                              (newEdid && newEdidHash != oldEdidHash[t]);

        if (oldConn[t] != newConn || oldVirt[t] != newVirt || edidChanged) {
            audioNotifyMask |= (1UL << t);
        }

        /* Immediately power off physical HDMI PHY if physical HPD dropped */
        if (oldConn[t] && !oldVirt[t] && (!newConn || newVirt) && Ext->Targets[t].PoweredOn) {
            Vc7HdmiDisableOutput(Ext, t, TRUE);
        }

        if (oldConn[t] && newConn && ((oldVirt[t] != newVirt) || edidChanged)) {
            /* Sink swap or late-waking EDID upgrade on same ChildUid: break-before-make disconnect pulse */
            DXGK_CHILD_STATUS childStatus;
            Ext->Targets[t].Connected = FALSE;
            reconnectMask |= (1UL << t);
            RtlZeroMemory(&childStatus, sizeof(childStatus));
            childStatus.Type              = StatusConnection;
            childStatus.ChildUid          = t;
            childStatus.HotPlug.Connected = FALSE;
            (VOID)Ext->DxgkInterface.DxgkCbIndicateChildStatus(
                Ext->DxgkDeviceHandle,
                &childStatus
            );
        } else if (newConn != oldConn[t]) {
            DXGK_CHILD_STATUS childStatus;
            RtlZeroMemory(&childStatus, sizeof(childStatus));
            childStatus.Type              = StatusConnection;
            childStatus.ChildUid          = t;
            childStatus.HotPlug.Connected = newConn;
            (VOID)Ext->DxgkInterface.DxgkCbIndicateChildStatus(
                Ext->DxgkDeviceHandle,
                &childStatus
            );
        }
    }

    Vc7ReleaseModeLock(Ext);

    for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
        if ((audioNotifyMask & (1UL << t)) != 0UL) {
            Vc7HdmiAudioNotifyPortEvent(Ext, Vc7AudioEventEldOrHpdChanged, t);
        }
    }

    if (reconnectMask != 0UL) {
        LARGE_INTEGER delay;
        delay.QuadPart = -1000000LL; /* 100 ms PnP break-before-make settle */
        (VOID)KeDelayExecutionThread(KernelMode, FALSE, &delay);

        Vc7AcquireModeLock(Ext);
        if (Ext->Started && !Ext->Removing) {
            Vc7HdmiProbeAllTargets(Ext, TRUE);
            for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
                if ((reconnectMask & (1UL << t)) != 0UL && Ext->Targets[t].Connected) {
                    DXGK_CHILD_STATUS childStatus;
                    RtlZeroMemory(&childStatus, sizeof(childStatus));
                    childStatus.Type              = StatusConnection;
                    childStatus.ChildUid          = t;
                    childStatus.HotPlug.Connected = TRUE;
                    (VOID)Ext->DxgkInterface.DxgkCbIndicateChildStatus(
                        Ext->DxgkDeviceHandle,
                        &childStatus
                    );
                }
            }
        }
        Vc7ReleaseModeLock(Ext);

        for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
            if ((reconnectMask & (1UL << t)) != 0UL) {
                Vc7HdmiAudioNotifyPortEvent(Ext, Vc7AudioEventEldOrHpdChanged, t);
            }
        }
    }
}

_Use_decl_annotations_
static VOID
Vc7HpdWorkItemRoutine(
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
    idleEvt = &ext->HpdWorkIdleEvent;

    if (ext->Started && !ext->Removing) {
        for (;;) {
            while (InterlockedExchange(&ext->PendingHpdWork, 0) != 0) {
                LARGE_INTEGER hpdSettle;
                hpdSettle.QuadPart = -600000LL; /* 60 ms micro-HDMI HPD-to-DDC contact-bounce settle */
                (VOID)KeDelayExecutionThread(KernelMode, FALSE, &hpdSettle);
                (VOID)InterlockedExchange(&ext->PendingHpdWork, 0);
                if (!ext->Started || ext->Removing) {
                    break;
                }
                (VOID)InterlockedIncrement64(&ext->HpdCount);
                Vc7ProcessHpdChanges(ext);
            }

            /* Re-arm HPD interrupt under ModeLock before clearing HpdWorkItemQueued */
            Vc7AcquireModeLock(ext);
            if (ext->Started && !ext->Removing) {
                Vc7AonSetHpdInterrupt(ext, TRUE);
            }
            Vc7ReleaseModeLock(ext);

            (VOID)InterlockedExchange(&ext->HpdWorkItemQueued, 0);
            if (!ext->Started || ext->Removing ||
                InterlockedCompareExchange(&ext->PendingHpdWork, 0, 0) == 0) {
                break;
            }
            if (InterlockedCompareExchange(&ext->HpdWorkItemQueued, 1, 0) != 0) {
                break;
            }
        }
    } else {
        (VOID)InterlockedExchange(&ext->HpdWorkItemQueued, 0);
    }

    Vc7WorkRundownRelease(&ext->HpdWorkActive, idleEvt);
}

static KBUGCHECK_CALLBACK_ROUTINE Vc7BugCheckOverlayCallback;

static VOID
Vc7DrawHexRow4x(
    _In_ PVOID BaseVa,
    _In_ ULONG PitchBytes,
    _In_ ULONG X0,
    _In_ ULONG Y0,
    _In_ ULONGLONG Value
)
{
    static const USHORT kGlyph[16] = {
        0x7B6F, 0x2C97, 0x73E7, 0x73CF,
        0x5BC9, 0x79CF, 0x79EF, 0x7252,
        0x7BEF, 0x7BCF, 0x2BED, 0x6BA6,
        0x3923, 0x6B6E, 0x79E7, 0x79E4
    };
    for (ULONG dig = 0; dig < 16UL; dig++) {
        ULONG nib = (ULONG)((Value >> (60UL - (dig * 4UL))) & 0xFULL);
        USHORT g = kGlyph[nib];
        ULONG cx = X0 + (dig * 16UL);
        for (ULONG gy = 0; gy < 5UL; gy++) {
            for (ULONG gx = 0; gx < 3UL; gx++) {
                ULONG bit = ((4UL - gy) * 3UL) + (2UL - gx);
                ULONG col = ((g & (1U << bit)) != 0) ? 0xFFFFFFFFUL : 0xFF001848UL;
                for (ULONG sy = 0; sy < 4UL; sy++) {
                    ULONGLONG py = (ULONGLONG)Y0 + ((ULONGLONG)gy * 4ULL) + (ULONGLONG)sy;
                    volatile ULONG *row = (volatile ULONG *)((PUCHAR)BaseVa + (py * (ULONGLONG)PitchBytes));
                    for (ULONG sx = 0; sx < 4UL; sx++) {
                        row[cx + (gx * 4UL) + sx] = col;
                    }
                }
            }
        }
    }
}

_Use_decl_annotations_
static VOID
Vc7BugCheckOverlayCallback(
    PVOID Buffer,
    ULONG Length
)
{
    PVC7_DEVICE_EXTENSION ext;
    ULONG w, h, pitch;
    ULONGLONG col0[11];
    ULONGLONG col1[11];
    ULONGLONG col2[11];

    if (Buffer == NULL || Length < sizeof(VC7_DEVICE_EXTENSION)) {
        return;
    }
    ext = (PVC7_DEVICE_EXTENSION)Buffer;
    if (ext->Sources[0].ScanoutVirt == NULL) {
        return;
    }

    w     = (ext->Sources[0].Width >= 640UL) ? ext->Sources[0].Width : 1280UL;
    h     = (ext->Sources[0].Height >= 480UL) ? ext->Sources[0].Height : 720UL;
    pitch = (ext->Sources[0].Pitch >= (w * 4UL)) ? ext->Sources[0].Pitch : (w * 4UL);
    if (((ULONGLONG)pitch * 356ULL) > ext->Sources[0].ScanoutAllocBytes) {
        return;
    }

    Vc7Hvs6SystemDisplaySwitch(ext, ext->Sources[0].ScanoutPhys, w, h, pitch);

    for (ULONG y = 26UL; y < 348UL; y++) {
        volatile ULONG *r = (volatile ULONG *)((PUCHAR)ext->Sources[0].ScanoutVirt + ((ULONGLONG)y * pitch));
        ULONG maxX = (w > 860UL) ? 860UL : w;
        for (ULONG x = 8UL; x < maxX; x++) {
            r[x] = 0xFF001848UL;
        }
    }

    RtlZeroMemory(col0, sizeof(col0));
    RtlZeroMemory(col1, sizeof(col1));
    RtlZeroMemory(col2, sizeof(col2));
    if (ext->KiBugCheckDataPtr != NULL) {
        col0[0] = (ULONGLONG)ext->KiBugCheckDataPtr[0];
        col0[1] = (ULONGLONG)ext->KiBugCheckDataPtr[1];
        col0[2] = (ULONGLONG)ext->KiBugCheckDataPtr[2];
        col0[3] = (ULONGLONG)ext->KiBugCheckDataPtr[3];
        col0[4] = (ULONGLONG)ext->KiBugCheckDataPtr[4];
    } else {
        col0[0] = 0xDEAD0000ULL;
    }
    col0[5] = (ULONGLONG)g_Vc7DriverImageBase;
    col0[6] = (ULONGLONG)(ULONG_PTR)ext->DxgkInterface.DxgkCbSynchronizeExecution;
    col0[7] = (ULONGLONG)(ULONG_PTR)&KeFlushQueuedDpcs;

#if defined(_M_ARM64)
    {
        ULONG_PTR spBase = (ULONG_PTR)_AddressOfReturnAddress();
        ULONG_PTR fpCur  = (spBase >= sizeof(ULONG_PTR)) ? (spBase - sizeof(ULONG_PTR)) : 0;
        ULONG fpIdx = 0UL;

        for (ULONG depth = 0UL; depth < 24UL && fpIdx < 14UL && fpCur != 0; depth++) {
            if ((fpCur & 7ULL) != 0ULL ||
                !MmIsAddressValid((PVOID)fpCur) ||
                !MmIsAddressValid((PVOID)(fpCur + 15ULL))) {
                break;
            }
            {
                const ULONGLONG *frame = (const ULONGLONG *)fpCur;
                ULONGLONG nextFp = frame[0];
                ULONGLONG rawLr  = frame[1];
                ULONGLONG cleanLr = ((rawLr & 0x0000FF8000000000ULL) == 0x0000F80000000000ULL)
                                        ? (rawLr | 0xFFFF000000000000ULL)
                                        : rawLr;
                if (fpIdx < 3UL) {
                    col0[8UL + fpIdx] = cleanLr;
                } else {
                    col1[fpIdx - 3UL] = cleanLr;
                }
                fpIdx++;
                if (nextFp <= (ULONGLONG)fpCur || (nextFp - (ULONGLONG)fpCur) > 0x4000ULL) {
                    break;
                }
                fpCur = (ULONG_PTR)nextFp;
            }
        }

        /* Scan stack words for driver/dxgkrnl/dxgmms2 code addresses (incl. KTRAP_FRAME Lr) */
        {
            ULONGLONG ntRef = (ULONGLONG)(ULONG_PTR)&KeFlushQueuedDpcs;
            ULONG hitCount = 0UL;
            ULONG_PTR scanStart = spBase & ~7ULL;
            for (ULONG wIdx = 0UL; wIdx < 768UL && hitCount < 11UL; wIdx++) {
                ULONG_PTR addr = scanStart + ((ULONG_PTR)wIdx * sizeof(ULONGLONG));
                if (!MmIsAddressValid((PVOID)addr)) {
                    break;
                }
                {
                    ULONGLONG raw = *(const ULONGLONG *)addr;
                    if ((raw & 0x0000FF8000000003ULL) == 0x0000F80000000000ULL) {
                        ULONGLONG cand = raw | 0xFFFF000000000000ULL;
                        ULONGLONG ntDist = (cand > ntRef) ? (cand - ntRef) : (ntRef - cand);
                        if (ntDist > 0x01400000ULL &&
                            MmIsAddressValid((PVOID)(ULONG_PTR)cand)) {
                            BOOLEAN dup = FALSE;
                            for (ULONG k = 0UL; k < hitCount; k++) {
                                if (col2[k] == cand) {
                                    dup = TRUE;
                                    break;
                                }
                            }
                            if (!dup) {
                                col2[hitCount++] = cand;
                            }
                        }
                    }
                }
            }
        }
    }
#endif

    for (ULONG i = 0; i < 11UL; i++) {
        Vc7DrawHexRow4x(ext->Sources[0].ScanoutVirt, pitch, 16UL, 32UL + (i * 28UL), col0[i]);
        if (w >= 860UL) {
            Vc7DrawHexRow4x(ext->Sources[0].ScanoutVirt, pitch, 296UL, 32UL + (i * 28UL), col1[i]);
            Vc7DrawHexRow4x(ext->Sources[0].ScanoutVirt, pitch, 576UL, 32UL + (i * 28UL), col2[i]);
        }
    }
    __dsb(_ARM64_BARRIER_SY);
}

static SIZE_T
Vc7ComputeSysApertureBytes(
    VOID
)
{
    PPHYSICAL_MEMORY_RANGE ranges = MmGetPhysicalMemoryRangesEx2(NULL, 0);
    ULONGLONG totalBytes = 0ULL;

    if (ranges != NULL) {
        for (ULONG i = 0; i < 1024UL; i++) {
            if (ranges[i].BaseAddress.QuadPart == 0 &&
                ranges[i].NumberOfBytes.QuadPart == 0) {
                break;
            }
            totalBytes += (ULONGLONG)ranges[i].NumberOfBytes.QuadPart;
        }
        ExFreePool(ranges);
    }

    if (totalBytes >= (6ULL * 1024ULL * 1024ULL * 1024ULL)) {
        return (SIZE_T)VC7_SYS_APERTURE_BYTES_8GB;
    }
    return (SIZE_T)VC7_SYS_APERTURE_BYTES_4GB;
}

_Use_decl_annotations_
NTSTATUS
Vc7AddDevice(
    CONST PDEVICE_OBJECT PhysicalDeviceObject,
    PVOID *MiniportDeviceContext
)
{
    PVC7_DEVICE_EXTENSION ext;

    if (PhysicalDeviceObject == NULL || MiniportDeviceContext == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    /* CRITICAL: Silence any unmasked bootloader L2 interrupts before dxgkrnl connects IRQs */
    Vc7MaskStaleDisplayIrqsBeforeConnect();

    ext = (PVC7_DEVICE_EXTENSION)ExAllocatePool2(
        POOL_FLAG_NON_PAGED,
        sizeof(VC7_DEVICE_EXTENSION),
        VC7_POOL_TAG
    );
    if (ext == NULL) {
        *MiniportDeviceContext = NULL;
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    ext->PhysicalDeviceObject   = PhysicalDeviceObject;
    ext->FullWddmMode           = (Vc7ReadServiceParamDword(L"WddmMode", 1UL) != 0UL) ? TRUE : FALSE;
    ext->AllowTdrFaultInject    = (Vc7ReadServiceParamDword(L"AllowTdrFaultInject", 0UL) != 0UL) ? TRUE : FALSE;
    ext->VisualTraceEnabled     = (Vc7ReadServiceParamDword(L"VisualTrace", 0UL) != 0UL) ? TRUE : FALSE;
    ext->HeadlessVirtualDisplay = (Vc7ReadServiceParamDword(L"HeadlessVirtualDisplay", 0UL) != 0UL) ? TRUE : FALSE;
    ext->TestSimulateNoHpd      = (Vc7ReadServiceParamDword(L"TestSimulateNoHpd", 0UL) != 0UL) ? TRUE : FALSE;
    ext->TestSimulateNoEdid     = (Vc7ReadServiceParamDword(L"TestSimulateNoEdid", 0UL) != 0UL) ? TRUE : FALSE;
    ext->DynClkEnabled          = (Vc7ReadServiceParamDword(L"DynamicClockScaling", 1UL) != 0UL) ? TRUE : FALSE;
    {
        ULONG idleMs = Vc7ReadServiceParamDword(L"GpuClkIdleTimeoutMs", 500UL);
        if (idleMs < 100UL) {
            idleMs = 100UL;
        } else if (idleMs > 10000UL) {
            idleMs = 10000UL;
        }
        ext->GpuClkIdleTicksMax = (idleMs + 249UL) / 250UL;
        if (ext->GpuClkIdleTicksMax == 0UL) {
            ext->GpuClkIdleTicksMax = 1UL;
        }
    }
    ext->SysApertureBytes       = Vc7ComputeSysApertureBytes();
    {
        UNICODE_STRING sym;
        RtlInitUnicodeString(&sym, L"KiBugCheckData");
        ext->KiBugCheckDataPtr = (const ULONG_PTR *)MmGetSystemRoutineAddress(&sym);
    }
    KeInitializeCallbackRecord(&ext->BugCheckRecord);
    ext->BugCheckRegistered = FALSE;
    {
        unsigned __int64 ctr = (unsigned __int64)_ReadStatusReg(ARM64_SYSREG(3, 3, 0, 0, 1));
        ULONG dmin = (ULONG)((ctr >> 16) & 0xFUL);
        ext->DcacheLineBytes = (dmin <= 8UL) ? (4UL << dmin) : 64UL;
    }
    {
        LARGE_INTEGER qpcFreq = { 0 };
        (VOID)KeQueryPerformanceCounter(&qpcFreq);
        ext->QpcFrequency   = (qpcFreq.QuadPart > 0) ? (ULONGLONG)qpcFreq.QuadPart : 54000000ULL;
        ext->PvPeriodMinQpc = ext->QpcFrequency / 130ULL;
        ext->PvPeriodMaxQpc = ext->QpcFrequency / 20ULL;
        for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
            ext->PvPeriodEstQpc[t] = ext->QpcFrequency / 60ULL;
        }
    }
    KeInitializeSpinLock(&ext->HvsLock);
    KeInitializeSpinLock(&ext->MmuLock);
    KeInitializeSpinLock(&ext->Node0Lock);
    KeInitializeSpinLock(&ext->SynthVsyncLock);
    ext->TfuBusy = 0;
    KeInitializeEvent(&ext->MboxLockEvent, SynchronizationEvent, TRUE);
    KeInitializeEvent(&ext->TfuDoneEvent, NotificationEvent, FALSE);
    KeInitializeEvent(&ext->HpdWorkIdleEvent, NotificationEvent, TRUE);
    KeInitializeEvent(&ext->GpuClkWorkIdleEvent, NotificationEvent, TRUE);
    KeInitializeEvent(&ext->HevcWorkIdleEvent, NotificationEvent, TRUE);
    KeInitializeSpinLock(&ext->MpoSlotLock);
    KeInitializeMutex(&ext->ModeLock, 0);
    KeInitializeMutex(&ext->CursorShapeMutex, 0);

    ext->SynthVsyncPeriod100ns = 166667LL;
    ext->SynthVsyncTimer = ExAllocateTimer(
        Vc7SynthVsyncTimerCallback,
        ext,
        EX_TIMER_HIGH_RESOLUTION
    );
    if (ext->SynthVsyncTimer == NULL) {
        ExFreePoolWithTag(ext, VC7_POOL_TAG);
        *MiniportDeviceContext = NULL;
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    ext->HpdWorkItem = IoAllocateWorkItem(Vc7GetWorkItemDeviceObject(PhysicalDeviceObject));
    if (ext->HpdWorkItem == NULL) {
        (VOID)ExDeleteTimer(ext->SynthVsyncTimer, TRUE, TRUE, NULL);
        ext->SynthVsyncTimer = NULL;
        ExFreePoolWithTag(ext, VC7_POOL_TAG);
        *MiniportDeviceContext = NULL;
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    ext->ClkIdleTimer = ExAllocateTimer(Vc7GpuClkIdleTimerCallback, ext, 0);
    if (ext->ClkIdleTimer == NULL) {
        IoFreeWorkItem(ext->HpdWorkItem);
        ext->HpdWorkItem = NULL;
        (VOID)ExDeleteTimer(ext->SynthVsyncTimer, TRUE, TRUE, NULL);
        ext->SynthVsyncTimer = NULL;
        ExFreePoolWithTag(ext, VC7_POOL_TAG);
        *MiniportDeviceContext = NULL;
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    ext->ClkWorkItem = IoAllocateWorkItem(Vc7GetWorkItemDeviceObject(PhysicalDeviceObject));
    if (ext->ClkWorkItem == NULL) {
        (VOID)ExDeleteTimer(ext->ClkIdleTimer, TRUE, TRUE, NULL);
        ext->ClkIdleTimer = NULL;
        IoFreeWorkItem(ext->HpdWorkItem);
        ext->HpdWorkItem = NULL;
        (VOID)ExDeleteTimer(ext->SynthVsyncTimer, TRUE, TRUE, NULL);
        ext->SynthVsyncTimer = NULL;
        ExFreePoolWithTag(ext, VC7_POOL_TAG);
        *MiniportDeviceContext = NULL;
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    KeInitializeDpc(&ext->HpdDpc, Vc7HpdDpcRoutine, ext);
    KeInitializeDpc(&ext->HvsFlipDpc, Vc7HvsFlipDpcRoutine, ext);
    KeSetImportanceDpc(&ext->HvsFlipDpc, HighImportance);
    if (KeQueryActiveProcessorCountEx(ALL_PROCESSOR_GROUPS) >= 4UL) {
        PROCESSOR_NUMBER procNum = { 0 };
        procNum.Group  = 0;
        procNum.Number = 1;
        (VOID)KeSetTargetProcessorDpcEx(&ext->HvsFlipDpc, &procNum);
        procNum.Number = 3;
        (VOID)KeSetTargetProcessorDpcEx(&ext->HpdDpc, &procNum);
    }

    *MiniportDeviceContext = ext;
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Vc7RemoveDevice(
    VOID *MiniportDeviceContext
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)MiniportDeviceContext;
    if (ext != NULL) {
        ext->Removing = TRUE;
        (VOID)Vc7StopDevice(ext);
        if (ext->ClkIdleTimer != NULL) {
            (VOID)ExDeleteTimer(ext->ClkIdleTimer, TRUE, TRUE, NULL);
            ext->ClkIdleTimer = NULL;
        }
        if (ext->ClkWorkItem != NULL) {
            IoFreeWorkItem(ext->ClkWorkItem);
            ext->ClkWorkItem = NULL;
        }
        if (ext->SynthVsyncTimer != NULL) {
            (VOID)ExDeleteTimer(ext->SynthVsyncTimer, TRUE, TRUE, NULL);
            ext->SynthVsyncTimer = NULL;
        }
        if (ext->HpdWorkItem != NULL) {
            IoFreeWorkItem(ext->HpdWorkItem);
            ext->HpdWorkItem = NULL;
        }
        ExFreePoolWithTag(ext, VC7_POOL_TAG);
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Vc7StartDevice(
    VOID *MiniportDeviceContext,
    PDXGK_START_INFO DxgkStartInfo,
    PDXGKRNL_INTERFACE DxgkInterface,
    PULONG NumberOfVideoPresentSources,
    PULONG NumberOfChildren
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)MiniportDeviceContext;
    DXGK_DEVICE_INFO devInfo;
    NTSTATUS status;
    ULONG memIdx = 0;
    ULONG irqIdx = 0;

    if (ext == NULL || DxgkStartInfo == NULL || DxgkInterface == NULL ||
        NumberOfVideoPresentSources == NULL || NumberOfChildren == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    ext->DxgkInterface           = *DxgkInterface;
    ext->DxgkDeviceHandle        = DxgkInterface->DeviceHandle;
    ext->Removing                = FALSE;
    ext->DisplayDoneNotified     = FALSE;
    ext->HpdWorkItemQueued        = 0;
    ext->GpuClkReady              = 0;
    ext->GpuClkDesiredBoost       = 0;
    ext->GpuClkBoosted            = 0;
    ext->GpuClkWorkQueued         = 0;
    ext->GpuClkIdleStreak         = 0;
    ext->GpuClkTimerArmed         = 0;
    ext->Node0InReset             = 0;
    ext->Node1DpcActive           = 0;
    ext->Node1InReset             = 0;
    ext->StablePowerState         = FALSE;
    ext->PendingHvsFlipMask       = 0;
    ext->PendingPvIrqSync         = 0;
    ext->SynthVsyncMask           = 0;
    ext->SynthVsyncTimerArmed     = FALSE;
    ext->SynthVsyncPeriod100ns    = 166667LL;
    ext->OsVsyncSourceEnabled[0]  = FALSE;
    ext->OsVsyncSourceEnabled[1]  = FALSE;
    ext->DesiredPvVsync[0]        = FALSE;
    ext->DesiredPvVsync[1]        = FALSE;
    ext->PvCloneFollower[0]       = FALSE;
    ext->PvCloneFollower[1]       = FALSE;
    ext->OsVsyncInterruptEnabled  = FALSE;
    for (ULONG s = 0UL; s < VC7_MAX_DISPLAY_TARGETS; s++) {
        ext->Sources[s].MpoFlipMode         = FALSE;
        ext->Sources[s].MpoActive           = FALSE;
        ext->Sources[s].MpoActivePlaneCount = 0UL;
        RtlZeroMemory(ext->Sources[s].MpoPlanes, sizeof(ext->Sources[s].MpoPlanes));
        RtlZeroMemory(ext->Sources[s].MpoLastPresentId, sizeof(ext->Sources[s].MpoLastPresentId));
        RtlZeroMemory(ext->Sources[s].MpoLayerSeen, sizeof(ext->Sources[s].MpoLayerSeen));
        RtlZeroMemory(&ext->TargetHwPosted[s], sizeof(ext->TargetHwPosted[s]));
        WriteNoFence64(&ext->PendingVsyncCntpct[s], 0LL);
        ext->PendingVsyncQpc[s]      = 0ULL;
        ext->PendingVsyncUseMpo2[s]  = FALSE;
        ext->PendingMpoVsyncCount[s] = 0UL;
    }

    RtlZeroMemory(&devInfo, sizeof(devInfo));
    status = DxgkInterface->DxgkCbGetDeviceInformation(DxgkInterface->DeviceHandle, &devInfo);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    if (devInfo.TranslatedResourceList != NULL && devInfo.TranslatedResourceList->Count > 0) {
        PCM_FULL_RESOURCE_DESCRIPTOR fullDesc = &devInfo.TranslatedResourceList->List[0];
        for (ULONG i = 0; i < fullDesc->PartialResourceList.Count; i++) {
            PCM_PARTIAL_RESOURCE_DESCRIPTOR desc = &fullDesc->PartialResourceList.PartialDescriptors[i];
            if (desc->Type == CmResourceTypeMemory) {
                if (memIdx < Vc7MmioCount) {
                    ext->Mmio[memIdx].Phys   = desc->u.Memory.Start;
                    ext->Mmio[memIdx].Length = desc->u.Memory.Length;
                    status = DxgkInterface->DxgkCbMapMemory(
                        DxgkInterface->DeviceHandle,
                        desc->u.Memory.Start,
                        desc->u.Memory.Length,
                        FALSE,
                        FALSE,
                        MmNonCached,
                        &ext->Mmio[memIdx].Virt
                    );
                    if (!NT_SUCCESS(status)) {
                        Vc7UnmapAllMmio(ext);
                        return status;
                    }
                }
                memIdx++;
            } else if (desc->Type == CmResourceTypeInterrupt) {
                irqIdx++;
            }
        }
    }

    ext->MmioMappedCount = memIdx;
    ext->IrqCount        = irqIdx;

    if (ext->MmioMappedCount < Vc7MmioCount || ext->Mmio[Vc7MmioHvs].Virt == NULL) {
        Vc7UnmapAllMmio(ext);
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    /* Ensure VPU display & M2MC clocks are ungated before reading HVS6/PV registers (safe on 0-HDMI cold boot) */
    (VOID)Vc7MboxConfigureDisplayClocks(ext, 148500000UL, &ext->HsmClockHz);

    /* Re-verify display L2 interrupt masks after mapping; keep 27 MHz PV0/PV1 IRQs permanently masked */
    (VOID)InterlockedExchange(&ext->DispEofUnmaskedBits, 0L);
    (VOID)InterlockedExchange(&ext->PrevIsrHighSample, 0L);
    Vc7MmioWrite32(ext, Vc7MmioDispIntc, L2_2711_CPU_MASK_SET, 0xFFFFFFFFUL);
    Vc7MmioWrite32(ext, Vc7MmioDispIntc, L2_2711_CPU_CLEAR, 0xFFFFFFFFUL);
    Vc7MmioWrite32(ext, Vc7MmioPv0, PV_INTEN, 0);
    Vc7MmioWrite32(ext, Vc7MmioPv0, PV_INTSTAT, 0xFFFFFFFFUL);
    Vc7MmioWrite32(ext, Vc7MmioPv1, PV_INTEN, 0);
    Vc7MmioWrite32(ext, Vc7MmioPv1, PV_INTSTAT, 0xFFFFFFFFUL);
    Vc7PvSetVsyncInterrupt(ext, 0, FALSE);
    Vc7PvSetVsyncInterrupt(ext, 1, FALSE);
    Vc7AonSetHpdInterrupt(ext, FALSE);
    Vc7MmioWrite32(ext, Vc7MmioBscIntc, L2_7271_CPU_MASK_SET, 0xFFFFFFFFUL);
    Vc7MmioWrite32(ext, Vc7MmioHevcIntc, 0x00UL, 0);

    /* Identify HVS6 silicon stepping (C1 = 0x53, D0 = 0x54) */
    {
        ULONG ver = Vc7MmioRead32(ext, Vc7MmioHvs, SCALER6_VERSION);
        ext->HvsVersion   = ver & SCALER6_VERSION_MASK;
        ext->IsSteppingD0 = (ext->HvsVersion >= SCALER6_VERSION_D0) ? TRUE : FALSE;
        ext->HvsCxmSize   = Vc7MmioRead32(ext, Vc7MmioHvs, SCALER6_CXM_SIZE);
        ext->HvsLbmSize   = Vc7MmioRead32(ext, Vc7MmioHvs, SCALER6_LBM_SIZE);
        ext->HvsUbmSize   = Vc7MmioRead32(ext, Vc7MmioHvs, SCALER6_UBM_SIZE);
    }

    /* Capture UEFI GOP PostDisplay state BEFORE modifying scanout */
    RtlZeroMemory(&ext->PostDisplayInfo, sizeof(ext->PostDisplayInfo));
    ext->HasPostDisplayInfo = FALSE;
    if (DxgkInterface->DxgkCbAcquirePostDisplayOwnership != NULL) {
        if (NT_SUCCESS(DxgkInterface->DxgkCbAcquirePostDisplayOwnership(
                DxgkInterface->DeviceHandle, &ext->PostDisplayInfo)) &&
            ext->PostDisplayInfo.Width > 0 &&
            ext->PostDisplayInfo.Height > 0 &&
            ext->PostDisplayInfo.PhysicAddress.QuadPart != 0) {
            ext->HasPostDisplayInfo = TRUE;
        }
    }

    /* Pre-allocate contiguous Write-Combined scanout framebuffers for Source 0 & Source 1.
     * In Full WDDM 2.7 mode, Segment 1 (LocalVram) owns VidMm primaries; Source 0 keeps an 8 MB
     * GOP/BSOD reserve buffer so UEFI takeover and HIGH_LEVEL SystemDisplay always work.
     */
    {
        static const SIZE_T trySizesM1[3] = {
            VC7_SOURCE_FB_MAX_BYTES,      /* 3840x2160x4 (31.6 MB) */
            1920ULL * 1080ULL * 4ULL,     /* 1920x1080x4 (7.9 MB) */
            1280ULL * 720ULL * 4ULL       /* 1280x720x4  (3.5 MB) */
        };
        static const SIZE_T trySizesFull[2] = {
            1920ULL * 1080ULL * 4ULL,     /* 1920x1080x4 GOP/BSOD reserve */
            1280ULL * 720ULL * 4ULL       /* 1280x720x4 fallback */
        };
        for (ULONG s = 0; s < VC7_MAX_DISPLAY_TARGETS; s++) {
            if (!ext->FullWddmMode || s == 0) {
                const SIZE_T *sizes = ext->FullWddmMode ? trySizesFull : trySizesM1;
                ULONG nSizes = ext->FullWddmMode ? RTL_NUMBER_OF(trySizesFull) : RTL_NUMBER_OF(trySizesM1);
                if (ext->FullWddmMode && s == 0 && ext->HasPostDisplayInfo) {
                    SIZE_T gopNeed = (SIZE_T)ext->PostDisplayInfo.Pitch * (SIZE_T)ext->PostDisplayInfo.Height;
                    if (gopNeed > trySizesFull[0] && gopNeed <= VC7_SOURCE_FB_MAX_BYTES) {
                        ext->Sources[0].ScanoutVirt = Vc7AllocContiguous40Bit(
                            gopNeed,
                            MmWriteCombined,
                            &ext->Sources[0].ScanoutPhys
                        );
                        if (ext->Sources[0].ScanoutVirt != NULL) {
                            ext->Sources[0].ScanoutAllocBytes = gopNeed;
                        }
                    }
                }
                for (ULONG idx = 0; idx < nSizes && ext->Sources[s].ScanoutVirt == NULL; idx++) {
                    ext->Sources[s].ScanoutVirt = Vc7AllocContiguous40Bit(
                        sizes[idx],
                        MmWriteCombined,
                        &ext->Sources[s].ScanoutPhys
                    );
                    if (ext->Sources[s].ScanoutVirt != NULL) {
                        ext->Sources[s].ScanoutAllocBytes = sizes[idx];
                        break;
                    }
                }
                if (ext->Sources[s].ScanoutVirt == NULL && s == 0) {
                    Vc7FreeSourceScanoutBuffers(ext);
                    Vc7UnmapAllMmio(ext);
                    return STATUS_INSUFFICIENT_RESOURCES;
                }
            }
            for (ULONG c = 0; c < 2; c++) {
                ext->Sources[s].CursorVirt[c] = Vc7AllocContiguous40Bit(
                    VC7_CURSOR_BUF_BYTES,
                    MmWriteCombined,
                    &ext->Sources[s].CursorPhys[c]
                );
            }
            ext->Sources[s].CursorRawPixels = (PULONG)ExAllocatePool2(
                POOL_FLAG_NON_PAGED,
                VC7_CURSOR_BUF_BYTES,
                VC7_POOL_TAG
            );
        }
        ext->BlankPlaneVirt = Vc7AllocContiguous40Bit(
            1920ULL * 1080ULL * 4ULL,
            MmWriteCombined,
            &ext->BlankPlanePhys
        );
        if (ext->BlankPlaneVirt != NULL) {
            PULONG bp = (PULONG)ext->BlankPlaneVirt;
            for (SIZE_T px = 0; px < (1920ULL * 1080ULL); px++) {
                bp[px] = 0xFF000000UL;
            }
            __dsb(_ARM64_BARRIER_SY);
        }
    }

    /* Preserve visible GOP splash/desktop image into Source 0 for flicker-free takeover */
    {
        BOOLEAN gopCopied = FALSE;
        if (ext->HasPostDisplayInfo && ext->Sources[0].ScanoutVirt != NULL) {
            SIZE_T gopBytes = (SIZE_T)ext->PostDisplayInfo.Pitch * (SIZE_T)ext->PostDisplayInfo.Height;
            if (gopBytes > 0 && gopBytes <= ext->Sources[0].ScanoutAllocBytes) {
                BOOLEAN ncFallback = FALSE;
                PVOID gopVa = MmMapIoSpaceEx(ext->PostDisplayInfo.PhysicAddress, gopBytes, PAGE_READWRITE | PAGE_WRITECOMBINE);
                if (gopVa == NULL) {
                    gopVa = MmMapIoSpaceEx(ext->PostDisplayInfo.PhysicAddress, gopBytes, PAGE_READWRITE | PAGE_NOCACHE);
                    ncFallback = TRUE;
                }
                if (gopVa != NULL) {
                    Vc7SafeCopyFb(ext->Sources[0].ScanoutVirt, gopVa, gopBytes, ncFallback);
                    __dsb(_ARM64_BARRIER_SY);
                    MmUnmapIoSpace(gopVa, gopBytes);
                }
                ext->Sources[0].Width  = ext->PostDisplayInfo.Width;
                ext->Sources[0].Height = ext->PostDisplayInfo.Height;
                ext->Sources[0].Pitch  = ext->PostDisplayInfo.Pitch;
                ext->Sources[0].PrimarySurface.PhysAddr   = (ULONGLONG)ext->Sources[0].ScanoutPhys.QuadPart;
                ext->Sources[0].PrimarySurface.Width      = ext->PostDisplayInfo.Width;
                ext->Sources[0].PrimarySurface.Height     = ext->PostDisplayInfo.Height;
                ext->Sources[0].PrimarySurface.PitchBytes = ext->PostDisplayInfo.Pitch;
                ext->Sources[0].PrimarySurface.Format     = D3DDDIFMT_A8R8G8B8;
                ext->Sources[0].PrimarySurface.Layout     = Vc7LayoutLinear;
                ext->Targets[0].ActiveTiming.HActive = ext->PostDisplayInfo.Width;
                ext->Targets[0].ActiveTiming.VActive = ext->PostDisplayInfo.Height;
                gopCopied = TRUE;
            }
        }

        Vc7Hvs6HwInit(ext);
        Vc7Hvs6StopChannel(ext, 2);

        /* Switch HVS6 Ch0 off UEFI GOP RAM onto ScanoutPhys ONLY when ScanoutAllocBytes covers the GOP frame */
        if (gopCopied) {
            Vc7Hvs6SystemDisplaySwitch(
                ext,
                ext->Sources[0].ScanoutPhys,
                ext->PostDisplayInfo.Width,
                ext->PostDisplayInfo.Height,
                ext->PostDisplayInfo.Pitch
            );
        }
    }

    Vc7HdmiProbeAllTargets(ext, TRUE);
    if ((!ext->Targets[0].Connected || ext->Targets[0].VirtualConnected) && ext->HasPostDisplayInfo) {
        Vc7HdmiDisableOutput(ext, 0, TRUE);
    }
    Vc7TraceSlot(ext, 1, VC7_TRACE_GREEN);

    if (ext->FullWddmMode) {
        Vc7TraceSlot(ext, 2, VC7_TRACE_YELLOW);
        status = Vc7MmuFullInitialize(ext);
        if (!NT_SUCCESS(status)) {
            Vc7TraceSlot(ext, 2, VC7_TRACE_RED);
            Vc7FreeSourceScanoutBuffers(ext);
            Vc7UnmapAllMmio(ext);
            return status;
        }
        Vc7TraceSlot(ext, 2, VC7_TRACE_GREEN);
    }

    Vc7TraceSlot(ext, 3, VC7_TRACE_YELLOW);
    (VOID)Vc7TfuInitialize(ext);
    Vc7TraceSlot(ext, 3, ext->TfuReady ? VC7_TRACE_GREEN : VC7_TRACE_RED);

    if (ext->FullWddmMode) {
        Vc7TraceSlot(ext, 4, VC7_TRACE_YELLOW);
        status = Vc7Node0Initialize(ext);
        if (!NT_SUCCESS(status)) {
            Vc7TraceSlot(ext, 4, VC7_TRACE_RED);
            Vc7TfuShutdown(ext);
            Vc7MmuFullShutdown(ext);
            Vc7FreeSourceScanoutBuffers(ext);
            Vc7UnmapAllMmio(ext);
            return status;
        }
        status = Vc7Node1Initialize(ext);
        if (!NT_SUCCESS(status)) {
            Vc7TraceSlot(ext, 4, VC7_TRACE_RED);
            Vc7Node0Shutdown(ext);
            Vc7TfuShutdown(ext);
            Vc7MmuFullShutdown(ext);
            Vc7FreeSourceScanoutBuffers(ext);
            Vc7UnmapAllMmio(ext);
            return status;
        }
    }

    if (!ext->BugCheckRegistered && ext->Sources[0].ScanoutVirt != NULL) {
        ext->BugCheckRegistered = KeRegisterBugCheckCallback(
            &ext->BugCheckRecord,
            Vc7BugCheckOverlayCallback,
            ext,
            sizeof(VC7_DEVICE_EXTENSION),
            (PUCHAR)"vc7km"
        );
    }

    Vc7WorkRundownArm(
        &ext->HpdWorkActive,
        &ext->HpdWorkBiasHeld,
        &ext->HpdWorkItemQueued,
        &ext->HpdWorkIdleEvent
    );
    ext->Started = TRUE;
    Vc7AonSetHpdInterrupt(ext, TRUE);

    /* Unmask V3D 7.1.6 Hub & Core 0 IRQs ONLY after ext->Started == TRUE so DIRQL ISR handles them */
    if (ext->FullWddmMode && ext->TfuReady && ext->Node0Ready) {
        Vc7Node0EnableHwIrqs(ext);
    }
    Vc7HdmiAudioInitProvider(ext);
    Vc7TraceSlot(ext, 4, VC7_TRACE_GREEN);

    *NumberOfVideoPresentSources = VC7_MAX_DISPLAY_TARGETS;
    *NumberOfChildren            = VC7_MAX_DISPLAY_TARGETS;
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Vc7StopDevice(
    VOID *MiniportDeviceContext
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)MiniportDeviceContext;
    if (ext != NULL) {
        BOOLEAN hadMmio;

        /* Notify vc7aud departure and drain active rundown callers BEFORE taking ModeLock or unmapping MMIO */
        Vc7HdmiAudioShutdownProvider(ext);

        Vc7AcquireModeLock(ext);
        hadMmio = (ext->MmioMappedCount > 0);
        if (hadMmio && ext->Mmio[Vc7MmioMaiHd].Virt != NULL) {
            Vc7HdmiAudioSilenceAllHw(ext);
        }
        ext->Started = FALSE;
        ext->OsVsyncSourceEnabled[0] = FALSE;
        ext->OsVsyncSourceEnabled[1] = FALSE;
        ext->DesiredPvVsync[0]       = FALSE;
        ext->DesiredPvVsync[1]       = FALSE;
        ext->PvCloneFollower[0]      = FALSE;
        ext->PvCloneFollower[1]      = FALSE;
        ext->OsVsyncInterruptEnabled = FALSE;
        {
            KIRQL vsIrql;
            KeAcquireSpinLock(&ext->SynthVsyncLock, &vsIrql);
            (VOID)InterlockedExchange(&ext->SynthVsyncMask, 0L);
            if (ext->SynthVsyncTimer != NULL && ext->SynthVsyncTimerArmed) {
                (VOID)ExCancelTimer(ext->SynthVsyncTimer, NULL);
                ext->SynthVsyncTimerArmed = FALSE;
            }
            KeReleaseSpinLock(&ext->SynthVsyncLock, vsIrql);
        }
        if (ext->BugCheckRegistered) {
            (VOID)KeDeregisterBugCheckCallback(&ext->BugCheckRecord);
            ext->BugCheckRegistered = FALSE;
        }
        if (hadMmio && ext->Mmio[Vc7MmioDispIntc].Virt != NULL) {
            Vc7PvSetVsyncInterrupt(ext, 0, FALSE);
            Vc7PvSetVsyncInterrupt(ext, 1, FALSE);
            Vc7AonSetHpdInterrupt(ext, FALSE);
        }
        if (ext->FullWddmMode) {
            ext->Node0Ready = FALSE;
            ext->Node1Ready = FALSE;
            (VOID)InterlockedExchange(&ext->Node0ActiveHw, VC7_NODE0_HW_NONE);
            (VOID)InterlockedExchange(&ext->Node1ActiveHw, VC7_NODE1_HW_NONE);
            (VOID)InterlockedExchange(&ext->DxgkDpcPending, 0L);
            (VOID)InterlockedExchange(&ext->PendingNotifyFlags, 0L);
            (VOID)InterlockedExchange(&ext->V3dHubActiveIrqMask, 0);
            (VOID)InterlockedExchange(&ext->V3dCoreActiveIrqMask, 0);
            (VOID)KeRemoveQueueDpc(&ext->Node0Dpc);
            (VOID)KeRemoveQueueDpc(&ext->Node1Dpc);
            (VOID)KeRemoveQueueDpc(&ext->DxgkNotifyDpc);
            if (hadMmio) {
                Vc7Node1DisableHwIrqs(ext);
            }
            if (hadMmio && InterlockedCompareExchange(&ext->V3dMmioActive, 0, 0) != 0) {
                Vc7MmioWrite32(ext, Vc7MmioV3dHub, V3D_HUB_INT_MSK_SET, 0xFFFFFFFFUL);
                Vc7MmioWrite32(ext, Vc7MmioV3dHub, V3D_HUB_INT_CLR, 0xFFFFFFFFUL);
                if (ext->Mmio[Vc7MmioV3dCore0].Virt != NULL) {
                    Vc7MmioWrite32(ext, Vc7MmioV3dCore0, V3D_CTL_INT_MSK_SET, 0xFFFFFFFFUL);
                    Vc7MmioWrite32(ext, Vc7MmioV3dCore0, V3D_CTL_INT_CLR, 0xFFFFFFFFUL);
                }
            }
        }
        (VOID)InterlockedExchange(&ext->PendingPvIrqSync, 0L);
        (VOID)InterlockedExchange(&ext->PendingHvsFlipMask, 0L);
        (VOID)KeRemoveQueueDpc(&ext->HvsFlipDpc);
        (VOID)KeRemoveQueueDpc(&ext->HpdDpc);
        Vc7ReleaseModeLock(ext);

        /* Drain all in-flight DPCs across all 4 Cortex-A76 cores, HPD workitem, and GPU clock governor */
        Vc7GpuClkShutdown(ext);
        KeFlushQueuedDpcs();
        (VOID)InterlockedExchange(&ext->PendingHpdWork, 0);
        Vc7WorkRundownDrain(&ext->HpdWorkActive, &ext->HpdWorkBiasHeld, &ext->HpdWorkIdleEvent);

        Vc7AcquireModeLock(ext);
        if (ext->FullWddmMode) {
            Vc7Node1Shutdown(ext);
            Vc7Node0Shutdown(ext);
        }
        Vc7TfuShutdown(ext);
        if (ext->FullWddmMode) {
            Vc7MmuFullShutdown(ext);
        }
        Vc7ReleaseModeLock(ext);

        if (hadMmio) {
            (VOID)Vc7MboxSetClockState(RPI_CLK_ID_V3D, FALSE);
        }
        Vc7FreeSourceScanoutBuffers(ext);
        Vc7UnmapAllMmio(ext);
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Vc7DispatchIoRequest(
    VOID *MiniportDeviceContext,
    ULONG VidPnSourceId,
    PVIDEO_REQUEST_PACKET VideoRequestPacket
)
{
    UNREFERENCED_PARAMETER(MiniportDeviceContext);
    UNREFERENCED_PARAMETER(VidPnSourceId);
    if (VideoRequestPacket != NULL && VideoRequestPacket->StatusBlock != NULL) {
        VideoRequestPacket->StatusBlock->Status = STATUS_NOT_IMPLEMENTED;
    }
    return STATUS_NOT_IMPLEMENTED;
}

static LONG
Vc7StagePendingVsyncTarget(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONG TargetId,
    _In_ ULONG SourceId,
    _In_ LONG UnpostedFlipMask,
    _In_ ULONGLONG NowCntpct
)
{
    const VC7_VSYNC_HW_POSTED *hp;
    const VC7_SOURCE_STATE *src;
    BOOLEAN flipUnposted;
    PHYSICAL_ADDRESS repPhys;
    BOOLEAN repMpoMode;

    if (TargetId >= VC7_MAX_DISPLAY_TARGETS || SourceId >= VC7_MAX_DISPLAY_TARGETS) {
        return 0L;
    }

    hp  = &Ext->TargetHwPosted[TargetId];
    src = &Ext->Sources[SourceId];
    flipUnposted = ((UnpostedFlipMask & (LONG)(1UL << SourceId)) != 0L && hp->Valid)
                       ? TRUE
                       : FALSE;
    repPhys = flipUnposted
                  ? hp->PrimarySegOffset
                  : src->CurrentPrimarySegOffset;
    repMpoMode = flipUnposted
                     ? hp->MpoFlipMode
                     : src->MpoFlipMode;

    Ext->PendingVsyncPhys[TargetId] = repPhys;
    Ext->PendingVsyncQpc[TargetId]  = 0ULL; /* Resolved from PendingVsyncCntpct in DxgkNotifyDpc */
    WriteNoFence64(&Ext->PendingVsyncCntpct[TargetId], (LONG64)NowCntpct);
    if (repMpoMode) {
        ULONG n = 0UL;
        for (ULONG l = 0UL; l < VC7_MPO_MAX_PLANES; l++) {
            BOOLEAN seen = flipUnposted
                               ? hp->LayerSeen[l]
                               : (src->MpoLayerSeen[l] || src->MpoPlanes[l].Enabled);
            if (seen) {
                Ext->PendingMpoVsyncInfo[TargetId][n].LayerIndex  = l;
                Ext->PendingMpoVsyncInfo[TargetId][n].PresentId   =
                    flipUnposted ? hp->PresentId[l]
                                 : src->MpoLastPresentId[l];
                Ext->PendingMpoVsyncInfo[TargetId][n].Flags.Value = 0U;
                n++;
            }
        }
        if (n == 0UL) {
            Ext->PendingMpoVsyncInfo[TargetId][0].LayerIndex  = 0UL;
            Ext->PendingMpoVsyncInfo[TargetId][0].PresentId   =
                flipUnposted ? hp->PresentId[0]
                             : src->MpoLastPresentId[0];
            Ext->PendingMpoVsyncInfo[TargetId][0].Flags.Value = 0U;
            n = 1UL;
        }
        Ext->PendingMpoVsyncCount[TargetId] = n;
        Ext->PendingVsyncUseMpo2[TargetId]  = TRUE;
    } else {
        Ext->PendingVsyncUseMpo2[TargetId] = FALSE;
    }

    return (TargetId == 0UL) ? VC7_NOTIFY_PEND_VSYNC0 : VC7_NOTIFY_PEND_VSYNC1;
}

static VOID
Vc7UpdateTargetVsyncClockIsr(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONG TargetId,
    _In_ ULONGLONG NowQpc
)
{
    ULONGLONG prev    = Ext->PvLastVsyncQpc[TargetId];
    ULONGLONG rawPrev = Ext->PvRawVsyncQpc[TargetId];
    ULONGLONG period  = Ext->PvPeriodEstQpc[TargetId];

    Ext->PvRawVsyncQpc[TargetId] = NowQpc;
    if (rawPrev != 0ULL && NowQpc > rawPrev) {
        ULONGLONG delta = NowQpc - rawPrev;
        if (delta >= Ext->PvPeriodMinQpc && delta <= Ext->PvPeriodMaxQpc) {
            if (period == 0ULL) {
                period = delta;
            } else {
                ULONGLONG diff = (delta > period) ? (delta - period) : (period - delta);
                if (diff <= (period >> 3)) {
                    period = ((period * 15ULL) + delta + 8ULL) >> 4;
                }
            }
            Ext->PvPeriodEstQpc[TargetId] = period;
        }
    }
    if (prev != 0ULL && period > 0ULL && NowQpc > prev &&
        (NowQpc - prev) <= (period + (period >> 2))) {
        ULONGLONG gridNext = prev + period;
        if (NowQpc <= gridNext) {
            Ext->PvLastVsyncQpc[TargetId] = NowQpc;
        } else {
            Ext->PvLastVsyncQpc[TargetId] = gridNext + ((NowQpc - gridNext) >> 5);
        }
    } else {
        Ext->PvLastVsyncQpc[TargetId] = NowQpc;
    }
    (VOID)InterlockedIncrement64(&Ext->VsyncCount[TargetId]);
}

_Success_(return != FALSE)
_On_failure_(_Post_satisfies_(*OutHasNotify == FALSE && *OutQueueNotifyDpc == FALSE))
static BOOLEAN
Vc7PollDispEofVsyncIsr(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONGLONG NowQpc,
    _When_(*OutHasNotify != FALSE, _Out_) DXGKARGCB_NOTIFY_INTERRUPT_DATA *OutNotify,
    _Out_ PBOOLEAN OutHasNotify,
    _Out_ PBOOLEAN OutQueueNotifyDpc
)
{
    ULONG unmasked;
    ULONG stat;
    ULONG targetId;

    *OutHasNotify      = FALSE;
    *OutQueueNotifyDpc = FALSE;

    unmasked = (ULONG)ReadNoFence(&Ext->DispEofUnmaskedBits) & VC7_DISP_IRQ_HVS_EOF_MASK;
    if (unmasked == 0UL || Ext->Mmio[Vc7MmioDispIntc].Virt == NULL) {
        return FALSE;
    }

    __prefetch((const void *)&Ext->PendingNotifyFlags);
    __prefetch((const void *)&Ext->TargetHwPosted[0]);
    __prefetch((const void *)&Ext->PendingMpoVsyncInfo[0][0]);
    __prefetch((const void *)&Ext->Sources[0]);

    /* Single 0.35 us 648 MHz HVS AXI read covers both ch0-eof (bit 2) and ch1-eof (bit 9) */
    stat = Vc7MmioRead32NoFence(Ext, Vc7MmioDispIntc, L2_2711_CPU_STATUS) & unmasked;
    if (stat == 0UL) {
        return FALSE;
    }

    if (Ext->FullWddmMode && Ext->Node0Ready) {
        BOOLEAN hit0         = ((stat & VC7_DISP_IRQ_HVS_CH0_EOF) != 0UL) ? TRUE : FALSE;
        BOOLEAN hit1         = ((stat & VC7_DISP_IRQ_HVS_CH1_EOF) != 0UL) ? TRUE : FALSE;
        BOOLEAN cloneFanout1 = (hit0 && Ext->PvCloneFollower[1]) ? TRUE : FALSE;
        LONG vsMask          = 0L;

        Vc7MmioWrite32NoFence(Ext, Vc7MmioDispIntc, L2_2711_CPU_CLEAR, stat);

        if (hit0) {
            Vc7UpdateTargetVsyncClockIsr(Ext, 0UL, NowQpc);
        }
        if (cloneFanout1) {
            Ext->PvRawVsyncQpc[1]  = NowQpc;
            Ext->PvLastVsyncQpc[1] = Ext->PvLastVsyncQpc[0];
            Ext->PvPeriodEstQpc[1] = Ext->PvPeriodEstQpc[0];
            (VOID)InterlockedIncrement64(&Ext->VsyncCount[1]);
        } else if (hit1) {
            Vc7UpdateTargetVsyncClockIsr(Ext, 1UL, NowQpc);
        }

        if (Ext->OsVsyncInterruptEnabled) {
            LONG unpostedMask = ReadNoFence(&Ext->PendingHvsFlipMask);
            ULONG mask0       = Ext->Sources[0].AttachedTargetMask;
            ULONG mask1       = Ext->Sources[1].AttachedTargetMask;
            if (hit0 && Ext->DesiredPvVsync[0]) {
                ULONG sid0 = ((mask0 & 1UL) != 0UL)
                                 ? 0UL
                                 : (((mask1 & 1UL) != 0UL) ? 1UL : VC7_MAX_DISPLAY_TARGETS);
                if (sid0 < VC7_MAX_DISPLAY_TARGETS) {
                    vsMask |= Vc7StagePendingVsyncTarget(Ext, 0UL, sid0, unpostedMask, NowQpc);
                }
            }
            if ((hit1 || cloneFanout1) && Ext->DesiredPvVsync[1]) {
                ULONG sid1 = ((mask0 & 2UL) != 0UL)
                                 ? 0UL
                                 : (((mask1 & 2UL) != 0UL) ? 1UL : VC7_MAX_DISPLAY_TARGETS);
                if (sid1 < VC7_MAX_DISPLAY_TARGETS) {
                    vsMask |= Vc7StagePendingVsyncTarget(Ext, 1UL, sid1, unpostedMask, NowQpc);
                }
            }
        }

        __dmb(_ARM64_BARRIER_ISHST);
        if (vsMask != 0L) {
            (VOID)InterlockedOr(&Ext->PendingNotifyFlags, vsMask);
            *OutQueueNotifyDpc = TRUE;
        }
        return TRUE;
    }

    targetId = ((stat & VC7_DISP_IRQ_HVS_CH0_EOF) != 0UL) ? 0UL : 1UL;
    Vc7MmioWrite32NoFence(
        Ext,
        Vc7MmioDispIntc,
        L2_2711_CPU_CLEAR,
        (targetId == 0UL) ? VC7_DISP_IRQ_HVS_CH0_EOF : VC7_DISP_IRQ_HVS_CH1_EOF
    );
    Vc7UpdateTargetVsyncClockIsr(Ext, targetId, NowQpc);
    __dmb(_ARM64_BARRIER_ISHST);

    if (Ext->FullWddmMode) {
        ULONGLONG vsyncOsQpc;
        ULONG sid = 0UL;
        if ((Ext->Sources[0].AttachedTargetMask & (1UL << targetId)) != 0) {
            sid = 0UL;
        } else if ((Ext->Sources[1].AttachedTargetMask & (1UL << targetId)) != 0) {
            sid = 1UL;
        } else {
            return TRUE;
        }
        if (!Ext->OsVsyncInterruptEnabled || !Ext->DesiredPvVsync[targetId]) {
            return TRUE;
        }
        vsyncOsQpc = (ULONGLONG)KeQueryPerformanceCounter(NULL).QuadPart;
        {
            const VC7_VSYNC_HW_POSTED *hp = &Ext->TargetHwPosted[targetId];
            BOOLEAN flipUnposted = ((InterlockedCompareExchange(&Ext->PendingHvsFlipMask, 0L, 0L) &
                                     (LONG)(1UL << sid)) != 0L &&
                                    hp->Valid)
                                       ? TRUE
                                       : FALSE;
            PHYSICAL_ADDRESS repPhys = flipUnposted
                                           ? hp->PrimarySegOffset
                                           : Ext->Sources[sid].CurrentPrimarySegOffset;
            BOOLEAN repMpoMode = flipUnposted
                                     ? hp->MpoFlipMode
                                     : Ext->Sources[sid].MpoFlipMode;

            RtlZeroMemory(OutNotify, sizeof(*OutNotify));
            if (repMpoMode) {
                ULONG n = 0UL;
                for (ULONG l = 0UL; l < VC7_MPO_MAX_PLANES; l++) {
                    BOOLEAN seen = flipUnposted
                                       ? hp->LayerSeen[l]
                                       : (Ext->Sources[sid].MpoLayerSeen[l] ||
                                          Ext->Sources[sid].MpoPlanes[l].Enabled);
                    if (seen) {
                        Ext->PendingMpoVsyncInfo[targetId][n].LayerIndex  = l;
                        Ext->PendingMpoVsyncInfo[targetId][n].PresentId   =
                            flipUnposted ? hp->PresentId[l]
                                         : Ext->Sources[sid].MpoLastPresentId[l];
                        Ext->PendingMpoVsyncInfo[targetId][n].Flags.Value = 0U;
                        n++;
                    }
                }
                if (n == 0UL) {
                    Ext->PendingMpoVsyncInfo[targetId][0].LayerIndex  = 0UL;
                    Ext->PendingMpoVsyncInfo[targetId][0].PresentId   =
                        flipUnposted ? hp->PresentId[0]
                                     : Ext->Sources[sid].MpoLastPresentId[0];
                    Ext->PendingMpoVsyncInfo[targetId][0].Flags.Value = 0U;
                    n = 1UL;
                }
                OutNotify->InterruptType = DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2;
                OutNotify->CrtcVsyncWithMultiPlaneOverlay2.VidPnTargetId = targetId;
                OutNotify->CrtcVsyncWithMultiPlaneOverlay2.PhysicalAdapterMask = 1UL;
                OutNotify->CrtcVsyncWithMultiPlaneOverlay2.MultiPlaneOverlayVsyncInfoCount = n;
                OutNotify->CrtcVsyncWithMultiPlaneOverlay2.pMultiPlaneOverlayVsyncInfo =
                    &Ext->PendingMpoVsyncInfo[targetId][0];
                OutNotify->CrtcVsyncWithMultiPlaneOverlay2.GpuFrequency =
                    (Ext->QpcFrequency > 0ULL) ? Ext->QpcFrequency : 54000000ULL;
                OutNotify->CrtcVsyncWithMultiPlaneOverlay2.GpuClockCounter = vsyncOsQpc;
                OutNotify->Flags.ValidPhysicalAdapterMask = 1U;
            } else {
                OutNotify->InterruptType                  = DXGK_INTERRUPT_CRTC_VSYNC;
                OutNotify->CrtcVsync.VidPnTargetId        = targetId;
                OutNotify->CrtcVsync.PhysicalAddress      = repPhys;
                OutNotify->CrtcVsync.PhysicalAdapterMask  = 1UL;
                OutNotify->Flags.ValidPhysicalAdapterMask = 1U;
            }
        }
    } else {
        RtlZeroMemory(OutNotify, sizeof(*OutNotify));
        OutNotify->InterruptType                  = DXGK_INTERRUPT_DISPLAYONLY_VSYNC;
        OutNotify->DisplayOnlyVsync.VidPnTargetId = targetId;
    }
    *OutHasNotify = TRUE;
    return TRUE;
}

static BOOLEAN
Vc7PollAonHpdIsr(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _Out_ PBOOLEAN OutQueueHpdDpc
)
{
    ULONG unmasked;
    ULONG aonStat;

    *OutQueueHpdDpc = FALSE;

    if (!Ext->HpdIrqEnabled ||
        InterlockedCompareExchange(&Ext->PendingHpdWork, 0, 0) != 0) {
        return FALSE;
    }

    unmasked = (ULONG)InterlockedCompareExchange(&Ext->AonHpdUnmaskedBits, 0L, 0L) &
               VC7_AON_IRQ_HPD_MASK;
    if (unmasked == 0UL) {
        return FALSE;
    }

    aonStat = Vc7MmioRead32NoFence(Ext, Vc7MmioAonIntc, L2_2711_CPU_STATUS) & unmasked;
    if (aonStat == 0UL) {
        return FALSE;
    }

    /* Level-sensitive L2 INTC: masking alone deasserts GIC 271 immediately; Vc7AonSetHpdInterrupt
     * clears L2_2711_CPU_CLEAR at PASSIVE_LEVEL before re-arming, saving a second 27 MHz APB write. */
    Vc7MmioWrite32NoFence(Ext, Vc7MmioAonIntc, L2_2711_CPU_MASK_SET, aonStat);
    (VOID)InterlockedAnd(&Ext->AonHpdUnmaskedBits, ~(LONG)aonStat);
    (VOID)InterlockedOr(&Ext->PendingHpdWork, (LONG)aonStat);
    *OutQueueHpdDpc = TRUE;
    return TRUE;
}

_Use_decl_annotations_
BOOLEAN
Vc7InterruptRoutine(
    VOID *MiniportDeviceContext,
    ULONG MessageNumber
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)MiniportDeviceContext;
    BOOLEAN handled = FALSE;
    BOOLEAN hasDxgkNotify = FALSE;
    BOOLEAN queueNotifyDpc = FALSE;
    BOOLEAN queueNode0Dpc = FALSE;
    BOOLEAN queueNode1Dpc = FALSE;
    BOOLEAN queueHpdDpc = FALSE;
    DXGKARGCB_NOTIFY_INTERRUPT_DATA notify;
    ULONGLONG prevDaif;
    ULONGLONG nowQpc;
    ULONGLONG cntStart;
    ULONGLONG cntEnd;
    if (ext == NULL || !ext->Started) {
        return FALSE;
    }

    /* Mask DAIF.I across the ~2.5 us pure 648 MHz AXI register poll block (zero OS calls)
     * so higher-DIRQL RP1 PCIe XHCI / clock ISRs cannot preempt mid-poll and inflate cntEnd. */
    prevDaif = (ULONGLONG)_ReadStatusReg(ARM64_SYSREG(3, 3, 4, 2, 1));
    _disable();
    __isb(_ARM64_BARRIER_SY);
    cntStart = Vc7ReadCntpct();
    nowQpc   = cntStart;

    {
        BOOLEAN polledCore = FALSE;
        BOOLEAN polledHub  = FALSE;
        BOOLEAN polledHevc = FALSE;

        /* 0. Direct O(1) dispatch by non-zero WDDM interrupt resource index when provided */
        if (ext->FullWddmMode) {
            if (MessageNumber == (ULONG)Vc7IrqV3dCore0 && ext->Node0Ready) {
                BOOLEAN n0QueueDpc = FALSE;
                polledCore = TRUE;
                if (Vc7Node0HandleCoreInterrupt(ext, &n0QueueDpc)) {
                    handled       = TRUE;
                    queueNode0Dpc = n0QueueDpc;
                }
            } else if (MessageNumber == (ULONG)Vc7IrqV3dHub && ext->Node0Ready) {
                BOOLEAN n0QueueDpc = FALSE;
                polledHub = TRUE;
                if (Vc7Node0HandleHubInterrupt(ext, &n0QueueDpc)) {
                    handled       = TRUE;
                    queueNode0Dpc = n0QueueDpc;
                }
            } else if (MessageNumber == (ULONG)Vc7IrqHevc && ext->Node1Ready && ext->HevcIrqsEnabled) {
                BOOLEAN n1QueueDpc = FALSE;
                polledHevc = TRUE;
                if (Vc7Node1HandleInterrupt(ext, &n1QueueDpc)) {
                    handled       = TRUE;
                    queueNode1Dpc = n1QueueDpc;
                }
            }
        }

        /* 1. Check all fast 500-960 MHz AXI engine interrupt status registers (~0.35-2.0 us each) */
        if (!handled && ext->FullWddmMode) {
            if (ext->Node0Ready && !polledCore) {
                BOOLEAN n0QueueDpc = FALSE;
                polledCore = TRUE;
                if (Vc7Node0HandleCoreInterrupt(ext, &n0QueueDpc)) {
                    handled       = TRUE;
                    queueNode0Dpc = n0QueueDpc;
                }
            }
            if (!handled && ext->Node0Ready && !polledHub) {
                BOOLEAN n0QueueDpc = FALSE;
                polledHub = TRUE;
                if (Vc7Node0HandleHubInterrupt(ext, &n0QueueDpc)) {
                    handled       = TRUE;
                    queueNode0Dpc = n0QueueDpc;
                }
            }
            if (!handled && ext->Node1Ready && ext->HevcIrqsEnabled && !polledHevc) {
                BOOLEAN n1QueueDpc = FALSE;
                polledHevc = TRUE;
                if (Vc7Node1HandleInterrupt(ext, &n1QueueDpc)) {
                    handled       = TRUE;
                    queueNode1Dpc = n1QueueDpc;
                }
            }
        }

        /* 2. Poll 648 MHz HVS6 DISP_INTC EOF (~0.35 us single AXI read for ch0-eof & ch1-eof;
         *    27 MHz PV0/PV1 APB registers stay permanently masked and are never touched at DIRQL) */
        if (!handled && MessageNumber != (ULONG)Vc7IrqAonL2) {
            if (Vc7PollDispEofVsyncIsr(ext, nowQpc, &notify, &hasDxgkNotify, &queueNotifyDpc)) {
                handled = TRUE;
            }
        }
    }

    cntEnd = Vc7ReadCntpct();
    if ((prevDaif & 0x80ULL) == 0ULL) {
        _enable();
    }

    /* 3. Rare 27 MHz AON APB HPD check runs with entry DAIF.I restored when no AXI source asserted */
    if (!handled) {
        if (Vc7PollAonHpdIsr(ext, &queueHpdDpc)) {
            handled = TRUE;
            cntEnd  = Vc7ReadCntpct();
        }
    }

    if (handled) {
        ULONG curCpu = KeGetCurrentProcessorNumberEx(NULL);
        if (curCpu < 8UL) {
            LONG cpuBit = (LONG)(1UL << curCpu);
            if ((ReadNoFence(&ext->IsrCpuMask) & cpuBit) == 0L) {
                (VOID)InterlockedOr(&ext->IsrCpuMask, cpuBit);
            }
        }
        (VOID)InterlockedIncrement64(&ext->IsrCount);
        if (ext->QpcFrequency > 0ULL && cntEnd >= cntStart) {
            ULONGLONG deltaTicks = cntEnd - cntStart;
            LONG us = (LONG)((deltaTicks * 1000000ULL) / ext->QpcFrequency);
            (VOID)InterlockedExchangeAdd64(&ext->TotalIsrTicks, (LONGLONG)deltaTicks);
            if (us > 15L) {
                (VOID)InterlockedIncrement(&ext->IsrOver15UsCount);
            }
            /* Filter isolated single-IRQ EL2 VBS (hvax64.exe) physical-GIC VM-exit steal-time
             * outliers while recording any sub-15 us peak immediately and any sustained >= 15 us
             * hardware ISR regression on 2 consecutive samples. */
            if (us < 15L) {
                (VOID)InterlockedExchange(&ext->PrevIsrHighSample, 0L);
                Vc7AtomicMaxLong(&ext->MaxIsrTimeUs, us);
            } else if (InterlockedExchange(&ext->PrevIsrHighSample, 1L) != 0L) {
                Vc7AtomicMaxLong(&ext->MaxIsrTimeUs, us);
            }
        }
    }

    if (queueNode0Dpc) {
        if (InterlockedCompareExchange(&ext->InDxgkDpc, 0L, 0L) != 0L) {
            (VOID)InterlockedExchange(&ext->DeferNode0Kick, 1L);
            if (InterlockedCompareExchange(&ext->InDxgkDpc, 0L, 0L) == 0L &&
                InterlockedExchange(&ext->DeferNode0Kick, 0L) != 0L) {
                (VOID)KeInsertQueueDpc(&ext->Node0Dpc, NULL, NULL);
            }
        } else {
            (VOID)KeInsertQueueDpc(&ext->Node0Dpc, NULL, NULL);
        }
    }
    if (queueNode1Dpc) {
        if (InterlockedCompareExchange(&ext->InDxgkDpc, 0L, 0L) != 0L) {
            (VOID)InterlockedExchange(&ext->DeferNode1Kick, 1L);
            if (InterlockedCompareExchange(&ext->InDxgkDpc, 0L, 0L) == 0L &&
                InterlockedExchange(&ext->DeferNode1Kick, 0L) != 0L) {
                (VOID)KeInsertQueueDpc(&ext->Node1Dpc, NULL, NULL);
            }
        } else {
            (VOID)KeInsertQueueDpc(&ext->Node1Dpc, NULL, NULL);
        }
    }
    if (queueNotifyDpc &&
        InterlockedCompareExchange(&ext->InDxgkDpc, 0L, 0L) == 0L) {
        (VOID)KeInsertQueueDpc(&ext->DxgkNotifyDpc, NULL, NULL);
    }
    if (queueHpdDpc) {
        (VOID)KeInsertQueueDpc(&ext->HpdDpc, NULL, NULL);
    }
    if (hasDxgkNotify) {
        (VOID)InterlockedExchange(&ext->DxgkDpcPending, 1L);
        ext->DxgkInterface.DxgkCbNotifyInterrupt(ext->DxgkDeviceHandle, &notify);
        ext->DxgkInterface.DxgkCbQueueDpc(ext->DxgkDeviceHandle);
    }

    return handled;
}

_Function_class_DXGK_(DXGKDDI_DPC_ROUTINE)
_IRQL_requires_DXGK_(DISPATCH_LEVEL)
VOID
Vc7DpcRoutine(
    IN_CONST_PVOID MiniportDeviceContext
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)MiniportDeviceContext;
    ULONGLONG cntStart, cntEnd;
    if (ext == NULL || !ext->Started) {
        if (ext != NULL) {
            (VOID)InterlockedExchange(&ext->DxgkDpcPending, 0L);
            (VOID)InterlockedExchange(&ext->DeferNode0Kick, 0L);
        }
        return;
    }

    (VOID)InterlockedIncrement(&ext->InDxgkDpc);
    __prefetch((const void *)&ext->Node0Lock);
    __prefetch((const void *)&ext->Node0Tail);
    __prefetch((const void *)&ext->Sources[0]);
    __prefetch((const void *)&ext->Sources[0].MpoPlanes[0]);
    __prefetch((const void *)&ext->Sources[0].MpoPlanes[1]);
    __prefetch((const void *)&ext->Sources[0].MpoLastPresentId[0]);
    for (ULONG ma = 0UL; ma < VC7_RECENT_CTX_SLOTS; ma++) {
        const void *mAlloc = (const void *)ext->RecentMpoAlloc[ma];
        if (mAlloc != NULL) {
            __prefetch(mAlloc);
        }
    }
    if (ext->Node0Ring != NULL) {
        __prefetch((const void *)&ext->Node0Ring[ext->Node0Tail % VC7_NODE0_RING_SIZE]);
    }
    if (ext->HevcContextCount > 0L && ext->Node1Ring != NULL) {
        ULONG n1Tail = ext->Node1Tail;
        const UCHAR *n1Slot0 = (const UCHAR *)&ext->Node1Ring[n1Tail % VC7_NODE1_RING_SIZE];
        const UCHAR *n1Slot1 = (const UCHAR *)&ext->Node1Ring[(n1Tail + 1UL) % VC7_NODE1_RING_SIZE];
        __prefetch((const void *)&ext->Node1Lock);
        __prefetch((const void *)&ext->Node1Tail);
        __prefetch((const void *)n1Slot0);
        __prefetch((const void *)(n1Slot0 + 64));
        __prefetch((const void *)(n1Slot0 + 128));
        __prefetch((const void *)n1Slot1);
        __prefetch((const void *)(n1Slot1 + 64));
        __prefetch((const void *)(n1Slot1 + 128));
    }
    __isb(_ARM64_BARRIER_SY);
    cntStart = Vc7ReadCntpct();
    ext->DxgkInterface.DxgkCbNotifyDpc(ext->DxgkDeviceHandle);

    cntEnd = Vc7ReadCntpct();
    (VOID)InterlockedIncrement64(&ext->DpcCount);
    if (ext->QpcFrequency > 0ULL && cntEnd >= cntStart) {
        LONG us = (LONG)(((cntEnd - cntStart) * 1000000ULL) / ext->QpcFrequency);
        Vc7AtomicMaxLong(&ext->MaxDpcTimeUs, us);
    }

    {
        /* Clear DxgkDpcPending BEFORE InDxgkDpc so any peer CPU that observes InDxgkDpc == 0
         * and queues DxgkNotifyDpc never bounces off a stale DxgkDpcPending == 1L. */
        LONG remDpc;
        (VOID)InterlockedExchange(&ext->DxgkDpcPending, 0L);
        remDpc = InterlockedDecrement(&ext->InDxgkDpc);
        if (remDpc == 0L) {
            if (InterlockedCompareExchange(&ext->PendingHvsFlipMask, 0L, 0L) != 0L ||
                InterlockedCompareExchange(&ext->PendingPvIrqSync, 0L, 0L) != 0L) {
                (VOID)KeInsertQueueDpc(&ext->HvsFlipDpc, NULL, NULL);
            }
            if (InterlockedExchange(&ext->DeferNode0Kick, 0L) != 0L && ext->Node0Ready) {
                (VOID)KeInsertQueueDpc(&ext->Node0Dpc, NULL, NULL);
            }
            if (InterlockedExchange(&ext->DeferNode1Kick, 0L) != 0L && ext->Node1Ready) {
                (VOID)KeInsertQueueDpc(&ext->Node1Dpc, NULL, NULL);
            }
        }
        if (ext->FullWddmMode && ext->Node0Ready &&
            InterlockedCompareExchange(&ext->PendingNotifyFlags, 0L, 0L) != 0L) {
            (VOID)KeInsertQueueDpc(&ext->DxgkNotifyDpc, NULL, NULL);
        }
    }
}

_Use_decl_annotations_
NTSTATUS
Vc7QueryChildRelations(
    VOID *MiniportDeviceContext,
    PDXGK_CHILD_DESCRIPTOR ChildRelations,
    ULONG ChildRelationsSize
)
{
    UNREFERENCED_PARAMETER(MiniportDeviceContext);
    ULONG count;

    if (ChildRelations == NULL ||
        ChildRelationsSize < (sizeof(DXGK_CHILD_DESCRIPTOR) * (VC7_MAX_DISPLAY_TARGETS + 1UL))) {
        return STATUS_BUFFER_TOO_SMALL;
    }

    count = ChildRelationsSize / sizeof(DXGK_CHILD_DESCRIPTOR);
    RtlZeroMemory(ChildRelations, ChildRelationsSize);

    for (ULONG i = 0; i < VC7_MAX_DISPLAY_TARGETS && i < count; i++) {
        ChildRelations[i].ChildDeviceType = TypeVideoOutput;
        ChildRelations[i].ChildCapabilities.Type.VideoOutput.InterfaceTechnology           = D3DKMDT_VOT_HDMI;
        ChildRelations[i].ChildCapabilities.Type.VideoOutput.MonitorOrientationAwareness = D3DKMDT_MOA_NONE;
        ChildRelations[i].ChildCapabilities.Type.VideoOutput.SupportsSdtvModes             = FALSE;
        ChildRelations[i].ChildCapabilities.HpdAwareness = HpdAwarenessInterruptible;
        ChildRelations[i].AcpiUid  = i;
        ChildRelations[i].ChildUid = i;
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Vc7QueryChildStatus(
    VOID *MiniportDeviceContext,
    PDXGK_CHILD_STATUS ChildStatus,
    BOOLEAN NonDestructiveOnly
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)MiniportDeviceContext;
    if (ext == NULL || ChildStatus == NULL || ChildStatus->ChildUid >= VC7_MAX_DISPLAY_TARGETS) {
        return STATUS_INVALID_PARAMETER;
    }

    if (ChildStatus->Type == StatusConnection) {
        if (!NonDestructiveOnly && ext->Started) {
            Vc7AcquireModeLock(ext);
            if (ext->Started && !ext->Removing) {
                Vc7HdmiProbeAllTargets(ext, TRUE);
            }
            Vc7ReleaseModeLock(ext);
        }
        ChildStatus->HotPlug.Connected = ext->Targets[ChildStatus->ChildUid].Connected;
        return STATUS_SUCCESS;
    }
    if (ChildStatus->Type == StatusRotation) {
        ChildStatus->Rotation.Angle = 0;
        return STATUS_SUCCESS;
    }
    return STATUS_NOT_SUPPORTED;
}

_Use_decl_annotations_
NTSTATUS
Vc7QueryDeviceDescriptor(
    VOID *MiniportDeviceContext,
    ULONG ChildUid,
    PDXGK_DEVICE_DESCRIPTOR DeviceDescriptor
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)MiniportDeviceContext;
    PVC7_TARGET_STATE tgt;
    ULONG offset;

    if (ext == NULL || ChildUid >= VC7_MAX_DISPLAY_TARGETS || DeviceDescriptor == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    tgt = &ext->Targets[ChildUid];
    if (!tgt->Connected || !tgt->HasMonitorEdid || tgt->EdidSize < VC7_EDID_BLOCK_SIZE) {
        return STATUS_MONITOR_NO_MORE_DESCRIPTOR_DATA;
    }

    offset = DeviceDescriptor->DescriptorOffset;
    if (offset >= tgt->EdidSize) {
        return STATUS_MONITOR_NO_MORE_DESCRIPTOR_DATA;
    }

    {
        ULONG avail = tgt->EdidSize - offset;
        ULONG copyLen = min(avail, DeviceDescriptor->DescriptorLength);
        if (copyLen == 0 || DeviceDescriptor->DescriptorBuffer == NULL) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlCopyMemory(DeviceDescriptor->DescriptorBuffer, &tgt->EdidRaw[offset], copyLen);
        DeviceDescriptor->DescriptorLength = copyLen;
    }

    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Vc7SetPowerState(
    VOID *MiniportDeviceContext,
    ULONG DeviceUid,
    DEVICE_POWER_STATE DevicePowerState,
    POWER_ACTION ActionType
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)MiniportDeviceContext;
    UNREFERENCED_PARAMETER(ActionType);

    if (ext == NULL || !ext->Started) {
        return STATUS_SUCCESS;
    }

    if (DeviceUid < VC7_MAX_DISPLAY_TARGETS) {
        Vc7AcquireModeLock(ext);
        if (DevicePowerState == PowerDeviceD0) {
            if (ext->Targets[DeviceUid].DpmsOff && ext->Targets[DeviceUid].ActiveTiming.HActive > 0) {
                ULONG sid = ((ext->Sources[0].AttachedTargetMask & (1UL << DeviceUid)) != 0)
                                ? 0UL
                                : (((ext->Sources[1].AttachedTargetMask & (1UL << DeviceUid)) != 0) ? 1UL : VC7_MAX_DISPLAY_TARGETS);
                if (sid < VC7_MAX_DISPLAY_TARGETS && ext->Sources[sid].Active) {
                    if (ext->Targets[DeviceUid].Connected && !ext->Targets[DeviceUid].VirtualConnected) {
                        (VOID)Vc7HdmiEnableMode(ext, DeviceUid, sid, &ext->Targets[DeviceUid].ActiveTiming);
                    } else {
                        Vc7EnableVirtualTargetMode(ext, DeviceUid, sid, &ext->Targets[DeviceUid].ActiveTiming);
                    }
                }
            }
            ext->Targets[DeviceUid].DpmsOff = FALSE;
        } else {
            Vc7HdmiDisableOutput(ext, DeviceUid, TRUE);
            ext->Targets[DeviceUid].DpmsOff = TRUE;
        }
        Vc7SyncVsyncHwAndTimer(ext);
        Vc7ReleaseModeLock(ext);
        if (DevicePowerState != PowerDeviceD0) {
            Vc7HdmiAudioNotifyPortEvent(ext, Vc7AudioEventModeOrDpmsChanged, DeviceUid);
        }
    } else if (DeviceUid == DISPLAY_ADAPTER_HW_ID) {
        ULONG d3NotifyMask = 0UL;
        if (DevicePowerState != PowerDeviceD0) {
            Vc7GpuClkSuspend(ext);
        }
        Vc7AcquireModeLock(ext);
        if (DevicePowerState == PowerDeviceD0) {
            for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
                if (ext->Targets[t].DpmsOff && ext->Targets[t].ActiveTiming.HActive > 0) {
                    ULONG sid = ((ext->Sources[0].AttachedTargetMask & (1UL << t)) != 0)
                                    ? 0UL
                                    : (((ext->Sources[1].AttachedTargetMask & (1UL << t)) != 0) ? 1UL : VC7_MAX_DISPLAY_TARGETS);
                    if (sid < VC7_MAX_DISPLAY_TARGETS && ext->Sources[sid].Active) {
                        if (ext->Targets[t].Connected && !ext->Targets[t].VirtualConnected) {
                            (VOID)Vc7HdmiEnableMode(ext, t, sid, &ext->Targets[t].ActiveTiming);
                        } else {
                            Vc7EnableVirtualTargetMode(ext, t, sid, &ext->Targets[t].ActiveTiming);
                        }
                    }
                    ext->Targets[t].DpmsOff = FALSE;
                }
            }
        } else {
            for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
                if (ext->Targets[t].PoweredOn || ext->Targets[t].VirtualConnected ||
                    ((ext->Sources[0].AttachedTargetMask | ext->Sources[1].AttachedTargetMask) & (1UL << t)) != 0UL) {
                    Vc7HdmiDisableOutput(ext, t, TRUE);
                    ext->Targets[t].DpmsOff = TRUE;
                    d3NotifyMask |= (1UL << t);
                }
            }
        }
        Vc7SyncVsyncHwAndTimer(ext);
        Vc7ReleaseModeLock(ext);
        if (DevicePowerState == PowerDeviceD0) {
            Vc7GpuClkResume(ext);
        }
        for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
            if ((d3NotifyMask & (1UL << t)) != 0UL) {
                Vc7HdmiAudioNotifyPortEvent(ext, Vc7AudioEventModeOrDpmsChanged, t);
            }
        }
    }

    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Vc7NotifyAcpiEvent(
    VOID *MiniportDeviceContext,
    DXGK_EVENT_TYPE EventType,
    ULONG Event,
    PVOID Argument,
    PULONG AcpiFlags
)
{
    UNREFERENCED_PARAMETER(MiniportDeviceContext);
    UNREFERENCED_PARAMETER(EventType);
    UNREFERENCED_PARAMETER(Event);
    UNREFERENCED_PARAMETER(Argument);
    UNREFERENCED_PARAMETER(AcpiFlags);
    return STATUS_SUCCESS;
}

_Function_class_DXGK_(DXGKDDI_RESET_DEVICE)
_IRQL_requires_DXGK_(PASSIVE_LEVEL)
VOID
Vc7ResetDevice(
    IN_CONST_PVOID MiniportDeviceContext
)
{
    UNREFERENCED_PARAMETER(MiniportDeviceContext);
}

_Function_class_DXGK_(DXGKDDI_UNLOAD)
_IRQL_requires_DXGK_(PASSIVE_LEVEL)
VOID
Vc7Unload(
    VOID
)
{
}

_Use_decl_annotations_
NTSTATUS
Vc7QueryInterface(
    VOID *MiniportDeviceContext,
    PQUERY_INTERFACE QueryInterface
)
{
    UNREFERENCED_PARAMETER(MiniportDeviceContext);
    UNREFERENCED_PARAMETER(QueryInterface);
    return STATUS_NOT_SUPPORTED;
}

_Function_class_DXGK_(DXGKDDI_CONTROL_ETW_LOGGING)
_IRQL_requires_DXGK_(PASSIVE_LEVEL)
VOID
Vc7ControlEtwLogging(
    IN_BOOLEAN Enable,
    IN_ULONG Flags,
    IN_UCHAR Level
)
{
    UNREFERENCED_PARAMETER(Enable);
    UNREFERENCED_PARAMETER(Flags);
    UNREFERENCED_PARAMETER(Level);
}

_Use_decl_annotations_
static NTSTATUS
Vc7QueryAdapterInfoM1(
    VOID *MiniportDeviceContext,
    CONST DXGKARG_QUERYADAPTERINFO *pQueryAdapterInfo
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)MiniportDeviceContext;
    UNREFERENCED_PARAMETER(ext);
    if (pQueryAdapterInfo == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    if (pQueryAdapterInfo->Type == DXGKQAITYPE_DRIVERCAPS) {
        DXGK_DRIVERCAPS *caps = (DXGK_DRIVERCAPS *)pQueryAdapterInfo->pOutputData;
        if (caps == NULL || pQueryAdapterInfo->OutputDataSize < sizeof(DXGK_DRIVERCAPS)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        RtlZeroMemory(caps, pQueryAdapterInfo->OutputDataSize);
        caps->HighestAcceptableAddress.QuadPart = 0xFFFFFFFFFFULL;
        caps->WDDMVersion                        = DXGKDDI_WDDMv1_2;
        caps->SupportNonVGA                      = TRUE;
        caps->SupportSmoothRotation              = TRUE;
        caps->SupportPerEngineTDR                = FALSE;
        /* M1.3: HVS6 Plane 1 hardware cursor (256x256 premultiplied ARGB / Monochrome; MaskedColor falls back cleanly) */
        caps->MaxPointerWidth                    = VC7_CURSOR_MAX_DIM;
        caps->MaxPointerHeight                   = VC7_CURSOR_MAX_DIM;
        caps->PointerCaps.Monochrome             = 1;
        caps->PointerCaps.Color                  = 1;
        caps->PointerCaps.MaskedColor            = 0;
        return STATUS_SUCCESS;
    }

    return STATUS_NOT_SUPPORTED;
}

_Use_decl_annotations_
NTSTATUS
Vc7SetPalette(
    VOID *MiniportDeviceContext,
    CONST DXGKARG_SETPALETTE *pSetPalette
)
{
    UNREFERENCED_PARAMETER(MiniportDeviceContext);
    UNREFERENCED_PARAMETER(pSetPalette);
    return STATUS_NOT_SUPPORTED;
}

static NTSTATUS
Vc7FillEscapeTelemetry(
    _In_ PVC7_DEVICE_EXTENSION Ext,
    _Inout_ PVC7_ESCAPE_PACKET Pkt
)
{
    Pkt->HvsVersion        = Ext->HvsVersion;
    Pkt->IsSteppingD0      = Ext->IsSteppingD0 ? 1UL : 0UL;
    Pkt->TfuReady          = Ext->TfuReady ? 1UL : 0UL;
    Pkt->TfuSelfTestPassed = Ext->TfuSelfTestPassed ? 1UL : 0UL;
    Pkt->IsrCount          = (ULONGLONG)InterlockedCompareExchange64(&Ext->IsrCount, 0, 0);
    Pkt->DpcCount          = (ULONGLONG)InterlockedCompareExchange64(&Ext->DpcCount, 0, 0);
    Pkt->VsyncCount[0]     = (ULONGLONG)InterlockedCompareExchange64(&Ext->VsyncCount[0], 0, 0);
    Pkt->VsyncCount[1]     = (ULONGLONG)InterlockedCompareExchange64(&Ext->VsyncCount[1], 0, 0);
    Pkt->HpdCount          = (ULONGLONG)InterlockedCompareExchange64(&Ext->HpdCount, 0, 0);
    Pkt->TfuBlitCount      = (ULONGLONG)InterlockedCompareExchange64(&Ext->TfuBlitCount, 0, 0);
    Pkt->MaxIsrTimeUs      = (ULONG)InterlockedCompareExchange(&Ext->MaxIsrTimeUs, 0, 0);
    Pkt->MaxDpcTimeUs      = (ULONG)InterlockedCompareExchange(&Ext->MaxDpcTimeUs, 0, 0);
    {
        ULONGLONG isrCnt    = Pkt->IsrCount;
        ULONGLONG totTicks  = (ULONGLONG)InterlockedCompareExchange64(&Ext->TotalIsrTicks, 0, 0);
        ULONG     over15    = (ULONG)InterlockedCompareExchange(&Ext->IsrOver15UsCount, 0, 0);
        ULONG     cpuMask   = (ULONG)InterlockedCompareExchange(&Ext->IsrCpuMask, 0, 0) & 0xFFUL;
        ULONG     avgTenths = 0UL;
        if (isrCnt > 0ULL && Ext->QpcFrequency > 0ULL) {
            ULONGLONG avgTicksX16 = (totTicks < (1ULL << 59))
                                        ? (((totTicks << 4) + (isrCnt >> 1)) / isrCnt)
                                        : ((totTicks / isrCnt) << 4);
            ULONGLONG denomX16    = Ext->QpcFrequency << 4;
            ULONGLONG tenths      = (denomX16 > 0ULL)
                                        ? ((avgTicksX16 * 10000000ULL + (denomX16 >> 1)) / denomX16)
                                        : 0ULL;
            avgTenths = (tenths > 0xFFFFULL) ? 0xFFFFUL : (ULONG)tenths;
        }
        if (over15 > 0xFFUL) {
            over15 = 0xFFUL;
        }
        Pkt->Reserved = (((avgTenths) & 0xFFFFUL) |
                         ((cpuMask & 0xFFUL) << 16) |
                         ((over15 & 0xFFUL) << 24));
    }
    Pkt->SourceRotation[0] = (ULONG)Ext->Sources[0].Rotation;
    Pkt->SourceRotation[1] = (ULONG)Ext->Sources[1].Rotation;
    Pkt->TfuDiagStage      = Ext->TfuDiagStage;
    Pkt->TfuDiagSmsRee     = Ext->TfuDiagSmsRee;
    Pkt->TfuDiagHubIdent1  = Ext->TfuDiagHubIdent1;
    Pkt->TfuDiagMmuCtl     = Ext->TfuDiagMmuCtl;
    Pkt->TfuDiagIntSts     = Ext->TfuDiagIntSts;
    Pkt->TfuDiagDivPack    = Ext->TfuDiagDivPack;
    Pkt->TfuDiagSampleGot  = Ext->TfuDiagSampleGot;
    Pkt->TfuDiagSampleExp  = Ext->TfuDiagSampleExp;

    for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
        const VC7_TARGET_STATE *tgt = &Ext->Targets[t];
        VC7_MMIO_SLOT pv = (t == 0) ? Vc7MmioPv0 : Vc7MmioPv1;
        VC7_MMIO_SLOT tx = (t == 0) ? Vc7MmioHdmi0Tx : Vc7MmioHdmi1Tx;
        Pkt->Targets[t].Connected        = tgt->Connected ? 1UL : 0UL;
        Pkt->Targets[t].HasEdid          = tgt->HasMonitorEdid ? 1UL : 0UL;
        Pkt->Targets[t].EdidSize         = tgt->EdidSize;
        Pkt->Targets[t].IsHdmiSink       = tgt->IsHdmiSink ? 1UL : 0UL;
        Pkt->Targets[t].SupportsScdc     = tgt->SupportsScdc ? 1UL : 0UL;
        Pkt->Targets[t].ScramblingActive = tgt->ScramblingActive ? 1UL : 0UL;
        Pkt->Targets[t].PoweredOn        = tgt->PoweredOn ? 1UL : 0UL;
        Pkt->Targets[t].DpmsOff          = tgt->DpmsOff ? 1UL : 0UL;
        Pkt->Targets[t].ActiveW          = tgt->ActiveTiming.HActive;
        Pkt->Targets[t].ActiveH          = tgt->ActiveTiming.VActive;
        Pkt->Targets[t].ActiveHz         = (tgt->ActiveTiming.VSyncFreqDen != 0)
                                               ? (tgt->ActiveTiming.VSyncFreqNum / tgt->ActiveTiming.VSyncFreqDen)
                                               : 0UL;
        Pkt->Targets[t].PixelClockHz     = tgt->ActiveTiming.PixelClockHz;
        Pkt->Targets[t].HvsDispStatus    = Vc7Hvs6GetDispStatus(Ext, t);
        Pkt->Targets[t].PvVControl       = Vc7MmioRead32(Ext, pv, PV_V_CONTROL);
        Pkt->Targets[t].HdmiScramblerCtl = Vc7MmioRead32(Ext, tx, HDMI_SCRAMBLER_CTL);
        Pkt->Targets[t].HdFrameCount     = Vc7MmioRead32(Ext, Vc7MmioMaiHd, HD_FRAME_COUNT(t));
    }

    return STATUS_SUCCESS;
}

static NTSTATUS
Vc7RunEscapePattern(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONG TargetId,
    _In_ ULONG RotDeg,
    _In_ ULONG DrawMarkers
)
{
    D3DKMDT_VIDPN_PRESENT_PATH_ROTATION rot = D3DKMDT_VPPR_IDENTITY;
    D3DKMDT_VIDPN_PRESENT_PATH_ROTATION savedRot;
    ULONG sid, tgtW, tgtH, srcW, srcH;
    SIZE_T bufBytes;
    PULONG pix;
    RECT fullRect;
    DXGKARG_PRESENT_DISPLAYONLY arg;
    NTSTATUS status;

    if (TargetId >= VC7_MAX_DISPLAY_TARGETS) {
        return STATUS_INVALID_PARAMETER;
    }
    if (RotDeg == 90)       { rot = D3DKMDT_VPPR_ROTATE90; }
    else if (RotDeg == 180) { rot = D3DKMDT_VPPR_ROTATE180; }
    else if (RotDeg == 270) { rot = D3DKMDT_VPPR_ROTATE270; }

    sid  = ((Ext->Sources[0].AttachedTargetMask & (1UL << TargetId)) != 0) ? 0UL : 1UL;
    tgtW = Ext->Targets[TargetId].ActiveTiming.HActive;
    tgtH = Ext->Targets[TargetId].ActiveTiming.VActive;
    if (Ext->FullWddmMode ||
        tgtW == 0 || tgtH == 0 || tgtW > VC7_MAX_WIDTH || tgtH > VC7_MAX_HEIGHT ||
        Ext->Sources[sid].ScanoutVirt == NULL ||
        ((SIZE_T)tgtW * (SIZE_T)tgtH * sizeof(ULONG)) > Ext->Sources[sid].ScanoutAllocBytes) {
        return STATUS_DEVICE_NOT_READY;
    }

    srcW = (rot == D3DKMDT_VPPR_ROTATE90 || rot == D3DKMDT_VPPR_ROTATE270) ? tgtH : tgtW;
    srcH = (rot == D3DKMDT_VPPR_ROTATE90 || rot == D3DKMDT_VPPR_ROTATE270) ? tgtW : tgtH;
    if (srcW == 0 || srcH == 0 || srcW > VC7_MAX_WIDTH || srcH > VC7_MAX_WIDTH) {
        return STATUS_INVALID_PARAMETER;
    }
    bufBytes = (SIZE_T)srcW * (SIZE_T)srcH * sizeof(ULONG);
    if (bufBytes == 0 || bufBytes > VC7_SOURCE_FB_MAX_BYTES) {
        return STATUS_INVALID_PARAMETER;
    }

    pix = (PULONG)ExAllocatePool2(POOL_FLAG_NON_PAGED, bufBytes, VC7_POOL_TAG);
    if (pix == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    {
        ULONG midX = srcW / 2UL;
        ULONG midY = srcH / 2UL;
        ULONG s = ((srcW < srcH) ? srcW : srcH) / 6UL;
        if (s < 40UL) {
            s = 40UL;
        }
        for (ULONG y = 0; y < srcH; y++) {
            PULONG row = pix + ((SIZE_T)y * srcW);
            for (ULONG x = 0; x < srcW; x++) {
                ULONG c;
                if (y < midY) {
                    c = (x < midX) ? 0xFFFF0000UL : 0xFF00FF00UL; /* TL=Red, TR=Green */
                } else {
                    c = (x < midX) ? 0xFF0000FFUL : 0xFFFFFFFFUL; /* BL=Blue, BR=White */
                }
                if (DrawMarkers != 0) {
                    if (y < s && x < s) {
                        c = 0xFFFFFF00UL; /* TL corner = Yellow */
                    } else if (y < s && x >= (srcW - s)) {
                        c = 0xFF00FFFFUL; /* TR corner = Cyan */
                    } else if (y >= (srcH - s) && x < s) {
                        c = 0xFFFF00FFUL; /* BL corner = Magenta */
                    } else if (y >= (srcH - s) && x >= (srcW - s)) {
                        c = 0xFF101010UL; /* BR corner = Near-Black */
                    }
                }
                row[x] = c;
            }
        }
    }

    Vc7AcquireModeLock(Ext);
    savedRot = Ext->Sources[sid].Rotation;
    Ext->Sources[sid].Rotation = rot;
    Ext->Sources[sid].Active   = TRUE;
    Ext->Sources[sid].Visible  = TRUE;

    RtlZeroMemory(&arg, sizeof(arg));
    arg.VidPnSourceId = sid;
    arg.BytesPerPixel = 4;
    arg.Pitch         = (LONG)(srcW * 4UL);
    arg.pSource       = pix;
    arg.NumDirtyRects = 1;
    fullRect.left     = 0;
    fullRect.top      = 0;
    fullRect.right    = (LONG)srcW;
    fullRect.bottom   = (LONG)srcH;
    arg.pDirtyRect    = &fullRect;
    arg.Flags.Rotate  = (rot != D3DKMDT_VPPR_IDENTITY) ? 1U : 0U;

    status = Vc7TfuPresentDisplayOnly(Ext, &arg);
    Ext->Sources[sid].Rotation = savedRot;
    Vc7ReleaseModeLock(Ext);

    ExFreePoolWithTag(pix, VC7_POOL_TAG);
    return status;
}

static LONG
Vc7UserCacheExceptionFilter(
    _In_ ULONG Code
)
{
    UNREFERENCED_PARAMETER(Code);
    return EXCEPTION_EXECUTE_HANDLER;
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static NTSTATUS
Vc7MaintainUserCacheRange(
    _In_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONGLONG UserVa,
    _In_ ULONGLONG ByteLength
)
{
    ULONG line;
    ULONG_PTR cur;
    ULONG_PTR end;

    if (KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return STATUS_INVALID_DEVICE_STATE;
    }
    if (UserVa < 0x10000ULL || ByteLength == 0ULL ||
        ByteLength > (256ULL * 1024ULL * 1024ULL) ||
        UserVa >= (ULONGLONG)MmUserProbeAddress ||
        ByteLength > ((ULONGLONG)MmUserProbeAddress - UserVa)) {
        return STATUS_INVALID_PARAMETER;
    }

    line = (Ext->DcacheLineBytes >= 16UL) ? Ext->DcacheLineBytes : 64UL;
    cur  = (ULONG_PTR)UserVa;
    end  = cur + (SIZE_T)ByteLength;

    __try {
        ProbeForRead((PVOID)cur, (SIZE_T)ByteLength, 1);
        __dsb(_ARM64_BARRIER_SY);
        while (cur < end) {
            ULONG_PTR pageEnd  = (cur + PAGE_SIZE) & ~((ULONG_PTR)PAGE_SIZE - 1ULL);
            ULONG_PTR chunkEnd = (end < pageEnd) ? end : pageEnd;
            ULONG_PTR clStart  = cur & ~((ULONG_PTR)line - 1ULL);
            volatile UCHAR touch = *(volatile const UCHAR *)cur;
            (VOID)touch;
            for (ULONG sp = 0UL;
                 sp < 64UL &&
                 (ReadAcquire(&Ext->InDxgkDpc) != 0L ||
                  ReadAcquire(&Ext->DxgkDpcPending) != 0L ||
                  ReadAcquire(&Ext->PendingNotifyFlags) != 0L);
                 sp++) {
                KeStallExecutionProcessor(10);
            }
            for (ULONG_PTR addr = clStart; addr < chunkEnd; addr += line) {
                (VOID)__sys(ARM64_SYSINSTR(1, 3, 7, 14, 1) /* DC CIVAC */, (__int64)addr);
            }
            cur = chunkEnd;
        }
        __dsb(_ARM64_BARRIER_SY);
    } __except (Vc7UserCacheExceptionFilter(GetExceptionCode())) {
        return GetExceptionCode();
    }

    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Vc7Escape(
    VOID *MiniportDeviceContext,
    CONST DXGKARG_ESCAPE *pEscape
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)MiniportDeviceContext;
    PVC7_ESCAPE_PACKET pkt;

    if (ext == NULL || pEscape == NULL || pEscape->pPrivateDriverData == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (!ext->Started || ext->Removing) {
        return STATUS_DEVICE_NOT_READY;
    }

    if (pEscape->PrivateDriverDataSize >= sizeof(VC7_USER_CACHE_ESCAPE)) {
        VC7_USER_CACHE_ESCAPE uc;
        RtlCopyMemory(&uc, pEscape->pPrivateDriverData, sizeof(uc));
        if (uc.Magic == VC7_ESCAPE_MAGIC &&
            uc.Version == VC7_ESCAPE_VERSION &&
            uc.Op == Vc7EscapeUserCacheMaintain) {
            return Vc7MaintainUserCacheRange(ext, uc.UserVa, uc.ByteLength);
        }
    }

    if (pEscape->PrivateDriverDataSize >= sizeof(VC7_SEG1_SAND_TAG_ESCAPE)) {
        VC7_SEG1_SAND_TAG_ESCAPE stEsc;
        RtlCopyMemory(&stEsc, pEscape->pPrivateDriverData, sizeof(stEsc));
        if (stEsc.Magic == VC7_ESCAPE_MAGIC &&
            stEsc.Version == VC7_ESCAPE_VERSION &&
            stEsc.Op == Vc7EscapeQuerySeg1SandTag) {
            ULONGLONG callerPd = 0ULL;
            HANDLE curPid      = PsGetCurrentProcessId();
            KIRQL mIrql;
            if (!ext->FullWddmMode || ext->LocalVramVirt == NULL ||
                ext->LocalVramPhys.QuadPart == 0LL || ext->LocalVramBytes < 4096U ||
                (stEsc.MetaGpuVa & 0xFFFULL) != 0ULL ||
                stEsc.MetaGpuVa < VC7_USER_GPU_VA_MIN ||
                stEsc.MetaGpuVa >= VC7_USER_GPU_VA_LIMIT) {
                return STATUS_INVALID_PARAMETER;
            }
            KeAcquireSpinLock(&ext->MmuLock, &mIrql);
            for (PLIST_ENTRY e = ext->ProcessList.Flink; e != &ext->ProcessList; e = e->Flink) {
                PVC7_PROCESS_CTX pr = CONTAINING_RECORD(e, VC7_PROCESS_CTX, ListEntry);
                if (pr->ProcessId == curPid && pr->RootPdPhys != 0ULL) {
                    callerPd = pr->RootPdPhys;
                    break;
                }
            }
            KeReleaseSpinLock(&ext->MmuLock, mIrql);
            if (callerPd == 0ULL) {
                return STATUS_NOT_FOUND;
            }
            {
                ULONGLONG physPage = 0ULL;
                BOOLEAN writeable  = FALSE;
                ULONGLONG vramBase = (ULONGLONG)ext->LocalVramPhys.QuadPart;
                ULONG opMode       = stEsc.Reserved;
                BOOLEAN inSeg1;
                if (opMode == 3UL) {
                    BOOLEAN mapped = Vc7MmuLookupGpuVa(ext, callerPd, stEsc.MetaGpuVa, &physPage, &writeable);
                    inSeg1 = (mapped &&
                              physPage >= vramBase &&
                              (physPage + 4096ULL) <= (vramBase + (ULONGLONG)ext->LocalVramBytes))
                                 ? TRUE : FALSE;
                    Vc7MpoMasterSlotBindGpuVa(
                        ext,
                        stEsc.TagWords[0],
                        stEsc.TagWords[1],
                        callerPd,
                        stEsc.MetaGpuVa,
                        (stEsc.TagWords[2] != 0UL) ? TRUE : FALSE,
                        inSeg1,
                        inSeg1 ? (physPage - vramBase) : 0ULL
                    );
                    stEsc.Reserved = mapped ? (inSeg1 ? 1UL : 2UL) : 0UL;
                    RtlCopyMemory(pEscape->pPrivateDriverData, &stEsc, sizeof(stEsc));
                    return STATUS_SUCCESS;
                }
                if (!Vc7MmuLookupGpuVa(ext, callerPd, stEsc.MetaGpuVa, &physPage, &writeable)) {
                    return STATUS_ACCESS_DENIED;
                }
                inSeg1 = (physPage >= vramBase &&
                          (physPage + 4096ULL) <= (vramBase + (ULONGLONG)ext->LocalVramBytes))
                             ? TRUE : FALSE;
                stEsc.Reserved = inSeg1 ? 1UL : 2UL;
                if (opMode == 2UL) {
                    /* BD-09: Lightweight residency probe (1 = Segment 1, 2 = Segment 2) */
                } else if (inSeg1) {
                    volatile ULONG *dstTag = (volatile ULONG *)((UCHAR *)ext->LocalVramVirt + (SIZE_T)(physPage - vramBase));
                    if (opMode == 1UL) {
                        if (!writeable) {
                            return STATUS_ACCESS_DENIED;
                        }
                        dstTag[1] = stEsc.TagWords[1];
                        dstTag[2] = stEsc.TagWords[2];
                        dstTag[3] = stEsc.TagWords[3];
                        __dmb(_ARM64_BARRIER_ISHST);
                        dstTag[0] = stEsc.TagWords[0];
                        __dsb(_ARM64_BARRIER_SY);
                    } else {
                        stEsc.TagWords[0] = dstTag[0];
                        stEsc.TagWords[1] = dstTag[1];
                        stEsc.TagWords[2] = dstTag[2];
                        stEsc.TagWords[3] = dstTag[3];
                    }
                } else if (opMode == 1UL) {
                    NTSTATUS stCp;
                    if (!writeable) {
                        return STATUS_ACCESS_DENIED;
                    }
                    stCp = Vc7MmuCopyToGpuVa(ext, callerPd, stEsc.MetaGpuVa, stEsc.TagWords, sizeof(stEsc.TagWords));
                    if (!NT_SUCCESS(stCp)) {
                        return stCp;
                    }
                } else {
                    NTSTATUS stCp = Vc7MmuCopyFromGpuVa(ext, callerPd, stEsc.MetaGpuVa, stEsc.TagWords, sizeof(stEsc.TagWords));
                    if (!NT_SUCCESS(stCp)) {
                        return stCp;
                    }
                }
            }
            RtlCopyMemory(pEscape->pPrivateDriverData, &stEsc, sizeof(stEsc));
            return STATUS_SUCCESS;
        }
    }

    if (!SeSinglePrivilegeCheck(RtlConvertLongToLuid(SE_LOAD_DRIVER_PRIVILEGE), ExGetPreviousMode())) {
        return STATUS_PRIVILEGE_NOT_HELD;
    }
    if (pEscape->PrivateDriverDataSize < sizeof(VC7_ESCAPE_PACKET)) {
        return STATUS_BUFFER_TOO_SMALL;
    }

    pkt = (PVC7_ESCAPE_PACKET)pEscape->pPrivateDriverData;
    if (pkt->Magic != VC7_ESCAPE_MAGIC || pkt->Version != VC7_ESCAPE_VERSION) {
        return STATUS_INVALID_PARAMETER;
    }

    switch (pkt->Op) {
    case Vc7EscapeQueryTelemetry:
        return Vc7FillEscapeTelemetry(ext, pkt);

    case Vc7EscapeResetCounters:
        (VOID)InterlockedExchange64(&ext->IsrCount, 0);
        (VOID)InterlockedExchange64(&ext->TotalIsrTicks, 0);
        (VOID)InterlockedExchange64(&ext->DpcCount, 0);
        (VOID)InterlockedExchange64(&ext->VsyncCount[0], 0);
        (VOID)InterlockedExchange64(&ext->VsyncCount[1], 0);
        (VOID)InterlockedExchange64(&ext->HpdCount, 0);
        (VOID)InterlockedExchange64(&ext->TfuBlitCount, 0);
        (VOID)InterlockedExchange(&ext->MaxIsrTimeUs, 0);
        (VOID)InterlockedExchange(&ext->IsrOver15UsCount, 0);
        (VOID)InterlockedExchange(&ext->IsrCpuMask, 0);
        (VOID)InterlockedExchange(&ext->PrevIsrHighSample, 0);
        (VOID)InterlockedExchange(&ext->MaxDpcTimeUs, 0);
        (VOID)InterlockedExchange(&ext->PrimaryFlips, 0);
        (VOID)InterlockedExchange(&ext->MpoFlips, 0);
        (VOID)InterlockedExchange(&ext->MpoCheckCalls, 0);
        (VOID)InterlockedExchange(&ext->MpoCheckRejected, 0);
        (VOID)InterlockedExchange(&ext->LastMpoRejectInfo, 0);
        (VOID)InterlockedExchange(&ext->HvsMpoPeakPlanes,
                                  InterlockedCompareExchange(&ext->HvsMpoActivePlanes, 0, 0));
        return STATUS_SUCCESS;

    case Vc7EscapeDrawPattern:
        return Vc7RunEscapePattern(ext, pkt->TargetId, pkt->Param0, pkt->Param1);

    case Vc7EscapeTestModeset: {
        VC7_DISPLAY_TIMING timing;
        ULONG tid = pkt->TargetId;
        ULONG sid = tid;
        NTSTATUS st;
        if (tid >= VC7_MAX_DISPLAY_TARGETS) {
            return STATUS_INVALID_PARAMETER;
        }
        if (!Vc7HdmiFindTimingForMode(ext, tid, pkt->Param0, pkt->Param1, pkt->Param2, &timing)) {
            return STATUS_NOT_SUPPORTED;
        }
        if (ext->Sources[sid].ScanoutVirt == NULL ||
            ((SIZE_T)timing.HActive * timing.VActive * 4ULL) > ext->Sources[sid].ScanoutAllocBytes) {
            return STATUS_INSUFFICIENT_RESOURCES;
        }
        Vc7AcquireModeLock(ext);
        ext->Sources[sid].Active   = TRUE;
        ext->Sources[sid].Visible  = TRUE;
        ext->Sources[sid].Width    = timing.HActive;
        ext->Sources[sid].Height   = timing.VActive;
        ext->Sources[sid].Pitch    = timing.HActive * 4UL;
        ext->Sources[sid].Rotation = D3DKMDT_VPPR_IDENTITY;
        ext->Sources[sid].PrimarySurface.PhysAddr   = (ULONGLONG)ext->Sources[sid].ScanoutPhys.QuadPart;
        ext->Sources[sid].PrimarySurface.Width      = timing.HActive;
        ext->Sources[sid].PrimarySurface.Height     = timing.VActive;
        ext->Sources[sid].PrimarySurface.PitchBytes = timing.HActive * 4UL;
        ext->Sources[sid].PrimarySurface.Format     = D3DDDIFMT_A8R8G8B8;
        ext->Sources[sid].PrimarySurface.Layout     = Vc7LayoutLinear;
        ext->Sources[sid].AttachedTargetMask |= (1UL << tid);
        st = Vc7HdmiEnableMode(ext, tid, sid, &timing);
        Vc7ReleaseModeLock(ext);
        return st;
    }

    case Vc7EscapeRestoreVidPn: {
        if (pkt->Param0 == 1UL) {
            (VOID)InterlockedIncrement64(&ext->HpdCount);
            Vc7ProcessHpdChanges(ext);
            return STATUS_SUCCESS;
        }
        Vc7AcquireModeLock(ext);
        for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
            if (ext->VidPnSavedTiming[t].HActive > 0) {
                ULONG sid = ((ext->Sources[0].AttachedTargetMask & (1UL << t)) != 0) ? 0UL : 1UL;
                if (t == 1 && !ext->Targets[1].Connected) {
                    Vc7HdmiDisableOutput(ext, 1, TRUE);
                } else if (ext->Targets[t].Connected && !ext->Targets[t].VirtualConnected) {
                    if (ext->Sources[sid].ScanoutVirt == NULL && !ext->FullWddmMode) {
                        continue;
                    }
                    ext->Sources[sid].Active   = TRUE;
                    ext->Sources[sid].Visible  = TRUE;
                    ext->Sources[sid].Width    = ext->VidPnSavedTiming[t].HActive;
                    ext->Sources[sid].Height   = ext->VidPnSavedTiming[t].VActive;
                    ext->Sources[sid].Pitch    = ext->VidPnSavedTiming[t].HActive * 4UL;
                    ext->Sources[sid].Rotation = D3DKMDT_VPPR_IDENTITY;
                    if (!ext->FullWddmMode || ext->Sources[sid].PrimarySurface.PhysAddr == 0ULL) {
                        if (ext->Sources[sid].ScanoutVirt == NULL ||
                            ((SIZE_T)ext->VidPnSavedTiming[t].HActive * ext->VidPnSavedTiming[t].VActive * 4ULL) >
                                ext->Sources[sid].ScanoutAllocBytes) {
                            continue;
                        }
                        ext->Sources[sid].PrimarySurface.PhysAddr = (ULONGLONG)ext->Sources[sid].ScanoutPhys.QuadPart;
                    }
                    ext->Sources[sid].PrimarySurface.Width      = ext->VidPnSavedTiming[t].HActive;
                    ext->Sources[sid].PrimarySurface.Height     = ext->VidPnSavedTiming[t].VActive;
                    ext->Sources[sid].PrimarySurface.PitchBytes = ext->VidPnSavedTiming[t].HActive * 4UL;
                    ext->Sources[sid].PrimarySurface.Format     = D3DDDIFMT_A8R8G8B8;
                    ext->Sources[sid].PrimarySurface.Layout     = Vc7LayoutLinear;
                    (VOID)Vc7HdmiEnableMode(ext, t, sid, &ext->VidPnSavedTiming[t]);
                } else if (ext->Targets[t].VirtualConnected) {
                    Vc7EnableVirtualTargetMode(ext, t, sid, &ext->VidPnSavedTiming[t]);
                }
            }
        }
        Vc7ReleaseModeLock(ext);
        return STATUS_SUCCESS;
    }

    case Vc7EscapeTestDpms:
        if (pkt->TargetId >= VC7_MAX_DISPLAY_TARGETS &&
            pkt->TargetId != DISPLAY_ADAPTER_HW_ID) {
            return STATUS_INVALID_PARAMETER;
        }
        return Vc7SetPowerState(
            MiniportDeviceContext,
            pkt->TargetId,
            (pkt->Param0 != 0) ? PowerDeviceD3 : PowerDeviceD0,
            PowerActionNone
        );

    case Vc7EscapeTestTfuBlit:
        return Vc7TfuEscapeBench(ext, pkt->Param0);

    case Vc7EscapeQueryWddm2Telemetry: {
        PVC7_WDDM2_ESCAPE_PACKET w2;
        ULONG minLegacySize = (ULONG)FIELD_OFFSET(VC7_WDDM2_ESCAPE_PACKET, HsmClockHz);
        BOOLEAN perProcCl;
        if (pEscape->PrivateDriverDataSize < minLegacySize) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        w2 = (PVC7_WDDM2_ESCAPE_PACKET)pEscape->pPrivateDriverData;
        perProcCl = (w2->Base.Param0 == 1UL) ? TRUE : FALSE;
        (VOID)Vc7FillEscapeTelemetry(ext, &w2->Base);
        w2->FullWddmActive      = ext->FullWddmMode ? 1UL : 0UL;
        w2->V3dCore0Ident0      = ext->V3dCore0Ident0;
        w2->V3dCore0Ident1      = ext->V3dCore0Ident1;
        w2->V3dCore0Ident2      = ext->V3dCore0Ident2;
        w2->V3dHubIdent2        = ext->V3dHubIdent2;
        w2->V3dHubIdent3        = ext->V3dHubIdent3;
        w2->Node0SubmittedFence = ext->Node0LastSubmittedFence;
        w2->Node0CompletedFence = ext->Node0LastCompletedFence;
        w2->Node0TfuJobs        = (ULONGLONG)InterlockedCompareExchange64(&ext->Node0TfuJobs, 0, 0);
        w2->Node0CsdJobs        = (ULONGLONG)InterlockedCompareExchange64(&ext->Node0CsdJobs, 0, 0);
        w2->Node0ClJobs         = (ULONGLONG)InterlockedCompareExchange64(&ext->Node0ClJobs, 0, 0);
        if (perProcCl && ext->FullWddmMode) {
            HANDLE curPid = PsGetCurrentProcessId();
            KIRQL mIrql;
            KeAcquireSpinLock(&ext->MmuLock, &mIrql);
            for (PLIST_ENTRY e = ext->ProcessList.Flink; e != &ext->ProcessList; e = e->Flink) {
                PVC7_PROCESS_CTX pr = CONTAINING_RECORD(e, VC7_PROCESS_CTX, ListEntry);
                if (pr->ProcessId == curPid) {
                    w2->Node0ClJobs = (ULONGLONG)InterlockedCompareExchange64(&pr->Node0ClJobs, 0, 0);
                    break;
                }
            }
            KeReleaseSpinLock(&ext->MmuLock, mIrql);
        }
        w2->Node0GdiJobs        = (ULONGLONG)InterlockedCompareExchange64(&ext->Node0GdiJobs, 0, 0);
        w2->Node0PagingOps      = (ULONGLONG)InterlockedCompareExchange64(&ext->Node0PagingOps, 0, 0);
        w2->OutomemSpillCount   = (ULONGLONG)InterlockedCompareExchange64(&ext->OutomemSpillCount, 0, 0);
        w2->MmuSyncCount        = (ULONGLONG)InterlockedCompareExchange64(&ext->MmuSyncCount, 0, 0);
        w2->MmuFaultCount       = (ULONGLONG)InterlockedCompareExchange64(&ext->MmuFaultCount, 0, 0);
        w2->LastMmuVioAddr      = ext->LastMmuVioAddr;
        w2->Node0TdrResetCount  = (ULONG)InterlockedCompareExchange(&ext->Node0TdrResetCount, 0, 0);
        w2->CachedCleanBytes    = (ULONGLONG)InterlockedCompareExchange64(&ext->CachedCleanBytes, 0, 0);
        w2->CachedInvalBytes    = (ULONGLONG)InterlockedCompareExchange64(&ext->CachedInvalBytes, 0, 0);
        w2->LocalVramBytes      = (ULONGLONG)ext->LocalVramBytes;
        w2->PrimaryFlips        = (ULONG)InterlockedCompareExchange(&ext->PrimaryFlips, 0, 0);
        w2->ActiveProcesses     = (ULONG)InterlockedCompareExchange(&ext->ActiveProcessCount, 0, 0);
        if (pEscape->PrivateDriverDataSize >= (ULONG)FIELD_OFFSET(VC7_WDDM2_ESCAPE_PACKET, V3dHubUifCfg)) {
            ULONG curMask = 0UL;
            w2->HsmClockHz           = ext->HsmClockHz;
            w2->ReservedExt          = (ULONG)ReadAcquire((volatile LONG *)&ext->V3dClockHz);
            w2->LocalVramPhys        = (ULONGLONG)ext->LocalVramPhys.QuadPart;
            for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
                w2->TargetEdidStatus[t]  = ext->Targets[t].LastEdidStatus;
                w2->TargetDdcIic[t]      = ext->Targets[t].LastDdcIicEnable;
                w2->TargetEdidStage[t]   = ext->Targets[t].LastEdidFailStage;
                w2->TargetEdidRetries[t] = ext->Targets[t].EdidRetryCount;
                RtlCopyMemory(w2->TargetEdidHdr[t], ext->Targets[t].LastEdidHdr, 8);
                w2->PrimaryPhys[t]       = ext->Sources[t].PrimarySurface.PhysAddr;
                w2->PrimaryWH[t]         = ((ext->Sources[t].PrimarySurface.Width & 0xFFFFUL) << 16) |
                                           (ext->Sources[t].PrimarySurface.Height & 0xFFFFUL);
                if (ext->Sources[t].CursorVisible) {
                    curMask |= (1UL << t);
                }
            }
            w2->CursorVisibleMask    = curMask;
            w2->ReservedExt2         = (((ULONG)ReadAcquire(&ext->GpuClkBoosted) & 0xFFFFUL) << 16) |
                                       (((ULONG)ReadAcquire((volatile LONG *)&ext->CoreClockHz) / 1000000UL) & 0xFFFFUL);
        }
        if (pEscape->PrivateDriverDataSize >= sizeof(VC7_WDDM2_ESCAPE_PACKET)) {
            w2->V3dHubUifCfg            = ext->V3dHubUifCfg;
            w2->V3dMmuDebugInfo         = ext->V3dMmuDebugInfo;
            w2->FirstMmuFaultHubSts     = ext->FirstMmuFaultHubSts;
            w2->FirstMmuFaultVioAddr    = ext->FirstMmuFaultVioAddr;
            w2->FirstMmuFaultVioId      = ext->FirstMmuFaultVioId;
            w2->FirstMmuFaultMmuCtl     = ext->FirstMmuFaultMmuCtl;
            w2->FirstMmuFaultGmpSts     = ext->FirstMmuFaultGmpSts;
            w2->FirstMmuFaultGmpVioAddr = ext->FirstMmuFaultGmpVioAddr;
            w2->FirstMmuFaultStage      = ext->FirstMmuFaultStage;
            w2->FirstMmuFaultHwPte      = ext->FirstMmuFaultHwPte;
            w2->FirstMmuFaultShadowPte  = ext->FirstMmuFaultShadowPte;
            w2->LastMmuFaultHubSts      = ext->LastMmuFaultHubSts;
            w2->LastMmuFaultVioId       = ext->LastMmuFaultVioId;
            w2->LastMmuFaultMmuCtl      = ext->LastMmuFaultMmuCtl;
            w2->LastMmuFaultGmpSts      = ext->LastMmuFaultGmpSts;
            w2->LastMmuFaultGmpVioAddr  = ext->LastMmuFaultGmpVioAddr;
            w2->LastMmuFaultStage       = ext->LastMmuFaultStage;
            w2->LastMmuFaultHwPte       = ext->LastMmuFaultHwPte;
            w2->LastMmuFaultShadowPte   = ext->LastMmuFaultShadowPte;
            w2->ReservedExt3            = (ULONG)ReadNoFence64(&ext->GpuClkBoostUpCount);
        }
        return STATUS_SUCCESS;
    }

    case Vc7EscapeTestHdmiAudio: {
        PVC7_HDMI_AUDIO_ESCAPE_PACKET ap;
        if (pEscape->PrivateDriverDataSize < sizeof(VC7_HDMI_AUDIO_ESCAPE_PACKET)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        ap = (PVC7_HDMI_AUDIO_ESCAPE_PACKET)pEscape->pPrivateDriverData;
        (VOID)Vc7FillEscapeTelemetry(ext, &ap->Base);
        return Vc7HdmiAudioEscapeTest(ext, ap);
    }

    case Vc7EscapeMpoDiag: {
        PVC7_MPO_ESCAPE_PACKET mp;
        if (pEscape->PrivateDriverDataSize < sizeof(VC7_MPO_ESCAPE_PACKET)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        mp = (PVC7_MPO_ESCAPE_PACKET)pEscape->pPrivateDriverData;
        (VOID)Vc7FillEscapeTelemetry(ext, &mp->Base);
        return Vc7Hvs6EscapeMpoTest(ext, mp);
    }

    case Vc7EscapeNode1Diag: {
        PVC7_NODE1_ESCAPE_PACKET np;
        if (pEscape->PrivateDriverDataSize < sizeof(VC7_NODE1_ESCAPE_PACKET)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        np = (PVC7_NODE1_ESCAPE_PACKET)pEscape->pPrivateDriverData;
        (VOID)Vc7FillEscapeTelemetry(ext, &np->Base);
        return Vc7Node1EscapeDiag(ext, np);
    }

    default:
        return STATUS_NOT_SUPPORTED;
    }
}

_Use_decl_annotations_
NTSTATUS
Vc7CollectDbgInfo(
    VOID *MiniportDeviceContext,
    CONST DXGKARG_COLLECTDBGINFO *pCollectDbgInfo
)
{
    UNREFERENCED_PARAMETER(MiniportDeviceContext);
    UNREFERENCED_PARAMETER(pCollectDbgInfo);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Vc7GetScanLine(
    VOID *MiniportDeviceContext,
    DXGKARG_GETSCANLINE *pGetScanLine
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)MiniportDeviceContext;
    BOOLEAN inVBlank = TRUE;

    if (ext == NULL || pGetScanLine == NULL ||
        pGetScanLine->VidPnTargetId >= VC7_MAX_DISPLAY_TARGETS) {
        return STATUS_INVALID_PARAMETER;
    }

    {
        BOOLEAN inDpc      = (InterlockedCompareExchange(&ext->InDxgkDpc, 0L, 0L) != 0L);
        ULONG tid          = pGetScanLine->VidPnTargetId;
        ULONGLONG lastVs   = ext->PvLastVsyncQpc[tid];
        ULONGLONG period   = ext->PvPeriodEstQpc[tid];
        ULONG vActive      = ext->Targets[tid].ActiveTiming.VActive;
        ULONG vTotal       = ext->Targets[tid].ActiveTiming.VTotal;
        BOOLEAN synthVsync = ((InterlockedCompareExchange(&ext->SynthVsyncMask, 0L, 0L) & (LONG)(1UL << tid)) != 0L);
        BOOLEAN qpcTracked = (ext->Targets[tid].PoweredOn && (inDpc || (ext->FullWddmMode && ext->Started && ext->PvVsyncEnabled[tid]))) ||
                             (!ext->Targets[tid].PoweredOn && synthVsync);
        if (qpcTracked && lastVs != 0ULL && period > 0ULL && vActive > 0UL && vTotal > vActive) {
            ULONGLONG nowQpc = Vc7ReadCntpct();
            if (nowQpc >= lastVs && (inDpc || (nowQpc - lastVs) <= (period * 2ULL))) {
                ULONGLONG elapsed    = (nowQpc - lastVs) % period;
                ULONG linesSinceVfp  = (ULONG)((elapsed * (ULONGLONG)vTotal) / period);
                ULONG yLine          = (vActive + linesSinceVfp) % vTotal;
                pGetScanLine->ScanLine        = yLine;
                pGetScanLine->InVerticalBlank = (yLine >= vActive) ? TRUE : FALSE;
                return STATUS_SUCCESS;
            }
        }
        if (!ext->Targets[tid].PoweredOn || (inDpc && vActive == 0UL)) {
            pGetScanLine->ScanLine        = 0UL;
            pGetScanLine->InVerticalBlank = TRUE;
            return STATUS_SUCCESS;
        }
    }

    pGetScanLine->ScanLine        = Vc7Hvs6GetScanLine(ext, pGetScanLine->VidPnTargetId, &inVBlank);
    pGetScanLine->InVerticalBlank = inVBlank;
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Vc7PresentDisplayOnly(
    VOID *MiniportDeviceContext,
    CONST DXGKARG_PRESENT_DISPLAYONLY *pPresentDisplayOnly
)
{
    return Vc7TfuPresentDisplayOnly((PVC7_DEVICE_EXTENSION)MiniportDeviceContext, pPresentDisplayOnly);
}

_Use_decl_annotations_
NTSTATUS
Vc7StopDeviceAndReleasePostDisplayOwnership(
    VOID *MiniportDeviceContext,
    D3DDDI_VIDEO_PRESENT_TARGET_ID TargetId,
    PDXGK_DISPLAY_INFORMATION DisplayInfo
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)MiniportDeviceContext;
    VC7_DISPLAY_TIMING gopTiming;
    UNREFERENCED_PARAMETER(TargetId);

    if (ext == NULL || DisplayInfo == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    /* Quiesce Node0Dpc & DxgkNotifyDpc across all cores BEFORE PostDisplay handoff so no DPC
     * invokes DxgkCbSynchronizeExecution after dxgkrnl has disconnected InterruptObject! */
    Vc7AcquireModeLock(ext);
    ext->Started                  = FALSE;
    ext->Node0Ready               = FALSE;
    ext->Node1Ready               = FALSE;
    ext->OsVsyncSourceEnabled[0]  = FALSE;
    ext->OsVsyncSourceEnabled[1]  = FALSE;
    ext->DesiredPvVsync[0]        = FALSE;
    ext->DesiredPvVsync[1]        = FALSE;
    ext->PvCloneFollower[0]       = FALSE;
    ext->PvCloneFollower[1]       = FALSE;
    ext->OsVsyncInterruptEnabled  = FALSE;
    for (ULONG s = 0UL; s < VC7_MAX_DISPLAY_TARGETS; s++) {
        ext->Sources[s].MpoFlipMode         = FALSE;
        ext->Sources[s].MpoActive           = FALSE;
        ext->Sources[s].MpoActivePlaneCount = 0UL;
        RtlZeroMemory(ext->Sources[s].MpoPlanes, sizeof(ext->Sources[s].MpoPlanes));
        RtlZeroMemory(ext->Sources[s].MpoLastPresentId, sizeof(ext->Sources[s].MpoLastPresentId));
        RtlZeroMemory(ext->Sources[s].MpoLayerSeen, sizeof(ext->Sources[s].MpoLayerSeen));
        RtlZeroMemory(&ext->TargetHwPosted[s], sizeof(ext->TargetHwPosted[s]));
        WriteNoFence64(&ext->PendingVsyncCntpct[s], 0LL);
        ext->PendingVsyncQpc[s]      = 0ULL;
        ext->PendingVsyncUseMpo2[s]  = FALSE;
        ext->PendingMpoVsyncCount[s] = 0UL;
    }
    {
        KIRQL vsIrql;
        KeAcquireSpinLock(&ext->SynthVsyncLock, &vsIrql);
        (VOID)InterlockedExchange(&ext->SynthVsyncMask, 0L);
        if (ext->SynthVsyncTimer != NULL && ext->SynthVsyncTimerArmed) {
            (VOID)ExCancelTimer(ext->SynthVsyncTimer, NULL);
            ext->SynthVsyncTimerArmed = FALSE;
        }
        KeReleaseSpinLock(&ext->SynthVsyncLock, vsIrql);
    }
    (VOID)InterlockedExchange(&ext->PendingNotifyFlags, 0L);
    (VOID)InterlockedExchange(&ext->DxgkDpcPending, 0L);
    if (ext->MmioMappedCount > 0 && ext->Mmio[Vc7MmioPv0].Virt != NULL) {
        Vc7PvSetVsyncInterrupt(ext, 0, FALSE);
        Vc7PvSetVsyncInterrupt(ext, 1, FALSE);
        Vc7AonSetHpdInterrupt(ext, FALSE);
    }
    if (ext->FullWddmMode) {
        Vc7Node1DisableHwIrqs(ext);
        (VOID)KeRemoveQueueDpc(&ext->Node0Dpc);
        (VOID)KeRemoveQueueDpc(&ext->Node1Dpc);
        (VOID)KeRemoveQueueDpc(&ext->DxgkNotifyDpc);
    }
    (VOID)KeRemoveQueueDpc(&ext->HvsFlipDpc);
    (VOID)KeRemoveQueueDpc(&ext->HpdDpc);
    Vc7ReleaseModeLock(ext);
    Vc7GpuClkShutdown(ext);
    KeFlushQueuedDpcs();
    (VOID)InterlockedExchange(&ext->PendingHpdWork, 0);
    Vc7WorkRundownDrain(&ext->HpdWorkActive, &ext->HpdWorkBiasHeld, &ext->HpdWorkIdleEvent);

    Vc7AcquireModeLock(ext);
    Vc7HdmiDisableOutput(ext, 1, TRUE);

    if (ext->HasPostDisplayInfo && ext->PostDisplayInfo.PhysicAddress.QuadPart != 0) {
        RtlZeroMemory(&gopTiming, sizeof(gopTiming));
        gopTiming.HActive       = ext->PostDisplayInfo.Width;
        gopTiming.HFrontPorch   = 110;
        gopTiming.HSyncWidth    = 40;
        gopTiming.HBackPorch    = 220;
        gopTiming.HTotal        = ext->PostDisplayInfo.Width + 370;
        gopTiming.VActive       = ext->PostDisplayInfo.Height;
        gopTiming.VFrontPorch   = 5;
        gopTiming.VSyncWidth    = 5;
        gopTiming.VBackPorch    = 20;
        gopTiming.VTotal        = ext->PostDisplayInfo.Height + 30;
        gopTiming.PixelClockHz  = 74250000UL;
        gopTiming.VSyncFreqNum  = 60000;
        gopTiming.VSyncFreqDen  = 1000;
        gopTiming.HSyncPositive = TRUE;
        gopTiming.VSyncPositive = TRUE;
        gopTiming.CeaVic        = 4;

        /* Copy current Source 0 into PostDisplayInfo if resolution matches, else zero cleanly */
        {
            SIZE_T gopBytes = (SIZE_T)ext->PostDisplayInfo.Pitch * ext->PostDisplayInfo.Height;
            BOOLEAN ncFallback = FALSE;
            PVOID gopVa = MmMapIoSpaceEx(ext->PostDisplayInfo.PhysicAddress, gopBytes, PAGE_READWRITE | PAGE_WRITECOMBINE);
            if (gopVa == NULL) {
                gopVa = MmMapIoSpaceEx(ext->PostDisplayInfo.PhysicAddress, gopBytes, PAGE_READWRITE | PAGE_NOCACHE);
                ncFallback = TRUE;
            }
            if (gopVa != NULL) {
                ULONGLONG segOff = (ULONGLONG)ext->Sources[0].CurrentPrimarySegOffset.QuadPart;
                if (ext->FullWddmMode &&
                    ext->LocalVramVirt != NULL &&
                    ext->Sources[0].PrimarySurface.Width == ext->PostDisplayInfo.Width &&
                    ext->Sources[0].PrimarySurface.Height == ext->PostDisplayInfo.Height &&
                    segOff <= ext->LocalVramBytes &&
                    gopBytes <= (ext->LocalVramBytes - (SIZE_T)segOff)) {
                    Vc7SafeCopyFb(gopVa, (PUCHAR)ext->LocalVramVirt + (SIZE_T)segOff, gopBytes, ncFallback);
                } else if (ext->Sources[0].ScanoutVirt != NULL &&
                    ext->Sources[0].Width == ext->PostDisplayInfo.Width &&
                    ext->Sources[0].Height == ext->PostDisplayInfo.Height &&
                    gopBytes <= ext->Sources[0].ScanoutAllocBytes) {
                    Vc7SafeCopyFb(gopVa, ext->Sources[0].ScanoutVirt, gopBytes, ncFallback);
                } else if (ncFallback) {
                    SIZE_T words = gopBytes / sizeof(ULONG);
                    volatile ULONG *d = (volatile ULONG *)gopVa;
                    for (SIZE_T i = 0; i < words; i++) {
                        WRITE_REGISTER_ULONG(&d[i], 0);
                    }
                } else {
                    RtlZeroMemory(gopVa, gopBytes);
                }
                __dsb(_ARM64_BARRIER_SY);
                MmUnmapIoSpace(gopVa, gopBytes);
            }
        }

        ext->Sources[0].Width  = ext->PostDisplayInfo.Width;
        ext->Sources[0].Height = ext->PostDisplayInfo.Height;
        ext->Sources[0].Pitch  = ext->PostDisplayInfo.Pitch;
        ext->Sources[0].Rotation = D3DKMDT_VPPR_IDENTITY;
        ext->Sources[0].Visible = TRUE;
        ext->Sources[0].CursorVisible = FALSE;

        (VOID)Vc7HdmiEnableMode(ext, 0, 0, &gopTiming);
        Vc7Hvs6SystemDisplaySwitch(
            ext,
            ext->PostDisplayInfo.PhysicAddress,
            ext->PostDisplayInfo.Width,
            ext->PostDisplayInfo.Height,
            ext->PostDisplayInfo.Pitch
        );

        *DisplayInfo = ext->PostDisplayInfo;
        DisplayInfo->TargetId = 0;
    } else {
        RtlZeroMemory(DisplayInfo, sizeof(*DisplayInfo));
    }

    Vc7ReleaseModeLock(ext);
    /* Windows 8+ calls StopDeviceAndReleasePostDisplayOwnership INSTEAD of StopDevice */
    return Vc7StopDevice(MiniportDeviceContext);
}

_Use_decl_annotations_
NTSTATUS
Vc7SystemDisplayEnable(
    VOID *MiniportDeviceContext,
    D3DDDI_VIDEO_PRESENT_TARGET_ID TargetId,
    PDXGKARG_SYSTEM_DISPLAY_ENABLE_FLAGS Flags,
    UINT *Width,
    UINT *Height,
    D3DDDIFORMAT *ColorFormat
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)MiniportDeviceContext;
    ULONG w, h, pitch;
    UNREFERENCED_PARAMETER(TargetId);
    UNREFERENCED_PARAMETER(Flags);

    if (ext == NULL || Width == NULL || Height == NULL || ColorFormat == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (TargetId != 0 && TargetId != D3DDDI_ID_UNINITIALIZED) {
        return STATUS_UNSUCCESSFUL;
    }
    if (ext->Sources[0].ScanoutVirt == NULL || ext->Targets[0].ActiveTiming.HActive == 0 ||
        !ext->Targets[0].Connected || ext->Targets[0].VirtualConnected) {
        return STATUS_UNSUCCESSFUL;
    }

    /* Runs at HIGH_LEVEL on BugCheck: ZERO spinlocks, mutexes, allocs, or mailbox! */
    w     = ext->Targets[0].ActiveTiming.HActive;
    h     = ext->Targets[0].ActiveTiming.VActive;
    pitch = w * 4UL;
    if (((ULONGLONG)pitch * (ULONGLONG)h) > (ULONGLONG)ext->Sources[0].ScanoutAllocBytes) {
        if (ext->Sources[0].ScanoutAllocBytes >= (1920ULL * 1080ULL * 4ULL)) {
            w = min(w, 1920UL);
            h = min(h, 1080UL);
        } else if (ext->Sources[0].ScanoutAllocBytes >= (1280ULL * 720ULL * 4ULL)) {
            w = min(w, 1280UL);
            h = min(h, 720UL);
        } else {
            return STATUS_UNSUCCESSFUL;
        }
        pitch = w * 4UL;
    }

    ext->Sources[0].Width         = w;
    ext->Sources[0].Height        = h;
    ext->Sources[0].Pitch         = pitch;
    ext->Sources[0].Rotation      = D3DKMDT_VPPR_IDENTITY;
    ext->Sources[0].Visible       = TRUE;
    ext->Sources[0].CursorVisible = FALSE;

    /* Ensure HDMI0 is unblanked if it had entered D3 DPMS before BugCheck */
    Vc7MmioWrite32(
        ext,
        Vc7MmioMaiHd,
        HD_VID_CTL(0),
        (Vc7MmioRead32(ext, Vc7MmioMaiHd, HD_VID_CTL(0)) | VC4_HD_VID_CTL_ENABLE) &
        ~(VC4_HD_VID_CTL_BLANKPIX | VC4_HD_VID_CTL_CLRRGB)
    );

    Vc7Hvs6SystemDisplaySwitch(ext, ext->Sources[0].ScanoutPhys, w, h, pitch);

    *Width       = w;
    *Height      = h;
    *ColorFormat = D3DDDIFMT_A8R8G8B8;
    return STATUS_SUCCESS;
}


_Use_decl_annotations_
VOID
Vc7SystemDisplayWrite(
    VOID *MiniportDeviceContext,
    VOID *Source,
    UINT SourceWidth,
    UINT SourceHeight,
    UINT SourceStride,
    UINT PositionX,
    UINT PositionY
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)MiniportDeviceContext;
    PUCHAR dstBase;
    ULONG dstPitch;
    ULONG dstW, dstH;

    if (ext == NULL || Source == NULL || ext->Sources[0].ScanoutVirt == NULL) {
        return;
    }

    dstBase  = (PUCHAR)ext->Sources[0].ScanoutVirt;
    dstW     = ext->Sources[0].Width;
    dstH     = ext->Sources[0].Height;
    dstPitch = ext->Sources[0].Pitch;
    if (dstW == 0 || dstH == 0 || dstPitch < (dstW * 4UL) || PositionY >= dstH || PositionX >= dstW) {
        return;
    }

    for (UINT row = 0; row < SourceHeight; row++) {
        UINT dy;
        UINT copyPx;
        if (row >= (dstH - PositionY)) {
            break;
        }
        dy = PositionY + row;
        if ((((ULONGLONG)dy + 1ULL) * (ULONGLONG)dstPitch) > (ULONGLONG)ext->Sources[0].ScanoutAllocBytes) {
            break;
        }
        copyPx = SourceWidth;
        if (copyPx > (dstW - PositionX)) {
            copyPx = dstW - PositionX;
        }
        RtlCopyMemory(
            dstBase + ((ULONGLONG)dy * dstPitch) + ((ULONGLONG)PositionX * 4ULL),
            ((CONST UCHAR *)Source) + ((ULONGLONG)row * SourceStride),
            (SIZE_T)copyPx * 4ULL
        );
    }

    __dsb(_ARM64_BARRIER_SY);
}

_Use_decl_annotations_
NTSTATUS
Vc7GetChildContainerId(
    VOID *MiniportDeviceContext,
    ULONG ChildUid,
    PDXGK_CHILD_CONTAINER_ID ContainerId
)
{
    UNREFERENCED_PARAMETER(MiniportDeviceContext);
    UNREFERENCED_PARAMETER(ChildUid);
    UNREFERENCED_PARAMETER(ContainerId);
    return STATUS_NOT_SUPPORTED;
}

_Use_decl_annotations_
NTSTATUS
Vc7ControlInterrupt(
    VOID *MiniportDeviceContext,
    CONST DXGK_INTERRUPT_TYPE InterruptType,
    BOOLEAN EnableInterrupt
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)MiniportDeviceContext;
    if (ext == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    Vc7TraceSlot(ext, 19, VC7_TRACE_YELLOW);
    if (InterruptType == DXGK_INTERRUPT_DISPLAYONLY_VSYNC ||
        InterruptType == DXGK_INTERRUPT_CRTC_VSYNC ||
        InterruptType == DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY ||
        InterruptType == DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2) {
        ext->OsVsyncSourceEnabled[0] = EnableInterrupt;
        ext->OsVsyncSourceEnabled[1] = EnableInterrupt;
        Vc7RecomputeDesiredVsync(ext);
        if (KeGetCurrentIrql() >= DISPATCH_LEVEL &&
            InterlockedCompareExchange(&ext->InDxgkDpc, 0L, 0L) != 0L) {
            (VOID)InterlockedExchange(&ext->PendingPvIrqSync, 1L);
        } else if (KeGetCurrentIrql() > DISPATCH_LEVEL) {
            (VOID)InterlockedExchange(&ext->PendingPvIrqSync, 1L);
            if (ext->Started && !ext->Removing) {
                (VOID)KeInsertQueueDpc(&ext->HvsFlipDpc, NULL, NULL);
            }
        } else {
            Vc7SyncVsyncHwAndTimer(ext);
            if (!EnableInterrupt && !ext->OsVsyncInterruptEnabled && KeGetCurrentIrql() == PASSIVE_LEVEL) {
                KeFlushQueuedDpcs();
            }
        }
        Vc7TraceSlot(ext, 19, VC7_TRACE_GREEN);
        return STATUS_SUCCESS;
    }

    Vc7TraceSlot(ext, 19, VC7_TRACE_GREEN);
    return ext->FullWddmMode ? STATUS_SUCCESS : STATUS_NOT_SUPPORTED;
}

_Use_decl_annotations_
NTSTATUS
Vc7NotifySurpriseRemoval(
    VOID *MiniportDeviceContext,
    DXGK_SURPRISE_REMOVAL_TYPE RemovalType
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)MiniportDeviceContext;
    UNREFERENCED_PARAMETER(RemovalType);

    if (ext != NULL) {
        ext->Removing = TRUE;
        Vc7PvSetVsyncInterrupt(ext, 0, FALSE);
        Vc7PvSetVsyncInterrupt(ext, 1, FALSE);
        Vc7AonSetHpdInterrupt(ext, FALSE);
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Vc7InitializeKmdod(
    PDRIVER_OBJECT DriverObject,
    PUNICODE_STRING RegistryPath
)
{
    KMDDOD_INITIALIZATION_DATA initData;

    RtlZeroMemory(&initData, sizeof(initData));
    initData.Version                                    = DXGKDDI_INTERFACE_VERSION;
    initData.DxgkDdiAddDevice                           = Vc7AddDevice;
    initData.DxgkDdiStartDevice                         = Vc7StartDevice;
    initData.DxgkDdiStopDevice                          = Vc7StopDevice;
    initData.DxgkDdiRemoveDevice                        = Vc7RemoveDevice;
    initData.DxgkDdiDispatchIoRequest                   = Vc7DispatchIoRequest;
    initData.DxgkDdiInterruptRoutine                    = Vc7InterruptRoutine;
    initData.DxgkDdiDpcRoutine                          = Vc7DpcRoutine;
    initData.DxgkDdiQueryChildRelations                 = Vc7QueryChildRelations;
    initData.DxgkDdiQueryChildStatus                    = Vc7QueryChildStatus;
    initData.DxgkDdiQueryDeviceDescriptor               = Vc7QueryDeviceDescriptor;
    initData.DxgkDdiSetPowerState                       = Vc7SetPowerState;
    initData.DxgkDdiNotifyAcpiEvent                     = Vc7NotifyAcpiEvent;
    initData.DxgkDdiResetDevice                         = Vc7ResetDevice;
    initData.DxgkDdiUnload                              = Vc7Unload;
    initData.DxgkDdiQueryInterface                      = Vc7QueryInterface;
    initData.DxgkDdiControlEtwLogging                   = Vc7ControlEtwLogging;
    initData.DxgkDdiQueryAdapterInfo                    = Vc7QueryAdapterInfoM1;
    initData.DxgkDdiSetPalette                          = Vc7SetPalette;
    initData.DxgkDdiSetPointerPosition                  = Vc7SetPointerPosition;
    initData.DxgkDdiSetPointerShape                     = Vc7SetPointerShape;
    initData.DxgkDdiEscape                              = Vc7Escape;
    initData.DxgkDdiCollectDbgInfo                      = Vc7CollectDbgInfo;
    initData.DxgkDdiIsSupportedVidPn                    = Vc7IsSupportedVidPn;
    initData.DxgkDdiRecommendFunctionalVidPn            = Vc7RecommendFunctionalVidPn;
    initData.DxgkDdiEnumVidPnCofuncModality             = Vc7EnumVidPnCofuncModality;
    initData.DxgkDdiSetVidPnSourceVisibility            = Vc7SetVidPnSourceVisibility;
    initData.DxgkDdiCommitVidPn                         = Vc7CommitVidPn;
    initData.DxgkDdiUpdateActiveVidPnPresentPath        = Vc7UpdateActiveVidPnPresentPath;
    initData.DxgkDdiRecommendMonitorModes               = Vc7RecommendMonitorModes;
    initData.DxgkDdiGetScanLine                         = Vc7GetScanLine;
    initData.DxgkDdiQueryVidPnHWCapability              = Vc7QueryVidPnHwCapability;
    initData.DxgkDdiPresentDisplayOnly                  = Vc7PresentDisplayOnly;
    initData.DxgkDdiStopDeviceAndReleasePostDisplayOwnership = Vc7StopDeviceAndReleasePostDisplayOwnership;
    initData.DxgkDdiSystemDisplayEnable                 = Vc7SystemDisplayEnable;
    initData.DxgkDdiSystemDisplayWrite                  = Vc7SystemDisplayWrite;
    initData.DxgkDdiGetChildContainerId                 = Vc7GetChildContainerId;
    initData.DxgkDdiControlInterrupt                    = Vc7ControlInterrupt;
    initData.DxgkDdiNotifySurpriseRemoval               = Vc7NotifySurpriseRemoval;

    return DxgkInitializeDisplayOnlyDriver(DriverObject, RegistryPath, &initData);
}
