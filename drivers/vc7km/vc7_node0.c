/*
 * RasPutWin - WDDM 2.7 Node 0 (V3D 7.1.6) Engine Scheduler, INT_OUTOMEM & TDR (vc7_node0.c)
 *
 * Implements:
 *   - Interrupt-driven Node 0 FIFO execution ring (TFU, CSD, BCL+RCL, Paging, GDI, Monitored Fences)
 *   - Pre-allocated 4 MB (64 x 64 KB) non-paged INT_OUTOMEM binner overflow ring (O(1) ISR feed)
 *   - Single-fetch user command stream validation (bounds, overflow, PTE Valid/Writeable checks)
 *   - 3-tier _CCA=0 cache maintenance (pre-DMA DC CIVAC / post-DMA DC IVAC on Cached buffers)
 *   - DIRQL-synchronized DxgkCbNotifyInterrupt(DXGK_INTERRUPT_DMA_COMPLETED / FAULTED / PREEMPTED)
 *   - Granular per-engine Node 0 TDR (V3D_SMS_DO_RESET <= 50 us without disturbing HVS6/HDMI0/1)
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 */

#include "vc7km.h"

#define VC7_V3D_HUB_IRQ_ENABLE_MASK (V3D_HUB_INT_TFUC | V3D_HUB_INT_MMU_WRV | \
                                     V3D_HUB_INT_MMU_PTI | V3D_HUB_INT_MMU_CAP | V3D_HUB_INT_GMPV)

#define VC7_V3D_CORE_IRQ_ENABLE_MASK (V3D_CTL_INT_FRDONE | V3D_CTL_INT_FLDONE | \
                                      V3D_CTL_INT_OUTOMEM | V3D_CTL_INT_CSDDONE_V71)

typedef struct _VC7_NOTIFY_SYNC_CTX {
    PVC7_DEVICE_EXTENSION           Ext;
    DXGKARGCB_NOTIFY_INTERRUPT_DATA Notify;
    BOOLEAN                         QueueDpc;
} VC7_NOTIFY_SYNC_CTX, *PVC7_NOTIFY_SYNC_CTX;

static KSYNCHRONIZE_ROUTINE Vc7Node0NotifySyncCallback;

_Use_decl_annotations_
static BOOLEAN
Vc7Node0NotifySyncCallback(
    PVOID Context
)
{
    PVC7_NOTIFY_SYNC_CTX ctx = (PVC7_NOTIFY_SYNC_CTX)Context;
    if (ctx == NULL || ctx->Ext == NULL || !ctx->Ext->Started || ctx->Ext->Removing) {
        return FALSE;
    }
    if (ctx->Notify.InterruptType == DXGK_INTERRUPT_CRTC_VSYNC) {
        ULONG vt = ctx->Notify.CrtcVsync.VidPnTargetId;
        if (vt >= VC7_MAX_DISPLAY_TARGETS ||
            !ctx->Ext->OsVsyncInterruptEnabled ||
            !ctx->Ext->DesiredPvVsync[vt]) {
            return FALSE;
        }
    } else if (ctx->Notify.InterruptType == DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2) {
        ULONG vt = ctx->Notify.CrtcVsyncWithMultiPlaneOverlay2.VidPnTargetId;
        if (vt >= VC7_MAX_DISPLAY_TARGETS ||
            !ctx->Ext->OsVsyncInterruptEnabled ||
            !ctx->Ext->DesiredPvVsync[vt]) {
            return FALSE;
        }
    }
    Vc7TraceSlot(ctx->Ext, 14, VC7_TRACE_BLUE);
    if (ctx->Notify.InterruptType == DXGK_INTERRUPT_DMA_PREEMPTED) {
        UINT latestPreempt = (ctx->Notify.DmaPreempted.NodeOrdinal == VC7_NODE_HEVC)
                                 ? (UINT)InterlockedCompareExchange((volatile LONG *)&ctx->Ext->Node1LastPreemptFence, 0L, 0L)
                                 : (UINT)InterlockedCompareExchange((volatile LONG *)&ctx->Ext->Node0LastPreemptFence, 0L, 0L);
        if (latestPreempt != 0U) {
            ctx->Notify.DmaPreempted.PreemptionFenceId = latestPreempt;
        }
    }
    if (ctx->QueueDpc) {
        (VOID)InterlockedExchange(&ctx->Ext->DxgkDpcPending, 1L);
    }
    ctx->Ext->DxgkInterface.DxgkCbNotifyInterrupt(ctx->Ext->DxgkDeviceHandle, &ctx->Notify);
    if (ctx->QueueDpc) {
        (VOID)ctx->Ext->DxgkInterface.DxgkCbQueueDpc(ctx->Ext->DxgkDeviceHandle);
    }
    return TRUE;
}

_Use_decl_annotations_
VOID
Vc7Node0RequestKick(
    PVC7_DEVICE_EXTENSION Ext
)
{
    if (InterlockedCompareExchange(&Ext->InDxgkDpc, 0L, 0L) != 0L) {
        (VOID)InterlockedExchange(&Ext->DeferNode0Kick, 1L);
        if (InterlockedCompareExchange(&Ext->InDxgkDpc, 0L, 0L) != 0L) {
            return;
        }
        if (InterlockedExchange(&Ext->DeferNode0Kick, 0L) == 0L) {
            return;
        }
    }
    (VOID)KeInsertQueueDpc(&Ext->Node0Dpc, NULL, NULL);
}

_Use_decl_annotations_
VOID
Vc7PrefetchDxgkDpcState(
    const VC7_DEVICE_EXTENSION *Ext
)
{
    const UCHAR *dxgBase;
    const UCHAR *cpu3Base;
    ULONGLONG fenceVa;

    if (Ext == NULL) {
        return;
    }

    dxgBase  = (const UCHAR *)Ext->DxgkDeviceHandle;
    cpu3Base = (const UCHAR *)&Ext->InDxgkDpc;
    fenceVa  = (ULONGLONG)Ext->LastSignaledFenceCpuVa;

    /* Compact ~28-line prefetch (fits cleanly in Cortex-A76 L1D/L2 MSHRs without evicting VidSch):
     * ARM64 PRFM PLDL1KEEP (__prefetch) is architecturally non-faulting (ARM DDI 0487 C6.2.248). */
    __prefetch((const void *)&Ext->Node0Lock);
    __prefetch((const void *)&Ext->MmuUnmapGen);
    __prefetch((const void *)&Ext->Node0Head);
    __prefetch((const void *)&Ext->PendingNotifyFlags);

    for (ULONG off = 0UL; off < 768UL; off += 64UL) {
        __prefetch((const void *)(cpu3Base + off));
    }
    if (dxgBase != NULL) {
        for (ULONG off = 0UL; off < 1024UL; off += 64UL) {
            __prefetch((const void *)(dxgBase + off));
        }
    }

    __prefetch((const void *)&Ext->Targets[0].PoweredOn);
    __prefetch((const void *)&Ext->Targets[0].ActiveTiming);

    for (ULONG ma = 0UL; ma < VC7_RECENT_CTX_SLOTS; ma++) {
        const void *mAlloc = (const void *)Ext->RecentMpoAlloc[ma];
        if (mAlloc != NULL) {
            __prefetch(mAlloc);
        }
    }

    /* Pre-warm header + latest ValidDigests slot of up to 4 active GPU contexts (zero dereference) */
    for (ULONG ci = 0UL; ci < VC7_RECENT_CTX_SLOTS; ci++) {
        const void *rCtx = (const void *)Ext->RecentCtx[ci];
        const UCHAR *dPtr = (const UCHAR *)Ext->RecentDigestPtr[ci];
        if (rCtx != NULL) {
            __prefetch(rCtx);
        }
        if (dPtr != NULL) {
            __prefetch((const void *)dPtr);
            __prefetch((const void *)(dPtr + 64));
        }
    }

    /* Pre-warm recent + upcoming KernelPktCache slots for SignalMonitoredFence + SubmitVirtual */
    {
        ULONG curK = (ULONG)Ext->KernelPktCursor;
        for (ULONG k = 0UL; k < 4UL; k++) {
            ULONG idx = (curK + VC7_KERNEL_PKT_CACHE_SLOTS - 2UL + k) & (VC7_KERNEL_PKT_CACHE_SLOTS - 1UL);
            const UCHAR *kp = (const UCHAR *)&Ext->KernelPktCache[idx];
            __prefetch((const void *)kp);
            __prefetch((const void *)(kp + 64));
        }
    }

    if (fenceVa >= 0xFFFF000000000000ULL) {
        const UCHAR *fenceBase = (const UCHAR *)(ULONG_PTR)(fenceVa & ~63ULL);
        __prefetch((const void *)fenceBase);
        __prefetch((const void *)(fenceBase + 64));
    }

    if (Ext->Node0Ring != NULL) {
        ULONG tail = Ext->Node0Tail;
        const UCHAR *slot0 = (const UCHAR *)&Ext->Node0Ring[tail % VC7_NODE0_RING_SIZE];
        const UCHAR *slot1 = (const UCHAR *)&Ext->Node0Ring[(tail + 1UL) % VC7_NODE0_RING_SIZE];
        __prefetch((const void *)slot0);
        __prefetch((const void *)(slot0 + 64));
        __prefetch((const void *)(slot0 + 128));
        __prefetch((const void *)slot1);
        __prefetch((const void *)(slot1 + 64));
    }

    if (Ext->HevcContextCount > 0L && Ext->Node1Ring != NULL) {
        ULONG n1Tail = Ext->Node1Tail;
        const UCHAR *n1Slot0 = (const UCHAR *)&Ext->Node1Ring[n1Tail % VC7_NODE1_RING_SIZE];
        const UCHAR *n1Slot1 = (const UCHAR *)&Ext->Node1Ring[(n1Tail + 1UL) % VC7_NODE1_RING_SIZE];
        __prefetch((const void *)&Ext->Node1Lock);
        __prefetch((const void *)&Ext->Node1Head);
        __prefetch((const void *)n1Slot0);
        __prefetch((const void *)(n1Slot0 + 64));
        __prefetch((const void *)(n1Slot0 + 128));
        __prefetch((const void *)n1Slot1);
        __prefetch((const void *)(n1Slot1 + 64));
        __prefetch((const void *)(n1Slot1 + 128));
    }
}

_Use_decl_annotations_
VOID
Vc7PumpDxgkNotify(
    PVC7_DEVICE_EXTENSION Ext
)
{
    if (Ext == NULL || Ext->DxgkDeviceHandle == NULL ||
        !Ext->Started || Ext->Removing || !Ext->FullWddmMode || !Ext->Node0Ready) {
        return;
    }

    for (;;) {
        DXGKARGCB_NOTIFY_INTERRUPT_DATA notify;
        BOOLEAN haveNotify = FALSE;
        BOOLEAN wasNode0Notify = FALSE;
        BOOLEAN wasNode1Notify = FALSE;
        BOOLEAN wasPreemptNotify = FALSE;
        VC7_NOTIFY_SYNC_CTX syncCtx;
        BOOLEAN retVal = FALSE;
        NTSTATUS st;
        LONG pendSnap;

        pendSnap = InterlockedCompareExchange(&Ext->PendingNotifyFlags, 0L, 0L);
        if (pendSnap == 0L) {
            return;
        }

        /* Strictly 1 interrupt notification per Vc7DpcRoutine invocation on dedicated CPU 3 */
        if (InterlockedCompareExchange(&Ext->DxgkDpcPending, 1L, 0L) != 0L) {
            return;
        }

        RtlZeroMemory(&notify, sizeof(notify));

        /* 1. Hardware CRTC_VSYNC / CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2 priority channel */
        {
            LONG vsFlags = InterlockedCompareExchange(&Ext->PendingNotifyFlags, 0L, 0L);
            for (ULONG vt = 0UL; vt < VC7_MAX_DISPLAY_TARGETS; vt++) {
                LONG bit = (vt == 0UL) ? VC7_NOTIFY_PEND_VSYNC0 : VC7_NOTIFY_PEND_VSYNC1;
                if ((vsFlags & bit) != 0L &&
                    (InterlockedAnd(&Ext->PendingNotifyFlags, ~bit) & bit) != 0L) {
                    (VOID)InterlockedExchange(&Ext->Targets[vt].UpdatesSinceVsync, 0L);
                    if (Ext->OsVsyncInterruptEnabled && Ext->DesiredPvVsync[vt]) {
                        if (Ext->PendingVsyncUseMpo2[vt]) {
                            ULONG cnt = Ext->PendingMpoVsyncCount[vt];
                            ULONGLONG vsyncOsQpc = Ext->PendingVsyncQpc[vt];
                            if (vsyncOsQpc == 0ULL) {
                                ULONGLONG isrCnt   = (ULONGLONG)ReadNoFence64(&Ext->PendingVsyncCntpct[vt]);
                                ULONGLONG curCnt   = Vc7ReadCntpct();
                                ULONGLONG curOsQpc = (ULONGLONG)KeQueryPerformanceCounter(NULL).QuadPart;
                                ULONGLONG lag      = (isrCnt != 0ULL && curCnt > isrCnt &&
                                                      Ext->QpcFrequency > 0ULL &&
                                                      (curCnt - isrCnt) < Ext->QpcFrequency)
                                                         ? (curCnt - isrCnt)
                                                         : 0ULL;
                                vsyncOsQpc = (curOsQpc > lag) ? (curOsQpc - lag) : curOsQpc;
                            }
                            if (cnt == 0UL || cnt > VC7_MPO_MAX_PLANES) {
                                cnt = 1UL;
                                Ext->ActiveMpoVsyncInfo[vt][0].LayerIndex  = 0UL;
                                Ext->ActiveMpoVsyncInfo[vt][0].PresentId   = 0ULL;
                                Ext->ActiveMpoVsyncInfo[vt][0].Flags.Value = 0U;
                            } else {
                                RtlCopyMemory(Ext->ActiveMpoVsyncInfo[vt], Ext->PendingMpoVsyncInfo[vt],
                                              cnt * sizeof(DXGK_MULTIPLANE_OVERLAY_VSYNC_INFO2));
                            }
                            notify.InterruptType = DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2;
                            notify.CrtcVsyncWithMultiPlaneOverlay2.VidPnTargetId = vt;
                            notify.CrtcVsyncWithMultiPlaneOverlay2.PhysicalAdapterMask = 1UL;
                            notify.CrtcVsyncWithMultiPlaneOverlay2.MultiPlaneOverlayVsyncInfoCount = cnt;
                            notify.CrtcVsyncWithMultiPlaneOverlay2.pMultiPlaneOverlayVsyncInfo =
                                &Ext->ActiveMpoVsyncInfo[vt][0];
                            notify.CrtcVsyncWithMultiPlaneOverlay2.GpuFrequency =
                                (Ext->QpcFrequency > 0ULL) ? Ext->QpcFrequency : 54000000ULL;
                            notify.CrtcVsyncWithMultiPlaneOverlay2.GpuClockCounter = vsyncOsQpc;
                            notify.Flags.ValidPhysicalAdapterMask = 1U;
                        } else {
                            notify.InterruptType                  = DXGK_INTERRUPT_CRTC_VSYNC;
                            notify.CrtcVsync.VidPnTargetId        = vt;
                            notify.CrtcVsync.PhysicalAddress      = Ext->PendingVsyncPhys[vt];
                            notify.CrtcVsync.PhysicalAdapterMask  = 1UL;
                            notify.Flags.ValidPhysicalAdapterMask = 1U;
                        }
                        haveNotify = TRUE;
                        break;
                    }
                }
            }
        }

        /* 2. Single-in-flight Node 0 completion / preemption channel (zero stale-fence race) */
        if (!haveNotify &&
            (InterlockedAnd(&Ext->PendingNotifyFlags, ~VC7_NOTIFY_PEND_NODE0) & VC7_NOTIFY_PEND_NODE0) != 0L) {
            KIRQL oldIrql;
            BOOLEAN staleNode0Kick = FALSE;

            KeAcquireSpinLock(&Ext->Node0Lock, &oldIrql);
            if (Ext->Node0Notifying) {
                if (Ext->PendingNotifyCompleted) {
                    notify.InterruptType                  = DXGK_INTERRUPT_DMA_COMPLETED;
                    notify.DmaCompleted.SubmissionFenceId = Ext->PendingCompletedFenceId;
                    notify.DmaCompleted.NodeOrdinal       = 0;
                    notify.DmaCompleted.EngineOrdinal     = 0;
                    Ext->PendingNotifyCompleted           = FALSE;
                    haveNotify                            = TRUE;
                    wasNode0Notify                        = TRUE;
                } else if (Ext->PendingNotifyPreempt) {
                    Ext->PendingNotifyPreempt = FALSE;
                    if (Ext->PreemptPending && !Ext->Node0JobRunning && Ext->Node0Head == Ext->Node0Tail) {
                        notify.InterruptType                     = DXGK_INTERRUPT_DMA_PREEMPTED;
                        notify.DmaPreempted.PreemptionFenceId    = Ext->PendingPreemptFenceId;
                        notify.DmaPreempted.LastCompletedFenceId = Ext->Node0LastCompletedFence;
                        notify.DmaPreempted.NodeOrdinal          = 0;
                        notify.DmaPreempted.EngineOrdinal        = 0;
                        haveNotify                               = TRUE;
                        wasNode0Notify                           = TRUE;
                        wasPreemptNotify                         = TRUE;
                    } else {
                        Ext->Node0Notifying = FALSE;
                        staleNode0Kick      = (Ext->PreemptPending || (!Ext->Node0JobRunning && Ext->Node0Head != Ext->Node0Tail));
                    }
                } else {
                    Ext->Node0Notifying = FALSE;
                    staleNode0Kick      = (Ext->PreemptPending || (!Ext->Node0JobRunning && Ext->Node0Head != Ext->Node0Tail));
                }
            }
            KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);

            if (staleNode0Kick) {
                Vc7Node0RequestKick(Ext);
            }
        }

        /* 3. Single-in-flight Node 1 (BRCM2716 HEVC) completion / preemption channel */
        if (!haveNotify &&
            (InterlockedAnd(&Ext->PendingNotifyFlags, ~VC7_NOTIFY_PEND_NODE1) & VC7_NOTIFY_PEND_NODE1) != 0L) {
            KIRQL oldIrql;
            BOOLEAN staleNode1Kick = FALSE;

            KeAcquireSpinLock(&Ext->Node1Lock, &oldIrql);
            if (Ext->Node1Notifying) {
                if (Ext->Node1PendingNotifyCompleted) {
                    notify.InterruptType                  = DXGK_INTERRUPT_DMA_COMPLETED;
                    notify.DmaCompleted.SubmissionFenceId = Ext->Node1PendingCompletedFenceId;
                    notify.DmaCompleted.NodeOrdinal       = VC7_NODE_HEVC;
                    notify.DmaCompleted.EngineOrdinal     = 0;
                    Ext->Node1PendingNotifyCompleted      = FALSE;
                    haveNotify                            = TRUE;
                    wasNode1Notify                        = TRUE;
                } else if (Ext->Node1PendingNotifyPreempt) {
                    Ext->Node1PendingNotifyPreempt = FALSE;
                    if (Ext->Node1PreemptPending && !Ext->Node1JobRunning &&
                        !Ext->Node1P1Active && !Ext->Node1P2Active &&
                        Ext->Node1Head == Ext->Node1Tail) {
                        notify.InterruptType                     = DXGK_INTERRUPT_DMA_PREEMPTED;
                        notify.DmaPreempted.PreemptionFenceId    = Ext->Node1PendingPreemptFenceId;
                        notify.DmaPreempted.LastCompletedFenceId = Ext->Node1LastCompletedFence;
                        notify.DmaPreempted.NodeOrdinal          = VC7_NODE_HEVC;
                        notify.DmaPreempted.EngineOrdinal        = 0;
                        haveNotify                               = TRUE;
                        wasNode1Notify                           = TRUE;
                        wasPreemptNotify                         = TRUE;
                    } else {
                        Ext->Node1Notifying = FALSE;
                        staleNode1Kick      = (Ext->Node1PreemptPending ||
                                               ((!Ext->Node1JobRunning || (Ext->Node1P2Active && !Ext->Node1P1Active)) &&
                                                Ext->Node1Head != Ext->Node1Tail));
                    }
                } else {
                    Ext->Node1Notifying = FALSE;
                    staleNode1Kick      = (Ext->Node1PreemptPending ||
                                           ((!Ext->Node1JobRunning || (Ext->Node1P2Active && !Ext->Node1P1Active)) &&
                                            Ext->Node1Head != Ext->Node1Tail));
                }
            }
            KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);

            if (staleNode1Kick) {
                Vc7Node1RequestKick(Ext);
            }
        }

        if (!haveNotify) {
            (VOID)InterlockedExchange(&Ext->DxgkDpcPending, 0L);
            if (InterlockedExchange(&Ext->DeferNode0Kick, 0L) != 0L && Ext->Node0Ready) {
                (VOID)KeInsertQueueDpc(&Ext->Node0Dpc, NULL, NULL);
            }
            if (InterlockedExchange(&Ext->DeferNode1Kick, 0L) != 0L && Ext->Node1Ready) {
                (VOID)KeInsertQueueDpc(&Ext->Node1Dpc, NULL, NULL);
            }
            if (InterlockedCompareExchange(&Ext->PendingNotifyFlags, 0L, 0L) != 0L) {
                continue;
            }
            return;
        }

        if (!Ext->Started || Ext->Removing) {
            if (wasNode0Notify) {
                KIRQL oldIrql;
                KeAcquireSpinLock(&Ext->Node0Lock, &oldIrql);
                Ext->Node0Notifying = FALSE;
                KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
            }
            if (wasNode1Notify) {
                KIRQL oldIrql;
                KeAcquireSpinLock(&Ext->Node1Lock, &oldIrql);
                Ext->Node1Notifying = FALSE;
                KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
            }
            (VOID)InterlockedExchange(&Ext->DxgkDpcPending, 0L);
            (VOID)InterlockedExchange(&Ext->DeferNode0Kick, 0L);
            (VOID)InterlockedExchange(&Ext->DeferNode1Kick, 0L);
            return;
        }

        RtlZeroMemory(&syncCtx, sizeof(syncCtx));
        syncCtx.Ext      = Ext;
        syncCtx.Notify   = notify;
        syncCtx.QueueDpc = TRUE;

        st = Ext->DxgkInterface.DxgkCbSynchronizeExecution(
            Ext->DxgkDeviceHandle,
            Vc7Node0NotifySyncCallback,
            &syncCtx,
            0,
            &retVal
        );
        Ext->LastSyncNotifyStatus = st;
        if (!NT_SUCCESS(st) || !retVal) {
            Vc7TraceSlot(Ext, 14, VC7_TRACE_RED);
            (VOID)InterlockedExchange(&Ext->DxgkDpcPending, 0L);
            if (InterlockedExchange(&Ext->DeferNode0Kick, 0L) != 0L && Ext->Node0Ready) {
                (VOID)KeInsertQueueDpc(&Ext->Node0Dpc, NULL, NULL);
            }
            if (InterlockedExchange(&Ext->DeferNode1Kick, 0L) != 0L && Ext->Node1Ready) {
                (VOID)KeInsertQueueDpc(&Ext->Node1Dpc, NULL, NULL);
            }
        }

        if (wasNode0Notify) {
            KIRQL oldIrql;
            BOOLEAN needKick;
            KeAcquireSpinLock(&Ext->Node0Lock, &oldIrql);
            if (wasPreemptNotify &&
                Ext->PendingPreemptFenceId == syncCtx.Notify.DmaPreempted.PreemptionFenceId) {
                Ext->PreemptPending = FALSE;
            }
            Ext->Node0Notifying = FALSE;
            needKick = (Ext->PreemptPending || (!Ext->Node0JobRunning && Ext->Node0Head != Ext->Node0Tail));
            KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
            if (needKick) {
                if (NT_SUCCESS(st) && retVal &&
                    InterlockedCompareExchange(&Ext->DxgkDpcPending, 0L, 0L) != 0L) {
                    (VOID)InterlockedExchange(&Ext->DeferNode0Kick, 1L);
                    if (InterlockedCompareExchange(&Ext->DxgkDpcPending, 0L, 0L) == 0L &&
                        InterlockedExchange(&Ext->DeferNode0Kick, 0L) != 0L) {
                        (VOID)KeInsertQueueDpc(&Ext->Node0Dpc, NULL, NULL);
                    }
                } else {
                    Vc7Node0RequestKick(Ext);
                }
            }
        }

        if (wasNode1Notify) {
            KIRQL oldIrql;
            BOOLEAN needKick;
            KeAcquireSpinLock(&Ext->Node1Lock, &oldIrql);
            if (wasPreemptNotify &&
                Ext->Node1PendingPreemptFenceId == syncCtx.Notify.DmaPreempted.PreemptionFenceId) {
                Ext->Node1PreemptPending = FALSE;
            }
            Ext->Node1Notifying = FALSE;
            needKick = (Ext->Node1PreemptPending ||
                        ((!Ext->Node1JobRunning || (Ext->Node1P2Active && !Ext->Node1P1Active)) &&
                         Ext->Node1Head != Ext->Node1Tail));
            KeReleaseSpinLock(&Ext->Node1Lock, oldIrql);
            if (needKick) {
                if (NT_SUCCESS(st) && retVal &&
                    InterlockedCompareExchange(&Ext->DxgkDpcPending, 0L, 0L) != 0L) {
                    (VOID)InterlockedExchange(&Ext->DeferNode1Kick, 1L);
                    if (InterlockedCompareExchange(&Ext->DxgkDpcPending, 0L, 0L) == 0L &&
                        InterlockedExchange(&Ext->DeferNode1Kick, 0L) != 0L) {
                        (VOID)KeInsertQueueDpc(&Ext->Node1Dpc, NULL, NULL);
                    }
                } else {
                    Vc7Node1RequestKick(Ext);
                }
            }
        }

        if (NT_SUCCESS(st) && retVal) {
            Vc7PrefetchDxgkDpcState(Ext);
            return;
        }

        /* SyncCallback rejected this notification (e.g. OsVsyncInterruptEnabled went FALSE right
         * as DWM idled VSync while a Node 0/1 completion was also queued in PendingNotifyFlags).
         * Since DxgkCbQueueDpc was NOT invoked, loop immediately to pump any remaining bits! */
        if (InterlockedCompareExchange(&Ext->PendingNotifyFlags, 0L, 0L) != 0L) {
            continue;
        }
        return;
    }
}

static VOID
Vc7V3dCoreWaitL2t(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ ULONG BitMask
)
{
    __dmb(_ARM64_BARRIER_OSH);
    for (ULONG fast = 0; fast < 16UL; fast++) {
        if ((Vc7MmioRead32NoFence(Ext, Vc7MmioV3dCore0, V3D_CTL_L2TCACTL) & BitMask) == 0) {
            return;
        }
        __yield();
    }
    for (ULONG i = 0; i < 1000UL; i++) {
        if ((Vc7MmioRead32NoFence(Ext, Vc7MmioV3dCore0, V3D_CTL_L2TCACTL) & BitMask) == 0) {
            break;
        }
        KeStallExecutionProcessor(1);
    }
}

static VOID
Vc7V3dInvalidateCoreCaches(
    _In_ const VC7_DEVICE_EXTENSION *Ext
)
{
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_CTL_L2TFLSTA, 0UL);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_CTL_L2TFLEND, 0x7FFFFFFFUL);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_CTL_L2TCACTL, V3D_L2TCACTL_L2TFLS | V3D_L2TCACTL_FLM_FLUSH);
    Vc7V3dCoreWaitL2t(Ext, V3D_L2TCACTL_L2TFLS);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_CTL_SLCACTL, 0xFFFFFFFFUL);
    __dmb(_ARM64_BARRIER_OSH);
}

static VOID
Vc7V3dInvalidateBinnedTileCaches(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ const VC7_CMD_PACKET *Pkt
)
{
    if (Pkt->u.Cl.QmaVa != 0ULL && Pkt->u.Cl.QmsBytes > 0UL) {
        ULONG qmaStart = (ULONG)Pkt->u.Cl.QmaVa;
        ULONGLONG end64 = (ULONGLONG)qmaStart + (ULONGLONG)Pkt->u.Cl.QmsBytes + 63ULL;
        ULONG qmaEnd = (end64 <= 0xFFFFFFFFULL) ? (ULONG)end64 : 0xFFFFFFFFUL;
        Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_CTL_L2TFLSTA, qmaStart);
        Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_CTL_L2TFLEND, qmaEnd);
        Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_CTL_L2TCACTL, V3D_L2TCACTL_L2TFLS | V3D_L2TCACTL_FLM_FLUSH);
        Vc7V3dCoreWaitL2t(Ext, V3D_L2TCACTL_L2TFLS);
    }
    if (Pkt->u.Cl.QtsVa != 0UL) {
        ULONG qtsStart = Pkt->u.Cl.QtsVa & ~0x3FUL;
        ULONGLONG qtsLen = (Pkt->u.Cl.QtsBytes != 0UL) ? (ULONGLONG)Pkt->u.Cl.QtsBytes : 0x40000ULL;
        ULONGLONG end64 = (ULONGLONG)qtsStart + qtsLen + 63ULL;
        ULONG qtsEnd = (end64 <= 0xFFFFFFFFULL) ? (ULONG)end64 : 0xFFFFFFFFUL;
        Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_CTL_L2TFLSTA, qtsStart);
        Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_CTL_L2TFLEND, qtsEnd);
        Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_CTL_L2TCACTL, V3D_L2TCACTL_L2TFLS | V3D_L2TCACTL_FLM_FLUSH);
        Vc7V3dCoreWaitL2t(Ext, V3D_L2TCACTL_L2TFLS);
    }
    {
        LONG ovfChunks = Ext->OverflowNextChunk;
        if (ovfChunks > 0L) {
            ULONG clamped = ((ULONG)ovfChunks <= Ext->OverflowChunkCount) ? (ULONG)ovfChunks : Ext->OverflowChunkCount;
            ULONG ovfBytes = clamped * VC7_OVERFLOW_CHUNK_BYTES;
            if (ovfBytes > 0UL) {
                Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_CTL_L2TFLSTA, VC7_KMD_VA_OVERFLOW);
                Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_CTL_L2TFLEND, VC7_KMD_VA_OVERFLOW + ovfBytes);
                Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_CTL_L2TCACTL, V3D_L2TCACTL_L2TFLS | V3D_L2TCACTL_FLM_FLUSH);
                Vc7V3dCoreWaitL2t(Ext, V3D_L2TCACTL_L2TFLS);
            }
        }
    }
}

static VOID
Vc7V3dFlushTmuWriteCache(
    _In_ const VC7_DEVICE_EXTENSION *Ext
)
{
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_CTL_L2TCACTL, V3D_L2TCACTL_TMUWCF);
    Vc7V3dCoreWaitL2t(Ext, V3D_L2TCACTL_TMUWCF);
}

static VOID
Vc7V3dFlushCoreCaches(
    _In_ const VC7_DEVICE_EXTENSION *Ext
)
{
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_CTL_L2TCACTL, V3D_L2TCACTL_TMUWCF);
    Vc7V3dCoreWaitL2t(Ext, V3D_L2TCACTL_TMUWCF);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_CTL_L2TFLSTA, 0UL);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_CTL_L2TFLEND, 0x7FFFFFFFUL);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_CTL_L2TCACTL, V3D_L2TCACTL_L2TFLS | V3D_L2TCACTL_FLM_CLEAN);
    Vc7V3dCoreWaitL2t(Ext, V3D_L2TCACTL_L2TFLS);
}

_Use_decl_annotations_
VOID
Vc7Node0EnableHwIrqs(
    const VC7_DEVICE_EXTENSION *Ext
)
{
    if (InterlockedCompareExchange(&((PVC7_DEVICE_EXTENSION)Ext)->V3dMmioActive, 0, 0) == 0) {
        return;
    }

    /* Mask everything first, clear stale status, then unmask ONLY our handled V3D 7.1 bits */
    Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_HUB_INT_MSK_SET, ~VC7_V3D_HUB_IRQ_ENABLE_MASK);
    Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_HUB_INT_CLR, 0xFFFFFFFFUL);
    (VOID)InterlockedExchange(
        &((PVC7_DEVICE_EXTENSION)Ext)->V3dHubActiveIrqMask,
        (LONG)VC7_V3D_HUB_IRQ_ENABLE_MASK
    );
    Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_HUB_INT_MSK_CLR, VC7_V3D_HUB_IRQ_ENABLE_MASK);

    Vc7MmioWrite32(Ext, Vc7MmioV3dCore0, V3D_CTL_INT_MSK_SET, ~VC7_V3D_CORE_IRQ_ENABLE_MASK);
    Vc7MmioWrite32(Ext, Vc7MmioV3dCore0, V3D_CTL_INT_CLR, 0xFFFFFFFFUL);
    (VOID)InterlockedExchange(
        &((PVC7_DEVICE_EXTENSION)Ext)->V3dCoreActiveIrqMask,
        (LONG)VC7_V3D_CORE_IRQ_ENABLE_MASK
    );
    Vc7MmioWrite32(Ext, Vc7MmioV3dCore0, V3D_CTL_INT_MSK_CLR, VC7_V3D_CORE_IRQ_ENABLE_MASK);
}

static VOID
Vc7Node0DisableHwIrqs(
    _In_ const VC7_DEVICE_EXTENSION *Ext
)
{
    (VOID)InterlockedExchange(&((PVC7_DEVICE_EXTENSION)Ext)->V3dHubActiveIrqMask, 0);
    (VOID)InterlockedExchange(&((PVC7_DEVICE_EXTENSION)Ext)->V3dCoreActiveIrqMask, 0);
    if (InterlockedCompareExchange(&((PVC7_DEVICE_EXTENSION)Ext)->V3dMmioActive, 0, 0) == 0) {
        return;
    }

    Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_HUB_INT_MSK_SET, 0xFFFFFFFFUL);
    Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_HUB_INT_CLR, 0xFFFFFFFFUL);
    Vc7MmioWrite32(Ext, Vc7MmioV3dCore0, V3D_CTL_INT_MSK_SET, 0xFFFFFFFFUL);
    Vc7MmioWrite32(Ext, Vc7MmioV3dCore0, V3D_CTL_INT_CLR, 0xFFFFFFFFUL);
}

static KDEFERRED_ROUTINE Vc7Node0DpcRoutine;
static KDEFERRED_ROUTINE Vc7DxgkNotifyDpcRoutine;

_Use_decl_annotations_
static VOID
Vc7DxgkNotifyDpcRoutine(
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

    if (ext != NULL && ext->Started && !ext->Removing && ext->Node0Ready) {
        Vc7PumpDxgkNotify(ext);
    }
}

_Use_decl_annotations_
static VOID
Vc7Node0DpcRoutine(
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

    if (ext != NULL && ext->Started && !ext->Removing && ext->Node0Ready) {
        Vc7Node0DpcProcess(ext);
    }
}

_Use_decl_annotations_
NTSTATUS
Vc7Node0Initialize(
    PVC7_DEVICE_EXTENSION Ext
)
{
    if (Ext == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    Ext->Node0Ring = (PVC7_NODE0_JOB)ExAllocatePool2(
        POOL_FLAG_NON_PAGED,
        sizeof(VC7_NODE0_JOB) * VC7_NODE0_RING_SIZE,
        VC7_POOL_TAG
    );
    if (Ext->Node0Ring == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    /* Pre-allocate up to 16 MB (64 x 256 KB, fallback 4 MB = 16 x 256 KB) contiguous INT_OUTOMEM pool */
    {
        static const ULONG s_ChunkCounts[2] = { VC7_OVERFLOW_CHUNK_COUNT, 16UL };
        Ext->BinnerOverflowVirt  = NULL;
        Ext->BinnerOverflowBytes = 0;
        Ext->OverflowChunkCount  = 0;
        for (ULONG idx = 0; idx < RTL_NUMBER_OF(s_ChunkCounts); idx++) {
            SIZE_T tryBytes = (SIZE_T)s_ChunkCounts[idx] * VC7_OVERFLOW_CHUNK_BYTES;
            Ext->BinnerOverflowVirt = Vc7AllocContiguous40Bit(
                tryBytes,
                MmWriteCombined,
                &Ext->BinnerOverflowPhys
            );
            if (Ext->BinnerOverflowVirt != NULL) {
                Ext->BinnerOverflowBytes = tryBytes;
                Ext->OverflowChunkCount  = s_ChunkCounts[idx];
                break;
            }
        }
    }
    if (Ext->BinnerOverflowVirt == NULL) {
        Ext->BinnerOverflowBytes = 0;
        Ext->OverflowChunkCount  = 0;
        ExFreePoolWithTag(Ext->Node0Ring, VC7_POOL_TAG);
        Ext->Node0Ring = NULL;
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    /* Map overflow ring into KMD internal GPU VA [0x7EC80000 .. 0x7FC7FFFF] and clone KMD PDEs into 8-slot HW PT pool */
    if (Ext->MmuPtVirt != NULL) {
        Vc7V3dMmuMapRange(Ext, VC7_KMD_VA_OVERFLOW, Ext->BinnerOverflowPhys, Ext->BinnerOverflowBytes);
        __dsb(_ARM64_BARRIER_SY);
        Vc7MmuInitHwPtPool(Ext);
    }

    Ext->Node0Head               = 0;
    Ext->Node0Tail               = 0;
    Ext->Node0ActiveSlot         = 0;
    Ext->Node0JobRunning         = FALSE;
    Ext->Node0Notifying          = FALSE;
    Ext->Node0ActiveHw           = VC7_NODE0_HW_NONE;
    Ext->PendingV3dHubIrq        = 0;
    Ext->PendingV3dCoreIrq       = 0;
    Ext->PendingV3dFault         = 0;
    Ext->OverflowNextChunk       = 0;
    Ext->OverflowMaskCapped      = 0;
    Ext->Node0LastSubmittedFence = 0;
    Ext->Node0LastCompletedFence = 0;
    Ext->Node0EngineHung         = 0;
    Ext->Node0DpcRescan          = 0;
    Ext->InDxgkDpc               = 0;
    Ext->DeferNode0Kick          = 0;
    Ext->PendingNotifyFlags      = 0;
    Ext->PendingNotifyCompleted  = FALSE;
    Ext->PendingCompletedFenceId = 0;
    Ext->PendingNotifyPreempt    = FALSE;
    Ext->PreemptPending          = FALSE;
    Ext->PendingPreemptFenceId   = 0;
    Ext->DxgkDpcPending          = 0;

    KeInitializeDpc(&Ext->Node0Dpc, Vc7Node0DpcRoutine, Ext);
    KeInitializeDpc(&Ext->DxgkNotifyDpc, Vc7DxgkNotifyDpcRoutine, Ext);
    KeSetImportanceDpc(&Ext->Node0Dpc, HighImportance);
    KeSetImportanceDpc(&Ext->DxgkNotifyDpc, HighImportance);
    if (KeQueryActiveProcessorCountEx(ALL_PROCESSOR_GROUPS) >= 4UL) {
        PROCESSOR_NUMBER procNum = { 0 };
        procNum.Group  = 0;
        procNum.Number = 1;
        /* Keep Node0Dpc on CPU 1 alongside Vc7InterruptRoutine & HvsFlipDpc (zero cross-core MMIO),
         * and isolate DxgkNotifyDpc (+ Vc7DpcRoutine) onto 0-ISR CPU 3 so VidSchDdiNotifyDpc is
         * never preempted by CPU 1's V3D/PV hardware interrupts. */
        (VOID)KeSetTargetProcessorDpcEx(&Ext->Node0Dpc, &procNum);
        procNum.Number = 3;
        (VOID)KeSetTargetProcessorDpcEx(&Ext->DxgkNotifyDpc, &procNum);
    }

    if (Ext->TfuReady && Vc7V3dSmsEnsureAwake(Ext)) {
        Vc7V3dMmuConfigureAndFlush(Ext, V3D_MMU_PAGE_SHIFT);
        Ext->Node0Ready = TRUE;
    } else {
        /* Still allow WDDM 2.7 software/paging paths if V3D SMS did not respond */
        Ext->Node0Ready = TRUE;
    }

    return STATUS_SUCCESS;
}

_Use_decl_annotations_
VOID
Vc7Node0Shutdown(
    PVC7_DEVICE_EXTENSION Ext
)
{
    if (Ext == NULL) {
        return;
    }

    Ext->Node0Ready = FALSE;
    (VOID)InterlockedExchange(&Ext->Node0ActiveHw, VC7_NODE0_HW_NONE);
    (VOID)InterlockedExchange(&Ext->PendingNotifyFlags, 0L);
    (VOID)KeRemoveQueueDpc(&Ext->Node0Dpc);
    (VOID)KeRemoveQueueDpc(&Ext->DxgkNotifyDpc);
    Vc7Node0DisableHwIrqs(Ext);
    Vc7MmuFreeHwPtPool(Ext);

    if (Ext->BinnerOverflowVirt != NULL) {
        MmFreeContiguousMemorySpecifyCache(Ext->BinnerOverflowVirt, Ext->BinnerOverflowBytes, MmWriteCombined);
        Ext->BinnerOverflowVirt          = NULL;
        Ext->BinnerOverflowPhys.QuadPart = 0;
        Ext->BinnerOverflowBytes         = 0;
    }

    if (Ext->Node0Ring != NULL) {
        ExFreePoolWithTag(Ext->Node0Ring, VC7_POOL_TAG);
        Ext->Node0Ring = NULL;
    }
}

/* =========================================================================
 * DIRQL Interrupt Handler for V3D 7.1.6 Hub (GIC 281) & Core 0 (GIC 282)
 * ========================================================================= */

_Use_decl_annotations_
BOOLEAN
Vc7Node0HandleCoreInterrupt(
    PVC7_DEVICE_EXTENSION Ext,
    PBOOLEAN OutQueueDpc
)
{
    ULONG coreMask, coreSts;

    *OutQueueDpc = FALSE;

    if (Ext == NULL || !Ext->Node0Ready ||
        Ext->Mmio[Vc7MmioV3dCore0].Virt == NULL ||
        InterlockedCompareExchange(&Ext->V3dMmioActive, 0, 0) == 0) {
        return FALSE;
    }

    /* Single nGnRnE MMIO read without DSB SY WC-drain stall */
    coreMask = (ULONG)Ext->V3dCoreActiveIrqMask;
    if (coreMask == 0UL) {
        return FALSE;
    }
    coreSts = Vc7MmioRead32NoFence(Ext, Vc7MmioV3dCore0, V3D_CTL_INT_STS) & coreMask;
    if (coreSts == 0UL) {
        return FALSE;
    }

    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_CTL_INT_CLR, coreSts);

    /* O(1) deterministic INT_OUTOMEM feed from pre-allocated 256 KB binner overflow ring */
    if ((coreSts & V3D_CTL_INT_OUTOMEM) != 0) {
        LONG chunk = InterlockedIncrement(&Ext->OverflowNextChunk) - 1L;
        if (chunk >= 0 && (ULONG)chunk < Ext->OverflowChunkCount) {
            ULONG spillVa = VC7_KMD_VA_OVERFLOW + ((ULONG)chunk * VC7_OVERFLOW_CHUNK_BYTES);
            Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_PTB_BPOA, spillVa);
            Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_PTB_BPOS, VC7_OVERFLOW_CHUNK_BYTES);
            (VOID)InterlockedIncrement64(&Ext->OutomemSpillCount);
        } else {
            /* All overflow chunks exhausted: mask OUTOMEM to prevent IRQ storm & fault job */
            (VOID)InterlockedAnd(&Ext->V3dCoreActiveIrqMask, ~(LONG)V3D_CTL_INT_OUTOMEM);
            Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_CTL_INT_MSK_SET, V3D_CTL_INT_OUTOMEM);
            (VOID)InterlockedExchange(&Ext->OverflowMaskCapped, 1);
            (VOID)InterlockedOr(&Ext->PendingV3dFault, (LONG)V3D_CTL_INT_OUTOMEM);
            *OutQueueDpc = TRUE;
        }
    }

    if ((coreSts & (V3D_CTL_INT_FLDONE | V3D_CTL_INT_FRDONE | V3D_CTL_INT_CSDDONE_V71)) != 0) {
        if ((coreSts & V3D_CTL_INT_OUTOMEM) == 0) {
            (VOID)InterlockedCompareExchange(&Ext->Node0ActiveHw, VC7_NODE0_HW_NONE, VC7_NODE0_HW_CORE0);
        }
        (VOID)InterlockedOr(
            &Ext->PendingV3dCoreIrq,
            (LONG)(coreSts & (V3D_CTL_INT_FLDONE | V3D_CTL_INT_FRDONE | V3D_CTL_INT_CSDDONE_V71))
        );
        *OutQueueDpc = TRUE;
    }

    return TRUE;
}

_Use_decl_annotations_
BOOLEAN
Vc7Node0HandleHubInterrupt(
    PVC7_DEVICE_EXTENSION Ext,
    PBOOLEAN OutQueueDpc
)
{
    ULONG hubMask, hubSts;

    *OutQueueDpc = FALSE;

    if (Ext == NULL || !Ext->Node0Ready ||
        Ext->Mmio[Vc7MmioV3dHub].Virt == NULL ||
        InterlockedCompareExchange(&Ext->V3dMmioActive, 0, 0) == 0) {
        return FALSE;
    }

    /* Single nGnRnE MMIO read without DSB SY WC-drain stall */
    hubMask = (ULONG)Ext->V3dHubActiveIrqMask;
    if (hubMask == 0UL) {
        return FALSE;
    }
    hubSts = Vc7MmioRead32NoFence(Ext, Vc7MmioV3dHub, V3D_HUB_INT_STS) & hubMask;
    if (hubSts == 0UL) {
        return FALSE;
    }

    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dHub, V3D_HUB_INT_CLR, hubSts);

    if ((hubSts & (V3D_HUB_INT_MMU_WRV | V3D_HUB_INT_MMU_PTI |
                   V3D_HUB_INT_MMU_CAP | V3D_HUB_INT_GMPV)) != 0) {
        /* Mask MMU fault bits immediately so a faulting engine cannot storm GIC 281 */
        const ULONG mmuBits = V3D_HUB_INT_MMU_WRV | V3D_HUB_INT_MMU_PTI |
                              V3D_HUB_INT_MMU_CAP | V3D_HUB_INT_GMPV;
        ULONG vioAddr, vioId, mmuCtl, gmpSts, gmpVio;
        LONGLONG faultNum;

        (VOID)InterlockedAnd(&Ext->V3dHubActiveIrqMask, ~(LONG)mmuBits);
        Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dHub, V3D_HUB_INT_MSK_SET, mmuBits);

        vioAddr = Vc7MmioRead32NoFence(Ext, Vc7MmioV3dHub, V3D_MMU_VIO_ADDR);
        vioId   = Vc7MmioRead32NoFence(Ext, Vc7MmioV3dHub, V3D_MMU_VIO_ID);
        mmuCtl  = Vc7MmioRead32NoFence(Ext, Vc7MmioV3dHub, V3D_MMU_CTL);
        gmpSts  = Vc7MmioRead32NoFence(Ext, Vc7MmioV3dHub, V3D_V7_GMP_STATUS);
        gmpVio  = Vc7MmioRead32NoFence(Ext, Vc7MmioV3dHub, V3D_V7_GMP_VIO_ADDR);

        /* W1C-clear latched MMU fault status bits per Linux v3d_irq.c */
        Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dHub, V3D_MMU_CTL, mmuCtl);

        Ext->LastMmuVioAddr         = vioAddr;
        Ext->LastMmuFaultHubSts     = hubSts;
        Ext->LastMmuFaultVioId      = vioId;
        Ext->LastMmuFaultMmuCtl     = mmuCtl;
        Ext->LastMmuFaultGmpSts     = gmpSts;
        Ext->LastMmuFaultGmpVioAddr = gmpVio;

        faultNum = InterlockedIncrement64(&Ext->MmuFaultCount);
        if (faultNum == 1LL) {
            Ext->FirstMmuFaultHubSts     = hubSts;
            Ext->FirstMmuFaultVioAddr    = vioAddr;
            Ext->FirstMmuFaultVioId      = vioId;
            Ext->FirstMmuFaultMmuCtl     = mmuCtl;
            Ext->FirstMmuFaultGmpSts     = gmpSts;
            Ext->FirstMmuFaultGmpVioAddr = gmpVio;
        }

        (VOID)InterlockedOr(&Ext->PendingV3dFault, (LONG)hubSts);
        *OutQueueDpc = TRUE;
    }

    if ((hubSts & V3D_HUB_INT_TFUC) != 0) {
        (VOID)InterlockedCompareExchange(&Ext->Node0ActiveHw, VC7_NODE0_HW_NONE, VC7_NODE0_HW_HUB);
        (VOID)InterlockedOr(&Ext->PendingV3dHubIrq, (LONG)(hubSts & V3D_HUB_INT_TFUC));
        *OutQueueDpc = TRUE;
    }

    return TRUE;
}

_Use_decl_annotations_
BOOLEAN
Vc7Node0HandleInterrupt(
    PVC7_DEVICE_EXTENSION Ext,
    PBOOLEAN OutQueueDpc
)
{
    if (Vc7Node0HandleCoreInterrupt(Ext, OutQueueDpc)) {
        return TRUE;
    }
    return Vc7Node0HandleHubInterrupt(Ext, OutQueueDpc);
}

/* =========================================================================
 * Hardware Packet Kickoff Helpers (called at DISPATCH_LEVEL from Node0Dpc)
 * ========================================================================= */

static VOID
Vc7Node0KickTfuHw(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONG SrcGpuVa,
    _In_ ULONG DstGpuVa,
    _In_ ULONG WidthPx,
    _In_ ULONG HeightPx,
    _In_ ULONG SrcPitchBytes,
    _In_ ULONG DstPitchBytes,
    _In_ ULONG IcfgFormat,
    _In_ ULONG IocFormat,
    _In_ ULONG IuaGpuVa,
    _In_reads_(4) const ULONG Coef[4]
)
{
    ULONG iisVal = SrcPitchBytes / 4UL;
    /* When IocFormat explicitly encodes a non-RASTER V3D 7.1 destination tiling (bits [15:12] != 0),
     * bits [31:16] already carry the exact UIF block stride (or 0 for LINEARTILE/UBLINEAR). */
    ULONG iocVal = ((IocFormat & 0xF000UL) != 0UL)
                       ? IocFormat
                       : ((IocFormat != 0UL ? IocFormat : V3D71_TFU_IOC_FORMAT_RASTER) |
                          ((DstPitchBytes / 4UL) << V3D71_TFU_IOC_STRIDE_SHIFT));
    ULONG icfg   = (IcfgFormat != 0)
                       ? (IcfgFormat | V3D_TFU_ICFG_IOC)
                       : (V3D71_TFU_ICFG_OTYPE_RGBA8UI | V3D71_TFU_ICFG_IFORMAT_RASTER | V3D_TFU_ICFG_IOC);

    (VOID)InterlockedExchange(&Ext->Node0ActiveHw, VC7_NODE0_HW_HUB);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dHub, V3D_V7_TFU_IIA, SrcGpuVa);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dHub, V3D_V7_TFU_IIS, iisVal);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dHub, V3D_V7_TFU_ICA, 0);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dHub, V3D_V7_TFU_IUA, IuaGpuVa);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dHub, V3D_V7_TFU_IOA, DstGpuVa);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dHub, V3D_V7_TFU_IOC, iocVal);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dHub, V3D_V7_TFU_IOS, (HeightPx << 16) | WidthPx);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dHub, V3D_V7_TFU_COEF0, Coef[0]);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dHub, V3D_V7_TFU_COEF1, Coef[1]);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dHub, V3D_V7_TFU_COEF2, Coef[2]);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dHub, V3D_V7_TFU_COEF3, Coef[3]);
    __dsb(_ARM64_BARRIER_SY);
    /* Write ICFG last to kick TFU DMA; GIC 281 V3D_HUB_INT_TFUC fires on completion.
     * BD-05: Isolated TFU DMA blits run at memory bus speed even at 500 MHz V3D clock,
     * so do NOT wake the V3D 3D clock boost on pure TFU video/upload transfers. */
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dHub, V3D_V7_TFU_ICFG, icfg);
    __dmb(_ARM64_BARRIER_OSH);
}

static VOID
Vc7Node0KickCsdHw(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_reads_(8) const ULONG Cfg[8]
)
{
    Vc7V3dInvalidateCoreCaches(Ext);

    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_V7_CSD_QUEUED_CFG1, Cfg[1]);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_V7_CSD_QUEUED_CFG2, Cfg[2]);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_V7_CSD_QUEUED_CFG3, Cfg[3]);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_V7_CSD_QUEUED_CFG4, Cfg[4]);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_V7_CSD_QUEUED_CFG5, Cfg[5]);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_V7_CSD_QUEUED_CFG6, Cfg[6]);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_V7_CSD_QUEUED_CFG7, Cfg[7]);
    (VOID)InterlockedExchange(&Ext->Node0ActiveHw, VC7_NODE0_HW_CORE0);
    __dsb(_ARM64_BARRIER_SY);
    /* Write CFG0 last to kick V3D 7.1 CSD; GIC 282 V3D_CTL_INT_CSDDONE_V71 fires on completion */
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_V7_CSD_QUEUED_CFG0, Cfg[0]);
    __dmb(_ARM64_BARRIER_OSH);
    Vc7GpuClkNotifyActivity(Ext);
}

static VOID
Vc7Node0KickBclHw(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ const VC7_CMD_PACKET *Pkt
)
{
    (VOID)InterlockedExchange(&Ext->OverflowNextChunk, 0);
    if (InterlockedExchange(&Ext->OverflowMaskCapped, 0) != 0) {
        (VOID)InterlockedOr(&Ext->V3dCoreActiveIrqMask, (LONG)V3D_CTL_INT_OUTOMEM);
        Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_CTL_INT_MSK_CLR, V3D_CTL_INT_OUTOMEM);
    }

    Vc7V3dInvalidateCoreCaches(Ext);

    if (Pkt->u.Cl.QmaVa != 0 && Pkt->u.Cl.QmsBytes > 0) {
        Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_CLE_CT0QMA, (ULONG)Pkt->u.Cl.QmaVa);
        Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_CLE_CT0QMS, Pkt->u.Cl.QmsBytes);
    }
    if (Pkt->u.Cl.QtsVa != 0) {
        Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_CLE_CT0QTS, (ULONG)Pkt->u.Cl.QtsVa | V3D_CLE_CT0QTS_EN);
    }
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_CLE_CT0QBA, (ULONG)Pkt->u.Cl.BclStartVa);
    (VOID)InterlockedExchange(&Ext->Node0ActiveHw, VC7_NODE0_HW_CORE0);
    __dsb(_ARM64_BARRIER_SY);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_CLE_CT0QEA, (ULONG)Pkt->u.Cl.BclEndVa);
    __dmb(_ARM64_BARRIER_OSH);
    Vc7GpuClkNotifyActivity(Ext);
}

static VOID
Vc7Node0KickRclHw(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ const VC7_CMD_PACKET *Pkt,
    _In_ BOOLEAN FullCacheInvalidate
)
{
    if (FullCacheInvalidate) {
        Vc7V3dInvalidateCoreCaches(Ext);
    } else {
        Vc7V3dInvalidateBinnedTileCaches(Ext, Pkt);
    }
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_CLE_CT1QBA, (ULONG)Pkt->u.Cl.RclStartVa);
    (VOID)InterlockedExchange(&Ext->Node0ActiveHw, VC7_NODE0_HW_CORE0);
    __dsb(_ARM64_BARRIER_SY);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dCore0, V3D_CLE_CT1QEA, (ULONG)Pkt->u.Cl.RclEndVa);
    __dmb(_ARM64_BARRIER_OSH);
    Vc7GpuClkNotifyActivity(Ext);
}

/* =========================================================================
 * Node 0 DPC State Machine: advances packets, completes fences, kicks next job
 * ========================================================================= */

static NTSTATUS Vc7Node0ValidateUserPacket(
    _In_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONGLONG RootPdPhys,
    _In_opt_ PVC7_PROCESS_CTX OwnerProcess,
    _In_opt_ HANDLE OwnerProcessId,
    _In_ const VC7_CMD_PACKET *Pkt,
    _Inout_opt_ PVC7_PKT_VALID_CACHE Cache
);

static ULONG
Vc7Node0ResolveDeferredJob(
    _In_ PVC7_DEVICE_EXTENSION Ext,
    _In_ BOOLEAN IsKernel,
    _In_ BOOLEAN IsPaging,
    _In_ ULONGLONG RootPdPhys,
    _In_opt_ PVC7_PROCESS_CTX OwnerProcess,
    _In_opt_ HANDLE OwnerProcessId,
    _In_ ULONGLONG GpuVa,
    _In_ ULONGLONG KernelEndVa,
    _In_ ULONG DmaSize,
    _Out_writes_to_(VC7_CMD_MAX_PACKETS, return) PVC7_CMD_PACKET OutPkts
)
{
    if (DmaSize == 0UL) {
        goto emit_nop;
    }

    if (IsKernel) {
        ULONG count = DmaSize / (ULONG)sizeof(VC7_CMD_PACKET);
        if (count > 0UL &&
            count <= VC7_CMD_MAX_PACKETS &&
            (count * (ULONG)sizeof(VC7_CMD_PACKET)) == DmaSize &&
            KernelEndVa >= 0xFFFF000000000000ULL &&
            (KernelEndVa - (ULONGLONG)DmaSize) >= 0xFFFF000000000000ULL) {
            if (count <= 8UL) {
                ULONG matchedSlots[8];
                BOOLEAN allMatched = TRUE;
                ULONGLONG curEnd   = KernelEndVa;
                ULONG curCursor    = (ULONG)InterlockedCompareExchange((volatile LONG *)&Ext->KernelPktCursor, 0L, 0L);

                for (ULONG rem = count; rem > 0UL; rem--) {
                    BOOLEAN foundOne = FALSE;
                    for (ULONG step = 1UL; step <= VC7_KERNEL_PKT_CACHE_SLOTS; step++) {
                        ULONG s = (curCursor - step) & (VC7_KERNEL_PKT_CACHE_SLOTS - 1UL);
                        if (Ext->KernelPktCache[s].EndCpuVa == curEnd) {
                            __dmb(_ARM64_BARRIER_ISHLD);
                            matchedSlots[rem - 1UL] = s;
                            foundOne                = TRUE;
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
                    for (ULONG i = 0UL; i < count; i++) {
                        ULONG s    = matchedSlots[i];
                        OutPkts[i] = Ext->KernelPktCache[s].Pkt;
                    }
                    return count;
                }
            }
            {
                CONST VC7_CMD_PACKET *kPkts =
                    (CONST VC7_CMD_PACKET *)(ULONG_PTR)(KernelEndVa - (ULONGLONG)DmaSize);
                RtlCopyMemory(OutPkts, kPkts, (SIZE_T)count * sizeof(VC7_CMD_PACKET));
                return count;
            }
        }
        goto emit_nop;
    }

    if (IsPaging) {
        goto emit_nop;
    }

    if (RootPdPhys != 0ULL &&
        DmaSize >= sizeof(VC7_CMD_STREAM_HEADER) &&
        GpuVa >= VC7_USER_GPU_VA_MIN &&
        GpuVa < VC7_USER_GPU_VA_LIMIT &&
        DmaSize <= (VC7_USER_GPU_VA_LIMIT - GpuVa) &&
        Vc7MmuValidateUserRange(Ext, RootPdPhys, GpuVa, DmaSize, FALSE)) {
        VC7_CMD_STREAM_HEADER hdr;
        RtlZeroMemory(&hdr, sizeof(hdr));
        if (NT_SUCCESS(Vc7MmuCopyFromGpuVa(Ext, RootPdPhys, GpuVa, &hdr, sizeof(hdr))) &&
            hdr.Magic == VC7_CMD_STREAM_MAGIC &&
            hdr.Version == VC7_CMD_STREAM_VERSION &&
            hdr.PacketCount > 0UL &&
            hdr.PacketCount <= VC7_CMD_MAX_PACKETS) {
            ULONG pktBytes = hdr.PacketCount * (ULONG)sizeof(VC7_CMD_PACKET);
            ULONG expectBytes = (ULONG)sizeof(VC7_CMD_STREAM_HEADER) + pktBytes;
            if (hdr.TotalBytes == expectBytes && expectBytes <= DmaSize &&
                NT_SUCCESS(Vc7MmuCopyFromGpuVa(
                    Ext,
                    RootPdPhys,
                    GpuVa + sizeof(VC7_CMD_STREAM_HEADER),
                    OutPkts,
                    pktBytes))) {
                VC7_PKT_VALID_CACHE validCache;
                BOOLEAN allValid = TRUE;
                RtlZeroMemory(&validCache, sizeof(validCache));
                for (ULONG i = 0; i < hdr.PacketCount; i++) {
                    if (!NT_SUCCESS(Vc7Node0ValidateUserPacket(
                            Ext,
                            RootPdPhys,
                            OwnerProcess,
                            OwnerProcessId,
                            &OutPkts[i],
                            &validCache))) {
                        allValid = FALSE;
                        break;
                    }
                }
                if (allValid) {
                    return hdr.PacketCount;
                }
            }
        }
    }

emit_nop:
    RtlZeroMemory(&OutPkts[0], sizeof(VC7_CMD_PACKET));
    OutPkts[0].Opcode    = Vc7CmdNop;
    OutPkts[0].SizeBytes = sizeof(VC7_CMD_PACKET);
    return 1UL;
}

_Use_decl_annotations_
VOID
Vc7Node0DpcProcess(
    PVC7_DEVICE_EXTENSION Ext
)
{
    if (Ext == NULL || !Ext->Node0Ready || Ext->Node0Ring == NULL ||
        ReadAcquire(&Ext->Node0InReset) != 0L) {
        return;
    }

    /* SMP serialization gate: only one CPU advances Node 0 ring at a time */
    if (InterlockedIncrement(&Ext->Node0DpcRescan) > 1L) {
        return;
    }

    Vc7TraceSlot(Ext, 14, VC7_TRACE_YELLOW);
    do {
    for (;;) {
        KIRQL oldIrql;
        PVC7_NODE0_JOB job = NULL;
        ULONG hubEv = 0;
        ULONG coreEv = 0;
        ULONG faultEv = 0;
        BOOLEAN completeJobNow = FALSE;
        UINT doneFence = 0;
        BOOLEAN doneFault = FALSE;
        NTSTATUS doneStatus = STATUS_SUCCESS;

        if (ReadAcquire(&Ext->Node0InReset) != 0L || !Ext->Node0Ready) {
            break;
        }

        /* Yield Node0Lock & Node0Ring cache lines ONLY while CPU 3 is actively inside Vc7DpcRoutine (~12 us) */
        if (InterlockedCompareExchange(&Ext->InDxgkDpc, 0L, 0L) != 0L) {
            (VOID)InterlockedExchange(&Ext->DeferNode0Kick, 1L);
            if (InterlockedCompareExchange(&Ext->InDxgkDpc, 0L, 0L) != 0L) {
                break;
            }
            (VOID)InterlockedExchange(&Ext->DeferNode0Kick, 0L);
        }

        KeAcquireSpinLock(&Ext->Node0Lock, &oldIrql);

        if (Ext->Node0Notifying) {
            KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
            break;
        }

        if (!Ext->Node0JobRunning) {
            if (Ext->Node0Head == Ext->Node0Tail) {
                if (Ext->PreemptPending) {
                    Ext->PendingNotifyPreempt = TRUE;
                    Ext->Node0Notifying       = TRUE;
                    (VOID)InterlockedOr(&Ext->PendingNotifyFlags, VC7_NOTIFY_PEND_NODE0);
                    KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                    if (InterlockedCompareExchange(&Ext->InDxgkDpc, 0L, 0L) == 0L) {
                        (VOID)KeInsertQueueDpc(&Ext->DxgkNotifyDpc, NULL, NULL);
                    }
                    break;
                }
                KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                break;
            }
            Ext->Node0ActiveSlot = Ext->Node0Head;
            Ext->Node0JobRunning = TRUE;
        }

        job = &Ext->Node0Ring[Ext->Node0ActiveSlot];
        if (!job->InUse || job->IsAborted) {
            job->InUse           = FALSE;
            job->IsAborted       = FALSE;
            Ext->Node0JobRunning = FALSE;
            Ext->Node0Head = (Ext->Node0Head + 1UL) % VC7_NODE0_RING_SIZE;
            KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
            continue;
        }

        /* Collect any hardware IRQ events */
        hubEv   = (ULONG)InterlockedExchange(&Ext->PendingV3dHubIrq, 0);
        coreEv  = (ULONG)InterlockedExchange(&Ext->PendingV3dCoreIrq, 0);
        faultEv = (ULONG)InterlockedExchange(&Ext->PendingV3dFault, 0);

        if (faultEv != 0) {
            VC7_CMD_PACKET faultFences[4];
            ULONG faultFenceCount = 0;
            ULONGLONG faultRootPd = job->RootPdPhys;
            ULONG faultStage      = (ULONG)job->Stage;
            ULONG faultVioAddr    = Ext->LastMmuVioAddr;
            ULONG faultHwPte      = 0xFFFFFFFFUL;
            ULONG faultShadowPte  = 0xEEEEEEEEUL;

            for (ULONG fk = job->CurrentPacketIdx; fk < job->PacketCount; fk++) {
                if (job->Packets[fk].Opcode == Vc7CmdSignalFence &&
                    faultFenceCount < RTL_NUMBER_OF(faultFences)) {
                    faultFences[faultFenceCount++] = job->Packets[fk];
                }
            }

            (VOID)InterlockedExchange(&Ext->Node0ActiveHw, VC7_NODE0_HW_NONE);
            job->IsFaulted               = TRUE;
            job->FaultStatus             = STATUS_DEVICE_HARDWARE_ERROR;
            job->Stage                   = Vc7StageIdle;
            completeJobNow               = TRUE;
            doneFence                    = job->SubmissionFenceId;
            doneFault                    = TRUE;
            doneStatus                   = job->FaultStatus;
            job->InUse                   = FALSE;
            job->IsAborted               = FALSE;
            Ext->Node0JobRunning         = FALSE;
            Ext->Node0Head               = (Ext->Node0Head + 1UL) % VC7_NODE0_RING_SIZE;
            Ext->Node0LastCompletedFence = doneFence;
            Ext->PendingCompletedFenceId = doneFence;
            Ext->PendingNotifyCompleted  = TRUE;
            Ext->Node0Notifying          = TRUE;
            (VOID)InterlockedOr(&Ext->PendingNotifyFlags, VC7_NOTIFY_PEND_NODE0);
            KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);

            /* Inspect active HW PT and process shadow PT BEFORE SMS reset / MMU resync */
            Vc7MmuInspectFaultPtes(Ext, faultRootPd, faultVioAddr, &faultHwPte, &faultShadowPte);
            Ext->LastMmuFaultStage     = faultStage;
            Ext->LastMmuFaultHwPte     = faultHwPte;
            Ext->LastMmuFaultShadowPte = faultShadowPte;
            if (InterlockedCompareExchange(&Ext->FirstMmuFaultDpcCaptured, 1L, 0L) == 0L) {
                Ext->FirstMmuFaultStage     = faultStage;
                Ext->FirstMmuFaultHwPte     = faultHwPte;
                Ext->FirstMmuFaultShadowPte = faultShadowPte;
            }

            /* Re-enable MMU fault IRQs after clean hardware reset + MMU resync */
            (VOID)Vc7V3dSmsResetCore(Ext);
            if (Ext->ActiveRootPdPhys != 0) {
                (VOID)Vc7MmuSyncProcessToHw(Ext, Ext->ActiveRootPdPhys, TRUE);
            }
            Vc7Node0EnableHwIrqs(Ext);

            /* Signal any trailing monitored fences so user/VidSch sync objects never deadlock */
            for (ULONG fk = 0; fk < faultFenceCount; fk++) {
                const VC7_CMD_PACKET *fp = &faultFences[fk];
                if (fp->u.SignalFence.MonitoredFenceCpuVa >= 0xFFFF000000000000ULL) {
                    volatile ULONGLONG *fPtr = (volatile ULONGLONG *)(ULONG_PTR)fp->u.SignalFence.MonitoredFenceCpuVa;
                    *fPtr = fp->u.SignalFence.MonitoredFenceValue;
                    __dsb(_ARM64_BARRIER_SY);
                } else if (fp->u.SignalFence.MonitoredFenceGpuVa != 0 && faultRootPd != 0) {
                    ULONGLONG fenceVal = fp->u.SignalFence.MonitoredFenceValue;
                    (VOID)Vc7MmuCopyToGpuVa(Ext, faultRootPd, fp->u.SignalFence.MonitoredFenceGpuVa, &fenceVal, sizeof(fenceVal));
                }
            }

            (VOID)KeInsertQueueDpc(&Ext->DxgkNotifyDpc, NULL, NULL);
            break;
        }

        /* Handle in-flight async hardware stage completion */
        if (job->Stage == Vc7StageWaitTfu) {
            if ((hubEv & V3D_HUB_INT_TFUC) == 0) {
                KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                break; /* Still running on TFU hardware */
            }
            (VOID)InterlockedExchange(&Ext->Node0ActiveHw, VC7_NODE0_HW_NONE);
            {
                const VC7_CMD_PACKET pkt = job->Packets[job->CurrentPacketIdx];
                ULONGLONG rootPd         = job->RootPdPhys;
                if (pkt.Opcode == Vc7CmdPagingCopy) {
                    ULONG chunkBytes    = pkt.u.PagingCopy.Reserved0;
                    ULONGLONG doneDstVa = pkt.u.PagingCopy.DstGpuVa;
                    if (chunkBytes > 0UL && rootPd != 0ULL &&
                        (pkt.Flags & VC7_CMD_FLAG_DST_CACHED) != 0UL) {
                        KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                        Vc7MmuCacheMaintainGpuRange(Ext, rootPd, doneDstVa, chunkBytes, TRUE);
                        KeAcquireSpinLock(&Ext->Node0Lock, &oldIrql);
                        if (!job->InUse || job->IsAborted) {
                            KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                            continue;
                        }
                    }
                    (VOID)InterlockedIncrement64(&Ext->Node0TfuJobs);
                    (VOID)InterlockedIncrement64(&Ext->TfuBlitCount);
                    job->Stage = Vc7StageIdle;
                    if (chunkBytes > 0UL && pkt.u.PagingCopy.ByteCount > (ULONGLONG)chunkBytes) {
                        job->Packets[job->CurrentPacketIdx].u.PagingCopy.SrcGpuVa  += chunkBytes;
                        job->Packets[job->CurrentPacketIdx].u.PagingCopy.DstGpuVa  += chunkBytes;
                        job->Packets[job->CurrentPacketIdx].u.PagingCopy.ByteCount -= chunkBytes;
                        job->Packets[job->CurrentPacketIdx].u.PagingCopy.Reserved0  = 0UL;
                    } else {
                        (VOID)InterlockedIncrement64(&Ext->Node0PagingOps);
                        job->CurrentPacketIdx++;
                    }
                } else {
                    if ((pkt.Flags & VC7_CMD_FLAG_DST_CACHED) != 0 && rootPd != 0) {
                        ULONGLONG dstBytes = (pkt.u.TfuBlit.DstBytesOverride != 0ULL)
                                                 ? pkt.u.TfuBlit.DstBytesOverride
                                                 : ((ULONGLONG)pkt.u.TfuBlit.DstPitchBytes * pkt.u.TfuBlit.HeightPx);
                        KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                        Vc7MmuCacheMaintainGpuRange(Ext, rootPd, pkt.u.TfuBlit.DstGpuVa, dstBytes, TRUE);
                        KeAcquireSpinLock(&Ext->Node0Lock, &oldIrql);
                        if (!job->InUse || job->IsAborted) {
                            KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                            continue;
                        }
                    }
                    (VOID)InterlockedIncrement64(&Ext->Node0TfuJobs);
                    (VOID)InterlockedIncrement64(&Ext->TfuBlitCount);
                    job->Stage = Vc7StageIdle;
                    job->CurrentPacketIdx++;
                }
            }
        } else if (job->Stage == Vc7StageWaitCsd) {
            if ((coreEv & V3D_CTL_INT_CSDDONE_V71) == 0) {
                KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                break;
            }
            {
                const VC7_CMD_PACKET pkt = job->Packets[job->CurrentPacketIdx];
                ULONGLONG rootPd         = job->RootPdPhys;
                (VOID)InterlockedExchange(&Ext->Node0ActiveHw, VC7_NODE0_HW_NONE);
                KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                Vc7V3dFlushCoreCaches(Ext);
                if ((pkt.Flags & VC7_CMD_FLAG_DST_CACHED) != 0 &&
                    pkt.u.Csd.OutputGpuVa != 0 && pkt.u.Csd.OutputBytes > 0 && rootPd != 0) {
                    Vc7MmuCacheMaintainGpuRange(Ext, rootPd, pkt.u.Csd.OutputGpuVa, pkt.u.Csd.OutputBytes, TRUE);
                }
                KeAcquireSpinLock(&Ext->Node0Lock, &oldIrql);
                if (!job->InUse || job->IsAborted) {
                    KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                    continue;
                }
            }
            (VOID)InterlockedIncrement64(&Ext->Node0CsdJobs);
            job->Stage = Vc7StageIdle;
            job->CurrentPacketIdx++;
        } else if (job->Stage == Vc7StageWaitBcl) {
            if ((coreEv & V3D_CTL_INT_FLDONE) == 0) {
                KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                break;
            }
            (VOID)InterlockedExchange(&Ext->Node0ActiveHw, VC7_NODE0_HW_NONE);
            {
                const VC7_CMD_PACKET pkt = job->Packets[job->CurrentPacketIdx];
                if (pkt.u.Cl.RclStartVa != 0 && pkt.u.Cl.RclEndVa > pkt.u.Cl.RclStartVa) {
                    job->Stage = Vc7StageWaitRcl;
                    KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                    Vc7Node0KickRclHw(Ext, &pkt, FALSE);
                    break;
                }
            }
            (VOID)InterlockedExchange(&Ext->Node0ActiveHw, VC7_NODE0_HW_NONE);
            KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
            Vc7V3dFlushTmuWriteCache(Ext);
            (VOID)InterlockedExchange(&Ext->OverflowNextChunk, 0);
            KeAcquireSpinLock(&Ext->Node0Lock, &oldIrql);
            if (!job->InUse || job->IsAborted) {
                KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                continue;
            }
            (VOID)InterlockedIncrement64(&Ext->Node0ClJobs);
            job->Stage = Vc7StageIdle;
            job->CurrentPacketIdx++;
        } else if (job->Stage == Vc7StageWaitRcl) {
            if ((coreEv & V3D_CTL_INT_FRDONE) == 0) {
                KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                break;
            }
            {
                const VC7_CMD_PACKET pkt = job->Packets[job->CurrentPacketIdx];
                ULONGLONG rootPd         = job->RootPdPhys;
                (VOID)InterlockedExchange(&Ext->Node0ActiveHw, VC7_NODE0_HW_NONE);
                KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                if (pkt.u.Cl.AuxTargetGpuVa != 0ULL) {
                    Vc7V3dFlushCoreCaches(Ext);
                } else {
                    Vc7V3dFlushTmuWriteCache(Ext);
                }
                (VOID)InterlockedExchange(&Ext->OverflowNextChunk, 0);
                if ((pkt.Flags & VC7_CMD_FLAG_DST_CACHED) != 0 &&
                    pkt.u.Cl.TargetGpuVa != 0 && pkt.u.Cl.TargetBytes > 0 && rootPd != 0) {
                    Vc7MmuCacheMaintainGpuRange(Ext, rootPd, pkt.u.Cl.TargetGpuVa, pkt.u.Cl.TargetBytes, TRUE);
                }
                KeAcquireSpinLock(&Ext->Node0Lock, &oldIrql);
                if (!job->InUse || job->IsAborted) {
                    KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                    continue;
                }
            }
            (VOID)InterlockedIncrement64(&Ext->Node0ClJobs);
            job->Stage = Vc7StageIdle;
            job->CurrentPacketIdx++;
        } else if (job->Stage == Vc7StageTestHang) {
            /* Deliberately held stalled until VidSch invokes DxgkDdiResetEngine (TDR test) */
            KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
            break;
        }

        if (job->DeferredFetch) {
            BOOLEAN isKern            = job->DeferredIsKernel;
            BOOLEAN isPag             = job->IsPaging;
            ULONGLONG rootPd          = job->RootPdPhys;
            PVC7_PROCESS_CTX ownerPr  = job->OwnerProcess;
            HANDLE ownerPid           = job->OwnerProcessId;
            ULONGLONG gpuVa           = job->DeferredGpuVa;
            ULONGLONG kEndVa          = job->DeferredKernelEndVa;
            ULONG dmaSz               = job->DeferredSize;
            ULONG resolvedCnt         = 0UL;

            KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
            resolvedCnt = Vc7Node0ResolveDeferredJob(
                Ext,
                isKern,
                isPag,
                rootPd,
                ownerPr,
                ownerPid,
                gpuVa,
                kEndVa,
                dmaSz,
                job->Packets
            );
            KeAcquireSpinLock(&Ext->Node0Lock, &oldIrql);
            if (!job->InUse || job->IsAborted) {
                KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                continue;
            }
            job->PacketCount      = resolvedCnt;
            job->CurrentPacketIdx = 0;
            job->DeferredFetch    = FALSE;
        }

        /* Execute next packet in current job */
        {
            BOOLEAN hwKicked     = FALSE;
            BOOLEAN yieldedToDpc = FALSE;
            BOOLEAN didWork      = FALSE;
            while (job->CurrentPacketIdx < job->PacketCount && job->Stage == Vc7StageIdle) {
                if ((job->CurrentPacketIdx > 0UL || didWork) &&
                    InterlockedCompareExchange(&Ext->InDxgkDpc, 0L, 0L) != 0L) {
                    (VOID)InterlockedExchange(&Ext->DeferNode0Kick, 1L);
                    if (InterlockedCompareExchange(&Ext->InDxgkDpc, 0L, 0L) != 0L) {
                        KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                        yieldedToDpc = TRUE;
                        break;
                    }
                    (VOID)InterlockedExchange(&Ext->DeferNode0Kick, 0L);
                }
                didWork = TRUE;
                VC7_CMD_PACKET pkt = job->Packets[job->CurrentPacketIdx];
                ULONGLONG rootPd = job->RootPdPhys;

                if (pkt.Opcode == Vc7CmdNop) {
                    job->CurrentPacketIdx++;
                    continue;
                }

                if (pkt.Opcode == Vc7CmdSignalFence) {
                    if (pkt.u.SignalFence.MonitoredFenceCpuVa >= 0xFFFF000000000000ULL) {
                        volatile ULONGLONG *fPtr = (volatile ULONGLONG *)(ULONG_PTR)pkt.u.SignalFence.MonitoredFenceCpuVa;
                        *fPtr = pkt.u.SignalFence.MonitoredFenceValue;
                        Ext->LastSignaledFenceCpuVa = pkt.u.SignalFence.MonitoredFenceCpuVa;
                        __dmb(_ARM64_BARRIER_SY);
                    } else if (pkt.u.SignalFence.MonitoredFenceGpuVa != 0 && rootPd != 0) {
                        ULONGLONG fenceVal = pkt.u.SignalFence.MonitoredFenceValue;
                        KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                        (VOID)Vc7MmuCopyToGpuVa(Ext, rootPd, pkt.u.SignalFence.MonitoredFenceGpuVa, &fenceVal, sizeof(fenceVal));
                        KeAcquireSpinLock(&Ext->Node0Lock, &oldIrql);
                        if (!job->InUse || job->IsAborted) {
                            break;
                        }
                    }
                    job->CurrentPacketIdx++;
                    continue;
                }

                if (pkt.Opcode == Vc7CmdFill32 || pkt.Opcode == Vc7CmdPagingFill) {
                    const ULONGLONG kFillSliceBytes = 524288ULL; /* 512 KB slice (~60 us) so Node0Dpc yields cleanly to Vc7DpcRoutine */
                    ULONGLONG remFill   = pkt.u.Fill32.ByteCount;
                    ULONGLONG chunkFill = (pkt.Opcode == Vc7CmdPagingFill && remFill > kFillSliceBytes)
                                              ? kFillSliceBytes
                                              : remFill;
                    KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                    if (chunkFill > 0ULL) {
                        (VOID)Vc7MmuFillGpuVa32(Ext, rootPd, pkt.u.Fill32.DstGpuVa, chunkFill, pkt.u.Fill32.FillPattern);
                    }
                    KeAcquireSpinLock(&Ext->Node0Lock, &oldIrql);
                    if (!job->InUse || job->IsAborted) {
                        break;
                    }
                    if (remFill > chunkFill) {
                        job->Packets[job->CurrentPacketIdx].u.Fill32.DstGpuVa  += chunkFill;
                        job->Packets[job->CurrentPacketIdx].u.Fill32.ByteCount -= chunkFill;
                    } else {
                        if (pkt.Opcode == Vc7CmdPagingFill) {
                            (VOID)InterlockedIncrement64(&Ext->Node0PagingOps);
                        }
                        job->CurrentPacketIdx++;
                    }
                    continue;
                }

                if (pkt.Opcode == Vc7CmdPagingCopy) {
                    ULONGLONG srcVa    = pkt.u.PagingCopy.SrcGpuVa;
                    ULONGLONG dstVa    = pkt.u.PagingCopy.DstGpuVa;
                    ULONGLONG remBytes = pkt.u.PagingCopy.ByteCount;
                    BOOLEAN hwReady    = (Ext->TfuReady &&
                                          InterlockedCompareExchange(&Ext->V3dMmioActive, 0, 0) != 0);

                    if (remBytes == 0ULL) {
                        (VOID)InterlockedIncrement64(&Ext->Node0PagingOps);
                        job->CurrentPacketIdx++;
                        continue;
                    }

                    if (hwReady && rootPd != 0ULL &&
                        srcVa >= 4096ULL && dstVa >= 4096ULL &&
                        ((srcVa | dstVa | remBytes) & 3ULL) == 0ULL &&
                        srcVa < VC7_USER_GPU_VA_LIMIT && dstVa < VC7_USER_GPU_VA_LIMIT &&
                        remBytes <= (VC7_USER_GPU_VA_LIMIT - srcVa) &&
                        remBytes <= (VC7_USER_GPU_VA_LIMIT - dstVa) &&
                        ((srcVa + remBytes <= dstVa) || (dstVa + remBytes <= srcVa))) {
                        ULONGLONG remDwords = remBytes >> 2;
                        ULONG w             = (remDwords >= 1024ULL) ? 1024UL : (ULONG)remDwords;
                        ULONG h             = (remDwords >= 1024ULL)
                                                  ? (ULONG)min(remDwords / 1024ULL, 4096ULL)
                                                  : 1UL;
                        ULONG chunkBytes    = w * h * 4UL;
                        ULONG zeroCoef[4]   = { 0UL, 0UL, 0UL, 0UL };
                        BOOLEAN mmuSynced;

                        KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                        mmuSynced = Vc7MmuSyncProcessToHw(Ext, rootPd, FALSE);
                        if (mmuSynced && (pkt.Flags & (VC7_CMD_FLAG_SRC_CACHED | VC7_CMD_FLAG_DST_CACHED)) != 0UL) {
                            if ((pkt.Flags & VC7_CMD_FLAG_SRC_CACHED) != 0UL) {
                                Vc7MmuCacheMaintainGpuRange(Ext, rootPd, srcVa, chunkBytes, FALSE);
                            }
                            if ((pkt.Flags & VC7_CMD_FLAG_DST_CACHED) != 0UL) {
                                Vc7MmuCacheMaintainGpuRange(Ext, rootPd, dstVa, chunkBytes, FALSE);
                            }
                        }
                        KeAcquireSpinLock(&Ext->Node0Lock, &oldIrql);
                        if (!job->InUse || job->IsAborted) {
                            break;
                        }
                        if (mmuSynced && Ext->TfuReady &&
                            InterlockedCompareExchange(&Ext->V3dMmioActive, 0, 0) != 0) {
                            job->Packets[job->CurrentPacketIdx].u.PagingCopy.Reserved0 = chunkBytes;
                            job->Stage = Vc7StageWaitTfu;
                            KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                            Vc7Node0KickTfuHw(
                                Ext,
                                (ULONG)srcVa,
                                (ULONG)dstVa,
                                w,
                                h,
                                w * 4UL,
                                w * 4UL,
                                0UL,
                                0UL,
                                0UL,
                                zeroCoef
                            );
                            hwKicked = TRUE;
                            break;
                        }
                    }

                    KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                    (VOID)Vc7MmuCopyGpuToGpuSw(Ext, rootPd, srcVa, dstVa, remBytes);
                    (VOID)InterlockedIncrement64(&Ext->Node0PagingOps);
                    KeAcquireSpinLock(&Ext->Node0Lock, &oldIrql);
                    if (!job->InUse || job->IsAborted) {
                        break;
                    }
                    job->CurrentPacketIdx++;
                    continue;
                }

                if (pkt.Opcode == Vc7CmdGdiOp) {
                    KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                    (VOID)Vc7GdiExecutePacket(Ext, rootPd, &pkt);
                    (VOID)InterlockedIncrement64(&Ext->Node0GdiJobs);
                    KeAcquireSpinLock(&Ext->Node0Lock, &oldIrql);
                    if (!job->InUse || job->IsAborted) {
                        break;
                    }
                    job->CurrentPacketIdx++;
                    continue;
                }

                if (pkt.Opcode == Vc7CmdTimestamp) {
                    LARGE_INTEGER freq;
                    LARGE_INTEGER qpc = KeQueryPerformanceCounter(&freq);
                    ULONGLONG tsPair[2];
                    tsPair[0] = (ULONGLONG)qpc.QuadPart;
                    tsPair[1] = (ULONGLONG)freq.QuadPart;
                    if (rootPd != 0) {
                        KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                        if (pkt.u.Timestamp.FrequencyGpuVa == (pkt.u.Timestamp.DstGpuVa + sizeof(ULONGLONG))) {
                            (VOID)Vc7MmuCopyToGpuVa(Ext, rootPd, pkt.u.Timestamp.DstGpuVa, tsPair, sizeof(tsPair));
                        } else {
                            (VOID)Vc7MmuCopyToGpuVa(Ext, rootPd, pkt.u.Timestamp.DstGpuVa, &tsPair[0], sizeof(tsPair[0]));
                            if (pkt.u.Timestamp.FrequencyGpuVa != 0) {
                                (VOID)Vc7MmuCopyToGpuVa(Ext, rootPd, pkt.u.Timestamp.FrequencyGpuVa, &tsPair[1], sizeof(tsPair[1]));
                            }
                        }
                        KeAcquireSpinLock(&Ext->Node0Lock, &oldIrql);
                        if (!job->InUse || job->IsAborted) {
                            break;
                        }
                    }
                    job->CurrentPacketIdx++;
                    continue;
                }

                if (pkt.Opcode == Vc7CmdHevcDetileBind) {
                    if ((pkt.u.HevcDetileBind.BindFlags & VC7_HEVC_BIND_FLAG_UNBIND) == 0UL &&
                        Vc7Node1ShouldDeferDetileBind(Ext, &pkt, &job->FirstDeferQpc)) {
                        Ext->Node0JobRunning = FALSE;
                        KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                        yieldedToDpc = TRUE;
                        break;
                    }
                    job->FirstDeferQpc.QuadPart = 0LL;
                    if (rootPd != 0ULL) {
                        const VC7_PROCESS_CTX *ownerProc = job->OwnerProcess;
                        HANDLE ownerPid                  = job->OwnerProcessId;
                        KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                        (VOID)Vc7Node1ExecuteDetileBind(Ext, rootPd, ownerProc, ownerPid, &pkt);
                        KeAcquireSpinLock(&Ext->Node0Lock, &oldIrql);
                        if (!job->InUse || job->IsAborted) {
                            break;
                        }
                    }
                    job->CurrentPacketIdx++;
                    continue;
                }

                if (pkt.Opcode == Vc7CmdTestHang) {
                    /* Mark engine hung so DxgkDdiQueryEngineStatus reports unresponsive & VidSch triggers ResetEngine */
                    (VOID)InterlockedExchange(&Ext->Node0EngineHung, 1);
                    job->Stage = Vc7StageTestHang;
                    break;
                }

                /* Hardware-accelerated V3D 7.1.6 packets (TFU / CSD / BCL+RCL) */
                if (pkt.Opcode == Vc7CmdTfuBlit || pkt.Opcode == Vc7CmdCsdDispatch || pkt.Opcode == Vc7CmdClSubmit) {
                    BOOLEAN hwReady = (Ext->TfuReady && InterlockedCompareExchange(&Ext->V3dMmioActive, 0, 0) != 0);
                    KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);

                    if (rootPd != 0) {
                        (VOID)Vc7MmuSyncProcessToHw(Ext, rootPd, FALSE);
                    }

                    if (pkt.Opcode == Vc7CmdTfuBlit) {
                        ULONGLONG srcBytes = (pkt.u.TfuBlit.SrcBytesOverride != 0ULL)
                                                 ? pkt.u.TfuBlit.SrcBytesOverride
                                                 : ((ULONGLONG)pkt.u.TfuBlit.SrcPitchBytes * pkt.u.TfuBlit.HeightPx);
                        ULONGLONG dstBytes = (pkt.u.TfuBlit.DstBytesOverride != 0ULL)
                                                 ? pkt.u.TfuBlit.DstBytesOverride
                                                 : ((ULONGLONG)pkt.u.TfuBlit.DstPitchBytes * pkt.u.TfuBlit.HeightPx);
                        ULONG iuaGpuVa = (pkt.u.TfuBlit.IuaOffset != 0UL)
                                             ? ((ULONG)pkt.u.TfuBlit.SrcGpuVa + pkt.u.TfuBlit.IuaOffset)
                                             : 0UL;
                        if ((pkt.Flags & VC7_CMD_FLAG_SRC_CACHED) != 0 && rootPd != 0) {
                            Vc7MmuCacheMaintainGpuRange(Ext, rootPd, pkt.u.TfuBlit.SrcGpuVa, srcBytes, FALSE);
                        }
                        if ((pkt.Flags & VC7_CMD_FLAG_DST_CACHED) != 0 && rootPd != 0) {
                            /* Pre-clean dirty destination lines so Cortex-A76 writeback cannot overwrite TFU DMA */
                            Vc7MmuCacheMaintainGpuRange(Ext, rootPd, pkt.u.TfuBlit.DstGpuVa, dstBytes, FALSE);
                        }
                        KeAcquireSpinLock(&Ext->Node0Lock, &oldIrql);
                        if (!job->InUse || job->IsAborted) {
                            break;
                        }
                        if (hwReady) {
                            job->Stage = Vc7StageWaitTfu;
                            KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                            Vc7Node0KickTfuHw(
                                Ext,
                                (ULONG)pkt.u.TfuBlit.SrcGpuVa,
                                (ULONG)pkt.u.TfuBlit.DstGpuVa,
                                pkt.u.TfuBlit.WidthPx,
                                pkt.u.TfuBlit.HeightPx,
                                pkt.u.TfuBlit.SrcPitchBytes,
                                pkt.u.TfuBlit.DstPitchBytes,
                                pkt.u.TfuBlit.IcfgFormat,
                                pkt.u.TfuBlit.IocFormat,
                                iuaGpuVa,
                                pkt.u.TfuBlit.Coef
                            );
                            hwKicked = TRUE;
                            break;
                        } else {
                            KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                            (VOID)Vc7MmuCopyGpuToGpuSw(Ext, rootPd, pkt.u.TfuBlit.SrcGpuVa, pkt.u.TfuBlit.DstGpuVa, dstBytes);
                            KeAcquireSpinLock(&Ext->Node0Lock, &oldIrql);
                            if (!job->InUse || job->IsAborted) {
                                break;
                            }
                            job->CurrentPacketIdx++;
                            continue;
                        }
                    } else if (pkt.Opcode == Vc7CmdCsdDispatch) {
                        if ((pkt.Flags & VC7_CMD_FLAG_SRC_CACHED) != 0 &&
                            pkt.u.Csd.InputGpuVa != 0 && pkt.u.Csd.InputBytes > 0 && rootPd != 0) {
                            Vc7MmuCacheMaintainGpuRange(Ext, rootPd, pkt.u.Csd.InputGpuVa, pkt.u.Csd.InputBytes, FALSE);
                        }
                        if ((pkt.Flags & VC7_CMD_FLAG_DST_CACHED) != 0 &&
                            pkt.u.Csd.OutputGpuVa != 0 && pkt.u.Csd.OutputBytes > 0 && rootPd != 0) {
                            Vc7MmuCacheMaintainGpuRange(Ext, rootPd, pkt.u.Csd.OutputGpuVa, pkt.u.Csd.OutputBytes, FALSE);
                        }
                        KeAcquireSpinLock(&Ext->Node0Lock, &oldIrql);
                        if (!job->InUse || job->IsAborted) {
                            break;
                        }
                        if (hwReady) {
                            job->Stage = Vc7StageWaitCsd;
                            KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                            Vc7Node0KickCsdHw(Ext, pkt.u.Csd.Cfg);
                            hwKicked = TRUE;
                            break;
                        }
                        job->CurrentPacketIdx++;
                        continue;
                    } else {
                        /* Vc7CmdClSubmit */
                        if ((pkt.Flags & VC7_CMD_FLAG_DST_CACHED) != 0 &&
                            pkt.u.Cl.TargetGpuVa != 0 && pkt.u.Cl.TargetBytes > 0 && rootPd != 0) {
                            Vc7MmuCacheMaintainGpuRange(Ext, rootPd, pkt.u.Cl.TargetGpuVa, pkt.u.Cl.TargetBytes, FALSE);
                        }
                        KeAcquireSpinLock(&Ext->Node0Lock, &oldIrql);
                        if (!job->InUse || job->IsAborted) {
                            break;
                        }
                        if (hwReady) {
                            if (pkt.u.Cl.BclStartVa != 0 && pkt.u.Cl.BclEndVa > pkt.u.Cl.BclStartVa) {
                                job->Stage = Vc7StageWaitBcl;
                                KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                                Vc7Node0KickBclHw(Ext, &pkt);
                                hwKicked = TRUE;
                                break;
                            } else if (pkt.u.Cl.RclStartVa != 0 && pkt.u.Cl.RclEndVa > pkt.u.Cl.RclStartVa) {
                                job->Stage = Vc7StageWaitRcl;
                                KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
                                Vc7Node0KickRclHw(Ext, &pkt, TRUE);
                                hwKicked = TRUE;
                                break;
                            }
                        }
                        job->CurrentPacketIdx++;
                        continue;
                    }
                }

                job->CurrentPacketIdx++;
            }

            if (hwKicked || yieldedToDpc) {
                break;
            }
        }

        {
            if (job->Stage == Vc7StageIdle && job->CurrentPacketIdx >= job->PacketCount) {
                completeJobNow               = TRUE;
                doneFence                    = job->SubmissionFenceId;
                doneFault                    = job->IsFaulted;
                doneStatus                   = job->FaultStatus;
                UNREFERENCED_PARAMETER(doneFault);
                UNREFERENCED_PARAMETER(doneStatus);
                job->InUse                   = FALSE;
                job->IsAborted               = FALSE;
                Ext->Node0JobRunning         = FALSE;
                Ext->Node0Head               = (Ext->Node0Head + 1UL) % VC7_NODE0_RING_SIZE;

                Ext->Node0LastCompletedFence = doneFence;
                Ext->PendingCompletedFenceId = doneFence;
                Ext->PendingNotifyCompleted  = TRUE;
                Ext->Node0Notifying          = TRUE;
                (VOID)InterlockedOr(&Ext->PendingNotifyFlags, VC7_NOTIFY_PEND_NODE0);
            }

            KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);

            if (completeJobNow &&
                InterlockedCompareExchange(&Ext->InDxgkDpc, 0L, 0L) == 0L) {
                (VOID)KeInsertQueueDpc(&Ext->DxgkNotifyDpc, NULL, NULL);
            }
        }
        break;
    }
    } while (InterlockedDecrement(&Ext->Node0DpcRescan) > 0L);
    Vc7TraceSlot(Ext, 14, NT_SUCCESS(Ext->LastSyncNotifyStatus) ? VC7_TRACE_GREEN : VC7_TRACE_RED);
}

/* =========================================================================
 * Single-Fetch User Command Stream Validation & Submission
 * ========================================================================= */

static ULONGLONG
Vc7ComputeSubmitDigest(
    _In_ ULONGLONG RootPdPhys,
    _In_ LONG UnmapGen,
    _In_ const VC7_CMD_STREAM_HEADER *Hdr,
    _In_reads_(Hdr->PacketCount) const VC7_CMD_PACKET *Pkts
)
{
    ULONGLONG h = 14695981039346656037ULL;
    const ULONGLONG *q;
    SIZE_T nWords;

    C_ASSERT((sizeof(VC7_CMD_STREAM_HEADER) % sizeof(ULONGLONG)) == 0);
    C_ASSERT((sizeof(VC7_CMD_PACKET) % sizeof(ULONGLONG)) == 0);

    h ^= RootPdPhys;
    h *= 1099511628211ULL;
    h ^= (ULONGLONG)(ULONG)UnmapGen;
    h *= 1099511628211ULL;

    q = (const ULONGLONG *)Hdr;
    nWords = sizeof(*Hdr) / sizeof(ULONGLONG);
    for (SIZE_T i = 0; i < nWords; i++) {
        h ^= q[i];
        h *= 1099511628211ULL;
    }
    q = (const ULONGLONG *)Pkts;
    nWords = ((SIZE_T)Hdr->PacketCount * sizeof(VC7_CMD_PACKET)) / sizeof(ULONGLONG);
    for (SIZE_T i = 0; i < nWords; i++) {
        h ^= q[i];
        h *= 1099511628211ULL;
    }
    return (h != 0ULL) ? h : 1ULL;
}

static NTSTATUS
Vc7Node0ValidateUserPacket(
    _In_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONGLONG RootPdPhys,
    _In_opt_ PVC7_PROCESS_CTX OwnerProcess,
    _In_opt_ HANDLE OwnerProcessId,
    _In_ const VC7_CMD_PACKET *Pkt,
    _Inout_opt_ PVC7_PKT_VALID_CACHE Cache
)
{
    if (Pkt->SizeBytes != sizeof(VC7_CMD_PACKET)) {
        return STATUS_INVALID_PARAMETER;
    }

    switch (Pkt->Opcode) {
    case Vc7CmdNop:
        return STATUS_SUCCESS;

    case Vc7CmdTfuBlit: {
        ULONGLONG srcBytes, dstBytes, minPixels, minDstSpan;
        if (Pkt->u.TfuBlit.WidthPx == 0 || Pkt->u.TfuBlit.WidthPx > 16384UL ||
            Pkt->u.TfuBlit.HeightPx == 0 || Pkt->u.TfuBlit.HeightPx > 16384UL ||
            Pkt->u.TfuBlit.SrcPitchBytes < (Pkt->u.TfuBlit.WidthPx * 4UL) ||
            Pkt->u.TfuBlit.DstPitchBytes < (Pkt->u.TfuBlit.WidthPx * 4UL) ||
            (Pkt->u.TfuBlit.SrcPitchBytes & 3UL) != 0 ||
            (Pkt->u.TfuBlit.DstPitchBytes & 3UL) != 0) {
            return STATUS_INVALID_PARAMETER;
        }
        srcBytes = (Pkt->u.TfuBlit.SrcBytesOverride != 0ULL)
                       ? Pkt->u.TfuBlit.SrcBytesOverride
                       : ((ULONGLONG)Pkt->u.TfuBlit.SrcPitchBytes * Pkt->u.TfuBlit.HeightPx);
        dstBytes = (Pkt->u.TfuBlit.DstBytesOverride != 0ULL)
                       ? Pkt->u.TfuBlit.DstBytesOverride
                       : ((ULONGLONG)Pkt->u.TfuBlit.DstPitchBytes * Pkt->u.TfuBlit.HeightPx);
        minPixels  = (ULONGLONG)Pkt->u.TfuBlit.WidthPx * (ULONGLONG)Pkt->u.TfuBlit.HeightPx;
        minDstSpan = ((Pkt->u.TfuBlit.IocFormat & 0xF000UL) == 0UL)
                         ? (((ULONGLONG)(Pkt->u.TfuBlit.HeightPx - 1UL) * (ULONGLONG)Pkt->u.TfuBlit.DstPitchBytes) +
                            (ULONGLONG)Pkt->u.TfuBlit.WidthPx)
                         : minPixels;
        if (srcBytes < minPixels || dstBytes < minDstSpan) {
            return STATUS_INVALID_PARAMETER;
        }
        if (Pkt->u.TfuBlit.IuaOffset != 0UL) {
            ULONGLONG uvStart;
            ULONGLONG uvBytes;
            if ((ULONGLONG)Pkt->u.TfuBlit.IuaOffset >= srcBytes ||
                (ULONGLONG)Pkt->u.TfuBlit.IuaOffset > (VC7_USER_GPU_VA_LIMIT - Pkt->u.TfuBlit.SrcGpuVa)) {
                return STATUS_INVALID_PARAMETER;
            }
            uvStart = Pkt->u.TfuBlit.SrcGpuVa + (ULONGLONG)Pkt->u.TfuBlit.IuaOffset;
            uvBytes = (ULONGLONG)Pkt->u.TfuBlit.SrcPitchBytes *
                      (ULONGLONG)((Pkt->u.TfuBlit.HeightPx + 1UL) / 2UL);
            if (uvBytes < 4ULL) {
                uvBytes = 4ULL;
            }
            if (!Vc7MmuValidateUserRangeCached(Ext, RootPdPhys, uvStart, uvBytes, FALSE, Cache)) {
                return STATUS_ACCESS_VIOLATION;
            }
        }
        if (!Vc7MmuValidateUserRangeCached(Ext, RootPdPhys, Pkt->u.TfuBlit.SrcGpuVa, srcBytes, FALSE, Cache) ||
            !Vc7MmuValidateUserRangeCached(Ext, RootPdPhys, Pkt->u.TfuBlit.DstGpuVa, dstBytes, TRUE, Cache)) {
            return STATUS_ACCESS_VIOLATION;
        }
        return STATUS_SUCCESS;
    }

    case Vc7CmdFill32:
        if (Pkt->u.Fill32.ByteCount == 0 || Pkt->u.Fill32.ByteCount > (64ULL * 1024ULL * 1024ULL)) {
            return STATUS_INVALID_PARAMETER;
        }
        if (!Vc7MmuValidateUserRangeCached(Ext, RootPdPhys, Pkt->u.Fill32.DstGpuVa, Pkt->u.Fill32.ByteCount, TRUE, Cache)) {
            return STATUS_ACCESS_VIOLATION;
        }
        return STATUS_SUCCESS;

    case Vc7CmdCsdDispatch:
        if (Pkt->u.Csd.ShaderGpuVa == 0 || Pkt->u.Csd.ShaderBytes == 0 ||
            !Vc7MmuValidateUserRangeCached(Ext, RootPdPhys, Pkt->u.Csd.ShaderGpuVa, Pkt->u.Csd.ShaderBytes, FALSE, Cache)) {
            return STATUS_ACCESS_VIOLATION;
        }
        if ((Pkt->u.Csd.Cfg[5] & ~0x7UL) != (ULONG)Pkt->u.Csd.ShaderGpuVa) {
            return STATUS_INVALID_PARAMETER;
        }
        if (Pkt->u.Csd.InputGpuVa != 0 || (Pkt->Flags & VC7_CMD_FLAG_SRC_CACHED) != 0) {
            if (Pkt->u.Csd.InputGpuVa == 0 || Pkt->u.Csd.InputBytes == 0 ||
                !Vc7MmuValidateUserRangeCached(Ext, RootPdPhys, Pkt->u.Csd.InputGpuVa, Pkt->u.Csd.InputBytes, FALSE, Cache)) {
                return STATUS_ACCESS_VIOLATION;
            }
        }
        if (Pkt->u.Csd.OutputGpuVa != 0 && Pkt->u.Csd.OutputBytes > 0) {
            if (!Vc7MmuValidateUserRangeCached(Ext, RootPdPhys, Pkt->u.Csd.OutputGpuVa, Pkt->u.Csd.OutputBytes, TRUE, Cache)) {
                return STATUS_ACCESS_VIOLATION;
            }
        }
        return STATUS_SUCCESS;

    case Vc7CmdClSubmit: {
        BOOLEAN hasAny = FALSE;
        if (Pkt->u.Cl.BclStartVa != 0 || Pkt->u.Cl.BclEndVa != 0) {
            if (Pkt->u.Cl.BclEndVa <= Pkt->u.Cl.BclStartVa) {
                return STATUS_INVALID_PARAMETER;
            }
            if (!Vc7MmuValidateUserRangeCached(Ext, RootPdPhys, Pkt->u.Cl.BclStartVa,
                                               Pkt->u.Cl.BclEndVa - Pkt->u.Cl.BclStartVa, FALSE, Cache)) {
                return STATUS_ACCESS_VIOLATION;
            }
            hasAny = TRUE;
        }
        if (Pkt->u.Cl.RclStartVa != 0 || Pkt->u.Cl.RclEndVa != 0) {
            if (Pkt->u.Cl.RclEndVa <= Pkt->u.Cl.RclStartVa) {
                return STATUS_INVALID_PARAMETER;
            }
            if (!Vc7MmuValidateUserRangeCached(Ext, RootPdPhys, Pkt->u.Cl.RclStartVa,
                                               Pkt->u.Cl.RclEndVa - Pkt->u.Cl.RclStartVa, FALSE, Cache)) {
                return STATUS_ACCESS_VIOLATION;
            }
            hasAny = TRUE;
        }
        if (!hasAny) {
            return STATUS_INVALID_PARAMETER;
        }
        if (Pkt->u.Cl.QmaVa != 0) {
            if (Pkt->u.Cl.QmsBytes == 0) {
                return STATUS_ACCESS_VIOLATION;
            }
            if (Cache == NULL ||
                Cache->LastQmaVa != Pkt->u.Cl.QmaVa ||
                Cache->LastQmsBytes != Pkt->u.Cl.QmsBytes) {
                if (!Vc7MmuValidateUserRangeCached(Ext, RootPdPhys, Pkt->u.Cl.QmaVa, Pkt->u.Cl.QmsBytes, TRUE, Cache)) {
                    return STATUS_ACCESS_VIOLATION;
                }
                if (Cache != NULL) {
                    Cache->LastQmaVa    = Pkt->u.Cl.QmaVa;
                    Cache->LastQmsBytes = Pkt->u.Cl.QmsBytes;
                }
            }
        }
        if (Pkt->u.Cl.QtsVa != 0) {
            ULONGLONG qtsLen = (Pkt->u.Cl.QtsBytes != 0UL)
                                   ? (ULONGLONG)Pkt->u.Cl.QtsBytes
                                   : (ULONGLONG)V3D_MMU_PAGE_SIZE;
            if ((Pkt->u.Cl.QtsVa & 0x3FUL) != 0 || qtsLen > (16ULL * 1024ULL * 1024ULL)) {
                return STATUS_INVALID_PARAMETER;
            }
            if (Cache == NULL ||
                Cache->LastQtsVa != Pkt->u.Cl.QtsVa ||
                Cache->LastQtsLen != qtsLen) {
                if (!Vc7MmuValidateUserRangeCached(Ext, RootPdPhys, (ULONGLONG)Pkt->u.Cl.QtsVa, qtsLen, TRUE, Cache)) {
                    return STATUS_ACCESS_VIOLATION;
                }
                if (Cache != NULL) {
                    Cache->LastQtsVa  = Pkt->u.Cl.QtsVa;
                    Cache->LastQtsLen = qtsLen;
                }
            }
        }
        if (Pkt->u.Cl.TargetGpuVa != 0 && Pkt->u.Cl.TargetBytes > 0) {
            if (Cache == NULL ||
                Cache->LastTargetVa != Pkt->u.Cl.TargetGpuVa ||
                Cache->LastTargetBytes != Pkt->u.Cl.TargetBytes) {
                if (!Vc7MmuValidateUserRangeCached(Ext, RootPdPhys, Pkt->u.Cl.TargetGpuVa, Pkt->u.Cl.TargetBytes, TRUE, Cache)) {
                    return STATUS_ACCESS_VIOLATION;
                }
                if (Cache != NULL) {
                    Cache->LastTargetVa    = Pkt->u.Cl.TargetGpuVa;
                    Cache->LastTargetBytes = Pkt->u.Cl.TargetBytes;
                }
            }
        }
        if (Pkt->u.Cl.AuxTargetGpuVa != 0) {
            if (!Vc7MmuValidateUserRangeCached(Ext, RootPdPhys, Pkt->u.Cl.AuxTargetGpuVa, V3D_MMU_PAGE_SIZE, TRUE, Cache)) {
                return STATUS_ACCESS_VIOLATION;
            }
        }
        return STATUS_SUCCESS;
    }

    case Vc7CmdTimestamp:
        if (Pkt->u.Timestamp.DstGpuVa == 0 || (Pkt->u.Timestamp.DstGpuVa & 7ULL) != 0) {
            return STATUS_INVALID_PARAMETER;
        }
        if (!Vc7MmuValidateUserRangeCached(Ext, RootPdPhys, Pkt->u.Timestamp.DstGpuVa, sizeof(ULONGLONG), TRUE, Cache)) {
            return STATUS_ACCESS_VIOLATION;
        }
        if (Pkt->u.Timestamp.FrequencyGpuVa != 0) {
            if ((Pkt->u.Timestamp.FrequencyGpuVa & 7ULL) != 0) {
                return STATUS_INVALID_PARAMETER;
            }
            if (!Vc7MmuValidateUserRangeCached(Ext, RootPdPhys, Pkt->u.Timestamp.FrequencyGpuVa, sizeof(ULONGLONG), TRUE, Cache)) {
                return STATUS_ACCESS_VIOLATION;
            }
        }
        return STATUS_SUCCESS;

    case Vc7CmdHevcDetileBind:
        return Vc7Node1ValidateDetileBind(Ext, RootPdPhys, OwnerProcess, OwnerProcessId, Pkt);

    case Vc7CmdTestHang:
        if (!Ext->AllowTdrFaultInject) {
            return STATUS_ACCESS_DENIED;
        }
        return STATUS_SUCCESS;

    case Vc7CmdPagingCopy:
    case Vc7CmdPagingFill:
    case Vc7CmdSignalFence:
    case Vc7CmdGdiOp:
    default:
        return STATUS_ACCESS_DENIED;
    }
}

static ULONGLONG
Vc7ResolveContextRootPd(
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

static LONG
Vc7ReadContextUnmapGen(
    _In_ CONST VC7_DEVICE_EXTENSION *Ext,
    _In_opt_ CONST VC7_GPU_CONTEXT *Ctx
)
{
    ULONG gen = (ULONG)ReadAcquire(&Ext->MmuUnmapGen);
    if (Ctx != NULL) {
        const VC7_PROCESS_CTX *proc = (Ctx->Process != NULL)
                                          ? Ctx->Process
                                          : ((Ctx->Device != NULL) ? Ctx->Device->Process : NULL);
        if (proc != NULL) {
            gen += (ULONG)ReadAcquire(&proc->Generation);
        }
    }
    return (LONG)gen;
}

_Use_decl_annotations_
NTSTATUS
Vc7Node0ValidateSubmit(
    PVC7_DEVICE_EXTENSION Ext,
    CONST DXGKARG_VALIDATESUBMITCOMMAND *Args
)
{
    PVC7_GPU_CONTEXT ctx;
    ULONGLONG rootPdPhys;
    DECLSPEC_ALIGN(8) VC7_CMD_STREAM_HEADER hdr;
    ULONG pktBytes = 0;
    ULONG expectBytes = 0;
    NTSTATUS st;

    /* ADAPTER_RENDER::DdiValidateSubmitCommand ONLY permits STATUS_SUCCESS or STATUS_INVALID_USER_BUFFER */
    if (Ext == NULL || Args == NULL ||
        Args->Flags.HardwareQueueSubmission ||
        Args->ContextCount == 0) {
        return STATUS_INVALID_USER_BUFFER;
    }

    ctx = (PVC7_GPU_CONTEXT)Args->Context[0];
    if (ctx == NULL) {
        return STATUS_INVALID_USER_BUFFER;
    }
    if (ctx->IsSystemContext || ctx->IsGdiContext) {
        return STATUS_SUCCESS;
    }

    rootPdPhys = Vc7ResolveContextRootPd(Ext, ctx);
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
        LONG unmapGenInitial = Vc7ReadContextUnmapGen(Ext, ctx);

        RtlZeroMemory(&hdr, sizeof(hdr));
        if (claimedScratch && Args->CommandLength <= (ULONG)sizeof(ctx->ValidateStreamScratch)) {
            BOOLEAN vramFastDone = FALSE;
            ULONGLONG cmdPageInit = Args->Commands & ~0xFFFULL;
            ULONG cmdOffInit      = (ULONG)(Args->Commands & 0xFFFULL);
            if (Ext->LocalVramVirt != NULL &&
                ctx->CmdPageRootPd == rootPdPhys &&
                ctx->CmdPageUnmapGen == unmapGenInitial &&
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
                        if (Vc7ReadContextUnmapGen(Ext, ctx) == unmapGenInitial) {
                            vramFastDone = TRUE;
                        }
                        break;
                    }
                }
            }
            if (!vramFastDone) {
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

        if (hdr.PacketCount > 0) {
            LONG unmapGenBefore = Vc7ReadContextUnmapGen(Ext, ctx);
            VC7_CMD_PACKET stackPkts[8];
            BOOLEAN heapPkts = FALSE;
            PVC7_CMD_PACKET pkts = NULL;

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
                pkts = (PVC7_CMD_PACKET)ExAllocatePool2(POOL_FLAG_NON_PAGED, pktBytes, VC7_POOL_TAG);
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
        if (NT_SUCCESS(st)) {
            VC7_PKT_VALID_CACHE validCache;
            RtlZeroMemory(&validCache, sizeof(validCache));
            if (claimedScratch &&
                ctx->PktValidCacheUnmapGen == unmapGenBefore &&
                ctx->PktValidCacheRootPd == rootPdPhys) {
                validCache = ctx->PktValidCache;
            }

            PVC7_PROCESS_CTX ownerProc = (ctx->Process != NULL)
                                             ? ctx->Process
                                             : ((ctx->Device != NULL) ? ctx->Device->Process : NULL);
            HANDLE ownerPid = PsGetCurrentProcessId();
            ULONG clCount   = 0UL;

            for (ULONG i = 0; i < hdr.PacketCount; i++) {
                st = Vc7Node0ValidateUserPacket(Ext, rootPdPhys, ownerProc, ownerPid, &pkts[i], &validCache);
                if (!NT_SUCCESS(st)) {
                    break;
                }
                if (pkts[i].Opcode == Vc7CmdClSubmit) {
                    clCount++;
                }
            }
            if (NT_SUCCESS(st) && ownerProc != NULL && clCount > 0UL) {
                (VOID)InterlockedAdd64(&ownerProc->Node0ClJobs, (LONG64)clCount);
            }

            if (NT_SUCCESS(st)) {
                LONG unmapGenAfter = Vc7ReadContextUnmapGen(Ext, ctx);
                if (unmapGenAfter == unmapGenBefore) {
                    ULONGLONG digest64 = Vc7ComputeSubmitDigest(rootPdPhys, unmapGenBefore, &hdr, pkts);
                    ULONGLONG cmdPageVa = Args->Commands & ~0xFFFULL;
                    BOOLEAN cacheVramPage = FALSE;
                    SIZE_T cmdVramOff = 0;
                    PVC7_CMD_PACKET heapCopy = NULL;
                    PVC7_CMD_PACKET oldHeapToFree = NULL;
                    if (hdr.PacketCount > VC7_SUBMIT_INLINE_PKTS) {
                        heapCopy = (PVC7_CMD_PACKET)ExAllocatePool2(POOL_FLAG_NON_PAGED, pktBytes, VC7_POOL_TAG);
                        if (heapCopy != NULL) {
                            RtlCopyMemory(heapCopy, pkts, pktBytes);
                        }
                    }
                    if (Ext->LocalVramVirt != NULL &&
                        ((Args->Commands & 0xFFFULL) + (ULONGLONG)expectBytes) <= (ULONGLONG)V3D_MMU_PAGE_SIZE) {
                        if (ctx->CmdPageRootPd == rootPdPhys &&
                            ctx->CmdPageUnmapGen == unmapGenBefore) {
                            for (ULONG ci = 0UL; ci < VC7_CMD_PAGE_CACHE_SLOTS; ci++) {
                                if (cmdPageVa != 0ULL &&
                                    ctx->CmdPageGpuVa[ci] == cmdPageVa &&
                                    (ctx->CmdPageVramOffset[ci] + (SIZE_T)V3D_MMU_PAGE_SIZE) <= Ext->LocalVramBytes) {
                                    cmdVramOff    = ctx->CmdPageVramOffset[ci];
                                    cacheVramPage = TRUE;
                                    break;
                                }
                            }
                        }
                        if (!cacheVramPage) {
                            ULONGLONG pa0 = 0;
                            BOOLEAN w0 = FALSE;
                            ULONGLONG vramBase = (ULONGLONG)Ext->LocalVramPhys.QuadPart;
                            if (Vc7MmuLookupGpuVa(Ext, rootPdPhys, cmdPageVa, &pa0, &w0) &&
                                pa0 >= vramBase &&
                                (pa0 + V3D_MMU_PAGE_SIZE) <= (vramBase + (ULONGLONG)Ext->LocalVramBytes)) {
                                cmdVramOff    = (SIZE_T)(pa0 - vramBase);
                                cacheVramPage = TRUE;
                            }
                        }
                    }
                    if (claimedScratch) {
                        ctx->PktValidCacheUnmapGen = unmapGenBefore;
                        ctx->PktValidCacheRootPd   = rootPdPhys;
                        ctx->PktValidCache         = validCache;
                    }
                    if (InterlockedCompareExchange(&ctx->DigestBusy, 1L, 0L) == 0L) {
                        Ext->LastValidCtx = ctx;
                        if (Vc7ReadContextUnmapGen(Ext, ctx) == unmapGenBefore) {
                            ULONG slot = ctx->ValidDigestCursor % VC7_VALID_DIGEST_SLOTS;
                            oldHeapToFree = ctx->ValidDigests[slot].HeapPkts;
                            ctx->ValidDigests[slot].HeapPkts = NULL;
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
                            ctx->ValidDigestCursor                    = slot + 1UL;
                            ctx->ValidDigestSeq++;
                            ctx->ValidDigests[slot].CommandsVa        = Args->Commands;
                            ctx->ValidDigests[slot].CommandLength     = Args->CommandLength;
                            ctx->ValidDigests[slot].MmuUnmapGen       = unmapGenBefore;
                            ctx->ValidDigests[slot].Digest64          = digest64;
                            ctx->ValidDigests[slot].CmdPageGpuVa      = cmdPageVa;
                            ctx->ValidDigests[slot].CmdPageVramOffset = cmdVramOff;
                            ctx->ValidDigests[slot].CmdPageRootPd     = rootPdPhys;
                            ctx->ValidDigests[slot].HasVramPage       = cacheVramPage;
                            ctx->ValidDigests[slot].Seq               = ctx->ValidDigestSeq;
                            if (hdr.PacketCount <= VC7_SUBMIT_INLINE_PKTS) {
                                RtlCopyMemory(
                                    ctx->ValidDigests[slot].CachedPkts,
                                    pkts,
                                    (SIZE_T)hdr.PacketCount * sizeof(VC7_CMD_PACKET)
                                );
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
                            if (claimedScratch && cacheVramPage && cmdPageVa != 0ULL) {
                                BOOLEAN alreadyInRing = FALSE;
                                if (ctx->CmdPageRootPd != rootPdPhys ||
                                    ctx->CmdPageUnmapGen != unmapGenBefore) {
                                    RtlZeroMemory(ctx->CmdPageGpuVa, sizeof(ctx->CmdPageGpuVa));
                                    ctx->CmdPageRootPd   = rootPdPhys;
                                    ctx->CmdPageUnmapGen = unmapGenBefore;
                                } else {
                                    for (ULONG ci = 0UL; ci < VC7_CMD_PAGE_CACHE_SLOTS; ci++) {
                                        if (ctx->CmdPageGpuVa[ci] == cmdPageVa) {
                                            ctx->CmdPageVramOffset[ci] = cmdVramOff;
                                            alreadyInRing              = TRUE;
                                            break;
                                        }
                                    }
                                }
                                if (!alreadyInRing) {
                                    ULONG ps = ctx->CmdPageNextSlot % VC7_CMD_PAGE_CACHE_SLOTS;
                                    ctx->CmdPageNextSlot       = ps + 1UL;
                                    ctx->CmdPageVramOffset[ps] = cmdVramOff;
                                    __dmb(_ARM64_BARRIER_ISHST);
                                    ctx->CmdPageGpuVa[ps]      = cmdPageVa;
                                }
                            }
                        }
                        (VOID)InterlockedExchange(&ctx->DigestBusy, 0L);
                    }
                    if (oldHeapToFree != NULL) {
                        ExFreePoolWithTag(oldHeapToFree, VC7_POOL_TAG);
                    }
                    if (heapCopy != NULL) {
                        ExFreePoolWithTag(heapCopy, VC7_POOL_TAG);
                    }
                }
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
VOID
Vc7RecordKernelDmaPacket(
    PVC7_DEVICE_EXTENSION Ext,
    PVC7_DMA_PRIV Priv,
    const VOID *EndDmaPtr,
    ULONG Flags,
    const VC7_CMD_PACKET *Pkt
)
{
    Vc7DmaPrivRecordEnd(Priv, EndDmaPtr, Flags);
    if (Ext != NULL && Pkt != NULL && EndDmaPtr != NULL) {
        ULONG slot = ((ULONG)InterlockedIncrement((volatile LONG *)&Ext->KernelPktCursor) - 1UL) &
                     (VC7_KERNEL_PKT_CACHE_SLOTS - 1UL);
        Ext->KernelPktCache[slot].EndCpuVa = 0ULL;
        __dmb(_ARM64_BARRIER_ISHST);
        Ext->KernelPktCache[slot].Pkt      = *Pkt;
        __dmb(_ARM64_BARRIER_ISHST);
        Ext->KernelPktCache[slot].EndCpuVa = (ULONGLONG)(ULONG_PTR)EndDmaPtr;
    }
}

_Use_decl_annotations_
NTSTATUS
Vc7Node0SubmitVirtual(
    PVC7_DEVICE_EXTENSION Ext,
    CONST DXGKARG_SUBMITCOMMANDVIRTUAL *Submit
)
{
    PVC7_GPU_CONTEXT ctx;
    PVC7_DMA_PRIV priv = NULL;
    BOOLEAN isKernelBuf = FALSE;
    BOOLEAN isPaging;
    BOOLEAN atDpc;
    BOOLEAN inDxgkDpc;
    BOOLEAN needKickNow = FALSE;
    ULONG submit3dCount = 0UL;
    ULONGLONG rootPdPhys;
    ULONGLONG kernelEndVa = 0ULL;
    KIRQL oldIrql = PASSIVE_LEVEL;
    ULONG nextTail;
    PVC7_NODE0_JOB dstJob;
    LONG curUnmapGen;

    /* ADAPTER_RENDER::DdiSubmitCommandVirtual ONLY permits STATUS_SUCCESS or STATUS_INVALID_PARAMETER */
    if (Ext == NULL || Submit == NULL || Ext->Node0Ring == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (Submit->NodeOrdinal != 0) {
        return STATUS_INVALID_PARAMETER;
    }

    Vc7TraceSlot(Ext, 13, VC7_TRACE_YELLOW);
    atDpc       = (KeGetCurrentIrql() == DISPATCH_LEVEL);
    inDxgkDpc   = (atDpc && InterlockedCompareExchange(&Ext->InDxgkDpc, 0L, 0L) != 0L);
    ctx         = (PVC7_GPU_CONTEXT)Submit->hContext;
    isPaging    = Submit->Flags.Paging ? TRUE : FALSE;
    rootPdPhys  = Vc7ResolveContextRootPd(Ext, ctx);
    if (rootPdPhys == 0ULL && isPaging) {
        rootPdPhys = Ext->PagingRootPdPhys;
    }
    curUnmapGen = Vc7ReadContextUnmapGen(Ext, ctx);

    if (Submit->pDmaBufferPrivateData != NULL &&
        Submit->DmaBufferPrivateDataSize >= sizeof(VC7_DMA_PRIV)) {
        ULONG privCount = Submit->DmaBufferPrivateDataSize / (ULONG)sizeof(VC7_DMA_PRIV);
        priv = &((PVC7_DMA_PRIV)Submit->pDmaBufferPrivateData)[privCount - 1UL];
        if (priv->Magic == VC7_DMA_PRIV_MAGIC && (priv->Flags & VC7_DMA_PRIV_FLAG_KERNEL) != 0) {
            isKernelBuf = TRUE;
            kernelEndVa = priv->LastEndCpuVa;
        }
    }

    /* Zero-stack-array submission path (zero WDK InitAll stack memset, single direct copy into
     * dstJob->Packets so Node0Dpc on CPU 1 never runs MmuLock validation in steady state):
     * DigestLock is never acquired by Node0Dpc or nested in reverse by ValidateSubmit, and
     * KeTryToAcquireSpinLockAtDpcLevel is a single non-blocking CAS. */
    if (atDpc) {
        KeAcquireSpinLockAtDpcLevel(&Ext->Node0Lock);
    } else {
        KeAcquireSpinLock(&Ext->Node0Lock, &oldIrql);
    }

    nextTail = (Ext->Node0Tail + 1UL) % VC7_NODE0_RING_SIZE;
    if (nextTail == Ext->Node0Head) {
        if (atDpc) {
            KeReleaseSpinLockFromDpcLevel(&Ext->Node0Lock);
        } else {
            KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
        }
        return STATUS_INVALID_PARAMETER;
    }

    dstJob                      = &Ext->Node0Ring[Ext->Node0Tail];
    dstJob->InUse               = TRUE;
    dstJob->IsPaging            = isPaging;
    dstJob->IsFaulted           = FALSE;
    dstJob->IsAborted           = FALSE;
    dstJob->FaultStatus         = STATUS_SUCCESS;
    dstJob->SubmissionFenceId   = Submit->SubmissionFenceId;
    dstJob->RootPdPhys          = rootPdPhys;
    dstJob->OwnerProcess        = (ctx != NULL)
                                      ? ((ctx->Process != NULL)
                                             ? ctx->Process
                                             : ((ctx->Device != NULL) ? ctx->Device->Process : NULL))
                                      : NULL;
    dstJob->OwnerProcessId      = (dstJob->OwnerProcess != NULL && dstJob->OwnerProcess->ProcessId != NULL)
                                      ? dstJob->OwnerProcess->ProcessId
                                      : (!atDpc ? PsGetCurrentProcessId() : NULL);
    dstJob->CurrentPacketIdx       = 0;
    dstJob->Stage                  = Vc7StageIdle;
    dstJob->FirstDeferQpc.QuadPart = 0LL;

    if (Submit->DmaBufferSize == 0UL || (isPaging && !isKernelBuf)) {
        dstJob->DeferredFetch        = FALSE;
        dstJob->DeferredIsKernel     = FALSE;
        dstJob->DeferredGpuVa        = 0ULL;
        dstJob->DeferredKernelEndVa  = 0ULL;
        dstJob->DeferredSize         = 0UL;
        dstJob->Packets[0].Opcode    = Vc7CmdNop;
        dstJob->Packets[0].Flags     = 0UL;
        dstJob->Packets[0].SizeBytes = sizeof(VC7_CMD_PACKET);
        dstJob->PacketCount          = 1UL;
    } else if (isKernelBuf) {
        BOOLEAN hitKernelCache = FALSE;
        ULONG kCount = Submit->DmaBufferSize / (ULONG)sizeof(VC7_CMD_PACKET);
        ULONG maxSteps = inDxgkDpc ? 8UL : VC7_KERNEL_PKT_CACHE_SLOTS;
        if (kCount > 0UL &&
            kCount <= 8UL &&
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
                dstJob->DeferredFetch       = FALSE;
                dstJob->DeferredIsKernel    = FALSE;
                dstJob->DeferredGpuVa       = 0ULL;
                dstJob->DeferredKernelEndVa = 0ULL;
                dstJob->DeferredSize        = 0UL;
                dstJob->PacketCount         = kCount;
                hitKernelCache              = TRUE;
            }
        }
        if (!hitKernelCache) {
            dstJob->DeferredFetch       = TRUE;
            dstJob->DeferredIsKernel    = TRUE;
            dstJob->DeferredGpuVa       = 0ULL;
            dstJob->DeferredKernelEndVa = kernelEndVa;
            dstJob->DeferredSize        = Submit->DmaBufferSize;
            dstJob->PacketCount         = 0UL;
        }
    } else {
        BOOLEAN hitInline = FALSE;
        if (ctx != NULL && InterlockedCompareExchange(&ctx->DigestBusy, 1L, 0L) == 0L) {
            if (Vc7ReadContextUnmapGen(Ext, ctx) == curUnmapGen) {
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
                        /* Pick oldest Seq first so back-to-back submissions at the same VA execute FIFO */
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
                    RtlCopyMemory(
                        dstJob->Packets,
                        srcPkts,
                        (SIZE_T)cnt * sizeof(VC7_CMD_PACKET)
                    );
                    bestVe->HasCachedPkts = FALSE;
                    if (Vc7ReadContextUnmapGen(Ext, ctx) == curUnmapGen) {
                        dstJob->DeferredFetch       = FALSE;
                        dstJob->DeferredIsKernel    = FALSE;
                        dstJob->DeferredGpuVa       = 0ULL;
                        dstJob->DeferredKernelEndVa = 0ULL;
                        dstJob->DeferredSize        = 0UL;
                        dstJob->PacketCount         = cnt;
                        hitInline                   = TRUE;
                        for (ULONG pi = 0UL; pi < cnt; pi++) {
                            ULONG op = dstJob->Packets[pi].Opcode;
                            if (op == Vc7CmdClSubmit || op == Vc7CmdCsdDispatch) {
                                submit3dCount++;
                            }
                        }
                    }
                }
            }
            (VOID)InterlockedExchange(&ctx->DigestBusy, 0L);
        }
        if (!hitInline) {
            dstJob->DeferredFetch       = TRUE;
            dstJob->DeferredIsKernel    = FALSE;
            dstJob->DeferredGpuVa       = Submit->DmaBufferVirtualAddress;
            dstJob->DeferredKernelEndVa = 0ULL;
            dstJob->DeferredSize        = Submit->DmaBufferSize;
            dstJob->PacketCount         = 0UL;
        }
    }

    Ext->Node0Tail               = nextTail;
    Ext->Node0LastSubmittedFence = Submit->SubmissionFenceId;
    needKickNow                  = (!Ext->Node0JobRunning && !Ext->Node0Notifying);
    if (atDpc) {
        KeReleaseSpinLockFromDpcLevel(&Ext->Node0Lock);
    } else {
        KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
    }

    Vc7TraceSlot(Ext, 13, VC7_TRACE_GREEN);
    if (submit3dCount > 0UL) {
        ULONGLONG now100ns = KeQueryInterruptTime();
        ULONGLONG prev100ns = (ULONGLONG)InterlockedExchange64(
            &Ext->GpuClkLast3dSubmit100ns, (LONGLONG)now100ns);
        LONG targetLvl = (submit3dCount >= 2UL ||
                          (prev100ns != 0ULL && now100ns >= prev100ns &&
                           (now100ns - prev100ns) <= 250000ULL))
                             ? VC7_GPU_CLK_LEVEL_MAX
                             : VC7_GPU_CLK_LEVEL_MID;
        Vc7GpuClkNotify3dActivity(Ext, targetLvl);
    }
    if (needKickNow) {
        Vc7Node0RequestKick(Ext);
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Vc7Node0Preempt(
    PVC7_DEVICE_EXTENSION Ext,
    CONST DXGKARG_PREEMPTCOMMAND *Preempt
)
{
    KIRQL oldIrql;

    if (Ext == NULL || Preempt == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    (VOID)InterlockedExchange((volatile LONG *)&Ext->Node0LastPreemptFence, (LONG)Preempt->PreemptionFenceId);

    KeAcquireSpinLock(&Ext->Node0Lock, &oldIrql);
    if (InterlockedCompareExchange(&Ext->Node0EngineHung, 0, 0) != 0) {
        /* Engine is deliberately hung for TDR test: do NOT signal DMA_PREEMPTED so VidSch triggers ResetEngine */
        KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
        return STATUS_SUCCESS;
    }

    /* When Node 0 is completely idle and all display outputs are hidden/off (e.g., PnP
     * Disable-PnpDevice / VidSchTerminateAdapter teardown), or when already executing on
     * isolated 0-ISR CPU 3, retire DMA_PREEMPTED synchronously BEFORE returning so dxgkrnl
     * never disconnects InterruptObject while an async DPC preemption is still pending.
     * On a live desktop when called from CPU 0/1/2 (including when OsVsyncInterruptEnabled
     * is temporarily idle during headless 24-proc compute/render), always route preemption
     * retirement directly to CPU 3 DxgkNotifyDpc so Vc7DpcRoutine never runs on IRQ-heavy CPU 0! */
    {
        BOOLEAN onDedicatedDpcCpu = (KeQueryActiveProcessorCountEx(0) < 4UL ||
                                     KeGetCurrentProcessorNumberEx(NULL) == 3UL);
        BOOLEAN displayOff = ((!Ext->Sources[0].Visible && !Ext->Sources[1].Visible) ||
                              (!Ext->Targets[0].PoweredOn && !Ext->Targets[1].PoweredOn));

        if ((displayOff || (!Ext->OsVsyncInterruptEnabled && onDedicatedDpcCpu)) &&
            !Ext->Node0JobRunning &&
            !Ext->Node0Notifying &&
            Ext->Node0Head == Ext->Node0Tail &&
            Ext->Started &&
            !Ext->Removing &&
            InterlockedCompareExchange(&Ext->InDxgkDpc, 0L, 0L) == 0L &&
            InterlockedCompareExchange(&Ext->DxgkDpcPending, 1L, 0L) == 0L) {
            VC7_NOTIFY_SYNC_CTX syncCtx;
            BOOLEAN retVal = FALSE;
            NTSTATUS st;
            UINT lastDone = Ext->Node0LastCompletedFence;
            BOOLEAN needKick;

            Ext->PreemptPending = FALSE;
            Ext->Node0Notifying = TRUE;
            KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);

            RtlZeroMemory(&syncCtx, sizeof(syncCtx));
            syncCtx.Ext                                      = Ext;
            syncCtx.Notify.InterruptType                     = DXGK_INTERRUPT_DMA_PREEMPTED;
            syncCtx.Notify.DmaPreempted.PreemptionFenceId    = Preempt->PreemptionFenceId;
            syncCtx.Notify.DmaPreempted.LastCompletedFenceId = lastDone;
            syncCtx.Notify.DmaPreempted.NodeOrdinal          = 0;
            syncCtx.Notify.DmaPreempted.EngineOrdinal        = 0;
            syncCtx.QueueDpc                                 = TRUE;

            st = Ext->DxgkInterface.DxgkCbSynchronizeExecution(
                Ext->DxgkDeviceHandle,
                Vc7Node0NotifySyncCallback,
                &syncCtx,
                0,
                &retVal
            );
            if (!NT_SUCCESS(st) || !retVal) {
                (VOID)InterlockedExchange(&Ext->DxgkDpcPending, 0L);
                if (InterlockedExchange(&Ext->DeferNode0Kick, 0L) != 0L && Ext->Node0Ready) {
                    (VOID)KeInsertQueueDpc(&Ext->Node0Dpc, NULL, NULL);
                }
            }

            KeAcquireSpinLock(&Ext->Node0Lock, &oldIrql);
            Ext->Node0Notifying = FALSE;
            needKick = (Ext->PreemptPending || (!Ext->Node0JobRunning && Ext->Node0Head != Ext->Node0Tail));
            KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);
            if (needKick) {
                if (NT_SUCCESS(st) && retVal &&
                    InterlockedCompareExchange(&Ext->DxgkDpcPending, 0L, 0L) != 0L) {
                    (VOID)InterlockedExchange(&Ext->DeferNode0Kick, 1L);
                    if (InterlockedCompareExchange(&Ext->DxgkDpcPending, 0L, 0L) == 0L &&
                        InterlockedExchange(&Ext->DeferNode0Kick, 0L) != 0L) {
                        (VOID)KeInsertQueueDpc(&Ext->Node0Dpc, NULL, NULL);
                    }
                } else {
                    Vc7Node0RequestKick(Ext);
                }
            }
            if (NT_SUCCESS(st) && retVal) {
                Vc7PrefetchDxgkDpcState(Ext);
            }
            return STATUS_SUCCESS;
        }
    }

    /* Zero-abort drain-then-preempt when busy or on CPU 0/1/2: let already-submitted ring
     * jobs finish in FIFO order (or arm DxgkNotifyDpc directly when idle) on 0-ISR CPU 3! */
    {
        BOOLEAN queueCpu3Notify = FALSE;
        BOOLEAN needKickPreempt = FALSE;

        Ext->PendingPreemptFenceId = Preempt->PreemptionFenceId;
        Ext->PreemptPending        = TRUE;
        if (!Ext->Node0JobRunning && !Ext->Node0Notifying && Ext->Node0Head == Ext->Node0Tail) {
            Ext->PendingNotifyPreempt = TRUE;
            Ext->Node0Notifying       = TRUE;
            (VOID)InterlockedOr(&Ext->PendingNotifyFlags, VC7_NOTIFY_PEND_NODE0);
            queueCpu3Notify           = TRUE;
        } else {
            needKickPreempt = (!Ext->Node0JobRunning && !Ext->Node0Notifying);
        }
        KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);

        if (queueCpu3Notify) {
            if (Ext->Started && !Ext->Removing && Ext->Node0Ready &&
                InterlockedCompareExchange(&Ext->InDxgkDpc, 0L, 0L) == 0L) {
                (VOID)KeInsertQueueDpc(&Ext->DxgkNotifyDpc, NULL, NULL);
            }
        } else if (needKickPreempt) {
            Vc7Node0RequestKick(Ext);
        }
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Vc7Node0ResetEngine(
    PVC7_DEVICE_EXTENSION Ext,
    PUINT OutLastAbortedFenceId
)
{
    KIRQL oldIrql;
    UINT abortedFence = 0;

    if (Ext == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    /* Quiesce any in-flight Node0Dpc across all cores before resetting V3D 7.1.6 or mutating Node0Ring */
    (VOID)InterlockedExchange(&Ext->Node0InReset, 1L);
    (VOID)KeRemoveQueueDpc(&Ext->Node0Dpc);
    if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
        KeFlushQueuedDpcs();
    }
    for (ULONG spin = 0UL; spin < 2000UL && ReadAcquire(&Ext->Node0DpcRescan) != 0L; spin++) {
        KeStallExecutionProcessor(1);
    }

    /* 1. Soft-reset ONLY V3D 7.1.6 via V3D_SMS (<= 50 us) — HVS6 & HDMI0/1 stay 100% untouched! */
    {
        ULONGLONG prevActiveRootPd;
        KeAcquireSpinLock(&Ext->MmuLock, &oldIrql);
        prevActiveRootPd           = Ext->ActiveRootPdPhys;
        Ext->ActiveDetileBindValid = FALSE;
        Ext->ActiveMmuGen          = 0L;
        Vc7MmuInvalidateRootPdHwSlotLocked(Ext, 0ULL);
        KeReleaseSpinLock(&Ext->MmuLock, oldIrql);

        (VOID)Vc7V3dSmsResetCore(Ext);
        if (prevActiveRootPd != 0ULL) {
            (VOID)Vc7MmuSyncProcessToHw(Ext, prevActiveRootPd, FALSE);
        }
    }
    Vc7Node0EnableHwIrqs(Ext);

    /* 2. Abort ONLY the hung head job & flush ring (VidSch resubmits all packets > LastAbortedFenceId) */
    KeAcquireSpinLock(&Ext->Node0Lock, &oldIrql);
    if ((Ext->Node0JobRunning || Ext->Node0Head != Ext->Node0Tail) &&
        Ext->Node0Ring != NULL) {
        ULONG headSlot = (Ext->Node0JobRunning ? Ext->Node0ActiveSlot : Ext->Node0Head) % VC7_NODE0_RING_SIZE;
        if (Ext->Node0Ring[headSlot].InUse) {
            abortedFence = Ext->Node0Ring[headSlot].SubmissionFenceId;
        } else {
            abortedFence = Ext->Node0LastCompletedFence;
        }
    } else {
        abortedFence = Ext->Node0LastSubmittedFence;
    }
    if (Ext->Node0Ring != NULL) {
        for (ULONG s = 0; s < VC7_NODE0_RING_SIZE; s++) {
            Ext->Node0Ring[s].InUse     = FALSE;
            Ext->Node0Ring[s].IsAborted = TRUE;
            Ext->Node0Ring[s].Stage     = Vc7StageIdle;
        }
    }
    Ext->Node0JobRunning         = FALSE;
    Ext->Node0Notifying          = FALSE;
    Ext->PendingNotifyCompleted  = FALSE;
    Ext->PendingCompletedFenceId = 0;
    Ext->PendingNotifyPreempt    = FALSE;
    (VOID)InterlockedAnd(&Ext->PendingNotifyFlags, ~VC7_NOTIFY_PEND_NODE0);
    (VOID)InterlockedExchange(&Ext->Node0ActiveHw, VC7_NODE0_HW_NONE);
    Ext->Node0Head               = 0;
    Ext->Node0Tail               = 0;
    Ext->PreemptPending          = FALSE;
    (VOID)InterlockedExchange((volatile LONG *)&Ext->Node0LastPreemptFence, 0L);
    (VOID)InterlockedExchange(&Ext->DeferNode0Kick, 0);
    (VOID)InterlockedExchange(&Ext->Node0EngineHung, 0);
    (VOID)InterlockedExchange(&Ext->OverflowNextChunk, 0);
    (VOID)InterlockedExchange(&Ext->OverflowMaskCapped, 0);
    (VOID)InterlockedExchange(&Ext->PendingV3dHubIrq, 0);
    (VOID)InterlockedExchange(&Ext->PendingV3dCoreIrq, 0);
    (VOID)InterlockedExchange(&Ext->PendingV3dFault, 0);
    Ext->Node0LastSubmittedFence = abortedFence;
    Ext->Node0LastCompletedFence = abortedFence;
    KeReleaseSpinLock(&Ext->Node0Lock, oldIrql);

    (VOID)InterlockedExchange(&Ext->Node0InReset, 0L);
    if (Ext->Started && !Ext->Removing &&
        InterlockedCompareExchange(&Ext->PendingNotifyFlags, 0L, 0L) != 0L &&
        InterlockedCompareExchange(&Ext->DxgkDpcPending, 0L, 0L) == 0L &&
        InterlockedCompareExchange(&Ext->InDxgkDpc, 0L, 0L) == 0L) {
        (VOID)KeInsertQueueDpc(&Ext->DxgkNotifyDpc, NULL, NULL);
    }

    (VOID)InterlockedIncrement(&Ext->Node0TdrResetCount);

    if (OutLastAbortedFenceId != NULL) {
        *OutLastAbortedFenceId = abortedFence;
    }

    return STATUS_SUCCESS;
}
