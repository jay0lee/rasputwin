/*
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 *
 * Copyright (c) 2026, RasPutWin Project. All rights reserved.
 *
 * BCM2712 40-Bit DMA4 ("dma40", _SB.DMA1 @ 0x1000010600) Cyclic Audio Engine
 * Local Ch 0 (+0x000, GIC 118) -> HDMI0 MAI_HD (0x107C72001C)
 * Local Ch 1 (+0x100, GIC 119) -> HDMI1 MAI_HD (0x107C72003C)
 * NEVER touches local Ch 5 (+0x500, VPU-owned).
 */

#include "vc7aud.h"

static __forceinline ULONGLONG
Vc7AudReadCntpct()
{
    return (ULONGLONG)_ReadStatusReg(ARM64_SYSREG(3, 3, 14, 0, 1));
}

static __forceinline ULONG
Vc7DmaRead32(
    _In_ const VC7AUD_DMA_CHANNEL *Ch,
    _In_ ULONG Offset
)
{
    NT_ASSERT(Ch->PortId < VC7_HDMI_MAX_PORTS);
    return READ_REGISTER_NOFENCE_ULONG((volatile ULONG *)(Ch->ChRegs + Offset));
}

static __forceinline VOID
Vc7DmaWrite32(
    _In_ const VC7AUD_DMA_CHANNEL *Ch,
    _In_ ULONG Offset,
    _In_ ULONG Value
)
{
    NT_ASSERT(Ch->PortId < VC7_HDMI_MAX_PORTS);
    __dmb(_ARM64_BARRIER_OSH);
    WRITE_REGISTER_NOFENCE_ULONG((volatile ULONG *)(Ch->ChRegs + Offset), Value);
}

_Use_decl_annotations_
VOID
Vc7AudZeroUncached(
    PVOID Va,
    SIZE_T Bytes
)
{
    /*
     * Avoid RtlZeroMemory (DC ZVA) on ARM64 PAGE_NOCACHE / PAGE_WRITECOMBINE
     * mappings to prevent alignment faults on non-cacheable memory types.
     */
    volatile ULONG64 *p64 = (volatile ULONG64 *)Va;
    SIZE_T qwords = Bytes >> 3;
    for (SIZE_T i = 0; i < qwords; i++) {
        WRITE_REGISTER_NOFENCE_ULONG64(&p64[i], 0ULL);
    }
    volatile UCHAR *tail = (volatile UCHAR *)(p64 + qwords);
    for (SIZE_T b = 0; b < (Bytes & 7U); b++) {
        WRITE_REGISTER_NOFENCE_UCHAR(&tail[b], 0);
    }
    __dsb(_ARM64_BARRIER_SY);
}

static VOID
Vc7AudUpdateMaxAtomic(
    _Inout_ volatile LONG *TargetMax,
    _In_ LONG Sample
)
{
    LONG cur = InterlockedCompareExchange(TargetMax, 0, 0);
    while (Sample > cur) {
        LONG prev = InterlockedCompareExchange(TargetMax, Sample, cur);
        if (prev == cur) {
            break;
        }
        cur = prev;
    }
}

_Use_decl_annotations_
PVOID
Vc7AudAllocContiguous40Bit(
    SIZE_T Bytes,
    ULONG ProtectFlags,
    PULONGLONG OutPhysAddr
)
{
    PHYSICAL_ADDRESS lowHi;
    PHYSICAL_ADDRESS lowZero;
    PHYSICAL_ADDRESS high40;
    PHYSICAL_ADDRESS zeroMultiple;
    PVOID va;

    *OutPhysAddr = 0;
    if (Bytes == 0) {
        return NULL;
    }

    lowHi.QuadPart        = 0x100000000LL;   /* Prefer >= 4 GB so < 4 GB stays free for RP1 */
    lowZero.QuadPart      = 0LL;
    /* Enforce 37-bit (< 128 GB) physical ceiling so VC7_DMA4_CB (PA >> 5) never overflows */
    high40.QuadPart       = 0x1FFFFFFFFFLL;
    zeroMultiple.QuadPart = 0LL;

    va = MmAllocateContiguousNodeMemory(
        Bytes,
        lowHi,
        high40,
        zeroMultiple,
        ProtectFlags,
        MM_ANY_NODE_OK);

    if (va == NULL) {
        va = MmAllocateContiguousNodeMemory(
            Bytes,
            lowZero,
            high40,
            zeroMultiple,
            ProtectFlags,
            MM_ANY_NODE_OK);
    }

    if (va == NULL) {
        return NULL;
    }

    PHYSICAL_ADDRESS pa = MmGetPhysicalAddress(va);
    ULONGLONG phys = (ULONGLONG)pa.QuadPart;
    if (((phys + Bytes - 1ULL) >> 37) != 0ULL) {
        MmFreeContiguousMemory(va);
        return NULL;
    }

    Vc7AudZeroUncached(va, Bytes);
    *OutPhysAddr = phys;
    return va;
}

_Use_decl_annotations_
VOID
Vc7AudFreeContiguous40Bit(
    PVOID Va
)
{
    if (Va != NULL) {
        MmFreeContiguousMemory(Va);
    }
}

static BOOLEAN
Vc7AudDmaHaltHardware(
    _Inout_ PVC7AUD_DMA_CHANNEL Ch
)
{
    ULONG cs;
    ULONG i;
    BOOLEAN didReset = FALSE;

    if (Ch == NULL || Ch->ChRegs == NULL || Ch->PortId >= VC7_HDMI_MAX_PORTS) {
        return TRUE;
    }

    cs = Vc7DmaRead32(Ch, VC7_DMA4_CS);
    if ((cs & (VC7_DMA4_CS_ACTIVE | VC7_DMA4_CS_DMA_BUSY)) != 0) {
        Vc7DmaWrite32(Ch, VC7_DMA4_CS, VC7_DMA4_CS_HALT | VC7_DMA4_CS_INT | VC7_DMA4_CS_END);
        for (i = 0; i < 100UL; i++) {
            cs = Vc7DmaRead32(Ch, VC7_DMA4_CS);
            if ((cs & (VC7_DMA4_CS_ACTIVE | VC7_DMA4_CS_DMA_BUSY)) == 0) {
                break;
            }
            KeStallExecutionProcessor(5);
        }

        cs = Vc7DmaRead32(Ch, VC7_DMA4_CS);
        if ((cs & (VC7_DMA4_CS_ACTIVE | VC7_DMA4_CS_DMA_BUSY)) != 0) {
            Vc7DmaWrite32(
                Ch,
                VC7_DMA4_CS,
                VC7_DMA4_CS_ABORT | VC7_DMA4_CS_HALT | VC7_DMA4_CS_INT | VC7_DMA4_CS_END);
            for (i = 0; i < 40UL; i++) {
                cs = Vc7DmaRead32(Ch, VC7_DMA4_CS);
                if ((cs & (VC7_DMA4_CS_ACTIVE | VC7_DMA4_CS_DMA_BUSY)) == 0) {
                    break;
                }
                KeStallExecutionProcessor(5);
            }
        }

        /*
         * If the channel halted while WR_PAUSED on an inactive DREQ (ACTIVE==0 and
         * OUTSTANDING_TXNS==0, but DMA_BUSY==1 due to prefetched FIFO words),
         * safely issue DEBUG_RESET now that zero AXI transactions are in flight.
         */
        cs = Vc7DmaRead32(Ch, VC7_DMA4_CS);
        if ((cs & (VC7_DMA4_CS_ACTIVE | VC7_DMA4_CS_OUTSTANDING_TXNS)) == 0 &&
            (cs & VC7_DMA4_CS_DMA_BUSY) != 0) {
            Vc7DmaWrite32(Ch, VC7_DMA4_DEBUG, VC7_DMA4_DEBUG_RESET);
            KeStallExecutionProcessor(2);
            didReset = TRUE;
        }
    }

    Vc7DmaWrite32(Ch, VC7_DMA4_CS, VC7_DMA4_CS_INT | VC7_DMA4_CS_END);
    (VOID)Vc7DmaRead32(Ch, VC7_DMA4_DEBUG);
    return didReset;
}

static
_Function_class_(KSERVICE_ROUTINE)
_IRQL_requires_(HIGH_LEVEL) /* DIRQL */
BOOLEAN
NTAPI
Vc7AudDmaIsr(
    _In_ PKINTERRUPT Interrupt,
    _In_opt_ PVOID ServiceContext
)
{
    UNREFERENCED_PARAMETER(Interrupt);

    PVC7AUD_DMA_CHANNEL ch = (PVC7AUD_DMA_CHANNEL)ServiceContext;
    if (ch == NULL || ch->ChRegs == NULL || ch->PortId >= VC7_HDMI_MAX_PORTS) {
        return FALSE;
    }

    __isb(_ARM64_BARRIER_SY);
    ULONGLONG t0 = Vc7AudReadCntpct();

    ULONG cs = Vc7DmaRead32(ch, VC7_DMA4_CS);
    if ((cs & (VC7_DMA4_CS_INT | VC7_DMA4_CS_ERROR)) == 0) {
        return FALSE;
    }

    ULONG ack = (cs & ~(VC7_DMA4_CS_HALT | VC7_DMA4_CS_ABORT)) |
                VC7_DMA4_CS_INT | VC7_DMA4_CS_END;
    if ((cs & VC7_DMA4_CS_ERROR) != 0) {
        ULONG dbg = Vc7DmaRead32(ch, VC7_DMA4_DEBUG);
        InterlockedExchange(&ch->LastDmaDebug, (LONG)dbg);
        InterlockedIncrement(&ch->DmaErrorCount);
        if ((dbg & VC7_DMA4_DEBUG_ERR_MASK) != 0) {
            Vc7DmaWrite32(ch, VC7_DMA4_DEBUG, dbg & VC7_DMA4_DEBUG_ERR_MASK);
        }
        /* Disarm ACTIVE on fatal AXI/DMA error to prevent a level-sensitive GIC interrupt storm */
        ack &= ~VC7_DMA4_CS_ACTIVE;
    }
    Vc7DmaWrite32(ch, VC7_DMA4_CS, ack);

    InterlockedIncrement64(&ch->IrqCount);
    KeInsertQueueDpc(&ch->Dpc, NULL, NULL);

    ULONGLONG t1 = Vc7AudReadCntpct();
    ULONGLONG freq = ch->Adapter->GetQpcFreqHz();
    if (freq != 0 && t1 >= t0) {
        ULONG us = (ULONG)(((t1 - t0) * 1000000ULL) / freq);
        Vc7AudUpdateMaxAtomic(&ch->MaxIsrUs, (LONG)us);
    }

    return TRUE;
}

static
_Function_class_(KDEFERRED_ROUTINE)
_IRQL_requires_(DISPATCH_LEVEL)
VOID
NTAPI
Vc7AudDmaDpc(
    _In_ PKDPC Dpc,
    _In_opt_ PVOID DeferredContext,
    _In_opt_ PVOID SystemArgument1,
    _In_opt_ PVOID SystemArgument2
)
{
    UNREFERENCED_PARAMETER(Dpc);
    UNREFERENCED_PARAMETER(SystemArgument1);
    UNREFERENCED_PARAMETER(SystemArgument2);

    PVC7AUD_DMA_CHANNEL ch = (PVC7AUD_DMA_CHANNEL)DeferredContext;
    if (ch == NULL || ch->Adapter == NULL) {
        return;
    }

    __isb(_ARM64_BARRIER_SY);
    ULONGLONG t0 = Vc7AudReadCntpct();

    KeAcquireSpinLockAtDpcLevel(&ch->StreamLock);
    CMiniportWaveRTStream *stream = ch->ActiveStream;
    if (stream != NULL) {
        stream->OnDmaDpc(ch);
    }
    KeReleaseSpinLockFromDpcLevel(&ch->StreamLock);

    ULONGLONG t1 = Vc7AudReadCntpct();
    ULONGLONG freq = ch->Adapter->GetQpcFreqHz();
    if (freq != 0 && t1 >= t0) {
        ULONG us = (ULONG)(((t1 - t0) * 1000000ULL) / freq);
        Vc7AudUpdateMaxAtomic(&ch->MaxDpcUs, (LONG)us);
    }
}

_Use_decl_annotations_
NTSTATUS
Vc7AudDmaConnectChannel(
    PVC7AUD_DMA_CHANNEL Ch,
    CVc7AudAdapter *Adapter,
    ULONG PortId,
    PUCHAR Dma1Base,
    PCM_PARTIAL_RESOURCE_DESCRIPTOR IntTranslated,
    PCM_PARTIAL_RESOURCE_DESCRIPTOR IntUntranslated
)
{
    IO_CONNECT_INTERRUPT_PARAMETERS params;

    if (PortId >= VC7_HDMI_MAX_PORTS || Dma1Base == NULL || IntTranslated == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    RtlZeroMemory(Ch, sizeof(*Ch));
    Ch->Adapter = Adapter;
    Ch->PortId  = PortId;
    Ch->ChRegs  = Dma1Base + VC7_DMA4_CH_OFFSET(PortId);
    KeInitializeSpinLock(&Ch->StreamLock);
    KeInitializeDpc(&Ch->Dpc, Vc7AudDmaDpc, Ch);
    KeSetImportanceDpc(&Ch->Dpc, HighImportance);

    /* Ensure channel 0 / 1 starts cleanly halted before connecting GIC 118 / 119 */
    (VOID)Vc7AudDmaHaltHardware(Ch);

    RtlZeroMemory(&params, sizeof(params));
    params.Version = CONNECT_FULLY_SPECIFIED;
    params.FullySpecified.PhysicalDeviceObject = Adapter->GetPhysicalDeviceObject();
    params.FullySpecified.InterruptObject = &Ch->InterruptObj;
    params.FullySpecified.ServiceRoutine  = Vc7AudDmaIsr;
    params.FullySpecified.ServiceContext  = Ch;
    params.FullySpecified.SpinLock        = NULL;
    params.FullySpecified.SynchronizeIrql = (KIRQL)IntTranslated->u.Interrupt.Level;
    params.FullySpecified.FloatingSave    = FALSE;
    params.FullySpecified.ShareVector     =
        (IntTranslated->ShareDisposition == CmResourceShareShared) ? TRUE : FALSE;
    params.FullySpecified.Vector          = IntTranslated->u.Interrupt.Vector;
    params.FullySpecified.Irql            = (KIRQL)IntTranslated->u.Interrupt.Level;
    params.FullySpecified.InterruptMode   =
        ((IntTranslated->Flags & CM_RESOURCE_INTERRUPT_LATCHED) != 0) ? Latched : LevelSensitive;
    params.FullySpecified.ProcessorEnableMask = IntTranslated->u.Interrupt.Affinity;
    params.FullySpecified.Group           = 0;
    UNREFERENCED_PARAMETER(IntUntranslated);

    return IoConnectInterruptEx(&params);
}

_Use_decl_annotations_
VOID
Vc7AudDmaDisconnectChannel(
    PVC7AUD_DMA_CHANNEL Ch
)
{
    if (Ch == NULL) {
        return;
    }

    if (Ch->InterruptObj != NULL) {
        IO_DISCONNECT_INTERRUPT_PARAMETERS disc;
        RtlZeroMemory(&disc, sizeof(disc));
        disc.Version = CONNECT_FULLY_SPECIFIED;
        disc.ConnectionContext.InterruptObject = Ch->InterruptObj;
        IoDisconnectInterruptEx(&disc);
        Ch->InterruptObj = NULL;
    }

    KeRemoveQueueDpc(&Ch->Dpc);

    KIRQL oldIrql;
    KeAcquireSpinLock(&Ch->StreamLock, &oldIrql);
    if (Ch->ActiveStream != NULL) {
        Ch->ActiveStream->ResetResumePosition();
        Ch->ActiveStream->SetStateLocked(KSSTATE_STOP);
        Ch->ActiveStream = NULL;
    }
    if (Ch->ChRegs != NULL) {
        (VOID)Vc7AudDmaHaltHardware(Ch);
        Ch->ChRegs = NULL;
    }
    KeReleaseSpinLock(&Ch->StreamLock, oldIrql);
}

_Use_decl_annotations_
NTSTATUS
Vc7AudDmaStartStream(
    PVC7AUD_DMA_CHANNEL Ch,
    CMiniportWaveRTStream *Stream,
    ULONG DmaDreq,
    ULONGLONG MaiDataPhysAddr
)
{
    if (Ch == NULL || Stream == NULL || Ch->Adapter == NULL || Ch->Adapter->IsRemoving()) {
        return STATUS_DEVICE_NOT_READY;
    }

    const ULONG scbCount          = Stream->GetScbCount();
    const ULONG shadowBytesPerScb = Stream->GetShadowBytesPerScb();
    const ULONG shadowRingBytes   = Stream->GetShadowRingBytes();
    const ULONGLONG shadowPhys    = Stream->GetShadowPhys();
    const ULONGLONG scbPhys       = Stream->GetScbPhys();
    PVC7_DMA4_SCB scbRing         = Stream->GetScbVa();

    if (scbCount == 0 || scbCount > VC7AUD_MAX_SCBS ||
        shadowBytesPerScb == 0 || shadowRingBytes == 0 || scbRing == NULL ||
        (scbPhys & 0x1FULL) != 0 ||
        (((scbPhys + ((ULONGLONG)scbCount + 1ULL) * sizeof(VC7_DMA4_SCB) - 1ULL) >> 37) != 0ULL) ||
        (((shadowPhys + (ULONGLONG)shadowRingBytes - 1ULL) >> 40) != 0ULL)) {
        return STATUS_INVALID_PARAMETER;
    }

    /* Populate cyclic 32-byte DMA4_SCB descriptor ring in MmNonCached memory */
    const ULONG tiVal =
        VC7_DMA4_TI_D_WAITS(31) |
        VC7_DMA4_TI_D_DREQ |
        VC7_DMA4_TI_PERMAP(DmaDreq) |
        VC7_DMA4_TI_WAIT_RESP |
        VC7_DMA4_TI_INTEN;
    const ULONG destLo = (ULONG)(MaiDataPhysAddr & 0xFFFFFFFFULL);
    const ULONG destHi =
        VC7_DMA4_XI_SIZE_32 |
        VC7_DMA4_XI_BURST_LEN(0) |
        VC7_DMA4_XI_ADDR_HI(MaiDataPhysAddr);

    for (ULONG i = 0; i < scbCount; i++) {
        ULONGLONG srcPhys  = shadowPhys + (ULONGLONG)i * (ULONGLONG)shadowBytesPerScb;
        ULONGLONG nextPhys = scbPhys + (ULONGLONG)((i + 1UL) % scbCount) * sizeof(VC7_DMA4_SCB);
        volatile ULONG *w  = (volatile ULONG *)&scbRing[i];

        WRITE_REGISTER_NOFENCE_ULONG(&w[0], tiVal);
        WRITE_REGISTER_NOFENCE_ULONG(&w[1], (ULONG)(srcPhys & 0xFFFFFFFFULL));
        WRITE_REGISTER_NOFENCE_ULONG(
            &w[2],
            VC7_DMA4_XI_SIZE_128 |
            VC7_DMA4_XI_INC |
            VC7_DMA4_XI_BURST_LEN(3) |
            VC7_DMA4_XI_ADDR_HI(srcPhys));
        WRITE_REGISTER_NOFENCE_ULONG(&w[3], destLo);
        WRITE_REGISTER_NOFENCE_ULONG(&w[4], destHi);
        WRITE_REGISTER_NOFENCE_ULONG(&w[5], shadowBytesPerScb);
        WRITE_REGISTER_NOFENCE_ULONG(&w[6], (ULONG)(nextPhys >> 5));
        WRITE_REGISTER_NOFENCE_ULONG(&w[7], 0UL);
    }

    /* Pre-format full ring from initial or paused offset, then track 2 slices ahead of live DMA */
    Stream->PrepareShadowRingForStart();

    const ULONG startSlice = Stream->GetResumeStartSlice();
    const ULONG intraBytes = Stream->GetResumeIntraBytes();
    ULONGLONG startScbPhys = scbPhys + (ULONGLONG)startSlice * sizeof(VC7_DMA4_SCB);
    if (intraBytes > 0UL && intraBytes < shadowBytesPerScb) {
        /*
         * Program one-shot resume trampoline SCB at scbRing[scbCount] to drain the
         * remaining tail of startSlice from (shadowPhys + startSlice*S + intraBytes)
         * and then seamlessly rejoin the cyclic ring at (startSlice + 1) % scbCount.
         */
        ULONGLONG remSrcPhys = shadowPhys +
                               (ULONGLONG)startSlice * (ULONGLONG)shadowBytesPerScb +
                               (ULONGLONG)intraBytes;
        ULONGLONG nextPhys   = scbPhys +
                               (ULONGLONG)((startSlice + 1UL) % scbCount) * sizeof(VC7_DMA4_SCB);
        ULONG remBytes       = shadowBytesPerScb - intraBytes;
        volatile ULONG *rw   = (volatile ULONG *)&scbRing[scbCount];

        WRITE_REGISTER_NOFENCE_ULONG(&rw[0], tiVal);
        WRITE_REGISTER_NOFENCE_ULONG(&rw[1], (ULONG)(remSrcPhys & 0xFFFFFFFFULL));
        WRITE_REGISTER_NOFENCE_ULONG(
            &rw[2],
            VC7_DMA4_XI_SIZE_128 |
            VC7_DMA4_XI_INC |
            VC7_DMA4_XI_BURST_LEN(0) |
            VC7_DMA4_XI_ADDR_HI(remSrcPhys));
        WRITE_REGISTER_NOFENCE_ULONG(&rw[3], destLo);
        WRITE_REGISTER_NOFENCE_ULONG(&rw[4], destHi);
        WRITE_REGISTER_NOFENCE_ULONG(&rw[5], remBytes);
        WRITE_REGISTER_NOFENCE_ULONG(&rw[6], (ULONG)(nextPhys >> 5));
        WRITE_REGISTER_NOFENCE_ULONG(&rw[7], 0UL);

        startScbPhys = scbPhys + (ULONGLONG)scbCount * sizeof(VC7_DMA4_SCB);
    }
    __dsb(_ARM64_BARRIER_SY);

    KIRQL oldIrql;
    KeAcquireSpinLock(&Ch->StreamLock, &oldIrql);
    if (Ch->ChRegs == NULL || Ch->InterruptObj == NULL || Ch->Adapter->IsRemoving()) {
        KeReleaseSpinLock(&Ch->StreamLock, oldIrql);
        return STATUS_DEVICE_NOT_READY;
    }

    (VOID)Vc7AudDmaHaltHardware(Ch);

    /* Safe channel reset while guaranteed ACTIVE==0 && DMA_BUSY==0 */
    ULONG dbg = Vc7DmaRead32(Ch, VC7_DMA4_DEBUG);
    Vc7DmaWrite32(
        Ch,
        VC7_DMA4_DEBUG,
        (dbg & VC7_DMA4_DEBUG_ERR_MASK) |
        VC7_DMA4_DEBUG_RESET |
        VC7_DMA4_DEBUG_INT_ON_ERROR |
        VC7_DMA4_DEBUG_HALT_ON_ERROR);
    KeStallExecutionProcessor(2);
    (VOID)Vc7DmaRead32(Ch, VC7_DMA4_DEBUG);

    Stream->SetStateLocked(KSSTATE_RUN);
    Ch->ActiveStream = Stream;
    Vc7DmaWrite32(Ch, VC7_DMA4_CB, (ULONG)(startScbPhys >> 5));
    Vc7DmaWrite32(
        Ch,
        VC7_DMA4_CS,
        VC7_DMA4_CS_WAIT_OUTSTANDING |
        VC7_DMA4_CS_DISDEBUG |
        VC7_DMA4_CS_PANIC_QOS(15) |
        VC7_DMA4_CS_QOS(12) |
        VC7_DMA4_CS_INT |
        VC7_DMA4_CS_END |
        VC7_DMA4_CS_ACTIVE);
    KeReleaseSpinLock(&Ch->StreamLock, oldIrql);

    return STATUS_SUCCESS;
}

_Use_decl_annotations_
VOID
Vc7AudDmaStopStream(
    PVC7AUD_DMA_CHANNEL Ch,
    CMiniportWaveRTStream *Stream,
    KSSTATE NewState
)
{
    KIRQL oldIrql;
    KeAcquireSpinLock(&Ch->StreamLock, &oldIrql);
    if (Ch->ActiveStream == Stream) {
        ULONGLONG preHaltPos = 0ULL;
        BOOLEAN haveHw = (Ch->ChRegs != NULL);
        if (NewState != KSSTATE_STOP && haveHw) {
            preHaltPos = Vc7AudDmaQueryShadowBytePos(Ch, Stream);
        }
        BOOLEAN didReset = haveHw ? Vc7AudDmaHaltHardware(Ch) : TRUE;
        if (NewState == KSSTATE_STOP) {
            Stream->ResetResumePosition();
        } else {
            ULONGLONG haltedPos = (!didReset && Ch->ChRegs != NULL)
                                      ? Vc7AudDmaQueryShadowBytePos(Ch, Stream)
                                      : preHaltPos;
            Stream->LatchPausedShadowBytePos(haltedPos);
        }
        Ch->ActiveStream = NULL;
    } else if (NewState == KSSTATE_STOP) {
        Stream->ResetResumePosition();
    }
    Stream->SetStateLocked(NewState);
    KeReleaseSpinLock(&Ch->StreamLock, oldIrql);

    KeFlushQueuedDpcs();
}

_Use_decl_annotations_
ULONGLONG
Vc7AudDmaQueryShadowBytePos(
    PVC7AUD_DMA_CHANNEL Ch,
    const CMiniportWaveRTStream *Stream
)
{
    const ULONG scbCount          = Stream->GetScbCount();
    const ULONG shadowBytesPerScb = Stream->GetShadowBytesPerScb();
    const ULONG shadowRingBytes   = Stream->GetShadowRingBytes();
    const ULONG intraBytes        = Stream->GetResumeIntraBytes();
    const ULONG scbBaseShifted    = (ULONG)(Stream->GetScbPhys() >> 5);

    if (Ch == NULL || Ch->ChRegs == NULL ||
        scbCount == 0 || shadowBytesPerScb == 0 || shadowRingBytes == 0) {
        return 0ULL;
    }

    ULONG cb0 = 0;
    ULONG ti  = 0;
    ULONG rem = 0;
    BOOLEAN matched = FALSE;
    for (ULONG attempt = 0; attempt < 4UL; attempt++) {
        cb0 = Vc7DmaRead32(Ch, VC7_DMA4_CB);
        ti  = Vc7DmaRead32(Ch, VC7_DMA4_TI);
        rem = Vc7DmaRead32(Ch, VC7_DMA4_LEN);
        ULONG cb1 = Vc7DmaRead32(Ch, VC7_DMA4_CB);
        if (cb0 == cb1) {
            matched = TRUE;
            break;
        }
    }

    ULONG rawIdx = (cb0 >= scbBaseShifted) ? (cb0 - scbBaseShifted) : 0UL;
    ULONG maxRem = (rawIdx == scbCount && intraBytes < shadowBytesPerScb)
                       ? (shadowBytesPerScb - intraBytes)
                       : shadowBytesPerScb;
    if (!matched || (rem == 0UL && ti == 0UL) || rem > maxRem) {
        rem = maxRem;
    }

    ULONG idx = (rawIdx == scbCount) ? Stream->GetResumeStartSlice() : rawIdx;
    if (idx >= scbCount) {
        idx = 0UL;
    }

    ULONG consumed = shadowBytesPerScb - rem;
    ULONGLONG pos = (ULONGLONG)idx * (ULONGLONG)shadowBytesPerScb + (ULONGLONG)consumed;
    if (pos >= (ULONGLONG)shadowRingBytes) {
        pos = 0ULL;
    }
    return pos;
}

_Use_decl_annotations_
ULONG
Vc7AudDmaQueryCurrentSlice(
    PVC7AUD_DMA_CHANNEL Ch,
    const CMiniportWaveRTStream *Stream
)
{
    const ULONG scbCount       = Stream->GetScbCount();
    const ULONG scbBaseShifted = (ULONG)(Stream->GetScbPhys() >> 5);
    if (Ch == NULL || Ch->ChRegs == NULL || scbCount == 0UL) {
        return 0UL;
    }

    ULONG cb = Vc7DmaRead32(Ch, VC7_DMA4_CB);
    ULONG idx = (cb >= scbBaseShifted) ? (cb - scbBaseShifted) : 0UL;
    if (idx == scbCount) {
        idx = Stream->GetResumeStartSlice();
    }
    return (idx < scbCount) ? idx : 0UL;
}
