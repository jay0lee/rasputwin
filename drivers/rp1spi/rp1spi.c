/*
 * RasPutWin - Raspberry Pi RP1 DesignWare dw_apb_ssi SpbCx 1.1 Driver (rp1spi.sys)
 *
 * Matches: ACPI\VEN_RP1B&DEV_0005, ACPI\RP1B0005 (SPI0..SPI8, 9 instances)
 * Native Windows 11 SpbCx 1.1 SPI controller driver supporting SPI Modes 0..3,
 * 8/16/32-bit frames, programmable BAUDR clock divider from 200 MHz RP1_CLK_SYS,
 * Read, Write, Sequence, and IOCTL_SPB_FULL_DUPLEX transfers.
 * Hardware slave-only ports (SPI4 @ 0x60000, SPI7 @ 0x6c000) initialize cleanly
 * and return STATUS_NOT_SUPPORTED on master target attachment.
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 */

#include <ntddk.h>
#include <wdf.h>
#include <wdmsec.h>
#include <initguid.h>
#include <wdmguid.h>
#include <ntstrsafe.h>
#include <spbcx.h>
#include <reshub.h>
#include <intrin.h>
#include "../include/rasputwin_hw.h"

#define RP1_SPI_SYS_CLK_HZ              200000000UL
#define RP1_SPI_MIN_WINDOW_BYTES        0x100UL

/* DesignWare APB SSI Register Offsets */
#define DW_SPI_CTRLR0                   0x00UL
#define DW_SPI_CTRLR1                   0x04UL
#define DW_SPI_SSIENR                   0x08UL
#define DW_SPI_SER                      0x10UL
#define DW_SPI_BAUDR                    0x14UL
#define DW_SPI_TXFLTR                   0x18UL
#define DW_SPI_SR                       0x28UL
#define DW_SPI_IMR                      0x2CUL
#define DW_SPI_ICR                      0x48UL
#define DW_SPI_VERSION                  0x5CUL
#define DW_SPI_DR                       0x60UL

/* DW_SPI_CTRLR0 fields */
#define DW_SPI_TMOD_TR                  0x00000000UL
#define DW_SPI_SCPH_SHIFT               6UL
#define DW_SPI_SCPOL_SHIFT              7UL
#define DW_SPI_TMOD_SHIFT               8UL

/* DW_SPI_SR bits */
#define DW_SPI_SR_BUSY                  (1UL << 0)
#define DW_SPI_SR_TF_NOT_FULL           (1UL << 1)
#define DW_SPI_SR_TF_EMPT               (1UL << 2)
#define DW_SPI_SR_RF_NOT_EMPT           (1UL << 3)

#define DW_SPI_POLL_TIMEOUT_US          250000UL
#define DW_SPI_SPIN_THRESHOLD_US        100UL

typedef struct _RP1_SPI_CONTEXT {
    WDFDEVICE                 Device;
    PHYSICAL_ADDRESS          MmioPhys;
    PVOID                     MmioVirt;
    SIZE_T                    MmioLength;
    ULONG                     ControllerIndex;
    BOOLEAN                   IsSlaveOnly;
    ULONG                     DfsOffset;
    ULONG                     FifoDepth;
    WDFWAITLOCK               BusLock;
    WDFDEVICE                 ControlDevice;
    WDFQUEUE                  ControlQueue;
    KSPIN_LOCK                PinMuxLock;
    WDFIOTARGET               GpioTarget;
    RP1_GPIO_PINMUX_INTERFACE GpioMuxIf;
    BOOLEAN                   HasGpioMuxIf;
    PVOID                     GpioNotifyEntry;
} RP1_SPI_CONTEXT, *PRP1_SPI_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(RP1_SPI_CONTEXT, Rp1SpiGetContext);

typedef struct _RP1_SPI_CTL_CONTEXT {
    KSPIN_LOCK       Lock;
    PRP1_SPI_CONTEXT SpiCtx;
    ULONG            RawBusClaimCount;
    ULONG            RawCsClaimCount[4];
} RP1_SPI_CTL_CONTEXT, *PRP1_SPI_CTL_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(RP1_SPI_CTL_CONTEXT, Rp1SpiGetCtlContext);

typedef struct _RP1_SPI_FILE_CONTEXT {
    BOOLEAN BusPinsClaimed;
    UCHAR   CsClaimedMask;
} RP1_SPI_FILE_CONTEXT, *PRP1_SPI_FILE_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(RP1_SPI_FILE_CONTEXT, Rp1SpiGetFileContext);

typedef struct _RP1_SPI_TARGET_CONTEXT {
    ULONG   BusSpeedHz;
    UCHAR   DataBitLength;
    UCHAR   Phase;
    UCHAR   Polarity;
    USHORT  DeviceSelection;
    BOOLEAN PinsClaimed;
    ULONG   ClaimedPins[4];
} RP1_SPI_TARGET_CONTEXT, *PRP1_SPI_TARGET_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(RP1_SPI_TARGET_CONTEXT, Rp1SpiGetTargetContext);

DRIVER_INITIALIZE DriverEntry;
EVT_WDF_DRIVER_DEVICE_ADD Rp1SpiEvtDeviceAdd;
EVT_WDF_DEVICE_PREPARE_HARDWARE Rp1SpiEvtPrepareHardware;
EVT_WDF_DEVICE_RELEASE_HARDWARE Rp1SpiEvtReleaseHardware;
EVT_WDF_DEVICE_D0_EXIT Rp1SpiEvtD0Exit;
EVT_WDF_IO_IN_CALLER_CONTEXT Rp1SpiEvtIoInCallerContext;

EVT_SPB_TARGET_CONNECT Rp1SpiEvtTargetConnect;
EVT_SPB_TARGET_DISCONNECT Rp1SpiEvtTargetDisconnect;
EVT_SPB_CONTROLLER_READ Rp1SpiEvtIoRead;
EVT_SPB_CONTROLLER_WRITE Rp1SpiEvtIoWrite;
EVT_SPB_CONTROLLER_SEQUENCE Rp1SpiEvtIoSequence;
EVT_SPB_CONTROLLER_OTHER Rp1SpiEvtIoOther;

static __forceinline ULONG
SpiRead32(_In_ PRP1_SPI_CONTEXT Ctx, _In_ ULONG Offset)
{
    return READ_REGISTER_ULONG((volatile ULONG *)((PUCHAR)Ctx->MmioVirt + Offset));
}

static __forceinline VOID
SpiWrite32(_In_ PRP1_SPI_CONTEXT Ctx, _In_ ULONG Offset, _In_ ULONG Value)
{
    WRITE_REGISTER_ULONG((volatile ULONG *)((PUCHAR)Ctx->MmioVirt + Offset), Value);
}

_Success_(return != FALSE)
static BOOLEAN
Rp1SpiIdentifyPort(_In_ PHYSICAL_ADDRESS PhysAddr, _Out_ PULONG OutIndex, _Out_ PBOOLEAN OutSlaveOnly)
{
    ULONG barOff = (ULONG)(PhysAddr.QuadPart & 0x003FFFFFULL);
    *OutSlaveOnly = FALSE;

    switch (barOff) {
    case 0x4c000UL: *OutIndex = 8UL; return TRUE;
    case 0x50000UL: *OutIndex = 0UL; return TRUE;
    case 0x54000UL: *OutIndex = 1UL; return TRUE;
    case 0x58000UL: *OutIndex = 2UL; return TRUE;
    case 0x5c000UL: *OutIndex = 3UL; return TRUE;
    case 0x60000UL: *OutIndex = 4UL; *OutSlaveOnly = TRUE; return TRUE;
    case 0x64000UL: *OutIndex = 5UL; return TRUE;
    case 0x68000UL: *OutIndex = 6UL; return TRUE;
    case 0x6c000UL: *OutIndex = 7UL; *OutSlaveOnly = TRUE; return TRUE;
    default:        *OutIndex = 0xFFFFFFFFUL; return FALSE;
    }
}

static NTSTATUS
Rp1SpiGetPinSet(
    _In_ ULONG ControllerIndex,
    _In_ ULONG ChipSelect,
    _Out_writes_(4) RP1_PINMUX_PIN_DESC *OutPins
)
{
    ULONG funcSel;
    ULONG miso, mosi, sclk, cs;

    RtlZeroMemory(OutPins, sizeof(RP1_PINMUX_PIN_DESC) * 4UL);

    switch (ControllerIndex) {
    case 0UL:
        funcSel = RP1_GPIO_FSEL_ALT0;
        miso = 9UL; mosi = 10UL; sclk = 11UL;
        if (ChipSelect == 0UL) { cs = 8UL; }
        else if (ChipSelect == 1UL) { cs = 7UL; }
        else if (ChipSelect == 2UL) { cs = 3UL; }
        else if (ChipSelect == 3UL) { cs = 2UL; }
        else { return STATUS_NOT_SUPPORTED; }
        break;

    case 1UL:
        funcSel = RP1_GPIO_FSEL_ALT0;
        miso = 19UL; mosi = 20UL; sclk = 21UL;
        if (ChipSelect == 0UL) { cs = 18UL; }
        else if (ChipSelect == 1UL) { cs = 17UL; }
        else if (ChipSelect == 2UL) { cs = 16UL; }
        else { return STATUS_NOT_SUPPORTED; }
        break;

    case 2UL:
        funcSel = RP1_GPIO_FSEL_ALT8;
        miso = 1UL; mosi = 2UL; sclk = 3UL;
        if (ChipSelect == 0UL) { cs = 0UL; }
        else if (ChipSelect == 1UL) { cs = 24UL; }
        else { return STATUS_NOT_SUPPORTED; }
        break;

    case 3UL:
        funcSel = RP1_GPIO_FSEL_ALT8;
        miso = 5UL; mosi = 6UL; sclk = 7UL;
        if (ChipSelect == 0UL) { cs = 4UL; }
        else if (ChipSelect == 1UL) { cs = 25UL; }
        else { return STATUS_NOT_SUPPORTED; }
        break;

    case 5UL:
        funcSel = RP1_GPIO_FSEL_ALT8;
        miso = 13UL; mosi = 14UL; sclk = 15UL;
        if (ChipSelect == 0UL) { cs = 12UL; }
        else if (ChipSelect == 1UL) { cs = 26UL; }
        else { return STATUS_NOT_SUPPORTED; }
        break;

    case 6UL:
    case 8UL:
        /* SPI6 & SPI8 map exclusively to internal motherboard Bank 1/2 pins (GPIO 28..53) */
        return STATUS_ACCESS_DENIED;

    default:
        return STATUS_NOT_SUPPORTED;
    }

    OutPins[0].Pin = cs;   OutPins[0].FuncSel = funcSel; OutPins[0].Pull = RP1_GPIO_PULL_UP;
    OutPins[1].Pin = miso; OutPins[1].FuncSel = funcSel; OutPins[1].Pull = RP1_GPIO_PULL_NONE;
    OutPins[2].Pin = mosi; OutPins[2].FuncSel = funcSel; OutPins[2].Pull = RP1_GPIO_PULL_NONE;
    OutPins[3].Pin = sclk; OutPins[3].FuncSel = funcSel; OutPins[3].Pull = RP1_GPIO_PULL_NONE;
    return STATUS_SUCCESS;
}

static DRIVER_NOTIFICATION_CALLBACK_ROUTINE Rp1SpiGpioNotification;
static EVT_WDF_IO_TARGET_QUERY_REMOVE Rp1SpiEvtGpioTargetQueryRemove;
static EVT_WDF_IO_TARGET_REMOVE_CANCELED Rp1SpiEvtGpioTargetRemoveCanceled;
static EVT_WDF_IO_TARGET_REMOVE_COMPLETE Rp1SpiEvtGpioTargetRemoveComplete;

static VOID
Rp1SpiDropGpioMuxIf(_In_ PRP1_SPI_CONTEXT Ctx)
{
    RP1_GPIO_PINMUX_INTERFACE oldIf;
    BOOLEAN hadIf = FALSE;
    KIRQL oldIrql;

    RtlZeroMemory(&oldIf, sizeof(oldIf));
    KeAcquireSpinLock(&Ctx->PinMuxLock, &oldIrql);
    if (Ctx->HasGpioMuxIf) {
        oldIf = Ctx->GpioMuxIf;
        RtlZeroMemory(&Ctx->GpioMuxIf, sizeof(Ctx->GpioMuxIf));
        Ctx->HasGpioMuxIf = FALSE;
        hadIf = TRUE;
    }
    KeReleaseSpinLock(&Ctx->PinMuxLock, oldIrql);

    if (hadIf && oldIf.InterfaceHeader.InterfaceDereference != NULL) {
        oldIf.InterfaceHeader.InterfaceDereference(oldIf.InterfaceHeader.Context);
    }
}

_Use_decl_annotations_
static NTSTATUS
Rp1SpiEvtGpioTargetQueryRemove(WDFIOTARGET IoTarget)
{
    PRP1_SPI_CONTEXT ctx = Rp1SpiGetContext(WdfIoTargetGetDevice(IoTarget));
    Rp1SpiDropGpioMuxIf(ctx);
    WdfIoTargetCloseForQueryRemove(IoTarget);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static VOID
Rp1SpiEvtGpioTargetRemoveCanceled(WDFIOTARGET IoTarget)
{
    PRP1_SPI_CONTEXT ctx = Rp1SpiGetContext(WdfIoTargetGetDevice(IoTarget));
    WDF_IO_TARGET_OPEN_PARAMS openParams;
    RP1_GPIO_PINMUX_INTERFACE muxIf;
    KIRQL oldIrql;

    WDF_IO_TARGET_OPEN_PARAMS_INIT_REOPEN(&openParams);
    if (NT_SUCCESS(WdfIoTargetOpen(IoTarget, &openParams))) {
        RtlZeroMemory(&muxIf, sizeof(muxIf));
        if (NT_SUCCESS(WdfIoTargetQueryForInterface(
                IoTarget, &GUID_RP1_GPIO_PINMUX_INTERFACE,
                (PINTERFACE)&muxIf, sizeof(muxIf), 1, NULL)) &&
            muxIf.ClaimPins != NULL && muxIf.ReleasePins != NULL) {
            KeAcquireSpinLock(&ctx->PinMuxLock, &oldIrql);
            ctx->GpioMuxIf = muxIf;
            ctx->HasGpioMuxIf = TRUE;
            KeReleaseSpinLock(&ctx->PinMuxLock, oldIrql);
        } else {
            WdfIoTargetClose(IoTarget);
        }
    }
}

_Use_decl_annotations_
static VOID
Rp1SpiEvtGpioTargetRemoveComplete(WDFIOTARGET IoTarget)
{
    PRP1_SPI_CONTEXT ctx = Rp1SpiGetContext(WdfIoTargetGetDevice(IoTarget));
    Rp1SpiDropGpioMuxIf(ctx);
    WdfIoTargetClose(IoTarget);
}

_Use_decl_annotations_
static NTSTATUS
Rp1SpiGpioNotification(
    PVOID NotificationStructure,
    PVOID Context
)
{
    PDEVICE_INTERFACE_CHANGE_NOTIFICATION notif = (PDEVICE_INTERFACE_CHANGE_NOTIFICATION)NotificationStructure;
    PRP1_SPI_CONTEXT ctx = (PRP1_SPI_CONTEXT)Context;
    WDF_IO_TARGET_OPEN_PARAMS openParams;
    RP1_GPIO_PINMUX_INTERFACE muxIf;
    KIRQL oldIrql;
    NTSTATUS status;

    if (notif == NULL || ctx == NULL || ctx->Device == NULL) {
        return STATUS_SUCCESS;
    }
    if (IsEqualGUID(&notif->Event, &GUID_DEVICE_INTERFACE_REMOVAL)) {
        Rp1SpiDropGpioMuxIf(ctx);
        if (ctx->GpioTarget != NULL) {
            WdfIoTargetClose(ctx->GpioTarget);
        }
        return STATUS_SUCCESS;
    }
    if (!IsEqualGUID(&notif->Event, &GUID_DEVICE_INTERFACE_ARRIVAL)) {
        return STATUS_SUCCESS;
    }

    if (!ctx->HasGpioMuxIf) {
        if (ctx->GpioTarget == NULL) {
            status = WdfIoTargetCreate(ctx->Device, WDF_NO_OBJECT_ATTRIBUTES, &ctx->GpioTarget);
            if (!NT_SUCCESS(status)) {
                ctx->GpioTarget = NULL;
                return STATUS_SUCCESS;
            }
        }
        WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(&openParams, notif->SymbolicLinkName, FILE_READ_ACCESS | FILE_WRITE_ACCESS);
        openParams.ShareAccess = FILE_SHARE_READ | FILE_SHARE_WRITE;
        openParams.EvtIoTargetQueryRemove = Rp1SpiEvtGpioTargetQueryRemove;
        openParams.EvtIoTargetRemoveCanceled = Rp1SpiEvtGpioTargetRemoveCanceled;
        openParams.EvtIoTargetRemoveComplete = Rp1SpiEvtGpioTargetRemoveComplete;
        if (!NT_SUCCESS(WdfIoTargetOpen(ctx->GpioTarget, &openParams))) {
            return STATUS_SUCCESS;
        }
        RtlZeroMemory(&muxIf, sizeof(muxIf));
        status = WdfIoTargetQueryForInterface(
            ctx->GpioTarget, &GUID_RP1_GPIO_PINMUX_INTERFACE,
            (PINTERFACE)&muxIf, sizeof(muxIf), 1, NULL);
        if (!NT_SUCCESS(status) || muxIf.ClaimPins == NULL || muxIf.ReleasePins == NULL) {
            WdfIoTargetClose(ctx->GpioTarget);
            return STATUS_SUCCESS;
        }
        KeAcquireSpinLock(&ctx->PinMuxLock, &oldIrql);
        ctx->GpioMuxIf = muxIf;
        ctx->HasGpioMuxIf = TRUE;
        KeReleaseSpinLock(&ctx->PinMuxLock, oldIrql);
    }
    return STATUS_SUCCESS;
}

_IRQL_requires_max_(DISPATCH_LEVEL)
static NTSTATUS
Rp1SpiClaimPins(
    _In_ PRP1_SPI_CONTEXT Ctx,
    _In_ ULONG OwnerTag,
    _In_reads_(PinCount) const RP1_PINMUX_PIN_DESC *Pins,
    _In_ ULONG PinCount
)
{
    RP1_GPIO_PINMUX_INTERFACE muxIf;
    BOOLEAN hasIf;
    KIRQL oldIrql;

    KeAcquireSpinLock(&Ctx->PinMuxLock, &oldIrql);
    hasIf = Ctx->HasGpioMuxIf;
    muxIf = Ctx->GpioMuxIf;
    KeReleaseSpinLock(&Ctx->PinMuxLock, oldIrql);

    if (!hasIf || muxIf.ClaimPins == NULL) {
        return STATUS_DEVICE_NOT_READY;
    }
    return muxIf.ClaimPins(muxIf.InterfaceHeader.Context, OwnerTag, Pins, PinCount);
}

_IRQL_requires_max_(DISPATCH_LEVEL)
static VOID
Rp1SpiReleasePins(
    _In_ PRP1_SPI_CONTEXT Ctx,
    _In_ ULONG OwnerTag,
    _In_reads_(PinCount) const ULONG *PinNumbers,
    _In_ ULONG PinCount
)
{
    RP1_GPIO_PINMUX_INTERFACE muxIf;
    BOOLEAN hasIf;
    KIRQL oldIrql;

    KeAcquireSpinLock(&Ctx->PinMuxLock, &oldIrql);
    hasIf = Ctx->HasGpioMuxIf;
    muxIf = Ctx->GpioMuxIf;
    KeReleaseSpinLock(&Ctx->PinMuxLock, oldIrql);

    if (hasIf && muxIf.ReleasePins != NULL) {
        muxIf.ReleasePins(muxIf.InterfaceHeader.Context, OwnerTag, PinNumbers, PinCount);
    }
}

typedef struct _RP1_SPI_MDL_CURSOR {
    PMDL   Mdl;
    PUCHAR Ptr;
    ULONG  SegLen;
    ULONG  SegOff;
    SIZE_T Remaining;
} RP1_SPI_MDL_CURSOR;

static NTSTATUS
Rp1SpiCursorInit(_Out_ RP1_SPI_MDL_CURSOR *Cur, _In_opt_ PMDL Mdl, _In_ SIZE_T Length)
{
    RtlZeroMemory(Cur, sizeof(*Cur));
    Cur->Mdl       = Mdl;
    Cur->Remaining = Length;
    if (Length > 0 && Mdl == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS
Rp1SpiCursorAdvance(_Inout_ RP1_SPI_MDL_CURSOR *Cur)
{
    while (Cur->Mdl != NULL && Cur->SegOff >= Cur->SegLen) {
        Cur->SegLen = MmGetMdlByteCount(Cur->Mdl);
        Cur->SegOff = 0;
        if (Cur->SegLen == 0) {
            Cur->Mdl = Cur->Mdl->Next;
            Cur->Ptr = NULL;
            continue;
        }
        Cur->Ptr = (PUCHAR)MmGetSystemAddressForMdlSafe(Cur->Mdl, NormalPagePriority | MdlMappingNoExecute);
        if (Cur->Ptr == NULL) {
            return STATUS_INSUFFICIENT_RESOURCES;
        }
        return STATUS_SUCCESS;
    }
    return (Cur->SegOff < Cur->SegLen) ? STATUS_SUCCESS : STATUS_BUFFER_TOO_SMALL;
}

static NTSTATUS
Rp1SpiCursorReadFrame(_Inout_ RP1_SPI_MDL_CURSOR *Cur, _In_ ULONG BytesPerFrame, _Out_ PULONG FrameOut)
{
    ULONG val = 0;
    *FrameOut = 0xFFFFFFFFUL;
    for (ULONG b = 0; b < BytesPerFrame; b++) {
        if (Cur->Remaining == 0) {
            break;
        }
        NTSTATUS st = Rp1SpiCursorAdvance(Cur);
        if (!NT_SUCCESS(st)) {
            return st;
        }
        if (Cur->Ptr == NULL || Cur->SegOff >= Cur->SegLen) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        val |= ((ULONG)Cur->Ptr[Cur->SegOff++] << (b * 8UL));
        Cur->Remaining--;
        if (Cur->SegOff >= Cur->SegLen) {
            Cur->Mdl = Cur->Mdl->Next;
            Cur->Ptr = NULL;
            Cur->SegLen = 0;
            Cur->SegOff = 0;
        }
    }
    *FrameOut = val;
    return STATUS_SUCCESS;
}

static NTSTATUS
Rp1SpiCursorWriteFrame(_Inout_ RP1_SPI_MDL_CURSOR *Cur, _In_ ULONG BytesPerFrame, _In_ ULONG FrameVal)
{
    for (ULONG b = 0; b < BytesPerFrame; b++) {
        if (Cur->Remaining == 0) {
            return STATUS_SUCCESS;
        }
        NTSTATUS st = Rp1SpiCursorAdvance(Cur);
        if (!NT_SUCCESS(st)) {
            return st;
        }
        if (Cur->Ptr == NULL || Cur->SegOff >= Cur->SegLen) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        Cur->Ptr[Cur->SegOff++] = (UCHAR)((FrameVal >> (b * 8UL)) & 0xFFUL);
        Cur->Remaining--;
        if (Cur->SegOff >= Cur->SegLen) {
            Cur->Mdl = Cur->Mdl->Next;
            Cur->Ptr = NULL;
            Cur->SegLen = 0;
            Cur->SegOff = 0;
        }
    }
    return STATUS_SUCCESS;
}

static VOID
Rp1SpiPollWaitStep(_Inout_ PULONG StalledUs)
{
    if (*StalledUs < DW_SPI_SPIN_THRESHOLD_US) {
        KeStallExecutionProcessor(1);
        (*StalledUs)++;
    } else {
        LARGE_INTEGER delay;
        delay.QuadPart = -1000LL; /* 100 us */
        KeDelayExecutionThread(KernelMode, FALSE, &delay);
        *StalledUs += 100UL;
    }
}

static NTSTATUS
Rp1SpiTransferSegment(
    _In_ PRP1_SPI_CONTEXT Ctx,
    _In_ PRP1_SPI_TARGET_CONTEXT Target,
    _In_ ULONG CsMask,
    _Inout_ PBOOLEAN CsArmed,
    _In_ WDFREQUEST Request,
    _In_opt_ PMDL TxMdl,
    _In_ SIZE_T TxBytes,
    _In_opt_ PMDL RxMdl,
    _In_ SIZE_T RxBytes,
    _Out_ PSIZE_T BytesTransferred
)
{
    ULONG bytesPerFrame = (Target->DataBitLength == 32) ? 4UL : (Target->DataBitLength == 16) ? 2UL : 1UL;
    SIZE_T maxBytes = max(TxBytes, RxBytes);
    SIZE_T totalFrames = (maxBytes + bytesPerFrame - 1UL) / bytesPerFrame;
    SIZE_T txFramesSent = 0;
    SIZE_T rxFramesRecv = 0;
    RP1_SPI_MDL_CURSOR txCur;
    RP1_SPI_MDL_CURSOR rxCur;
    NTSTATUS status;
    ULONG maxInFlight = (Ctx->FifoDepth > 2UL) ? (Ctx->FifoDepth - 2UL) : 1UL;
    ULONG stalledUs = 0;

    *BytesTransferred = 0;
    if (totalFrames == 0) {
        return STATUS_SUCCESS;
    }

    status = Rp1SpiCursorInit(&txCur, TxMdl, TxBytes);
    if (!NT_SUCCESS(status)) {
        return status;
    }
    status = Rp1SpiCursorInit(&rxCur, RxMdl, RxBytes);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    while (rxFramesRecv < totalFrames) {
        BOOLEAN madeProgress = FALSE;

        while (txFramesSent < totalFrames &&
               (txFramesSent - rxFramesRecv) < maxInFlight &&
               (SpiRead32(Ctx, DW_SPI_SR) & DW_SPI_SR_TF_NOT_FULL) != 0UL) {
            ULONG frame = 0xFFFFFFFFUL;
            if (txCur.Remaining > 0) {
                status = Rp1SpiCursorReadFrame(&txCur, bytesPerFrame, &frame);
                if (!NT_SUCCESS(status)) {
                    return status;
                }
            }
            SpiWrite32(Ctx, DW_SPI_DR, frame);
            txFramesSent++;
            madeProgress = TRUE;
        }

        if (!(*CsArmed) && txFramesSent > 0) {
            __dsb(_ARM64_BARRIER_SY);
            SpiWrite32(Ctx, DW_SPI_SER, CsMask);
            __dsb(_ARM64_BARRIER_SY);
            *CsArmed = TRUE;
        }

        while (rxFramesRecv < txFramesSent &&
               (SpiRead32(Ctx, DW_SPI_SR) & DW_SPI_SR_RF_NOT_EMPT) != 0UL) {
            ULONG frame = SpiRead32(Ctx, DW_SPI_DR);
            if (rxCur.Remaining > 0) {
                SIZE_T before = rxCur.Remaining;
                status = Rp1SpiCursorWriteFrame(&rxCur, bytesPerFrame, frame);
                if (!NT_SUCCESS(status)) {
                    return status;
                }
                *BytesTransferred += (before - rxCur.Remaining);
            } else {
                *BytesTransferred += bytesPerFrame;
            }
            rxFramesRecv++;
            madeProgress = TRUE;
        }

        if (!madeProgress) {
            if (WdfRequestIsCanceled(Request)) {
                return STATUS_CANCELLED;
            }
            if (stalledUs >= DW_SPI_POLL_TIMEOUT_US) {
                return STATUS_IO_TIMEOUT;
            }
            Rp1SpiPollWaitStep(&stalledUs);
        } else {
            stalledUs = 0;
        }
    }

    if (TxBytes > RxBytes) {
        *BytesTransferred = TxBytes;
    } else if (RxBytes > 0) {
        *BytesTransferred = RxBytes;
    }
    return STATUS_SUCCESS;
}

/*
 * Streams consecutive half-duplex SpbIoSequence segments through a single
 * continuous TX/RX FIFO pipeline so DesignWare dw_apb_ssi never sees an
 * empty TX FIFO (and therefore never prematurely deasserts CS_n) between
 * adjacent Write and Read segments in a Sequence!
 */
static NTSTATUS
Rp1SpiTransferSequence(
    _In_ PRP1_SPI_CONTEXT Ctx,
    _In_ PRP1_SPI_TARGET_CONTEXT Target,
    _In_ ULONG CsMask,
    _Inout_ PBOOLEAN CsArmed,
    _In_ SPBREQUEST Request,
    _In_ ULONG TransferCount,
    _Out_ PSIZE_T TotalBytesOut
)
{
    ULONG bytesPerFrame = (Target->DataBitLength == 32) ? 4UL : (Target->DataBitLength == 16) ? 2UL : 1UL;
    ULONG maxInFlight = (Ctx->FifoDepth > 2UL) ? (Ctx->FifoDepth - 2UL) : 1UL;
    ULONG txSeg = 0, rxSeg = 0;
    BOOLEAN txSegLoaded = FALSE, rxSegLoaded = FALSE;
    RP1_SPI_MDL_CURSOR txCur = { 0 }, rxCur = { 0 };
    SIZE_T txSegFramesLeft = 0, rxSegFramesLeft = 0;
    SIZE_T txSegByteLen = 0, rxSegByteLen = 0;
    ULONG txSegDelayUs = 0;
    BOOLEAN rxSegIsRead = FALSE;
    SIZE_T inFlight = 0;
    ULONG stalledUs = 0;
    NTSTATUS status;

    *TotalBytesOut = 0;

    while (rxSeg < TransferCount) {
        BOOLEAN madeProgress = FALSE;

        /* Feed TX FIFO across consecutive segments (pausing only when a segment requests DelayInUs > 0) */
        while (txSeg < TransferCount &&
               inFlight < maxInFlight &&
               (SpiRead32(Ctx, DW_SPI_SR) & DW_SPI_SR_TF_NOT_FULL) != 0UL) {
            if (!txSegLoaded) {
                SPB_TRANSFER_DESCRIPTOR desc;
                PMDL mdl = NULL;
                SPB_TRANSFER_DESCRIPTOR_INIT(&desc);
                SpbRequestGetTransferParameters(Request, txSeg, &desc, &mdl);

                txSegDelayUs = desc.DelayInUs;
                if (txSegDelayUs > 0UL && inFlight > 0) {
                    /* Drain in-flight frames of preceding segments before applying inter-segment delay */
                    break;
                }
                if (txSegDelayUs > 0UL) {
                    KeStallExecutionProcessor(min(txSegDelayUs, 50000UL));
                }
                txSegByteLen = desc.TransferLength;
                txSegFramesLeft = (txSegByteLen + bytesPerFrame - 1UL) / bytesPerFrame;
                if (txSegFramesLeft == 0) {
                    txSeg++;
                    madeProgress = TRUE;
                    continue;
                }
                if (desc.Direction == SpbTransferDirectionToDevice) {
                    status = Rp1SpiCursorInit(&txCur, mdl, txSegByteLen);
                } else {
                    status = Rp1SpiCursorInit(&txCur, NULL, 0);
                }
                if (!NT_SUCCESS(status)) {
                    return status;
                }
                txSegLoaded = TRUE;
            }

            {
                ULONG frame = 0xFFFFFFFFUL;
                if (txCur.Remaining > 0) {
                    status = Rp1SpiCursorReadFrame(&txCur, bytesPerFrame, &frame);
                    if (!NT_SUCCESS(status)) {
                        return status;
                    }
                }
                SpiWrite32(Ctx, DW_SPI_DR, frame);
                inFlight++;
                txSegFramesLeft--;
                madeProgress = TRUE;
                if (txSegFramesLeft == 0) {
                    txSeg++;
                    txSegLoaded = FALSE;
                }
            }
        }

        if (!(*CsArmed) && inFlight > 0) {
            __dsb(_ARM64_BARRIER_SY);
            SpiWrite32(Ctx, DW_SPI_SER, CsMask);
            __dsb(_ARM64_BARRIER_SY);
            *CsArmed = TRUE;
        }

        /* Advance RX segment cursor over any zero-length segments */
        while (rxSeg < txSeg && !rxSegLoaded) {
            SPB_TRANSFER_DESCRIPTOR desc;
            PMDL mdl = NULL;
            SPB_TRANSFER_DESCRIPTOR_INIT(&desc);
            SpbRequestGetTransferParameters(Request, rxSeg, &desc, &mdl);

            rxSegByteLen = desc.TransferLength;
            rxSegFramesLeft = (rxSegByteLen + bytesPerFrame - 1UL) / bytesPerFrame;
            if (rxSegFramesLeft == 0) {
                rxSeg++;
                madeProgress = TRUE;
                continue;
            }
            rxSegIsRead = (desc.Direction == SpbTransferDirectionFromDevice);
            status = Rp1SpiCursorInit(&rxCur, rxSegIsRead ? mdl : NULL, rxSegIsRead ? rxSegByteLen : 0);
            if (!NT_SUCCESS(status)) {
                return status;
            }
            rxSegLoaded = TRUE;
        }

        while (inFlight > 0 &&
               rxSegLoaded &&
               (SpiRead32(Ctx, DW_SPI_SR) & DW_SPI_SR_RF_NOT_EMPT) != 0UL) {
            ULONG frame = SpiRead32(Ctx, DW_SPI_DR);
            if (rxSegIsRead && rxCur.Remaining > 0) {
                status = Rp1SpiCursorWriteFrame(&rxCur, bytesPerFrame, frame);
                if (!NT_SUCCESS(status)) {
                    return status;
                }
            }
            inFlight--;
            rxSegFramesLeft--;
            madeProgress = TRUE;
            if (rxSegFramesLeft == 0) {
                *TotalBytesOut += rxSegByteLen;
                rxSeg++;
                rxSegLoaded = FALSE;
            }
        }

        if (rxSeg >= TransferCount) {
            break;
        }
        if (txSeg >= TransferCount && inFlight == 0 && !rxSegLoaded) {
            break;
        }

        if (!madeProgress) {
            if (WdfRequestIsCanceled((WDFREQUEST)Request)) {
                return STATUS_CANCELLED;
            }
            if (stalledUs >= DW_SPI_POLL_TIMEOUT_US) {
                return STATUS_IO_TIMEOUT;
            }
            Rp1SpiPollWaitStep(&stalledUs);
        } else {
            stalledUs = 0;
        }
    }

    return STATUS_SUCCESS;
}

static NTSTATUS
Rp1SpiRunRequest(
    _In_ PRP1_SPI_CONTEXT Ctx,
    _In_ PRP1_SPI_TARGET_CONTEXT Target,
    _In_ SPBREQUEST Request,
    _In_ ULONG TransferCount,
    _In_ BOOLEAN FullDuplex,
    _Out_ PSIZE_T TotalBytesOut
)
{
    NTSTATUS status = STATUS_SUCCESS;
    ULONG ctrlr0;
    ULONG div;
    ULONG csMask;
    BOOLEAN csArmed = FALSE;

    *TotalBytesOut = 0;
    if (Ctx->IsSlaveOnly) {
        return STATUS_NOT_SUPPORTED;
    }

    div = (Target->BusSpeedHz > 0UL) ? ((RP1_SPI_SYS_CLK_HZ / Target->BusSpeedHz + 1UL) & ~1UL) : 20UL;
    if (div < 2UL) {
        div = 2UL;
    } else if (div > 0xFFFEUL) {
        div = 0xFFFEUL;
    }

    ctrlr0 = (((ULONG)Target->DataBitLength - 1UL) << Ctx->DfsOffset) |
             (((ULONG)Target->Phase & 1UL) << DW_SPI_SCPH_SHIFT) |
             (((ULONG)Target->Polarity & 1UL) << DW_SPI_SCPOL_SHIFT) |
             (DW_SPI_TMOD_TR << DW_SPI_TMOD_SHIFT);
    csMask = 1UL << min(Target->DeviceSelection, 3U);

    (VOID)WdfWaitLockAcquire(Ctx->BusLock, NULL);

    SpiWrite32(Ctx, DW_SPI_SSIENR, 0UL);
    SpiWrite32(Ctx, DW_SPI_SER, 0UL);
    SpiWrite32(Ctx, DW_SPI_CTRLR0, ctrlr0);
    SpiWrite32(Ctx, DW_SPI_CTRLR1, 0UL);
    SpiWrite32(Ctx, DW_SPI_BAUDR, div);
    SpiWrite32(Ctx, DW_SPI_IMR, 0UL);
    (VOID)SpiRead32(Ctx, DW_SPI_ICR);
    SpiWrite32(Ctx, DW_SPI_SSIENR, 1UL);
    __dsb(_ARM64_BARRIER_SY);

    if (FullDuplex) {
        SPB_TRANSFER_DESCRIPTOR d0, d1;
        PMDL m0 = NULL, m1 = NULL;
        SIZE_T xferBytes = 0;

        if (TransferCount != 2UL) {
            status = STATUS_INVALID_PARAMETER;
        } else {
            SPB_TRANSFER_DESCRIPTOR_INIT(&d0);
            SPB_TRANSFER_DESCRIPTOR_INIT(&d1);
            SpbRequestGetTransferParameters(Request, 0UL, &d0, &m0);
            SpbRequestGetTransferParameters(Request, 1UL, &d1, &m1);
            if (d0.Direction != SpbTransferDirectionToDevice ||
                d1.Direction != SpbTransferDirectionFromDevice) {
                status = STATUS_INVALID_PARAMETER;
            } else {
                status = Rp1SpiTransferSegment(Ctx, Target, csMask, &csArmed, (WDFREQUEST)Request,
                                               m0, d0.TransferLength,
                                               m1, d1.TransferLength,
                                               &xferBytes);
                /*
                 * Per Microsoft SpbCx / Windows.Devices.Spi IOCTL_SPB_FULL_DUPLEX contract,
                 * Information must equal the sum of write and read transfer lengths.
                 */
                *TotalBytesOut = NT_SUCCESS(status) ? (d0.TransferLength + d1.TransferLength) : 0;
            }
        }
    } else {
        status = Rp1SpiTransferSequence(Ctx, Target, csMask, &csArmed, Request, TransferCount, TotalBytesOut);
    }

    for (ULONG us = 0; us < 10000UL; us++) {
        ULONG sr = SpiRead32(Ctx, DW_SPI_SR);
        if ((sr & DW_SPI_SR_TF_EMPT) != 0UL && (sr & DW_SPI_SR_BUSY) == 0UL) {
            break;
        }
        KeStallExecutionProcessor(1);
    }

    SpiWrite32(Ctx, DW_SPI_SER, 0UL);
    SpiWrite32(Ctx, DW_SPI_SSIENR, 0UL);
    __dsb(_ARM64_BARRIER_SY);

    WdfWaitLockRelease(Ctx->BusLock);
    return status;
}

_Use_decl_annotations_
NTSTATUS
Rp1SpiEvtTargetConnect(
    WDFDEVICE Controller,
    SPBTARGET Target
)
{
    PRP1_SPI_CONTEXT ctx = Rp1SpiGetContext(Controller);
    PRP1_SPI_TARGET_CONTEXT tgt = Rp1SpiGetTargetContext(Target);
    SPB_CONNECTION_PARAMETERS connParams;
    PRH_QUERY_CONNECTION_PROPERTIES_OUTPUT_BUFFER rhOut;
    PNP_SERIAL_BUS_DESCRIPTOR busDesc;
    const UCHAR *raw;
    ULONG speed = 0;
    UCHAR bitLen = 8;
    UCHAR phase = 0;
    UCHAR pol = 0;
    USHORT devSel = 0;
    SIZE_T baseOff;

    if (ctx->IsSlaveOnly) {
        return STATUS_NOT_SUPPORTED;
    }
    if (tgt == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    SPB_CONNECTION_PARAMETERS_INIT(&connParams);
    SpbTargetGetConnectionParameters(Target, &connParams);
    if (connParams.ConnectionParameters == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    rhOut = (PRH_QUERY_CONNECTION_PROPERTIES_OUTPUT_BUFFER)connParams.ConnectionParameters;
    if (rhOut->PropertiesLength < (sizeof(PNP_SERIAL_BUS_DESCRIPTOR) + 9UL)) {
        return STATUS_INVALID_PARAMETER;
    }

    raw = (const UCHAR *)rhOut->ConnectionProperties;
    RtlCopyMemory(&busDesc, raw, sizeof(busDesc));
    if (busDesc.SerialBusType != SERIAL_BUS_SPI_DESCRIPTOR_TYPE || busDesc.TypeDataLength < 9) {
        return STATUS_INVALID_PARAMETER;
    }

    baseOff = sizeof(PNP_SERIAL_BUS_DESCRIPTOR);
    RtlCopyMemory(&speed, raw + baseOff, sizeof(speed));
    bitLen = raw[baseOff + 4];
    phase  = raw[baseOff + 5];
    pol    = raw[baseOff + 6];
    RtlCopyMemory(&devSel, raw + baseOff + 7, sizeof(devSel));

    if (bitLen != 8 && bitLen != 16 && bitLen != 32) {
        return STATUS_NOT_SUPPORTED;
    }

    tgt->BusSpeedHz      = (speed != 0UL) ? speed : 1000000UL;
    tgt->DataBitLength   = bitLen;
    tgt->Phase           = (phase != 0) ? 1 : 0;
    tgt->Polarity        = (pol != 0) ? 1 : 0;
    tgt->DeviceSelection = devSel;
    tgt->PinsClaimed     = FALSE;

    /* rhproxy.sys ProbeSpbConnectionResource probes DeviceSelection == 0xFFFF during PrepareHardware */
    if (devSel == 0xFFFFU) {
        return STATUS_SUCCESS;
    }

    {
        RP1_PINMUX_PIN_DESC pins[4];
        NTSTATUS status = Rp1SpiGetPinSet(ctx->ControllerIndex, (ULONG)devSel, pins);
        if (!NT_SUCCESS(status)) {
            return status;
        }
        status = Rp1SpiClaimPins(ctx, RP1_PIN_OWNER_MAKE(RP1_PIN_BUS_SPI, ctx->ControllerIndex), pins, 4UL);
        if (!NT_SUCCESS(status)) {
            return status;
        }
        for (ULONG i = 0; i < 4UL; i++) {
            tgt->ClaimedPins[i] = pins[i].Pin;
        }
        tgt->PinsClaimed = TRUE;
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
VOID
Rp1SpiEvtTargetDisconnect(
    WDFDEVICE Controller,
    SPBTARGET Target
)
{
    PRP1_SPI_CONTEXT ctx = Rp1SpiGetContext(Controller);
    PRP1_SPI_TARGET_CONTEXT tgt = Rp1SpiGetTargetContext(Target);

    if (tgt != NULL && tgt->PinsClaimed) {
        Rp1SpiReleasePins(ctx, RP1_PIN_OWNER_MAKE(RP1_PIN_BUS_SPI, ctx->ControllerIndex), tgt->ClaimedPins, 4UL);
        tgt->PinsClaimed = FALSE;
    }
}

_Use_decl_annotations_
VOID
Rp1SpiEvtIoRead(
    WDFDEVICE Controller,
    SPBTARGET Target,
    SPBREQUEST Request,
    size_t Length
)
{
    UNREFERENCED_PARAMETER(Length);
    PRP1_SPI_CONTEXT ctx = Rp1SpiGetContext(Controller);
    PRP1_SPI_TARGET_CONTEXT tgt = Rp1SpiGetTargetContext(Target);
    SIZE_T done = 0;
    NTSTATUS status = Rp1SpiRunRequest(ctx, tgt, Request, 1UL, FALSE, &done);
    WdfRequestSetInformation((WDFREQUEST)Request, done);
    SpbRequestComplete(Request, status);
}

_Use_decl_annotations_
VOID
Rp1SpiEvtIoWrite(
    WDFDEVICE Controller,
    SPBTARGET Target,
    SPBREQUEST Request,
    size_t Length
)
{
    UNREFERENCED_PARAMETER(Length);
    PRP1_SPI_CONTEXT ctx = Rp1SpiGetContext(Controller);
    PRP1_SPI_TARGET_CONTEXT tgt = Rp1SpiGetTargetContext(Target);
    SIZE_T done = 0;
    NTSTATUS status = Rp1SpiRunRequest(ctx, tgt, Request, 1UL, FALSE, &done);
    WdfRequestSetInformation((WDFREQUEST)Request, done);
    SpbRequestComplete(Request, status);
}

_Use_decl_annotations_
VOID
Rp1SpiEvtIoSequence(
    WDFDEVICE Controller,
    SPBTARGET Target,
    SPBREQUEST Request,
    ULONG TransferCount
)
{
    PRP1_SPI_CONTEXT ctx = Rp1SpiGetContext(Controller);
    PRP1_SPI_TARGET_CONTEXT tgt = Rp1SpiGetTargetContext(Target);
    SIZE_T done = 0;
    NTSTATUS status = Rp1SpiRunRequest(ctx, tgt, Request, TransferCount, FALSE, &done);
    WdfRequestSetInformation((WDFREQUEST)Request, done);
    SpbRequestComplete(Request, status);
}

_Use_decl_annotations_
VOID
Rp1SpiEvtIoOther(
    WDFDEVICE Controller,
    SPBTARGET Target,
    SPBREQUEST Request,
    size_t OutputBufferLength,
    size_t InputBufferLength,
    ULONG IoControlCode
)
{
    UNREFERENCED_PARAMETER(OutputBufferLength);
    UNREFERENCED_PARAMETER(InputBufferLength);
    PRP1_SPI_CONTEXT ctx = Rp1SpiGetContext(Controller);
    PRP1_SPI_TARGET_CONTEXT tgt = Rp1SpiGetTargetContext(Target);
    SPB_REQUEST_PARAMETERS params;
    SIZE_T done = 0;
    NTSTATUS status;

    if (IoControlCode != IOCTL_SPB_FULL_DUPLEX) {
        SpbRequestComplete(Request, STATUS_NOT_SUPPORTED);
        return;
    }

    SPB_REQUEST_PARAMETERS_INIT(&params);
    SpbRequestGetParameters(Request, &params);
    status = Rp1SpiRunRequest(ctx, tgt, Request, params.SequenceTransferCount, TRUE, &done);
    WdfRequestSetInformation((WDFREQUEST)Request, done);
    SpbRequestComplete(Request, status);
}

_Use_decl_annotations_
VOID
Rp1SpiEvtIoInCallerContext(
    WDFDEVICE Device,
    WDFREQUEST Request
)
{
    WDF_REQUEST_PARAMETERS params;
    NTSTATUS status;

    WDF_REQUEST_PARAMETERS_INIT(&params);
    WdfRequestGetParameters(Request, &params);

    if (params.Type == WdfRequestTypeDeviceControl &&
        params.Parameters.DeviceIoControl.IoControlCode == IOCTL_SPB_FULL_DUPLEX) {
        status = SpbRequestCaptureIoOtherTransferList((SPBREQUEST)Request);
        if (!NT_SUCCESS(status)) {
            WdfRequestComplete(Request, status);
            return;
        }
    }

    status = WdfDeviceEnqueueRequest(Device, Request);
    if (!NT_SUCCESS(status)) {
        WdfRequestComplete(Request, status);
    }
}

static NTSTATUS
Rp1SpiDirectTransfer(
    _In_ PRP1_SPI_CONTEXT Ctx,
    _In_ WDFREQUEST Request,
    _In_ const RP1_SPI_XFER_HDR *Hdr,
    _In_reads_bytes_(Hdr->Length) const UCHAR *TxBuf,
    _Out_writes_bytes_opt_(RxCap) PUCHAR RxBuf,
    _In_ ULONG RxCap
)
{
    ULONG ctrlr0, div, csMask;
    ULONG txSent = 0, rxRecv = 0;
    ULONG maxInFlight = (Ctx->FifoDepth > 2UL) ? (Ctx->FifoDepth - 2UL) : 1UL;
    ULONG stalledUs = 0;
    BOOLEAN csArmed = FALSE;
    NTSTATUS status = STATUS_SUCCESS;

    if (Ctx->MmioVirt == NULL) {
        return STATUS_DEVICE_NOT_READY;
    }
    if (Ctx->IsSlaveOnly) {
        return STATUS_NOT_SUPPORTED;
    }
    if (Hdr->Length == 0UL || Hdr->Length > RP1_SPI_IOCTL_MAX_BYTES || Hdr->Mode > 3UL) {
        return STATUS_INVALID_PARAMETER;
    }

    div = (Hdr->SpeedHz > 0UL) ? ((RP1_SPI_SYS_CLK_HZ / Hdr->SpeedHz + 1UL) & ~1UL) : 20UL;
    if (div < 2UL) {
        div = 2UL;
    } else if (div > 0xFFFEUL) {
        div = 0xFFFEUL;
    }

    ctrlr0 = (7UL << Ctx->DfsOffset) |
             ((Hdr->Mode & 1UL) << DW_SPI_SCPH_SHIFT) |
             (((Hdr->Mode >> 1) & 1UL) << DW_SPI_SCPOL_SHIFT) |
             (DW_SPI_TMOD_TR << DW_SPI_TMOD_SHIFT);
    csMask = 1UL << min(Hdr->ChipSelect, 3UL);

    (VOID)WdfWaitLockAcquire(Ctx->BusLock, NULL);

    SpiWrite32(Ctx, DW_SPI_SSIENR, 0UL);
    SpiWrite32(Ctx, DW_SPI_SER, 0UL);
    SpiWrite32(Ctx, DW_SPI_CTRLR0, ctrlr0);
    SpiWrite32(Ctx, DW_SPI_CTRLR1, 0UL);
    SpiWrite32(Ctx, DW_SPI_BAUDR, div);
    SpiWrite32(Ctx, DW_SPI_IMR, 0UL);
    (VOID)SpiRead32(Ctx, DW_SPI_ICR);
    SpiWrite32(Ctx, DW_SPI_SSIENR, 1UL);
    __dsb(_ARM64_BARRIER_SY);

    while (rxRecv < Hdr->Length) {
        BOOLEAN madeProgress = FALSE;

        while (txSent < Hdr->Length &&
               (txSent - rxRecv) < maxInFlight &&
               (SpiRead32(Ctx, DW_SPI_SR) & DW_SPI_SR_TF_NOT_FULL) != 0UL) {
            SpiWrite32(Ctx, DW_SPI_DR, (ULONG)TxBuf[txSent++]);
            madeProgress = TRUE;
        }

        if (!csArmed && txSent > 0UL) {
            __dsb(_ARM64_BARRIER_SY);
            SpiWrite32(Ctx, DW_SPI_SER, csMask);
            __dsb(_ARM64_BARRIER_SY);
            csArmed = TRUE;
        }

        while (rxRecv < txSent &&
               (SpiRead32(Ctx, DW_SPI_SR) & DW_SPI_SR_RF_NOT_EMPT) != 0UL) {
            UCHAR b = (UCHAR)(SpiRead32(Ctx, DW_SPI_DR) & 0xFFUL);
            if (RxBuf != NULL && rxRecv < RxCap) {
                RxBuf[rxRecv] = b;
            }
            rxRecv++;
            madeProgress = TRUE;
        }

        if (!madeProgress) {
            if (WdfRequestIsCanceled(Request)) {
                status = STATUS_CANCELLED;
                break;
            }
            if (stalledUs >= DW_SPI_POLL_TIMEOUT_US) {
                status = STATUS_IO_TIMEOUT;
                break;
            }
            Rp1SpiPollWaitStep(&stalledUs);
        } else {
            stalledUs = 0;
        }
    }

    for (ULONG us = 0; us < 5000UL; us++) {
        if ((SpiRead32(Ctx, DW_SPI_SR) & DW_SPI_SR_BUSY) == 0UL) {
            break;
        }
        KeStallExecutionProcessor(1);
    }

    SpiWrite32(Ctx, DW_SPI_SER, 0UL);
    SpiWrite32(Ctx, DW_SPI_SSIENR, 0UL);
    WdfWaitLockRelease(Ctx->BusLock);
    return status;
}

EVT_WDF_DEVICE_FILE_CREATE Rp1SpiCtlEvtFileCreate;
EVT_WDF_FILE_CLOSE Rp1SpiCtlEvtFileClose;
EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL Rp1SpiCtlEvtIoDeviceControl;

_Use_decl_annotations_
VOID
Rp1SpiCtlEvtFileCreate(
    WDFDEVICE Device,
    WDFREQUEST Request,
    WDFFILEOBJECT FileObject
)
{
    PRP1_SPI_CTL_CONTEXT ctlCtx = Rp1SpiGetCtlContext(Device);
    PRP1_SPI_CONTEXT ctx;
    PRP1_SPI_FILE_CONTEXT fctx = Rp1SpiGetFileContext(FileObject);
    WDF_REQUEST_PARAMETERS reqParams;
    ACCESS_MASK desiredAccess = 0;
    NTSTATUS status = STATUS_SUCCESS;
    KIRQL oldIrql;

    fctx->BusPinsClaimed = FALSE;
    fctx->CsClaimedMask  = 0U;

    KeAcquireSpinLock(&ctlCtx->Lock, &oldIrql);
    ctx = ctlCtx->SpiCtx;
    KeReleaseSpinLock(&ctlCtx->Lock, oldIrql);

    WDF_REQUEST_PARAMETERS_INIT(&reqParams);
    WdfRequestGetParameters(Request, &reqParams);
    if (reqParams.Parameters.Create.SecurityContext != NULL) {
        desiredAccess = reqParams.Parameters.Create.SecurityContext->DesiredAccess;
    }

    if ((desiredAccess & (FILE_WRITE_DATA | GENERIC_WRITE)) != 0UL) {
        if (ctx == NULL || ctx->MmioVirt == NULL) {
            status = STATUS_DEVICE_NOT_READY;
        } else if (!ctx->IsSlaveOnly) {
            RP1_PINMUX_PIN_DESC pins[4];
            status = Rp1SpiGetPinSet(ctx->ControllerIndex, 0UL, pins);
            if (NT_SUCCESS(status)) {
                status = Rp1SpiClaimPins(ctx, RP1_PIN_OWNER_MAKE(RP1_PIN_BUS_SPI_RAW, ctx->ControllerIndex), pins, 4UL);
                if (NT_SUCCESS(status)) {
                    BOOLEAN keepClaim = FALSE;
                    KeAcquireSpinLock(&ctlCtx->Lock, &oldIrql);
                    if (ctlCtx->SpiCtx == ctx) {
                        fctx->BusPinsClaimed = TRUE;
                        fctx->CsClaimedMask  = 0x01U;
                        ctlCtx->RawBusClaimCount++;
                        ctlCtx->RawCsClaimCount[0]++;
                        keepClaim = TRUE;
                    }
                    KeReleaseSpinLock(&ctlCtx->Lock, oldIrql);
                    if (!keepClaim) {
                        ULONG relNums[4] = { pins[0].Pin, pins[1].Pin, pins[2].Pin, pins[3].Pin };
                        Rp1SpiReleasePins(ctx, RP1_PIN_OWNER_MAKE(RP1_PIN_BUS_SPI_RAW, ctx->ControllerIndex), relNums, 4UL);
                        status = STATUS_DEVICE_NOT_READY;
                    }
                }
            }
        }
    }

    WdfRequestComplete(Request, status);
}

_Use_decl_annotations_
VOID
Rp1SpiCtlEvtFileClose(
    WDFFILEOBJECT FileObject
)
{
    WDFDEVICE ctlDev = WdfFileObjectGetDevice(FileObject);
    PRP1_SPI_CTL_CONTEXT ctlCtx = Rp1SpiGetCtlContext(ctlDev);
    PRP1_SPI_FILE_CONTEXT fctx = Rp1SpiGetFileContext(FileObject);
    KIRQL oldIrql;

    KeAcquireSpinLock(&ctlCtx->Lock, &oldIrql);
    if (ctlCtx->SpiCtx != NULL && fctx->BusPinsClaimed) {
        PRP1_SPI_CONTEXT ctx = ctlCtx->SpiCtx;
        ULONG ownerTag = RP1_PIN_OWNER_MAKE(RP1_PIN_BUS_SPI_RAW, ctx->ControllerIndex);
        RP1_PINMUX_PIN_DESC basePins[4];
        if (ctlCtx->RawBusClaimCount > 0UL) {
            ctlCtx->RawBusClaimCount--;
        }
        if (NT_SUCCESS(Rp1SpiGetPinSet(ctx->ControllerIndex, 0UL, basePins))) {
            ULONG busPinNums[3] = { basePins[1].Pin, basePins[2].Pin, basePins[3].Pin };
            Rp1SpiReleasePins(ctx, ownerTag, busPinNums, 3UL);
        }
        for (ULONG cs = 0; cs < 4UL; cs++) {
            if ((fctx->CsClaimedMask & (1U << cs)) != 0U) {
                RP1_PINMUX_PIN_DESC csPins[4];
                if (ctlCtx->RawCsClaimCount[cs] > 0UL) {
                    ctlCtx->RawCsClaimCount[cs]--;
                }
                if (NT_SUCCESS(Rp1SpiGetPinSet(ctx->ControllerIndex, cs, csPins))) {
                    ULONG csNum = csPins[0].Pin;
                    Rp1SpiReleasePins(ctx, ownerTag, &csNum, 1UL);
                }
            }
        }
    }
    fctx->BusPinsClaimed = FALSE;
    fctx->CsClaimedMask  = 0U;
    KeReleaseSpinLock(&ctlCtx->Lock, oldIrql);
}

_Use_decl_annotations_
VOID
Rp1SpiCtlEvtIoDeviceControl(
    WDFQUEUE Queue,
    WDFREQUEST Request,
    size_t OutputBufferLength,
    size_t InputBufferLength,
    ULONG IoControlCode
)
{
    WDFDEVICE ctlDev = WdfIoQueueGetDevice(Queue);
    PRP1_SPI_CONTEXT ctx = Rp1SpiGetCtlContext(ctlDev)->SpiCtx;
    NTSTATUS status = STATUS_INVALID_DEVICE_REQUEST;
    size_t info = 0;

    if (ctx == NULL || ctx->MmioVirt == NULL) {
        WdfRequestComplete(Request, STATUS_DEVICE_NOT_READY);
        return;
    }

    if (IoControlCode == IOCTL_RP1_SPI_GET_INFO) {
        PRP1_SPI_INFO outInfo = NULL;
        if (OutputBufferLength < sizeof(RP1_SPI_INFO)) {
            status = STATUS_BUFFER_TOO_SMALL;
        } else {
            status = WdfRequestRetrieveOutputBuffer(Request, sizeof(RP1_SPI_INFO), (PVOID *)&outInfo, NULL);
            if (NT_SUCCESS(status)) {
                outInfo->ControllerIndex = ctx->ControllerIndex;
                outInfo->IsSlaveOnly     = ctx->IsSlaveOnly ? 1UL : 0UL;
                outInfo->DfsOffset       = ctx->DfsOffset;
                outInfo->FifoDepth       = ctx->FifoDepth;
                outInfo->Version         = SpiRead32(ctx, DW_SPI_VERSION);
                info = sizeof(RP1_SPI_INFO);
            }
        }
    } else if (IoControlCode == IOCTL_RP1_SPI_TRANSFER) {
        WDFFILEOBJECT fileObj = WdfRequestGetFileObject(Request);
        const RP1_SPI_XFER_HDR *hdr = NULL;
        if (ctx->IsSlaveOnly) {
            status = STATUS_NOT_SUPPORTED;
        } else if (fileObj == NULL || !Rp1SpiGetFileContext(fileObj)->BusPinsClaimed) {
            status = STATUS_ACCESS_DENIED;
        } else if (InputBufferLength < sizeof(RP1_SPI_XFER_HDR)) {
            status = STATUS_BUFFER_TOO_SMALL;
        } else {
            status = WdfRequestRetrieveInputBuffer(Request, sizeof(RP1_SPI_XFER_HDR), (PVOID *)&hdr, NULL);
            if (NT_SUCCESS(status)) {
                if (hdr->Length == 0UL || hdr->Length > RP1_SPI_IOCTL_MAX_BYTES ||
                    hdr->Mode > 3UL ||
                    InputBufferLength < (sizeof(RP1_SPI_XFER_HDR) + (size_t)hdr->Length)) {
                    status = STATUS_INVALID_PARAMETER;
                } else if (hdr->ChipSelect >= 4UL) {
                    status = STATUS_NOT_SUPPORTED;
                } else {
                    PRP1_SPI_FILE_CONTEXT fctx = Rp1SpiGetFileContext(fileObj);
                    PRP1_SPI_CTL_CONTEXT ctlCtx = Rp1SpiGetCtlContext(ctlDev);
                    if ((fctx->CsClaimedMask & (1U << hdr->ChipSelect)) == 0U) {
                        RP1_PINMUX_PIN_DESC csPins[4];
                        status = Rp1SpiGetPinSet(ctx->ControllerIndex, hdr->ChipSelect, csPins);
                        if (NT_SUCCESS(status)) {
                            status = Rp1SpiClaimPins(ctx,
                                                     RP1_PIN_OWNER_MAKE(RP1_PIN_BUS_SPI_RAW, ctx->ControllerIndex),
                                                     &csPins[0], 1UL);
                            if (NT_SUCCESS(status)) {
                                BOOLEAN keepCs = FALSE;
                                KIRQL csIrql;
                                KeAcquireSpinLock(&ctlCtx->Lock, &csIrql);
                                if (ctlCtx->SpiCtx == ctx &&
                                    (fctx->CsClaimedMask & (1U << hdr->ChipSelect)) == 0U) {
                                    fctx->CsClaimedMask |= (UCHAR)(1U << hdr->ChipSelect);
                                    ctlCtx->RawCsClaimCount[hdr->ChipSelect]++;
                                    keepCs = TRUE;
                                }
                                KeReleaseSpinLock(&ctlCtx->Lock, csIrql);
                                if (!keepCs) {
                                    ULONG csNum = csPins[0].Pin;
                                    Rp1SpiReleasePins(ctx,
                                                      RP1_PIN_OWNER_MAKE(RP1_PIN_BUS_SPI_RAW, ctx->ControllerIndex),
                                                      &csNum, 1UL);
                                    if (ctlCtx->SpiCtx == NULL) {
                                        status = STATUS_DEVICE_NOT_READY;
                                    }
                                }
                            }
                        }
                    }
                    if (NT_SUCCESS(status)) {
                        PUCHAR rxBuf = NULL;
                        ULONG rxCap = 0;
                        if (OutputBufferLength > 0) {
                            status = WdfRequestRetrieveOutputBuffer(Request, OutputBufferLength, (PVOID *)&rxBuf, NULL);
                            if (NT_SUCCESS(status)) {
                                rxCap = (ULONG)min(OutputBufferLength, (size_t)hdr->Length);
                            }
                        }
                        if (NT_SUCCESS(status)) {
                            RP1_SPI_XFER_HDR hdrCopy = *hdr;
                            const UCHAR *txData = (const UCHAR *)(hdr + 1);
                            /* METHOD_BUFFERED aliases input & output buffer: copy TX to pool if RX is requested */
                            if (rxBuf != NULL && rxCap > 0UL) {
                                PUCHAR txTmp = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, hdrCopy.Length, 'ipSR');
                                if (txTmp == NULL) {
                                    status = STATUS_INSUFFICIENT_RESOURCES;
                                } else {
                                    RtlCopyMemory(txTmp, txData, hdrCopy.Length);
                                    status = Rp1SpiDirectTransfer(ctx, Request, &hdrCopy, txTmp, rxBuf, rxCap);
                                    ExFreePoolWithTag(txTmp, 'ipSR');
                                    if (NT_SUCCESS(status)) {
                                        info = rxCap;
                                    }
                                }
                            } else {
                                status = Rp1SpiDirectTransfer(ctx, Request, &hdrCopy, txData, NULL, 0UL);
                            }
                        }
                    }
                }
            }
        }
    }

    WdfRequestCompleteWithInformation(Request, status, info);
}

static VOID
Rp1SpiCreateControlDevice(_In_ PRP1_SPI_CONTEXT Ctx)
{
    PWDFDEVICE_INIT ctlInit;
    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_FILEOBJECT_CONFIG fileCfg;
    WDF_OBJECT_ATTRIBUTES fileAttrs;
    WDF_IO_QUEUE_CONFIG qCfg;
    WDFDEVICE ctlDev = NULL;
    WCHAR devBuf[] = L"\\Device\\Rp1Spi0";
    WCHAR symBuf[] = L"\\DosDevices\\Rp1Spi0";
    UNICODE_STRING devName;
    UNICODE_STRING symName;
    NTSTATUS status;

    if (Ctx->ControlDevice != NULL || Ctx->ControllerIndex > 8UL) {
        return;
    }

    devBuf[14] = (WCHAR)(L'0' + Ctx->ControllerIndex);
    symBuf[18] = (WCHAR)(L'0' + Ctx->ControllerIndex);
    RtlInitUnicodeString(&devName, devBuf);
    RtlInitUnicodeString(&symName, symBuf);

    ctlInit = WdfControlDeviceInitAllocate(WdfDeviceGetDriver(Ctx->Device), &SDDL_DEVOBJ_SYS_ALL_ADM_ALL);
    if (ctlInit == NULL) {
        return;
    }

    WdfDeviceInitSetIoType(ctlInit, WdfDeviceIoBuffered);
    WDF_FILEOBJECT_CONFIG_INIT(&fileCfg, Rp1SpiCtlEvtFileCreate, Rp1SpiCtlEvtFileClose, WDF_NO_EVENT_CALLBACK);
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&fileAttrs, RP1_SPI_FILE_CONTEXT);
    WdfDeviceInitSetFileObjectConfig(ctlInit, &fileCfg, &fileAttrs);

    status = WdfDeviceInitAssignName(ctlInit, &devName);
    if (!NT_SUCCESS(status)) {
        WdfDeviceInitFree(ctlInit);
        return;
    }

    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, RP1_SPI_CTL_CONTEXT);
    attrs.ExecutionLevel = WdfExecutionLevelPassive;
    status = WdfDeviceCreate(&ctlInit, &attrs, &ctlDev);
    if (!NT_SUCCESS(status)) {
        if (ctlInit != NULL) {
            WdfDeviceInitFree(ctlInit);
        }
        return;
    }

    WDFQUEUE queue = NULL;
    PRP1_SPI_CTL_CONTEXT ctlCtx;

    ctlCtx = Rp1SpiGetCtlContext(ctlDev);
    KeInitializeSpinLock(&ctlCtx->Lock);
    ctlCtx->SpiCtx = Ctx;

    status = WdfDeviceCreateSymbolicLink(ctlDev, &symName);
    if (!NT_SUCCESS(status)) {
        WdfObjectDelete(ctlDev);
        return;
    }

    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&qCfg, WdfIoQueueDispatchSequential);
    qCfg.EvtIoDeviceControl = Rp1SpiCtlEvtIoDeviceControl;
    status = WdfIoQueueCreate(ctlDev, &qCfg, WDF_NO_OBJECT_ATTRIBUTES, &queue);
    if (!NT_SUCCESS(status)) {
        WdfObjectDelete(ctlDev);
        return;
    }

    WdfControlFinishInitializing(ctlDev);
    Ctx->ControlDevice = ctlDev;
    Ctx->ControlQueue  = queue;
}

_Use_decl_annotations_
NTSTATUS
Rp1SpiEvtPrepareHardware(
    WDFDEVICE Device,
    WDFCMRESLIST ResourcesRaw,
    WDFCMRESLIST ResourcesTranslated
)
{
    UNREFERENCED_PARAMETER(ResourcesRaw);
    PRP1_SPI_CONTEXT ctx = Rp1SpiGetContext(Device);
    ULONG count = WdfCmResourceListGetCount(ResourcesTranslated);
    ULONG writable;

    for (ULONG i = 0; i < count; i++) {
        PCM_PARTIAL_RESOURCE_DESCRIPTOR desc = WdfCmResourceListGetDescriptor(ResourcesTranslated, i);
        if (desc != NULL && desc->Type == CmResourceTypeMemory && ctx->MmioVirt == NULL) {
            ctx->MmioPhys   = desc->u.Memory.Start;
            ctx->MmioLength = desc->u.Memory.Length;
            ctx->MmioVirt   = MmMapIoSpaceEx(ctx->MmioPhys, ctx->MmioLength, PAGE_READWRITE | PAGE_NOCACHE);
            if (ctx->MmioVirt == NULL) {
                return STATUS_INSUFFICIENT_RESOURCES;
            }
        }
    }

    if (ctx->MmioVirt == NULL || ctx->MmioLength < RP1_SPI_MIN_WINDOW_BYTES ||
        !Rp1SpiIdentifyPort(ctx->MmioPhys, &ctx->ControllerIndex, &ctx->IsSlaveOnly)) {
        if (ctx->MmioVirt != NULL) {
            MmUnmapIoSpace(ctx->MmioVirt, ctx->MmioLength);
            ctx->MmioVirt = NULL;
        }
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    SpiWrite32(ctx, DW_SPI_SSIENR, 0UL);
    SpiWrite32(ctx, DW_SPI_IMR, 0UL);
    SpiWrite32(ctx, DW_SPI_SER, 0UL);

    /* Probe CTRLR0 writable DFS bits and TX FIFO depth */
    SpiWrite32(ctx, DW_SPI_CTRLR0, 0xFFFFFFFFUL);
    writable = SpiRead32(ctx, DW_SPI_CTRLR0);
    ctx->DfsOffset = ((writable & 0x001F0000UL) == 0x001F0000UL) ? 16UL : 0UL;
    SpiWrite32(ctx, DW_SPI_CTRLR0, 0UL);

    ctx->FifoDepth = 32UL;
    for (ULONG d = 2UL; d <= 256UL; d++) {
        SpiWrite32(ctx, DW_SPI_TXFLTR, d);
        if (SpiRead32(ctx, DW_SPI_TXFLTR) != d) {
            ctx->FifoDepth = d;
            break;
        }
    }
    SpiWrite32(ctx, DW_SPI_TXFLTR, 0UL);
    Rp1SpiCreateControlDevice(ctx);

    if (ctx->GpioNotifyEntry == NULL) {
        (VOID)IoRegisterPlugPlayNotification(
            EventCategoryDeviceInterfaceChange,
            PNPNOTIFY_DEVICE_INTERFACE_INCLUDE_EXISTING_INTERFACES,
            (PVOID)&GUID_DEVINTERFACE_RP1_GPIO,
            WdfDriverWdmGetDriverObject(WdfDeviceGetDriver(Device)),
            Rp1SpiGpioNotification,
            ctx,
            &ctx->GpioNotifyEntry
        );
    }

    KdPrintEx((DPFLTR_IHVDRIVER_ID, DPFLTR_INFO_LEVEL,
        "RasPutWin rp1spi: SPI%u ready (PA=0x%llx SlaveOnly=%u DfsOff=%u Fifo=%u Ver=0x%08x)\n",
        ctx->ControllerIndex, (ULONGLONG)ctx->MmioPhys.QuadPart,
        ctx->IsSlaveOnly, ctx->DfsOffset, ctx->FifoDepth, SpiRead32(ctx, DW_SPI_VERSION)));
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Rp1SpiEvtReleaseHardware(
    WDFDEVICE Device,
    WDFCMRESLIST ResourcesTranslated
)
{
    UNREFERENCED_PARAMETER(ResourcesTranslated);
    PRP1_SPI_CONTEXT ctx = Rp1SpiGetContext(Device);

    if (ctx->ControlDevice != NULL) {
        PRP1_SPI_CTL_CONTEXT ctlCtx = Rp1SpiGetCtlContext(ctx->ControlDevice);
        ULONG ownerTag = RP1_PIN_OWNER_MAKE(RP1_PIN_BUS_SPI_RAW, ctx->ControllerIndex);
        ULONG busClaims = 0UL;
        ULONG csClaims[4] = { 0UL, 0UL, 0UL, 0UL };
        RP1_PINMUX_PIN_DESC pins[4];
        KIRQL oldIrql;

        if (ctx->ControlQueue != NULL) {
            WdfIoQueuePurgeSynchronously(ctx->ControlQueue);
            ctx->ControlQueue = NULL;
        }
        KeAcquireSpinLock(&ctlCtx->Lock, &oldIrql);
        busClaims = ctlCtx->RawBusClaimCount;
        ctlCtx->RawBusClaimCount = 0UL;
        for (ULONG cs = 0UL; cs < 4UL; cs++) {
            csClaims[cs] = ctlCtx->RawCsClaimCount[cs];
            ctlCtx->RawCsClaimCount[cs] = 0UL;
        }
        ctlCtx->SpiCtx = NULL;
        KeReleaseSpinLock(&ctlCtx->Lock, oldIrql);

        if (!ctx->IsSlaveOnly && NT_SUCCESS(Rp1SpiGetPinSet(ctx->ControllerIndex, 0UL, pins))) {
            ULONG busPinNums[3] = { pins[1].Pin, pins[2].Pin, pins[3].Pin };
            for (ULONG r = 0UL; r < busClaims; r++) {
                Rp1SpiReleasePins(ctx, ownerTag, busPinNums, 3UL);
            }
            for (ULONG cs = 0; cs < 4UL; cs++) {
                if (csClaims[cs] > 0UL && NT_SUCCESS(Rp1SpiGetPinSet(ctx->ControllerIndex, cs, pins))) {
                    ULONG csNum = pins[0].Pin;
                    for (ULONG r = 0UL; r < csClaims[cs]; r++) {
                        Rp1SpiReleasePins(ctx, ownerTag, &csNum, 1UL);
                    }
                }
            }
        }

        WdfObjectDelete(ctx->ControlDevice);
        ctx->ControlDevice = NULL;
    }
    if (ctx->GpioNotifyEntry != NULL) {
        (VOID)IoUnregisterPlugPlayNotificationEx(ctx->GpioNotifyEntry);
        ctx->GpioNotifyEntry = NULL;
    }
    Rp1SpiDropGpioMuxIf(ctx);
    if (ctx->GpioTarget != NULL) {
        WdfIoTargetClose(ctx->GpioTarget);
        WdfObjectDelete(ctx->GpioTarget);
        ctx->GpioTarget = NULL;
    }
    if (ctx->MmioVirt != NULL) {
        SpiWrite32(ctx, DW_SPI_SER, 0UL);
        SpiWrite32(ctx, DW_SPI_SSIENR, 0UL);
        MmUnmapIoSpace(ctx->MmioVirt, ctx->MmioLength);
        ctx->MmioVirt = NULL;
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Rp1SpiEvtD0Exit(
    WDFDEVICE Device,
    WDF_POWER_DEVICE_STATE TargetState
)
{
    UNREFERENCED_PARAMETER(TargetState);
    PRP1_SPI_CONTEXT ctx = Rp1SpiGetContext(Device);

    if (ctx->MmioVirt != NULL) {
        SpiWrite32(ctx, DW_SPI_SER, 0UL);
        SpiWrite32(ctx, DW_SPI_SSIENR, 0UL);
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Rp1SpiEvtDeviceAdd(
    WDFDRIVER Driver,
    PWDFDEVICE_INIT DeviceInit
)
{
    UNREFERENCED_PARAMETER(Driver);
    NTSTATUS status;
    WDF_PNPPOWER_EVENT_CALLBACKS pnpCallbacks;
    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_OBJECT_ATTRIBUTES targetAttrs;
    WDFDEVICE device;
    PRP1_SPI_CONTEXT ctx;
    SPB_CONTROLLER_CONFIG spbConfig;

    status = SpbDeviceInitConfig(DeviceInit);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnpCallbacks);
    pnpCallbacks.EvtDevicePrepareHardware = Rp1SpiEvtPrepareHardware;
    pnpCallbacks.EvtDeviceReleaseHardware = Rp1SpiEvtReleaseHardware;
    pnpCallbacks.EvtDeviceD0Exit          = Rp1SpiEvtD0Exit;
    WdfDeviceInitSetPnpPowerEventCallbacks(DeviceInit, &pnpCallbacks);

    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, RP1_SPI_CONTEXT);
    attrs.ExecutionLevel = WdfExecutionLevelPassive;
    status = WdfDeviceCreate(&DeviceInit, &attrs, &device);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    ctx = Rp1SpiGetContext(device);
    ctx->Device = device;
    KeInitializeSpinLock(&ctx->PinMuxLock);

    {
        WDF_OBJECT_ATTRIBUTES lockAttrs;
        WDF_OBJECT_ATTRIBUTES_INIT(&lockAttrs);
        lockAttrs.ParentObject = device;
        status = WdfWaitLockCreate(&lockAttrs, &ctx->BusLock);
        if (!NT_SUCCESS(status)) {
            return status;
        }
    }

    SPB_CONTROLLER_CONFIG_INIT(&spbConfig);
    spbConfig.ControllerDispatchType = WdfIoQueueDispatchSequential;
    spbConfig.EvtSpbTargetConnect    = Rp1SpiEvtTargetConnect;
    spbConfig.EvtSpbTargetDisconnect = Rp1SpiEvtTargetDisconnect;
    spbConfig.EvtSpbIoRead           = Rp1SpiEvtIoRead;
    spbConfig.EvtSpbIoWrite          = Rp1SpiEvtIoWrite;
    spbConfig.EvtSpbIoSequence       = Rp1SpiEvtIoSequence;

    status = SpbDeviceInitialize(device, &spbConfig);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&targetAttrs, RP1_SPI_TARGET_CONTEXT);
    SpbControllerSetTargetAttributes(device, &targetAttrs);
    SpbControllerSetIoOtherCallback(device, Rp1SpiEvtIoOther, Rp1SpiEvtIoInCallerContext);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
DriverEntry(
    PDRIVER_OBJECT DriverObject,
    PUNICODE_STRING RegistryPath
)
{
    WDF_DRIVER_CONFIG config;
    WDF_DRIVER_CONFIG_INIT(&config, Rp1SpiEvtDeviceAdd);
    return WdfDriverCreate(DriverObject, RegistryPath, WDF_NO_OBJECT_ATTRIBUTES, &config, WDF_NO_HANDLE);
}
