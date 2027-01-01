/*
 * RasPutWin - Raspberry Pi RP1 5-Channel 12-Bit SAR ADC & Temp Sensor Driver (rp1adc.sys)
 *
 * Matches: ACPI\VEN_RP1B&DEV_000A, ACPI\RP1B000A
 * Enables RP1_CLK_ID_ADC via rp1clk.sys (GUID_RP1_CLK_BUS_INTERFACE) and drives
 * RP1's 12-bit SAR ADC (channels 0..3 external AIN, channel 4 on-die temp diode)
 * via \\.\Rp1Adc and GUID_DEVINTERFACE_RP1_ADC.
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 */

#include <ntddk.h>
#include <wdf.h>
#include <wdmsec.h>
#include <intrin.h>
#include "../include/rasputwin_hw.h"
#include <wdmguid.h>

#define RP1_ADC_CS_OFFSET           0x0000UL
#define RP1_ADC_RESULT_OFFSET       0x0004UL
#define RP1_ADC_FCS_OFFSET          0x0008UL
#define RP1_ADC_DIV_OFFSET          0x0010UL

#define RP1_ADC_RW_SET              0x2000UL
#define RP1_ADC_RW_CLR              0x3000UL

#define RP1_ADC_CS_EN               (1UL << 0)
#define RP1_ADC_CS_TS_EN            (1UL << 1)
#define RP1_ADC_CS_START_ONCE       (1UL << 2)
#define RP1_ADC_CS_READY            (1UL << 8)
#define RP1_ADC_CS_ERR              (1UL << 9)
#define RP1_ADC_CS_ERR_STICKY       (1UL << 10)
#define RP1_ADC_CS_AINSEL_SHIFT     12UL
#define RP1_ADC_CS_AINSEL_MASK      (0x7UL << RP1_ADC_CS_AINSEL_SHIFT)

#define RP1_ADC_RESULT_MASK         0x0FFFUL
#define RP1_ADC_DIV_500KHZ_AT_50MHZ (99UL << 8)
#define RP1_ADC_VREF_MV             3300UL
#define RP1_ADC_NUM_CHANNELS        5UL
#define RP1_ADC_TEMP_CHANNEL        4UL
#define RP1_ADC_READY_TIMEOUT_US    2000UL
#define RP1_ADC_MIN_WINDOW_BYTES    0x4000UL

typedef struct _RP1_ADC_CONTEXT {
    WDFDEVICE         Device;
    PHYSICAL_ADDRESS  MmioPhys;
    PVOID             MmioVirt;
    SIZE_T            MmioLength;
    WDFWAITLOCK       AdcLock;
    WDFIOTARGET       ClkTarget;
    RP1_CLK_INTERFACE ClkIf;
    BOOLEAN           HasClkIf;
    BOOLEAN           ClockEnabled;
    PVOID             ClkNotifyEntry;
    ULONG             ConversionErrors;
} RP1_ADC_CONTEXT, *PRP1_ADC_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(RP1_ADC_CONTEXT, Rp1AdcGetContext);

DRIVER_INITIALIZE DriverEntry;
EVT_WDF_DRIVER_DEVICE_ADD Rp1AdcEvtDeviceAdd;
EVT_WDF_DEVICE_PREPARE_HARDWARE Rp1AdcEvtPrepareHardware;
EVT_WDF_DEVICE_RELEASE_HARDWARE Rp1AdcEvtReleaseHardware;
EVT_WDF_DEVICE_D0_ENTRY Rp1AdcEvtD0Entry;
EVT_WDF_DEVICE_D0_EXIT Rp1AdcEvtD0Exit;
EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL Rp1AdcEvtIoDeviceControl;

static __forceinline ULONG
AdcRead32(_In_ PRP1_ADC_CONTEXT Ctx, _In_ ULONG Offset)
{
    return READ_REGISTER_ULONG((volatile ULONG *)((PUCHAR)Ctx->MmioVirt + Offset));
}

static __forceinline VOID
AdcWrite32(_In_ PRP1_ADC_CONTEXT Ctx, _In_ ULONG Offset, _In_ ULONG Value)
{
    WRITE_REGISTER_ULONG((volatile ULONG *)((PUCHAR)Ctx->MmioVirt + Offset), Value);
}

static VOID
Rp1AdcEnableClock(_In_ PRP1_ADC_CONTEXT Ctx, _In_ BOOLEAN Enable)
{
    if (Ctx->HasClkIf && Ctx->ClkIf.EnableClock != NULL) {
        NTSTATUS st = Ctx->ClkIf.EnableClock(Ctx->ClkIf.InterfaceHeader.Context, RP1_CLK_ID_ADC, Enable);
        if (NT_SUCCESS(st)) {
            Ctx->ClockEnabled = Enable;
        }
    }
}

static EVT_WDF_IO_TARGET_QUERY_REMOVE Rp1AdcEvtClkTargetQueryRemove;
static EVT_WDF_IO_TARGET_REMOVE_CANCELED Rp1AdcEvtClkTargetRemoveCanceled;
static EVT_WDF_IO_TARGET_REMOVE_COMPLETE Rp1AdcEvtClkTargetRemoveComplete;

static VOID
Rp1AdcDropClkIfLocked(_In_ PRP1_ADC_CONTEXT Ctx)
{
    if (Ctx->HasClkIf) {
        if (Ctx->ClkIf.InterfaceHeader.InterfaceDereference != NULL) {
            Ctx->ClkIf.InterfaceHeader.InterfaceDereference(Ctx->ClkIf.InterfaceHeader.Context);
        }
        RtlZeroMemory(&Ctx->ClkIf, sizeof(Ctx->ClkIf));
        Ctx->HasClkIf = FALSE;
        Ctx->ClockEnabled = FALSE;
    }
}

_Use_decl_annotations_
static NTSTATUS
Rp1AdcEvtClkTargetQueryRemove(
    WDFIOTARGET IoTarget
)
{
    PRP1_ADC_CONTEXT ctx = Rp1AdcGetContext(WdfIoTargetGetDevice(IoTarget));
    WdfWaitLockAcquire(ctx->AdcLock, NULL);
    Rp1AdcDropClkIfLocked(ctx);
    WdfWaitLockRelease(ctx->AdcLock);
    WdfIoTargetCloseForQueryRemove(IoTarget);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static VOID
Rp1AdcEvtClkTargetRemoveCanceled(
    WDFIOTARGET IoTarget
)
{
    PRP1_ADC_CONTEXT ctx = Rp1AdcGetContext(WdfIoTargetGetDevice(IoTarget));
    WDF_IO_TARGET_OPEN_PARAMS openParams;
    RP1_CLK_INTERFACE tmpIf;
    NTSTATUS status;

    WDF_IO_TARGET_OPEN_PARAMS_INIT_REOPEN(&openParams);
    if (!NT_SUCCESS(WdfIoTargetOpen(IoTarget, &openParams))) {
        return;
    }

    RtlZeroMemory(&tmpIf, sizeof(tmpIf));
    status = WdfIoTargetQueryForInterface(
        IoTarget,
        &GUID_RP1_CLK_BUS_INTERFACE,
        (PINTERFACE)&tmpIf,
        sizeof(tmpIf),
        1,
        NULL
    );
    if (!NT_SUCCESS(status) || tmpIf.EnableClock == NULL) {
        if (NT_SUCCESS(status) && tmpIf.InterfaceHeader.InterfaceDereference != NULL) {
            tmpIf.InterfaceHeader.InterfaceDereference(tmpIf.InterfaceHeader.Context);
        }
        WdfIoTargetClose(IoTarget);
        return;
    }

    WdfWaitLockAcquire(ctx->AdcLock, NULL);
    if (!ctx->HasClkIf) {
        ctx->ClkIf    = tmpIf;
        ctx->HasClkIf = TRUE;
        Rp1AdcEnableClock(ctx, TRUE);
        if (ctx->ClockEnabled && ctx->MmioVirt != NULL) {
            AdcWrite32(ctx, RP1_ADC_DIV_OFFSET, RP1_ADC_DIV_500KHZ_AT_50MHZ);
            AdcWrite32(ctx, RP1_ADC_FCS_OFFSET, 0UL);
            AdcWrite32(ctx, RP1_ADC_CS_OFFSET, RP1_ADC_CS_EN | RP1_ADC_CS_TS_EN | RP1_ADC_CS_ERR_STICKY);
            __dsb(_ARM64_BARRIER_SY);
        }
        WdfWaitLockRelease(ctx->AdcLock);
    } else {
        WdfWaitLockRelease(ctx->AdcLock);
        if (tmpIf.InterfaceHeader.InterfaceDereference != NULL) {
            tmpIf.InterfaceHeader.InterfaceDereference(tmpIf.InterfaceHeader.Context);
        }
    }
}

_Use_decl_annotations_
static VOID
Rp1AdcEvtClkTargetRemoveComplete(
    WDFIOTARGET IoTarget
)
{
    PRP1_ADC_CONTEXT ctx = Rp1AdcGetContext(WdfIoTargetGetDevice(IoTarget));
    WdfWaitLockAcquire(ctx->AdcLock, NULL);
    Rp1AdcDropClkIfLocked(ctx);
    WdfWaitLockRelease(ctx->AdcLock);
    WdfIoTargetClose(IoTarget);
}

static DRIVER_NOTIFICATION_CALLBACK_ROUTINE Rp1AdcClkInterfaceNotification;

_Use_decl_annotations_
static NTSTATUS
Rp1AdcClkInterfaceNotification(
    PVOID NotificationStructure,
    PVOID Context
)
{
    PDEVICE_INTERFACE_CHANGE_NOTIFICATION notif = (PDEVICE_INTERFACE_CHANGE_NOTIFICATION)NotificationStructure;
    PRP1_ADC_CONTEXT ctx = (PRP1_ADC_CONTEXT)Context;
    WDF_IO_TARGET_OPEN_PARAMS openParams;
    NTSTATUS status;

    if (notif == NULL || ctx == NULL || ctx->Device == NULL) {
        return STATUS_SUCCESS;
    }
    if (IsEqualGUID(&notif->Event, &GUID_DEVICE_INTERFACE_REMOVAL)) {
        WDFIOTARGET clkTarget;
        WdfWaitLockAcquire(ctx->AdcLock, NULL);
        Rp1AdcDropClkIfLocked(ctx);
        clkTarget = ctx->ClkTarget;
        WdfWaitLockRelease(ctx->AdcLock);
        if (clkTarget != NULL) {
            WdfIoTargetClose(clkTarget);
        }
        return STATUS_SUCCESS;
    }
    if (!IsEqualGUID(&notif->Event, &GUID_DEVICE_INTERFACE_ARRIVAL)) {
        return STATUS_SUCCESS;
    }

    WdfWaitLockAcquire(ctx->AdcLock, NULL);
    if (!ctx->HasClkIf) {
        RP1_CLK_INTERFACE tmpIf;

        if (ctx->ClkTarget == NULL) {
            status = WdfIoTargetCreate(ctx->Device, WDF_NO_OBJECT_ATTRIBUTES, &ctx->ClkTarget);
            if (!NT_SUCCESS(status)) {
                ctx->ClkTarget = NULL;
                WdfWaitLockRelease(ctx->AdcLock);
                return STATUS_SUCCESS;
            }
        }

        WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(&openParams, notif->SymbolicLinkName, FILE_READ_ACCESS);
        openParams.ShareAccess                 = FILE_SHARE_READ | FILE_SHARE_WRITE;
        openParams.EvtIoTargetQueryRemove      = Rp1AdcEvtClkTargetQueryRemove;
        openParams.EvtIoTargetRemoveCanceled   = Rp1AdcEvtClkTargetRemoveCanceled;
        openParams.EvtIoTargetRemoveComplete   = Rp1AdcEvtClkTargetRemoveComplete;

        status = WdfIoTargetOpen(ctx->ClkTarget, &openParams);
        if (!NT_SUCCESS(status)) {
            WdfWaitLockRelease(ctx->AdcLock);
            return STATUS_SUCCESS;
        }

        RtlZeroMemory(&tmpIf, sizeof(tmpIf));
        status = WdfIoTargetQueryForInterface(
            ctx->ClkTarget,
            &GUID_RP1_CLK_BUS_INTERFACE,
            (PINTERFACE)&tmpIf,
            sizeof(tmpIf),
            1,
            NULL
        );
        if (!NT_SUCCESS(status) || tmpIf.EnableClock == NULL) {
            if (NT_SUCCESS(status) && tmpIf.InterfaceHeader.InterfaceDereference != NULL) {
                tmpIf.InterfaceHeader.InterfaceDereference(tmpIf.InterfaceHeader.Context);
            }
            WdfIoTargetClose(ctx->ClkTarget);
            WdfWaitLockRelease(ctx->AdcLock);
            return STATUS_SUCCESS;
        }

        ctx->ClkIf = tmpIf;
        ctx->HasClkIf = TRUE;
        Rp1AdcEnableClock(ctx, TRUE);
        if (ctx->ClockEnabled && ctx->MmioVirt != NULL) {
            AdcWrite32(ctx, RP1_ADC_DIV_OFFSET, RP1_ADC_DIV_500KHZ_AT_50MHZ);
            AdcWrite32(ctx, RP1_ADC_FCS_OFFSET, 0UL);
            AdcWrite32(ctx, RP1_ADC_CS_OFFSET, RP1_ADC_CS_EN | RP1_ADC_CS_TS_EN | RP1_ADC_CS_ERR_STICKY);
            __dsb(_ARM64_BARRIER_SY);
        }
        WdfWaitLockRelease(ctx->AdcLock);
        return STATUS_SUCCESS;
    }

    Rp1AdcEnableClock(ctx, TRUE);
    if (ctx->ClockEnabled && ctx->MmioVirt != NULL) {
        AdcWrite32(ctx, RP1_ADC_DIV_OFFSET, RP1_ADC_DIV_500KHZ_AT_50MHZ);
        AdcWrite32(ctx, RP1_ADC_FCS_OFFSET, 0UL);
        AdcWrite32(ctx, RP1_ADC_CS_OFFSET, RP1_ADC_CS_EN | RP1_ADC_CS_TS_EN | RP1_ADC_CS_ERR_STICKY);
        __dsb(_ARM64_BARRIER_SY);
    }
    WdfWaitLockRelease(ctx->AdcLock);
    return STATUS_SUCCESS;
}

static LONG
Rp1AdcMillivoltsToTempMilliC(_In_ ULONG MilliVolts)
{
    /* Raspberry Pi RP1 Peripherals Datasheet Section 4.2: T_C = 27 - (V - 0.706) / 0.001721 */
    LONGLONG deltaMv = (LONGLONG)MilliVolts - 706LL;
    return 27000L - (LONG)((deltaMv * 1000000LL) / 1721LL);
}

static NTSTATUS
Rp1AdcWaitReady(_In_ PRP1_ADC_CONTEXT Ctx)
{
    for (ULONG us = 0; us < 60UL; us++) {
        if ((AdcRead32(Ctx, RP1_ADC_CS_OFFSET) & RP1_ADC_CS_READY) != 0UL) {
            return STATUS_SUCCESS;
        }
        KeStallExecutionProcessor(1);
    }
    for (ULONG step = 0; step < 20UL; step++) {
        LARGE_INTEGER delay;
        delay.QuadPart = -1000LL; /* 100 us */
        (VOID)KeDelayExecutionThread(KernelMode, FALSE, &delay);
        if ((AdcRead32(Ctx, RP1_ADC_CS_OFFSET) & RP1_ADC_CS_READY) != 0UL) {
            return STATUS_SUCCESS;
        }
    }
    return STATUS_IO_TIMEOUT;
}

static NTSTATUS
Rp1AdcSampleChannel(
    _In_ PRP1_ADC_CONTEXT Ctx,
    _In_ ULONG Channel,
    _Out_ PRP1_ADC_CHANNEL_READING OutReading
)
{
    NTSTATUS status;
    ULONG cs;
    ULONG raw;

    if (Channel >= RP1_ADC_NUM_CHANNELS) {
        return STATUS_INVALID_PARAMETER;
    }

    RtlZeroMemory(OutReading, sizeof(*OutReading));
    OutReading->Channel = Channel;

    WdfWaitLockAcquire(Ctx->AdcLock, NULL);

    if (Ctx->MmioVirt == NULL) {
        WdfWaitLockRelease(Ctx->AdcLock);
        return STATUS_DEVICE_NOT_READY;
    }

    if (!Ctx->ClockEnabled) {
        Rp1AdcEnableClock(Ctx, TRUE);
    }
    if (!Ctx->ClockEnabled) {
        WdfWaitLockRelease(Ctx->AdcLock);
        return STATUS_DEVICE_NOT_READY;
    }

    AdcWrite32(Ctx, RP1_ADC_DIV_OFFSET, RP1_ADC_DIV_500KHZ_AT_50MHZ);
    AdcWrite32(Ctx, RP1_ADC_CS_OFFSET | RP1_ADC_RW_SET, RP1_ADC_CS_EN | RP1_ADC_CS_TS_EN);
    AdcWrite32(Ctx, RP1_ADC_CS_OFFSET | RP1_ADC_RW_CLR, RP1_ADC_CS_ERR_STICKY);

    status = Rp1AdcWaitReady(Ctx);
    if (!NT_SUCCESS(status)) {
        Ctx->ConversionErrors++;
        WdfWaitLockRelease(Ctx->AdcLock);
        return status;
    }

    cs = RP1_ADC_CS_EN | RP1_ADC_CS_TS_EN |
         ((Channel << RP1_ADC_CS_AINSEL_SHIFT) & RP1_ADC_CS_AINSEL_MASK) |
         RP1_ADC_CS_START_ONCE;
    AdcWrite32(Ctx, RP1_ADC_CS_OFFSET, cs);
    __dsb(_ARM64_BARRIER_SY);

    status = Rp1AdcWaitReady(Ctx);
    if (!NT_SUCCESS(status)) {
        Ctx->ConversionErrors++;
        WdfWaitLockRelease(Ctx->AdcLock);
        return status;
    }

    cs = AdcRead32(Ctx, RP1_ADC_CS_OFFSET);
    if ((cs & (RP1_ADC_CS_ERR | RP1_ADC_CS_ERR_STICKY)) != 0UL) {
        AdcWrite32(Ctx, RP1_ADC_CS_OFFSET | RP1_ADC_RW_CLR, RP1_ADC_CS_ERR_STICKY);
        Ctx->ConversionErrors++;
        WdfWaitLockRelease(Ctx->AdcLock);
        return STATUS_DEVICE_DATA_ERROR;
    }

    raw = AdcRead32(Ctx, RP1_ADC_RESULT_OFFSET) & RP1_ADC_RESULT_MASK;
    OutReading->Raw12Bit   = raw;
    OutReading->Millivolts = (raw * RP1_ADC_VREF_MV) / 4095UL;
    if (Channel == RP1_ADC_TEMP_CHANNEL) {
        OutReading->TempMilliC = Rp1AdcMillivoltsToTempMilliC(OutReading->Millivolts);
    }

    WdfWaitLockRelease(Ctx->AdcLock);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Rp1AdcEvtPrepareHardware(
    WDFDEVICE Device,
    WDFCMRESLIST ResourcesRaw,
    WDFCMRESLIST ResourcesTranslated
)
{
    UNREFERENCED_PARAMETER(ResourcesRaw);
    PRP1_ADC_CONTEXT ctx = Rp1AdcGetContext(Device);
    ULONG count = WdfCmResourceListGetCount(ResourcesTranslated);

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

    if (ctx->MmioVirt == NULL || ctx->MmioLength < RP1_ADC_MIN_WINDOW_BYTES) {
        if (ctx->MmioVirt != NULL) {
            MmUnmapIoSpace(ctx->MmioVirt, ctx->MmioLength);
            ctx->MmioVirt = NULL;
        }
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    if (ctx->ClkNotifyEntry == NULL) {
        NTSTATUS notifSt = IoRegisterPlugPlayNotification(
            EventCategoryDeviceInterfaceChange,
            PNPNOTIFY_DEVICE_INTERFACE_INCLUDE_EXISTING_INTERFACES,
            (PVOID)&GUID_DEVINTERFACE_RP1_CLK,
            WdfDriverWdmGetDriverObject(WdfDeviceGetDriver(Device)),
            Rp1AdcClkInterfaceNotification,
            ctx,
            &ctx->ClkNotifyEntry
        );
        if (!NT_SUCCESS(notifSt)) {
            KdPrintEx((DPFLTR_IHVDRIVER_ID, DPFLTR_WARNING_LEVEL,
                "RasPutWin rp1adc: IoRegisterPlugPlayNotification failed (0x%08x)\n", notifSt));
        }
    }

    KdPrintEx((DPFLTR_IHVDRIVER_ID, DPFLTR_INFO_LEVEL,
        "RasPutWin rp1adc: Mapped RP1 ADC @ 0x%llx (ClkEnabled=%u)\n",
        (ULONGLONG)ctx->MmioPhys.QuadPart, ctx->ClockEnabled));
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Rp1AdcEvtReleaseHardware(
    WDFDEVICE Device,
    WDFCMRESLIST ResourcesTranslated
)
{
    UNREFERENCED_PARAMETER(ResourcesTranslated);
    PRP1_ADC_CONTEXT ctx = Rp1AdcGetContext(Device);

    if (ctx->ClkNotifyEntry != NULL) {
        (VOID)IoUnregisterPlugPlayNotificationEx(ctx->ClkNotifyEntry);
        ctx->ClkNotifyEntry = NULL;
    }
    {
        PVOID mmioVirt;
        WDFIOTARGET clkTarget;
        WdfWaitLockAcquire(ctx->AdcLock, NULL);
        if (ctx->HasClkIf) {
            Rp1AdcEnableClock(ctx, FALSE);
            Rp1AdcDropClkIfLocked(ctx);
        }
        clkTarget = ctx->ClkTarget;
        ctx->ClkTarget = NULL;
        mmioVirt = ctx->MmioVirt;
        ctx->MmioVirt = NULL;
        WdfWaitLockRelease(ctx->AdcLock);

        if (clkTarget != NULL) {
            WdfIoTargetClose(clkTarget);
            WdfObjectDelete(clkTarget);
        }
        if (mmioVirt != NULL) {
            MmUnmapIoSpace(mmioVirt, ctx->MmioLength);
        }
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Rp1AdcEvtD0Entry(
    WDFDEVICE Device,
    WDF_POWER_DEVICE_STATE PreviousState
)
{
    UNREFERENCED_PARAMETER(PreviousState);
    PRP1_ADC_CONTEXT ctx = Rp1AdcGetContext(Device);

    if (ctx->MmioVirt == NULL) {
        return STATUS_DEVICE_NOT_READY;
    }

    /* CRITICAL: Never touch RP1 ADC MMIO registers before rp1clk has enabled CLK_ADC!
     * On cold boot, ACPI enumerates ADC0 (RP1B000A) before CLK0 (RP1B0001), and
     * accessing unclocked RP1 ADC registers stalls the RP1 bus (blocking USBXHCI!). */
    WdfWaitLockAcquire(ctx->AdcLock, NULL);
    Rp1AdcEnableClock(ctx, TRUE);
    if (ctx->ClockEnabled) {
        AdcWrite32(ctx, RP1_ADC_DIV_OFFSET, RP1_ADC_DIV_500KHZ_AT_50MHZ);
        AdcWrite32(ctx, RP1_ADC_FCS_OFFSET, 0UL);
        AdcWrite32(ctx, RP1_ADC_CS_OFFSET, RP1_ADC_CS_EN | RP1_ADC_CS_TS_EN | RP1_ADC_CS_ERR_STICKY);
        __dsb(_ARM64_BARRIER_SY);
    }
    WdfWaitLockRelease(ctx->AdcLock);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Rp1AdcEvtD0Exit(
    WDFDEVICE Device,
    WDF_POWER_DEVICE_STATE TargetState
)
{
    UNREFERENCED_PARAMETER(TargetState);
    PRP1_ADC_CONTEXT ctx = Rp1AdcGetContext(Device);

    WdfWaitLockAcquire(ctx->AdcLock, NULL);
    if (ctx->MmioVirt != NULL && ctx->ClockEnabled) {
        AdcWrite32(ctx, RP1_ADC_CS_OFFSET, 0UL);
        __dsb(_ARM64_BARRIER_SY);
    }
    Rp1AdcEnableClock(ctx, FALSE);
    WdfWaitLockRelease(ctx->AdcLock);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
VOID
Rp1AdcEvtIoDeviceControl(
    WDFQUEUE Queue,
    WDFREQUEST Request,
    size_t OutputBufferLength,
    size_t InputBufferLength,
    ULONG IoControlCode
)
{
    PRP1_ADC_CONTEXT ctx = Rp1AdcGetContext(WdfIoQueueGetDevice(Queue));
    NTSTATUS status = STATUS_INVALID_DEVICE_REQUEST;
    ULONG_PTR bytesReturned = 0;

    switch (IoControlCode) {
    case IOCTL_RP1_ADC_GET_SUMMARY: {
        PRP1_ADC_SUMMARY sum = NULL;
        if (OutputBufferLength < sizeof(RP1_ADC_SUMMARY)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(RP1_ADC_SUMMARY), (PVOID *)&sum, NULL);
        if (NT_SUCCESS(status)) {
            RtlZeroMemory(sum, sizeof(*sum));
            for (ULONG ch = 0; ch < RP1_ADC_NUM_CHANNELS; ch++) {
                RP1_ADC_CHANNEL_READING rd;
                NTSTATUS chSt = Rp1AdcSampleChannel(ctx, ch, &rd);
                if (!NT_SUCCESS(chSt)) {
                    status = chSt;
                    break;
                }
                sum->RawChannel[ch] = (USHORT)rd.Raw12Bit;
                sum->ChannelMv[ch]  = (USHORT)rd.Millivolts;
                if (ch == RP1_ADC_TEMP_CHANNEL) {
                    sum->TempMilliC = rd.TempMilliC;
                }
            }
            if (NT_SUCCESS(status)) {
                WdfWaitLockAcquire(ctx->AdcLock, NULL);
                if (ctx->MmioVirt == NULL || !ctx->ClockEnabled) {
                    WdfWaitLockRelease(ctx->AdcLock);
                    status = STATUS_DEVICE_NOT_READY;
                } else {
                    sum->CsReg            = AdcRead32(ctx, RP1_ADC_CS_OFFSET);
                    sum->DivReg           = AdcRead32(ctx, RP1_ADC_DIV_OFFSET);
                    sum->ClockEnabled     = 1UL;
                    sum->ConversionErrors = ctx->ConversionErrors;
                    bytesReturned         = sizeof(RP1_ADC_SUMMARY);
                    WdfWaitLockRelease(ctx->AdcLock);
                }
            }
        }
        break;
    }

    case IOCTL_RP1_ADC_READ_CHANNEL: {
        PULONG chIn = NULL;
        PRP1_ADC_CHANNEL_READING outRd = NULL;

        if (InputBufferLength < sizeof(ULONG) || OutputBufferLength < sizeof(RP1_ADC_CHANNEL_READING)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        status = WdfRequestRetrieveInputBuffer(Request, sizeof(ULONG), (PVOID *)&chIn, NULL);
        if (!NT_SUCCESS(status)) {
            break;
        }
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(RP1_ADC_CHANNEL_READING), (PVOID *)&outRd, NULL);
        if (NT_SUCCESS(status)) {
            status = Rp1AdcSampleChannel(ctx, *chIn, outRd);
            if (NT_SUCCESS(status)) {
                bytesReturned = sizeof(RP1_ADC_CHANNEL_READING);
            }
        }
        break;
    }

    default:
        status = STATUS_INVALID_DEVICE_REQUEST;
        break;
    }

    WdfRequestCompleteWithInformation(Request, status, bytesReturned);
}

_Use_decl_annotations_
NTSTATUS
Rp1AdcEvtDeviceAdd(
    WDFDRIVER Driver,
    PWDFDEVICE_INIT DeviceInit
)
{
    UNREFERENCED_PARAMETER(Driver);
    NTSTATUS status;
    WDF_PNPPOWER_EVENT_CALLBACKS pnpCallbacks;
    WDF_OBJECT_ATTRIBUTES attrs;
    WDFDEVICE device;
    PRP1_ADC_CONTEXT ctx;
    WDF_IO_QUEUE_CONFIG queueConfig;
    UNICODE_STRING symLink;

    WdfDeviceInitSetDeviceType(DeviceInit, FILE_DEVICE_RASPUTWIN_RP1ADC);
    WdfDeviceInitSetIoType(DeviceInit, WdfDeviceIoBuffered);
    WdfDeviceInitSetExclusive(DeviceInit, FALSE);
    WdfDeviceInitSetCharacteristics(DeviceInit, FILE_AUTOGENERATED_DEVICE_NAME, FALSE);
    status = WdfDeviceInitAssignSDDLString(DeviceInit, &SDDL_DEVOBJ_SYS_ALL_ADM_ALL);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnpCallbacks);
    pnpCallbacks.EvtDevicePrepareHardware = Rp1AdcEvtPrepareHardware;
    pnpCallbacks.EvtDeviceReleaseHardware = Rp1AdcEvtReleaseHardware;
    pnpCallbacks.EvtDeviceD0Entry         = Rp1AdcEvtD0Entry;
    pnpCallbacks.EvtDeviceD0Exit          = Rp1AdcEvtD0Exit;
    WdfDeviceInitSetPnpPowerEventCallbacks(DeviceInit, &pnpCallbacks);

    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, RP1_ADC_CONTEXT);
    status = WdfDeviceCreate(&DeviceInit, &attrs, &device);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    ctx = Rp1AdcGetContext(device);
    ctx->Device = device;

    {
        WDF_OBJECT_ATTRIBUTES lockAttrs;
        WDF_OBJECT_ATTRIBUTES_INIT(&lockAttrs);
        lockAttrs.ParentObject = device;
        status = WdfWaitLockCreate(&lockAttrs, &ctx->AdcLock);
        if (!NT_SUCCESS(status)) {
            return status;
        }
    }

    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&queueConfig, WdfIoQueueDispatchSequential);
    queueConfig.EvtIoDeviceControl = Rp1AdcEvtIoDeviceControl;
    status = WdfIoQueueCreate(device, &queueConfig, WDF_NO_OBJECT_ATTRIBUTES, WDF_NO_HANDLE);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    status = WdfDeviceCreateDeviceInterface(device, &GUID_DEVINTERFACE_RP1_ADC, NULL);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    RtlInitUnicodeString(&symLink, RP1_ADC_SYMLINK_KERNEL);
    status = WdfDeviceCreateSymbolicLink(device, &symLink);
    if (!NT_SUCCESS(status)) {
        return status;
    }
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
    WDF_DRIVER_CONFIG_INIT(&config, Rp1AdcEvtDeviceAdd);
    return WdfDriverCreate(DriverObject, RegistryPath, WDF_NO_OBJECT_ATTRIBUTES, &config, WDF_NO_HANDLE);
}
