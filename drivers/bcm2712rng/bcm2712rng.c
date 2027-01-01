/*
 * RasPutWin - BCM2712 iproc-rng200 True Hardware RNG Driver (bcm2712rng.sys)
 *
 * Matches: ACPI\VEN_BRCM&DEV_2718, ACPI\BRCM2718
 * Drives the Broadcom BCM2712 RNG200 hardware block (0x107d208000), exposing
 * \\.\Bcm2712Rng and GUID_DEVINTERFACE_BCM2712_RNG for hardware entropy reads
 * (both ReadFile and IOCTL_BCM2712_RNG_READ) and diagnostics.
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 */

#include <ntddk.h>
#include <wdf.h>
#include <wdmsec.h>
#include <intrin.h>
#include "../include/rasputwin_hw.h"

#define RNG_CTRL_OFFSET                     0x00UL
#define RNG_CTRL_RBGEN_MASK                 0x00001FFFUL
#define RNG_CTRL_RBGEN_ENABLE               0x00000001UL

#define RNG_SOFT_RESET_OFFSET               0x04UL
#define RNG_RBG_SOFT_RESET_OFFSET           0x08UL
#define RNG_SOFT_RESET_BIT                  0x00000001UL

#define RNG_TOTAL_BIT_COUNT_OFFSET          0x0CUL
#define RNG_TOTAL_BIT_COUNT_THRESH_OFFSET   0x10UL
#define RNG_DEFAULT_WARMUP_BITS             0x00040000UL

#define RNG_INT_STATUS_OFFSET               0x18UL
#define RNG_INT_STATUS_MASTER_FAIL_LOCKOUT  (1UL << 31)
#define RNG_INT_STATUS_NIST_FAIL            (1UL << 5)

#define RNG_FIFO_DATA_OFFSET                0x20UL
#define RNG_FIFO_COUNT_OFFSET               0x24UL
#define RNG_FIFO_COUNT_MASK                 0x000000FFUL

#define RNG_MIN_WINDOW_BYTES                0x28UL
#define RNG_MAX_IOCTL_READ_BYTES            4096UL
#define RNG_FIFO_POLL_MAX_US                50000UL

typedef struct _BCM2712_RNG_CONTEXT {
    PHYSICAL_ADDRESS MmioPhys;
    PVOID            MmioVirt;
    SIZE_T           MmioLength;
    WDFWAITLOCK      IoLock;
    ULONGLONG        BytesGenerated;
    ULONG            WarmupResets;
} BCM2712_RNG_CONTEXT, *PBCM2712_RNG_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(BCM2712_RNG_CONTEXT, Bcm2712RngGetContext);

DRIVER_INITIALIZE DriverEntry;
EVT_WDF_DRIVER_DEVICE_ADD Bcm2712RngEvtDeviceAdd;
EVT_WDF_DEVICE_PREPARE_HARDWARE Bcm2712RngEvtPrepareHardware;
EVT_WDF_DEVICE_RELEASE_HARDWARE Bcm2712RngEvtReleaseHardware;
EVT_WDF_DEVICE_D0_ENTRY Bcm2712RngEvtD0Entry;
EVT_WDF_DEVICE_D0_EXIT Bcm2712RngEvtD0Exit;
EVT_WDF_IO_QUEUE_IO_READ Bcm2712RngEvtIoRead;
EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL Bcm2712RngEvtIoDeviceControl;

static __forceinline ULONG
RngRead32(_In_ PBCM2712_RNG_CONTEXT Ctx, _In_ ULONG Offset)
{
    return READ_REGISTER_ULONG((volatile ULONG *)((PUCHAR)Ctx->MmioVirt + Offset));
}

static __forceinline VOID
RngWrite32(_In_ PBCM2712_RNG_CONTEXT Ctx, _In_ ULONG Offset, _In_ ULONG Value)
{
    WRITE_REGISTER_ULONG((volatile ULONG *)((PUCHAR)Ctx->MmioVirt + Offset), Value);
}

static VOID
Bcm2712RngResetAndEnable(_In_ PBCM2712_RNG_CONTEXT Ctx)
{
    ULONG val;

    /* Disable RBGEN first per Broadcom iproc-rng200 restart sequence */
    val = RngRead32(Ctx, RNG_CTRL_OFFSET);
    RngWrite32(Ctx, RNG_CTRL_OFFSET, val & ~RNG_CTRL_RBGEN_MASK);
    __dsb(_ARM64_BARRIER_SY);

    /* Clear all pending status flags and pulse soft reset cleanly */
    RngWrite32(Ctx, RNG_INT_STATUS_OFFSET, 0xFFFFFFFFUL);
    RngWrite32(Ctx, RNG_RBG_SOFT_RESET_OFFSET, RNG_SOFT_RESET_BIT);
    RngWrite32(Ctx, RNG_SOFT_RESET_OFFSET, RNG_SOFT_RESET_BIT);
    __dsb(_ARM64_BARRIER_SY);
    KeStallExecutionProcessor(2);

    RngWrite32(Ctx, RNG_SOFT_RESET_OFFSET, 0UL);
    RngWrite32(Ctx, RNG_RBG_SOFT_RESET_OFFSET, 0UL);
    RngWrite32(Ctx, RNG_INT_STATUS_OFFSET, 0xFFFFFFFFUL);

    val = RngRead32(Ctx, RNG_TOTAL_BIT_COUNT_THRESH_OFFSET);
    if (val == 0UL) {
        RngWrite32(Ctx, RNG_TOTAL_BIT_COUNT_THRESH_OFFSET, RNG_DEFAULT_WARMUP_BITS);
    }

    val = RngRead32(Ctx, RNG_CTRL_OFFSET);
    val = (val & ~RNG_CTRL_RBGEN_MASK) | RNG_CTRL_RBGEN_ENABLE;
    RngWrite32(Ctx, RNG_CTRL_OFFSET, val);
    __dsb(_ARM64_BARRIER_SY);
}

static NTSTATUS
Bcm2712RngWaitWord(_In_ PBCM2712_RNG_CONTEXT Ctx, _Out_ PULONG WordOut)
{
    for (ULONG poll = 0; poll < 64UL + 50UL; poll++) {
        ULONG status = RngRead32(Ctx, RNG_INT_STATUS_OFFSET);
        if ((status & (RNG_INT_STATUS_MASTER_FAIL_LOCKOUT | RNG_INT_STATUS_NIST_FAIL)) != 0UL) {
            Ctx->WarmupResets++;
            Bcm2712RngResetAndEnable(Ctx);
        }

        if ((RngRead32(Ctx, RNG_FIFO_COUNT_OFFSET) & RNG_FIFO_COUNT_MASK) > 0UL) {
            *WordOut = RngRead32(Ctx, RNG_FIFO_DATA_OFFSET);
            return STATUS_SUCCESS;
        }

        if (poll < 64UL) {
            KeStallExecutionProcessor(1);
        } else {
            LARGE_INTEGER delay;
            delay.QuadPart = -10000LL; /* 1 ms sleep during post-reset 262k-bit warm-up */
            (VOID)KeDelayExecutionThread(KernelMode, FALSE, &delay);
        }
    }

    *WordOut = 0;
    return STATUS_IO_TIMEOUT;
}

static NTSTATUS
Bcm2712RngReadBytes(
    _In_ PBCM2712_RNG_CONTEXT Ctx,
    _Out_writes_bytes_(Length) PUCHAR Buffer,
    _In_ ULONG Length
)
{
    NTSTATUS status = STATUS_SUCCESS;
    ULONG offset = 0;

    WdfWaitLockAcquire(Ctx->IoLock, NULL);

    if (Ctx->MmioVirt == NULL) {
        WdfWaitLockRelease(Ctx->IoLock);
        return STATUS_DEVICE_NOT_READY;
    }

    /* Ensure RBGEN is active in case firmware turned it off prior to handoff */
    if ((RngRead32(Ctx, RNG_CTRL_OFFSET) & RNG_CTRL_RBGEN_MASK) == 0UL) {
        Bcm2712RngResetAndEnable(Ctx);
    }

    while (offset < Length) {
        ULONG word = 0;
        ULONG rem = Length - offset;
        ULONG chunk = (rem < sizeof(ULONG)) ? rem : (ULONG)sizeof(ULONG);
        ULONG b;

        status = Bcm2712RngWaitWord(Ctx, &word);
        if (!NT_SUCCESS(status)) {
            break;
        }

        for (b = 0; b < chunk && offset < Length; b++) {
            Buffer[offset++] = (UCHAR)((word >> (b * 8UL)) & 0xFFUL);
        }
        RtlSecureZeroMemory(&word, sizeof(word));
    }

    Ctx->BytesGenerated += offset;
    WdfWaitLockRelease(Ctx->IoLock);
    return (offset == Length) ? STATUS_SUCCESS : status;
}

_Use_decl_annotations_
NTSTATUS
Bcm2712RngEvtPrepareHardware(
    WDFDEVICE Device,
    WDFCMRESLIST ResourcesRaw,
    WDFCMRESLIST ResourcesTranslated
)
{
    UNREFERENCED_PARAMETER(ResourcesRaw);
    PBCM2712_RNG_CONTEXT ctx = Bcm2712RngGetContext(Device);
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

    if (ctx->MmioVirt == NULL || ctx->MmioLength < RNG_MIN_WINDOW_BYTES) {
        if (ctx->MmioVirt != NULL) {
            MmUnmapIoSpace(ctx->MmioVirt, ctx->MmioLength);
            ctx->MmioVirt = NULL;
        }
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    KdPrintEx((DPFLTR_IHVDRIVER_ID, DPFLTR_INFO_LEVEL,
        "RasPutWin bcm2712rng: Mapped RNG200 @ 0x%llx (len=0x%Ix)\n",
        (ULONGLONG)ctx->MmioPhys.QuadPart, ctx->MmioLength));
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Bcm2712RngEvtReleaseHardware(
    WDFDEVICE Device,
    WDFCMRESLIST ResourcesTranslated
)
{
    UNREFERENCED_PARAMETER(ResourcesTranslated);
    PBCM2712_RNG_CONTEXT ctx = Bcm2712RngGetContext(Device);

    {
        PVOID virt;
        WdfWaitLockAcquire(ctx->IoLock, NULL);
        virt = ctx->MmioVirt;
        ctx->MmioVirt = NULL;
        WdfWaitLockRelease(ctx->IoLock);
        if (virt != NULL) {
            MmUnmapIoSpace(virt, ctx->MmioLength);
        }
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Bcm2712RngEvtD0Entry(
    WDFDEVICE Device,
    WDF_POWER_DEVICE_STATE PreviousState
)
{
    UNREFERENCED_PARAMETER(PreviousState);
    PBCM2712_RNG_CONTEXT ctx = Bcm2712RngGetContext(Device);

    WdfWaitLockAcquire(ctx->IoLock, NULL);
    if (ctx->MmioVirt == NULL) {
        WdfWaitLockRelease(ctx->IoLock);
        return STATUS_DEVICE_NOT_READY;
    }
    Bcm2712RngResetAndEnable(ctx);
    WdfWaitLockRelease(ctx->IoLock);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Bcm2712RngEvtD0Exit(
    WDFDEVICE Device,
    WDF_POWER_DEVICE_STATE TargetState
)
{
    UNREFERENCED_PARAMETER(TargetState);
    PBCM2712_RNG_CONTEXT ctx = Bcm2712RngGetContext(Device);

    WdfWaitLockAcquire(ctx->IoLock, NULL);
    if (ctx->MmioVirt != NULL) {
        ULONG val = RngRead32(ctx, RNG_CTRL_OFFSET);
        val &= ~RNG_CTRL_RBGEN_MASK;
        RngWrite32(ctx, RNG_CTRL_OFFSET, val);
        __dsb(_ARM64_BARRIER_SY);
    }
    WdfWaitLockRelease(ctx->IoLock);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
VOID
Bcm2712RngEvtIoRead(
    WDFQUEUE Queue,
    WDFREQUEST Request,
    size_t Length
)
{
    PBCM2712_RNG_CONTEXT ctx = Bcm2712RngGetContext(WdfIoQueueGetDevice(Queue));
    NTSTATUS status;
    PUCHAR outBuf = NULL;
    ULONG toRead;

    if (Length == 0 || Length > RNG_MAX_IOCTL_READ_BYTES) {
        WdfRequestComplete(Request, STATUS_INVALID_PARAMETER);
        return;
    }

    toRead = (ULONG)Length;
    status = WdfRequestRetrieveOutputBuffer(Request, toRead, (PVOID *)&outBuf, NULL);
    if (!NT_SUCCESS(status)) {
        WdfRequestComplete(Request, status);
        return;
    }

    status = Bcm2712RngReadBytes(ctx, outBuf, toRead);
    WdfRequestCompleteWithInformation(Request, status, NT_SUCCESS(status) ? toRead : 0);
}

_Use_decl_annotations_
VOID
Bcm2712RngEvtIoDeviceControl(
    WDFQUEUE Queue,
    WDFREQUEST Request,
    size_t OutputBufferLength,
    size_t InputBufferLength,
    ULONG IoControlCode
)
{
    UNREFERENCED_PARAMETER(InputBufferLength);
    PBCM2712_RNG_CONTEXT ctx = Bcm2712RngGetContext(WdfIoQueueGetDevice(Queue));
    NTSTATUS status = STATUS_INVALID_DEVICE_REQUEST;
    ULONG_PTR bytesReturned = 0;

    switch (IoControlCode) {
    case IOCTL_BCM2712_RNG_GET_DIAG: {
        PBCM2712_RNG_DIAG diag = NULL;
        ULONG sampleWord = 0;

        if (OutputBufferLength < sizeof(BCM2712_RNG_DIAG)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(BCM2712_RNG_DIAG), (PVOID *)&diag, NULL);
        if (NT_SUCCESS(status)) {
            NTSTATUS sampleStatus = Bcm2712RngReadBytes(ctx, (PUCHAR)&sampleWord, sizeof(sampleWord));
            RtlZeroMemory(diag, sizeof(*diag));
            if (NT_SUCCESS(sampleStatus)) {
                WdfWaitLockAcquire(ctx->IoLock, NULL);
                if (ctx->MmioVirt != NULL) {
                    diag->Ctrl             = RngRead32(ctx, RNG_CTRL_OFFSET);
                    diag->FifoCount        = RngRead32(ctx, RNG_FIFO_COUNT_OFFSET) & RNG_FIFO_COUNT_MASK;
                    diag->TotalWarmUpCount = RngRead32(ctx, RNG_TOTAL_BIT_COUNT_OFFSET);
                    diag->IntStatus        = RngRead32(ctx, RNG_INT_STATUS_OFFSET);
                    diag->BytesGenerated   = ctx->BytesGenerated;
                    diag->WarmupResets     = ctx->WarmupResets;
                    diag->SampleWord       = sampleWord;
                    bytesReturned          = sizeof(BCM2712_RNG_DIAG);
                } else {
                    sampleStatus = STATUS_DEVICE_NOT_READY;
                }
                WdfWaitLockRelease(ctx->IoLock);
            }
            RtlSecureZeroMemory(&sampleWord, sizeof(sampleWord));
            status = sampleStatus;
        }
        break;
    }

    case IOCTL_BCM2712_RNG_READ: {
        PUCHAR outBuf = NULL;
        ULONG toRead;

        if (OutputBufferLength == 0 || OutputBufferLength > RNG_MAX_IOCTL_READ_BYTES) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }
        toRead = (ULONG)OutputBufferLength;
        status = WdfRequestRetrieveOutputBuffer(Request, toRead, (PVOID *)&outBuf, NULL);
        if (NT_SUCCESS(status)) {
            status = Bcm2712RngReadBytes(ctx, outBuf, toRead);
            if (NT_SUCCESS(status)) {
                bytesReturned = toRead;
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
Bcm2712RngEvtDeviceAdd(
    WDFDRIVER Driver,
    PWDFDEVICE_INIT DeviceInit
)
{
    UNREFERENCED_PARAMETER(Driver);
    NTSTATUS status;
    WDF_PNPPOWER_EVENT_CALLBACKS pnpCallbacks;
    WDF_OBJECT_ATTRIBUTES attrs;
    WDFDEVICE device;
    PBCM2712_RNG_CONTEXT ctx;
    WDF_IO_QUEUE_CONFIG queueConfig;
    UNICODE_STRING symLink;

    WdfDeviceInitSetDeviceType(DeviceInit, FILE_DEVICE_RASPUTWIN_BCMRNG);
    WdfDeviceInitSetIoType(DeviceInit, WdfDeviceIoBuffered);
    WdfDeviceInitSetExclusive(DeviceInit, FALSE);
    WdfDeviceInitSetCharacteristics(DeviceInit, FILE_AUTOGENERATED_DEVICE_NAME, FALSE);
    status = WdfDeviceInitAssignSDDLString(DeviceInit, &SDDL_DEVOBJ_SYS_ALL_ADM_ALL);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnpCallbacks);
    pnpCallbacks.EvtDevicePrepareHardware = Bcm2712RngEvtPrepareHardware;
    pnpCallbacks.EvtDeviceReleaseHardware = Bcm2712RngEvtReleaseHardware;
    pnpCallbacks.EvtDeviceD0Entry         = Bcm2712RngEvtD0Entry;
    pnpCallbacks.EvtDeviceD0Exit          = Bcm2712RngEvtD0Exit;
    WdfDeviceInitSetPnpPowerEventCallbacks(DeviceInit, &pnpCallbacks);

    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, BCM2712_RNG_CONTEXT);
    status = WdfDeviceCreate(&DeviceInit, &attrs, &device);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    ctx = Bcm2712RngGetContext(device);

    {
        WDF_OBJECT_ATTRIBUTES lockAttrs;
        WDF_OBJECT_ATTRIBUTES_INIT(&lockAttrs);
        lockAttrs.ParentObject = device;
        status = WdfWaitLockCreate(&lockAttrs, &ctx->IoLock);
        if (!NT_SUCCESS(status)) {
            return status;
        }
    }

    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&queueConfig, WdfIoQueueDispatchSequential);
    queueConfig.EvtIoRead          = Bcm2712RngEvtIoRead;
    queueConfig.EvtIoDeviceControl = Bcm2712RngEvtIoDeviceControl;
    status = WdfIoQueueCreate(device, &queueConfig, WDF_NO_OBJECT_ATTRIBUTES, WDF_NO_HANDLE);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    status = WdfDeviceCreateDeviceInterface(device, &GUID_DEVINTERFACE_BCM2712_RNG, NULL);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    RtlInitUnicodeString(&symLink, BCM2712_RNG_SYMLINK_KERNEL);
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
    WDF_DRIVER_CONFIG_INIT(&config, Bcm2712RngEvtDeviceAdd);
    return WdfDriverCreate(DriverObject, RegistryPath, WDF_NO_OBJECT_ATTRIBUTES, &config, WDF_NO_HANDLE);
}
