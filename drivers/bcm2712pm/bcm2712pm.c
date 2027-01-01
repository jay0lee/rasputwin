/*
 * RasPutWin - BCM2712 Power Management & Hardware Watchdog Driver (bcm2712pm.sys)
 *
 * Matches: ACPI\VEN_BRCM&DEV_2719, ACPI\BRCM2719
 * Drives the BCM2712 PM block (0x107d200000), exposes boot-time PM_RSTS reset reason
 * and boot partition index via \\.\Bcm2712Pm, and implements explicit opt-in
 * watchdog timer control (disarmed by default per RasPutWin ISO-parity rules).
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 */

#include <ntddk.h>
#include <wdf.h>
#include <wdmsec.h>
#include <intrin.h>
#include "../include/rasputwin_hw.h"

#define PM_RSTC_OFFSET                  0x1CUL
#define PM_RSTS_OFFSET                  0x20UL
#define PM_WDOG_OFFSET                  0x24UL

#define PM_PASSWORD                     0x5A000000UL
#define PM_WDOG_TIME_SET                0x000FFFFFUL
#define PM_WDOG_TICKS_PER_SEC           65536ULL

#define PM_RSTC_WRCFG_CLR               0xFFFFFFCFUL
#define PM_RSTC_WRCFG_FULL_RESET        0x00000020UL
#define PM_RSTC_RESET                   0x00000102UL

#define PM_RSTS_HADWRH_SET              0x00000040UL
#define PM_RSTS_HADWRF_SET              0x00000020UL
#define PM_RSTS_HADWRQ_SET              0x00000010UL

#define PM_MIN_WINDOW_BYTES             0x28UL
#define PM_WDOG_MIN_TIMEOUT_MS          1000UL
#define PM_WDOG_MAX_TIMEOUT_MS          15000UL

typedef struct _BCM2712_PM_CONTEXT {
    PHYSICAL_ADDRESS MmioPhys;
    PVOID            MmioVirt;
    SIZE_T           MmioLength;
    WDFSPINLOCK      RegLock;
    ULONG            BootRsts;
    ULONG            ConfiguredTimeoutMs;
    BOOLEAN          WatchdogRunning;
} BCM2712_PM_CONTEXT, *PBCM2712_PM_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(BCM2712_PM_CONTEXT, Bcm2712PmGetContext);

DRIVER_INITIALIZE DriverEntry;
EVT_WDF_DRIVER_DEVICE_ADD Bcm2712PmEvtDeviceAdd;
EVT_WDF_DEVICE_PREPARE_HARDWARE Bcm2712PmEvtPrepareHardware;
EVT_WDF_DEVICE_RELEASE_HARDWARE Bcm2712PmEvtReleaseHardware;
EVT_WDF_DEVICE_D0_EXIT Bcm2712PmEvtD0Exit;
EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL Bcm2712PmEvtIoDeviceControl;

static __forceinline ULONG
PmRead32(_In_ PBCM2712_PM_CONTEXT Ctx, _In_ ULONG Offset)
{
    return READ_REGISTER_ULONG((volatile ULONG *)((PUCHAR)Ctx->MmioVirt + Offset));
}

static __forceinline VOID
PmWrite32(_In_ PBCM2712_PM_CONTEXT Ctx, _In_ ULONG Offset, _In_ ULONG Value)
{
    WRITE_REGISTER_ULONG((volatile ULONG *)((PUCHAR)Ctx->MmioVirt + Offset), PM_PASSWORD | Value);
}

static ULONG
Bcm2712PmDecodeBootPartition(_In_ ULONG Rsts)
{
    /* bcm2835_wdt partition encoding spreads bits across even bit positions 1..11 */
    ULONG part = 0;
    part |= ((Rsts & 0x002UL) >> 1);
    part |= ((Rsts & 0x008UL) >> 2);
    part |= ((Rsts & 0x020UL) >> 3);
    part |= ((Rsts & 0x080UL) >> 4);
    part |= ((Rsts & 0x200UL) >> 5);
    part |= ((Rsts & 0x800UL) >> 6);
    return part;
}

static VOID
Bcm2712PmArmWatchdogLocked(_In_ PBCM2712_PM_CONTEXT Ctx, _In_ ULONG TimeoutMs)
{
    ULONG ticks = (ULONG)(((ULONGLONG)TimeoutMs * PM_WDOG_TICKS_PER_SEC + 999ULL) / 1000ULL);
    ULONG rstc = PmRead32(Ctx, PM_RSTC_OFFSET);

    if (ticks > PM_WDOG_TIME_SET) {
        ticks = PM_WDOG_TIME_SET;
    }

    rstc = (rstc & PM_RSTC_WRCFG_CLR) | PM_RSTC_WRCFG_FULL_RESET;
    PmWrite32(Ctx, PM_WDOG_OFFSET, ticks & PM_WDOG_TIME_SET);
    PmWrite32(Ctx, PM_RSTC_OFFSET, rstc);
    __dsb(_ARM64_BARRIER_SY);
    Ctx->ConfiguredTimeoutMs = TimeoutMs;
    Ctx->WatchdogRunning = TRUE;
}

static VOID
Bcm2712PmStopWatchdogLocked(_In_ PBCM2712_PM_CONTEXT Ctx)
{
    PmWrite32(Ctx, PM_RSTC_OFFSET, PM_RSTC_RESET);
    __dsb(_ARM64_BARRIER_SY);
    Ctx->WatchdogRunning = FALSE;
}

_Use_decl_annotations_
NTSTATUS
Bcm2712PmEvtPrepareHardware(
    WDFDEVICE Device,
    WDFCMRESLIST ResourcesRaw,
    WDFCMRESLIST ResourcesTranslated
)
{
    UNREFERENCED_PARAMETER(ResourcesRaw);
    PBCM2712_PM_CONTEXT ctx = Bcm2712PmGetContext(Device);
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

    if (ctx->MmioVirt == NULL || ctx->MmioLength < PM_MIN_WINDOW_BYTES) {
        if (ctx->MmioVirt != NULL) {
            MmUnmapIoSpace(ctx->MmioVirt, ctx->MmioLength);
            ctx->MmioVirt = NULL;
        }
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    /* Snapshot boot RSTS and keep watchdog disarmed unless explicitly started via IOCTL */
    ctx->BootRsts = PmRead32(ctx, PM_RSTS_OFFSET);
    ctx->WatchdogRunning = FALSE;
    ctx->ConfiguredTimeoutMs = 0;

    KdPrintEx((DPFLTR_IHVDRIVER_ID, DPFLTR_INFO_LEVEL,
        "RasPutWin bcm2712pm: Mapped PM @ 0x%llx (RSTS=0x%08x Part=%u)\n",
        (ULONGLONG)ctx->MmioPhys.QuadPart, ctx->BootRsts, Bcm2712PmDecodeBootPartition(ctx->BootRsts)));
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Bcm2712PmEvtReleaseHardware(
    WDFDEVICE Device,
    WDFCMRESLIST ResourcesTranslated
)
{
    UNREFERENCED_PARAMETER(ResourcesTranslated);
    PBCM2712_PM_CONTEXT ctx = Bcm2712PmGetContext(Device);

    {
        PVOID virt;
        WdfSpinLockAcquire(ctx->RegLock);
        virt = ctx->MmioVirt;
        if (virt != NULL && ctx->WatchdogRunning) {
            Bcm2712PmStopWatchdogLocked(ctx);
        }
        ctx->MmioVirt = NULL;
        WdfSpinLockRelease(ctx->RegLock);
        if (virt != NULL) {
            MmUnmapIoSpace(virt, ctx->MmioLength);
        }
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Bcm2712PmEvtD0Exit(
    WDFDEVICE Device,
    WDF_POWER_DEVICE_STATE TargetState
)
{
    UNREFERENCED_PARAMETER(TargetState);
    PBCM2712_PM_CONTEXT ctx = Bcm2712PmGetContext(Device);

    WdfSpinLockAcquire(ctx->RegLock);
    if (ctx->MmioVirt != NULL && ctx->WatchdogRunning) {
        Bcm2712PmStopWatchdogLocked(ctx);
    }
    WdfSpinLockRelease(ctx->RegLock);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
VOID
Bcm2712PmEvtIoDeviceControl(
    WDFQUEUE Queue,
    WDFREQUEST Request,
    size_t OutputBufferLength,
    size_t InputBufferLength,
    ULONG IoControlCode
)
{
    PBCM2712_PM_CONTEXT ctx = Bcm2712PmGetContext(WdfIoQueueGetDevice(Queue));
    NTSTATUS status = STATUS_INVALID_DEVICE_REQUEST;
    ULONG_PTR bytesReturned = 0;

    if (ctx->MmioVirt == NULL) {
        WdfRequestComplete(Request, STATUS_DEVICE_NOT_READY);
        return;
    }

    switch (IoControlCode) {
    case IOCTL_BCM2712_PM_GET_INFO: {
        PBCM2712_PM_INFO info = NULL;
        if (OutputBufferLength < sizeof(BCM2712_PM_INFO)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(BCM2712_PM_INFO), (PVOID *)&info, NULL);
        if (NT_SUCCESS(status)) {
            ULONG wdogTicks;
            RtlZeroMemory(info, sizeof(*info));
            WdfSpinLockAcquire(ctx->RegLock);
            if (ctx->MmioVirt == NULL) {
                WdfSpinLockRelease(ctx->RegLock);
                status = STATUS_DEVICE_NOT_READY;
                break;
            }
            info->Rstc = PmRead32(ctx, PM_RSTC_OFFSET);
            info->Rsts = ctx->BootRsts;
            info->WdogRaw = PmRead32(ctx, PM_WDOG_OFFSET);
            info->BootPartition = Bcm2712PmDecodeBootPartition(ctx->BootRsts);
            info->WasWatchdogReset = ((ctx->BootRsts & (PM_RSTS_HADWRH_SET | PM_RSTS_HADWRF_SET | PM_RSTS_HADWRQ_SET)) != 0UL) ? 1UL : 0UL;
            info->WatchdogRunning = ctx->WatchdogRunning ? 1UL : 0UL;
            wdogTicks = info->WdogRaw & PM_WDOG_TIME_SET;
            info->TimeoutMsRemaining = (ULONG)(((ULONGLONG)wdogTicks * 1000ULL) / PM_WDOG_TICKS_PER_SEC);
            info->ConfiguredTimeoutMs = ctx->ConfiguredTimeoutMs;
            WdfSpinLockRelease(ctx->RegLock);
            bytesReturned = sizeof(BCM2712_PM_INFO);
        }
        break;
    }

    case IOCTL_BCM2712_PM_WDOG_START: {
        PULONG timeoutIn = NULL;
        ULONG timeoutMs;
        if (InputBufferLength < sizeof(ULONG)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        status = WdfRequestRetrieveInputBuffer(Request, sizeof(ULONG), (PVOID *)&timeoutIn, NULL);
        if (NT_SUCCESS(status)) {
            timeoutMs = *timeoutIn;
            if (timeoutMs < PM_WDOG_MIN_TIMEOUT_MS) {
                timeoutMs = PM_WDOG_MIN_TIMEOUT_MS;
            } else if (timeoutMs > PM_WDOG_MAX_TIMEOUT_MS) {
                timeoutMs = PM_WDOG_MAX_TIMEOUT_MS;
            }
            WdfSpinLockAcquire(ctx->RegLock);
            if (ctx->MmioVirt == NULL) {
                status = STATUS_DEVICE_NOT_READY;
            } else {
                Bcm2712PmArmWatchdogLocked(ctx, timeoutMs);
            }
            WdfSpinLockRelease(ctx->RegLock);
        }
        break;
    }

    case IOCTL_BCM2712_PM_WDOG_PET:
        WdfSpinLockAcquire(ctx->RegLock);
        if (ctx->MmioVirt == NULL) {
            status = STATUS_DEVICE_NOT_READY;
        } else if (ctx->WatchdogRunning && ctx->ConfiguredTimeoutMs >= PM_WDOG_MIN_TIMEOUT_MS) {
            Bcm2712PmArmWatchdogLocked(ctx, ctx->ConfiguredTimeoutMs);
            status = STATUS_SUCCESS;
        } else {
            status = STATUS_INVALID_DEVICE_STATE;
        }
        WdfSpinLockRelease(ctx->RegLock);
        break;

    case IOCTL_BCM2712_PM_WDOG_STOP:
        WdfSpinLockAcquire(ctx->RegLock);
        if (ctx->MmioVirt == NULL) {
            status = STATUS_DEVICE_NOT_READY;
        } else {
            Bcm2712PmStopWatchdogLocked(ctx);
            status = STATUS_SUCCESS;
        }
        WdfSpinLockRelease(ctx->RegLock);
        break;

    default:
        status = STATUS_INVALID_DEVICE_REQUEST;
        break;
    }

    WdfRequestCompleteWithInformation(Request, status, bytesReturned);
}

_Use_decl_annotations_
NTSTATUS
Bcm2712PmEvtDeviceAdd(
    WDFDRIVER Driver,
    PWDFDEVICE_INIT DeviceInit
)
{
    UNREFERENCED_PARAMETER(Driver);
    NTSTATUS status;
    WDF_PNPPOWER_EVENT_CALLBACKS pnpCallbacks;
    WDF_OBJECT_ATTRIBUTES attrs;
    WDFDEVICE device;
    PBCM2712_PM_CONTEXT ctx;
    WDF_IO_QUEUE_CONFIG queueConfig;
    UNICODE_STRING symLink;

    WdfDeviceInitSetDeviceType(DeviceInit, FILE_DEVICE_RASPUTWIN_BCMPM);
    WdfDeviceInitSetIoType(DeviceInit, WdfDeviceIoBuffered);
    WdfDeviceInitSetExclusive(DeviceInit, FALSE);
    WdfDeviceInitSetCharacteristics(DeviceInit, FILE_AUTOGENERATED_DEVICE_NAME, FALSE);
    status = WdfDeviceInitAssignSDDLString(DeviceInit, &SDDL_DEVOBJ_SYS_ALL_ADM_ALL);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnpCallbacks);
    pnpCallbacks.EvtDevicePrepareHardware = Bcm2712PmEvtPrepareHardware;
    pnpCallbacks.EvtDeviceReleaseHardware = Bcm2712PmEvtReleaseHardware;
    pnpCallbacks.EvtDeviceD0Exit          = Bcm2712PmEvtD0Exit;
    WdfDeviceInitSetPnpPowerEventCallbacks(DeviceInit, &pnpCallbacks);

    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, BCM2712_PM_CONTEXT);
    status = WdfDeviceCreate(&DeviceInit, &attrs, &device);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    ctx = Bcm2712PmGetContext(device);

    {
        WDF_OBJECT_ATTRIBUTES lockAttrs;
        WDF_OBJECT_ATTRIBUTES_INIT(&lockAttrs);
        lockAttrs.ParentObject = device;
        status = WdfSpinLockCreate(&lockAttrs, &ctx->RegLock);
        if (!NT_SUCCESS(status)) {
            return status;
        }
    }

    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&queueConfig, WdfIoQueueDispatchSequential);
    queueConfig.EvtIoDeviceControl = Bcm2712PmEvtIoDeviceControl;
    status = WdfIoQueueCreate(device, &queueConfig, WDF_NO_OBJECT_ATTRIBUTES, WDF_NO_HANDLE);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    status = WdfDeviceCreateDeviceInterface(device, &GUID_DEVINTERFACE_BCM2712_PM, NULL);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    RtlInitUnicodeString(&symLink, BCM2712_PM_SYMLINK_KERNEL);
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
    WDF_DRIVER_CONFIG_INIT(&config, Bcm2712PmEvtDeviceAdd);
    return WdfDriverCreate(DriverObject, RegistryPath, WDF_NO_OBJECT_ATTRIBUTES, &config, WDF_NO_HANDLE);
}
