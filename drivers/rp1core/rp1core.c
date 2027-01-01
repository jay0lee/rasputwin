/*
 * RasPutWin - Raspberry Pi RP1 Southbridge System, Reset & Interrupt Router Driver (rp1core.sys)
 *
 * Matches: ACPI\VEN_RP1B&DEV_0000, ACPI\RP1B0000
 * Maps RP1 SYSINFO, SYSCFG/OTP/POWER/RESETS, PCIE APBS (INTx/MSI-X mux & INTSTAT),
 * WATCHDOG, and VBUSCTRL windows. Publishes GUID_RP1_CORE_BUS_INTERFACE and
 * \\.\Rp1Core for DIRQL-safe interrupt routing and atomic peripheral reset control.
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 */

#include <ntddk.h>
#include <wdf.h>
#include <wdmsec.h>
#include <intrin.h>
#include "../include/rasputwin_hw.h"

#define RP1_MAX_VECTORS             61UL

/* Offsets within Window 0: SYSINFO (0x000000, len 0x4000) */
#define SYSINFO_CHIP_ID_OFF         0x0000UL
#define SYSINFO_PLATFORM_OFF        0x0004UL

/* Offsets within Window 1: SYSCFG..RESETS (0x008000, len 0x10000 -> RESETS at +0xC000) */
#define RESETS_SUBOFFSET            0xC000UL
#define RESETS_RESET_OFF            (RESETS_SUBOFFSET + 0x000UL)
#define RESETS_RESET_DONE_OFF       (RESETS_SUBOFFSET + 0x008UL)

/* Atomic alias offsets: standard 16 KB RP1 APB blocks vs 4 KB PCIE_APBS block */
#define RP1_APB_ATOMIC_SET          0x2000UL
#define RP1_APB_ATOMIC_CLR          0x3000UL
#define PCIE_ATOMIC_SET             0x0800UL
#define PCIE_ATOMIC_CLR             0x0C00UL

/* Offsets within Window 2: PCIE APBS (0x108000, len 0x4000) */
#define PCIE_MSIX_CFG_OFF(vec)      (0x008UL + ((vec) * 4UL))
#define PCIE_MSIX_CFG_ENABLE        0x00000001UL
#define PCIE_MSIX_CFG_IACK          0x00000004UL
#define PCIE_MSIX_CFG_IACK_EN       0x00000008UL
#define PCIE_INTSTATL_OFF           0x108UL
#define PCIE_INTSTATH_OFF           0x10CUL

#define RP1_CORE_NUM_WINDOWS        3UL

typedef struct _RP1_MMIO_WIN {
    PHYSICAL_ADDRESS Phys;
    PVOID            Virt;
    SIZE_T           Length;
} RP1_MMIO_WIN;

typedef struct _RP1_CORE_CONTEXT {
    RP1_MMIO_WIN Win[RP1_CORE_NUM_WINDOWS];
    ULONG        ChipId;
    ULONG        Platform;
} RP1_CORE_CONTEXT, *PRP1_CORE_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(RP1_CORE_CONTEXT, Rp1CoreGetContext);

DRIVER_INITIALIZE DriverEntry;
EVT_WDF_DRIVER_DEVICE_ADD Rp1CoreEvtDeviceAdd;
EVT_WDF_DEVICE_PREPARE_HARDWARE Rp1CoreEvtDevicePrepareHardware;
EVT_WDF_DEVICE_RELEASE_HARDWARE Rp1CoreEvtDeviceReleaseHardware;
EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL Rp1CoreEvtIoDeviceControl;

static __forceinline ULONG
Rp1PtrRead32(_In_ PVOID Base, _In_ ULONG Offset)
{
    return READ_REGISTER_ULONG((volatile ULONG *)((PUCHAR)Base + Offset));
}

static __forceinline VOID
Rp1PtrWrite32(_In_ PVOID Base, _In_ ULONG Offset, _In_ ULONG Value)
{
    WRITE_REGISTER_ULONG((volatile ULONG *)((PUCHAR)Base + Offset), Value);
}

static NTSTATUS
Rp1CoreEnableInterrupt(
    _In_ PVOID Context,
    _In_ ULONG Vector,
    _In_ BOOLEAN Enable,
    _In_ BOOLEAN LevelTriggered
)
{
    PRP1_CORE_CONTEXT ctx = (PRP1_CORE_CONTEXT)Context;
    PVOID virt;
    if (ctx == NULL || Vector >= RP1_MAX_VECTORS) {
        return STATUS_INVALID_PARAMETER;
    }
    virt = ReadPointerAcquire(&ctx->Win[2].Virt);
    if (virt == NULL) {
        return STATUS_INVALID_DEVICE_STATE;
    }

    ULONG cfgOff = PCIE_MSIX_CFG_OFF(Vector);
    if (Enable) {
        /*
         * In ACPI legacy INTA# mode (GSIV 261), MSIX_CFG_ENABLE routes the
         * peripheral interrupt directly onto INTA#; only set IACK_EN if
         * explicitly requested for MSI-X mode.
         */
        ULONG setBits = PCIE_MSIX_CFG_ENABLE | (LevelTriggered ? PCIE_MSIX_CFG_IACK_EN : 0UL);
        ULONG clrBits = LevelTriggered ? 0UL : PCIE_MSIX_CFG_IACK_EN;
        if (clrBits != 0) {
            Rp1PtrWrite32(virt, PCIE_ATOMIC_CLR + cfgOff, clrBits);
        }
        Rp1PtrWrite32(virt, PCIE_ATOMIC_SET + cfgOff, setBits);
    } else {
        Rp1PtrWrite32(virt, PCIE_ATOMIC_CLR + cfgOff, PCIE_MSIX_CFG_ENABLE | PCIE_MSIX_CFG_IACK_EN);
    }
    __dsb(_ARM64_BARRIER_SY);
    return STATUS_SUCCESS;
}

static VOID
Rp1CoreAckLevelInterrupt(
    _In_ PVOID Context,
    _In_ ULONG Vector
)
{
    PRP1_CORE_CONTEXT ctx = (PRP1_CORE_CONTEXT)Context;
    if (ctx != NULL && Vector < RP1_MAX_VECTORS) {
        PVOID virt = ReadPointerAcquire(&ctx->Win[2].Virt);
        if (virt != NULL) {
            Rp1PtrWrite32(virt, PCIE_ATOMIC_SET + PCIE_MSIX_CFG_OFF(Vector), PCIE_MSIX_CFG_IACK);
            __dsb(_ARM64_BARRIER_SY);
        }
    }
}

static ULONGLONG
Rp1CoreReadPendingInterrupts(
    _In_ PVOID Context
)
{
    PRP1_CORE_CONTEXT ctx = (PRP1_CORE_CONTEXT)Context;
    PVOID virt;
    if (ctx == NULL) {
        return 0ULL;
    }
    virt = ReadPointerAcquire(&ctx->Win[2].Virt);
    if (virt == NULL) {
        return 0ULL;
    }
    ULONG lo = Rp1PtrRead32(virt, PCIE_INTSTATL_OFF);
    ULONG hi = Rp1PtrRead32(virt, PCIE_INTSTATH_OFF) & 0x1FFFFFFFUL;
    return ((ULONGLONG)hi << 32) | (ULONGLONG)lo;
}

static ULONGLONG
Rp1CoreReadEnabledMask(_In_ PRP1_CORE_CONTEXT Ctx)
{
    ULONGLONG mask = 0ULL;
    PVOID virt = ReadPointerAcquire(&Ctx->Win[2].Virt);
    if (virt == NULL) {
        return 0ULL;
    }
    for (ULONG v = 0; v < RP1_MAX_VECTORS; v++) {
        ULONG val = Rp1PtrRead32(virt, PCIE_MSIX_CFG_OFF(v));
        if ((val & PCIE_MSIX_CFG_ENABLE) != 0) {
            mask |= (1ULL << v);
        }
    }
    return mask;
}

static NTSTATUS
Rp1CoreResetControl(
    _In_ PVOID Context,
    _In_ ULONG ResetBitMask,
    _In_ BOOLEAN AssertReset
)
{
    PRP1_CORE_CONTEXT ctx = (PRP1_CORE_CONTEXT)Context;
    PVOID virt;
    if (ctx == NULL || ctx->Win[1].Length < 0x10000UL) {
        return STATUS_INVALID_DEVICE_STATE;
    }
    virt = ReadPointerAcquire(&ctx->Win[1].Virt);
    if (virt == NULL) {
        return STATUS_INVALID_DEVICE_STATE;
    }
    if (ResetBitMask == 0UL) {
        return STATUS_INVALID_PARAMETER;
    }

    if (AssertReset) {
        Rp1PtrWrite32(virt, RESETS_RESET_OFF + RP1_APB_ATOMIC_SET, ResetBitMask);
        __dsb(_ARM64_BARRIER_SY);
        return STATUS_SUCCESS;
    }

    Rp1PtrWrite32(virt, RESETS_RESET_OFF + RP1_APB_ATOMIC_CLR, ResetBitMask);
    __dsb(_ARM64_BARRIER_SY);

    for (ULONG tries = 0; tries < 100UL; tries++) {
        ULONG done = Rp1PtrRead32(virt, RESETS_RESET_DONE_OFF);
        if ((done & ResetBitMask) == ResetBitMask) {
            return STATUS_SUCCESS;
        }
        KeStallExecutionProcessor(1);
    }

    if (KeGetCurrentIrql() < DISPATCH_LEVEL) {
        for (ULONG sleeps = 0; sleeps < 100UL; sleeps++) {
            LARGE_INTEGER delay;
            delay.QuadPart = -1000LL; /* 100 us */
            (VOID)KeDelayExecutionThread(KernelMode, FALSE, &delay);
            virt = ReadPointerAcquire(&ctx->Win[1].Virt);
            if (virt == NULL) {
                return STATUS_INVALID_DEVICE_STATE;
            }
            if ((Rp1PtrRead32(virt, RESETS_RESET_DONE_OFF) & ResetBitMask) == ResetBitMask) {
                return STATUS_SUCCESS;
            }
        }
    }
    return STATUS_IO_TIMEOUT;
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static VOID
Rp1CoreUnmapWindows(_Inout_ PRP1_CORE_CONTEXT Ctx)
{
    PVOID savedVirt[RP1_CORE_NUM_WINDOWS] = { NULL, NULL, NULL };
    BOOLEAN anyMapped = FALSE;

    for (ULONG i = 0; i < RP1_CORE_NUM_WINDOWS; i++) {
        savedVirt[i] = InterlockedExchangePointer(&Ctx->Win[i].Virt, NULL);
        if (savedVirt[i] != NULL) {
            anyMapped = TRUE;
        }
    }

    if (anyMapped) {
        /*
         * KeFlushQueuedDpcs queues and drains a barrier DPC across every active CPU;
         * since DIRQL > DISPATCH_LEVEL, any concurrent DIRQL ISR or DPC that observed
         * a non-NULL Win[i].Virt via ReadPointerAcquire is guaranteed to have exited
         * before MmUnmapIoSpace unmaps the BAR windows.
         */
        __dsb(_ARM64_BARRIER_SY);
        KeFlushQueuedDpcs();
        for (ULONG i = 0; i < RP1_CORE_NUM_WINDOWS; i++) {
            if (savedVirt[i] != NULL) {
                MmUnmapIoSpace(savedVirt[i], Ctx->Win[i].Length);
            }
        }
    }
}

_Use_decl_annotations_
NTSTATUS
Rp1CoreEvtDevicePrepareHardware(
    WDFDEVICE Device,
    WDFCMRESLIST ResourcesRaw,
    WDFCMRESLIST ResourcesTranslated
)
{
    UNREFERENCED_PARAMETER(ResourcesRaw);
    PRP1_CORE_CONTEXT ctx = Rp1CoreGetContext(Device);
    ULONG count = WdfCmResourceListGetCount(ResourcesTranslated);
    ULONG winIdx = 0;

    RtlZeroMemory(ctx->Win, sizeof(ctx->Win));
    for (ULONG i = 0; i < count && winIdx < RP1_CORE_NUM_WINDOWS; i++) {
        PCM_PARTIAL_RESOURCE_DESCRIPTOR desc = WdfCmResourceListGetDescriptor(ResourcesTranslated, i);
        if (desc != NULL && desc->Type == CmResourceTypeMemory) {
            ctx->Win[winIdx].Phys   = desc->u.Memory.Start;
            ctx->Win[winIdx].Length = desc->u.Memory.Length;
            ctx->Win[winIdx].Virt   = MmMapIoSpaceEx(
                desc->u.Memory.Start, desc->u.Memory.Length, PAGE_READWRITE | PAGE_NOCACHE);
            if (ctx->Win[winIdx].Virt == NULL) {
                Rp1CoreUnmapWindows(ctx);
                return STATUS_INSUFFICIENT_RESOURCES;
            }
            winIdx++;
        }
    }

    if (winIdx < 3UL || ctx->Win[0].Length < 0x08UL || ctx->Win[2].Length < 0x1000UL) {
        Rp1CoreUnmapWindows(ctx);
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    ctx->ChipId   = Rp1PtrRead32(ctx->Win[0].Virt, SYSINFO_CHIP_ID_OFF);
    ctx->Platform = Rp1PtrRead32(ctx->Win[0].Virt, SYSINFO_PLATFORM_OFF);

    if (ctx->ChipId != RP1_C0_CHIP_ID) {
        KdPrintEx((DPFLTR_IHVDRIVER_ID, DPFLTR_ERROR_LEVEL,
            "RasPutWin rp1core: Unexpected RP1 ChipId=0x%08x (expected 0x%08x)\n",
            ctx->ChipId, RP1_C0_CHIP_ID));
        Rp1CoreUnmapWindows(ctx);
        return STATUS_DEVICE_DATA_ERROR;
    }

    KdPrintEx((DPFLTR_IHVDRIVER_ID, DPFLTR_INFO_LEVEL,
        "RasPutWin rp1core: RP1 C0 verified (ChipId=0x%08x Platform=0x%x EnabledIRQs=0x%llx)\n",
        ctx->ChipId, ctx->Platform, Rp1CoreReadEnabledMask(ctx)));

    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Rp1CoreEvtDeviceReleaseHardware(
    WDFDEVICE Device,
    WDFCMRESLIST ResourcesTranslated
)
{
    UNREFERENCED_PARAMETER(ResourcesTranslated);
    Rp1CoreUnmapWindows(Rp1CoreGetContext(Device));
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
VOID
Rp1CoreEvtIoDeviceControl(
    WDFQUEUE Queue,
    WDFREQUEST Request,
    size_t OutputBufferLength,
    size_t InputBufferLength,
    ULONG IoControlCode
)
{
    WDFDEVICE device = WdfIoQueueGetDevice(Queue);
    PRP1_CORE_CONTEXT ctx = Rp1CoreGetContext(device);
    NTSTATUS status = STATUS_INVALID_DEVICE_REQUEST;
    ULONG_PTR bytesReturned = 0;

    switch (IoControlCode) {
    case IOCTL_RP1_CORE_GET_INFO: {
        PRP1_CORE_INFO info = NULL;
        if (OutputBufferLength < sizeof(RP1_CORE_INFO)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(RP1_CORE_INFO), (PVOID *)&info, NULL);
        if (NT_SUCCESS(status)) {
            RtlZeroMemory(info, sizeof(*info));
            info->ChipId          = ctx->ChipId;
            info->Platform        = ctx->Platform;
            info->Bar1SysInfoPhys = (ULONGLONG)ctx->Win[0].Phys.QuadPart;
            info->PendingIrqMask  = Rp1CoreReadPendingInterrupts(ctx);
            info->EnabledIrqMask  = Rp1CoreReadEnabledMask(ctx);
            {
                PVOID win1Virt = ReadPointerAcquire(&ctx->Win[1].Virt);
                if (win1Virt != NULL && ctx->Win[1].Length >= 0x10000UL) {
                    info->ResetState = Rp1PtrRead32(win1Virt, RESETS_RESET_OFF);
                    info->ResetDone  = Rp1PtrRead32(win1Virt, RESETS_RESET_DONE_OFF);
                }
            }
            bytesReturned = sizeof(RP1_CORE_INFO);
        }
        break;
    }

    case IOCTL_RP1_CORE_IRQ_CONTROL: {
        PRP1_IRQ_CONTROL_REQ req = NULL;
        if (InputBufferLength < sizeof(RP1_IRQ_CONTROL_REQ)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        status = WdfRequestRetrieveInputBuffer(Request, sizeof(RP1_IRQ_CONTROL_REQ), (PVOID *)&req, NULL);
        if (NT_SUCCESS(status)) {
            status = Rp1CoreEnableInterrupt(ctx, req->Vector, req->Enable, req->LevelTriggered);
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
Rp1CoreEvtDeviceAdd(
    WDFDRIVER Driver,
    PWDFDEVICE_INIT DeviceInit
)
{
    UNREFERENCED_PARAMETER(Driver);
    NTSTATUS status;
    WDF_PNPPOWER_EVENT_CALLBACKS pnpCallbacks;
    WDF_OBJECT_ATTRIBUTES attrs;
    WDFDEVICE device;
    PRP1_CORE_CONTEXT ctx;
    WDF_IO_QUEUE_CONFIG queueConfig;
    WDF_QUERY_INTERFACE_CONFIG qiConfig;
    RP1_CORE_INTERFACE coreIf;
    UNICODE_STRING symLink;

    WdfDeviceInitSetDeviceType(DeviceInit, FILE_DEVICE_RASPUTWIN_RP1CORE);
    WdfDeviceInitSetExclusive(DeviceInit, FALSE);
    WdfDeviceInitSetCharacteristics(DeviceInit, FILE_AUTOGENERATED_DEVICE_NAME, FALSE);
    status = WdfDeviceInitAssignSDDLString(DeviceInit, &SDDL_DEVOBJ_SYS_ALL_ADM_ALL);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnpCallbacks);
    pnpCallbacks.EvtDevicePrepareHardware = Rp1CoreEvtDevicePrepareHardware;
    pnpCallbacks.EvtDeviceReleaseHardware = Rp1CoreEvtDeviceReleaseHardware;
    WdfDeviceInitSetPnpPowerEventCallbacks(DeviceInit, &pnpCallbacks);

    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, RP1_CORE_CONTEXT);
    status = WdfDeviceCreate(&DeviceInit, &attrs, &device);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    ctx = Rp1CoreGetContext(device);

    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&queueConfig, WdfIoQueueDispatchParallel);
    queueConfig.EvtIoDeviceControl = Rp1CoreEvtIoDeviceControl;
    status = WdfIoQueueCreate(device, &queueConfig, WDF_NO_OBJECT_ATTRIBUTES, WDF_NO_HANDLE);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    RtlZeroMemory(&coreIf, sizeof(coreIf));
    coreIf.InterfaceHeader.Size = sizeof(coreIf);
    coreIf.InterfaceHeader.Version = 1;
    coreIf.InterfaceHeader.Context = ctx;
    coreIf.InterfaceHeader.InterfaceReference = WdfDeviceInterfaceReferenceNoOp;
    coreIf.InterfaceHeader.InterfaceDereference = WdfDeviceInterfaceDereferenceNoOp;
    coreIf.EnableInterrupt = Rp1CoreEnableInterrupt;
    coreIf.AckLevelInterrupt = Rp1CoreAckLevelInterrupt;
    coreIf.ReadPendingInterrupts = Rp1CoreReadPendingInterrupts;
    coreIf.ResetControl = Rp1CoreResetControl;

    WDF_QUERY_INTERFACE_CONFIG_INIT(&qiConfig, (PINTERFACE)&coreIf, &GUID_RP1_CORE_BUS_INTERFACE, NULL);
    status = WdfDeviceAddQueryInterface(device, &qiConfig);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    status = WdfDeviceCreateDeviceInterface(device, &GUID_DEVINTERFACE_RP1_CORE, NULL);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    RtlInitUnicodeString(&symLink, RP1_CORE_SYMLINK_KERNEL);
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
    WDF_DRIVER_CONFIG_INIT(&config, Rp1CoreEvtDeviceAdd);
    return WdfDriverCreate(DriverObject, RegistryPath, WDF_NO_OBJECT_ATTRIBUTES, &config, WDF_NO_HANDLE);
}
