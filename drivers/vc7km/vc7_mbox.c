/*
 * RasPutWin - BCM2712 VideoCore VII WDM Property Mailbox Client (vc7_mbox.c)
 *
 * Pure WDM (non-WDF) helper used by vc7km.sys to query and configure VideoCore
 * clocks and power domains via bcm2712mbox BUS_INTERFACE (or IOCTL fallback) at PASSIVE_LEVEL.
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 */

#include "vc7km.h"

static IO_COMPLETION_ROUTINE Vc7MboxQueryIfCompletion;

_Use_decl_annotations_
static NTSTATUS
Vc7MboxQueryIfCompletion(
    PDEVICE_OBJECT DeviceObject,
    PIRP Irp,
    PVOID Context
)
{
    PKEVENT evt = (PKEVENT)Context;
    UNREFERENCED_PARAMETER(DeviceObject);
    UNREFERENCED_PARAMETER(Irp);
    if (evt != NULL) {
        KeSetEvent(evt, IO_NO_INCREMENT, FALSE);
    }
    return STATUS_MORE_PROCESSING_REQUIRED;
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static NTSTATUS
Vc7MboxQueryBusInterface(
    _In_ PDEVICE_OBJECT DevObj,
    _Out_ PBCM2712_MBOX_INTERFACE OutIfc
)
{
    PDEVICE_OBJECT topDev = IoGetAttachedDeviceReference(DevObj);
    PIRP irp = NULL;
    PIO_STACK_LOCATION sp;
    KEVENT evt;
    NTSTATUS status;

    RtlZeroMemory(OutIfc, sizeof(*OutIfc));
    KeInitializeEvent(&evt, NotificationEvent, FALSE);

    irp = IoAllocateIrp(topDev->StackSize, FALSE);
    if (irp == NULL) {
        ObDereferenceObject(topDev);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    irp->IoStatus.Status      = STATUS_NOT_SUPPORTED;
    irp->IoStatus.Information = 0;

    sp = IoGetNextIrpStackLocation(irp);
    sp->MajorFunction = IRP_MJ_PNP;
    sp->MinorFunction = IRP_MN_QUERY_INTERFACE;
    sp->Parameters.QueryInterface.InterfaceType          = &GUID_BCM2712_MBOX_BUS_INTERFACE;
    sp->Parameters.QueryInterface.Size                   = sizeof(BCM2712_MBOX_INTERFACE);
    sp->Parameters.QueryInterface.Version                = 1;
    sp->Parameters.QueryInterface.Interface              = (PINTERFACE)OutIfc;
    sp->Parameters.QueryInterface.InterfaceSpecificData  = NULL;

    IoSetCompletionRoutine(irp, Vc7MboxQueryIfCompletion, &evt, TRUE, TRUE, TRUE);
    status = IoCallDriver(topDev, irp);
    if (status == STATUS_PENDING) {
        LARGE_INTEGER timeout;
        timeout.QuadPart = -500LL * 10000LL; /* 500 ms */
        status = KeWaitForSingleObject(&evt, Executive, KernelMode, FALSE, &timeout);
        if (status == STATUS_TIMEOUT) {
            (VOID)IoCancelIrp(irp);
            KeWaitForSingleObject(&evt, Executive, KernelMode, FALSE, NULL);
        }
    }
    status = irp->IoStatus.Status;
    IoFreeIrp(irp);
    ObDereferenceObject(topDev);

    if (NT_SUCCESS(status) && OutIfc->SubmitProperty != NULL) {
        return STATUS_SUCCESS;
    }
    return NT_SUCCESS(status) ? STATUS_NOT_SUPPORTED : status;
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static NTSTATUS
Vc7MboxSubmitPropertyBuffer(
    _Inout_updates_bytes_(BufferSize) PVOID Buffer,
    _In_ ULONG BufferSize
)
{
    UNICODE_STRING symName;
    OBJECT_ATTRIBUTES objAttrs;
    IO_STATUS_BLOCK ioStatus;
    HANDLE fileHandle = NULL;
    PFILE_OBJECT fileObj = NULL;
    PDEVICE_OBJECT devObj = NULL;
    PIRP irp = NULL;
    KEVENT event;
    BCM2712_MBOX_INTERFACE busIf;
    NTSTATUS status;

    RtlInitUnicodeString(&symName, BCM2712_MBOX_SYMLINK_KERNEL);
    InitializeObjectAttributes(&objAttrs, &symName, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);

    status = ZwCreateFile(
        &fileHandle,
        GENERIC_READ | GENERIC_WRITE,
        &objAttrs,
        &ioStatus,
        NULL,
        FILE_ATTRIBUTE_NORMAL,
        FILE_SHARE_READ | FILE_SHARE_WRITE,
        FILE_OPEN,
        FILE_SYNCHRONOUS_IO_NONALERT,
        NULL,
        0
    );
    if (!NT_SUCCESS(status)) {
        return status;
    }

    status = ObReferenceObjectByHandle(
        fileHandle,
        FILE_READ_ACCESS | FILE_WRITE_ACCESS,
        *IoFileObjectType,
        KernelMode,
        (PVOID *)&fileObj,
        NULL
    );
    if (!NT_SUCCESS(status)) {
        ZwClose(fileHandle);
        return status;
    }

    devObj = IoGetRelatedDeviceObject(fileObj);

    /* Prefer direct synchronous BUS_INTERFACE call (bypasses WDFQUEUE during PnP start) */
    if (NT_SUCCESS(Vc7MboxQueryBusInterface(devObj, &busIf))) {
        status = busIf.SubmitProperty(busIf.InterfaceHeader.Context, Buffer, BufferSize);
        if (busIf.InterfaceHeader.InterfaceDereference != NULL) {
            busIf.InterfaceHeader.InterfaceDereference(busIf.InterfaceHeader.Context);
        }
        ObDereferenceObject(fileObj);
        ZwClose(fileHandle);
        return status;
    }

    KeInitializeEvent(&event, NotificationEvent, FALSE);
    RtlZeroMemory(&ioStatus, sizeof(ioStatus));

    irp = IoBuildDeviceIoControlRequest(
        IOCTL_BCM2712_MBOX_PROPERTY,
        devObj,
        Buffer,
        BufferSize,
        Buffer,
        BufferSize,
        FALSE,
        &event,
        &ioStatus
    );
    if (irp == NULL) {
        ObDereferenceObject(fileObj);
        ZwClose(fileHandle);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    IoGetNextIrpStackLocation(irp)->FileObject = fileObj;

    status = IoCallDriver(devObj, irp);
    if (status == STATUS_PENDING) {
        LARGE_INTEGER timeout;
        timeout.QuadPart = -1000LL * 10000LL; /* 1 s bounded wait */
        status = KeWaitForSingleObject(&event, Executive, KernelMode, FALSE, &timeout);
        if (status == STATUS_TIMEOUT) {
            /* Cancel if driver still holds IRP */
            (VOID)IoCancelIrp(irp);
            KeWaitForSingleObject(&event, Executive, KernelMode, FALSE, NULL);
            status = STATUS_IO_TIMEOUT;
        } else {
            status = ioStatus.Status;
        }
    }

    ObDereferenceObject(fileObj);
    ZwClose(fileHandle);
    return status;
}

_Use_decl_annotations_
NTSTATUS
Vc7MboxQueryClockRate(
    ULONG ClockId,
    ULONG TagId,
    PULONG OutRateHz
)
{
    ULONG buf[9];
    NTSTATUS status;

    if (OutRateHz == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    *OutRateHz = 0;

    RtlZeroMemory(buf, sizeof(buf));
    buf[0] = sizeof(buf);
    buf[1] = RPI_FIRMWARE_STATUS_REQUEST;
    buf[2] = TagId;
    buf[3] = 8;
    buf[4] = 4;
    buf[5] = ClockId;
    buf[6] = 0;
    buf[7] = 0;

    status = Vc7MboxSubmitPropertyBuffer(buf, sizeof(buf));
    if (NT_SUCCESS(status) && buf[1] == RPI_FIRMWARE_STATUS_SUCCESS) {
        *OutRateHz = buf[6];
        return STATUS_SUCCESS;
    }
    return NT_SUCCESS(status) ? STATUS_UNSUCCESSFUL : status;
}

_Use_decl_annotations_
NTSTATUS
Vc7MboxSetClockState(
    ULONG ClockId,
    BOOLEAN Enable
)
{
    ULONG buf[9];
    NTSTATUS status;

    RtlZeroMemory(buf, sizeof(buf));
    buf[0] = sizeof(buf);
    buf[1] = RPI_FIRMWARE_STATUS_REQUEST;
    buf[2] = RPI_FIRMWARE_TAG_SET_CLOCK_STATE;
    buf[3] = 8;
    buf[4] = 8;
    buf[5] = ClockId;
    buf[6] = Enable ? 1UL : 0UL;
    buf[7] = 0;

    status = Vc7MboxSubmitPropertyBuffer(buf, sizeof(buf));
    if (NT_SUCCESS(status) && buf[1] == RPI_FIRMWARE_STATUS_SUCCESS) {
        return STATUS_SUCCESS;
    }
    return NT_SUCCESS(status) ? STATUS_UNSUCCESSFUL : status;
}

_Use_decl_annotations_
NTSTATUS
Vc7MboxSetClockRate(
    ULONG ClockId,
    ULONG RateHz,
    PULONG OutActualRateHz
)
{
    ULONG buf[10];
    NTSTATUS status;

    if (OutActualRateHz != NULL) {
        *OutActualRateHz = 0;
    }

    RtlZeroMemory(buf, sizeof(buf));
    buf[0] = sizeof(buf);
    buf[1] = RPI_FIRMWARE_STATUS_REQUEST;
    buf[2] = RPI_FIRMWARE_TAG_SET_CLOCK_RATE;
    buf[3] = 12;
    buf[4] = 12;
    buf[5] = ClockId;
    buf[6] = RateHz;
    buf[7] = 0; /* skip_turbo = 0: allow VPU firmware to manage VDD_CORE DVFS */
    buf[8] = 0;

    status = Vc7MboxSubmitPropertyBuffer(buf, sizeof(buf));
    if (NT_SUCCESS(status) && buf[1] == RPI_FIRMWARE_STATUS_SUCCESS) {
        if (OutActualRateHz != NULL) {
            *OutActualRateHz = buf[6];
        }
        return STATUS_SUCCESS;
    }
    return NT_SUCCESS(status) ? STATUS_UNSUCCESSFUL : status;
}

_Use_decl_annotations_
NTSTATUS
Vc7MboxSetV3dCoreRates(
    ULONG V3dRateHz,
    ULONG CoreRateHz,
    PULONG OutActualV3dHz,
    PULONG OutActualCoreHz
)
{
    ULONG buf[16];
    NTSTATUS status;

    if (OutActualV3dHz != NULL) {
        *OutActualV3dHz = 0;
    }
    if (OutActualCoreHz != NULL) {
        *OutActualCoreHz = 0;
    }

    if (CoreRateHz == 0UL) {
        return Vc7MboxSetClockRate(RPI_CLK_ID_V3D, V3dRateHz, OutActualV3dHz);
    }

    /* Batch both SET_CLOCK_RATE(V3D) and SET_CLOCK_RATE(CORE) into one Channel 8 transaction */
    RtlZeroMemory(buf, sizeof(buf));
    buf[0]  = sizeof(buf);
    buf[1]  = RPI_FIRMWARE_STATUS_REQUEST;
    /* Tag 0: SET_CLOCK_RATE(RPI_CLK_ID_V3D, V3dRateHz, skip_turbo=0) */
    buf[2]  = RPI_FIRMWARE_TAG_SET_CLOCK_RATE;
    buf[3]  = 12UL;
    buf[4]  = 12UL;
    buf[5]  = RPI_CLK_ID_V3D;
    buf[6]  = V3dRateHz;
    buf[7]  = 0UL;
    /* Tag 1: SET_CLOCK_RATE(RPI_CLK_ID_CORE, CoreRateHz, skip_turbo=0) */
    buf[8]  = RPI_FIRMWARE_TAG_SET_CLOCK_RATE;
    buf[9]  = 12UL;
    buf[10] = 12UL;
    buf[11] = RPI_CLK_ID_CORE;
    buf[12] = CoreRateHz;
    buf[13] = 0UL;
    /* End tag at buf[14] = 0 */

    status = Vc7MboxSubmitPropertyBuffer(buf, sizeof(buf));
    if (NT_SUCCESS(status) && buf[1] == RPI_FIRMWARE_STATUS_SUCCESS) {
        if (OutActualV3dHz != NULL) {
            *OutActualV3dHz = buf[6];
        }
        if (OutActualCoreHz != NULL) {
            *OutActualCoreHz = buf[12];
        }
        return STATUS_SUCCESS;
    }

    /* Fallback to individual clock updates if batched tag fails */
    {
        NTSTATUS stV3d = Vc7MboxSetClockRate(RPI_CLK_ID_V3D, V3dRateHz, OutActualV3dHz);
        NTSTATUS stCore = Vc7MboxSetClockRate(RPI_CLK_ID_CORE, CoreRateHz, OutActualCoreHz);
        return NT_SUCCESS(stV3d) ? stCore : stV3d;
    }
}

_Use_decl_annotations_
NTSTATUS
Vc7MboxSetDomainState(
    ULONG DomainId,
    BOOLEAN Enable
)
{
    ULONG buf[9];
    NTSTATUS status;

    RtlZeroMemory(buf, sizeof(buf));
    buf[0] = sizeof(buf);
    buf[1] = RPI_FIRMWARE_STATUS_REQUEST;
    buf[2] = RPI_FIRMWARE_TAG_SET_DOMAIN_STATE;
    buf[3] = 8;
    buf[4] = 0;
    buf[5] = DomainId;
    buf[6] = Enable ? 1UL : 0UL;
    buf[7] = 0;

    status = Vc7MboxSubmitPropertyBuffer(buf, sizeof(buf));
    if (NT_SUCCESS(status) && buf[1] == RPI_FIRMWARE_STATUS_SUCCESS) {
        return STATUS_SUCCESS;
    }
    return NT_SUCCESS(status) ? STATUS_UNSUCCESSFUL : status;
}

_Use_decl_annotations_
NTSTATUS
Vc7MboxNotifyDisplayDone(
    VOID
)
{
    ULONG buf[6];
    NTSTATUS status;

    RtlZeroMemory(buf, sizeof(buf));
    buf[0] = sizeof(buf);
    buf[1] = RPI_FIRMWARE_STATUS_REQUEST;
    buf[2] = RPI_FIRMWARE_TAG_NOTIFY_DISPLAY_DONE;
    buf[3] = 0;
    buf[4] = 0;
    buf[5] = 0;

    status = Vc7MboxSubmitPropertyBuffer(buf, sizeof(buf));
    if (NT_SUCCESS(status) && buf[1] == RPI_FIRMWARE_STATUS_SUCCESS) {
        return STATUS_SUCCESS;
    }
    return NT_SUCCESS(status) ? STATUS_UNSUCCESSFUL : status;
}

_Use_decl_annotations_
NTSTATUS
Vc7MboxEnsureClock(
    ULONG ClockId,
    ULONG DesiredHz,
    PULONG OutActualHz
)
{
    ULONG minHz = 0, maxHz = 0, targetHz = DesiredHz, actualHz = 0;
    NTSTATUS status;

    (VOID)Vc7MboxQueryClockRate(ClockId, RPI_FIRMWARE_TAG_GET_MIN_CLOCK_RATE, &minHz);
    (VOID)Vc7MboxQueryClockRate(ClockId, RPI_FIRMWARE_TAG_GET_MAX_CLOCK_RATE, &maxHz);
    if (minHz > 0 && targetHz < minHz) {
        targetHz = minHz;
    }
    if (maxHz > 0 && targetHz > maxHz) {
        targetHz = maxHz;
    }

    (VOID)Vc7MboxSetClockState(ClockId, TRUE);
    status = Vc7MboxSetClockRate(ClockId, targetHz, &actualHz);
    if (actualHz == 0) {
        (VOID)Vc7MboxQueryClockRate(ClockId, RPI_FIRMWARE_TAG_GET_CLOCK_RATE, &actualHz);
        if (actualHz == 0) {
            (VOID)Vc7MboxQueryClockRate(ClockId, RPI_FIRMWARE_TAG_GET_CLOCK_MEASURED, &actualHz);
        }
    }

    if (OutActualHz != NULL) {
        *OutActualHz = actualHz;
    }
    return status;
}

_Use_decl_annotations_
NTSTATUS
Vc7MboxConfigureDisplayClocks(
    PVC7_DEVICE_EXTENSION Ext,
    ULONG MaxPixelClockHz,
    PULONG OutHsmClockHz
)
{
    ULONG coreFloorHz = (MaxPixelClockHz > 340000000UL) ? 600000000UL : 500000000UL;
    ULONG coreTargetHz = coreFloorHz;
    ULONG coreActualHz = 0;
    ULONG hsmActualHz = 0;
    NTSTATUS stCore = STATUS_SUCCESS;
    NTSTATUS stM2mc = STATUS_SUCCESS;

    if (Ext != NULL) {
        LONG curLvl;

        KeEnterCriticalRegion();
        (VOID)KeWaitForSingleObject(&Ext->MboxLockEvent, Executive, KernelMode, FALSE, NULL);

        curLvl = ReadAcquire(&Ext->GpuClkBoosted);
        if (Ext->CoreMinClockHz > coreFloorHz) {
            coreFloorHz = Ext->CoreMinClockHz;
        }
        (VOID)InterlockedExchange((volatile LONG *)&Ext->CoreFloorClockHz, (LONG)coreFloorHz);
        coreTargetHz = coreFloorHz;
        if (curLvl >= VC7_GPU_CLK_LEVEL_MAX && Ext->CoreBoostClockHz > coreTargetHz) {
            coreTargetHz = Ext->CoreBoostClockHz;
        } else if (curLvl == VC7_GPU_CLK_LEVEL_MID && Ext->CoreMidClockHz > coreTargetHz) {
            coreTargetHz = Ext->CoreMidClockHz;
        }

        if ((ULONG)ReadAcquire((volatile LONG *)&Ext->CoreClockHz) < coreTargetHz) {
            stCore = Vc7MboxEnsureClock(RPI_CLK_ID_CORE, coreTargetHz, &coreActualHz);
            if (coreActualHz != 0UL) {
                (VOID)InterlockedExchange((volatile LONG *)&Ext->CoreClockHz, (LONG)coreActualHz);
            }
        }

        /* Program fixed HVS6 DISP / PIXEL_BVB / M2MC clocks once on initial bring-up so enabling
         * a second HDMI target never glitches live HVS6/BVB scanout on an already-running channel. */
        if (Ext->HsmClockHz == 0UL) {
            (VOID)Vc7MboxEnsureClock(RPI_CLK_ID_DISP, 648000000UL, NULL);
            (VOID)Vc7MboxEnsureClock(RPI_CLK_ID_PIXEL_BVB, 324000000UL, NULL);
            stM2mc = Vc7MboxEnsureClock(RPI_CLK_ID_M2MC, 648000000UL, &hsmActualHz);
        } else {
            hsmActualHz = Ext->HsmClockHz;
        }

        (VOID)KeSetEvent(&Ext->MboxLockEvent, 0, FALSE);
        KeLeaveCriticalRegion();
    } else {
        stCore = Vc7MboxEnsureClock(RPI_CLK_ID_CORE, coreTargetHz, &coreActualHz);
        (VOID)Vc7MboxEnsureClock(RPI_CLK_ID_DISP, 648000000UL, NULL);
        (VOID)Vc7MboxEnsureClock(RPI_CLK_ID_PIXEL_BVB, 324000000UL, NULL);
        stM2mc = Vc7MboxEnsureClock(RPI_CLK_ID_M2MC, 648000000UL, &hsmActualHz);
    }

    if (OutHsmClockHz != NULL) {
        *OutHsmClockHz = hsmActualHz;
    }

    return NT_SUCCESS(stCore) ? stM2mc : stCore;
}

/* =========================================================================
 * Dynamic V3D (500 <-> 960 MHz) & VPU CORE (500 <-> 910 MHz) Clock Governor
 * ========================================================================= */

#define VC7_GPU_CLK_IDLE_TICK_100NS (-2500000LL) /* 250 ms one-shot tick */

static IO_WORKITEM_ROUTINE Vc7GpuClkWorkItemRoutine;

_IRQL_requires_max_(PASSIVE_LEVEL)
static VOID
Vc7GpuClkApplyTarget(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ LONG TargetLevel
)
{
    ULONG targetV3d;
    ULONG coreFloor;
    ULONG targetCore;
    ULONG actualV3d = 0;
    ULONG actualCore = 0;
    NTSTATUS st;
    LONG prevLvl;

    if (Ext == NULL) {
        return;
    }

    if (TargetLevel < VC7_GPU_CLK_LEVEL_MIN) {
        TargetLevel = VC7_GPU_CLK_LEVEL_MIN;
    } else if (TargetLevel > VC7_GPU_CLK_LEVEL_MAX) {
        TargetLevel = VC7_GPU_CLK_LEVEL_MAX;
    }

    KeEnterCriticalRegion();
    (VOID)KeWaitForSingleObject(&Ext->MboxLockEvent, Executive, KernelMode, FALSE, NULL);

    coreFloor = (ULONG)ReadAcquire((volatile LONG *)&Ext->CoreFloorClockHz);
    if (coreFloor < Ext->CoreMinClockHz) {
        coreFloor = Ext->CoreMinClockHz;
    }

    if (TargetLevel >= VC7_GPU_CLK_LEVEL_MAX) {
        targetV3d  = Ext->V3dBoostClockHz;
        targetCore = (Ext->CoreBoostClockHz > coreFloor) ? Ext->CoreBoostClockHz : coreFloor;
    } else if (TargetLevel == VC7_GPU_CLK_LEVEL_MID) {
        targetV3d  = (Ext->V3dMidClockHz > Ext->V3dMinClockHz) ? Ext->V3dMidClockHz : Ext->V3dBoostClockHz;
        targetCore = (Ext->CoreMidClockHz > coreFloor) ? Ext->CoreMidClockHz : coreFloor;
    } else {
        targetV3d  = Ext->V3dMinClockHz;
        targetCore = coreFloor;
    }

    if (targetV3d != 0UL) {
        st = Vc7MboxSetV3dCoreRates(targetV3d, targetCore, &actualV3d, &actualCore);
        if (NT_SUCCESS(st)) {
            if (actualV3d != 0UL) {
                (VOID)InterlockedExchange((volatile LONG *)&Ext->V3dClockHz, (LONG)actualV3d);
            }
            if (actualCore != 0UL) {
                (VOID)InterlockedExchange((volatile LONG *)&Ext->CoreClockHz, (LONG)actualCore);
            }
            prevLvl = InterlockedExchange(&Ext->GpuClkBoosted, TargetLevel);
            if (TargetLevel > prevLvl) {
                (VOID)InterlockedIncrement64(&Ext->GpuClkBoostUpCount);
            } else if (TargetLevel < prevLvl) {
                (VOID)InterlockedIncrement64(&Ext->GpuClkBoostDnCount);
            }
        }
    }

    (VOID)KeSetEvent(&Ext->MboxLockEvent, 0, FALSE);
    KeLeaveCriticalRegion();
}

_Use_decl_annotations_
static VOID
Vc7GpuClkWorkItemRoutine(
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
    idleEvt = &ext->GpuClkWorkIdleEvent;

    for (;;) {
        LONG desired;
        LONG applied;

        if (ReadAcquire(&ext->GpuClkReady) == 0L || !ext->Started || ext->Removing) {
            (VOID)InterlockedExchange(&ext->GpuClkWorkQueued, 0L);
            break;
        }

        desired = ReadAcquire(&ext->GpuClkDesiredBoost);
        applied = ReadAcquire(&ext->GpuClkBoosted);
        if (desired == applied) {
            (VOID)InterlockedExchange(&ext->GpuClkWorkQueued, 0L);
            if (ReadAcquire(&ext->GpuClkReady) == 0L || !ext->Started || ext->Removing ||
                ReadAcquire(&ext->GpuClkDesiredBoost) == ReadAcquire(&ext->GpuClkBoosted)) {
                break;
            }
            if (InterlockedCompareExchange(&ext->GpuClkWorkQueued, 1L, 0L) != 0L) {
                break;
            }
            continue;
        }

        Vc7GpuClkApplyTarget(ext, desired);
        /* If VPU rejected or transiently timed out without updating GpuClkBoosted, stop spinning */
        if (ReadAcquire(&ext->GpuClkBoosted) != desired &&
            ReadAcquire(&ext->GpuClkDesiredBoost) == desired) {
            (VOID)InterlockedExchange(&ext->GpuClkWorkQueued, 0L);
            break;
        }
    }

    Vc7WorkRundownRelease(&ext->GpuClkWorkActive, idleEvt);
}

_IRQL_requires_max_(DISPATCH_LEVEL)
static VOID
Vc7GpuClkQueueWorkItem(
    _Inout_ PVC7_DEVICE_EXTENSION Ext
)
{
    if (Ext == NULL || Ext->ClkWorkItem == NULL ||
        ReadAcquire(&Ext->GpuClkReady) == 0L || !Ext->Started || Ext->Removing) {
        return;
    }
    if (!Vc7WorkRundownTryAcquire(&Ext->GpuClkWorkActive)) {
        return;
    }
    if (ReadAcquire(&Ext->GpuClkReady) == 0L || !Ext->Started || Ext->Removing) {
        Vc7WorkRundownRelease(&Ext->GpuClkWorkActive, &Ext->GpuClkWorkIdleEvent);
        return;
    }
    if (InterlockedCompareExchange(&Ext->GpuClkWorkQueued, 1L, 0L) == 0L) {
        IoQueueWorkItem(Ext->ClkWorkItem, Vc7GpuClkWorkItemRoutine, CriticalWorkQueue, Ext);
    } else {
        Vc7WorkRundownRelease(&Ext->GpuClkWorkActive, &Ext->GpuClkWorkIdleEvent);
    }
}

_Use_decl_annotations_
VOID
Vc7GpuClkIdleTimerCallback(
    PEX_TIMER Timer,
    PVOID Context
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)Context;
    ULONGLONG curJobs;
    BOOLEAN hwBusy;

    UNREFERENCED_PARAMETER(Timer);
    if (ext == NULL) {
        return;
    }

    (VOID)InterlockedExchange(&ext->GpuClkTimerArmed, 0L);

    if (ReadAcquire(&ext->GpuClkReady) == 0L || !ext->Started || ext->Removing ||
        ReadAcquire(&ext->GpuClkDesiredBoost) == 0L) {
        return;
    }

    if (ext->StablePowerState) {
        (VOID)InterlockedExchange(&ext->GpuClkIdleStreak, 0L);
        if (InterlockedCompareExchange(&ext->GpuClkTimerArmed, 1L, 0L) == 0L) {
            (VOID)ExSetTimer(ext->ClkIdleTimer, VC7_GPU_CLK_IDLE_TICK_100NS, 0LL, NULL);
        }
        return;
    }

    /* BD-05: Track shader/3D/compute jobs only (Node0ClJobs + Node0CsdJobs), excluding
     * lightweight V3D Hub TFU DMA packets so 60 Hz video playback settles cleanly to 500 MHz! */
    curJobs = (ULONGLONG)ReadNoFence64(&ext->Node0ClJobs) +
              (ULONGLONG)ReadNoFence64(&ext->Node0CsdJobs);

    /* Never downclock while a 3D/CSD shader pass is actively executing on V3D Core 0 */
    hwBusy = (ReadNoFence(&ext->Node0ActiveHw) == VC7_NODE0_HW_CORE0);

    if (hwBusy || curJobs != ext->GpuClkLastSeenJobs) {
        ext->GpuClkLastSeenJobs = curJobs;
        (VOID)InterlockedExchange(&ext->GpuClkIdleStreak, 0L);
        if (ReadAcquire(&ext->GpuClkReady) != 0L && ext->Started && !ext->Removing &&
            InterlockedCompareExchange(&ext->GpuClkTimerArmed, 1L, 0L) == 0L) {
            (VOID)ExSetTimer(ext->ClkIdleTimer, VC7_GPU_CLK_IDLE_TICK_100NS, 0LL, NULL);
        }
        return;
    }

    if ((ULONG)InterlockedIncrement(&ext->GpuClkIdleStreak) < ext->GpuClkIdleTicksMax) {
        if (ReadAcquire(&ext->GpuClkReady) != 0L && ext->Started && !ext->Removing &&
            InterlockedCompareExchange(&ext->GpuClkTimerArmed, 1L, 0L) == 0L) {
            (VOID)ExSetTimer(ext->ClkIdleTimer, VC7_GPU_CLK_IDLE_TICK_100NS, 0LL, NULL);
        }
        return;
    }

    /* Idle hysteresis elapsed: request downclock to Level 0 (500 MHz) and leave timer disarmed */
    (VOID)InterlockedExchange(&ext->GpuClkIdleStreak, 0L);
    (VOID)InterlockedExchange(&ext->GpuClkDesiredBoost, VC7_GPU_CLK_LEVEL_MIN);

    /* Close tiny race where Node 0 kicked a new Core 0 shader job right as we cleared DesiredBoost */
    if (ReadAcquire(&ext->Node0ActiveHw) == VC7_NODE0_HW_CORE0) {
        (VOID)InterlockedExchange(&ext->GpuClkDesiredBoost, VC7_GPU_CLK_LEVEL_MID);
        if (ReadAcquire(&ext->GpuClkReady) != 0L && ext->Started && !ext->Removing &&
            InterlockedCompareExchange(&ext->GpuClkTimerArmed, 1L, 0L) == 0L) {
            (VOID)ExSetTimer(ext->ClkIdleTimer, VC7_GPU_CLK_IDLE_TICK_100NS, 0LL, NULL);
        }
        return;
    }

    Vc7GpuClkQueueWorkItem(ext);
}

_Use_decl_annotations_
VOID
Vc7GpuClkRequestLevel(
    PVC7_DEVICE_EXTENSION Ext,
    LONG DesiredLevel
)
{
    LONG prevDesired;

    if (Ext == NULL || ReadAcquire(&Ext->GpuClkReady) == 0L ||
        !Ext->Started || Ext->Removing || Ext->ClkWorkItem == NULL) {
        return;
    }

    if (DesiredLevel < VC7_GPU_CLK_LEVEL_MID) {
        DesiredLevel = VC7_GPU_CLK_LEVEL_MID;
    } else if (DesiredLevel > VC7_GPU_CLK_LEVEL_MAX) {
        DesiredLevel = VC7_GPU_CLK_LEVEL_MAX;
    }

    (VOID)InterlockedExchange(&Ext->GpuClkIdleStreak, 0L);

    for (;;) {
        prevDesired = ReadAcquire(&Ext->GpuClkDesiredBoost);
        if (prevDesired >= DesiredLevel) {
            break;
        }
        if (InterlockedCompareExchange(&Ext->GpuClkDesiredBoost, DesiredLevel, prevDesired) == prevDesired) {
            break;
        }
    }

    if (prevDesired == 0L) {
        Ext->GpuClkLastSeenJobs =
            (ULONGLONG)ReadNoFence64(&Ext->Node0ClJobs) +
            (ULONGLONG)ReadNoFence64(&Ext->Node0CsdJobs);

        if (Ext->ClkIdleTimer != NULL &&
            InterlockedCompareExchange(&Ext->GpuClkTimerArmed, 1L, 0L) == 0L) {
            (VOID)ExSetTimer(Ext->ClkIdleTimer, VC7_GPU_CLK_IDLE_TICK_100NS, 0LL, NULL);
        }
    }

    if (ReadAcquire(&Ext->GpuClkDesiredBoost) != ReadAcquire(&Ext->GpuClkBoosted)) {
        Vc7GpuClkQueueWorkItem(Ext);
    }
}

_Use_decl_annotations_
VOID
Vc7GpuClkRequestBoost(
    PVC7_DEVICE_EXTENSION Ext
)
{
    Vc7GpuClkRequestLevel(Ext, VC7_GPU_CLK_LEVEL_MAX);
}

_Use_decl_annotations_
VOID
Vc7GpuClkInitialize(
    PVC7_DEVICE_EXTENSION Ext
)
{
    ULONG v3dMin = 0, v3dMax = 0, v3dCur = 0;
    ULONG coreMin = 0, coreMax = 0, coreCur = 0;
    ULONG overrideV3dMHz;
    ULONG overrideCoreMHz;
    BOOLEAN canScale;

    if (Ext == NULL) {
        return;
    }

    (VOID)Vc7MboxQueryClockRate(RPI_CLK_ID_V3D, RPI_FIRMWARE_TAG_GET_MIN_CLOCK_RATE, &v3dMin);
    (VOID)Vc7MboxQueryClockRate(RPI_CLK_ID_V3D, RPI_FIRMWARE_TAG_GET_MAX_CLOCK_RATE, &v3dMax);
    (VOID)Vc7MboxQueryClockRate(RPI_CLK_ID_V3D, RPI_FIRMWARE_TAG_GET_CLOCK_RATE, &v3dCur);
    if (v3dCur == 0UL) {
        (VOID)Vc7MboxQueryClockRate(RPI_CLK_ID_V3D, RPI_FIRMWARE_TAG_GET_CLOCK_MEASURED, &v3dCur);
    }
    if (v3dMin == 0UL) {
        v3dMin = (v3dCur != 0UL) ? v3dCur : 500000000UL;
    }
    if (v3dMax < v3dMin) {
        v3dMax = v3dMin;
    }
    if (v3dCur == 0UL) {
        v3dCur = v3dMin;
    }

    (VOID)Vc7MboxQueryClockRate(RPI_CLK_ID_CORE, RPI_FIRMWARE_TAG_GET_MIN_CLOCK_RATE, &coreMin);
    (VOID)Vc7MboxQueryClockRate(RPI_CLK_ID_CORE, RPI_FIRMWARE_TAG_GET_MAX_CLOCK_RATE, &coreMax);
    (VOID)Vc7MboxQueryClockRate(RPI_CLK_ID_CORE, RPI_FIRMWARE_TAG_GET_CLOCK_RATE, &coreCur);
    if (coreMin == 0UL) {
        coreMin = (coreCur != 0UL) ? coreCur : 500000000UL;
    }
    if (coreMax < coreMin) {
        coreMax = coreMin;
    }
    if (coreCur == 0UL) {
        coreCur = coreMin;
    }

    Ext->V3dMinClockHz   = v3dMin;
    Ext->V3dMaxClockHz   = v3dMax;
    Ext->V3dBoostClockHz = v3dMax;
    (VOID)InterlockedExchange((volatile LONG *)&Ext->V3dClockHz, (LONG)v3dCur);

    Ext->CoreMinClockHz   = coreMin;
    Ext->CoreMaxClockHz   = coreMax;
    Ext->CoreBoostClockHz = coreMax;
    if (Ext->CoreFloorClockHz < coreMin) {
        (VOID)InterlockedExchange((volatile LONG *)&Ext->CoreFloorClockHz, (LONG)coreMin);
    }
    (VOID)InterlockedExchange((volatile LONG *)&Ext->CoreClockHz, (LONG)coreCur);

    /* Optional registry boost-cap overrides (in MHz; 0 = firmware-advertised max) */
    overrideV3dMHz = Vc7ReadServiceParamDword(L"V3dBoostClockMHz", 0UL);
    if (overrideV3dMHz > 0UL && overrideV3dMHz <= 4000UL) {
        ULONG hz = overrideV3dMHz * 1000000UL;
        if (hz < Ext->V3dMinClockHz) { hz = Ext->V3dMinClockHz; }
        if (hz > Ext->V3dMaxClockHz) { hz = Ext->V3dMaxClockHz; }
        Ext->V3dBoostClockHz = hz;
    }

    overrideCoreMHz = Vc7ReadServiceParamDword(L"CoreBoostClockMHz", 0UL);
    if (overrideCoreMHz > 0UL && overrideCoreMHz <= 4000UL) {
        ULONG hz = overrideCoreMHz * 1000000UL;
        if (hz < Ext->CoreMinClockHz) { hz = Ext->CoreMinClockHz; }
        if (hz > Ext->CoreMaxClockHz) { hz = Ext->CoreMaxClockHz; }
        Ext->CoreBoostClockHz = hz;
    }

    /* BD-05: Intermediate 650 MHz V3D & CORE step for light single-pass composition */
    Ext->V3dMidClockHz = 650000000UL;
    if (Ext->V3dMidClockHz <= Ext->V3dMinClockHz || Ext->V3dMidClockHz >= Ext->V3dBoostClockHz) {
        Ext->V3dMidClockHz = Ext->V3dMinClockHz + ((Ext->V3dBoostClockHz - Ext->V3dMinClockHz) / 2UL);
    }
    {
        ULONG cFloor = (ULONG)ReadAcquire((volatile LONG *)&Ext->CoreFloorClockHz);
        if (cFloor < Ext->CoreMinClockHz) { cFloor = Ext->CoreMinClockHz; }
        Ext->CoreMidClockHz = 650000000UL;
        if (Ext->CoreMidClockHz <= cFloor || Ext->CoreMidClockHz >= Ext->CoreBoostClockHz) {
            Ext->CoreMidClockHz = cFloor + ((Ext->CoreBoostClockHz > cFloor)
                                                ? ((Ext->CoreBoostClockHz - cFloor) / 2UL)
                                                : 0UL);
        }
    }

    (VOID)InterlockedExchange(&Ext->GpuClkDesiredBoost, 0L);
    (VOID)InterlockedExchange(&Ext->GpuClkBoosted, 0L);
    (VOID)InterlockedExchange(&Ext->GpuClkIdleStreak, 0L);
    (VOID)InterlockedExchange(&Ext->GpuClkTimerArmed, 0L);
    (VOID)InterlockedExchange64(&Ext->GpuClkLast3dSubmit100ns, 0LL);
    Ext->GpuClkLastSeenJobs = 0ULL;

    canScale = (Ext->V3dBoostClockHz > Ext->V3dMinClockHz) ||
               (Ext->CoreBoostClockHz > Ext->CoreFloorClockHz);
    if (Ext->FullWddmMode && Ext->DynClkEnabled && canScale &&
        Ext->ClkIdleTimer != NULL && Ext->ClkWorkItem != NULL) {
        Vc7WorkRundownArm(
            &Ext->GpuClkWorkActive,
            &Ext->GpuClkWorkBiasHeld,
            &Ext->GpuClkWorkQueued,
            &Ext->GpuClkWorkIdleEvent
        );
        (VOID)InterlockedExchange(&Ext->GpuClkReady, 1L);
    } else {
        (VOID)InterlockedExchange(&Ext->GpuClkReady, 0L);
    }
}

_Use_decl_annotations_
VOID
Vc7GpuClkSuspend(
    PVC7_DEVICE_EXTENSION Ext
)
{
    if (Ext == NULL) {
        return;
    }

    (VOID)InterlockedExchange(&Ext->GpuClkReady, 0L);
    (VOID)InterlockedExchange(&Ext->GpuClkDesiredBoost, 0L);
    (VOID)InterlockedExchange(&Ext->GpuClkIdleStreak, 0L);

    if (Ext->ClkIdleTimer != NULL) {
        (VOID)ExCancelTimer(Ext->ClkIdleTimer, NULL);
        (VOID)InterlockedExchange(&Ext->GpuClkTimerArmed, 0L);
    }

    KeFlushQueuedDpcs();
    Vc7WorkRundownDrain(&Ext->GpuClkWorkActive, &Ext->GpuClkWorkBiasHeld, &Ext->GpuClkWorkIdleEvent);

    if (InterlockedCompareExchange(&Ext->GpuClkBoosted, 0L, 0L) != 0L) {
        Vc7GpuClkApplyTarget(Ext, FALSE);
    }
}

_Use_decl_annotations_
VOID
Vc7GpuClkResume(
    PVC7_DEVICE_EXTENSION Ext
)
{
    BOOLEAN canScale;
    if (Ext == NULL) {
        return;
    }

    canScale = (Ext->V3dBoostClockHz > Ext->V3dMinClockHz) ||
               (Ext->CoreBoostClockHz > Ext->CoreFloorClockHz);
    if (Ext->FullWddmMode && Ext->DynClkEnabled && canScale &&
        Ext->ClkIdleTimer != NULL && Ext->ClkWorkItem != NULL) {
        Vc7WorkRundownArm(
            &Ext->GpuClkWorkActive,
            &Ext->GpuClkWorkBiasHeld,
            &Ext->GpuClkWorkQueued,
            &Ext->GpuClkWorkIdleEvent
        );
        (VOID)InterlockedExchange(&Ext->GpuClkReady, 1L);
        if (Ext->StablePowerState) {
            Vc7GpuClkRequestBoost(Ext);
        }
    }
}

_Use_decl_annotations_
VOID
Vc7GpuClkShutdown(
    PVC7_DEVICE_EXTENSION Ext
)
{
    Vc7GpuClkSuspend(Ext);
}
