/*
 * RasPutWin - Raspberry Pi RP1 DesignWare dw_apb_i2c SpbCx 1.1 Driver (rp1i2c.sys)
 *
 * Matches: ACPI\VEN_RP1B&DEV_0004, ACPI\RP1B0004 (I2C0..I2C6, 7 instances)
 * Native Windows 11 SpbCx 1.1 I2C controller driver using RP1_CLK_SYS (200 MHz),
 * supporting 100 kHz Standard / 400 kHz Fast / 1 MHz Fast-Plus speeds, 7-bit & 10-bit
 * addressing, Read, Write, and atomic Repeated-START Sequence transfers.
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

#define RP1_I2C_SYS_CLK_HZ              200000000UL
#define RP1_I2C_MIN_WINDOW_BYTES        0x100UL
#define RP1_I2C_COMP_TYPE_EXPECTED      0x44570140UL

/* DesignWare APB I2C Register Offsets */
#define DW_IC_CON                       0x00UL
#define DW_IC_TAR                       0x04UL
#define DW_IC_DATA_CMD                  0x10UL
#define DW_IC_SS_SCL_HCNT               0x14UL
#define DW_IC_SS_SCL_LCNT               0x18UL
#define DW_IC_FS_SCL_HCNT               0x1CUL
#define DW_IC_FS_SCL_LCNT               0x20UL
#define DW_IC_INTR_MASK                 0x30UL
#define DW_IC_RAW_INTR_STAT             0x34UL
#define DW_IC_CLR_INTR                  0x40UL
#define DW_IC_CLR_TX_ABRT               0x54UL
#define DW_IC_ENABLE                    0x6CUL
#define DW_IC_STATUS                    0x70UL
#define DW_IC_TXFLR                     0x74UL
#define DW_IC_RXFLR                     0x78UL
#define DW_IC_SDA_HOLD                  0x7CUL
#define DW_IC_TX_ABRT_SOURCE            0x80UL
#define DW_IC_ENABLE_STATUS             0x9CUL
#define DW_IC_COMP_PARAM_1              0xF4UL
#define DW_IC_COMP_TYPE                 0xFCUL

/* DW_IC_CON bits */
#define DW_IC_CON_MASTER                (1UL << 0)
#define DW_IC_CON_SPEED_STD             (1UL << 1)
#define DW_IC_CON_SPEED_FAST            (2UL << 1)
#define DW_IC_CON_10BITADDR_MASTER      (1UL << 4)
#define DW_IC_CON_RESTART_EN            (1UL << 5)
#define DW_IC_CON_SLAVE_DISABLE         (1UL << 6)

/* DW_IC_TAR bits */
#define DW_IC_TAR_ADDR_MASK             0x03FFUL
#define DW_IC_TAR_10BITADDR_MASTER      (1UL << 12)

/* DW_IC_DATA_CMD bits */
#define DW_IC_DATA_CMD_READ             (1UL << 8)
#define DW_IC_DATA_CMD_STOP             (1UL << 9)
#define DW_IC_DATA_CMD_RESTART          (1UL << 10)

/* DW_IC_RAW_INTR_STAT / TX_ABRT */
#define DW_IC_INTR_TX_ABRT              (1UL << 6)
#define DW_IC_ABRT_ADDR_NOACK_MASK      0x00000007UL

/* DW_IC_STATUS bits */
#define DW_IC_STATUS_TFNF               (1UL << 1)
#define DW_IC_STATUS_TFE                (1UL << 2)
#define DW_IC_STATUS_RFNE               (1UL << 3)
#define DW_IC_STATUS_MST_ACTIVITY       (1UL << 5)

#define DW_IC_ENABLE_POLL_MAX_US        5000UL
#define DW_IC_XFER_POLL_MAX_US          250000UL
#define DW_IC_SPIN_THRESHOLD_US         100UL

typedef struct _RP1_I2C_CONTEXT {
    WDFDEVICE                 Device;
    PHYSICAL_ADDRESS          MmioPhys;
    PVOID                     MmioVirt;
    SIZE_T                    MmioLength;
    ULONG                     ControllerIndex;
    ULONG                     TxFifoDepth;
    ULONG                     RxFifoDepth;
    WDFWAITLOCK               BusLock;
    WDFDEVICE                 ControlDevice;
    WDFQUEUE                  ControlQueue;
    KSPIN_LOCK                PinMuxLock;
    WDFIOTARGET               GpioTarget;
    RP1_GPIO_PINMUX_INTERFACE GpioMuxIf;
    BOOLEAN                   HasGpioMuxIf;
    PVOID                     GpioNotifyEntry;
} RP1_I2C_CONTEXT, *PRP1_I2C_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(RP1_I2C_CONTEXT, Rp1I2cGetContext);

typedef struct _RP1_I2C_CTL_CONTEXT {
    KSPIN_LOCK       Lock;
    PRP1_I2C_CONTEXT I2cCtx;
    ULONG            RawClaimCount;
} RP1_I2C_CTL_CONTEXT, *PRP1_I2C_CTL_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(RP1_I2C_CTL_CONTEXT, Rp1I2cGetCtlContext);

typedef struct _RP1_I2C_FILE_CONTEXT {
    BOOLEAN PinsClaimed;
} RP1_I2C_FILE_CONTEXT, *PRP1_I2C_FILE_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(RP1_I2C_FILE_CONTEXT, Rp1I2cGetFileContext);

typedef struct _RP1_I2C_TARGET_CONTEXT {
    ULONG   BusSpeedHz;
    USHORT  SlaveAddress;
    BOOLEAN Is10Bit;
    BOOLEAN PinsClaimed;
} RP1_I2C_TARGET_CONTEXT, *PRP1_I2C_TARGET_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(RP1_I2C_TARGET_CONTEXT, Rp1I2cGetTargetContext);

DRIVER_INITIALIZE DriverEntry;
EVT_WDF_DRIVER_DEVICE_ADD Rp1I2cEvtDeviceAdd;
EVT_WDF_DEVICE_PREPARE_HARDWARE Rp1I2cEvtPrepareHardware;
EVT_WDF_DEVICE_RELEASE_HARDWARE Rp1I2cEvtReleaseHardware;
EVT_WDF_DEVICE_D0_EXIT Rp1I2cEvtD0Exit;

EVT_SPB_TARGET_CONNECT Rp1I2cEvtTargetConnect;
EVT_SPB_TARGET_DISCONNECT Rp1I2cEvtTargetDisconnect;
EVT_SPB_CONTROLLER_LOCK Rp1I2cEvtControllerLock;
EVT_SPB_CONTROLLER_UNLOCK Rp1I2cEvtControllerUnlock;
EVT_SPB_CONTROLLER_READ Rp1I2cEvtIoRead;
EVT_SPB_CONTROLLER_WRITE Rp1I2cEvtIoWrite;
EVT_SPB_CONTROLLER_SEQUENCE Rp1I2cEvtIoSequence;

static __forceinline ULONG
I2cRead32(_In_ PRP1_I2C_CONTEXT Ctx, _In_ ULONG Offset)
{
    return READ_REGISTER_ULONG((volatile ULONG *)((PUCHAR)Ctx->MmioVirt + Offset));
}

static __forceinline VOID
I2cWrite32(_In_ PRP1_I2C_CONTEXT Ctx, _In_ ULONG Offset, _In_ ULONG Value)
{
    WRITE_REGISTER_ULONG((volatile ULONG *)((PUCHAR)Ctx->MmioVirt + Offset), Value);
}

static ULONG
Rp1I2cIdentifyIndex(_In_ PHYSICAL_ADDRESS PhysAddr)
{
    ULONG barOff = (ULONG)(PhysAddr.QuadPart & 0x003FFFFFULL);
    if (barOff >= 0x70000UL && barOff <= 0x88000UL && ((barOff - 0x70000UL) % 0x4000UL) == 0UL) {
        return (barOff - 0x70000UL) / 0x4000UL;
    }
    return 0xFFFFFFFFUL;
}

static DRIVER_NOTIFICATION_CALLBACK_ROUTINE Rp1I2cGpioNotification;
static EVT_WDF_IO_TARGET_QUERY_REMOVE Rp1I2cEvtGpioTargetQueryRemove;
static EVT_WDF_IO_TARGET_REMOVE_CANCELED Rp1I2cEvtGpioTargetRemoveCanceled;
static EVT_WDF_IO_TARGET_REMOVE_COMPLETE Rp1I2cEvtGpioTargetRemoveComplete;

static VOID
Rp1I2cDropGpioMuxIf(_In_ PRP1_I2C_CONTEXT Ctx)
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
Rp1I2cEvtGpioTargetQueryRemove(WDFIOTARGET IoTarget)
{
    PRP1_I2C_CONTEXT ctx = Rp1I2cGetContext(WdfIoTargetGetDevice(IoTarget));
    Rp1I2cDropGpioMuxIf(ctx);
    WdfIoTargetCloseForQueryRemove(IoTarget);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static VOID
Rp1I2cEvtGpioTargetRemoveCanceled(WDFIOTARGET IoTarget)
{
    PRP1_I2C_CONTEXT ctx = Rp1I2cGetContext(WdfIoTargetGetDevice(IoTarget));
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
Rp1I2cEvtGpioTargetRemoveComplete(WDFIOTARGET IoTarget)
{
    PRP1_I2C_CONTEXT ctx = Rp1I2cGetContext(WdfIoTargetGetDevice(IoTarget));
    Rp1I2cDropGpioMuxIf(ctx);
    WdfIoTargetClose(IoTarget);
}

_Use_decl_annotations_
static NTSTATUS
Rp1I2cGpioNotification(
    PVOID NotificationStructure,
    PVOID Context
)
{
    PDEVICE_INTERFACE_CHANGE_NOTIFICATION notif = (PDEVICE_INTERFACE_CHANGE_NOTIFICATION)NotificationStructure;
    PRP1_I2C_CONTEXT ctx = (PRP1_I2C_CONTEXT)Context;
    WDF_IO_TARGET_OPEN_PARAMS openParams;
    RP1_GPIO_PINMUX_INTERFACE muxIf;
    KIRQL oldIrql;
    NTSTATUS status;

    if (notif == NULL || ctx == NULL || ctx->Device == NULL) {
        return STATUS_SUCCESS;
    }
    if (IsEqualGUID(&notif->Event, &GUID_DEVICE_INTERFACE_REMOVAL)) {
        Rp1I2cDropGpioMuxIf(ctx);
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
        openParams.EvtIoTargetQueryRemove = Rp1I2cEvtGpioTargetQueryRemove;
        openParams.EvtIoTargetRemoveCanceled = Rp1I2cEvtGpioTargetRemoveCanceled;
        openParams.EvtIoTargetRemoveComplete = Rp1I2cEvtGpioTargetRemoveComplete;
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
Rp1I2cClaimBusPins(
    _In_ PRP1_I2C_CONTEXT Ctx,
    _In_ ULONG OwnerTag
)
{
    RP1_PINMUX_PIN_DESC pins[2];
    RP1_GPIO_PINMUX_INTERFACE muxIf;
    BOOLEAN hasIf;
    KIRQL oldIrql;

    if (Ctx->ControllerIndex >= 4UL) {
        return STATUS_ACCESS_DENIED;
    }

    pins[0].Pin     = Ctx->ControllerIndex * 2UL;
    pins[0].FuncSel = RP1_GPIO_FSEL_ALT3;
    pins[0].Pull    = RP1_GPIO_PULL_UP;
    pins[1].Pin     = (Ctx->ControllerIndex * 2UL) + 1UL;
    pins[1].FuncSel = RP1_GPIO_FSEL_ALT3;
    pins[1].Pull    = RP1_GPIO_PULL_UP;

    KeAcquireSpinLock(&Ctx->PinMuxLock, &oldIrql);
    hasIf = Ctx->HasGpioMuxIf;
    muxIf = Ctx->GpioMuxIf;
    KeReleaseSpinLock(&Ctx->PinMuxLock, oldIrql);

    if (!hasIf || muxIf.ClaimPins == NULL) {
        return STATUS_DEVICE_NOT_READY;
    }
    return muxIf.ClaimPins(muxIf.InterfaceHeader.Context, OwnerTag, pins, 2UL);
}

_IRQL_requires_max_(DISPATCH_LEVEL)
static VOID
Rp1I2cReleaseBusPins(
    _In_ PRP1_I2C_CONTEXT Ctx,
    _In_ ULONG OwnerTag
)
{
    ULONG pinNums[2];
    RP1_GPIO_PINMUX_INTERFACE muxIf;
    BOOLEAN hasIf;
    KIRQL oldIrql;

    if (Ctx->ControllerIndex >= 4UL) {
        return;
    }

    pinNums[0] = Ctx->ControllerIndex * 2UL;
    pinNums[1] = (Ctx->ControllerIndex * 2UL) + 1UL;

    KeAcquireSpinLock(&Ctx->PinMuxLock, &oldIrql);
    hasIf = Ctx->HasGpioMuxIf;
    muxIf = Ctx->GpioMuxIf;
    KeReleaseSpinLock(&Ctx->PinMuxLock, oldIrql);

    if (hasIf && muxIf.ReleasePins != NULL) {
        muxIf.ReleasePins(muxIf.InterfaceHeader.Context, OwnerTag, pinNums, 2UL);
    }
}

static NTSTATUS
Rp1I2cDisable(_In_ PRP1_I2C_CONTEXT Ctx)
{
    /* If controller is currently enabled and busy (e.g. post-timeout), issue DesignWare ABORT first */
    if ((I2cRead32(Ctx, DW_IC_ENABLE_STATUS) & 1UL) != 0UL &&
        (I2cRead32(Ctx, DW_IC_STATUS) & DW_IC_STATUS_MST_ACTIVITY) != 0UL) {
        I2cWrite32(Ctx, DW_IC_ENABLE, 0x3UL); /* ENABLE | ABORT */
        __dsb(_ARM64_BARRIER_SY);
        for (ULONG us = 0; us < 5000UL; us++) {
            if ((I2cRead32(Ctx, DW_IC_ENABLE) & 0x2UL) == 0UL) {
                break;
            }
            KeStallExecutionProcessor(1);
        }
        (VOID)I2cRead32(Ctx, DW_IC_CLR_TX_ABRT);
    }

    I2cWrite32(Ctx, DW_IC_ENABLE, 0UL);
    __dsb(_ARM64_BARRIER_SY);

    for (ULONG us = 0; us < DW_IC_ENABLE_POLL_MAX_US; us++) {
        if ((I2cRead32(Ctx, DW_IC_ENABLE_STATUS) & 1UL) == 0UL) {
            return STATUS_SUCCESS;
        }
        KeStallExecutionProcessor(1);
    }
    return STATUS_IO_TIMEOUT;
}

static VOID
Rp1I2cPollWaitStep(_Inout_ PULONG WaitedUs)
{
    if (*WaitedUs < DW_IC_SPIN_THRESHOLD_US) {
        KeStallExecutionProcessor(1);
        (*WaitedUs)++;
    } else {
        LARGE_INTEGER delay;
        delay.QuadPart = -1000LL; /* 100 us */
        KeDelayExecutionThread(KernelMode, FALSE, &delay);
        *WaitedUs += 100UL;
    }
}

static NTSTATUS
Rp1I2cWaitIdle(_In_ PRP1_I2C_CONTEXT Ctx, _In_opt_ WDFREQUEST OptRequest)
{
    ULONG waitedUs = 0;
    while (waitedUs < DW_IC_XFER_POLL_MAX_US) {
        ULONG st = I2cRead32(Ctx, DW_IC_STATUS);
        if ((st & DW_IC_STATUS_TFE) != 0UL && (st & DW_IC_STATUS_MST_ACTIVITY) == 0UL) {
            return STATUS_SUCCESS;
        }
        if ((I2cRead32(Ctx, DW_IC_RAW_INTR_STAT) & DW_IC_INTR_TX_ABRT) != 0UL) {
            return STATUS_UNSUCCESSFUL;
        }
        if (OptRequest != NULL && WdfRequestIsCanceled(OptRequest)) {
            return STATUS_CANCELLED;
        }
        Rp1I2cPollWaitStep(&waitedUs);
    }
    return STATUS_IO_TIMEOUT;
}

static NTSTATUS
Rp1I2cMapAbortStatus(_In_ PRP1_I2C_CONTEXT Ctx)
{
    ULONG abrt = I2cRead32(Ctx, DW_IC_TX_ABRT_SOURCE);
    (VOID)I2cRead32(Ctx, DW_IC_CLR_TX_ABRT);

    if ((abrt & DW_IC_ABRT_ADDR_NOACK_MASK) != 0UL) {
        /*
         * Per Microsoft SpbCx / Windows.Devices.I2c contract, STATUS_NO_SUCH_FILE
         * maps to Win32 ERROR_FILE_NOT_FOUND -> I2cTransferStatus::SlaveAddressNotAcknowledged.
         */
        return STATUS_NO_SUCH_FILE;
    }
    return STATUS_DATA_ERROR;
}

static NTSTATUS
Rp1I2cConfigureTarget(_In_ PRP1_I2C_CONTEXT Ctx, _In_ PRP1_I2C_TARGET_CONTEXT Target)
{
    NTSTATUS status;
    ULONG con;
    ULONG tar;

    status = Rp1I2cDisable(Ctx);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    con = DW_IC_CON_MASTER | DW_IC_CON_SLAVE_DISABLE | DW_IC_CON_RESTART_EN;
    if (Target->Is10Bit) {
        con |= DW_IC_CON_10BITADDR_MASTER;
    }

    /*
     * Program SCL timing derived from 200 MHz RP1_CLK_SYS (with DW IC_FS_SPKLEN=12, IC_SS_SPKLEN=12):
     *   Period = (HCNT + 7 + SPKLEN) + (LCNT + 1) cycles @ 5 ns/cycle
     *   1 MHz Fast-Plus : HCNT=75,  LCNT=112 -> 207 cycles (~966 kHz, t_LOW=565 ns >= 500 ns)
     *   400 kHz Fast    : HCNT=185, LCNT=302 -> 507 cycles (~394 kHz, t_LOW=1515 ns >= 1300 ns)
     *   100 kHz Standard: HCNT=920, LCNT=1065 -> 2005 cycles (~99.8 kHz, t_LOW=5330 ns >= 4700 ns)
     */
    if (Target->BusSpeedHz >= 1000000UL) {
        con |= DW_IC_CON_SPEED_FAST;
        I2cWrite32(Ctx, DW_IC_FS_SCL_HCNT, 75UL);
        I2cWrite32(Ctx, DW_IC_FS_SCL_LCNT, 112UL);
        I2cWrite32(Ctx, DW_IC_SDA_HOLD, 24UL);
    } else if (Target->BusSpeedHz >= 400000UL) {
        con |= DW_IC_CON_SPEED_FAST;
        I2cWrite32(Ctx, DW_IC_FS_SCL_HCNT, 185UL);
        I2cWrite32(Ctx, DW_IC_FS_SCL_LCNT, 302UL);
        I2cWrite32(Ctx, DW_IC_SDA_HOLD, 60UL);
    } else {
        con |= DW_IC_CON_SPEED_STD;
        I2cWrite32(Ctx, DW_IC_SS_SCL_HCNT, 920UL);
        I2cWrite32(Ctx, DW_IC_SS_SCL_LCNT, 1065UL);
        I2cWrite32(Ctx, DW_IC_SDA_HOLD, 60UL);
    }

    tar = (ULONG)Target->SlaveAddress & DW_IC_TAR_ADDR_MASK;
    if (Target->Is10Bit) {
        tar |= DW_IC_TAR_10BITADDR_MASTER;
    }

    I2cWrite32(Ctx, DW_IC_CON, con);
    I2cWrite32(Ctx, DW_IC_TAR, tar);
    I2cWrite32(Ctx, DW_IC_INTR_MASK, 0UL);
    (VOID)I2cRead32(Ctx, DW_IC_CLR_INTR);
    I2cWrite32(Ctx, DW_IC_ENABLE, 1UL);
    __dsb(_ARM64_BARRIER_SY);
    return STATUS_SUCCESS;
}

static NTSTATUS
Rp1I2cExecuteTransfers(
    _In_ PRP1_I2C_CONTEXT Ctx,
    _In_ PRP1_I2C_TARGET_CONTEXT Target,
    _In_ SPBREQUEST Request,
    _In_ ULONG TransferCount,
    _Out_ PSIZE_T BytesTransferred
)
{
    NTSTATUS status;
    SIZE_T totalBytes = 0;
    ULONG maxRxInFlight = (Ctx->RxFifoDepth > 2UL) ? (Ctx->RxFifoDepth - 2UL) : 1UL;

    *BytesTransferred = 0;

    (VOID)WdfWaitLockAcquire(Ctx->BusLock, NULL);

    status = Rp1I2cConfigureTarget(Ctx, Target);
    if (!NT_SUCCESS(status)) {
        WdfWaitLockRelease(Ctx->BusLock);
        return status;
    }

    for (ULONG t = 0; t < TransferCount; t++) {
        SPB_TRANSFER_DESCRIPTOR xferDesc;
        PMDL mdlHead = NULL;
        SIZE_T remaining;
        BOOLEAN isRead;
        BOOLEAN needRestart = (t > 0UL);

        SPB_TRANSFER_DESCRIPTOR_INIT(&xferDesc);
        SpbRequestGetTransferParameters(Request, t, &xferDesc, &mdlHead);

        isRead = (xferDesc.Direction == SpbTransferDirectionFromDevice);
        remaining = xferDesc.TransferLength;

        if (xferDesc.DelayInUs > 0UL) {
            KeStallExecutionProcessor(min(xferDesc.DelayInUs, 50000UL));
        }
        if (remaining == 0) {
            continue;
        }
        if (mdlHead == NULL) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }

        if (isRead) {
            SIZE_T txRemaining = remaining;
            SIZE_T rxRemaining = remaining;
            PMDL rxMdl = mdlHead;
            SIZE_T rxMdlOff = 0;
            PUCHAR rxPtr = NULL;
            SIZE_T rxMdlLen = 0;
            ULONG stalledUs = 0;

            while (txRemaining > 0 || rxRemaining > 0) {
                BOOLEAN madeProgress = FALSE;

                /* Pump read commands while RX FIFO will not overflow */
                while (txRemaining > 0) {
                    SIZE_T outstandingReads = rxRemaining - txRemaining;
                    ULONG st = I2cRead32(Ctx, DW_IC_STATUS);
                    if ((st & DW_IC_STATUS_TFNF) == 0UL) {
                        break;
                    }
                    if (outstandingReads + I2cRead32(Ctx, DW_IC_RXFLR) >= maxRxInFlight) {
                        break;
                    }
                    ULONG cmd = DW_IC_DATA_CMD_READ;
                    if (needRestart) {
                        cmd |= DW_IC_DATA_CMD_RESTART;
                        needRestart = FALSE;
                    }
                    if (txRemaining == 1 && (t + 1UL) == TransferCount) {
                        cmd |= DW_IC_DATA_CMD_STOP;
                    }
                    I2cWrite32(Ctx, DW_IC_DATA_CMD, cmd);
                    txRemaining--;
                    madeProgress = TRUE;
                }

                /* Drain RX FIFO bytes into current MDL segment */
                while (rxRemaining > 0 && (I2cRead32(Ctx, DW_IC_STATUS) & DW_IC_STATUS_RFNE) != 0UL) {
                    while (rxMdl != NULL && rxMdlOff >= rxMdlLen) {
                        rxPtr = (PUCHAR)MmGetSystemAddressForMdlSafe(rxMdl, NormalPagePriority | MdlMappingNoExecute);
                        if (rxPtr == NULL) {
                            status = STATUS_INSUFFICIENT_RESOURCES;
                            goto DoneTransfer;
                        }
                        rxMdlLen = MmGetMdlByteCount(rxMdl);
                        rxMdlOff = 0;
                        if (rxMdlLen == 0) {
                            rxMdl = rxMdl->Next;
                        }
                    }
                    if (rxPtr == NULL || rxMdlOff >= rxMdlLen) {
                        status = STATUS_BUFFER_TOO_SMALL;
                        goto DoneTransfer;
                    }

                    rxPtr[rxMdlOff++] = (UCHAR)(I2cRead32(Ctx, DW_IC_DATA_CMD) & 0xFFUL);
                    rxRemaining--;
                    totalBytes++;
                    madeProgress = TRUE;
                    if (rxMdlOff >= rxMdlLen) {
                        rxMdl = rxMdl->Next;
                        rxPtr = NULL;
                        rxMdlLen = 0;
                        rxMdlOff = 0;
                    }
                }

                if ((I2cRead32(Ctx, DW_IC_RAW_INTR_STAT) & DW_IC_INTR_TX_ABRT) != 0UL) {
                    status = Rp1I2cMapAbortStatus(Ctx);
                    goto DoneTransfer;
                }

                if (madeProgress) {
                    stalledUs = 0;
                } else if (rxRemaining > 0) {
                    if (WdfRequestIsCanceled((WDFREQUEST)Request)) {
                        status = STATUS_CANCELLED;
                        goto DoneTransfer;
                    }
                    if (stalledUs >= DW_IC_XFER_POLL_MAX_US) {
                        status = STATUS_IO_TIMEOUT;
                        goto DoneTransfer;
                    }
                    Rp1I2cPollWaitStep(&stalledUs);
                }
            }
        } else {
            for (PMDL m = mdlHead; m != NULL && remaining > 0; m = m->Next) {
                ULONG segLen = MmGetMdlByteCount(m);
                PUCHAR ptr;

                if (segLen == 0UL) {
                    continue;
                }
                ptr = (PUCHAR)MmGetSystemAddressForMdlSafe(m, NormalPagePriority | MdlMappingNoExecute);
                if (ptr == NULL) {
                    status = STATUS_INSUFFICIENT_RESOURCES;
                    goto DoneTransfer;
                }

                ULONG take = (remaining < (SIZE_T)segLen) ? (ULONG)remaining : segLen;
                for (ULONG i = 0; i < take; i++) {
                    ULONG waitedUs = 0;
                    while ((I2cRead32(Ctx, DW_IC_STATUS) & DW_IC_STATUS_TFNF) == 0UL) {
                        if ((I2cRead32(Ctx, DW_IC_RAW_INTR_STAT) & DW_IC_INTR_TX_ABRT) != 0UL) {
                            status = Rp1I2cMapAbortStatus(Ctx);
                            goto DoneTransfer;
                        }
                        if (WdfRequestIsCanceled((WDFREQUEST)Request)) {
                            status = STATUS_CANCELLED;
                            goto DoneTransfer;
                        }
                        if (waitedUs >= DW_IC_XFER_POLL_MAX_US) {
                            status = STATUS_IO_TIMEOUT;
                            goto DoneTransfer;
                        }
                        Rp1I2cPollWaitStep(&waitedUs);
                    }

                    _Analysis_assume_(i < MmGetMdlByteCount(m));
                    ULONG cmd = (ULONG)ptr[i];
                    if (needRestart) {
                        cmd |= DW_IC_DATA_CMD_RESTART;
                        needRestart = FALSE;
                    }
                    if (remaining == 1 && (t + 1UL) == TransferCount) {
                        cmd |= DW_IC_DATA_CMD_STOP;
                    }
                    I2cWrite32(Ctx, DW_IC_DATA_CMD, cmd);
                    remaining--;
                    totalBytes++;
                }
            }
            if (remaining > 0) {
                status = STATUS_BUFFER_TOO_SMALL;
                goto DoneTransfer;
            }
        }
    }

    status = Rp1I2cWaitIdle(Ctx, (WDFREQUEST)Request);
    if (status == STATUS_UNSUCCESSFUL) {
        status = Rp1I2cMapAbortStatus(Ctx);
    }

DoneTransfer:
    (VOID)Rp1I2cDisable(Ctx);
    WdfWaitLockRelease(Ctx->BusLock);
    *BytesTransferred = NT_SUCCESS(status) ? totalBytes : 0;
    return status;
}

_Use_decl_annotations_
NTSTATUS
Rp1I2cEvtTargetConnect(
    WDFDEVICE Controller,
    SPBTARGET Target
)
{
    PRP1_I2C_CONTEXT ctx = Rp1I2cGetContext(Controller);
    PRP1_I2C_TARGET_CONTEXT tgt = Rp1I2cGetTargetContext(Target);
    SPB_CONNECTION_PARAMETERS connParams;
    PRH_QUERY_CONNECTION_PROPERTIES_OUTPUT_BUFFER rhOut;
    PNP_SERIAL_BUS_DESCRIPTOR busDesc;
    const UCHAR *raw;
    ULONG speed = 0;
    USHORT addr = 0;

    UNREFERENCED_PARAMETER(ctx);
    if (tgt == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    SPB_CONNECTION_PARAMETERS_INIT(&connParams);
    SpbTargetGetConnectionParameters(Target, &connParams);
    if (connParams.ConnectionParameters == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    rhOut = (PRH_QUERY_CONNECTION_PROPERTIES_OUTPUT_BUFFER)connParams.ConnectionParameters;
    if (rhOut->PropertiesLength < (sizeof(PNP_SERIAL_BUS_DESCRIPTOR) + 6UL)) {
        return STATUS_INVALID_PARAMETER;
    }

    raw = (const UCHAR *)rhOut->ConnectionProperties;
    RtlCopyMemory(&busDesc, raw, sizeof(busDesc));
    if (busDesc.SerialBusType != SERIAL_BUS_I2C_DESCRIPTOR_TYPE || busDesc.TypeDataLength < 6) {
        return STATUS_INVALID_PARAMETER;
    }

    RtlCopyMemory(&speed, raw + sizeof(PNP_SERIAL_BUS_DESCRIPTOR), sizeof(speed));
    RtlCopyMemory(&addr, raw + sizeof(PNP_SERIAL_BUS_DESCRIPTOR) + sizeof(speed), sizeof(addr));

    tgt->BusSpeedHz   = (speed != 0UL) ? speed : 100000UL;
    tgt->SlaveAddress = addr & 0x03FFU;
    tgt->Is10Bit      = ((busDesc.TypeSpecificFlags & 0x0001U) != 0U) ? TRUE : FALSE;
    tgt->PinsClaimed  = FALSE;

    /* rhproxy.sys ProbeSpbConnectionResource probes SlaveAddress == 0xFFFF during PrepareHardware */
    if (addr == 0xFFFFU) {
        return STATUS_SUCCESS;
    }

    {
        NTSTATUS status = Rp1I2cClaimBusPins(ctx, RP1_PIN_OWNER_MAKE(RP1_PIN_BUS_I2C, ctx->ControllerIndex));
        if (!NT_SUCCESS(status)) {
            return status;
        }
        tgt->PinsClaimed = TRUE;
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
VOID
Rp1I2cEvtTargetDisconnect(
    WDFDEVICE Controller,
    SPBTARGET Target
)
{
    PRP1_I2C_CONTEXT ctx = Rp1I2cGetContext(Controller);
    PRP1_I2C_TARGET_CONTEXT tgt = Rp1I2cGetTargetContext(Target);

    if (tgt != NULL && tgt->PinsClaimed) {
        Rp1I2cReleaseBusPins(ctx, RP1_PIN_OWNER_MAKE(RP1_PIN_BUS_I2C, ctx->ControllerIndex));
        tgt->PinsClaimed = FALSE;
    }
}

_Use_decl_annotations_
VOID
Rp1I2cEvtControllerLock(
    WDFDEVICE Controller,
    SPBTARGET Target,
    SPBREQUEST LockRequest
)
{
    UNREFERENCED_PARAMETER(Controller);
    UNREFERENCED_PARAMETER(Target);
    SpbRequestComplete(LockRequest, STATUS_SUCCESS);
}

_Use_decl_annotations_
VOID
Rp1I2cEvtControllerUnlock(
    WDFDEVICE Controller,
    SPBTARGET Target,
    SPBREQUEST UnlockRequest
)
{
    UNREFERENCED_PARAMETER(Controller);
    UNREFERENCED_PARAMETER(Target);
    SpbRequestComplete(UnlockRequest, STATUS_SUCCESS);
}

_Use_decl_annotations_
VOID
Rp1I2cEvtIoRead(
    WDFDEVICE Controller,
    SPBTARGET Target,
    SPBREQUEST Request,
    size_t Length
)
{
    UNREFERENCED_PARAMETER(Length);
    PRP1_I2C_CONTEXT ctx = Rp1I2cGetContext(Controller);
    PRP1_I2C_TARGET_CONTEXT tgt = Rp1I2cGetTargetContext(Target);
    SIZE_T done = 0;
    NTSTATUS status = Rp1I2cExecuteTransfers(ctx, tgt, Request, 1UL, &done);
    WdfRequestSetInformation((WDFREQUEST)Request, done);
    SpbRequestComplete(Request, status);
}

_Use_decl_annotations_
VOID
Rp1I2cEvtIoWrite(
    WDFDEVICE Controller,
    SPBTARGET Target,
    SPBREQUEST Request,
    size_t Length
)
{
    UNREFERENCED_PARAMETER(Length);
    PRP1_I2C_CONTEXT ctx = Rp1I2cGetContext(Controller);
    PRP1_I2C_TARGET_CONTEXT tgt = Rp1I2cGetTargetContext(Target);
    SIZE_T done = 0;
    NTSTATUS status = Rp1I2cExecuteTransfers(ctx, tgt, Request, 1UL, &done);
    WdfRequestSetInformation((WDFREQUEST)Request, done);
    SpbRequestComplete(Request, status);
}

_Use_decl_annotations_
VOID
Rp1I2cEvtIoSequence(
    WDFDEVICE Controller,
    SPBTARGET Target,
    SPBREQUEST Request,
    ULONG TransferCount
)
{
    PRP1_I2C_CONTEXT ctx = Rp1I2cGetContext(Controller);
    PRP1_I2C_TARGET_CONTEXT tgt = Rp1I2cGetTargetContext(Target);
    SIZE_T done = 0;
    NTSTATUS status = Rp1I2cExecuteTransfers(ctx, tgt, Request, TransferCount, &done);
    WdfRequestSetInformation((WDFREQUEST)Request, done);
    SpbRequestComplete(Request, status);
}

static NTSTATUS
Rp1I2cDirectTransfer(
    _In_ PRP1_I2C_CONTEXT Ctx,
    _In_ WDFREQUEST Request,
    _Inout_ PRP1_I2C_XFER_REQ Req
)
{
    RP1_I2C_TARGET_CONTEXT tgt;
    NTSTATUS status;
    ULONG maxRxInFlight = (Ctx->RxFifoDepth > 2UL) ? (Ctx->RxFifoDepth - 2UL) : 1UL;
    BOOLEAN needRestart = FALSE;

    if (Ctx->MmioVirt == NULL) {
        return STATUS_DEVICE_NOT_READY;
    }
    if ((Req->Flags & ~RP1_I2C_FLAG_10BIT) != 0U ||
        Req->WriteLen > RP1_I2C_IOCTL_MAX_BYTES || Req->ReadLen > RP1_I2C_IOCTL_MAX_BYTES ||
        (Req->WriteLen == 0UL && Req->ReadLen == 0UL)) {
        return STATUS_INVALID_PARAMETER;
    }

    RtlZeroMemory(&tgt, sizeof(tgt));
    tgt.Is10Bit      = ((Req->Flags & RP1_I2C_FLAG_10BIT) != 0U) ? TRUE : FALSE;
    if (Req->SlaveAddress > (tgt.Is10Bit ? 0x03FFU : 0x007FU)) {
        return STATUS_INVALID_PARAMETER;
    }
    tgt.SlaveAddress = Req->SlaveAddress;
    tgt.BusSpeedHz   = (Req->SpeedHz > 0UL) ? Req->SpeedHz : 100000UL;

    (VOID)WdfWaitLockAcquire(Ctx->BusLock, NULL);

    status = Rp1I2cConfigureTarget(Ctx, &tgt);
    if (!NT_SUCCESS(status)) {
        WdfWaitLockRelease(Ctx->BusLock);
        return status;
    }

    /* Optional Write phase */
    for (ULONG i = 0; i < Req->WriteLen; i++) {
        ULONG waitedUs = 0;
        while ((I2cRead32(Ctx, DW_IC_STATUS) & DW_IC_STATUS_TFNF) == 0UL) {
            if ((I2cRead32(Ctx, DW_IC_RAW_INTR_STAT) & DW_IC_INTR_TX_ABRT) != 0UL) {
                status = Rp1I2cMapAbortStatus(Ctx);
                goto DoneDirect;
            }
            if (WdfRequestIsCanceled(Request)) {
                status = STATUS_CANCELLED;
                goto DoneDirect;
            }
            if (waitedUs >= DW_IC_XFER_POLL_MAX_US) {
                status = STATUS_IO_TIMEOUT;
                goto DoneDirect;
            }
            Rp1I2cPollWaitStep(&waitedUs);
        }
        ULONG cmd = (ULONG)Req->Data[i];
        if ((i + 1UL) == Req->WriteLen && Req->ReadLen == 0UL) {
            cmd |= DW_IC_DATA_CMD_STOP;
        }
        I2cWrite32(Ctx, DW_IC_DATA_CMD, cmd);
    }

    if (Req->WriteLen > 0UL && Req->ReadLen > 0UL) {
        needRestart = TRUE;
    }

    /* Zero Data[] before populating RX bytes so stale TX or stack bytes never leak back */
    RtlZeroMemory(Req->Data, sizeof(Req->Data));

    /* Optional Read phase */
    if (Req->ReadLen > 0UL) {
        ULONG txRem = Req->ReadLen;
        ULONG rxRem = Req->ReadLen;
        ULONG rxOff = 0;
        ULONG stalledUs = 0;

        while (txRem > 0UL || rxRem > 0UL) {
            BOOLEAN madeProgress = FALSE;

            while (txRem > 0UL) {
                ULONG outstanding = rxRem - txRem;
                if ((I2cRead32(Ctx, DW_IC_STATUS) & DW_IC_STATUS_TFNF) == 0UL) {
                    break;
                }
                if (outstanding + I2cRead32(Ctx, DW_IC_RXFLR) >= maxRxInFlight) {
                    break;
                }
                ULONG cmd = DW_IC_DATA_CMD_READ;
                if (needRestart) {
                    cmd |= DW_IC_DATA_CMD_RESTART;
                    needRestart = FALSE;
                }
                if (txRem == 1UL) {
                    cmd |= DW_IC_DATA_CMD_STOP;
                }
                I2cWrite32(Ctx, DW_IC_DATA_CMD, cmd);
                txRem--;
                madeProgress = TRUE;
            }

            while (rxRem > 0UL && (I2cRead32(Ctx, DW_IC_STATUS) & DW_IC_STATUS_RFNE) != 0UL) {
                if (rxOff < RP1_I2C_IOCTL_MAX_BYTES) {
                    Req->Data[rxOff++] = (UCHAR)(I2cRead32(Ctx, DW_IC_DATA_CMD) & 0xFFUL);
                } else {
                    (VOID)I2cRead32(Ctx, DW_IC_DATA_CMD);
                }
                rxRem--;
                madeProgress = TRUE;
            }

            if ((I2cRead32(Ctx, DW_IC_RAW_INTR_STAT) & DW_IC_INTR_TX_ABRT) != 0UL) {
                status = Rp1I2cMapAbortStatus(Ctx);
                goto DoneDirect;
            }

            if (madeProgress) {
                stalledUs = 0;
            } else if (rxRem > 0UL) {
                if (WdfRequestIsCanceled(Request)) {
                    status = STATUS_CANCELLED;
                    goto DoneDirect;
                }
                if (stalledUs >= DW_IC_XFER_POLL_MAX_US) {
                    status = STATUS_IO_TIMEOUT;
                    goto DoneDirect;
                }
                Rp1I2cPollWaitStep(&stalledUs);
            }
        }
    }

    status = Rp1I2cWaitIdle(Ctx, Request);
    if (status == STATUS_UNSUCCESSFUL) {
        status = Rp1I2cMapAbortStatus(Ctx);
    }

DoneDirect:
    (VOID)Rp1I2cDisable(Ctx);
    WdfWaitLockRelease(Ctx->BusLock);
    return status;
}

EVT_WDF_DEVICE_FILE_CREATE Rp1I2cCtlEvtFileCreate;
EVT_WDF_FILE_CLOSE Rp1I2cCtlEvtFileClose;
EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL Rp1I2cCtlEvtIoDeviceControl;

_Use_decl_annotations_
VOID
Rp1I2cCtlEvtFileCreate(
    WDFDEVICE Device,
    WDFREQUEST Request,
    WDFFILEOBJECT FileObject
)
{
    PRP1_I2C_CTL_CONTEXT ctlCtx = Rp1I2cGetCtlContext(Device);
    PRP1_I2C_CONTEXT ctx;
    PRP1_I2C_FILE_CONTEXT fctx = Rp1I2cGetFileContext(FileObject);
    WDF_REQUEST_PARAMETERS reqParams;
    ACCESS_MASK desiredAccess = 0;
    NTSTATUS status = STATUS_SUCCESS;
    KIRQL oldIrql;

    fctx->PinsClaimed = FALSE;

    KeAcquireSpinLock(&ctlCtx->Lock, &oldIrql);
    ctx = ctlCtx->I2cCtx;
    KeReleaseSpinLock(&ctlCtx->Lock, oldIrql);

    WDF_REQUEST_PARAMETERS_INIT(&reqParams);
    WdfRequestGetParameters(Request, &reqParams);
    if (reqParams.Parameters.Create.SecurityContext != NULL) {
        desiredAccess = reqParams.Parameters.Create.SecurityContext->DesiredAccess;
    }

    if ((desiredAccess & (FILE_WRITE_DATA | GENERIC_WRITE)) != 0UL) {
        if (ctx == NULL || ctx->MmioVirt == NULL) {
            status = STATUS_DEVICE_NOT_READY;
        } else if (ctx->ControllerIndex >= 4UL) {
            status = STATUS_ACCESS_DENIED;
        } else {
            status = Rp1I2cClaimBusPins(ctx, RP1_PIN_OWNER_MAKE(RP1_PIN_BUS_I2C_RAW, ctx->ControllerIndex));
            if (NT_SUCCESS(status)) {
                BOOLEAN keepClaim = FALSE;
                KeAcquireSpinLock(&ctlCtx->Lock, &oldIrql);
                if (ctlCtx->I2cCtx == ctx) {
                    fctx->PinsClaimed = TRUE;
                    ctlCtx->RawClaimCount++;
                    keepClaim = TRUE;
                }
                KeReleaseSpinLock(&ctlCtx->Lock, oldIrql);
                if (!keepClaim) {
                    Rp1I2cReleaseBusPins(ctx, RP1_PIN_OWNER_MAKE(RP1_PIN_BUS_I2C_RAW, ctx->ControllerIndex));
                    status = STATUS_DEVICE_NOT_READY;
                }
            }
        }
    }

    WdfRequestComplete(Request, status);
}

_Use_decl_annotations_
VOID
Rp1I2cCtlEvtFileClose(
    WDFFILEOBJECT FileObject
)
{
    WDFDEVICE ctlDev = WdfFileObjectGetDevice(FileObject);
    PRP1_I2C_CTL_CONTEXT ctlCtx = Rp1I2cGetCtlContext(ctlDev);
    PRP1_I2C_FILE_CONTEXT fctx = Rp1I2cGetFileContext(FileObject);
    KIRQL oldIrql;

    KeAcquireSpinLock(&ctlCtx->Lock, &oldIrql);
    if (fctx->PinsClaimed && ctlCtx->I2cCtx != NULL) {
        if (ctlCtx->RawClaimCount > 0UL) {
            ctlCtx->RawClaimCount--;
        }
        Rp1I2cReleaseBusPins(ctlCtx->I2cCtx, RP1_PIN_OWNER_MAKE(RP1_PIN_BUS_I2C_RAW, ctlCtx->I2cCtx->ControllerIndex));
    }
    fctx->PinsClaimed = FALSE;
    KeReleaseSpinLock(&ctlCtx->Lock, oldIrql);
}

_Use_decl_annotations_
VOID
Rp1I2cCtlEvtIoDeviceControl(
    WDFQUEUE Queue,
    WDFREQUEST Request,
    size_t OutputBufferLength,
    size_t InputBufferLength,
    ULONG IoControlCode
)
{
    WDFDEVICE ctlDev = WdfIoQueueGetDevice(Queue);
    PRP1_I2C_CONTEXT ctx = Rp1I2cGetCtlContext(ctlDev)->I2cCtx;
    NTSTATUS status = STATUS_INVALID_DEVICE_REQUEST;
    size_t info = 0;

    if (ctx == NULL || ctx->MmioVirt == NULL) {
        WdfRequestComplete(Request, STATUS_DEVICE_NOT_READY);
        return;
    }

    if (IoControlCode == IOCTL_RP1_I2C_GET_INFO) {
        PRP1_I2C_INFO outInfo = NULL;
        if (OutputBufferLength < sizeof(RP1_I2C_INFO)) {
            status = STATUS_BUFFER_TOO_SMALL;
        } else {
            status = WdfRequestRetrieveOutputBuffer(Request, sizeof(RP1_I2C_INFO), (PVOID *)&outInfo, NULL);
            if (NT_SUCCESS(status)) {
                outInfo->ControllerIndex = ctx->ControllerIndex;
                outInfo->TxFifoDepth     = ctx->TxFifoDepth;
                outInfo->RxFifoDepth     = ctx->RxFifoDepth;
                outInfo->CompType        = I2cRead32(ctx, DW_IC_COMP_TYPE);
                outInfo->CompParam1      = I2cRead32(ctx, DW_IC_COMP_PARAM_1);
                info = sizeof(RP1_I2C_INFO);
            }
        }
    } else if (IoControlCode == IOCTL_RP1_I2C_TRANSFER) {
        WDFFILEOBJECT fileObj = WdfRequestGetFileObject(Request);
        const RP1_I2C_XFER_REQ *inBuf = NULL;
        PRP1_I2C_XFER_REQ outBuf = NULL;
        if (ctx->ControllerIndex >= 4UL ||
            fileObj == NULL ||
            !Rp1I2cGetFileContext(fileObj)->PinsClaimed) {
            status = STATUS_ACCESS_DENIED;
        } else if (InputBufferLength < sizeof(RP1_I2C_XFER_REQ) || OutputBufferLength < sizeof(RP1_I2C_XFER_REQ)) {
            status = STATUS_BUFFER_TOO_SMALL;
        } else {
            status = WdfRequestRetrieveInputBuffer(Request, sizeof(RP1_I2C_XFER_REQ), (PVOID *)&inBuf, NULL);
            if (NT_SUCCESS(status)) {
                RP1_I2C_XFER_REQ workReq = *inBuf;
                status = WdfRequestRetrieveOutputBuffer(Request, sizeof(RP1_I2C_XFER_REQ), (PVOID *)&outBuf, NULL);
                if (NT_SUCCESS(status)) {
                    status = Rp1I2cDirectTransfer(ctx, Request, &workReq);
                    if (NT_SUCCESS(status)) {
                        *outBuf = workReq;
                        info = sizeof(RP1_I2C_XFER_REQ);
                    }
                }
            }
        }
    }

    WdfRequestCompleteWithInformation(Request, status, info);
}

static VOID
Rp1I2cCreateControlDevice(_In_ PRP1_I2C_CONTEXT Ctx)
{
    PWDFDEVICE_INIT ctlInit;
    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_FILEOBJECT_CONFIG fileCfg;
    WDF_OBJECT_ATTRIBUTES fileAttrs;
    WDF_IO_QUEUE_CONFIG qCfg;
    WDFDEVICE ctlDev = NULL;
    WCHAR devBuf[] = L"\\Device\\Rp1I2c0";
    WCHAR symBuf[] = L"\\DosDevices\\Rp1I2c0";
    UNICODE_STRING devName;
    UNICODE_STRING symName;
    NTSTATUS status;

    if (Ctx->ControlDevice != NULL || Ctx->ControllerIndex > 6UL) {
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
    WDF_FILEOBJECT_CONFIG_INIT(&fileCfg, Rp1I2cCtlEvtFileCreate, Rp1I2cCtlEvtFileClose, WDF_NO_EVENT_CALLBACK);
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&fileAttrs, RP1_I2C_FILE_CONTEXT);
    WdfDeviceInitSetFileObjectConfig(ctlInit, &fileCfg, &fileAttrs);

    status = WdfDeviceInitAssignName(ctlInit, &devName);
    if (!NT_SUCCESS(status)) {
        WdfDeviceInitFree(ctlInit);
        return;
    }

    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, RP1_I2C_CTL_CONTEXT);
    attrs.ExecutionLevel = WdfExecutionLevelPassive;
    status = WdfDeviceCreate(&ctlInit, &attrs, &ctlDev);
    if (!NT_SUCCESS(status)) {
        if (ctlInit != NULL) {
            WdfDeviceInitFree(ctlInit);
        }
        return;
    }

    WDFQUEUE queue = NULL;
    PRP1_I2C_CTL_CONTEXT ctlCtx;

    ctlCtx = Rp1I2cGetCtlContext(ctlDev);
    KeInitializeSpinLock(&ctlCtx->Lock);
    ctlCtx->I2cCtx = Ctx;

    status = WdfDeviceCreateSymbolicLink(ctlDev, &symName);
    if (!NT_SUCCESS(status)) {
        WdfObjectDelete(ctlDev);
        return;
    }

    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&qCfg, WdfIoQueueDispatchSequential);
    qCfg.EvtIoDeviceControl = Rp1I2cCtlEvtIoDeviceControl;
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
Rp1I2cEvtPrepareHardware(
    WDFDEVICE Device,
    WDFCMRESLIST ResourcesRaw,
    WDFCMRESLIST ResourcesTranslated
)
{
    UNREFERENCED_PARAMETER(ResourcesRaw);
    PRP1_I2C_CONTEXT ctx = Rp1I2cGetContext(Device);
    ULONG count = WdfCmResourceListGetCount(ResourcesTranslated);
    ULONG compType;
    ULONG compParam;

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

    if (ctx->MmioVirt == NULL || ctx->MmioLength < RP1_I2C_MIN_WINDOW_BYTES) {
        if (ctx->MmioVirt != NULL) {
            MmUnmapIoSpace(ctx->MmioVirt, ctx->MmioLength);
            ctx->MmioVirt = NULL;
        }
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    compType = I2cRead32(ctx, DW_IC_COMP_TYPE);
    if (compType != RP1_I2C_COMP_TYPE_EXPECTED) {
        KdPrintEx((DPFLTR_IHVDRIVER_ID, DPFLTR_ERROR_LEVEL,
            "RasPutWin rp1i2c: Unexpected DW_IC_COMP_TYPE=0x%08x\n", compType));
        MmUnmapIoSpace(ctx->MmioVirt, ctx->MmioLength);
        ctx->MmioVirt = NULL;
        return STATUS_DEVICE_DATA_ERROR;
    }

    compParam = I2cRead32(ctx, DW_IC_COMP_PARAM_1);
    ctx->TxFifoDepth     = ((compParam >> 16) & 0xFFUL) + 1UL;
    ctx->RxFifoDepth     = ((compParam >> 8) & 0xFFUL) + 1UL;
    if (ctx->TxFifoDepth <= 1UL) { ctx->TxFifoDepth = 16UL; }
    if (ctx->RxFifoDepth <= 1UL) { ctx->RxFifoDepth = 16UL; }
    ctx->ControllerIndex = Rp1I2cIdentifyIndex(ctx->MmioPhys);
    if (ctx->ControllerIndex == 0xFFFFFFFFUL) {
        MmUnmapIoSpace(ctx->MmioVirt, ctx->MmioLength);
        ctx->MmioVirt = NULL;
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    (VOID)Rp1I2cDisable(ctx);
    I2cWrite32(ctx, DW_IC_INTR_MASK, 0UL);
    (VOID)I2cRead32(ctx, DW_IC_CLR_INTR);
    Rp1I2cCreateControlDevice(ctx);

    if (ctx->GpioNotifyEntry == NULL) {
        (VOID)IoRegisterPlugPlayNotification(
            EventCategoryDeviceInterfaceChange,
            PNPNOTIFY_DEVICE_INTERFACE_INCLUDE_EXISTING_INTERFACES,
            (PVOID)&GUID_DEVINTERFACE_RP1_GPIO,
            WdfDriverWdmGetDriverObject(WdfDeviceGetDriver(Device)),
            Rp1I2cGpioNotification,
            ctx,
            &ctx->GpioNotifyEntry
        );
    }

    KdPrintEx((DPFLTR_IHVDRIVER_ID, DPFLTR_INFO_LEVEL,
        "RasPutWin rp1i2c: I2C%u ready (PA=0x%llx TxFifo=%u RxFifo=%u)\n",
        ctx->ControllerIndex, (ULONGLONG)ctx->MmioPhys.QuadPart, ctx->TxFifoDepth, ctx->RxFifoDepth));
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Rp1I2cEvtReleaseHardware(
    WDFDEVICE Device,
    WDFCMRESLIST ResourcesTranslated
)
{
    UNREFERENCED_PARAMETER(ResourcesTranslated);
    PRP1_I2C_CONTEXT ctx = Rp1I2cGetContext(Device);

    if (ctx->ControlDevice != NULL) {
        PRP1_I2C_CTL_CONTEXT ctlCtx = Rp1I2cGetCtlContext(ctx->ControlDevice);
        ULONG rawClaims = 0UL;
        KIRQL oldIrql;

        if (ctx->ControlQueue != NULL) {
            WdfIoQueuePurgeSynchronously(ctx->ControlQueue);
            ctx->ControlQueue = NULL;
        }
        KeAcquireSpinLock(&ctlCtx->Lock, &oldIrql);
        rawClaims             = ctlCtx->RawClaimCount;
        ctlCtx->RawClaimCount = 0UL;
        ctlCtx->I2cCtx        = NULL;
        KeReleaseSpinLock(&ctlCtx->Lock, oldIrql);

        for (ULONG r = 0UL; r < rawClaims; r++) {
            Rp1I2cReleaseBusPins(ctx, RP1_PIN_OWNER_MAKE(RP1_PIN_BUS_I2C_RAW, ctx->ControllerIndex));
        }
        WdfObjectDelete(ctx->ControlDevice);
        ctx->ControlDevice = NULL;
    }
    if (ctx->GpioNotifyEntry != NULL) {
        (VOID)IoUnregisterPlugPlayNotificationEx(ctx->GpioNotifyEntry);
        ctx->GpioNotifyEntry = NULL;
    }
    Rp1I2cDropGpioMuxIf(ctx);
    if (ctx->GpioTarget != NULL) {
        WdfIoTargetClose(ctx->GpioTarget);
        WdfObjectDelete(ctx->GpioTarget);
        ctx->GpioTarget = NULL;
    }
    if (ctx->MmioVirt != NULL) {
        (VOID)Rp1I2cDisable(ctx);
        MmUnmapIoSpace(ctx->MmioVirt, ctx->MmioLength);
        ctx->MmioVirt = NULL;
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Rp1I2cEvtD0Exit(
    WDFDEVICE Device,
    WDF_POWER_DEVICE_STATE TargetState
)
{
    UNREFERENCED_PARAMETER(TargetState);
    PRP1_I2C_CONTEXT ctx = Rp1I2cGetContext(Device);

    if (ctx->MmioVirt != NULL) {
        (VOID)Rp1I2cDisable(ctx);
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Rp1I2cEvtDeviceAdd(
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
    PRP1_I2C_CONTEXT ctx;
    SPB_CONTROLLER_CONFIG spbConfig;

    status = SpbDeviceInitConfig(DeviceInit);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnpCallbacks);
    pnpCallbacks.EvtDevicePrepareHardware = Rp1I2cEvtPrepareHardware;
    pnpCallbacks.EvtDeviceReleaseHardware = Rp1I2cEvtReleaseHardware;
    pnpCallbacks.EvtDeviceD0Exit          = Rp1I2cEvtD0Exit;
    WdfDeviceInitSetPnpPowerEventCallbacks(DeviceInit, &pnpCallbacks);

    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, RP1_I2C_CONTEXT);
    attrs.ExecutionLevel = WdfExecutionLevelPassive;
    status = WdfDeviceCreate(&DeviceInit, &attrs, &device);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    ctx = Rp1I2cGetContext(device);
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
    spbConfig.ControllerDispatchType   = WdfIoQueueDispatchSequential;
    spbConfig.EvtSpbTargetConnect      = Rp1I2cEvtTargetConnect;
    spbConfig.EvtSpbTargetDisconnect   = Rp1I2cEvtTargetDisconnect;
    spbConfig.EvtSpbControllerLock     = Rp1I2cEvtControllerLock;
    spbConfig.EvtSpbControllerUnlock   = Rp1I2cEvtControllerUnlock;
    spbConfig.EvtSpbIoRead             = Rp1I2cEvtIoRead;
    spbConfig.EvtSpbIoWrite            = Rp1I2cEvtIoWrite;
    spbConfig.EvtSpbIoSequence         = Rp1I2cEvtIoSequence;

    status = SpbDeviceInitialize(device, &spbConfig);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&targetAttrs, RP1_I2C_TARGET_CONTEXT);
    SpbControllerSetTargetAttributes(device, &targetAttrs);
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
    WDF_DRIVER_CONFIG_INIT(&config, Rp1I2cEvtDeviceAdd);
    return WdfDriverCreate(DriverObject, RegistryPath, WDF_NO_OBJECT_ATTRIBUTES, &config, WDF_NO_HANDLE);
}
