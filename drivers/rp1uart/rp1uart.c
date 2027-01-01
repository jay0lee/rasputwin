/*
 * RasPutWin - Raspberry Pi RP1 ARM PL011-AXI SerCx2 2.0 UART Driver (rp1uart.sys)
 *
 * Matches: ACPI\VEN_RP1B&DEV_0006, ACPI\RP1B0006 (URT0..URT5, 6 instances)
 * Native Windows 11 SerCx2 2.0 serial controller driver supporting 50 MHz CLK_UART,
 * baud rates from 300 to 3,000,000 bps, 5..8 data bits, N/E/O/M/S parity,
 * 1..2 stop bits, RTS/CTS hardware flow control, and RP1 PCIe INTA# routing via rp1core.
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 */

#include <ntddk.h>
#include <wdf.h>
#include <initguid.h>
#include <wdmguid.h>
#include <devpkey.h>
#include <ntstrsafe.h>
#include <ntddser.h>
#include <sercx.h>
#include <reshub.h>
#include <intrin.h>
#include "../include/rasputwin_hw.h"

static volatile LONG g_Rp1UartComBitmap[8] = { 0 };

#define RP1_UART_DEFAULT_CLK_HZ     50000000UL
#define RP1_UART_FIFO_SIZE          32UL
#define RP1_UART_MIN_WINDOW_BYTES   0x100UL
#define RP1_INVALID_VECTOR          0xFFFFFFFFUL

/* ARM PL011 Register Offsets */
#define PL011_DR                    0x00UL
#define PL011_RSR_ECR               0x04UL
#define PL011_FR                    0x18UL
#define PL011_IBRD                  0x24UL
#define PL011_FBRD                  0x28UL
#define PL011_LCR_H                 0x2CUL
#define PL011_CR                    0x30UL
#define PL011_IFLS                  0x34UL
#define PL011_IMSC                  0x38UL
#define PL011_MIS                   0x40UL
#define PL011_ICR                   0x44UL

/* PL011 Flag Register bits */
#define PL011_FR_CTS                (1UL << 0)
#define PL011_FR_BUSY               (1UL << 3)
#define PL011_FR_RXFE               (1UL << 4)
#define PL011_FR_TXFF               (1UL << 5)
#define PL011_FR_TXFE               (1UL << 7)

/* PL011 Data Register error bits (bits 11:8) */
#define PL011_DR_FE                 (1UL << 8)
#define PL011_DR_PE                 (1UL << 9)
#define PL011_DR_BE                 (1UL << 10)
#define PL011_DR_OE                 (1UL << 11)

/* PL011 Line Control bits */
#define PL011_LCR_BRK               (1UL << 0)
#define PL011_LCR_PEN               (1UL << 1)
#define PL011_LCR_EPS               (1UL << 2)
#define PL011_LCR_STP2              (1UL << 3)
#define PL011_LCR_FEN               (1UL << 4)
#define PL011_LCR_WLEN_5            (0UL << 5)
#define PL011_LCR_WLEN_6            (1UL << 5)
#define PL011_LCR_WLEN_7            (2UL << 5)
#define PL011_LCR_WLEN_8            (3UL << 5)
#define PL011_LCR_SPS               (1UL << 7)

/* PL011 Control Register bits */
#define PL011_CR_UARTEN             (1UL << 0)
#define PL011_CR_TXE                (1UL << 8)
#define PL011_CR_RXE                (1UL << 9)
#define PL011_CR_RTS                (1UL << 11)
#define PL011_CR_RTSEN              (1UL << 14)
#define PL011_CR_CTSEN              (1UL << 15)

/* PL011 Interrupt bits */
#define PL011_INT_CTSM              (1UL << 1)
#define PL011_INT_RX                (1UL << 4)
#define PL011_INT_TX                (1UL << 5)
#define PL011_INT_RT                (1UL << 6)
#define PL011_INT_FE                (1UL << 7)
#define PL011_INT_PE                (1UL << 8)
#define PL011_INT_BE                (1UL << 9)
#define PL011_INT_OE                (1UL << 10)
#define PL011_INT_LINE_ERR          (PL011_INT_FE | PL011_INT_PE | PL011_INT_BE | PL011_INT_OE)

/* IFLS: 1/2 RX and 1/2 TX FIFO watermark */
#define PL011_IFLS_DEFAULT          0x12UL

typedef struct _RP1_UART_CONTEXT {
    WDFDEVICE           Device;
    WDFINTERRUPT        Interrupt;
    WDFTIMER            DrainTimer;
    SERCX2PIOTRANSMIT   PioTransmit;
    SERCX2PIORECEIVE    PioReceive;
    PHYSICAL_ADDRESS    MmioPhys;
    PVOID               MmioVirt;
    SIZE_T              MmioLength;
    ULONG               PortIndex;
    ULONG               Rp1Vector;
    ULONG               UartClkHz;

    KSPIN_LOCK          DepLock;
    WDFIOTARGET         CoreTarget;
    RP1_CORE_INTERFACE  CoreIf;
    BOOLEAN             HasCoreIf;
    PVOID               CoreNotifyEntry;

    WDFIOTARGET         ClkTarget;
    RP1_CLK_INTERFACE   ClkIf;
    BOOLEAN             HasClkIf;
    PVOID               ClkNotifyEntry;

    KSPIN_LOCK                PinMuxLock;
    WDFIOTARGET               GpioTarget;
    RP1_GPIO_PINMUX_INTERFACE GpioMuxIf;
    BOOLEAN                   HasGpioMuxIf;
    PVOID                     GpioNotifyEntry;
    BOOLEAN                   TxRxPinsClaimed;
    BOOLEAN                   CtsRtsPinsClaimed;

    BOOLEAN             ExposeComPort;
    BOOLEAN             ComBitClaimed;
    BOOLEAN             SymLinkCreated;
    BOOLEAN             SerialCommWritten;
    ULONG               ComPortNumber;
    WCHAR               ComPortName[16];
    WCHAR               DosLinkBuf[32];
    WCHAR               SercxTargetBuf[64];
    WCHAR               SerialCommValueName[32];

    /* Protected by WdfInterruptAcquireLock */
    ULONG               BaudRate;
    SERIAL_LINE_CONTROL LineControl;
    SERIAL_HANDFLOW     HandFlow;
    SERIAL_CHARS        SpecialChars;
    ULONG               WaitMask;
    ULONG               ImscShadow;
    ULONG               PendingErrors;
    ULONG               PendingWaitEvents;
    BOOLEAN             TxNotifyArmed;
    BOOLEAN             RxNotifyArmed;
    BOOLEAN             DrainPending;
    BOOLEAN             BreakOn;
    BOOLEAN             DtrState;
    BOOLEAN             RtsState;
} RP1_UART_CONTEXT, *PRP1_UART_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(RP1_UART_CONTEXT, Rp1UartGetContext);

typedef struct _RP1_UART_OBJECT_REF {
    PRP1_UART_CONTEXT Ctx;
} RP1_UART_OBJECT_REF, *PRP1_UART_OBJECT_REF;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(RP1_UART_OBJECT_REF, Rp1UartGetRef);

DRIVER_INITIALIZE DriverEntry;
EVT_WDF_DRIVER_DEVICE_ADD Rp1UartEvtDeviceAdd;
EVT_WDF_OBJECT_CONTEXT_CLEANUP Rp1UartEvtDeviceContextCleanup;
EVT_WDF_DEVICE_PREPARE_HARDWARE Rp1UartEvtPrepareHardware;
EVT_WDF_DEVICE_RELEASE_HARDWARE Rp1UartEvtReleaseHardware;
EVT_WDF_DEVICE_D0_ENTRY Rp1UartEvtD0Entry;
EVT_WDF_DEVICE_D0_EXIT Rp1UartEvtD0Exit;
EVT_WDF_INTERRUPT_ISR Rp1UartEvtInterruptIsr;
EVT_WDF_INTERRUPT_DPC Rp1UartEvtInterruptDpc;
EVT_WDF_TIMER Rp1UartEvtDrainTimer;

EVT_SERCX2_FILEOPEN Rp1UartEvtFileOpen;
EVT_SERCX2_FILECLOSE Rp1UartEvtFileClose;
EVT_SERCX2_SET_WAIT_MASK Rp1UartEvtSetWaitMask;
EVT_SERCX2_PURGE_FIFOS Rp1UartEvtPurgeFifos;
EVT_SERCX2_CONTROL Rp1UartEvtControl;
EVT_SERCX2_APPLY_CONFIG Rp1UartEvtApplyConfig;

EVT_SERCX2_PIO_TRANSMIT_WRITE_BUFFER Rp1UartPioTransmitWriteBuffer;
EVT_SERCX2_PIO_TRANSMIT_ENABLE_READY_NOTIFICATION Rp1UartPioTransmitEnableReadyNotification;
EVT_SERCX2_PIO_TRANSMIT_CANCEL_READY_NOTIFICATION Rp1UartPioTransmitCancelReadyNotification;
EVT_SERCX2_PIO_TRANSMIT_DRAIN_FIFO Rp1UartPioTransmitDrainFifo;
EVT_SERCX2_PIO_TRANSMIT_CANCEL_DRAIN_FIFO Rp1UartPioTransmitCancelDrainFifo;
EVT_SERCX2_PIO_TRANSMIT_PURGE_FIFO Rp1UartPioTransmitPurgeFifo;

EVT_SERCX2_PIO_RECEIVE_READ_BUFFER Rp1UartPioReceiveReadBuffer;
EVT_SERCX2_PIO_RECEIVE_ENABLE_READY_NOTIFICATION Rp1UartPioReceiveEnableReadyNotification;
EVT_SERCX2_PIO_RECEIVE_CANCEL_READY_NOTIFICATION Rp1UartPioReceiveCancelReadyNotification;

static __forceinline ULONG
UartRead32(_In_ PRP1_UART_CONTEXT Ctx, _In_ ULONG Offset)
{
    return READ_REGISTER_ULONG((volatile ULONG *)((PUCHAR)Ctx->MmioVirt + Offset));
}

static __forceinline VOID
UartWrite32(_In_ PRP1_UART_CONTEXT Ctx, _In_ ULONG Offset, _In_ ULONG Value)
{
    WRITE_REGISTER_ULONG((volatile ULONG *)((PUCHAR)Ctx->MmioVirt + Offset), Value);
}

static VOID
Rp1UartIdentifyPort(_In_ PHYSICAL_ADDRESS PhysAddr, _Out_ PULONG OutIndex, _Out_ PULONG OutVector)
{
    ULONG barOff = (ULONG)(PhysAddr.QuadPart & 0x003FFFFFULL);
    switch (barOff) {
    case 0x30000UL: *OutIndex = 0UL; *OutVector = 25UL; break;
    case 0x34000UL: *OutIndex = 1UL; *OutVector = 42UL; break;
    case 0x38000UL: *OutIndex = 2UL; *OutVector = 43UL; break;
    case 0x3c000UL: *OutIndex = 3UL; *OutVector = 44UL; break;
    case 0x40000UL: *OutIndex = 4UL; *OutVector = 45UL; break;
    case 0x44000UL: *OutIndex = 5UL; *OutVector = 46UL; break;
    default:        *OutIndex = 0UL; *OutVector = RP1_INVALID_VECTOR; break;
    }
}

static VOID
Rp1UartUpdateImscLocked(_In_ PRP1_UART_CONTEXT Ctx)
{
    ULONG imsc = 0UL;

    if (Ctx->TxNotifyArmed || Ctx->DrainPending) {
        imsc |= PL011_INT_TX;
    }
    if (Ctx->RxNotifyArmed ||
        ((Ctx->WaitMask & (SERIAL_EV_RXCHAR | SERIAL_EV_ERR | SERIAL_EV_BREAK)) != 0UL &&
         (Ctx->MmioVirt == NULL || (UartRead32(Ctx, PL011_FR) & PL011_FR_RXFE) != 0UL))) {
        imsc |= PL011_INT_RX | PL011_INT_RT;
    }
    if ((Ctx->WaitMask & SERIAL_EV_ERR) != 0UL) {
        imsc |= PL011_INT_FE | PL011_INT_PE | PL011_INT_OE;
    }
    if ((Ctx->WaitMask & SERIAL_EV_BREAK) != 0UL) {
        imsc |= PL011_INT_BE;
    }
    if ((Ctx->WaitMask & SERIAL_EV_CTS) != 0UL) {
        imsc |= PL011_INT_CTSM;
    }

    Ctx->ImscShadow = imsc;
    if (Ctx->MmioVirt != NULL) {
        UartWrite32(Ctx, PL011_IMSC, imsc);
    }
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static VOID
Rp1UartWaitTxIdlePassive(_In_ PRP1_UART_CONTEXT Ctx)
{
    if (Ctx->MmioVirt == NULL) {
        return;
    }
    for (ULONG iter = 0; iter < 60UL; iter++) {
        BOOLEAN busy = FALSE;
        WdfInterruptAcquireLock(Ctx->Interrupt);
        if (Ctx->MmioVirt != NULL && (UartRead32(Ctx, PL011_FR) & PL011_FR_BUSY) != 0UL) {
            busy = TRUE;
        }
        WdfInterruptReleaseLock(Ctx->Interrupt);
        if (!busy) {
            break;
        }
        if (iter < 50UL) {
            KeStallExecutionProcessor(1);
        } else {
            LARGE_INTEGER delay;
            delay.QuadPart = -1000LL; /* 100 us */
            KeDelayExecutionThread(KernelMode, FALSE, &delay);
        }
    }
}

static VOID
Rp1UartProgramHardwareLocked(_In_ PRP1_UART_CONTEXT Ctx)
{
    ULONG cr;
    ULONG lcr = PL011_LCR_FEN;
    ULONG div64;
    ULONG ibrd;
    ULONG fbrd;
    ULONG baud = (Ctx->BaudRate > 0UL) ? Ctx->BaudRate : 115200UL;
    ULONG clk = (Ctx->UartClkHz > 0UL) ? Ctx->UartClkHz : RP1_UART_DEFAULT_CLK_HZ;

    if (Ctx->MmioVirt == NULL) {
        return;
    }

    /* Disable UART before updating line parameters per ARM PL011 TRM */
    cr = UartRead32(Ctx, PL011_CR);
    UartWrite32(Ctx, PL011_CR, cr & ~PL011_CR_UARTEN);
    __dsb(_ARM64_BARRIER_SY);

    /* Short bounded settle at DIRQL (caller already drained TX at PASSIVE_LEVEL) */
    for (ULONG us = 0; us < 25UL; us++) {
        if ((UartRead32(Ctx, PL011_FR) & PL011_FR_BUSY) == 0UL) {
            break;
        }
        KeStallExecutionProcessor(1);
    }

    /* Compute 16.6 fractional divider: div64 = round(4 * clk / baud) */
    div64 = (ULONG)(((ULONGLONG)clk * 4ULL + (baud / 2ULL)) / baud);
    ibrd = div64 >> 6;
    fbrd = div64 & 0x3FUL;
    if (ibrd == 0UL) {
        ibrd = 1UL;
        fbrd = 0UL;
    } else if (ibrd > 0xFFFFUL) {
        ibrd = 0xFFFFUL;
        fbrd = 0UL;
    }

    UartWrite32(Ctx, PL011_IBRD, ibrd);
    UartWrite32(Ctx, PL011_FBRD, fbrd);

    switch (Ctx->LineControl.WordLength) {
    case 5: lcr |= PL011_LCR_WLEN_5; break;
    case 6: lcr |= PL011_LCR_WLEN_6; break;
    case 7: lcr |= PL011_LCR_WLEN_7; break;
    default: lcr |= PL011_LCR_WLEN_8; break;
    }

    if (Ctx->LineControl.StopBits == STOP_BITS_2) {
        lcr |= PL011_LCR_STP2;
    }

    switch (Ctx->LineControl.Parity) {
    case ODD_PARITY:
        lcr |= PL011_LCR_PEN;
        break;
    case EVEN_PARITY:
        lcr |= PL011_LCR_PEN | PL011_LCR_EPS;
        break;
    case MARK_PARITY:
        lcr |= PL011_LCR_PEN | PL011_LCR_SPS;
        break;
    case SPACE_PARITY:
        lcr |= PL011_LCR_PEN | PL011_LCR_EPS | PL011_LCR_SPS;
        break;
    default:
        break;
    }

    if (Ctx->BreakOn) {
        lcr |= PL011_LCR_BRK;
    }

    UartWrite32(Ctx, PL011_LCR_H, lcr);
    UartWrite32(Ctx, PL011_IFLS, PL011_IFLS_DEFAULT);

    cr = PL011_CR_UARTEN | PL011_CR_TXE | PL011_CR_RXE;
    if ((Ctx->HandFlow.ControlHandShake & SERIAL_CTS_HANDSHAKE) != 0UL) {
        cr |= PL011_CR_CTSEN;
    }
    if ((Ctx->HandFlow.FlowReplace & SERIAL_RTS_MASK) == SERIAL_RTS_HANDSHAKE) {
        cr |= PL011_CR_RTSEN;
    } else if (Ctx->RtsState || (Ctx->HandFlow.FlowReplace & SERIAL_RTS_MASK) == SERIAL_RTS_CONTROL) {
        cr |= PL011_CR_RTS;
    }

    UartWrite32(Ctx, PL011_CR, cr);
    __dsb(_ARM64_BARRIER_SY);
}

static VOID
Rp1UartEnableCoreIrq(_In_ PRP1_UART_CONTEXT Ctx, _In_ BOOLEAN Enable)
{
    RP1_CORE_INTERFACE coreIf;
    BOOLEAN hasIf;
    KIRQL oldIrql;

    if (Ctx->Rp1Vector == RP1_INVALID_VECTOR) {
        return;
    }
    KeAcquireSpinLock(&Ctx->DepLock, &oldIrql);
    hasIf  = Ctx->HasCoreIf;
    coreIf = Ctx->CoreIf;
    KeReleaseSpinLock(&Ctx->DepLock, oldIrql);

    if (hasIf && coreIf.EnableInterrupt != NULL) {
        (VOID)coreIf.EnableInterrupt(coreIf.InterfaceHeader.Context, Ctx->Rp1Vector, Enable, FALSE);
    }
}

static DRIVER_NOTIFICATION_CALLBACK_ROUTINE Rp1UartCoreNotification;
static DRIVER_NOTIFICATION_CALLBACK_ROUTINE Rp1UartClkNotification;
static DRIVER_NOTIFICATION_CALLBACK_ROUTINE Rp1UartGpioNotification;

static EVT_WDF_IO_TARGET_QUERY_REMOVE Rp1UartEvtCoreTargetQueryRemove;
static EVT_WDF_IO_TARGET_REMOVE_CANCELED Rp1UartEvtCoreTargetRemoveCanceled;
static EVT_WDF_IO_TARGET_REMOVE_COMPLETE Rp1UartEvtCoreTargetRemoveComplete;
static EVT_WDF_IO_TARGET_QUERY_REMOVE Rp1UartEvtClkTargetQueryRemove;
static EVT_WDF_IO_TARGET_REMOVE_CANCELED Rp1UartEvtClkTargetRemoveCanceled;
static EVT_WDF_IO_TARGET_REMOVE_COMPLETE Rp1UartEvtClkTargetRemoveComplete;
static EVT_WDF_IO_TARGET_QUERY_REMOVE Rp1UartEvtGpioTargetQueryRemove;
static EVT_WDF_IO_TARGET_REMOVE_CANCELED Rp1UartEvtGpioTargetRemoveCanceled;
static EVT_WDF_IO_TARGET_REMOVE_COMPLETE Rp1UartEvtGpioTargetRemoveComplete;

static NTSTATUS
Rp1UartGetPinSet(
    _In_ ULONG PortIndex,
    _Out_writes_(2) RP1_PINMUX_PIN_DESC *OutTxRx,
    _Out_writes_(2) RP1_PINMUX_PIN_DESC *OutCtsRts
)
{
    ULONG funcSel;
    ULONG txd, rxd, cts, rts;

    RtlZeroMemory(OutTxRx, sizeof(RP1_PINMUX_PIN_DESC) * 2UL);
    RtlZeroMemory(OutCtsRts, sizeof(RP1_PINMUX_PIN_DESC) * 2UL);

    switch (PortIndex) {
    case 0UL:
        funcSel = RP1_GPIO_FSEL_ALT4;
        txd = 14UL; rxd = 15UL; cts = 16UL; rts = 17UL;
        break;
    case 1UL:
        funcSel = RP1_GPIO_FSEL_ALT2;
        txd = 0UL;  rxd = 1UL;  cts = 2UL;  rts = 3UL;
        break;
    case 2UL:
        funcSel = RP1_GPIO_FSEL_ALT2;
        txd = 4UL;  rxd = 5UL;  cts = 6UL;  rts = 7UL;
        break;
    case 3UL:
        funcSel = RP1_GPIO_FSEL_ALT2;
        txd = 8UL;  rxd = 9UL;  cts = 10UL; rts = 11UL;
        break;
    case 4UL:
        funcSel = RP1_GPIO_FSEL_ALT2;
        txd = 12UL; rxd = 13UL; cts = 14UL; rts = 15UL;
        break;
    default:
        /* URT5 (GPIO 36..39) is internal motherboard-only */
        return STATUS_ACCESS_DENIED;
    }

    OutTxRx[0].Pin = txd;   OutTxRx[0].FuncSel = funcSel;   OutTxRx[0].Pull = RP1_GPIO_PULL_NONE;
    OutTxRx[1].Pin = rxd;   OutTxRx[1].FuncSel = funcSel;   OutTxRx[1].Pull = RP1_GPIO_PULL_UP;
    OutCtsRts[0].Pin = cts; OutCtsRts[0].FuncSel = funcSel; OutCtsRts[0].Pull = RP1_GPIO_PULL_UP;
    OutCtsRts[1].Pin = rts; OutCtsRts[1].FuncSel = funcSel; OutCtsRts[1].Pull = RP1_GPIO_PULL_NONE;
    return STATUS_SUCCESS;
}

static VOID
Rp1UartDropGpioMuxIf(_In_ PRP1_UART_CONTEXT Ctx)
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
Rp1UartEvtGpioTargetQueryRemove(WDFIOTARGET IoTarget)
{
    PRP1_UART_CONTEXT ctx = Rp1UartGetContext(WdfIoTargetGetDevice(IoTarget));
    Rp1UartDropGpioMuxIf(ctx);
    WdfIoTargetCloseForQueryRemove(IoTarget);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static VOID
Rp1UartEvtGpioTargetRemoveCanceled(WDFIOTARGET IoTarget)
{
    PRP1_UART_CONTEXT ctx = Rp1UartGetContext(WdfIoTargetGetDevice(IoTarget));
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
Rp1UartEvtGpioTargetRemoveComplete(WDFIOTARGET IoTarget)
{
    PRP1_UART_CONTEXT ctx = Rp1UartGetContext(WdfIoTargetGetDevice(IoTarget));
    Rp1UartDropGpioMuxIf(ctx);
    WdfIoTargetClose(IoTarget);
}

_Use_decl_annotations_
static NTSTATUS
Rp1UartGpioNotification(
    PVOID NotificationStructure,
    PVOID Context
)
{
    PDEVICE_INTERFACE_CHANGE_NOTIFICATION notif = (PDEVICE_INTERFACE_CHANGE_NOTIFICATION)NotificationStructure;
    PRP1_UART_CONTEXT ctx = (PRP1_UART_CONTEXT)Context;
    WDF_IO_TARGET_OPEN_PARAMS openParams;
    RP1_GPIO_PINMUX_INTERFACE muxIf;
    KIRQL oldIrql;
    NTSTATUS status;

    if (notif == NULL || ctx == NULL || ctx->Device == NULL) {
        return STATUS_SUCCESS;
    }
    if (IsEqualGUID(&notif->Event, &GUID_DEVICE_INTERFACE_REMOVAL)) {
        Rp1UartDropGpioMuxIf(ctx);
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
        openParams.EvtIoTargetQueryRemove = Rp1UartEvtGpioTargetQueryRemove;
        openParams.EvtIoTargetRemoveCanceled = Rp1UartEvtGpioTargetRemoveCanceled;
        openParams.EvtIoTargetRemoveComplete = Rp1UartEvtGpioTargetRemoveComplete;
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
Rp1UartClaimTxRxPins(_In_ PRP1_UART_CONTEXT Ctx)
{
    RP1_PINMUX_PIN_DESC txRx[2];
    RP1_PINMUX_PIN_DESC ctsRts[2];
    RP1_GPIO_PINMUX_INTERFACE muxIf;
    BOOLEAN hasIf;
    KIRQL oldIrql;
    NTSTATUS status;

    status = Rp1UartGetPinSet(Ctx->PortIndex, txRx, ctsRts);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    KeAcquireSpinLock(&Ctx->PinMuxLock, &oldIrql);
    if (Ctx->TxRxPinsClaimed) {
        KeReleaseSpinLock(&Ctx->PinMuxLock, oldIrql);
        return STATUS_SHARING_VIOLATION;
    }
    hasIf = Ctx->HasGpioMuxIf;
    muxIf = Ctx->GpioMuxIf;
    KeReleaseSpinLock(&Ctx->PinMuxLock, oldIrql);

    if (!hasIf || muxIf.ClaimPins == NULL) {
        return STATUS_DEVICE_NOT_READY;
    }

    status = muxIf.ClaimPins(
        muxIf.InterfaceHeader.Context,
        RP1_PIN_OWNER_MAKE(RP1_PIN_BUS_UART, Ctx->PortIndex),
        txRx,
        2UL
    );
    if (!NT_SUCCESS(status)) {
        return status;
    }

    KeAcquireSpinLock(&Ctx->PinMuxLock, &oldIrql);
    Ctx->TxRxPinsClaimed = TRUE;
    KeReleaseSpinLock(&Ctx->PinMuxLock, oldIrql);
    return STATUS_SUCCESS;
}

_IRQL_requires_max_(DISPATCH_LEVEL)
static NTSTATUS
Rp1UartSyncCtsRtsPins(_In_ PRP1_UART_CONTEXT Ctx, _In_ BOOLEAN NeedHwFlow)
{
    RP1_PINMUX_PIN_DESC txRx[2];
    RP1_PINMUX_PIN_DESC ctsRts[2];
    RP1_GPIO_PINMUX_INTERFACE muxIf;
    BOOLEAN hasIf;
    BOOLEAN currentlyClaimed;
    KIRQL oldIrql;
    NTSTATUS status;

    status = Rp1UartGetPinSet(Ctx->PortIndex, txRx, ctsRts);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    KeAcquireSpinLock(&Ctx->PinMuxLock, &oldIrql);
    currentlyClaimed = Ctx->CtsRtsPinsClaimed;
    hasIf = Ctx->HasGpioMuxIf;
    muxIf = Ctx->GpioMuxIf;
    KeReleaseSpinLock(&Ctx->PinMuxLock, oldIrql);

    if (NeedHwFlow == currentlyClaimed) {
        return STATUS_SUCCESS;
    }

    if (NeedHwFlow) {
        if (!hasIf || muxIf.ClaimPins == NULL) {
            return STATUS_DEVICE_NOT_READY;
        }
        status = muxIf.ClaimPins(
            muxIf.InterfaceHeader.Context,
            RP1_PIN_OWNER_MAKE(RP1_PIN_BUS_UART, Ctx->PortIndex),
            ctsRts,
            2UL
        );
        if (!NT_SUCCESS(status)) {
            return status;
        }
        KeAcquireSpinLock(&Ctx->PinMuxLock, &oldIrql);
        Ctx->CtsRtsPinsClaimed = TRUE;
        KeReleaseSpinLock(&Ctx->PinMuxLock, oldIrql);
        return STATUS_SUCCESS;
    } else {
        ULONG pinNums[2] = { ctsRts[0].Pin, ctsRts[1].Pin };
        if (hasIf && muxIf.ReleasePins != NULL) {
            muxIf.ReleasePins(
                muxIf.InterfaceHeader.Context,
                RP1_PIN_OWNER_MAKE(RP1_PIN_BUS_UART, Ctx->PortIndex),
                pinNums,
                2UL
            );
        }
        KeAcquireSpinLock(&Ctx->PinMuxLock, &oldIrql);
        Ctx->CtsRtsPinsClaimed = FALSE;
        KeReleaseSpinLock(&Ctx->PinMuxLock, oldIrql);
        return STATUS_SUCCESS;
    }
}

_IRQL_requires_max_(DISPATCH_LEVEL)
static VOID
Rp1UartReleaseAllPins(_In_ PRP1_UART_CONTEXT Ctx)
{
    RP1_PINMUX_PIN_DESC txRx[2];
    RP1_PINMUX_PIN_DESC ctsRts[2];
    RP1_GPIO_PINMUX_INTERFACE muxIf;
    BOOLEAN hasIf;
    BOOLEAN hadTxRx;
    BOOLEAN hadCtsRts;
    KIRQL oldIrql;

    if (!NT_SUCCESS(Rp1UartGetPinSet(Ctx->PortIndex, txRx, ctsRts))) {
        return;
    }

    KeAcquireSpinLock(&Ctx->PinMuxLock, &oldIrql);
    hadTxRx   = Ctx->TxRxPinsClaimed;
    hadCtsRts = Ctx->CtsRtsPinsClaimed;
    Ctx->TxRxPinsClaimed   = FALSE;
    Ctx->CtsRtsPinsClaimed = FALSE;
    hasIf = Ctx->HasGpioMuxIf;
    muxIf = Ctx->GpioMuxIf;
    KeReleaseSpinLock(&Ctx->PinMuxLock, oldIrql);

    if (hasIf && muxIf.ReleasePins != NULL) {
        ULONG ownerTag = RP1_PIN_OWNER_MAKE(RP1_PIN_BUS_UART, Ctx->PortIndex);
        if (hadCtsRts) {
            ULONG flowNums[2] = { ctsRts[0].Pin, ctsRts[1].Pin };
            muxIf.ReleasePins(muxIf.InterfaceHeader.Context, ownerTag, flowNums, 2UL);
        }
        if (hadTxRx) {
            ULONG baseNums[2] = { txRx[0].Pin, txRx[1].Pin };
            muxIf.ReleasePins(muxIf.InterfaceHeader.Context, ownerTag, baseNums, 2UL);
        }
    }
}

static VOID
Rp1UartDropCoreIf(_In_ PRP1_UART_CONTEXT Ctx)
{
    RP1_CORE_INTERFACE oldIf;
    BOOLEAN hadIf = FALSE;
    KIRQL oldIrql;

    RtlZeroMemory(&oldIf, sizeof(oldIf));
    KeAcquireSpinLock(&Ctx->DepLock, &oldIrql);
    if (Ctx->HasCoreIf) {
        oldIf = Ctx->CoreIf;
        RtlZeroMemory(&Ctx->CoreIf, sizeof(Ctx->CoreIf));
        Ctx->HasCoreIf = FALSE;
        hadIf = TRUE;
    }
    KeReleaseSpinLock(&Ctx->DepLock, oldIrql);

    if (hadIf && oldIf.InterfaceHeader.InterfaceDereference != NULL) {
        oldIf.InterfaceHeader.InterfaceDereference(oldIf.InterfaceHeader.Context);
    }
}

static VOID
Rp1UartDropClkIf(_In_ PRP1_UART_CONTEXT Ctx)
{
    RP1_CLK_INTERFACE oldIf;
    BOOLEAN hadIf = FALSE;
    KIRQL oldIrql;

    RtlZeroMemory(&oldIf, sizeof(oldIf));
    KeAcquireSpinLock(&Ctx->DepLock, &oldIrql);
    if (Ctx->HasClkIf) {
        oldIf = Ctx->ClkIf;
        RtlZeroMemory(&Ctx->ClkIf, sizeof(Ctx->ClkIf));
        Ctx->HasClkIf = FALSE;
        hadIf = TRUE;
    }
    KeReleaseSpinLock(&Ctx->DepLock, oldIrql);

    if (hadIf && oldIf.InterfaceHeader.InterfaceDereference != NULL) {
        oldIf.InterfaceHeader.InterfaceDereference(oldIf.InterfaceHeader.Context);
    }
}

_Use_decl_annotations_
static NTSTATUS
Rp1UartEvtCoreTargetQueryRemove(WDFIOTARGET IoTarget)
{
    PRP1_UART_CONTEXT ctx = Rp1UartGetContext(WdfIoTargetGetDevice(IoTarget));
    Rp1UartDropCoreIf(ctx);
    WdfIoTargetCloseForQueryRemove(IoTarget);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static VOID
Rp1UartEvtCoreTargetRemoveCanceled(WDFIOTARGET IoTarget)
{
    PRP1_UART_CONTEXT ctx = Rp1UartGetContext(WdfIoTargetGetDevice(IoTarget));
    WDF_IO_TARGET_OPEN_PARAMS openParams;
    RP1_CORE_INTERFACE tmpIf;
    KIRQL oldIrql;

    WDF_IO_TARGET_OPEN_PARAMS_INIT_REOPEN(&openParams);
    if (NT_SUCCESS(WdfIoTargetOpen(IoTarget, &openParams))) {
        RtlZeroMemory(&tmpIf, sizeof(tmpIf));
        if (NT_SUCCESS(WdfIoTargetQueryForInterface(
                IoTarget, &GUID_RP1_CORE_BUS_INTERFACE,
                (PINTERFACE)&tmpIf, sizeof(tmpIf), 1, NULL)) &&
            tmpIf.EnableInterrupt != NULL) {
            BOOLEAN installed = FALSE;
            KeAcquireSpinLock(&ctx->DepLock, &oldIrql);
            if (!ctx->HasCoreIf) {
                ctx->CoreIf    = tmpIf;
                ctx->HasCoreIf = TRUE;
                installed      = TRUE;
            }
            KeReleaseSpinLock(&ctx->DepLock, oldIrql);
            if (installed) {
                Rp1UartEnableCoreIrq(ctx, TRUE);
            } else if (tmpIf.InterfaceHeader.InterfaceDereference != NULL) {
                tmpIf.InterfaceHeader.InterfaceDereference(tmpIf.InterfaceHeader.Context);
            }
        } else {
            if (tmpIf.InterfaceHeader.InterfaceDereference != NULL) {
                tmpIf.InterfaceHeader.InterfaceDereference(tmpIf.InterfaceHeader.Context);
            }
            WdfIoTargetClose(IoTarget);
        }
    }
}

_Use_decl_annotations_
static VOID
Rp1UartEvtCoreTargetRemoveComplete(WDFIOTARGET IoTarget)
{
    PRP1_UART_CONTEXT ctx = Rp1UartGetContext(WdfIoTargetGetDevice(IoTarget));
    Rp1UartDropCoreIf(ctx);
    WdfIoTargetClose(IoTarget);
}

_Use_decl_annotations_
static NTSTATUS
Rp1UartEvtClkTargetQueryRemove(WDFIOTARGET IoTarget)
{
    PRP1_UART_CONTEXT ctx = Rp1UartGetContext(WdfIoTargetGetDevice(IoTarget));
    Rp1UartDropClkIf(ctx);
    WdfIoTargetCloseForQueryRemove(IoTarget);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static VOID
Rp1UartEvtClkTargetRemoveCanceled(WDFIOTARGET IoTarget)
{
    PRP1_UART_CONTEXT ctx = Rp1UartGetContext(WdfIoTargetGetDevice(IoTarget));
    WDF_IO_TARGET_OPEN_PARAMS openParams;
    RP1_CLK_INTERFACE tmpIf;
    KIRQL oldIrql;

    WDF_IO_TARGET_OPEN_PARAMS_INIT_REOPEN(&openParams);
    if (NT_SUCCESS(WdfIoTargetOpen(IoTarget, &openParams))) {
        RtlZeroMemory(&tmpIf, sizeof(tmpIf));
        if (NT_SUCCESS(WdfIoTargetQueryForInterface(
                IoTarget, &GUID_RP1_CLK_BUS_INTERFACE,
                (PINTERFACE)&tmpIf, sizeof(tmpIf), 1, NULL)) &&
            tmpIf.GetClockRate != NULL) {
            BOOLEAN installed = FALSE;
            KeAcquireSpinLock(&ctx->DepLock, &oldIrql);
            if (!ctx->HasClkIf) {
                ctx->ClkIf    = tmpIf;
                ctx->HasClkIf = TRUE;
                installed     = TRUE;
            }
            KeReleaseSpinLock(&ctx->DepLock, oldIrql);
            if (installed) {
                if (tmpIf.EnableClock != NULL) {
                    (VOID)tmpIf.EnableClock(tmpIf.InterfaceHeader.Context, RP1_CLK_ID_UART, TRUE);
                }
                ULONG rate = tmpIf.GetClockRate(tmpIf.InterfaceHeader.Context, RP1_CLK_ID_UART);
                if (rate > 0UL) {
                    WdfInterruptAcquireLock(ctx->Interrupt);
                    ctx->UartClkHz = rate;
                    WdfInterruptReleaseLock(ctx->Interrupt);
                }
            } else if (tmpIf.InterfaceHeader.InterfaceDereference != NULL) {
                tmpIf.InterfaceHeader.InterfaceDereference(tmpIf.InterfaceHeader.Context);
            }
        } else {
            if (tmpIf.InterfaceHeader.InterfaceDereference != NULL) {
                tmpIf.InterfaceHeader.InterfaceDereference(tmpIf.InterfaceHeader.Context);
            }
            WdfIoTargetClose(IoTarget);
        }
    }
}

_Use_decl_annotations_
static VOID
Rp1UartEvtClkTargetRemoveComplete(WDFIOTARGET IoTarget)
{
    PRP1_UART_CONTEXT ctx = Rp1UartGetContext(WdfIoTargetGetDevice(IoTarget));
    Rp1UartDropClkIf(ctx);
    WdfIoTargetClose(IoTarget);
}

_Use_decl_annotations_
static NTSTATUS
Rp1UartCoreNotification(
    PVOID NotificationStructure,
    PVOID Context
)
{
    PDEVICE_INTERFACE_CHANGE_NOTIFICATION notif = (PDEVICE_INTERFACE_CHANGE_NOTIFICATION)NotificationStructure;
    PRP1_UART_CONTEXT ctx = (PRP1_UART_CONTEXT)Context;
    WDF_IO_TARGET_OPEN_PARAMS openParams;
    RP1_CORE_INTERFACE tmpIf;
    KIRQL oldIrql;
    BOOLEAN alreadyHas;
    NTSTATUS status;

    if (notif == NULL || ctx == NULL || ctx->Device == NULL) {
        return STATUS_SUCCESS;
    }
    if (IsEqualGUID(&notif->Event, &GUID_DEVICE_INTERFACE_REMOVAL)) {
        Rp1UartDropCoreIf(ctx);
        if (ctx->CoreTarget != NULL) {
            WdfIoTargetClose(ctx->CoreTarget);
        }
        return STATUS_SUCCESS;
    }
    if (!IsEqualGUID(&notif->Event, &GUID_DEVICE_INTERFACE_ARRIVAL)) {
        return STATUS_SUCCESS;
    }

    KeAcquireSpinLock(&ctx->DepLock, &oldIrql);
    alreadyHas = ctx->HasCoreIf;
    KeReleaseSpinLock(&ctx->DepLock, oldIrql);

    if (!alreadyHas) {
        if (ctx->CoreTarget == NULL) {
            status = WdfIoTargetCreate(ctx->Device, WDF_NO_OBJECT_ATTRIBUTES, &ctx->CoreTarget);
            if (!NT_SUCCESS(status)) {
                ctx->CoreTarget = NULL;
                return STATUS_SUCCESS;
            }
        }
        WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(&openParams, notif->SymbolicLinkName, FILE_READ_ACCESS | FILE_WRITE_ACCESS);
        openParams.ShareAccess = FILE_SHARE_READ | FILE_SHARE_WRITE;
        openParams.EvtIoTargetQueryRemove = Rp1UartEvtCoreTargetQueryRemove;
        openParams.EvtIoTargetRemoveCanceled = Rp1UartEvtCoreTargetRemoveCanceled;
        openParams.EvtIoTargetRemoveComplete = Rp1UartEvtCoreTargetRemoveComplete;
        if (!NT_SUCCESS(WdfIoTargetOpen(ctx->CoreTarget, &openParams))) {
            return STATUS_SUCCESS;
        }
        RtlZeroMemory(&tmpIf, sizeof(tmpIf));
        status = WdfIoTargetQueryForInterface(
            ctx->CoreTarget, &GUID_RP1_CORE_BUS_INTERFACE, (PINTERFACE)&tmpIf, sizeof(tmpIf), 1, NULL);
        if (!NT_SUCCESS(status) || tmpIf.EnableInterrupt == NULL) {
            if (NT_SUCCESS(status) && tmpIf.InterfaceHeader.InterfaceDereference != NULL) {
                tmpIf.InterfaceHeader.InterfaceDereference(tmpIf.InterfaceHeader.Context);
            }
            WdfIoTargetClose(ctx->CoreTarget);
            return STATUS_SUCCESS;
        }
        {
            BOOLEAN installed = FALSE;
            KeAcquireSpinLock(&ctx->DepLock, &oldIrql);
            if (!ctx->HasCoreIf) {
                ctx->CoreIf    = tmpIf;
                ctx->HasCoreIf = TRUE;
                installed      = TRUE;
            }
            KeReleaseSpinLock(&ctx->DepLock, oldIrql);
            if (installed) {
                Rp1UartEnableCoreIrq(ctx, TRUE);
            } else if (tmpIf.InterfaceHeader.InterfaceDereference != NULL) {
                tmpIf.InterfaceHeader.InterfaceDereference(tmpIf.InterfaceHeader.Context);
            }
        }
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Rp1UartClkNotification(
    PVOID NotificationStructure,
    PVOID Context
)
{
    PDEVICE_INTERFACE_CHANGE_NOTIFICATION notif = (PDEVICE_INTERFACE_CHANGE_NOTIFICATION)NotificationStructure;
    PRP1_UART_CONTEXT ctx = (PRP1_UART_CONTEXT)Context;
    WDF_IO_TARGET_OPEN_PARAMS openParams;
    RP1_CLK_INTERFACE tmpIf;
    KIRQL oldIrql;
    BOOLEAN alreadyHas;
    NTSTATUS status;

    if (notif == NULL || ctx == NULL || ctx->Device == NULL) {
        return STATUS_SUCCESS;
    }
    if (IsEqualGUID(&notif->Event, &GUID_DEVICE_INTERFACE_REMOVAL)) {
        Rp1UartDropClkIf(ctx);
        if (ctx->ClkTarget != NULL) {
            WdfIoTargetClose(ctx->ClkTarget);
        }
        return STATUS_SUCCESS;
    }
    if (!IsEqualGUID(&notif->Event, &GUID_DEVICE_INTERFACE_ARRIVAL)) {
        return STATUS_SUCCESS;
    }

    KeAcquireSpinLock(&ctx->DepLock, &oldIrql);
    alreadyHas = ctx->HasClkIf;
    KeReleaseSpinLock(&ctx->DepLock, oldIrql);

    if (!alreadyHas) {
        if (ctx->ClkTarget == NULL) {
            status = WdfIoTargetCreate(ctx->Device, WDF_NO_OBJECT_ATTRIBUTES, &ctx->ClkTarget);
            if (!NT_SUCCESS(status)) {
                ctx->ClkTarget = NULL;
                return STATUS_SUCCESS;
            }
        }
        WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(&openParams, notif->SymbolicLinkName, FILE_READ_ACCESS);
        openParams.ShareAccess = FILE_SHARE_READ | FILE_SHARE_WRITE;
        openParams.EvtIoTargetQueryRemove = Rp1UartEvtClkTargetQueryRemove;
        openParams.EvtIoTargetRemoveCanceled = Rp1UartEvtClkTargetRemoveCanceled;
        openParams.EvtIoTargetRemoveComplete = Rp1UartEvtClkTargetRemoveComplete;
        if (!NT_SUCCESS(WdfIoTargetOpen(ctx->ClkTarget, &openParams))) {
            return STATUS_SUCCESS;
        }
        RtlZeroMemory(&tmpIf, sizeof(tmpIf));
        status = WdfIoTargetQueryForInterface(
            ctx->ClkTarget, &GUID_RP1_CLK_BUS_INTERFACE, (PINTERFACE)&tmpIf, sizeof(tmpIf), 1, NULL);
        if (!NT_SUCCESS(status) || tmpIf.GetClockRate == NULL) {
            if (NT_SUCCESS(status) && tmpIf.InterfaceHeader.InterfaceDereference != NULL) {
                tmpIf.InterfaceHeader.InterfaceDereference(tmpIf.InterfaceHeader.Context);
            }
            WdfIoTargetClose(ctx->ClkTarget);
            return STATUS_SUCCESS;
        }
        {
            BOOLEAN installed = FALSE;
            KeAcquireSpinLock(&ctx->DepLock, &oldIrql);
            if (!ctx->HasClkIf) {
                ctx->ClkIf    = tmpIf;
                ctx->HasClkIf = TRUE;
                installed     = TRUE;
            }
            KeReleaseSpinLock(&ctx->DepLock, oldIrql);
            if (installed) {
                if (tmpIf.EnableClock != NULL) {
                    (VOID)tmpIf.EnableClock(tmpIf.InterfaceHeader.Context, RP1_CLK_ID_UART, TRUE);
                }
                ULONG rate = tmpIf.GetClockRate(tmpIf.InterfaceHeader.Context, RP1_CLK_ID_UART);
                if (rate > 0UL) {
                    WdfInterruptAcquireLock(ctx->Interrupt);
                    ctx->UartClkHz = rate;
                    WdfInterruptReleaseLock(ctx->Interrupt);
                }
            } else if (tmpIf.InterfaceHeader.InterfaceDereference != NULL) {
                tmpIf.InterfaceHeader.InterfaceDereference(tmpIf.InterfaceHeader.Context);
            }
        }
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
BOOLEAN
Rp1UartEvtInterruptIsr(
    WDFINTERRUPT Interrupt,
    ULONG MessageID
)
{
    UNREFERENCED_PARAMETER(MessageID);
    PRP1_UART_CONTEXT ctx = Rp1UartGetContext(WdfInterruptGetDevice(Interrupt));
    ULONG mis;

    if (ctx->MmioVirt == NULL) {
        return FALSE;
    }

    mis = UartRead32(ctx, PL011_MIS);
    if (mis == 0UL) {
        return FALSE;
    }

    if ((mis & PL011_INT_TX) != 0UL) {
        ctx->ImscShadow &= ~PL011_INT_TX;
        UartWrite32(ctx, PL011_IMSC, ctx->ImscShadow);
    }
    if ((mis & (PL011_INT_RX | PL011_INT_RT)) != 0UL) {
        /* Unconditionally mask level-triggered RX/RT in ISR; DPC re-arms safely once FIFO drains */
        ctx->ImscShadow &= ~(PL011_INT_RX | PL011_INT_RT);
        UartWrite32(ctx, PL011_IMSC, ctx->ImscShadow);
        if ((ctx->WaitMask & SERIAL_EV_RXCHAR) != 0UL) {
            ctx->PendingWaitEvents |= SERIAL_EV_RXCHAR;
        }
    }
    if ((mis & PL011_INT_CTSM) != 0UL) {
        ctx->ImscShadow &= ~PL011_INT_CTSM;
        UartWrite32(ctx, PL011_IMSC, ctx->ImscShadow);
        if ((ctx->WaitMask & SERIAL_EV_CTS) != 0UL) {
            ctx->PendingWaitEvents |= SERIAL_EV_CTS;
        }
    }
    if ((mis & PL011_INT_LINE_ERR) != 0UL) {
        ctx->ImscShadow &= ~(mis & PL011_INT_LINE_ERR);
        UartWrite32(ctx, PL011_IMSC, ctx->ImscShadow);
    }
    if ((mis & (PL011_INT_FE | PL011_INT_PE | PL011_INT_OE)) != 0UL) {
        if ((mis & PL011_INT_FE) != 0UL) { ctx->PendingErrors |= SERIAL_ERROR_FRAMING; }
        if ((mis & PL011_INT_PE) != 0UL) { ctx->PendingErrors |= SERIAL_ERROR_PARITY; }
        if ((mis & PL011_INT_OE) != 0UL) { ctx->PendingErrors |= SERIAL_ERROR_OVERRUN; }
        if ((ctx->WaitMask & SERIAL_EV_ERR) != 0UL) {
            ctx->PendingWaitEvents |= SERIAL_EV_ERR;
        }
    }
    if ((mis & PL011_INT_BE) != 0UL) {
        ctx->PendingErrors |= SERIAL_ERROR_BREAK;
        if ((ctx->WaitMask & SERIAL_EV_BREAK) != 0UL) {
            ctx->PendingWaitEvents |= SERIAL_EV_BREAK;
        }
    }

    UartWrite32(ctx, PL011_ICR, mis);
    /* Flush posted PCIe writes across BCM2712->RP1 link before ISR return */
    (VOID)UartRead32(ctx, PL011_MIS);
    WdfInterruptQueueDpcForIsr(Interrupt);
    return TRUE;
}

_Use_decl_annotations_
VOID
Rp1UartEvtInterruptDpc(
    WDFINTERRUPT Interrupt,
    WDFOBJECT AssociatedObject
)
{
    UNREFERENCED_PARAMETER(AssociatedObject);
    PRP1_UART_CONTEXT ctx = Rp1UartGetContext(WdfInterruptGetDevice(Interrupt));
    BOOLEAN notifyTxReady = FALSE;
    BOOLEAN notifyRxReady = FALSE;
    BOOLEAN notifyDrain = FALSE;
    BOOLEAN startDrainTimer = FALSE;
    ULONG waitEvents = 0;

    WdfInterruptAcquireLock(Interrupt);

    if (ctx->TxNotifyArmed && (UartRead32(ctx, PL011_FR) & PL011_FR_TXFF) == 0UL) {
        ctx->TxNotifyArmed = FALSE;
        notifyTxReady = TRUE;
    }

    if (ctx->RxNotifyArmed && (UartRead32(ctx, PL011_FR) & PL011_FR_RXFE) == 0UL) {
        ctx->RxNotifyArmed = FALSE;
        notifyRxReady = TRUE;
    }

    if (ctx->DrainPending) {
        ULONG fr = UartRead32(ctx, PL011_FR);
        if ((fr & PL011_FR_TXFE) != 0UL && (fr & PL011_FR_BUSY) == 0UL) {
            ctx->DrainPending = FALSE;
            notifyDrain = TRUE;
            waitEvents |= (ctx->WaitMask & SERIAL_EV_TXEMPTY);
        } else {
            startDrainTimer = TRUE;
        }
    }

    waitEvents |= ctx->PendingWaitEvents;
    ctx->PendingWaitEvents = 0UL;
    Rp1UartUpdateImscLocked(ctx);

    WdfInterruptReleaseLock(Interrupt);

    if (notifyTxReady) {
        SerCx2PioTransmitReady(ctx->PioTransmit);
    }
    if (notifyRxReady) {
        SerCx2PioReceiveReady(ctx->PioReceive);
    }
    if (notifyDrain) {
        SerCx2PioTransmitDrainFifoComplete(ctx->PioTransmit);
    } else if (startDrainTimer) {
        WdfTimerStart(ctx->DrainTimer, WDF_REL_TIMEOUT_IN_MS(1));
    }
    if (waitEvents != 0UL) {
        SerCx2CompleteWait(ctx->Device, waitEvents);
    }
}

_Use_decl_annotations_
VOID
Rp1UartEvtDrainTimer(WDFTIMER Timer)
{
    PRP1_UART_CONTEXT ctx = Rp1UartGetContext(WdfTimerGetParentObject(Timer));
    BOOLEAN notifyDrain = FALSE;
    BOOLEAN reschedule = FALSE;
    ULONG txEmptyEvt = 0;

    if (ctx->MmioVirt == NULL) {
        return;
    }

    WdfInterruptAcquireLock(ctx->Interrupt);
    if (ctx->DrainPending) {
        ULONG fr = UartRead32(ctx, PL011_FR);
        if ((fr & PL011_FR_TXFE) != 0UL && (fr & PL011_FR_BUSY) == 0UL) {
            ctx->DrainPending = FALSE;
            notifyDrain = TRUE;
            txEmptyEvt = ctx->WaitMask & SERIAL_EV_TXEMPTY;
        } else {
            reschedule = TRUE;
        }
    }
    WdfInterruptReleaseLock(ctx->Interrupt);

    if (notifyDrain) {
        SerCx2PioTransmitDrainFifoComplete(ctx->PioTransmit);
        if (txEmptyEvt != 0UL) {
            SerCx2CompleteWait(ctx->Device, txEmptyEvt);
        }
    } else if (reschedule) {
        WdfTimerStart(ctx->DrainTimer, WDF_REL_TIMEOUT_IN_MS(1));
    }
}

_Use_decl_annotations_
NTSTATUS
Rp1UartEvtFileOpen(WDFDEVICE Device)
{
    PRP1_UART_CONTEXT ctx = Rp1UartGetContext(Device);
    NTSTATUS status;

    if (ctx->PortIndex >= 5UL) {
        return STATUS_ACCESS_DENIED;
    }

    status = Rp1UartClaimTxRxPins(ctx);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    Rp1UartWaitTxIdlePassive(ctx);
    WdfInterruptAcquireLock(ctx->Interrupt);
    ctx->PendingErrors = 0UL;
    ctx->PendingWaitEvents = 0UL;
    ctx->HandFlow.ControlHandShake = 0UL;
    ctx->HandFlow.FlowReplace      = 0UL;
    UartWrite32(ctx, PL011_RSR_ECR, 0xFFUL);
    UartWrite32(ctx, PL011_ICR, 0x7FFUL);
    Rp1UartProgramHardwareLocked(ctx);
    Rp1UartUpdateImscLocked(ctx);
    WdfInterruptReleaseLock(ctx->Interrupt);

    Rp1UartEnableCoreIrq(ctx, TRUE);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
VOID
Rp1UartEvtFileClose(WDFDEVICE Device)
{
    PRP1_UART_CONTEXT ctx = Rp1UartGetContext(Device);

    (VOID)WdfTimerStop(ctx->DrainTimer, FALSE);
    Rp1UartWaitTxIdlePassive(ctx);

    WdfInterruptAcquireLock(ctx->Interrupt);
    ctx->TxNotifyArmed = FALSE;
    ctx->RxNotifyArmed = FALSE;
    ctx->DrainPending  = FALSE;
    ctx->WaitMask      = 0UL;
    ctx->BreakOn       = FALSE;
    ctx->HandFlow.ControlHandShake = 0UL;
    ctx->HandFlow.FlowReplace      = 0UL;
    Rp1UartProgramHardwareLocked(ctx);
    Rp1UartUpdateImscLocked(ctx);
    WdfInterruptReleaseLock(ctx->Interrupt);

    Rp1UartReleaseAllPins(ctx);
}

_Use_decl_annotations_
VOID
Rp1UartEvtSetWaitMask(
    WDFDEVICE Device,
    WDFREQUEST Request,
    ULONG WaitMask
)
{
    PRP1_UART_CONTEXT ctx = Rp1UartGetContext(Device);

    WdfInterruptAcquireLock(ctx->Interrupt);
    ctx->WaitMask = WaitMask;
    ctx->PendingWaitEvents = 0UL;
    Rp1UartUpdateImscLocked(ctx);
    WdfInterruptReleaseLock(ctx->Interrupt);

    WdfRequestComplete(Request, STATUS_SUCCESS);
}

_Use_decl_annotations_
VOID
Rp1UartEvtPurgeFifos(
    WDFDEVICE Device,
    BOOLEAN PurgeRxFifo,
    BOOLEAN PurgeTxFifo
)
{
    PRP1_UART_CONTEXT ctx = Rp1UartGetContext(Device);

    if (ctx->MmioVirt == NULL) {
        return;
    }
    if (PurgeTxFifo) {
        (VOID)WdfTimerStop(ctx->DrainTimer, FALSE);
    }

    WdfInterruptAcquireLock(ctx->Interrupt);
    if (ctx->MmioVirt != NULL) {
        if (PurgeRxFifo) {
            for (ULONG n = 0;
                 n < (RP1_UART_FIFO_SIZE * 2UL) && (UartRead32(ctx, PL011_FR) & PL011_FR_RXFE) == 0UL;
                 n++) {
                (VOID)UartRead32(ctx, PL011_DR);
            }
            UartWrite32(ctx, PL011_RSR_ECR, 0xFFUL);
        }
        if (PurgeTxFifo) {
            ULONG cr  = UartRead32(ctx, PL011_CR);
            ULONG lcr = UartRead32(ctx, PL011_LCR_H);
            UartWrite32(ctx, PL011_CR, cr & ~PL011_CR_UARTEN);
            __dsb(_ARM64_BARRIER_SY);
            UartWrite32(ctx, PL011_LCR_H, lcr & ~PL011_LCR_FEN);
            UartWrite32(ctx, PL011_LCR_H, lcr | PL011_LCR_FEN);
            UartWrite32(ctx, PL011_CR, cr);
            __dsb(_ARM64_BARRIER_SY);
            ctx->DrainPending = FALSE;
            Rp1UartUpdateImscLocked(ctx);
        }
    }
    WdfInterruptReleaseLock(ctx->Interrupt);
}

_Use_decl_annotations_
NTSTATUS
Rp1UartEvtApplyConfig(
    WDFDEVICE Device,
    PVOID ConnectionParameters
)
{
    PRP1_UART_CONTEXT ctx = Rp1UartGetContext(Device);
    PRH_QUERY_CONNECTION_PROPERTIES_OUTPUT_BUFFER rhOut =
        (PRH_QUERY_CONNECTION_PROPERTIES_OUTPUT_BUFFER)ConnectionParameters;
    PNP_SERIAL_BUS_DESCRIPTOR busDesc;
    const UCHAR *raw;
    ULONG baud = 115200UL;
    UCHAR parity = 0;
    UCHAR dataBitsCode;
    UCHAR stopBitsCode;
    UCHAR flowCode;

    if (rhOut == NULL || rhOut->PropertiesLength < (sizeof(PNP_SERIAL_BUS_DESCRIPTOR) + 10UL)) {
        return STATUS_INVALID_PARAMETER;
    }

    raw = (const UCHAR *)rhOut->ConnectionProperties;
    RtlCopyMemory(&busDesc, raw, sizeof(busDesc));
    if (busDesc.SerialBusType != SERIAL_BUS_UART_DESCRIPTOR_TYPE) {
        return STATUS_INVALID_PARAMETER;
    }

    /*
     * Per ACPI 6.5 Section 6.4.3.8.2 (UARTSerialBusV2):
     *   TypeSpecificFlags[1:0] = FlowControl (0=None, 1=Hardware)
     *   TypeSpecificFlags[3:2] = StopBits    (1=1, 2=1.5, 3=2)
     *   TypeSpecificFlags[6:4] = DataBits    (0=5, 1=6, 2=7, 3=8, 4=9)
     *   Parity byte            = 0=None, 1=Even, 2=Odd, 3=Mark, 4=Space
     */
    RtlCopyMemory(&baud, raw + sizeof(PNP_SERIAL_BUS_DESCRIPTOR), sizeof(baud));
    parity       = raw[sizeof(PNP_SERIAL_BUS_DESCRIPTOR) + 8];
    flowCode     = (UCHAR)(busDesc.TypeSpecificFlags & 0x03U);
    stopBitsCode = (UCHAR)((busDesc.TypeSpecificFlags >> 2) & 0x03U);
    dataBitsCode = (UCHAR)((busDesc.TypeSpecificFlags >> 4) & 0x07U);

    if (flowCode == 1U) {
        NTSTATUS flowSt = Rp1UartSyncCtsRtsPins(ctx, TRUE);
        if (!NT_SUCCESS(flowSt)) {
            return flowSt;
        }
    }

    {
        UCHAR winParity;
        switch (parity) {
        case 1U: winParity = EVEN_PARITY; break;
        case 2U: winParity = ODD_PARITY; break;
        case 3U: winParity = MARK_PARITY; break;
        case 4U: winParity = SPACE_PARITY; break;
        default: winParity = NO_PARITY; break;
        }

        Rp1UartWaitTxIdlePassive(ctx);
        WdfInterruptAcquireLock(ctx->Interrupt);
        ctx->BaudRate               = (baud > 0UL) ? baud : 115200UL;
        ctx->LineControl.WordLength = (dataBitsCode <= 3U) ? (UCHAR)(5U + dataBitsCode) : 8U;
        ctx->LineControl.StopBits   = (stopBitsCode == 3U) ? STOP_BITS_2 : STOP_BIT_1;
        ctx->LineControl.Parity     = winParity;
        if (flowCode == 1U) {
            ctx->HandFlow.ControlHandShake = SERIAL_CTS_HANDSHAKE;
            ctx->HandFlow.FlowReplace      = SERIAL_RTS_HANDSHAKE;
        } else {
            ctx->HandFlow.ControlHandShake = 0UL;
            ctx->HandFlow.FlowReplace      = 0UL;
        }
        Rp1UartProgramHardwareLocked(ctx);
        WdfInterruptReleaseLock(ctx->Interrupt);
    }

    if (flowCode != 1U) {
        (VOID)Rp1UartSyncCtsRtsPins(ctx, FALSE);
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Rp1UartEvtControl(
    WDFDEVICE Device,
    WDFREQUEST Request,
    size_t OutputBufferLength,
    size_t InputBufferLength,
    ULONG IoControlCode
)
{
    UNREFERENCED_PARAMETER(OutputBufferLength);
    UNREFERENCED_PARAMETER(InputBufferLength);
    PRP1_UART_CONTEXT ctx = Rp1UartGetContext(Device);
    NTSTATUS status = STATUS_SUCCESS;
    ULONG_PTR bytesReturned = 0;

    switch (IoControlCode) {
    case IOCTL_SERIAL_SET_BAUD_RATE: {
        PSERIAL_BAUD_RATE br = NULL;
        status = WdfRequestRetrieveInputBuffer(Request, sizeof(SERIAL_BAUD_RATE), (PVOID *)&br, NULL);
        if (NT_SUCCESS(status)) {
            if (br->BaudRate < 300UL || br->BaudRate > 3125000UL) {
                status = STATUS_INVALID_PARAMETER;
            } else {
                Rp1UartWaitTxIdlePassive(ctx);
                WdfInterruptAcquireLock(ctx->Interrupt);
                ctx->BaudRate = br->BaudRate;
                Rp1UartProgramHardwareLocked(ctx);
                WdfInterruptReleaseLock(ctx->Interrupt);
            }
        }
        break;
    }

    case IOCTL_SERIAL_GET_BAUD_RATE: {
        PSERIAL_BAUD_RATE br = NULL;
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(SERIAL_BAUD_RATE), (PVOID *)&br, NULL);
        if (NT_SUCCESS(status)) {
            WdfInterruptAcquireLock(ctx->Interrupt);
            br->BaudRate = ctx->BaudRate;
            WdfInterruptReleaseLock(ctx->Interrupt);
            bytesReturned = sizeof(SERIAL_BAUD_RATE);
        }
        break;
    }

    case IOCTL_SERIAL_SET_LINE_CONTROL: {
        PSERIAL_LINE_CONTROL lc = NULL;
        status = WdfRequestRetrieveInputBuffer(Request, sizeof(SERIAL_LINE_CONTROL), (PVOID *)&lc, NULL);
        if (NT_SUCCESS(status)) {
            if (lc->WordLength < 5 || lc->WordLength > 8 ||
                (lc->StopBits != STOP_BIT_1 && lc->StopBits != STOP_BITS_2) ||
                lc->Parity > SPACE_PARITY) {
                status = STATUS_INVALID_PARAMETER;
            } else {
                Rp1UartWaitTxIdlePassive(ctx);
                WdfInterruptAcquireLock(ctx->Interrupt);
                ctx->LineControl = *lc;
                Rp1UartProgramHardwareLocked(ctx);
                WdfInterruptReleaseLock(ctx->Interrupt);
            }
        }
        break;
    }

    case IOCTL_SERIAL_GET_LINE_CONTROL: {
        PSERIAL_LINE_CONTROL lc = NULL;
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(SERIAL_LINE_CONTROL), (PVOID *)&lc, NULL);
        if (NT_SUCCESS(status)) {
            WdfInterruptAcquireLock(ctx->Interrupt);
            *lc = ctx->LineControl;
            WdfInterruptReleaseLock(ctx->Interrupt);
            bytesReturned = sizeof(SERIAL_LINE_CONTROL);
        }
        break;
    }

    case IOCTL_SERIAL_SET_HANDFLOW: {
        PSERIAL_HANDFLOW hf = NULL;
        status = WdfRequestRetrieveInputBuffer(Request, sizeof(SERIAL_HANDFLOW), (PVOID *)&hf, NULL);
        if (NT_SUCCESS(status)) {
            SERIAL_HANDFLOW hfCopy = *hf;
            BOOLEAN hadCts = FALSE;
            WdfInterruptAcquireLock(ctx->Interrupt);
            hadCts = ((ctx->HandFlow.ControlHandShake & SERIAL_CTS_HANDSHAKE) != 0UL) ? TRUE : FALSE;
            WdfInterruptReleaseLock(ctx->Interrupt);
            /*
             * Windows.Devices.SerialCommunication!SerialDeviceServer::put_Handshake(None)
             * clears SERIAL_CTS_HANDSHAKE in ControlHandShake without clearing bit 7
             * (SERIAL_RTS_HANDSHAKE) in FlowReplace from a prior RequestToSend state.
             */
            if (hadCts &&
                (hfCopy.ControlHandShake & SERIAL_CTS_HANDSHAKE) == 0UL &&
                (hfCopy.FlowReplace & SERIAL_RTS_MASK) == SERIAL_RTS_HANDSHAKE) {
                hfCopy.FlowReplace &= ~SERIAL_RTS_MASK;
            }
            BOOLEAN wantHwFlow = (((hfCopy.ControlHandShake & SERIAL_CTS_HANDSHAKE) != 0UL) ||
                                  ((hfCopy.FlowReplace & SERIAL_RTS_MASK) == SERIAL_RTS_HANDSHAKE)) ? TRUE : FALSE;
            if (wantHwFlow) {
                status = Rp1UartSyncCtsRtsPins(ctx, TRUE);
            }
            if (NT_SUCCESS(status)) {
                Rp1UartWaitTxIdlePassive(ctx);
                WdfInterruptAcquireLock(ctx->Interrupt);
                ctx->HandFlow = hfCopy;
                Rp1UartProgramHardwareLocked(ctx);
                WdfInterruptReleaseLock(ctx->Interrupt);
                if (!wantHwFlow) {
                    (VOID)Rp1UartSyncCtsRtsPins(ctx, FALSE);
                }
            }
        }
        break;
    }

    case IOCTL_SERIAL_GET_HANDFLOW: {
        PSERIAL_HANDFLOW hf = NULL;
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(SERIAL_HANDFLOW), (PVOID *)&hf, NULL);
        if (NT_SUCCESS(status)) {
            WdfInterruptAcquireLock(ctx->Interrupt);
            *hf = ctx->HandFlow;
            WdfInterruptReleaseLock(ctx->Interrupt);
            bytesReturned = sizeof(SERIAL_HANDFLOW);
        }
        break;
    }

    case IOCTL_SERIAL_SET_CHARS: {
        PSERIAL_CHARS sc = NULL;
        status = WdfRequestRetrieveInputBuffer(Request, sizeof(SERIAL_CHARS), (PVOID *)&sc, NULL);
        if (NT_SUCCESS(status)) {
            WdfInterruptAcquireLock(ctx->Interrupt);
            ctx->SpecialChars = *sc;
            WdfInterruptReleaseLock(ctx->Interrupt);
        }
        break;
    }

    case IOCTL_SERIAL_GET_CHARS: {
        PSERIAL_CHARS sc = NULL;
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(SERIAL_CHARS), (PVOID *)&sc, NULL);
        if (NT_SUCCESS(status)) {
            WdfInterruptAcquireLock(ctx->Interrupt);
            *sc = ctx->SpecialChars;
            WdfInterruptReleaseLock(ctx->Interrupt);
            bytesReturned = sizeof(SERIAL_CHARS);
        }
        break;
    }

    case IOCTL_SERIAL_SET_RTS:
    case IOCTL_SERIAL_CLR_RTS:
        WdfInterruptAcquireLock(ctx->Interrupt);
        ctx->RtsState = (IoControlCode == IOCTL_SERIAL_SET_RTS);
        if (ctx->MmioVirt != NULL &&
            (ctx->HandFlow.FlowReplace & SERIAL_RTS_MASK) != SERIAL_RTS_HANDSHAKE) {
            ULONG cr = UartRead32(ctx, PL011_CR);
            if (ctx->RtsState || (ctx->HandFlow.FlowReplace & SERIAL_RTS_MASK) == SERIAL_RTS_CONTROL) {
                cr |= PL011_CR_RTS;
            } else {
                cr &= ~PL011_CR_RTS;
            }
            UartWrite32(ctx, PL011_CR, cr);
            __dsb(_ARM64_BARRIER_SY);
        }
        WdfInterruptReleaseLock(ctx->Interrupt);
        break;

    case IOCTL_SERIAL_SET_DTR:
    case IOCTL_SERIAL_CLR_DTR:
        WdfInterruptAcquireLock(ctx->Interrupt);
        ctx->DtrState = (IoControlCode == IOCTL_SERIAL_SET_DTR);
        WdfInterruptReleaseLock(ctx->Interrupt);
        break;

    case IOCTL_SERIAL_GET_DTRRTS: {
        PULONG val = NULL;
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(ULONG), (PVOID *)&val, NULL);
        if (NT_SUCCESS(status)) {
            WdfInterruptAcquireLock(ctx->Interrupt);
            *val = (ctx->DtrState ? SERIAL_DTR_STATE : 0UL) |
                   (ctx->RtsState ? SERIAL_RTS_STATE : 0UL);
            WdfInterruptReleaseLock(ctx->Interrupt);
            bytesReturned = sizeof(ULONG);
        }
        break;
    }

    case IOCTL_SERIAL_GET_MODEMSTATUS: {
        PULONG ms = NULL;
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(ULONG), (PVOID *)&ms, NULL);
        if (NT_SUCCESS(status)) {
            ULONG fr = 0UL;
            WdfInterruptAcquireLock(ctx->Interrupt);
            if (ctx->MmioVirt != NULL) {
                fr = UartRead32(ctx, PL011_FR);
            }
            WdfInterruptReleaseLock(ctx->Interrupt);
            /* PL011 FR.CTS == 1 indicates CTS pin asserted (low at wire) */
            *ms = ((fr & PL011_FR_CTS) != 0UL) ? SERIAL_CTS_STATE : 0UL;
            bytesReturned = sizeof(ULONG);
        }
        break;
    }

    case IOCTL_SERIAL_GET_COMMSTATUS: {
        PSERIAL_STATUS st = NULL;
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(SERIAL_STATUS), (PVOID *)&st, NULL);
        if (NT_SUCCESS(status)) {
            RtlZeroMemory(st, sizeof(*st));
            WdfInterruptAcquireLock(ctx->Interrupt);
            st->Errors = ctx->PendingErrors;
            ctx->PendingErrors = 0UL;
            st->AmountInInQueue = (ctx->MmioVirt != NULL && (UartRead32(ctx, PL011_FR) & PL011_FR_RXFE) == 0UL) ? 1UL : 0UL;
            st->AmountInOutQueue = (ctx->MmioVirt != NULL && (UartRead32(ctx, PL011_FR) & PL011_FR_TXFE) == 0UL) ? 1UL : 0UL;
            WdfInterruptReleaseLock(ctx->Interrupt);
            bytesReturned = sizeof(SERIAL_STATUS);
        }
        break;
    }

    case IOCTL_SERIAL_GET_PROPERTIES: {
        PSERIAL_COMMPROP prop = NULL;
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(SERIAL_COMMPROP), (PVOID *)&prop, NULL);
        if (NT_SUCCESS(status)) {
            RtlZeroMemory(prop, sizeof(*prop));
            prop->PacketLength  = sizeof(SERIAL_COMMPROP);
            prop->PacketVersion = 2;
            prop->ServiceMask   = SERIAL_SP_SERIALCOMM;
            prop->MaxTxQueue    = RP1_UART_FIFO_SIZE;
            prop->MaxRxQueue    = RP1_UART_FIFO_SIZE;
            prop->MaxBaud       = SERIAL_BAUD_USER;
            prop->ProvSubType   = SERIAL_SP_RS232;
            prop->ProvCapabilities = SERIAL_PCF_RTSCTS | SERIAL_PCF_SETXCHAR | SERIAL_PCF_PARITY_CHECK;
            prop->SettableParams   = SERIAL_SP_BAUD | SERIAL_SP_PARITY | SERIAL_SP_DATABITS |
                                     SERIAL_SP_STOPBITS | SERIAL_SP_HANDSHAKING | SERIAL_SP_PARITY_CHECK;
            prop->SettableBaud     = SERIAL_BAUD_USER | SERIAL_BAUD_115200 | SERIAL_BAUD_57600 |
                                     SERIAL_BAUD_38400 | SERIAL_BAUD_19200 | SERIAL_BAUD_9600;
            prop->SettableData     = SERIAL_DATABITS_5 | SERIAL_DATABITS_6 | SERIAL_DATABITS_7 | SERIAL_DATABITS_8;
            prop->SettableStopParity = SERIAL_STOPBITS_10 | SERIAL_STOPBITS_20 |
                                       SERIAL_PARITY_NONE | SERIAL_PARITY_ODD | SERIAL_PARITY_EVEN |
                                       SERIAL_PARITY_MARK | SERIAL_PARITY_SPACE;
            prop->CurrentTxQueue   = RP1_UART_FIFO_SIZE;
            prop->CurrentRxQueue   = RP1_UART_FIFO_SIZE;
            bytesReturned = sizeof(SERIAL_COMMPROP);
        }
        break;
    }

    case IOCTL_SERIAL_SET_BREAK_ON:
    case IOCTL_SERIAL_SET_BREAK_OFF:
        WdfInterruptAcquireLock(ctx->Interrupt);
        ctx->BreakOn = (IoControlCode == IOCTL_SERIAL_SET_BREAK_ON);
        if (ctx->MmioVirt != NULL) {
            ULONG lcr = UartRead32(ctx, PL011_LCR_H);
            if (ctx->BreakOn) {
                lcr |= PL011_LCR_BRK;
            } else {
                lcr &= ~PL011_LCR_BRK;
            }
            UartWrite32(ctx, PL011_LCR_H, lcr);
            __dsb(_ARM64_BARRIER_SY);
        }
        WdfInterruptReleaseLock(ctx->Interrupt);
        break;

    case IOCTL_SERIAL_APPLY_DEFAULT_CONFIGURATION:
        Rp1UartWaitTxIdlePassive(ctx);
        WdfInterruptAcquireLock(ctx->Interrupt);
        ctx->BaudRate               = 115200UL;
        ctx->LineControl.WordLength = 8;
        ctx->LineControl.StopBits   = STOP_BIT_1;
        ctx->LineControl.Parity     = NO_PARITY;
        ctx->HandFlow.ControlHandShake = 0UL;
        ctx->HandFlow.FlowReplace      = 0UL;
        Rp1UartProgramHardwareLocked(ctx);
        WdfInterruptReleaseLock(ctx->Interrupt);
        (VOID)Rp1UartSyncCtsRtsPins(ctx, FALSE);
        break;

    case IOCTL_SERIAL_GET_MODEM_CONTROL:
    case IOCTL_SERIAL_SET_MODEM_CONTROL:
    case IOCTL_SERIAL_SET_FIFO_CONTROL:
        /* Gracefully handle non-critical optional serial diagnostics */
        status = STATUS_NOT_SUPPORTED;
        break;

    default:
        status = STATUS_NOT_SUPPORTED;
        break;
    }

    WdfRequestCompleteWithInformation(Request, status, bytesReturned);
    return status;
}

_Use_decl_annotations_
ULONG
Rp1UartPioTransmitWriteBuffer(
    SERCX2PIOTRANSMIT PioTransmit,
    PUCHAR Buffer,
    ULONG Length
)
{
    PRP1_UART_CONTEXT ctx = Rp1UartGetRef(PioTransmit)->Ctx;
    ULONG written = 0;

    if (ctx->MmioVirt == NULL || Buffer == NULL) {
        return 0;
    }

    WdfInterruptAcquireLock(ctx->Interrupt);
    while (written < Length && (UartRead32(ctx, PL011_FR) & PL011_FR_TXFF) == 0UL) {
        UartWrite32(ctx, PL011_DR, Buffer[written++]);
    }
    WdfInterruptReleaseLock(ctx->Interrupt);
    return written;
}

_Use_decl_annotations_
VOID
Rp1UartPioTransmitEnableReadyNotification(SERCX2PIOTRANSMIT PioTransmit)
{
    PRP1_UART_CONTEXT ctx = Rp1UartGetRef(PioTransmit)->Ctx;
    BOOLEAN kickDpc = FALSE;

    WdfInterruptAcquireLock(ctx->Interrupt);
    ctx->TxNotifyArmed = TRUE;
    Rp1UartUpdateImscLocked(ctx);
    if (ctx->MmioVirt != NULL && (UartRead32(ctx, PL011_FR) & PL011_FR_TXFF) == 0UL) {
        kickDpc = TRUE;
    }
    WdfInterruptReleaseLock(ctx->Interrupt);

    if (kickDpc) {
        WdfInterruptQueueDpcForIsr(ctx->Interrupt);
    }
}

_Use_decl_annotations_
BOOLEAN
Rp1UartPioTransmitCancelReadyNotification(SERCX2PIOTRANSMIT PioTransmit)
{
    PRP1_UART_CONTEXT ctx = Rp1UartGetRef(PioTransmit)->Ctx;
    BOOLEAN wasArmed;

    WdfInterruptAcquireLock(ctx->Interrupt);
    wasArmed = ctx->TxNotifyArmed;
    ctx->TxNotifyArmed = FALSE;
    Rp1UartUpdateImscLocked(ctx);
    WdfInterruptReleaseLock(ctx->Interrupt);
    return wasArmed;
}

_Use_decl_annotations_
VOID
Rp1UartPioTransmitDrainFifo(SERCX2PIOTRANSMIT PioTransmit)
{
    PRP1_UART_CONTEXT ctx = Rp1UartGetRef(PioTransmit)->Ctx;
    BOOLEAN alreadyDone = FALSE;

    if (ctx->MmioVirt == NULL) {
        SerCx2PioTransmitDrainFifoComplete(PioTransmit);
        return;
    }

    WdfInterruptAcquireLock(ctx->Interrupt);
    ULONG fr = UartRead32(ctx, PL011_FR);
    if ((fr & PL011_FR_TXFE) != 0UL && (fr & PL011_FR_BUSY) == 0UL) {
        alreadyDone = TRUE;
    } else {
        ctx->DrainPending = TRUE;
        Rp1UartUpdateImscLocked(ctx);
    }
    WdfInterruptReleaseLock(ctx->Interrupt);

    if (alreadyDone) {
        SerCx2PioTransmitDrainFifoComplete(PioTransmit);
    } else {
        WdfTimerStart(ctx->DrainTimer, WDF_REL_TIMEOUT_IN_MS(1));
    }
}

_Use_decl_annotations_
BOOLEAN
Rp1UartPioTransmitCancelDrainFifo(SERCX2PIOTRANSMIT PioTransmit)
{
    PRP1_UART_CONTEXT ctx = Rp1UartGetRef(PioTransmit)->Ctx;
    BOOLEAN wasPending;

    (VOID)WdfTimerStop(ctx->DrainTimer, FALSE);
    Rp1UartWaitTxIdlePassive(ctx);

    WdfInterruptAcquireLock(ctx->Interrupt);
    wasPending = ctx->DrainPending;
    ctx->DrainPending = FALSE;
    Rp1UartUpdateImscLocked(ctx);
    WdfInterruptReleaseLock(ctx->Interrupt);
    return wasPending;
}

_Use_decl_annotations_
VOID
Rp1UartPioTransmitPurgeFifo(
    SERCX2PIOTRANSMIT PioTransmit,
    ULONG BytesAlreadyTransmittedToHardware
)
{
    UNREFERENCED_PARAMETER(BytesAlreadyTransmittedToHardware);
    PRP1_UART_CONTEXT ctx = Rp1UartGetRef(PioTransmit)->Ctx;

    if (ctx->MmioVirt != NULL) {
        WdfInterruptAcquireLock(ctx->Interrupt);
        if (ctx->MmioVirt != NULL) {
            ULONG cr  = UartRead32(ctx, PL011_CR);
            ULONG lcr = UartRead32(ctx, PL011_LCR_H);
            UartWrite32(ctx, PL011_CR, cr & ~PL011_CR_UARTEN);
            __dsb(_ARM64_BARRIER_SY);
            UartWrite32(ctx, PL011_LCR_H, lcr & ~PL011_LCR_FEN);
            UartWrite32(ctx, PL011_LCR_H, lcr | PL011_LCR_FEN);
            UartWrite32(ctx, PL011_CR, cr);
            __dsb(_ARM64_BARRIER_SY);
        }
        ctx->DrainPending = FALSE;
        Rp1UartUpdateImscLocked(ctx);
        WdfInterruptReleaseLock(ctx->Interrupt);
    }

    SerCx2PioTransmitPurgeFifoComplete(PioTransmit, 0UL);
}

_Use_decl_annotations_
ULONG
Rp1UartPioReceiveReadBuffer(
    SERCX2PIORECEIVE PioReceive,
    PUCHAR Buffer,
    ULONG Length
)
{
    PRP1_UART_CONTEXT ctx = Rp1UartGetRef(PioReceive)->Ctx;
    ULONG readBytes = 0;

    if (ctx->MmioVirt == NULL || Buffer == NULL) {
        return 0;
    }
    if (Length > 0UL) {
        Buffer[0] = 0;
    }

    WdfInterruptAcquireLock(ctx->Interrupt);
    while (readBytes < Length && (UartRead32(ctx, PL011_FR) & PL011_FR_RXFE) == 0UL) {
        ULONG dr = UartRead32(ctx, PL011_DR);
        if ((dr & PL011_DR_FE) != 0UL) { ctx->PendingErrors |= SERIAL_ERROR_FRAMING; }
        if ((dr & PL011_DR_PE) != 0UL) { ctx->PendingErrors |= SERIAL_ERROR_PARITY; }
        if ((dr & PL011_DR_BE) != 0UL) { ctx->PendingErrors |= SERIAL_ERROR_BREAK; }
        if ((dr & PL011_DR_OE) != 0UL) { ctx->PendingErrors |= SERIAL_ERROR_OVERRUN; }
        Buffer[readBytes++] = (UCHAR)(dr & 0xFFUL);
    }
    Rp1UartUpdateImscLocked(ctx);
    WdfInterruptReleaseLock(ctx->Interrupt);
    return readBytes;
}

_Use_decl_annotations_
VOID
Rp1UartPioReceiveEnableReadyNotification(SERCX2PIORECEIVE PioReceive)
{
    PRP1_UART_CONTEXT ctx = Rp1UartGetRef(PioReceive)->Ctx;
    BOOLEAN kickDpc = FALSE;

    WdfInterruptAcquireLock(ctx->Interrupt);
    ctx->RxNotifyArmed = TRUE;
    Rp1UartUpdateImscLocked(ctx);
    if (ctx->MmioVirt != NULL && (UartRead32(ctx, PL011_FR) & PL011_FR_RXFE) == 0UL) {
        kickDpc = TRUE;
    }
    WdfInterruptReleaseLock(ctx->Interrupt);

    if (kickDpc) {
        WdfInterruptQueueDpcForIsr(ctx->Interrupt);
    }
}

_Use_decl_annotations_
BOOLEAN
Rp1UartPioReceiveCancelReadyNotification(SERCX2PIORECEIVE PioReceive)
{
    PRP1_UART_CONTEXT ctx = Rp1UartGetRef(PioReceive)->Ctx;
    BOOLEAN wasArmed;

    WdfInterruptAcquireLock(ctx->Interrupt);
    wasArmed = ctx->RxNotifyArmed;
    ctx->RxNotifyArmed = FALSE;
    Rp1UartUpdateImscLocked(ctx);
    WdfInterruptReleaseLock(ctx->Interrupt);
    return wasArmed;
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static NTSTATUS
Rp1FormatPrefixUintW(
    _Out_writes_(DstCch) PWSTR Dst,
    _In_ size_t DstCch,
    _In_ PCWSTR Prefix,
    _In_ ULONG Value
)
{
    WCHAR digits[16];
    ULONG dCount = 0;
    NTSTATUS status;

    if (Dst == NULL || DstCch == 0) {
        return STATUS_INVALID_PARAMETER;
    }
    Dst[0] = L'\0';
    status = RtlStringCchCopyW(Dst, DstCch, Prefix);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    if (Value == 0UL) {
        digits[dCount++] = L'0';
    } else {
        ULONG tmp = Value;
        WCHAR rev[16];
        ULONG rCount = 0;
        while (tmp > 0UL && rCount < RTL_NUMBER_OF(rev)) {
            rev[rCount++] = (WCHAR)(L'0' + (tmp % 10UL));
            tmp /= 10UL;
        }
        while (rCount > 0UL) {
            digits[dCount++] = rev[--rCount];
        }
    }
    digits[dCount] = L'\0';
    return RtlStringCchCatW(Dst, DstCch, digits);
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static BOOLEAN
Rp1UartIsDosComFree(_In_ ULONG ComNum, _In_opt_ PCWSTR AllowedTarget)
{
    WCHAR dosBuf[32];
    UNICODE_STRING dosStr;
    OBJECT_ATTRIBUTES oa;
    HANDLE linkHandle = NULL;
    NTSTATUS status;

    if (ComNum == 0UL || ComNum > 255UL) {
        return FALSE;
    }
    if (!NT_SUCCESS(Rp1FormatPrefixUintW(dosBuf, RTL_NUMBER_OF(dosBuf), L"\\DosDevices\\COM", ComNum))) {
        return FALSE;
    }
    RtlInitUnicodeString(&dosStr, dosBuf);
    InitializeObjectAttributes(&oa, &dosStr, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);

    status = ZwOpenSymbolicLinkObject(&linkHandle, SYMBOLIC_LINK_QUERY, &oa);
    if (!NT_SUCCESS(status)) {
        return TRUE;
    }

    if (AllowedTarget != NULL && AllowedTarget[0] != L'\0') {
        WCHAR tgtBuf[96];
        UNICODE_STRING tgtStr;
        UNICODE_STRING allowedStr;
        ULONG retLen = 0;

        RtlZeroMemory(tgtBuf, sizeof(tgtBuf));
        tgtStr.Length = 0;
        tgtStr.MaximumLength = sizeof(tgtBuf) - sizeof(WCHAR);
        tgtStr.Buffer = tgtBuf;
        if (NT_SUCCESS(ZwQuerySymbolicLinkObject(linkHandle, &tgtStr, &retLen))) {
            RtlInitUnicodeString(&allowedStr, AllowedTarget);
            if (RtlEqualUnicodeString(&tgtStr, &allowedStr, TRUE)) {
                ZwClose(linkHandle);
                return TRUE;
            }
        }
    }

    ZwClose(linkHandle);
    return FALSE;
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static BOOLEAN
Rp1UartTryClaimComNumber(_In_ ULONG ComNum)
{
    if (ComNum == 0UL || ComNum > 255UL) {
        return FALSE;
    }
    return (InterlockedBitTestAndSet(&g_Rp1UartComBitmap[ComNum >> 5], (LONG)(ComNum & 31UL)) == 0) ? TRUE : FALSE;
}

static VOID
Rp1UartUnclaimComNumber(_In_ PRP1_UART_CONTEXT Ctx)
{
    if (Ctx->ComBitClaimed && Ctx->ComPortNumber > 0UL && Ctx->ComPortNumber <= 255UL) {
        (VOID)InterlockedBitTestAndReset(&g_Rp1UartComBitmap[Ctx->ComPortNumber >> 5],
                                         (LONG)(Ctx->ComPortNumber & 31UL));
        Ctx->ComBitClaimed = FALSE;
    }
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static VOID
Rp1UartSetupComPortIdentity(_In_ WDFDEVICE Device, _In_ PRP1_UART_CONTEXT Ctx)
{
    PDEVICE_OBJECT pdo = WdfDeviceWdmGetPhysicalDevice(Device);
    WCHAR instBuf[128];
    WCHAR pdoNameBuf[48];
    DEVPROPTYPE propType = 0;
    ULONG reqSize = 0;
    ULONG retLen = 0;
    ULONG uid = 0xFFFFFFFFUL;
    WDFKEY devKey = NULL;
    ULONG chosenCom = 0UL;

    Ctx->ExposeComPort = FALSE;
    Ctx->PortIndex = 0xFFFFFFFFUL;

    if (pdo == NULL) {
        return;
    }

    RtlZeroMemory(instBuf, sizeof(instBuf));
    if (NT_SUCCESS(IoGetDevicePropertyData(
            pdo, &DEVPKEY_Device_InstanceId, LOCALE_NEUTRAL, 0,
            sizeof(instBuf) - sizeof(WCHAR), instBuf, &reqSize, &propType))) {
        const WCHAR *slash = NULL;
        for (const WCHAR *p = instBuf; *p != L'\0'; p++) {
            if (*p == L'\\') {
                slash = p;
            }
        }
        if (slash != NULL && slash[1] >= L'0' && slash[1] <= L'9') {
            uid = 0UL;
            for (const WCHAR *d = slash + 1; *d >= L'0' && *d <= L'9'; d++) {
                uid = (uid * 10UL) + (ULONG)(*d - L'0');
                if (uid > 1000UL) {
                    uid = 0xFFFFFFFFUL;
                    break;
                }
            }
        }
    }

    Ctx->PortIndex = uid;
    if (uid > 4UL) {
        /* URT5 (or unknown instance) is internal motherboard-only; do not expose COMx */
        return;
    }

    RtlZeroMemory(pdoNameBuf, sizeof(pdoNameBuf));
    if (!NT_SUCCESS(IoGetDeviceProperty(
            pdo, DevicePropertyPhysicalDeviceObjectName,
            sizeof(pdoNameBuf) - sizeof(WCHAR), pdoNameBuf, &retLen)) ||
        pdoNameBuf[0] == L'\0') {
        return;
    }

    if (!NT_SUCCESS(RtlStringCchCopyW(Ctx->SercxTargetBuf, RTL_NUMBER_OF(Ctx->SercxTargetBuf), pdoNameBuf)) ||
        !NT_SUCCESS(RtlStringCchCatW(Ctx->SercxTargetBuf, RTL_NUMBER_OF(Ctx->SercxTargetBuf), L"\\SERCX"))) {
        return;
    }

    if (NT_SUCCESS(WdfDeviceOpenRegistryKey(
            Device, PLUGPLAY_REGKEY_DEVICE, KEY_READ | KEY_WRITE,
            WDF_NO_OBJECT_ATTRIBUTES, &devKey))) {
        WCHAR existingPortBuf[16] = { 0 };
        UNICODE_STRING existingPort;
        UNICODE_STRING portValName;

        existingPort.Length = 0;
        existingPort.MaximumLength = sizeof(existingPortBuf) - sizeof(WCHAR);
        existingPort.Buffer = existingPortBuf;
        RtlInitUnicodeString(&portValName, L"PortName");

        if (NT_SUCCESS(WdfRegistryQueryUnicodeString(devKey, &portValName, NULL, &existingPort)) &&
            existingPort.Length >= (4 * sizeof(WCHAR)) &&
            (existingPort.Buffer[0] == L'C' || existingPort.Buffer[0] == L'c') &&
            (existingPort.Buffer[1] == L'O' || existingPort.Buffer[1] == L'o') &&
            (existingPort.Buffer[2] == L'M' || existingPort.Buffer[2] == L'm')) {
            ULONG parsed = 0UL;
            ULONG chars = existingPort.Length / sizeof(WCHAR);
            BOOLEAN validDigits = (chars > 3UL);
            for (ULONG i = 3UL; i < chars; i++) {
                WCHAR ch = existingPort.Buffer[i];
                if (ch == L'\0') {
                    validDigits = (i > 3UL);
                    break;
                }
                if (ch < L'0' || ch > L'9') {
                    validDigits = FALSE;
                    break;
                }
                parsed = (parsed * 10UL) + (ULONG)(ch - L'0');
                if (parsed > 255UL) {
                    validDigits = FALSE;
                    break;
                }
            }
            if (validDigits && parsed >= 1UL && parsed <= 255UL &&
                Rp1UartIsDosComFree(parsed, Ctx->SercxTargetBuf) &&
                Rp1UartTryClaimComNumber(parsed)) {
                chosenCom = parsed;
                Ctx->ComBitClaimed = TRUE;
            }
        }
    }

    if (chosenCom == 0UL) {
        ULONG preferred = 3UL + uid;
        for (ULONG cand = preferred; cand <= 255UL; cand++) {
            if (Rp1UartIsDosComFree(cand, Ctx->SercxTargetBuf) &&
                Rp1UartTryClaimComNumber(cand)) {
                chosenCom = cand;
                Ctx->ComBitClaimed = TRUE;
                break;
            }
        }
    }

    if (chosenCom != 0UL) {
        Ctx->ComPortNumber = chosenCom;
        (VOID)Rp1FormatPrefixUintW(Ctx->ComPortName, RTL_NUMBER_OF(Ctx->ComPortName), L"COM", chosenCom);
        (VOID)Rp1FormatPrefixUintW(Ctx->DosLinkBuf, RTL_NUMBER_OF(Ctx->DosLinkBuf), L"\\DosDevices\\COM", chosenCom);
        (VOID)Rp1FormatPrefixUintW(Ctx->SerialCommValueName, RTL_NUMBER_OF(Ctx->SerialCommValueName), L"\\Device\\Rp1Uart", uid);

        if (devKey != NULL) {
            UNICODE_STRING portNameKey, sercxNameKey, comStr;
            RtlInitUnicodeString(&portNameKey, L"PortName");
            RtlInitUnicodeString(&sercxNameKey, L"SerCxFriendlyName");
            RtlInitUnicodeString(&comStr, Ctx->ComPortName);
            (VOID)WdfRegistryAssignUnicodeString(devKey, &portNameKey, &comStr);
            (VOID)WdfRegistryAssignUnicodeString(devKey, &sercxNameKey, &comStr);
        }
        Ctx->ExposeComPort = TRUE;
    }

    if (devKey != NULL) {
        WdfRegistryClose(devKey);
    }
}

_Use_decl_annotations_
NTSTATUS
Rp1UartEvtPrepareHardware(
    WDFDEVICE Device,
    WDFCMRESLIST ResourcesRaw,
    WDFCMRESLIST ResourcesTranslated
)
{
    UNREFERENCED_PARAMETER(ResourcesRaw);
    PRP1_UART_CONTEXT ctx = Rp1UartGetContext(Device);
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

    if (ctx->MmioVirt == NULL || ctx->MmioLength < RP1_UART_MIN_WINDOW_BYTES) {
        if (ctx->MmioVirt != NULL) {
            MmUnmapIoSpace(ctx->MmioVirt, ctx->MmioLength);
            ctx->MmioVirt = NULL;
        }
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    Rp1UartIdentifyPort(ctx->MmioPhys, &ctx->PortIndex, &ctx->Rp1Vector);
    if (ctx->Rp1Vector == RP1_INVALID_VECTOR) {
        MmUnmapIoSpace(ctx->MmioVirt, ctx->MmioLength);
        ctx->MmioVirt = NULL;
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    if (ctx->GpioNotifyEntry == NULL) {
        (VOID)IoRegisterPlugPlayNotification(
            EventCategoryDeviceInterfaceChange,
            PNPNOTIFY_DEVICE_INTERFACE_INCLUDE_EXISTING_INTERFACES,
            (PVOID)&GUID_DEVINTERFACE_RP1_GPIO,
            WdfDriverWdmGetDriverObject(WdfDeviceGetDriver(Device)),
            Rp1UartGpioNotification,
            ctx,
            &ctx->GpioNotifyEntry
        );
    }

    if (ctx->ClkNotifyEntry == NULL) {
        (VOID)IoRegisterPlugPlayNotification(
            EventCategoryDeviceInterfaceChange,
            PNPNOTIFY_DEVICE_INTERFACE_INCLUDE_EXISTING_INTERFACES,
            (PVOID)&GUID_DEVINTERFACE_RP1_CLK,
            WdfDriverWdmGetDriverObject(WdfDeviceGetDriver(Device)),
            Rp1UartClkNotification,
            ctx,
            &ctx->ClkNotifyEntry
        );
    }

    if (ctx->CoreNotifyEntry == NULL) {
        (VOID)IoRegisterPlugPlayNotification(
            EventCategoryDeviceInterfaceChange,
            PNPNOTIFY_DEVICE_INTERFACE_INCLUDE_EXISTING_INTERFACES,
            (PVOID)&GUID_DEVINTERFACE_RP1_CORE,
            WdfDriverWdmGetDriverObject(WdfDeviceGetDriver(Device)),
            Rp1UartCoreNotification,
            ctx,
            &ctx->CoreNotifyEntry
        );
    }

    if (ctx->ExposeComPort && ctx->PortIndex <= 4UL &&
        ctx->DosLinkBuf[0] != L'\0' && ctx->SercxTargetBuf[0] != L'\0') {
        UNICODE_STRING dosStr;
        UNICODE_STRING tgtStr;
        NTSTATUS linkSt;

        if (!ctx->ComBitClaimed && ctx->ComPortNumber != 0UL) {
            ctx->ComBitClaimed = Rp1UartTryClaimComNumber(ctx->ComPortNumber);
        }

        RtlInitUnicodeString(&dosStr, ctx->DosLinkBuf);
        RtlInitUnicodeString(&tgtStr, ctx->SercxTargetBuf);
        linkSt = IoCreateSymbolicLink(&dosStr, &tgtStr);
        if (linkSt == STATUS_OBJECT_NAME_COLLISION &&
            Rp1UartIsDosComFree(ctx->ComPortNumber, ctx->SercxTargetBuf)) {
            (VOID)IoDeleteSymbolicLink(&dosStr);
            linkSt = IoCreateSymbolicLink(&dosStr, &tgtStr);
        }
        if (NT_SUCCESS(linkSt)) {
            ctx->SymLinkCreated = TRUE;
        }

        (VOID)RtlCreateRegistryKey(RTL_REGISTRY_DEVICEMAP, L"SERIALCOMM");
        if (NT_SUCCESS(RtlWriteRegistryValue(
                RTL_REGISTRY_DEVICEMAP,
                L"SERIALCOMM",
                ctx->SerialCommValueName,
                REG_SZ,
                ctx->ComPortName,
                (ULONG)((wcslen(ctx->ComPortName) + 1U) * sizeof(WCHAR))))) {
            ctx->SerialCommWritten = TRUE;
        }
    }

    KdPrintEx((DPFLTR_IHVDRIVER_ID, DPFLTR_INFO_LEVEL,
        "RasPutWin rp1uart: URT%u mapped @ 0x%llx (RP1Vec=%u ClkHz=%u Port=%ws)\n",
        ctx->PortIndex, (ULONGLONG)ctx->MmioPhys.QuadPart, ctx->Rp1Vector, ctx->UartClkHz,
        ctx->ExposeComPort ? ctx->ComPortName : L"internal"));
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Rp1UartEvtReleaseHardware(
    WDFDEVICE Device,
    WDFCMRESLIST ResourcesTranslated
)
{
    UNREFERENCED_PARAMETER(ResourcesTranslated);
    PRP1_UART_CONTEXT ctx = Rp1UartGetContext(Device);

    (VOID)WdfTimerStop(ctx->DrainTimer, TRUE);

    if (ctx->SerialCommWritten) {
        (VOID)RtlDeleteRegistryValue(RTL_REGISTRY_DEVICEMAP, L"SERIALCOMM", ctx->SerialCommValueName);
        ctx->SerialCommWritten = FALSE;
    }
    if (ctx->SymLinkCreated) {
        UNICODE_STRING dosStr;
        RtlInitUnicodeString(&dosStr, ctx->DosLinkBuf);
        (VOID)IoDeleteSymbolicLink(&dosStr);
        ctx->SymLinkCreated = FALSE;
    }
    Rp1UartUnclaimComNumber(ctx);

    Rp1UartReleaseAllPins(ctx);
    if (ctx->GpioNotifyEntry != NULL) {
        (VOID)IoUnregisterPlugPlayNotificationEx(ctx->GpioNotifyEntry);
        ctx->GpioNotifyEntry = NULL;
    }
    Rp1UartDropGpioMuxIf(ctx);
    if (ctx->GpioTarget != NULL) {
        WdfIoTargetClose(ctx->GpioTarget);
        WdfObjectDelete(ctx->GpioTarget);
        ctx->GpioTarget = NULL;
    }

    if (ctx->CoreNotifyEntry != NULL) {
        (VOID)IoUnregisterPlugPlayNotificationEx(ctx->CoreNotifyEntry);
        ctx->CoreNotifyEntry = NULL;
    }
    if (ctx->ClkNotifyEntry != NULL) {
        (VOID)IoUnregisterPlugPlayNotificationEx(ctx->ClkNotifyEntry);
        ctx->ClkNotifyEntry = NULL;
    }
    Rp1UartEnableCoreIrq(ctx, FALSE);
    Rp1UartDropCoreIf(ctx);
    if (ctx->CoreTarget != NULL) {
        WdfIoTargetClose(ctx->CoreTarget);
        WdfObjectDelete(ctx->CoreTarget);
        ctx->CoreTarget = NULL;
    }
    Rp1UartDropClkIf(ctx);
    if (ctx->ClkTarget != NULL) {
        WdfIoTargetClose(ctx->ClkTarget);
        WdfObjectDelete(ctx->ClkTarget);
        ctx->ClkTarget = NULL;
    }
    if (ctx->MmioVirt != NULL) {
        UartWrite32(ctx, PL011_IMSC, 0UL);
        UartWrite32(ctx, PL011_CR, 0UL);
        MmUnmapIoSpace(ctx->MmioVirt, ctx->MmioLength);
        ctx->MmioVirt = NULL;
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Rp1UartEvtD0Entry(
    WDFDEVICE Device,
    WDF_POWER_DEVICE_STATE PreviousState
)
{
    UNREFERENCED_PARAMETER(PreviousState);
    PRP1_UART_CONTEXT ctx = Rp1UartGetContext(Device);

    if (ctx->MmioVirt == NULL) {
        return STATUS_DEVICE_NOT_READY;
    }

    WdfInterruptAcquireLock(ctx->Interrupt);
    UartWrite32(ctx, PL011_IMSC, 0UL);
    UartWrite32(ctx, PL011_ICR, 0x7FFUL);
    Rp1UartProgramHardwareLocked(ctx);
    Rp1UartUpdateImscLocked(ctx);
    WdfInterruptReleaseLock(ctx->Interrupt);

    Rp1UartEnableCoreIrq(ctx, TRUE);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Rp1UartEvtD0Exit(
    WDFDEVICE Device,
    WDF_POWER_DEVICE_STATE TargetState
)
{
    UNREFERENCED_PARAMETER(TargetState);
    PRP1_UART_CONTEXT ctx = Rp1UartGetContext(Device);

    Rp1UartEnableCoreIrq(ctx, FALSE);
    (VOID)WdfTimerStop(ctx->DrainTimer, TRUE);
    if (ctx->MmioVirt != NULL) {
        WdfInterruptAcquireLock(ctx->Interrupt);
        UartWrite32(ctx, PL011_IMSC, 0UL);
        UartWrite32(ctx, PL011_ICR, 0x7FFUL);
        WdfInterruptReleaseLock(ctx->Interrupt);
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
VOID
Rp1UartEvtDeviceContextCleanup(
    WDFOBJECT Object
)
{
    PRP1_UART_CONTEXT ctx = Rp1UartGetContext((WDFDEVICE)Object);
    Rp1UartUnclaimComNumber(ctx);
}

_Use_decl_annotations_
NTSTATUS
Rp1UartEvtDeviceAdd(
    WDFDRIVER Driver,
    PWDFDEVICE_INIT DeviceInit
)
{
    UNREFERENCED_PARAMETER(Driver);
    NTSTATUS status;
    WDF_PNPPOWER_EVENT_CALLBACKS pnpCallbacks;
    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_INTERRUPT_CONFIG irqConfig;
    WDF_TIMER_CONFIG timerConfig;
    WDF_OBJECT_ATTRIBUTES timerAttrs;
    WDFDEVICE device;
    PRP1_UART_CONTEXT ctx;
    SERCX2_CONFIG serConfig;
    SERCX2_PIO_TRANSMIT_CONFIG txConfig;
    SERCX2_PIO_RECEIVE_CONFIG rxConfig;

    status = SerCx2InitializeDeviceInit(DeviceInit);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnpCallbacks);
    pnpCallbacks.EvtDevicePrepareHardware = Rp1UartEvtPrepareHardware;
    pnpCallbacks.EvtDeviceReleaseHardware = Rp1UartEvtReleaseHardware;
    pnpCallbacks.EvtDeviceD0Entry         = Rp1UartEvtD0Entry;
    pnpCallbacks.EvtDeviceD0Exit          = Rp1UartEvtD0Exit;
    WdfDeviceInitSetPnpPowerEventCallbacks(DeviceInit, &pnpCallbacks);

    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, RP1_UART_CONTEXT);
    attrs.EvtCleanupCallback = Rp1UartEvtDeviceContextCleanup;
    status = WdfDeviceCreate(&DeviceInit, &attrs, &device);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    ctx = Rp1UartGetContext(device);
    ctx->Device                 = device;
    ctx->Rp1Vector              = RP1_INVALID_VECTOR;
    ctx->UartClkHz              = RP1_UART_DEFAULT_CLK_HZ;
    ctx->BaudRate               = 115200UL;
    ctx->LineControl.WordLength = 8;
    ctx->LineControl.StopBits   = STOP_BIT_1;
    ctx->LineControl.Parity     = NO_PARITY;
    ctx->SpecialChars.XonChar   = 0x11;
    ctx->SpecialChars.XoffChar  = 0x13;
    KeInitializeSpinLock(&ctx->DepLock);
    KeInitializeSpinLock(&ctx->PinMuxLock);

    Rp1UartSetupComPortIdentity(device, ctx);

    WDF_INTERRUPT_CONFIG_INIT(&irqConfig, Rp1UartEvtInterruptIsr, Rp1UartEvtInterruptDpc);
    status = WdfInterruptCreate(device, &irqConfig, WDF_NO_OBJECT_ATTRIBUTES, &ctx->Interrupt);
    if (!NT_SUCCESS(status)) {
        Rp1UartUnclaimComNumber(ctx);
        return status;
    }

    WDF_TIMER_CONFIG_INIT(&timerConfig, Rp1UartEvtDrainTimer);
    WDF_OBJECT_ATTRIBUTES_INIT(&timerAttrs);
    timerAttrs.ParentObject = device;
    status = WdfTimerCreate(&timerConfig, &timerAttrs, &ctx->DrainTimer);
    if (!NT_SUCCESS(status)) {
        Rp1UartUnclaimComNumber(ctx);
        return status;
    }

    SERCX2_CONFIG_INIT(&serConfig, Rp1UartEvtApplyConfig, Rp1UartEvtControl, Rp1UartEvtPurgeFifos);
    serConfig.EvtSerCx2FileOpen    = Rp1UartEvtFileOpen;
    serConfig.EvtSerCx2FileClose   = Rp1UartEvtFileClose;
    serConfig.EvtSerCx2SetWaitMask = Rp1UartEvtSetWaitMask;
    status = SerCx2InitializeDevice(device, &serConfig);
    if (!NT_SUCCESS(status)) {
        Rp1UartUnclaimComNumber(ctx);
        return status;
    }

    WDF_OBJECT_ATTRIBUTES refAttrs;

    SERCX2_PIO_TRANSMIT_CONFIG_INIT(&txConfig,
                                    Rp1UartPioTransmitWriteBuffer,
                                    Rp1UartPioTransmitEnableReadyNotification,
                                    Rp1UartPioTransmitCancelReadyNotification);
    txConfig.EvtSerCx2PioTransmitDrainFifo       = Rp1UartPioTransmitDrainFifo;
    txConfig.EvtSerCx2PioTransmitCancelDrainFifo = Rp1UartPioTransmitCancelDrainFifo;
    txConfig.EvtSerCx2PioTransmitPurgeFifo       = Rp1UartPioTransmitPurgeFifo;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&refAttrs, RP1_UART_OBJECT_REF);
    status = SerCx2PioTransmitCreate(device, &txConfig, &refAttrs, &ctx->PioTransmit);
    if (!NT_SUCCESS(status)) {
        Rp1UartUnclaimComNumber(ctx);
        return status;
    }
    Rp1UartGetRef(ctx->PioTransmit)->Ctx = ctx;

    SERCX2_PIO_RECEIVE_CONFIG_INIT(&rxConfig,
                                   Rp1UartPioReceiveReadBuffer,
                                   Rp1UartPioReceiveEnableReadyNotification,
                                   Rp1UartPioReceiveCancelReadyNotification);
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&refAttrs, RP1_UART_OBJECT_REF);
    status = SerCx2PioReceiveCreate(device, &rxConfig, &refAttrs, &ctx->PioReceive);
    if (!NT_SUCCESS(status)) {
        Rp1UartUnclaimComNumber(ctx);
        return status;
    }
    Rp1UartGetRef(ctx->PioReceive)->Ctx = ctx;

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
    WDF_DRIVER_CONFIG_INIT(&config, Rp1UartEvtDeviceAdd);
    return WdfDriverCreate(DriverObject, RegistryPath, WDF_NO_OBJECT_ATTRIBUTES, &config, WDF_NO_HANDLE);
}
