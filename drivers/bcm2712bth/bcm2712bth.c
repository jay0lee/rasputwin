/*
 * RasPutWin - BCM2712 High-Speed HCI UART & CYW43455 Bluetooth 5.0 Driver (bcm2712bth.sys)
 *
 * Function driver for ACPI\BRCM7271\0 (BCM7271 8250 High-Speed UART @ 0x107d50c000,
 * 96 MHz clock, reg-shift = 2, GSIV 308) connected to the onboard Infineon/Cypress
 * CYW43455 Bluetooth 5.0 controller on Raspberry Pi 5:
 *   1. Pulses BT_ON (GIO0 GPIO 29) via bcm2712gpio.sys to reset CYW43455 cleanly.
 *   2. Initializes BCM7271 8250 UART at 115,200 baud (DLL=52) with hardware auto RTS/CTS,
 *      executes HCI_Reset, switches to 3,000,000 baud (DLL=2, 0.000% baud error),
 *      streams BCM4345C0.hcd PatchRAM firmware via 0xFC2E Download_Minidriver,
 *      waits 250 ms after 0xFC4E Launch_RAM, re-syncs from 115,200 -> 3,000,000 baud,
 *      and programs the Raspberry Pi 5's factory OTP BD_ADDR (Board MAC + 1) via 0xFC01.
 *   3. Enumerates a static child WDF PDO (BTHX\BCM43455, Compatible ID MS_BTHX_BTHMINI)
 *      implementing Microsoft's Bluetooth Extensibility Transport DDI (bthxddi.h
 *      BTHX_DDI_VERSION_1) over an interrupt-driven H4 packet state machine so Windows 11's
 *      inbox BthMini.sys + bthport.sys + BthEnum + BthLeEnum bind natively.
 *   4. Exposes companion control device \\.\Bcm2712Bth for live diagnostics.
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 */

#include <ntddk.h>
#include <wdf.h>
#include <wdmsec.h>
#include <ntstrsafe.h>
#include <bthxddi.h>
#include "../include/rasputwin_hw.h"

/* =========================================================================
 * BCM7271 8250 UART Registers (32-bit MMIO, reg-shift = 2 -> offset = idx * 4)
 * ========================================================================= */
#define UART_RBR_OFF            0x00UL  /* Receive Buffer Register (RO, DLAB=0) */
#define UART_THR_OFF            0x00UL  /* Transmit Holding Register (WO, DLAB=0) */
#define UART_DLL_OFF            0x00UL  /* Divisor Latch Low (RW, DLAB=1) */
#define UART_IER_OFF            0x04UL  /* Interrupt Enable Register (RW, DLAB=0) */
#define UART_DLM_OFF            0x04UL  /* Divisor Latch High (RW, DLAB=1) */
#define UART_IIR_OFF            0x08UL  /* Interrupt Identification Register (RO) */
#define UART_FCR_OFF            0x08UL  /* FIFO Control Register (WO) */
#define UART_LCR_OFF            0x0CUL  /* Line Control Register (RW) */
#define UART_MCR_OFF            0x10UL  /* Modem Control Register (RW) */
#define UART_LSR_OFF            0x14UL  /* Line Status Register (RO) */

/* IER bits */
#define UART_IER_RDI            0x01UL  /* Enable Received Data Available IRQ */
#define UART_IER_THRI           0x02UL  /* Enable Transmitter Holding Empty IRQ */
#define UART_IER_RLSI           0x04UL  /* Enable Receiver Line Status IRQ */

/* IIR bits */
#define UART_IIR_NO_INT         0x01UL
#define UART_IIR_ID_MASK        0x0EUL
#define UART_IIR_RX_TIMEOUT     0x0CUL

/* FCR bits */
#define UART_FCR_ENABLE_FIFO    0x01UL
#define UART_FCR_CLEAR_RCVR     0x02UL
#define UART_FCR_CLEAR_XMIT     0x04UL
#define UART_FCR_TRIG_16        0x80UL

/* LCR bits */
#define UART_LCR_WLEN8          0x03UL  /* 8 data bits, 1 stop bit, no parity */
#define UART_LCR_DLAB           0x80UL  /* Divisor Latch Access Bit */

/* MCR bits */
#define UART_MCR_DTR            0x01UL
#define UART_MCR_RTS            0x02UL
#define UART_MCR_OUT2           0x08UL
#define UART_MCR_AFE            0x20UL  /* Hardware Auto RTS/CTS Flow Control */

/* LSR bits */
#define UART_LSR_DR             0x01UL  /* Data Ready */
#define UART_LSR_OE             0x02UL  /* Overrun Error */
#define UART_LSR_PE             0x04UL  /* Parity Error */
#define UART_LSR_FE             0x08UL  /* Framing Error */
#define UART_LSR_BI             0x10UL  /* Break Interrupt */
#define UART_LSR_THRE           0x20UL  /* Transmit Holding Register Empty */
#define UART_LSR_TEMT           0x40UL  /* Transmitter Empty */

#define BCM7271_UART_CLK_HZ     96000000UL
#define BCM7271_INIT_BAUD       115200UL
#define BCM7271_OPER_BAUD       3000000UL

#define BCM43455_HCD_LEAF       L"BCM4345C0.hcd"
#define BCM43455_HCD_PATH       L"\\SystemRoot\\System32\\drivers\\BCM4345C0.hcd"

/* H4 / HCI framing constants */
#define HCI_PKT_CMD             0x01U
#define HCI_PKT_ACL             0x02U
#define HCI_PKT_SCO             0x03U
#define HCI_PKT_EVT             0x04U
#define HCI_PKT_BCM_NULL        0x00U
#define HCI_PKT_BCM_DIAG        0x07U

#define BTH_MAX_ACL_PAYLOAD     1024UL
#define BTH_MAX_H4_PAYLOAD      1032UL  /* 4-byte ACL hdr + 1024-byte data + pad */

#define BTH_RAW_RX_RING_SIZE    16384UL /* Must be power of 2 */
#define BTH_RAW_TX_RING_SIZE    16384UL /* Must be power of 2 */
#define BTH_PENDING_PKT_SLOTS   32UL

typedef enum _H4_RX_STATE {
    H4StateWaitType = 0,
    H4StateReadHeader,
    H4StateReadPayload,
    H4StateSkipBytes
} H4_RX_STATE;

typedef struct _BTH_QUEUED_PACKET {
    UCHAR Type;
    ULONG Length;
    UCHAR Data[BTH_MAX_H4_PAYLOAD];
} BTH_QUEUED_PACKET, *PBTH_QUEUED_PACKET;

typedef struct _BCM2712_BTH_FDO_CONTEXT {
    WDFDEVICE               Device;
    PUCHAR                  UartBase;
    SIZE_T                  UartLength;
    WDFINTERRUPT            Interrupt;
    WDFSPINLOCK             RxDispatchLock;
    WDFQUEUE                EventReadQueue;
    WDFQUEUE                AclReadQueue;
    WDFDEVICE               ChildPdo;
    BOOLEAN                 ChildEnumerated;
    BOOLEAN                 RuntimeIrqActive;

    /* Raw byte ring populated in ISR, consumed in DPC */
    UCHAR                   RawRxRing[BTH_RAW_RX_RING_SIZE];
    volatile ULONG          RawRxHead;
    volatile ULONG          RawRxTail;

    /* Interrupt-driven TX ring (synchronized by WdfInterruptAcquireLock) */
    UCHAR                   RawTxRing[BTH_RAW_TX_RING_SIZE];
    volatile ULONG          RawTxHead;
    volatile ULONG          RawTxTail;
    ULONG                   IerShadow;

    /* H4 state machine (owned by DPC under RxDispatchLock) */
    H4_RX_STATE             H4State;
    UCHAR                   H4PktType;
    ULONG                   H4HeaderNeeded;
    ULONG                   H4TotalNeeded;
    ULONG                   H4BytesCollected;
    ULONG                   H4SkipRemaining;
    UCHAR                   H4WorkBuf[BTH_MAX_H4_PAYLOAD];

    /* Pre-queued packet rings if packets arrive before READ_HCI IRP */
    BTH_QUEUED_PACKET       PendingEvents[BTH_PENDING_PKT_SLOTS];
    ULONG                   EvtRingHead;
    ULONG                   EvtRingTail;
    ULONG                   EvtRingCount;

    BTH_QUEUED_PACKET       PendingAcls[BTH_PENDING_PKT_SLOTS];
    ULONG                   AclRingHead;
    ULONG                   AclRingTail;
    ULONG                   AclRingCount;

    /* Live diagnostics & telemetry */
    BOOLEAN                 FirmwareLoaded;
    ULONG                   OperationalBaud;
    ULONG                   HcdCommandsSent;
    ULONG                   BthxVersion;
    UCHAR                   BdAddr[6];      /* MSB-first D8:3A:DD:... */
    UCHAR                   HciVersion;
    UCHAR                   LmpVersion;
    USHORT                  HciRevision;
    USHORT                  LmpSubversion;
    volatile LONG64         TxHciPackets;
    volatile LONG64         RxHciEvents;
    volatile LONG64         RxHciAclPackets;
    volatile LONG64         TxBytes;
    volatile LONG64         RxBytes;
    volatile LONG64         UartIrqCount;
    volatile LONG64         RxFrameErrors;
} BCM2712_BTH_FDO_CONTEXT, *PBCM2712_BTH_FDO_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(BCM2712_BTH_FDO_CONTEXT, BthGetFdoContext)

typedef struct _BCM2712_BTH_PDO_CONTEXT {
    PBCM2712_BTH_FDO_CONTEXT FdoCtx;
} BCM2712_BTH_PDO_CONTEXT, *PBCM2712_BTH_PDO_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(BCM2712_BTH_PDO_CONTEXT, BthGetPdoContext)

typedef struct _BTH_READ_REQ_CONTEXT {
    PBTHX_HCI_READ_WRITE_CONTEXT OutCtx;
    ULONG                        MaxPayloadLen;
} BTH_READ_REQ_CONTEXT, *PBTH_READ_REQ_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(BTH_READ_REQ_CONTEXT, BthGetReadReqContext)

/* Companion diagnostic control device singleton & DriverStore %13% package directory */
static WDFSPINLOCK g_BthCtlLock = NULL;
static WDFDEVICE   g_BthCtlDevice = NULL;
static WDFQUEUE    g_BthCtlQueue = NULL;
static PBCM2712_BTH_FDO_CONTEXT g_ActiveBthFdo = NULL;
static WCHAR       g_BthDriverPkgDir[260] = { 0 };

DRIVER_INITIALIZE DriverEntry;
EVT_WDF_DRIVER_UNLOAD BthEvtDriverUnload;
EVT_WDF_DRIVER_DEVICE_ADD BthEvtDeviceAdd;
EVT_WDF_DEVICE_PREPARE_HARDWARE BthEvtPrepareHardware;
EVT_WDF_DEVICE_RELEASE_HARDWARE BthEvtReleaseHardware;
EVT_WDF_DEVICE_D0_ENTRY BthEvtD0Entry;
EVT_WDF_DEVICE_D0_EXIT BthEvtD0Exit;
EVT_WDF_DEVICE_SELF_MANAGED_IO_INIT BthEvtSelfManagedIoInit;
EVT_WDF_INTERRUPT_ISR BthEvtInterruptIsr;
EVT_WDF_INTERRUPT_DPC BthEvtInterruptDpc;
EVT_WDF_INTERRUPT_ENABLE BthEvtInterruptEnable;
EVT_WDF_INTERRUPT_DISABLE BthEvtInterruptDisable;
EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL BthPdoEvtIoDeviceControl;
EVT_WDF_IO_QUEUE_IO_INTERNAL_DEVICE_CONTROL BthPdoEvtIoInternalDeviceControl;
EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL BthCtlEvtIoDeviceControl;

/* =========================================================================
 * Low-level 8250 MMIO Helpers
 * ========================================================================= */

static __forceinline ULONG
UartRead32(
    _In_ PBCM2712_BTH_FDO_CONTEXT Ctx,
    _In_ ULONG Offset
    )
{
    return READ_REGISTER_ULONG((volatile ULONG *)(Ctx->UartBase + Offset));
}

static __forceinline VOID
UartWrite32(
    _In_ PBCM2712_BTH_FDO_CONTEXT Ctx,
    _In_ ULONG Offset,
    _In_ ULONG Value
    )
{
    WRITE_REGISTER_ULONG((volatile ULONG *)(Ctx->UartBase + Offset), Value);
}

static VOID
BthSleepMs(
    _In_ ULONG Milliseconds
    )
{
    LARGE_INTEGER interval;
    interval.QuadPart = -10000LL * (LONGLONG)Milliseconds;
    KeDelayExecutionThread(KernelMode, FALSE, &interval);
}

static VOID
BthUartSetBaudAndFlow(
    _In_ PBCM2712_BTH_FDO_CONTEXT Ctx,
    _In_ ULONG BaudRate
    )
{
    ULONG rate16 = BCM7271_UART_CLK_HZ / 16UL;
    ULONG quot   = (rate16 + (BaudRate / 2UL)) / BaudRate;

    if (quot == 0) {
        quot = 1;
    }

    /* Wait up to 10 ms for TX shift register to empty before changing divisor */
    {
        ULONG spins;
        for (spins = 0; spins < 10000; spins++) {
            if ((UartRead32(Ctx, UART_LSR_OFF) & UART_LSR_TEMT) != 0) {
                break;
            }
            KeStallExecutionProcessor(1);
        }
    }

    UartWrite32(Ctx, UART_IER_OFF, 0x00UL);
    UartWrite32(Ctx, UART_LCR_OFF, UART_LCR_DLAB | UART_LCR_WLEN8);
    UartWrite32(Ctx, UART_DLL_OFF, quot & 0xFFUL);
    UartWrite32(Ctx, UART_DLM_OFF, (quot >> 8) & 0xFFUL);
    UartWrite32(Ctx, UART_LCR_OFF, UART_LCR_WLEN8);

    /* Enable 64-byte FIFOs and clear stale bytes */
    UartWrite32(Ctx,
                UART_FCR_OFF,
                UART_FCR_ENABLE_FIFO | UART_FCR_CLEAR_RCVR | UART_FCR_CLEAR_XMIT | UART_FCR_TRIG_16);

    /* Assert DTR + RTS + OUT2 + Hardware Auto RTS/CTS Flow Control (AFE) */
    UartWrite32(Ctx,
                UART_MCR_OFF,
                UART_MCR_DTR | UART_MCR_RTS | UART_MCR_OUT2 | UART_MCR_AFE);

    /* Drain any residual bytes sitting in RBR */
    {
        ULONG drain;
        for (drain = 0; drain < 256; drain++) {
            if ((UartRead32(Ctx, UART_LSR_OFF) & UART_LSR_DR) == 0) {
                break;
            }
            (VOID)UartRead32(Ctx, UART_RBR_OFF);
        }
    }
}

static NTSTATUS
BthUartWriteBytesPolled(
    _In_ PBCM2712_BTH_FDO_CONTEXT Ctx,
    _In_reads_bytes_(Length) const UCHAR *Buffer,
    _In_ ULONG Length
    )
{
    ULONG i = 0;

    while (i < Length) {
        ULONG waitUs = 0;
        while ((UartRead32(Ctx, UART_LSR_OFF) & UART_LSR_THRE) == 0) {
            KeStallExecutionProcessor(1);
            if (++waitUs > 50000UL) { /* 50 ms CTS stall guard */
                return STATUS_IO_TIMEOUT;
            }
        }

        /* THR is empty: burst up to 32 bytes into the BCM7271 TX FIFO */
        {
            ULONG burst = Length - i;
            ULONG k;
            if (burst > 32UL) {
                burst = 32UL;
            }
            for (k = 0; k < burst && (i + k) < Length; k++) {
                UartWrite32(Ctx, UART_THR_OFF, (ULONG)Buffer[i + k]);
            }
            i += burst;
        }
    }

    return STATUS_SUCCESS;
}

static NTSTATUS
BthUartReadBytesPolled(
    _In_ PBCM2712_BTH_FDO_CONTEXT Ctx,
    _Out_writes_bytes_(Length) PUCHAR Buffer,
    _In_ ULONG Length,
    _In_ ULONG TimeoutMs
    )
{
    LARGE_INTEGER start, now, freq;
    ULONGLONG timeoutTicks;
    ULONG got = 0;

    start = KeQueryPerformanceCounter(&freq);
    timeoutTicks = ((ULONGLONG)freq.QuadPart * (ULONGLONG)TimeoutMs) / 1000ULL;
    if (Length > 0) {
        Buffer[0] = 0;
    }

    while (got < Length) {
        ULONG lsr = UartRead32(Ctx, UART_LSR_OFF);
        if ((lsr & UART_LSR_DR) != 0) {
            Buffer[got++] = (UCHAR)(UartRead32(Ctx, UART_RBR_OFF) & 0xFFUL);
            continue;
        }

        now = KeQueryPerformanceCounter(NULL);
        if ((ULONGLONG)(now.QuadPart - start.QuadPart) >= timeoutTicks) {
            return STATUS_IO_TIMEOUT;
        }
        KeStallExecutionProcessor(2);
    }

    return STATUS_SUCCESS;
}

/*
 * Synchronous H4 HCI command helper used exclusively during D0Entry bring-up
 * (before EvtInterruptEnable activates runtime UART interrupts).
 */
static NTSTATUS
BthSendHciCmdSyncPolled(
    _In_ PBCM2712_BTH_FDO_CONTEXT Ctx,
    _In_ USHORT Opcode,
    _In_reads_bytes_opt_(ParamLen) const UCHAR *Params,
    _In_ UCHAR ParamLen,
    _Out_writes_bytes_opt_(MaxReturnParams) PUCHAR ReturnParams,
    _In_ ULONG MaxReturnParams,
    _Out_opt_ PULONG ActualReturnLen,
    _In_ ULONG TimeoutMs
    )
{
    UCHAR cmdHdr[4];
    UCHAR evtBuf[260];
    NTSTATUS status;
    ULONG attempts;

    if (ActualReturnLen != NULL) {
        *ActualReturnLen = 0;
    }
    if (ReturnParams != NULL && MaxReturnParams > 0) {
        ReturnParams[0] = 0;
    }

    cmdHdr[0] = HCI_PKT_CMD;
    cmdHdr[1] = (UCHAR)(Opcode & 0xFFU);
    cmdHdr[2] = (UCHAR)((Opcode >> 8) & 0xFFU);
    cmdHdr[3] = ParamLen;

    status = BthUartWriteBytesPolled(Ctx, cmdHdr, sizeof(cmdHdr));
    if (!NT_SUCCESS(status)) {
        return status;
    }
    if (ParamLen > 0 && Params != NULL) {
        status = BthUartWriteBytesPolled(Ctx, Params, ParamLen);
        if (!NT_SUCCESS(status)) {
            return status;
        }
    }

    /* Read H4 events until matching Command Complete (0x0E) arrives */
    for (attempts = 0; attempts < 16; attempts++) {
        UCHAR pktType = 0;
        UCHAR evtHdr[2];
        UCHAR plen;

        status = BthUartReadBytesPolled(Ctx, &pktType, 1, TimeoutMs);
        if (!NT_SUCCESS(status)) {
            return status;
        }

        if (pktType == HCI_PKT_BCM_NULL) {
            continue;
        }
        if (pktType != HCI_PKT_EVT) {
            return STATUS_DATA_ERROR;
        }

        status = BthUartReadBytesPolled(Ctx, evtHdr, 2, TimeoutMs);
        if (!NT_SUCCESS(status)) {
            return status;
        }
        plen = evtHdr[1];
        if (plen > 0) {
            status = BthUartReadBytesPolled(Ctx, evtBuf, plen, TimeoutMs);
            if (!NT_SUCCESS(status)) {
                return status;
            }
        }

        /* Command Complete event: [num_cmd_pkts][opcode_lo][opcode_hi][status][ret...] */
        if (evtHdr[0] == 0x0EU && plen >= 4U) {
            USHORT rxOp = (USHORT)evtBuf[1] | ((USHORT)evtBuf[2] << 8);
            if (rxOp == Opcode) {
                UCHAR hciStatus = evtBuf[3];
                ULONG retBytes  = (ULONG)(plen - 4U);

                if (hciStatus != 0x00U) {
                    return STATUS_UNSUCCESSFUL;
                }
                if (ReturnParams != NULL && MaxReturnParams > 0 && retBytes > 0) {
                    ULONG toCopy = (retBytes < MaxReturnParams) ? retBytes : MaxReturnParams;
                    RtlCopyMemory(ReturnParams, &evtBuf[4], toCopy);
                }
                if (ActualReturnLen != NULL) {
                    *ActualReturnLen = retBytes;
                }
                return STATUS_SUCCESS;
            }
        }
    }

    return STATUS_IO_TIMEOUT;
}

/* =========================================================================
 * Cross-Driver Helpers: Pulse BT_ON (GIO0 Pin 29) & Query Factory OTP MAC
 * ========================================================================= */

static NTSTATUS
BthPulseBtOnPin(
    _In_ WDFDEVICE Device
    )
{
    UNICODE_STRING targetName;
    WDFIOTARGET ioTarget = NULL;
    WDF_IO_TARGET_OPEN_PARAMS openParams;
    BCM2712_GPIO_PIN_REQ req;
    WDF_MEMORY_DESCRIPTOR inDesc;
    NTSTATUS status;

    RtlInitUnicodeString(&targetName, BCM2712_GPIO_SYMLINK_KERNEL);
    status = WdfIoTargetCreate(Device, WDF_NO_OBJECT_ATTRIBUTES, &ioTarget);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(&openParams, &targetName, GENERIC_READ | GENERIC_WRITE);
    status = WdfIoTargetOpen(ioTarget, &openParams);
    if (!NT_SUCCESS(status)) {
        WdfObjectDelete(ioTarget);
        return status;
    }

    /* Drive BT_ON (GIO0 pin 29) LOW for 50 ms to hard-reset CYW43455 BT core */
    req.Pin      = BCM2712_GIO0_PIN_BT_ON;
    req.IsOutput = 1;
    req.Level    = 0;
    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&inDesc, &req, sizeof(req));
    (VOID)WdfIoTargetSendIoctlSynchronously(ioTarget, NULL, IOCTL_BCM2712_GPIO_SET_PIN, &inDesc, NULL, NULL, NULL);
    BthSleepMs(50);

    /* Drive BT_ON HIGH and wait 120 ms CYW43455 power-on POR settle window */
    req.Level = 1;
    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&inDesc, &req, sizeof(req));
    status = WdfIoTargetSendIoctlSynchronously(ioTarget, NULL, IOCTL_BCM2712_GPIO_SET_PIN, &inDesc, NULL, NULL, NULL);
    BthSleepMs(120);

    WdfIoTargetClose(ioTarget);
    WdfObjectDelete(ioTarget);
    return status;
}

static VOID
BthInitDriverPackageDir(
    _In_ PUNICODE_STRING RegistryPath
    )
{
    OBJECT_ATTRIBUTES oa;
    HANDLE hKey = NULL;
    UNICODE_STRING valName;
    UCHAR infoBuf[sizeof(KEY_VALUE_PARTIAL_INFORMATION) + 520];
    PKEY_VALUE_PARTIAL_INFORMATION kvpi = (PKEY_VALUE_PARTIAL_INFORMATION)infoBuf;
    ULONG resLen = 0;

    RtlZeroMemory(g_BthDriverPkgDir, sizeof(g_BthDriverPkgDir));
    if (RegistryPath == NULL) {
        return;
    }

    InitializeObjectAttributes(&oa, RegistryPath, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    if (!NT_SUCCESS(ZwOpenKey(&hKey, KEY_READ, &oa))) {
        return;
    }

    RtlInitUnicodeString(&valName, L"ImagePath");
    if (NT_SUCCESS(ZwQueryValueKey(hKey, &valName, KeyValuePartialInformation, kvpi, sizeof(infoBuf), &resLen)) &&
        (kvpi->Type == REG_SZ || kvpi->Type == REG_EXPAND_SZ) &&
        kvpi->DataLength >= sizeof(WCHAR)) {
        const WCHAR *src = (const WCHAR *)kvpi->Data;
        ULONG chars = kvpi->DataLength / sizeof(WCHAR);
        LONG lastSlash = -1;
        ULONG i;

        while (chars > 0 && src[chars - 1] == L'\0') {
            chars--;
        }
        for (i = 0; i < chars; i++) {
            if (src[i] == L'\\') {
                lastSlash = (LONG)i;
            }
        }

        if (lastSlash >= 0) {
            ULONG dirChars = (ULONG)lastSlash + 1UL;
            ULONG outPos = 0;
            if (src[0] != L'\\') {
                static const WCHAR sysRoot[] = L"\\SystemRoot\\";
                RtlCopyMemory(g_BthDriverPkgDir, sysRoot, 12 * sizeof(WCHAR));
                outPos = 12UL;
            }
            if (((SIZE_T)outPos + (SIZE_T)dirChars) < RTL_NUMBER_OF(g_BthDriverPkgDir)) {
                RtlCopyMemory(&g_BthDriverPkgDir[outPos], src, (SIZE_T)dirChars * sizeof(WCHAR));
                g_BthDriverPkgDir[outPos + dirChars] = L'\0';
            } else {
                g_BthDriverPkgDir[0] = L'\0';
            }
        }
    }

    ZwClose(hKey);
}

static VOID
BthComputeFactoryBdAddr(
    _In_ WDFDEVICE Device,
    _Out_writes_bytes_(6) PUCHAR BdAddrMsbFirst
    )
{
    UNICODE_STRING varName;
    RASPUTWIN_BOARD_MACS_VAR boardMacs;
    ULONG varLen;
    UNICODE_STRING mboxName;
    WDFIOTARGET ioTarget = NULL;
    WDF_IO_TARGET_OPEN_PARAMS openParams;
    DECLSPEC_ALIGN(16) ULONG propBuf[8];
    WDF_MEMORY_DESCRIPTOR memDesc;
    NTSTATUS status;

    /* Default fallback locally-administered RPi5 Bluetooth BD_ADDR */
    BdAddrMsbFirst[0] = 0xDA;
    BdAddrMsbFirst[1] = 0x3A;
    BdAddrMsbFirst[2] = 0xDD;
    BdAddrMsbFirst[3] = 0x98;
    BdAddrMsbFirst[4] = 0x0B;
    BdAddrMsbFirst[5] = 0xD6;

    /* 1. Primary zero-race source: UEFI Runtime Variable populated from VideoCore VII OTP at boot */
    RtlInitUnicodeString(&varName, RASPUTWIN_BOARD_MACS_VAR_NAME);
    RtlZeroMemory(&boardMacs, sizeof(boardMacs));
    varLen = sizeof(boardMacs);
    status = ExGetFirmwareEnvironmentVariable(
        &varName,
        (LPGUID)&GUID_RPI_PLATFORM_FORMSET,
        &boardMacs,
        &varLen,
        NULL
    );
    if (NT_SUCCESS(status) &&
        varLen >= sizeof(boardMacs) &&
        boardMacs.Magic == RASPUTWIN_BOARD_MACS_MAGIC &&
        (boardMacs.BtMac[0] | boardMacs.BtMac[1] | boardMacs.BtMac[2] |
         boardMacs.BtMac[3] | boardMacs.BtMac[4] | boardMacs.BtMac[5]) != 0U) {
        RtlCopyMemory(BdAddrMsbFirst, boardMacs.BtMac, 6);
        return;
    }

    RtlInitUnicodeString(&mboxName, BCM2712_MBOX_SYMLINK_KERNEL);
    status = WdfIoTargetCreate(Device, WDF_NO_OBJECT_ATTRIBUTES, &ioTarget);
    if (!NT_SUCCESS(status)) {
        return;
    }

    WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(&openParams, &mboxName, GENERIC_READ | GENERIC_WRITE);
    status = WdfIoTargetOpen(ioTarget, &openParams);
    if (NT_SUCCESS(status)) {
        RtlZeroMemory(propBuf, sizeof(propBuf));
        propBuf[0] = sizeof(propBuf);
        propBuf[1] = RPI_FIRMWARE_STATUS_REQUEST;
        propBuf[2] = RPI_FIRMWARE_TAG_GET_BOARD_MAC;
        propBuf[3] = 8;
        propBuf[4] = 0;
        propBuf[5] = 0;
        propBuf[6] = 0;
        propBuf[7] = 0;

        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&memDesc, propBuf, sizeof(propBuf));
        status = WdfIoTargetSendIoctlSynchronously(ioTarget,
                                                    NULL,
                                                    IOCTL_BCM2712_MBOX_PROPERTY,
                                                    &memDesc,
                                                    &memDesc,
                                                    NULL,
                                                    NULL);
        if (NT_SUCCESS(status) && propBuf[1] == RPI_FIRMWARE_STATUS_SUCCESS) {
            const UCHAR *mac = (const UCHAR *)&propBuf[5];
            ULONGLONG val = ((ULONGLONG)mac[0] << 40) |
                            ((ULONGLONG)mac[1] << 32) |
                            ((ULONGLONG)mac[2] << 24) |
                            ((ULONGLONG)mac[3] << 16) |
                            ((ULONGLONG)mac[4] << 8)  |
                            ((ULONGLONG)mac[5]);
            /* Raspberry Pi convention: Bluetooth BD_ADDR = Board MAC ^ 0xAA or + 1 (+2 for Wi-Fi/BT) */
            val = (val + 1ULL) & 0x0000FFFFFFFFFFFFULL;
            BdAddrMsbFirst[0] = (UCHAR)((val >> 40) & 0xFFULL);
            BdAddrMsbFirst[1] = (UCHAR)((val >> 32) & 0xFFULL);
            BdAddrMsbFirst[2] = (UCHAR)((val >> 24) & 0xFFULL);
            BdAddrMsbFirst[3] = (UCHAR)((val >> 16) & 0xFFULL);
            BdAddrMsbFirst[4] = (UCHAR)((val >> 8)  & 0xFFULL);
            BdAddrMsbFirst[5] = (UCHAR)(val & 0xFFULL);
        }
        WdfIoTargetClose(ioTarget);
    }

    WdfObjectDelete(ioTarget);
}

static NTSTATUS
BthLoadHcdFile(
    _Outptr_result_bytebuffer_(*OutSize) PUCHAR *OutBuffer,
    _Out_ PULONG OutSize
    )
{
    WCHAR pkgHcdPath[320];
    UNICODE_STRING filePath;
    OBJECT_ATTRIBUTES objAttr;
    IO_STATUS_BLOCK ioStatus;
    HANDLE fileHandle = NULL;
    FILE_STANDARD_INFORMATION stdInfo;
    PUCHAR buf = NULL;
    ULONG size;
    NTSTATUS status = STATUS_OBJECT_NAME_NOT_FOUND;

    *OutBuffer = NULL;
    *OutSize   = 0;

    if (g_BthDriverPkgDir[0] != L'\0') {
        SIZE_T dirLen  = wcslen(g_BthDriverPkgDir);
        SIZE_T leafLen = wcslen(BCM43455_HCD_LEAF);
        if (dirLen + leafLen < RTL_NUMBER_OF(pkgHcdPath)) {
            RtlCopyMemory(pkgHcdPath, g_BthDriverPkgDir, dirLen * sizeof(WCHAR));
            RtlCopyMemory(&pkgHcdPath[dirLen], BCM43455_HCD_LEAF, (leafLen + 1) * sizeof(WCHAR));
            RtlInitUnicodeString(&filePath, pkgHcdPath);
            InitializeObjectAttributes(&objAttr,
                                       &filePath,
                                       OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE,
                                       NULL,
                                       NULL);
            status = ZwCreateFile(&fileHandle,
                                  GENERIC_READ | SYNCHRONIZE,
                                  &objAttr,
                                  &ioStatus,
                                  NULL,
                                  FILE_ATTRIBUTE_NORMAL,
                                  FILE_SHARE_READ,
                                  FILE_OPEN,
                                  FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE,
                                  NULL,
                                  0);
        }
    }

    if (!NT_SUCCESS(status)) {
        RtlInitUnicodeString(&filePath, BCM43455_HCD_PATH);
        InitializeObjectAttributes(&objAttr,
                                   &filePath,
                                   OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE,
                                   NULL,
                                   NULL);

        status = ZwCreateFile(&fileHandle,
                              GENERIC_READ | SYNCHRONIZE,
                              &objAttr,
                              &ioStatus,
                              NULL,
                              FILE_ATTRIBUTE_NORMAL,
                              FILE_SHARE_READ,
                              FILE_OPEN,
                              FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE,
                              NULL,
                              0);
    }
    if (!NT_SUCCESS(status)) {
        return status;
    }

    status = ZwQueryInformationFile(fileHandle,
                                    &ioStatus,
                                    &stdInfo,
                                    sizeof(stdInfo),
                                    FileStandardInformation);
    if (!NT_SUCCESS(status)) {
        ZwClose(fileHandle);
        return status;
    }

    if (stdInfo.EndOfFile.QuadPart <= 0 || stdInfo.EndOfFile.QuadPart > (2 * 1024 * 1024)) {
        ZwClose(fileHandle);
        return STATUS_INVALID_IMAGE_FORMAT;
    }

    size = (ULONG)stdInfo.EndOfFile.QuadPart;
    buf = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, size, 'htBR');
    if (buf == NULL) {
        ZwClose(fileHandle);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    status = ZwReadFile(fileHandle,
                        NULL,
                        NULL,
                        NULL,
                        &ioStatus,
                        buf,
                        size,
                        NULL,
                        NULL);
    ZwClose(fileHandle);

    if (!NT_SUCCESS(status) || ioStatus.Information != size) {
        ExFreePoolWithTag(buf, 'htBR');
        return NT_SUCCESS(status) ? STATUS_END_OF_FILE : status;
    }

    *OutBuffer = buf;
    *OutSize   = size;
    return STATUS_SUCCESS;
}

static NTSTATUS
BthSwitchControllerBaudPolled(
    _In_ PBCM2712_BTH_FDO_CONTEXT Ctx,
    _In_ ULONG TargetBaud
    )
{
    UCHAR baudPayload[6];
    NTSTATUS status;

    baudPayload[0] = 0x00;
    baudPayload[1] = 0x00;
    baudPayload[2] = (UCHAR)(TargetBaud & 0xFFUL);
    baudPayload[3] = (UCHAR)((TargetBaud >> 8) & 0xFFUL);
    baudPayload[4] = (UCHAR)((TargetBaud >> 16) & 0xFFUL);
    baudPayload[5] = (UCHAR)((TargetBaud >> 24) & 0xFFUL);

    status = BthSendHciCmdSyncPolled(Ctx, 0xFC18, baudPayload, sizeof(baudPayload), NULL, 0, NULL, 500);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    BthSleepMs(10);
    BthUartSetBaudAndFlow(Ctx, TargetBaud);
    BthSleepMs(10);
    return STATUS_SUCCESS;
}

static NTSTATUS
BthBringUpControllerFirmware(
    _In_ PBCM2712_BTH_FDO_CONTEXT Ctx
    )
{
    PUCHAR hcdData = NULL;
    ULONG hcdSize  = 0;
    ULONG offset   = 0;
    ULONG cmdsSent = 0;
    UCHAR verRet[8];
    ULONG verLen   = 0;
    UCHAR bdAddrLe[6];
    NTSTATUS status;

    /* 1. Load BCM4345C0.hcd PatchRAM image */
    status = BthLoadHcdFile(&hcdData, &hcdSize);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    /*
     * 2. Init BCM7271 UART at 115,200 boot ROM baud and probe HCI_Reset first so
     * we avoid pulsing BT_ON (GIO 29) LOW across clean UEFI boots (which can disturb
     * shared CYW43455 SDIO initialization). Only pulse BT_ON on live reload or hang.
     */
    BthUartSetBaudAndFlow(Ctx, BCM7271_INIT_BAUD);
    status = BthSendHciCmdSyncPolled(Ctx, 0x0C03, NULL, 0, NULL, 0, NULL, 300);
    if (!NT_SUCCESS(status)) {
        (VOID)BthPulseBtOnPin(Ctx->Device);
        BthUartSetBaudAndFlow(Ctx, BCM7271_INIT_BAUD);
        status = BthSendHciCmdSyncPolled(Ctx, 0x0C03, NULL, 0, NULL, 0, NULL, 500);
    }

    if (!NT_SUCCESS(status)) {
        /* Fallback in case GIO0 wasn't bound yet and chip was already at 3M baud */
        BthUartSetBaudAndFlow(Ctx, BCM7271_OPER_BAUD);
        status = BthSendHciCmdSyncPolled(Ctx, 0x0C03, NULL, 0, NULL, 0, NULL, 500);
        if (!NT_SUCCESS(status)) {
            ExFreePoolWithTag(hcdData, 'htBR');
            return status;
        }
    } else {
        BthSleepMs(50);
        /* Switch ROM bootloader up to 3,000,000 baud so 62 KB HCD loads in ~220 ms */
        status = BthSwitchControllerBaudPolled(Ctx, BCM7271_OPER_BAUD);
        if (!NT_SUCCESS(status)) {
            /* If early baud switch rejected, stay at 115,200 for HCD download */
            BthUartSetBaudAndFlow(Ctx, BCM7271_INIT_BAUD);
        }
    }

    /* 4. Start CYW43455 PatchRAM download (vendor HCI 0xFC2E Download_Minidriver + 50 ms settle) */
    status = BthSendHciCmdSyncPolled(Ctx, 0xFC2E, NULL, 0, NULL, 0, NULL, 1000);
    if (!NT_SUCCESS(status)) {
        ExFreePoolWithTag(hcdData, 'htBR');
        return status;
    }
    BthSleepMs(50);

    /* 5. Stream all [opcode_lo][opcode_hi][plen][params...] records from BCM4345C0.hcd */
    while ((offset + 3UL) <= hcdSize) {
        USHORT opcode = (USHORT)hcdData[offset] | ((USHORT)hcdData[offset + 1] << 8);
        UCHAR  plen   = hcdData[offset + 2];

        offset += 3UL;
        if ((offset + (ULONG)plen) > hcdSize) {
            ExFreePoolWithTag(hcdData, 'htBR');
            return STATUS_INVALID_IMAGE_FORMAT;
        }

        status = BthSendHciCmdSyncPolled(Ctx, opcode, &hcdData[offset], plen, NULL, 0, NULL, 1000);
        if (!NT_SUCCESS(status)) {
            ExFreePoolWithTag(hcdData, 'htBR');
            return status;
        }

        offset += (ULONG)plen;
        cmdsSent++;
    }

    ExFreePoolWithTag(hcdData, 'htBR');
    hcdData = NULL;

    /* 6. Wait 250 ms for CYW43455 RAM firmware boot after vendor HCI Launch_RAM (0xFC4E) */
    BthSleepMs(250);

    /* 7. Launch_RAM resets CYW43455 UART back to 115,200 baud: re-sync & switch to 3,000,000 baud */
    BthUartSetBaudAndFlow(Ctx, BCM7271_INIT_BAUD);
    status = BthSendHciCmdSyncPolled(Ctx, 0x0C03, NULL, 0, NULL, 0, NULL, 1000);
    if (!NT_SUCCESS(status)) {
        return status;
    }
    BthSleepMs(100);

    status = BthSwitchControllerBaudPolled(Ctx, BCM7271_OPER_BAUD);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    /* 8. Program Raspberry Pi 5 factory OTP BD_ADDR (LSB-first on HCI wire) via 0xFC01 */
    BthComputeFactoryBdAddr(Ctx->Device, Ctx->BdAddr);
    bdAddrLe[0] = Ctx->BdAddr[5];
    bdAddrLe[1] = Ctx->BdAddr[4];
    bdAddrLe[2] = Ctx->BdAddr[3];
    bdAddrLe[3] = Ctx->BdAddr[2];
    bdAddrLe[4] = Ctx->BdAddr[1];
    bdAddrLe[5] = Ctx->BdAddr[0];

    status = BthSendHciCmdSyncPolled(Ctx, 0xFC01, bdAddrLe, sizeof(bdAddrLe), NULL, 0, NULL, 500);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    /* 9. Query HCI_Read_Local_Version_Information (0x1001) to confirm patched firmware */
    RtlZeroMemory(verRet, sizeof(verRet));
    status = BthSendHciCmdSyncPolled(Ctx, 0x1001, NULL, 0, verRet, sizeof(verRet), &verLen, 500);
    if (NT_SUCCESS(status) && verLen >= 8UL) {
        Ctx->HciVersion    = verRet[0];
        Ctx->HciRevision   = (USHORT)verRet[1] | ((USHORT)verRet[2] << 8);
        Ctx->LmpVersion    = verRet[3];
        Ctx->LmpSubversion = (USHORT)verRet[6] | ((USHORT)verRet[7] << 8);
    }

    Ctx->HcdCommandsSent = cmdsSent;
    Ctx->OperationalBaud = BCM7271_OPER_BAUD;
    Ctx->FirmwareLoaded  = TRUE;
    return STATUS_SUCCESS;
}

/* =========================================================================
 * Runtime Interrupt-Driven H4 Packet Assembler & BTHX Queue Dispatcher
 * ========================================================================= */

typedef struct _BTH_COMPLETED_READ {
    WDFREQUEST Request;
    NTSTATUS   Status;
    ULONG_PTR  Info;
} BTH_COMPLETED_READ, *PBTH_COMPLETED_READ;

#define BTH_MAX_BATCH_COMPLETE  32UL

static VOID
BthDeliverOrQueueH4PacketLocked(
    _In_ PBCM2712_BTH_FDO_CONTEXT Ctx,
    _In_ UCHAR PktType,
    _In_reads_bytes_(PktLen) const UCHAR *PktData,
    _In_ ULONG PktLen,
    _Inout_updates_(BTH_MAX_BATCH_COMPLETE) PBTH_COMPLETED_READ Batch,
    _Inout_ PULONG BatchCount
    )
{
    WDFQUEUE targetQueue = (PktType == HCI_PKT_EVT) ? Ctx->EventReadQueue : Ctx->AclReadQueue;
    WDFREQUEST req = NULL;
    NTSTATUS status;

    if (PktType == HCI_PKT_EVT) {
        InterlockedIncrement64(&Ctx->RxHciEvents);
    } else if (PktType == HCI_PKT_ACL) {
        InterlockedIncrement64(&Ctx->RxHciAclPackets);
    } else {
        return;
    }

    if (targetQueue != NULL && *BatchCount < BTH_MAX_BATCH_COMPLETE) {
        status = WdfIoQueueRetrieveNextRequest(targetQueue, &req);
        if (NT_SUCCESS(status) && req != NULL) {
            PBTH_READ_REQ_CONTEXT reqCtx = BthGetReadReqContext(req);
            PBTH_COMPLETED_READ item = &Batch[(*BatchCount)++];
            item->Request = req;
            if (reqCtx->OutCtx != NULL && PktLen <= reqCtx->MaxPayloadLen) {
                reqCtx->OutCtx->DataLen = PktLen;
                reqCtx->OutCtx->Type    = PktType;
                if (PktLen > 0) {
                    RtlCopyMemory(reqCtx->OutCtx->Data, PktData, PktLen);
                }
                item->Status = STATUS_SUCCESS;
                item->Info   = (ULONG_PTR)FIELD_OFFSET(BTHX_HCI_READ_WRITE_CONTEXT, Data) + (ULONG_PTR)PktLen;
            } else {
                item->Status = STATUS_BUFFER_OVERFLOW;
                item->Info   = 0;
            }
            return;
        }
    }

    /* No waiting READ_HCI IRP yet: buffer packet in our 32-slot pending ring */
    if (PktType == HCI_PKT_EVT) {
        if (Ctx->EvtRingCount < BTH_PENDING_PKT_SLOTS && PktLen <= BTH_MAX_H4_PAYLOAD) {
            PBTH_QUEUED_PACKET slot = &Ctx->PendingEvents[Ctx->EvtRingHead];
            slot->Type   = PktType;
            slot->Length = PktLen;
            if (PktLen > 0) {
                RtlCopyMemory(slot->Data, PktData, PktLen);
            }
            Ctx->EvtRingHead = (Ctx->EvtRingHead + 1UL) % BTH_PENDING_PKT_SLOTS;
            Ctx->EvtRingCount++;
        }
    } else {
        if (Ctx->AclRingCount < BTH_PENDING_PKT_SLOTS && PktLen <= BTH_MAX_H4_PAYLOAD) {
            PBTH_QUEUED_PACKET slot = &Ctx->PendingAcls[Ctx->AclRingHead];
            slot->Type   = PktType;
            slot->Length = PktLen;
            if (PktLen > 0) {
                RtlCopyMemory(slot->Data, PktData, PktLen);
            }
            Ctx->AclRingHead = (Ctx->AclRingHead + 1UL) % BTH_PENDING_PKT_SLOTS;
            Ctx->AclRingCount++;
        }
    }
}

static VOID
BthProcessRxByteLocked(
    _In_ PBCM2712_BTH_FDO_CONTEXT Ctx,
    _In_ UCHAR Byte,
    _Inout_updates_(BTH_MAX_BATCH_COMPLETE) PBTH_COMPLETED_READ Batch,
    _Inout_ PULONG BatchCount
    )
{
    switch (Ctx->H4State) {
    case H4StateWaitType:
        if (Byte == HCI_PKT_EVT) {
            Ctx->H4PktType        = HCI_PKT_EVT;
            Ctx->H4HeaderNeeded   = 2UL;
            Ctx->H4TotalNeeded    = 2UL;
            Ctx->H4BytesCollected = 0UL;
            Ctx->H4State          = H4StateReadHeader;
        } else if (Byte == HCI_PKT_ACL) {
            Ctx->H4PktType        = HCI_PKT_ACL;
            Ctx->H4HeaderNeeded   = 4UL;
            Ctx->H4TotalNeeded    = 4UL;
            Ctx->H4BytesCollected = 0UL;
            Ctx->H4State          = H4StateReadHeader;
        } else if (Byte == HCI_PKT_SCO) {
            Ctx->H4PktType        = HCI_PKT_SCO;
            Ctx->H4HeaderNeeded   = 3UL;
            Ctx->H4TotalNeeded    = 3UL;
            Ctx->H4BytesCollected = 0UL;
            Ctx->H4State          = H4StateReadHeader;
        } else if (Byte == HCI_PKT_BCM_DIAG) {
            Ctx->H4SkipRemaining  = 63UL;
            Ctx->H4State          = H4StateSkipBytes;
        } else if (Byte == HCI_PKT_BCM_NULL) {
            /* Ignore 0x00 Broadcom null byte */
        } else {
            InterlockedIncrement64(&Ctx->RxFrameErrors);
        }
        break;

    case H4StateReadHeader:
        Ctx->H4WorkBuf[Ctx->H4BytesCollected++] = Byte;
        if (Ctx->H4BytesCollected == Ctx->H4HeaderNeeded) {
            ULONG payloadAfterHdr = 0;
            if (Ctx->H4PktType == HCI_PKT_EVT) {
                payloadAfterHdr = (ULONG)Ctx->H4WorkBuf[1];
            } else if (Ctx->H4PktType == HCI_PKT_ACL) {
                payloadAfterHdr = (ULONG)Ctx->H4WorkBuf[2] | ((ULONG)Ctx->H4WorkBuf[3] << 8);
            } else if (Ctx->H4PktType == HCI_PKT_SCO) {
                payloadAfterHdr = (ULONG)Ctx->H4WorkBuf[2];
            }

            if ((Ctx->H4HeaderNeeded + payloadAfterHdr) > BTH_MAX_H4_PAYLOAD) {
                InterlockedIncrement64(&Ctx->RxFrameErrors);
                Ctx->H4State = H4StateWaitType;
            } else if (payloadAfterHdr == 0) {
                BthDeliverOrQueueH4PacketLocked(Ctx, Ctx->H4PktType, Ctx->H4WorkBuf, Ctx->H4HeaderNeeded, Batch, BatchCount);
                Ctx->H4State = H4StateWaitType;
            } else {
                Ctx->H4TotalNeeded = Ctx->H4HeaderNeeded + payloadAfterHdr;
                Ctx->H4State       = H4StateReadPayload;
            }
        }
        break;

    case H4StateReadPayload:
        Ctx->H4WorkBuf[Ctx->H4BytesCollected++] = Byte;
        if (Ctx->H4BytesCollected >= Ctx->H4TotalNeeded) {
            BthDeliverOrQueueH4PacketLocked(Ctx, Ctx->H4PktType, Ctx->H4WorkBuf, Ctx->H4TotalNeeded, Batch, BatchCount);
            Ctx->H4State = H4StateWaitType;
        }
        break;

    case H4StateSkipBytes:
        if (Ctx->H4SkipRemaining > 0) {
            Ctx->H4SkipRemaining--;
        }
        if (Ctx->H4SkipRemaining == 0) {
            Ctx->H4State = H4StateWaitType;
        }
        break;
    }
}

static VOID
BthUartDrainTxFifoAtDirql(
    _In_ PBCM2712_BTH_FDO_CONTEXT Ctx
    )
{
    if (Ctx->RawTxTail != Ctx->RawTxHead &&
        (UartRead32(Ctx, UART_LSR_OFF) & UART_LSR_THRE) != 0) {
        ULONG burst = 0;
        while (burst < 16UL && Ctx->RawTxTail != Ctx->RawTxHead) {
            UartWrite32(Ctx, UART_THR_OFF, (ULONG)Ctx->RawTxRing[Ctx->RawTxTail]);
            Ctx->RawTxTail = (Ctx->RawTxTail + 1UL) & (BTH_RAW_TX_RING_SIZE - 1UL);
            burst++;
        }
    }

    if (Ctx->RawTxTail != Ctx->RawTxHead) {
        if ((Ctx->IerShadow & UART_IER_THRI) == 0) {
            Ctx->IerShadow |= UART_IER_THRI;
            UartWrite32(Ctx, UART_IER_OFF, Ctx->IerShadow);
        }
    } else {
        if ((Ctx->IerShadow & UART_IER_THRI) != 0) {
            Ctx->IerShadow &= ~UART_IER_THRI;
            UartWrite32(Ctx, UART_IER_OFF, Ctx->IerShadow);
        }
    }
}

BOOLEAN
BthEvtInterruptIsr(
    _In_ WDFINTERRUPT Interrupt,
    _In_ ULONG MessageID
    )
{
    WDFDEVICE device = WdfInterruptGetDevice(Interrupt);
    PBCM2712_BTH_FDO_CONTEXT ctx = BthGetFdoContext(device);
    ULONG iir;
    BOOLEAN handled = FALSE;
    BOOLEAN needDpc = FALSE;
    ULONG budget;

    UNREFERENCED_PARAMETER(MessageID);

    if (ctx->UartBase == NULL || !ctx->RuntimeIrqActive) {
        return FALSE;
    }

    for (budget = 0; budget < 64; budget++) {
        ULONG lsr;
        BOOLEAN txReady;

        iir = UartRead32(ctx, UART_IIR_OFF);
        lsr = UartRead32(ctx, UART_LSR_OFF);
        txReady = ((ctx->IerShadow & UART_IER_THRI) != 0) && ((lsr & UART_LSR_THRE) != 0);

        if ((iir & UART_IIR_NO_INT) != 0 && (lsr & UART_LSR_DR) == 0 && !txReady) {
            break;
        }

        handled = TRUE;

        /*
         * BCM2712 / BCM7271 16550 UART silicon erratum:
         * Spurious RX_TIMEOUT when LSR_DR == 0 requires dummy RBR read to deassert IRQ.
         */
        if (((iir & UART_IIR_ID_MASK) == UART_IIR_RX_TIMEOUT) && ((lsr & UART_LSR_DR) == 0)) {
            (VOID)UartRead32(ctx, UART_RBR_OFF);
        }

        while ((lsr & UART_LSR_DR) != 0) {
            UCHAR ch = (UCHAR)(UartRead32(ctx, UART_RBR_OFF) & 0xFFUL);
            ULONG head = ctx->RawRxHead;
            ULONG next = (head + 1UL) & (BTH_RAW_RX_RING_SIZE - 1UL);

            if ((lsr & (UART_LSR_OE | UART_LSR_FE | UART_LSR_PE | UART_LSR_BI)) != 0) {
                InterlockedIncrement64(&ctx->RxFrameErrors);
            }

            if (next != ctx->RawRxTail) {
                ctx->RawRxRing[head] = ch;
                __dmb(_ARM64_BARRIER_ISHST);
                ctx->RawRxHead = next;
                needDpc = TRUE;
            }
            InterlockedIncrement64(&ctx->RxBytes);
            lsr = UartRead32(ctx, UART_LSR_OFF);
        }

        if (txReady) {
            BthUartDrainTxFifoAtDirql(ctx);
        }
    }

    if (handled) {
        InterlockedIncrement64(&ctx->UartIrqCount);
    }
    if (needDpc) {
        WdfInterruptQueueDpcForIsr(Interrupt);
    }

    return handled;
}

VOID
BthEvtInterruptDpc(
    _In_ WDFINTERRUPT Interrupt,
    _In_ WDFOBJECT AssociatedObject
    )
{
    PBCM2712_BTH_FDO_CONTEXT ctx = BthGetFdoContext(AssociatedObject);
    BTH_COMPLETED_READ batch[BTH_MAX_BATCH_COMPLETE] = { 0 };

    UNREFERENCED_PARAMETER(Interrupt);

    for (;;) {
        ULONG batchCount = 0;
        ULONG i;

        WdfSpinLockAcquire(ctx->RxDispatchLock);
        while (ctx->RawRxTail != ctx->RawRxHead && batchCount < BTH_MAX_BATCH_COMPLETE) {
            ULONG tail = ctx->RawRxTail;
            UCHAR ch;

            __dmb(_ARM64_BARRIER_ISH);
            ch = ctx->RawRxRing[tail];
            __dmb(_ARM64_BARRIER_ISH);
            ctx->RawRxTail = (tail + 1UL) & (BTH_RAW_RX_RING_SIZE - 1UL);

            BthProcessRxByteLocked(ctx, ch, batch, &batchCount);
        }
        WdfSpinLockRelease(ctx->RxDispatchLock);

        /*
         * Complete requests strictly OUTSIDE RxDispatchLock because BthMini.sys
         * synchronously re-submits the next IOCTL_BTHX_READ_HCI inside its
         * completion routine on the current CPU!
         */
        for (i = 0; i < batchCount; i++) {
            if (batch[i].Request != NULL) {
                WdfRequestCompleteWithInformation(batch[i].Request, batch[i].Status, batch[i].Info);
            }
        }

        if (batchCount == 0) {
            break;
        }
    }
}

NTSTATUS
BthEvtInterruptEnable(
    _In_ WDFINTERRUPT Interrupt,
    _In_ WDFDEVICE AssociatedDevice
    )
{
    PBCM2712_BTH_FDO_CONTEXT ctx = BthGetFdoContext(AssociatedDevice);

    UNREFERENCED_PARAMETER(Interrupt);

    ctx->RuntimeIrqActive = TRUE;
    ctx->IerShadow = UART_IER_RDI | UART_IER_RLSI;
    UartWrite32(ctx, UART_IER_OFF, ctx->IerShadow);
    return STATUS_SUCCESS;
}

NTSTATUS
BthEvtInterruptDisable(
    _In_ WDFINTERRUPT Interrupt,
    _In_ WDFDEVICE AssociatedDevice
    )
{
    PBCM2712_BTH_FDO_CONTEXT ctx = BthGetFdoContext(AssociatedDevice);

    UNREFERENCED_PARAMETER(Interrupt);

    ctx->RuntimeIrqActive = FALSE;
    ctx->IerShadow = 0x00UL;
    ctx->FirmwareLoaded = FALSE;
    if (ctx->UartBase != NULL) {
        UartWrite32(ctx, UART_IER_OFF, 0x00UL);
    }
    return STATUS_SUCCESS;
}

/* =========================================================================
 * Child PDO Creation & BTHX_DDI_VERSION_1 IOCTL Dispatch (MS_BTHX_BTHMINI)
 * ========================================================================= */

static NTSTATUS
BthCreateChildRadioPdo(
    _In_ PBCM2712_BTH_FDO_CONTEXT FdoCtx
    )
{
    PWDFDEVICE_INIT pdoInit = NULL;
    WDF_OBJECT_ATTRIBUTES pdoAttrs;
    WDF_DEVICE_PNP_CAPABILITIES pnpCaps;
    WDF_IO_QUEUE_CONFIG queueCfg;
    WDFDEVICE pdo = NULL;
    PBCM2712_BTH_PDO_CONTEXT pdoCtx;
    UNICODE_STRING devId;
    UNICODE_STRING compatId;
    UNICODE_STRING instanceId;
    UNICODE_STRING devDesc;
    UNICODE_STRING devLoc;
    NTSTATUS status;

    RtlInitUnicodeString(&devId,      L"BTHX\\BCM43455");
    RtlInitUnicodeString(&compatId,   L"MS_BTHX_BTHMINI");
    RtlInitUnicodeString(&instanceId, L"0");
    RtlInitUnicodeString(&devDesc,    L"Raspberry Pi 5 CYW43455 Bluetooth 5.0 Radio");
    RtlInitUnicodeString(&devLoc,     L"BCM2712 UARTA HCI Bus");

    pdoInit = WdfPdoInitAllocate(FdoCtx->Device);
    if (pdoInit == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    WdfDeviceInitSetDeviceType(pdoInit, FILE_DEVICE_BLUETOOTH);
    WdfDeviceInitSetPowerPolicyOwnership(pdoInit, FALSE);

    status = WdfPdoInitAssignDeviceID(pdoInit, &devId);
    if (!NT_SUCCESS(status)) {
        goto Error;
    }
    status = WdfPdoInitAddHardwareID(pdoInit, &devId);
    if (!NT_SUCCESS(status)) {
        goto Error;
    }
    status = WdfPdoInitAddCompatibleID(pdoInit, &compatId);
    if (!NT_SUCCESS(status)) {
        goto Error;
    }
    status = WdfPdoInitAssignInstanceID(pdoInit, &instanceId);
    if (!NT_SUCCESS(status)) {
        goto Error;
    }
    status = WdfPdoInitAddDeviceText(pdoInit, &devDesc, &devLoc, 0x0409);
    if (!NT_SUCCESS(status)) {
        goto Error;
    }
    WdfPdoInitSetDefaultLocale(pdoInit, 0x0409);

    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&pdoAttrs, BCM2712_BTH_PDO_CONTEXT);
    status = WdfDeviceCreate(&pdoInit, &pdoAttrs, &pdo);
    if (!NT_SUCCESS(status)) {
        goto Error;
    }
    pdoInit = NULL;

    pdoCtx = BthGetPdoContext(pdo);
    pdoCtx->FdoCtx = FdoCtx;

    WDF_DEVICE_PNP_CAPABILITIES_INIT(&pnpCaps);
    pnpCaps.Removable         = WdfFalse;
    pnpCaps.SurpriseRemovalOK = WdfTrue;
    pnpCaps.UniqueID          = WdfTrue;
    WdfDeviceSetPnpCapabilities(pdo, &pnpCaps);

    /*
     * Default parallel queue handling BthMini.sys IRP_MJ_DEVICE_CONTROL IOCTLs.
     * MUST be non-power-managed (PowerManaged = WdfFalse) because BthMini.sys sends
     * IOCTL_BTHX_GET_VERSION / SET_VERSION / QUERY_CAPABILITIES synchronously during
     * PrepareHardware before transitioning the child stack to D0!
     */
    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&queueCfg, WdfIoQueueDispatchParallel);
    queueCfg.PowerManaged               = WdfFalse;
    queueCfg.EvtIoDeviceControl         = BthPdoEvtIoDeviceControl;
    queueCfg.EvtIoInternalDeviceControl = BthPdoEvtIoInternalDeviceControl;
    status = WdfIoQueueCreate(pdo, &queueCfg, WDF_NO_OBJECT_ATTRIBUTES, WDF_NO_HANDLE);
    if (!NT_SUCCESS(status)) {
        WdfObjectDelete(pdo);
        return status;
    }

    /* Manual queues for pending IOCTL_BTHX_READ_HCI (Event = 0x04, ACL = 0x02) */
    WDF_IO_QUEUE_CONFIG_INIT(&queueCfg, WdfIoQueueDispatchManual);
    queueCfg.PowerManaged = WdfFalse;
    status = WdfIoQueueCreate(pdo, &queueCfg, WDF_NO_OBJECT_ATTRIBUTES, &FdoCtx->EventReadQueue);
    if (!NT_SUCCESS(status)) {
        WdfObjectDelete(pdo);
        return status;
    }

    WDF_IO_QUEUE_CONFIG_INIT(&queueCfg, WdfIoQueueDispatchManual);
    queueCfg.PowerManaged = WdfFalse;
    status = WdfIoQueueCreate(pdo, &queueCfg, WDF_NO_OBJECT_ATTRIBUTES, &FdoCtx->AclReadQueue);
    if (!NT_SUCCESS(status)) {
        WdfObjectDelete(pdo);
        return status;
    }

    status = WdfFdoAddStaticChild(FdoCtx->Device, pdo);
    if (!NT_SUCCESS(status)) {
        WdfObjectDelete(pdo);
        return status;
    }

    FdoCtx->ChildPdo        = pdo;
    FdoCtx->ChildEnumerated = TRUE;
    return STATUS_SUCCESS;

Error:
    if (pdoInit != NULL) {
        WdfDeviceInitFree(pdoInit);
    }
    return status;
}

static VOID
BthHandleBthxIoctl(
    _In_ WDFQUEUE Queue,
    _In_ WDFREQUEST Request,
    _In_ size_t OutputBufferLength,
    _In_ size_t InputBufferLength,
    _In_ ULONG IoControlCode
    )
{
    WDFDEVICE pdo = WdfIoQueueGetDevice(Queue);
    PBCM2712_BTH_FDO_CONTEXT ctx = BthGetPdoContext(pdo)->FdoCtx;
    PIRP irp = WdfRequestWdmGetIrp(Request);
    PIO_STACK_LOCATION stack;
    PVOID inBuf;
    PVOID outBuf;
    NTSTATUS status = STATUS_INVALID_DEVICE_REQUEST;
    ULONG_PTR info = 0;

    /* BTHX transport IOCTLs use METHOD_NEITHER strictly from kernel-mode BthMini.sys */
    if (irp == NULL || irp->RequestorMode != KernelMode) {
        WdfRequestComplete(Request, STATUS_ACCESS_DENIED);
        return;
    }

    stack  = IoGetCurrentIrpStackLocation(irp);
    inBuf  = stack->Parameters.DeviceIoControl.Type3InputBuffer;
    outBuf = irp->UserBuffer;

    switch (IoControlCode) {
    case IOCTL_BTHX_GET_VERSION:
    {
        PBTHX_VERSION ver = (PBTHX_VERSION)outBuf;
        if (ver == NULL || OutputBufferLength < sizeof(BTHX_VERSION)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        ver->Version = BTHX_DDI_VERSION_1;
        info   = sizeof(BTHX_VERSION);
        status = STATUS_SUCCESS;
        break;
    }

    case IOCTL_BTHX_SET_VERSION:
    {
        const BTHX_VERSION *ver = (const BTHX_VERSION *)inBuf;
        if (ver == NULL || InputBufferLength < sizeof(BTHX_VERSION)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        if ((ver->Version & BTHX_DDI_VERSION_1) == 0) {
            status = STATUS_NOT_SUPPORTED;
            break;
        }
        ctx->BthxVersion = ver->Version;
        info   = 0;
        status = STATUS_SUCCESS;
        break;
    }

    case IOCTL_BTHX_QUERY_CAPABILITIES:
    {
        PBTHX_CAPABILITIES caps = (PBTHX_CAPABILITIES)outBuf;
        if (caps == NULL || OutputBufferLength < sizeof(BTHX_CAPABILITIES)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        RtlZeroMemory(caps, sizeof(*caps));
        caps->MaxAclTransferInSize = BTH_MAX_ACL_PAYLOAD;
        caps->ScoSupport           = ScoSupportHCIBypass;
        caps->MaxScoChannels       = 1;
        caps->IsDeviceIdleCapable  = FALSE;
        caps->IsDeviceWakeCapable  = FALSE;
        info   = sizeof(BTHX_CAPABILITIES);
        status = STATUS_SUCCESS;
        break;
    }

    case IOCTL_BTHX_WRITE_HCI:
    {
        const BTHX_HCI_READ_WRITE_CONTEXT *wrCtx = (const BTHX_HCI_READ_WRITE_CONTEXT *)inBuf;
        PULONG outBytesWritten = (PULONG)outBuf;
        size_t requiredIn;

        if (wrCtx == NULL || InputBufferLength < FIELD_OFFSET(BTHX_HCI_READ_WRITE_CONTEXT, Data) ||
            outBytesWritten == NULL || OutputBufferLength < sizeof(ULONG)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }

        if (wrCtx->DataLen > BTH_MAX_H4_PAYLOAD) {
            status = STATUS_INVALID_BUFFER_SIZE;
            break;
        }
        requiredIn = (size_t)FIELD_OFFSET(BTHX_HCI_READ_WRITE_CONTEXT, Data) + (size_t)wrCtx->DataLen;
        if (InputBufferLength < requiredIn) {
            status = STATUS_INVALID_BUFFER_SIZE;
            break;
        }

        if (!ctx->FirmwareLoaded || !ctx->RuntimeIrqActive ||
            ctx->UartBase == NULL || ctx->Interrupt == NULL) {
            status = STATUS_DEVICE_NOT_READY;
            break;
        }

        /*
         * Enqueue H4 packet into the interrupt-driven TX ring (zero busy-wait at DISPATCH_LEVEL).
         * BthUartDrainTxFifoAtDirql immediately bursts up to 16 bytes into the hardware TX FIFO
         * and arms UART_IER_THRI for the remainder so ISR finishes draining asynchronously.
         */
        {
            ULONG needBytes = 1UL + wrCtx->DataLen;
            if (needBytes > BTH_MAX_H4_PAYLOAD + 1UL || needBytes >= BTH_RAW_TX_RING_SIZE) {
                status = STATUS_INVALID_BUFFER_SIZE;
            } else {
                UCHAR localPkt[BTH_MAX_H4_PAYLOAD + 4UL];
                localPkt[0] = wrCtx->Type;
                if (wrCtx->DataLen > 0) {
                    RtlCopyMemory(&localPkt[1], wrCtx->Data, wrCtx->DataLen);
                }
                WdfInterruptAcquireLock(ctx->Interrupt);
                if (!ctx->RuntimeIrqActive || ctx->UartBase == NULL) {
                    status = STATUS_DEVICE_NOT_READY;
                } else {
                    ULONG used = (ctx->RawTxHead - ctx->RawTxTail) & (BTH_RAW_TX_RING_SIZE - 1UL);
                    ULONG avail = (BTH_RAW_TX_RING_SIZE - 1UL) - used;
                    if (avail < needBytes) {
                        status = STATUS_DEVICE_BUSY;
                    } else {
                        ULONG head = ctx->RawTxHead;
                        ULONG k;
                        for (k = 0; k < needBytes; k++) {
                            ctx->RawTxRing[head] = localPkt[k];
                            head = (head + 1UL) & (BTH_RAW_TX_RING_SIZE - 1UL);
                        }
                        ctx->RawTxHead = head;
                        BthUartDrainTxFifoAtDirql(ctx);
                        status = STATUS_SUCCESS;
                    }
                }
                WdfInterruptReleaseLock(ctx->Interrupt);
            }
        }

        if (NT_SUCCESS(status)) {
            InterlockedIncrement64(&ctx->TxHciPackets);
            InterlockedAdd64(&ctx->TxBytes, 1LL + (LONG64)wrCtx->DataLen);
            /* Verified against BthMini.sys disassembly: *outBuf = DataLen, Information = 4 */
            *outBytesWritten = wrCtx->DataLen;
            info = sizeof(ULONG);
        }
        break;
    }

    case IOCTL_BTHX_READ_HCI:
    {
        const ULONG *reqPktTypePtr = (const ULONG *)inBuf;
        PBTHX_HCI_READ_WRITE_CONTEXT rdCtx = (PBTHX_HCI_READ_WRITE_CONTEXT)outBuf;
        UCHAR reqType;
        ULONG maxPayload;
        WDF_OBJECT_ATTRIBUTES reqAttrs;
        PBTH_READ_REQ_CONTEXT readReqCtx;

        if (reqPktTypePtr == NULL || InputBufferLength < sizeof(ULONG) ||
            rdCtx == NULL || OutputBufferLength <= FIELD_OFFSET(BTHX_HCI_READ_WRITE_CONTEXT, Data)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        if (!ctx->FirmwareLoaded || !ctx->RuntimeIrqActive || ctx->UartBase == NULL) {
            status = STATUS_DEVICE_NOT_READY;
            break;
        }

        reqType = (UCHAR)(*reqPktTypePtr & 0xFFUL);
        if (reqType != HCI_PKT_EVT && reqType != HCI_PKT_ACL) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }

        maxPayload = (ULONG)(OutputBufferLength - FIELD_OFFSET(BTHX_HCI_READ_WRITE_CONTEXT, Data));

        WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&reqAttrs, BTH_READ_REQ_CONTEXT);
        status = WdfObjectAllocateContext(Request, &reqAttrs, (PVOID *)&readReqCtx);
        if (!NT_SUCCESS(status)) {
            break;
        }
        readReqCtx->OutCtx        = rdCtx;
        readReqCtx->MaxPayloadLen = maxPayload;

        WdfSpinLockAcquire(ctx->RxDispatchLock);
        if (reqType == HCI_PKT_EVT && ctx->EvtRingCount > 0) {
            PBTH_QUEUED_PACKET slot = &ctx->PendingEvents[ctx->EvtRingTail];
            ULONG pktLen = slot->Length;
            ctx->EvtRingTail = (ctx->EvtRingTail + 1UL) % BTH_PENDING_PKT_SLOTS;
            ctx->EvtRingCount--;

            if (pktLen <= maxPayload) {
                rdCtx->DataLen = pktLen;
                rdCtx->Type    = HCI_PKT_EVT;
                if (pktLen > 0) {
                    RtlCopyMemory(rdCtx->Data, slot->Data, pktLen);
                }
                WdfSpinLockRelease(ctx->RxDispatchLock);
                WdfRequestCompleteWithInformation(Request,
                                                  STATUS_SUCCESS,
                                                  (ULONG_PTR)FIELD_OFFSET(BTHX_HCI_READ_WRITE_CONTEXT, Data) + (ULONG_PTR)pktLen);
                return;
            } else {
                WdfSpinLockRelease(ctx->RxDispatchLock);
                WdfRequestCompleteWithInformation(Request, STATUS_BUFFER_OVERFLOW, 0);
                return;
            }
        } else if (reqType == HCI_PKT_ACL && ctx->AclRingCount > 0) {
            PBTH_QUEUED_PACKET slot = &ctx->PendingAcls[ctx->AclRingTail];
            ULONG pktLen = slot->Length;
            ctx->AclRingTail = (ctx->AclRingTail + 1UL) % BTH_PENDING_PKT_SLOTS;
            ctx->AclRingCount--;

            if (pktLen <= maxPayload) {
                rdCtx->DataLen = pktLen;
                rdCtx->Type    = HCI_PKT_ACL;
                if (pktLen > 0) {
                    RtlCopyMemory(rdCtx->Data, slot->Data, pktLen);
                }
                WdfSpinLockRelease(ctx->RxDispatchLock);
                WdfRequestCompleteWithInformation(Request,
                                                  STATUS_SUCCESS,
                                                  (ULONG_PTR)FIELD_OFFSET(BTHX_HCI_READ_WRITE_CONTEXT, Data) + (ULONG_PTR)pktLen);
                return;
            } else {
                WdfSpinLockRelease(ctx->RxDispatchLock);
                WdfRequestCompleteWithInformation(Request, STATUS_BUFFER_OVERFLOW, 0);
                return;
            }
        }

        /* Queue asynchronously for completion by UART RX DPC */
        status = WdfRequestForwardToIoQueue(Request,
                                            (reqType == HCI_PKT_EVT) ? ctx->EventReadQueue : ctx->AclReadQueue);
        WdfSpinLockRelease(ctx->RxDispatchLock);

        if (NT_SUCCESS(status)) {
            return; /* Pending in manual queue */
        }
        break;
    }

    default:
        status = STATUS_INVALID_DEVICE_REQUEST;
        break;
    }

    WdfRequestCompleteWithInformation(Request, status, info);
}

VOID
BthPdoEvtIoDeviceControl(
    _In_ WDFQUEUE Queue,
    _In_ WDFREQUEST Request,
    _In_ size_t OutputBufferLength,
    _In_ size_t InputBufferLength,
    _In_ ULONG IoControlCode
    )
{
    BthHandleBthxIoctl(Queue, Request, OutputBufferLength, InputBufferLength, IoControlCode);
}

VOID
BthPdoEvtIoInternalDeviceControl(
    _In_ WDFQUEUE Queue,
    _In_ WDFREQUEST Request,
    _In_ size_t OutputBufferLength,
    _In_ size_t InputBufferLength,
    _In_ ULONG IoControlCode
    )
{
    BthHandleBthxIoctl(Queue, Request, OutputBufferLength, InputBufferLength, IoControlCode);
}

/* =========================================================================
 * Companion Control Device (\\.\Bcm2712Bth) for Diagnostics
 * ========================================================================= */

VOID
BthCtlEvtIoDeviceControl(
    _In_ WDFQUEUE Queue,
    _In_ WDFREQUEST Request,
    _In_ size_t OutputBufferLength,
    _In_ size_t InputBufferLength,
    _In_ ULONG IoControlCode
    )
{
    PBCM2712_BTH_FDO_CONTEXT ctx;
    PBCM2712_BTH_DIAG diag = NULL;
    NTSTATUS status;

    UNREFERENCED_PARAMETER(Queue);
    UNREFERENCED_PARAMETER(InputBufferLength);

    if (IoControlCode != IOCTL_BCM2712_BTH_GET_DIAG) {
        WdfRequestComplete(Request, STATUS_INVALID_DEVICE_REQUEST);
        return;
    }
    if (OutputBufferLength < sizeof(BCM2712_BTH_DIAG)) {
        WdfRequestComplete(Request, STATUS_BUFFER_TOO_SMALL);
        return;
    }

    status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*diag), (PVOID *)&diag, NULL);
    if (!NT_SUCCESS(status)) {
        WdfRequestComplete(Request, status);
        return;
    }

    RtlZeroMemory(diag, sizeof(*diag));
    WdfSpinLockAcquire(g_BthCtlLock);
    ctx = g_ActiveBthFdo;
    if (ctx != NULL) {
        diag->FirmwareLoaded  = ctx->FirmwareLoaded ? 1UL : 0UL;
        diag->OperationalBaud = ctx->OperationalBaud;
        diag->HcdCommandsSent = ctx->HcdCommandsSent;
        diag->BthxVersion     = ctx->BthxVersion;
        RtlCopyMemory(diag->BdAddr, ctx->BdAddr, 6);
        diag->HciVersion      = ctx->HciVersion;
        diag->LmpVersion      = ctx->LmpVersion;
        diag->HciRevision     = ctx->HciRevision;
        diag->LmpSubversion   = ctx->LmpSubversion;
        diag->TxHciPackets    = (ULONGLONG)ReadAcquire64(&ctx->TxHciPackets);
        diag->RxHciEvents     = (ULONGLONG)ReadAcquire64(&ctx->RxHciEvents);
        diag->RxHciAclPackets = (ULONGLONG)ReadAcquire64(&ctx->RxHciAclPackets);
        diag->TxBytes         = (ULONGLONG)ReadAcquire64(&ctx->TxBytes);
        diag->RxBytes         = (ULONGLONG)ReadAcquire64(&ctx->RxBytes);
        diag->UartIrqCount    = (ULONGLONG)ReadAcquire64(&ctx->UartIrqCount);
        diag->RxFrameErrors   = (ULONGLONG)ReadAcquire64(&ctx->RxFrameErrors);
    }
    WdfSpinLockRelease(g_BthCtlLock);

    WdfRequestCompleteWithInformation(Request, STATUS_SUCCESS, sizeof(*diag));
}

static VOID
BthEnsureControlDevice(
    _In_ WDFDRIVER Driver,
    _In_ PBCM2712_BTH_FDO_CONTEXT FdoCtx
    )
{
    PWDFDEVICE_INIT ctlInit;
    WDF_IO_QUEUE_CONFIG qCfg;
    UNICODE_STRING devName, symName;
    WDFDEVICE ctlDev = NULL;
    WDFQUEUE ctlQueue = NULL;
    NTSTATUS status;

    WdfSpinLockAcquire(g_BthCtlLock);
    g_ActiveBthFdo = FdoCtx;
    if (g_BthCtlDevice != NULL) {
        WdfSpinLockRelease(g_BthCtlLock);
        return;
    }
    WdfSpinLockRelease(g_BthCtlLock);

    ctlInit = WdfControlDeviceInitAllocate(Driver, &SDDL_DEVOBJ_SYS_ALL_ADM_ALL);
    if (ctlInit == NULL) {
        return;
    }

    WdfDeviceInitSetIoType(ctlInit, WdfDeviceIoBuffered);
    RtlInitUnicodeString(&devName, BCM2712_BTH_CTL_DEVICE_NAME);
    status = WdfDeviceInitAssignName(ctlInit, &devName);
    if (!NT_SUCCESS(status)) {
        WdfDeviceInitFree(ctlInit);
        return;
    }

    status = WdfDeviceCreate(&ctlInit, WDF_NO_OBJECT_ATTRIBUTES, &ctlDev);
    if (!NT_SUCCESS(status)) {
        if (ctlInit != NULL) {
            WdfDeviceInitFree(ctlInit);
        }
        return;
    }

    RtlInitUnicodeString(&symName, BCM2712_BTH_SYMLINK_KERNEL);
    status = WdfDeviceCreateSymbolicLink(ctlDev, &symName);
    if (!NT_SUCCESS(status)) {
        WdfObjectDelete(ctlDev);
        return;
    }

    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&qCfg, WdfIoQueueDispatchParallel);
    qCfg.EvtIoDeviceControl = BthCtlEvtIoDeviceControl;
    status = WdfIoQueueCreate(ctlDev, &qCfg, WDF_NO_OBJECT_ATTRIBUTES, &ctlQueue);
    if (!NT_SUCCESS(status)) {
        WdfObjectDelete(ctlDev);
        return;
    }

    WdfControlFinishInitializing(ctlDev);

    WdfSpinLockAcquire(g_BthCtlLock);
    if (g_BthCtlDevice == NULL) {
        g_BthCtlDevice = ctlDev;
        g_BthCtlQueue  = ctlQueue;
        ctlDev = NULL;
    }
    WdfSpinLockRelease(g_BthCtlLock);

    if (ctlDev != NULL) {
        WdfObjectDelete(ctlDev);
    }
}

/* =========================================================================
 * WDF Driver & FDO PnP/Power Lifecycle
 * ========================================================================= */

VOID
BthEvtDriverUnload(
    _In_ WDFDRIVER Driver
    )
{
    WDFDEVICE ctlToDelete = NULL;
    WDFQUEUE queueToPurge = NULL;
    UNREFERENCED_PARAMETER(Driver);

    if (g_BthCtlLock != NULL) {
        WdfSpinLockAcquire(g_BthCtlLock);
        ctlToDelete    = g_BthCtlDevice;
        queueToPurge   = g_BthCtlQueue;
        g_BthCtlDevice = NULL;
        g_BthCtlQueue  = NULL;
        g_ActiveBthFdo = NULL;
        WdfSpinLockRelease(g_BthCtlLock);
    } else {
        ctlToDelete    = g_BthCtlDevice;
        queueToPurge   = g_BthCtlQueue;
        g_BthCtlDevice = NULL;
        g_BthCtlQueue  = NULL;
    }

    if (queueToPurge != NULL) {
        WdfIoQueuePurgeSynchronously(queueToPurge);
    }
    if (ctlToDelete != NULL) {
        WdfObjectDelete(ctlToDelete);
    }
}

NTSTATUS
DriverEntry(
    _In_ PDRIVER_OBJECT DriverObject,
    _In_ PUNICODE_STRING RegistryPath
    )
{
    WDF_DRIVER_CONFIG config;
    NTSTATUS status;

    WDF_DRIVER_CONFIG_INIT(&config, BthEvtDeviceAdd);
    config.EvtDriverUnload = BthEvtDriverUnload;
    status = WdfDriverCreate(DriverObject,
                             RegistryPath,
                             WDF_NO_OBJECT_ATTRIBUTES,
                             &config,
                             WDF_NO_HANDLE);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    BthInitDriverPackageDir(RegistryPath);
    return WdfSpinLockCreate(WDF_NO_OBJECT_ATTRIBUTES, &g_BthCtlLock);
}

NTSTATUS
BthEvtDeviceAdd(
    _In_ WDFDRIVER Driver,
    _Inout_ PWDFDEVICE_INIT DeviceInit
    )
{
    NTSTATUS status;
    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_PNPPOWER_EVENT_CALLBACKS pnpCallbacks;
    WDF_INTERRUPT_CONFIG irqConfig;
    WDFDEVICE device;
    PBCM2712_BTH_FDO_CONTEXT ctx;

    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnpCallbacks);
    pnpCallbacks.EvtDevicePrepareHardware   = BthEvtPrepareHardware;
    pnpCallbacks.EvtDeviceReleaseHardware   = BthEvtReleaseHardware;
    pnpCallbacks.EvtDeviceD0Entry           = BthEvtD0Entry;
    pnpCallbacks.EvtDeviceD0Exit            = BthEvtD0Exit;
    pnpCallbacks.EvtDeviceSelfManagedIoInit = BthEvtSelfManagedIoInit;
    WdfDeviceInitSetPnpPowerEventCallbacks(DeviceInit, &pnpCallbacks);

    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, BCM2712_BTH_FDO_CONTEXT);
    status = WdfDeviceCreate(&DeviceInit, &attrs, &device);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    ctx = BthGetFdoContext(device);
    RtlZeroMemory(ctx, sizeof(*ctx));
    ctx->Device  = device;
    ctx->H4State = H4StateWaitType;

    {
        WDF_OBJECT_ATTRIBUTES lockAttrs;
        WDF_OBJECT_ATTRIBUTES_INIT(&lockAttrs);
        lockAttrs.ParentObject = device;
        status = WdfSpinLockCreate(&lockAttrs, &ctx->RxDispatchLock);
        if (!NT_SUCCESS(status)) {
            return status;
        }
    }

    WDF_INTERRUPT_CONFIG_INIT(&irqConfig, BthEvtInterruptIsr, BthEvtInterruptDpc);
    irqConfig.EvtInterruptEnable  = BthEvtInterruptEnable;
    irqConfig.EvtInterruptDisable = BthEvtInterruptDisable;
    status = WdfInterruptCreate(device, &irqConfig, WDF_NO_OBJECT_ATTRIBUTES, &ctx->Interrupt);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    BthEnsureControlDevice(Driver, ctx);
    return STATUS_SUCCESS;
}

NTSTATUS
BthEvtPrepareHardware(
    _In_ WDFDEVICE Device,
    _In_ WDFCMRESLIST ResourcesRaw,
    _In_ WDFCMRESLIST ResourcesTranslated
    )
{
    PBCM2712_BTH_FDO_CONTEXT ctx = BthGetFdoContext(Device);
    ULONG count = WdfCmResourceListGetCount(ResourcesTranslated);
    ULONG i;

    UNREFERENCED_PARAMETER(ResourcesRaw);

    for (i = 0; i < count; i++) {
        PCM_PARTIAL_RESOURCE_DESCRIPTOR desc = WdfCmResourceListGetDescriptor(ResourcesTranslated, i);
        if (desc != NULL && desc->Type == CmResourceTypeMemory && ctx->UartBase == NULL) {
            ctx->UartLength = desc->u.Memory.Length;
            ctx->UartBase   = (PUCHAR)MmMapIoSpaceEx(desc->u.Memory.Start,
                                                     desc->u.Memory.Length,
                                                     PAGE_READWRITE | PAGE_NOCACHE);
            if (ctx->UartBase == NULL) {
                return STATUS_INSUFFICIENT_RESOURCES;
            }
        }
    }

    if (ctx->UartBase == NULL || ctx->UartLength < 0x20UL) {
        if (ctx->UartBase != NULL) {
            MmUnmapIoSpace(ctx->UartBase, ctx->UartLength);
            ctx->UartBase   = NULL;
            ctx->UartLength = 0;
        }
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    BthEnsureControlDevice(WdfDeviceGetDriver(Device), ctx);
    return STATUS_SUCCESS;
}

NTSTATUS
BthEvtReleaseHardware(
    _In_ WDFDEVICE Device,
    _In_ WDFCMRESLIST ResourcesTranslated
    )
{
    PBCM2712_BTH_FDO_CONTEXT ctx = BthGetFdoContext(Device);
    WDFDEVICE ctlToDelete = NULL;
    WDFQUEUE queueToPurge = NULL;

    UNREFERENCED_PARAMETER(ResourcesTranslated);

    WdfSpinLockAcquire(g_BthCtlLock);
    if (g_ActiveBthFdo == ctx) {
        g_ActiveBthFdo = NULL;
        ctlToDelete    = g_BthCtlDevice;
        queueToPurge   = g_BthCtlQueue;
        g_BthCtlDevice = NULL;
        g_BthCtlQueue  = NULL;
    }
    WdfSpinLockRelease(g_BthCtlLock);

    if (queueToPurge != NULL) {
        WdfIoQueuePurgeSynchronously(queueToPurge);
    }
    if (ctlToDelete != NULL) {
        WdfObjectDelete(ctlToDelete);
    }

    if (ctx->UartBase != NULL) {
        MmUnmapIoSpace(ctx->UartBase, ctx->UartLength);
        ctx->UartBase   = NULL;
        ctx->UartLength = 0;
    }

    return STATUS_SUCCESS;
}

NTSTATUS
BthEvtD0Entry(
    _In_ WDFDEVICE Device,
    _In_ WDF_POWER_DEVICE_STATE PreviousState
    )
{
    PBCM2712_BTH_FDO_CONTEXT ctx = BthGetFdoContext(Device);
    NTSTATUS status;

    UNREFERENCED_PARAMETER(PreviousState);

    ctx->RawRxHead     = 0;
    ctx->RawRxTail     = 0;
    ctx->RawTxHead     = 0;
    ctx->RawTxTail     = 0;
    ctx->IerShadow     = 0;
    ctx->H4State       = H4StateWaitType;
    ctx->EvtRingHead   = 0;
    ctx->EvtRingTail   = 0;
    ctx->EvtRingCount  = 0;
    ctx->AclRingHead   = 0;
    ctx->AclRingTail   = 0;
    ctx->AclRingCount  = 0;

    status = BthBringUpControllerFirmware(ctx);
    if (NT_SUCCESS(status)) {
        if (ctx->EventReadQueue != NULL) {
            WdfIoQueueStart(ctx->EventReadQueue);
        }
        if (ctx->AclReadQueue != NULL) {
            WdfIoQueueStart(ctx->AclReadQueue);
        }
    }
    return status;
}

NTSTATUS
BthEvtD0Exit(
    _In_ WDFDEVICE Device,
    _In_ WDF_POWER_DEVICE_STATE TargetState
    )
{
    PBCM2712_BTH_FDO_CONTEXT ctx = BthGetFdoContext(Device);

    UNREFERENCED_PARAMETER(TargetState);

    ctx->FirmwareLoaded = FALSE;
    if (ctx->UartBase != NULL) {
        UartWrite32(ctx, UART_IER_OFF, 0x00UL);
    }

    if (ctx->EventReadQueue != NULL) {
        WdfIoQueuePurgeSynchronously(ctx->EventReadQueue);
    }
    if (ctx->AclReadQueue != NULL) {
        WdfIoQueuePurgeSynchronously(ctx->AclReadQueue);
    }

    return STATUS_SUCCESS;
}

NTSTATUS
BthEvtSelfManagedIoInit(
    _In_ WDFDEVICE Device
    )
{
    PBCM2712_BTH_FDO_CONTEXT ctx = BthGetFdoContext(Device);

    if (!ctx->ChildEnumerated && ctx->FirmwareLoaded) {
        return BthCreateChildRadioPdo(ctx);
    }

    return STATUS_SUCCESS;
}
