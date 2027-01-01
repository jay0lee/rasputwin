/*
 * RasPutWin - Raspberry Pi RP1 54-Pin GPIO, RIO & Padmux Controller Driver (rp1gpio.sys)
 *
 * Matches: ACPI\VEN_RP1B&DEV_0003, ACPI\RP1B0003
 * Native Windows 11 GpioClx (msgpioclx.sys) client driver covering all 54 RP1 GPIO lines
 * (Bank 0 GPIO 0..27 40-pin header, Bank 1 GPIO 28..33 incl. GPIO 32 Ethernet PHY reset,
 * Bank 2 GPIO 34..53 incl. GPIO 45 PWM1_CHAN3 fan), plus companion control device
 * \\.\Rp1Gpio for kernel bus pinmux/GPIO access and user-mode diagnostics/SDK.
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 */

#include <ntddk.h>
#include <wdf.h>
#include <wdmsec.h>
#include <initguid.h>
#include <wdmguid.h>
#include <gpioclx.h>
#include <intrin.h>
#include "../include/rasputwin_hw.h"

#define RP1_NUM_GPIOS                   54UL
#define RP1_NUM_HW_BANKS                3UL

/* RP1 Peripherals Datasheet Section 1.3: 16 KB APB bank atomic register alias offsets */
#define RP1_BANK_SET_OFF                0x2000UL
#define RP1_BANK_CLR_OFF                0x3000UL

/* IO_BANK per-pin registers (base + bank_off + pin_in_bank * 8) */
#define RP1_GPIO_CTRL_OFF               0x0004UL

/* GPIO_CTRL bitfields */
#define RP1_CTRL_FUNCSEL_MASK           0x0000001FUL
#define RP1_CTRL_OUTOVER_LSB            12UL
#define RP1_CTRL_OUTOVER_MASK           0x00003000UL
#define RP1_CTRL_OEOVER_LSB             14UL
#define RP1_CTRL_OEOVER_MASK            0x0000C000UL
#define RP1_CTRL_IRQEN_FALLING          (1UL << 20)
#define RP1_CTRL_IRQEN_RISING           (1UL << 21)
#define RP1_CTRL_IRQEN_LOW              (1UL << 22)
#define RP1_CTRL_IRQEN_HIGH             (1UL << 23)
#define RP1_CTRL_IRQEN_ALL_RAW          (0xFUL << 20)
#define RP1_CTRL_IRQRESET               (1UL << 28)

#define RP1_OVER_PERI                   0UL
#define RP1_OEOVER_DISABLE              2UL

/* SYS_RIO registers (base + rio_off) */
#define RP1_RIO_OUT_OFF                 0x0000UL
#define RP1_RIO_OE_OFF                  0x0004UL
#define RP1_RIO_IN_OFF                  0x0008UL

/* PADS_BANK per-pin registers (base + pads_off + pin_in_bank * 4) */
#define RP1_PAD_PULL_LSB                2UL
#define RP1_PAD_PULL_MASK               0x0000000CUL
#define RP1_PAD_DRIVE_LSB               4UL
#define RP1_PAD_DRIVE_MASK              0x00000030UL
#define RP1_PAD_IN_ENABLE               (1UL << 6)
#define RP1_PAD_OUT_DISABLE             (1UL << 7)

#define RP1_GPIO_SET_FLAGS_ALL          (RP1_GPIO_SET_FLAG_FSEL  | \
                                         RP1_GPIO_SET_FLAG_DIR   | \
                                         RP1_GPIO_SET_FLAG_LEVEL | \
                                         RP1_GPIO_SET_FLAG_PULL  | \
                                         RP1_GPIO_SET_FLAG_DRIVE)

/* Local RP1 MSI-X / INTA# vector for 40-pin header IO_BANK0 */
#define RP1_VEC_IO_BANK0                0UL

typedef struct _RP1_HW_BANK_DESC {
    ULONG MinGpio;
    ULONG NumGpios;
    ULONG GpioBankOff;
    ULONG InteOff;
    ULONG IntsOff;
    ULONG RioOff;
    ULONG PadsOff;
} RP1_HW_BANK_DESC;

static const RP1_HW_BANK_DESC g_Rp1Banks[RP1_NUM_HW_BANKS] = {
    {  0UL, 28UL, 0x0000UL, 0x011CUL, 0x0124UL, 0x0000UL, 0x0004UL },
    { 28UL,  6UL, 0x4000UL, 0x411CUL, 0x4124UL, 0x4000UL, 0x4004UL },
    { 34UL, 20UL, 0x8000UL, 0x811CUL, 0x8124UL, 0x8000UL, 0x8004UL }
};

typedef struct _RP1_GPIO_CONTEXT {
    WDFDEVICE          Device;
    WDFDEVICE          ControlDevice;
    WDFQUEUE           ControlQueue;
    PVOID              GpioVirt;
    SIZE_T             GpioLen;
    PVOID              RioVirt;
    SIZE_T             RioLen;
    PVOID              PadsVirt;
    SIZE_T             PadsLen;
    KSPIN_LOCK         HwLock;
    KSPIN_LOCK         CoreIfLock;
    WDFIOTARGET        CoreTarget;
    RP1_CORE_INTERFACE CoreIf;
    BOOLEAN            HasCoreIf;
    PVOID              CoreNotifyEntry;
    ULONG              SavedCtrl[RP1_NUM_GPIOS];
    ULONG              SavedPad[RP1_NUM_GPIOS];
    ULONG              SavedRioOut[RP1_NUM_HW_BANKS];
    ULONG              SavedRioOe[RP1_NUM_HW_BANKS];
    ULONG              GpioClxIoMask;
    ULONG              GpioClxIrqMask;
    ULONG              PinBusOwner[RP1_HEADER_GPIOS];
    ULONG              PinBusRefCount[RP1_HEADER_GPIOS];
    ULONG              PinBusFuncSel[RP1_HEADER_GPIOS];
} RP1_GPIO_CONTEXT, *PRP1_GPIO_CONTEXT;

typedef struct _RP1_GPIO_FDO_EXT {
    PRP1_GPIO_CONTEXT ActiveCtx;
} RP1_GPIO_FDO_EXT, *PRP1_GPIO_FDO_EXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(RP1_GPIO_FDO_EXT, Rp1GpioGetFdoExt);

typedef struct _RP1_GPIO_CTL_CONTEXT {
    PRP1_GPIO_CONTEXT GpioCtx;
} RP1_GPIO_CTL_CONTEXT, *PRP1_GPIO_CTL_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(RP1_GPIO_CTL_CONTEXT, Rp1GpioGetCtlCtx);

DRIVER_INITIALIZE DriverEntry;
EVT_WDF_DRIVER_DEVICE_ADD Rp1GpioEvtDeviceAdd;
EVT_WDF_DRIVER_UNLOAD Rp1GpioEvtDriverUnload;
EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL Rp1GpioCtlEvtIoDeviceControl;

static __forceinline ULONG
MmioRead32(_In_ PVOID Base, _In_ ULONG Offset)
{
    __dmb(_ARM64_BARRIER_OSHST);
    return READ_REGISTER_ULONG((volatile ULONG *)((PUCHAR)Base + Offset));
}

static __forceinline VOID
MmioWrite32(_In_ PVOID Base, _In_ ULONG Offset, _In_ ULONG Value)
{
    WRITE_REGISTER_ULONG((volatile ULONG *)((PUCHAR)Base + Offset), Value);
    __dsb(_ARM64_BARRIER_SY);
}

_Success_(return != FALSE)
static BOOLEAN
Rp1LookupPin(
    _In_ ULONG Pin,
    _Out_ const RP1_HW_BANK_DESC **BankOut,
    _Out_ PULONG OffsetInBank
)
{
    if (Pin >= RP1_NUM_GPIOS) {
        return FALSE;
    }
    for (ULONG b = 0; b < RP1_NUM_HW_BANKS; b++) {
        if (Pin >= g_Rp1Banks[b].MinGpio &&
            Pin < (g_Rp1Banks[b].MinGpio + g_Rp1Banks[b].NumGpios)) {
            *BankOut = &g_Rp1Banks[b];
            *OffsetInBank = Pin - g_Rp1Banks[b].MinGpio;
            return TRUE;
        }
    }
    return FALSE;
}

static VOID
Rp1HwSetFuncSel(_In_ PRP1_GPIO_CONTEXT Ctx, _In_ ULONG Pin, _In_ ULONG FuncSel)
{
    const RP1_HW_BANK_DESC *bank;
    ULONG off, ctrlOff, padOff, ctrl, pad;

    if (!Rp1LookupPin(Pin, &bank, &off)) {
        return;
    }

    ctrlOff = bank->GpioBankOff + (off * 8UL) + RP1_GPIO_CTRL_OFF;
    padOff  = bank->PadsOff + (off * 4UL);

    pad = MmioRead32(Ctx->PadsVirt, padOff);
    if (FuncSel >= 9UL) {
        pad |= RP1_PAD_OUT_DISABLE;
    } else {
        pad |= RP1_PAD_IN_ENABLE;
        pad &= ~RP1_PAD_OUT_DISABLE;
    }
    MmioWrite32(Ctx->PadsVirt, padOff, pad);

    ctrl = MmioRead32(Ctx->GpioVirt, ctrlOff);
    ctrl &= ~(RP1_CTRL_FUNCSEL_MASK | RP1_CTRL_OUTOVER_MASK | RP1_CTRL_OEOVER_MASK);
    if (FuncSel >= 9UL) {
        ctrl |= RP1_GPIO_FSEL_NONE | (RP1_OEOVER_DISABLE << RP1_CTRL_OEOVER_LSB);
    } else {
        ctrl |= (FuncSel & RP1_CTRL_FUNCSEL_MASK) |
                (RP1_OVER_PERI << RP1_CTRL_OUTOVER_LSB) |
                (RP1_OVER_PERI << RP1_CTRL_OEOVER_LSB);
    }
    MmioWrite32(Ctx->GpioVirt, ctrlOff, ctrl);
}

static VOID
Rp1HwSetDirection(_In_ PRP1_GPIO_CONTEXT Ctx, _In_ ULONG Pin, _In_ BOOLEAN IsOutput)
{
    const RP1_HW_BANK_DESC *bank;
    ULONG off;

    if (!Rp1LookupPin(Pin, &bank, &off)) {
        return;
    }
    MmioWrite32(
        Ctx->RioVirt,
        bank->RioOff + RP1_RIO_OE_OFF + (IsOutput ? RP1_BANK_SET_OFF : RP1_BANK_CLR_OFF),
        (1UL << off)
    );
}

static VOID
Rp1HwSetLevel(_In_ PRP1_GPIO_CONTEXT Ctx, _In_ ULONG Pin, _In_ BOOLEAN High)
{
    const RP1_HW_BANK_DESC *bank;
    ULONG off;

    if (!Rp1LookupPin(Pin, &bank, &off)) {
        return;
    }
    MmioWrite32(
        Ctx->RioVirt,
        bank->RioOff + RP1_RIO_OUT_OFF + (High ? RP1_BANK_SET_OFF : RP1_BANK_CLR_OFF),
        (1UL << off)
    );
}

static BOOLEAN
Rp1HwGetLevel(_In_ PRP1_GPIO_CONTEXT Ctx, _In_ ULONG Pin)
{
    const RP1_HW_BANK_DESC *bank;
    ULONG off, val;

    if (!Rp1LookupPin(Pin, &bank, &off)) {
        return FALSE;
    }
    val = MmioRead32(Ctx->RioVirt, bank->RioOff + RP1_RIO_IN_OFF);
    return ((val & (1UL << off)) != 0) ? TRUE : FALSE;
}

static VOID
Rp1HwSetPull(_In_ PRP1_GPIO_CONTEXT Ctx, _In_ ULONG Pin, _In_ ULONG PullMode)
{
    const RP1_HW_BANK_DESC *bank;
    ULONG off, padOff, pad;

    if (!Rp1LookupPin(Pin, &bank, &off)) {
        return;
    }
    padOff = bank->PadsOff + (off * 4UL);
    pad = MmioRead32(Ctx->PadsVirt, padOff);
    pad = (pad & ~RP1_PAD_PULL_MASK) | ((PullMode & 0x3UL) << RP1_PAD_PULL_LSB);
    MmioWrite32(Ctx->PadsVirt, padOff, pad);
}

static VOID
Rp1HwSetDrive(_In_ PRP1_GPIO_CONTEXT Ctx, _In_ ULONG Pin, _In_ ULONG DriveMa)
{
    const RP1_HW_BANK_DESC *bank;
    ULONG off, padOff, pad, enc;

    if (!Rp1LookupPin(Pin, &bank, &off)) {
        return;
    }
    if (DriveMa >= 12UL) {
        enc = 3UL;
    } else if (DriveMa >= 8UL) {
        enc = 2UL;
    } else if (DriveMa >= 4UL) {
        enc = 1UL;
    } else {
        enc = 0UL;
    }
    padOff = bank->PadsOff + (off * 4UL);
    pad = MmioRead32(Ctx->PadsVirt, padOff);
    pad = (pad & ~RP1_PAD_DRIVE_MASK) | (enc << RP1_PAD_DRIVE_LSB);
    MmioWrite32(Ctx->PadsVirt, padOff, pad);
}

/* Kernel Bus Interface Callbacks */
_IRQL_requires_max_(DISPATCH_LEVEL)
static NTSTATUS
Rp1BusConfigurePin(
    _In_ PVOID Context,
    _In_ const RP1_GPIO_PIN_CONFIG *Config
)
{
    PRP1_GPIO_CONTEXT ctx = (PRP1_GPIO_CONTEXT)Context;
    KIRQL oldIrql;

    if (ctx == NULL || Config == NULL || Config->Pin >= RP1_NUM_GPIOS) {
        return STATUS_INVALID_PARAMETER;
    }

    KeAcquireSpinLock(&ctx->HwLock, &oldIrql);
    if (ctx->GpioVirt == NULL || ctx->RioVirt == NULL || ctx->PadsVirt == NULL) {
        KeReleaseSpinLock(&ctx->HwLock, oldIrql);
        return STATUS_DEVICE_NOT_READY;
    }
    if ((Config->Flags & RP1_GPIO_SET_FLAG_PULL) != 0) {
        Rp1HwSetPull(ctx, Config->Pin, Config->Pull);
    }
    if ((Config->Flags & RP1_GPIO_SET_FLAG_DRIVE) != 0) {
        Rp1HwSetDrive(ctx, Config->Pin, Config->DriveMa);
    }
    if ((Config->Flags & RP1_GPIO_SET_FLAG_LEVEL) != 0) {
        Rp1HwSetLevel(ctx, Config->Pin, Config->Level ? TRUE : FALSE);
    }
    if ((Config->Flags & RP1_GPIO_SET_FLAG_DIR) != 0) {
        Rp1HwSetDirection(ctx, Config->Pin, Config->IsOutput ? TRUE : FALSE);
    }
    if ((Config->Flags & RP1_GPIO_SET_FLAG_FSEL) != 0) {
        Rp1HwSetFuncSel(ctx, Config->Pin, Config->FuncSel);
    }
    KeReleaseSpinLock(&ctx->HwLock, oldIrql);
    return STATUS_SUCCESS;
}

_IRQL_requires_max_(HIGH_LEVEL)
static NTSTATUS
Rp1BusSetLevel(
    _In_ PVOID Context,
    _In_ ULONG Pin,
    _In_ BOOLEAN High
)
{
    PRP1_GPIO_CONTEXT ctx = (PRP1_GPIO_CONTEXT)Context;
    if (ctx == NULL || ctx->RioVirt == NULL || Pin >= RP1_NUM_GPIOS) {
        return STATUS_INVALID_PARAMETER;
    }
    Rp1HwSetLevel(ctx, Pin, High);
    return STATUS_SUCCESS;
}

_IRQL_requires_max_(HIGH_LEVEL)
static NTSTATUS
Rp1BusGetLevel(
    _In_ PVOID Context,
    _In_ ULONG Pin,
    _Out_ PBOOLEAN High
)
{
    PRP1_GPIO_CONTEXT ctx = (PRP1_GPIO_CONTEXT)Context;
    if (ctx == NULL || High == NULL || ctx->RioVirt == NULL || Pin >= RP1_NUM_GPIOS) {
        return STATUS_INVALID_PARAMETER;
    }
    *High = Rp1HwGetLevel(ctx, Pin);
    return STATUS_SUCCESS;
}

_IRQL_requires_max_(DISPATCH_LEVEL)
static NTSTATUS
Rp1UserConfigurePin(
    _In_ PRP1_GPIO_CONTEXT Ctx,
    _In_ const RP1_GPIO_PIN_CONFIG *Config
)
{
    KIRQL oldIrql;

    if (Ctx == NULL || Config == NULL || Config->Pin >= RP1_NUM_GPIOS) {
        return STATUS_INVALID_PARAMETER;
    }
    if ((Config->Flags & RP1_GPIO_SET_FLAGS_ALL) == 0UL ||
        (Config->Flags & ~RP1_GPIO_SET_FLAGS_ALL) != 0UL) {
        return STATUS_INVALID_PARAMETER;
    }
    if ((Config->Flags & RP1_GPIO_SET_FLAG_PULL) != 0UL &&
        Config->Pull > RP1_GPIO_PULL_UP) {
        return STATUS_INVALID_PARAMETER;
    }
    if ((Config->Flags & RP1_GPIO_SET_FLAG_FSEL) != 0UL &&
        Config->FuncSel > RP1_GPIO_FSEL_ALT8 &&
        Config->FuncSel != RP1_GPIO_FSEL_NONE) {
        return STATUS_INVALID_PARAMETER;
    }
    if (Config->Pin >= RP1_HEADER_GPIOS) {
        /* Banks 1 & 2 (GPIO 28..53) are internal motherboard traces (GbE reset, fan PWM, VBUS) */
        return STATUS_ACCESS_DENIED;
    }

    KeAcquireSpinLock(&Ctx->HwLock, &oldIrql);
    if (Ctx->GpioVirt == NULL || Ctx->RioVirt == NULL || Ctx->PadsVirt == NULL) {
        KeReleaseSpinLock(&Ctx->HwLock, oldIrql);
        return STATUS_DEVICE_NOT_READY;
    }
    if (((Ctx->GpioClxIoMask | Ctx->GpioClxIrqMask) & (1UL << Config->Pin)) != 0UL) {
        KeReleaseSpinLock(&Ctx->HwLock, oldIrql);
        return STATUS_SHARING_VIOLATION;
    }
    if (Ctx->PinBusRefCount[Config->Pin] > 0UL) {
        if ((Config->Flags & (RP1_GPIO_SET_FLAG_DIR | RP1_GPIO_SET_FLAG_LEVEL)) != 0UL ||
            ((Config->Flags & RP1_GPIO_SET_FLAG_FSEL) != 0UL &&
             Config->FuncSel != Ctx->PinBusFuncSel[Config->Pin])) {
            KeReleaseSpinLock(&Ctx->HwLock, oldIrql);
            return STATUS_SHARING_VIOLATION;
        }
    }

    if ((Config->Flags & RP1_GPIO_SET_FLAG_PULL) != 0) {
        Rp1HwSetPull(Ctx, Config->Pin, Config->Pull);
    }
    if ((Config->Flags & RP1_GPIO_SET_FLAG_DRIVE) != 0) {
        Rp1HwSetDrive(Ctx, Config->Pin, Config->DriveMa);
    }
    if ((Config->Flags & RP1_GPIO_SET_FLAG_LEVEL) != 0) {
        Rp1HwSetLevel(Ctx, Config->Pin, Config->Level ? TRUE : FALSE);
    }
    if ((Config->Flags & RP1_GPIO_SET_FLAG_DIR) != 0) {
        Rp1HwSetDirection(Ctx, Config->Pin, Config->IsOutput ? TRUE : FALSE);
    }
    if ((Config->Flags & RP1_GPIO_SET_FLAG_FSEL) != 0) {
        Rp1HwSetFuncSel(Ctx, Config->Pin, Config->FuncSel);
    }
    KeReleaseSpinLock(&Ctx->HwLock, oldIrql);
    return STATUS_SUCCESS;
}

_IRQL_requires_max_(DISPATCH_LEVEL)
static NTSTATUS
Rp1PinmuxClaimPins(
    _In_ PVOID Context,
    _In_ ULONG OwnerTag,
    _In_reads_(PinCount) const RP1_PINMUX_PIN_DESC *Pins,
    _In_ ULONG PinCount
)
{
    PRP1_GPIO_FDO_EXT ext = (PRP1_GPIO_FDO_EXT)Context;
    PRP1_GPIO_CONTEXT ctx;
    KIRQL oldIrql;

    if (ext == NULL || ext->ActiveCtx == NULL) {
        return STATUS_DEVICE_NOT_READY;
    }
    ctx = ext->ActiveCtx;
    if (ctx->GpioVirt == NULL || ctx->RioVirt == NULL || ctx->PadsVirt == NULL) {
        return STATUS_DEVICE_NOT_READY;
    }
    if (OwnerTag == RP1_PIN_OWNER_NONE || (PinCount > 0UL && Pins == NULL)) {
        return STATUS_INVALID_PARAMETER;
    }
    if (PinCount == 0UL) {
        return STATUS_SUCCESS;
    }

    KeAcquireSpinLock(&ctx->HwLock, &oldIrql);
    for (ULONG i = 0; i < PinCount; i++) {
        ULONG pin = Pins[i].Pin;
        if (pin >= RP1_NUM_GPIOS) {
            KeReleaseSpinLock(&ctx->HwLock, oldIrql);
            return STATUS_INVALID_PARAMETER;
        }
        if (pin >= RP1_HEADER_GPIOS) {
            KeReleaseSpinLock(&ctx->HwLock, oldIrql);
            return STATUS_ACCESS_DENIED;
        }
        if (((ctx->GpioClxIoMask | ctx->GpioClxIrqMask) & (1UL << pin)) != 0UL) {
            KeReleaseSpinLock(&ctx->HwLock, oldIrql);
            return STATUS_SHARING_VIOLATION;
        }
        if (ctx->PinBusRefCount[pin] > 0UL &&
            (ctx->PinBusOwner[pin] != OwnerTag || ctx->PinBusFuncSel[pin] != Pins[i].FuncSel)) {
            KeReleaseSpinLock(&ctx->HwLock, oldIrql);
            return STATUS_SHARING_VIOLATION;
        }
    }

    for (ULONG i = 0; i < PinCount; i++) {
        ULONG pin = Pins[i].Pin;
        if (ctx->PinBusRefCount[pin] == 0UL) {
            ctx->PinBusOwner[pin]   = OwnerTag;
            ctx->PinBusFuncSel[pin] = Pins[i].FuncSel;
            Rp1HwSetDirection(ctx, pin, FALSE);
            Rp1HwSetPull(ctx, pin, Pins[i].Pull);
            Rp1HwSetFuncSel(ctx, pin, Pins[i].FuncSel);
        }
        ctx->PinBusRefCount[pin]++;
    }
    KeReleaseSpinLock(&ctx->HwLock, oldIrql);
    return STATUS_SUCCESS;
}

_IRQL_requires_max_(DISPATCH_LEVEL)
static VOID
Rp1PinmuxReleasePins(
    _In_ PVOID Context,
    _In_ ULONG OwnerTag,
    _In_reads_(PinCount) const ULONG *PinNumbers,
    _In_ ULONG PinCount
)
{
    PRP1_GPIO_FDO_EXT ext = (PRP1_GPIO_FDO_EXT)Context;
    PRP1_GPIO_CONTEXT ctx;
    KIRQL oldIrql;

    if (ext == NULL || ext->ActiveCtx == NULL || PinNumbers == NULL || PinCount == 0UL) {
        return;
    }
    ctx = ext->ActiveCtx;
    if (ctx->GpioVirt == NULL || ctx->RioVirt == NULL || ctx->PadsVirt == NULL) {
        return;
    }

    KeAcquireSpinLock(&ctx->HwLock, &oldIrql);
    for (ULONG i = 0; i < PinCount; i++) {
        ULONG pin = PinNumbers[i];
        if (pin < RP1_HEADER_GPIOS &&
            ctx->PinBusRefCount[pin] > 0UL &&
            ctx->PinBusOwner[pin] == OwnerTag) {
            ctx->PinBusRefCount[pin]--;
            if (ctx->PinBusRefCount[pin] == 0UL) {
                ctx->PinBusOwner[pin]   = RP1_PIN_OWNER_NONE;
                ctx->PinBusFuncSel[pin] = RP1_GPIO_FSEL_NONE;
                Rp1HwSetDirection(ctx, pin, FALSE);
                if (((ctx->GpioClxIoMask | ctx->GpioClxIrqMask) & (1UL << pin)) == 0UL) {
                    Rp1HwSetFuncSel(ctx, pin, RP1_GPIO_FSEL_NONE);
                }
            }
        }
    }
    KeReleaseSpinLock(&ctx->HwLock, oldIrql);
}

static VOID
Rp1ReadPinState(_In_ PRP1_GPIO_CONTEXT Ctx, _In_ ULONG Pin, _Out_ PRP1_GPIO_PIN_STATE Out)
{
    const RP1_HW_BANK_DESC *bank;
    ULONG off, ctrl, pad, rioOe, rioIn, drvBits;

    RtlZeroMemory(Out, sizeof(*Out));
    Out->Pin = Pin;
    if (!Rp1LookupPin(Pin, &bank, &off)) {
        return;
    }

    ctrl  = MmioRead32(Ctx->GpioVirt, bank->GpioBankOff + (off * 8UL) + RP1_GPIO_CTRL_OFF);
    pad   = MmioRead32(Ctx->PadsVirt, bank->PadsOff + (off * 4UL));
    rioOe = MmioRead32(Ctx->RioVirt, bank->RioOff + RP1_RIO_OE_OFF);
    rioIn = MmioRead32(Ctx->RioVirt, bank->RioOff + RP1_RIO_IN_OFF);

    Out->RawCtrl  = ctrl;
    Out->RawPad   = pad;
    Out->FuncSel  = ctrl & RP1_CTRL_FUNCSEL_MASK;
    Out->IsOutput = ((rioOe & (1UL << off)) != 0) ? 1UL : 0UL;
    Out->Level    = ((rioIn & (1UL << off)) != 0) ? 1UL : 0UL;
    Out->Pull     = (pad & RP1_PAD_PULL_MASK) >> RP1_PAD_PULL_LSB;

    drvBits = (pad & RP1_PAD_DRIVE_MASK) >> RP1_PAD_DRIVE_LSB;
    Out->DriveMa = (drvBits == 3UL) ? 12UL : (drvBits == 2UL) ? 8UL : (drvBits == 1UL) ? 4UL : 2UL;
}

/* Companion Control Device IOCTL Dispatcher (\\.\Rp1Gpio) */
_Use_decl_annotations_
VOID
Rp1GpioCtlEvtIoDeviceControl(
    WDFQUEUE Queue,
    WDFREQUEST Request,
    size_t OutputBufferLength,
    size_t InputBufferLength,
    ULONG IoControlCode
)
{
    UNREFERENCED_PARAMETER(Queue);
    UNREFERENCED_PARAMETER(OutputBufferLength);
    UNREFERENCED_PARAMETER(InputBufferLength);

    NTSTATUS status = STATUS_INVALID_DEVICE_REQUEST;
    ULONG_PTR bytesReturned = 0;
    WDFDEVICE ctlDev = WdfIoQueueGetDevice(Queue);
    PRP1_GPIO_CONTEXT ctx = Rp1GpioGetCtlCtx(ctlDev)->GpioCtx;

    if (ctx == NULL || ctx->GpioVirt == NULL || ctx->RioVirt == NULL || ctx->PadsVirt == NULL) {
        WdfRequestComplete(Request, STATUS_DEVICE_NOT_READY);
        return;
    }

    switch (IoControlCode) {
    case IOCTL_RP1_GPIO_GET_SUMMARY:
    {
        PRP1_GPIO_SUMMARY sum = NULL;
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(RP1_GPIO_SUMMARY), (PVOID *)&sum, NULL);
        if (NT_SUCCESS(status)) {
            RtlZeroMemory(sum, sizeof(*sum));
            sum->TotalPins = RP1_NUM_GPIOS;
            for (ULONG b = 0; b < RP1_NUM_HW_BANKS; b++) {
                ULONGLONG mask = ((1ULL << g_Rp1Banks[b].NumGpios) - 1ULL);
                ULONGLONG inV  = (ULONGLONG)MmioRead32(ctx->RioVirt, g_Rp1Banks[b].RioOff + RP1_RIO_IN_OFF) & mask;
                ULONGLONG outV = (ULONGLONG)MmioRead32(ctx->RioVirt, g_Rp1Banks[b].RioOff + RP1_RIO_OUT_OFF) & mask;
                ULONGLONG oeV  = (ULONGLONG)MmioRead32(ctx->RioVirt, g_Rp1Banks[b].RioOff + RP1_RIO_OE_OFF) & mask;
                sum->RioInMask  |= (inV  << g_Rp1Banks[b].MinGpio);
                sum->RioOutMask |= (outV << g_Rp1Banks[b].MinGpio);
                sum->RioOeMask  |= (oeV  << g_Rp1Banks[b].MinGpio);
            }
            /* GPIO 32 = Bank 1 offset 4 (Ethernet PHY reset) */
            sum->Gpio32Ctrl = MmioRead32(ctx->GpioVirt, g_Rp1Banks[1].GpioBankOff + (4UL * 8UL) + RP1_GPIO_CTRL_OFF);
            sum->Gpio32Pad  = MmioRead32(ctx->PadsVirt, g_Rp1Banks[1].PadsOff + (4UL * 4UL));
            /* GPIO 45 = Bank 2 offset 11 (PWM1_CHAN3 cooling fan) */
            sum->Gpio45Ctrl = MmioRead32(ctx->GpioVirt, g_Rp1Banks[2].GpioBankOff + (11UL * 8UL) + RP1_GPIO_CTRL_OFF);
            sum->Gpio45Pad  = MmioRead32(ctx->PadsVirt, g_Rp1Banks[2].PadsOff + (11UL * 4UL));
            bytesReturned = sizeof(RP1_GPIO_SUMMARY);
        }
        break;
    }

    case IOCTL_RP1_GPIO_GET_PIN:
    {
        PULONG pinIn = NULL;
        PRP1_GPIO_PIN_STATE stOut = NULL;
        status = WdfRequestRetrieveInputBuffer(Request, sizeof(ULONG), (PVOID *)&pinIn, NULL);
        if (NT_SUCCESS(status)) {
            ULONG pin = *pinIn;
            if (pin >= RP1_NUM_GPIOS) {
                status = STATUS_INVALID_PARAMETER;
            } else {
                status = WdfRequestRetrieveOutputBuffer(Request, sizeof(RP1_GPIO_PIN_STATE), (PVOID *)&stOut, NULL);
                if (NT_SUCCESS(status)) {
                    Rp1ReadPinState(ctx, pin, stOut);
                    bytesReturned = sizeof(RP1_GPIO_PIN_STATE);
                }
            }
        }
        break;
    }

    case IOCTL_RP1_GPIO_SET_PIN:
    {
        PRP1_GPIO_PIN_CONFIG cfg = NULL;
        status = WdfRequestRetrieveInputBuffer(Request, sizeof(RP1_GPIO_PIN_CONFIG), (PVOID *)&cfg, NULL);
        if (NT_SUCCESS(status)) {
            if (WdfRequestGetRequestorMode(Request) == KernelMode) {
                status = Rp1BusConfigurePin(ctx, cfg);
            } else {
                status = Rp1UserConfigurePin(ctx, cfg);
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

static VOID
Rp1CreateControlDevice(_In_ PRP1_GPIO_CONTEXT Ctx)
{
    NTSTATUS status;
    PWDFDEVICE_INIT ctlInit;
    UNICODE_STRING devName, symLink;
    WDFDEVICE ctlDev = NULL;
    WDF_OBJECT_ATTRIBUTES ctlAttrs;
    WDF_IO_QUEUE_CONFIG qCfg;
    WDFQUEUE queue;

    if (Ctx->ControlDevice != NULL) {
        return;
    }

    ctlInit = WdfControlDeviceInitAllocate(WdfDeviceGetDriver(Ctx->Device), &SDDL_DEVOBJ_SYS_ALL_ADM_ALL);
    if (ctlInit == NULL) {
        return;
    }

    WdfDeviceInitSetIoType(ctlInit, WdfDeviceIoBuffered);
    RtlInitUnicodeString(&devName, RP1_GPIO_CTL_DEVICE_NAME);
    status = WdfDeviceInitAssignName(ctlInit, &devName);
    if (!NT_SUCCESS(status)) {
        WdfDeviceInitFree(ctlInit);
        return;
    }

    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&ctlAttrs, RP1_GPIO_CTL_CONTEXT);
    status = WdfDeviceCreate(&ctlInit, &ctlAttrs, &ctlDev);
    if (!NT_SUCCESS(status)) {
        if (ctlInit != NULL) {
            WdfDeviceInitFree(ctlInit);
        }
        return;
    }

    Rp1GpioGetCtlCtx(ctlDev)->GpioCtx = Ctx;

    RtlInitUnicodeString(&symLink, RP1_GPIO_SYMLINK_KERNEL);
    status = WdfDeviceCreateSymbolicLink(ctlDev, &symLink);
    if (!NT_SUCCESS(status)) {
        WdfObjectDelete(ctlDev);
        return;
    }

    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&qCfg, WdfIoQueueDispatchSequential);
    qCfg.EvtIoDeviceControl = Rp1GpioCtlEvtIoDeviceControl;
    status = WdfIoQueueCreate(ctlDev, &qCfg, WDF_NO_OBJECT_ATTRIBUTES, &queue);
    if (!NT_SUCCESS(status)) {
        WdfObjectDelete(ctlDev);
        return;
    }

    WdfControlFinishInitializing(ctlDev);
    Ctx->ControlDevice = ctlDev;
    Ctx->ControlQueue  = queue;
}

_IRQL_requires_max_(DISPATCH_LEVEL)
static NTSTATUS
Rp1FdoConfigurePin(
    _In_ PVOID Context,
    _In_ const RP1_GPIO_PIN_CONFIG *Config
)
{
    PRP1_GPIO_FDO_EXT ext = (PRP1_GPIO_FDO_EXT)Context;
    if (ext == NULL || ext->ActiveCtx == NULL) {
        return STATUS_DEVICE_NOT_READY;
    }
    return Rp1BusConfigurePin(ext->ActiveCtx, Config);
}

static NTSTATUS
Rp1FdoSetLevel(
    _In_ PVOID Context,
    _In_ ULONG Pin,
    _In_ BOOLEAN High
)
{
    PRP1_GPIO_FDO_EXT ext = (PRP1_GPIO_FDO_EXT)Context;
    if (ext == NULL || ext->ActiveCtx == NULL) {
        return STATUS_DEVICE_NOT_READY;
    }
    return Rp1BusSetLevel(ext->ActiveCtx, Pin, High);
}

static NTSTATUS
Rp1FdoGetLevel(
    _In_ PVOID Context,
    _In_ ULONG Pin,
    _Out_ PBOOLEAN High
)
{
    PRP1_GPIO_FDO_EXT ext = (PRP1_GPIO_FDO_EXT)Context;
    if (ext == NULL || ext->ActiveCtx == NULL) {
        return STATUS_DEVICE_NOT_READY;
    }
    return Rp1BusGetLevel(ext->ActiveCtx, Pin, High);
}

static DRIVER_NOTIFICATION_CALLBACK_ROUTINE Rp1GpioCoreInterfaceNotification;

static EVT_WDF_IO_TARGET_QUERY_REMOVE Rp1GpioEvtCoreTargetQueryRemove;
static EVT_WDF_IO_TARGET_REMOVE_CANCELED Rp1GpioEvtCoreTargetRemoveCanceled;
static EVT_WDF_IO_TARGET_REMOVE_COMPLETE Rp1GpioEvtCoreTargetRemoveComplete;

static VOID
Rp1GpioDropCoreIf(_In_ PRP1_GPIO_CONTEXT Ctx)
{
    RP1_CORE_INTERFACE oldIf;
    BOOLEAN hadIf = FALSE;
    KIRQL oldIrql;

    RtlZeroMemory(&oldIf, sizeof(oldIf));
    KeAcquireSpinLock(&Ctx->CoreIfLock, &oldIrql);
    if (Ctx->HasCoreIf) {
        oldIf = Ctx->CoreIf;
        RtlZeroMemory(&Ctx->CoreIf, sizeof(Ctx->CoreIf));
        Ctx->HasCoreIf = FALSE;
        hadIf = TRUE;
    }
    KeReleaseSpinLock(&Ctx->CoreIfLock, oldIrql);

    if (hadIf && oldIf.InterfaceHeader.InterfaceDereference != NULL) {
        oldIf.InterfaceHeader.InterfaceDereference(oldIf.InterfaceHeader.Context);
    }
}

_Use_decl_annotations_
static NTSTATUS
Rp1GpioEvtCoreTargetQueryRemove(WDFIOTARGET IoTarget)
{
    PRP1_GPIO_CONTEXT ctx = Rp1GpioGetFdoExt(WdfIoTargetGetDevice(IoTarget))->ActiveCtx;
    if (ctx != NULL) {
        Rp1GpioDropCoreIf(ctx);
    }
    WdfIoTargetCloseForQueryRemove(IoTarget);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static VOID
Rp1GpioEvtCoreTargetRemoveCanceled(WDFIOTARGET IoTarget)
{
    PRP1_GPIO_CONTEXT ctx = Rp1GpioGetFdoExt(WdfIoTargetGetDevice(IoTarget))->ActiveCtx;
    WDF_IO_TARGET_OPEN_PARAMS openParams;
    RP1_CORE_INTERFACE tmpIf;
    KIRQL oldIrql;

    if (ctx == NULL) {
        return;
    }
    WDF_IO_TARGET_OPEN_PARAMS_INIT_REOPEN(&openParams);
    if (NT_SUCCESS(WdfIoTargetOpen(IoTarget, &openParams))) {
        RtlZeroMemory(&tmpIf, sizeof(tmpIf));
        if (NT_SUCCESS(WdfIoTargetQueryForInterface(
                IoTarget, &GUID_RP1_CORE_BUS_INTERFACE,
                (PINTERFACE)&tmpIf, sizeof(tmpIf), 1, NULL)) &&
            tmpIf.EnableInterrupt != NULL) {
            BOOLEAN installed = FALSE;
            KeAcquireSpinLock(&ctx->CoreIfLock, &oldIrql);
            if (!ctx->HasCoreIf) {
                ctx->CoreIf    = tmpIf;
                ctx->HasCoreIf = TRUE;
                installed      = TRUE;
            }
            KeReleaseSpinLock(&ctx->CoreIfLock, oldIrql);
            if (installed) {
                tmpIf.EnableInterrupt(tmpIf.InterfaceHeader.Context, RP1_VEC_IO_BANK0, TRUE, FALSE);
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
Rp1GpioEvtCoreTargetRemoveComplete(WDFIOTARGET IoTarget)
{
    PRP1_GPIO_CONTEXT ctx = Rp1GpioGetFdoExt(WdfIoTargetGetDevice(IoTarget))->ActiveCtx;
    if (ctx != NULL) {
        Rp1GpioDropCoreIf(ctx);
    }
    WdfIoTargetClose(IoTarget);
}

_Use_decl_annotations_
static NTSTATUS
Rp1GpioCoreInterfaceNotification(
    PVOID NotificationStructure,
    PVOID Context
)
{
    PDEVICE_INTERFACE_CHANGE_NOTIFICATION notif = (PDEVICE_INTERFACE_CHANGE_NOTIFICATION)NotificationStructure;
    PRP1_GPIO_CONTEXT ctx = (PRP1_GPIO_CONTEXT)Context;
    WDF_IO_TARGET_OPEN_PARAMS openParams;
    RP1_CORE_INTERFACE tmpIf;
    KIRQL oldIrql;
    BOOLEAN alreadyHas;
    NTSTATUS status;

    if (notif == NULL || ctx == NULL || ctx->Device == NULL) {
        return STATUS_SUCCESS;
    }
    if (IsEqualGUID(&notif->Event, &GUID_DEVICE_INTERFACE_REMOVAL)) {
        Rp1GpioDropCoreIf(ctx);
        if (ctx->CoreTarget != NULL) {
            WdfIoTargetClose(ctx->CoreTarget);
        }
        return STATUS_SUCCESS;
    }
    if (!IsEqualGUID(&notif->Event, &GUID_DEVICE_INTERFACE_ARRIVAL)) {
        return STATUS_SUCCESS;
    }

    KeAcquireSpinLock(&ctx->CoreIfLock, &oldIrql);
    alreadyHas = ctx->HasCoreIf;
    KeReleaseSpinLock(&ctx->CoreIfLock, oldIrql);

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
        openParams.EvtIoTargetQueryRemove = Rp1GpioEvtCoreTargetQueryRemove;
        openParams.EvtIoTargetRemoveCanceled = Rp1GpioEvtCoreTargetRemoveCanceled;
        openParams.EvtIoTargetRemoveComplete = Rp1GpioEvtCoreTargetRemoveComplete;

        status = WdfIoTargetOpen(ctx->CoreTarget, &openParams);
        if (!NT_SUCCESS(status)) {
            return STATUS_SUCCESS;
        }

        RtlZeroMemory(&tmpIf, sizeof(tmpIf));
        status = WdfIoTargetQueryForInterface(
            ctx->CoreTarget,
            &GUID_RP1_CORE_BUS_INTERFACE,
            (PINTERFACE)&tmpIf,
            sizeof(tmpIf),
            1,
            NULL
        );
        if (!NT_SUCCESS(status) || tmpIf.EnableInterrupt == NULL) {
            if (NT_SUCCESS(status) && tmpIf.InterfaceHeader.InterfaceDereference != NULL) {
                tmpIf.InterfaceHeader.InterfaceDereference(tmpIf.InterfaceHeader.Context);
            }
            WdfIoTargetClose(ctx->CoreTarget);
            return STATUS_SUCCESS;
        }

        {
            BOOLEAN installed = FALSE;
            KeAcquireSpinLock(&ctx->CoreIfLock, &oldIrql);
            if (!ctx->HasCoreIf) {
                ctx->CoreIf    = tmpIf;
                ctx->HasCoreIf = TRUE;
                installed      = TRUE;
            }
            KeReleaseSpinLock(&ctx->CoreIfLock, oldIrql);
            if (installed) {
                tmpIf.EnableInterrupt(tmpIf.InterfaceHeader.Context, RP1_VEC_IO_BANK0, TRUE, FALSE);
            } else if (tmpIf.InterfaceHeader.InterfaceDereference != NULL) {
                tmpIf.InterfaceHeader.InterfaceDereference(tmpIf.InterfaceHeader.Context);
            }
        }
    }
    return STATUS_SUCCESS;
}

static VOID
Rp1ConnectCoreAndEnableIrqs(_In_ PRP1_GPIO_CONTEXT Ctx)
{
    RP1_CORE_INTERFACE coreIf;
    BOOLEAN hasIf;
    KIRQL oldIrql;

    KeAcquireSpinLock(&Ctx->CoreIfLock, &oldIrql);
    hasIf  = Ctx->HasCoreIf;
    coreIf = Ctx->CoreIf;
    KeReleaseSpinLock(&Ctx->CoreIfLock, oldIrql);

    if (hasIf && coreIf.EnableInterrupt != NULL) {
        coreIf.EnableInterrupt(coreIf.InterfaceHeader.Context, RP1_VEC_IO_BANK0, TRUE, FALSE);
        return;
    }

    if (Ctx->CoreNotifyEntry == NULL) {
        (VOID)IoRegisterPlugPlayNotification(
            EventCategoryDeviceInterfaceChange,
            PNPNOTIFY_DEVICE_INTERFACE_INCLUDE_EXISTING_INTERFACES,
            (PVOID)&GUID_DEVINTERFACE_RP1_CORE,
            WdfDriverWdmGetDriverObject(WdfDeviceGetDriver(Ctx->Device)),
            Rp1GpioCoreInterfaceNotification,
            Ctx,
            &Ctx->CoreNotifyEntry
        );
    }
}

/* =========================================================================
 * GpioClx (msgpioclx.sys) Client Callbacks
 * ========================================================================= */

static NTSTATUS GPIO_EXPORT
Rp1GpioQueryControllerBasicInformation(
    _In_ PVOID Context,
    _Out_ PCLIENT_CONTROLLER_BASIC_INFORMATION Information
)
{
    UNREFERENCED_PARAMETER(Context);

    RtlZeroMemory(Information, sizeof(*Information));
    Information->Version = GPIO_CONTROLLER_BASIC_INFORMATION_VERSION;
    Information->Size = sizeof(CLIENT_CONTROLLER_BASIC_INFORMATION);
    Information->TotalPins = (USHORT)RP1_NUM_GPIOS;
    Information->NumberOfPinsPerBank = (UCHAR)RP1_NUM_GPIOS;
    Information->Flags.MemoryMappedController = 1;
    Information->Flags.FormatIoRequestsAsMasks = 1;
    Information->Flags.IndependentIoHwSupported = 1;
    Information->Flags.EmulateDebouncing = 1;
    Information->Flags.EmulateActiveBoth = 1;
    return STATUS_SUCCESS;
}

static NTSTATUS GPIO_EXPORT
Rp1GpioPrepareController(
    _In_ WDFDEVICE Device,
    _In_ PVOID Context,
    _In_ WDFCMRESLIST ResourcesRaw,
    _In_ WDFCMRESLIST ResourcesTranslated
)
{
    UNREFERENCED_PARAMETER(ResourcesRaw);

    PRP1_GPIO_CONTEXT ctx = (PRP1_GPIO_CONTEXT)Context;
    RtlZeroMemory(ctx, sizeof(*ctx));
    ctx->Device = Device;
    KeInitializeSpinLock(&ctx->HwLock);
    KeInitializeSpinLock(&ctx->CoreIfLock);

    ULONG memIdx = 0;
    ULONG count = WdfCmResourceListGetCount(ResourcesTranslated);
    for (ULONG i = 0; i < count; i++) {
        PCM_PARTIAL_RESOURCE_DESCRIPTOR desc = WdfCmResourceListGetDescriptor(ResourcesTranslated, i);
        if (desc != NULL && desc->Type == CmResourceTypeMemory) {
            if (memIdx < 3UL) {
                PVOID mapped = MmMapIoSpaceEx(desc->u.Memory.Start, desc->u.Memory.Length, PAGE_READWRITE | PAGE_NOCACHE);
                if (mapped == NULL) {
                    if (ctx->PadsVirt != NULL) { MmUnmapIoSpace(ctx->PadsVirt, ctx->PadsLen); ctx->PadsVirt = NULL; }
                    if (ctx->RioVirt  != NULL) { MmUnmapIoSpace(ctx->RioVirt,  ctx->RioLen);  ctx->RioVirt  = NULL; }
                    if (ctx->GpioVirt != NULL) { MmUnmapIoSpace(ctx->GpioVirt, ctx->GpioLen); ctx->GpioVirt = NULL; }
                    return STATUS_INSUFFICIENT_RESOURCES;
                }
                if (memIdx == 0) {
                    ctx->GpioVirt = mapped;
                    ctx->GpioLen  = desc->u.Memory.Length;
                } else if (memIdx == 1) {
                    ctx->RioVirt = mapped;
                    ctx->RioLen  = desc->u.Memory.Length;
                } else {
                    ctx->PadsVirt = mapped;
                    ctx->PadsLen  = desc->u.Memory.Length;
                }
            }
            memIdx++;
        }
    }

    if (ctx->GpioVirt == NULL || ctx->RioVirt == NULL || ctx->PadsVirt == NULL ||
        ctx->GpioLen < 0xC000 || ctx->RioLen < 0xC000 || ctx->PadsLen < 0xC000) {
        if (ctx->PadsVirt != NULL) { MmUnmapIoSpace(ctx->PadsVirt, ctx->PadsLen); ctx->PadsVirt = NULL; }
        if (ctx->RioVirt  != NULL) { MmUnmapIoSpace(ctx->RioVirt,  ctx->RioLen);  ctx->RioVirt  = NULL; }
        if (ctx->GpioVirt != NULL) { MmUnmapIoSpace(ctx->GpioVirt, ctx->GpioLen); ctx->GpioVirt = NULL; }
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    Rp1CreateControlDevice(ctx);
    {
        PRP1_GPIO_FDO_EXT ext = Rp1GpioGetFdoExt(Device);
        if (ext != NULL) {
            ext->ActiveCtx = ctx;
        }
        WdfDeviceSetDeviceInterfaceState(Device, &GUID_DEVINTERFACE_RP1_GPIO, NULL, TRUE);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS GPIO_EXPORT
Rp1GpioReleaseController(
    _In_ WDFDEVICE Device,
    _In_ PVOID Context
)
{
    PRP1_GPIO_CONTEXT ctx = (PRP1_GPIO_CONTEXT)Context;

    WdfDeviceSetDeviceInterfaceState(Device, &GUID_DEVINTERFACE_RP1_GPIO, NULL, FALSE);
    {
        PRP1_GPIO_FDO_EXT ext = Rp1GpioGetFdoExt(Device);
        if (ext != NULL) {
            ext->ActiveCtx = NULL;
        }
    }

    if (ctx->CoreNotifyEntry != NULL) {
        (VOID)IoUnregisterPlugPlayNotificationEx(ctx->CoreNotifyEntry);
        ctx->CoreNotifyEntry = NULL;
    }

    if (ctx->ControlDevice != NULL) {
        if (ctx->ControlQueue != NULL) {
            WdfIoQueuePurgeSynchronously(ctx->ControlQueue);
            ctx->ControlQueue = NULL;
        }
        Rp1GpioGetCtlCtx(ctx->ControlDevice)->GpioCtx = NULL;
        WdfObjectDelete(ctx->ControlDevice);
        ctx->ControlDevice = NULL;
    }

    {
        RP1_CORE_INTERFACE oldCoreIf;
        BOOLEAN hadCoreIf = FALSE;
        KIRQL oldIrql;

        RtlZeroMemory(&oldCoreIf, sizeof(oldCoreIf));
        KeAcquireSpinLock(&ctx->CoreIfLock, &oldIrql);
        if (ctx->HasCoreIf) {
            oldCoreIf      = ctx->CoreIf;
            RtlZeroMemory(&ctx->CoreIf, sizeof(ctx->CoreIf));
            ctx->HasCoreIf = FALSE;
            hadCoreIf      = TRUE;
        }
        KeReleaseSpinLock(&ctx->CoreIfLock, oldIrql);

        if (hadCoreIf) {
            if (oldCoreIf.EnableInterrupt != NULL) {
                oldCoreIf.EnableInterrupt(oldCoreIf.InterfaceHeader.Context, RP1_VEC_IO_BANK0, FALSE, FALSE);
            }
            if (oldCoreIf.InterfaceHeader.InterfaceDereference != NULL) {
                oldCoreIf.InterfaceHeader.InterfaceDereference(oldCoreIf.InterfaceHeader.Context);
            }
        }
    }

    if (ctx->CoreTarget != NULL) {
        WdfIoTargetClose(ctx->CoreTarget);
        WdfObjectDelete(ctx->CoreTarget);
        ctx->CoreTarget = NULL;
    }

    {
        KIRQL oldIrql;
        PVOID oldPads, oldRio, oldGpio;
        SIZE_T oldPadsLen, oldRioLen, oldGpioLen;

        KeAcquireSpinLock(&ctx->HwLock, &oldIrql);
        oldPads    = ctx->PadsVirt; oldPadsLen = ctx->PadsLen; ctx->PadsVirt = NULL; ctx->PadsLen = 0;
        oldRio     = ctx->RioVirt;  oldRioLen  = ctx->RioLen;  ctx->RioVirt  = NULL; ctx->RioLen  = 0;
        oldGpio    = ctx->GpioVirt; oldGpioLen = ctx->GpioLen; ctx->GpioVirt = NULL; ctx->GpioLen = 0;
        KeReleaseSpinLock(&ctx->HwLock, oldIrql);

        if (oldPads != NULL) { MmUnmapIoSpace(oldPads, oldPadsLen); }
        if (oldRio  != NULL) { MmUnmapIoSpace(oldRio,  oldRioLen); }
        if (oldGpio != NULL) { MmUnmapIoSpace(oldGpio, oldGpioLen); }
    }
    return STATUS_SUCCESS;
}

static NTSTATUS GPIO_EXPORT
Rp1GpioStartController(
    _In_ PVOID Context,
    _In_ BOOLEAN RestoreContext,
    _In_ WDF_POWER_DEVICE_STATE PreviousPowerState
)
{
    UNREFERENCED_PARAMETER(PreviousPowerState);
    PRP1_GPIO_CONTEXT ctx = (PRP1_GPIO_CONTEXT)Context;
    KIRQL oldIrql;

    KeAcquireSpinLock(&ctx->HwLock, &oldIrql);
    if (RestoreContext) {
        for (ULONG b = 0; b < RP1_NUM_HW_BANKS; b++) {
            MmioWrite32(ctx->RioVirt, g_Rp1Banks[b].RioOff + RP1_RIO_OUT_OFF, ctx->SavedRioOut[b]);
            MmioWrite32(ctx->RioVirt, g_Rp1Banks[b].RioOff + RP1_RIO_OE_OFF,  ctx->SavedRioOe[b]);
        }
        for (ULONG p = 0; p < RP1_NUM_GPIOS; p++) {
            const RP1_HW_BANK_DESC *bank;
            ULONG off;
            if (Rp1LookupPin(p, &bank, &off)) {
                MmioWrite32(ctx->PadsVirt, bank->PadsOff + (off * 4UL), ctx->SavedPad[p]);
                MmioWrite32(ctx->GpioVirt, bank->GpioBankOff + (off * 8UL) + RP1_GPIO_CTRL_OFF, ctx->SavedCtrl[p]);
            }
        }
    } else {
        /* Clear any stale PCIe GPIO interrupt enables prior to routing IO_BANK0 */
        for (ULONG b = 0; b < RP1_NUM_HW_BANKS; b++) {
            MmioWrite32(ctx->GpioVirt, g_Rp1Banks[b].InteOff + RP1_BANK_CLR_OFF, 0xFFFFFFFFUL);
        }
    }

    /*
     * Ensure GPIO 45 (Bank 2, offset 11) is muxed to FUNCSEL 0 (PWM1_CHAN3)
     * with pad output enabled so rp1pwm.sys drives the Pi 5 4-pin active cooler fan.
     */
    Rp1HwSetFuncSel(ctx, 45UL, RP1_GPIO_FSEL_ALT0);
    KeReleaseSpinLock(&ctx->HwLock, oldIrql);

    Rp1ConnectCoreAndEnableIrqs(ctx);
    return STATUS_SUCCESS;
}

static NTSTATUS GPIO_EXPORT
Rp1GpioStopController(
    _In_ PVOID Context,
    _In_ BOOLEAN SaveContext,
    _In_ WDF_POWER_DEVICE_STATE TargetState
)
{
    UNREFERENCED_PARAMETER(TargetState);
    PRP1_GPIO_CONTEXT ctx = (PRP1_GPIO_CONTEXT)Context;
    KIRQL oldIrql;

    if (SaveContext) {
        KeAcquireSpinLock(&ctx->HwLock, &oldIrql);
        for (ULONG b = 0; b < RP1_NUM_HW_BANKS; b++) {
            ctx->SavedRioOut[b] = MmioRead32(ctx->RioVirt, g_Rp1Banks[b].RioOff + RP1_RIO_OUT_OFF);
            ctx->SavedRioOe[b]  = MmioRead32(ctx->RioVirt, g_Rp1Banks[b].RioOff + RP1_RIO_OE_OFF);
        }
        for (ULONG p = 0; p < RP1_NUM_GPIOS; p++) {
            const RP1_HW_BANK_DESC *bank;
            ULONG off;
            if (Rp1LookupPin(p, &bank, &off)) {
                ctx->SavedPad[p]  = MmioRead32(ctx->PadsVirt, bank->PadsOff + (off * 4UL));
                ctx->SavedCtrl[p] = MmioRead32(ctx->GpioVirt, bank->GpioBankOff + (off * 8UL) + RP1_GPIO_CTRL_OFF);
            }
        }
        KeReleaseSpinLock(&ctx->HwLock, oldIrql);
    }
    return STATUS_SUCCESS;
}

static VOID
Rp1ProgramPinInterruptType(
    _In_ PRP1_GPIO_CONTEXT Ctx,
    _In_ const RP1_HW_BANK_DESC *Bank,
    _In_ ULONG Off,
    _In_ KINTERRUPT_MODE Mode,
    _In_ KINTERRUPT_POLARITY Polarity
)
{
    ULONG irqBits = 0;
    ULONG ctrlReg = Bank->GpioBankOff + (Off * 8UL) + RP1_GPIO_CTRL_OFF;

    if (Mode == Latched) {
        if (Polarity == InterruptRisingEdge) {
            irqBits = RP1_CTRL_IRQEN_RISING;
        } else if (Polarity == InterruptFallingEdge) {
            irqBits = RP1_CTRL_IRQEN_FALLING;
        } else {
            irqBits = RP1_CTRL_IRQEN_RISING | RP1_CTRL_IRQEN_FALLING;
        }
    } else {
        if (Polarity == InterruptActiveLow) {
            irqBits = RP1_CTRL_IRQEN_LOW;
        } else {
            irqBits = RP1_CTRL_IRQEN_HIGH;
        }
    }

    MmioWrite32(Ctx->GpioVirt, ctrlReg + RP1_BANK_CLR_OFF, RP1_CTRL_IRQEN_ALL_RAW);
    MmioWrite32(Ctx->GpioVirt, ctrlReg + RP1_BANK_SET_OFF, RP1_CTRL_IRQRESET);
    MmioWrite32(Ctx->GpioVirt, ctrlReg + RP1_BANK_SET_OFF, irqBits);
}

static NTSTATUS GPIO_EXPORT
Rp1GpioEnableInterrupt(
    _In_ PVOID Context,
    _In_ PGPIO_ENABLE_INTERRUPT_PARAMETERS Params
)
{
    PRP1_GPIO_CONTEXT ctx = (PRP1_GPIO_CONTEXT)Context;
    const RP1_HW_BANK_DESC *bank;
    ULONG off;
    KIRQL oldIrql;

    if (Params->BankId != 0 || !Rp1LookupPin(Params->PinNumber, &bank, &off)) {
        return STATUS_INVALID_PARAMETER;
    }
    if (Params->PinNumber >= RP1_HEADER_GPIOS) {
        return STATUS_ACCESS_DENIED;
    }

    KeAcquireSpinLock(&ctx->HwLock, &oldIrql);
    if (ctx->PinBusRefCount[Params->PinNumber] > 0UL) {
        KeReleaseSpinLock(&ctx->HwLock, oldIrql);
        return STATUS_SHARING_VIOLATION;
    }
    ctx->GpioClxIrqMask |= (1UL << Params->PinNumber);
    if (Params->PullConfiguration == GPIO_PIN_PULL_CONFIGURATION_PULLUP) {
        Rp1HwSetPull(ctx, Params->PinNumber, RP1_GPIO_PULL_UP);
    } else if (Params->PullConfiguration == GPIO_PIN_PULL_CONFIGURATION_PULLDOWN) {
        Rp1HwSetPull(ctx, Params->PinNumber, RP1_GPIO_PULL_DOWN);
    } else if (Params->PullConfiguration == GPIO_PIN_PULL_CONFIGURATION_NONE) {
        Rp1HwSetPull(ctx, Params->PinNumber, RP1_GPIO_PULL_NONE);
    }
    Rp1HwSetDirection(ctx, Params->PinNumber, FALSE);
    Rp1HwSetFuncSel(ctx, Params->PinNumber, RP1_GPIO_FSEL_GPIO);
    KeReleaseSpinLock(&ctx->HwLock, oldIrql);

    GPIO_CLX_AcquireInterruptLock(Context, 0);
    Rp1ProgramPinInterruptType(ctx, bank, off, Params->InterruptMode, Params->Polarity);
    MmioWrite32(ctx->GpioVirt, bank->InteOff + RP1_BANK_SET_OFF, (1UL << off));
    GPIO_CLX_ReleaseInterruptLock(Context, 0);

    return STATUS_SUCCESS;
}

static NTSTATUS GPIO_EXPORT
Rp1GpioDisableInterrupt(
    _In_ PVOID Context,
    _In_ PGPIO_DISABLE_INTERRUPT_PARAMETERS Params
)
{
    PRP1_GPIO_CONTEXT ctx = (PRP1_GPIO_CONTEXT)Context;
    const RP1_HW_BANK_DESC *bank;
    ULONG off, ctrlReg;
    KIRQL oldIrql;

    if (Params->BankId != 0 || !Rp1LookupPin(Params->PinNumber, &bank, &off)) {
        return STATUS_INVALID_PARAMETER;
    }

    ctrlReg = bank->GpioBankOff + (off * 8UL) + RP1_GPIO_CTRL_OFF;
    GPIO_CLX_AcquireInterruptLock(Context, 0);
    MmioWrite32(ctx->GpioVirt, bank->InteOff + RP1_BANK_CLR_OFF, (1UL << off));
    MmioWrite32(ctx->GpioVirt, ctrlReg + RP1_BANK_CLR_OFF, RP1_CTRL_IRQEN_ALL_RAW);
    MmioWrite32(ctx->GpioVirt, ctrlReg + RP1_BANK_SET_OFF, RP1_CTRL_IRQRESET);
    (VOID)MmioRead32(ctx->GpioVirt, bank->IntsOff);
    GPIO_CLX_ReleaseInterruptLock(Context, 0);

    KeAcquireSpinLock(&ctx->HwLock, &oldIrql);
    if (Params->PinNumber < RP1_HEADER_GPIOS) {
        ctx->GpioClxIrqMask &= ~(1UL << Params->PinNumber);
        if ((ctx->GpioClxIoMask & (1UL << Params->PinNumber)) == 0UL &&
            ctx->PinBusRefCount[Params->PinNumber] == 0UL) {
            Rp1HwSetFuncSel(ctx, Params->PinNumber, RP1_GPIO_FSEL_NONE);
        }
    }
    KeReleaseSpinLock(&ctx->HwLock, oldIrql);
    return STATUS_SUCCESS;
}

static NTSTATUS GPIO_EXPORT
Rp1GpioReconfigureInterrupt(
    _In_ PVOID Context,
    _In_ PGPIO_RECONFIGURE_INTERRUPTS_PARAMETERS Params
)
{
    PRP1_GPIO_CONTEXT ctx = (PRP1_GPIO_CONTEXT)Context;
    const RP1_HW_BANK_DESC *bank;
    ULONG off;

    if (Params->BankId != 0 || !Rp1LookupPin(Params->PinNumber, &bank, &off)) {
        return STATUS_INVALID_PARAMETER;
    }

    /* Invoked by GpioClx at DIRQL with bank interrupt lock already held */
    Rp1ProgramPinInterruptType(ctx, bank, off, Params->InterruptMode, Params->Polarity);
    return STATUS_SUCCESS;
}

static NTSTATUS GPIO_EXPORT
Rp1GpioMaskInterrupts(
    _In_ PVOID Context,
    _In_ PGPIO_MASK_INTERRUPT_PARAMETERS Params
)
{
    PRP1_GPIO_CONTEXT ctx = (PRP1_GPIO_CONTEXT)Context;
    BOOLEAN wroteAny = FALSE;

    if (Params->BankId != 0) {
        return STATUS_INVALID_PARAMETER;
    }

    Params->FailedMask = 0ULL;
    for (ULONG b = 0; b < RP1_NUM_HW_BANKS; b++) {
        ULONG bankMask = (ULONG)((Params->PinMask >> g_Rp1Banks[b].MinGpio) &
                                 ((1ULL << g_Rp1Banks[b].NumGpios) - 1ULL));
        if (bankMask != 0) {
            MmioWrite32(ctx->GpioVirt, g_Rp1Banks[b].InteOff + RP1_BANK_CLR_OFF, bankMask);
            wroteAny = TRUE;
        }
    }
    if (wroteAny) {
        /* Flush posted PCIe writes across BCM2712->RP1 link before ISR return */
        (VOID)MmioRead32(ctx->GpioVirt, g_Rp1Banks[0].IntsOff);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS GPIO_EXPORT
Rp1GpioUnmaskInterrupt(
    _In_ PVOID Context,
    _In_ PGPIO_ENABLE_INTERRUPT_PARAMETERS Params
)
{
    PRP1_GPIO_CONTEXT ctx = (PRP1_GPIO_CONTEXT)Context;
    const RP1_HW_BANK_DESC *bank;
    ULONG off;

    if (Params->BankId != 0 || !Rp1LookupPin(Params->PinNumber, &bank, &off)) {
        return STATUS_INVALID_PARAMETER;
    }

    MmioWrite32(ctx->GpioVirt, bank->InteOff + RP1_BANK_SET_OFF, (1UL << off));
    return STATUS_SUCCESS;
}

static NTSTATUS GPIO_EXPORT
Rp1GpioQueryActiveInterrupts(
    _In_ PVOID Context,
    _In_ PGPIO_QUERY_ACTIVE_INTERRUPTS_PARAMETERS Params
)
{
    PRP1_GPIO_CONTEXT ctx = (PRP1_GPIO_CONTEXT)Context;
    ULONG64 active = 0ULL;

    if (Params->BankId != 0) {
        return STATUS_INVALID_PARAMETER;
    }

    for (ULONG b = 0; b < RP1_NUM_HW_BANKS; b++) {
        ULONG ints = MmioRead32(ctx->GpioVirt, g_Rp1Banks[b].IntsOff);
        ints &= ((1UL << g_Rp1Banks[b].NumGpios) - 1UL);
        active |= ((ULONG64)ints << g_Rp1Banks[b].MinGpio);
    }

    Params->ActiveMask = active & Params->EnabledMask;
    return STATUS_SUCCESS;
}

static NTSTATUS GPIO_EXPORT
Rp1GpioClearActiveInterrupts(
    _In_ PVOID Context,
    _In_ PGPIO_CLEAR_ACTIVE_INTERRUPTS_PARAMETERS Params
)
{
    PRP1_GPIO_CONTEXT ctx = (PRP1_GPIO_CONTEXT)Context;

    if (Params->BankId != 0) {
        return STATUS_INVALID_PARAMETER;
    }

    Params->FailedClearMask = 0ULL;
    BOOLEAN wroteAny = FALSE;
    for (ULONG p = 0; p < RP1_NUM_GPIOS; p++) {
        if ((Params->ClearActiveMask & (1ULL << p)) != 0) {
            const RP1_HW_BANK_DESC *bank;
            ULONG off;
            if (Rp1LookupPin(p, &bank, &off)) {
                ULONG ctrlReg = bank->GpioBankOff + (off * 8UL) + RP1_GPIO_CTRL_OFF;
                MmioWrite32(ctx->GpioVirt, ctrlReg + RP1_BANK_SET_OFF, RP1_CTRL_IRQRESET);
                wroteAny = TRUE;
            }
        }
    }
    if (wroteAny) {
        (VOID)MmioRead32(ctx->GpioVirt, g_Rp1Banks[0].IntsOff);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS GPIO_EXPORT
Rp1GpioQueryEnabledInterrupts(
    _In_ PVOID Context,
    _In_ PGPIO_QUERY_ENABLED_INTERRUPTS_PARAMETERS Params
)
{
    PRP1_GPIO_CONTEXT ctx = (PRP1_GPIO_CONTEXT)Context;
    ULONG64 enabled = 0ULL;

    if (Params->BankId != 0) {
        return STATUS_INVALID_PARAMETER;
    }

    for (ULONG b = 0; b < RP1_NUM_HW_BANKS; b++) {
        ULONG inte = MmioRead32(ctx->GpioVirt, g_Rp1Banks[b].InteOff);
        inte &= ((1UL << g_Rp1Banks[b].NumGpios) - 1UL);
        enabled |= ((ULONG64)inte << g_Rp1Banks[b].MinGpio);
    }

    Params->EnabledMask = enabled;
    return STATUS_SUCCESS;
}

static NTSTATUS GPIO_EXPORT
Rp1GpioConnectIoPins(
    _In_ PVOID Context,
    _In_ PGPIO_CONNECT_IO_PINS_PARAMETERS Params
)
{
    PRP1_GPIO_CONTEXT ctx = (PRP1_GPIO_CONTEXT)Context;
    KIRQL oldIrql;

    if (Params->BankId != 0) {
        return STATUS_INVALID_PARAMETER;
    }

    KeAcquireSpinLock(&ctx->HwLock, &oldIrql);
    for (USHORT i = 0; i < Params->PinCount; i++) {
        ULONG pin = Params->PinNumberTable[i];
        if (pin >= RP1_NUM_GPIOS) {
            KeReleaseSpinLock(&ctx->HwLock, oldIrql);
            return STATUS_INVALID_PARAMETER;
        }
        if (pin >= RP1_HEADER_GPIOS) {
            KeReleaseSpinLock(&ctx->HwLock, oldIrql);
            return STATUS_ACCESS_DENIED;
        }
        if (ctx->PinBusRefCount[pin] > 0UL) {
            KeReleaseSpinLock(&ctx->HwLock, oldIrql);
            return STATUS_SHARING_VIOLATION;
        }
    }

    for (USHORT i = 0; i < Params->PinCount; i++) {
        ULONG pin = Params->PinNumberTable[i];
        ctx->GpioClxIoMask |= (1UL << pin);
        if (Params->PullConfiguration == GPIO_PIN_PULL_CONFIGURATION_PULLUP) {
            Rp1HwSetPull(ctx, pin, RP1_GPIO_PULL_UP);
        } else if (Params->PullConfiguration == GPIO_PIN_PULL_CONFIGURATION_PULLDOWN) {
            Rp1HwSetPull(ctx, pin, RP1_GPIO_PULL_DOWN);
        } else if (Params->PullConfiguration == GPIO_PIN_PULL_CONFIGURATION_NONE) {
            Rp1HwSetPull(ctx, pin, RP1_GPIO_PULL_NONE);
        }
        if (Params->DriveStrength != 0) {
            Rp1HwSetDrive(ctx, pin, (ULONG)(Params->DriveStrength / 100U));
        }
        Rp1HwSetDirection(ctx, pin, (Params->ConnectMode == ConnectModeOutput) ? TRUE : FALSE);
        Rp1HwSetFuncSel(ctx, pin, RP1_GPIO_FSEL_GPIO);
    }
    KeReleaseSpinLock(&ctx->HwLock, oldIrql);
    return STATUS_SUCCESS;
}

static NTSTATUS GPIO_EXPORT
Rp1GpioDisconnectIoPins(
    _In_ PVOID Context,
    _In_ PGPIO_DISCONNECT_IO_PINS_PARAMETERS Params
)
{
    PRP1_GPIO_CONTEXT ctx = (PRP1_GPIO_CONTEXT)Context;
    KIRQL oldIrql;

    if (Params->BankId != 0) {
        return STATUS_INVALID_PARAMETER;
    }

    KeAcquireSpinLock(&ctx->HwLock, &oldIrql);
    for (ULONG i = 0; i < Params->PinCount; i++) {
        ULONG pin = Params->PinNumberTable[i];
        if (pin < RP1_HEADER_GPIOS) {
            ctx->GpioClxIoMask &= ~(1UL << pin);
            if (Params->DisconnectFlags.PreserveConfiguration == 0) {
                Rp1HwSetDirection(ctx, pin, FALSE);
                if ((ctx->GpioClxIrqMask & (1UL << pin)) == 0UL &&
                    ctx->PinBusRefCount[pin] == 0UL) {
                    Rp1HwSetFuncSel(ctx, pin, RP1_GPIO_FSEL_NONE);
                }
            }
        }
    }
    KeReleaseSpinLock(&ctx->HwLock, oldIrql);
    return STATUS_SUCCESS;
}

static NTSTATUS GPIO_EXPORT
Rp1GpioReadPinsUsingMask(
    _In_ PVOID Context,
    _In_ PGPIO_READ_PINS_MASK_PARAMETERS Params
)
{
    PRP1_GPIO_CONTEXT ctx = (PRP1_GPIO_CONTEXT)Context;
    ULONG64 val = 0ULL;

    if (Params->BankId != 0 || Params->PinValues == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    for (ULONG b = 0; b < RP1_NUM_HW_BANKS; b++) {
        ULONG regOff = Params->Flags.WriteConfiguredPins ? RP1_RIO_OUT_OFF : RP1_RIO_IN_OFF;
        ULONG raw = MmioRead32(ctx->RioVirt, g_Rp1Banks[b].RioOff + regOff);
        raw &= ((1UL << g_Rp1Banks[b].NumGpios) - 1UL);
        val |= ((ULONG64)raw << g_Rp1Banks[b].MinGpio);
    }

    *Params->PinValues = val;
    return STATUS_SUCCESS;
}

static NTSTATUS GPIO_EXPORT
Rp1GpioWritePinsUsingMask(
    _In_ PVOID Context,
    _In_ PGPIO_WRITE_PINS_MASK_PARAMETERS Params
)
{
    PRP1_GPIO_CONTEXT ctx = (PRP1_GPIO_CONTEXT)Context;

    if (Params->BankId != 0) {
        return STATUS_INVALID_PARAMETER;
    }
    if (((Params->SetMask | Params->ClearMask) & ~RP1_HEADER_GPIO_MASK) != 0ULL) {
        return STATUS_ACCESS_DENIED;
    }

    for (ULONG b = 0; b < RP1_NUM_HW_BANKS; b++) {
        ULONG mask = (1UL << g_Rp1Banks[b].NumGpios) - 1UL;
        ULONG setB = (ULONG)((Params->SetMask   >> g_Rp1Banks[b].MinGpio) & mask);
        ULONG clrB = (ULONG)((Params->ClearMask >> g_Rp1Banks[b].MinGpio) & mask);
        if (setB != 0) {
            MmioWrite32(ctx->RioVirt, g_Rp1Banks[b].RioOff + RP1_RIO_OUT_OFF + RP1_BANK_SET_OFF, setB);
        }
        if (clrB != 0) {
            MmioWrite32(ctx->RioVirt, g_Rp1Banks[b].RioOff + RP1_RIO_OUT_OFF + RP1_BANK_CLR_OFF, clrB);
        }
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Rp1GpioEvtDeviceAdd(
    WDFDRIVER Driver,
    PWDFDEVICE_INIT DeviceInit
)
{
    NTSTATUS status;
    WDF_OBJECT_ATTRIBUTES fdoAttrs;
    WDFDEVICE device;

    status = GPIO_CLX_ProcessAddDevicePreDeviceCreate(Driver, DeviceInit, &fdoAttrs);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    status = WdfDeviceCreate(&DeviceInit, &fdoAttrs, &device);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    {
        WDF_OBJECT_ATTRIBUTES extAttrs;
        PRP1_GPIO_FDO_EXT ext = NULL;
        WDF_QUERY_INTERFACE_CONFIG qiConfig;
        RP1_GPIO_INTERFACE gpioIf;

        WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&extAttrs, RP1_GPIO_FDO_EXT);
        status = WdfObjectAllocateContext(device, &extAttrs, (PVOID *)&ext);
        if (!NT_SUCCESS(status)) {
            return status;
        }
        ext->ActiveCtx = NULL;

        RtlZeroMemory(&gpioIf, sizeof(gpioIf));
        gpioIf.InterfaceHeader.Size = sizeof(gpioIf);
        gpioIf.InterfaceHeader.Version = 1;
        gpioIf.InterfaceHeader.Context = ext;
        gpioIf.InterfaceHeader.InterfaceReference = WdfDeviceInterfaceReferenceNoOp;
        gpioIf.InterfaceHeader.InterfaceDereference = WdfDeviceInterfaceDereferenceNoOp;
        gpioIf.ConfigurePin = Rp1FdoConfigurePin;
        gpioIf.SetLevel     = Rp1FdoSetLevel;
        gpioIf.GetLevel     = Rp1FdoGetLevel;

        WDF_QUERY_INTERFACE_CONFIG_INIT(&qiConfig, (PINTERFACE)&gpioIf, &GUID_RP1_GPIO_BUS_INTERFACE, NULL);
        status = WdfDeviceAddQueryInterface(device, &qiConfig);
        if (!NT_SUCCESS(status)) {
            return status;
        }

        {
            WDF_QUERY_INTERFACE_CONFIG muxQiConfig;
            RP1_GPIO_PINMUX_INTERFACE muxIf;

            RtlZeroMemory(&muxIf, sizeof(muxIf));
            muxIf.InterfaceHeader.Size = sizeof(muxIf);
            muxIf.InterfaceHeader.Version = 1;
            muxIf.InterfaceHeader.Context = ext;
            muxIf.InterfaceHeader.InterfaceReference = WdfDeviceInterfaceReferenceNoOp;
            muxIf.InterfaceHeader.InterfaceDereference = WdfDeviceInterfaceDereferenceNoOp;
            muxIf.ClaimPins   = Rp1PinmuxClaimPins;
            muxIf.ReleasePins = Rp1PinmuxReleasePins;

            WDF_QUERY_INTERFACE_CONFIG_INIT(&muxQiConfig, (PINTERFACE)&muxIf, &GUID_RP1_GPIO_PINMUX_INTERFACE, NULL);
            status = WdfDeviceAddQueryInterface(device, &muxQiConfig);
            if (!NT_SUCCESS(status)) {
                return status;
            }
        }

        status = WdfDeviceCreateDeviceInterface(device, &GUID_DEVINTERFACE_RP1_GPIO, NULL);
        if (!NT_SUCCESS(status)) {
            return status;
        }
        WdfDeviceSetDeviceInterfaceStateEx(device, &GUID_DEVINTERFACE_RP1_GPIO, NULL, FALSE);
    }

    status = GPIO_CLX_ProcessAddDevicePostDeviceCreate(Driver, device);
    return status;
}

_Use_decl_annotations_
VOID
Rp1GpioEvtDriverUnload(
    WDFDRIVER Driver
)
{
    (VOID)GPIO_CLX_UnregisterClient(Driver);
}

_Use_decl_annotations_
NTSTATUS
DriverEntry(
    PDRIVER_OBJECT DriverObject,
    PUNICODE_STRING RegistryPath
)
{
    NTSTATUS status;
    WDF_DRIVER_CONFIG config;
    WDFDRIVER driver;
    GPIO_CLIENT_REGISTRATION_PACKET packet;

    WDF_DRIVER_CONFIG_INIT(&config, Rp1GpioEvtDeviceAdd);
    config.EvtDriverUnload = Rp1GpioEvtDriverUnload;

    status = WdfDriverCreate(DriverObject, RegistryPath, WDF_NO_OBJECT_ATTRIBUTES, &config, &driver);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    RtlZeroMemory(&packet, sizeof(packet));
    packet.Version = GPIO_CLIENT_VERSION;
    packet.Size = sizeof(GPIO_CLIENT_REGISTRATION_PACKET);
    packet.ControllerContextSize = sizeof(RP1_GPIO_CONTEXT);

    packet.CLIENT_PrepareController              = Rp1GpioPrepareController;
    packet.CLIENT_ReleaseController              = Rp1GpioReleaseController;
    packet.CLIENT_StartController                = Rp1GpioStartController;
    packet.CLIENT_StopController                 = Rp1GpioStopController;
    packet.CLIENT_QueryControllerBasicInformation = Rp1GpioQueryControllerBasicInformation;

    packet.CLIENT_EnableInterrupt                = Rp1GpioEnableInterrupt;
    packet.CLIENT_DisableInterrupt               = Rp1GpioDisableInterrupt;
    packet.CLIENT_UnmaskInterrupt                = Rp1GpioUnmaskInterrupt;
    packet.CLIENT_MaskInterrupts                 = Rp1GpioMaskInterrupts;
    packet.CLIENT_QueryActiveInterrupts          = Rp1GpioQueryActiveInterrupts;
    packet.CLIENT_ClearActiveInterrupts          = Rp1GpioClearActiveInterrupts;
    packet.CLIENT_ReconfigureInterrupt           = Rp1GpioReconfigureInterrupt;
    packet.CLIENT_QueryEnabledInterrupts         = Rp1GpioQueryEnabledInterrupts;

    packet.CLIENT_ConnectIoPins                  = Rp1GpioConnectIoPins;
    packet.CLIENT_DisconnectIoPins               = Rp1GpioDisconnectIoPins;
    packet.CLIENT_ReadGpioPinsUsingMask          = Rp1GpioReadPinsUsingMask;
    packet.CLIENT_WriteGpioPinsUsingMask         = Rp1GpioWritePinsUsingMask;

    status = GPIO_CLX_RegisterClient(driver, &packet, RegistryPath);
    return status;
}
