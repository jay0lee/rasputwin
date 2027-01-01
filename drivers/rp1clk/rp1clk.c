/*
 * RasPutWin - Raspberry Pi RP1 Clock & PLL Generator Driver (rp1clk.sys)
 *
 * Matches: ACPI\VEN_RP1B&DEV_0001, ACPI\RP1B0001
 * Configures RP1 PLLs and peripheral clocks (including 125 MHz RGMII Ethernet,
 * 50 MHz PTP TSU, 100 MHz AXI DMA, 50 MHz UART/SlowSys) and measures real
 * silicon frequencies using RP1's hardware Frequency Counter (FC0).
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 */

#include <ntddk.h>
#include <wdf.h>
#include <wdmsec.h>
#include <intrin.h>
#include "../include/rasputwin_hw.h"

#define RP1_XOSC_HZ                 50000000UL

/* Offsets within Window 0 (0x018000, len 0x14000) */
#define CLK_SYS_CTRL                0x00014UL
#define CLK_SYS_DIV_INT             0x00018UL
#define CLK_SLOW_SYS_CTRL           0x00024UL
#define CLK_SLOW_SYS_DIV_INT        0x00028UL
#define CLK_DMA_CTRL                0x00044UL
#define CLK_DMA_DIV_INT             0x00048UL
#define CLK_UART_CTRL               0x00054UL
#define CLK_UART_DIV_INT            0x00058UL
#define CLK_ETH_CTRL                0x00064UL
#define CLK_ETH_DIV_INT             0x00068UL
#define CLK_PWM0_CTRL               0x00074UL
#define CLK_PWM0_DIV_INT            0x00078UL
#define CLK_PWM1_CTRL               0x00084UL
#define CLK_PWM1_DIV_INT            0x00088UL
#define CLK_AUDIO_IN_CTRL           0x00094UL
#define CLK_AUDIO_IN_DIV_INT        0x00098UL
#define CLK_AUDIO_OUT_CTRL          0x000A4UL
#define CLK_AUDIO_OUT_DIV_INT       0x000A8UL
#define CLK_I2S_CTRL                0x000B4UL
#define CLK_I2S_DIV_INT             0x000B8UL
#define CLK_ETH_TSU_CTRL            0x00134UL
#define CLK_ETH_TSU_DIV_INT         0x00138UL
#define CLK_ADC_CTRL                0x00144UL
#define CLK_ADC_DIV_INT             0x00148UL
#define CLK_SDIO_TIMER_CTRL         0x00154UL
#define CLK_SDIO_TIMER_DIV_INT      0x00158UL
#define CLK_SDIO_ALT_SRC_CTRL       0x00164UL
#define CLK_SDIO_ALT_SRC_DIV_INT    0x00168UL

/* Hardware Frequency Counter FC0..FC7 */
#define FC0_REF_KHZ                 0x0021CUL
#define FC0_MIN_KHZ                 0x00220UL
#define FC0_MAX_KHZ                 0x00224UL
#define FC0_DELAY                   0x00228UL
#define FC0_INTERVAL                0x0022CUL
#define FC0_SRC                     0x00230UL
#define FC0_STATUS                  0x00234UL
#define FC0_RESULT                  0x00238UL
#define FC_STRIDE                   0x00020UL
#define FC_STATUS_DONE              (1UL << 4)
#define FC_STATUS_RUNNING           (1UL << 8)
#define FC_RESULT_FRAC_SHIFT        5UL
#define FC_NUM(idx, off)            (((idx) * 32UL) + (off))

/* PLL_SYS (0x08000) & PLL_AUDIO (0x0C000) */
#define PLL_SYS_FBDIV_INT           0x08008UL
#define PLL_SYS_FBDIV_FRAC          0x0800CUL
#define PLL_SYS_PRIM                0x08010UL
#define PLL_SYS_SEC                 0x08014UL

#define PLL_AUDIO_FBDIV_INT         0x0C008UL
#define PLL_AUDIO_FBDIV_FRAC        0x0C00CUL

#define PLL_PRIM_DIV1_SHIFT         16UL
#define PLL_PRIM_DIV1_MASK          0x00070000UL
#define PLL_PRIM_DIV2_SHIFT         12UL
#define PLL_PRIM_DIV2_MASK          0x00007000UL
#define PLL_PH_EN                   (1UL << 4)

#define PLL_SEC_DIV_SHIFT           8UL
#define PLL_SEC_DIV_MASK            0x00001F00UL
#define PLL_SEC_RST                 (1UL << 16)

#define CLK_CTRL_ENABLE             (1UL << 11)
#define CLK_CTRL_AUXSRC_MASK        0x000003E0UL
#define CLK_CTRL_AUXSRC_SHIFT       5UL

typedef struct _RP1_CLK_CONTEXT {
    PHYSICAL_ADDRESS ClkPhys;
    PVOID            ClkVirt;
    SIZE_T           ClkLength;
    WDFSPINLOCK      RegLock;
    WDFWAITLOCK      FcLock;
    RP1_CLK_SUMMARY  Summary;
} RP1_CLK_CONTEXT, *PRP1_CLK_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(RP1_CLK_CONTEXT, Rp1ClkGetContext);

DRIVER_INITIALIZE DriverEntry;
EVT_WDF_DRIVER_DEVICE_ADD Rp1ClkEvtDeviceAdd;
EVT_WDF_DEVICE_PREPARE_HARDWARE Rp1ClkEvtDevicePrepareHardware;
EVT_WDF_DEVICE_RELEASE_HARDWARE Rp1ClkEvtDeviceReleaseHardware;
EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL Rp1ClkEvtIoDeviceControl;

static __forceinline ULONG
ClkRead32(_In_ PRP1_CLK_CONTEXT Ctx, _In_ ULONG Offset)
{
    return READ_REGISTER_ULONG((volatile ULONG *)((PUCHAR)Ctx->ClkVirt + Offset));
}

static __forceinline VOID
ClkWrite32(_In_ PRP1_CLK_CONTEXT Ctx, _In_ ULONG Offset, _In_ ULONG Value)
{
    WRITE_REGISTER_ULONG((volatile ULONG *)((PUCHAR)Ctx->ClkVirt + Offset), Value);
}

static ULONG
Rp1ClkCalcPllCoreHz(_In_ PRP1_CLK_CONTEXT Ctx, _In_ ULONG FbIntOff, _In_ ULONG FbFracOff)
{
    ULONGLONG fbInt  = ClkRead32(Ctx, FbIntOff);
    ULONGLONG fbFrac = ClkRead32(Ctx, FbFracOff) & 0xFFFFFFULL;
    ULONGLONG rate   = ((ULONGLONG)RP1_XOSC_HZ * ((fbInt << 24) + fbFrac) + (1ULL << 23)) >> 24;
    return (ULONG)rate;
}

_IRQL_requires_(PASSIVE_LEVEL)
static ULONG
Rp1ClkMeasureKhzLocked(_In_ PRP1_CLK_CONTEXT Ctx, _In_ ULONG FcNum)
{
    ULONG fcIdx = FcNum / 32UL;
    ULONG fcSrc = FcNum % 32UL;
    ULONG baseOff;
    ULONG tries;
    ULONG rawRes = 0;
    BOOLEAN done = FALSE;

    if (Ctx->ClkVirt == NULL || fcSrc == 0 || fcIdx >= 8UL) {
        return 0;
    }

    baseOff = fcIdx * FC_STRIDE;
    for (tries = 0; tries < 80UL; tries++) {
        if ((ClkRead32(Ctx, baseOff + FC0_STATUS) & FC_STATUS_RUNNING) == 0) {
            break;
        }
        if (tries < 30UL) {
            KeStallExecutionProcessor(1);
        } else {
            LARGE_INTEGER delay;
            delay.QuadPart = -1000LL; /* 100 us */
            KeDelayExecutionThread(KernelMode, FALSE, &delay);
        }
    }
    if (tries >= 80UL) {
        return 0;
    }

    ClkWrite32(Ctx, baseOff + FC0_REF_KHZ, RP1_XOSC_HZ / 1000UL);
    ClkWrite32(Ctx, baseOff + FC0_MIN_KHZ, 0UL);
    ClkWrite32(Ctx, baseOff + FC0_MAX_KHZ, 0x01FFFFFFUL);
    ClkWrite32(Ctx, baseOff + FC0_INTERVAL, 8UL);
    ClkWrite32(Ctx, baseOff + FC0_DELAY, 7UL);
    ClkWrite32(Ctx, baseOff + FC0_SRC, fcSrc);
    __dsb(_ARM64_BARRIER_SY);

    for (tries = 0; tries < 80UL; tries++) {
        if ((ClkRead32(Ctx, baseOff + FC0_STATUS) & FC_STATUS_DONE) != 0) {
            done = TRUE;
            break;
        }
        if (tries < 30UL) {
            KeStallExecutionProcessor(1);
        } else {
            LARGE_INTEGER delay;
            delay.QuadPart = -1000LL; /* 100 us */
            KeDelayExecutionThread(KernelMode, FALSE, &delay);
        }
    }

    if (done) {
        rawRes = ClkRead32(Ctx, baseOff + FC0_RESULT);
    }

    ClkWrite32(Ctx, baseOff + FC0_SRC, 0UL);
    __dsb(_ARM64_BARRIER_SY);

    return done ? (rawRes >> FC_RESULT_FRAC_SHIFT) : 0UL;
}

static VOID
Rp1ClkConfigureAuxClock(
    _In_ PRP1_CLK_CONTEXT Ctx,
    _In_ ULONG CtrlReg,
    _In_ ULONG DivIntReg,
    _In_ ULONG AuxSrcIdx,
    _In_ ULONG DivInt
)
{
    ULONG targetDiv = (DivInt == 0UL) ? 1UL : DivInt;
    ULONG targetAux = (AuxSrcIdx << CLK_CTRL_AUXSRC_SHIFT) & CLK_CTRL_AUXSRC_MASK;
    ULONG ctrl;
    ULONG curDiv;

    WdfSpinLockAcquire(Ctx->RegLock);
    ctrl = ClkRead32(Ctx, CtrlReg);
    curDiv = ClkRead32(Ctx, DivIntReg);
    if ((ctrl & CLK_CTRL_ENABLE) != 0UL &&
        (ctrl & CLK_CTRL_AUXSRC_MASK) == targetAux &&
        curDiv == targetDiv) {
        WdfSpinLockRelease(Ctx->RegLock);
        return;
    }

    if ((ctrl & CLK_CTRL_ENABLE) != 0UL) {
        ClkWrite32(Ctx, CtrlReg, ctrl & ~CLK_CTRL_ENABLE);
        __dsb(_ARM64_BARRIER_SY);
        KeStallExecutionProcessor(2);
        ctrl &= ~CLK_CTRL_ENABLE;
    }

    ClkWrite32(Ctx, DivIntReg, targetDiv);
    ctrl = (ctrl & ~CLK_CTRL_AUXSRC_MASK) | targetAux | CLK_CTRL_ENABLE;
    ClkWrite32(Ctx, CtrlReg, ctrl);
    __dsb(_ARM64_BARRIER_SY);
    WdfSpinLockRelease(Ctx->RegLock);
}

static VOID
Rp1ClkInitializeDefaults(_In_ PRP1_CLK_CONTEXT Ctx)
{
    ULONG sec, prim;

    /* 1. Ensure PLL_SYS_PRI_PH (100 MHz APB phase clock) is enabled */
    WdfSpinLockAcquire(Ctx->RegLock);
    prim = ClkRead32(Ctx, PLL_SYS_PRIM);
    if ((prim & PLL_PH_EN) == 0) {
        ClkWrite32(Ctx, PLL_SYS_PRIM, prim | PLL_PH_EN);
    }

    /* 2. Configure PLL_SYS_SEC = 1000 MHz / 8 = 125 MHz (for Gigabit Ethernet RGMII).
     *    Only pulse PLL_SEC_RST if the divider isn't already 8, so live reloads
     *    don't glitch an active RP1 Gigabit Ethernet RGMII clock. */
    sec = ClkRead32(Ctx, PLL_SYS_SEC);
    if (((sec & PLL_SEC_DIV_MASK) >> PLL_SEC_DIV_SHIFT) != 8UL || (sec & PLL_SEC_RST) != 0UL) {
        sec = (sec & ~PLL_SEC_DIV_MASK) | (8UL << PLL_SEC_DIV_SHIFT) | PLL_SEC_RST;
        ClkWrite32(Ctx, PLL_SYS_SEC, sec);
        KeStallExecutionProcessor(2);
        sec &= ~PLL_SEC_RST;
        ClkWrite32(Ctx, PLL_SYS_SEC, sec);
        __dsb(_ARM64_BARRIER_SY);
    }
    WdfSpinLockRelease(Ctx->RegLock);

    /* 3. Enable CLK_SLOW_SYS = 50 MHz (XOSC / 1) for FC0 reference */
    WdfSpinLockAcquire(Ctx->RegLock);
    ClkWrite32(Ctx, CLK_SLOW_SYS_DIV_INT, 1UL);
    ClkWrite32(Ctx, CLK_SLOW_SYS_CTRL, ClkRead32(Ctx, CLK_SLOW_SYS_CTRL) | CLK_CTRL_ENABLE);
    WdfSpinLockRelease(Ctx->RegLock);

    /* 4. Enable CLK_ETH = 125 MHz (aux 0 = pll_sys_sec, div = 1) & CLK_ETH_TSU = 50 MHz (aux 0 = xosc, div = 1) */
    Rp1ClkConfigureAuxClock(Ctx, CLK_ETH_CTRL, CLK_ETH_DIV_INT, 0UL, 1UL);
    Rp1ClkConfigureAuxClock(Ctx, CLK_ETH_TSU_CTRL, CLK_ETH_TSU_DIV_INT, 0UL, 1UL);

    /* 5. Enable CLK_DMA = 100 MHz (aux 0 = pll_sys_pri_ph, div = 1) & CLK_UART = 50 MHz (aux 2 = xosc, div = 1) */
    Rp1ClkConfigureAuxClock(Ctx, CLK_DMA_CTRL, CLK_DMA_DIV_INT, 0UL, 1UL);
    if ((ClkRead32(Ctx, CLK_UART_CTRL) & CLK_CTRL_ENABLE) == 0) {
        Rp1ClkConfigureAuxClock(Ctx, CLK_UART_CTRL, CLK_UART_DIV_INT, 2UL, 1UL);
    }

    /* 6. Enable PWM0 & PWM1 clocks = 50 MHz (aux 2 = xosc, div = 1) */
    if ((ClkRead32(Ctx, CLK_PWM0_CTRL) & CLK_CTRL_ENABLE) == 0) {
        Rp1ClkConfigureAuxClock(Ctx, CLK_PWM0_CTRL, CLK_PWM0_DIV_INT, 2UL, 1UL);
    }
    if ((ClkRead32(Ctx, CLK_PWM1_CTRL) & CLK_CTRL_ENABLE) == 0) {
        Rp1ClkConfigureAuxClock(Ctx, CLK_PWM1_CTRL, CLK_PWM1_DIV_INT, 2UL, 1UL);
    }

    /* 7. Enable SDIO helper clocks (1 MHz timer & 200 MHz alt_src) and ADC clock (50 MHz XOSC / 1) */
    Rp1ClkConfigureAuxClock(Ctx, CLK_SDIO_TIMER_CTRL, CLK_SDIO_TIMER_DIV_INT, 0UL, 50UL);
    Rp1ClkConfigureAuxClock(Ctx, CLK_SDIO_ALT_SRC_CTRL, CLK_SDIO_ALT_SRC_DIV_INT, 0UL, 1UL);
    Rp1ClkConfigureAuxClock(Ctx, CLK_ADC_CTRL, CLK_ADC_DIV_INT, 0UL, 1UL);
}

_IRQL_requires_(PASSIVE_LEVEL)
static NTSTATUS
Rp1ClkRefreshSummary(_In_ PRP1_CLK_CONTEXT Ctx, _Out_ PRP1_CLK_SUMMARY Out)
{
    RP1_CLK_SUMMARY s;
    ULONG prim, div1, div2, secDiv;
    ULONG sysDiv, ethDiv, ethTsuDiv, dmaDiv, uartDiv;

    RtlZeroMemory(&s, sizeof(s));
    WdfWaitLockAcquire(Ctx->FcLock, NULL);
    if (Ctx->ClkVirt == NULL) {
        WdfWaitLockRelease(Ctx->FcLock);
        RtlZeroMemory(Out, sizeof(*Out));
        return STATUS_DEVICE_NOT_READY;
    }

    s.XoscHz         = RP1_XOSC_HZ;
    s.PllSysCoreHz   = Rp1ClkCalcPllCoreHz(Ctx, PLL_SYS_FBDIV_INT, PLL_SYS_FBDIV_FRAC);
    s.PllAudioCoreHz = Rp1ClkCalcPllCoreHz(Ctx, PLL_AUDIO_FBDIV_INT, PLL_AUDIO_FBDIV_FRAC);

    prim = ClkRead32(Ctx, PLL_SYS_PRIM);
    div1 = (prim & PLL_PRIM_DIV1_MASK) >> PLL_PRIM_DIV1_SHIFT;
    div2 = (prim & PLL_PRIM_DIV2_MASK) >> PLL_PRIM_DIV2_SHIFT;
    if (div1 != 0 && div2 != 0) {
        s.PllSysHz = s.PllSysCoreHz / (div1 * div2);
        s.PllSysPriPhHz = s.PllSysHz / 2UL;
    }

    secDiv = (ClkRead32(Ctx, PLL_SYS_SEC) & PLL_SEC_DIV_MASK) >> PLL_SEC_DIV_SHIFT;
    if (secDiv != 0) {
        s.PllSysSecHz = s.PllSysCoreHz / secDiv;
    }

    sysDiv    = ClkRead32(Ctx, CLK_SYS_DIV_INT);
    ethDiv    = ClkRead32(Ctx, CLK_ETH_DIV_INT);
    ethTsuDiv = ClkRead32(Ctx, CLK_ETH_TSU_DIV_INT);
    dmaDiv    = ClkRead32(Ctx, CLK_DMA_DIV_INT);
    uartDiv   = ClkRead32(Ctx, CLK_UART_DIV_INT);

    s.ClkSysHz     = (sysDiv != 0)    ? (s.PllSysHz / sysDiv)        : s.PllSysHz;
    s.ClkSlowSysHz = RP1_XOSC_HZ;
    s.ClkEthHz     = (ethDiv != 0)    ? (s.PllSysSecHz / ethDiv)     : s.PllSysSecHz;
    s.ClkEthTsuHz  = (ethTsuDiv != 0) ? (RP1_XOSC_HZ / ethTsuDiv)    : RP1_XOSC_HZ;
    s.ClkDmaHz     = (dmaDiv != 0)    ? (s.PllSysPriPhHz / dmaDiv)   : s.PllSysPriPhHz;
    s.ClkUartHz    = (uartDiv != 0)   ? (RP1_XOSC_HZ / uartDiv)      : RP1_XOSC_HZ;

    s.Fc0MeasuredClkSysKhz = Rp1ClkMeasureKhzLocked(Ctx, FC_NUM(0UL, 4UL));
    s.Fc0MeasuredClkEthKhz = Rp1ClkMeasureKhzLocked(Ctx, FC_NUM(4UL, 6UL));
    WdfWaitLockRelease(Ctx->FcLock);

    WdfSpinLockAcquire(Ctx->RegLock);
    Ctx->Summary = s;
    WdfSpinLockRelease(Ctx->RegLock);

    *Out = s;
    return STATUS_SUCCESS;
}

static BOOLEAN
Rp1ClkIdToCtrlReg(_In_ ULONG ClockId, _Out_ PULONG OutCtrlReg)
{
    switch (ClockId) {
    case RP1_CLK_ID_SYS:       *OutCtrlReg = CLK_SYS_CTRL; return TRUE;
    case RP1_CLK_ID_SLOW_SYS:  *OutCtrlReg = CLK_SLOW_SYS_CTRL; return TRUE;
    case RP1_CLK_ID_DMA:       *OutCtrlReg = CLK_DMA_CTRL; return TRUE;
    case RP1_CLK_ID_UART:      *OutCtrlReg = CLK_UART_CTRL; return TRUE;
    case RP1_CLK_ID_ETH:       *OutCtrlReg = CLK_ETH_CTRL; return TRUE;
    case RP1_CLK_ID_PWM0:      *OutCtrlReg = CLK_PWM0_CTRL; return TRUE;
    case RP1_CLK_ID_PWM1:      *OutCtrlReg = CLK_PWM1_CTRL; return TRUE;
    case RP1_CLK_ID_AUDIO_IN:  *OutCtrlReg = CLK_AUDIO_IN_CTRL; return TRUE;
    case RP1_CLK_ID_AUDIO_OUT: *OutCtrlReg = CLK_AUDIO_OUT_CTRL; return TRUE;
    case RP1_CLK_ID_I2S:       *OutCtrlReg = CLK_I2S_CTRL; return TRUE;
    case RP1_CLK_ID_ETH_TSU:   *OutCtrlReg = CLK_ETH_TSU_CTRL; return TRUE;
    case RP1_CLK_ID_ADC:       *OutCtrlReg = CLK_ADC_CTRL; return TRUE;
    default:                   *OutCtrlReg = 0; return FALSE;
    }
}

_IRQL_requires_max_(DISPATCH_LEVEL)
static NTSTATUS
Rp1ClkEnableClock(
    _In_ PVOID Context,
    _In_ ULONG ClockId,
    _In_ BOOLEAN Enable
)
{
    PRP1_CLK_CONTEXT ctx = (PRP1_CLK_CONTEXT)Context;
    ULONG ctrlReg = 0;
    ULONG val;

    if (ctx == NULL || !Rp1ClkIdToCtrlReg(ClockId, &ctrlReg)) {
        return STATUS_INVALID_PARAMETER;
    }

    /* Never gate off shared foundational RP1 southbridge fabric, FC0, or AXI DMA clocks */
    if (!Enable &&
        (ClockId == RP1_CLK_ID_SYS ||
         ClockId == RP1_CLK_ID_SLOW_SYS ||
         ClockId == RP1_CLK_ID_DMA)) {
        return STATUS_SUCCESS;
    }

    WdfSpinLockAcquire(ctx->RegLock);
    if (ctx->ClkVirt == NULL) {
        WdfSpinLockRelease(ctx->RegLock);
        return STATUS_DEVICE_NOT_READY;
    }
    if (Enable && ClkRead32(ctx, ctrlReg + 4UL) == 0UL) {
        ClkWrite32(ctx, ctrlReg + 4UL, 1UL);
    }
    val = ClkRead32(ctx, ctrlReg);
    if (Enable) {
        val |= CLK_CTRL_ENABLE;
    } else {
        val &= ~CLK_CTRL_ENABLE;
    }
    ClkWrite32(ctx, ctrlReg, val);
    __dsb(_ARM64_BARRIER_SY);
    WdfSpinLockRelease(ctx->RegLock);
    return STATUS_SUCCESS;
}

_IRQL_requires_max_(DISPATCH_LEVEL)
static ULONG
Rp1ClkGetClockRate(
    _In_ PVOID Context,
    _In_ ULONG ClockId
)
{
    PRP1_CLK_CONTEXT ctx = (PRP1_CLK_CONTEXT)Context;
    ULONG rate;

    if (ctx == NULL) {
        return 0;
    }

    WdfSpinLockAcquire(ctx->RegLock);
    switch (ClockId) {
    case RP1_CLK_ID_SYS:      rate = ctx->Summary.ClkSysHz; break;
    case RP1_CLK_ID_SLOW_SYS: rate = ctx->Summary.ClkSlowSysHz; break;
    case RP1_CLK_ID_DMA:      rate = ctx->Summary.ClkDmaHz; break;
    case RP1_CLK_ID_UART:     rate = ctx->Summary.ClkUartHz; break;
    case RP1_CLK_ID_ETH:      rate = ctx->Summary.ClkEthHz; break;
    case RP1_CLK_ID_ETH_TSU:  rate = ctx->Summary.ClkEthTsuHz; break;
    default:                  rate = RP1_XOSC_HZ; break;
    }
    WdfSpinLockRelease(ctx->RegLock);
    return rate;
}

_Use_decl_annotations_
NTSTATUS
Rp1ClkEvtDevicePrepareHardware(
    WDFDEVICE Device,
    WDFCMRESLIST ResourcesRaw,
    WDFCMRESLIST ResourcesTranslated
)
{
    UNREFERENCED_PARAMETER(ResourcesRaw);
    PRP1_CLK_CONTEXT ctx = Rp1ClkGetContext(Device);
    ULONG count = WdfCmResourceListGetCount(ResourcesTranslated);
    ULONG memIdx = 0;

    for (ULONG i = 0; i < count; i++) {
        PCM_PARTIAL_RESOURCE_DESCRIPTOR desc = WdfCmResourceListGetDescriptor(ResourcesTranslated, i);
        if (desc == NULL) {
            continue;
        }
        if (desc->Type == CmResourceTypeMemory) {
            if (memIdx == 0) {
                if (desc->u.Memory.Length < 0x10038UL) {
                    return STATUS_DEVICE_CONFIGURATION_ERROR;
                }
                ctx->ClkPhys   = desc->u.Memory.Start;
                ctx->ClkLength = desc->u.Memory.Length;
                ctx->ClkVirt   = MmMapIoSpaceEx(ctx->ClkPhys, ctx->ClkLength, PAGE_READWRITE | PAGE_NOCACHE);
                if (ctx->ClkVirt == NULL) {
                    return STATUS_INSUFFICIENT_RESOURCES;
                }
            }
            memIdx++;
        }
    }

    if (ctx->ClkVirt == NULL) {
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    Rp1ClkInitializeDefaults(ctx);

    RP1_CLK_SUMMARY sum;
    (VOID)Rp1ClkRefreshSummary(ctx, &sum);

    KdPrintEx((DPFLTR_IHVDRIVER_ID, DPFLTR_INFO_LEVEL,
        "RasPutWin rp1clk: Ready! PllSys=%uHz ClkSys=%uHz(FC0=%ukHz) ClkEth=%uHz(FC0=%ukHz)\n",
        sum.PllSysHz, sum.ClkSysHz, sum.Fc0MeasuredClkSysKhz, sum.ClkEthHz, sum.Fc0MeasuredClkEthKhz));

    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Rp1ClkEvtDeviceReleaseHardware(
    WDFDEVICE Device,
    WDFCMRESLIST ResourcesTranslated
)
{
    UNREFERENCED_PARAMETER(ResourcesTranslated);
    PRP1_CLK_CONTEXT ctx = Rp1ClkGetContext(Device);
    PVOID oldVirt = NULL;
    SIZE_T oldLen = 0;

    WdfWaitLockAcquire(ctx->FcLock, NULL);
    WdfSpinLockAcquire(ctx->RegLock);
    oldVirt = ctx->ClkVirt;
    oldLen  = ctx->ClkLength;
    ctx->ClkVirt   = NULL;
    ctx->ClkLength = 0;
    WdfSpinLockRelease(ctx->RegLock);
    WdfWaitLockRelease(ctx->FcLock);

    if (oldVirt != NULL) {
        MmUnmapIoSpace(oldVirt, oldLen);
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
VOID
Rp1ClkEvtIoDeviceControl(
    WDFQUEUE Queue,
    WDFREQUEST Request,
    size_t OutputBufferLength,
    size_t InputBufferLength,
    ULONG IoControlCode
)
{
    UNREFERENCED_PARAMETER(InputBufferLength);
    WDFDEVICE device = WdfIoQueueGetDevice(Queue);
    PRP1_CLK_CONTEXT ctx = Rp1ClkGetContext(device);
    NTSTATUS status = STATUS_INVALID_DEVICE_REQUEST;
    ULONG_PTR bytesReturned = 0;

    if (IoControlCode == IOCTL_RP1_CLK_GET_SUMMARY) {
        PRP1_CLK_SUMMARY outBuf = NULL;
        if (OutputBufferLength < sizeof(RP1_CLK_SUMMARY)) {
            status = STATUS_BUFFER_TOO_SMALL;
        } else {
            status = WdfRequestRetrieveOutputBuffer(Request, sizeof(RP1_CLK_SUMMARY), (PVOID *)&outBuf, NULL);
            if (NT_SUCCESS(status)) {
                status = Rp1ClkRefreshSummary(ctx, outBuf);
                if (NT_SUCCESS(status)) {
                    bytesReturned = sizeof(RP1_CLK_SUMMARY);
                }
            }
        }
    }

    WdfRequestCompleteWithInformation(Request, status, bytesReturned);
}

_Use_decl_annotations_
NTSTATUS
Rp1ClkEvtDeviceAdd(
    WDFDRIVER Driver,
    PWDFDEVICE_INIT DeviceInit
)
{
    UNREFERENCED_PARAMETER(Driver);
    NTSTATUS status;
    WDF_PNPPOWER_EVENT_CALLBACKS pnpCallbacks;
    WDF_OBJECT_ATTRIBUTES attrs;
    WDFDEVICE device;
    PRP1_CLK_CONTEXT ctx;
    WDF_IO_QUEUE_CONFIG queueConfig;
    WDF_QUERY_INTERFACE_CONFIG qiConfig;
    RP1_CLK_INTERFACE clkIf;
    UNICODE_STRING symLink;

    WDF_OBJECT_ATTRIBUTES qAttrs;

    WdfDeviceInitSetDeviceType(DeviceInit, FILE_DEVICE_RASPUTWIN_RP1CLK);
    WdfDeviceInitSetIoType(DeviceInit, WdfDeviceIoBuffered);
    WdfDeviceInitSetExclusive(DeviceInit, FALSE);
    WdfDeviceInitSetCharacteristics(DeviceInit, FILE_AUTOGENERATED_DEVICE_NAME, FALSE);
    status = WdfDeviceInitAssignSDDLString(DeviceInit, &SDDL_DEVOBJ_SYS_ALL_ADM_ALL);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnpCallbacks);
    pnpCallbacks.EvtDevicePrepareHardware = Rp1ClkEvtDevicePrepareHardware;
    pnpCallbacks.EvtDeviceReleaseHardware = Rp1ClkEvtDeviceReleaseHardware;
    WdfDeviceInitSetPnpPowerEventCallbacks(DeviceInit, &pnpCallbacks);

    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, RP1_CLK_CONTEXT);
    status = WdfDeviceCreate(&DeviceInit, &attrs, &device);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    ctx = Rp1ClkGetContext(device);

    {
        WDF_OBJECT_ATTRIBUTES lockAttrs;
        WDF_OBJECT_ATTRIBUTES_INIT(&lockAttrs);
        lockAttrs.ParentObject = device;
        status = WdfSpinLockCreate(&lockAttrs, &ctx->RegLock);
        if (!NT_SUCCESS(status)) {
            return status;
        }
        status = WdfWaitLockCreate(&lockAttrs, &ctx->FcLock);
        if (!NT_SUCCESS(status)) {
            return status;
        }
    }

    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&queueConfig, WdfIoQueueDispatchSequential);
    queueConfig.EvtIoDeviceControl = Rp1ClkEvtIoDeviceControl;
    WDF_OBJECT_ATTRIBUTES_INIT(&qAttrs);
    qAttrs.ExecutionLevel = WdfExecutionLevelPassive;
    status = WdfIoQueueCreate(device, &queueConfig, &qAttrs, WDF_NO_HANDLE);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    RtlZeroMemory(&clkIf, sizeof(clkIf));
    clkIf.InterfaceHeader.Size = sizeof(clkIf);
    clkIf.InterfaceHeader.Version = 1;
    clkIf.InterfaceHeader.Context = ctx;
    clkIf.InterfaceHeader.InterfaceReference = WdfDeviceInterfaceReferenceNoOp;
    clkIf.InterfaceHeader.InterfaceDereference = WdfDeviceInterfaceDereferenceNoOp;
    clkIf.EnableClock = Rp1ClkEnableClock;
    clkIf.GetClockRate = Rp1ClkGetClockRate;

    WDF_QUERY_INTERFACE_CONFIG_INIT(&qiConfig, (PINTERFACE)&clkIf, &GUID_RP1_CLK_BUS_INTERFACE, NULL);
    status = WdfDeviceAddQueryInterface(device, &qiConfig);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    status = WdfDeviceCreateDeviceInterface(device, &GUID_DEVINTERFACE_RP1_CLK, NULL);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    RtlInitUnicodeString(&symLink, RP1_CLK_SYMLINK_KERNEL);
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
    WDF_DRIVER_CONFIG_INIT(&config, Rp1ClkEvtDeviceAdd);
    return WdfDriverCreate(DriverObject, RegistryPath, WDF_NO_OBJECT_ATTRIBUTES, &config, WDF_NO_HANDLE);
}
