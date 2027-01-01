/*
 * RasPutWin - V3D 7.1.6 MMU + TFU 2D Blit & PresentDisplayOnly Engine (hw_v3d_tfu.c)
 *
 * Implements:
 *   - 0 / 90 / 180 / 270 degree DirtyRect & MoveRect scanout presentation into
 *     MmWriteCombined contiguous buffers with explicit ARM64 DSB barriers
 *   - M1.3 V3D 7.1.6 SMS power-on, 4 KB GPU MMU (MmNonCached PT + illegal-addr
 *     sink page), polled MMUC-flushed TFU (all Hub IRQs disabled in M1 KMDOD;
 *     M2.1 moves TFU onto monitored-fence WDDM Node 0 IRQs), 64x16 + 1024x8
 *     self-tests, full-width MoveRect DMA offload (eliminating _CCA=0 WC reads),
 *     and Vc7TfuEscapeBench (live-screen-preserving throughput test)
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 */

#include "vc7km.h"

#define VC7_MMU_PT_ENTRIES      1048576UL                /* 4 GB full 32-bit GPU VA space */
#define VC7_MMU_PT_BYTES        (VC7_MMU_PT_ENTRIES * sizeof(ULONG)) /* 4 MB */
#define VC7_MMU_PT_ALIGN        65536ULL                 /* 64 KB aligned */
#define VC7_TFU_BOUNCE_BYTES    (4UL * 1024UL * 1024UL)  /* 4 MB MmWriteCombined (M1 KMDOD only) */

#define VC7_GPU_VA_SCRATCH      0x00100000UL
#define VC7_GPU_VA_BOUNCE       0x01000000UL
#define VC7_GPU_VA_SCANOUT0     0x04000000UL
#define VC7_GPU_VA_SCANOUT1     0x07000000UL

_Use_decl_annotations_
ULONG
Vc7ReadServiceParamDword(
    PCWSTR ValueName,
    ULONG DefaultValue
)
{
    UNICODE_STRING keyPath;
    UNICODE_STRING valName;
    OBJECT_ATTRIBUTES oa;
    HANDLE hKey = NULL;
    ULONG result = DefaultValue;
    struct {
        KEY_VALUE_PARTIAL_INFORMATION Header;
        UCHAR Extra[sizeof(ULONG)];
    } kv;
    ULONG retLen = 0;

    RtlZeroMemory(&kv, sizeof(kv));
    RtlInitUnicodeString(&keyPath, L"\\Registry\\Machine\\SYSTEM\\CurrentControlSet\\Services\\vc7km\\Parameters");
    RtlInitUnicodeString(&valName, ValueName);
    InitializeObjectAttributes(&oa, &keyPath, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);

    if (NT_SUCCESS(ZwOpenKey(&hKey, KEY_READ, &oa))) {
        if (NT_SUCCESS(ZwQueryValueKey(hKey, &valName, KeyValuePartialInformation, &kv, sizeof(kv), &retLen))) {
            if (kv.Header.Type == REG_DWORD && kv.Header.DataLength == sizeof(ULONG)) {
                RtlCopyMemory(&result, kv.Header.Data, sizeof(ULONG));
            }
        }
        (VOID)ZwClose(hKey);
    }

    return result;
}

_Use_decl_annotations_
VOID
Vc7V3dMmuMapRange(
    PVC7_DEVICE_EXTENSION Ext,
    ULONG GpuVaBase,
    PHYSICAL_ADDRESS PhysBase,
    SIZE_T Bytes
)
{
    ULONG startPte = GpuVaBase >> V3D_MMU_PAGE_SHIFT;
    ULONG numPages = (ULONG)((Bytes + V3D_MMU_PAGE_SIZE - 1UL) >> V3D_MMU_PAGE_SHIFT);
    ULONGLONG pa   = (ULONGLONG)PhysBase.QuadPart;

    if (Ext->MmuPtVirt == NULL) {
        return;
    }

    for (ULONG i = 0; i < numPages && (startPte + i) < VC7_MMU_PT_ENTRIES; i++) {
        ULONG pfn = (ULONG)((pa >> V3D_MMU_PAGE_SHIFT) & 0x0FFFFFFFUL);
        Ext->MmuPtVirt[startPte + i] = V3D_PTE_VALID | V3D_PTE_WRITEABLE | pfn;
        pa += V3D_MMU_PAGE_SIZE;
    }
}

_Use_decl_annotations_
VOID
Vc7V3dMmucFlush(
    const VC7_DEVICE_EXTENSION *Ext
)
{
    Vc7MmioWrite32NoFence(
        Ext,
        Vc7MmioV3dHub,
        V3D_MMUC_CONTROL,
        V3D_MMUC_CONTROL_ENABLE | V3D_MMUC_CONTROL_FLUSH
    );
    __dmb(_ARM64_BARRIER_OSH);
    for (ULONG fast = 0; fast < 16UL; fast++) {
        if ((Vc7MmioRead32NoFence(Ext, Vc7MmioV3dHub, V3D_MMUC_CONTROL) & V3D_MMUC_CONTROL_FLUSHING) == 0) {
            return;
        }
        __yield();
    }
    for (ULONG i = 0; i < 500UL; i++) {
        if ((Vc7MmioRead32NoFence(Ext, Vc7MmioV3dHub, V3D_MMUC_CONTROL) & V3D_MMUC_CONTROL_FLUSHING) == 0) {
            break;
        }
        KeStallExecutionProcessor(1);
    }
}

_Use_decl_annotations_
VOID
Vc7V3dMmuConfigureAndFlush(
    const VC7_DEVICE_EXTENSION *Ext,
    ULONG PtShift
)
{
    PHYSICAL_ADDRESS activePtPhys = (Ext->ActiveHwPtPhys.QuadPart != 0)
                                        ? Ext->ActiveHwPtPhys
                                        : Ext->MmuPtPhys;
    ULONG ptBaseReg = (ULONG)((ULONGLONG)activePtPhys.QuadPart >> PtShift);
    ULONG illegReg  = ((ULONG)((ULONGLONG)Ext->MmuScratchPhys.QuadPart >> V3D_MMU_PAGE_SHIFT) & 0x0FFFFFFFUL) |
                      V3D_MMU_ILLEGAL_ADDR_ENABLE;

    __dsb(_ARM64_BARRIER_SY);
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dHub, V3D_MMU_PT_PA_BASE, ptBaseReg);
    Vc7MmioWrite32NoFence(
        Ext,
        Vc7MmioV3dHub,
        V3D_MMU_CTL,
        V3D_MMU_CTL_CONFIG_MASK |
        V3D_MMU_CTL_PT_INVALID |
        V3D_MMU_CTL_WR_VIO |
        V3D_MMU_CTL_CAP_EXCEEDED
    );
    Vc7MmioWrite32NoFence(Ext, Vc7MmioV3dHub, V3D_MMU_ILLEGAL_ADDR, illegReg);

    /* Broadcom V3D flush order (Linux v3d_mmu_flush_all):
     * 1. Flush MMUC (L2 page-table cache) and wait for FLUSHING == 0 FIRST.
     * 2. Clear MMU TLB (L1 translation cache) and wait for TLB_CLEARING == 0 SECOND,
     *    so TLB refills cannot pull stale PTEs back from an unflushed MMUC. */
    Vc7V3dMmucFlush(Ext);

    Vc7MmioWrite32NoFence(
        Ext,
        Vc7MmioV3dHub,
        V3D_MMU_CTL,
        V3D_MMU_CTL_CONFIG_MASK | V3D_MMU_CTL_TLB_CLEAR
    );
    __dmb(_ARM64_BARRIER_OSH);
    for (ULONG fast = 0; fast < 16UL; fast++) {
        if ((Vc7MmioRead32NoFence(Ext, Vc7MmioV3dHub, V3D_MMU_CTL) & V3D_MMU_CTL_TLB_CLEARING) == 0) {
            return;
        }
        __yield();
    }
    for (ULONG i = 0; i < 500UL; i++) {
        if ((Vc7MmioRead32NoFence(Ext, Vc7MmioV3dHub, V3D_MMU_CTL) & V3D_MMU_CTL_TLB_CLEARING) == 0) {
            break;
        }
        KeStallExecutionProcessor(1);
    }
}

static BOOLEAN
Vc7TfuRunCopyWait(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONG SrcGpuVa,
    _In_ ULONG DstGpuVa,
    _In_ ULONG WidthPx,
    _In_ ULONG HeightPx,
    _In_ ULONG SrcPitchBytes,
    _In_ ULONG DstPitchBytes
)
{
    ULONG iisVal = SrcPitchBytes / 4UL;
    ULONG iocVal = V3D71_TFU_IOC_FORMAT_RASTER | ((DstPitchBytes / 4UL) << V3D71_TFU_IOC_STRIDE_SHIFT);
    ULONG lastVtct;

    for (ULONG i = 0; i < 500; i++) {
        if ((Vc7MmioRead32(Ext, Vc7MmioV3dHub, V3D_V7_TFU_CS) & V3D_TFU_CS_BUSY) == 0) {
            break;
        }
        KeStallExecutionProcessor(10);
    }

    lastVtct = Vc7MmioRead32(Ext, Vc7MmioV3dHub, V3D_V7_TFU_CS) & V3D_TFU_CS_CVTCT_MASK;

    /* Flush V3D L2 cache before every job so _CCA=0 CPU writes are visible to TFU */
    __dsb(_ARM64_BARRIER_SY);
    Vc7V3dMmucFlush(Ext);

    Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_HUB_INT_CLR, 0xFFFFFFFFUL);

    /* Per MIT Mesa v3dx_simulator.c: write all TFU parameters FIRST, then ICFG LAST to kick off job */
    Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_V7_TFU_IIA, SrcGpuVa);
    Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_V7_TFU_IIS, iisVal);
    Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_V7_TFU_ICA, 0);
    Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_V7_TFU_IUA, 0);
    Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_V7_TFU_IOA, DstGpuVa);
    Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_V7_TFU_IOC, iocVal);
    Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_V7_TFU_IOS, (HeightPx << 16) | WidthPx);
    Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_V7_TFU_COEF0, 0);
    Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_V7_TFU_COEF1, 0);
    Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_V7_TFU_COEF2, 0);
    Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_V7_TFU_COEF3, 0);
    __dsb(_ARM64_BARRIER_SY);
    Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_V7_TFU_ICFG,
                   V3D71_TFU_ICFG_OTYPE_RGBA8UI | V3D71_TFU_ICFG_IFORMAT_RASTER | V3D_TFU_ICFG_IOC);

    /* Fast polled completion (all Hub/Core0 IRQs remain masked in M1 KMDOD; TFUF means FIFO Full/Stall) */
    for (ULONG i = 0; i < 2000; i++) {
        ULONG sts    = Vc7MmioRead32(Ext, Vc7MmioV3dHub, V3D_HUB_INT_STS);
        ULONG cs     = Vc7MmioRead32(Ext, Vc7MmioV3dHub, V3D_V7_TFU_CS);
        ULONG mmuCtl = Vc7MmioRead32(Ext, Vc7MmioV3dHub, V3D_MMU_CTL);
        Ext->TfuDiagIntSts = sts;
        if (((sts & (V3D_HUB_INT_MMU_WRV | V3D_HUB_INT_MMU_PTI | V3D_HUB_INT_MMU_CAP | V3D_HUB_INT_GMPV)) != 0) ||
            ((mmuCtl & (V3D_MMU_CTL_PT_INVALID | V3D_MMU_CTL_WR_VIO | V3D_MMU_CTL_CAP_EXCEEDED)) != 0)) {
            Ext->TfuDiagDivPack = Vc7MmioRead32(Ext, Vc7MmioV3dHub, V3D_MMU_VIO_ADDR);
            Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_HUB_INT_CLR, 0xFFFFFFFFUL);
            break;
        }
        if ((((sts & V3D_HUB_INT_TFUC) != 0) || ((cs & V3D_TFU_CS_CVTCT_MASK) != lastVtct)) &&
            ((cs & V3D_TFU_CS_BUSY) == 0)) {
            Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_HUB_INT_CLR, V3D_HUB_INT_TFUC);
            return TRUE;
        }
        KeStallExecutionProcessor(10);
    }

    /* Reset TFU and clear sticky Hub MMU W1C fault bits cleanly on error/timeout */
    Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_V7_TFU_CS, V3D_TFU_CS_TFURST);
    KeStallExecutionProcessor(50);
    {
        ULONG mmuClear = (Vc7MmioRead32(Ext, Vc7MmioV3dHub, V3D_MMU_CTL) &
                          ~(V3D_MMU_CTL_TLB_CLEAR | V3D_MMU_CTL_TLB_STATS_CLEAR)) |
                         V3D_MMU_CTL_PT_INVALID_CLR |
                         V3D_MMU_CTL_WR_VIO_CLR |
                         V3D_MMU_CTL_CAP_EXCEEDED_CLR;
        Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_MMU_CTL, mmuClear);
    }
    Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_HUB_INT_CLR, 0xFFFFFFFFUL);
    return FALSE;
}

static BOOLEAN
Vc7V3dSmsWake(
    _Inout_ PVC7_DEVICE_EXTENSION Ext
)
{
    ULONG tee, ree;

    if (Ext->Mmio[Vc7MmioV3dSms].Virt == NULL || Ext->Mmio[Vc7MmioV3dHub].Virt == NULL) {
        return FALSE;
    }

    tee = Vc7MmioRead32(Ext, Vc7MmioV3dSms, V3D_SMS_TEE_CS);
    if ((tee & V3D_SMS_STATE_MASK) == V3D_SMS_STATE_POWER_OFF) {
        Vc7MmioWrite32(Ext, Vc7MmioV3dSms, V3D_SMS_TEE_CS, V3D_SMS_CLEAR_POWER_OFF);
        for (ULONG i = 0; i < 200; i++) {
            if ((Vc7MmioRead32(Ext, Vc7MmioV3dSms, V3D_SMS_TEE_CS) & V3D_SMS_STATE_MASK) !=
                V3D_SMS_STATE_POWER_OFF) {
                break;
            }
            KeStallExecutionProcessor(100);
        }
    }

    ree = Vc7MmioRead32(Ext, Vc7MmioV3dSms, V3D_SMS_REE_CS);
    if ((ree & V3D_SMS_STATE_MASK) == V3D_SMS_STATE_POWER_OFF) {
        Vc7MmioWrite32(Ext, Vc7MmioV3dSms, V3D_SMS_REE_CS, V3D_SMS_CLEAR_POWER_OFF);
        for (ULONG i = 0; i < 200; i++) {
            if ((Vc7MmioRead32(Ext, Vc7MmioV3dSms, V3D_SMS_REE_CS) & V3D_SMS_STATE_MASK) ==
                V3D_SMS_STATE_IDLE) {
                break;
            }
            KeStallExecutionProcessor(100);
        }
    }

    Vc7MmioWrite32(Ext, Vc7MmioV3dSms, V3D_SMS_REE_CS, V3D_SMS_DO_RESET);
    for (ULONG i = 0; i < 200; i++) {
        if ((Vc7MmioRead32(Ext, Vc7MmioV3dSms, V3D_SMS_REE_CS) & V3D_SMS_STATE_MASK) ==
            V3D_SMS_STATE_IDLE) {
            return TRUE;
        }
        KeStallExecutionProcessor(100);
    }

    return FALSE;
}

_Use_decl_annotations_
BOOLEAN
Vc7V3dSmsEnsureAwake(
    PVC7_DEVICE_EXTENSION Ext
)
{
    ULONG ident1;

    if (Ext->V3dSmsAwake) {
        return TRUE;
    }

    if (!Vc7V3dSmsWake(Ext)) {
        Ext->TfuDiagSmsRee = Vc7MmioRead32(Ext, Vc7MmioV3dSms, V3D_SMS_REE_CS);
        return FALSE;
    }

    /* Per MIT Mesa v3dx_simulator.c: MSK_SET masks/disables interrupts (1 = disabled) */
    Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_HUB_INT_MSK_SET, 0xFFFFFFFFUL);
    Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_HUB_INT_CLR, 0xFFFFFFFFUL);
    if (Ext->Mmio[Vc7MmioV3dCore0].Virt != NULL) {
        Vc7MmioWrite32(Ext, Vc7MmioV3dCore0, V3D_CTL_INT_MSK_SET, 0xFFFFFFFFUL);
        Vc7MmioWrite32(Ext, Vc7MmioV3dCore0, V3D_CTL_INT_CLR, 0xFFFFFFFFUL);
    }

    ident1 = Vc7MmioRead32(Ext, Vc7MmioV3dHub, V3D_HUB_IDENT1);
    Ext->TfuDiagHubIdent1 = ident1;
    if (ident1 == 0UL || ident1 == 0xFFFFFFFFUL) {
        (VOID)InterlockedExchange(&Ext->V3dMmioActive, 0);
        Ext->V3dSmsAwake   = FALSE;
        Vc7MmioWrite32(Ext, Vc7MmioV3dSms, V3D_SMS_REE_CS, V3D_SMS_POWER_OFF);
        for (ULONG i = 0; i < 200; i++) {
            if ((Vc7MmioRead32(Ext, Vc7MmioV3dSms, V3D_SMS_REE_CS) & V3D_SMS_STATE_MASK) ==
                V3D_SMS_STATE_POWER_OFF) {
                break;
            }
            KeStallExecutionProcessor(50);
        }
        return FALSE;
    }

    Ext->V3dHubIdent0    = Vc7MmioRead32(Ext, Vc7MmioV3dHub, V3D_HUB_IDENT0);
    Ext->V3dHubIdent1    = ident1;
    Ext->V3dHubIdent2    = Vc7MmioRead32(Ext, Vc7MmioV3dHub, V3D_HUB_IDENT2);
    Ext->V3dHubIdent3    = Vc7MmioRead32(Ext, Vc7MmioV3dHub, V3D_HUB_IDENT3);
    Ext->V3dHubUifCfg    = Vc7MmioRead32(Ext, Vc7MmioV3dHub, V3D_HUB_UIFCFG);
    Ext->V3dMmuDebugInfo = Vc7MmioRead32(Ext, Vc7MmioV3dHub, V3D_MMU_DEBUG_INFO);
    if (Ext->Mmio[Vc7MmioV3dCore0].Virt != NULL) {
        Ext->V3dCore0Ident0 = Vc7MmioRead32(Ext, Vc7MmioV3dCore0, V3D_CTL_IDENT0);
        Ext->V3dCore0Ident1 = Vc7MmioRead32(Ext, Vc7MmioV3dCore0, V3D_CTL_IDENT1);
        Ext->V3dCore0Ident2 = Vc7MmioRead32(Ext, Vc7MmioV3dCore0, V3D_CTL_IDENT2);
    }

    Ext->V3dSmsAwake = TRUE;
    (VOID)InterlockedExchange(&Ext->V3dMmioActive, 1);

    if (Ext->MmuPtVirt != NULL) {
        Vc7V3dMmuConfigureAndFlush(Ext, V3D_MMU_PAGE_SHIFT);
    }

    return TRUE;
}

_Use_decl_annotations_
BOOLEAN
Vc7V3dSmsResetCore(
    PVC7_DEVICE_EXTENSION Ext
)
{
    if (Ext == NULL || Ext->Mmio[Vc7MmioV3dSms].Virt == NULL ||
        Ext->Mmio[Vc7MmioV3dHub].Virt == NULL) {
        return FALSE;
    }

    /* Silence V3D IRQs before asserting SMS reset */
    if (InterlockedCompareExchange(&Ext->V3dMmioActive, 0, 0) != 0) {
        Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_HUB_INT_MSK_SET, 0xFFFFFFFFUL);
        Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_HUB_INT_CLR, 0xFFFFFFFFUL);
        if (Ext->Mmio[Vc7MmioV3dCore0].Virt != NULL) {
            Vc7MmioWrite32(Ext, Vc7MmioV3dCore0, V3D_CTL_INT_MSK_SET, 0xFFFFFFFFUL);
            Vc7MmioWrite32(Ext, Vc7MmioV3dCore0, V3D_CTL_INT_CLR, 0xFFFFFFFFUL);
        }
    }

    (VOID)InterlockedExchange(&Ext->V3dMmioActive, 0);
    Ext->V3dSmsAwake = FALSE;

    if (!Vc7V3dSmsWake(Ext)) {
        return FALSE;
    }

    Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_HUB_INT_MSK_SET, 0xFFFFFFFFUL);
    Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_HUB_INT_CLR, 0xFFFFFFFFUL);
    if (Ext->Mmio[Vc7MmioV3dCore0].Virt != NULL) {
        Vc7MmioWrite32(Ext, Vc7MmioV3dCore0, V3D_CTL_INT_MSK_SET, 0xFFFFFFFFUL);
        Vc7MmioWrite32(Ext, Vc7MmioV3dCore0, V3D_CTL_INT_CLR, 0xFFFFFFFFUL);
    }

    Ext->V3dSmsAwake = TRUE;
    (VOID)InterlockedExchange(&Ext->V3dMmioActive, 1);

    if (Ext->MmuPtVirt != NULL) {
        Vc7V3dMmuConfigureAndFlush(Ext, V3D_MMU_PAGE_SHIFT);
    }

    return TRUE;
}

_Use_decl_annotations_
VOID
Vc7V3dSmsSleep(
    PVC7_DEVICE_EXTENSION Ext,
    BOOLEAN GateMboxClock
)
{
    if (Ext->V3dSmsAwake &&
        Ext->Mmio[Vc7MmioV3dHub].Virt != NULL &&
        Ext->Mmio[Vc7MmioV3dSms].Virt != NULL) {
        Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_HUB_INT_MSK_SET, 0xFFFFFFFFUL);
        Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_HUB_INT_CLR, 0xFFFFFFFFUL);
        if (Ext->Mmio[Vc7MmioV3dCore0].Virt != NULL) {
            Vc7MmioWrite32(Ext, Vc7MmioV3dCore0, V3D_CTL_INT_MSK_SET, 0xFFFFFFFFUL);
            Vc7MmioWrite32(Ext, Vc7MmioV3dCore0, V3D_CTL_INT_CLR, 0xFFFFFFFFUL);
        }
        Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_MMU_CTL,
                       V3D_MMU_CTL_PT_INVALID_CLR | V3D_MMU_CTL_WR_VIO_CLR | V3D_MMU_CTL_CAP_EXCEEDED_CLR);
        Vc7MmioWrite32(Ext, Vc7MmioV3dHub, V3D_MMUC_CONTROL, 0);
        __dsb(_ARM64_BARRIER_SY);

        /* Clear active flags BEFORE powering off SMS so no path touches unpowered Hub MMIO */
        (VOID)InterlockedExchange(&Ext->V3dMmioActive, 0);
        Ext->V3dSmsAwake = FALSE;

        Vc7MmioWrite32(Ext, Vc7MmioV3dSms, V3D_SMS_REE_CS, V3D_SMS_POWER_OFF);
        for (ULONG i = 0; i < 200; i++) {
            if ((Vc7MmioRead32(Ext, Vc7MmioV3dSms, V3D_SMS_REE_CS) & V3D_SMS_STATE_MASK) ==
                V3D_SMS_STATE_POWER_OFF) {
                break;
            }
            KeStallExecutionProcessor(50);
        }
    } else {
        (VOID)InterlockedExchange(&Ext->V3dMmioActive, 0);
        Ext->V3dSmsAwake = FALSE;
    }

    if (GateMboxClock) {
        (VOID)Vc7MboxSetClockState(RPI_CLK_ID_V3D, FALSE);
    }
}

_Use_decl_annotations_
NTSTATUS
Vc7TfuInitialize(
    PVC7_DEVICE_EXTENSION Ext
)
{
    PHYSICAL_ADDRESS rawPtPhys = { 0 };

    Ext->TfuReady          = FALSE;
    Ext->TfuSelfTestPassed = FALSE;
    Ext->TfuWriteCoef3     = FALSE;
    Ext->V3dSmsAwake       = FALSE;
    (VOID)InterlockedExchange(&Ext->V3dMmioActive, 0);
    Ext->TfuIisDiv         = 0;
    Ext->TfuIocDiv         = 0;
    Ext->TfuPtShift        = 0;
    Ext->TfuDiagStage      = 1UL;
    Ext->TfuDiagSmsRee     = 0;
    Ext->TfuDiagHubIdent1  = 0;
    Ext->TfuDiagMmuCtl     = 0;
    Ext->TfuDiagIntSts     = 0;
    Ext->TfuDiagDivPack    = 0;
    Ext->TfuDiagSampleGot  = 0;
    Ext->TfuDiagSampleExp  = 0xA55A0000UL;

    if (Vc7ReadServiceParamDword(L"EnableV3dTfu", 1UL) == 0UL) {
        Ext->TfuDiagStage = 0xE0UL;
        return STATUS_SUCCESS;
    }

    /* Enable V3D clock and discover firmware-advertised V3D / VPU DVFS clock ranges */
    (VOID)Vc7MboxSetClockState(RPI_CLK_ID_V3D, TRUE);
    Vc7GpuClkInitialize(Ext);

    if (!Vc7V3dSmsEnsureAwake(Ext)) {
        Vc7GpuClkShutdown(Ext);
        (VOID)Vc7MboxSetClockState(RPI_CLK_ID_V3D, FALSE);
        return STATUS_SUCCESS;
    }
    Ext->TfuDiagStage  = 3UL;
    Ext->TfuDiagSmsRee = Vc7MmioRead32(Ext, Vc7MmioV3dSms, V3D_SMS_REE_CS);

    Ext->MmuPtAllocBytes = VC7_MMU_PT_BYTES + (SIZE_T)VC7_MMU_PT_ALIGN;
    Ext->MmuPtAllocVirt = Vc7AllocContiguous40Bit(Ext->MmuPtAllocBytes, MmWriteCombined, &rawPtPhys);
    if (Ext->MmuPtAllocVirt == NULL) {
        Ext->MmuPtAllocBytes = 0;
        Vc7GpuClkShutdown(Ext);
        Vc7V3dSmsSleep(Ext, TRUE);
        return STATUS_SUCCESS;
    }
    {
        ULONGLONG alignedPhys = ((ULONGLONG)rawPtPhys.QuadPart + (VC7_MMU_PT_ALIGN - 1ULL)) &
                                ~(VC7_MMU_PT_ALIGN - 1ULL);
        SIZE_T delta = (SIZE_T)(alignedPhys - (ULONGLONG)rawPtPhys.QuadPart);
        Ext->MmuPtPhys.QuadPart      = (LONGLONG)alignedPhys;
        Ext->ActiveHwPtPhys.QuadPart = (LONGLONG)alignedPhys;
        Ext->MmuPtVirt = (PULONG)((PUCHAR)Ext->MmuPtAllocVirt + delta);
    }

    Ext->MmuScratchVirt = Vc7AllocContiguous40Bit(VC7_MMU_SCRATCH_BYTES, MmNonCached, &Ext->MmuScratchPhys);
    if (Ext->MmuScratchVirt == NULL) {
        Vc7TfuShutdown(Ext);
        (VOID)Vc7MboxSetClockState(RPI_CLK_ID_V3D, FALSE);
        return STATUS_SUCCESS;
    }

    /* TfuBounceVirt (4 MB) is only needed for M1 KMDOD PresentDisplayOnly / EscapeBench */
    if (!Ext->FullWddmMode) {
        Ext->TfuBounceBytes = VC7_TFU_BOUNCE_BYTES;
        Ext->TfuBounceVirt = Vc7AllocContiguous40Bit(Ext->TfuBounceBytes, MmWriteCombined, &Ext->TfuBouncePhys);
        if (Ext->TfuBounceVirt == NULL) {
            Ext->TfuBounceBytes = 0;
            Vc7TfuShutdown(Ext);
            (VOID)Vc7MboxSetClockState(RPI_CLK_ID_V3D, FALSE);
            return STATUS_SUCCESS;
        }
    } else {
        Ext->TfuBounceVirt          = NULL;
        Ext->TfuBouncePhys.QuadPart = 0;
        Ext->TfuBounceBytes         = 0;
    }

    {
        ULONG scratchVa  = Ext->FullWddmMode ? VC7_KMD_VA_SCRATCH  : VC7_GPU_VA_SCRATCH;
        ULONG bounceVa   = Ext->FullWddmMode ? VC7_KMD_VA_BOUNCE   : VC7_GPU_VA_BOUNCE;
        ULONG scanout0Va = Ext->FullWddmMode ? VC7_KMD_VA_SCANOUT0 : VC7_GPU_VA_SCANOUT0;
        ULONG scanout1Va = Ext->FullWddmMode ? VC7_KMD_VA_SCANOUT1 : VC7_GPU_VA_SCANOUT1;

        Vc7V3dMmuMapRange(Ext, scratchVa, Ext->MmuScratchPhys, VC7_MMU_SCRATCH_BYTES);
        if (!Ext->FullWddmMode) {
            if (Ext->TfuBounceVirt != NULL) {
                Vc7V3dMmuMapRange(Ext, bounceVa, Ext->TfuBouncePhys, Ext->TfuBounceBytes);
            }
            if (Ext->Sources[0].ScanoutVirt != NULL) {
                Vc7V3dMmuMapRange(Ext, scanout0Va, Ext->Sources[0].ScanoutPhys, Ext->Sources[0].ScanoutAllocBytes);
            }
            if (Ext->Sources[1].ScanoutVirt != NULL) {
                Vc7V3dMmuMapRange(Ext, scanout1Va, Ext->Sources[1].ScanoutPhys, Ext->Sources[1].ScanoutAllocBytes);
            }
        }
    }
    __dsb(_ARM64_BARRIER_SY);

    Ext->TfuDiagStage = 4UL;

    /* Configure 4 KB MMU once with full 4 GB PT (PtShift = 12, zero speculative shift probing) */
    Ext->TfuPtShift = V3D_MMU_PAGE_SHIFT;
    Ext->TfuIisDiv  = 4UL;
    Ext->TfuIocDiv  = 4UL;
    Vc7V3dMmuConfigureAndFlush(Ext, V3D_MMU_PAGE_SHIFT);

    /* 1. Padded 2D 64x16 self-test (pitch = 512 B = 128 ULONGs) */
    {
        volatile ULONG *srcBuf = (volatile ULONG *)((PUCHAR)Ext->MmuScratchVirt + 0x4000UL);
        volatile ULONG *dstBuf = (volatile ULONG *)((PUCHAR)Ext->MmuScratchVirt + 0x8000UL);
        ULONG stestBaseVa = Ext->FullWddmMode ? VC7_KMD_VA_SCRATCH : VC7_GPU_VA_SCRATCH;
        BOOLEAN ok;

        for (ULONG y = 0; y < 16UL; y++) {
            for (ULONG x = 0; x < 64UL; x++) {
                srcBuf[y * 128UL + x] = 0xA55A0000UL | (y << 8) | x;
                dstBuf[y * 128UL + x] = 0x12345678UL;
            }
            for (ULONG x = 64UL; x < 128UL; x++) {
                srcBuf[y * 128UL + x] = 0xDEAD0000UL | x;
                dstBuf[y * 128UL + x] = 0xDEADBEEFUL;
            }
        }
        __dsb(_ARM64_BARRIER_SY);

        Ext->TfuDiagStage   = 5UL;
        Ext->TfuDiagDivPack = (V3D_MMU_PAGE_SHIFT << 16) | (4UL << 8) | 4UL;
        ok = Vc7TfuRunCopyWait(Ext, stestBaseVa + 0x4000UL, stestBaseVa + 0x8000UL, 64UL, 16UL, 512UL, 512UL);

        Ext->TfuDiagMmuCtl = Vc7MmioRead32(Ext, Vc7MmioV3dHub, V3D_MMU_CTL);
        __dsb(_ARM64_BARRIER_SY);
        Ext->TfuDiagSampleGot = dstBuf[0];

        if (ok) {
            ULONG mmuCtl = Ext->TfuDiagMmuCtl;
            BOOLEAN match = ((mmuCtl & (V3D_MMU_CTL_PT_INVALID |
                                        V3D_MMU_CTL_WR_VIO |
                                        V3D_MMU_CTL_CAP_EXCEEDED)) == 0);
            for (ULONG y = 0; y < 16UL && match; y++) {
                for (ULONG x = 0; x < 64UL; x++) {
                    if (dstBuf[y * 128UL + x] != (0xA55A0000UL | (y << 8) | x)) {
                        Ext->TfuDiagSampleGot = dstBuf[y * 128UL + x];
                        Ext->TfuDiagSampleExp = 0xA55A0000UL | (y << 8) | x;
                        match = FALSE;
                        break;
                    }
                }
                for (ULONG x = 64UL; x < 128UL && match; x++) {
                    if (dstBuf[y * 128UL + x] != 0xDEADBEEFUL) {
                        Ext->TfuDiagSampleGot = dstBuf[y * 128UL + x];
                        Ext->TfuDiagSampleExp = 0xDEADBEEFUL;
                        match = FALSE;
                        break;
                    }
                }
            }
            if (match) {
                Ext->TfuSelfTestPassed = TRUE;
            }
        }
    }

    /* 2. Wide-row 1024x8 (pitch = 4096 B, 32 KB) multi-burst self-test */
    if (Ext->TfuSelfTestPassed) {
        BOOLEAN wideOk = FALSE;
        volatile ULONG *wSrc = (volatile ULONG *)((PUCHAR)Ext->MmuScratchVirt + 0x1000UL);
        volatile ULONG *wDst = (volatile ULONG *)((PUCHAR)Ext->MmuScratchVirt + 0x9000UL);
        ULONG wBaseVa = Ext->FullWddmMode ? VC7_KMD_VA_SCRATCH : VC7_GPU_VA_SCRATCH;
        ULONG wSrcVa  = wBaseVa + 0x1000UL;
        ULONG wDstVa  = wBaseVa + 0x9000UL;

        for (ULONG y = 0; y < 8UL; y++) {
            for (ULONG x = 0; x < 1024UL; x++) {
                wSrc[y * 1024UL + x] = 0x5A000000UL | (y << 16) | x;
                wDst[y * 1024UL + x] = 0xBAD0BEEFUL;
            }
        }
        __dsb(_ARM64_BARRIER_SY);

        if (Vc7TfuRunCopyWait(Ext, wSrcVa, wDstVa, 1024UL, 8UL, 4096UL, 4096UL)) {
            wideOk = TRUE;
            __dsb(_ARM64_BARRIER_SY);
            for (ULONG y = 0; y < 8UL && wideOk; y++) {
                for (ULONG x = 0; x < 1024UL; x++) {
                    if (wDst[y * 1024UL + x] != (0x5A000000UL | (y << 16) | x)) {
                        Ext->TfuDiagSampleGot = wDst[y * 1024UL + x];
                        Ext->TfuDiagSampleExp = 0x5A000000UL | (y << 16) | x;
                        wideOk = FALSE;
                        break;
                    }
                }
            }
        }

        if (wideOk) {
            Ext->TfuReady     = TRUE;
            Ext->TfuDiagStage = 6UL;
        } else {
            Ext->TfuSelfTestPassed = FALSE;
            Ext->TfuReady          = FALSE;
            Ext->TfuDiagStage      = 7UL;
        }
    }

    if (!Ext->TfuSelfTestPassed) {
        Vc7TfuShutdown(Ext);
        (VOID)Vc7MboxSetClockState(RPI_CLK_ID_V3D, FALSE);
    } else if (!Ext->FullWddmMode) {
        /* M1 KMDOD: runtime power-gate V3D 7.1.6 back to 0 mW POWER_OFF when idle */
        Vc7V3dSmsSleep(Ext, FALSE);
    } else {
        /* Full WDDM 2.7: unmap temporary writable self-test scratch PTEs before HwPtSlots clone KMD PDEs,
         * and re-zero the self-test pages so MmuScratch remains pristine. */
        ULONG scratchStartPte = VC7_KMD_VA_SCRATCH >> V3D_MMU_PAGE_SHIFT;
        ULONG scratchPages    = VC7_MMU_SCRATCH_BYTES >> V3D_MMU_PAGE_SHIFT;
        for (ULONG i = 0; i < scratchPages && (scratchStartPte + i) < VC7_MMU_PT_ENTRIES; i++) {
            Ext->MmuPtVirt[scratchStartPte + i] = 0UL;
        }
        if (Ext->MmuScratchVirt != NULL) {
            volatile ULONG *p = (volatile ULONG *)Ext->MmuScratchVirt;
            for (SIZE_T w = 0; w < (VC7_MMU_SCRATCH_BYTES / sizeof(ULONG)); w++) {
                p[w] = 0UL;
            }
        }
        __dsb(_ARM64_BARRIER_SY);
        Vc7V3dMmuConfigureAndFlush(Ext, V3D_MMU_PAGE_SHIFT);
    }

    return STATUS_SUCCESS;
}

_Use_decl_annotations_
VOID
Vc7TfuShutdown(
    PVC7_DEVICE_EXTENSION Ext
)
{
    if (Ext == NULL) {
        return;
    }

    Vc7GpuClkShutdown(Ext);
    Vc7V3dSmsSleep(Ext, FALSE);

    Ext->TfuReady          = FALSE;
    Ext->TfuSelfTestPassed = FALSE;

    if (Ext->TfuBounceVirt != NULL) {
        MmFreeContiguousMemorySpecifyCache(Ext->TfuBounceVirt, Ext->TfuBounceBytes, MmWriteCombined);
        Ext->TfuBounceVirt          = NULL;
        Ext->TfuBouncePhys.QuadPart = 0;
        Ext->TfuBounceBytes         = 0;
    }
    if (Ext->MmuScratchVirt != NULL) {
        MmFreeContiguousMemorySpecifyCache(Ext->MmuScratchVirt, VC7_MMU_SCRATCH_BYTES, MmNonCached);
        Ext->MmuScratchVirt          = NULL;
        Ext->MmuScratchPhys.QuadPart = 0;
    }
    if (Ext->MmuPtAllocVirt != NULL) {
        MmFreeContiguousMemorySpecifyCache(Ext->MmuPtAllocVirt, Ext->MmuPtAllocBytes, MmWriteCombined);
        Ext->MmuPtAllocVirt          = NULL;
        Ext->MmuPtAllocBytes         = 0;
        Ext->MmuPtVirt               = NULL;
        Ext->MmuPtPhys.QuadPart      = 0;
        Ext->ActiveHwPtPhys.QuadPart = 0;
    }
}

_Use_decl_annotations_
NTSTATUS
Vc7TfuEscapeBench(
    PVC7_DEVICE_EXTENSION Ext,
    ULONG Iterations
)
{
    ULONG w = 1280UL, h = 720UL;
    ULONG pitch = w * 4UL;
    SIZE_T bytes = (SIZE_T)pitch * h;
    NTSTATUS status = STATUS_SUCCESS;

    if (Ext == NULL || Iterations == 0 || Iterations > 1000UL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (Ext->FullWddmMode) {
        return STATUS_NOT_SUPPORTED;
    }
    if (!Ext->TfuReady || !Ext->TfuSelfTestPassed || Ext->TfuBounceVirt == NULL ||
        Ext->Sources[0].ScanoutVirt == NULL || bytes > Ext->TfuBounceBytes ||
        bytes > Ext->Sources[0].ScanoutAllocBytes) {
        return STATUS_DEVICE_NOT_READY;
    }

    Vc7AcquireModeLock(Ext);
    if (InterlockedCompareExchange(&Ext->TfuBusy, 1, 0) != 0) {
        Vc7ReleaseModeLock(Ext);
        return STATUS_DEVICE_BUSY;
    }

    if (!Vc7V3dSmsEnsureAwake(Ext)) {
        status = STATUS_DEVICE_NOT_READY;
    } else if (!Vc7TfuRunCopyWait(Ext, VC7_GPU_VA_SCANOUT0, VC7_GPU_VA_BOUNCE, w, h, pitch, pitch)) {
        /* Snapshot live Scanout0 -> Bounce once via TFU so visible HDMI0 desktop stays untouched */
        status = STATUS_IO_TIMEOUT;
    } else {
        for (ULONG i = 0; i < Iterations; i++) {
            if (!Vc7TfuRunCopyWait(Ext, VC7_GPU_VA_BOUNCE, VC7_GPU_VA_SCANOUT0, w, h, pitch, pitch)) {
                status = STATUS_IO_TIMEOUT;
                break;
            }
            (VOID)InterlockedIncrement64(&Ext->TfuBlitCount);
        }
    }

    Vc7V3dSmsSleep(Ext, FALSE);
    (VOID)InterlockedExchange(&Ext->TfuBusy, 0);
    Vc7ReleaseModeLock(Ext);
    return status;
}

static VOID
Vc7CopyRotatedRect(
    _Inout_ PVC7_SOURCE_STATE Src,
    _In_ ULONG TargetW,
    _In_ ULONG TargetH,
    _In_ D3DKMDT_VIDPN_PRESENT_PATH_ROTATION EffectiveRot,
    _In_ CONST UCHAR *SysMem,
    _In_ LONG SysPitch,
    _In_ CONST RECT *Rect
)
{
    BOOLEAN isIdentity = (EffectiveRot == D3DKMDT_VPPR_IDENTITY || EffectiveRot == D3DKMDT_VPPR_UNINITIALIZED);
    BOOLEAN isRot90or270 = (EffectiveRot == D3DKMDT_VPPR_ROTATE90 || EffectiveRot == D3DKMDT_VPPR_ROTATE270);
    ULONG effSrcW = isRot90or270 ? TargetH : TargetW;
    ULONG effSrcH = isRot90or270 ? TargetW : TargetH;
    LONG left   = max(0L, Rect->left);
    LONG top    = max(0L, Rect->top);
    LONG right  = min((LONG)effSrcW, Rect->right);
    LONG bottom = min((LONG)effSrcH, Rect->bottom);
    PUCHAR dstBase = (PUCHAR)Src->ScanoutVirt;
    ULONG dstPitch = TargetW * 4UL;

    if (SysMem == NULL || SysPitch <= 0 || dstBase == NULL || left >= right || top >= bottom) {
        return;
    }

    if (isIdentity) {
        if (left == 0L && right == (LONG)TargetW && SysPitch == (LONG)dstPitch) {
            CONST UCHAR *s = SysMem + ((LONGLONG)top * SysPitch);
            PUCHAR d       = dstBase + ((ULONGLONG)top * dstPitch);
            RtlCopyMemory(d, s, (SIZE_T)(bottom - top) * dstPitch);
            return;
        }
        ULONG rowBytes = (ULONG)(right - left) * 4UL;
        for (LONG y = top; y < bottom; y++) {
            CONST UCHAR *s = SysMem + ((LONGLONG)y * SysPitch) + ((LONGLONG)left * 4LL);
            PUCHAR d       = dstBase + ((ULONGLONG)y * dstPitch) + ((ULONGLONG)left * 4ULL);
            RtlCopyMemory(d, s, rowBytes);
        }
        return;
    }

    for (LONG y = top; y < bottom; y++) {
        CONST ULONG *sRow = (CONST ULONG *)(SysMem + ((LONGLONG)y * SysPitch));
        for (LONG x = left; x < right; x++) {
            ULONG dx, dy;
            switch (EffectiveRot) {
            case D3DKMDT_VPPR_ROTATE90:
                dx = (ULONG)y;
                dy = TargetH - 1UL - (ULONG)x;
                break;
            case D3DKMDT_VPPR_ROTATE180:
                dx = TargetW - 1UL - (ULONG)x;
                dy = TargetH - 1UL - (ULONG)y;
                break;
            case D3DKMDT_VPPR_ROTATE270:
                dx = TargetW - 1UL - (ULONG)y;
                dy = (ULONG)x;
                break;
            default:
                dx = (ULONG)x;
                dy = (ULONG)y;
                break;
            }
            if (dx < TargetW && dy < TargetH) {
                volatile ULONG *d = (volatile ULONG *)(dstBase + ((ULONGLONG)dy * dstPitch) + ((ULONGLONG)dx * 4ULL));
                *d = sRow[x];
            }
        }
    }
}

static BOOLEAN
Vc7TryTfuMoveRectIdentity(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONG SourceId,
    _In_ ULONG MaxW,
    _In_ ULONG MaxH,
    _In_ CONST D3DKMT_MOVE_RECT *Move
)
{
    LONG w = Move->DestRect.right - Move->DestRect.left;
    LONG h = Move->DestRect.bottom - Move->DestRect.top;
    LONG dstX = Move->DestRect.left;
    LONG dstY = Move->DestRect.top;
    LONG srcX = Move->SourcePoint.x;
    LONG srcY = Move->SourcePoint.y;
    ULONG dstPitch = MaxW * 4UL;
    ULONG scanoutVa = (SourceId == 0) ? VC7_GPU_VA_SCANOUT0 : VC7_GPU_VA_SCANOUT1;
    BOOLEAN ok = TRUE;

    if (!Ext->TfuReady || !Ext->TfuSelfTestPassed || Ext->TfuBounceVirt == NULL ||
        Ext->TfuIisDiv == 0 || Ext->TfuIocDiv == 0 || dstPitch == 0) {
        return FALSE;
    }
    if (dstX != 0 || srcX != 0 || (ULONG)w != MaxW || h < 16L ||
        dstY < 0 || srcY < 0 || (ULONG)(dstY + h) > MaxH || (ULONG)(srcY + h) > MaxH) {
        return FALSE;
    }
    if ((dstPitch % Ext->TfuIisDiv) != 0 || (dstPitch % Ext->TfuIocDiv) != 0) {
        return FALSE;
    }
    if (InterlockedCompareExchange(&Ext->TfuBusy, 1, 0) != 0) {
        return FALSE;
    }

    if (!Vc7V3dSmsEnsureAwake(Ext)) {
        (VOID)InterlockedExchange(&Ext->TfuBusy, 0);
        return FALSE;
    }

    {
        ULONG maxRows = (ULONG)(Ext->TfuBounceBytes / dstPitch);
        ULONG rows = (ULONG)h;
        ULONG done = 0;
        if (maxRows == 0) {
            Vc7V3dSmsSleep(Ext, FALSE);
            (VOID)InterlockedExchange(&Ext->TfuBusy, 0);
            return FALSE;
        }
        /* Copy src -> Bounce -> dst in chunks respecting overlap order */
        BOOLEAN bottomUp = (dstY > srcY);
        while (done < rows) {
            ULONG chunk = min(rows - done, maxRows);
            ULONG sRow = bottomUp ? ((ULONG)srcY + rows - done - chunk) : ((ULONG)srcY + done);
            ULONG dRow = bottomUp ? ((ULONG)dstY + rows - done - chunk) : ((ULONG)dstY + done);
            if (!Vc7TfuRunCopyWait(Ext, scanoutVa + (ULONG)((SIZE_T)sRow * dstPitch), VC7_GPU_VA_BOUNCE,
                                   MaxW, chunk, dstPitch, dstPitch) ||
                !Vc7TfuRunCopyWait(Ext, VC7_GPU_VA_BOUNCE, scanoutVa + (ULONG)((SIZE_T)dRow * dstPitch),
                                   MaxW, chunk, dstPitch, dstPitch)) {
                ok = FALSE;
                break;
            }
            (VOID)InterlockedIncrement64(&Ext->TfuBlitCount);
            done += chunk;
        }
    }

    Vc7V3dSmsSleep(Ext, FALSE);
    (VOID)InterlockedExchange(&Ext->TfuBusy, 0);
    return ok;
}

static VOID
Vc7MoveScanoutRectIdentity(
    _Inout_ PVC7_SOURCE_STATE Src,
    _In_ ULONG DstPitch,
    _In_ ULONG MaxW,
    _In_ ULONG MaxH,
    _In_ CONST D3DKMT_MOVE_RECT *Move
)
{
    PUCHAR base = (PUCHAR)Src->ScanoutVirt;
    LONG w = Move->DestRect.right - Move->DestRect.left;
    LONG h = Move->DestRect.bottom - Move->DestRect.top;
    LONG dstX = Move->DestRect.left;
    LONG dstY = Move->DestRect.top;
    LONG srcX = Move->SourcePoint.x;
    LONG srcY = Move->SourcePoint.y;

    if (base == NULL || w <= 0 || h <= 0 ||
        dstX < 0 || dstY < 0 || srcX < 0 || srcY < 0 ||
        (ULONG)(dstX + w) > MaxW || (ULONG)(dstY + h) > MaxH ||
        (ULONG)(srcX + w) > MaxW || (ULONG)(srcY + h) > MaxH) {
        return;
    }

    if (dstY < srcY || (dstY == srcY && dstX < srcX)) {
        for (LONG r = 0; r < h; r++) {
            RtlMoveMemory(
                base + (((ULONGLONG)dstY + (ULONGLONG)r) * DstPitch) + ((ULONGLONG)dstX * 4ULL),
                base + (((ULONGLONG)srcY + (ULONGLONG)r) * DstPitch) + ((ULONGLONG)srcX * 4ULL),
                (SIZE_T)w * 4ULL
            );
        }
    } else {
        for (LONG r = h - 1; r >= 0; r--) {
            RtlMoveMemory(
                base + (((ULONGLONG)dstY + (ULONGLONG)r) * DstPitch) + ((ULONGLONG)dstX * 4ULL),
                base + (((ULONGLONG)srcY + (ULONGLONG)r) * DstPitch) + ((ULONGLONG)srcX * 4ULL),
                (SIZE_T)w * 4ULL
            );
        }
    }
}

static LONG
Vc7PresentExceptionFilter(
    _In_ ULONG Code
)
{
    if (Code == STATUS_ACCESS_VIOLATION || Code == STATUS_DATATYPE_MISALIGNMENT) {
        return EXCEPTION_EXECUTE_HANDLER;
    }
    return EXCEPTION_CONTINUE_SEARCH;
}

_Use_decl_annotations_
NTSTATUS
Vc7TfuPresentDisplayOnly(
    PVC7_DEVICE_EXTENSION Ext,
    CONST DXGKARG_PRESENT_DISPLAYONLY *PresentArg
)
{
    PVC7_SOURCE_STATE src;
    ULONG sid;
    ULONG tgtW = 0, tgtH = 0;
    D3DKMDT_VIDPN_PRESENT_PATH_ROTATION effectiveRot;
    BOOLEAN isIdentity;

    if (Ext == NULL || PresentArg == NULL ||
        PresentArg->VidPnSourceId >= VC7_MAX_DISPLAY_TARGETS) {
        return STATUS_INVALID_PARAMETER;
    }

    sid = PresentArg->VidPnSourceId;
    src = &Ext->Sources[sid];
    if (src->ScanoutVirt == NULL || !src->Active) {
        return STATUS_SUCCESS;
    }

    for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
        if ((src->AttachedTargetMask & (1UL << t)) != 0 && Ext->Targets[t].ActiveTiming.HActive > 0) {
            tgtW = Ext->Targets[t].ActiveTiming.HActive;
            tgtH = Ext->Targets[t].ActiveTiming.VActive;
            break;
        }
    }
    if (tgtW == 0 || tgtH == 0) {
        return STATUS_SUCCESS;
    }
    if (((ULONGLONG)tgtW * tgtH * 4ULL) > src->ScanoutAllocBytes) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    effectiveRot = PresentArg->Flags.Rotate ? src->Rotation : D3DKMDT_VPPR_IDENTITY;
    isIdentity   = (effectiveRot == D3DKMDT_VPPR_IDENTITY || effectiveRot == D3DKMDT_VPPR_UNINITIALIZED);

    if (PresentArg->NumMoves > 0 && PresentArg->pMoves != NULL) {
        if (PresentArg->pSource != NULL) {
            /* Single-pass MmCached -> MmWriteCombined avoids double copy on _CCA=0 */
            __try {
                for (ULONG m = 0; m < PresentArg->NumMoves; m++) {
                    Vc7CopyRotatedRect(
                        src,
                        tgtW,
                        tgtH,
                        effectiveRot,
                        (CONST UCHAR *)PresentArg->pSource,
                        PresentArg->Pitch,
                        &PresentArg->pMoves[m].DestRect
                    );
                }
            } __except (Vc7PresentExceptionFilter(GetExceptionCode())) {
                return GetExceptionCode();
            }
        } else if (isIdentity) {
            /* Offload screen-to-screen MoveRects to TFU DMA to avoid stalling on WC CPU reads */
            for (ULONG m = 0; m < PresentArg->NumMoves; m++) {
                if (!Vc7TryTfuMoveRectIdentity(Ext, sid, tgtW, tgtH, &PresentArg->pMoves[m])) {
                    Vc7MoveScanoutRectIdentity(src, tgtW * 4UL, tgtW, tgtH, &PresentArg->pMoves[m]);
                }
            }
        }
    }

    if (PresentArg->NumDirtyRects > 0 && PresentArg->pDirtyRect != NULL && PresentArg->pSource != NULL) {
        __try {
            for (ULONG d = 0; d < PresentArg->NumDirtyRects; d++) {
                Vc7CopyRotatedRect(
                    src,
                    tgtW,
                    tgtH,
                    effectiveRot,
                    (CONST UCHAR *)PresentArg->pSource,
                    PresentArg->Pitch,
                    &PresentArg->pDirtyRect[d]
                );
            }
        } __except (Vc7PresentExceptionFilter(GetExceptionCode())) {
            return GetExceptionCode();
        }
    }

    __dsb(_ARM64_BARRIER_SY);
    return STATUS_SUCCESS;
}
