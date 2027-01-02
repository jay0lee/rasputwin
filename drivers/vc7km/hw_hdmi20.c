/*
 * RasPutWin - BCM2712 Dual HDMI 2.0 (VC6 PHY, SCDC, CSC, PV0/1 & BSC DDC) (hw_hdmi20.c)
 *
 * Implements:
 *   - Native brcmstb-i2c DDC EDID (base + CEA-861 extensions) & HDMI 2.0 SCDC scrambler
 *   - Full EDID/CEA-861 mode parser with safe DMT/CTA fallbacks
 *   - BCM2712 VC6 HDMI PHY PLL & lane driver configuration up to 4Kp60 (594 MHz)
 *   - PixelValve 0/1 & HDMI TX modeset with BCM2712 AXI lockup erratum mitigation
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 */

#include "vc7km.h"

static VOID
Vc7DelayUs(
    _In_ ULONG Microseconds
)
{
    if (KeGetCurrentIrql() == PASSIVE_LEVEL && Microseconds >= 1000UL) {
        LARGE_INTEGER interval;
        interval.QuadPart = -((LONGLONG)Microseconds * 10LL);
        (VOID)KeDelayExecutionThread(KernelMode, FALSE, &interval);
    } else {
        KeStallExecutionProcessor(Microseconds);
    }
}

typedef struct _VC7_HDMI_PORT_SLOTS {
    VC7_MMIO_SLOT Pv;
    VC7_MMIO_SLOT Tx;
    VC7_MMIO_SLOT Dvp;
    VC7_MMIO_SLOT Phy;
    VC7_MMIO_SLOT Rm;
    VC7_MMIO_SLOT Pkt;
    VC7_MMIO_SLOT Csc;
    VC7_MMIO_SLOT Ddc;
    ULONG         DvpClkDisBit;
    ULONG         DvpResetBit;
} VC7_HDMI_PORT_SLOTS;

static const VC7_HDMI_PORT_SLOTS g_HdmiPorts[VC7_MAX_DISPLAY_TARGETS] = {
    {
        Vc7MmioPv0, Vc7MmioHdmi0Tx, Vc7MmioHdmi0Dvp, Vc7MmioHdmi0Phy,
        Vc7MmioHdmi0Rm, Vc7MmioHdmi0Pkt, Vc7MmioHdmi0Csc, Vc7MmioHdmi0Ddc,
        DVP_MISC_HDMI0_CLK_DIS, (1UL << 1)
    },
    {
        Vc7MmioPv1, Vc7MmioHdmi1Tx, Vc7MmioHdmi1Dvp, Vc7MmioHdmi1Phy,
        Vc7MmioHdmi1Rm, Vc7MmioHdmi1Pkt, Vc7MmioHdmi1Csc, Vc7MmioHdmi1Ddc,
        DVP_MISC_HDMI1_CLK_DIS, (1UL << 2)
    }
};

/* BCM2712 VC6 HDMI_PHY_CTL_0..2 / HDMI_PHY_CTL_CK bitfield builders */
#define VC6_PHY_CTL_EXT_CUR(x)          (((ULONG)(x) & 0x0FUL) << 28)
#define VC6_PHY_CTL_SLEW_FAST           (1UL << 26)
#define VC6_PHY_CTL_LDMOS_BIAS(x)       (((ULONG)(x) & 0x03UL) << 23)
#define VC6_PHY_CTL_EXT_HS_EN           (1UL << 20)
#define VC6_PHY_CTL_TERM(x)             (((ULONG)(x) & 0x03UL) << 18)
#define VC6_PHY_CTL_EXT_SRC_EN          (1UL << 17)
#define VC6_PHY_CTL_INT_SRC_EN          (1UL << 16)
#define VC6_PHY_CTL_INT_CUR(x)          (((ULONG)(x) & 0x0FUL) << 12)
#define VC6_PHY_CTL_INT_HS_EN           (1UL << 11)
#define VC6_PHY_CTL_MAIN_TAP(x)         (((ULONG)(x) & 0x07UL) <<  8)

/* Pre-packed 32-bit HDMI_PHY_CTL register presets across HDMI 1.4 / HDMI 2.0 TMDS bands */
#define VC6_PHY_DATA_LOW_222MHZ         (VC6_PHY_CTL_EXT_CUR(8)  | VC6_PHY_CTL_LDMOS_BIAS(1) | \
                                         VC6_PHY_CTL_EXT_SRC_EN  | VC6_PHY_CTL_INT_CUR(8)    | \
                                         VC6_PHY_CTL_MAIN_TAP(7))
#define VC6_PHY_CLK_LOW_222MHZ          VC6_PHY_DATA_LOW_222MHZ

#define VC6_PHY_DATA_HDMI14_297MHZ      (VC6_PHY_CTL_EXT_CUR(12) | VC6_PHY_CTL_LDMOS_BIAS(1) | \
                                         VC6_PHY_CTL_TERM(1)     | VC6_PHY_CTL_EXT_SRC_EN    | \
                                         VC6_PHY_CTL_INT_SRC_EN)
#define VC6_PHY_CLK_HDMI14_297MHZ       (VC6_PHY_DATA_HDMI14_297MHZ | VC6_PHY_CTL_INT_HS_EN)

#define VC6_PHY_DATA_HDMI20_600MHZ      (VC6_PHY_CTL_EXT_CUR(8)  | VC6_PHY_CTL_SLEW_FAST     | \
                                         VC6_PHY_CTL_LDMOS_BIAS(1) | VC6_PHY_CTL_TERM(3)     | \
                                         VC6_PHY_CTL_EXT_SRC_EN  | VC6_PHY_CTL_INT_SRC_EN    | \
                                         VC6_PHY_CTL_INT_CUR(8)  | VC6_PHY_CTL_MAIN_TAP(7))
#define VC6_PHY_CLK_HDMI20_600MHZ       (VC6_PHY_DATA_HDMI20_600MHZ | VC6_PHY_CTL_EXT_HS_EN  | \
                                         VC6_PHY_CTL_INT_HS_EN)

#define VC6_HDMI_XOSC_HZ                54000000ULL
#define VC6_VCO_MIN_TENTH_HZ            800000000ULL   /* 8.0 GHz / 10 bits-per-symbol */
#define VC6_VCO_MAX_TENTH_HZ            1200000000ULL  /* 12.0 GHz / 10 bits-per-symbol */

/* CEA-861-G RGB quantization constants in HDMI TX CSC fixed-point (S2.13 gain, S1.14 offset) */
#define VC7_CSC_GAIN_UNITY_S2_13        0x2000UL       /* 1.0     * 2^13 */
#define VC7_CSC_GAIN_LIMITED_S2_13      0x1B80UL       /* 220/256 * 2^13 */
#define VC7_CSC_OFFSET_LIMITED_S1_14    0x0400UL       /*  16/256 * 2^14 */

/* Fallback / standard DMT & CTA timings (RGB 8-bpc) */
static const VC7_DISPLAY_TIMING g_StandardTimings[] = {
    /* 1280x720@60 (CEA VIC 4) */
    { 1280, 110, 40, 220, 1650,  720,  5, 5, 20,  750,  74250000, 60000, 1000, TRUE, TRUE, FALSE, FALSE, 4 },
    /* 1920x1080@60 (CEA VIC 16) */
    { 1920,  88, 44, 148, 2200, 1080,  4, 5, 36, 1125, 148500000, 60000, 1000, TRUE, TRUE, FALSE, FALSE, 16 },
    /* 1920x1080@30 (CEA VIC 34) */
    { 1920,  88, 44, 148, 2200, 1080,  4, 5, 36, 1125,  74250000, 30000, 1000, TRUE, TRUE, FALSE, FALSE, 34 },
    /* 1280x720@50 (CEA VIC 19) */
    { 1280, 440, 40, 220, 1980,  720,  5, 5, 20,  750,  74250000, 50000, 1000, TRUE, TRUE, FALSE, FALSE, 19 },
    /* 1024x768@60 (DMT 16) */
    { 1024,  24, 136, 160, 1344,  768,  3, 6, 29,  806,  65000000, 60000, 1000, FALSE, FALSE, FALSE, FALSE, 0 },
    /* 800x600@60 (DMT 9) */
    {  800,  40, 128,  88, 1056,  600,  1, 4, 23,  628,  40000000, 60000, 1000, TRUE, TRUE, FALSE, FALSE, 0 },
    /* 640x480@60 (CEA VIC 1 / DMT 4) */
    {  640,  16,  96,  48,  800,  480, 10, 2, 33,  525,  25175000, 60000, 1000, FALSE, FALSE, FALSE, FALSE, 1 },
    /* 2560x1440@60 (CVT-RB) */
    { 2560,  48,  32,  80, 2720, 1440,  3, 5, 33, 1481, 241500000, 60000, 1000, TRUE, FALSE, FALSE, FALSE, 0 },
    /* 3840x2160@30 (CEA VIC 95) */
    { 3840, 176,  88, 296, 4400, 2160,  8, 10, 72, 2250, 297000000, 30000, 1000, TRUE, TRUE, FALSE, FALSE, 95 },
    /* 3840x2160@60 (CEA VIC 97, > 340 MHz requires SCDC scrambling) */
    { 3840, 176,  88, 296, 4400, 2160,  8, 10, 72, 2250, 594000000, 60000, 1000, TRUE, TRUE, FALSE, FALSE, 97 }
};

_Use_decl_annotations_
BOOLEAN
Vc7HdmiFindTimingForMode(
    const VC7_DEVICE_EXTENSION *Ext,
    ULONG TargetId,
    ULONG Width,
    ULONG Height,
    ULONG Hz,
    PVC7_DISPLAY_TIMING OutTiming
)
{
    RtlZeroMemory(OutTiming, sizeof(*OutTiming));
    if (Ext == NULL || TargetId >= VC7_MAX_DISPLAY_TARGETS) {
        return FALSE;
    }

    {
        const VC7_TARGET_STATE *tgt = &Ext->Targets[TargetId];
        for (ULONG pass = 0; pass < 2; pass++) {
            const VC7_DISPLAY_TIMING *arr = (pass == 0) ? tgt->Modes : g_StandardTimings;
            ULONG cnt = (pass == 0) ? tgt->ModeCount : RTL_NUMBER_OF(g_StandardTimings);
            for (ULONG i = 0; i < cnt; i++) {
                if (arr[i].HActive == Width && arr[i].VActive == Height) {
                    ULONG mHz = (arr[i].VSyncFreqDen != 0)
                                    ? (ULONG)(((ULONGLONG)arr[i].VSyncFreqNum) / arr[i].VSyncFreqDen)
                                    : 60UL;
                    if (Hz == 0 || mHz == Hz) {
                        *OutTiming = arr[i];
                        return TRUE;
                    }
                }
            }
        }
    }
    return FALSE;
}

/* =========================================================================
 * brcmstb-i2c DDC & SCDC Transactions (PASSIVE_LEVEL polling)
 * ========================================================================= */
_IRQL_requires_max_(PASSIVE_LEVEL)
static NTSTATUS
Vc7DdcWaitIdle(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ VC7_MMIO_SLOT DdcSlot
)
{
    for (ULONG tries = 0; tries < 2500; tries++) {
        if ((Vc7MmioRead32(Ext, DdcSlot, BSC_IIC_ENABLE) & BSC_IIC_INTRP) == 0) {
            return STATUS_SUCCESS;
        }
        KeStallExecutionProcessor(20);
    }
    return STATUS_IO_TIMEOUT;
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static NTSTATUS
Vc7DdcTransferChunkEx(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ VC7_MMIO_SLOT DdcSlot,
    _In_ UCHAR Addr7,
    _In_ BOOLEAN IsRead,
    _Inout_updates_bytes_(Len) PUCHAR Buf,
    _In_ ULONG Len,
    _In_ ULONG CondFlags,
    _In_ BOOLEAN SendAddr,
    _In_ ULONG SclSel,
    _Out_opt_ PULONG OutLastIic
)
{
    NTSTATUS status;
    ULONG ctlReg = SclSel | BSC_CTL_DIV_CLK | (IsRead ? BSC_CTL_DTF_RD : BSC_CTL_DTF_WR);
    ULONG lastIic = 0UL;

    if (OutLastIic != NULL) {
        *OutLastIic = 0UL;
    }
    if (Len == 0 || Len > 32) {
        return STATUS_INVALID_PARAMETER;
    }

    status = Vc7DdcWaitIdle(Ext, DdcSlot);
    if (!NT_SUCCESS(status)) {
        lastIic = Vc7MmioRead32(Ext, DdcSlot, BSC_IIC_ENABLE);
        if (OutLastIic != NULL) {
            *OutLastIic = lastIic;
        }
        Vc7MmioWrite32(Ext, DdcSlot, BSC_CNT_REG, 0);
        Vc7MmioWrite32(Ext, DdcSlot, BSC_IIC_ENABLE, 0);
        return status;
    }

    /* Clear any lingering INTRP bit without dropping held NOSTOP bus state */
    Vc7MmioWrite32(Ext, DdcSlot, BSC_IIC_ENABLE, (CondFlags & ~BSC_IIC_ENABLE_BIT));

    Vc7MmioWrite32(Ext, DdcSlot, BSC_CTLHI_REG, BSC_CTLHI_DATAREG_SIZE4 | BSC_CTLHI_WAIT_EN);
    Vc7MmioWrite32(Ext, DdcSlot, BSC_CTL_REG, ctlReg);

    if (SendAddr) {
        Vc7MmioWrite32(Ext, DdcSlot, BSC_CHIP_ADDRESS, ((ULONG)Addr7 << 1));
    }

    Vc7MmioWrite32(Ext, DdcSlot, BSC_CNT_REG, Len & 0x3FUL);

    if (!IsRead) {
        for (ULONG cnt = 0, idx = 0; cnt < Len; cnt += 4, idx++) {
            ULONG word = 0;
            for (ULONG b = 0; b < 4 && (cnt + b) < Len; b++) {
                word |= ((ULONG)Buf[cnt + b]) << (b * 8);
            }
            Vc7MmioWrite32(Ext, DdcSlot, BSC_DATA_IN(idx), word);
        }
    }

    Vc7MmioWrite32(Ext, DdcSlot, BSC_IIC_ENABLE, CondFlags | BSC_IIC_ENABLE_BIT);

    status = STATUS_IO_TIMEOUT;
    for (ULONG tries = 0; tries < 2500; tries++) {
        ULONG iic = Vc7MmioRead32(Ext, DdcSlot, BSC_IIC_ENABLE);
        lastIic = iic;
        if ((iic & BSC_IIC_INTRP) != 0) {
            if ((iic & BSC_IIC_NOACK) != 0) {
                status = STATUS_NO_SUCH_DEVICE;
            } else {
                status = STATUS_SUCCESS;
            }
            break;
        }
        KeStallExecutionProcessor(20);
    }

    if (OutLastIic != NULL) {
        *OutLastIic = lastIic;
    }

    if (NT_SUCCESS(status) && IsRead) {
        for (ULONG cnt = 0, idx = 0; cnt < Len; cnt += 4, idx++) {
            ULONG word = Vc7MmioRead32(Ext, DdcSlot, BSC_DATA_OUT(idx));
            for (ULONG b = 0; b < 4 && (cnt + b) < Len; b++) {
                Buf[cnt + b] = (UCHAR)((word >> (b * 8)) & 0xFFUL);
            }
        }
    }

    if (!NT_SUCCESS(status) || (CondFlags & BSC_IIC_NOSTOP) == 0) {
        Vc7MmioWrite32(Ext, DdcSlot, BSC_CNT_REG, 0);
        Vc7MmioWrite32(Ext, DdcSlot, BSC_IIC_ENABLE, 0);
    }
    return status;
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static NTSTATUS
Vc7DdcTransferChunk(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ VC7_MMIO_SLOT DdcSlot,
    _In_ UCHAR Addr7,
    _In_ BOOLEAN IsRead,
    _Inout_updates_bytes_(Len) PUCHAR Buf,
    _In_ ULONG Len,
    _In_ ULONG CondFlags,
    _In_ BOOLEAN SendAddr,
    _Out_opt_ PULONG OutLastIic
)
{
    return Vc7DdcTransferChunkEx(
        Ext, DdcSlot, Addr7, IsRead, Buf, Len, CondFlags, SendAddr, BSC_CTL_SCL_SEL_97K, OutLastIic
    );
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static NTSTATUS
Vc7DdcReadEdidBlockOnce(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ ULONG TargetId,
    _In_ ULONG BlockIndex,
    _In_ ULONG ChunkBytes,
    _In_ BOOLEAN UseRepeatedStart,
    _In_ ULONG SclSel,
    _In_ ULONG InterChunkDelayUs,
    _Out_writes_bytes_(VC7_EDID_BLOCK_SIZE) PUCHAR OutBlock,
    _Out_opt_ PULONG OutLastIic,
    _Out_opt_ PULONG OutFailStage
)
{
    static const UCHAR edidHdr[8] = { 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00 };
    VC7_MMIO_SLOT ddc = g_HdmiPorts[TargetId].Ddc;
    UCHAR seg = (UCHAR)(BlockIndex >> 1);
    UCHAR off = (UCHAR)((BlockIndex & 1UL) * VC7_EDID_BLOCK_SIZE);
    NTSTATUS status = STATUS_SUCCESS;
    ULONG sum = 0;
    ULONG lastIic = 0UL;
    ULONG failStage = 0UL;

    RtlZeroMemory(OutBlock, VC7_EDID_BLOCK_SIZE);
    if (OutLastIic != NULL) {
        *OutLastIic = 0UL;
    }
    if (OutFailStage != NULL) {
        *OutFailStage = 0UL;
    }

    for (ULONG pos = 0; pos < VC7_EDID_BLOCK_SIZE; pos += ChunkBytes) {
        UCHAR curOff = (UCHAR)(off + pos);

        if (UseRepeatedStart) {
            if (seg != 0) {
                failStage = 1UL;
                status = Vc7DdcTransferChunkEx(Ext, ddc, 0x30, FALSE, &seg, 1, BSC_IIC_NOSTOP, TRUE, SclSel, &lastIic);
                if (NT_SUCCESS(status)) {
                    failStage = 2UL;
                    status = Vc7DdcTransferChunkEx(Ext, ddc, 0x50, FALSE, &curOff, 1, BSC_IIC_RESTART | BSC_IIC_NOSTOP, TRUE, SclSel, &lastIic);
                }
            } else {
                failStage = 2UL;
                status = Vc7DdcTransferChunkEx(Ext, ddc, 0x50, FALSE, &curOff, 1, BSC_IIC_NOSTOP, TRUE, SclSel, &lastIic);
            }
            if (NT_SUCCESS(status)) {
                failStage = 3UL;
                status = Vc7DdcTransferChunkEx(Ext, ddc, 0x50, TRUE, &OutBlock[pos], ChunkBytes, BSC_IIC_RESTART, TRUE, SclSel, &lastIic);
            }
        } else {
            if (seg != 0) {
                failStage = 1UL;
                status = Vc7DdcTransferChunkEx(Ext, ddc, 0x30, FALSE, &seg, 1, 0, TRUE, SclSel, &lastIic);
            }
            if (NT_SUCCESS(status)) {
                failStage = 4UL;
                status = Vc7DdcTransferChunkEx(Ext, ddc, 0x50, FALSE, &curOff, 1, 0, TRUE, SclSel, &lastIic);
            }
            if (NT_SUCCESS(status)) {
                if (InterChunkDelayUs > 0UL) {
                    Vc7DelayUs(InterChunkDelayUs);
                }
                failStage = 5UL;
                status = Vc7DdcTransferChunkEx(Ext, ddc, 0x50, TRUE, &OutBlock[pos], ChunkBytes, 0, TRUE, SclSel, &lastIic);
            }
        }

        if (!NT_SUCCESS(status)) {
            if (OutLastIic != NULL) {
                *OutLastIic = lastIic;
            }
            if (OutFailStage != NULL) {
                *OutFailStage = failStage;
            }
            return status;
        }
        if (InterChunkDelayUs > 0UL) {
            Vc7DelayUs(InterChunkDelayUs);
        }
    }

    if (OutLastIic != NULL) {
        *OutLastIic = lastIic;
    }

    if (BlockIndex == 0 && RtlCompareMemory(OutBlock, edidHdr, sizeof(edidHdr)) != sizeof(edidHdr)) {
        if (OutFailStage != NULL) {
            *OutFailStage = 6UL;
        }
        return STATUS_CRC_ERROR;
    }

    for (ULONG i = 0; i < VC7_EDID_BLOCK_SIZE; i++) {
        sum += OutBlock[i];
    }
    if ((sum & 0xFFUL) != 0) {
        if (OutFailStage != NULL) {
            *OutFailStage = 7UL;
        }
        return STATUS_CRC_ERROR;
    }
    return STATUS_SUCCESS;
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static NTSTATUS
Vc7DdcReadEdidBlock(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ ULONG TargetId,
    _In_ ULONG BlockIndex,
    _Out_writes_bytes_(VC7_EDID_BLOCK_SIZE) PUCHAR OutBlock,
    _Out_opt_ PULONG OutLastIic,
    _Out_opt_ PULONG OutFailStage
)
{
    VC7_MMIO_SLOT ddc = g_HdmiPorts[TargetId].Ddc;
    NTSTATUS status;

    /* Strategy 1 (Mode A): 32-byte repeated-START (NOSTOP + RESTART) @ 97 kHz */
    status = Vc7DdcReadEdidBlockOnce(
        Ext, TargetId, BlockIndex, 32UL, TRUE, BSC_CTL_SCL_SEL_97K, 0UL,
        OutBlock, OutLastIic, OutFailStage
    );
    if (NT_SUCCESS(status)) {
        return STATUS_SUCCESS;
    }

    /* Strategy 2 (Mode B): 16-byte standard STOP+START @ 97 kHz (handles sinks/adapters
     * that ACK Mode A with shifted/corrupt bytes or dislike held NOSTOP) */
    Vc7MmioWrite32(Ext, ddc, BSC_CNT_REG, 0);
    Vc7MmioWrite32(Ext, ddc, BSC_IIC_ENABLE, 0);
    Vc7DelayUs(500);
    status = Vc7DdcReadEdidBlockOnce(
        Ext, TargetId, BlockIndex, 16UL, FALSE, BSC_CTL_SCL_SEL_97K, 200UL,
        OutBlock, OutLastIic, OutFailStage
    );
    if (NT_SUCCESS(status)) {
        return STATUS_SUCCESS;
    }

    /* Strategy 3 (Mode C): 8-byte standard STOP+START @ 93 kHz with 500 us settle */
    Vc7MmioWrite32(Ext, ddc, BSC_CNT_REG, 0);
    Vc7MmioWrite32(Ext, ddc, BSC_IIC_ENABLE, 0);
    Vc7DelayUs(500);
    return Vc7DdcReadEdidBlockOnce(
        Ext, TargetId, BlockIndex, 8UL, FALSE, BSC_CTL_SCL_SEL_93K, 500UL,
        OutBlock, OutLastIic, OutFailStage
    );
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static VOID
Vc7ScdcWriteByte(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ ULONG TargetId,
    _In_ UCHAR RegOffset,
    _In_ UCHAR Value
)
{
    UCHAR payload[2];
    payload[0] = RegOffset;
    payload[1] = Value;
    (VOID)Vc7DdcTransferChunk(Ext, g_HdmiPorts[TargetId].Ddc, 0x54, FALSE, payload, 2, 0, TRUE, NULL);
}

/* =========================================================================
 * EDID + CEA-861 Parser
 * ========================================================================= */
static VOID
Vc7AddTimingUnique(
    _Inout_ PVC7_TARGET_STATE Tgt,
    _In_ const VC7_DISPLAY_TIMING *Timing
)
{
    if (Timing->HActive < 640 || Timing->HActive > VC7_MAX_WIDTH ||
        Timing->VActive < 480 || Timing->VActive > VC7_MAX_HEIGHT ||
        Timing->PixelClockHz == 0 || Timing->PixelClockHz > 600000000UL ||
        Timing->Interlaced) {
        return;
    }

    for (ULONG i = 0; i < Tgt->ModeCount; i++) {
        VC7_DISPLAY_TIMING *e = &Tgt->Modes[i];
        if (e->HActive == Timing->HActive &&
            e->VActive == Timing->VActive &&
            e->VSyncFreqNum == Timing->VSyncFreqNum &&
            e->VSyncFreqDen == Timing->VSyncFreqDen) {
            if (Timing->Preferred && !e->Preferred) {
                *e = *Timing;
            }
            return;
        }
    }

    if (Tgt->ModeCount < VC7_MAX_PARSED_MODES) {
        Tgt->Modes[Tgt->ModeCount++] = *Timing;
    }
}

static VOID
Vc7ParseEdidDtd(
    _In_reads_bytes_(18) const UCHAR *Dtd,
    _In_ BOOLEAN Preferred,
    _Out_ PVC7_DISPLAY_TIMING Out
)
{
    ULONG pclk10k = ((ULONG)Dtd[1] << 8) | Dtd[0];
    ULONG hActive = (ULONG)Dtd[2] | (((ULONG)(Dtd[4] >> 4) & 0x0FUL) << 8);
    ULONG hBlank  = (ULONG)Dtd[3] | (((ULONG)(Dtd[4] & 0x0FUL)) << 8);
    ULONG vActive = (ULONG)Dtd[5] | (((ULONG)(Dtd[7] >> 4) & 0x0FUL) << 8);
    ULONG vBlank  = (ULONG)Dtd[6] | (((ULONG)(Dtd[7] & 0x0FUL)) << 8);
    ULONG hfp     = (ULONG)Dtd[8] | (((ULONG)(Dtd[11] >> 6) & 0x03UL) << 8);
    ULONG hsw     = (ULONG)Dtd[9] | (((ULONG)(Dtd[11] >> 4) & 0x03UL) << 8);
    ULONG vfp     = ((ULONG)(Dtd[10] >> 4) & 0x0FUL) | (((ULONG)(Dtd[11] >> 2) & 0x03UL) << 4);
    ULONG vsw     = ((ULONG)Dtd[10] & 0x0FUL) | (((ULONG)(Dtd[11] & 0x03UL)) << 4);
    ULONG flags   = Dtd[17];

    RtlZeroMemory(Out, sizeof(*Out));
    if (pclk10k == 0 || hActive == 0 || vActive == 0 || hBlank <= (hfp + hsw) || vBlank <= (vfp + vsw)) {
        return;
    }

    Out->HActive       = hActive;
    Out->HFrontPorch   = hfp;
    Out->HSyncWidth    = hsw;
    Out->HBackPorch    = hBlank - hfp - hsw;
    Out->HTotal        = hActive + hBlank;
    Out->VActive       = vActive;
    Out->VFrontPorch   = vfp;
    Out->VSyncWidth    = vsw;
    Out->VBackPorch    = vBlank - vfp - vsw;
    Out->VTotal        = vActive + vBlank;
    Out->PixelClockHz  = pclk10k * 10000UL;
    Out->Interlaced    = (flags & 0x80UL) ? TRUE : FALSE;
    Out->Preferred     = Preferred;

    /* Sync polarities (digital separate sync: bits 4:3 = 3) */
    if ((flags & 0x18UL) == 0x18UL) {
        Out->VSyncPositive = (flags & 0x04UL) ? TRUE : FALSE;
        Out->HSyncPositive = (flags & 0x02UL) ? TRUE : FALSE;
    } else {
        Out->VSyncPositive = TRUE;
        Out->HSyncPositive = TRUE;
    }

    {
        ULONGLONG hzRounded = ((ULONGLONG)Out->PixelClockHz + ((ULONGLONG)Out->HTotal * Out->VTotal / 2ULL)) /
                              ((ULONGLONG)Out->HTotal * Out->VTotal);
        if (hzRounded == 59 || hzRounded == 60) {
            Out->VSyncFreqNum = 60000;
            Out->VSyncFreqDen = 1000;
        } else {
            Out->VSyncFreqNum = (ULONG)(hzRounded * 1000ULL);
            Out->VSyncFreqDen = 1000;
        }
    }
}

static VOID
Vc7AddByVic(
    _Inout_ PVC7_TARGET_STATE Tgt,
    _In_ UCHAR Vic
)
{
    for (ULONG i = 0; i < RTL_NUMBER_OF(g_StandardTimings); i++) {
        if (g_StandardTimings[i].CeaVic == Vic) {
            Vc7AddTimingUnique(Tgt, &g_StandardTimings[i]);
            return;
        }
    }
}

static BOOLEAN
Vc7TryExtractMonitorName(
    _In_reads_bytes_(18) const UCHAR *Desc,
    _Out_writes_(VC7_HDMI_MONITOR_NAME_CHARS) PWCHAR OutName
)
{
    ULONG len = 0;

    RtlZeroMemory(OutName, sizeof(WCHAR) * VC7_HDMI_MONITOR_NAME_CHARS);
    if (Desc[0] != 0x00U || Desc[1] != 0x00U || Desc[2] != 0x00U || Desc[3] != 0xFCU) {
        return FALSE;
    }

    for (ULONG i = 5UL; i < 18UL && len < (VC7_HDMI_MONITOR_NAME_CHARS - 1UL); i++) {
        UCHAR ch = Desc[i];
        if (ch == 0x00U || ch == 0x0AU || ch == 0x0DU) {
            break;
        }
        if (ch >= 0x20U && ch <= 0x7EU) {
            OutName[len++] = (WCHAR)ch;
        }
    }

    while (len > 0UL && OutName[len - 1UL] == L' ') {
        OutName[--len] = L'\0';
    }
    return (len > 0UL) ? TRUE : FALSE;
}

static VOID
Vc7SetDefaultMonitorName(
    _In_ ULONG PortId,
    _Out_writes_(VC7_HDMI_MONITOR_NAME_CHARS) PWCHAR OutName
)
{
    RtlZeroMemory(OutName, sizeof(WCHAR) * VC7_HDMI_MONITOR_NAME_CHARS);
    OutName[0] = L'H';
    OutName[1] = L'D';
    OutName[2] = L'M';
    OutName[3] = L'I';
    OutName[4] = L' ';
    OutName[5] = (PortId == 0UL) ? L'0' : L'1';
    OutName[6] = L'\0';
}

static VOID
Vc7ParseEdidModes(
    _Inout_ PVC7_TARGET_STATE Tgt,
    _In_ ULONG PortId
)
{
    const UCHAR *base = Tgt->EdidRaw;
    static const UCHAR edidHdr[8] = { 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00 };
    BOOLEAN foundMonitorName = FALSE;
    BOOLEAN ceaBasicAudio    = FALSE;
    BOOLEAN hasLpcmSad       = FALSE;
    ULONG   lpcmRatesMask    = 0UL;
    ULONG   lpcmBitsMask     = 0UL;
    UCHAR   maxLpcmCh        = 0U;

    Tgt->ModeCount    = 0;
    Tgt->IsHdmiSink   = FALSE;
    Tgt->SupportsScdc = FALSE;

    RtlZeroMemory(&Tgt->EldInfo, sizeof(Tgt->EldInfo));
    Tgt->EldInfo.PortId = PortId;
    Vc7SetDefaultMonitorName(PortId, Tgt->EldInfo.MonitorName);

    if (Tgt->EdidSize >= VC7_EDID_BLOCK_SIZE &&
        RtlCompareMemory(base, edidHdr, 8) == 8) {
        Tgt->EldInfo.ManufacturerId = ((USHORT)base[0x08] << 8) | (USHORT)base[0x09];
        Tgt->EldInfo.ProductId      = (USHORT)base[0x0A] | ((USHORT)base[0x0B] << 8);

        /* 4 Base DTD / Display descriptors */
        for (ULONG i = 0; i < 4; i++) {
            const UCHAR *desc = &base[0x36 + i * 18];
            VC7_DISPLAY_TIMING dtd;
            Vc7ParseEdidDtd(desc, (i == 0) ? TRUE : FALSE, &dtd);
            Vc7AddTimingUnique(Tgt, &dtd);
            if (!foundMonitorName && Vc7TryExtractMonitorName(desc, Tgt->EldInfo.MonitorName)) {
                foundMonitorName = TRUE;
            }
        }

        /* Established timings for 640x480@60, 800x600@60, 1024x768@60 */
        if (base[0x23] & 0x20) { Vc7AddTimingUnique(Tgt, &g_StandardTimings[6]); }
        if (base[0x23] & 0x01) { Vc7AddTimingUnique(Tgt, &g_StandardTimings[5]); }
        if (base[0x24] & 0x08) { Vc7AddTimingUnique(Tgt, &g_StandardTimings[4]); }

        /* CEA-861 extension blocks */
        ULONG blocks = Tgt->EdidSize / VC7_EDID_BLOCK_SIZE;
        for (ULONG b = 1; b < blocks; b++) {
            const UCHAR *ext = &Tgt->EdidRaw[b * VC7_EDID_BLOCK_SIZE];
            if (ext[0] != 0x02) {
                continue;
            }
            if ((ext[3] & 0x40U) != 0U) {
                ceaBasicAudio = TRUE;
            }
            ULONG dtdStart = ext[2];
            if (dtdStart > 4 && dtdStart <= VC7_EDID_BLOCK_SIZE) {
                ULONG p = 4;
                while (p < dtdStart) {
                    UCHAR tag = (ext[p] >> 5) & 0x07;
                    UCHAR len = ext[p] & 0x1F;
                    if (p + 1 + len > dtdStart) {
                        break;
                    }
                    if (tag == 1) {
                        /* Audio Data Block (3-byte Short Audio Descriptors) */
                        for (ULONG k = 0; (k + 3UL) <= (ULONG)len; k += 3UL) {
                            UCHAR b1      = ext[p + 1UL + k];
                            UCHAR b2      = ext[p + 2UL + k];
                            UCHAR b3      = ext[p + 3UL + k];
                            UCHAR fmtCode = (UCHAR)((b1 >> 3) & 0x0FU);
                            UCHAR maxCh   = (UCHAR)((b1 & 0x07U) + 1U);
                            UCHAR rates   = (UCHAR)(b2 & 0x7FU);
                            if (Tgt->EldInfo.SadCount < VC7_HDMI_MAX_SADS) {
                                VC7_HDMI_SAD *sad = &Tgt->EldInfo.Sads[Tgt->EldInfo.SadCount++];
                                sad->FormatCode  = fmtCode;
                                sad->MaxChannels = maxCh;
                                sad->RatesMask   = rates;
                                sad->Byte3       = b3;
                            }
                            if (fmtCode == 1U && rates != 0U) {
                                hasLpcmSad = TRUE;
                                lpcmRatesMask |= (ULONG)rates;
                                lpcmBitsMask  |= (ULONG)(b3 & 0x07U);
                                if (maxCh > maxLpcmCh) {
                                    maxLpcmCh = maxCh;
                                }
                            }
                        }
                    } else if (tag == 2) {
                        /* Video Data Block (VIC list) */
                        for (ULONG k = 0; k < len; k++) {
                            Vc7AddByVic(Tgt, (UCHAR)(ext[p + 1 + k] & 0x7F));
                        }
                    } else if (tag == 3 && len >= 3) {
                        if (ext[p + 1] == 0x03 && ext[p + 2] == 0x0C && ext[p + 3] == 0x00) {
                            Tgt->IsHdmiSink = TRUE;
                        } else if (ext[p + 1] == 0xD8 && ext[p + 2] == 0x5D && ext[p + 3] == 0xC4) {
                            Tgt->IsHdmiSink = TRUE;
                            if (len >= 6 && ((ext[p + 6] & 0x80) != 0 || ext[p + 5] > 68)) {
                                Tgt->SupportsScdc = TRUE;
                            }
                        }
                    } else if (tag == 4 && len >= 1) {
                        /* Speaker Allocation Data Block */
                        Tgt->EldInfo.SpeakerAllocMask = (UCHAR)(ext[p + 1UL] & 0x7FU);
                    }
                    p += 1 + len;
                }
            }
            if (dtdStart >= 4) {
                for (ULONG pos = dtdStart; pos + 18 <= VC7_EDID_BLOCK_SIZE; pos += 18) {
                    VC7_DISPLAY_TIMING dtd;
                    Vc7ParseEdidDtd(&ext[pos], FALSE, &dtd);
                    Vc7AddTimingUnique(Tgt, &dtd);
                    if (!foundMonitorName && Vc7TryExtractMonitorName(&ext[pos], Tgt->EldInfo.MonitorName)) {
                        foundMonitorName = TRUE;
                    }
                }
            }
        }
    }

    /* Always keep 1280x720@60, 1024x768@60, 800x600@60, 640x480@60 available if sink is connected */
    if (Tgt->ModeCount == 0) {
        Tgt->IsHdmiSink = TRUE;
    }
    Vc7AddTimingUnique(Tgt, &g_StandardTimings[0]);
    Vc7AddTimingUnique(Tgt, &g_StandardTimings[4]);
    Vc7AddTimingUnique(Tgt, &g_StandardTimings[5]);
    Vc7AddTimingUnique(Tgt, &g_StandardTimings[6]);

    Tgt->EldInfo.IsHdmiSink = Tgt->IsHdmiSink;
    Tgt->EldInfo.BasicAudio = ceaBasicAudio;

    if (Tgt->IsHdmiSink && !Tgt->VirtualConnected && (ceaBasicAudio || hasLpcmSad)) {
        if (ceaBasicAudio) {
            lpcmRatesMask |= (VC7_AUD_RATE_32000 | VC7_AUD_RATE_44100 | VC7_AUD_RATE_48000);
            lpcmBitsMask  |= (VC7_AUD_BITS_16 | VC7_AUD_BITS_20 | VC7_AUD_BITS_24);
            if (maxLpcmCh < 2U) {
                maxLpcmCh = 2U;
            }
        }
        if (lpcmBitsMask == 0UL) {
            lpcmBitsMask = VC7_AUD_BITS_16;
        }
        if (maxLpcmCh < 2U) {
            maxLpcmCh = 2U;
        } else if (maxLpcmCh > 8U) {
            maxLpcmCh = 8U;
        }
        if (Tgt->EldInfo.SpeakerAllocMask == 0U) {
            Tgt->EldInfo.SpeakerAllocMask = 0x01U; /* FL/FR */
        }
        Tgt->EldInfo.HasAudio           = TRUE;
        Tgt->EldInfo.MaxLpcmChannels    = maxLpcmCh;
        Tgt->EldInfo.SupportedRatesMask = lpcmRatesMask;
        Tgt->EldInfo.SupportedBitsMask  = lpcmBitsMask;
    }
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static VOID
Vc7ReadTestRegistryOverrides(
    _Inout_ PVC7_DEVICE_EXTENSION Ext
)
{
    UNICODE_STRING keyPath;
    OBJECT_ATTRIBUTES oa;
    HANDLE hKey = NULL;
    NTSTATUS status;

    Ext->TestForceHpdMask       = 0;
    Ext->TestSimulateNoHpd      = FALSE;
    Ext->TestSimulateNoEdid     = FALSE;
    Ext->HeadlessVirtualDisplay = FALSE;

    RtlInitUnicodeString(
        &keyPath,
        L"\\Registry\\Machine\\SYSTEM\\CurrentControlSet\\Services\\vc7km\\Parameters"
    );
    InitializeObjectAttributes(&oa, &keyPath, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);

    status = ZwOpenKey(&hKey, KEY_READ, &oa);
    if (!NT_SUCCESS(status)) {
        return;
    }

    {
        UNICODE_STRING valName;
        union {
            KEY_VALUE_PARTIAL_INFORMATION Info;
            UCHAR Raw[sizeof(KEY_VALUE_PARTIAL_INFORMATION) + 16];
        } kv;
        ULONG resLen = 0;

        RtlZeroMemory(&kv, sizeof(kv));
        RtlInitUnicodeString(&valName, L"HeadlessVirtualDisplay");
        if (NT_SUCCESS(ZwQueryValueKey(hKey, &valName, KeyValuePartialInformation, &kv, sizeof(kv), &resLen)) &&
            kv.Info.Type == REG_DWORD && kv.Info.DataLength >= sizeof(ULONG)) {
            ULONG v = 0;
            RtlCopyMemory(&v, kv.Info.Data, sizeof(ULONG));
            Ext->HeadlessVirtualDisplay = (v != 0UL) ? TRUE : FALSE;
        }

        RtlZeroMemory(&kv, sizeof(kv));
        RtlInitUnicodeString(&valName, L"TestSimulateNoHpd");
        if (NT_SUCCESS(ZwQueryValueKey(hKey, &valName, KeyValuePartialInformation, &kv, sizeof(kv), &resLen)) &&
            kv.Info.Type == REG_DWORD && kv.Info.DataLength >= sizeof(ULONG)) {
            ULONG v = 0;
            RtlCopyMemory(&v, kv.Info.Data, sizeof(ULONG));
            Ext->TestSimulateNoHpd = (v != 0UL) ? TRUE : FALSE;
        }

        RtlZeroMemory(&kv, sizeof(kv));
        RtlInitUnicodeString(&valName, L"TestSimulateNoEdid");
        if (NT_SUCCESS(ZwQueryValueKey(hKey, &valName, KeyValuePartialInformation, &kv, sizeof(kv), &resLen)) &&
            kv.Info.Type == REG_DWORD && kv.Info.DataLength >= sizeof(ULONG)) {
            ULONG v = 0;
            RtlCopyMemory(&v, kv.Info.Data, sizeof(ULONG));
            Ext->TestSimulateNoEdid = (v != 0UL) ? TRUE : FALSE;
        }

        if (!Ext->TestSimulateNoHpd) {
            RtlZeroMemory(&kv, sizeof(kv));
            RtlInitUnicodeString(&valName, L"TestForceHpdMask");
            if (NT_SUCCESS(ZwQueryValueKey(hKey, &valName, KeyValuePartialInformation, &kv, sizeof(kv), &resLen)) &&
                kv.Info.Type == REG_DWORD && kv.Info.DataLength >= sizeof(ULONG)) {
                ULONG mask = 0;
                RtlCopyMemory(&mask, kv.Info.Data, sizeof(ULONG));
                Ext->TestForceHpdMask = mask;
            }
        }
    }

    if (!Ext->TestSimulateNoHpd) {
        UNICODE_STRING valName;
        union {
            KEY_VALUE_PARTIAL_INFORMATION Info;
            UCHAR Raw[sizeof(KEY_VALUE_PARTIAL_INFORMATION) + (VC7_EDID_BLOCK_SIZE * VC7_EDID_MAX_BLOCKS)];
        } kv;
        ULONG resLen = 0;
        RtlZeroMemory(&kv, sizeof(kv));
        RtlInitUnicodeString(&valName, L"TestEdidTarget1");
        if (NT_SUCCESS(ZwQueryValueKey(hKey, &valName, KeyValuePartialInformation, &kv, sizeof(kv), &resLen))) {
            if (kv.Info.Type == REG_BINARY && kv.Info.DataLength >= VC7_EDID_BLOCK_SIZE &&
                kv.Info.DataLength <= sizeof(Ext->Targets[1].EdidRaw)) {
                RtlCopyMemory(Ext->Targets[1].EdidRaw, kv.Info.Data, kv.Info.DataLength);
                Ext->Targets[1].EdidSize        = kv.Info.DataLength;
                Ext->Targets[1].HasMonitorEdid  = TRUE;
                Ext->Targets[1].HpdForceOverride = TRUE;
                Ext->Targets[1].Connected       = TRUE;
            }
        }
    }

    ZwClose(hKey);
}

static VOID
Vc7PopulateVirtual1080pTarget(
    _Inout_ PVC7_TARGET_STATE Tgt
)
{
    /* Standards-compliant 128-byte VESA E-EDID 1.4 for "RPW Virtual" (1920x1080@60.00 Hz preferred) */
    static const UCHAR s_Virtual1080pEdid[VC7_EDID_BLOCK_SIZE] = {
        /* 0x00: Header */
        0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00,
        /* 0x08: Mfg "RPW" (0x4A17), Prod 0x5637 ('V7'), Serial 1, Week 1, Year 2026 (36), EDID 1.4 */
        0x4A, 0x17, 0x37, 0x56, 0x01, 0x00, 0x00, 0x00, 0x01, 0x24, 0x01, 0x04,
        /* 0x14: Digital 8-bpc HDMI-a, 52x29 cm, Gamma 2.20, sRGB + Preferred DTD1 */
        0xA5, 0x34, 0x1D, 0x78, 0x06,
        /* 0x19: Standard sRGB chromaticity */
        0xEE, 0x91, 0xA3, 0x54, 0x4C, 0x99, 0x26, 0x0F, 0x50, 0x54,
        /* 0x23: Established timings: 640x480@60, 800x600@60, 1024x768@60 */
        0x21, 0x08, 0x00,
        /* 0x26: Standard timings: 1920x1080@60, 1280x720@60 */
        0xD1, 0xC0, 0x81, 0xC0, 0x01, 0x01, 0x01, 0x01,
        0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
        /* 0x36: DTD 1 (Preferred): 1920x1080 @ 60.00 Hz (148.50 MHz, 2200x1125, +HSync +VSync) */
        0x02, 0x3A, 0x80, 0x18, 0x71, 0x38, 0x2D, 0x40, 0x58, 0x2C, 0x45, 0x00,
        0x08, 0x24, 0x21, 0x00, 0x00, 0x1E,
        /* 0x48: DTD 2: 1280x720 @ 60.00 Hz (74.25 MHz, 1650x750, +HSync +VSync) */
        0x01, 0x1D, 0x00, 0x72, 0x51, 0xD0, 0x1E, 0x20, 0x6E, 0x28, 0x55, 0x00,
        0x08, 0x24, 0x21, 0x00, 0x00, 0x1E,
        /* 0x5A: Monitor Range Limits (24-120 Hz, 15-160 kHz, 600 MHz) */
        0x00, 0x00, 0x00, 0xFD, 0x00, 0x18, 0x78, 0x0F, 0xA0, 0x3C, 0x00, 0x0A,
        0x20, 0x20, 0x20, 0x20, 0x20, 0x20,
        /* 0x6C: Monitor Name "RPW Virtual" */
        0x00, 0x00, 0x00, 0xFC, 0x00, 'R',  'P',  'W',  ' ',  'V',  'i',  'r',
        't',  'u',  'a',  'l',  0x0A, 0x20,
        /* 0x7E: 0 extensions, checksum computed below */
        0x00, 0x00
    };
    ULONG sum = 0;

    RtlZeroMemory(Tgt->EdidRaw, sizeof(Tgt->EdidRaw));
    RtlCopyMemory(Tgt->EdidRaw, s_Virtual1080pEdid, VC7_EDID_BLOCK_SIZE);
    for (ULONG i = 0; i < (VC7_EDID_BLOCK_SIZE - 1UL); i++) {
        sum += Tgt->EdidRaw[i];
    }
    Tgt->EdidRaw[VC7_EDID_BLOCK_SIZE - 1UL] = (UCHAR)((0x100UL - (sum & 0xFFUL)) & 0xFFUL);
    Tgt->EdidSize         = VC7_EDID_BLOCK_SIZE;
    Tgt->HasMonitorEdid   = TRUE;
    Tgt->VirtualConnected = TRUE;
    Tgt->Connected        = TRUE;

    Vc7ParseEdidModes(Tgt, 0UL);
    Tgt->IsHdmiSink         = FALSE;
    Tgt->SupportsScdc       = FALSE;
    Tgt->EldInfo.IsHdmiSink = FALSE;
    Tgt->EldInfo.HasAudio   = FALSE;
    Tgt->EldInfo.BasicAudio = FALSE;
    Tgt->EldInfo.Connected  = FALSE;
}

_Use_decl_annotations_
BOOLEAN
Vc7HdmiReadLiveHpd(
    const VC7_DEVICE_EXTENSION *Ext,
    ULONG TargetId
)
{
    if (TargetId >= VC7_MAX_DISPLAY_TARGETS) {
        return FALSE;
    }
    if (Ext->TestSimulateNoHpd) {
        return FALSE;
    }
    if ((Ext->TestForceHpdMask & (1UL << TargetId)) != 0) {
        return TRUE;
    }
    if (TargetId == 1 && Ext->HsmClockHz == 0) {
        return FALSE;
    }
    return ((Vc7MmioRead32(Ext, g_HdmiPorts[TargetId].Tx, HDMI_HOTPLUG) & HDMI_HOTPLUG_CONNECTED) != 0)
               ? TRUE
               : FALSE;
}

_Use_decl_annotations_
VOID
Vc7HdmiProbeTarget(
    PVC7_DEVICE_EXTENSION Ext,
    ULONG TargetId,
    BOOLEAN CheckTestRegistry
)
{
    PVC7_TARGET_STATE tgt;
    ULONG hsmHz = 0;
    BOOLEAN hadOverrideEdid;

    if (TargetId >= VC7_MAX_DISPLAY_TARGETS) {
        return;
    }

    if (CheckTestRegistry) {
        Ext->Targets[1].HpdForceOverride = FALSE;
        Ext->Targets[1].HasMonitorEdid   = FALSE;
        Ext->Targets[1].EdidSize         = 0;
        Vc7ReadTestRegistryOverrides(Ext);
    }

    tgt = &Ext->Targets[TargetId];
    hadOverrideEdid = (TargetId == 1 && !Ext->TestSimulateNoHpd &&
                       tgt->HpdForceOverride && tgt->HasMonitorEdid);
    tgt->VirtualConnected = FALSE;
    if (!hadOverrideEdid) {
        tgt->HpdForceOverride = FALSE;
        tgt->HasMonitorEdid   = FALSE;
        tgt->EdidSize         = 0;
    }
    if (!Ext->TestSimulateNoHpd && (Ext->TestForceHpdMask & (1UL << TargetId)) != 0) {
        tgt->HpdForceOverride = TRUE;
        tgt->Connected        = TRUE;
    }

    /* Ensure HDMI state-machine clock (M2MC) is enabled & >= min_rate before touching HDMI registers */
    if (Ext->HsmClockHz == 0UL) {
        (VOID)Vc7MboxConfigureDisplayClocks(Ext, 148500000UL, &hsmHz);
        if (hsmHz > 0UL) {
            Ext->HsmClockHz = hsmHz;
        }
    }

    if (TargetId == 1 && Ext->HsmClockHz == 0 && !tgt->HpdForceOverride) {
        tgt->Connected = FALSE;
        tgt->ModeCount = 0;
        return;
    }

    Vc7MmioWrite32(
        Ext,
        Vc7MmioDvp,
        DVP_HT_RPI_MISC_CONFIG,
        Vc7MmioRead32(Ext, Vc7MmioDvp, DVP_HT_RPI_MISC_CONFIG) & ~g_HdmiPorts[TargetId].DvpClkDisBit
    );
    Vc7MmioWrite32(
        Ext,
        Vc7MmioDvp,
        DVP_HT_RPI_SW_INIT,
        Vc7MmioRead32(Ext, Vc7MmioDvp, DVP_HT_RPI_SW_INIT) & ~g_HdmiPorts[TargetId].DvpResetBit
    );
    KeStallExecutionProcessor(10);

    /* Record VC6 HDMI_MAI_CHANNEL_MAP (0x00A4) POR signature before any audio register write */
    if (Ext->TxMaiChannelMapPor[TargetId] == 0UL) {
        ULONG porMap = Vc7MmioRead32(Ext, g_HdmiPorts[TargetId].Tx, HDMI_MAI_CHANNEL_MAP);
        Ext->TxMaiChannelMapPor[TargetId] = porMap;
        if (TargetId == 0UL) {
            Ext->AudioHwVerified = (porMap == HDMI_MAI_CHANNEL_MAP_POR) ? TRUE : FALSE;
        }
    }

    if (!tgt->HpdForceOverride) {
        tgt->Connected = Vc7HdmiReadLiveHpd(Ext, TargetId);
    }

    if (tgt->Connected && !tgt->HasMonitorEdid) {
        tgt->LastEdidStatus    = (ULONG)STATUS_SUCCESS;
        tgt->LastDdcIicEnable  = 0UL;
        tgt->LastEdidFailStage = 0UL;
        tgt->EdidRetryCount    = 0UL;
        RtlZeroMemory(tgt->LastEdidHdr, sizeof(tgt->LastEdidHdr));

        if (Ext->TestSimulateNoEdid) {
            tgt->LastEdidStatus    = (ULONG)STATUS_NO_SUCH_DEVICE;
            tgt->LastEdidFailStage = 8UL; /* TestSimulateNoEdid override */
        } else {
            for (ULONG edidTry = 0; edidTry < 6UL; edidTry++) {
                ULONG blk0Iic = 0UL;
                ULONG blk0Stage = 0UL;
                NTSTATUS blk0St = Vc7DdcReadEdidBlock(Ext, TargetId, 0, tgt->EdidRaw, &blk0Iic, &blk0Stage);
                tgt->EdidRetryCount    = edidTry + 1UL;
                tgt->LastEdidStatus    = (ULONG)blk0St;
                tgt->LastDdcIicEnable  = blk0Iic;
                tgt->LastEdidFailStage = blk0Stage;
                RtlCopyMemory(tgt->LastEdidHdr, tgt->EdidRaw, sizeof(tgt->LastEdidHdr));
                if (NT_SUCCESS(blk0St)) {
                    ULONG extCount = tgt->EdidRaw[0x7E];
                    if (extCount >= VC7_EDID_MAX_BLOCKS) {
                        extCount = VC7_EDID_MAX_BLOCKS - 1;
                    }
                    tgt->EdidSize = VC7_EDID_BLOCK_SIZE;
                    for (ULONG b = 1; b <= extCount; b++) {
                        BOOLEAN extOk = FALSE;
                        for (ULONG extTry = 0; extTry < 3UL; extTry++) {
                            if (NT_SUCCESS(Vc7DdcReadEdidBlock(
                                    Ext,
                                    TargetId,
                                    b,
                                    &tgt->EdidRaw[b * VC7_EDID_BLOCK_SIZE],
                                    NULL,
                                    NULL))) {
                                extOk = TRUE;
                                break;
                            }
                            if (extTry + 1UL >= 3UL || Ext->Removing || tgt->HpdForceOverride ||
                                KeGetCurrentIrql() != PASSIVE_LEVEL) {
                                break;
                            }
                            {
                                LARGE_INTEGER extDelay;
                                extDelay.QuadPart = -150000LL; /* 15 ms CEA extension retry settle */
                                (VOID)KeDelayExecutionThread(KernelMode, FALSE, &extDelay);
                            }
                        }
                        if (extOk) {
                            tgt->EdidSize += VC7_EDID_BLOCK_SIZE;
                        } else {
                            break;
                        }
                    }
                    tgt->HasMonitorEdid = TRUE;
                    break;
                }

                if (edidTry + 1UL >= 6UL || Ext->Removing || tgt->HpdForceOverride ||
                    KeGetCurrentIrql() != PASSIVE_LEVEL) {
                    break;
                }
                {
                    LARGE_INTEGER ddcDelay;
                    ddcDelay.QuadPart = -450000LL; /* 45 ms micro-HDMI DDC pin-seating / sink wake retry */
                    (VOID)KeDelayExecutionThread(KernelMode, FALSE, &ddcDelay);
                }
                tgt->Connected = Vc7HdmiReadLiveHpd(Ext, TargetId);
                if (!tgt->Connected) {
                    break;
                }
            }
        }
    }

    if (tgt->Connected) {
        Vc7ParseEdidModes(tgt, TargetId);
    } else {
        tgt->ModeCount = 0;
        RtlZeroMemory(&tgt->EldInfo, sizeof(tgt->EldInfo));
        tgt->EldInfo.PortId = TargetId;
        Vc7SetDefaultMonitorName(TargetId, tgt->EldInfo.MonitorName);
    }
}

_Use_decl_annotations_
VOID
Vc7HdmiProbeAllTargets(
    PVC7_DEVICE_EXTENSION Ext,
    BOOLEAN CheckTestRegistry
)
{
    if (Ext == NULL) {
        return;
    }
    if (CheckTestRegistry) {
        Ext->Targets[1].HpdForceOverride = FALSE;
        Ext->Targets[1].HasMonitorEdid   = FALSE;
        Ext->Targets[1].EdidSize         = 0;
        Vc7ReadTestRegistryOverrides(Ext);
    }
    Vc7HdmiProbeTarget(Ext, 0, FALSE);
    Vc7HdmiProbeTarget(Ext, 1, FALSE);

    /* Opt-in virtual 1920x1080@60 dummy display on Target 0 ONLY when HPD is low on both ports */
    if (Ext->HeadlessVirtualDisplay &&
        !Ext->Targets[0].Connected &&
        !Ext->Targets[1].Connected) {
        Vc7PopulateVirtual1080pTarget(&Ext->Targets[0]);
    }
}

/* =========================================================================
 * VC6 HDMI PHY, CSC, Timings, InfoFrames & PixelValve
 * ========================================================================= */
static VOID
Vc6PhyDisable(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ ULONG TargetId
)
{
    VC7_MMIO_SLOT phy = g_HdmiPorts[TargetId].Phy;
    Vc7MmioWrite32(Ext, phy, HDMI_PHY_RESET_CTL, 0);
    Vc7MmioWrite32(Ext, phy, HDMI_PHY_POWERUP_CTL, 0);
    Vc7MmioWrite32(Ext, phy, HDMI_PHY_PLL_POST_KDIV, (1UL << 4));
}

static VOID
Vc6PhyInit(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ ULONG TargetId,
    _In_ ULONG PixelClockHz
)
{
    VC7_MMIO_SLOT phy = g_HdmiPorts[TargetId].Phy;
    VC7_MMIO_SLOT rm  = g_HdmiPorts[TargetId].Rm;
    ULONGLONG tmdsRate = (ULONGLONG)PixelClockHz;
    ULONGLONG vcoFreq;
    ULONG loDiv, hiDiv, vcoDiv;
    ULONG rmOffset;
    ULONG laneVal, clkVal;

    if (TargetId >= VC7_MAX_DISPLAY_TARGETS) {
        return;
    }
    if (tmdsRate < 20000000ULL) {
        tmdsRate = 25175000ULL;
    } else if (tmdsRate > 600000000ULL) {
        tmdsRate = 594000000ULL;
    }

    /* Closed-form midpoint VCO divider keeping 10 * tmdsRate * vcoDiv inside [8 GHz, 12 GHz) */
    loDiv   = (ULONG)((VC6_VCO_MIN_TENTH_HZ + tmdsRate - 1ULL) / tmdsRate);
    hiDiv   = (ULONG)((VC6_VCO_MAX_TENTH_HZ - 1ULL) / tmdsRate);
    vcoDiv  = (hiDiv > loDiv) ? ((loDiv + hiDiv) / 2UL) : loDiv;
    vcoFreq = tmdsRate * 10ULL * (ULONGLONG)vcoDiv;

    /* Rate Manager 9.22 fixed-point ratio relative to 54 MHz XOSC (2 * vcoFreq / 54 MHz * 2^20) */
    rmOffset = (ULONG)((vcoFreq << 21) / VC6_HDMI_XOSC_HZ);

    if (tmdsRate <= 222000000ULL) {
        laneVal = VC6_PHY_DATA_LOW_222MHZ;
        clkVal  = VC6_PHY_CLK_LOW_222MHZ;
    } else if (tmdsRate <= 297000000ULL) {
        laneVal = VC6_PHY_DATA_HDMI14_297MHZ;
        clkVal  = VC6_PHY_CLK_HDMI14_297MHZ;
    } else {
        laneVal = VC6_PHY_DATA_HDMI20_600MHZ;
        clkVal  = VC6_PHY_CLK_HDMI20_600MHZ;
    }

    Vc6PhyDisable(Ext, TargetId);

    Vc7MmioWrite32(Ext, phy, HDMI_PHY_PLL_MISC_0, 0x810C6000UL);
    Vc7MmioWrite32(Ext, phy, HDMI_PHY_PLL_MISC_1, 0x00B8C451UL);
    Vc7MmioWrite32(Ext, phy, HDMI_PHY_PLL_MISC_2, 0x46402E31UL);
    Vc7MmioWrite32(Ext, phy, HDMI_PHY_PLL_MISC_3, 0x00B8C005UL);
    Vc7MmioWrite32(Ext, phy, HDMI_PHY_PLL_MISC_4, 0x42410261UL);
    Vc7MmioWrite32(Ext, phy, HDMI_PHY_PLL_MISC_5, 0xCC021001UL);
    Vc7MmioWrite32(Ext, phy, HDMI_PHY_PLL_MISC_6, 0xC8301C80UL);
    Vc7MmioWrite32(Ext, phy, HDMI_PHY_PLL_MISC_7, 0xB0804444UL);
    Vc7MmioWrite32(Ext, phy, HDMI_PHY_PLL_MISC_8, 0xF80F8000UL);

    Vc7MmioWrite32(Ext, phy, HDMI_PHY_PLL_REFCLK, (1UL << 13) | 54UL);
    Vc7MmioWrite32(Ext, phy, HDMI_PHY_RESET_CTL, 0x7FUL);

    Vc7MmioWrite32(Ext, rm, HDMI_RM_OFFSET, (1UL << 31) | (rmOffset & 0x7FFFFFFFUL));

    Vc7MmioWrite32(Ext, phy, HDMI_PHY_PLL_VCOCLK_DIV, (1UL << 10) | (vcoDiv & 0x3FFUL));
    Vc7MmioWrite32(Ext, phy, HDMI_PHY_PLL_CFG, 0);
    Vc7MmioWrite32(Ext, phy, HDMI_PHY_PLL_POST_KDIV, (2UL << 2) | 1UL);

    Vc7MmioWrite32(Ext, phy, HDMI_PHY_CTL_0,  laneVal);
    Vc7MmioWrite32(Ext, phy, HDMI_PHY_CTL_1,  laneVal);
    Vc7MmioWrite32(Ext, phy, HDMI_PHY_CTL_2,  laneVal);
    Vc7MmioWrite32(Ext, phy, HDMI_PHY_CTL_CK, clkVal);

    Vc7MmioWrite32(Ext, phy, HDMI_PHY_TMDS_CLK_WORD_SEL, (tmdsRate >= 340000000ULL) ? 3UL : 0UL);

    Vc7MmioWrite32(
        Ext,
        phy,
        HDMI_PHY_POWERUP_CTL,
        (1UL << 8) | (1UL << 7) | (1UL << 6) | (1UL << 3) | (1UL << 2) | (1UL << 1) | (1UL << 0)
    );
    Vc7MmioWrite32(Ext, phy, HDMI_PHY_PLL_POWERUP_CTL, 1UL);

    {
        ULONG rst = Vc7MmioRead32(Ext, phy, HDMI_PHY_PLL_RESET_CTL);
        Vc7MmioWrite32(Ext, phy, HDMI_PHY_PLL_RESET_CTL, rst & ~1UL);
        Vc7MmioWrite32(Ext, phy, HDMI_PHY_PLL_RESET_CTL, rst | 1UL);
    }
}

static VOID
Vc5HdmiCscSetup(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ ULONG TargetId,
    _In_ BOOLEAN LimitedRange
)
{
    VC7_MMIO_SLOT csc = g_HdmiPorts[TargetId].Csc;
    VC7_MMIO_SLOT dvp = g_HdmiPorts[TargetId].Dvp;
    const ULONG gain  = LimitedRange ? VC7_CSC_GAIN_LIMITED_S2_13 : VC7_CSC_GAIN_UNITY_S2_13;
    const ULONG bias  = LimitedRange ? (VC7_CSC_OFFSET_LIMITED_S1_14 << 16) : 0UL;

    Vc7MmioWrite32(Ext, csc, HDMI_CSC_12_11, gain);
    Vc7MmioWrite32(Ext, csc, HDMI_CSC_14_13, bias);
    Vc7MmioWrite32(Ext, csc, HDMI_CSC_22_21, gain << 16);
    Vc7MmioWrite32(Ext, csc, HDMI_CSC_24_23, bias);
    Vc7MmioWrite32(Ext, csc, HDMI_CSC_32_31, 0UL);
    Vc7MmioWrite32(Ext, csc, HDMI_CSC_34_33, bias | gain);

    Vc7MmioWrite32(Ext, dvp, HDMI_VEC_INTERFACE_CFG, 0);
    Vc7MmioWrite32(Ext, dvp, HDMI_VEC_INTERFACE_XBAR, 0x00354021UL);
    Vc7MmioWrite32(Ext, csc, HDMI_CSC_CHANNEL_CTL, 0);
    Vc7MmioWrite32(Ext, csc, HDMI_CSC_CTL, (1UL << 2) | 3UL);
}

static VOID
Vc7WriteAudioInfoFrame(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ ULONG TargetId,
    _In_ ULONG Channels,
    _In_ UCHAR CeaChannelAlloc
)
{
    VC7_MMIO_SLOT tx  = g_HdmiPorts[TargetId].Tx;
    VC7_MMIO_SLOT pkt = g_HdmiPorts[TargetId].Pkt;
    UCHAR buf[HDMI_PACKET_STRIDE];
    ULONG pktId  = 0x84UL - 0x80UL; /* CEA-861 Audio InfoFrame = packet id 4 */
    ULONG pktOff = pktId * HDMI_PACKET_STRIDE;
    UCHAR csum   = 0;
    ULONG cfg;

    RtlZeroMemory(buf, sizeof(buf));
    /* Header: Type 0x84, Version 0x01, Length 10 */
    buf[0] = 0x84U;
    buf[1] = 0x01U;
    buf[2] = 10U;
    /* DB1: CT=0 (refer to stream header), CC = Channels - 1 */
    buf[4] = (UCHAR)((Channels >= 1UL) ? ((Channels - 1UL) & 0x07UL) : 1U);
    /* DB2..DB3: SF=0, SS=0 (refer to stream header per HDMI 1.4b 8.2.2) */
    buf[5] = 0x00U;
    buf[6] = 0x00U;
    /* DB4: Speaker Channel Allocation (CEA-861 Table 20) */
    buf[7] = CeaChannelAlloc;

    for (ULONG i = 0; i < 14UL; i++) {
        csum = (UCHAR)(csum + buf[i]);
    }
    buf[3] = (UCHAR)(0x100U - csum);

    cfg = Vc7MmioRead32(Ext, tx, HDMI_RAM_PACKET_CONFIG);
    Vc7MmioWrite32(Ext, tx, HDMI_RAM_PACKET_CONFIG, cfg & ~(1UL << pktId));
    for (ULONG tries = 0; tries < 2500UL; tries++) {
        if ((Vc7MmioRead32(Ext, tx, HDMI_RAM_PACKET_STATUS) & (1UL << pktId)) == 0) {
            break;
        }
        KeStallExecutionProcessor(10);
    }

    for (ULONG i = 0; i < 28UL; i += 7UL) {
        ULONG w0 = (ULONG)buf[i + 0] | ((ULONG)buf[i + 1] << 8) | ((ULONG)buf[i + 2] << 16);
        ULONG w1 = (ULONG)buf[i + 3] | ((ULONG)buf[i + 4] << 8) |
                   ((ULONG)buf[i + 5] << 16) | ((ULONG)buf[i + 6] << 24);
        Vc7MmioWrite32(Ext, pkt, pktOff, w0);
        pktOff += 4UL;
        Vc7MmioWrite32(Ext, pkt, pktOff, w1);
        pktOff += 4UL;
    }
    while (pktOff < (pktId + 1UL) * HDMI_PACKET_STRIDE) {
        Vc7MmioWrite32(Ext, pkt, pktOff, 0);
        pktOff += 4UL;
    }

    cfg = Vc7MmioRead32(Ext, tx, HDMI_RAM_PACKET_CONFIG);
    Vc7MmioWrite32(Ext, tx, HDMI_RAM_PACKET_CONFIG, cfg | HDMI_RAM_PACKET_ENABLE | (1UL << pktId));
    for (ULONG tries = 0; tries < 2500UL; tries++) {
        if ((Vc7MmioRead32(Ext, tx, HDMI_RAM_PACKET_STATUS) & (1UL << pktId)) != 0) {
            break;
        }
        KeStallExecutionProcessor(10);
    }
}

static BOOLEAN
Vc7MapAudioRateParams(
    _In_ ULONG SampleRateHz,
    _Out_ PULONG OutMaiFmtCode,
    _Out_ PULONG OutAcrN
)
{
    switch (SampleRateHz) {
    case 32000UL:  *OutMaiFmtCode = 8UL;  *OutAcrN = 4096UL;  return TRUE;
    case 44100UL:  *OutMaiFmtCode = 9UL;  *OutAcrN = 6272UL;  return TRUE;
    case 48000UL:  *OutMaiFmtCode = 10UL; *OutAcrN = 6144UL;  return TRUE;
    case 88200UL:  *OutMaiFmtCode = 11UL; *OutAcrN = 12544UL; return TRUE;
    case 96000UL:  *OutMaiFmtCode = 12UL; *OutAcrN = 12288UL; return TRUE;
    case 176400UL: *OutMaiFmtCode = 13UL; *OutAcrN = 25088UL; return TRUE;
    case 192000UL: *OutMaiFmtCode = 14UL; *OutAcrN = 24576UL; return TRUE;
    default:
        *OutMaiFmtCode = 0UL;
        *OutAcrN       = 0UL;
        return FALSE;
    }
}

static ULONG
Vc7ComputeMaiSmpRatio(
    _In_ ULONG AudioClockHz,
    _In_ ULONG SampleRateHz
)
{
    const ULONGLONG maxN = 0xFFFFFFULL;
    const ULONGLONG maxD = 256ULL;
    ULONGLONG num = (ULONGLONG)((AudioClockHz != 0UL) ? AudioClockHz : VC7_MAI_AUDIO_CLOCK_HZ);
    ULONGLONG den = (ULONGLONG)SampleRateHz;
    ULONGLONG a, b;
    ULONGLONG p0 = 0ULL, q0 = 1ULL;
    ULONGLONG p1 = 1ULL, q1 = 0ULL;

    if (den == 0ULL) {
        return 0UL;
    }

    a = num;
    b = den;
    while (b != 0ULL) {
        ULONGLONG k  = a / b;
        ULONGLONG r  = a % b;
        ULONGLONG p2 = p1 * k + p0;
        ULONGLONG q2 = q1 * k + q0;

        if (p2 > maxN || q2 > maxD) {
            ULONGLONG kMaxN = (p1 > 0ULL) ? ((maxN - p0) / p1) : k;
            ULONGLONG kMaxD = (q1 > 0ULL) ? ((maxD - q0) / q1) : k;
            ULONGLONG kLim  = (kMaxN < kMaxD) ? kMaxN : kMaxD;
            if (kLim > 0ULL && q1 > 0ULL) {
                ULONGLONG ps   = p1 * kLim + p0;
                ULONGLONG qs   = q1 * kLim + q0;
                ULONGLONG lhs1 = num * q1;
                ULONGLONG rhs1 = den * p1;
                ULONGLONG err1 = (lhs1 >= rhs1) ? (lhs1 - rhs1) : (rhs1 - lhs1);
                ULONGLONG lhs2 = num * qs;
                ULONGLONG rhs2 = den * ps;
                ULONGLONG err2 = (lhs2 >= rhs2) ? (lhs2 - rhs2) : (rhs2 - lhs2);
                if (err2 * q1 < err1 * qs) {
                    p1 = ps;
                    q1 = qs;
                }
            }
            break;
        }

        p0 = p1; q0 = q1;
        p1 = p2; q1 = q2;
        a  = b;  b  = r;
    }

    if (q1 == 0ULL) {
        q1 = 1ULL;
    }
    if (p1 > maxN) {
        p1 = maxN;
    }
    return ((ULONG)(p1 & 0xFFFFFFULL) << 8) | (ULONG)((q1 - 1ULL) & 0xFFULL);
}

static VOID
Vc7ProgramHdmiAudioHwLocked(
    _In_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONG TargetId,
    _Out_opt_ PULONG OutAcrN,
    _Out_opt_ PULONG OutAcrCts
)
{
    PVC7_TARGET_STATE tgt;
    VC7_MMIO_SLOT tx;
    ULONG maiFmtCode = 0UL;
    ULONG acrN       = 0UL;
    ULONG acrCts     = 0UL;
    ULONG chMask;
    ULONG pktCfg;
    ULONG smpRatio;
    ULONG pclkHz;

    if (OutAcrN != NULL)   { *OutAcrN   = 0UL; }
    if (OutAcrCts != NULL) { *OutAcrCts = 0UL; }

    if (TargetId >= VC7_MAX_DISPLAY_TARGETS || !Ext->AudioHwVerified) {
        return;
    }

    tgt = &Ext->Targets[TargetId];
    if (!tgt->AudioConfigured || !tgt->PoweredOn || !tgt->IsHdmiSink || tgt->VirtualConnected) {
        return;
    }
    if (!Vc7MapAudioRateParams(tgt->AudioCfg.SampleRateHz, &maiFmtCode, &acrN)) {
        return;
    }

    pclkHz = tgt->ActiveTiming.PixelClockHz;
    if (pclkHz == 0UL) {
        return;
    }

    tx       = g_HdmiPorts[TargetId].Tx;
    chMask   = (1UL << tgt->AudioCfg.Channels) - 1UL;
    smpRatio = Vc7ComputeMaiSmpRatio(VC7_MAI_AUDIO_CLOCK_HZ, tgt->AudioCfg.SampleRateHz);
    acrCts   = (ULONG)((((ULONGLONG)pclkHz * (ULONGLONG)acrN) + (64ULL * (ULONGLONG)tgt->AudioCfg.SampleRateHz)) /
                       (128ULL * (ULONGLONG)tgt->AudioCfg.SampleRateHz));

    Vc7MmioWrite32(Ext, Vc7MmioMaiHd, HD_MAI_THR(TargetId), VC7_HD_MAI_THR_DEFAULT);
    Vc7MmioWrite32(Ext, Vc7MmioMaiHd, HD_MAI_FMT(TargetId), VC7_HD_MAI_FMT_PCM | VC7_HD_MAI_FMT_RATE(maiFmtCode));
    Vc7MmioWrite32(Ext, Vc7MmioMaiHd, HD_MAI_SMP(TargetId), smpRatio);

    Vc7MmioWrite32(Ext, tx, HDMI_MAI_CHANNEL_MAP, HDMI_MAI_CHANNEL_MAP_POR);
    Vc7MmioWrite32(
        Ext,
        tx,
        HDMI_MAI_CONFIG,
        HDMI_MAI_CONFIG_BIT_REVERSE | HDMI_MAI_CONFIG_FORMAT_REVERSE | HDMI_MAI_CONFIG_CHANNEL_MASK(chMask)
    );
    Vc7MmioWrite32(Ext, tx, HDMI_MAI_FORMAT, VC7_HD_MAI_FMT_PCM | VC7_HD_MAI_FMT_RATE(maiFmtCode));

    pktCfg = HDMI_AUDIO_PKT_ZERO_DATA_ON_SAMPLE_FLAT |
             HDMI_AUDIO_PKT_ZERO_DATA_ON_INACTIVE_CH |
             ((tgt->AudioCfg.Channels > 2UL) ? HDMI_AUDIO_PKT_LAYOUT_1 : 0UL) |
             HDMI_AUDIO_PKT_B_FRAME_ID(0x8UL) |
             HDMI_AUDIO_PKT_CEA_MASK(chMask);
    Vc7MmioWrite32(Ext, tx, HDMI_AUDIO_PACKET_CONFIG, pktCfg);

    Vc7MmioWrite32(Ext, tx, HDMI_CTS_0, acrCts);
    Vc7MmioWrite32(Ext, tx, HDMI_CTS_1, acrCts);
    Vc7MmioWrite32(
        Ext,
        tx,
        HDMI_CRP_CFG,
        HDMI_CRP_CFG_EXTERNAL_CTS_EN | HDMI_CRP_CFG_CLK_PACKET_EN | (acrN & HDMI_CRP_CFG_N_MASK)
    );

    Vc7WriteAudioInfoFrame(Ext, TargetId, tgt->AudioCfg.Channels, tgt->AudioCfg.CeaChannelAlloc);

    if (OutAcrN != NULL)   { *OutAcrN   = acrN; }
    if (OutAcrCts != NULL) { *OutAcrCts = acrCts; }
}

static VOID
Vc7MuteHdmiAudioHwOnDisableLocked(
    _In_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONG TargetId
)
{
    VC7_MMIO_SLOT tx;
    ULONG pktId = 0x84UL - 0x80UL; /* pktId = 4 */

    if (TargetId >= VC7_MAX_DISPLAY_TARGETS || !Ext->AudioHwVerified) {
        return;
    }

    tx = g_HdmiPorts[TargetId].Tx;
    Vc7MmioWrite32(
        Ext,
        Vc7MmioMaiHd,
        HD_MAI_CTL(TargetId),
        VC7_HD_MAI_CTL_RESET | VC7_HD_MAI_CTL_FLUSH | VC7_HD_MAI_CTL_ERRORF |
            VC7_HD_MAI_CTL_ERRORE | VC7_HD_MAI_CTL_CHNUM(2UL)
    );
    Vc7MmioWrite32(
        Ext,
        tx,
        HDMI_RAM_PACKET_CONFIG,
        Vc7MmioRead32(Ext, tx, HDMI_RAM_PACKET_CONFIG) & ~(1UL << pktId)
    );
    Vc7MmioWrite32(Ext, tx, HDMI_CRP_CFG, 0UL);
}

static VOID
Vc7WriteAviInfoFrame(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ ULONG TargetId,
    _In_ const VC7_DISPLAY_TIMING *Timing,
    _In_ BOOLEAN LimitedRange
)
{
    VC7_MMIO_SLOT tx  = g_HdmiPorts[TargetId].Tx;
    VC7_MMIO_SLOT pkt = g_HdmiPorts[TargetId].Pkt;
    UCHAR buf[HDMI_PACKET_STRIDE];
    ULONG pktId = 0x82UL - 0x80UL; /* AVI InfoFrame = packet id 2 */
    ULONG pktOff = pktId * HDMI_PACKET_STRIDE;
    UCHAR csum = 0;

    RtlZeroMemory(buf, sizeof(buf));
    /* Header: Type 0x82, Version 0x02, Length 13 */
    buf[0] = 0x82;
    buf[1] = 0x02;
    buf[2] = 13;
    /* Payload starts at buf[4], checksum at buf[3] */
    buf[4] = 0x00; /* RGB + no active format */
    buf[5] = 0x00;
    buf[6] = LimitedRange ? 0x04 : 0x08; /* Q1:Q0 = Limited (1) or Full (2) */
    buf[7] = Timing->CeaVic;
    buf[8] = 0x00;

    for (ULONG i = 0; i < 17; i++) {
        csum = (UCHAR)(csum + buf[i]);
    }
    buf[3] = (UCHAR)(0x100U - csum);

    Vc7MmioWrite32(Ext, tx, HDMI_RAM_PACKET_CONFIG,
                   Vc7MmioRead32(Ext, tx, HDMI_RAM_PACKET_CONFIG) & ~(1UL << pktId));
    for (ULONG tries = 0; tries < 1000; tries++) {
        if ((Vc7MmioRead32(Ext, tx, HDMI_RAM_PACKET_STATUS) & (1UL << pktId)) == 0) {
            break;
        }
        KeStallExecutionProcessor(10);
    }

    for (ULONG i = 0; i < 17; i += 7) {
        ULONG w0 = (ULONG)buf[i + 0] | ((ULONG)buf[i + 1] << 8) | ((ULONG)buf[i + 2] << 16);
        ULONG w1 = (ULONG)buf[i + 3] | ((ULONG)buf[i + 4] << 8) | ((ULONG)buf[i + 5] << 16) | ((ULONG)buf[i + 6] << 24);
        Vc7MmioWrite32(Ext, pkt, pktOff, w0);
        pktOff += 4;
        Vc7MmioWrite32(Ext, pkt, pktOff, w1);
        pktOff += 4;
    }
    while (pktOff < (pktId + 1) * HDMI_PACKET_STRIDE) {
        Vc7MmioWrite32(Ext, pkt, pktOff, 0);
        pktOff += 4;
    }

    Vc7MmioWrite32(Ext, tx, HDMI_RAM_PACKET_CONFIG,
                   Vc7MmioRead32(Ext, tx, HDMI_RAM_PACKET_CONFIG) | (1UL << pktId));
}

_Use_decl_annotations_
VOID
Vc7HdmiDisableOutput(
    PVC7_DEVICE_EXTENSION Ext,
    ULONG TargetId,
    BOOLEAN PowerDownPhy
)
{
    VC7_MMIO_SLOT pv = g_HdmiPorts[TargetId].Pv;
    VC7_MMIO_SLOT tx = g_HdmiPorts[TargetId].Tx;
    ULONG vctl;

    if (TargetId >= VC7_MAX_DISPLAY_TARGETS) {
        return;
    }
    if (!Ext->Targets[TargetId].PoweredOn &&
        !(TargetId == 0 && !Ext->DisplayDoneNotified && Ext->HasPostDisplayInfo)) {
        return;
    }

    /* Ensure HDMI DVP clock and reset are ungated before touching PV / HDMI TX registers */
    Vc7MmioWrite32(
        Ext,
        Vc7MmioDvp,
        DVP_HT_RPI_MISC_CONFIG,
        Vc7MmioRead32(Ext, Vc7MmioDvp, DVP_HT_RPI_MISC_CONFIG) & ~g_HdmiPorts[TargetId].DvpClkDisBit
    );
    Vc7MmioWrite32(
        Ext,
        Vc7MmioDvp,
        DVP_HT_RPI_SW_INIT,
        Vc7MmioRead32(Ext, Vc7MmioDvp, DVP_HT_RPI_SW_INIT) & ~g_HdmiPorts[TargetId].DvpResetBit
    );
    KeStallExecutionProcessor(10);

    /* Hand off CRTC_VSYNC immediately to Synthetic 60 Hz timer BEFORE draining PV FIFO */
    Ext->Targets[TargetId].PoweredOn = FALSE;
    Vc7SyncVsyncHwAndTimer(Ext);

    vctl = Vc7MmioRead32(Ext, pv, PV_V_CONTROL);
    if ((vctl & PV_VCONTROL_VIDEN) != 0) {
        Vc7MmioWrite32(Ext, pv, PV_V_CONTROL, vctl & ~PV_VCONTROL_VIDEN);
        for (ULONG tries = 0; tries < 200; tries++) {
            if ((Vc7MmioRead32(Ext, pv, PV_V_CONTROL) & PV_VCONTROL_VIDEN) == 0) {
                break;
            }
            KeStallExecutionProcessor(50);
        }
        /* BCM2711/12 FIFO flush erratum mitigation (avoid 1-pixel right shift across modesets) */
        Vc7DelayUs(20000);
    }

    /* BCM2712 ERRATUM: NEVER clear VC4_HD_VID_CTL_ENABLE (BIT 31)! Only blank pixels. */
    Vc7MuteHdmiAudioHwOnDisableLocked(Ext, TargetId);
    Vc7MmioWrite32(Ext, tx, HDMI_RAM_PACKET_CONFIG, 0);
    Vc7MmioWrite32(
        Ext,
        Vc7MmioMaiHd,
        HD_VID_CTL(TargetId),
        Vc7MmioRead32(Ext, Vc7MmioMaiHd, HD_VID_CTL(TargetId)) | VC4_HD_VID_CTL_CLRRGB | VC4_HD_VID_CTL_BLANKPIX
    );

    Vc7MmioWrite32(Ext, pv, PV_CONTROL, Vc7MmioRead32(Ext, pv, PV_CONTROL) & ~PV_CONTROL_EN);
    Vc7MmioWrite32(Ext, pv, PV_CONTROL, Vc7MmioRead32(Ext, pv, PV_CONTROL) | PV_CONTROL_FIFO_CLR);

    Vc7Hvs6StopChannel(Ext, TargetId);

    if (PowerDownPhy) {
        if (Ext->Targets[TargetId].ScramblingActive) {
            Vc7MmioWrite32(Ext, tx, HDMI_SCRAMBLER_CTL,
                           Vc7MmioRead32(Ext, tx, HDMI_SCRAMBLER_CTL) & ~HDMI_SCRAMBLER_CTL_ENABLE);
            if (Vc7HdmiReadLiveHpd(Ext, TargetId)) {
                Vc7ScdcWriteByte(Ext, TargetId, 0x20, 0x00);
            }
            Ext->Targets[TargetId].ScramblingActive = FALSE;
        }
        Vc6PhyDisable(Ext, TargetId);
    }

    Ext->Targets[TargetId].PoweredOn = FALSE;
    Vc7SyncVsyncHwAndTimer(Ext);
    if (!Ext->OsVsyncInterruptEnabled && KeGetCurrentIrql() == PASSIVE_LEVEL) {
        KeFlushQueuedDpcs();
    }
}

_Use_decl_annotations_
VOID
Vc7EnableVirtualTargetMode(
    PVC7_DEVICE_EXTENSION Ext,
    ULONG TargetId,
    ULONG SourceId,
    const VC7_DISPLAY_TIMING *Timing
)
{
    PVC7_TARGET_STATE tgt;
    UNREFERENCED_PARAMETER(SourceId);

    if (Ext == NULL || TargetId >= VC7_MAX_DISPLAY_TARGETS ||
        Timing == NULL || Timing->HActive == 0 || Timing->VActive == 0) {
        return;
    }

    /* Guarantee physical PV, HVS channel, and VC6 HDMI PHY are powered down */
    Vc7HdmiDisableOutput(Ext, TargetId, TRUE);

    tgt = &Ext->Targets[TargetId];
    tgt->ActiveTiming = *Timing;
    tgt->DpmsOff      = FALSE;
    tgt->PoweredOn    = FALSE;

    if (Ext->QpcFrequency > 0ULL) {
        if (Timing->PixelClockHz > 0UL && Timing->HTotal > 0UL && Timing->VTotal > 0UL) {
            ULONGLONG framePixels = (ULONGLONG)Timing->HTotal * (ULONGLONG)Timing->VTotal;
            Ext->PvPeriodEstQpc[TargetId] =
                (Ext->QpcFrequency * framePixels) / (ULONGLONG)Timing->PixelClockHz;
        } else if (Timing->VSyncFreqNum > 0UL && Timing->VSyncFreqDen > 0UL) {
            Ext->PvPeriodEstQpc[TargetId] =
                (Ext->QpcFrequency * (ULONGLONG)Timing->VSyncFreqDen) /
                (ULONGLONG)Timing->VSyncFreqNum;
        } else {
            Ext->PvPeriodEstQpc[TargetId] = Ext->QpcFrequency / 60ULL;
        }
    }

    Vc7SyncVsyncHwAndTimer(Ext);
    Vc7HdmiAudioNotifyPortEvent(Ext, Vc7AudioEventModeOrDpmsChanged, TargetId);
}

_Use_decl_annotations_
NTSTATUS
Vc7HdmiEnableMode(
    PVC7_DEVICE_EXTENSION Ext,
    ULONG TargetId,
    ULONG SourceId,
    const VC7_DISPLAY_TIMING *Timing
)
{
    VC7_MMIO_SLOT pv  = g_HdmiPorts[TargetId].Pv;
    VC7_MMIO_SLOT tx  = g_HdmiPorts[TargetId].Tx;
    VC7_MMIO_SLOT dvp = g_HdmiPorts[TargetId].Dvp;
    PVC7_TARGET_STATE tgt;
    ULONG verta, vertb, vertbEven;
    ULONG fifoLevel = 64UL - (3UL * 6UL); /* 46 -> PV_CONTROL = 0x00177001 */
    ULONG pvCtrl;
    ULONG vidCtl;
    BOOLEAN limitedRange;

    if (TargetId >= VC7_MAX_DISPLAY_TARGETS || SourceId >= VC7_MAX_DISPLAY_TARGETS ||
        Timing == NULL || Timing->HActive == 0 || Timing->VActive == 0 ||
        Timing->PixelClockHz < 20000000UL || Timing->PixelClockHz > 600000000UL) {
        return STATUS_INVALID_PARAMETER;
    }

    tgt = &Ext->Targets[TargetId];
    tgt->ActiveTiming = *Timing;

    /* 1. Ensure VPU clocks cover the highest requested mode */
    {
        ULONG maxClk = Timing->PixelClockHz;
        ULONG hsmHz = 0;
        for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
            if (t != TargetId && Ext->Targets[t].PoweredOn && Ext->Targets[t].ActiveTiming.PixelClockHz > maxClk) {
                maxClk = Ext->Targets[t].ActiveTiming.PixelClockHz;
            }
        }
        (VOID)Vc7MboxConfigureDisplayClocks(Ext, maxClk, &hsmHz);
        if (hsmHz > 0) {
            Ext->HsmClockHz = hsmHz;
        }
    }

    Vc7MmioWrite32(
        Ext,
        Vc7MmioDvp,
        DVP_HT_RPI_MISC_CONFIG,
        Vc7MmioRead32(Ext, Vc7MmioDvp, DVP_HT_RPI_MISC_CONFIG) & ~g_HdmiPorts[TargetId].DvpClkDisBit
    );
    Vc7MmioWrite32(
        Ext,
        Vc7MmioDvp,
        DVP_HT_RPI_SW_INIT,
        Vc7MmioRead32(Ext, Vc7MmioDvp, DVP_HT_RPI_SW_INIT) & ~g_HdmiPorts[TargetId].DvpResetBit
    );
    KeStallExecutionProcessor(10);

    /* 2. Cleanly quiesce old PV + HDMI + HVS pipeline */
    Vc7HdmiDisableOutput(Ext, TargetId, TRUE);

    /* 3. Initialize VC6 PHY PLL & TMDS drivers */
    Vc6PhyInit(Ext, TargetId, Timing->PixelClockHz);

    /* 4. Configure HDMI scheduler & timings */
    Vc7MmioWrite32(
        Ext,
        tx,
        HDMI_SCHEDULER_CONTROL,
        Vc7MmioRead32(Ext, tx, HDMI_SCHEDULER_CONTROL) | HDMI_SCHED_MANUAL_FORMAT | HDMI_SCHED_IGNORE_VSYNC_PRED
    );

    Vc7MmioWrite32(
        Ext,
        tx,
        HDMI_HORZA,
        (Timing->VSyncPositive ? (1UL << 15) : 0UL) |
        (Timing->HSyncPositive ? (1UL << 14) : 0UL) |
        ((Timing->HFrontPorch & 0x1FFFUL) << 16) |
        (Timing->HActive & 0x3FFFUL)
    );
    Vc7MmioWrite32(
        Ext,
        tx,
        HDMI_HORZB,
        ((Timing->HBackPorch & 0x7FFUL) << 16) |
        (Timing->HSyncWidth & 0x7FFUL)
    );

    verta = ((Timing->VSyncWidth & 0x1FUL) << 24) |
            ((Timing->VFrontPorch & 0x7FUL) << 16) |
            (Timing->VActive & 0x1FFFUL);
    vertb = (((Timing->HTotal >> 1) & 0x3FFFUL) << 16) |
            (Timing->VBackPorch & 0x1FFUL);
    vertbEven = (Timing->VBackPorch & 0x1FFUL);

    Vc7MmioWrite32(Ext, tx, HDMI_VERTA0, verta);
    Vc7MmioWrite32(Ext, tx, HDMI_VERTA1, verta);
    Vc7MmioWrite32(Ext, tx, HDMI_VERTB0, vertbEven);
    Vc7MmioWrite32(Ext, tx, HDMI_VERTB1, vertb);

    {
        ULONG dcc = Vc7MmioRead32(Ext, tx, HDMI_DEEP_COLOR_CONFIG_1) & ~0x70FUL;
        Vc7MmioWrite32(Ext, tx, HDMI_DEEP_COLOR_CONFIG_1, dcc | (2UL << 8));

        ULONG gcpw = Vc7MmioRead32(Ext, tx, HDMI_GCP_WORD_1) & ~0xFFFFUL;
        Vc7MmioWrite32(Ext, tx, HDMI_GCP_WORD_1, gcpw | (1UL << 4)); /* Clear AVMUTE */
        Vc7MmioWrite32(Ext, tx, HDMI_GCP_CONFIG, Vc7MmioRead32(Ext, tx, HDMI_GCP_CONFIG) | (1UL << 31));
        Vc7MmioWrite32(Ext, tx, HDMI_MISC_CONTROL, Vc7MmioRead32(Ext, tx, HDMI_MISC_CONTROL) & ~0xFUL);
        Vc7MmioWrite32(Ext, dvp, HDMI_DVP_CLOCK_STOP, 0);
    }

    /* 5. Commit HVS6 dlist & start HVS channel */
    tgt->DpmsOff = FALSE;
    Vc7Hvs6InitChannel(Ext, TargetId, SourceId, Timing);

    /* 6. Configure PixelValve (ppc = 1 on BCM2712 progressive) */
    Vc7MmioWrite32(Ext, pv, PV_HORZA, ((Timing->HBackPorch & 0xFFFFUL) << 16) | (Timing->HSyncWidth & 0xFFFFUL));
    Vc7MmioWrite32(Ext, pv, PV_HORZB, ((Timing->HFrontPorch & 0xFFFFUL) << 16) | (Timing->HActive & 0xFFFFUL));
    Vc7MmioWrite32(Ext, pv, PV_VERTA, ((Timing->VBackPorch & 0xFFFFUL) << 16) | (Timing->VSyncWidth & 0xFFFFUL));
    Vc7MmioWrite32(Ext, pv, PV_VERTB, ((Timing->VFrontPorch & 0xFFFFUL) << 16) | (Timing->VActive & 0xFFFFUL));
    Vc7MmioWrite32(Ext, pv, PV_VSYNCD_EVEN, 0);
    Vc7MmioWrite32(Ext, pv, PV_V_CONTROL, PV_VCONTROL_CONTINUOUS | PV_VCONTROL_ODD_TIMING);
    Vc7MmioWrite32(Ext, pv, PV_MUX_CFG, PV_MUX_CFG_NO_SWAP);
    Vc7MmioWrite32(Ext, pv, PV_PIPE_INIT_CTRL, (1UL << 8) | (1UL << 4) | 1UL);

    pvCtrl = PV_CONTROL_FIFO_CLR |
             PV_CONTROL_FIFO_LEVEL_HI(fifoLevel) |
             PV_CONTROL_FIFO_LEVEL_LO(fifoLevel) |
             PV_CONTROL_FORMAT_24 |
             PV_CONTROL_CLR_AT_START |
             PV_CONTROL_TRIGGER_UNDERFLOW |
             PV_CONTROL_WAIT_HSTART |
             PV_CONTROL_CLK_SEL_HDMI;
    Vc7MmioWrite32(Ext, pv, PV_CONTROL, pvCtrl);
    Vc7MmioWrite32(Ext, pv, PV_CONTROL, pvCtrl | PV_CONTROL_EN);

    /* 7. Setup CSC + HDMI FIFO */
    limitedRange = (tgt->IsHdmiSink && Timing->CeaVic > 1) ? TRUE : FALSE;
    Vc5HdmiCscSetup(Ext, TargetId, limitedRange);
    Vc7MmioWrite32(Ext, tx, HDMI_FIFO_CTL, HDMI_FIFO_CTL_MASTER_SLAVE_N);

    /* 8. Enable PV video scanout */
    Vc7MmioWrite32(Ext, pv, PV_V_CONTROL, Vc7MmioRead32(Ext, pv, PV_V_CONTROL) | PV_VCONTROL_VIDEN);

    /* 9. Unblank HDMI TX & emit InfoFrames */
    vidCtl = (Vc7MmioRead32(Ext, Vc7MmioMaiHd, HD_VID_CTL(TargetId)) &
              ~(VC4_HD_VID_CTL_VSYNC_LOW | VC4_HD_VID_CTL_HSYNC_LOW)) |
             VC4_HD_VID_CTL_ENABLE |
             VC4_HD_VID_CTL_CLRRGB |
             VC4_HD_VID_CTL_UNDERFLOW_EN |
             VC4_HD_VID_CTL_FRAME_RST |
             VC4_HD_VID_CTL_BLANK_INS_EN |
             (Timing->VSyncPositive ? 0UL : VC4_HD_VID_CTL_VSYNC_LOW) |
             (Timing->HSyncPositive ? 0UL : VC4_HD_VID_CTL_HSYNC_LOW);
    Vc7MmioWrite32(Ext, Vc7MmioMaiHd, HD_VID_CTL(TargetId), vidCtl);
    Vc7MmioWrite32(
        Ext,
        Vc7MmioMaiHd,
        HD_VID_CTL(TargetId),
        Vc7MmioRead32(Ext, Vc7MmioMaiHd, HD_VID_CTL(TargetId)) &
            ~(VC4_HD_VID_CTL_BLANKPIX | VC4_HD_VID_CTL_FRAME_RST)
    );

    if (tgt->IsHdmiSink) {
        Vc7MmioWrite32(Ext, tx, HDMI_SCHEDULER_CONTROL,
                       Vc7MmioRead32(Ext, tx, HDMI_SCHEDULER_CONTROL) | HDMI_SCHED_MODE_HDMI);
        for (ULONG tries = 0; tries < 1000; tries++) {
            if ((Vc7MmioRead32(Ext, tx, HDMI_SCHEDULER_CONTROL) & HDMI_SCHED_HDMI_ACTIVE) != 0) {
                break;
            }
            KeStallExecutionProcessor(50);
        }
        Vc7MmioWrite32(Ext, tx, HDMI_RAM_PACKET_CONFIG, HDMI_RAM_PACKET_ENABLE);
        Vc7WriteAviInfoFrame(Ext, TargetId, Timing, limitedRange);
    } else {
        Vc7MmioWrite32(Ext, tx, HDMI_RAM_PACKET_CONFIG, 0);
        Vc7MmioWrite32(Ext, tx, HDMI_SCHEDULER_CONTROL,
                       Vc7MmioRead32(Ext, tx, HDMI_SCHEDULER_CONTROL) & ~HDMI_SCHED_MODE_HDMI);
    }

    /* 10. Recenter HDMI FIFO */
    {
        ULONG drift = Vc7MmioRead32(Ext, tx, HDMI_FIFO_CTL) & HDMI_FIFO_VALID_WRITE_MASK;
        Vc7MmioWrite32(Ext, tx, HDMI_FIFO_CTL, drift & ~HDMI_FIFO_CTL_RECENTER);
        Vc7MmioWrite32(Ext, tx, HDMI_FIFO_CTL, drift | HDMI_FIFO_CTL_RECENTER);
        Vc7DelayUs(1050);
        Vc7MmioWrite32(Ext, tx, HDMI_FIFO_CTL, drift & ~HDMI_FIFO_CTL_RECENTER);
        Vc7MmioWrite32(Ext, tx, HDMI_FIFO_CTL, drift | HDMI_FIFO_CTL_RECENTER);
        for (ULONG tries = 0; tries < 200; tries++) {
            if ((Vc7MmioRead32(Ext, tx, HDMI_FIFO_CTL) & HDMI_FIFO_CTL_RECENTER_DONE) != 0) {
                break;
            }
            KeStallExecutionProcessor(10);
        }
    }

    /* 11. HDMI 2.0 1:40 SCDC scrambling for > 340 MHz modes (e.g. 4Kp60) */
    if (Timing->PixelClockHz > 340000000UL && tgt->IsHdmiSink) {
        if (tgt->SupportsScdc || !tgt->HasMonitorEdid) {
            Vc7ScdcWriteByte(Ext, TargetId, 0x20, 0x03); /* TMDS_Bit_Clock_Ratio + Scrambling_Enable */
        }
        Vc7MmioWrite32(Ext, tx, HDMI_SCRAMBLER_CTL,
                       Vc7MmioRead32(Ext, tx, HDMI_SCRAMBLER_CTL) | HDMI_SCRAMBLER_CTL_ENABLE);
        tgt->ScramblingActive = TRUE;
    } else {
        Vc7MmioWrite32(Ext, tx, HDMI_SCRAMBLER_CTL,
                       Vc7MmioRead32(Ext, tx, HDMI_SCRAMBLER_CTL) & ~HDMI_SCRAMBLER_CTL_ENABLE);
        tgt->ScramblingActive = FALSE;
    }

    tgt->DpmsOff   = FALSE;
    tgt->PoweredOn = TRUE;
    if (tgt->IsHdmiSink && !tgt->VirtualConnected &&
        tgt->AudioConfigured && tgt->AudioStreamActive && Ext->AudioHwVerified) {
        Vc7ProgramHdmiAudioHwLocked(Ext, TargetId, NULL, NULL);
        Vc7MmioWrite32(
            Ext,
            Vc7MmioMaiHd,
            HD_MAI_CTL(TargetId),
            VC7_HD_MAI_CTL_RESET | VC7_HD_MAI_CTL_FLUSH | VC7_HD_MAI_CTL_ERRORF |
                VC7_HD_MAI_CTL_ERRORE | VC7_HD_MAI_CTL_CHNUM(tgt->AudioCfg.Channels)
        );
        Vc7MmioWrite32(
            Ext,
            Vc7MmioMaiHd,
            HD_MAI_CTL(TargetId),
            VC7_HD_MAI_CTL_ENABLE | VC7_HD_MAI_CTL_CHALIGN | VC7_HD_MAI_CTL_WHOLSMP |
                VC7_HD_MAI_CTL_PAREN | VC7_HD_MAI_CTL_CHNUM(tgt->AudioCfg.Channels)
        );
    }
    if (Ext->QpcFrequency > 0ULL) {
        if (tgt->ActiveTiming.PixelClockHz > 0UL &&
            tgt->ActiveTiming.HTotal > 0UL &&
            tgt->ActiveTiming.VTotal > 0UL) {
            ULONGLONG framePixels = (ULONGLONG)tgt->ActiveTiming.HTotal * (ULONGLONG)tgt->ActiveTiming.VTotal;
            Ext->PvPeriodEstQpc[TargetId] =
                (Ext->QpcFrequency * framePixels) / (ULONGLONG)tgt->ActiveTiming.PixelClockHz;
        } else if (tgt->ActiveTiming.VSyncFreqNum > 0UL && tgt->ActiveTiming.VSyncFreqDen > 0UL) {
            Ext->PvPeriodEstQpc[TargetId] =
                (Ext->QpcFrequency * (ULONGLONG)tgt->ActiveTiming.VSyncFreqDen) /
                (ULONGLONG)tgt->ActiveTiming.VSyncFreqNum;
        }
    }
    Vc7SyncVsyncHwAndTimer(Ext);
    Vc7HdmiAudioNotifyPortEvent(Ext, Vc7AudioEventModeOrDpmsChanged, TargetId);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
VOID
Vc7PvSetVsyncInterrupt(
    PVC7_DEVICE_EXTENSION Ext,
    ULONG TargetId,
    BOOLEAN Enable
)
{
    ULONG eofBit;
    if (TargetId >= VC7_MAX_DISPLAY_TARGETS) {
        return;
    }
    eofBit = (TargetId == 0UL) ? VC7_DISP_IRQ_HVS_CH0_EOF : VC7_DISP_IRQ_HVS_CH1_EOF;
    if (Ext->Started && Ext->PvVsyncEnabled[TargetId] == Enable) {
        if (!Enable || (Vc7MmioRead32(Ext, Vc7MmioDispIntc, L2_2711_CPU_MASK_STATUS) & eofBit) == 0UL) {
            return;
        }
    }
    if (Enable) {
        BOOLEAN wasEnabled = Ext->PvVsyncEnabled[TargetId];
        Vc7MmioWrite32(Ext, Vc7MmioDispIntc, L2_2711_CPU_MASK_SET, eofBit);
        Vc7MmioWrite32(Ext, Vc7MmioDispIntc, L2_2711_CPU_CLEAR, eofBit);
        if (!wasEnabled) {
            Ext->PvRawVsyncQpc[TargetId] = 0ULL;
        }
        if (!wasEnabled && Ext->QpcFrequency > 0ULL && Ext->PvPeriodEstQpc[TargetId] > 0ULL) {
            const VC7_DISPLAY_TIMING *tm = &Ext->Targets[TargetId].ActiveTiming;
            ULONG vAct = (tm->VActive > 0UL) ? tm->VActive : 720UL;
            ULONG vTot = (tm->VTotal > vAct) ? tm->VTotal : (vAct + 30UL);
            BOOLEAN inVb = FALSE;
            ULONG yLine = Vc7Hvs6GetScanLine(Ext, TargetId, &inVb);
            ULONG linesRem = (!inVb && yLine < vAct)
                                 ? (vAct - yLine)
                                 : ((yLine < vTot) ? (vTot - yLine + vAct) : vAct);
            ULONGLONG period = Ext->PvPeriodEstQpc[TargetId];
            ULONGLONG remQpc = (period * (ULONGLONG)linesRem) / (ULONGLONG)vTot;
            ULONGLONG nowQpc = Vc7ReadCntpct();
            if (remQpc < period && nowQpc > (period - remQpc)) {
                Ext->PvLastVsyncQpc[TargetId] = nowQpc - (period - remQpc);
            }
        }
        Ext->PvVsyncEnabled[TargetId] = TRUE;
        (VOID)InterlockedOr(&Ext->DispEofUnmaskedBits, (LONG)eofBit);
        __dmb(_ARM64_BARRIER_ISHST);
        Vc7MmioWrite32(Ext, Vc7MmioDispIntc, L2_2711_CPU_MASK_CLEAR, eofBit);
    } else {
        Vc7MmioWrite32(Ext, Vc7MmioDispIntc, L2_2711_CPU_MASK_SET, eofBit);
        (VOID)InterlockedAnd(&Ext->DispEofUnmaskedBits, ~(LONG)eofBit);
        Ext->PvVsyncEnabled[TargetId] = FALSE;
        Ext->PvRawVsyncQpc[TargetId]  = 0ULL;
        Vc7MmioWrite32(Ext, Vc7MmioDispIntc, L2_2711_CPU_CLEAR, eofBit);
    }
}

_Use_decl_annotations_
VOID
Vc7AonSetHpdInterrupt(
    PVC7_DEVICE_EXTENSION Ext,
    BOOLEAN Enable
)
{
    /* AON L2 HPD inputs are level-sensitive: arm ONLY bits not currently asserted.
     * Maintain cached AonHpdUnmaskedBits so Vc7InterruptRoutine avoids reading slow
     * 27 MHz L2_2711_CPU_MASK_STATUS on every miss path. */
    Vc7MmioWrite32(Ext, Vc7MmioAonIntc, L2_2711_CPU_MASK_SET, 0xFFFFFFFFUL);
    (VOID)InterlockedExchange(&Ext->AonHpdUnmaskedBits, 0L);

    if (Enable) {
        ULONG asserted = Vc7MmioRead32(Ext, Vc7MmioAonIntc, L2_2711_CPU_STATUS) & VC7_AON_IRQ_HPD_MASK;
        ULONG unmask   = VC7_AON_IRQ_HPD_MASK & ~asserted;

        Vc7MmioWrite32(Ext, Vc7MmioAonIntc, L2_2711_CPU_CLEAR, unmask);
        (VOID)InterlockedExchange(&Ext->AonHpdUnmaskedBits, (LONG)unmask);
        Ext->HpdIrqEnabled = TRUE;
        __dmb(_ARM64_BARRIER_OSH);
        Vc7MmioWrite32(Ext, Vc7MmioAonIntc, L2_2711_CPU_MASK_CLEAR, unmask);
    } else {
        Ext->HpdIrqEnabled = FALSE;
        Vc7MmioWrite32(Ext, Vc7MmioAonIntc, L2_2711_CPU_CLEAR, 0xFFFFFFFFUL);
    }
}

/* =========================================================================
 * Dual-HDMI Audio Kernel Callback Seam (\Callback\RasPutWinVc7HdmiAudio)
 * & Standalone 1 kHz IEC60958 Diagnostic Generator
 * ========================================================================= */

static ULONG
Vc7GetHdmiAudioDreq(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ ULONG PortId
)
{
    if (Ext->IsSteppingD0) {
        return (PortId == 0UL) ? 12UL : 13UL;
    }
    return (PortId == 0UL) ? 10UL : 17UL;
}

static VOID
Vc7SnapshotPortEldLocked(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _In_ ULONG PortId,
    _Out_ PVC7_HDMI_ELD_INFO OutEld
)
{
    const VC7_TARGET_STATE *tgt;

    RtlZeroMemory(OutEld, sizeof(*OutEld));
    if (PortId >= VC7_MAX_DISPLAY_TARGETS) {
        return;
    }

    tgt = &Ext->Targets[PortId];
    *OutEld                 = tgt->EldInfo;
    OutEld->PortId          = PortId;
    OutEld->DmaDreq         = Vc7GetHdmiAudioDreq(Ext, PortId);
    OutEld->MaiDataPhysAddr = VC7_MAI_DATA_PHYS(PortId);
    if (OutEld->MonitorName[0] == L'\0') {
        Vc7SetDefaultMonitorName(PortId, OutEld->MonitorName);
    }

    if (!tgt->Connected || tgt->VirtualConnected) {
        OutEld->Connected          = FALSE;
        OutEld->PoweredOn          = FALSE;
        OutEld->IsHdmiSink         = FALSE;
        OutEld->HasAudio           = FALSE;
        OutEld->BasicAudio         = FALSE;
        OutEld->SpeakerAllocMask   = 0U;
        OutEld->MaxLpcmChannels    = 0U;
        OutEld->SadCount           = 0U;
        OutEld->SupportedRatesMask = 0UL;
        OutEld->SupportedBitsMask  = 0UL;
        OutEld->PixelClockHz       = 0UL;
        RtlZeroMemory(OutEld->Sads, sizeof(OutEld->Sads));
    } else {
        OutEld->Connected    = TRUE;
        OutEld->PoweredOn    = tgt->PoweredOn;
        OutEld->IsHdmiSink   = tgt->IsHdmiSink;
        OutEld->PixelClockHz = tgt->PoweredOn ? tgt->ActiveTiming.PixelClockHz : 0UL;
    }
}

static BOOLEAN
Vc7AudioAcquireRundown(
    _In_ PVOID ProviderContext
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)ProviderContext;
    if (ext == NULL || !ext->AudioRundownInit) {
        return FALSE;
    }
    if (!ExAcquireRundownProtection(&ext->AudioRundown)) {
        return FALSE;
    }
    if (InterlockedCompareExchange(&ext->AudioProviderReady, 0L, 0L) == 0L ||
        !ext->Started || ext->Removing) {
        ExReleaseRundownProtection(&ext->AudioRundown);
        return FALSE;
    }
    return TRUE;
}

static VOID
Vc7AudioReleaseRundown(
    _In_ PVOID ProviderContext
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)ProviderContext;
    if (ext != NULL && ext->AudioRundownInit) {
        ExReleaseRundownProtection(&ext->AudioRundown);
    }
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static NTSTATUS
Vc7AudioQueryPortEld(
    _In_ PVOID ProviderContext,
    _In_ ULONG PortId,
    _Out_ PVC7_HDMI_ELD_INFO OutEld
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)ProviderContext;

    if (OutEld == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    RtlZeroMemory(OutEld, sizeof(*OutEld));

    if (ext == NULL || PortId >= VC7_HDMI_MAX_PORTS) {
        return STATUS_INVALID_PARAMETER;
    }

    Vc7AcquireModeLock(ext);
    if (!ext->Started || ext->Removing) {
        Vc7ReleaseModeLock(ext);
        return STATUS_DEVICE_NOT_READY;
    }
    Vc7SnapshotPortEldLocked(ext, PortId, OutEld);
    Vc7ReleaseModeLock(ext);
    return STATUS_SUCCESS;
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static NTSTATUS
Vc7AudioSetupStream(
    _In_ PVOID ProviderContext,
    _In_ ULONG PortId,
    _In_ const VC7_HDMI_AUDIO_STREAM_CFG *Cfg
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)ProviderContext;
    PVC7_TARGET_STATE tgt;
    ULONG maiFmtCode = 0UL;
    ULONG acrN       = 0UL;

    if (ext == NULL || Cfg == NULL || PortId >= VC7_HDMI_MAX_PORTS) {
        return STATUS_INVALID_PARAMETER;
    }
    if (Cfg->Channels < 2UL || Cfg->Channels > 8UL || (Cfg->Channels & 1UL) != 0UL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (Cfg->ValidBitsPerSample != 16UL &&
        Cfg->ValidBitsPerSample != 20UL &&
        Cfg->ValidBitsPerSample != 24UL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (!Vc7MapAudioRateParams(Cfg->SampleRateHz, &maiFmtCode, &acrN)) {
        return STATUS_NOT_SUPPORTED;
    }

    Vc7AcquireModeLock(ext);
    if (!ext->Started || ext->Removing) {
        Vc7ReleaseModeLock(ext);
        return STATUS_DEVICE_NOT_READY;
    }
    if (!ext->AudioHwVerified) {
        Vc7ReleaseModeLock(ext);
        return STATUS_DEVICE_HARDWARE_ERROR;
    }

    tgt = &ext->Targets[PortId];
    if (!tgt->Connected || tgt->VirtualConnected || !tgt->IsHdmiSink || !tgt->EldInfo.HasAudio) {
        Vc7ReleaseModeLock(ext);
        return STATUS_DEVICE_NOT_CONNECTED;
    }

    tgt->AudioCfg        = *Cfg;
    tgt->AudioConfigured = TRUE;

    if (tgt->PoweredOn) {
        Vc7ProgramHdmiAudioHwLocked(ext, PortId, NULL, NULL);
    }

    Vc7ReleaseModeLock(ext);
    return STATUS_SUCCESS;
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static NTSTATUS
Vc7AudioControlStream(
    _In_ PVOID ProviderContext,
    _In_ ULONG PortId,
    _In_ BOOLEAN Start,
    _In_ BOOLEAN ResetFifo
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)ProviderContext;
    PVC7_TARGET_STATE tgt;
    VC7_MMIO_SLOT tx;
    ULONG pktId = 0x84UL - 0x80UL; /* pktId = 4 */

    if (ext == NULL || PortId >= VC7_HDMI_MAX_PORTS) {
        return STATUS_INVALID_PARAMETER;
    }

    Vc7AcquireModeLock(ext);
    if (!ext->Started || ext->Removing) {
        Vc7ReleaseModeLock(ext);
        return STATUS_DEVICE_NOT_READY;
    }
    if (!ext->AudioHwVerified) {
        Vc7ReleaseModeLock(ext);
        return STATUS_DEVICE_HARDWARE_ERROR;
    }

    tgt = &ext->Targets[PortId];
    tx  = g_HdmiPorts[PortId].Tx;

    if (Start) {
        if (!tgt->AudioConfigured) {
            Vc7ReleaseModeLock(ext);
            return STATUS_INVALID_DEVICE_STATE;
        }
        tgt->AudioStreamActive = TRUE;
        if (tgt->PoweredOn && tgt->IsHdmiSink && !tgt->VirtualConnected) {
            Vc7ProgramHdmiAudioHwLocked(ext, PortId, NULL, NULL);
            if (ResetFifo) {
                Vc7MmioWrite32(
                    ext,
                    Vc7MmioMaiHd,
                    HD_MAI_CTL(PortId),
                    VC7_HD_MAI_CTL_RESET | VC7_HD_MAI_CTL_FLUSH | VC7_HD_MAI_CTL_ERRORF |
                        VC7_HD_MAI_CTL_ERRORE | VC7_HD_MAI_CTL_CHNUM(tgt->AudioCfg.Channels)
                );
            }
            Vc7MmioWrite32(
                ext,
                Vc7MmioMaiHd,
                HD_MAI_CTL(PortId),
                VC7_HD_MAI_CTL_ENABLE | VC7_HD_MAI_CTL_CHALIGN | VC7_HD_MAI_CTL_WHOLSMP |
                    VC7_HD_MAI_CTL_PAREN | VC7_HD_MAI_CTL_CHNUM(tgt->AudioCfg.Channels)
            );
        }
    } else {
        tgt->AudioStreamActive = FALSE;
        Vc7MmioWrite32(
            ext,
            Vc7MmioMaiHd,
            HD_MAI_CTL(PortId),
            (ResetFifo ? (VC7_HD_MAI_CTL_RESET | VC7_HD_MAI_CTL_FLUSH) : 0UL) |
                VC7_HD_MAI_CTL_ERRORF | VC7_HD_MAI_CTL_ERRORE | VC7_HD_MAI_CTL_CHNUM(2UL)
        );
        if ((Vc7MmioRead32(ext, Vc7MmioDvp, DVP_HT_RPI_MISC_CONFIG) & g_HdmiPorts[PortId].DvpClkDisBit) == 0UL &&
            (Vc7MmioRead32(ext, Vc7MmioDvp, DVP_HT_RPI_SW_INIT) & g_HdmiPorts[PortId].DvpResetBit) == 0UL) {
            ULONG cfg = Vc7MmioRead32(ext, tx, HDMI_RAM_PACKET_CONFIG);
            if ((cfg & (1UL << pktId)) != 0UL) {
                Vc7MmioWrite32(ext, tx, HDMI_RAM_PACKET_CONFIG, cfg & ~(1UL << pktId));
                for (ULONG tries = 0; tries < 2500UL; tries++) {
                    if ((Vc7MmioRead32(ext, tx, HDMI_RAM_PACKET_STATUS) & (1UL << pktId)) == 0UL) {
                        break;
                    }
                    KeStallExecutionProcessor(10);
                }
            }
        }
    }

    Vc7ReleaseModeLock(ext);
    return STATUS_SUCCESS;
}

_IRQL_requires_max_(DISPATCH_LEVEL)
static ULONG
Vc7AudioReadMaiStatus(
    _In_ PVOID ProviderContext,
    _In_ ULONG PortId
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)ProviderContext;
    if (ext == NULL || PortId >= VC7_HDMI_MAX_PORTS ||
        !ext->Started || ext->Removing || !ext->AudioHwVerified) {
        return 0UL;
    }
    return Vc7MmioRead32NoFence(ext, Vc7MmioMaiHd, HD_MAI_CTL(PortId));
}

static CALLBACK_FUNCTION Vc7HdmiAudioCallbackRoutine;

_Use_decl_annotations_
static VOID
Vc7HdmiAudioCallbackRoutine(
    PVOID CallbackContext,
    PVOID Argument1,
    PVOID Argument2
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)CallbackContext;
    ULONG_PTR ev = (ULONG_PTR)Argument1;

    if (ext == NULL) {
        return;
    }
    if (ev == (ULONG_PTR)Vc7AudioEventQueryProvider && Argument2 != NULL) {
        if (InterlockedCompareExchange(&ext->AudioProviderReady, 0L, 0L) != 0L &&
            ext->Started && !ext->Removing) {
            const VC7_HDMI_AUDIO_INTERFACE **outSlot = (const VC7_HDMI_AUDIO_INTERFACE **)Argument2;
            *outSlot = &ext->AudioInterface;
        }
    }
}

_Use_decl_annotations_
VOID
Vc7HdmiAudioInitProvider(
    PVC7_DEVICE_EXTENSION Ext
)
{
    UNICODE_STRING cbName;
    OBJECT_ATTRIBUTES cbOa;
    NTSTATUS status;

    if (Ext == NULL) {
        return;
    }

    ExInitializeRundownProtection(&Ext->AudioRundown);
    Ext->AudioRundownInit = TRUE;

    RtlZeroMemory(&Ext->AudioInterface, sizeof(Ext->AudioInterface));
    Ext->AudioInterface.Magic           = VC7_HDMI_AUDIO_INTERFACE_MAGIC;
    Ext->AudioInterface.Version         = VC7_HDMI_AUDIO_INTERFACE_VERSION;
    Ext->AudioInterface.Size            = sizeof(VC7_HDMI_AUDIO_INTERFACE);
    Ext->AudioInterface.ProviderContext = Ext;
    Ext->AudioInterface.AcquireRundown  = Vc7AudioAcquireRundown;
    Ext->AudioInterface.ReleaseRundown  = Vc7AudioReleaseRundown;
    Ext->AudioInterface.QueryPortEld    = Vc7AudioQueryPortEld;
    Ext->AudioInterface.SetupStream     = Vc7AudioSetupStream;
    Ext->AudioInterface.ControlStream   = Vc7AudioControlStream;
    Ext->AudioInterface.ReadMaiStatus   = Vc7AudioReadMaiStatus;

    RtlInitUnicodeString(&cbName, VC7_HDMI_AUDIO_CALLBACK_NAME);
    InitializeObjectAttributes(&cbOa, &cbName, OBJ_CASE_INSENSITIVE, NULL, NULL);

    Ext->AudioCallbackObj = NULL;
    Ext->AudioCallbackReg = NULL;
    status = ExCreateCallback(&Ext->AudioCallbackObj, &cbOa, TRUE, TRUE);
    if (NT_SUCCESS(status) && Ext->AudioCallbackObj != NULL) {
        Ext->AudioCallbackReg = ExRegisterCallback(
            Ext->AudioCallbackObj,
            Vc7HdmiAudioCallbackRoutine,
            Ext
        );
        (VOID)InterlockedExchange(&Ext->AudioProviderReady, 1L);
        ExNotifyCallback(
            Ext->AudioCallbackObj,
            (PVOID)(ULONG_PTR)Vc7AudioEventProviderArrival,
            (PVOID)&Ext->AudioInterface
        );
    }
}

_Use_decl_annotations_
VOID
Vc7HdmiAudioShutdownProvider(
    PVC7_DEVICE_EXTENSION Ext
)
{
    if (Ext == NULL) {
        return;
    }

    (VOID)InterlockedExchange(&Ext->AudioProviderReady, 0L);

    if (Ext->AudioCallbackReg != NULL) {
        ExUnregisterCallback(Ext->AudioCallbackReg);
        Ext->AudioCallbackReg = NULL;
    }
    if (Ext->AudioCallbackObj != NULL) {
        ExNotifyCallback(
            Ext->AudioCallbackObj,
            (PVOID)(ULONG_PTR)Vc7AudioEventProviderDeparture,
            (PVOID)Ext
        );
    }
    if (Ext->AudioRundownInit) {
        ExWaitForRundownProtectionRelease(&Ext->AudioRundown);
        Ext->AudioRundownInit = FALSE;
    }
    if (Ext->AudioCallbackObj != NULL) {
        ObDereferenceObject(Ext->AudioCallbackObj);
        Ext->AudioCallbackObj = NULL;
    }
}

_Use_decl_annotations_
VOID
Vc7HdmiAudioSilenceAllHw(
    PVC7_DEVICE_EXTENSION Ext
)
{
    if (Ext == NULL || !Ext->AudioHwVerified) {
        return;
    }
    for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
        Ext->Targets[t].AudioStreamActive = FALSE;
        Ext->Targets[t].AudioConfigured   = FALSE;
        if ((Vc7MmioRead32(Ext, Vc7MmioDvp, DVP_HT_RPI_MISC_CONFIG) & g_HdmiPorts[t].DvpClkDisBit) == 0UL &&
            (Vc7MmioRead32(Ext, Vc7MmioDvp, DVP_HT_RPI_SW_INIT) & g_HdmiPorts[t].DvpResetBit) == 0UL) {
            Vc7MuteHdmiAudioHwOnDisableLocked(Ext, t);
        }
    }
}

_Use_decl_annotations_
VOID
Vc7HdmiAudioNotifyPortEvent(
    PVC7_DEVICE_EXTENSION Ext,
    VC7_HDMI_AUDIO_EVENT Event,
    ULONG PortId
)
{
    if (Ext == NULL || PortId >= VC7_HDMI_MAX_PORTS) {
        return;
    }
    if (InterlockedCompareExchange(&Ext->AudioProviderReady, 0L, 0L) != 0L &&
        Ext->AudioCallbackObj != NULL &&
        Ext->Started && !Ext->Removing) {
        ExNotifyCallback(
            Ext->AudioCallbackObj,
            (PVOID)(ULONG_PTR)Event,
            (PVOID)(ULONG_PTR)PortId
        );
    }
}

static ULONG
Vc7PackIec958Subframe16(
    _In_ SHORT Sample16,
    _In_ ULONG FrameMod192,
    _In_ ULONG ChannelIdx,
    _In_reads_bytes_(24) const UCHAR *ChStatus
)
{
    ULONG preamble;
    ULONG byteIdx = (FrameMod192 >> 3U) & 0x1FUL;
    ULONG bitIdx  = FrameMod192 & 7U;
    ULONG cBit    = 0UL;
    ULONG body;
    ULONG p;

    if (ChannelIdx == 0UL) {
        preamble = (FrameMod192 == 0UL) ? 0x8UL : 0x2UL; /* B=0x8, M=0x2 */
    } else {
        preamble = 0x4UL; /* W=0x4 */
    }

    if (byteIdx < 24UL && (ChStatus[byteIdx] & (1U << bitIdx)) != 0U) {
        cBit = 0x40000000UL;
    }

    body = (((ULONG)(USHORT)Sample16) << 12) | cBit; /* [27:12]=PCM16, V=0, U=0, [30]=C */
    p    = body;
    p   ^= (p >> 16);
    p   ^= (p >> 8);
    p   ^= (p >> 4);
    p   ^= (p >> 2);
    p   ^= (p >> 1);
    return preamble | body | ((p & 1UL) << 31);
}

static VOID
Vc7FillAudioEscapeRegsLocked(
    _In_ const VC7_DEVICE_EXTENSION *Ext,
    _Inout_ PVC7_HDMI_AUDIO_ESCAPE_PACKET AudioPkt
)
{
    AudioPkt->AudioHwVerified = Ext->AudioHwVerified ? 1UL : 0UL;
    AudioPkt->HsmClockHz      = Ext->HsmClockHz;

    for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
        VC7_MMIO_SLOT tx = g_HdmiPorts[t].Tx;
        BOOLEAN txAwake  = ((Vc7MmioRead32(Ext, Vc7MmioDvp, DVP_HT_RPI_MISC_CONFIG) & g_HdmiPorts[t].DvpClkDisBit) == 0UL) &&
                           ((Vc7MmioRead32(Ext, Vc7MmioDvp, DVP_HT_RPI_SW_INIT) & g_HdmiPorts[t].DvpResetBit) == 0UL);

        AudioPkt->TxMaiChannelMapPor[t] = Ext->TxMaiChannelMapPor[t];
        AudioPkt->MaiCtl[t]             = Vc7MmioRead32(Ext, Vc7MmioMaiHd, HD_MAI_CTL(t));
        AudioPkt->MaiThr[t]             = Vc7MmioRead32(Ext, Vc7MmioMaiHd, HD_MAI_THR(t));
        AudioPkt->MaiFmt[t]             = Vc7MmioRead32(Ext, Vc7MmioMaiHd, HD_MAI_FMT(t));
        AudioPkt->MaiSmp[t]             = Vc7MmioRead32(Ext, Vc7MmioMaiHd, HD_MAI_SMP(t));
        if (txAwake) {
            AudioPkt->TxMaiConfig[t]      = Vc7MmioRead32(Ext, tx, HDMI_MAI_CONFIG);
            AudioPkt->TxAudioPktConfig[t] = Vc7MmioRead32(Ext, tx, HDMI_AUDIO_PACKET_CONFIG);
            AudioPkt->RamPacketConfig[t]  = Vc7MmioRead32(Ext, tx, HDMI_RAM_PACKET_CONFIG);
            AudioPkt->RamPacketStatus[t]  = Vc7MmioRead32(Ext, tx, HDMI_RAM_PACKET_STATUS);
            AudioPkt->CrpCfg[t]           = Vc7MmioRead32(Ext, tx, HDMI_CRP_CFG);
            AudioPkt->Cts0[t]             = Vc7MmioRead32(Ext, tx, HDMI_CTS_0);
            AudioPkt->Cts1[t]             = Vc7MmioRead32(Ext, tx, HDMI_CTS_1);
        } else {
            AudioPkt->TxMaiConfig[t]      = 0UL;
            AudioPkt->TxAudioPktConfig[t] = 0UL;
            AudioPkt->RamPacketConfig[t]  = 0UL;
            AudioPkt->RamPacketStatus[t]  = 0UL;
            AudioPkt->CrpCfg[t]           = 0UL;
            AudioPkt->Cts0[t]             = 0UL;
            AudioPkt->Cts1[t]             = 0UL;
        }
        Vc7SnapshotPortEldLocked(Ext, t, &AudioPkt->Eld[t]);
    }
}

_Use_decl_annotations_
NTSTATUS
Vc7HdmiAudioEscapeTest(
    PVC7_DEVICE_EXTENSION Ext,
    PVC7_HDMI_AUDIO_ESCAPE_PACKET AudioPkt
)
{
    /* Exact 48-sample 1 kHz sine lookup table at 48 kHz (-6 dBFS = +/-16384) */
    static const SHORT s_Sine1kHz48k[48] = {
             0,   2139,   4240,   6270,   8192,   9974,  11585,  12998,
         14189,  15137,  15826,  16244,  16384,  16244,  15826,  15137,
         14189,  12998,  11585,   9974,   8192,   6270,   4240,   2139,
             0,  -2139,  -4240,  -6270,  -8192,  -9974, -11585, -12998,
        -14189, -15137, -15826, -16244, -16384, -16244, -15826, -15137,
        -14189, -12998, -11585,  -9974,  -8192,  -6270,  -4240,  -2139
    };
    ULONG subOp;
    ULONG tid;

    if (Ext == NULL || AudioPkt == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    subOp = AudioPkt->Base.Param0;
    tid   = AudioPkt->Base.TargetId;

    if (subOp == (ULONG)Vc7AudioEscQueryTelemetry) {
        Vc7AcquireModeLock(Ext);
        if (!Ext->Started || Ext->Removing) {
            Vc7ReleaseModeLock(Ext);
            return STATUS_DEVICE_NOT_READY;
        }
        Vc7FillAudioEscapeRegsLocked(Ext, AudioPkt);
        Vc7ReleaseModeLock(Ext);
        return STATUS_SUCCESS;
    }

    if (subOp == (ULONG)Vc7AudioEscStopStream) {
        NTSTATUS st;
        if (tid >= VC7_MAX_DISPLAY_TARGETS) {
            return STATUS_INVALID_PARAMETER;
        }
        st = Vc7AudioControlStream(Ext, tid, FALSE, TRUE);
        Vc7AcquireModeLock(Ext);
        if (Ext->Started && !Ext->Removing) {
            Vc7FillAudioEscapeRegsLocked(Ext, AudioPkt);
        }
        Vc7ReleaseModeLock(Ext);
        return st;
    }

    if (subOp == (ULONG)Vc7AudioEscPlayTestTone) {
        const ULONG totalFrames = 12000UL; /* 250 ms at 48 kHz */
        ULONG holdMs    = (AudioPkt->Base.Param1 != 0UL) ? min(AudioPkt->Base.Param1, 10000UL) : 1500UL;
        BOOLEAN keepOn  = (AudioPkt->Base.Param2 != 0UL) ? TRUE : FALSE;
        VC7_HDMI_AUDIO_STREAM_CFG cfg;
        UCHAR chStatus[24];
        ULONG pushed   = 0UL;
        ULONG timeouts = 0UL;
        ULONG acrN     = 0UL;
        ULONG acrCts   = 0UL;
        NTSTATUS st;

        if (tid >= VC7_MAX_DISPLAY_TARGETS) {
            return STATUS_INVALID_PARAMETER;
        }

        RtlZeroMemory(&cfg, sizeof(cfg));
        cfg.SampleRateHz       = 48000UL;
        cfg.Channels           = 2UL;
        cfg.ValidBitsPerSample = 16UL;
        cfg.CeaChannelAlloc    = 0x00U;

        st = Vc7AudioSetupStream(Ext, tid, &cfg);
        if (!NT_SUCCESS(st)) {
            return st;
        }
        st = Vc7AudioControlStream(Ext, tid, TRUE, TRUE);
        if (!NT_SUCCESS(st)) {
            return st;
        }

        RtlZeroMemory(chStatus, sizeof(chStatus));
        chStatus[0] = 0x04U; /* Consumer LPCM, SW copyright permitted, 2ch */
        chStatus[3] = 0x02U; /* 48 kHz */
        chStatus[4] = 0x02U; /* 16-bit word length */

        Vc7AcquireModeLock(Ext);
        if (!Ext->Started || Ext->Removing || !Ext->Targets[tid].PoweredOn) {
            Vc7ReleaseModeLock(Ext);
            (VOID)Vc7AudioControlStream(Ext, tid, FALSE, TRUE);
            return STATUS_DEVICE_NOT_READY;
        }

        acrN   = Vc7MmioRead32(Ext, g_HdmiPorts[tid].Tx, HDMI_CRP_CFG) & HDMI_CRP_CFG_N_MASK;
        acrCts = Vc7MmioRead32(Ext, g_HdmiPorts[tid].Tx, HDMI_CTS_0);

        for (ULONG f = 0UL; f < totalFrames; f++) {
            SHORT samp   = s_Sine1kHz48k[f % 48UL];
            ULONG fMod   = f % 192UL;
            ULONG words[2];

            words[0] = Vc7PackIec958Subframe16(samp, fMod, 0UL, chStatus);
            words[1] = Vc7PackIec958Subframe16(samp, fMod, 1UL, chStatus);

            for (ULONG c = 0UL; c < 2UL; c++) {
                BOOLEAN ready = FALSE;
                for (ULONG poll = 0UL; poll < 2000UL; poll++) {
                    if ((Vc7MmioRead32NoFence(Ext, Vc7MmioMaiHd, HD_MAI_CTL(tid)) & VC7_HD_MAI_CTL_FULL) == 0UL) {
                        ready = TRUE;
                        break;
                    }
                    KeStallExecutionProcessor(5);
                }
                if (!ready) {
                    timeouts++;
                    break;
                }
                Vc7MmioWrite32(Ext, Vc7MmioMaiHd, HD_MAI_DATA(tid), words[c]);
            }

            if (timeouts != 0UL) {
                break;
            }
            pushed++;

            if (f == (totalFrames / 2UL)) {
                VC7_MMIO_SLOT tx = g_HdmiPorts[tid].Tx;
                AudioPkt->MidRamPacketStatus = Vc7MmioRead32(Ext, tx, HDMI_RAM_PACKET_STATUS);
                AudioPkt->MidMaiCtl          = Vc7MmioRead32(Ext, Vc7MmioMaiHd, HD_MAI_CTL(tid));
                AudioPkt->MidCrpCfg          = Vc7MmioRead32(Ext, tx, HDMI_CRP_CFG);
                AudioPkt->MidCts0            = Vc7MmioRead32(Ext, tx, HDMI_CTS_0);
            }
        }

        AudioPkt->ToneFramesTarget = totalFrames;
        AudioPkt->ToneFramesPushed = pushed;
        AudioPkt->ToneFifoTimeouts = timeouts;
        AudioPkt->ToneAcrN         = acrN;
        AudioPkt->ToneAcrCts       = acrCts;
        Vc7ReleaseModeLock(Ext);

        if (holdMs > 0UL && !Ext->Removing) {
            LARGE_INTEGER delay;
            delay.QuadPart = -((LONGLONG)holdMs * 10000LL);
            (VOID)KeDelayExecutionThread(KernelMode, FALSE, &delay);
        }

        if (!keepOn) {
            (VOID)Vc7AudioControlStream(Ext, tid, FALSE, TRUE);
        }

        Vc7AcquireModeLock(Ext);
        if (Ext->Started && !Ext->Removing) {
            Vc7FillAudioEscapeRegsLocked(Ext, AudioPkt);
        }
        Vc7ReleaseModeLock(Ext);
        return (timeouts == 0UL && pushed == totalFrames) ? STATUS_SUCCESS : STATUS_IO_TIMEOUT;
    }

    return STATUS_INVALID_PARAMETER;
}
