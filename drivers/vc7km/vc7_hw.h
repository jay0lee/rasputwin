/*
 * RasPutWin - BCM2712 / VideoCore VII Hardware Definitions (vc7_hw.h)
 *
 * Matches unified ACPI\BRCM2720 (_SB.VC7D) resource table in Dsdt.asl:
 *   - 33 MMIO memory apertures (HVS6, MOP/MOPLET, DISP/AON/BSC INTC, PV0/1,
 *     DVP, MAI Audio, HDMI0[0..8], HDMI1[0..8], V3D 7.1.6 Hub/Core0/SMS, HEVC)
 *   - 8 GICv2 interrupt lines (DISP L2, PV0, PV1, AON L2, BSC L2, V3D Core0,
 *     V3D Hub, HEVC)
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 */

#ifndef _VC7_HW_H_
#define _VC7_HW_H_

typedef enum _VC7_MMIO_SLOT {
    Vc7MmioHvs = 0,          /* 00: 0x107c580000 (0x1a000) HVS6 Scaler & Dlist */
    Vc7MmioMop,              /* 01: 0x107c500000 (0x28)    MOP Transposer */
    Vc7MmioMoplet,           /* 02: 0x107c501000 (0x20)    MOPLET Transposer */
    Vc7MmioDispIntc,         /* 03: 0x107c502000 (0x30)    Display L2 INTC */
    Vc7MmioPv0,              /* 04: 0x107c410000 (0x100)   PixelValve 0 */
    Vc7MmioPv1,              /* 05: 0x107c411000 (0x100)   PixelValve 1 */
    Vc7MmioDvp,              /* 06: 0x107c700000 (0x10)    HDMI DVP Top Reset/Clk */
    Vc7MmioMaiHd,            /* 07: 0x107c720000 (0x100)   MAI HDMI Audio HD */
    Vc7MmioAonIntc,          /* 08: 0x107d510600 (0x30)    AON HDMI HPD/CEC INTC */
    Vc7MmioBscIntc,          /* 09: 0x107d508380 (0x10)    BSC DDC INTC */

    Vc7MmioHdmi0Tx,          /* 10: 0x107c701400 (0x300)   HDMI0 TX Core */
    Vc7MmioHdmi0Dvp,         /* 11: 0x107c701000 (0x200)   HDMI0 DVP */
    Vc7MmioHdmi0Phy,         /* 12: 0x107c701d00 (0x300)   HDMI0 PHY */
    Vc7MmioHdmi0Rm,          /* 13: 0x107c702000 (0x080)   HDMI0 RM */
    Vc7MmioHdmi0Pkt,         /* 14: 0x107c703800 (0x200)   HDMI0 Packet RAM */
    Vc7MmioHdmi0Meta,        /* 15: 0x107c704000 (0x800)   HDMI0 Metadata */
    Vc7MmioHdmi0Csc,         /* 16: 0x107c700100 (0x080)   HDMI0 CSC */
    Vc7MmioHdmi0Cec,         /* 17: 0x107d510800 (0x100)   HDMI0 CEC */
    Vc7MmioHdmi0Ddc,         /* 18: 0x107d508200 (0x058)   HDMI0 DDC I2C */

    Vc7MmioHdmi1Tx,          /* 19: 0x107c706400 (0x300)   HDMI1 TX Core */
    Vc7MmioHdmi1Dvp,         /* 20: 0x107c706000 (0x200)   HDMI1 DVP */
    Vc7MmioHdmi1Phy,         /* 21: 0x107c706d00 (0x300)   HDMI1 PHY */
    Vc7MmioHdmi1Rm,          /* 22: 0x107c707000 (0x080)   HDMI1 RM */
    Vc7MmioHdmi1Pkt,         /* 23: 0x107c708800 (0x200)   HDMI1 Packet RAM */
    Vc7MmioHdmi1Meta,        /* 24: 0x107c709000 (0x800)   HDMI1 Metadata */
    Vc7MmioHdmi1Csc,         /* 25: 0x107c700180 (0x080)   HDMI1 CSC */
    Vc7MmioHdmi1Cec,         /* 26: 0x107d511000 (0x100)   HDMI1 CEC */
    Vc7MmioHdmi1Ddc,         /* 27: 0x107d508280 (0x058)   HDMI1 DDC I2C */

    Vc7MmioV3dHub,           /* 28: 0x1002000000 (0x4000)  V3D 7.1.6 Hub + MMU */
    Vc7MmioV3dCore0,         /* 29: 0x1002008000 (0x6000)  V3D 7.1.6 Core0 */
    Vc7MmioV3dSms,           /* 30: 0x1002030800 (0x700)   V3D 7.1.6 SMS Reset/Power */

    Vc7MmioHevcDec,          /* 31: 0x1000800000 (0x10000) HEVC Stateless Decoder */
    Vc7MmioHevcIntc,         /* 32: 0x1000840000 (0x1000)  HEVC L2 INTC */

    Vc7MmioCount
} VC7_MMIO_SLOT;

typedef enum _VC7_IRQ_SLOT {
    Vc7IrqDispL2 = 0,        /* 0: GIC 129 Display L2 INTC (HVS EOF, MOP) */
    Vc7IrqPv0,               /* 1: GIC 133 PixelValve 0 */
    Vc7IrqPv1,               /* 2: GIC 142 PixelValve 1 */
    Vc7IrqAonL2,             /* 3: GIC 271 AON L2 INTC (HDMI HPD, CEC) */
    Vc7IrqBscL2,             /* 4: GIC 274 BSC DDC L2 INTC */
    Vc7IrqV3dCore0,          /* 5: GIC 282 V3D Core0 (Bin/Render/CSD) */
    Vc7IrqV3dHub,            /* 6: GIC 281 V3D Hub (TFU/MMU) */
    Vc7IrqHevc,              /* 7: GIC 130 HEVC Decode Phase 1/2 */

    Vc7IrqCount
} VC7_IRQ_SLOT;

/* Fixed physical addresses used strictly for pre-StartDevice IRQ masking in AddDevice */
#define VC7_PHYS_DISP_INTC            0x107C502000ULL
#define VC7_LEN_DISP_INTC             0x30UL
#define VC7_PHYS_PV0                  0x107C410000ULL
#define VC7_PHYS_PV1                  0x107C411000ULL
#define VC7_LEN_PV                    0x100UL
#define VC7_PHYS_AON_INTC             0x107D510600ULL
#define VC7_LEN_AON_INTC              0x30UL
#define VC7_PHYS_BSC_INTC             0x107D508380ULL
#define VC7_LEN_BSC_INTC              0x10UL
#define VC7_PHYS_HEVC_INTC            0x1000840000ULL
#define VC7_LEN_HEVC_INTC             0x20UL
#define VC7_PHYS_UART10               0x107D001000ULL
#define VC7_LEN_UART10                0x40UL
#define PL011_DR                      0x00UL
#define PL011_FR                      0x18UL
#define PL011_FR_TXFF                 (1UL << 5)

/* =========================================================================
 * L2 Interrupt Controllers (brcm,bcm2711-l2-intc & brcm,bcm7271-l2-intc)
 * ========================================================================= */
#define L2_2711_CPU_STATUS            0x00UL
#define L2_2711_CPU_CLEAR             0x08UL
#define L2_2711_CPU_MASK_STATUS       0x0CUL
#define L2_2711_CPU_MASK_SET          0x10UL
#define L2_2711_CPU_MASK_CLEAR        0x14UL

#define L2_7271_CPU_STATUS            0x00UL
#define L2_7271_CPU_MASK_STATUS       0x04UL
#define L2_7271_CPU_MASK_SET          0x08UL
#define L2_7271_CPU_MASK_CLEAR        0x0CUL

/* Display L2 INTC bits from bcm2712.dtsi (hvs@107c580000: ch0-eof=2, ch1-eof=9, ch2-eof=16) */
#define VC7_DISP_IRQ_HVS_CH0_EOF      (1UL << 2)
#define VC7_DISP_IRQ_HVS_CH1_EOF      (1UL << 9)
#define VC7_DISP_IRQ_HVS_EOF_MASK     (VC7_DISP_IRQ_HVS_CH0_EOF | VC7_DISP_IRQ_HVS_CH1_EOF)

/* AON INTC bits from bcm2712.dtsi */
#define VC7_AON_IRQ_HDMI0_HPD_CONN    (1UL << 7)
#define VC7_AON_IRQ_HDMI0_HPD_REM     (1UL << 8)
#define VC7_AON_IRQ_HDMI1_HPD_CONN    (1UL << 14)
#define VC7_AON_IRQ_HDMI1_HPD_REM     (1UL << 15)
#define VC7_AON_IRQ_HPD_MASK          (VC7_AON_IRQ_HDMI0_HPD_CONN | VC7_AON_IRQ_HDMI0_HPD_REM | \
                                       VC7_AON_IRQ_HDMI1_HPD_CONN | VC7_AON_IRQ_HDMI1_HPD_REM)

/* =========================================================================
 * BCM2712 HVS6 / SCALER6 (C1 = 0x53) & SCALER6D (D0 = 0x54) Registers
 * ========================================================================= */
#define SCALER6_VERSION               0x0000UL
#define SCALER6_VERSION_MASK          0x000000FFUL
#define SCALER6_VERSION_C0            0x53UL
#define SCALER6_VERSION_D0            0x54UL

#define SCALER6_CXM_SIZE              0x0004UL
#define SCALER6_LBM_SIZE              0x0008UL
#define SCALER6_UBM_SIZE              0x000CUL
#define SCALER6_COBA_SIZE             0x0010UL
#define SCALER6_COB_SIZE              0x0014UL
#define SCALER6_CONTROL               0x0020UL
#define SCALER6_CONTROL_HVS_EN        (1UL << 31)
#define SCALER6_CONTROL_PF_LINES(x)   (((x) & 0x1FUL) << 18)
#define SCALER6_CONTROL_MAX_REQS(x)   (((x) & 0xFUL) << 4)
#define SCALER6_FETCHER_STATUS        0x0024UL
#define SCALER6_FETCH_STATUS          0x0028UL
#define SCALER6_HANDLE_ERROR          0x002CUL

/* C0/C1 stepping channel registers (stride 0x20) */
#define SCALER6_DISP0_CTRL0           0x0030UL
#define SCALER6_DISP0_CTRL1           0x0034UL
#define SCALER6_DISP0_BGND            0x0038UL
#define SCALER6_DISP0_LPTRS           0x003CUL
#define SCALER6_DISP0_COB             0x0040UL
#define SCALER6_DISP0_STATUS          0x0044UL
#define SCALER6_DISP0_DL              0x0048UL
#define SCALER6_DISP0_RUN             0x004CUL
#define SCALER6_C_CH_STRIDE           0x0020UL
#define SCALER6_PRI_MAP0              0x00B8UL
#define SCALER6_PRI_MAP1              0x00BCUL

/* D0 stepping channel registers (stride 0x40) */
#define SCALER6D0_PRI_MAP0            0x0038UL
#define SCALER6D0_PRI_MAP1            0x003CUL
#define SCALER6D0_DISP0_CTRL0         0x0100UL
#define SCALER6D0_DISP0_CTRL1         0x0104UL
#define SCALER6D0_DISP0_BGND0         0x0108UL
#define SCALER6D0_DISP0_BGND1         0x010CUL
#define SCALER6D0_DISP0_LPTRS         0x0110UL
#define SCALER6D0_DISP0_COB           0x0114UL
#define SCALER6D0_DISP0_STATUS        0x0118UL
#define SCALER6D0_DISP0_DL            0x011CUL
#define SCALER6D0_DISP0_RUN           0x0120UL
#define SCALER6D0_CH_STRIDE           0x0040UL

/* Error status */
#define SCALER6_BAD_COB               0x0224UL
#define SCALER6_BAD_LBM               0x0228UL
#define SCALER6_BAD_UPM               0x022CUL
#define SCALER6_BAD_AXI               0x0230UL

/* Channel control/status bitfields (identical between C1 and D0) */
#define SCALER6_DISPX_CTRL0_ENB       (1UL << 31)
#define SCALER6_DISPX_CTRL0_RESET     (1UL << 30)
#define SCALER6_DISPX_CTRL0_FWIDTH(v) (((v) & 0x1FFFUL) << 16)
#define SCALER6_DISPX_CTRL0_ONESHOT   (1UL << 15)
#define SCALER6_DISPX_CTRL0_LINES(v)  ((v) & 0x1FFFUL)

#define SCALER6_DISPX_CTRL1_BGENB     (1UL << 8)
#define SCALER6_DISPX_CTRL1_INTLACE   (1UL << 0)

#define SCALER6_DISPX_LPTRS_MASK      0x0FFFUL
#define SCALER6_DISPX_DL_MASK         0x0FFFUL
#define SCALER6_DISPX_COB_VAL(top, base) ((((top) & 0xFFFFUL) << 16) | ((base) & 0xFFFFUL))

#define SCALER6_DISPX_STATUS_EMPTY        (1UL << 22)
#define SCALER6_DISPX_STATUS_FRCNT_SHIFT  16
#define SCALER6_DISPX_STATUS_FRCNT_MASK   (0x3FUL << 16)
#define SCALER6_DISPX_STATUS_MODE_SHIFT   13
#define SCALER6_DISPX_STATUS_MODE_MASK    (0x3UL << 13)
#define SCALER6_DISPX_STATUS_MODE_DISABLED 0UL
#define SCALER6_DISPX_STATUS_YLINE_MASK   0x1FFFUL

/* HVS6 Display List (dlist) memory window */
#define SCALER6_DLIST_OFFSET          0x4000UL
#define SCALER6_DLIST_WORDS           4096UL
#define HVS_UBM_WORD_SIZE             256UL
#define HVS_UBM_WORDS_TOTAL           2048UL
#define HVS_UPM_HANDLES_MAX           32UL

/* HVS6 DLIST word bitfields */
#define SCALER6_CTL0_END              (1UL << 31)
#define SCALER6_CTL0_VALID            (1UL << 30)
#define SCALER6_CTL0_NEXT(v)          (((v) & 0x3FUL) << 24)
#define SCALER6_CTL0_ADDR_LINEAR      (0UL << 20)
#define SCALER6_CTL0_ADDR_128B        (1UL << 20)
#define SCALER6_CTL0_ADDR_256B        (2UL << 20)
#define SCALER6_CTL0_ALPHA_MASK_NONE  (0UL << 18)
#define SCALER6_CTL0_ALPHA_MASK_FIXED (3UL << 18)
#define SCALER6_CTL0_UNITY            (1UL << 15)
#define SCALER6_CTL0_ORDERRGBA(v)     (((v) & 0x3UL) << 13)
#define SCALER6_CTL0_SCL1_MODE(v)     (((v) & 0x7UL) << 8)
#define SCALER6_CTL0_SCL0_MODE(v)     (((v) & 0x7UL) << 5)
#define SCALER6_CTL0_PIXEL_FORMAT(v)  ((v) & 0x1FUL)

#define HVS_PIXEL_FORMAT_RGBA8888     7UL
#define HVS_PIXEL_FORMAT_YCBCR_YUV420_2PLANE 9UL
#define HVS_PIXEL_FORMAT_RGBA1010102  16UL
#define HVS_PIXEL_FORMAT_YCBCR_10BIT  17UL
#define HVS_PIXEL_FORMAT_YCBCR_P010   24UL
#define HVS_PIXEL_ORDER_RGBA          0UL
#define HVS_PIXEL_ORDER_BGRA          1UL
#define HVS_PIXEL_ORDER_ARGB          2UL /* Windows little-endian B8G8R8X8 / B8G8R8A8 */
#define HVS_PIXEL_ORDER_ABGR          3UL

#define HVS_SCL_MODE_PPF              0UL
#define HVS_SCL_MODE_TPZ              3UL
#define HVS_SCL_MODE_PPF_H            4UL
#define HVS_SCL_MODE_PPF_V            5UL

/* Resident PPF filter kernel offsets in HVS6 Dlist SRAM [0x000..0x03F] */
#define VC7_DLIST_KERNEL_SYMCUBIC     0x001UL
#define VC7_DLIST_KERNEL_MITCHELL     0x020UL
#define VC7_DLIST_KERNEL_NEAREST      0x02DUL

#define SCALER6_POS0_START_Y(v)       (((ULONG)(v) & 0x1FFFUL) << 16)
#define SCALER6_POS0_HFLIP            (1UL << 15)
#define SCALER6_POS0_START_X(v)       ((ULONG)(v) & 0x1FFFUL)

#define SCALER6_CTL2_ALPHA_MODE_PIPE  (0UL << 30)
#define SCALER6_CTL2_ALPHA_MODE_FIXED (1UL << 30)
#define SCALER6_CTL2_ALPHA_PREMULT    (1UL << 29)
#define SCALER6_CTL2_ALPHA_MIX        (1UL << 28)
#define SCALER6_CTL2_CSC_ENABLE       (1UL << 25)
#define SCALER6_CTL2_CSC_INDEX(x)     (((x) & 0xFUL) << 16)
#define SCALER6_CTL2_ALPHA(v)         (((v) & 0xFFFUL) << 4)

#define SCALER6_POS1_SCL_LINES(v)     (((v) & 0x1FFFUL) << 16)
#define SCALER6_POS1_SCL_WIDTH(v)     ((v) & 0x1FFFUL)
#define SCALER6_POS2_SRC_LINES(v)     (((v) & 0x1FFFUL) << 16)
#define SCALER6_POS2_SRC_WIDTH(v)     ((v) & 0x1FFFUL)

#define SCALER6_PTR0_VFLIP            (1UL << 31)
#define SCALER6_PTR0_UPM_BASE(w)      (((w) & 0x1FFFUL) << 16)
#define SCALER6_PTR0_UPM_HANDLE(h)    (((h) & 0x1FUL) << 10)
#define SCALER6_PTR0_UPM_BUFF_2LINES  (0UL << 8)
#define SCALER6_PTR0_UPPER_ADDR(p40)  ((ULONG)(((p40) >> 32) & 0xFFULL))
#define SCALER6_PTR2_PITCH(p)         ((p) & 0x1FFFFUL)
#define SCALER6_PTR2_SAND(fetch32, colH) ((((fetch32) & 0xFFFFUL) << 16) | ((colH) & 0xFFFFUL))

/* =========================================================================
 * PixelValve (PV0/PV1)
 * ========================================================================= */
#define PV_CONTROL                    0x00UL
#define PV_CONTROL_FIFO_LEVEL_HI(v)   ((((v) >> 6) & 0x3UL) << 25)
#define PV_CONTROL_FORMAT_24          (0UL << 21)
#define PV_CONTROL_FIFO_LEVEL_LO(v)   (((v) & 0x3FUL) << 15)
#define PV_CONTROL_CLR_AT_START       (1UL << 14)
#define PV_CONTROL_TRIGGER_UNDERFLOW  (1UL << 13)
#define PV_CONTROL_WAIT_HSTART        (1UL << 12)
#define PV_CONTROL_CLK_SEL_HDMI       (0UL << 2) /* bcm2712 PV0/1 encoder index 0 */
#define PV_CONTROL_FIFO_CLR           (1UL << 1)
#define PV_CONTROL_EN                 (1UL << 0)

#define PV_V_CONTROL                  0x04UL
#define PV_VCONTROL_ODD_TIMING        (1UL << 29)
#define PV_VCONTROL_INTERLACE         (1UL << 4)
#define PV_VCONTROL_CONTINUOUS        (1UL << 1)
#define PV_VCONTROL_VIDEN             (1UL << 0)

#define PV_VSYNCD_EVEN                0x08UL
#define PV_HORZA                      0x0CUL
#define PV_HORZB                      0x10UL
#define PV_VERTA                      0x14UL
#define PV_VERTB                      0x18UL
#define PV_VERTA_EVEN                 0x1CUL
#define PV_VERTB_EVEN                 0x20UL
#define PV_INTEN                      0x24UL
#define PV_INTSTAT                    0x28UL
#define PV_INT_VFP_START              (1UL << 7)
#define PV_STAT                       0x2CUL
#define PV_HACT_ACT                   0x30UL
#define PV_MUX_CFG                    0x34UL
#define PV_MUX_CFG_NO_SWAP            (8UL << 2)
#define PV_PIPE_INIT_CTRL             0x94UL

/* =========================================================================
 * HDMI DVP Top (0x107c700000), MAI_HD (0x107c720000), & VC6 HDMI0/1
 * ========================================================================= */
#define DVP_HT_RPI_SW_INIT            0x04UL
#define DVP_HT_RPI_MISC_CONFIG        0x08UL
#define DVP_MISC_HDMI0_CLK_DIS        (1UL << 3)
#define DVP_MISC_HDMI1_CLK_DIS        (1UL << 4)

/* MAI_HD (Vc7MmioMaiHd) */
#define HD_DVP_CTL                    0x0000UL
#define HD_MAI_CTL(port)              (((port) == 0) ? 0x0010UL : 0x0030UL)
#define HD_MAI_THR(port)              (((port) == 0) ? 0x0014UL : 0x0034UL)
#define HD_MAI_FMT(port)              (((port) == 0) ? 0x0018UL : 0x0038UL)
#define HD_MAI_DATA(port)             (((port) == 0) ? 0x001CUL : 0x003CUL)
#define HD_MAI_SMP(port)              (((port) == 0) ? 0x0020UL : 0x0040UL)
#define HD_VID_CTL(port)              (((port) == 0) ? 0x0044UL : 0x0048UL)
#define HD_FRAME_COUNT(port)          (((port) == 0) ? 0x0060UL : 0x0064UL)

#define VC7_MAI_HD_PHYS_BASE          0x107C720000ULL
#define VC7_MAI_DATA_PHYS(port)       (VC7_MAI_HD_PHYS_BASE + (ULONGLONG)HD_MAI_DATA(port))
#define VC7_MAI_AUDIO_CLOCK_HZ        108000000UL /* Fixed 108 MHz parent (/clk-108M -> clock@7c700000) */

#define VC7_HD_MAI_CTL_DLATE          (1UL << 15)
#define VC7_HD_MAI_CTL_BUSY           (1UL << 14)
#define VC7_HD_MAI_CTL_CHALIGN        (1UL << 13)
#define VC7_HD_MAI_CTL_WHOLSMP        (1UL << 12)
#define VC7_HD_MAI_CTL_FULL           (1UL << 11)
#define VC7_HD_MAI_CTL_EMPTY          (1UL << 10)
#define VC7_HD_MAI_CTL_FLUSH          (1UL << 9)
#define VC7_HD_MAI_CTL_PAREN          (1UL << 8)
#define VC7_HD_MAI_CTL_CHNUM(ch)      (((ch) & 0xFUL) << 4)
#define VC7_HD_MAI_CTL_ENABLE         (1UL << 3)
#define VC7_HD_MAI_CTL_ERRORE         (1UL << 2)
#define VC7_HD_MAI_CTL_ERRORF         (1UL << 1)
#define VC7_HD_MAI_CTL_RESET          (1UL << 0)

/* 32-word MAI_HD FIFO watermarks: PANICHIGH=0x10, PANICLOW=0x10, DREQHIGH=0x10, DREQLOW=0x10 */
#define VC7_HD_MAI_THR_DEFAULT        0x10101010UL

/* HD_MAI_FMT: [23:16] = AudioFormat (2 = PCM), [15:8] = SampleRate enum */
#define VC7_HD_MAI_FMT_PCM            (2UL << 16)
#define VC7_HD_MAI_FMT_RATE(code)     (((code) & 0xFFUL) << 8)

#define VC4_HD_VID_CTL_ENABLE         (1UL << 31)
#define VC4_HD_VID_CTL_UNDERFLOW_EN   (1UL << 30)
#define VC4_HD_VID_CTL_FRAME_RST      (1UL << 29)
#define VC4_HD_VID_CTL_VSYNC_LOW      (1UL << 28)
#define VC4_HD_VID_CTL_HSYNC_LOW      (1UL << 27)
#define VC4_HD_VID_CTL_CLRSYNC        (1UL << 24)
#define VC4_HD_VID_CTL_CLRRGB         (1UL << 23)
#define VC4_HD_VID_CTL_BLANKPIX       (1UL << 18)
#define VC4_HD_VID_CTL_BLANK_INS_EN   (1UL << 16)

/* HDMI TX Core (Vc7MmioHdmi0Tx / Vc7MmioHdmi1Tx - identical offsets on VC6) */
#define HDMI_FIFO_CTL                 0x007CUL
#define HDMI_FIFO_CTL_RECENTER_DONE   (1UL << 14)
#define HDMI_FIFO_CTL_RECENTER        (1UL << 6)
#define HDMI_FIFO_CTL_MASTER_SLAVE_N  (1UL << 0)
#define HDMI_FIFO_VALID_WRITE_MASK    0xEFFFUL

#define HDMI_MAI_CHANNEL_MAP          0x00A4UL /* POR = 0x76543210 */
#define HDMI_MAI_CHANNEL_MAP_POR      0x76543210UL
#define HDMI_MAI_CONFIG               0x00A8UL /* POR = 0x00000003 */
#define HDMI_MAI_FORMAT               0x00B0UL /* POR = 0x00000009 */
#define HDMI_AUDIO_PACKET_CONFIG      0x00C0UL /* POR = 0x21000403 */
#define HDMI_RAM_PACKET_CONFIG        0x00C4UL
#define HDMI_RAM_PACKET_ENABLE        (1UL << 16)
#define HDMI_RAM_PACKET_STATUS        0x00CCUL
#define HDMI_CRP_CFG                  0x00D0UL /* POR = 0x0C000000 */
#define HDMI_CTS_0                    0x00D4UL
#define HDMI_CTS_1                    0x00D8UL
#define HDMI_PACKET_STRIDE            0x24UL

#define HDMI_MAI_CONFIG_FORMAT_REVERSE          (1UL << 27)
#define HDMI_MAI_CONFIG_BIT_REVERSE             (1UL << 26)
#define HDMI_MAI_CONFIG_CHANNEL_MASK(mask)      ((mask) & 0xFFFFUL)

#define HDMI_AUDIO_PKT_ZERO_DATA_ON_SAMPLE_FLAT (1UL << 29)
#define HDMI_AUDIO_PKT_ZERO_DATA_ON_INACTIVE_CH (1UL << 24)
#define HDMI_AUDIO_PKT_LAYOUT_1                 (1UL << 15) /* 0 = Layout 0 (2ch), 1 = Layout 1 (>2ch) */
#define HDMI_AUDIO_PKT_B_FRAME_ID(id)           (((id) & 0xFUL) << 10)
#define HDMI_AUDIO_PKT_CEA_MASK(mask)           ((mask) & 0xFFUL)

#define HDMI_CRP_CFG_CLK_PACKET_EN              (1UL << 27)
#define HDMI_CRP_CFG_USE_MAI_BUS_SYNC_FOR_CTS   (1UL << 26)
#define HDMI_CRP_CFG_EXTERNAL_CTS_EN            (1UL << 24)
#define HDMI_CRP_CFG_N_MASK                     0x000FFFFFUL

#define HDMI_SCHEDULER_CONTROL        0x00E8UL
#define HDMI_SCHED_MANUAL_FORMAT      (1UL << 15)
#define HDMI_SCHED_IGNORE_VSYNC_PRED  (1UL << 5)
#define HDMI_SCHED_HDMI_ACTIVE        (1UL << 1)
#define HDMI_SCHED_MODE_HDMI          (1UL << 0)

#define HDMI_HORZA                    0x00ECUL
#define HDMI_HORZB                    0x00F0UL
#define HDMI_VERTA0                   0x00F4UL
#define HDMI_VERTB0                   0x00F8UL
#define HDMI_VERTA1                   0x0100UL
#define HDMI_VERTB1                   0x0104UL
#define HDMI_MISC_CONTROL             0x0114UL
#define HDMI_DEEP_COLOR_CONFIG_1      0x018CUL
#define HDMI_GCP_CONFIG               0x0194UL
#define HDMI_GCP_WORD_1               0x0198UL
#define HDMI_HOTPLUG                  0x01C8UL
#define HDMI_HOTPLUG_CONNECTED        (1UL << 0)
#define HDMI_SCRAMBLER_CTL            0x01C4UL
#define HDMI_SCRAMBLER_CTL_ENABLE     (1UL << 0)

/* HDMI Port DVP (Vc7MmioHdmi0Dvp / Hdmi1Dvp) */
#define HDMI_DVP_CLOCK_STOP           0x00BCUL
#define HDMI_DVP_CLOCK_STOP_PIXEL     (1UL << 1)
#define HDMI_VEC_INTERFACE_CFG        0x00F0UL
#define HDMI_VEC_INTERFACE_XBAR       0x00F4UL

/* HDMI CSC (Vc7MmioHdmi0Csc / Hdmi1Csc) */
#define HDMI_CSC_CTL                  0x0000UL
#define HDMI_CSC_12_11                0x0004UL
#define HDMI_CSC_14_13                0x0008UL
#define HDMI_CSC_22_21                0x000CUL
#define HDMI_CSC_24_23                0x0010UL
#define HDMI_CSC_32_31                0x0014UL
#define HDMI_CSC_34_33                0x0018UL
#define HDMI_CSC_CHANNEL_CTL          0x002CUL

/* HDMI VC6 PHY & RM */
#define HDMI_PHY_RESET_CTL            0x0000UL
#define HDMI_PHY_POWERUP_CTL          0x0004UL
#define HDMI_PHY_CTL_0                0x0008UL
#define HDMI_PHY_CTL_1                0x000CUL
#define HDMI_PHY_CTL_2                0x0010UL
#define HDMI_PHY_CTL_CK               0x0014UL
#define HDMI_PHY_PLL_REFCLK           0x001CUL
#define HDMI_PHY_PLL_POST_KDIV        0x0028UL
#define HDMI_PHY_PLL_VCOCLK_DIV       0x002CUL
#define HDMI_PHY_PLL_CFG              0x0044UL
#define HDMI_PHY_TMDS_CLK_WORD_SEL    0x0054UL
#define HDMI_PHY_PLL_MISC_0           0x0060UL
#define HDMI_PHY_PLL_MISC_1           0x0064UL
#define HDMI_PHY_PLL_MISC_2           0x0068UL
#define HDMI_PHY_PLL_MISC_3           0x006CUL
#define HDMI_PHY_PLL_MISC_4           0x0070UL
#define HDMI_PHY_PLL_MISC_5           0x0074UL
#define HDMI_PHY_PLL_MISC_6           0x0078UL
#define HDMI_PHY_PLL_MISC_7           0x007CUL
#define HDMI_PHY_PLL_MISC_8           0x0080UL
#define HDMI_PHY_PLL_RESET_CTL        0x0190UL
#define HDMI_PHY_PLL_POWERUP_CTL      0x0194UL

#define HDMI_RM_CONTROL               0x0000UL
#define HDMI_RM_OFFSET                0x0018UL
#define HDMI_RM_FORMAT                0x001CUL

/* BSC DDC I2C Master (brcmstb-i2c) */
#define BSC_CHIP_ADDRESS              0x0000UL
#define BSC_DATA_IN(i)                (0x0004UL + ((i) * 4UL))
#define BSC_CNT_REG                   0x0024UL
#define BSC_CTL_REG                   0x0028UL
#define BSC_IIC_ENABLE                0x002CUL
#define BSC_DATA_OUT(i)               (0x0030UL + ((i) * 4UL))
#define BSC_CTLHI_REG                 0x0050UL
#define BSC_SCL_PARAM                 0x0054UL

#define BSC_CTL_DTF_WR                0x00000000UL
#define BSC_CTL_DTF_RD                0x00000001UL
#define BSC_CTL_SCL_SEL_93K           (0UL << 4)
#define BSC_CTL_SCL_SEL_97K           (1UL << 4)
#define BSC_CTL_DIV_CLK               (1UL << 7)
#define BSC_IIC_RESTART               (1UL << 6)
#define BSC_IIC_NOSTART               (1UL << 5)
#define BSC_IIC_NOSTOP                (1UL << 4)
#define BSC_IIC_NOACK                 (1UL << 2)
#define BSC_IIC_INTRP                 (1UL << 1)
#define BSC_IIC_ENABLE_BIT            (1UL << 0)
#define BSC_CTLHI_DATAREG_SIZE4       (1UL << 6)
#define BSC_CTLHI_WAIT_EN             (1UL << 4)

/* =========================================================================
 * V3D 7.1.6 Hub, MMU, SMS, and TFU (M1.3 Blit + M2 3D)
 * ========================================================================= */
#define V3D_SMS_REE_CS                0x0000UL
#define V3D_SMS_TEE_CS                0x0400UL
#define V3D_SMS_POWER_OFF             (1UL << 30)
#define V3D_SMS_CLEAR_POWER_OFF       (1UL << 29)
#define V3D_SMS_STATE_MASK            0x0FUL
#define V3D_SMS_STATE_IDLE            0x0UL
#define V3D_SMS_STATE_ISOLATING_RESET 0xAUL
#define V3D_SMS_STATE_RESETTING       0xBUL
#define V3D_SMS_STATE_ISOLATING_PWROFF 0xCUL
#define V3D_SMS_STATE_POWER_OFF       0xDUL
#define V3D_SMS_DO_RESET              0x4UL

#define V3D_CTL_IDENT0                0x0000UL
#define V3D_CTL_IDENT1                0x0004UL
#define V3D_CTL_IDENT2                0x0008UL
#define V3D_CTL_MISCCFG               0x0018UL
#define V3D_CTL_SLCACTL               0x0024UL
#define V3D_CTL_L2TCACTL              0x0030UL
#define V3D_L2TCACTL_L2TFLS           (1UL << 0)
#define V3D_L2TCACTL_FLM_FLUSH        (0UL << 1)
#define V3D_L2TCACTL_FLM_CLEAR        (1UL << 1)
#define V3D_L2TCACTL_FLM_CLEAN        (2UL << 1)
#define V3D_L2TCACTL_TMUWCF           (1UL << 8)
#define V3D_CTL_L2TFLSTA              0x0034UL
#define V3D_CTL_L2TFLEND              0x0038UL

#define V3D_CTL_INT_STS               0x0050UL
#define V3D_CTL_INT_SET               0x0054UL
#define V3D_CTL_INT_CLR               0x0058UL
#define V3D_CTL_INT_MSK_STS           0x005CUL
#define V3D_CTL_INT_MSK_SET           0x0060UL
#define V3D_CTL_INT_MSK_CLR           0x0064UL
#define V3D_CTL_INT_FRDONE            (1UL << 0)
#define V3D_CTL_INT_FLDONE            (1UL << 1)
#define V3D_CTL_INT_OUTOMEM           (1UL << 2)
#define V3D_CTL_INT_SPILLUSE          (1UL << 3)
#define V3D_CTL_INT_TRFB              (1UL << 4)
#define V3D_CTL_INT_PCTR_V71          (1UL << 5)
#define V3D_CTL_INT_CSDDONE_V71       (1UL << 6)

/* V3D 7.1.6 Command List Executor (Core0) */
#define V3D_CLE_CT0CS                 0x0100UL
#define V3D_CLE_CT1CS                 0x0104UL
#define V3D_CLE_CTCS_CTRUN            (1UL << 5)
#define V3D_CLE_CTCS_CTRSTA           (1UL << 15)
#define V3D_CLE_CT0EA                 0x0108UL
#define V3D_CLE_CT1EA                 0x010CUL
#define V3D_CLE_CT0CA                 0x0110UL
#define V3D_CLE_CT1CA                 0x0114UL
#define V3D_CLE_PCS                   0x0130UL
#define V3D_CLE_BFC                   0x0134UL
#define V3D_CLE_BFC_MASK              0x000000FFUL
#define V3D_CLE_RFC                   0x0138UL
#define V3D_CLE_RFC_MASK              0x000000FFUL
#define V3D_CLE_CT0QTS                0x015CUL
#define V3D_CLE_CT0QTS_EN             (1UL << 1)
#define V3D_CLE_CT0QBA                0x0160UL
#define V3D_CLE_CT1QBA                0x0164UL
#define V3D_CLE_CT0QEA                0x0168UL
#define V3D_CLE_CT1QEA                0x016CUL
#define V3D_CLE_CT0QMA                0x0170UL
#define V3D_CLE_CT0QMS                0x0174UL
#define V3D_V71_CLE_READAHEAD         1024UL

/* V3D 7.1.6 Primitive Tile Binner (Core0) */
#define V3D_PTB_BPCA                  0x0300UL
#define V3D_PTB_BPCS                  0x0304UL
#define V3D_PTB_BPOA                  0x0308UL
#define V3D_PTB_BPOS                  0x030CUL

/* V3D 7.1.6 Compute Shader Dispatch (Core0) */
#define V3D_CSD_STATUS                0x0900UL
#define V3D_CSD_STATUS_HAVE_QUEUED    (1UL << 0)
#define V3D_CSD_STATUS_HAVE_CURRENT   (1UL << 1)
#define V3D_CSD_STATUS_COMPLETED_MASK 0x00000FF0UL
#define V3D_V7_CSD_QUEUED_CFG0        0x0930UL
#define V3D_V7_CSD_QUEUED_CFG1        0x0934UL
#define V3D_V7_CSD_QUEUED_CFG2        0x0938UL
#define V3D_V7_CSD_QUEUED_CFG3        0x093CUL
#define V3D_V7_CSD_QUEUED_CFG4        0x0940UL
#define V3D_V7_CSD_QUEUED_CFG5        0x0944UL
#define V3D_V7_CSD_QUEUED_CFG6        0x0948UL
#define V3D_V7_CSD_QUEUED_CFG7        0x094CUL
#define V3D_V7_CSD_CURRENT_CFG0       0x0958UL

#define V3D_HUB_UIFCFG                0x0004UL
#define V3D_HUB_IDENT0                0x0008UL
#define V3D_HUB_IDENT1                0x000CUL
#define V3D_HUB_IDENT2                0x0010UL
#define V3D_HUB_IDENT3                0x0014UL
#define V3D_V7_GMP_STATUS             0x0600UL
#define V3D_V7_GMP_CFG                0x0604UL
#define V3D_V7_GMP_VIO_ADDR           0x0608UL
#define V3D_HUB_INT_STS               0x0050UL
#define V3D_HUB_INT_SET               0x0054UL
#define V3D_HUB_INT_CLR               0x0058UL
#define V3D_HUB_INT_MSK_STS           0x005CUL
/* Per Broadcom V3D spec: MSK_SET masks/disables (1 = disabled); MSK_CLR unmasks/enables */
#define V3D_HUB_INT_MSK_SET           0x0060UL
#define V3D_HUB_INT_MSK_CLR           0x0064UL
#define V3D_HUB_INT_TFUF              (1UL << 0)
#define V3D_HUB_INT_TFUC              (1UL << 1)
#define V3D_HUB_INT_MSO               (1UL << 2)
#define V3D_HUB_INT_MMU_CAP           (1UL << 3)
#define V3D_HUB_INT_MMU_PTI           (1UL << 4)
#define V3D_HUB_INT_MMU_WRV           (1UL << 5)
#define V3D_HUB_INT_GMPV              (1UL << 6)

#define V3D_V7_TFU_CS                 0x0700UL
#define V3D_TFU_CS_TFURST             (1UL << 31)
#define V3D_TFU_CS_CVTCT_MASK         0x00FF0000UL
#define V3D_TFU_CS_BUSY               (1UL << 0)
#define V3D_V7_TFU_SU                 0x0704UL
#define V3D_V7_TFU_ICFG               0x0708UL
#define V3D_TFU_ICFG_IOC              (1UL << 0)
#define V3D71_TFU_ICFG_OTYPE_R32F     (29UL << 16)
#define V3D71_TFU_ICFG_OTYPE_RGBA8UI  (101UL << 16)
#define V3D71_TFU_ICFG_IFORMAT_RASTER (0UL << 23)
#define V3D_V7_TFU_IIA                0x070CUL
#define V3D_V7_TFU_ICA                0x0710UL
#define V3D_V7_TFU_IIS                0x0714UL
#define V3D_V7_TFU_IUA                0x0718UL
#define V3D_V7_TFU_IOC                0x071CUL
#define V3D71_TFU_IOC_FORMAT_RASTER   (0UL << 12)
#define V3D71_TFU_IOC_STRIDE_SHIFT    16UL
#define V3D_V7_TFU_IOA                0x0720UL
#define V3D_V7_TFU_IOS                0x0724UL
#define V3D_V7_TFU_COEF0              0x0728UL
#define V3D_V7_TFU_COEF1              0x072CUL
#define V3D_V7_TFU_COEF2              0x0730UL
#define V3D_V7_TFU_COEF3              0x0734UL

#define V3D_MMUC_CONTROL              0x1000UL
#define V3D_MMUC_CONTROL_CLEAR_V71    (1UL << 11)
#define V3D_MMUC_CONTROL_FLUSHING     (1UL << 2)
#define V3D_MMUC_CONTROL_FLUSH        (1UL << 1)
#define V3D_MMUC_CONTROL_ENABLE       (1UL << 0)

/* Per Broadcom V3D 7.1 (BCM2712) register layout (Linux drivers/gpu/drm/v3d/v3d_regs.h) */
#define V3D_MMU_CTL                   0x1200UL
#define V3D_MMU_CTL_ENABLE            (1UL << 0)
#define V3D_MMU_CTL_TLB_STATS_ENABLE  (1UL << 1)
#define V3D_MMU_CTL_TLB_CLEAR         (1UL << 2)
#define V3D_MMU_CTL_TLB_STATS_CLEAR   (1UL << 3)
#define V3D_MMU_CTL_TLB_CLEARING      (1UL << 7)
#define V3D_MMU_CTL_WR_VIO_EXCEPTION  (1UL << 9)
#define V3D_MMU_CTL_WR_VIO_INT        (1UL << 10)
#define V3D_MMU_CTL_WR_VIO_ABORT      (1UL << 11)
#define V3D_MMU_CTL_WR_VIO            (1UL << 12) /* W1C */
#define V3D_MMU_CTL_WR_VIO_CLR        V3D_MMU_CTL_WR_VIO
#define V3D_MMU_CTL_PT_INVALID_EN     (1UL << 16)
#define V3D_MMU_CTL_PT_INVALID_EXC    (1UL << 17)
#define V3D_MMU_CTL_PT_INVALID_INT    (1UL << 18)
#define V3D_MMU_CTL_PT_INVALID_ABORT  (1UL << 19)
#define V3D_MMU_CTL_PT_INVALID        (1UL << 20) /* W1C */
#define V3D_MMU_CTL_PT_INVALID_CLR    V3D_MMU_CTL_PT_INVALID
#define V3D_MMU_CTL_CAP_EXCEEDED_EXC  (1UL << 24)
#define V3D_MMU_CTL_CAP_EXCEEDED_INT  (1UL << 25)
#define V3D_MMU_CTL_CAP_EXCEED_ABORT  (1UL << 26)
#define V3D_MMU_CTL_CAP_EXCEEDED      (1UL << 27) /* W1C */
#define V3D_MMU_CTL_CAP_EXCEEDED_CLR  V3D_MMU_CTL_CAP_EXCEEDED
#define V3D_MMU_CTL_CONFIG_MASK \
    (V3D_MMU_CTL_ENABLE | \
     V3D_MMU_CTL_PT_INVALID_EN | \
     V3D_MMU_CTL_PT_INVALID_ABORT | \
     V3D_MMU_CTL_PT_INVALID_INT | \
     V3D_MMU_CTL_WR_VIO_ABORT | \
     V3D_MMU_CTL_WR_VIO_INT | \
     V3D_MMU_CTL_CAP_EXCEED_ABORT | \
     V3D_MMU_CTL_CAP_EXCEEDED_INT)
#define V3D_MMU_PT_PA_BASE            0x1204UL
#define V3D_MMU_VIO_ID                0x122CUL
#define V3D_MMU_ILLEGAL_ADDR          0x1230UL
#define V3D_MMU_ILLEGAL_ADDR_ENABLE   (1UL << 31)
#define V3D_MMU_VIO_ADDR              0x1234UL
#define V3D_MMU_DEBUG_INFO            0x1238UL

#define V3D_MMU_PAGE_SHIFT            12UL
#define V3D_MMU_PAGE_SIZE             4096UL
#define V3D_PTE_VALID                 (1UL << 28)
#define V3D_PTE_WRITEABLE             (1UL << 29)

#endif /* _VC7_HW_H_ */
