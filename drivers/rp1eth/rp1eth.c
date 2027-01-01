/*
 * RasPutWin - Raspberry Pi RP1 Cadence GEM Gigabit Ethernet Driver (rp1eth.sys)
 *
 * Matches: ACPI\VEN_RP1B&DEV_0002, ACPI\RP1B0002
 * Native Windows 11 ARM64 NetAdapterCx 2.1 NIC driver for the Raspberry Pi 5 onboard RJ45
 * Gigabit Ethernet port (RP1 Cadence GEM 64-bit DMA MAC + Broadcom BCM54213PE RGMII-ID PHY).
 *
 * Features:
 *   - Factory OTP 48-bit MAC address from VideoCore VII Mailbox / ACPI MACA
 *     with Registry NetworkAddress override support
 *   - Hardware IPv4, TCPv4/v6, and UDPv4/v6 RX & TX checksum offload (GEM RXCOEN / TXCOEN)
 *   - Hardware Large Send Offload v2 / TCP Segmentation Offload (GEM PBUF_LSO IPv4 & IPv6)
 *   - Configurable Jumbo Frames (1514 / 4088 / 9014 Bytes via GEM_JML + NCFGR_JFRAME)
 *   - Configurable Speed & Duplex, IEEE 802.3x Flow Control, Interrupt Moderation,
 *     and 256/512/1024-entry RX & TX DMA rings with matching NetAdapterCx ring hints
 *   - Dynamic NAPI-style RCOMP/TCOMP interrupt masking during NetAdapterCx queue polling
 *   - Hardware PHY reset sequencing via rp1gpio.sys (GPIO 32) & rp1core.sys IRQ routing
 *   - Non-coherent-safe (_CCA=0) MmNonCached descriptors + MmCached packet rings with
 *     explicit ARM64 DC CVAC/IVAC/CIVAC cache maintenance + \\.\Rp1Eth diagnostics
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 */

#include <ntddk.h>
#include <wdf.h>
#include <wdmsec.h>
#include <initguid.h>
#include <wdmguid.h>
#include <acpiioct.h>
#include <netadaptercx.h>
#include <net/packet.h>
#include <net/checksum.h>
#include <net/gso.h>
#include <net/virtualaddress.h>
#include <intrin.h>
#include "../include/rasputwin_hw.h"

/* =========================================================================
 * Cadence GEM / MACB Register Definitions
 * ========================================================================= */
#define GEM_NCR                         0x0000UL
#define GEM_NCFGR                       0x0004UL
#define GEM_NSR                         0x0008UL
#define GEM_USRIO                       0x000CUL
#define GEM_DMACFG                      0x0010UL
#define GEM_TSR                         0x0014UL
#define GEM_RBQP                        0x0018UL
#define GEM_TBQP                        0x001CUL
#define GEM_RSR                         0x0020UL
#define GEM_ISR                         0x0024UL
#define GEM_IER                         0x0028UL
#define GEM_IDR                         0x002CUL
#define GEM_IMR                         0x0030UL
#define GEM_MAN                         0x0034UL
#define GEM_PBUFRXCUT                   0x0044UL
#define GEM_JML                         0x0048UL
#define GEM_AMP                         0x0054UL
#define GEM_INTMOD                      0x005CUL
#define GEM_HRB                         0x0080UL
#define GEM_HRT                         0x0084UL
#define GEM_SA1B                        0x0088UL
#define GEM_SA1T                        0x008CUL
#define GEM_MID                         0x00FCUL
#define GEM_DCFG1                       0x0280UL
#define GEM_DCFG6                       0x0294UL
#define GEM_TBQP_Q(hwq)                 (0x0440UL + ((hwq) * 4UL))
#define GEM_RBQP_Q(hwq)                 (0x0480UL + ((hwq) * 4UL))
#define GEM_TBQPH                       0x04C8UL
#define GEM_RBQPH                       0x04D4UL
#define GEM_IDR_Q(hwq)                  (0x0620UL + ((hwq) * 4UL))

/* GEM_NCR bits */
#define NCR_RE                          (1UL << 2)
#define NCR_TE                          (1UL << 3)
#define NCR_MPE                         (1UL << 4)
#define NCR_CLRSTAT                     (1UL << 5)
#define NCR_TSTART                      (1UL << 9)
#define NCR_THALT                       (1UL << 10)

/* GEM_NCFGR bits */
#define NCFGR_SPD_100                   (1UL << 0)
#define NCFGR_FD                        (1UL << 1)
#define NCFGR_JFRAME                    (1UL << 3)
#define NCFGR_CAF_PROMISC               (1UL << 4)
#define NCFGR_NBC_NOBCAST               (1UL << 5)
#define NCFGR_MTIHEN                    (1UL << 6)
#define NCFGR_BIG_1536                  (1UL << 8)
#define NCFGR_GBE_1000                  (1UL << 10)
#define NCFGR_PAE                       (1UL << 13)
#define NCFGR_DRFCS                     (1UL << 17)
#define NCFGR_CLK_DIV96                 (5UL << 18) /* 200 MHz / 96 = 2.08 MHz MDC */
#define NCFGR_DBW32                     (0UL << 21)
#define NCFGR_DBW64                     (1UL << 21)
#define NCFGR_DBW128                    (2UL << 21)
#define NCFGR_RXCOEN                    (1UL << 24)

/* GEM_NSR bits */
#define NSR_IDLE                        (1UL << 2)

/* GEM_USRIO bits */
#define USRIO_RGMII                     (1UL << 0)

/* GEM_DMACFG bits */
#define DMACFG_FBLDO_16                 16UL
#define DMACFG_RXBMS_FULL               (3UL << 8)
#define DMACFG_TXPBMS_FULL              (1UL << 10)
#define DMACFG_TXCOEN                   (1UL << 11)
#define DMACFG_RXBS_SHIFT               16UL        /* Multiples of 64 bytes */
#define DMACFG_ADDR64                   (1UL << 30)

/* GEM_INTMOD (800 ns ticks: bits [7:0] = RX, bits [23:16] = TX) */
#define GEM_INTMOD_RX_TICKS             200UL       /* 160 us RX moderation (<= 13 frames @ 1Gbps, < 0.3ms RTT) */
#define GEM_INTMOD_TX_TICKS             200UL       /* 160 us TX moderation (only armed under TX ring backpressure) */
#define GEM_INTMOD_ENABLED_VAL          ((GEM_INTMOD_RX_TICKS << 0) | (GEM_INTMOD_TX_TICKS << 16))

/* GEM_TSR bits */
#define TSR_UBR                         (1UL << 0)
#define TSR_TGO                         (1UL << 3)
#define TSR_TXCOMP                      (1UL << 5)

/* GEM_RSR bits */
#define RSR_BNA                         (1UL << 0)
#define RSR_REC                         (1UL << 1)
#define RSR_OVR                         (1UL << 2)

/* GEM_ISR / IER / IDR bits */
#define INT_RCOMP                       (1UL << 1)
#define INT_RXUBR                       (1UL << 2)
#define INT_TXUBR                       (1UL << 3)
#define INT_TUND                        (1UL << 4)
#define INT_RLE                         (1UL << 5)
#define INT_TXERR                       (1UL << 6)
#define INT_TCOMP                       (1UL << 7)
#define INT_ROVR                        (1UL << 10)
#define INT_HRESP                       (1UL << 11)

#define GEM_RX_POLL_INTS                (INT_RCOMP | INT_RXUBR | INT_ROVR)
#define GEM_RX_INTS                     GEM_RX_POLL_INTS
#define GEM_TX_ERR_INTS                 (INT_TUND | INT_RLE | INT_TXERR)
#define GEM_TX_INTS                     (INT_TCOMP | GEM_TX_ERR_INTS)
#define GEM_ALWAYS_INTS                 (GEM_TX_ERR_INTS | INT_HRESP)

/* GEM_DCFG1 / DCFG6 bits */
#define DCFG1_IRQCOR                    (1UL << 23)
#define DCFG1_DBWDEF_SHIFT              25UL
#define DCFG1_DBWDEF_MASK               0x7UL
#define DCFG6_DAW64                     (1UL << 23)
#define DCFG6_PBUF_LSO                  (1UL << 27)

/* Clause-22 MDIO MAN register construction */
#define GEM_MAN_C22_READ(phy, reg) \
    ((1UL << 30) | (2UL << 28) | (((ULONG)(phy) & 0x1FUL) << 23) | \
     (((ULONG)(reg) & 0x1FUL) << 18) | (2UL << 16))

#define GEM_MAN_C22_WRITE(phy, reg, val) \
    ((1UL << 30) | (1UL << 28) | (((ULONG)(phy) & 0x1FUL) << 23) | \
     (((ULONG)(reg) & 0x1FUL) << 18) | (2UL << 16) | ((ULONG)(val) & 0xFFFFUL))

/* Standard IEEE 802.3 MII & Broadcom BCM54213PE PHY Registers */
#define MII_BMCR                        0x00U
#define MII_BMSR                        0x01U
#define MII_PHYSID1                     0x02U
#define MII_PHYSID2                     0x03U
#define MII_ADVERTISE                   0x04U
#define MII_LPA                         0x05U
#define MII_CTRL1000                    0x09U
#define MII_STAT1000                    0x0AU
#define MII_BCM54XX_AUX_CTL             0x18U
#define MII_BCM54XX_SHD                 0x1CU

#define BMCR_ANRESTART                  0x0200U
#define BMCR_FULLDPLX                   0x0100U
#define BMCR_PDOWN                      0x0800U
#define BMCR_ANENABLE                   0x1000U
#define BMCR_SPEED100                   0x2000U
#define BMCR_RESET                      0x8000U
#define BMCR_SPEED1000                  0x0040U

#define BMSR_LSTATUS                    0x0004U

#define ADVERTISE_CSMA                  0x0001U
#define ADVERTISE_10HALF                0x0020U
#define ADVERTISE_10FULL                0x0040U
#define ADVERTISE_100HALF               0x0080U
#define ADVERTISE_100FULL               0x0100U
#define ADVERTISE_PAUSE_CAP             0x0400U
#define ADVERTISE_PAUSE_ASYM            0x0800U

#define ADVERTISE_1000HALF              0x0100U
#define ADVERTISE_1000FULL              0x0200U
#define LPA_1000HALF                    0x0400U
#define LPA_1000FULL                    0x0800U

/* Broadcom BCM54213PE MII Shadow Register 0x18 / 0x1C RGMII-ID 2ns skew bits */
#define BCM_AUXCTL_SHDWSEL_MISC         0x0007U
#define BCM_AUXCTL_READ_SHIFT           12U
#define BCM_AUXCTL_RGMII_EN             0x0080U
#define BCM_AUXCTL_RGMII_SKEW_EN        0x0100U
#define BCM_AUXCTL_MISC_WREN            0x8000U

#define BCM_SHD_CLK_CTL                 0x03U
#define BCM_SHD_VAL(x)                  (((USHORT)(x) & 0x1FU) << 10)
#define BCM_SHD_WRITE                   0x8000U
#define BCM_SHD_GTXCLK_EN               0x0200U

/* DMA Geometry Limits */
#define RP1_ETH_MAX_RING_SIZE           1024UL
#define RP1_ETH_DEFAULT_RING_SIZE       1024UL
#define RP1_ETH_JUMBO_RING_SIZE         256UL
#define RP1_ETH_MIN_FRAME_BYTES         60UL
#define RP1_ETH_MAX_GSO_SIZE            65535UL
#define RP1_ETH_MAX_LSO_DESCS           128UL
#define RP1_ETH_RX_BUDGET               512UL
#define RP1_ETH_PHY_ADDR                1UL
#define RP1_ETH_PHY_RESET_GPIO          32UL
#define RP1_ETH_LOCAL_IRQ_VEC           6UL

#define RP1_ETH_POOL_TAG                'Et1R'

/* 64-bit Cadence GEM Descriptor (16 bytes when DMACFG.ADDR64=1) */
#pragma pack(push, 1)
typedef struct _GEM_DMA_DESC64 {
    volatile ULONG AddrLo;
    volatile ULONG Ctrl;
    volatile ULONG AddrHi;
    volatile ULONG Reserved;
} GEM_DMA_DESC64, *PGEM_DMA_DESC64;
#pragma pack(pop)

C_ASSERT(sizeof(GEM_DMA_DESC64) == 16);

/* RX Descriptor Bits */
#define GEM_RX_ADDR_USED                (1UL << 0)
#define GEM_RX_ADDR_WRAP                (1UL << 1)
#define GEM_RX_CTRL_LEN_MASK            0x00001FFFUL
#define GEM_RX_CTRL_JLEN_MASK           0x00003FFFUL
#define GEM_RX_CTRL_SOF                 (1UL << 14)
#define GEM_RX_CTRL_EOF                 (1UL << 15)
#define GEM_RX_CTRL_CSUM_SHIFT          22UL
#define GEM_RX_CTRL_CSUM_MASK           0x3UL
#define GEM_RX_CSUM_NONE                0UL
#define GEM_RX_CSUM_IP                  1UL
#define GEM_RX_CSUM_IP_TCP              2UL
#define GEM_RX_CSUM_IP_UDP              3UL

/* TX Descriptor Bits */
#define GEM_TX_CTRL_LEN_MASK            0x00003FFFUL
#define GEM_TX_CTRL_LAST                (1UL << 15)
#define GEM_TX_CTRL_NOCRC               (1UL << 16)
#define GEM_TX_CTRL_LSO_SHIFT           17UL
#define GEM_TX_CTRL_LSO_TSO             (2UL << 17)
#define GEM_TX_CTRL_TCP_SEQ_SRC         (1UL << 19)
#define GEM_TX_CTRL_MSS_SHIFT           16UL
#define GEM_TX_CTRL_MSS_MASK            0x00003FFFUL
#define GEM_TX_CTRL_WRAP                (1UL << 30)
#define GEM_TX_CTRL_USED                (1UL << 31)

/* Separate contiguous descriptor block (supports up to 1024 TX + 1024 RX descriptors) */
typedef struct _RP1_ETH_DESC_BLOCK {
    GEM_DMA_DESC64 TxRing[RP1_ETH_MAX_RING_SIZE];
    GEM_DMA_DESC64 RxRing[RP1_ETH_MAX_RING_SIZE];
    GEM_DMA_DESC64 TieOffTx;
    GEM_DMA_DESC64 TieOffRx;
} RP1_ETH_DESC_BLOCK, *PRP1_ETH_DESC_BLOCK;

typedef struct _RP1_ETH_ADAPTER_CTX *PRP1_ETH_ADAPTER_CTX;

typedef struct _RP1_ETH_CTL_CTX {
    PRP1_ETH_ADAPTER_CTX AdapterCtx;
} RP1_ETH_CTL_CTX, *PRP1_ETH_CTL_CTX;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(RP1_ETH_CTL_CTX, Rp1EthGetCtlCtx);

typedef struct _RP1_ETH_QUEUE_CTX {
    PRP1_ETH_ADAPTER_CTX        AdapterCtx;
    const NET_RING_COLLECTION  *Rings;
    NET_EXTENSION               VaExtension;
    NET_EXTENSION               CsumExtension;
    NET_EXTENSION               GsoExtension;
} RP1_ETH_QUEUE_CTX, *PRP1_ETH_QUEUE_CTX;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(RP1_ETH_QUEUE_CTX, Rp1EthGetQueueCtx);

typedef struct _RP1_ETH_ADAPTER_CTX {
    WDFDEVICE                   Device;
    NETADAPTER                  Adapter;
    WDFDEVICE                   ControlDevice;
    WDFQUEUE                    ControlQueue;
    WDFINTERRUPT                Interrupt;
    WDFTIMER                    LinkTimer;

    PHYSICAL_ADDRESS            GemPhys;
    PVOID                       GemVirt;
    SIZE_T                      GemLen;

    PRP1_ETH_DESC_BLOCK         DescVirt;
    PHYSICAL_ADDRESS            DescPhys;
    PUCHAR                      TxBufsVirt;
    PHYSICAL_ADDRESS            TxBufsPhys;
    SIZE_T                      TxBufsAllocLen;
    PUCHAR                      RxBufsVirt;
    PHYSICAL_ADDRESS            RxBufsPhys;
    SIZE_T                      RxBufsAllocLen;

    ULONG                       TxRingSize;
    ULONG                       RxRingSize;
    ULONG                       RequestedTxRing;
    ULONG                       RequestedRxRing;
    ULONG                       PktBufSize;
    ULONG                       MtuSize;
    ULONG                       MaxFrameBytes;
    ULONG                       DcacheLineBytes;
    ULONG                       ShadowNcr;
    BOOLEAN                     Use64BitDma;
    BOOLEAN                     SupportsHwLso;
    BOOLEAN                     IsrClearOnWrite;
    BOOLEAN                     AdapterCapsSet;

    /* Advanced NDIS configuration */
    ULONG                       SpeedDuplex;
    ULONG                       FlowControl;
    ULONG                       JumboPacket;
    ULONG                       InterruptModeration;

    /* NetAdapterCx Checksum & LSOv2/GSO Offload state */
    BOOLEAN                     TxCsumIPv4;
    BOOLEAN                     TxCsumTcp;
    BOOLEAN                     TxCsumUdp;
    BOOLEAN                     TxHwCsumActive;
    BOOLEAN                     TxLsoIPv4;
    BOOLEAN                     TxLsoIPv6;
    BOOLEAN                     TxLsoActive;
    BOOLEAN                     RxCsumIPv4;
    BOOLEAN                     RxCsumTcp;
    BOOLEAN                     RxCsumUdp;
    BOOLEAN                     RxHwCsumActive;

    KSPIN_LOCK                  TxLock;
    KSPIN_LOCK                  RxLock;
    WDFWAITLOCK                 MdioLock;
    WDFWAITLOCK                 StateLock;

    ULONG                       TxHead;
    ULONG                       TxTail;
    ULONG                       TxMinFreeNeeded;
    ULONG                       RxTail;
    UCHAR                       TxFrameDescs[RP1_ETH_MAX_RING_SIZE];
    BOOLEAN                     TxNotifyEnabled;
    BOOLEAN                     RxNotifyEnabled;
    volatile LONG               PendingIsrFlags;
    volatile LONG               PendingHwReset;
    volatile LONG               LatchedIsrBits;
    volatile LONG               RxErrFlag;
    volatile LONG               HwResetCount;
    volatile LONG               LastIsrFlags;
    volatile LONG               RxRingFullHits;

    NETPACKETQUEUE              TxQueue;
    NETPACKETQUEUE              RxQueue;

    UCHAR                       PermanentMac[6];
    UCHAR                       CurrentMac[6];
    NET_PACKET_FILTER_FLAGS     PacketFilter;
    ULONG                       McHash[2];

    ULONG                       ModuleId;
    ULONG                       DesignCfg1;
    ULONG                       DesignCfg6;
    ULONG                       PhyId;
    ULONG                       LastBmsr;
    ULONG                       LinkDownPolls;
    BOOLEAN                     LinkUp;
    ULONG                       SpeedMbps;
    BOOLEAN                     FullDuplex;

    volatile LONG64             TxPackets;
    volatile LONG64             RxPackets;
    volatile LONG64             TxBytes;
    volatile LONG64             RxBytes;
    volatile LONG64             IrqCount;

    WDFIOTARGET                 CoreTarget;
    RP1_CORE_INTERFACE          CoreIf;
    BOOLEAN                     HasCoreIf;
    PVOID                       CoreNotifyEntry;

    WDFIOTARGET                 ClkTarget;
    RP1_CLK_INTERFACE           ClkIf;
    BOOLEAN                     HasClkIf;
    PVOID                       ClkNotifyEntry;

    WDFIOTARGET                 GpioTarget;
    RP1_GPIO_INTERFACE          GpioIf;
    BOOLEAN                     HasGpioIf;
    PVOID                       GpioNotifyEntry;

    BOOLEAN                     InD0;
    volatile LONG               HwActive;
    ULONG                       LastObservedTxTail;
    ULONGLONG                   TxPendingSinceMs;
} RP1_ETH_ADAPTER_CTX;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(RP1_ETH_ADAPTER_CTX, Rp1EthGetDeviceCtx);
WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(PRP1_ETH_ADAPTER_CTX, Rp1EthGetAdapterPtr);

DRIVER_INITIALIZE DriverEntry;
EVT_WDF_DRIVER_DEVICE_ADD Rp1EthEvtDeviceAdd;
EVT_WDF_DEVICE_PREPARE_HARDWARE Rp1EthEvtPrepareHardware;
EVT_WDF_DEVICE_RELEASE_HARDWARE Rp1EthEvtReleaseHardware;
EVT_WDF_DEVICE_D0_ENTRY Rp1EthEvtD0Entry;
EVT_WDF_DEVICE_D0_EXIT Rp1EthEvtD0Exit;
EVT_WDF_INTERRUPT_ISR Rp1EthEvtInterruptIsr;
EVT_WDF_INTERRUPT_DPC Rp1EthEvtInterruptDpc;
EVT_WDF_TIMER Rp1EthEvtLinkTimer;
EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL Rp1EthCtlEvtIoDeviceControl;

EVT_NET_ADAPTER_CREATE_TXQUEUE Rp1EthEvtCreateTxQueue;
EVT_NET_ADAPTER_CREATE_RXQUEUE Rp1EthEvtCreateRxQueue;
EVT_NET_ADAPTER_SET_RECEIVE_FILTER Rp1EthEvtSetReceiveFilter;
EVT_NET_ADAPTER_OFFLOAD_SET_TX_CHECKSUM Rp1EthEvtOffloadSetTxChecksum;
EVT_NET_ADAPTER_OFFLOAD_SET_RX_CHECKSUM Rp1EthEvtOffloadSetRxChecksum;
EVT_NET_ADAPTER_OFFLOAD_SET_GSO Rp1EthEvtOffloadSetGso;

EVT_PACKET_QUEUE_START Rp1EthEvtTxQueueStart;
EVT_PACKET_QUEUE_STOP Rp1EthEvtTxQueueStop;
EVT_PACKET_QUEUE_ADVANCE Rp1EthEvtTxQueueAdvance;
EVT_PACKET_QUEUE_SET_NOTIFICATION_ENABLED Rp1EthEvtTxQueueSetNotificationEnabled;
EVT_PACKET_QUEUE_CANCEL Rp1EthEvtTxQueueCancel;

EVT_PACKET_QUEUE_START Rp1EthEvtRxQueueStart;
EVT_PACKET_QUEUE_STOP Rp1EthEvtRxQueueStop;
EVT_PACKET_QUEUE_ADVANCE Rp1EthEvtRxQueueAdvance;
EVT_PACKET_QUEUE_SET_NOTIFICATION_ENABLED Rp1EthEvtRxQueueSetNotificationEnabled;
EVT_PACKET_QUEUE_CANCEL Rp1EthEvtRxQueueCancel;

static __forceinline ULONG
GemRead32(_In_ PRP1_ETH_ADAPTER_CTX Ctx, _In_ ULONG Offset)
{
    return READ_REGISTER_ULONG((volatile ULONG *)((PUCHAR)Ctx->GemVirt + Offset));
}

static __forceinline VOID
GemWrite32(_In_ PRP1_ETH_ADAPTER_CTX Ctx, _In_ ULONG Offset, _In_ ULONG Value)
{
    WRITE_REGISTER_ULONG((volatile ULONG *)((PUCHAR)Ctx->GemVirt + Offset), Value);
}

/* =========================================================================
 * ARM64 Non-Coherent (_CCA=0) Cache Maintenance & Descriptor Helpers
 * ========================================================================= */

static __forceinline ULONG
Rp1EthQueryDcacheLineBytes(VOID)
{
#if defined(_M_ARM64) || defined(_ARM64_)
    ULONG64 ctr = (ULONG64)_ReadStatusReg(ARM64_SYSREG(3, 3, 0, 0, 1));
    ULONG dmin = (ULONG)((ctr >> 16) & 0xFUL);
    return (dmin <= 8UL) ? (4UL << dmin) : 64UL;
#else
    return 64UL;
#endif
}

static __forceinline VOID
Rp1EthCleanCacheLinesNoBarrier(
    _In_opt_ const VOID *Va,
    _In_ SIZE_T Bytes,
    _In_ ULONG LineBytes
)
{
    if (Va == NULL || Bytes == 0) {
        return;
    }
#if defined(_M_ARM64) || defined(_ARM64_)
    ULONG line = (LineBytes >= 16UL) ? LineBytes : 64UL;
    ULONG_PTR start = ((ULONG_PTR)Va) & ~((ULONG_PTR)line - 1ULL);
    ULONG_PTR end   = ((ULONG_PTR)Va) + Bytes;
    for (ULONG_PTR addr = start; addr < end; addr += line) {
        (VOID)__sys(ARM64_SYSINSTR(1, 3, 7, 10, 1), (__int64)addr); /* DC CVAC */
    }
#else
    UNREFERENCED_PARAMETER(LineBytes);
#endif
}

static __forceinline VOID
Rp1EthCleanCacheLines(
    _In_opt_ const VOID *Va,
    _In_ SIZE_T Bytes,
    _In_ ULONG LineBytes
)
{
    if (Va == NULL || Bytes == 0) {
        return;
    }
#if defined(_M_ARM64) || defined(_ARM64_)
    __dmb(_ARM64_BARRIER_OSH);
    Rp1EthCleanCacheLinesNoBarrier(Va, Bytes, LineBytes);
    __dsb(_ARM64_BARRIER_OSH);
#else
    UNREFERENCED_PARAMETER(LineBytes);
    MemoryBarrier();
#endif
}

static __forceinline VOID
Rp1EthInvalidateCacheLines(
    _In_opt_ const VOID *Va,
    _In_ SIZE_T Bytes,
    _In_ ULONG LineBytes
)
{
    if (Va == NULL || Bytes == 0) {
        return;
    }
#if defined(_M_ARM64) || defined(_ARM64_)
    ULONG line = (LineBytes >= 16UL) ? LineBytes : 64UL;
    ULONG_PTR start = ((ULONG_PTR)Va) & ~((ULONG_PTR)line - 1ULL);
    ULONG_PTR end   = ((ULONG_PTR)Va) + Bytes;
    __dmb(_ARM64_BARRIER_OSH);
    for (ULONG_PTR addr = start; addr < end; addr += line) {
        (VOID)__sys(ARM64_SYSINSTR(1, 0, 7, 6, 1), (__int64)addr); /* DC IVAC */
    }
    __dsb(_ARM64_BARRIER_OSH);
#else
    UNREFERENCED_PARAMETER(LineBytes);
    MemoryBarrier();
#endif
}

static __forceinline VOID
Rp1EthCleanInvalidateCacheLines(
    _In_opt_ const VOID *Va,
    _In_ SIZE_T Bytes,
    _In_ ULONG LineBytes
)
{
    if (Va == NULL || Bytes == 0) {
        return;
    }
#if defined(_M_ARM64) || defined(_ARM64_)
    ULONG line = (LineBytes >= 16UL) ? LineBytes : 64UL;
    ULONG_PTR start = ((ULONG_PTR)Va) & ~((ULONG_PTR)line - 1ULL);
    ULONG_PTR end   = ((ULONG_PTR)Va) + Bytes;
    __dmb(_ARM64_BARRIER_OSH);
    for (ULONG_PTR addr = start; addr < end; addr += line) {
        (VOID)__sys(ARM64_SYSINSTR(1, 3, 7, 14, 1), (__int64)addr); /* DC CIVAC */
    }
    __dsb(_ARM64_BARRIER_OSH);
#else
    UNREFERENCED_PARAMETER(LineBytes);
    MemoryBarrier();
#endif
}

static __forceinline ULONG
DescRead32(_In_ const volatile ULONG *Ptr)
{
    return (ULONG)__iso_volatile_load32((const volatile int *)Ptr);
}

static __forceinline VOID
DescWrite32(_Out_ volatile ULONG *Ptr, _In_ ULONG Val)
{
    __iso_volatile_store32((volatile int *)Ptr, (int)Val);
}

static VOID
Rp1EthZeroNonCached(_Out_writes_bytes_all_(Size) PVOID Dest, _In_ SIZE_T Size)
{
    volatile LONGLONG *p64 = (volatile LONGLONG *)Dest;
    SIZE_T n64 = Size / sizeof(LONGLONG);
    for (SIZE_T i = 0; i < n64; i++) {
        __iso_volatile_store64(&p64[i], 0LL);
    }
    volatile CHAR *p8 = (volatile CHAR *)((PUCHAR)Dest + (n64 * sizeof(LONGLONG)));
    for (SIZE_T j = n64 * sizeof(LONGLONG); j < Size; j++) {
        __iso_volatile_store8(p8++, 0);
    }
    __dsb(_ARM64_BARRIER_SY);
}

static __forceinline USHORT
Rp1EthReadBe16(_In_reads_bytes_(2) const UCHAR *P)
{
    return (USHORT)(((USHORT)P[0] << 8) | (USHORT)P[1]);
}

static ULONG
Rp1EthSumBytesBe16(_In_reads_bytes_(Len) const UCHAR *Buf, _In_ ULONG Len)
{
    ULONG sum = 0UL;
    ULONG i = 0UL;
    while (i + 1UL < Len) {
        sum += ((ULONG)Buf[i] << 8) | (ULONG)Buf[i + 1UL];
        i += 2UL;
    }
    if (i < Len) {
        sum += ((ULONG)Buf[i] << 8);
    }
    return sum;
}

static __forceinline USHORT
Rp1EthFoldCsum(_In_ ULONG Sum)
{
    while ((Sum >> 16) != 0UL) {
        Sum = (Sum & 0xFFFFUL) + (Sum >> 16);
    }
    return (USHORT)(~Sum & 0xFFFFUL);
}

/*
 * Walks IPv6 base + standard extension headers (Hop-by-Hop 0, Routing 43,
 * Destination Options 60, Auth 51) up to 8 headers within IpTotalBytes.
 * Returns FALSE if truncated or if an IPv6 Fragment Header (44) is fragmented.
 */
_Success_(return != FALSE)
static BOOLEAN
Rp1EthLocateIpv6UpperLayer(
    _In_reads_bytes_(IpTotalBytes) const UCHAR *IpHdr,
    _In_ ULONG IpTotalBytes,
    _Out_ PULONG OutL3HeaderBytes,
    _Out_ PUCHAR OutUpperProto
)
{
    if (IpTotalBytes < 40UL) {
        return FALSE;
    }

    UCHAR nextHdr = IpHdr[6];
    ULONG off     = 40UL;

    for (ULONG depth = 0; depth < 8UL; depth++) {
        if (nextHdr == 6U || nextHdr == 17U) {
            *OutL3HeaderBytes = off;
            *OutUpperProto    = nextHdr;
            return TRUE;
        }
        if (nextHdr == 0U || nextHdr == 43U || nextHdr == 60U) {
            if (off + 8UL > IpTotalBytes) {
                return FALSE;
            }
            ULONG extLen = ((ULONG)IpHdr[off + 1UL] + 1UL) * 8UL;
            if (off + extLen > IpTotalBytes) {
                return FALSE;
            }
            nextHdr = IpHdr[off];
            off    += extLen;
        } else if (nextHdr == 51U) {
            if (off + 8UL > IpTotalBytes) {
                return FALSE;
            }
            ULONG ahLen = ((ULONG)IpHdr[off + 1UL] + 2UL) * 4UL;
            if (off + ahLen > IpTotalBytes) {
                return FALSE;
            }
            nextHdr = IpHdr[off];
            off    += ahLen;
        } else if (nextHdr == 44U) {
            if (off + 8UL > IpTotalBytes) {
                return FALSE;
            }
            /* Fragment Offset (bits 15..3) or M-bit (bit 0) != 0 -> fragmented, skip L4 csum */
            USHORT fragOffFlags = Rp1EthReadBe16(IpHdr + off + 2UL);
            if ((fragOffFlags & 0xFFF9U) != 0U) {
                return FALSE;
            }
            nextHdr = IpHdr[off];
            off    += 8UL;
        } else {
            return FALSE;
        }
    }
    return FALSE;
}

static VOID
Rp1EthComputeTxChecksums(
    _In_ PRP1_ETH_ADAPTER_CTX Ctx,
    _Inout_updates_bytes_(FrameLen) PUCHAR Frame,
    _In_ ULONG FrameLen,
    _In_ const NET_PACKET *Pkt,
    _In_ BOOLEAN WantL3,
    _In_ BOOLEAN WantL4
)
{
    if (FrameLen < 14UL || (!WantL3 && !WantL4)) {
        return;
    }

    ULONG l2Len = Pkt->Layout.Layer2HeaderLength;
    if (l2Len < 14UL || l2Len > FrameLen) {
        USHORT et = Rp1EthReadBe16(Frame + 12);
        l2Len = ((et == 0x8100U || et == 0x88A8U) && FrameLen >= 18UL) ? 18UL : 14UL;
    }
    if (l2Len >= FrameLen) {
        return;
    }

    USHORT ethType = Rp1EthReadBe16(Frame + l2Len - 2UL);
    PUCHAR ipHdr = Frame + l2Len;
    ULONG remAfterL2 = FrameLen - l2Len;

    if (ethType == 0x0800U && remAfterL2 >= 20UL && ((ipHdr[0] >> 4) == 4U)) {
        ULONG ihl = (ULONG)(ipHdr[0] & 0x0FU) * 4UL;
        if (ihl < 20UL || ihl > remAfterL2) {
            return;
        }

        if (WantL3 && Ctx->TxCsumIPv4) {
            ipHdr[10] = 0U;
            ipHdr[11] = 0U;
            USHORT ipSum = Rp1EthFoldCsum(Rp1EthSumBytesBe16(ipHdr, ihl));
            ipHdr[10] = (UCHAR)(ipSum >> 8);
            ipHdr[11] = (UCHAR)(ipSum & 0xFFU);
        }

        if (WantL4) {
            ULONG ipTotLen = Rp1EthReadBe16(ipHdr + 2);
            if (ipTotLen < ihl || ipTotLen > remAfterL2) {
                return;
            }
            /* Skip L4 checksum on fragmented IPv4 datagrams (MF or FragOffset != 0) */
            if ((Rp1EthReadBe16(ipHdr + 6) & 0x3FFFU) != 0U) {
                return;
            }

            UCHAR proto = ipHdr[9];
            ULONG l4Len = ipTotLen - ihl;
            PUCHAR l4Hdr = ipHdr + ihl;
            ULONG csumOff = 0UL;
            ULONG csumBytes = l4Len;

            if (proto == 6U && Ctx->TxCsumTcp && l4Len >= 20UL) {
                csumOff = 16UL;
            } else if (proto == 17U && Ctx->TxCsumUdp && l4Len >= 8UL) {
                ULONG udpLen = Rp1EthReadBe16(l4Hdr + 4);
                if (udpLen < 8UL || udpLen > l4Len) {
                    return;
                }
                csumOff = 6UL;
                csumBytes = udpLen;
            } else {
                return;
            }

            l4Hdr[csumOff]     = 0U;
            l4Hdr[csumOff + 1] = 0U;

            ULONG sum = Rp1EthSumBytesBe16(ipHdr + 12, 8UL) +
                        (ULONG)proto +
                        csumBytes +
                        Rp1EthSumBytesBe16(l4Hdr, csumBytes);
            USHORT l4Sum = Rp1EthFoldCsum(sum);
            if (proto == 17U && l4Sum == 0U) {
                l4Sum = 0xFFFFU;
            }
            l4Hdr[csumOff]     = (UCHAR)(l4Sum >> 8);
            l4Hdr[csumOff + 1] = (UCHAR)(l4Sum & 0xFFU);
        }
    } else if (ethType == 0x86DDU && WantL4 && remAfterL2 >= 40UL && ((ipHdr[0] >> 4) == 6U)) {
        ULONG ipv6PayLen = Rp1EthReadBe16(ipHdr + 4);
        ULONG ipEnd = 40UL + ipv6PayLen;
        if (ipEnd > remAfterL2) {
            return;
        }

        ULONG l3Len = 0UL;
        UCHAR proto = 0U;
        if (!Rp1EthLocateIpv6UpperLayer(ipHdr, ipEnd, &l3Len, &proto)) {
            return;
        }

        ULONG l4Len = ipEnd - l3Len;
        PUCHAR l4Hdr = ipHdr + l3Len;

        ULONG csumOff = 0UL;
        ULONG csumBytes = l4Len;
        if (proto == 6U && Ctx->TxCsumTcp && l4Len >= 20UL) {
            csumOff = 16UL;
        } else if (proto == 17U && Ctx->TxCsumUdp && l4Len >= 8UL) {
            ULONG udpLen = Rp1EthReadBe16(l4Hdr + 4);
            if (udpLen < 8UL || udpLen > l4Len) {
                return;
            }
            csumOff = 6UL;
            csumBytes = udpLen;
        } else {
            return;
        }

        l4Hdr[csumOff]     = 0U;
        l4Hdr[csumOff + 1] = 0U;

        ULONG sum = Rp1EthSumBytesBe16(ipHdr + 8, 32UL) +
                    (csumBytes >> 16) +
                    (csumBytes & 0xFFFFUL) +
                    (ULONG)proto +
                    Rp1EthSumBytesBe16(l4Hdr, csumBytes);
        USHORT l4Sum = Rp1EthFoldCsum(sum);
        if (proto == 17U && l4Sum == 0U) {
            l4Sum = 0xFFFFU;
        }
        l4Hdr[csumOff]     = (UCHAR)(l4Sum >> 8);
        l4Hdr[csumOff + 1] = (UCHAR)(l4Sum & 0xFFU);
    }
}

/*
 * Checks if Cadence GEM hardware TXCOEN can cleanly compute all requested
 * checksums for Frame in silicon, and zeroes the target L3/L4 checksum fields
 * per Cadence GEM silicon requirements. Returns TRUE to use HW TXCOEN
 * (TX_NOCRC = 0), or FALSE to fall back to software + TX_NOCRC = 1.
 */
static BOOLEAN
Rp1EthPrepareHwTxCsum(
    _In_ PRP1_ETH_ADAPTER_CTX Ctx,
    _Inout_updates_bytes_(FrameLen) PUCHAR Frame,
    _In_ ULONG FrameLen,
    _In_ const NET_PACKET *Pkt,
    _In_ BOOLEAN WantL3,
    _In_ BOOLEAN WantL4
)
{
    if (FrameLen < 14UL || (!WantL3 && !WantL4)) {
        return FALSE;
    }

    ULONG l2Len = 14UL;
    USHORT ethType = Rp1EthReadBe16(Frame + 12);
    if (ethType == 0x8100U && FrameLen >= 18UL) {
        /* Cadence GEM TXCOEN supports single 802.1Q VLAN with CFI=0 */
        USHORT tci = Rp1EthReadBe16(Frame + 14);
        if ((tci & 0x1000U) != 0U) {
            return FALSE;
        }
        ethType = Rp1EthReadBe16(Frame + 16);
        l2Len = 18UL;
    } else if (ethType == 0x88A8U) {
        return FALSE;
    }

    if (Pkt->Layout.Layer2HeaderLength >= 14U && Pkt->Layout.Layer2HeaderLength != l2Len) {
        return FALSE;
    }

    PUCHAR ipHdr = Frame + l2Len;
    ULONG rem = FrameLen - l2Len;

    if (ethType == 0x0800U && rem >= 20UL && ((ipHdr[0] >> 4) == 4U)) {
        ULONG ihl = (ULONG)(ipHdr[0] & 0x0FU) * 4UL;
        ULONG ipTotLen = Rp1EthReadBe16(ipHdr + 2);
        if (ihl < 20UL || ipTotLen < ihl || ipTotLen > rem) {
            return FALSE;
        }
        /* Reject fragmented IPv4 packets */
        if ((Rp1EthReadBe16(ipHdr + 6) & 0x3FFFU) != 0U) {
            return FALSE;
        }

        UCHAR proto = ipHdr[9];
        ULONG l4Len = ipTotLen - ihl;
        PUCHAR l4Hdr = ipHdr + ihl;

        if (WantL4) {
            if (proto == 6U && Ctx->TxCsumTcp && l4Len >= 20UL) {
                if (WantL3 && Ctx->TxCsumIPv4) {
                    ipHdr[10] = 0U;
                    ipHdr[11] = 0U;
                }
                l4Hdr[16] = 0U;
                l4Hdr[17] = 0U;
                return TRUE;
            }
            if (proto == 17U && Ctx->TxCsumUdp && l4Len >= 8UL) {
                ULONG udpLen = Rp1EthReadBe16(l4Hdr + 4);
                if (udpLen < 8UL || udpLen > l4Len) {
                    return FALSE;
                }
                if (WantL3 && Ctx->TxCsumIPv4) {
                    ipHdr[10] = 0U;
                    ipHdr[11] = 0U;
                }
                l4Hdr[6] = 0U;
                l4Hdr[7] = 0U;
                return TRUE;
            }
            return FALSE;
        }

        /* WantL3 only: allow HW only for non-TCP/UDP (e.g., ICMP) so HW won't touch L4 */
        if (WantL3 && Ctx->TxCsumIPv4 && proto != 6U && proto != 17U) {
            ipHdr[10] = 0U;
            ipHdr[11] = 0U;
            return TRUE;
        }
        return FALSE;
    }

    if (ethType == 0x86DDU && WantL4 && rem >= 40UL && ((ipHdr[0] >> 4) == 6U)) {
        ULONG ipv6PayLen = Rp1EthReadBe16(ipHdr + 4);
        if (40UL + ipv6PayLen > rem) {
            return FALSE;
        }
        /* Cadence GEM TXCOEN handles base 40-byte IPv6 headers directly (no ext headers) */
        UCHAR nextHdr = ipHdr[6];
        PUCHAR l4Hdr = ipHdr + 40UL;
        if (nextHdr == 6U && Ctx->TxCsumTcp && ipv6PayLen >= 20UL) {
            l4Hdr[16] = 0U;
            l4Hdr[17] = 0U;
            return TRUE;
        }
        if (nextHdr == 17U && Ctx->TxCsumUdp && ipv6PayLen >= 8UL) {
            ULONG udpLen = Rp1EthReadBe16(l4Hdr + 4);
            if (udpLen < 8UL || udpLen > ipv6PayLen) {
                return FALSE;
            }
            l4Hdr[6] = 0U;
            l4Hdr[7] = 0U;
            return TRUE;
        }
    }

    return FALSE;
}

/* =========================================================================
 * MDIO Clause-22 & BCM54213PE RGMII-ID PHY Helpers
 * ========================================================================= */

static BOOLEAN
GemMdioWaitIdle(_In_ PRP1_ETH_ADAPTER_CTX Ctx)
{
    for (ULONG i = 0; i < 5000UL; i++) {
        if ((GemRead32(Ctx, GEM_NSR) & NSR_IDLE) != 0) {
            return TRUE;
        }
        KeStallExecutionProcessor(2);
    }
    return FALSE;
}

static USHORT
GemMdioRead(_In_ PRP1_ETH_ADAPTER_CTX Ctx, _In_ ULONG PhyAddr, _In_ USHORT RegAddr)
{
    USHORT val = 0xFFFFU;

    WdfWaitLockAcquire(Ctx->MdioLock, NULL);
    if (GemMdioWaitIdle(Ctx)) {
        GemWrite32(Ctx, GEM_MAN, GEM_MAN_C22_READ(PhyAddr, RegAddr));
        if (GemMdioWaitIdle(Ctx)) {
            val = (USHORT)(GemRead32(Ctx, GEM_MAN) & 0xFFFFUL);
        }
    }
    WdfWaitLockRelease(Ctx->MdioLock);
    return val;
}

static VOID
GemMdioWrite(_In_ PRP1_ETH_ADAPTER_CTX Ctx, _In_ ULONG PhyAddr, _In_ USHORT RegAddr, _In_ USHORT Value)
{
    WdfWaitLockAcquire(Ctx->MdioLock, NULL);
    if (GemMdioWaitIdle(Ctx)) {
        GemWrite32(Ctx, GEM_MAN, GEM_MAN_C22_WRITE(PhyAddr, RegAddr, Value));
        (VOID)GemMdioWaitIdle(Ctx);
    }
    WdfWaitLockRelease(Ctx->MdioLock);
}

static USHORT
BcmPhyAuxCtlRead(_In_ PRP1_ETH_ADAPTER_CTX Ctx, _In_ USHORT ShadowReg)
{
    GemMdioWrite(Ctx, RP1_ETH_PHY_ADDR, MII_BCM54XX_AUX_CTL,
                 (USHORT)(BCM_AUXCTL_SHDWSEL_MISC | ((ShadowReg & 0x7U) << BCM_AUXCTL_READ_SHIFT)));
    return GemMdioRead(Ctx, RP1_ETH_PHY_ADDR, MII_BCM54XX_AUX_CTL);
}

static VOID
BcmPhyAuxCtlWrite(_In_ PRP1_ETH_ADAPTER_CTX Ctx, _In_ USHORT ShadowReg, _In_ USHORT Value)
{
    GemMdioWrite(Ctx, RP1_ETH_PHY_ADDR, MII_BCM54XX_AUX_CTL, (USHORT)((ShadowReg & 0x7U) | Value));
}

static USHORT
BcmPhyShadowRead(_In_ PRP1_ETH_ADAPTER_CTX Ctx, _In_ USHORT Shadow)
{
    GemMdioWrite(Ctx, RP1_ETH_PHY_ADDR, MII_BCM54XX_SHD, BCM_SHD_VAL(Shadow));
    return (USHORT)(GemMdioRead(Ctx, RP1_ETH_PHY_ADDR, MII_BCM54XX_SHD) & 0x03FFU);
}

static VOID
BcmPhyShadowWrite(_In_ PRP1_ETH_ADAPTER_CTX Ctx, _In_ USHORT Shadow, _In_ USHORT Value)
{
    GemMdioWrite(Ctx, RP1_ETH_PHY_ADDR, MII_BCM54XX_SHD,
                 (USHORT)(BCM_SHD_WRITE | BCM_SHD_VAL(Shadow) | (Value & 0x03FFU)));
}

/*
 * Hardware PHY reset with deterministic MDIO readiness verification:
 *   1. Hold BCM54213PE PHY_RST_N (RP1 GPIO 32) low for datasheet minimum t_RESET (2 ms).
 *   2. Deassert high, wait datasheet t_MDIO turnaround guard (2 ms), and poll MDIO
 *      until MII_PHYSID1 responds (!= 0xFFFF && != 0x0000) and BMCR_RESET clears.
 */
static BOOLEAN
Rp1EthResetAndVerifyPhy(_In_ PRP1_ETH_ADAPTER_CTX Ctx)
{
    RP1_GPIO_PIN_CONFIG cfg;
    LARGE_INTEGER delay;

    if (!Ctx->HasGpioIf || Ctx->GpioIf.ConfigurePin == NULL || Ctx->GpioIf.SetLevel == NULL) {
        return FALSE;
    }

    /* Ensure GEM MDIO management port & 2.08 MHz MDC clock are active before polling */
    GemWrite32(Ctx, GEM_NCFGR, NCFGR_CLK_DIV96);
    GemWrite32(Ctx, GEM_NCR, NCR_MPE);

    RtlZeroMemory(&cfg, sizeof(cfg));
    cfg.Pin      = RP1_ETH_PHY_RESET_GPIO;
    cfg.Flags    = RP1_GPIO_SET_FLAG_PULL | RP1_GPIO_SET_FLAG_DRIVE |
                   RP1_GPIO_SET_FLAG_LEVEL | RP1_GPIO_SET_FLAG_DIR | RP1_GPIO_SET_FLAG_FSEL;
    cfg.Pull     = RP1_GPIO_PULL_NONE;
    cfg.DriveMa  = 8UL;
    cfg.Level    = 0UL;
    cfg.IsOutput = 1UL;
    cfg.FuncSel  = RP1_GPIO_FSEL_GPIO;
    (VOID)Ctx->GpioIf.ConfigurePin(Ctx->GpioIf.InterfaceHeader.Context, &cfg);

    /* BCM54213PE datasheet minimum active-low reset pulse width (2 ms) */
    delay.QuadPart = -20000LL;
    KeDelayExecutionThread(KernelMode, FALSE, &delay);

    (VOID)Ctx->GpioIf.SetLevel(Ctx->GpioIf.InterfaceHeader.Context, RP1_ETH_PHY_RESET_GPIO, TRUE);

    /* BCM54213PE datasheet minimum post-reset MDIO turnaround guard (2 ms) */
    delay.QuadPart = -20000LL;
    KeDelayExecutionThread(KernelMode, FALSE, &delay);

    /* Confirm PHY management interface is alive and internal reset completed */
    for (ULONG poll = 0; poll < 50UL; poll++) {
        USHORT id1  = GemMdioRead(Ctx, RP1_ETH_PHY_ADDR, MII_PHYSID1);
        USHORT bmcr = GemMdioRead(Ctx, RP1_ETH_PHY_ADDR, MII_BMCR);
        if (id1 != 0xFFFFU && id1 != 0x0000U && (bmcr & BMCR_RESET) == 0U) {
            return TRUE;
        }
        delay.QuadPart = -10000LL; /* 1 ms poll interval */
        KeDelayExecutionThread(KernelMode, FALSE, &delay);
    }

    return FALSE;
}

static VOID
Rp1EthInitPhy(_In_ PRP1_ETH_ADAPTER_CTX Ctx)
{
    USHORT id1, id2, bmcr, misc, clkCtl;
    USHORT pauseBits = 0U;
    USHORT adv = ADVERTISE_CSMA;
    USHORT adv1000 = 0U;
    LARGE_INTEGER delay;

    id1 = GemMdioRead(Ctx, RP1_ETH_PHY_ADDR, MII_PHYSID1);
    id2 = GemMdioRead(Ctx, RP1_ETH_PHY_ADDR, MII_PHYSID2);
    Ctx->PhyId = ((ULONG)id1 << 16) | (ULONG)id2;

    bmcr = GemMdioRead(Ctx, RP1_ETH_PHY_ADDR, MII_BMCR);
    if ((bmcr & BMCR_PDOWN) != 0) {
        bmcr &= ~BMCR_PDOWN;
        GemMdioWrite(Ctx, RP1_ETH_PHY_ADDR, MII_BMCR, bmcr);
        for (ULONG p = 0; p < 20UL; p++) {
            if ((GemMdioRead(Ctx, RP1_ETH_PHY_ADDR, MII_BMCR) & BMCR_PDOWN) == 0U) {
                break;
            }
            delay.QuadPart = -5000LL; /* 0.5 ms poll */
            KeDelayExecutionThread(KernelMode, FALSE, &delay);
        }
    }

    /* Configure BCM54213PE RGMII-ID internal 2ns RX & TX clock skews */
    misc = BcmPhyAuxCtlRead(Ctx, BCM_AUXCTL_SHDWSEL_MISC);
    misc |= BCM_AUXCTL_MISC_WREN | BCM_AUXCTL_RGMII_EN | BCM_AUXCTL_RGMII_SKEW_EN;
    BcmPhyAuxCtlWrite(Ctx, BCM_AUXCTL_SHDWSEL_MISC, misc);

    clkCtl = BcmPhyShadowRead(Ctx, BCM_SHD_CLK_CTL);
    clkCtl |= BCM_SHD_GTXCLK_EN;
    BcmPhyShadowWrite(Ctx, BCM_SHD_CLK_CTL, clkCtl);

    switch (Ctx->FlowControl) {
    case 0UL: /* Disabled */
        pauseBits = 0U;
        break;
    case 1UL: /* Tx Enabled */
        pauseBits = ADVERTISE_PAUSE_ASYM;
        break;
    case 2UL: /* Rx Enabled */
    case 3UL: /* Rx & Tx Enabled */
    default:
        pauseBits = ADVERTISE_PAUSE_CAP | ADVERTISE_PAUSE_ASYM;
        break;
    }

    switch (Ctx->SpeedDuplex) {
    case 1UL: /* 10 Half */
        adv |= ADVERTISE_10HALF | pauseBits;
        break;
    case 2UL: /* 10 Full */
        adv |= ADVERTISE_10FULL | pauseBits;
        break;
    case 3UL: /* 100 Half */
        adv |= ADVERTISE_100HALF | pauseBits;
        break;
    case 4UL: /* 100 Full */
        adv |= ADVERTISE_100FULL | pauseBits;
        break;
    case 6UL: /* 1.0 Gbps Full (802.3ab requires AN) */
        adv |= pauseBits;
        adv1000 = ADVERTISE_1000FULL;
        break;
    case 0UL: /* Auto Negotiation */
    default:
        adv |= ADVERTISE_10HALF | ADVERTISE_10FULL | ADVERTISE_100HALF | ADVERTISE_100FULL | pauseBits;
        adv1000 = ADVERTISE_1000FULL | ADVERTISE_1000HALF;
        break;
    }

    GemMdioWrite(Ctx, RP1_ETH_PHY_ADDR, MII_ADVERTISE, adv);
    GemMdioWrite(Ctx, RP1_ETH_PHY_ADDR, MII_CTRL1000, adv1000);
    GemMdioWrite(Ctx, RP1_ETH_PHY_ADDR, MII_BMCR, BMCR_ANENABLE | BMCR_ANRESTART | BMCR_FULLDPLX | BMCR_SPEED1000);
}

/* =========================================================================
 * Cadence GEM Ring, MAC, and Filter Programming
 * ========================================================================= */

static VOID
Rp1EthProgramMacAddress(_In_ PRP1_ETH_ADAPTER_CTX Ctx)
{
    ULONG bottom = ((ULONG)Ctx->CurrentMac[0]) |
                   ((ULONG)Ctx->CurrentMac[1] << 8) |
                   ((ULONG)Ctx->CurrentMac[2] << 16) |
                   ((ULONG)Ctx->CurrentMac[3] << 24);
    ULONG top    = ((ULONG)Ctx->CurrentMac[4]) |
                   ((ULONG)Ctx->CurrentMac[5] << 8);

    /* Per Cadence GEM manual, SA1B must be written BEFORE SA1T activates matching */
    GemWrite32(Ctx, GEM_SA1B, bottom);
    GemWrite32(Ctx, GEM_SA1T, top);
}

static VOID
Rp1EthInitDmaRings(_In_ PRP1_ETH_ADAPTER_CTX Ctx)
{
    ULONGLONG rxBufBasePa = (ULONGLONG)Ctx->RxBufsPhys.QuadPart;
    ULONGLONG txRingPa    = (ULONGLONG)Ctx->DescPhys.QuadPart + FIELD_OFFSET(RP1_ETH_DESC_BLOCK, TxRing);
    ULONGLONG rxRingPa    = (ULONGLONG)Ctx->DescPhys.QuadPart + FIELD_OFFSET(RP1_ETH_DESC_BLOCK, RxRing);
    ULONGLONG tieTxPa     = (ULONGLONG)Ctx->DescPhys.QuadPart + FIELD_OFFSET(RP1_ETH_DESC_BLOCK, TieOffTx);
    ULONGLONG tieRxPa     = (ULONGLONG)Ctx->DescPhys.QuadPart + FIELD_OFFSET(RP1_ETH_DESC_BLOCK, TieOffRx);

    for (ULONG i = 0; i < Ctx->TxRingSize; i++) {
        DescWrite32(&Ctx->DescVirt->TxRing[i].AddrLo, 0UL);
        DescWrite32(&Ctx->DescVirt->TxRing[i].AddrHi, 0UL);
        DescWrite32(&Ctx->DescVirt->TxRing[i].Reserved, 0UL);
        DescWrite32(&Ctx->DescVirt->TxRing[i].Ctrl,
                    GEM_TX_CTRL_USED | ((i == (Ctx->TxRingSize - 1UL)) ? GEM_TX_CTRL_WRAP : 0UL));
    }

    for (ULONG i = 0; i < Ctx->RxRingSize; i++) {
        ULONGLONG bufPa = rxBufBasePa + ((ULONGLONG)i * Ctx->PktBufSize);
        ULONG wrapBit   = (i == (Ctx->RxRingSize - 1UL)) ? GEM_RX_ADDR_WRAP : 0UL;
        DescWrite32(&Ctx->DescVirt->RxRing[i].Ctrl, 0UL);
        DescWrite32(&Ctx->DescVirt->RxRing[i].AddrHi, (ULONG)(bufPa >> 32));
        DescWrite32(&Ctx->DescVirt->RxRing[i].Reserved, 0UL);
        __dsb(_ARM64_BARRIER_SY);
        DescWrite32(&Ctx->DescVirt->RxRing[i].AddrLo, ((ULONG)bufPa & ~0x3UL) | wrapBit);
    }

    DescWrite32(&Ctx->DescVirt->TieOffTx.AddrLo, 0UL);
    DescWrite32(&Ctx->DescVirt->TieOffTx.AddrHi, 0UL);
    DescWrite32(&Ctx->DescVirt->TieOffTx.Reserved, 0UL);
    DescWrite32(&Ctx->DescVirt->TieOffTx.Ctrl, GEM_TX_CTRL_USED | GEM_TX_CTRL_WRAP);

    DescWrite32(&Ctx->DescVirt->TieOffRx.Ctrl, 0UL);
    DescWrite32(&Ctx->DescVirt->TieOffRx.AddrHi, 0UL);
    DescWrite32(&Ctx->DescVirt->TieOffRx.Reserved, 0UL);
    DescWrite32(&Ctx->DescVirt->TieOffRx.AddrLo, GEM_RX_ADDR_USED | GEM_RX_ADDR_WRAP);

    Ctx->TxHead = 0UL;
    Ctx->TxTail = 0UL;
    Ctx->TxMinFreeNeeded = 1UL;
    Ctx->RxTail = 0UL;
    RtlZeroMemory(Ctx->TxFrameDescs, sizeof(Ctx->TxFrameDescs));
    __dsb(_ARM64_BARRIER_SY);

    GemWrite32(Ctx, GEM_TBQPH, (ULONG)(txRingPa >> 32));
    GemWrite32(Ctx, GEM_RBQPH, (ULONG)(rxRingPa >> 32));
    GemWrite32(Ctx, GEM_TBQP,  (ULONG)txRingPa);
    GemWrite32(Ctx, GEM_RBQP,  (ULONG)rxRingPa);

    /* Tie off secondary priority queues (1..7 -> hwq 0..6) so TSTART never faults */
    for (ULONG hwq = 0; hwq < 7UL; hwq++) {
        GemWrite32(Ctx, GEM_IDR_Q(hwq),  0xFFFFFFFFUL);
        GemWrite32(Ctx, GEM_TBQP_Q(hwq), (ULONG)tieTxPa);
        GemWrite32(Ctx, GEM_RBQP_Q(hwq), (ULONG)tieRxPa);
    }
    __dsb(_ARM64_BARRIER_SY);
}

static ULONG
Rp1EthDesiredActiveInts(_In_ PRP1_ETH_ADAPTER_CTX Ctx)
{
    ULONG mask = GEM_ALWAYS_INTS;
    if (Ctx->RxNotifyEnabled) {
        mask |= GEM_RX_POLL_INTS;
    }
    if (Ctx->TxNotifyEnabled) {
        mask |= INT_TCOMP;
    }
    return mask;
}

static ULONG
Rp1EthApplyFilterBits(_In_ PRP1_ETH_ADAPTER_CTX Ctx, _In_ ULONG BaseNcfgr)
{
    ULONG ncfgr = BaseNcfgr & ~(NCFGR_CAF_PROMISC | NCFGR_NBC_NOBCAST | NCFGR_MTIHEN | NCFGR_RXCOEN);
    NET_PACKET_FILTER_FLAGS flags = Ctx->PacketFilter;

    if ((flags & NetPacketFilterFlagPromiscuous) != 0) {
        ncfgr |= NCFGR_CAF_PROMISC;
    }
    if ((flags & NetPacketFilterFlagBroadcast) == 0 && (flags & NetPacketFilterFlagPromiscuous) == 0) {
        ncfgr |= NCFGR_NBC_NOBCAST;
    }
    if ((flags & NetPacketFilterFlagAllMulticast) != 0) {
        GemWrite32(Ctx, GEM_HRB, 0xFFFFFFFFUL);
        GemWrite32(Ctx, GEM_HRT, 0xFFFFFFFFUL);
        ncfgr |= NCFGR_MTIHEN;
    } else if ((flags & NetPacketFilterFlagMulticast) != 0) {
        GemWrite32(Ctx, GEM_HRB, Ctx->McHash[0]);
        GemWrite32(Ctx, GEM_HRT, Ctx->McHash[1]);
        ncfgr |= NCFGR_MTIHEN;
    }
    if (Ctx->RxHwCsumActive) {
        ncfgr |= NCFGR_RXCOEN;
    }
    return ncfgr;
}

static VOID
Rp1EthInitGemMac(_In_ PRP1_ETH_ADAPTER_CTX Ctx)
{
    ULONG dbwDef, ncfgr, dmacfg, amp, intmod;

    /* Halt RX/TX, clear stats, enable MDIO management port */
    Ctx->ShadowNcr = NCR_MPE;
    GemWrite32(Ctx, GEM_NCR, NCR_CLRSTAT | NCR_MPE);
    GemWrite32(Ctx, GEM_TSR, 0xFFFFFFFFUL);
    GemWrite32(Ctx, GEM_RSR, 0xFFFFFFFFUL);
    GemWrite32(Ctx, GEM_PBUFRXCUT, 0UL);
    GemWrite32(Ctx, GEM_IDR, 0xFFFFFFFFUL);
    (VOID)GemRead32(Ctx, GEM_ISR);
    if (Ctx->IsrClearOnWrite) {
        GemWrite32(Ctx, GEM_ISR, 0xFFFFFFFFUL);
    }

    /* Select RGMII mode */
    GemWrite32(Ctx, GEM_USRIO, USRIO_RGMII);

    /* Decode design bus width from DCFG1 */
    dbwDef = (Ctx->DesignCfg1 >> DCFG1_DBWDEF_SHIFT) & DCFG1_DBWDEF_MASK;
    ncfgr = NCFGR_CLK_DIV96 | NCFGR_DRFCS | NCFGR_FD | NCFGR_GBE_1000;
    if (Ctx->JumboPacket > 1514UL) {
        ncfgr |= NCFGR_JFRAME;
        GemWrite32(Ctx, GEM_JML, Ctx->MaxFrameBytes + 4UL);
    } else {
        ncfgr |= NCFGR_BIG_1536;
    }
    if (Ctx->FlowControl == 2UL || Ctx->FlowControl == 3UL) {
        ncfgr |= NCFGR_PAE;
    }
    if (dbwDef == 4UL) {
        ncfgr |= NCFGR_DBW128;
    } else if (dbwDef == 2UL) {
        ncfgr |= NCFGR_DBW64;
    } else {
        ncfgr |= NCFGR_DBW32;
    }

    Rp1EthProgramMacAddress(Ctx);
    ncfgr = Rp1EthApplyFilterBits(Ctx, ncfgr);
    GemWrite32(Ctx, GEM_NCFGR, ncfgr);

    /* RP1 AXI pipeline tuning from rp1.dtsi (ar2r=8, aw2w=8, aw2b_fill=1) */
    amp = (8UL << 0) | (8UL << 8) | (1UL << 16);
    GemWrite32(Ctx, GEM_AMP, amp);

    /* Hardware RX (80 us) / TX (160 us) interrupt moderation when enabled */
    intmod = (Ctx->InterruptModeration != 0UL) ? GEM_INTMOD_ENABLED_VAL : 0UL;
    GemWrite32(Ctx, GEM_INTMOD, intmod);

    /*
     * Configure 64-bit DMA engine with full packet buffers, dynamic RX buffer
     * stride, and hardware TX checksum/TSO offload (DMACFG_TXCOEN). Per-packet
     * non-offload frames opt out cleanly via GEM_TX_CTRL_NOCRC on desc 0.
     */
    dmacfg = DMACFG_FBLDO_16 | DMACFG_RXBMS_FULL | DMACFG_TXPBMS_FULL |
             DMACFG_TXCOEN | ((Ctx->PktBufSize / 64UL) << DMACFG_RXBS_SHIFT);
    if (Ctx->Use64BitDma) {
        dmacfg |= DMACFG_ADDR64;
    }
    GemWrite32(Ctx, GEM_DMACFG, dmacfg);

    Rp1EthInitDmaRings(Ctx);
}

static ULONG
Rp1EthCalcMulticastHashBit(_In_reads_(6) const UCHAR *Addr)
{
    ULONG hashIdx = 0;
    for (ULONG j = 0; j < 6UL; j++) {
        ULONG bitVal = 0;
        for (ULONG i = 0; i < 8UL; i++) {
            ULONG bitNr = (i * 6UL) + j;
            if ((Addr[bitNr / 8UL] & (1U << (bitNr % 8UL))) != 0) {
                bitVal ^= 1UL;
            }
        }
        hashIdx |= (bitVal << j);
    }
    return hashIdx;
}

_Use_decl_annotations_
VOID
Rp1EthEvtSetReceiveFilter(
    NETADAPTER Adapter,
    NETRECEIVEFILTER ReceiveFilter
)
{
    PRP1_ETH_ADAPTER_CTX ctx = *Rp1EthGetAdapterPtr(Adapter);
    NET_PACKET_FILTER_FLAGS flags = NetReceiveFilterGetPacketFilter(ReceiveFilter);
    ULONG mcHash[2] = { 0UL, 0UL };
    ULONG ncfgr;
    KIRQL oldIrql;

    if (ctx == NULL) {
        return;
    }

    if ((flags & NetPacketFilterFlagAllMulticast) != 0) {
        mcHash[0] = 0xFFFFFFFFUL;
        mcHash[1] = 0xFFFFFFFFUL;
    } else if ((flags & NetPacketFilterFlagMulticast) != 0) {
        SIZE_T mcCount = NetReceiveFilterGetMulticastAddressCount(ReceiveFilter);
        NET_ADAPTER_LINK_LAYER_ADDRESS const *mcList = NetReceiveFilterGetMulticastAddressList(ReceiveFilter);
        for (SIZE_T i = 0; i < mcCount; i++) {
            if (mcList[i].Length >= 6U) {
                ULONG bit = Rp1EthCalcMulticastHashBit(mcList[i].Address);
                mcHash[bit >> 5] |= (1UL << (bit & 31UL));
            }
        }
    }

    KeAcquireSpinLock(&ctx->RxLock, &oldIrql);
    ctx->PacketFilter = flags;
    ctx->McHash[0]    = mcHash[0];
    ctx->McHash[1]    = mcHash[1];

    if (ReadAcquire(&ctx->HwActive) != 0 && ctx->GemVirt != NULL) {
        ncfgr = GemRead32(ctx, GEM_NCFGR);
        ncfgr = Rp1EthApplyFilterBits(ctx, ncfgr);
        GemWrite32(ctx, GEM_NCFGR, ncfgr);
    }
    KeReleaseSpinLock(&ctx->RxLock, oldIrql);
}

_Use_decl_annotations_
VOID
Rp1EthEvtOffloadSetTxChecksum(
    NETADAPTER Adapter,
    NETOFFLOAD Offload
)
{
    PRP1_ETH_ADAPTER_CTX ctx = *Rp1EthGetAdapterPtr(Adapter);
    KIRQL oldIrql;

    if (ctx == NULL) {
        return;
    }

    BOOLEAN ipv4 = NetOffloadIsTxChecksumIPv4Enabled(Offload);
    BOOLEAN tcp  = NetOffloadIsTxChecksumTcpEnabled(Offload);
    BOOLEAN udp  = NetOffloadIsTxChecksumUdpEnabled(Offload);

    KeAcquireSpinLock(&ctx->TxLock, &oldIrql);
    ctx->TxCsumIPv4     = ipv4;
    ctx->TxCsumTcp      = tcp;
    ctx->TxCsumUdp      = udp;
    ctx->TxHwCsumActive = (ipv4 || tcp || udp);
    KeReleaseSpinLock(&ctx->TxLock, oldIrql);
}

_Use_decl_annotations_
VOID
Rp1EthEvtOffloadSetRxChecksum(
    NETADAPTER Adapter,
    NETOFFLOAD Offload
)
{
    PRP1_ETH_ADAPTER_CTX ctx = *Rp1EthGetAdapterPtr(Adapter);
    KIRQL oldIrql;

    if (ctx == NULL) {
        return;
    }

    BOOLEAN ipv4 = NetOffloadIsRxChecksumIPv4Enabled(Offload);
    BOOLEAN tcp  = NetOffloadIsRxChecksumTcpEnabled(Offload);
    BOOLEAN udp  = NetOffloadIsRxChecksumUdpEnabled(Offload);

    KeAcquireSpinLock(&ctx->RxLock, &oldIrql);
    ctx->RxCsumIPv4     = ipv4;
    ctx->RxCsumTcp      = tcp;
    ctx->RxCsumUdp      = udp;
    ctx->RxHwCsumActive = (ipv4 || tcp || udp);
    if (ReadAcquire(&ctx->HwActive) != 0 && ctx->GemVirt != NULL) {
        ULONG ncfgr = GemRead32(ctx, GEM_NCFGR);
        if (ctx->RxHwCsumActive) {
            ncfgr |= NCFGR_RXCOEN;
        } else {
            ncfgr &= ~NCFGR_RXCOEN;
        }
        GemWrite32(ctx, GEM_NCFGR, ncfgr);
    }
    KeReleaseSpinLock(&ctx->RxLock, oldIrql);
}

_Use_decl_annotations_
VOID
Rp1EthEvtOffloadSetGso(
    NETADAPTER Adapter,
    NETOFFLOAD Offload
)
{
    PRP1_ETH_ADAPTER_CTX ctx = *Rp1EthGetAdapterPtr(Adapter);
    KIRQL oldIrql;

    if (ctx == NULL) {
        return;
    }

    BOOLEAN lsoV4 = NetOffloadIsLsoIPv4Enabled(Offload);
    BOOLEAN lsoV6 = NetOffloadIsLsoIPv6Enabled(Offload);

    KeAcquireSpinLock(&ctx->TxLock, &oldIrql);
    ctx->TxLsoIPv4   = (ctx->SupportsHwLso && lsoV4) ? TRUE : FALSE;
    ctx->TxLsoIPv6   = (ctx->SupportsHwLso && lsoV6) ? TRUE : FALSE;
    ctx->TxLsoActive = (ctx->TxLsoIPv4 || ctx->TxLsoIPv6);
    KeReleaseSpinLock(&ctx->TxLock, oldIrql);
}

static VOID
Rp1EthReclaimTxLocked(_In_ PRP1_ETH_ADAPTER_CTX Ctx)
{
    while (Ctx->TxTail != Ctx->TxHead) {
        ULONG slot = Ctx->TxTail % Ctx->TxRingSize;
        __dmb(_ARM64_BARRIER_OSHLD);
        if ((DescRead32(&Ctx->DescVirt->TxRing[slot].Ctrl) & GEM_TX_CTRL_USED) == 0) {
            break;
        }
        /*
         * Cadence GEM marks GEM_TX_CTRL_USED only on the first descriptor of a
         * multi-descriptor frame (e.g. TSO/LSO). Reclaim all constituent slots
         * and restore USED|WRAP on continuation descriptors.
         */
        ULONG count = Ctx->TxFrameDescs[slot];
        if (count == 0UL || count > (Ctx->TxHead - Ctx->TxTail)) {
            count = 1UL;
        }
        Ctx->TxFrameDescs[slot] = 0U;
        for (ULONG k = 1UL; k < count; k++) {
            ULONG subSlot = (Ctx->TxTail + k) % Ctx->TxRingSize;
            ULONG wrap = (subSlot == (Ctx->TxRingSize - 1UL)) ? GEM_TX_CTRL_WRAP : 0UL;
            DescWrite32(&Ctx->DescVirt->TxRing[subSlot].Ctrl, GEM_TX_CTRL_USED | wrap);
        }
        Ctx->TxTail += count;
    }
}

static VOID
Rp1EthRestartTxIfNeededLocked(_In_ PRP1_ETH_ADAPTER_CTX Ctx)
{
    if (!Ctx->LinkUp || Ctx->TxTail == Ctx->TxHead || Ctx->DescVirt == NULL) {
        return;
    }

    ULONG slot = Ctx->TxTail % Ctx->TxRingSize;
    __dmb(_ARM64_BARRIER_OSHLD);
    if ((DescRead32(&Ctx->DescVirt->TxRing[slot].Ctrl) & GEM_TX_CTRL_USED) == 0 &&
        (GemRead32(Ctx, GEM_TSR) & TSR_TGO) == 0) {
        GemWrite32(Ctx, GEM_TSR, TSR_UBR | TSR_TXCOMP);
        __dsb(_ARM64_BARRIER_OSHST);
        GemWrite32(Ctx, GEM_NCR, Ctx->ShadowNcr | NCR_TSTART);
    }
}

static VOID
Rp1EthHaltMacLocked(_In_ PRP1_ETH_ADAPTER_CTX Ctx)
{
    if (Ctx->GemVirt == NULL) {
        return;
    }

    GemWrite32(Ctx, GEM_IDR, 0xFFFFFFFFUL);
    ULONG ncr = GemRead32(Ctx, GEM_NCR);
    GemWrite32(Ctx, GEM_NCR, (ncr & ~(NCR_RE | NCR_TE)) | NCR_MPE | NCR_THALT);
    for (ULONG i = 0; i < 1000UL; i++) {
        if ((GemRead32(Ctx, GEM_TSR) & TSR_TGO) == 0) {
            break;
        }
        KeStallExecutionProcessor(1);
    }
    Ctx->ShadowNcr = NCR_MPE;
    GemWrite32(Ctx, GEM_NCR, NCR_MPE);
    GemWrite32(Ctx, GEM_TSR, 0xFFFFFFFFUL);
    GemWrite32(Ctx, GEM_RSR, 0xFFFFFFFFUL);
    __dsb(_ARM64_BARRIER_SY);
}

static VOID
Rp1EthNotifyRxQueue(_In_ PRP1_ETH_ADAPTER_CTX Ctx)
{
    KIRQL oldIrql;
    NETPACKETQUEUE rxQueue = NULL;

    KeAcquireSpinLock(&Ctx->RxLock, &oldIrql);
    if (Ctx->RxNotifyEnabled && Ctx->RxQueue != NULL) {
        Ctx->RxNotifyEnabled = FALSE;
        rxQueue = Ctx->RxQueue;
        WdfObjectReference(rxQueue);
    }
    KeReleaseSpinLock(&Ctx->RxLock, oldIrql);

    if (rxQueue != NULL) {
        NetRxQueueNotifyMoreReceivedPacketsAvailable(rxQueue);
        WdfObjectDereference(rxQueue);
    }
}

static VOID
Rp1EthNotifyTxQueue(_In_ PRP1_ETH_ADAPTER_CTX Ctx)
{
    KIRQL oldIrql;
    NETPACKETQUEUE txQueue = NULL;

    KeAcquireSpinLock(&Ctx->TxLock, &oldIrql);
    if (Ctx->TxNotifyEnabled && Ctx->TxQueue != NULL) {
        Ctx->TxNotifyEnabled = FALSE;
        txQueue = Ctx->TxQueue;
        WdfObjectReference(txQueue);
    }
    KeReleaseSpinLock(&Ctx->TxLock, oldIrql);

    if (txQueue != NULL) {
        NetTxQueueNotifyMoreCompletedPacketsAvailable(txQueue);
        WdfObjectDereference(txQueue);
    }
}

static VOID
Rp1EthRecoverHwError(_In_ PRP1_ETH_ADAPTER_CTX Ctx)
{
    KIRQL oldTx;

    KeAcquireSpinLock(&Ctx->TxLock, &oldTx);
    KeAcquireSpinLockAtDpcLevel(&Ctx->RxLock);

    if (ReadAcquire(&Ctx->HwActive) != 0 && Ctx->GemVirt != NULL && Ctx->DescVirt != NULL) {
        Rp1EthHaltMacLocked(Ctx);
        Rp1EthInitDmaRings(Ctx);
        GemWrite32(Ctx, GEM_IER, Rp1EthDesiredActiveInts(Ctx));
        if (Ctx->LinkUp) {
            Ctx->ShadowNcr = NCR_MPE | NCR_RE | NCR_TE;
            GemWrite32(Ctx, GEM_NCR, Ctx->ShadowNcr);
        }
        __dsb(_ARM64_BARRIER_SY);
    }

    KeReleaseSpinLockFromDpcLevel(&Ctx->RxLock);
    KeReleaseSpinLock(&Ctx->TxLock, oldTx);
}

/* =========================================================================
 * Link Monitoring Timer (1 Hz Latching BMSR + 5s Hardware TX Hang Watchdog)
 * ========================================================================= */

_Use_decl_annotations_
VOID
Rp1EthEvtLinkTimer(
    WDFTIMER Timer
)
{
    WDFDEVICE device = (WDFDEVICE)WdfTimerGetParentObject(Timer);
    PRP1_ETH_ADAPTER_CTX ctx = Rp1EthGetDeviceCtx(device);
    USHORT bmsr, bmcr, adv, lpa, ctrl1000, stat1000;
    BOOLEAN linkUp;
    ULONG speed = ctx->SpeedMbps ? ctx->SpeedMbps : 1000UL;
    BOOLEAN fullDuplex = ctx->FullDuplex;
    NET_ADAPTER_PAUSE_FUNCTION_TYPE pauseType = NetAdapterPauseFunctionTypeSendAndReceive;

    if (ctx == NULL || ctx->GemVirt == NULL || ReadAcquire(&ctx->HwActive) == 0) {
        return;
    }

    bmsr = GemMdioRead(ctx, RP1_ETH_PHY_ADDR, MII_BMSR);
    if (bmsr == 0xFFFFU) {
        WdfTimerStart(Timer, WDF_REL_TIMEOUT_IN_MS(1000));
        return;
    }

    /*
     * Per IEEE 802.3 Clause 22, BMSR_LSTATUS is latching-low:
     *   - If ctx->LinkUp is already TRUE and a single read of MII_BMSR reports
     *     BMSR_LSTATUS == 1, the link never dropped or renegotiated since the
     *     last poll, so zero additional MDIO reads are needed!
     *   - If BMSR_LSTATUS == 0, read BMSR a second time to distinguish a transient
     *     flap from a sustained link-down condition.
     */
    if ((bmsr & BMSR_LSTATUS) == 0) {
        USHORT bmsr2 = GemMdioRead(ctx, RP1_ETH_PHY_ADDR, MII_BMSR);
        if (bmsr2 == 0xFFFFU) {
            WdfTimerStart(Timer, WDF_REL_TIMEOUT_IN_MS(1000));
            return;
        }
        bmsr = bmsr2;
        if ((bmsr & BMSR_LSTATUS) != 0) {
            /* Link flapped briefly and re-established; force speed/duplex re-read */
            ctx->LinkUp = FALSE;
        }
    }
    ctx->LastBmsr = bmsr;
    linkUp = ((bmsr & BMSR_LSTATUS) != 0) ? TRUE : FALSE;

    if (linkUp && !ctx->LinkUp) {
        ctx->LinkDownPolls = 0UL;
        bmcr = GemMdioRead(ctx, RP1_ETH_PHY_ADDR, MII_BMCR);
        if ((bmcr & BMCR_ANENABLE) != 0) {
            ctrl1000 = GemMdioRead(ctx, RP1_ETH_PHY_ADDR, MII_CTRL1000);
            stat1000 = GemMdioRead(ctx, RP1_ETH_PHY_ADDR, MII_STAT1000);
            if (((ctrl1000 & ADVERTISE_1000FULL) != 0) && ((stat1000 & LPA_1000FULL) != 0)) {
                speed = 1000UL;
                fullDuplex = TRUE;
            } else if (((ctrl1000 & ADVERTISE_1000HALF) != 0) && ((stat1000 & LPA_1000HALF) != 0)) {
                speed = 1000UL;
                fullDuplex = FALSE;
            } else {
                adv = GemMdioRead(ctx, RP1_ETH_PHY_ADDR, MII_ADVERTISE);
                lpa = GemMdioRead(ctx, RP1_ETH_PHY_ADDR, MII_LPA);
                USHORT common = adv & lpa;
                if ((common & ADVERTISE_100FULL) != 0) {
                    speed = 100UL;
                    fullDuplex = TRUE;
                } else if ((common & ADVERTISE_100HALF) != 0) {
                    speed = 100UL;
                    fullDuplex = FALSE;
                } else if ((common & ADVERTISE_10FULL) != 0) {
                    speed = 10UL;
                    fullDuplex = TRUE;
                } else {
                    speed = 10UL;
                    fullDuplex = FALSE;
                }
            }
        } else {
            speed = ((bmcr & BMCR_SPEED1000) != 0) ? 1000UL : ((bmcr & BMCR_SPEED100) != 0) ? 100UL : 10UL;
            fullDuplex = ((bmcr & BMCR_FULLDPLX) != 0) ? TRUE : FALSE;
        }
    } else if (!linkUp && ctx->LinkUp) {
        ctx->LinkDownPolls++;
        if (ctx->LinkDownPolls < 2UL) {
            WdfTimerStart(Timer, WDF_REL_TIMEOUT_IN_MS(500));
            return;
        }
    }

    if (linkUp != ctx->LinkUp) {
        KIRQL oldTx;
        NET_ADAPTER_LINK_STATE linkState;

        if (linkUp) {
            KeAcquireSpinLock(&ctx->TxLock, &oldTx);
            KeAcquireSpinLockAtDpcLevel(&ctx->RxLock);

            ctx->LinkUp             = TRUE;
            ctx->SpeedMbps          = speed;
            ctx->FullDuplex         = fullDuplex;
            ctx->TxPendingSinceMs   = 0ULL;
            ctx->LastObservedTxTail = 0UL;

            if (ReadAcquire(&ctx->HwActive) != 0 && ctx->GemVirt != NULL && ctx->DescVirt != NULL) {
                Rp1EthHaltMacLocked(ctx);

                ULONG ncfgr = GemRead32(ctx, GEM_NCFGR);
                ncfgr &= ~(NCFGR_SPD_100 | NCFGR_FD | NCFGR_GBE_1000);
                if (speed == 1000UL) {
                    ncfgr |= NCFGR_GBE_1000;
                } else if (speed == 100UL) {
                    ncfgr |= NCFGR_SPD_100;
                }
                if (fullDuplex) {
                    ncfgr |= NCFGR_FD;
                }
                ncfgr = Rp1EthApplyFilterBits(ctx, ncfgr);
                GemWrite32(ctx, GEM_NCFGR, ncfgr);

                Rp1EthInitDmaRings(ctx);
                GemWrite32(ctx, GEM_IER, Rp1EthDesiredActiveInts(ctx));
                ctx->ShadowNcr = NCR_MPE | NCR_RE | NCR_TE;
                GemWrite32(ctx, GEM_NCR, ctx->ShadowNcr);
                __dsb(_ARM64_BARRIER_SY);
            }

            KeReleaseSpinLockFromDpcLevel(&ctx->RxLock);
            KeReleaseSpinLock(&ctx->TxLock, oldTx);

            switch (ctx->FlowControl) {
            case 0UL: pauseType = NetAdapterPauseFunctionTypeUnsupported; break;
            case 1UL: pauseType = NetAdapterPauseFunctionTypeSendOnly; break;
            case 2UL: pauseType = NetAdapterPauseFunctionTypeReceiveOnly; break;
            default:  pauseType = NetAdapterPauseFunctionTypeSendAndReceive; break;
            }

            NET_ADAPTER_LINK_STATE_INIT(
                &linkState,
                (ULONG64)speed * 1000000ULL,
                MediaConnectStateConnected,
                fullDuplex ? MediaDuplexStateFull : MediaDuplexStateHalf,
                pauseType,
                (ctx->SpeedDuplex == 0UL)
                    ? (NetAdapterAutoNegotiationFlagXmitLinkSpeedAutoNegotiated |
                       NetAdapterAutoNegotiationFlagRcvLinkSpeedautoNegotiated |
                       NetAdapterAutoNegotiationFlagDuplexAutoNegotiated)
                    : NetAdapterAutoNegotiationFlagNone
            );
            NetAdapterSetLinkState(ctx->Adapter, &linkState);
            Rp1EthNotifyTxQueue(ctx);
            Rp1EthNotifyRxQueue(ctx);
        } else {
            KeAcquireSpinLock(&ctx->TxLock, &oldTx);
            KeAcquireSpinLockAtDpcLevel(&ctx->RxLock);

            ctx->LinkUp             = FALSE;
            ctx->SpeedMbps          = 0UL;
            ctx->TxPendingSinceMs   = 0ULL;
            ctx->LastObservedTxTail = 0UL;
            if (ReadAcquire(&ctx->HwActive) != 0 && ctx->GemVirt != NULL) {
                Rp1EthHaltMacLocked(ctx);
            }

            KeReleaseSpinLockFromDpcLevel(&ctx->RxLock);
            KeReleaseSpinLock(&ctx->TxLock, oldTx);

            NET_ADAPTER_LINK_STATE_INIT_DISCONNECTED(&linkState);
            NetAdapterSetLinkState(ctx->Adapter, &linkState);
        }
    } else if (linkUp && ctx->LinkUp) {
        /*
         * Pure hardware TX hang watchdog (5000 ms timeout):
         * Datapath completion is strictly interrupt-driven; we only reset the MAC if
         * an uncompleted TX descriptor remains stuck in hardware for > 5 seconds.
         */
        KIRQL oldIrql;
        BOOLEAN txTimedOut = FALSE;
        ULONGLONG nowMs = (ULONGLONG)(KeQueryInterruptTime() / 10000ULL);

        KeAcquireSpinLock(&ctx->TxLock, &oldIrql);
        Rp1EthReclaimTxLocked(ctx);
        if (ctx->TxHead == ctx->TxTail) {
            ctx->TxPendingSinceMs = 0ULL;
        } else {
            Rp1EthRestartTxIfNeededLocked(ctx);
            if (ctx->TxPendingSinceMs == 0ULL || ctx->TxTail != ctx->LastObservedTxTail) {
                ctx->LastObservedTxTail = ctx->TxTail;
                ctx->TxPendingSinceMs   = nowMs;
            } else if ((nowMs - ctx->TxPendingSinceMs) >= 5000ULL) {
                ctx->TxPendingSinceMs = nowMs;
                txTimedOut = TRUE;
            }
        }
        KeReleaseSpinLock(&ctx->TxLock, oldIrql);

        if (txTimedOut) {
            KdPrintEx((DPFLTR_IHVDRIVER_ID, DPFLTR_WARNING_LEVEL,
                "RasPutWin rp1eth: Hardware TX timeout (>5000ms at slot %u); resetting GEM MAC\n",
                ctx->TxTail % ctx->TxRingSize));
            Rp1EthRecoverHwError(ctx);
            Rp1EthNotifyTxQueue(ctx);
            Rp1EthNotifyRxQueue(ctx);
        }
    }

    WdfTimerStart(Timer, WDF_REL_TIMEOUT_IN_MS(linkUp ? 1000 : 500));
}

static ULONG
Rp1EthConsumeLatchedBits(
    _Inout_ volatile LONG *Target,
    _In_ ULONG ClearMask
)
{
    LONG oldVal, newVal;
    do {
        oldVal = *Target;
        newVal = oldVal & ~(LONG)ClearMask;
    } while (InterlockedCompareExchange(Target, newVal, oldVal) != oldVal);
    return ((ULONG)oldVal) & ClearMask;
}

/* =========================================================================
 * Interrupt ISR & DPC (Shared PCIe2 INTA# GSIV 261 + RP1_INT_ETH = 6)
 * ========================================================================= */

_Use_decl_annotations_
BOOLEAN
Rp1EthEvtInterruptIsr(
    WDFINTERRUPT Interrupt,
    ULONG MessageID
)
{
    UNREFERENCED_PARAMETER(MessageID);
    PRP1_ETH_ADAPTER_CTX ctx = Rp1EthGetDeviceCtx(WdfInterruptGetDevice(Interrupt));

    if (ctx == NULL || ctx->GemVirt == NULL || ReadAcquire(&ctx->HwActive) == 0) {
        return FALSE;
    }

    ULONG imr;
    ULONG rawIsr;
    if (ctx->IsrClearOnWrite) {
        /*
         * On Pi 5 (DCFG1_IRQCOR == 0), reading GEM_ISR is non-destructive.
         * Check GEM_ISR first so shared USB XHCI IRQs on GSIV 261 exit in 1 MMIO read.
         */
        rawIsr = GemRead32(ctx, GEM_ISR);
        if (rawIsr == 0UL) {
            return FALSE;
        }
        imr = GemRead32(ctx, GEM_IMR);
    } else {
        imr = GemRead32(ctx, GEM_IMR);
        rawIsr = GemRead32(ctx, GEM_ISR);
        /*
         * When DCFG1_IRQCOR == 1, reading GEM_ISR clears ALL bits, even masked ones.
         * Save masked poll bits cleared on read.
         */
        ULONG maskedCleared = rawIsr & imr & (GEM_RX_POLL_INTS | INT_TCOMP);
        if (maskedCleared != 0UL) {
            InterlockedOr(&ctx->LatchedIsrBits, (LONG)maskedCleared);
        }
    }

    ULONG isr = rawIsr & ~imr;
    if (isr == 0UL) {
        return FALSE;
    }

    InterlockedExchange(&ctx->LastIsrFlags, (LONG)isr);

    /* NAPI-style masking: silence RCOMP/RXUBR/ROVR/TCOMP while DPC & Advance drain rings */
    ULONG toMask = isr & (GEM_RX_POLL_INTS | INT_TCOMP);
    if (toMask != 0UL) {
        GemWrite32(ctx, GEM_IDR, toMask);
    }

    if (ctx->IsrClearOnWrite) {
        /* Clear handled bits plus any latched masked INT_TXUBR so rawIsr returns to 0 when idle */
        GemWrite32(ctx, GEM_ISR, isr | (rawIsr & INT_TXUBR));
    }
    if ((isr & GEM_TX_ERR_INTS) != 0) {
        ULONG tsr = GemRead32(ctx, GEM_TSR);
        GemWrite32(ctx, GEM_TSR, tsr);
    } else if ((isr & INT_TCOMP) != 0) {
        GemWrite32(ctx, GEM_TSR, TSR_TXCOMP | TSR_UBR);
    }
    if ((isr & (INT_RXUBR | INT_ROVR)) != 0) {
        InterlockedExchange(&ctx->RxErrFlag, 1);
        if ((isr & INT_ROVR) != 0) {
            GemWrite32(ctx, GEM_RSR, RSR_OVR);
        }
    }
    if ((isr & (GEM_TX_ERR_INTS | INT_HRESP)) != 0) {
        InterlockedIncrement(&ctx->HwResetCount);
        InterlockedExchange(&ctx->PendingHwReset, 1);
    }

    InterlockedIncrement64(&ctx->IrqCount);
    InterlockedOr(&ctx->PendingIsrFlags, (LONG)isr);
    WdfInterruptQueueDpcForIsr(Interrupt);
    return TRUE;
}

_Use_decl_annotations_
VOID
Rp1EthEvtInterruptDpc(
    WDFINTERRUPT Interrupt,
    WDFOBJECT AssociatedObject
)
{
    UNREFERENCED_PARAMETER(AssociatedObject);
    PRP1_ETH_ADAPTER_CTX ctx = Rp1EthGetDeviceCtx(WdfInterruptGetDevice(Interrupt));
    ULONG pending = (ULONG)InterlockedExchange(&ctx->PendingIsrFlags, 0);

    if (ReadAcquire(&ctx->HwActive) == 0) {
        (VOID)InterlockedExchange(&ctx->PendingHwReset, 0);
        return;
    }

    if (InterlockedExchange(&ctx->PendingHwReset, 0) != 0) {
        Rp1EthRecoverHwError(ctx);
        Rp1EthNotifyRxQueue(ctx);
        Rp1EthNotifyTxQueue(ctx);
        return;
    }

    if ((pending & GEM_RX_INTS) != 0) {
        Rp1EthNotifyRxQueue(ctx);
    }
    if ((pending & GEM_TX_INTS) != 0) {
        Rp1EthNotifyTxQueue(ctx);
    }
}

/* =========================================================================
 * NetAdapterCx 2.1 TX Queue Datapath
 * ========================================================================= */

_Use_decl_annotations_
NTSTATUS
Rp1EthEvtCreateTxQueue(
    NETADAPTER Adapter,
    NETTXQUEUE_INIT *TxQueueInit
)
{
    NTSTATUS status;
    PRP1_ETH_ADAPTER_CTX ctx = *Rp1EthGetAdapterPtr(Adapter);
    NET_PACKET_QUEUE_CONFIG qCfg;
    WDF_OBJECT_ATTRIBUTES qAttrs;
    NETPACKETQUEUE txQueue;
    PRP1_ETH_QUEUE_CTX qCtx;
    NET_EXTENSION_QUERY extQuery;

    NET_PACKET_QUEUE_CONFIG_INIT(
        &qCfg,
        Rp1EthEvtTxQueueAdvance,
        Rp1EthEvtTxQueueSetNotificationEnabled,
        Rp1EthEvtTxQueueCancel
    );
    qCfg.EvtStart = Rp1EthEvtTxQueueStart;
    qCfg.EvtStop  = Rp1EthEvtTxQueueStop;

    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&qAttrs, RP1_ETH_QUEUE_CTX);
    status = NetTxQueueCreate(TxQueueInit, &qAttrs, &qCfg, &txQueue);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    qCtx = Rp1EthGetQueueCtx(txQueue);
    qCtx->AdapterCtx = ctx;
    qCtx->Rings      = NetTxQueueGetRingCollection(txQueue);

    NET_EXTENSION_QUERY_INIT(
        &extQuery,
        NET_FRAGMENT_EXTENSION_VIRTUAL_ADDRESS_NAME,
        NET_FRAGMENT_EXTENSION_VIRTUAL_ADDRESS_VERSION_1,
        NetExtensionTypeFragment
    );
    NetTxQueueGetExtension(txQueue, &extQuery, &qCtx->VaExtension);

    NET_EXTENSION_QUERY_INIT(
        &extQuery,
        NET_PACKET_EXTENSION_CHECKSUM_NAME,
        NET_PACKET_EXTENSION_CHECKSUM_VERSION_1,
        NetExtensionTypePacket
    );
    NetTxQueueGetExtension(txQueue, &extQuery, &qCtx->CsumExtension);

    NET_EXTENSION_QUERY_INIT(
        &extQuery,
        NET_PACKET_EXTENSION_GSO_NAME,
        NET_PACKET_EXTENSION_GSO_VERSION_1,
        NetExtensionTypePacket
    );
    NetTxQueueGetExtension(txQueue, &extQuery, &qCtx->GsoExtension);

    ctx->TxQueue = txQueue;
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
VOID
Rp1EthEvtTxQueueStart(
    NETPACKETQUEUE PacketQueue
)
{
    PRP1_ETH_QUEUE_CTX qCtx = Rp1EthGetQueueCtx(PacketQueue);
    PRP1_ETH_ADAPTER_CTX ctx = qCtx->AdapterCtx;
    KIRQL oldIrql;

    KeAcquireSpinLock(&ctx->TxLock, &oldIrql);
    ctx->TxQueue = PacketQueue;
    ctx->TxNotifyEnabled = FALSE;
    (VOID)Rp1EthConsumeLatchedBits(&ctx->LatchedIsrBits, INT_TCOMP);
    if (ReadAcquire(&ctx->HwActive) != 0 && ctx->GemVirt != NULL) {
        GemWrite32(ctx, GEM_IDR, INT_TCOMP);
    }
    KeReleaseSpinLock(&ctx->TxLock, oldIrql);
}

_Use_decl_annotations_
VOID
Rp1EthEvtTxQueueStop(
    NETPACKETQUEUE PacketQueue
)
{
    PRP1_ETH_QUEUE_CTX qCtx = Rp1EthGetQueueCtx(PacketQueue);
    PRP1_ETH_ADAPTER_CTX ctx = qCtx->AdapterCtx;
    KIRQL oldIrql;

    KeAcquireSpinLock(&ctx->TxLock, &oldIrql);
    ctx->TxNotifyEnabled = FALSE;
    if (ReadAcquire(&ctx->HwActive) != 0 && ctx->GemVirt != NULL) {
        GemWrite32(ctx, GEM_IDR, INT_TCOMP);
    }
    ctx->TxQueue = NULL;
    KeReleaseSpinLock(&ctx->TxLock, oldIrql);
}

_Use_decl_annotations_
VOID
Rp1EthEvtTxQueueSetNotificationEnabled(
    NETPACKETQUEUE PacketQueue,
    BOOLEAN NotificationEnabled
)
{
    PRP1_ETH_QUEUE_CTX qCtx = Rp1EthGetQueueCtx(PacketQueue);
    PRP1_ETH_ADAPTER_CTX ctx = qCtx->AdapterCtx;
    NET_RING *pr = NetRingCollectionGetPacketRing(qCtx->Rings);
    KIRQL oldIrql;
    BOOLEAN wake = FALSE;

    KeAcquireSpinLock(&ctx->TxLock, &oldIrql);
    ctx->TxQueue = PacketQueue;
    if (!NotificationEnabled) {
        ctx->TxNotifyEnabled = FALSE;
        if (ReadAcquire(&ctx->HwActive) != 0 && ctx->GemVirt != NULL) {
            GemWrite32(ctx, GEM_IDR, INT_TCOMP);
        }
    } else if (ReadAcquire(&ctx->HwActive) != 0 && ctx->DescVirt != NULL && ctx->GemVirt != NULL) {
        ULONG latchedTx = Rp1EthConsumeLatchedBits(&ctx->LatchedIsrBits, INT_TCOMP);
        Rp1EthReclaimTxLocked(ctx);
        Rp1EthRestartTxIfNeededLocked(ctx);

        if (pr->NextIndex == pr->EndIndex) {
            /*
             * All OS packets were already copied into our bounce ring and completed
             * back to NetAdapterCx; no TX completion IRQ is needed until backpressure
             * occurs (saves thousands of shared GSIV 261 interrupts/sec).
             */
            ctx->TxNotifyEnabled = FALSE;
            GemWrite32(ctx, GEM_IDR, INT_TCOMP);
        } else {
            ULONG minNeed = (ctx->TxMinFreeNeeded > 0UL) ? ctx->TxMinFreeNeeded : 1UL;
            ULONG freeSlots = (ctx->TxRingSize - 1UL) - (ctx->TxHead - ctx->TxTail);

            if (freeSlots >= minNeed) {
                ctx->TxNotifyEnabled = FALSE;
                GemWrite32(ctx, GEM_IDR, INT_TCOMP);
                wake = TRUE;
            } else {
                ctx->TxNotifyEnabled = TRUE;
                __dsb(_ARM64_BARRIER_OSHST);
                if (ctx->LinkUp) {
                    if (ctx->IsrClearOnWrite) {
                        /* Clear stale TCOMP latched while masked so GEM_INTMOD actually moderates */
                        GemWrite32(ctx, GEM_ISR, INT_TCOMP | INT_TXUBR);
                    }
                    GemWrite32(ctx, GEM_IER, INT_TCOMP);
                    __dsb(_ARM64_BARRIER_OSHST);
                    Rp1EthReclaimTxLocked(ctx);
                    freeSlots = (ctx->TxRingSize - 1UL) - (ctx->TxHead - ctx->TxTail);
                    if (((latchedTx & INT_TCOMP) != 0 || freeSlots >= minNeed) &&
                        freeSlots >= minNeed) {
                        ctx->TxNotifyEnabled = FALSE;
                        GemWrite32(ctx, GEM_IDR, INT_TCOMP);
                        wake = TRUE;
                    }
                }
            }
        }
    } else {
        ctx->TxNotifyEnabled = TRUE;
    }
    KeReleaseSpinLock(&ctx->TxLock, oldIrql);

    if (wake) {
        NetTxQueueNotifyMoreCompletedPacketsAvailable(PacketQueue);
    }
}

_Use_decl_annotations_
VOID
Rp1EthEvtTxQueueCancel(
    NETPACKETQUEUE PacketQueue
)
{
    PRP1_ETH_QUEUE_CTX qCtx = Rp1EthGetQueueCtx(PacketQueue);
    NET_RING *pr = NetRingCollectionGetPacketRing(qCtx->Rings);
    NET_RING *fr = NetRingCollectionGetFragmentRing(qCtx->Rings);

    pr->NextIndex  = pr->EndIndex;
    pr->BeginIndex = pr->EndIndex;
    fr->NextIndex  = fr->EndIndex;
    fr->BeginIndex = fr->EndIndex;
}

_Use_decl_annotations_
VOID
Rp1EthEvtTxQueueAdvance(
    NETPACKETQUEUE PacketQueue
)
{
    PRP1_ETH_QUEUE_CTX qCtx = Rp1EthGetQueueCtx(PacketQueue);
    PRP1_ETH_ADAPTER_CTX ctx = qCtx->AdapterCtx;
    NET_RING *pr = NetRingCollectionGetPacketRing(qCtx->Rings);
    NET_RING *fr = NetRingCollectionGetFragmentRing(qCtx->Rings);
    KIRQL oldIrql;
    BOOLEAN kicked = FALSE;
    LONG64 batchPkts = 0;
    LONG64 batchBytes = 0;

    KeAcquireSpinLock(&ctx->TxLock, &oldIrql);

    if (ReadAcquire(&ctx->HwActive) == 0 || ctx->DescVirt == NULL ||
        ctx->TxBufsVirt == NULL || ctx->GemVirt == NULL) {
        while (pr->NextIndex != pr->EndIndex) {
            pr->NextIndex = NetRingIncrementIndex(pr, pr->NextIndex);
        }
        while (pr->BeginIndex != pr->NextIndex) {
            NET_PACKET *pkt = NetRingGetPacketAtIndex(pr, pr->BeginIndex);
            fr->BeginIndex = NetRingAdvanceIndex(fr, fr->BeginIndex, pkt->FragmentCount);
            pr->BeginIndex = NetRingIncrementIndex(pr, pr->BeginIndex);
        }
        KeReleaseSpinLock(&ctx->TxLock, oldIrql);
        return;
    }

    /* 1. Reclaim any completed hardware TX slots BEFORE posting new frames */
    Rp1EthReclaimTxLocked(ctx);
    ctx->TxMinFreeNeeded = 1UL;

    /* 2. Post new packets from [pr->NextIndex, pr->EndIndex) to Cadence GEM TX ring */
    while (pr->NextIndex != pr->EndIndex) {
        ULONG freeSlots = (ctx->TxRingSize - 1UL) - (ctx->TxHead - ctx->TxTail);
        if (freeSlots == 0UL) {
            ctx->TxMinFreeNeeded = 1UL;
            break;
        }

        UINT32 pktIdx = pr->NextIndex;
        NET_PACKET *pkt = NetRingGetPacketAtIndex(pr, pktIdx);
        if (pkt->Ignore || !ctx->LinkUp || pkt->FragmentCount == 0U) {
            pr->NextIndex = NetRingIncrementIndex(pr, pr->NextIndex);
            continue;
        }

        /* Check if this packet requests hardware LSOv2 / TCP Segmentation Offload */
        ULONG lsoMss = 0UL;
        BOOLEAN isV4 = NetPacketIsIpv4(pkt);
        BOOLEAN isV6 = NetPacketIsIpv6(pkt);
        if (ctx->TxLsoActive && qCtx->GsoExtension.Enabled) {
            const NET_PACKET_GSO *gso = NetExtensionGetPacketGso(&qCtx->GsoExtension, pktIdx);
            if (gso != NULL && gso->TCP.Mss > 0U &&
                ((isV4 && ctx->TxLsoIPv4) || (isV6 && ctx->TxLsoIPv6))) {
                lsoMss = gso->TCP.Mss;
            }
        }

        if (lsoMss > 0UL) {
            ULONG hdrLen = (ULONG)pkt->Layout.Layer2HeaderLength +
                           (ULONG)pkt->Layout.Layer3HeaderLength +
                           (ULONG)pkt->Layout.Layer4HeaderLength;
            ULONG totalBytes = 0UL;
            UINT32 scanIdx = pkt->FragmentIndex;
            for (UINT16 f = 0; f < pkt->FragmentCount; f++) {
                const NET_FRAGMENT *frag = NetRingGetFragmentAtIndex(fr, scanIdx);
                totalBytes += (ULONG)frag->ValidLength;
                scanIdx = NetRingIncrementIndex(fr, scanIdx);
            }

            if (hdrLen >= 54UL && hdrLen <= 256UL && hdrLen <= ctx->PktBufSize &&
                totalBytes > hdrLen && totalBytes <= RP1_ETH_MAX_GSO_SIZE) {
                ULONG payloadLen = totalBytes - hdrLen;
                if (payloadLen > lsoMss) {
                    ULONG payloadDescs = (payloadLen + ctx->PktBufSize - 1UL) / ctx->PktBufSize;
                    ULONG neededDescs = 1UL + payloadDescs;
                    if (neededDescs > RP1_ETH_MAX_LSO_DESCS || neededDescs >= ctx->TxRingSize) {
                        pr->NextIndex = NetRingIncrementIndex(pr, pr->NextIndex);
                        continue;
                    }
                    if (freeSlots < neededDescs) {
                        ctx->TxMinFreeNeeded = neededDescs;
                        break;
                    }

                    /*
                     * Cadence GEM TSO layout:
                     *   - Desc 0 holds strictly the L2+L3+L4 header (hdrLen bytes) with
                     *     GEM_TX_CTRL_LSO_TSO and TX_NOCRC=0.
                     *   - Desc 1..payloadDescs hold contiguous payload slices with MSS in
                     *     bits [29:16], and GEM_TX_CTRL_LAST on the final descriptor.
                     */
                    ULONG slot0 = ctx->TxHead % ctx->TxRingSize;
                    PUCHAR hdrDst = ctx->TxBufsVirt + ((SIZE_T)slot0 * ctx->PktBufSize);
                    ULONG hdrCopied = 0UL;
                    ULONG curDescIdx = 1UL;
                    ULONG curDescOff = 0UL;
                    ULONG chunkLens[RP1_ETH_MAX_LSO_DESCS];
                    RtlZeroMemory(chunkLens, sizeof(chunkLens));
                    chunkLens[0] = hdrLen;

                    UINT32 fragIdx = pkt->FragmentIndex;
                    for (UINT16 f = 0; f < pkt->FragmentCount; f++) {
                        NET_FRAGMENT *frag = NetRingGetFragmentAtIndex(fr, fragIdx);
                        const UCHAR *src = (const UCHAR *)NetExtensionGetFragmentVirtualAddressOffset(
                            frag, &qCtx->VaExtension, fragIdx);
                        ULONG rem = (ULONG)frag->ValidLength;
                        ULONG srcOff = 0UL;

                        if (hdrCopied < hdrLen && rem > 0UL) {
                            ULONG take = hdrLen - hdrCopied;
                            if (take > rem) {
                                take = rem;
                            }
                            RtlCopyMemory(hdrDst + hdrCopied, src, take);
                            hdrCopied += take;
                            srcOff    += take;
                            rem       -= take;
                        }

                        while (rem > 0UL && curDescIdx < neededDescs) {
                            ULONG slotK = (ctx->TxHead + curDescIdx) % ctx->TxRingSize;
                            PUCHAR payDst = ctx->TxBufsVirt + ((SIZE_T)slotK * ctx->PktBufSize);
                            ULONG room = ctx->PktBufSize - curDescOff;
                            ULONG take = (rem < room) ? rem : room;
                            RtlCopyMemory(payDst + curDescOff, src + srcOff, take);
                            curDescOff += take;
                            srcOff     += take;
                            rem        -= take;
                            if (curDescOff == ctx->PktBufSize) {
                                chunkLens[curDescIdx] = curDescOff;
                                curDescIdx++;
                                curDescOff = 0UL;
                            }
                        }
                        fragIdx = NetRingIncrementIndex(fr, fragIdx);
                    }
                    if (curDescIdx < neededDescs && curDescOff > 0UL) {
                        chunkLens[curDescIdx] = curDescOff;
                        curDescIdx++;
                    }
                    if (curDescIdx < 2UL || curDescIdx > RP1_ETH_MAX_LSO_DESCS) {
                        pr->NextIndex = NetRingIncrementIndex(pr, pr->NextIndex);
                        continue;
                    }

                    /* Zero IPv4 header checksum & TCP checksum in template header for GEM TSO */
                    ULONG l2Len = pkt->Layout.Layer2HeaderLength;
                    ULONG l3Len = pkt->Layout.Layer3HeaderLength;
                    if (isV4 && l2Len + 12UL <= hdrLen) {
                        hdrDst[l2Len + 10UL] = 0U;
                        hdrDst[l2Len + 11UL] = 0U;
                    }
                    if (l2Len + l3Len + 18UL <= hdrLen) {
                        hdrDst[l2Len + l3Len + 16UL] = 0U;
                        hdrDst[l2Len + l3Len + 17UL] = 0U;
                    }

                    /* Clean cached DMA buffers to DRAM with a single batched OSH barrier */
                    __dmb(_ARM64_BARRIER_OSH);
                    Rp1EthCleanCacheLinesNoBarrier(hdrDst, hdrLen, ctx->DcacheLineBytes);
                    for (ULONG d = 1UL; d < curDescIdx; d++) {
                        ULONG slotK = (ctx->TxHead + d) % ctx->TxRingSize;
                        PUCHAR payDst = ctx->TxBufsVirt + ((SIZE_T)slotK * ctx->PktBufSize);
                        Rp1EthCleanCacheLinesNoBarrier(payDst, chunkLens[d], ctx->DcacheLineBytes);
                    }
                    __dsb(_ARM64_BARRIER_OSH);

                    /* Write continuation payload descriptors 1..N first (USED=0) */
                    ULONG mssField = (lsoMss & GEM_TX_CTRL_MSS_MASK) << GEM_TX_CTRL_MSS_SHIFT;
                    for (ULONG d = 1UL; d < curDescIdx; d++) {
                        ULONG slotK = (ctx->TxHead + d) % ctx->TxRingSize;
                        ULONGLONG bufPa = (ULONGLONG)ctx->TxBufsPhys.QuadPart +
                                          ((ULONGLONG)slotK * ctx->PktBufSize);
                        PGEM_DMA_DESC64 descK = &ctx->DescVirt->TxRing[slotK];
                        ULONG ctrlK = (chunkLens[d] & GEM_TX_CTRL_LEN_MASK) | mssField;
                        if (d == (curDescIdx - 1UL)) {
                            ctrlK |= GEM_TX_CTRL_LAST;
                        }
                        if (slotK == (ctx->TxRingSize - 1UL)) {
                            ctrlK |= GEM_TX_CTRL_WRAP;
                        }
                        DescWrite32(&descK->AddrHi, (ULONG)(bufPa >> 32));
                        DescWrite32(&descK->AddrLo, (ULONG)bufPa);
                        DescWrite32(&descK->Ctrl, ctrlK);
                    }

                    /* Record descriptor count for multi-descriptor completion reclaim */
                    ctx->TxFrameDescs[slot0] = (UCHAR)curDescIdx;

                    /* Finally write descriptor 0 (clearing USED last to arm GEM DMA) */
                    ULONGLONG hdrPa = (ULONGLONG)ctx->TxBufsPhys.QuadPart +
                                      ((ULONGLONG)slot0 * ctx->PktBufSize);
                    PGEM_DMA_DESC64 desc0 = &ctx->DescVirt->TxRing[slot0];
                    ULONG ctrl0 = (hdrLen & GEM_TX_CTRL_LEN_MASK) | GEM_TX_CTRL_LSO_TSO;
                    if (slot0 == (ctx->TxRingSize - 1UL)) {
                        ctrl0 |= GEM_TX_CTRL_WRAP;
                    }
                    DescWrite32(&desc0->AddrHi, (ULONG)(hdrPa >> 32));
                    DescWrite32(&desc0->AddrLo, (ULONG)hdrPa);
                    __dmb(_ARM64_BARRIER_OSHST);
                    DescWrite32(&desc0->Ctrl, ctrl0);

                    ctx->TxHead += curDescIdx;
                    kicked = TRUE;
                    batchPkts++;
                    batchBytes += (LONG64)totalBytes;
                    pr->NextIndex = NetRingIncrementIndex(pr, pr->NextIndex);
                    continue;
                }
            }
        }

        /* Standard single-descriptor TX path (direct cached bounce -> DC CVAC) */
        ULONG slot = ctx->TxHead % ctx->TxRingSize;
        PUCHAR dst = ctx->TxBufsVirt + ((SIZE_T)slot * ctx->PktBufSize);
        ULONG totalBytes = 0;
        BOOLEAN oversize = FALSE;
        UINT32 fragIdx = pkt->FragmentIndex;

        for (UINT16 f = 0; f < pkt->FragmentCount; f++) {
            NET_FRAGMENT *frag = NetRingGetFragmentAtIndex(fr, fragIdx);
            const UCHAR *src = (const UCHAR *)NetExtensionGetFragmentVirtualAddressOffset(
                frag, &qCtx->VaExtension, fragIdx);
            SIZE_T fragLen = (SIZE_T)frag->ValidLength;
            if ((SIZE_T)totalBytes + fragLen > (SIZE_T)ctx->MaxFrameBytes ||
                (SIZE_T)totalBytes + fragLen > (SIZE_T)ctx->PktBufSize) {
                oversize = TRUE;
                break;
            }
            if (fragLen > 0) {
                RtlCopyMemory(dst + totalBytes, src, fragLen);
                totalBytes += (ULONG)fragLen;
            }
            fragIdx = NetRingIncrementIndex(fr, fragIdx);
        }

        if (oversize || totalBytes == 0UL) {
            pr->NextIndex = NetRingIncrementIndex(pr, pr->NextIndex);
            continue;
        }

        BOOLEAN wantL3 = FALSE;
        BOOLEAN wantL4 = FALSE;
        if (lsoMss > 0UL) {
            /* Single-segment LSO packet that did not exceed MSS still needs L3/L4 csum */
            wantL3 = isV4;
            wantL4 = TRUE;
        } else if (ctx->TxHwCsumActive && qCtx->CsumExtension.Enabled) {
            NET_PACKET_CHECKSUM csum = *NetExtensionGetPacketChecksum(&qCtx->CsumExtension, pktIdx);
            wantL3 = (csum.Layer3 == (UINT8)NetPacketTxChecksumActionRequired);
            wantL4 = (csum.Layer4 == (UINT8)NetPacketTxChecksumActionRequired);
        }

        BOOLEAN useHwCsum = FALSE;
        if (wantL3 || wantL4) {
            useHwCsum = Rp1EthPrepareHwTxCsum(ctx, dst, totalBytes, pkt, wantL3, wantL4);
            if (!useHwCsum) {
                Rp1EthComputeTxChecksums(ctx, dst, totalBytes, pkt, wantL3, wantL4);
            }
        }

        if (totalBytes < RP1_ETH_MIN_FRAME_BYTES &&
            RP1_ETH_MIN_FRAME_BYTES <= ctx->PktBufSize) {
            RtlZeroMemory(dst + totalBytes, RP1_ETH_MIN_FRAME_BYTES - totalBytes);
            totalBytes = RP1_ETH_MIN_FRAME_BYTES;
        }

        Rp1EthCleanCacheLines(dst, totalBytes, ctx->DcacheLineBytes);

        ULONGLONG bufPa = (ULONGLONG)ctx->TxBufsPhys.QuadPart +
                          ((ULONGLONG)slot * ctx->PktBufSize);
        ctx->TxFrameDescs[slot] = 1U;

        PGEM_DMA_DESC64 desc = &ctx->DescVirt->TxRing[slot];
        DescWrite32(&desc->AddrHi, (ULONG)(bufPa >> 32));
        DescWrite32(&desc->AddrLo, (ULONG)bufPa);
        __dmb(_ARM64_BARRIER_OSHST);

        /*
         * Keep GEM_TX_CTRL_NOCRC (bit 16) CLEAR on all frames so the Cadence GEM
         * MAC always appends the 4-byte Ethernet FCS. With DMACFG_TXCOEN=1, GEM
         * automatically computes IPv4/TCP/UDP checksums on recognized IP frames
         * and leaves ARP, non-IP, fragmented, and non-TCP/UDP payloads untouched.
         */
        ULONG ctrl = (totalBytes & GEM_TX_CTRL_LEN_MASK) | GEM_TX_CTRL_LAST;
        if (slot == (ctx->TxRingSize - 1UL)) {
            ctrl |= GEM_TX_CTRL_WRAP;
        }
        DescWrite32(&desc->Ctrl, ctrl); /* Clears GEM_TX_CTRL_USED -> hands descriptor to GEM */

        ctx->TxHead++;
        kicked = TRUE;
        batchPkts++;
        batchBytes += (LONG64)totalBytes;

        pr->NextIndex = NetRingIncrementIndex(pr, pr->NextIndex);
    }

    if (kicked && ctx->LinkUp) {
        __dsb(_ARM64_BARRIER_OSHST);
        GemWrite32(ctx, GEM_NCR, ctx->ShadowNcr | NCR_TSTART);
    } else {
        Rp1EthRestartTxIfNeededLocked(ctx);
    }

    if (batchPkts > 0) {
        InterlockedAdd64(&ctx->TxPackets, batchPkts);
        InterlockedAdd64(&ctx->TxBytes, batchBytes);
    }

    /* 3. Reclaim newly finished TX slots */
    Rp1EthReclaimTxLocked(ctx);

    /* Reclaim all OS packet/fragment entries already copied into our TX bounce buffers */
    while (pr->BeginIndex != pr->NextIndex) {
        NET_PACKET *pkt = NetRingGetPacketAtIndex(pr, pr->BeginIndex);
        fr->BeginIndex = NetRingAdvanceIndex(fr, fr->BeginIndex, pkt->FragmentCount);
        pr->BeginIndex = NetRingIncrementIndex(pr, pr->BeginIndex);
    }

    KeReleaseSpinLock(&ctx->TxLock, oldIrql);
}

/* =========================================================================
 * NetAdapterCx 2.1 RX Queue Datapath (System-Managed Buffers)
 * ========================================================================= */

_Use_decl_annotations_
NTSTATUS
Rp1EthEvtCreateRxQueue(
    NETADAPTER Adapter,
    NETRXQUEUE_INIT *RxQueueInit
)
{
    NTSTATUS status;
    PRP1_ETH_ADAPTER_CTX ctx = *Rp1EthGetAdapterPtr(Adapter);
    NET_PACKET_QUEUE_CONFIG qCfg;
    WDF_OBJECT_ATTRIBUTES qAttrs;
    NETPACKETQUEUE rxQueue;
    PRP1_ETH_QUEUE_CTX qCtx;
    NET_EXTENSION_QUERY extQuery;

    NET_PACKET_QUEUE_CONFIG_INIT(
        &qCfg,
        Rp1EthEvtRxQueueAdvance,
        Rp1EthEvtRxQueueSetNotificationEnabled,
        Rp1EthEvtRxQueueCancel
    );
    qCfg.EvtStart = Rp1EthEvtRxQueueStart;
    qCfg.EvtStop  = Rp1EthEvtRxQueueStop;

    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&qAttrs, RP1_ETH_QUEUE_CTX);
    status = NetRxQueueCreate(RxQueueInit, &qAttrs, &qCfg, &rxQueue);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    qCtx = Rp1EthGetQueueCtx(rxQueue);
    qCtx->AdapterCtx = ctx;
    qCtx->Rings      = NetRxQueueGetRingCollection(rxQueue);

    NET_EXTENSION_QUERY_INIT(
        &extQuery,
        NET_FRAGMENT_EXTENSION_VIRTUAL_ADDRESS_NAME,
        NET_FRAGMENT_EXTENSION_VIRTUAL_ADDRESS_VERSION_1,
        NetExtensionTypeFragment
    );
    NetRxQueueGetExtension(rxQueue, &extQuery, &qCtx->VaExtension);

    NET_EXTENSION_QUERY_INIT(
        &extQuery,
        NET_PACKET_EXTENSION_CHECKSUM_NAME,
        NET_PACKET_EXTENSION_CHECKSUM_VERSION_1,
        NetExtensionTypePacket
    );
    NetRxQueueGetExtension(rxQueue, &extQuery, &qCtx->CsumExtension);

    ctx->RxQueue = rxQueue;
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
VOID
Rp1EthEvtRxQueueStart(
    NETPACKETQUEUE PacketQueue
)
{
    PRP1_ETH_QUEUE_CTX qCtx = Rp1EthGetQueueCtx(PacketQueue);
    PRP1_ETH_ADAPTER_CTX ctx = qCtx->AdapterCtx;
    KIRQL oldIrql;

    KeAcquireSpinLock(&ctx->RxLock, &oldIrql);
    ctx->RxQueue = PacketQueue;
    ctx->RxNotifyEnabled = FALSE;
    (VOID)Rp1EthConsumeLatchedBits(&ctx->LatchedIsrBits, GEM_RX_POLL_INTS);
    if (ReadAcquire(&ctx->HwActive) != 0 && ctx->GemVirt != NULL) {
        GemWrite32(ctx, GEM_IDR, GEM_RX_POLL_INTS);
    }
    KeReleaseSpinLock(&ctx->RxLock, oldIrql);
}

_Use_decl_annotations_
VOID
Rp1EthEvtRxQueueStop(
    NETPACKETQUEUE PacketQueue
)
{
    PRP1_ETH_QUEUE_CTX qCtx = Rp1EthGetQueueCtx(PacketQueue);
    PRP1_ETH_ADAPTER_CTX ctx = qCtx->AdapterCtx;
    KIRQL oldIrql;

    KeAcquireSpinLock(&ctx->RxLock, &oldIrql);
    ctx->RxNotifyEnabled = FALSE;
    if (ReadAcquire(&ctx->HwActive) != 0 && ctx->GemVirt != NULL) {
        GemWrite32(ctx, GEM_IDR, GEM_RX_POLL_INTS);
    }
    ctx->RxQueue = NULL;
    KeReleaseSpinLock(&ctx->RxLock, oldIrql);
}

_Use_decl_annotations_
VOID
Rp1EthEvtRxQueueSetNotificationEnabled(
    NETPACKETQUEUE PacketQueue,
    BOOLEAN NotificationEnabled
)
{
    PRP1_ETH_QUEUE_CTX qCtx = Rp1EthGetQueueCtx(PacketQueue);
    PRP1_ETH_ADAPTER_CTX ctx = qCtx->AdapterCtx;
    KIRQL oldIrql;
    BOOLEAN hasRx = FALSE;

    KeAcquireSpinLock(&ctx->RxLock, &oldIrql);
    ctx->RxQueue = PacketQueue;
    if (!NotificationEnabled) {
        ctx->RxNotifyEnabled = FALSE;
        if (ReadAcquire(&ctx->HwActive) != 0 && ctx->GemVirt != NULL) {
            GemWrite32(ctx, GEM_IDR, GEM_RX_POLL_INTS);
        }
    } else if (ReadAcquire(&ctx->HwActive) != 0 && ctx->GemVirt != NULL && ctx->DescVirt != NULL) {
        ULONG slot = ctx->RxTail % ctx->RxRingSize;
        (VOID)Rp1EthConsumeLatchedBits(&ctx->LatchedIsrBits, GEM_RX_POLL_INTS);

        /*
         * Check the next RX descriptor in DMA memory BEFORE touching RP1 MMIO:
         * under burst RX load, avoiding a blocking PCIe2 MMIO read of GEM_RSR
         * and redundant GEM_IDR write cuts shared GSIV 261 CPU 0 contention.
         */
        __dmb(_ARM64_BARRIER_OSH);
        if ((DescRead32(&ctx->DescVirt->RxRing[slot].AddrLo) & GEM_RX_ADDR_USED) != 0) {
            if (ctx->RxNotifyEnabled) {
                ctx->RxNotifyEnabled = FALSE;
                GemWrite32(ctx, GEM_IDR, GEM_RX_POLL_INTS);
            }
            hasRx = TRUE;
        } else {
            if (ctx->LinkUp) {
                ULONG rsr = GemRead32(ctx, GEM_RSR);
                if ((rsr & (RSR_BNA | RSR_OVR)) != 0) {
                    GemWrite32(ctx, GEM_RSR, rsr & (RSR_BNA | RSR_OVR));
                }
            }
            ctx->RxNotifyEnabled = TRUE;
            __dsb(_ARM64_BARRIER_OSHST);
            if (ctx->LinkUp) {
                if (ctx->IsrClearOnWrite) {
                    /* Clear stale RX poll bits latched while masked so GEM_INTMOD actually moderates */
                    GemWrite32(ctx, GEM_ISR, GEM_RX_POLL_INTS);
                }
                GemWrite32(ctx, GEM_IER, GEM_RX_POLL_INTS);
                __dsb(_ARM64_BARRIER_OSHST);
                __dmb(_ARM64_BARRIER_OSHLD);
                if ((DescRead32(&ctx->DescVirt->RxRing[slot].AddrLo) & GEM_RX_ADDR_USED) != 0) {
                    ctx->RxNotifyEnabled = FALSE;
                    GemWrite32(ctx, GEM_IDR, GEM_RX_POLL_INTS);
                    hasRx = TRUE;
                }
            }
        }
    } else {
        ctx->RxNotifyEnabled = TRUE;
    }

    KeReleaseSpinLock(&ctx->RxLock, oldIrql);

    if (hasRx) {
        NetRxQueueNotifyMoreReceivedPacketsAvailable(PacketQueue);
    }
}

_Use_decl_annotations_
VOID
Rp1EthEvtRxQueueCancel(
    NETPACKETQUEUE PacketQueue
)
{
    PRP1_ETH_QUEUE_CTX qCtx = Rp1EthGetQueueCtx(PacketQueue);
    NET_RING *pr = NetRingCollectionGetPacketRing(qCtx->Rings);
    NET_RING *fr = NetRingCollectionGetFragmentRing(qCtx->Rings);

    for (UINT32 idx = pr->BeginIndex; idx != pr->EndIndex; idx = NetRingIncrementIndex(pr, idx)) {
        NET_PACKET *pkt = NetRingGetPacketAtIndex(pr, idx);
        pkt->Ignore = 1;
    }

    pr->NextIndex  = pr->EndIndex;
    pr->BeginIndex = pr->EndIndex;
    fr->NextIndex  = fr->EndIndex;
    fr->BeginIndex = fr->EndIndex;
}

_Use_decl_annotations_
VOID
Rp1EthEvtRxQueueAdvance(
    NETPACKETQUEUE PacketQueue
)
{
    PRP1_ETH_QUEUE_CTX qCtx = Rp1EthGetQueueCtx(PacketQueue);
    PRP1_ETH_ADAPTER_CTX ctx = qCtx->AdapterCtx;
    NET_RING *pr = NetRingCollectionGetPacketRing(qCtx->Rings);
    NET_RING *fr = NetRingCollectionGetFragmentRing(qCtx->Rings);
    ULONG lenMask = (ctx->JumboPacket > 1514UL) ? GEM_RX_CTRL_JLEN_MASK : GEM_RX_CTRL_LEN_MASK;
    KIRQL oldIrql;
    BOOLEAN freedAny = FALSE;
    LONG64 batchPkts = 0;
    LONG64 batchBytes = 0;
    ULONG processed = 0UL;

    KeAcquireSpinLock(&ctx->RxLock, &oldIrql);

    if (ReadAcquire(&ctx->HwActive) == 0 || ctx->GemVirt == NULL ||
        ctx->DescVirt == NULL || ctx->RxBufsVirt == NULL) {
        KeReleaseSpinLock(&ctx->RxLock, oldIrql);
        return;
    }

    ULONG rxBudget = (ctx->RxRingSize < RP1_ETH_RX_BUDGET) ? ctx->RxRingSize : RP1_ETH_RX_BUDGET;
    UINT32 availPkts  = NetRingGetRangeCount(pr, pr->BeginIndex, pr->EndIndex);
    UINT32 availFrags = NetRingGetRangeCount(fr, fr->BeginIndex, fr->EndIndex);
    UINT32 availSlots = (availPkts < availFrags) ? availPkts : availFrags;

    while (processed < rxBudget) {
        ULONG slot = ctx->RxTail % ctx->RxRingSize;
        PGEM_DMA_DESC64 desc = &ctx->DescVirt->RxRing[slot];

        ULONG addrLo = DescRead32(&desc->AddrLo);
        if ((addrLo & GEM_RX_ADDR_USED) == 0) {
            break;
        }

        __dmb(_ARM64_BARRIER_OSHLD);
        ULONG ctrl = DescRead32(&desc->Ctrl);
        ULONG frameLen = ctrl & lenMask;
        BOOLEAN wholeFrame = ((ctrl & (GEM_RX_CTRL_SOF | GEM_RX_CTRL_EOF)) ==
                              (GEM_RX_CTRL_SOF | GEM_RX_CTRL_EOF));

        if (!wholeFrame || frameLen < 14UL || frameLen > ctx->MaxFrameBytes) {
            DescWrite32(&desc->Ctrl, 0UL);
            __dmb(_ARM64_BARRIER_OSHST);
            DescWrite32(&desc->AddrLo, addrLo & ~GEM_RX_ADDR_USED);
            ctx->RxTail++;
            freedAny = TRUE;
            processed++;
            continue;
        }

        if (availSlots == 0U) {
            InterlockedIncrement(&ctx->RxRingFullHits);
            break;
        }

        UINT32 pktIdx  = pr->BeginIndex;
        UINT32 fragIdx = fr->BeginIndex;
        NET_PACKET   *pkt  = NetRingGetPacketAtIndex(pr, pktIdx);
        NET_FRAGMENT *frag = NetRingGetFragmentAtIndex(fr, fragIdx);
        NET_FRAGMENT_VIRTUAL_ADDRESS *fva = NetExtensionGetFragmentVirtualAddress(&qCtx->VaExtension, fragIdx);

        if (fva == NULL || fva->VirtualAddress == NULL) {
            InterlockedIncrement(&ctx->RxRingFullHits);
            break;
        }
        if (frag->Capacity < frameLen) {
            /* Drop oversized frame and re-arm descriptor so RX ring never wedges */
            DescWrite32(&desc->Ctrl, 0UL);
            __dmb(_ARM64_BARRIER_OSHST);
            DescWrite32(&desc->AddrLo, addrLo & ~GEM_RX_ADDR_USED);
            ctx->RxTail++;
            freedAny = TRUE;
            processed++;
            continue;
        }

        PUCHAR dst = (PUCHAR)fva->VirtualAddress;
        const UCHAR *src = ctx->RxBufsVirt + ((SIZE_T)slot * ctx->PktBufSize);
        Rp1EthInvalidateCacheLines(src, frameLen, ctx->DcacheLineBytes);
        RtlCopyMemory(dst, src, frameLen);
        frag->Offset      = 0;
        frag->ValidLength = frameLen;

        pkt->FragmentIndex = fragIdx;
        pkt->FragmentCount = 1;
        pkt->Ignore        = 0;
        RtlZeroMemory(&pkt->Layout, sizeof(pkt->Layout));

        if (qCtx->CsumExtension.Enabled) {
            NET_PACKET_CHECKSUM *rxCsum = NetExtensionGetPacketChecksum(&qCtx->CsumExtension, pktIdx);
            rxCsum->Layer3 = (UINT8)NetPacketRxChecksumEvaluationNotChecked;
            rxCsum->Layer4 = (UINT8)NetPacketRxChecksumEvaluationNotChecked;

            if (ctx->RxHwCsumActive) {
                ULONG hwCsum = (ctrl >> GEM_RX_CTRL_CSUM_SHIFT) & GEM_RX_CTRL_CSUM_MASK;
                if (hwCsum != GEM_RX_CSUM_NONE) {
                    USHORT et = Rp1EthReadBe16(dst + 12);
                    if ((et == 0x8100U || et == 0x88A8U) && frameLen >= 18UL) {
                        et = Rp1EthReadBe16(dst + 16);
                    }
                    if (et == 0x0800U && ctx->RxCsumIPv4) {
                        rxCsum->Layer3 = (UINT8)NetPacketRxChecksumEvaluationValid;
                    }
                    if (hwCsum == GEM_RX_CSUM_IP_TCP && ctx->RxCsumTcp) {
                        rxCsum->Layer4 = (UINT8)NetPacketRxChecksumEvaluationValid;
                    } else if (hwCsum == GEM_RX_CSUM_IP_UDP && ctx->RxCsumUdp) {
                        rxCsum->Layer4 = (UINT8)NetPacketRxChecksumEvaluationValid;
                    }
                }
            }
        }

        availSlots--;
        batchPkts++;
        batchBytes += (LONG64)frameLen;

        fr->BeginIndex = NetRingIncrementIndex(fr, fr->BeginIndex);
        pr->BeginIndex = NetRingIncrementIndex(pr, pr->BeginIndex);
        fr->NextIndex  = fr->BeginIndex;
        pr->NextIndex  = pr->BeginIndex;

        /* Re-arm descriptor for Cadence GEM RX DMA */
        DescWrite32(&desc->Ctrl, 0UL);
        __dmb(_ARM64_BARRIER_OSHST);
        DescWrite32(&desc->AddrLo, addrLo & ~GEM_RX_ADDR_USED);

        ctx->RxTail++;
        freedAny = TRUE;
        processed++;
    }

    if (freedAny) {
        __dsb(_ARM64_BARRIER_OSHST);
        if (batchPkts > 0) {
            InterlockedAdd64(&ctx->RxPackets, batchPkts);
            InterlockedAdd64(&ctx->RxBytes, batchBytes);
        }
        if (ctx->GemVirt != NULL) {
            ULONG rsrClear = RSR_REC;
            if (InterlockedExchange(&ctx->RxErrFlag, 0) != 0) {
                rsrClear |= RSR_BNA | RSR_OVR;
            }
            GemWrite32(ctx, GEM_RSR, rsrClear);
        }
    }

    KeReleaseSpinLock(&ctx->RxLock, oldIrql);
}

/* =========================================================================
 * MAC Address Discovery (VideoCore Mailbox + ACPI MACA)
 * ========================================================================= */

static VOID
Rp1EthReadFactoryMac(_In_ PRP1_ETH_ADAPTER_CTX Ctx)
{
    NTSTATUS status;
    UNICODE_STRING varName;
    RASPUTWIN_BOARD_MACS_VAR boardMacs;
    ULONG varLen;
    ACPI_EVAL_INPUT_BUFFER input;
    UCHAR outBuf[sizeof(ACPI_EVAL_OUTPUT_BUFFER) + 32];
    PACPI_EVAL_OUTPUT_BUFFER output = (PACPI_EVAL_OUTPUT_BUFFER)outBuf;
    WDF_MEMORY_DESCRIPTOR inDesc, outDesc;
    ULONG_PTR bytesRet = 0;
    BOOLEAN gotMac = FALSE;

    /* Default fallback locally-administered RPi5 MAC */
    Ctx->PermanentMac[0] = 0xDAU;
    Ctx->PermanentMac[1] = 0x3AU;
    Ctx->PermanentMac[2] = 0xDDU;
    Ctx->PermanentMac[3] = 0x98U;
    Ctx->PermanentMac[4] = 0x0BU;
    Ctx->PermanentMac[5] = 0xD5U;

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
        (boardMacs.EthMac[0] | boardMacs.EthMac[1] | boardMacs.EthMac[2] |
         boardMacs.EthMac[3] | boardMacs.EthMac[4] | boardMacs.EthMac[5]) != 0U) {
        RtlCopyMemory(Ctx->PermanentMac, boardMacs.EthMac, 6);
        gotMac = TRUE;
    }

    /* 2. Authoritative ACPI source: \_SB.RP1B.ETH0.MACA integer object patched by RpiPlatformDxe */
    if (!gotMac) {
        RtlZeroMemory(&input, sizeof(input));
        input.Signature = ACPI_EVAL_INPUT_BUFFER_SIGNATURE;
        input.MethodNameAsUlong = 'ACAM';

        RtlZeroMemory(outBuf, sizeof(outBuf));
        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&inDesc, &input, sizeof(input));
        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&outDesc, outBuf, sizeof(outBuf));

        status = WdfIoTargetSendIoctlSynchronously(
            WdfDeviceGetIoTarget(Ctx->Device),
            NULL,
            IOCTL_ACPI_EVAL_METHOD,
            &inDesc,
            &outDesc,
            NULL,
            &bytesRet
        );

        if (NT_SUCCESS(status) &&
            output->Signature == ACPI_EVAL_OUTPUT_BUFFER_SIGNATURE &&
            output->Count >= 1 &&
            output->Argument[0].Type == ACPI_METHOD_ARGUMENT_INTEGER) {
            ULONGLONG maca = 0ULL;
            if (output->Argument[0].DataLength >= sizeof(ULONGLONG)) {
                RtlCopyMemory(&maca, output->Argument[0].Data, sizeof(ULONGLONG));
            } else {
                maca = output->Argument[0].Argument;
            }
            if ((maca & 0xFFFFFFFFFFFFULL) != 0ULL && (maca & 0xFFFFFFFFFFFFULL) != 0xFFFFFFFFFFFFULL) {
                Ctx->PermanentMac[0] = (UCHAR)((maca >> 0)  & 0xFFU);
                Ctx->PermanentMac[1] = (UCHAR)((maca >> 8)  & 0xFFU);
                Ctx->PermanentMac[2] = (UCHAR)((maca >> 16) & 0xFFU);
                Ctx->PermanentMac[3] = (UCHAR)((maca >> 24) & 0xFFU);
                Ctx->PermanentMac[4] = (UCHAR)((maca >> 32) & 0xFFU);
                Ctx->PermanentMac[5] = (UCHAR)((maca >> 40) & 0xFFU);
            }
        }
    }

    RtlCopyMemory(Ctx->CurrentMac, Ctx->PermanentMac, 6);
}

/* =========================================================================
 * Companion Diagnostic Device (\\.\Rp1Eth)
 * ========================================================================= */

static VOID
Rp1EthFillDiagBase(
    _In_ PRP1_ETH_ADAPTER_CTX Ctx,
    _Out_ PRP1_ETH_DIAG Diag
)
{
    RtlZeroMemory(Diag, sizeof(*Diag));
    Diag->ModuleId   = Ctx->ModuleId;
    Diag->DesignCfg1 = Ctx->DesignCfg1;
    Diag->DesignCfg6 = Ctx->DesignCfg6;
    Diag->PhyId      = Ctx->PhyId;
    Diag->PhyAddr    = RP1_ETH_PHY_ADDR;
    Diag->Bmsr       = Ctx->LastBmsr;
    Diag->LinkUp     = Ctx->LinkUp ? 1UL : 0UL;
    Diag->SpeedMbps  = Ctx->SpeedMbps;
    Diag->FullDuplex = Ctx->FullDuplex ? 1UL : 0UL;
    RtlCopyMemory(Diag->MacAddress, Ctx->CurrentMac, 6);
    Diag->TxPackets  = (ULONGLONG)Ctx->TxPackets;
    Diag->RxPackets  = (ULONGLONG)Ctx->RxPackets;
    Diag->TxBytes    = (ULONGLONG)Ctx->TxBytes;
    Diag->RxBytes    = (ULONGLONG)Ctx->RxBytes;
    Diag->IrqCount   = (ULONGLONG)Ctx->IrqCount;
}

_Use_decl_annotations_
VOID
Rp1EthCtlEvtIoDeviceControl(
    WDFQUEUE Queue,
    WDFREQUEST Request,
    size_t OutputBufferLength,
    size_t InputBufferLength,
    ULONG IoControlCode
)
{
    UNREFERENCED_PARAMETER(OutputBufferLength);
    UNREFERENCED_PARAMETER(InputBufferLength);

    NTSTATUS status = STATUS_INVALID_DEVICE_REQUEST;
    ULONG_PTR bytesRet = 0;
    WDFDEVICE ctlDev = WdfIoQueueGetDevice(Queue);
    PRP1_ETH_ADAPTER_CTX ctx = Rp1EthGetCtlCtx(ctlDev)->AdapterCtx;

    if (ctx == NULL) {
        WdfRequestComplete(Request, STATUS_DEVICE_NOT_READY);
        return;
    }

    if (IoControlCode == IOCTL_RP1_ETH_GET_DIAG) {
        PRP1_ETH_DIAG diag = NULL;
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(RP1_ETH_DIAG), (PVOID *)&diag, NULL);
        if (NT_SUCCESS(status)) {
            Rp1EthFillDiagBase(ctx, diag);
            bytesRet = sizeof(RP1_ETH_DIAG);
        }
    } else if (IoControlCode == IOCTL_RP1_ETH_GET_DIAG_EX) {
        PRP1_ETH_DIAG_EX diagEx = NULL;
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(RP1_ETH_DIAG_EX), (PVOID *)&diagEx, NULL);
        if (NT_SUCCESS(status)) {
            RtlZeroMemory(diagEx, sizeof(*diagEx));
            WdfWaitLockAcquire(ctx->StateLock, NULL);
            Rp1EthFillDiagBase(ctx, &diagEx->Base);
            if (ReadAcquire(&ctx->HwActive) != 0 && ctx->GemVirt != NULL) {
                diagEx->GemNcr   = GemRead32(ctx, GEM_NCR);
                diagEx->GemNcfgr = GemRead32(ctx, GEM_NCFGR);
                diagEx->GemRsr   = GemRead32(ctx, GEM_RSR);
                diagEx->GemTsr   = GemRead32(ctx, GEM_TSR);
                diagEx->GemImr   = GemRead32(ctx, GEM_IMR);
            }
            diagEx->RxTail = ctx->RxTail;
            diagEx->TxHead = ctx->TxHead;
            diagEx->TxTail = ctx->TxTail;
            if (ReadAcquire(&ctx->HwActive) != 0 && ctx->DescVirt != NULL && ctx->RxRingSize > 0UL) {
                ULONG slot = ctx->RxTail % ctx->RxRingSize;
                __dmb(_ARM64_BARRIER_OSH);
                diagEx->RxSlotAddrLo = DescRead32(&ctx->DescVirt->RxRing[slot].AddrLo);
            }
            diagEx->HwResetCount   = (ULONG)ctx->HwResetCount;
            diagEx->LastIsrFlags   = (ULONG)ctx->LastIsrFlags;
            diagEx->RxRingFullHits = (ULONG)ctx->RxRingFullHits;
            WdfWaitLockRelease(ctx->StateLock);
            bytesRet = sizeof(RP1_ETH_DIAG_EX);
        }
    }

    WdfRequestCompleteWithInformation(Request, status, bytesRet);
}

static VOID
Rp1EthCreateControlDevice(_In_ PRP1_ETH_ADAPTER_CTX Ctx)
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
    RtlInitUnicodeString(&devName, RP1_ETH_CTL_DEVICE_NAME);
    status = WdfDeviceInitAssignName(ctlInit, &devName);
    if (!NT_SUCCESS(status)) {
        WdfDeviceInitFree(ctlInit);
        return;
    }

    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&ctlAttrs, RP1_ETH_CTL_CTX);
    status = WdfDeviceCreate(&ctlInit, &ctlAttrs, &ctlDev);
    if (!NT_SUCCESS(status)) {
        if (ctlInit != NULL) {
            WdfDeviceInitFree(ctlInit);
        }
        return;
    }

    Rp1EthGetCtlCtx(ctlDev)->AdapterCtx = Ctx;

    RtlInitUnicodeString(&symLink, RP1_ETH_SYMLINK_KERNEL);
    status = WdfDeviceCreateSymbolicLink(ctlDev, &symLink);
    if (!NT_SUCCESS(status)) {
        WdfObjectDelete(ctlDev);
        return;
    }

    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&qCfg, WdfIoQueueDispatchSequential);
    qCfg.EvtIoDeviceControl = Rp1EthCtlEvtIoDeviceControl;
    status = WdfIoQueueCreate(ctlDev, &qCfg, WDF_NO_OBJECT_ATTRIBUTES, &queue);
    if (!NT_SUCCESS(status)) {
        WdfObjectDelete(ctlDev);
        return;
    }

    WdfControlFinishInitializing(ctlDev);
    Ctx->ControlDevice = ctlDev;
    Ctx->ControlQueue  = queue;
}

static VOID
Rp1EthTryBringUpLocked(_In_ PRP1_ETH_ADAPTER_CTX Ctx)
{
    if (!Ctx->InD0 || ReadAcquire(&Ctx->HwActive) != 0 ||
        !Ctx->HasCoreIf || !Ctx->HasClkIf || !Ctx->HasGpioIf) {
        return;
    }

    if (Ctx->ClkIf.EnableClock != NULL) {
        (VOID)Ctx->ClkIf.EnableClock(Ctx->ClkIf.InterfaceHeader.Context, RP1_CLK_ID_ETH, TRUE);
        (VOID)Ctx->ClkIf.EnableClock(Ctx->ClkIf.InterfaceHeader.Context, RP1_CLK_ID_ETH_TSU, TRUE);
    }

    if (!Rp1EthResetAndVerifyPhy(Ctx)) {
        KdPrintEx((DPFLTR_IHVDRIVER_ID, DPFLTR_ERROR_LEVEL,
            "RasPutWin rp1eth: BCM54213PE PHY did not respond on MDIO after GPIO 32 reset\n"));
        return;
    }

    Rp1EthInitGemMac(Ctx);
    Rp1EthInitPhy(Ctx);
    InterlockedExchange(&Ctx->HwActive, 1);
    Ctx->CoreIf.EnableInterrupt(Ctx->CoreIf.InterfaceHeader.Context, RP1_ETH_LOCAL_IRQ_VEC, TRUE, FALSE);

    WdfTimerStart(Ctx->LinkTimer, WDF_REL_TIMEOUT_IN_MS(20));
}

static EVT_WDF_IO_TARGET_QUERY_REMOVE Rp1EthEvtDepTargetQueryRemove;
static EVT_WDF_IO_TARGET_REMOVE_CANCELED Rp1EthEvtDepTargetRemoveCanceled;
static EVT_WDF_IO_TARGET_REMOVE_COMPLETE Rp1EthEvtDepTargetRemoveComplete;
static DRIVER_NOTIFICATION_CALLBACK_ROUTINE Rp1EthDepInterfaceNotification;

_IRQL_requires_max_(PASSIVE_LEVEL)
static VOID
Rp1EthQuiesceOnDepLoss(_In_ PRP1_ETH_ADAPTER_CTX Ctx)
{
    WDFWAITLOCK stateLock = Ctx->StateLock;
    BOOLEAN wasLinkUp = FALSE;
    BOOLEAN quiesced  = FALSE;
    KIRQL oldTx;

    WdfTimerStop(Ctx->LinkTimer, TRUE);

    WdfWaitLockAcquire(stateLock, NULL);
    if (ReadAcquire(&Ctx->HwActive) != 0) {
        quiesced = TRUE;
        if (Ctx->Interrupt != NULL) {
            WdfInterruptAcquireLock(Ctx->Interrupt);
            InterlockedExchange(&Ctx->HwActive, 0);
            if (Ctx->GemVirt != NULL) {
                GemWrite32(Ctx, GEM_IDR, 0xFFFFFFFFUL);
            }
            WdfInterruptReleaseLock(Ctx->Interrupt);
        } else {
            InterlockedExchange(&Ctx->HwActive, 0);
        }

        KeAcquireSpinLock(&Ctx->TxLock, &oldTx);
        KeAcquireSpinLockAtDpcLevel(&Ctx->RxLock);
        wasLinkUp      = Ctx->LinkUp;
        Ctx->LinkUp    = FALSE;
        Ctx->SpeedMbps = 0UL;
        if (Ctx->GemVirt != NULL) {
            Rp1EthHaltMacLocked(Ctx);
        }
        KeReleaseSpinLockFromDpcLevel(&Ctx->RxLock);
        KeReleaseSpinLock(&Ctx->TxLock, oldTx);

        if (Ctx->HasCoreIf && Ctx->CoreIf.EnableInterrupt != NULL) {
            Ctx->CoreIf.EnableInterrupt(Ctx->CoreIf.InterfaceHeader.Context, RP1_ETH_LOCAL_IRQ_VEC, FALSE, FALSE);
        }
    }
    WdfWaitLockRelease(stateLock);

    if (quiesced) {
        WdfTimerStop(Ctx->LinkTimer, TRUE);
    }

    if (wasLinkUp && Ctx->Adapter != NULL) {
        NET_ADAPTER_LINK_STATE discState;
        NET_ADAPTER_LINK_STATE_INIT_DISCONNECTED(&discState);
        NetAdapterSetLinkState(Ctx->Adapter, &discState);
    }
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static VOID
Rp1EthDropMatchingDep(_In_ PRP1_ETH_ADAPTER_CTX Ctx, _In_opt_ WDFIOTARGET IoTarget, _In_opt_ const GUID *IfClassGuid)
{
    WDFWAITLOCK stateLock = Ctx->StateLock;
    PFN_RP1_ENABLE_INTERRUPT disableIrqFn = NULL;
    PVOID disableIrqCtx = NULL;
    PINTERFACE_DEREFERENCE derefFn = NULL;
    PVOID derefCtx = NULL;
    BOOLEAN droppedAny = FALSE;

    WdfWaitLockAcquire(stateLock, NULL);
    if ((IoTarget != NULL && IoTarget == Ctx->CoreTarget) ||
        (IfClassGuid != NULL && IsEqualGUID(IfClassGuid, &GUID_DEVINTERFACE_RP1_CORE))) {
        if (Ctx->HasCoreIf) {
            disableIrqFn  = Ctx->CoreIf.EnableInterrupt;
            disableIrqCtx = Ctx->CoreIf.InterfaceHeader.Context;
            derefFn       = Ctx->CoreIf.InterfaceHeader.InterfaceDereference;
            derefCtx      = Ctx->CoreIf.InterfaceHeader.Context;
            RtlZeroMemory(&Ctx->CoreIf, sizeof(Ctx->CoreIf));
            Ctx->HasCoreIf = FALSE;
            droppedAny = TRUE;
        }
    } else if ((IoTarget != NULL && IoTarget == Ctx->ClkTarget) ||
               (IfClassGuid != NULL && IsEqualGUID(IfClassGuid, &GUID_DEVINTERFACE_RP1_CLK))) {
        if (Ctx->HasClkIf) {
            derefFn  = Ctx->ClkIf.InterfaceHeader.InterfaceDereference;
            derefCtx = Ctx->ClkIf.InterfaceHeader.Context;
            RtlZeroMemory(&Ctx->ClkIf, sizeof(Ctx->ClkIf));
            Ctx->HasClkIf = FALSE;
            droppedAny = TRUE;
        }
    } else if ((IoTarget != NULL && IoTarget == Ctx->GpioTarget) ||
               (IfClassGuid != NULL && IsEqualGUID(IfClassGuid, &GUID_DEVINTERFACE_RP1_GPIO))) {
        if (Ctx->HasGpioIf) {
            derefFn  = Ctx->GpioIf.InterfaceHeader.InterfaceDereference;
            derefCtx = Ctx->GpioIf.InterfaceHeader.Context;
            RtlZeroMemory(&Ctx->GpioIf, sizeof(Ctx->GpioIf));
            Ctx->HasGpioIf = FALSE;
            droppedAny = TRUE;
        }
    }
    WdfWaitLockRelease(stateLock);

    if (droppedAny) {
        Rp1EthQuiesceOnDepLoss(Ctx);
    }
    if (disableIrqFn != NULL) {
        (VOID)disableIrqFn(disableIrqCtx, RP1_ETH_LOCAL_IRQ_VEC, FALSE, FALSE);
    }
    if (derefFn != NULL) {
        derefFn(derefCtx);
    }
}

_Use_decl_annotations_
static NTSTATUS
Rp1EthEvtDepTargetQueryRemove(WDFIOTARGET IoTarget)
{
    PRP1_ETH_ADAPTER_CTX ctx = Rp1EthGetDeviceCtx(WdfIoTargetGetDevice(IoTarget));
    if (ctx != NULL) {
        Rp1EthDropMatchingDep(ctx, IoTarget, NULL);
    }
    WdfIoTargetCloseForQueryRemove(IoTarget);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static VOID
Rp1EthEvtDepTargetRemoveCanceled(WDFIOTARGET IoTarget)
{
    PRP1_ETH_ADAPTER_CTX ctx = Rp1EthGetDeviceCtx(WdfIoTargetGetDevice(IoTarget));
    WDFWAITLOCK stateLock;
    WDF_IO_TARGET_OPEN_PARAMS openParams;
    RP1_CORE_INTERFACE tmpCoreIf;
    RP1_CLK_INTERFACE tmpClkIf;
    RP1_GPIO_INTERFACE tmpGpioIf;
    PINTERFACE_DEREFERENCE unusedDeref = NULL;
    PVOID unusedDerefCtx = NULL;
    BOOLEAN isCore = FALSE;
    BOOLEAN isClk  = FALSE;
    BOOLEAN isGpio = FALSE;

    if (ctx == NULL) {
        return;
    }

    stateLock = ctx->StateLock;
    WdfWaitLockAcquire(stateLock, NULL);
    isCore = (IoTarget == ctx->CoreTarget && !ctx->HasCoreIf);
    isClk  = (IoTarget == ctx->ClkTarget  && !ctx->HasClkIf);
    isGpio = (IoTarget == ctx->GpioTarget && !ctx->HasGpioIf);
    WdfWaitLockRelease(stateLock);

    if (!isCore && !isClk && !isGpio) {
        return;
    }

    WDF_IO_TARGET_OPEN_PARAMS_INIT_REOPEN(&openParams);
    if (!NT_SUCCESS(WdfIoTargetOpen(IoTarget, &openParams))) {
        return;
    }

    if (isCore) {
        RtlZeroMemory(&tmpCoreIf, sizeof(tmpCoreIf));
        if (!NT_SUCCESS(WdfIoTargetQueryForInterface(
                IoTarget, &GUID_RP1_CORE_BUS_INTERFACE,
                (PINTERFACE)&tmpCoreIf, sizeof(tmpCoreIf), 1, NULL)) ||
            tmpCoreIf.EnableInterrupt == NULL) {
            if (tmpCoreIf.InterfaceHeader.InterfaceDereference != NULL) {
                tmpCoreIf.InterfaceHeader.InterfaceDereference(tmpCoreIf.InterfaceHeader.Context);
            }
            WdfIoTargetClose(IoTarget);
            return;
        }
        WdfWaitLockAcquire(stateLock, NULL);
        if (IoTarget == ctx->CoreTarget && !ctx->HasCoreIf) {
            ctx->CoreIf    = tmpCoreIf;
            ctx->HasCoreIf = TRUE;
            Rp1EthTryBringUpLocked(ctx);
        } else {
            unusedDeref    = tmpCoreIf.InterfaceHeader.InterfaceDereference;
            unusedDerefCtx = tmpCoreIf.InterfaceHeader.Context;
        }
        WdfWaitLockRelease(stateLock);
    } else if (isClk) {
        RtlZeroMemory(&tmpClkIf, sizeof(tmpClkIf));
        if (!NT_SUCCESS(WdfIoTargetQueryForInterface(
                IoTarget, &GUID_RP1_CLK_BUS_INTERFACE,
                (PINTERFACE)&tmpClkIf, sizeof(tmpClkIf), 1, NULL)) ||
            tmpClkIf.EnableClock == NULL) {
            if (tmpClkIf.InterfaceHeader.InterfaceDereference != NULL) {
                tmpClkIf.InterfaceHeader.InterfaceDereference(tmpClkIf.InterfaceHeader.Context);
            }
            WdfIoTargetClose(IoTarget);
            return;
        }
        WdfWaitLockAcquire(stateLock, NULL);
        if (IoTarget == ctx->ClkTarget && !ctx->HasClkIf) {
            ctx->ClkIf    = tmpClkIf;
            ctx->HasClkIf = TRUE;
            Rp1EthTryBringUpLocked(ctx);
        } else {
            unusedDeref    = tmpClkIf.InterfaceHeader.InterfaceDereference;
            unusedDerefCtx = tmpClkIf.InterfaceHeader.Context;
        }
        WdfWaitLockRelease(stateLock);
    } else if (isGpio) {
        RtlZeroMemory(&tmpGpioIf, sizeof(tmpGpioIf));
        if (!NT_SUCCESS(WdfIoTargetQueryForInterface(
                IoTarget, &GUID_RP1_GPIO_BUS_INTERFACE,
                (PINTERFACE)&tmpGpioIf, sizeof(tmpGpioIf), 1, NULL)) ||
            tmpGpioIf.ConfigurePin == NULL || tmpGpioIf.SetLevel == NULL) {
            if (tmpGpioIf.InterfaceHeader.InterfaceDereference != NULL) {
                tmpGpioIf.InterfaceHeader.InterfaceDereference(tmpGpioIf.InterfaceHeader.Context);
            }
            WdfIoTargetClose(IoTarget);
            return;
        }
        WdfWaitLockAcquire(stateLock, NULL);
        if (IoTarget == ctx->GpioTarget && !ctx->HasGpioIf) {
            ctx->GpioIf    = tmpGpioIf;
            ctx->HasGpioIf = TRUE;
            Rp1EthTryBringUpLocked(ctx);
        } else {
            unusedDeref    = tmpGpioIf.InterfaceHeader.InterfaceDereference;
            unusedDerefCtx = tmpGpioIf.InterfaceHeader.Context;
        }
        WdfWaitLockRelease(stateLock);
    }

    if (unusedDeref != NULL) {
        unusedDeref(unusedDerefCtx);
    }
}

_Use_decl_annotations_
static VOID
Rp1EthEvtDepTargetRemoveComplete(WDFIOTARGET IoTarget)
{
    PRP1_ETH_ADAPTER_CTX ctx = Rp1EthGetDeviceCtx(WdfIoTargetGetDevice(IoTarget));
    if (ctx != NULL) {
        Rp1EthDropMatchingDep(ctx, IoTarget, NULL);
    }
    WdfIoTargetClose(IoTarget);
}

static NTSTATUS
Rp1EthOpenBusInterfaceTarget(
    _In_ WDFDEVICE Device,
    _In_ PUNICODE_STRING SymbolicLinkName,
    _In_ const GUID *InterfaceGuid,
    _Inout_ WDFIOTARGET *InOutTarget,
    _Out_writes_bytes_(InterfaceSize) PINTERFACE OutInterface,
    _In_ USHORT InterfaceSize
)
{
    NTSTATUS status;
    WDFIOTARGET target = *InOutTarget;
    WDF_IO_TARGET_OPEN_PARAMS openParams;

    RtlZeroMemory(OutInterface, InterfaceSize);

    if (target == NULL) {
        status = WdfIoTargetCreate(Device, WDF_NO_OBJECT_ATTRIBUTES, &target);
        if (!NT_SUCCESS(status)) {
            return status;
        }
    }

    WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(&openParams, SymbolicLinkName, FILE_READ_ACCESS | FILE_WRITE_ACCESS);
    openParams.ShareAccess               = FILE_SHARE_READ | FILE_SHARE_WRITE;
    openParams.EvtIoTargetQueryRemove    = Rp1EthEvtDepTargetQueryRemove;
    openParams.EvtIoTargetRemoveCanceled = Rp1EthEvtDepTargetRemoveCanceled;
    openParams.EvtIoTargetRemoveComplete = Rp1EthEvtDepTargetRemoveComplete;

    status = WdfIoTargetOpen(target, &openParams);
    if (!NT_SUCCESS(status)) {
        if (*InOutTarget == NULL) {
            WdfObjectDelete(target);
        }
        return status;
    }

    status = WdfIoTargetQueryForInterface(target, InterfaceGuid, OutInterface, InterfaceSize, 1, NULL);
    if (!NT_SUCCESS(status)) {
        WdfIoTargetClose(target);
        if (*InOutTarget == NULL) {
            WdfObjectDelete(target);
        }
        return status;
    }

    *InOutTarget = target;
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS
Rp1EthDepInterfaceNotification(
    PVOID NotificationStructure,
    PVOID Context
)
{
    PDEVICE_INTERFACE_CHANGE_NOTIFICATION notif = (PDEVICE_INTERFACE_CHANGE_NOTIFICATION)NotificationStructure;
    PRP1_ETH_ADAPTER_CTX ctx = (PRP1_ETH_ADAPTER_CTX)Context;
    WDFWAITLOCK stateLock;
    WDFIOTARGET badTarget = NULL;
    PINTERFACE_DEREFERENCE badDeref = NULL;
    PVOID badDerefCtx = NULL;

    if (notif == NULL || ctx == NULL) {
        return STATUS_SUCCESS;
    }

    if (IsEqualGUID(&notif->Event, &GUID_DEVICE_INTERFACE_REMOVAL)) {
        WDFIOTARGET tgtToClose = NULL;
        Rp1EthDropMatchingDep(ctx, NULL, &notif->InterfaceClassGuid);
        stateLock = ctx->StateLock;
        WdfWaitLockAcquire(stateLock, NULL);
        if (IsEqualGUID(&notif->InterfaceClassGuid, &GUID_DEVINTERFACE_RP1_CORE)) {
            tgtToClose = ctx->CoreTarget;
        } else if (IsEqualGUID(&notif->InterfaceClassGuid, &GUID_DEVINTERFACE_RP1_CLK)) {
            tgtToClose = ctx->ClkTarget;
        } else if (IsEqualGUID(&notif->InterfaceClassGuid, &GUID_DEVINTERFACE_RP1_GPIO)) {
            tgtToClose = ctx->GpioTarget;
        }
        WdfWaitLockRelease(stateLock);
        if (tgtToClose != NULL) {
            WdfIoTargetClose(tgtToClose);
        }
        return STATUS_SUCCESS;
    }

    if (!IsEqualGUID(&notif->Event, &GUID_DEVICE_INTERFACE_ARRIVAL)) {
        return STATUS_SUCCESS;
    }

    stateLock = ctx->StateLock;
    if (IsEqualGUID(&notif->InterfaceClassGuid, &GUID_DEVINTERFACE_RP1_CORE)) {
        RP1_CORE_INTERFACE tmpCoreIf;
        WDFIOTARGET existingTarget = NULL;
        WDFIOTARGET localTarget = NULL;
        BOOLEAN alreadyHas = FALSE;

        WdfWaitLockAcquire(stateLock, NULL);
        alreadyHas     = ctx->HasCoreIf;
        existingTarget = ctx->CoreTarget;
        WdfWaitLockRelease(stateLock);
        if (alreadyHas) {
            return STATUS_SUCCESS;
        }

        localTarget = existingTarget;
        if (!NT_SUCCESS(Rp1EthOpenBusInterfaceTarget(
                ctx->Device,
                notif->SymbolicLinkName,
                &GUID_RP1_CORE_BUS_INTERFACE,
                &localTarget,
                (PINTERFACE)&tmpCoreIf,
                sizeof(tmpCoreIf)))) {
            return STATUS_SUCCESS;
        }
        if (tmpCoreIf.EnableInterrupt == NULL) {
            badDeref    = tmpCoreIf.InterfaceHeader.InterfaceDereference;
            badDerefCtx = tmpCoreIf.InterfaceHeader.Context;
            if (existingTarget == NULL) {
                badTarget = localTarget;
            } else {
                WdfIoTargetClose(localTarget);
            }
        } else {
            WdfWaitLockAcquire(stateLock, NULL);
            if (!ctx->HasCoreIf && (ctx->CoreTarget == NULL || ctx->CoreTarget == localTarget)) {
                ctx->CoreTarget = localTarget;
                ctx->CoreIf     = tmpCoreIf;
                ctx->HasCoreIf  = TRUE;
                Rp1EthTryBringUpLocked(ctx);
            } else {
                badDeref    = tmpCoreIf.InterfaceHeader.InterfaceDereference;
                badDerefCtx = tmpCoreIf.InterfaceHeader.Context;
                if (existingTarget == NULL && ctx->CoreTarget != localTarget) {
                    badTarget = localTarget;
                }
            }
            WdfWaitLockRelease(stateLock);
        }
    } else if (IsEqualGUID(&notif->InterfaceClassGuid, &GUID_DEVINTERFACE_RP1_CLK)) {
        RP1_CLK_INTERFACE tmpClkIf;
        WDFIOTARGET existingTarget = NULL;
        WDFIOTARGET localTarget = NULL;
        BOOLEAN alreadyHas = FALSE;

        WdfWaitLockAcquire(stateLock, NULL);
        alreadyHas     = ctx->HasClkIf;
        existingTarget = ctx->ClkTarget;
        WdfWaitLockRelease(stateLock);
        if (alreadyHas) {
            return STATUS_SUCCESS;
        }

        localTarget = existingTarget;
        if (!NT_SUCCESS(Rp1EthOpenBusInterfaceTarget(
                ctx->Device,
                notif->SymbolicLinkName,
                &GUID_RP1_CLK_BUS_INTERFACE,
                &localTarget,
                (PINTERFACE)&tmpClkIf,
                sizeof(tmpClkIf)))) {
            return STATUS_SUCCESS;
        }
        if (tmpClkIf.EnableClock == NULL) {
            badDeref    = tmpClkIf.InterfaceHeader.InterfaceDereference;
            badDerefCtx = tmpClkIf.InterfaceHeader.Context;
            if (existingTarget == NULL) {
                badTarget = localTarget;
            } else {
                WdfIoTargetClose(localTarget);
            }
        } else {
            WdfWaitLockAcquire(stateLock, NULL);
            if (!ctx->HasClkIf && (ctx->ClkTarget == NULL || ctx->ClkTarget == localTarget)) {
                ctx->ClkTarget = localTarget;
                ctx->ClkIf     = tmpClkIf;
                ctx->HasClkIf  = TRUE;
                Rp1EthTryBringUpLocked(ctx);
            } else {
                badDeref    = tmpClkIf.InterfaceHeader.InterfaceDereference;
                badDerefCtx = tmpClkIf.InterfaceHeader.Context;
                if (existingTarget == NULL && ctx->ClkTarget != localTarget) {
                    badTarget = localTarget;
                }
            }
            WdfWaitLockRelease(stateLock);
        }
    } else if (IsEqualGUID(&notif->InterfaceClassGuid, &GUID_DEVINTERFACE_RP1_GPIO)) {
        RP1_GPIO_INTERFACE tmpGpioIf;
        WDFIOTARGET existingTarget = NULL;
        WDFIOTARGET localTarget = NULL;
        BOOLEAN alreadyHas = FALSE;

        WdfWaitLockAcquire(stateLock, NULL);
        alreadyHas     = ctx->HasGpioIf;
        existingTarget = ctx->GpioTarget;
        WdfWaitLockRelease(stateLock);
        if (alreadyHas) {
            return STATUS_SUCCESS;
        }

        localTarget = existingTarget;
        if (!NT_SUCCESS(Rp1EthOpenBusInterfaceTarget(
                ctx->Device,
                notif->SymbolicLinkName,
                &GUID_RP1_GPIO_BUS_INTERFACE,
                &localTarget,
                (PINTERFACE)&tmpGpioIf,
                sizeof(tmpGpioIf)))) {
            return STATUS_SUCCESS;
        }
        if (tmpGpioIf.ConfigurePin == NULL || tmpGpioIf.SetLevel == NULL) {
            badDeref    = tmpGpioIf.InterfaceHeader.InterfaceDereference;
            badDerefCtx = tmpGpioIf.InterfaceHeader.Context;
            if (existingTarget == NULL) {
                badTarget = localTarget;
            } else {
                WdfIoTargetClose(localTarget);
            }
        } else {
            WdfWaitLockAcquire(stateLock, NULL);
            if (!ctx->HasGpioIf && (ctx->GpioTarget == NULL || ctx->GpioTarget == localTarget)) {
                ctx->GpioTarget = localTarget;
                ctx->GpioIf     = tmpGpioIf;
                ctx->HasGpioIf  = TRUE;
                Rp1EthTryBringUpLocked(ctx);
            } else {
                badDeref    = tmpGpioIf.InterfaceHeader.InterfaceDereference;
                badDerefCtx = tmpGpioIf.InterfaceHeader.Context;
                if (existingTarget == NULL && ctx->GpioTarget != localTarget) {
                    badTarget = localTarget;
                }
            }
            WdfWaitLockRelease(stateLock);
        }
    }

    if (badDeref != NULL) {
        badDeref(badDerefCtx);
    }
    if (badTarget != NULL) {
        WdfIoTargetClose(badTarget);
        WdfObjectDelete(badTarget);
    }
    return STATUS_SUCCESS;
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static VOID
Rp1EthCloseDependencies(_In_ PRP1_ETH_ADAPTER_CTX Ctx)
{
    WDFWAITLOCK stateLock = Ctx->StateLock;
    PFN_RP1_ENABLE_INTERRUPT disableIrqFn = NULL;
    PVOID disableIrqCtx = NULL;
    PINTERFACE_DEREFERENCE coreDeref = NULL;
    PVOID coreDerefCtx = NULL;
    PINTERFACE_DEREFERENCE clkDeref = NULL;
    PVOID clkDerefCtx = NULL;
    PINTERFACE_DEREFERENCE gpioDeref = NULL;
    PVOID gpioDerefCtx = NULL;
    WDFIOTARGET coreTarget = NULL;
    WDFIOTARGET clkTarget = NULL;
    WDFIOTARGET gpioTarget = NULL;

    if (Ctx->CoreNotifyEntry != NULL) {
        (VOID)IoUnregisterPlugPlayNotificationEx(Ctx->CoreNotifyEntry);
        Ctx->CoreNotifyEntry = NULL;
    }
    if (Ctx->ClkNotifyEntry != NULL) {
        (VOID)IoUnregisterPlugPlayNotificationEx(Ctx->ClkNotifyEntry);
        Ctx->ClkNotifyEntry = NULL;
    }
    if (Ctx->GpioNotifyEntry != NULL) {
        (VOID)IoUnregisterPlugPlayNotificationEx(Ctx->GpioNotifyEntry);
        Ctx->GpioNotifyEntry = NULL;
    }

    WdfWaitLockAcquire(stateLock, NULL);
    if (Ctx->HasCoreIf) {
        disableIrqFn  = Ctx->CoreIf.EnableInterrupt;
        disableIrqCtx = Ctx->CoreIf.InterfaceHeader.Context;
        coreDeref     = Ctx->CoreIf.InterfaceHeader.InterfaceDereference;
        coreDerefCtx  = Ctx->CoreIf.InterfaceHeader.Context;
        RtlZeroMemory(&Ctx->CoreIf, sizeof(Ctx->CoreIf));
        Ctx->HasCoreIf = FALSE;
    }
    coreTarget      = Ctx->CoreTarget;
    Ctx->CoreTarget = NULL;

    if (Ctx->HasClkIf) {
        clkDeref    = Ctx->ClkIf.InterfaceHeader.InterfaceDereference;
        clkDerefCtx = Ctx->ClkIf.InterfaceHeader.Context;
        RtlZeroMemory(&Ctx->ClkIf, sizeof(Ctx->ClkIf));
        Ctx->HasClkIf = FALSE;
    }
    clkTarget      = Ctx->ClkTarget;
    Ctx->ClkTarget = NULL;

    if (Ctx->HasGpioIf) {
        gpioDeref    = Ctx->GpioIf.InterfaceHeader.InterfaceDereference;
        gpioDerefCtx = Ctx->GpioIf.InterfaceHeader.Context;
        RtlZeroMemory(&Ctx->GpioIf, sizeof(Ctx->GpioIf));
        Ctx->HasGpioIf = FALSE;
    }
    gpioTarget      = Ctx->GpioTarget;
    Ctx->GpioTarget = NULL;
    WdfWaitLockRelease(stateLock);

    if (disableIrqFn != NULL) {
        (VOID)disableIrqFn(disableIrqCtx, RP1_ETH_LOCAL_IRQ_VEC, FALSE, FALSE);
    }
    if (coreDeref != NULL) {
        coreDeref(coreDerefCtx);
    }
    if (coreTarget != NULL) {
        WdfIoTargetClose(coreTarget);
        WdfObjectDelete(coreTarget);
    }

    if (clkDeref != NULL) {
        clkDeref(clkDerefCtx);
    }
    if (clkTarget != NULL) {
        WdfIoTargetClose(clkTarget);
        WdfObjectDelete(clkTarget);
    }

    if (gpioDeref != NULL) {
        gpioDeref(gpioDerefCtx);
    }
    if (gpioTarget != NULL) {
        WdfIoTargetClose(gpioTarget);
        WdfObjectDelete(gpioTarget);
    }
}

static PVOID
Rp1EthAllocNonCachedDma(
    _In_ SIZE_T Size,
    _In_ BOOLEAN Allow64Bit,
    _Out_ PPHYSICAL_ADDRESS PhysAddr
)
{
    PHYSICAL_ADDRESS lowAddr, highAddr, boundary;
    PVOID va;

    lowAddr.QuadPart  = 0LL;
    boundary.QuadPart = 0LL;
    highAddr.QuadPart = 0xFFFFFFFFLL;
    va = MmAllocateContiguousMemorySpecifyCache(Size, lowAddr, highAddr, boundary, MmNonCached);
    if (va == NULL && Allow64Bit) {
        highAddr.QuadPart = 0xFFFFFFFFFULL;
        va = MmAllocateContiguousMemorySpecifyCache(Size, lowAddr, highAddr, boundary, MmNonCached);
    }
    if (va != NULL) {
        Rp1EthZeroNonCached(va, Size);
        *PhysAddr = MmGetPhysicalAddress(va);
    } else {
        PhysAddr->QuadPart = 0LL;
    }
    return va;
}

static PVOID
Rp1EthAllocCachedDma(
    _In_ SIZE_T Size,
    _In_ BOOLEAN Allow64Bit,
    _In_ ULONG LineBytes,
    _Out_ PPHYSICAL_ADDRESS PhysAddr
)
{
    PHYSICAL_ADDRESS lowAddr, highAddr, boundary;
    PVOID va;

    lowAddr.QuadPart  = 0LL;
    boundary.QuadPart = 0LL;
    highAddr.QuadPart = 0xFFFFFFFFLL;
    va = MmAllocateContiguousMemorySpecifyCache(Size, lowAddr, highAddr, boundary, MmCached);
    if (va == NULL && Allow64Bit) {
        highAddr.QuadPart = 0xFFFFFFFFFULL;
        va = MmAllocateContiguousMemorySpecifyCache(Size, lowAddr, highAddr, boundary, MmCached);
    }
    if (va != NULL) {
        RtlZeroMemory(va, Size);
        /* Flush & invalidate all cache lines so zero dirty lines alias DMA memory */
        Rp1EthCleanInvalidateCacheLines(va, Size, LineBytes);
        *PhysAddr = MmGetPhysicalAddress(va);
    } else {
        PhysAddr->QuadPart = 0LL;
    }
    return va;
}

static VOID
Rp1EthFreeDmaBuffers(_In_ PRP1_ETH_ADAPTER_CTX Ctx)
{
    if (Ctx->RxBufsVirt != NULL) {
        MmFreeContiguousMemorySpecifyCache(Ctx->RxBufsVirt, Ctx->RxBufsAllocLen, MmCached);
        Ctx->RxBufsVirt = NULL;
        Ctx->RxBufsAllocLen = 0;
    }
    if (Ctx->TxBufsVirt != NULL) {
        MmFreeContiguousMemorySpecifyCache(Ctx->TxBufsVirt, Ctx->TxBufsAllocLen, MmCached);
        Ctx->TxBufsVirt = NULL;
        Ctx->TxBufsAllocLen = 0;
    }
    if (Ctx->DescVirt != NULL) {
        MmFreeContiguousMemorySpecifyCache(Ctx->DescVirt, sizeof(RP1_ETH_DESC_BLOCK), MmNonCached);
        Ctx->DescVirt = NULL;
    }
}

/* =========================================================================
 * WDF PnP & Power Callbacks
 * ========================================================================= */

_Use_decl_annotations_
NTSTATUS
Rp1EthEvtPrepareHardware(
    WDFDEVICE Device,
    WDFCMRESLIST ResourcesRaw,
    WDFCMRESLIST ResourcesTranslated
)
{
    UNREFERENCED_PARAMETER(ResourcesRaw);
    NTSTATUS status;
    PRP1_ETH_ADAPTER_CTX ctx = Rp1EthGetDeviceCtx(Device);
    ULONG memIdx = 0;
    ULONG count = WdfCmResourceListGetCount(ResourcesTranslated);
    NETCONFIGURATION netCfg = NULL;
    NET_ADAPTER_LINK_LAYER_ADDRESS permAddr, currAddr;
    NET_ADAPTER_LINK_LAYER_CAPABILITIES linkCaps;
    NET_ADAPTER_RECEIVE_FILTER_CAPABILITIES filterCaps;
    NET_ADAPTER_TX_CAPABILITIES txCaps;
    NET_ADAPTER_RX_CAPABILITIES rxCaps;
    NET_ADAPTER_OFFLOAD_TX_CHECKSUM_CAPABILITIES txCsumCaps;
    NET_ADAPTER_OFFLOAD_RX_CHECKSUM_CAPABILITIES rxCsumCaps;
    NET_ADAPTER_OFFLOAD_GSO_CAPABILITIES gsoCaps;
    NET_ADAPTER_LINK_STATE initLink;

    for (ULONG i = 0; i < count; i++) {
        PCM_PARTIAL_RESOURCE_DESCRIPTOR desc = WdfCmResourceListGetDescriptor(ResourcesTranslated, i);
        if (desc == NULL) {
            continue;
        }
        if (desc->Type == CmResourceTypeMemory) {
            if (memIdx == 0) {
                PVOID mapped = MmMapIoSpaceEx(desc->u.Memory.Start, desc->u.Memory.Length, PAGE_READWRITE | PAGE_NOCACHE);
                if (mapped == NULL) {
                    return STATUS_INSUFFICIENT_RESOURCES;
                }
                ctx->GemPhys = desc->u.Memory.Start;
                ctx->GemVirt = mapped;
                ctx->GemLen  = desc->u.Memory.Length;
            }
            memIdx++;
        }
    }

    if (ctx->GemVirt == NULL || ctx->GemLen < 0x1000) {
        if (ctx->GemVirt != NULL) {
            MmUnmapIoSpace(ctx->GemVirt, ctx->GemLen);
            ctx->GemVirt = NULL;
        }
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    ctx->ModuleId        = GemRead32(ctx, GEM_MID);
    ctx->DesignCfg1      = GemRead32(ctx, GEM_DCFG1);
    ctx->DesignCfg6      = GemRead32(ctx, GEM_DCFG6);
    ctx->DcacheLineBytes = Rp1EthQueryDcacheLineBytes();
    ctx->Use64BitDma     = ((ctx->DesignCfg6 & DCFG6_DAW64) != 0) ? TRUE : FALSE;
    ctx->SupportsHwLso   = ((ctx->DesignCfg6 & DCFG6_PBUF_LSO) != 0) ? TRUE : FALSE;
    ctx->IsrClearOnWrite = ((ctx->DesignCfg1 & DCFG1_IRQCOR) == 0) ? TRUE : FALSE;

    /* Default NDIS Advanced properties */
    ctx->SpeedDuplex         = 0UL;
    ctx->FlowControl         = 3UL;
    ctx->JumboPacket         = 1514UL;
    ctx->InterruptModeration = 1UL;
    ctx->RequestedRxRing     = RP1_ETH_DEFAULT_RING_SIZE;
    ctx->RequestedTxRing     = RP1_ETH_DEFAULT_RING_SIZE;
    ctx->TxCsumIPv4          = TRUE;
    ctx->TxCsumTcp           = TRUE;
    ctx->TxCsumUdp           = TRUE;
    ctx->TxHwCsumActive      = TRUE;
    ctx->TxLsoIPv4           = ctx->SupportsHwLso;
    ctx->TxLsoIPv6           = ctx->SupportsHwLso;
    ctx->TxLsoActive         = ctx->SupportsHwLso;
    ctx->RxCsumIPv4          = TRUE;
    ctx->RxCsumTcp           = TRUE;
    ctx->RxCsumUdp           = TRUE;
    ctx->RxHwCsumActive      = TRUE;
    ctx->TxMinFreeNeeded     = 1UL;
    ctx->PacketFilter        = NetPacketFilterFlagDirected |
                               NetPacketFilterFlagBroadcast |
                               NetPacketFilterFlagAllMulticast;
    ctx->McHash[0]           = 0xFFFFFFFFUL;
    ctx->McHash[1]           = 0xFFFFFFFFUL;

    /* Read factory OTP MAC and optional Registry Advanced settings */
    Rp1EthReadFactoryMac(ctx);
    NET_ADAPTER_LINK_LAYER_ADDRESS_INIT(&permAddr, 6, ctx->PermanentMac);
    NET_ADAPTER_LINK_LAYER_ADDRESS_INIT(&currAddr, 6, ctx->CurrentMac);

    if (NT_SUCCESS(NetAdapterOpenConfiguration(ctx->Adapter, WDF_NO_OBJECT_ATTRIBUTES, &netCfg))) {
        NET_ADAPTER_LINK_LAYER_ADDRESS overrideAddr;
        if (NT_SUCCESS(NetConfigurationQueryLinkLayerAddress(netCfg, &overrideAddr)) &&
            overrideAddr.Length == 6) {
            RtlCopyMemory(ctx->CurrentMac, overrideAddr.Address, 6);
            NET_ADAPTER_LINK_LAYER_ADDRESS_INIT(&currAddr, 6, ctx->CurrentMac);
        }

        UNICODE_STRING uSpeed, uFlow, uJumbo, uIntMod, uRxBufs, uTxBufs;
        ULONG regVal = 0;
        RtlInitUnicodeString(&uSpeed,  L"*SpeedDuplex");
        RtlInitUnicodeString(&uFlow,   L"*FlowControl");
        RtlInitUnicodeString(&uJumbo,  L"*JumboPacket");
        RtlInitUnicodeString(&uIntMod, L"*InterruptModeration");
        RtlInitUnicodeString(&uRxBufs, L"*ReceiveBuffers");
        RtlInitUnicodeString(&uTxBufs, L"*TransmitBuffers");

        if (NT_SUCCESS(NetConfigurationQueryUlong(netCfg, NET_CONFIGURATION_QUERY_ULONG_NO_FLAGS, &uSpeed, &regVal)) &&
            regVal <= 6UL && regVal != 5UL) {
            ctx->SpeedDuplex = regVal;
        }
        if (NT_SUCCESS(NetConfigurationQueryUlong(netCfg, NET_CONFIGURATION_QUERY_ULONG_NO_FLAGS, &uFlow, &regVal)) &&
            regVal <= 3UL) {
            ctx->FlowControl = regVal;
        }
        if (NT_SUCCESS(NetConfigurationQueryUlong(netCfg, NET_CONFIGURATION_QUERY_ULONG_NO_FLAGS, &uJumbo, &regVal))) {
            if (regVal >= 9000UL) {
                ctx->JumboPacket = 9014UL;
            } else if (regVal >= 4000UL) {
                ctx->JumboPacket = 4088UL;
            } else {
                ctx->JumboPacket = 1514UL;
            }
        }
        if (NT_SUCCESS(NetConfigurationQueryUlong(netCfg, NET_CONFIGURATION_QUERY_ULONG_NO_FLAGS, &uIntMod, &regVal))) {
            ctx->InterruptModeration = (regVal != 0UL) ? 1UL : 0UL;
        }
        if (NT_SUCCESS(NetConfigurationQueryUlong(netCfg, NET_CONFIGURATION_QUERY_ULONG_NO_FLAGS, &uRxBufs, &regVal))) {
            if (regVal >= 1024UL) {
                ctx->RequestedRxRing = 1024UL;
            } else if (regVal >= 512UL) {
                ctx->RequestedRxRing = 512UL;
            } else {
                ctx->RequestedRxRing = 256UL;
            }
        }
        if (NT_SUCCESS(NetConfigurationQueryUlong(netCfg, NET_CONFIGURATION_QUERY_ULONG_NO_FLAGS, &uTxBufs, &regVal))) {
            if (regVal >= 1024UL) {
                ctx->RequestedTxRing = 1024UL;
            } else if (regVal >= 512UL) {
                ctx->RequestedTxRing = 512UL;
            } else {
                ctx->RequestedTxRing = 256UL;
            }
        }

        NetConfigurationClose(netCfg);
    }

    ctx->MtuSize        = ctx->JumboPacket - 14UL;
    ctx->MaxFrameBytes  = ctx->JumboPacket + 4UL; /* Room for 802.1Q VLAN tag */
    if (ctx->JumboPacket > 4088UL) {
        ctx->PktBufSize = 9216UL;
        ctx->TxRingSize = RP1_ETH_JUMBO_RING_SIZE;
        ctx->RxRingSize = RP1_ETH_JUMBO_RING_SIZE;
    } else if (ctx->JumboPacket > 1514UL) {
        ctx->PktBufSize = 4160UL;
        ctx->TxRingSize = RP1_ETH_JUMBO_RING_SIZE;
        ctx->RxRingSize = RP1_ETH_JUMBO_RING_SIZE;
    } else {
        ctx->PktBufSize = 2048UL;
        ctx->TxRingSize = ctx->RequestedTxRing;
        ctx->RxRingSize = ctx->RequestedRxRing;
    }

    /*
     * Allocate contiguous non-cached DMA descriptor block (< 4 GB for 32-bit Q tie-offs)
     * plus cached TX/RX DMA packet rings (with graceful 1024 -> 512 -> 256 fallback).
     */
    ctx->DescVirt = (PRP1_ETH_DESC_BLOCK)Rp1EthAllocNonCachedDma(
        sizeof(RP1_ETH_DESC_BLOCK), FALSE, &ctx->DescPhys);

    while (ctx->TxRingSize >= 256UL) {
        ctx->TxBufsAllocLen = (SIZE_T)ctx->TxRingSize * ctx->PktBufSize;
        ctx->TxBufsVirt = (PUCHAR)Rp1EthAllocCachedDma(
            ctx->TxBufsAllocLen, ctx->Use64BitDma, ctx->DcacheLineBytes, &ctx->TxBufsPhys);
        if (ctx->TxBufsVirt != NULL || ctx->TxRingSize == 256UL) {
            break;
        }
        ctx->TxRingSize >>= 1;
    }

    while (ctx->RxRingSize >= 256UL) {
        ctx->RxBufsAllocLen = (SIZE_T)ctx->RxRingSize * ctx->PktBufSize;
        ctx->RxBufsVirt = (PUCHAR)Rp1EthAllocCachedDma(
            ctx->RxBufsAllocLen, ctx->Use64BitDma, ctx->DcacheLineBytes, &ctx->RxBufsPhys);
        if (ctx->RxBufsVirt != NULL || ctx->RxRingSize == 256UL) {
            break;
        }
        ctx->RxRingSize >>= 1;
    }

    if (ctx->DescVirt == NULL || ctx->TxBufsVirt == NULL || ctx->RxBufsVirt == NULL) {
        Rp1EthFreeDmaBuffers(ctx);
        MmUnmapIoSpace(ctx->GemVirt, ctx->GemLen);
        ctx->GemVirt = NULL;
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    /* Configure NetAdapterCx 2.1 capabilities, hardware offloads & start adapter */
    if (!ctx->AdapterCapsSet) {
        NET_ADAPTER_LINK_LAYER_CAPABILITIES_INIT(&linkCaps, 1000000000ULL, 1000000000ULL);
        NetAdapterSetLinkLayerCapabilities(ctx->Adapter, &linkCaps);
        NetAdapterSetPermanentLinkLayerAddress(ctx->Adapter, &permAddr);

        NET_ADAPTER_RECEIVE_FILTER_CAPABILITIES_INIT(&filterCaps, Rp1EthEvtSetReceiveFilter);
        filterCaps.SupportedPacketFilters =
            NetPacketFilterFlagDirected |
            NetPacketFilterFlagMulticast |
            NetPacketFilterFlagAllMulticast |
            NetPacketFilterFlagBroadcast |
            NetPacketFilterFlagPromiscuous;
        filterCaps.MaximumMulticastAddresses = 64UL;
        NetAdapterSetReceiveFilterCapabilities(ctx->Adapter, &filterCaps);

        NET_ADAPTER_TX_CAPABILITIES_INIT(&txCaps, 1UL);
        txCaps.FragmentRingNumberOfElementsHint = ctx->TxRingSize;
        NET_ADAPTER_RX_CAPABILITIES_INIT_SYSTEM_MANAGED(&rxCaps, ctx->PktBufSize, 1UL);
        rxCaps.FragmentRingNumberOfElementsHint = ctx->RxRingSize;
        NetAdapterSetDataPathCapabilities(ctx->Adapter, &txCaps, &rxCaps);

        NET_ADAPTER_OFFLOAD_TX_CHECKSUM_CAPABILITIES_INIT(
            &txCsumCaps,
            NetAdapterOffloadLayer3FlagIPv4NoOptions |
            NetAdapterOffloadLayer3FlagIPv4WithOptions |
            NetAdapterOffloadLayer3FlagIPv6NoExtensions |
            NetAdapterOffloadLayer3FlagIPv6WithExtensions,
            Rp1EthEvtOffloadSetTxChecksum
        );
        txCsumCaps.Layer4Flags =
            NetAdapterOffloadLayer4FlagTcpNoOptions |
            NetAdapterOffloadLayer4FlagTcpWithOptions |
            NetAdapterOffloadLayer4FlagUdp;
        txCsumCaps.Layer3HeaderOffsetLimit = 127;
        txCsumCaps.Layer4HeaderOffsetLimit = 255;
        NetAdapterOffloadSetTxChecksumCapabilities(ctx->Adapter, &txCsumCaps);

        NET_ADAPTER_OFFLOAD_RX_CHECKSUM_CAPABILITIES_INIT(&rxCsumCaps, Rp1EthEvtOffloadSetRxChecksum);
        NetAdapterOffloadSetRxChecksumCapabilities(ctx->Adapter, &rxCsumCaps);

        if (ctx->SupportsHwLso) {
            NET_ADAPTER_OFFLOAD_GSO_CAPABILITIES_INIT(
                &gsoCaps,
                NetAdapterOffloadLayer3FlagIPv4NoOptions |
                NetAdapterOffloadLayer3FlagIPv4WithOptions |
                NetAdapterOffloadLayer3FlagIPv6NoExtensions,
                NetAdapterOffloadLayer4FlagTcpNoOptions |
                NetAdapterOffloadLayer4FlagTcpWithOptions,
                RP1_ETH_MAX_GSO_SIZE,
                2,
                Rp1EthEvtOffloadSetGso
            );
            gsoCaps.Layer4HeaderOffsetLimit = 255;
            NetAdapterOffloadSetGsoCapabilities(ctx->Adapter, &gsoCaps);
        }
        ctx->AdapterCapsSet = TRUE;
    }

    NetAdapterSetLinkLayerMtuSize(ctx->Adapter, ctx->MtuSize);
    NetAdapterSetCurrentLinkLayerAddress(ctx->Adapter, &currAddr);

    NET_ADAPTER_LINK_STATE_INIT_DISCONNECTED(&initLink);
    NetAdapterSetLinkState(ctx->Adapter, &initLink);

    status = NetAdapterStart(ctx->Adapter);
    if (!NT_SUCCESS(status)) {
        Rp1EthFreeDmaBuffers(ctx);
        MmUnmapIoSpace(ctx->GemVirt, ctx->GemLen);
        ctx->GemVirt = NULL;
        return status;
    }

    Rp1EthCreateControlDevice(ctx);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Rp1EthEvtReleaseHardware(
    WDFDEVICE Device,
    WDFCMRESLIST ResourcesTranslated
)
{
    UNREFERENCED_PARAMETER(ResourcesTranslated);
    PRP1_ETH_ADAPTER_CTX ctx = Rp1EthGetDeviceCtx(Device);

    if (ctx->ControlDevice != NULL) {
        if (ctx->ControlQueue != NULL) {
            WdfIoQueuePurgeSynchronously(ctx->ControlQueue);
            ctx->ControlQueue = NULL;
        }
        Rp1EthGetCtlCtx(ctx->ControlDevice)->AdapterCtx = NULL;
        WdfObjectDelete(ctx->ControlDevice);
        ctx->ControlDevice = NULL;
    }

    if (ctx->Adapter != NULL) {
        NetAdapterStop(ctx->Adapter);
    }

    Rp1EthCloseDependencies(ctx);

    Rp1EthFreeDmaBuffers(ctx);

    if (ctx->GemVirt != NULL) {
        MmUnmapIoSpace(ctx->GemVirt, ctx->GemLen);
        ctx->GemVirt = NULL;
    }

    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Rp1EthEvtD0Entry(
    WDFDEVICE Device,
    WDF_POWER_DEVICE_STATE PreviousState
)
{
    UNREFERENCED_PARAMETER(PreviousState);
    PRP1_ETH_ADAPTER_CTX ctx = Rp1EthGetDeviceCtx(Device);
    PDRIVER_OBJECT drvObj = WdfDriverWdmGetDriverObject(WdfDeviceGetDriver(Device));

    WdfWaitLockAcquire(ctx->StateLock, NULL);
    ctx->InD0      = TRUE;
    InterlockedExchange(&ctx->HwActive, 0);
    ctx->LinkUp    = FALSE;
    ctx->SpeedMbps = 0UL;
    Rp1EthTryBringUpLocked(ctx);
    WdfWaitLockRelease(ctx->StateLock);

    if (ctx->CoreNotifyEntry == NULL) {
        (VOID)IoRegisterPlugPlayNotification(
            EventCategoryDeviceInterfaceChange,
            PNPNOTIFY_DEVICE_INTERFACE_INCLUDE_EXISTING_INTERFACES,
            (PVOID)&GUID_DEVINTERFACE_RP1_CORE,
            drvObj,
            Rp1EthDepInterfaceNotification,
            ctx,
            &ctx->CoreNotifyEntry
        );
    }
    if (ctx->ClkNotifyEntry == NULL) {
        (VOID)IoRegisterPlugPlayNotification(
            EventCategoryDeviceInterfaceChange,
            PNPNOTIFY_DEVICE_INTERFACE_INCLUDE_EXISTING_INTERFACES,
            (PVOID)&GUID_DEVINTERFACE_RP1_CLK,
            drvObj,
            Rp1EthDepInterfaceNotification,
            ctx,
            &ctx->ClkNotifyEntry
        );
    }
    if (ctx->GpioNotifyEntry == NULL) {
        (VOID)IoRegisterPlugPlayNotification(
            EventCategoryDeviceInterfaceChange,
            PNPNOTIFY_DEVICE_INTERFACE_INCLUDE_EXISTING_INTERFACES,
            (PVOID)&GUID_DEVINTERFACE_RP1_GPIO,
            drvObj,
            Rp1EthDepInterfaceNotification,
            ctx,
            &ctx->GpioNotifyEntry
        );
    }

    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Rp1EthEvtD0Exit(
    WDFDEVICE Device,
    WDF_POWER_DEVICE_STATE TargetState
)
{
    UNREFERENCED_PARAMETER(TargetState);
    PRP1_ETH_ADAPTER_CTX ctx = Rp1EthGetDeviceCtx(Device);
    BOOLEAN wasLinkUp;
    KIRQL oldTx;

    WdfTimerStop(ctx->LinkTimer, TRUE);

    WdfWaitLockAcquire(ctx->StateLock, NULL);
    ctx->InD0 = FALSE;

    /*
     * Synchronize against shared GSIV 261 (RP1 PCIe2 INTA# shared with USB XHCI)
     * so no ISR touches GEM MMIO once HwActive is cleared.
     */
    if (ctx->Interrupt != NULL) {
        WdfInterruptAcquireLock(ctx->Interrupt);
        InterlockedExchange(&ctx->HwActive, 0);
        if (ctx->GemVirt != NULL) {
            GemWrite32(ctx, GEM_IDR, 0xFFFFFFFFUL);
        }
        WdfInterruptReleaseLock(ctx->Interrupt);
    } else {
        InterlockedExchange(&ctx->HwActive, 0);
    }

    KeAcquireSpinLock(&ctx->TxLock, &oldTx);
    KeAcquireSpinLockAtDpcLevel(&ctx->RxLock);
    wasLinkUp      = ctx->LinkUp;
    ctx->LinkUp    = FALSE;
    ctx->SpeedMbps = 0UL;
    if (ctx->GemVirt != NULL) {
        Rp1EthHaltMacLocked(ctx);
        ctx->ShadowNcr = 0UL;
        GemWrite32(ctx, GEM_NCR, 0UL);
    }
    KeReleaseSpinLockFromDpcLevel(&ctx->RxLock);
    KeReleaseSpinLock(&ctx->TxLock, oldTx);

    if (ctx->HasCoreIf) {
        ctx->CoreIf.EnableInterrupt(ctx->CoreIf.InterfaceHeader.Context, RP1_ETH_LOCAL_IRQ_VEC, FALSE, FALSE);
    }
    WdfWaitLockRelease(ctx->StateLock);

    if (wasLinkUp && ctx->Adapter != NULL) {
        NET_ADAPTER_LINK_STATE discState;
        NET_ADAPTER_LINK_STATE_INIT_DISCONNECTED(&discState);
        NetAdapterSetLinkState(ctx->Adapter, &discState);
    }

    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Rp1EthEvtDeviceAdd(
    WDFDRIVER Driver,
    PWDFDEVICE_INIT DeviceInit
)
{
    UNREFERENCED_PARAMETER(Driver);

    NTSTATUS status;
    WDF_PNPPOWER_EVENT_CALLBACKS pnpCallbacks;
    WDF_OBJECT_ATTRIBUTES devAttrs, adapterAttrs, timerAttrs;
    WDFDEVICE device;
    PRP1_ETH_ADAPTER_CTX ctx;
    NETADAPTER_INIT *adapterInit;
    NET_ADAPTER_DATAPATH_CALLBACKS dpCallbacks;
    WDF_TIMER_CONFIG timerCfg;
    WDF_INTERRUPT_CONFIG irqCfg;

    status = NetDeviceInitConfig(DeviceInit);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnpCallbacks);
    pnpCallbacks.EvtDevicePrepareHardware = Rp1EthEvtPrepareHardware;
    pnpCallbacks.EvtDeviceReleaseHardware = Rp1EthEvtReleaseHardware;
    pnpCallbacks.EvtDeviceD0Entry         = Rp1EthEvtD0Entry;
    pnpCallbacks.EvtDeviceD0Exit          = Rp1EthEvtD0Exit;
    WdfDeviceInitSetPnpPowerEventCallbacks(DeviceInit, &pnpCallbacks);

    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&devAttrs, RP1_ETH_ADAPTER_CTX);
    status = WdfDeviceCreate(&DeviceInit, &devAttrs, &device);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    ctx = Rp1EthGetDeviceCtx(device);
    RtlZeroMemory(ctx, sizeof(*ctx));
    ctx->Device = device;
    KeInitializeSpinLock(&ctx->TxLock);
    KeInitializeSpinLock(&ctx->RxLock);
    {
        WDF_OBJECT_ATTRIBUTES lockAttrs;
        WDF_OBJECT_ATTRIBUTES_INIT(&lockAttrs);
        lockAttrs.ParentObject = device;
        status = WdfWaitLockCreate(&lockAttrs, &ctx->MdioLock);
        if (!NT_SUCCESS(status)) {
            return status;
        }
        status = WdfWaitLockCreate(&lockAttrs, &ctx->StateLock);
        if (!NT_SUCCESS(status)) {
            return status;
        }
    }

    WDF_TIMER_CONFIG_INIT(&timerCfg, Rp1EthEvtLinkTimer);
    WDF_OBJECT_ATTRIBUTES_INIT(&timerAttrs);
    timerAttrs.ParentObject   = device;
    timerAttrs.ExecutionLevel = WdfExecutionLevelPassive;
    status = WdfTimerCreate(&timerCfg, &timerAttrs, &ctx->LinkTimer);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    /*
     * Create WDFINTERRUPT once in EvtDeviceAdd so KMDF automatically binds/unbinds
     * the single _CRS interrupt across PnP resource rebalance cycles.
     */
    WDF_INTERRUPT_CONFIG_INIT(&irqCfg, Rp1EthEvtInterruptIsr, Rp1EthEvtInterruptDpc);
    status = WdfInterruptCreate(device, &irqCfg, WDF_NO_OBJECT_ATTRIBUTES, &ctx->Interrupt);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    adapterInit = NetAdapterInitAllocate(device);
    if (adapterInit == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    NET_ADAPTER_DATAPATH_CALLBACKS_INIT(&dpCallbacks, Rp1EthEvtCreateTxQueue, Rp1EthEvtCreateRxQueue);
    NetAdapterInitSetDatapathCallbacks(adapterInit, &dpCallbacks);

    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&adapterAttrs, PRP1_ETH_ADAPTER_CTX);
    status = NetAdapterCreate(adapterInit, &adapterAttrs, &ctx->Adapter);
    NetAdapterInitFree(adapterInit);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    *Rp1EthGetAdapterPtr(ctx->Adapter) = ctx;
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
    WDF_DRIVER_CONFIG_INIT(&config, Rp1EthEvtDeviceAdd);
    return WdfDriverCreate(DriverObject, RegistryPath, WDF_NO_OBJECT_ATTRIBUTES, &config, WDF_NO_HANDLE);
}
