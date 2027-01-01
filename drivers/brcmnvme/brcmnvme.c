/*++

Copyright (c) 2026 RasPutWin Project. All rights reserved.
SPDX-License-Identifier: BSD-2-Clause-Patent

Module Name:

    brcmnvme.c

Abstract:

    ARM64 Non-Cache-Coherent NVM Express (NVMe 1.4+) StorPort Miniport Driver
    for Raspberry Pi 5 (Broadcom BCM2712 PCIe1 Root Complex, ACPI _CCA = 0,
    Legacy Line-Based INTx GSI 251).

    Why this driver exists:
      1. BCM2712 PCIe1 DMA is NOT hardware cache-coherent with Cortex-A76 caches
         (_CCA = 0). Microsoft's inbox stornvme.sys allocates Submission Queues,
         Completion Queues, and PRP lists as MmCached without CPU data-cache
         clean/invalidate operations, causing every I/O command after Identify
         to read/write stale cache lines and time out (30s reset loops during
         Windows boot spinner and disk formatting).
      2. In crash-dump / hibernation mode, unaligned or dc-zva operations on
         uncached memory fault on ARM64 (Alignment Fault). All driver tracking
         state here lives in normal cached DeviceExtension memory while all
         NVMe queues, PRP lists, and DMA data buffers reside in 4 KB-aligned
         MmNonCached memory accessed exclusively via strictly aligned volatile
         loads/stores + explicit ARM64 DSB SY barriers.
      3. BCM2712 ACPI PCIe1 uses legacy level-triggered INTx (GSI 251) rather
         than MSI-X. This driver enables hardware NVMe Interrupt Coalescing,
         masks INTMS immediately in HwInterrupt to deassert INTx, drains
         completions in a bounded DPC slice (preventing DPC_WATCHDOG_VIOLATION
         under heavy NVMe load), and recovers from missed CQ doorbells.

--*/

#include <ntddk.h>
#include <storport.h>
#include <srbhelper.h>
#include <ntddscsi.h>
#include <ntddstor.h>
#include <intrin.h>
#include "brcmnvme_ioctl.h"

//
// Architecture barrier & ARM64 Generic Timer (CNTPCT_EL0 / CNTFRQ_EL0) helpers
//
#if defined(_M_ARM64) || defined(_ARM64_)
#define BRCMNVME_DSB_SY()   __dsb(_ARM64_BARRIER_SY)
#define BRCMNVME_DSB_OSH()  __dsb(_ARM64_BARRIER_OSH)
#define BRCMNVME_DMB_SY()   __dmb(_ARM64_BARRIER_SY)
#define BRCMNVME_DMB_OSH()  __dmb(_ARM64_BARRIER_OSH)

static FORCEINLINE ULONG64
BrcmNvmeReadCntpct(VOID)
{
    return (ULONG64)_ReadStatusReg(ARM64_SYSREG(3, 3, 14, 0, 1));
}

static FORCEINLINE ULONG64
BrcmNvmeReadCntfrq(VOID)
{
    return (ULONG64)_ReadStatusReg(ARM64_SYSREG(3, 3, 14, 0, 0));
}

static FORCEINLINE ULONG
BrcmNvmeQueryDcacheLineBytes(VOID)
{
    ULONG64 ctr = (ULONG64)_ReadStatusReg(ARM64_SYSREG(3, 3, 0, 0, 1));
    ULONG dmin = (ULONG)((ctr >> 16) & 0xFU);
    return (dmin <= 8U) ? (4U << dmin) : 64U;
}

static FORCEINLINE VOID
BrcmNvmeCleanCacheLines(
    _In_opt_ const VOID *Va,
    _In_ ULONG Bytes,
    _In_ ULONG LineBytes
    )
{
    if (Va == NULL || Bytes == 0) {
        return;
    }
    ULONG line = (LineBytes >= 16U) ? LineBytes : 64U;
    ULONG_PTR start = ((ULONG_PTR)Va) & ~((ULONG_PTR)line - 1U);
    ULONG_PTR end   = ((ULONG_PTR)Va) + (ULONG_PTR)Bytes;
    BRCMNVME_DMB_OSH();
    for (ULONG_PTR addr = start; addr < end; addr += line) {
        (VOID)__sys(ARM64_SYSINSTR(1, 3, 7, 10, 1), (__int64)addr); // DC CVAC
    }
    BRCMNVME_DSB_OSH();
}

static FORCEINLINE VOID
BrcmNvmeInvalidateCacheLines(
    _In_opt_ const VOID *Va,
    _In_ ULONG Bytes,
    _In_ ULONG LineBytes
    )
{
    if (Va == NULL || Bytes == 0) {
        return;
    }
    ULONG line = (LineBytes >= 16U) ? LineBytes : 64U;
    ULONG_PTR start = ((ULONG_PTR)Va) & ~((ULONG_PTR)line - 1U);
    ULONG_PTR end   = ((ULONG_PTR)Va) + (ULONG_PTR)Bytes;
    BRCMNVME_DMB_OSH();
    for (ULONG_PTR addr = start; addr < end; addr += line) {
        (VOID)__sys(ARM64_SYSINSTR(1, 0, 7, 6, 1), (__int64)addr); // DC IVAC
    }
    BRCMNVME_DSB_OSH();
}

static FORCEINLINE VOID
BrcmNvmeCleanInvalidateCacheLines(
    _In_opt_ const VOID *Va,
    _In_ ULONG Bytes,
    _In_ ULONG LineBytes
    )
{
    if (Va == NULL || Bytes == 0) {
        return;
    }
    ULONG line = (LineBytes >= 16U) ? LineBytes : 64U;
    ULONG_PTR start = ((ULONG_PTR)Va) & ~((ULONG_PTR)line - 1U);
    ULONG_PTR end   = ((ULONG_PTR)Va) + (ULONG_PTR)Bytes;
    BRCMNVME_DMB_OSH();
    for (ULONG_PTR addr = start; addr < end; addr += line) {
        (VOID)__sys(ARM64_SYSINSTR(1, 3, 7, 14, 1), (__int64)addr); // DC CIVAC
    }
    BRCMNVME_DSB_OSH();
}
#else
#define BRCMNVME_DSB_SY()   MemoryBarrier()
#define BRCMNVME_DSB_OSH()  MemoryBarrier()
#define BRCMNVME_DMB_SY()   MemoryBarrier()
#define BRCMNVME_DMB_OSH()  MemoryBarrier()

static FORCEINLINE ULONG64
BrcmNvmeReadCntpct(VOID)
{
    return 0ULL;
}

static FORCEINLINE ULONG64
BrcmNvmeReadCntfrq(VOID)
{
    return 54000000ULL;
}

static FORCEINLINE ULONG
BrcmNvmeQueryDcacheLineBytes(VOID)
{
    return 64U;
}

static FORCEINLINE VOID
BrcmNvmeCleanCacheLines(
    _In_opt_ const VOID *Va,
    _In_ ULONG Bytes,
    _In_ ULONG LineBytes
    )
{
    UNREFERENCED_PARAMETER(Va);
    UNREFERENCED_PARAMETER(Bytes);
    UNREFERENCED_PARAMETER(LineBytes);
    MemoryBarrier();
}

static FORCEINLINE VOID
BrcmNvmeInvalidateCacheLines(
    _In_opt_ const VOID *Va,
    _In_ ULONG Bytes,
    _In_ ULONG LineBytes
    )
{
    UNREFERENCED_PARAMETER(Va);
    UNREFERENCED_PARAMETER(Bytes);
    UNREFERENCED_PARAMETER(LineBytes);
    MemoryBarrier();
}

static FORCEINLINE VOID
BrcmNvmeCleanInvalidateCacheLines(
    _In_opt_ const VOID *Va,
    _In_ ULONG Bytes,
    _In_ ULONG LineBytes
    )
{
    UNREFERENCED_PARAMETER(Va);
    UNREFERENCED_PARAMETER(Bytes);
    UNREFERENCED_PARAMETER(LineBytes);
    MemoryBarrier();
}
#endif

static FORCEINLINE VOID
BrcmNvmeUpdateMaxUs(
    _Inout_ volatile LONG *MaxUsField,
    _In_ ULONG64 StartTicks,
    _In_ ULONG64 FreqHz
    )
{
    ULONG64 endTicks = BrcmNvmeReadCntpct();
    if (endTicks <= StartTicks || FreqHz == 0ULL) {
        return;
    }

    ULONG64 deltaUs64 = ((endTicks - StartTicks) * 1000000ULL) / FreqHz;
    LONG deltaUs = (deltaUs64 > 0x7FFFFFFFULL) ? 0x7FFFFFFFL : (LONG)deltaUs64;
    LONG prev = InterlockedCompareExchange(MaxUsField, 0, 0);
    while (deltaUs > prev) {
        LONG actual = InterlockedCompareExchange(MaxUsField, deltaUs, prev);
        if (actual == prev) {
            break;
        }
        prev = actual;
    }
}

//
// Driver sizing constants
//
#define BRCMNVME_PAGE_SIZE              4096U
#define BRCMNVME_PAGE_MASK              (BRCMNVME_PAGE_SIZE - 1U)
#define BRCMNVME_PAGE_SHIFT             12U

#define BRCMNVME_ADMIN_QUEUE_DEPTH      16U     // 16 * 64B = 1 KB ASQ, 16 * 16B = 256B ACQ
#define BRCMNVME_NORMAL_IO_QUEUE_DEPTH  128U    // Up to 128 entries per queue (8 KB IOSQ, 4 KB IOCQ; clamped to CAP.MQES+1)
#define BRCMNVME_DUMP_IO_QUEUE_DEPTH    8U

#define BRCMNVME_MAX_IO_QUEUES          4U      // 4 per-core NVMe I/O SQ/CQ pairs on Pi 5 Cortex-A76
#define BRCMNVME_NORMAL_SLOTS           128U    // 4 queues x 32 slots = 128 concurrent DMA bounce slots
#define BRCMNVME_FALLBACK_SLOTS         64U     // Fallback slot count if 128-slot alloc is constrained
#define BRCMNVME_DUMP_SLOTS             1U

#define BRCMNVME_NORMAL_MAX_XFER        (256U * 1024U)  // 256 KB per SRB (128 slots = 32 MB MmCached pool)
#define BRCMNVME_FALLBACK_MAX_XFER      (128U * 1024U)  // Graceful fallback if 256 KB contiguous alloc fails
#define BRCMNVME_DUMP_MAX_XFER          (32U * 1024U)   // 32 KB per SRB in crashdump mode (<64KB uncached pool)

#define BRCMNVME_DPC_MAX_COMPLETIONS    16U             // Up to 16 CQEs per DPC slice (strictly <= 16 invariant)
#define BRCMNVME_DPC_BUDGET_US          12U             // Cooperative slice budget (< 35 us, keeps MAX_DPC_US < 50-150 us)
#define BRCMNVME_DPC_COMPLETE_GUARD_US  10U             // Defer RequestComplete to fresh slice only after heavy multi-chunk copy
#define BRCMNVME_DPC_COPY_CHUNK         (8U * 1024U)    // 8 KB progressive read copy chunk (~2.2 us on Pi 5 Cortex-A76)
#define BRCMNVME_DPC_FALLBACK_YIELDS    512U            // Fallback yield cap only if QueryDpcWatchdogInformation unavailable
#define BRCMNVME_HMB_MAX_DESCS          32U             // Up to 32 contiguous 2 MB HMB descriptors (64 MB max)
#define BRCMNVME_HMB_MAX_PAGES          16384U          // 16,384 x 4 KB = 64 MB HMB cap (matches Samsung PM991a HMPRE)
#define BRCMNVME_HMB_CHUNK_PAGES        512U            // 512 x 4 KB = 2 MB per contiguous HMB chunk
#define BRCMNVME_WATCHDOG_US            50000U          // 50 ms (20 Hz) failsafe timer for missed INTx
#define BRCMNVME_RESET_TICK_US          1000ULL         // 1 ms non-blocking async reset timer step
#define BRCMNVME_SMART_REFRESH_TICKS    1200U           // 1200 x 50 ms = 60 s periodic Admin SMART refresh
#define BRCMNVME_SMART_TIMEOUT_TICKS    100U            // 100 x 50 ms = 5 s Admin SMART failsafe timeout

//
// Control uncached block layout (normal mode: 152 pages = 608 KB MmNonCached):
//   Page   0       : ASQ (4 KB)
//   Page   1       : ACQ (4 KB)
//   Page   2       : Admin scratch buffer (4 KB, Identify / GetLogPage)
//   Pages  3..10   : 4 x IOSQ (4 * 8 KB = 32 KB, each holds up to 128 * 64B SQEs)
//   Pages 11..14   : 4 x IOCQ (4 * 4 KB = 16 KB, each holds up to 256 * 16B CQEs)
//   Pages 15..142  : Per-slot PRP list pages (128 * 4 KB = 512 KB)
//   Page  143      : DumpMode self-test PRP list page (4 KB MmNonCached)
//   Pages 144..151 : DumpMode self-test data buffer (32 KB MmNonCached)
//
#define BRCMNVME_DUMP_TEST_DATA_PAGES   (BRCMNVME_DUMP_MAX_XFER / BRCMNVME_PAGE_SIZE)
#define BRCMNVME_IOSQ_PAGES_PER_QUEUE   2U
#define BRCMNVME_IOCQ_PAGES_PER_QUEUE   1U
#define BRCMNVME_CTRL_QUEUE_BASE_PAGE   3U
#define BRCMNVME_CTRL_IOCQ_BASE_PAGE    (BRCMNVME_CTRL_QUEUE_BASE_PAGE + (BRCMNVME_MAX_IO_QUEUES * BRCMNVME_IOSQ_PAGES_PER_QUEUE))
#define BRCMNVME_CTRL_PRP_BASE_PAGE     (BRCMNVME_CTRL_IOCQ_BASE_PAGE + (BRCMNVME_MAX_IO_QUEUES * BRCMNVME_IOCQ_PAGES_PER_QUEUE))
#define BRCMNVME_CTRL_PAGES_NORMAL      (BRCMNVME_CTRL_PRP_BASE_PAGE + BRCMNVME_NORMAL_SLOTS + 1U + BRCMNVME_DUMP_TEST_DATA_PAGES)
#define BRCMNVME_CTRL_BYTES_NORMAL      (BRCMNVME_CTRL_PAGES_NORMAL * BRCMNVME_PAGE_SIZE)

//
// Dump mode single uncached extension layout (15 pages = 60 KB, strictly < 64 KB crashdump limit):
//   Pages 0..4  : ASQ, ACQ, IOSQ, IOCQ, AdminBuf (20 KB)
//   Page  5     : Slot 0 PRP list page (4 KB)
//   Pages 6..13 : Slot 0 Data buffer (32 KB)
//   Page  14    : Alignment slack (4 KB; worst-case 16-byte alignment consumes 4,080 B)
//
#define BRCMNVME_DUMP_UNCACHED_BYTES    (15U * BRCMNVME_PAGE_SIZE)

C_ASSERT(BRCMNVME_DUMP_UNCACHED_BYTES < 65536U);
C_ASSERT((6U + (BRCMNVME_DUMP_MAX_XFER / BRCMNVME_PAGE_SIZE)) * BRCMNVME_PAGE_SIZE +
         (BRCMNVME_PAGE_SIZE - 16U) <= BRCMNVME_DUMP_UNCACHED_BYTES);

//
// PCI Configuration offsets & bits
//
#define BRCMNVME_PCI_COMMAND_OFFSET     0x04U
#define BRCMNVME_PCI_CMD_MEM_SPACE      0x0002U
#define BRCMNVME_PCI_CMD_BUS_MASTER     0x0004U
#define BRCMNVME_PCI_CMD_INTX_DISABLE   0x0400U

//
// NVMe Controller Register Offsets (MMIO BAR0)
//
#define NVME_REG_CAP_LO                 0x0000U
#define NVME_REG_CAP_HI                 0x0004U
#define NVME_REG_INTMS                  0x000CU
#define NVME_REG_INTMC                  0x0010U
#define NVME_REG_CC                     0x0014U
#define NVME_REG_CSTS                   0x001CU
#define NVME_REG_AQA                    0x0024U
#define NVME_REG_ASQ_LO                 0x0028U
#define NVME_REG_ASQ_HI                 0x002CU
#define NVME_REG_ACQ_LO                 0x0030U
#define NVME_REG_ACQ_HI                 0x0034U
#define NVME_REG_DBS_BASE               0x1000U

//
// NVMe CC / CSTS bits
//
#define NVME_CC_EN                      (1U << 0)
#define NVME_CC_CSS_NVM                 (0U << 4)
#define NVME_CC_MPS_4K                  (0U << 7)
#define NVME_CC_AMS_RR                  (0U << 11)
#define NVME_CC_SHN_NONE                (0U << 14)
#define NVME_CC_SHN_NORMAL              (1U << 14)
#define NVME_CC_SHN_MASK                (3U << 14)
#define NVME_CC_IOSQES_64B              (6U << 16)
#define NVME_CC_IOCQES_16B              (4U << 20)

#define NVME_CSTS_RDY                   (1U << 0)
#define NVME_CSTS_CFS                   (1U << 1)
#define NVME_CSTS_SHST_MASK             (3U << 2)
#define NVME_CSTS_SHST_COMPLETE         (2U << 2)

//
// NVMe Admin & NVM Opcodes
//
#define NVME_ADMIN_CREATE_SQ            0x01U
#define NVME_ADMIN_GET_LOG_PAGE         0x02U
#define NVME_ADMIN_CREATE_CQ            0x05U
#define NVME_ADMIN_IDENTIFY             0x06U
#define NVME_ADMIN_SET_FEATURES         0x09U

#define NVME_OPC_FLUSH                  0x00U
#define NVME_OPC_WRITE                  0x01U
#define NVME_OPC_READ                   0x02U
#define NVME_OPC_DSM                    0x09U

//
// NVMe Feature IDs
//
#define NVME_FEAT_POWER_MGMT            0x02U
#define NVME_FEAT_TEMP_THRESHOLD        0x04U
#define NVME_FEAT_VOLATILE_WRITE_CACHE  0x06U
#define NVME_FEAT_NUM_QUEUES            0x07U
#define NVME_FEAT_APST                  0x0CU
#define NVME_FEAT_HOST_MEM_BUF          0x0DU

#ifndef FIRMWARE_STATUS_SUCCESS
#define FIRMWARE_STATUS_SUCCESS                 0x00UL
#define FIRMWARE_STATUS_ERROR                   0x01UL
#define FIRMWARE_STATUS_ILLEGAL_REQUEST         0x02UL
#define FIRMWARE_STATUS_INVALID_PARAMETER       0x03UL
#endif

//
// Extra SCSI opcodes/constants if not defined in storport.h
//
#ifndef SCSIOP_LOG_SENSE
#define SCSIOP_LOG_SENSE                0x4DU
#endif
#ifndef SCSIOP_REPORT_LUNS
#define SCSIOP_REPORT_LUNS              0xA0U
#endif
#ifndef SCSIOP_SERVICE_ACTION_IN16
#define SCSIOP_SERVICE_ACTION_IN16      0x9EU
#endif
#ifndef SERVICE_ACTION_READ_CAPACITY16
#define SERVICE_ACTION_READ_CAPACITY16  0x10U
#endif
#ifndef SERVICE_ACTION_GET_LBA_STATUS
#define SERVICE_ACTION_GET_LBA_STATUS   0x12U
#endif
#ifndef SCSIOP_READ16
#define SCSIOP_READ16                   0x88U
#endif
#ifndef SCSIOP_WRITE16
#define SCSIOP_WRITE16                  0x8AU
#endif
#ifndef SCSIOP_VERIFY16
#define SCSIOP_VERIFY16                 0x8FU
#endif
#ifndef SCSIOP_SYNCHRONIZE_CACHE16
#define SCSIOP_SYNCHRONIZE_CACHE16      0x91U
#endif
#ifndef SCSIOP_UNMAP
#define SCSIOP_UNMAP                    0x42U
#endif

typedef struct _BRCMNVME_SQE {
    UCHAR   Opcode;
    UCHAR   Flags;
    USHORT  CommandId;
    ULONG   Nsid;
    ULONG   Reserved0[2];
    ULONG64 Mptr;
    ULONG64 Prp1;
    ULONG64 Prp2;
    ULONG   Cdw10;
    ULONG   Cdw11;
    ULONG   Cdw12;
    ULONG   Cdw13;
    ULONG   Cdw14;
    ULONG   Cdw15;
} BRCMNVME_SQE, *PBRCMNVME_SQE;
C_ASSERT(sizeof(BRCMNVME_SQE) == 64);

typedef struct _BRCMNVME_CQE {
    ULONG   Dw0;
    ULONG   Dw1;
    USHORT  SqHead;
    USHORT  SqId;
    USHORT  CommandId;
    USHORT  StatusPhase;    // Bit 0 = Phase Tag, Bits 15:1 = Status Field
} BRCMNVME_CQE, *PBRCMNVME_CQE;
C_ASSERT(sizeof(BRCMNVME_CQE) == 16);

typedef struct _BRCMNVME_DSM_RANGE {
    ULONG   ContextAttributes;
    ULONG   LengthInLogicalBlocks;
    ULONG64 StartingLba;
} BRCMNVME_DSM_RANGE, *PBRCMNVME_DSM_RANGE;
C_ASSERT(sizeof(BRCMNVME_DSM_RANGE) == 16);

typedef struct _BRCMNVME_HMB_DESC {
    ULONG64 Badd;           // 4 KB-aligned physical address (bits 11:0 == 0)
    ULONG   Bsize;          // Size in 4 KB memory pages
    ULONG   Reserved;       // Must be 0
} BRCMNVME_HMB_DESC, *PBRCMNVME_HMB_DESC;
C_ASSERT(sizeof(BRCMNVME_HMB_DESC) == 16);

typedef struct _BRCMNVME_LBAF {
    USHORT  Ms;
    UCHAR   Lbads;
    UCHAR   Rp;
} BRCMNVME_LBAF;
C_ASSERT(sizeof(BRCMNVME_LBAF) == 4);

typedef enum _BRCMNVME_XFER_DIR {
    BrcmNvmeDirNone  = 0,
    BrcmNvmeDirRead  = 1,
    BrcmNvmeDirWrite = 2,
    BrcmNvmeDirFlush = 3,
    BrcmNvmeDirUnmap = 4
} BRCMNVME_XFER_DIR;

typedef enum _BRCMNVME_SLOT_STATE {
    BrcmSlotFree            = 0,
    BrcmSlotBuilding        = 1, // HwBuildIo actively writing DataVa
    BrcmSlotAbortedBuilding = 2, // Reset fired mid-HwBuildIo; HwBuildIo frees on copy exit
    BrcmSlotStaged          = 3, // HwBuildIo done; queued in StorPort awaiting HwStartIo
    BrcmSlotInFlight        = 4, // Submitted to NVMe IOSQ; owned until CQE or HwResetBus
    BrcmSlotCompleting      = 5, // Exclusively claimed by CompletionDpc or ResetLocked
    BrcmSlotCopying         = 6, // CompletionDpc actively copying DataVa -> CachedBuffer
    BrcmSlotAbortedCopying  = 7  // Reset fired mid-read copy; CompletionDpc aborts on copy exit
} BRCMNVME_SLOT_STATE;

typedef enum _BRCMNVME_RESET_STATE {
    BrcmResetIdle           = 0,
    BrcmResetWaitDisable    = 1, // Waiting for CSTS.RDY == 0 after CC.EN = 0
    BrcmResetWaitEnable     = 2, // Waiting for CSTS.RDY == 1 after AQA/ASQ/ACQ + CC.EN = 1
    BrcmResetAdminStep      = 3, // Non-blocking 1-SQE-per-1ms-tick Admin bring-up
    BrcmResetFailed         = 4  // Timeout / CFS error -> clean StorPortResume recovery
} BRCMNVME_RESET_STATE;

typedef struct _BRCMNVME_SRB_EXT {
    LONG    PreallocatedSlot;   // >= 0 if staged in HwBuildIo, else -1
    USHORT  PreallocatedCid;
    USHORT  PreallocatedQueue;  // Queue index [0..ActiveIoQueues-1] preferred for submission
    ULONG   PreallocatedEpoch;
} BRCMNVME_SRB_EXT, *PBRCMNVME_SRB_EXT;

typedef struct DECLSPEC_ALIGN(64) _BRCMNVME_IO_QUEUE {
    // Cache line 0 (0..63): Submission side (serialized per-queue via SqLock under STOR_PERF_CONCURRENT_CHANNELS)
    volatile LONG           SqLock;
    USHORT                  QueueId;        // NVMe QID (1..BRCMNVME_MAX_IO_QUEUES)
    USHORT                  SqTail;
    volatile BRCMNVME_SQE  *SqVa;
    ULONG64                 SqPa;
    volatile LONG           SlotHint;
    USHORT                  SlotBase;       // First slot index owned by this queue
    USHORT                  SlotCount;      // Number of slots owned by this queue
    ULONG                   SqPad[8];

    // Cache line 1 (64..127): Completion side (owned exclusively by CompletionDpc in normal mode, ISR/poll in DumpMode)
    volatile BRCMNVME_CQE  *CqVa;
    ULONG64                 CqPa;
    USHORT                  CqHead;
    UCHAR                   CqPhase;
    UCHAR                   CqUnrung;
    ULONG                   CqPad[11];

    // Cache line 2 (128..191): Slot occupancy bitmap isolated from SqLock/SqTail/CqHead to eliminate false sharing
    volatile LONG           SlotBusyMask;   // 32-bit occupancy bitmap for slots [q*32..q*32+31]
    ULONG                   BusyPad[15];
} BRCMNVME_IO_QUEUE, *PBRCMNVME_IO_QUEUE;

C_ASSERT(FIELD_OFFSET(BRCMNVME_IO_QUEUE, CqVa) == 64);
C_ASSERT(FIELD_OFFSET(BRCMNVME_IO_QUEUE, SlotBusyMask) == 128);
C_ASSERT(sizeof(BRCMNVME_IO_QUEUE) == 192);

typedef struct _BRCMNVME_SLOT {
    volatile LONG       State;          // BRCMNVME_SLOT_STATE (lockless slot FSM)
    UCHAR               Generation;     // Incremented each issue to reject stale CQEs
    UCHAR               Direction;      // BRCMNVME_XFER_DIR
    USHORT              AssignedCid;
    ULONG               SubmitEpoch;    // Snapshot of ResetEpoch when slot was acquired
    PVOID               Srb;            // Active SCSI_REQUEST_BLOCK / STORAGE_REQUEST_BLOCK
    PVOID               CachedBuffer;   // Caller system VA from SrbGetDataBuffer
    ULONG               TransferBytes;  // Byte count to copy on read completion
    ULONG               CopyOffset;     // Progressive 8 KB copy cursor for cooperative DPC slicing
    volatile VOID      *PrpListVa;      // 4 KB MmNonCached page (pre-populated with DataPa[1..N-1])
    ULONG64             PrpListPa;
    volatile VOID      *DataVa;         // Contiguous DMA buffer (MmCached in normal mode, MmNonCached in dump mode)
    ULONG64             DataPa;
    ULONG64             DirectWritePrp1;// Non-zero when <=8 KB write uses direct-PRP DC CVAC on caller DataBuf
    ULONG64             DirectWritePrp2;// Second 4 KB physical page PA for 2-page direct-PRP write
    ULONG               DataAllocBytes;
    BOOLEAN             DataAllocated;  // TRUE if allocated via StorPortAllocateContiguousMemorySpecifyCacheNode
    BOOLEAN             UncachedSlot;   // TRUE if DataVa is MmNonCached (DumpMode or dump self-test)
    BOOLEAN             IsFua;          // TRUE if active NVME_OPC_WRITE carries FUA (CDW12 bit 30)
    BOOLEAN             InternalPolled; // TRUE if owned by BRCMNVME_DIAG_OP_TEST_DUMP_PATH
    USHORT              LastNvmeStatus; // Captured 11-bit NVMe CQE status for InternalPolled verification
} BRCMNVME_SLOT, *PBRCMNVME_SLOT;

typedef struct _BRCMNVME_EXT {
    PUCHAR              Bar0;
    ULONG               Bar0Length;
    ULONG               DoorbellStride; // Bytes between successive doorbell registers (4 << DSTRD)
    ULONG               TimeoutMs;

    BOOLEAN             DumpMode;
    BOOLEAN             Initialized;
    BOOLEAN             ShuttingDown;
    BOOLEAN             VwcPresent;
    BOOLEAN             VwcEnabled;
    BOOLEAN             SupportsDsm;
    BOOLEAN             ApstSupported;
    BOOLEAN             IdentifyValid;
    BOOLEAN             SmartLogValid;
    BOOLEAN             AdapterPaused;
    BOOLEAN             ResetAdminCmdPending;
    BOOLEAN             AdminSmartPending;
    BOOLEAN             AllowFaultInject;
    BOOLEAN             CachedBounceEnabled;
    BOOLEAN             PerfOptsEnabled;
    BOOLEAN             ConcurrentChannelsEnabled;
    BOOLEAN             HmbAllocated;
    BOOLEAN             HmbEnabled;
    ULONG               PerfFlagsActive;
    ULONG               DcacheLineBytes;
    volatile LONG       DirectWriteActive;

    //
    // NVMe Host Memory Buffer (HMB, FID 0x0D) state (normal mode only, up to 64 MB)
    //
    ULONG               HmbPrePages;
    ULONG               HmbMinPages;
    USHORT              HmbMinDescPages;
    USHORT              HmbMaxDescs;
    ULONG               HmbTotalPages;
    ULONG               HmbDescCount;
    volatile VOID      *HmbDescVa;
    ULONG64             HmbDescPa;
    PVOID               HmbChunkVa[BRCMNVME_HMB_MAX_DESCS];
    ULONG               HmbChunkBytes[BRCMNVME_HMB_MAX_DESCS];

    //
    // Queue & slot sizing
    //
    USHORT              IoQueueDepth;
    USHORT              MaxSlots;
    USHORT              DesiredIoQueues;
    USHORT              ActiveIoQueues;
    ULONG               MaxXferBytes;

    //
    // Uncached control region
    //
    PVOID               CtrlAllocVa;
    SIZE_T              CtrlAllocBytes;
    volatile BRCMNVME_SQE *AdminSqVa;
    ULONG64             AdminSqPa;
    volatile BRCMNVME_CQE *AdminCqVa;
    ULONG64             AdminCqPa;
    volatile UCHAR     *AdminBufVa;
    ULONG64             AdminBufPa;
    volatile VOID      *DumpTestPrpVa;
    ULONG64             DumpTestPrpPa;
    volatile VOID      *DumpTestDataVa;
    ULONG64             DumpTestDataPa;

    //
    // Per-core NVMe I/O Submission & Completion Queue pairs (1..4)
    //
    BRCMNVME_IO_QUEUE   IoQueues[BRCMNVME_MAX_IO_QUEUES];

    //
    // Admin queue state (polled during init/stop)
    //
    USHORT              AdminSqTail;
    USHORT              AdminCqHead;
    UCHAR               AdminCqPhase;
    USHORT              AdminNextCid;

    //
    // I/O completion dispatch & anti-0x133 watchdog handoff state
    //
    USHORT              CqPollRr;
    USHORT              ConsecutiveDpcYields;
    volatile LONG       DpcPending;
    volatile LONG       PassiveDrainQueued;
    volatile LONG       ResetEpoch;
    volatile LONG       SpuriousIrqCount;
    STOR_DPC            CompletionDpc;
    PVOID               PassiveDrainWorker;

    //
    // Non-blocking async reset FSM & periodic Admin SMART refresh state (NVME-WP3)
    //
    STOR_DPC            ResetDpc;
    PVOID               ResetTimerHandle;
    volatile LONG       ResetState;         // BRCMNVME_RESET_STATE
    volatile LONG       ResetDpcQueued;
    volatile LONG       ResetTimerArmed;
    volatile LONG       ControllerShutdownComplete;
    USHORT              ResetAdminStep;
    USHORT              ResetAdminExpectedCid;
    USHORT              ResetAdminPendingCount;
    USHORT              ResetAbortHead;
    USHORT              ResetAbortTail;
    USHORT              ResetAbortCount;
    USHORT              AdminSmartCid;
    USHORT              WctempKelvin;
    USHORT              CctempKelvin;
    ULONG               SmartTickCounter;
    ULONG64             ResetStartTicks;
    PVOID               ResetAbortSrbs[BRCMNVME_NORMAL_SLOTS];

    //
    // CNTPCT_EL0 QPC telemetry & diagnostic counters (BRNVDIAG)
    //
    ULONG64             QpcFreqHz;
    volatile LONG       MaxIsrUs;
    volatile LONG       MaxDpcUs;
    volatile LONG       MaxResetUs;
    volatile LONG       MaxResetStepUs;
    volatile LONG       SmartRefreshCount;
    volatile LONG       GracefulShutdownCount;
    volatile LONG       IsrOver10UsCount;
    volatile LONG       DpcOver50UsCount;
    volatile LONG       BusResetCount;
    volatile LONG       InjectedResetCount;
    volatile LONG       StalePreallocDropped;
    volatile LONG       BusyCount;
    volatile LONG       WatchdogTriggers;
    volatile LONG       NvmeIoErrors;
    volatile LONG64     TotalReads;
    volatile LONG64     TotalWrites;
    volatile LONG64     TotalFlushes;
    volatile LONG64     TotalUnmaps;
    volatile LONG64     TotalIsrCount;
    volatile LONG64     TotalDpcCount;
    volatile LONG64     TotalIsrTicks;
    volatile LONG64     TotalDpcTicks;
    volatile LONG64     DpcYieldCount;
    ULONG64             CacheStatsPad0[7];
    volatile LONG64     CacheCleanBytes;
    volatile LONG64     CacheInvalBytes;
    ULONG64             CacheStatsPad1[6];
    volatile LONG64     FuaWrites;
    volatile LONG64     PolledCompletions;
    volatile LONG64     InvalidSrbRejected;
    volatile LONG       DpcPassiveHandoffs;
    volatile LONG       FuaTestRemaining;

    //
    // Cached SMART health snapshot (sampled via Admin Get Log Page 0x02)
    //
    UCHAR               SmartCritWarn;
    UCHAR               TempCelsius;
    UCHAR               AvailableSpare;
    UCHAR               PercentageUsed;

    //
    // Namespace & Controller identity
    //
    ULONG               ActiveNsid;
    ULONG64             TotalBlocks;
    ULONG               SectorSize;
    UCHAR               SectorShift;
    CHAR                SerialNumber[20];
    CHAR                ModelNumber[40];
    CHAR                FirmwareRev[8];
    UCHAR               Eui64[8];
    UCHAR               Nguid[16];

    //
    // Cached Identify & SMART snapshots (zero stack buffers; O(1) protocol queries)
    //
    DECLSPEC_ALIGN(8) UCHAR IdentifyController[4096];
    DECLSPEC_ALIGN(8) UCHAR IdentifyNamespace[4096];
    DECLSPEC_ALIGN(8) UCHAR SmartLog[512];

    //
    // Pre-mapped uncached DMA command slots
    //
    BRCMNVME_SLOT       Slots[BRCMNVME_NORMAL_SLOTS];
} BRCMNVME_EXT, *PBRCMNVME_EXT;

//
// Forward declarations
//
HW_FIND_ADAPTER                 BrcmNvmeHwFindAdapter;
HW_INITIALIZE                   BrcmNvmeHwInitialize;
HW_PASSIVE_INITIALIZE_ROUTINE   BrcmNvmeHwPassiveInitialize;
HW_BUILDIO                      BrcmNvmeHwBuildIo;
HW_STARTIO                      BrcmNvmeHwStartIo;
HW_INTERRUPT                    BrcmNvmeHwInterrupt;
HW_RESET_BUS                    BrcmNvmeHwResetBus;
HW_ADAPTER_CONTROL              BrcmNvmeHwAdapterControl;
HW_UNIT_CONTROL                 BrcmNvmeHwUnitControl;
HW_DPC_ROUTINE                  BrcmNvmeCompletionDpc;
HW_DPC_ROUTINE                  BrcmNvmeResetDpc;
HW_WORKITEM                     BrcmNvmePassiveDrainWorkItem;
HW_TIMER                        BrcmNvmeWatchdogTimer;
HW_TIMER_EX                     BrcmNvmeResetTimerCallback;

static FORCEINLINE VOID
BrcmNvmeMarkSlotBusy(
    _Inout_ PBRCMNVME_EXT DevExt,
    _In_ USHORT SlotIdx
    )
{
    USHORT m = (USHORT)(SlotIdx >> 5);
    if (m < BRCMNVME_MAX_IO_QUEUES) {
        (VOID)InterlockedOr(&DevExt->IoQueues[m].SlotBusyMask, (LONG)(1UL << (SlotIdx & 31U)));
    }
}

static FORCEINLINE VOID
BrcmNvmeFreeSlot(
    _Inout_ PBRCMNVME_EXT DevExt,
    _In_ USHORT SlotIdx
    )
{
    USHORT m = (USHORT)(SlotIdx >> 5);
    if (m < BRCMNVME_MAX_IO_QUEUES) {
        (VOID)InterlockedAnd(&DevExt->IoQueues[m].SlotBusyMask, ~(LONG)(1UL << (SlotIdx & 31U)));
    }
    InterlockedExchange(&DevExt->Slots[SlotIdx].State, BrcmSlotFree);
}

static FORCEINLINE VOID
BrcmNvmeAcquireSqLock(
    _Inout_ PBRCMNVME_IO_QUEUE Queue
    )
{
    while (InterlockedCompareExchange(&Queue->SqLock, 1, 0) != 0) {
#if defined(_M_ARM64) || defined(_ARM64_)
        __yield();
#else
        YieldProcessor();
#endif
    }
}

static FORCEINLINE VOID
BrcmNvmeReleaseSqLock(
    _Inout_ PBRCMNVME_IO_QUEUE Queue
    )
{
    InterlockedExchange(&Queue->SqLock, 0);
}

static FORCEINLINE USHORT
BrcmNvmeCurrentQueueIndex(
    _In_ PBRCMNVME_EXT DevExt
    )
{
    USHORT numQ = DevExt->ActiveIoQueues;
    if (numQ <= 1U) {
        return 0U;
    }
    PROCESSOR_NUMBER procNum;
    procNum.Group    = 0;
    procNum.Number   = 0;
    procNum.Reserved = 0;
    if (StorPortGetCurrentProcessorNumber(DevExt, &procNum) == STOR_STATUS_SUCCESS) {
        return (USHORT)((ULONG)procNum.Number % (ULONG)numQ);
    }
    return 0U;
}

static FORCEINLINE BOOLEAN
BrcmNvmeAnyCqHasReadyCqe(
    _In_ PBRCMNVME_EXT DevExt
    )
{
    USHORT numQ = DevExt->ActiveIoQueues;
    if (numQ == 0U) {
        return FALSE;
    }
    for (USHORT q = 0; q < numQ; q++) {
        const BRCMNVME_IO_QUEUE *ioq = &DevExt->IoQueues[q];
        if (ioq->CqVa != NULL) {
            USHORT sp = (USHORT)__iso_volatile_load16(
                (const volatile __int16 *)&ioq->CqVa[ioq->CqHead].StatusPhase);
            if ((sp & 1U) == (USHORT)ioq->CqPhase) {
                return TRUE;
            }
        }
    }
    return FALSE;
}

static VOID
BrcmNvmePartitionSlotsAcrossQueues(
    _Inout_ PBRCMNVME_EXT DevExt
    )
{
    USHORT numQ = DevExt->ActiveIoQueues;
    if (numQ == 0U || numQ > BRCMNVME_MAX_IO_QUEUES) {
        numQ = 1U;
    }
    USHORT totalSlots = DevExt->MaxSlots;
    USHORT base = 0;
    USHORT perQ = (USHORT)(totalSlots / numQ);
    USHORT rem  = (USHORT)(totalSlots % numQ);
    for (USHORT q = 0; q < BRCMNVME_MAX_IO_QUEUES; q++) {
        DevExt->IoQueues[q].QueueId  = (USHORT)(q + 1U);
        DevExt->IoQueues[q].SlotHint = 0;
        if (q < numQ) {
            USHORT cnt = (USHORT)(perQ + ((q < rem) ? 1U : 0U));
            DevExt->IoQueues[q].SlotBase  = base;
            DevExt->IoQueues[q].SlotCount = cnt;
            base = (USHORT)(base + cnt);
        } else {
            DevExt->IoQueues[q].SlotBase  = 0;
            DevExt->IoQueues[q].SlotCount = 0;
        }
    }
}

static BOOLEAN
BrcmNvmeResetLocked(
    _Inout_ PBRCMNVME_EXT DevExt,
    _In_ BOOLEAN IsInjected,
    _In_ BOOLEAN DeferDpcToCaller
    );

static ULONG
BrcmNvmeDrainIoCompletionsBounded(
    _Inout_ PBRCMNVME_EXT DevExt,
    _In_ ULONG MaxCount,
    _In_ ULONG64 StartTicks,
    _In_ ULONG64 BudgetTicks,
    _Out_opt_ PBOOLEAN OutYielded
    );

static FORCEINLINE VOID
BrcmNvmeRecordIsrLatencyLocked(
    _Inout_ PBRCMNVME_EXT DevExt,
    _In_ ULONG64 StartTicks
    )
{
    ULONG64 endTicks = BrcmNvmeReadCntpct();
    if (endTicks <= StartTicks || DevExt->QpcFreqHz == 0ULL) {
        return;
    }

    ULONG64 deltaTicks = endTicks - StartTicks;
    LONG64 totTicks = __iso_volatile_load64((const volatile __int64 *)&DevExt->TotalIsrTicks) + (LONG64)deltaTicks;
    __iso_volatile_store64((volatile __int64 *)&DevExt->TotalIsrTicks, totTicks);

    ULONG64 deltaUs64 = (deltaTicks * 1000000ULL) / DevExt->QpcFreqHz;
    if (deltaUs64 >= 10ULL) {
        LONG over = __iso_volatile_load32((const volatile __int32 *)&DevExt->IsrOver10UsCount) + 1;
        __iso_volatile_store32((volatile __int32 *)&DevExt->IsrOver10UsCount, (__int32)over);
    }

    LONG deltaUs = (deltaUs64 > 0x7FFFFFFFULL) ? 0x7FFFFFFFL : (LONG)deltaUs64;
    LONG prev = __iso_volatile_load32((const volatile __int32 *)&DevExt->MaxIsrUs);
    if (deltaUs > prev) {
        __iso_volatile_store32((volatile __int32 *)&DevExt->MaxIsrUs, (__int32)deltaUs);
    }
}

static FORCEINLINE VOID
BrcmNvmeRecordDpcLatency(
    _Inout_ PBRCMNVME_EXT DevExt,
    _In_ ULONG64 StartTicks
    )
{
    ULONG64 endTicks = BrcmNvmeReadCntpct();
    if (endTicks <= StartTicks || DevExt->QpcFreqHz == 0ULL) {
        return;
    }

    ULONG64 deltaTicks = endTicks - StartTicks;
    (VOID)InterlockedExchangeAdd64(&DevExt->TotalDpcTicks, (LONG64)deltaTicks);

    ULONG64 deltaUs64 = (deltaTicks * 1000000ULL) / DevExt->QpcFreqHz;
    if (deltaUs64 >= 50ULL) {
        (VOID)InterlockedIncrement(&DevExt->DpcOver50UsCount);
    }

    LONG deltaUs = (deltaUs64 > 0x7FFFFFFFULL) ? 0x7FFFFFFFL : (LONG)deltaUs64;
    LONG prev = InterlockedCompareExchange(&DevExt->MaxDpcUs, 0, 0);
    while (deltaUs > prev) {
        LONG actual = InterlockedCompareExchange(&DevExt->MaxDpcUs, deltaUs, prev);
        if (actual == prev) {
            break;
        }
        prev = actual;
    }
}

static FORCEINLINE VOID
BrcmNvmeCleanCacheRange(
    _Inout_opt_ PBRCMNVME_EXT DevExt,
    _In_reads_bytes_(Bytes) const VOID *Va,
    _In_ ULONG Bytes
    )
{
    ULONG line = (DevExt != NULL && DevExt->DcacheLineBytes >= 16U) ? DevExt->DcacheLineBytes : 64U;
    BrcmNvmeCleanCacheLines(Va, Bytes, line);
    if (DevExt != NULL && Bytes > 0) {
        (VOID)InterlockedExchangeAdd64(&DevExt->CacheCleanBytes, (LONG64)Bytes);
    }
}

static FORCEINLINE VOID
BrcmNvmeInvalidateCacheRange(
    _Inout_opt_ PBRCMNVME_EXT DevExt,
    _In_reads_bytes_(Bytes) const VOID *Va,
    _In_ ULONG Bytes
    )
{
    ULONG line = (DevExt != NULL && DevExt->DcacheLineBytes >= 16U) ? DevExt->DcacheLineBytes : 64U;
    BrcmNvmeInvalidateCacheLines(Va, Bytes, line);
    if (DevExt != NULL && Bytes > 0) {
        (VOID)InterlockedExchangeAdd64(&DevExt->CacheInvalBytes, (LONG64)Bytes);
    }
}

//
// Direct-PRP Zero-Copy Write Helper (#22):
//   On _CCA=0 ARM64, DC CVAC is non-destructive (cleans dirty lines to PoC without
//   invalidating). For <= 4 KB non-page-straddling DWORD-aligned writes (and 8 KB
//   page-aligned writes), cleaning DataBuf in place and programming SQE PRP1/PRP2
//   directly avoids a 4-8 KB RtlCopyMemory and eliminates dirtying 64-128 cache
//   lines in slot->DataVa on the submitting thread.
//   Safety: ResetDpc holds SRB_STATUS_BUS_RESET completion until CSTS.RDY == 0.
//
static FORCEINLINE BOOLEAN
BrcmNvmeTryBuildDirectWritePrp(
    _Inout_ PBRCMNVME_EXT DevExt,
    _In_opt_ PVOID Srb,
    _In_reads_bytes_(XferBytes) const VOID *DataBuf,
    _In_ ULONG XferBytes,
    _Out_ PULONG64 OutPrp1,
    _Out_ PULONG64 OutPrp2
    )
{
    *OutPrp1 = 0ULL;
    *OutPrp2 = 0ULL;

    if (DevExt == NULL || DevExt->DumpMode || !DevExt->CachedBounceEnabled ||
        DataBuf == NULL || XferBytes == 0U || (((ULONG_PTR)DataBuf) & 3U) != 0U) {
        return FALSE;
    }

    ULONG line = (DevExt->DcacheLineBytes >= 16U) ? DevExt->DcacheLineBytes : 64U;
    ULONG pageOff = (ULONG)(((ULONG_PTR)DataBuf) & (ULONG_PTR)BRCMNVME_PAGE_MASK);

    if ((ULONG64)pageOff + (ULONG64)XferBytes <= (ULONG64)BRCMNVME_PAGE_SIZE) {
        ULONG physLen = 0U;
        STOR_PHYSICAL_ADDRESS pa0 = StorPortGetPhysicalAddress(DevExt, NULL, (PVOID)DataBuf, &physLen);
        if (pa0.QuadPart == 0 && Srb != NULL) {
            pa0 = StorPortGetPhysicalAddress(DevExt, (PSCSI_REQUEST_BLOCK)Srb, (PVOID)DataBuf, &physLen);
        }
        ULONG64 p0 = (ULONG64)pa0.QuadPart;
        if (p0 == 0ULL || (p0 & 3ULL) != 0ULL || p0 >= 0x1000000000ULL) {
            return FALSE;
        }
        BrcmNvmeCleanCacheLines(DataBuf, XferBytes, line);
        *OutPrp1 = p0;
        if (__iso_volatile_load32((const volatile __int32 *)&DevExt->DirectWriteActive) == 0) {
            (VOID)InterlockedExchange(&DevExt->DirectWriteActive, 1);
        }
        return TRUE;
    }

    if (pageOff == 0U && XferBytes <= (2U * BRCMNVME_PAGE_SIZE)) {
        ULONG physLen0 = 0U;
        ULONG physLen1 = 0U;
        PVOID page1Va = (PVOID)((const UCHAR *)DataBuf + BRCMNVME_PAGE_SIZE);
        STOR_PHYSICAL_ADDRESS pa0 = StorPortGetPhysicalAddress(DevExt, NULL, (PVOID)DataBuf, &physLen0);
        if (pa0.QuadPart == 0 && Srb != NULL) {
            pa0 = StorPortGetPhysicalAddress(DevExt, (PSCSI_REQUEST_BLOCK)Srb, (PVOID)DataBuf, &physLen0);
        }
        STOR_PHYSICAL_ADDRESS pa1 = StorPortGetPhysicalAddress(DevExt, NULL, page1Va, &physLen1);
        if (pa1.QuadPart == 0 && Srb != NULL) {
            pa1 = StorPortGetPhysicalAddress(DevExt, (PSCSI_REQUEST_BLOCK)Srb, page1Va, &physLen1);
        }
        ULONG64 p0 = (ULONG64)pa0.QuadPart;
        ULONG64 p1 = (ULONG64)pa1.QuadPart;
        if (p0 == 0ULL || p1 == 0ULL ||
            (p0 & (ULONG64)BRCMNVME_PAGE_MASK) != 0ULL ||
            (p1 & (ULONG64)BRCMNVME_PAGE_MASK) != 0ULL ||
            p0 >= 0x1000000000ULL || p1 >= 0x1000000000ULL) {
            return FALSE;
        }
        BrcmNvmeCleanCacheLines(DataBuf, XferBytes, line);
        *OutPrp1 = p0;
        *OutPrp2 = p1;
        if (__iso_volatile_load32((const volatile __int32 *)&DevExt->DirectWriteActive) == 0) {
            (VOID)InterlockedExchange(&DevExt->DirectWriteActive, 1);
        }
        return TRUE;
    }

    return FALSE;
}

// ============================================================================
// Strictly Aligned ARM64 General-Purpose Integer Uncached Memory Primitives
// Uses __iso_volatile_load*/__iso_volatile_store* so MSVC NEVER auto-vectorizes
// into SIMD/FP q-registers (which raise ARMv8 Alignment Faults on Device/NC
// memory regardless of alignment) and NEVER emits dc zva.
// ============================================================================

static VOID
BrcmNvmeZeroUncached(
    _Out_writes_bytes_all_(Length) volatile VOID *Dst,
    _In_ SIZE_T Length
    )
{
    volatile char *p8 = (volatile char *)Dst;
    while (Length > 0 && (((ULONG_PTR)p8 & 7U) != 0)) {
        __iso_volatile_store8(p8, 0);
        p8++;
        Length--;
    }

    volatile __int64 *p64 = (volatile __int64 *)p8;
    while (Length >= sizeof(__int64)) {
        __iso_volatile_store64(p64, 0);
        p64++;
        Length -= sizeof(__int64);
    }

    p8 = (volatile char *)p64;
    while (Length > 0) {
        __iso_volatile_store8(p8, 0);
        p8++;
        Length--;
    }

    BRCMNVME_DSB_SY();
}

static VOID
BrcmNvmeCopyToUncached(
    _Out_writes_bytes_all_(Length) volatile VOID *UncachedDst,
    _In_reads_bytes_(Length) const VOID *CachedSrc,
    _In_ SIZE_T Length
    )
{
    volatile char *dst8 = (volatile char *)UncachedDst;
    const UCHAR *src8 = (const UCHAR *)CachedSrc;

    while (Length > 0 && (((ULONG_PTR)dst8 & 7U) != 0)) {
        __iso_volatile_store8(dst8, (char)*src8);
        dst8++;
        src8++;
        Length--;
    }

    volatile __int64 *dst64 = (volatile __int64 *)dst8;
    const __int64 __unaligned *src64 = (const __int64 __unaligned *)src8;

    while (Length >= 32U) {
        __int64 v0 = src64[0];
        __int64 v1 = src64[1];
        __int64 v2 = src64[2];
        __int64 v3 = src64[3];
        __iso_volatile_store64(&dst64[0], v0);
        __iso_volatile_store64(&dst64[1], v1);
        __iso_volatile_store64(&dst64[2], v2);
        __iso_volatile_store64(&dst64[3], v3);
        dst64 += 4;
        src64 += 4;
        Length -= 32U;
    }

    while (Length >= sizeof(__int64)) {
        __iso_volatile_store64(dst64, *src64);
        dst64++;
        src64++;
        Length -= sizeof(__int64);
    }

    dst8 = (volatile char *)dst64;
    src8 = (const UCHAR *)src64;
    while (Length > 0) {
        __iso_volatile_store8(dst8, (char)*src8);
        dst8++;
        src8++;
        Length--;
    }

    BRCMNVME_DSB_SY();
}

static VOID
BrcmNvmeCopyFromUncached(
    _Out_writes_bytes_all_(Length) VOID *CachedDst,
    _In_reads_bytes_(Length) const volatile VOID *UncachedSrc,
    _In_ SIZE_T Length
    )
{
    BRCMNVME_DSB_SY();

    UCHAR *dst8 = (UCHAR *)CachedDst;
    const volatile char *src8 = (const volatile char *)UncachedSrc;

    while (Length > 0 && (((ULONG_PTR)src8 & 7U) != 0)) {
        *dst8 = (UCHAR)__iso_volatile_load8(src8);
        dst8++;
        src8++;
        Length--;
    }

    __int64 __unaligned *dst64 = (__int64 __unaligned *)dst8;
    const volatile __int64 *src64 = (const volatile __int64 *)src8;

    while (Length >= 32U) {
        __int64 v0 = __iso_volatile_load64(&src64[0]);
        __int64 v1 = __iso_volatile_load64(&src64[1]);
        __int64 v2 = __iso_volatile_load64(&src64[2]);
        __int64 v3 = __iso_volatile_load64(&src64[3]);
        dst64[0] = v0;
        dst64[1] = v1;
        dst64[2] = v2;
        dst64[3] = v3;
        dst64 += 4;
        src64 += 4;
        Length -= 32U;
    }

    while (Length >= sizeof(__int64)) {
        *dst64 = __iso_volatile_load64(src64);
        dst64++;
        src64++;
        Length -= sizeof(__int64);
    }

    dst8 = (UCHAR *)dst64;
    src8 = (const volatile char *)src64;
    while (Length > 0) {
        *dst8 = (UCHAR)__iso_volatile_load8(src8);
        dst8++;
        src8++;
        Length--;
    }
}

static VOID
BrcmNvmeWriteSqeUncached(
    _Out_ volatile BRCMNVME_SQE *DstSqe,
    _In_ const BRCMNVME_SQE *SrcSqe
    )
{
    volatile __int64 *dst = (volatile __int64 *)DstSqe;
    const __int64 *src = (const __int64 *)SrcSqe;

    __iso_volatile_store64(&dst[0], src[0]);
    __iso_volatile_store64(&dst[1], src[1]);
    __iso_volatile_store64(&dst[2], src[2]);
    __iso_volatile_store64(&dst[3], src[3]);
    __iso_volatile_store64(&dst[4], src[4]);
    __iso_volatile_store64(&dst[5], src[5]);
    __iso_volatile_store64(&dst[6], src[6]);
    __iso_volatile_store64(&dst[7], src[7]);

    BRCMNVME_DSB_OSH();
}

// ============================================================================
// Big-Endian Helpers (SCSI CDB / Parameter Data)
// ============================================================================

static FORCEINLINE USHORT
BrcmBe16ToCpu(_In_ const UCHAR *p)
{
    return (USHORT)(((USHORT)p[0] << 8) | (USHORT)p[1]);
}

static FORCEINLINE ULONG
BrcmBe32ToCpu(_In_ const UCHAR *p)
{
    return ((ULONG)p[0] << 24) |
           ((ULONG)p[1] << 16) |
           ((ULONG)p[2] << 8)  |
           ((ULONG)p[3]);
}

static FORCEINLINE ULONG64
BrcmBe64ToCpu(_In_ const UCHAR *p)
{
    return ((ULONG64)BrcmBe32ToCpu(p) << 32) | (ULONG64)BrcmBe32ToCpu(p + 4);
}

static FORCEINLINE VOID
BrcmCpuToBe16(_Out_writes_bytes_all_(2) UCHAR *p, _In_ USHORT v)
{
    p[0] = (UCHAR)(v >> 8);
    p[1] = (UCHAR)(v);
}

static FORCEINLINE VOID
BrcmCpuToBe32(_Out_writes_bytes_all_(4) UCHAR *p, _In_ ULONG v)
{
    p[0] = (UCHAR)(v >> 24);
    p[1] = (UCHAR)(v >> 16);
    p[2] = (UCHAR)(v >> 8);
    p[3] = (UCHAR)(v);
}

static FORCEINLINE VOID
BrcmCpuToBe64(_Out_writes_bytes_all_(8) UCHAR *p, _In_ ULONG64 v)
{
    p[0] = (UCHAR)(v >> 56);
    p[1] = (UCHAR)(v >> 48);
    p[2] = (UCHAR)(v >> 40);
    p[3] = (UCHAR)(v >> 32);
    p[4] = (UCHAR)(v >> 24);
    p[5] = (UCHAR)(v >> 16);
    p[6] = (UCHAR)(v >> 8);
    p[7] = (UCHAR)(v);
}

// ============================================================================
// MMIO Register Helpers (32-bit aligned BAR0 accesses per NVMe spec 3.1)
// ============================================================================

static FORCEINLINE ULONG
BrcmNvmeReadReg32(
    _In_ PBRCMNVME_EXT DevExt,
    _In_ ULONG Offset
    )
{
    return StorPortReadRegisterUlong(DevExt, (PULONG)(DevExt->Bar0 + Offset));
}

static FORCEINLINE VOID
BrcmNvmeWriteReg32(
    _In_ PBRCMNVME_EXT DevExt,
    _In_ ULONG Offset,
    _In_ ULONG Value
    )
{
    StorPortWriteRegisterUlong(DevExt, (PULONG)(DevExt->Bar0 + Offset), Value);
}

//
// Posted 32-bit BAR0 MMIO write without trailing DSB SY stall:
// Bar0 is mapped Device-nGnRnE; DMB OSH orders all prior Normal Non-Cacheable /
// Outer-Shareable DRAM writes (e.g. SQE) before the posted Device store without
// stalling the CPU at DIRQL/DISPATCH_LEVEL waiting for PCIe1 AXI write-ack under DMA.
//
static FORCEINLINE VOID
BrcmNvmeWriteReg32Posted(
    _In_ PBRCMNVME_EXT DevExt,
    _In_ ULONG Offset,
    _In_ ULONG Value
    )
{
#if defined(_M_ARM64) || defined(_ARM64_)
    BRCMNVME_DMB_OSH();
    __iso_volatile_store32((volatile __int32 *)(DevExt->Bar0 + Offset), (__int32)Value);
#else
    StorPortWriteRegisterUlong(DevExt, (PULONG)(DevExt->Bar0 + Offset), Value);
#endif
}

static FORCEINLINE VOID
BrcmNvmeRingSqDoorbell(
    _In_ PBRCMNVME_EXT DevExt,
    _In_ USHORT QueueId,
    _In_ USHORT Tail
    )
{
    ULONG offset = NVME_REG_DBS_BASE + ((ULONG)(2U * QueueId) * DevExt->DoorbellStride);
    BrcmNvmeWriteReg32Posted(DevExt, offset, (ULONG)Tail);
}

static FORCEINLINE VOID
BrcmNvmeRingCqDoorbell(
    _In_ PBRCMNVME_EXT DevExt,
    _In_ USHORT QueueId,
    _In_ USHORT Head
    )
{
    ULONG offset = NVME_REG_DBS_BASE + ((ULONG)(2U * QueueId + 1U) * DevExt->DoorbellStride);
    BrcmNvmeWriteReg32Posted(DevExt, offset, (ULONG)Head);
}

// ============================================================================
// Uncached Contiguous Allocation Helper (Prefers < 3 GB below PCIe Mem32 window)
// ============================================================================

static BOOLEAN
BrcmNvmeAllocUncachedChunk(
    _In_ PBRCMNVME_EXT DevExt,
    _In_ SIZE_T Bytes,
    _Outptr_result_maybenull_ PVOID *OutVa,
    _Out_ PULONG64 OutPa
    )
{
    PHYSICAL_ADDRESS low;
    PHYSICAL_ADDRESS high3G;
    PHYSICAL_ADDRESS high64;
    PHYSICAL_ADDRESS boundary;
    PVOID va = NULL;
    ULONG status;
    ULONG physLen = 0;
    STOR_PHYSICAL_ADDRESS pa;

    *OutVa = NULL;
    *OutPa = 0;

    low.QuadPart = 0;
    boundary.QuadPart = 0;
    high3G.QuadPart = 0xBFFFFFFFULL;
    high64.QuadPart = (LONGLONG)-1;

    status = StorPortAllocateContiguousMemorySpecifyCacheNode(
        DevExt,
        Bytes,
        low,
        high3G,
        boundary,
        MmNonCached,
        MM_ANY_NODE_OK,
        &va);

    if (status != STOR_STATUS_SUCCESS || va == NULL) {
        va = NULL;
        status = StorPortAllocateContiguousMemorySpecifyCacheNode(
            DevExt,
            Bytes,
            low,
            high64,
            boundary,
            MmNonCached,
            MM_ANY_NODE_OK,
            &va);
    }

    if (status != STOR_STATUS_SUCCESS || va == NULL) {
        return FALSE;
    }

    pa = StorPortGetPhysicalAddress(DevExt, NULL, va, &physLen);
    if (pa.QuadPart == 0) {
        StorPortFreeContiguousMemorySpecifyCache(DevExt, va, Bytes, MmNonCached);
        return FALSE;
    }

    BrcmNvmeZeroUncached(va, Bytes);
    *OutVa = va;
    *OutPa = (ULONG64)pa.QuadPart;
    return TRUE;
}

static BOOLEAN
BrcmNvmeAllocCachedChunk(
    _Inout_ PBRCMNVME_EXT DevExt,
    _In_ SIZE_T Bytes,
    _Outptr_result_maybenull_ PVOID *OutVa,
    _Out_ PULONG64 OutPa
    )
{
    PHYSICAL_ADDRESS low;
    PHYSICAL_ADDRESS high3G;
    PHYSICAL_ADDRESS high64;
    PHYSICAL_ADDRESS boundary;
    PVOID va = NULL;
    ULONG status;
    ULONG physLen = 0;
    STOR_PHYSICAL_ADDRESS pa;

    *OutVa = NULL;
    *OutPa = 0;

    low.QuadPart = 0;
    boundary.QuadPart = 0;
    high3G.QuadPart = 0xBFFFFFFFULL;
    high64.QuadPart = (LONGLONG)-1;

    status = StorPortAllocateContiguousMemorySpecifyCacheNode(
        DevExt,
        Bytes,
        low,
        high3G,
        boundary,
        MmCached,
        MM_ANY_NODE_OK,
        &va);

    if (status != STOR_STATUS_SUCCESS || va == NULL) {
        va = NULL;
        status = StorPortAllocateContiguousMemorySpecifyCacheNode(
            DevExt,
            Bytes,
            low,
            high64,
            boundary,
            MmCached,
            MM_ANY_NODE_OK,
            &va);
    }

    if (status != STOR_STATUS_SUCCESS || va == NULL) {
        return FALSE;
    }

    pa = StorPortGetPhysicalAddress(DevExt, NULL, va, &physLen);
    if (pa.QuadPart == 0) {
        StorPortFreeContiguousMemorySpecifyCache(DevExt, va, Bytes, MmCached);
        return FALSE;
    }

    RtlZeroMemory(va, Bytes);
    BrcmNvmeCleanCacheRange(DevExt, va, (ULONG)Bytes);
    *OutVa = va;
    *OutPa = (ULONG64)pa.QuadPart;
    return TRUE;
}

static VOID
BrcmNvmeFreeHmbResources(
    _Inout_ PBRCMNVME_EXT DevExt
    )
{
    for (ULONG i = 0; i < BRCMNVME_HMB_MAX_DESCS; i++) {
        if (DevExt->HmbChunkVa[i] != NULL && DevExt->HmbChunkBytes[i] > 0U) {
            StorPortFreeContiguousMemorySpecifyCache(
                DevExt,
                DevExt->HmbChunkVa[i],
                DevExt->HmbChunkBytes[i],
                MmCached);
        }
        DevExt->HmbChunkVa[i]    = NULL;
        DevExt->HmbChunkBytes[i] = 0U;
    }

    if (DevExt->HmbDescVa != NULL) {
        StorPortFreeContiguousMemorySpecifyCache(
            DevExt,
            (PVOID)DevExt->HmbDescVa,
            BRCMNVME_PAGE_SIZE,
            MmNonCached);
    }

    DevExt->HmbDescVa     = NULL;
    DevExt->HmbDescPa     = 0ULL;
    DevExt->HmbTotalPages = 0U;
    DevExt->HmbDescCount  = 0U;
    DevExt->HmbAllocated  = FALSE;
    DevExt->HmbEnabled    = FALSE;
}

static VOID
BrcmNvmeEnsureHmbAllocated(
    _Inout_ PBRCMNVME_EXT DevExt
    )
{
    if (DevExt->DumpMode || DevExt->HmbAllocated) {
        return;
    }

    if (DevExt->HmbPrePages == 0U || DevExt->HmbMinPages > BRCMNVME_HMB_MAX_PAGES) {
        return;
    }

    ULONG targetPages = DevExt->HmbPrePages;
    if (targetPages > BRCMNVME_HMB_MAX_PAGES) {
        targetPages = BRCMNVME_HMB_MAX_PAGES;
    }
    if (targetPages < DevExt->HmbMinPages) {
        return;
    }

    ULONG maxDescs = BRCMNVME_HMB_MAX_DESCS;
    if (DevExt->HmbMaxDescs > 0U && (ULONG)DevExt->HmbMaxDescs < maxDescs) {
        maxDescs = (ULONG)DevExt->HmbMaxDescs;
    }
    if (maxDescs == 0U) {
        return;
    }

    ULONG chunkPages = BRCMNVME_HMB_CHUNK_PAGES;
    if (DevExt->HmbMinDescPages > 0U && (ULONG)DevExt->HmbMinDescPages > chunkPages) {
        chunkPages = (ULONG)DevExt->HmbMinDescPages;
    }
    if ((ULONG64)chunkPages * (ULONG64)maxDescs < (ULONG64)targetPages) {
        chunkPages = (ULONG)(((ULONG64)targetPages + (ULONG64)maxDescs - 1ULL) / (ULONG64)maxDescs);
    }
    if (chunkPages > targetPages) {
        chunkPages = targetPages;
    }

    PVOID descVa = NULL;
    ULONG64 descPa = 0ULL;
    if (!BrcmNvmeAllocUncachedChunk(DevExt, BRCMNVME_PAGE_SIZE, &descVa, &descPa) ||
        descVa == NULL) {
        return;
    }

    DevExt->HmbDescVa = (volatile VOID *)descVa;
    DevExt->HmbDescPa = descPa;

    volatile BRCMNVME_HMB_DESC *descs = (volatile BRCMNVME_HMB_DESC *)descVa;
    ULONG remPages = targetPages;
    ULONG descCount = 0U;

    while (remPages > 0U && descCount < maxDescs) {
        ULONG wantPages = (remPages < chunkPages) ? remPages : chunkPages;
        if (wantPages == 0U || wantPages > BRCMNVME_HMB_MAX_PAGES) {
            break;
        }
        if (DevExt->HmbMinDescPages > 0U && wantPages < (ULONG)DevExt->HmbMinDescPages) {
            break;
        }
        ULONG chunkBytes = wantPages << 12;
        PVOID chunkVa = NULL;
        ULONG64 chunkPa = 0ULL;

        if (!BrcmNvmeAllocCachedChunk(DevExt, chunkBytes, &chunkVa, &chunkPa)) {
            if (chunkPages > 128U &&
                (DevExt->HmbMinDescPages == 0U || (chunkPages / 2U) >= (ULONG)DevExt->HmbMinDescPages)) {
                chunkPages /= 2U;
                continue;
            }
            break;
        }

        //
        // _CCA=0 safety: clean AND invalidate every cache line (DC CIVAC + DSB OSH)
        // after zeroing so Cortex-A76 L1/L2 holds zero dirty or clean lines aliasing
        // the SSD's exclusive Host Memory Buffer DRAM pages.
        //
        BrcmNvmeCleanInvalidateCacheLines(chunkVa, chunkBytes, DevExt->DcacheLineBytes);
        BRCMNVME_DSB_SY();

        DevExt->HmbChunkVa[descCount]    = chunkVa;
        DevExt->HmbChunkBytes[descCount] = chunkBytes;

        __iso_volatile_store64((volatile __int64 *)&descs[descCount].Badd, (__int64)chunkPa);
        __iso_volatile_store32((volatile __int32 *)&descs[descCount].Bsize, (__int32)wantPages);
        __iso_volatile_store32((volatile __int32 *)&descs[descCount].Reserved, 0);

        remPages -= wantPages;
        descCount++;
    }

    BRCMNVME_DSB_SY();

    ULONG totalPages = targetPages - remPages;
    if (descCount == 0U || totalPages < DevExt->HmbMinPages) {
        BrcmNvmeFreeHmbResources(DevExt);
        return;
    }

    DevExt->HmbTotalPages = totalPages;
    DevExt->HmbDescCount  = descCount;
    DevExt->HmbAllocated  = TRUE;
}

static VOID
BrcmNvmeFreeDmaResources(
    _Inout_ PBRCMNVME_EXT DevExt
    )
{
    BrcmNvmeFreeHmbResources(DevExt);
    for (USHORT i = 0; i < BRCMNVME_NORMAL_SLOTS; i++) {
        if (DevExt->Slots[i].DataAllocated && DevExt->Slots[i].DataVa != NULL) {
            StorPortFreeContiguousMemorySpecifyCache(
                DevExt,
                (PVOID)DevExt->Slots[i].DataVa,
                DevExt->Slots[i].DataAllocBytes,
                MmCached);
        }
        DevExt->Slots[i].DataVa         = NULL;
        DevExt->Slots[i].DataPa         = 0;
        DevExt->Slots[i].DataAllocBytes = 0;
        DevExt->Slots[i].DataAllocated  = FALSE;
        DevExt->Slots[i].PrpListVa      = NULL;
        DevExt->Slots[i].PrpListPa      = 0;
    }

    if (DevExt->CtrlAllocVa != NULL && DevExt->CtrlAllocBytes > 0) {
        StorPortFreeContiguousMemorySpecifyCache(
            DevExt,
            DevExt->CtrlAllocVa,
            DevExt->CtrlAllocBytes,
            MmNonCached);
    }

    DevExt->CtrlAllocVa    = NULL;
    DevExt->CtrlAllocBytes = 0;
    DevExt->AdminSqVa      = NULL;
    DevExt->AdminSqPa      = 0;
    DevExt->AdminCqVa      = NULL;
    DevExt->AdminCqPa      = 0;
    DevExt->AdminBufVa     = NULL;
    DevExt->AdminBufPa     = 0;
    DevExt->DumpTestPrpVa  = NULL;
    DevExt->DumpTestPrpPa  = 0;
    DevExt->DumpTestDataVa = NULL;
    DevExt->DumpTestDataPa = 0;
    for (USHORT q = 0; q < BRCMNVME_MAX_IO_QUEUES; q++) {
        DevExt->IoQueues[q].SqVa     = NULL;
        DevExt->IoQueues[q].SqPa     = 0;
        DevExt->IoQueues[q].CqVa     = NULL;
        DevExt->IoQueues[q].CqPa     = 0;
        DevExt->IoQueues[q].SqTail   = 0;
        DevExt->IoQueues[q].CqHead   = 0;
        DevExt->IoQueues[q].CqPhase  = 1;
        DevExt->IoQueues[q].CqUnrung = 0;
        DevExt->IoQueues[q].SqLock   = 0;
    }
    DevExt->ActiveIoQueues = 0;
}

static BOOLEAN
BrcmNvmeAllocateDmaResources(
    _Inout_ PBRCMNVME_EXT DevExt,
    _In_ PPORT_CONFIGURATION_INFORMATION ConfigInfo
    )
{
    USHORT i;
    ULONG p;

    if (DevExt->CtrlAllocVa != NULL || DevExt->AdminSqVa != NULL) {
        // Already allocated (e.g., across ScsiRestartAdapter / bus reset)
        return TRUE;
    }

    if (DevExt->DumpMode) {
        PUCHAR baseVa = (PUCHAR)StorPortGetUncachedExtension(
            DevExt,
            ConfigInfo,
            BRCMNVME_DUMP_UNCACHED_BYTES);
        if (baseVa == NULL) {
            return FALSE;
        }

        // Align to 4 KB boundary inside the 60 KB allocation
        ULONG_PTR alignedVa = ((ULONG_PTR)baseVa + BRCMNVME_PAGE_MASK) & ~(ULONG_PTR)BRCMNVME_PAGE_MASK;
        PUCHAR ptr = (PUCHAR)alignedVa;
        ULONG physLen = 0;
        STOR_PHYSICAL_ADDRESS basePa = StorPortGetPhysicalAddress(DevExt, NULL, ptr, &physLen);
        if (basePa.QuadPart == 0) {
            return FALSE;
        }

        ULONG64 pa = (ULONG64)basePa.QuadPart;
        BrcmNvmeZeroUncached(ptr, 14U * BRCMNVME_PAGE_SIZE);

        DevExt->AdminSqVa          = (volatile BRCMNVME_SQE *)(ptr + 0U * BRCMNVME_PAGE_SIZE);
        DevExt->AdminSqPa          = pa + 0U * BRCMNVME_PAGE_SIZE;
        DevExt->AdminCqVa          = (volatile BRCMNVME_CQE *)(ptr + 1U * BRCMNVME_PAGE_SIZE);
        DevExt->AdminCqPa          = pa + 1U * BRCMNVME_PAGE_SIZE;
        DevExt->IoQueues[0].QueueId = 1U;
        DevExt->IoQueues[0].SqVa   = (volatile BRCMNVME_SQE *)(ptr + 2U * BRCMNVME_PAGE_SIZE);
        DevExt->IoQueues[0].SqPa   = pa + 2U * BRCMNVME_PAGE_SIZE;
        DevExt->IoQueues[0].CqVa   = (volatile BRCMNVME_CQE *)(ptr + 3U * BRCMNVME_PAGE_SIZE);
        DevExt->IoQueues[0].CqPa   = pa + 3U * BRCMNVME_PAGE_SIZE;
        DevExt->AdminBufVa         = (volatile UCHAR *)(ptr + 4U * BRCMNVME_PAGE_SIZE);
        DevExt->AdminBufPa         = pa + 4U * BRCMNVME_PAGE_SIZE;

        DevExt->DesiredIoQueues     = 1U;
        DevExt->ActiveIoQueues      = 1U;
        DevExt->MaxSlots            = BRCMNVME_DUMP_SLOTS;
        DevExt->MaxXferBytes        = BRCMNVME_DUMP_MAX_XFER;
        DevExt->CachedBounceEnabled = FALSE;

        DevExt->Slots[0].PrpListVa      = (volatile VOID *)(ptr + 5U * BRCMNVME_PAGE_SIZE);
        DevExt->Slots[0].PrpListPa      = pa + 5U * BRCMNVME_PAGE_SIZE;
        DevExt->Slots[0].DataVa         = (volatile VOID *)(ptr + 6U * BRCMNVME_PAGE_SIZE);
        DevExt->Slots[0].DataPa         = pa + 6U * BRCMNVME_PAGE_SIZE;
        DevExt->Slots[0].DataAllocBytes = BRCMNVME_DUMP_MAX_XFER;
        DevExt->Slots[0].DataAllocated  = FALSE;
        DevExt->Slots[0].UncachedSlot   = TRUE;

        volatile __int64 *prpList = (volatile __int64 *)DevExt->Slots[0].PrpListVa;
        ULONG maxPages = DevExt->MaxXferBytes / BRCMNVME_PAGE_SIZE;
        for (p = 1; p < maxPages; p++) {
            __iso_volatile_store64(&prpList[p - 1], (__int64)(DevExt->Slots[0].DataPa + ((ULONG64)p * BRCMNVME_PAGE_SIZE)));
        }
        BrcmNvmePartitionSlotsAcrossQueues(DevExt);
        BRCMNVME_DSB_SY();
        return TRUE;
    }

    //
    // Normal operating mode:
    //   - Control rings & PRP lists: 152 pages (608 KB) MmNonCached
    //       Page   0       : ASQ (4 KB)
    //       Page   1       : ACQ (4 KB)
    //       Page   2       : AdminBuf (4 KB)
    //       Pages  3..10   : 4 x IOSQ (4 * 8 KB, 128 * 64 B each)
    //       Pages 11..14   : 4 x IOCQ (4 * 4 KB, 128 * 16 B each)
    //       Pages 15..142  : PrpList[0..127] (128 * 4 KB)
    //       Page  143      : DumpMode self-test PRP list (4 KB)
    //       Pages 144..151 : DumpMode self-test data buffer (32 KB)
    //   - Data bounce pool: 128 x 256 KB (32 MB) MmCached with explicit DC CVAC / DC IVAC
    //     (graceful ladder fallback to 128/64 x 128 KB if contiguous RAM is scarce)
    //
    PVOID ctrlVa = NULL;
    ULONG64 ctrlPa = 0;
    USHORT maxCtrlSlots = BRCMNVME_NORMAL_SLOTS;
    SIZE_T ctrlBytes = BRCMNVME_CTRL_BYTES_NORMAL;
    if (!BrcmNvmeAllocUncachedChunk(DevExt, ctrlBytes, &ctrlVa, &ctrlPa)) {
        maxCtrlSlots = BRCMNVME_FALLBACK_SLOTS;
        ctrlBytes = ((SIZE_T)BRCMNVME_CTRL_PRP_BASE_PAGE + (SIZE_T)maxCtrlSlots + 1ULL + (SIZE_T)BRCMNVME_DUMP_TEST_DATA_PAGES) *
                    (SIZE_T)BRCMNVME_PAGE_SIZE;
        if (!BrcmNvmeAllocUncachedChunk(DevExt, ctrlBytes, &ctrlVa, &ctrlPa)) {
            return FALSE;
        }
    }

    DevExt->CtrlAllocVa    = ctrlVa;
    DevExt->CtrlAllocBytes = ctrlBytes;

    PUCHAR ptr = (PUCHAR)ctrlVa;
    DevExt->AdminSqVa  = (volatile BRCMNVME_SQE *)(ptr + 0U * BRCMNVME_PAGE_SIZE);
    DevExt->AdminSqPa  = ctrlPa + 0U * BRCMNVME_PAGE_SIZE;
    DevExt->AdminCqVa  = (volatile BRCMNVME_CQE *)(ptr + 1U * BRCMNVME_PAGE_SIZE);
    DevExt->AdminCqPa  = ctrlPa + 1U * BRCMNVME_PAGE_SIZE;
    DevExt->AdminBufVa = (volatile UCHAR *)(ptr + 2U * BRCMNVME_PAGE_SIZE);
    DevExt->AdminBufPa = ctrlPa + 2U * BRCMNVME_PAGE_SIZE;

    for (USHORT q = 0; q < BRCMNVME_MAX_IO_QUEUES; q++) {
        SIZE_T sqOff = ((SIZE_T)BRCMNVME_CTRL_QUEUE_BASE_PAGE + ((SIZE_T)q * (SIZE_T)BRCMNVME_IOSQ_PAGES_PER_QUEUE)) *
                       (SIZE_T)BRCMNVME_PAGE_SIZE;
        SIZE_T cqOff = ((SIZE_T)BRCMNVME_CTRL_IOCQ_BASE_PAGE + ((SIZE_T)q * (SIZE_T)BRCMNVME_IOCQ_PAGES_PER_QUEUE)) *
                       (SIZE_T)BRCMNVME_PAGE_SIZE;
        DevExt->IoQueues[q].QueueId = (USHORT)(q + 1U);
        DevExt->IoQueues[q].SqVa    = (volatile BRCMNVME_SQE *)(ptr + sqOff);
        DevExt->IoQueues[q].SqPa    = ctrlPa + (ULONG64)sqOff;
        DevExt->IoQueues[q].CqVa    = (volatile BRCMNVME_CQE *)(ptr + cqOff);
        DevExt->IoQueues[q].CqPa    = ctrlPa + (ULONG64)cqOff;
    }

    ULONG slotBytes = BRCMNVME_NORMAL_MAX_XFER;
    USHORT allocatedSlots = 0;

    for (i = 0; i < maxCtrlSlots; i++) {
        PVOID dataVa = NULL;
        ULONG64 dataPa = 0;
        if (!BrcmNvmeAllocCachedChunk(DevExt, slotBytes, &dataVa, &dataPa)) {
            break;
        }
        DevExt->Slots[i].DataVa         = (volatile VOID *)dataVa;
        DevExt->Slots[i].DataPa         = dataPa;
        DevExt->Slots[i].DataAllocBytes = slotBytes;
        DevExt->Slots[i].DataAllocated  = TRUE;
        allocatedSlots++;
    }

    if (allocatedSlots < BRCMNVME_FALLBACK_SLOTS) {
        // Free partial 256 KB slots and retry with 128 KB chunks
        for (i = 0; i < allocatedSlots; i++) {
            if (DevExt->Slots[i].DataAllocated && DevExt->Slots[i].DataVa != NULL) {
                StorPortFreeContiguousMemorySpecifyCache(
                    DevExt,
                    (PVOID)DevExt->Slots[i].DataVa,
                    DevExt->Slots[i].DataAllocBytes,
                    MmCached);
            }
            DevExt->Slots[i].DataVa         = NULL;
            DevExt->Slots[i].DataPa         = 0;
            DevExt->Slots[i].DataAllocBytes = 0;
            DevExt->Slots[i].DataAllocated  = FALSE;
        }

        slotBytes = BRCMNVME_FALLBACK_MAX_XFER;
        allocatedSlots = 0;
        for (i = 0; i < maxCtrlSlots; i++) {
            PVOID dataVa = NULL;
            ULONG64 dataPa = 0;
            if (!BrcmNvmeAllocCachedChunk(DevExt, slotBytes, &dataVa, &dataPa)) {
                break;
            }
            DevExt->Slots[i].DataVa         = (volatile VOID *)dataVa;
            DevExt->Slots[i].DataPa         = dataPa;
            DevExt->Slots[i].DataAllocBytes = slotBytes;
            DevExt->Slots[i].DataAllocated  = TRUE;
            allocatedSlots++;
        }
    }

    if (allocatedSlots == 0) {
        BrcmNvmeFreeDmaResources(DevExt);
        return FALSE;
    }

    ULONG maxPages = slotBytes / BRCMNVME_PAGE_SIZE;
    for (i = 0; i < allocatedSlots; i++) {
        SIZE_T prpOff = (SIZE_T)(BRCMNVME_CTRL_PRP_BASE_PAGE + (ULONG64)i) * (SIZE_T)BRCMNVME_PAGE_SIZE;
        DevExt->Slots[i].PrpListVa    = (volatile VOID *)(ptr + prpOff);
        DevExt->Slots[i].PrpListPa    = ctrlPa + (ULONG64)prpOff;
        DevExt->Slots[i].UncachedSlot = FALSE;

        volatile __int64 *prpList = (volatile __int64 *)DevExt->Slots[i].PrpListVa;
        ULONG64 dataPa = DevExt->Slots[i].DataPa;
        for (p = 1; p < maxPages; p++) {
            __iso_volatile_store64(&prpList[p - 1], (__int64)(dataPa + ((ULONG64)p * BRCMNVME_PAGE_SIZE)));
        }
    }

    //
    // Dedicated MmNonCached 32 KB buffer + 4 KB PRP list for VHDX-safe DumpMode self-test
    //
    {
        SIZE_T dumpPrpOff  = (SIZE_T)(BRCMNVME_CTRL_PRP_BASE_PAGE + (ULONG64)maxCtrlSlots) * (SIZE_T)BRCMNVME_PAGE_SIZE;
        SIZE_T dumpDataOff = dumpPrpOff + (SIZE_T)BRCMNVME_PAGE_SIZE;
        DevExt->DumpTestPrpVa  = (volatile VOID *)(ptr + dumpPrpOff);
        DevExt->DumpTestPrpPa  = ctrlPa + (ULONG64)dumpPrpOff;
        DevExt->DumpTestDataVa = (volatile VOID *)(ptr + dumpDataOff);
        DevExt->DumpTestDataPa = ctrlPa + (ULONG64)dumpDataOff;

        volatile __int64 *dumpPrpList = (volatile __int64 *)DevExt->DumpTestPrpVa;
        for (p = 1; p < BRCMNVME_DUMP_TEST_DATA_PAGES; p++) {
            __iso_volatile_store64(
                &dumpPrpList[p - 1],
                (__int64)(DevExt->DumpTestDataPa + ((ULONG64)p * BRCMNVME_PAGE_SIZE)));
        }
    }

    BRCMNVME_DSB_SY();

    ULONG procCount = 1U;
    if (StorPortGetProcessorCount(DevExt, &procCount) != STOR_STATUS_SUCCESS || procCount == 0U) {
        procCount = BRCMNVME_MAX_IO_QUEUES;
    }
    if (procCount > BRCMNVME_MAX_IO_QUEUES) {
        procCount = BRCMNVME_MAX_IO_QUEUES;
    }
    if (procCount > allocatedSlots) {
        procCount = allocatedSlots;
    }

    DevExt->DesiredIoQueues     = (USHORT)procCount;
    DevExt->ActiveIoQueues      = 1U;
    DevExt->MaxXferBytes        = slotBytes;
    DevExt->MaxSlots            = allocatedSlots;
    DevExt->CachedBounceEnabled = TRUE;
    BrcmNvmePartitionSlotsAcrossQueues(DevExt);
    return TRUE;
}

// ============================================================================
// Polled Admin Command Execution & Controller Hardware Bring-Up
// ============================================================================

static BOOLEAN
BrcmNvmeWaitReady(
    _In_ PBRCMNVME_EXT DevExt,
    _In_ BOOLEAN ExpectReady
    )
{
    ULONG waitedUs = 0;
    ULONG limitUs = DevExt->TimeoutMs * 1000U;
    if (limitUs < 5000000U) {
        limitUs = 5000000U;
    }

    while (waitedUs < limitUs) {
        ULONG csts = BrcmNvmeReadReg32(DevExt, NVME_REG_CSTS);
        if (csts == 0xFFFFFFFFU) {
            return FALSE;
        }
        if ((csts & NVME_CSTS_CFS) != 0 && ExpectReady) {
            return FALSE;
        }
        BOOLEAN isReady = ((csts & NVME_CSTS_RDY) != 0);
        if (isReady == ExpectReady) {
            return TRUE;
        }
        StorPortStallExecution(100);
        waitedUs += 100;
    }

    return FALSE;
}

static BOOLEAN
BrcmNvmeSubmitAdminPolled(
    _Inout_ PBRCMNVME_EXT DevExt,
    _Inout_ PBRCMNVME_SQE Sqe,
    _Out_opt_ PULONG OutDw0,
    _Out_opt_ PUSHORT OutStatus
    )
{
    USHORT cid = ++DevExt->AdminNextCid;
    if (cid == 0) {
        cid = ++DevExt->AdminNextCid;
    }
    Sqe->CommandId = cid;

    USHORT tail = DevExt->AdminSqTail;
    BrcmNvmeWriteSqeUncached(&DevExt->AdminSqVa[tail], Sqe);

    tail++;
    if (tail >= BRCMNVME_ADMIN_QUEUE_DEPTH) {
        tail = 0;
    }
    DevExt->AdminSqTail = tail;
    BrcmNvmeRingSqDoorbell(DevExt, 0, tail);

    ULONG waitedUs = 0;
    ULONG limitUs = 5000000U; // 5 seconds max for admin command
    while (waitedUs < limitUs) {
        BRCMNVME_DSB_SY();
        volatile BRCMNVME_CQE *cqe = &DevExt->AdminCqVa[DevExt->AdminCqHead];
        USHORT statusPhase = (USHORT)__iso_volatile_load16((const volatile __int16 *)&cqe->StatusPhase);

        if ((statusPhase & 1U) == (USHORT)DevExt->AdminCqPhase) {
            BRCMNVME_DMB_SY();
            ULONG dw0 = (ULONG)__iso_volatile_load32((const volatile __int32 *)&cqe->Dw0);
            USHORT rxCid = (USHORT)__iso_volatile_load16((const volatile __int16 *)&cqe->CommandId);
            USHORT statusCode = (USHORT)((statusPhase >> 1) & 0x7FFU);

            DevExt->AdminCqHead++;
            if (DevExt->AdminCqHead >= BRCMNVME_ADMIN_QUEUE_DEPTH) {
                DevExt->AdminCqHead = 0;
                DevExt->AdminCqPhase ^= 1U;
            }
            BrcmNvmeRingCqDoorbell(DevExt, 0, DevExt->AdminCqHead);

            if (OutDw0 != NULL) {
                *OutDw0 = dw0;
            }
            if (OutStatus != NULL) {
                *OutStatus = statusCode;
            }
            return (rxCid == cid && statusCode == 0);
        }

        StorPortStallExecution(20);
        waitedUs += 20;
    }

    if (OutStatus != NULL) {
        *OutStatus = 0xFFFFU;
    }
    return FALSE;
}

static VOID
BrcmNvmeEnablePciConfig(
    _In_ PBRCMNVME_EXT DevExt,
    _In_ PPORT_CONFIGURATION_INFORMATION ConfigInfo
    )
{
    USHORT pciCmd = 0;
    ULONG bytesRead = StorPortGetBusData(
        DevExt,
        PCIConfiguration,
        ConfigInfo->SystemIoBusNumber,
        ConfigInfo->SlotNumber,
        &pciCmd,
        sizeof(pciCmd));

    if (bytesRead == sizeof(pciCmd) && pciCmd != 0xFFFFU) {
        USHORT desired = (USHORT)((pciCmd | BRCMNVME_PCI_CMD_MEM_SPACE | BRCMNVME_PCI_CMD_BUS_MASTER) &
                                  ~BRCMNVME_PCI_CMD_INTX_DISABLE);
        if (desired != pciCmd) {
            StorPortSetBusDataByOffset(
                DevExt,
                PCIConfiguration,
                ConfigInfo->SystemIoBusNumber,
                ConfigInfo->SlotNumber,
                &desired,
                BRCMNVME_PCI_COMMAND_OFFSET,
                sizeof(desired));
        }
    }
}

static VOID
BrcmNvmeUpdateSmartFromAdminBuf(
    _Inout_ PBRCMNVME_EXT DevExt
    )
{
    BrcmNvmeCopyFromUncached(DevExt->SmartLog, DevExt->AdminBufVa, sizeof(DevExt->SmartLog));
    DevExt->SmartCritWarn = DevExt->SmartLog[0];
    USHORT tempK = *(const UNALIGNED USHORT *)&DevExt->SmartLog[1];
    if (tempK >= 273U && tempK <= 400U) {
        DevExt->TempCelsius = (UCHAR)(tempK - 273U);
    } else if (DevExt->TempCelsius == 0) {
        DevExt->TempCelsius = 35U;
    }
    DevExt->AvailableSpare = DevExt->SmartLog[3];
    DevExt->PercentageUsed = DevExt->SmartLog[5];
    DevExt->SmartLogValid  = TRUE;
    InterlockedIncrement(&DevExt->SmartRefreshCount);
}

static BOOLEAN
BrcmNvmeInitControllerHardware(
    _Inout_ PBRCMNVME_EXT DevExt
    )
{
    BRCMNVME_SQE sqe;
    ULONG capLo = BrcmNvmeReadReg32(DevExt, NVME_REG_CAP_LO);
    ULONG capHi = BrcmNvmeReadReg32(DevExt, NVME_REG_CAP_HI);

    if (capLo == 0xFFFFFFFFU || (capLo == 0 && capHi == 0)) {
        return FALSE;
    }

    USHORT mqes = (USHORT)((capLo & 0xFFFFU) + 1U);
    ULONG toUnits = (capLo >> 24) & 0xFFU;
    ULONG dstrd = capHi & 0x0FU;
    ULONG mpsmin = (capHi >> 16) & 0x0FU;

    if (mpsmin > 0) {
        // Controller requires > 4 KB minimum host page size
        return FALSE;
    }

    DevExt->DoorbellStride = 4U << dstrd;
    DevExt->TimeoutMs = (toUnits > 0) ? (toUnits * 500U) : 5000U;
    if (DevExt->TimeoutMs < 5000U) {
        DevExt->TimeoutMs = 5000U;
    }

    InterlockedExchange(&DevExt->ControllerShutdownComplete, 0);
    InterlockedExchange(&DevExt->ResetState, (LONG)BrcmResetIdle);
    DevExt->ResetAdminCmdPending = FALSE;
    DevExt->AdminSmartPending    = FALSE;
    DevExt->SmartTickCounter     = 0;

    //
    // Mask all interrupts during controller reset & admin bring-up
    //
    BrcmNvmeWriteReg32(DevExt, NVME_REG_INTMS, 0xFFFFFFFFU);

    ULONG cc = BrcmNvmeReadReg32(DevExt, NVME_REG_CC);
    if ((cc & NVME_CC_EN) != 0) {
        cc &= ~(NVME_CC_EN | NVME_CC_SHN_MASK);
        BrcmNvmeWriteReg32(DevExt, NVME_REG_CC, cc);
        if (!BrcmNvmeWaitReady(DevExt, FALSE)) {
            return FALSE;
        }
    }

    //
    // Reset admin & I/O queue memory and pointers
    //
    BrcmNvmeZeroUncached((volatile VOID *)DevExt->AdminSqVa, BRCMNVME_PAGE_SIZE);
    BrcmNvmeZeroUncached((volatile VOID *)DevExt->AdminCqVa, BRCMNVME_PAGE_SIZE);
    USHORT maxAllocQ = DevExt->DumpMode ? 1U : BRCMNVME_MAX_IO_QUEUES;
    for (USHORT q = 0; q < maxAllocQ; q++) {
        if (DevExt->IoQueues[q].SqVa != NULL) {
            BrcmNvmeZeroUncached(
                (volatile VOID *)DevExt->IoQueues[q].SqVa,
                DevExt->DumpMode ? BRCMNVME_PAGE_SIZE : (BRCMNVME_IOSQ_PAGES_PER_QUEUE * BRCMNVME_PAGE_SIZE));
        }
        if (DevExt->IoQueues[q].CqVa != NULL) {
            BrcmNvmeZeroUncached((volatile VOID *)DevExt->IoQueues[q].CqVa, BRCMNVME_PAGE_SIZE);
        }
        DevExt->IoQueues[q].SqLock   = 0;
        DevExt->IoQueues[q].SqTail   = 0;
        DevExt->IoQueues[q].CqHead   = 0;
        DevExt->IoQueues[q].CqPhase  = 1;
        DevExt->IoQueues[q].CqUnrung = 0;
    }

    DevExt->AdminSqTail          = 0;
    DevExt->AdminCqHead          = 0;
    DevExt->AdminCqPhase         = 1;
    DevExt->AdminNextCid         = 1;
    DevExt->CqPollRr             = 0;
    DevExt->ConsecutiveDpcYields = 0;
    DevExt->SpuriousIrqCount     = 0;

    ULONG aqa = ((BRCMNVME_ADMIN_QUEUE_DEPTH - 1U) << 16) | (BRCMNVME_ADMIN_QUEUE_DEPTH - 1U);
    BrcmNvmeWriteReg32(DevExt, NVME_REG_AQA, aqa);
    BrcmNvmeWriteReg32(DevExt, NVME_REG_ASQ_LO, (ULONG)(DevExt->AdminSqPa & 0xFFFFFFFFULL));
    BrcmNvmeWriteReg32(DevExt, NVME_REG_ASQ_HI, (ULONG)(DevExt->AdminSqPa >> 32));
    BrcmNvmeWriteReg32(DevExt, NVME_REG_ACQ_LO, (ULONG)(DevExt->AdminCqPa & 0xFFFFFFFFULL));
    BrcmNvmeWriteReg32(DevExt, NVME_REG_ACQ_HI, (ULONG)(DevExt->AdminCqPa >> 32));

    cc = NVME_CC_IOCQES_16B | NVME_CC_IOSQES_64B | NVME_CC_AMS_RR |
         NVME_CC_MPS_4K | NVME_CC_CSS_NVM | NVME_CC_EN;
    BrcmNvmeWriteReg32(DevExt, NVME_REG_CC, cc);

    if (!BrcmNvmeWaitReady(DevExt, TRUE)) {
        return FALSE;
    }

    //
    // 1. Identify Controller (CNS = 0x01) -> cached directly in DevExt->IdentifyController (4 KB)
    //
    BrcmNvmeZeroUncached(DevExt->AdminBufVa, BRCMNVME_PAGE_SIZE);
    RtlZeroMemory(&sqe, sizeof(sqe));
    sqe.Opcode = NVME_ADMIN_IDENTIFY;
    sqe.Prp1   = DevExt->AdminBufPa;
    sqe.Cdw10  = 0x01U; // CNS = Identify Controller

    if (!BrcmNvmeSubmitAdminPolled(DevExt, &sqe, NULL, NULL)) {
        return FALSE;
    }

    BrcmNvmeCopyFromUncached(
        DevExt->IdentifyController,
        DevExt->AdminBufVa,
        sizeof(DevExt->IdentifyController));

    RtlCopyMemory(DevExt->SerialNumber, &DevExt->IdentifyController[4], 20);
    RtlCopyMemory(DevExt->ModelNumber,  &DevExt->IdentifyController[24], 40);
    RtlCopyMemory(DevExt->FirmwareRev,  &DevExt->IdentifyController[64], 8);

    UCHAR mdts = DevExt->IdentifyController[77];
    if (mdts != 0 && mdts < 20) {
        ULONG ctrlMaxBytes = (1U << mdts) * BRCMNVME_PAGE_SIZE;
        if (ctrlMaxBytes < DevExt->MaxXferBytes) {
            DevExt->MaxXferBytes = ctrlMaxBytes;
        }
    }

    ULONG nn = *(const UNALIGNED ULONG *)&DevExt->IdentifyController[516];
    if (nn == 0) {
        nn = 1;
    }
    USHORT oncs = *(const UNALIGNED USHORT *)&DevExt->IdentifyController[520];
    DevExt->ApstSupported   = ((DevExt->IdentifyController[265] & 0x01U) != 0);
    DevExt->WctempKelvin    = *(const UNALIGNED USHORT *)&DevExt->IdentifyController[266];
    DevExt->CctempKelvin    = *(const UNALIGNED USHORT *)&DevExt->IdentifyController[268];
    DevExt->HmbPrePages     = *(const UNALIGNED ULONG  *)&DevExt->IdentifyController[272];
    DevExt->HmbMinPages     = *(const UNALIGNED ULONG  *)&DevExt->IdentifyController[276];
    DevExt->HmbMinDescPages = *(const UNALIGNED USHORT *)&DevExt->IdentifyController[332];
    DevExt->HmbMaxDescs     = *(const UNALIGNED USHORT *)&DevExt->IdentifyController[334];
    DevExt->SupportsDsm     = ((oncs & 0x0004U) != 0);
    DevExt->VwcPresent      = ((DevExt->IdentifyController[525] & 0x01U) != 0);

    //
    // 2. Identify Namespace (CNS = 0x00) - probe NSID 1..min(nn, 16) -> cached in DevExt->IdentifyNamespace (4 KB)
    //
    ULONG maxProbe = (nn > 16U) ? 16U : nn;
    ULONG foundNsid = 0;
    for (ULONG nsid = 1; nsid <= maxProbe; nsid++) {
        BrcmNvmeZeroUncached(DevExt->AdminBufVa, BRCMNVME_PAGE_SIZE);
        RtlZeroMemory(&sqe, sizeof(sqe));
        sqe.Opcode = NVME_ADMIN_IDENTIFY;
        sqe.Nsid   = nsid;
        sqe.Prp1   = DevExt->AdminBufPa;
        sqe.Cdw10  = 0x00U; // CNS = Identify Namespace

        if (!BrcmNvmeSubmitAdminPolled(DevExt, &sqe, NULL, NULL)) {
            continue;
        }

        BrcmNvmeCopyFromUncached(
            DevExt->IdentifyNamespace,
            DevExt->AdminBufVa,
            sizeof(DevExt->IdentifyNamespace));
        ULONG64 nsze = *(const UNALIGNED ULONG64 *)&DevExt->IdentifyNamespace[0];
        if (nsze == 0) {
            continue;
        }

        UCHAR nlbaf = DevExt->IdentifyNamespace[25];
        UCHAR flbas = DevExt->IdentifyNamespace[26];
        UCHAR lbafIdx = (nlbaf >= 16U)
            ? (UCHAR)((flbas & 0x0FU) | ((flbas & 0x60U) >> 1))
            : (UCHAR)(flbas & 0x0FU);
        if (lbafIdx > nlbaf || lbafIdx >= 16U) {
            lbafIdx = 0;
        }

        const BRCMNVME_LBAF *lbaf = (const BRCMNVME_LBAF *)&DevExt->IdentifyNamespace[128 + (ULONG)lbafIdx * sizeof(BRCMNVME_LBAF)];
        if (lbaf->Lbads < 9U || lbaf->Lbads > 12U) {
            continue;
        }

        foundNsid            = nsid;
        DevExt->TotalBlocks  = nsze;
        DevExt->SectorShift  = lbaf->Lbads;
        DevExt->SectorSize   = 1U << lbaf->Lbads;
        RtlCopyMemory(DevExt->Nguid, &DevExt->IdentifyNamespace[104], 16);
        RtlCopyMemory(DevExt->Eui64, &DevExt->IdentifyNamespace[120], 8);
        break;
    }

    if (foundNsid == 0 || DevExt->TotalBlocks == 0) {
        return FALSE;
    }
    DevExt->ActiveNsid    = foundNsid;
    DevExt->IdentifyValid = TRUE;

    //
    // 3. Configure Power State 0, APST=Off (safe mode without L1.2 CLKREQ#),
    //    Queue Count, Volatile Write Cache, and initial SMART snapshot
    //
    RtlZeroMemory(&sqe, sizeof(sqe));
    sqe.Opcode = NVME_ADMIN_SET_FEATURES;
    sqe.Cdw10  = NVME_FEAT_POWER_MGMT;
    sqe.Cdw11  = 0U; // PS0 (full operational power state)
    (VOID)BrcmNvmeSubmitAdminPolled(DevExt, &sqe, NULL, NULL);

    if (DevExt->ApstSupported) {
        // Prevent autonomous PS3/PS4 deep sleep on M.2 HATs without ASPM L1.2
        RtlZeroMemory(&sqe, sizeof(sqe));
        sqe.Opcode = NVME_ADMIN_SET_FEATURES;
        sqe.Cdw10  = NVME_FEAT_APST;
        sqe.Cdw11  = 0U; // APSTE = 0
        (VOID)BrcmNvmeSubmitAdminPolled(DevExt, &sqe, NULL, NULL);
    }

    USHORT reqQueues = DevExt->DumpMode ? 1U : DevExt->DesiredIoQueues;
    if (reqQueues == 0U || reqQueues > BRCMNVME_MAX_IO_QUEUES) {
        reqQueues = 1U;
    }
    ULONG numQDw0 = 0U;
    RtlZeroMemory(&sqe, sizeof(sqe));
    sqe.Opcode = NVME_ADMIN_SET_FEATURES;
    sqe.Cdw10  = NVME_FEAT_NUM_QUEUES;
    sqe.Cdw11  = ((ULONG)(reqQueues - 1U) << 16) | (ULONG)(reqQueues - 1U);
    USHORT grantedQueues = 1U;
    if (BrcmNvmeSubmitAdminPolled(DevExt, &sqe, &numQDw0, NULL)) {
        ULONG gSq = (numQDw0 & 0xFFFFU) + 1U;
        ULONG gCq = ((numQDw0 >> 16) & 0xFFFFU) + 1U;
        ULONG gMin = (gSq < gCq) ? gSq : gCq;
        if (gMin > (ULONG)reqQueues) {
            gMin = (ULONG)reqQueues;
        }
        if (gMin >= 1U) {
            grantedQueues = (USHORT)gMin;
        }
    }

    if (DevExt->VwcPresent) {
        RtlZeroMemory(&sqe, sizeof(sqe));
        sqe.Opcode = NVME_ADMIN_SET_FEATURES;
        sqe.Cdw10  = NVME_FEAT_VOLATILE_WRITE_CACHE;
        sqe.Cdw11  = 1U; // Enable volatile write cache
        DevExt->VwcEnabled = BrcmNvmeSubmitAdminPolled(DevExt, &sqe, NULL, NULL);
    }

    if (!DevExt->DumpMode) {
        BrcmNvmeEnsureHmbAllocated(DevExt);
        if (DevExt->HmbAllocated && DevExt->HmbDescPa != 0ULL && DevExt->HmbDescCount > 0U) {
            RtlZeroMemory(&sqe, sizeof(sqe));
            sqe.Opcode = NVME_ADMIN_SET_FEATURES;
            sqe.Cdw10  = NVME_FEAT_HOST_MEM_BUF;
            sqe.Cdw11  = 0x00000001U; // EHM = 1 (Enable Host Memory), MR = 0
            sqe.Cdw12  = DevExt->HmbTotalPages;
            sqe.Cdw13  = (ULONG)(DevExt->HmbDescPa & 0xFFFFFFFFULL);
            sqe.Cdw14  = (ULONG)(DevExt->HmbDescPa >> 32);
            sqe.Cdw15  = DevExt->HmbDescCount;
            DevExt->HmbEnabled = BrcmNvmeSubmitAdminPolled(DevExt, &sqe, NULL, NULL);
        }
    }

    if (!DevExt->DumpMode) {
        // Read initial SMART / Health Information Log (LID = 0x02, 512 bytes = 127 dwords 0-based)
        BrcmNvmeZeroUncached(DevExt->AdminBufVa, 512U);
        RtlZeroMemory(&sqe, sizeof(sqe));
        sqe.Opcode = NVME_ADMIN_GET_LOG_PAGE;
        sqe.Nsid   = 0xFFFFFFFFU;
        sqe.Prp1   = DevExt->AdminBufPa;
        sqe.Cdw10  = (127U << 16) | 0x02U;
        if (BrcmNvmeSubmitAdminPolled(DevExt, &sqe, NULL, NULL)) {
            BrcmNvmeUpdateSmartFromAdminBuf(DevExt);
        } else {
            DevExt->TempCelsius = 35U;
        }
    }

    //
    // 4 & 5. Create Per-Core I/O Completion & Submission Queue pairs (QID = 1..ActiveIoQueues).
    //        Per NVMe Spec 7.5.1, all CQs use IV = 0, IEN = 1 for pin-based INTx (GSI 251).
    //
    USHORT desiredDepth = DevExt->DumpMode ? BRCMNVME_DUMP_IO_QUEUE_DEPTH : BRCMNVME_NORMAL_IO_QUEUE_DEPTH;
    if (desiredDepth > mqes) {
        desiredDepth = mqes;
    }
    if (desiredDepth < 2U) {
        return FALSE;
    }
    DevExt->IoQueueDepth = desiredDepth;

    USHORT createdQueues = 0;
    for (USHORT q = 0; q < grantedQueues; q++) {
        USHORT qid = (USHORT)(q + 1U);
        PBRCMNVME_IO_QUEUE ioq = &DevExt->IoQueues[q];
        ioq->QueueId = qid;

        RtlZeroMemory(&sqe, sizeof(sqe));
        sqe.Opcode = NVME_ADMIN_CREATE_CQ;
        sqe.Prp1   = ioq->CqPa;
        sqe.Cdw10  = ((ULONG)(desiredDepth - 1U) << 16) | (ULONG)qid; // QSIZE | QID
        sqe.Cdw11  = 0x00000003U;                                     // IV=0, IEN=1, PC=1
        if (!BrcmNvmeSubmitAdminPolled(DevExt, &sqe, NULL, NULL)) {
            if (q == 0U) {
                return FALSE;
            }
            break;
        }

        RtlZeroMemory(&sqe, sizeof(sqe));
        sqe.Opcode = NVME_ADMIN_CREATE_SQ;
        sqe.Prp1   = ioq->SqPa;
        sqe.Cdw10  = ((ULONG)(desiredDepth - 1U) << 16) | (ULONG)qid; // QSIZE | QID
        sqe.Cdw11  = ((ULONG)qid << 16) | 0x00000001U;                // CQID=qid | PC=1
        if (!BrcmNvmeSubmitAdminPolled(DevExt, &sqe, NULL, NULL)) {
            if (q == 0U) {
                return FALSE;
            }
            break;
        }
        createdQueues++;
    }

    if (createdQueues == 0U) {
        return FALSE;
    }
    DevExt->ActiveIoQueues = createdQueues;
    ULONG maxTotalQCap = (ULONG)createdQueues * (ULONG)(desiredDepth - 1U);
    if ((ULONG)DevExt->MaxSlots > maxTotalQCap) {
        DevExt->MaxSlots = (USHORT)maxTotalQCap;
    }
    BrcmNvmePartitionSlotsAcrossQueues(DevExt);

    DevExt->Initialized  = TRUE;
    DevExt->ShuttingDown = FALSE;

    if (DevExt->AdapterPaused) {
        DevExt->AdapterPaused = FALSE;
        StorPortResume(DevExt);
    }

    //
    // Unmask Interrupt Vector 0 (legacy INTx) and arm 50 ms watchdog timer
    //
    BrcmNvmeWriteReg32(DevExt, NVME_REG_INTMC, 0x00000001U);
    if (!DevExt->DumpMode) {
        StorPortNotification(RequestTimerCall, DevExt, BrcmNvmeWatchdogTimer, BRCMNVME_WATCHDOG_US);
    }
    return TRUE;
}

static VOID
BrcmNvmeFlushControllerPolled(
    _Inout_ PBRCMNVME_EXT DevExt
    )
{
    PBRCMNVME_IO_QUEUE ioq = &DevExt->IoQueues[0];
    if (!DevExt->VwcEnabled ||
        ioq->SqVa == NULL ||
        ioq->CqVa == NULL ||
        DevExt->ActiveNsid == 0 ||
        DevExt->IoQueueDepth == 0) {
        return;
    }

    ULONG csts = BrcmNvmeReadReg32(DevExt, NVME_REG_CSTS);
    if (csts == 0xFFFFFFFFU || (csts & (NVME_CSTS_RDY | NVME_CSTS_CFS)) != NVME_CSTS_RDY) {
        return;
    }

    BRCMNVME_SQE sqe;
    RtlZeroMemory(&sqe, sizeof(sqe));
    sqe.Opcode    = NVME_OPC_FLUSH;
    sqe.CommandId = 0xFFFEU;
    sqe.Nsid      = DevExt->ActiveNsid;

    USHORT tail = ioq->SqTail;
    BrcmNvmeWriteSqeUncached(&ioq->SqVa[tail], &sqe);
    tail++;
    if (tail >= DevExt->IoQueueDepth) {
        tail = 0;
    }
    ioq->SqTail = tail;
    BrcmNvmeRingSqDoorbell(DevExt, ioq->QueueId, tail);

    for (ULONG waitedUs = 0; waitedUs < 500000U; waitedUs += 50U) {
        BRCMNVME_DSB_SY();
        volatile BRCMNVME_CQE *cqe = &ioq->CqVa[ioq->CqHead];
        USHORT statusPhase = (USHORT)__iso_volatile_load16((const volatile __int16 *)&cqe->StatusPhase);
        if ((statusPhase & 1U) == (USHORT)ioq->CqPhase) {
            BRCMNVME_DMB_OSH();
            USHORT rxCid = (USHORT)__iso_volatile_load16((const volatile __int16 *)&cqe->CommandId);
            ioq->CqHead++;
            if (ioq->CqHead >= DevExt->IoQueueDepth) {
                ioq->CqHead = 0;
                ioq->CqPhase ^= 1U;
            }
            BrcmNvmeRingCqDoorbell(DevExt, ioq->QueueId, ioq->CqHead);
            if (rxCid == 0xFFFEU) {
                break;
            }
        } else {
            StorPortStallExecution(50);
        }
    }
}

static VOID
BrcmNvmeGracefulShutdown(
    _Inout_ PBRCMNVME_EXT DevExt
    )
{
    if (DevExt == NULL || DevExt->Bar0 == NULL) {
        return;
    }

    if (InterlockedCompareExchange(&DevExt->ControllerShutdownComplete, 1, 0) != 0) {
        return;
    }

    if (!DevExt->Initialized &&
        InterlockedCompareExchange(&DevExt->ResetState, 0, 0) == (LONG)BrcmResetIdle) {
        return;
    }

    DevExt->ShuttingDown      = TRUE;
    DevExt->AdminSmartPending = FALSE;
    InterlockedExchange(&DevExt->ResetState, (LONG)BrcmResetIdle);
    BrcmNvmeWriteReg32(DevExt, NVME_REG_INTMS, 0xFFFFFFFFU);

    //
    // Claim DpcPending = 2 so an in-flight BrcmNvmeCompletionDpc on another CPU
    // finishes cleanly before we drain IoCqVa or issue polled NVMe FLUSH + CC.SHN.
    //
    BOOLEAN ownsDpcToken = FALSE;
    for (ULONG waitDpc = 0; waitDpc < 5000U; waitDpc++) {
        LONG prev = InterlockedCompareExchange(&DevExt->DpcPending, 2, 1);
        if (prev == 1) {
            ownsDpcToken = TRUE;
            break;
        }
        if (prev == 0 && InterlockedCompareExchange(&DevExt->DpcPending, 2, 0) == 0) {
            ownsDpcToken = TRUE;
            break;
        }
        StorPortStallExecution(10);
    }

    //
    // Drain any in-flight I/O completions cleanly before issuing NVMe FLUSH + CC.SHN
    //
    if (DevExt->Initialized && DevExt->IoQueues[0].CqVa != NULL && ownsDpcToken) {
        for (ULONG waitUs = 0; waitUs < 100000U; waitUs += 50U) {
            (VOID)BrcmNvmeDrainIoCompletionsBounded(DevExt, DevExt->MaxSlots, 0ULL, 0ULL, NULL);
            BOOLEAN anyInFlight = FALSE;
            for (USHORT i = 0; i < DevExt->MaxSlots; i++) {
                LONG curSt = InterlockedCompareExchange(&DevExt->Slots[i].State, 0, 0);
                if (curSt == BrcmSlotInFlight || curSt == BrcmSlotCopying) {
                    anyInFlight = TRUE;
                    break;
                }
            }
            if (!anyInFlight) {
                break;
            }
            StorPortStallExecution(50);
        }

        BrcmNvmeFlushControllerPolled(DevExt);
    }

    InterlockedIncrement(&DevExt->ResetEpoch);
    BRCMNVME_DSB_SY();

    for (USHORT i = 0; i < DevExt->MaxSlots; i++) {
        PBRCMNVME_SLOT slot = &DevExt->Slots[i];
        LONG st = InterlockedCompareExchange(&slot->State, 0, 0);
        if (st == BrcmSlotInFlight || st == BrcmSlotCopying) {
            for (;;) {
                if (st == BrcmSlotInFlight) {
                    LONG prevSt = InterlockedCompareExchange(&slot->State, BrcmSlotCompleting, BrcmSlotInFlight);
                    if (prevSt == BrcmSlotInFlight) {
                        PVOID pendingSrb = slot->Srb;
                        BOOLEAN internalPolled = slot->InternalPolled;
                        slot->LastNvmeStatus = 0xFFFFU;
                        slot->Srb            = NULL;
                        slot->CachedBuffer   = NULL;
                        slot->DirectWritePrp1 = 0ULL;
                        slot->DirectWritePrp2 = 0ULL;
                        slot->TransferBytes  = 0;
                        slot->CopyOffset     = 0;
                        slot->Direction      = BrcmNvmeDirNone;
                        slot->IsFua          = FALSE;
                        if (!internalPolled) {
                            BrcmNvmeFreeSlot(DevExt, i);
                        }
                        if (pendingSrb != NULL) {
                            SrbSetSrbStatus(pendingSrb, SRB_STATUS_BUS_RESET);
                            StorPortNotification(RequestComplete, DevExt, pendingSrb);
                        }
                        break;
                    }
                    st = prevSt;
                    if (st == BrcmSlotCopying) {
                        continue;
                    }
                    break;
                }
                if (st == BrcmSlotCopying) {
                    LONG prevSt = InterlockedCompareExchange(&slot->State, BrcmSlotAbortedCopying, BrcmSlotCopying);
                    if (prevSt == BrcmSlotCopying) {
                        break;
                    }
                    st = prevSt;
                    if (st == BrcmSlotInFlight) {
                        continue;
                    }
                    break;
                }
                break;
            }
        } else if (st == BrcmSlotStaged) {
            if (InterlockedCompareExchange(&slot->State, BrcmSlotCompleting, BrcmSlotStaged) == BrcmSlotStaged) {
                slot->Srb             = NULL;
                slot->CachedBuffer    = NULL;
                slot->DirectWritePrp1 = 0ULL;
                slot->DirectWritePrp2 = 0ULL;
                slot->Direction       = BrcmNvmeDirNone;
                slot->TransferBytes = 0;
                slot->CopyOffset    = 0;
                slot->IsFua         = FALSE;
                BrcmNvmeFreeSlot(DevExt, i);
            }
        } else if (st == BrcmSlotBuilding) {
            (VOID)InterlockedCompareExchange(&slot->State, BrcmSlotAbortedBuilding, BrcmSlotBuilding);
        }
    }

    if (ownsDpcToken) {
        InterlockedExchange(&DevExt->DpcPending, 0);
    }

    ULONG cc = BrcmNvmeReadReg32(DevExt, NVME_REG_CC);
    if (cc != 0xFFFFFFFFU && (cc & NVME_CC_EN) != 0) {
        cc = (cc & ~NVME_CC_SHN_MASK) | NVME_CC_SHN_NORMAL;
        BrcmNvmeWriteReg32(DevExt, NVME_REG_CC, cc);

        for (ULONG waitedUs = 0; waitedUs < 2000000U; waitedUs += 100U) {
            ULONG csts = BrcmNvmeReadReg32(DevExt, NVME_REG_CSTS);
            if (csts == 0xFFFFFFFFU || (csts & NVME_CSTS_SHST_MASK) == NVME_CSTS_SHST_COMPLETE) {
                break;
            }
            StorPortStallExecution(100);
        }
    }

    DevExt->Initialized = FALSE;
    InterlockedIncrement(&DevExt->GracefulShutdownCount);

    if (DevExt->AdapterPaused) {
        DevExt->AdapterPaused = FALSE;
        StorPortResume(DevExt);
    }
}

// ============================================================================
// Sense Data & Completion Processing
// ============================================================================

static VOID
BrcmNvmeSetSense(
    _Inout_ PVOID Srb,
    _In_ UCHAR SenseKey,
    _In_ UCHAR Asc,
    _In_ UCHAR Ascq
    )
{
    PVOID senseBuf = SrbGetSenseInfoBuffer(Srb);
    UCHAR senseLen = SrbGetSenseInfoBufferLength(Srb);
    UCHAR srbStat  = SRB_STATUS_ERROR;

    SrbSetScsiStatus(Srb, SCSISTAT_CHECK_CONDITION);

    if (senseBuf != NULL && senseLen >= sizeof(SENSE_DATA)) {
        PSENSE_DATA sd = (PSENSE_DATA)senseBuf;
        RtlZeroMemory(sd, senseLen);
        sd->ErrorCode                    = 0x70U;
        sd->Valid                        = 1;
        sd->SenseKey                     = SenseKey;
        sd->AdditionalSenseLength        = sizeof(SENSE_DATA) - FIELD_OFFSET(SENSE_DATA, CommandSpecificInformation);
        sd->AdditionalSenseCode          = Asc;
        sd->AdditionalSenseCodeQualifier = Ascq;
        srbStat |= SRB_STATUS_AUTOSENSE_VALID;
    }

    SrbSetSrbStatus(Srb, srbStat);
}

static VOID
BrcmNvmeAbortCopyingSlot(
    _Inout_ PBRCMNVME_EXT DevExt,
    _In_ USHORT SlotIdx,
    _Inout_ PBRCMNVME_SLOT Slot
    )
{
    if (InterlockedCompareExchange(&Slot->State, BrcmSlotCompleting, BrcmSlotAbortedCopying) == BrcmSlotAbortedCopying) {
        PVOID pendingSrb = Slot->Srb;
        BOOLEAN internalPolled = Slot->InternalPolled;
        Slot->LastNvmeStatus  = 0xFFFFU;
        Slot->Srb             = NULL;
        Slot->CachedBuffer    = NULL;
        Slot->DirectWritePrp1 = 0ULL;
        Slot->DirectWritePrp2 = 0ULL;
        Slot->TransferBytes   = 0;
        Slot->CopyOffset     = 0;
        Slot->Direction      = BrcmNvmeDirNone;
        Slot->IsFua          = FALSE;
        if (!internalPolled) {
            BrcmNvmeFreeSlot(DevExt, SlotIdx);
        }
        if (pendingSrb != NULL) {
            SrbSetSrbStatus(pendingSrb, SRB_STATUS_BUS_RESET);
            StorPortNotification(RequestComplete, DevExt, pendingSrb);
        }
    }
}

static ULONG
BrcmNvmeDrainIoCompletionsBounded(
    _Inout_ PBRCMNVME_EXT DevExt,
    _In_ ULONG MaxCount,
    _In_ ULONG64 StartTicks,
    _In_ ULONG64 BudgetTicks,
    _Out_opt_ PBOOLEAN OutYielded
    )
{
    ULONG completed = 0;
    BOOLEAN yielded = FALSE;
    BOOLEAN anyRinged = FALSE;
    BOOLEAN abortReset = FALSE;
    LONG64 batchReads      = 0;
    LONG64 batchWrites     = 0;
    LONG64 batchFua        = 0;
    LONG64 batchFlushes    = 0;
    LONG64 batchUnmaps     = 0;
    LONG64 batchCleanBytes = 0;
    LONG64 batchInvalBytes = 0;
    LONG   batchIoErrors   = 0;
    ULONG  dcacheLine      = (DevExt->DcacheLineBytes >= 16U) ? DevExt->DcacheLineBytes : 64U;
    ULONG startEpoch = (ULONG)InterlockedCompareExchange(&DevExt->ResetEpoch, 0, 0);
    ULONG64 completeGuardTicks = (BudgetTicks > 0ULL && DevExt->QpcFreqHz > 0ULL)
        ? ((DevExt->QpcFreqHz * (ULONG64)BRCMNVME_DPC_COMPLETE_GUARD_US) / 1000000ULL)
        : 0ULL;
    USHORT numQ = DevExt->ActiveIoQueues;

    if (OutYielded != NULL) {
        *OutYielded = FALSE;
    }

    if (numQ == 0U || numQ > BRCMNVME_MAX_IO_QUEUES) {
        return 0U;
    }

    USHORT startQ = (USHORT)(DevExt->CqPollRr % numQ);
    DevExt->CqPollRr = (USHORT)((startQ + 1U) % numQ);

    while (completed < MaxCount && !abortReset) {
        if (completed > 0 && BudgetTicks > 0ULL &&
            (BrcmNvmeReadCntpct() - StartTicks) >= BudgetTicks) {
            yielded = TRUE;
            break;
        }

        if (!DevExt->Initialized ||
            (ULONG)InterlockedCompareExchange(&DevExt->ResetEpoch, 0, 0) != startEpoch) {
            abortReset = TRUE;
            break;
        }

        BOOLEAN foundAny = FALSE;
        for (USHORT qi = 0; qi < numQ && completed < MaxCount && !abortReset; qi++) {
            if (completed > 0 && BudgetTicks > 0ULL &&
                (BrcmNvmeReadCntpct() - StartTicks) >= BudgetTicks) {
                yielded = TRUE;
                break;
            }

            USHORT q = (USHORT)((startQ + qi) % numQ);
            PBRCMNVME_IO_QUEUE ioq = &DevExt->IoQueues[q];
            if (ioq->CqVa == NULL) {
                continue;
            }

            volatile BRCMNVME_CQE *cqe = &ioq->CqVa[ioq->CqHead];
            USHORT statusPhase = (USHORT)__iso_volatile_load16((const volatile __int16 *)&cqe->StatusPhase);
            if ((statusPhase & 1U) != (USHORT)ioq->CqPhase) {
                continue;
            }

            foundAny = TRUE;
            BRCMNVME_DMB_OSH();
            USHORT cid = (USHORT)__iso_volatile_load16((const volatile __int16 *)&cqe->CommandId);
            USHORT nvmeStatus = (USHORT)((statusPhase >> 1) & 0x7FFU);

            USHORT slotIdx = (USHORT)(cid & 0xFFU);
            PBRCMNVME_SLOT slot = (slotIdx < DevExt->MaxSlots) ? &DevExt->Slots[slotIdx] : NULL;
            BOOLEAN validSlot = (slot != NULL &&
                                 InterlockedCompareExchange(&slot->State, 0, 0) == BrcmSlotInFlight &&
                                 slot->AssignedCid == cid &&
                                 slot->SubmitEpoch == startEpoch &&
                                 (slot->Srb != NULL || slot->InternalPolled));

            BOOLEAN claimedCompleting = FALSE;

            //
            // Progressive 8 KB cached read copy: slice large reads (64..256 KB) across
            // cooperative DPC invocations while completing 4..16 KB reads in a single slice.
            // Claim BrcmSlotCopying around active RtlCopyMemory chunks so concurrent
            // BrcmNvmeResetLocked / GracefulShutdown never nulls CachedBuffer or completes
            // Srb while a chunk copy is in progress.
            //
            if (validSlot && nvmeStatus == 0 &&
                slot->Direction == BrcmNvmeDirRead &&
                slot->CachedBuffer != NULL &&
                slot->TransferBytes > 0) {
                if (InterlockedCompareExchange(&slot->State, BrcmSlotCopying, BrcmSlotInFlight) != BrcmSlotInFlight) {
                    validSlot = FALSE;
                } else if (slot->AssignedCid != cid || slot->SubmitEpoch != startEpoch ||
                           slot->CachedBuffer == NULL) {
                    if (InterlockedCompareExchange(&slot->State, BrcmSlotInFlight, BrcmSlotCopying) != BrcmSlotCopying) {
                        BrcmNvmeAbortCopyingSlot(DevExt, slotIdx, slot);
                    }
                    validSlot = FALSE;
                } else {
                    if (DevExt->CachedBounceEnabled && !slot->UncachedSlot) {
                        if (BudgetTicks > 0ULL) {
                            BOOLEAN copiedAny = FALSE;
                            while (slot->CopyOffset < slot->TransferBytes) {
                                if (!DevExt->Initialized ||
                                    (ULONG)InterlockedCompareExchange(&DevExt->ResetEpoch, 0, 0) != startEpoch ||
                                    InterlockedCompareExchange(&slot->State, 0, 0) != BrcmSlotCopying) {
                                    abortReset = TRUE;
                                    break;
                                }
                                if (copiedAny && (BrcmNvmeReadCntpct() - StartTicks) >= BudgetTicks) {
                                    break;
                                }

                                ULONG rem = slot->TransferBytes - slot->CopyOffset;
                                ULONG chunk = (rem > BRCMNVME_DPC_COPY_CHUNK) ? BRCMNVME_DPC_COPY_CHUNK : rem;
                                const UCHAR *srcChunk = ((const UCHAR *)slot->DataVa) + slot->CopyOffset;
                                UCHAR *dstChunk = ((UCHAR *)slot->CachedBuffer) + slot->CopyOffset;

                                // Mandatory Post-DMA invalidate: discard any Cortex-A76
                                // speculative prefetches pulled into L1/L2 during DMA.
                                BrcmNvmeInvalidateCacheLines(srcChunk, chunk, dcacheLine);
                                RtlCopyMemory(dstChunk, srcChunk, chunk);

                                slot->CopyOffset += chunk;
                                copiedAny = TRUE;
                            }

                            if (abortReset) {
                                if (InterlockedCompareExchange(&slot->State, BrcmSlotInFlight, BrcmSlotCopying) != BrcmSlotCopying) {
                                    BrcmNvmeAbortCopyingSlot(DevExt, slotIdx, slot);
                                }
                                break;
                            }
                            if (slot->CopyOffset < slot->TransferBytes) {
                                // Yield DPC mid-buffer; leave CqHead untouched so next slice resumes at CopyOffset.
                                if (InterlockedCompareExchange(&slot->State, BrcmSlotInFlight, BrcmSlotCopying) != BrcmSlotCopying) {
                                    BrcmNvmeAbortCopyingSlot(DevExt, slotIdx, slot);
                                    abortReset = TRUE;
                                    break;
                                }
                                yielded = TRUE;
                                break;
                            }
                            if (copiedAny &&
                                slot->TransferBytes > BRCMNVME_DPC_COPY_CHUNK &&
                                completeGuardTicks > 0ULL &&
                                (BrcmNvmeReadCntpct() - StartTicks) >= completeGuardTicks) {
                                // Large copy finished near slice limit: defer RequestComplete to fresh slice.
                                if (InterlockedCompareExchange(&slot->State, BrcmSlotInFlight, BrcmSlotCopying) != BrcmSlotCopying) {
                                    BrcmNvmeAbortCopyingSlot(DevExt, slotIdx, slot);
                                    abortReset = TRUE;
                                    break;
                                }
                                yielded = TRUE;
                                break;
                            }
                        } else {
                            BrcmNvmeInvalidateCacheLines((const VOID *)slot->DataVa, slot->TransferBytes, dcacheLine);
                            RtlCopyMemory(slot->CachedBuffer, (const VOID *)slot->DataVa, slot->TransferBytes);
                            slot->CopyOffset = slot->TransferBytes;
                        }
                    } else {
                        BrcmNvmeCopyFromUncached(slot->CachedBuffer, slot->DataVa, slot->TransferBytes);
                        slot->CopyOffset = slot->TransferBytes;
                    }

                    if (InterlockedCompareExchange(&slot->State, BrcmSlotCompleting, BrcmSlotCopying) == BrcmSlotCopying) {
                        claimedCompleting = TRUE;
                    } else {
                        BrcmNvmeAbortCopyingSlot(DevExt, slotIdx, slot);
                        abortReset = TRUE;
                        break;
                    }
                }
            }

            ioq->CqHead++;
            if (ioq->CqHead >= DevExt->IoQueueDepth) {
                ioq->CqHead = 0;
                ioq->CqPhase ^= 1U;
            }
            ioq->CqUnrung++;
            if (ioq->CqUnrung >= 32U) {
                BrcmNvmeRingCqDoorbell(DevExt, ioq->QueueId, ioq->CqHead);
                ioq->CqUnrung = 0U;
                anyRinged = TRUE;
            }
            completed++;

            if (validSlot &&
                (claimedCompleting ||
                 InterlockedCompareExchange(&slot->State, BrcmSlotCompleting, BrcmSlotInFlight) == BrcmSlotInFlight)) {
                PVOID srb = slot->Srb;
                UCHAR dir = slot->Direction;
                ULONG doneBytes = slot->TransferBytes;
                BOOLEAN uncachedSlot = slot->UncachedSlot;
                BOOLEAN isFua = slot->IsFua;
                BOOLEAN internalPolled = slot->InternalPolled;
                slot->LastNvmeStatus = nvmeStatus;

                if (nvmeStatus == 0) {
                    if (dir == BrcmNvmeDirRead) {
                        batchReads++;
                        if (DevExt->CachedBounceEnabled && !uncachedSlot && doneBytes > 0U) {
                            batchInvalBytes += (LONG64)doneBytes * 2LL;
                        }
                    } else if (dir == BrcmNvmeDirWrite) {
                        batchWrites++;
                        if (isFua) {
                            batchFua++;
                        }
                        if (DevExt->CachedBounceEnabled && !uncachedSlot && doneBytes > 0U) {
                            batchCleanBytes += (LONG64)doneBytes;
                        }
                    } else if (dir == BrcmNvmeDirFlush) {
                        batchFlushes++;
                    } else if (dir == BrcmNvmeDirUnmap) {
                        batchUnmaps++;
                    }
                    if (srb != NULL) {
                        SrbSetScsiStatus(srb, SCSISTAT_GOOD);
                        SrbSetSrbStatus(srb, SRB_STATUS_SUCCESS);
                    }
                } else {
                    batchIoErrors++;
                    if (srb != NULL) {
                        UCHAR sct = (UCHAR)((nvmeStatus >> 8) & 0x7U);
                        UCHAR sc  = (UCHAR)(nvmeStatus & 0xFFU);
                        if (sct == 2U) {
                            BrcmNvmeSetSense(srb, SCSI_SENSE_MEDIUM_ERROR, SCSI_ADSENSE_NO_SENSE, 0);
                        } else if (sct == 0U && sc == 0x80U) {
                            BrcmNvmeSetSense(srb, SCSI_SENSE_ILLEGAL_REQUEST, SCSI_ADSENSE_ILLEGAL_BLOCK, 0);
                        } else {
                            BrcmNvmeSetSense(srb, SCSI_SENSE_HARDWARE_ERROR, 0x44U, 0x00U);
                        }
                    }
                }

                slot->Srb             = NULL;
                slot->CachedBuffer    = NULL;
                slot->DirectWritePrp1 = 0ULL;
                slot->DirectWritePrp2 = 0ULL;
                slot->TransferBytes   = 0;
                slot->CopyOffset    = 0;
                slot->Direction     = BrcmNvmeDirNone;
                slot->IsFua         = FALSE;
                if (!internalPolled) {
                    BrcmNvmeFreeSlot(DevExt, slotIdx);
                }

                if (srb != NULL) {
                    StorPortNotification(RequestComplete, DevExt, srb);
                }
            }
        }

        if (yielded || !foundAny || abortReset) {
            break;
        }
    }

    if (batchReads > 0) {
        (VOID)InterlockedExchangeAdd64(&DevExt->TotalReads, batchReads);
    }
    if (batchWrites > 0) {
        (VOID)InterlockedExchangeAdd64(&DevExt->TotalWrites, batchWrites);
    }
    if (batchFua > 0) {
        (VOID)InterlockedExchangeAdd64(&DevExt->FuaWrites, batchFua);
    }
    if (batchFlushes > 0) {
        (VOID)InterlockedExchangeAdd64(&DevExt->TotalFlushes, batchFlushes);
    }
    if (batchUnmaps > 0) {
        (VOID)InterlockedExchangeAdd64(&DevExt->TotalUnmaps, batchUnmaps);
    }
    if (batchIoErrors > 0) {
        (VOID)InterlockedExchangeAdd(&DevExt->NvmeIoErrors, batchIoErrors);
    }
    if (batchCleanBytes > 0) {
        (VOID)InterlockedExchangeAdd64(&DevExt->CacheCleanBytes, batchCleanBytes);
    }
    if (batchInvalBytes > 0) {
        (VOID)InterlockedExchangeAdd64(&DevExt->CacheInvalBytes, batchInvalBytes);
    }

    if (!abortReset && DevExt->Initialized &&
        (ULONG)InterlockedCompareExchange(&DevExt->ResetEpoch, 0, 0) == startEpoch) {
        for (USHORT q = 0; q < numQ; q++) {
            PBRCMNVME_IO_QUEUE ioq = &DevExt->IoQueues[q];
            if (ioq->CqUnrung > 0U && ioq->CqVa != NULL) {
                BrcmNvmeRingCqDoorbell(DevExt, ioq->QueueId, ioq->CqHead);
                ioq->CqUnrung = 0U;
                anyRinged = TRUE;
            }
        }

        if ((completed >= MaxCount || anyRinged) && BudgetTicks > 0ULL) {
            //
            // Defer INTMC=1 unmask by one lightweight tail-DPC whenever any CQ
            // Head Doorbell was rung in this slice:
            //   - Under sustained I/O: harvests back-to-back CQEs zero-IRQ without
            //     INTMS/INTMC churn (bounded by BRCMNVME_DPC_MAX_CONSEC_YIELDS +
            //     PassiveDrainWorkItem handoff so 0x133 watchdog can never trip).
            //   - Going idle: lets Deassert_INTA propagate across BCM2712 PCIe1
            //     before INTMC=1 unmasks GSI 251 (eliminating spurious IRQ storms!).
            //
            yielded = TRUE;
        }
    }

    if (OutYielded != NULL) {
        *OutYielded = yielded;
    }

    return completed;
}

static FORCEINLINE ULONG
BrcmNvmeDrainIoCompletions(
    _Inout_ PBRCMNVME_EXT DevExt,
    _In_ ULONG MaxCount
    )
{
    return BrcmNvmeDrainIoCompletionsBounded(DevExt, MaxCount, 0ULL, 0ULL, NULL);
}

VOID
BrcmNvmePassiveDrainWorkItem(
    _In_ PVOID HwDeviceExtension,
    _In_opt_ PVOID Context,
    _In_ PVOID Worker
    )
{
    PBRCMNVME_EXT devExt = (PBRCMNVME_EXT)HwDeviceExtension;
    UNREFERENCED_PARAMETER(Context);
    UNREFERENCED_PARAMETER(Worker);

    if (devExt == NULL) {
        return;
    }

    InterlockedExchange(&devExt->PassiveDrainQueued, 0);
    devExt->ConsecutiveDpcYields = 0;

    if (devExt->Initialized && !devExt->ShuttingDown) {
        StorPortIssueDpc(devExt, &devExt->CompletionDpc, NULL, NULL);
    } else {
        STOR_LOCK_HANDLE lockHandle = { 0 };
        StorPortAcquireSpinLock(devExt, InterruptLock, NULL, &lockHandle);
        InterlockedExchange(&devExt->DpcPending, 0);
        StorPortReleaseSpinLock(devExt, &lockHandle);
    }
}

VOID
BrcmNvmeCompletionDpc(
    _In_ PSTOR_DPC Dpc,
    _In_ PVOID HwDeviceExtension,
    _In_opt_ PVOID SystemArgument1,
    _In_opt_ PVOID SystemArgument2
    )
{
    PBRCMNVME_EXT devExt = (PBRCMNVME_EXT)HwDeviceExtension;
    UNREFERENCED_PARAMETER(Dpc);
    UNREFERENCED_PARAMETER(SystemArgument1);
    UNREFERENCED_PARAMETER(SystemArgument2);

    if (devExt == NULL || !devExt->Initialized) {
        return;
    }

    //
    // 3-state DpcPending: 0 = Idle, 1 = Queued, 2 = Running
    //
    LONG prevDpc = InterlockedCompareExchange(&devExt->DpcPending, 2, 1);
    if (prevDpc != 1) {
        if (prevDpc != 0 || InterlockedCompareExchange(&devExt->DpcPending, 2, 0) != 0) {
            // Another CPU is already draining completions
            return;
        }
    }

    ULONG64 t0 = BrcmNvmeReadCntpct();
    ULONG64 budgetTicks = (devExt->QpcFreqHz * (ULONG64)BRCMNVME_DPC_BUDGET_US) / 1000000ULL;
    BOOLEAN yielded = FALSE;

    //
    // Cooperative DPC slicing across all ActiveIoQueues: drain at most
    // BRCMNVME_DPC_MAX_COMPLETIONS (16) CQEs or BRCMNVME_DPC_BUDGET_US (12 us).
    //
    (VOID)BrcmNvmeDrainIoCompletionsBounded(devExt, BRCMNVME_DPC_MAX_COMPLETIONS, t0, budgetTicks, &yielded);
    InterlockedIncrement64(&devExt->TotalDpcCount);

    BOOLEAN reissueDpc = FALSE;
    BOOLEAN handoffPassive = FALSE;

    if (yielded && devExt->Initialized && !devExt->ShuttingDown) {
        if (InterlockedCompareExchange(&devExt->DpcPending, 1, 2) == 2) {
            reissueDpc = TRUE;
        }
    } else {
        //
        // All CQs confirmed empty: synchronize final empty check, DpcPending reset,
        // and INTMC=1 unmask against BrcmNvmeHwInterrupt.
        //
        STOR_LOCK_HANDLE lockHandle = { 0 };
        StorPortAcquireSpinLock(devExt, InterruptLock, NULL, &lockHandle);

        if (devExt->Initialized && !devExt->ShuttingDown) {
            if (BrcmNvmeAnyCqHasReadyCqe(devExt)) {
                if (InterlockedCompareExchange(&devExt->DpcPending, 1, 2) == 2) {
                    reissueDpc = TRUE;
                }
            } else {
                devExt->ConsecutiveDpcYields = 0;
                InterlockedExchange(&devExt->DpcPending, 0);
                BrcmNvmeWriteReg32Posted(devExt, NVME_REG_INTMC, 0x00000001U);
            }
        } else {
            devExt->ConsecutiveDpcYields = 0;
            InterlockedExchange(&devExt->DpcPending, 0);
        }

        StorPortReleaseSpinLock(devExt, &lockHandle);
    }

    if (reissueDpc) {
        devExt->ConsecutiveDpcYields++;
        BOOLEAN shouldHandoff = FALSE;
        if ((devExt->ConsecutiveDpcYields & 15U) == 0U) {
            STOR_DPC_WATCHDOG_INFORMATION wdInfo;
            RtlZeroMemory(&wdInfo, sizeof(wdInfo));
            ULONG wdStatus = StorPortQueryDpcWatchdogInformation(devExt, &wdInfo);
            if (wdStatus == STOR_STATUS_SUCCESS && wdInfo.DpcWatchdogLimit > 0U) {
                //
                // Gate PASSIVE_LEVEL handoff strictly on real OS cumulative DPC
                // watchdog consumption (>= 25% used, preserving 75% headroom
                // against 0x133) so normal QD=1..32 bursts incur zero scheduler
                // wakeup stalls while sustained QD=512 saturation always yields cleanly.
                //
                if (wdInfo.DpcWatchdogCount < ((wdInfo.DpcWatchdogLimit * 3U) / 4U)) {
                    shouldHandoff = TRUE;
                }
            } else if (devExt->ConsecutiveDpcYields >= BRCMNVME_DPC_FALLBACK_YIELDS) {
                shouldHandoff = TRUE;
            }
        }

        if (shouldHandoff && devExt->PassiveDrainWorker != NULL) {
            if (InterlockedCompareExchange(&devExt->PassiveDrainQueued, 1, 0) == 0) {
                if (StorPortQueueWorkItem(
                        devExt,
                        BrcmNvmePassiveDrainWorkItem,
                        devExt->PassiveDrainWorker,
                        NULL) == STOR_STATUS_SUCCESS) {
                    InterlockedIncrement(&devExt->DpcPassiveHandoffs);
                    handoffPassive = TRUE;
                    reissueDpc = FALSE;
                } else {
                    InterlockedExchange(&devExt->PassiveDrainQueued, 0);
                }
            } else {
                handoffPassive = TRUE;
                reissueDpc = FALSE;
            }
        }
    }

    BrcmNvmeRecordDpcLatency(devExt, t0);

    if (reissueDpc && !handoffPassive) {
        InterlockedIncrement64(&devExt->DpcYieldCount);
        StorPortIssueDpc(devExt, &devExt->CompletionDpc, NULL, NULL);
    }
}

VOID
BrcmNvmeWatchdogTimer(
    _In_ PVOID HwDeviceExtension
    )
{
    PBRCMNVME_EXT devExt = (PBRCMNVME_EXT)HwDeviceExtension;

    if (devExt == NULL || devExt->DumpMode || devExt->ShuttingDown) {
        return;
    }

    if (!devExt->Initialized) {
        if (InterlockedCompareExchange(&devExt->ResetState, 0, 0) != (LONG)BrcmResetIdle) {
            StorPortNotification(RequestTimerCall, devExt, BrcmNvmeWatchdogTimer, BRCMNVME_WATCHDOG_US);
        }
        return;
    }

    //
    // Synchronize CQ ready check, INTMS=1 mask, and non-blocking 60s
    // Admin SMART refresh under InterruptLock so WatchdogTimer never races
    // CompletionDpc, HwInterrupt, or BrcmNvmeResetLocked.
    //
    STOR_LOCK_HANDLE lockHandle = { 0 };
    BOOLEAN issueDpc     = FALSE;
    BOOLEAN harvestSmart = FALSE;
    ULONG   smartEpoch   = 0;
    StorPortAcquireSpinLock(devExt, InterruptLock, NULL, &lockHandle);

    if (devExt->Initialized && !devExt->ShuttingDown &&
        InterlockedCompareExchange(&devExt->ResetState, 0, 0) == (LONG)BrcmResetIdle) {
        if (InterlockedCompareExchange(&devExt->DpcPending, 0, 0) == 0) {
            BRCMNVME_DMB_OSH();
            if (BrcmNvmeAnyCqHasReadyCqe(devExt)) {
                InterlockedExchange(&devExt->DpcPending, 1);
                BrcmNvmeWriteReg32Posted(devExt, NVME_REG_INTMS, 0x00000001U);
                issueDpc = TRUE;
            }
        }

        devExt->SmartTickCounter++;
        if (devExt->AdminSmartPending) {
            volatile BRCMNVME_CQE *acqe = &devExt->AdminCqVa[devExt->AdminCqHead];
            USHORT aStatusPhase = (USHORT)__iso_volatile_load16(
                (const volatile __int16 *)&acqe->StatusPhase);
            if ((aStatusPhase & 1U) == (USHORT)devExt->AdminCqPhase) {
                BRCMNVME_DMB_OSH();
                USHORT rxCid = (USHORT)__iso_volatile_load16((const volatile __int16 *)&acqe->CommandId);
                USHORT statusCode = (USHORT)((aStatusPhase >> 1) & 0x7FFU);

                devExt->AdminCqHead++;
                if (devExt->AdminCqHead >= BRCMNVME_ADMIN_QUEUE_DEPTH) {
                    devExt->AdminCqHead = 0;
                    devExt->AdminCqPhase ^= 1U;
                }
                BrcmNvmeRingCqDoorbell(devExt, 0, devExt->AdminCqHead);

                devExt->AdminSmartPending = FALSE;
                devExt->SmartTickCounter  = 0;
                if (rxCid == devExt->AdminSmartCid && statusCode == 0) {
                    harvestSmart = TRUE;
                    smartEpoch   = (ULONG)InterlockedCompareExchange(&devExt->ResetEpoch, 0, 0);
                }
            } else if (devExt->SmartTickCounter >= BRCMNVME_SMART_TIMEOUT_TICKS) {
                devExt->AdminSmartPending = FALSE;
                devExt->SmartTickCounter  = 0;
            }
        } else if (devExt->SmartTickCounter >= BRCMNVME_SMART_REFRESH_TICKS &&
                   devExt->AdminSqVa != NULL &&
                   devExt->AdminBufPa != 0ULL) {
            USHORT cid = ++devExt->AdminNextCid;
            if (cid == 0) {
                cid = ++devExt->AdminNextCid;
            }

            BRCMNVME_SQE sqe;
            RtlZeroMemory(&sqe, sizeof(sqe));
            sqe.Opcode    = NVME_ADMIN_GET_LOG_PAGE;
            sqe.CommandId = cid;
            sqe.Nsid      = 0xFFFFFFFFU;
            sqe.Prp1      = devExt->AdminBufPa;
            sqe.Cdw10     = (127U << 16) | 0x02U;

            USHORT tail = devExt->AdminSqTail;
            BrcmNvmeWriteSqeUncached(&devExt->AdminSqVa[tail], &sqe);
            tail++;
            if (tail >= BRCMNVME_ADMIN_QUEUE_DEPTH) {
                tail = 0;
            }
            devExt->AdminSqTail       = tail;
            devExt->AdminSmartCid     = cid;
            devExt->AdminSmartPending = TRUE;
            devExt->SmartTickCounter  = 0;
            BrcmNvmeRingSqDoorbell(devExt, 0, tail);
        }
    }

    StorPortReleaseSpinLock(devExt, &lockHandle);

    if (harvestSmart &&
        (ULONG)InterlockedCompareExchange(&devExt->ResetEpoch, 0, 0) == smartEpoch) {
        BrcmNvmeUpdateSmartFromAdminBuf(devExt);
    }

    if (issueDpc) {
        InterlockedIncrement(&devExt->WatchdogTriggers);
        StorPortIssueDpc(devExt, &devExt->CompletionDpc, NULL, NULL);
    }

    StorPortNotification(RequestTimerCall, devExt, BrcmNvmeWatchdogTimer, BRCMNVME_WATCHDOG_US);
}

BOOLEAN
BrcmNvmeHwInterrupt(
    _In_ PVOID HwDeviceExtension
    )
{
    PBRCMNVME_EXT devExt = (PBRCMNVME_EXT)HwDeviceExtension;

    if (devExt == NULL || !devExt->Initialized || devExt->ShuttingDown) {
        return FALSE;
    }

    ULONG64 t0 = BrcmNvmeReadCntpct();

    if (!devExt->DumpMode &&
        __iso_volatile_load32((const volatile __int32 *)&devExt->DpcPending) != 0) {
        // Completion DPC is already queued or running and INTMS=1 is already posted.
        LONG64 isrCnt = __iso_volatile_load64((const volatile __int64 *)&devExt->TotalIsrCount) + 1;
        __iso_volatile_store64((volatile __int64 *)&devExt->TotalIsrCount, isrCnt);
        BrcmNvmeRecordIsrLatencyLocked(devExt, t0);
        return TRUE;
    }

    if (!BrcmNvmeAnyCqHasReadyCqe(devExt)) {
        // Zero blocking PCIe MMIO reads or DSB/DMB stalls at DIRQL;
        // NVMe Base Spec 3.1.25 / 4.2: never write an unchanged CqHead to CQ Head Doorbell.
        LONG spurCnt = __iso_volatile_load32((const volatile __int32 *)&devExt->SpuriousIrqCount) + 1;
        __iso_volatile_store32((volatile __int32 *)&devExt->SpuriousIrqCount, spurCnt);
        return FALSE;
    }

    if (devExt->DumpMode) {
        (VOID)BrcmNvmeDrainIoCompletionsBounded(devExt, BRCMNVME_DUMP_IO_QUEUE_DEPTH, 0ULL, 0ULL, NULL);
        LONG64 isrCnt = __iso_volatile_load64((const volatile __int64 *)&devExt->TotalIsrCount) + 1;
        __iso_volatile_store64((volatile __int64 *)&devExt->TotalIsrCount, isrCnt);
        BrcmNvmeRecordIsrLatencyLocked(devExt, t0);
        return TRUE;
    }

    //
    // Publish DpcPending=1 (serialized by StorPort's InterruptLock) and mask
    // Vector 0 via NoFence Device-nGnRnE store with zero DMB ISH / DSB SY
    // snoop-pipeline stalls at DIRQL (matching vc7km NoFence ISR pattern).
    //
    __iso_volatile_store32((volatile __int32 *)&devExt->DpcPending, 1);
#if defined(_M_ARM64) || defined(_ARM64_)
    __iso_volatile_store32((volatile __int32 *)(devExt->Bar0 + NVME_REG_INTMS), 1);
#else
    StorPortWriteRegisterUlong(devExt, (PULONG)(devExt->Bar0 + NVME_REG_INTMS), 0x00000001U);
#endif
    {
        LONG64 isrCnt = __iso_volatile_load64((const volatile __int64 *)&devExt->TotalIsrCount) + 1;
        __iso_volatile_store64((volatile __int64 *)&devExt->TotalIsrCount, isrCnt);
    }
    BrcmNvmeRecordIsrLatencyLocked(devExt, t0);

    StorPortIssueDpc(devExt, &devExt->CompletionDpc, NULL, NULL);
    return TRUE;
}

// ============================================================================
// Async I/O Queue Submission Helpers
// ============================================================================

static LONG
BrcmNvmeAcquireSlotForQueue(
    _Inout_ PBRCMNVME_EXT DevExt,
    _In_ USHORT QueueIdx,
    _In_ BRCMNVME_SLOT_STATE TargetState
    )
{
    USHORT maxSlots = DevExt->MaxSlots;
    USHORT numQ = DevExt->ActiveIoQueues;
    if (maxSlots == 0U) {
        return -1;
    }
    if (numQ == 0U || QueueIdx >= numQ) {
        QueueIdx = 0U;
    }

    PBRCMNVME_IO_QUEUE ioq = &DevExt->IoQueues[QueueIdx];
    USHORT qBase  = ioq->SlotBase;
    USHORT qCount = ioq->SlotCount;
    if (qCount == 0U || (ULONG)qBase + (ULONG)qCount > (ULONG)maxSlots) {
        qBase  = 0U;
        qCount = maxSlots;
    }

    ULONG start = (ULONG)InterlockedIncrement(&ioq->SlotHint);

    // First scan this queue's cache-local slot slice (zero cross-core SlotHint bouncing)
    for (USHORT n = 0; n < qCount; n++) {
        USHORT idx = (USHORT)(qBase + ((start + n) % qCount));
        if (InterlockedCompareExchange(&DevExt->Slots[idx].State, (LONG)TargetState, BrcmSlotFree) == BrcmSlotFree) {
            BrcmNvmeMarkSlotBusy(DevExt, idx);
            PBRCMNVME_SLOT slot = &DevExt->Slots[idx];
            slot->Generation++;
            if (slot->Generation == 0) {
                slot->Generation = 1;
            }
            slot->AssignedCid    = (USHORT)(((USHORT)slot->Generation << 8) | idx);
            slot->SubmitEpoch    = (ULONG)InterlockedCompareExchange(&DevExt->ResetEpoch, 0, 0);
            slot->Srb             = NULL;
            slot->CachedBuffer    = NULL;
            slot->DirectWritePrp1 = 0ULL;
            slot->DirectWritePrp2 = 0ULL;
            slot->TransferBytes   = 0;
            slot->CopyOffset      = 0;
            slot->Direction       = BrcmNvmeDirNone;
            slot->IsFua           = FALSE;
            slot->InternalPolled  = FALSE;
            slot->LastNvmeStatus  = 0;
            return (LONG)idx;
        }
    }

    // Spillover scan across remaining slots so a single busy thread can still burst to full QD
    if (qCount < maxSlots) {
        for (USHORT n = 0; n < maxSlots; n++) {
            USHORT idx = (USHORT)((start + n) % maxSlots);
            if (idx >= qBase && idx < (USHORT)(qBase + qCount)) {
                continue;
            }
            if (InterlockedCompareExchange(&DevExt->Slots[idx].State, (LONG)TargetState, BrcmSlotFree) == BrcmSlotFree) {
                BrcmNvmeMarkSlotBusy(DevExt, idx);
                PBRCMNVME_SLOT slot = &DevExt->Slots[idx];
                slot->Generation++;
                if (slot->Generation == 0) {
                    slot->Generation = 1;
                }
                slot->AssignedCid     = (USHORT)(((USHORT)slot->Generation << 8) | idx);
                slot->SubmitEpoch     = (ULONG)InterlockedCompareExchange(&DevExt->ResetEpoch, 0, 0);
                slot->Srb             = NULL;
                slot->CachedBuffer    = NULL;
                slot->DirectWritePrp1 = 0ULL;
                slot->DirectWritePrp2 = 0ULL;
                slot->TransferBytes   = 0;
                slot->CopyOffset     = 0;
                slot->Direction      = BrcmNvmeDirNone;
                slot->IsFua          = FALSE;
                slot->InternalPolled = FALSE;
                slot->LastNvmeStatus = 0;
                return (LONG)idx;
            }
        }
    }

    return -1;
}

static LONG
BrcmNvmeClaimOrReleaseStagedSlot(
    _Inout_ PBRCMNVME_EXT DevExt,
    _Inout_ PVOID Srb,
    _In_ BOOLEAN ClaimForSubmit,
    _Out_opt_ PUSHORT OutQueueIdx
    )
{
    if (OutQueueIdx != NULL) {
        *OutQueueIdx = 0U;
    }

    PBRCMNVME_SRB_EXT srbExt = (PBRCMNVME_SRB_EXT)SrbGetMiniportContext(Srb);
    if (srbExt == NULL) {
        return -1;
    }

    LONG slotIdx = srbExt->PreallocatedSlot;
    if (slotIdx < 0) {
        return -1;
    }

    USHORT preCid   = srbExt->PreallocatedCid;
    USHORT preQueue = srbExt->PreallocatedQueue;
    ULONG  preEpoch = srbExt->PreallocatedEpoch;

    // Single-consume: always clear immediately so no path can double-claim or leak.
    srbExt->PreallocatedSlot  = -1;
    srbExt->PreallocatedCid   = 0;
    srbExt->PreallocatedQueue = 0;
    srbExt->PreallocatedEpoch = 0;

    if (slotIdx >= (LONG)DevExt->MaxSlots) {
        return -1;
    }

    PBRCMNVME_SLOT slot = &DevExt->Slots[slotIdx];
    ULONG curEpoch = (ULONG)InterlockedCompareExchange(&DevExt->ResetEpoch, 0, 0);

    //
    // Claim Staged -> Building while HwStartIo finalizes slot metadata, then
    // BrcmNvmeCommitAndEnqueueSlot transitions Building -> InFlight under SqLock
    // with Dekker ordering against BrcmNvmeResetLocked (safe under concurrent channels!).
    //
    if (ClaimForSubmit &&
        preEpoch == curEpoch &&
        slot->AssignedCid == preCid &&
        InterlockedCompareExchange(&slot->State, BrcmSlotBuilding, BrcmSlotStaged) == BrcmSlotStaged) {
        if (OutQueueIdx != NULL) {
            *OutQueueIdx = (preQueue < DevExt->ActiveIoQueues) ? preQueue : 0U;
        }
        return slotIdx;
    }

    if (preEpoch != curEpoch) {
        InterlockedIncrement(&DevExt->StalePreallocDropped);
    }

    if (slot->SubmitEpoch == preEpoch && slot->AssignedCid == preCid) {
        if (InterlockedCompareExchange(&slot->State, BrcmSlotCompleting, BrcmSlotStaged) == BrcmSlotStaged) {
            slot->Srb             = NULL;
            slot->CachedBuffer    = NULL;
            slot->DirectWritePrp1 = 0ULL;
            slot->DirectWritePrp2 = 0ULL;
            slot->TransferBytes   = 0;
            slot->CopyOffset     = 0;
            slot->Direction      = BrcmNvmeDirNone;
            slot->IsFua          = FALSE;
            slot->InternalPolled = FALSE;
            slot->LastNvmeStatus = 0;
            BrcmNvmeFreeSlot(DevExt, (USHORT)slotIdx);
        }
    }

    return -1;
}

static VOID
BrcmNvmeEnqueueIoSqeOnQueueLocked(
    _Inout_ PBRCMNVME_EXT DevExt,
    _Inout_ PBRCMNVME_IO_QUEUE Queue,
    _In_ const BRCMNVME_SQE *Sqe
    )
{
    USHORT tail = Queue->SqTail;
    BrcmNvmeWriteSqeUncached(&Queue->SqVa[tail], Sqe);

    tail++;
    if (tail >= DevExt->IoQueueDepth) {
        tail = 0;
    }
    Queue->SqTail = tail;
    BrcmNvmeRingSqDoorbell(DevExt, Queue->QueueId, tail);
}

//
// Concurrent-channel-safe slot commit & SQ submission:
//   Slot enters in BrcmSlotBuilding (or BrcmSlotAbortedBuilding if reset fired mid-stage).
//   Under per-queue SqLock:
//     1. Snapshot ResetEpoch and publish slot->SubmitEpoch, then CAS Building -> InFlight.
//     2. Re-check Initialized && ResetEpoch == epoch (Dekker store-load pair with
//        BrcmNvmeResetLocked's Initialized=FALSE; ResetEpoch++; DMB; scan Slots[]).
//     3. If reset fired concurrently, atomically reclaim InFlight -> Completing -> Free
//        and return SRB_STATUS_BUSY (or do nothing if ResetLocked already aborted Srb).
//     4. Otherwise write SQE and ring Queue's SQ Doorbell!
//
static BOOLEAN
BrcmNvmeCommitAndEnqueueSlot(
    _Inout_ PBRCMNVME_EXT DevExt,
    _In_ USHORT QueueIdx,
    _In_ USHORT SlotIdx,
    _In_ PVOID Srb,
    _In_ const BRCMNVME_SQE *Sqe
    )
{
    if (QueueIdx >= DevExt->ActiveIoQueues || DevExt->ActiveIoQueues == 0U) {
        QueueIdx = 0U;
    }

    PBRCMNVME_IO_QUEUE ioq = &DevExt->IoQueues[QueueIdx];
    PBRCMNVME_SLOT slot = &DevExt->Slots[SlotIdx];

    if (!DevExt->DumpMode) {
        BrcmNvmeAcquireSqLock(ioq);
    }

    ULONG epoch = (ULONG)InterlockedCompareExchange(&DevExt->ResetEpoch, 0, 0);
    if (!DevExt->Initialized || DevExt->ShuttingDown ||
        InterlockedCompareExchange(&DevExt->ResetState, 0, 0) != (LONG)BrcmResetIdle) {
        slot->Srb             = NULL;
        slot->CachedBuffer    = NULL;
        slot->DirectWritePrp1 = 0ULL;
        slot->DirectWritePrp2 = 0ULL;
        slot->TransferBytes   = 0;
        slot->CopyOffset      = 0;
        slot->Direction       = BrcmNvmeDirNone;
        slot->IsFua           = FALSE;
        BrcmNvmeFreeSlot(DevExt, SlotIdx);
        if (!DevExt->DumpMode) {
            BrcmNvmeReleaseSqLock(ioq);
        }
        InterlockedIncrement(&DevExt->BusyCount);
        if (!DevExt->AdapterPaused) {
            StorPortBusy(DevExt, 2);
        }
        SrbSetSrbStatus(Srb, SRB_STATUS_BUSY);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return FALSE;
    }

    slot->SubmitEpoch = epoch;
    if (InterlockedCompareExchange(&slot->State, BrcmSlotInFlight, BrcmSlotBuilding) != BrcmSlotBuilding) {
        // Reset transitioned Building -> AbortedBuilding while preparing the slot
        slot->Srb             = NULL;
        slot->CachedBuffer    = NULL;
        slot->DirectWritePrp1 = 0ULL;
        slot->DirectWritePrp2 = 0ULL;
        slot->TransferBytes   = 0;
        slot->CopyOffset      = 0;
        slot->Direction       = BrcmNvmeDirNone;
        slot->IsFua           = FALSE;
        BrcmNvmeFreeSlot(DevExt, SlotIdx);
        if (!DevExt->DumpMode) {
            BrcmNvmeReleaseSqLock(ioq);
        }
        InterlockedIncrement(&DevExt->BusyCount);
        if (!DevExt->AdapterPaused) {
            StorPortBusy(DevExt, 2);
        }
        SrbSetSrbStatus(Srb, SRB_STATUS_BUSY);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return FALSE;
    }

    // Dekker re-check after full barrier from CAS(Building -> InFlight)
    if (!DevExt->Initialized || DevExt->ShuttingDown ||
        (ULONG)InterlockedCompareExchange(&DevExt->ResetEpoch, 0, 0) != epoch) {
        if (InterlockedCompareExchange(&slot->State, BrcmSlotCompleting, BrcmSlotInFlight) == BrcmSlotInFlight) {
            slot->Srb             = NULL;
            slot->CachedBuffer    = NULL;
            slot->DirectWritePrp1 = 0ULL;
            slot->DirectWritePrp2 = 0ULL;
            slot->TransferBytes   = 0;
            slot->CopyOffset      = 0;
            slot->Direction       = BrcmNvmeDirNone;
            slot->IsFua           = FALSE;
            BrcmNvmeFreeSlot(DevExt, SlotIdx);
            if (!DevExt->DumpMode) {
                BrcmNvmeReleaseSqLock(ioq);
            }
            InterlockedIncrement(&DevExt->BusyCount);
            if (!DevExt->AdapterPaused) {
                StorPortBusy(DevExt, 2);
            }
            SrbSetSrbStatus(Srb, SRB_STATUS_BUSY);
            StorPortNotification(RequestComplete, DevExt, Srb);
            return FALSE;
        }
        // ResetLocked already claimed the slot and queued SRB_STATUS_BUS_RESET; do not touch Srb!
        if (!DevExt->DumpMode) {
            BrcmNvmeReleaseSqLock(ioq);
        }
        return FALSE;
    }

    BrcmNvmeEnqueueIoSqeOnQueueLocked(DevExt, ioq, Sqe);

    if (!DevExt->DumpMode) {
        BrcmNvmeReleaseSqLock(ioq);
    }
    return TRUE;
}

static __declspec(noinline) BOOLEAN
BrcmNvmePollIoCompletionSync(
    _Inout_ PBRCMNVME_EXT DevExt,
    _In_ USHORT SlotIdx
    )
{
    PBRCMNVME_IO_QUEUE ioq = &DevExt->IoQueues[0];
    ULONG maxWaitUs = (DevExt->TimeoutMs > 0U && DevExt->TimeoutMs <= 60000U)
        ? (DevExt->TimeoutMs * 1000U)
        : 5000000U;
    ULONG waitedUs = 0;
    ULONG pollIter = 0;

    // Ensure the posted SQ1 doorbell write is globally visible before polling CQ1
    BRCMNVME_DSB_SY();

    for (;;) {
        USHORT statusPhase = (USHORT)__iso_volatile_load16(
            (const volatile __int16 *)&ioq->CqVa[ioq->CqHead].StatusPhase);
        if ((statusPhase & 1U) == (USHORT)ioq->CqPhase) {
            ULONG drained = BrcmNvmeDrainIoCompletions(DevExt, 1U);
            if (drained > 0U) {
                (VOID)InterlockedExchangeAdd64(&DevExt->PolledCompletions, (LONG64)drained);
                if (SlotIdx >= DevExt->MaxSlots ||
                    InterlockedCompareExchange(&DevExt->Slots[SlotIdx].State, 0, 0) != BrcmSlotInFlight) {
                    return TRUE;
                }
                continue;
            }
            break;
        }

        if (waitedUs >= maxWaitUs) {
            break;
        }

        if ((pollIter & 7U) == 7U) {
            ULONG csts = BrcmNvmeReadReg32(DevExt, NVME_REG_CSTS);
            if (csts == 0xFFFFFFFFU || (csts & NVME_CSTS_CFS) != 0U) {
                break;
            }
        }

        StorPortStallExecution(10);
        waitedUs += 10U;
        pollIter++;
    }

    if (SlotIdx < DevExt->MaxSlots) {
        PBRCMNVME_SLOT slot = &DevExt->Slots[SlotIdx];
        if (InterlockedCompareExchange(&slot->State, BrcmSlotCompleting, BrcmSlotInFlight) == BrcmSlotInFlight) {
            PVOID srb = slot->Srb;
            BOOLEAN internalPolled = slot->InternalPolled;
            slot->LastNvmeStatus = 0xFFFFU;
            slot->Srb            = NULL;
            slot->CachedBuffer   = NULL;
            slot->TransferBytes  = 0;
            slot->CopyOffset     = 0;
            slot->Direction      = BrcmNvmeDirNone;
            slot->IsFua          = FALSE;
            if (!internalPolled) {
                BrcmNvmeFreeSlot(DevExt, SlotIdx);
            }
            InterlockedIncrement(&DevExt->NvmeIoErrors);
            if (srb != NULL) {
                SrbSetSrbStatus(srb, SRB_STATUS_TIMEOUT);
                StorPortNotification(RequestComplete, DevExt, srb);
            }
        }
    }

    return FALSE;
}

static BOOLEAN
BrcmNvmeSubmitFlushAsync(
    _Inout_ PBRCMNVME_EXT DevExt,
    _Inout_ PVOID Srb
    )
{
    (VOID)BrcmNvmeClaimOrReleaseStagedSlot(DevExt, Srb, FALSE, NULL);

    USHORT qIdx = BrcmNvmeCurrentQueueIndex(DevExt);
    LONG slotIdx = BrcmNvmeAcquireSlotForQueue(DevExt, qIdx, BrcmSlotBuilding);
    if (slotIdx < 0) {
        InterlockedIncrement(&DevExt->BusyCount);
        StorPortBusy(DevExt, 2);
        SrbSetSrbStatus(Srb, SRB_STATUS_BUSY);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    PBRCMNVME_SLOT slot = &DevExt->Slots[slotIdx];
    slot->Srb           = Srb;
    slot->CachedBuffer  = NULL;
    slot->TransferBytes = 0;
    slot->Direction     = BrcmNvmeDirFlush;
    slot->IsFua         = FALSE;

    BRCMNVME_SQE sqe;
    RtlZeroMemory(&sqe, sizeof(sqe));
    sqe.Opcode    = NVME_OPC_FLUSH;
    sqe.CommandId = slot->AssignedCid;
    sqe.Nsid      = DevExt->ActiveNsid;

    if (BrcmNvmeCommitAndEnqueueSlot(DevExt, qIdx, (USHORT)slotIdx, Srb, &sqe) &&
        DevExt->DumpMode) {
        (VOID)BrcmNvmePollIoCompletionSync(DevExt, (USHORT)slotIdx);
    }
    return TRUE;
}

static BOOLEAN
BrcmNvmeSubmitReadWriteAsync(
    _Inout_ PBRCMNVME_EXT DevExt,
    _Inout_ PVOID Srb,
    _In_ BOOLEAN IsWrite,
    _In_ BOOLEAN Fua,
    _In_ ULONG64 StartLba,
    _In_ ULONG BlockCount
    )
{
    if (BlockCount == 0) {
        (VOID)BrcmNvmeClaimOrReleaseStagedSlot(DevExt, Srb, FALSE, NULL);
        SrbSetDataTransferLength(Srb, 0);
        SrbSetScsiStatus(Srb, SCSISTAT_GOOD);
        SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    if (StartLba >= DevExt->TotalBlocks ||
        (ULONG64)BlockCount > (DevExt->TotalBlocks - StartLba)) {
        (VOID)BrcmNvmeClaimOrReleaseStagedSlot(DevExt, Srb, FALSE, NULL);
        InterlockedIncrement64(&DevExt->InvalidSrbRejected);
        BrcmNvmeSetSense(Srb, SCSI_SENSE_ILLEGAL_REQUEST, SCSI_ADSENSE_ILLEGAL_BLOCK, 0);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    ULONG64 xferBytes64 = (ULONG64)BlockCount << DevExt->SectorShift;
    if (xferBytes64 > (ULONG64)DevExt->MaxXferBytes ||
        xferBytes64 > (ULONG64)SrbGetDataTransferLength(Srb)) {
        (VOID)BrcmNvmeClaimOrReleaseStagedSlot(DevExt, Srb, FALSE, NULL);
        InterlockedIncrement64(&DevExt->InvalidSrbRejected);
        BrcmNvmeSetSense(Srb, SCSI_SENSE_ILLEGAL_REQUEST, SCSI_ADSENSE_INVALID_CDB, 0);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    PVOID dataBuf = SrbGetDataBuffer(Srb);
    if (dataBuf == NULL) {
        (VOID)BrcmNvmeClaimOrReleaseStagedSlot(DevExt, Srb, FALSE, NULL);
        InterlockedIncrement64(&DevExt->InvalidSrbRejected);
        SrbSetSrbStatus(Srb, SRB_STATUS_INVALID_REQUEST);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    USHORT qIdx = BrcmNvmeCurrentQueueIndex(DevExt);
    USHORT stagedQueue = qIdx;
    LONG slotIdx = BrcmNvmeClaimOrReleaseStagedSlot(DevExt, Srb, TRUE, &stagedQueue);
    BOOLEAN claimedStaged = (slotIdx >= 0);
    if (claimedStaged) {
        qIdx = stagedQueue;
    } else {
        slotIdx = BrcmNvmeAcquireSlotForQueue(DevExt, qIdx, BrcmSlotBuilding);
    }
    if (slotIdx < 0) {
        InterlockedIncrement(&DevExt->BusyCount);
        StorPortBusy(DevExt, 2);
        SrbSetSrbStatus(Srb, SRB_STATUS_BUSY);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    ULONG xferBytes = (ULONG)xferBytes64;
    PBRCMNVME_SLOT slot = &DevExt->Slots[slotIdx];
    UCHAR targetDir = IsWrite ? BrcmNvmeDirWrite : BrcmNvmeDirRead;
    BOOLEAN effectiveFua = Fua;
    if (IsWrite && !effectiveFua) {
        LONG rem = InterlockedCompareExchange(&DevExt->FuaTestRemaining, 0, 0);
        while (rem > 0) {
            if (InterlockedCompareExchange(&DevExt->FuaTestRemaining, rem - 1, rem) == rem) {
                effectiveFua = TRUE;
                break;
            }
            rem = InterlockedCompareExchange(&DevExt->FuaTestRemaining, 0, 0);
        }
    }
    BOOLEAN alreadyStaged = (claimedStaged &&
                             slot->Direction == targetDir &&
                             slot->TransferBytes == xferBytes);
    slot->Srb           = Srb;
    slot->CachedBuffer  = dataBuf;
    slot->TransferBytes = xferBytes;
    slot->CopyOffset    = 0;
    slot->Direction     = targetDir;
    slot->IsFua         = (IsWrite && effectiveFua);

    if (!alreadyStaged) {
        ULONG dline = (DevExt->DcacheLineBytes >= 16U) ? DevExt->DcacheLineBytes : 64U;
        slot->DirectWritePrp1 = 0ULL;
        slot->DirectWritePrp2 = 0ULL;
        if (IsWrite) {
            if (DevExt->CachedBounceEnabled && !slot->UncachedSlot) {
                if (!BrcmNvmeTryBuildDirectWritePrp(
                        DevExt, Srb, dataBuf, xferBytes,
                        &slot->DirectWritePrp1, &slot->DirectWritePrp2)) {
                    RtlCopyMemory((PVOID)slot->DataVa, dataBuf, xferBytes);
                    BrcmNvmeCleanCacheLines((const VOID *)slot->DataVa, xferBytes, dline);
                }
            } else {
                BrcmNvmeCopyToUncached(slot->DataVa, dataBuf, xferBytes);
            }
        } else if (DevExt->CachedBounceEnabled && !slot->UncachedSlot) {
            // Mandatory Pre-DMA invalidate: discard any dirty L1/L2 lines left from
            // prior slot use so late cache eviction can never overwrite incoming DMA.
            BrcmNvmeInvalidateCacheLines((const VOID *)slot->DataVa, xferBytes, dline);
        }
    }

    ULONG numPages = (xferBytes + BRCMNVME_PAGE_MASK) >> BRCMNVME_PAGE_SHIFT;
    BRCMNVME_SQE sqe;
    RtlZeroMemory(&sqe, sizeof(sqe));
    sqe.Opcode    = IsWrite ? NVME_OPC_WRITE : NVME_OPC_READ;
    sqe.CommandId = slot->AssignedCid;
    sqe.Nsid      = DevExt->ActiveNsid;
    if (IsWrite && slot->DirectWritePrp1 != 0ULL) {
        sqe.Prp1 = slot->DirectWritePrp1;
        sqe.Prp2 = slot->DirectWritePrp2;
    } else {
        sqe.Prp1 = slot->DataPa;
        if (numPages == 2U) {
            sqe.Prp2 = slot->DataPa + BRCMNVME_PAGE_SIZE;
        } else if (numPages > 2U) {
            sqe.Prp2 = slot->PrpListPa;
        }
    }
    sqe.Cdw10     = (ULONG)(StartLba & 0xFFFFFFFFULL);
    sqe.Cdw11     = (ULONG)(StartLba >> 32);
    sqe.Cdw12     = (BlockCount - 1U) | (effectiveFua ? (1U << 30) : 0U);

    SrbSetDataTransferLength(Srb, xferBytes);
    if (BrcmNvmeCommitAndEnqueueSlot(DevExt, qIdx, (USHORT)slotIdx, Srb, &sqe) &&
        DevExt->DumpMode) {
        (VOID)BrcmNvmePollIoCompletionSync(DevExt, (USHORT)slotIdx);
    }
    return TRUE;
}

static __declspec(noinline) BOOLEAN
BrcmNvmeSubmitUnmapAsync(
    _Inout_ PBRCMNVME_EXT DevExt,
    _Inout_ PVOID Srb,
    _In_reads_bytes_(10) const UCHAR *Cdb
    )
{
    USHORT paramLen = BrcmBe16ToCpu(&Cdb[7]);
    ULONG bufLen = SrbGetDataTransferLength(Srb);
    const UCHAR *buf = (const UCHAR *)SrbGetDataBuffer(Srb);

    // Reject ANCHOR=1 (unsupported per VPD B2 ANC_SUP=0) or reserved group/control bits
    if (Cdb[1] != 0U || (Cdb[6] & 0xE0U) != 0U || !DevExt->SupportsDsm) {
        InterlockedIncrement64(&DevExt->InvalidSrbRejected);
        BrcmNvmeSetSense(Srb, SCSI_SENSE_ILLEGAL_REQUEST, SCSI_ADSENSE_INVALID_CDB, 0);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    if (paramLen == 0U) {
        SrbSetDataTransferLength(Srb, 0);
        SrbSetScsiStatus(Srb, SCSISTAT_GOOD);
        SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    // SBC-4 5.33.1: non-zero PARAMETER LIST LENGTH < 8 is PARAMETER LIST LENGTH ERROR (0x1A/0x00)
    if (paramLen < 8U) {
        InterlockedIncrement64(&DevExt->InvalidSrbRejected);
        BrcmNvmeSetSense(Srb, SCSI_SENSE_ILLEGAL_REQUEST, 0x1AU, 0x00U);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    if (buf == NULL || bufLen < 8U || bufLen < (ULONG)paramLen) {
        InterlockedIncrement64(&DevExt->InvalidSrbRejected);
        BrcmNvmeSetSense(Srb, SCSI_SENSE_ILLEGAL_REQUEST, SCSI_ADSENSE_INVALID_CDB, 0);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    ULONG availDescBytes = (ULONG)paramLen - 8U;
    USHORT descBytes = BrcmBe16ToCpu(&buf[2]);
    if ((availDescBytes & 15U) != 0U ||
        (descBytes & 15U) != 0U ||
        (ULONG)descBytes > availDescBytes) {
        InterlockedIncrement64(&DevExt->InvalidSrbRejected);
        BrcmNvmeSetSense(Srb, SCSI_SENSE_ILLEGAL_REQUEST, 0x1AU, 0x00U);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    ULONG numDesc = (ULONG)descBytes / 16U;
    if (numDesc == 0U) {
        SrbSetDataTransferLength(Srb, 0);
        SrbSetScsiStatus(Srb, SCSISTAT_GOOD);
        SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    // Enforce VPD 0xB0 MAXIMUM UNMAP BLOCK DESCRIPTOR COUNT == 32 and explicit buffer bounds
    if (numDesc > 32U || (8U + numDesc * 16U) > bufLen || (8U + numDesc * 16U) > (ULONG)paramLen) {
        InterlockedIncrement64(&DevExt->InvalidSrbRejected);
        BrcmNvmeSetSense(Srb, SCSI_SENSE_ILLEGAL_REQUEST, 0x26U, 0x00U);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    // Pre-validate every UNMAP block descriptor range before acquiring any DMA slot
    {
        const UCHAR *chkPtr = buf + 8U;
        for (ULONG i = 0; i < numDesc; i++, chkPtr += 16U) {
            ULONG64 slba = BrcmBe64ToCpu(&chkPtr[0]);
            ULONG nlb    = BrcmBe32ToCpu(&chkPtr[8]);
            if (nlb == 0U) {
                if (slba > DevExt->TotalBlocks) {
                    InterlockedIncrement64(&DevExt->InvalidSrbRejected);
                    BrcmNvmeSetSense(Srb, SCSI_SENSE_ILLEGAL_REQUEST, SCSI_ADSENSE_ILLEGAL_BLOCK, 0);
                    StorPortNotification(RequestComplete, DevExt, Srb);
                    return TRUE;
                }
                continue;
            }
            if (slba >= DevExt->TotalBlocks || (ULONG64)nlb > (DevExt->TotalBlocks - slba)) {
                InterlockedIncrement64(&DevExt->InvalidSrbRejected);
                BrcmNvmeSetSense(Srb, SCSI_SENSE_ILLEGAL_REQUEST, SCSI_ADSENSE_ILLEGAL_BLOCK, 0);
                StorPortNotification(RequestComplete, DevExt, Srb);
                return TRUE;
            }
        }
    }

    USHORT qIdx = BrcmNvmeCurrentQueueIndex(DevExt);
    LONG slotIdx = BrcmNvmeAcquireSlotForQueue(DevExt, qIdx, BrcmSlotBuilding);
    if (slotIdx < 0) {
        InterlockedIncrement(&DevExt->BusyCount);
        StorPortBusy(DevExt, 2);
        SrbSetSrbStatus(Srb, SRB_STATUS_BUSY);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    PBRCMNVME_SLOT slot = &DevExt->Slots[slotIdx];
    ULONG validRanges = 0;
    const UCHAR *descPtr = buf + 8U;

    // Write DSM descriptors directly into slot->DataVa (eliminating 1 KB stack array)
    if (DevExt->CachedBounceEnabled && !slot->UncachedSlot) {
        PBRCMNVME_DSM_RANGE cachedRanges = (PBRCMNVME_DSM_RANGE)slot->DataVa;
        for (ULONG i = 0; i < numDesc; i++, descPtr += 16U) {
            ULONG64 slba = BrcmBe64ToCpu(&descPtr[0]);
            ULONG nlb    = BrcmBe32ToCpu(&descPtr[8]);
            if (nlb == 0U) {
                continue;
            }
            cachedRanges[validRanges].ContextAttributes     = 0;
            cachedRanges[validRanges].LengthInLogicalBlocks = nlb;
            cachedRanges[validRanges].StartingLba           = slba;
            validRanges++;
        }
        if (validRanges > 0) {
            BrcmNvmeCleanCacheRange(
                DevExt,
                (const VOID *)slot->DataVa,
                validRanges * (ULONG)sizeof(BRCMNVME_DSM_RANGE));
        }
    } else {
        volatile BRCMNVME_DSM_RANGE *uncachedRanges = (volatile BRCMNVME_DSM_RANGE *)slot->DataVa;
        for (ULONG i = 0; i < numDesc; i++, descPtr += 16U) {
            ULONG64 slba = BrcmBe64ToCpu(&descPtr[0]);
            ULONG nlb    = BrcmBe32ToCpu(&descPtr[8]);
            if (nlb == 0U) {
                continue;
            }
            BRCMNVME_DSM_RANGE oneRange;
            oneRange.ContextAttributes     = 0;
            oneRange.LengthInLogicalBlocks = nlb;
            oneRange.StartingLba           = slba;
            BrcmNvmeCopyToUncached(
                (volatile VOID *)&uncachedRanges[validRanges],
                &oneRange,
                sizeof(oneRange));
            validRanges++;
        }
    }

    if (validRanges == 0) {
        BrcmNvmeFreeSlot(DevExt, (USHORT)slotIdx);
        SrbSetDataTransferLength(Srb, 0);
        SrbSetScsiStatus(Srb, SCSISTAT_GOOD);
        SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    slot->Srb           = Srb;
    slot->CachedBuffer  = NULL;
    slot->TransferBytes = 0;
    slot->Direction     = BrcmNvmeDirUnmap;
    slot->IsFua         = FALSE;

    BRCMNVME_SQE sqe;
    RtlZeroMemory(&sqe, sizeof(sqe));
    sqe.Opcode    = NVME_OPC_DSM;
    sqe.CommandId = slot->AssignedCid;
    sqe.Nsid      = DevExt->ActiveNsid;
    sqe.Prp1      = slot->DataPa;
    sqe.Cdw10     = validRanges - 1U;
    sqe.Cdw11     = 0x04U; // AD = Attribute Deallocate (TRIM)

    if (BrcmNvmeCommitAndEnqueueSlot(DevExt, qIdx, (USHORT)slotIdx, Srb, &sqe) &&
        DevExt->DumpMode) {
        (VOID)BrcmNvmePollIoCompletionSync(DevExt, (USHORT)slotIdx);
    }
    return TRUE;
}

// ============================================================================
// Synchronous SCSI Metadata Command Translation (Inquiry / Capacity / ModeSense)
// ============================================================================

static __declspec(noinline) VOID
BrcmNvmeHandleInquiry(
    _In_ PBRCMNVME_EXT DevExt,
    _Inout_ PVOID Srb,
    _In_reads_bytes_(6) const UCHAR *Cdb
    )
{
    PUCHAR outBuf = (PUCHAR)SrbGetDataBuffer(Srb);
    ULONG outLen  = SrbGetDataTransferLength(Srb);
    ULONG allocLen = (ULONG)BrcmBe16ToCpu(&Cdb[3]);
    if (allocLen < outLen) {
        outLen = allocLen;
    }

    UCHAR evpd = (UCHAR)(Cdb[1] & 0x01U);
    UCHAR pageCode = Cdb[2];

    // Validate EVPD / PageCode BEFORE checking outLen==0 so malformed CDBs are always rejected
    if ((Cdb[1] & 0xFEU) != 0U || (evpd == 0 && pageCode != 0)) {
        InterlockedIncrement64(&DevExt->InvalidSrbRejected);
        BrcmNvmeSetSense(Srb, SCSI_SENSE_ILLEGAL_REQUEST, SCSI_ADSENSE_INVALID_CDB, 0);
        return;
    }

    if (evpd == 0) {
        if (outBuf == NULL || outLen == 0) {
            SrbSetDataTransferLength(Srb, 0);
            SrbSetScsiStatus(Srb, SCSISTAT_GOOD);
            SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
            return;
        }

        UCHAR inq[36];
        RtlZeroMemory(inq, sizeof(inq));
        inq[0] = DIRECT_ACCESS_DEVICE;
        inq[1] = 0x00U; // Non-removable fixed SSD
        inq[2] = 0x06U; // SPC-4
        inq[3] = 0x12U; // HiSup=1, ResponseDataFormat=2
        inq[4] = 31U;   // AdditionalLength
        inq[7] = 0x02U; // CmdQue=1
        RtlCopyMemory(&inq[8],  "NVMe    ", 8);
        RtlCopyMemory(&inq[16], DevExt->ModelNumber, 16);
        RtlCopyMemory(&inq[32], DevExt->FirmwareRev, 4);

        ULONG copyLen = (outLen < sizeof(inq)) ? outLen : (ULONG)sizeof(inq);
        RtlCopyMemory(outBuf, inq, copyLen);
        BrcmNvmeCleanCacheLines(outBuf, copyLen, DevExt->DcacheLineBytes);
        SrbSetDataTransferLength(Srb, copyLen);
        SrbSetScsiStatus(Srb, SCSISTAT_GOOD);
        SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
        return;
    }

    UCHAR vpd[96];
    ULONG vpdLen = 0;
    RtlZeroMemory(vpd, sizeof(vpd));

    switch (pageCode) {
    case 0x00U: // Supported VPD Pages (sorted ascending per SPC-4)
        vpd[0] = DIRECT_ACCESS_DEVICE;
        vpd[1] = 0x00U;
        vpd[3] = 6U;
        vpd[4] = 0x00U;
        vpd[5] = 0x80U;
        vpd[6] = 0x83U;
        vpd[7] = 0xB0U;
        vpd[8] = 0xB1U;
        vpd[9] = 0xB2U;
        vpdLen = 10U;
        break;

    case 0x80U: // Unit Serial Number
        vpd[0] = DIRECT_ACCESS_DEVICE;
        vpd[1] = 0x80U;
        BrcmCpuToBe16(&vpd[2], 20U);
        RtlCopyMemory(&vpd[4], DevExt->SerialNumber, 20);
        vpdLen = 24U;
        break;

    case 0x83U: // Device Identification (T10 Vendor ID + unique Model + Serial)
        vpd[0] = DIRECT_ACCESS_DEVICE;
        vpd[1] = 0x83U;
        BrcmCpuToBe16(&vpd[2], 72U);
        vpd[4] = 0x02U; // CodeSet = ASCII
        vpd[5] = 0x01U; // IdentifierType = T10 Vendor ID
        vpd[6] = 0x00U;
        vpd[7] = 68U;   // 8 + 40 + 20
        RtlCopyMemory(&vpd[8],  "NVMe    ", 8);
        RtlCopyMemory(&vpd[16], DevExt->ModelNumber, 40);
        RtlCopyMemory(&vpd[56], DevExt->SerialNumber, 20);
        vpdLen = 76U;
        break;

    case 0xB0U: // Block Limits VPD
    {
        ULONG maxBlocks = DevExt->MaxXferBytes >> DevExt->SectorShift;
        vpd[0] = DIRECT_ACCESS_DEVICE;
        vpd[1] = 0xB0U;
        BrcmCpuToBe16(&vpd[2], 0x3CU);
        vpd[4] = 0x01U; // WSNZ=1
        BrcmCpuToBe16(&vpd[6], 1U);
        BrcmCpuToBe32(&vpd[8], maxBlocks);
        BrcmCpuToBe32(&vpd[12], maxBlocks);
        if (DevExt->SupportsDsm) {
            ULONG optUnmapBlocks = (DevExt->SectorShift < 12U)
                ? (1U << (12U - DevExt->SectorShift))
                : 1U;
            BrcmCpuToBe32(&vpd[20], 0x00020000U);    // Max UNMAP LBA count (64 MB at 512B)
            BrcmCpuToBe32(&vpd[24], 32U);            // Max UNMAP descriptor count
            BrcmCpuToBe32(&vpd[28], optUnmapBlocks); // Optimal UNMAP granularity (4 KB)
        }
        vpdLen = 64U;
        break;
    }

    case 0xB1U: // Block Device Characteristics VPD (0x0001 = Non-rotating SSD)
        vpd[0] = DIRECT_ACCESS_DEVICE;
        vpd[1] = 0xB1U;
        BrcmCpuToBe16(&vpd[2], 0x3CU);
        BrcmCpuToBe16(&vpd[4], 0x0001U);
        vpdLen = 64U;
        break;

    case 0xB2U: // Logical Block Provisioning VPD (TRIM / UNMAP)
        vpd[0] = DIRECT_ACCESS_DEVICE;
        vpd[1] = 0xB2U;
        BrcmCpuToBe16(&vpd[2], 0x04U);
        vpd[5] = DevExt->SupportsDsm ? 0x80U : 0x00U; // LBPU = 1 (UNMAP supported)
        vpd[6] = 0x00U; // 000b = Fixed SSD (matches inbox stornvme.sys; enables Optimize-Volume -ReTrim!)
        vpdLen = 8U;
        break;

    default:
        InterlockedIncrement64(&DevExt->InvalidSrbRejected);
        BrcmNvmeSetSense(Srb, SCSI_SENSE_ILLEGAL_REQUEST, SCSI_ADSENSE_INVALID_CDB, 0);
        return;
    }

    if (outBuf == NULL || outLen == 0) {
        SrbSetDataTransferLength(Srb, 0);
        SrbSetScsiStatus(Srb, SCSISTAT_GOOD);
        SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
        return;
    }

    ULONG copyLen = (outLen < vpdLen) ? outLen : vpdLen;
    RtlCopyMemory(outBuf, vpd, copyLen);
    BrcmNvmeCleanCacheLines(outBuf, copyLen, DevExt->DcacheLineBytes);
    SrbSetDataTransferLength(Srb, copyLen);
    SrbSetScsiStatus(Srb, SCSISTAT_GOOD);
    SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
}

static __declspec(noinline) VOID
BrcmNvmeHandleModeSense(
    _In_ PBRCMNVME_EXT DevExt,
    _Inout_ PVOID Srb,
    _In_ const UCHAR *Cdb,
    _In_ BOOLEAN ModeSense10
    )
{
    PUCHAR outBuf = (PUCHAR)SrbGetDataBuffer(Srb);
    ULONG outLen  = SrbGetDataTransferLength(Srb);
    ULONG allocLen = ModeSense10 ? (ULONG)BrcmBe16ToCpu(&Cdb[7]) : (ULONG)Cdb[4];
    if (allocLen < outLen) {
        outLen = allocLen;
    }

    UCHAR pageCtrl = (UCHAR)((Cdb[2] >> 6) & 0x03U);
    UCHAR pageCode = (UCHAR)(Cdb[2] & 0x3FU);
    UCHAR subPage  = Cdb[3];
    if (subPage != 0x00U) {
        InterlockedIncrement64(&DevExt->InvalidSrbRejected);
        BrcmNvmeSetSense(Srb, SCSI_SENSE_ILLEGAL_REQUEST, SCSI_ADSENSE_INVALID_CDB, 0);
        return;
    }
    if (pageCtrl == 0x03U) {
        // Saved values not supported
        InterlockedIncrement64(&DevExt->InvalidSrbRejected);
        BrcmNvmeSetSense(Srb, SCSI_SENSE_ILLEGAL_REQUEST, 0x39U, 0x00U);
        return;
    }

    UCHAR mode[64];
    RtlZeroMemory(mode, sizeof(mode));
    ULONG hdrLen = ModeSense10 ? 8U : 4U;
    ULONG idx = hdrLen;

    if (pageCode == 0x08U || pageCode == 0x3FU) {
        // Caching Mode Page (0x08)
        mode[idx + 0] = 0x08U;
        mode[idx + 1] = 0x12U;
        if (pageCtrl != 0x01U && DevExt->VwcEnabled) {
            mode[idx + 2] = 0x04U; // WCE = 1
        } else if (pageCtrl == 0x01U && DevExt->VwcPresent) {
            mode[idx + 2] = 0x04U; // WCE changeable
        }
        idx += 20U;
    }

    if (pageCode == 0x0AU || pageCode == 0x3FU) {
        // Control Mode Page (0x0A)
        mode[idx + 0] = 0x0AU;
        mode[idx + 1] = 0x0AU;
        idx += 12U;
    }

    if (pageCode == 0x1CU) {
        // Informational Exceptions Control Mode Page
        mode[idx + 0] = 0x1CU;
        mode[idx + 1] = 0x0AU;
        idx += 12U;
    }

    if (idx == hdrLen && pageCode != 0x00U) {
        InterlockedIncrement64(&DevExt->InvalidSrbRejected);
        BrcmNvmeSetSense(Srb, SCSI_SENSE_ILLEGAL_REQUEST, SCSI_ADSENSE_INVALID_CDB, 0);
        return;
    }

    if (ModeSense10) {
        BrcmCpuToBe16(&mode[0], (USHORT)(idx - 2U));
        mode[3] = 0x10U; // DPOFUA = 1
    } else {
        mode[0] = (UCHAR)(idx - 1U);
        mode[2] = 0x10U; // DPOFUA = 1
    }

    if (outBuf != NULL && outLen > 0) {
        ULONG copyLen = (outLen < idx) ? outLen : idx;
        RtlCopyMemory(outBuf, mode, copyLen);
        BrcmNvmeCleanCacheLines(outBuf, copyLen, DevExt->DcacheLineBytes);
        SrbSetDataTransferLength(Srb, copyLen);
    } else {
        SrbSetDataTransferLength(Srb, 0);
    }

    SrbSetScsiStatus(Srb, SCSISTAT_GOOD);
    SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
}

static __declspec(noinline) VOID
BrcmNvmeHandleLogSense(
    _In_ PBRCMNVME_EXT DevExt,
    _Inout_ PVOID Srb,
    _In_reads_bytes_(10) const UCHAR *Cdb
    )
{
    PUCHAR outBuf = (PUCHAR)SrbGetDataBuffer(Srb);
    ULONG outLen  = SrbGetDataTransferLength(Srb);
    ULONG allocLen = (ULONG)BrcmBe16ToCpu(&Cdb[7]);
    if (allocLen < outLen) {
        outLen = allocLen;
    }

    UCHAR pageCtrl = (UCHAR)((Cdb[2] >> 6) & 0x03U);
    UCHAR pageCode = (UCHAR)(Cdb[2] & 0x3FU);
    UCHAR subPage  = Cdb[3];
    USHORT paramPtr = BrcmBe16ToCpu(&Cdb[5]);
    if (subPage != 0 || paramPtr != 0 || pageCtrl == 0x03U || (Cdb[1] & 0x01U) != 0) {
        InterlockedIncrement64(&DevExt->InvalidSrbRejected);
        BrcmNvmeSetSense(Srb, SCSI_SENSE_ILLEGAL_REQUEST, SCSI_ADSENSE_INVALID_CDB, 0);
        return;
    }

    UCHAR logBuf[32];
    ULONG logLen = 0;
    RtlZeroMemory(logBuf, sizeof(logBuf));

    switch (pageCode) {
    case 0x00U: // Supported Log Pages (sorted ascending per SPC-4)
        logBuf[0] = 0x00U;
        BrcmCpuToBe16(&logBuf[2], 4U);
        logBuf[4] = 0x00U;
        logBuf[5] = 0x0DU;
        logBuf[6] = 0x11U;
        logBuf[7] = 0x2FU;
        logLen = 8U;
        break;

    case 0x0DU: // Temperature Log Page
        logBuf[0] = 0x0DU;
        BrcmCpuToBe16(&logBuf[2], 12U);
        // Parameter 0x0000: Current Temperature
        BrcmCpuToBe16(&logBuf[4], 0x0000U);
        logBuf[6] = 0x03U;
        logBuf[7] = 2U;
        logBuf[9] = (DevExt->TempCelsius > 0) ? DevExt->TempCelsius : 35U;
        // Parameter 0x0001: Reference Temperature (85 C)
        BrcmCpuToBe16(&logBuf[10], 0x0001U);
        logBuf[12] = 0x03U;
        logBuf[13] = 2U;
        logBuf[15] = (DevExt->WctempKelvin >= 273U && DevExt->WctempKelvin <= 400U)
            ? (UCHAR)(DevExt->WctempKelvin - 273U)
            : 85U;
        logLen = 16U;
        break;

    case 0x11U: // Solid State Media Log Page (SBC-4: Percentage Used Endurance Indicator)
        logBuf[0] = 0x11U;
        BrcmCpuToBe16(&logBuf[2], 8U);
        BrcmCpuToBe16(&logBuf[4], 0x0001U);
        logBuf[6]  = 0x03U;
        logBuf[7]  = 4U;
        logBuf[11] = DevExt->PercentageUsed;
        logLen = 12U;
        break;

    case 0x2FU: // Informational Exceptions (SMART Health) Log Page
        logBuf[0] = 0x2FU;
        BrcmCpuToBe16(&logBuf[2], 8U);
        BrcmCpuToBe16(&logBuf[4], 0x0000U);
        logBuf[6] = 0x03U;
        logBuf[7] = 4U;
        logBuf[8] = (DevExt->SmartCritWarn != 0) ? 0x5DU : 0x00U; // ASC = Hardware Impending Failure if CritWarn
        logBuf[9] = 0x00U;
        logBuf[10] = (DevExt->TempCelsius > 0) ? DevExt->TempCelsius : 35U;
        logLen = 12U;
        break;

    default:
        InterlockedIncrement64(&DevExt->InvalidSrbRejected);
        BrcmNvmeSetSense(Srb, SCSI_SENSE_ILLEGAL_REQUEST, SCSI_ADSENSE_INVALID_CDB, 0);
        return;
    }

    if (outBuf != NULL && outLen > 0) {
        ULONG copyLen = (outLen < logLen) ? outLen : logLen;
        RtlCopyMemory(outBuf, logBuf, copyLen);
        BrcmNvmeCleanCacheLines(outBuf, copyLen, DevExt->DcacheLineBytes);
        SrbSetDataTransferLength(Srb, copyLen);
    } else {
        SrbSetDataTransferLength(Srb, 0);
    }

    SrbSetScsiStatus(Srb, SCSISTAT_GOOD);
    SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
}

// ============================================================================
// StorPort Miniport Callbacks
// ============================================================================

static ULONG
BrcmNvmeComposeTelemetryFlags(
    _In_ PBRCMNVME_EXT DevExt
    )
{
    ULONG flags = 0;
    if (DevExt->Initialized)         { flags |= BRCMNVME_TEL_FLAG_INITIALIZED; }
    if (DevExt->DumpMode)            { flags |= BRCMNVME_TEL_FLAG_DUMP_MODE; }
    if (DevExt->AllowFaultInject)    { flags |= BRCMNVME_TEL_FLAG_ALLOW_FAULT_INJ; }
    if (DevExt->VwcEnabled)          { flags |= BRCMNVME_TEL_FLAG_VWC_ENABLED; }
    if (DevExt->SupportsDsm)         { flags |= BRCMNVME_TEL_FLAG_SUPPORTS_DSM; }
    if (DevExt->CachedBounceEnabled) { flags |= BRCMNVME_TEL_FLAG_CACHED_BOUNCE; }
    if (InterlockedCompareExchange((volatile LONG *)&DevExt->ResetState, 0, 0) != (LONG)BrcmResetIdle) {
        flags |= BRCMNVME_TEL_FLAG_ASYNC_RESET;
    }
    if (DevExt->ActiveIoQueues > 1U) { flags |= BRCMNVME_TEL_FLAG_MULTI_QUEUE; }
    if (DevExt->PerfOptsEnabled)     { flags |= BRCMNVME_TEL_FLAG_PERF_OPTS; }
    if (DevExt->HmbEnabled)          { flags |= BRCMNVME_TEL_FLAG_HMB_ENABLED; }
    if (InterlockedCompareExchange((volatile LONG *)&DevExt->DirectWriteActive, 0, 0) != 0) {
        flags |= BRCMNVME_TEL_FLAG_DIRECT_WRITE_PRP;
    }
#ifdef STOR_PERF_DPC_REDIRECTION_CURRENT_CPU
    if ((DevExt->PerfFlagsActive & STOR_PERF_DPC_REDIRECTION_CURRENT_CPU) != 0U) {
        flags |= BRCMNVME_TEL_FLAG_DPC_REDIR_CUR_CPU;
    }
#endif
    return flags;
}

static BOOLEAN
BrcmNvmeHandleProtocolQuery(
    _Inout_ PBRCMNVME_EXT DevExt,
    _Inout_ PVOID Srb,
    _Inout_ PSRB_IO_CONTROL SrbIoCtl,
    _Inout_updates_bytes_(PayloadLen) PUCHAR Payload,
    _In_ ULONG PayloadLen
    )
{
    if (SrbIoCtl->ControlCode != IOCTL_STORAGE_QUERY_PROPERTY ||
        PayloadLen < sizeof(STORAGE_PROTOCOL_DATA_DESCRIPTOR)) {
        InterlockedIncrement64(&DevExt->InvalidSrbRejected);
        SrbIoCtl->ReturnCode = FIRMWARE_STATUS_INVALID_PARAMETER;
        BrcmNvmeCleanCacheLines(SrbIoCtl, sizeof(*SrbIoCtl), DevExt->DcacheLineBytes);
        SrbSetSrbStatus(Srb, SRB_STATUS_INVALID_REQUEST);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    PSTORAGE_PROTOCOL_DATA_DESCRIPTOR desc = (PSTORAGE_PROTOCOL_DATA_DESCRIPTOR)Payload;
    PSTORAGE_PROTOCOL_SPECIFIC_DATA psd = &desc->ProtocolSpecificData;
    ULONG psdMaxBytes = PayloadLen - FIELD_OFFSET(STORAGE_PROTOCOL_DATA_DESCRIPTOR, ProtocolSpecificData);

    if (psd->ProtocolType != ProtocolTypeNvme || !DevExt->IdentifyValid) {
        InterlockedIncrement64(&DevExt->InvalidSrbRejected);
        SrbIoCtl->ReturnCode = FIRMWARE_STATUS_INVALID_PARAMETER;
        BrcmNvmeCleanCacheLines(SrbIoCtl, sizeof(*SrbIoCtl), DevExt->DcacheLineBytes);
        SrbSetSrbStatus(Srb, SRB_STATUS_INVALID_REQUEST);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    // Reject overlapping, misaligned, out-of-bounds, or integer-overflowing ProtocolDataOffset / Length
    if ((psd->ProtocolDataOffset != 0U && psd->ProtocolDataOffset < sizeof(STORAGE_PROTOCOL_SPECIFIC_DATA)) ||
        (psd->ProtocolDataOffset & 3U) != 0U ||
        psd->ProtocolDataOffset > psdMaxBytes ||
        psd->ProtocolDataLength > (psdMaxBytes - psd->ProtocolDataOffset)) {
        InterlockedIncrement64(&DevExt->InvalidSrbRejected);
        SrbIoCtl->ReturnCode = FIRMWARE_STATUS_INVALID_PARAMETER;
        BrcmNvmeCleanCacheLines(SrbIoCtl, sizeof(*SrbIoCtl), DevExt->DcacheLineBytes);
        SrbSetSrbStatus(Srb, SRB_STATUS_INVALID_REQUEST);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    ULONG dataOffset = (psd->ProtocolDataOffset != 0U)
        ? psd->ProtocolDataOffset
        : (ULONG)sizeof(STORAGE_PROTOCOL_SPECIFIC_DATA);
    if (dataOffset > psdMaxBytes) {
        InterlockedIncrement64(&DevExt->InvalidSrbRejected);
        SrbIoCtl->ReturnCode = FIRMWARE_STATUS_INVALID_PARAMETER;
        BrcmNvmeCleanCacheLines(SrbIoCtl, sizeof(*SrbIoCtl), DevExt->DcacheLineBytes);
        SrbSetSrbStatus(Srb, SRB_STATUS_INVALID_REQUEST);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    ULONG availOutBytes = psdMaxBytes - dataOffset;
    PUCHAR outData = ((PUCHAR)psd) + dataOffset;

    desc->Version = sizeof(STORAGE_PROTOCOL_DATA_DESCRIPTOR);
    desc->Size    = sizeof(STORAGE_PROTOCOL_DATA_DESCRIPTOR);

    switch (psd->DataType) {
    case NVMeDataTypeIdentify:
    {
        ULONG cns  = psd->ProtocolDataRequestValue;
        ULONG nsid = psd->ProtocolDataRequestSubValue;
        if (psd->ProtocolDataOffset < sizeof(STORAGE_PROTOCOL_SPECIFIC_DATA) ||
            psd->ProtocolDataLength < 4096U ||
            availOutBytes < 4096U) {
            InterlockedIncrement64(&DevExt->InvalidSrbRejected);
            SrbIoCtl->ReturnCode = FIRMWARE_STATUS_INVALID_PARAMETER;
            BrcmNvmeCleanCacheLines(SrbIoCtl, sizeof(*SrbIoCtl), DevExt->DcacheLineBytes);
            SrbSetSrbStatus(Srb, SRB_STATUS_DATA_OVERRUN);
            StorPortNotification(RequestComplete, DevExt, Srb);
            return TRUE;
        }

        if (cns == 1U) {
            RtlCopyMemory(outData, DevExt->IdentifyController, 4096U);
        } else if (cns == 0U && (nsid == 0U || nsid == DevExt->ActiveNsid || nsid == 0xFFFFFFFFU)) {
            RtlCopyMemory(outData, DevExt->IdentifyNamespace, 4096U);
        } else if (cns == 2U) {
            RtlZeroMemory(outData, 4096U);
            if (nsid < DevExt->ActiveNsid) {
                *(PULONG)outData = DevExt->ActiveNsid;
            }
        } else {
            InterlockedIncrement64(&DevExt->InvalidSrbRejected);
            SrbIoCtl->ReturnCode = FIRMWARE_STATUS_INVALID_PARAMETER;
            BrcmNvmeCleanCacheLines(SrbIoCtl, sizeof(*SrbIoCtl), DevExt->DcacheLineBytes);
            SrbSetSrbStatus(Srb, SRB_STATUS_INVALID_REQUEST);
            StorPortNotification(RequestComplete, DevExt, Srb);
            return TRUE;
        }

        psd->ProtocolDataOffset    = dataOffset;
        psd->ProtocolDataLength    = 4096U;
        SrbIoCtl->ReturnCode       = FIRMWARE_STATUS_SUCCESS;
        BrcmNvmeCleanCacheLines(
            SrbIoCtl,
            SrbIoCtl->HeaderLength + FIELD_OFFSET(STORAGE_PROTOCOL_DATA_DESCRIPTOR, ProtocolSpecificData) + dataOffset + 4096U,
            DevExt->DcacheLineBytes);
        SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    case NVMeDataTypeLogPage:
    {
        ULONG lid    = psd->ProtocolDataRequestValue & 0xFFU;
        ULONG subOff = psd->ProtocolDataRequestSubValue;
        if (psd->ProtocolDataOffset < sizeof(STORAGE_PROTOCOL_SPECIFIC_DATA) ||
            psd->ProtocolDataLength == 0U ||
            lid != 0x02U ||
            !DevExt->SmartLogValid ||
            subOff >= sizeof(DevExt->SmartLog)) {
            InterlockedIncrement64(&DevExt->InvalidSrbRejected);
            SrbIoCtl->ReturnCode = FIRMWARE_STATUS_INVALID_PARAMETER;
            BrcmNvmeCleanCacheLines(SrbIoCtl, sizeof(*SrbIoCtl), DevExt->DcacheLineBytes);
            SrbSetSrbStatus(Srb, SRB_STATUS_INVALID_REQUEST);
            StorPortNotification(RequestComplete, DevExt, Srb);
            return TRUE;
        }

        ULONG maxSmartBytes = (ULONG)sizeof(DevExt->SmartLog) - subOff;
        ULONG reqBytes = (psd->ProtocolDataLength < maxSmartBytes)
            ? psd->ProtocolDataLength
            : maxSmartBytes;
        if (availOutBytes < reqBytes) {
            InterlockedIncrement64(&DevExt->InvalidSrbRejected);
            SrbIoCtl->ReturnCode = FIRMWARE_STATUS_INVALID_PARAMETER;
            BrcmNvmeCleanCacheLines(SrbIoCtl, sizeof(*SrbIoCtl), DevExt->DcacheLineBytes);
            SrbSetSrbStatus(Srb, SRB_STATUS_DATA_OVERRUN);
            StorPortNotification(RequestComplete, DevExt, Srb);
            return TRUE;
        }

        RtlCopyMemory(outData, &DevExt->SmartLog[subOff], reqBytes);
        psd->ProtocolDataOffset = dataOffset;
        psd->ProtocolDataLength = reqBytes;
        SrbIoCtl->ReturnCode    = FIRMWARE_STATUS_SUCCESS;
        BrcmNvmeCleanCacheLines(
            SrbIoCtl,
            SrbIoCtl->HeaderLength + FIELD_OFFSET(STORAGE_PROTOCOL_DATA_DESCRIPTOR, ProtocolSpecificData) + dataOffset + reqBytes,
            DevExt->DcacheLineBytes);
        SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    case NVMeDataTypeFeature:
    {
        ULONG fid = psd->ProtocolDataRequestValue & 0xFFU;
        ULONG dw0 = 0U;
        if (fid == NVME_FEAT_POWER_MGMT) {
            dw0 = 0U;
        } else if (fid == NVME_FEAT_TEMP_THRESHOLD) {
            dw0 = (DevExt->WctempKelvin != 0U) ? (ULONG)DevExt->WctempKelvin : 358U;
        } else if (fid == NVME_FEAT_VOLATILE_WRITE_CACHE) {
            dw0 = DevExt->VwcEnabled ? 1U : 0U;
        } else if (fid == NVME_FEAT_NUM_QUEUES) {
            ULONG qZero = (DevExt->ActiveIoQueues > 0U) ? (ULONG)(DevExt->ActiveIoQueues - 1U) : 0U;
            dw0 = (qZero << 16) | qZero;
        } else if (fid == NVME_FEAT_APST) {
            dw0 = 0U;
        } else if (fid == NVME_FEAT_HOST_MEM_BUF) {
            dw0 = DevExt->HmbEnabled ? 1U : 0U;
        } else {
            InterlockedIncrement64(&DevExt->InvalidSrbRejected);
            SrbIoCtl->ReturnCode = FIRMWARE_STATUS_INVALID_PARAMETER;
            BrcmNvmeCleanCacheLines(SrbIoCtl, sizeof(*SrbIoCtl), DevExt->DcacheLineBytes);
            SrbSetSrbStatus(Srb, SRB_STATUS_INVALID_REQUEST);
            StorPortNotification(RequestComplete, DevExt, Srb);
            return TRUE;
        }

        psd->FixedProtocolReturnData = dw0;
        psd->ProtocolDataOffset      = 0U;
        psd->ProtocolDataLength      = 0U;
        SrbIoCtl->ReturnCode         = FIRMWARE_STATUS_SUCCESS;
        BrcmNvmeCleanCacheLines(
            SrbIoCtl,
            SrbIoCtl->HeaderLength + sizeof(STORAGE_PROTOCOL_DATA_DESCRIPTOR),
            DevExt->DcacheLineBytes);
        SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    default:
        InterlockedIncrement64(&DevExt->InvalidSrbRejected);
        SrbIoCtl->ReturnCode = FIRMWARE_STATUS_INVALID_PARAMETER;
        BrcmNvmeCleanCacheLines(SrbIoCtl, sizeof(*SrbIoCtl), DevExt->DcacheLineBytes);
        SrbSetSrbStatus(Srb, SRB_STATUS_INVALID_REQUEST);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }
}

static FORCEINLINE ULONG64
BrcmNvmeFnv1a64(
    _In_reads_bytes_(Length) const UCHAR *Data,
    _In_ ULONG Length
    )
{
    ULONG64 h = 0xCBF29CE484222325ULL;
    for (ULONG i = 0; i < Length; i++) {
        h ^= (ULONG64)Data[i];
        h *= 0x100000001B3ULL;
    }
    return h;
}

static __declspec(noinline) BOOLEAN
BrcmNvmeSubmitInternalPolledIo(
    _Inout_ PBRCMNVME_EXT DevExt,
    _In_ USHORT SlotIdx,
    _In_ UCHAR Opcode,
    _In_opt_ PVOID CachedDst,
    _In_ ULONG XferBytes,
    _In_ ULONG ReadBlocks
    )
{
    PBRCMNVME_SLOT slot = &DevExt->Slots[SlotIdx];
    slot->Generation++;
    if (slot->Generation == 0) {
        slot->Generation = 1;
    }
    slot->AssignedCid    = (USHORT)(((USHORT)slot->Generation << 8) | SlotIdx);
    slot->SubmitEpoch    = (ULONG)InterlockedCompareExchange(&DevExt->ResetEpoch, 0, 0);
    slot->Srb            = NULL;
    slot->CachedBuffer   = CachedDst;
    slot->TransferBytes  = XferBytes;
    slot->CopyOffset     = 0;
    slot->Direction      = (Opcode == NVME_OPC_READ) ? BrcmNvmeDirRead : BrcmNvmeDirFlush;
    slot->IsFua          = FALSE;
    slot->LastNvmeStatus = 0xFFFFU;
    InterlockedExchange(&slot->State, BrcmSlotInFlight);

    BRCMNVME_SQE sqe;
    RtlZeroMemory(&sqe, sizeof(sqe));
    sqe.Opcode    = Opcode;
    sqe.CommandId = slot->AssignedCid;
    sqe.Nsid      = DevExt->ActiveNsid;
    if (Opcode == NVME_OPC_READ) {
        ULONG numPages = (XferBytes + BRCMNVME_PAGE_MASK) >> BRCMNVME_PAGE_SHIFT;
        sqe.Prp1 = slot->DataPa;
        if (numPages == 2U) {
            sqe.Prp2 = slot->DataPa + BRCMNVME_PAGE_SIZE;
        } else if (numPages > 2U) {
            sqe.Prp2 = slot->PrpListPa;
        }
        sqe.Cdw10 = 0U;
        sqe.Cdw11 = 0U;
        sqe.Cdw12 = ReadBlocks - 1U;
    }

    BrcmNvmeAcquireSqLock(&DevExt->IoQueues[0]);
    BrcmNvmeEnqueueIoSqeOnQueueLocked(DevExt, &DevExt->IoQueues[0], &sqe);
    BrcmNvmeReleaseSqLock(&DevExt->IoQueues[0]);
    if (!BrcmNvmePollIoCompletionSync(DevExt, SlotIdx)) {
        return FALSE;
    }
    return (slot->LastNvmeStatus == 0U);
}

static __declspec(noinline) BOOLEAN
BrcmNvmeRunDumpPathSelfTest(
    _Inout_ PBRCMNVME_EXT DevExt,
    _Inout_ PBRCMNVME_DUMP_TEST_INFO Info
    )
{
    ULONG readBlocks = (DevExt->SectorShift >= 9U && DevExt->SectorShift <= 12U)
        ? (BRCMNVME_DUMP_MAX_XFER >> DevExt->SectorShift)
        : 0U;

    RtlZeroMemory(Info, sizeof(*Info));
    Info->Magic            = BRCMNVME_DUMP_TEST_MAGIC;
    Info->Version          = BRCMNVME_TELEMETRY_VERSION_1;
    Info->ReadsRequested   = 16U;
    Info->FlushesRequested = 4U;

    if (DevExt->DumpMode ||
        !DevExt->Initialized ||
        DevExt->ShuttingDown ||
        DevExt->DumpTestDataVa == NULL ||
        DevExt->DumpTestPrpVa == NULL ||
        DevExt->MaxSlots < 2U ||
        readBlocks == 0U ||
        DevExt->SectorSize < 512U ||
        DevExt->SectorSize + 8U > BRCMNVME_DUMP_MAX_XFER ||
        DevExt->TotalBlocks < (ULONG64)readBlocks ||
        InterlockedCompareExchange(&DevExt->ResetState, 0, 0) != (LONG)BrcmResetIdle) {
        return FALSE;
    }

    ULONG64 t0 = BrcmNvmeReadCntpct();
    BOOLEAN pausedHere = FALSE;
    if (!DevExt->AdapterPaused) {
        if (StorPortPause(DevExt, 10)) {
            DevExt->AdapterPaused = TRUE;
            pausedHere = TRUE;
        }
    }

    //
    // Quiesce in-flight NVMe commands (<= 50 ms) and claim DpcPending = 2 so
    // CompletionDpc, WatchdogTimer, and HwInterrupt cannot touch IoCqVa while
    // we exercise synchronous DumpMode polling.
    //
    BOOLEAN ownsDpcToken = FALSE;
    BOOLEAN quiesced = FALSE;
    for (ULONG waitStep = 0; waitStep < 5000U; waitStep++) {
        if (!ownsDpcToken) {
            LONG prev = InterlockedCompareExchange(&DevExt->DpcPending, 2, 1);
            if (prev == 1) {
                ownsDpcToken = TRUE;
            } else if (prev == 0 && InterlockedCompareExchange(&DevExt->DpcPending, 2, 0) == 0) {
                ownsDpcToken = TRUE;
            }
        }

        if (ownsDpcToken) {
            ULONG activeHw = 0;
            for (USHORT i = 0; i < DevExt->MaxSlots; i++) {
                LONG st = InterlockedCompareExchange(&DevExt->Slots[i].State, 0, 0);
                if (st == BrcmSlotInFlight || st == BrcmSlotCompleting) {
                    activeHw++;
                }
            }
            if (activeHw == 0U) {
                quiesced = TRUE;
                break;
            }
            (VOID)BrcmNvmeDrainIoCompletions(DevExt, DevExt->MaxSlots);
        }

        StorPortStallExecution(10);
    }

    if (!quiesced) {
        if (ownsDpcToken) {
            STOR_LOCK_HANDLE lk = { 0 };
            StorPortAcquireSpinLock(DevExt, InterruptLock, NULL, &lk);
            InterlockedExchange(&DevExt->DpcPending, 0);
            BrcmNvmeWriteReg32Posted(DevExt, NVME_REG_INTMC, 0x00000001U);
            StorPortReleaseSpinLock(DevExt, &lk);
        }
        if (pausedHere) {
            StorPortResume(DevExt);
            DevExt->AdapterPaused = FALSE;
        }
        return FALSE;
    }

    // Mask all hardware NVMe interrupts (INTMS = 0xFFFFFFFF) to match crashdump mode
    {
        STOR_LOCK_HANDLE lk = { 0 };
        StorPortAcquireSpinLock(DevExt, InterruptLock, NULL, &lk);
        BrcmNvmeWriteReg32(DevExt, NVME_REG_INTMS, 0xFFFFFFFFU);
        StorPortReleaseSpinLock(DevExt, &lk);
    }

    // Claim two Free slots exclusively (stays in BrcmSlotCompleting so HwBuildIo cannot touch them)
    LONG testIdx = -1;
    LONG scratchIdx = -1;
    for (USHORT i = 0; i < DevExt->MaxSlots; i++) {
        if (InterlockedCompareExchange(&DevExt->Slots[i].State, BrcmSlotCompleting, BrcmSlotFree) == BrcmSlotFree) {
            if (testIdx < 0) {
                testIdx = (LONG)i;
            } else {
                scratchIdx = (LONG)i;
                break;
            }
        }
    }

    if (testIdx < 0 || scratchIdx < 0 ||
        DevExt->Slots[scratchIdx].DataAllocBytes < BRCMNVME_DUMP_MAX_XFER) {
        if (testIdx >= 0) {
            InterlockedExchange(&DevExt->Slots[testIdx].State, BrcmSlotFree);
        }
        if (scratchIdx >= 0) {
            InterlockedExchange(&DevExt->Slots[scratchIdx].State, BrcmSlotFree);
        }
        {
            STOR_LOCK_HANDLE lk = { 0 };
            StorPortAcquireSpinLock(DevExt, InterruptLock, NULL, &lk);
            InterlockedExchange(&DevExt->DpcPending, 0);
            BrcmNvmeWriteReg32Posted(DevExt, NVME_REG_INTMC, 0x00000001U);
            StorPortReleaseSpinLock(DevExt, &lk);
        }
        if (pausedHere) {
            StorPortResume(DevExt);
            DevExt->AdapterPaused = FALSE;
        }
        return FALSE;
    }

    PBRCMNVME_SLOT testSlot    = &DevExt->Slots[testIdx];
    PBRCMNVME_SLOT scratchSlot = &DevExt->Slots[scratchIdx];
    PUCHAR         cachedBuf   = (PUCHAR)scratchSlot->DataVa;

    volatile VOID *savedDataVa     = testSlot->DataVa;
    ULONG64        savedDataPa     = testSlot->DataPa;
    volatile VOID *savedPrpVa      = testSlot->PrpListVa;
    ULONG64        savedPrpPa      = testSlot->PrpListPa;
    ULONG          savedAllocBytes = testSlot->DataAllocBytes;

    testSlot->DataVa         = DevExt->DumpTestDataVa;
    testSlot->DataPa         = DevExt->DumpTestDataPa;
    testSlot->PrpListVa      = DevExt->DumpTestPrpVa;
    testSlot->PrpListPa      = DevExt->DumpTestPrpPa;
    testSlot->DataAllocBytes = BRCMNVME_DUMP_MAX_XFER;
    testSlot->UncachedSlot   = TRUE;
    testSlot->InternalPolled = TRUE;

    ULONG64 refHash = 0ULL;
    for (ULONG r = 0; r < 16U; r++) {
        // Poison both cached destination and MmNonCached DMA buffer via BrcmNvmeCopyToUncached
        // before every read so stale memory can never pass MBR/GPT/FNV-1a verification!
        RtlFillMemory(cachedBuf, BRCMNVME_DUMP_MAX_XFER, (UCHAR)(0xA5U ^ r));
        BrcmNvmeCopyToUncached(testSlot->DataVa, cachedBuf, BRCMNVME_DUMP_MAX_XFER);
        RtlFillMemory(cachedBuf, BRCMNVME_DUMP_MAX_XFER, (UCHAR)(0x5AU ^ r));

        if (BrcmNvmeSubmitInternalPolledIo(
                DevExt,
                (USHORT)testIdx,
                NVME_OPC_READ,
                cachedBuf,
                BRCMNVME_DUMP_MAX_XFER,
                readBlocks)) {
            Info->ReadsCompleted++;
            USHORT mbrSig = (USHORT)((USHORT)cachedBuf[510] | ((USHORT)cachedBuf[511] << 8));
            const UCHAR *gptSig = &cachedBuf[DevExt->SectorSize];
            ULONG64 curHash = BrcmNvmeFnv1a64(cachedBuf, BRCMNVME_DUMP_MAX_XFER);
            if (r == 0U) {
                refHash = curHash;
                Info->MbrSignature  = mbrSig;
                Info->Read32KHash64 = curHash;
                RtlCopyMemory(Info->GptSignature, gptSig, 8U);
            }
            if (mbrSig == 0xAA55U &&
                RtlEqualMemory(gptSig, "EFI PART", 8U) &&
                curHash == refHash) {
                Info->ReadsVerified++;
            }
        } else {
            Info->NvmeStatusErrors++;
        }
    }

    for (ULONG f = 0; f < 4U; f++) {
        if (BrcmNvmeSubmitInternalPolledIo(
                DevExt,
                (USHORT)testIdx,
                NVME_OPC_FLUSH,
                NULL,
                0U,
                0U)) {
            Info->FlushesCompleted++;
        } else {
            Info->NvmeStatusErrors++;
        }
    }

    BrcmNvmeInvalidateCacheRange(DevExt, cachedBuf, BRCMNVME_DUMP_MAX_XFER);

    testSlot->DataVa         = savedDataVa;
    testSlot->DataPa         = savedDataPa;
    testSlot->PrpListVa      = savedPrpVa;
    testSlot->PrpListPa      = savedPrpPa;
    testSlot->DataAllocBytes = savedAllocBytes;
    testSlot->UncachedSlot   = FALSE;
    testSlot->InternalPolled = FALSE;
    testSlot->LastNvmeStatus = 0U;
    BRCMNVME_DMB_SY();

    InterlockedExchange(&testSlot->State, BrcmSlotFree);
    InterlockedExchange(&scratchSlot->State, BrcmSlotFree);

    // Restore INTMC = 1 under InterruptLock and resume StorPort queue
    {
        BOOLEAN reissueDpc = FALSE;
        STOR_LOCK_HANDLE lk = { 0 };
        StorPortAcquireSpinLock(DevExt, InterruptLock, NULL, &lk);
        for (USHORT q = 0; q < DevExt->ActiveIoQueues; q++) {
            PBRCMNVME_IO_QUEUE ioq = &DevExt->IoQueues[q];
            if (ioq->CqUnrung > 0U && ioq->CqVa != NULL) {
                BrcmNvmeRingCqDoorbell(DevExt, ioq->QueueId, ioq->CqHead);
                ioq->CqUnrung = 0U;
            }
        }
        if (BrcmNvmeAnyCqHasReadyCqe(DevExt)) {
            InterlockedExchange(&DevExt->DpcPending, 1);
            reissueDpc = TRUE;
        } else {
            DevExt->ConsecutiveDpcYields = 0;
            InterlockedExchange(&DevExt->DpcPending, 0);
            BrcmNvmeWriteReg32Posted(DevExt, NVME_REG_INTMC, 0x00000001U);
        }
        StorPortReleaseSpinLock(DevExt, &lk);
        if (reissueDpc) {
            StorPortIssueDpc(DevExt, &DevExt->CompletionDpc, NULL, NULL);
        }
    }

    if (pausedHere) {
        StorPortResume(DevExt);
        DevExt->AdapterPaused = FALSE;
    }

    ULONG64 t1 = BrcmNvmeReadCntpct();
    if (t1 > t0 && DevExt->QpcFreqHz > 0ULL) {
        Info->ElapsedUs = (ULONG)(((t1 - t0) * 1000000ULL) / DevExt->QpcFreqHz);
    }
    Info->PolledCompletionsTotal = (ULONG64)InterlockedCompareExchange64(&DevExt->PolledCompletions, 0, 0);

    return (Info->ReadsCompleted == 16U &&
            Info->ReadsVerified == 16U &&
            Info->FlushesCompleted == 4U &&
            Info->NvmeStatusErrors == 0U);
}

static __declspec(noinline) BOOLEAN
BrcmNvmeHandleIoControl(
    _Inout_ PBRCMNVME_EXT DevExt,
    _Inout_ PVOID Srb
    )
{
    PSRB_IO_CONTROL srbIoCtl = (PSRB_IO_CONTROL)SrbGetDataBuffer(Srb);
    ULONG bufLen = SrbGetDataTransferLength(Srb);

    if (srbIoCtl == NULL ||
        bufLen < sizeof(SRB_IO_CONTROL) ||
        srbIoCtl->HeaderLength < sizeof(SRB_IO_CONTROL) ||
        (srbIoCtl->HeaderLength & 3U) != 0U ||
        srbIoCtl->HeaderLength > bufLen ||
        srbIoCtl->Length > (bufLen - srbIoCtl->HeaderLength)) {
        InterlockedIncrement64(&DevExt->InvalidSrbRejected);
        SrbSetSrbStatus(Srb, SRB_STATUS_INVALID_REQUEST);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    PUCHAR payload = ((PUCHAR)srbIoCtl) + srbIoCtl->HeaderLength;
    ULONG payloadLen = srbIoCtl->Length;

    if (RtlEqualMemory(srbIoCtl->Signature, IOCTL_MINIPORT_SIGNATURE_QUERY_PROTOCOL, 8)) {
        return BrcmNvmeHandleProtocolQuery(DevExt, Srb, srbIoCtl, payload, payloadLen);
    }

    if (RtlEqualMemory(srbIoCtl->Signature, IOCTL_MINIPORT_SIGNATURE_QUERY_TEMPERATURE, 8)) {
        if (payloadLen < sizeof(STORAGE_TEMPERATURE_DATA_DESCRIPTOR)) {
            InterlockedIncrement64(&DevExt->InvalidSrbRejected);
            srbIoCtl->ReturnCode = FIRMWARE_STATUS_INVALID_PARAMETER;
            BrcmNvmeCleanCacheLines(srbIoCtl, sizeof(*srbIoCtl), DevExt->DcacheLineBytes);
            SrbSetSrbStatus(Srb, SRB_STATUS_DATA_OVERRUN);
            StorPortNotification(RequestComplete, DevExt, Srb);
            return TRUE;
        }
        PSTORAGE_TEMPERATURE_DATA_DESCRIPTOR tdesc = (PSTORAGE_TEMPERATURE_DATA_DESCRIPTOR)payload;
        RtlZeroMemory(tdesc, sizeof(*tdesc));
        tdesc->Version = sizeof(STORAGE_TEMPERATURE_DATA_DESCRIPTOR);
        tdesc->Size    = sizeof(STORAGE_TEMPERATURE_DATA_DESCRIPTOR);
        tdesc->CriticalTemperature = (DevExt->CctempKelvin >= 273U && DevExt->CctempKelvin <= 450U)
            ? (SHORT)(DevExt->CctempKelvin - 273U)
            : 85;
        tdesc->WarningTemperature = (DevExt->WctempKelvin >= 273U && DevExt->WctempKelvin <= 450U)
            ? (SHORT)(DevExt->WctempKelvin - 273U)
            : 70;
        tdesc->InfoCount = 1;
        tdesc->TemperatureInfo[0].Index                = 0;
        tdesc->TemperatureInfo[0].Temperature          = (SHORT)((DevExt->TempCelsius > 0) ? DevExt->TempCelsius : 35);
        tdesc->TemperatureInfo[0].OverThreshold        = tdesc->WarningTemperature;
        tdesc->TemperatureInfo[0].UnderThreshold       = 0;
        tdesc->TemperatureInfo[0].OverThresholdChangable  = FALSE;
        tdesc->TemperatureInfo[0].UnderThresholdChangable = FALSE;
        srbIoCtl->ReturnCode = FIRMWARE_STATUS_SUCCESS;
        BrcmNvmeCleanCacheLines(
            srbIoCtl,
            srbIoCtl->HeaderLength + sizeof(STORAGE_TEMPERATURE_DATA_DESCRIPTOR),
            DevExt->DcacheLineBytes);
        SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    if (!RtlEqualMemory(srbIoCtl->Signature, BRCMNVME_DIAG_SIGNATURE, BRCMNVME_DIAG_SIGNATURE_LEN)) {
        InterlockedIncrement64(&DevExt->InvalidSrbRejected);
        SrbSetSrbStatus(Srb, SRB_STATUS_INVALID_REQUEST);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    switch (srbIoCtl->ControlCode) {
    case BRCMNVME_DIAG_OP_GET_TELEMETRY:
    {
        if (payloadLen < sizeof(BRCMNVME_TELEMETRY_V1)) {
            InterlockedIncrement64(&DevExt->InvalidSrbRejected);
            srbIoCtl->ReturnCode = BRCMNVME_DIAG_STATUS_BUFFER_TOO_SMALL;
            BrcmNvmeCleanCacheLines(srbIoCtl, sizeof(*srbIoCtl), DevExt->DcacheLineBytes);
            SrbSetSrbStatus(Srb, SRB_STATUS_INVALID_REQUEST);
            StorPortNotification(RequestComplete, DevExt, Srb);
            return TRUE;
        }

        PBRCMNVME_TELEMETRY_V1 tel = (PBRCMNVME_TELEMETRY_V1)payload;
        RtlZeroMemory(tel, sizeof(*tel));

        tel->Version       = BRCMNVME_TELEMETRY_VERSION_1;
        tel->Size          = sizeof(BRCMNVME_TELEMETRY_V1);
        tel->DriverVersion = BRCMNVME_DRIVER_VERSION_1_6_2_0;
        tel->Flags         = BrcmNvmeComposeTelemetryFlags(DevExt);

        tel->MaxIsrUs     = (ULONG)InterlockedCompareExchange(&DevExt->MaxIsrUs, 0, 0);
        tel->MaxDpcUs     = (ULONG)InterlockedCompareExchange(&DevExt->MaxDpcUs, 0, 0);
        tel->MaxResetUs   = (ULONG)InterlockedCompareExchange(&DevExt->MaxResetUs, 0, 0);
        tel->QpcFreqHz    = (ULONG)DevExt->QpcFreqHz;

        tel->IoQueueDepth = DevExt->IoQueueDepth;
        tel->MaxSlots     = DevExt->MaxSlots;
        tel->MaxXferBytes = DevExt->MaxXferBytes;
        tel->SectorSize   = DevExt->SectorSize;

        tel->ResetEpoch           = (ULONG)InterlockedCompareExchange(&DevExt->ResetEpoch, 0, 0);
        tel->BusResetCount        = (ULONG)InterlockedCompareExchange(&DevExt->BusResetCount, 0, 0);
        tel->InjectedResetCount   = (ULONG)InterlockedCompareExchange(&DevExt->InjectedResetCount, 0, 0);
        tel->StalePreallocDropped = (ULONG)InterlockedCompareExchange(&DevExt->StalePreallocDropped, 0, 0);

        tel->SpuriousIrqCount = (ULONG)InterlockedCompareExchange(&DevExt->SpuriousIrqCount, 0, 0);
        tel->BusyCount        = (ULONG)InterlockedCompareExchange(&DevExt->BusyCount, 0, 0);
        tel->WatchdogTriggers = (ULONG)InterlockedCompareExchange(&DevExt->WatchdogTriggers, 0, 0);

        ULONG  inFlight = 0;
        USHORT cntFree = 0, cntBuilding = 0, cntAborted = 0, cntStaged = 0;
        for (USHORT i = 0; i < DevExt->MaxSlots; i++) {
            LONG st = InterlockedCompareExchange(&DevExt->Slots[i].State, 0, 0);
            if (st == BrcmSlotFree)                 { cntFree++; }
            else if (st == BrcmSlotBuilding)        { cntBuilding++; }
            else if (st == BrcmSlotAbortedBuilding) { cntAborted++; }
            else if (st == BrcmSlotStaged)          { cntStaged++; }
            else if (st == BrcmSlotInFlight ||
                     st == BrcmSlotCopying ||
                     st == BrcmSlotCompleting)      { inFlight++; }
        }
        tel->ActiveInFlight = inFlight;
        tel->ActiveFree     = cntFree;
        tel->ActiveBuilding = cntBuilding;
        tel->ActiveAborted  = cntAborted;
        tel->ActiveStaged   = cntStaged;

        tel->SmartCritWarn  = DevExt->SmartCritWarn;
        tel->TempCelsius    = DevExt->TempCelsius;
        tel->AvailableSpare = DevExt->AvailableSpare;
        tel->PercentageUsed = DevExt->PercentageUsed;
        tel->NvmeIoErrors   = (ULONG)InterlockedCompareExchange(&DevExt->NvmeIoErrors, 0, 0);

        tel->TotalBlocks   = DevExt->TotalBlocks;
        tel->TotalReads    = (ULONG64)InterlockedCompareExchange64(&DevExt->TotalReads, 0, 0);
        tel->TotalWrites   = (ULONG64)InterlockedCompareExchange64(&DevExt->TotalWrites, 0, 0);
        tel->TotalFlushes  = (ULONG64)InterlockedCompareExchange64(&DevExt->TotalFlushes, 0, 0);
        tel->TotalUnmaps   = (ULONG64)InterlockedCompareExchange64(&DevExt->TotalUnmaps, 0, 0);
        tel->TotalIsrCount = (ULONG64)InterlockedCompareExchange64(&DevExt->TotalIsrCount, 0, 0);
        tel->TotalDpcCount = (ULONG64)InterlockedCompareExchange64(&DevExt->TotalDpcCount, 0, 0);

        ULONG modelLen = sizeof(DevExt->ModelNumber);
        while (modelLen > 0 && (DevExt->ModelNumber[modelLen - 1] == ' ' || DevExt->ModelNumber[modelLen - 1] == '\0')) {
            modelLen--;
        }
        if (modelLen >= sizeof(tel->Model)) {
            modelLen = sizeof(tel->Model) - 1U;
        }
        if (modelLen > 0) {
            RtlCopyMemory(tel->Model, DevExt->ModelNumber, modelLen);
        }
        tel->Model[modelLen] = '\0';

        tel->CachedBounceEnabled = DevExt->CachedBounceEnabled ? 1U : 0U;
        tel->DcacheLineBytes     = DevExt->DcacheLineBytes;
        tel->DpcYieldCount       = (ULONG64)InterlockedCompareExchange64(&DevExt->DpcYieldCount, 0, 0);
        tel->CacheCleanBytes     = (ULONG64)InterlockedCompareExchange64(&DevExt->CacheCleanBytes, 0, 0);
        tel->CacheInvalBytes     = (ULONG64)InterlockedCompareExchange64(&DevExt->CacheInvalBytes, 0, 0);
        tel->TotalIsrTicks       = (ULONG64)__iso_volatile_load64((const volatile __int64 *)&DevExt->TotalIsrTicks);
        tel->TotalDpcTicks       = (ULONG64)InterlockedCompareExchange64(&DevExt->TotalDpcTicks, 0, 0);
        tel->IsrOver10UsCount    = (ULONG)__iso_volatile_load32((const volatile __int32 *)&DevExt->IsrOver10UsCount);
        tel->DpcOver50UsCount    = (ULONG)InterlockedCompareExchange(&DevExt->DpcOver50UsCount, 0, 0);
        tel->MaxResetStepUs      = (ULONG)InterlockedCompareExchange(&DevExt->MaxResetStepUs, 0, 0);
        tel->SmartRefreshCount   = (ULONG)InterlockedCompareExchange(&DevExt->SmartRefreshCount, 0, 0);
        tel->FuaWrites           = (ULONG64)InterlockedCompareExchange64(&DevExt->FuaWrites, 0, 0);
        tel->PolledCompletions   = (ULONG64)InterlockedCompareExchange64(&DevExt->PolledCompletions, 0, 0);
        tel->InvalidSrbRejected  = (ULONG64)InterlockedCompareExchange64(&DevExt->InvalidSrbRejected, 0, 0);
        tel->ActiveIoQueues      = (ULONG)DevExt->ActiveIoQueues;
        tel->DpcPassiveHandoffs  = (ULONG)InterlockedCompareExchange(&DevExt->DpcPassiveHandoffs, 0, 0);

        srbIoCtl->ReturnCode = BRCMNVME_DIAG_STATUS_OK;
        BrcmNvmeCleanCacheLines(
            srbIoCtl,
            srbIoCtl->HeaderLength + sizeof(BRCMNVME_TELEMETRY_V1),
            DevExt->DcacheLineBytes);
        SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    case BRCMNVME_DIAG_OP_GET_SMART:
    {
        if (payloadLen < sizeof(BRCMNVME_SMART_INFO)) {
            InterlockedIncrement64(&DevExt->InvalidSrbRejected);
            srbIoCtl->ReturnCode = BRCMNVME_DIAG_STATUS_BUFFER_TOO_SMALL;
            BrcmNvmeCleanCacheLines(srbIoCtl, sizeof(*srbIoCtl), DevExt->DcacheLineBytes);
            SrbSetSrbStatus(Srb, SRB_STATUS_INVALID_REQUEST);
            StorPortNotification(RequestComplete, DevExt, Srb);
            return TRUE;
        }

        PBRCMNVME_SMART_INFO sm = (PBRCMNVME_SMART_INFO)payload;
        RtlZeroMemory(sm, sizeof(*sm));
        sm->Version                 = BRCMNVME_TELEMETRY_VERSION_1;
        sm->Size                    = sizeof(BRCMNVME_SMART_INFO);
        sm->CriticalWarning         = DevExt->SmartLog[0];
        sm->AvailableSpare          = DevExt->SmartLog[3];
        sm->AvailableSpareThreshold = DevExt->SmartLog[4];
        sm->PercentageUsed          = DevExt->SmartLog[5];
        sm->CompositeTempKelvin     = *(const UNALIGNED USHORT *)&DevExt->SmartLog[1];
        sm->CompositeTempCelsius    = (USHORT)DevExt->TempCelsius;
        sm->DataUnitsReadLo         = *(const UNALIGNED ULONG64 *)&DevExt->SmartLog[32];
        sm->DataUnitsWrittenLo      = *(const UNALIGNED ULONG64 *)&DevExt->SmartLog[48];
        sm->HostReadCommandsLo      = *(const UNALIGNED ULONG64 *)&DevExt->SmartLog[64];
        sm->HostWriteCommandsLo     = *(const UNALIGNED ULONG64 *)&DevExt->SmartLog[80];
        sm->PowerCyclesLo           = *(const UNALIGNED ULONG64 *)&DevExt->SmartLog[112];
        sm->PowerOnHoursLo          = *(const UNALIGNED ULONG64 *)&DevExt->SmartLog[128];
        sm->UnsafeShutdownsLo       = *(const UNALIGNED ULONG64 *)&DevExt->SmartLog[144];
        sm->MediaErrorsLo           = *(const UNALIGNED ULONG64 *)&DevExt->SmartLog[160];
        sm->ErrorLogEntriesLo       = *(const UNALIGNED ULONG64 *)&DevExt->SmartLog[176];
        sm->SmartRefreshCount       = (ULONG)InterlockedCompareExchange(&DevExt->SmartRefreshCount, 0, 0);
        sm->MaxResetStepUs          = (ULONG)InterlockedCompareExchange(&DevExt->MaxResetStepUs, 0, 0);
        sm->GracefulShutdownCount   = (ULONG)InterlockedCompareExchange(&DevExt->GracefulShutdownCount, 0, 0);
        sm->ActiveNsid              = DevExt->ActiveNsid;
        sm->Flags                   = BrcmNvmeComposeTelemetryFlags(DevExt);
        RtlCopyMemory(sm->RawLog, DevExt->SmartLog, sizeof(sm->RawLog));

        srbIoCtl->ReturnCode = BRCMNVME_DIAG_STATUS_OK;
        BrcmNvmeCleanCacheLines(
            srbIoCtl,
            srbIoCtl->HeaderLength + sizeof(BRCMNVME_SMART_INFO),
            DevExt->DcacheLineBytes);
        SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    case BRCMNVME_DIAG_OP_RESET_COUNTERS:
    {
        STOR_LOCK_HANDLE lockHandle = { 0 };
        StorPortAcquireSpinLock(DevExt, InterruptLock, NULL, &lockHandle);
        __iso_volatile_store32((volatile __int32 *)&DevExt->MaxIsrUs, 0);
        __iso_volatile_store32((volatile __int32 *)&DevExt->IsrOver10UsCount, 0);
        __iso_volatile_store32((volatile __int32 *)&DevExt->SpuriousIrqCount, 0);
        __iso_volatile_store64((volatile __int64 *)&DevExt->TotalIsrCount, 0);
        __iso_volatile_store64((volatile __int64 *)&DevExt->TotalIsrTicks, 0);
        StorPortReleaseSpinLock(DevExt, &lockHandle);

        InterlockedExchange(&DevExt->MaxDpcUs, 0);
        InterlockedExchange(&DevExt->DpcOver50UsCount, 0);
        InterlockedExchange(&DevExt->MaxResetUs, 0);
        InterlockedExchange(&DevExt->MaxResetStepUs, 0);
        InterlockedExchange(&DevExt->BusResetCount, 0);
        InterlockedExchange(&DevExt->InjectedResetCount, 0);
        InterlockedExchange(&DevExt->StalePreallocDropped, 0);
        InterlockedExchange(&DevExt->BusyCount, 0);
        InterlockedExchange(&DevExt->WatchdogTriggers, 0);
        InterlockedExchange(&DevExt->NvmeIoErrors, 0);
        InterlockedExchange64(&DevExt->TotalReads, 0);
        InterlockedExchange64(&DevExt->TotalWrites, 0);
        InterlockedExchange64(&DevExt->TotalFlushes, 0);
        InterlockedExchange64(&DevExt->TotalUnmaps, 0);
        InterlockedExchange64(&DevExt->TotalDpcCount, 0);
        InterlockedExchange64(&DevExt->TotalDpcTicks, 0);
        InterlockedExchange64(&DevExt->DpcYieldCount, 0);
        InterlockedExchange64(&DevExt->CacheCleanBytes, 0);
        InterlockedExchange64(&DevExt->CacheInvalBytes, 0);
        InterlockedExchange64(&DevExt->FuaWrites, 0);
        InterlockedExchange64(&DevExt->PolledCompletions, 0);
        InterlockedExchange64(&DevExt->InvalidSrbRejected, 0);
        InterlockedExchange(&DevExt->DpcPassiveHandoffs, 0);
        InterlockedExchange(&DevExt->FuaTestRemaining, 0);
        srbIoCtl->ReturnCode = BRCMNVME_DIAG_STATUS_OK;
        BrcmNvmeCleanCacheLines(srbIoCtl, sizeof(*srbIoCtl), DevExt->DcacheLineBytes);
        SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    case BRCMNVME_DIAG_OP_FORCE_RESET:
    {
        if (!DevExt->AllowFaultInject) {
            InterlockedIncrement64(&DevExt->InvalidSrbRejected);
            srbIoCtl->ReturnCode = BRCMNVME_DIAG_STATUS_ACCESS_DENIED;
            BrcmNvmeCleanCacheLines(srbIoCtl, sizeof(*srbIoCtl), DevExt->DcacheLineBytes);
            SrbSetSrbStatus(Srb, SRB_STATUS_ERROR);
            StorPortNotification(RequestComplete, DevExt, Srb);
            return TRUE;
        }
        if (payloadLen < sizeof(BRCMNVME_FORCE_RESET_REQ)) {
            InterlockedIncrement64(&DevExt->InvalidSrbRejected);
            srbIoCtl->ReturnCode = BRCMNVME_DIAG_STATUS_INVALID_PARAM;
            BrcmNvmeCleanCacheLines(srbIoCtl, sizeof(*srbIoCtl), DevExt->DcacheLineBytes);
            SrbSetSrbStatus(Srb, SRB_STATUS_INVALID_REQUEST);
            StorPortNotification(RequestComplete, DevExt, Srb);
            return TRUE;
        }
        PBRCMNVME_FORCE_RESET_REQ req = (PBRCMNVME_FORCE_RESET_REQ)payload;
        if (req->Magic != BRCMNVME_FORCE_RESET_MAGIC || req->Flags != 0U) {
            InterlockedIncrement64(&DevExt->InvalidSrbRejected);
            srbIoCtl->ReturnCode = BRCMNVME_DIAG_STATUS_INVALID_PARAM;
            BrcmNvmeCleanCacheLines(srbIoCtl, sizeof(*srbIoCtl), DevExt->DcacheLineBytes);
            SrbSetSrbStatus(Srb, SRB_STATUS_INVALID_REQUEST);
            StorPortNotification(RequestComplete, DevExt, Srb);
            return TRUE;
        }
        if ((!DevExt->Initialized &&
             InterlockedCompareExchange(&DevExt->ResetState, 0, 0) == (LONG)BrcmResetIdle) ||
            DevExt->ShuttingDown) {
            srbIoCtl->ReturnCode = BRCMNVME_DIAG_STATUS_RESET_FAILED;
            BrcmNvmeCleanCacheLines(srbIoCtl, sizeof(*srbIoCtl), DevExt->DcacheLineBytes);
            SrbSetSrbStatus(Srb, SRB_STATUS_ERROR);
            StorPortNotification(RequestComplete, DevExt, Srb);
            return TRUE;
        }

        //
        // Pre-pause adapter at DISPATCH_LEVEL before acquiring InterruptLock so
        // StorPortPause lock work does not inflate DIRQL hold time!
        //
        if (!DevExt->DumpMode && !DevExt->AdapterPaused &&
            DevExt->ResetTimerHandle != NULL && DevExt->IdentifyValid) {
            if (StorPortPause(DevExt, 10)) {
                DevExt->AdapterPaused = TRUE;
            }
        }

        //
        // StartIoLock is already held by StorPort in HwStartIo; acquire InterruptLock
        // to match HwResetBus locking contract before calling BrcmNvmeResetLocked.
        //
        STOR_LOCK_HANDLE lockHandle = { 0 };
        StorPortAcquireSpinLock(DevExt, InterruptLock, NULL, &lockHandle);
        BOOLEAN ok = BrcmNvmeResetLocked(DevExt, TRUE, TRUE);
        StorPortReleaseSpinLock(DevExt, &lockHandle);

        if (!DevExt->DumpMode &&
            InterlockedCompareExchange(&DevExt->ResetState, 0, 0) != (LONG)BrcmResetIdle &&
            InterlockedCompareExchange(&DevExt->ResetDpcQueued, 1, 0) == 0) {
            StorPortIssueDpc(DevExt, &DevExt->ResetDpc, NULL, NULL);
        }

        srbIoCtl->ReturnCode = ok ? BRCMNVME_DIAG_STATUS_OK : BRCMNVME_DIAG_STATUS_RESET_FAILED;
        BrcmNvmeCleanCacheLines(srbIoCtl, sizeof(*srbIoCtl), DevExt->DcacheLineBytes);
        SrbSetSrbStatus(Srb, ok ? SRB_STATUS_SUCCESS : SRB_STATUS_ERROR);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    case BRCMNVME_DIAG_OP_TEST_DUMP_PATH:
    {
        if (!DevExt->AllowFaultInject) {
            InterlockedIncrement64(&DevExt->InvalidSrbRejected);
            srbIoCtl->ReturnCode = BRCMNVME_DIAG_STATUS_ACCESS_DENIED;
            BrcmNvmeCleanCacheLines(srbIoCtl, sizeof(*srbIoCtl), DevExt->DcacheLineBytes);
            SrbSetSrbStatus(Srb, SRB_STATUS_ERROR);
            StorPortNotification(RequestComplete, DevExt, Srb);
            return TRUE;
        }
        if (payloadLen < sizeof(BRCMNVME_DUMP_TEST_INFO)) {
            InterlockedIncrement64(&DevExt->InvalidSrbRejected);
            srbIoCtl->ReturnCode = BRCMNVME_DIAG_STATUS_BUFFER_TOO_SMALL;
            BrcmNvmeCleanCacheLines(srbIoCtl, sizeof(*srbIoCtl), DevExt->DcacheLineBytes);
            SrbSetSrbStatus(Srb, SRB_STATUS_INVALID_REQUEST);
            StorPortNotification(RequestComplete, DevExt, Srb);
            return TRUE;
        }
        PBRCMNVME_DUMP_TEST_INFO dumpInfo = (PBRCMNVME_DUMP_TEST_INFO)payload;
        if (dumpInfo->Magic != BRCMNVME_DUMP_TEST_MAGIC) {
            InterlockedIncrement64(&DevExt->InvalidSrbRejected);
            srbIoCtl->ReturnCode = BRCMNVME_DIAG_STATUS_INVALID_PARAM;
            BrcmNvmeCleanCacheLines(srbIoCtl, sizeof(*srbIoCtl), DevExt->DcacheLineBytes);
            SrbSetSrbStatus(Srb, SRB_STATUS_INVALID_REQUEST);
            StorPortNotification(RequestComplete, DevExt, Srb);
            return TRUE;
        }

        BOOLEAN dumpOk = BrcmNvmeRunDumpPathSelfTest(DevExt, dumpInfo);
        srbIoCtl->ReturnCode = dumpOk ? BRCMNVME_DIAG_STATUS_OK : BRCMNVME_DIAG_STATUS_DUMP_TEST_FAILED;
        BrcmNvmeCleanCacheLines(
            srbIoCtl,
            srbIoCtl->HeaderLength + sizeof(BRCMNVME_DUMP_TEST_INFO),
            DevExt->DcacheLineBytes);
        SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    case BRCMNVME_DIAG_OP_ARM_FUA_TEST:
    {
        if (payloadLen < sizeof(BRCMNVME_FUA_TEST_REQ)) {
            InterlockedIncrement64(&DevExt->InvalidSrbRejected);
            srbIoCtl->ReturnCode = BRCMNVME_DIAG_STATUS_BUFFER_TOO_SMALL;
            BrcmNvmeCleanCacheLines(srbIoCtl, sizeof(*srbIoCtl), DevExt->DcacheLineBytes);
            SrbSetSrbStatus(Srb, SRB_STATUS_INVALID_REQUEST);
            StorPortNotification(RequestComplete, DevExt, Srb);
            return TRUE;
        }
        const BRCMNVME_FUA_TEST_REQ *fuaReq = (const BRCMNVME_FUA_TEST_REQ *)payload;
        if (fuaReq->Magic != BRCMNVME_FUA_TEST_MAGIC ||
            fuaReq->Flags != 0U ||
            fuaReq->Reserved != 0U ||
            fuaReq->Count > BRCMNVME_FUA_TEST_MAX_COUNT) {
            InterlockedIncrement64(&DevExt->InvalidSrbRejected);
            srbIoCtl->ReturnCode = BRCMNVME_DIAG_STATUS_INVALID_PARAM;
            BrcmNvmeCleanCacheLines(srbIoCtl, sizeof(*srbIoCtl), DevExt->DcacheLineBytes);
            SrbSetSrbStatus(Srb, SRB_STATUS_INVALID_REQUEST);
            StorPortNotification(RequestComplete, DevExt, Srb);
            return TRUE;
        }
        InterlockedExchange(&DevExt->FuaTestRemaining, (LONG)fuaReq->Count);
        srbIoCtl->ReturnCode = BRCMNVME_DIAG_STATUS_OK;
        BrcmNvmeCleanCacheLines(srbIoCtl, sizeof(*srbIoCtl), DevExt->DcacheLineBytes);
        SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    default:
        InterlockedIncrement64(&DevExt->InvalidSrbRejected);
        srbIoCtl->ReturnCode = BRCMNVME_DIAG_STATUS_INVALID_OP;
        BrcmNvmeCleanCacheLines(srbIoCtl, sizeof(*srbIoCtl), DevExt->DcacheLineBytes);
        SrbSetSrbStatus(Srb, SRB_STATUS_INVALID_REQUEST);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }
}

static FORCEINLINE UCHAR
BrcmNvmeMinCdbLength(
    _In_ UCHAR Opcode
    )
{
    UCHAR group = (UCHAR)((Opcode >> 5) & 0x07U);
    switch (group) {
    case 0U: return 6U;   // 0x00..0x1F (6-byte CDBs)
    case 1U:              // 0x20..0x3F (10-byte CDBs)
    case 2U: return 10U;  // 0x40..0x5F (10-byte CDBs)
    case 4U: return 16U;  // 0x80..0x9F (16-byte CDBs)
    case 5U: return 12U;  // 0xA0..0xBF (12-byte CDBs)
    default: return 1U;
    }
}

BOOLEAN
BrcmNvmeHwBuildIo(
    _In_ PVOID HwDeviceExtension,
    _In_ PSCSI_REQUEST_BLOCK SrbIn
    )
{
    PBRCMNVME_EXT devExt = (PBRCMNVME_EXT)HwDeviceExtension;
    PVOID srb = (PVOID)SrbIn;
    PBRCMNVME_SRB_EXT srbExt = (PBRCMNVME_SRB_EXT)SrbGetMiniportContext(srb);

    if (srbExt != NULL) {
        srbExt->PreallocatedSlot  = -1;
        srbExt->PreallocatedCid   = 0;
        srbExt->PreallocatedQueue = 0;
        srbExt->PreallocatedEpoch = 0;
    }

    if (devExt == NULL || devExt->DumpMode || !devExt->Initialized || devExt->ShuttingDown || srbExt == NULL) {
        return TRUE;
    }

    //
    // Pre-stage WRITE payload into an MmNonCached slot buffer here in HwBuildIo
    // (runs concurrently WITHOUT StartIoLock held!) using the 5-state lockless FSM.
    //
    if (SrbGetSrbFunction(srb) == SRB_FUNCTION_EXECUTE_SCSI &&
        SrbGetPathId(srb) == 0 && SrbGetTargetId(srb) == 0 && SrbGetLun(srb) == 0) {
        PCDB cdbObj = SrbGetCdb(srb);
        UCHAR cdbLen = SrbGetCdbLength(srb);
        if (cdbObj != NULL && cdbLen >= 6U) {
            const UCHAR *cdb = (const UCHAR *)cdbObj;
            UCHAR op = cdb[0];
            if (cdbLen < BrcmNvmeMinCdbLength(op)) {
                return TRUE;
            }
            ULONG blocks = 0;
            ULONG64 lba = 0;
            BOOLEAN isWrite = FALSE;
            BOOLEAN isReadWrite = FALSE;

            if (op == SCSIOP_WRITE6 || op == SCSIOP_READ6) {
                isReadWrite = TRUE;
                isWrite = (op == SCSIOP_WRITE6);
                lba = (ULONG64)(((ULONG)(cdb[1] & 0x1FU) << 16) | ((ULONG)cdb[2] << 8) | (ULONG)cdb[3]);
                blocks = (cdb[4] == 0) ? 256U : (ULONG)cdb[4];
            } else if (op == SCSIOP_WRITE || op == SCSIOP_READ) {
                isReadWrite = TRUE;
                isWrite = (op == SCSIOP_WRITE);
                lba = (ULONG64)BrcmBe32ToCpu(&cdb[2]);
                blocks = (ULONG)BrcmBe16ToCpu(&cdb[7]);
            } else if (op == SCSIOP_WRITE12 || op == SCSIOP_READ12) {
                isReadWrite = TRUE;
                isWrite = (op == SCSIOP_WRITE12);
                lba = (ULONG64)BrcmBe32ToCpu(&cdb[2]);
                blocks = BrcmBe32ToCpu(&cdb[6]);
            } else if (op == SCSIOP_WRITE16 || op == SCSIOP_READ16) {
                isReadWrite = TRUE;
                isWrite = (op == SCSIOP_WRITE16);
                lba = BrcmBe64ToCpu(&cdb[2]);
                blocks = BrcmBe32ToCpu(&cdb[10]);
            }

            if (isReadWrite && blocks > 0 && lba < devExt->TotalBlocks &&
                (ULONG64)blocks <= (devExt->TotalBlocks - lba)) {
                ULONG64 xferBytes64 = (ULONG64)blocks << devExt->SectorShift;
                PVOID dataBuf = SrbGetDataBuffer(srb);
                if (dataBuf != NULL &&
                    xferBytes64 <= (ULONG64)devExt->MaxXferBytes &&
                    xferBytes64 <= (ULONG64)SrbGetDataTransferLength(srb)) {
                    USHORT qIdx = BrcmNvmeCurrentQueueIndex(devExt);
                    LONG slotIdx = BrcmNvmeAcquireSlotForQueue(devExt, qIdx, BrcmSlotBuilding);
                    if (slotIdx >= 0) {
                        ULONG xferBytes = (ULONG)xferBytes64;
                        PBRCMNVME_SLOT slot = &devExt->Slots[slotIdx];
                        ULONG  epoch = slot->SubmitEpoch;
                        USHORT cid   = slot->AssignedCid;
                        ULONG  dline = (devExt->DcacheLineBytes >= 16U) ? devExt->DcacheLineBytes : 64U;
                        slot->Direction       = isWrite ? BrcmNvmeDirWrite : BrcmNvmeDirRead;
                        slot->TransferBytes   = xferBytes;
                        slot->DirectWritePrp1 = 0ULL;
                        slot->DirectWritePrp2 = 0ULL;
                        if (isWrite) {
                            if (devExt->CachedBounceEnabled) {
                                if (!BrcmNvmeTryBuildDirectWritePrp(
                                        devExt, srb, dataBuf, xferBytes,
                                        &slot->DirectWritePrp1, &slot->DirectWritePrp2)) {
                                    RtlCopyMemory((PVOID)slot->DataVa, dataBuf, xferBytes);
                                    BrcmNvmeCleanCacheLines((const VOID *)slot->DataVa, xferBytes, dline);
                                }
                            } else {
                                BrcmNvmeCopyToUncached(slot->DataVa, dataBuf, xferBytes);
                            }
                        } else if (devExt->CachedBounceEnabled) {
                            // Pre-DMA cache invalidate off the StartIoLock/CompletionDpc critical path
                            BrcmNvmeInvalidateCacheLines((const VOID *)slot->DataVa, xferBytes, dline);
                        }

                        if ((ULONG)InterlockedCompareExchange(&devExt->ResetEpoch, 0, 0) == epoch &&
                            InterlockedCompareExchange(&slot->State, BrcmSlotStaged, BrcmSlotBuilding) == BrcmSlotBuilding) {
                            srbExt->PreallocatedSlot  = slotIdx;
                            srbExt->PreallocatedCid   = cid;
                            srbExt->PreallocatedQueue = qIdx;
                            srbExt->PreallocatedEpoch = epoch;
                        } else {
                            // Reset fired while copying (State transitioned 1 -> 2 or epoch advanced)
                            slot->Direction       = BrcmNvmeDirNone;
                            slot->TransferBytes   = 0;
                            slot->DirectWritePrp1 = 0ULL;
                            slot->DirectWritePrp2 = 0ULL;
                            BrcmNvmeFreeSlot(devExt, (USHORT)slotIdx);
                            InterlockedIncrement(&devExt->StalePreallocDropped);
                        }
                    }
                }
            }
        }
    }

    return TRUE;
}

static VOID
BrcmNvmeHandlePowerUp(
    _Inout_ PBRCMNVME_EXT DevExt
    )
{
    if (DevExt == NULL || DevExt->Bar0 == NULL) {
        return;
    }

    if (DevExt->Initialized &&
        InterlockedCompareExchange(&DevExt->ControllerShutdownComplete, 0, 0) == 0) {
        return;
    }

    if (InterlockedCompareExchange(&DevExt->ResetState, 0, 0) != (LONG)BrcmResetIdle) {
        return;
    }

    DevExt->ShuttingDown = FALSE;
    InterlockedExchange(&DevExt->ControllerShutdownComplete, 0);

    if (!DevExt->DumpMode && DevExt->ResetTimerHandle != NULL && DevExt->IdentifyValid) {
        if (!DevExt->AdapterPaused) {
            if (StorPortPause(DevExt, 10)) {
                DevExt->AdapterPaused = TRUE;
            }
        }

        STOR_LOCK_HANDLE lockHandle = { 0 };
        StorPortAcquireSpinLock(DevExt, InterruptLock, NULL, &lockHandle);

        BrcmNvmeWriteReg32Posted(DevExt, NVME_REG_INTMS, 0xFFFFFFFFU);
        InterlockedExchange(&DevExt->DpcPending, 0);
        (VOID)InterlockedIncrement(&DevExt->ResetEpoch);

        ULONG ccDisable = NVME_CC_IOCQES_16B | NVME_CC_IOSQES_64B |
                          NVME_CC_AMS_RR | NVME_CC_MPS_4K | NVME_CC_CSS_NVM;
        BrcmNvmeWriteReg32Posted(DevExt, NVME_REG_CC, ccDisable);

        DevExt->ResetStartTicks       = BrcmNvmeReadCntpct();
        DevExt->ResetAdminStep        = 0;
        DevExt->ResetAdminCmdPending  = FALSE;
        DevExt->ResetAdminExpectedCid = 0;
        InterlockedExchange(&DevExt->ResetState, (LONG)BrcmResetWaitDisable);
        DevExt->Initialized = FALSE;

        StorPortReleaseSpinLock(DevExt, &lockHandle);

        if (InterlockedCompareExchange(&DevExt->ResetDpcQueued, 1, 0) == 0) {
            StorPortIssueDpc(DevExt, &DevExt->ResetDpc, NULL, NULL);
        }
    } else {
        (VOID)BrcmNvmeInitControllerHardware(DevExt);
    }
}

static __declspec(noinline) BOOLEAN
BrcmNvmeHandleScsiNonReadWrite(
    _Inout_ PBRCMNVME_EXT DevExt,
    _Inout_ PVOID Srb,
    _In_ const UCHAR *Cdb
    )
{
    UCHAR op = Cdb[0];
    (VOID)BrcmNvmeClaimOrReleaseStagedSlot(DevExt, Srb, FALSE, NULL);

    switch (op) {
    case SCSIOP_TEST_UNIT_READY:
    case SCSIOP_MODE_SELECT:
    case SCSIOP_MODE_SELECT10:
    case SCSIOP_MEDIUM_REMOVAL:
        SrbSetScsiStatus(Srb, SCSISTAT_GOOD);
        SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;

    case SCSIOP_VERIFY6:
    case SCSIOP_VERIFY:
    case SCSIOP_VERIFY16:
    {
        ULONG64 vLba = 0ULL;
        ULONG   vBlocks = 0U;
        if (op == SCSIOP_VERIFY6) {
            vLba = (ULONG64)(((ULONG)(Cdb[1] & 0x1FU) << 16) | ((ULONG)Cdb[2] << 8) | (ULONG)Cdb[3]);
            vBlocks = (Cdb[4] == 0) ? 256U : (ULONG)Cdb[4];
        } else if (op == SCSIOP_VERIFY) {
            vLba = (ULONG64)BrcmBe32ToCpu(&Cdb[2]);
            vBlocks = (ULONG)BrcmBe16ToCpu(&Cdb[7]);
        } else {
            vLba = BrcmBe64ToCpu(&Cdb[2]);
            vBlocks = BrcmBe32ToCpu(&Cdb[10]);
        }
        if ((vBlocks > 0U && (vLba >= DevExt->TotalBlocks || (ULONG64)vBlocks > (DevExt->TotalBlocks - vLba))) ||
            (vBlocks == 0U && vLba >= DevExt->TotalBlocks)) {
            InterlockedIncrement64(&DevExt->InvalidSrbRejected);
            BrcmNvmeSetSense(Srb, SCSI_SENSE_ILLEGAL_REQUEST, SCSI_ADSENSE_ILLEGAL_BLOCK, 0);
        } else {
            SrbSetScsiStatus(Srb, SCSISTAT_GOOD);
            SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
        }
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    case SCSIOP_START_STOP_UNIT:
        if ((Cdb[4] & 0x01U) == 0) {
            return BrcmNvmeSubmitFlushAsync(DevExt, Srb);
        }
        SrbSetScsiStatus(Srb, SCSISTAT_GOOD);
        SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;

    case SCSIOP_REQUEST_SENSE:
    {
        if ((Cdb[1] & 0x01U) != 0U) {
            InterlockedIncrement64(&DevExt->InvalidSrbRejected);
            BrcmNvmeSetSense(Srb, SCSI_SENSE_ILLEGAL_REQUEST, SCSI_ADSENSE_INVALID_CDB, 0);
            StorPortNotification(RequestComplete, DevExt, Srb);
            return TRUE;
        }
        PUCHAR outBuf = (PUCHAR)SrbGetDataBuffer(Srb);
        ULONG outLen = SrbGetDataTransferLength(Srb);
        ULONG allocLen = (ULONG)Cdb[4];
        if (allocLen < outLen) {
            outLen = allocLen;
        }
        if (outBuf != NULL && outLen > 0) {
            UCHAR sd[18];
            RtlZeroMemory(sd, sizeof(sd));
            sd[0] = 0x70U;
            sd[7] = 10U;
            ULONG copyLen = (outLen < sizeof(sd)) ? outLen : (ULONG)sizeof(sd);
            RtlCopyMemory(outBuf, sd, copyLen);
            BrcmNvmeCleanCacheLines(outBuf, copyLen, DevExt->DcacheLineBytes);
            SrbSetDataTransferLength(Srb, copyLen);
        } else {
            SrbSetDataTransferLength(Srb, 0);
        }
        SrbSetScsiStatus(Srb, SCSISTAT_GOOD);
        SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    case SCSIOP_REPORT_LUNS:
    {
        if (Cdb[2] > 0x02U) {
            InterlockedIncrement64(&DevExt->InvalidSrbRejected);
            BrcmNvmeSetSense(Srb, SCSI_SENSE_ILLEGAL_REQUEST, SCSI_ADSENSE_INVALID_CDB, 0);
            StorPortNotification(RequestComplete, DevExt, Srb);
            return TRUE;
        }
        PUCHAR outBuf = (PUCHAR)SrbGetDataBuffer(Srb);
        ULONG outLen = SrbGetDataTransferLength(Srb);
        ULONG allocLen = BrcmBe32ToCpu(&Cdb[6]);
        if (allocLen < outLen) {
            outLen = allocLen;
        }
        UCHAR rl[16];
        RtlZeroMemory(rl, sizeof(rl));
        BrcmCpuToBe32(&rl[0], 8U); // 1 LUN (LUN 0 = 8 zero bytes)
        if (outBuf != NULL && outLen > 0) {
            ULONG copyLen = (outLen < sizeof(rl)) ? outLen : (ULONG)sizeof(rl);
            RtlCopyMemory(outBuf, rl, copyLen);
            BrcmNvmeCleanCacheLines(outBuf, copyLen, DevExt->DcacheLineBytes);
            SrbSetDataTransferLength(Srb, copyLen);
        } else {
            SrbSetDataTransferLength(Srb, 0);
        }
        SrbSetScsiStatus(Srb, SCSISTAT_GOOD);
        SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    case SCSIOP_INQUIRY:
        BrcmNvmeHandleInquiry(DevExt, Srb, Cdb);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;

    case SCSIOP_MODE_SENSE:
        BrcmNvmeHandleModeSense(DevExt, Srb, Cdb, FALSE);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;

    case SCSIOP_MODE_SENSE10:
        BrcmNvmeHandleModeSense(DevExt, Srb, Cdb, TRUE);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;

    case SCSIOP_LOG_SENSE:
        BrcmNvmeHandleLogSense(DevExt, Srb, Cdb);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;

    case SCSIOP_READ_CAPACITY:
    {
        PUCHAR outBuf = (PUCHAR)SrbGetDataBuffer(Srb);
        ULONG outLen = SrbGetDataTransferLength(Srb);
        if (outBuf == NULL || outLen < 8U || ((Cdb[8] & 0x01U) == 0U && BrcmBe32ToCpu(&Cdb[2]) != 0U)) {
            InterlockedIncrement64(&DevExt->InvalidSrbRejected);
            BrcmNvmeSetSense(Srb, SCSI_SENSE_ILLEGAL_REQUEST, SCSI_ADSENSE_INVALID_CDB, 0);
        } else {
            ULONG64 lastLba = DevExt->TotalBlocks - 1ULL;
            ULONG lastLba32 = (lastLba > 0xFFFFFFFFULL) ? 0xFFFFFFFFU : (ULONG)lastLba;
            BrcmCpuToBe32(&outBuf[0], lastLba32);
            BrcmCpuToBe32(&outBuf[4], DevExt->SectorSize);
            BrcmNvmeCleanCacheLines(outBuf, 8U, DevExt->DcacheLineBytes);
            SrbSetDataTransferLength(Srb, 8U);
            SrbSetScsiStatus(Srb, SCSISTAT_GOOD);
            SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
        }
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    case SCSIOP_SERVICE_ACTION_IN16:
    {
        UCHAR sa = (UCHAR)(Cdb[1] & 0x1FU);
        if (sa == SERVICE_ACTION_GET_LBA_STATUS) {
            ULONG64 startLba = BrcmBe64ToCpu(&Cdb[2]);
            ULONG allocLen = BrcmBe32ToCpu(&Cdb[10]);
            PUCHAR outBuf = (PUCHAR)SrbGetDataBuffer(Srb);
            ULONG outLen = SrbGetDataTransferLength(Srb);
            if (allocLen < outLen) {
                outLen = allocLen;
            }
            if (startLba >= DevExt->TotalBlocks) {
                InterlockedIncrement64(&DevExt->InvalidSrbRejected);
                BrcmNvmeSetSense(Srb, SCSI_SENSE_ILLEGAL_REQUEST, SCSI_ADSENSE_ILLEGAL_BLOCK, 0);
                StorPortNotification(RequestComplete, DevExt, Srb);
                return TRUE;
            }
            ULONG64 remBlocks = DevExt->TotalBlocks - startLba;
            ULONG descBlocks = (remBlocks > 0xFFFFFFFFULL) ? 0xFFFFFFFFU : (ULONG)remBlocks;
            UCHAR lbaStat[24];
            RtlZeroMemory(lbaStat, sizeof(lbaStat));
            BrcmCpuToBe32(&lbaStat[0], 20U);          // Parameter Data Length (sizeof - 4)
            BrcmCpuToBe64(&lbaStat[8], startLba);     // Starting LBA
            BrcmCpuToBe32(&lbaStat[16], descBlocks);  // Logical Block Count
            lbaStat[20] = 0x00U;                      // ProvisioningStatus = 0 (Mapped)

            if (outBuf != NULL && outLen > 0) {
                ULONG copyLen = (outLen < sizeof(lbaStat)) ? outLen : (ULONG)sizeof(lbaStat);
                RtlCopyMemory(outBuf, lbaStat, copyLen);
                BrcmNvmeCleanCacheLines(outBuf, copyLen, DevExt->DcacheLineBytes);
                SrbSetDataTransferLength(Srb, copyLen);
            } else {
                SrbSetDataTransferLength(Srb, 0);
            }
            SrbSetScsiStatus(Srb, SCSISTAT_GOOD);
            SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
            StorPortNotification(RequestComplete, DevExt, Srb);
            return TRUE;
        }
        if (sa != SERVICE_ACTION_READ_CAPACITY16) {
            InterlockedIncrement64(&DevExt->InvalidSrbRejected);
            BrcmNvmeSetSense(Srb, SCSI_SENSE_ILLEGAL_REQUEST, SCSI_ADSENSE_INVALID_CDB, 0);
            StorPortNotification(RequestComplete, DevExt, Srb);
            return TRUE;
        }
        PUCHAR outBuf = (PUCHAR)SrbGetDataBuffer(Srb);
        ULONG outLen = SrbGetDataTransferLength(Srb);
        ULONG allocLen = BrcmBe32ToCpu(&Cdb[10]);
        if (allocLen < outLen) {
            outLen = allocLen;
        }
        UCHAR rc16[32];
        RtlZeroMemory(rc16, sizeof(rc16));
        BrcmCpuToBe64(&rc16[0], DevExt->TotalBlocks - 1ULL);
        BrcmCpuToBe32(&rc16[8], DevExt->SectorSize);
        rc16[13] = (DevExt->SectorSize == 512U) ? 3U : 0U; // 4K physical / 512e logical
        rc16[14] = DevExt->SupportsDsm ? 0x80U : 0x00U;    // LBPME (TRIM supported)

        if (outBuf != NULL && outLen > 0) {
            ULONG copyLen = (outLen < sizeof(rc16)) ? outLen : (ULONG)sizeof(rc16);
            RtlCopyMemory(outBuf, rc16, copyLen);
            BrcmNvmeCleanCacheLines(outBuf, copyLen, DevExt->DcacheLineBytes);
            SrbSetDataTransferLength(Srb, copyLen);
        } else {
            SrbSetDataTransferLength(Srb, 0);
        }
        SrbSetScsiStatus(Srb, SCSISTAT_GOOD);
        SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }

    case SCSIOP_SYNCHRONIZE_CACHE:
    case SCSIOP_SYNCHRONIZE_CACHE16:
    {
        ULONG64 syncLba = (op == SCSIOP_SYNCHRONIZE_CACHE16)
            ? BrcmBe64ToCpu(&Cdb[2])
            : (ULONG64)BrcmBe32ToCpu(&Cdb[2]);
        ULONG syncBlocks = (op == SCSIOP_SYNCHRONIZE_CACHE16)
            ? BrcmBe32ToCpu(&Cdb[10])
            : (ULONG)BrcmBe16ToCpu(&Cdb[7]);
        if ((syncLba != 0ULL || syncBlocks != 0U) &&
            (syncLba >= DevExt->TotalBlocks || (ULONG64)syncBlocks > (DevExt->TotalBlocks - syncLba))) {
            InterlockedIncrement64(&DevExt->InvalidSrbRejected);
            BrcmNvmeSetSense(Srb, SCSI_SENSE_ILLEGAL_REQUEST, SCSI_ADSENSE_ILLEGAL_BLOCK, 0);
            StorPortNotification(RequestComplete, DevExt, Srb);
            return TRUE;
        }
        return BrcmNvmeSubmitFlushAsync(DevExt, Srb);
    }

    case SCSIOP_UNMAP:
        return BrcmNvmeSubmitUnmapAsync(DevExt, Srb, Cdb);

    default:
        InterlockedIncrement64(&DevExt->InvalidSrbRejected);
        BrcmNvmeSetSense(Srb, SCSI_SENSE_ILLEGAL_REQUEST, SCSI_ADSENSE_INVALID_CDB, 0);
        StorPortNotification(RequestComplete, DevExt, Srb);
        return TRUE;
    }
}

BOOLEAN
BrcmNvmeHwStartIo(
    _In_ PVOID HwDeviceExtension,
    _In_ PSCSI_REQUEST_BLOCK SrbIn
    )
{
    PBRCMNVME_EXT devExt = (PBRCMNVME_EXT)HwDeviceExtension;
    PVOID srb = (PVOID)SrbIn;
    ULONG func = SrbGetSrbFunction(srb);

    if (func == SRB_FUNCTION_PNP) {
        (VOID)BrcmNvmeClaimOrReleaseStagedSlot(devExt, srb, FALSE, NULL);
        STOR_PNP_ACTION action = StorStartDevice;
        ULONG pnpFlags = 0;
        if (SrbIn->Function == SRB_FUNCTION_STORAGE_REQUEST_BLOCK) {
            PSRBEX_DATA_PNP pnpEx = (PSRBEX_DATA_PNP)SrbGetSrbExDataByType(
                (PSTORAGE_REQUEST_BLOCK)srb,
                SrbExDataTypePnP);
            if (pnpEx != NULL) {
                action   = pnpEx->PnPAction;
                pnpFlags = pnpEx->SrbPnPFlags;
            }
        } else {
            PSCSI_PNP_REQUEST_BLOCK pnpSrb = (PSCSI_PNP_REQUEST_BLOCK)srb;
            action   = pnpSrb->PnPAction;
            pnpFlags = pnpSrb->SrbPnPFlags;
        }

        if (action == StorQueryCapabilities && (pnpFlags & SRB_PNP_FLAGS_ADAPTER_REQUEST) == 0) {
            PVOID capBuf = SrbGetDataBuffer(srb);
            ULONG capLen = SrbGetDataTransferLength(srb);
            if (capBuf != NULL && capLen >= sizeof(STOR_DEVICE_CAPABILITIES_EX)) {
                PSTOR_DEVICE_CAPABILITIES_EX caps = (PSTOR_DEVICE_CAPABILITIES_EX)capBuf;
                RtlZeroMemory(caps, sizeof(*caps));
                caps->Version           = STOR_DEVICE_CAPABILITIES_EX_VERSION_1;
                caps->Size              = sizeof(STOR_DEVICE_CAPABILITIES_EX);
                caps->Removable         = FALSE;
                caps->SilentInstall     = TRUE;
                caps->SurpriseRemovalOK = FALSE;
                BrcmNvmeCleanCacheLines(caps, sizeof(*caps), devExt->DcacheLineBytes);
            }
        } else if (action == StorRemoveDevice || action == StorSurpriseRemoval) {
            if ((pnpFlags & SRB_PNP_FLAGS_ADAPTER_REQUEST) != 0) {
                BrcmNvmeGracefulShutdown(devExt);
                if (devExt->ResetTimerHandle != NULL) {
                    (VOID)StorPortFreeTimer(devExt, devExt->ResetTimerHandle);
                    devExt->ResetTimerHandle = NULL;
                }
                if (devExt->PassiveDrainWorker != NULL) {
                    (VOID)StorPortFreeWorker(devExt, devExt->PassiveDrainWorker);
                    devExt->PassiveDrainWorker = NULL;
                }
                BrcmNvmeFreeHmbResources(devExt);
            }
        }

        SrbSetSrbStatus(srb, SRB_STATUS_SUCCESS);
        StorPortNotification(RequestComplete, devExt, srb);
        return TRUE;
    }

    if (func == SRB_FUNCTION_POWER) {
        (VOID)BrcmNvmeClaimOrReleaseStagedSlot(devExt, srb, FALSE, NULL);
        STOR_DEVICE_POWER_STATE powerState  = StorPowerDeviceD0;
        STOR_POWER_ACTION       powerAction = StorPowerActionNone;
        ULONG                   powerFlags  = 0;

        if (SrbIn->Function == SRB_FUNCTION_STORAGE_REQUEST_BLOCK) {
            PSRBEX_DATA_POWER pwrEx = (PSRBEX_DATA_POWER)SrbGetSrbExDataByType(
                (PSTORAGE_REQUEST_BLOCK)srb,
                SrbExDataTypePower);
            if (pwrEx != NULL) {
                powerState  = pwrEx->DevicePowerState;
                powerAction = pwrEx->PowerAction;
                powerFlags  = pwrEx->SrbPowerFlags;
            }
        } else {
            PSCSI_POWER_REQUEST_BLOCK pwrSrb = (PSCSI_POWER_REQUEST_BLOCK)srb;
            powerState  = pwrSrb->DevicePowerState;
            powerAction = pwrSrb->PowerAction;
            powerFlags  = pwrSrb->SrbPowerFlags;
        }

        if (powerState == StorPowerDeviceD0) {
            BrcmNvmeHandlePowerUp(devExt);
        } else if (powerState == StorPowerDeviceD1 ||
                   powerState == StorPowerDeviceD2 ||
                   powerState == StorPowerDeviceD3) {
            if ((powerFlags & SRB_POWER_FLAGS_ADAPTER_REQUEST) != 0 ||
                powerAction == StorPowerActionShutdown ||
                powerAction == StorPowerActionShutdownReset ||
                powerAction == StorPowerActionShutdownOff ||
                powerAction == StorPowerActionHibernate ||
                powerAction == StorPowerActionSleep) {
                BrcmNvmeGracefulShutdown(devExt);
            }
        }

        SrbSetSrbStatus(srb, SRB_STATUS_SUCCESS);
        StorPortNotification(RequestComplete, devExt, srb);
        return TRUE;
    }

    if (func == SRB_FUNCTION_RESET_BUS ||
        func == SRB_FUNCTION_RESET_DEVICE ||
        func == SRB_FUNCTION_RESET_LOGICAL_UNIT) {
        (VOID)BrcmNvmeClaimOrReleaseStagedSlot(devExt, srb, FALSE, NULL);
        if (!devExt->DumpMode && !devExt->AdapterPaused &&
            devExt->ResetTimerHandle != NULL && devExt->IdentifyValid) {
            if (StorPortPause(devExt, 10)) {
                devExt->AdapterPaused = TRUE;
            }
        }
        STOR_LOCK_HANDLE lockHandle = { 0 };
        StorPortAcquireSpinLock(devExt, InterruptLock, NULL, &lockHandle);
        (VOID)BrcmNvmeResetLocked(devExt, FALSE, TRUE);
        StorPortReleaseSpinLock(devExt, &lockHandle);
        if (!devExt->DumpMode &&
            InterlockedCompareExchange(&devExt->ResetState, 0, 0) != (LONG)BrcmResetIdle &&
            InterlockedCompareExchange(&devExt->ResetDpcQueued, 1, 0) == 0) {
            StorPortIssueDpc(devExt, &devExt->ResetDpc, NULL, NULL);
        }
        SrbSetSrbStatus(srb, SRB_STATUS_SUCCESS);
        StorPortNotification(RequestComplete, devExt, srb);
        return TRUE;
    }

    if (func == SRB_FUNCTION_IO_CONTROL) {
        (VOID)BrcmNvmeClaimOrReleaseStagedSlot(devExt, srb, FALSE, NULL);
        return BrcmNvmeHandleIoControl(devExt, srb);
    }

    //
    // Target / LUN check: single active NVMe namespace exposed at (0, 0, 0)
    //
    if (SrbGetPathId(srb) != 0 || SrbGetTargetId(srb) != 0 || SrbGetLun(srb) != 0) {
        (VOID)BrcmNvmeClaimOrReleaseStagedSlot(devExt, srb, FALSE, NULL);
        SrbSetSrbStatus(srb, SRB_STATUS_NO_DEVICE);
        StorPortNotification(RequestComplete, devExt, srb);
        return TRUE;
    }

    if (!devExt->Initialized ||
        devExt->ShuttingDown ||
        InterlockedCompareExchange(&devExt->ResetState, 0, 0) != (LONG)BrcmResetIdle) {
        (VOID)BrcmNvmeClaimOrReleaseStagedSlot(devExt, srb, FALSE, NULL);
        if (!devExt->ShuttingDown &&
            InterlockedCompareExchange(&devExt->ResetState, 0, 0) != (LONG)BrcmResetIdle) {
            //
            // Non-blocking async reset is actively bringing the controller back online:
            // return SRB_STATUS_BUSY (never SRB_STATUS_NO_DEVICE!) so any SRB dispatched
            // across STOR_PERF_CONCURRENT_CHANNELS before StorPortPause freezes the queue
            // is transparently re-queued until StorPortResume.
            //
            InterlockedIncrement(&devExt->BusyCount);
            if (!devExt->AdapterPaused) {
                StorPortBusy(devExt, 2);
            }
            SrbSetSrbStatus(srb, SRB_STATUS_BUSY);
        } else {
            SrbSetSrbStatus(srb, SRB_STATUS_NO_DEVICE);
        }
        StorPortNotification(RequestComplete, devExt, srb);
        return TRUE;
    }

    if (func == SRB_FUNCTION_FLUSH || func == SRB_FUNCTION_SHUTDOWN) {
        return BrcmNvmeSubmitFlushAsync(devExt, srb);
    }

    if (func != SRB_FUNCTION_EXECUTE_SCSI) {
        (VOID)BrcmNvmeClaimOrReleaseStagedSlot(devExt, srb, FALSE, NULL);
        InterlockedIncrement64(&devExt->InvalidSrbRejected);
        SrbSetSrbStatus(srb, SRB_STATUS_INVALID_REQUEST);
        StorPortNotification(RequestComplete, devExt, srb);
        return TRUE;
    }

    PCDB cdbObj = SrbGetCdb(srb);
    UCHAR cdbLen = SrbGetCdbLength(srb);
    if (cdbObj == NULL || cdbLen == 0U) {
        (VOID)BrcmNvmeClaimOrReleaseStagedSlot(devExt, srb, FALSE, NULL);
        InterlockedIncrement64(&devExt->InvalidSrbRejected);
        SrbSetSrbStatus(srb, SRB_STATUS_INVALID_REQUEST);
        StorPortNotification(RequestComplete, devExt, srb);
        return TRUE;
    }

    const UCHAR *cdb = (const UCHAR *)cdbObj;
    UCHAR op = cdb[0];
    if (cdbLen < BrcmNvmeMinCdbLength(op)) {
        (VOID)BrcmNvmeClaimOrReleaseStagedSlot(devExt, srb, FALSE, NULL);
        InterlockedIncrement64(&devExt->InvalidSrbRejected);
        BrcmNvmeSetSense(srb, SCSI_SENSE_ILLEGAL_REQUEST, SCSI_ADSENSE_INVALID_CDB, 0);
        StorPortNotification(RequestComplete, devExt, srb);
        return TRUE;
    }

    switch (op) {
    case SCSIOP_READ6:
    case SCSIOP_WRITE6:
    {
        ULONG64 lba = (ULONG64)(((ULONG)(cdb[1] & 0x1FU) << 16) | ((ULONG)cdb[2] << 8) | (ULONG)cdb[3]);
        ULONG blocks = (cdb[4] == 0) ? 256U : (ULONG)cdb[4];
        return BrcmNvmeSubmitReadWriteAsync(devExt, srb, (op == SCSIOP_WRITE6), FALSE, lba, blocks);
    }

    case SCSIOP_READ:
    case SCSIOP_WRITE:
    {
        ULONG64 lba = (ULONG64)BrcmBe32ToCpu(&cdb[2]);
        ULONG blocks = (ULONG)BrcmBe16ToCpu(&cdb[7]);
        BOOLEAN fua = ((cdb[1] & 0x08U) != 0);
        return BrcmNvmeSubmitReadWriteAsync(devExt, srb, (op == SCSIOP_WRITE), fua, lba, blocks);
    }

    case SCSIOP_READ12:
    case SCSIOP_WRITE12:
    {
        ULONG64 lba = (ULONG64)BrcmBe32ToCpu(&cdb[2]);
        ULONG blocks = BrcmBe32ToCpu(&cdb[6]);
        BOOLEAN fua = ((cdb[1] & 0x08U) != 0);
        return BrcmNvmeSubmitReadWriteAsync(devExt, srb, (op == SCSIOP_WRITE12), fua, lba, blocks);
    }

    case SCSIOP_READ16:
    case SCSIOP_WRITE16:
    {
        ULONG64 lba = BrcmBe64ToCpu(&cdb[2]);
        ULONG blocks = BrcmBe32ToCpu(&cdb[10]);
        BOOLEAN fua = ((cdb[1] & 0x08U) != 0);
        return BrcmNvmeSubmitReadWriteAsync(devExt, srb, (op == SCSIOP_WRITE16), fua, lba, blocks);
    }

    default:
        return BrcmNvmeHandleScsiNonReadWrite(devExt, srb, cdb);
    }
}

_Use_decl_annotations_
ULONG
BrcmNvmeHwFindAdapter(
    PVOID HwDeviceExtension,
    PVOID HwContext,
    PVOID BusInformation,
    PCHAR ArgumentString,
    PPORT_CONFIGURATION_INFORMATION ConfigInfo,
    PBOOLEAN Again
    )
{
    PBRCMNVME_EXT devExt = (PBRCMNVME_EXT)HwDeviceExtension;
    UNREFERENCED_PARAMETER(HwContext);
    UNREFERENCED_PARAMETER(BusInformation);
    UNREFERENCED_PARAMETER(ArgumentString);

    *Again = FALSE;

    if (ConfigInfo->Length < sizeof(PORT_CONFIGURATION_INFORMATION)) {
        return SP_RETURN_BAD_CONFIG;
    }

    RtlZeroMemory(devExt, sizeof(*devExt));
    devExt->DumpMode        = (ConfigInfo->DumpMode != 0);
    devExt->DcacheLineBytes = BrcmNvmeQueryDcacheLineBytes();
    {
        ULONG64 frq = BrcmNvmeReadCntfrq();
        devExt->QpcFreqHz = (frq > 0ULL) ? frq : 54000000ULL;
    }

    //
    // Enable PCI Bus Master, Memory Space, and legacy INTx in PCI Config Space
    //
    BrcmNvmeEnablePciConfig(devExt, ConfigInfo);

    //
    // Locate MMIO BAR0 (MLBAR/MUBAR)
    //
    PACCESS_RANGE ranges = *ConfigInfo->AccessRanges;
    STOR_PHYSICAL_ADDRESS bar0Phys = { 0 };
    ULONG bar0Len = 0;

    if (ranges != NULL) {
        for (ULONG i = 0; i < ConfigInfo->NumberOfAccessRanges; i++) {
            if (ranges[i].RangeInMemory && ranges[i].RangeLength >= 0x1010U) {
                bar0Phys = ranges[i].RangeStart;
                bar0Len  = ranges[i].RangeLength;
                break;
            }
        }
    }

    if (bar0Len == 0) {
        return SP_RETURN_NOT_FOUND;
    }

    ULONG mapLen = (bar0Len > 0x4000U) ? 0x4000U : bar0Len;
    devExt->Bar0 = (PUCHAR)StorPortGetDeviceBase(
        devExt,
        ConfigInfo->AdapterInterfaceType,
        ConfigInfo->SystemIoBusNumber,
        bar0Phys,
        mapLen,
        FALSE);
    if (devExt->Bar0 == NULL) {
        return SP_RETURN_ERROR;
    }
    devExt->Bar0Length = mapLen;

    //
    // Allocate 4 KB-aligned MmNonCached queues, PRP lists, and DMA data slots
    //
    if (!BrcmNvmeAllocateDmaResources(devExt, ConfigInfo)) {
        StorPortFreeDeviceBase(devExt, devExt->Bar0);
        devExt->Bar0       = NULL;
        devExt->Bar0Length = 0;
        return SP_RETURN_ERROR;
    }

    //
    // Configure StorPort adapter parameters
    //
    ConfigInfo->MaximumTransferLength       = devExt->MaxXferBytes;
    ConfigInfo->NumberOfPhysicalBreaks      = (devExt->MaxXferBytes / BRCMNVME_PAGE_SIZE) + 1U;
    ConfigInfo->AlignmentMask               = FILE_LONG_ALIGNMENT;
    ConfigInfo->NumberOfBuses               = 1;
    ConfigInfo->MaximumNumberOfTargets      = 1;
    ConfigInfo->MaximumNumberOfLogicalUnits = 1;
    ConfigInfo->InitiatorBusId[0]           = 7;
    ConfigInfo->CachesData                  = TRUE;
    ConfigInfo->ScatterGather               = TRUE;
    ConfigInfo->Master                      = TRUE;
    ConfigInfo->ResetTargetSupported        = TRUE;
    ConfigInfo->MapBuffers                  = STOR_MAP_ALL_BUFFERS_INCLUDING_READ_WRITE;
    ConfigInfo->SynchronizationModel        = StorSynchronizeFullDuplex;
    ConfigInfo->InterruptSynchronizationMode = InterruptSynchronizeAll;

    if ((ConfigInfo->Dma64BitAddresses & SCSI_DMA64_SYSTEM_SUPPORTED) != 0) {
        ConfigInfo->Dma64BitAddresses = SCSI_DMA64_MINIPORT_FULL64BIT_SUPPORTED;
    }

    {
        ULONG lunQd = (!devExt->DumpMode && devExt->MaxSlots > 16U)
            ? (ULONG)(devExt->MaxSlots - 16U)
            : (ULONG)devExt->MaxSlots;
        ConfigInfo->MaxNumberOfIO        = lunQd;
        ConfigInfo->MaxIOsPerLun         = lunQd;
        ConfigInfo->InitialLunQueueDepth = lunQd;
    }

    if (!devExt->DumpMode) {
        StorPortInitializeDpc(devExt, &devExt->CompletionDpc, BrcmNvmeCompletionDpc);
        StorPortInitializeDpc(devExt, &devExt->ResetDpc, BrcmNvmeResetDpc);
        (VOID)StorPortInitializeTimer(devExt, &devExt->ResetTimerHandle);
        (VOID)StorPortInitializeWorker(devExt, &devExt->PassiveDrainWorker);
    }

    (VOID)StorPortSetAdapterBusType(devExt, BusTypeNvme);

    return SP_RETURN_FOUND;
}

static VOID
BrcmNvmeConfigurePerfOpts(
    _Inout_ PBRCMNVME_EXT DevExt
    )
{
    if (DevExt == NULL || DevExt->DumpMode || DevExt->PerfOptsEnabled) {
        return;
    }

    PERF_CONFIGURATION_DATA perfData;
    RtlZeroMemory(&perfData, sizeof(perfData));
    perfData.Version = STOR_PERF_VERSION;
    perfData.Size    = sizeof(PERF_CONFIGURATION_DATA);

    if (StorPortInitializePerfOpts(DevExt, TRUE, &perfData) != STOR_STATUS_SUCCESS) {
        return;
    }

    ULONG supported = perfData.Flags;
    ULONG desired = STOR_PERF_DPC_REDIRECTION |
                    STOR_PERF_OPTIMIZE_FOR_COMPLETION_DURING_STARTIO |
                    STOR_PERF_NO_SGL;
#ifdef STOR_PERF_DPC_REDIRECTION_CURRENT_CPU
    desired |= STOR_PERF_DPC_REDIRECTION_CURRENT_CPU;
#endif
    if (DevExt->ActiveIoQueues > 1U) {
        desired |= STOR_PERF_CONCURRENT_CHANNELS;
    }

    ULONG chosen = supported & desired;
    if (chosen == 0U) {
        return;
    }

    RtlZeroMemory(&perfData, sizeof(perfData));
    perfData.Version = STOR_PERF_VERSION;
    perfData.Size    = sizeof(PERF_CONFIGURATION_DATA);
    perfData.Flags   = chosen;
    if ((chosen & STOR_PERF_CONCURRENT_CHANNELS) != 0U) {
        perfData.ConcurrentChannels = (ULONG)DevExt->ActiveIoQueues;
    }

    if (StorPortInitializePerfOpts(DevExt, FALSE, &perfData) == STOR_STATUS_SUCCESS) {
        DevExt->PerfOptsEnabled           = TRUE;
        DevExt->PerfFlagsActive           = chosen;
        DevExt->ConcurrentChannelsEnabled = ((chosen & STOR_PERF_CONCURRENT_CHANNELS) != 0U);
    }
}

BOOLEAN
BrcmNvmeHwPassiveInitialize(
    _In_ PVOID HwDeviceExtension
    )
{
    PBRCMNVME_EXT devExt = (PBRCMNVME_EXT)HwDeviceExtension;

    if (devExt != NULL && !devExt->DumpMode) {
        if (devExt->ResetTimerHandle == NULL) {
            (VOID)StorPortInitializeTimer(devExt, &devExt->ResetTimerHandle);
        }
        if (devExt->PassiveDrainWorker == NULL) {
            (VOID)StorPortInitializeWorker(devExt, &devExt->PassiveDrainWorker);
        }

        ULONG allowLen = sizeof(ULONG);
        PUCHAR regBuf = StorPortAllocateRegistryBuffer(devExt, &allowLen);
        if (regBuf != NULL) {
            // StorPortRegistryRead(..., Global=TRUE) reads Services\brcmnvme\Parameters\Device;
            // Global=FALSE reads Services\brcmnvme\Parameters\Device0.
            ULONG len = allowLen;
            if (StorPortRegistryRead(devExt, (PUCHAR)"AllowFaultInject", TRUE,
                                     MINIPORT_REG_DWORD, regBuf, &len) &&
                len >= sizeof(ULONG)) {
                devExt->AllowFaultInject = ((*(PULONG)regBuf) != 0);
            } else {
                len = allowLen;
                if (StorPortRegistryRead(devExt, (PUCHAR)"AllowFaultInject", FALSE,
                                         MINIPORT_REG_DWORD, regBuf, &len) &&
                    len >= sizeof(ULONG)) {
                    devExt->AllowFaultInject = ((*(PULONG)regBuf) != 0);
                }
            }
            StorPortFreeRegistryBuffer(devExt, regBuf);
        }
    }

    if (!BrcmNvmeInitControllerHardware(devExt)) {
        return FALSE;
    }

    BrcmNvmeConfigurePerfOpts(devExt);
    return TRUE;
}

BOOLEAN
BrcmNvmeHwInitialize(
    _In_ PVOID HwDeviceExtension
    )
{
    PBRCMNVME_EXT devExt = (PBRCMNVME_EXT)HwDeviceExtension;

    if (devExt == NULL || devExt->Bar0 == NULL) {
        return FALSE;
    }

    // Mask all interrupts at DIRQL, then defer polled controller init to PASSIVE_LEVEL
    BrcmNvmeWriteReg32(devExt, NVME_REG_INTMS, 0xFFFFFFFFU);

    if (!devExt->DumpMode) {
        if (StorPortEnablePassiveInitialization(devExt, BrcmNvmeHwPassiveInitialize)) {
            return TRUE;
        }
    }

    return BrcmNvmeInitControllerHardware(devExt);
}

static VOID
BrcmNvmeArmResetTimer(
    _Inout_ PBRCMNVME_EXT DevExt,
    _In_ ULONGLONG DelayUs
    )
{
    if (DevExt->ResetTimerHandle == NULL) {
        return;
    }

    if (InterlockedCompareExchange(&DevExt->ResetTimerArmed, 1, 0) != 0) {
        return;
    }

    ULONG st = StorPortRequestTimer(
        DevExt,
        DevExt->ResetTimerHandle,
        BrcmNvmeResetTimerCallback,
        NULL,
        DelayUs,
        0ULL);
    if (st != STOR_STATUS_SUCCESS) {
        InterlockedExchange(&DevExt->ResetTimerArmed, 0);
    }
}

static VOID
BrcmNvmeSubmitResetAdminStep(
    _Inout_ PBRCMNVME_EXT DevExt
    )
{
    USHORT numQ = (DevExt->ActiveIoQueues > 0U && DevExt->ActiveIoQueues <= BRCMNVME_MAX_IO_QUEUES)
        ? DevExt->ActiveIoQueues
        : 1U;

    if (DevExt->ResetAdminStep >= 3U) {
        return;
    }

    BRCMNVME_SQE sqe;
    USHORT tail = DevExt->AdminSqTail;
    USHORT submitted = 0U;

    if (DevExt->ResetAdminStep == 0U) {
        //
        // Batch 0: Pipeline all independent SET_FEATURES commands (PS0, APST,
        // NUM_QUEUES, VWC, and HMB) into a single Admin SQ doorbell ring!
        //
        // 0a. Power Management -> PS0
        RtlZeroMemory(&sqe, sizeof(sqe));
        USHORT cid = ++DevExt->AdminNextCid;
        if (cid == 0) { cid = ++DevExt->AdminNextCid; }
        sqe.CommandId = cid;
        sqe.Opcode    = NVME_ADMIN_SET_FEATURES;
        sqe.Cdw10     = NVME_FEAT_POWER_MGMT;
        sqe.Cdw11     = 0U;
        BrcmNvmeWriteSqeUncached(&DevExt->AdminSqVa[tail], &sqe);
        tail = (USHORT)((tail + 1U) % BRCMNVME_ADMIN_QUEUE_DEPTH);
        submitted++;

        // 0b. APST -> Off
        if (DevExt->ApstSupported) {
            RtlZeroMemory(&sqe, sizeof(sqe));
            cid = ++DevExt->AdminNextCid;
            if (cid == 0) { cid = ++DevExt->AdminNextCid; }
            sqe.CommandId = cid;
            sqe.Opcode    = NVME_ADMIN_SET_FEATURES;
            sqe.Cdw10     = NVME_FEAT_APST;
            sqe.Cdw11     = 0U;
            BrcmNvmeWriteSqeUncached(&DevExt->AdminSqVa[tail], &sqe);
            tail = (USHORT)((tail + 1U) % BRCMNVME_ADMIN_QUEUE_DEPTH);
            submitted++;
        }

        // 0c. Number of Queues
        {
            ULONG qZero = (ULONG)(numQ - 1U);
            RtlZeroMemory(&sqe, sizeof(sqe));
            cid = ++DevExt->AdminNextCid;
            if (cid == 0) { cid = ++DevExt->AdminNextCid; }
            sqe.CommandId = cid;
            sqe.Opcode    = NVME_ADMIN_SET_FEATURES;
            sqe.Cdw10     = NVME_FEAT_NUM_QUEUES;
            sqe.Cdw11     = (qZero << 16) | qZero;
            BrcmNvmeWriteSqeUncached(&DevExt->AdminSqVa[tail], &sqe);
            tail = (USHORT)((tail + 1U) % BRCMNVME_ADMIN_QUEUE_DEPTH);
            submitted++;
        }

        // 0d. Volatile Write Cache -> Enable
        if (DevExt->VwcPresent) {
            RtlZeroMemory(&sqe, sizeof(sqe));
            cid = ++DevExt->AdminNextCid;
            if (cid == 0) { cid = ++DevExt->AdminNextCid; }
            sqe.CommandId = cid;
            sqe.Opcode    = NVME_ADMIN_SET_FEATURES;
            sqe.Cdw10     = NVME_FEAT_VOLATILE_WRITE_CACHE;
            sqe.Cdw11     = 1U;
            BrcmNvmeWriteSqeUncached(&DevExt->AdminSqVa[tail], &sqe);
            tail = (USHORT)((tail + 1U) % BRCMNVME_ADMIN_QUEUE_DEPTH);
            submitted++;
        }

        // 0e. Host Memory Buffer -> Re-enable (MR=0) if allocated
        if (DevExt->HmbAllocated && DevExt->HmbDescPa != 0ULL && DevExt->HmbDescCount > 0U) {
            RtlZeroMemory(&sqe, sizeof(sqe));
            cid = ++DevExt->AdminNextCid;
            if (cid == 0) { cid = ++DevExt->AdminNextCid; }
            sqe.CommandId = cid;
            sqe.Opcode    = NVME_ADMIN_SET_FEATURES;
            sqe.Cdw10     = NVME_FEAT_HOST_MEM_BUF;
            sqe.Cdw11     = 0x00000001U;
            sqe.Cdw12     = DevExt->HmbTotalPages;
            sqe.Cdw13     = (ULONG)(DevExt->HmbDescPa & 0xFFFFFFFFULL);
            sqe.Cdw14     = (ULONG)(DevExt->HmbDescPa >> 32);
            sqe.Cdw15     = DevExt->HmbDescCount;
            BrcmNvmeWriteSqeUncached(&DevExt->AdminSqVa[tail], &sqe);
            tail = (USHORT)((tail + 1U) % BRCMNVME_ADMIN_QUEUE_DEPTH);
            submitted++;
        }
    } else if (DevExt->ResetAdminStep == 1U) {
        // Batch 1: Pipelined Create I/O CQ for QID = 1..numQ (IV=0, IEN=1, PC=1)
        for (USHORT idx = 0; idx < numQ; idx++) {
            USHORT qid = (USHORT)(idx + 1U);
            RtlZeroMemory(&sqe, sizeof(sqe));
            USHORT cid = ++DevExt->AdminNextCid;
            if (cid == 0) { cid = ++DevExt->AdminNextCid; }
            sqe.CommandId = cid;
            sqe.Opcode    = NVME_ADMIN_CREATE_CQ;
            sqe.Prp1      = DevExt->IoQueues[idx].CqPa;
            sqe.Cdw10     = ((ULONG)(DevExt->IoQueueDepth - 1U) << 16) | (ULONG)qid;
            sqe.Cdw11     = 0x00000003U;
            BrcmNvmeWriteSqeUncached(&DevExt->AdminSqVa[tail], &sqe);
            tail = (USHORT)((tail + 1U) % BRCMNVME_ADMIN_QUEUE_DEPTH);
            submitted++;
        }
    } else {
        // Batch 2: Pipelined Create I/O SQ for QID = 1..numQ (CQID=qid, PC=1)
        for (USHORT idx = 0; idx < numQ; idx++) {
            USHORT qid = (USHORT)(idx + 1U);
            RtlZeroMemory(&sqe, sizeof(sqe));
            USHORT cid = ++DevExt->AdminNextCid;
            if (cid == 0) { cid = ++DevExt->AdminNextCid; }
            sqe.CommandId = cid;
            sqe.Opcode    = NVME_ADMIN_CREATE_SQ;
            sqe.Prp1      = DevExt->IoQueues[idx].SqPa;
            sqe.Cdw10     = ((ULONG)(DevExt->IoQueueDepth - 1U) << 16) | (ULONG)qid;
            sqe.Cdw11     = ((ULONG)qid << 16) | 0x00000001U;
            BrcmNvmeWriteSqeUncached(&DevExt->AdminSqVa[tail], &sqe);
            tail = (USHORT)((tail + 1U) % BRCMNVME_ADMIN_QUEUE_DEPTH);
            submitted++;
        }
    }

    DevExt->AdminSqTail            = tail;
    DevExt->ResetAdminPendingCount = submitted;
    DevExt->ResetAdminCmdPending   = (submitted > 0U);
    if (submitted > 0U) {
        BrcmNvmeRingSqDoorbell(DevExt, 0, tail);
    }
}

VOID
BrcmNvmeResetDpc(
    _In_ PSTOR_DPC Dpc,
    _In_ PVOID HwDeviceExtension,
    _In_opt_ PVOID SystemArgument1,
    _In_opt_ PVOID SystemArgument2
    )
{
    PBRCMNVME_EXT devExt = (PBRCMNVME_EXT)HwDeviceExtension;
    UNREFERENCED_PARAMETER(Dpc);
    UNREFERENCED_PARAMETER(SystemArgument1);
    UNREFERENCED_PARAMETER(SystemArgument2);

    if (devExt == NULL) {
        return;
    }

    InterlockedExchange(&devExt->ResetDpcQueued, 0);

    //
    // Hold SRB_STATUS_BUS_RESET completion until CSTS.RDY == 0 transitions
    // ResetState out of BrcmResetWaitDisable so NVMe DMA is 100% quiesced
    // before any DirectWritePrp1/2 caller MDL pages are unlocked.
    //
    if (InterlockedCompareExchange(&devExt->ResetState, 0, 0) == (LONG)BrcmResetWaitDisable) {
        BrcmNvmeArmResetTimer(devExt, BRCMNVME_RESET_TICK_US);
        return;
    }

    //
    // Complete bus-reset aborted SRBs in cooperative 4-SRB DISPATCH_LEVEL slices
    // (~3 us/slice) rather than inside BrcmNvmeResetLocked at DIRQL, keeping both
    // HwResetBus (< 10 us at DIRQL) and sibling vc7km DPCs (< 50 us) glitch-free.
    //
    PVOID   abortBatch[4];
    USHORT  batchCount = 0;
    BOOLEAN moreAborts = FALSE;

    {
        STOR_LOCK_HANDLE lockHandle = { 0 };
        StorPortAcquireSpinLock(devExt, InterruptLock, NULL, &lockHandle);
        while (batchCount < 4U && devExt->ResetAbortCount > 0U) {
            abortBatch[batchCount++] = devExt->ResetAbortSrbs[devExt->ResetAbortHead];
            devExt->ResetAbortSrbs[devExt->ResetAbortHead] = NULL;
            devExt->ResetAbortHead = (USHORT)((devExt->ResetAbortHead + 1U) % BRCMNVME_NORMAL_SLOTS);
            devExt->ResetAbortCount--;
        }
        moreAborts = (devExt->ResetAbortCount > 0U);
        StorPortReleaseSpinLock(devExt, &lockHandle);
    }

    for (USHORT i = 0; i < batchCount; i++) {
        SrbSetSrbStatus(abortBatch[i], SRB_STATUS_BUS_RESET);
        StorPortNotification(RequestComplete, devExt, abortBatch[i]);
    }

    if (moreAborts) {
        if (InterlockedCompareExchange(&devExt->ResetDpcQueued, 1, 0) == 0) {
            StorPortIssueDpc(devExt, &devExt->ResetDpc, NULL, NULL);
        }
        return;
    }

    if (InterlockedCompareExchange(&devExt->ResetState, 0, 0) != (LONG)BrcmResetIdle) {
        BrcmNvmeArmResetTimer(devExt, BRCMNVME_RESET_TICK_US);
    }
}

VOID
BrcmNvmeResetTimerCallback(
    _In_ PVOID HwDeviceExtension,
    _In_opt_ PVOID Context
    )
{
    PBRCMNVME_EXT devExt = (PBRCMNVME_EXT)HwDeviceExtension;
    UNREFERENCED_PARAMETER(Context);

    if (devExt == NULL) {
        return;
    }

    InterlockedExchange(&devExt->ResetTimerArmed, 0);

    ULONG64 stepStart = BrcmNvmeReadCntpct();
    LONG state = InterlockedCompareExchange(&devExt->ResetState, 0, 0);
    if (state == (LONG)BrcmResetIdle || devExt->ShuttingDown || devExt->Bar0 == NULL) {
        if (devExt->AdapterPaused) {
            devExt->AdapterPaused = FALSE;
            StorPortResume(devExt);
        }
        return;
    }

    ULONG epoch = (ULONG)InterlockedCompareExchange(&devExt->ResetEpoch, 0, 0);
    ULONG64 limitTicks = (devExt->QpcFreqHz * (ULONG64)devExt->TimeoutMs) / 1000ULL;
    if (limitTicks == 0ULL) {
        limitTicks = devExt->QpcFreqHz * 5ULL;
    }
    if ((stepStart - devExt->ResetStartTicks) > limitTicks) {
        state = (LONG)BrcmResetFailed;
    }

    if (state == (LONG)BrcmResetWaitDisable) {
        ULONG csts = BrcmNvmeReadReg32(devExt, NVME_REG_CSTS);
        if (csts == 0xFFFFFFFFU) {
            state = (LONG)BrcmResetFailed;
        } else if ((csts & NVME_CSTS_RDY) != 0) {
            BrcmNvmeArmResetTimer(devExt, BRCMNVME_RESET_TICK_US);
        } else {
            //
            // Zero-Poll Queue Clear Optimization (NVME-WP3 §6):
            // Clear only ACQ CommandId|StatusPhase DWORDs (64 B) before CC.EN=1 here,
            // and clear IOCQ CommandId|StatusPhase DWORDs in BrcmResetWaitEnable before
            // CREATE_CQ so every DISPATCH_LEVEL timer tick stays ~1.5-2.5 us (< 35 us).
            //
            if (devExt->AdminCqVa != NULL) {
                for (USHORT e = 0; e < BRCMNVME_ADMIN_QUEUE_DEPTH; e++) {
                    __iso_volatile_store32((volatile __int32 *)&devExt->AdminCqVa[e].CommandId, 0);
                }
            }
            BRCMNVME_DSB_SY();
            USHORT numQ = (devExt->ActiveIoQueues > 0U && devExt->ActiveIoQueues <= BRCMNVME_MAX_IO_QUEUES)
                ? devExt->ActiveIoQueues
                : 1U;

            if ((ULONG)InterlockedCompareExchange(&devExt->ResetEpoch, 0, 0) == epoch) {
                devExt->AdminSqTail          = 0;
                devExt->AdminCqHead          = 0;
                devExt->AdminCqPhase         = 1;
                devExt->AdminNextCid         = 1;
                devExt->CqPollRr             = 0;
                devExt->ConsecutiveDpcYields = 0;
                devExt->AdminSmartPending    = FALSE;
                devExt->SmartTickCounter     = 0;
                for (USHORT q = 0; q < numQ; q++) {
                    devExt->IoQueues[q].SqTail   = 0;
                    devExt->IoQueues[q].CqHead   = 0;
                    devExt->IoQueues[q].CqPhase  = 1;
                    devExt->IoQueues[q].CqUnrung = 0;
                }

                ULONG aqa = ((BRCMNVME_ADMIN_QUEUE_DEPTH - 1U) << 16) | (BRCMNVME_ADMIN_QUEUE_DEPTH - 1U);
                BrcmNvmeWriteReg32Posted(devExt, NVME_REG_AQA, aqa);
                BrcmNvmeWriteReg32Posted(devExt, NVME_REG_ASQ_LO, (ULONG)(devExt->AdminSqPa & 0xFFFFFFFFULL));
                BrcmNvmeWriteReg32Posted(devExt, NVME_REG_ASQ_HI, (ULONG)(devExt->AdminSqPa >> 32));
                BrcmNvmeWriteReg32Posted(devExt, NVME_REG_ACQ_LO, (ULONG)(devExt->AdminCqPa & 0xFFFFFFFFULL));
                BrcmNvmeWriteReg32Posted(devExt, NVME_REG_ACQ_HI, (ULONG)(devExt->AdminCqPa >> 32));

                ULONG ccEnable = NVME_CC_IOCQES_16B | NVME_CC_IOSQES_64B | NVME_CC_AMS_RR |
                                 NVME_CC_MPS_4K | NVME_CC_CSS_NVM | NVME_CC_EN;
                BrcmNvmeWriteReg32Posted(devExt, NVME_REG_CC, ccEnable);

                (VOID)InterlockedCompareExchange(
                    &devExt->ResetState,
                    (LONG)BrcmResetWaitEnable,
                    (LONG)BrcmResetWaitDisable);
            }
            if (__iso_volatile_load16((const volatile __int16 *)&devExt->ResetAbortCount) != 0U) {
                if (InterlockedCompareExchange(&devExt->ResetDpcQueued, 1, 0) == 0) {
                    StorPortIssueDpc(devExt, &devExt->ResetDpc, NULL, NULL);
                }
            }
            BrcmNvmeArmResetTimer(devExt, BRCMNVME_RESET_TICK_US);
        }
    } else if (state == (LONG)BrcmResetWaitEnable) {
        ULONG csts = BrcmNvmeReadReg32(devExt, NVME_REG_CSTS);
        if (csts == 0xFFFFFFFFU || (csts & NVME_CSTS_CFS) != 0) {
            state = (LONG)BrcmResetFailed;
        } else if ((csts & NVME_CSTS_RDY) == 0) {
            BrcmNvmeArmResetTimer(devExt, BRCMNVME_RESET_TICK_US);
        } else {
            if ((ULONG)InterlockedCompareExchange(&devExt->ResetEpoch, 0, 0) == epoch) {
                USHORT numQ = (devExt->ActiveIoQueues > 0U && devExt->ActiveIoQueues <= BRCMNVME_MAX_IO_QUEUES)
                    ? devExt->ActiveIoQueues
                    : 1U;
                for (USHORT q = 0; q < numQ; q++) {
                    volatile BRCMNVME_CQE *cq = devExt->IoQueues[q].CqVa;
                    if (cq != NULL) {
                        for (USHORT e = 0; e < devExt->IoQueueDepth; e++) {
                            __iso_volatile_store32((volatile __int32 *)&cq[e].CommandId, 0);
                        }
                    }
                }
                BRCMNVME_DSB_SY();
                devExt->ResetAdminStep       = 0;
                devExt->ResetAdminCmdPending = FALSE;
                if (InterlockedCompareExchange(
                        &devExt->ResetState,
                        (LONG)BrcmResetAdminStep,
                        (LONG)BrcmResetWaitEnable) == (LONG)BrcmResetWaitEnable) {
                    BrcmNvmeSubmitResetAdminStep(devExt);
                }
            }
            BrcmNvmeArmResetTimer(devExt, BRCMNVME_RESET_TICK_US);
        }
    } else if (state == (LONG)BrcmResetAdminStep) {
        if ((ULONG)InterlockedCompareExchange(&devExt->ResetEpoch, 0, 0) == epoch) {
            if (devExt->ResetAdminCmdPending) {
                BOOLEAN anyAcq = FALSE;
                while (devExt->ResetAdminPendingCount > 0U) {
                    volatile BRCMNVME_CQE *cqe = &devExt->AdminCqVa[devExt->AdminCqHead];
                    USHORT statusPhase = (USHORT)__iso_volatile_load16(
                        (const volatile __int16 *)&cqe->StatusPhase);
                    if ((statusPhase & 1U) != (USHORT)devExt->AdminCqPhase) {
                        break;
                    }
                    BRCMNVME_DMB_OSH();
                    USHORT statusCode = (USHORT)((statusPhase >> 1) & 0x7FFU);

                    devExt->AdminCqHead++;
                    if (devExt->AdminCqHead >= BRCMNVME_ADMIN_QUEUE_DEPTH) {
                        devExt->AdminCqHead = 0;
                        devExt->AdminCqPhase ^= 1U;
                    }
                    anyAcq = TRUE;
                    devExt->ResetAdminPendingCount--;

                    if ((devExt->ResetAdminStep == 1U || devExt->ResetAdminStep == 2U) &&
                        statusCode != 0) {
                        state = (LONG)BrcmResetFailed;
                    }
                }
                if (anyAcq) {
                    BrcmNvmeRingCqDoorbell(devExt, 0, devExt->AdminCqHead);
                }
                if (devExt->ResetAdminPendingCount == 0U) {
                    devExt->ResetAdminCmdPending = FALSE;
                    if (state == (LONG)BrcmResetAdminStep) {
                        devExt->ResetAdminStep++;
                    }
                }
            }

            if (state == (LONG)BrcmResetAdminStep) {
                if (!devExt->ResetAdminCmdPending) {
                    BrcmNvmeSubmitResetAdminStep(devExt);
                }

                if (devExt->ResetAdminCmdPending) {
                    BrcmNvmeArmResetTimer(devExt, BRCMNVME_RESET_TICK_US);
                } else if (devExt->ResetAdminStep >= 3U) {
                    if (__iso_volatile_load16((const volatile __int16 *)&devExt->ResetAbortCount) != 0U) {
                        if (InterlockedCompareExchange(&devExt->ResetDpcQueued, 1, 0) == 0) {
                            StorPortIssueDpc(devExt, &devExt->ResetDpc, NULL, NULL);
                        }
                        BrcmNvmeArmResetTimer(devExt, BRCMNVME_RESET_TICK_US);
                    } else {
                        BOOLEAN completedOk = FALSE;
                        STOR_LOCK_HANDLE lockHandle = { 0 };
                        StorPortAcquireSpinLock(devExt, InterruptLock, NULL, &lockHandle);
                        if ((ULONG)InterlockedCompareExchange(&devExt->ResetEpoch, 0, 0) == epoch &&
                            !devExt->ShuttingDown) {
                            devExt->Initialized = TRUE;
                            InterlockedExchange(&devExt->ControllerShutdownComplete, 0);
                            InterlockedExchange(&devExt->ResetState, (LONG)BrcmResetIdle);
                            BrcmNvmeWriteReg32Posted(devExt, NVME_REG_INTMC, 0x00000001U);
                            completedOk = TRUE;
                        }
                        StorPortReleaseSpinLock(devExt, &lockHandle);

                        if (completedOk) {
                            if (devExt->AdapterPaused) {
                                devExt->AdapterPaused = FALSE;
                                StorPortResume(devExt);
                            }
                            StorPortNotification(RequestTimerCall, devExt, BrcmNvmeWatchdogTimer, BRCMNVME_WATCHDOG_US);
                        }
                    }
                }
            }
        }
    }

    if (state == (LONG)BrcmResetFailed) {
        BOOLEAN resumeNow = FALSE;
        STOR_LOCK_HANDLE lockHandle = { 0 };
        StorPortAcquireSpinLock(devExt, InterruptLock, NULL, &lockHandle);
        if ((ULONG)InterlockedCompareExchange(&devExt->ResetEpoch, 0, 0) == epoch) {
            BrcmNvmeWriteReg32Posted(devExt, NVME_REG_INTMS, 0xFFFFFFFFU);
            devExt->Initialized = FALSE;
            InterlockedExchange(&devExt->ResetState, (LONG)BrcmResetIdle);
            resumeNow = TRUE;
        }
        StorPortReleaseSpinLock(devExt, &lockHandle);

        //
        // Hard Invariant (NVME-WP3 §7.2): EVERY StorPortPause MUST have a guaranteed
        // StorPortResume on both completion and timeout/failure paths!
        //
        if (resumeNow && __iso_volatile_load16((const volatile __int16 *)&devExt->ResetAbortCount) != 0U) {
            if (InterlockedCompareExchange(&devExt->ResetDpcQueued, 1, 0) == 0) {
                StorPortIssueDpc(devExt, &devExt->ResetDpc, NULL, NULL);
            }
        }
        if (resumeNow && devExt->AdapterPaused) {
            devExt->AdapterPaused = FALSE;
            StorPortResume(devExt);
        }
    }

    BrcmNvmeUpdateMaxUs(&devExt->MaxResetStepUs, stepStart, devExt->QpcFreqHz);

    if (InterlockedCompareExchange(&devExt->ResetState, 0, 0) != (LONG)BrcmResetIdle &&
        !devExt->ShuttingDown) {
        BrcmNvmeArmResetTimer(devExt, BRCMNVME_RESET_TICK_US);
    }
}

static BOOLEAN
BrcmNvmeResetLocked(
    _Inout_ PBRCMNVME_EXT DevExt,
    _In_ BOOLEAN IsInjected,
    _In_ BOOLEAN DeferDpcToCaller
    )
{
    if (DevExt == NULL || DevExt->Bar0 == NULL) {
        return FALSE;
    }

    ULONG64 t0 = BrcmNvmeReadCntpct();

    InterlockedIncrement(&DevExt->BusResetCount);
    if (IsInjected) {
        InterlockedIncrement(&DevExt->InjectedResetCount);
    }

    BOOLEAN useSyncReset = (DevExt->DumpMode || DevExt->ResetTimerHandle == NULL || !DevExt->IdentifyValid);

    BrcmNvmeWriteReg32Posted(DevExt, NVME_REG_INTMS, 0xFFFFFFFFU);
    DevExt->AdminSmartPending = FALSE;
    DevExt->SmartTickCounter  = 0;
    InterlockedExchange(&DevExt->DpcPending, 0);
    ULONG newEpoch = (ULONG)InterlockedIncrement(&DevExt->ResetEpoch);

    //
    // Publish ResetState = BrcmResetWaitDisable BEFORE clearing Initialized so a
    // concurrent STOR_PERF_CONCURRENT_CHANNELS HwStartIo thread can never observe
    // (!Initialized && ResetState == BrcmResetIdle) and return SRB_STATUS_NO_DEVICE.
    //
    if (!useSyncReset) {
        DevExt->ShuttingDown          = FALSE;
        DevExt->ResetStartTicks       = t0;
        DevExt->ResetAdminStep        = 0;
        DevExt->ResetAdminCmdPending  = FALSE;
        DevExt->ResetAdminExpectedCid = 0;
        InterlockedExchange(&DevExt->ControllerShutdownComplete, 0);
        InterlockedExchange(&DevExt->ResetState, (LONG)BrcmResetWaitDisable);
    }
    DevExt->Initialized = FALSE;
    BRCMNVME_DMB_OSH();

    //
    // Atomically reclaim all active slots under InterruptLock via 4-DWORD SlotBusyMask:
    //   - Scans only 4 cache-line bitmasks instead of 128 scattered slot structs,
    //     keeping DIRQL HwResetBus latency strictly < 10 us even with 128 slots!
    //   - Atomic BrcmSlotInFlight -> BrcmSlotCompleting prevents any double-completion
    //     race with an in-progress CompletionDpc slice on another CPU.
    //   - Normal mode (!useSyncReset) pushes aborted SRBs into ResetAbortSrbs[] for
    //     cooperative 4-SRB DISPATCH_LEVEL completion in BrcmNvmeResetDpc.
    //
    for (USHORT m = 0; m < BRCMNVME_MAX_IO_QUEUES; m++) {
        ULONG mask = (ULONG)__iso_volatile_load32((const volatile __int32 *)&DevExt->IoQueues[m].SlotBusyMask);
        while (mask != 0U) {
            ULONG bitIdx = 0;
            _BitScanForward(&bitIdx, mask);
            mask &= (mask - 1U);
            USHORT i = (USHORT)((m << 5) | bitIdx);
            if (i >= DevExt->MaxSlots) {
                break;
            }
            PBRCMNVME_SLOT slot = &DevExt->Slots[i];
            LONG st = __iso_volatile_load32((const volatile __int32 *)&slot->State);
            if (st == BrcmSlotFree) {
                continue;
            }
            if (st == BrcmSlotInFlight || st == BrcmSlotCopying) {
                for (;;) {
                    if (st == BrcmSlotInFlight) {
                        LONG prevSt = InterlockedCompareExchange(&slot->State, BrcmSlotCompleting, BrcmSlotInFlight);
                        if (prevSt == BrcmSlotInFlight) {
                            PVOID pendingSrb = slot->Srb;
                            BOOLEAN internalPolled = slot->InternalPolled;
                            slot->LastNvmeStatus  = 0xFFFFU;
                            slot->Srb             = NULL;
                            slot->CachedBuffer    = NULL;
                            slot->DirectWritePrp1 = 0ULL;
                            slot->DirectWritePrp2 = 0ULL;
                            slot->TransferBytes   = 0;
                            slot->CopyOffset     = 0;
                            slot->Direction      = BrcmNvmeDirNone;
                            slot->IsFua          = FALSE;
                            if (!internalPolled) {
                                BrcmNvmeFreeSlot(DevExt, i);
                            }
                            if (pendingSrb != NULL) {
                                if (useSyncReset || DevExt->ResetAbortCount >= BRCMNVME_NORMAL_SLOTS) {
                                    SrbSetSrbStatus(pendingSrb, SRB_STATUS_BUS_RESET);
                                    StorPortNotification(RequestComplete, DevExt, pendingSrb);
                                } else {
                                    DevExt->ResetAbortSrbs[DevExt->ResetAbortTail] = pendingSrb;
                                    DevExt->ResetAbortTail = (USHORT)((DevExt->ResetAbortTail + 1U) % BRCMNVME_NORMAL_SLOTS);
                                    DevExt->ResetAbortCount++;
                                }
                            }
                            break;
                        }
                        st = prevSt;
                        if (st == BrcmSlotCopying) {
                            continue;
                        }
                        break;
                    }
                    if (st == BrcmSlotCopying) {
                        LONG prevSt = InterlockedCompareExchange(&slot->State, BrcmSlotAbortedCopying, BrcmSlotCopying);
                        if (prevSt == BrcmSlotCopying) {
                            break;
                        }
                        st = prevSt;
                        if (st == BrcmSlotInFlight) {
                            continue;
                        }
                        break;
                    }
                    break;
                }
            } else if (st == BrcmSlotStaged) {
                if (slot->SubmitEpoch != newEpoch) {
                    if (InterlockedCompareExchange(&slot->State, BrcmSlotCompleting, BrcmSlotStaged) == BrcmSlotStaged) {
                        slot->Srb             = NULL;
                        slot->CachedBuffer    = NULL;
                        slot->DirectWritePrp1 = 0ULL;
                        slot->DirectWritePrp2 = 0ULL;
                        slot->Direction       = BrcmNvmeDirNone;
                        slot->TransferBytes   = 0;
                        slot->CopyOffset      = 0;
                        slot->IsFua           = FALSE;
                        BrcmNvmeFreeSlot(DevExt, i);
                    }
                }
            } else if (st == BrcmSlotBuilding) {
                (VOID)InterlockedCompareExchange(&slot->State, BrcmSlotAbortedBuilding, BrcmSlotBuilding);
            }
        }
    }

    if (useSyncReset) {
        BOOLEAN ok = BrcmNvmeInitControllerHardware(DevExt);
        BrcmNvmeUpdateMaxUs(&DevExt->MaxResetUs, t0, DevExt->QpcFreqHz);
        return ok;
    }

    if (!DeferDpcToCaller && !DevExt->AdapterPaused) {
        if (StorPortPause(DevExt, 10)) {
            DevExt->AdapterPaused = TRUE;
        }
    }

    ULONG ccDisable = NVME_CC_IOCQES_16B | NVME_CC_IOSQES_64B |
                      NVME_CC_AMS_RR | NVME_CC_MPS_4K | NVME_CC_CSS_NVM;
    BrcmNvmeWriteReg32Posted(DevExt, NVME_REG_CC, ccDisable);

    if (!DeferDpcToCaller) {
        if (InterlockedCompareExchange(&DevExt->ResetDpcQueued, 1, 0) == 0) {
            StorPortIssueDpc(DevExt, &DevExt->ResetDpc, NULL, NULL);
        }
    }

    BrcmNvmeUpdateMaxUs(&DevExt->MaxResetUs, t0, DevExt->QpcFreqHz);
    return TRUE;
}

BOOLEAN
BrcmNvmeHwResetBus(
    _In_ PVOID HwDeviceExtension,
    _In_ ULONG PathId
    )
{
    PBRCMNVME_EXT devExt = (PBRCMNVME_EXT)HwDeviceExtension;
    UNREFERENCED_PARAMETER(PathId);
    return BrcmNvmeResetLocked(devExt, FALSE, FALSE);
}

SCSI_ADAPTER_CONTROL_STATUS
BrcmNvmeHwAdapterControl(
    _In_ PVOID HwDeviceExtension,
    _In_ SCSI_ADAPTER_CONTROL_TYPE ControlType,
    _In_ PVOID Parameters
    )
{
    PBRCMNVME_EXT devExt = (PBRCMNVME_EXT)HwDeviceExtension;

    switch (ControlType) {
    case ScsiQuerySupportedControlTypes:
    {
        PSCSI_SUPPORTED_CONTROL_TYPE_LIST list = (PSCSI_SUPPORTED_CONTROL_TYPE_LIST)Parameters;
        if (list != NULL) {
            if (list->MaxControlType > ScsiQuerySupportedControlTypes) {
                list->SupportedTypeList[ScsiQuerySupportedControlTypes] = TRUE;
            }
            if (list->MaxControlType > ScsiStopAdapter) {
                list->SupportedTypeList[ScsiStopAdapter] = TRUE;
            }
            if (list->MaxControlType > ScsiRestartAdapter) {
                list->SupportedTypeList[ScsiRestartAdapter] = TRUE;
            }
        }
        return ScsiAdapterControlSuccess;
    }

    case ScsiStopAdapter:
        BrcmNvmeGracefulShutdown(devExt);
        return ScsiAdapterControlSuccess;

    case ScsiRestartAdapter:
        devExt->ShuttingDown = FALSE;
        InterlockedExchange(&devExt->ControllerShutdownComplete, 0);
        if (!BrcmNvmeInitControllerHardware(devExt)) {
            return ScsiAdapterControlUnsuccessful;
        }
        return ScsiAdapterControlSuccess;

    default:
        return ScsiAdapterControlUnsuccessful;
    }
}

SCSI_UNIT_CONTROL_STATUS
BrcmNvmeHwUnitControl(
    _In_ PVOID HwDeviceExtension,
    _In_ SCSI_UNIT_CONTROL_TYPE ControlType,
    _In_ PVOID Parameters
    )
{
    PBRCMNVME_EXT devExt = (PBRCMNVME_EXT)HwDeviceExtension;

    if (ControlType == ScsiQuerySupportedUnitControlTypes) {
        PSCSI_SUPPORTED_CONTROL_TYPE_LIST list = (PSCSI_SUPPORTED_CONTROL_TYPE_LIST)Parameters;
        if (list != NULL) {
            if (list->MaxControlType > ScsiQuerySupportedUnitControlTypes) {
                list->SupportedTypeList[ScsiQuerySupportedUnitControlTypes] = TRUE;
            }
            if (list->MaxControlType > ScsiUnitStart) {
                list->SupportedTypeList[ScsiUnitStart] = TRUE;
            }
            if (list->MaxControlType > ScsiUnitPower) {
                list->SupportedTypeList[ScsiUnitPower] = TRUE;
            }
            if (list->MaxControlType > ScsiUnitQueryBusType) {
                list->SupportedTypeList[ScsiUnitQueryBusType] = TRUE;
            }
        }
        return ScsiUnitControlSuccess;
    }

    if (ControlType == ScsiUnitStart) {
        return ScsiUnitControlSuccess;
    }

    if (ControlType == ScsiUnitQueryBusType) {
        PSTOR_UNIT_CONTROL_QUERY_BUS_TYPE qbt = (PSTOR_UNIT_CONTROL_QUERY_BUS_TYPE)Parameters;
        if (qbt != NULL) {
            qbt->BusType = BusTypeNvme;
        }
        return ScsiUnitControlSuccess;
    }

    if (ControlType == ScsiUnitPower) {
        PSTOR_UNIT_CONTROL_POWER unitPower = (PSTOR_UNIT_CONTROL_POWER)Parameters;
        if (devExt != NULL && unitPower != NULL) {
            if (unitPower->PowerState == StorPowerDeviceD0) {
                BrcmNvmeHandlePowerUp(devExt);
            } else if (unitPower->PowerState == StorPowerDeviceD1 ||
                       unitPower->PowerState == StorPowerDeviceD2 ||
                       unitPower->PowerState == StorPowerDeviceD3) {
                if (unitPower->PowerAction == StorPowerActionShutdown ||
                    unitPower->PowerAction == StorPowerActionShutdownReset ||
                    unitPower->PowerAction == StorPowerActionShutdownOff ||
                    unitPower->PowerAction == StorPowerActionHibernate) {
                    BrcmNvmeGracefulShutdown(devExt);
                }
            }
        }
        return ScsiUnitControlSuccess;
    }

    return ScsiUnitControlUnsuccessful;
}

ULONG
DriverEntry(
    _In_ PVOID DriverObject,
    _In_ PVOID RegistryPath
    )
{
    HW_INITIALIZATION_DATA hwInit;
    RtlZeroMemory(&hwInit, sizeof(hwInit));

    hwInit.HwInitializationDataSize = sizeof(HW_INITIALIZATION_DATA);
    hwInit.AdapterInterfaceType     = PCIBus;
    hwInit.HwInitialize             = BrcmNvmeHwInitialize;
    hwInit.HwStartIo                = BrcmNvmeHwStartIo;
    hwInit.HwInterrupt              = BrcmNvmeHwInterrupt;
#pragma warning(push)
#pragma warning(disable: 4152) // HW_INITIALIZATION_DATA.HwFindAdapter is typed as PVOID in storport.h
    hwInit.HwFindAdapter            = BrcmNvmeHwFindAdapter;
#pragma warning(pop)
    hwInit.HwResetBus               = BrcmNvmeHwResetBus;
    hwInit.HwAdapterControl         = BrcmNvmeHwAdapterControl;
    hwInit.HwBuildIo                = BrcmNvmeHwBuildIo;
    hwInit.HwUnitControl            = BrcmNvmeHwUnitControl;

    hwInit.DeviceExtensionSize      = sizeof(BRCMNVME_EXT);
    hwInit.SpecificLuExtensionSize  = 0;
    hwInit.SrbExtensionSize         = sizeof(BRCMNVME_SRB_EXT);
    hwInit.NumberOfAccessRanges     = 6;
    hwInit.MapBuffers               = STOR_MAP_ALL_BUFFERS_INCLUDING_READ_WRITE;
    hwInit.NeedPhysicalAddresses    = TRUE;
    hwInit.TaggedQueuing            = TRUE;
    hwInit.AutoRequestSense         = TRUE;
    hwInit.MultipleRequestPerLu     = TRUE;

    hwInit.FeatureSupport           = STOR_FEATURE_ADAPTER_NOT_REQUIRE_IO_PORT |
                                      STOR_FEATURE_FULL_PNP_DEVICE_CAPABILITIES |
                                      STOR_FEATURE_DUMP_16_BYTE_ALIGNMENT |
                                      STOR_FEATURE_DUMP_RESUME_CAPABLE;
    hwInit.SrbTypeFlags             = SRB_TYPE_FLAG_STORAGE_REQUEST_BLOCK |
                                      SRB_TYPE_FLAG_SCSI_REQUEST_BLOCK;
    hwInit.AddressTypeFlags         = ADDRESS_TYPE_FLAG_BTL8;

    return StorPortInitialize(DriverObject, RegistryPath, &hwInit, NULL);
}
