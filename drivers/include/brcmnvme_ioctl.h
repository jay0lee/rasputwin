/*++

Copyright (c) 2026 RasPutWin Project. All rights reserved.
SPDX-License-Identifier: BSD-2-Clause-Patent

Module Name:

    brcmnvme_ioctl.h

Abstract:

    Shared kernel/user-mode IOCTL_SCSI_MINIPORT diagnostic contract ("BRNVDIAG")
    for the RasPutWin BCM2712 Non-Coherent NVMe StorPort Miniport (brcmnvme.sys).

--*/

#ifndef BRCMNVME_IOCTL_H
#define BRCMNVME_IOCTL_H

#ifdef __cplusplus
extern "C" {
#endif

#define BRCMNVME_DIAG_SIGNATURE             "BRNVDIAG"
#define BRCMNVME_DIAG_SIGNATURE_LEN         8U

#define BRCMNVME_TELEMETRY_VERSION_1        1U
#define BRCMNVME_DRIVER_VERSION_1_1_0_0     0x01010000U
#define BRCMNVME_DRIVER_VERSION_1_2_0_0     0x01020000U
#define BRCMNVME_DRIVER_VERSION_1_3_0_0     0x01030000U
#define BRCMNVME_DRIVER_VERSION_1_4_0_0     0x01040000U
#define BRCMNVME_DRIVER_VERSION_1_5_0_0     0x01050000U
#define BRCMNVME_DRIVER_VERSION_1_5_1_0     0x01050100U
#define BRCMNVME_DRIVER_VERSION_1_5_2_0     0x01050200U
#define BRCMNVME_DRIVER_VERSION_1_5_3_0     0x01050300U
#define BRCMNVME_DRIVER_VERSION_1_6_0_0     0x01060000U
#define BRCMNVME_DRIVER_VERSION_1_6_1_0     0x01060100U
#define BRCMNVME_DRIVER_VERSION_1_6_2_0     0x01060200U

//
// SRB_IO_CONTROL.ControlCode values for signature "BRNVDIAG"
//
#define BRCMNVME_DIAG_OP_GET_TELEMETRY      0x00000001UL
#define BRCMNVME_DIAG_OP_RESET_COUNTERS     0x00000002UL
#define BRCMNVME_DIAG_OP_FORCE_RESET        0x00000003UL
#define BRCMNVME_DIAG_OP_GET_SMART          0x00000004UL
#define BRCMNVME_DIAG_OP_TEST_DUMP_PATH     0x00000005UL
#define BRCMNVME_DIAG_OP_ARM_FUA_TEST       0x00000006UL

//
// Magic required in BRCMNVME_FORCE_RESET_REQ.Magic / BRCMNVME_DUMP_TEST_INFO.Magic
// / BRCMNVME_FUA_TEST_REQ.Magic
//
#define BRCMNVME_FORCE_RESET_MAGIC          0x52535431UL /* 'RST1' */
#define BRCMNVME_DUMP_TEST_MAGIC            0x444D5031UL /* 'DMP1' */
#define BRCMNVME_FUA_TEST_MAGIC             0x46554154UL /* 'FUAT' */
#define BRCMNVME_FUA_TEST_MAX_COUNT         4096UL

//
// SRB_IO_CONTROL.ReturnCode values
//
#define BRCMNVME_DIAG_STATUS_OK               0x00000000UL
#define BRCMNVME_DIAG_STATUS_INVALID_OP       0x00000001UL
#define BRCMNVME_DIAG_STATUS_BUFFER_TOO_SMALL 0x00000002UL
#define BRCMNVME_DIAG_STATUS_ACCESS_DENIED    0x00000003UL
#define BRCMNVME_DIAG_STATUS_INVALID_PARAM    0x00000004UL
#define BRCMNVME_DIAG_STATUS_RESET_FAILED     0x00000005UL
#define BRCMNVME_DIAG_STATUS_DUMP_TEST_FAILED 0x00000006UL

//
// BRCMNVME_TELEMETRY_V1.Flags bits
//
#define BRCMNVME_TEL_FLAG_INITIALIZED       0x00000001UL
#define BRCMNVME_TEL_FLAG_DUMP_MODE         0x00000002UL
#define BRCMNVME_TEL_FLAG_ALLOW_FAULT_INJ   0x00000004UL
#define BRCMNVME_TEL_FLAG_VWC_ENABLED       0x00000008UL
#define BRCMNVME_TEL_FLAG_SUPPORTS_DSM      0x00000010UL
#define BRCMNVME_TEL_FLAG_CACHED_BOUNCE     0x00000020UL
#define BRCMNVME_TEL_FLAG_ASYNC_RESET       0x00000040UL
#define BRCMNVME_TEL_FLAG_MULTI_QUEUE       0x00000080UL
#define BRCMNVME_TEL_FLAG_PERF_OPTS         0x00000100UL
#define BRCMNVME_TEL_FLAG_HMB_ENABLED       0x00000200UL
#define BRCMNVME_TEL_FLAG_DIRECT_WRITE_PRP  0x00000400UL
#define BRCMNVME_TEL_FLAG_DPC_REDIR_CUR_CPU 0x00000800UL

typedef struct _BRCMNVME_FORCE_RESET_REQ {
    ULONG   Magic;
    ULONG   Flags;
} BRCMNVME_FORCE_RESET_REQ, *PBRCMNVME_FORCE_RESET_REQ;

C_ASSERT(sizeof(BRCMNVME_FORCE_RESET_REQ) == 8);

typedef struct _BRCMNVME_FUA_TEST_REQ {
    ULONG   Magic;                  //   0..3   In: BRCMNVME_FUA_TEST_MAGIC ('FUAT')
    ULONG   Count;                  //   4..7   In: 0..BRCMNVME_FUA_TEST_MAX_COUNT writes to promote to FUA=1
    ULONG   Flags;                  //   8..11  In: Must be 0
    ULONG   Reserved;               //  12..15  Must be 0
} BRCMNVME_FUA_TEST_REQ, *PBRCMNVME_FUA_TEST_REQ;

C_ASSERT(sizeof(BRCMNVME_FUA_TEST_REQ) == 16);

typedef struct _BRCMNVME_TELEMETRY_V1 {
    ULONG   Version;                //   0..3   BRCMNVME_TELEMETRY_VERSION_1 (1)
    ULONG   Size;                   //   4..7   sizeof(BRCMNVME_TELEMETRY_V1) == 288
    ULONG   DriverVersion;          //   8..11  Packed (Maj<<24)|(Min<<16)|(Build<<8)|Rev
    ULONG   Flags;                  //  12..15  BRCMNVME_TEL_FLAG_*

    ULONG   MaxIsrUs;               //  16..19  Peak HwInterrupt duration (CNTPCT_EL0, us)
    ULONG   MaxDpcUs;               //  20..23  Peak CompletionDpc duration (CNTPCT_EL0, us)
    ULONG   MaxResetUs;             //  24..27  Peak HwResetBus duration (CNTPCT_EL0, us)
    ULONG   QpcFreqHz;              //  28..31  CNTFRQ_EL0 frequency in Hz

    ULONG   IoQueueDepth;           //  32..35  Active I/O queue depth
    ULONG   MaxSlots;               //  36..39  Active DMA bounce slot count
    ULONG   MaxXferBytes;           //  40..43  Max transfer size per SRB (bytes)
    ULONG   SectorSize;             //  44..47  Logical sector size (bytes)

    ULONG   ResetEpoch;             //  48..51  Monotonic reset epoch counter
    ULONG   BusResetCount;          //  52..55  Total bus resets executed
    ULONG   InjectedResetCount;     //  56..59  Resets triggered via FORCE_RESET
    ULONG   StalePreallocDropped;   //  60..63  Stale HwBuildIo preallocations safely discarded

    ULONG   SpuriousIrqCount;       //  64..67  HwInterrupt calls with no ready CQE
    ULONG   BusyCount;              //  68..71  SRB_STATUS_BUSY / StorPortBusy events
    ULONG   WatchdogTriggers;       //  72..75  Watchdog timer DPC kicks
    ULONG   ActiveInFlight;         //  76..79  Slots currently in BrcmSlotInFlight (4)

    USHORT  ActiveFree;             //  80..81  Slots in BrcmSlotFree (0)
    USHORT  ActiveBuilding;         //  82..83  Slots in BrcmSlotBuilding (1)
    USHORT  ActiveAborted;          //  84..85  Slots in BrcmSlotAbortedBuilding (2)
    USHORT  ActiveStaged;           //  86..87  Slots in BrcmSlotStaged (3)

    UCHAR   SmartCritWarn;          //  88      Cached SMART LID 0x02 byte 0
    UCHAR   TempCelsius;            //  89      Cached composite temperature (C)
    UCHAR   AvailableSpare;         //  90      Cached SMART LID 0x02 byte 3 (%)
    UCHAR   PercentageUsed;         //  91      Cached SMART LID 0x02 byte 5 (%)
    ULONG   NvmeIoErrors;           //  92..95  Non-zero NVMe CQE status completions

    ULONG64 TotalBlocks;            //  96..103 Active namespace total logical blocks
    ULONG64 TotalReads;             // 104..111 Completed NVMe Read commands
    ULONG64 TotalWrites;            // 112..119 Completed NVMe Write commands
    ULONG64 TotalFlushes;           // 120..127 Completed NVMe Flush commands
    ULONG64 TotalUnmaps;            // 128..135 Completed NVMe DSM/Unmap commands
    ULONG64 TotalIsrCount;          // 136..143 Handled HwInterrupt calls
    ULONG64 TotalDpcCount;          // 144..151 Executed CompletionDpc calls

    CHAR    Model[40];              // 152..191 NUL-terminated ASCII controller model

    //
    // NVME-WP2: _CCA=0 MmCached bounce pool & cooperative DPC slicing telemetry
    //
    ULONG   CachedBounceEnabled;    // 192..195 1 if normal-mode Slots[].DataVa uses MmCached + DC CVAC/IVAC
    ULONG   DcacheLineBytes;        // 196..199 ARM64 CTR_EL0 DminLine cache line size (bytes)
    ULONG64 DpcYieldCount;          // 200..207 Cooperative DPC slices yielded via StorPortIssueDpc
    ULONG64 CacheCleanBytes;        // 208..215 Cumulative bytes cleaned via DC CVAC (CPU -> NVMe)
    ULONG64 CacheInvalBytes;        // 216..223 Cumulative bytes invalidated via DC IVAC (NVMe -> CPU)
    ULONG64 TotalIsrTicks;          // 224..231 Cumulative CNTPCT_EL0 ticks across handled HwInterrupt calls
    ULONG64 TotalDpcTicks;          // 232..239 Cumulative CNTPCT_EL0 ticks across CompletionDpc slices
    ULONG   IsrOver10UsCount;       // 240..243 Handled HwInterrupt calls with wall-clock >= 10 us
    ULONG   DpcOver50UsCount;       // 244..247 Executed CompletionDpc slices with wall-clock >= 50 us
    ULONG   MaxResetStepUs;         // 248..251 Peak BrcmNvmeResetTimerCallback step (CNTPCT_EL0, us)
    ULONG   SmartRefreshCount;      // 252..255 Completed Admin SMART LID 0x02 refreshes

    //
    // NVME-WP4: Polled DumpMode, FUA persistence & hostile SRB/IOCTL fuzz counters
    //
    ULONG64 FuaWrites;              // 256..263 Completed NVMe Write commands with FUA (CDW12 bit 30)
    ULONG64 PolledCompletions;      // 264..271 Synchronously polled I/O completions (DumpMode / dump self-test)
    ULONG64 InvalidSrbRejected;     // 272..279 Malformed / hostile CDB & SRB_FUNCTION_IO_CONTROL requests rejected
    ULONG   ActiveIoQueues;         // 280..283 Active NVMe I/O SQ/CQ pairs (1..4)
    ULONG   DpcPassiveHandoffs;     // 284..287 PASSIVE_LEVEL work-item handoffs breaking DPC watchdog chains
} BRCMNVME_TELEMETRY_V1, *PBRCMNVME_TELEMETRY_V1;

C_ASSERT(sizeof(BRCMNVME_TELEMETRY_V1) == 288);

typedef struct _BRCMNVME_DUMP_TEST_INFO {
    ULONG   Magic;                  //   0..3   In: BRCMNVME_DUMP_TEST_MAGIC ('DMP1')
    ULONG   Version;                //   4..7   Out: BRCMNVME_TELEMETRY_VERSION_1 (1)
    ULONG   ReadsRequested;         //   8..11  Out: 16
    ULONG   ReadsCompleted;         //  12..15  Out: Polled 32 KB uncached reads completed (target 16)
    ULONG   ReadsVerified;          //  16..19  Out: Reads matching 0xAA55 + "EFI PART" + hash (target 16)
    ULONG   FlushesRequested;       //  20..23  Out: 4
    ULONG   FlushesCompleted;       //  24..27  Out: Polled NVME_OPC_FLUSH completed (target 4)
    ULONG   NvmeStatusErrors;       //  28..31  Out: Non-zero CQE status or poll timeouts (target 0)
    ULONG   ElapsedUs;              //  32..35  Out: Total self-test duration (us)
    USHORT  MbrSignature;           //  36..37  Out: Little-endian uint16 at offset 510 (0xAA55)
    USHORT  Reserved0;              //  38..39
    UCHAR   GptSignature[8];        //  40..47  Out: 8 bytes at offset SectorSize ("EFI PART")
    ULONG64 Read32KHash64;          //  48..55  Out: FNV-1a 64-bit hash over 32,768-byte LBA 0..63 read
    ULONG64 PolledCompletionsTotal; //  56..63  Out: Snapshot of PolledCompletions after test
} BRCMNVME_DUMP_TEST_INFO, *PBRCMNVME_DUMP_TEST_INFO;

C_ASSERT(sizeof(BRCMNVME_DUMP_TEST_INFO) == 64);

typedef struct _BRCMNVME_SMART_INFO {
    ULONG   Version;                //   0..3   BRCMNVME_TELEMETRY_VERSION_1 (1)
    ULONG   Size;                   //   4..7   sizeof(BRCMNVME_SMART_INFO) == 640
    UCHAR   CriticalWarning;        //   8      LID 0x02 byte 0
    UCHAR   AvailableSpare;         //   9      LID 0x02 byte 3 (%)
    UCHAR   AvailableSpareThreshold;//  10      LID 0x02 byte 4 (%)
    UCHAR   PercentageUsed;         //  11      LID 0x02 byte 5 (%)
    USHORT  CompositeTempKelvin;    //  12..13  LID 0x02 bytes 1..2 (K)
    USHORT  CompositeTempCelsius;   //  14..15  Derived Celsius
    ULONG64 DataUnitsReadLo;        //  16..23  LID 0x02 bytes 32..39 (1000 x 512B units)
    ULONG64 DataUnitsWrittenLo;     //  24..31  LID 0x02 bytes 48..55 (1000 x 512B units)
    ULONG64 HostReadCommandsLo;     //  32..39  LID 0x02 bytes 64..71
    ULONG64 HostWriteCommandsLo;    //  40..47  LID 0x02 bytes 80..87
    ULONG64 PowerCyclesLo;          //  48..55  LID 0x02 bytes 112..119
    ULONG64 PowerOnHoursLo;         //  56..63  LID 0x02 bytes 128..135
    ULONG64 UnsafeShutdownsLo;      //  64..71  LID 0x02 bytes 144..151
    ULONG64 MediaErrorsLo;          //  72..79  LID 0x02 bytes 160..167
    ULONG64 ErrorLogEntriesLo;      //  80..87  LID 0x02 bytes 176..183
    ULONG   SmartRefreshCount;      //  88..91  Completed Admin SMART refreshes
    ULONG   MaxResetStepUs;         //  92..95  Peak async reset timer step (us)
    ULONG   GracefulShutdownCount;  //  96..99  Completed CC.SHN=NORMAL shutdowns
    ULONG   ActiveNsid;             // 100..103 Active namespace ID
    ULONG   Flags;                  // 104..107 BRCMNVME_TEL_FLAG_*
    ULONG   Reserved[5];            // 108..127 Pad header to 128 bytes
    UCHAR   RawLog[512];            // 128..639 Full 512-byte NVMe SMART / Health Log Page (0x02)
} BRCMNVME_SMART_INFO, *PBRCMNVME_SMART_INFO;

C_ASSERT(sizeof(BRCMNVME_SMART_INFO) == 640);

#ifdef __cplusplus
}
#endif

#endif // BRCMNVME_IOCTL_H
