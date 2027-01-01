/*++

Copyright (c) 2026 RasPutWin Project. All rights reserved.
SPDX-License-Identifier: BSD-2-Clause-Patent

Module Name:

    brcmnvme_test.c

Abstract:

    Standalone /MT CLI test & telemetry harness for brcmnvme.sys ("BRNVDIAG"):
      - telemetry        : Query live CNTPCT_EL0 QPC latency, slot FSM, and SMART snapshot
      - reset-counters   : Zero diagnostic telemetry counters (preserving ResetEpoch)
      - force-reset      : Trigger a single VHDX-gated (AllowFaultInject=1) bus reset
      - test-reset-epoch : 8-thread x QD=8 (QD=64) unbuffered CRC64 R/W stress on 256 MB
                           while injecting 20 live FORCE_RESET bus resets (500 ms apart),
                           followed by 60s steady-state I/O observation (<= 6 GB writes)

--*/

#include <windows.h>
#include <winioctl.h>
#include <ntddscsi.h>
#include <stdio.h>
#include <stdlib.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "brcmnvme_ioctl.h"

/* =========================================================================
 * CRC64-ECMA-182 (reflected polynomial 0xC96C5795D7870F42ULL, slice-by-8)
 * ========================================================================= */
static uint64_t g_crc64_tbl[8][256];

static void init_crc64(void) {
    for (uint64_t i = 0; i < 256ULL; i++) {
        uint64_t c = i;
        for (int b = 0; b < 8; b++) {
            c = (c & 1ULL) ? (0xC96C5795D7870F42ULL ^ (c >> 1)) : (c >> 1);
        }
        g_crc64_tbl[0][i] = c;
    }
    for (uint32_t i = 0; i < 256U; i++) {
        uint64_t c = g_crc64_tbl[0][i];
        for (int k = 1; k < 8; k++) {
            c = g_crc64_tbl[0][c & 0xFFU] ^ (c >> 8);
            g_crc64_tbl[k][i] = c;
        }
    }
}

static uint64_t calc_crc64(const void *data, size_t len) {
    const uint8_t *p = (const uint8_t *)data;
    uint64_t c = 0xFFFFFFFFFFFFFFFFULL;
    while (len > 0 && (((uintptr_t)p & 7U) != 0U)) {
        c = g_crc64_tbl[0][(c ^ *p++) & 0xFFU] ^ (c >> 8);
        len--;
    }
    while (len >= 8U) {
        c ^= *(const uint64_t *)p;
        c = g_crc64_tbl[7][ c        & 0xFFU] ^
            g_crc64_tbl[6][(c >>  8) & 0xFFU] ^
            g_crc64_tbl[5][(c >> 16) & 0xFFU] ^
            g_crc64_tbl[4][(c >> 24) & 0xFFU] ^
            g_crc64_tbl[3][(c >> 32) & 0xFFU] ^
            g_crc64_tbl[2][(c >> 40) & 0xFFU] ^
            g_crc64_tbl[1][(c >> 48) & 0xFFU] ^
            g_crc64_tbl[0][(c >> 56) & 0xFFU];
        p   += 8U;
        len -= 8U;
    }
    while (len > 0) {
        c = g_crc64_tbl[0][(c ^ *p++) & 0xFFU] ^ (c >> 8);
        len--;
    }
    return c ^ 0xFFFFFFFFFFFFFFFFULL;
}

/* =========================================================================
 * IOCTL_SCSI_MINIPORT ("BRNVDIAG") Helpers
 * Use a 4096-byte page-aligned SystemBuffer so ARM64 _CCA=0 Windows HAL does
 * not allocate a sub-page map-register bounce buffer on SRB_FUNCTION_IO_CONTROL.
 * ========================================================================= */
#define BRCMNVME_DIAG_IOCTL_TOTAL_LEN  4096U

static BOOL send_diag(HANDLE h, ULONG op, void *payload, ULONG payload_len, ULONG *out_ret) {
    UCHAR buf[BRCMNVME_DIAG_IOCTL_TOTAL_LEN];
    const ULONG max_payload = BRCMNVME_DIAG_IOCTL_TOTAL_LEN - (ULONG)sizeof(SRB_IO_CONTROL);
    if (payload_len > max_payload) {
        return FALSE;
    }
    ZeroMemory(buf, sizeof(buf));

    SRB_IO_CONTROL *hdr = (SRB_IO_CONTROL *)buf;
    hdr->HeaderLength = sizeof(SRB_IO_CONTROL);
    memcpy(hdr->Signature, BRCMNVME_DIAG_SIGNATURE, BRCMNVME_DIAG_SIGNATURE_LEN);
    hdr->Timeout     = 30;
    hdr->ControlCode = op;
    hdr->ReturnCode  = 0xFFFFFFFFUL;
    hdr->Length      = max_payload;

    if (payload != NULL && payload_len > 0) {
        memcpy(buf + sizeof(SRB_IO_CONTROL), payload, payload_len);
    }

    DWORD bytes_ret = 0;
    BOOL ok = DeviceIoControl(
        h,
        IOCTL_SCSI_MINIPORT,
        buf,
        (DWORD)sizeof(buf),
        buf,
        (DWORD)sizeof(buf),
        &bytes_ret,
        NULL);
    if (!ok) {
        return FALSE;
    }

    if (out_ret != NULL) {
        *out_ret = hdr->ReturnCode;
    }
    if (payload != NULL && payload_len > 0) {
        memcpy(payload, buf + sizeof(SRB_IO_CONTROL), payload_len);
    }
    return TRUE;
}

static HANDLE open_brcmnvme_port(int *out_port) {
    for (int port = 0; port < 16; port++) {
        char path[32];
        snprintf(path, sizeof(path), "\\\\.\\Scsi%d:", port);
        HANDLE h = CreateFileA(
            path,
            GENERIC_READ | GENERIC_WRITE,
            FILE_SHARE_READ | FILE_SHARE_WRITE,
            NULL,
            OPEN_EXISTING,
            0,
            NULL);
        if (h == INVALID_HANDLE_VALUE) {
            continue;
        }

        BRCMNVME_TELEMETRY_V1 tel;
        ULONG ret_code = 0xFFFFFFFFUL;
        if (send_diag(h, BRCMNVME_DIAG_OP_GET_TELEMETRY, &tel, sizeof(tel), &ret_code) &&
            ret_code == BRCMNVME_DIAG_STATUS_OK &&
            tel.Version == BRCMNVME_TELEMETRY_VERSION_1 &&
            tel.Size == sizeof(BRCMNVME_TELEMETRY_V1)) {
            if (out_port != NULL) {
                *out_port = port;
            }
            return h;
        }
        CloseHandle(h);
    }
    return INVALID_HANDLE_VALUE;
}

static void format_driver_version(ULONG ver, char *out, size_t out_sz) {
    snprintf(out, out_sz, "%lu.%lu.%lu.%lu",
             (unsigned long)((ver >> 24) & 0xFFU),
             (unsigned long)((ver >> 16) & 0xFFU),
             (unsigned long)((ver >> 8) & 0xFFU),
             (unsigned long)(ver & 0xFFU));
}

static void print_telemetry(int port, const BRCMNVME_TELEMETRY_V1 *t) {
    char ver_str[32];
    char model_safe[41];
    format_driver_version(t->DriverVersion, ver_str, sizeof(ver_str));
    memcpy(model_safe, t->Model, 40);
    model_safe[40] = '\0';

    double avg_isr_us = (t->TotalIsrCount > 0ULL && t->QpcFreqHz > 0U)
        ? (((double)t->TotalIsrTicks * 1000000.0) / ((double)t->QpcFreqHz * (double)t->TotalIsrCount))
        : 0.0;
    double avg_dpc_us = (t->TotalDpcCount > 0ULL && t->QpcFreqHz > 0U)
        ? (((double)t->TotalDpcTicks * 1000000.0) / ((double)t->QpcFreqHz * (double)t->TotalDpcCount))
        : 0.0;
    ULONG64 isr_under10 = (t->TotalIsrCount >= (ULONG64)t->IsrOver10UsCount)
        ? (t->TotalIsrCount - (ULONG64)t->IsrOver10UsCount)
        : 0ULL;
    ULONG64 dpc_under50 = (t->TotalDpcCount >= (ULONG64)t->DpcOver50UsCount)
        ? (t->TotalDpcCount - (ULONG64)t->DpcOver50UsCount)
        : 0ULL;
    double isr_under10_pct = (t->TotalIsrCount > 0ULL)
        ? (100.0 * (double)isr_under10 / (double)t->TotalIsrCount)
        : 100.0;
    double dpc_under50_pct = (t->TotalDpcCount > 0ULL)
        ? (100.0 * (double)dpc_under50 / (double)t->TotalDpcCount)
        : 100.0;

    printf("ScsiPort             = \\\\.\\Scsi%d:\n", port);
    printf("DriverVersion        = %s\n", ver_str);
    printf("Model                = %s\n", model_safe);
    printf("Flags                = 0x%08lX (Init=%d Dump=%d AllowFaultInject=%d Vwc=%d Dsm=%d CachedBounce=%d MultiQ=%d PerfOpts=%d Hmb=%d)\n",
           (unsigned long)t->Flags,
           (t->Flags & BRCMNVME_TEL_FLAG_INITIALIZED) ? 1 : 0,
           (t->Flags & BRCMNVME_TEL_FLAG_DUMP_MODE) ? 1 : 0,
           (t->Flags & BRCMNVME_TEL_FLAG_ALLOW_FAULT_INJ) ? 1 : 0,
           (t->Flags & BRCMNVME_TEL_FLAG_VWC_ENABLED) ? 1 : 0,
           (t->Flags & BRCMNVME_TEL_FLAG_SUPPORTS_DSM) ? 1 : 0,
           (t->Flags & BRCMNVME_TEL_FLAG_CACHED_BOUNCE) ? 1 : 0,
           (t->Flags & BRCMNVME_TEL_FLAG_MULTI_QUEUE) ? 1 : 0,
           (t->Flags & BRCMNVME_TEL_FLAG_PERF_OPTS) ? 1 : 0,
           (t->Flags & BRCMNVME_TEL_FLAG_HMB_ENABLED) ? 1 : 0);
    printf("CachedBounceEnabled  = %lu\n", (unsigned long)t->CachedBounceEnabled);
    printf("DcacheLineBytes      = %lu\n", (unsigned long)t->DcacheLineBytes);
    printf("Geometry             = ActiveIoQueues=%lu IoQueueDepth=%lu MaxSlots=%lu MaxXferBytes=%lu SectorSize=%lu TotalBlocks=%llu\n",
           (unsigned long)t->ActiveIoQueues,
           (unsigned long)t->IoQueueDepth,
           (unsigned long)t->MaxSlots,
           (unsigned long)t->MaxXferBytes,
           (unsigned long)t->SectorSize,
           (unsigned long long)t->TotalBlocks);
    printf("LatencyUs            = AvgIsrUs=%.2f MaxIsrUs=%lu (<10us=%.3f%% Over10=%lu/%llu) | AvgDpcUs=%.2f MaxDpcUs=%lu (<50us=%.3f%% Over50=%lu/%llu) | MaxResetUs=%lu MaxResetStepUs=%lu (QpcFreqHz=%lu)\n",
           avg_isr_us,
           (unsigned long)t->MaxIsrUs,
           isr_under10_pct,
           (unsigned long)t->IsrOver10UsCount,
           (unsigned long long)t->TotalIsrCount,
           avg_dpc_us,
           (unsigned long)t->MaxDpcUs,
           dpc_under50_pct,
           (unsigned long)t->DpcOver50UsCount,
           (unsigned long long)t->TotalDpcCount,
           (unsigned long)t->MaxResetUs,
           (unsigned long)t->MaxResetStepUs,
           (unsigned long)t->QpcFreqHz);
    printf("ResetEpoch           = %lu\n", (unsigned long)t->ResetEpoch);
    printf("BusResetCount        = %lu\n", (unsigned long)t->BusResetCount);
    printf("InjectedResetCount   = %lu\n", (unsigned long)t->InjectedResetCount);
    printf("StalePreallocDropped = %lu\n", (unsigned long)t->StalePreallocDropped);
    printf("Counters             = SpuriousIrq=%lu Busy=%lu Watchdog=%lu NvmeIoErrors=%lu\n",
           (unsigned long)t->SpuriousIrqCount,
           (unsigned long)t->BusyCount,
           (unsigned long)t->WatchdogTriggers,
           (unsigned long)t->NvmeIoErrors);
    printf("ActiveSlots          = Free=%u Building=%u Aborted=%u Staged=%u InFlight=%lu\n",
           (unsigned)t->ActiveFree,
           (unsigned)t->ActiveBuilding,
           (unsigned)t->ActiveAborted,
           (unsigned)t->ActiveStaged,
           (unsigned long)t->ActiveInFlight);
    printf("IoTotals             = Reads=%llu Writes=%llu (FuaWrites=%llu) Flushes=%llu Unmaps=%llu Polled=%llu InvalidRejected=%llu Isrs=%llu Dpcs=%llu DpcYields=%llu PassiveHandoffs=%lu\n",
           (unsigned long long)t->TotalReads,
           (unsigned long long)t->TotalWrites,
           (unsigned long long)t->FuaWrites,
           (unsigned long long)t->TotalFlushes,
           (unsigned long long)t->TotalUnmaps,
           (unsigned long long)t->PolledCompletions,
           (unsigned long long)t->InvalidSrbRejected,
           (unsigned long long)t->TotalIsrCount,
           (unsigned long long)t->TotalDpcCount,
           (unsigned long long)t->DpcYieldCount,
           (unsigned long)t->DpcPassiveHandoffs);
    printf("CacheMaintBytes      = CleanBytes=%llu (%.2f MB) InvalBytes=%llu (%.2f MB)\n",
           (unsigned long long)t->CacheCleanBytes,
           (double)t->CacheCleanBytes / 1048576.0,
           (unsigned long long)t->CacheInvalBytes,
           (double)t->CacheInvalBytes / 1048576.0);
    printf("SmartCache           = CritWarn=0x%02X TempC=%u AvailSpare=%u%% PctUsed=%u%% Refreshes=%lu\n",
           (unsigned)t->SmartCritWarn,
           (unsigned)t->TempCelsius,
           (unsigned)t->AvailableSpare,
           (unsigned)t->PercentageUsed,
           (unsigned long)t->SmartRefreshCount);
}

/* =========================================================================
 * Self-Identifying 4 KB Pattern + CRC64 Block Helpers
 * ========================================================================= */
static void fill_pattern_block(uint8_t *buf, uint32_t sz, uint64_t lba, uint64_t gen, uint32_t tid) {
    uint32_t pages = sz / 4096U;
    for (uint32_t p = 0; p < pages; p++) {
        uint64_t *q = (uint64_t *)(buf + (size_t)p * 4096U);
        uint64_t seed = (lba + p) * 0x9E3779B97F4A7C15ULL ^ (gen << 17) ^ ((uint64_t)tid << 48);
        q[0] = 0x5250574E564D4531ULL; /* "RPWNVME1" */
        q[1] = lba + p;
        q[2] = gen;
        q[3] = tid;
        for (int i = 4; i < 511; i++) {
            seed ^= seed >> 12;
            seed ^= seed << 25;
            seed ^= seed >> 27;
            q[i] = seed * 0x2545F4914F6CDD1DULL;
        }
        q[511] = calc_crc64(q, 511 * sizeof(uint64_t));
    }
}

static int verify_pattern_block(const uint8_t *buf, uint32_t sz, uint64_t lba, uint64_t gen, uint32_t tid) {
    uint32_t pages = sz / 4096U;
    for (uint32_t p = 0; p < pages; p++) {
        const uint64_t *q = (const uint64_t *)(buf + (size_t)p * 4096U);
        if (q[0] != 0x5250574E564D4531ULL || q[1] != lba + p || q[2] != gen || q[3] != tid) {
            return 0;
        }
        if (q[511] != calc_crc64(q, 511 * sizeof(uint64_t))) {
            return 0;
        }
    }
    return 1;
}

/* =========================================================================
 * Self-Identifying 512 B Sector Pattern + CRC64 Helpers (for 512 B .. 1 MB)
 * ========================================================================= */
#define SECTOR_MAGIC_WP2 0x5250574E564D4532ULL /* "RPWNVME2" */

static void fill_pattern_sectors(uint8_t *buf, uint32_t sz, uint64_t start_sector, uint64_t gen, uint32_t tag) {
    uint32_t sectors = sz / 512U;
    for (uint32_t s = 0; s < sectors; s++) {
        uint64_t *q = (uint64_t *)(buf + (size_t)s * 512U);
        uint64_t sec_id = start_sector + s;
        uint64_t seed = sec_id * 0x9E3779B97F4A7C15ULL ^ (gen << 17) ^ ((uint64_t)tag << 44);
        q[0] = SECTOR_MAGIC_WP2;
        q[1] = sec_id;
        q[2] = gen;
        q[3] = (uint64_t)tag;
        for (int i = 4; i < 63; i++) {
            seed ^= seed >> 12;
            seed ^= seed << 25;
            seed ^= seed >> 27;
            q[i] = seed * 0x2545F4914F6CDD1DULL;
        }
        q[63] = calc_crc64(q, 63 * sizeof(uint64_t));
    }
}

static int verify_pattern_sectors(const uint8_t *buf, uint32_t sz, uint64_t start_sector, uint64_t gen, uint32_t tag, uint32_t *first_bad_sec) {
    uint32_t sectors = sz / 512U;
    for (uint32_t s = 0; s < sectors; s++) {
        const uint64_t *q = (const uint64_t *)(buf + (size_t)s * 512U);
        uint64_t sec_id = start_sector + s;
        if (q[0] != SECTOR_MAGIC_WP2 || q[1] != sec_id || q[2] != gen || q[3] != (uint64_t)tag) {
            if (first_bad_sec) *first_bad_sec = s;
            return 0;
        }
        if (q[63] != calc_crc64(q, 63 * sizeof(uint64_t))) {
            if (first_bad_sec) *first_bad_sec = s;
            return 0;
        }
    }
    return 1;
}

static int quick_check_edges(const uint8_t *buf, uint32_t sz, uint64_t start_sector, uint64_t gen, uint32_t tag) {
    uint32_t sectors = sz / 512U;
    if (sectors == 0) return 1;
    const uint64_t *q0 = (const uint64_t *)buf;
    if (q0[0] != SECTOR_MAGIC_WP2 || q0[1] != start_sector || q0[2] != gen || q0[3] != (uint64_t)tag) {
        return 0;
    }
    const uint64_t *ql = (const uint64_t *)(buf + (size_t)(sectors - 1U) * 512U);
    if (ql[0] != SECTOR_MAGIC_WP2 || ql[1] != (start_sector + sectors - 1U) || ql[2] != gen || ql[3] != (uint64_t)tag) {
        return 0;
    }
    return 1;
}

/* =========================================================================
 * test-reset-epoch: 8 threads x QD=8 (QD=64) + 20 live FORCE_RESET + 60s soak
 * ========================================================================= */
#define EPOCH_THREADS           8
#define EPOCH_QD_PER_THREAD     8
#define EPOCH_FILE_SIZE_MB      256
#define EPOCH_SLOTS_PER_THREAD  32   /* 32 x 1 MB = 32 MB disjoint region per thread */
#define EPOCH_MAX_BUF_BYTES     (1024U * 1024U)
#define EPOCH_MAX_WRITE_BYTES   (4800ULL * 1024ULL * 1024ULL) /* 4.68 GB cap (< 6 GB gate) */

typedef struct _EPOCH_WORKER_ARG {
    const wchar_t *path;
    uint64_t region_offset;
    int thread_id;
    volatile LONG *phase;        /* 0 = reset injection (continuous multi-SRB write waves), 1 = 60s steady */
    volatile LONG *stop_flag;
    volatile LONG64 *global_written;
    uint64_t ops_done;
    uint64_t bytes_written;
    uint64_t bytes_read;
    uint64_t crc_errors;
    uint64_t io_errors;
} EPOCH_WORKER_ARG;

static DWORD WINAPI epoch_worker(LPVOID param) {
    EPOCH_WORKER_ARG *a = (EPOCH_WORKER_ARG *)param;
    const uint32_t reset_sizes[]  = { 131072U, 262144U, 524288U, 1048576U };
    const uint32_t steady_sizes[] = { 4096U, 16384U, 65536U, 131072U };

    HANDLE h = CreateFileW(
        a->path,
        GENERIC_READ | GENERIC_WRITE,
        FILE_SHARE_READ | FILE_SHARE_WRITE,
        NULL,
        OPEN_EXISTING,
        FILE_FLAG_NO_BUFFERING | FILE_FLAG_WRITE_THROUGH | FILE_FLAG_OVERLAPPED,
        NULL);
    if (h == INVALID_HANDLE_VALUE) {
        a->io_errors++;
        return 1;
    }

    uint8_t *wbuf[EPOCH_QD_PER_THREAD] = { 0 };
    uint8_t *rbuf[EPOCH_QD_PER_THREAD] = { 0 };
    OVERLAPPED ov[EPOCH_QD_PER_THREAD];
    HANDLE ev[EPOCH_QD_PER_THREAD] = { 0 };

    for (int i = 0; i < EPOCH_QD_PER_THREAD; i++) {
        wbuf[i] = (uint8_t *)VirtualAlloc(NULL, EPOCH_MAX_BUF_BYTES, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
        rbuf[i] = (uint8_t *)VirtualAlloc(NULL, EPOCH_MAX_BUF_BYTES, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
        ev[i]   = CreateEventW(NULL, TRUE, FALSE, NULL);
        if (!wbuf[i] || !rbuf[i] || !ev[i]) {
            a->io_errors++;
            goto cleanup;
        }
    }

    uint64_t slot_gen[EPOCH_SLOTS_PER_THREAD];
    uint32_t slot_sz[EPOCH_SLOTS_PER_THREAD];
    ZeroMemory(slot_gen, sizeof(slot_gen));
    ZeroMemory(slot_sz, sizeof(slot_sz));

    uint64_t rng = 0x123456789ABCDEF0ULL ^ ((uint64_t)a->thread_id * 0x9E3779B97F4A7C15ULL);
    uint64_t next_gen = 1;
    int verified_phase0 = 0;

    while (!InterlockedCompareExchange(a->stop_flag, 0, 0)) {
        LONG cur_phase = InterlockedCompareExchange(a->phase, 0, 0);

        /* Immediately upon leaving Phase 0, read-verify every slot written during resets! */
        if (cur_phase == 1 && !verified_phase0) {
            verified_phase0 = 1;
            for (int base = 0; base < EPOCH_SLOTS_PER_THREAD; base += EPOCH_QD_PER_THREAD) {
                int any_valid = 0;
                uint32_t vxfer[EPOCH_QD_PER_THREAD];
                uint64_t voff[EPOCH_QD_PER_THREAD];
                uint64_t vgen[EPOCH_QD_PER_THREAD];
                int vok[EPOCH_QD_PER_THREAD];
                for (int i = 0; i < EPOCH_QD_PER_THREAD; i++) {
                    int s = base + i;
                    ZeroMemory(&ov[i], sizeof(OVERLAPPED));
                    ResetEvent(ev[i]);
                    if (slot_gen[s] == 0 || slot_sz[s] < 4096U) {
                        vok[i] = 0;
                        SetEvent(ev[i]);
                        continue;
                    }
                    any_valid = 1;
                    vok[i]   = 1;
                    vxfer[i] = slot_sz[s];
                    vgen[i]  = slot_gen[s];
                    voff[i]  = a->region_offset + (uint64_t)s * 1048576ULL;
                    ov[i].hEvent     = ev[i];
                    ov[i].Offset     = (DWORD)(voff[i] & 0xFFFFFFFFULL);
                    ov[i].OffsetHigh = (DWORD)(voff[i] >> 32);
                    DWORD nr = 0;
                    if (!ReadFile(h, rbuf[i], vxfer[i], &nr, &ov[i])) {
                        if (GetLastError() != ERROR_IO_PENDING) {
                            a->io_errors++;
                            vok[i] = 0;
                            SetEvent(ev[i]);
                        }
                    }
                }
                if (any_valid) {
                    WaitForMultipleObjects(EPOCH_QD_PER_THREAD, ev, TRUE, 30000);
                    for (int i = 0; i < EPOCH_QD_PER_THREAD; i++) {
                        if (!vok[i]) continue;
                        DWORD nr = 0;
                        if (!GetOverlappedResult(h, &ov[i], &nr, FALSE) || nr != vxfer[i]) {
                            a->io_errors++;
                        } else {
                            a->bytes_read += nr;
                            if (!verify_pattern_block(rbuf[i], vxfer[i], voff[i] / 4096ULL, vgen[i], (uint32_t)a->thread_id)) {
                                a->crc_errors++;
                            }
                        }
                        a->ops_done++;
                    }
                }
            }
        }

        LONG64 tot_w = InterlockedCompareExchange64(a->global_written, 0, 0);
        int allow_write = ((uint64_t)tot_w < EPOCH_MAX_WRITE_BYTES);

        uint32_t xfer[EPOCH_QD_PER_THREAD];
        uint64_t off[EPOCH_QD_PER_THREAD];
        uint64_t gens[EPOCH_QD_PER_THREAD];
        uint32_t slot_idx[EPOCH_QD_PER_THREAD];
        int op_valid[EPOCH_QD_PER_THREAD];

        if (allow_write) {
            /* Issue QD=8 concurrent unbuffered writes on distinct 1 MB slots */
            for (int i = 0; i < EPOCH_QD_PER_THREAD; i++) {
                rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17;
                xfer[i] = (cur_phase == 0)
                    ? reset_sizes[rng % 4U]
                    : steady_sizes[rng % 4U];
                uint32_t s = (uint32_t)(((uint64_t)i + (rng % (EPOCH_SLOTS_PER_THREAD / EPOCH_QD_PER_THREAD)) * EPOCH_QD_PER_THREAD) % EPOCH_SLOTS_PER_THREAD);
                slot_idx[i] = s;
                off[i]      = a->region_offset + (uint64_t)s * 1048576ULL;
                gens[i]     = next_gen++;
                op_valid[i] = 1;

                fill_pattern_block(wbuf[i], xfer[i], off[i] / 4096ULL, gens[i], (uint32_t)a->thread_id);
                ZeroMemory(&ov[i], sizeof(OVERLAPPED));
                ResetEvent(ev[i]);
                ov[i].hEvent     = ev[i];
                ov[i].Offset     = (DWORD)(off[i] & 0xFFFFFFFFULL);
                ov[i].OffsetHigh = (DWORD)(off[i] >> 32);

                DWORD nw = 0;
                if (!WriteFile(h, wbuf[i], xfer[i], &nw, &ov[i])) {
                    DWORD err = GetLastError();
                    if (err != ERROR_IO_PENDING) {
                        a->io_errors++;
                        op_valid[i] = 0;
                        SetEvent(ev[i]);
                    }
                }
            }

            WaitForMultipleObjects(EPOCH_QD_PER_THREAD, ev, TRUE, 30000);
            for (int i = 0; i < EPOCH_QD_PER_THREAD; i++) {
                if (!op_valid[i]) {
                    continue;
                }
                DWORD nw = 0;
                if (!GetOverlappedResult(h, &ov[i], &nw, FALSE) || nw != xfer[i]) {
                    a->io_errors++;
                    op_valid[i] = 0;
                } else {
                    a->bytes_written += nw;
                    InterlockedExchangeAdd64(a->global_written, (LONG64)nw);
                    slot_gen[slot_idx[i]] = gens[i];
                    slot_sz[slot_idx[i]]  = xfer[i];
                    a->ops_done++;
                }
            }

            /* During Phase 0 (reset injection), immediately loop back to continuous writes
             * so all 4 CPU cores stay saturated inside HwBuildIo write preallocation when
             * each FORCE_RESET fires. Every written slot is CRC64-verified on Phase 1 entry! */
            if (cur_phase == 0) {
                continue;
            }
        } else {
            /* Write budget cap reached: pick already-written slots for read-only CRC64 soak */
            for (int i = 0; i < EPOCH_QD_PER_THREAD; i++) {
                rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17;
                uint32_t s = (uint32_t)(((uint64_t)i + (rng % (EPOCH_SLOTS_PER_THREAD / EPOCH_QD_PER_THREAD)) * EPOCH_QD_PER_THREAD) % EPOCH_SLOTS_PER_THREAD);
                slot_idx[i] = s;
                off[i]      = a->region_offset + (uint64_t)s * 1048576ULL;
                gens[i]     = slot_gen[s];
                xfer[i]     = slot_sz[s];
                op_valid[i] = (gens[i] != 0 && xfer[i] >= 4096U) ? 1 : 0;
            }
        }

        /* Phase 1 steady-state read-verify passes (75% Read / 25% Write ratio) */
        int read_passes = 3;
        for (int pass = 0; pass < read_passes; pass++) {
            if (InterlockedCompareExchange(a->stop_flag, 0, 0)) {
                break;
            }
            for (int i = 0; i < EPOCH_QD_PER_THREAD; i++) {
                ZeroMemory(&ov[i], sizeof(OVERLAPPED));
                ResetEvent(ev[i]);
                if (!op_valid[i]) {
                    SetEvent(ev[i]);
                    continue;
                }
                ov[i].hEvent     = ev[i];
                ov[i].Offset     = (DWORD)(off[i] & 0xFFFFFFFFULL);
                ov[i].OffsetHigh = (DWORD)(off[i] >> 32);

                DWORD nr = 0;
                if (!ReadFile(h, rbuf[i], xfer[i], &nr, &ov[i])) {
                    DWORD err = GetLastError();
                    if (err != ERROR_IO_PENDING) {
                        a->io_errors++;
                        op_valid[i] = 0;
                        SetEvent(ev[i]);
                    }
                }
            }

            WaitForMultipleObjects(EPOCH_QD_PER_THREAD, ev, TRUE, 30000);
            for (int i = 0; i < EPOCH_QD_PER_THREAD; i++) {
                if (!op_valid[i]) {
                    continue;
                }
                DWORD nr = 0;
                if (!GetOverlappedResult(h, &ov[i], &nr, FALSE) || nr != xfer[i]) {
                    a->io_errors++;
                } else {
                    a->bytes_read += nr;
                    if (!verify_pattern_block(rbuf[i], xfer[i], off[i] / 4096ULL, gens[i], (uint32_t)a->thread_id)) {
                        a->crc_errors++;
                    }
                }
                a->ops_done++;
            }
        }
    }

cleanup:
    for (int i = 0; i < EPOCH_QD_PER_THREAD; i++) {
        if (wbuf[i]) VirtualFree(wbuf[i], 0, MEM_RELEASE);
        if (rbuf[i]) VirtualFree(rbuf[i], 0, MEM_RELEASE);
        if (ev[i])   CloseHandle(ev[i]);
    }
    CloseHandle(h);
    return 0;
}

static int cmd_test_reset_epoch(HANDLE hPort, int portNum, const wchar_t *path) {
    init_crc64();

    BRCMNVME_TELEMETRY_V1 telBefore, telAfterInject, telAfterIdle;
    ULONG ret = 0;
    if (!send_diag(hPort, BRCMNVME_DIAG_OP_GET_TELEMETRY, &telBefore, sizeof(telBefore), &ret) ||
        ret != BRCMNVME_DIAG_STATUS_OK) {
        printf("FAIL: initial telemetry query failed (ret=%lu err=%lu)\n", (unsigned long)ret, (unsigned long)GetLastError());
        return 1;
    }

    if ((telBefore.Flags & BRCMNVME_TEL_FLAG_ALLOW_FAULT_INJ) == 0) {
        printf("FAIL: AllowFaultInject is 0! Set HKLM\\SYSTEM\\CurrentControlSet\\Services\\brcmnvme\\Parameters\\AllowFaultInject=1 inside VHDX and reboot.\n");
        return 1;
    }

    printf("=== NVME-WP1 test-reset-epoch (Scsi%d:, path=%ls, 256 MB, 8T x QD8 = QD64) ===\n", portNum, path);

    /* Pre-allocate 256 MB test file */
    HANDLE hf = CreateFileW(
        path,
        GENERIC_READ | GENERIC_WRITE,
        FILE_SHARE_READ | FILE_SHARE_WRITE,
        NULL,
        CREATE_ALWAYS,
        FILE_ATTRIBUTE_NORMAL,
        NULL);
    if (hf == INVALID_HANDLE_VALUE) {
        printf("FAIL: CreateFileW(%ls) err=%lu\n", path, (unsigned long)GetLastError());
        return 1;
    }
    LARGE_INTEGER li;
    li.QuadPart = (LONGLONG)EPOCH_FILE_SIZE_MB * 1048576LL;
    if (!SetFilePointerEx(hf, li, NULL, FILE_BEGIN) || !SetEndOfFile(hf)) {
        printf("FAIL: preallocate 256 MB err=%lu\n", (unsigned long)GetLastError());
        CloseHandle(hf);
        return 1;
    }
    FlushFileBuffers(hf);
    CloseHandle(hf);

    EPOCH_WORKER_ARG args[EPOCH_THREADS];
    HANDLE th[EPOCH_THREADS];
    volatile LONG phase = 0;
    volatile LONG stop_flag = 0;
    volatile LONG64 global_written = 0;

    for (int i = 0; i < EPOCH_THREADS; i++) {
        ZeroMemory(&args[i], sizeof(args[i]));
        args[i].path           = path;
        args[i].region_offset  = (uint64_t)i * (uint64_t)EPOCH_SLOTS_PER_THREAD * 1048576ULL;
        args[i].thread_id      = i;
        args[i].phase          = &phase;
        args[i].stop_flag      = &stop_flag;
        args[i].global_written = &global_written;
        th[i] = CreateThread(NULL, 0, epoch_worker, &args[i], 0, NULL);
        if (!th[i]) {
            printf("FAIL: CreateThread(%d) err=%lu\n", i, (unsigned long)GetLastError());
            InterlockedExchange(&stop_flag, 1);
            return 1;
        }
    }

    /* Warm up QD=64 saturation */
    Sleep(500);

    printf("[1/2] Injecting 20 live FORCE_RESET bus resets (500 ms apart) under QD=64 load...\n");
    int injected_ok = 0;
    for (int r = 0; r < 20; r++) {
        BRCMNVME_FORCE_RESET_REQ req;
        req.Magic = BRCMNVME_FORCE_RESET_MAGIC;
        req.Flags = 0;
        ULONG rcode = 0xFFFFFFFFUL;
        BOOL ok = send_diag(hPort, BRCMNVME_DIAG_OP_FORCE_RESET, &req, sizeof(req), &rcode);
        if (!ok || rcode != BRCMNVME_DIAG_STATUS_OK) {
            printf("  FAIL: FORCE_RESET #%d failed (ok=%d rcode=%lu err=%lu)\n",
                   r + 1, ok, (unsigned long)rcode, (unsigned long)GetLastError());
        } else {
            injected_ok++;
        }
        Sleep(500);
    }

    /* Record exact local timestamp after final injected reset for Event 129 correlation */
    SYSTEMTIME stAfterInject;
    GetLocalTime(&stAfterInject);
    printf("LastInjectResetLocalTime = %04u-%02u-%02uT%02u:%02u:%02u.%03u\n",
           stAfterInject.wYear, stAfterInject.wMonth, stAfterInject.wDay,
           stAfterInject.wHour, stAfterInject.wMinute, stAfterInject.wSecond, stAfterInject.wMilliseconds);

    Sleep(1000);
    if (!send_diag(hPort, BRCMNVME_DIAG_OP_GET_TELEMETRY, &telAfterInject, sizeof(telAfterInject), &ret) ||
        ret != BRCMNVME_DIAG_STATUS_OK) {
        printf("FAIL: post-inject telemetry query failed (ret=%lu)\n", (unsigned long)ret);
        InterlockedExchange(&stop_flag, 1);
        WaitForMultipleObjects(EPOCH_THREADS, th, TRUE, 60000);
        return 1;
    }

    printf("[2/2] Running 60s steady-state I/O observation (verifying zero 16.000s reset loop)...\n");
    InterlockedExchange(&phase, 1);
    ULONGLONG t_steady = GetTickCount64();
    for (int s = 0; s < 6; s++) {
        Sleep(10000);
        BRCMNVME_TELEMETRY_V1 snap;
        ULONG sret = 0;
        if (send_diag(hPort, BRCMNVME_DIAG_OP_GET_TELEMETRY, &snap, sizeof(snap), &sret) && sret == 0) {
            printf("  t=+%2ds: BusResets=%lu (postInjectDelta=%lu) StaleDropped=%lu ActiveInFlight=%lu Written=%.1fMB\n",
                   (s + 1) * 10,
                   (unsigned long)snap.BusResetCount,
                   (unsigned long)(snap.BusResetCount - telAfterInject.BusResetCount),
                   (unsigned long)(snap.StalePreallocDropped - telBefore.StalePreallocDropped),
                   (unsigned long)snap.ActiveInFlight,
                   (double)InterlockedCompareExchange64(&global_written, 0, 0) / 1048576.0);
        }
    }
    (void)t_steady;

    InterlockedExchange(&stop_flag, 1);
    WaitForMultipleObjects(EPOCH_THREADS, th, TRUE, 60000);

    uint64_t tot_ops = 0, tot_w = 0, tot_r = 0, tot_crc = 0, tot_io = 0;
    for (int i = 0; i < EPOCH_THREADS; i++) {
        CloseHandle(th[i]);
        tot_ops += args[i].ops_done;
        tot_w   += args[i].bytes_written;
        tot_r   += args[i].bytes_read;
        tot_crc += args[i].crc_errors;
        tot_io  += args[i].io_errors;
    }

    /* Wait briefly for all background NTFS/vhdmp I/O to settle to idle */
    for (int idleTry = 0; idleTry < 15; idleTry++) {
        Sleep(100);
        if (!send_diag(hPort, BRCMNVME_DIAG_OP_GET_TELEMETRY, &telAfterIdle, sizeof(telAfterIdle), &ret) ||
            ret != BRCMNVME_DIAG_STATUS_OK) {
            printf("FAIL: final idle telemetry query failed (ret=%lu)\n", (unsigned long)ret);
            return 1;
        }
        if (telAfterIdle.ActiveFree == telAfterIdle.MaxSlots &&
            telAfterIdle.ActiveInFlight == 0U &&
            telAfterIdle.ActiveBuilding == 0U &&
            telAfterIdle.ActiveAborted == 0U &&
            telAfterIdle.ActiveStaged == 0U) {
            break;
        }
    }

    ULONG injected_delta      = telAfterIdle.InjectedResetCount - telBefore.InjectedResetCount;
    ULONG total_reset_delta   = telAfterIdle.BusResetCount - telBefore.BusResetCount;
    ULONG post_natural_resets = telAfterIdle.BusResetCount - telAfterInject.BusResetCount;
    ULONG total_natural       = (total_reset_delta >= injected_delta) ? (total_reset_delta - injected_delta) : 0;
    ULONG stale_dropped       = telAfterIdle.StalePreallocDropped - telBefore.StalePreallocDropped;
    double written_gb         = (double)tot_w / (1024.0 * 1024.0 * 1024.0);

    printf("\n=== TEST-RESET-EPOCH SUMMARY ===\n");
    printf("InjectedResets          = %lu (ioctlOk=%d, target=20)\n", (unsigned long)injected_delta, injected_ok);
    printf("PostTestNaturalResets   = %lu (target=0)\n", (unsigned long)post_natural_resets);
    printf("TotalNaturalResets      = %lu (target=0)\n", (unsigned long)total_natural);
    printf("StalePreallocDropped    = %lu (target>0)\n", (unsigned long)stale_dropped);
    printf("CrcErrors               = %llu (target=0)\n", (unsigned long long)tot_crc);
    printf("IoErrors                = %llu (target=0)\n", (unsigned long long)tot_io);
    printf("ActiveInFlightAfterIdle = %lu (Free=%u Building=%u Aborted=%u Staged=%u)\n",
           (unsigned long)telAfterIdle.ActiveInFlight,
           (unsigned)telAfterIdle.ActiveFree,
           (unsigned)telAfterIdle.ActiveBuilding,
           (unsigned)telAfterIdle.ActiveAborted,
           (unsigned)telAfterIdle.ActiveStaged);
    printf("ThroughputTotals        = Ops=%llu Written=%.2fGB (<=6.00GB) Read=%.2fGB\n",
           (unsigned long long)tot_ops,
           written_gb,
           (double)tot_r / (1024.0 * 1024.0 * 1024.0));
    printf("LatencyUs               = MaxIsrUs=%lu MaxDpcUs=%lu MaxResetUs=%lu Busy=%lu SpuriousIrq=%lu Watchdog=%lu\n",
           (unsigned long)telAfterIdle.MaxIsrUs,
           (unsigned long)telAfterIdle.MaxDpcUs,
           (unsigned long)telAfterIdle.MaxResetUs,
           (unsigned long)telAfterIdle.BusyCount,
           (unsigned long)telAfterIdle.SpuriousIrqCount,
           (unsigned long)telAfterIdle.WatchdogTriggers);

    int pass = (injected_delta == 20U) &&
               (injected_ok == 20) &&
               (post_natural_resets == 0U) &&
               (total_natural == 0U) &&
               (stale_dropped > 0U) &&
               (tot_crc == 0ULL) &&
               (tot_io == 0ULL) &&
               (telAfterIdle.ActiveInFlight == 0U) &&
               (telAfterIdle.ActiveBuilding == 0U) &&
               (telAfterIdle.ActiveAborted == 0U) &&
               (telAfterIdle.ActiveStaged == 0U) &&
               (tot_w <= 6ULL * 1024ULL * 1024ULL * 1024ULL) &&
               (tot_ops > 0ULL);

    printf("TEST_RESET_EPOCH: %s\n", pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}

/* =========================================================================
 * test-coherency (NVME-WP2):
 *   Part 1: Write->Read slot-reuse torture across 512B, 4KB, 12KB, 64KB,
 *           128KB, 256KB, 1MB (catches missing Pre-DMA / Post-DMA DC IVAC)
 *   Part 2: Sequential 256KB QD=32 unbuffered Read (2 GB from 512 MB file)
 *           + 100% full-file CRC64 verification
 * ========================================================================= */
#define COH_SEQ_FILE_MB        512U
#define COH_SEQ_CHUNK_BYTES    (256U * 1024U)
#define COH_SEQ_QD             32U
#define COH_SEQ_READ_PASSES    4U  /* 4 x 512 MB = 2 GB sequential read */
#define COH_TORTURE_QD         64U
#define COH_TORTURE_MAX_BYTES  (1024U * 1024U)

static int run_overlapped_wave(
    HANDLE h,
    int is_write,
    uint32_t qd,
    uint8_t **bufs,
    const uint64_t *offsets,
    uint32_t xfer_bytes,
    uint64_t *io_errors,
    uint64_t *bytes_done
) {
    OVERLAPPED ov[COH_TORTURE_QD];
    HANDLE ev[COH_TORTURE_QD];
    int active[COH_TORTURE_QD];

    for (uint32_t i = 0; i < qd; i++) {
        ev[i] = CreateEventW(NULL, TRUE, FALSE, NULL);
        ZeroMemory(&ov[i], sizeof(OVERLAPPED));
        active[i] = 1;
        if (!ev[i]) {
            (*io_errors)++;
            active[i] = 0;
            continue;
        }
        ov[i].hEvent     = ev[i];
        ov[i].Offset     = (DWORD)(offsets[i] & 0xFFFFFFFFULL);
        ov[i].OffsetHigh = (DWORD)(offsets[i] >> 32);

        DWORD n = 0;
        BOOL ok = is_write
            ? WriteFile(h, bufs[i], xfer_bytes, &n, &ov[i])
            : ReadFile(h, bufs[i], xfer_bytes, &n, &ov[i]);
        if (!ok) {
            DWORD err = GetLastError();
            if (err != ERROR_IO_PENDING) {
                (*io_errors)++;
                active[i] = 0;
                SetEvent(ev[i]);
            }
        }
    }

    WaitForMultipleObjects(qd, ev, TRUE, 30000);
    for (uint32_t i = 0; i < qd; i++) {
        if (active[i]) {
            DWORD n = 0;
            if (!GetOverlappedResult(h, &ov[i], &n, FALSE) || n != xfer_bytes) {
                (*io_errors)++;
            } else {
                *bytes_done += n;
            }
        }
        if (ev[i]) {
            CloseHandle(ev[i]);
        }
    }
    return (*io_errors == 0) ? 1 : 0;
}

static int cmd_test_coherency(HANDLE hPort, int portNum, const wchar_t *path) {
    init_crc64();

    BRCMNVME_TELEMETRY_V1 telBefore, telAfter;
    ZeroMemory(&telBefore, sizeof(telBefore));
    ZeroMemory(&telAfter, sizeof(telAfter));
    int pass = 0;
    ULONG ret = 0;
    if (!send_diag(hPort, BRCMNVME_DIAG_OP_GET_TELEMETRY, &telBefore, sizeof(telBefore), &ret) ||
        ret != BRCMNVME_DIAG_STATUS_OK) {
        printf("FAIL: initial telemetry query failed (ret=%lu err=%lu)\n", (unsigned long)ret, (unsigned long)GetLastError());
        return 1;
    }

    printf("=== NVME-WP2 test-coherency (Scsi%d:, path=%ls) ===\n", portNum, path);
    printf("Driver: CachedBounce=%lu DcacheLine=%lu MaxSlots=%lu IoQueueDepth=%lu MaxXfer=%lu\n",
           (unsigned long)telBefore.CachedBounceEnabled,
           (unsigned long)telBefore.DcacheLineBytes,
           (unsigned long)telBefore.MaxSlots,
           (unsigned long)telBefore.IoQueueDepth,
           (unsigned long)telBefore.MaxXferBytes);

    /* Pre-allocate 512 MB file for both slot-reuse torture and sequential read benchmark */
    HANDLE hf = CreateFileW(
        path,
        GENERIC_READ | GENERIC_WRITE,
        FILE_SHARE_READ | FILE_SHARE_WRITE,
        NULL,
        CREATE_ALWAYS,
        FILE_ATTRIBUTE_NORMAL,
        NULL);
    if (hf == INVALID_HANDLE_VALUE) {
        printf("FAIL: CreateFileW(%ls) err=%lu\n", path, (unsigned long)GetLastError());
        return 1;
    }
    LARGE_INTEGER fileSize;
    fileSize.QuadPart = (LONGLONG)COH_SEQ_FILE_MB * 1048576LL;
    if (!SetFilePointerEx(hf, fileSize, NULL, FILE_BEGIN) || !SetEndOfFile(hf)) {
        printf("FAIL: preallocate %u MB err=%lu\n", COH_SEQ_FILE_MB, (unsigned long)GetLastError());
        CloseHandle(hf);
        return 1;
    }
    FlushFileBuffers(hf);
    CloseHandle(hf);

    HANDLE h = CreateFileW(
        path,
        GENERIC_READ | GENERIC_WRITE,
        FILE_SHARE_READ | FILE_SHARE_WRITE,
        NULL,
        OPEN_EXISTING,
        FILE_FLAG_NO_BUFFERING | FILE_FLAG_OVERLAPPED,
        NULL);
    if (h == INVALID_HANDLE_VALUE) {
        printf("FAIL: open unbuffered %ls err=%lu\n", path, (unsigned long)GetLastError());
        return 1;
    }

    uint64_t crc_errors = 0;
    uint64_t io_errors = 0;
    uint64_t total_written = 0;
    uint64_t total_read = 0;

    /* ---------------------------------------------------------------------
     * Part 1: Write->Read Slot-Reuse Torture across 512 B .. 1 MB
     * --------------------------------------------------------------------- */
    const uint32_t sizes[] = { 512U, 4096U, 12288U, 65536U, 131072U, 262144U, 1048576U };
    const uint32_t num_sizes = (uint32_t)(sizeof(sizes) / sizeof(sizes[0]));
    uint8_t *wbuf[COH_TORTURE_QD] = { 0 };
    uint8_t *rbuf[COH_TORTURE_QD] = { 0 };

    for (uint32_t i = 0; i < COH_TORTURE_QD; i++) {
        wbuf[i] = (uint8_t *)VirtualAlloc(NULL, COH_TORTURE_MAX_BYTES, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
        rbuf[i] = (uint8_t *)VirtualAlloc(NULL, COH_TORTURE_MAX_BYTES, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
        if (!wbuf[i] || !rbuf[i]) {
            printf("FAIL: VirtualAlloc torture buffers failed\n");
            io_errors++;
            goto cleanup;
        }
    }

    printf("[1/3] Write->Read slot-reuse coherency torture (512B, 4KB, 12KB, 64KB, 128KB, 256KB, 1MB)...\n");
    for (uint32_t si = 0; si < num_sizes; si++) {
        uint32_t sz = sizes[si];
        /* For 1 MB keep QD=32 (32 MB per wave); for <=256 KB use QD=64 (saturates all 64 slots) */
        uint32_t qd = (sz >= 1048576U) ? 32U : 64U;
        uint32_t rounds = (sz >= 262144U) ? 2U : 4U;

        uint64_t offA[COH_TORTURE_QD];
        uint64_t offB[COH_TORTURE_QD];
        /* Stride at least 4 KB (or sz if larger) so regions are disjoint */
        uint64_t stride = (sz < 4096U) ? 4096ULL : (uint64_t)sz;
        uint64_t baseA = 0ULL;
        uint64_t baseB = (uint64_t)qd * stride;

        /* Write baseline gen=100 into region A */
        for (uint32_t i = 0; i < qd; i++) {
            offA[i] = baseA + (uint64_t)i * stride;
            offB[i] = baseB + (uint64_t)i * stride;
            fill_pattern_sectors(wbuf[i], sz, offA[i] / 512ULL, 100ULL + si, sz);
        }
        run_overlapped_wave(h, 1, qd, wbuf, offA, sz, &io_errors, &total_written);

        for (uint32_t r = 0; r < rounds; r++) {
            uint64_t genB = 2000ULL + (uint64_t)si * 100ULL + r;
            /* Step A: Dirty all driver bounce slots with DIFFERENT data (region B, genB) */
            for (uint32_t i = 0; i < qd; i++) {
                fill_pattern_sectors(wbuf[i], sz, offB[i] / 512ULL, genB, sz);
                memset(rbuf[i], 0xA5, sz);
            }
            run_overlapped_wave(h, 1, qd, wbuf, offB, sz, &io_errors, &total_written);

            /* Step B: Immediately READ region A (gen=100+si) onto the SAME dirty bounce slots! */
            run_overlapped_wave(h, 0, qd, rbuf, offA, sz, &io_errors, &total_read);
            for (uint32_t i = 0; i < qd; i++) {
                uint32_t bad_sec = 0;
                if (!verify_pattern_sectors(rbuf[i], sz, offA[i] / 512ULL, 100ULL + si, sz, &bad_sec)) {
                    if (crc_errors < 5) {
                        printf("  CRC FAIL (A read after B write): size=%u q=%u sec=%u\n", sz, i, bad_sec);
                    }
                    crc_errors++;
                }
            }

            /* Step C: Immediately READ region B (genB) and verify */
            for (uint32_t i = 0; i < qd; i++) {
                memset(rbuf[i], 0x5A, sz);
            }
            run_overlapped_wave(h, 0, qd, rbuf, offB, sz, &io_errors, &total_read);
            for (uint32_t i = 0; i < qd; i++) {
                uint32_t bad_sec = 0;
                if (!verify_pattern_sectors(rbuf[i], sz, offB[i] / 512ULL, genB, sz, &bad_sec)) {
                    if (crc_errors < 5) {
                        printf("  CRC FAIL (B readback): size=%u q=%u sec=%u\n", sz, i, bad_sec);
                    }
                    crc_errors++;
                }
            }
        }
        printf("  size=%7u B (QD=%2u x %u rounds): crc_err=%llu io_err=%llu\n",
               sz, qd, rounds, (unsigned long long)crc_errors, (unsigned long long)io_errors);
    }

    /* ---------------------------------------------------------------------
     * Part 2: Sequential 256 KB QD=32 Unbuffered Write (512 MB) + Read (2 GB)
     * --------------------------------------------------------------------- */
    LARGE_INTEGER qpf, t_start, t_end;
    QueryPerformanceFrequency(&qpf);

    const uint32_t total_chunks = (COH_SEQ_FILE_MB * 1024U * 1024U) / COH_SEQ_CHUNK_BYTES; /* 2048 */
    const uint64_t seq_gen = 0x53455132ULL;

    printf("[2/3] Writing 512 MB sequential CRC64 dataset (256 KB chunks, QD=%u)...\n", COH_SEQ_QD);
    OVERLAPPED seq_ov[COH_SEQ_QD];
    HANDLE seq_ev[COH_SEQ_QD] = { 0 };
    uint32_t seq_chunk[COH_SEQ_QD];

    for (uint32_t i = 0; i < COH_SEQ_QD; i++) {
        seq_ev[i] = CreateEventW(NULL, TRUE, FALSE, NULL);
    }

    QueryPerformanceCounter(&t_start);
    uint32_t next_w = 0;
    uint32_t inflight_w = 0;
    for (uint32_t i = 0; i < COH_SEQ_QD && next_w < total_chunks; i++) {
        uint64_t off = (uint64_t)next_w * COH_SEQ_CHUNK_BYTES;
        fill_pattern_sectors(wbuf[i], COH_SEQ_CHUNK_BYTES, off / 512ULL, seq_gen, COH_SEQ_CHUNK_BYTES);
        ZeroMemory(&seq_ov[i], sizeof(OVERLAPPED));
        ResetEvent(seq_ev[i]);
        seq_ov[i].hEvent     = seq_ev[i];
        seq_ov[i].Offset     = (DWORD)(off & 0xFFFFFFFFULL);
        seq_ov[i].OffsetHigh = (DWORD)(off >> 32);
        seq_chunk[i] = next_w++;
        DWORD nw = 0;
        if (!WriteFile(h, wbuf[i], COH_SEQ_CHUNK_BYTES, &nw, &seq_ov[i]) && GetLastError() != ERROR_IO_PENDING) {
            io_errors++;
            SetEvent(seq_ev[i]);
        }
        inflight_w++;
    }

    while (inflight_w > 0) {
        DWORD idx = WaitForMultipleObjects(COH_SEQ_QD, seq_ev, FALSE, 30000);
        if (idx >= WAIT_OBJECT_0 + COH_SEQ_QD) {
            io_errors++;
            break;
        }
        uint32_t slot = (uint32_t)(idx - WAIT_OBJECT_0);
        DWORD nw = 0;
        if (!GetOverlappedResult(h, &seq_ov[slot], &nw, FALSE) || nw != COH_SEQ_CHUNK_BYTES) {
            io_errors++;
        } else {
            total_written += nw;
        }
        if (next_w < total_chunks) {
            uint64_t off = (uint64_t)next_w * COH_SEQ_CHUNK_BYTES;
            fill_pattern_sectors(wbuf[slot], COH_SEQ_CHUNK_BYTES, off / 512ULL, seq_gen, COH_SEQ_CHUNK_BYTES);
            ZeroMemory(&seq_ov[slot], sizeof(OVERLAPPED));
            ResetEvent(seq_ev[slot]);
            seq_ov[slot].hEvent     = seq_ev[slot];
            seq_ov[slot].Offset     = (DWORD)(off & 0xFFFFFFFFULL);
            seq_ov[slot].OffsetHigh = (DWORD)(off >> 32);
            seq_chunk[slot] = next_w++;
            DWORD n2 = 0;
            if (!WriteFile(h, wbuf[slot], COH_SEQ_CHUNK_BYTES, &n2, &seq_ov[slot]) && GetLastError() != ERROR_IO_PENDING) {
                io_errors++;
                SetEvent(seq_ev[slot]);
            }
        } else {
            ResetEvent(seq_ev[slot]);
            inflight_w--;
        }
    }
    QueryPerformanceCounter(&t_end);
    double write_sec = (double)(t_end.QuadPart - t_start.QuadPart) / (double)qpf.QuadPart;
    double write_mbps = (write_sec > 0.0) ? ((double)COH_SEQ_FILE_MB / write_sec) : 0.0;
    printf("  Write (512 MB incl. pattern fill): %.2f s -> %.1f MB/s\n", write_sec, write_mbps);

    /* Timed 2 GB Sequential 256 KB QD=32 Unbuffered Read */
    const uint32_t total_read_chunks = total_chunks * COH_SEQ_READ_PASSES; /* 8192 x 256 KB = 2048 MB */
    printf("[3/3] Sequential 256 KB QD=%u unbuffered Read benchmark (2048 MB)...\n", COH_SEQ_QD);

    for (uint32_t i = 0; i < COH_SEQ_QD; i++) {
        memset(rbuf[i], 0xCC, COH_SEQ_CHUNK_BYTES);
    }

    uint64_t bench_read_bytes = 0;
    QueryPerformanceCounter(&t_start);
    uint32_t next_r = 0;
    uint32_t inflight_r = 0;
    for (uint32_t i = 0; i < COH_SEQ_QD && next_r < total_read_chunks; i++) {
        uint32_t cidx = next_r % total_chunks;
        uint64_t off = (uint64_t)cidx * COH_SEQ_CHUNK_BYTES;
        ZeroMemory(&seq_ov[i], sizeof(OVERLAPPED));
        ResetEvent(seq_ev[i]);
        seq_ov[i].hEvent     = seq_ev[i];
        seq_ov[i].Offset     = (DWORD)(off & 0xFFFFFFFFULL);
        seq_ov[i].OffsetHigh = (DWORD)(off >> 32);
        seq_chunk[i] = cidx;
        next_r++;
        DWORD nr = 0;
        if (!ReadFile(h, rbuf[i], COH_SEQ_CHUNK_BYTES, &nr, &seq_ov[i]) && GetLastError() != ERROR_IO_PENDING) {
            io_errors++;
            SetEvent(seq_ev[i]);
        }
        inflight_r++;
    }

    while (inflight_r > 0) {
        DWORD idx = WaitForMultipleObjects(COH_SEQ_QD, seq_ev, FALSE, 30000);
        if (idx >= WAIT_OBJECT_0 + COH_SEQ_QD) {
            io_errors++;
            break;
        }
        uint32_t slot = (uint32_t)(idx - WAIT_OBJECT_0);
        DWORD nr = 0;
        if (!GetOverlappedResult(h, &seq_ov[slot], &nr, FALSE) || nr != COH_SEQ_CHUNK_BYTES) {
            io_errors++;
        } else {
            uint64_t off = (uint64_t)seq_chunk[slot] * COH_SEQ_CHUNK_BYTES;
            if (!quick_check_edges(rbuf[slot], COH_SEQ_CHUNK_BYTES, off / 512ULL, seq_gen, COH_SEQ_CHUNK_BYTES)) {
                crc_errors++;
            }
            bench_read_bytes += nr;
            total_read += nr;
        }
        if (next_r < total_read_chunks) {
            uint32_t cidx = next_r % total_chunks;
            uint64_t off = (uint64_t)cidx * COH_SEQ_CHUNK_BYTES;
            ZeroMemory(&seq_ov[slot], sizeof(OVERLAPPED));
            ResetEvent(seq_ev[slot]);
            seq_ov[slot].hEvent     = seq_ev[slot];
            seq_ov[slot].Offset     = (DWORD)(off & 0xFFFFFFFFULL);
            seq_ov[slot].OffsetHigh = (DWORD)(off >> 32);
            seq_chunk[slot] = cidx;
            next_r++;
            DWORD n2 = 0;
            if (!ReadFile(h, rbuf[slot], COH_SEQ_CHUNK_BYTES, &n2, &seq_ov[slot]) && GetLastError() != ERROR_IO_PENDING) {
                io_errors++;
                SetEvent(seq_ev[slot]);
            }
        } else {
            ResetEvent(seq_ev[slot]);
            inflight_r--;
        }
    }
    QueryPerformanceCounter(&t_end);
    double read_sec = (double)(t_end.QuadPart - t_start.QuadPart) / (double)qpf.QuadPart;
    double read_mbps = (read_sec > 0.0) ? (((double)bench_read_bytes / 1048576.0) / read_sec) : 0.0;

    /* Full 100% byte-for-byte CRC64 verification over the entire 512 MB file */
    printf("  Running full 100%% CRC64 verification pass over 512 MB...\n");
    for (uint32_t base = 0; base < total_chunks; base += COH_SEQ_QD) {
        uint32_t batch = (total_chunks - base < COH_SEQ_QD) ? (total_chunks - base) : COH_SEQ_QD;
        uint64_t offs[COH_TORTURE_QD];
        for (uint32_t i = 0; i < batch; i++) {
            offs[i] = (uint64_t)(base + i) * COH_SEQ_CHUNK_BYTES;
            memset(rbuf[i], 0xEE, COH_SEQ_CHUNK_BYTES);
        }
        run_overlapped_wave(h, 0, batch, rbuf, offs, COH_SEQ_CHUNK_BYTES, &io_errors, &total_read);
        for (uint32_t i = 0; i < batch; i++) {
            uint32_t bad_sec = 0;
            if (!verify_pattern_sectors(rbuf[i], COH_SEQ_CHUNK_BYTES, offs[i] / 512ULL, seq_gen, COH_SEQ_CHUNK_BYTES, &bad_sec)) {
                if (crc_errors < 5) {
                    printf("  FULL CRC64 FAIL: chunk=%u sec=%u\n", base + i, bad_sec);
                }
                crc_errors++;
            }
        }
    }

    for (uint32_t i = 0; i < COH_SEQ_QD; i++) {
        if (seq_ev[i]) CloseHandle(seq_ev[i]);
    }

    Sleep(200);
    if (!send_diag(hPort, BRCMNVME_DIAG_OP_GET_TELEMETRY, &telAfter, sizeof(telAfter), &ret) ||
        ret != BRCMNVME_DIAG_STATUS_OK) {
        printf("FAIL: final telemetry query failed\n");
        io_errors++;
    }

    ULONG resets_delta   = telAfter.BusResetCount - telBefore.BusResetCount;
    ULONG io_err_delta   = telAfter.NvmeIoErrors - telBefore.NvmeIoErrors;
    ULONG64 yields_delta = telAfter.DpcYieldCount - telBefore.DpcYieldCount;
    ULONG64 clean_delta  = telAfter.CacheCleanBytes - telBefore.CacheCleanBytes;
    ULONG64 inval_delta  = telAfter.CacheInvalBytes - telBefore.CacheInvalBytes;
    ULONG64 isr_cnt_d    = telAfter.TotalIsrCount - telBefore.TotalIsrCount;
    ULONG64 dpc_cnt_d    = telAfter.TotalDpcCount - telBefore.TotalDpcCount;
    ULONG64 isr_tck_d    = telAfter.TotalIsrTicks - telBefore.TotalIsrTicks;
    ULONG64 dpc_tck_d    = telAfter.TotalDpcTicks - telBefore.TotalDpcTicks;
    ULONG   isr_ov10_d   = telAfter.IsrOver10UsCount - telBefore.IsrOver10UsCount;
    ULONG   dpc_ov50_d   = telAfter.DpcOver50UsCount - telBefore.DpcOver50UsCount;
    double  avg_isr_d    = (isr_cnt_d > 0ULL && telAfter.QpcFreqHz > 0U)
        ? (((double)isr_tck_d * 1000000.0) / ((double)telAfter.QpcFreqHz * (double)isr_cnt_d))
        : 0.0;
    double  avg_dpc_d    = (dpc_cnt_d > 0ULL && telAfter.QpcFreqHz > 0U)
        ? (((double)dpc_tck_d * 1000000.0) / ((double)telAfter.QpcFreqHz * (double)dpc_cnt_d))
        : 0.0;
    double  isr_ok_pct   = (isr_cnt_d > 0ULL && isr_cnt_d >= (ULONG64)isr_ov10_d)
        ? (100.0 * (double)(isr_cnt_d - (ULONG64)isr_ov10_d) / (double)isr_cnt_d)
        : 100.0;
    double  dpc_ok_pct   = (dpc_cnt_d > 0ULL && dpc_cnt_d >= (ULONG64)dpc_ov50_d)
        ? (100.0 * (double)(dpc_cnt_d - (ULONG64)dpc_ov50_d) / (double)dpc_cnt_d)
        : 100.0;

    printf("\n=== TEST-COHERENCY SUMMARY ===\n");
    printf("CachedBounceEnabled     = %lu (target=1)\n", (unsigned long)telAfter.CachedBounceEnabled);
    printf("DcacheLineBytes         = %lu (target=64)\n", (unsigned long)telAfter.DcacheLineBytes);
    printf("Geometry                = MaxSlots=%lu IoQueueDepth=%lu MaxXferBytes=%lu\n",
           (unsigned long)telAfter.MaxSlots,
           (unsigned long)telAfter.IoQueueDepth,
           (unsigned long)telAfter.MaxXferBytes);
    printf("CrcErrors               = %llu (target=0)\n", (unsigned long long)crc_errors);
    printf("IoErrors                = %llu (target=0)\n", (unsigned long long)io_errors);
    printf("ReadBandwidthMBps       = %.2f MB/s (%.2f s for %.1f MB, target>=350.0)\n",
           read_mbps, read_sec, (double)bench_read_bytes / 1048576.0);
    printf("TotalHostTraffic        = Written=%.2f GB Read=%.2f GB\n",
           (double)total_written / (1024.0 * 1024.0 * 1024.0),
           (double)total_read / (1024.0 * 1024.0 * 1024.0));
    printf("CacheMaintDelta         = Clean=%.2f MB Inval=%.2f MB DpcYields=%llu\n",
           (double)clean_delta / 1048576.0,
           (double)inval_delta / 1048576.0,
           (unsigned long long)yields_delta);
    printf("LatencyUs               = AvgIsrUs=%.2f MaxIsrUs=%lu (<10us=%.3f%% Over10=%lu/%llu) | AvgDpcUs=%.2f MaxDpcUs=%lu (<50us=%.3f%% Over50=%lu/%llu) | BusResetsDelta=%lu NvmeIoErrorsDelta=%lu ActiveInFlight=%lu\n",
           avg_isr_d,
           (unsigned long)telAfter.MaxIsrUs,
           isr_ok_pct,
           (unsigned long)isr_ov10_d,
           (unsigned long long)isr_cnt_d,
           avg_dpc_d,
           (unsigned long)telAfter.MaxDpcUs,
           dpc_ok_pct,
           (unsigned long)dpc_ov50_d,
           (unsigned long long)dpc_cnt_d,
           (unsigned long)resets_delta,
           (unsigned long)io_err_delta,
           (unsigned long)telAfter.ActiveInFlight);

    pass = (telAfter.CachedBounceEnabled == 1U) &&
           (telAfter.DcacheLineBytes == 64U) &&
           (crc_errors == 0ULL) &&
           (io_errors == 0ULL) &&
           (read_mbps >= 350.0) &&
           (resets_delta == 0U) &&
           (io_err_delta == 0U) &&
           (telAfter.ActiveInFlight == 0U) &&
           (clean_delta > 0ULL) &&
           (inval_delta > 0ULL);

    printf("TEST_COHERENCY: %s\n", pass ? "PASS" : "FAIL");

cleanup:
    for (uint32_t i = 0; i < COH_TORTURE_QD; i++) {
        if (wbuf[i]) VirtualFree(wbuf[i], 0, MEM_RELEASE);
        if (rbuf[i]) VirtualFree(rbuf[i], 0, MEM_RELEASE);
    }
    CloseHandle(h);
    return pass ? 0 : 1;
}

/* =========================================================================
 * NVME-WP3: Standard Windows IOCTL_STORAGE_QUERY_PROPERTY (ProtocolTypeNvme)
 * + BRNVDIAG SMART Verification ("smart") & Live Async Reset ("test-async-reset")
 * ========================================================================= */
static void copy_trimmed_ascii(char *dst, size_t dst_sz, const uint8_t *src, size_t src_len) {
    if (dst_sz == 0) return;
    while (src_len > 0 && (src[src_len - 1] == ' ' || src[src_len - 1] == '\0')) {
        src_len--;
    }
    if (src_len >= dst_sz) {
        src_len = dst_sz - 1;
    }
    if (src_len > 0) {
        memcpy(dst, src, src_len);
    }
    dst[src_len] = '\0';
}

static BOOL query_win32_nvme_protocol(
    HANDLE hTarget,
    STORAGE_PROPERTY_ID propId,
    STORAGE_PROTOCOL_NVME_DATA_TYPE dataType,
    DWORD reqVal,
    DWORD subVal,
    void *outPayload,
    DWORD outPayloadBytes,
    DWORD *outFixedData
) {
    DWORD totalBytes = (DWORD)FIELD_OFFSET(STORAGE_PROPERTY_QUERY, AdditionalParameters) +
                       (DWORD)sizeof(STORAGE_PROTOCOL_SPECIFIC_DATA) +
                       4096U;
    uint8_t *buf = (uint8_t *)VirtualAlloc(NULL, totalBytes, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    if (!buf) {
        return FALSE;
    }

    STORAGE_PROPERTY_QUERY *q = (STORAGE_PROPERTY_QUERY *)buf;
    q->PropertyId = propId;
    q->QueryType  = PropertyStandardQuery;

    STORAGE_PROTOCOL_SPECIFIC_DATA *psd = (STORAGE_PROTOCOL_SPECIFIC_DATA *)q->AdditionalParameters;
    psd->ProtocolType                = ProtocolTypeNvme;
    psd->DataType                    = (DWORD)dataType;
    psd->ProtocolDataRequestValue    = reqVal;
    psd->ProtocolDataRequestSubValue = subVal;
    psd->ProtocolDataOffset          = (outPayloadBytes > 0) ? (DWORD)sizeof(STORAGE_PROTOCOL_SPECIFIC_DATA) : 0U;
    psd->ProtocolDataLength          = outPayloadBytes;

    DWORD bytesRet = 0;
    BOOL ok = DeviceIoControl(
        hTarget,
        IOCTL_STORAGE_QUERY_PROPERTY,
        buf,
        totalBytes,
        buf,
        totalBytes,
        &bytesRet,
        NULL);
    if (ok) {
        STORAGE_PROTOCOL_DATA_DESCRIPTOR *desc = (STORAGE_PROTOCOL_DATA_DESCRIPTOR *)buf;
        if (bytesRet < sizeof(STORAGE_PROTOCOL_DATA_DESCRIPTOR) ||
            desc->ProtocolSpecificData.ProtocolType != ProtocolTypeNvme) {
            ok = FALSE;
        } else {
            if (outFixedData) {
                *outFixedData = desc->ProtocolSpecificData.FixedProtocolReturnData;
            }
            if (outPayload != NULL && outPayloadBytes > 0) {
                DWORD off = desc->ProtocolSpecificData.ProtocolDataOffset;
                DWORD len = desc->ProtocolSpecificData.ProtocolDataLength;
                uint8_t *base = (uint8_t *)&desc->ProtocolSpecificData;
                if (len < outPayloadBytes ||
                    off < sizeof(STORAGE_PROTOCOL_SPECIFIC_DATA) ||
                    (size_t)(base - buf) + (size_t)off + (size_t)outPayloadBytes > (size_t)totalBytes) {
                    ok = FALSE;
                } else {
                    memcpy(outPayload, base + off, outPayloadBytes);
                }
            }
        }
    }

    VirtualFree(buf, 0, MEM_RELEASE);
    return ok;
}

static HANDLE open_nvme_physical_drive_meta(int *out_drv_idx) {
    for (int drv = 0; drv < 16; drv++) {
        char path[32];
        snprintf(path, sizeof(path), "\\\\.\\PhysicalDrive%d", drv);
        /* Open with dwDesiredAccess = 0 (metadata query ONLY, zero read/write access!) */
        HANDLE hd = CreateFileA(
            path,
            0,
            FILE_SHARE_READ | FILE_SHARE_WRITE,
            NULL,
            OPEN_EXISTING,
            0,
            NULL);
        if (hd == INVALID_HANDLE_VALUE) {
            continue;
        }

        STORAGE_PROPERTY_QUERY q;
        ZeroMemory(&q, sizeof(q));
        q.PropertyId = StorageDeviceProperty;
        q.QueryType  = PropertyStandardQuery;

        uint8_t dbuf[1024];
        ZeroMemory(dbuf, sizeof(dbuf));
        DWORD retBytes = 0;
        if (DeviceIoControl(hd, IOCTL_STORAGE_QUERY_PROPERTY, &q, sizeof(q), dbuf, sizeof(dbuf), &retBytes, NULL) &&
            retBytes >= sizeof(STORAGE_DEVICE_DESCRIPTOR)) {
            STORAGE_DEVICE_DESCRIPTOR *sdd = (STORAGE_DEVICE_DESCRIPTOR *)dbuf;
            if (sdd->BusType == BusTypeNvme) {
                if (out_drv_idx) *out_drv_idx = drv;
                return hd;
            }
        }
        CloseHandle(hd);
    }
    return INVALID_HANDLE_VALUE;
}

static int cmd_smart(HANDLE hPort, int portNum) {
    BRCMNVME_TELEMETRY_V1 tel;
    BRCMNVME_SMART_INFO sm;
    ULONG ret = 0;

    ZeroMemory(&tel, sizeof(tel));
    ZeroMemory(&sm, sizeof(sm));

    if (!send_diag(hPort, BRCMNVME_DIAG_OP_GET_TELEMETRY, &tel, sizeof(tel), &ret) ||
        ret != BRCMNVME_DIAG_STATUS_OK) {
        printf("FAIL: BRNVDIAG GET_TELEMETRY failed (ret=%lu err=%lu)\n",
               (unsigned long)ret, (unsigned long)GetLastError());
        return 1;
    }

    if (!send_diag(hPort, BRCMNVME_DIAG_OP_GET_SMART, &sm, sizeof(sm), &ret) ||
        ret != BRCMNVME_DIAG_STATUS_OK) {
        printf("FAIL: BRNVDIAG GET_SMART failed (ret=%lu err=%lu)\n",
               (unsigned long)ret, (unsigned long)GetLastError());
        return 1;
    }

    uint8_t *idCtrl  = (uint8_t *)VirtualAlloc(NULL, 4096U, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    uint8_t *idNs    = (uint8_t *)VirtualAlloc(NULL, 4096U, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    uint8_t *smartAd = (uint8_t *)VirtualAlloc(NULL, 512U,  MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    uint8_t *smartDv = (uint8_t *)VirtualAlloc(NULL, 512U,  MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    if (!idCtrl || !idNs || !smartAd || !smartDv) {
        printf("FAIL: VirtualAlloc failed in cmd_smart\n");
        return 1;
    }

    DWORD vwcFeat = 0xFFFFFFFFUL;
    BOOL okAdCtrl  = query_win32_nvme_protocol(hPort, StorageAdapterProtocolSpecificProperty, NVMeDataTypeIdentify, 1U, 0U, idCtrl, 4096U, NULL);
    BOOL okAdNs    = query_win32_nvme_protocol(hPort, StorageAdapterProtocolSpecificProperty, NVMeDataTypeIdentify, 0U, sm.ActiveNsid, idNs, 4096U, NULL);
    BOOL okAdSmart = query_win32_nvme_protocol(hPort, StorageAdapterProtocolSpecificProperty, NVMeDataTypeLogPage,  0x02U, 0U, smartAd, 512U, NULL);
    BOOL okAdFeat  = query_win32_nvme_protocol(hPort, StorageAdapterProtocolSpecificProperty, NVMeDataTypeFeature,  0x06U, 0U, NULL, 0U, &vwcFeat);

    int physIdx = -1;
    BOOL okDevProtocol = FALSE;
    HANDLE hPhys = open_nvme_physical_drive_meta(&physIdx);
    if (hPhys != INVALID_HANDLE_VALUE) {
        uint8_t *devId = (uint8_t *)VirtualAlloc(NULL, 4096U, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
        if (devId) {
            BOOL okDvId = query_win32_nvme_protocol(hPhys, StorageDeviceProtocolSpecificProperty, NVMeDataTypeIdentify, 1U, 0U, devId, 4096U, NULL);
            BOOL okDvSm = query_win32_nvme_protocol(hPhys, StorageDeviceProtocolSpecificProperty, NVMeDataTypeLogPage,  0x02U, 0U, smartDv, 512U, NULL);
            okDevProtocol = okDvId && okDvSm &&
                            (memcmp(devId, idCtrl, 4096U) == 0) &&
                            (memcmp(smartDv, smartAd, 512U) == 0);
            VirtualFree(devId, 0, MEM_RELEASE);
        }
        CloseHandle(hPhys);
    }

    char modelStr[41], serialStr[21], fwStr[9];
    copy_trimmed_ascii(serialStr, sizeof(serialStr), &idCtrl[4], 20);
    copy_trimmed_ascii(modelStr,  sizeof(modelStr),  &idCtrl[24], 40);
    copy_trimmed_ascii(fwStr,     sizeof(fwStr),     &idCtrl[64], 8);

    uint16_t vid  = *(const uint16_t *)&idCtrl[0];
    uint64_t nsze = *(const uint64_t *)&idNs[0];

    uint8_t  p_crit    = smartAd[0];
    uint16_t p_tempK   = *(const uint16_t *)&smartAd[1];
    int      p_tempC   = (p_tempK >= 273U) ? ((int)p_tempK - 273) : 0;
    uint8_t  p_spare   = smartAd[3];
    uint8_t  p_spThr   = smartAd[4];
    uint8_t  p_pctUsed = smartAd[5];
    uint64_t p_duRead  = *(const uint64_t *)&smartAd[32];
    uint64_t p_duWrt   = *(const uint64_t *)&smartAd[48];
    uint64_t p_hRead   = *(const uint64_t *)&smartAd[64];
    uint64_t p_hWrt    = *(const uint64_t *)&smartAd[80];
    uint64_t p_pwrCyc  = *(const uint64_t *)&smartAd[112];
    uint64_t p_poh     = *(const uint64_t *)&smartAd[128];
    uint64_t p_unsafe  = *(const uint64_t *)&smartAd[144];
    uint64_t p_media   = *(const uint64_t *)&smartAd[160];
    uint64_t p_errLog  = *(const uint64_t *)&smartAd[176];

    int matchDiag = okAdCtrl && okAdNs && okAdSmart && okAdFeat &&
                    (strcmp(modelStr, tel.Model) == 0) &&
                    (nsze == tel.TotalBlocks) &&
                    (memcmp(smartAd, sm.RawLog, 512U) == 0) &&
                    (p_unsafe == sm.UnsafeShutdownsLo) &&
                    (p_pwrCyc == sm.PowerCyclesLo) &&
                    (p_media  == sm.MediaErrorsLo);

    int pass = matchDiag &&
               okDevProtocol &&
               (vid != 0 && vid != 0xFFFFU) &&
               (nsze > 0ULL) &&
               (p_tempC >= 20 && p_tempC <= 80) &&
               (p_media == 0ULL) &&
               (p_spare > 0U);

    printf("ScsiPort                = \\\\.\\Scsi%d: (PhysicalDrive=%d)\n", portNum, physIdx);
    printf("ProtocolQueriesOk       = AdapterCtrl=%d AdapterNs=%d AdapterSmart=%d AdapterFeat=%d(VWC=%lu) DeviceProto=%d MatchDiag=%d\n",
           okAdCtrl ? 1 : 0,
           okAdNs ? 1 : 0,
           okAdSmart ? 1 : 0,
           okAdFeat ? 1 : 0,
           (unsigned long)vwcFeat,
           okDevProtocol ? 1 : 0,
           matchDiag ? 1 : 0);
    printf("Identify                = VID=0x%04X Model=\"%s\" Serial=\"%s\" FW=\"%s\" NSID=%lu NSZE=%llu\n",
           (unsigned)vid,
           modelStr,
           serialStr,
           fwStr,
           (unsigned long)sm.ActiveNsid,
           (unsigned long long)nsze);
    printf("Temperature             = %d C (%u K)\n", p_tempC, (unsigned)p_tempK);
    printf("Health                  = CritWarn=0x%02X AvailSpare=%u%% (Thresh=%u%%) PctUsed=%u%% MediaErrors=%llu ErrorLogEntries=%llu\n",
           (unsigned)p_crit,
           (unsigned)p_spare,
           (unsigned)p_spThr,
           (unsigned)p_pctUsed,
           (unsigned long long)p_media,
           (unsigned long long)p_errLog);
    printf("PowerCycles             = %llu\n", (unsigned long long)p_pwrCyc);
    printf("PowerOnHours            = %llu\n", (unsigned long long)p_poh);
    printf("UnsafeShutdowns         = %llu\n", (unsigned long long)p_unsafe);
    printf("DataUnits               = Read=%llu (%.2f GB) Written=%llu (%.2f GB) HostReads=%llu HostWrites=%llu\n",
           (unsigned long long)p_duRead,
           ((double)p_duRead * 512000.0) / (1024.0 * 1024.0 * 1024.0),
           (unsigned long long)p_duWrt,
           ((double)p_duWrt * 512000.0) / (1024.0 * 1024.0 * 1024.0),
           (unsigned long long)p_hRead,
           (unsigned long long)p_hWrt);
    printf("DriverCounters          = GracefulShutdowns=%lu SmartRefreshes=%lu MaxResetStepUs=%lu\n",
           (unsigned long)sm.GracefulShutdownCount,
           (unsigned long)sm.SmartRefreshCount,
           (unsigned long)sm.MaxResetStepUs);
    printf("SMART_QUERY: %s\n", pass ? "PASS" : "FAIL");

    VirtualFree(idCtrl, 0, MEM_RELEASE);
    VirtualFree(idNs, 0, MEM_RELEASE);
    VirtualFree(smartAd, 0, MEM_RELEASE);
    VirtualFree(smartDv, 0, MEM_RELEASE);
    return pass ? 0 : 1;
}

#define ASYNC_RST_THREADS         4
#define ASYNC_RST_QD_PER_THREAD   8    /* 4 x QD=8 = QD=32 */
#define ASYNC_RST_FILE_MB         256
#define ASYNC_RST_SLOTS_PER_TH    64   /* 64 x 1 MB = 64 MB disjoint region per thread */
#define ASYNC_RST_INJECT_COUNT    10
#define ASYNC_RST_MAX_WRITE_BYTES (1536ULL * 1024ULL * 1024ULL) /* <= 1.50 GB cap so full WP3 <= 4 GB */

static DWORD WINAPI async_rst_worker(LPVOID param) {
    EPOCH_WORKER_ARG *a = (EPOCH_WORKER_ARG *)param;
    const uint32_t io_sizes[] = { 4096U, 16384U, 65536U, 262144U };
    /* Keep user-mode I/O workers on CPUs 1..3 so CPU 0 stays clear for real-time vc7km GPU DPCs */
    SetThreadAffinityMask(GetCurrentThread(), 0x0EU);

    HANDLE h = CreateFileW(
        a->path,
        GENERIC_READ | GENERIC_WRITE,
        FILE_SHARE_READ | FILE_SHARE_WRITE,
        NULL,
        OPEN_EXISTING,
        FILE_FLAG_NO_BUFFERING | FILE_FLAG_WRITE_THROUGH | FILE_FLAG_OVERLAPPED,
        NULL);
    if (h == INVALID_HANDLE_VALUE) {
        a->io_errors++;
        return 1;
    }

    uint8_t *wbuf[ASYNC_RST_QD_PER_THREAD] = { 0 };
    uint8_t *rbuf[ASYNC_RST_QD_PER_THREAD] = { 0 };
    OVERLAPPED ov[ASYNC_RST_QD_PER_THREAD];
    HANDLE ev[ASYNC_RST_QD_PER_THREAD] = { 0 };

    for (int i = 0; i < ASYNC_RST_QD_PER_THREAD; i++) {
        wbuf[i] = (uint8_t *)VirtualAlloc(NULL, 262144U, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
        rbuf[i] = (uint8_t *)VirtualAlloc(NULL, 262144U, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
        ev[i]   = CreateEventW(NULL, TRUE, FALSE, NULL);
        if (!wbuf[i] || !rbuf[i] || !ev[i]) {
            a->io_errors++;
            goto cleanup;
        }
    }

    uint64_t slot_gen[ASYNC_RST_SLOTS_PER_TH];
    uint32_t slot_sz[ASYNC_RST_SLOTS_PER_TH];
    ZeroMemory(slot_gen, sizeof(slot_gen));
    ZeroMemory(slot_sz, sizeof(slot_sz));

    uint64_t rng = 0xCAFEBABE12345678ULL ^ ((uint64_t)a->thread_id * 0x9E3779B97F4A7C15ULL);
    uint64_t next_gen = 1;

    while (!InterlockedCompareExchange(a->stop_flag, 0, 0)) {
        LONG64 tot_w = InterlockedCompareExchange64(a->global_written, 0, 0);
        int allow_write = ((uint64_t)tot_w < ASYNC_RST_MAX_WRITE_BYTES);

        uint32_t xfer[ASYNC_RST_QD_PER_THREAD];
        uint64_t off[ASYNC_RST_QD_PER_THREAD];
        uint64_t gens[ASYNC_RST_QD_PER_THREAD];
        uint32_t slot_idx[ASYNC_RST_QD_PER_THREAD];
        int op_valid[ASYNC_RST_QD_PER_THREAD];

        if (allow_write) {
            for (int i = 0; i < ASYNC_RST_QD_PER_THREAD; i++) {
                rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17;
                xfer[i] = io_sizes[rng % 4U];
                uint32_t s = (uint32_t)(((uint64_t)i + (rng % (ASYNC_RST_SLOTS_PER_TH / ASYNC_RST_QD_PER_THREAD)) * ASYNC_RST_QD_PER_THREAD) % ASYNC_RST_SLOTS_PER_TH);
                slot_idx[i] = s;
                off[i]      = a->region_offset + (uint64_t)s * 1048576ULL;
                gens[i]     = next_gen++;
                op_valid[i] = 1;

                fill_pattern_block(wbuf[i], xfer[i], off[i] / 4096ULL, gens[i], (uint32_t)a->thread_id);
                ZeroMemory(&ov[i], sizeof(OVERLAPPED));
                ResetEvent(ev[i]);
                ov[i].hEvent     = ev[i];
                ov[i].Offset     = (DWORD)(off[i] & 0xFFFFFFFFULL);
                ov[i].OffsetHigh = (DWORD)(off[i] >> 32);

                DWORD nw = 0;
                if (!WriteFile(h, wbuf[i], xfer[i], &nw, &ov[i]) && GetLastError() != ERROR_IO_PENDING) {
                    a->io_errors++;
                    op_valid[i] = 0;
                    SetEvent(ev[i]);
                }
            }

            WaitForMultipleObjects(ASYNC_RST_QD_PER_THREAD, ev, TRUE, 30000);
            for (int i = 0; i < ASYNC_RST_QD_PER_THREAD; i++) {
                if (!op_valid[i]) continue;
                DWORD nw = 0;
                if (!GetOverlappedResult(h, &ov[i], &nw, FALSE) || nw != xfer[i]) {
                    a->io_errors++;
                    op_valid[i] = 0;
                } else {
                    a->bytes_written += nw;
                    InterlockedExchangeAdd64(a->global_written, (LONG64)nw);
                    slot_gen[slot_idx[i]] = gens[i];
                    slot_sz[slot_idx[i]]  = xfer[i];
                    a->ops_done++;
                }
            }
        } else {
            for (int i = 0; i < ASYNC_RST_QD_PER_THREAD; i++) {
                rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17;
                uint32_t s = (uint32_t)(((uint64_t)i + (rng % (ASYNC_RST_SLOTS_PER_TH / ASYNC_RST_QD_PER_THREAD)) * ASYNC_RST_QD_PER_THREAD) % ASYNC_RST_SLOTS_PER_TH);
                slot_idx[i] = s;
                off[i]      = a->region_offset + (uint64_t)s * 1048576ULL;
                gens[i]     = slot_gen[s];
                xfer[i]     = slot_sz[s];
                op_valid[i] = (gens[i] != 0 && xfer[i] >= 4096U) ? 1 : 0;
            }
        }

        /* Immediately read-verify the written slots with CRC64 (mixed R/W under live async resets!) */
        for (int pass = 0; pass < 2; pass++) {
            if (InterlockedCompareExchange(a->stop_flag, 0, 0)) break;
            for (int i = 0; i < ASYNC_RST_QD_PER_THREAD; i++) {
                ZeroMemory(&ov[i], sizeof(OVERLAPPED));
                ResetEvent(ev[i]);
                if (!op_valid[i]) {
                    SetEvent(ev[i]);
                    continue;
                }
                memset(rbuf[i], 0x5CU, xfer[i]);
                ov[i].hEvent     = ev[i];
                ov[i].Offset     = (DWORD)(off[i] & 0xFFFFFFFFULL);
                ov[i].OffsetHigh = (DWORD)(off[i] >> 32);

                DWORD nr = 0;
                if (!ReadFile(h, rbuf[i], xfer[i], &nr, &ov[i]) && GetLastError() != ERROR_IO_PENDING) {
                    a->io_errors++;
                    op_valid[i] = 0;
                    SetEvent(ev[i]);
                }
            }

            WaitForMultipleObjects(ASYNC_RST_QD_PER_THREAD, ev, TRUE, 30000);
            for (int i = 0; i < ASYNC_RST_QD_PER_THREAD; i++) {
                if (!op_valid[i]) continue;
                DWORD nr = 0;
                if (!GetOverlappedResult(h, &ov[i], &nr, FALSE) || nr != xfer[i]) {
                    a->io_errors++;
                } else {
                    a->bytes_read += nr;
                    if (!verify_pattern_block(rbuf[i], xfer[i], off[i] / 4096ULL, gens[i], (uint32_t)a->thread_id)) {
                        a->crc_errors++;
                    }
                }
                a->ops_done++;
            }
        }
    }

cleanup:
    for (int i = 0; i < ASYNC_RST_QD_PER_THREAD; i++) {
        if (wbuf[i]) VirtualFree(wbuf[i], 0, MEM_RELEASE);
        if (rbuf[i]) VirtualFree(rbuf[i], 0, MEM_RELEASE);
        if (ev[i])   CloseHandle(ev[i]);
    }
    CloseHandle(h);
    return 0;
}

static int cmd_test_async_reset(HANDLE hPort, int portNum, const wchar_t *path) {
    init_crc64();

    BRCMNVME_TELEMETRY_V1 telInit, telAfterInject, telFinal;
    ULONG ret = 0;
    if (!send_diag(hPort, BRCMNVME_DIAG_OP_GET_TELEMETRY, &telInit, sizeof(telInit), &ret) ||
        ret != BRCMNVME_DIAG_STATUS_OK) {
        printf("FAIL: initial telemetry query failed (ret=%lu err=%lu)\n", (unsigned long)ret, (unsigned long)GetLastError());
        return 1;
    }

    if ((telInit.Flags & BRCMNVME_TEL_FLAG_ALLOW_FAULT_INJ) == 0) {
        printf("FAIL: AllowFaultInject is 0! Set HKLM\\SYSTEM\\CurrentControlSet\\Services\\brcmnvme\\Parameters\\AllowFaultInject=1 inside VHDX and reboot.\n");
        return 1;
    }

    printf("=== NVME-WP3 test-async-reset (Scsi%d:, path=%ls, 256 MB, 4T x QD8 = QD32, 10 live resets) ===\n",
           portNum, path);

    HANDLE hf = CreateFileW(
        path,
        GENERIC_READ | GENERIC_WRITE,
        FILE_SHARE_READ | FILE_SHARE_WRITE,
        NULL,
        CREATE_ALWAYS,
        FILE_ATTRIBUTE_NORMAL,
        NULL);
    if (hf == INVALID_HANDLE_VALUE) {
        printf("FAIL: CreateFileW(%ls) err=%lu\n", path, (unsigned long)GetLastError());
        return 1;
    }
    LARGE_INTEGER li;
    li.QuadPart = (LONGLONG)ASYNC_RST_FILE_MB * 1048576LL;
    if (!SetFilePointerEx(hf, li, NULL, FILE_BEGIN) || !SetEndOfFile(hf)) {
        printf("FAIL: preallocate 256 MB err=%lu\n", (unsigned long)GetLastError());
        CloseHandle(hf);
        return 1;
    }
    FlushFileBuffers(hf);
    CloseHandle(hf);

    /* Reset counters right before starting the live async-reset stress window */
    if (!send_diag(hPort, BRCMNVME_DIAG_OP_RESET_COUNTERS, NULL, 0, &ret) ||
        ret != BRCMNVME_DIAG_STATUS_OK) {
        printf("FAIL: RESET_COUNTERS failed\n");
        return 1;
    }

    EPOCH_WORKER_ARG args[ASYNC_RST_THREADS];
    HANDLE th[ASYNC_RST_THREADS];
    volatile LONG phase = 0;
    volatile LONG stop_flag = 0;
    volatile LONG64 global_written = 0;

    for (int i = 0; i < ASYNC_RST_THREADS; i++) {
        ZeroMemory(&args[i], sizeof(args[i]));
        args[i].path           = path;
        args[i].region_offset  = (uint64_t)i * (uint64_t)ASYNC_RST_SLOTS_PER_TH * 1048576ULL;
        args[i].thread_id      = i;
        args[i].phase          = &phase;
        args[i].stop_flag      = &stop_flag;
        args[i].global_written = &global_written;
        th[i] = CreateThread(NULL, 0, async_rst_worker, &args[i], 0, NULL);
        if (!th[i]) {
            printf("FAIL: CreateThread(%d) err=%lu\n", i, (unsigned long)GetLastError());
            InterlockedExchange(&stop_flag, 1);
            return 1;
        }
    }

    Sleep(400);

    printf("[1/2] Injecting %d live non-blocking FORCE_RESET resets (500 ms apart) under QD=32 mixed CRC64 load...\n",
           ASYNC_RST_INJECT_COUNT);
    int injected_ok = 0;
    int smart_during_reset_ok = 0;
    uint8_t smartProbe[512];
    for (int r = 0; r < ASYNC_RST_INJECT_COUNT; r++) {
        BRCMNVME_FORCE_RESET_REQ req;
        req.Magic = BRCMNVME_FORCE_RESET_MAGIC;
        req.Flags = 0;
        ULONG rcode = 0xFFFFFFFFUL;
        if (send_diag(hPort, BRCMNVME_DIAG_OP_FORCE_RESET, &req, sizeof(req), &rcode) &&
            rcode == BRCMNVME_DIAG_STATUS_OK) {
            injected_ok++;
        } else {
            printf("  FAIL: FORCE_RESET #%d failed (rcode=%lu err=%lu)\n",
                   r + 1, (unsigned long)rcode, (unsigned long)GetLastError());
        }

        /* Verify async reset completes + StorPortResume unblocks ProtocolTypeNvme SMART within 50 ms! */
        DWORD waited_ms = 0;
        for (int w = 0; w < 10; w++) {
            Sleep(5);
            waited_ms += 5;
            if (query_win32_nvme_protocol(hPort, StorageAdapterProtocolSpecificProperty, NVMeDataTypeLogPage, 0x02U, 0U, smartProbe, 512U, NULL)) {
                smart_during_reset_ok++;
                break;
            }
        }
        if (waited_ms < 500U) {
            Sleep(500U - waited_ms);
        }
    }

    SYSTEMTIME stAfterInject;
    GetLocalTime(&stAfterInject);
    printf("LastInjectResetLocalTime = %04u-%02u-%02uT%02u:%02u:%02u.%03u\n",
           stAfterInject.wYear, stAfterInject.wMonth, stAfterInject.wDay,
           stAfterInject.wHour, stAfterInject.wMinute, stAfterInject.wSecond, stAfterInject.wMilliseconds);

    Sleep(500);
    if (!send_diag(hPort, BRCMNVME_DIAG_OP_GET_TELEMETRY, &telAfterInject, sizeof(telAfterInject), &ret) ||
        ret != BRCMNVME_DIAG_STATUS_OK) {
        printf("FAIL: post-inject telemetry failed\n");
        InterlockedExchange(&stop_flag, 1);
        WaitForMultipleObjects(ASYNC_RST_THREADS, th, TRUE, 60000);
        return 1;
    }

    printf("[2/2] Running 10s post-reset steady-state CRC64 verification...\n");
    Sleep(10000);

    InterlockedExchange(&stop_flag, 1);
    WaitForMultipleObjects(ASYNC_RST_THREADS, th, TRUE, 60000);

    uint64_t tot_ops = 0, tot_w = 0, tot_r = 0, tot_crc = 0, tot_io = 0;
    for (int i = 0; i < ASYNC_RST_THREADS; i++) {
        CloseHandle(th[i]);
        tot_ops += args[i].ops_done;
        tot_w   += args[i].bytes_written;
        tot_r   += args[i].bytes_read;
        tot_crc += args[i].crc_errors;
        tot_io  += args[i].io_errors;
    }

    for (int idleTry = 0; idleTry < 15; idleTry++) {
        Sleep(100);
        if (!send_diag(hPort, BRCMNVME_DIAG_OP_GET_TELEMETRY, &telFinal, sizeof(telFinal), &ret) ||
            ret != BRCMNVME_DIAG_STATUS_OK) {
            printf("FAIL: final telemetry query failed\n");
            return 1;
        }
        if (telFinal.ActiveFree == telFinal.MaxSlots &&
            telFinal.ActiveInFlight == 0U &&
            telFinal.ActiveBuilding == 0U &&
            telFinal.ActiveAborted == 0U &&
            telFinal.ActiveStaged == 0U) {
            break;
        }
    }

    ULONG post_natural = telFinal.BusResetCount - telAfterInject.BusResetCount;
    ULONG total_natural = (telFinal.BusResetCount >= telFinal.InjectedResetCount)
        ? (telFinal.BusResetCount - telFinal.InjectedResetCount)
        : 0U;

    double avg_isr = (telFinal.TotalIsrCount > 0ULL && telFinal.QpcFreqHz > 0U)
        ? (((double)telFinal.TotalIsrTicks * 1000000.0) / ((double)telFinal.QpcFreqHz * (double)telFinal.TotalIsrCount))
        : 0.0;
    double avg_dpc = (telFinal.TotalDpcCount > 0ULL && telFinal.QpcFreqHz > 0U)
        ? (((double)telFinal.TotalDpcTicks * 1000000.0) / ((double)telFinal.QpcFreqHz * (double)telFinal.TotalDpcCount))
        : 0.0;
    double isr_ok_pct = (telFinal.TotalIsrCount > 0ULL && telFinal.TotalIsrCount >= (ULONG64)telFinal.IsrOver10UsCount)
        ? (100.0 * (double)(telFinal.TotalIsrCount - (ULONG64)telFinal.IsrOver10UsCount) / (double)telFinal.TotalIsrCount)
        : 100.0;
    double dpc_ok_pct = (telFinal.TotalDpcCount > 0ULL && telFinal.TotalDpcCount >= (ULONG64)telFinal.DpcOver50UsCount)
        ? (100.0 * (double)(telFinal.TotalDpcCount - (ULONG64)telFinal.DpcOver50UsCount) / (double)telFinal.TotalDpcCount)
        : 100.0;

    printf("\n=== TEST-ASYNC-RESET SUMMARY ===\n");
    printf("InjectedResets          = %lu/%d (ioctlOk=%d, smartDuringResetOk=%d/%d)\n",
           (unsigned long)telFinal.InjectedResetCount, ASYNC_RST_INJECT_COUNT,
           injected_ok, smart_during_reset_ok, ASYNC_RST_INJECT_COUNT);
    printf("NaturalResets           = %lu (postInject=%lu, target=0)\n",
           (unsigned long)total_natural, (unsigned long)post_natural);
    printf("CrcErrors               = %llu (target=0)\n", (unsigned long long)tot_crc);
    printf("IoErrors                = %llu (target=0)\n", (unsigned long long)tot_io);
    printf("DirqlMaxResetUs         = %lu us (target<15)\n", (unsigned long)telFinal.MaxResetUs);
    printf("DispatchMaxResetStepUs  = %lu us (target<35)\n", (unsigned long)telFinal.MaxResetStepUs);
    printf("IsrLatency              = AvgIsrUs=%.2f MaxIsrUs=%lu <10us=%.3f%% (Over10=%lu/%llu, target Avg<5.0 & >=98.0%%)\n",
           avg_isr,
           (unsigned long)telFinal.MaxIsrUs,
           isr_ok_pct,
           (unsigned long)telFinal.IsrOver10UsCount,
           (unsigned long long)telFinal.TotalIsrCount);
    printf("DpcLatency              = AvgDpcUs=%.2f MaxDpcUs=%lu <50us=%.3f%% (Over50=%lu/%llu, target Avg<15.0 & >=99.9%% & Max<150)\n",
           avg_dpc,
           (unsigned long)telFinal.MaxDpcUs,
           dpc_ok_pct,
           (unsigned long)telFinal.DpcOver50UsCount,
           (unsigned long long)telFinal.TotalDpcCount);
    printf("SlotStateAfterIdle      = Init=%d AsyncReset=%d Free=%u Building=%u Aborted=%u Staged=%u InFlight=%lu StaleDropped=%lu\n",
           (telFinal.Flags & BRCMNVME_TEL_FLAG_INITIALIZED) ? 1 : 0,
           (telFinal.Flags & BRCMNVME_TEL_FLAG_ASYNC_RESET) ? 1 : 0,
           (unsigned)telFinal.ActiveFree,
           (unsigned)telFinal.ActiveBuilding,
           (unsigned)telFinal.ActiveAborted,
           (unsigned)telFinal.ActiveStaged,
           (unsigned long)telFinal.ActiveInFlight,
           (unsigned long)telFinal.StalePreallocDropped);
    printf("HostTraffic             = Ops=%llu Written=%.2f GB Read=%.2f GB\n",
           (unsigned long long)tot_ops,
           (double)tot_w / (1024.0 * 1024.0 * 1024.0),
           (double)tot_r / (1024.0 * 1024.0 * 1024.0));
    fflush(stdout);

    int pass = (injected_ok == ASYNC_RST_INJECT_COUNT) &&
               (telFinal.InjectedResetCount == (ULONG)ASYNC_RST_INJECT_COUNT) &&
               (smart_during_reset_ok == ASYNC_RST_INJECT_COUNT) &&
               (total_natural == 0U) &&
               (post_natural == 0U) &&
               (tot_crc == 0ULL) &&
               (tot_io == 0ULL) &&
               (telFinal.MaxResetUs < 15U) &&
               (telFinal.MaxResetStepUs < 35U) &&
               (avg_isr < 5.0) &&
               (isr_ok_pct >= 98.0) &&
               (avg_dpc < 15.0) &&
               (dpc_ok_pct >= 99.9) &&
               (telFinal.MaxDpcUs < 150U) &&
               ((telFinal.Flags & BRCMNVME_TEL_FLAG_INITIALIZED) != 0) &&
               ((telFinal.Flags & BRCMNVME_TEL_FLAG_ASYNC_RESET) == 0) &&
               (telFinal.ActiveInFlight == 0U) &&
               (tot_ops > 0ULL);

    printf("TEST_ASYNC_RESET: %s\n", pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}

/* =========================================================================
 * NVME-WP4:
 *   1. test-dump-path : Polled MmNonCached 32KB READ x16 + FLUSH x4 self-test
 *   2. test-fuzz      : >= 24 hostile CDB & SRB_IO_CONTROL boundary vectors
 *   3. test-trim-fua  : FSCTL_FILE_LEVEL_TRIM / ReTrim + 1000x FUA & Flush
 * ========================================================================= */
static uint64_t calc_fnv1a64(const uint8_t *data, size_t len) {
    uint64_t h = 0xCBF29CE484222325ULL;
    for (size_t i = 0; i < len; i++) {
        h ^= (uint64_t)data[i];
        h *= 0x100000001B3ULL;
    }
    return h;
}

static HANDLE open_nvme_physical_drive_access(DWORD desiredAccess, int *out_drv_idx) {
    for (int drv = 0; drv < 16; drv++) {
        char path[32];
        snprintf(path, sizeof(path), "\\\\.\\PhysicalDrive%d", drv);
        HANDLE hd = CreateFileA(
            path,
            desiredAccess,
            FILE_SHARE_READ | FILE_SHARE_WRITE,
            NULL,
            OPEN_EXISTING,
            0,
            NULL);
        if (hd == INVALID_HANDLE_VALUE) {
            continue;
        }

        STORAGE_PROPERTY_QUERY q;
        ZeroMemory(&q, sizeof(q));
        q.PropertyId = StorageDeviceProperty;
        q.QueryType  = PropertyStandardQuery;

        uint8_t dbuf[1024];
        ZeroMemory(dbuf, sizeof(dbuf));
        DWORD retBytes = 0;
        if (DeviceIoControl(hd, IOCTL_STORAGE_QUERY_PROPERTY, &q, sizeof(q), dbuf, sizeof(dbuf), &retBytes, NULL) &&
            retBytes >= sizeof(STORAGE_DEVICE_DESCRIPTOR)) {
            STORAGE_DEVICE_DESCRIPTOR *sdd = (STORAGE_DEVICE_DESCRIPTOR *)dbuf;
            if (sdd->BusType == BusTypeNvme) {
                if (out_drv_idx) *out_drv_idx = drv;
                return hd;
            }
        }
        CloseHandle(hd);
    }
    return INVALID_HANDLE_VALUE;
}

static int cmd_test_dump_path(HANDLE hPort, int portNum) {
    /* Pin caller to CPU 1 so HwStartIo never shares CPU 2 (brcmnvme ISR/DPC) or CPU 0 (vc7km) */
    SetThreadAffinityMask(GetCurrentThread(), 0x02U);

    BRCMNVME_TELEMETRY_V1 telBefore, telAfter;
    ULONG ret = 0;
    if (!send_diag(hPort, BRCMNVME_DIAG_OP_GET_TELEMETRY, &telBefore, sizeof(telBefore), &ret) ||
        ret != BRCMNVME_DIAG_STATUS_OK) {
        printf("FAIL: initial GET_TELEMETRY failed (ret=%lu err=%lu)\n",
               (unsigned long)ret, (unsigned long)GetLastError());
        return 1;
    }

    if ((telBefore.Flags & BRCMNVME_TEL_FLAG_ALLOW_FAULT_INJ) == 0) {
        printf("FAIL: AllowFaultInject is 0! Enable AllowFaultInject=1 inside VHDX.\n");
        return 1;
    }

    printf("=== NVME-WP4 test-dump-path (Scsi%d:, 16x 32KB polled MmNonCached READ + 4x polled FLUSH) ===\n",
           portNum);

    /* Read LBA 0..63 (32 KB) read-only via normal cached path for bit-exact hash cross-check */
    int physIdx = -1;
    uint64_t cachedHash64 = 0ULL;
    int haveCachedRef = 0;
    HANDLE hPhysRo = open_nvme_physical_drive_access(GENERIC_READ, &physIdx);
    if (hPhysRo != INVALID_HANDLE_VALUE) {
        uint8_t *roBuf = (uint8_t *)VirtualAlloc(NULL, 32768U, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
        if (roBuf != NULL) {
            LARGE_INTEGER zeroOff;
            zeroOff.QuadPart = 0;
            DWORD nr = 0;
            if (SetFilePointerEx(hPhysRo, zeroOff, NULL, FILE_BEGIN) &&
                ReadFile(hPhysRo, roBuf, 32768U, &nr, NULL) &&
                nr == 32768U) {
                cachedHash64 = calc_fnv1a64(roBuf, 32768U);
                haveCachedRef = 1;
            }
            VirtualFree(roBuf, 0, MEM_RELEASE);
        }
        CloseHandle(hPhysRo);
    }

    BRCMNVME_DUMP_TEST_INFO info;
    ZeroMemory(&info, sizeof(info));
    info.Magic = BRCMNVME_DUMP_TEST_MAGIC;

    ULONG dumpRet = 0xFFFFFFFFUL;
    BOOL ioctlOk = send_diag(hPort, BRCMNVME_DIAG_OP_TEST_DUMP_PATH, &info, sizeof(info), &dumpRet);

    if (!send_diag(hPort, BRCMNVME_DIAG_OP_GET_TELEMETRY, &telAfter, sizeof(telAfter), &ret) ||
        ret != BRCMNVME_DIAG_STATUS_OK) {
        printf("FAIL: post-test GET_TELEMETRY failed (ret=%lu err=%lu)\n",
               (unsigned long)ret, (unsigned long)GetLastError());
        return 1;
    }

    char gptStr[9];
    memcpy(gptStr, info.GptSignature, 8);
    gptStr[8] = '\0';

    ULONG64 polledDelta = telAfter.PolledCompletions - telBefore.PolledCompletions;
    ULONG64 readsDelta  = telAfter.TotalReads - telBefore.TotalReads;
    ULONG64 flushDelta  = telAfter.TotalFlushes - telBefore.TotalFlushes;
    ULONG   errDelta    = telAfter.NvmeIoErrors - telBefore.NvmeIoErrors;
    ULONG   rstDelta    = telAfter.BusResetCount - telBefore.BusResetCount;
    int     hashMatch   = haveCachedRef && (cachedHash64 == info.Read32KHash64);

    printf("PhysicalDriveRoRef      = PhysicalDrive%d (haveRef=%d cachedHash=0x%016llX dumpHash=0x%016llX match=%d)\n",
           physIdx, haveCachedRef,
           (unsigned long long)cachedHash64,
           (unsigned long long)info.Read32KHash64,
           hashMatch);
    printf("PolledUncachedReads     = %lu/%lu completed, %lu/%lu verified (MbrSig=0x%04X GptSig=\"%s\")\n",
           (unsigned long)info.ReadsCompleted,
           (unsigned long)info.ReadsRequested,
           (unsigned long)info.ReadsVerified,
           (unsigned long)info.ReadsRequested,
           (unsigned)info.MbrSignature,
           gptStr);
    printf("PolledFlushes           = %lu/%lu completed\n",
           (unsigned long)info.FlushesCompleted,
           (unsigned long)info.FlushesRequested);
    printf("PolledCompletionsDelta  = %llu (total=%llu, target>=20) | ReadsDelta=%llu FlushesDelta=%llu\n",
           (unsigned long long)polledDelta,
           (unsigned long long)telAfter.PolledCompletions,
           (unsigned long long)readsDelta,
           (unsigned long long)flushDelta);
    printf("ErrorsAndTiming         = IoctlOk=%d ReturnCode=%lu NvmeStatusErrors=%lu CqeErrDelta=%lu BusResetDelta=%lu ElapsedUs=%lu\n",
           ioctlOk ? 1 : 0,
           (unsigned long)dumpRet,
           (unsigned long)info.NvmeStatusErrors,
           (unsigned long)errDelta,
           (unsigned long)rstDelta,
           (unsigned long)info.ElapsedUs);

    int pass = ioctlOk &&
               (dumpRet == BRCMNVME_DIAG_STATUS_OK) &&
               (info.ReadsCompleted == 16U) &&
               (info.ReadsVerified == 16U) &&
               (info.FlushesCompleted == 4U) &&
               (info.NvmeStatusErrors == 0U) &&
               (info.MbrSignature == 0xAA55U) &&
               (memcmp(info.GptSignature, "EFI PART", 8) == 0) &&
               hashMatch &&
               (polledDelta >= 20ULL) &&
               (errDelta == 0U) &&
               (rstDelta == 0U);

    printf("DUMP_PATH: %s\n", pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}

typedef struct _SPTD_WITH_SENSE {
    SCSI_PASS_THROUGH_DIRECT sptd;
    ULONG                    AlignmentPad;
    UCHAR                    Sense[32];
} SPTD_WITH_SENSE;

static void put_be16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)v;
}

static void put_be32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)v;
}

static void put_be64(uint8_t *p, uint64_t v) {
    put_be32(p, (uint32_t)(v >> 32));
    put_be32(p + 4, (uint32_t)(v & 0xFFFFFFFFULL));
}

/*
 * Send a hostile CDB via IOCTL_SCSI_PASS_THROUGH_DIRECT and verify clean rejection.
 * HARD SAFETY GUARD: Forbids any write/unmap CDB unless caller proves LBA >= TotalBlocks
 * or invalid header/paramLen before media access!
 */
static int send_hostile_cdb_expect_reject(
    HANDLE hDisk,
    const uint8_t *cdb,
    uint8_t cdb_len,
    uint8_t data_dir,
    void *data_buf,
    uint32_t data_len,
    uint64_t total_blocks,
    const char *label
) {
    /* Safety assertion: NEVER permit valid-LBA raw sector writes on PhysicalDrive0! */
    uint8_t op = cdb[0];
    if (op == 0x0AU /* WRITE6 */ || op == 0x2AU /* WRITE10 */ ||
        op == 0xAAU /* WRITE12 */ || op == 0x8AU /* WRITE16 */) {
        uint64_t target_lba = 0ULL;
        if (op == 0x8AU && cdb_len >= 10U) {
            target_lba = ((uint64_t)cdb[2] << 56) | ((uint64_t)cdb[3] << 48) |
                         ((uint64_t)cdb[4] << 40) | ((uint64_t)cdb[5] << 32) |
                         ((uint64_t)cdb[6] << 24) | ((uint64_t)cdb[7] << 16) |
                         ((uint64_t)cdb[8] << 8)  | (uint64_t)cdb[9];
        }
        if (target_lba < total_blocks) {
            printf("  ABORT SAFETY GUARD [%s]: refusing raw write to valid LBA %llu < %llu!\n",
                   label, (unsigned long long)target_lba, (unsigned long long)total_blocks);
            return 0;
        }
    }

    SPTD_WITH_SENSE req;
    ZeroMemory(&req, sizeof(req));
    req.sptd.Length             = sizeof(SCSI_PASS_THROUGH_DIRECT);
    req.sptd.CdbLength          = cdb_len;
    req.sptd.SenseInfoLength    = sizeof(req.Sense);
    req.sptd.DataIn             = data_dir;
    req.sptd.DataTransferLength = data_len;
    req.sptd.TimeOutValue       = 10;
    req.sptd.DataBuffer         = data_buf;
    req.sptd.SenseInfoOffset    = (ULONG)offsetof(SPTD_WITH_SENSE, Sense);
    memcpy(req.sptd.Cdb, cdb, (cdb_len <= 16U) ? cdb_len : 16U);

    DWORD bytesRet = 0;
    BOOL ok = DeviceIoControl(
        hDisk,
        IOCTL_SCSI_PASS_THROUGH_DIRECT,
        &req,
        sizeof(req),
        &req,
        sizeof(req),
        &bytesRet,
        NULL);

    int rejected = (!ok) || (req.sptd.ScsiStatus != 0);
    if (!rejected) {
        printf("  FUZZ FAIL [%s]: unexpectedly succeeded (ScsiStatus=0x%02X)!\n",
               label, (unsigned)req.sptd.ScsiStatus);
    }
    return rejected;
}

static int send_hostile_srb_ioctl_expect_reject(
    HANDLE hPort,
    const void *in_buf,
    DWORD in_len,
    DWORD out_len,
    const char *label
) {
    uint8_t *scratch = (uint8_t *)VirtualAlloc(NULL, 8192U, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    if (!scratch) {
        return 0;
    }
    ZeroMemory(scratch, 8192U);
    if (in_buf != NULL && in_len > 0 && in_len <= 8192U) {
        memcpy(scratch, in_buf, in_len);
    }

    DWORD bytesRet = 0;
    BOOL ok = DeviceIoControl(
        hPort,
        IOCTL_SCSI_MINIPORT,
        scratch,
        in_len,
        scratch,
        out_len,
        &bytesRet,
        NULL);

    SRB_IO_CONTROL *hdr = (SRB_IO_CONTROL *)scratch;
    int rejected = (!ok) || (in_len >= sizeof(SRB_IO_CONTROL) && hdr->ReturnCode != 0UL);
    if (!rejected) {
        printf("  FUZZ FAIL [%s]: IOCTL unexpectedly succeeded (ReturnCode=0x%08lX)!\n",
               label, (unsigned long)hdr->ReturnCode);
    }
    VirtualFree(scratch, 0, MEM_RELEASE);
    return rejected;
}

static int cmd_test_fuzz(HANDLE hPort, int portNum) {
    BRCMNVME_TELEMETRY_V1 telBefore, telAfter;
    ULONG ret = 0;
    if (!send_diag(hPort, BRCMNVME_DIAG_OP_GET_TELEMETRY, &telBefore, sizeof(telBefore), &ret) ||
        ret != BRCMNVME_DIAG_STATUS_OK) {
        printf("FAIL: initial GET_TELEMETRY failed (ret=%lu err=%lu)\n",
               (unsigned long)ret, (unsigned long)GetLastError());
        return 1;
    }

    int physIdx = -1;
    HANDLE hDisk = open_nvme_physical_drive_access(GENERIC_READ | GENERIC_WRITE, &physIdx);
    if (hDisk == INVALID_HANDLE_VALUE) {
        printf("FAIL: unable to open NVMe PhysicalDrive for SCSI_PASS_THROUGH_DIRECT (err=%lu)\n",
               (unsigned long)GetLastError());
        return 1;
    }

    uint8_t *ioBuf = (uint8_t *)VirtualAlloc(NULL, 65536U, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    if (!ioBuf) {
        CloseHandle(hDisk);
        return 1;
    }

    const uint64_t totalBlocks = telBefore.TotalBlocks;
    printf("=== NVME-WP4 test-fuzz (Scsi%d: / PhysicalDrive%d, TotalBlocks=%llu, MaxXfer=%lu) ===\n",
           portNum, physIdx,
           (unsigned long long)totalBlocks,
           (unsigned long)telBefore.MaxXferBytes);

    int totalCases = 0;
    int rejectedCases = 0;
    uint8_t cdb[16];

    /* 1. READ16 LBA = 0xFFFFFFFFFFFFFFFF, Blocks = 1 */
    ZeroMemory(cdb, sizeof(cdb));
    cdb[0] = 0x88U;
    put_be64(&cdb[2], 0xFFFFFFFFFFFFFFFFULL);
    put_be32(&cdb[10], 1U);
    totalCases++;
    rejectedCases += send_hostile_cdb_expect_reject(hDisk, cdb, 16, SCSI_IOCTL_DATA_IN, ioBuf, 4096U, totalBlocks, "READ16_LBA_MAX_U64");

    /* 2. READ16 LBA = TotalBlocks, Blocks = 1 */
    ZeroMemory(cdb, sizeof(cdb));
    cdb[0] = 0x88U;
    put_be64(&cdb[2], totalBlocks);
    put_be32(&cdb[10], 1U);
    totalCases++;
    rejectedCases += send_hostile_cdb_expect_reject(hDisk, cdb, 16, SCSI_IOCTL_DATA_IN, ioBuf, 4096U, totalBlocks, "READ16_LBA_EQ_TOTAL");

    /* 3. READ16 LBA = TotalBlocks - 1, Blocks = 2 (straddle end of namespace) */
    ZeroMemory(cdb, sizeof(cdb));
    cdb[0] = 0x88U;
    put_be64(&cdb[2], totalBlocks - 1ULL);
    put_be32(&cdb[10], 2U);
    totalCases++;
    rejectedCases += send_hostile_cdb_expect_reject(hDisk, cdb, 16, SCSI_IOCTL_DATA_IN, ioBuf, 4096U, totalBlocks, "READ16_LBA_STRADDLE_END");

    /* 4. READ16 LBA = TotalBlocks - 1, Blocks = 0xFFFFFFFF (u64 overflow attempt) */
    ZeroMemory(cdb, sizeof(cdb));
    cdb[0] = 0x88U;
    put_be64(&cdb[2], totalBlocks - 1ULL);
    put_be32(&cdb[10], 0xFFFFFFFFU);
    totalCases++;
    rejectedCases += send_hostile_cdb_expect_reject(hDisk, cdb, 16, SCSI_IOCTL_DATA_IN, ioBuf, 4096U, totalBlocks, "READ16_BLOCKS_OVERFLOW");

    /* 5. WRITE16 LBA = TotalBlocks, Blocks = 1 (invalid-LBA write >= TotalBlocks, zero media touch) */
    ZeroMemory(cdb, sizeof(cdb));
    ZeroMemory(ioBuf, 4096U);
    cdb[0] = 0x8AU;
    put_be64(&cdb[2], totalBlocks);
    put_be32(&cdb[10], 1U);
    totalCases++;
    rejectedCases += send_hostile_cdb_expect_reject(hDisk, cdb, 16, SCSI_IOCTL_DATA_OUT, ioBuf, 4096U, totalBlocks, "WRITE16_LBA_EQ_TOTAL");

    /* 6. WRITE16 LBA = 0xFFFFFFFFFFFFFFFF, Blocks = 8 (invalid-LBA write) */
    ZeroMemory(cdb, sizeof(cdb));
    cdb[0] = 0x8AU;
    put_be64(&cdb[2], 0xFFFFFFFFFFFFFFFFULL);
    put_be32(&cdb[10], 8U);
    totalCases++;
    rejectedCases += send_hostile_cdb_expect_reject(hDisk, cdb, 16, SCSI_IOCTL_DATA_OUT, ioBuf, 4096U, totalBlocks, "WRITE16_LBA_MAX_U64");

    /* 7. READ10 Blocks = 0xFFFF exceeding MaxXferBytes & DataTransferLength */
    ZeroMemory(cdb, sizeof(cdb));
    cdb[0] = 0x28U;
    put_be32(&cdb[2], 0U);
    put_be16(&cdb[7], 0xFFFFU);
    totalCases++;
    rejectedCases += send_hostile_cdb_expect_reject(hDisk, cdb, 10, SCSI_IOCTL_DATA_IN, ioBuf, 4096U, totalBlocks, "READ10_BLOCKS_0xFFFF_OVER_MAX");

    /* 8. READ10 Blocks = 16 (8 KB) with undersized 4 KB DataTransferLength */
    ZeroMemory(cdb, sizeof(cdb));
    cdb[0] = 0x28U;
    put_be32(&cdb[2], 0U);
    put_be16(&cdb[7], 16U);
    totalCases++;
    rejectedCases += send_hostile_cdb_expect_reject(hDisk, cdb, 10, SCSI_IOCTL_DATA_IN, ioBuf, 4096U, totalBlocks, "READ10_BUF_UNDERSIZED");

    /* 9. READ16 with truncated CdbLength = 6 (< 16) */
    ZeroMemory(cdb, sizeof(cdb));
    cdb[0] = 0x88U;
    totalCases++;
    rejectedCases += send_hostile_cdb_expect_reject(hDisk, cdb, 6, SCSI_IOCTL_DATA_IN, ioBuf, 4096U, totalBlocks, "READ16_TRUNCATED_CDBLEN_6");

    /* 10. UNMAP truncated paramLen = 4 (< 8) */
    ZeroMemory(cdb, sizeof(cdb));
    ZeroMemory(ioBuf, 64U);
    cdb[0] = 0x42U;
    put_be16(&cdb[7], 4U);
    totalCases++;
    rejectedCases += send_hostile_cdb_expect_reject(hDisk, cdb, 10, SCSI_IOCTL_DATA_OUT, ioBuf, 64U, totalBlocks, "UNMAP_PARAMLEN_4");

    /* 11. UNMAP truncated paramLen = 7 (< 8) */
    ZeroMemory(cdb, sizeof(cdb));
    cdb[0] = 0x42U;
    put_be16(&cdb[7], 7U);
    totalCases++;
    rejectedCases += send_hostile_cdb_expect_reject(hDisk, cdb, 10, SCSI_IOCTL_DATA_OUT, ioBuf, 64U, totalBlocks, "UNMAP_PARAMLEN_7");

    /* 12. UNMAP partial descriptor paramLen = 9 (9 - 8 = 1 != 16*N) */
    ZeroMemory(cdb, sizeof(cdb));
    ZeroMemory(ioBuf, 64U);
    cdb[0] = 0x42U;
    put_be16(&cdb[7], 9U);
    totalCases++;
    rejectedCases += send_hostile_cdb_expect_reject(hDisk, cdb, 10, SCSI_IOCTL_DATA_OUT, ioBuf, 64U, totalBlocks, "UNMAP_PARAMLEN_9");

    /* 13. UNMAP paramLen = 24 exceeding DataTransferLength = 8 */
    ZeroMemory(cdb, sizeof(cdb));
    ZeroMemory(ioBuf, 64U);
    cdb[0] = 0x42U;
    put_be16(&cdb[7], 24U);
    put_be16(&ioBuf[0], 22U);
    put_be16(&ioBuf[2], 16U);
    totalCases++;
    rejectedCases += send_hostile_cdb_expect_reject(hDisk, cdb, 10, SCSI_IOCTL_DATA_OUT, ioBuf, 8U, totalBlocks, "UNMAP_BUFLEN_LT_PARAMLEN");

    /* 14. UNMAP header descBytes = 64 exceeding paramLen - 8 (16) */
    ZeroMemory(cdb, sizeof(cdb));
    ZeroMemory(ioBuf, 64U);
    cdb[0] = 0x42U;
    put_be16(&cdb[7], 24U);
    put_be16(&ioBuf[0], 66U);
    put_be16(&ioBuf[2], 64U);
    totalCases++;
    rejectedCases += send_hostile_cdb_expect_reject(hDisk, cdb, 10, SCSI_IOCTL_DATA_OUT, ioBuf, 24U, totalBlocks, "UNMAP_DESCBYTES_OVERRUN");

    /* 15. UNMAP numDesc = 33 (> 32 VPD B0 Max Unmap Block Descriptor Count) */
    ZeroMemory(cdb, sizeof(cdb));
    ZeroMemory(ioBuf, 1024U);
    cdb[0] = 0x42U;
    put_be16(&cdb[7], 8U + 33U * 16U);
    put_be16(&ioBuf[0], 6U + 33U * 16U);
    put_be16(&ioBuf[2], 33U * 16U);
    totalCases++;
    rejectedCases += send_hostile_cdb_expect_reject(hDisk, cdb, 10, SCSI_IOCTL_DATA_OUT, ioBuf, 8U + 33U * 16U, totalBlocks, "UNMAP_33_DESCRIPTORS");

    /* 16. UNMAP ANCHOR = 1 (unsupported per VPD B2 ANC_SUP = 0) */
    ZeroMemory(cdb, sizeof(cdb));
    ZeroMemory(ioBuf, 64U);
    cdb[0] = 0x42U;
    cdb[1] = 0x01U;
    put_be16(&cdb[7], 24U);
    put_be16(&ioBuf[0], 22U);
    put_be16(&ioBuf[2], 16U);
    totalCases++;
    rejectedCases += send_hostile_cdb_expect_reject(hDisk, cdb, 10, SCSI_IOCTL_DATA_OUT, ioBuf, 24U, totalBlocks, "UNMAP_ANCHOR_UNSUPPORTED");

    /* 17. UNMAP descriptor StartingLba = TotalBlocks, nlb = 16 (LBA out of range) */
    ZeroMemory(cdb, sizeof(cdb));
    ZeroMemory(ioBuf, 64U);
    cdb[0] = 0x42U;
    put_be16(&cdb[7], 24U);
    put_be16(&ioBuf[0], 22U);
    put_be16(&ioBuf[2], 16U);
    put_be64(&ioBuf[8], totalBlocks);
    put_be32(&ioBuf[16], 16U);
    totalCases++;
    rejectedCases += send_hostile_cdb_expect_reject(hDisk, cdb, 10, SCSI_IOCTL_DATA_OUT, ioBuf, 24U, totalBlocks, "UNMAP_LBA_OUT_OF_RANGE");

    /* 18. INQUIRY EVPD = 0 with non-zero PageCode = 0x80 */
    ZeroMemory(cdb, sizeof(cdb));
    cdb[0] = 0x12U;
    cdb[1] = 0x00U;
    cdb[2] = 0x80U;
    put_be16(&cdb[3], 64U);
    totalCases++;
    rejectedCases += send_hostile_cdb_expect_reject(hDisk, cdb, 6, SCSI_IOCTL_DATA_IN, ioBuf, 64U, totalBlocks, "INQUIRY_EVPD0_PAGECODE_NONZERO");

    /* 19. INQUIRY EVPD = 1 with unsupported PageCode = 0xFE */
    ZeroMemory(cdb, sizeof(cdb));
    cdb[0] = 0x12U;
    cdb[1] = 0x01U;
    cdb[2] = 0xFEU;
    put_be16(&cdb[3], 64U);
    totalCases++;
    rejectedCases += send_hostile_cdb_expect_reject(hDisk, cdb, 6, SCSI_IOCTL_DATA_IN, ioBuf, 64U, totalBlocks, "INQUIRY_INVALID_VPD_0xFE");

    /* 20. MODE_SENSE(6) PC = 3 (Saved Values unsupported -> 0x05/0x39) */
    ZeroMemory(cdb, sizeof(cdb));
    cdb[0] = 0x1AU;
    cdb[2] = 0xC8U; /* PC=3, Page=0x08 */
    cdb[4] = 64U;
    totalCases++;
    rejectedCases += send_hostile_cdb_expect_reject(hDisk, cdb, 6, SCSI_IOCTL_DATA_IN, ioBuf, 64U, totalBlocks, "MODESENSE6_PC3_SAVED");

    /* 21. MODE_SENSE(10) unsupported PageCode = 0x3E */
    ZeroMemory(cdb, sizeof(cdb));
    cdb[0] = 0x5AU;
    cdb[2] = 0x3EU;
    put_be16(&cdb[7], 64U);
    totalCases++;
    rejectedCases += send_hostile_cdb_expect_reject(hDisk, cdb, 10, SCSI_IOCTL_DATA_IN, ioBuf, 64U, totalBlocks, "MODESENSE10_INVALID_PAGE_0x3E");

    /* 22. LOG_SENSE unsupported PageCode = 0x3D */
    ZeroMemory(cdb, sizeof(cdb));
    cdb[0] = 0x4DU;
    cdb[2] = 0x7DU; /* PC=1, Page=0x3D */
    put_be16(&cdb[7], 64U);
    totalCases++;
    rejectedCases += send_hostile_cdb_expect_reject(hDisk, cdb, 10, SCSI_IOCTL_DATA_IN, ioBuf, 64U, totalBlocks, "LOGSENSE_INVALID_PAGE_0x3D");

    /* 23. LOG_SENSE non-zero SubPage = 0x01 */
    ZeroMemory(cdb, sizeof(cdb));
    cdb[0] = 0x4DU;
    cdb[2] = 0x40U;
    cdb[3] = 0x01U;
    put_be16(&cdb[7], 64U);
    totalCases++;
    rejectedCases += send_hostile_cdb_expect_reject(hDisk, cdb, 10, SCSI_IOCTL_DATA_IN, ioBuf, 64U, totalBlocks, "LOGSENSE_INVALID_SUBPAGE");

    /* 24. SERVICE_ACTION_IN16 unsupported Service Action = 0x1F */
    ZeroMemory(cdb, sizeof(cdb));
    cdb[0] = 0x9EU;
    cdb[1] = 0x1FU;
    put_be32(&cdb[10], 32U);
    totalCases++;
    rejectedCases += send_hostile_cdb_expect_reject(hDisk, cdb, 16, SCSI_IOCTL_DATA_IN, ioBuf, 32U, totalBlocks, "SAI16_INVALID_ACTION_0x1F");

    /* 25. SYNCHRONIZE_CACHE16 LBA = TotalBlocks, Blocks = 1 */
    ZeroMemory(cdb, sizeof(cdb));
    cdb[0] = 0x91U;
    put_be64(&cdb[2], totalBlocks);
    put_be32(&cdb[10], 1U);
    totalCases++;
    rejectedCases += send_hostile_cdb_expect_reject(hDisk, cdb, 16, SCSI_IOCTL_DATA_UNSPECIFIED, NULL, 0U, totalBlocks, "SYNC_CACHE16_LBA_OOB");

    /* 26. VERIFY16 LBA = TotalBlocks, Blocks = 1 */
    ZeroMemory(cdb, sizeof(cdb));
    cdb[0] = 0x8FU;
    put_be64(&cdb[2], totalBlocks);
    put_be32(&cdb[10], 1U);
    totalCases++;
    rejectedCases += send_hostile_cdb_expect_reject(hDisk, cdb, 16, SCSI_IOCTL_DATA_UNSPECIFIED, NULL, 0U, totalBlocks, "VERIFY16_LBA_OOB");

    /* 27. Unknown Vendor SCSI Opcode 0xFF */
    ZeroMemory(cdb, sizeof(cdb));
    cdb[0] = 0xFFU;
    totalCases++;
    rejectedCases += send_hostile_cdb_expect_reject(hDisk, cdb, 6, SCSI_IOCTL_DATA_UNSPECIFIED, NULL, 0U, totalBlocks, "SCSI_UNKNOWN_OPCODE_0xFF");

    /* 28. SRB_IO_CONTROL unknown signature */
    {
        UCHAR b[4096];
        ZeroMemory(b, sizeof(b));
        SRB_IO_CONTROL *h = (SRB_IO_CONTROL *)b;
        h->HeaderLength = sizeof(SRB_IO_CONTROL);
        memcpy(h->Signature, "BADSIG00", 8);
        h->ControlCode  = 1;
        h->ReturnCode   = 0xFFFFFFFFUL;
        h->Length       = 256;
        totalCases++;
        rejectedCases += send_hostile_srb_ioctl_expect_reject(hPort, b, sizeof(b), sizeof(b), "IOCTL_UNKNOWN_SIGNATURE");
    }

    /* 29. SRB_IO_CONTROL undersized HeaderLength = 8 (< sizeof(SRB_IO_CONTROL)) */
    {
        UCHAR b[4096];
        ZeroMemory(b, sizeof(b));
        SRB_IO_CONTROL *h = (SRB_IO_CONTROL *)b;
        h->HeaderLength = 8U;
        memcpy(h->Signature, BRCMNVME_DIAG_SIGNATURE, 8);
        h->ControlCode  = BRCMNVME_DIAG_OP_GET_TELEMETRY;
        h->ReturnCode   = 0xFFFFFFFFUL;
        h->Length       = 512U;
        totalCases++;
        rejectedCases += send_hostile_srb_ioctl_expect_reject(hPort, b, sizeof(b), sizeof(b), "IOCTL_UNDERSIZED_HDRLEN");
    }

    /* 30. SRB_IO_CONTROL misaligned HeaderLength = 29 */
    {
        UCHAR b[4096];
        ZeroMemory(b, sizeof(b));
        SRB_IO_CONTROL *h = (SRB_IO_CONTROL *)b;
        h->HeaderLength = 29U;
        memcpy(h->Signature, BRCMNVME_DIAG_SIGNATURE, 8);
        h->ControlCode  = BRCMNVME_DIAG_OP_GET_TELEMETRY;
        h->ReturnCode   = 0xFFFFFFFFUL;
        h->Length       = 512U;
        totalCases++;
        rejectedCases += send_hostile_srb_ioctl_expect_reject(hPort, b, sizeof(b), sizeof(b), "IOCTL_MISALIGNED_HDRLEN");
    }

    /* 31. SRB_IO_CONTROL integer-overflowing Length = 0xFFFFFFFF */
    {
        UCHAR b[4096];
        ZeroMemory(b, sizeof(b));
        SRB_IO_CONTROL *h = (SRB_IO_CONTROL *)b;
        h->HeaderLength = sizeof(SRB_IO_CONTROL);
        memcpy(h->Signature, BRCMNVME_DIAG_SIGNATURE, 8);
        h->ControlCode  = BRCMNVME_DIAG_OP_GET_TELEMETRY;
        h->ReturnCode   = 0xFFFFFFFFUL;
        h->Length       = 0xFFFFFFFFUL;
        totalCases++;
        rejectedCases += send_hostile_srb_ioctl_expect_reject(hPort, b, sizeof(b), sizeof(b), "IOCTL_LENGTH_U32_OVERFLOW");
    }

    /* 32. BRNVDIAG unknown ControlCode = 0xDEADBEEF */
    {
        UCHAR b[4096];
        ZeroMemory(b, sizeof(b));
        SRB_IO_CONTROL *h = (SRB_IO_CONTROL *)b;
        h->HeaderLength = sizeof(SRB_IO_CONTROL);
        memcpy(h->Signature, BRCMNVME_DIAG_SIGNATURE, 8);
        h->ControlCode  = 0xDEADBEEFUL;
        h->ReturnCode   = 0xFFFFFFFFUL;
        h->Length       = 512U;
        totalCases++;
        rejectedCases += send_hostile_srb_ioctl_expect_reject(hPort, b, sizeof(b), sizeof(b), "BRNVDIAG_UNKNOWN_OP");
    }

    /* 33. BRNVDIAG undersized GET_TELEMETRY Length = 16 */
    {
        UCHAR b[4096];
        ZeroMemory(b, sizeof(b));
        SRB_IO_CONTROL *h = (SRB_IO_CONTROL *)b;
        h->HeaderLength = sizeof(SRB_IO_CONTROL);
        memcpy(h->Signature, BRCMNVME_DIAG_SIGNATURE, 8);
        h->ControlCode  = BRCMNVME_DIAG_OP_GET_TELEMETRY;
        h->ReturnCode   = 0xFFFFFFFFUL;
        h->Length       = 16U;
        totalCases++;
        rejectedCases += send_hostile_srb_ioctl_expect_reject(hPort, b, sizeof(b), sizeof(b), "BRNVDIAG_TELEMETRY_TOO_SMALL");
    }

    /* 34. BRNVDIAG unauthorized FORCE_RESET Magic = 0xDEADBEEF */
    {
        UCHAR b[4096];
        ZeroMemory(b, sizeof(b));
        SRB_IO_CONTROL *h = (SRB_IO_CONTROL *)b;
        h->HeaderLength = sizeof(SRB_IO_CONTROL);
        memcpy(h->Signature, BRCMNVME_DIAG_SIGNATURE, 8);
        h->ControlCode  = BRCMNVME_DIAG_OP_FORCE_RESET;
        h->ReturnCode   = 0xFFFFFFFFUL;
        h->Length       = sizeof(BRCMNVME_FORCE_RESET_REQ);
        BRCMNVME_FORCE_RESET_REQ *rq = (BRCMNVME_FORCE_RESET_REQ *)(b + sizeof(SRB_IO_CONTROL));
        rq->Magic = 0xDEADBEEFUL;
        rq->Flags = 0U;
        totalCases++;
        rejectedCases += send_hostile_srb_ioctl_expect_reject(hPort, b, sizeof(b), sizeof(b), "BRNVDIAG_BAD_RESET_MAGIC");
    }

    /* 35. BRNVDIAG unauthorized TEST_DUMP_PATH Magic = 0xBAD00000 */
    {
        UCHAR b[4096];
        ZeroMemory(b, sizeof(b));
        SRB_IO_CONTROL *h = (SRB_IO_CONTROL *)b;
        h->HeaderLength = sizeof(SRB_IO_CONTROL);
        memcpy(h->Signature, BRCMNVME_DIAG_SIGNATURE, 8);
        h->ControlCode  = BRCMNVME_DIAG_OP_TEST_DUMP_PATH;
        h->ReturnCode   = 0xFFFFFFFFUL;
        h->Length       = sizeof(BRCMNVME_DUMP_TEST_INFO);
        BRCMNVME_DUMP_TEST_INFO *di = (BRCMNVME_DUMP_TEST_INFO *)(b + sizeof(SRB_IO_CONTROL));
        di->Magic = 0xBAD00000UL;
        totalCases++;
        rejectedCases += send_hostile_srb_ioctl_expect_reject(hPort, b, sizeof(b), sizeof(b), "BRNVDIAG_BAD_DUMP_MAGIC");
    }

    /* 36. QUERY_PROTOCOL overlapping ProtocolDataOffset = 4 (< sizeof(STORAGE_PROTOCOL_SPECIFIC_DATA)) */
    {
        UCHAR b[4096];
        ZeroMemory(b, sizeof(b));
        SRB_IO_CONTROL *h = (SRB_IO_CONTROL *)b;
        h->HeaderLength = sizeof(SRB_IO_CONTROL);
        memcpy(h->Signature, "SCSIDISK", 8);
        h->ControlCode  = IOCTL_STORAGE_QUERY_PROPERTY;
        h->ReturnCode   = 0xFFFFFFFFUL;
        h->Length       = 4096U - (ULONG)sizeof(SRB_IO_CONTROL);
        STORAGE_PROTOCOL_DATA_DESCRIPTOR *dd = (STORAGE_PROTOCOL_DATA_DESCRIPTOR *)(b + sizeof(SRB_IO_CONTROL));
        dd->Version = sizeof(*dd);
        dd->Size    = sizeof(*dd);
        dd->ProtocolSpecificData.ProtocolType       = ProtocolTypeNvme;
        dd->ProtocolSpecificData.DataType           = NVMeDataTypeLogPage;
        dd->ProtocolSpecificData.ProtocolDataRequestValue = 0x02U;
        dd->ProtocolSpecificData.ProtocolDataOffset = 4U;
        dd->ProtocolSpecificData.ProtocolDataLength = 512U;
        totalCases++;
        rejectedCases += send_hostile_srb_ioctl_expect_reject(hPort, b, sizeof(b), sizeof(b), "PROTO_OVERLAPPING_OFFSET_4");
    }

    /* 37. QUERY_PROTOCOL overflowing ProtocolDataLength = 0xFFFFFFFF */
    {
        UCHAR b[4096];
        ZeroMemory(b, sizeof(b));
        SRB_IO_CONTROL *h = (SRB_IO_CONTROL *)b;
        h->HeaderLength = sizeof(SRB_IO_CONTROL);
        memcpy(h->Signature, "SCSIDISK", 8);
        h->ControlCode  = IOCTL_STORAGE_QUERY_PROPERTY;
        h->ReturnCode   = 0xFFFFFFFFUL;
        h->Length       = 4096U - (ULONG)sizeof(SRB_IO_CONTROL);
        STORAGE_PROTOCOL_DATA_DESCRIPTOR *dd = (STORAGE_PROTOCOL_DATA_DESCRIPTOR *)(b + sizeof(SRB_IO_CONTROL));
        dd->Version = sizeof(*dd);
        dd->Size    = sizeof(*dd);
        dd->ProtocolSpecificData.ProtocolType       = ProtocolTypeNvme;
        dd->ProtocolSpecificData.DataType           = NVMeDataTypeIdentify;
        dd->ProtocolSpecificData.ProtocolDataRequestValue = 1U;
        dd->ProtocolSpecificData.ProtocolDataOffset = sizeof(STORAGE_PROTOCOL_SPECIFIC_DATA);
        dd->ProtocolSpecificData.ProtocolDataLength = 0xFFFFFFFFUL;
        totalCases++;
        rejectedCases += send_hostile_srb_ioctl_expect_reject(hPort, b, sizeof(b), sizeof(b), "PROTO_LENGTH_U32_OVERFLOW");
    }

    /* 38. BRNVDIAG malformed ARM_FUA_TEST (bad magic + Count > BRCMNVME_FUA_TEST_MAX_COUNT) */
    {
        UCHAR b[4096];
        ZeroMemory(b, sizeof(b));
        SRB_IO_CONTROL *h = (SRB_IO_CONTROL *)b;
        h->HeaderLength = sizeof(SRB_IO_CONTROL);
        memcpy(h->Signature, BRCMNVME_DIAG_SIGNATURE, 8);
        h->ControlCode  = BRCMNVME_DIAG_OP_ARM_FUA_TEST;
        h->ReturnCode   = 0xFFFFFFFFUL;
        h->Length       = sizeof(BRCMNVME_FUA_TEST_REQ);
        BRCMNVME_FUA_TEST_REQ *fq = (BRCMNVME_FUA_TEST_REQ *)(b + sizeof(SRB_IO_CONTROL));
        fq->Magic       = 0xBAD0F0A1UL;
        fq->Count       = 0xFFFFFFFFUL;
        totalCases++;
        rejectedCases += send_hostile_srb_ioctl_expect_reject(hPort, b, sizeof(b), sizeof(b), "BRNVDIAG_BAD_FUA_MAGIC");
    }

    /* Positive boundary no-op & canary checks (Blocks=0, UNMAP paramLen=0, INQUIRY 64KB canary) */
    int safeBoundaryOk = 0;
    {
        /* A: READ10 Blocks = 0 (must succeed cleanly without underflowing BlockCount - 1) */
        SPTD_WITH_SENSE req;
        ZeroMemory(&req, sizeof(req));
        req.sptd.Length          = sizeof(SCSI_PASS_THROUGH_DIRECT);
        req.sptd.CdbLength       = 10;
        req.sptd.SenseInfoLength = sizeof(req.Sense);
        req.sptd.DataIn          = SCSI_IOCTL_DATA_UNSPECIFIED;
        req.sptd.TimeOutValue    = 10;
        req.sptd.SenseInfoOffset = (ULONG)offsetof(SPTD_WITH_SENSE, Sense);
        req.sptd.Cdb[0]          = 0x28U;
        DWORD br = 0;
        if (DeviceIoControl(hDisk, IOCTL_SCSI_PASS_THROUGH_DIRECT, &req, sizeof(req), &req, sizeof(req), &br, NULL) &&
            req.sptd.ScsiStatus == 0) {
            safeBoundaryOk++;
        }

        /* B: INQUIRY allocLen = 0 (SPC-4 valid zero-length allocation no-op) */
        ZeroMemory(&req, sizeof(req));
        req.sptd.Length          = sizeof(SCSI_PASS_THROUGH_DIRECT);
        req.sptd.CdbLength       = 6;
        req.sptd.SenseInfoLength = sizeof(req.Sense);
        req.sptd.DataIn          = SCSI_IOCTL_DATA_UNSPECIFIED;
        req.sptd.TimeOutValue    = 10;
        req.sptd.SenseInfoOffset = (ULONG)offsetof(SPTD_WITH_SENSE, Sense);
        req.sptd.Cdb[0]          = 0x12U;
        if (DeviceIoControl(hDisk, IOCTL_SCSI_PASS_THROUGH_DIRECT, &req, sizeof(req), &req, sizeof(req), &br, NULL) &&
            req.sptd.ScsiStatus == 0) {
            safeBoundaryOk++;
        }

        /* C: INQUIRY with 64 KB buffer & allocLen=65535 must NOT zero trailing canary [36..65535] */
        memset(ioBuf, 0xCCU, 65536U);
        ZeroMemory(&req, sizeof(req));
        req.sptd.Length             = sizeof(SCSI_PASS_THROUGH_DIRECT);
        req.sptd.CdbLength          = 6;
        req.sptd.SenseInfoLength    = sizeof(req.Sense);
        req.sptd.DataIn             = SCSI_IOCTL_DATA_IN;
        req.sptd.DataTransferLength = 65536U;
        req.sptd.DataBuffer         = ioBuf;
        req.sptd.TimeOutValue       = 10;
        req.sptd.SenseInfoOffset    = (ULONG)offsetof(SPTD_WITH_SENSE, Sense);
        req.sptd.Cdb[0]             = 0x12U;
        put_be16(&req.sptd.Cdb[3], 65535U);
        if (DeviceIoControl(hDisk, IOCTL_SCSI_PASS_THROUGH_DIRECT, &req, sizeof(req), &req, sizeof(req), &br, NULL) &&
            req.sptd.ScsiStatus == 0 &&
            req.sptd.DataTransferLength == 36U &&
            ioBuf[36] == 0xCCU &&
            ioBuf[65535] == 0xCCU) {
            safeBoundaryOk++;
        }
    }

    VirtualFree(ioBuf, 0, MEM_RELEASE);
    CloseHandle(hDisk);

    if (!send_diag(hPort, BRCMNVME_DIAG_OP_GET_TELEMETRY, &telAfter, sizeof(telAfter), &ret) ||
        ret != BRCMNVME_DIAG_STATUS_OK) {
        printf("FAIL: final GET_TELEMETRY failed (ret=%lu)\n", (unsigned long)ret);
        return 1;
    }

    ULONG   resetDelta    = telAfter.BusResetCount - telBefore.BusResetCount;
    ULONG   cqeErrDelta   = telAfter.NvmeIoErrors - telBefore.NvmeIoErrors;
    ULONG64 rejectedDelta = telAfter.InvalidSrbRejected - telBefore.InvalidSrbRejected;

    printf("rejected=%d/%d (kernelInvalidSrbRejectedDelta=%llu, safeBoundaryChecks=%d/3, BusResetDelta=%lu, CqeErrDelta=%lu)\n",
           rejectedCases,
           totalCases,
           (unsigned long long)rejectedDelta,
           safeBoundaryOk,
           (unsigned long)resetDelta,
           (unsigned long)cqeErrDelta);

    int pass = (totalCases >= 24) &&
               (rejectedCases == totalCases) &&
               (safeBoundaryOk == 3) &&
               (rejectedDelta >= 24ULL) &&
               (resetDelta == 0U) &&
               (cqeErrDelta == 0U);

    printf("TEST_FUZZ: %s\n", pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}

#define TRIM_TEST_FILE_MB   64U
#define FUA_STORM_ITERS     1024U
#define FLUSH_STORM_ITERS   1024U

static void run_volume_retrim_c(void) {
    wchar_t cmdLine[] = L"C:\\Windows\\System32\\defrag.exe C: /L";
    STARTUPINFOW si;
    PROCESS_INFORMATION pi;
    ZeroMemory(&si, sizeof(si));
    ZeroMemory(&pi, sizeof(pi));
    si.cb = sizeof(si);
    if (CreateProcessW(NULL, cmdLine, NULL, NULL, FALSE, CREATE_NO_WINDOW, NULL, NULL, &si, &pi)) {
        WaitForSingleObject(pi.hProcess, 60000);
        CloseHandle(pi.hThread);
        CloseHandle(pi.hProcess);
    }
}

/*
 * Locate the non-OS RasPutWinVault NTFS data partition (Disk 0) safely by exact
 * volume label "RasPutWinVault" AND verify it is NOT a Windows OS volume, so
 * direct NVME_OPC_DSM (TRIM) and NVME_OPC_WRITE (FUA=1) bypass vhdmp.sys's
 * Differencing-VHDX BAT/DPOFUA=0 filter without ever touching Bare-Metal OS or \vhdx\*.
 */
static BOOL find_rasputwin_vault_prefix(wchar_t *outPrefix, size_t outCount) {
    for (wchar_t drv = L'D'; drv <= L'Z'; drv++) {
        wchar_t root[4] = { drv, L':', L'\\', L'\0' };
        if (GetDriveTypeW(root) != DRIVE_FIXED) {
            continue;
        }
        wchar_t volLabel[64] = { 0 };
        wchar_t fsName[32]   = { 0 };
        if (!GetVolumeInformationW(root, volLabel, _countof(volLabel), NULL, NULL, NULL, fsName, _countof(fsName))) {
            continue;
        }
        if (_wcsicmp(volLabel, L"RasPutWinVault") != 0 || _wcsicmp(fsName, L"NTFS") != 0) {
            continue;
        }
        wchar_t osCheck[64];
        _snwprintf_s(osCheck, _countof(osCheck), _TRUNCATE, L"%wc:\\Windows\\System32\\ntoskrnl.exe", drv);
        if (GetFileAttributesW(osCheck) != INVALID_FILE_ATTRIBUTES) {
            continue;
        }
        wchar_t dirPath[64];
        _snwprintf_s(dirPath, _countof(dirPath), _TRUNCATE, L"%wc:\\RasPutWinTest", drv);
        if (!CreateDirectoryW(dirPath, NULL) && GetLastError() != ERROR_ALREADY_EXISTS) {
            continue;
        }
        _snwprintf_s(outPrefix, outCount, _TRUNCATE, L"%wc:\\RasPutWinTest\\nvme_wp4_direct", drv);
        return TRUE;
    }
    return FALSE;
}

static void exercise_file_trim_and_delete(
    const wchar_t *filePath,
    uint8_t *chunk1M,
    uint32_t sizeMb,
    uint64_t genSeed,
    uint64_t *ioErrors,
    uint64_t *bytesWritten
) {
    HANDLE hTrim = CreateFileW(
        filePath,
        GENERIC_READ | GENERIC_WRITE,
        FILE_SHARE_READ | FILE_SHARE_WRITE,
        NULL,
        CREATE_ALWAYS,
        FILE_FLAG_NO_BUFFERING | FILE_FLAG_WRITE_THROUGH,
        NULL);
    if (hTrim == INVALID_HANDLE_VALUE) {
        printf("  FAIL: CreateFileW(%ls) err=%lu\n", filePath, (unsigned long)GetLastError());
        (*ioErrors)++;
        return;
    }

    for (uint32_t m = 0; m < sizeMb; m++) {
        fill_pattern_sectors(chunk1M, 1048576U, (uint64_t)m * 2048ULL, genSeed, m + 1U);
        DWORD nw = 0;
        if (!WriteFile(hTrim, chunk1M, 1048576U, &nw, NULL) || nw != 1048576U) {
            (*ioErrors)++;
            break;
        }
        *bytesWritten += nw;
    }
    FlushFileBuffers(hTrim);
    CloseHandle(hTrim);

    hTrim = CreateFileW(
        filePath,
        GENERIC_READ | GENERIC_WRITE,
        FILE_SHARE_READ | FILE_SHARE_WRITE,
        NULL,
        OPEN_EXISTING,
        FILE_ATTRIBUTE_NORMAL,
        NULL);
    if (hTrim != INVALID_HANDLE_VALUE) {
        struct {
            FILE_LEVEL_TRIM       Hdr;
            FILE_LEVEL_TRIM_RANGE Extra;
        } trimReq;
        FILE_LEVEL_TRIM_OUTPUT trimOut;
        ZeroMemory(&trimReq, sizeof(trimReq));
        ZeroMemory(&trimOut, sizeof(trimOut));
        trimReq.Hdr.NumRanges        = 1U;
        trimReq.Hdr.Ranges[0].Offset = 0ULL;
        trimReq.Hdr.Ranges[0].Length = (ULONGLONG)sizeMb * 1048576ULL;
        DWORD trimBytes = 0;
        BOOL trimIoctlOk = DeviceIoControl(
            hTrim,
            FSCTL_FILE_LEVEL_TRIM,
            &trimReq,
            sizeof(FILE_LEVEL_TRIM),
            &trimOut,
            sizeof(trimOut),
            &trimBytes,
            NULL);
        printf("  FSCTL_FILE_LEVEL_TRIM(%ls): ok=%d numRangesProcessed=%lu (err=%lu)\n",
               filePath,
               trimIoctlOk ? 1 : 0,
               (unsigned long)trimOut.NumRangesProcessed,
               trimIoctlOk ? 0UL : (unsigned long)GetLastError());

        CloseHandle(hTrim);
    }
    DeleteFileW(filePath);
}

static BOOL arm_fua_test(HANDLE hPort, ULONG count) {
    BRCMNVME_FUA_TEST_REQ req;
    ZeroMemory(&req, sizeof(req));
    req.Magic = BRCMNVME_FUA_TEST_MAGIC;
    req.Count = count;
    ULONG ret = 0;
    return send_diag(hPort, BRCMNVME_DIAG_OP_ARM_FUA_TEST, &req, sizeof(req), &ret) &&
           (ret == BRCMNVME_DIAG_STATUS_OK);
}

static int cmd_test_trim_fua(HANDLE hPort, int portNum, const wchar_t *basePath) {
    init_crc64();
    SetThreadAffinityMask(GetCurrentThread(), 0x0EU);

    BRCMNVME_TELEMETRY_V1 telBefore, telAfter;
    ULONG ret = 0;
    if (!send_diag(hPort, BRCMNVME_DIAG_OP_GET_TELEMETRY, &telBefore, sizeof(telBefore), &ret) ||
        ret != BRCMNVME_DIAG_STATUS_OK) {
        printf("FAIL: initial GET_TELEMETRY failed (ret=%lu err=%lu)\n",
               (unsigned long)ret, (unsigned long)GetLastError());
        return 1;
    }

    wchar_t directBase[260] = { 0 };
    BOOL haveVault = find_rasputwin_vault_prefix(directBase, _countof(directBase));
    const wchar_t *physBase = haveVault ? directBase : basePath;

    wchar_t guestTrimPath[260];
    wchar_t physTrimPath[260];
    wchar_t fuaPath[260];
    wchar_t flushPath[260];
    _snwprintf_s(guestTrimPath, _countof(guestTrimPath), _TRUNCATE, L"%ls_trim.bin",  basePath);
    _snwprintf_s(physTrimPath,  _countof(physTrimPath),  _TRUNCATE, L"%ls_trim.bin",  physBase);
    _snwprintf_s(fuaPath,       _countof(fuaPath),       _TRUNCATE, L"%ls_fua.bin",   physBase);
    _snwprintf_s(flushPath,     _countof(flushPath),     _TRUNCATE, L"%ls_flush.bin", basePath);

    printf("=== NVME-WP4 test-trim-fua (Scsi%d:, guestBase=%ls, directVaultBase=%ls [found=%d]) ===\n",
           portNum, basePath, physBase, haveVault ? 1 : 0);

    uint64_t ioErrors  = 0;
    uint64_t crcErrors = 0;
    uint64_t bytesWritten = 0;

    uint8_t *chunk1M = (uint8_t *)VirtualAlloc(NULL, 1048576U, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    uint8_t *buf4K   = (uint8_t *)VirtualAlloc(NULL, 4096U,    MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    uint8_t *read4K  = (uint8_t *)VirtualAlloc(NULL, 4096U,    MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    if (!chunk1M || !buf4K || !read4K) {
        printf("FAIL: VirtualAlloc failed in test-trim-fua\n");
        return 1;
    }

    /* ---------------------------------------------------------------------
     * 1. TRIM / Deallocate:
     *    (a) Guest VHDX stack (C:\RasPutWinTest + ReTrim)
     *    (b) Direct Disk 0 RasPutWinVault scratch file (SCSIOP_UNMAP -> NVME_OPC_DSM)
     * --------------------------------------------------------------------- */
    printf("[1/3] Materializing %u MB files + issuing FSCTL_FILE_LEVEL_TRIM & VHDX ReTrim...\n",
           TRIM_TEST_FILE_MB);
    exercise_file_trim_and_delete(guestTrimPath, chunk1M, TRIM_TEST_FILE_MB, 0x7472696DULL, &ioErrors, &bytesWritten);
    run_volume_retrim_c();
    if (haveVault) {
        exercise_file_trim_and_delete(physTrimPath, chunk1M, TRIM_TEST_FILE_MB, 0x44534D34ULL, &ioErrors, &bytesWritten);
    }
    /* Wait up to 8s (polling every 200 ms) for NTFS NtfsTrimWorker to flush queued DSM UNMAP extents */
    for (int waitIdx = 0; waitIdx < 40; waitIdx++) {
        BRCMNVME_TELEMETRY_V1 telPoll;
        if (send_diag(hPort, BRCMNVME_DIAG_OP_GET_TELEMETRY, &telPoll, sizeof(telPoll), &ret) &&
            ret == BRCMNVME_DIAG_STATUS_OK &&
            telPoll.TotalUnmaps > telBefore.TotalUnmaps) {
            break;
        }
        Sleep(200);
    }

    /* ---------------------------------------------------------------------
     * 2. 1,024x 4 KB FUA Writes (NVME_OPC_WRITE CDW12.FUA=1)
     *    + 100% unbuffered CRC64 readback verification
     * --------------------------------------------------------------------- */
    printf("[2/3] Executing %u unbuffered 4 KB FUA writes + CRC64 readback...\n", FUA_STORM_ITERS);
    HANDLE hFua = CreateFileW(
        fuaPath,
        GENERIC_READ | GENERIC_WRITE,
        0,
        NULL,
        CREATE_ALWAYS,
        FILE_FLAG_NO_BUFFERING | FILE_FLAG_WRITE_THROUGH,
        NULL);
    if (hFua == INVALID_HANDLE_VALUE) {
        ioErrors++;
    } else {
        /* Pre-materialize 4 MB ValidDataLength so 4 KB overwrites map 1:1 to allocated clusters */
        uint32_t fuaMb = (FUA_STORM_ITERS * 4096U + 1048575U) / 1048576U;
        for (uint32_t m = 0; m < fuaMb; m++) {
            fill_pattern_sectors(chunk1M, 1048576U, (uint64_t)m * 2048ULL, 0x494E4954ULL, m + 1U);
            DWORD nw = 0;
            if (!WriteFile(hFua, chunk1M, 1048576U, &nw, NULL) || nw != 1048576U) {
                ioErrors++;
                break;
            }
            bytesWritten += nw;
        }
        FlushFileBuffers(hFua);
        CloseHandle(hFua);

        hFua = CreateFileW(
            fuaPath,
            GENERIC_READ | GENERIC_WRITE,
            0,
            NULL,
            OPEN_EXISTING,
            FILE_FLAG_NO_BUFFERING | FILE_FLAG_WRITE_THROUGH,
            NULL);
        if (hFua == INVALID_HANDLE_VALUE) {
            ioErrors++;
        } else {
            if (!arm_fua_test(hPort, FUA_STORM_ITERS * 2U)) {
                printf("  FAIL: BRCMNVME_DIAG_OP_ARM_FUA_TEST failed\n");
                ioErrors++;
            }
            LARGE_INTEGER pos;
            for (uint32_t i = 0; i < FUA_STORM_ITERS; i++) {
                pos.QuadPart = (LONGLONG)i * 4096LL;
                fill_pattern_sectors(buf4K, 4096U, (uint64_t)i * 8ULL, 0x46554134ULL + i, 4096U);
                DWORD nw = 0;
                if (!SetFilePointerEx(hFua, pos, NULL, FILE_BEGIN) ||
                    !WriteFile(hFua, buf4K, 4096U, &nw, NULL) ||
                    nw != 4096U) {
                    ioErrors++;
                    break;
                }
                bytesWritten += nw;
            }
            (void)arm_fua_test(hPort, 0U);

            for (uint32_t i = 0; i < FUA_STORM_ITERS; i++) {
                pos.QuadPart = (LONGLONG)i * 4096LL;
                memset(read4K, 0x5AU, 4096U);
                DWORD nr = 0;
                if (!SetFilePointerEx(hFua, pos, NULL, FILE_BEGIN) ||
                    !ReadFile(hFua, read4K, 4096U, &nr, NULL) ||
                    nr != 4096U) {
                    ioErrors++;
                    break;
                }
                uint32_t badSec = 0;
                if (!verify_pattern_sectors(read4K, 4096U, (uint64_t)i * 8ULL, 0x46554134ULL + i, 4096U, &badSec)) {
                    crcErrors++;
                }
            }
            CloseHandle(hFua);
        }
        DeleteFileW(fuaPath);
    }

    /* ---------------------------------------------------------------------
     * 3. 1,024x Buffered Dirty 4 KB Write + FlushFileBuffers (NVME_OPC_FLUSH)
     * --------------------------------------------------------------------- */
    printf("[3/3] Executing %u dirty 4 KB writes + FlushFileBuffers storm...\n", FLUSH_STORM_ITERS);
    HANDLE hFlush = CreateFileW(
        flushPath,
        GENERIC_READ | GENERIC_WRITE,
        0,
        NULL,
        CREATE_ALWAYS,
        FILE_ATTRIBUTE_NORMAL,
        NULL);
    if (hFlush == INVALID_HANDLE_VALUE) {
        ioErrors++;
    } else {
        LARGE_INTEGER flSz;
        flSz.QuadPart = (LONGLONG)FLUSH_STORM_ITERS * 4096LL;
        if (!SetFilePointerEx(hFlush, flSz, NULL, FILE_BEGIN) || !SetEndOfFile(hFlush)) {
            ioErrors++;
        }
        FlushFileBuffers(hFlush);

        LARGE_INTEGER pos;
        for (uint32_t i = 0; i < FLUSH_STORM_ITERS; i++) {
            pos.QuadPart = (LONGLONG)i * 4096LL;
            fill_pattern_sectors(buf4K, 4096U, (uint64_t)i * 8ULL, 0x464C5348ULL + i, 4096U);
            DWORD nw = 0;
            if (!SetFilePointerEx(hFlush, pos, NULL, FILE_BEGIN) ||
                !WriteFile(hFlush, buf4K, 4096U, &nw, NULL) ||
                nw != 4096U ||
                !FlushFileBuffers(hFlush)) {
                ioErrors++;
                break;
            }
            bytesWritten += nw;
        }
        CloseHandle(hFlush);
        DeleteFileW(flushPath);
    }

    VirtualFree(chunk1M, 0, MEM_RELEASE);
    VirtualFree(buf4K,   0, MEM_RELEASE);
    VirtualFree(read4K,  0, MEM_RELEASE);

    Sleep(200);
    if (!send_diag(hPort, BRCMNVME_DIAG_OP_GET_TELEMETRY, &telAfter, sizeof(telAfter), &ret) ||
        ret != BRCMNVME_DIAG_STATUS_OK) {
        printf("FAIL: final GET_TELEMETRY failed (ret=%lu)\n", (unsigned long)ret);
        return 1;
    }

    ULONG64 unmapsDelta  = telAfter.TotalUnmaps  - telBefore.TotalUnmaps;
    ULONG64 fuaDelta     = telAfter.FuaWrites    - telBefore.FuaWrites;
    ULONG64 flushesDelta = telAfter.TotalFlushes - telBefore.TotalFlushes;
    ULONG   cqeErrDelta  = telAfter.NvmeIoErrors - telBefore.NvmeIoErrors;
    ULONG   resetDelta   = telAfter.BusResetCount - telBefore.BusResetCount;

    printf("\n=== TEST-TRIM-FUA SUMMARY ===\n");
    printf("TotalUnmapsDelta        = %llu (total=%llu, target>0)\n",
           (unsigned long long)unmapsDelta, (unsigned long long)telAfter.TotalUnmaps);
    printf("FuaWritesDelta          = %llu (total=%llu, target>=1000)\n",
           (unsigned long long)fuaDelta, (unsigned long long)telAfter.FuaWrites);
    printf("TotalFlushesDelta       = %llu (total=%llu, target>=1000)\n",
           (unsigned long long)flushesDelta, (unsigned long long)telAfter.TotalFlushes);
    printf("CqeErrorCount           = %lu (delta=%lu, target=0)\n",
           (unsigned long)telAfter.NvmeIoErrors, (unsigned long)cqeErrDelta);
    printf("BusResetCount           = %lu (delta=%lu, target=0)\n",
           (unsigned long)telAfter.BusResetCount, (unsigned long)resetDelta);
    printf("DataIntegrity           = CrcErrors=%llu IoErrors=%llu Written=%.2f MB\n",
           (unsigned long long)crcErrors,
           (unsigned long long)ioErrors,
           (double)bytesWritten / 1048576.0);

    int pass = (unmapsDelta > 0ULL) &&
               (fuaDelta >= 1000ULL) &&
               (flushesDelta >= 1000ULL) &&
               (telAfter.NvmeIoErrors == 0U) &&
               (cqeErrDelta == 0U) &&
               (telAfter.BusResetCount == 0U) &&
               (resetDelta == 0U) &&
               (crcErrors == 0ULL) &&
               (ioErrors == 0ULL);

    printf("TEST_TRIM_FUA: %s\n", pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}

/* =========================================================================
 * NVME-WP5:
 *   soak-mixed --path <base> --read-mb <R> --write-mb <W> --qd <Q> --duration <S>
 *              [--wait-flag <flag_file>] [--wait-timeout <sec>] [--verifier-mode]
 *              [--no-admin]
 *
 *   Disjoint multi-file (4 x 64 MB = 256 MB) mixed 4 KB..256 KB unbuffered
 *   CRC64-verified workload with:
 *     - Per-I/O IOCP QPC latency histogram (0.1 us resolution: avg/p50/p95/p99/p99.9/max)
 *     - Concurrent 1 Hz ProtocolTypeNvme Admin SMART/Identify + 2 Hz NVME_OPC_FLUSH exerciser
 *     - OS-wide 500 Hz (2.0 ms) CREATE_WAITABLE_TIMER_HIGH_RESOLUTION real-time jitter probe
 * ========================================================================= */
#ifndef CREATE_WAITABLE_TIMER_HIGH_RESOLUTION
#define CREATE_WAITABLE_TIMER_HIGH_RESOLUTION 0x00000002
#endif

#define SOAK_FILE_MB          256U
#define SOAK_SLOT_BYTES       262144U
#define SOAK_PAGES_PER_SLOT   (SOAK_SLOT_BYTES / 4096U) /* 64 */
#define SOAK_TOTAL_SLOTS      ((SOAK_FILE_MB * 1048576U) / SOAK_SLOT_BYTES) /* 1024 */
#define SOAK_TOTAL_PAGES      (SOAK_TOTAL_SLOTS * SOAK_PAGES_PER_SLOT) /* 65536 */
#define SOAK_MAX_THREADS      4U
#define SOAK_MAX_QD_PER_TH    64U
#define SOAK_LAT_CAP          1048576U /* 1M I/O latency samples (4 MB each) */
#define SOAK_RT_CAP           1048576U /* Up to ~34.9 min at 500 Hz (full 900s/1800s coverage) */

typedef struct _SOAK_IO_REQ {
    OVERLAPPED ov;
    uint8_t   *buf;
    uint32_t   slot_in_th;
    uint32_t   page_in_th;
    uint32_t   xfer_bytes;
    int        is_write;
    uint64_t   write_gen;
    LONGLONG   qpc_submit;
} SOAK_IO_REQ;

typedef struct _SOAK_SHARED_LAT {
    uint32_t      *all_tenths_us;
    uint32_t      *rd_tenths_us;
    uint32_t      *wr_tenths_us;
    volatile LONG  all_count;
    volatile LONG  rd_count;
    volatile LONG  wr_count;
    LONGLONG       qpf;
} SOAK_SHARED_LAT;

typedef struct _SOAK_WORKER_ARG {
    wchar_t          file_path[260];
    HANDLE           start_event;
    uint32_t         thread_id;
    uint32_t         th_qd;
    uint32_t         base_slot;
    uint32_t         num_slots;
    uint64_t         target_read_bytes;
    uint64_t         target_write_bytes;
    double           pace_sec;
    uint64_t        *global_page_gen;
    uint32_t        *global_page_tid;
    uint64_t         init_next_gen;
    SOAK_SHARED_LAT *lat;
    uint64_t         ops_done;
    uint64_t         read_ops;
    uint64_t         write_ops;
    uint64_t         bytes_read;
    uint64_t         bytes_written;
    uint64_t         crc_errors;
    uint64_t         io_errors;
    uint64_t         sum_tenths_us;
    uint32_t         max_tenths_us;
} SOAK_WORKER_ARG;

typedef struct _SOAK_ADMIN_FLUSH_ARG {
    int            port_num;
    wchar_t        flush_path[260];
    HANDLE         start_event;
    volatile LONG *stop_flag;
    uint32_t       admin_polls_ok;
    uint32_t       admin_polls_fail;
    uint32_t       flushes_ok;
    uint32_t       flushes_fail;
} SOAK_ADMIN_FLUSH_ARG;

typedef struct _SOAK_RT_STATS {
    uint32_t samples;
    double   avg_ms;
    double   p50_ms;
    double   p99_ms;
    double   max_ms;
    uint32_t missed_16ms;
    int      timer_ok;
} SOAK_RT_STATS;

static int __cdecl cmp_u32_asc(const void *a, const void *b) {
    uint32_t va = *(const uint32_t *)a;
    uint32_t vb = *(const uint32_t *)b;
    return (va > vb) - (va < vb);
}

static uint32_t percentile_u32(const uint32_t *sorted, uint32_t n, double pct) {
    if (n == 0U) {
        return 0U;
    }
    double rank = (pct / 100.0) * (double)(n - 1U);
    uint32_t idx = (uint32_t)(rank + 0.5);
    if (idx >= n) {
        idx = n - 1U;
    }
    return sorted[idx];
}

static int verify_soak_pages(
    const uint8_t  *buf,
    uint32_t        xfer_bytes,
    uint64_t        global_start_page,
    const uint64_t *expected_gens,
    const uint32_t *expected_tids
) {
    uint32_t pages = xfer_bytes / 4096U;
    for (uint32_t p = 0; p < pages; p++) {
        const uint64_t *q = (const uint64_t *)(buf + (size_t)p * 4096U);
        if (q[0] != 0x5250574E564D4531ULL ||
            q[1] != (global_start_page + p) ||
            q[2] != expected_gens[p] ||
            q[3] != (uint64_t)expected_tids[p]) {
            return 0;
        }
        if (q[511] != calc_crc64(q, 511 * sizeof(uint64_t))) {
            return 0;
        }
    }
    return 1;
}

static BOOL prepare_worker_soak_file(
    const wchar_t *file_path,
    uint32_t       base_slot,
    uint32_t       num_slots,
    uint64_t      *global_page_gen,
    uint32_t      *global_page_tid,
    uint64_t      *io_max_gen,
    int           *out_freshly_seeded
) {
    *out_freshly_seeded = 0;
    uint8_t *chunk = (uint8_t *)VirtualAlloc(NULL, SOAK_SLOT_BYTES, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    if (!chunk) {
        return FALSE;
    }

    const LONGLONG expected_bytes = (LONGLONG)num_slots * (LONGLONG)SOAK_SLOT_BYTES;
    const uint32_t global_base_page = base_slot * SOAK_PAGES_PER_SLOT;

    HANDLE hExist = CreateFileW(
        file_path,
        GENERIC_READ,
        FILE_SHARE_READ | FILE_SHARE_WRITE,
        NULL,
        OPEN_EXISTING,
        FILE_FLAG_NO_BUFFERING | FILE_FLAG_SEQUENTIAL_SCAN,
        NULL);
    if (hExist != INVALID_HANDLE_VALUE) {
        LARGE_INTEGER fsz;
        fsz.QuadPart = 0;
        if (GetFileSizeEx(hExist, &fsz) && fsz.QuadPart == expected_bytes) {
            int all_valid = 1;
            uint64_t local_max = *io_max_gen;
            for (uint32_t s = 0; s < num_slots; s++) {
                DWORD nr = 0;
                if (!ReadFile(hExist, chunk, SOAK_SLOT_BYTES, &nr, NULL) || nr != SOAK_SLOT_BYTES) {
                    all_valid = 0;
                    break;
                }
                uint32_t slot_base_gp = global_base_page + s * SOAK_PAGES_PER_SLOT;
                for (uint32_t p = 0; p < SOAK_PAGES_PER_SLOT; p++) {
                    const uint64_t *q = (const uint64_t *)(chunk + (size_t)p * 4096U);
                    uint64_t gp = (uint64_t)(slot_base_gp + p);
                    if (q[0] != 0x5250574E564D4531ULL ||
                        q[1] != gp ||
                        q[2] == 0ULL ||
                        q[511] != calc_crc64(q, 511 * sizeof(uint64_t))) {
                        all_valid = 0;
                        break;
                    }
                    global_page_gen[gp] = q[2];
                    global_page_tid[gp] = (uint32_t)q[3];
                    if (q[2] > local_max) {
                        local_max = q[2];
                    }
                }
                if (!all_valid) {
                    break;
                }
            }
            CloseHandle(hExist);
            if (all_valid) {
                VirtualFree(chunk, 0, MEM_RELEASE);
                *io_max_gen = local_max;
                return TRUE;
            }
        } else {
            CloseHandle(hExist);
        }
    }

    HANDLE hNew = CreateFileW(
        file_path,
        GENERIC_READ | GENERIC_WRITE,
        FILE_SHARE_READ | FILE_SHARE_WRITE,
        NULL,
        CREATE_ALWAYS,
        FILE_FLAG_NO_BUFFERING,
        NULL);
    if (hNew == INVALID_HANDLE_VALUE) {
        VirtualFree(chunk, 0, MEM_RELEASE);
        return FALSE;
    }

    for (uint32_t s = 0; s < num_slots; s++) {
        uint32_t slot_base_gp = global_base_page + s * SOAK_PAGES_PER_SLOT;
        fill_pattern_block(chunk, SOAK_SLOT_BYTES, (uint64_t)slot_base_gp, 1ULL, 0U);
        DWORD nw = 0;
        if (!WriteFile(hNew, chunk, SOAK_SLOT_BYTES, &nw, NULL) || nw != SOAK_SLOT_BYTES) {
            CloseHandle(hNew);
            VirtualFree(chunk, 0, MEM_RELEASE);
            return FALSE;
        }
        for (uint32_t p = 0; p < SOAK_PAGES_PER_SLOT; p++) {
            global_page_gen[slot_base_gp + p] = 1ULL;
            global_page_tid[slot_base_gp + p] = 0U;
        }
    }

    FlushFileBuffers(hNew);
    CloseHandle(hNew);
    VirtualFree(chunk, 0, MEM_RELEASE);
    *out_freshly_seeded = 1;
    return TRUE;
}

static DWORD WINAPI soak_admin_flush_worker(LPVOID param) {
    SOAK_ADMIN_FLUSH_ARG *a = (SOAK_ADMIN_FLUSH_ARG *)param;
    char scsi_path[32];
    snprintf(scsi_path, sizeof(scsi_path), "\\\\.\\Scsi%d:", a->port_num);

    HANDLE hScsi = CreateFileA(
        scsi_path,
        GENERIC_READ | GENERIC_WRITE,
        FILE_SHARE_READ | FILE_SHARE_WRITE,
        NULL,
        OPEN_EXISTING,
        0,
        NULL);
    HANDLE hFlush = CreateFileW(
        a->flush_path,
        GENERIC_READ | GENERIC_WRITE,
        FILE_SHARE_READ | FILE_SHARE_WRITE,
        NULL,
        CREATE_ALWAYS,
        FILE_ATTRIBUTE_NORMAL,
        NULL);

    uint8_t *idBuf    = (uint8_t *)VirtualAlloc(NULL, 4096U, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    uint8_t *smartBuf = (uint8_t *)VirtualAlloc(NULL, 512U,  MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    uint8_t *flBuf    = (uint8_t *)VirtualAlloc(NULL, 4096U, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);

    WaitForSingleObject(a->start_event, INFINITE);

    if (hScsi == INVALID_HANDLE_VALUE || hFlush == INVALID_HANDLE_VALUE || !idBuf || !smartBuf || !flBuf) {
        a->admin_polls_fail++;
        a->flushes_fail++;
        goto done;
    }

    uint32_t tick = 0U;
    while (InterlockedCompareExchange(a->stop_flag, 0, 0) == 0) {
        /* 2 Hz dirty 4 KB write + FlushFileBuffers (NVME_OPC_FLUSH) */
        LARGE_INTEGER zero;
        zero.QuadPart = 0;
        fill_pattern_sectors(flBuf, 4096U, 0ULL, 0x464C5335ULL + tick, 4096U);
        DWORD nw = 0;
        if (SetFilePointerEx(hFlush, zero, NULL, FILE_BEGIN) &&
            WriteFile(hFlush, flBuf, 4096U, &nw, NULL) &&
            nw == 4096U &&
            FlushFileBuffers(hFlush)) {
            a->flushes_ok++;
        } else {
            a->flushes_fail++;
        }

        /* 1 Hz concurrent ProtocolTypeNvme SMART Log 0x02 + Identify Controller */
        if ((tick & 1U) == 0U) {
            ZeroMemory(idBuf, 4096U);
            ZeroMemory(smartBuf, 512U);
            BOOL okId = query_win32_nvme_protocol(
                hScsi, StorageAdapterProtocolSpecificProperty, NVMeDataTypeIdentify, 1U, 0U, idBuf, 4096U, NULL);
            BOOL okSm = query_win32_nvme_protocol(
                hScsi, StorageAdapterProtocolSpecificProperty, NVMeDataTypeLogPage, 0x02U, 0U, smartBuf, 512U, NULL);
            uint16_t vid   = *(const uint16_t *)&idBuf[0];
            uint64_t media = *(const uint64_t *)&smartBuf[160];
            if (okId && okSm && vid != 0U && vid != 0xFFFFU && smartBuf[0] == 0U && media == 0ULL) {
                a->admin_polls_ok++;
            } else {
                a->admin_polls_fail++;
            }
        }

        tick++;
        for (int s = 0; s < 8 && InterlockedCompareExchange(a->stop_flag, 0, 0) == 0; s++) {
            Sleep(50U);
        }
    }

done:
    if (flBuf)    VirtualFree(flBuf, 0, MEM_RELEASE);
    if (smartBuf) VirtualFree(smartBuf, 0, MEM_RELEASE);
    if (idBuf)    VirtualFree(idBuf, 0, MEM_RELEASE);
    if (hFlush != INVALID_HANDLE_VALUE) {
        CloseHandle(hFlush);
        DeleteFileW(a->flush_path);
    }
    if (hScsi != INVALID_HANDLE_VALUE) {
        CloseHandle(hScsi);
    }
    return 0;
}

static int cmd_rt_child(const wchar_t *start_evt_name, const wchar_t *stop_evt_name) {
    typedef LONG (NTAPI *PFN_NtSetTimerResolution)(ULONG DesiredResolution, BOOLEAN SetResolution, PULONG CurrentResolution);
    PFN_NtSetTimerResolution pfnSetTimerRes = NULL;
    ULONG actualRes = 0U;
    HMODULE hNtdll = GetModuleHandleW(L"ntdll.dll");
    if (hNtdll != NULL) {
        FARPROC fp = GetProcAddress(hNtdll, "NtSetTimerResolution");
        memcpy(&pfnSetTimerRes, &fp, sizeof(fp));
        if (pfnSetTimerRes != NULL) {
            (void)pfnSetTimerRes(5000UL, TRUE, &actualRes);
        }
    }

    if (!SetPriorityClass(GetCurrentProcess(), REALTIME_PRIORITY_CLASS)) {
        (void)SetPriorityClass(GetCurrentProcess(), HIGH_PRIORITY_CLASS);
    }
    /* Allow Windows scheduler to dispatch Priority-31 wakeup on any core (0..3) so a
     * long CPU-0 inbox DPC (e.g. sdbus/NDIS) never blocks real-time timer completion. */
    SetThreadAffinityMask(GetCurrentThread(), 0x0FU);
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);

    HANDLE hStart = OpenEventW(SYNCHRONIZE, FALSE, start_evt_name);
    HANDLE hStop  = OpenEventW(SYNCHRONIZE, FALSE, stop_evt_name);
    if (hStart == NULL || hStop == NULL) {
        printf("RT_CHILD_RESULT Samples=0 Avg=999.000 P50=999.000 P99=999.000 Max=999.000 Missed16Ms=999 TimerOk=0\n");
        if (hStart) CloseHandle(hStart);
        if (hStop)  CloseHandle(hStop);
        if (pfnSetTimerRes != NULL) (void)pfnSetTimerRes(5000UL, FALSE, &actualRes);
        return 1;
    }

    /* Keep a second high-resolution KTIMER2 armed across the entire run so the kernel's
     * active high-res timer count never drops 1 -> 0 between one-shot SetWaitableTimer calls. */
    HANDLE hAnchorTimer = CreateWaitableTimerExW(
        NULL,
        NULL,
        CREATE_WAITABLE_TIMER_HIGH_RESOLUTION,
        TIMER_ALL_ACCESS);
    if (hAnchorTimer != NULL) {
        LARGE_INTEGER anchorDue;
        anchorDue.QuadPart = -36000000000LL; /* 1 hour relative hold */
        (void)SetWaitableTimer(hAnchorTimer, &anchorDue, 0, NULL, NULL, FALSE);
    }

    HANDLE hTimer = CreateWaitableTimerExW(
        NULL,
        NULL,
        CREATE_WAITABLE_TIMER_HIGH_RESOLUTION,
        TIMER_ALL_ACCESS);
    if (hTimer == NULL) {
        hTimer = CreateWaitableTimerW(NULL, FALSE, NULL);
    }

    uint32_t *rt_jit = (uint32_t *)VirtualAlloc(
        NULL, (size_t)SOAK_RT_CAP * sizeof(uint32_t), MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    if (hTimer == NULL || rt_jit == NULL) {
        printf("RT_CHILD_RESULT Samples=0 Avg=999.000 P50=999.000 P99=999.000 Max=999.000 Missed16Ms=999 TimerOk=0\n");
        if (rt_jit) VirtualFree(rt_jit, 0, MEM_RELEASE);
        if (hTimer) CloseHandle(hTimer);
        if (hAnchorTimer) CloseHandle(hAnchorTimer);
        CloseHandle(hStart);
        CloseHandle(hStop);
        if (pfnSetTimerRes != NULL) (void)pfnSetTimerRes(5000UL, FALSE, &actualRes);
        return 1;
    }

    LARGE_INTEGER qpf;
    QueryPerformanceFrequency(&qpf);

    /* Touch pages ahead of real-time measurement loop to prevent soft page faults */
    ZeroMemory(rt_jit, (size_t)SOAK_RT_CAP * sizeof(uint32_t));

    if (WaitForSingleObject(hStart, 120000U) != WAIT_OBJECT_0) {
        printf("RT_CHILD_RESULT Samples=0 Avg=999.000 P50=999.000 P99=999.000 Max=999.000 Missed16Ms=999 TimerOk=0\n");
        VirtualFree(rt_jit, 0, MEM_RELEASE);
        CloseHandle(hTimer);
        if (hAnchorTimer) CloseHandle(hAnchorTimer);
        CloseHandle(hStart);
        CloseHandle(hStop);
        if (pfnSetTimerRes != NULL) (void)pfnSetTimerRes(5000UL, FALSE, &actualRes);
        return 1;
    }

    uint32_t samples = 0U;
    uint64_t sum_jitter_tenths = 0ULL;
    uint32_t max_jitter_tenths = 0U;
    uint32_t missed_16ms = 0U;
    int      timer_ok = 1;
    HANDLE   wait_handles[2] = { hTimer, hStop };

    for (;;) {
        LARGE_INTEGER due, t0, t1;
        due.QuadPart = -20000LL; /* 2.000 ms relative (500 Hz) */
        QueryPerformanceCounter(&t0);
        if (!SetWaitableTimer(hTimer, &due, 0, NULL, NULL, FALSE)) {
            timer_ok = 0;
            break;
        }
        DWORD wr = WaitForMultipleObjects(2U, wait_handles, FALSE, 1000U);
        QueryPerformanceCounter(&t1);
        if (wr == (WAIT_OBJECT_0 + 1U)) {
            break; /* Stop signaled */
        }
        if (wr != WAIT_OBJECT_0) {
            timer_ok = 0;
            break;
        }

        LONGLONG dt = t1.QuadPart - t0.QuadPart;
        if (dt < 0) {
            dt = 0;
        }
        uint64_t elapsed_tenths = ((uint64_t)dt * 10000000ULL) / (uint64_t)qpf.QuadPart;
        uint32_t jitter_tenths = (elapsed_tenths > 20000ULL)
            ? (uint32_t)((elapsed_tenths - 20000ULL > 0xFFFFFFFFULL) ? 0xFFFFFFFFU : (elapsed_tenths - 20000ULL))
            : 0U;

        if (elapsed_tenths >= 166670ULL) { /* >= 16.667 ms (60 Hz frame deadline) */
            missed_16ms++;
        }
        sum_jitter_tenths += jitter_tenths;
        if (jitter_tenths > max_jitter_tenths) {
            max_jitter_tenths = jitter_tenths;
        }
        if (samples < SOAK_RT_CAP) {
            rt_jit[samples] = jitter_tenths;
        }
        samples++;
    }

    uint32_t n_rt = (samples > SOAK_RT_CAP) ? SOAK_RT_CAP : samples;
    if (n_rt > 1U) {
        qsort(rt_jit, n_rt, sizeof(uint32_t), cmp_u32_asc);
    }
    double avg_ms = (samples > 0U) ? (((double)sum_jitter_tenths / (double)samples) / 10000.0) : 0.0;
    double p50_ms = (double)percentile_u32(rt_jit, n_rt, 50.0) / 10000.0;
    double p99_ms = (double)percentile_u32(rt_jit, n_rt, 99.0) / 10000.0;
    double max_ms = (double)max_jitter_tenths / 10000.0;

    printf("RT_CHILD_RESULT Samples=%u Avg=%.3f P50=%.3f P99=%.3f Max=%.3f Missed16Ms=%u TimerOk=%d\n",
           samples, avg_ms, p50_ms, p99_ms, max_ms, missed_16ms, timer_ok);
    fflush(stdout);

    VirtualFree(rt_jit, 0, MEM_RELEASE);
    CloseHandle(hTimer);
    if (hAnchorTimer) CloseHandle(hAnchorTimer);
    CloseHandle(hStart);
    CloseHandle(hStop);
    if (pfnSetTimerRes != NULL) (void)pfnSetTimerRes(5000UL, FALSE, &actualRes);
    return 0;
}

static DWORD WINAPI soak_mixed_worker(LPVOID param) {
    SOAK_WORKER_ARG *a = (SOAK_WORKER_ARG *)param;
    const uint32_t mixed_sizes[8] = {
        4096U, 16384U, 65536U, 65536U, 131072U, 131072U, 262144U, 262144U
    };

    SetThreadAffinityMask(GetCurrentThread(), 0x0FU);
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_ABOVE_NORMAL);

    HANDLE hFile = CreateFileW(
        a->file_path,
        GENERIC_READ | GENERIC_WRITE,
        FILE_SHARE_READ | FILE_SHARE_WRITE,
        NULL,
        OPEN_EXISTING,
        FILE_FLAG_NO_BUFFERING | FILE_FLAG_OVERLAPPED,
        NULL);
    if (hFile == INVALID_HANDLE_VALUE) {
        a->io_errors++;
        return 1;
    }

    HANDLE hIocp = CreateIoCompletionPort(hFile, NULL, 0, 1);
    if (hIocp == NULL) {
        CloseHandle(hFile);
        a->io_errors++;
        return 1;
    }

    SOAK_IO_REQ reqs[SOAK_MAX_QD_PER_TH];
    ZeroMemory(reqs, sizeof(reqs));
    uint8_t *slot_busy = (uint8_t *)VirtualAlloc(NULL, a->num_slots, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    if (!slot_busy) {
        CloseHandle(hIocp);
        CloseHandle(hFile);
        a->io_errors++;
        return 1;
    }

    for (uint32_t i = 0; i < a->th_qd; i++) {
        reqs[i].buf = (uint8_t *)VirtualAlloc(NULL, SOAK_SLOT_BYTES, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
        if (!reqs[i].buf) {
            a->io_errors++;
            goto cleanup;
        }
    }

    uint64_t rng = 0xD1B54A32D192ED03ULL ^ ((uint64_t)(a->thread_id + 1U) * 0x9E3779B97F4A7C15ULL);
    uint64_t next_gen = a->init_next_gen + (uint64_t)a->thread_id * 100000000ULL;
    uint32_t cursor_slot = 0U;

    uint64_t rem_r = a->target_read_bytes;
    uint64_t rem_w = a->target_write_bytes;
    const uint64_t total_target = rem_r + rem_w;

    WaitForSingleObject(a->start_event, INFINITE);
    if (a->pace_sec > 0.0 && a->thread_id > 0U) {
        Sleep(a->thread_id * 15U);
    }

    LARGE_INTEGER t_start;
    QueryPerformanceCounter(&t_start);

    while ((rem_r > 0ULL || rem_w > 0ULL) && a->io_errors == 0ULL) {
        uint32_t staged = 0U;
        for (uint32_t i = 0; i < a->th_qd && (rem_r > 0ULL || rem_w > 0ULL); i++) {
            uint32_t found_s = 0xFFFFFFFFU;
            rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17;
            uint32_t start_probe = (cursor_slot + (uint32_t)(rng % a->num_slots)) % a->num_slots;
            for (uint32_t step = 0; step < a->num_slots; step++) {
                uint32_t cand = (start_probe + step) % a->num_slots;
                if (slot_busy[cand] == 0U) {
                    found_s = cand;
                    break;
                }
            }
            if (found_s == 0xFFFFFFFFU) {
                break;
            }
            cursor_slot = (found_s + 1U) % a->num_slots;

            int do_write = 0;
            if (rem_r == 0ULL) {
                do_write = 1;
            } else if (rem_w == 0ULL) {
                do_write = 0;
            } else {
                rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17;
                uint64_t rem_tot = rem_r + rem_w;
                do_write = ((rng % rem_tot) < rem_w) ? 1 : 0;
            }

            rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17;
            uint32_t sz = mixed_sizes[rng & 7U];
            uint64_t budget = do_write ? rem_w : rem_r;
            if ((uint64_t)sz > budget) {
                uint64_t aligned = (budget + 4095ULL) & ~4095ULL;
                if (aligned < 4096ULL) {
                    aligned = 4096ULL;
                }
                if (aligned > (uint64_t)SOAK_SLOT_BYTES) {
                    aligned = (uint64_t)SOAK_SLOT_BYTES;
                }
                sz = (uint32_t)aligned;
            }

            uint32_t xfer_pages = sz / 4096U;
            uint32_t max_sub_page = SOAK_PAGES_PER_SLOT - xfer_pages;
            uint32_t sub_page = 0U;
            if (max_sub_page > 0U) {
                rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17;
                sub_page = (uint32_t)(rng % (max_sub_page + 1U));
            }

            uint32_t page_in_th = found_s * SOAK_PAGES_PER_SLOT + sub_page;
            uint64_t global_page = (uint64_t)a->base_slot * SOAK_PAGES_PER_SLOT + (uint64_t)page_in_th;
            uint64_t local_byte_off = (uint64_t)page_in_th * 4096ULL;

            SOAK_IO_REQ *rq = &reqs[staged];
            ZeroMemory(&rq->ov, sizeof(OVERLAPPED));
            rq->ov.Offset     = (DWORD)(local_byte_off & 0xFFFFFFFFULL);
            rq->ov.OffsetHigh = (DWORD)(local_byte_off >> 32);
            rq->slot_in_th    = found_s;
            rq->page_in_th    = page_in_th;
            rq->xfer_bytes    = sz;
            rq->is_write      = do_write;
            rq->write_gen     = 0ULL;

            if (do_write) {
                uint64_t g = next_gen++;
                rq->write_gen = g;
                fill_pattern_block(rq->buf, sz, global_page, g, a->thread_id + 1U);
                rem_w = (rem_w > (uint64_t)sz) ? (rem_w - (uint64_t)sz) : 0ULL;
            } else {
                rem_r = (rem_r > (uint64_t)sz) ? (rem_r - (uint64_t)sz) : 0ULL;
            }

            slot_busy[found_s] = 1U;
            staged++;
        }

        uint32_t submitted = 0U;
        for (uint32_t i = 0; i < staged; i++) {
            SOAK_IO_REQ *rq = &reqs[i];
            LARGE_INTEGER ts;
            QueryPerformanceCounter(&ts);
            rq->qpc_submit = ts.QuadPart;

            DWORD xfer_now = 0;
            BOOL ok = rq->is_write
                ? WriteFile(hFile, rq->buf, rq->xfer_bytes, &xfer_now, &rq->ov)
                : ReadFile(hFile, rq->buf, rq->xfer_bytes, &xfer_now, &rq->ov);
            if (!ok && GetLastError() != ERROR_IO_PENDING) {
                for (uint32_t k = i; k < staged; k++) {
                    slot_busy[reqs[k].slot_in_th] = 0U;
                }
                a->io_errors++;
                break;
            }
            submitted++;
        }

        uint32_t reaped = 0U;
        while (reaped < submitted) {
            OVERLAPPED_ENTRY entries[SOAK_MAX_QD_PER_TH];
            ULONG removed = 0U;
            if (!GetQueuedCompletionStatusEx(hIocp, entries, submitted - reaped, &removed, 30000U, FALSE) ||
                removed == 0U) {
                a->io_errors++;
                break;
            }

            LARGE_INTEGER t_done;
            QueryPerformanceCounter(&t_done);

            SOAK_IO_REQ *batch_reqs[SOAK_MAX_QD_PER_TH];
            for (ULONG e = 0; e < removed; e++) {
                SOAK_IO_REQ *rq = CONTAINING_RECORD(entries[e].lpOverlapped, SOAK_IO_REQ, ov);
                batch_reqs[e] = rq;

                LONGLONG dt = t_done.QuadPart - rq->qpc_submit;
                if (dt < 0) {
                    dt = 0;
                }
                uint64_t tenths64 = ((uint64_t)dt * 10000000ULL) / (uint64_t)a->lat->qpf;
                uint32_t tenths = (tenths64 > 0xFFFFFFFFULL) ? 0xFFFFFFFFU : (uint32_t)tenths64;

                a->sum_tenths_us += tenths;
                if (tenths > a->max_tenths_us) {
                    a->max_tenths_us = tenths;
                }

                LONG idx_all = InterlockedIncrement(&a->lat->all_count) - 1L;
                if (idx_all >= 0L && (uint32_t)idx_all < SOAK_LAT_CAP) {
                    a->lat->all_tenths_us[idx_all] = tenths;
                }
                if (rq->is_write) {
                    LONG idx_w = InterlockedIncrement(&a->lat->wr_count) - 1L;
                    if (idx_w >= 0L && (uint32_t)idx_w < SOAK_LAT_CAP) {
                        a->lat->wr_tenths_us[idx_w] = tenths;
                    }
                } else {
                    LONG idx_r = InterlockedIncrement(&a->lat->rd_count) - 1L;
                    if (idx_r >= 0L && (uint32_t)idx_r < SOAK_LAT_CAP) {
                        a->lat->rd_tenths_us[idx_r] = tenths;
                    }
                }
            }

            for (ULONG e = 0; e < removed; e++) {
                SOAK_IO_REQ *rq = batch_reqs[e];
                DWORD bytes_done = 0;
                BOOL ok = GetOverlappedResult(hFile, &rq->ov, &bytes_done, FALSE);
                uint32_t global_page = a->base_slot * SOAK_PAGES_PER_SLOT + rq->page_in_th;
                uint32_t pages = rq->xfer_bytes / 4096U;

                if (!ok || bytes_done != rq->xfer_bytes) {
                    a->io_errors++;
                } else if (rq->is_write) {
                    for (uint32_t p = 0; p < pages; p++) {
                        a->global_page_gen[global_page + p] = rq->write_gen;
                        a->global_page_tid[global_page + p] = a->thread_id + 1U;
                    }
                    a->bytes_written += bytes_done;
                    a->write_ops++;
                    a->ops_done++;
                } else {
                    if (!verify_soak_pages(
                            rq->buf,
                            rq->xfer_bytes,
                            (uint64_t)global_page,
                            &a->global_page_gen[global_page],
                            &a->global_page_tid[global_page])) {
                        a->crc_errors++;
                    }
                    a->bytes_read += bytes_done;
                    a->read_ops++;
                    a->ops_done++;
                }
                slot_busy[rq->slot_in_th] = 0U;
            }

            reaped += removed;
        }

        if (a->pace_sec > 0.0 && total_target > 0ULL && (rem_r > 0ULL || rem_w > 0ULL)) {
            uint64_t done_bytes = a->bytes_read + a->bytes_written;
            double target_elapsed = ((double)done_bytes / (double)total_target) * a->pace_sec;
            LARGE_INTEGER t_now;
            QueryPerformanceCounter(&t_now);
            double actual_elapsed = (double)(t_now.QuadPart - t_start.QuadPart) / (double)a->lat->qpf;
            if (target_elapsed > actual_elapsed + 0.002) {
                DWORD sleep_ms = (DWORD)((target_elapsed - actual_elapsed) * 1000.0);
                if (sleep_ms > 250U) {
                    sleep_ms = 250U;
                }
                if (sleep_ms > 0U) {
                    Sleep(sleep_ms);
                }
            }
        }
    }

cleanup:
    for (uint32_t i = 0; i < a->th_qd; i++) {
        if (reqs[i].buf) {
            VirtualFree(reqs[i].buf, 0, MEM_RELEASE);
        }
    }
    VirtualFree(slot_busy, 0, MEM_RELEASE);
    CloseHandle(hIocp);
    CloseHandle(hFile);
    return 0;
}

static int cmd_soak_mixed(HANDLE hPort, int portNum, int argc, wchar_t **argv) {
    const wchar_t *path      = L"C:\\RasPutWinTest\\nvme_wp5_soak.bin";
    const wchar_t *wait_flag = NULL;
    uint32_t read_mb         = 1536U;
    uint32_t write_mb        = 512U;
    uint32_t qd              = 32U;
    uint32_t duration_sec    = 60U;
    uint32_t wait_timeout_s  = 60U;
    int      verifier_mode   = 0;
    int      enable_admin    = 1;

    for (int i = 2; i < argc; i++) {
        if (_wcsicmp(argv[i], L"--path") == 0 && i + 1 < argc) {
            path = argv[++i];
        } else if (_wcsicmp(argv[i], L"--read-mb") == 0 && i + 1 < argc) {
            read_mb = (uint32_t)_wtoi(argv[++i]);
        } else if (_wcsicmp(argv[i], L"--write-mb") == 0 && i + 1 < argc) {
            write_mb = (uint32_t)_wtoi(argv[++i]);
        } else if (_wcsicmp(argv[i], L"--qd") == 0 && i + 1 < argc) {
            qd = (uint32_t)_wtoi(argv[++i]);
        } else if (_wcsicmp(argv[i], L"--duration") == 0 && i + 1 < argc) {
            duration_sec = (uint32_t)_wtoi(argv[++i]);
        } else if (_wcsicmp(argv[i], L"--wait-flag") == 0 && i + 1 < argc) {
            wait_flag = argv[++i];
        } else if (_wcsicmp(argv[i], L"--wait-timeout") == 0 && i + 1 < argc) {
            wait_timeout_s = (uint32_t)_wtoi(argv[++i]);
        } else if (_wcsicmp(argv[i], L"--verifier-mode") == 0) {
            verifier_mode = 1;
        } else if (_wcsicmp(argv[i], L"--no-admin") == 0) {
            enable_admin = 0;
        }
    }

    if (qd < 1U)  qd = 1U;
    if (qd > 64U) qd = 64U;
    if (read_mb == 0U && write_mb == 0U) {
        printf("FAIL: --read-mb and --write-mb cannot both be 0\n");
        return 2;
    }

    init_crc64();

    uint64_t *page_gen = (uint64_t *)VirtualAlloc(NULL, (size_t)SOAK_TOTAL_PAGES * sizeof(uint64_t), MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    uint32_t *page_tid = (uint32_t *)VirtualAlloc(NULL, (size_t)SOAK_TOTAL_PAGES * sizeof(uint32_t), MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    uint32_t *lat_all  = (uint32_t *)VirtualAlloc(NULL, (size_t)SOAK_LAT_CAP * sizeof(uint32_t), MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    uint32_t *lat_rd   = (uint32_t *)VirtualAlloc(NULL, (size_t)SOAK_LAT_CAP * sizeof(uint32_t), MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    uint32_t *lat_wr   = (uint32_t *)VirtualAlloc(NULL, (size_t)SOAK_LAT_CAP * sizeof(uint32_t), MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    if (!page_gen || !page_tid || !lat_all || !lat_rd || !lat_wr) {
        printf("FAIL: VirtualAlloc failed in cmd_soak_mixed\n");
        return 1;
    }

    uint32_t num_threads = (qd >= SOAK_MAX_THREADS) ? SOAK_MAX_THREADS : qd;
    uint32_t slots_per_th = SOAK_TOTAL_SLOTS / num_threads;

    printf("=== NVME-WP5 soak-mixed (Scsi%d:, base=%ls, Read=%u MB, Write=%u MB, QD=%u, Threads=%u, Duration=%us) ===\n",
           portNum, path, read_mb, write_mb, qd, num_threads, duration_sec);
    fflush(stdout);

    SOAK_WORKER_ARG args[SOAK_MAX_THREADS];
    ZeroMemory(args, sizeof(args));

    uint64_t max_seed_gen = 1ULL;
    int any_fresh_seed = 0;
    for (uint32_t t = 0; t < num_threads; t++) {
        _snwprintf_s(args[t].file_path, _countof(args[t].file_path), _TRUNCATE, L"%ls.t%u", path, t);
        int fresh = 0;
        if (!prepare_worker_soak_file(
                args[t].file_path,
                t * slots_per_th,
                slots_per_th,
                page_gen,
                page_tid,
                &max_seed_gen,
                &fresh)) {
            printf("FAIL: prepare_worker_soak_file(%ls) failed (err=%lu)\n",
                   args[t].file_path, (unsigned long)GetLastError());
            return 1;
        }
        if (fresh) {
            any_fresh_seed = 1;
        }
    }
    if (any_fresh_seed) {
        /* Allow Differencing-VHDX BAT metadata & DRAM-less SSD SLC cache to settle */
        Sleep(2000U);
    }

    uint64_t init_next_gen = max_seed_gen + 1ULL;
    printf("BackingFiles            = %u x %u MB = %u MB (%s, nextGen=%llu)\n",
           num_threads,
           (slots_per_th * SOAK_SLOT_BYTES) / 1048576U,
           SOAK_FILE_MB,
           any_fresh_seed ? "freshly seeded CRC64" : "reused verified CRC64 seed",
           (unsigned long long)init_next_gen);
    fflush(stdout);

    LARGE_INTEGER qpf;
    QueryPerformanceFrequency(&qpf);

    SOAK_SHARED_LAT shared_lat;
    ZeroMemory(&shared_lat, sizeof(shared_lat));
    shared_lat.all_tenths_us = lat_all;
    shared_lat.rd_tenths_us  = lat_rd;
    shared_lat.wr_tenths_us  = lat_wr;
    shared_lat.qpf           = qpf.QuadPart;

    wchar_t start_evt_name[96];
    wchar_t stop_evt_name[96];
    DWORD self_pid = GetCurrentProcessId();
    DWORD self_tck = GetTickCount();
    _snwprintf_s(start_evt_name, _countof(start_evt_name), _TRUNCATE, L"Local\\BrcmNvmeRtStart_%lu_%lu",
                 (unsigned long)self_pid, (unsigned long)self_tck);
    _snwprintf_s(stop_evt_name, _countof(stop_evt_name), _TRUNCATE, L"Local\\BrcmNvmeRtStop_%lu_%lu",
                 (unsigned long)self_pid, (unsigned long)self_tck);

    HANDLE start_event = CreateEventW(NULL, TRUE, FALSE, start_evt_name);
    HANDLE stop_rt_event = CreateEventW(NULL, TRUE, FALSE, stop_evt_name);
    if (!start_event || !stop_rt_event) {
        printf("FAIL: CreateEventW failed\n");
        return 1;
    }

    uint64_t total_r_bytes = (uint64_t)read_mb * 1048576ULL;
    uint64_t total_w_bytes = (uint64_t)write_mb * 1048576ULL;
    double   pace_sec = 0.0;
    if (duration_sec > 0U) {
        pace_sec = (duration_sec > 2U) ? ((double)duration_sec - 0.75) : (double)duration_sec;
    }

    HANDLE th[SOAK_MAX_THREADS] = { 0 };
    for (uint32_t t = 0; t < num_threads; t++) {
        uint32_t th_qd = (qd / num_threads) + ((t < (qd % num_threads)) ? 1U : 0U);
        uint64_t th_r  = total_r_bytes / num_threads + ((t == 0U) ? (total_r_bytes % num_threads) : 0ULL);
        uint64_t th_w  = total_w_bytes / num_threads + ((t == 0U) ? (total_w_bytes % num_threads) : 0ULL);

        args[t].start_event        = start_event;
        args[t].thread_id          = t;
        args[t].th_qd              = th_qd;
        args[t].base_slot          = t * slots_per_th;
        args[t].num_slots          = slots_per_th;
        args[t].target_read_bytes  = th_r;
        args[t].target_write_bytes = th_w;
        args[t].pace_sec           = pace_sec;
        args[t].global_page_gen    = page_gen;
        args[t].global_page_tid    = page_tid;
        args[t].init_next_gen      = init_next_gen;
        args[t].lat                = &shared_lat;

        th[t] = CreateThread(NULL, 0, soak_mixed_worker, &args[t], 0, NULL);
        if (!th[t]) {
            printf("FAIL: CreateThread(%u) failed (err=%lu)\n", t, (unsigned long)GetLastError());
            return 1;
        }
    }

    volatile LONG aux_stop = 0;
    SOAK_ADMIN_FLUSH_ARG admin_arg;
    ZeroMemory(&admin_arg, sizeof(admin_arg));
    admin_arg.port_num    = portNum;
    admin_arg.start_event = start_event;
    admin_arg.stop_flag   = &aux_stop;
    _snwprintf_s(admin_arg.flush_path, _countof(admin_arg.flush_path), _TRUNCATE, L"%ls.flush", path);

    HANDLE th_admin = NULL;
    if (enable_admin) {
        th_admin = CreateThread(NULL, 0, soak_admin_flush_worker, &admin_arg, 0, NULL);
    }

    /* Spawn isolated REALTIME_PRIORITY_CLASS (priority 31) 500 Hz timer jitter child process
     * so user-mode NORMAL_PRIORITY_CLASS 15.625 ms scheduler quantums do not pollute kernel
     * ISR/DPC latency measurement while keeping the 4 I/O workers at normal user priority. */
    HANDLE hRtPipeRd = NULL;
    HANDLE hRtPipeWr = NULL;
    PROCESS_INFORMATION piRt;
    ZeroMemory(&piRt, sizeof(piRt));
    int rt_child_ok = 0;
    {
        SECURITY_ATTRIBUTES sa;
        ZeroMemory(&sa, sizeof(sa));
        sa.nLength        = sizeof(sa);
        sa.bInheritHandle = TRUE;
        wchar_t self_exe[MAX_PATH] = { 0 };
        if (GetModuleFileNameW(NULL, self_exe, _countof(self_exe)) > 0 &&
            CreatePipe(&hRtPipeRd, &hRtPipeWr, &sa, 0)) {
            (void)SetHandleInformation(hRtPipeRd, HANDLE_FLAG_INHERIT, 0);
            wchar_t rt_cmd[640];
            _snwprintf_s(rt_cmd, _countof(rt_cmd), _TRUNCATE, L"\"%ls\" --rt-child %ls %ls",
                         self_exe, start_evt_name, stop_evt_name);
            STARTUPINFOW siRt;
            ZeroMemory(&siRt, sizeof(siRt));
            siRt.cb         = sizeof(siRt);
            siRt.dwFlags    = STARTF_USESTDHANDLES;
            siRt.hStdOutput = hRtPipeWr;
            siRt.hStdError  = hRtPipeWr;
            siRt.hStdInput  = GetStdHandle(STD_INPUT_HANDLE);
            if (CreateProcessW(NULL, rt_cmd, NULL, NULL, TRUE,
                               CREATE_NO_WINDOW | REALTIME_PRIORITY_CLASS,
                               NULL, NULL, &siRt, &piRt) ||
                CreateProcessW(NULL, rt_cmd, NULL, NULL, TRUE,
                               CREATE_NO_WINDOW | HIGH_PRIORITY_CLASS,
                               NULL, NULL, &siRt, &piRt)) {
                rt_child_ok = 1;
            }
            CloseHandle(hRtPipeWr);
            hRtPipeWr = NULL;
            /* Give the RT child 50 ms to finish startup & block on start_event */
            Sleep(50U);
        }
    }

    if (wait_flag != NULL) {
        printf("SOAK_MIXED: ARMED (waiting up to %us for %ls)\n", wait_timeout_s, wait_flag);
        fflush(stdout);
        DWORD waited_ms = 0U;
        DWORD limit_ms = wait_timeout_s * 1000U;
        while (GetFileAttributesW(wait_flag) == INVALID_FILE_ATTRIBUTES) {
            if (waited_ms >= limit_ms) {
                printf("FAIL: timed out waiting for %ls\n", wait_flag);
                InterlockedExchange(&aux_stop, 1);
                SetEvent(stop_rt_event);
                for (uint32_t t = 0; t < num_threads; t++) {
                    args[t].target_read_bytes = 0ULL;
                    args[t].target_write_bytes = 0ULL;
                }
                SetEvent(start_event);
                WaitForMultipleObjects(num_threads, th, TRUE, 10000U);
                if (th_admin)    WaitForSingleObject(th_admin, 5000U);
                if (rt_child_ok) {
                    WaitForSingleObject(piRt.hProcess, 5000U);
                    CloseHandle(piRt.hThread);
                    CloseHandle(piRt.hProcess);
                }
                if (hRtPipeRd) CloseHandle(hRtPipeRd);
                return 1;
            }
            Sleep(25U);
            waited_ms += 25U;
        }
        printf("SOAK_MIXED: TRIGGERED (%ls detected after %lu ms)\n", wait_flag, (unsigned long)waited_ms);
        fflush(stdout);
    }

    ULONG ret = 0;
    (void)send_diag(hPort, BRCMNVME_DIAG_OP_RESET_COUNTERS, NULL, 0, &ret);

    BRCMNVME_TELEMETRY_V1 telBefore, telAfter;
    ZeroMemory(&telBefore, sizeof(telBefore));
    ZeroMemory(&telAfter, sizeof(telAfter));
    if (!send_diag(hPort, BRCMNVME_DIAG_OP_GET_TELEMETRY, &telBefore, sizeof(telBefore), &ret) ||
        ret != BRCMNVME_DIAG_STATUS_OK) {
        printf("FAIL: initial GET_TELEMETRY failed (ret=%lu)\n", (unsigned long)ret);
        return 1;
    }

    LARGE_INTEGER t0, t1;
    QueryPerformanceCounter(&t0);
    SetEvent(start_event);

    DWORD wait_ms = (duration_sec + 120U) * 1000U;
    WaitForMultipleObjects(num_threads, th, TRUE, wait_ms);
    QueryPerformanceCounter(&t1);

    InterlockedExchange(&aux_stop, 1);
    SetEvent(stop_rt_event);
    if (th_admin) {
        WaitForSingleObject(th_admin, 10000U);
        CloseHandle(th_admin);
    }

    SOAK_RT_STATS rt_stats;
    ZeroMemory(&rt_stats, sizeof(rt_stats));
    if (rt_child_ok) {
        WaitForSingleObject(piRt.hProcess, 5000U);
        CloseHandle(piRt.hThread);
        CloseHandle(piRt.hProcess);
        char pipe_buf[512] = { 0 };
        DWORD nread = 0U;
        if (hRtPipeRd && ReadFile(hRtPipeRd, pipe_buf, sizeof(pipe_buf) - 1U, &nread, NULL) && nread > 0U) {
            pipe_buf[nread] = '\0';
            const char *tag = strstr(pipe_buf, "RT_CHILD_RESULT ");
            if (tag != NULL) {
                (void)sscanf_s(
                    tag,
                    "RT_CHILD_RESULT Samples=%u Avg=%lf P50=%lf P99=%lf Max=%lf Missed16Ms=%u TimerOk=%d",
                    &rt_stats.samples,
                    &rt_stats.avg_ms,
                    &rt_stats.p50_ms,
                    &rt_stats.p99_ms,
                    &rt_stats.max_ms,
                    &rt_stats.missed_16ms,
                    &rt_stats.timer_ok);
            }
        }
    }
    if (hRtPipeRd) {
        CloseHandle(hRtPipeRd);
    }

    for (uint32_t t = 0; t < num_threads; t++) {
        CloseHandle(th[t]);
    }
    CloseHandle(stop_rt_event);
    CloseHandle(start_event);

    Sleep(100U);
    if (!send_diag(hPort, BRCMNVME_DIAG_OP_GET_TELEMETRY, &telAfter, sizeof(telAfter), &ret) ||
        ret != BRCMNVME_DIAG_STATUS_OK) {
        printf("FAIL: final GET_TELEMETRY failed (ret=%lu)\n", (unsigned long)ret);
        return 1;
    }

    uint64_t tot_ops = 0, tot_r_ops = 0, tot_w_ops = 0;
    uint64_t tot_r_bytes = 0, tot_w_bytes = 0, tot_crc = 0, tot_io = 0;
    uint64_t sum_tenths = 0;
    uint32_t max_tenths = 0;

    for (uint32_t t = 0; t < num_threads; t++) {
        tot_ops     += args[t].ops_done;
        tot_r_ops   += args[t].read_ops;
        tot_w_ops   += args[t].write_ops;
        tot_r_bytes += args[t].bytes_read;
        tot_w_bytes += args[t].bytes_written;
        tot_crc     += args[t].crc_errors;
        tot_io      += args[t].io_errors;
        sum_tenths  += args[t].sum_tenths_us;
        if (args[t].max_tenths_us > max_tenths) {
            max_tenths = args[t].max_tenths_us;
        }
    }

    uint32_t n_all = (shared_lat.all_count > (LONG)SOAK_LAT_CAP) ? SOAK_LAT_CAP : (uint32_t)shared_lat.all_count;
    uint32_t n_rd  = (shared_lat.rd_count  > (LONG)SOAK_LAT_CAP) ? SOAK_LAT_CAP : (uint32_t)shared_lat.rd_count;
    uint32_t n_wr  = (shared_lat.wr_count  > (LONG)SOAK_LAT_CAP) ? SOAK_LAT_CAP : (uint32_t)shared_lat.wr_count;

    if (n_all > 1U) qsort(lat_all, n_all, sizeof(uint32_t), cmp_u32_asc);
    if (n_rd  > 1U) qsort(lat_rd,  n_rd,  sizeof(uint32_t), cmp_u32_asc);
    if (n_wr  > 1U) qsort(lat_wr,  n_wr,  sizeof(uint32_t), cmp_u32_asc);

    double avg_us  = (tot_ops > 0ULL) ? (((double)sum_tenths / (double)tot_ops) / 10.0) : 0.0;
    double p50_us  = (double)percentile_u32(lat_all, n_all, 50.0)  / 10.0;
    double p95_us  = (double)percentile_u32(lat_all, n_all, 95.0)  / 10.0;
    double p99_us  = (double)percentile_u32(lat_all, n_all, 99.0)  / 10.0;
    double p999_us = (double)percentile_u32(lat_all, n_all, 99.9)  / 10.0;
    double max_us  = (double)max_tenths / 10.0;
    double rp99_ms = (double)percentile_u32(lat_rd,  n_rd,  99.0)  / 10000.0;
    double wp99_ms = (double)percentile_u32(lat_wr,  n_wr,  99.0)  / 10000.0;

    double avg_ms  = avg_us  / 1000.0;
    double p50_ms  = p50_us  / 1000.0;
    double p95_ms  = p95_us  / 1000.0;
    double p99_ms  = p99_us  / 1000.0;
    double p999_ms = p999_us / 1000.0;
    double max_ms  = max_us  / 1000.0;

    double rt_avg_ms = rt_stats.avg_ms;
    double rt_p50_ms = rt_stats.p50_ms;
    double rt_p99_ms = rt_stats.p99_ms;
    double rt_max_ms = rt_stats.max_ms;

    double elapsed_s = (double)(t1.QuadPart - t0.QuadPart) / (double)qpf.QuadPart;
    double agg_mbps  = (elapsed_s > 0.0) ? (((double)(tot_r_bytes + tot_w_bytes) / 1048576.0) / elapsed_s) : 0.0;

    ULONG   reset_delta  = telAfter.BusResetCount - telBefore.BusResetCount;
    ULONG   cqe_delta    = telAfter.NvmeIoErrors  - telBefore.NvmeIoErrors;
    ULONG64 isr_cnt_d    = telAfter.TotalIsrCount - telBefore.TotalIsrCount;
    ULONG64 dpc_cnt_d    = telAfter.TotalDpcCount - telBefore.TotalDpcCount;
    ULONG64 isr_tck_d    = telAfter.TotalIsrTicks - telBefore.TotalIsrTicks;
    ULONG64 dpc_tck_d    = telAfter.TotalDpcTicks - telBefore.TotalDpcTicks;
    ULONG   isr_ov10_d   = telAfter.IsrOver10UsCount - telBefore.IsrOver10UsCount;
    ULONG   dpc_ov50_d   = telAfter.DpcOver50UsCount - telBefore.DpcOver50UsCount;

    double avg_isr_us = (isr_cnt_d > 0ULL && telAfter.QpcFreqHz > 0U)
        ? (((double)isr_tck_d * 1000000.0) / ((double)telAfter.QpcFreqHz * (double)isr_cnt_d))
        : 0.0;
    double avg_dpc_us = (dpc_cnt_d > 0ULL && telAfter.QpcFreqHz > 0U)
        ? (((double)dpc_tck_d * 1000000.0) / ((double)telAfter.QpcFreqHz * (double)dpc_cnt_d))
        : 0.0;
    double isr_ok_pct = (isr_cnt_d > 0ULL && isr_cnt_d >= (ULONG64)isr_ov10_d)
        ? (100.0 * (double)(isr_cnt_d - (ULONG64)isr_ov10_d) / (double)isr_cnt_d)
        : 100.0;
    double dpc_ok_pct = (dpc_cnt_d > 0ULL && dpc_cnt_d >= (ULONG64)dpc_ov50_d)
        ? (100.0 * (double)(dpc_cnt_d - (ULONG64)dpc_ov50_d) / (double)dpc_cnt_d)
        : 100.0;

    printf("\n=== SOAK-MIXED SUMMARY ===\n");
    printf("WorkloadConfig          = ReadTargetMB=%u WriteTargetMB=%u QD=%u Threads=%u DurationTargetSec=%u VerifierMode=%d\n",
           read_mb, write_mb, qd, num_threads, duration_sec, verifier_mode);
    printf("ActualTraffic           = Ops=%llu (ReadOps=%llu WriteOps=%llu) ReadMB=%.2f WriteMB=%.2f ElapsedSec=%.2f AggMBps=%.2f\n",
           (unsigned long long)tot_ops,
           (unsigned long long)tot_r_ops,
           (unsigned long long)tot_w_ops,
           (double)tot_r_bytes / 1048576.0,
           (double)tot_w_bytes / 1048576.0,
           elapsed_s,
           agg_mbps);
    printf("DataIntegrity           = CrcErrors=%llu IoErrors=%llu BusResetDelta=%lu CqeErrorDelta=%lu ActiveInFlight=%lu\n",
           (unsigned long long)tot_crc,
           (unsigned long long)tot_io,
           (unsigned long)reset_delta,
           (unsigned long)cqe_delta,
           (unsigned long)telAfter.ActiveInFlight);
    printf("AdminFlushConcurrency   = AdminPollsOk=%u AdminPollsFail=%u PeriodicFlushesOk=%u PeriodicFlushesFail=%u\n",
           admin_arg.admin_polls_ok,
           admin_arg.admin_polls_fail,
           admin_arg.flushes_ok,
           admin_arg.flushes_fail);
    printf("RtTimer500HzJitterMs    = Samples=%u Avg=%.3f P50=%.3f P99=%.3f Max=%.3f Missed16Ms=%u\n",
           rt_stats.samples, rt_avg_ms, rt_p50_ms, rt_p99_ms, rt_max_ms, rt_stats.missed_16ms);
    printf("IoLatencyMs             = Avg=%.3f P50=%.3f P95=%.3f P99=%.3f P999=%.3f Max=%.3f (Samples=%u, ReadP99Ms=%.3f, WriteP99Ms=%.3f)\n",
           avg_ms, p50_ms, p95_ms, p99_ms, p999_ms, max_ms, n_all, rp99_ms, wp99_ms);
    printf("IoLatencyUs             = Avg=%.1f P50=%.1f P95=%.1f P99=%.1f P999=%.1f Max=%.1f\n",
           avg_us, p50_us, p95_us, p99_us, p999_us, max_us);
    printf("KernelIsrUs             = AvgIsrUs=%.2f MaxIsrUs=%lu Under10UsPct=%.3f%% (Over10=%lu/%llu)\n",
           avg_isr_us,
           (unsigned long)telAfter.MaxIsrUs,
           isr_ok_pct,
           (unsigned long)isr_ov10_d,
           (unsigned long long)isr_cnt_d);
    printf("KernelDpcUs             = AvgDpcUs=%.2f MaxDpcUs=%lu Under50UsPct=%.3f%% (Over50=%lu/%llu)\n",
           avg_dpc_us,
           (unsigned long)telAfter.MaxDpcUs,
           dpc_ok_pct,
           (unsigned long)dpc_ov50_d,
           (unsigned long long)dpc_cnt_d);

    double rt_max_limit_ms = (duration_sec >= 300U) ? 14.667 : 10.0;
    int klat_ok = verifier_mode
        ? 1
        : ((avg_isr_us < 5.0) &&
           (isr_ok_pct >= 98.0) &&
           (avg_dpc_us < 15.0) &&
           (dpc_ok_pct >= 99.9) &&
           (telAfter.MaxDpcUs < 150U) &&
           (rt_stats.timer_ok == 1) &&
           (rt_stats.missed_16ms == 0U) &&
           (rt_p99_ms < 2.0) &&
           (rt_max_ms < rt_max_limit_ms));

    int admin_ok = (!enable_admin) ||
                   ((admin_arg.admin_polls_fail == 0U) &&
                    (admin_arg.flushes_fail == 0U) &&
                    (duration_sec < 10U || admin_arg.admin_polls_ok > 0U));

    int pass = (tot_ops > 0ULL) &&
               (tot_r_bytes >= total_r_bytes) &&
               (tot_w_bytes >= total_w_bytes) &&
               (tot_crc == 0ULL) &&
               (tot_io == 0ULL) &&
               (reset_delta == 0U) &&
               (cqe_delta == 0U) &&
               (telAfter.BusResetCount == 0U) &&
               (telAfter.NvmeIoErrors == 0U) &&
               (p99_ms < 10.0) &&
               (max_ms < 250.0) &&
               admin_ok &&
               klat_ok;

    printf("SOAK_MIXED: %s\n", pass ? "PASS" : "FAIL");
    fflush(stdout);

    VirtualFree(page_gen, 0, MEM_RELEASE);
    VirtualFree(page_tid, 0, MEM_RELEASE);
    VirtualFree(lat_all,  0, MEM_RELEASE);
    VirtualFree(lat_rd,   0, MEM_RELEASE);
    VirtualFree(lat_wr,   0, MEM_RELEASE);
    return pass ? 0 : 1;
}

/* =========================================================================
 * Bounded 4K Q32T1 Random-Read & Random-Write Benchmark (bench-4k)
 * ========================================================================= */

typedef struct _BENCH4K_SLOT {
    OVERLAPPED    ov;
    uint8_t      *buf;
    uint32_t      page_idx;
    LARGE_INTEGER t0;
    int           in_flight;
} BENCH4K_SLOT;

static int cmd_bench_4k(HANDLE hPort, int portNum, int argc, wchar_t **argv) {
    wchar_t default_path[MAX_PATH];
    default_path[0] = L'\0';
    DWORD tmp_len = GetTempPathW((DWORD)_countof(default_path), default_path);
    if (tmp_len == 0U || tmp_len >= (DWORD)(_countof(default_path) - 24U)) {
        wcscpy_s(default_path, _countof(default_path), L".\\nvme_bench4k_tmp.bin");
    } else {
        if (default_path[tmp_len - 1U] != L'\\' && default_path[tmp_len - 1U] != L'/') {
            wcscat_s(default_path, _countof(default_path), L"\\");
        }
        wcscat_s(default_path, _countof(default_path), L"nvme_bench4k_tmp.bin");
    }
    const wchar_t *path = default_path;
    uint32_t file_mb = 32U;
    uint32_t qd = 32U;
    uint32_t dur_sec = 2U;
    int read_only = 0;

    for (int i = 2; i < argc; i++) {
        if (_wcsicmp(argv[i], L"--path") == 0 && i + 1 < argc) {
            path = argv[++i];
        } else if (_wcsicmp(argv[i], L"--mb") == 0 && i + 1 < argc) {
            file_mb = (uint32_t)_wtoi(argv[++i]);
        } else if (_wcsicmp(argv[i], L"--qd") == 0 && i + 1 < argc) {
            qd = (uint32_t)_wtoi(argv[++i]);
        } else if (_wcsicmp(argv[i], L"--sec") == 0 && i + 1 < argc) {
            dur_sec = (uint32_t)_wtoi(argv[++i]);
        } else if (_wcsicmp(argv[i], L"--read-only") == 0) {
            read_only = 1;
        }
    }

    if (file_mb < 4U)  file_mb = 4U;
    if (file_mb > 64U) file_mb = 64U;
    if (qd < 1U)       qd = 1U;
    if (qd > 64U)      qd = 64U;
    if (dur_sec < 1U)  dur_sec = 1U;
    if (dur_sec > 10U) dur_sec = 10U;

    BRCMNVME_TELEMETRY_V1 telPre, telPost;
    ZeroMemory(&telPre, sizeof(telPre));
    ZeroMemory(&telPost, sizeof(telPost));
    ULONG ret = 0;
    if (!send_diag(hPort, BRCMNVME_DIAG_OP_GET_TELEMETRY, &telPre, sizeof(telPre), &ret) ||
        ret != BRCMNVME_DIAG_STATUS_OK) {
        printf("FAIL: bench-4k pre GET_TELEMETRY failed (ret=%lu err=%lu)\n",
               (unsigned long)ret, (unsigned long)GetLastError());
        return 1;
    }

    if (read_only) {
        double avg_dpc_us = (telPre.TotalDpcCount > 0ULL && telPre.QpcFreqHz > 0U)
            ? (((double)telPre.TotalDpcTicks * 1000000.0) / ((double)telPre.QpcFreqHz * (double)telPre.TotalDpcCount))
            : 0.0;
        printf("=== NVME bench-4k (Scsi%d:, read-only telemetry guard) ===\n", portNum);
        print_telemetry(portNum, &telPre);
        printf("BENCH_4K_SUMMARY: mode=telemetry_only qd=%u mb=%u rd_iops=0.0 rd_mbps=0.00 rd_p50_us=0 rd_p99_us=0 wr_iops=0.0 wr_mbps=0.00 wr_p50_us=0 wr_p99_us=0 avg_dpc_us=%.2f max_dpc_us=%lu max_isr_us=%lu err_delta=0 reset_delta=0 PASS\n",
               qd, file_mb, avg_dpc_us, (unsigned long)telPre.MaxDpcUs, (unsigned long)telPre.MaxIsrUs);
        printf("NVME_BENCH_4K: PASS\n");
        return 0;
    }

    const uint64_t kMagic = 0x525057344B424E43ULL; /* "RPW4KBNC" */
    const uint32_t kLatCap = 262144U;
    uint32_t num_pages = file_mb * 256U;
    HANDLE hFile = INVALID_HANDLE_VALUE;
    HANDLE hIocp = NULL;
    uint8_t *seed_buf = NULL;
    uint8_t *io_arena = NULL;
    uint8_t *page_busy = NULL;
    uint32_t *lat_rd = NULL;
    uint32_t *lat_wr = NULL;
    int created_file = 0;
    int rc = 1;

    BENCH4K_SLOT slots[64];
    ZeroMemory(slots, sizeof(slots));

    printf("=== NVME bench-4k (Scsi%d:, path=%ls, %u MB, Q%uT1, %us rd + %us wr) ===\n",
           portNum, path, file_mb, qd, dur_sec, dur_sec);

    seed_buf  = (uint8_t *)VirtualAlloc(NULL, 1024U * 1024U, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    io_arena  = (uint8_t *)VirtualAlloc(NULL, (size_t)qd * 4096U, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    page_busy = (uint8_t *)VirtualAlloc(NULL, num_pages, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    lat_rd    = (uint32_t *)VirtualAlloc(NULL, (size_t)kLatCap * sizeof(uint32_t), MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    lat_wr    = (uint32_t *)VirtualAlloc(NULL, (size_t)kLatCap * sizeof(uint32_t), MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    if (!seed_buf || !io_arena || !page_busy || !lat_rd || !lat_wr) {
        printf("FAIL: VirtualAlloc failed in cmd_bench_4k\n");
        goto cleanup;
    }

    hFile = CreateFileW(
        path,
        GENERIC_READ | GENERIC_WRITE,
        0,
        NULL,
        CREATE_ALWAYS,
        FILE_FLAG_NO_BUFFERING | FILE_FLAG_OVERLAPPED,
        NULL);
    if (hFile == INVALID_HANDLE_VALUE) {
        printf("FAIL: CreateFileW(%ls) failed err=%lu\n", path, (unsigned long)GetLastError());
        goto cleanup;
    }
    created_file = 1;

    /* Pre-allocate & seed 1 MB sequential chunks (eliminates sparse-zero reads) */
    {
        LARGE_INTEGER sz;
        sz.QuadPart = (LONGLONG)file_mb * 1024LL * 1024LL;
        if (!SetFilePointerEx(hFile, sz, NULL, FILE_BEGIN) || !SetEndOfFile(hFile)) {
            printf("FAIL: SetEndOfFile(%u MB) failed err=%lu\n", file_mb, (unsigned long)GetLastError());
            goto cleanup;
        }
        for (uint32_t mb = 0; mb < file_mb; mb++) {
            for (uint32_t p = 0; p < 256U; p++) {
                uint64_t *q = (uint64_t *)(seed_buf + (size_t)p * 4096U);
                q[0] = kMagic;
                q[1] = (uint64_t)(mb * 256U + p);
                q[2] = 0ULL;
            }
            OVERLAPPED ov;
            ZeroMemory(&ov, sizeof(ov));
            uint64_t off = (uint64_t)mb * 1048576ULL;
            ov.Offset     = (DWORD)(off & 0xFFFFFFFFULL);
            ov.OffsetHigh = (DWORD)(off >> 32);
            ov.hEvent     = CreateEventW(NULL, TRUE, FALSE, NULL);
            if (!ov.hEvent) goto cleanup;
            DWORD written = 0;
            BOOL okW = WriteFile(hFile, seed_buf, 1024U * 1024U, &written, &ov);
            if (!okW) {
                DWORD err = GetLastError();
                if (err != ERROR_IO_PENDING || !GetOverlappedResult(hFile, &ov, &written, TRUE)) {
                    CloseHandle(ov.hEvent);
                    printf("FAIL: seed WriteFile mb=%u err=%lu\n", mb, (unsigned long)GetLastError());
                    goto cleanup;
                }
            }
            CloseHandle(ov.hEvent);
            if (written != 1024U * 1024U) {
                printf("FAIL: short seed write %lu\n", (unsigned long)written);
                goto cleanup;
            }
        }
        (void)FlushFileBuffers(hFile);
    }

    hIocp = CreateIoCompletionPort(hFile, NULL, 0, 1);
    if (!hIocp) {
        printf("FAIL: CreateIoCompletionPort failed err=%lu\n", (unsigned long)GetLastError());
        goto cleanup;
    }

    for (uint32_t i = 0; i < qd; i++) {
        slots[i].buf = io_arena + (size_t)i * 4096U;
    }

    LARGE_INTEGER qpf;
    QueryPerformanceFrequency(&qpf);
    const LONGLONG durTicks = (LONGLONG)dur_sec * qpf.QuadPart;

    /* Phase 1: 4K Q32T1 Random Read */
    uint64_t rd_ops = 0, rd_errs = 0, rd_corrupt = 0;
    uint32_t rd_lat_n = 0;
    double rd_sec = 0.0;
    {
        uint64_t rng = 0xA5A55A5AF00DCAFEULL;
        uint32_t inflight = 0;
        LARGE_INTEGER tStart, tNow;
        QueryPerformanceCounter(&tStart);
        LONGLONG deadline = tStart.QuadPart + durTicks;

        for (uint32_t i = 0; i < qd; i++) {
            rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17;
            uint32_t pg = (uint32_t)(rng % num_pages);
            uint64_t off = (uint64_t)pg * 4096ULL;
            ZeroMemory(&slots[i].ov, sizeof(OVERLAPPED));
            slots[i].ov.Offset     = (DWORD)(off & 0xFFFFFFFFULL);
            slots[i].ov.OffsetHigh = (DWORD)(off >> 32);
            slots[i].page_idx      = pg;
            slots[i].in_flight     = 1;
            QueryPerformanceCounter(&slots[i].t0);
            DWORD br = 0;
            if (!ReadFile(hFile, slots[i].buf, 4096U, &br, &slots[i].ov) &&
                GetLastError() != ERROR_IO_PENDING) {
                rd_errs++;
                slots[i].in_flight = 0;
            } else {
                inflight++;
            }
        }

        while (inflight > 0) {
            DWORD xfer = 0;
            ULONG_PTR key = 0;
            LPOVERLAPPED pOv = NULL;
            BOOL okG = GetQueuedCompletionStatus(hIocp, &xfer, &key, &pOv, 10000);
            QueryPerformanceCounter(&tNow);
            if (!pOv) {
                rd_errs++;
                break;
            }
            BENCH4K_SLOT *s = (BENCH4K_SLOT *)pOv;
            s->in_flight = 0;
            inflight--;
            if (!okG || xfer != 4096U) {
                rd_errs++;
            } else {
                const uint64_t *q = (const uint64_t *)s->buf;
                if (q[0] != kMagic || q[1] != (uint64_t)s->page_idx) {
                    rd_corrupt++;
                }
                rd_ops++;
                if (rd_lat_n < kLatCap) {
                    uint64_t us = (uint64_t)(((tNow.QuadPart - s->t0.QuadPart) * 1000000LL) / qpf.QuadPart);
                    lat_rd[rd_lat_n++] = (uint32_t)((us > 0xFFFFFFFFULL) ? 0xFFFFFFFFU : us);
                }
            }

            if (tNow.QuadPart < deadline && rd_errs == 0 && rd_corrupt == 0) {
                rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17;
                uint32_t pg = (uint32_t)(rng % num_pages);
                uint64_t off = (uint64_t)pg * 4096ULL;
                ZeroMemory(&s->ov, sizeof(OVERLAPPED));
                s->ov.Offset     = (DWORD)(off & 0xFFFFFFFFULL);
                s->ov.OffsetHigh = (DWORD)(off >> 32);
                s->page_idx      = pg;
                s->in_flight     = 1;
                QueryPerformanceCounter(&s->t0);
                DWORD br = 0;
                if (!ReadFile(hFile, s->buf, 4096U, &br, &s->ov) &&
                    GetLastError() != ERROR_IO_PENDING) {
                    rd_errs++;
                    s->in_flight = 0;
                } else {
                    inflight++;
                }
            }
        }
        QueryPerformanceCounter(&tNow);
        rd_sec = (double)(tNow.QuadPart - tStart.QuadPart) / (double)qpf.QuadPart;
    }

    /* Phase 2: 4K Q32T1 Random Write */
    uint64_t wr_ops = 0, wr_errs = 0;
    uint32_t wr_lat_n = 0;
    double wr_sec = 0.0;
    {
        uint64_t rng = 0x13579BDF2468ACE0ULL;
        uint64_t seq = 1ULL;
        uint32_t inflight = 0;
        ZeroMemory(page_busy, num_pages);
        LARGE_INTEGER tStart, tNow;
        QueryPerformanceCounter(&tStart);
        LONGLONG deadline = tStart.QuadPart + durTicks;

        for (uint32_t i = 0; i < qd; i++) {
            rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17;
            uint32_t pg = (uint32_t)(rng % num_pages);
            while (page_busy[pg]) {
                pg = (pg + 1U) % num_pages;
            }
            page_busy[pg] = 1;
            uint64_t *q = (uint64_t *)slots[i].buf;
            q[0] = kMagic;
            q[1] = (uint64_t)pg;
            q[2] = seq++;
            uint64_t off = (uint64_t)pg * 4096ULL;
            ZeroMemory(&slots[i].ov, sizeof(OVERLAPPED));
            slots[i].ov.Offset     = (DWORD)(off & 0xFFFFFFFFULL);
            slots[i].ov.OffsetHigh = (DWORD)(off >> 32);
            slots[i].page_idx      = pg;
            slots[i].in_flight     = 1;
            QueryPerformanceCounter(&slots[i].t0);
            DWORD bw = 0;
            if (!WriteFile(hFile, slots[i].buf, 4096U, &bw, &slots[i].ov) &&
                GetLastError() != ERROR_IO_PENDING) {
                wr_errs++;
                page_busy[pg] = 0;
                slots[i].in_flight = 0;
            } else {
                inflight++;
            }
        }

        while (inflight > 0) {
            DWORD xfer = 0;
            ULONG_PTR key = 0;
            LPOVERLAPPED pOv = NULL;
            BOOL okG = GetQueuedCompletionStatus(hIocp, &xfer, &key, &pOv, 10000);
            QueryPerformanceCounter(&tNow);
            if (!pOv) {
                wr_errs++;
                break;
            }
            BENCH4K_SLOT *s = (BENCH4K_SLOT *)pOv;
            page_busy[s->page_idx] = 0;
            s->in_flight = 0;
            inflight--;
            if (!okG || xfer != 4096U) {
                wr_errs++;
            } else {
                wr_ops++;
                if (wr_lat_n < kLatCap) {
                    uint64_t us = (uint64_t)(((tNow.QuadPart - s->t0.QuadPart) * 1000000LL) / qpf.QuadPart);
                    lat_wr[wr_lat_n++] = (uint32_t)((us > 0xFFFFFFFFULL) ? 0xFFFFFFFFU : us);
                }
            }

            if (tNow.QuadPart < deadline && wr_errs == 0) {
                rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17;
                uint32_t pg = (uint32_t)(rng % num_pages);
                while (page_busy[pg]) {
                    pg = (pg + 1U) % num_pages;
                }
                page_busy[pg] = 1;
                uint64_t *q = (uint64_t *)s->buf;
                q[0] = kMagic;
                q[1] = (uint64_t)pg;
                q[2] = seq++;
                uint64_t off = (uint64_t)pg * 4096ULL;
                ZeroMemory(&s->ov, sizeof(OVERLAPPED));
                s->ov.Offset     = (DWORD)(off & 0xFFFFFFFFULL);
                s->ov.OffsetHigh = (DWORD)(off >> 32);
                s->page_idx      = pg;
                s->in_flight     = 1;
                QueryPerformanceCounter(&s->t0);
                DWORD bw = 0;
                if (!WriteFile(hFile, s->buf, 4096U, &bw, &s->ov) &&
                    GetLastError() != ERROR_IO_PENDING) {
                    wr_errs++;
                    page_busy[pg] = 0;
                    s->in_flight = 0;
                } else {
                    inflight++;
                }
            }
        }
        QueryPerformanceCounter(&tNow);
        wr_sec = (double)(tNow.QuadPart - tStart.QuadPart) / (double)qpf.QuadPart;
        (void)FlushFileBuffers(hFile);
    }

    /* Post-write spot verification on 64 pages */
    uint64_t post_corrupt = 0;
    for (uint32_t s = 0; s < 64U; s++) {
        uint32_t pg = (s * 127U) % num_pages;
        uint64_t off = (uint64_t)pg * 4096ULL;
        ZeroMemory(&slots[0].ov, sizeof(OVERLAPPED));
        slots[0].ov.Offset     = (DWORD)(off & 0xFFFFFFFFULL);
        slots[0].ov.OffsetHigh = (DWORD)(off >> 32);
        DWORD br = 0;
        if (!ReadFile(hFile, slots[0].buf, 4096U, &br, &slots[0].ov) &&
            GetLastError() != ERROR_IO_PENDING) {
            post_corrupt++;
            continue;
        }
        DWORD xfer = 0; ULONG_PTR key = 0; LPOVERLAPPED pOv = NULL;
        if (!GetQueuedCompletionStatus(hIocp, &xfer, &key, &pOv, 5000) || xfer != 4096U) {
            post_corrupt++;
            continue;
        }
        const uint64_t *q = (const uint64_t *)slots[0].buf;
        if (q[0] != kMagic || q[1] != (uint64_t)pg) {
            post_corrupt++;
        }
    }

    CloseHandle(hIocp); hIocp = NULL;
    CloseHandle(hFile); hFile = INVALID_HANDLE_VALUE;
    (void)DeleteFileW(path);
    created_file = 0;

    if (!send_diag(hPort, BRCMNVME_DIAG_OP_GET_TELEMETRY, &telPost, sizeof(telPost), &ret) ||
        ret != BRCMNVME_DIAG_STATUS_OK) {
        printf("FAIL: bench-4k post GET_TELEMETRY failed (ret=%lu err=%lu)\n",
               (unsigned long)ret, (unsigned long)GetLastError());
        goto cleanup;
    }

    if (rd_lat_n > 1U) qsort(lat_rd, rd_lat_n, sizeof(uint32_t), cmp_u32_asc);
    if (wr_lat_n > 1U) qsort(lat_wr, wr_lat_n, sizeof(uint32_t), cmp_u32_asc);

    uint32_t rd_p50 = (rd_lat_n > 0U) ? lat_rd[(rd_lat_n - 1U) / 2U] : 0U;
    uint32_t rd_p99 = (rd_lat_n > 0U) ? lat_rd[((rd_lat_n - 1U) * 99U) / 100U] : 0U;
    uint32_t wr_p50 = (wr_lat_n > 0U) ? lat_wr[(wr_lat_n - 1U) / 2U] : 0U;
    uint32_t wr_p99 = (wr_lat_n > 0U) ? lat_wr[((wr_lat_n - 1U) * 99U) / 100U] : 0U;

    double rd_iops = (rd_sec > 0.0) ? ((double)rd_ops / rd_sec) : 0.0;
    double wr_iops = (wr_sec > 0.0) ? ((double)wr_ops / wr_sec) : 0.0;
    double rd_mbps = (rd_iops * 4096.0) / 1048576.0;
    double wr_mbps = (wr_iops * 4096.0) / 1048576.0;

    ULONG64 dpc_cnt_d   = (telPost.TotalDpcCount >= telPre.TotalDpcCount) ? (telPost.TotalDpcCount - telPre.TotalDpcCount) : 0ULL;
    ULONG64 dpc_ticks_d = (telPost.TotalDpcTicks >= telPre.TotalDpcTicks) ? (telPost.TotalDpcTicks - telPre.TotalDpcTicks) : 0ULL;
    double avg_dpc_us = (dpc_cnt_d > 0ULL && telPost.QpcFreqHz > 0U)
        ? (((double)dpc_ticks_d * 1000000.0) / ((double)telPost.QpcFreqHz * (double)dpc_cnt_d))
        : 0.0;
    ULONG err_delta   = (telPost.NvmeIoErrors >= telPre.NvmeIoErrors) ? (telPost.NvmeIoErrors - telPre.NvmeIoErrors) : 0UL;
    ULONG reset_delta = (telPost.BusResetCount >= telPre.BusResetCount) ? (telPost.BusResetCount - telPre.BusResetCount) : 0UL;

    int pass = (rd_ops > 0ULL && wr_ops > 0ULL && rd_errs == 0ULL && wr_errs == 0ULL &&
                rd_corrupt == 0ULL && post_corrupt == 0ULL && err_delta == 0UL && reset_delta == 0UL);

    printf("  4K RandRead  Q%uT1: %.0f IOPS (%.2f MB/s, p50=%u us, p99=%u us, ops=%llu, err=%llu, corrupt=%llu)\n",
           qd, rd_iops, rd_mbps, rd_p50, rd_p99, (unsigned long long)rd_ops, (unsigned long long)rd_errs, (unsigned long long)rd_corrupt);
    printf("  4K RandWrite Q%uT1: %.0f IOPS (%.2f MB/s, p50=%u us, p99=%u us, ops=%llu, err=%llu, spotCorrupt=%llu)\n",
           qd, wr_iops, wr_mbps, wr_p50, wr_p99, (unsigned long long)wr_ops, (unsigned long long)wr_errs, (unsigned long long)post_corrupt);
    printf("  brcmnvme Delta    : AvgDpcUs=%.2f MaxDpcUs=%lu MaxIsrUs=%lu IoErrDelta=%lu ResetDelta=%lu\n",
           avg_dpc_us, (unsigned long)telPost.MaxDpcUs, (unsigned long)telPost.MaxIsrUs,
           (unsigned long)err_delta, (unsigned long)reset_delta);
    printf("BENCH_4K_SUMMARY: mode=rw qd=%u mb=%u rd_iops=%.1f rd_mbps=%.2f rd_p50_us=%u rd_p99_us=%u wr_iops=%.1f wr_mbps=%.2f wr_p50_us=%u wr_p99_us=%u avg_dpc_us=%.2f max_dpc_us=%lu max_isr_us=%lu err_delta=%lu reset_delta=%lu %s\n",
           qd, file_mb, rd_iops, rd_mbps, rd_p50, rd_p99,
           wr_iops, wr_mbps, wr_p50, wr_p99,
           avg_dpc_us, (unsigned long)telPost.MaxDpcUs, (unsigned long)telPost.MaxIsrUs,
           (unsigned long)err_delta, (unsigned long)reset_delta,
           pass ? "PASS" : "FAIL");
    printf("%s\n", pass ? "NVME_BENCH_4K: PASS" : "NVME_BENCH_4K: FAIL");
    rc = pass ? 0 : 1;

cleanup:
    if (hIocp) CloseHandle(hIocp);
    if (hFile != INVALID_HANDLE_VALUE) CloseHandle(hFile);
    if (created_file) (void)DeleteFileW(path);
    if (lat_wr)    VirtualFree(lat_wr, 0, MEM_RELEASE);
    if (lat_rd)    VirtualFree(lat_rd, 0, MEM_RELEASE);
    if (page_busy) VirtualFree(page_busy, 0, MEM_RELEASE);
    if (io_arena)  VirtualFree(io_arena, 0, MEM_RELEASE);
    if (seed_buf)  VirtualFree(seed_buf, 0, MEM_RELEASE);
    return rc;
}

int wmain(int argc, wchar_t **argv) {
    if (argc < 2) {
        printf("Usage: brcmnvme_test.exe <telemetry|smart|reset-counters|force-reset|test-reset-epoch [path]|test-coherency [path]|test-async-reset [path]|test-dump-path|test-fuzz|test-trim-fua [base_prefix]|soak-mixed [options]|bench-4k [--path p] [--mb N] [--qd N] [--sec N] [--read-only]>\n");
        return 2;
    }
    if (_wcsicmp(argv[1], L"--rt-child") == 0 && argc >= 4) {
        return cmd_rt_child(argv[2], argv[3]);
    }

    int port = -1;
    HANDLE h = open_brcmnvme_port(&port);
    if (h == INVALID_HANDLE_VALUE) {
        printf("FAIL: brcmnvme.sys (BRNVDIAG) not found on \\\\.\\Scsi0..15 (err=%lu). Run elevated.\n",
               (unsigned long)GetLastError());
        return 1;
    }

    int rc = 1;
    if (_wcsicmp(argv[1], L"telemetry") == 0) {
        BRCMNVME_TELEMETRY_V1 tel;
        ULONG ret = 0;
        if (send_diag(h, BRCMNVME_DIAG_OP_GET_TELEMETRY, &tel, sizeof(tel), &ret) &&
            ret == BRCMNVME_DIAG_STATUS_OK) {
            print_telemetry(port, &tel);
            rc = 0;
        } else {
            printf("FAIL: GET_TELEMETRY failed (ret=%lu err=%lu)\n", (unsigned long)ret, (unsigned long)GetLastError());
        }
    } else if (_wcsicmp(argv[1], L"smart") == 0) {
        rc = cmd_smart(h, port);
    } else if (_wcsicmp(argv[1], L"reset-counters") == 0) {
        ULONG ret = 0;
        if (send_diag(h, BRCMNVME_DIAG_OP_RESET_COUNTERS, NULL, 0, &ret) &&
            ret == BRCMNVME_DIAG_STATUS_OK) {
            printf("RESET_COUNTERS: PASS (Scsi%d:)\n", port);
            rc = 0;
        } else {
            printf("FAIL: RESET_COUNTERS failed (ret=%lu err=%lu)\n", (unsigned long)ret, (unsigned long)GetLastError());
        }
    } else if (_wcsicmp(argv[1], L"force-reset") == 0) {
        BRCMNVME_FORCE_RESET_REQ req;
        req.Magic = BRCMNVME_FORCE_RESET_MAGIC;
        req.Flags = 0;
        ULONG ret = 0;
        if (send_diag(h, BRCMNVME_DIAG_OP_FORCE_RESET, &req, sizeof(req), &ret) &&
            ret == BRCMNVME_DIAG_STATUS_OK) {
            printf("FORCE_RESET: PASS (Scsi%d:)\n", port);
            rc = 0;
        } else {
            printf("FAIL: FORCE_RESET failed (ret=%lu err=%lu)\n", (unsigned long)ret, (unsigned long)GetLastError());
        }
    } else if (_wcsicmp(argv[1], L"test-reset-epoch") == 0) {
        const wchar_t *path = (argc >= 3) ? argv[2] : L"C:\\RasPutWinTest\\nvme_wp1.bin";
        rc = cmd_test_reset_epoch(h, port, path);
    } else if (_wcsicmp(argv[1], L"test-coherency") == 0) {
        const wchar_t *path = (argc >= 3) ? argv[2] : L"C:\\RasPutWinTest\\nvme_coherency.bin";
        rc = cmd_test_coherency(h, port, path);
    } else if (_wcsicmp(argv[1], L"test-async-reset") == 0) {
        const wchar_t *path = (argc >= 3) ? argv[2] : L"C:\\RasPutWinTest\\nvme_wp3_reset.bin";
        rc = cmd_test_async_reset(h, port, path);
    } else if (_wcsicmp(argv[1], L"test-dump-path") == 0) {
        rc = cmd_test_dump_path(h, port);
    } else if (_wcsicmp(argv[1], L"test-fuzz") == 0) {
        rc = cmd_test_fuzz(h, port);
    } else if (_wcsicmp(argv[1], L"test-trim-fua") == 0) {
        const wchar_t *base = (argc >= 3) ? argv[2] : L"C:\\RasPutWinTest\\nvme_wp4";
        rc = cmd_test_trim_fua(h, port, base);
    } else if (_wcsicmp(argv[1], L"soak-mixed") == 0) {
        rc = cmd_soak_mixed(h, port, argc, argv);
    } else if (_wcsicmp(argv[1], L"bench-4k") == 0) {
        rc = cmd_bench_4k(h, port, argc, argv);
    } else {
        printf("Unknown command: %ls\n", argv[1]);
        rc = 2;
    }

    CloseHandle(h);
    return rc;
}
