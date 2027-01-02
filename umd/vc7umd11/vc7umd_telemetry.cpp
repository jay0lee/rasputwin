/*
 * RasPutWin - VideoCore VII D3D11 UMD Opt-In Per-Present Telemetry (vc7umd_telemetry.cpp)
 *
 * Implements zero-I/O, AppContainer-safe opt-in telemetry via Windows ETW TraceLogging:
 *   Provider Name : RasPutWin.Vc7Umd11.UxPerf
 *   Provider GUID : {8B7C4E91-5A2D-4F18-9C63-2E4D8A1B7F05}
 *
 * Security & Performance Properties:
 *   - Zero file-system I/O, zero registry queries, zero directory ACL mutations,
 *     and zero heap-pointer disclosure in dwm.exe or sandboxed browser GPU processes.
 *   - When no ETW trace session enables the provider GUID, TraceLoggingProviderEnabled
 *     evaluates a single user-mode memory word (zero syscalls, zero hot-path overhead).
 *   - Dynamically activates/deactivates on live D3D11 devices (including persistent
 *     dwm.exe) as ETW trace sessions start and stop.
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: MIT
 */

#include "vc7umd11.h"
#include <TraceLoggingProvider.h>
#include <string.h>

/* {8B7C4E91-5A2D-4F18-9C63-2E4D8A1B7F05} */
TRACELOGGING_DEFINE_PROVIDER(
    g_Vc7UxPerfTraceProvider,
    "RasPutWin.Vc7Umd11.UxPerf",
    (0x8b7c4e91, 0x5a2d, 0x4f18, 0x9c, 0x63, 0x2e, 0x4d, 0x8a, 0x1b, 0x7f, 0x05));

namespace {

static SRWLOCK s_ProviderLock     = SRWLOCK_INIT;
static LONG    s_ProviderRefCount = 0L;

static VOID ResetDeviceTraceCounters(VC7_UMD_DEVICE *Dev)
{
    (void)InterlockedExchange64(&Dev->TraceCounters.DrawCalls, 0LL);
    (void)InterlockedExchange64(&Dev->TraceCounters.JobFlushes, 0LL);
    (void)InterlockedExchange64(&Dev->TraceCounters.FenceWaitUs, 0LL);
    (void)InterlockedExchange64(&Dev->TraceCounters.ShaderCompiles, 0LL);
    (void)InterlockedExchange64(&Dev->TraceCounters.ShaderCompileUs, 0LL);
    (void)InterlockedExchange64(&Dev->TraceCounters.ShaderCacheHits, 0LL);
    (void)InterlockedExchange64(&Dev->TraceCounters.ShaderCacheMisses, 0LL);
    (void)InterlockedExchange64(&Dev->TraceCounters.BoAllocs, 0LL);
    (void)InterlockedExchange64(&Dev->TraceCounters.BoPoolHits, 0LL);
    (void)InterlockedExchange64(&Dev->TraceCounters.TextureUploads, 0LL);
    (void)InterlockedExchange64(&Dev->TraceCounters.ReadbackWaitUs, 0LL);
    (void)InterlockedExchange64(&Dev->TraceCounters.BlendDualSrcDraws, 0LL);
}

} /* anonymous namespace */

extern "C" BOOL Vc7UmdTraceIsProviderEnabled(void)
{
    return TraceLoggingProviderEnabled(g_Vc7UxPerfTraceProvider, 4, 0) ? TRUE : FALSE;
}

extern "C" VOID Vc7UmdTraceInit(VC7_UMD_DEVICE *Dev)
{
    if (!Dev) {
        return;
    }

    LARGE_INTEGER qpf, qpc;
    if (!QueryPerformanceFrequency(&qpf) || qpf.QuadPart <= 0LL) {
        qpf.QuadPart = 10000000LL;
    }
    if (!QueryPerformanceCounter(&qpc)) {
        qpc.QuadPart = 0LL;
    }

    InitializeSRWLock(&Dev->TraceLock);
    memset((void *)&Dev->TraceCounters, 0, sizeof(Dev->TraceCounters));
    Dev->TracePid            = GetCurrentProcessId();
    Dev->TraceFrameIdx       = 0ull;
    Dev->TraceQpcFreq        = qpf.QuadPart;
    Dev->TraceStartQpc       = qpc.QuadPart;
    Dev->TraceLastPresentQpc = qpc.QuadPart;
    Dev->TraceEnabled        = FALSE;
    Dev->TraceRegistered     = FALSE;

    AcquireSRWLockExclusive(&s_ProviderLock);
    if (s_ProviderRefCount == 0L) {
        (void)TraceLoggingRegister(g_Vc7UxPerfTraceProvider);
    }
    s_ProviderRefCount++;
    Dev->TraceRegistered = TRUE;
    ReleaseSRWLockExclusive(&s_ProviderLock);

    if (TraceLoggingProviderEnabled(g_Vc7UxPerfTraceProvider, 4, 0)) {
        Dev->TraceEnabled = TRUE;
    }
}

extern "C" VOID Vc7UmdTraceDestroy(VC7_UMD_DEVICE *Dev)
{
    if (!Dev) {
        return;
    }

    AcquireSRWLockExclusive(&Dev->TraceLock);
    Dev->TraceEnabled = FALSE;
    ReleaseSRWLockExclusive(&Dev->TraceLock);

    if (Dev->TraceRegistered) {
        AcquireSRWLockExclusive(&s_ProviderLock);
        Dev->TraceRegistered = FALSE;
        if (s_ProviderRefCount > 0L) {
            s_ProviderRefCount--;
            if (s_ProviderRefCount == 0L) {
                TraceLoggingUnregister(g_Vc7UxPerfTraceProvider);
            }
        }
        ReleaseSRWLockExclusive(&s_ProviderLock);
    }
}

extern "C" VOID Vc7UmdTraceOnPresent(VC7_UMD_DEVICE *Dev)
{
    if (!Dev) {
        return;
    }

    const BOOL provEnabled = TraceLoggingProviderEnabled(g_Vc7UxPerfTraceProvider, 4, 0)
        ? TRUE : FALSE;
    if (!provEnabled) {
        if (Dev->TraceEnabled) {
            AcquireSRWLockExclusive(&Dev->TraceLock);
            Dev->TraceEnabled  = FALSE;
            Dev->TraceFrameIdx = 0ull;
            ResetDeviceTraceCounters(Dev);
            ReleaseSRWLockExclusive(&Dev->TraceLock);
        }
        return;
    }

    const LONGLONG nowQpc = Vc7UmdTraceQpcNow();

    UINT64 frameIdx          = 0ull;
    UINT64 wallUs            = 0ull;
    UINT64 presentDeltaUs    = 0ull;
    UINT64 drawCalls         = 0ull;
    UINT64 jobFlushes        = 0ull;
    UINT64 fenceWaitUs       = 0ull;
    UINT64 shaderCompiles    = 0ull;
    UINT64 shaderCompileUs   = 0ull;
    UINT64 shaderCacheHits   = 0ull;
    UINT64 shaderCacheMisses = 0ull;
    UINT64 boAllocs          = 0ull;
    UINT64 boPoolHits        = 0ull;
    UINT64 textureUploads    = 0ull;
    UINT64 readbackWaitUs    = 0ull;
    UINT64 blendDualSrcDraws = 0ull;

    AcquireSRWLockExclusive(&Dev->TraceLock);
    if (!Dev->TraceEnabled) {
        /* ETW session dynamically attached to a live device (e.g. persistent dwm.exe):
         * latch a clean session origin and clear stale pre-session counters. */
        ResetDeviceTraceCounters(Dev);
        Dev->TraceFrameIdx       = 0ull;
        Dev->TraceStartQpc       = nowQpc;
        Dev->TraceLastPresentQpc = nowQpc;
        Dev->TraceEnabled        = TRUE;
    } else {
        drawCalls         = (UINT64)InterlockedExchange64(&Dev->TraceCounters.DrawCalls, 0LL);
        jobFlushes        = (UINT64)InterlockedExchange64(&Dev->TraceCounters.JobFlushes, 0LL);
        fenceWaitUs       = (UINT64)InterlockedExchange64(&Dev->TraceCounters.FenceWaitUs, 0LL);
        shaderCompiles    = (UINT64)InterlockedExchange64(&Dev->TraceCounters.ShaderCompiles, 0LL);
        shaderCompileUs   = (UINT64)InterlockedExchange64(&Dev->TraceCounters.ShaderCompileUs, 0LL);
        shaderCacheHits   = (UINT64)InterlockedExchange64(&Dev->TraceCounters.ShaderCacheHits, 0LL);
        shaderCacheMisses = (UINT64)InterlockedExchange64(&Dev->TraceCounters.ShaderCacheMisses, 0LL);
        boAllocs          = (UINT64)InterlockedExchange64(&Dev->TraceCounters.BoAllocs, 0LL);
        boPoolHits        = (UINT64)InterlockedExchange64(&Dev->TraceCounters.BoPoolHits, 0LL);
        textureUploads    = (UINT64)InterlockedExchange64(&Dev->TraceCounters.TextureUploads, 0LL);
        readbackWaitUs    = (UINT64)InterlockedExchange64(&Dev->TraceCounters.ReadbackWaitUs, 0LL);
        blendDualSrcDraws = (UINT64)InterlockedExchange64(&Dev->TraceCounters.BlendDualSrcDraws, 0LL);
    }

    frameIdx = Dev->TraceFrameIdx++;
    wallUs   = Vc7UmdTraceTicksToUs(nowQpc - Dev->TraceStartQpc, Dev->TraceQpcFreq);
    presentDeltaUs = (frameIdx == 0ull)
        ? 0ull
        : Vc7UmdTraceTicksToUs(nowQpc - Dev->TraceLastPresentQpc, Dev->TraceQpcFreq);
    Dev->TraceLastPresentQpc = nowQpc;
    ReleaseSRWLockExclusive(&Dev->TraceLock);

    const UINT32 pid = (UINT32)Dev->TracePid;
    TraceLoggingWrite(
        g_Vc7UxPerfTraceProvider,
        "PresentFrame",
        TraceLoggingLevel(4),
        TraceLoggingUInt32(pid,               "pid"),
        TraceLoggingUInt64(frameIdx,          "frame_idx"),
        TraceLoggingUInt64(wallUs,            "wall_us"),
        TraceLoggingUInt64(presentDeltaUs,    "present_delta_us"),
        TraceLoggingUInt64(drawCalls,         "draw_calls"),
        TraceLoggingUInt64(jobFlushes,        "job_flushes"),
        TraceLoggingUInt64(fenceWaitUs,       "fence_wait_us"),
        TraceLoggingUInt64(shaderCompiles,    "shader_compiles"),
        TraceLoggingUInt64(shaderCompileUs,   "shader_compile_us"),
        TraceLoggingUInt64(shaderCacheHits,   "shader_cache_hits"),
        TraceLoggingUInt64(shaderCacheMisses, "shader_cache_misses"),
        TraceLoggingUInt64(boAllocs,          "bo_allocs"),
        TraceLoggingUInt64(boPoolHits,        "bo_pool_hits"),
        TraceLoggingUInt64(textureUploads,    "texture_uploads"),
        TraceLoggingUInt64(readbackWaitUs,    "readback_wait_us"),
        TraceLoggingUInt64(blendDualSrcDraws, "blend_dual_src_draws"));
}
