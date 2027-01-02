/*
 * RasPutWin - VideoCore VII D3D11 UMD Device, Virtual Context & Ring (vc7umd_device.cpp)
 *
 * Implements:
 *   - CalcPrivateDeviceSize, CreateDevice, DestroyDevice
 *   - WDDM 2.0 paging queue (pfnCreatePagingQueueCb), Node 0 virtual context
 *     (pfnCreateContextVirtualCb), and monitored fence (pfnCreateSynchronizationObject2Cb)
 *   - 8-slot rolling CmdBo (64 KB) + tiered ArenaBo (512 KB -> 4 MB -> 24 MB) WC ring
 *   - Lazy 2 MB QmaBo + 256 KB..1 MB QtsBo TBDR binner allocations
 *   - Persistent 512 KB chained QPU ShaderSlab allocator (+16B prefetch pad)
 *   - Vc7UmdFlushCommandStream (_WriteBarrier + __dmb(OSHST) + SubmitCommand + SignalFromGpu2)
 *   - Complete non-NULL D3DWDDM2_2DDI_DEVICEFUNCS / DXGI base function table wiring
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: MIT
 */

#include "vc7umd11.h"
#include <string.h>

#ifndef STATUS_PENDING
#define STATUS_PENDING ((HRESULT)0x00000103L)
#endif

static inline UINT64 AlignUp64(UINT64 Val, UINT64 Align)
{
    return (Val + Align - 1ull) & ~(Align - 1ull);
}

static inline UINT32 AlignUp32(UINT32 Val, UINT32 Align)
{
    return (Val + Align - 1u) & ~(Align - 1u);
}

static inline void Vc7UmdWcWriteBarrier(void)
{
    _WriteBarrier();
#if defined(_M_ARM64)
    __dmb(_ARM64_BARRIER_OSHST);
#else
    MemoryBarrier();
#endif
}

/* =========================================================================
 * Paging & Monitored Fence Wait Helpers
 * ========================================================================= */

extern "C" VOID Vc7UmdYieldShortWait(VC7_UMD_DEVICE *Dev)
{
    if (!Dev) {
        SwitchToThread();
        return;
    }
    if (!Dev->HiWaitTimerTried) {
        Dev->HiWaitTimerTried = TRUE;
        const DWORD kTimerAccess = TIMER_MODIFY_STATE | SYNCHRONIZE;
        HANDLE h = CreateWaitableTimerExW(
            NULL, NULL, 0x00000002u /* CREATE_WAITABLE_TIMER_HIGH_RESOLUTION */, kTimerAccess);
        if (h == NULL) {
            h = CreateWaitableTimerExW(NULL, NULL, 0u, kTimerAccess);
        }
        if (h != NULL) {
            if (InterlockedCompareExchangePointer(&Dev->hHiWaitTimer, h, NULL) != NULL) {
                CloseHandle(h);
            }
        }
    }
    if (Dev->hHiWaitTimer != NULL) {
        LARGE_INTEGER due;
        due.QuadPart = -3500LL; /* 0.35 ms high-resolution yield */
        if (SetWaitableTimer(Dev->hHiWaitTimer, &due, 0, NULL, NULL, FALSE)) {
            (void)WaitForSingleObject(Dev->hHiWaitTimer, 5u);
            return;
        }
    }
    SwitchToThread();
}

static inline BOOL Vc7UmdSpinPollFenceVa(
    VC7_UMD_DEVICE *Dev,
    volatile UINT64 *FenceVa,
    UINT64 TargetValue)
{
    if (!FenceVa) {
        return FALSE;
    }
    if (*FenceVa >= TargetValue) {
        return TRUE;
    }
    if (Dev && Dev->DeviceLost) {
        return FALSE;
    }

    /* Fast user-mode spin up to ~200 us, then brief cached high-res timer yields up to 12 ms
     * (< 1 VSync frame) before falling back to kernel WaitForSynchronizationObjectFromCpuCb. */
    static volatile LONGLONG s_QpcFreq = 0;
    LONGLONG freq = InterlockedCompareExchange64(&s_QpcFreq, 0LL, 0LL);
    if (freq <= 0LL) {
        LARGE_INTEGER liFreq;
        if (QueryPerformanceFrequency(&liFreq) && liFreq.QuadPart > 0LL) {
            freq = liFreq.QuadPart;
            (void)InterlockedExchange64(&s_QpcFreq, freq);
        }
    }
    if (freq > 0LL) {
        LARGE_INTEGER t0, tNow;
        if (QueryPerformanceCounter(&t0)) {
            LONGLONG spinTicks = (freq * 200LL)   / 1000000LL; /* 200 us fast spin */
            LONGLONG maxTicks  = (freq * 12000LL) / 1000000LL; /* 12 ms total before kernel wait */
            if (spinTicks < 1LL) spinTicks = 1LL;
            if (maxTicks < spinTicks) maxTicks = spinTicks;
            do {
                if (Dev && Dev->DeviceLost) {
                    return FALSE;
                }
                for (UINT32 spin = 0; spin < 64u; ++spin) {
                    if (*FenceVa >= TargetValue) {
                        return TRUE;
                    }
                    YieldProcessor();
                }
                if (!QueryPerformanceCounter(&tNow)) {
                    break;
                }
                if ((tNow.QuadPart - t0.QuadPart) >= spinTicks) {
                    Vc7UmdYieldShortWait(Dev);
                    if (*FenceVa >= TargetValue) {
                        return TRUE;
                    }
                    if (!QueryPerformanceCounter(&tNow)) {
                        break;
                    }
                }
            } while ((tNow.QuadPart - t0.QuadPart) < maxTicks);
        }
    }
    return (*FenceVa >= TargetValue) ? TRUE : FALSE;
}

extern "C" HRESULT Vc7UmdWaitPagingFence(VC7_UMD_DEVICE *Dev, UINT64 TargetValue)
{
    if (!Dev || TargetValue == 0 || !Dev->hPagingFence) {
        return S_OK;
    }
    if (Dev->pPagingFenceCpuVa && *Dev->pPagingFenceCpuVa >= TargetValue) {
        return S_OK;
    }
    const BOOL trace  = Dev->TraceEnabled;
    const LONGLONG t0 = trace ? Vc7UmdTraceQpcNow() : 0LL;
    if (Vc7UmdSpinPollFenceVa(Dev, Dev->pPagingFenceCpuVa, TargetValue)) {
        if (trace) {
            Vc7UmdTraceAddFenceWaitTicks(Dev, Vc7UmdTraceQpcNow() - t0);
        }
        return S_OK;
    }
    if (Dev->DeviceLost) {
        return D3DDDIERR_DEVICEREMOVED;
    }
    if (!Dev->KTCallbacks.pfnWaitForSynchronizationObjectFromCpuCb) {
        return E_FAIL;
    }

    D3DDDICB_WAITFORSYNCHRONIZATIONOBJECTFROMCPU wait;
    memset(&wait, 0, sizeof(wait));
    wait.ObjectCount       = 1;
    wait.ObjectHandleArray = &Dev->hPagingFence;
    wait.FenceValueArray   = &TargetValue;
    wait.hAsyncEvent       = NULL;
    HRESULT hrWait = Dev->KTCallbacks.pfnWaitForSynchronizationObjectFromCpuCb(Dev->hRTDevice.handle, &wait);
    if (trace) {
        Vc7UmdTraceAddFenceWaitTicks(Dev, Vc7UmdTraceQpcNow() - t0);
    }
    if (Vc7UmdIsDeviceRemovedHr(hrWait)) {
        Dev->DeviceLost = TRUE;
        return D3DDDIERR_DEVICEREMOVED;
    }
    return hrWait;
}

extern "C" HRESULT Vc7UmdWaitFenceValueEx(
    VC7_UMD_DEVICE *Dev, UINT64 TargetValue, BOOL CountAsReadback)
{
    if (!Dev || TargetValue == 0 || !Dev->hMonitoredFence) {
        return S_OK;
    }
    if (TargetValue > Dev->NextFenceValue) {
        HRESULT hrFlush = Vc7UmdFlushCommandStream(Dev, FALSE);
        if (FAILED(hrFlush)) {
            return hrFlush;
        }
        if (TargetValue > Dev->NextFenceValue) {
            TargetValue = Dev->NextFenceValue;
        }
        if (TargetValue == 0) {
            return S_OK;
        }
    }
    if (Dev->pFenceCpuVa && *Dev->pFenceCpuVa >= TargetValue) {
        return S_OK;
    }
    const BOOL trace  = Dev->TraceEnabled;
    const LONGLONG t0 = trace ? Vc7UmdTraceQpcNow() : 0LL;
    if (Vc7UmdSpinPollFenceVa(Dev, Dev->pFenceCpuVa, TargetValue)) {
        if (trace) {
            LONGLONG dt = Vc7UmdTraceQpcNow() - t0;
            if (CountAsReadback) {
                Vc7UmdTraceAddReadbackWaitTicks(Dev, dt);
            } else {
                Vc7UmdTraceAddFenceWaitTicks(Dev, dt);
            }
        }
        return S_OK;
    }
    if (Dev->DeviceLost) {
        return D3DDDIERR_DEVICEREMOVED;
    }
    if (!Dev->KTCallbacks.pfnWaitForSynchronizationObjectFromCpuCb) {
        return E_FAIL;
    }

    D3DDDICB_WAITFORSYNCHRONIZATIONOBJECTFROMCPU wait;
    memset(&wait, 0, sizeof(wait));
    wait.ObjectCount       = 1;
    wait.ObjectHandleArray = &Dev->hMonitoredFence;
    wait.FenceValueArray   = &TargetValue;
    wait.hAsyncEvent       = NULL;
    HRESULT hrWait = Dev->KTCallbacks.pfnWaitForSynchronizationObjectFromCpuCb(Dev->hRTDevice.handle, &wait);
    if (trace) {
        LONGLONG dt = Vc7UmdTraceQpcNow() - t0;
        if (CountAsReadback) {
            Vc7UmdTraceAddReadbackWaitTicks(Dev, dt);
        } else {
            Vc7UmdTraceAddFenceWaitTicks(Dev, dt);
        }
    }
    if (Vc7UmdIsDeviceRemovedHr(hrWait)) {
        Dev->DeviceLost = TRUE;
        return D3DDDIERR_DEVICEREMOVED;
    }
    return hrWait;
}

extern "C" HRESULT Vc7UmdWaitFenceValue(VC7_UMD_DEVICE *Dev, UINT64 TargetValue)
{
    return Vc7UmdWaitFenceValueEx(Dev, TargetValue, FALSE);
}

/* =========================================================================
 * WDDM 2.0 Virtual-Addressed BO Lifecycle & Segment-2 Recycle Pool
 * ========================================================================= */

static VOID Vc7UmdBoDestroyRaw(VC7_UMD_DEVICE *Dev, VC7_UMD_BO *Bo)
{
    if (!Dev || !Bo) {
        return;
    }

    if (Bo->Locked && Bo->hAllocation && Dev->KTCallbacks.pfnUnlock2Cb) {
        D3DDDICB_UNLOCK2 unlock2;
        memset(&unlock2, 0, sizeof(unlock2));
        unlock2.hAllocation = Bo->hAllocation;
        (void)Dev->KTCallbacks.pfnUnlock2Cb(Dev->hRTDevice.handle, &unlock2);
    }

    if (Bo->Mapped && Bo->GpuVa && Dev->KTCallbacks.pfnFreeGpuVirtualAddressCb) {
        D3DDDICB_FREEGPUVIRTUALADDRESS freeVa;
        memset(&freeVa, 0, sizeof(freeVa));
        freeVa.BaseAddress = Bo->GpuVa;
        freeVa.Size        = Bo->SizeBytes;
        (void)Dev->KTCallbacks.pfnFreeGpuVirtualAddressCb(Dev->hRTDevice.handle, &freeVa);
    }

    if (Bo->Resident && Bo->hAllocation && Dev->KTCallbacks.pfnEvictCb) {
        D3DDDICB_EVICT evict;
        memset(&evict, 0, sizeof(evict));
        evict.NumAllocations = 1;
        evict.AllocationList = &Bo->hAllocation;
        (void)Dev->KTCallbacks.pfnEvictCb(Dev->hRTDevice.handle, &evict);
    }

    if (Bo->hAllocation) {
        if (Dev->KTCallbacks.pfnDeallocate2Cb) {
            D3DDDICB_DEALLOCATE2 dealloc2;
            memset(&dealloc2, 0, sizeof(dealloc2));
            dealloc2.NumAllocations = 1;
            dealloc2.HandleList     = &Bo->hAllocation;
            (void)Dev->KTCallbacks.pfnDeallocate2Cb(Dev->hRTDevice.handle, &dealloc2);
        } else if (Dev->KTCallbacks.pfnDeallocateCb) {
            D3DDDICB_DEALLOCATE dealloc;
            memset(&dealloc, 0, sizeof(dealloc));
            dealloc.NumAllocations = 1;
            dealloc.HandleList     = &Bo->hAllocation;
            (void)Dev->KTCallbacks.pfnDeallocateCb(Dev->hRTDevice.handle, &dealloc);
        }
    }

    memset(Bo, 0, sizeof(*Bo));
}

static BOOL IsPoolEligibleBoFlags(UINT64 AlignedBytes, VC7_ALLOC_TIER Tier, UINT32 AllocFlags)
{
    const UINT32 kNonPoolFlags =
        VC7_ALLOC_FLAG_PRIMARY | VC7_ALLOC_FLAG_VIDEO_MPO | VC7_ALLOC_FLAG_CONTIGUOUS_40BIT;
    if (AlignedBytes == 0ull || AlignedBytes > VC7_UMD_BO_POOL_ITEM_MAX) {
        return FALSE;
    }
    if (Tier != Vc7TierWriteCombined && Tier != Vc7TierCachedReadback) {
        return FALSE;
    }
    if ((AllocFlags & kNonPoolFlags) != 0u) {
        return FALSE;
    }
    return TRUE;
}

extern "C" VOID Vc7UmdBoPoolTrim(VC7_UMD_DEVICE *Dev, BOOL DrainAll)
{
    if (!Dev || Dev->BoPoolCount == 0u) {
        return;
    }

    if (DrainAll) {
        for (UINT32 i = 0u; i < Dev->BoPoolCount; ++i) {
            Vc7UmdBoDestroyRaw(Dev, &Dev->BoPool[i].Bo);
        }
        memset(Dev->BoPool, 0, sizeof(Dev->BoPool));
        Dev->BoPoolCount = 0u;
        Dev->BoPoolBytes = 0ull;
        return;
    }

    UINT64 doneFence = Dev->pFenceCpuVa ? *(volatile UINT64 *)Dev->pFenceCpuVa : 0ull;
    while (Dev->BoPoolBytes > VC7_UMD_BO_POOL_MAX_BYTES && Dev->BoPoolCount > 0u) {
        INT32 victim = -1;
        for (UINT32 i = 0u; i < Dev->BoPoolCount; ++i) {
            if (Dev->BoPool[i].RetireFence <= doneFence) {
                if (victim < 0 || Dev->BoPool[i].UseSeq < Dev->BoPool[victim].UseSeq) {
                    victim = (INT32)i;
                }
            }
        }
        if (victim < 0) {
            break;
        }
        UINT64 sz = Dev->BoPool[victim].Bo.SizeBytes;
        Vc7UmdBoDestroyRaw(Dev, &Dev->BoPool[victim].Bo);
        Dev->BoPoolBytes = (Dev->BoPoolBytes >= sz) ? (Dev->BoPoolBytes - sz) : 0ull;
        UINT32 last = --Dev->BoPoolCount;
        if ((UINT32)victim != last) {
            Dev->BoPool[victim] = Dev->BoPool[last];
        }
        memset(&Dev->BoPool[last], 0, sizeof(Dev->BoPool[last]));
    }
}

static BOOL Vc7UmdBoPoolAcquire(
    VC7_UMD_DEVICE *Dev,
    UINT64 AlignedBytes,
    VC7_ALLOC_TIER Tier,
    UINT32 AllocFlags,
    BOOL KeepLocked,
    BOOL ZeroInit,
    BOOL NonBlockingOnly,
    VC7_UMD_BO *OutBo)
{
    if (!Dev || !OutBo || Dev->BoPoolCount == 0u ||
        !IsPoolEligibleBoFlags(AlignedBytes, Tier, AllocFlags)) {
        return FALSE;
    }

    UINT64 doneFence = Dev->pFenceCpuVa ? *(volatile UINT64 *)Dev->pFenceCpuVa : 0ull;
    INT32 bestIdx = -1;
    for (UINT32 i = 0u; i < Dev->BoPoolCount; ++i) {
        const VC7_UMD_BO_POOL_ENTRY *e = &Dev->BoPool[i];
        if (e->Bo.SizeBytes == AlignedBytes &&
            e->Bo.Tier == Tier &&
            e->AllocFlags == AllocFlags &&
            e->RetireFence <= doneFence &&
            (!NonBlockingOnly || !KeepLocked || (e->Bo.Locked && e->Bo.CpuPtr != NULL))) {
            if (bestIdx < 0 ||
                (KeepLocked && e->Bo.Locked && !Dev->BoPool[bestIdx].Bo.Locked) ||
                (((KeepLocked && e->Bo.Locked) == (KeepLocked && Dev->BoPool[bestIdx].Bo.Locked)) &&
                 e->UseSeq > Dev->BoPool[bestIdx].UseSeq)) {
                bestIdx = (INT32)i;
            }
        }
    }
    if (bestIdx < 0) {
        return FALSE;
    }

    VC7_UMD_BO cand = Dev->BoPool[bestIdx].Bo;
    Dev->BoPoolBytes = (Dev->BoPoolBytes >= AlignedBytes) ? (Dev->BoPoolBytes - AlignedBytes) : 0ull;
    UINT32 last = --Dev->BoPoolCount;
    if ((UINT32)bestIdx != last) {
        Dev->BoPool[bestIdx] = Dev->BoPool[last];
    }
    memset(&Dev->BoPool[last], 0, sizeof(Dev->BoPool[last]));

    if ((KeepLocked || ZeroInit) && (!cand.Locked || !cand.CpuPtr)) {
        if (NonBlockingOnly || !Dev->KTCallbacks.pfnLock2Cb) {
            Vc7UmdBoDestroyRaw(Dev, &cand);
            return FALSE;
        }
        D3DDDICB_LOCK2 lock2;
        memset(&lock2, 0, sizeof(lock2));
        lock2.hAllocation = cand.hAllocation;
        if (FAILED(Dev->KTCallbacks.pfnLock2Cb(Dev->hRTDevice.handle, &lock2)) || !lock2.pData) {
            Vc7UmdBoDestroyRaw(Dev, &cand);
            return FALSE;
        }
        cand.CpuPtr = lock2.pData;
        cand.Locked = TRUE;
    }

    if (ZeroInit && cand.CpuPtr) {
        memset(cand.CpuPtr, 0, (size_t)AlignedBytes);
        Vc7UmdWcWriteBarrier();
    }

    if (Dev->TraceEnabled) {
        Vc7UmdTraceIncBoPoolHits(Dev);
    }
    *OutBo = cand;
    return TRUE;
}

extern "C" BOOL Vc7UmdBoPoolCanReleaseNonBlocking(const VC7_UMD_DEVICE *Dev, UINT32 NeededFreeSlots)
{
    if (!Dev) {
        return FALSE;
    }
    if (NeededFreeSlots == 0u) {
        NeededFreeSlots = 1u;
    }
    UINT32 freeSlots = (Dev->BoPoolCount < VC7_UMD_BO_POOL_SLOTS)
        ? (VC7_UMD_BO_POOL_SLOTS - Dev->BoPoolCount)
        : 0u;
    if (freeSlots >= NeededFreeSlots) {
        return TRUE;
    }
    UINT64 doneFence = Dev->pFenceCpuVa ? *(volatile UINT64 *)Dev->pFenceCpuVa : 0ull;
    UINT32 retiredCount = 0u;
    for (UINT32 i = 0u; i < Dev->BoPoolCount; ++i) {
        if (Dev->BoPool[i].RetireFence <= doneFence) {
            retiredCount++;
            if (freeSlots + retiredCount >= NeededFreeSlots) {
                return TRUE;
            }
        }
    }
    return FALSE;
}

extern "C" BOOL Vc7UmdBoPoolAcquireNonBlocking(
    VC7_UMD_DEVICE *Dev,
    UINT64 AlignedBytes,
    VC7_ALLOC_TIER Tier,
    UINT32 AllocFlags,
    BOOL KeepLocked,
    VC7_UMD_BO *OutBo)
{
    return Vc7UmdBoPoolAcquire(Dev, AlignedBytes, Tier, AllocFlags, KeepLocked, FALSE, TRUE, OutBo);
}

extern "C" VOID Vc7UmdBoReleasePooled(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_BO *Bo,
    UINT32 AllocFlags,
    UINT64 RetireFence)
{
    if (!Dev || !Bo || !Bo->hAllocation) {
        if (Bo) {
            memset(Bo, 0, sizeof(*Bo));
        }
        return;
    }

    UINT64 doneFence = Dev->pFenceCpuVa ? *(volatile UINT64 *)Dev->pFenceCpuVa : 0ull;
    if (!Dev->RingInitialized || Dev->DeviceLost ||
        !Bo->Resident || !Bo->Mapped || Bo->GpuVa < VC7_USER_GPU_VA_MIN ||
        !IsPoolEligibleBoFlags(Bo->SizeBytes, Bo->Tier, AllocFlags)) {
        if (RetireFence > doneFence) {
            (void)Vc7UmdWaitFenceValue(Dev, RetireFence);
        }
        Vc7UmdBoDestroyRaw(Dev, Bo);
        return;
    }

    /* Trim retired LRU entries if soft byte cap would be exceeded */
    while (Dev->BoPoolCount > 0u &&
           (Dev->BoPoolBytes + Bo->SizeBytes > VC7_UMD_BO_POOL_MAX_BYTES ||
            Dev->BoPoolCount >= VC7_UMD_BO_POOL_SLOTS)) {
        INT32 victim = -1;
        for (UINT32 i = 0u; i < Dev->BoPoolCount; ++i) {
            if (Dev->BoPool[i].RetireFence <= doneFence) {
                if (victim < 0 || Dev->BoPool[i].UseSeq < Dev->BoPool[victim].UseSeq) {
                    victim = (INT32)i;
                }
            }
        }
        if (victim < 0) {
            break;
        }
        UINT64 sz = Dev->BoPool[victim].Bo.SizeBytes;
        Vc7UmdBoDestroyRaw(Dev, &Dev->BoPool[victim].Bo);
        Dev->BoPoolBytes = (Dev->BoPoolBytes >= sz) ? (Dev->BoPoolBytes - sz) : 0ull;
        UINT32 last = --Dev->BoPoolCount;
        if ((UINT32)victim != last) {
            Dev->BoPool[victim] = Dev->BoPool[last];
        }
        memset(&Dev->BoPool[last], 0, sizeof(Dev->BoPool[last]));
    }

    /* If all 256 slots are simultaneously in flight, retire the oldest single slot */
    if (Dev->BoPoolCount >= VC7_UMD_BO_POOL_SLOTS) {
        UINT32 oldest = 0u;
        for (UINT32 i = 1u; i < Dev->BoPoolCount; ++i) {
            if (Dev->BoPool[i].RetireFence < Dev->BoPool[oldest].RetireFence) {
                oldest = i;
            }
        }
        if (Dev->BoPool[oldest].RetireFence > 0ull) {
            (void)Vc7UmdWaitFenceValue(Dev, Dev->BoPool[oldest].RetireFence);
        }
        UINT64 sz = Dev->BoPool[oldest].Bo.SizeBytes;
        Vc7UmdBoDestroyRaw(Dev, &Dev->BoPool[oldest].Bo);
        Dev->BoPoolBytes = (Dev->BoPoolBytes >= sz) ? (Dev->BoPoolBytes - sz) : 0ull;
        UINT32 last = --Dev->BoPoolCount;
        if (oldest != last) {
            Dev->BoPool[oldest] = Dev->BoPool[last];
        }
        memset(&Dev->BoPool[last], 0, sizeof(Dev->BoPool[last]));
    }

    VC7_UMD_BO_POOL_ENTRY *dst = &Dev->BoPool[Dev->BoPoolCount++];
    dst->Bo          = *Bo;
    dst->AllocFlags  = AllocFlags;
    dst->RetireFence = RetireFence;
    dst->UseSeq      = ++Dev->BoPoolUseSeq;
    Dev->BoPoolBytes += Bo->SizeBytes;
    memset(Bo, 0, sizeof(*Bo));
}

extern "C" HRESULT Vc7UmdBoCreate(
    VC7_UMD_DEVICE *Dev,
    UINT64 SizeBytes,
    VC7_ALLOC_TIER Tier,
    UINT32 AllocFlags,
    BOOL KeepLocked,
    BOOL ZeroInit,
    VC7_UMD_BO *OutBo)
{
    if (!Dev || !OutBo || SizeBytes == 0) {
        return E_INVALIDARG;
    }
    if (!Dev->KTCallbacks.pfnAllocateCb ||
        !Dev->KTCallbacks.pfnMakeResidentCb ||
        !Dev->KTCallbacks.pfnMapGpuVirtualAddressCb) {
        return E_NOTIMPL;
    }

    memset(OutBo, 0, sizeof(*OutBo));
    UINT64 alignedBytes = AlignUp64(SizeBytes, 4096ull);

    if (Vc7UmdBoPoolAcquire(Dev, alignedBytes, Tier, AllocFlags, KeepLocked, ZeroInit, FALSE, OutBo)) {
        return S_OK;
    }

    VC7_ALLOC_PRIV priv;
    memset(&priv, 0, sizeof(priv));
    priv.Magic      = VC7_ALLOC_PRIV_MAGIC;
    priv.Version    = VC7_ALLOC_PRIV_VERSION_2;
    priv.Tier       = (ULONG)Tier;
    priv.Flags      = AllocFlags;
    priv.SizeBytes  = alignedBytes;
    priv.Width      = (ULONG)((alignedBytes <= 0xFFFFFFFFull) ? alignedBytes : 0xFFFFFFFFull);
    priv.Height     = 1;
    priv.PitchBytes = priv.Width;
    priv.Layout     = 0; /* Linear */
    priv.MipLevels  = 1;
    priv.ArraySize  = 1;
    priv.TilingMode = VC7_TILING_RASTER;

    D3DDDI_ALLOCATIONINFO2 allocInfo;
    memset(&allocInfo, 0, sizeof(allocInfo));
    allocInfo.pPrivateDriverData    = &priv;
    allocInfo.PrivateDriverDataSize = sizeof(priv);

    D3DDDICB_ALLOCATE allocCb;
    memset(&allocCb, 0, sizeof(allocCb));
    allocCb.NumAllocations   = 1;
    allocCb.pAllocationInfo2 = &allocInfo;

    HRESULT hr = Dev->KTCallbacks.pfnAllocateCb(Dev->hRTDevice.handle, &allocCb);
    if (FAILED(hr) || !allocInfo.hAllocation) {
        return FAILED(hr) ? hr : E_OUTOFMEMORY;
    }

    OutBo->hAllocation = allocInfo.hAllocation;
    OutBo->SizeBytes   = alignedBytes;
    OutBo->Tier        = Tier;

    /* Make resident on paging queue */
    D3DDDI_MAKERESIDENT mr;
    memset(&mr, 0, sizeof(mr));
    mr.hPagingQueue   = Dev->hPagingQueue;
    mr.NumAllocations = 1;
    mr.AllocationList = &OutBo->hAllocation;
    hr = Dev->KTCallbacks.pfnMakeResidentCb(Dev->hRTDevice.handle, &mr);
    BOOL mrPending = Vc7UmdIsPendingHr(hr);
    if (FAILED(hr) && !mrPending) {
        Vc7UmdBoDestroy(Dev, OutBo);
        return hr;
    }
    OutBo->Resident = TRUE;
    if (mrPending || mr.PagingFenceValue > 0) {
        hr = Vc7UmdWaitPagingFence(Dev, mr.PagingFenceValue);
        if (FAILED(hr)) {
            Vc7UmdBoDestroy(Dev, OutBo);
            return hr;
        }
    }

    /* Map into process's 31-bit user GPU VA range [VC7_USER_GPU_VA_MIN .. VC7_USER_GPU_VA_LIMIT) */
    D3DDDI_MAPGPUVIRTUALADDRESS mapVa;
    memset(&mapVa, 0, sizeof(mapVa));
    mapVa.hPagingQueue      = Dev->hPagingQueue;
    mapVa.MinimumAddress    = VC7_USER_GPU_VA_MIN;
    mapVa.MaximumAddress    = VC7_USER_GPU_VA_LIMIT;
    mapVa.hAllocation       = OutBo->hAllocation;
    mapVa.OffsetInPages     = 0;
    mapVa.SizeInPages       = alignedBytes / 4096ull;
    mapVa.Protection.Write  = 1;

    hr = Dev->KTCallbacks.pfnMapGpuVirtualAddressCb(Dev->hRTDevice.handle, &mapVa);
    BOOL mapPending = Vc7UmdIsPendingHr(hr);
    if (FAILED(hr) && !mapPending) {
        Vc7UmdBoDestroy(Dev, OutBo);
        return hr;
    }
    OutBo->GpuVa  = mapVa.VirtualAddress;
    OutBo->Mapped = (mapVa.VirtualAddress != 0ull) ? TRUE : FALSE;
    if (mapPending || mapVa.PagingFenceValue > 0) {
        hr = Vc7UmdWaitPagingFence(Dev, mapVa.PagingFenceValue);
        if (FAILED(hr)) {
            Vc7UmdBoDestroy(Dev, OutBo);
            return hr;
        }
    }

    if (mapVa.VirtualAddress < VC7_USER_GPU_VA_MIN ||
        mapVa.VirtualAddress + alignedBytes > VC7_USER_GPU_VA_LIMIT) {
        Vc7UmdBoDestroy(Dev, OutBo);
        return E_FAIL;
    }

    /* Lock CPU VA if requested or if zero-initialization is needed */
    if (KeepLocked || ZeroInit) {
        if (!Dev->KTCallbacks.pfnLock2Cb) {
            Vc7UmdBoDestroy(Dev, OutBo);
            return E_NOTIMPL;
        }
        D3DDDICB_LOCK2 lock2;
        memset(&lock2, 0, sizeof(lock2));
        lock2.hAllocation = OutBo->hAllocation;
        hr = Dev->KTCallbacks.pfnLock2Cb(Dev->hRTDevice.handle, &lock2);
        if (FAILED(hr) || !lock2.pData) {
            for (UINT32 retry = 0u; retry < 4u && (FAILED(hr) || !lock2.pData); ++retry) {
                Sleep(2u + retry * 2u);
                memset(&lock2, 0, sizeof(lock2));
                lock2.hAllocation = OutBo->hAllocation;
                hr = Dev->KTCallbacks.pfnLock2Cb(Dev->hRTDevice.handle, &lock2);
            }
        }
        if (FAILED(hr) || !lock2.pData) {
            Vc7UmdBoDestroy(Dev, OutBo);
            return E_OUTOFMEMORY;
        }
        OutBo->CpuPtr = lock2.pData;
        OutBo->Locked = TRUE;

        if (ZeroInit) {
            memset(OutBo->CpuPtr, 0, (size_t)alignedBytes);
            Vc7UmdWcWriteBarrier();
        }
        if (!KeepLocked && Dev->KTCallbacks.pfnUnlock2Cb) {
            D3DDDICB_UNLOCK2 unlock2;
            memset(&unlock2, 0, sizeof(unlock2));
            unlock2.hAllocation = OutBo->hAllocation;
            (void)Dev->KTCallbacks.pfnUnlock2Cb(Dev->hRTDevice.handle, &unlock2);
            OutBo->CpuPtr = NULL;
            OutBo->Locked = FALSE;
        }
    }

    if (Dev->TraceEnabled) {
        Vc7UmdTraceIncBoAllocs(Dev);
    }

    return S_OK;
}

extern "C" HRESULT Vc7UmdEnsureBoResident(VC7_UMD_DEVICE *Dev, VC7_UMD_BO *Bo)
{
    if (!Dev || !Bo || !Bo->hAllocation || Bo->Resident) {
        return S_OK;
    }
    if (!Dev->KTCallbacks.pfnMakeResidentCb || !Dev->hPagingQueue) {
        return E_INVALIDARG;
    }
    D3DDDI_MAKERESIDENT mr;
    memset(&mr, 0, sizeof(mr));
    mr.hPagingQueue   = Dev->hPagingQueue;
    mr.NumAllocations = 1u;
    mr.AllocationList = &Bo->hAllocation;
    HRESULT hr = Dev->KTCallbacks.pfnMakeResidentCb(Dev->hRTDevice.handle, &mr);
    BOOL pending = Vc7UmdIsPendingHr(hr);
    if (FAILED(hr) && !pending) {
        return E_OUTOFMEMORY;
    }
    Bo->Resident = TRUE;
    if (pending || mr.PagingFenceValue > 0ull) {
        hr = Vc7UmdWaitPagingFence(Dev, mr.PagingFenceValue);
        if (FAILED(hr)) {
            return hr;
        }
    }
    return S_OK;
}

extern "C" VOID Vc7UmdBoDestroy(VC7_UMD_DEVICE *Dev, VC7_UMD_BO *Bo)
{
    Vc7UmdBoDestroyRaw(Dev, Bo);
}

/* =========================================================================
 * Persistent QPU ShaderSlab Allocator (2 MB WC Slabs)
 * ========================================================================= */

static HRESULT Vc7UmdShaderSlabAddLocked(_In_ VC7_UMD_DEVICE *Dev, UINT32 MinBytes)
{
    if (!Dev) {
        return E_INVALIDARG;
    }
    UINT32 slabFloor = (Dev->SlabHead == NULL)
        ? VC7_UMD_SHADER_SLAB_INIT_BYTES
        : VC7_UMD_SHADER_SLAB_BYTES;
    UINT64 allocBytes = (MinBytes > slabFloor)
        ? AlignUp64((UINT64)MinBytes, 4096ull)
        : (UINT64)slabFloor;

    VC7_SHADER_SLAB *slab = (VC7_SHADER_SLAB *)HeapAlloc(
        GetProcessHeap(), HEAP_ZERO_MEMORY, sizeof(VC7_SHADER_SLAB));
    if (!slab) {
        return E_OUTOFMEMORY;
    }

    HRESULT hr = Vc7UmdBoCreate(Dev, allocBytes, Vc7TierWriteCombined, 0, TRUE, TRUE, &slab->Bo);
    if (FAILED(hr)) {
        HeapFree(GetProcessHeap(), 0, slab);
        return hr;
    }

    slab->UsedBytes = 0;
    slab->Next      = Dev->SlabHead;
    Dev->SlabHead   = slab;
    return S_OK;
}

extern "C" HRESULT Vc7UmdShaderSlabUpload(
    VC7_UMD_DEVICE *Dev,
    const VOID *CodePtr,
    UINT32 CodeBytes,
    UINT32 *OutGpuVa)
{
    if (!Dev || !CodePtr || CodeBytes == 0 || !OutGpuVa) {
        return E_INVALIDARG;
    }

    UINT32 totalNeeded = CodeBytes + VC7_UMD_QPU_PREFETCH_PAD;
    AcquireSRWLockExclusive(&Dev->SlabLock);

    VC7_SHADER_SLAB *slab = Dev->SlabHead;
    UINT32 alignedOff = slab ? AlignUp32(slab->UsedBytes, VC7_UMD_QPU_CODE_ALIGN) : 0u;
    if (!slab || (UINT64)alignedOff + (UINT64)totalNeeded > slab->Bo.SizeBytes) {
        HRESULT hr = Vc7UmdShaderSlabAddLocked(Dev, totalNeeded + VC7_UMD_QPU_CODE_ALIGN);
        if (FAILED(hr)) {
            ReleaseSRWLockExclusive(&Dev->SlabLock);
            return hr;
        }
        slab       = Dev->SlabHead;
        alignedOff = 0u;
    }
    if (!slab || !slab->Bo.CpuPtr) {
        ReleaseSRWLockExclusive(&Dev->SlabLock);
        return E_OUTOFMEMORY;
    }

    UINT8 *dst = (UINT8 *)slab->Bo.CpuPtr + alignedOff;
    memcpy(dst, CodePtr, CodeBytes);
    memset(dst + CodeBytes, 0, VC7_UMD_QPU_PREFETCH_PAD);
    Vc7UmdWcWriteBarrier();

    *OutGpuVa       = (UINT32)(slab->Bo.GpuVa + alignedOff);
    slab->UsedBytes = alignedOff + totalNeeded;

    ReleaseSRWLockExclusive(&Dev->SlabLock);
    return S_OK;
}

/* =========================================================================
 * 4-Slot Rolling Command Stream + WC Arena Submission
 * ========================================================================= */

static VOID Vc7UmdTryGrowSlotArena(VC7_UMD_DEVICE *Dev, VC7_RING_SLOT *Slot, UINT32 TargetBytes)
{
    if (!Dev || !Slot || TargetBytes <= Slot->Arena.Capacity || TargetBytes > VC7_UMD_ARENA_MAX_BYTES) {
        return;
    }
    /* Caller guarantees Slot is idle (RetireFenceValue retired), PacketCount == 0, RenamedHead == NULL */
    VC7_UMD_BO newBo;
    memset(&newBo, 0, sizeof(newBo));
    if (SUCCEEDED(Vc7UmdBoCreate(Dev, TargetBytes, Vc7TierWriteCombined, 0, TRUE, FALSE, &newBo))) {
        Vc7UmdBoDestroy(Dev, &Slot->ArenaBo);
        Slot->ArenaBo         = newBo;
        Slot->Arena.CpuBase   = (UINT8 *)newBo.CpuPtr;
        Slot->Arena.GpuVaBase = (UINT32)newBo.GpuVa;
        Slot->Arena.Capacity  = TargetBytes;
        Slot->Arena.Offset    = 0u;
    }
}

static VOID Vc7UmdDiscardFailedRingSlot(VC7_UMD_DEVICE *Dev, VC7_RING_SLOT *Slot)
{
    if (!Dev || !Slot) {
        return;
    }
    while (Slot->RenamedHead != NULL) {
        VC7_UMD_RESOURCE *cold = Slot->RenamedHead;
        if (!Vc7UmdPromoteArenaRenamedToBo(Dev, cold)) {
            Vc7UmdUntrackArenaRenamed(Dev, cold);
            cold->ArenaRenamed = FALSE;
            cold->ActiveGpuVa  = cold->Bo.GpuVa;
            cold->ActiveCpuPtr = NULL;
        }
    }
    Slot->PacketCount      = 0u;
    Slot->JobPacketCount   = 0u;
    Slot->Arena.Offset     = 0u;
    Slot->RetireFenceValue = 0ull;
    Dev->ArenaEpoch++;
    if (Dev->ArenaEpoch == 0ull) {
        Dev->ArenaEpoch = 1ull;
    }
}

extern "C" HRESULT Vc7UmdFlushCommandStream(VC7_UMD_DEVICE *Dev, BOOL WaitForIdle)
{
    if (!Dev || Dev->Magic != VC7_UMD_DEVICE_MAGIC) {
        return E_INVALIDARG;
    }
    if (!Dev->RingInitialized) {
        return S_OK;
    }

    if (Dev->ActivePass.Active) {
        (void)Vc7UmdEndPass(Dev);
    }

    if (Dev->DirtyUifShadowHead != NULL) {
        Vc7UmdFlushDirtyUifShadows(Dev);
    }
    VC7_RING_SLOT *slot = &Dev->Ring[Dev->CurRingSlot];
    for (VC7_UMD_RESOURCE *r = slot->RenamedHead; r != NULL; r = r->RenamedNext) {
        Vc7UmdFlushRenamedBufferShadow(r);
    }
    if (Dev->DeviceLost) {
        if (slot->PacketCount > 0u || slot->RenamedHead != NULL || slot->Arena.Offset > 0u) {
            Vc7UmdDiscardFailedRingSlot(Dev, slot);
        }
        return D3DDDIERR_DEVICEREMOVED;
    }
    if (slot->PacketCount > 0) {
        if (!Dev->KTCallbacks.pfnSubmitCommandCb ||
            !Dev->KTCallbacks.pfnSignalSynchronizationObjectFromGpu2Cb) {
            Vc7UmdDiscardFailedRingSlot(Dev, slot);
            return E_NOTIMPL;
        }

        VC7_CMD_STREAM_HEADER *hdr = (VC7_CMD_STREAM_HEADER *)slot->CmdBo.CpuPtr;
        hdr->Magic       = VC7_CMD_STREAM_MAGIC;
        hdr->Version     = VC7_CMD_STREAM_VERSION;
        hdr->PacketCount = slot->PacketCount;
        hdr->TotalBytes  = (ULONG)(sizeof(VC7_CMD_STREAM_HEADER) +
                                   (UINT64)slot->PacketCount * sizeof(VC7_CMD_PACKET));

        /* Mandatory _CCA=0 WC store-buffer drain before KMD / V3D hardware fetch */
        Vc7UmdWcWriteBarrier();

        D3DDDICB_SUBMITCOMMAND submit;
        memset(&submit, 0, sizeof(submit));
        submit.Commands              = slot->CmdBo.GpuVa;
        submit.CommandLength         = hdr->TotalBytes;
        submit.BroadcastContextCount = 1;
        submit.BroadcastContext[0]   = Dev->hContext;

        HRESULT hr = Dev->KTCallbacks.pfnSubmitCommandCb(Dev->hRTDevice.handle, &submit);
        if (FAILED(hr)) {
            /* Always discard rejected command packets & arena state so subsequent void-returning
             * D3D11 DDIs cannot spin at 100% CPU re-submitting a poisoned CmdBo, and notify
             * d3d11.dll immediately via pfnSetErrorCb(D3DDDIERR_DEVICEREMOVED). */
            Vc7UmdDiscardFailedRingSlot(Dev, slot);
            Dev->DeviceLost = TRUE;
            Vc7UmdSetError(Dev, D3DDDIERR_DEVICEREMOVED);
            return Vc7UmdIsDeviceRemovedHr(hr) ? D3DDDIERR_DEVICEREMOVED : hr;
        }
        if (Dev->TraceEnabled) {
            UINT32 flushedJobs = (slot->JobPacketCount > 0u) ? slot->JobPacketCount : 1u;
            Vc7UmdTraceAddJobFlushes(Dev, flushedJobs);
        }

        UINT64 fenceVal = ++Dev->NextFenceValue;
        slot->RetireFenceValue = fenceVal;

        D3DDDICB_SIGNALSYNCHRONIZATIONOBJECTFROMGPU2 sig;
        memset(&sig, 0, sizeof(sig));
        sig.ObjectCount              = 1;
        sig.ObjectHandleArray        = &Dev->hMonitoredFence;
        sig.BroadcastContextCount    = 1;
        sig.BroadcastContextArray    = &Dev->hContext;
        sig.MonitoredFenceValueArray = &fenceVal;

        hr = Dev->KTCallbacks.pfnSignalSynchronizationObjectFromGpu2Cb(
            Dev->hRTDevice.handle, &sig);
        if (FAILED(hr)) {
            Vc7UmdDiscardFailedRingSlot(Dev, slot);
            Dev->DeviceLost = TRUE;
            Vc7UmdSetError(Dev, D3DDDIERR_DEVICEREMOVED);
            return Vc7UmdIsDeviceRemovedHr(hr) ? D3DDDIERR_DEVICEREMOVED : hr;
        }

        /* Rotate to next ring slot and wait if GPU has not retired it yet */
        UINT32 candIdx = (Dev->CurRingSlot + 1u) & (VC7_UMD_RING_SLOTS - 1u);
        VC7_RING_SLOT *nextSlot = &Dev->Ring[candIdx];
        if (nextSlot->RetireFenceValue > 0 &&
            (!Dev->pFenceCpuVa || *(volatile UINT64 *)Dev->pFenceCpuVa < nextSlot->RetireFenceValue)) {
            hr = Vc7UmdWaitFenceValue(Dev, nextSlot->RetireFenceValue);
            if (FAILED(hr)) {
                return hr;
            }
        }

        /* Lazy-allocate Ring[2..7].ArenaBo on first rotation into this slot so idle / 2-frame
         * desktop & WebView2 processes save 6 x 512 KB (3 MB) of Segment-2 WC memory.
         * On OOM, wrap back to Ring[0] (eagerly allocated at CreateDevice) so CurRingSlot
         * NEVER points at a NULL ArenaBo. */
        if (nextSlot->ArenaBo.hAllocation == 0) {
            UINT32 allocArenaBytes = (Dev->TargetArenaBytes >= VC7_UMD_ARENA_INIT_BYTES)
                ? Dev->TargetArenaBytes
                : VC7_UMD_ARENA_INIT_BYTES;
            HRESULT hrArena = Vc7UmdBoCreate(Dev, allocArenaBytes, Vc7TierWriteCombined,
                                             0, TRUE, FALSE, &nextSlot->ArenaBo);
            if (FAILED(hrArena) && allocArenaBytes > VC7_UMD_ARENA_INIT_BYTES) {
                allocArenaBytes = VC7_UMD_ARENA_INIT_BYTES;
                hrArena = Vc7UmdBoCreate(Dev, allocArenaBytes, Vc7TierWriteCombined,
                                         0, TRUE, FALSE, &nextSlot->ArenaBo);
            }
            if (SUCCEEDED(hrArena)) {
                nextSlot->Arena.CpuBase   = (UINT8 *)nextSlot->ArenaBo.CpuPtr;
                nextSlot->Arena.GpuVaBase = (UINT32)nextSlot->ArenaBo.GpuVa;
                nextSlot->Arena.Capacity  = allocArenaBytes;
                nextSlot->Arena.Offset    = 0u;
            } else {
                candIdx  = 0u;
                nextSlot = &Dev->Ring[0];
                if (nextSlot->RetireFenceValue > 0 &&
                    (!Dev->pFenceCpuVa || *(volatile UINT64 *)Dev->pFenceCpuVa < nextSlot->RetireFenceValue)) {
                    hr = Vc7UmdWaitFenceValue(Dev, nextSlot->RetireFenceValue);
                    if (FAILED(hr)) {
                        return hr;
                    }
                }
            }
        }
        Dev->CurRingSlot = candIdx;
        /* Promote any cold Arena-renamed buffers still residing in nextSlot back to their
         * permanent backing BO BEFORE resetting nextSlot->Arena.Offset = 0! */
        while (nextSlot->RenamedHead != NULL) {
            VC7_UMD_RESOURCE *cold = nextSlot->RenamedHead;
            if (!Vc7UmdPromoteArenaRenamedToBo(Dev, cold)) {
                Vc7UmdUntrackArenaRenamed(Dev, cold);
                cold->ArenaRenamed = FALSE;
                cold->ActiveGpuVa  = cold->Bo.GpuVa;
                cold->ActiveCpuPtr = NULL;
            }
        }
        nextSlot->PacketCount    = 0;
        nextSlot->JobPacketCount = 0;
        nextSlot->Arena.Offset   = 0;
        if (Dev->TargetArenaBytes > nextSlot->Arena.Capacity) {
            Vc7UmdTryGrowSlotArena(Dev, nextSlot, Dev->TargetArenaBytes);
        }
        Dev->ArenaEpoch++;
        if (Dev->ArenaEpoch == 0ull) {
            Dev->ArenaEpoch = 1ull;
        }
        if (Dev->BoPoolBytes > VC7_UMD_BO_POOL_MAX_BYTES) {
            Vc7UmdBoPoolTrim(Dev, FALSE);
        }
    }

    if (WaitForIdle && Dev->NextFenceValue > 0) {
        return Vc7UmdWaitFenceValue(Dev, Dev->NextFenceValue);
    }

    return S_OK;
}

extern "C" HRESULT Vc7UmdEnsurePacketHeadroom(VC7_UMD_DEVICE *Dev, UINT32 NeededPackets)
{
    if (!Dev || !Dev->RingInitialized) {
        return E_INVALIDARG;
    }
    UINT32 reserve = NeededPackets + (Dev->ActivePass.Active ? 1u : 0u);
    if (reserve > VC7_CMD_MAX_PACKETS) {
        reserve = VC7_CMD_MAX_PACKETS;
    }
    VC7_RING_SLOT *slot = &Dev->Ring[Dev->CurRingSlot];
    if (slot->PacketCount + reserve > VC7_CMD_MAX_PACKETS) {
        HRESULT hr = Vc7UmdFlushCommandStream(Dev, FALSE);
        if (FAILED(hr)) {
            return hr;
        }
    }
    return S_OK;
}

extern "C" HRESULT Vc7UmdAppendPacket(VC7_UMD_DEVICE *Dev, const VC7_CMD_PACKET *Packet)
{
    if (!Dev || !Packet || !Dev->RingInitialized) {
        return E_INVALIDARG;
    }

    VC7_RING_SLOT *slot = &Dev->Ring[Dev->CurRingSlot];
    const UINT32 maxAllowed = Dev->ActivePass.Active ? (VC7_CMD_MAX_PACKETS - 1u) : VC7_CMD_MAX_PACKETS;
    if (slot->PacketCount >= maxAllowed) {
        HRESULT hr = Vc7UmdFlushCommandStream(Dev, FALSE);
        if (FAILED(hr)) {
            return hr;
        }
        slot = &Dev->Ring[Dev->CurRingSlot];
    }

    UINT8 *dst = (UINT8 *)slot->CmdBo.CpuPtr +
                 sizeof(VC7_CMD_STREAM_HEADER) +
                 (SIZE_T)slot->PacketCount * sizeof(VC7_CMD_PACKET);
    memcpy(dst, Packet, sizeof(VC7_CMD_PACKET));
    slot->PacketCount++;
    if (Packet->Opcode == Vc7CmdClSubmit || Packet->Opcode == Vc7CmdCsdDispatch) {
        slot->JobPacketCount++;
    }
    return S_OK;
}

extern "C" HRESULT Vc7UmdFlushAndGrowArena(VC7_UMD_DEVICE *Dev, UINT32 MinNeededBytes)
{
    if (!Dev || Dev->Magic != VC7_UMD_DEVICE_MAGIC || !Dev->RingInitialized) {
        return E_INVALIDARG;
    }

    UINT32 nextCap = Dev->TargetArenaBytes;
    VC7_RING_SLOT *cur = &Dev->Ring[Dev->CurRingSlot];
    if (Dev->ActivePass.Active || cur->PacketCount > 0u) {
        /* Active 3D TBDR pass / draw stream overflowed mid-frame: step directly to 24 MB
         * during initial warmup frames so steady-state rendering never reallocates WC pages. */
        nextCap = VC7_UMD_ARENA_MAX_BYTES;
    } else if (nextCap < VC7_UMD_ARENA_MID_BYTES) {
        nextCap = VC7_UMD_ARENA_MID_BYTES;
    } else if (nextCap < VC7_UMD_ARENA_MAX_BYTES) {
        nextCap = VC7_UMD_ARENA_MAX_BYTES;
    }
    if (MinNeededBytes > nextCap && MinNeededBytes <= VC7_UMD_ARENA_MAX_BYTES) {
        nextCap = VC7_UMD_ARENA_MAX_BYTES;
    }
    if (nextCap > Dev->TargetArenaBytes) {
        Dev->TargetArenaBytes = nextCap;
    }

    if (Dev->ActivePass.Active || cur->PacketCount > 0u) {
        return Vc7UmdFlushCommandStream(Dev, FALSE);
    }

    /* No GPU packets queued in current slot (only Arena-renamed uploads); promote and grow in-place */
    while (cur->RenamedHead != NULL) {
        VC7_UMD_RESOURCE *cold = cur->RenamedHead;
        if (!Vc7UmdPromoteArenaRenamedToBo(Dev, cold)) {
            Vc7UmdUntrackArenaRenamed(Dev, cold);
            cold->ArenaRenamed = FALSE;
            cold->ActiveGpuVa  = cold->Bo.GpuVa;
            cold->ActiveCpuPtr = NULL;
        }
    }
    cur->Arena.Offset = 0u;
    Vc7UmdTryGrowSlotArena(Dev, cur, Dev->TargetArenaBytes);
    Dev->ArenaEpoch++;
    if (Dev->ArenaEpoch == 0ull) {
        Dev->ArenaEpoch = 1ull;
    }
    return S_OK;
}

extern "C" UINT8 *Vc7UmdArenaAlloc(VC7_UMD_DEVICE *Dev, UINT32 Bytes, UINT32 Align, UINT32 *OutGpuVa)
{
    if (!Dev || !Dev->RingInitialized || Bytes == 0 || !OutGpuVa) {
        return NULL;
    }

    VC7_RING_SLOT *slot = &Dev->Ring[Dev->CurRingSlot];
    UINT8 *ptr = Vc7V3dArenaAlloc(&slot->Arena, Bytes, Align, OutGpuVa);
    if (ptr) {
        return ptr;
    }

    /* Arena full -> flush current slot and step ArenaBo tier (1 MB -> 8 MB -> 24 MB) */
    if (FAILED(Vc7UmdFlushAndGrowArena(Dev, Bytes + Align))) {
        return NULL;
    }

    slot = &Dev->Ring[Dev->CurRingSlot];
    return Vc7V3dArenaAlloc(&slot->Arena, Bytes, Align, OutGpuVa);
}

extern "C" VOID Vc7UmdUntrackArenaRenamed(VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res)
{
    if (!Dev || !Res) {
        return;
    }
    if (Res->ShadowNeedsFlush) {
        Vc7UmdFlushRenamedBufferShadow(Res);
        Vc7UmdWcWriteBarrier();
    }
    if (Res->TrackedRingSlotPlus1 == 0u) {
        return;
    }
    UINT32 slotIdx = (UINT32)(Res->TrackedRingSlotPlus1 - 1u);
    if (Res->RenamedPrev) {
        Res->RenamedPrev->RenamedNext = Res->RenamedNext;
    } else if (slotIdx < VC7_UMD_RING_SLOTS && Dev->Ring[slotIdx].RenamedHead == Res) {
        Dev->Ring[slotIdx].RenamedHead = Res->RenamedNext;
    }
    if (Res->RenamedNext) {
        Res->RenamedNext->RenamedPrev = Res->RenamedPrev;
    }
    Res->RenamedPrev          = NULL;
    Res->RenamedNext          = NULL;
    Res->TrackedRingSlotPlus1 = 0u;
}

extern "C" VOID Vc7UmdTrackArenaRenamed(VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res, UINT32 SlotIdx)
{
    if (!Dev || !Res || SlotIdx >= VC7_UMD_RING_SLOTS) {
        return;
    }
    if (Res->TrackedRingSlotPlus1 == (UINT8)(SlotIdx + 1u)) {
        return;
    }
    Vc7UmdUntrackArenaRenamed(Dev, Res);
    VC7_UMD_RESOURCE *head = Dev->Ring[SlotIdx].RenamedHead;
    Res->RenamedPrev = NULL;
    Res->RenamedNext = head;
    if (head) {
        head->RenamedPrev = Res;
    }
    Dev->Ring[SlotIdx].RenamedHead = Res;
    Res->TrackedRingSlotPlus1      = (UINT8)(SlotIdx + 1u);
}

extern "C" VOID Vc7UmdFlushRenamedBufferShadow(VC7_UMD_RESOURCE *Res)
{
    if (!Res || !Res->ShadowNeedsFlush) {
        return;
    }
    Res->ShadowNeedsFlush = FALSE;
    if (Res->ArenaRenamed && Res->CbShadow && Res->ActiveCpuPtr && Res->SizeBytes > 0ull) {
        size_t copyBytes = (Res->ActiveAllocBytes > 0u && (UINT64)Res->ActiveAllocBytes <= Res->SizeBytes)
                               ? (size_t)Res->ActiveAllocBytes
                               : (size_t)Res->SizeBytes;
        memcpy(Res->ActiveCpuPtr, Res->CbShadow, copyBytes);
    }
}

extern "C" BOOL Vc7UmdPromoteArenaRenamedToBo(VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res)
{
    if (!Dev || !Res || Res->Magic != VC7_UMD_RESOURCE_MAGIC) {
        return FALSE;
    }
    if (!Res->ArenaRenamed) {
        Res->ShadowNeedsFlush = FALSE;
        Vc7UmdUntrackArenaRenamed(Dev, Res);
        return TRUE;
    }
    if (!Res->Bo.Locked || !Res->Bo.CpuPtr) {
        if (!Dev->KTCallbacks.pfnLock2Cb || !Res->Bo.hAllocation) {
            return FALSE;
        }
        D3DDDICB_LOCK2 lock2;
        memset(&lock2, 0, sizeof(lock2));
        lock2.hAllocation = Res->Bo.hAllocation;
        if (FAILED(Dev->KTCallbacks.pfnLock2Cb(Dev->hRTDevice.handle, &lock2)) || !lock2.pData) {
            return FALSE;
        }
        Res->Bo.CpuPtr = lock2.pData;
        Res->Bo.Locked = TRUE;
    }
    Res->KeepBoLocked = TRUE;
    /* Flush any pending Arena slice first in case earlier commands in CurRingSlot already bound ActiveGpuVa */
    if (Res->ShadowNeedsFlush) {
        Vc7UmdFlushRenamedBufferShadow(Res);
    }
    /* Never read from MmWriteCombined ActiveCpuPtr on _CCA=0 ARM64: copy strictly from cached CbShadow */
    Res->ShadowNeedsFlush = FALSE;
    if (Res->CbShadow && Res->Bo.CpuPtr && Res->SizeBytes > 0ull) {
        memcpy(Res->Bo.CpuPtr, Res->CbShadow, (size_t)Res->SizeBytes);
        Vc7UmdWcWriteBarrier();
    }
    Vc7UmdUntrackArenaRenamed(Dev, Res);
    Res->ArenaRenamed = FALSE;
    Res->ActiveGpuVa  = Res->Bo.GpuVa;
    Res->ActiveCpuPtr = Res->Bo.CpuPtr;
    return TRUE;
}

/* =========================================================================
 * Core Device DDI Functions & WP1 Safe Stubs (Replaced in WP2 / WP3)
 * ========================================================================= */

namespace {

static BOOL APIENTRY Vc7FlushWddm20(D3D10DDI_HDEVICE hDevice, UINT ContextType, UINT FlushFlags)
{
    (void)ContextType;
    (void)FlushFlags;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC) {
        return FALSE;
    }
    Vc7UmdFlushAllPendingClears(dev);
    return SUCCEEDED(Vc7UmdFlushCommandStream(dev, FALSE)) ? TRUE : FALSE;
}

static BOOL APIENTRY Vc7FlushD3d11_1(D3D10DDI_HDEVICE hDevice, UINT FlushFlags)
{
    (void)FlushFlags;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC) {
        return FALSE;
    }
    Vc7UmdFlushAllPendingClears(dev);
    return SUCCEEDED(Vc7UmdFlushCommandStream(dev, FALSE)) ? TRUE : FALSE;
}

static VOID APIENTRY Vc7FlushD3d10(D3D10DDI_HDEVICE hDevice)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (dev && dev->Magic == VC7_UMD_DEVICE_MAGIC) {
        Vc7UmdFlushAllPendingClears(dev);
        (void)Vc7UmdFlushCommandStream(dev, FALSE);
    }
}

static VOID APIENTRY Vc7RelocateDeviceFuncsWddm22(
    D3D10DDI_HDEVICE hDevice, _In_ struct D3DWDDM2_2DDI_DEVICEFUNCS *pFuncs)
{
    (void)hDevice;
    (void)pFuncs;
}

static VOID APIENTRY Vc7RelocateDeviceFuncsWddm20(
    D3D10DDI_HDEVICE hDevice, _In_ struct D3DWDDM2_0DDI_DEVICEFUNCS *pFuncs)
{
    (void)hDevice;
    (void)pFuncs;
}

static VOID APIENTRY Vc7RelocateDeviceFuncs11_1(
    D3D10DDI_HDEVICE hDevice, _In_ struct D3D11_1DDI_DEVICEFUNCS *pFuncs)
{
    (void)hDevice;
    (void)pFuncs;
}

static VOID APIENTRY Vc7RelocateDeviceFuncs11(
    D3D10DDI_HDEVICE hDevice, _In_ struct D3D11DDI_DEVICEFUNCS *pFuncs)
{
    (void)hDevice;
    (void)pFuncs;
}

static VOID APIENTRY Vc7RelocateDeviceFuncs10_1(
    D3D10DDI_HDEVICE hDevice, _In_ struct D3D10_1DDI_DEVICEFUNCS *pFuncs)
{
    (void)hDevice;
    (void)pFuncs;
}

static VOID APIENTRY Vc7RelocateDeviceFuncs10(
    D3D10DDI_HDEVICE hDevice, _In_ struct D3D10DDI_DEVICEFUNCS *pFuncs)
{
    (void)hDevice;
    (void)pFuncs;
}

/* Optional tessellation / deferred-context / tiled-resource stubs (unsupported at FL 9_3) */
static VOID APIENTRY Vc7StubSetConstantBuffers11_1(
    D3D10DDI_HDEVICE h, UINT s, UINT n, _In_reads_(n) CONST D3D10DDI_HRESOURCE *b,
    _In_reads_opt_(n) CONST UINT *fc, _In_reads_opt_(n) CONST UINT *nc)
{
    (void)h; (void)s; (void)n; (void)b; (void)fc; (void)nc;
}

static VOID APIENTRY Vc7StubSetConstantBuffers10(
    D3D10DDI_HDEVICE h, UINT s, UINT n, _In_reads_(n) CONST D3D10DDI_HRESOURCE *b)
{
    (void)h; (void)s; (void)n; (void)b;
}

static VOID APIENTRY Vc7StubSetShaderResources(
    D3D10DDI_HDEVICE h, UINT s, UINT n, _In_reads_(n) CONST D3D10DDI_HSHADERRESOURCEVIEW *v)
{
    (void)h; (void)s; (void)n; (void)v;
}

static VOID APIENTRY Vc7StubSetShader(D3D10DDI_HDEVICE h, D3D10DDI_HSHADER s)
{
    (void)h; (void)s;
}

static VOID APIENTRY Vc7StubSetShaderWithIfaces(
    D3D10DDI_HDEVICE h, D3D10DDI_HSHADER s, UINT n,
    _In_reads_(n) CONST UINT *a, _In_reads_(n) CONST D3D11DDIARG_POINTERDATA *p)
{
    (void)h; (void)s; (void)n; (void)a; (void)p;
}

static VOID APIENTRY Vc7StubSetSamplers(
    D3D10DDI_HDEVICE h, UINT s, UINT n, _In_reads_(n) CONST D3D10DDI_HSAMPLER *p)
{
    (void)h; (void)s; (void)n; (void)p;
}

static BOOL ReadIndirectArgsWords(
    D3D10DDI_HDEVICE hDevice,
    D3D10DDI_HRESOURCE hBuffer,
    UINT AlignedByteOffset,
    UINT NumWords,
    _Out_writes_(NumWords) UINT *OutWords)
{
    VC7_UMD_DEVICE *dev   = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_RESOURCE *res = (VC7_UMD_RESOURCE *)hBuffer.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC ||
        !res || res->Magic != VC7_UMD_RESOURCE_MAGIC || !OutWords) {
        return FALSE;
    }
    UINT64 byteNeed = (UINT64)NumWords * sizeof(UINT);
    if ((AlignedByteOffset & 3u) != 0u ||
        (UINT64)AlignedByteOffset + byteNeed > res->SizeBytes) {
        return FALSE;
    }
    if (res->ArenaRenamed && res->CbShadow != NULL && !res->ShadowNeedsFlush) {
        memcpy(OutWords, res->CbShadow + AlignedByteOffset, (size_t)byteNeed);
        return TRUE;
    }
    D3D10DDI_MAPPED_SUBRESOURCE mapped;
    memset(&mapped, 0, sizeof(mapped));
    Vc7ResourceMap(hDevice, hBuffer, 0u, D3D10_DDI_MAP_READ, 0u, &mapped);
    if (!mapped.pData) {
        return FALSE;
    }
    memcpy(OutWords, (const UINT8 *)mapped.pData + AlignedByteOffset, (size_t)byteNeed);
    Vc7ResourceUnmap(hDevice, hBuffer, 0u);
    return TRUE;
}

static VOID APIENTRY Vc7DrawInstancedIndirect(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hBufferForArgs, UINT AlignedByteOffsetForArgs)
{
    UINT args[4] = { 0u, 0u, 0u, 0u };
    if (ReadIndirectArgsWords(hDevice, hBufferForArgs, AlignedByteOffsetForArgs, 4u, args) &&
        args[0] > 0u && args[1] > 0u) {
        Vc7DrawInstanced(hDevice, args[0], args[1], args[2], args[3]);
    }
}

static VOID APIENTRY Vc7DrawIndexedInstancedIndirect(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hBufferForArgs, UINT AlignedByteOffsetForArgs)
{
    UINT args[5] = { 0u, 0u, 0u, 0u, 0u };
    if (ReadIndirectArgsWords(hDevice, hBufferForArgs, AlignedByteOffsetForArgs, 5u, args) &&
        args[0] > 0u && args[1] > 0u) {
        Vc7DrawIndexedInstanced(hDevice, args[0], args[1], args[2], (INT)args[3], args[4]);
    }
}

static VOID APIENTRY Vc7StubSoSetTargets(
    D3D10DDI_HDEVICE h, UINT n, UINT c,
    _In_reads_(n) CONST D3D10DDI_HRESOURCE *b, _In_reads_(n) CONST UINT *o)
{
    (void)h; (void)n; (void)c; (void)b; (void)o;
}

static SIZE_T APIENTRY Vc7StubCalcGsSoSize10(
    D3D10DDI_HDEVICE h, _In_ CONST D3D10DDIARG_CREATEGEOMETRYSHADERWITHSTREAMOUTPUT *p,
    _In_ CONST D3D10DDIARG_STAGE_IO_SIGNATURES *sig)
{
    (void)h; (void)p; (void)sig; return sizeof(VC7_UMD_SHADER);
}

static VOID APIENTRY Vc7StubCreateGsSo10(
    D3D10DDI_HDEVICE h, _In_ CONST D3D10DDIARG_CREATEGEOMETRYSHADERWITHSTREAMOUTPUT *p,
    D3D10DDI_HSHADER s, D3D10DDI_HRTSHADER rts,
    _In_ CONST D3D10DDIARG_STAGE_IO_SIGNATURES *sig)
{
    const UINT *code = p ? p->pShaderCode : NULL;
    Vc7CreateGeometryShader10(h, code, s, rts, sig);
}

static SIZE_T APIENTRY Vc7StubCalcTessSize11_1(
    D3D10DDI_HDEVICE h, _In_reads_(c[1]) CONST UINT *c,
    _In_ CONST D3D11_1DDIARG_TESSELLATION_IO_SIGNATURES *sig)
{
    (void)h; (void)c; (void)sig; return 64;
}

static VOID APIENTRY Vc7StubCreateTess11_1(
    D3D10DDI_HDEVICE h, _In_reads_(c[1]) CONST UINT *c,
    D3D10DDI_HSHADER s, D3D10DDI_HRTSHADER rts,
    _In_ CONST D3D11_1DDIARG_TESSELLATION_IO_SIGNATURES *sig)
{
    (void)c; (void)s; (void)rts; (void)sig;
    Vc7UmdSetError((VC7_UMD_DEVICE *)h.pDrvPrivate, E_NOTIMPL);
}

static SIZE_T APIENTRY Vc7StubCalcTessSize11(
    D3D10DDI_HDEVICE h, _In_reads_(c[1]) CONST UINT *c,
    _In_ CONST D3D11DDIARG_TESSELLATION_IO_SIGNATURES *sig)
{
    (void)h; (void)c; (void)sig; return 64;
}

static VOID APIENTRY Vc7StubCreateTess11(
    D3D10DDI_HDEVICE h, _In_reads_(c[1]) CONST UINT *c,
    D3D10DDI_HSHADER s, D3D10DDI_HRTSHADER rts,
    _In_ CONST D3D11DDIARG_TESSELLATION_IO_SIGNATURES *sig)
{
    (void)c; (void)s; (void)rts; (void)sig;
    Vc7UmdSetError((VC7_UMD_DEVICE *)h.pDrvPrivate, E_NOTIMPL);
}

static VOID APIENTRY Vc7StubSetTextFilterSize(D3D10DDI_HDEVICE h, UINT w, UINT ht)
{
    (void)h; (void)w; (void)ht;
}

static VOID APIENTRY Vc7DispatchIndirect(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hBufferForArgs, UINT AlignedByteOffsetForArgs)
{
    UINT args[3] = { 0u, 0u, 0u };
    if (ReadIndirectArgsWords(hDevice, hBufferForArgs, AlignedByteOffsetForArgs, 3u, args) &&
        args[0] > 0u && args[1] > 0u && args[2] > 0u) {
        Vc7Dispatch(hDevice, args[0], args[1], args[2]);
    }
}

static VOID APIENTRY Vc7StubCopyStructureCount(
    D3D10DDI_HDEVICE h, D3D10DDI_HRESOURCE dst, UINT off, D3D11DDI_HUNORDEREDACCESSVIEW src)
{
    (void)h; (void)dst; (void)off; (void)src;
}

static VOID APIENTRY Vc7StubAssignDebugBinary(
    D3D10DDI_HDEVICE h, D3D10DDI_HSHADER s, UINT sz, _In_reads_bytes_(sz) CONST VOID *b)
{
    (void)h; (void)s; (void)sz; (void)b;
}

static VOID APIENTRY Vc7StubCheckDirectFlipSupport(
    D3D10DDI_HDEVICE h, D3D10DDI_HRESOURCE r1, D3D10DDI_HRESOURCE r2, UINT f, _Out_ BOOL *pSup)
{
    (void)h; (void)r1; (void)r2; (void)f;
    if (pSup) {
        *pSup = FALSE;
    }
}

static VOID APIENTRY Vc7StubUpdateTileMappings(
    D3D10DDI_HDEVICE h, D3D10DDI_HRESOURCE tr, UINT nr,
    _In_reads_(nr) const D3DWDDM1_3DDI_TILED_RESOURCE_COORDINATE *c,
    _In_reads_opt_(nr) const D3DWDDM1_3DDI_TILE_REGION_SIZE *s,
    D3D10DDI_HRESOURCE tp, UINT nrg,
    _In_reads_opt_(nrg) const UINT *rf, _In_reads_opt_(nrg) const UINT *so,
    _In_reads_opt_(nrg) const UINT *tc, UINT f)
{
    (void)h; (void)tr; (void)nr; (void)c; (void)s;
    (void)tp; (void)nrg; (void)rf; (void)so; (void)tc; (void)f;
}

static VOID APIENTRY Vc7StubCopyTileMappings(
    D3D10DDI_HDEVICE h, D3D10DDI_HRESOURCE dt,
    _In_ const D3DWDDM1_3DDI_TILED_RESOURCE_COORDINATE *dc,
    D3D10DDI_HRESOURCE st,
    _In_ const D3DWDDM1_3DDI_TILED_RESOURCE_COORDINATE *sc,
    _In_ const D3DWDDM1_3DDI_TILE_REGION_SIZE *sz, UINT f)
{
    (void)h; (void)dt; (void)dc; (void)st; (void)sc; (void)sz; (void)f;
}

static VOID APIENTRY Vc7StubCopyTiles(
    D3D10DDI_HDEVICE h, D3D10DDI_HRESOURCE tr,
    _In_ const D3DWDDM1_3DDI_TILED_RESOURCE_COORDINATE *c,
    _In_ const D3DWDDM1_3DDI_TILE_REGION_SIZE *s,
    D3D10DDI_HRESOURCE b, UINT64 o, UINT f)
{
    (void)h; (void)tr; (void)c; (void)s; (void)b; (void)o; (void)f;
}

static VOID APIENTRY Vc7StubUpdateTiles(
    D3D10DDI_HDEVICE h, D3D10DDI_HRESOURCE tr,
    _In_ const D3DWDDM1_3DDI_TILED_RESOURCE_COORDINATE *c,
    _In_ const D3DWDDM1_3DDI_TILE_REGION_SIZE *s,
    _In_ const VOID *p, UINT f)
{
    (void)h; (void)tr; (void)c; (void)s; (void)p; (void)f;
}

static VOID APIENTRY Vc7StubTiledResourceBarrier(
    D3D10DDI_HDEVICE h, D3D11DDI_HANDLETYPE bt, _In_opt_ VOID *b,
    D3D11DDI_HANDLETYPE at, _In_opt_ VOID *a)
{
    (void)h; (void)bt; (void)b; (void)at; (void)a;
}

static VOID APIENTRY Vc7StubGetMipPacking(
    D3D10DDI_HDEVICE h, D3D10DDI_HRESOURCE r, _Out_ UINT *np, _Out_ UINT *nt)
{
    (void)h; (void)r;
    if (np) { *np = 0; }
    if (nt) { *nt = 0; }
}

static VOID APIENTRY Vc7StubResizeTilePool(D3D10DDI_HDEVICE h, D3D10DDI_HRESOURCE r, UINT64 sz)
{
    (void)h; (void)r; (void)sz;
}

static VOID APIENTRY Vc7StubSetMarker(D3D10DDI_HDEVICE h)
{
    (void)h;
}

static VOID APIENTRY Vc7StubSetMarkerMode(
    D3D10DDI_HDEVICE h, D3DWDDM1_3DDI_MARKER_TYPE t, UINT f)
{
    (void)h; (void)t; (void)f;
}

static VOID APIENTRY Vc7StubSetHardwareProtection(
    D3D10DDI_HDEVICE h, D3D10DDI_HRESOURCE r, BOOL p)
{
    (void)h; (void)r; (void)p;
}

static VOID APIENTRY Vc7StubGetResourceLayout(
    D3D10DDI_HDEVICE h, D3D10DDI_HRESOURCE r, UINT n,
    _Out_ D3DKMT_HANDLE *ha, _Out_ D3DWDDM2_0DDI_TEXTURE_LAYOUT *tl,
    _Out_ UINT *pMipTrans,
    _Out_writes_opt_(n) D3DWDDM2_0DDI_SUBRESOURCE_LAYOUT *sl)
{
    (void)h; (void)r; (void)n; (void)sl;
    if (ha) { *ha = 0; }
    if (tl) { *tl = (D3DWDDM2_0DDI_TEXTURE_LAYOUT)0; }
    if (pMipTrans) { *pMipTrans = 0; }
}

static HRESULT APIENTRY Vc7StubRetrieveShaderComment(
    D3D10DDI_HDEVICE h, D3D10DDI_HSHADER s,
    _Out_writes_z_(*pLen) WCHAR *pBuf, _Inout_ SIZE_T *pLen)
{
    (void)h; (void)s;
    if (pBuf && pLen && *pLen > 0) {
        pBuf[0] = L'\0';
    }
    if (pLen) {
        *pLen = 0;
    }
    return E_NOTIMPL;
}

static VOID APIENTRY Vc7StubSetHardwareProtectionState(D3D10DDI_HDEVICE h, BOOL en)
{
    (void)h; (void)en;
}

static VOID APIENTRY Vc7AcquireResource(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hResource, HANDLE hSyncToken)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC) {
        return;
    }
    VC7_UMD_RESOURCE *res = (VC7_UMD_RESOURCE *)hResource.pDrvPrivate;
    if (res && res->Magic == VC7_UMD_RESOURCE_MAGIC) {
        res->ShadowUifDirty = TRUE;
    }
    Vc7UmdFlushAllPendingClears(dev);
    (void)Vc7UmdFlushCommandStream(dev, FALSE);
    if (hSyncToken && dev->hContext && dev->KTCallbacks.pfnAcquireResourceCb) {
        D3DDDICB_SYNCTOKEN st;
        memset(&st, 0, sizeof(st));
        st.hSyncToken            = hSyncToken;
        st.BroadcastContextCount = 1u;
        st.BroadcastContextArray = &dev->hContext;
        (void)dev->KTCallbacks.pfnAcquireResourceCb(dev->hRTDevice.handle, &st);
    }
}

static VOID APIENTRY Vc7ReleaseResource(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hResource, HANDLE hSyncToken)
{
    (void)hResource;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC) {
        return;
    }
    Vc7UmdFlushAllPendingClears(dev);
    (void)Vc7UmdFlushCommandStream(dev, FALSE);
    if (hSyncToken && dev->hContext && dev->KTCallbacks.pfnReleaseResourceCb) {
        D3DDDICB_SYNCTOKEN st;
        memset(&st, 0, sizeof(st));
        st.hSyncToken            = hSyncToken;
        st.BroadcastContextCount = 1u;
        st.BroadcastContextArray = &dev->hContext;
        (void)dev->KTCallbacks.pfnReleaseResourceCb(dev->hRTDevice.handle, &st);
    }
}

/* Optional deferred context / command list stubs (non-NULL for completeness; D3D11DDICAPS_COMMANDLISTS = 0) */
static VOID APIENTRY Vc7StubCheckDeferredContextHandleSizes(
    D3D10DDI_HDEVICE h, _Inout_ UINT *pN, _Out_writes_to_opt_(*pN, *pN) D3D11DDI_HANDLESIZE *pS)
{
    (void)h; (void)pS;
    if (pN) { *pN = 0; }
}

static SIZE_T APIENTRY Vc7StubCalcDeferredContextHandleSize(
    D3D10DDI_HDEVICE h, D3D11DDI_HANDLETYPE t, _In_ VOID *o)
{
    (void)h; (void)t; (void)o; return 0;
}

static SIZE_T APIENTRY Vc7StubCalcPrivateDeferredContextSize(
    D3D10DDI_HDEVICE h, _In_ CONST D3D11DDIARG_CALCPRIVATEDEFERREDCONTEXTSIZE *p)
{
    (void)h; (void)p; return 0;
}

static VOID APIENTRY Vc7StubCreateDeferredContext(
    D3D10DDI_HDEVICE h, _In_ CONST D3D11DDIARG_CREATEDEFERREDCONTEXT *p)
{
    (void)h; (void)p;
}

static HRESULT APIENTRY Vc7StubRecycleCreateDeferredContext(
    D3D10DDI_HDEVICE h, _In_ CONST D3D11DDIARG_CREATEDEFERREDCONTEXT *p)
{
    (void)h; (void)p; return E_NOTIMPL;
}

static VOID APIENTRY Vc7StubAbandonCommandList(D3D10DDI_HDEVICE h)
{
    (void)h;
}

static SIZE_T APIENTRY Vc7StubCalcPrivateCommandListSize(
    D3D10DDI_HDEVICE h, _In_ CONST D3D11DDIARG_CREATECOMMANDLIST *p)
{
    (void)h; (void)p; return 0;
}

static VOID APIENTRY Vc7StubCreateCommandList(
    D3D10DDI_HDEVICE h, _In_ CONST D3D11DDIARG_CREATECOMMANDLIST *p,
    D3D11DDI_HCOMMANDLIST c, D3D11DDI_HRTCOMMANDLIST rtc)
{
    (void)h; (void)p; (void)c; (void)rtc;
}

static HRESULT APIENTRY Vc7StubRecycleCreateCommandList(
    D3D10DDI_HDEVICE h, _In_ CONST D3D11DDIARG_CREATECOMMANDLIST *p,
    D3D11DDI_HCOMMANDLIST c, D3D11DDI_HRTCOMMANDLIST rtc)
{
    (void)h; (void)p; (void)c; (void)rtc; return E_NOTIMPL;
}

static VOID APIENTRY Vc7StubDestroyCommandList(D3D10DDI_HDEVICE h, D3D11DDI_HCOMMANDLIST c)
{
    (void)h; (void)c;
}

static VOID APIENTRY Vc7StubCommandListOp(D3D10DDI_HDEVICE h, D3D11DDI_HCOMMANDLIST c)
{
    (void)h; (void)c;
}

static void PopulateWddm22DeviceFuncs(D3DWDDM2_2DDI_DEVICEFUNCS *f)
{
    memset(f, 0, sizeof(*f));

    f->pfnDefaultConstantBufferUpdateSubresourceUP = Vc7ResourceUpdateSubresourceUP11_1;
    f->pfnVsSetConstantBuffers                     = Vc7VsSetConstantBuffers11_1;
    f->pfnPsSetShaderResources                     = Vc7PsSetShaderResources;
    f->pfnPsSetShader                              = Vc7PsSetShader;
    f->pfnPsSetSamplers                            = Vc7PsSetSamplers;
    f->pfnVsSetShader                              = Vc7VsSetShader;
    f->pfnDrawIndexed                              = Vc7DrawIndexed;
    f->pfnDraw                                     = Vc7Draw;
    f->pfnDynamicIABufferMapNoOverwrite            = Vc7DynamicBufferMapNoOverwrite;
    f->pfnDynamicIABufferUnmap                     = Vc7DynamicBufferUnmap;
    f->pfnDynamicConstantBufferMapDiscard          = Vc7DynamicBufferMapDiscard;
    f->pfnDynamicIABufferMapDiscard                = Vc7DynamicBufferMapDiscard;
    f->pfnDynamicConstantBufferUnmap               = Vc7DynamicBufferUnmap;
    f->pfnPsSetConstantBuffers                     = Vc7PsSetConstantBuffers11_1;
    f->pfnIaSetInputLayout                         = Vc7IaSetInputLayout;
    f->pfnIaSetVertexBuffers                       = Vc7IaSetVertexBuffers;
    f->pfnIaSetIndexBuffer                         = Vc7IaSetIndexBuffer;

    f->pfnDrawIndexedInstanced                     = Vc7DrawIndexedInstanced;
    f->pfnDrawInstanced                            = Vc7DrawInstanced;
    f->pfnDynamicResourceMapDiscard                = Vc7DynamicBufferMapDiscard;
    f->pfnDynamicResourceUnmap                     = Vc7DynamicBufferUnmap;
    f->pfnGsSetConstantBuffers                     = Vc7GsSetConstantBuffers11_1;
    f->pfnGsSetShader                              = Vc7GsSetShader;
    f->pfnIaSetTopology                            = Vc7IaSetTopology;
    f->pfnStagingResourceMap                       = Vc7ResourceMap;
    f->pfnStagingResourceUnmap                     = Vc7ResourceUnmap;
    f->pfnVsSetShaderResources                     = Vc7VsSetShaderResources;
    f->pfnVsSetSamplers                            = Vc7VsSetSamplers;
    f->pfnGsSetShaderResources                     = Vc7GsSetShaderResources;
    f->pfnGsSetSamplers                            = Vc7GsSetSamplers;
    f->pfnSetRenderTargets                         = Vc7SetRenderTargets11;
    f->pfnShaderResourceViewReadAfterWriteHazard   = Vc7SrvReadAfterWriteHazard;
    f->pfnResourceReadAfterWriteHazard             = Vc7ResourceReadAfterWriteHazard;
    f->pfnSetBlendState                            = Vc7SetBlendState;
    f->pfnSetDepthStencilState                     = Vc7SetDepthStencilState;
    f->pfnSetRasterizerState                       = Vc7SetRasterizerState;
    f->pfnQueryEnd                                 = Vc7QueryEnd;
    f->pfnQueryBegin                               = Vc7QueryBegin;
    f->pfnResourceCopyRegion                       = Vc7ResourceCopyRegion11_1;
    f->pfnResourceUpdateSubresourceUP              = Vc7ResourceUpdateSubresourceUP11_1;
    f->pfnSoSetTargets                             = Vc7StubSoSetTargets;
    f->pfnDrawAuto                                 = Vc7DrawAuto;
    f->pfnSetViewports                             = Vc7SetViewports;
    f->pfnSetScissorRects                          = Vc7SetScissorRects;
    f->pfnClearRenderTargetView                    = Vc7ClearRenderTargetView;
    f->pfnClearDepthStencilView                    = Vc7ClearDepthStencilView;
    f->pfnSetPredication                           = Vc7SetPredication;
    f->pfnQueryGetData                             = Vc7QueryGetData;
    f->pfnFlush                                    = Vc7FlushWddm20;
    f->pfnGenMips                                  = Vc7GenMips;
    f->pfnResourceCopy                             = Vc7ResourceCopy;
    f->pfnResourceResolveSubresource               = Vc7ResourceResolveSubresource;

    f->pfnResourceMap                              = Vc7ResourceMap;
    f->pfnResourceUnmap                            = Vc7ResourceUnmap;
    f->pfnResourceIsStagingBusy                    = Vc7ResourceIsStagingBusy;
    f->pfnRelocateDeviceFuncs                      = Vc7RelocateDeviceFuncsWddm22;
    f->pfnCalcPrivateResourceSize                  = Vc7CalcPrivateResourceSize11;
    f->pfnCalcPrivateOpenedResourceSize            = Vc7CalcPrivateOpenedResourceSize;
    f->pfnCreateResource                           = Vc7CreateResource11;
    f->pfnOpenResource                             = Vc7OpenResource;
    f->pfnDestroyResource                          = Vc7DestroyResource;
    f->pfnCalcPrivateShaderResourceViewSize        = Vc7CalcPrivateShaderResourceViewSize20;
    f->pfnCreateShaderResourceView                 = Vc7CreateShaderResourceView20;
    f->pfnDestroyShaderResourceView                = Vc7DestroyShaderResourceView;
    f->pfnCalcPrivateRenderTargetViewSize          = Vc7CalcPrivateRenderTargetViewSize20;
    f->pfnCreateRenderTargetView                   = Vc7CreateRenderTargetView20;
    f->pfnDestroyRenderTargetView                  = Vc7DestroyRenderTargetView;
    f->pfnCalcPrivateDepthStencilViewSize          = Vc7CalcPrivateDepthStencilViewSize11;
    f->pfnCreateDepthStencilView                   = Vc7CreateDepthStencilView11;
    f->pfnDestroyDepthStencilView                  = Vc7DestroyDepthStencilView;
    f->pfnCalcPrivateElementLayoutSize             = Vc7CalcPrivateElementLayoutSize;
    f->pfnCreateElementLayout                      = Vc7CreateElementLayout;
    f->pfnDestroyElementLayout                     = Vc7DestroyElementLayout;
    f->pfnCalcPrivateBlendStateSize                = Vc7CalcPrivateBlendStateSize11_1;
    f->pfnCreateBlendState                         = Vc7CreateBlendState11_1;
    f->pfnDestroyBlendState                        = Vc7DestroyBlendState;
    f->pfnCalcPrivateDepthStencilStateSize         = Vc7CalcPrivateDepthStencilStateSize;
    f->pfnCreateDepthStencilState                  = Vc7CreateDepthStencilState;
    f->pfnDestroyDepthStencilState                 = Vc7DestroyDepthStencilState;
    f->pfnCalcPrivateRasterizerStateSize           = Vc7CalcPrivateRasterizerStateSize20;
    f->pfnCreateRasterizerState                    = Vc7CreateRasterizerState20;
    f->pfnDestroyRasterizerState                   = Vc7DestroyRasterizerState;
    f->pfnCalcPrivateShaderSize                    = Vc7CalcPrivateShaderSize11_1;
    f->pfnCreateVertexShader                       = Vc7CreateVertexShader11_1;
    f->pfnCreateGeometryShader                     = Vc7CreateGeometryShader11_1;
    f->pfnCreatePixelShader                        = Vc7CreatePixelShader11_1;
    f->pfnCalcPrivateGeometryShaderWithStreamOutput = Vc7CalcPrivateGeometryShaderWithStreamOutput11_1;
    f->pfnCreateGeometryShaderWithStreamOutput     = Vc7CreateGeometryShaderWithStreamOutput11_1;
    f->pfnDestroyShader                            = Vc7DestroyShader;
    f->pfnCalcPrivateSamplerSize                   = Vc7CalcPrivateSamplerSize;
    f->pfnCreateSampler                            = Vc7CreateSampler;
    f->pfnDestroySampler                           = Vc7DestroySampler;
    f->pfnCalcPrivateQuerySize                     = Vc7CalcPrivateQuerySize20;
    f->pfnCreateQuery                              = Vc7CreateQuery20;
    f->pfnDestroyQuery                             = Vc7DestroyQuery;

    f->pfnCheckFormatSupport                       = Vc7CheckFormatSupport;
    f->pfnCheckMultisampleQualityLevels            = Vc7CheckMultisampleQualityLevels;
    f->pfnCheckCounterInfo                         = Vc7CheckCounterInfo;
    f->pfnCheckCounter                             = Vc7CheckCounter;

    f->pfnDestroyDevice                            = Vc7DestroyDevice;
    f->pfnSetTextFilterSize                        = Vc7StubSetTextFilterSize;

    f->pfnResourceConvert                          = Vc7ResourceCopy;
    f->pfnResourceConvertRegion                    = Vc7ResourceCopyRegion11_1;

    f->pfnDrawIndexedInstancedIndirect             = Vc7DrawIndexedInstancedIndirect;
    f->pfnDrawInstancedIndirect                    = Vc7DrawInstancedIndirect;
    f->pfnCommandListExecute                       = Vc7StubCommandListOp;
    f->pfnHsSetShaderResources                     = Vc7StubSetShaderResources;
    f->pfnHsSetShader                              = Vc7StubSetShader;
    f->pfnHsSetSamplers                            = Vc7StubSetSamplers;
    f->pfnHsSetConstantBuffers                     = Vc7StubSetConstantBuffers11_1;
    f->pfnDsSetShaderResources                     = Vc7StubSetShaderResources;
    f->pfnDsSetShader                              = Vc7StubSetShader;
    f->pfnDsSetSamplers                            = Vc7StubSetSamplers;
    f->pfnDsSetConstantBuffers                     = Vc7StubSetConstantBuffers11_1;
    f->pfnCreateHullShader                         = Vc7StubCreateTess11_1;
    f->pfnCreateDomainShader                       = Vc7StubCreateTess11_1;
    f->pfnCheckDeferredContextHandleSizes          = Vc7StubCheckDeferredContextHandleSizes;
    f->pfnCalcDeferredContextHandleSize            = Vc7StubCalcDeferredContextHandleSize;
    f->pfnCalcPrivateDeferredContextSize           = Vc7StubCalcPrivateDeferredContextSize;
    f->pfnCreateDeferredContext                    = Vc7StubCreateDeferredContext;
    f->pfnAbandonCommandList                       = Vc7StubAbandonCommandList;
    f->pfnCalcPrivateCommandListSize               = Vc7StubCalcPrivateCommandListSize;
    f->pfnCreateCommandList                        = Vc7StubCreateCommandList;
    f->pfnDestroyCommandList                       = Vc7StubDestroyCommandList;
    f->pfnCalcPrivateTessellationShaderSize        = Vc7StubCalcTessSize11_1;
    f->pfnPsSetShaderWithIfaces                    = Vc7PsSetShaderWithIfaces;
    f->pfnVsSetShaderWithIfaces                    = Vc7VsSetShaderWithIfaces;
    f->pfnGsSetShaderWithIfaces                    = Vc7GsSetShaderWithIfaces;
    f->pfnHsSetShaderWithIfaces                    = Vc7StubSetShaderWithIfaces;
    f->pfnDsSetShaderWithIfaces                    = Vc7StubSetShaderWithIfaces;
    f->pfnCsSetShaderWithIfaces                    = Vc7CsSetShaderWithIfaces;
    f->pfnCreateComputeShader                      = Vc7CreateComputeShader;
    f->pfnCsSetShader                              = Vc7CsSetShader;
    f->pfnCsSetShaderResources                     = Vc7CsSetShaderResources;
    f->pfnCsSetSamplers                            = Vc7CsSetSamplers;
    f->pfnCsSetConstantBuffers                     = Vc7CsSetConstantBuffers11_1;
    f->pfnCalcPrivateUnorderedAccessViewSize       = Vc7CalcPrivateUnorderedAccessViewSize20;
    f->pfnCreateUnorderedAccessView                = Vc7CreateUnorderedAccessView20;
    f->pfnDestroyUnorderedAccessView               = Vc7DestroyUnorderedAccessView;
    f->pfnClearUnorderedAccessViewUint             = Vc7ClearUnorderedAccessViewUint;
    f->pfnClearUnorderedAccessViewFloat            = Vc7ClearUnorderedAccessViewFloat;
    f->pfnCsSetUnorderedAccessViews                = Vc7CsSetUnorderedAccessViews;
    f->pfnDispatch                                 = Vc7Dispatch;
    f->pfnDispatchIndirect                         = Vc7DispatchIndirect;
    f->pfnSetResourceMinLOD                        = Vc7SetResourceMinLod;
    f->pfnCopyStructureCount                       = Vc7StubCopyStructureCount;
    f->pfnRecycleCommandList                       = Vc7StubCommandListOp;
    f->pfnRecycleCreateCommandList                 = Vc7StubRecycleCreateCommandList;
    f->pfnRecycleCreateDeferredContext             = Vc7StubRecycleCreateDeferredContext;
    f->pfnRecycleDestroyCommandList                = Vc7StubDestroyCommandList;

    f->pfnDiscard                                  = Vc7Discard;
    f->pfnAssignDebugBinary                        = Vc7StubAssignDebugBinary;
    f->pfnDynamicConstantBufferMapNoOverwrite      = Vc7DynamicBufferMapNoOverwrite;
    f->pfnCheckDirectFlipSupport                   = Vc7StubCheckDirectFlipSupport;
    f->pfnClearView                                = Vc7ClearView;

    f->pfnUpdateTileMappings                       = Vc7StubUpdateTileMappings;
    f->pfnCopyTileMappings                         = Vc7StubCopyTileMappings;
    f->pfnCopyTiles                                = Vc7StubCopyTiles;
    f->pfnUpdateTiles                              = Vc7StubUpdateTiles;
    f->pfnTiledResourceBarrier                     = Vc7StubTiledResourceBarrier;
    f->pfnGetMipPacking                            = Vc7StubGetMipPacking;
    f->pfnResizeTilePool                           = Vc7StubResizeTilePool;
    f->pfnSetMarker                                = Vc7StubSetMarker;
    f->pfnSetMarkerMode                            = Vc7StubSetMarkerMode;

    f->pfnSetHardwareProtection                    = Vc7StubSetHardwareProtection;
    f->pfnGetResourceLayout                        = Vc7StubGetResourceLayout;
    f->pfnRetrieveShaderComment                    = Vc7StubRetrieveShaderComment;
    f->pfnSetHardwareProtectionState               = Vc7StubSetHardwareProtectionState;

    f->pfnAcquireResource                          = Vc7AcquireResource;
    f->pfnReleaseResource                          = Vc7ReleaseResource;

    /* Real WDDM 2.2 ShaderCache Session DDIs */
    f->pfnCalcPrivateShaderCacheSessionSize        = Vc7CalcPrivateShaderCacheSessionSize;
    f->pfnCreateShaderCacheSession                 = Vc7CreateShaderCacheSession;
    f->pfnDestroyShaderCacheSession                = Vc7DestroyShaderCacheSession;
    f->pfnSetShaderCacheSession                    = Vc7SetShaderCacheSession;
}

static void PopulateWddm20DeviceFuncs(D3DWDDM2_0DDI_DEVICEFUNCS *f)
{
    D3DWDDM2_2DDI_DEVICEFUNCS full;
    PopulateWddm22DeviceFuncs(&full);
    /* D3DWDDM2_0DDI_DEVICEFUNCS is an exact prefix of D3DWDDM2_2DDI_DEVICEFUNCS up to pfnSetHardwareProtectionState */
    memcpy(f, &full, sizeof(*f));
    f->pfnRelocateDeviceFuncs = Vc7RelocateDeviceFuncsWddm20;
}

static void PopulateD3d11_1DeviceFuncs(D3D11_1DDI_DEVICEFUNCS *f)
{
    memset(f, 0, sizeof(*f));
    f->pfnDefaultConstantBufferUpdateSubresourceUP = Vc7ResourceUpdateSubresourceUP11_1;
    f->pfnVsSetConstantBuffers                     = Vc7VsSetConstantBuffers11_1;
    f->pfnPsSetShaderResources                     = Vc7PsSetShaderResources;
    f->pfnPsSetShader                              = Vc7PsSetShader;
    f->pfnPsSetSamplers                            = Vc7PsSetSamplers;
    f->pfnVsSetShader                              = Vc7VsSetShader;
    f->pfnDrawIndexed                              = Vc7DrawIndexed;
    f->pfnDraw                                     = Vc7Draw;
    f->pfnDynamicIABufferMapNoOverwrite            = Vc7DynamicBufferMapNoOverwrite;
    f->pfnDynamicIABufferUnmap                     = Vc7DynamicBufferUnmap;
    f->pfnDynamicConstantBufferMapDiscard          = Vc7DynamicBufferMapDiscard;
    f->pfnDynamicIABufferMapDiscard                = Vc7DynamicBufferMapDiscard;
    f->pfnDynamicConstantBufferUnmap               = Vc7DynamicBufferUnmap;
    f->pfnPsSetConstantBuffers                     = Vc7PsSetConstantBuffers11_1;
    f->pfnIaSetInputLayout                         = Vc7IaSetInputLayout;
    f->pfnIaSetVertexBuffers                       = Vc7IaSetVertexBuffers;
    f->pfnIaSetIndexBuffer                         = Vc7IaSetIndexBuffer;
    f->pfnDrawIndexedInstanced                     = Vc7DrawIndexedInstanced;
    f->pfnDrawInstanced                            = Vc7DrawInstanced;
    f->pfnDynamicResourceMapDiscard                = Vc7DynamicBufferMapDiscard;
    f->pfnDynamicResourceUnmap                     = Vc7DynamicBufferUnmap;
    f->pfnGsSetConstantBuffers                     = Vc7GsSetConstantBuffers11_1;
    f->pfnGsSetShader                              = Vc7GsSetShader;
    f->pfnIaSetTopology                            = Vc7IaSetTopology;
    f->pfnStagingResourceMap                       = Vc7ResourceMap;
    f->pfnStagingResourceUnmap                     = Vc7ResourceUnmap;
    f->pfnVsSetShaderResources                     = Vc7VsSetShaderResources;
    f->pfnVsSetSamplers                            = Vc7VsSetSamplers;
    f->pfnGsSetShaderResources                     = Vc7GsSetShaderResources;
    f->pfnGsSetSamplers                            = Vc7GsSetSamplers;
    f->pfnSetRenderTargets                         = Vc7SetRenderTargets11;
    f->pfnShaderResourceViewReadAfterWriteHazard   = Vc7SrvReadAfterWriteHazard;
    f->pfnResourceReadAfterWriteHazard             = Vc7ResourceReadAfterWriteHazard;
    f->pfnSetBlendState                            = Vc7SetBlendState;
    f->pfnSetDepthStencilState                     = Vc7SetDepthStencilState;
    f->pfnSetRasterizerState                       = Vc7SetRasterizerState;
    f->pfnQueryEnd                                 = Vc7QueryEnd;
    f->pfnQueryBegin                               = Vc7QueryBegin;
    f->pfnResourceCopyRegion                       = Vc7ResourceCopyRegion11_1;
    f->pfnResourceUpdateSubresourceUP              = Vc7ResourceUpdateSubresourceUP11_1;
    f->pfnSoSetTargets                             = Vc7StubSoSetTargets;
    f->pfnDrawAuto                                 = Vc7DrawAuto;
    f->pfnSetViewports                             = Vc7SetViewports;
    f->pfnSetScissorRects                          = Vc7SetScissorRects;
    f->pfnClearRenderTargetView                    = Vc7ClearRenderTargetView;
    f->pfnClearDepthStencilView                    = Vc7ClearDepthStencilView;
    f->pfnSetPredication                           = Vc7SetPredication;
    f->pfnQueryGetData                             = Vc7QueryGetData;
    f->pfnFlush                                    = Vc7FlushD3d11_1;
    f->pfnGenMips                                  = Vc7GenMips;
    f->pfnResourceCopy                             = Vc7ResourceCopy;
    f->pfnResourceResolveSubresource               = Vc7ResourceResolveSubresource;
    f->pfnResourceMap                              = Vc7ResourceMap;
    f->pfnResourceUnmap                            = Vc7ResourceUnmap;
    f->pfnResourceIsStagingBusy                    = Vc7ResourceIsStagingBusy;
    f->pfnRelocateDeviceFuncs                      = Vc7RelocateDeviceFuncs11_1;
    f->pfnCalcPrivateResourceSize                  = Vc7CalcPrivateResourceSize11;
    f->pfnCalcPrivateOpenedResourceSize            = Vc7CalcPrivateOpenedResourceSize;
    f->pfnCreateResource                           = Vc7CreateResource11;
    f->pfnOpenResource                             = Vc7OpenResource;
    f->pfnDestroyResource                          = Vc7DestroyResource;
    f->pfnCalcPrivateShaderResourceViewSize        = Vc7CalcPrivateShaderResourceViewSize11;
    f->pfnCreateShaderResourceView                 = Vc7CreateShaderResourceView11;
    f->pfnDestroyShaderResourceView                = Vc7DestroyShaderResourceView;
    f->pfnCalcPrivateRenderTargetViewSize          = Vc7CalcPrivateRenderTargetViewSize10;
    f->pfnCreateRenderTargetView                   = Vc7CreateRenderTargetView10;
    f->pfnDestroyRenderTargetView                  = Vc7DestroyRenderTargetView;
    f->pfnCalcPrivateDepthStencilViewSize          = Vc7CalcPrivateDepthStencilViewSize11;
    f->pfnCreateDepthStencilView                   = Vc7CreateDepthStencilView11;
    f->pfnDestroyDepthStencilView                  = Vc7DestroyDepthStencilView;
    f->pfnCalcPrivateElementLayoutSize             = Vc7CalcPrivateElementLayoutSize;
    f->pfnCreateElementLayout                      = Vc7CreateElementLayout;
    f->pfnDestroyElementLayout                     = Vc7DestroyElementLayout;
    f->pfnCalcPrivateBlendStateSize                = Vc7CalcPrivateBlendStateSize11_1;
    f->pfnCreateBlendState                         = Vc7CreateBlendState11_1;
    f->pfnDestroyBlendState                        = Vc7DestroyBlendState;
    f->pfnCalcPrivateDepthStencilStateSize         = Vc7CalcPrivateDepthStencilStateSize;
    f->pfnCreateDepthStencilState                  = Vc7CreateDepthStencilState;
    f->pfnDestroyDepthStencilState                 = Vc7DestroyDepthStencilState;
    f->pfnCalcPrivateRasterizerStateSize           = Vc7CalcPrivateRasterizerStateSize11_1;
    f->pfnCreateRasterizerState                    = Vc7CreateRasterizerState11_1;
    f->pfnDestroyRasterizerState                   = Vc7DestroyRasterizerState;
    f->pfnCalcPrivateShaderSize                    = Vc7CalcPrivateShaderSize11_1;
    f->pfnCreateVertexShader                       = Vc7CreateVertexShader11_1;
    f->pfnCreateGeometryShader                     = Vc7CreateGeometryShader11_1;
    f->pfnCreatePixelShader                        = Vc7CreatePixelShader11_1;
    f->pfnCalcPrivateGeometryShaderWithStreamOutput = Vc7CalcPrivateGeometryShaderWithStreamOutput11_1;
    f->pfnCreateGeometryShaderWithStreamOutput     = Vc7CreateGeometryShaderWithStreamOutput11_1;
    f->pfnDestroyShader                            = Vc7DestroyShader;
    f->pfnCalcPrivateSamplerSize                   = Vc7CalcPrivateSamplerSize;
    f->pfnCreateSampler                            = Vc7CreateSampler;
    f->pfnDestroySampler                           = Vc7DestroySampler;
    f->pfnCalcPrivateQuerySize                     = Vc7CalcPrivateQuerySize10;
    f->pfnCreateQuery                              = Vc7CreateQuery10;
    f->pfnDestroyQuery                             = Vc7DestroyQuery;
    f->pfnCheckFormatSupport                       = Vc7CheckFormatSupport;
    f->pfnCheckMultisampleQualityLevels            = Vc7CheckMultisampleQualityLevels10;
    f->pfnCheckCounterInfo                         = Vc7CheckCounterInfo;
    f->pfnCheckCounter                             = Vc7CheckCounter;
    f->pfnDestroyDevice                            = Vc7DestroyDevice;
    f->pfnSetTextFilterSize                        = Vc7StubSetTextFilterSize;
    f->pfnResourceConvert                          = Vc7ResourceCopy;
    f->pfnResourceConvertRegion                    = Vc7ResourceCopyRegion11_1;
    f->pfnDrawIndexedInstancedIndirect             = Vc7DrawIndexedInstancedIndirect;
    f->pfnDrawInstancedIndirect                    = Vc7DrawInstancedIndirect;
    f->pfnCommandListExecute                       = Vc7StubCommandListOp;
    f->pfnHsSetShaderResources                     = Vc7StubSetShaderResources;
    f->pfnHsSetShader                              = Vc7StubSetShader;
    f->pfnHsSetSamplers                            = Vc7StubSetSamplers;
    f->pfnHsSetConstantBuffers                     = Vc7StubSetConstantBuffers11_1;
    f->pfnDsSetShaderResources                     = Vc7StubSetShaderResources;
    f->pfnDsSetShader                              = Vc7StubSetShader;
    f->pfnDsSetSamplers                            = Vc7StubSetSamplers;
    f->pfnDsSetConstantBuffers                     = Vc7StubSetConstantBuffers11_1;
    f->pfnCreateHullShader                         = Vc7StubCreateTess11_1;
    f->pfnCreateDomainShader                       = Vc7StubCreateTess11_1;
    f->pfnCheckDeferredContextHandleSizes          = Vc7StubCheckDeferredContextHandleSizes;
    f->pfnCalcDeferredContextHandleSize            = Vc7StubCalcDeferredContextHandleSize;
    f->pfnCalcPrivateDeferredContextSize           = Vc7StubCalcPrivateDeferredContextSize;
    f->pfnCreateDeferredContext                    = Vc7StubCreateDeferredContext;
    f->pfnAbandonCommandList                       = Vc7StubAbandonCommandList;
    f->pfnCalcPrivateCommandListSize               = Vc7StubCalcPrivateCommandListSize;
    f->pfnCreateCommandList                        = Vc7StubCreateCommandList;
    f->pfnDestroyCommandList                       = Vc7StubDestroyCommandList;
    f->pfnCalcPrivateTessellationShaderSize        = Vc7StubCalcTessSize11_1;
    f->pfnPsSetShaderWithIfaces                    = Vc7PsSetShaderWithIfaces;
    f->pfnVsSetShaderWithIfaces                    = Vc7VsSetShaderWithIfaces;
    f->pfnGsSetShaderWithIfaces                    = Vc7GsSetShaderWithIfaces;
    f->pfnHsSetShaderWithIfaces                    = Vc7StubSetShaderWithIfaces;
    f->pfnDsSetShaderWithIfaces                    = Vc7StubSetShaderWithIfaces;
    f->pfnCsSetShaderWithIfaces                    = Vc7CsSetShaderWithIfaces;
    f->pfnCreateComputeShader                      = Vc7CreateComputeShader;
    f->pfnCsSetShader                              = Vc7CsSetShader;
    f->pfnCsSetShaderResources                     = Vc7CsSetShaderResources;
    f->pfnCsSetSamplers                            = Vc7CsSetSamplers;
    f->pfnCsSetConstantBuffers                     = Vc7CsSetConstantBuffers11_1;
    f->pfnCalcPrivateUnorderedAccessViewSize       = Vc7CalcPrivateUnorderedAccessViewSize11;
    f->pfnCreateUnorderedAccessView                = Vc7CreateUnorderedAccessView11;
    f->pfnDestroyUnorderedAccessView               = Vc7DestroyUnorderedAccessView;
    f->pfnClearUnorderedAccessViewUint             = Vc7ClearUnorderedAccessViewUint;
    f->pfnClearUnorderedAccessViewFloat            = Vc7ClearUnorderedAccessViewFloat;
    f->pfnCsSetUnorderedAccessViews                = Vc7CsSetUnorderedAccessViews;
    f->pfnDispatch                                 = Vc7Dispatch;
    f->pfnDispatchIndirect                         = Vc7DispatchIndirect;
    f->pfnSetResourceMinLOD                        = Vc7SetResourceMinLod;
    f->pfnCopyStructureCount                       = Vc7StubCopyStructureCount;
    f->pfnRecycleCommandList                       = Vc7StubCommandListOp;
    f->pfnRecycleCreateCommandList                 = Vc7StubRecycleCreateCommandList;
    f->pfnRecycleCreateDeferredContext             = Vc7StubRecycleCreateDeferredContext;
    f->pfnRecycleDestroyCommandList                = Vc7StubDestroyCommandList;
    f->pfnDiscard                                  = Vc7Discard;
    f->pfnAssignDebugBinary                        = Vc7StubAssignDebugBinary;
    f->pfnDynamicConstantBufferMapNoOverwrite      = Vc7DynamicBufferMapNoOverwrite;
    f->pfnCheckDirectFlipSupport                   = Vc7StubCheckDirectFlipSupport;
    f->pfnClearView                                = Vc7ClearView;
}

static void PopulateD3d11DeviceFuncs(D3D11DDI_DEVICEFUNCS *f)
{
    memset(f, 0, sizeof(*f));
    f->pfnDefaultConstantBufferUpdateSubresourceUP = Vc7ResourceUpdateSubresourceUP10;
    f->pfnVsSetConstantBuffers                     = Vc7VsSetConstantBuffers10;
    f->pfnPsSetShaderResources                     = Vc7PsSetShaderResources;
    f->pfnPsSetShader                              = Vc7PsSetShader;
    f->pfnPsSetSamplers                            = Vc7PsSetSamplers;
    f->pfnVsSetShader                              = Vc7VsSetShader;
    f->pfnDrawIndexed                              = Vc7DrawIndexed;
    f->pfnDraw                                     = Vc7Draw;
    f->pfnDynamicIABufferMapNoOverwrite            = Vc7DynamicBufferMapNoOverwrite;
    f->pfnDynamicIABufferUnmap                     = Vc7DynamicBufferUnmap;
    f->pfnDynamicConstantBufferMapDiscard          = Vc7DynamicBufferMapDiscard;
    f->pfnDynamicIABufferMapDiscard                = Vc7DynamicBufferMapDiscard;
    f->pfnDynamicConstantBufferUnmap               = Vc7DynamicBufferUnmap;
    f->pfnPsSetConstantBuffers                     = Vc7PsSetConstantBuffers10;
    f->pfnIaSetInputLayout                         = Vc7IaSetInputLayout;
    f->pfnIaSetVertexBuffers                       = Vc7IaSetVertexBuffers;
    f->pfnIaSetIndexBuffer                         = Vc7IaSetIndexBuffer;
    f->pfnDrawIndexedInstanced                     = Vc7DrawIndexedInstanced;
    f->pfnDrawInstanced                            = Vc7DrawInstanced;
    f->pfnDynamicResourceMapDiscard                = Vc7DynamicBufferMapDiscard;
    f->pfnDynamicResourceUnmap                     = Vc7DynamicBufferUnmap;
    f->pfnGsSetConstantBuffers                     = Vc7GsSetConstantBuffers10;
    f->pfnGsSetShader                              = Vc7GsSetShader;
    f->pfnIaSetTopology                            = Vc7IaSetTopology;
    f->pfnStagingResourceMap                       = Vc7ResourceMap;
    f->pfnStagingResourceUnmap                     = Vc7ResourceUnmap;
    f->pfnVsSetShaderResources                     = Vc7VsSetShaderResources;
    f->pfnVsSetSamplers                            = Vc7VsSetSamplers;
    f->pfnGsSetShaderResources                     = Vc7GsSetShaderResources;
    f->pfnGsSetSamplers                            = Vc7GsSetSamplers;
    f->pfnSetRenderTargets                         = Vc7SetRenderTargets11;
    f->pfnShaderResourceViewReadAfterWriteHazard   = Vc7SrvReadAfterWriteHazard;
    f->pfnResourceReadAfterWriteHazard             = Vc7ResourceReadAfterWriteHazard;
    f->pfnSetBlendState                            = Vc7SetBlendState;
    f->pfnSetDepthStencilState                     = Vc7SetDepthStencilState;
    f->pfnSetRasterizerState                       = Vc7SetRasterizerState;
    f->pfnQueryEnd                                 = Vc7QueryEnd;
    f->pfnQueryBegin                               = Vc7QueryBegin;
    f->pfnResourceCopyRegion                       = Vc7ResourceCopyRegion10;
    f->pfnResourceUpdateSubresourceUP              = Vc7ResourceUpdateSubresourceUP10;
    f->pfnSoSetTargets                             = Vc7StubSoSetTargets;
    f->pfnDrawAuto                                 = Vc7DrawAuto;
    f->pfnSetViewports                             = Vc7SetViewports;
    f->pfnSetScissorRects                          = Vc7SetScissorRects;
    f->pfnClearRenderTargetView                    = Vc7ClearRenderTargetView;
    f->pfnClearDepthStencilView                    = Vc7ClearDepthStencilView;
    f->pfnSetPredication                           = Vc7SetPredication;
    f->pfnQueryGetData                             = Vc7QueryGetData;
    f->pfnFlush                                    = Vc7FlushD3d10;
    f->pfnGenMips                                  = Vc7GenMips;
    f->pfnResourceCopy                             = Vc7ResourceCopy;
    f->pfnResourceResolveSubresource               = Vc7ResourceResolveSubresource;
    f->pfnResourceMap                              = Vc7ResourceMap;
    f->pfnResourceUnmap                            = Vc7ResourceUnmap;
    f->pfnResourceIsStagingBusy                    = Vc7ResourceIsStagingBusy;
    f->pfnRelocateDeviceFuncs                      = Vc7RelocateDeviceFuncs11;
    f->pfnCalcPrivateResourceSize                  = Vc7CalcPrivateResourceSize11;
    f->pfnCalcPrivateOpenedResourceSize            = Vc7CalcPrivateOpenedResourceSize;
    f->pfnCreateResource                           = Vc7CreateResource11;
    f->pfnOpenResource                             = Vc7OpenResource;
    f->pfnDestroyResource                          = Vc7DestroyResource;
    f->pfnCalcPrivateShaderResourceViewSize        = Vc7CalcPrivateShaderResourceViewSize11;
    f->pfnCreateShaderResourceView                 = Vc7CreateShaderResourceView11;
    f->pfnDestroyShaderResourceView                = Vc7DestroyShaderResourceView;
    f->pfnCalcPrivateRenderTargetViewSize          = Vc7CalcPrivateRenderTargetViewSize10;
    f->pfnCreateRenderTargetView                   = Vc7CreateRenderTargetView10;
    f->pfnDestroyRenderTargetView                  = Vc7DestroyRenderTargetView;
    f->pfnCalcPrivateDepthStencilViewSize          = Vc7CalcPrivateDepthStencilViewSize11;
    f->pfnCreateDepthStencilView                   = Vc7CreateDepthStencilView11;
    f->pfnDestroyDepthStencilView                  = Vc7DestroyDepthStencilView;
    f->pfnCalcPrivateElementLayoutSize             = Vc7CalcPrivateElementLayoutSize;
    f->pfnCreateElementLayout                      = Vc7CreateElementLayout;
    f->pfnDestroyElementLayout                     = Vc7DestroyElementLayout;
    f->pfnCalcPrivateBlendStateSize                = Vc7CalcPrivateBlendStateSize10_1;
    f->pfnCreateBlendState                         = Vc7CreateBlendState10_1;
    f->pfnDestroyBlendState                        = Vc7DestroyBlendState;
    f->pfnCalcPrivateDepthStencilStateSize         = Vc7CalcPrivateDepthStencilStateSize;
    f->pfnCreateDepthStencilState                  = Vc7CreateDepthStencilState;
    f->pfnDestroyDepthStencilState                 = Vc7DestroyDepthStencilState;
    f->pfnCalcPrivateRasterizerStateSize           = Vc7CalcPrivateRasterizerStateSize10;
    f->pfnCreateRasterizerState                    = Vc7CreateRasterizerState10;
    f->pfnDestroyRasterizerState                   = Vc7DestroyRasterizerState;
    f->pfnCalcPrivateShaderSize                    = Vc7CalcPrivateShaderSize10;
    f->pfnCreateVertexShader                       = Vc7CreateVertexShader10;
    f->pfnCreateGeometryShader                     = Vc7CreateGeometryShader10;
    f->pfnCreatePixelShader                        = Vc7CreatePixelShader10;
    f->pfnCalcPrivateGeometryShaderWithStreamOutput = Vc7CalcPrivateGeometryShaderWithStreamOutput11;
    f->pfnCreateGeometryShaderWithStreamOutput     = Vc7CreateGeometryShaderWithStreamOutput11;
    f->pfnDestroyShader                            = Vc7DestroyShader;
    f->pfnCalcPrivateSamplerSize                   = Vc7CalcPrivateSamplerSize;
    f->pfnCreateSampler                            = Vc7CreateSampler;
    f->pfnDestroySampler                           = Vc7DestroySampler;
    f->pfnCalcPrivateQuerySize                     = Vc7CalcPrivateQuerySize10;
    f->pfnCreateQuery                              = Vc7CreateQuery10;
    f->pfnDestroyQuery                             = Vc7DestroyQuery;
    f->pfnCheckFormatSupport                       = Vc7CheckFormatSupport;
    f->pfnCheckMultisampleQualityLevels            = Vc7CheckMultisampleQualityLevels10;
    f->pfnCheckCounterInfo                         = Vc7CheckCounterInfo;
    f->pfnCheckCounter                             = Vc7CheckCounter;
    f->pfnDestroyDevice                            = Vc7DestroyDevice;
    f->pfnSetTextFilterSize                        = Vc7StubSetTextFilterSize;
    f->pfnResourceConvert                          = Vc7ResourceCopy;
    f->pfnResourceConvertRegion                    = Vc7ResourceCopyRegion10;
    f->pfnDrawIndexedInstancedIndirect             = Vc7DrawIndexedInstancedIndirect;
    f->pfnDrawInstancedIndirect                    = Vc7DrawInstancedIndirect;
    f->pfnCommandListExecute                       = Vc7StubCommandListOp;
    f->pfnHsSetShaderResources                     = Vc7StubSetShaderResources;
    f->pfnHsSetShader                              = Vc7StubSetShader;
    f->pfnHsSetSamplers                            = Vc7StubSetSamplers;
    f->pfnHsSetConstantBuffers                     = Vc7StubSetConstantBuffers10;
    f->pfnDsSetShaderResources                     = Vc7StubSetShaderResources;
    f->pfnDsSetShader                              = Vc7StubSetShader;
    f->pfnDsSetSamplers                            = Vc7StubSetSamplers;
    f->pfnDsSetConstantBuffers                     = Vc7StubSetConstantBuffers10;
    f->pfnCreateHullShader                         = Vc7StubCreateTess11;
    f->pfnCreateDomainShader                       = Vc7StubCreateTess11;
    f->pfnCheckDeferredContextHandleSizes          = Vc7StubCheckDeferredContextHandleSizes;
    f->pfnCalcDeferredContextHandleSize            = Vc7StubCalcDeferredContextHandleSize;
    f->pfnCalcPrivateDeferredContextSize           = Vc7StubCalcPrivateDeferredContextSize;
    f->pfnCreateDeferredContext                    = Vc7StubCreateDeferredContext;
    f->pfnAbandonCommandList                       = Vc7StubAbandonCommandList;
    f->pfnCalcPrivateCommandListSize               = Vc7StubCalcPrivateCommandListSize;
    f->pfnCreateCommandList                        = Vc7StubCreateCommandList;
    f->pfnDestroyCommandList                       = Vc7StubDestroyCommandList;
    f->pfnCalcPrivateTessellationShaderSize        = Vc7StubCalcTessSize11;
    f->pfnPsSetShaderWithIfaces                    = Vc7PsSetShaderWithIfaces;
    f->pfnVsSetShaderWithIfaces                    = Vc7VsSetShaderWithIfaces;
    f->pfnGsSetShaderWithIfaces                    = Vc7GsSetShaderWithIfaces;
    f->pfnHsSetShaderWithIfaces                    = Vc7StubSetShaderWithIfaces;
    f->pfnDsSetShaderWithIfaces                    = Vc7StubSetShaderWithIfaces;
    f->pfnCsSetShaderWithIfaces                    = Vc7CsSetShaderWithIfaces;
    f->pfnCreateComputeShader                      = Vc7CreateComputeShader;
    f->pfnCsSetShader                              = Vc7CsSetShader;
    f->pfnCsSetShaderResources                     = Vc7CsSetShaderResources;
    f->pfnCsSetSamplers                            = Vc7CsSetSamplers;
    f->pfnCsSetConstantBuffers                     = Vc7CsSetConstantBuffers10;
    f->pfnCalcPrivateUnorderedAccessViewSize       = Vc7CalcPrivateUnorderedAccessViewSize11;
    f->pfnCreateUnorderedAccessView                = Vc7CreateUnorderedAccessView11;
    f->pfnDestroyUnorderedAccessView               = Vc7DestroyUnorderedAccessView;
    f->pfnClearUnorderedAccessViewUint             = Vc7ClearUnorderedAccessViewUint;
    f->pfnClearUnorderedAccessViewFloat            = Vc7ClearUnorderedAccessViewFloat;
    f->pfnCsSetUnorderedAccessViews                = Vc7CsSetUnorderedAccessViews;
    f->pfnDispatch                                 = Vc7Dispatch;
    f->pfnDispatchIndirect                         = Vc7DispatchIndirect;
    f->pfnSetResourceMinLOD                        = Vc7SetResourceMinLod;
    f->pfnCopyStructureCount                       = Vc7StubCopyStructureCount;
    f->pfnRecycleCommandList                       = Vc7StubCommandListOp;
    f->pfnRecycleCreateCommandList                 = Vc7StubRecycleCreateCommandList;
    f->pfnRecycleCreateDeferredContext             = Vc7StubRecycleCreateDeferredContext;
    f->pfnRecycleDestroyCommandList                = Vc7StubDestroyCommandList;
}

static void PopulateD3d10_1DeviceFuncs(D3D10_1DDI_DEVICEFUNCS *f)
{
    memset(f, 0, sizeof(*f));
    f->pfnDefaultConstantBufferUpdateSubresourceUP = Vc7ResourceUpdateSubresourceUP10;
    f->pfnVsSetConstantBuffers                     = Vc7VsSetConstantBuffers10;
    f->pfnPsSetShaderResources                     = Vc7PsSetShaderResources;
    f->pfnPsSetShader                              = Vc7PsSetShader;
    f->pfnPsSetSamplers                            = Vc7PsSetSamplers;
    f->pfnVsSetShader                              = Vc7VsSetShader;
    f->pfnDrawIndexed                              = Vc7DrawIndexed;
    f->pfnDraw                                     = Vc7Draw;
    f->pfnDynamicIABufferMapNoOverwrite            = Vc7DynamicBufferMapNoOverwrite;
    f->pfnDynamicIABufferUnmap                     = Vc7DynamicBufferUnmap;
    f->pfnDynamicConstantBufferMapDiscard          = Vc7DynamicBufferMapDiscard;
    f->pfnDynamicIABufferMapDiscard                = Vc7DynamicBufferMapDiscard;
    f->pfnDynamicConstantBufferUnmap               = Vc7DynamicBufferUnmap;
    f->pfnPsSetConstantBuffers                     = Vc7PsSetConstantBuffers10;
    f->pfnIaSetInputLayout                         = Vc7IaSetInputLayout;
    f->pfnIaSetVertexBuffers                       = Vc7IaSetVertexBuffers;
    f->pfnIaSetIndexBuffer                         = Vc7IaSetIndexBuffer;
    f->pfnDrawIndexedInstanced                     = Vc7DrawIndexedInstanced;
    f->pfnDrawInstanced                            = Vc7DrawInstanced;
    f->pfnDynamicResourceMapDiscard                = Vc7DynamicBufferMapDiscard;
    f->pfnDynamicResourceUnmap                     = Vc7DynamicBufferUnmap;
    f->pfnGsSetConstantBuffers                     = Vc7GsSetConstantBuffers10;
    f->pfnGsSetShader                              = Vc7GsSetShader;
    f->pfnIaSetTopology                            = Vc7IaSetTopology;
    f->pfnStagingResourceMap                       = Vc7ResourceMap;
    f->pfnStagingResourceUnmap                     = Vc7ResourceUnmap;
    f->pfnVsSetShaderResources                     = Vc7VsSetShaderResources;
    f->pfnVsSetSamplers                            = Vc7VsSetSamplers;
    f->pfnGsSetShaderResources                     = Vc7GsSetShaderResources;
    f->pfnGsSetSamplers                            = Vc7GsSetSamplers;
    f->pfnSetRenderTargets                         = Vc7SetRenderTargets10;
    f->pfnShaderResourceViewReadAfterWriteHazard   = Vc7SrvReadAfterWriteHazard;
    f->pfnResourceReadAfterWriteHazard             = Vc7ResourceReadAfterWriteHazard;
    f->pfnSetBlendState                            = Vc7SetBlendState;
    f->pfnSetDepthStencilState                     = Vc7SetDepthStencilState;
    f->pfnSetRasterizerState                       = Vc7SetRasterizerState;
    f->pfnQueryEnd                                 = Vc7QueryEnd;
    f->pfnQueryBegin                               = Vc7QueryBegin;
    f->pfnResourceCopyRegion                       = Vc7ResourceCopyRegion10;
    f->pfnResourceUpdateSubresourceUP              = Vc7ResourceUpdateSubresourceUP10;
    f->pfnSoSetTargets                             = Vc7StubSoSetTargets;
    f->pfnDrawAuto                                 = Vc7DrawAuto;
    f->pfnSetViewports                             = Vc7SetViewports;
    f->pfnSetScissorRects                          = Vc7SetScissorRects;
    f->pfnClearRenderTargetView                    = Vc7ClearRenderTargetView;
    f->pfnClearDepthStencilView                    = Vc7ClearDepthStencilView;
    f->pfnSetPredication                           = Vc7SetPredication;
    f->pfnQueryGetData                             = Vc7QueryGetData;
    f->pfnFlush                                    = Vc7FlushD3d10;
    f->pfnGenMips                                  = Vc7GenMips;
    f->pfnResourceCopy                             = Vc7ResourceCopy;
    f->pfnResourceResolveSubresource               = Vc7ResourceResolveSubresource;
    f->pfnResourceMap                              = Vc7ResourceMap;
    f->pfnResourceUnmap                            = Vc7ResourceUnmap;
    f->pfnResourceIsStagingBusy                    = Vc7ResourceIsStagingBusy;
    f->pfnRelocateDeviceFuncs                      = Vc7RelocateDeviceFuncs10_1;
    f->pfnCalcPrivateResourceSize                  = Vc7CalcPrivateResourceSize10;
    f->pfnCalcPrivateOpenedResourceSize            = Vc7CalcPrivateOpenedResourceSize;
    f->pfnCreateResource                           = Vc7CreateResource10;
    f->pfnOpenResource                             = Vc7OpenResource;
    f->pfnDestroyResource                          = Vc7DestroyResource;
    f->pfnCalcPrivateShaderResourceViewSize        = Vc7CalcPrivateShaderResourceViewSize10_1;
    f->pfnCreateShaderResourceView                 = Vc7CreateShaderResourceView10_1;
    f->pfnDestroyShaderResourceView                = Vc7DestroyShaderResourceView;
    f->pfnCalcPrivateRenderTargetViewSize          = Vc7CalcPrivateRenderTargetViewSize10;
    f->pfnCreateRenderTargetView                   = Vc7CreateRenderTargetView10;
    f->pfnDestroyRenderTargetView                  = Vc7DestroyRenderTargetView;
    f->pfnCalcPrivateDepthStencilViewSize          = Vc7CalcPrivateDepthStencilViewSize10;
    f->pfnCreateDepthStencilView                   = Vc7CreateDepthStencilView10;
    f->pfnDestroyDepthStencilView                  = Vc7DestroyDepthStencilView;
    f->pfnCalcPrivateElementLayoutSize             = Vc7CalcPrivateElementLayoutSize;
    f->pfnCreateElementLayout                      = Vc7CreateElementLayout;
    f->pfnDestroyElementLayout                     = Vc7DestroyElementLayout;
    f->pfnCalcPrivateBlendStateSize                = Vc7CalcPrivateBlendStateSize10_1;
    f->pfnCreateBlendState                         = Vc7CreateBlendState10_1;
    f->pfnDestroyBlendState                        = Vc7DestroyBlendState;
    f->pfnCalcPrivateDepthStencilStateSize         = Vc7CalcPrivateDepthStencilStateSize;
    f->pfnCreateDepthStencilState                  = Vc7CreateDepthStencilState;
    f->pfnDestroyDepthStencilState                 = Vc7DestroyDepthStencilState;
    f->pfnCalcPrivateRasterizerStateSize           = Vc7CalcPrivateRasterizerStateSize10;
    f->pfnCreateRasterizerState                    = Vc7CreateRasterizerState10;
    f->pfnDestroyRasterizerState                   = Vc7DestroyRasterizerState;
    f->pfnCalcPrivateShaderSize                    = Vc7CalcPrivateShaderSize10;
    f->pfnCreateVertexShader                       = Vc7CreateVertexShader10;
    f->pfnCreateGeometryShader                     = Vc7CreateGeometryShader10;
    f->pfnCreatePixelShader                        = Vc7CreatePixelShader10;
    f->pfnCalcPrivateGeometryShaderWithStreamOutput = Vc7StubCalcGsSoSize10;
    f->pfnCreateGeometryShaderWithStreamOutput     = Vc7StubCreateGsSo10;
    f->pfnDestroyShader                            = Vc7DestroyShader;
    f->pfnCalcPrivateSamplerSize                   = Vc7CalcPrivateSamplerSize;
    f->pfnCreateSampler                            = Vc7CreateSampler;
    f->pfnDestroySampler                           = Vc7DestroySampler;
    f->pfnCalcPrivateQuerySize                     = Vc7CalcPrivateQuerySize10;
    f->pfnCreateQuery                              = Vc7CreateQuery10;
    f->pfnDestroyQuery                             = Vc7DestroyQuery;
    f->pfnCheckFormatSupport                       = Vc7CheckFormatSupport;
    f->pfnCheckMultisampleQualityLevels            = Vc7CheckMultisampleQualityLevels10;
    f->pfnCheckCounterInfo                         = Vc7CheckCounterInfo;
    f->pfnCheckCounter                             = Vc7CheckCounter;
    f->pfnDestroyDevice                            = Vc7DestroyDevice;
    f->pfnSetTextFilterSize                        = Vc7StubSetTextFilterSize;
    f->pfnResourceConvert                          = Vc7ResourceCopy;
    f->pfnResourceConvertRegion                    = Vc7ResourceCopyRegion10;
}

static void PopulateD3d10DeviceFuncs(D3D10DDI_DEVICEFUNCS *f)
{
    D3D10_1DDI_DEVICEFUNCS f10_1;
    PopulateD3d10_1DeviceFuncs(&f10_1);
    memcpy(f, &f10_1, sizeof(*f));
    f->pfnRelocateDeviceFuncs               = Vc7RelocateDeviceFuncs10;
    f->pfnCalcPrivateShaderResourceViewSize = Vc7CalcPrivateShaderResourceViewSize10;
    f->pfnCreateShaderResourceView          = Vc7CreateShaderResourceView10;
    f->pfnCalcPrivateBlendStateSize         = Vc7CalcPrivateBlendStateSize10;
    f->pfnCreateBlendState                  = Vc7CreateBlendState10;
}

static VOID CleanupDeviceResources(VC7_UMD_DEVICE *dev)
{
    if (!dev) {
        return;
    }

    if (dev->RingInitialized) {
        BOOL hadPendingGpu = (!dev->DeviceLost) &&
                             (dev->ActivePass.Active ||
                              dev->Ring[dev->CurRingSlot].PacketCount > 0u ||
                              (dev->NextFenceValue > 0ull &&
                               (!dev->pFenceCpuVa || *(volatile UINT64 *)dev->pFenceCpuVa < dev->NextFenceValue)));
        (void)Vc7UmdFlushCommandStream(dev, TRUE);
        if (hadPendingGpu && !dev->DeviceLost) {
            Vc7UmdYieldShortWait(dev);
        }
        dev->RingInitialized = FALSE;
    }
    while (dev->DirtyUifShadowHead != NULL) {
        Vc7UmdUnlinkDirtyUifShadow(dev, dev->DirtyUifShadowHead);
    }
    Vc7UmdBoPoolTrim(dev, TRUE);

    Vc7UmdShaderCacheDestroy(&dev->ShaderCache);

    AcquireSRWLockExclusive(&dev->SlabLock);
    VC7_SHADER_SLAB *slab = dev->SlabHead;
    dev->SlabHead = NULL;
    ReleaseSRWLockExclusive(&dev->SlabLock);
    while (slab) {
        VC7_SHADER_SLAB *next = slab->Next;
        Vc7UmdBoDestroy(dev, &slab->Bo);
        HeapFree(GetProcessHeap(), 0, slab);
        slab = next;
    }

    Vc7UmdBoDestroy(dev, &dev->HevcDetileWinBo);
    Vc7UmdBoDestroy(dev, &dev->DummyBo);
    Vc7UmdBoDestroy(dev, &dev->QueryPoolBo);
    Vc7UmdBoDestroy(dev, &dev->QtsBo);
    Vc7UmdBoDestroy(dev, &dev->QmaBo);
    Vc7UmdTraceDestroy(dev);

    if (dev->hHiWaitTimer != NULL) {
        CloseHandle(dev->hHiWaitTimer);
        dev->hHiWaitTimer     = NULL;
        dev->HiWaitTimerTried = FALSE;
    }

    for (UINT32 i = 0; i < VC7_UMD_RING_SLOTS; ++i) {
        while (dev->Ring[i].RenamedHead != NULL) {
            Vc7UmdUntrackArenaRenamed(dev, dev->Ring[i].RenamedHead);
        }
        Vc7UmdBoDestroy(dev, &dev->Ring[i].ArenaBo);
        Vc7UmdBoDestroy(dev, &dev->Ring[i].CmdBo);
        memset(&dev->Ring[i], 0, sizeof(dev->Ring[i]));
    }

    if (dev->hMonitoredFence && dev->KTCallbacks.pfnDestroySynchronizationObjectCb) {
        D3DDDICB_DESTROYSYNCHRONIZATIONOBJECT dso;
        memset(&dso, 0, sizeof(dso));
        dso.hSyncObject = dev->hMonitoredFence;
        (void)dev->KTCallbacks.pfnDestroySynchronizationObjectCb(dev->hRTDevice.handle, &dso);
        dev->hMonitoredFence = 0;
        dev->pFenceCpuVa     = NULL;
        dev->FenceGpuVa      = 0;
    }

    if (dev->hContext && dev->KTCallbacks.pfnDestroyContextCb) {
        D3DDDICB_DESTROYCONTEXT dc;
        memset(&dc, 0, sizeof(dc));
        dc.hContext = dev->hContext;
        (void)dev->KTCallbacks.pfnDestroyContextCb(dev->hRTDevice.handle, &dc);
        dev->hContext = NULL;
    }

    if (dev->hPagingQueue && dev->KTCallbacks.pfnDestroyPagingQueueCb) {
        D3DDDI_DESTROYPAGINGQUEUE dpq;
        memset(&dpq, 0, sizeof(dpq));
        dpq.hPagingQueue = dev->hPagingQueue;
        (void)dev->KTCallbacks.pfnDestroyPagingQueueCb(dev->hRTDevice.handle, &dpq);
        dev->hPagingQueue      = 0;
        dev->hPagingFence      = 0;
        dev->pPagingFenceCpuVa = NULL;
    }
}

} /* anonymous namespace */

/* =========================================================================
 * Device Lifecycle DDI Entry Points
 * ========================================================================= */

extern "C" SIZE_T APIENTRY Vc7CalcPrivateDeviceSize(
    D3D10DDI_HADAPTER hAdapter,
    _In_ CONST D3D10DDIARG_CALCPRIVATEDEVICESIZE *pData)
{
    (void)hAdapter;
    (void)pData;
    return sizeof(VC7_UMD_DEVICE);
}

extern "C" HRESULT APIENTRY Vc7CreateDevice(
    D3D10DDI_HADAPTER hAdapter,
    _Inout_ D3D10DDIARG_CREATEDEVICE *pCreateData)
{
    VC7_UMD_ADAPTER *adapter = (VC7_UMD_ADAPTER *)hAdapter.pDrvPrivate;
    if (!adapter || adapter->Magic != VC7_UMD_ADAPTER_MAGIC ||
        !pCreateData || !pCreateData->hDrvDevice.pDrvPrivate ||
        !pCreateData->pKTCallbacks) {
        return E_INVALIDARG;
    }

    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)pCreateData->hDrvDevice.pDrvPrivate;
    memset(dev, 0, sizeof(*dev));

    dev->Magic        = VC7_UMD_DEVICE_MAGIC;
    dev->Adapter      = adapter;
    dev->hRTDevice    = pCreateData->hRTDevice;
    dev->hRTCoreLayer = pCreateData->hRTCoreLayer;
    dev->Interface    = pCreateData->Interface;
    dev->Version      = pCreateData->Version;
    dev->CreateFlags  = pCreateData->Flags;
    dev->KTCallbacks  = *pCreateData->pKTCallbacks;

    if (pCreateData->Interface >= D3DWDDM2_2_DDI_INTERFACE_VERSION &&
        pCreateData->pWDDM2_2UMCallbacks) {
        dev->UMCallbacks         = *pCreateData->pWDDM2_2UMCallbacks;
        dev->HasWddm20UMCallbacks = TRUE;
        dev->HasWddm22UMCallbacks = TRUE;
    } else if (pCreateData->Interface >= D3DWDDM2_0_DDI_INTERFACE_VERSION &&
               pCreateData->pWDDM2_0UMCallbacks) {
        memcpy(&dev->UMCallbacks, pCreateData->pWDDM2_0UMCallbacks,
               sizeof(D3DWDDM2_0DDI_CORELAYER_DEVICECALLBACKS));
        dev->HasWddm20UMCallbacks = TRUE;
    } else if (pCreateData->p11UMCallbacks) {
        memcpy(&dev->UMCallbacks, pCreateData->p11UMCallbacks,
               sizeof(D3D11DDI_CORELAYER_DEVICECALLBACKS));
    }

    if (pCreateData->DXGIBaseDDI.pDXGIBaseCallbacks) {
        dev->DXGICallbacks    = *pCreateData->DXGIBaseDDI.pDXGIBaseCallbacks;
        dev->HasDXGICallbacks = TRUE;
    }

    InitializeSRWLock(&dev->SlabLock);
    InitializeSRWLock(&dev->QueryLock);
    dev->State.BlendFactor[0] = 1.0f;
    dev->State.BlendFactor[1] = 1.0f;
    dev->State.BlendFactor[2] = 1.0f;
    dev->State.BlendFactor[3] = 1.0f;
    dev->State.SampleMask     = 0xFFFFFFFFu;
    dev->DirtyFlags           = VC7_DIRTY_ALL;
    Vc7UmdShaderCacheInit(&dev->ShaderCache, &adapter->Info);

    /* Populate the exact device function table matching negotiated DDI Interface */
    switch (pCreateData->Interface) {
    case D3DWDDM2_3_DDI_INTERFACE_VERSION:
    case D3DWDDM2_2_DDI_INTERFACE_VERSION:
        if (!pCreateData->pWDDM2_2DeviceFuncs) {
            return E_INVALIDARG;
        }
        PopulateWddm22DeviceFuncs(pCreateData->pWDDM2_2DeviceFuncs);
        break;
    case D3DWDDM2_0_DDI_INTERFACE_VERSION:
        if (!pCreateData->pWDDM2_0DeviceFuncs) {
            return E_INVALIDARG;
        }
        PopulateWddm20DeviceFuncs(pCreateData->pWDDM2_0DeviceFuncs);
        break;
    case D3D11_1_DDI_INTERFACE_VERSION:
        if (!pCreateData->p11_1DeviceFuncs) {
            return E_INVALIDARG;
        }
        PopulateD3d11_1DeviceFuncs(pCreateData->p11_1DeviceFuncs);
        break;
    case D3D11_0_DDI_INTERFACE_VERSION:
        if (!pCreateData->p11DeviceFuncs) {
            return E_INVALIDARG;
        }
        PopulateD3d11DeviceFuncs(pCreateData->p11DeviceFuncs);
        break;
    case D3D10_1_DDI_INTERFACE_VERSION:
        if (!pCreateData->p10_1DeviceFuncs) {
            return E_INVALIDARG;
        }
        PopulateD3d10_1DeviceFuncs(pCreateData->p10_1DeviceFuncs);
        break;
    case D3D10_0_DDI_INTERFACE_VERSION:
        if (!pCreateData->pDeviceFuncs) {
            return E_INVALIDARG;
        }
        PopulateD3d10DeviceFuncs(pCreateData->pDeviceFuncs);
        break;
    default:
        return E_NOTIMPL;
    }

    Vc7UmdPopulateDxgiBaseFuncs(pCreateData);

    /* Expose D3D11.1 / WDDM 2.0 / 2.1 / 2.4 Video Device sub-object tables (SubDeviceIDs 2, 3, 5, 6, 7) */
    if (pCreateData->Interface >= D3D11_1_DDI_INTERFACE_VERSION &&
        pCreateData->ppfnRetrieveSubObject != NULL) {
        *pCreateData->ppfnRetrieveSubObject = Vc7RetrieveSubObject;
    }

    /* Initialize WDDM 2.0 paging queue, Node 0 virtual context, monitored fence & 4-slot WC ring */
    if (!dev->KTCallbacks.pfnCreatePagingQueueCb ||
        !dev->KTCallbacks.pfnCreateSynchronizationObject2Cb ||
        (!dev->KTCallbacks.pfnCreateContextVirtualCb &&
         !(dev->HasWddm20UMCallbacks && dev->UMCallbacks.pfnCreateContextVirtualCb))) {
        CleanupDeviceResources(dev);
        return E_NOTIMPL;
    }

    /* 1. Paging queue */
    D3DDDICB_CREATEPAGINGQUEUE cpq;
    memset(&cpq, 0, sizeof(cpq));
    cpq.Priority             = D3DDDI_PAGINGQUEUE_PRIORITY_NORMAL;
    cpq.PhysicalAdapterIndex = 0;
    HRESULT hr = dev->KTCallbacks.pfnCreatePagingQueueCb(dev->hRTDevice.handle, &cpq);
    if (FAILED(hr) || !cpq.hPagingQueue) {
        CleanupDeviceResources(dev);
        return FAILED(hr) ? hr : E_FAIL;
    }
    dev->hPagingQueue      = cpq.hPagingQueue;
    dev->hPagingFence      = cpq.hSyncObject;
    dev->pPagingFenceCpuVa = (volatile UINT64 *)cpq.FenceValueCPUVirtualAddress;

    /* 2. Node 0 (V3D 7.1.6) virtual-addressed context */
    VC7_CONTEXT_PRIV ctxPriv;
    ctxPriv.Magic      = VC7_CTX_PRIV_MAGIC;
    ctxPriv.Version    = VC7_CTX_PRIV_VERSION;
    ctxPriv.EngineMask = VC7_ENGINE_MASK_V3D;
    ctxPriv.Flags      = 0;

    if (dev->HasWddm20UMCallbacks && dev->UMCallbacks.pfnCreateContextVirtualCb) {
        D3DWDDM2_0DDICB_CREATECONTEXTVIRTUAL ccv;
        memset(&ccv, 0, sizeof(ccv));
        ccv.NodeOrdinal           = VC7_NODE_V3D;
        ccv.EngineAffinity        = VC7_ENGINE_MASK_V3D;
        ccv.ContextTypeFlags      = D3DWDDM2_0DDI_CONTEXTTYPE_3D |
                                    D3DWDDM2_0DDI_CONTEXTTYPE_COMPUTE |
                                    D3DWDDM2_0DDI_CONTEXTTYPE_COPY;
        ccv.pPrivateDriverData    = &ctxPriv;
        ccv.PrivateDriverDataSize = sizeof(ctxPriv);
        hr = dev->UMCallbacks.pfnCreateContextVirtualCb(dev->hRTCoreLayer, &ccv);
        if (SUCCEEDED(hr)) {
            dev->hContext = ccv.hContext;
        }
    } else {
        D3DDDICB_CREATECONTEXTVIRTUAL ccv;
        memset(&ccv, 0, sizeof(ccv));
        ccv.NodeOrdinal           = VC7_NODE_V3D;
        ccv.EngineAffinity        = VC7_ENGINE_MASK_V3D;
        ccv.pPrivateDriverData    = &ctxPriv;
        ccv.PrivateDriverDataSize = sizeof(ctxPriv);
        hr = dev->KTCallbacks.pfnCreateContextVirtualCb(dev->hRTDevice.handle, &ccv);
        if (SUCCEEDED(hr)) {
            dev->hContext = ccv.hContext;
        }
    }
    if (FAILED(hr) || !dev->hContext) {
        CleanupDeviceResources(dev);
        return FAILED(hr) ? hr : E_FAIL;
    }

    /* 3. Monitored fence for asynchronous 8-slot ring retirement */
    D3DDDICB_CREATESYNCHRONIZATIONOBJECT2 cso;
    memset(&cso, 0, sizeof(cso));
    cso.Info.Type                          = D3DDDI_MONITORED_FENCE;
    cso.Info.MonitoredFence.InitialFenceValue = 0;
    cso.Info.MonitoredFence.EngineAffinity = VC7_ENGINE_MASK_V3D;
    hr = dev->KTCallbacks.pfnCreateSynchronizationObject2Cb(dev->hRTDevice.handle, &cso);
    if (FAILED(hr) || !cso.hSyncObject) {
        CleanupDeviceResources(dev);
        return FAILED(hr) ? hr : E_FAIL;
    }
    dev->hMonitoredFence = cso.hSyncObject;
    dev->pFenceCpuVa     = (volatile UINT64 *)cso.Info.MonitoredFence.FenceValueCPUVirtualAddress;
    dev->FenceGpuVa      = cso.Info.MonitoredFence.FenceValueGPUVirtualAddress;
    dev->NextFenceValue  = 0;

    /* 4. 8-slot rolling CmdBo (64 KB in Seg 1 LocalVram) + tiered ArenaBo (slots 0..1 eager, 2..7 lazy) */
    dev->TargetArenaBytes = VC7_UMD_ARENA_INIT_BYTES;
    for (UINT32 i = 0; i < VC7_UMD_RING_SLOTS; ++i) {
        hr = Vc7UmdBoCreate(dev, VC7_UMD_CMD_BO_BYTES, Vc7TierWriteCombined,
                            VC7_ALLOC_FLAG_CONTIGUOUS_40BIT, TRUE, TRUE, &dev->Ring[i].CmdBo);
        if (FAILED(hr)) {
            hr = Vc7UmdBoCreate(dev, VC7_UMD_CMD_BO_BYTES, Vc7TierWriteCombined,
                                0, TRUE, TRUE, &dev->Ring[i].CmdBo);
        }
        if (FAILED(hr)) {
            CleanupDeviceResources(dev);
            return hr;
        }
        if (i < VC7_UMD_RING_EAGER_ARENAS) {
            hr = Vc7UmdBoCreate(dev, VC7_UMD_ARENA_INIT_BYTES, Vc7TierWriteCombined,
                                0, TRUE, FALSE, &dev->Ring[i].ArenaBo);
            if (FAILED(hr)) {
                CleanupDeviceResources(dev);
                return hr;
            }
            dev->Ring[i].Arena.CpuBase   = (UINT8 *)dev->Ring[i].ArenaBo.CpuPtr;
            dev->Ring[i].Arena.GpuVaBase = (UINT32)dev->Ring[i].ArenaBo.GpuVa;
            dev->Ring[i].Arena.Capacity  = VC7_UMD_ARENA_INIT_BYTES;
        }
        dev->Ring[i].Arena.Offset     = 0;
        dev->Ring[i].PacketCount      = 0;
        dev->Ring[i].RetireFenceValue = 0;
    }

    /* 5. QmaBo (2 MB) + QtsBo (256 KB -> 1 MB) deferred lazily until first TBDR pass
     *    so pure DXGI/compute/query devices allocate 0 B of tile memory. */

    /* 6. Initial 128 KB persistent QPU ShaderSlab (chains 512 KB slabs on demand) */
    AcquireSRWLockExclusive(&dev->SlabLock);
    hr = Vc7UmdShaderSlabAddLocked(dev, VC7_UMD_SHADER_SLAB_INIT_BYTES);
    ReleaseSRWLockExclusive(&dev->SlabLock);
    if (FAILED(hr)) {
        CleanupDeviceResources(dev);
        return hr;
    }

    /* 7. Shared 64 KB QueryPoolBo (1024 x 64B slots: prefer Seg 1 LocalVram for 0-MDL/0-IPI KMD timestamp writes) */
    hr = Vc7UmdBoCreate(dev, VC7_UMD_QUERY_POOL_BYTES, Vc7TierWriteCombined,
                        VC7_ALLOC_FLAG_CONTIGUOUS_40BIT, TRUE, TRUE, &dev->QueryPoolBo);
    if (FAILED(hr)) {
        hr = Vc7UmdBoCreate(dev, VC7_UMD_QUERY_POOL_BYTES, Vc7TierCachedReadback,
                            VC7_ALLOC_FLAG_CPU_READBACK, TRUE, TRUE, &dev->QueryPoolBo);
    }
    if (FAILED(hr)) {
        CleanupDeviceResources(dev);
        return hr;
    }

    /* 8. Shared 4 KB WC DummyBo (fallback UBO/SRV/Sampler/VB + built-in blit point/linear samplers) */
    hr = Vc7UmdBoCreate(dev, VC7_UMD_DUMMY_BO_BYTES, Vc7TierWriteCombined,
                        0, TRUE, TRUE, &dev->DummyBo);
    if (FAILED(hr)) {
        CleanupDeviceResources(dev);
        return hr;
    }
    {
        UINT8 *d = (UINT8 *)dev->DummyBo.CpuPtr;
        const float border0[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
        (void)Vc7V3dPackSamplerState71(
            true, true, true,
            VC7_WRAP_CLAMP, VC7_WRAP_CLAMP, VC7_WRAP_CLAMP,
            0.0f, 15.0f, 0.0f, border0, d + VC7_DUMMY_SAMP_POINT_OFF);
        (void)Vc7V3dPackSamplerState71(
            false, false, true,
            VC7_WRAP_CLAMP, VC7_WRAP_CLAMP, VC7_WRAP_CLAMP,
            0.0f, 15.0f, 0.0f, border0, d + VC7_DUMMY_SAMP_LINEAR_OFF);
        VC7_IMAGE_LAYOUT dummyLay;
        if (Vc7V3dComputeImageLayoutEx(1u, 1u, 1u, 1u, false, VC7_FMT_R8G8B8A8_UNORM, true, &dummyLay)) {
            (void)Vc7V3dPackTextureState71(
                &dummyLay, (UINT32)(dev->DummyBo.GpuVa + VC7_DUMMY_TEX_DATA_OFF),
                0u, 1u, d + VC7_DUMMY_TEX_STATE_OFF);
        }
        Vc7UmdWcWriteBarrier();
    }

    /* Query KMD async HEVC per-slice DetileBind gate capability once per adapter (Low-IL / AppContainer safe) */
    if (!adapter->KmdAsyncHevcGateProbed) {
        BOOL hasAsyncSliceGate = FALSE;
        if (adapter->HasV2Info &&
            (adapter->Info.FeatureFlags & VC7_FEAT_HEVC_NODE1) != 0u &&
            dev->KTCallbacks.pfnEscapeCb != NULL) {
            struct {
                UINT32 Magic;
                UINT32 Version;
                UINT32 Op;
                UINT32 Reserved;
                UINT64 MetaGpuVa;
                UINT32 TagWords[4];
            } capPkt;
            static_assert(sizeof(capPkt) == 40, "capPkt must match VC7_SEG1_SAND_TAG_ESCAPE");
            memset(&capPkt, 0, sizeof(capPkt));
            capPkt.Magic     = 0x56433745u; /* VC7_ESCAPE_MAGIC */
            capPkt.Version   = 1u;          /* VC7_ESCAPE_VERSION */
            capPkt.Op        = 13u;         /* Vc7EscapeQuerySeg1SandTag */
            capPkt.Reserved  = 4u;          /* VC7_SEG1_ESC_QUERY_KMD_CAPS */
            capPkt.MetaGpuVa = 0ull;

            D3DDDICB_ESCAPE esc;
            memset(&esc, 0, sizeof(esc));
            esc.hDevice               = dev->hRTDevice.handle;
            esc.pPrivateDriverData    = &capPkt;
            esc.PrivateDriverDataSize = sizeof(capPkt);
            if (SUCCEEDED(dev->KTCallbacks.pfnEscapeCb(adapter->hRTAdapter.handle, &esc)) &&
                (capPkt.TagWords[0] & 0x1u /* VC7_DIAG_CAP_HEVC_ASYNC_SLICE_GATE */) != 0u) {
                hasAsyncSliceGate = TRUE;
            }
        }
        adapter->KmdHasAsyncHevcSliceGate = hasAsyncSliceGate;
        adapter->KmdAsyncHevcGateProbed   = TRUE;
    }
    dev->KmdHasAsyncHevcSliceGate = adapter->KmdHasAsyncHevcSliceGate;

    dev->CurRingSlot     = 0;
    dev->ArenaEpoch      = 1ull;
    dev->RingInitialized = TRUE;
    Vc7UmdTraceInit(dev);
    return S_OK;
}

extern "C" VOID APIENTRY Vc7DestroyDevice(D3D10DDI_HDEVICE hDevice)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC) {
        return;
    }

    CleanupDeviceResources(dev);
    dev->Magic = 0;
}
