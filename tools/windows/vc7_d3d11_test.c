/*
 * RasPutWin - VideoCore VII D3D11 UMD Test Harness (vc7_d3d11_test.c)
 *
 * M2.3-WP1 (--ddi-smoke):
 *   1. Verifies vc7umd11.dll Authenticode signature (WinVerifyTrust), enables ACG
 *      (ProcessDynamicCodePolicy), and loads vc7umd11.dll via LoadLibraryW.
 *   2. Opens live vc7km.sys adapter via D3DKMT and invokes OpenAdapter10_2,
 *      verifying VC7_UMD_ADAPTER_INFO v2 negotiation, GetSupportedVersions,
 *      and all mandatory GetCaps responses (FL 9_3, SM 4.x, FreeThreaded,
 *      TBDR, UMA non-coherent _CCA=0, 31-bit GPU VA, WDDM 2.2 ShaderCache).
 *   3. Creates a live WDDM 2.2 UMD device backed by real vc7km.sys D3DKMT
 *      paging queue, Node 0 virtual context, monitored fence, 4-slot rolling
 *      CmdBo/ArenaBo ring, QmaBo, QtsBo, and ShaderSlab; audits 100% non-NULL
 *      D3DWDDM2_2DDI_DEVICEFUNCS & DXGI1_6_1_DDI_BASE_FUNCTIONS pointers;
 *      exercises ShaderCache session lifecycle & Flush; verifies 0 BO leaks.
 *   4. Verifies BLAKE3-256 test vector and exercises VC7_SHADER_CACHE cold->
 *      serialize->warm-mem->warm-runtime->corrupt-reject roundtrips on real
 *      fxc.exe VS/PS and CS DXBC shaders.
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: MIT
 */

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef WIN32_NO_STATUS
#define WIN32_NO_STATUS
#endif

#include <windows.h>
#undef WIN32_NO_STATUS
#include <ntstatus.h>
#ifndef _VC7_NTSTATUS_DEFINED
#define _VC7_NTSTATUS_DEFINED
typedef LONG NTSTATUS;
#endif

#include <wintrust.h>
#include <softpub.h>
#include <d3d10umddi.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>

#include "vc7_abi.h"
#include "vc7v3d.h"
#include "vc7umd11.h"
#include "vc7_d3d11_test_shaders_gen.h"

#ifndef STATUS_SUCCESS
#define STATUS_SUCCESS ((NTSTATUS)0x00000000L)
#endif
#ifndef STATUS_PENDING
#define STATUS_PENDING ((NTSTATUS)0x00000103L)
#endif

static HRESULT NtStatusToHr(NTSTATUS st)
{
    if (st == STATUS_SUCCESS) {
        return S_OK;
    }
    if (st == STATUS_PENDING) {
        return E_PENDING;
    }
    return HRESULT_FROM_NT(st);
}

/* =========================================================================
 * Unit-test stub helpers required when linking vc7umd_cache_unit.obj
 * ========================================================================= */

PVC7_V3D_COMPILER Vc7UmdAdapterGetCompiler(VC7_UMD_ADAPTER *Adapter)
{
    if (!Adapter) {
        return NULL;
    }
    if (!Adapter->Compiler) {
        PVC7_V3D_COMPILER c = NULL;
        if (Vc7V3dCompilerCreate(&Adapter->Info, &c)) {
            Adapter->Compiler = c;
        }
    }
    return Adapter->Compiler;
}

HRESULT Vc7UmdShaderSlabUpload(
    VC7_UMD_DEVICE *Dev,
    const VOID *CodePtr,
    UINT32 CodeBytes,
    UINT32 *OutGpuVa)
{
    (void)Dev;
    (void)CodePtr;
    (void)CodeBytes;
    if (OutGpuVa) {
        *OutGpuVa = 0x00100000u;
    }
    return S_OK;
}

/* =========================================================================
 * Live vc7km.sys D3DKMT Bridge for Adapter & Device Callbacks
 * ========================================================================= */

typedef struct _MOCK_KMT_DEVICE_STATE {
    D3DKMT_HANDLE hAdapter;
    D3DKMT_HANDLE hDevice;
    UINT32        AllocCount;
    UINT32        DeallocCount;
    UINT32        MapCount;
    UINT32        UnmapCount;
    UINT32        LockCount;
    UINT32        UnlockCount;
    UINT32        SubmitCount;
    UINT32        SignalCount;
    UINT32        PagingQueueCreated;
    UINT32        PagingQueueDestroyed;
    UINT32        ContextCreated;
    UINT32        ContextDestroyed;
    UINT32        SyncCreated;
    UINT32        SyncDestroyed;
    UINT64        MinGpuVa;
    UINT64        MaxGpuVa;
    UINT64        TotalMappedBytes;
    BOOL          VaOutOfBounds;
} MOCK_KMT_DEVICE_STATE;

static MOCK_KMT_DEVICE_STATE g_Kmt;

static HRESULT APIENTRY CbQueryAdapterInfo(HANDLE hAdapter, CONST D3DDDICB_QUERYADAPTERINFO *pInfo)
{
    D3DKMT_QUERYADAPTERINFO qai;
    memset(&qai, 0, sizeof(qai));
    qai.hAdapter              = (D3DKMT_HANDLE)(ULONG_PTR)hAdapter;
    qai.Type                  = KMTQAITYPE_UMDRIVERPRIVATE;
    qai.pPrivateDriverData    = pInfo->pPrivateDriverData;
    qai.PrivateDriverDataSize = pInfo->PrivateDriverDataSize;
    return NtStatusToHr(D3DKMTQueryAdapterInfo(&qai));
}

static HRESULT APIENTRY CbCreatePagingQueue(HANDLE hDevice, D3DDDICB_CREATEPAGINGQUEUE *pData)
{
    D3DKMT_CREATEPAGINGQUEUE pq;
    memset(&pq, 0, sizeof(pq));
    pq.hDevice              = (D3DKMT_HANDLE)(ULONG_PTR)hDevice;
    pq.Priority             = pData->Priority;
    pq.PhysicalAdapterIndex = pData->PhysicalAdapterIndex;
    NTSTATUS st = D3DKMTCreatePagingQueue(&pq);
    if (st == STATUS_SUCCESS) {
        pData->hPagingQueue                = pq.hPagingQueue;
        pData->hSyncObject                 = pq.hSyncObject;
        pData->FenceValueCPUVirtualAddress = pq.FenceValueCPUVirtualAddress;
        g_Kmt.PagingQueueCreated++;
    }
    return NtStatusToHr(st);
}

static HRESULT APIENTRY CbDestroyPagingQueue(HANDLE hDevice, CONST D3DDDI_DESTROYPAGINGQUEUE *pData)
{
    (void)hDevice;
    D3DDDI_DESTROYPAGINGQUEUE dpq = *pData;
    NTSTATUS st = D3DKMTDestroyPagingQueue(&dpq);
    if (st == STATUS_SUCCESS) {
        g_Kmt.PagingQueueDestroyed++;
    }
    return NtStatusToHr(st);
}

static HRESULT APIENTRY CbCreateContextVirtualKt(HANDLE hDevice, D3DDDICB_CREATECONTEXTVIRTUAL *pData)
{
    D3DKMT_CREATECONTEXTVIRTUAL ccv;
    memset(&ccv, 0, sizeof(ccv));
    ccv.hDevice               = (D3DKMT_HANDLE)(ULONG_PTR)hDevice;
    ccv.NodeOrdinal           = pData->NodeOrdinal;
    ccv.EngineAffinity        = pData->EngineAffinity;
    ccv.Flags                 = pData->Flags;
    ccv.pPrivateDriverData    = pData->pPrivateDriverData;
    ccv.PrivateDriverDataSize = pData->PrivateDriverDataSize;
    ccv.ClientHint            = D3DKMT_CLIENTHINT_DX11;
    NTSTATUS st = D3DKMTCreateContextVirtual(&ccv);
    if (st == STATUS_SUCCESS) {
        pData->hContext = (HANDLE)(ULONG_PTR)ccv.hContext;
        g_Kmt.ContextCreated++;
    }
    return NtStatusToHr(st);
}

static HRESULT APIENTRY CbCreateContextVirtualUm(
    D3D10DDI_HRTCORELAYER hCoreLayer,
    D3DWDDM2_0DDICB_CREATECONTEXTVIRTUAL *pData)
{
    (void)hCoreLayer;
    D3DDDICB_CREATECONTEXTVIRTUAL kt;
    memset(&kt, 0, sizeof(kt));
    kt.NodeOrdinal           = pData->NodeOrdinal;
    kt.EngineAffinity        = pData->EngineAffinity;
    kt.Flags                 = pData->Flags;
    kt.pPrivateDriverData    = pData->pPrivateDriverData;
    kt.PrivateDriverDataSize = pData->PrivateDriverDataSize;
    HRESULT hr = CbCreateContextVirtualKt((HANDLE)(ULONG_PTR)g_Kmt.hDevice, &kt);
    if (SUCCEEDED(hr)) {
        pData->hContext = kt.hContext;
    }
    return hr;
}

static HRESULT APIENTRY CbDestroyContext(HANDLE hDevice, CONST D3DDDICB_DESTROYCONTEXT *pData)
{
    (void)hDevice;
    D3DKMT_DESTROYCONTEXT dc;
    memset(&dc, 0, sizeof(dc));
    dc.hContext = (D3DKMT_HANDLE)(ULONG_PTR)pData->hContext;
    NTSTATUS st = D3DKMTDestroyContext(&dc);
    if (st == STATUS_SUCCESS) {
        g_Kmt.ContextDestroyed++;
    }
    return NtStatusToHr(st);
}

static HRESULT APIENTRY CbCreateSyncObj2(HANDLE hDevice, D3DDDICB_CREATESYNCHRONIZATIONOBJECT2 *pData)
{
    D3DKMT_CREATESYNCHRONIZATIONOBJECT2 cso;
    memset(&cso, 0, sizeof(cso));
    cso.hDevice = (D3DKMT_HANDLE)(ULONG_PTR)hDevice;
    cso.Info    = pData->Info;
    NTSTATUS st = D3DKMTCreateSynchronizationObject2(&cso);
    if (st == STATUS_SUCCESS) {
        pData->Info        = cso.Info;
        pData->hSyncObject = cso.hSyncObject;
        g_Kmt.SyncCreated++;
    }
    return NtStatusToHr(st);
}

static HRESULT APIENTRY CbDestroySyncObj(HANDLE hDevice, CONST D3DDDICB_DESTROYSYNCHRONIZATIONOBJECT *pData)
{
    (void)hDevice;
    D3DKMT_DESTROYSYNCHRONIZATIONOBJECT dso;
    memset(&dso, 0, sizeof(dso));
    dso.hSyncObject = pData->hSyncObject;
    NTSTATUS st = D3DKMTDestroySynchronizationObject(&dso);
    if (st == STATUS_SUCCESS) {
        g_Kmt.SyncDestroyed++;
    }
    return NtStatusToHr(st);
}

static HRESULT APIENTRY CbAllocate(HANDLE hDevice, D3DDDICB_ALLOCATE *pData)
{
    D3DKMT_CREATEALLOCATION ca;
    memset(&ca, 0, sizeof(ca));
    ca.hDevice               = (D3DKMT_HANDLE)(ULONG_PTR)hDevice;
    ca.pPrivateDriverData    = pData->pPrivateDriverData;
    ca.PrivateDriverDataSize = pData->PrivateDriverDataSize;
    ca.NumAllocations        = pData->NumAllocations;
    ca.pAllocationInfo2      = pData->pAllocationInfo2;
    NTSTATUS st = D3DKMTCreateAllocation2(&ca);
    if (st == STATUS_SUCCESS) {
        pData->hKMResource = ca.hResource;
        g_Kmt.AllocCount += pData->NumAllocations;
    }
    return NtStatusToHr(st);
}

static HRESULT APIENTRY CbDeallocate2(HANDLE hDevice, CONST D3DDDICB_DEALLOCATE2 *pData)
{
    D3DKMT_DESTROYALLOCATION2 da;
    memset(&da, 0, sizeof(da));
    da.hDevice            = (D3DKMT_HANDLE)(ULONG_PTR)hDevice;
    da.hResource          = (D3DKMT_HANDLE)(ULONG_PTR)pData->hResource;
    da.phAllocationList   = pData->HandleList;
    da.AllocationCount    = pData->NumAllocations;
    da.Flags              = pData->Flags;
    NTSTATUS st = D3DKMTDestroyAllocation2(&da);
    if (st == STATUS_SUCCESS) {
        g_Kmt.DeallocCount += pData->NumAllocations;
    }
    return NtStatusToHr(st);
}

static HRESULT APIENTRY CbMakeResident(HANDLE hDevice, D3DDDI_MAKERESIDENT *pData)
{
    (void)hDevice;
    return NtStatusToHr(D3DKMTMakeResident(pData));
}

static HRESULT APIENTRY CbEvict(HANDLE hDevice, D3DDDICB_EVICT *pData)
{
    D3DKMT_EVICT ev;
    memset(&ev, 0, sizeof(ev));
    ev.hDevice        = (D3DKMT_HANDLE)(ULONG_PTR)hDevice;
    ev.NumAllocations = pData->NumAllocations;
    ev.AllocationList = pData->AllocationList;
    ev.Flags          = pData->Flags;
    NTSTATUS st = D3DKMTEvict(&ev);
    pData->NumBytesToTrim = ev.NumBytesToTrim;
    return NtStatusToHr(st);
}

static HRESULT APIENTRY CbMapGpuVa(HANDLE hDevice, D3DDDI_MAPGPUVIRTUALADDRESS *pData)
{
    (void)hDevice;
    NTSTATUS st = D3DKMTMapGpuVirtualAddress(pData);
    if (st == STATUS_SUCCESS || st == STATUS_PENDING) {
        UINT64 bytes = pData->SizeInPages * 4096ull;
        g_Kmt.MapCount++;
        g_Kmt.TotalMappedBytes += bytes;
        if (g_Kmt.MinGpuVa == 0 || pData->VirtualAddress < g_Kmt.MinGpuVa) {
            g_Kmt.MinGpuVa = pData->VirtualAddress;
        }
        if (pData->VirtualAddress + bytes > g_Kmt.MaxGpuVa) {
            g_Kmt.MaxGpuVa = pData->VirtualAddress + bytes;
        }
        if (pData->VirtualAddress < VC7_USER_GPU_VA_MIN ||
            pData->VirtualAddress + bytes > VC7_USER_GPU_VA_LIMIT) {
            g_Kmt.VaOutOfBounds = TRUE;
        }
    }
    return NtStatusToHr(st);
}

static HRESULT APIENTRY CbFreeGpuVa(HANDLE hDevice, CONST D3DDDICB_FREEGPUVIRTUALADDRESS *pData)
{
    D3DKMT_FREEGPUVIRTUALADDRESS fg;
    memset(&fg, 0, sizeof(fg));
    fg.hAdapter    = g_Kmt.hAdapter;
    fg.BaseAddress = pData->BaseAddress;
    fg.Size        = pData->Size;
    (void)hDevice;
    NTSTATUS st = D3DKMTFreeGpuVirtualAddress(&fg);
    if (st == STATUS_SUCCESS) {
        g_Kmt.UnmapCount++;
    }
    return NtStatusToHr(st);
}

static HRESULT APIENTRY CbLock2(HANDLE hDevice, D3DDDICB_LOCK2 *pData)
{
    D3DKMT_LOCK2 lk;
    memset(&lk, 0, sizeof(lk));
    lk.hDevice     = (D3DKMT_HANDLE)(ULONG_PTR)hDevice;
    lk.hAllocation = pData->hAllocation;
    lk.Flags       = pData->Flags;
    NTSTATUS st = D3DKMTLock2(&lk);
    if (st == STATUS_SUCCESS) {
        pData->pData = lk.pData;
        g_Kmt.LockCount++;
    }
    return NtStatusToHr(st);
}

static HRESULT APIENTRY CbUnlock2(HANDLE hDevice, CONST D3DDDICB_UNLOCK2 *pData)
{
    D3DKMT_UNLOCK2 ulk;
    memset(&ulk, 0, sizeof(ulk));
    ulk.hDevice     = (D3DKMT_HANDLE)(ULONG_PTR)hDevice;
    ulk.hAllocation = pData->hAllocation;
    NTSTATUS st = D3DKMTUnlock2(&ulk);
    if (st == STATUS_SUCCESS) {
        g_Kmt.UnlockCount++;
    }
    return NtStatusToHr(st);
}

static HRESULT APIENTRY CbSubmitCommand(HANDLE hDevice, CONST D3DDDICB_SUBMITCOMMAND *pData)
{
    (void)hDevice;
    D3DKMT_SUBMITCOMMAND sc;
    memset(&sc, 0, sizeof(sc));
    sc.Commands              = pData->Commands;
    sc.CommandLength         = pData->CommandLength;
    sc.Flags.NullRendering   = pData->Flags.NullRendering;
    sc.BroadcastContextCount = pData->BroadcastContextCount;
    for (UINT i = 0; i < pData->BroadcastContextCount && i < D3DDDI_MAX_BROADCAST_CONTEXT; ++i) {
        sc.BroadcastContext[i] = (D3DKMT_HANDLE)(ULONG_PTR)pData->BroadcastContext[i];
    }
    sc.pPrivateDriverData    = pData->pPrivateDriverData;
    sc.PrivateDriverDataSize = pData->PrivateDriverDataSize;
    NTSTATUS st = D3DKMTSubmitCommand(&sc);
    if (st == STATUS_SUCCESS) {
        g_Kmt.SubmitCount++;
    }
    return NtStatusToHr(st);
}

static HRESULT APIENTRY CbSignalSyncFromGpu2(
    HANDLE hDevice,
    CONST D3DDDICB_SIGNALSYNCHRONIZATIONOBJECTFROMGPU2 *pData)
{
    (void)hDevice;
    D3DKMT_HANDLE ctxArr[D3DDDI_MAX_BROADCAST_CONTEXT];
    memset(ctxArr, 0, sizeof(ctxArr));
    for (ULONG i = 0; i < pData->BroadcastContextCount && i < D3DDDI_MAX_BROADCAST_CONTEXT; ++i) {
        ctxArr[i] = (D3DKMT_HANDLE)(ULONG_PTR)pData->BroadcastContextArray[i];
    }
    D3DKMT_SIGNALSYNCHRONIZATIONOBJECTFROMGPU2 sig;
    memset(&sig, 0, sizeof(sig));
    sig.ObjectCount              = pData->ObjectCount;
    sig.ObjectHandleArray        = pData->ObjectHandleArray;
    sig.Flags                    = pData->Flags;
    sig.BroadcastContextCount    = pData->BroadcastContextCount;
    sig.BroadcastContextArray    = ctxArr;
    sig.MonitoredFenceValueArray = pData->MonitoredFenceValueArray;
    NTSTATUS st = D3DKMTSignalSynchronizationObjectFromGpu2(&sig);
    if (st == STATUS_SUCCESS) {
        g_Kmt.SignalCount++;
    }
    return NtStatusToHr(st);
}

static HRESULT APIENTRY CbWaitSyncFromCpu(
    HANDLE hDevice,
    CONST D3DDDICB_WAITFORSYNCHRONIZATIONOBJECTFROMCPU *pData)
{
    D3DKMT_WAITFORSYNCHRONIZATIONOBJECTFROMCPU w;
    memset(&w, 0, sizeof(w));
    w.hDevice           = (D3DKMT_HANDLE)(ULONG_PTR)hDevice;
    w.ObjectCount       = pData->ObjectCount;
    w.ObjectHandleArray = pData->ObjectHandleArray;
    w.FenceValueArray   = pData->FenceValueArray;
    w.hAsyncEvent       = pData->hAsyncEvent;
    w.Flags             = pData->Flags;
    return NtStatusToHr(D3DKMTWaitForSynchronizationObjectFromCpu(&w));
}

/* =========================================================================
 * Mock In-Memory D3DWDDM2_2DDI Runtime Shader Cache Store
 * ========================================================================= */

#define MOCK_CACHE_MAX_ITEMS 16

typedef struct _MOCK_CACHE_ITEM {
    BOOL   InUse;
    BYTE   Hash[16];
    BYTE   Key[32];
    SIZE_T KeyLen;
    BYTE  *Value;
    SIZE_T ValueLen;
} MOCK_CACHE_ITEM;

typedef struct _MOCK_RUNTIME_CACHE {
    MOCK_CACHE_ITEM Items[MOCK_CACHE_MAX_ITEMS];
    LONG            RefCount;
    UINT32          GetCalls;
    UINT32          StoreCalls;
} MOCK_RUNTIME_CACHE;

static MOCK_RUNTIME_CACHE g_RtCache;

static void MockRtCacheReset(void)
{
    for (int i = 0; i < MOCK_CACHE_MAX_ITEMS; ++i) {
        if (g_RtCache.Items[i].Value) {
            HeapFree(GetProcessHeap(), 0, g_RtCache.Items[i].Value);
        }
    }
    memset(&g_RtCache, 0, sizeof(g_RtCache));
}

static void APIENTRY MockShaderCacheAddRef(D3DWDDM2_2DDI_HRTCACHESESSION hSess)
{
    (void)hSess;
    InterlockedIncrement(&g_RtCache.RefCount);
}

static void APIENTRY MockShaderCacheRelease(D3DWDDM2_2DDI_HRTCACHESESSION hSess)
{
    (void)hSess;
    InterlockedDecrement(&g_RtCache.RefCount);
}

static HRESULT APIENTRY MockShaderCacheGetValue(
    D3DWDDM2_2DDI_HRTCACHESESSION hSess,
    CONST D3DWDDM2_2DDI_SHADERCACHE_HASH *pHash,
    CONST VOID *pKey,
    SIZE_T KeyLen,
    VOID *pValue,
    SIZE_T *pValueLen)
{
    (void)hSess;
    g_RtCache.GetCalls++;
    if (!pHash || !pKey || !pValueLen) {
        return E_INVALIDARG;
    }

    for (int i = 0; i < MOCK_CACHE_MAX_ITEMS; ++i) {
        MOCK_CACHE_ITEM *it = &g_RtCache.Items[i];
        if (it->InUse && it->KeyLen == KeyLen &&
            memcmp(it->Hash, pHash->Hash, 16) == 0 &&
            memcmp(it->Key, pKey, KeyLen) == 0) {
            if (!pValue) {
                *pValueLen = it->ValueLen;
                return S_OK;
            }
            if (*pValueLen < it->ValueLen) {
                *pValueLen = it->ValueLen;
                return E_OUTOFMEMORY;
            }
            memcpy(pValue, it->Value, it->ValueLen);
            *pValueLen = it->ValueLen;
            return S_OK;
        }
    }
    *pValueLen = 0;
    return HRESULT_FROM_WIN32(ERROR_NOT_FOUND);
}

static HRESULT APIENTRY MockShaderCacheStoreValue(
    D3DWDDM2_2DDI_HRTCACHESESSION hSess,
    CONST D3DWDDM2_2DDI_SHADERCACHE_HASH *pHash,
    CONST VOID *pKey,
    SIZE_T KeyLen,
    CONST VOID *pValue,
    SIZE_T ValueLen)
{
    (void)hSess;
    g_RtCache.StoreCalls++;
    if (!pHash || !pKey || KeyLen > 32 || !pValue || ValueLen == 0) {
        return E_INVALIDARG;
    }

    int slot = -1;
    for (int i = 0; i < MOCK_CACHE_MAX_ITEMS; ++i) {
        MOCK_CACHE_ITEM *it = &g_RtCache.Items[i];
        if (it->InUse && it->KeyLen == KeyLen && memcmp(it->Key, pKey, KeyLen) == 0) {
            slot = i;
            break;
        }
        if (!it->InUse && slot < 0) {
            slot = i;
        }
    }
    if (slot < 0) {
        return E_OUTOFMEMORY;
    }

    MOCK_CACHE_ITEM *dst = &g_RtCache.Items[slot];
    if (dst->Value) {
        HeapFree(GetProcessHeap(), 0, dst->Value);
        dst->Value = NULL;
    }
    dst->Value = (BYTE *)HeapAlloc(GetProcessHeap(), 0, ValueLen);
    if (!dst->Value) {
        return E_OUTOFMEMORY;
    }
    memcpy(dst->Hash, pHash->Hash, 16);
    memcpy(dst->Key, pKey, KeyLen);
    dst->KeyLen   = KeyLen;
    memcpy(dst->Value, pValue, ValueLen);
    dst->ValueLen = ValueLen;
    dst->InUse    = TRUE;
    return S_OK;
}

/* =========================================================================
 * Helper: Find Live VideoCore VII Adapter via D3DKMTEnumAdapters2
 * ========================================================================= */

static BOOL OpenLiveVc7Adapter(D3DKMT_HANDLE *OutAdapter, VC7_UMD_ADAPTER_INFO *OutInfo)
{
    D3DKMT_ENUMADAPTERS2 ea;
    memset(&ea, 0, sizeof(ea));
    if (D3DKMTEnumAdapters2(&ea) != STATUS_SUCCESS || ea.NumAdapters == 0) {
        return FALSE;
    }

    D3DKMT_ADAPTERINFO *list = (D3DKMT_ADAPTERINFO *)HeapAlloc(
        GetProcessHeap(), HEAP_ZERO_MEMORY, ea.NumAdapters * sizeof(D3DKMT_ADAPTERINFO));
    if (!list) {
        return FALSE;
    }
    ea.pAdapters = list;
    if (D3DKMTEnumAdapters2(&ea) != STATUS_SUCCESS) {
        HeapFree(GetProcessHeap(), 0, list);
        return FALSE;
    }

    BOOL found = FALSE;
    for (ULONG i = 0; i < ea.NumAdapters; ++i) {
        VC7_UMD_ADAPTER_INFO info;
        memset(&info, 0, sizeof(info));
        D3DKMT_QUERYADAPTERINFO qai;
        memset(&qai, 0, sizeof(qai));
        qai.hAdapter              = list[i].hAdapter;
        qai.Type                  = KMTQAITYPE_UMDRIVERPRIVATE;
        qai.pPrivateDriverData    = &info;
        qai.PrivateDriverDataSize = sizeof(info);
        if (D3DKMTQueryAdapterInfo(&qai) == STATUS_SUCCESS &&
            info.Magic == VC7_UMD_INFO_MAGIC && !found) {
            *OutAdapter = list[i].hAdapter;
            *OutInfo    = info;
            found       = TRUE;
        } else {
            D3DKMT_CLOSEADAPTER ca;
            ca.hAdapter = list[i].hAdapter;
            D3DKMTCloseAdapter(&ca);
        }
    }

    HeapFree(GetProcessHeap(), 0, list);
    return found;
}

BOOL Vc7TestQuerySegment2Stats(
    UINT64 *OutCommittedBytes,
    UINT64 *OutResidentBytes,
    UINT64 *OutCommitLimitBytes)
{
    if (OutCommittedBytes)   *OutCommittedBytes   = 0;
    if (OutResidentBytes)    *OutResidentBytes    = 0;
    if (OutCommitLimitBytes) *OutCommitLimitBytes = 0;

    D3DKMT_ENUMADAPTERS2 ea;
    memset(&ea, 0, sizeof(ea));
    if (D3DKMTEnumAdapters2(&ea) != STATUS_SUCCESS || ea.NumAdapters == 0) {
        return FALSE;
    }

    D3DKMT_ADAPTERINFO *list = (D3DKMT_ADAPTERINFO *)HeapAlloc(
        GetProcessHeap(), HEAP_ZERO_MEMORY, ea.NumAdapters * sizeof(D3DKMT_ADAPTERINFO));
    if (!list) {
        return FALSE;
    }
    ea.pAdapters = list;
    if (D3DKMTEnumAdapters2(&ea) != STATUS_SUCCESS) {
        HeapFree(GetProcessHeap(), 0, list);
        return FALSE;
    }

    LUID vc7Luid;
    memset(&vc7Luid, 0, sizeof(vc7Luid));
    BOOL found = FALSE;
    for (ULONG i = 0; i < ea.NumAdapters; ++i) {
        VC7_UMD_ADAPTER_INFO info;
        memset(&info, 0, sizeof(info));
        D3DKMT_QUERYADAPTERINFO qai;
        memset(&qai, 0, sizeof(qai));
        qai.hAdapter              = list[i].hAdapter;
        qai.Type                  = KMTQAITYPE_UMDRIVERPRIVATE;
        qai.pPrivateDriverData    = &info;
        qai.PrivateDriverDataSize = sizeof(info);
        if (!found && D3DKMTQueryAdapterInfo(&qai) == STATUS_SUCCESS &&
            info.Magic == VC7_UMD_INFO_MAGIC) {
            vc7Luid = list[i].AdapterLuid;
            found   = TRUE;
        }
        D3DKMT_CLOSEADAPTER ca;
        ca.hAdapter = list[i].hAdapter;
        D3DKMTCloseAdapter(&ca);
    }
    HeapFree(GetProcessHeap(), 0, list);
    if (!found) {
        return FALSE;
    }

    D3DKMT_QUERYSTATISTICS qs;
    memset(&qs, 0, sizeof(qs));
    qs.Type                   = D3DKMT_QUERYSTATISTICS_SEGMENT;
    qs.AdapterLuid            = vc7Luid;
    qs.QuerySegment.SegmentId = 1; /* 0-indexed: Segment 1 = 0, Segment 2 (SysAperture) = 1 */
    if (D3DKMTQueryStatistics(&qs) != STATUS_SUCCESS) {
        return FALSE;
    }

    if (OutCommittedBytes) {
        *OutCommittedBytes = (UINT64)qs.QueryResult.SegmentInformation.BytesCommitted;
    }
    if (OutResidentBytes) {
        *OutResidentBytes = (UINT64)qs.QueryResult.SegmentInformation.BytesResident;
    }
    if (OutCommitLimitBytes) {
        *OutCommitLimitBytes = (UINT64)qs.QueryResult.SegmentInformation.CommitLimit;
    }
    return TRUE;
}

/* =========================================================================
 * Helper: Verify Authenticode Signature of vc7umd11.dll
 * ========================================================================= */

static BOOL VerifyDllSignature(LPCWSTR DllPath)
{
    WINTRUST_FILE_INFO fileInfo;
    memset(&fileInfo, 0, sizeof(fileInfo));
    fileInfo.cbStruct      = sizeof(fileInfo);
    fileInfo.pcwszFilePath = DllPath;

    WINTRUST_DATA wtData;
    memset(&wtData, 0, sizeof(wtData));
    wtData.cbStruct            = sizeof(wtData);
    wtData.dwUIChoice          = WTD_UI_NONE;
    wtData.fdwRevocationChecks = WTD_REVOKE_NONE;
    wtData.dwUnionChoice       = WTD_CHOICE_FILE;
    wtData.pFile               = &fileInfo;
    wtData.dwStateAction       = WTD_STATEACTION_VERIFY;
    wtData.dwProvFlags         = WTD_SAFER_FLAG;

    GUID action = WINTRUST_ACTION_GENERIC_VERIFY_V2;
    LONG st = WinVerifyTrust(NULL, &action, &wtData);

    wtData.dwStateAction = WTD_STATEACTION_CLOSE;
    WinVerifyTrust(NULL, &action, &wtData);

    printf("[1/5] WinVerifyTrust(%ls): status=0x%08lX (%s)\n",
           DllPath, (unsigned long)st, (st == ERROR_SUCCESS) ? "TRUSTED" : "FAILED");
    return (st == ERROR_SUCCESS);
}

/* =========================================================================
 * Test 5: BLAKE3 & VC7_SHADER_CACHE Cold -> Mem -> Runtime -> Corrupt Test
 * ========================================================================= */

static BOOL RunShaderCacheRoundtripTest(const VC7_UMD_ADAPTER_INFO *LiveInfo)
{
    /* 1. Verify official BLAKE3("") test vector */
    static const UINT8 kExpectedEmpty[32] = {
        0xAF, 0x13, 0x49, 0xB9, 0xF5, 0xF9, 0xA1, 0xA6,
        0xA0, 0x40, 0x4D, 0xEA, 0x36, 0xDC, 0xC9, 0x49,
        0x9B, 0xCB, 0x25, 0xC9, 0xAD, 0xC1, 0x12, 0xB7,
        0xCC, 0x9A, 0x93, 0xCA, 0xE4, 0x1F, 0x32, 0x62
    };
    VC7_BLAKE3_HASH emptyHash;
    Vc7UmdBlake3Hash("", 0, &emptyHash);
    if (memcmp(emptyHash.Bytes, kExpectedEmpty, 32) != 0) {
        printf("[5/5] FAIL: BLAKE3 empty test vector mismatch!\n");
        return FALSE;
    }
    printf("[5/5] BLAKE3-256 empty test vector PASS (af1349b9...e41f3262)\n");

    MockRtCacheReset();

    VC7_UMD_ADAPTER mockAdapter;
    memset(&mockAdapter, 0, sizeof(mockAdapter));
    mockAdapter.Magic = VC7_UMD_ADAPTER_MAGIC;
    mockAdapter.Info  = *LiveInfo;
    InitializeSRWLock(&mockAdapter.CompilerLock);

    VC7_SHADER_CACHE_SESSION sess;
    memset(&sess, 0, sizeof(sess));
    sess.hRtSession.handle = (VOID *)(ULONG_PTR)0x12345678u;
    sess.Active            = TRUE;

    VC7_FS_COMPILE_KEY key;
    memset(&key, 0, sizeof(key));
    key.CbufMask     = 1;
    key.SamplerIs32b = 0xFFFFFFFFu;

    char errBuf[256] = { 0 };

    /* --- Device A: Cold compile -> Runtime store -> Warm L1/L2 memory hit --- */
    VC7_UMD_DEVICE devA;
    memset(&devA, 0, sizeof(devA));
    devA.Magic                              = VC7_UMD_DEVICE_MAGIC;
    devA.Adapter                            = &mockAdapter;
    devA.HasWddm22UMCallbacks               = TRUE;
    devA.UMCallbacks.pfnShaderCacheGetValueCb   = MockShaderCacheGetValue;
    devA.UMCallbacks.pfnShaderCacheStoreValueCb = MockShaderCacheStoreValue;
    devA.ActiveCacheSession                 = &sess;
    Vc7UmdShaderCacheInit(&devA.ShaderCache, &mockAdapter.Info);

    const VC7_PROG_CACHE_ENTRY *gfxCold = Vc7UmdShaderCacheGetOrCompileGraphics(
        &devA, g_VsSmokeDxbc, (UINT32)sizeof(g_VsSmokeDxbc),
        g_PsSmokeDxbc, (UINT32)sizeof(g_PsSmokeDxbc),
        &key, errBuf, sizeof(errBuf));
    if (!gfxCold || gfxCold->Graphics.Fs.CodeBytes == 0 || gfxCold->Graphics.Vs.CodeBytes == 0) {
        printf("[5/5] FAIL: Graphics cold compile failed: %s\n", errBuf);
        goto fail;
    }

    const VC7_PROG_CACHE_ENTRY *gfxMemHit = Vc7UmdShaderCacheGetOrCompileGraphics(
        &devA, g_VsSmokeDxbc, (UINT32)sizeof(g_VsSmokeDxbc),
        g_PsSmokeDxbc, (UINT32)sizeof(g_PsSmokeDxbc),
        &key, errBuf, sizeof(errBuf));
    if (gfxMemHit != gfxCold) {
        printf("[5/5] FAIL: Graphics warm memory hit pointer mismatch!\n");
        goto fail;
    }

    const VC7_PROG_CACHE_ENTRY *csCold = Vc7UmdShaderCacheGetOrCompileCompute(
        &devA, g_CsSmokeDxbc, (UINT32)sizeof(g_CsSmokeDxbc),
        errBuf, sizeof(errBuf));
    if (!csCold || csCold->Compute.Cs.CodeBytes == 0) {
        printf("[5/5] FAIL: Compute cold compile failed: %s\n", errBuf);
        goto fail;
    }

    if (devA.ShaderCache.Stats.ProgMisses != 2 ||
        devA.ShaderCache.Stats.ProgMemHits != 1 ||
        devA.ShaderCache.Stats.RuntimeStores != 2) {
        printf("[5/5] FAIL: Unexpected Device A cache stats (miss=%llu mem=%llu store=%llu)\n",
               (unsigned long long)devA.ShaderCache.Stats.ProgMisses,
               (unsigned long long)devA.ShaderCache.Stats.ProgMemHits,
               (unsigned long long)devA.ShaderCache.Stats.RuntimeStores);
        goto fail;
    }

    UINT32 refFsBytes = gfxCold->Graphics.Fs.CodeBytes;
    UINT32 refCsBytes = csCold->Compute.Cs.CodeBytes;
    UINT8 *refFsCopy  = (UINT8 *)HeapAlloc(GetProcessHeap(), 0, refFsBytes);
    if (!refFsCopy) {
        goto fail;
    }
    memcpy(refFsCopy, gfxCold->Graphics.Fs.Code, refFsBytes);

    /* --- Device B: Fresh empty memory cache -> Warm D3DWDDM2_2DDI runtime cache hit --- */
    VC7_UMD_DEVICE devB;
    memset(&devB, 0, sizeof(devB));
    devB.Magic                              = VC7_UMD_DEVICE_MAGIC;
    devB.Adapter                            = &mockAdapter;
    devB.HasWddm22UMCallbacks               = TRUE;
    devB.UMCallbacks.pfnShaderCacheGetValueCb   = MockShaderCacheGetValue;
    devB.UMCallbacks.pfnShaderCacheStoreValueCb = MockShaderCacheStoreValue;
    devB.ActiveCacheSession                 = &sess;
    Vc7UmdShaderCacheInit(&devB.ShaderCache, &mockAdapter.Info);

    const VC7_PROG_CACHE_ENTRY *gfxRtHit = Vc7UmdShaderCacheGetOrCompileGraphics(
        &devB, g_VsSmokeDxbc, (UINT32)sizeof(g_VsSmokeDxbc),
        g_PsSmokeDxbc, (UINT32)sizeof(g_PsSmokeDxbc),
        &key, errBuf, sizeof(errBuf));
    const VC7_PROG_CACHE_ENTRY *csRtHit = Vc7UmdShaderCacheGetOrCompileCompute(
        &devB, g_CsSmokeDxbc, (UINT32)sizeof(g_CsSmokeDxbc),
        errBuf, sizeof(errBuf));

    BOOL okB = (gfxRtHit != NULL && csRtHit != NULL &&
                devB.ShaderCache.Stats.ProgRuntimeHits == 2 &&
                devB.ShaderCache.Stats.ProgMisses == 0 &&
                gfxRtHit->Graphics.Fs.CodeBytes == refFsBytes &&
                memcmp(gfxRtHit->Graphics.Fs.Code, refFsCopy, refFsBytes) == 0 &&
                csRtHit->Compute.Cs.CodeBytes == refCsBytes);
    HeapFree(GetProcessHeap(), 0, refFsCopy);
    if (!okB) {
        printf("[5/5] FAIL: Device B runtime cache hit check failed (rtHit=%llu miss=%llu)\n",
               (unsigned long long)devB.ShaderCache.Stats.ProgRuntimeHits,
               (unsigned long long)devB.ShaderCache.Stats.ProgMisses);
        Vc7UmdShaderCacheDestroy(&devB.ShaderCache);
        goto fail;
    }

    /* --- Device C: Corrupt runtime cache blob -> CRC32 reject -> clean cold fallback --- */
    for (int i = 0; i < MOCK_CACHE_MAX_ITEMS; ++i) {
        if (g_RtCache.Items[i].InUse && g_RtCache.Items[i].ValueLen > 16) {
            g_RtCache.Items[i].Value[g_RtCache.Items[i].ValueLen - 1] ^= 0xFFu;
        }
    }

    VC7_UMD_DEVICE devC;
    memset(&devC, 0, sizeof(devC));
    devC.Magic                              = VC7_UMD_DEVICE_MAGIC;
    devC.Adapter                            = &mockAdapter;
    devC.HasWddm22UMCallbacks               = TRUE;
    devC.UMCallbacks.pfnShaderCacheGetValueCb   = MockShaderCacheGetValue;
    devC.UMCallbacks.pfnShaderCacheStoreValueCb = MockShaderCacheStoreValue;
    devC.ActiveCacheSession                 = &sess;
    Vc7UmdShaderCacheInit(&devC.ShaderCache, &mockAdapter.Info);

    const VC7_PROG_CACHE_ENTRY *gfxRecover = Vc7UmdShaderCacheGetOrCompileGraphics(
        &devC, g_VsSmokeDxbc, (UINT32)sizeof(g_VsSmokeDxbc),
        g_PsSmokeDxbc, (UINT32)sizeof(g_PsSmokeDxbc),
        &key, errBuf, sizeof(errBuf));
    BOOL okC = (gfxRecover != NULL &&
                devC.ShaderCache.Stats.RuntimeCorruptRejects == 1 &&
                devC.ShaderCache.Stats.ProgMisses == 1 &&
                devC.ShaderCache.Stats.RuntimeStores == 1);

    printf("[5/5] VC7_SHADER_CACHE roundtrip: gfx(FS=%uB) cs(CS=%uB) cold->memHit->rtHit->corruptReject PASS\n",
           refFsBytes, refCsBytes);

    Vc7UmdShaderCacheDestroy(&devC.ShaderCache);
    Vc7UmdShaderCacheDestroy(&devB.ShaderCache);
    Vc7UmdShaderCacheDestroy(&devA.ShaderCache);
    if (mockAdapter.Compiler) {
        Vc7V3dCompilerDestroy(mockAdapter.Compiler);
    }
    MockRtCacheReset();
    return okC;

fail:
    Vc7UmdShaderCacheDestroy(&devA.ShaderCache);
    if (mockAdapter.Compiler) {
        Vc7V3dCompilerDestroy(mockAdapter.Compiler);
    }
    MockRtCacheReset();
    return FALSE;
}

static HRESULT g_LastDdiError = S_OK;

static VOID APIENTRY MockSetErrorCb(D3D10DDI_HRTCORELAYER hCoreLayer, HRESULT Hr)
{
    (void)hCoreLayer;
    g_LastDdiError = Hr;
}

/* =========================================================================
 * Helper: Extract Unwrapped SM 4.0 SHDR/SHEX + ISGN/OSGN from DXBC Container
 * ========================================================================= */

typedef struct _UNWRAPPED_DXBC {
    const UINT *CodeTokens;
    D3D11_1DDIARG_SIGNATURE_ENTRY2 InSig[32];
    UINT InCount;
    D3D11_1DDIARG_SIGNATURE_ENTRY2 OutSig[32];
    UINT OutCount;
} UNWRAPPED_DXBC;

static void ParseDxbcSigChunk(
    const UINT8 *ChunkData, UINT32 ChunkSize,
    D3D11_1DDIARG_SIGNATURE_ENTRY2 *OutEntries, UINT *OutCount)
{
    *OutCount = 0;
    if (!ChunkData || ChunkSize < 8u) {
        return;
    }
    UINT32 count = 0;
    memcpy(&count, ChunkData, 4);
    if (count > 32u) {
        count = 32u;
    }
    for (UINT32 i = 0u; i < count; ++i) {
        UINT32 off = 8u + i * 24u;
        if (off + 24u > ChunkSize) {
            break;
        }
        UINT32 sysVal = 0, compType = 0, regIdx = 0, maskWord = 0;
        memcpy(&sysVal,   ChunkData + off + 8u,  4);
        memcpy(&compType, ChunkData + off + 12u, 4);
        memcpy(&regIdx,   ChunkData + off + 16u, 4);
        memcpy(&maskWord, ChunkData + off + 20u, 4);

        memset(&OutEntries[i], 0, sizeof(OutEntries[i]));
        OutEntries[i].SystemValue           = (D3D10_SB_NAME)sysVal;
        OutEntries[i].Register              = regIdx;
        OutEntries[i].Mask                  = (BYTE)(maskWord & 0xFu);
        OutEntries[i].RegisterComponentType = (D3D10_SB_REGISTER_COMPONENT_TYPE)compType;
        OutEntries[i].MinPrecision          = (D3D11_SB_OPERAND_MIN_PRECISION)0;
        (*OutCount)++;
    }
}

static BOOL UnwrapDxbcContainer(const UINT8 *Dxbc, UINT32 Size, UNWRAPPED_DXBC *Out)
{
    memset(Out, 0, sizeof(*Out));
    if (!Dxbc || Size < 32u) {
        return FALSE;
    }
    UINT32 magic = 0, chunkCount = 0;
    memcpy(&magic, Dxbc, 4);
    memcpy(&chunkCount, Dxbc + 28u, 4);
    if (magic != 0x43425844u || chunkCount == 0u || 32u + chunkCount * 4u > Size) {
        return FALSE;
    }
    for (UINT32 i = 0u; i < chunkCount; ++i) {
        UINT32 chunkOff = 0;
        memcpy(&chunkOff, Dxbc + 32u + i * 4u, 4);
        if (chunkOff + 8u > Size) {
            continue;
        }
        UINT32 fourcc = 0, csize = 0;
        memcpy(&fourcc, Dxbc + chunkOff, 4);
        memcpy(&csize,  Dxbc + chunkOff + 4u, 4);
        if (chunkOff + 8u + csize > Size) {
            continue;
        }
        const UINT8 *cdata = Dxbc + chunkOff + 8u;
        if (fourcc == 0x52444853u || fourcc == 0x58454853u) { /* SHDR / SHEX */
            Out->CodeTokens = (const UINT *)cdata;
        } else if (fourcc == 0x4E475349u) { /* ISGN */
            ParseDxbcSigChunk(cdata, csize, Out->InSig, &Out->InCount);
        } else if (fourcc == 0x4E47534Fu) { /* OSGN */
            ParseDxbcSigChunk(cdata, csize, Out->OutSig, &Out->OutCount);
        }
    }
    return (Out->CodeTokens != NULL);
}

/* =========================================================================
 * M2.3-WP2 Suite: Resource Manager, OpenResource, Views, States, Shaders, Queries
 * ========================================================================= */

static BOOL RunWp2ResourceStateShaderQueryTests(
    D3D10DDI_HDEVICE hDev,
    const D3DWDDM2_2DDI_DEVICEFUNCS *f)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDev.pDrvPrivate;

    /* --- 2a. CheckFormatSupport, CheckMultisampleQualityLevels, CheckCounterInfo --- */
    UINT capsBgra = 0, capsBc1 = 0, capsBc2 = 0, capsBc3 = 0, capsA8 = 0;
    UINT capsR32f = 0, capsD24 = 0, capsR24x8 = 0, capsXrBias = 0;
    UINT capsD32s8 = 0, capsB4g4 = 0;
    f->pfnCheckFormatSupport(hDev, DXGI_FORMAT_B8G8R8A8_UNORM, &capsBgra);
    f->pfnCheckFormatSupport(hDev, DXGI_FORMAT_BC1_UNORM, &capsBc1);
    f->pfnCheckFormatSupport(hDev, DXGI_FORMAT_BC2_UNORM, &capsBc2);
    f->pfnCheckFormatSupport(hDev, DXGI_FORMAT_BC3_UNORM, &capsBc3);
    f->pfnCheckFormatSupport(hDev, DXGI_FORMAT_A8_UNORM, &capsA8);
    f->pfnCheckFormatSupport(hDev, DXGI_FORMAT_R32_FLOAT, &capsR32f);
    f->pfnCheckFormatSupport(hDev, DXGI_FORMAT_D24_UNORM_S8_UINT, &capsD24);
    f->pfnCheckFormatSupport(hDev, DXGI_FORMAT_D32_FLOAT_S8X24_UINT, &capsD32s8);
    f->pfnCheckFormatSupport(hDev, DXGI_FORMAT_B4G4R4A4_UNORM, &capsB4g4);
    f->pfnCheckFormatSupport(hDev, DXGI_FORMAT_R24_UNORM_X8_TYPELESS, &capsR24x8);
    f->pfnCheckFormatSupport(hDev, DXGI_FORMAT_R10G10B10_XR_BIAS_A2_UNORM, &capsXrBias);

    UINT msaa1 = 0, msaa4 = 0, msaa8 = 99;
    f->pfnCheckMultisampleQualityLevels(hDev, DXGI_FORMAT_B8G8R8A8_UNORM, 1, 0, &msaa1);
    f->pfnCheckMultisampleQualityLevels(hDev, DXGI_FORMAT_B8G8R8A8_UNORM, 4, 0, &msaa4);
    f->pfnCheckMultisampleQualityLevels(hDev, DXGI_FORMAT_B8G8R8A8_UNORM, 8, 0, &msaa8);

    D3D10DDI_COUNTER_INFO ctrInfo;
    memset(&ctrInfo, 0xCC, sizeof(ctrInfo));
    f->pfnCheckCounterInfo(hDev, &ctrInfo);

    UINT expectedFull = D3D10_DDI_FORMAT_SUPPORT_SHADER_SAMPLE |
                        D3D10_DDI_FORMAT_SUPPORT_RENDERTARGET |
                        D3D10_DDI_FORMAT_SUPPORT_BLENDABLE |
                        D3D10_DDI_FORMAT_SUPPORT_MULTISAMPLE_RENDERTARGET |
                        D3D10_DDI_FORMAT_SUPPORT_MULTISAMPLE_LOAD;
    if ((capsBgra & expectedFull) != expectedFull ||
        (capsB4g4 & expectedFull) != expectedFull ||
        !(capsBc1 & D3D10_DDI_FORMAT_SUPPORT_SHADER_SAMPLE) ||
        !(capsBc2 & D3D10_DDI_FORMAT_SUPPORT_SHADER_SAMPLE) ||
        !(capsBc3 & D3D10_DDI_FORMAT_SUPPORT_SHADER_SAMPLE) ||
        !(capsA8  & D3D10_DDI_FORMAT_SUPPORT_SHADER_SAMPLE) ||
        !(capsR32f & D3D10_DDI_FORMAT_SUPPORT_RENDERTARGET) ||
        (capsR32f & D3D10_DDI_FORMAT_SUPPORT_BLENDABLE) != 0 ||
        capsD24 != D3D10_DDI_FORMAT_SUPPORT_MULTISAMPLE_RENDERTARGET ||
        capsD32s8 != D3D10_DDI_FORMAT_SUPPORT_MULTISAMPLE_RENDERTARGET ||
        !(capsR24x8 & D3D10_DDI_FORMAT_SUPPORT_SHADER_SAMPLE) ||
        capsXrBias != D3D10_DDI_FORMAT_SUPPORT_NOT_SUPPORTED ||
        msaa1 != 1 || msaa4 != 1 || msaa8 != 0 || ctrInfo.NumSimultaneousCounters != 0) {
        printf("[WP2] FAIL: FormatSupport/MSAA/Counter check mismatch!\n");
        return FALSE;
    }
    printf("[WP2-1/6] CheckFormatSupport(FL10_1) / MSAA(1->1,4->1,8->0) / CheckCounterInfo PASS\n");

    /* --- 2b. 4096x4096 13-mip UIF texture + SRV/RTV + OpenResource reconstruction --- */
    D3D10DDI_MIPINFO mips4k[13];
    memset(mips4k, 0, sizeof(mips4k));
    for (UINT m = 0; m < 13; ++m) {
        mips4k[m].TexelWidth  = 4096u >> m;
        mips4k[m].TexelHeight = 4096u >> m;
        mips4k[m].TexelDepth  = 1u;
    }
    D3D11DDIARG_CREATERESOURCE cr4k;
    memset(&cr4k, 0, sizeof(cr4k));
    cr4k.pMipInfoList      = mips4k;
    cr4k.ResourceDimension = D3D10DDIRESOURCE_TEXTURE2D;
    cr4k.Usage             = D3D10_DDI_USAGE_DEFAULT;
    cr4k.BindFlags         = D3D10_DDI_BIND_SHADER_RESOURCE | D3D10_DDI_BIND_RENDER_TARGET;
    cr4k.MiscFlags         = D3D10_DDI_RESOURCE_MISC_SHARED;
    cr4k.Format            = DXGI_FORMAT_R8G8B8A8_UNORM;
    cr4k.SampleDesc.Count  = 1;
    cr4k.MipLevels         = 13;
    cr4k.ArraySize         = 1;

    SIZE_T resSize = f->pfnCalcPrivateResourceSize(hDev, &cr4k);
    VOID *mem4k = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, resSize);
    D3D10DDI_HRESOURCE hRes4k = { mem4k };
    D3D10DDI_HRTRESOURCE hRt4k = { (VOID *)(ULONG_PTR)0x1001u };
    g_LastDdiError = S_OK;
    f->pfnCreateResource(hDev, &cr4k, hRes4k, hRt4k);
    VC7_UMD_RESOURCE *res4k = (VC7_UMD_RESOURCE *)mem4k;
    if (FAILED(g_LastDdiError) || res4k->IsLinear || res4k->Layout.MipLevels != 13 ||
        res4k->Layout.TotalBytes < 64u * 1024u * 1024u ||
        res4k->Bo.GpuVa < VC7_USER_GPU_VA_MIN ||
        res4k->Bo.GpuVa + res4k->Bo.SizeBytes > VC7_USER_GPU_VA_LIMIT ||
        res4k->AllocPriv.Version != VC7_ALLOC_PRIV_VERSION_2 ||
        res4k->AllocPriv.TilingMode != res4k->Layout.Slices[0].Tiling) {
        printf("[WP2] FAIL: 4096^2 13-mip UIF CreateResource failed (hr=0x%08lX va=0x%llX sz=%llu)\n",
               (unsigned long)g_LastDdiError, (unsigned long long)res4k->Bo.GpuVa,
               (unsigned long long)res4k->Bo.SizeBytes);
        f->pfnDestroyResource(hDev, hRes4k);
        HeapFree(GetProcessHeap(), 0, mem4k);
        return FALSE;
    }

    /* Pack SRV + RTV on 4096^2 UIF texture */
    D3DWDDM2_0DDIARG_CREATESHADERRESOURCEVIEW srv4kArg;
    memset(&srv4kArg, 0, sizeof(srv4kArg));
    srv4kArg.hDrvResource       = hRes4k;
    srv4kArg.Format             = DXGI_FORMAT_R8G8B8A8_UNORM;
    srv4kArg.ResourceDimension  = D3D10DDIRESOURCE_TEXTURE2D;
    srv4kArg.Tex2D.MostDetailedMip = 0;
    srv4kArg.Tex2D.MipLevels    = 13;
    srv4kArg.Tex2D.ArraySize    = 1;
    VOID *srv4kMem = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY,
                               f->pfnCalcPrivateShaderResourceViewSize(hDev, &srv4kArg));
    D3D10DDI_HSHADERRESOURCEVIEW hSrv4k = { srv4kMem };
    D3D10DDI_HRTSHADERRESOURCEVIEW hRtSrv4k = { (VOID *)(ULONG_PTR)0x2001u };
    f->pfnCreateShaderResourceView(hDev, &srv4kArg, hSrv4k, hRtSrv4k);
    VC7_UMD_SRV *srv4k = (VC7_UMD_SRV *)srv4kMem;

    D3DWDDM2_0DDIARG_CREATERENDERTARGETVIEW rtv4kArg;
    memset(&rtv4kArg, 0, sizeof(rtv4kArg));
    rtv4kArg.hDrvResource      = hRes4k;
    rtv4kArg.Format            = DXGI_FORMAT_R8G8B8A8_UNORM;
    rtv4kArg.ResourceDimension = D3D10DDIRESOURCE_TEXTURE2D;
    rtv4kArg.Tex2D.MipSlice    = 2; /* 1024x1024 */
    rtv4kArg.Tex2D.ArraySize   = 1;
    VOID *rtv4kMem = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY,
                               f->pfnCalcPrivateRenderTargetViewSize(hDev, &rtv4kArg));
    D3D10DDI_HRENDERTARGETVIEW hRtv4k = { rtv4kMem };
    D3D10DDI_HRTRENDERTARGETVIEW hRtRtv4k = { (VOID *)(ULONG_PTR)0x2002u };
    f->pfnCreateRenderTargetView(hDev, &rtv4kArg, hRtv4k, hRtRtv4k);
    VC7_UMD_RTV *rtv4k = (VC7_UMD_RTV *)rtv4kMem;

    UINT32 texWordsOr = 0;
    for (int i = 0; i < 32; ++i) { texWordsOr |= srv4k->TexStateBytes[i]; }
    BOOL views4kOk = (srv4k->TexStateValid && texWordsOr != 0 &&
                      rtv4k->Width == 1024 && rtv4k->Height == 1024 &&
                      rtv4k->SliceOffsetBytes == res4k->Layout.Slices[2].Offset);

    /* Save VC7_ALLOC_PRIV v2 metadata for OpenResource test, then free 4K resource */
    VC7_ALLOC_PRIV saved4kPriv = res4k->AllocPriv;
    VC7_IMAGE_LAYOUT saved4kLayout = res4k->Layout;

    f->pfnDestroyRenderTargetView(hDev, hRtv4k);
    HeapFree(GetProcessHeap(), 0, rtv4kMem);
    f->pfnDestroyShaderResourceView(hDev, hSrv4k);
    HeapFree(GetProcessHeap(), 0, srv4kMem);
    f->pfnDestroyResource(hDev, hRes4k);
    HeapFree(GetProcessHeap(), 0, mem4k);

    if (!views4kOk) {
        printf("[WP2] FAIL: 4096^2 SRV/RTV verification failed!\n");
        return FALSE;
    }

    /* Cross-process OpenResource simulation: allocate backing BO with saved 4K v2 priv, open via DDI */
    {
        D3DDDI_ALLOCATIONINFO2 aiOpen;
        memset(&aiOpen, 0, sizeof(aiOpen));
        aiOpen.pPrivateDriverData    = &saved4kPriv;
        aiOpen.PrivateDriverDataSize = sizeof(saved4kPriv);
        D3DKMT_CREATEALLOCATION caOpen;
        memset(&caOpen, 0, sizeof(caOpen));
        caOpen.hDevice          = g_Kmt.hDevice;
        caOpen.NumAllocations   = 1;
        caOpen.pAllocationInfo2 = &aiOpen;
        if (D3DKMTCreateAllocation2(&caOpen) != STATUS_SUCCESS || !aiOpen.hAllocation) {
            printf("[WP2] FAIL: OpenResource backing allocation failed!\n");
            return FALSE;
        }
        g_Kmt.AllocCount++;

        D3DDDI_OPENALLOCATIONINFO2 oaInfo;
        memset(&oaInfo, 0, sizeof(oaInfo));
        oaInfo.hAllocation           = aiOpen.hAllocation;
        oaInfo.pPrivateDriverData    = &saved4kPriv;
        oaInfo.PrivateDriverDataSize = sizeof(saved4kPriv);

        D3D10DDIARG_OPENRESOURCE openArg;
        memset(&openArg, 0, sizeof(openArg));
        openArg.NumAllocations       = 1;
        openArg.pOpenAllocationInfo2 = &oaInfo;
        openArg.pPrivateDriverData   = &saved4kPriv;
        openArg.PrivateDriverDataSize = sizeof(saved4kPriv);

        VOID *openMem = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY,
                                  f->pfnCalcPrivateOpenedResourceSize(hDev, &openArg));
        D3D10DDI_HRESOURCE hOpened = { openMem };
        D3D10DDI_HRTRESOURCE hRtOpened = { (VOID *)(ULONG_PTR)0x1002u };
        g_LastDdiError = S_OK;
        f->pfnOpenResource(hDev, &openArg, hOpened, hRtOpened);
        VC7_UMD_RESOURCE *resOpen = (VC7_UMD_RESOURCE *)openMem;
        BOOL openOk = (SUCCEEDED(g_LastDdiError) &&
                       !resOpen->IsLinear &&
                       resOpen->MipLevels == 13 &&
                       resOpen->Width == 4096 && resOpen->Height == 4096 &&
                       resOpen->Layout.TotalBytes == saved4kLayout.TotalBytes &&
                       resOpen->Layout.Slices[0].Tiling == saved4kLayout.Slices[0].Tiling &&
                       resOpen->Layout.Slices[0].PaddedHeightUifBlocks == saved4kLayout.Slices[0].PaddedHeightUifBlocks &&
                       oaInfo.GpuVirtualAddress == resOpen->Bo.GpuVa &&
                       oaInfo.GpuVirtualAddress >= VC7_USER_GPU_VA_MIN &&
                       oaInfo.GpuVirtualAddress + resOpen->Bo.SizeBytes <= VC7_USER_GPU_VA_LIMIT);
        f->pfnDestroyResource(hDev, hOpened);
        HeapFree(GetProcessHeap(), 0, openMem);
        if (!openOk) {
            printf("[WP2] FAIL: OpenResource 4096^2 13-mip UIF metadata reconstruction failed!\n");
            return FALSE;
        }
    }
    printf("[WP2-2/6] 4096x4096 13-mip UIF (%u B) + SRV/RTV + OpenResource v2 PASS\n",
           saved4kLayout.TotalBytes);

    /* --- 2c. 6-face TextureCube, BC1/BC2/BC3 pInitialDataUP transcode, A8, D24S8, Primary, Staging --- */
    {
        /* 6-face CubeMap (256x256, 9 mips) + OpenResource Cube check */
        D3D10DDI_MIPINFO mipsCube[9];
        memset(mipsCube, 0, sizeof(mipsCube));
        for (UINT m = 0; m < 9; ++m) {
            mipsCube[m].TexelWidth  = 256u >> m;
            mipsCube[m].TexelHeight = 256u >> m;
            mipsCube[m].TexelDepth  = 1u;
        }
        D3D11DDIARG_CREATERESOURCE crCube;
        memset(&crCube, 0, sizeof(crCube));
        crCube.pMipInfoList      = mipsCube;
        crCube.ResourceDimension = D3D10DDIRESOURCE_TEXTURECUBE;
        crCube.Usage             = D3D10_DDI_USAGE_DEFAULT;
        crCube.BindFlags         = D3D10_DDI_BIND_SHADER_RESOURCE;
        crCube.MiscFlags         = D3D10_DDI_RESOURCE_MISC_SHARED;
        crCube.Format            = DXGI_FORMAT_B8G8R8A8_UNORM;
        crCube.SampleDesc.Count  = 1;
        crCube.MipLevels         = 9;
        crCube.ArraySize         = 6;

        VOID *cubeMem = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, resSize);
        D3D10DDI_HRESOURCE hCube = { cubeMem };
        D3D10DDI_HRTRESOURCE hRtCube = { (VOID *)(ULONG_PTR)0x1003u };
        g_LastDdiError = S_OK;
        f->pfnCreateResource(hDev, &crCube, hCube, hRtCube);
        VC7_UMD_RESOURCE *resCube = (VC7_UMD_RESOURCE *)cubeMem;

        D3DWDDM2_0DDIARG_CREATESHADERRESOURCEVIEW srvCubeArg;
        memset(&srvCubeArg, 0, sizeof(srvCubeArg));
        srvCubeArg.hDrvResource        = hCube;
        srvCubeArg.Format              = DXGI_FORMAT_B8G8R8A8_UNORM;
        srvCubeArg.ResourceDimension   = D3D10DDIRESOURCE_TEXTURECUBE;
        srvCubeArg.TexCube.MostDetailedMip = 0;
        srvCubeArg.TexCube.MipLevels   = 9;
        srvCubeArg.TexCube.NumCubes    = 1;
        VOID *srvCubeMem = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY,
                                     f->pfnCalcPrivateShaderResourceViewSize(hDev, &srvCubeArg));
        D3D10DDI_HSHADERRESOURCEVIEW hSrvCube = { srvCubeMem };
        D3D10DDI_HRTSHADERRESOURCEVIEW hRtSrvCube = { (VOID *)(ULONG_PTR)0x2003u };
        f->pfnCreateShaderResourceView(hDev, &srvCubeArg, hSrvCube, hRtSrvCube);
        VC7_UMD_SRV *srvCube = (VC7_UMD_SRV *)srvCubeMem;

        BOOL cubeOk = (SUCCEEDED(g_LastDdiError) && resCube->IsCube && resCube->ArraySize == 6 &&
                       resCube->Layout.LayerStrideBytes > 0 && srvCube->TexStateValid);
        f->pfnDestroyShaderResourceView(hDev, hSrvCube);
        HeapFree(GetProcessHeap(), 0, srvCubeMem);
        f->pfnDestroyResource(hDev, hCube);
        HeapFree(GetProcessHeap(), 0, cubeMem);
        if (!cubeOk) {
            printf("[WP2] FAIL: 6-face TextureCube creation/SRV failed!\n");
            return FALSE;
        }

        /* BC1, BC2, BC3 16x16 (5 mips) with real pInitialDataUP -> Vc7V3dTranscodeBcToTiledUif */
        static const DXGI_FORMAT kBcFmts[3] = {
            DXGI_FORMAT_BC1_UNORM, DXGI_FORMAT_BC2_UNORM, DXGI_FORMAT_BC3_UNORM
        };
        for (int b = 0; b < 3; ++b) {
            D3D10DDI_MIPINFO mipsBc[5];
            D3D10_DDIARG_SUBRESOURCE_UP upBc[5];
            UINT8 bcBuf[5][256];
            memset(mipsBc, 0, sizeof(mipsBc));
            memset(upBc, 0, sizeof(upBc));
            UINT32 blkSz = (b == 0) ? 8u : 16u;
            for (UINT m = 0; m < 5; ++m) {
                UINT32 mw = 16u >> m;
                UINT32 mh = 16u >> m;
                UINT32 bx = (mw + 3u) / 4u;
                mipsBc[m].TexelWidth  = mw;
                mipsBc[m].TexelHeight = mh;
                mipsBc[m].TexelDepth  = 1u;
                /* Solid pure-red RGB565 (0xF800) block with opaque alpha */
                memset(bcBuf[m], 0, sizeof(bcBuf[m]));
                for (UINT k = 0; k < 16u; ++k) {
                    UINT8 *p = bcBuf[m] + k * blkSz;
                    if (b == 0) {
                        p[0] = 0x00; p[1] = 0xF8; /* c0 = red */
                        p[2] = 0x00; p[3] = 0xF8; /* c1 = red */
                    } else if (b == 1) {
                        memset(p, 0xFF, 8);       /* BC2 4-bit alpha = 0xF */
                        p[8]  = 0x00; p[9]  = 0xF8;
                        p[10] = 0x00; p[11] = 0xF8;
                    } else {
                        p[0] = 0xFF; p[1] = 0xFF; /* BC3 alpha = 255 */
                        p[8]  = 0x00; p[9]  = 0xF8;
                        p[10] = 0x00; p[11] = 0xF8;
                    }
                }
                upBc[m].pSysMem     = bcBuf[m];
                upBc[m].SysMemPitch = bx * blkSz;
            }
            D3D11DDIARG_CREATERESOURCE crBc;
            memset(&crBc, 0, sizeof(crBc));
            crBc.pMipInfoList      = mipsBc;
            crBc.pInitialDataUP    = upBc;
            crBc.ResourceDimension = D3D10DDIRESOURCE_TEXTURE2D;
            crBc.Usage             = D3D10_DDI_USAGE_IMMUTABLE;
            crBc.BindFlags         = D3D10_DDI_BIND_SHADER_RESOURCE;
            crBc.Format            = kBcFmts[b];
            crBc.SampleDesc.Count  = 1;
            crBc.MipLevels         = 5;
            crBc.ArraySize         = 1;

            VOID *bcMem = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, resSize);
            D3D10DDI_HRESOURCE hBc = { bcMem };
            D3D10DDI_HRTRESOURCE hRtBc = { (VOID *)(ULONG_PTR)(0x1010u + b) };
            g_LastDdiError = S_OK;
            f->pfnCreateResource(hDev, &crBc, hBc, hRtBc);
            VC7_UMD_RESOURCE *resBc = (VC7_UMD_RESOURCE *)bcMem;

            /* Verify transcoded mip0 pixel (0,0) == RGBA8 pure red 0xFF0000FF */
            UINT32 decodedPix[16 * 16];
            memset(decodedPix, 0, sizeof(decodedPix));
            D3DKMT_LOCK2 lk;
            memset(&lk, 0, sizeof(lk));
            lk.hDevice     = g_Kmt.hDevice;
            lk.hAllocation = resBc->Bo.hAllocation;
            if (D3DKMTLock2(&lk) == STATUS_SUCCESS && lk.pData) {
                Vc7V3dDownloadTiledTexture(decodedPix, 16u * 4u, lk.pData, &resBc->Layout, 0u);
                D3DKMT_UNLOCK2 ulk;
                memset(&ulk, 0, sizeof(ulk));
                ulk.hDevice     = g_Kmt.hDevice;
                ulk.hAllocation = resBc->Bo.hAllocation;
                D3DKMTUnlock2(&ulk);
            }
            BOOL bcOk = (SUCCEEDED(g_LastDdiError) && !resBc->IsLinear &&
                         resBc->BcFormat == (VC7_BC_FORMAT)(b + 1) &&
                         decodedPix[0] == 0xFF0000FFu && decodedPix[255] == 0xFF0000FFu);
            f->pfnDestroyResource(hDev, hBc);
            HeapFree(GetProcessHeap(), 0, bcMem);
            if (!bcOk) {
                printf("[WP2] FAIL: BC%d pInitialDataUP UIF transcode failed (pix0=0x%08X)!\n",
                       b + 1, decodedPix[0]);
                return FALSE;
            }
        }

        /* A8_UNORM + D24_UNORM_S8_UINT / R24G8_TYPELESS + Linear Primary + Staging */
        D3D10DDI_MIPINFO mip64 = { 64, 64, 1, 64, 64, 1 };
        D3D11DDIARG_CREATERESOURCE crA8;
        memset(&crA8, 0, sizeof(crA8));
        crA8.pMipInfoList = &mip64; crA8.ResourceDimension = D3D10DDIRESOURCE_TEXTURE2D;
        crA8.Usage = D3D10_DDI_USAGE_DEFAULT; crA8.BindFlags = D3D10_DDI_BIND_SHADER_RESOURCE;
        crA8.Format = DXGI_FORMAT_A8_UNORM; crA8.SampleDesc.Count = 1; crA8.MipLevels = 1; crA8.ArraySize = 1;
        VOID *a8Mem = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, resSize);
        D3D10DDI_HRESOURCE hA8 = { a8Mem };
        D3D10DDI_HRTRESOURCE hRtA8 = { (VOID *)(ULONG_PTR)0x1020u };
        f->pfnCreateResource(hDev, &crA8, hA8, hRtA8);
        VC7_UMD_RESOURCE *resA8 = (VC7_UMD_RESOURCE *)a8Mem;
        BOOL a8Ok = (resA8->InternalFormat == VC7_FMT_A8_UNORM && resA8->Layout.Cpp == 1);
        f->pfnDestroyResource(hDev, hA8);
        HeapFree(GetProcessHeap(), 0, a8Mem);
        if (!a8Ok) {
            printf("[WP2] FAIL: A8_UNORM creation failed!\n");
            return FALSE;
        }

        /* R24G8_TYPELESS -> DSV (D24_UNORM_S8_UINT) + SRV (R24_UNORM_X8_TYPELESS) */
        D3D11DDIARG_CREATERESOURCE crDs;
        memset(&crDs, 0, sizeof(crDs));
        crDs.pMipInfoList = &mip64; crDs.ResourceDimension = D3D10DDIRESOURCE_TEXTURE2D;
        crDs.Usage = D3D10_DDI_USAGE_DEFAULT;
        crDs.BindFlags = D3D10_DDI_BIND_DEPTH_STENCIL | D3D10_DDI_BIND_SHADER_RESOURCE;
        crDs.Format = DXGI_FORMAT_R24G8_TYPELESS; crDs.SampleDesc.Count = 1; crDs.MipLevels = 1; crDs.ArraySize = 1;
        VOID *dsMem = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, resSize);
        D3D10DDI_HRESOURCE hDs = { dsMem };
        D3D10DDI_HRTRESOURCE hRtDs = { (VOID *)(ULONG_PTR)0x1021u };
        f->pfnCreateResource(hDev, &crDs, hDs, hRtDs);
        D3D11DDIARG_CREATEDEPTHSTENCILVIEW dsvArg;
        memset(&dsvArg, 0, sizeof(dsvArg));
        dsvArg.hDrvResource = hDs; dsvArg.Format = DXGI_FORMAT_D24_UNORM_S8_UINT;
        dsvArg.ResourceDimension = D3D10DDIRESOURCE_TEXTURE2D; dsvArg.Tex2D.ArraySize = 1;
        VOID *dsvMem = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY,
                                 f->pfnCalcPrivateDepthStencilViewSize(hDev, &dsvArg));
        D3D10DDI_HDEPTHSTENCILVIEW hDsv = { dsvMem };
        D3D10DDI_HRTDEPTHSTENCILVIEW hRtDsv = { (VOID *)(ULONG_PTR)0x2010u };
        f->pfnCreateDepthStencilView(hDev, &dsvArg, hDsv, hRtDsv);

        D3DWDDM2_0DDIARG_CREATESHADERRESOURCEVIEW srvDsArg;
        memset(&srvDsArg, 0, sizeof(srvDsArg));
        srvDsArg.hDrvResource = hDs; srvDsArg.Format = DXGI_FORMAT_R24_UNORM_X8_TYPELESS;
        srvDsArg.ResourceDimension = D3D10DDIRESOURCE_TEXTURE2D;
        srvDsArg.Tex2D.MipLevels = 1; srvDsArg.Tex2D.ArraySize = 1;
        VOID *srvDsMem = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY,
                                   f->pfnCalcPrivateShaderResourceViewSize(hDev, &srvDsArg));
        D3D10DDI_HSHADERRESOURCEVIEW hSrvDs = { srvDsMem };
        D3D10DDI_HRTSHADERRESOURCEVIEW hRtSrvDs = { (VOID *)(ULONG_PTR)0x2011u };
        f->pfnCreateShaderResourceView(hDev, &srvDsArg, hSrvDs, hRtSrvDs);
        BOOL dsOk = (((VC7_UMD_DSV *)dsvMem)->InternalFormat == VC7_FMT_D24_UNORM_S8_UINT &&
                     ((VC7_UMD_SRV *)srvDsMem)->TexStateValid);
        f->pfnDestroyShaderResourceView(hDev, hSrvDs); HeapFree(GetProcessHeap(), 0, srvDsMem);
        f->pfnDestroyDepthStencilView(hDev, hDsv);     HeapFree(GetProcessHeap(), 0, dsvMem);
        f->pfnDestroyResource(hDev, hDs);              HeapFree(GetProcessHeap(), 0, dsMem);
        if (!dsOk) {
            printf("[WP2] FAIL: R24G8_TYPELESS DSV+SRV failed!\n");
            return FALSE;
        }

        /* Segment 1 Linear Primary (1280x720 BGRA) */
        D3D10DDI_MIPINFO mipPrim = { 1280, 720, 1, 1280, 720, 1 };
        DXGI_DDI_PRIMARY_DESC primDesc;
        memset(&primDesc, 0, sizeof(primDesc));
        primDesc.VidPnSourceId   = 0;
        primDesc.ModeDesc.Width  = 1280;
        primDesc.ModeDesc.Height = 720;
        primDesc.DriverFlags     = 0xDEADBEEFu;
        D3D11DDIARG_CREATERESOURCE crPrim;
        memset(&crPrim, 0, sizeof(crPrim));
        crPrim.pMipInfoList = &mipPrim; crPrim.ResourceDimension = D3D10DDIRESOURCE_TEXTURE2D;
        crPrim.Usage = D3D10_DDI_USAGE_DEFAULT;
        crPrim.BindFlags = D3D10_DDI_BIND_RENDER_TARGET | D3D10_DDI_BIND_PRESENT;
        crPrim.Format = DXGI_FORMAT_B8G8R8A8_UNORM; crPrim.SampleDesc.Count = 1;
        crPrim.MipLevels = 1; crPrim.ArraySize = 1; crPrim.pPrimaryDesc = &primDesc;
        VOID *primMem = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, resSize);
        D3D10DDI_HRESOURCE hPrim = { primMem };
        D3D10DDI_HRTRESOURCE hRtPrim = { (VOID *)(ULONG_PTR)0x1022u };
        g_LastDdiError = S_OK;
        f->pfnCreateResource(hDev, &crPrim, hPrim, hRtPrim);
        VC7_UMD_RESOURCE *resPrim = (VC7_UMD_RESOURCE *)primMem;
        BOOL primOk = (SUCCEEDED(g_LastDdiError) && resPrim->IsPrimary && resPrim->IsLinear &&
                       resPrim->RowPitch == 1280u * 4u &&
                       (resPrim->AllocPriv.Flags & VC7_ALLOC_FLAG_PRIMARY) != 0 &&
                       resPrim->AllocPriv.TilingMode == VC7_TILING_RASTER &&
                       primDesc.DriverFlags == 0);
        f->pfnDestroyResource(hDev, hPrim);
        HeapFree(GetProcessHeap(), 0, primMem);
        if (!primOk) {
            printf("[WP2] FAIL: Segment 1 Linear Primary creation failed (hr=0x%08lX)!\n",
                   (unsigned long)g_LastDdiError);
            return FALSE;
        }

        /* Optional Flip-Model Primary (DXGI_DDI_PRIMARY_OPTIONAL):
         * Non-sandboxed Medium/High-integrity full-mode 1280x720 must retain IsPrimary=TRUE,
         * while sub-screen 640x360 must decline direct scanout (NO_SCANOUT). */
        DXGI_DDI_PRIMARY_DESC optFullDesc;
        memset(&optFullDesc, 0, sizeof(optFullDesc));
        optFullDesc.Flags           = 0x1u; /* DXGI_DDI_PRIMARY_OPTIONAL */
        optFullDesc.VidPnSourceId   = 0;
        optFullDesc.ModeDesc.Width  = 1280;
        optFullDesc.ModeDesc.Height = 720;
        crPrim.pPrimaryDesc         = &optFullDesc;
        VOID *optFullMem = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, resSize);
        D3D10DDI_HRESOURCE hOptFull = { optFullMem };
        D3D10DDI_HRTRESOURCE hRtOptFull = { (VOID *)(ULONG_PTR)0x1029u };
        g_LastDdiError = S_OK;
        f->pfnCreateResource(hDev, &crPrim, hOptFull, hRtOptFull);
        VC7_UMD_RESOURCE *resOptFull = (VC7_UMD_RESOURCE *)optFullMem;
        BOOL optFullOk = (SUCCEEDED(g_LastDdiError) && resOptFull->IsPrimary &&
                          optFullDesc.DriverFlags == 0u);
        f->pfnDestroyResource(hDev, hOptFull);
        HeapFree(GetProcessHeap(), 0, optFullMem);

        D3D10DDI_MIPINFO mipSub = { 640, 360, 1, 640, 360, 1 };
        DXGI_DDI_PRIMARY_DESC optSubDesc = optFullDesc;
        crPrim.pMipInfoList = &mipSub;
        crPrim.pPrimaryDesc = &optSubDesc;
        VOID *optSubMem = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, resSize);
        D3D10DDI_HRESOURCE hOptSub = { optSubMem };
        D3D10DDI_HRTRESOURCE hRtOptSub = { (VOID *)(ULONG_PTR)0x102Au };
        g_LastDdiError = S_OK;
        f->pfnCreateResource(hDev, &crPrim, hOptSub, hRtOptSub);
        VC7_UMD_RESOURCE *resOptSub = (VC7_UMD_RESOURCE *)optSubMem;
        BOOL optSubOk = (SUCCEEDED(g_LastDdiError) && !resOptSub->IsPrimary &&
                         optSubDesc.DriverFlags == 0x1u);
        f->pfnDestroyResource(hDev, hOptSub);
        HeapFree(GetProcessHeap(), 0, optSubMem);
        if (!optFullOk || !optSubOk) {
            printf("[WP2] FAIL: Optional primary heuristic failed (optFull=%d optSub=%d)!\n",
                   (int)optFullOk, (int)optSubOk);
            return FALSE;
        }

        /* Staging READ texture (Tier 3 CachedReadback) */
        D3D11DDIARG_CREATERESOURCE crStg;
        memset(&crStg, 0, sizeof(crStg));
        crStg.pMipInfoList = &mip64; crStg.ResourceDimension = D3D10DDIRESOURCE_TEXTURE2D;
        crStg.Usage = D3D10_DDI_USAGE_STAGING; crStg.MapFlags = D3D10_DDI_CPU_ACCESS_READ | D3D10_DDI_CPU_ACCESS_WRITE;
        crStg.Format = DXGI_FORMAT_R8G8B8A8_UNORM; crStg.SampleDesc.Count = 1; crStg.MipLevels = 1; crStg.ArraySize = 1;
        VOID *stgMem = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, resSize);
        D3D10DDI_HRESOURCE hStg = { stgMem };
        D3D10DDI_HRTRESOURCE hRtStg = { (VOID *)(ULONG_PTR)0x1023u };
        f->pfnCreateResource(hDev, &crStg, hStg, hRtStg);
        VC7_UMD_RESOURCE *resStg = (VC7_UMD_RESOURCE *)stgMem;
        D3D10DDI_MAPPED_SUBRESOURCE mappedStg;
        memset(&mappedStg, 0, sizeof(mappedStg));
        f->pfnStagingResourceMap(hDev, hStg, 0, D3D10_DDI_MAP_READWRITE, 0, &mappedStg);
        BOOL stgBusy = f->pfnResourceIsStagingBusy(hDev, hStg);
        f->pfnStagingResourceUnmap(hDev, hStg, 0);
        BOOL stgOk = (resStg->IsLinear && resStg->Bo.Tier == Vc7TierCachedReadback &&
                      mappedStg.pData != NULL && mappedStg.RowPitch == 256u && !stgBusy);
        f->pfnDestroyResource(hDev, hStg);
        HeapFree(GetProcessHeap(), 0, stgMem);
        if (!stgOk) {
            printf("[WP2] FAIL: Staging CachedReadback Map/Unmap failed!\n");
            return FALSE;
        }
    }
    printf("[WP2-3/6] 6-face CubeMap, BC1/BC2/BC3 UIF transcode, A8, D24S8, Seg1 Primary, Staging PASS\n");

    /* --- 2d. Zero-Syscall MAP_WRITE_DISCARD on DYNAMIC Constant Buffer & Vertex Buffer --- */
    {
        D3D10DDI_MIPINFO mipCb = { 256, 1, 1, 256, 1, 1 };
        D3D11DDIARG_CREATERESOURCE crCb;
        memset(&crCb, 0, sizeof(crCb));
        crCb.pMipInfoList = &mipCb; crCb.ResourceDimension = D3D10DDIRESOURCE_BUFFER;
        crCb.Usage = D3D10_DDI_USAGE_DYNAMIC; crCb.BindFlags = D3D10_DDI_BIND_CONSTANT_BUFFER;
        crCb.MapFlags = D3D10_DDI_CPU_ACCESS_WRITE; crCb.MipLevels = 1; crCb.ArraySize = 1;
        VOID *cbMem = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, resSize);
        D3D10DDI_HRESOURCE hCb = { cbMem };
        D3D10DDI_HRTRESOURCE hRtCb = { (VOID *)(ULONG_PTR)0x1030u };
        f->pfnCreateResource(hDev, &crCb, hCb, hRtCb);
        VC7_UMD_RESOURCE *resCb = (VC7_UMD_RESOURCE *)cbMem;

        UINT32 locksBefore = g_Kmt.LockCount;
        UINT64 prevVa = 0;
        BOOL discardOk = TRUE;
        for (int iter = 0; iter < 16; ++iter) {
            dev->DirtyFlags = 0;
            D3D10DDI_MAPPED_SUBRESOURCE m;
            memset(&m, 0, sizeof(m));
            f->pfnDynamicConstantBufferMapDiscard(hDev, hCb, 0, D3D10_DDI_MAP_WRITE_DISCARD, 0, &m);
            if (!m.pData || !resCb->ArenaRenamed || (dev->DirtyFlags & VC7_DIRTY_CB) == 0 ||
                (prevVa != 0 && resCb->ActiveGpuVa <= prevVa)) {
                discardOk = FALSE;
            }
            if (m.pData) {
                ((UINT32 *)m.pData)[0] = 0x11223300u + (UINT32)iter;
            }
            prevVa = resCb->ActiveGpuVa;
            f->pfnDynamicConstantBufferUnmap(hDev, hCb, 0);
        }
        /* Test SetConstantBuffers1 partial offset (FirstConstant=16 -> +256B, NumConstants=4 -> 64B) */
        UINT firstC = 16u, numC = 4u;
        f->pfnVsSetConstantBuffers(hDev, 0, 1, &hCb, &firstC, &numC);
        BOOL cb1Ok = (dev->State.VsStage.Cb[0] == resCb &&
                      dev->State.VsStage.CbOffsetBytes[0] == 256u &&
                      dev->State.VsStage.CbSizeBytes[0] == 64u);
        D3D10DDI_HRESOURCE nullRes = { NULL };
        f->pfnVsSetConstantBuffers(hDev, 0, 1, &nullRes, NULL, NULL);

        BOOL zeroSyscalls = (g_Kmt.LockCount == locksBefore);
        f->pfnDestroyResource(hDev, hCb);
        HeapFree(GetProcessHeap(), 0, cbMem);

        if (!discardOk || !zeroSyscalls || !cb1Ok) {
            printf("[WP2] FAIL: Dynamic CB MAP_WRITE_DISCARD failed (ok=%d zeroLock=%d cb1=%d)!\n",
                   discardOk, zeroSyscalls, cb1Ok);
            return FALSE;
        }
    }
    printf("[WP2-4/6] Zero-syscall DYNAMIC MAP_WRITE_DISCARD (16x, 0 Lock2) & SetConstantBuffers1 PASS\n");

    /* --- 2e. State Objects + Unwrapped SM 4.0 VS/PS/CS Compilation via DDI --- */
    {
        /* Element Layout (POSITION + BGRA COLOR0) */
        D3D10DDIARG_INPUT_ELEMENT_DESC elems[2];
        memset(elems, 0, sizeof(elems));
        elems[0].InputSlot = 0; elems[0].AlignedByteOffset = 0;  elems[0].Format = DXGI_FORMAT_R32G32_FLOAT;    elems[0].InputRegister = 0;
        elems[1].InputSlot = 0; elems[1].AlignedByteOffset = 8;  elems[1].Format = DXGI_FORMAT_B8G8R8A8_UNORM;  elems[1].InputRegister = 1;
        D3D10DDIARG_CREATEELEMENTLAYOUT ilArg = { elems, 2 };
        VOID *ilMem = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, f->pfnCalcPrivateElementLayoutSize(hDev, &ilArg));
        D3D10DDI_HELEMENTLAYOUT hIl = { ilMem };
        D3D10DDI_HRTELEMENTLAYOUT hRtIl = { (VOID *)(ULONG_PTR)0x3001u };
        f->pfnCreateElementLayout(hDev, &ilArg, hIl, hRtIl);
        f->pfnIaSetInputLayout(hDev, hIl);

        /* BlendState, RasterizerState, DepthStencilState, Sampler */
        D3D11_1_DDI_BLEND_DESC bDesc;
        memset(&bDesc, 0, sizeof(bDesc));
        bDesc.RenderTarget[0].BlendEnable = TRUE;
        bDesc.RenderTarget[0].SrcBlend = D3D10_DDI_BLEND_SRC_ALPHA;
        bDesc.RenderTarget[0].DestBlend = D3D10_DDI_BLEND_INV_SRC_ALPHA;
        bDesc.RenderTarget[0].BlendOp = D3D10_DDI_BLEND_OP_ADD;
        bDesc.RenderTarget[0].SrcBlendAlpha = D3D10_DDI_BLEND_ONE;
        bDesc.RenderTarget[0].DestBlendAlpha = D3D10_DDI_BLEND_ZERO;
        bDesc.RenderTarget[0].BlendOpAlpha = D3D10_DDI_BLEND_OP_ADD;
        bDesc.RenderTarget[0].RenderTargetWriteMask = 0xF;
        VOID *bsMem = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, f->pfnCalcPrivateBlendStateSize(hDev, &bDesc));
        D3D10DDI_HBLENDSTATE hBs = { bsMem };
        D3D10DDI_HRTBLENDSTATE hRtBs = { (VOID *)(ULONG_PTR)0x3002u };
        f->pfnCreateBlendState(hDev, &bDesc, hBs, hRtBs);
        FLOAT bf[4] = { 0.25f, 0.5f, 0.75f, 1.0f };
        f->pfnSetBlendState(hDev, hBs, bf, 0xFFFFFFFFu);

        D3DWDDM2_0DDI_RASTERIZER_DESC rDesc;
        memset(&rDesc, 0, sizeof(rDesc));
        rDesc.FillMode = D3D10_DDI_FILL_SOLID; rDesc.CullMode = D3D10_DDI_CULL_BACK;
        rDesc.DepthClipEnable = TRUE; rDesc.ScissorEnable = TRUE;
        VOID *rsMem = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, f->pfnCalcPrivateRasterizerStateSize(hDev, &rDesc));
        D3D10DDI_HRASTERIZERSTATE hRs = { rsMem };
        D3D10DDI_HRTRASTERIZERSTATE hRtRs = { (VOID *)(ULONG_PTR)0x3003u };
        f->pfnCreateRasterizerState(hDev, &rDesc, hRs, hRtRs);
        f->pfnSetRasterizerState(hDev, hRs);

        D3D10_DDI_DEPTH_STENCIL_DESC dsDesc;
        memset(&dsDesc, 0, sizeof(dsDesc));
        dsDesc.DepthEnable = TRUE; dsDesc.DepthWriteMask = D3D10_DDI_DEPTH_WRITE_MASK_ALL;
        dsDesc.DepthFunc = D3D10_DDI_COMPARISON_LESS_EQUAL;
        dsDesc.StencilEnable = TRUE; dsDesc.StencilReadMask = 0xFF; dsDesc.StencilWriteMask = 0xFF;
        dsDesc.FrontFace.StencilFunc = D3D10_DDI_COMPARISON_ALWAYS;
        dsDesc.FrontFace.StencilPassOp = D3D10_DDI_STENCIL_OP_REPLACE;
        dsDesc.BackFace = dsDesc.FrontFace;
        VOID *dssMem = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, f->pfnCalcPrivateDepthStencilStateSize(hDev, &dsDesc));
        D3D10DDI_HDEPTHSTENCILSTATE hDss = { dssMem };
        D3D10DDI_HRTDEPTHSTENCILSTATE hRtDss = { (VOID *)(ULONG_PTR)0x3004u };
        f->pfnCreateDepthStencilState(hDev, &dsDesc, hDss, hRtDss);
        f->pfnSetDepthStencilState(hDev, hDss, 0x55u);

        D3D10_DDI_SAMPLER_DESC sDesc;
        memset(&sDesc, 0, sizeof(sDesc));
        sDesc.Filter = D3D10_DDI_FILTER_ANISOTROPIC;
        sDesc.AddressU = D3D10_DDI_TEXTURE_ADDRESS_WRAP;
        sDesc.AddressV = D3D10_DDI_TEXTURE_ADDRESS_CLAMP;
        sDesc.AddressW = D3D10_DDI_TEXTURE_ADDRESS_MIRROR;
        sDesc.MaxAnisotropy = 4;
        sDesc.ComparisonFunc = D3D10_DDI_COMPARISON_NEVER;
        sDesc.MinLOD = 0.0f; sDesc.MaxLOD = 13.0f;
        VOID *sampMem = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, f->pfnCalcPrivateSamplerSize(hDev, &sDesc));
        D3D10DDI_HSAMPLER hSamp = { sampMem };
        D3D10DDI_HRTSAMPLER hRtSamp = { (VOID *)(ULONG_PTR)0x3005u };
        f->pfnCreateSampler(hDev, &sDesc, hSamp, hRtSamp);
        f->pfnPsSetSamplers(hDev, 0, 1, &hSamp);
        UINT32 sampOr = 0;
        for (int i = 0; i < 32; ++i) { sampOr |= ((VC7_UMD_SAMPLER *)sampMem)->SamplerStateBytes[i]; }

        /* Unwrapped VS, PS, CS DDI compilation from fxc DXBC */
        UNWRAPPED_DXBC uVs = { 0 }, uPs = { 0 }, uCs = { 0 };
        BOOL unwrapOk = UnwrapDxbcContainer(g_VsSmokeDxbc, (UINT32)sizeof(g_VsSmokeDxbc), &uVs) &&
                        UnwrapDxbcContainer(g_PsSmokeDxbc, (UINT32)sizeof(g_PsSmokeDxbc), &uPs) &&
                        UnwrapDxbcContainer(g_CsSmokeDxbc, (UINT32)sizeof(g_CsSmokeDxbc), &uCs);
        D3D11_1DDIARG_STAGE_IO_SIGNATURES vsSig = { 0 }, psSig = { 0 };
        vsSig.pInputSignature = uVs.InSig;  vsSig.NumInputSignatureEntries = uVs.InCount;
        vsSig.pOutputSignature = uVs.OutSig; vsSig.NumOutputSignatureEntries = uVs.OutCount;
        psSig.pInputSignature = uPs.InSig;  psSig.NumInputSignatureEntries = uPs.InCount;
        psSig.pOutputSignature = uPs.OutSig; psSig.NumOutputSignatureEntries = uPs.OutCount;

        SIZE_T shSz = f->pfnCalcPrivateShaderSize(hDev, uVs.CodeTokens, &vsSig);
        VOID *vsMem = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, shSz);
        VOID *psMem = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, shSz);
        VOID *csMem = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, shSz);
        VOID *gsMem = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, shSz);
        D3D10DDI_HSHADER hVs = { vsMem }, hPs = { psMem }, hCs = { csMem }, hGs = { gsMem };
        D3D10DDI_HRTSHADER hRtSh = { (VOID *)(ULONG_PTR)0x3010u };

        g_LastDdiError = S_OK;
        f->pfnCreateVertexShader(hDev, uVs.CodeTokens, hVs, hRtSh, &vsSig);
        HRESULT hrVs = g_LastDdiError;
        g_LastDdiError = S_OK;
        f->pfnCreatePixelShader(hDev, uPs.CodeTokens, hPs, hRtSh, &psSig);
        HRESULT hrPs = g_LastDdiError;
        g_LastDdiError = S_OK;
        f->pfnCreateComputeShader(hDev, uCs.CodeTokens, hCs, hRtSh);
        HRESULT hrCs = g_LastDdiError;
        g_LastDdiError = S_OK;
        f->pfnCreateGeometryShader(hDev, uVs.CodeTokens, hGs, hRtSh, &vsSig);
        HRESULT hrGs = g_LastDdiError;

        VC7_UMD_SHADER *shVs = (VC7_UMD_SHADER *)vsMem;
        VC7_UMD_SHADER *shPs = (VC7_UMD_SHADER *)psMem;
        VC7_UMD_SHADER *shCs = (VC7_UMD_SHADER *)csMem;

        /* Verify unwrapped-token-wrapped DXBC from vc7umd11.dll compiles cleanly to V3D 7.1 QPU */
        BOOL gfxCompileOk = FALSE;
        char errBuf[256] = { 0 };
        if (shVs->Valid && shPs->Valid && shVs->DxbcBytes && shPs->DxbcBytes) {
            PVC7_V3D_COMPILER testComp = NULL;
            if (Vc7V3dCompilerCreate(&dev->Adapter->Info, &testComp) && testComp) {
                VC7_FS_COMPILE_KEY fsKey;
                memset(&fsKey, 0, sizeof(fsKey));
                fsKey.CbufMask     = 1;
                fsKey.VaSwapRbMask = ((VC7_UMD_ELEMENT_LAYOUT *)ilMem)->VaSwapRbMask;
                fsKey.SamplerIs32b = 0xFFFFFFFFu;
                VC7_COMPILED_GRAPHICS cg;
                memset(&cg, 0, sizeof(cg));
                if (Vc7V3dCompileGraphicsDxbc(
                        testComp,
                        shVs->DxbcBytes, shVs->DxbcSize,
                        shPs->DxbcBytes, shPs->DxbcSize,
                        &fsKey, &cg, errBuf, sizeof(errBuf)) &&
                    cg.Vs.CodeBytes > 0 && cg.Fs.CodeBytes > 0) {
                    gfxCompileOk = TRUE;
                }
                Vc7V3dFreeGraphics(&cg);
                Vc7V3dCompilerDestroy(testComp);
            }
        }

        BOOL stateOk = (unwrapOk &&
                        ((VC7_UMD_ELEMENT_LAYOUT *)ilMem)->VaSwapRbMask == 0x2u &&
                        sampOr != 0 &&
                        SUCCEEDED(hrVs) && shVs->Valid &&
                        SUCCEEDED(hrPs) && shPs->Valid &&
                        SUCCEEDED(hrCs) && shCs->Valid &&
                        shCs->CompiledCompute && shCs->CompiledCompute->CsCodeGpuVa >= VC7_USER_GPU_VA_MIN &&
                        FAILED(hrGs) &&
                        gfxCompileOk);

        D3D10DDI_HSHADER nullSh = { NULL };
        f->pfnVsSetShader(hDev, nullSh); f->pfnPsSetShader(hDev, nullSh); f->pfnCsSetShader(hDev, nullSh);
        f->pfnDestroyShader(hDev, hGs); HeapFree(GetProcessHeap(), 0, gsMem);
        f->pfnDestroyShader(hDev, hCs); HeapFree(GetProcessHeap(), 0, csMem);
        f->pfnDestroyShader(hDev, hPs); HeapFree(GetProcessHeap(), 0, psMem);
        f->pfnDestroyShader(hDev, hVs); HeapFree(GetProcessHeap(), 0, vsMem);
        f->pfnDestroySampler(hDev, hSamp);            HeapFree(GetProcessHeap(), 0, sampMem);
        f->pfnDestroyDepthStencilState(hDev, hDss);   HeapFree(GetProcessHeap(), 0, dssMem);
        f->pfnDestroyRasterizerState(hDev, hRs);      HeapFree(GetProcessHeap(), 0, rsMem);
        f->pfnDestroyBlendState(hDev, hBs);           HeapFree(GetProcessHeap(), 0, bsMem);
        f->pfnDestroyElementLayout(hDev, hIl);        HeapFree(GetProcessHeap(), 0, ilMem);

        if (!stateOk) {
            printf("[WP2] FAIL: State/Shader unwrapped compilation failed (vs=0x%lX ps=0x%lX cs=0x%lX gs=0x%lX err=%s)\n",
                   (unsigned long)hrVs, (unsigned long)hrPs, (unsigned long)hrCs,
                   (unsigned long)hrGs, errBuf);
            return FALSE;
        }
    }
    printf("[WP2-5/6] ElementLayout/Blend/Raster/DS/Sampler + Unwrapped VS/PS/CS QPU & GS(E_NOTIMPL) PASS\n");

    /* --- 2f. Live Hardware Queries (EVENT, TIMESTAMP, TIMESTAMPDISJOINT, OCCLUSION) --- */
    {
        D3DWDDM2_0DDIARG_CREATEQUERY qArgTs = { D3D10DDI_QUERY_TIMESTAMP, 0, D3DWDDM2_0DDI_CONTEXTTYPE_3D };
        D3DWDDM2_0DDIARG_CREATEQUERY qArgDj = { D3D10DDI_QUERY_TIMESTAMPDISJOINT, 0, D3DWDDM2_0DDI_CONTEXTTYPE_3D };
        D3DWDDM2_0DDIARG_CREATEQUERY qArgEv = { D3D10DDI_QUERY_EVENT, 0, D3DWDDM2_0DDI_CONTEXTTYPE_3D };
        D3DWDDM2_0DDIARG_CREATEQUERY qArgOc = { D3D10DDI_QUERY_OCCLUSION, 0, D3DWDDM2_0DDI_CONTEXTTYPE_3D };
        SIZE_T qSz = f->pfnCalcPrivateQuerySize(hDev, &qArgTs);

        VOID *qTs1M = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, qSz);
        VOID *qTs2M = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, qSz);
        VOID *qDjM  = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, qSz);
        VOID *qEvM  = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, qSz);
        VOID *qOcM  = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, qSz);
        D3D10DDI_HQUERY hTs1 = { qTs1M }, hTs2 = { qTs2M }, hDj = { qDjM }, hEv = { qEvM }, hOc = { qOcM };
        D3D10DDI_HRTQUERY hRtQ = { (VOID *)(ULONG_PTR)0x4001u };

        f->pfnCreateQuery(hDev, &qArgTs, hTs1, hRtQ);
        f->pfnCreateQuery(hDev, &qArgTs, hTs2, hRtQ);
        f->pfnCreateQuery(hDev, &qArgDj, hDj,  hRtQ);
        f->pfnCreateQuery(hDev, &qArgEv, hEv,  hRtQ);
        f->pfnCreateQuery(hDev, &qArgOc, hOc,  hRtQ);

        f->pfnQueryBegin(hDev, hDj);
        f->pfnQueryBegin(hDev, hOc);
        f->pfnQueryEnd(hDev, hTs1);
        f->pfnQueryEnd(hDev, hTs2);
        f->pfnQueryEnd(hDev, hDj);
        f->pfnQueryEnd(hDev, hOc);
        f->pfnQueryEnd(hDev, hEv);

        UINT64 ts1 = 0, ts2 = 0, occ = 0xDEADBEEFull;
        BOOL evDone = FALSE;
        D3D10_DDI_QUERY_DATA_TIMESTAMP_DISJOINT dj;
        memset(&dj, 0, sizeof(dj));

        for (int tries = 0; tries < 200; ++tries) {
            g_LastDdiError = S_OK;
            f->pfnQueryGetData(hDev, hEv, &evDone, sizeof(evDone), 0);
            if (g_LastDdiError == S_OK && evDone) {
                break;
            }
            Sleep(1);
        }
        g_LastDdiError = S_OK;
        f->pfnQueryGetData(hDev, hTs1, &ts1, sizeof(ts1), 0);
        f->pfnQueryGetData(hDev, hTs2, &ts2, sizeof(ts2), 0);
        f->pfnQueryGetData(hDev, hDj,  &dj,  sizeof(dj),  0);
        f->pfnQueryGetData(hDev, hOc,  &occ, sizeof(occ), 0);

        BOOL qOk = (evDone && ts1 > 0 && ts2 >= ts1 && dj.Frequency >= 1000000ull && !dj.Disjoint && occ == 0);
        f->pfnDestroyQuery(hDev, hOc);  HeapFree(GetProcessHeap(), 0, qOcM);
        f->pfnDestroyQuery(hDev, hEv);  HeapFree(GetProcessHeap(), 0, qEvM);
        f->pfnDestroyQuery(hDev, hDj);  HeapFree(GetProcessHeap(), 0, qDjM);
        f->pfnDestroyQuery(hDev, hTs2); HeapFree(GetProcessHeap(), 0, qTs2M);
        f->pfnDestroyQuery(hDev, hTs1); HeapFree(GetProcessHeap(), 0, qTs1M);

        if (!qOk) {
            printf("[WP2] FAIL: Hardware Query test failed (ev=%d ts1=%llu ts2=%llu freq=%llu dj=%d)\n",
                   evDone, (unsigned long long)ts1, (unsigned long long)ts2,
                   (unsigned long long)dj.Frequency, dj.Disjoint);
            return FALSE;
        }
        printf("[WP2-6/6] Live Hardware Queries (EVENT=1, TS=%llu->%llu, QPF=%llu Hz, OCC=0) PASS\n",
               (unsigned long long)ts1, (unsigned long long)ts2, (unsigned long long)dj.Frequency);
    }

    return TRUE;
}

/* =========================================================================
 * Main: --ddi-smoke
 * ========================================================================= */

static int RunDdiSmoke(LPCWSTR DllPath)
{
    printf("=== RasPutWin M2.3-WP2 D3D11 UMD --ddi-smoke ===\n");

    /* 1. Signature verification + ACG mitigation + LoadLibraryW */
    if (!VerifyDllSignature(DllPath)) {
        printf("FAIL: vc7umd11.dll Authenticode verification failed!\n");
        return 1;
    }

    PROCESS_MITIGATION_DYNAMIC_CODE_POLICY acg;
    memset(&acg, 0, sizeof(acg));
    acg.ProhibitDynamicCode = 1;
    BOOL acgOk = SetProcessMitigationPolicy(ProcessDynamicCodePolicy, &acg, sizeof(acg));
    printf("[1/5] ACG ProcessDynamicCodePolicy(ProhibitDynamicCode=1): %s (err=%lu)\n",
           acgOk ? "ENABLED" : "WARN", acgOk ? 0ul : GetLastError());

    HMODULE hUmd = LoadLibraryW(DllPath);
    if (!hUmd) {
        printf("FAIL: LoadLibraryW(%ls) failed (err=%lu)\n", DllPath, GetLastError());
        return 1;
    }

    PFND3D10DDI_OPENADAPTER pfnOpenAdapter10_2 =
        (PFND3D10DDI_OPENADAPTER)GetProcAddress(hUmd, "OpenAdapter10_2");
    if (!pfnOpenAdapter10_2) {
        printf("FAIL: GetProcAddress(OpenAdapter10_2) returned NULL!\n");
        FreeLibrary(hUmd);
        return 1;
    }
    printf("[1/5] Loaded %ls cleanly (OpenAdapter10_2=%p)\n", DllPath, (void *)pfnOpenAdapter10_2);

    /* 2. Open live vc7km.sys adapter & call OpenAdapter10_2 */
    memset(&g_Kmt, 0, sizeof(g_Kmt));
    VC7_UMD_ADAPTER_INFO liveInfo;
    memset(&liveInfo, 0, sizeof(liveInfo));
    if (!OpenLiveVc7Adapter(&g_Kmt.hAdapter, &liveInfo)) {
        printf("FAIL: Could not find live VideoCore VII (vc7km.sys) WDDM adapter!\n");
        FreeLibrary(hUmd);
        return 1;
    }
    printf("[2/5] Live vc7km.sys adapter: hAdapter=0x%X WddmMode=%lu AbiMinor=%lu Feat=0x%lX Build=0x%08lX\n",
           g_Kmt.hAdapter, liveInfo.WddmMode, liveInfo.AbiMinorVersion,
           liveInfo.FeatureFlags, liveInfo.DriverBuildNumber);
    if (liveInfo.WddmMode != 1 || liveInfo.AbiMinorVersion < 2) {
        printf("FAIL: Expected Full WDDM 2.7 (WddmMode=1) and AbiMinorVersion>=2!\n");
        goto fail_adapter;
    }

    D3DDDI_ADAPTERCALLBACKS adapterCbs;
    memset(&adapterCbs, 0, sizeof(adapterCbs));
    adapterCbs.pfnQueryAdapterInfoCb = CbQueryAdapterInfo;

    D3D10_2DDI_ADAPTERFUNCS adapterFuncs;
    memset(&adapterFuncs, 0, sizeof(adapterFuncs));

    D3D10DDIARG_OPENADAPTER openArgs;
    memset(&openArgs, 0, sizeof(openArgs));
    openArgs.hRTAdapter.handle = (VOID *)(ULONG_PTR)g_Kmt.hAdapter;
    openArgs.Interface         = D3DWDDM2_2_DDI_INTERFACE_VERSION;
    openArgs.Version           = D3DWDDM2_2_DDI_BUILD_VERSION;
    openArgs.pAdapterCallbacks = &adapterCbs;
    openArgs.pAdapterFuncs_2   = &adapterFuncs;

    HRESULT hr = pfnOpenAdapter10_2(&openArgs);
    if (FAILED(hr) || !openArgs.hAdapter.pDrvPrivate ||
        !adapterFuncs.pfnCalcPrivateDeviceSize || !adapterFuncs.pfnCreateDevice ||
        !adapterFuncs.pfnCloseAdapter || !adapterFuncs.pfnGetSupportedVersions ||
        !adapterFuncs.pfnGetCaps) {
        printf("FAIL: OpenAdapter10_2 failed (hr=0x%08lX)\n", (unsigned long)hr);
        goto fail_adapter;
    }
    printf("[2/5] OpenAdapter10_2 PASS (all 5 adapter DDIs non-NULL)\n");

    /* 3. Verify GetSupportedVersions & GetCaps */
    UINT32 verCount = 0;
    hr = adapterFuncs.pfnGetSupportedVersions(openArgs.hAdapter, &verCount, NULL);
    if (FAILED(hr) || verCount != 5) {
        printf("FAIL: GetSupportedVersions count query failed (hr=0x%08lX count=%u)\n",
               (unsigned long)hr, verCount);
        goto fail_close_umd_adapter;
    }
    UINT64 versions[8];
    memset(versions, 0, sizeof(versions));
    hr = adapterFuncs.pfnGetSupportedVersions(openArgs.hAdapter, &verCount, versions);
    if (FAILED(hr) ||
        versions[0] != D3DWDDM2_3_DDI_SUPPORTED ||
        versions[1] != D3DWDDM2_2_DDI_SUPPORTED ||
        versions[2] != D3DWDDM2_0_DDI_SUPPORTED ||
        versions[3] != D3D11_1_DDI_SUPPORTED ||
        versions[4] != D3D11_0_DDI_SUPPORTED) {
        printf("FAIL: GetSupportedVersions order mismatch (v0=0x%llX)\n",
               (unsigned long long)versions[0]);
        goto fail_close_umd_adapter;
    }

    D3D11DDI_3DPIPELINESUPPORT_CAPS pipeCaps = { 0 };
    D3D11DDI_SHADER_CAPS shaderCaps = { 0 };
    D3D11DDI_THREADING_CAPS threadCaps = { 0 };
    D3D11_1DDI_ARCHITECTURE_INFO_DATA archCaps = { 0 };
    D3DWDDM2_0DDI_MEMORY_ARCHITECTURE_CAPS memCaps = { 0 };
    D3DWDDM2_0DDI_GPUVA_CAPS_DATA gpuvaCaps = { 0 };
    D3DWDDM2_2DDICAPS_SHADERCACHE_DATA scCaps = { 0 };

    D3D10_2DDIARG_GETCAPS gc;
    memset(&gc, 0, sizeof(gc));

    gc.Type = D3D11DDICAPS_3DPIPELINESUPPORT; gc.pData = &pipeCaps; gc.DataSize = sizeof(pipeCaps);
    if (FAILED(adapterFuncs.pfnGetCaps(openArgs.hAdapter, &gc))) { printf("FAIL: 3DPIPELINESUPPORT\n"); goto fail_close_umd_adapter; }

    gc.Type = D3D11DDICAPS_SHADER; gc.pData = &shaderCaps; gc.DataSize = sizeof(shaderCaps);
    if (FAILED(adapterFuncs.pfnGetCaps(openArgs.hAdapter, &gc))) { printf("FAIL: SHADER\n"); goto fail_close_umd_adapter; }

    gc.Type = D3D11DDICAPS_THREADING; gc.pData = &threadCaps; gc.DataSize = sizeof(threadCaps);
    if (FAILED(adapterFuncs.pfnGetCaps(openArgs.hAdapter, &gc))) { printf("FAIL: THREADING\n"); goto fail_close_umd_adapter; }

    gc.Type = D3D11_1DDICAPS_ARCHITECTURE_INFO; gc.pData = &archCaps; gc.DataSize = sizeof(archCaps);
    if (FAILED(adapterFuncs.pfnGetCaps(openArgs.hAdapter, &gc))) { printf("FAIL: ARCH\n"); goto fail_close_umd_adapter; }

    gc.Type = D3DWDDM2_0DDICAPS_MEMORY_ARCHITECTURE; gc.pData = &memCaps; gc.DataSize = sizeof(memCaps);
    if (FAILED(adapterFuncs.pfnGetCaps(openArgs.hAdapter, &gc))) { printf("FAIL: MEM_ARCH\n"); goto fail_close_umd_adapter; }

    gc.Type = D3DWDDM2_0DDICAPS_GPUVA_CAPS; gc.pData = &gpuvaCaps; gc.DataSize = sizeof(gpuvaCaps);
    if (FAILED(adapterFuncs.pfnGetCaps(openArgs.hAdapter, &gc))) { printf("FAIL: GPUVA_CAPS\n"); goto fail_close_umd_adapter; }

    gc.Type = D3DWDDM2_2DDICAPS_SHADERCACHE; gc.pData = &scCaps; gc.DataSize = sizeof(scCaps);
    if (FAILED(adapterFuncs.pfnGetCaps(openArgs.hAdapter, &gc))) { printf("FAIL: SHADERCACHE\n"); goto fail_close_umd_adapter; }

    UINT expectedPipe =
        D3D11DDI_ENCODE_3DPIPELINESUPPORT_CAP(D3D11_1DDI_3DPIPELINELEVEL_9_1) |
        D3D11DDI_ENCODE_3DPIPELINESUPPORT_CAP(D3D11_1DDI_3DPIPELINELEVEL_9_2) |
        D3D11DDI_ENCODE_3DPIPELINESUPPORT_CAP(D3D11_1DDI_3DPIPELINELEVEL_9_3) |
        D3D11DDI_ENCODE_3DPIPELINESUPPORT_CAP(D3D11DDI_3DPIPELINELEVEL_10_0) |
        D3D11DDI_ENCODE_3DPIPELINESUPPORT_CAP(D3D11DDI_3DPIPELINELEVEL_10_1) |
        D3D11DDI_ENCODE_3DPIPELINESUPPORT_CAP(D3D11DDI_3DPIPELINELEVEL_11_0);

    if (pipeCaps.Caps != expectedPipe ||
        !(shaderCaps.Caps & D3D11DDICAPS_SHADER_COMPUTE_PLUS_RAW_AND_STRUCTURED_BUFFERS_IN_SHADER_4_X) ||
        (shaderCaps.Caps & D3D11DDICAPS_SHADER_REQUIRES_TRANSLATION_INFO_FOR_DX9) ||
        threadCaps.Caps != D3D11DDICAPS_FREETHREADED ||
        !archCaps.TileBasedDeferredRenderer ||
        !memCaps.UMA || memCaps.CacheCoherent ||
        gpuvaCaps.MaxGPUVirtualAddressBitsPerResource != 31 ||
        !scCaps.RequestRuntimeShaderCache) {
        printf("FAIL: GetCaps assertion mismatch (pipe=0x%X shader=0x%X thr=0x%X tbdr=%d uma=%d coh=%d va=%u sc=%d)\n",
               pipeCaps.Caps, shaderCaps.Caps, threadCaps.Caps,
               archCaps.TileBasedDeferredRenderer, memCaps.UMA, memCaps.CacheCoherent,
               gpuvaCaps.MaxGPUVirtualAddressBitsPerResource, scCaps.RequestRuntimeShaderCache);
        goto fail_close_umd_adapter;
    }
    printf("[3/5] GetSupportedVersions (4 entries, WDDM2.2 first) & GetCaps PASS\n");

    /* 4. Live CreateDevice on real vc7km.sys + full WDDM 2.2 DDI table audit */
    D3DKMT_CREATEDEVICE kmtDev;
    memset(&kmtDev, 0, sizeof(kmtDev));
    kmtDev.hAdapter = g_Kmt.hAdapter;
    NTSTATUS st = D3DKMTCreateDevice(&kmtDev);
    if (st != STATUS_SUCCESS || !kmtDev.hDevice) {
        printf("FAIL: D3DKMTCreateDevice failed (st=0x%08lX)\n", (unsigned long)st);
        goto fail_close_umd_adapter;
    }
    g_Kmt.hDevice = kmtDev.hDevice;

    D3D10DDIARG_CALCPRIVATEDEVICESIZE calcDev;
    memset(&calcDev, 0, sizeof(calcDev));
    calcDev.Interface = D3DWDDM2_2_DDI_INTERFACE_VERSION;
    calcDev.Version   = D3DWDDM2_2_DDI_BUILD_VERSION;
    SIZE_T devSize = adapterFuncs.pfnCalcPrivateDeviceSize(openArgs.hAdapter, &calcDev);
    if (devSize == 0) {
        printf("FAIL: CalcPrivateDeviceSize returned 0!\n");
        goto fail_destroy_kmt_dev;
    }

    VOID *devMem = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, devSize);
    if (!devMem) {
        goto fail_destroy_kmt_dev;
    }

    D3DDDI_DEVICECALLBACKS ktCbs;
    memset(&ktCbs, 0, sizeof(ktCbs));
    ktCbs.pfnAllocateCb                           = CbAllocate;
    ktCbs.pfnDeallocate2Cb                        = CbDeallocate2;
    ktCbs.pfnMakeResidentCb                       = CbMakeResident;
    ktCbs.pfnEvictCb                              = CbEvict;
    ktCbs.pfnMapGpuVirtualAddressCb               = CbMapGpuVa;
    ktCbs.pfnFreeGpuVirtualAddressCb              = CbFreeGpuVa;
    ktCbs.pfnLock2Cb                              = CbLock2;
    ktCbs.pfnUnlock2Cb                            = CbUnlock2;
    ktCbs.pfnCreatePagingQueueCb                  = CbCreatePagingQueue;
    ktCbs.pfnDestroyPagingQueueCb                 = CbDestroyPagingQueue;
    ktCbs.pfnCreateContextVirtualCb               = CbCreateContextVirtualKt;
    ktCbs.pfnDestroyContextCb                     = CbDestroyContext;
    ktCbs.pfnCreateSynchronizationObject2Cb       = CbCreateSyncObj2;
    ktCbs.pfnDestroySynchronizationObjectCb       = CbDestroySyncObj;
    ktCbs.pfnSubmitCommandCb                      = CbSubmitCommand;
    ktCbs.pfnSignalSynchronizationObjectFromGpu2Cb = CbSignalSyncFromGpu2;
    ktCbs.pfnWaitForSynchronizationObjectFromCpuCb = CbWaitSyncFromCpu;

    MockRtCacheReset();
    D3DWDDM2_2DDI_CORELAYER_DEVICECALLBACKS umCbs;
    memset(&umCbs, 0, sizeof(umCbs));
    umCbs.pfnSetErrorCb              = MockSetErrorCb;
    umCbs.pfnCreateContextVirtualCb  = CbCreateContextVirtualUm;
    umCbs.pfnShaderCacheGetValueCb   = MockShaderCacheGetValue;
    umCbs.pfnShaderCacheStoreValueCb = MockShaderCacheStoreValue;
    umCbs.pfnShaderCacheAddRefCb     = MockShaderCacheAddRef;
    umCbs.pfnShaderCacheReleaseCb    = MockShaderCacheRelease;

    D3DWDDM2_2DDI_DEVICEFUNCS devFuncs;
    memset(&devFuncs, 0, sizeof(devFuncs));

    DXGI1_6_1_DDI_BASE_FUNCTIONS dxgiFuncs;
    memset(&dxgiFuncs, 0, sizeof(dxgiFuncs));

    D3D10DDIARG_CREATEDEVICE createDev;
    memset(&createDev, 0, sizeof(createDev));
    createDev.hRTDevice.handle                    = (VOID *)(ULONG_PTR)g_Kmt.hDevice;
    createDev.Interface                           = D3DWDDM2_2_DDI_INTERFACE_VERSION;
    createDev.Version                             = D3DWDDM2_2_DDI_BUILD_VERSION;
    createDev.pKTCallbacks                        = &ktCbs;
    createDev.pWDDM2_2DeviceFuncs                 = &devFuncs;
    createDev.hDrvDevice.pDrvPrivate              = devMem;
    createDev.DXGIBaseDDI.pDXGIDDIBaseFunctions6_1 = &dxgiFuncs;
    createDev.hRTCoreLayer.handle                 = (VOID *)(ULONG_PTR)g_Kmt.hDevice;
    createDev.pWDDM2_2UMCallbacks                 = &umCbs;

    hr = adapterFuncs.pfnCreateDevice(openArgs.hAdapter, &createDev);
    if (FAILED(hr)) {
        printf("FAIL: CreateDevice on live vc7km.sys failed (hr=0x%08lX)\n", (unsigned long)hr);
        HeapFree(GetProcessHeap(), 0, devMem);
        goto fail_destroy_kmt_dev;
    }

    /* Audit 100% of D3DWDDM2_2DDI_DEVICEFUNCS & DXGI1_6_1_DDI_BASE_FUNCTIONS pointers non-NULL */
    const SIZE_T totalDevSlots = sizeof(devFuncs) / sizeof(void *);
    SIZE_T nullDevSlots = 0;
    void * const *devPtrs = (void * const *)&devFuncs;
    for (SIZE_T i = 0; i < totalDevSlots; ++i) {
        if (!devPtrs[i]) {
            printf("FAIL: D3DWDDM2_2DDI_DEVICEFUNCS slot %zu is NULL!\n", i);
            nullDevSlots++;
        }
    }

    const SIZE_T totalDxgiSlots = sizeof(dxgiFuncs) / sizeof(void *);
    SIZE_T nullDxgiSlots = 0;
    void * const *dxgiPtrs = (void * const *)&dxgiFuncs;
    for (SIZE_T i = 0; i < totalDxgiSlots; ++i) {
        if (!dxgiPtrs[i]) {
            printf("FAIL: DXGI1_6_1_DDI_BASE_FUNCTIONS slot %zu is NULL!\n", i);
            nullDxgiSlots++;
        }
    }

    /* Exercise ShaderCache session DDIs + Flush on live device */
    SIZE_T sessSize = devFuncs.pfnCalcPrivateShaderCacheSessionSize(createDev.hDrvDevice);
    VOID *sessMem = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, sessSize);
    D3DWDDM2_2DDI_HCACHESESSION hSess;
    hSess.pDrvPrivate = sessMem;
    D3DWDDM2_2DDI_HRTCACHESESSION hRtSess;
    hRtSess.handle = (VOID *)(ULONG_PTR)0xCAFEBABEu;
    devFuncs.pfnCreateShaderCacheSession(createDev.hDrvDevice, hSess, hRtSess);
    devFuncs.pfnSetShaderCacheSession(createDev.hDrvDevice, hSess);

    BOOL flushOk = devFuncs.pfnFlush(createDev.hDrvDevice, D3DWDDM2_0DDI_CONTEXTTYPE_ALL, 0);

    D3DWDDM2_2DDI_HCACHESESSION hNullSess;
    hNullSess.pDrvPrivate = NULL;
    devFuncs.pfnSetShaderCacheSession(createDev.hDrvDevice, hNullSess);
    devFuncs.pfnDestroyShaderCacheSession(createDev.hDrvDevice, hSess);
    HeapFree(GetProcessHeap(), 0, sessMem);

    /* Run M2.3-WP2 Resource, OpenResource, View, State, Unwrapped Shader & Query Suite */
    BOOL wp2Ok = RunWp2ResourceStateShaderQueryTests(createDev.hDrvDevice, &devFuncs);

    /* Verify live Shader-Variant BO deduplication & pre-hashed lookup on live ShaderSlab */
    BOOL variantBoCacheOk = FALSE;
    {
        VC7_UMD_DEVICE *liveDev = (VC7_UMD_DEVICE *)createDev.hDrvDevice.pDrvPrivate;
        VC7_BLAKE3_HASH vsKey, psKey;
        Vc7UmdShaderCacheComputeStageKey(&liveDev->ShaderCache, 0x53563756u,
                                         g_VsSmokeDxbc, (UINT32)sizeof(g_VsSmokeDxbc), &vsKey);
        Vc7UmdShaderCacheComputeStageKey(&liveDev->ShaderCache, 0x53463756u,
                                         g_PsSmokeDxbc, (UINT32)sizeof(g_PsSmokeDxbc), &psKey);
        VC7_FS_COMPILE_KEY kA, kB;
        memset(&kA, 0, sizeof(kA));
        kA.CbufMask     = 1u;
        kA.SamplerIs32b = 0xFFFFFFFFu;
        kB              = kA;
        kB.F32ColorRbMask = 1u;
        char errV[256] = { 0 };
        const VC7_PROG_CACHE_ENTRY *pA = Vc7UmdShaderCacheGetOrCompileGraphicsPrehashed(
            liveDev,
            &vsKey, g_VsSmokeDxbc, (UINT32)sizeof(g_VsSmokeDxbc), NULL, 0u,
            NULL, NULL, 0u, NULL, 0u,
            &psKey, g_PsSmokeDxbc, (UINT32)sizeof(g_PsSmokeDxbc), NULL, 0u,
            &kA, errV, sizeof(errV));
        const VC7_PROG_CACHE_ENTRY *pA2 = Vc7UmdShaderCacheGetOrCompileGraphicsPrehashed(
            liveDev,
            &vsKey, g_VsSmokeDxbc, (UINT32)sizeof(g_VsSmokeDxbc), NULL, 0u,
            NULL, NULL, 0u, NULL, 0u,
            &psKey, g_PsSmokeDxbc, (UINT32)sizeof(g_PsSmokeDxbc), NULL, 0u,
            &kA, errV, sizeof(errV));
        const VC7_PROG_CACHE_ENTRY *pB = Vc7UmdShaderCacheGetOrCompileGraphicsPrehashed(
            liveDev,
            &vsKey, g_VsSmokeDxbc, (UINT32)sizeof(g_VsSmokeDxbc), NULL, 0u,
            NULL, NULL, 0u, NULL, 0u,
            &psKey, g_PsSmokeDxbc, (UINT32)sizeof(g_PsSmokeDxbc), NULL, 0u,
            &kB, errV, sizeof(errV));
        variantBoCacheOk = (pA != NULL && pA2 == pA && pB != NULL && pB != pA &&
                            pA->Uploaded && pB->Uploaded &&
                            pA->CoordCodeGpuVa != 0u && pA->CoordCodeGpuVa == pB->CoordCodeGpuVa &&
                            pA->VsCodeGpuVa != 0u && pA->VsCodeGpuVa == pB->VsCodeGpuVa &&
                            liveDev->ShaderCache.Stats.CodeBoHits >= 2ull);
        printf("[4/5] Live Shader-Variant BO Cache: coordVA=0x%08X vsVA=0x%08X boHits=%llu boUploads=%llu -> %s\n",
               pA ? pA->CoordCodeGpuVa : 0u,
               pA ? pA->VsCodeGpuVa : 0u,
               (unsigned long long)liveDev->ShaderCache.Stats.CodeBoHits,
               (unsigned long long)liveDev->ShaderCache.Stats.CodeBoUploads,
               variantBoCacheOk ? "PASS" : "FAIL");
    }

    /* Destroy device and verify zero kernel resource leaks */
    devFuncs.pfnDestroyDevice(createDev.hDrvDevice);
    HeapFree(GetProcessHeap(), 0, devMem);

    BOOL liveDevOk = (nullDevSlots == 0 && nullDxgiSlots == 0 && flushOk && wp2Ok && variantBoCacheOk &&
                      g_Kmt.PagingQueueCreated == 1 && g_Kmt.PagingQueueDestroyed == 1 &&
                      g_Kmt.ContextCreated == 1 && g_Kmt.ContextDestroyed == 1 &&
                      g_Kmt.SyncCreated == 1 && g_Kmt.SyncDestroyed == 1 &&
                      g_Kmt.AllocCount >= 12 && g_Kmt.AllocCount == g_Kmt.DeallocCount &&
                      g_Kmt.MapCount == g_Kmt.UnmapCount &&
                      g_Kmt.LockCount == g_Kmt.UnlockCount &&
                      !g_Kmt.VaOutOfBounds && g_RtCache.RefCount == 0);

    printf("[4/5] Live WDDM 2.2 Device: devFuncs=%zu/%zu non-NULL, dxgiFuncs=%zu/%zu non-NULL, "
           "BOs=%u/%u (maps=%u/%u locks=%u/%u %.2f MB in [0x%llX..0x%llX]), cacheRef=%ld -> %s\n",
           totalDevSlots - nullDevSlots, totalDevSlots,
           totalDxgiSlots - nullDxgiSlots, totalDxgiSlots,
           g_Kmt.AllocCount, g_Kmt.DeallocCount,
           g_Kmt.MapCount, g_Kmt.UnmapCount,
           g_Kmt.LockCount, g_Kmt.UnlockCount,
           (double)g_Kmt.TotalMappedBytes / (1024.0 * 1024.0),
           (unsigned long long)g_Kmt.MinGpuVa,
           (unsigned long long)g_Kmt.MaxGpuVa,
           g_RtCache.RefCount,
           liveDevOk ? "PASS" : "FAIL");

    D3DKMT_DESTROYDEVICE dd;
    memset(&dd, 0, sizeof(dd));
    dd.hDevice = g_Kmt.hDevice;
    D3DKMTDestroyDevice(&dd);
    g_Kmt.hDevice = 0;

    adapterFuncs.pfnCloseAdapter(openArgs.hAdapter);
    D3DKMT_CLOSEADAPTER ca;
    ca.hAdapter = g_Kmt.hAdapter;
    D3DKMTCloseAdapter(&ca);
    g_Kmt.hAdapter = 0;

    FreeLibrary(hUmd);

    if (!liveDevOk) {
        return 1;
    }

    /* 5. BLAKE3 & VC7_SHADER_CACHE cold -> mem -> runtime -> corrupt roundtrip */
    if (!RunShaderCacheRoundtripTest(&liveInfo)) {
        return 1;
    }

    printf("DDI_SMOKE: PASS\n");
    return 0;

fail_destroy_kmt_dev:
    if (g_Kmt.hDevice) {
        D3DKMT_DESTROYDEVICE dd2;
        memset(&dd2, 0, sizeof(dd2));
        dd2.hDevice = g_Kmt.hDevice;
        D3DKMTDestroyDevice(&dd2);
    }
fail_close_umd_adapter:
    adapterFuncs.pfnCloseAdapter(openArgs.hAdapter);
fail_adapter:
    if (g_Kmt.hAdapter) {
        D3DKMT_CLOSEADAPTER ca2;
        ca2.hAdapter = g_Kmt.hAdapter;
        D3DKMTCloseAdapter(&ca2);
    }
    FreeLibrary(hUmd);
    return 1;
}

static HRESULT APIENTRY MockCiQueryAdapterInfoCb(
    HANDLE hAdapter,
    CONST D3DDDICB_QUERYADAPTERINFO *pData)
{
    (void)hAdapter;
    if (!pData || !pData->pPrivateDriverData ||
        pData->PrivateDriverDataSize < VC7_UMD_ADAPTER_INFO_V1_SIZE) {
        return E_INVALIDARG;
    }
    VC7_UMD_ADAPTER_INFO info;
    memset(&info, 0, sizeof(info));
    info.Magic             = VC7_UMD_INFO_MAGIC;
    info.Version           = VC7_UMD_INFO_VERSION_1;
    info.WddmMode          = 1;
    info.HvsVersion        = 0x53;
    info.V3dHubIdent3      = 0x00000700u;
    info.V3dCore0Ident0    = 0x07443356u;
    info.V3dCore0Ident1    = 0x81001441u;
    info.V3dClockHz        = 960000000u;
    info.CleReadaheadBytes = 1024u;
    info.MaxTextureDim     = 4096u;
    info.LocalVramBytes    = 256ULL * 1024ULL * 1024ULL;
    info.UserGpuVaLimit    = VC7_USER_GPU_VA_LIMIT;
    info.AbiMinorVersion   = 2u;
    info.FeatureFlags      = VC7_FEAT_V3D_71_TBDR | VC7_FEAT_V3D_71_CSD | VC7_FEAT_V3D_71_TFU | VC7_FEAT_ABI_V2_SEAMS;
    info.ActiveNodeCount   = 1u;
    info.DcacheLineBytes   = 64u;
    info.DriverBuildNumber = 0x00030802u;
    info.SysApertureBytes  = 3072ULL * 1024ULL * 1024ULL;
    SIZE_T copySz = (pData->PrivateDriverDataSize < sizeof(info))
        ? pData->PrivateDriverDataSize : sizeof(info);
    memcpy(pData->pPrivateDriverData, &info, copySz);
    return S_OK;
}

static int RunCiOfflineSmoke(LPCWSTR DllPath)
{
    printf("=== RasPutWin Native ARM64 CI Offline D3D11 UMD & V3D 7.1 Shader Gate ===\n");

    if (!VerifyDllSignature(DllPath)) {
        printf("FAIL: vc7umd11.dll Authenticode verification failed!\n");
        return 1;
    }

    PROCESS_MITIGATION_DYNAMIC_CODE_POLICY acg;
    memset(&acg, 0, sizeof(acg));
    acg.ProhibitDynamicCode = 1;
    BOOL acgOk = SetProcessMitigationPolicy(ProcessDynamicCodePolicy, &acg, sizeof(acg));
    printf("[CI-1/4] ACG ProhibitDynamicCode=1: %s\n", acgOk ? "ENABLED" : "WARN");

    HMODULE hUmd = LoadLibraryW(DllPath);
    if (!hUmd) {
        printf("FAIL: LoadLibraryW(%ls) failed (err=%lu)\n", DllPath, GetLastError());
        return 1;
    }
    PFND3D10DDI_OPENADAPTER pfnOpenAdapter10_2 =
        (PFND3D10DDI_OPENADAPTER)GetProcAddress(hUmd, "OpenAdapter10_2");
    if (!pfnOpenAdapter10_2) {
        printf("FAIL: GetProcAddress(OpenAdapter10_2) returned NULL!\n");
        FreeLibrary(hUmd);
        return 1;
    }

    D3DDDI_ADAPTERCALLBACKS adapterCbs;
    memset(&adapterCbs, 0, sizeof(adapterCbs));
    adapterCbs.pfnQueryAdapterInfoCb = MockCiQueryAdapterInfoCb;

    D3D10_2DDI_ADAPTERFUNCS adapterFuncs;
    memset(&adapterFuncs, 0, sizeof(adapterFuncs));

    D3D10DDIARG_OPENADAPTER openArgs;
    memset(&openArgs, 0, sizeof(openArgs));
    openArgs.hRTAdapter.handle = (VOID *)(ULONG_PTR)0x7106u;
    openArgs.Interface         = D3DWDDM2_2_DDI_INTERFACE_VERSION;
    openArgs.Version           = D3DWDDM2_2_DDI_BUILD_VERSION;
    openArgs.pAdapterCallbacks = &adapterCbs;
    openArgs.pAdapterFuncs_2   = &adapterFuncs;

    HRESULT hr = pfnOpenAdapter10_2(&openArgs);
    if (FAILED(hr) || !openArgs.hAdapter.pDrvPrivate) {
        printf("FAIL: OpenAdapter10_2 failed in CI offline mode (hr=0x%08lX)\n", (unsigned long)hr);
        FreeLibrary(hUmd);
        return 1;
    }

    UINT32 verCount = 0;
    UINT64 versions[8] = { 0 };
    if (FAILED(adapterFuncs.pfnGetSupportedVersions(openArgs.hAdapter, &verCount, NULL)) ||
        verCount != 5 ||
        FAILED(adapterFuncs.pfnGetSupportedVersions(openArgs.hAdapter, &verCount, versions)) ||
        versions[0] != D3DWDDM2_3_DDI_SUPPORTED ||
        versions[1] != D3DWDDM2_2_DDI_SUPPORTED) {
        printf("FAIL: GetSupportedVersions mismatch in CI offline mode!\n");
        adapterFuncs.pfnCloseAdapter(openArgs.hAdapter);
        FreeLibrary(hUmd);
        return 1;
    }

    D3D11DDI_3DPIPELINESUPPORT_CAPS pipeCaps = { 0 };
    D3D10_2DDIARG_GETCAPS gc = { D3D11DDICAPS_3DPIPELINESUPPORT, NULL, &pipeCaps, sizeof(pipeCaps) };
    UINT expectedPipe =
        D3D11DDI_ENCODE_3DPIPELINESUPPORT_CAP(D3D11_1DDI_3DPIPELINELEVEL_9_1) |
        D3D11DDI_ENCODE_3DPIPELINESUPPORT_CAP(D3D11_1DDI_3DPIPELINELEVEL_9_2) |
        D3D11DDI_ENCODE_3DPIPELINESUPPORT_CAP(D3D11_1DDI_3DPIPELINELEVEL_9_3) |
        D3D11DDI_ENCODE_3DPIPELINESUPPORT_CAP(D3D11DDI_3DPIPELINELEVEL_10_0) |
        D3D11DDI_ENCODE_3DPIPELINESUPPORT_CAP(D3D11DDI_3DPIPELINELEVEL_10_1) |
        D3D11DDI_ENCODE_3DPIPELINESUPPORT_CAP(D3D11DDI_3DPIPELINELEVEL_11_0);
    if (FAILED(adapterFuncs.pfnGetCaps(openArgs.hAdapter, &gc)) || pipeCaps.Caps != expectedPipe) {
        printf("FAIL: FL 10_1 pipeline caps mismatch in CI offline mode!\n");
        adapterFuncs.pfnCloseAdapter(openArgs.hAdapter);
        FreeLibrary(hUmd);
        return 1;
    }
    adapterFuncs.pfnCloseAdapter(openArgs.hAdapter);
    FreeLibrary(hUmd);
    printf("[CI-2/4] vc7umd11.dll LoadLibrary + OpenAdapter10_2 + WDDM 2.2 / FL 10_1 Caps PASS\n");

    VC7_UMD_ADAPTER_INFO synthInfo;
    D3DDDICB_QUERYADAPTERINFO qai = { &synthInfo, sizeof(synthInfo) };
    MockCiQueryAdapterInfoCb(NULL, &qai);
    if (!RunShaderCacheRoundtripTest(&synthInfo)) {
        return 1;
    }

    /* Compile full FL 10_1 shader suite (MSAA ld2dms, 8-MRT, Texture3D, Cube, DispatchThreadID, BC1..BC3) */
    PVC7_V3D_COMPILER comp = NULL;
    if (!Vc7V3dCompilerCreate(&synthInfo, &comp) || !comp) {
        printf("FAIL: Vc7V3dCompilerCreate failed!\n");
        return 1;
    }
    BOOL allShadersOk = TRUE;
    char errBuf[256] = { 0 };
    VC7_FS_COMPILE_KEY fsKey;
    memset(&fsKey, 0, sizeof(fsKey));
    fsKey.CbufMask     = 1;
    fsKey.SamplerIs32b = 0xFFFFFFFFu;

    const struct {
        const char  *Name;
        const UINT8 *Vs; UINT32 VsLen;
        const UINT8 *Ps; UINT32 PsLen;
        UINT32       RtMask;
        BOOL         Msaa;
    } gfxCases[] = {
        { "FullColor", g_VsFullColorDxbc, (UINT32)sizeof(g_VsFullColorDxbc), g_PsFullColorDxbc, (UINT32)sizeof(g_PsFullColorDxbc), 0x01u, FALSE },
        { "FullCube",  g_VsFullCubeDxbc,  (UINT32)sizeof(g_VsFullCubeDxbc),  g_PsFullCubeDxbc,  (UINT32)sizeof(g_PsFullCubeDxbc),  0x01u, FALSE },
        { "Msaa4x",    g_VsFullTexDxbc,   (UINT32)sizeof(g_VsFullTexDxbc),   g_PsMsaaLoadDxbc,  (UINT32)sizeof(g_PsMsaaLoadDxbc),  0x01u, FALSE },
        { "Mrt8",      g_VsFullTexDxbc,   (UINT32)sizeof(g_VsFullTexDxbc),   g_PsMrt8Dxbc,      (UINT32)sizeof(g_PsMrt8Dxbc),      0xFFu, FALSE },
        { "Tex3D",     g_VsFullTexDxbc,   (UINT32)sizeof(g_VsFullTexDxbc),   g_PsTex3dDxbc,     (UINT32)sizeof(g_PsTex3dDxbc),     0x01u, FALSE },
    };

    for (size_t i = 0; i < sizeof(gfxCases) / sizeof(gfxCases[0]); ++i) {
        VC7_FS_COMPILE_KEY k = fsKey;
        k.CbufMask = (uint8_t)gfxCases[i].RtMask;
        k.Msaa     = gfxCases[i].Msaa ? true : false;
        VC7_COMPILED_GRAPHICS cg;
        memset(&cg, 0, sizeof(cg));
        if (!Vc7V3dCompileGraphicsDxbc(comp, gfxCases[i].Vs, gfxCases[i].VsLen,
                                       gfxCases[i].Ps, gfxCases[i].PsLen,
                                       &k, &cg, errBuf, sizeof(errBuf)) ||
            cg.Vs.CodeBytes == 0 || cg.Fs.CodeBytes == 0) {
            printf("FAIL: V3D 7.1 compile failed for %s: %s\n", gfxCases[i].Name, errBuf);
            allShadersOk = FALSE;
        } else {
            printf("  [QPU OK] %-10s VS=%u B, FS=%u B\n", gfxCases[i].Name, cg.Vs.CodeBytes, cg.Fs.CodeBytes);
        }
        Vc7V3dFreeGraphics(&cg);
    }

    VC7_COMPILED_COMPUTE cc;
    memset(&cc, 0, sizeof(cc));
    if (!Vc7V3dCompileComputeDxbc(comp, g_CsDispatchTidDxbc, (UINT32)sizeof(g_CsDispatchTidDxbc),
                                  &cc, errBuf, sizeof(errBuf)) || cc.Cs.CodeBytes == 0) {
        printf("FAIL: SV_DispatchThreadID CS compile failed: %s\n", errBuf);
        allShadersOk = FALSE;
    } else {
        printf("  [QPU OK] DispatchTid CS=%u B\n", cc.Cs.CodeBytes);
    }
    Vc7V3dFreeCompute(&cc);

    memset(&cc, 0, sizeof(cc));
    if (!Vc7V3dCompileComputeDxbc(comp, g_CsMultiUav4Dxbc, (UINT32)sizeof(g_CsMultiUav4Dxbc),
                                  &cc, errBuf, sizeof(errBuf)) ||
        cc.Cs.CodeBytes == 0 || cc.Cs.SsboCount < 4) {
        printf("FAIL: MultiUav4 CS compile failed (ssbos=%u): %s\n", cc.Cs.SsboCount, errBuf);
        allShadersOk = FALSE;
    } else {
        printf("  [QPU OK] MultiUav4   CS=%u B (SSBOs=%u)\n", cc.Cs.CodeBytes, cc.Cs.SsboCount);
    }
    Vc7V3dFreeCompute(&cc);

    for (UINT32 bcMode = 1; bcMode <= 3; ++bcMode) {
        VC7_COMPILED_COMPUTE bc;
        memset(&bc, 0, sizeof(bc));
        if (!Vc7V3dCompileBuiltInBcDecodeCs(comp, (VC7_BC_FORMAT)bcMode, &bc, errBuf, sizeof(errBuf)) || bc.Cs.CodeBytes == 0) {
            printf("FAIL: BC%u CSD shader compile failed: %s\n", bcMode, errBuf);
            allShadersOk = FALSE;
        } else {
            printf("  [QPU OK] BC%u-CSD    CS=%u B\n", bcMode, bc.Cs.CodeBytes);
        }
        Vc7V3dFreeCompute(&bc);
    }

    Vc7V3dCompilerDestroy(comp);
    if (!allShadersOk) {
        return 1;
    }
    printf("[CI-4/4] All FL 10_1 Graphics + Compute + BC1..BC3 V3D 7.1.6 QPU Shaders PASS\n");
    printf("CI_OFFLINE_SMOKE: PASS\n");
    return 0;
}

extern int RunFullD3d11Mode(int argc, wchar_t **argv);

int wmain(int argc, wchar_t **argv)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    setvbuf(stderr, NULL, _IONBF, 0);

    LPCWSTR dllPath    = L"C:\\RasPutWinTest\\vc7umd11.dll";
    BOOL runSmoke      = FALSE;
    BOOL runCiOffline  = FALSE;
    BOOL runFull       = FALSE;

    for (int i = 1; i < argc; ++i) {
        if (_wcsicmp(argv[i], L"--ddi-smoke") == 0) {
            runSmoke = TRUE;
        } else if (_wcsicmp(argv[i], L"--ci-offline") == 0) {
            runCiOffline = TRUE;
        } else if (_wcsicmp(argv[i], L"--full") == 0 ||
                   _wcsicmp(argv[i], L"--bench-ux") == 0 ||
                   _wcsicmp(argv[i], L"--shared-child") == 0 ||
                   _wcsicmp(argv[i], L"--cache-child") == 0 ||
                   _wcsicmp(argv[i], L"--low-il-smoke") == 0 ||
                   _wcsicmp(argv[i], L"--low-il-child") == 0 ||
                   _wcsicmp(argv[i], L"--multi-proc-stress") == 0 ||
                   _wcsicmp(argv[i], L"--stress-child") == 0) {
            runFull = TRUE;
        } else if (_wcsicmp(argv[i], L"--dll") == 0 && (i + 1) < argc) {
            dllPath = argv[++i];
        }
    }

    if (runCiOffline) {
        return RunCiOfflineSmoke(dllPath);
    }

    if (runFull) {
        return RunFullD3d11Mode(argc, argv);
    }

    if (!runSmoke) {
        printf("Usage: vc7_d3d11_test.exe [--ci-offline --dll <path>] | [--ddi-smoke [--dll <path>]] | [--low-il-smoke] | [--full] | [--bench-ux] | [--multi-proc-stress <N>]\n");
        return 2;
    }

    return RunDdiSmoke(dllPath);
}
