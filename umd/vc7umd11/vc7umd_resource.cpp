/*
 * RasPutWin - VideoCore VII D3D11 UMD Resource Manager & Views (vc7umd_resource.cpp)
 *
 * Implements:
 *   - CheckFormatSupport, CheckMultisampleQualityLevels, CheckCounterInfo, CheckCounter
 *   - CreateResource (11/10), OpenResource, DestroyResource, SetResourceMinLod
 *     enforcing the Frozen 3-Rule Surface Tiling & 3-Tier _CCA=0 Coherency Contracts
 *   - ResourceMap / ResourceUnmap, zero-syscall MAP_WRITE_DISCARD arena renaming
 *     on DYNAMIC buffers (<= 256 KB), MAP_WRITE_NOOVERWRITE, StagingResourceMap,
 *     and ResourceIsStagingBusy
 *   - ShaderResourceView (V3D 7.1 TMU 32B descriptor packing + Rule 3 Linear shadow hook),
 *     RenderTargetView, DepthStencilView, and UnorderedAccessView DDIs
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: MIT
 */

#include "vc7umd11.h"
#include <string.h>

#ifndef STATUS_PENDING
#define STATUS_PENDING ((HRESULT)0x00000103L)
#endif

#ifndef DXGI_DDI_ERR_WASSTILLDRAWING
#define DXGI_DDI_ERR_WASSTILLDRAWING ((HRESULT)0x887A000AL)
#endif

namespace {

static inline UINT64 AlignUp64(UINT64 Val, UINT64 Align)
{
    return (Val + Align - 1ull) & ~(Align - 1ull);
}

static inline UINT32 AlignUp32(UINT32 Val, UINT32 Align)
{
    return (Val + Align - 1u) & ~(Align - 1u);
}

static inline UINT32 MinifyDim(UINT32 Dim, UINT32 Mip)
{
    UINT32 d = (Mip < 31u) ? (Dim >> Mip) : 1u;
    return (d > 0u) ? d : 1u;
}

static inline void ResourceWcBarrier(void)
{
    _WriteBarrier();
#if defined(_M_ARM64)
    __dmb(_ARM64_BARRIER_OSHST);
#else
    MemoryBarrier();
#endif
}

static BOOL IsBcDxgiFormat(DXGI_FORMAT Fmt, VC7_BC_FORMAT *OutBc, UINT32 *OutBlockBytes)
{
    switch (Fmt) {
    case DXGI_FORMAT_BC1_TYPELESS:
    case DXGI_FORMAT_BC1_UNORM:
    case DXGI_FORMAT_BC1_UNORM_SRGB:
        if (OutBc) { *OutBc = VC7_BC1_UNORM; }
        if (OutBlockBytes) { *OutBlockBytes = 8u; }
        return TRUE;
    case DXGI_FORMAT_BC2_TYPELESS:
    case DXGI_FORMAT_BC2_UNORM:
    case DXGI_FORMAT_BC2_UNORM_SRGB:
        if (OutBc) { *OutBc = VC7_BC2_UNORM; }
        if (OutBlockBytes) { *OutBlockBytes = 16u; }
        return TRUE;
    case DXGI_FORMAT_BC3_TYPELESS:
    case DXGI_FORMAT_BC3_UNORM:
    case DXGI_FORMAT_BC3_UNORM_SRGB:
        if (OutBc) { *OutBc = VC7_BC3_UNORM; }
        if (OutBlockBytes) { *OutBlockBytes = 16u; }
        return TRUE;
    default:
        if (OutBc) { *OutBc = (VC7_BC_FORMAT)0; }
        if (OutBlockBytes) { *OutBlockBytes = 0u; }
        return FALSE;
    }
}

/* Compute exact linear layout offset/pitches for a given (Mip, ArrayLayer) */
static void ComputeLinearSubresourceInfo(
    const VC7_UMD_RESOURCE *Res,
    UINT32 Mip,
    UINT32 Layer,
    UINT64 *OutOffset,
    UINT32 *OutRowPitch,
    UINT32 *OutDepthPitch,
    UINT64 *OutTotalBytes)
{
    if (Vc7UmdIsPlanarYuvFormat(Res->DxgiFormat)) {
        UINT32 rp = 0u, p1Off = 0u, p1Pitch = 0u, layerStride = 0u;
        UINT64 total = 0ull;
        UINT32 mw = MinifyDim(Res->Width, Mip);
        UINT32 mh = MinifyDim(Res->Height, Mip);
        UINT32 layers = (Res->ArraySize > 0u) ? Res->ArraySize : 1u;
        Vc7UmdComputePlanarYuvLayout(Res->DxgiFormat, mw, mh, layers,
                                     &rp, &p1Off, &p1Pitch, &layerStride, &total);
        if (OutOffset)     { *OutOffset     = (UINT64)Layer * (UINT64)layerStride; }
        if (OutRowPitch)   { *OutRowPitch   = rp; }
        if (OutDepthPitch) { *OutDepthPitch = layerStride; }
        if (OutTotalBytes) { *OutTotalBytes = total; }
        return;
    }

    UINT32 blockBytes = 0u;
    BOOL isBc = IsBcDxgiFormat(Res->DxgiFormat, NULL, &blockBytes);
    UINT32 bpp = isBc ? 0u : Vc7UmdDxgiFormatBpp(Res->DxgiFormat);
    if (!isBc && bpp == 0u) {
        bpp = 4u;
    }

    UINT32 mips = (Res->MipLevels > 0u) ? Res->MipLevels : 1u;
    UINT32 layers = (Res->ArraySize > 0u) ? Res->ArraySize : 1u;
    UINT64 layerBytes = 0ull;
    UINT64 targetMipOffset = 0ull;
    UINT32 targetRowPitch = 0u;
    UINT32 targetDepthPitch = 0u;

    for (UINT32 m = 0u; m < mips; ++m) {
        UINT32 mw = MinifyDim(Res->Width, m);
        UINT32 mh = MinifyDim(Res->Height, m);
        UINT32 md = MinifyDim(Res->Depth, m);
        UINT32 rowPitch = 0u;
        UINT32 rows = 0u;

        if (isBc) {
            UINT32 bx = (mw + 3u) / 4u;
            UINT32 by = (mh + 3u) / 4u;
            rowPitch = AlignUp32(bx * blockBytes, 64u);
            rows = by;
        } else {
            UINT32 rawRow = mw * bpp;
            if (m == 0u && Res->RowPitch >= rawRow) {
                rowPitch = Res->RowPitch;
            } else if (Res->IsPrimary && m == 0u && (rawRow & 63u) == 0u) {
                /* Primary scanout matches StandardAllocation Width * Cpp */
                rowPitch = rawRow;
            } else {
                rowPitch = AlignUp32(rawRow, 64u);
            }
            rows = mh;
        }

        UINT32 slicePitch = rowPitch * rows;
        UINT64 mipTotal = (UINT64)slicePitch * (UINT64)md;

        if (m == Mip) {
            targetMipOffset  = layerBytes;
            targetRowPitch   = rowPitch;
            targetDepthPitch = slicePitch;
        }
        layerBytes += AlignUp64(mipTotal, 64ull);
    }

    if (OutOffset) {
        *OutOffset = (UINT64)Layer * layerBytes + targetMipOffset;
    }
    if (OutRowPitch) {
        *OutRowPitch = targetRowPitch;
    }
    if (OutDepthPitch) {
        *OutDepthPitch = targetDepthPitch;
    }
    if (OutTotalBytes) {
        *OutTotalBytes = layerBytes * (UINT64)layers;
    }
}

static HRESULT LockResourceBo(VC7_UMD_DEVICE *Dev, VC7_UMD_BO *Bo, BOOL DoNotWait)
{
    if (!Dev || !Bo || !Bo->hAllocation || !Dev->KTCallbacks.pfnLock2Cb) {
        return E_INVALIDARG;
    }
    if (Bo->Locked && Bo->CpuPtr) {
        return S_OK;
    }
    if (Dev->DeviceLost) {
        return D3DDDIERR_DEVICEREMOVED;
    }
    if (!Bo->Resident) {
        (void)Vc7UmdEnsureBoResident(Dev, Bo);
    }
    D3DDDICB_LOCK2 lk;
    memset(&lk, 0, sizeof(lk));
    lk.hAllocation = Bo->hAllocation;
    HRESULT hr = Dev->KTCallbacks.pfnLock2Cb(Dev->hRTDevice.handle, &lk);
    if ((FAILED(hr) || !lk.pData) && !DoNotWait && !Dev->DeviceLost && !Vc7UmdIsDeviceRemovedHr(hr) &&
        (hr == (HRESULT)0xC01E010CL || hr == E_OUTOFMEMORY || hr == (HRESULT)0xC0000017L)) {
        /* Under heavy system page trimming (e.g. Driver Verifier Force IRQL / MmTrim),
         * VidMm Lock2 on large Segment 2 staging surfaces can transiently return
         * STATUS_GRAPHICS_CANT_LOCK_MEMORY; re-pin residency and retry with brief backoff. */
        for (UINT32 retry = 0u; retry < 6u && (FAILED(hr) || !lk.pData) && !Dev->DeviceLost; ++retry) {
            Sleep(2u + retry * 2u);
            if (Dev->KTCallbacks.pfnMakeResidentCb && Dev->hPagingQueue) {
                D3DDDI_MAKERESIDENT mr;
                memset(&mr, 0, sizeof(mr));
                mr.hPagingQueue   = Dev->hPagingQueue;
                mr.NumAllocations = 1;
                mr.AllocationList = &Bo->hAllocation;
                HRESULT hrMr = Dev->KTCallbacks.pfnMakeResidentCb(Dev->hRTDevice.handle, &mr);
                if ((SUCCEEDED(hrMr) || Vc7UmdIsPendingHr(hrMr)) &&
                    mr.PagingFenceValue > 0ull) {
                    (void)Vc7UmdWaitPagingFence(Dev, mr.PagingFenceValue);
                }
            }
            memset(&lk, 0, sizeof(lk));
            lk.hAllocation = Bo->hAllocation;
            hr = Dev->KTCallbacks.pfnLock2Cb(Dev->hRTDevice.handle, &lk);
            if (Vc7UmdIsDeviceRemovedHr(hr)) {
                break;
            }
        }
    }
    if (FAILED(hr) || !lk.pData) {
        if (Vc7UmdIsDeviceRemovedHr(hr) || Dev->DeviceLost) {
            Dev->DeviceLost = TRUE;
            return D3DDDIERR_DEVICEREMOVED;
        }
        return DoNotWait ? DXGI_DDI_ERR_WASSTILLDRAWING : E_OUTOFMEMORY;
    }
    Bo->CpuPtr = lk.pData;
    Bo->Locked = TRUE;
    return S_OK;
}

static VOID UnlockResourceBo(VC7_UMD_DEVICE *Dev, VC7_UMD_BO *Bo)
{
    if (!Dev || !Bo || !Bo->Locked || !Bo->hAllocation || !Dev->KTCallbacks.pfnUnlock2Cb) {
        return;
    }
    D3DDDICB_UNLOCK2 ulk;
    memset(&ulk, 0, sizeof(ulk));
    ulk.hAllocation = Bo->hAllocation;
    (void)Dev->KTCallbacks.pfnUnlock2Cb(Dev->hRTDevice.handle, &ulk);
    Bo->CpuPtr = NULL;
    Bo->Locked = FALSE;
}

static UINT32 ProbeResBoSeg(VC7_UMD_DEVICE *Dev, UINT64 GpuVa)
{
    return Vc7UmdProbeOrSyncMpoBoSeg(Dev, GpuVa, 0u, 0u, FALSE);
}

static HRESULT MakeResidentAndMapBo(
    VC7_UMD_DEVICE *Dev,
    D3DKMT_HANDLE hAllocation,
    UINT64 AlignedBytes,
    VC7_ALLOC_TIER Tier,
    VC7_UMD_BO *OutBo)
{
    if (!Dev || !hAllocation || AlignedBytes == 0 || !OutBo ||
        !Dev->KTCallbacks.pfnMakeResidentCb ||
        !Dev->KTCallbacks.pfnMapGpuVirtualAddressCb) {
        return E_INVALIDARG;
    }

    OutBo->hAllocation = hAllocation;
    OutBo->SizeBytes   = AlignedBytes;
    OutBo->Tier        = Tier;

    D3DDDI_MAKERESIDENT mr;
    memset(&mr, 0, sizeof(mr));
    mr.hPagingQueue   = Dev->hPagingQueue;
    mr.NumAllocations = 1;
    mr.AllocationList = &OutBo->hAllocation;

    HRESULT hr = Dev->KTCallbacks.pfnMakeResidentCb(Dev->hRTDevice.handle, &mr);
    BOOL mrPending = Vc7UmdIsPendingHr(hr);
    if (FAILED(hr) && !mrPending && Tier == Vc7TierCachedReadback &&
        !Dev->DeviceLost && !Vc7UmdIsDeviceRemovedHr(hr)) {
        for (UINT32 retry = 0u; retry < 4u && FAILED(hr) && !mrPending && !Dev->DeviceLost; ++retry) {
            Sleep(2u + retry * 2u);
            memset(&mr, 0, sizeof(mr));
            mr.hPagingQueue   = Dev->hPagingQueue;
            mr.NumAllocations = 1;
            mr.AllocationList = &OutBo->hAllocation;
            hr = Dev->KTCallbacks.pfnMakeResidentCb(Dev->hRTDevice.handle, &mr);
            mrPending = Vc7UmdIsPendingHr(hr);
            if (Vc7UmdIsDeviceRemovedHr(hr)) {
                break;
            }
        }
    }
    if (FAILED(hr) && !mrPending) {
        if (Vc7UmdIsDeviceRemovedHr(hr) || Dev->DeviceLost) {
            Dev->DeviceLost = TRUE;
            return D3DDDIERR_DEVICEREMOVED;
        }
        return E_OUTOFMEMORY;
    }
    OutBo->Resident = TRUE;
    if (mrPending || mr.PagingFenceValue > 0) {
        hr = Vc7UmdWaitPagingFence(Dev, mr.PagingFenceValue);
        if (FAILED(hr)) {
            return hr;
        }
    }

    D3DDDI_MAPGPUVIRTUALADDRESS mapVa;
    memset(&mapVa, 0, sizeof(mapVa));
    mapVa.hPagingQueue     = Dev->hPagingQueue;
    mapVa.MinimumAddress   = VC7_USER_GPU_VA_MIN;
    mapVa.MaximumAddress   = VC7_USER_GPU_VA_LIMIT;
    mapVa.hAllocation      = OutBo->hAllocation;
    mapVa.OffsetInPages    = 0;
    mapVa.SizeInPages      = AlignedBytes / 4096ull;
    mapVa.Protection.Write = 1;

    hr = Dev->KTCallbacks.pfnMapGpuVirtualAddressCb(Dev->hRTDevice.handle, &mapVa);
    BOOL mapPending = Vc7UmdIsPendingHr(hr);
    if (FAILED(hr) && !mapPending) {
        return hr;
    }
    OutBo->GpuVa  = mapVa.VirtualAddress;
    OutBo->Mapped = (mapVa.VirtualAddress != 0ull) ? TRUE : FALSE;
    if (mapPending || mapVa.PagingFenceValue > 0) {
        hr = Vc7UmdWaitPagingFence(Dev, mapVa.PagingFenceValue);
        if (FAILED(hr)) {
            return hr;
        }
    }

    if (mapVa.VirtualAddress < VC7_USER_GPU_VA_MIN ||
        mapVa.VirtualAddress + AlignedBytes > VC7_USER_GPU_VA_LIMIT) {
        return E_FAIL;
    }
    return S_OK;
}

static VOID DestroyResourceAllocation(VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res)
{
    if (!Dev || !Res) {
        return;
    }

    if (Res->InMpoList) {
        if (Res->MpoListPrev) {
            Res->MpoListPrev->MpoListNext = Res->MpoListNext;
        } else if (Dev->MpoResListHead == Res) {
            Dev->MpoResListHead = Res->MpoListNext;
        }
        if (Res->MpoListNext) {
            Res->MpoListNext->MpoListPrev = Res->MpoListPrev;
        } else if (Dev->MpoResListTail == Res) {
            Dev->MpoResListTail = Res->MpoListPrev;
        }
        Res->MpoListPrev = NULL;
        Res->MpoListNext = NULL;
        Res->InMpoList   = FALSE;
    }

    if (Res->ShadowLinearMirror) {
        HeapFree(GetProcessHeap(), 0, Res->ShadowLinearMirror);
        Res->ShadowLinearMirror      = NULL;
        Res->ShadowLinearMirrorBytes = 0;
    }

    if (!Dev->DeviceLost) {
        UINT64 wf = (Res->LastWriteFence > Res->LastReadFence)
                        ? Res->LastWriteFence : Res->LastReadFence;
        if (wf > 0ull) {
            (void)Vc7UmdWaitFenceValue(Dev, wf);
        }
    }

    if (Res->ShadowUifValid) {
        UINT64 shFence = (Res->ShadowUifLastReadFence > Res->LastWriteFence)
            ? Res->ShadowUifLastReadFence : Res->LastWriteFence;
        Vc7UmdBoReleasePooled(Dev, &Res->ShadowUifBo, 0u, shFence);
        Res->ShadowUifValid         = FALSE;
        Res->ShadowUifLastReadFence = 0ull;
    }

    if (Res->HasSeparateStencil) {
        UINT64 stFence = (Res->LastWriteFence > Res->LastReadFence)
            ? Res->LastWriteFence : Res->LastReadFence;
        Vc7UmdBoReleasePooled(Dev, &Res->SeparateStencilBo, VC7_ALLOC_FLAG_DEPTH_STENCIL, stFence);
        Res->HasSeparateStencil = FALSE;
    }

    if (Res->DynBoCount > 0u) {
        UINT64 curFence = (Res->LastWriteFence > Res->LastReadFence)
            ? Res->LastWriteFence : Res->LastReadFence;
        for (UINT32 s = 0u; s < Res->DynBoCount; ++s) {
            if (s == Res->DynBoCurIdx) {
                Res->DynBoRing[s]  = Res->Bo;
                if (curFence > Res->DynBoFence[s]) {
                    Res->DynBoFence[s] = curFence;
                }
            }
        }
        if (Res->DynBoFence[0] > 0ull &&
            (!Dev->pFenceCpuVa || *(volatile UINT64 *)Dev->pFenceCpuVa < Res->DynBoFence[0])) {
            (void)Vc7UmdWaitFenceValue(Dev, Res->DynBoFence[0]);
        }
        Res->Bo = Res->DynBoRing[0];
        for (UINT32 s = 1u; s < Res->DynBoCount; ++s) {
            Vc7UmdBoReleasePooled(Dev, &Res->DynBoRing[s], Res->AllocPriv.Flags, Res->DynBoFence[s]);
        }
        memset(Res->DynBoRing, 0, sizeof(Res->DynBoRing));
        memset(Res->DynBoFence, 0, sizeof(Res->DynBoFence));
        Res->DynBoCount  = 0u;
        Res->DynBoCurIdx = 0u;
    }
    Res->KeepBoLocked = FALSE;

    VC7_UMD_BO *bo = &Res->Bo;
    if (bo->Locked) {
        UnlockResourceBo(Dev, bo);
    }
    if (bo->Mapped && bo->GpuVa && Dev->KTCallbacks.pfnFreeGpuVirtualAddressCb) {
        D3DDDICB_FREEGPUVIRTUALADDRESS fg;
        memset(&fg, 0, sizeof(fg));
        fg.BaseAddress = bo->GpuVa;
        fg.Size        = bo->SizeBytes;
        (void)Dev->KTCallbacks.pfnFreeGpuVirtualAddressCb(Dev->hRTDevice.handle, &fg);
        bo->Mapped = FALSE;
        bo->GpuVa  = 0;
    }
    if (bo->Resident && bo->hAllocation && Dev->KTCallbacks.pfnEvictCb) {
        D3DDDICB_EVICT ev;
        memset(&ev, 0, sizeof(ev));
        ev.NumAllocations = 1;
        ev.AllocationList = &bo->hAllocation;
        (void)Dev->KTCallbacks.pfnEvictCb(Dev->hRTDevice.handle, &ev);
        bo->Resident = FALSE;
    }
    if (bo->hAllocation) {
        if (Dev->KTCallbacks.pfnDeallocate2Cb) {
            D3DDDICB_DEALLOCATE2 d2;
            memset(&d2, 0, sizeof(d2));
            if (Res->hKMResource != 0 && Res->hRTResource.handle != NULL) {
                d2.hResource      = Res->hRTResource.handle;
                d2.NumAllocations = 0;
                d2.HandleList     = NULL;
            } else {
                d2.NumAllocations = 1;
                d2.HandleList     = &bo->hAllocation;
            }
            (void)Dev->KTCallbacks.pfnDeallocate2Cb(Dev->hRTDevice.handle, &d2);
        } else if (Dev->KTCallbacks.pfnDeallocateCb) {
            D3DDDICB_DEALLOCATE d;
            memset(&d, 0, sizeof(d));
            if (Res->hKMResource != 0 && Res->hRTResource.handle != NULL) {
                d.hResource      = Res->hRTResource.handle;
                d.NumAllocations = 0;
                d.HandleList     = NULL;
            } else {
                d.NumAllocations = 1;
                d.HandleList     = &bo->hAllocation;
            }
            (void)Dev->KTCallbacks.pfnDeallocateCb(Dev->hRTDevice.handle, &d);
        }
        bo->hAllocation = 0;
    }
    memset(bo, 0, sizeof(*bo));
}

extern "C" BOOL Vc7UmdRotateResourceBoEx(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_RESOURCE *Res,
    UINT64 BusyFence,
    BOOL KeepLocked,
    BOOL DoNotWait)
{
    const UINT32 kNonPoolFlags =
        VC7_ALLOC_FLAG_PRIMARY | VC7_ALLOC_FLAG_VIDEO_MPO | VC7_ALLOC_FLAG_CONTIGUOUS_40BIT;
    if (!Dev || !Res || !Dev->RingInitialized ||
        Res->IsShared || Res->IsPrimary || Res->IsOpened || Res->IsHevcDpb ||
        Res->IsOffered || Res->DecoderSysBuf != NULL || Res->DynBoCount > 0u ||
        (Res->AllocPriv.Flags & kNonPoolFlags) != 0u ||
        Res->Bo.SizeBytes == 0ull || Res->Bo.SizeBytes > VC7_UMD_BO_POOL_ITEM_MAX) {
        return FALSE;
    }

    if (DoNotWait) {
        UINT32 neededFree = 1u + (Res->ShadowUifValid ? 1u : 0u);
        if (!Vc7UmdBoPoolCanReleaseNonBlocking(Dev, neededFree)) {
            return FALSE;
        }
    }

    UINT64 doneFence    = Dev->pFenceCpuVa ? *(volatile UINT64 *)Dev->pFenceCpuVa : 0ull;
    UINT64 alignedBytes = AlignUp64(Res->Bo.SizeBytes, 4096ull);
    if (Res->HasOrigBo && Res->BoIsPooled && Res->OrigBoFence <= doneFence &&
        Res->OrigBo.hAllocation != 0 && Res->OrigBo.SizeBytes == Res->Bo.SizeBytes &&
        Res->OrigBo.Tier == Res->Bo.Tier &&
        (!KeepLocked ||
         (DoNotWait ? (Res->OrigBo.Locked && Res->OrigBo.CpuPtr != NULL)
                    : SUCCEEDED(LockResourceBo(Dev, &Res->OrigBo, FALSE))))) {
        Vc7UmdBoReleasePooled(Dev, &Res->Bo, Res->AllocPriv.Flags, BusyFence);
        Res->Bo          = Res->OrigBo;
        Res->HasOrigBo   = FALSE;
        Res->OrigBoFence = 0ull;
        Res->BoIsPooled  = FALSE;
        if (Dev->TraceEnabled) {
            Vc7UmdTraceIncBoPoolHits(Dev);
        }
    } else if (Res->LastReadFence > 0ull || Res->LastWriteFence > 0ull || BusyFence > doneFence) {
        if (!Res->HasOrigBo && !Res->BoIsPooled) {
            VC7_UMD_BO newBo;
            memset(&newBo, 0, sizeof(newBo));
            BOOL gotBo = DoNotWait
                ? Vc7UmdBoPoolAcquireNonBlocking(
                      Dev, alignedBytes, Res->Bo.Tier, Res->AllocPriv.Flags, KeepLocked, &newBo)
                : SUCCEEDED(Vc7UmdBoCreate(
                      Dev, Res->Bo.SizeBytes, Res->Bo.Tier, Res->AllocPriv.Flags,
                      KeepLocked, FALSE, &newBo));
            if (!gotBo) {
                return FALSE;
            }
            Res->OrigBo      = Res->Bo;
            Res->OrigBoFence = BusyFence;
            Res->HasOrigBo   = TRUE;
            Res->Bo          = newBo;
            Res->BoIsPooled  = TRUE;
        } else if (Res->BoIsPooled) {
            VC7_UMD_BO newBo;
            memset(&newBo, 0, sizeof(newBo));
            BOOL gotBo = DoNotWait
                ? Vc7UmdBoPoolAcquireNonBlocking(
                      Dev, alignedBytes, Res->Bo.Tier, Res->AllocPriv.Flags, KeepLocked, &newBo)
                : SUCCEEDED(Vc7UmdBoCreate(
                      Dev, Res->Bo.SizeBytes, Res->Bo.Tier, Res->AllocPriv.Flags,
                      KeepLocked, FALSE, &newBo));
            if (!gotBo) {
                return FALSE;
            }
            Vc7UmdBoReleasePooled(Dev, &Res->Bo, Res->AllocPriv.Flags, BusyFence);
            Res->Bo         = newBo;
            Res->BoIsPooled = TRUE;
        } else {
            return FALSE;
        }
    } else {
        return FALSE;
    }

    if (Res->ShadowUifValid) {
        UINT64 shFence = (Res->ShadowUifLastReadFence > BusyFence)
            ? Res->ShadowUifLastReadFence : BusyFence;
        Vc7UmdBoReleasePooled(Dev, &Res->ShadowUifBo, 0u, shFence);
        Res->ShadowUifValid         = FALSE;
        Res->ShadowUifDirty         = TRUE;
        Res->ShadowUifRefreshedSeq  = 0ull;
        Res->ShadowUifLastReadFence = 0ull;
    }

    Vc7UmdUntrackArenaRenamed(Dev, Res);
    Res->ArenaRenamed           = FALSE;
    Res->MappedViaCbShadow      = FALSE;
    Res->ShadowNeedsFlush       = FALSE;
    Res->ActiveAllocBytes       = 0u;
    Res->ActiveGpuVa            = Res->Bo.GpuVa;
    Res->ActiveCpuPtr           = Res->Bo.CpuPtr;
    if (KeepLocked) {
        Res->KeepBoLocked = TRUE;
    }
    Res->LastReadFence          = 0ull;
    Res->LastWriteFence         = 0ull;
    Res->LastWrittenPassId      = 0ull;
    Res->GpuWroteNeedsCacheInval = FALSE;
    Res->CpuCacheDirty          = (Res->Bo.Tier == Vc7TierCachedReadback) ? TRUE : FALSE;
    Res->DirtySubresource       = 0xFFFFFFFFu;
    Dev->DirtyFlags            |= Vc7UmdDirtyFlagsForResource(Res);
    return TRUE;
}

extern "C" BOOL Vc7UmdRotateResourceBo(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_RESOURCE *Res,
    UINT64 BusyFence,
    BOOL KeepLocked)
{
    return Vc7UmdRotateResourceBoEx(Dev, Res, BusyFence, KeepLocked, FALSE);
}

static volatile LONG s_NextUmdHevcSlotId = 0x40000000L;

static VOID LinkHevcDpbResource(VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res)
{
    if (!Dev || !Res || !Res->IsHevcDpb) return;
    Res->HevcDpbPrev = NULL;
    Res->HevcDpbNext = Dev->HevcDpbListHead;
    if (Dev->HevcDpbListHead) {
        Dev->HevcDpbListHead->HevcDpbPrev = Res;
    }
    Dev->HevcDpbListHead = Res;
}

static VOID UnlinkHevcDpbResource(VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res)
{
    if (!Dev || !Res || !Res->IsHevcDpb) return;
    if (Res->HevcDpbPrev) {
        Res->HevcDpbPrev->HevcDpbNext = Res->HevcDpbNext;
    } else if (Dev->HevcDpbListHead == Res) {
        Dev->HevcDpbListHead = Res->HevcDpbNext;
    }
    if (Res->HevcDpbNext) {
        Res->HevcDpbNext->HevcDpbPrev = Res->HevcDpbPrev;
    }
    Res->HevcDpbPrev = NULL;
    Res->HevcDpbNext = NULL;
}

static VOID LinkMpoResource(VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res)
{
    if (!Dev || !Res || Res->InMpoList) return;
    Res->MpoListPrev = Dev->MpoResListTail;
    Res->MpoListNext = NULL;
    if (Dev->MpoResListTail) {
        Dev->MpoResListTail->MpoListNext = Res;
    } else {
        Dev->MpoResListHead = Res;
    }
    Dev->MpoResListTail = Res;
    Res->InMpoList      = TRUE;
}

static BOOL IsDwmCompositorProcess(void)
{
    static volatile LONG s_isDwm = -1;
    LONG cached = s_isDwm;
    if (cached >= 0) {
        return cached != 0;
    }

    BOOL isDwm = (GetModuleHandleW(L"dwmcore.dll") != NULL) ? TRUE : FALSE;
    if (!isDwm) {
        WCHAR pathBuf[MAX_PATH];
        DWORD len = GetModuleFileNameW(NULL, pathBuf, MAX_PATH);
        if (len >= 7u && len < MAX_PATH) {
            const WCHAR *base = pathBuf + len;
            while (base > pathBuf && base[-1] != L'\\' && base[-1] != L'/') {
                --base;
            }
            if ((base[0] == L'd' || base[0] == L'D') &&
                (base[1] == L'w' || base[1] == L'W') &&
                (base[2] == L'm' || base[2] == L'M') &&
                base[3] == L'.' &&
                (base[4] == L'e' || base[4] == L'E') &&
                (base[5] == L'x' || base[5] == L'X') &&
                (base[6] == L'e' || base[6] == L'E') &&
                base[7] == L'\0') {
                isDwm = TRUE;
            }
        }
    }

    InterlockedExchange(&s_isDwm, isDwm ? 1 : 0);
    return isDwm;
}

static void CreateResourceCommon(
    VC7_UMD_DEVICE *Dev,
    CONST D3D10DDI_MIPINFO *pMipInfoList,
    CONST D3D10_DDIARG_SUBRESOURCE_UP *pInitialDataUP,
    D3D10DDIRESOURCE_TYPE Dimension,
    UINT Usage,
    UINT BindFlags,
    UINT MapFlags,
    UINT MiscFlags,
    DXGI_FORMAT Format,
    UINT MipLevels,
    UINT ArraySize,
    UINT SampleCount,
    DXGI_DDI_PRIMARY_DESC *pPrimaryDesc,
    UINT ByteStride,
    D3D11_1DDI_VIDEO_DECODER_BUFFER_TYPE DecoderBufferType,
    D3D10DDI_HRESOURCE hResource,
    D3D10DDI_HRTRESOURCE hRTResource)
{
    VC7_UMD_RESOURCE *res = (VC7_UMD_RESOURCE *)hResource.pDrvPrivate;
    if (!Dev || Dev->Magic != VC7_UMD_DEVICE_MAGIC || !res || !pMipInfoList) {
        Vc7UmdSetError(Dev, E_INVALIDARG);
        return;
    }
    if (!Dev->KTCallbacks.pfnAllocateCb) {
        Vc7UmdSetError(Dev, E_NOTIMPL);
        return;
    }

    memset(res, 0, sizeof(*res));
    res->Magic        = VC7_UMD_RESOURCE_MAGIC;
    res->hRTResource  = hRTResource;
    res->Dimension    = Dimension;
    res->Usage        = Usage;
    res->BindFlags    = BindFlags;
    res->MapFlags     = MapFlags;
    res->MiscFlags    = MiscFlags;
    res->DxgiFormat        = Format;
    res->ByteStride        = ByteStride;
    res->DecoderBufferType = DecoderBufferType;
    res->Width        = (pMipInfoList[0].TexelWidth  > 0u) ? pMipInfoList[0].TexelWidth  : 1u;
    res->Height       = (pMipInfoList[0].TexelHeight > 0u) ? pMipInfoList[0].TexelHeight : 1u;
    res->Depth        = (pMipInfoList[0].TexelDepth  > 0u) ? pMipInfoList[0].TexelDepth  : 1u;
    res->MipLevels    = (MipLevels > 0u) ? MipLevels : 1u;
    if (res->MipLevels > VC7_MAX_MIP_LEVELS) {
        res->MipLevels = VC7_MAX_MIP_LEVELS;
    }
    res->IsCube       = (Dimension == D3D10DDIRESOURCE_TEXTURECUBE) ? TRUE : FALSE;
    res->ArraySize    = (ArraySize > 0u) ? ArraySize : (res->IsCube ? 6u : 1u);
    if (res->IsCube && res->ArraySize < 6u) {
        res->ArraySize = 6u;
    }
    res->SampleCount  = (SampleCount > 0u) ? SampleCount : 1u;
    if (res->SampleCount != 1u && res->SampleCount != 4u) {
        Vc7UmdSetError(Dev, E_INVALIDARG);
        return;
    }
    if (res->SampleCount > 1u && Dimension != D3D10DDIRESOURCE_TEXTURE2D) {
        Vc7UmdSetError(Dev, E_INVALIDARG);
        return;
    }
    const UINT kSharedDdiMiscMask =
        D3D10_DDI_RESOURCE_MISC_SHARED |
        0x100u  /* SHARED_KEYEDMUTEX */ |
        0x800u  /* RESTRICT_SHARED_RESOURCE / SHARED_NTHANDLE */ |
        0x1000u /* D3D11_1DDI_RESOURCE_MISC_RESTRICT_SHARED_RESOURCE_DRIVER */ |
        0x2000u /* D3DWDDM1_3DDI_RESOURCE_MISC_CROSS_ADAPTER */;
    BOOL isBuffer = (Dimension == D3D10DDIRESOURCE_BUFFER ||
                     Dimension == D3D11DDIRESOURCE_BUFFEREX);
    BOOL isPlanarYuv = (!isBuffer && Vc7UmdIsPlanarYuvFormat(Format));
    BOOL isYuy2      = (!isBuffer && Format == DXGI_FORMAT_YUY2);
    BOOL isOptFlipPrimary = (pPrimaryDesc != NULL &&
                             (pPrimaryDesc->Flags & 0x1u /* DXGI_DDI_PRIMARY_OPTIONAL */) != 0u);
    BOOL isDwmProcess     = IsDwmCompositorProcess();
    BOOL isDispFlip = (((isPlanarYuv || isYuy2 || Format == DXGI_FORMAT_R10G10B10A2_UNORM || isDwmProcess) &&
                        (MiscFlags & 0x20000u /* D3DWDDM2_0DDI_RESOURCE_MISC_DISPLAYABLE_SURFACE */) != 0u) ||
                       isOptFlipPrimary);
    res->IsShared = (((MiscFlags & kSharedDdiMiscMask) != 0u) || isDispFlip) ? TRUE : FALSE;

    BOOL hasHvs6Mpo = (Dev->Adapter != NULL &&
                       (Dev->Adapter->Info.FeatureFlags & VC7_FEAT_HVS6_MPO_NV12_P010) != 0u)
                          ? TRUE : FALSE;
    BOOL isMpoRgbFmt = (!isBuffer &&
                        (Format == DXGI_FORMAT_B8G8R8A8_UNORM ||
                         Format == DXGI_FORMAT_B8G8R8X8_UNORM ||
                         Format == DXGI_FORMAT_B8G8R8A8_UNORM_SRGB ||
                         Format == DXGI_FORMAT_B8G8R8X8_UNORM_SRGB ||
                         Format == DXGI_FORMAT_R8G8B8A8_UNORM ||
                         Format == DXGI_FORMAT_R8G8B8A8_UNORM_SRGB ||
                         Format == DXGI_FORMAT_R10G10B10A2_UNORM));
    if (!isBuffer && (BindFlags & D3D11_DDI_BIND_DECODER) != 0u && Usage != D3D10_DDI_USAGE_STAGING) {
        if (!isPlanarYuv ||
            res->Width < 16u || res->Width > 4096u ||
            res->Height < 16u || res->Height > 4096u ||
            (res->Width & 1u) != 0u || (res->Height & 1u) != 0u ||
            res->ArraySize == 0u || res->ArraySize > VC7_UMD_MAX_HEVC_DPB_SLICES) {
            /* WDDM D3D11 UMD contract: only E_OUTOFMEMORY fails CreateResource without d3d11.dll removing Dev */
            Vc7UmdSetError(Dev, E_OUTOFMEMORY);
            return;
        }
    }

    BOOL wantHevcDpb = (isPlanarYuv &&
                        (BindFlags & D3D11_DDI_BIND_DECODER) != 0u &&
                        Usage == D3D10_DDI_USAGE_DEFAULT &&
                        (MapFlags & (D3D10_DDI_CPU_ACCESS_READ | D3D10_DDI_CPU_ACCESS_WRITE)) == 0u &&
                        res->Width >= 16u && res->Width <= 4096u &&
                        res->Height >= 16u && res->Height <= 4096u &&
                        (res->Width & 1u) == 0u && (res->Height & 1u) == 0u &&
                        res->ArraySize <= VC7_UMD_MAX_HEVC_DPB_SLICES &&
                        (res->ArraySize >= 2u ||
                         pPrimaryDesc == NULL ||
                         (BindFlags & D3D10_DDI_BIND_RENDER_TARGET) == 0u) &&
                        Dev->Adapter != NULL &&
                        (Dev->Adapter->Info.FeatureFlags & VC7_FEAT_HEVC_NODE1) != 0u);
    BOOL isPrivateNonMpoYuv = (isPlanarYuv &&
                               !res->IsShared &&
                               !isOptFlipPrimary &&
                               res->ArraySize == 1u);
    BOOL isExactModePrimary = (pPrimaryDesc != NULL &&
                               pPrimaryDesc->ModeDesc.Width > 0u &&
                               pPrimaryDesc->ModeDesc.Height > 0u &&
                               res->Width == pPrimaryDesc->ModeDesc.Width &&
                               res->Height == pPrimaryDesc->ModeDesc.Height);
    BOOL isValidRgbPrimaryShape = (!isBuffer &&
                                   isMpoRgbFmt &&
                                   (BindFlags & D3D11_DDI_BIND_UNORDERED_ACCESS) == 0u &&
                                   Dimension == D3D10DDIRESOURCE_TEXTURE2D &&
                                   !res->IsCube &&
                                   Usage == D3D10_DDI_USAGE_DEFAULT &&
                                   res->SampleCount == 1u &&
                                   res->MipLevels == 1u &&
                                   res->ArraySize == 1u &&
                                   isExactModePrimary);
    /* Keep windowed/XAML/AppContainer RGB8 flip swapchains (StartMenuExperienceHost, Explorer,
     * Chrome UI) in Segment 2 native UIF tiling (CpuVisible=1, zero ShadowUifBo TFU blits in DWM),
     * while promoting <=4K planar YUV (NV12/P010), YUY2, and displayable RGB10A2 swapchains to Segment 1 MPO3. */
    BOOL wantDwmRgbMpo   = (!isBuffer &&
                            isDwmProcess &&
                            isMpoRgbFmt &&
                            !isExactModePrimary &&
                            (BindFlags & D3D11_DDI_BIND_UNORDERED_ACCESS) == 0u &&
                            (isOptFlipPrimary || (MiscFlags & 0x20000u /* DISPLAYABLE_SURFACE */) != 0u));
    BOOL wantVideoRgbMpo = (!isBuffer &&
                            Dev->HasHevcDecoder &&
                            isMpoRgbFmt &&
                            (BindFlags & D3D11_DDI_BIND_UNORDERED_ACCESS) == 0u &&
                            isOptFlipPrimary &&
                            res->Width >= 640u &&
                            res->Height >= 360u);
    BOOL wantRgb10Mpo    = (!isBuffer &&
                            Format == DXGI_FORMAT_R10G10B10A2_UNORM &&
                            (BindFlags & D3D11_DDI_BIND_UNORDERED_ACCESS) == 0u &&
                            (isOptFlipPrimary || (MiscFlags & 0x20000u /* DISPLAYABLE_SURFACE */) != 0u));
    BOOL wantYuy2Mpo     = (isYuy2 &&
                            (res->Width & 1u) == 0u &&
                            (BindFlags & D3D11_DDI_BIND_UNORDERED_ACCESS) == 0u &&
                            (res->IsShared || isOptFlipPrimary || (BindFlags & D3D10_DDI_BIND_SHADER_RESOURCE) == 0u ||
                             (MiscFlags & 0x20000u /* DISPLAYABLE_SURFACE */) != 0u));
    BOOL wantMpoOverlay  = (!isBuffer &&
                            (BindFlags & D3D11_DDI_BIND_UNORDERED_ACCESS) == 0u &&
                            ((isPlanarYuv && !isPrivateNonMpoYuv) || wantRgb10Mpo || wantYuy2Mpo ||
                             wantDwmRgbMpo || wantVideoRgbMpo) &&
                           Dimension == D3D10DDIRESOURCE_TEXTURE2D &&
                           !res->IsCube &&
                           !wantHevcDpb &&
                           hasHvs6Mpo &&
                           res->Width <= 4096u &&
                           res->Height <= 4096u &&
                           Usage == D3D10_DDI_USAGE_DEFAULT &&
                           res->SampleCount == 1u &&
                           res->MipLevels == 1u &&
                           res->ArraySize <= 2u) ? TRUE : FALSE;

    if (pPrimaryDesc != NULL) {
        BOOL canBeScanoutPrimary = (isValidRgbPrimaryShape || (wantMpoOverlay && isOptFlipPrimary));
        if (!canBeScanoutPrimary) {
            /* D3D11 runtime auto-attaches pPrimaryDesc (often with Flags == 0) to offscreen
             * FBOs (e.g. 4K R16G16B16A16_FLOAT / RGBA8) and NV12/P010 DPB textures on display-
             * connected devices when MULTIPLANE_OVERLAY | DISPLAY is advertised. Keep offscreen
             * FBOs in native GPU UIF tiling (and HEVC DPBs in SAND128); only set NO_SCANOUT
             * when DXGI_DDI_PRIMARY_OPTIONAL (0x1) was passed. */
            res->IsPrimary = FALSE;
            if ((pPrimaryDesc->Flags & 0x1u /* DXGI_DDI_PRIMARY_OPTIONAL */) != 0u) {
                pPrimaryDesc->DriverFlags = 0x1u; /* DXGI_DDI_PRIMARY_DRIVER_FLAG_NO_SCANOUT */
            } else {
                pPrimaryDesc->DriverFlags = 0u;
            }
        } else {
            BOOL allowPrimary = TRUE;
            if ((pPrimaryDesc->Flags & 0x1u /* DXGI_DDI_PRIMARY_OPTIONAL */) != 0u) {
                /* DirectFlip-candidate / Flip-model / MPO swapchain backbuffer:
                 * When HVS6 MPO3 is active, permit scanout/flip eligibility on MPO-capable RGB & YUV
                 * swapchains (if DXGK rejects Flags.Primary=1 on a shared NT-handle or sub-screen
                 * surface, our 3-step pfnAllocateCb ladder keeps it Linear in Segment 1 with
                 * FlagsWddm2.Overlay=1 so DWM still promotes it to HVS6 MPO3!). */
                static volatile LONG s_isSandboxedProcess = -1;
                LONG isSandboxed = s_isSandboxedProcess;
                if (isSandboxed < 0) {
                    typedef BOOL (WINAPI *PFN_GetTokenInfo)(HANDLE, TOKEN_INFORMATION_CLASS, LPVOID, DWORD, PDWORD);
                    BOOL detected = FALSE;
                    HMODULE hKb = GetModuleHandleW(L"kernelbase.dll");
                    if (!hKb) {
                        hKb = GetModuleHandleW(L"kernel32.dll");
                    }
                    if (hKb) {
                        PFN_GetTokenInfo pfn = (PFN_GetTokenInfo)(void *)GetProcAddress(hKb, "GetTokenInformation");
                        if (pfn) {
                            const HANDLE hCurrToken = (HANDLE)(LONG_PTR)-4; /* GetCurrentProcessToken() (Win8+) */
                            DWORD flagVal = 0u, retLen = 0u;
                            if (pfn(hCurrToken, (TOKEN_INFORMATION_CLASS)29 /* TokenIsAppContainer */,
                                    &flagVal, sizeof(flagVal), &retLen) && flagVal != 0u) {
                                detected = TRUE;
                            }
                            if (!detected) {
                                ULONG_PTR labelBuf[32]; /* 256B pointer-aligned TOKEN_MANDATORY_LABEL + SID */
                                DWORD labelLen = 0u;
                                if (pfn(hCurrToken, (TOKEN_INFORMATION_CLASS)25 /* TokenIntegrityLevel */,
                                        labelBuf, (DWORD)sizeof(labelBuf), &labelLen) &&
                                    labelLen >= sizeof(TOKEN_MANDATORY_LABEL)) {
                                    const TOKEN_MANDATORY_LABEL *tml = (const TOKEN_MANDATORY_LABEL *)labelBuf;
                                    const UINT8 *bufStart = (const UINT8 *)labelBuf;
                                    const UINT8 *bufEnd   = bufStart + labelLen;
                                    const UINT8 *sidPtr   = (const UINT8 *)tml->Label.Sid;
                                    if (sidPtr != NULL &&
                                        sidPtr >= bufStart &&
                                        (SIZE_T)(bufEnd - sidPtr) >= offsetof(SID, SubAuthority)) {
                                        const SID *sid = (const SID *)sidPtr;
                                        if (sid->Revision == SID_REVISION &&
                                            sid->SubAuthorityCount >= 1u &&
                                            (SIZE_T)(bufEnd - sidPtr) >=
                                                offsetof(SID, SubAuthority) +
                                                (SIZE_T)sid->SubAuthorityCount * sizeof(DWORD) &&
                                            sid->IdentifierAuthority.Value[0] == 0u &&
                                            sid->IdentifierAuthority.Value[1] == 0u &&
                                            sid->IdentifierAuthority.Value[2] == 0u &&
                                            sid->IdentifierAuthority.Value[3] == 0u &&
                                            sid->IdentifierAuthority.Value[4] == 0u &&
                                            sid->IdentifierAuthority.Value[5] == 16u /* SECURITY_MANDATORY_LABEL_AUTHORITY */) {
                                            DWORD rid = sid->SubAuthority[sid->SubAuthorityCount - 1u];
                                            if (rid < (DWORD)SECURITY_MANDATORY_MEDIUM_RID) {
                                                detected = TRUE;
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                    isSandboxed = detected ? 1 : 0;
                    InterlockedExchange(&s_isSandboxedProcess, isSandboxed);
                }
                if (!wantMpoOverlay) {
                    if (pPrimaryDesc->ModeDesc.Width == 0u ||
                        pPrimaryDesc->ModeDesc.Height == 0u ||
                        (MiscFlags & 0x800u /* SHARED_NTHANDLE */) != 0u ||
                        isSandboxed != 0 ||
                        res->Width != pPrimaryDesc->ModeDesc.Width ||
                        res->Height != pPrimaryDesc->ModeDesc.Height) {
                        allowPrimary = FALSE;
                    }
                }
            }
            if (allowPrimary) {
                res->IsPrimary            = TRUE;
                res->VidPnSourceId        = (pPrimaryDesc->VidPnSourceId < 2u)
                                                ? pPrimaryDesc->VidPnSourceId
                                                : 0u;
                pPrimaryDesc->DriverFlags = 0u; /* Allow scanout & multi-buffer Flip */
            } else {
                res->IsPrimary            = FALSE;
                pPrimaryDesc->DriverFlags = 0x1u; /* DXGI_DDI_PRIMARY_DRIVER_FLAG_NO_SCANOUT */
            }
        }
    } else {
        res->IsPrimary = FALSE;
    }

    if (isBuffer) {
        if (res->Width > 0x40000000u) {
            Vc7UmdSetError(Dev, E_OUTOFMEMORY);
            return;
        }
    } else if (res->Width > 16384u || res->Height > 16384u ||
               res->Depth > 2048u || res->ArraySize > 2048u) {
        Vc7UmdSetError(Dev, E_OUTOFMEMORY);
        return;
    }

    res->InternalFormat = Vc7UmdDxgiToPixelFormat(Format, BindFlags, &res->BcFormat);
    if (!isBuffer && res->InternalFormat == VC7_FMT_UNKNOWN) {
        Vc7UmdSetError(Dev, E_INVALIDARG);
        return;
    }

    /* Enforce ABI_AND_SEAMS.md Section 3 (3-Tier _CCA=0) & Section 4 (3-Rule Tiling) */
    VC7_ALLOC_TIER tier = Vc7TierWriteCombined;
    UINT32 allocFlags = 0u;
    if (res->IsPrimary) {
        allocFlags |= VC7_ALLOC_FLAG_PRIMARY;
    }
    if (BindFlags & D3D10_DDI_BIND_RENDER_TARGET) {
        allocFlags |= VC7_ALLOC_FLAG_RENDER_TARGET;
    }
    if (BindFlags & D3D10_DDI_BIND_DEPTH_STENCIL) {
        allocFlags |= VC7_ALLOC_FLAG_DEPTH_STENCIL;
    }
    if (BindFlags & (D3D10_DDI_BIND_SHADER_RESOURCE | D3D11_DDI_BIND_UNORDERED_ACCESS)) {
        allocFlags |= VC7_ALLOC_FLAG_SHADER_RESOURCE;
    }
    if (res->IsShared || isOptFlipPrimary ||
        (MiscFlags & 0x20000u /* D3DWDDM2_0DDI_RESOURCE_MISC_DISPLAYABLE_SURFACE */) != 0u) {
        allocFlags |= VC7_ALLOC_FLAG_SHARED;
    }
    if (res->IsCube) {
        allocFlags |= VC7_ALLOC_FLAG_CUBEMAP;
    }

    UINT64 allocBytes = 4096ull;
    BOOL isHevcDpb = (wantHevcDpb && !res->IsPrimary);
    if (isHevcDpb) {
        /* HEVC-WP5: Hardware BRCM2716 SAND128 DPB texture (4 KB Seg 2 wrapper; KMD lazily
         * allocates ArraySize independent 64B-aligned 40-bit contiguous SAND128+ColMV slices). */
        res->IsHevcDpb  = TRUE;
        res->IsLinear   = TRUE;
        res->TilingMode = VC7_TILING_SAND128;
        {
            UINT32 pidSalt = ((GetCurrentProcessId() * 2654435761u) & 0x3FFF0000u) | 0x40000000u;
            UINT32 seq16   = (UINT32)InterlockedIncrement(&s_NextUmdHevcSlotId) & 0xFFFFu;
            if (seq16 == 0u) {
                seq16 = (UINT32)InterlockedIncrement(&s_NextUmdHevcSlotId) & 0xFFFFu;
            }
            res->HevcAllocSlot = pidSalt | seq16;
        }
        allocFlags |= VC7_ALLOC_FLAG_CONTIGUOUS_40BIT;

        UINT32 colH    = AlignUp32(res->Height, 64u);
        UINT32 numCols = (Format == DXGI_FORMAT_P010)
            ? ((res->Width + 95u) / 96u)
            : ((res->Width + 127u) / 128u);
        UINT32 lumaBytes   = numCols * 128u * colH;
        UINT32 chromaOff   = AlignUp32(lumaBytes, 4096u);
        UINT32 chromaBytes = numCols * 128u * (colH / 2u);

        res->SandCol128StrideRows   = colH;
        res->SandUvCol128StrideRows = colH / 2u;
        res->RowPitch               = colH;
        res->Plane1OffsetBytes      = chromaOff;
        res->Plane1PitchBytes       = colH / 2u;
        res->SandSliceBindBytes     = AlignUp32(chromaOff + chromaBytes, 4096u);
        res->DepthPitch             = res->SandSliceBindBytes;
        res->SizeBytes              = 4096ull;
        res->ShadowUifSingleSlice   = TRUE;
        res->ShadowUifCachedSlice   = 0xFFFFFFFFu;
        allocBytes                  = 4096ull;
    } else if (isYuy2) {
        /* BD-06: Packed 4:2:2 YUY2 resource (Linear 2 B/px; Segment-1 MPO candidates reserve
         * a co-located NV12 scanout region at Plane1OffsetBytes for HVS6 MPO3 scanout). */
        res->IsLinear   = TRUE;
        res->TilingMode = VC7_TILING_RASTER;
        if ((res->Width & 1u) != 0u) {
            Vc7UmdSetError(Dev, E_OUTOFMEMORY);
            return;
        }
        if (Usage == D3D10_DDI_USAGE_STAGING) {
            allocFlags |= VC7_ALLOC_FLAG_STAGING;
            if (MapFlags & D3D10_DDI_CPU_ACCESS_READ) {
                tier = Vc7TierCachedReadback;
                allocFlags |= VC7_ALLOC_FLAG_CPU_READBACK;
            }
        } else if (wantMpoOverlay || res->IsPrimary) {
            if (wantMpoOverlay || !res->IsPrimary) {
                allocFlags |= VC7_ALLOC_FLAG_VIDEO_MPO | VC7_ALLOC_FLAG_CONTIGUOUS_40BIT;
            }
        }
        res->RowPitch   = AlignUp32(res->Width * 2u, 64u);
        res->DepthPitch = AlignUp32(res->RowPitch * res->Height, 64u);
        res->SizeBytes  = (UINT64)res->DepthPitch * (UINT64)res->ArraySize;
        allocBytes      = AlignUp64(res->SizeBytes, 4096ull);
        if ((allocFlags & (VC7_ALLOC_FLAG_PRIMARY | VC7_ALLOC_FLAG_VIDEO_MPO)) != 0u &&
            res->ArraySize == 1u) {
            UINT32 nv12Pitch = AlignUp32(res->Width, 64u);
            UINT32 evenH     = AlignUp32(res->Height, 2u);
            UINT32 nv12Off   = (UINT32)allocBytes;
            UINT64 nv12Bytes = (UINT64)nv12Pitch * (UINT64)(evenH + (evenH / 2u));
            res->Plane1OffsetBytes = nv12Off;
            res->Plane1PitchBytes  = nv12Pitch;
            res->Yuy2ScanoutDirty  = TRUE;
            allocBytes             = AlignUp64((UINT64)nv12Off + nv12Bytes, 4096ull);
        }
    } else if (isPlanarYuv) {
        /* Multi-plane YUV (NV12 / P010): Linear contiguous Y (H rows) + UV (H/2 rows).
         * Non-staging ArraySize <= 2 video surfaces prefer Segment 1 (HVS6 MPO3 ready)
         * with automatic Segment 2 fallback if Segment 1 is full. */
        res->IsLinear   = TRUE;
        res->TilingMode = VC7_TILING_RASTER;
        if (Usage == D3D10_DDI_USAGE_STAGING) {
            allocFlags |= VC7_ALLOC_FLAG_STAGING;
            if (MapFlags & D3D10_DDI_CPU_ACCESS_READ) {
                tier = Vc7TierCachedReadback;
                allocFlags |= VC7_ALLOC_FLAG_CPU_READBACK;
            }
        } else if (res->ArraySize <= 2u && !isPrivateNonMpoYuv &&
                   res->Width <= 4096u && res->Height <= 4096u) {
            allocFlags |= VC7_ALLOC_FLAG_VIDEO_MPO | VC7_ALLOC_FLAG_CONTIGUOUS_40BIT;
        }
        UINT32 rp = 0u, p1Off = 0u, p1Pitch = 0u, layerStride = 0u;
        UINT64 totalYuv = 0ull;
        Vc7UmdComputePlanarYuvLayout(Format, res->Width, res->Height, res->ArraySize,
                                     &rp, &p1Off, &p1Pitch, &layerStride, &totalYuv);
        res->RowPitch          = rp;
        res->Plane1OffsetBytes = p1Off;
        res->Plane1PitchBytes  = p1Pitch;
        res->DepthPitch        = layerStride;
        res->SizeBytes         = totalYuv;
        allocBytes             = AlignUp64(totalYuv, 4096ull);
        /* BD-04: Pad single-slice Segment-1 MPO YUV swapchain buffers to fit SAND128/P030
         * columns (ColH = AlignUp(H, 64)) plus 1 trailing 4-KB 'S128' runtime tag page. */
        if ((allocFlags & (VC7_ALLOC_FLAG_PRIMARY | VC7_ALLOC_FLAG_VIDEO_MPO)) != 0u &&
            res->ArraySize == 1u && Usage == D3D10_DDI_USAGE_DEFAULT) {
            UINT32 sColH  = AlignUp32(res->Height, 64u);
            UINT32 sCols  = (Format == DXGI_FORMAT_P010)
                ? ((res->Width + 95u) / 96u)
                : ((res->Width + 127u) / 128u);
            UINT32 sUvOff = AlignUp32(sCols * 128u * sColH, 4096u);
            UINT64 sTotal = AlignUp64((UINT64)sUvOff + (UINT64)sCols * 128ull * (UINT64)(sColH / 2u), 4096ull);
            UINT64 payload = (allocBytes > sTotal) ? allocBytes : sTotal;
            res->SandSwapMetaPage4K = (UINT32)(payload >> 12);
            allocBytes              = payload + 4096ull;
        }
    } else if (res->IsPrimary || wantMpoOverlay) {
        /* Rule 1: Display Primary or Displayable MPO3 RGB SwapChain -> Segment 1 Linear WC */
        res->IsLinear   = TRUE;
        res->TilingMode = VC7_TILING_RASTER;
        tier = Vc7TierWriteCombined;
        if (wantMpoOverlay || !res->IsPrimary) {
            allocFlags |= VC7_ALLOC_FLAG_VIDEO_MPO | VC7_ALLOC_FLAG_CONTIGUOUS_40BIT;
        }
        UINT64 totalLinear = 0ull;
        ComputeLinearSubresourceInfo(res, 0u, 0u, NULL, &res->RowPitch, &res->DepthPitch, &totalLinear);
        res->SizeBytes = totalLinear;
        allocBytes = AlignUp64(totalLinear, 4096ull);
    } else if (isBuffer && DecoderBufferType != D3D11_1DDI_VIDEO_DECODER_BUFFER_UNKNOWN) {
        /* D3D11VA Decoder Buffer (PicParams / Qmatrix / SliceControl / Bitstream):
         * Keep a cached CPU heap buffer for zero-WC-read parsing & zero-syscall Map/Unmap,
         * backed by a tiny 4 KB Seg 2 handle wrapper so d3d11.dll lifetime stays valid. */
        res->IsLinear   = TRUE;
        res->SizeBytes  = (UINT64)res->Width;
        res->RowPitch   = res->Width;
        res->DepthPitch = res->Width;
        res->DecoderSysBuf = (UINT8 *)HeapAlloc(
            GetProcessHeap(), HEAP_ZERO_MEMORY, (res->Width > 0u) ? (SIZE_T)res->Width : 64u);
        if (!res->DecoderSysBuf) {
            Vc7UmdSetError(Dev, E_OUTOFMEMORY);
            return;
        }
        allocBytes = 4096ull;
    } else if (isBuffer) {
        /* Rule 1: Linear buffer (Staging read -> Tier 3 CachedReadback, else Tier 1 WC) */
        res->IsLinear = TRUE;
        if (Usage == D3D10_DDI_USAGE_STAGING) {
            allocFlags |= VC7_ALLOC_FLAG_STAGING;
            if (MapFlags & D3D10_DDI_CPU_ACCESS_READ) {
                tier = Vc7TierCachedReadback;
                allocFlags |= VC7_ALLOC_FLAG_CPU_READBACK;
            }
        }
        res->SizeBytes  = (UINT64)res->Width;
        res->RowPitch   = res->Width;
        res->DepthPitch = res->Width;
        allocBytes      = AlignUp64(res->SizeBytes, 4096ull);
    } else if (Usage == D3D10_DDI_USAGE_STAGING || Usage == D3D10_DDI_USAGE_DYNAMIC) {
        /* Rule 1: CPU-mapped Staging or Dynamic texture -> Linear */
        res->IsLinear = TRUE;
        if (Usage == D3D10_DDI_USAGE_STAGING) {
            allocFlags |= VC7_ALLOC_FLAG_STAGING;
            if (MapFlags & D3D10_DDI_CPU_ACCESS_READ) {
                tier = Vc7TierCachedReadback;
                allocFlags |= VC7_ALLOC_FLAG_CPU_READBACK;
            }
        }
        UINT64 totalLinear = 0ull;
        ComputeLinearSubresourceInfo(res, 0u, 0u, NULL, &res->RowPitch, &res->DepthPitch, &totalLinear);
        res->SizeBytes = totalLinear;
        allocBytes = AlignUp64(totalLinear, 4096ull);
    } else {
        /* Rule 2: DEFAULT / IMMUTABLE non-primary 2D/Cube/1D/3D/2DMS -> Vc7LayoutUif (Tier 1 WC) */
        res->IsLinear = FALSE;
        tier = Vc7TierWriteCombined;
        BOOL is3D = (Dimension == D3D10DDIRESOURCE_TEXTURE3D) ? TRUE : FALSE;
        if (!Vc7V3dComputeImageLayout3DMsaa(
                res->Width, res->Height, res->Depth, res->MipLevels,
                res->ArraySize, res->IsCube ? true : false,
                is3D ? true : false, res->SampleCount,
                res->InternalFormat, true, &res->Layout)) {
            Vc7UmdSetError(Dev, E_OUTOFMEMORY);
            return;
        }
        res->RowPitch   = res->Layout.Slices[0].Stride;
        res->DepthPitch = is3D ? res->Layout.Slices[0].SizeBytes : res->Layout.LayerStrideBytes;
        res->SizeBytes  = (UINT64)res->Layout.TotalBytes;
        allocBytes      = AlignUp64(res->SizeBytes, 4096ull);
    }

    if (allocBytes == 0ull) {
        allocBytes = 4096ull;
    }

    /* Populate Frozen 96-byte VC7_ALLOC_PRIV v2 */
    VC7_ALLOC_PRIV *priv = &res->AllocPriv;
    memset(priv, 0, sizeof(*priv));
    priv->Magic         = VC7_ALLOC_PRIV_MAGIC;
    priv->Version       = VC7_ALLOC_PRIV_VERSION_2;
    priv->Tier          = (ULONG)tier;
    priv->Flags         = allocFlags;
    priv->SizeBytes     = allocBytes;
    priv->Width         = res->Width;
    priv->Height        = res->Height;
    priv->PitchBytes    = res->RowPitch;
    priv->Format        = Vc7UmdDxgiToD3dddiFormat(Format);
    priv->Layout        = res->IsHevcDpb ? 2UL : (res->IsLinear ? 0UL : 1UL); /* 0 = Linear, 1 = Uif, 2 = Sand128 */
    priv->VidPnSourceId = res->VidPnSourceId;
    priv->MipLevels     = (USHORT)res->MipLevels;
    priv->ArraySize     = (USHORT)((Dimension == D3D10DDIRESOURCE_TEXTURE3D) ? res->Depth : res->ArraySize);
    priv->DxgiFormat    = (ULONG)Format;
    if (res->IsLinear) {
        priv->TilingMode            = res->TilingMode;
        priv->UifPaddedHeightBlocks = 0u;
        priv->LayerStrideBytes      = res->DepthPitch;
        priv->Plane1OffsetBytes     = res->Plane1OffsetBytes;
        priv->Plane1PitchBytes      = res->Plane1PitchBytes;
        priv->ColorSpace            = 0u;
        priv->ModifierCookie        = res->IsHevcDpb
            ? (ULONGLONG)res->HevcAllocSlot
            : ((res->SandSwapMetaPage4K != 0u)
                   ? (((ULONGLONG)0x53313238UL << 32) | (ULONGLONG)res->SandSwapMetaPage4K)
                   : 0ull);
    } else {
        res->TilingMode             = res->Layout.Slices[0].Tiling;
        priv->TilingMode            = res->Layout.Slices[0].Tiling;
        priv->UifPaddedHeightBlocks = res->Layout.Slices[0].PaddedHeightUifBlocks;
        priv->LayerStrideBytes      = res->Layout.LayerStrideBytes;
    }

    /* Allocate kernel BO via pfnAllocateCb */
    D3DDDI_ALLOCATIONINFO2 allocInfo;
    memset(&allocInfo, 0, sizeof(allocInfo));
    allocInfo.pPrivateDriverData    = priv;
    allocInfo.PrivateDriverDataSize = sizeof(*priv);
    if (res->IsPrimary) {
        allocInfo.Flags.Primary = 1;
        allocInfo.VidPnSourceId = res->VidPnSourceId;
    }

    D3DDDICB_ALLOCATE allocCb;
    memset(&allocCb, 0, sizeof(allocCb));
    if ((priv->Flags & (VC7_ALLOC_FLAG_PRIMARY | VC7_ALLOC_FLAG_VIDEO_MPO)) != 0u) {
        static volatile LONG s_MpoCookieSeq = 0;
        UINT32 seq     = (UINT32)InterlockedIncrement(&s_MpoCookieSeq);
        priv->Reserved = (UINT32)GetCurrentProcessId() ^ 0x5A3C96E1u;
        priv->PadV1    = (seq << 1) | 1u;
    }
    allocCb.hResource             = hRTResource.handle;
    allocCb.NumAllocations        = 1;
    allocCb.pAllocationInfo2      = &allocInfo;
    /* Always attach frozen 96-byte VC7_ALLOC_PRIV to hKMResource so cross-process
     * FLIP_SEQUENTIAL / FLIP_DISCARD / DComp / SharedImage NT-handle opens succeed
     * even when D3D11 omits legacy D3D10_DDI_RESOURCE_MISC_SHARED (0x2). */
    allocCb.pPrivateDriverData    = priv;
    allocCb.PrivateDriverDataSize = sizeof(*priv);

    VC7_UMD_RESOURCE *deferredSharedRestore[16];
    UINT32 deferredSharedCount = 0u;
    auto RestoreDeferredShared = [&]() {
        for (UINT32 di = 0u; di < deferredSharedCount; ++di) {
            if (deferredSharedRestore[di] && !deferredSharedRestore[di]->Bo.Resident) {
                (void)Vc7UmdEnsureBoResident(Dev, &deferredSharedRestore[di]->Bo);
            }
        }
        deferredSharedCount = 0u;
    };

    HRESULT hr = Dev->KTCallbacks.pfnAllocateCb(Dev->hRTDevice.handle, &allocCb);
    /* BD-09: When Segment 1 (256 MB) is full of non-scanout SharedImage video textures
     * (!cand->IsPrimary), displace the minimum number of SharedImage BOs (1 at a time) and
     * defer restoring them into Segment 2 until AFTER this real Flags.Primary=1 MPO SwapChain
     * buffer completes MakeResidentAndMapBo in Segment 1 (before D3DKMTCreateSwapChain pins
     * the swapchain's residency). If Segment 1 is already 100% full of Primary swapchains,
     * fall back to transient pin-room eviction for pfnAllocateCb. */
    if ((FAILED(hr) || !allocInfo.hAllocation) &&
        res->IsPrimary && wantMpoOverlay && !isHevcDpb && !isBuffer &&
        pPrimaryDesc != NULL && (pPrimaryDesc->Flags & 0x1u /* DXGI_DDI_PRIMARY_OPTIONAL */) != 0u &&
        Dev->KTCallbacks.pfnEvictCb != NULL && Dev->MpoResListHead != NULL) {
        if (Dev->RingInitialized && (Dev->ActivePass.Active || Dev->PendingClearCount > 0u ||
                                     Dev->Ring[Dev->CurRingSlot].PacketCount > 0u)) {
            (void)Vc7UmdEndPass(Dev);
            Vc7UmdFlushAllPendingClears(Dev);
            (void)Vc7UmdFlushCommandStream(Dev, FALSE);
        }

        /* Evict oldest Segment-1 MPO BOs (FIFO/LRU order, e.g. SharedImage pool textures)
         * 1-by-1 so this newly created Flags.Primary=1 MPO SwapChain buffer claims Segment 1
         * during MakeResidentAndMapBo while displaced older BOs spill cleanly to Segment 2. */
        for (VC7_UMD_RESOURCE *cand = Dev->MpoResListHead;
             cand != NULL && deferredSharedCount < 16u && (FAILED(hr) || !allocInfo.hAllocation);
             cand = cand->MpoListNext) {
            if (cand == res || !cand->Bo.hAllocation || !cand->Bo.Resident ||
                cand->Bo.Locked || cand->MapRefCount > 0u || cand->IsOffered ||
                (cand->IsPrimary && (cand->AllocPriv.Flags & VC7_ALLOC_FLAG_VIDEO_MPO) == 0u) ||
                (cand->AllocPriv.Flags & VC7_ALLOC_FLAG_VIDEO_MPO) == 0u ||
                ProbeResBoSeg(Dev, cand->Bo.GpuVa) != 1u) {
                continue;
            }
            UINT64 wf = (cand->LastWriteFence > cand->LastReadFence)
                            ? cand->LastWriteFence : cand->LastReadFence;
            if (Dev->NextFenceValue > wf) {
                wf = Dev->NextFenceValue;
            }
            if (wf > 0ull) {
                (void)Vc7UmdWaitFenceValue(Dev, wf);
            }
            D3DDDICB_EVICT ev;
            memset(&ev, 0, sizeof(ev));
            ev.NumAllocations             = 1u;
            ev.AllocationList             = &cand->Bo.hAllocation;
            ev.Flags.EvictOnlyIfNecessary = 0u;
            if (SUCCEEDED(Dev->KTCallbacks.pfnEvictCb(Dev->hRTDevice.handle, &ev))) {
                cand->Bo.Resident      = FALSE;
                cand->MpoConfirmedSeg1 = FALSE;
                deferredSharedRestore[deferredSharedCount++] = cand;
                for (UINT32 attempt = 0u; attempt < 3u && (FAILED(hr) || !allocInfo.hAllocation); ++attempt) {
                    if (attempt > 0u) {
                        Sleep(1);
                    }
                    memset(&allocInfo, 0, sizeof(allocInfo));
                    allocInfo.pPrivateDriverData    = priv;
                    allocInfo.PrivateDriverDataSize = sizeof(*priv);
                    allocInfo.Flags.Primary         = 1;
                    allocInfo.VidPnSourceId         = res->VidPnSourceId;
                    memset(&allocCb, 0, sizeof(allocCb));
                    allocCb.hResource               = hRTResource.handle;
                    allocCb.NumAllocations          = 1;
                    allocCb.pAllocationInfo2        = &allocInfo;
                    allocCb.pPrivateDriverData      = priv;
                    allocCb.PrivateDriverDataSize   = sizeof(*priv);
                    hr = Dev->KTCallbacks.pfnAllocateCb(Dev->hRTDevice.handle, &allocCb);
                }
            }
        }
    }
    if ((FAILED(hr) || !allocInfo.hAllocation) && !isHevcDpb && !isBuffer &&
        wantMpoOverlay && pPrimaryDesc != NULL &&
        (pPrimaryDesc->Flags & 0x1u /* DXGI_DDI_PRIMARY_OPTIONAL */) != 0u) {
        if (res->IsPrimary) {
            /* Step 2a: If DXGK rejected Flags.Primary=1 (e.g. SHARED_NTHANDLE / sub-screen surface),
             * retry Linear Segment 1 MPO backing keeping DriverFlags=0 (scanout/MPO eligible). */
            res->IsPrimary            = FALSE;
            pPrimaryDesc->DriverFlags = 0u;
            priv->Flags               = (priv->Flags & ~VC7_ALLOC_FLAG_PRIMARY) |
                                        VC7_ALLOC_FLAG_VIDEO_MPO | VC7_ALLOC_FLAG_CONTIGUOUS_40BIT;
            UINT64 totalLinRetry = 0ull;
            if (isPlanarYuv) {
                totalLinRetry = res->SizeBytes;
            } else {
                ComputeLinearSubresourceInfo(res, 0u, 0u, NULL, &res->RowPitch, &res->DepthPitch, &totalLinRetry);
                res->SizeBytes = totalLinRetry;
            }
            allocBytes = AlignUp64(totalLinRetry, 4096ull);
            if (isYuy2 && res->Plane1OffsetBytes > 0u) {
                UINT32 evenH = AlignUp32(res->Height, 2u);
                res->Plane1OffsetBytes = (UINT32)allocBytes;
                allocBytes = AlignUp64(allocBytes + (UINT64)res->Plane1PitchBytes * (UINT64)(evenH + (evenH / 2u)), 4096ull);
            } else if (isPlanarYuv && res->SandSwapMetaPage4K != 0u) {
                UINT32 sColH  = AlignUp32(res->Height, 64u);
                UINT32 sCols  = (Format == DXGI_FORMAT_P010) ? ((res->Width + 95u) / 96u) : ((res->Width + 127u) / 128u);
                UINT32 sUvOff = AlignUp32(sCols * 128u * sColH, 4096u);
                UINT64 sTotal = AlignUp64((UINT64)sUvOff + (UINT64)sCols * 128ull * (UINT64)(sColH / 2u), 4096ull);
                UINT64 payload = (allocBytes > sTotal) ? allocBytes : sTotal;
                res->SandSwapMetaPage4K = (UINT32)(payload >> 12);
                priv->ModifierCookie    = ((ULONGLONG)0x53313238UL << 32) | (ULONGLONG)res->SandSwapMetaPage4K;
                allocBytes              = payload + 4096ull;
            }
            if (allocBytes == 0ull) allocBytes = 4096ull;
            priv->SizeBytes         = allocBytes;
            priv->PitchBytes        = res->RowPitch;
            priv->Plane1OffsetBytes = res->Plane1OffsetBytes;
            priv->Plane1PitchBytes  = res->Plane1PitchBytes;
            priv->LayerStrideBytes  = res->DepthPitch;

            memset(&allocInfo, 0, sizeof(allocInfo));
            allocInfo.pPrivateDriverData    = priv;
            allocInfo.PrivateDriverDataSize = sizeof(*priv);
            memset(&allocCb, 0, sizeof(allocCb));
            allocCb.hResource             = hRTResource.handle;
            allocCb.NumAllocations        = 1;
            allocCb.pAllocationInfo2      = &allocInfo;
            allocCb.pPrivateDriverData    = priv;
            allocCb.PrivateDriverDataSize = sizeof(*priv);
            hr = Dev->KTCallbacks.pfnAllocateCb(Dev->hRTDevice.handle, &allocCb);
        }

        if ((FAILED(hr) || !allocInfo.hAllocation) && pPrimaryDesc->DriverFlags == 0u) {
            /* Step 2b: Retry Segment 1 Linear MPO with NO_SCANOUT if D3D11 requires Flags.Primary=1 for DriverFlags=0 */
            pPrimaryDesc->DriverFlags = 0x1u; /* DXGI_DDI_PRIMARY_DRIVER_FLAG_NO_SCANOUT */
            memset(&allocInfo, 0, sizeof(allocInfo));
            allocInfo.pPrivateDriverData    = priv;
            allocInfo.PrivateDriverDataSize = sizeof(*priv);
            memset(&allocCb, 0, sizeof(allocCb));
            allocCb.hResource             = hRTResource.handle;
            allocCb.NumAllocations        = 1;
            allocCb.pAllocationInfo2      = &allocInfo;
            allocCb.pPrivateDriverData    = priv;
            allocCb.PrivateDriverDataSize = sizeof(*priv);
            hr = Dev->KTCallbacks.pfnAllocateCb(Dev->hRTDevice.handle, &allocCb);
        }
    }
    if ((FAILED(hr) || !allocInfo.hAllocation) && !isHevcDpb && !isBuffer &&
        ((priv->Flags & (VC7_ALLOC_FLAG_PRIMARY | VC7_ALLOC_FLAG_VIDEO_MPO | VC7_ALLOC_FLAG_CONTIGUOUS_40BIT)) != 0u &&
         (isPlanarYuv || wantMpoOverlay ||
          (res->IsPrimary && pPrimaryDesc != NULL && (pPrimaryDesc->Flags & 0x1u /* DXGI_DDI_PRIMARY_OPTIONAL */) != 0u)))) {
        /* Step 3: Automatic Segment 2 fallback when Segment 1 contiguous carveout is full */
        res->IsPrimary = FALSE;
        if (pPrimaryDesc != NULL && (pPrimaryDesc->Flags & 0x1u /* DXGI_DDI_PRIMARY_OPTIONAL */) != 0u) {
            pPrimaryDesc->DriverFlags = 0x1u; /* DXGI_DDI_PRIMARY_DRIVER_FLAG_NO_SCANOUT */
        }
        priv->Flags &= ~(VC7_ALLOC_FLAG_PRIMARY | VC7_ALLOC_FLAG_VIDEO_MPO | VC7_ALLOC_FLAG_CONTIGUOUS_40BIT);
        priv->Reserved = 0u;
        priv->PadV1    = 0u;
        res->SandSwapMetaPage4K = 0u;
        if (!res->IsHevcDpb) { priv->ModifierCookie = 0ull; }
        if (isYuy2) {
            res->Plane1OffsetBytes  = 0u;
            res->Plane1PitchBytes   = 0u;
            res->Yuy2ScanoutDirty   = FALSE;
            priv->Plane1OffsetBytes = 0u;
            priv->Plane1PitchBytes  = 0u;
            allocBytes              = AlignUp64(res->SizeBytes, 4096ull);
            priv->SizeBytes         = allocBytes;
        } else if (isPlanarYuv) {
            allocBytes      = AlignUp64(res->SizeBytes, 4096ull);
            priv->SizeBytes = allocBytes;
        }

        BOOL layoutOk = TRUE;
        if (!isPlanarYuv && !isYuy2) {
            BOOL is3D = (Dimension == D3D10DDIRESOURCE_TEXTURE3D) ? TRUE : FALSE;
            res->IsLinear = FALSE;
            if (!Vc7V3dComputeImageLayout3DMsaa(
                    res->Width, res->Height, res->Depth, res->MipLevels,
                    res->ArraySize, res->IsCube ? true : false,
                    is3D ? true : false, res->SampleCount,
                    res->InternalFormat, true, &res->Layout)) {
                layoutOk = FALSE;
            } else {
                res->RowPitch               = res->Layout.Slices[0].Stride;
                res->DepthPitch             = is3D ? res->Layout.Slices[0].SizeBytes : res->Layout.LayerStrideBytes;
                res->SizeBytes              = (UINT64)res->Layout.TotalBytes;
                res->TilingMode             = res->Layout.Slices[0].Tiling;
                allocBytes                  = AlignUp64(res->SizeBytes, 4096ull);
                if (allocBytes == 0ull) allocBytes = 4096ull;
                priv->SizeBytes             = allocBytes;
                priv->PitchBytes            = res->RowPitch;
                priv->Layout                = 1UL; /* Uif */
                priv->TilingMode            = res->TilingMode;
                priv->UifPaddedHeightBlocks = res->Layout.Slices[0].PaddedHeightUifBlocks;
                priv->LayerStrideBytes      = res->Layout.LayerStrideBytes;
            }
        }
        if (layoutOk) {
            memset(&allocInfo, 0, sizeof(allocInfo));
            allocInfo.pPrivateDriverData    = priv;
            allocInfo.PrivateDriverDataSize = sizeof(*priv);
            memset(&allocCb, 0, sizeof(allocCb));
            allocCb.hResource             = hRTResource.handle;
            allocCb.NumAllocations        = 1;
            allocCb.pAllocationInfo2      = &allocInfo;
            allocCb.pPrivateDriverData    = priv;
            allocCb.PrivateDriverDataSize = sizeof(*priv);
            hr = Dev->KTCallbacks.pfnAllocateCb(Dev->hRTDevice.handle, &allocCb);
        }
    }
    if (FAILED(hr) || !allocInfo.hAllocation) {
        RestoreDeferredShared();
        if (res->DecoderSysBuf) {
            HeapFree(GetProcessHeap(), 0, res->DecoderSysBuf);
            res->DecoderSysBuf = NULL;
        }
        Vc7UmdSetError(Dev, (hr == D3DDDIERR_DEVICEREMOVED) ? hr : E_OUTOFMEMORY);
        return;
    }

    res->hKMResource = allocCb.hKMResource;
    if (res->IsHevcDpb && priv->ModifierCookie != 0ull) {
        res->HevcAllocSlot = (UINT32)priv->ModifierCookie;
    }

    /* BD-09: Reserve Segment-1 headroom BEFORE MakeResidentAndMapBo on a newly created
     * Flags.Primary=1 MPO swapchain buffer! Once VidMm commits an EvictionSegmentSet=0x2
     * allocation to Implicit System Memory (Segment 2), subsequent Evict+MakeResident calls
     * keep it in Segment 2, and D3DKMTCreateSwapChain immediately pins ResidencyRefCount=2.
     * By displacing older non-primary SharedImage MPO BOs (!cand->IsPrimary) out of Segment 1
     * BEFORE MakeResidentAndMapBo, this primary MPO swapchain buffer faults directly into
     * Segment 1 on its first MakeResident call while displaced SharedImage BOs spill to Segment 2. */
    if (res->IsPrimary && wantMpoOverlay && !isHevcDpb && !isBuffer &&
        (priv->Flags & VC7_ALLOC_FLAG_VIDEO_MPO) != 0u &&
        Dev->KTCallbacks.pfnEvictCb != NULL && Dev->MpoResListHead != NULL) {
        UINT64 localVram = (Dev->Adapter && Dev->Adapter->Info.LocalVramBytes > 0ull)
                               ? Dev->Adapter->Info.LocalVramBytes
                               : (256ull * 1024ull * 1024ull);
        UINT64 maxPrimaryHeadroom = (localVram * 62ull) / 100ull;
        UINT64 curSeg1MpoBytes    = 0ull;
        for (VC7_UMD_RESOURCE *scan = Dev->MpoResListHead; scan != NULL; scan = scan->MpoListNext) {
            if (scan != res && scan->Bo.hAllocation && scan->Bo.Resident &&
                ProbeResBoSeg(Dev, scan->Bo.GpuVa) == 1u) {
                curSeg1MpoBytes += scan->Bo.SizeBytes;
            }
        }
        if ((curSeg1MpoBytes + allocBytes) > maxPrimaryHeadroom) {
            if (Dev->RingInitialized && (Dev->ActivePass.Active || Dev->PendingClearCount > 0u ||
                                         Dev->Ring[Dev->CurRingSlot].PacketCount > 0u)) {
                (void)Vc7UmdEndPass(Dev);
                Vc7UmdFlushAllPendingClears(Dev);
                (void)Vc7UmdFlushCommandStream(Dev, FALSE);
            }
            for (VC7_UMD_RESOURCE *cand = Dev->MpoResListHead;
                 cand != NULL && deferredSharedCount < 16u &&
                 (curSeg1MpoBytes + allocBytes) > maxPrimaryHeadroom;
                 cand = cand->MpoListNext) {
                if (cand == res || cand->IsPrimary || !cand->Bo.hAllocation || !cand->Bo.Resident ||
                    cand->MapRefCount > 0u || cand->IsOffered ||
                    (cand->AllocPriv.Flags & VC7_ALLOC_FLAG_VIDEO_MPO) == 0u ||
                    ProbeResBoSeg(Dev, cand->Bo.GpuVa) != 1u) {
                    continue;
                }
                UINT64 wf = (cand->LastWriteFence > cand->LastReadFence)
                                ? cand->LastWriteFence : cand->LastReadFence;
                if (Dev->NextFenceValue > wf) {
                    wf = Dev->NextFenceValue;
                }
                if (wf > 0ull) {
                    (void)Vc7UmdWaitFenceValue(Dev, wf);
                }
                if (cand->Bo.Locked) {
                    UnlockResourceBo(Dev, &cand->Bo);
                }
                D3DDDICB_EVICT evCand;
                memset(&evCand, 0, sizeof(evCand));
                evCand.NumAllocations             = 1u;
                evCand.AllocationList             = &cand->Bo.hAllocation;
                evCand.Flags.EvictOnlyIfNecessary = 0u;
                if (SUCCEEDED(Dev->KTCallbacks.pfnEvictCb(Dev->hRTDevice.handle, &evCand))) {
                    cand->Bo.Resident      = FALSE;
                    cand->MpoConfirmedSeg1 = FALSE;
                    deferredSharedRestore[deferredSharedCount++] = cand;
                    for (UINT32 sp = 0u; sp < 8u; ++sp) {
                        if (ProbeResBoSeg(Dev, cand->Bo.GpuVa) != 1u) {
                            break;
                        }
                        Sleep(1);
                    }
                    if (curSeg1MpoBytes >= cand->Bo.SizeBytes) {
                        curSeg1MpoBytes -= cand->Bo.SizeBytes;
                    } else {
                        curSeg1MpoBytes = 0ull;
                    }
                }
            }
        }
    }

    hr = MakeResidentAndMapBo(Dev, allocInfo.hAllocation, allocBytes, tier, &res->Bo);
    if (SUCCEEDED(hr) && (priv->Flags & (VC7_ALLOC_FLAG_PRIMARY | VC7_ALLOC_FLAG_VIDEO_MPO)) != 0u) {
        UINT32 syncSeg = Vc7UmdProbeOrSyncMpoBoSeg(
            Dev, res->Bo.GpuVa, priv->Reserved, priv->PadV1, FALSE);
        if (res->IsPrimary && wantMpoOverlay && syncSeg == 1u) {
            res->MpoConfirmedSeg1 = TRUE;
        }
    }
    RestoreDeferredShared();

    /* BD-09: Because Vc7CreateAllocation sets PreferredSegment=(1, 2) + SupportedReadSegmentSet=0x3,
     * pfnAllocateCb + MakeResidentAndMapBo succeeds directly in Segment 2 once Segment 1 (256 MB)
     * is filled by older SharedImage pool textures. Promote this new primary MPO swapchain buffer
     * from Segment 2 -> Segment 1 NOW while ResidencyRefCount is still 1 (before D3DKMTCreateSwapChain
     * adds its kernel residency pin), displacing the oldest unpinned Segment-1 MPO surface to Segment 2. */
    if (SUCCEEDED(hr) && res->IsPrimary && wantMpoOverlay && !isHevcDpb && !isBuffer &&
        (priv->Flags & VC7_ALLOC_FLAG_VIDEO_MPO) != 0u &&
        Dev->KTCallbacks.pfnEvictCb != NULL && Dev->MpoResListHead != NULL &&
        ProbeResBoSeg(Dev, res->Bo.GpuVa) == 2u) {
        if (Dev->RingInitialized && (Dev->ActivePass.Active || Dev->PendingClearCount > 0u ||
                                     Dev->Ring[Dev->CurRingSlot].PacketCount > 0u)) {
            (void)Vc7UmdEndPass(Dev);
            Vc7UmdFlushAllPendingClears(Dev);
            (void)Vc7UmdFlushCommandStream(Dev, FALSE);
        }

        VC7_UMD_RESOURCE *displaced[16];
        UINT32 displacedCount = 0u;
        for (VC7_UMD_RESOURCE *cand = Dev->MpoResListHead;
             cand != NULL && displacedCount < 16u;
             cand = cand->MpoListNext) {
            if (cand == res || !cand->Bo.hAllocation || !cand->Bo.Resident ||
                cand->Bo.Locked || cand->MapRefCount > 0u || cand->IsOffered ||
                (cand->IsPrimary && (cand->AllocPriv.Flags & VC7_ALLOC_FLAG_VIDEO_MPO) == 0u) ||
                (cand->AllocPriv.Flags & VC7_ALLOC_FLAG_VIDEO_MPO) == 0u ||
                ProbeResBoSeg(Dev, cand->Bo.GpuVa) != 1u) {
                continue;
            }
            UINT64 wf = (cand->LastWriteFence > cand->LastReadFence)
                            ? cand->LastWriteFence : cand->LastReadFence;
            if (Dev->NextFenceValue > wf) {
                wf = Dev->NextFenceValue;
            }
            if (wf > 0ull) {
                (void)Vc7UmdWaitFenceValue(Dev, wf);
            }
            D3DDDICB_EVICT evCand;
            memset(&evCand, 0, sizeof(evCand));
            evCand.NumAllocations             = 1u;
            evCand.AllocationList             = &cand->Bo.hAllocation;
            evCand.Flags.EvictOnlyIfNecessary = 0u;
            if (!SUCCEEDED(Dev->KTCallbacks.pfnEvictCb(Dev->hRTDevice.handle, &evCand))) {
                continue;
            }
            cand->Bo.Resident      = FALSE;
            cand->MpoConfirmedSeg1 = FALSE;
            displaced[displacedCount++] = cand;

            BOOL candLeftSeg1 = FALSE;
            for (UINT32 sp = 0u; sp < 8u; ++sp) {
                if (ProbeResBoSeg(Dev, cand->Bo.GpuVa) != 1u) {
                    candLeftSeg1 = TRUE;
                    break;
                }
                Sleep(1);
            }
            if (!candLeftSeg1) {
                continue;
            }

            BOOL promoted = FALSE;
            D3DDDICB_EVICT evNew;
            memset(&evNew, 0, sizeof(evNew));
            evNew.NumAllocations             = 1u;
            evNew.AllocationList             = &res->Bo.hAllocation;
            evNew.Flags.EvictOnlyIfNecessary = 0u;
            if (SUCCEEDED(Dev->KTCallbacks.pfnEvictCb(Dev->hRTDevice.handle, &evNew))) {
                res->Bo.Resident = FALSE;
                /* pfnEvictCb enqueues onto VidMm DefaultPagingQueue asynchronously; wait until
                 * DefaultPagingQueue unmaps res->Bo from Segment 2 (ProbeResBoSeg == 0u) BEFORE
                 * MakeResident on Dev->hPagingQueue faults it fresh into PreferredSegment=1! */
                for (UINT32 ws = 0u; ws < 8u; ++ws) {
                    if (ProbeResBoSeg(Dev, res->Bo.GpuVa) == 0u) {
                        break;
                    }
                    Sleep(1);
                }
                if (SUCCEEDED(Vc7UmdEnsureBoResident(Dev, &res->Bo))) {
                    if (ProbeResBoSeg(Dev, res->Bo.GpuVa) == 1u) {
                        res->MpoConfirmedSeg1 = TRUE;
                        promoted = TRUE;
                    }
                }
            }
            if (promoted) {
                break;
            }
        }

        for (UINT32 di = 0u; di < displacedCount; ++di) {
            if (displaced[di] && !displaced[di]->Bo.Resident) {
                (void)Vc7UmdEnsureBoResident(Dev, &displaced[di]->Bo);
            }
        }
    }
    if (FAILED(hr) && !isHevcDpb && !isBuffer &&
        (priv->Flags & (VC7_ALLOC_FLAG_PRIMARY | VC7_ALLOC_FLAG_VIDEO_MPO | VC7_ALLOC_FLAG_CONTIGUOUS_40BIT)) != 0u &&
        (isPlanarYuv || wantMpoOverlay ||
         (res->IsPrimary && pPrimaryDesc != NULL && (pPrimaryDesc->Flags & 0x1u /* DXGI_DDI_PRIMARY_OPTIONAL */) != 0u))) {
        /* Segment 1 residency exhausted at MakeResident time -> fall back cleanly to Segment 2 */
        DestroyResourceAllocation(Dev, res);
        res->hKMResource = 0;
        res->IsPrimary   = FALSE;
        if (pPrimaryDesc != NULL && (pPrimaryDesc->Flags & 0x1u /* DXGI_DDI_PRIMARY_OPTIONAL */) != 0u) {
            pPrimaryDesc->DriverFlags = 0x1u; /* DXGI_DDI_PRIMARY_DRIVER_FLAG_NO_SCANOUT */
        }
        priv->Flags &= ~(VC7_ALLOC_FLAG_PRIMARY | VC7_ALLOC_FLAG_VIDEO_MPO | VC7_ALLOC_FLAG_CONTIGUOUS_40BIT);
        priv->Reserved = 0u;
        priv->PadV1    = 0u;
        res->SandSwapMetaPage4K = 0u;
        if (!res->IsHevcDpb) { priv->ModifierCookie = 0ull; }
        if (isYuy2) {
            res->Plane1OffsetBytes  = 0u;
            res->Plane1PitchBytes   = 0u;
            res->Yuy2ScanoutDirty   = FALSE;
            priv->Plane1OffsetBytes = 0u;
            priv->Plane1PitchBytes  = 0u;
            allocBytes              = AlignUp64(res->SizeBytes, 4096ull);
            priv->SizeBytes         = allocBytes;
        } else if (isPlanarYuv) {
            allocBytes      = AlignUp64(res->SizeBytes, 4096ull);
            priv->SizeBytes = allocBytes;
        }
        BOOL layoutOk2 = TRUE;
        if (!isPlanarYuv && !isYuy2) {
            BOOL is3D = (Dimension == D3D10DDIRESOURCE_TEXTURE3D) ? TRUE : FALSE;
            res->IsLinear = FALSE;
            if (!Vc7V3dComputeImageLayout3DMsaa(
                    res->Width, res->Height, res->Depth, res->MipLevels,
                    res->ArraySize, res->IsCube ? true : false,
                    is3D ? true : false, res->SampleCount,
                    res->InternalFormat, true, &res->Layout)) {
                layoutOk2 = FALSE;
            } else {
                res->RowPitch               = res->Layout.Slices[0].Stride;
                res->DepthPitch             = is3D ? res->Layout.Slices[0].SizeBytes : res->Layout.LayerStrideBytes;
                res->SizeBytes              = (UINT64)res->Layout.TotalBytes;
                res->TilingMode             = res->Layout.Slices[0].Tiling;
                allocBytes                  = AlignUp64(res->SizeBytes, 4096ull);
                if (allocBytes == 0ull) allocBytes = 4096ull;
                priv->SizeBytes             = allocBytes;
                priv->PitchBytes            = res->RowPitch;
                priv->Layout                = 1UL;
                priv->TilingMode            = res->TilingMode;
                priv->UifPaddedHeightBlocks = res->Layout.Slices[0].PaddedHeightUifBlocks;
                priv->LayerStrideBytes      = res->Layout.LayerStrideBytes;
            }
        }
        if (layoutOk2) {
            memset(&allocInfo, 0, sizeof(allocInfo));
            allocInfo.pPrivateDriverData    = priv;
            allocInfo.PrivateDriverDataSize = sizeof(*priv);
            memset(&allocCb, 0, sizeof(allocCb));
            allocCb.hResource             = hRTResource.handle;
            allocCb.NumAllocations        = 1;
            allocCb.pAllocationInfo2      = &allocInfo;
            allocCb.pPrivateDriverData    = priv;
            allocCb.PrivateDriverDataSize = sizeof(*priv);
            hr = Dev->KTCallbacks.pfnAllocateCb(Dev->hRTDevice.handle, &allocCb);
            if (SUCCEEDED(hr) && allocInfo.hAllocation) {
                res->hKMResource = allocCb.hKMResource;
    if (res->IsHevcDpb && priv->ModifierCookie != 0ull) {
        res->HevcAllocSlot = (UINT32)priv->ModifierCookie;
    }
                hr = MakeResidentAndMapBo(Dev, allocInfo.hAllocation, allocBytes, tier, &res->Bo);
            } else if (SUCCEEDED(hr)) {
                hr = E_OUTOFMEMORY;
            }
        }
    }
    if (FAILED(hr)) {
        if (res->DecoderSysBuf) {
            HeapFree(GetProcessHeap(), 0, res->DecoderSysBuf);
            res->DecoderSysBuf = NULL;
        }
        DestroyResourceAllocation(Dev, res);
        Vc7UmdSetError(Dev, (hr == D3DDDIERR_DEVICEREMOVED) ? hr : E_OUTOFMEMORY);
        return;
    }

    res->ActiveGpuVa = res->Bo.GpuVa;
    if (Dev->TraceEnabled) {
        Vc7UmdTraceIncBoAllocs(Dev);
    }
    if (tier == Vc7TierCachedReadback) {
        res->CpuCacheDirty = TRUE;
    }
    if (res->IsHevcDpb) {
        LinkHevcDpbResource(Dev, res);
    }
    if ((priv->Flags & VC7_ALLOC_FLAG_VIDEO_MPO) != 0u) {
        LinkMpoResource(Dev, res);
    }

    /* Separate S8 stencil UIF plane for D32_FLOAT_S8X24_UINT / R32G8X24_TYPELESS */
    if (!res->IsLinear && res->InternalFormat == VC7_FMT_D32_FLOAT_S8X24_UINT) {
        BOOL is3D = (Dimension == D3D10DDIRESOURCE_TEXTURE3D) ? TRUE : FALSE;
        if (!Vc7V3dComputeImageLayout3DMsaa(
                res->Width, res->Height, res->Depth, res->MipLevels,
                res->ArraySize, res->IsCube ? true : false,
                is3D ? true : false, res->SampleCount,
                VC7_FMT_R8_UINT, true, &res->SeparateStencilLayout)) {
            DestroyResourceAllocation(Dev, res);
            Vc7UmdSetError(Dev, E_INVALIDARG);
            return;
        }
        UINT64 stencilBytes = AlignUp64((UINT64)res->SeparateStencilLayout.TotalBytes, 4096ull);
        hr = Vc7UmdBoCreate(
            Dev, stencilBytes, Vc7TierWriteCombined,
            VC7_ALLOC_FLAG_DEPTH_STENCIL, FALSE, TRUE,
            &res->SeparateStencilBo);
        if (FAILED(hr)) {
            DestroyResourceAllocation(Dev, res);
            Vc7UmdSetError(Dev, hr);
            return;
        }
        res->HasSeparateStencil = TRUE;
    }

    /* Upload pInitialDataUP if supplied */
    if (pInitialDataUP != NULL) {
        if (!isBuffer && Dev->TraceEnabled) {
            Vc7UmdTraceIncTextureUploads(Dev);
        }
        VC7_UMD_BO tmpInitBo;
        memset(&tmpInitBo, 0, sizeof(tmpInitBo));
        BOOL useTmpTfu = FALSE;
        VOID *uploadCpuPtr = NULL;

        hr = LockResourceBo(Dev, &res->Bo, FALSE);
        if (SUCCEEDED(hr) && res->Bo.CpuPtr) {
            uploadCpuPtr = res->Bo.CpuPtr;
        } else if (!isBuffer && res->IsLinear && (allocBytes & 3ull) == 0ull) {
            /* Shareable Segment-1 surfaces have CpuVisible=0; stage into Seg2 WC + GPU TFU DMA */
            hr = Vc7UmdBoCreate(Dev, allocBytes, Vc7TierWriteCombined, 0u, TRUE, TRUE, &tmpInitBo);
            if (SUCCEEDED(hr) && tmpInitBo.CpuPtr) {
                uploadCpuPtr = tmpInitBo.CpuPtr;
                useTmpTfu    = TRUE;
            }
        }
        if (FAILED(hr) || !uploadCpuPtr) {
            if (tmpInitBo.hAllocation) {
                Vc7UmdBoDestroy(Dev, &tmpInitBo);
            }
            DestroyResourceAllocation(Dev, res);
            Vc7UmdSetError(Dev, FAILED(hr) ? hr : E_FAIL);
            return;
        }

        if (isBuffer) {
            if (pInitialDataUP[0].pSysMem && res->SizeBytes > 0) {
                memcpy(uploadCpuPtr, pInitialDataUP[0].pSysMem, (size_t)res->SizeBytes);
                if ((BindFlags & D3D10_DDI_BIND_CONSTANT_BUFFER) != 0u && res->SizeBytes <= 65536ull) {
                    res->CbShadow = (UINT8 *)HeapAlloc(GetProcessHeap(), 0, (SIZE_T)res->SizeBytes);
                    if (res->CbShadow) {
                        memcpy(res->CbShadow, pInitialDataUP[0].pSysMem, (size_t)res->SizeBytes);
                        res->CbShadowValidBytes = (UINT32)res->SizeBytes;
                    }
                }
            }
        } else if (!res->IsLinear) {
            if (Dimension == D3D10DDIRESOURCE_TEXTURE3D) {
                for (UINT32 mip = 0u; mip < res->MipLevels; ++mip) {
                    const D3D10_DDIARG_SUBRESOURCE_UP *up = &pInitialDataUP[mip];
                    if (!up->pSysMem) {
                        continue;
                    }
                    UINT32 md = MinifyDim(res->Depth, mip);
                    UINT32 slicePitch = up->SysMemSlicePitch;
                    for (UINT32 z = 0u; z < md; ++z) {
                        const UINT8 *sliceSrc = (const UINT8 *)up->pSysMem + (SIZE_T)z * slicePitch;
                        if (res->BcFormat != (VC7_BC_FORMAT)0) {
                            if (!Vc7V3dTranscodeBcToTiledUif(
                                    uploadCpuPtr, &res->Layout, mip, z,
                                    res->BcFormat, sliceSrc, up->SysMemPitch)) {
                                UnlockResourceBo(Dev, &res->Bo);
                                DestroyResourceAllocation(Dev, res);
                                Vc7UmdSetError(Dev, E_FAIL);
                                return;
                            }
                        } else {
                            Vc7V3dUploadTiledLayer(
                                uploadCpuPtr, &res->Layout, mip, z,
                                sliceSrc, up->SysMemPitch);
                        }
                    }
                }
            } else {
                UINT32 layers = res->ArraySize;
                for (UINT32 layer = 0u; layer < layers; ++layer) {
                    for (UINT32 mip = 0u; mip < res->MipLevels; ++mip) {
                        UINT32 subIdx = layer * res->MipLevels + mip;
                        const D3D10_DDIARG_SUBRESOURCE_UP *up = &pInitialDataUP[subIdx];
                        if (!up->pSysMem) {
                            continue;
                        }
                        if (res->BcFormat != (VC7_BC_FORMAT)0) {
                            if (!Vc7V3dTranscodeBcToTiledUif(
                                    uploadCpuPtr, &res->Layout, mip, layer,
                                    res->BcFormat, up->pSysMem, up->SysMemPitch)) {
                                UnlockResourceBo(Dev, &res->Bo);
                                DestroyResourceAllocation(Dev, res);
                                Vc7UmdSetError(Dev, E_FAIL);
                                return;
                            }
                        } else {
                            Vc7V3dUploadTiledLayer(
                                uploadCpuPtr, &res->Layout, mip, layer,
                                up->pSysMem, up->SysMemPitch);
                        }
                    }
                }
            }
        } else {
            /* Linear texture upload (1D / 2D / Cube / Array / 3D) */
            UINT32 blockBytes = 0u;
            BOOL isBc = IsBcDxgiFormat(res->DxgiFormat, NULL, &blockBytes);
            UINT32 bpp = isBc ? 0u : Vc7UmdDxgiFormatBpp(res->DxgiFormat);
            if (!isBc && bpp == 0u) { bpp = 4u; }
            BOOL is3D = (Dimension == D3D10DDIRESOURCE_TEXTURE3D) ? TRUE : FALSE;
            UINT32 layers = is3D ? 1u : res->ArraySize;
            for (UINT32 layer = 0u; layer < layers; ++layer) {
                for (UINT32 mip = 0u; mip < res->MipLevels; ++mip) {
                    UINT32 subIdx = is3D ? mip : (layer * res->MipLevels + mip);
                    const D3D10_DDIARG_SUBRESOURCE_UP *up = &pInitialDataUP[subIdx];
                    if (!up->pSysMem) {
                        continue;
                    }
                    UINT64 subOff = 0ull;
                    UINT32 dstPitch = 0u, dstDepthPitch = 0u;
                    ComputeLinearSubresourceInfo(res, mip, layer, &subOff, &dstPitch, &dstDepthPitch, NULL);
                    UINT32 mw = MinifyDim(res->Width, mip);
                    UINT32 mh = MinifyDim(res->Height, mip);
                    UINT32 md = is3D ? MinifyDim(res->Depth, mip) : 1u;
                    UINT32 rows = isBc ? ((mh + 3u) / 4u)
                                       : (isPlanarYuv ? (mh + (mh + 1u) / 2u) : mh);
                    UINT32 copyRowBytes = isBc ? (((mw + 3u) / 4u) * blockBytes) : (mw * bpp);
                    UINT32 srcPitch = (up->SysMemPitch >= copyRowBytes) ? up->SysMemPitch : copyRowBytes;
                    UINT32 minSliceBytes = srcPitch * rows;
                    UINT32 srcSlicePitch = (up->SysMemSlicePitch >= minSliceBytes) ? up->SysMemSlicePitch : minSliceBytes;
                    for (UINT32 z = 0u; z < md; ++z) {
                        UINT8 *dstBase = (UINT8 *)uploadCpuPtr + subOff + (SIZE_T)z * dstDepthPitch;
                        const UINT8 *srcBase = (const UINT8 *)up->pSysMem + (SIZE_T)z * srcSlicePitch;
                        for (UINT32 y = 0u; y < rows; ++y) {
                            memcpy(dstBase + (SIZE_T)y * dstPitch,
                                   srcBase + (SIZE_T)y * srcPitch,
                                   copyRowBytes);
                        }
                    }
                }
            }
        }

        ResourceWcBarrier();
        if (useTmpTfu) {
            UINT64 remDwords = allocBytes / 4ull;
            UINT64 off = 0ull;
            HRESULT hrTfu = S_OK;
            while (remDwords > 0ull) {
                UINT32 w = (remDwords >= 1024ull) ? 1024u : (UINT32)remDwords;
                UINT32 h = (remDwords >= 1024ull) ? (UINT32)(remDwords / 1024ull) : 1u;
                if (h > 4096u) h = 4096u;
                VC7_CMD_PACKET pkt;
                memset(&pkt, 0, sizeof(pkt));
                pkt.Opcode                  = Vc7CmdTfuBlit;
                pkt.SizeBytes               = sizeof(pkt);
                pkt.u.TfuBlit.SrcGpuVa      = tmpInitBo.GpuVa + off;
                pkt.u.TfuBlit.DstGpuVa      = res->Bo.GpuVa + off;
                pkt.u.TfuBlit.WidthPx       = w;
                pkt.u.TfuBlit.HeightPx      = h;
                pkt.u.TfuBlit.SrcPitchBytes = w * 4u;
                pkt.u.TfuBlit.DstPitchBytes = w * 4u;
                hrTfu = Vc7UmdAppendPacket(Dev, &pkt);
                if (FAILED(hrTfu)) break;
                UINT64 moved = (UINT64)w * (UINT64)h;
                off       += moved * 4ull;
                remDwords -= moved;
            }
            if (SUCCEEDED(hrTfu)) {
                hrTfu = Vc7UmdFlushCommandStream(Dev, TRUE);
            }
            Vc7UmdBoReleasePooled(Dev, &tmpInitBo, 0u, Dev->NextFenceValue);
            if (FAILED(hrTfu)) {
                DestroyResourceAllocation(Dev, res);
                Vc7UmdSetError(Dev, hrTfu);
                return;
            }
        } else {
            UnlockResourceBo(Dev, &res->Bo);
        }
        if (!isBuffer && !res->IsLinear) {
            res->HasUnshadowedCpuData = TRUE;
        }
        if (res->InternalFormat == VC7_FMT_D24_UNORM_S8_UINT || res->HasSeparateStencil) {
            res->StencilNonZero = TRUE;
        }
    }
}

static void CreateSrvCommon(
    VC7_UMD_DEVICE *Dev,
    D3D10DDI_HRESOURCE hDrvResource,
    DXGI_FORMAT Format,
    D3D10DDIRESOURCE_TYPE ResourceDimension,
    UINT MostDetailedMip,
    UINT MipLevels,
    UINT FirstArraySlice,
    UINT ArraySize,
    UINT FirstElement,
    UINT NumElements,
    UINT BufferFlags,
    D3D10DDI_HSHADERRESOURCEVIEW hView)
{
    VC7_UMD_SRV *srv = (VC7_UMD_SRV *)hView.pDrvPrivate;
    VC7_UMD_RESOURCE *res = (VC7_UMD_RESOURCE *)hDrvResource.pDrvPrivate;
    if (!Dev || Dev->Magic != VC7_UMD_DEVICE_MAGIC || !srv || !res ||
        res->Magic != VC7_UMD_RESOURCE_MAGIC) {
        Vc7UmdSetError(Dev, E_INVALIDARG);
        return;
    }

    memset(srv, 0, sizeof(*srv));
    srv->Magic           = VC7_UMD_SRV_MAGIC;
    srv->Resource        = res;
    srv->ViewFormat      = (Format != DXGI_FORMAT_UNKNOWN) ? Format : res->DxgiFormat;
    srv->Dimension       = ResourceDimension;
    srv->FirstElement    = FirstElement;
    srv->NumElements     = NumElements;
    srv->BufferFlags     = BufferFlags;

    VC7_BC_FORMAT viewBc = (VC7_BC_FORMAT)0;
    srv->InternalFormat = Vc7UmdDxgiToPixelFormat(
        srv->ViewFormat, D3D10_DDI_BIND_SHADER_RESOURCE, &viewBc);
    if (srv->InternalFormat == VC7_FMT_UNKNOWN) {
        srv->InternalFormat = res->InternalFormat;
    }

    BOOL isBuffer = (ResourceDimension == D3D10DDIRESOURCE_BUFFER ||
                     ResourceDimension == D3D11DDIRESOURCE_BUFFEREX);
    if (isBuffer) {
        srv->TexStateValid = FALSE;
        return;
    }

    UINT32 totalLayers = (ResourceDimension == D3D10DDIRESOURCE_TEXTURE3D ||
                          res->Dimension == D3D10DDIRESOURCE_TEXTURE3D)
        ? res->Depth : res->ArraySize;
    UINT32 baseMip = (MostDetailedMip < res->MipLevels) ? MostDetailedMip : 0u;
    UINT32 mipCount = (MipLevels == 0u || MipLevels == 0xFFFFFFFFu || baseMip + MipLevels > res->MipLevels)
        ? (res->MipLevels - baseMip)
        : MipLevels;
    UINT32 firstLayer = (FirstArraySlice < totalLayers) ? FirstArraySlice : 0u;
    UINT32 layerCount = (ArraySize == 0u || ArraySize == 0xFFFFFFFFu || firstLayer + ArraySize > totalLayers)
        ? (totalLayers - firstLayer)
        : ArraySize;
    if (ResourceDimension == D3D10DDIRESOURCE_TEXTURE3D) {
        firstLayer = 0u;
        layerCount = (res->Depth > 0u) ? res->Depth : 1u;
    }

    srv->MostDetailedMip = baseMip;
    srv->MipLevels       = mipCount;
    srv->FirstArraySlice = firstLayer;
    srv->ArraySize       = layerCount;

    if (Vc7UmdIsPlanarYuvFormat(res->DxgiFormat)) {
        /* Planar NV12/P010 SRV: R8_UNORM / R16_UNORM -> Plane 0 (Luma),
         * R8G8_UNORM / R16G16_UNORM -> Plane 1 (Chroma UV at Plane1OffsetBytes). */
        if (srv->ViewFormat == DXGI_FORMAT_R8G8_UNORM ||
            srv->ViewFormat == DXGI_FORMAT_R8G8_UINT ||
            srv->ViewFormat == DXGI_FORMAT_R16G16_UNORM ||
            srv->ViewFormat == DXGI_FORMAT_R16G16_UINT) {
            srv->PlaneIndex = 1u;
        } else {
            srv->PlaneIndex = 0u;
        }
        srv->NeedsLinearShadow = TRUE;
        srv->TexStateValid     = FALSE;
        return;
    }

    if (res->IsLinear) {
        /* Rule 3: SRV on Linear surface -> lazily resolved via UIF shadow BO in WP3 */
        srv->NeedsLinearShadow = TRUE;
        srv->TexStateValid     = FALSE;
        return;
    }

    /* Pack V3D 7.1 32-byte TEXTURE_SHADER_STATE descriptor directly against UIF layout */
    if (srv->ViewFormat == DXGI_FORMAT_X32_TYPELESS_G8X24_UINT && res->HasSeparateStencil) {
        srv->IsStencilView  = TRUE;
        srv->InternalFormat = VC7_FMT_R8_UINT;
        VC7_IMAGE_LAYOUT viewLayout = res->SeparateStencilLayout;
        viewLayout.Format      = VC7_FMT_R8_UINT;
        viewLayout.ArraySize   = layerCount;
        viewLayout.SampleCount = res->SampleCount;
        viewLayout.IsCube      = (ResourceDimension == D3D10DDIRESOURCE_TEXTURECUBE) ? true : res->IsCube;
        srv->LayerOffsetBytes  = (ResourceDimension == D3D10DDIRESOURCE_TEXTURE3D)
            ? 0u : (firstLayer * res->SeparateStencilLayout.LayerStrideBytes);
        UINT32 baseGpuVa = (UINT32)(res->SeparateStencilBo.GpuVa + srv->LayerOffsetBytes);
        if (Vc7V3dPackTextureState71(&viewLayout, baseGpuVa, baseMip, mipCount, srv->TexStateBytes)) {
            srv->PackedGpuVa   = baseGpuVa;
            srv->TexStateValid = TRUE;
        }
        return;
    }

    VC7_IMAGE_LAYOUT viewLayout = res->Layout;
    viewLayout.Format      = srv->InternalFormat;
    viewLayout.ArraySize   = layerCount;
    viewLayout.SampleCount = res->SampleCount;
    viewLayout.IsCube      = (ResourceDimension == D3D10DDIRESOURCE_TEXTURECUBE) ? true : res->IsCube;
    if (ResourceDimension == D3D10DDIRESOURCE_TEXTURE3D || res->Dimension == D3D10DDIRESOURCE_TEXTURE3D) {
        viewLayout.Is3D       = true;
        viewLayout.Depth      = res->Depth;
        srv->LayerOffsetBytes = 0u;
    } else {
        srv->LayerOffsetBytes = firstLayer * res->Layout.LayerStrideBytes;
    }

    UINT32 baseGpuVa = (UINT32)(res->Bo.GpuVa + srv->LayerOffsetBytes);
    if (Vc7V3dPackTextureState71(&viewLayout, baseGpuVa, baseMip, mipCount, srv->TexStateBytes)) {
        srv->PackedGpuVa   = baseGpuVa;
        srv->TexStateValid = TRUE;
    }
}

static void CreateRtvCommon(
    VC7_UMD_DEVICE *Dev,
    D3D10DDI_HRESOURCE hDrvResource,
    DXGI_FORMAT Format,
    D3D10DDIRESOURCE_TYPE ResourceDimension,
    UINT MipSlice,
    UINT FirstArraySlice,
    UINT ArraySize,
    D3D10DDI_HRENDERTARGETVIEW hView)
{
    VC7_UMD_RTV *rtv = (VC7_UMD_RTV *)hView.pDrvPrivate;
    VC7_UMD_RESOURCE *res = (VC7_UMD_RESOURCE *)hDrvResource.pDrvPrivate;
    if (!Dev || Dev->Magic != VC7_UMD_DEVICE_MAGIC || !rtv || !res ||
        res->Magic != VC7_UMD_RESOURCE_MAGIC) {
        Vc7UmdSetError(Dev, E_INVALIDARG);
        return;
    }

    memset(rtv, 0, sizeof(*rtv));
    rtv->Magic           = VC7_UMD_RTV_MAGIC;
    rtv->Resource        = res;
    rtv->ViewFormat      = (Format != DXGI_FORMAT_UNKNOWN) ? Format : res->DxgiFormat;
    rtv->InternalFormat  = Vc7UmdDxgiToPixelFormat(rtv->ViewFormat, D3D10_DDI_BIND_RENDER_TARGET, NULL);
    if (rtv->InternalFormat == VC7_FMT_UNKNOWN) {
        rtv->InternalFormat = res->InternalFormat;
    }
    rtv->Dimension       = ResourceDimension;
    rtv->MipSlice        = (MipSlice < res->MipLevels) ? MipSlice : 0u;
    UINT32 maxLayers     = (res->Dimension == D3D10DDIRESOURCE_TEXTURE3D)
        ? MinifyDim(res->Depth, rtv->MipSlice) : res->ArraySize;
    rtv->FirstArraySlice = (FirstArraySlice < maxLayers) ? FirstArraySlice : 0u;
    rtv->ArraySize       = (ArraySize > 0u) ? ArraySize : 1u;
    rtv->Width           = MinifyDim(res->Width, rtv->MipSlice);
    rtv->Height          = MinifyDim(res->Height, rtv->MipSlice);

    if (Vc7UmdIsPlanarYuvFormat(res->DxgiFormat)) {
        /* Planar NV12/P010 RTV: Plane 0 (Luma WxH) or Plane 1 (Chroma W/2 x H/2) */
        UINT64 sliceBase = (UINT64)rtv->FirstArraySlice * (UINT64)res->DepthPitch;
        if (rtv->ViewFormat == DXGI_FORMAT_R8G8_UNORM ||
            rtv->ViewFormat == DXGI_FORMAT_R8G8_UINT ||
            rtv->ViewFormat == DXGI_FORMAT_R16G16_UNORM ||
            rtv->ViewFormat == DXGI_FORMAT_R16G16_UINT) {
            rtv->PlaneIndex       = 1u;
            rtv->Width            = (rtv->Width + 1u) / 2u;
            rtv->Height           = (rtv->Height + 1u) / 2u;
            rtv->RowPitch         = res->Plane1PitchBytes;
            rtv->SliceOffsetBytes = (UINT32)(sliceBase + (UINT64)res->Plane1OffsetBytes);
        } else {
            rtv->PlaneIndex       = 0u;
            rtv->RowPitch         = res->RowPitch;
            rtv->SliceOffsetBytes = (UINT32)sliceBase;
        }
    } else if (res->IsLinear) {
        UINT64 off = 0ull;
        UINT32 rp  = 0u;
        ComputeLinearSubresourceInfo(res, rtv->MipSlice, rtv->FirstArraySlice, &off, &rp, NULL, NULL);
        rtv->SliceOffsetBytes = (UINT32)off;
        rtv->RowPitch         = rp;
    } else {
        UINT32 layerStride = res->Layout.Is3D
            ? res->Layout.Slices[rtv->MipSlice].SizeBytes
            : res->Layout.LayerStrideBytes;
        rtv->SliceOffsetBytes = res->Layout.Slices[rtv->MipSlice].Offset +
                                rtv->FirstArraySlice * layerStride;
    }
}

static void CreateDsvCommon(
    VC7_UMD_DEVICE *Dev,
    D3D10DDI_HRESOURCE hDrvResource,
    DXGI_FORMAT Format,
    D3D10DDIRESOURCE_TYPE ResourceDimension,
    UINT Flags,
    UINT MipSlice,
    UINT FirstArraySlice,
    UINT ArraySize,
    D3D10DDI_HDEPTHSTENCILVIEW hView)
{
    VC7_UMD_DSV *dsv = (VC7_UMD_DSV *)hView.pDrvPrivate;
    VC7_UMD_RESOURCE *res = (VC7_UMD_RESOURCE *)hDrvResource.pDrvPrivate;
    if (!Dev || Dev->Magic != VC7_UMD_DEVICE_MAGIC || !dsv || !res ||
        res->Magic != VC7_UMD_RESOURCE_MAGIC) {
        Vc7UmdSetError(Dev, E_INVALIDARG);
        return;
    }

    memset(dsv, 0, sizeof(*dsv));
    dsv->Magic           = VC7_UMD_DSV_MAGIC;
    dsv->Resource        = res;
    dsv->ViewFormat      = (Format != DXGI_FORMAT_UNKNOWN) ? Format : res->DxgiFormat;
    dsv->InternalFormat  = Vc7UmdDxgiToPixelFormat(dsv->ViewFormat, D3D10_DDI_BIND_DEPTH_STENCIL, NULL);
    if (dsv->InternalFormat == VC7_FMT_UNKNOWN) {
        dsv->InternalFormat = res->InternalFormat;
    }
    dsv->Dimension       = ResourceDimension;
    dsv->Flags           = Flags;
    dsv->MipSlice        = (MipSlice < res->MipLevels) ? MipSlice : 0u;
    dsv->FirstArraySlice = (FirstArraySlice < res->ArraySize) ? FirstArraySlice : 0u;
    dsv->ArraySize       = (ArraySize > 0u) ? ArraySize : 1u;
    dsv->Width           = MinifyDim(res->Width, dsv->MipSlice);
    dsv->Height          = MinifyDim(res->Height, dsv->MipSlice);

    if (res->IsLinear) {
        UINT64 off = 0ull;
        ComputeLinearSubresourceInfo(res, dsv->MipSlice, dsv->FirstArraySlice, &off, NULL, NULL, NULL);
        dsv->SliceOffsetBytes = (UINT32)off;
    } else {
        dsv->SliceOffsetBytes = res->Layout.Slices[dsv->MipSlice].Offset +
                                dsv->FirstArraySlice * res->Layout.LayerStrideBytes;
        if (res->HasSeparateStencil) {
            dsv->StencilSliceOffsetBytes =
                res->SeparateStencilLayout.Slices[dsv->MipSlice].Offset +
                dsv->FirstArraySlice * res->SeparateStencilLayout.LayerStrideBytes;
        }
    }
}

static void CreateUavCommon(
    VC7_UMD_DEVICE *Dev,
    D3D10DDI_HRESOURCE hDrvResource,
    DXGI_FORMAT Format,
    D3D10DDIRESOURCE_TYPE ResourceDimension,
    UINT FirstElement,
    UINT NumElements,
    UINT BufferFlags,
    UINT MipSlice,
    UINT FirstArraySlice,
    UINT ArraySize,
    D3D11DDI_HUNORDEREDACCESSVIEW hView)
{
    VC7_UMD_UAV *uav = (VC7_UMD_UAV *)hView.pDrvPrivate;
    VC7_UMD_RESOURCE *res = (VC7_UMD_RESOURCE *)hDrvResource.pDrvPrivate;
    if (!Dev || Dev->Magic != VC7_UMD_DEVICE_MAGIC || !uav || !res ||
        res->Magic != VC7_UMD_RESOURCE_MAGIC) {
        Vc7UmdSetError(Dev, E_INVALIDARG);
        return;
    }

    memset(uav, 0, sizeof(*uav));
    uav->Magic           = VC7_UMD_UAV_MAGIC;
    uav->Resource        = res;
    uav->ViewFormat      = (Format != DXGI_FORMAT_UNKNOWN) ? Format : res->DxgiFormat;
    uav->InternalFormat  = Vc7UmdDxgiToPixelFormat(uav->ViewFormat, D3D10_DDI_BIND_RENDER_TARGET, NULL);
    if (uav->InternalFormat == VC7_FMT_UNKNOWN) {
        uav->InternalFormat = Vc7UmdDxgiToPixelFormat(uav->ViewFormat, D3D10_DDI_BIND_SHADER_RESOURCE, NULL);
    }
    if (uav->InternalFormat == VC7_FMT_UNKNOWN) {
        uav->InternalFormat = res->InternalFormat;
    }
    uav->Dimension       = ResourceDimension;
    uav->FirstElement    = FirstElement;
    uav->NumElements     = NumElements;
    uav->BufferFlags     = BufferFlags;
    uav->MipSlice        = MipSlice;
    uav->FirstArraySlice = FirstArraySlice;
    uav->ArraySize       = (ArraySize > 0u) ? ArraySize : 1u;

    if (ResourceDimension == D3D10DDIRESOURCE_BUFFER ||
        ResourceDimension == D3D11DDIRESOURCE_BUFFEREX) {
        UINT32 elemSize = 4u;
        if (BufferFlags & D3D11_DDI_BUFFER_UAV_FLAG_RAW) {
            elemSize = 4u;
        } else if (res->ByteStride > 0u) {
            elemSize = res->ByteStride;
        } else {
            UINT32 bpp = Vc7UmdDxgiFormatBpp(uav->ViewFormat);
            if (bpp > 0u) {
                elemSize = bpp;
            }
        }
        UINT64 byteOff64  = (UINT64)FirstElement * (UINT64)elemSize;
        UINT64 byteSize64 = (UINT64)NumElements * (UINT64)elemSize;
        if (byteOff64 >= res->SizeBytes) {
            uav->ByteOffset = 0u;
            uav->ByteSize   = 0u;
        } else {
            UINT64 maxRem = res->SizeBytes - byteOff64;
            if (byteSize64 == 0ull || byteSize64 > maxRem) {
                byteSize64 = maxRem;
            }
            uav->ByteOffset = (UINT32)byteOff64;
            uav->ByteSize   = (byteSize64 <= 0xFFFFFFFFull) ? (UINT32)byteSize64 : 0xFFFFFFFFu;
        }
    } else {
        UINT32 mip = (MipSlice < res->MipLevels) ? MipSlice : 0u;
        UINT32 maxLayers = (res->Dimension == D3D10DDIRESOURCE_TEXTURE3D)
            ? MinifyDim(res->Depth, mip) : res->ArraySize;
        UINT32 firstLayer = (FirstArraySlice < maxLayers) ? FirstArraySlice : 0u;
        UINT32 layerCount = (uav->ArraySize <= (maxLayers - firstLayer))
            ? uav->ArraySize : (maxLayers - firstLayer);
        uav->MipSlice        = mip;
        uav->FirstArraySlice = firstLayer;
        uav->ArraySize       = (layerCount > 0u) ? layerCount : 1u;
        if (res->IsLinear) {
            UINT64 off = 0ull;
            UINT32 dp  = 0u;
            ComputeLinearSubresourceInfo(res, mip, firstLayer, &off, NULL, &dp, NULL);
            uav->ByteOffset = (UINT32)off;
            uav->ByteSize   = dp * uav->ArraySize;
        } else {
            BOOL is3D = (ResourceDimension == D3D10DDIRESOURCE_TEXTURE3D ||
                         res->Dimension == D3D10DDIRESOURCE_TEXTURE3D) ? TRUE : FALSE;
            UINT32 layerStride = res->Layout.Is3D
                ? res->Layout.Slices[mip].SizeBytes
                : res->Layout.LayerStrideBytes;
            uav->ByteOffset = res->Layout.Slices[mip].Offset + firstLayer * layerStride;
            uav->ByteSize   = res->Layout.Slices[mip].SizeBytes * uav->ArraySize;
            uav->LayerOffsetBytes = is3D ? 0u : (firstLayer * res->Layout.LayerStrideBytes);

            VC7_IMAGE_LAYOUT viewLayout = res->Layout;
            viewLayout.Format      = uav->InternalFormat;
            viewLayout.ArraySize   = uav->ArraySize;
            viewLayout.SampleCount = res->SampleCount;
            viewLayout.IsCube      = false; /* V3D image_load_store treats cube arrays as flat layer count */
            if (is3D) {
                viewLayout.Is3D  = true;
                viewLayout.Depth = res->Depth;
            }
            UINT32 baseGpuVa = (UINT32)(res->Bo.GpuVa + uav->LayerOffsetBytes);
            if (Vc7V3dPackTextureState71(&viewLayout, baseGpuVa, mip, 1u, uav->TexStateBytes)) {
                uav->PackedGpuVa   = baseGpuVa;
                uav->TexStateValid = TRUE;
            }
        }
        if (res->Bo.SizeBytes > 0ull) {
            if ((UINT64)uav->ByteOffset >= res->Bo.SizeBytes) {
                uav->ByteOffset = 0u;
                uav->ByteSize   = (UINT32)res->Bo.SizeBytes;
            } else if ((UINT64)uav->ByteOffset + (UINT64)uav->ByteSize > res->Bo.SizeBytes) {
                uav->ByteSize = (UINT32)(res->Bo.SizeBytes - (UINT64)uav->ByteOffset);
            }
        }
    }
}

} /* anonymous namespace */

/* =========================================================================
 * Public Format Conversion Helpers
 * ========================================================================= */

extern "C" VC7_PIXEL_FORMAT Vc7UmdDxgiToPixelFormat(
    DXGI_FORMAT Fmt, UINT32 BindFlags, VC7_BC_FORMAT *OutBc)
{
    if (OutBc) {
        *OutBc = (VC7_BC_FORMAT)0;
    }

    switch (Fmt) {
    case DXGI_FORMAT_B8G8R8A8_UNORM:
    case DXGI_FORMAT_B8G8R8A8_TYPELESS:
        return VC7_FMT_B8G8R8A8_UNORM;
    case DXGI_FORMAT_B8G8R8A8_UNORM_SRGB:
        return VC7_FMT_B8G8R8A8_SRGB;
    case DXGI_FORMAT_B8G8R8X8_UNORM:
    case DXGI_FORMAT_B8G8R8X8_UNORM_SRGB:
    case DXGI_FORMAT_B8G8R8X8_TYPELESS:
        return VC7_FMT_B8G8R8X8_UNORM;
    case DXGI_FORMAT_R8G8B8A8_UNORM:
    case DXGI_FORMAT_R8G8B8A8_TYPELESS:
        return VC7_FMT_R8G8B8A8_UNORM;
    case DXGI_FORMAT_R8G8B8A8_UNORM_SRGB:
        return VC7_FMT_R8G8B8A8_SRGB;
    case DXGI_FORMAT_R8G8B8A8_SNORM:
        return VC7_FMT_R8G8B8A8_SNORM;
    case DXGI_FORMAT_R8G8B8A8_UINT:
        return VC7_FMT_R8G8B8A8_UINT;
    case DXGI_FORMAT_R8G8B8A8_SINT:
        return VC7_FMT_R8G8B8A8_SINT;
    case DXGI_FORMAT_R10G10B10A2_UNORM:
    case DXGI_FORMAT_R10G10B10A2_TYPELESS:
        return VC7_FMT_R10G10B10A2_UNORM;
    case DXGI_FORMAT_R10G10B10A2_UINT:
        return VC7_FMT_R10G10B10A2_UINT;
    case DXGI_FORMAT_R11G11B10_FLOAT:
        return VC7_FMT_R11G11B10_FLOAT;
    case DXGI_FORMAT_R9G9B9E5_SHAREDEXP:
        return VC7_FMT_R9G9B9E5_SHAREDEXP;
    case DXGI_FORMAT_B5G6R5_UNORM:
        return VC7_FMT_B5G6R5_UNORM;
    case DXGI_FORMAT_B5G5R5A1_UNORM:
        return VC7_FMT_B5G5R5A1_UNORM;
    case DXGI_FORMAT_B4G4R4A4_UNORM:
        return VC7_FMT_B4G4R4A4_UNORM;
    case DXGI_FORMAT_R16G16B16A16_FLOAT:
    case DXGI_FORMAT_R16G16B16A16_TYPELESS:
        return VC7_FMT_R16G16B16A16_FLOAT;
    case DXGI_FORMAT_R16G16B16A16_UNORM:
        return VC7_FMT_R16G16B16A16_UNORM;
    case DXGI_FORMAT_R16G16B16A16_SNORM:
        return VC7_FMT_R16G16B16A16_SNORM;
    case DXGI_FORMAT_R16G16B16A16_UINT:
        return VC7_FMT_R16G16B16A16_UINT;
    case DXGI_FORMAT_R16G16B16A16_SINT:
        return VC7_FMT_R16G16B16A16_SINT;
    case DXGI_FORMAT_R16G16_FLOAT:
    case DXGI_FORMAT_R16G16_TYPELESS:
        return VC7_FMT_R16G16_FLOAT;
    case DXGI_FORMAT_R16G16_UNORM:
        return VC7_FMT_R16G16_UNORM;
    case DXGI_FORMAT_R16G16_SNORM:
        return VC7_FMT_R16G16_SNORM;
    case DXGI_FORMAT_R16G16_UINT:
        return VC7_FMT_R16G16_UINT;
    case DXGI_FORMAT_R16G16_SINT:
        return VC7_FMT_R16G16_SINT;
    case DXGI_FORMAT_R8_UNORM:
    case DXGI_FORMAT_R8_TYPELESS:
        return VC7_FMT_R8_UNORM;
    case DXGI_FORMAT_R8_SNORM:
        return VC7_FMT_R8_SNORM;
    case DXGI_FORMAT_R8_UINT:
        return VC7_FMT_R8_UINT;
    case DXGI_FORMAT_R8_SINT:
        return VC7_FMT_R8_SINT;
    case DXGI_FORMAT_A8_UNORM:
        return VC7_FMT_A8_UNORM;
    case DXGI_FORMAT_R8G8_UNORM:
    case DXGI_FORMAT_R8G8_TYPELESS:
        return VC7_FMT_R8G8_UNORM;
    case DXGI_FORMAT_R8G8_SNORM:
        return VC7_FMT_R8G8_SNORM;
    case DXGI_FORMAT_R8G8_UINT:
        return VC7_FMT_R8G8_UINT;
    case DXGI_FORMAT_R8G8_SINT:
        return VC7_FMT_R8G8_SINT;
    case DXGI_FORMAT_R16_FLOAT:
        return VC7_FMT_R16_FLOAT;
    case DXGI_FORMAT_R16_UNORM:
        return (BindFlags & D3D10_DDI_BIND_DEPTH_STENCIL) ? VC7_FMT_D16_UNORM : VC7_FMT_R16_UNORM;
    case DXGI_FORMAT_R16_SNORM:
        return VC7_FMT_R16_SNORM;
    case DXGI_FORMAT_R16_UINT:
        return VC7_FMT_R16_UINT;
    case DXGI_FORMAT_R16_SINT:
        return VC7_FMT_R16_SINT;
    case DXGI_FORMAT_R16_TYPELESS:
        return (BindFlags & D3D10_DDI_BIND_DEPTH_STENCIL) ? VC7_FMT_D16_UNORM : VC7_FMT_R16_FLOAT;
    case DXGI_FORMAT_D16_UNORM:
        return VC7_FMT_D16_UNORM;
    case DXGI_FORMAT_R32_FLOAT:
        return VC7_FMT_R32_FLOAT;
    case DXGI_FORMAT_R32_UINT:
        return VC7_FMT_R32_UINT;
    case DXGI_FORMAT_R32_SINT:
        return VC7_FMT_R32_SINT;
    case DXGI_FORMAT_R32_TYPELESS:
        return (BindFlags & D3D10_DDI_BIND_DEPTH_STENCIL) ? VC7_FMT_D32_FLOAT : VC7_FMT_R32_FLOAT;
    case DXGI_FORMAT_D32_FLOAT:
        return VC7_FMT_D32_FLOAT;
    case DXGI_FORMAT_D24_UNORM_S8_UINT:
    case DXGI_FORMAT_R24G8_TYPELESS:
    case DXGI_FORMAT_R24_UNORM_X8_TYPELESS:
    case DXGI_FORMAT_X24_TYPELESS_G8_UINT:
        return VC7_FMT_D24_UNORM_S8_UINT;
    case DXGI_FORMAT_D32_FLOAT_S8X24_UINT:
    case DXGI_FORMAT_R32G8X24_TYPELESS:
        return VC7_FMT_D32_FLOAT_S8X24_UINT;
    case DXGI_FORMAT_R32_FLOAT_X8X24_TYPELESS:
        return VC7_FMT_R32_FLOAT;
    case DXGI_FORMAT_X32_TYPELESS_G8X24_UINT:
        return VC7_FMT_R8_UINT;
    case DXGI_FORMAT_R32G32_FLOAT:
    case DXGI_FORMAT_R32G32_TYPELESS:
        return VC7_FMT_R32G32_FLOAT;
    case DXGI_FORMAT_R32G32_UINT:
        return VC7_FMT_R32G32_UINT;
    case DXGI_FORMAT_R32G32_SINT:
        return VC7_FMT_R32G32_SINT;
    case DXGI_FORMAT_R32G32B32A32_FLOAT:
    case DXGI_FORMAT_R32G32B32A32_TYPELESS:
        return VC7_FMT_R32G32B32A32_FLOAT;
    case DXGI_FORMAT_R32G32B32A32_UINT:
        return VC7_FMT_R32G32B32A32_UINT;
    case DXGI_FORMAT_R32G32B32A32_SINT:
        return VC7_FMT_R32G32B32A32_SINT;
    case DXGI_FORMAT_BC1_UNORM:
    case DXGI_FORMAT_BC1_TYPELESS:
        if (OutBc) { *OutBc = VC7_BC1_UNORM; }
        return VC7_FMT_R8G8B8A8_UNORM;
    case DXGI_FORMAT_BC1_UNORM_SRGB:
        if (OutBc) { *OutBc = VC7_BC1_UNORM; }
        return VC7_FMT_R8G8B8A8_SRGB;
    case DXGI_FORMAT_BC2_UNORM:
    case DXGI_FORMAT_BC2_TYPELESS:
        if (OutBc) { *OutBc = VC7_BC2_UNORM; }
        return VC7_FMT_R8G8B8A8_UNORM;
    case DXGI_FORMAT_BC2_UNORM_SRGB:
        if (OutBc) { *OutBc = VC7_BC2_UNORM; }
        return VC7_FMT_R8G8B8A8_SRGB;
    case DXGI_FORMAT_BC3_UNORM:
    case DXGI_FORMAT_BC3_TYPELESS:
        if (OutBc) { *OutBc = VC7_BC3_UNORM; }
        return VC7_FMT_R8G8B8A8_UNORM;
    case DXGI_FORMAT_BC3_UNORM_SRGB:
        if (OutBc) { *OutBc = VC7_BC3_UNORM; }
        return VC7_FMT_R8G8B8A8_SRGB;
    case DXGI_FORMAT_NV12:
        return VC7_FMT_R8_UNORM;
    case DXGI_FORMAT_P010:
        return VC7_FMT_R16_UNORM;
    case DXGI_FORMAT_YUY2:
        return VC7_FMT_R8G8B8A8_UNORM;
    default:
        return VC7_FMT_UNKNOWN;
    }
}

extern "C" BOOL Vc7UmdIsPlanarYuvFormat(DXGI_FORMAT Fmt)
{
    return (Fmt == DXGI_FORMAT_NV12 || Fmt == DXGI_FORMAT_P010) ? TRUE : FALSE;
}

extern "C" VOID Vc7UmdComputePlanarYuvLayout(
    DXGI_FORMAT Fmt,
    UINT32 Width,
    UINT32 Height,
    UINT32 ArraySize,
    UINT32 *OutRowPitch,
    UINT32 *OutPlane1Offset,
    UINT32 *OutPlane1Pitch,
    UINT32 *OutLayerStride,
    UINT64 *OutTotalBytes)
{
    UINT32 w = (Width > 0u) ? Width : 2u;
    UINT32 h = (Height > 0u) ? Height : 2u;
    UINT32 layers = (ArraySize > 0u) ? ArraySize : 1u;
    UINT32 plane0Bpp = (Fmt == DXGI_FORMAT_P010) ? 2u : 1u;
    /* 128-byte pitch alignment satisfies 64B HVS6 linear pitch AND guarantees
     * enough row width for synthetic 128B-column SAND128 frames at any width. */
    UINT32 rowPitch = AlignUp32(w * plane0Bpp, 128u);
    UINT32 chromaH  = (h + 1u) / 2u;
    UINT32 plane1Off = rowPitch * h; /* Exact D3D11 Map() NV12/P010 contract */
    UINT32 sliceBytes = rowPitch * (h + chromaH);
    UINT32 layerStride = AlignUp32(sliceBytes, 64u);
    UINT64 total = (UINT64)layerStride * (UINT64)layers;

    if (OutRowPitch)     { *OutRowPitch     = rowPitch; }
    if (OutPlane1Offset) { *OutPlane1Offset = plane1Off; }
    if (OutPlane1Pitch)  { *OutPlane1Pitch  = rowPitch; }
    if (OutLayerStride)  { *OutLayerStride  = layerStride; }
    if (OutTotalBytes)   { *OutTotalBytes   = total; }
}

extern "C" UINT32 Vc7UmdDxgiFormatBpp(DXGI_FORMAT Fmt)
{
    switch (Fmt) {
    case DXGI_FORMAT_R8_UNORM:
    case DXGI_FORMAT_R8_SNORM:
    case DXGI_FORMAT_R8_UINT:
    case DXGI_FORMAT_R8_SINT:
    case DXGI_FORMAT_R8_TYPELESS:
    case DXGI_FORMAT_A8_UNORM:
    case DXGI_FORMAT_NV12:
        return 1u;
    case DXGI_FORMAT_R8G8_UNORM:
    case DXGI_FORMAT_R8G8_SNORM:
    case DXGI_FORMAT_R8G8_UINT:
    case DXGI_FORMAT_R8G8_SINT:
    case DXGI_FORMAT_R8G8_TYPELESS:
    case DXGI_FORMAT_R16_FLOAT:
    case DXGI_FORMAT_R16_UNORM:
    case DXGI_FORMAT_R16_SNORM:
    case DXGI_FORMAT_R16_UINT:
    case DXGI_FORMAT_R16_SINT:
    case DXGI_FORMAT_R16_TYPELESS:
    case DXGI_FORMAT_D16_UNORM:
    case DXGI_FORMAT_B5G6R5_UNORM:
    case DXGI_FORMAT_B5G5R5A1_UNORM:
    case DXGI_FORMAT_B4G4R4A4_UNORM:
    case DXGI_FORMAT_P010:
    case DXGI_FORMAT_YUY2:
        return 2u;
    case DXGI_FORMAT_B8G8R8A8_UNORM:
    case DXGI_FORMAT_B8G8R8A8_UNORM_SRGB:
    case DXGI_FORMAT_B8G8R8A8_TYPELESS:
    case DXGI_FORMAT_B8G8R8X8_UNORM:
    case DXGI_FORMAT_B8G8R8X8_UNORM_SRGB:
    case DXGI_FORMAT_B8G8R8X8_TYPELESS:
    case DXGI_FORMAT_R8G8B8A8_UNORM:
    case DXGI_FORMAT_R8G8B8A8_UNORM_SRGB:
    case DXGI_FORMAT_R8G8B8A8_SNORM:
    case DXGI_FORMAT_R8G8B8A8_TYPELESS:
    case DXGI_FORMAT_R8G8B8A8_UINT:
    case DXGI_FORMAT_R8G8B8A8_SINT:
    case DXGI_FORMAT_R10G10B10A2_UNORM:
    case DXGI_FORMAT_R10G10B10A2_UINT:
    case DXGI_FORMAT_R10G10B10A2_TYPELESS:
    case DXGI_FORMAT_R11G11B10_FLOAT:
    case DXGI_FORMAT_R9G9B9E5_SHAREDEXP:
    case DXGI_FORMAT_R16G16_FLOAT:
    case DXGI_FORMAT_R16G16_UNORM:
    case DXGI_FORMAT_R16G16_SNORM:
    case DXGI_FORMAT_R16G16_UINT:
    case DXGI_FORMAT_R16G16_SINT:
    case DXGI_FORMAT_R16G16_TYPELESS:
    case DXGI_FORMAT_R32_FLOAT:
    case DXGI_FORMAT_R32_UINT:
    case DXGI_FORMAT_R32_SINT:
    case DXGI_FORMAT_R32_TYPELESS:
    case DXGI_FORMAT_D32_FLOAT:
    case DXGI_FORMAT_D24_UNORM_S8_UINT:
    case DXGI_FORMAT_R24G8_TYPELESS:
    case DXGI_FORMAT_R24_UNORM_X8_TYPELESS:
    case DXGI_FORMAT_X24_TYPELESS_G8_UINT:
        return 4u;
    case DXGI_FORMAT_R16G16B16A16_FLOAT:
    case DXGI_FORMAT_R16G16B16A16_UNORM:
    case DXGI_FORMAT_R16G16B16A16_SNORM:
    case DXGI_FORMAT_R16G16B16A16_UINT:
    case DXGI_FORMAT_R16G16B16A16_SINT:
    case DXGI_FORMAT_R16G16B16A16_TYPELESS:
    case DXGI_FORMAT_R32G32_FLOAT:
    case DXGI_FORMAT_R32G32_UINT:
    case DXGI_FORMAT_R32G32_SINT:
    case DXGI_FORMAT_R32G32_TYPELESS:
    case DXGI_FORMAT_D32_FLOAT_S8X24_UINT:
    case DXGI_FORMAT_R32G8X24_TYPELESS:
    case DXGI_FORMAT_R32_FLOAT_X8X24_TYPELESS:
    case DXGI_FORMAT_X32_TYPELESS_G8X24_UINT:
        return 8u;
    case DXGI_FORMAT_R32G32B32_FLOAT:
    case DXGI_FORMAT_R32G32B32_UINT:
    case DXGI_FORMAT_R32G32B32_SINT:
        return 12u;
    case DXGI_FORMAT_R32G32B32A32_FLOAT:
    case DXGI_FORMAT_R32G32B32A32_UINT:
    case DXGI_FORMAT_R32G32B32A32_SINT:
    case DXGI_FORMAT_R32G32B32A32_TYPELESS:
        return 16u;
    default:
        return 0u;
    }
}

extern "C" BOOL Vc7UmdDxgiToVertexFormat(
    DXGI_FORMAT Fmt, VC7_VERTEX_FORMAT *OutFmt, BOOL *OutIsBgra)
{
    if (OutIsBgra) {
        *OutIsBgra = FALSE;
    }
    VC7_VERTEX_FORMAT vf = VC7_VFMT_R32G32B32A32_FLOAT;
    switch (Fmt) {
    case DXGI_FORMAT_R32_FLOAT:            vf = VC7_VFMT_R32_FLOAT; break;
    case DXGI_FORMAT_R32G32_FLOAT:         vf = VC7_VFMT_R32G32_FLOAT; break;
    case DXGI_FORMAT_R32G32B32_FLOAT:      vf = VC7_VFMT_R32G32B32_FLOAT; break;
    case DXGI_FORMAT_R32G32B32A32_FLOAT:   vf = VC7_VFMT_R32G32B32A32_FLOAT; break;
    case DXGI_FORMAT_R8_UNORM:             vf = VC7_VFMT_R8_UNORM; break;
    case DXGI_FORMAT_R8_SNORM:             vf = VC7_VFMT_R8_SNORM; break;
    case DXGI_FORMAT_R8_UINT:              vf = VC7_VFMT_R8_UINT; break;
    case DXGI_FORMAT_R8_SINT:              vf = VC7_VFMT_R8_SINT; break;
    case DXGI_FORMAT_R8G8_UNORM:           vf = VC7_VFMT_R8G8_UNORM; break;
    case DXGI_FORMAT_R8G8_SNORM:           vf = VC7_VFMT_R8G8_SNORM; break;
    case DXGI_FORMAT_R8G8_UINT:            vf = VC7_VFMT_R8G8_UINT; break;
    case DXGI_FORMAT_R8G8_SINT:            vf = VC7_VFMT_R8G8_SINT; break;
    case DXGI_FORMAT_R8G8B8A8_UNORM:       vf = VC7_VFMT_R8G8B8A8_UNORM; break;
    case DXGI_FORMAT_R8G8B8A8_SNORM:       vf = VC7_VFMT_R8G8B8A8_SNORM; break;
    case DXGI_FORMAT_B8G8R8A8_UNORM:
        vf = VC7_VFMT_B8G8R8A8_UNORM;
        if (OutIsBgra) { *OutIsBgra = TRUE; }
        break;
    case DXGI_FORMAT_R8G8B8A8_UINT:        vf = VC7_VFMT_R8G8B8A8_UINT; break;
    case DXGI_FORMAT_R8G8B8A8_SINT:        vf = VC7_VFMT_R8G8B8A8_SINT; break;
    case DXGI_FORMAT_R16_FLOAT:            vf = VC7_VFMT_R16_FLOAT; break;
    case DXGI_FORMAT_R16_UNORM:            vf = VC7_VFMT_R16_UNORM; break;
    case DXGI_FORMAT_R16_SNORM:            vf = VC7_VFMT_R16_SNORM; break;
    case DXGI_FORMAT_R16_UINT:             vf = VC7_VFMT_R16_UINT; break;
    case DXGI_FORMAT_R16_SINT:             vf = VC7_VFMT_R16_SINT; break;
    case DXGI_FORMAT_R16G16_FLOAT:         vf = VC7_VFMT_R16G16_FLOAT; break;
    case DXGI_FORMAT_R16G16B16A16_FLOAT:   vf = VC7_VFMT_R16G16B16A16_FLOAT; break;
    case DXGI_FORMAT_R16G16_UNORM:         vf = VC7_VFMT_R16G16_UNORM; break;
    case DXGI_FORMAT_R16G16B16A16_UNORM:   vf = VC7_VFMT_R16G16B16A16_UNORM; break;
    case DXGI_FORMAT_R16G16_SNORM:         vf = VC7_VFMT_R16G16_SNORM; break;
    case DXGI_FORMAT_R16G16B16A16_SNORM:   vf = VC7_VFMT_R16G16B16A16_SNORM; break;
    case DXGI_FORMAT_R16G16_UINT:          vf = VC7_VFMT_R16G16_UINT; break;
    case DXGI_FORMAT_R16G16_SINT:          vf = VC7_VFMT_R16G16_SINT; break;
    case DXGI_FORMAT_R16G16B16A16_UINT:    vf = VC7_VFMT_R16G16B16A16_UINT; break;
    case DXGI_FORMAT_R16G16B16A16_SINT:    vf = VC7_VFMT_R16G16B16A16_SINT; break;
    case DXGI_FORMAT_R32_UINT:             vf = VC7_VFMT_R32_UINT; break;
    case DXGI_FORMAT_R32_SINT:             vf = VC7_VFMT_R32_SINT; break;
    case DXGI_FORMAT_R32G32_UINT:          vf = VC7_VFMT_R32G32_UINT; break;
    case DXGI_FORMAT_R32G32_SINT:          vf = VC7_VFMT_R32G32_SINT; break;
    case DXGI_FORMAT_R32G32B32_UINT:       vf = VC7_VFMT_R32G32B32_UINT; break;
    case DXGI_FORMAT_R32G32B32_SINT:       vf = VC7_VFMT_R32G32B32_SINT; break;
    case DXGI_FORMAT_R32G32B32A32_UINT:    vf = VC7_VFMT_R32G32B32A32_UINT; break;
    case DXGI_FORMAT_R32G32B32A32_SINT:    vf = VC7_VFMT_R32G32B32A32_SINT; break;
    case DXGI_FORMAT_R10G10B10A2_UNORM:    vf = VC7_VFMT_R10G10B10A2_UNORM; break;
    case DXGI_FORMAT_R10G10B10A2_UINT:     vf = VC7_VFMT_R10G10B10A2_UINT; break;
    default:
        return FALSE;
    }
    if (OutFmt) {
        *OutFmt = vf;
    }
    return TRUE;
}

extern "C" UINT32 Vc7UmdProbeOrSyncMpoBoSeg(
    VC7_UMD_DEVICE *Dev,
    UINT64 GpuVa,
    UINT32 CookieHi,
    UINT32 CookieLo,
    BOOL IsReader)
{
    if (!Dev || !Dev->Adapter || !Dev->KTCallbacks.pfnEscapeCb ||
        GpuVa < VC7_USER_GPU_VA_MIN || GpuVa >= VC7_USER_GPU_VA_LIMIT ||
        (GpuVa & 0xFFFull) != 0ull) {
        return 0u;
    }
    struct {
        UINT32 Magic;
        UINT32 Version;
        UINT32 Op;
        UINT32 Reserved;
        UINT64 MetaGpuVa;
        UINT32 TagWords[4];
    } escPkt;
    C_ASSERT(sizeof(escPkt) == 40);
    memset(&escPkt, 0, sizeof(escPkt));
    escPkt.Magic       = 0x56433745u; /* VC7_ESCAPE_MAGIC */
    escPkt.Version     = 1u;          /* VC7_ESCAPE_VERSION */
    escPkt.Op          = 13u;         /* Vc7EscapeQuerySeg1SandTag */
    escPkt.Reserved    = (CookieLo != 0u) ? 3u : 2u;
    escPkt.MetaGpuVa   = GpuVa;
    escPkt.TagWords[0] = CookieHi;
    escPkt.TagWords[1] = CookieLo;
    escPkt.TagWords[2] = IsReader ? 1u : 0u;

    D3DDDICB_ESCAPE esc;
    memset(&esc, 0, sizeof(esc));
    esc.hDevice               = Dev->hRTDevice.handle;
    esc.pPrivateDriverData    = &escPkt;
    esc.PrivateDriverDataSize = sizeof(escPkt);
    esc.hContext              = Dev->hContext;
    if (FAILED(Dev->KTCallbacks.pfnEscapeCb(Dev->Adapter->hRTAdapter.handle, &esc))) {
        return 0u;
    }
    return escPkt.Reserved;
}

extern "C" ULONG Vc7UmdDxgiToD3dddiFormat(DXGI_FORMAT Fmt)
{
    switch (Fmt) {
    case DXGI_FORMAT_B8G8R8A8_UNORM:
    case DXGI_FORMAT_B8G8R8A8_UNORM_SRGB:
    case DXGI_FORMAT_B8G8R8A8_TYPELESS:       return (ULONG)D3DDDIFMT_A8R8G8B8;
    case DXGI_FORMAT_B8G8R8X8_UNORM:
    case DXGI_FORMAT_B8G8R8X8_UNORM_SRGB:
    case DXGI_FORMAT_B8G8R8X8_TYPELESS:       return (ULONG)D3DDDIFMT_X8R8G8B8;
    case DXGI_FORMAT_R8G8B8A8_UNORM:
    case DXGI_FORMAT_R8G8B8A8_UNORM_SRGB:
    case DXGI_FORMAT_R8G8B8A8_TYPELESS:       return (ULONG)D3DDDIFMT_A8B8G8R8;
    case DXGI_FORMAT_R10G10B10A2_UNORM:
    case DXGI_FORMAT_R10G10B10A2_TYPELESS:    return (ULONG)D3DDDIFMT_A2B10G10R10;
    case DXGI_FORMAT_R16G16B16A16_FLOAT:
    case DXGI_FORMAT_R16G16B16A16_TYPELESS:   return (ULONG)D3DDDIFMT_A16B16G16R16F;
    case DXGI_FORMAT_A8_UNORM:                return (ULONG)D3DDDIFMT_A8;
    case DXGI_FORMAT_R8_UNORM:                return (ULONG)D3DDDIFMT_L8;
    case DXGI_FORMAT_R8G8_UNORM:              return (ULONG)D3DDDIFMT_A8L8;
    case DXGI_FORMAT_R16_FLOAT:               return (ULONG)D3DDDIFMT_R16F;
    case DXGI_FORMAT_R32_FLOAT:               return (ULONG)D3DDDIFMT_R32F;
    case DXGI_FORMAT_D24_UNORM_S8_UINT:
    case DXGI_FORMAT_R24G8_TYPELESS:          return (ULONG)D3DDDIFMT_D24S8;
    case DXGI_FORMAT_D16_UNORM:               return (ULONG)D3DDDIFMT_D16;
    case DXGI_FORMAT_D32_FLOAT:               return (ULONG)D3DDDIFMT_D32F_LOCKABLE;
    case DXGI_FORMAT_D32_FLOAT_S8X24_UINT:
    case DXGI_FORMAT_R32G8X24_TYPELESS:       return (ULONG)D3DDDIFMT_D32F_LOCKABLE;
    case DXGI_FORMAT_B4G4R4A4_UNORM:          return (ULONG)D3DDDIFMT_A4R4G4B4;
    case DXGI_FORMAT_NV12:                    return 0x3231564EUL; /* MAKEFOURCC('N','V','1','2') */
    case DXGI_FORMAT_P010:                    return 0x30313050UL; /* MAKEFOURCC('P','0','1','0') */
    case DXGI_FORMAT_YUY2:                    return 0x32595559UL; /* MAKEFOURCC('Y','U','Y','2') */
    default:                                  return (ULONG)D3DDDIFMT_A8R8G8B8;
    }
}

extern "C" DXGI_FORMAT Vc7UmdD3dddiToDxgiFormat(ULONG D3dddiFmt)
{
    if (D3dddiFmt == 0x3231564EUL) { return DXGI_FORMAT_NV12; }
    if (D3dddiFmt == 0x30313050UL) { return DXGI_FORMAT_P010; }
    if (D3dddiFmt == 0x32595559UL) { return DXGI_FORMAT_YUY2; }
    switch ((D3DDDIFORMAT)D3dddiFmt) {
    case D3DDDIFMT_A8R8G8B8:       return DXGI_FORMAT_B8G8R8A8_UNORM;
    case D3DDDIFMT_X8R8G8B8:       return DXGI_FORMAT_B8G8R8X8_UNORM;
    case D3DDDIFMT_A8B8G8R8:       return DXGI_FORMAT_R8G8B8A8_UNORM;
    case D3DDDIFMT_A2B10G10R10:    return DXGI_FORMAT_R10G10B10A2_UNORM;
    case D3DDDIFMT_A16B16G16R16F:  return DXGI_FORMAT_R16G16B16A16_FLOAT;
    case D3DDDIFMT_A8:             return DXGI_FORMAT_A8_UNORM;
    case D3DDDIFMT_L8:             return DXGI_FORMAT_R8_UNORM;
    case D3DDDIFMT_A8L8:           return DXGI_FORMAT_R8G8_UNORM;
    case D3DDDIFMT_R16F:           return DXGI_FORMAT_R16_FLOAT;
    case D3DDDIFMT_R32F:           return DXGI_FORMAT_R32_FLOAT;
    case D3DDDIFMT_D24S8:          return DXGI_FORMAT_D24_UNORM_S8_UINT;
    case D3DDDIFMT_D16:            return DXGI_FORMAT_D16_UNORM;
    case D3DDDIFMT_D32F_LOCKABLE:  return DXGI_FORMAT_D32_FLOAT;
    default:                       return DXGI_FORMAT_B8G8R8A8_UNORM;
    }
}

/* =========================================================================
 * Format Support, MSAA & Counter Queries
 * ========================================================================= */

extern "C" VOID APIENTRY Vc7CheckFormatSupport(
    D3D10DDI_HDEVICE hDevice, DXGI_FORMAT Format, _Out_ UINT *pFormatCaps)
{
    if (!pFormatCaps) {
        return;
    }
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    UINT32 featFlags = (dev && dev->Magic == VC7_UMD_DEVICE_MAGIC && dev->Adapter)
        ? dev->Adapter->Info.FeatureFlags : 0u;

    const UINT kFullRtBlend =
        D3D10_DDI_FORMAT_SUPPORT_SHADER_SAMPLE |
        D3D10_DDI_FORMAT_SUPPORT_RENDERTARGET |
        D3D10_DDI_FORMAT_SUPPORT_BLENDABLE |
        D3D10_DDI_FORMAT_SUPPORT_MULTISAMPLE_RENDERTARGET |
        D3D10_DDI_FORMAT_SUPPORT_MULTISAMPLE_LOAD;
    const UINT kVpIo =
        D3D11_1DDI_FORMAT_SUPPORT_VIDEO_PROCESSOR_INPUT |
        D3D11_1DDI_FORMAT_SUPPORT_VIDEO_PROCESSOR_OUTPUT;
    const UINT kFloat32Rt =
        D3D10_DDI_FORMAT_SUPPORT_SHADER_SAMPLE |
        D3D10_DDI_FORMAT_SUPPORT_RENDERTARGET |
        D3D10_DDI_FORMAT_SUPPORT_MULTISAMPLE_RENDERTARGET |
        D3D10_DDI_FORMAT_SUPPORT_MULTISAMPLE_LOAD;
    const UINT kIntRt =
        D3D10_DDI_FORMAT_SUPPORT_RENDERTARGET |
        D3D10_DDI_FORMAT_SUPPORT_MULTISAMPLE_RENDERTARGET |
        D3D10_DDI_FORMAT_SUPPORT_MULTISAMPLE_LOAD;
    const UINT kUavRw =
        D3D11_1DDI_FORMAT_SUPPORT_UAV_WRITES |
        D3DWDDM2_0DDI_FORMAT_SUPPORT_UAV_READS;
    /* Windows 11 dwmcore!CD3DDevice::IsFrontBufferRenderingSupported enables D3D12
     * ComputeScribble (0x02000480) on DWM's desktop swapchain whenever the swapchain
     * format reports TYPED_UNORDERED_ACCESS_VIEW on a WDDM >= 2.6 KMD, which fails on
     * a D3D11-only adapter without a D3D12 UMD. Suppress UAV caps on DWM desktop
     * swapchain formats strictly inside dwm.exe while keeping full BGRA8/RGBA8/HDR
     * UAV R/W in Chrome, Dawn WebGPU, and all D3D11 applications. */
    const UINT kDisplayUavRw = IsDwmCompositorProcess() ? 0u : kUavRw;

    UINT caps = 0u;
    switch (Format) {
    /* Full 2D + Cube + Mip + RenderTarget + Blendable + 4x MSAA + UAV R/W + VB/Buffer + VideoProcessor I/O */
    case DXGI_FORMAT_B8G8R8A8_UNORM:
    case DXGI_FORMAT_R8G8B8A8_UNORM:
        caps = kFullRtBlend | kVpIo | kDisplayUavRw |
               D3D11_1DDI_FORMAT_SUPPORT_VERTEX_BUFFER |
               D3D11_1DDI_FORMAT_SUPPORT_BUFFER |
               D3D11_1DDI_FORMAT_SUPPORT_DISPLAY;
        if ((featFlags & VC7_FEAT_HVS6_MPO_NV12_P010) != 0u) {
            caps |= D3D11_1DDI_FORMAT_SUPPORT_MULTIPLANE_OVERLAY;
        }
        break;

    case DXGI_FORMAT_R16G16B16A16_FLOAT:
        caps = kFullRtBlend | kVpIo | kDisplayUavRw |
               D3D11_1DDI_FORMAT_SUPPORT_VERTEX_BUFFER |
               D3D11_1DDI_FORMAT_SUPPORT_BUFFER;
        break;

    case DXGI_FORMAT_R10G10B10A2_UNORM:
        caps = kFullRtBlend | kVpIo | kDisplayUavRw |
               D3D11_1DDI_FORMAT_SUPPORT_VERTEX_BUFFER |
               D3D11_1DDI_FORMAT_SUPPORT_BUFFER |
               D3D11_1DDI_FORMAT_SUPPORT_DISPLAY;
        if ((featFlags & VC7_FEAT_HVS6_MPO_NV12_P010) != 0u) {
            caps |= D3D11_1DDI_FORMAT_SUPPORT_MULTIPLANE_OVERLAY;
        }
        break;

    /* Packed 4:2:2 8-bit YUV (YUY2): Sampleable + VideoProcessor Input + HVS6 MPO3 */
    case DXGI_FORMAT_YUY2:
        caps = D3D10_DDI_FORMAT_SUPPORT_SHADER_SAMPLE |
               D3D11_1DDI_FORMAT_SUPPORT_VIDEO_PROCESSOR_INPUT;
        if ((featFlags & VC7_FEAT_HVS6_MPO_NV12_P010) != 0u) {
            caps |= D3D11_1DDI_FORMAT_SUPPORT_MULTIPLANE_OVERLAY |
                    D3D11_1DDI_FORMAT_SUPPORT_DISPLAY;
        }
        break;

    /* sRGB / X8 formats (never typed BUFFER or VERTEX_BUFFER) */
    case DXGI_FORMAT_B8G8R8A8_UNORM_SRGB:
    case DXGI_FORMAT_B8G8R8X8_UNORM:
    case DXGI_FORMAT_B8G8R8X8_UNORM_SRGB:
    case DXGI_FORMAT_R8G8B8A8_UNORM_SRGB:
        caps = kFullRtBlend | kVpIo | D3D11_1DDI_FORMAT_SUPPORT_DISPLAY;
        if ((featFlags & VC7_FEAT_HVS6_MPO_NV12_P010) != 0u) {
            caps |= D3D11_1DDI_FORMAT_SUPPORT_MULTIPLANE_OVERLAY;
        }
        break;

    /* Planar YUV 4:2:0 8-bit (NV12) & 10-bit (P010) */
    case DXGI_FORMAT_NV12:
    case DXGI_FORMAT_P010:
        caps = D3D10_DDI_FORMAT_SUPPORT_SHADER_SAMPLE |
               D3D10_DDI_FORMAT_SUPPORT_RENDERTARGET |
               kVpIo;
        if ((featFlags & VC7_FEAT_HEVC_NODE1) != 0u) {
            caps |= D3D11_1DDI_FORMAT_SUPPORT_DECODER_OUTPUT;
        }
        if ((featFlags & VC7_FEAT_HVS6_MPO_NV12_P010) != 0u) {
            caps |= D3D11_1DDI_FORMAT_SUPPORT_MULTIPLANE_OVERLAY |
                    D3D11_1DDI_FORMAT_SUPPORT_DISPLAY;
        }
        break;

    /* Mandatory FL 10_1 UNORM / SNORM / FP16 blendable + 4x MSAA + UAV R/W + VB/Buffer formats */
    case DXGI_FORMAT_R8_UNORM:
    case DXGI_FORMAT_R8_SNORM:
    case DXGI_FORMAT_R8G8_UNORM:
    case DXGI_FORMAT_R8G8_SNORM:
    case DXGI_FORMAT_R8G8B8A8_SNORM:
    case DXGI_FORMAT_R16_FLOAT:
    case DXGI_FORMAT_R16_UNORM:
    case DXGI_FORMAT_R16_SNORM:
    case DXGI_FORMAT_R16G16_FLOAT:
    case DXGI_FORMAT_R16G16_UNORM:
    case DXGI_FORMAT_R16G16_SNORM:
    case DXGI_FORMAT_R16G16B16A16_UNORM:
    case DXGI_FORMAT_R16G16B16A16_SNORM:
        caps = kFullRtBlend | kUavRw |
               D3D11_1DDI_FORMAT_SUPPORT_VERTEX_BUFFER |
               D3D11_1DDI_FORMAT_SUPPORT_BUFFER;
        break;

    /* Packed HDR float RT + UAV R/W (no VB) */
    case DXGI_FORMAT_R11G11B10_FLOAT:
        caps = kFullRtBlend | kUavRw |
               D3D11_1DDI_FORMAT_SUPPORT_BUFFER;
        break;

    /* 16-bit packed color RTs + UAV R/W (required for TypedUAVLoadAdditionalFormats) */
    case DXGI_FORMAT_B5G6R5_UNORM:
    case DXGI_FORMAT_B5G5R5A1_UNORM:
    case DXGI_FORMAT_B4G4R4A4_UNORM:
        caps = kFullRtBlend | kUavRw;
        break;

    /* Direct2D/XAML A8 alpha-mask RT + 38th mandatory TypedUAVLoadAdditionalFormats member */
    case DXGI_FORMAT_A8_UNORM:
        caps = kFullRtBlend | kUavRw;
        break;

    /* Sampled-only compressed and shared-exp formats */
    case DXGI_FORMAT_BC1_UNORM:
    case DXGI_FORMAT_BC1_UNORM_SRGB:
    case DXGI_FORMAT_BC2_UNORM:
    case DXGI_FORMAT_BC2_UNORM_SRGB:
    case DXGI_FORMAT_BC3_UNORM:
    case DXGI_FORMAT_BC3_UNORM_SRGB:
    case DXGI_FORMAT_BC4_UNORM:
    case DXGI_FORMAT_BC4_SNORM:
    case DXGI_FORMAT_BC5_UNORM:
    case DXGI_FORMAT_BC5_SNORM:
    case DXGI_FORMAT_R9G9B9E5_SHAREDEXP:
        caps = D3D10_DDI_FORMAT_SUPPORT_SHADER_SAMPLE;
        break;

    /* Float32 RT + Sampled + 4x MSAA + UAV R/W (non-blendable) */
    case DXGI_FORMAT_R32_FLOAT:
    case DXGI_FORMAT_R32G32_FLOAT:
    case DXGI_FORMAT_R32G32B32A32_FLOAT:
        caps = kFloat32Rt | kUavRw |
               D3D11_1DDI_FORMAT_SUPPORT_VERTEX_BUFFER |
               D3D11_1DDI_FORMAT_SUPPORT_BUFFER;
        break;

    /* Integer RTs + UAV R/W (STRICTLY NO SHADER_SAMPLE and NO BLENDABLE in D3D10/11!) */
    case DXGI_FORMAT_R32_UINT:
    case DXGI_FORMAT_R32_SINT:
    case DXGI_FORMAT_R32G32_UINT:
    case DXGI_FORMAT_R32G32_SINT:
    case DXGI_FORMAT_R32G32B32A32_UINT:
    case DXGI_FORMAT_R32G32B32A32_SINT:
    case DXGI_FORMAT_R8_UINT:
    case DXGI_FORMAT_R8_SINT:
    case DXGI_FORMAT_R8G8_UINT:
    case DXGI_FORMAT_R8G8_SINT:
    case DXGI_FORMAT_R8G8B8A8_UINT:
    case DXGI_FORMAT_R8G8B8A8_SINT:
    case DXGI_FORMAT_R16_UINT:
    case DXGI_FORMAT_R16_SINT:
    case DXGI_FORMAT_R16G16_UINT:
    case DXGI_FORMAT_R16G16_SINT:
    case DXGI_FORMAT_R16G16B16A16_UINT:
    case DXGI_FORMAT_R16G16B16A16_SINT:
    case DXGI_FORMAT_R10G10B10A2_UINT:
        caps = kIntRt | kUavRw |
               D3D11_1DDI_FORMAT_SUPPORT_VERTEX_BUFFER |
               D3D11_1DDI_FORMAT_SUPPORT_BUFFER;
        break;

    /* Depth SRV views (sampleable + ld2dms) */
    case DXGI_FORMAT_R24_UNORM_X8_TYPELESS:
    case DXGI_FORMAT_R32_FLOAT_X8X24_TYPELESS:
        caps = D3D10_DDI_FORMAT_SUPPORT_SHADER_SAMPLE |
               D3D10_DDI_FORMAT_SUPPORT_MULTISAMPLE_LOAD;
        break;

    /* Stencil SRV views (integer: ld2dms only, NO SHADER_SAMPLE) */
    case DXGI_FORMAT_X24_TYPELESS_G8_UINT:
    case DXGI_FORMAT_X32_TYPELESS_G8X24_UINT:
        caps = D3D10_DDI_FORMAT_SUPPORT_MULTISAMPLE_LOAD;
        break;

    /* Depth/Stencil concrete formats: MUST advertise MULTISAMPLE_RENDERTARGET
     * to match CheckMultisampleQualityLevels(fmt, 4) == 1 in d3d11.dll! */
    case DXGI_FORMAT_D24_UNORM_S8_UINT:
    case DXGI_FORMAT_D16_UNORM:
    case DXGI_FORMAT_D32_FLOAT:
    case DXGI_FORMAT_D32_FLOAT_S8X24_UINT:
        caps = D3D10_DDI_FORMAT_SUPPORT_MULTISAMPLE_RENDERTARGET;
        break;

    /* Typeless parents: MUST return 0 in CheckFormatSupport */
    case DXGI_FORMAT_R24G8_TYPELESS:
    case DXGI_FORMAT_R16_TYPELESS:
    case DXGI_FORMAT_R32_TYPELESS:
    case DXGI_FORMAT_R32G8X24_TYPELESS:
        caps = 0u;
        break;

    /* Vertex / Buffer-only 96-bit formats */
    case DXGI_FORMAT_R32G32B32_FLOAT:
    case DXGI_FORMAT_R32G32B32_UINT:
    case DXGI_FORMAT_R32G32B32_SINT:
        caps = D3D11_1DDI_FORMAT_SUPPORT_VERTEX_BUFFER |
               D3D11_1DDI_FORMAT_SUPPORT_BUFFER;
        break;

    case DXGI_FORMAT_R10G10B10_XR_BIAS_A2_UNORM:
        caps = D3D10_DDI_FORMAT_SUPPORT_NOT_SUPPORTED;
        break;

    default:
        caps = 0u;
        break;
    }

    *pFormatCaps = caps;
}

extern "C" VOID APIENTRY Vc7CheckMultisampleQualityLevels(
    D3D10DDI_HDEVICE hDevice, DXGI_FORMAT Format, UINT SampleCount, UINT Flags,
    _Out_ UINT *pNumQualityLevels)
{
    (void)hDevice;
    if (!pNumQualityLevels) {
        return;
    }
    if (Flags != 0u) {
        *pNumQualityLevels = 0u;
        return;
    }
    if (Format == DXGI_FORMAT_R10G10B10_XR_BIAS_A2_UNORM) {
        *pNumQualityLevels = 0u;
        return;
    }
    if (SampleCount == 1u) {
        *pNumQualityLevels = 1u;
        return;
    }
    if (SampleCount != 4u) {
        *pNumQualityLevels = 0u;
        return;
    }
    /* V3D 7.1 native 4x MSAA supported on all FL 10_1 color & depth/stencil formats */
    switch (Format) {
    case DXGI_FORMAT_B8G8R8A8_UNORM:
    case DXGI_FORMAT_B8G8R8A8_UNORM_SRGB:
    case DXGI_FORMAT_B8G8R8A8_TYPELESS:
    case DXGI_FORMAT_B8G8R8X8_UNORM:
    case DXGI_FORMAT_B8G8R8X8_UNORM_SRGB:
    case DXGI_FORMAT_B8G8R8X8_TYPELESS:
    case DXGI_FORMAT_R8G8B8A8_UNORM:
    case DXGI_FORMAT_R8G8B8A8_UNORM_SRGB:
    case DXGI_FORMAT_R8G8B8A8_SNORM:
    case DXGI_FORMAT_R8G8B8A8_TYPELESS:
    case DXGI_FORMAT_R8G8B8A8_UINT:
    case DXGI_FORMAT_R8G8B8A8_SINT:
    case DXGI_FORMAT_R10G10B10A2_UNORM:
    case DXGI_FORMAT_R10G10B10A2_UINT:
    case DXGI_FORMAT_R10G10B10A2_TYPELESS:
    case DXGI_FORMAT_R11G11B10_FLOAT:
    case DXGI_FORMAT_B5G6R5_UNORM:
    case DXGI_FORMAT_B5G5R5A1_UNORM:
    case DXGI_FORMAT_B4G4R4A4_UNORM:
    case DXGI_FORMAT_R8_UNORM:
    case DXGI_FORMAT_R8_SNORM:
    case DXGI_FORMAT_R8_UINT:
    case DXGI_FORMAT_R8_SINT:
    case DXGI_FORMAT_R8_TYPELESS:
    case DXGI_FORMAT_A8_UNORM:
    case DXGI_FORMAT_R8G8_UNORM:
    case DXGI_FORMAT_R8G8_SNORM:
    case DXGI_FORMAT_R8G8_UINT:
    case DXGI_FORMAT_R8G8_SINT:
    case DXGI_FORMAT_R8G8_TYPELESS:
    case DXGI_FORMAT_R16_FLOAT:
    case DXGI_FORMAT_R16_UNORM:
    case DXGI_FORMAT_R16_SNORM:
    case DXGI_FORMAT_R16_UINT:
    case DXGI_FORMAT_R16_SINT:
    case DXGI_FORMAT_R16_TYPELESS:
    case DXGI_FORMAT_R16G16_FLOAT:
    case DXGI_FORMAT_R16G16_UNORM:
    case DXGI_FORMAT_R16G16_SNORM:
    case DXGI_FORMAT_R16G16_UINT:
    case DXGI_FORMAT_R16G16_SINT:
    case DXGI_FORMAT_R16G16_TYPELESS:
    case DXGI_FORMAT_R16G16B16A16_FLOAT:
    case DXGI_FORMAT_R16G16B16A16_UNORM:
    case DXGI_FORMAT_R16G16B16A16_SNORM:
    case DXGI_FORMAT_R16G16B16A16_UINT:
    case DXGI_FORMAT_R16G16B16A16_SINT:
    case DXGI_FORMAT_R16G16B16A16_TYPELESS:
    case DXGI_FORMAT_R32_FLOAT:
    case DXGI_FORMAT_R32_UINT:
    case DXGI_FORMAT_R32_SINT:
    case DXGI_FORMAT_R32_TYPELESS:
    case DXGI_FORMAT_R32G32_FLOAT:
    case DXGI_FORMAT_R32G32_UINT:
    case DXGI_FORMAT_R32G32_SINT:
    case DXGI_FORMAT_R32G32_TYPELESS:
    case DXGI_FORMAT_R32G32B32A32_FLOAT:
    case DXGI_FORMAT_R32G32B32A32_UINT:
    case DXGI_FORMAT_R32G32B32A32_SINT:
    case DXGI_FORMAT_R32G32B32A32_TYPELESS:
    case DXGI_FORMAT_D16_UNORM:
    case DXGI_FORMAT_D24_UNORM_S8_UINT:
    case DXGI_FORMAT_R24G8_TYPELESS:
    case DXGI_FORMAT_D32_FLOAT:
    case DXGI_FORMAT_D32_FLOAT_S8X24_UINT:
    case DXGI_FORMAT_R32G8X24_TYPELESS:
        *pNumQualityLevels = 1u;
        break;
    default:
        *pNumQualityLevels = 0u;
        break;
    }
}

extern "C" VOID APIENTRY Vc7CheckMultisampleQualityLevels10(
    D3D10DDI_HDEVICE hDevice, DXGI_FORMAT Format, UINT SampleCount,
    _Out_ UINT *pNumQualityLevels)
{
    Vc7CheckMultisampleQualityLevels(hDevice, Format, SampleCount, 0u, pNumQualityLevels);
}

extern "C" VOID APIENTRY Vc7CheckCounterInfo(
    D3D10DDI_HDEVICE hDevice, _Out_ D3D10DDI_COUNTER_INFO *pCounterInfo)
{
    (void)hDevice;
    if (pCounterInfo) {
        memset(pCounterInfo, 0, sizeof(*pCounterInfo));
    }
}

extern "C" VOID APIENTRY Vc7CheckCounter(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_QUERY Query,
    _Out_ D3D10DDI_COUNTER_TYPE *pCounterType, _Out_ UINT *pActiveCounters,
    _Out_writes_to_opt_(*pNameLength, *pNameLength) LPSTR pName, _Inout_opt_ UINT *pNameLength,
    _Out_writes_to_opt_(*pUnitsLength, *pUnitsLength) LPSTR pUnits, _Inout_opt_ UINT *pUnitsLength,
    _Out_writes_to_opt_(*pDescriptionLength, *pDescriptionLength) LPSTR pDescription,
    _Inout_opt_ UINT *pDescriptionLength)
{
    (void)hDevice;
    (void)Query;
    if (pCounterType) { *pCounterType = (D3D10DDI_COUNTER_TYPE)0; }
    if (pActiveCounters) { *pActiveCounters = 0u; }

    if (pName && pNameLength && *pNameLength > 0u) {
        pName[0]     = '\0';
        *pNameLength = 1u;
    } else {
        if (pNameLength) { *pNameLength = pName ? 0u : 1u; }
        if (pName)       { _Analysis_assume_nullterminated_(pName); }
    }

    if (pUnits && pUnitsLength && *pUnitsLength > 0u) {
        pUnits[0]     = '\0';
        *pUnitsLength = 1u;
    } else {
        if (pUnitsLength) { *pUnitsLength = pUnits ? 0u : 1u; }
        if (pUnits)       { _Analysis_assume_nullterminated_(pUnits); }
    }

    if (pDescription && pDescriptionLength && *pDescriptionLength > 0u) {
        pDescription[0]     = '\0';
        *pDescriptionLength = 1u;
    } else {
        if (pDescriptionLength) { *pDescriptionLength = pDescription ? 0u : 1u; }
        if (pDescription)       { _Analysis_assume_nullterminated_(pDescription); }
    }
}

/* =========================================================================
 * Resource Lifecycle: CreateResource / OpenResource / DestroyResource
 * ========================================================================= */

extern "C" SIZE_T APIENTRY Vc7CalcPrivateResourceSize11(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11DDIARG_CREATERESOURCE *pCreateResource)
{
    (void)hDevice;
    (void)pCreateResource;
    return sizeof(VC7_UMD_RESOURCE);
}

extern "C" VOID APIENTRY Vc7CreateResource11(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11DDIARG_CREATERESOURCE *pCreateResource,
    D3D10DDI_HRESOURCE hResource, D3D10DDI_HRTRESOURCE hRTResource)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!pCreateResource) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }
    CreateResourceCommon(
        dev,
        pCreateResource->pMipInfoList,
        pCreateResource->pInitialDataUP,
        pCreateResource->ResourceDimension,
        pCreateResource->Usage,
        pCreateResource->BindFlags,
        pCreateResource->MapFlags,
        pCreateResource->MiscFlags,
        pCreateResource->Format,
        pCreateResource->MipLevels,
        pCreateResource->ArraySize,
        pCreateResource->SampleDesc.Count,
        pCreateResource->pPrimaryDesc,
        pCreateResource->ByteStride,
        pCreateResource->DecoderBufferType,
        hResource,
        hRTResource);
}

extern "C" SIZE_T APIENTRY Vc7CalcPrivateResourceSize10(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10DDIARG_CREATERESOURCE *pCreateResource)
{
    (void)hDevice;
    (void)pCreateResource;
    return sizeof(VC7_UMD_RESOURCE);
}

extern "C" VOID APIENTRY Vc7CreateResource10(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10DDIARG_CREATERESOURCE *pCreateResource,
    D3D10DDI_HRESOURCE hResource, D3D10DDI_HRTRESOURCE hRTResource)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!pCreateResource) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }
    CreateResourceCommon(
        dev,
        pCreateResource->pMipInfoList,
        pCreateResource->pInitialDataUP,
        pCreateResource->ResourceDimension,
        pCreateResource->Usage,
        pCreateResource->BindFlags,
        pCreateResource->MapFlags,
        pCreateResource->MiscFlags,
        pCreateResource->Format,
        pCreateResource->MipLevels,
        pCreateResource->ArraySize,
        pCreateResource->SampleDesc.Count,
        pCreateResource->pPrimaryDesc,
        0u,
        D3D11_1DDI_VIDEO_DECODER_BUFFER_UNKNOWN,
        hResource,
        hRTResource);
}

extern "C" SIZE_T APIENTRY Vc7CalcPrivateOpenedResourceSize(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10DDIARG_OPENRESOURCE *pOpenResource)
{
    (void)hDevice;
    (void)pOpenResource;
    return sizeof(VC7_UMD_RESOURCE);
}

extern "C" VOID APIENTRY Vc7OpenResource(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10DDIARG_OPENRESOURCE *pOpenResource,
    D3D10DDI_HRESOURCE hResource, D3D10DDI_HRTRESOURCE hRTResource)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_RESOURCE *res = (VC7_UMD_RESOURCE *)hResource.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC || !res ||
        !pOpenResource || pOpenResource->NumAllocations == 0u ||
        !pOpenResource->pOpenAllocationInfo2) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }

    D3DDDI_OPENALLOCATIONINFO2 *oa = &pOpenResource->pOpenAllocationInfo2[0];
    if (!oa->hAllocation) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }

    /* Locate frozen VC7_ALLOC_PRIV (prefer per-allocation private data, fallback resource data) */
    const VOID *rawPriv = NULL;
    UINT rawPrivSize = 0u;
    if (oa->pPrivateDriverData && oa->PrivateDriverDataSize >= VC7_ALLOC_PRIV_V1_SIZE) {
        rawPriv     = oa->pPrivateDriverData;
        rawPrivSize = oa->PrivateDriverDataSize;
    } else if (pOpenResource->pPrivateDriverData &&
               pOpenResource->PrivateDriverDataSize >= VC7_ALLOC_PRIV_V1_SIZE) {
        rawPriv     = pOpenResource->pPrivateDriverData;
        rawPrivSize = pOpenResource->PrivateDriverDataSize;
    } else {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }

    VC7_ALLOC_PRIV priv;
    memset(&priv, 0, sizeof(priv));
    SIZE_T copyBytes = (rawPrivSize < sizeof(priv)) ? rawPrivSize : sizeof(priv);
    memcpy(&priv, rawPriv, copyBytes);
    if (priv.Magic != VC7_ALLOC_PRIV_MAGIC ||
        (priv.Version != VC7_ALLOC_PRIV_VERSION_1 && priv.Version != VC7_ALLOC_PRIV_VERSION_2)) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }

    BOOL isV2 = (priv.Version == VC7_ALLOC_PRIV_VERSION_2 && rawPrivSize >= sizeof(VC7_ALLOC_PRIV));

    memset(res, 0, sizeof(*res));
    res->Magic         = VC7_UMD_RESOURCE_MAGIC;
    res->hRTResource   = hRTResource;
    res->hKMResource   = pOpenResource->hKMResource.handle;
    res->AllocPriv     = priv;
    res->IsShared      = TRUE;
    res->IsOpened      = TRUE;
    res->IsPrimary     = ((priv.Flags & VC7_ALLOC_FLAG_PRIMARY) != 0u) ? TRUE : FALSE;
    res->IsCube        = ((priv.Flags & VC7_ALLOC_FLAG_CUBEMAP) != 0u) ? TRUE : FALSE;
    res->IsLinear      = (priv.Layout == 0u || priv.Layout == 2u ||
                          Vc7UmdIsPlanarYuvFormat(isV2 && priv.DxgiFormat != 0u
                              ? (DXGI_FORMAT)priv.DxgiFormat
                              : Vc7UmdD3dddiToDxgiFormat(priv.Format))) ? TRUE : FALSE;
    res->Usage         = D3D10_DDI_USAGE_DEFAULT;
    res->MiscFlags     = D3D10_DDI_RESOURCE_MISC_SHARED;
    res->VidPnSourceId = priv.VidPnSourceId;

    if (priv.Flags & VC7_ALLOC_FLAG_RENDER_TARGET) { res->BindFlags |= D3D10_DDI_BIND_RENDER_TARGET; }
    if (priv.Flags & VC7_ALLOC_FLAG_DEPTH_STENCIL) { res->BindFlags |= D3D10_DDI_BIND_DEPTH_STENCIL; }
    if (priv.Flags & VC7_ALLOC_FLAG_SHADER_RESOURCE) { res->BindFlags |= D3D10_DDI_BIND_SHADER_RESOURCE; }
    if (res->IsPrimary) { res->BindFlags |= D3D10_DDI_BIND_PRESENT | D3D10_DDI_BIND_RENDER_TARGET; }

    res->Width     = (priv.Width > 0u) ? priv.Width : 1u;
    res->Height    = (priv.Height > 0u) ? priv.Height : 1u;
    res->Depth     = 1u;
    res->MipLevels   = (isV2 && priv.MipLevels > 0u) ? priv.MipLevels : 1u;
    res->ArraySize   = (isV2 && priv.ArraySize > 0u) ? priv.ArraySize : (res->IsCube ? 6u : 1u);
    res->SampleCount = 1u;
    res->Dimension   = res->IsCube ? D3D10DDIRESOURCE_TEXTURECUBE : D3D10DDIRESOURCE_TEXTURE2D;

    if (isV2 && priv.DxgiFormat != 0u) {
        res->DxgiFormat = (DXGI_FORMAT)priv.DxgiFormat;
    } else {
        res->DxgiFormat = Vc7UmdD3dddiToDxgiFormat(priv.Format);
    }

    res->InternalFormat = Vc7UmdDxgiToPixelFormat(res->DxgiFormat, res->BindFlags, &res->BcFormat);
    if (res->InternalFormat == VC7_FMT_UNKNOWN) {
        res->InternalFormat = VC7_FMT_B8G8R8A8_UNORM;
    }

    if (!res->IsLinear) {
        if (!Vc7V3dComputeImageLayout3DMsaa(
                res->Width, res->Height, 1u, res->MipLevels,
                res->ArraySize, res->IsCube ? true : false,
                false, 1u,
                res->InternalFormat, true, &res->Layout)) {
            res->Magic = 0u;
            Vc7UmdSetError(dev, E_INVALIDARG);
            return;
        }
        res->TilingMode = res->Layout.Slices[0].Tiling;
        res->RowPitch   = res->Layout.Slices[0].Stride;
        res->DepthPitch = res->Layout.LayerStrideBytes;
        res->SizeBytes  = (UINT64)res->Layout.TotalBytes;
    } else {
        res->TilingMode = isV2 ? priv.TilingMode : VC7_TILING_RASTER;
        res->RowPitch   = priv.PitchBytes;
        if (Vc7UmdIsPlanarYuvFormat(res->DxgiFormat)) {
            UINT32 defRp = 0u, defP1Off = 0u, defP1Pitch = 0u, defLayerStride = 0u;
            UINT64 defTotal = 0ull;
            Vc7UmdComputePlanarYuvLayout(res->DxgiFormat, res->Width, res->Height, res->ArraySize,
                                         &defRp, &defP1Off, &defP1Pitch, &defLayerStride, &defTotal);
            if (res->RowPitch == 0u) {
                res->RowPitch = defRp;
            }
            res->Plane1OffsetBytes = (isV2 && priv.Plane1OffsetBytes > 0u) ? priv.Plane1OffsetBytes : defP1Off;
            res->Plane1PitchBytes  = (isV2 && priv.Plane1PitchBytes  > 0u) ? priv.Plane1PitchBytes  : defP1Pitch;
            res->DepthPitch        = (isV2 && priv.LayerStrideBytes  > 0u) ? priv.LayerStrideBytes  : defLayerStride;
            res->SizeBytes         = (priv.SizeBytes > 0ull) ? priv.SizeBytes : defTotal;
            if (res->TilingMode == VC7_TILING_SAND128) {
                UINT32 colH = (isV2 && priv.PitchBytes > 0u) ? priv.PitchBytes : AlignUp32(res->Height, 16u);
                UINT32 numCols = (res->DxgiFormat == DXGI_FORMAT_P010)
                    ? ((res->Width + 95u) / 96u)
                    : ((res->Width + 127u) / 128u);
                res->SandCol128StrideRows   = colH;
                res->SandUvCol128StrideRows = colH / 2u;
                res->Plane1OffsetBytes      = (isV2 && priv.Plane1OffsetBytes > 0u)
                    ? priv.Plane1OffsetBytes
                    : AlignUp32(numCols * 128u * colH, 64u);
                res->SandSliceBindBytes     = AlignUp32(res->Plane1OffsetBytes + numCols * 128u * (colH / 2u), 4096u);
                if (isV2 && priv.ModifierCookie != 0ull) {
                    res->IsHevcDpb            = TRUE;
                    res->HevcAllocSlot        = (UINT32)priv.ModifierCookie;
                    res->ShadowUifSingleSlice = TRUE;
                    res->ShadowUifCachedSlice = 0xFFFFFFFFu;
                }
            } else if (isV2 && (UINT32)(priv.ModifierCookie >> 32) == 0x53313238u) {
                res->SandSwapMetaPage4K = (UINT32)(priv.ModifierCookie & 0xFFFFFFFFull);
            }
        } else {
            if (res->DxgiFormat == DXGI_FORMAT_YUY2 && isV2) {
                res->Plane1OffsetBytes = priv.Plane1OffsetBytes;
                res->Plane1PitchBytes  = priv.Plane1PitchBytes;
            }
            res->DepthPitch = (isV2 && priv.LayerStrideBytes > 0u)
                ? priv.LayerStrideBytes
                : (priv.PitchBytes * res->Height);
            res->SizeBytes  = (res->DxgiFormat == DXGI_FORMAT_YUY2)
                ? ((UINT64)res->DepthPitch * (UINT64)res->ArraySize)
                : priv.SizeBytes;
        }
    }

    UINT64 alignedBytes = AlignUp64((priv.SizeBytes > 0ull) ? priv.SizeBytes : res->SizeBytes, 4096ull);
    HRESULT hr = MakeResidentAndMapBo(dev, oa->hAllocation, alignedBytes, (VC7_ALLOC_TIER)priv.Tier, &res->Bo);
    if (FAILED(hr)) {
        /* Unmap/evict partial residency without deallocating caller's runtime opened allocation handle */
        if (res->Bo.Mapped && res->Bo.GpuVa && dev->KTCallbacks.pfnFreeGpuVirtualAddressCb) {
            D3DDDICB_FREEGPUVIRTUALADDRESS fg;
            memset(&fg, 0, sizeof(fg));
            fg.BaseAddress = res->Bo.GpuVa;
            fg.Size        = res->Bo.SizeBytes;
            (void)dev->KTCallbacks.pfnFreeGpuVirtualAddressCb(dev->hRTDevice.handle, &fg);
        }
        if (res->Bo.Resident && res->Bo.hAllocation && dev->KTCallbacks.pfnEvictCb) {
            D3DDDICB_EVICT ev;
            memset(&ev, 0, sizeof(ev));
            ev.NumAllocations = 1;
            ev.AllocationList = &res->Bo.hAllocation;
            (void)dev->KTCallbacks.pfnEvictCb(dev->hRTDevice.handle, &ev);
        }
        memset(&res->Bo, 0, sizeof(res->Bo));
        res->Magic = 0u;
        Vc7UmdSetError(dev, hr);
        return;
    }

    oa->GpuVirtualAddress = res->Bo.GpuVa;
    res->ActiveGpuVa      = res->Bo.GpuVa;
    if ((priv.Flags & (VC7_ALLOC_FLAG_PRIMARY | VC7_ALLOC_FLAG_VIDEO_MPO)) != 0u &&
        priv.PadV1 != 0u) {
        (void)Vc7UmdProbeOrSyncMpoBoSeg(
            dev, res->Bo.GpuVa, priv.Reserved, priv.PadV1, TRUE);
    }
}

extern "C" VOID APIENTRY Vc7DestroyResource(D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hResource)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_RESOURCE *res = (VC7_UMD_RESOURCE *)hResource.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC || !res ||
        res->Magic != VC7_UMD_RESOURCE_MAGIC) {
        return;
    }

    Vc7UmdForgetPendingClear(dev, res);
    Vc7UmdEndPassIfReferencing(dev, res);
    Vc7UmdUntrackArenaRenamed(dev, res);

    for (UINT s = 0u; s < VC7_UMD_MAX_VB_SLOTS; ++s) {
        if (dev->State.VertexBuffers[s] == res) {
            dev->State.VertexBuffers[s] = NULL;
            dev->DirtyFlags |= VC7_DIRTY_VB;
        }
    }
    if (dev->State.IndexBuffer == res) {
        dev->State.IndexBuffer = NULL;
        dev->DirtyFlags |= VC7_DIRTY_IB;
    }
    {
        VC7_UMD_STAGE_BINDINGS *stages[4] = {
            &dev->State.VsStage, &dev->State.PsStage,
            &dev->State.CsStage, &dev->State.GsStage
        };
        for (UINT st = 0u; st < 4u; ++st) {
            for (UINT c = 0u; c < VC7_UMD_MAX_CB_SLOTS; ++c) {
                if (stages[st]->Cb[c] == res) {
                    stages[st]->Cb[c] = NULL;
                    dev->DirtyFlags |= VC7_DIRTY_CB;
                }
            }
        }
    }

    if (res->CbShadow) {
        HeapFree(GetProcessHeap(), 0, res->CbShadow);
        res->CbShadow = NULL;
    }
    if (res->UifShadow || res->InDirtyUifShadowList) {
        Vc7UmdDropUifShadow(dev, res, FALSE);
    }
    if (res->DecoderSysBuf) {
        HeapFree(GetProcessHeap(), 0, res->DecoderSysBuf);
        res->DecoderSysBuf = NULL;
    }

    /* Wait for any genuinely in-flight Node 1 (HEVC) or Node 0 (V3D) GPU work referencing
     * the hRTResource BO. Never call Sleep(1) (~15.6 ms) on non-HEVC or already-retired resources! */
    BOOL needHevcSettle = FALSE;
    if (!dev->DeviceLost) {
        if (res->IsHevcDpb) {
            BOOL hadPendingNode0 = dev->RingInitialized &&
                                   (dev->ActivePass.Active ||
                                    dev->Ring[dev->CurRingSlot].PacketCount > 0u ||
                                    (dev->NextFenceValue > 0ull &&
                                     (!dev->pFenceCpuVa || *(volatile UINT64 *)dev->pFenceCpuVa < dev->NextFenceValue)));
            (void)Vc7UmdFlushCommandStream(dev, TRUE);
            if (hadPendingNode0) {
                needHevcSettle = TRUE;
            }
        }
        if (res->LastHevcFence != 0 && res->LastHevcWriteFence > 0ull) {
            BOOL hevcBusy = (!res->LastHevcFenceCpuVa ||
                             *(volatile UINT64 *)res->LastHevcFenceCpuVa < res->LastHevcWriteFence);
            (void)Vc7UmdWaitHevcFenceCpu(dev, res, 0xFFFFFFFFu);
            if (hevcBusy) {
                needHevcSettle = TRUE;
            }
        }
    }
    if (res->IsHevcDpb) {
        UnlinkHevcDpbResource(dev, res);
    }
    UINT64 waitFence = (res->LastWriteFence > res->LastReadFence)
        ? res->LastWriteFence : res->LastReadFence;
    if (res->BoIsPooled && res->HasOrigBo) {
        Vc7UmdBoReleasePooled(dev, &res->Bo, res->AllocPriv.Flags, waitFence);
        res->Bo          = res->OrigBo;
        waitFence        = res->OrigBoFence;
        res->BoIsPooled  = FALSE;
        res->HasOrigBo   = FALSE;
        res->OrigBoFence = 0ull;
    }
    if (!dev->DeviceLost) {
        UINT64 doneFence = dev->pFenceCpuVa ? *(volatile UINT64 *)dev->pFenceCpuVa : 0ull;
        if (waitFence > doneFence) {
            (void)Vc7UmdWaitFenceValue(dev, waitFence);
        }
        if (needHevcSettle && !dev->DeviceLost) {
            Vc7UmdYieldShortWait(dev);
        }
    }

    DestroyResourceAllocation(dev, res);
    res->Magic = 0u;
}

extern "C" VOID APIENTRY Vc7SetResourceMinLod(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hResource, FLOAT MinLod)
{
    (void)hDevice;
    VC7_UMD_RESOURCE *res = (VC7_UMD_RESOURCE *)hResource.pDrvPrivate;
    if (res && res->Magic == VC7_UMD_RESOURCE_MAGIC) {
        res->MinLod = MinLod;
    }
}

/* =========================================================================
 * ResourceMap / ResourceUnmap & Zero-Syscall DYNAMIC DISCARD Fast Path
 * ========================================================================= */

extern "C" HRESULT Vc7UmdMaintainStagingCacheRange(
    VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res, UINT64 ByteOffset, UINT64 ByteLength)
{
    if (!Dev || !Res || !Dev->Adapter || !Dev->KTCallbacks.pfnEscapeCb) {
        return E_INVALIDARG;
    }
    if (Res->Bo.Tier != Vc7TierCachedReadback || Res->Bo.SizeBytes == 0ull || ByteLength == 0ull) {
        return S_OK;
    }
    if (ByteOffset >= Res->Bo.SizeBytes) {
        return S_OK;
    }
    UINT64 maxLen = Res->Bo.SizeBytes - ByteOffset;
    if (ByteLength > maxLen) {
        ByteLength = maxLen;
    }
    HRESULT hr = LockResourceBo(Dev, &Res->Bo, FALSE);
    if (FAILED(hr) || !Res->Bo.CpuPtr) {
        return FAILED(hr) ? hr : E_FAIL;
    }

    struct {
        UINT32 Magic;
        UINT32 Version;
        UINT32 Op;
        UINT32 Flags;
        UINT64 UserVa;
        UINT64 ByteLength;
    } escPkt;
    C_ASSERT(sizeof(escPkt) == 32);

    escPkt.Magic      = 0x56433745u; /* VC7_ESCAPE_MAGIC */
    escPkt.Version    = 1u;          /* VC7_ESCAPE_VERSION */
    escPkt.Op         = 12u;         /* Vc7EscapeUserCacheMaintain */
    escPkt.Flags      = 0u;
    escPkt.UserVa     = (UINT64)(uintptr_t)((const UINT8 *)Res->Bo.CpuPtr + ByteOffset);
    escPkt.ByteLength = ByteLength;

    D3DDDICB_ESCAPE esc;
    memset(&esc, 0, sizeof(esc));
    esc.hDevice               = Dev->hRTDevice.handle;
    esc.pPrivateDriverData    = &escPkt;
    esc.PrivateDriverDataSize = sizeof(escPkt);
    esc.hContext              = Dev->hContext;

    return Dev->KTCallbacks.pfnEscapeCb(Dev->Adapter->hRTAdapter.handle, &esc);
}

extern "C" HRESULT Vc7UmdMaintainStagingCache(VC7_UMD_DEVICE *Dev, VC7_UMD_RESOURCE *Res)
{
    if (!Res) {
        return E_INVALIDARG;
    }
    return Vc7UmdMaintainStagingCacheRange(Dev, Res, 0ull, Res->Bo.SizeBytes);
}

static void MarkDynamicBufferDirty(VC7_UMD_DEVICE *Dev, const VC7_UMD_RESOURCE *Res)
{
    if (Res->BindFlags & D3D10_DDI_BIND_CONSTANT_BUFFER) {
        Dev->DirtyFlags |= VC7_DIRTY_CB;
    }
    if (Res->BindFlags & D3D10_DDI_BIND_VERTEX_BUFFER) {
        Dev->DirtyFlags |= VC7_DIRTY_VB;
    }
    if (Res->BindFlags & D3D10_DDI_BIND_INDEX_BUFFER) {
        Dev->DirtyFlags |= VC7_DIRTY_IB;
    }
    if ((Res->BindFlags & D3D10_DDI_BIND_SHADER_RESOURCE) != 0u &&
        (Dev->State.VsStage.MaxSrvBoundPlus1 > 0u ||
         Dev->State.PsStage.MaxSrvBoundPlus1 > 0u ||
         Dev->State.GsStage.MaxSrvBoundPlus1 > 0u)) {
        Dev->DirtyFlags |= VC7_DIRTY_SRV;
    }
}

static BOOL IsArenaDynamicBuffer(const VC7_UMD_RESOURCE *Res)
{
    BOOL isBuffer = (Res->Dimension == D3D10DDIRESOURCE_BUFFER ||
                     Res->Dimension == D3D11DDIRESOURCE_BUFFEREX);
    if (!isBuffer || Res->Usage != D3D10_DDI_USAGE_DYNAMIC || Res->SizeBytes == 0ull) {
        return FALSE;
    }
    if ((Res->BindFlags & D3D10_DDI_BIND_CONSTANT_BUFFER) != 0u) {
        return (Res->SizeBytes <= (UINT64)VC7_UMD_DYNAMIC_DISCARD_MAX) ? TRUE : FALSE;
    }
    return (Res->SizeBytes <= (UINT64)VC7_UMD_DYN_ARENA_NON_CB_MAX) ? TRUE : FALSE;
}

static BOOL IsStreamingBoRingBuffer(const VC7_UMD_RESOURCE *Res)
{
    BOOL isBuffer = (Res->Dimension == D3D10DDIRESOURCE_BUFFER ||
                     Res->Dimension == D3D11DDIRESOURCE_BUFFEREX);
    if (!isBuffer || Res->Usage != D3D10_DDI_USAGE_DYNAMIC) {
        return FALSE;
    }
    if ((Res->BindFlags & D3D10_DDI_BIND_CONSTANT_BUFFER) != 0u) {
        return (Res->SizeBytes > (UINT64)VC7_UMD_DYNAMIC_DISCARD_MAX) ? TRUE : FALSE;
    }
    return (Res->SizeBytes > (UINT64)VC7_UMD_DYN_ARENA_NON_CB_MAX) ? TRUE : FALSE;
}

extern "C" VOID APIENTRY Vc7DynamicBufferMapDiscard(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hResource, UINT SubResource,
    D3D10_DDI_MAP MapType, UINT MapFlags, _Out_ D3D10DDI_MAPPED_SUBRESOURCE *pMappedSubResource)
{
    (void)SubResource;
    if (pMappedSubResource) {
        memset(pMappedSubResource, 0, sizeof(*pMappedSubResource));
    }
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_RESOURCE *res = (VC7_UMD_RESOURCE *)hResource.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC || !res ||
        res->Magic != VC7_UMD_RESOURCE_MAGIC || !pMappedSubResource) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }
    if (dev->DeviceLost) {
        Vc7UmdSetError(dev, D3DDDIERR_DEVICEREMOVED);
        return;
    }

    if (res->DecoderSysBuf != NULL) {
        res->MapRefCount++;
        pMappedSubResource->pData      = res->DecoderSysBuf;
        pMappedSubResource->RowPitch   = (UINT)res->SizeBytes;
        pMappedSubResource->DepthPitch = (UINT)res->SizeBytes;
        return;
    }

    /* 1. Zero-syscall, zero-WC-read cached CbShadow + WC Arena path for CBs (<= 64 KB) & small dynamic buffers (<= 16 KB).
     *    Flush any prior dirty CbShadow slice first, then defer the new slice's WC copy until FlushCommandStream
     *    (or the next MapDiscard) so 1,000+ MapNoOverwrite updates in one frame perform only 1 WC memcpy! */
    if (IsArenaDynamicBuffer(res) && dev->RingInitialized) {
        UINT32 sz = (UINT32)res->SizeBytes;
        Vc7UmdFlushRenamedBufferShadow(res);
        if (!res->CbShadow) {
            res->CbShadow = (UINT8 *)HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, sz);
        }
        UINT32 newGpuVa = 0u;
        UINT8 *arenaPtr = Vc7UmdArenaAlloc(dev, sz, 64u, &newGpuVa);
        if (arenaPtr) {
            res->ActiveGpuVa        = (D3DGPU_VIRTUAL_ADDRESS)newGpuVa;
            res->ActiveCpuPtr       = arenaPtr;
            res->ActiveAllocBytes   = sz;
            res->CbShadowValidBytes = sz;
            res->ActiveRingSlot     = dev->CurRingSlot;
            res->ArenaRenamed      = TRUE;
            Vc7UmdTrackArenaRenamed(dev, res, dev->CurRingSlot);
            res->MapWasWrite       = TRUE;
            res->MappedViaCbShadow = FALSE;
            res->ShadowNeedsFlush  = (res->CbShadow != NULL) ? TRUE : FALSE;
            res->MapRefCount++;

            pMappedSubResource->pData      = res->CbShadow ? (VOID *)res->CbShadow : (VOID *)arenaPtr;
            pMappedSubResource->RowPitch   = (UINT)sz;
            pMappedSubResource->DepthPitch = (UINT)sz;

            MarkDynamicBufferDirty(dev, res);
            return;
        }
    }

    /* 2. Zero-copy persistent 16-slot BO ring for > 16 KB streaming DYNAMIC VB/IBs (ANGLE, Dolphin & Skia GaneshGL):
     *    Eliminates cross-frame MapNoOverwrite WC memcpy stalls completely! */
    if (IsStreamingBoRingBuffer(res) && dev->RingInitialized) {
        BOOL doNotWait = ((MapFlags & D3D10_DDI_MAP_FLAG_DONOTWAIT) != 0u);
        D3DGPU_VIRTUAL_ADDRESS prevGpuVa = res->ActiveGpuVa;
        Vc7UmdUntrackArenaRenamed(dev, res);
        res->ArenaRenamed      = FALSE;
        res->MappedViaCbShadow = FALSE;

        UINT64 busyFence = (res->LastWriteFence > res->LastReadFence)
            ? res->LastWriteFence : res->LastReadFence;
        UINT64 doneFence = dev->pFenceCpuVa ? *(volatile UINT64 *)dev->pFenceCpuVa : 0ull;

        if (busyFence > 0ull && doneFence < busyFence) {
            if (res->DynBoCount == 0u) {
                res->DynBoRing[0]  = res->Bo;
                res->DynBoFence[0] = busyFence;
                res->DynBoCount    = 1u;
                res->DynBoCurIdx   = 0u;
            } else {
                res->DynBoRing[res->DynBoCurIdx]  = res->Bo;
                res->DynBoFence[res->DynBoCurIdx] = busyFence;
            }

            INT32 freeSlot = -1;
            for (UINT32 step = 1u; step < res->DynBoCount; ++step) {
                UINT32 cand = (res->DynBoCurIdx + step) % res->DynBoCount;
                if (res->DynBoFence[cand] <= doneFence) {
                    freeSlot = (INT32)cand;
                    break;
                }
            }

            if (freeSlot < 0 && res->DynBoCount < VC7_UMD_DYN_BO_RING) {
                UINT32 newIdx = res->DynBoCount;
                UINT64 alignedBytes = AlignUp64(res->SizeBytes, 4096ull);
                BOOL gotSlotBo = doNotWait
                    ? Vc7UmdBoPoolAcquireNonBlocking(
                          dev, alignedBytes, res->Bo.Tier, res->AllocPriv.Flags, TRUE, &res->DynBoRing[newIdx])
                    : SUCCEEDED(Vc7UmdBoCreate(
                          dev, alignedBytes, res->Bo.Tier, res->AllocPriv.Flags, TRUE, FALSE, &res->DynBoRing[newIdx]));
                if (gotSlotBo) {
                    res->DynBoFence[newIdx] = 0ull;
                    res->DynBoCount++;
                    freeSlot = (INT32)newIdx;
                }
            }

            if (freeSlot < 0) {
                /* All 4 ring BOs are in flight: pick the oldest fence and retire it */
                UINT32 oldest = 0u;
                for (UINT32 s = 1u; s < res->DynBoCount; ++s) {
                    if (res->DynBoFence[s] < res->DynBoFence[oldest]) {
                        oldest = s;
                    }
                }
                UINT64 waitF = res->DynBoFence[oldest];
                if (waitF > dev->NextFenceValue &&
                    (dev->ActivePass.Active || dev->Ring[dev->CurRingSlot].PacketCount > 0u)) {
                    (void)Vc7UmdFlushCommandStream(dev, FALSE);
                }
                doneFence = dev->pFenceCpuVa ? *(volatile UINT64 *)dev->pFenceCpuVa : 0ull;
                if (doneFence < waitF) {
                    if (doNotWait) {
                        Vc7UmdSetError(dev, DXGI_DDI_ERR_WASSTILLDRAWING);
                        return;
                    }
                    HRESULT hrWait = Vc7UmdWaitFenceValue(dev, waitF);
                    if (FAILED(hrWait)) {
                        Vc7UmdSetError(dev, hrWait);
                        return;
                    }
                }
                freeSlot = (INT32)oldest;
            }

            res->DynBoCurIdx    = (UINT32)freeSlot;
            res->Bo             = res->DynBoRing[res->DynBoCurIdx];
            res->LastReadFence  = 0ull;
            res->LastWriteFence = 0ull;
        }

        if (!res->Bo.Locked || !res->Bo.CpuPtr) {
            HRESULT hrLk = LockResourceBo(dev, &res->Bo, doNotWait);
            if (FAILED(hrLk)) {
                Vc7UmdSetError(dev, hrLk);
                return;
            }
        }
        res->KeepBoLocked  = TRUE;
        res->ActiveGpuVa   = res->Bo.GpuVa;
        res->ActiveCpuPtr  = res->Bo.CpuPtr;
        res->MapWasWrite   = TRUE;
        res->MapRefCount++;

        pMappedSubResource->pData      = res->Bo.CpuPtr;
        pMappedSubResource->RowPitch   = (UINT)res->SizeBytes;
        pMappedSubResource->DepthPitch = (UINT)res->SizeBytes;
        if (res->ActiveGpuVa != prevGpuVa) {
            MarkDynamicBufferDirty(dev, res);
        }
        return;
    }

    /* Fallback for oversized dynamic constant buffers (> 64 KB) or dynamic textures */
    Vc7ResourceMap(hDevice, hResource, SubResource, MapType, MapFlags, pMappedSubResource);
}

extern "C" VOID APIENTRY Vc7DynamicBufferMapNoOverwrite(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hResource, UINT SubResource,
    D3D10_DDI_MAP MapType, UINT MapFlags, _Out_ D3D10DDI_MAPPED_SUBRESOURCE *pMappedSubResource)
{
    if (pMappedSubResource) {
        memset(pMappedSubResource, 0, sizeof(*pMappedSubResource));
    }
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_RESOURCE *res = (VC7_UMD_RESOURCE *)hResource.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC || !res ||
        res->Magic != VC7_UMD_RESOURCE_MAGIC || !pMappedSubResource) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }
    if (dev->DeviceLost) {
        Vc7UmdSetError(dev, D3DDDIERR_DEVICEREMOVED);
        return;
    }

    if (res->DecoderSysBuf != NULL) {
        res->MapRefCount++;
        pMappedSubResource->pData      = res->DecoderSysBuf;
        pMappedSubResource->RowPitch   = (UINT)res->SizeBytes;
        pMappedSubResource->DepthPitch = (UINT)res->SizeBytes;
        return;
    }

    /* O(1) zero-copy, zero-syscall direct return for > 16 KB streaming DYNAMIC VB/IBs across frames */
    if (IsStreamingBoRingBuffer(res)) {
        if (!res->Bo.Locked || !res->Bo.CpuPtr) {
            HRESULT hrLk = LockResourceBo(dev, &res->Bo, ((MapFlags & D3D10_DDI_MAP_FLAG_DONOTWAIT) != 0u));
            if (FAILED(hrLk)) {
                Vc7UmdSetError(dev, hrLk);
                return;
            }
        }
        res->KeepBoLocked      = TRUE;
        res->MappedViaCbShadow = FALSE;
        res->ActiveGpuVa       = res->Bo.GpuVa;
        res->ActiveCpuPtr      = res->Bo.CpuPtr;
        res->MapWasWrite       = TRUE;
        res->MapRefCount++;
        pMappedSubResource->pData      = res->Bo.CpuPtr;
        pMappedSubResource->RowPitch   = (UINT)res->SizeBytes;
        pMappedSubResource->DepthPitch = (UINT)res->SizeBytes;
        return;
    }

    if (res->ArenaRenamed && res->ActiveCpuPtr && IsArenaDynamicBuffer(res) && dev->RingInitialized) {
        UINT32 sz = (UINT32)res->SizeBytes;
        if (!res->CbShadow) {
            res->CbShadow = (UINT8 *)HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, sz);
        }
        if (res->ActiveRingSlot == dev->CurRingSlot) {
            if (res->ActiveAllocBytes == sz) {
                res->CbShadowValidBytes = sz;
                res->MapWasWrite        = TRUE;
                res->MappedViaCbShadow  = FALSE;
                res->ShadowNeedsFlush   = (res->CbShadow != NULL) ? TRUE : FALSE;
                res->MapRefCount++;
                pMappedSubResource->pData      = res->CbShadow ? (VOID *)res->CbShadow : res->ActiveCpuPtr;
                pMappedSubResource->RowPitch   = (UINT)sz;
                pMappedSubResource->DepthPitch = (UINT)sz;
                return;
            }
            Vc7UmdFlushRenamedBufferShadow(res);
        }

        /* Crossed a flush boundary (or grew from partial box slice): allocate full sz slice */
        UINT32 newGpuVa = 0u;
        UINT8 *arenaPtr = Vc7UmdArenaAlloc(dev, sz, 64u, &newGpuVa);
        if (arenaPtr) {
            if (!res->CbShadow) {
                memset(arenaPtr, 0, sz);
            }
            res->ActiveGpuVa        = (D3DGPU_VIRTUAL_ADDRESS)newGpuVa;
            res->ActiveCpuPtr       = arenaPtr;
            res->ActiveAllocBytes   = sz;
            res->CbShadowValidBytes = sz;
            res->ActiveRingSlot     = dev->CurRingSlot;
            res->ArenaRenamed      = TRUE;
            Vc7UmdTrackArenaRenamed(dev, res, dev->CurRingSlot);
            res->MapWasWrite       = TRUE;
            res->MappedViaCbShadow = FALSE;
            res->ShadowNeedsFlush  = (res->CbShadow != NULL) ? TRUE : FALSE;
            res->MapRefCount++;
            pMappedSubResource->pData      = res->CbShadow ? (VOID *)res->CbShadow : (VOID *)arenaPtr;
            pMappedSubResource->RowPitch   = (UINT)sz;
            pMappedSubResource->DepthPitch = (UINT)sz;
            MarkDynamicBufferDirty(dev, res);
            return;
        }
    }

    Vc7ResourceMap(hDevice, hResource, SubResource, MapType, MapFlags, pMappedSubResource);
}

extern "C" VOID APIENTRY Vc7DynamicBufferUnmap(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hResource, UINT SubResource)
{
    (void)SubResource;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_RESOURCE *res = (VC7_UMD_RESOURCE *)hResource.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC || !res ||
        res->Magic != VC7_UMD_RESOURCE_MAGIC) {
        return;
    }

    if (res->DecoderSysBuf != NULL) {
        if (res->MapRefCount > 0u) {
            res->MapRefCount--;
        }
        return;
    }

    if (res->ArenaRenamed) {
        if (res->MappedViaCbShadow && res->CbShadow && res->ActiveCpuPtr && res->SizeBytes > 0ull) {
            memcpy(res->ActiveCpuPtr, res->CbShadow, (size_t)res->SizeBytes);
            res->MappedViaCbShadow = FALSE;
            res->ShadowNeedsFlush  = FALSE;
        }
        /* Vc7UmdFlushCommandStream drains CbShadow -> WC Arena and issues a single __dmb(OSHST) before submit */
        if (res->MapRefCount > 0u) {
            res->MapRefCount--;
        }
        return;
    }

    if (res->KeepBoLocked) {
        if (res->MapRefCount > 0u) {
            res->MapRefCount--;
        }
        return;
    }

    Vc7ResourceUnmap(hDevice, hResource, SubResource);
}

extern "C" VOID APIENTRY Vc7ResourceMap(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hResource, UINT SubResource,
    D3D10_DDI_MAP MapType, UINT MapFlags, _Out_ D3D10DDI_MAPPED_SUBRESOURCE *pMappedSubResource)
{
    if (pMappedSubResource) {
        memset(pMappedSubResource, 0, sizeof(*pMappedSubResource));
    }
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_RESOURCE *res = (VC7_UMD_RESOURCE *)hResource.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC || !res ||
        res->Magic != VC7_UMD_RESOURCE_MAGIC || !pMappedSubResource) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }
    if (dev->DeviceLost) {
        Vc7UmdSetError(dev, D3DDDIERR_DEVICEREMOVED);
        return;
    }

    if (res->DecoderSysBuf != NULL) {
        res->MapRefCount++;
        pMappedSubResource->pData      = res->DecoderSysBuf;
        pMappedSubResource->RowPitch   = (UINT)res->SizeBytes;
        pMappedSubResource->DepthPitch = (UINT)res->SizeBytes;
        return;
    }

    /* Route eligible DYNAMIC DISCARD / NOOVERWRITE buffers directly through zero-syscall arena or streaming BO ring path */
    BOOL isBuffer = (res->Dimension == D3D10DDIRESOURCE_BUFFER ||
                     res->Dimension == D3D11DDIRESOURCE_BUFFEREX);
    UINT32 totalMips   = (res->MipLevels > 0u) ? res->MipLevels : 1u;
    UINT32 totalLayers = isBuffer ? 1u
                       : (res->Dimension == D3D10DDIRESOURCE_TEXTURE3D) ? 1u
                       : ((res->ArraySize > 0u) ? res->ArraySize : 1u);
    if (SubResource >= (isBuffer ? 1u : (totalMips * totalLayers))) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }
    if ((IsArenaDynamicBuffer(res) || IsStreamingBoRingBuffer(res)) && dev->RingInitialized) {
        if (MapType == D3D10_DDI_MAP_WRITE_DISCARD) {
            Vc7DynamicBufferMapDiscard(hDevice, hResource, SubResource, MapType, MapFlags, pMappedSubResource);
            return;
        }
        if (MapType == D3D10_DDI_MAP_WRITE_NOOVERWRITE && (res->ArenaRenamed || IsStreamingBoRingBuffer(res))) {
            Vc7DynamicBufferMapNoOverwrite(hDevice, hResource, SubResource, MapType, MapFlags, pMappedSubResource);
            return;
        }
    }

    /* Ensure any deferred clears or active TBDR pass touching this resource are emitted first */
    if (MapType == D3D10_DDI_MAP_WRITE_DISCARD && !isBuffer) {
        res->PendingColorClear = FALSE;
        Vc7UmdForgetPendingClear(dev, res);
    } else {
        Vc7UmdMaterializePendingClear(dev, res);
    }
    if (res->RuntimeSand128Active) {
        if (MapType == D3D10_DDI_MAP_WRITE_DISCARD) {
            Vc7UmdClearSandRuntimeTag(dev, res);
        } else {
            (void)Vc7UmdMaterializeDeferredSandLinear(dev, res);
        }
    }
    if (res->LinearBoStaleFromUif) {
        if (MapType == D3D10_DDI_MAP_WRITE_DISCARD) {
            res->LinearBoStaleFromUif = FALSE;
        } else {
            (void)Vc7UmdSyncStaleLinearYuvFromUif(dev, res);
        }
    }
    if (res->UifShadow) {
        Vc7UmdDropUifShadow(dev, res, (MapType != D3D10_DDI_MAP_WRITE_DISCARD));
        if (MapType == D3D10_DDI_MAP_WRITE_DISCARD) {
            res->GpuModifiedUif = FALSE;
        }
        res->HasUnshadowedCpuData = TRUE;
    }
    Vc7UmdEndPassIfReferencing(dev, res);
    BOOL doNotWait = ((MapFlags & D3D10_DDI_MAP_FLAG_DONOTWAIT) != 0u);
    if (MapType == D3D10_DDI_MAP_WRITE_DISCARD && !isBuffer &&
        totalMips == 1u && totalLayers == 1u && res->Dimension != D3D10DDIRESOURCE_TEXTURE3D &&
        res->MapRefCount == 0u) {
        UINT64 busyFence = (res->LastWriteFence > res->LastReadFence)
            ? res->LastWriteFence : res->LastReadFence;
        if (busyFence > 0ull &&
            (!dev->pFenceCpuVa || *(volatile UINT64 *)dev->pFenceCpuVa < busyFence)) {
            (void)Vc7UmdRotateResourceBoEx(dev, res, busyFence, TRUE, doNotWait);
        }
    }

    /* Wait for in-flight GPU writes (or reads on non-NOOVERWRITE writes) */
    UINT64 syncFence = 0ull;
    if (MapType == D3D10_DDI_MAP_READ || MapType == D3D10_DDI_MAP_READWRITE) {
        syncFence = res->LastWriteFence;
    } else if (MapType != D3D10_DDI_MAP_WRITE_NOOVERWRITE) {
        syncFence = (res->LastWriteFence > res->LastReadFence)
            ? res->LastWriteFence : res->LastReadFence;
    }

    if (syncFence > 0ull) {
        BOOL completed = (dev->pFenceCpuVa && *(volatile UINT64 *)dev->pFenceCpuVa >= syncFence);
        if (!completed) {
            if (syncFence > dev->NextFenceValue &&
                (dev->ActivePass.Active || dev->Ring[dev->CurRingSlot].PacketCount > 0u)) {
                (void)Vc7UmdFlushCommandStream(dev, FALSE);
            }
            completed = (dev->pFenceCpuVa && *(volatile UINT64 *)dev->pFenceCpuVa >= syncFence);
            if (!completed) {
                if (doNotWait) {
                    Vc7UmdSetError(dev, DXGI_DDI_ERR_WASSTILLDRAWING);
                    return;
                }
                HRESULT hrWait = Vc7UmdWaitFenceValueEx(
                    dev, syncFence, (MapType == D3D10_DDI_MAP_READ || MapType == D3D10_DDI_MAP_READWRITE));
                if (FAILED(hrWait)) {
                    Vc7UmdSetError(dev, hrWait);
                    return;
                }
            }
        }
    }

    HRESULT hr = LockResourceBo(dev, &res->Bo, doNotWait);
    if (FAILED(hr)) {
        Vc7UmdSetError(dev, hr);
        return;
    }

    if (res->Bo.Tier == Vc7TierCachedReadback && res->GpuWroteNeedsCacheInval) {
        const LONGLONG tCache0 = dev->TraceEnabled ? Vc7UmdTraceQpcNow() : 0LL;
        if (SUCCEEDED(Vc7UmdMaintainStagingCache(dev, res))) {
            res->GpuWroteNeedsCacheInval = FALSE;
        }
        if (dev->TraceEnabled) {
            Vc7UmdTraceAddReadbackWaitTicks(dev, Vc7UmdTraceQpcNow() - tCache0);
        }
    }

    /* Reset arena renaming if falling back to backing BO */
    Vc7UmdUntrackArenaRenamed(dev, res);
    res->ArenaRenamed     = FALSE;
    res->ActiveAllocBytes = 0u;
    res->ActiveGpuVa      = res->Bo.GpuVa;
    res->ActiveCpuPtr     = res->Bo.CpuPtr;
    if (!res->IsPrimary && !res->IsShared &&
        (res->Usage == D3D10_DDI_USAGE_STAGING ||
         (res->Usage == D3D10_DDI_USAGE_DYNAMIC && res->IsLinear)) &&
        res->Bo.SizeBytes <= (16ull * 1024ull * 1024ull)) {
        res->KeepBoLocked = TRUE;
    }
    res->MapRefCount++;
    res->MapWasWrite     = (MapType != D3D10_DDI_MAP_READ);
    res->MapWasReadWrite = (MapType == D3D10_DDI_MAP_READWRITE);
    if (res->MapWasWrite && res->Bo.Tier == Vc7TierCachedReadback) {
        if (!res->CpuCacheDirty) {
            res->CpuCacheDirty    = TRUE;
            res->DirtySubresource = SubResource;
        } else if (res->DirtySubresource != SubResource) {
            res->DirtySubresource = 0xFFFFFFFFu;
        }
    }
    if (res->MapWasWrite && isBuffer) {
        res->CbShadowValidBytes = (UINT32)res->SizeBytes;
        MarkDynamicBufferDirty(dev, res);
    }

    if (isBuffer) {
        pMappedSubResource->pData      = res->Bo.CpuPtr;
        pMappedSubResource->RowPitch   = (UINT)res->SizeBytes;
        pMappedSubResource->DepthPitch = (UINT)res->SizeBytes;
    } else {
        UINT32 mips  = (res->MipLevels > 0u) ? res->MipLevels : 1u;
        UINT32 mip   = SubResource % mips;
        UINT32 layer = SubResource / mips;
        if (res->IsLinear) {
            UINT64 subOff = 0ull;
            UINT32 rowPitch = 0u, depthPitch = 0u;
            ComputeLinearSubresourceInfo(res, mip, layer, &subOff, &rowPitch, &depthPitch, NULL);
            pMappedSubResource->pData      = (UINT8 *)res->Bo.CpuPtr + subOff;
            pMappedSubResource->RowPitch   = rowPitch;
            pMappedSubResource->DepthPitch = depthPitch;
        } else {
            UINT32 off = res->Layout.Slices[mip].Offset + layer * res->Layout.LayerStrideBytes;
            pMappedSubResource->pData      = (UINT8 *)res->Bo.CpuPtr + off;
            pMappedSubResource->RowPitch   = res->Layout.Slices[mip].Stride;
            pMappedSubResource->DepthPitch = res->Layout.LayerStrideBytes;
        }
    }

    if (res->MapWasWrite && res->IsLinear) {
        res->ShadowUifDirty = TRUE;
        dev->DirtyFlags    |= VC7_DIRTY_SRV;
    }
}

extern "C" VOID APIENTRY Vc7ResourceUnmap(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hResource, UINT SubResource)
{
    (void)SubResource;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_RESOURCE *res = (VC7_UMD_RESOURCE *)hResource.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC || !res ||
        res->Magic != VC7_UMD_RESOURCE_MAGIC) {
        return;
    }

    if (res->DecoderSysBuf != NULL) {
        if (res->MapRefCount > 0u) {
            res->MapRefCount--;
        }
        return;
    }

    if (res->ArenaRenamed) {
        Vc7UmdFlushRenamedBufferShadow(res);
        if (res->MappedViaCbShadow && res->CbShadow && res->ActiveCpuPtr && res->SizeBytes > 0ull) {
            memcpy(res->ActiveCpuPtr, res->CbShadow, (size_t)res->SizeBytes);
            res->MappedViaCbShadow = FALSE;
        }
        ResourceWcBarrier();
        if (res->MapRefCount > 0u) {
            res->MapRefCount--;
        }
        return;
    }

    if (res->MapWasWrite) {
        ResourceWcBarrier();
        if (res->DxgiFormat == DXGI_FORMAT_YUY2 && res->Plane1OffsetBytes > 0u) {
            res->Yuy2ScanoutDirty = TRUE;
        }
        /* Off-DPC PASSIVE_LEVEL cache clean for write-only Tier-3 staging upload buffers
         * (e.g. Chrome VP9/AV1/H.264). For MAP_READWRITE staging textures (e.g. Dolphin EFB
         * readbacks), leave CpuCacheDirty set so clean only runs lazily if GPU DMA ever reads it. */
        if (res->MapRefCount == 1u &&
            !res->MapWasReadWrite &&
            res->Bo.Tier == Vc7TierCachedReadback &&
            res->CpuCacheDirty &&
            res->Bo.CpuPtr != NULL) {
            UINT64 cleanOff = 0ull;
            UINT64 cleanLen = res->Bo.SizeBytes;
            if (res->DirtySubresource != 0xFFFFFFFFu &&
                res->Dimension != D3D10DDIRESOURCE_BUFFER &&
                res->Dimension != D3D11DDIRESOURCE_BUFFEREX &&
                res->IsLinear &&
                res->MipLevels <= 1u &&
                res->ArraySize > 1u &&
                res->DepthPitch > 0u) {
                UINT64 sliceOff = (UINT64)res->DirtySubresource * (UINT64)res->DepthPitch;
                if (sliceOff < res->Bo.SizeBytes) {
                    cleanOff = sliceOff;
                    cleanLen = res->DepthPitch;
                }
            }
            if (SUCCEEDED(Vc7UmdMaintainStagingCacheRange(dev, res, cleanOff, cleanLen))) {
                res->CpuCacheDirty    = FALSE;
                res->DirtySubresource = 0xFFFFFFFFu;
            }
        }
    }
    if (res->MapRefCount > 0u) {
        res->MapRefCount--;
    }
    if (res->MapRefCount == 0u && res->Bo.Locked && !res->KeepBoLocked) {
        UnlockResourceBo(dev, &res->Bo);
        res->ActiveCpuPtr = NULL;
    }
}

extern "C" BOOL APIENTRY Vc7ResourceIsStagingBusy(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hResource)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_RESOURCE *res = (VC7_UMD_RESOURCE *)hResource.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC || !res ||
        res->Magic != VC7_UMD_RESOURCE_MAGIC) {
        return FALSE;
    }
    if (res->LastWriteFence == 0ull) {
        return FALSE;
    }
    if (dev->pFenceCpuVa && *(volatile UINT64 *)dev->pFenceCpuVa >= res->LastWriteFence) {
        return FALSE;
    }
    return TRUE;
}

/* =========================================================================
 * ShaderResourceView (SRV) DDIs
 * ========================================================================= */

extern "C" SIZE_T APIENTRY Vc7CalcPrivateShaderResourceViewSize20(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3DWDDM2_0DDIARG_CREATESHADERRESOURCEVIEW *pCreate)
{
    (void)hDevice; (void)pCreate;
    return sizeof(VC7_UMD_SRV);
}

extern "C" VOID APIENTRY Vc7CreateShaderResourceView20(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3DWDDM2_0DDIARG_CREATESHADERRESOURCEVIEW *pCreate,
    D3D10DDI_HSHADERRESOURCEVIEW hView, D3D10DDI_HRTSHADERRESOURCEVIEW hRTView)
{
    (void)hRTView;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!pCreate) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }
    UINT baseMip = 0u, mips = 1u, firstSlice = 0u, slices = 1u, firstElem = 0u, numElems = 0u, bufFlags = 0u;
    switch (pCreate->ResourceDimension) {
    case D3D10DDIRESOURCE_BUFFER:
        firstElem = pCreate->Buffer.FirstElement;
        numElems  = pCreate->Buffer.NumElements;
        break;
    case D3D11DDIRESOURCE_BUFFEREX:
        firstElem = pCreate->BufferEx.FirstElement;
        numElems  = pCreate->BufferEx.NumElements;
        bufFlags  = pCreate->BufferEx.Flags;
        break;
    case D3D10DDIRESOURCE_TEXTURE1D:
        baseMip    = pCreate->Tex1D.MostDetailedMip;
        mips       = pCreate->Tex1D.MipLevels;
        firstSlice = pCreate->Tex1D.FirstArraySlice;
        slices     = pCreate->Tex1D.ArraySize;
        break;
    case D3D10DDIRESOURCE_TEXTURE2D:
        baseMip    = pCreate->Tex2D.MostDetailedMip;
        mips       = pCreate->Tex2D.MipLevels;
        firstSlice = pCreate->Tex2D.FirstArraySlice;
        slices     = pCreate->Tex2D.ArraySize;
        break;
    case D3D10DDIRESOURCE_TEXTURE3D:
        baseMip = pCreate->Tex3D.MostDetailedMip;
        mips    = pCreate->Tex3D.MipLevels;
        break;
    case D3D10DDIRESOURCE_TEXTURECUBE:
        baseMip    = pCreate->TexCube.MostDetailedMip;
        mips       = pCreate->TexCube.MipLevels;
        firstSlice = pCreate->TexCube.First2DArrayFace;
        slices     = (pCreate->TexCube.NumCubes > 0u) ? (pCreate->TexCube.NumCubes * 6u) : 6u;
        break;
    default:
        break;
    }
    CreateSrvCommon(dev, pCreate->hDrvResource, pCreate->Format, pCreate->ResourceDimension,
                    baseMip, mips, firstSlice, slices, firstElem, numElems, bufFlags, hView);
}

extern "C" SIZE_T APIENTRY Vc7CalcPrivateShaderResourceViewSize11(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11DDIARG_CREATESHADERRESOURCEVIEW *pCreate)
{
    (void)hDevice; (void)pCreate;
    return sizeof(VC7_UMD_SRV);
}

extern "C" VOID APIENTRY Vc7CreateShaderResourceView11(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11DDIARG_CREATESHADERRESOURCEVIEW *pCreate,
    D3D10DDI_HSHADERRESOURCEVIEW hView, D3D10DDI_HRTSHADERRESOURCEVIEW hRTView)
{
    (void)hRTView;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!pCreate) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }
    UINT baseMip = 0u, mips = 1u, firstSlice = 0u, slices = 1u, firstElem = 0u, numElems = 0u, bufFlags = 0u;
    switch (pCreate->ResourceDimension) {
    case D3D10DDIRESOURCE_BUFFER:
        firstElem = pCreate->Buffer.FirstElement;
        numElems  = pCreate->Buffer.NumElements;
        break;
    case D3D11DDIRESOURCE_BUFFEREX:
        firstElem = pCreate->BufferEx.FirstElement;
        numElems  = pCreate->BufferEx.NumElements;
        bufFlags  = pCreate->BufferEx.Flags;
        break;
    case D3D10DDIRESOURCE_TEXTURE1D:
        baseMip    = pCreate->Tex1D.MostDetailedMip;
        mips       = pCreate->Tex1D.MipLevels;
        firstSlice = pCreate->Tex1D.FirstArraySlice;
        slices     = pCreate->Tex1D.ArraySize;
        break;
    case D3D10DDIRESOURCE_TEXTURE2D:
        baseMip    = pCreate->Tex2D.MostDetailedMip;
        mips       = pCreate->Tex2D.MipLevels;
        firstSlice = pCreate->Tex2D.FirstArraySlice;
        slices     = pCreate->Tex2D.ArraySize;
        break;
    case D3D10DDIRESOURCE_TEXTURE3D:
        baseMip = pCreate->Tex3D.MostDetailedMip;
        mips    = pCreate->Tex3D.MipLevels;
        break;
    case D3D10DDIRESOURCE_TEXTURECUBE:
        baseMip    = pCreate->TexCube.MostDetailedMip;
        mips       = pCreate->TexCube.MipLevels;
        firstSlice = pCreate->TexCube.First2DArrayFace;
        slices     = (pCreate->TexCube.NumCubes > 0u) ? (pCreate->TexCube.NumCubes * 6u) : 6u;
        break;
    default:
        break;
    }
    CreateSrvCommon(dev, pCreate->hDrvResource, pCreate->Format, pCreate->ResourceDimension,
                    baseMip, mips, firstSlice, slices, firstElem, numElems, bufFlags, hView);
}

extern "C" SIZE_T APIENTRY Vc7CalcPrivateShaderResourceViewSize10_1(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10_1DDIARG_CREATESHADERRESOURCEVIEW *pCreate)
{
    (void)hDevice; (void)pCreate;
    return sizeof(VC7_UMD_SRV);
}

extern "C" VOID APIENTRY Vc7CreateShaderResourceView10_1(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10_1DDIARG_CREATESHADERRESOURCEVIEW *pCreate,
    D3D10DDI_HSHADERRESOURCEVIEW hView, D3D10DDI_HRTSHADERRESOURCEVIEW hRTView)
{
    (void)hRTView;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!pCreate) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }
    UINT baseMip = 0u, mips = 1u, firstSlice = 0u, slices = 1u, firstElem = 0u, numElems = 0u;
    switch (pCreate->ResourceDimension) {
    case D3D10DDIRESOURCE_BUFFER:
        firstElem = pCreate->Buffer.FirstElement;
        numElems  = pCreate->Buffer.NumElements;
        break;
    case D3D10DDIRESOURCE_TEXTURE1D:
        baseMip    = pCreate->Tex1D.MostDetailedMip;
        mips       = pCreate->Tex1D.MipLevels;
        firstSlice = pCreate->Tex1D.FirstArraySlice;
        slices     = pCreate->Tex1D.ArraySize;
        break;
    case D3D10DDIRESOURCE_TEXTURE2D:
        baseMip    = pCreate->Tex2D.MostDetailedMip;
        mips       = pCreate->Tex2D.MipLevels;
        firstSlice = pCreate->Tex2D.FirstArraySlice;
        slices     = pCreate->Tex2D.ArraySize;
        break;
    case D3D10DDIRESOURCE_TEXTURE3D:
        baseMip = pCreate->Tex3D.MostDetailedMip;
        mips    = pCreate->Tex3D.MipLevels;
        break;
    case D3D10DDIRESOURCE_TEXTURECUBE:
        baseMip    = pCreate->TexCube.MostDetailedMip;
        mips       = pCreate->TexCube.MipLevels;
        firstSlice = pCreate->TexCube.First2DArrayFace;
        slices     = (pCreate->TexCube.NumCubes > 0u) ? (pCreate->TexCube.NumCubes * 6u) : 6u;
        break;
    default:
        break;
    }
    CreateSrvCommon(dev, pCreate->hDrvResource, pCreate->Format, pCreate->ResourceDimension,
                    baseMip, mips, firstSlice, slices, firstElem, numElems, 0u, hView);
}

extern "C" SIZE_T APIENTRY Vc7CalcPrivateShaderResourceViewSize10(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10DDIARG_CREATESHADERRESOURCEVIEW *pCreate)
{
    (void)hDevice; (void)pCreate;
    return sizeof(VC7_UMD_SRV);
}

extern "C" VOID APIENTRY Vc7CreateShaderResourceView10(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10DDIARG_CREATESHADERRESOURCEVIEW *pCreate,
    D3D10DDI_HSHADERRESOURCEVIEW hView, D3D10DDI_HRTSHADERRESOURCEVIEW hRTView)
{
    (void)hRTView;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!pCreate) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }
    UINT baseMip = 0u, mips = 1u, firstSlice = 0u, slices = 1u, firstElem = 0u, numElems = 0u;
    switch (pCreate->ResourceDimension) {
    case D3D10DDIRESOURCE_BUFFER:
        firstElem = pCreate->Buffer.FirstElement;
        numElems  = pCreate->Buffer.NumElements;
        break;
    case D3D10DDIRESOURCE_TEXTURE1D:
        baseMip    = pCreate->Tex1D.MostDetailedMip;
        mips       = pCreate->Tex1D.MipLevels;
        firstSlice = pCreate->Tex1D.FirstArraySlice;
        slices     = pCreate->Tex1D.ArraySize;
        break;
    case D3D10DDIRESOURCE_TEXTURE2D:
        baseMip    = pCreate->Tex2D.MostDetailedMip;
        mips       = pCreate->Tex2D.MipLevels;
        firstSlice = pCreate->Tex2D.FirstArraySlice;
        slices     = pCreate->Tex2D.ArraySize;
        break;
    case D3D10DDIRESOURCE_TEXTURE3D:
        baseMip = pCreate->Tex3D.MostDetailedMip;
        mips    = pCreate->Tex3D.MipLevels;
        break;
    case D3D10DDIRESOURCE_TEXTURECUBE:
        baseMip = pCreate->TexCube.MostDetailedMip;
        mips    = pCreate->TexCube.MipLevels;
        slices  = 6u;
        break;
    default:
        break;
    }
    CreateSrvCommon(dev, pCreate->hDrvResource, pCreate->Format, pCreate->ResourceDimension,
                    baseMip, mips, firstSlice, slices, firstElem, numElems, 0u, hView);
}

extern "C" VOID APIENTRY Vc7DestroyShaderResourceView(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HSHADERRESOURCEVIEW hView)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_SRV *srv = (VC7_UMD_SRV *)hView.pDrvPrivate;
    if (srv) {
        if (dev && dev->Magic == VC7_UMD_DEVICE_MAGIC) {
            VC7_UMD_STAGE_BINDINGS *stages[4] = {
                &dev->State.VsStage, &dev->State.PsStage,
                &dev->State.CsStage, &dev->State.GsStage
            };
            BOOL wasBound = FALSE;
            for (UINT st = 0u; st < 4u; ++st) {
                UINT limit = (stages[st]->MaxSrvBoundPlus1 <= VC7_UMD_MAX_SRV_SLOTS)
                    ? stages[st]->MaxSrvBoundPlus1 : VC7_UMD_MAX_SRV_SLOTS;
                for (UINT i = 0u; i < limit; ++i) {
                    if (stages[st]->Srv[i] == srv) {
                        stages[st]->Srv[i] = NULL;
                        wasBound = TRUE;
                    }
                }
            }
            if (wasBound) {
                dev->DirtyFlags |= VC7_DIRTY_SRV;
            }
        }
        srv->Magic = 0u;
    }
}

/* =========================================================================
 * RenderTargetView (RTV) DDIs
 * ========================================================================= */

extern "C" SIZE_T APIENTRY Vc7CalcPrivateRenderTargetViewSize20(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3DWDDM2_0DDIARG_CREATERENDERTARGETVIEW *pCreate)
{
    (void)hDevice; (void)pCreate;
    return sizeof(VC7_UMD_RTV);
}

extern "C" VOID APIENTRY Vc7CreateRenderTargetView20(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3DWDDM2_0DDIARG_CREATERENDERTARGETVIEW *pCreate,
    D3D10DDI_HRENDERTARGETVIEW hView, D3D10DDI_HRTRENDERTARGETVIEW hRTView)
{
    (void)hRTView;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!pCreate) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }
    UINT mip = 0u, firstSlice = 0u, slices = 1u;
    switch (pCreate->ResourceDimension) {
    case D3D10DDIRESOURCE_TEXTURE1D:
        mip        = pCreate->Tex1D.MipSlice;
        firstSlice = pCreate->Tex1D.FirstArraySlice;
        slices     = pCreate->Tex1D.ArraySize;
        break;
    case D3D10DDIRESOURCE_TEXTURE2D:
        mip        = pCreate->Tex2D.MipSlice;
        firstSlice = pCreate->Tex2D.FirstArraySlice;
        slices     = pCreate->Tex2D.ArraySize;
        break;
    case D3D10DDIRESOURCE_TEXTURE3D:
        mip        = pCreate->Tex3D.MipSlice;
        firstSlice = pCreate->Tex3D.FirstW;
        slices     = pCreate->Tex3D.WSize;
        break;
    case D3D10DDIRESOURCE_TEXTURECUBE:
        mip        = pCreate->TexCube.MipSlice;
        firstSlice = pCreate->TexCube.FirstArraySlice;
        slices     = pCreate->TexCube.ArraySize;
        break;
    default:
        break;
    }
    CreateRtvCommon(dev, pCreate->hDrvResource, pCreate->Format, pCreate->ResourceDimension,
                    mip, firstSlice, slices, hView);
}

extern "C" SIZE_T APIENTRY Vc7CalcPrivateRenderTargetViewSize10(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10DDIARG_CREATERENDERTARGETVIEW *pCreate)
{
    (void)hDevice; (void)pCreate;
    return sizeof(VC7_UMD_RTV);
}

extern "C" VOID APIENTRY Vc7CreateRenderTargetView10(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10DDIARG_CREATERENDERTARGETVIEW *pCreate,
    D3D10DDI_HRENDERTARGETVIEW hView, D3D10DDI_HRTRENDERTARGETVIEW hRTView)
{
    (void)hRTView;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!pCreate) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }
    UINT mip = 0u, firstSlice = 0u, slices = 1u;
    switch (pCreate->ResourceDimension) {
    case D3D10DDIRESOURCE_TEXTURE1D:
        mip        = pCreate->Tex1D.MipSlice;
        firstSlice = pCreate->Tex1D.FirstArraySlice;
        slices     = pCreate->Tex1D.ArraySize;
        break;
    case D3D10DDIRESOURCE_TEXTURE2D:
        mip        = pCreate->Tex2D.MipSlice;
        firstSlice = pCreate->Tex2D.FirstArraySlice;
        slices     = pCreate->Tex2D.ArraySize;
        break;
    case D3D10DDIRESOURCE_TEXTURE3D:
        mip        = pCreate->Tex3D.MipSlice;
        firstSlice = pCreate->Tex3D.FirstW;
        slices     = pCreate->Tex3D.WSize;
        break;
    case D3D10DDIRESOURCE_TEXTURECUBE:
        mip        = pCreate->TexCube.MipSlice;
        firstSlice = pCreate->TexCube.FirstArraySlice;
        slices     = pCreate->TexCube.ArraySize;
        break;
    default:
        break;
    }
    CreateRtvCommon(dev, pCreate->hDrvResource, pCreate->Format, pCreate->ResourceDimension,
                    mip, firstSlice, slices, hView);
}

extern "C" VOID APIENTRY Vc7DestroyRenderTargetView(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRENDERTARGETVIEW hView)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_RTV *rtv = (VC7_UMD_RTV *)hView.pDrvPrivate;
    if (rtv) {
        if (dev && dev->Magic == VC7_UMD_DEVICE_MAGIC) {
            for (UINT i = 0u; i < VC7_UMD_MAX_RTVS; ++i) {
                if (dev->State.Rtvs[i] == rtv) {
                    dev->State.Rtvs[i] = NULL;
                    dev->DirtyFlags |= VC7_DIRTY_RT;
                }
            }
        }
        rtv->Magic = 0u;
    }
}

/* =========================================================================
 * DepthStencilView (DSV) DDIs
 * ========================================================================= */

extern "C" SIZE_T APIENTRY Vc7CalcPrivateDepthStencilViewSize11(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11DDIARG_CREATEDEPTHSTENCILVIEW *pCreate)
{
    (void)hDevice; (void)pCreate;
    return sizeof(VC7_UMD_DSV);
}

extern "C" VOID APIENTRY Vc7CreateDepthStencilView11(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11DDIARG_CREATEDEPTHSTENCILVIEW *pCreate,
    D3D10DDI_HDEPTHSTENCILVIEW hView, D3D10DDI_HRTDEPTHSTENCILVIEW hRTView)
{
    (void)hRTView;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!pCreate) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }
    UINT mip = 0u, firstSlice = 0u, slices = 1u;
    switch (pCreate->ResourceDimension) {
    case D3D10DDIRESOURCE_TEXTURE1D:
        mip        = pCreate->Tex1D.MipSlice;
        firstSlice = pCreate->Tex1D.FirstArraySlice;
        slices     = pCreate->Tex1D.ArraySize;
        break;
    case D3D10DDIRESOURCE_TEXTURE2D:
        mip        = pCreate->Tex2D.MipSlice;
        firstSlice = pCreate->Tex2D.FirstArraySlice;
        slices     = pCreate->Tex2D.ArraySize;
        break;
    case D3D10DDIRESOURCE_TEXTURECUBE:
        mip        = pCreate->TexCube.MipSlice;
        firstSlice = pCreate->TexCube.FirstArraySlice;
        slices     = pCreate->TexCube.ArraySize;
        break;
    default:
        break;
    }
    CreateDsvCommon(dev, pCreate->hDrvResource, pCreate->Format, pCreate->ResourceDimension,
                    pCreate->Flags, mip, firstSlice, slices, hView);
}

extern "C" SIZE_T APIENTRY Vc7CalcPrivateDepthStencilViewSize10(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10DDIARG_CREATEDEPTHSTENCILVIEW *pCreate)
{
    (void)hDevice; (void)pCreate;
    return sizeof(VC7_UMD_DSV);
}

extern "C" VOID APIENTRY Vc7CreateDepthStencilView10(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10DDIARG_CREATEDEPTHSTENCILVIEW *pCreate,
    D3D10DDI_HDEPTHSTENCILVIEW hView, D3D10DDI_HRTDEPTHSTENCILVIEW hRTView)
{
    (void)hRTView;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!pCreate) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }
    UINT mip = 0u, firstSlice = 0u, slices = 1u;
    switch (pCreate->ResourceDimension) {
    case D3D10DDIRESOURCE_TEXTURE1D:
        mip        = pCreate->Tex1D.MipSlice;
        firstSlice = pCreate->Tex1D.FirstArraySlice;
        slices     = pCreate->Tex1D.ArraySize;
        break;
    case D3D10DDIRESOURCE_TEXTURE2D:
        mip        = pCreate->Tex2D.MipSlice;
        firstSlice = pCreate->Tex2D.FirstArraySlice;
        slices     = pCreate->Tex2D.ArraySize;
        break;
    case D3D10DDIRESOURCE_TEXTURECUBE:
        mip        = pCreate->TexCube.MipSlice;
        firstSlice = pCreate->TexCube.FirstArraySlice;
        slices     = pCreate->TexCube.ArraySize;
        break;
    default:
        break;
    }
    CreateDsvCommon(dev, pCreate->hDrvResource, pCreate->Format, pCreate->ResourceDimension,
                    0u, mip, firstSlice, slices, hView);
}

extern "C" VOID APIENTRY Vc7DestroyDepthStencilView(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HDEPTHSTENCILVIEW hView)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_DSV *dsv = (VC7_UMD_DSV *)hView.pDrvPrivate;
    if (dsv) {
        if (dev && dev->Magic == VC7_UMD_DEVICE_MAGIC && dev->State.Dsv == dsv) {
            dev->State.Dsv = NULL;
            dev->DirtyFlags |= VC7_DIRTY_RT;
        }
        dsv->Magic = 0u;
    }
}

/* =========================================================================
 * UnorderedAccessView (UAV) DDIs
 * ========================================================================= */

extern "C" SIZE_T APIENTRY Vc7CalcPrivateUnorderedAccessViewSize20(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3DWDDM2_0DDIARG_CREATEUNORDEREDACCESSVIEW *pCreate)
{
    (void)hDevice; (void)pCreate;
    return sizeof(VC7_UMD_UAV);
}

extern "C" VOID APIENTRY Vc7CreateUnorderedAccessView20(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3DWDDM2_0DDIARG_CREATEUNORDEREDACCESSVIEW *pCreate,
    D3D11DDI_HUNORDEREDACCESSVIEW hView, D3D11DDI_HRTUNORDEREDACCESSVIEW hRTView)
{
    (void)hRTView;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!pCreate) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }
    UINT firstElem = 0u, numElems = 0u, bufFlags = 0u, mip = 0u, firstSlice = 0u, slices = 1u;
    switch (pCreate->ResourceDimension) {
    case D3D10DDIRESOURCE_BUFFER:
    case D3D11DDIRESOURCE_BUFFEREX:
        firstElem = pCreate->Buffer.FirstElement;
        numElems  = pCreate->Buffer.NumElements;
        bufFlags  = pCreate->Buffer.Flags;
        break;
    case D3D10DDIRESOURCE_TEXTURE1D:
        mip        = pCreate->Tex1D.MipSlice;
        firstSlice = pCreate->Tex1D.FirstArraySlice;
        slices     = pCreate->Tex1D.ArraySize;
        break;
    case D3D10DDIRESOURCE_TEXTURE2D:
        mip        = pCreate->Tex2D.MipSlice;
        firstSlice = pCreate->Tex2D.FirstArraySlice;
        slices     = pCreate->Tex2D.ArraySize;
        break;
    case D3D10DDIRESOURCE_TEXTURE3D:
        mip        = pCreate->Tex3D.MipSlice;
        firstSlice = pCreate->Tex3D.FirstW;
        slices     = pCreate->Tex3D.WSize;
        break;
    default:
        break;
    }
    CreateUavCommon(dev, pCreate->hDrvResource, pCreate->Format, pCreate->ResourceDimension,
                    firstElem, numElems, bufFlags, mip, firstSlice, slices, hView);
}

extern "C" SIZE_T APIENTRY Vc7CalcPrivateUnorderedAccessViewSize11(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11DDIARG_CREATEUNORDEREDACCESSVIEW *pCreate)
{
    (void)hDevice; (void)pCreate;
    return sizeof(VC7_UMD_UAV);
}

extern "C" VOID APIENTRY Vc7CreateUnorderedAccessView11(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11DDIARG_CREATEUNORDEREDACCESSVIEW *pCreate,
    D3D11DDI_HUNORDEREDACCESSVIEW hView, D3D11DDI_HRTUNORDEREDACCESSVIEW hRTView)
{
    (void)hRTView;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!pCreate) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }
    UINT firstElem = 0u, numElems = 0u, bufFlags = 0u, mip = 0u, firstSlice = 0u, slices = 1u;
    switch (pCreate->ResourceDimension) {
    case D3D10DDIRESOURCE_BUFFER:
    case D3D11DDIRESOURCE_BUFFEREX:
        firstElem = pCreate->Buffer.FirstElement;
        numElems  = pCreate->Buffer.NumElements;
        bufFlags  = pCreate->Buffer.Flags;
        break;
    case D3D10DDIRESOURCE_TEXTURE1D:
        mip        = pCreate->Tex1D.MipSlice;
        firstSlice = pCreate->Tex1D.FirstArraySlice;
        slices     = pCreate->Tex1D.ArraySize;
        break;
    case D3D10DDIRESOURCE_TEXTURE2D:
        mip        = pCreate->Tex2D.MipSlice;
        firstSlice = pCreate->Tex2D.FirstArraySlice;
        slices     = pCreate->Tex2D.ArraySize;
        break;
    case D3D10DDIRESOURCE_TEXTURE3D:
        mip        = pCreate->Tex3D.MipSlice;
        firstSlice = pCreate->Tex3D.FirstW;
        slices     = pCreate->Tex3D.WSize;
        break;
    default:
        break;
    }
    CreateUavCommon(dev, pCreate->hDrvResource, pCreate->Format, pCreate->ResourceDimension,
                    firstElem, numElems, bufFlags, mip, firstSlice, slices, hView);
}

extern "C" VOID APIENTRY Vc7DestroyUnorderedAccessView(
    D3D10DDI_HDEVICE hDevice, D3D11DDI_HUNORDEREDACCESSVIEW hView)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_UAV *uav = (VC7_UMD_UAV *)hView.pDrvPrivate;
    if (uav) {
        if (dev && dev->Magic == VC7_UMD_DEVICE_MAGIC) {
            for (UINT i = 0u; i < VC7_UMD_MAX_UAV_SLOTS; ++i) {
                if (dev->State.CsUavs[i] == uav) {
                    dev->State.CsUavs[i] = NULL;
                    dev->DirtyFlags |= VC7_DIRTY_UAV;
                }
                if (dev->State.OmUavs[i] == uav) {
                    dev->State.OmUavs[i] = NULL;
                    dev->DirtyFlags |= VC7_DIRTY_RT;
                }
            }
        }
        uav->Magic = 0u;
    }
}
