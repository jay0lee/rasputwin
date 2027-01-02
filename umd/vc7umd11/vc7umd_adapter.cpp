/*
 * RasPutWin - VideoCore VII D3D11 UMD Adapter & Caps (vc7umd_adapter.cpp)
 *
 * Implements:
 *   - DllMain (DisableThreadLibraryCalls, CIG/AppContainer safe)
 *   - OpenAdapter10_2 (sole DLL export)
 *   - CloseAdapter
 *   - GetSupportedVersions (WDDM 2.2 -> 2.0 -> 11.1 -> 11.0 -> 10.1 -> 10.0)
 *   - GetCaps (FL 11_0, SM 5.0/CS 5.0, FreeThreaded, TBDR, UMA non-coherent _CCA=0,
 *              31-bit GPU VA, WDDM 2.2 Runtime Shader Cache)
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: MIT
 */

#include "vc7umd11.h"
#include <string.h>

BOOL APIENTRY DllMain(HMODULE hModule, DWORD ulReason, LPVOID lpReserved)
{
    (void)lpReserved;
    if (ulReason == DLL_PROCESS_ATTACH) {
        DisableThreadLibraryCalls(hModule);
    }
    return TRUE;
}

extern "C" PVC7_V3D_COMPILER Vc7UmdAdapterGetCompiler(VC7_UMD_ADAPTER *Adapter)
{
    if (!Adapter) {
        return NULL;
    }

    AcquireSRWLockShared(&Adapter->CompilerLock);
    PVC7_V3D_COMPILER comp = Adapter->Compiler;
    ReleaseSRWLockShared(&Adapter->CompilerLock);
    if (comp) {
        return comp;
    }

    AcquireSRWLockExclusive(&Adapter->CompilerLock);
    if (!Adapter->Compiler) {
        PVC7_V3D_COMPILER created = NULL;
        if (Vc7V3dCompilerCreate(&Adapter->Info, &created)) {
            Adapter->Compiler = created;
        }
    }
    comp = Adapter->Compiler;
    ReleaseSRWLockExclusive(&Adapter->CompilerLock);
    return comp;
}

extern "C" HRESULT APIENTRY Vc7CloseAdapter(D3D10DDI_HADAPTER hAdapter)
{
    VC7_UMD_ADAPTER *adapter = (VC7_UMD_ADAPTER *)hAdapter.pDrvPrivate;
    if (!adapter || adapter->Magic != VC7_UMD_ADAPTER_MAGIC) {
        return E_INVALIDARG;
    }

    AcquireSRWLockExclusive(&adapter->CompilerLock);
    if (adapter->Compiler) {
        Vc7V3dCompilerDestroy(adapter->Compiler);
        adapter->Compiler = NULL;
    }
    ReleaseSRWLockExclusive(&adapter->CompilerLock);

    Vc7UmdAdapterProgCacheDestroy(adapter);

    adapter->Magic = 0;
    HeapFree(GetProcessHeap(), 0, adapter);
    return S_OK;
}

extern "C" HRESULT APIENTRY Vc7GetSupportedVersions(
    D3D10DDI_HADAPTER hAdapter,
    _Inout_ UINT32 *puEntries,
    _Out_writes_opt_(*puEntries) UINT64 *pSupportedDDIInterfaceVersions)
{
    static const UINT64 kSupportedVersions[] = {
        D3DWDDM2_3_DDI_SUPPORTED,
        D3DWDDM2_2_DDI_SUPPORTED,
        D3DWDDM2_0_DDI_SUPPORTED,
        D3D11_1_DDI_SUPPORTED,
        D3D11_0_DDI_SUPPORTED
    };
    static const UINT32 kVersionCount = (UINT32)(sizeof(kSupportedVersions) / sizeof(kSupportedVersions[0]));

    VC7_UMD_ADAPTER *adapter = (VC7_UMD_ADAPTER *)hAdapter.pDrvPrivate;
    if (!adapter || adapter->Magic != VC7_UMD_ADAPTER_MAGIC || !puEntries) {
        return E_INVALIDARG;
    }

    if (!pSupportedDDIInterfaceVersions) {
        *puEntries = kVersionCount;
        return S_OK;
    }

    if (*puEntries < kVersionCount) {
        *puEntries = kVersionCount;
        return E_OUTOFMEMORY;
    }

    memcpy(pSupportedDDIInterfaceVersions, kSupportedVersions, sizeof(kSupportedVersions));
    *puEntries = kVersionCount;
    return S_OK;
}

extern "C" HRESULT APIENTRY Vc7GetCaps(
    D3D10DDI_HADAPTER hAdapter,
    _In_ CONST D3D10_2DDIARG_GETCAPS *pData)
{
    VC7_UMD_ADAPTER *adapter = (VC7_UMD_ADAPTER *)hAdapter.pDrvPrivate;
    if (!adapter || adapter->Magic != VC7_UMD_ADAPTER_MAGIC || !pData || !pData->pData) {
        return E_INVALIDARG;
    }

    switch (pData->Type) {
    case D3D11DDICAPS_3DPIPELINESUPPORT: {
        if (pData->DataSize < sizeof(D3D11DDI_3DPIPELINESUPPORT_CAPS)) {
            return E_INVALIDARG;
        }
        D3D11DDI_3DPIPELINESUPPORT_CAPS *caps = (D3D11DDI_3DPIPELINESUPPORT_CAPS *)pData->pData;
        caps->Caps =
            D3D11DDI_ENCODE_3DPIPELINESUPPORT_CAP(D3D11_1DDI_3DPIPELINELEVEL_9_1) |
            D3D11DDI_ENCODE_3DPIPELINESUPPORT_CAP(D3D11_1DDI_3DPIPELINELEVEL_9_2) |
            D3D11DDI_ENCODE_3DPIPELINESUPPORT_CAP(D3D11_1DDI_3DPIPELINELEVEL_9_3) |
            D3D11DDI_ENCODE_3DPIPELINESUPPORT_CAP(D3D11DDI_3DPIPELINELEVEL_10_0) |
            D3D11DDI_ENCODE_3DPIPELINESUPPORT_CAP(D3D11DDI_3DPIPELINELEVEL_10_1) |
            D3D11DDI_ENCODE_3DPIPELINESUPPORT_CAP(D3D11DDI_3DPIPELINELEVEL_11_0);
        return S_OK;
    }

    case D3D11DDICAPS_SHADER: {
        if (pData->DataSize < sizeof(D3D11DDI_SHADER_CAPS)) {
            return E_INVALIDARG;
        }
        D3D11DDI_SHADER_CAPS *caps = (D3D11DDI_SHADER_CAPS *)pData->pData;
        /*
         * Deliberately omit D3D11DDICAPS_SHADER_REQUIRES_TRANSLATION_INFO_FOR_DX9 so
         * d3d11.dll hands native SM 4.0 SHDR + ISGN/OSGN tokens to our dxbc-spirv
         * pipeline, and advertise SM 4.x compute + raw/structured buffers via V3D CSD.
         */
        caps->Caps = D3D11DDICAPS_SHADER_COMPUTE_PLUS_RAW_AND_STRUCTURED_BUFFERS_IN_SHADER_4_X |
                     D3D11DDICAPS_SHADER_TYPED_UAV_LOAD_ADDITIONAL_FORMATS;
        return S_OK;
    }

    case D3D11DDICAPS_THREADING: {
        if (pData->DataSize < sizeof(D3D11DDI_THREADING_CAPS)) {
            return E_INVALIDARG;
        }
        D3D11DDI_THREADING_CAPS *caps = (D3D11DDI_THREADING_CAPS *)pData->pData;
        caps->Caps = D3D11DDICAPS_FREETHREADED;
        return S_OK;
    }

    case D3D11_1DDICAPS_D3D11_OPTIONS: {
        if (pData->DataSize < sizeof(D3D11_1DDI_D3D11_OPTIONS_DATA)) {
            return E_INVALIDARG;
        }
        /* WDDM 1.2+ UMD (D3DWDDM2_2_DDI_SUPPORTED) with NV12/P010 format support
         * causes d3d11.dll to advertise D3D11_FEATURE_DATA_D3D11_OPTIONS.ExtendedResourceSharing = TRUE. */
        D3D11_1DDI_D3D11_OPTIONS_DATA *opts = (D3D11_1DDI_D3D11_OPTIONS_DATA *)pData->pData;
        memset(opts, 0, sizeof(*opts));
        opts->OutputMergerLogicOp = FALSE;
        opts->AssignDebugBinarySupport = FALSE;
        return S_OK;
    }

    case D3D11_1DDICAPS_ARCHITECTURE_INFO: {
        if (pData->DataSize < sizeof(D3D11_1DDI_ARCHITECTURE_INFO_DATA)) {
            return E_INVALIDARG;
        }
        D3D11_1DDI_ARCHITECTURE_INFO_DATA *arch = (D3D11_1DDI_ARCHITECTURE_INFO_DATA *)pData->pData;
        arch->TileBasedDeferredRenderer = TRUE;
        return S_OK;
    }

    case D3D11_1DDICAPS_SHADER_MIN_PRECISION_SUPPORT: {
        if (pData->DataSize < sizeof(D3D11_DDI_SHADER_MIN_PRECISION_SUPPORT_DATA)) {
            return E_INVALIDARG;
        }
        D3D11_DDI_SHADER_MIN_PRECISION_SUPPORT_DATA *mp =
            (D3D11_DDI_SHADER_MIN_PRECISION_SUPPORT_DATA *)pData->pData;
        mp->PixelShaderMinPrecision = 0;
        mp->AllOtherStagesMinPrecision = 0;
        return S_OK;
    }

    case D3DWDDM1_3DDICAPS_D3D11_OPTIONS1: {
        if (pData->DataSize < sizeof(D3DWDDM1_3DDI_D3D11_OPTIONS_DATA1)) {
            return E_INVALIDARG;
        }
        D3DWDDM1_3DDI_D3D11_OPTIONS_DATA1 *opts1 = (D3DWDDM1_3DDI_D3D11_OPTIONS_DATA1 *)pData->pData;
        opts1->TiledResourcesSupportFlags = 0;
        return S_OK;
    }

    case D3DWDDM1_3DDICAPS_MARKER: {
        if (pData->DataSize < sizeof(UINT)) {
            return E_INVALIDARG;
        }
        *(UINT *)pData->pData = D3DWDDM1_3DDI_MARKER_TYPE_NONE;
        return S_OK;
    }

    case D3DWDDM2_0DDICAPS_D3D11_OPTIONS2: {
        if (pData->DataSize < sizeof(D3DWDDM2_0DDI_D3D11_OPTIONS2_DATA)) {
            return E_INVALIDARG;
        }
        D3DWDDM2_0DDI_D3D11_OPTIONS2_DATA *opts2 = (D3DWDDM2_0DDI_D3D11_OPTIONS2_DATA *)pData->pData;
        opts2->ConservativeRasterizationTier = D3DWDDM2_0DDI_CONSERVATIVE_RASTERIZATION_NOT_SUPPORTED;
        return S_OK;
    }

    case D3DWDDM2_0DDICAPS_D3D11_OPTIONS3: {
        if (pData->DataSize < sizeof(D3DWDDM2_0DDI_D3D11_OPTIONS3_DATA)) {
            return E_INVALIDARG;
        }
        D3DWDDM2_0DDI_D3D11_OPTIONS3_DATA *opts3 = (D3DWDDM2_0DDI_D3D11_OPTIONS3_DATA *)pData->pData;
        opts3->VPAndRTArrayIndexFromAnyShaderFeedingRasterizer = FALSE;
        return S_OK;
    }

    case D3DWDDM2_0DDICAPS_MEMORY_ARCHITECTURE: {
        if (pData->DataSize < sizeof(D3DWDDM2_0DDI_MEMORY_ARCHITECTURE_CAPS)) {
            return E_INVALIDARG;
        }
        D3DWDDM2_0DDI_MEMORY_ARCHITECTURE_CAPS *mem =
            (D3DWDDM2_0DDI_MEMORY_ARCHITECTURE_CAPS *)pData->pData;
        /* BCM2712 VideoCore VII is Unified Memory Architecture with _CCA=0 (non-coherent). */
        mem->UMA = TRUE;
        mem->CacheCoherent = FALSE;
        return S_OK;
    }

    case D3DWDDM2_0DDICAPS_GPUVA_CAPS: {
        if (pData->DataSize < sizeof(D3DWDDM2_0DDI_GPUVA_CAPS_DATA)) {
            return E_INVALIDARG;
        }
        D3DWDDM2_0DDI_GPUVA_CAPS_DATA *gpuva = (D3DWDDM2_0DDI_GPUVA_CAPS_DATA *)pData->pData;
        gpuva->MaxGPUVirtualAddressBitsPerResource = VC7_GPU_VA_BITS;
        return S_OK;
    }

    case D3DWDDM2_2DDICAPS_SHADERCACHE: {
        if (pData->DataSize < sizeof(D3DWDDM2_2DDI_SHADERCACHE_DATA)) {
            return E_INVALIDARG;
        }
        D3DWDDM2_2DDI_SHADERCACHE_DATA *sc = (D3DWDDM2_2DDI_SHADERCACHE_DATA *)pData->pData;
        sc->RequestRuntimeShaderCache = TRUE;
        return S_OK;
    }

    case D3DWDDM2_2DDICAPS_TEXTURE_LAYOUT: {
        if (pData->pInfo != NULL) {
            return E_INVALIDARG;
        }
        if (pData->DataSize < sizeof(D3DWDDM2_2DDI_TEXTURE_LAYOUT_CAPS)) {
            return E_INVALIDARG;
        }
        D3DWDDM2_2DDI_TEXTURE_LAYOUT_CAPS *tl =
            (D3DWDDM2_2DDI_TEXTURE_LAYOUT_CAPS *)pData->pData;
        memset(tl, 0, sizeof(*tl));
        return S_OK;
    }

    case D3DWDDM2_0DDICAPS_TEXTURE_LAYOUT: {
        if (pData->pInfo != NULL) {
            return E_INVALIDARG;
        }
        if (pData->DataSize < sizeof(D3DWDDM2_0DDI_TEXTURE_LAYOUT_CAPS)) {
            return E_INVALIDARG;
        }
        D3DWDDM2_0DDI_TEXTURE_LAYOUT_CAPS *tl =
            (D3DWDDM2_0DDI_TEXTURE_LAYOUT_CAPS *)pData->pData;
        memset(tl, 0, sizeof(*tl));
        return S_OK;
    }

    default:
        return E_NOTIMPL;
    }
}

extern "C" HRESULT APIENTRY OpenAdapter10_2(_Inout_ D3D10DDIARG_OPENADAPTER *pOpenData)
{
    if (!pOpenData || !pOpenData->pAdapterCallbacks ||
        !pOpenData->pAdapterCallbacks->pfnQueryAdapterInfoCb ||
        !pOpenData->pAdapterFuncs_2) {
        return E_INVALIDARG;
    }

    VC7_UMD_ADAPTER *adapter = (VC7_UMD_ADAPTER *)HeapAlloc(
        GetProcessHeap(), HEAP_ZERO_MEMORY, sizeof(VC7_UMD_ADAPTER));
    if (!adapter) {
        return E_OUTOFMEMORY;
    }

    adapter->Magic      = VC7_UMD_ADAPTER_MAGIC;
    adapter->hRTAdapter = pOpenData->hRTAdapter;
    adapter->Callbacks  = *pOpenData->pAdapterCallbacks;
    adapter->Interface        = pOpenData->Interface;
    adapter->Version          = pOpenData->Version;
    InitializeSRWLock(&adapter->CompilerLock);
    InitializeSRWLock(&adapter->ProgCacheLock);
    adapter->ProgCacheEnabled = TRUE;

    /* Query frozen KMD VC7_UMD_ADAPTER_INFO (128B v2 layout, backward-compatible with 72B v1) */
    D3DDDICB_QUERYADAPTERINFO qai;
    memset(&qai, 0, sizeof(qai));
    qai.pPrivateDriverData    = &adapter->Info;
    qai.PrivateDriverDataSize = sizeof(adapter->Info);

    HRESULT hr = adapter->Callbacks.pfnQueryAdapterInfoCb(adapter->hRTAdapter.handle, &qai);
    if (FAILED(hr)) {
        HeapFree(GetProcessHeap(), 0, adapter);
        return hr;
    }

    if (adapter->Info.Magic != VC7_UMD_INFO_MAGIC ||
        adapter->Info.Version < VC7_UMD_INFO_VERSION_1) {
        HeapFree(GetProcessHeap(), 0, adapter);
        return E_FAIL;
    }

    adapter->HasV2Info                = (adapter->Info.AbiMinorVersion >= 2) ? TRUE : FALSE;
    adapter->KmdAsyncHevcGateProbed   = FALSE;
    adapter->KmdHasAsyncHevcSliceGate = FALSE;

    /* Propagate V3D silicon revision (e.g. 2712D0 V3D 7.1.10 rev=10) before any cached/live draw */
    Vc7V3dSetDeviceIdent(
        adapter->Info.V3dCore0Ident0,
        adapter->Info.V3dCore0Ident1,
        adapter->Info.V3dHubIdent3
    );

    /* Populate D3D10_2DDI_ADAPTERFUNCS */
    pOpenData->pAdapterFuncs_2->pfnCalcPrivateDeviceSize = Vc7CalcPrivateDeviceSize;
    pOpenData->pAdapterFuncs_2->pfnCreateDevice          = Vc7CreateDevice;
    pOpenData->pAdapterFuncs_2->pfnCloseAdapter          = Vc7CloseAdapter;
    pOpenData->pAdapterFuncs_2->pfnGetSupportedVersions  = Vc7GetSupportedVersions;
    pOpenData->pAdapterFuncs_2->pfnGetCaps               = Vc7GetCaps;

    pOpenData->hAdapter.pDrvPrivate = adapter;
    return S_OK;
}
