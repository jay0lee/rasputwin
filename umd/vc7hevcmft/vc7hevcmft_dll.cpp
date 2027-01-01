/*
 * RasPutWin - VideoCore VII Hardware HEVC MFT COM In-Proc Server Entrypoints
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: MIT
 */

#include "vc7hevcmft.h"
#include <new>
#include <string.h>

volatile LONG g_Vc7HevcMftModuleRefs = 0;

namespace {

class Vc7HevcMftClassFactory final : public IClassFactory {
public:
    Vc7HevcMftClassFactory() : m_RefCount(1)
    {
        Vc7MftModuleAddRef();
    }

    ~Vc7HevcMftClassFactory()
    {
        Vc7MftModuleRelease();
    }

    STDMETHODIMP QueryInterface(REFIID riid, void **ppvObject) override
    {
        if (!ppvObject) {
            return E_POINTER;
        }
        if (IsEqualIID(riid, IID_IUnknown) || IsEqualIID(riid, IID_IClassFactory)) {
            *ppvObject = static_cast<IClassFactory *>(this);
            AddRef();
            return S_OK;
        }
        *ppvObject = NULL;
        return E_NOINTERFACE;
    }

    STDMETHODIMP_(ULONG) AddRef(void) override
    {
        return (ULONG)InterlockedIncrement(&m_RefCount);
    }

    STDMETHODIMP_(ULONG) Release(void) override
    {
        ULONG refs = (ULONG)InterlockedDecrement(&m_RefCount);
        if (refs == 0u) {
            this->~Vc7HevcMftClassFactory();
            HeapFree(GetProcessHeap(), 0, this);
        }
        return refs;
    }

    STDMETHODIMP CreateInstance(IUnknown *pUnkOuter, REFIID riid, void **ppvObject) override
    {
        if (!ppvObject) {
            return E_POINTER;
        }
        *ppvObject = NULL;
        if (pUnkOuter != NULL) {
            return CLASS_E_NOAGGREGATION;
        }
        return Vc7HevcMftCreateInstance(riid, ppvObject);
    }

    STDMETHODIMP LockServer(BOOL fLock) override
    {
        if (fLock) {
            Vc7MftModuleAddRef();
        } else {
            Vc7MftModuleRelease();
        }
        return S_OK;
    }

private:
    volatile LONG m_RefCount;
};

} /* anonymous namespace */

extern "C" BOOL WINAPI DllMain(HINSTANCE hinstDLL, DWORD fdwReason, LPVOID lpvReserved)
{
    (void)lpvReserved;
    if (fdwReason == DLL_PROCESS_ATTACH) {
        DisableThreadLibraryCalls(hinstDLL);
    }
    return TRUE;
}

_Check_return_
STDAPI DllGetClassObject(_In_ REFCLSID rclsid, _In_ REFIID riid, _Outptr_ LPVOID FAR *ppv)
{
    if (!ppv) {
        return E_POINTER;
    }
    *ppv = NULL;
    if (!IsEqualCLSID(rclsid, CLSID_Vc7HevcMft)) {
        return CLASS_E_CLASSNOTAVAILABLE;
    }

    void *mem = HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, sizeof(Vc7HevcMftClassFactory));
    if (!mem) {
        return E_OUTOFMEMORY;
    }
    Vc7HevcMftClassFactory *factory = new (mem) Vc7HevcMftClassFactory();
    HRESULT hr = factory->QueryInterface(riid, ppv);
    factory->Release();
    return hr;
}

__control_entrypoint(DllExport)
STDAPI DllCanUnloadNow(void)
{
    return (InterlockedCompareExchange(&g_Vc7HevcMftModuleRefs, 0, 0) == 0) ? S_OK : S_FALSE;
}
