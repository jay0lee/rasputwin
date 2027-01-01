/*
 * RasPutWin - Public D3D11 / DXGI Hardware Conformance Suite (vc7_d3d11_full.c)
 *
 * Linked into vc7_d3d11_test.exe for `--full`, `--shared-child`, and `--cache-child`.
 * Exercises the live dirid-13 vc7umd11.dll through official Microsoft d3d11.dll & dxgi.dll:
 *   1. D3D11CreateDevice(HARDWARE) -> verifies VideoCore VII adapter (not WARP 0x1414/0x8C)
 *      and verifies vc7umd11.dll is loaded from DriverStore\FileRepository\vc7km.inf_arm64_*.
 *   2. Colored/alpha-blended/depth-stenciled rendering, SetConstantBuffers1 partial ranges,
 *      and mid-pass TBDR DEFAULT constant-buffer UpdateSubresource renaming (0 clobber).
 *   3. 4096x4096 13-mip UIF texture + 4096x4096 RT, 6-face TextureCube, and BC1/BC2/BC3
 *      7-mip textures with Staging Map(READ) pixel verification (0 mismatches).
 *   4. Cross-process D3D11_RESOURCE_MISC_SHARED UIF surface: child renders -> parent
 *      OpenSharedResource -> V3D 7.1 TMU sample -> exact pixel verification.
 *   5. Warm D3DDDI runtime shader-cache child-process roundtrip.
 *   6. 300-frame IDXGISwapChain1::Present(1, 0) VSync pacing (~60 fps) + KMD telemetry check.
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: MIT
 */

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef COBJMACROS
#define COBJMACROS
#endif
#ifndef CINTERFACE
#define CINTERFACE
#endif

#include <windows.h>
#include <sddl.h>
#include <d3d11_1.h>
#include <dxgi1_4.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <math.h>

#pragma comment(lib, "advapi32.lib")

#include "vc7_d3d11_test_shaders_gen.h"

extern BOOL Vc7TestQuerySegment2Stats(
    UINT64 *OutCommittedBytes,
    UINT64 *OutResidentBytes,
    UINT64 *OutCommitLimitBytes);

static const GUID kIidIdxgiAdapter3 = {
    0x645967a4, 0x1392, 0x4310, { 0xa7, 0x98, 0x80, 0x53, 0xce, 0x3e, 0x93, 0xfd }
};

typedef struct _POS_COL_VERT {
    float x, y, z;
    float r, g, b, a;
} POS_COL_VERT;

typedef struct _POS_UV_VERT {
    float x, y, z;
    float u, v;
} POS_UV_VERT;

typedef struct _POS_CUBE_VERT {
    float x, y, z;
    float u, v, w;
} POS_CUBE_VERT;

static const GUID kIidId3d11Texture2D = {
    0x6f15aaf2, 0xd208, 0x4e89, { 0x9a, 0xb4, 0x48, 0x95, 0x35, 0xd3, 0x4f, 0x9c }
};
static const GUID kIidIdxgiDevice = {
    0x54ec77fa, 0x1377, 0x44e6, { 0x8c, 0x32, 0x88, 0xfd, 0x5f, 0x44, 0xc8, 0x4c }
};
static const GUID kIidIdxgiFactory2 = {
    0x50c83a1c, 0xe072, 0x4c48, { 0x87, 0xb0, 0x36, 0x30, 0xfa, 0x36, 0xa6, 0xd0 }
};
static const GUID kIidIdxgiResource = {
    0x035f3ab4, 0x482e, 0x4e50, { 0xb4, 0x1f, 0x8a, 0x7f, 0x8b, 0xd8, 0x96, 0x0b }
};
static const GUID kIidId3d11DeviceContext1 = {
    0xbb2c6faa, 0xb5fb, 0x4082, { 0x8e, 0x6b, 0x38, 0x8b, 0x8c, 0xfa, 0x90, 0xe1 }
};

static BOOL PixelNearBgra(uint32_t Got, uint8_t ExpR, uint8_t ExpG, uint8_t ExpB, uint8_t ExpA, int Tol)
{
    int b = (int)(Got & 0xFFu);
    int g = (int)((Got >> 8) & 0xFFu);
    int r = (int)((Got >> 16) & 0xFFu);
    int a = (int)((Got >> 24) & 0xFFu);
    return (abs(r - (int)ExpR) <= Tol &&
            abs(g - (int)ExpG) <= Tol &&
            abs(b - (int)ExpB) <= Tol &&
            abs(a - (int)ExpA) <= Tol);
}

static BOOL CreateHardwareDevice(
    ID3D11Device **OutDev,
    ID3D11DeviceContext **OutCtx,
    D3D_FEATURE_LEVEL *OutFl,
    DXGI_ADAPTER_DESC *OutAdapterDesc)
{
    static const D3D_FEATURE_LEVEL levels[] = {
        D3D_FEATURE_LEVEL_11_1,
        D3D_FEATURE_LEVEL_11_0,
        D3D_FEATURE_LEVEL_10_1,
        D3D_FEATURE_LEVEL_10_0,
        D3D_FEATURE_LEVEL_9_3
    };
    D3D_FEATURE_LEVEL fl = D3D_FEATURE_LEVEL_9_3;
    HRESULT hr = D3D11CreateDevice(
        NULL, D3D_DRIVER_TYPE_HARDWARE, NULL, 0,
        levels, (UINT)(sizeof(levels) / sizeof(levels[0])),
        D3D11_SDK_VERSION, OutDev, &fl, OutCtx);
    if (FAILED(hr) || !*OutDev || !*OutCtx) {
        printf("[FULL] FAIL: D3D11CreateDevice(HARDWARE) hr=0x%08lX\n", (unsigned long)hr);
        return FALSE;
    }
    if (OutFl) *OutFl = fl;

    IDXGIDevice *dxgiDev = NULL;
    hr = ID3D11Device_QueryInterface(*OutDev, &kIidIdxgiDevice, (void **)&dxgiDev);
    if (FAILED(hr) || !dxgiDev) {
        printf("[FULL] FAIL: QueryInterface(IDXGIDevice) hr=0x%08lX\n", (unsigned long)hr);
        return FALSE;
    }
    IDXGIAdapter *adapter = NULL;
    hr = IDXGIDevice_GetAdapter(dxgiDev, &adapter);
    IDXGIDevice_Release(dxgiDev);
    if (FAILED(hr) || !adapter) {
        printf("[FULL] FAIL: GetAdapter hr=0x%08lX\n", (unsigned long)hr);
        return FALSE;
    }
    DXGI_ADAPTER_DESC desc;
    memset(&desc, 0, sizeof(desc));
    IDXGIAdapter_GetDesc(adapter, &desc);
    IDXGIAdapter_Release(adapter);
    if (OutAdapterDesc) *OutAdapterDesc = desc;

    if (desc.VendorId == 0x1414 && desc.DeviceId == 0x008C) {
        printf("[FULL] FAIL: Fell back to Microsoft Basic Render Driver (WARP)!\n");
        return FALSE;
    }
    return TRUE;
}

static BOOL CreateRtAndStaging(
    ID3D11Device *Dev,
    UINT W, UINT H,
    DXGI_FORMAT Fmt,
    UINT MiscFlags,
    ID3D11Texture2D **OutRtTex,
    ID3D11RenderTargetView **OutRtv,
    ID3D11Texture2D **OutStgTex)
{
    D3D11_TEXTURE2D_DESC td;
    memset(&td, 0, sizeof(td));
    td.Width              = W;
    td.Height             = H;
    td.MipLevels          = 1;
    td.ArraySize          = 1;
    td.Format             = Fmt;
    td.SampleDesc.Count   = 1;
    td.Usage              = D3D11_USAGE_DEFAULT;
    td.BindFlags          = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;
    td.MiscFlags          = MiscFlags;

    HRESULT hr = ID3D11Device_CreateTexture2D(Dev, &td, NULL, OutRtTex);
    if (FAILED(hr)) return FALSE;

    hr = ID3D11Device_CreateRenderTargetView(Dev, (ID3D11Resource *)*OutRtTex, NULL, OutRtv);
    if (FAILED(hr)) {
        ID3D11Texture2D_Release(*OutRtTex);
        *OutRtTex = NULL;
        return FALSE;
    }

    if (OutStgTex) {
        td.Usage          = D3D11_USAGE_STAGING;
        td.BindFlags      = 0;
        td.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
        td.MiscFlags      = 0;
        hr = ID3D11Device_CreateTexture2D(Dev, &td, NULL, OutStgTex);
        if (FAILED(hr)) {
            ID3D11RenderTargetView_Release(*OutRtv);
            ID3D11Texture2D_Release(*OutRtTex);
            *OutRtv = NULL; *OutRtTex = NULL;
            return FALSE;
        }
    }
    return TRUE;
}

static BOOL ReadPixelBgra(
    ID3D11DeviceContext *Ctx,
    ID3D11Texture2D *RtTex,
    ID3D11Texture2D *StgTex,
    UINT X, UINT Y,
    uint32_t *OutPixel)
{
    ID3D11DeviceContext_CopyResource(Ctx, (ID3D11Resource *)StgTex, (ID3D11Resource *)RtTex);
    D3D11_MAPPED_SUBRESOURCE m;
    memset(&m, 0, sizeof(m));
    HRESULT hr = ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)StgTex, 0, D3D11_MAP_READ, 0, &m);
    if (FAILED(hr) || !m.pData) return FALSE;
    const uint8_t *row = (const uint8_t *)m.pData + (size_t)Y * m.RowPitch;
    *OutPixel = ((const uint32_t *)row)[X];
    ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)StgTex, 0);
    return TRUE;
}

static ID3D11Buffer *CreateSimpleBuffer(
    ID3D11Device *Dev, UINT BindFlags, D3D11_USAGE Usage, UINT CpuFlags,
    const void *InitData, UINT ByteWidth)
{
    D3D11_BUFFER_DESC bd;
    memset(&bd, 0, sizeof(bd));
    bd.ByteWidth      = ByteWidth;
    bd.Usage          = Usage;
    bd.BindFlags      = BindFlags;
    bd.CPUAccessFlags = CpuFlags;
    D3D11_SUBRESOURCE_DATA sd;
    sd.pSysMem          = InitData;
    sd.SysMemPitch      = 0;
    sd.SysMemSlicePitch = 0;
    ID3D11Buffer *buf = NULL;
    if (FAILED(ID3D11Device_CreateBuffer(Dev, &bd, InitData ? &sd : NULL, &buf))) {
        return NULL;
    }
    return buf;
}

/* =========================================================================
 * Test 2: Colored + Alpha Blend + Depth/Stencil + CB1 Offset + TBDR CB Rename
 * ========================================================================= */

static BOOL TestGeometryBlendDepthStencilCb(ID3D11Device *Dev, ID3D11DeviceContext *Ctx)
{
    ID3D11Texture2D *rtTex = NULL, *stgTex = NULL, *dsTex = NULL;
    ID3D11RenderTargetView *rtv = NULL;
    ID3D11DepthStencilView *dsv = NULL;
    if (!CreateRtAndStaging(Dev, 128, 128, DXGI_FORMAT_B8G8R8A8_UNORM, 0, &rtTex, &rtv, &stgTex)) {
        printf("[FULL-2] FAIL: CreateRtAndStaging\n");
        return FALSE;
    }

    D3D11_TEXTURE2D_DESC dsd;
    memset(&dsd, 0, sizeof(dsd));
    dsd.Width = 128; dsd.Height = 128; dsd.MipLevels = 1; dsd.ArraySize = 1;
    dsd.Format = DXGI_FORMAT_D24_UNORM_S8_UINT; dsd.SampleDesc.Count = 1;
    dsd.Usage = D3D11_USAGE_DEFAULT; dsd.BindFlags = D3D11_BIND_DEPTH_STENCIL;
    if (FAILED(ID3D11Device_CreateTexture2D(Dev, &dsd, NULL, &dsTex)) ||
        FAILED(ID3D11Device_CreateDepthStencilView(Dev, (ID3D11Resource *)dsTex, NULL, &dsv))) {
        printf("[FULL-2] FAIL: Create D24S8 DSV\n");
        return FALSE;
    }

    ID3D11VertexShader *vs = NULL;
    ID3D11PixelShader  *ps = NULL;
    if (FAILED(ID3D11Device_CreateVertexShader(Dev, g_VsFullColorDxbc, sizeof(g_VsFullColorDxbc), NULL, &vs)) ||
        FAILED(ID3D11Device_CreatePixelShader(Dev, g_PsFullColorDxbc, sizeof(g_PsFullColorDxbc), NULL, &ps))) {
        printf("[FULL-2] FAIL: CreateVertexShader/PixelShader (9_3)\n");
        return FALSE;
    }

    static const D3D11_INPUT_ELEMENT_DESC elems[2] = {
        { "POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT,    0,  0, D3D11_INPUT_PER_VERTEX_DATA, 0 },
        { "COLOR",    0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0 },
    };
    ID3D11InputLayout *il = NULL;
    if (FAILED(ID3D11Device_CreateInputLayout(Dev, elems, 2, g_VsFullColorDxbc, sizeof(g_VsFullColorDxbc), &il))) {
        printf("[FULL-2] FAIL: CreateInputLayout\n");
        return FALSE;
    }

    /* Fullscreen quad verts (2 tris, 6 verts) at z=0.5 (white) and z=0.2 (half-alpha green) */
    static const POS_COL_VERT quadBase[6] = {
        { -1.0f,  1.0f, 0.5f, 1.0f, 1.0f, 1.0f, 1.0f },
        {  1.0f,  1.0f, 0.5f, 1.0f, 1.0f, 1.0f, 1.0f },
        { -1.0f, -1.0f, 0.5f, 1.0f, 1.0f, 1.0f, 1.0f },
        { -1.0f, -1.0f, 0.5f, 1.0f, 1.0f, 1.0f, 1.0f },
        {  1.0f,  1.0f, 0.5f, 1.0f, 1.0f, 1.0f, 1.0f },
        {  1.0f, -1.0f, 0.5f, 1.0f, 1.0f, 1.0f, 1.0f },
    };
    static const POS_COL_VERT leftHalf[6] = {
        { -1.0f,  1.0f, 0.3f, 1.0f, 1.0f, 1.0f, 1.0f },
        {  0.0f,  1.0f, 0.3f, 1.0f, 1.0f, 1.0f, 1.0f },
        { -1.0f, -1.0f, 0.3f, 1.0f, 1.0f, 1.0f, 1.0f },
        { -1.0f, -1.0f, 0.3f, 1.0f, 1.0f, 1.0f, 1.0f },
        {  0.0f,  1.0f, 0.3f, 1.0f, 1.0f, 1.0f, 1.0f },
        {  0.0f, -1.0f, 0.3f, 1.0f, 1.0f, 1.0f, 1.0f },
    };
    static const POS_COL_VERT rightHalf[6] = {
        {  0.0f,  1.0f, 0.3f, 1.0f, 1.0f, 1.0f, 1.0f },
        {  1.0f,  1.0f, 0.3f, 1.0f, 1.0f, 1.0f, 1.0f },
        {  0.0f, -1.0f, 0.3f, 1.0f, 1.0f, 1.0f, 1.0f },
        {  0.0f, -1.0f, 0.3f, 1.0f, 1.0f, 1.0f, 1.0f },
        {  1.0f,  1.0f, 0.3f, 1.0f, 1.0f, 1.0f, 1.0f },
        {  1.0f, -1.0f, 0.3f, 1.0f, 1.0f, 1.0f, 1.0f },
    };
    static const POS_COL_VERT farQuad[6] = {
        { -1.0f,  1.0f, 0.9f, 1.0f, 1.0f, 1.0f, 1.0f },
        {  1.0f,  1.0f, 0.9f, 1.0f, 1.0f, 1.0f, 1.0f },
        { -1.0f, -1.0f, 0.9f, 1.0f, 1.0f, 1.0f, 1.0f },
        { -1.0f, -1.0f, 0.9f, 1.0f, 1.0f, 1.0f, 1.0f },
        {  1.0f,  1.0f, 0.9f, 1.0f, 1.0f, 1.0f, 1.0f },
        {  1.0f, -1.0f, 0.9f, 1.0f, 1.0f, 1.0f, 1.0f },
    };

    ID3D11Buffer *vbBase  = CreateSimpleBuffer(Dev, D3D11_BIND_VERTEX_BUFFER, D3D11_USAGE_DEFAULT, 0, quadBase, sizeof(quadBase));
    ID3D11Buffer *vbLeft  = CreateSimpleBuffer(Dev, D3D11_BIND_VERTEX_BUFFER, D3D11_USAGE_DEFAULT, 0, leftHalf, sizeof(leftHalf));
    ID3D11Buffer *vbRight = CreateSimpleBuffer(Dev, D3D11_BIND_VERTEX_BUFFER, D3D11_USAGE_DEFAULT, 0, rightHalf, sizeof(rightHalf));
    ID3D11Buffer *vbFar   = CreateSimpleBuffer(Dev, D3D11_BIND_VERTEX_BUFFER, D3D11_USAGE_DEFAULT, 0, farQuad, sizeof(farQuad));

    /* 512B DEFAULT CB: slot0 (0..255) = RED, slot16 (256..511) = BLUE (for SetConstantBuffers1) */
    float cbInit[128];
    memset(cbInit, 0, sizeof(cbInit));
    cbInit[0] = 1.0f; cbInit[1] = 0.0f; cbInit[2] = 0.0f; cbInit[3] = 1.0f; /* offset 0: RED */
    cbInit[64] = 0.0f; cbInit[65] = 0.0f; cbInit[66] = 1.0f; cbInit[67] = 1.0f; /* offset 256 (const 16): BLUE */
    ID3D11Buffer *cbBig = CreateSimpleBuffer(Dev, D3D11_BIND_CONSTANT_BUFFER, D3D11_USAGE_DEFAULT, 0, cbInit, sizeof(cbInit));
    ID3D11Buffer *cbSmall = CreateSimpleBuffer(Dev, D3D11_BIND_CONSTANT_BUFFER, D3D11_USAGE_DEFAULT, 0, NULL, 16);

    /* Rasterizer (no cull) */
    D3D11_RASTERIZER_DESC rsd;
    memset(&rsd, 0, sizeof(rsd));
    rsd.FillMode = D3D11_FILL_SOLID; rsd.CullMode = D3D11_CULL_NONE; rsd.DepthClipEnable = TRUE;
    ID3D11RasterizerState *rsState = NULL;
    ID3D11Device_CreateRasterizerState(Dev, &rsd, &rsState);

    /* Alpha blend state (SRC_ALPHA, INV_SRC_ALPHA) */
    D3D11_BLEND_DESC bld;
    memset(&bld, 0, sizeof(bld));
    bld.RenderTarget[0].BlendEnable = TRUE;
    bld.RenderTarget[0].SrcBlend = D3D11_BLEND_SRC_ALPHA;
    bld.RenderTarget[0].DestBlend = D3D11_BLEND_INV_SRC_ALPHA;
    bld.RenderTarget[0].BlendOp = D3D11_BLEND_OP_ADD;
    bld.RenderTarget[0].SrcBlendAlpha = D3D11_BLEND_ONE;
    bld.RenderTarget[0].DestBlendAlpha = D3D11_BLEND_ZERO;
    bld.RenderTarget[0].BlendOpAlpha = D3D11_BLEND_OP_ADD;
    bld.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
    ID3D11BlendState *blendAlpha = NULL;
    ID3D11Device_CreateBlendState(Dev, &bld, &blendAlpha);

    /* Stencil write (ref=0x55, REPLACE) & Stencil test (EQUAL 0x55) */
    D3D11_DEPTH_STENCIL_DESC dssW, dssT;
    memset(&dssW, 0, sizeof(dssW));
    dssW.DepthEnable = TRUE; dssW.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ALL; dssW.DepthFunc = D3D11_COMPARISON_LESS;
    dssW.StencilEnable = TRUE; dssW.StencilReadMask = 0xFF; dssW.StencilWriteMask = 0xFF;
    dssW.FrontFace.StencilFunc = D3D11_COMPARISON_ALWAYS; dssW.FrontFace.StencilPassOp = D3D11_STENCIL_OP_REPLACE;
    dssW.FrontFace.StencilFailOp = D3D11_STENCIL_OP_KEEP; dssW.FrontFace.StencilDepthFailOp = D3D11_STENCIL_OP_KEEP;
    dssW.BackFace = dssW.FrontFace;

    dssT = dssW;
    dssT.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ZERO;
    dssT.DepthFunc = D3D11_COMPARISON_LESS_EQUAL;
    dssT.FrontFace.StencilFunc = D3D11_COMPARISON_EQUAL;
    dssT.FrontFace.StencilPassOp = D3D11_STENCIL_OP_KEEP;
    dssT.BackFace = dssT.FrontFace;

    ID3D11DepthStencilState *dsWrite = NULL, *dsTest = NULL;
    ID3D11Device_CreateDepthStencilState(Dev, &dssW, &dsWrite);
    ID3D11Device_CreateDepthStencilState(Dev, &dssT, &dsTest);

    D3D11_VIEWPORT vp = { 0.0f, 0.0f, 128.0f, 128.0f, 0.0f, 1.0f };
    ID3D11DeviceContext_RSSetViewports(Ctx, 1, &vp);
    ID3D11DeviceContext_RSSetState(Ctx, rsState);
    ID3D11DeviceContext_IASetInputLayout(Ctx, il);
    ID3D11DeviceContext_IASetPrimitiveTopology(Ctx, D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    ID3D11DeviceContext_VSSetShader(Ctx, vs, NULL, 0);
    ID3D11DeviceContext_PSSetShader(Ctx, ps, NULL, 0);
    ID3D11DeviceContext_OMSetRenderTargets(Ctx, 1, &rtv, dsv);

    /* Subtest 2a: TBDR DEFAULT CB UpdateSubresource renaming mid-pass (left=RED, right=BLUE in 1 pass!) */
    float clearBlack[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
    ID3D11DeviceContext_ClearRenderTargetView(Ctx, rtv, clearBlack);
    ID3D11DeviceContext_ClearDepthStencilView(Ctx, dsv, D3D11_CLEAR_DEPTH | D3D11_CLEAR_STENCIL, 1.0f, 0);
    ID3D11DeviceContext_OMSetBlendState(Ctx, NULL, NULL, 0xFFFFFFFFu);
    ID3D11DeviceContext_OMSetDepthStencilState(Ctx, dsWrite, 0x55u);
    ID3D11DeviceContext_PSSetConstantBuffers(Ctx, 0, 1, &cbSmall);

    UINT stride = sizeof(POS_COL_VERT), offset = 0;
    float colRed[4] = { 1.0f, 0.0f, 0.0f, 1.0f };
    ID3D11DeviceContext_UpdateSubresource(Ctx, (ID3D11Resource *)cbSmall, 0, NULL, colRed, 0, 0);
    ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &vbLeft, &stride, &offset);
    ID3D11DeviceContext_Draw(Ctx, 6, 0); /* Writes RED + depth=0.3 + stencil=0x55 on left half */

    /* Update SAME DEFAULT CB mid-pass to GREEN with stencil=0x00 on right half */
    ID3D11DeviceContext_OMSetDepthStencilState(Ctx, dsWrite, 0x00u);
    float colGreen[4] = { 0.0f, 1.0f, 0.0f, 1.0f };
    ID3D11DeviceContext_UpdateSubresource(Ctx, (ID3D11Resource *)cbSmall, 0, NULL, colGreen, 0, 0);
    ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &vbRight, &stride, &offset);
    ID3D11DeviceContext_Draw(Ctx, 6, 0); /* Writes GREEN + depth=0.3 + stencil=0x00 on right half */

    /* Subtest 2b: Depth reject test (z=0.9 yellow quad should be rejected everywhere!) */
    float colYellow[4] = { 1.0f, 1.0f, 0.0f, 1.0f };
    ID3D11DeviceContext_UpdateSubresource(Ctx, (ID3D11Resource *)cbSmall, 0, NULL, colYellow, 0, 0);
    ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &vbFar, &stride, &offset);
    ID3D11DeviceContext_Draw(Ctx, 6, 0);

    /* Subtest 2c: Stencil EQUAL 0x55 + Alpha Blend 50% BLUE via SetConstantBuffers1 (offset 16!) */
    ID3D11DeviceContext1 *ctx1 = NULL;
    BOOL hasCb1 = SUCCEEDED(ID3D11DeviceContext_QueryInterface(Ctx, &kIidId3d11DeviceContext1, (void **)&ctx1)) && ctx1 != NULL;
    ID3D11DeviceContext_OMSetDepthStencilState(Ctx, dsTest, 0x55u);
    ID3D11DeviceContext_OMSetBlendState(Ctx, blendAlpha, NULL, 0xFFFFFFFFu);

    float cbHalfBlue[128];
    memset(cbHalfBlue, 0, sizeof(cbHalfBlue));
    cbHalfBlue[64] = 0.0f; cbHalfBlue[65] = 0.0f; cbHalfBlue[66] = 1.0f; cbHalfBlue[67] = 0.5f;
    ID3D11DeviceContext_UpdateSubresource(Ctx, (ID3D11Resource *)cbBig, 0, NULL, cbHalfBlue, 0, 0);
    if (hasCb1) {
        UINT firstC = 16u, numC = 16u;
        ID3D11DeviceContext1_PSSetConstantBuffers1(ctx1, 0, 1, &cbBig, &firstC, &numC);
    } else {
        ID3D11DeviceContext_UpdateSubresource(Ctx, (ID3D11Resource *)cbSmall, 0, NULL, &cbHalfBlue[64], 0, 0);
        ID3D11DeviceContext_PSSetConstantBuffers(Ctx, 0, 1, &cbSmall);
    }
    /* Draw fullscreen at z=0.2 (passes depth<=0.3, passes stencil==0x55 ONLY on left half -> 50% RED + 50% BLUE = purple!) */
    POS_COL_VERT nearQuad[6] = {
        { -1.0f,  1.0f, 0.2f, 1.0f, 1.0f, 1.0f, 1.0f },
        {  1.0f,  1.0f, 0.2f, 1.0f, 1.0f, 1.0f, 1.0f },
        { -1.0f, -1.0f, 0.2f, 1.0f, 1.0f, 1.0f, 1.0f },
        { -1.0f, -1.0f, 0.2f, 1.0f, 1.0f, 1.0f, 1.0f },
        {  1.0f,  1.0f, 0.2f, 1.0f, 1.0f, 1.0f, 1.0f },
        {  1.0f, -1.0f, 0.2f, 1.0f, 1.0f, 1.0f, 1.0f },
    };
    ID3D11Buffer *vbNear = CreateSimpleBuffer(Dev, D3D11_BIND_VERTEX_BUFFER, D3D11_USAGE_DEFAULT, 0, nearQuad, sizeof(nearQuad));
    ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &vbNear, &stride, &offset);
    ID3D11DeviceContext_Draw(Ctx, 6, 0);

    uint32_t pxLeft = 0, pxRight = 0;
    BOOL ok = ReadPixelBgra(Ctx, rtTex, stgTex, 32, 64, &pxLeft) &&
              ReadPixelBgra(Ctx, rtTex, stgTex, 96, 64, &pxRight);
    /* Left: 50% red (128) + 50% blue (128), alpha=128; Right: pure green (0,255,0,255) untouched by stencil & far depth */
    BOOL leftOk  = PixelNearBgra(pxLeft,  128, 0, 128, 128, 4);
    BOOL rightOk = PixelNearBgra(pxRight, 0, 255, 0, 255, 2);

    if (ctx1) ID3D11DeviceContext1_Release(ctx1);
    ID3D11Buffer_Release(vbNear);
    ID3D11Buffer_Release(vbBase); ID3D11Buffer_Release(vbLeft);
    ID3D11Buffer_Release(vbRight); ID3D11Buffer_Release(vbFar);
    ID3D11Buffer_Release(cbBig); ID3D11Buffer_Release(cbSmall);
    ID3D11DepthStencilState_Release(dsWrite); ID3D11DepthStencilState_Release(dsTest);
    ID3D11BlendState_Release(blendAlpha); ID3D11RasterizerState_Release(rsState);
    ID3D11InputLayout_Release(il); ID3D11VertexShader_Release(vs); ID3D11PixelShader_Release(ps);
    ID3D11DepthStencilView_Release(dsv); ID3D11Texture2D_Release(dsTex);
    ID3D11RenderTargetView_Release(rtv); ID3D11Texture2D_Release(rtTex); ID3D11Texture2D_Release(stgTex);

    printf("[FULL-2/6] Geometry/Blend/Depth/Stencil/CB1(%d)/TBDR-CB-Rename: left=0x%08X right=0x%08X -> %s\n",
           hasCb1, pxLeft, pxRight, (ok && leftOk && rightOk) ? "PASS" : "FAIL");
    return (ok && leftOk && rightOk);
}

/* =========================================================================
 * Test 3: 4096x4096 13-Mip UIF + 4096x4096 RT, 6-Face CubeMap, BC1/BC2/BC3
 * ========================================================================= */

static void FillSolidBc1Block(uint8_t Out[8], uint16_t Rgb565)
{
    Out[0] = (uint8_t)(Rgb565 & 0xFFu); Out[1] = (uint8_t)(Rgb565 >> 8);
    Out[2] = Out[0]; Out[3] = Out[1];
    Out[4] = Out[5] = Out[6] = Out[7] = 0u;
}

static void FillSolidBc2Block(uint8_t Out[16], uint8_t Alpha4, uint16_t Rgb565)
{
    uint8_t aByte = (uint8_t)((Alpha4 & 0xFu) | ((Alpha4 & 0xFu) << 4));
    memset(Out, aByte, 8);
    FillSolidBc1Block(Out + 8, Rgb565);
}

static void FillSolidBc3Block(uint8_t Out[16], uint8_t Alpha8, uint16_t Rgb565)
{
    Out[0] = Alpha8; Out[1] = Alpha8;
    memset(Out + 2, 0, 6);
    FillSolidBc1Block(Out + 8, Rgb565);
}

static BOOL Test4096CubeAndBc(ID3D11Device *Dev, ID3D11DeviceContext *Ctx)
{
    ID3D11VertexShader *vsTex = NULL, *vsCube = NULL;
    ID3D11PixelShader  *psTex = NULL, *psCube = NULL;
    ID3D11InputLayout  *ilTex = NULL, *ilCube = NULL;
    ID3D11SamplerState *sampPt = NULL;
    ID3D11RasterizerState *rsNoCull = NULL;

    if (FAILED(ID3D11Device_CreateVertexShader(Dev, g_VsFullTexDxbc, sizeof(g_VsFullTexDxbc), NULL, &vsTex)) ||
        FAILED(ID3D11Device_CreatePixelShader(Dev, g_PsFullTexDxbc, sizeof(g_PsFullTexDxbc), NULL, &psTex)) ||
        FAILED(ID3D11Device_CreateVertexShader(Dev, g_VsFullCubeDxbc, sizeof(g_VsFullCubeDxbc), NULL, &vsCube)) ||
        FAILED(ID3D11Device_CreatePixelShader(Dev, g_PsFullCubeDxbc, sizeof(g_PsFullCubeDxbc), NULL, &psCube))) {
        printf("[FULL-3] FAIL: Create tex/cube shaders\n");
        return FALSE;
    }

    static const D3D11_INPUT_ELEMENT_DESC texElems[2] = {
        { "POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0,  0, D3D11_INPUT_PER_VERTEX_DATA, 0 },
        { "TEXCOORD", 0, DXGI_FORMAT_R32G32_FLOAT,    0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0 },
    };
    static const D3D11_INPUT_ELEMENT_DESC cubeElems[2] = {
        { "POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0,  0, D3D11_INPUT_PER_VERTEX_DATA, 0 },
        { "TEXCOORD", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0 },
    };
    ID3D11Device_CreateInputLayout(Dev, texElems, 2, g_VsFullTexDxbc, sizeof(g_VsFullTexDxbc), &ilTex);
    ID3D11Device_CreateInputLayout(Dev, cubeElems, 2, g_VsFullCubeDxbc, sizeof(g_VsFullCubeDxbc), &ilCube);

    D3D11_SAMPLER_DESC sd;
    memset(&sd, 0, sizeof(sd));
    sd.Filter = D3D11_FILTER_MIN_MAG_MIP_POINT;
    sd.AddressU = sd.AddressV = sd.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
    sd.MaxLOD = D3D11_FLOAT32_MAX;
    ID3D11Device_CreateSamplerState(Dev, &sd, &sampPt);

    D3D11_RASTERIZER_DESC rsd;
    memset(&rsd, 0, sizeof(rsd));
    rsd.FillMode = D3D11_FILL_SOLID; rsd.CullMode = D3D11_CULL_NONE; rsd.DepthClipEnable = TRUE;
    ID3D11Device_CreateRasterizerState(Dev, &rsd, &rsNoCull);

    static const POS_UV_VERT fullQuad[6] = {
        { -1.0f,  1.0f, 0.5f, 0.0f, 0.0f },
        {  1.0f,  1.0f, 0.5f, 1.0f, 0.0f },
        { -1.0f, -1.0f, 0.5f, 0.0f, 1.0f },
        { -1.0f, -1.0f, 0.5f, 0.0f, 1.0f },
        {  1.0f,  1.0f, 0.5f, 1.0f, 0.0f },
        {  1.0f, -1.0f, 0.5f, 1.0f, 1.0f },
    };
    ID3D11Buffer *vbQuad = CreateSimpleBuffer(Dev, D3D11_BIND_VERTEX_BUFFER, D3D11_USAGE_DEFAULT, 0, fullQuad, sizeof(fullQuad));
    UINT stride = sizeof(POS_UV_VERT), offset = 0;

    /* --- 3a. 4096x4096 13-mip UIF texture + 4096x4096 RT --- */
    BOOL ok4096 = FALSE;
    {
        ID3D11Texture2D *tex4k = NULL, *rt4k = NULL, *stg4k = NULL;
        ID3D11ShaderResourceView *srv4k = NULL;
        ID3D11RenderTargetView *rtv4k = NULL;

        D3D11_TEXTURE2D_DESC td;
        memset(&td, 0, sizeof(td));
        td.Width = 4096; td.Height = 4096; td.MipLevels = 13; td.ArraySize = 1;
        td.Format = DXGI_FORMAT_B8G8R8A8_UNORM; td.SampleDesc.Count = 1;
        td.Usage = D3D11_USAGE_DEFAULT; td.BindFlags = D3D11_BIND_SHADER_RESOURCE;

        if (SUCCEEDED(ID3D11Device_CreateTexture2D(Dev, &td, NULL, &tex4k)) &&
            SUCCEEDED(ID3D11Device_CreateShaderResourceView(Dev, (ID3D11Resource *)tex4k, NULL, &srv4k)) &&
            CreateRtAndStaging(Dev, 4096, 4096, DXGI_FORMAT_B8G8R8A8_UNORM, 0, &rt4k, &rtv4k, &stg4k)) {
            /* Upload distinct 16x16 patches at TL (red) and far BR (4080,4080 teal) via sub-box UpdateSubresource */
            uint32_t patchTL[16 * 16], patchBR[16 * 16];
            for (int i = 0; i < 256; ++i) {
                patchTL[i] = 0xFFE02040u; /* R=0xE0, G=0x20, B=0x40 */
                patchBR[i] = 0xFF10C0D0u; /* R=0x10, G=0xC0, B=0xD0 */
            }
            D3D11_BOX boxTL = { 0, 0, 0, 16, 16, 1 };
            D3D11_BOX boxBR = { 4080, 4080, 0, 4096, 4096, 1 };
            ID3D11DeviceContext_UpdateSubresource(Ctx, (ID3D11Resource *)tex4k, 0, &boxTL, patchTL, 16 * 4, 0);
            ID3D11DeviceContext_UpdateSubresource(Ctx, (ID3D11Resource *)tex4k, 0, &boxBR, patchBR, 16 * 4, 0);

            D3D11_VIEWPORT vp4k = { 0.0f, 0.0f, 4096.0f, 4096.0f, 0.0f, 1.0f };
            ID3D11DeviceContext_RSSetViewports(Ctx, 1, &vp4k);
            ID3D11DeviceContext_RSSetState(Ctx, rsNoCull);
            ID3D11DeviceContext_OMSetRenderTargets(Ctx, 1, &rtv4k, NULL);
            ID3D11DeviceContext_OMSetBlendState(Ctx, NULL, NULL, 0xFFFFFFFFu);
            ID3D11DeviceContext_OMSetDepthStencilState(Ctx, NULL, 0);
            ID3D11DeviceContext_IASetInputLayout(Ctx, ilTex);
            ID3D11DeviceContext_IASetPrimitiveTopology(Ctx, D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
            ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &vbQuad, &stride, &offset);
            ID3D11DeviceContext_VSSetShader(Ctx, vsTex, NULL, 0);
            ID3D11DeviceContext_PSSetShader(Ctx, psTex, NULL, 0);
            ID3D11DeviceContext_PSSetShaderResources(Ctx, 0, 1, &srv4k);
            ID3D11DeviceContext_PSSetSamplers(Ctx, 0, 1, &sampPt);
            ID3D11DeviceContext_Draw(Ctx, 6, 0);

            uint32_t gotTL = 0, gotBR = 0;
            ID3D11DeviceContext_CopyResource(Ctx, (ID3D11Resource *)stg4k, (ID3D11Resource *)rt4k);
            D3D11_MAPPED_SUBRESOURCE m;
            if (SUCCEEDED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)stg4k, 0, D3D11_MAP_READ, 0, &m))) {
                gotTL = ((const uint32_t *)((const uint8_t *)m.pData + (size_t)8 * m.RowPitch))[8];
                gotBR = ((const uint32_t *)((const uint8_t *)m.pData + (size_t)4088 * m.RowPitch))[4088];
                ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)stg4k, 0);
                ok4096 = PixelNearBgra(gotTL, 0xE0, 0x20, 0x40, 0xFF, 2) &&
                         PixelNearBgra(gotBR, 0x10, 0xC0, 0xD0, 0xFF, 2);
            }
            printf("[FULL-3a] 4096x4096 13-mip UIF + 4096^2 RT: TL=0x%08X BR=0x%08X -> %s\n",
                   gotTL, gotBR, ok4096 ? "PASS" : "FAIL");
        }
        ID3D11ShaderResourceView *nullSrv = NULL;
        ID3D11DeviceContext_PSSetShaderResources(Ctx, 0, 1, &nullSrv);
        if (srv4k) ID3D11ShaderResourceView_Release(srv4k);
        if (tex4k) ID3D11Texture2D_Release(tex4k);
        if (rtv4k) ID3D11RenderTargetView_Release(rtv4k);
        if (rt4k)  ID3D11Texture2D_Release(rt4k);
        if (stg4k) ID3D11Texture2D_Release(stg4k);
    }

    /* --- 3b. 6-face TextureCube --- */
    BOOL okCube = TRUE;
    {
        static const uint32_t faceCols[6] = {
            0xFFFF0000u, /* +X: Red     */
            0xFF00FF00u, /* -X: Green   */
            0xFF0000FFu, /* +Y: Blue    */
            0xFFFFFF00u, /* -Y: Yellow  */
            0xFFFF00FFu, /* +Z: Magenta */
            0xFF00FFFFu, /* -Z: Cyan    */
        };
        static const float faceDirs[6][3] = {
            {  1.0f,  0.0f,  0.0f },
            { -1.0f,  0.0f,  0.0f },
            {  0.0f,  1.0f,  0.0f },
            {  0.0f, -1.0f,  0.0f },
            {  0.0f,  0.0f,  1.0f },
            {  0.0f,  0.0f, -1.0f },
        };
        uint32_t faceBufs[6][16 * 16];
        D3D11_SUBRESOURCE_DATA init[6];
        for (int f = 0; f < 6; ++f) {
            for (int i = 0; i < 256; ++i) faceBufs[f][i] = faceCols[f];
            init[f].pSysMem = faceBufs[f]; init[f].SysMemPitch = 16 * 4; init[f].SysMemSlicePitch = 0;
        }
        D3D11_TEXTURE2D_DESC cd;
        memset(&cd, 0, sizeof(cd));
        cd.Width = 16; cd.Height = 16; cd.MipLevels = 1; cd.ArraySize = 6;
        cd.Format = DXGI_FORMAT_B8G8R8A8_UNORM; cd.SampleDesc.Count = 1;
        cd.Usage = D3D11_USAGE_DEFAULT; cd.BindFlags = D3D11_BIND_SHADER_RESOURCE;
        cd.MiscFlags = D3D11_RESOURCE_MISC_TEXTURECUBE;

        ID3D11Texture2D *cubeTex = NULL, *rtC = NULL, *stgC = NULL;
        ID3D11ShaderResourceView *cubeSrv = NULL;
        ID3D11RenderTargetView *rtvC = NULL;

        if (SUCCEEDED(ID3D11Device_CreateTexture2D(Dev, &cd, init, &cubeTex)) &&
            SUCCEEDED(ID3D11Device_CreateShaderResourceView(Dev, (ID3D11Resource *)cubeTex, NULL, &cubeSrv)) &&
            CreateRtAndStaging(Dev, 64, 64, DXGI_FORMAT_B8G8R8A8_UNORM, 0, &rtC, &rtvC, &stgC)) {
            D3D11_VIEWPORT vp = { 0.0f, 0.0f, 64.0f, 64.0f, 0.0f, 1.0f };
            ID3D11DeviceContext_RSSetViewports(Ctx, 1, &vp);
            ID3D11DeviceContext_OMSetRenderTargets(Ctx, 1, &rtvC, NULL);
            ID3D11DeviceContext_IASetInputLayout(Ctx, ilCube);
            ID3D11DeviceContext_VSSetShader(Ctx, vsCube, NULL, 0);
            ID3D11DeviceContext_PSSetShader(Ctx, psCube, NULL, 0);
            ID3D11DeviceContext_PSSetShaderResources(Ctx, 0, 1, &cubeSrv);
            ID3D11DeviceContext_PSSetSamplers(Ctx, 0, 1, &sampPt);

            for (int f = 0; f < 6; ++f) {
                POS_CUBE_VERT q[6] = {
                    { -1.0f,  1.0f, 0.5f, faceDirs[f][0], faceDirs[f][1], faceDirs[f][2] },
                    {  1.0f,  1.0f, 0.5f, faceDirs[f][0], faceDirs[f][1], faceDirs[f][2] },
                    { -1.0f, -1.0f, 0.5f, faceDirs[f][0], faceDirs[f][1], faceDirs[f][2] },
                    { -1.0f, -1.0f, 0.5f, faceDirs[f][0], faceDirs[f][1], faceDirs[f][2] },
                    {  1.0f,  1.0f, 0.5f, faceDirs[f][0], faceDirs[f][1], faceDirs[f][2] },
                    {  1.0f, -1.0f, 0.5f, faceDirs[f][0], faceDirs[f][1], faceDirs[f][2] },
                };
                ID3D11Buffer *vb = CreateSimpleBuffer(Dev, D3D11_BIND_VERTEX_BUFFER, D3D11_USAGE_DEFAULT, 0, q, sizeof(q));
                UINT cs = sizeof(POS_CUBE_VERT), co = 0;
                ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &vb, &cs, &co);
                ID3D11DeviceContext_Draw(Ctx, 6, 0);
                uint32_t got = 0;
                ReadPixelBgra(Ctx, rtC, stgC, 32, 32, &got);
                ID3D11Buffer_Release(vb);
                if (got != faceCols[f]) {
                    printf("[FULL-3b] FAIL: Cube face %d got=0x%08X exp=0x%08X\n", f, got, faceCols[f]);
                    okCube = FALSE;
                }
            }
        } else {
            okCube = FALSE;
        }
        ID3D11ShaderResourceView *nullSrv = NULL;
        ID3D11DeviceContext_PSSetShaderResources(Ctx, 0, 1, &nullSrv);
        if (cubeSrv) ID3D11ShaderResourceView_Release(cubeSrv);
        if (cubeTex) ID3D11Texture2D_Release(cubeTex);
        if (rtvC) ID3D11RenderTargetView_Release(rtvC);
        if (rtC)  ID3D11Texture2D_Release(rtC);
        if (stgC) ID3D11Texture2D_Release(stgC);
        printf("[FULL-3b] 6-Face TextureCube: %s\n", okCube ? "PASS" : "FAIL");
    }

    /* --- 3c. BC1, BC2, BC3 7-mip (64x64..1x1) textures --- */
    BOOL okBc = TRUE;
    {
        static const DXGI_FORMAT bcFmts[3] = {
            DXGI_FORMAT_BC1_UNORM, DXGI_FORMAT_BC2_UNORM, DXGI_FORMAT_BC3_UNORM
        };
        static const uint16_t bcRgb565[3] = { 0xF800u, 0x07E0u, 0x001Fu }; /* R, G, B */
        static const uint8_t  bcExp[3][4] = {
            { 255, 0, 0, 255 },
            { 0, 255, 0, 0x88 },
            { 0, 0, 255, 0xC0 },
        };

        ID3D11Texture2D *rtB = NULL, *stgB = NULL;
        ID3D11RenderTargetView *rtvB = NULL;
        if (!CreateRtAndStaging(Dev, 64, 64, DXGI_FORMAT_B8G8R8A8_UNORM, 0, &rtB, &rtvB, &stgB)) {
            okBc = FALSE;
            goto bc_done;
        }
        D3D11_VIEWPORT vp = { 0.0f, 0.0f, 64.0f, 64.0f, 0.0f, 1.0f };
        ID3D11DeviceContext_RSSetViewports(Ctx, 1, &vp);
        ID3D11DeviceContext_OMSetRenderTargets(Ctx, 1, &rtvB, NULL);
        ID3D11DeviceContext_IASetInputLayout(Ctx, ilTex);
        ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &vbQuad, &stride, &offset);
        ID3D11DeviceContext_VSSetShader(Ctx, vsTex, NULL, 0);
        ID3D11DeviceContext_PSSetShader(Ctx, psTex, NULL, 0);
        ID3D11DeviceContext_PSSetSamplers(Ctx, 0, 1, &sampPt);

        for (int b = 0; b < 3; ++b) {
            UINT blkBytes = (b == 0) ? 8u : 16u;
            uint8_t *mipMem[7];
            D3D11_SUBRESOURCE_DATA init[7];
            for (int m = 0; m < 7; ++m) {
                UINT mw = (64u >> m) ? (64u >> m) : 1u;
                UINT bx = (mw + 3u) / 4u;
                UINT totalBlks = bx * bx;
                mipMem[m] = (uint8_t *)malloc((size_t)totalBlks * blkBytes);
                for (UINT k = 0; k < totalBlks; ++k) {
                    if (b == 0) FillSolidBc1Block(mipMem[m] + (size_t)k * 8u, bcRgb565[b]);
                    else if (b == 1) FillSolidBc2Block(mipMem[m] + (size_t)k * 16u, 8u, bcRgb565[b]);
                    else FillSolidBc3Block(mipMem[m] + (size_t)k * 16u, 0xC0u, bcRgb565[b]);
                }
                init[m].pSysMem = mipMem[m];
                init[m].SysMemPitch = bx * blkBytes;
                init[m].SysMemSlicePitch = 0;
            }

            D3D11_TEXTURE2D_DESC td;
            memset(&td, 0, sizeof(td));
            td.Width = 64; td.Height = 64; td.MipLevels = 7; td.ArraySize = 1;
            td.Format = bcFmts[b]; td.SampleDesc.Count = 1;
            td.Usage = D3D11_USAGE_DEFAULT; td.BindFlags = D3D11_BIND_SHADER_RESOURCE;

            ID3D11Texture2D *bcTex = NULL;
            ID3D11ShaderResourceView *bcSrv = NULL;
            if (SUCCEEDED(ID3D11Device_CreateTexture2D(Dev, &td, init, &bcTex)) &&
                SUCCEEDED(ID3D11Device_CreateShaderResourceView(Dev, (ID3D11Resource *)bcTex, NULL, &bcSrv))) {
                ID3D11DeviceContext_PSSetShaderResources(Ctx, 0, 1, &bcSrv);
                ID3D11DeviceContext_Draw(Ctx, 6, 0);
                uint32_t got = 0;
                ReadPixelBgra(Ctx, rtB, stgB, 32, 32, &got);
                if (!PixelNearBgra(got, bcExp[b][0], bcExp[b][1], bcExp[b][2], bcExp[b][3], 4)) {
                    printf("[FULL-3c] FAIL: BC%d got=0x%08X\n", b + 1, got);
                    okBc = FALSE;
                }
            } else {
                okBc = FALSE;
            }
            ID3D11ShaderResourceView *nullSrv = NULL;
            ID3D11DeviceContext_PSSetShaderResources(Ctx, 0, 1, &nullSrv);
            if (bcSrv) ID3D11ShaderResourceView_Release(bcSrv);
            if (bcTex) ID3D11Texture2D_Release(bcTex);
            for (int m = 0; m < 7; ++m) free(mipMem[m]);
        }

bc_done:
        if (rtvB) ID3D11RenderTargetView_Release(rtvB);
        if (rtB)  ID3D11Texture2D_Release(rtB);
        if (stgB) ID3D11Texture2D_Release(stgB);
        printf("[FULL-3c] BC1/BC2/BC3 7-mip UIF Sampling: %s\n", okBc ? "PASS" : "FAIL");
    }

    ID3D11Buffer_Release(vbQuad);
    ID3D11RasterizerState_Release(rsNoCull);
    ID3D11SamplerState_Release(sampPt);
    ID3D11InputLayout_Release(ilTex); ID3D11InputLayout_Release(ilCube);
    ID3D11VertexShader_Release(vsTex); ID3D11PixelShader_Release(psTex);
    ID3D11VertexShader_Release(vsCube); ID3D11PixelShader_Release(psCube);
    return (ok4096 && okCube && okBc);
}

/* =========================================================================
 * Test 4: Cross-Process D3D11_RESOURCE_MISC_SHARED UIF Surface Roundtrip
 * ========================================================================= */

static int RunSharedChildProcess(LPCWSTR EventName)
{
    ID3D11Device *dev = NULL;
    ID3D11DeviceContext *ctx = NULL;
    if (!CreateHardwareDevice(&dev, &ctx, NULL, NULL)) {
        return 10;
    }

    ID3D11Texture2D *sharedTex = NULL;
    ID3D11RenderTargetView *rtv = NULL;
    if (!CreateRtAndStaging(dev, 64, 64, DXGI_FORMAT_B8G8R8A8_UNORM,
                            D3D11_RESOURCE_MISC_SHARED, &sharedTex, &rtv, NULL)) {
        return 11;
    }

    /* Render distinct teal color (R=0x22, G=0xCC, B=0x88, A=0xFF) into shared UIF surface */
    float teal[4] = { 0x22 / 255.0f, 0xCC / 255.0f, 0x88 / 255.0f, 1.0f };
    ID3D11DeviceContext_ClearRenderTargetView(ctx, rtv, teal);
    ID3D11DeviceContext_Flush(ctx);

    IDXGIResource *dxgiRes = NULL;
    HANDLE hShared = NULL;
    if (FAILED(ID3D11Texture2D_QueryInterface(sharedTex, &kIidIdxgiResource, (void **)&dxgiRes)) ||
        FAILED(IDXGIResource_GetSharedHandle(dxgiRes, &hShared)) || !hShared) {
        return 12;
    }
    IDXGIResource_Release(dxgiRes);

    /* Ensure GPU work completes before parent samples it */
    D3D11_QUERY_DESC qd = { D3D11_QUERY_EVENT, 0 };
    ID3D11Query *evQ = NULL;
    if (SUCCEEDED(ID3D11Device_CreateQuery(dev, &qd, &evQ))) {
        ID3D11DeviceContext_End(ctx, (ID3D11Asynchronous *)evQ);
        BOOL done = FALSE;
        while (ID3D11DeviceContext_GetData(ctx, (ID3D11Asynchronous *)evQ, &done, sizeof(done), 0) == S_FALSE) {
            Sleep(1);
        }
        ID3D11Query_Release(evQ);
    }

    char outLine[64];
    int outLen = sprintf_s(outLine, sizeof(outLine), "SHARED_HANDLE=0x%llX\n",
                           (unsigned long long)(ULONG_PTR)hShared);
    if (outLen > 0) {
        DWORD written = 0;
        WriteFile(GetStdHandle(STD_OUTPUT_HANDLE), outLine, (DWORD)outLen, &written, NULL);
    }

    HANDLE hEv = OpenEventW(SYNCHRONIZE, FALSE, EventName);
    if (hEv) {
        WaitForSingleObject(hEv, 15000);
        CloseHandle(hEv);
    }

    ID3D11RenderTargetView_Release(rtv);
    ID3D11Texture2D_Release(sharedTex);
    ID3D11DeviceContext_Release(ctx);
    ID3D11Device_Release(dev);
    return 0;
}

static BOOL TestCrossProcessSharedSurface(ID3D11Device *Dev, ID3D11DeviceContext *Ctx)
{
    WCHAR exePath[MAX_PATH];
    if (!GetModuleFileNameW(NULL, exePath, MAX_PATH)) return FALSE;

    WCHAR evName[64];
    swprintf_s(evName, 64, L"Local\\Vc7SharedDone_%lu", (unsigned long)GetCurrentProcessId());
    HANDLE hDoneEv = CreateEventW(NULL, TRUE, FALSE, evName);
    if (!hDoneEv) return FALSE;

    SECURITY_ATTRIBUTES sa = { sizeof(sa), NULL, TRUE };
    HANDLE hPipeRd = NULL, hPipeWr = NULL;
    if (!CreatePipe(&hPipeRd, &hPipeWr, &sa, 0)) {
        CloseHandle(hDoneEv);
        return FALSE;
    }
    SetHandleInformation(hPipeRd, HANDLE_FLAG_INHERIT, 0);

    WCHAR cmdLine[MAX_PATH + 128];
    swprintf_s(cmdLine, MAX_PATH + 128, L"\"%s\" --shared-child %s", exePath, evName);

    STARTUPINFOW si;
    PROCESS_INFORMATION pi;
    memset(&si, 0, sizeof(si));
    memset(&pi, 0, sizeof(pi));
    si.cb = sizeof(si);
    si.dwFlags = STARTF_USESTDHANDLES;
    si.hStdOutput = hPipeWr;
    si.hStdError  = hPipeWr;

    if (!CreateProcessW(NULL, cmdLine, NULL, NULL, TRUE, 0, NULL, NULL, &si, &pi)) {
        CloseHandle(hPipeRd); CloseHandle(hPipeWr); CloseHandle(hDoneEv);
        printf("[FULL-4/6] FAIL: CreateProcessW(--shared-child) err=%lu\n", (unsigned long)GetLastError());
        return FALSE;
    }
    CloseHandle(hPipeWr);

    char buf[256];
    memset(buf, 0, sizeof(buf));
    DWORD totalRead = 0;
    while (totalRead + 1 < sizeof(buf)) {
        DWORD chunk = 0;
        if (!ReadFile(hPipeRd, buf + totalRead, (DWORD)(sizeof(buf) - 1 - totalRead), &chunk, NULL) || chunk == 0) {
            break;
        }
        totalRead += chunk;
        buf[totalRead] = '\0';
        if (strchr(buf, '\n') != NULL) {
            break;
        }
    }
    unsigned long long handleVal = 0;
    const char *tag = strstr(buf, "SHARED_HANDLE=0x");
    if (tag) {
        handleVal = strtoull(tag + 16, NULL, 16);
    }
    CloseHandle(hPipeRd);

    BOOL ok = FALSE;
    uint32_t gotPx = 0;
    if (handleVal != 0) {
        ID3D11Texture2D *openedTex = NULL;
        HRESULT hr = ID3D11Device_OpenSharedResource(
            Dev, (HANDLE)(ULONG_PTR)handleVal, &kIidId3d11Texture2D, (void **)&openedTex);
        if (SUCCEEDED(hr) && openedTex) {
            ID3D11ShaderResourceView *srv = NULL;
            ID3D11Texture2D *rtTex = NULL, *stgTex = NULL;
            ID3D11RenderTargetView *rtv = NULL;
            ID3D11VertexShader *vs = NULL;
            ID3D11PixelShader *ps = NULL;
            ID3D11InputLayout *il = NULL;
            ID3D11SamplerState *samp = NULL;

            static const D3D11_INPUT_ELEMENT_DESC elems[2] = {
                { "POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0,  0, D3D11_INPUT_PER_VERTEX_DATA, 0 },
                { "TEXCOORD", 0, DXGI_FORMAT_R32G32_FLOAT,    0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0 },
            };
            static const POS_UV_VERT q[6] = {
                { -1.0f,  1.0f, 0.5f, 0.0f, 0.0f }, { 1.0f,  1.0f, 0.5f, 1.0f, 0.0f },
                { -1.0f, -1.0f, 0.5f, 0.0f, 1.0f }, { -1.0f, -1.0f, 0.5f, 0.0f, 1.0f },
                {  1.0f,  1.0f, 0.5f, 1.0f, 0.0f }, { 1.0f, -1.0f, 0.5f, 1.0f, 1.0f },
            };
            ID3D11Buffer *vb = CreateSimpleBuffer(Dev, D3D11_BIND_VERTEX_BUFFER, D3D11_USAGE_DEFAULT, 0, q, sizeof(q));
            D3D11_SAMPLER_DESC sd;
            memset(&sd, 0, sizeof(sd));
            sd.Filter = D3D11_FILTER_MIN_MAG_MIP_POINT;
            sd.AddressU = sd.AddressV = sd.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
            sd.MaxLOD = D3D11_FLOAT32_MAX;

            if (SUCCEEDED(ID3D11Device_CreateShaderResourceView(Dev, (ID3D11Resource *)openedTex, NULL, &srv)) &&
                CreateRtAndStaging(Dev, 64, 64, DXGI_FORMAT_B8G8R8A8_UNORM, 0, &rtTex, &rtv, &stgTex) &&
                SUCCEEDED(ID3D11Device_CreateVertexShader(Dev, g_VsFullTexDxbc, sizeof(g_VsFullTexDxbc), NULL, &vs)) &&
                SUCCEEDED(ID3D11Device_CreatePixelShader(Dev, g_PsFullTexDxbc, sizeof(g_PsFullTexDxbc), NULL, &ps)) &&
                SUCCEEDED(ID3D11Device_CreateInputLayout(Dev, elems, 2, g_VsFullTexDxbc, sizeof(g_VsFullTexDxbc), &il)) &&
                SUCCEEDED(ID3D11Device_CreateSamplerState(Dev, &sd, &samp))) {
                D3D11_VIEWPORT vp = { 0.0f, 0.0f, 64.0f, 64.0f, 0.0f, 1.0f };
                UINT st = sizeof(POS_UV_VERT), of = 0;
                ID3D11DeviceContext_RSSetViewports(Ctx, 1, &vp);
                ID3D11DeviceContext_OMSetRenderTargets(Ctx, 1, &rtv, NULL);
                ID3D11DeviceContext_OMSetBlendState(Ctx, NULL, NULL, 0xFFFFFFFFu);
                ID3D11DeviceContext_OMSetDepthStencilState(Ctx, NULL, 0);
                ID3D11DeviceContext_IASetInputLayout(Ctx, il);
                ID3D11DeviceContext_IASetPrimitiveTopology(Ctx, D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
                ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &vb, &st, &of);
                ID3D11DeviceContext_VSSetShader(Ctx, vs, NULL, 0);
                ID3D11DeviceContext_PSSetShader(Ctx, ps, NULL, 0);
                ID3D11DeviceContext_PSSetShaderResources(Ctx, 0, 1, &srv);
                ID3D11DeviceContext_PSSetSamplers(Ctx, 0, 1, &samp);
                ID3D11DeviceContext_Draw(Ctx, 6, 0);
                if (ReadPixelBgra(Ctx, rtTex, stgTex, 32, 32, &gotPx)) {
                    ok = PixelNearBgra(gotPx, 0x22, 0xCC, 0x88, 0xFF, 2);
                }
            }
            ID3D11ShaderResourceView *nullSrv = NULL;
            ID3D11DeviceContext_PSSetShaderResources(Ctx, 0, 1, &nullSrv);
            if (samp) ID3D11SamplerState_Release(samp);
            if (il)   ID3D11InputLayout_Release(il);
            if (ps)   ID3D11PixelShader_Release(ps);
            if (vs)   ID3D11VertexShader_Release(vs);
            if (vb)   ID3D11Buffer_Release(vb);
            if (rtv)  ID3D11RenderTargetView_Release(rtv);
            if (rtTex) ID3D11Texture2D_Release(rtTex);
            if (stgTex) ID3D11Texture2D_Release(stgTex);
            if (srv)  ID3D11ShaderResourceView_Release(srv);
            ID3D11Texture2D_Release(openedTex);
        }
    }

    SetEvent(hDoneEv);
    WaitForSingleObject(pi.hProcess, 10000);
    DWORD exitCode = 1;
    GetExitCodeProcess(pi.hProcess, &exitCode);
    CloseHandle(pi.hProcess);
    CloseHandle(pi.hThread);
    CloseHandle(hDoneEv);

    printf("[FULL-4/6] Cross-Process OpenSharedResource UIF TMU sample: h=0x%llX px=0x%08X childExit=%lu -> %s\n",
           handleVal, gotPx, (unsigned long)exitCode, (ok && exitCode == 0) ? "PASS" : "FAIL");
    return (ok && exitCode == 0);
}

/* =========================================================================
 * Test 5: Warm Shader-Cache Child-Process Roundtrip
 * ========================================================================= */

static int RunCacheChildProcess(void)
{
    ID3D11Device *dev = NULL;
    ID3D11DeviceContext *ctx = NULL;
    if (!CreateHardwareDevice(&dev, &ctx, NULL, NULL)) {
        return 20;
    }
    BOOL ok = TestGeometryBlendDepthStencilCb(dev, ctx);
    ID3D11DeviceContext_Release(ctx);
    ID3D11Device_Release(dev);
    return ok ? 0 : 21;
}

static BOOL TestWarmShaderCacheChild(void)
{
    WCHAR exePath[MAX_PATH];
    if (!GetModuleFileNameW(NULL, exePath, MAX_PATH)) return FALSE;
    WCHAR cmdLine[MAX_PATH + 64];
    swprintf_s(cmdLine, MAX_PATH + 64, L"\"%s\" --cache-child", exePath);

    STARTUPINFOW si;
    PROCESS_INFORMATION pi;
    memset(&si, 0, sizeof(si));
    memset(&pi, 0, sizeof(pi));
    si.cb = sizeof(si);
    if (!CreateProcessW(NULL, cmdLine, NULL, NULL, FALSE, 0, NULL, NULL, &si, &pi)) {
        printf("[FULL-5/6] FAIL: CreateProcessW(--cache-child) err=%lu\n", (unsigned long)GetLastError());
        return FALSE;
    }
    WaitForSingleObject(pi.hProcess, 15000);
    DWORD exitCode = 1;
    GetExitCodeProcess(pi.hProcess, &exitCode);
    CloseHandle(pi.hProcess);
    CloseHandle(pi.hThread);

    printf("[FULL-5/6] Warm D3DDDI ShaderCache Child Process: exit=%lu -> %s\n",
           (unsigned long)exitCode, (exitCode == 0) ? "PASS" : "FAIL");
    return (exitCode == 0);
}

/* =========================================================================
 * Test 6: 300-Frame IDXGISwapChain1::Present(1, 0) VSync Pacing (~60 fps)
 * ========================================================================= */

static LRESULT CALLBACK TestWndProc(HWND hWnd, UINT msg, WPARAM wp, LPARAM lp)
{
    return DefWindowProcW(hWnd, msg, wp, lp);
}

static BOOL TestSwapChain300Frames(ID3D11Device *Dev, ID3D11DeviceContext *Ctx)
{
    WNDCLASSW wc;
    memset(&wc, 0, sizeof(wc));
    wc.lpfnWndProc   = TestWndProc;
    wc.hInstance     = GetModuleHandleW(NULL);
    wc.lpszClassName = L"Vc7D3d11FullSwapWnd";
    RegisterClassW(&wc);

    HWND hWnd = CreateWindowExW(
        0, wc.lpszClassName, L"RasPutWin VC7 D3D11 60fps Gate",
        WS_OVERLAPPEDWINDOW | WS_VISIBLE,
        80, 80, 320, 240, NULL, NULL, wc.hInstance, NULL);
    if (!hWnd) {
        printf("[FULL-6/6] FAIL: CreateWindowExW err=%lu\n", (unsigned long)GetLastError());
        return FALSE;
    }
    ShowWindow(hWnd, SW_SHOW);
    UpdateWindow(hWnd);

    IDXGIDevice *dxgiDev = NULL;
    IDXGIAdapter *adapter = NULL;
    IDXGIFactory2 *factory = NULL;
    IDXGISwapChain1 *sc = NULL;

    if (FAILED(ID3D11Device_QueryInterface(Dev, &kIidIdxgiDevice, (void **)&dxgiDev)) ||
        FAILED(IDXGIDevice_GetAdapter(dxgiDev, &adapter)) ||
        FAILED(IDXGIAdapter_GetParent(adapter, &kIidIdxgiFactory2, (void **)&factory))) {
        printf("[FULL-6/6] FAIL: Could not acquire IDXGIFactory2\n");
        DestroyWindow(hWnd);
        return FALSE;
    }

    DXGI_SWAP_CHAIN_DESC1 scd;
    memset(&scd, 0, sizeof(scd));
    scd.Width              = 320;
    scd.Height             = 240;
    scd.Format             = DXGI_FORMAT_B8G8R8A8_UNORM;
    scd.SampleDesc.Count   = 1;
    scd.BufferUsage        = DXGI_USAGE_RENDER_TARGET_OUTPUT;
    scd.BufferCount        = 3;
    scd.SwapEffect         = DXGI_SWAP_EFFECT_FLIP_DISCARD;
    scd.Scaling            = DXGI_SCALING_STRETCH;
    scd.AlphaMode          = DXGI_ALPHA_MODE_IGNORE;

    HRESULT hr = IDXGIFactory2_CreateSwapChainForHwnd(
        factory, (IUnknown *)Dev, hWnd, &scd, NULL, NULL, &sc);
    IDXGIFactory2_Release(factory);
    IDXGIAdapter_Release(adapter);
    IDXGIDevice_Release(dxgiDev);

    if (FAILED(hr) || !sc) {
        printf("[FULL-6/6] FAIL: CreateSwapChainForHwnd hr=0x%08lX\n", (unsigned long)hr);
        DestroyWindow(hWnd);
        return FALSE;
    }

    ID3D11VertexShader *vs = NULL;
    ID3D11PixelShader  *ps = NULL;
    ID3D11InputLayout  *il = NULL;
    ID3D11Device_CreateVertexShader(Dev, g_VsFullColorDxbc, sizeof(g_VsFullColorDxbc), NULL, &vs);
    ID3D11Device_CreatePixelShader(Dev, g_PsFullColorDxbc, sizeof(g_PsFullColorDxbc), NULL, &ps);
    static const D3D11_INPUT_ELEMENT_DESC elems[2] = {
        { "POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT,    0,  0, D3D11_INPUT_PER_VERTEX_DATA, 0 },
        { "COLOR",    0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0 },
    };
    ID3D11Device_CreateInputLayout(Dev, elems, 2, g_VsFullColorDxbc, sizeof(g_VsFullColorDxbc), &il);

    static const POS_COL_VERT tri[3] = {
        {  0.0f,  0.7f, 0.5f, 1.0f, 0.2f, 0.2f, 1.0f },
        {  0.7f, -0.7f, 0.5f, 0.2f, 1.0f, 0.2f, 1.0f },
        { -0.7f, -0.7f, 0.5f, 0.2f, 0.2f, 1.0f, 1.0f },
    };
    ID3D11Buffer *vb = CreateSimpleBuffer(Dev, D3D11_BIND_VERTEX_BUFFER, D3D11_USAGE_DEFAULT, 0, tri, sizeof(tri));
    float cbWhite[4] = { 1.0f, 1.0f, 1.0f, 1.0f };
    ID3D11Buffer *cb = CreateSimpleBuffer(Dev, D3D11_BIND_CONSTANT_BUFFER, D3D11_USAGE_DEFAULT, 0, cbWhite, 16);

    D3D11_VIEWPORT vp = { 0.0f, 0.0f, 320.0f, 240.0f, 0.0f, 1.0f };
    UINT stride = sizeof(POS_COL_VERT), off = 0;

    /* Measure unthrottled Present(0,0) throughput (30 frames) + warm up 10 VSync frames */
    LARGE_INTEGER qpf, t0, t1, tu0, tu1;
    LONGLONG p0ClearTicks = 0, p0PresTicks = 0;
    QueryPerformanceFrequency(&qpf);
    QueryPerformanceCounter(&tu0);
    for (int i = 0; i < 30; ++i) {
        LARGE_INTEGER tc0, tc1, tc2;
        QueryPerformanceCounter(&tc0);
        ID3D11Texture2D *bb = NULL;
        ID3D11RenderTargetView *rtv = NULL;
        if (SUCCEEDED(IDXGISwapChain1_GetBuffer(sc, 0, &kIidId3d11Texture2D, (void **)&bb))) {
            if (SUCCEEDED(ID3D11Device_CreateRenderTargetView(Dev, (ID3D11Resource *)bb, NULL, &rtv))) {
                float bg[4] = { 0.1f, 0.1f, 0.2f, 1.0f };
                ID3D11DeviceContext_ClearRenderTargetView(Ctx, rtv, bg);
                ID3D11RenderTargetView_Release(rtv);
            }
            ID3D11Texture2D_Release(bb);
        }
        QueryPerformanceCounter(&tc1);
        IDXGISwapChain1_Present(sc, 0, 0);
        QueryPerformanceCounter(&tc2);
        p0ClearTicks += (tc1.QuadPart - tc0.QuadPart);
        p0PresTicks  += (tc2.QuadPart - tc1.QuadPart);
    }
    QueryPerformanceCounter(&tu1);
    double unthrottledFps = 30.0 / ((double)(tu1.QuadPart - tu0.QuadPart) / (double)qpf.QuadPart);
    double p0ClrMs  = ((double)p0ClearTicks * 1000.0) / ((double)qpf.QuadPart * 30.0);
    double p0PresMs = ((double)p0PresTicks  * 1000.0) / ((double)qpf.QuadPart * 30.0);

    for (int i = 0; i < 10; ++i) {
        ID3D11Texture2D *bb = NULL;
        ID3D11RenderTargetView *rtv = NULL;
        if (SUCCEEDED(IDXGISwapChain1_GetBuffer(sc, 0, &kIidId3d11Texture2D, (void **)&bb))) {
            if (SUCCEEDED(ID3D11Device_CreateRenderTargetView(Dev, (ID3D11Resource *)bb, NULL, &rtv))) {
                float bg[4] = { 0.1f, 0.1f, 0.2f, 1.0f };
                ID3D11DeviceContext_ClearRenderTargetView(Ctx, rtv, bg);
                ID3D11RenderTargetView_Release(rtv);
            }
            ID3D11Texture2D_Release(bb);
        }
        IDXGISwapChain1_Present(sc, 1, 0);
    }

    QueryPerformanceCounter(&t0);

    const int kFrames = 300;
    BOOL presentOk = TRUE;
    HRESULT lastPresHr = S_OK;
    int occCount = 0;
    int recordedFrames = 0;
    int glitchGt25 = 0;
    double frameMs[300];
    LARGE_INTEGER tPrev = t0;
    LONGLONG drawTicks = 0, presentTicks = 0;
    for (int f = 0; f < kFrames; ++f) {
        LARGE_INTEGER td0, td1, tp1;
        MSG msg;
        while (PeekMessageW(&msg, NULL, 0, 0, PM_REMOVE)) {
            TranslateMessage(&msg);
            DispatchMessageW(&msg);
        }

        QueryPerformanceCounter(&td0);
        ID3D11Texture2D *bb = NULL;
        ID3D11RenderTargetView *rtv = NULL;
        hr = IDXGISwapChain1_GetBuffer(sc, 0, &kIidId3d11Texture2D, (void **)&bb);
        if (FAILED(hr) || !bb) { presentOk = FALSE; break; }
        hr = ID3D11Device_CreateRenderTargetView(Dev, (ID3D11Resource *)bb, NULL, &rtv);
        ID3D11Texture2D_Release(bb);
        if (FAILED(hr) || !rtv) { presentOk = FALSE; break; }

        float phase = (float)(f % 60) / 60.0f;
        float bg[4] = { 0.1f, 0.15f + 0.3f * phase, 0.35f, 1.0f };
        ID3D11DeviceContext_OMSetRenderTargets(Ctx, 1, &rtv, NULL);
        ID3D11DeviceContext_RSSetViewports(Ctx, 1, &vp);
        ID3D11DeviceContext_ClearRenderTargetView(Ctx, rtv, bg);
        ID3D11DeviceContext_OMSetBlendState(Ctx, NULL, NULL, 0xFFFFFFFFu);
        ID3D11DeviceContext_OMSetDepthStencilState(Ctx, NULL, 0);
        ID3D11DeviceContext_IASetInputLayout(Ctx, il);
        ID3D11DeviceContext_IASetPrimitiveTopology(Ctx, D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
        ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &vb, &stride, &off);
        ID3D11DeviceContext_VSSetShader(Ctx, vs, NULL, 0);
        ID3D11DeviceContext_PSSetShader(Ctx, ps, NULL, 0);
        ID3D11DeviceContext_PSSetConstantBuffers(Ctx, 0, 1, &cb);
        ID3D11DeviceContext_Draw(Ctx, 3, 0);
        ID3D11RenderTargetView_Release(rtv);
        QueryPerformanceCounter(&td1);

        hr = IDXGISwapChain1_Present(sc, 1, 0);
        QueryPerformanceCounter(&tp1);
        lastPresHr = hr;
        if (hr == DXGI_STATUS_OCCLUDED) occCount++;
        drawTicks    += (td1.QuadPart - td0.QuadPart);
        presentTicks += (tp1.QuadPart - td1.QuadPart);
        if (FAILED(hr)) { presentOk = FALSE; break; }

        double dtMs = ((double)(tp1.QuadPart - tPrev.QuadPart) * 1000.0) / (double)qpf.QuadPart;
        tPrev = tp1;
        frameMs[recordedFrames++] = dtMs;
        if (dtMs > 25.0) {
            glitchGt25++;
        }
    }

    QueryPerformanceCounter(&t1);
    double secs = (double)(t1.QuadPart - t0.QuadPart) / (double)qpf.QuadPart;
    double fps  = (secs > 0.0) ? ((double)kFrames / secs) : 0.0;
    double avgDrawMs    = ((double)drawTicks    * 1000.0) / ((double)qpf.QuadPart * (double)kFrames);
    double avgPresentMs = ((double)presentTicks * 1000.0) / ((double)qpf.QuadPart * (double)kFrames);
    double p50Ms = 0.0, p95Ms = 0.0, p99Ms = 0.0, maxMs = 0.0;
    if (recordedFrames > 0) {
        for (int i = 1; i < recordedFrames; ++i) {
            double v = frameMs[i];
            int j = i - 1;
            while (j >= 0 && frameMs[j] > v) {
                frameMs[j + 1] = frameMs[j];
                --j;
            }
            frameMs[j + 1] = v;
        }
        p50Ms = frameMs[((recordedFrames - 1) * 50) / 100];
        p95Ms = frameMs[((recordedFrames - 1) * 95) / 100];
        p99Ms = frameMs[((recordedFrames - 1) * 99) / 100];
        maxMs = frameMs[recordedFrames - 1];
    }
    BOOL fpsOk  = presentOk && (fps >= 55.0 && fps <= 63.0);

    ID3D11Buffer_Release(cb); ID3D11Buffer_Release(vb);
    ID3D11InputLayout_Release(il);
    ID3D11PixelShader_Release(ps); ID3D11VertexShader_Release(vs);
    IDXGISwapChain1_Release(sc);
    DestroyWindow(hWnd);

    printf("[FULL-6/6] 300-Frame IDXGISwapChain1 Present(1,0): %.2f s -> %.2f fps (p0=%.1ffps draw=%.2fms pres=%.2fms p50=%.2fms p95=%.2fms p99=%.2fms max=%.2fms glitch=%d p0clr=%.3fms p0pres=%.3fms hr=0x%08lX occ=%d, target 55..63) -> %s\n",
           secs, fps, unthrottledFps, avgDrawMs, avgPresentMs, p50Ms, p95Ms, p99Ms, maxMs, glitchGt25, p0ClrMs, p0PresMs, (unsigned long)lastPresHr, occCount, fpsOk ? "PASS" : "FAIL");
    return fpsOk;
}

/* =========================================================================
 * Test 7: Genuine FL 10_1 Gate (4x MSAA Resolve + ld2dms, D32FS8, 8-MRT, Texture3D)
 * ========================================================================= */

static BOOL PixelNearRgba(uint32_t Got, uint8_t ExpR, uint8_t ExpG, uint8_t ExpB, uint8_t ExpA, int Tol)
{
    int r = (int)(Got & 0xFFu);
    int g = (int)((Got >> 8) & 0xFFu);
    int b = (int)((Got >> 16) & 0xFFu);
    int a = (int)((Got >> 24) & 0xFFu);
    return (abs(r - (int)ExpR) <= Tol &&
            abs(g - (int)ExpG) <= Tol &&
            abs(b - (int)ExpB) <= Tol &&
            abs(a - (int)ExpA) <= Tol);
}

static BOOL TestFl10_1HardwareGates(ID3D11Device *Dev, ID3D11DeviceContext *Ctx)
{
    BOOL msaaResolveOk = FALSE;
    BOOL msaaLd2dmsOk  = FALSE;
    BOOL d32fs8Ok      = FALSE;
    BOOL mrt8Ok        = FALSE;
    BOOL tex3dOk       = FALSE;

    /* Common shaders & layouts */
    ID3D11VertexShader *vsCol = NULL, *vsTex = NULL;
    ID3D11PixelShader  *psCol = NULL, *psMsLoad = NULL, *psMrt8 = NULL, *psTex3d = NULL;
    ID3D11InputLayout  *ilCol = NULL, *ilTex = NULL;
    ID3D11SamplerState *sampPt = NULL;

    static const D3D11_INPUT_ELEMENT_DESC colElems[2] = {
        { "POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT,    0,  0, D3D11_INPUT_PER_VERTEX_DATA, 0 },
        { "COLOR",    0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0 },
    };
    static const D3D11_INPUT_ELEMENT_DESC texElems[2] = {
        { "POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0,  0, D3D11_INPUT_PER_VERTEX_DATA, 0 },
        { "TEXCOORD", 0, DXGI_FORMAT_R32G32_FLOAT,    0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0 },
    };
    static const POS_UV_VERT fullQuad[6] = {
        { -1.0f,  1.0f, 0.5f, 0.0f, 0.0f },
        {  1.0f,  1.0f, 0.5f, 1.0f, 0.0f },
        { -1.0f, -1.0f, 0.5f, 0.0f, 1.0f },
        {  1.0f,  1.0f, 0.5f, 1.0f, 0.0f },
        {  1.0f, -1.0f, 0.5f, 1.0f, 1.0f },
        { -1.0f, -1.0f, 0.5f, 0.0f, 1.0f },
    };
    ID3D11Buffer *vbFullUv = CreateSimpleBuffer(
        Dev, D3D11_BIND_VERTEX_BUFFER, D3D11_USAGE_DEFAULT, 0, fullQuad, sizeof(fullQuad));
    float cbWhite[4] = { 1.0f, 1.0f, 1.0f, 1.0f };
    ID3D11Buffer *cb = CreateSimpleBuffer(
        Dev, D3D11_BIND_CONSTANT_BUFFER, D3D11_USAGE_DEFAULT, 0, cbWhite, 16);

    D3D11_SAMPLER_DESC sd;
    memset(&sd, 0, sizeof(sd));
    sd.Filter = D3D11_FILTER_MIN_MAG_MIP_POINT;
    sd.AddressU = sd.AddressV = sd.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
    sd.MaxLOD = D3D11_FLOAT32_MAX;

    if (FAILED(ID3D11Device_CreateVertexShader(Dev, g_VsFullColorDxbc, sizeof(g_VsFullColorDxbc), NULL, &vsCol)) ||
        FAILED(ID3D11Device_CreatePixelShader(Dev, g_PsFullColorDxbc, sizeof(g_PsFullColorDxbc), NULL, &psCol)) ||
        FAILED(ID3D11Device_CreateVertexShader(Dev, g_VsFullTexDxbc, sizeof(g_VsFullTexDxbc), NULL, &vsTex)) ||
        FAILED(ID3D11Device_CreatePixelShader(Dev, g_PsMsaaLoadDxbc, sizeof(g_PsMsaaLoadDxbc), NULL, &psMsLoad)) ||
        FAILED(ID3D11Device_CreatePixelShader(Dev, g_PsMrt8Dxbc, sizeof(g_PsMrt8Dxbc), NULL, &psMrt8)) ||
        FAILED(ID3D11Device_CreatePixelShader(Dev, g_PsTex3dDxbc, sizeof(g_PsTex3dDxbc), NULL, &psTex3d)) ||
        FAILED(ID3D11Device_CreateInputLayout(Dev, colElems, 2, g_VsFullColorDxbc, sizeof(g_VsFullColorDxbc), &ilCol)) ||
        FAILED(ID3D11Device_CreateInputLayout(Dev, texElems, 2, g_VsFullTexDxbc, sizeof(g_VsFullTexDxbc), &ilTex)) ||
        FAILED(ID3D11Device_CreateSamplerState(Dev, &sd, &sampPt)) ||
        !vbFullUv || !cb) {
        printf("[FULL-7/7] FAIL: Could not create FL 10_1 test shaders/buffers\n");
        goto cleanup;
    }

    D3D11_VIEWPORT vp64 = { 0.0f, 0.0f, 64.0f, 64.0f, 0.0f, 1.0f };

    /* 7a. 4x MSAA Render + Hardware ResolveSubresource + Texture2DMS.Load (ld2dms) */
    {
        UINT q4 = 0;
        ID3D11Device_CheckMultisampleQualityLevels(Dev, DXGI_FORMAT_B8G8R8A8_UNORM, 4, &q4);
        D3D11_TEXTURE2D_DESC msd;
        memset(&msd, 0, sizeof(msd));
        msd.Width = 64; msd.Height = 64; msd.MipLevels = 1; msd.ArraySize = 1;
        msd.Format = DXGI_FORMAT_B8G8R8A8_UNORM;
        msd.SampleDesc.Count = 4;
        msd.Usage = D3D11_USAGE_DEFAULT;
        msd.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;

        ID3D11Texture2D *msTex = NULL, *resTex = NULL, *stgTex = NULL, *ldTex = NULL;
        ID3D11RenderTargetView *msRtv = NULL, *resRtv = NULL, *ldRtv = NULL;
        ID3D11ShaderResourceView *msSrv = NULL;
        static const POS_COL_VERT centerQuad[6] = {
            { -0.5f,  0.5f, 0.5f, 0.1f, 0.9f, 0.2f, 1.0f },
            {  0.5f,  0.5f, 0.5f, 0.1f, 0.9f, 0.2f, 1.0f },
            { -0.5f, -0.5f, 0.5f, 0.1f, 0.9f, 0.2f, 1.0f },
            {  0.5f,  0.5f, 0.5f, 0.1f, 0.9f, 0.2f, 1.0f },
            {  0.5f, -0.5f, 0.5f, 0.1f, 0.9f, 0.2f, 1.0f },
            { -0.5f, -0.5f, 0.5f, 0.1f, 0.9f, 0.2f, 1.0f },
        };
        ID3D11Buffer *vbCenter = CreateSimpleBuffer(
            Dev, D3D11_BIND_VERTEX_BUFFER, D3D11_USAGE_DEFAULT, 0, centerQuad, sizeof(centerQuad));

        if (q4 >= 1 && vbCenter &&
            SUCCEEDED(ID3D11Device_CreateTexture2D(Dev, &msd, NULL, &msTex)) &&
            SUCCEEDED(ID3D11Device_CreateRenderTargetView(Dev, (ID3D11Resource *)msTex, NULL, &msRtv)) &&
            SUCCEEDED(ID3D11Device_CreateShaderResourceView(Dev, (ID3D11Resource *)msTex, NULL, &msSrv)) &&
            CreateRtAndStaging(Dev, 64, 64, DXGI_FORMAT_B8G8R8A8_UNORM, 0, &resTex, &resRtv, &stgTex) &&
            CreateRtAndStaging(Dev, 64, 64, DXGI_FORMAT_B8G8R8A8_UNORM, 0, &ldTex, &ldRtv, NULL)) {
            float clearBlue[4] = { 0.1f, 0.2f, 0.8f, 1.0f };
            UINT stCol = sizeof(POS_COL_VERT), of0 = 0;
            ID3D11DeviceContext_OMSetRenderTargets(Ctx, 1, &msRtv, NULL);
            ID3D11DeviceContext_RSSetViewports(Ctx, 1, &vp64);
            ID3D11DeviceContext_ClearRenderTargetView(Ctx, msRtv, clearBlue);
            ID3D11DeviceContext_OMSetBlendState(Ctx, NULL, NULL, 0xFFFFFFFFu);
            ID3D11DeviceContext_OMSetDepthStencilState(Ctx, NULL, 0);
            ID3D11DeviceContext_IASetInputLayout(Ctx, ilCol);
            ID3D11DeviceContext_IASetPrimitiveTopology(Ctx, D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
            ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &vbCenter, &stCol, &of0);
            ID3D11DeviceContext_VSSetShader(Ctx, vsCol, NULL, 0);
            ID3D11DeviceContext_PSSetShader(Ctx, psCol, NULL, 0);
            ID3D11DeviceContext_PSSetConstantBuffers(Ctx, 0, 1, &cb);
            ID3D11DeviceContext_Draw(Ctx, 6, 0);

            /* Hardware ResolveSubresource (4x MSAA -> 1x) */
            ID3D11DeviceContext_ResolveSubresource(
                Ctx, (ID3D11Resource *)resTex, 0, (ID3D11Resource *)msTex, 0, DXGI_FORMAT_B8G8R8A8_UNORM);
            uint32_t resCtr = 0, resCor = 0;
            if (ReadPixelBgra(Ctx, resTex, stgTex, 32, 32, &resCtr) &&
                ReadPixelBgra(Ctx, resTex, stgTex, 4, 4, &resCor)) {
                msaaResolveOk = PixelNearBgra(resCtr, 26, 230, 51, 255, 6) &&
                                PixelNearBgra(resCor, 26, 51, 204, 255, 6);
            }

            /* Texture2DMS.Load (ld2dms) shader sampling of 4x MSAA texture */
            UINT stUv = sizeof(POS_UV_VERT);
            ID3D11DeviceContext_OMSetRenderTargets(Ctx, 1, &ldRtv, NULL);
            ID3D11DeviceContext_RSSetViewports(Ctx, 1, &vp64);
            ID3D11DeviceContext_IASetInputLayout(Ctx, ilTex);
            ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &vbFullUv, &stUv, &of0);
            ID3D11DeviceContext_VSSetShader(Ctx, vsTex, NULL, 0);
            ID3D11DeviceContext_PSSetShader(Ctx, psMsLoad, NULL, 0);
            ID3D11DeviceContext_PSSetShaderResources(Ctx, 0, 1, &msSrv);
            ID3D11DeviceContext_Draw(Ctx, 6, 0);
            ID3D11ShaderResourceView *nullSrv = NULL;
            ID3D11DeviceContext_PSSetShaderResources(Ctx, 0, 1, &nullSrv);

            uint32_t ldCtr = 0, ldCor = 0;
            if (ReadPixelBgra(Ctx, ldTex, stgTex, 32, 32, &ldCtr) &&
                ReadPixelBgra(Ctx, ldTex, stgTex, 4, 4, &ldCor)) {
                msaaLd2dmsOk = PixelNearBgra(ldCtr, 26, 230, 51, 255, 6) &&
                               PixelNearBgra(ldCor, 26, 51, 204, 255, 6);
            }
            printf("  [7a] 4x MSAA Resolve(ctr=0x%08X cor=0x%08X -> %s) + ld2dms(ctr=0x%08X cor=0x%08X -> %s)\n",
                   resCtr, resCor, msaaResolveOk ? "PASS" : "FAIL",
                   ldCtr, ldCor, msaaLd2dmsOk ? "PASS" : "FAIL");
        }
        if (vbCenter) ID3D11Buffer_Release(vbCenter);
        if (msSrv)  ID3D11ShaderResourceView_Release(msSrv);
        if (msRtv)  ID3D11RenderTargetView_Release(msRtv);
        if (msTex)  ID3D11Texture2D_Release(msTex);
        if (resRtv) ID3D11RenderTargetView_Release(resRtv);
        if (resTex) ID3D11Texture2D_Release(resTex);
        if (ldRtv)  ID3D11RenderTargetView_Release(ldRtv);
        if (ldTex)  ID3D11Texture2D_Release(ldTex);
        if (stgTex) ID3D11Texture2D_Release(stgTex);
    }

    /* 7b. Separate-Stencil DXGI_FORMAT_D32_FLOAT_S8X24_UINT Depth + Stencil Pass */
    {
        ID3D11Texture2D *rtTex = NULL, *stgTex = NULL, *dsTex = NULL;
        ID3D11RenderTargetView *rtv = NULL;
        ID3D11DepthStencilView *dsv = NULL;
        ID3D11DepthStencilState *dssWrite = NULL, *dssTest = NULL;

        D3D11_TEXTURE2D_DESC dsd;
        memset(&dsd, 0, sizeof(dsd));
        dsd.Width = 64; dsd.Height = 64; dsd.MipLevels = 1; dsd.ArraySize = 1;
        dsd.Format = DXGI_FORMAT_R32G8X24_TYPELESS;
        dsd.SampleDesc.Count = 1;
        dsd.Usage = D3D11_USAGE_DEFAULT;
        dsd.BindFlags = D3D11_BIND_DEPTH_STENCIL | D3D11_BIND_SHADER_RESOURCE;

        D3D11_DEPTH_STENCIL_VIEW_DESC dsvd;
        memset(&dsvd, 0, sizeof(dsvd));
        dsvd.Format = DXGI_FORMAT_D32_FLOAT_S8X24_UINT;
        dsvd.ViewDimension = D3D11_DSV_DIMENSION_TEXTURE2D;

        D3D11_DEPTH_STENCIL_DESC dsWriteDesc;
        memset(&dsWriteDesc, 0, sizeof(dsWriteDesc));
        dsWriteDesc.DepthEnable = TRUE;
        dsWriteDesc.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ALL;
        dsWriteDesc.DepthFunc = D3D11_COMPARISON_ALWAYS;
        dsWriteDesc.StencilEnable = TRUE;
        dsWriteDesc.StencilReadMask = 0xFF;
        dsWriteDesc.StencilWriteMask = 0xFF;
        dsWriteDesc.FrontFace.StencilFunc = D3D11_COMPARISON_ALWAYS;
        dsWriteDesc.FrontFace.StencilFailOp = D3D11_STENCIL_OP_KEEP;
        dsWriteDesc.FrontFace.StencilDepthFailOp = D3D11_STENCIL_OP_KEEP;
        dsWriteDesc.FrontFace.StencilPassOp = D3D11_STENCIL_OP_REPLACE;
        dsWriteDesc.BackFace = dsWriteDesc.FrontFace;

        D3D11_DEPTH_STENCIL_DESC dsTestDesc = dsWriteDesc;
        dsTestDesc.DepthFunc = D3D11_COMPARISON_LESS;
        dsTestDesc.FrontFace.StencilFunc = D3D11_COMPARISON_EQUAL;
        dsTestDesc.FrontFace.StencilPassOp = D3D11_STENCIL_OP_KEEP;
        dsTestDesc.BackFace = dsTestDesc.FrontFace;

        static const POS_COL_VERT qMask[6] = {
            { -0.5f,  0.5f, 0.5f, 0.2f, 0.2f, 0.2f, 1.0f },
            {  0.5f,  0.5f, 0.5f, 0.2f, 0.2f, 0.2f, 1.0f },
            { -0.5f, -0.5f, 0.5f, 0.2f, 0.2f, 0.2f, 1.0f },
            {  0.5f,  0.5f, 0.5f, 0.2f, 0.2f, 0.2f, 1.0f },
            {  0.5f, -0.5f, 0.5f, 0.2f, 0.2f, 0.2f, 1.0f },
            { -0.5f, -0.5f, 0.5f, 0.2f, 0.2f, 0.2f, 1.0f },
        };
        static const POS_COL_VERT qFarRed[6] = {
            { -1.0f,  1.0f, 0.8f, 1.0f, 0.0f, 0.0f, 1.0f },
            {  1.0f,  1.0f, 0.8f, 1.0f, 0.0f, 0.0f, 1.0f },
            { -1.0f, -1.0f, 0.8f, 1.0f, 0.0f, 0.0f, 1.0f },
            {  1.0f,  1.0f, 0.8f, 1.0f, 0.0f, 0.0f, 1.0f },
            {  1.0f, -1.0f, 0.8f, 1.0f, 0.0f, 0.0f, 1.0f },
            { -1.0f, -1.0f, 0.8f, 1.0f, 0.0f, 0.0f, 1.0f },
        };
        static const POS_COL_VERT qNearCyan[6] = {
            { -1.0f,  1.0f, 0.2f, 0.0f, 1.0f, 1.0f, 1.0f },
            {  1.0f,  1.0f, 0.2f, 0.0f, 1.0f, 1.0f, 1.0f },
            { -1.0f, -1.0f, 0.2f, 0.0f, 1.0f, 1.0f, 1.0f },
            {  1.0f,  1.0f, 0.2f, 0.0f, 1.0f, 1.0f, 1.0f },
            {  1.0f, -1.0f, 0.2f, 0.0f, 1.0f, 1.0f, 1.0f },
            { -1.0f, -1.0f, 0.2f, 0.0f, 1.0f, 1.0f, 1.0f },
        };
        ID3D11Buffer *vbMask = CreateSimpleBuffer(Dev, D3D11_BIND_VERTEX_BUFFER, D3D11_USAGE_DEFAULT, 0, qMask, sizeof(qMask));
        ID3D11Buffer *vbFar  = CreateSimpleBuffer(Dev, D3D11_BIND_VERTEX_BUFFER, D3D11_USAGE_DEFAULT, 0, qFarRed, sizeof(qFarRed));
        ID3D11Buffer *vbNear = CreateSimpleBuffer(Dev, D3D11_BIND_VERTEX_BUFFER, D3D11_USAGE_DEFAULT, 0, qNearCyan, sizeof(qNearCyan));

        if (CreateRtAndStaging(Dev, 64, 64, DXGI_FORMAT_B8G8R8A8_UNORM, 0, &rtTex, &rtv, &stgTex) &&
            SUCCEEDED(ID3D11Device_CreateTexture2D(Dev, &dsd, NULL, &dsTex)) &&
            SUCCEEDED(ID3D11Device_CreateDepthStencilView(Dev, (ID3D11Resource *)dsTex, &dsvd, &dsv)) &&
            SUCCEEDED(ID3D11Device_CreateDepthStencilState(Dev, &dsWriteDesc, &dssWrite)) &&
            SUCCEEDED(ID3D11Device_CreateDepthStencilState(Dev, &dsTestDesc, &dssTest)) &&
            vbMask && vbFar && vbNear) {
            float clearBlk[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
            UINT st = sizeof(POS_COL_VERT), of0 = 0;
            ID3D11DeviceContext_OMSetRenderTargets(Ctx, 1, &rtv, dsv);
            ID3D11DeviceContext_RSSetViewports(Ctx, 1, &vp64);
            ID3D11DeviceContext_ClearRenderTargetView(Ctx, rtv, clearBlk);
            ID3D11DeviceContext_ClearDepthStencilView(Ctx, dsv, D3D11_CLEAR_DEPTH | D3D11_CLEAR_STENCIL, 1.0f, 0);
            ID3D11DeviceContext_OMSetBlendState(Ctx, NULL, NULL, 0xFFFFFFFFu);
            ID3D11DeviceContext_IASetInputLayout(Ctx, ilCol);
            ID3D11DeviceContext_IASetPrimitiveTopology(Ctx, D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
            ID3D11DeviceContext_VSSetShader(Ctx, vsCol, NULL, 0);
            ID3D11DeviceContext_PSSetShader(Ctx, psCol, NULL, 0);
            ID3D11DeviceContext_PSSetConstantBuffers(Ctx, 0, 1, &cb);

            /* Pass 1: write center stencil=0x42, depth=0.5 */
            ID3D11DeviceContext_OMSetDepthStencilState(Ctx, dssWrite, 0x42);
            ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &vbMask, &st, &of0);
            ID3D11DeviceContext_Draw(Ctx, 6, 0);

            /* Pass 2: test depth<0.5 AND stencil==0x42 -> far red rejected, near cyan accepted in center only */
            ID3D11DeviceContext_OMSetDepthStencilState(Ctx, dssTest, 0x42);
            ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &vbFar, &st, &of0);
            ID3D11DeviceContext_Draw(Ctx, 6, 0);
            ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &vbNear, &st, &of0);
            ID3D11DeviceContext_Draw(Ctx, 6, 0);

            uint32_t pxCtr = 0, pxCor = 0;
            if (ReadPixelBgra(Ctx, rtTex, stgTex, 32, 32, &pxCtr) &&
                ReadPixelBgra(Ctx, rtTex, stgTex, 4, 4, &pxCor)) {
                d32fs8Ok = PixelNearBgra(pxCtr, 0, 255, 255, 255, 4) &&
                           PixelNearBgra(pxCor, 0, 0, 0, 255, 4);
            }
            printf("  [7b] D32_FLOAT_S8X24_UINT Separate-Stencil (ctr=0x%08X cor=0x%08X) -> %s\n",
                   pxCtr, pxCor, d32fs8Ok ? "PASS" : "FAIL");
        }
        if (vbMask) ID3D11Buffer_Release(vbMask);
        if (vbFar)  ID3D11Buffer_Release(vbFar);
        if (vbNear) ID3D11Buffer_Release(vbNear);
        if (dssTest)  ID3D11DepthStencilState_Release(dssTest);
        if (dssWrite) ID3D11DepthStencilState_Release(dssWrite);
        if (dsv)    ID3D11DepthStencilView_Release(dsv);
        if (dsTex)  ID3D11Texture2D_Release(dsTex);
        if (rtv)    ID3D11RenderTargetView_Release(rtv);
        if (rtTex)  ID3D11Texture2D_Release(rtTex);
        if (stgTex) ID3D11Texture2D_Release(stgTex);
    }

    /* 7c. 8-MRT Simultaneous Draw (SV_Target0..SV_Target7) */
    {
        ID3D11Texture2D *mrtTex[8] = { NULL };
        ID3D11RenderTargetView *mrtRtv[8] = { NULL };
        ID3D11Texture2D *stgTex = NULL;
        BOOL createdAll = TRUE;
        for (int i = 0; i < 8; ++i) {
            if (!CreateRtAndStaging(Dev, 64, 64, DXGI_FORMAT_R8G8B8A8_UNORM, 0,
                                    &mrtTex[i], &mrtRtv[i], (i == 0) ? &stgTex : NULL)) {
                createdAll = FALSE;
                break;
            }
        }
        if (createdAll) {
            float clearZero[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
            for (int i = 0; i < 8; ++i) {
                ID3D11DeviceContext_ClearRenderTargetView(Ctx, mrtRtv[i], clearZero);
            }
            UINT stUv = sizeof(POS_UV_VERT), of0 = 0;
            ID3D11DeviceContext_OMSetRenderTargets(Ctx, 8, mrtRtv, NULL);
            ID3D11DeviceContext_RSSetViewports(Ctx, 1, &vp64);
            ID3D11DeviceContext_OMSetBlendState(Ctx, NULL, NULL, 0xFFFFFFFFu);
            ID3D11DeviceContext_OMSetDepthStencilState(Ctx, NULL, 0);
            ID3D11DeviceContext_IASetInputLayout(Ctx, ilTex);
            ID3D11DeviceContext_IASetPrimitiveTopology(Ctx, D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
            ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &vbFullUv, &stUv, &of0);
            ID3D11DeviceContext_VSSetShader(Ctx, vsTex, NULL, 0);
            ID3D11DeviceContext_PSSetShader(Ctx, psMrt8, NULL, 0);
            ID3D11DeviceContext_Draw(Ctx, 6, 0);

            static const uint8_t exp[8][3] = {
                { 255,   0,   0 }, {   0, 255,   0 }, {   0,   0, 255 }, { 255, 255,   0 },
                { 255,   0, 255 }, {   0, 255, 255 }, { 128,  64, 191 }, {  64, 191, 128 }
            };
            int passCnt = 0;
            for (int i = 0; i < 8; ++i) {
                uint32_t px = 0;
                if (ReadPixelBgra(Ctx, mrtTex[i], stgTex, 32, 32, &px) &&
                    PixelNearRgba(px, exp[i][0], exp[i][1], exp[i][2], 255, 4)) {
                    passCnt++;
                }
            }
            mrt8Ok = (passCnt == 8);
            printf("  [7c] 8-MRT Simultaneous Draw: %d/8 targets matched -> %s\n",
                   passCnt, mrt8Ok ? "PASS" : "FAIL");
        }
        ID3D11RenderTargetView *nullRtvs[8] = { NULL };
        ID3D11DeviceContext_OMSetRenderTargets(Ctx, 8, nullRtvs, NULL);
        for (int i = 0; i < 8; ++i) {
            if (mrtRtv[i]) ID3D11RenderTargetView_Release(mrtRtv[i]);
            if (mrtTex[i]) ID3D11Texture2D_Release(mrtTex[i]);
        }
        if (stgTex) ID3D11Texture2D_Release(stgTex);
    }

    /* 7d. Multi-Mip Texture3D (16x16x4, 3 mips) Sampling */
    {
        D3D11_TEXTURE3D_DESC t3d;
        memset(&t3d, 0, sizeof(t3d));
        t3d.Width = 16; t3d.Height = 16; t3d.Depth = 4; t3d.MipLevels = 3;
        t3d.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
        t3d.Usage = D3D11_USAGE_DEFAULT;
        t3d.BindFlags = D3D11_BIND_SHADER_RESOURCE;

        uint32_t mip0[4 * 16 * 16];
        uint32_t mip1[2 * 8 * 8];
        uint32_t mip2[1 * 4 * 4];
        /* RGBA8 little-endian: 0xAABBGGRR */
        static const uint32_t m0Cols[4] = { 0xFF0000FFu, 0xFF00FF00u, 0xFFFF0000u, 0xFF00FFFFu };
        static const uint32_t m1Cols[2] = { 0xFFFF00FFu, 0xFFFFFF00u };
        const uint32_t m2Col = 0xFF8040C0u;
        for (int z = 0; z < 4; ++z) for (int p = 0; p < 256; ++p) mip0[z * 256 + p] = m0Cols[z];
        for (int z = 0; z < 2; ++z) for (int p = 0; p < 64;  ++p) mip1[z * 64 + p]  = m1Cols[z];
        for (int p = 0; p < 16; ++p) mip2[p] = m2Col;

        D3D11_SUBRESOURCE_DATA init3d[3];
        init3d[0].pSysMem = mip0; init3d[0].SysMemPitch = 16 * 4; init3d[0].SysMemSlicePitch = 16 * 16 * 4;
        init3d[1].pSysMem = mip1; init3d[1].SysMemPitch = 8 * 4;  init3d[1].SysMemSlicePitch = 8 * 8 * 4;
        init3d[2].pSysMem = mip2; init3d[2].SysMemPitch = 4 * 4;  init3d[2].SysMemSlicePitch = 4 * 4 * 4;

        ID3D11Texture3D *tex3 = NULL;
        ID3D11ShaderResourceView *srv3 = NULL;
        ID3D11Texture2D *rtTex = NULL, *stgTex = NULL;
        ID3D11RenderTargetView *rtv = NULL;
        if (SUCCEEDED(ID3D11Device_CreateTexture3D(Dev, &t3d, init3d, &tex3)) &&
            SUCCEEDED(ID3D11Device_CreateShaderResourceView(Dev, (ID3D11Resource *)tex3, NULL, &srv3)) &&
            CreateRtAndStaging(Dev, 64, 64, DXGI_FORMAT_R8G8B8A8_UNORM, 0, &rtTex, &rtv, &stgTex)) {
            UINT stUv = sizeof(POS_UV_VERT), of0 = 0;
            ID3D11DeviceContext_OMSetRenderTargets(Ctx, 1, &rtv, NULL);
            ID3D11DeviceContext_RSSetViewports(Ctx, 1, &vp64);
            ID3D11DeviceContext_OMSetBlendState(Ctx, NULL, NULL, 0xFFFFFFFFu);
            ID3D11DeviceContext_OMSetDepthStencilState(Ctx, NULL, 0);
            ID3D11DeviceContext_IASetInputLayout(Ctx, ilTex);
            ID3D11DeviceContext_IASetPrimitiveTopology(Ctx, D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
            ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &vbFullUv, &stUv, &of0);
            ID3D11DeviceContext_VSSetShader(Ctx, vsTex, NULL, 0);
            ID3D11DeviceContext_PSSetShader(Ctx, psTex3d, NULL, 0);
            ID3D11DeviceContext_PSSetShaderResources(Ctx, 0, 1, &srv3);
            ID3D11DeviceContext_PSSetSamplers(Ctx, 0, 1, &sampPt);
            ID3D11DeviceContext_PSSetConstantBuffers(Ctx, 0, 1, &cb);

            float p0[4] = { 0.625f, 0.0f, 0.0f, 0.0f }; /* mip 0, z=2 -> 0xFFFF0000 (blue) */
            float p1[4] = { 0.75f,  1.0f, 0.0f, 0.0f }; /* mip 1, z=1 -> 0xFFFFFF00 (cyan) */
            float p2[4] = { 0.5f,   2.0f, 0.0f, 0.0f }; /* mip 2, z=0 -> 0xFF8040C0 */
            uint32_t px0 = 0, px1 = 0, px2 = 0;

            ID3D11DeviceContext_UpdateSubresource(Ctx, (ID3D11Resource *)cb, 0, NULL, p0, 0, 0);
            ID3D11DeviceContext_Draw(Ctx, 6, 0);
            ReadPixelBgra(Ctx, rtTex, stgTex, 32, 32, &px0);

            ID3D11DeviceContext_UpdateSubresource(Ctx, (ID3D11Resource *)cb, 0, NULL, p1, 0, 0);
            ID3D11DeviceContext_Draw(Ctx, 6, 0);
            ReadPixelBgra(Ctx, rtTex, stgTex, 32, 32, &px1);

            ID3D11DeviceContext_UpdateSubresource(Ctx, (ID3D11Resource *)cb, 0, NULL, p2, 0, 0);
            ID3D11DeviceContext_Draw(Ctx, 6, 0);
            ReadPixelBgra(Ctx, rtTex, stgTex, 32, 32, &px2);

            ID3D11ShaderResourceView *nullSrv = NULL;
            ID3D11DeviceContext_PSSetShaderResources(Ctx, 0, 1, &nullSrv);

            tex3dOk = PixelNearRgba(px0, 0, 0, 255, 255, 4) &&
                      PixelNearRgba(px1, 0, 255, 255, 255, 4) &&
                      PixelNearRgba(px2, 0xC0, 0x40, 0x80, 255, 4);
            printf("  [7d] Multi-Mip Texture3D (m0z2=0x%08X m1z1=0x%08X m2z0=0x%08X) -> %s\n",
                   px0, px1, px2, tex3dOk ? "PASS" : "FAIL");
        }
        if (rtv)    ID3D11RenderTargetView_Release(rtv);
        if (rtTex)  ID3D11Texture2D_Release(rtTex);
        if (stgTex) ID3D11Texture2D_Release(stgTex);
        if (srv3)   ID3D11ShaderResourceView_Release(srv3);
        if (tex3)   ID3D11Texture3D_Release(tex3);
    }

cleanup:
    if (sampPt)   ID3D11SamplerState_Release(sampPt);
    if (ilTex)    ID3D11InputLayout_Release(ilTex);
    if (ilCol)    ID3D11InputLayout_Release(ilCol);
    if (psTex3d)  ID3D11PixelShader_Release(psTex3d);
    if (psMrt8)   ID3D11PixelShader_Release(psMrt8);
    if (psMsLoad) ID3D11PixelShader_Release(psMsLoad);
    if (psCol)    ID3D11PixelShader_Release(psCol);
    if (vsTex)    ID3D11VertexShader_Release(vsTex);
    if (vsCol)    ID3D11VertexShader_Release(vsCol);
    if (vbFullUv) ID3D11Buffer_Release(vbFullUv);
    if (cb)       ID3D11Buffer_Release(cb);

    BOOL ok = (msaaResolveOk && msaaLd2dmsOk && d32fs8Ok && mrt8Ok && tex3dOk);
    printf("[FULL-7/7] Genuine FL 10_1 Hardware Gate -> %s\n", ok ? "PASS" : "FAIL");
    return ok;
}

/* =========================================================================
 * Test 8: Compute SV_DispatchThreadID (GPU-PROD-WP1) & 24-Process Stress
 * ========================================================================= */

static BOOL TestComputeDispatchThreadId(ID3D11Device *Dev, ID3D11DeviceContext *Ctx, BOOL Quiet)
{
    const UINT elemCount = 128u; /* Dispatch(4, 2, 1) * numthreads(8, 2, 1) = 32 x 4 */
    const UINT byteSize  = elemCount * 4u;

    ID3D11ComputeShader *cs = NULL;
    ID3D11Buffer *uavBuf = NULL, *stgBuf = NULL;
    ID3D11UnorderedAccessView *uav = NULL;
    BOOL ok = FALSE;

    if (FAILED(ID3D11Device_CreateComputeShader(
            Dev, g_CsDispatchTidDxbc, sizeof(g_CsDispatchTidDxbc), NULL, &cs))) {
        if (!Quiet) printf("  [7e] SV_DispatchThreadID Compute: CreateComputeShader FAILED\n");
        goto cleanup;
    }

    D3D11_BUFFER_DESC bd;
    memset(&bd, 0, sizeof(bd));
    bd.ByteWidth           = byteSize;
    bd.Usage               = D3D11_USAGE_DEFAULT;
    bd.BindFlags           = D3D11_BIND_UNORDERED_ACCESS;
    bd.MiscFlags           = D3D11_RESOURCE_MISC_BUFFER_ALLOW_RAW_VIEWS;
    if (FAILED(ID3D11Device_CreateBuffer(Dev, &bd, NULL, &uavBuf))) {
        goto cleanup;
    }

    D3D11_UNORDERED_ACCESS_VIEW_DESC ud;
    memset(&ud, 0, sizeof(ud));
    ud.Format              = DXGI_FORMAT_R32_TYPELESS;
    ud.ViewDimension       = D3D11_UAV_DIMENSION_BUFFER;
    ud.Buffer.FirstElement = 0;
    ud.Buffer.NumElements  = elemCount;
    ud.Buffer.Flags        = D3D11_BUFFER_UAV_FLAG_RAW;
    if (FAILED(ID3D11Device_CreateUnorderedAccessView(Dev, (ID3D11Resource *)uavBuf, &ud, &uav))) {
        goto cleanup;
    }

    memset(&bd, 0, sizeof(bd));
    bd.ByteWidth      = byteSize;
    bd.Usage          = D3D11_USAGE_STAGING;
    bd.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
    if (FAILED(ID3D11Device_CreateBuffer(Dev, &bd, NULL, &stgBuf))) {
        goto cleanup;
    }

    ID3D11DeviceContext_CSSetShader(Ctx, cs, NULL, 0);
    ID3D11DeviceContext_CSSetUnorderedAccessViews(Ctx, 0, 1, &uav, NULL);
    ID3D11DeviceContext_Dispatch(Ctx, 4, 2, 1);

    ID3D11UnorderedAccessView *nullUav = NULL;
    ID3D11DeviceContext_CSSetUnorderedAccessViews(Ctx, 0, 1, &nullUav, NULL);
    ID3D11DeviceContext_CSSetShader(Ctx, NULL, NULL, 0);

    ID3D11DeviceContext_CopyResource(Ctx, (ID3D11Resource *)stgBuf, (ID3D11Resource *)uavBuf);
    D3D11_MAPPED_SUBRESOURCE m;
    memset(&m, 0, sizeof(m));
    if (SUCCEEDED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)stgBuf, 0, D3D11_MAP_READ, 0, &m)) && m.pData) {
        const uint32_t *got = (const uint32_t *)m.pData;
        UINT mismatches = 0;
        for (UINT y = 0; y < 4u; ++y) {
            for (UINT x = 0; x < 32u; ++x) {
                UINT idx = y * 32u + x;
                uint32_t exp = (x << 16u) | (y << 8u) | (idx ^ 0x5Au);
                if (got[idx] != exp) {
                    mismatches++;
                }
            }
        }
        ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)stgBuf, 0);
        ok = (mismatches == 0u);
        if (!Quiet) {
            printf("  [7e] Compute SV_DispatchThreadID (4x2 groups * 8x2 threads = 128 elems, mismatches=%u) -> %s\n",
                   mismatches, ok ? "PASS" : "FAIL");
        }
    }

cleanup:
    if (stgBuf) ID3D11Buffer_Release(stgBuf);
    if (uav)    ID3D11UnorderedAccessView_Release(uav);
    if (uavBuf) ID3D11Buffer_Release(uavBuf);
    if (cs)     ID3D11ComputeShader_Release(cs);
    return ok;
}

static BOOL TestCullingAndA8RenderTarget(ID3D11Device *Dev, ID3D11DeviceContext *Ctx)
{
    BOOL cullOk = FALSE;
    BOOL a8Ok   = FALSE;

    ID3D11Texture2D *rtBgra = NULL, *stgBgra = NULL;
    ID3D11RenderTargetView *rtvBgra = NULL;
    ID3D11Texture2D *rtA8 = NULL, *stgA8 = NULL;
    ID3D11RenderTargetView *rtvA8 = NULL;
    ID3D11ShaderResourceView *srvA8 = NULL;
    ID3D11VertexShader *vsCol = NULL, *vsTex = NULL;
    ID3D11PixelShader *psCol = NULL, *psTex = NULL;
    ID3D11InputLayout *ilCol = NULL, *ilTex = NULL;
    ID3D11Buffer *vbCw = NULL, *vbCcw = NULL, *vbUv = NULL, *cb = NULL;
    ID3D11RasterizerState *rsCullBackCw = NULL, *rsCullFrontCw = NULL;
    ID3D11RasterizerState *rsCullBackCcw = NULL, *rsCullFrontCcw = NULL;
    ID3D11BlendState *bsA8 = NULL, *bsComposite = NULL;
    ID3D11SamplerState *sampPt = NULL;

    UINT a8Support = 0u;
    if (FAILED(ID3D11Device_CheckFormatSupport(Dev, DXGI_FORMAT_A8_UNORM, &a8Support)) ||
        (a8Support & (D3D11_FORMAT_SUPPORT_RENDER_TARGET |
                      D3D11_FORMAT_SUPPORT_BLENDABLE |
                      D3D11_FORMAT_SUPPORT_SHADER_SAMPLE)) !=
        (D3D11_FORMAT_SUPPORT_RENDER_TARGET |
         D3D11_FORMAT_SUPPORT_BLENDABLE |
         D3D11_FORMAT_SUPPORT_SHADER_SAMPLE)) {
        printf("  [7f] CheckFormatSupport(A8_UNORM) caps=0x%08X FAILED\n", a8Support);
        goto cleanup;
    }

    if (!CreateRtAndStaging(Dev, 64, 64, DXGI_FORMAT_B8G8R8A8_UNORM, 0, &rtBgra, &rtvBgra, &stgBgra) ||
        !CreateRtAndStaging(Dev, 64, 64, DXGI_FORMAT_A8_UNORM, 0, &rtA8, &rtvA8, &stgA8) ||
        FAILED(ID3D11Device_CreateShaderResourceView(Dev, (ID3D11Resource *)rtA8, NULL, &srvA8))) {
        printf("  [7f] CreateRtAndStaging / CreateSRV(A8_UNORM) FAILED\n");
        goto cleanup;
    }

    if (FAILED(ID3D11Device_CreateVertexShader(Dev, g_VsFullColorDxbc, sizeof(g_VsFullColorDxbc), NULL, &vsCol)) ||
        FAILED(ID3D11Device_CreatePixelShader(Dev, g_PsFullColorDxbc, sizeof(g_PsFullColorDxbc), NULL, &psCol)) ||
        FAILED(ID3D11Device_CreateVertexShader(Dev, g_VsFullTexDxbc, sizeof(g_VsFullTexDxbc), NULL, &vsTex)) ||
        FAILED(ID3D11Device_CreatePixelShader(Dev, g_PsFullTexDxbc, sizeof(g_PsFullTexDxbc), NULL, &psTex))) {
        goto cleanup;
    }

    static const D3D11_INPUT_ELEMENT_DESC colElems[2] = {
        { "POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT,    0,  0, D3D11_INPUT_PER_VERTEX_DATA, 0 },
        { "COLOR",    0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0 },
    };
    static const D3D11_INPUT_ELEMENT_DESC texElems[2] = {
        { "POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0,  0, D3D11_INPUT_PER_VERTEX_DATA, 0 },
        { "TEXCOORD", 0, DXGI_FORMAT_R32G32_FLOAT,    0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0 },
    };
    if (FAILED(ID3D11Device_CreateInputLayout(Dev, colElems, 2, g_VsFullColorDxbc, sizeof(g_VsFullColorDxbc), &ilCol)) ||
        FAILED(ID3D11Device_CreateInputLayout(Dev, texElems, 2, g_VsFullTexDxbc, sizeof(g_VsFullTexDxbc), &ilTex))) {
        goto cleanup;
    }

    /* CW quad in D3D11 +Y-up NDC: (-1,-1) -> (-1,+1) -> (+1,+1) */
    static const POS_COL_VERT cwQuad[6] = {
        { -1.0f, -1.0f, 0.5f, 0.0f, 1.0f, 0.0f, 0.5f },
        { -1.0f,  1.0f, 0.5f, 0.0f, 1.0f, 0.0f, 0.5f },
        {  1.0f,  1.0f, 0.5f, 0.0f, 1.0f, 0.0f, 0.5f },
        { -1.0f, -1.0f, 0.5f, 0.0f, 1.0f, 0.0f, 0.5f },
        {  1.0f,  1.0f, 0.5f, 0.0f, 1.0f, 0.0f, 0.5f },
        {  1.0f, -1.0f, 0.5f, 0.0f, 1.0f, 0.0f, 0.5f },
    };
    /* CCW quad in D3D11 +Y-up NDC: (-1,-1) -> (+1,+1) -> (-1,+1) */
    static const POS_COL_VERT ccwQuad[6] = {
        { -1.0f, -1.0f, 0.5f, 1.0f, 0.0f, 0.0f, 0.5f },
        {  1.0f,  1.0f, 0.5f, 1.0f, 0.0f, 0.0f, 0.5f },
        { -1.0f,  1.0f, 0.5f, 1.0f, 0.0f, 0.0f, 0.5f },
        { -1.0f, -1.0f, 0.5f, 1.0f, 0.0f, 0.0f, 0.5f },
        {  1.0f, -1.0f, 0.5f, 1.0f, 0.0f, 0.0f, 0.5f },
        {  1.0f,  1.0f, 0.5f, 1.0f, 0.0f, 0.0f, 0.5f },
    };
    static const POS_UV_VERT uvQuad[6] = {
        { -1.0f, -1.0f, 0.5f, 0.0f, 1.0f },
        { -1.0f,  1.0f, 0.5f, 0.0f, 0.0f },
        {  1.0f,  1.0f, 0.5f, 1.0f, 0.0f },
        { -1.0f, -1.0f, 0.5f, 0.0f, 1.0f },
        {  1.0f,  1.0f, 0.5f, 1.0f, 0.0f },
        {  1.0f, -1.0f, 0.5f, 1.0f, 1.0f },
    };
    float oneTint[4] = { 1.0f, 1.0f, 1.0f, 1.0f };
    vbCw  = CreateSimpleBuffer(Dev, D3D11_BIND_VERTEX_BUFFER, D3D11_USAGE_DEFAULT, 0, cwQuad, sizeof(cwQuad));
    vbCcw = CreateSimpleBuffer(Dev, D3D11_BIND_VERTEX_BUFFER, D3D11_USAGE_DEFAULT, 0, ccwQuad, sizeof(ccwQuad));
    vbUv  = CreateSimpleBuffer(Dev, D3D11_BIND_VERTEX_BUFFER, D3D11_USAGE_DEFAULT, 0, uvQuad, sizeof(uvQuad));
    cb    = CreateSimpleBuffer(Dev, D3D11_BIND_CONSTANT_BUFFER, D3D11_USAGE_DEFAULT, 0, oneTint, sizeof(oneTint));
    if (!vbCw || !vbCcw || !vbUv || !cb) {
        goto cleanup;
    }

    D3D11_RASTERIZER_DESC rsd;
    memset(&rsd, 0, sizeof(rsd));
    rsd.FillMode        = D3D11_FILL_SOLID;
    rsd.DepthClipEnable = TRUE;

    rsd.CullMode = D3D11_CULL_BACK;  rsd.FrontCounterClockwise = FALSE;
    (void)ID3D11Device_CreateRasterizerState(Dev, &rsd, &rsCullBackCw);
    rsd.CullMode = D3D11_CULL_FRONT; rsd.FrontCounterClockwise = FALSE;
    (void)ID3D11Device_CreateRasterizerState(Dev, &rsd, &rsCullFrontCw);
    rsd.CullMode = D3D11_CULL_BACK;  rsd.FrontCounterClockwise = TRUE;
    (void)ID3D11Device_CreateRasterizerState(Dev, &rsd, &rsCullBackCcw);
    rsd.CullMode = D3D11_CULL_FRONT; rsd.FrontCounterClockwise = TRUE;
    (void)ID3D11Device_CreateRasterizerState(Dev, &rsd, &rsCullFrontCcw);
    if (!rsCullBackCw || !rsCullFrontCw || !rsCullBackCcw || !rsCullFrontCcw) {
        goto cleanup;
    }

    /* Part A: Verify all 4 CULL_BACK / CULL_FRONT x FrontCounterClockwise combinations */
    D3D11_VIEWPORT vp = { 0.0f, 0.0f, 64.0f, 64.0f, 0.0f, 1.0f };
    UINT stCol = sizeof(POS_COL_VERT), stUv = sizeof(POS_UV_VERT), of0 = 0;
    float clearBlack[4] = { 0.0f, 0.0f, 0.0f, 1.0f };

    ID3D11DeviceContext_OMSetRenderTargets(Ctx, 1, &rtvBgra, NULL);
    ID3D11DeviceContext_OMSetBlendState(Ctx, NULL, NULL, 0xFFFFFFFFu);
    ID3D11DeviceContext_OMSetDepthStencilState(Ctx, NULL, 0);
    ID3D11DeviceContext_RSSetViewports(Ctx, 1, &vp);
    ID3D11DeviceContext_IASetInputLayout(Ctx, ilCol);
    ID3D11DeviceContext_IASetPrimitiveTopology(Ctx, D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    ID3D11DeviceContext_VSSetShader(Ctx, vsCol, NULL, 0);
    ID3D11DeviceContext_PSSetShader(Ctx, psCol, NULL, 0);
    ID3D11DeviceContext_PSSetConstantBuffers(Ctx, 0, 1, &cb);

    uint32_t pxCwBack = 0, pxCcwBack = 0, pxCwFront = 0, pxCcwBccw = 0;
    /* 1) Default NULL state (CULL_BACK, FrontCCW=FALSE): CW green passes, CCW red culled */
    ID3D11DeviceContext_ClearRenderTargetView(Ctx, rtvBgra, clearBlack);
    ID3D11DeviceContext_RSSetState(Ctx, NULL);
    ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &vbCw, &stCol, &of0);
    ID3D11DeviceContext_Draw(Ctx, 6, 0);
    ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &vbCcw, &stCol, &of0);
    ID3D11DeviceContext_Draw(Ctx, 6, 0);
    ReadPixelBgra(Ctx, rtBgra, stgBgra, 32, 32, &pxCwBack);

    /* 2) Explicit CULL_BACK, FrontCCW=FALSE on CCW only -> remains black */
    ID3D11DeviceContext_ClearRenderTargetView(Ctx, rtvBgra, clearBlack);
    ID3D11DeviceContext_RSSetState(Ctx, rsCullBackCw);
    ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &vbCcw, &stCol, &of0);
    ID3D11DeviceContext_Draw(Ctx, 6, 0);
    ReadPixelBgra(Ctx, rtBgra, stgBgra, 32, 32, &pxCcwBack);

    /* 3) CULL_FRONT, FrontCCW=FALSE: CW culled, CCW red passes */
    ID3D11DeviceContext_ClearRenderTargetView(Ctx, rtvBgra, clearBlack);
    ID3D11DeviceContext_RSSetState(Ctx, rsCullFrontCw);
    ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &vbCw, &stCol, &of0);
    ID3D11DeviceContext_Draw(Ctx, 6, 0);
    ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &vbCcw, &stCol, &of0);
    ID3D11DeviceContext_Draw(Ctx, 6, 0);
    ReadPixelBgra(Ctx, rtBgra, stgBgra, 32, 32, &pxCwFront);

    /* 4) CULL_BACK, FrontCCW=TRUE: CCW red passes, CW green culled */
    ID3D11DeviceContext_ClearRenderTargetView(Ctx, rtvBgra, clearBlack);
    ID3D11DeviceContext_RSSetState(Ctx, rsCullBackCcw);
    ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &vbCcw, &stCol, &of0);
    ID3D11DeviceContext_Draw(Ctx, 6, 0);
    ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &vbCw, &stCol, &of0);
    ID3D11DeviceContext_Draw(Ctx, 6, 0);
    ReadPixelBgra(Ctx, rtBgra, stgBgra, 32, 32, &pxCcwBccw);

    cullOk = PixelNearBgra(pxCwBack,  0, 255, 0, 128, 4) &&
             PixelNearBgra(pxCcwBack, 0, 0,   0, 255, 4) &&
             PixelNearBgra(pxCwFront, 255, 0, 0, 128, 4) &&
             PixelNearBgra(pxCcwBccw, 255, 0, 0, 128, 4);

    /* Part B: Direct2D / XAML A8_UNORM RenderTarget clear + alpha-blend + SRV mask composite */
    D3D11_BLEND_DESC bd;
    memset(&bd, 0, sizeof(bd));
    bd.RenderTarget[0].BlendEnable           = TRUE;
    bd.RenderTarget[0].SrcBlend              = D3D11_BLEND_ONE;
    bd.RenderTarget[0].DestBlend             = D3D11_BLEND_ZERO;
    bd.RenderTarget[0].BlendOp               = D3D11_BLEND_OP_ADD;
    bd.RenderTarget[0].SrcBlendAlpha         = D3D11_BLEND_ONE;
    bd.RenderTarget[0].DestBlendAlpha        = D3D11_BLEND_INV_SRC_ALPHA;
    bd.RenderTarget[0].BlendOpAlpha          = D3D11_BLEND_OP_ADD;
    bd.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALPHA;
    if (FAILED(ID3D11Device_CreateBlendState(Dev, &bd, &bsA8))) {
        goto cleanup;
    }

    memset(&bd, 0, sizeof(bd));
    bd.RenderTarget[0].BlendEnable           = TRUE;
    bd.RenderTarget[0].SrcBlend              = D3D11_BLEND_ZERO;
    bd.RenderTarget[0].DestBlend             = D3D11_BLEND_SRC_ALPHA;
    bd.RenderTarget[0].BlendOp               = D3D11_BLEND_OP_ADD;
    bd.RenderTarget[0].SrcBlendAlpha         = D3D11_BLEND_ONE;
    bd.RenderTarget[0].DestBlendAlpha        = D3D11_BLEND_ZERO;
    bd.RenderTarget[0].BlendOpAlpha          = D3D11_BLEND_OP_ADD;
    bd.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
    if (FAILED(ID3D11Device_CreateBlendState(Dev, &bd, &bsComposite))) {
        goto cleanup;
    }

    D3D11_SAMPLER_DESC sd;
    memset(&sd, 0, sizeof(sd));
    sd.Filter         = D3D11_FILTER_MIN_MAG_MIP_POINT;
    sd.AddressU       = D3D11_TEXTURE_ADDRESS_CLAMP;
    sd.AddressV       = D3D11_TEXTURE_ADDRESS_CLAMP;
    sd.AddressW       = D3D11_TEXTURE_ADDRESS_CLAMP;
    sd.MaxLOD         = D3D11_FLOAT32_MAX;
    if (FAILED(ID3D11Device_CreateSamplerState(Dev, &sd, &sampPt))) {
        goto cleanup;
    }

    /* Clear A8_UNORM RT alpha to 0.25 (64), then blend src.a=0.5 with ONE + INV_SRC_ALPHA -> 0.625 (159) */
    float clearA8[4] = { 0.0f, 0.0f, 0.0f, 0.25f };
    ID3D11DeviceContext_ClearRenderTargetView(Ctx, rtvA8, clearA8);
    ID3D11DeviceContext_OMSetRenderTargets(Ctx, 1, &rtvA8, NULL);
    ID3D11DeviceContext_OMSetBlendState(Ctx, bsA8, NULL, 0xFFFFFFFFu);
    ID3D11DeviceContext_RSSetState(Ctx, NULL);
    ID3D11DeviceContext_IASetInputLayout(Ctx, ilCol);
    ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &vbCw, &stCol, &of0);
    ID3D11DeviceContext_VSSetShader(Ctx, vsCol, NULL, 0);
    ID3D11DeviceContext_PSSetShader(Ctx, psCol, NULL, 0);
    ID3D11DeviceContext_PSSetConstantBuffers(Ctx, 0, 1, &cb);
    ID3D11DeviceContext_Draw(Ctx, 6, 0);

    uint8_t gotA8Byte = 0u;
    ID3D11DeviceContext_CopyResource(Ctx, (ID3D11Resource *)stgA8, (ID3D11Resource *)rtA8);
    {
        D3D11_MAPPED_SUBRESOURCE m;
        memset(&m, 0, sizeof(m));
        if (SUCCEEDED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)stgA8, 0, D3D11_MAP_READ, 0, &m)) && m.pData) {
            gotA8Byte = ((const uint8_t *)m.pData)[32u * m.RowPitch + 32u];
            ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)stgA8, 0);
        }
    }

    /* Sample A8_UNORM SRV to modulate a white BGRA8 target -> expect (159, 159, 159, 159) */
    float clearWhite[4] = { 1.0f, 1.0f, 1.0f, 1.0f };
    ID3D11DeviceContext_ClearRenderTargetView(Ctx, rtvBgra, clearWhite);
    ID3D11DeviceContext_OMSetRenderTargets(Ctx, 1, &rtvBgra, NULL);
    ID3D11DeviceContext_OMSetBlendState(Ctx, bsComposite, NULL, 0xFFFFFFFFu);
    ID3D11DeviceContext_IASetInputLayout(Ctx, ilTex);
    ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &vbUv, &stUv, &of0);
    ID3D11DeviceContext_VSSetShader(Ctx, vsTex, NULL, 0);
    ID3D11DeviceContext_PSSetShader(Ctx, psTex, NULL, 0);
    ID3D11DeviceContext_PSSetShaderResources(Ctx, 0, 1, &srvA8);
    ID3D11DeviceContext_PSSetSamplers(Ctx, 0, 1, &sampPt);
    ID3D11DeviceContext_Draw(Ctx, 6, 0);

    ID3D11ShaderResourceView *nullSrv = NULL;
    ID3D11DeviceContext_PSSetShaderResources(Ctx, 0, 1, &nullSrv);
    ID3D11DeviceContext_OMSetBlendState(Ctx, NULL, NULL, 0xFFFFFFFFu);

    uint32_t pxComp = 0;
    ReadPixelBgra(Ctx, rtBgra, stgBgra, 32, 32, &pxComp);
    a8Ok = (abs((int)gotA8Byte - 159) <= 3) &&
           PixelNearBgra(pxComp, 159, 159, 159, 159, 4);

    printf("  [7f] Culling Polarity (cwBack=0x%08X ccwBack=0x%08X cwFront=0x%08X ccwBccw=0x%08X) & A8_UNORM RT/Blend/SRV (a8=%u comp=0x%08X) -> %s\n",
           pxCwBack, pxCcwBack, pxCwFront, pxCcwBccw,
           (unsigned)gotA8Byte, pxComp, (cullOk && a8Ok) ? "PASS" : "FAIL");

cleanup:
    if (sampPt)         ID3D11SamplerState_Release(sampPt);
    if (bsComposite)    ID3D11BlendState_Release(bsComposite);
    if (bsA8)           ID3D11BlendState_Release(bsA8);
    if (rsCullFrontCcw) ID3D11RasterizerState_Release(rsCullFrontCcw);
    if (rsCullBackCcw)  ID3D11RasterizerState_Release(rsCullBackCcw);
    if (rsCullFrontCw)  ID3D11RasterizerState_Release(rsCullFrontCw);
    if (rsCullBackCw)   ID3D11RasterizerState_Release(rsCullBackCw);
    if (cb)             ID3D11Buffer_Release(cb);
    if (vbUv)           ID3D11Buffer_Release(vbUv);
    if (vbCcw)          ID3D11Buffer_Release(vbCcw);
    if (vbCw)           ID3D11Buffer_Release(vbCw);
    if (ilTex)          ID3D11InputLayout_Release(ilTex);
    if (ilCol)          ID3D11InputLayout_Release(ilCol);
    if (psTex)          ID3D11PixelShader_Release(psTex);
    if (vsTex)          ID3D11VertexShader_Release(vsTex);
    if (psCol)          ID3D11PixelShader_Release(psCol);
    if (vsCol)          ID3D11VertexShader_Release(vsCol);
    if (srvA8)          ID3D11ShaderResourceView_Release(srvA8);
    if (rtvA8)          ID3D11RenderTargetView_Release(rtvA8);
    if (stgA8)          ID3D11Texture2D_Release(stgA8);
    if (rtA8)           ID3D11Texture2D_Release(rtA8);
    if (rtvBgra)        ID3D11RenderTargetView_Release(rtvBgra);
    if (stgBgra)        ID3D11Texture2D_Release(stgBgra);
    if (rtBgra)         ID3D11Texture2D_Release(rtBgra);
    return (cullOk && a8Ok);
}

static BOOL TestWave1PipelineOptimizations(ID3D11Device *Dev, ID3D11DeviceContext *Ctx)
{
    BOOL uav4Ok   = FALSE;
    BOOL seg1UpOk = FALSE;
    BOOL stgUpOk  = FALSE;
    BOOL dirtyOk  = FALSE;

    /* 1. BD-01a: 4-slot Compute UAV (u0..u3) simultaneous write & _CCA=0 readback coherency */
    {
        const UINT elemCount = 64u;
        const UINT byteSize  = elemCount * 4u;
        ID3D11ComputeShader *cs4 = NULL;
        ID3D11Buffer *uavBufs[4] = { NULL, NULL, NULL, NULL };
        ID3D11UnorderedAccessView *uavs[4] = { NULL, NULL, NULL, NULL };
        ID3D11Buffer *stgBuf = NULL;

        if (SUCCEEDED(ID3D11Device_CreateComputeShader(
                Dev, g_CsMultiUav4Dxbc, sizeof(g_CsMultiUav4Dxbc), NULL, &cs4))) {
            D3D11_BUFFER_DESC bd;
            memset(&bd, 0, sizeof(bd));
            bd.ByteWidth = byteSize;
            bd.Usage     = D3D11_USAGE_DEFAULT;
            bd.BindFlags = D3D11_BIND_UNORDERED_ACCESS;
            bd.MiscFlags = D3D11_RESOURCE_MISC_BUFFER_ALLOW_RAW_VIEWS;

            D3D11_UNORDERED_ACCESS_VIEW_DESC ud;
            memset(&ud, 0, sizeof(ud));
            ud.Format              = DXGI_FORMAT_R32_TYPELESS;
            ud.ViewDimension       = D3D11_UAV_DIMENSION_BUFFER;
            ud.Buffer.FirstElement = 0;
            ud.Buffer.NumElements  = elemCount;
            ud.Buffer.Flags        = D3D11_BUFFER_UAV_FLAG_RAW;

            BOOL createdAll = TRUE;
            for (UINT s = 0u; s < 4u; ++s) {
                if (FAILED(ID3D11Device_CreateBuffer(Dev, &bd, NULL, &uavBufs[s])) ||
                    FAILED(ID3D11Device_CreateUnorderedAccessView(
                        Dev, (ID3D11Resource *)uavBufs[s], &ud, &uavs[s]))) {
                    createdAll = FALSE;
                    break;
                }
            }

            memset(&bd, 0, sizeof(bd));
            bd.ByteWidth      = byteSize;
            bd.Usage          = D3D11_USAGE_STAGING;
            bd.CPUAccessFlags = D3D11_CPU_ACCESS_READ | D3D11_CPU_ACCESS_WRITE;
            if (createdAll && SUCCEEDED(ID3D11Device_CreateBuffer(Dev, &bd, NULL, &stgBuf))) {
                ID3D11DeviceContext_CSSetShader(Ctx, cs4, NULL, 0);
                ID3D11DeviceContext_CSSetUnorderedAccessViews(Ctx, 0, 4, uavs, NULL);
                ID3D11DeviceContext_Dispatch(Ctx, 4, 1, 1);

                ID3D11UnorderedAccessView *nullUavs[4] = { NULL, NULL, NULL, NULL };
                ID3D11DeviceContext_CSSetUnorderedAccessViews(Ctx, 0, 4, nullUavs, NULL);
                ID3D11DeviceContext_CSSetShader(Ctx, NULL, NULL, 0);

                static const UINT kMul[4]  = { 3u, 5u, 7u, 11u };
                static const UINT kAdd[4]  = { 1u, 2u, 3u, 4u };
                static const UINT kHigh[4] = { 0x11000000u, 0x22000000u, 0x33000000u, 0x44000000u };
                UINT totalBad = 0u;
                for (UINT s = 0u; s < 4u; ++s) {
                    ID3D11DeviceContext_CopyResource(Ctx, (ID3D11Resource *)stgBuf, (ID3D11Resource *)uavBufs[s]);
                    D3D11_MAPPED_SUBRESOURCE m;
                    memset(&m, 0, sizeof(m));
                    if (SUCCEEDED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)stgBuf, 0, D3D11_MAP_READ, 0, &m)) && m.pData) {
                        const uint32_t *got = (const uint32_t *)m.pData;
                        for (UINT i = 0u; i < elemCount; ++i) {
                            uint32_t exp = kHigh[s] | (i * kMul[s] + kAdd[s]);
                            if (got[i] != exp) {
                                totalBad++;
                            }
                        }
                        ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)stgBuf, 0);
                    } else {
                        totalBad += elemCount;
                    }
                }
                uav4Ok = (totalBad == 0u);
            }
        }
        if (stgBuf) ID3D11Buffer_Release(stgBuf);
        for (UINT s = 0u; s < 4u; ++s) {
            if (uavs[s])    ID3D11UnorderedAccessView_Release(uavs[s]);
            if (uavBufs[s]) ID3D11Buffer_Release(uavBufs[s]);
        }
        if (cs4) ID3D11ComputeShader_Release(cs4);
    }

    /* 2. BD-01b: Arena-backed sub-box UpdateSubresource on unmappable Segment-1 shared texture */
    {
        ID3D11Texture2D *shTex = NULL, *stgRead = NULL;
        ID3D11RenderTargetView *shRtv = NULL;
        if (CreateRtAndStaging(Dev, 128, 128, DXGI_FORMAT_B8G8R8A8_UNORM,
                               D3D11_RESOURCE_MISC_SHARED, &shTex, &shRtv, &stgRead)) {
            float bg[4] = { 30.0f / 255.0f, 20.0f / 255.0f, 10.0f / 255.0f, 1.0f }; /* R=30, G=20, B=10 -> BGRA (10,20,30,255) */
            ID3D11DeviceContext_ClearRenderTargetView(Ctx, shRtv, bg);

            uint32_t patch[32 * 32];
            for (UINT i = 0u; i < 32u * 32u; ++i) {
                patch[i] = 0xFF6496C8u; /* B=200 (0xC8), G=150 (0x96), R=100 (0x64), A=255 */
            }
            D3D11_BOX box = { 48u, 48u, 0u, 80u, 80u, 1u };
            ID3D11DeviceContext_UpdateSubresource(
                Ctx, (ID3D11Resource *)shTex, 0, &box, patch, 32u * 4u, 0u);

            uint32_t pxIn = 0u, pxOut = 0u;
            if (ReadPixelBgra(Ctx, shTex, stgRead, 64, 64, &pxIn) &&
                ReadPixelBgra(Ctx, shTex, stgRead, 16, 16, &pxOut)) {
                seg1UpOk = PixelNearBgra(pxIn, 100, 150, 200, 255, 2) &&
                           PixelNearBgra(pxOut, 30, 20, 10, 255, 2);
            }
        }
        if (shRtv)   ID3D11RenderTargetView_Release(shRtv);
        if (stgRead) ID3D11Texture2D_Release(stgRead);
        if (shTex)   ID3D11Texture2D_Release(shTex);
    }

    /* 3. BD-02: PASSIVE_LEVEL Unmap staging upload -> GPU copy -> readback bit-exactness */
    {
        D3D11_TEXTURE2D_DESC td;
        memset(&td, 0, sizeof(td));
        td.Width          = 128;
        td.Height         = 128;
        td.MipLevels      = 1;
        td.ArraySize      = 1;
        td.Format         = DXGI_FORMAT_B8G8R8A8_UNORM;
        td.SampleDesc.Count = 1;
        td.Usage          = D3D11_USAGE_STAGING;
        td.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE | D3D11_CPU_ACCESS_READ;

        ID3D11Texture2D *stgSrc = NULL, *gpuMid = NULL, *stgDst = NULL;
        if (SUCCEEDED(ID3D11Device_CreateTexture2D(Dev, &td, NULL, &stgSrc)) &&
            SUCCEEDED(ID3D11Device_CreateTexture2D(Dev, &td, NULL, &stgDst))) {
            td.Usage          = D3D11_USAGE_DEFAULT;
            td.BindFlags      = D3D11_BIND_SHADER_RESOURCE | D3D11_BIND_RENDER_TARGET;
            td.CPUAccessFlags = 0;
            if (SUCCEEDED(ID3D11Device_CreateTexture2D(Dev, &td, NULL, &gpuMid))) {
                D3D11_MAPPED_SUBRESOURCE mw;
                memset(&mw, 0, sizeof(mw));
                if (SUCCEEDED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)stgSrc, 0, D3D11_MAP_WRITE, 0, &mw)) && mw.pData) {
                    for (UINT y = 0u; y < 128u; ++y) {
                        uint32_t *row = (uint32_t *)((uint8_t *)mw.pData + y * mw.RowPitch);
                        for (UINT x = 0u; x < 128u; ++x) {
                            row[x] = 0xFF000000u | (y << 16u) | (x << 8u) | ((x ^ y) & 0xFFu);
                        }
                    }
                    ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)stgSrc, 0);

                    ID3D11DeviceContext_CopyResource(Ctx, (ID3D11Resource *)gpuMid, (ID3D11Resource *)stgSrc);
                    ID3D11DeviceContext_CopyResource(Ctx, (ID3D11Resource *)stgDst, (ID3D11Resource *)gpuMid);

                    D3D11_MAPPED_SUBRESOURCE mr;
                    memset(&mr, 0, sizeof(mr));
                    if (SUCCEEDED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)stgDst, 0, D3D11_MAP_READ, 0, &mr)) && mr.pData) {
                        UINT badPx = 0u;
                        for (UINT y = 0u; y < 128u; ++y) {
                            const uint32_t *row = (const uint32_t *)((const uint8_t *)mr.pData + y * mr.RowPitch);
                            for (UINT x = 0u; x < 128u; ++x) {
                                uint32_t exp = 0xFF000000u | (y << 16u) | (x << 8u) | ((x ^ y) & 0xFFu);
                                if (row[x] != exp) {
                                    badPx++;
                                }
                            }
                        }
                        ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)stgDst, 0);
                        stgUpOk = (badPx == 0u);
                    }
                }
            }
        }
        if (stgDst) ID3D11Texture2D_Release(stgDst);
        if (gpuMid) ID3D11Texture2D_Release(gpuMid);
        if (stgSrc) ID3D11Texture2D_Release(stgSrc);
    }

    /* 4. BD-03: IDXGISwapChain1::Present1 with partial DirtyRects on Blt & Flip swapchains */
    {
        WNDCLASSW wc;
        memset(&wc, 0, sizeof(wc));
        wc.lpfnWndProc   = TestWndProc;
        wc.hInstance     = GetModuleHandleW(NULL);
        wc.lpszClassName = L"Vc7Wave1DirtyWnd";
        RegisterClassW(&wc);

        HWND hWnd = CreateWindowExW(
            0, wc.lpszClassName, L"VC7 Wave1 DirtyRect Test",
            WS_OVERLAPPEDWINDOW, CW_USEDEFAULT, CW_USEDEFAULT, 128, 128,
            NULL, NULL, wc.hInstance, NULL);
        if (hWnd) {
            IDXGIDevice *dxgiDev   = NULL;
            IDXGIAdapter *adapter  = NULL;
            IDXGIFactory2 *factory = NULL;
            if (SUCCEEDED(ID3D11Device_QueryInterface(Dev, &kIidIdxgiDevice, (void **)&dxgiDev)) &&
                SUCCEEDED(IDXGIDevice_GetAdapter(dxgiDev, &adapter)) &&
                SUCCEEDED(IDXGIAdapter_GetParent(adapter, &kIidIdxgiFactory2, (void **)&factory))) {
                const DXGI_SWAP_EFFECT modes[2] = { DXGI_SWAP_EFFECT_DISCARD, DXGI_SWAP_EFFECT_FLIP_SEQUENTIAL };
                UINT modePasses = 0u;
                for (UINT m = 0u; m < 2u; ++m) {
                    IDXGISwapChain1 *sc = NULL;
                    DXGI_SWAP_CHAIN_DESC1 scd;
                    memset(&scd, 0, sizeof(scd));
                    scd.Width            = 128;
                    scd.Height           = 128;
                    scd.Format           = DXGI_FORMAT_B8G8R8A8_UNORM;
                    scd.SampleDesc.Count = 1;
                    scd.BufferUsage      = DXGI_USAGE_RENDER_TARGET_OUTPUT;
                    scd.BufferCount      = 2;
                    scd.SwapEffect       = modes[m];
                    scd.Scaling          = DXGI_SCALING_STRETCH;
                    scd.AlphaMode        = DXGI_ALPHA_MODE_IGNORE;
                    if (SUCCEEDED(IDXGIFactory2_CreateSwapChainForHwnd(
                            factory, (IUnknown *)Dev, hWnd, &scd, NULL, NULL, &sc)) && sc) {
                        ID3D11Texture2D *bb = NULL;
                        ID3D11RenderTargetView *bbRtv = NULL;
                        if (SUCCEEDED(IDXGISwapChain1_GetBuffer(sc, 0, &kIidId3d11Texture2D, (void **)&bb)) &&
                            SUCCEEDED(ID3D11Device_CreateRenderTargetView(Dev, (ID3D11Resource *)bb, NULL, &bbRtv))) {
                            float c0[4] = { 0.0f, 0.0f, 1.0f, 1.0f };
                            ID3D11DeviceContext_ClearRenderTargetView(Ctx, bbRtv, c0);
                            DXGI_PRESENT_PARAMETERS pp0;
                            memset(&pp0, 0, sizeof(pp0));
                            HRESULT hr0 = IDXGISwapChain1_Present1(sc, 0, 0, &pp0);

                            float c1[4] = { 0.0f, 1.0f, 0.0f, 1.0f };
                            ID3D11DeviceContext_ClearRenderTargetView(Ctx, bbRtv, c1);
                            RECT dirty[2] = { { 8, 8, 40, 40 }, { 72, 72, 112, 112 } };
                            DXGI_PRESENT_PARAMETERS pp1;
                            memset(&pp1, 0, sizeof(pp1));
                            pp1.DirtyRectsCount = (modes[m] == DXGI_SWAP_EFFECT_FLIP_SEQUENTIAL) ? 2u : 0u;
                            pp1.pDirtyRects     = (modes[m] == DXGI_SWAP_EFFECT_FLIP_SEQUENTIAL) ? dirty : NULL;
                            HRESULT hr1 = IDXGISwapChain1_Present1(sc, 0, 0, &pp1);
                            if (SUCCEEDED(hr0) && SUCCEEDED(hr1)) {
                                modePasses++;
                            }
                        }
                        if (bbRtv) ID3D11RenderTargetView_Release(bbRtv);
                        if (bb)    ID3D11Texture2D_Release(bb);
                        IDXGISwapChain1_Release(sc);
                    }
                }
                dirtyOk = (modePasses == 2u);
            }
            if (factory) IDXGIFactory2_Release(factory);
            if (adapter) IDXGIAdapter_Release(adapter);
            if (dxgiDev) IDXGIDevice_Release(dxgiDev);
            DestroyWindow(hWnd);
        }
    }

    BOOL allWave1 = (uav4Ok && seg1UpOk && stgUpOk && dirtyOk);
    printf("  [7g] Wave 1 Pipeline Opts (MultiUAV4=%s Seg1BoxUp=%s PassiveStg=%s Present1Dirty=%s) -> %s\n",
           uav4Ok ? "OK" : "FAIL",
           seg1UpOk ? "OK" : "FAIL",
           stgUpOk ? "OK" : "FAIL",
           dirtyOk ? "OK" : "FAIL",
           allWave1 ? "PASS" : "FAIL");
    return allWave1;
}

static BOOL TestWave3StencilsAndTypedUavs(ID3D11Device *Dev, ID3D11DeviceContext *Ctx)
{
    BOOL capsOk    = FALSE;
    BOOL dawnOk    = FALSE;
    BOOL rwLoadOk  = FALSE;
    BOOL atomArrOk = FALSE;
    BOOL psUavOk   = FALSE;
    BOOL stencilOk = FALSE;

    /* 1. D3D11_OPTIONS2.TypedUAVLoadAdditionalFormats & FORMAT_SUPPORT2 UAV_TYPED_LOAD/STORE */
    {
        D3D11_FEATURE_DATA_D3D11_OPTIONS2 opts2;
        memset(&opts2, 0, sizeof(opts2));
        HRESULT hrO = ID3D11Device_CheckFeatureSupport(
            Dev, D3D11_FEATURE_D3D11_OPTIONS2, &opts2, sizeof(opts2));
        D3D11_FEATURE_DATA_FORMAT_SUPPORT2 fsRgba = { DXGI_FORMAT_R8G8B8A8_UNORM, 0u };
        D3D11_FEATURE_DATA_FORMAT_SUPPORT2 fsBgra = { DXGI_FORMAT_B8G8R8A8_UNORM, 0u };
        D3D11_FEATURE_DATA_FORMAT_SUPPORT2 fsFp16 = { DXGI_FORMAT_R16G16B16A16_FLOAT, 0u };
        HRESULT h1 = ID3D11Device_CheckFeatureSupport(Dev, D3D11_FEATURE_FORMAT_SUPPORT2, &fsRgba, sizeof(fsRgba));
        HRESULT h2 = ID3D11Device_CheckFeatureSupport(Dev, D3D11_FEATURE_FORMAT_SUPPORT2, &fsBgra, sizeof(fsBgra));
        HRESULT h3 = ID3D11Device_CheckFeatureSupport(Dev, D3D11_FEATURE_FORMAT_SUPPORT2, &fsFp16, sizeof(fsFp16));
        const UINT need = D3D11_FORMAT_SUPPORT2_UAV_TYPED_LOAD | D3D11_FORMAT_SUPPORT2_UAV_TYPED_STORE;
        capsOk = (SUCCEEDED(hrO) && opts2.TypedUAVLoadAdditionalFormats &&
                  SUCCEEDED(h1) && SUCCEEDED(h2) && SUCCEEDED(h3) &&
                  (fsRgba.OutFormatSupport2 & need) == need &&
                  (fsBgra.OutFormatSupport2 & need) == need &&
                  (fsFp16.OutFormatSupport2 & need) == need);
    }

    /* 2. BD-08a: Dawn WebGPU Compatibility Mode offscreenRgba [64, 192, 128, 255] on RGBA8 & BGRA8 */
    {
        ID3D11ComputeShader *csDawn = NULL;
        if (SUCCEEDED(ID3D11Device_CreateComputeShader(
                Dev, g_CsDawnRgbaDxbc, sizeof(g_CsDawnRgbaDxbc), NULL, &csDawn))) {
            const DXGI_FORMAT fmts[2] = { DXGI_FORMAT_R8G8B8A8_UNORM, DXGI_FORMAT_B8G8R8A8_UNORM };
            UINT passFmts = 0u;
            for (UINT fi = 0u; fi < 2u; ++fi) {
                D3D11_TEXTURE2D_DESC td;
                memset(&td, 0, sizeof(td));
                td.Width            = 32;
                td.Height           = 32;
                td.MipLevels        = 1;
                td.ArraySize        = 1;
                td.Format           = fmts[fi];
                td.SampleDesc.Count = 1;
                td.Usage            = D3D11_USAGE_DEFAULT;
                td.BindFlags        = D3D11_BIND_UNORDERED_ACCESS | D3D11_BIND_SHADER_RESOURCE;
                ID3D11Texture2D *tex = NULL, *stg = NULL;
                ID3D11UnorderedAccessView *uav = NULL;
                if (SUCCEEDED(ID3D11Device_CreateTexture2D(Dev, &td, NULL, &tex)) &&
                    SUCCEEDED(ID3D11Device_CreateUnorderedAccessView(Dev, (ID3D11Resource *)tex, NULL, &uav))) {
                    td.Usage          = D3D11_USAGE_STAGING;
                    td.BindFlags      = 0;
                    td.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
                    if (SUCCEEDED(ID3D11Device_CreateTexture2D(Dev, &td, NULL, &stg))) {
                        ID3D11DeviceContext_CSSetShader(Ctx, csDawn, NULL, 0);
                        ID3D11DeviceContext_CSSetUnorderedAccessViews(Ctx, 0, 1, &uav, NULL);
                        ID3D11DeviceContext_Dispatch(Ctx, 4, 4, 1);
                        ID3D11UnorderedAccessView *nullUav = NULL;
                        ID3D11DeviceContext_CSSetUnorderedAccessViews(Ctx, 0, 1, &nullUav, NULL);
                        ID3D11DeviceContext_CSSetShader(Ctx, NULL, NULL, 0);

                        ID3D11DeviceContext_CopyResource(Ctx, (ID3D11Resource *)stg, (ID3D11Resource *)tex);
                        D3D11_MAPPED_SUBRESOURCE m;
                        memset(&m, 0, sizeof(m));
                        if (SUCCEEDED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)stg, 0, D3D11_MAP_READ, 0, &m)) && m.pData) {
                            UINT bad = 0u;
                            for (UINT y = 0u; y < 32u; ++y) {
                                const uint8_t *row = (const uint8_t *)m.pData + y * m.RowPitch;
                                for (UINT x = 0u; x < 32u; ++x) {
                                    uint8_t r = (fmts[fi] == DXGI_FORMAT_B8G8R8A8_UNORM) ? row[x * 4u + 2u] : row[x * 4u + 0u];
                                    uint8_t g = row[x * 4u + 1u];
                                    uint8_t b = (fmts[fi] == DXGI_FORMAT_B8G8R8A8_UNORM) ? row[x * 4u + 0u] : row[x * 4u + 2u];
                                    uint8_t a = row[x * 4u + 3u];
                                    if (r != 64u || g != 192u || b != 128u || a != 255u) {
                                        bad++;
                                    }
                                }
                            }
                            ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)stg, 0);
                            if (bad == 0u) {
                                passFmts++;
                            }
                        }
                    }
                }
                if (stg) ID3D11Texture2D_Release(stg);
                if (uav) ID3D11UnorderedAccessView_Release(uav);
                if (tex) ID3D11Texture2D_Release(tex);
            }
            dawnOk = (passFmts == 2u);
            ID3D11ComputeShader_Release(csDawn);
        }
    }

    /* 3. BD-08b: Typed RWTexture2D<float4> Load + Modify + Store (RGBA8_UNORM & BGRA8_UNORM) */
    {
        ID3D11ComputeShader *csRw = NULL;
        if (SUCCEEDED(ID3D11Device_CreateComputeShader(
                Dev, g_CsImgLoadModStoreDxbc, sizeof(g_CsImgLoadModStoreDxbc), NULL, &csRw))) {
            uint32_t initPx[16 * 16];
            for (UINT i = 0u; i < 256u; ++i) {
                /* RGBA8: R=64 (~0.251), G=128 (~0.502), B=64 (~0.251), A=255 */
                initPx[i] = 0xFF408040u;
            }
            D3D11_SUBRESOURCE_DATA sd = { initPx, 16u * 4u, 0u };
            D3D11_TEXTURE2D_DESC td;
            memset(&td, 0, sizeof(td));
            td.Width = 16; td.Height = 16; td.MipLevels = 1; td.ArraySize = 1;
            td.Format = DXGI_FORMAT_R8G8B8A8_UNORM; td.SampleDesc.Count = 1;
            td.Usage = D3D11_USAGE_DEFAULT;
            td.BindFlags = D3D11_BIND_UNORDERED_ACCESS | D3D11_BIND_SHADER_RESOURCE;
            ID3D11Texture2D *tex = NULL, *stg = NULL;
            ID3D11UnorderedAccessView *uav = NULL;
            if (SUCCEEDED(ID3D11Device_CreateTexture2D(Dev, &td, &sd, &tex)) &&
                SUCCEEDED(ID3D11Device_CreateUnorderedAccessView(Dev, (ID3D11Resource *)tex, NULL, &uav))) {
                td.Usage = D3D11_USAGE_STAGING; td.BindFlags = 0; td.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
                if (SUCCEEDED(ID3D11Device_CreateTexture2D(Dev, &td, NULL, &stg))) {
                    ID3D11DeviceContext_CSSetShader(Ctx, csRw, NULL, 0);
                    ID3D11DeviceContext_CSSetUnorderedAccessViews(Ctx, 0, 1, &uav, NULL);
                    ID3D11DeviceContext_Dispatch(Ctx, 2, 2, 1);
                    ID3D11UnorderedAccessView *nullUav = NULL;
                    ID3D11DeviceContext_CSSetUnorderedAccessViews(Ctx, 0, 1, &nullUav, NULL);
                    ID3D11DeviceContext_CSSetShader(Ctx, NULL, NULL, 0);

                    ID3D11DeviceContext_CopyResource(Ctx, (ID3D11Resource *)stg, (ID3D11Resource *)tex);
                    D3D11_MAPPED_SUBRESOURCE m;
                    memset(&m, 0, sizeof(m));
                    if (SUCCEEDED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)stg, 0, D3D11_MAP_READ, 0, &m)) && m.pData) {
                        const uint8_t *p = (const uint8_t *)m.pData;
                        /* R = 0.251 + 0.25 = 0.501 (~128), G = 0.502 * 0.5 = 0.251 (~64), B = 1.0 - 0.251 = 0.749 (~191), A = 255 */
                        rwLoadOk = (abs((int)p[0] - 128) <= 2 &&
                                    abs((int)p[1] - 64)  <= 2 &&
                                    abs((int)p[2] - 191) <= 2 &&
                                    p[3] == 255u);
                        ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)stg, 0);
                    }
                }
            }
            if (stg) ID3D11Texture2D_Release(stg);
            if (uav) ID3D11UnorderedAccessView_Release(uav);
            if (tex) ID3D11Texture2D_Release(tex);
            ID3D11ComputeShader_Release(csRw);
        }
    }

    /* 4. BD-08c: RWTexture2D<uint> InterlockedAdd + RWTexture2DArray GetDimensions + RWBuffer<float4> */
    {
        ID3D11ComputeShader *csAA = NULL;
        if (SUCCEEDED(ID3D11Device_CreateComputeShader(
                Dev, g_CsImgAtomicArrayDxbc, sizeof(g_CsImgAtomicArrayDxbc), NULL, &csAA))) {
            uint32_t zeroInit[64];
            memset(zeroInit, 0, sizeof(zeroInit));
            D3D11_SUBRESOURCE_DATA sd0 = { zeroInit, 8u * 4u, 0u };

            D3D11_TEXTURE2D_DESC tdA;
            memset(&tdA, 0, sizeof(tdA));
            tdA.Width = 8; tdA.Height = 8; tdA.MipLevels = 1; tdA.ArraySize = 1;
            tdA.Format = DXGI_FORMAT_R32_UINT; tdA.SampleDesc.Count = 1;
            tdA.Usage = D3D11_USAGE_DEFAULT; tdA.BindFlags = D3D11_BIND_UNORDERED_ACCESS;

            D3D11_TEXTURE2D_DESC tdArr;
            memset(&tdArr, 0, sizeof(tdArr));
            tdArr.Width = 8; tdArr.Height = 8; tdArr.MipLevels = 1; tdArr.ArraySize = 3;
            tdArr.Format = DXGI_FORMAT_R8G8B8A8_UNORM; tdArr.SampleDesc.Count = 1;
            tdArr.Usage = D3D11_USAGE_DEFAULT; tdArr.BindFlags = D3D11_BIND_UNORDERED_ACCESS;

            float bufInit[64 * 4];
            for (UINT i = 0u; i < 64u; ++i) {
                bufInit[i * 4u + 0u] = 0.25f;
                bufInit[i * 4u + 1u] = 0.50f;
                bufInit[i * 4u + 2u] = 0.0f;
                bufInit[i * 4u + 3u] = 1.0f;
            }
            D3D11_BUFFER_DESC bd;
            memset(&bd, 0, sizeof(bd));
            bd.ByteWidth = sizeof(bufInit);
            bd.Usage     = D3D11_USAGE_DEFAULT;
            bd.BindFlags = D3D11_BIND_UNORDERED_ACCESS;
            D3D11_SUBRESOURCE_DATA bsd = { bufInit, 0u, 0u };

            ID3D11Texture2D *tAtom = NULL, *tArr = NULL, *sAtom = NULL, *sArr = NULL;
            ID3D11Buffer *bTyp = NULL, *sTyp = NULL;
            ID3D11UnorderedAccessView *uavs[3] = { NULL, NULL, NULL };

            D3D11_UNORDERED_ACCESS_VIEW_DESC uvdArr;
            memset(&uvdArr, 0, sizeof(uvdArr));
            uvdArr.Format                    = DXGI_FORMAT_R8G8B8A8_UNORM;
            uvdArr.ViewDimension             = D3D11_UAV_DIMENSION_TEXTURE2DARRAY;
            uvdArr.Texture2DArray.ArraySize  = 3;

            D3D11_UNORDERED_ACCESS_VIEW_DESC uvdBuf;
            memset(&uvdBuf, 0, sizeof(uvdBuf));
            uvdBuf.Format             = DXGI_FORMAT_R32G32B32A32_FLOAT;
            uvdBuf.ViewDimension      = D3D11_UAV_DIMENSION_BUFFER;
            uvdBuf.Buffer.NumElements = 64;

            if (SUCCEEDED(ID3D11Device_CreateTexture2D(Dev, &tdA, &sd0, &tAtom)) &&
                SUCCEEDED(ID3D11Device_CreateTexture2D(Dev, &tdArr, NULL, &tArr)) &&
                SUCCEEDED(ID3D11Device_CreateBuffer(Dev, &bd, &bsd, &bTyp)) &&
                SUCCEEDED(ID3D11Device_CreateUnorderedAccessView(Dev, (ID3D11Resource *)tAtom, NULL, &uavs[0])) &&
                SUCCEEDED(ID3D11Device_CreateUnorderedAccessView(Dev, (ID3D11Resource *)tArr, &uvdArr, &uavs[1])) &&
                SUCCEEDED(ID3D11Device_CreateUnorderedAccessView(Dev, (ID3D11Resource *)bTyp, &uvdBuf, &uavs[2]))) {
                tdA.Usage = D3D11_USAGE_STAGING; tdA.BindFlags = 0; tdA.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
                tdArr.Usage = D3D11_USAGE_STAGING; tdArr.BindFlags = 0; tdArr.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
                bd.Usage = D3D11_USAGE_STAGING; bd.BindFlags = 0; bd.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
                if (SUCCEEDED(ID3D11Device_CreateTexture2D(Dev, &tdA, NULL, &sAtom)) &&
                    SUCCEEDED(ID3D11Device_CreateTexture2D(Dev, &tdArr, NULL, &sArr)) &&
                    SUCCEEDED(ID3D11Device_CreateBuffer(Dev, &bd, NULL, &sTyp))) {
                    ID3D11DeviceContext_CSSetShader(Ctx, csAA, NULL, 0);
                    ID3D11DeviceContext_CSSetUnorderedAccessViews(Ctx, 0, 3, uavs, NULL);
                    ID3D11DeviceContext_Dispatch(Ctx, 1, 1, 1); /* 64 threads */
                    ID3D11UnorderedAccessView *null3[3] = { NULL, NULL, NULL };
                    ID3D11DeviceContext_CSSetUnorderedAccessViews(Ctx, 0, 3, null3, NULL);
                    ID3D11DeviceContext_CSSetShader(Ctx, NULL, NULL, 0);

                    ID3D11DeviceContext_CopyResource(Ctx, (ID3D11Resource *)sAtom, (ID3D11Resource *)tAtom);
                    ID3D11DeviceContext_CopyResource(Ctx, (ID3D11Resource *)sArr,  (ID3D11Resource *)tArr);
                    ID3D11DeviceContext_CopyResource(Ctx, (ID3D11Resource *)sTyp,  (ID3D11Resource *)bTyp);

                    BOOL okA = FALSE, okArr = TRUE, okB = FALSE;
                    D3D11_MAPPED_SUBRESOURCE m;
                    if (SUCCEEDED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)sAtom, 0, D3D11_MAP_READ, 0, &m))) {
                        okA = (((const uint32_t *)m.pData)[0] == 192u);
                        ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)sAtom, 0);
                    }
                    for (UINT z = 0u; z < 3u; ++z) {
                        if (SUCCEEDED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)sArr, z, D3D11_MAP_READ, 0, &m))) {
                            const uint8_t *p = (const uint8_t *)m.pData;
                            int expR = (int)(((z + 1u) * 255u + 2u) / 4u);
                            /* w=8 -> 8/64 = 0.125 (~32), elems=3 -> 3/8 = 0.375 (~96) */
                            if (abs((int)p[0] - expR) > 2 || abs((int)p[1] - 32) > 2 || abs((int)p[2] - 96) > 2 || p[3] != 255u) {
                                okArr = FALSE;
                            }
                            ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)sArr, z);
                        } else {
                            okArr = FALSE;
                        }
                    }
                    if (SUCCEEDED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)sTyp, 0, D3D11_MAP_READ, 0, &m))) {
                        const float *f = (const float *)m.pData;
                        okB = (fabsf(f[0] - 0.75f) < 1e-4f && fabsf(f[1] - 0.75f) < 1e-4f &&
                               fabsf(f[2] - 0.75f) < 1e-4f && fabsf(f[3] - 1.0f)  < 1e-4f);
                        ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)sTyp, 0);
                    }
                    atomArrOk = (okA && okArr && okB);
                }
            }
            if (sTyp) ID3D11Buffer_Release(sTyp);
            if (sArr) ID3D11Texture2D_Release(sArr);
            if (sAtom) ID3D11Texture2D_Release(sAtom);
            for (UINT i = 0u; i < 3u; ++i) if (uavs[i]) ID3D11UnorderedAccessView_Release(uavs[i]);
            if (bTyp) ID3D11Buffer_Release(bTyp);
            if (tArr) ID3D11Texture2D_Release(tArr);
            if (tAtom) ID3D11Texture2D_Release(tAtom);
            ID3D11ComputeShader_Release(csAA);
        }
    }

    /* 5. BD-08d: Pixel Shader OMSetRenderTargetsAndUnorderedAccessViews + SRV Hazard Readback */
    {
        ID3D11Texture2D *rt0 = NULL, *stg0 = NULL, *uavTex = NULL, *rt1 = NULL, *stg1 = NULL;
        ID3D11RenderTargetView *rtv0 = NULL, *rtv1 = NULL;
        ID3D11UnorderedAccessView *psUav = NULL;
        ID3D11ShaderResourceView *uavSrv = NULL;
        ID3D11VertexShader *vsCol = NULL, *vsTex = NULL;
        ID3D11PixelShader  *psUavSh = NULL, *psTex = NULL;
        ID3D11InputLayout  *ilCol = NULL, *ilTex = NULL;
        ID3D11Buffer       *vbCol = NULL, *vbUv = NULL, *cb = NULL;
        ID3D11SamplerState *samp = NULL;

        D3D11_TEXTURE2D_DESC utd;
        memset(&utd, 0, sizeof(utd));
        utd.Width = 32; utd.Height = 32; utd.MipLevels = 1; utd.ArraySize = 1;
        utd.Format = DXGI_FORMAT_R8G8B8A8_UNORM; utd.SampleDesc.Count = 1;
        utd.Usage = D3D11_USAGE_DEFAULT;
        utd.BindFlags = D3D11_BIND_UNORDERED_ACCESS | D3D11_BIND_SHADER_RESOURCE;

        if (CreateRtAndStaging(Dev, 32, 32, DXGI_FORMAT_B8G8R8A8_UNORM, 0, &rt0, &rtv0, &stg0) &&
            CreateRtAndStaging(Dev, 32, 32, DXGI_FORMAT_B8G8R8A8_UNORM, 0, &rt1, &rtv1, &stg1) &&
            SUCCEEDED(ID3D11Device_CreateTexture2D(Dev, &utd, NULL, &uavTex)) &&
            SUCCEEDED(ID3D11Device_CreateUnorderedAccessView(Dev, (ID3D11Resource *)uavTex, NULL, &psUav)) &&
            SUCCEEDED(ID3D11Device_CreateShaderResourceView(Dev, (ID3D11Resource *)uavTex, NULL, &uavSrv)) &&
            SUCCEEDED(ID3D11Device_CreateVertexShader(Dev, g_VsFullColorDxbc, sizeof(g_VsFullColorDxbc), NULL, &vsCol)) &&
            SUCCEEDED(ID3D11Device_CreatePixelShader(Dev, g_PsUavWriteDxbc, sizeof(g_PsUavWriteDxbc), NULL, &psUavSh)) &&
            SUCCEEDED(ID3D11Device_CreateVertexShader(Dev, g_VsFullTexDxbc, sizeof(g_VsFullTexDxbc), NULL, &vsTex)) &&
            SUCCEEDED(ID3D11Device_CreatePixelShader(Dev, g_PsFullTexDxbc, sizeof(g_PsFullTexDxbc), NULL, &psTex))) {
            static const D3D11_INPUT_ELEMENT_DESC elCol[2] = {
                { "POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT,    0,  0, D3D11_INPUT_PER_VERTEX_DATA, 0 },
                { "COLOR",    0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0 },
            };
            static const D3D11_INPUT_ELEMENT_DESC elUv[2] = {
                { "POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0,  0, D3D11_INPUT_PER_VERTEX_DATA, 0 },
                { "TEXCOORD", 0, DXGI_FORMAT_R32G32_FLOAT,    0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0 },
            };
            static const POS_COL_VERT qCol[4] = {
                { -1.0f,  1.0f, 0.5f, 1.0f, 0.0f, 0.0f, 1.0f },
                {  1.0f,  1.0f, 0.5f, 1.0f, 0.0f, 0.0f, 1.0f },
                { -1.0f, -1.0f, 0.5f, 1.0f, 0.0f, 0.0f, 1.0f },
                {  1.0f, -1.0f, 0.5f, 1.0f, 0.0f, 0.0f, 1.0f },
            };
            static const POS_UV_VERT qUv[4] = {
                { -1.0f,  1.0f, 0.5f, 0.0f, 0.0f },
                {  1.0f,  1.0f, 0.5f, 1.0f, 0.0f },
                { -1.0f, -1.0f, 0.5f, 0.0f, 1.0f },
                {  1.0f, -1.0f, 0.5f, 1.0f, 1.0f },
            };
            float one4[4] = { 1.0f, 1.0f, 1.0f, 1.0f };
            D3D11_SAMPLER_DESC sd;
            memset(&sd, 0, sizeof(sd));
            sd.Filter = D3D11_FILTER_MIN_MAG_MIP_POINT;
            sd.AddressU = sd.AddressV = sd.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
            if (SUCCEEDED(ID3D11Device_CreateInputLayout(Dev, elCol, 2, g_VsFullColorDxbc, sizeof(g_VsFullColorDxbc), &ilCol)) &&
                SUCCEEDED(ID3D11Device_CreateInputLayout(Dev, elUv, 2, g_VsFullTexDxbc, sizeof(g_VsFullTexDxbc), &ilTex)) &&
                SUCCEEDED(ID3D11Device_CreateSamplerState(Dev, &sd, &samp))) {
                vbCol = CreateSimpleBuffer(Dev, D3D11_BIND_VERTEX_BUFFER, D3D11_USAGE_DEFAULT, 0, qCol, sizeof(qCol));
                vbUv  = CreateSimpleBuffer(Dev, D3D11_BIND_VERTEX_BUFFER, D3D11_USAGE_DEFAULT, 0, qUv,  sizeof(qUv));
                cb    = CreateSimpleBuffer(Dev, D3D11_BIND_CONSTANT_BUFFER, D3D11_USAGE_DEFAULT, 0, one4, sizeof(one4));
                if (vbCol && vbUv && cb) {
                    D3D11_VIEWPORT vp = { 0.0f, 0.0f, 32.0f, 32.0f, 0.0f, 1.0f };
                    ID3D11DeviceContext_ClearState(Ctx);
                    ID3D11DeviceContext_RSSetViewports(Ctx, 1, &vp);
                    float zeroC[4] = { 0, 0, 0, 1 };
                    ID3D11DeviceContext_ClearRenderTargetView(Ctx, rtv0, zeroC);
                    ID3D11DeviceContext_OMSetRenderTargetsAndUnorderedAccessViews(
                        Ctx, 1, &rtv0, NULL, 1, 1, &psUav, NULL);
                    UINT stride = sizeof(POS_COL_VERT), off = 0;
                    ID3D11DeviceContext_IASetInputLayout(Ctx, ilCol);
                    ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &vbCol, &stride, &off);
                    ID3D11DeviceContext_IASetPrimitiveTopology(Ctx, D3D11_PRIMITIVE_TOPOLOGY_TRIANGLESTRIP);
                    ID3D11DeviceContext_VSSetShader(Ctx, vsCol, NULL, 0);
                    ID3D11DeviceContext_PSSetShader(Ctx, psUavSh, NULL, 0);
                    ID3D11DeviceContext_PSSetConstantBuffers(Ctx, 0, 1, &cb);
                    ID3D11DeviceContext_Draw(Ctx, 4, 0);

                    /* Immediately unbind OM UAV and sample uavTex as PS SRV (tests LastWrittenPassId barrier!) */
                    ID3D11DeviceContext_OMSetRenderTargets(Ctx, 1, &rtv1, NULL);
                    UINT uvStride = sizeof(POS_UV_VERT);
                    ID3D11DeviceContext_IASetInputLayout(Ctx, ilTex);
                    ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &vbUv, &uvStride, &off);
                    ID3D11DeviceContext_VSSetShader(Ctx, vsTex, NULL, 0);
                    ID3D11DeviceContext_PSSetShader(Ctx, psTex, NULL, 0);
                    ID3D11DeviceContext_PSSetShaderResources(Ctx, 0, 1, &uavSrv);
                    ID3D11DeviceContext_PSSetSamplers(Ctx, 0, 1, &samp);
                    ID3D11DeviceContext_Draw(Ctx, 4, 0);

                    uint32_t px0 = 0, px1 = 0;
                    if (ReadPixelBgra(Ctx, rt0, stg0, 16, 16, &px0) &&
                        ReadPixelBgra(Ctx, rt1, stg1, 16, 16, &px1)) {
                        psUavOk = PixelNearBgra(px0, 255, 0, 0, 255, 2) &&
                                  PixelNearBgra(px1, 64, 191, 128, 255, 2);
                    }
                }
            }
        }
        ID3D11DeviceContext_ClearState(Ctx);
        if (samp)    ID3D11SamplerState_Release(samp);
        if (cb)      ID3D11Buffer_Release(cb);
        if (vbUv)    ID3D11Buffer_Release(vbUv);
        if (vbCol)   ID3D11Buffer_Release(vbCol);
        if (ilTex)   ID3D11InputLayout_Release(ilTex);
        if (ilCol)   ID3D11InputLayout_Release(ilCol);
        if (psTex)   ID3D11PixelShader_Release(psTex);
        if (vsTex)   ID3D11VertexShader_Release(vsTex);
        if (psUavSh) ID3D11PixelShader_Release(psUavSh);
        if (vsCol)   ID3D11VertexShader_Release(vsCol);
        if (uavSrv)  ID3D11ShaderResourceView_Release(uavSrv);
        if (psUav)   ID3D11UnorderedAccessView_Release(psUav);
        if (uavTex)  ID3D11Texture2D_Release(uavTex);
        if (stg1)    ID3D11Texture2D_Release(stg1);
        if (rtv1)    ID3D11RenderTargetView_Release(rtv1);
        if (rt1)     ID3D11Texture2D_Release(rt1);
        if (stg0)    ID3D11Texture2D_Release(stg0);
        if (rtv0)    ID3D11RenderTargetView_Release(rtv0);
        if (rt0)     ID3D11Texture2D_Release(rt0);
    }

    /* 6. BD-07: Mid-Pass Stencil Clear Quad Folding (64 Stencil-Then-Cover Paths in 1 Pass) */
    {
        ID3D11Texture2D *rt = NULL, *stg = NULL, *ds = NULL;
        ID3D11RenderTargetView *rtv = NULL;
        ID3D11DepthStencilView *dsv = NULL;
        ID3D11DepthStencilState *dssMask = NULL, *dssCover = NULL;
        ID3D11BlendState *bsNoColor = NULL;
        ID3D11VertexShader *vs = NULL;
        ID3D11PixelShader  *ps = NULL;
        ID3D11InputLayout  *il = NULL;
        ID3D11Buffer       *vb = NULL, *cb = NULL;

        D3D11_TEXTURE2D_DESC dsd;
        memset(&dsd, 0, sizeof(dsd));
        dsd.Width = 128; dsd.Height = 128; dsd.MipLevels = 1; dsd.ArraySize = 1;
        dsd.Format = DXGI_FORMAT_D24_UNORM_S8_UINT; dsd.SampleDesc.Count = 1;
        dsd.Usage = D3D11_USAGE_DEFAULT; dsd.BindFlags = D3D11_BIND_DEPTH_STENCIL;

        D3D11_DEPTH_STENCIL_DESC md;
        memset(&md, 0, sizeof(md));
        md.StencilEnable              = TRUE;
        md.StencilReadMask            = 0xFFu;
        md.StencilWriteMask           = 0xFFu;
        md.FrontFace.StencilFailOp    = D3D11_STENCIL_OP_KEEP;
        md.FrontFace.StencilDepthFailOp = D3D11_STENCIL_OP_KEEP;
        md.FrontFace.StencilPassOp    = D3D11_STENCIL_OP_INVERT;
        md.FrontFace.StencilFunc      = D3D11_COMPARISON_ALWAYS;
        md.BackFace                   = md.FrontFace;

        D3D11_DEPTH_STENCIL_DESC cd = md;
        cd.FrontFace.StencilPassOp = D3D11_STENCIL_OP_ZERO;
        cd.FrontFace.StencilFunc   = D3D11_COMPARISON_NOT_EQUAL;
        cd.BackFace                = cd.FrontFace;

        D3D11_BLEND_DESC bnc;
        memset(&bnc, 0, sizeof(bnc));
        bnc.RenderTarget[0].RenderTargetWriteMask = 0u;

        if (CreateRtAndStaging(Dev, 128, 128, DXGI_FORMAT_B8G8R8A8_UNORM, 0, &rt, &rtv, &stg) &&
            SUCCEEDED(ID3D11Device_CreateTexture2D(Dev, &dsd, NULL, &ds)) &&
            SUCCEEDED(ID3D11Device_CreateDepthStencilView(Dev, (ID3D11Resource *)ds, NULL, &dsv)) &&
            SUCCEEDED(ID3D11Device_CreateDepthStencilState(Dev, &md, &dssMask)) &&
            SUCCEEDED(ID3D11Device_CreateDepthStencilState(Dev, &cd, &dssCover)) &&
            SUCCEEDED(ID3D11Device_CreateBlendState(Dev, &bnc, &bsNoColor)) &&
            SUCCEEDED(ID3D11Device_CreateVertexShader(Dev, g_VsFullColorDxbc, sizeof(g_VsFullColorDxbc), NULL, &vs)) &&
            SUCCEEDED(ID3D11Device_CreatePixelShader(Dev, g_PsFullColorDxbc, sizeof(g_PsFullColorDxbc), NULL, &ps))) {
            static const D3D11_INPUT_ELEMENT_DESC elCol[2] = {
                { "POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT,    0,  0, D3D11_INPUT_PER_VERTEX_DATA, 0 },
                { "COLOR",    0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0 },
            };
            /* 64 8x8 cells in an 8x8 grid across 128x128 (each cell 16x16 px, interior 8x8 px) */
            POS_COL_VERT *verts = (POS_COL_VERT *)malloc(64u * 6u * sizeof(POS_COL_VERT));
            if (verts && SUCCEEDED(ID3D11Device_CreateInputLayout(Dev, elCol, 2, g_VsFullColorDxbc, sizeof(g_VsFullColorDxbc), &il))) {
                for (UINT p = 0u; p < 64u; ++p) {
                    UINT gx = p & 7u, gy = p >> 3u;
                    float x0 = -1.0f + ((float)(gx * 16u + 4u) / 64.0f);
                    float x1 = -1.0f + ((float)(gx * 16u + 12u) / 64.0f);
                    float y0 =  1.0f - ((float)(gy * 16u + 4u) / 64.0f);
                    float y1 =  1.0f - ((float)(gy * 16u + 12u) / 64.0f);
                    POS_COL_VERT *v = &verts[p * 6u];
                    POS_COL_VERT c0 = { x0, y0, 0.5f, 0.25f, 0.75f, 1.0f, 1.0f };
                    POS_COL_VERT c1 = { x1, y0, 0.5f, 0.25f, 0.75f, 1.0f, 1.0f };
                    POS_COL_VERT c2 = { x0, y1, 0.5f, 0.25f, 0.75f, 1.0f, 1.0f };
                    POS_COL_VERT c3 = { x1, y1, 0.5f, 0.25f, 0.75f, 1.0f, 1.0f };
                    v[0] = c0; v[1] = c1; v[2] = c2;
                    v[3] = c2; v[4] = c1; v[5] = c3;
                }
                float one4[4] = { 1.0f, 1.0f, 1.0f, 1.0f };
                vb = CreateSimpleBuffer(Dev, D3D11_BIND_VERTEX_BUFFER, D3D11_USAGE_DEFAULT, 0, verts, 64u * 6u * sizeof(POS_COL_VERT));
                cb = CreateSimpleBuffer(Dev, D3D11_BIND_CONSTANT_BUFFER, D3D11_USAGE_DEFAULT, 0, one4, sizeof(one4));
                if (vb && cb) {
                    D3D11_VIEWPORT vp = { 0.0f, 0.0f, 128.0f, 128.0f, 0.0f, 1.0f };
                    float bg[4] = { 0.1f, 0.1f, 0.1f, 1.0f };
                    ID3D11DeviceContext_ClearState(Ctx);
                    ID3D11DeviceContext_RSSetViewports(Ctx, 1, &vp);
                    ID3D11DeviceContext_OMSetRenderTargets(Ctx, 1, &rtv, dsv);
                    ID3D11DeviceContext_ClearRenderTargetView(Ctx, rtv, bg);
                    UINT stride = sizeof(POS_COL_VERT), off = 0;
                    ID3D11DeviceContext_IASetInputLayout(Ctx, il);
                    ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &vb, &stride, &off);
                    ID3D11DeviceContext_IASetPrimitiveTopology(Ctx, D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
                    ID3D11DeviceContext_VSSetShader(Ctx, vs, NULL, 0);
                    ID3D11DeviceContext_PSSetConstantBuffers(Ctx, 0, 1, &cb);

                    for (UINT p = 0u; p < 64u; ++p) {
                        ID3D11DeviceContext_ClearDepthStencilView(Ctx, dsv, D3D11_CLEAR_STENCIL, 1.0f, 0u);
                        ID3D11DeviceContext_OMSetBlendState(Ctx, bsNoColor, NULL, 0xFFFFFFFFu);
                        ID3D11DeviceContext_OMSetDepthStencilState(Ctx, dssMask, 0u);
                        ID3D11DeviceContext_PSSetShader(Ctx, NULL, NULL, 0);
                        ID3D11DeviceContext_Draw(Ctx, 6u, p * 6u);

                        ID3D11DeviceContext_OMSetBlendState(Ctx, NULL, NULL, 0xFFFFFFFFu);
                        ID3D11DeviceContext_OMSetDepthStencilState(Ctx, dssCover, 0u);
                        ID3D11DeviceContext_PSSetShader(Ctx, ps, NULL, 0);
                        ID3D11DeviceContext_Draw(Ctx, 6u, p * 6u);
                    }

                    uint32_t pxIn0 = 0, pxIn63 = 0, pxOut = 0;
                    if (ReadPixelBgra(Ctx, rt, stg, 8, 8, &pxIn0) &&
                        ReadPixelBgra(Ctx, rt, stg, 7 * 16 + 8, 7 * 16 + 8, &pxIn63) &&
                        ReadPixelBgra(Ctx, rt, stg, 1, 1, &pxOut)) {
                        stencilOk = PixelNearBgra(pxIn0, 64, 191, 255, 255, 2) &&
                                    PixelNearBgra(pxIn63, 64, 191, 255, 255, 2) &&
                                    PixelNearBgra(pxOut, 26, 26, 26, 255, 2);
                    }
                }
            }
            if (verts) free(verts);
        }
        ID3D11DeviceContext_ClearState(Ctx);
        if (cb)        ID3D11Buffer_Release(cb);
        if (vb)        ID3D11Buffer_Release(vb);
        if (il)        ID3D11InputLayout_Release(il);
        if (ps)        ID3D11PixelShader_Release(ps);
        if (vs)        ID3D11VertexShader_Release(vs);
        if (bsNoColor) ID3D11BlendState_Release(bsNoColor);
        if (dssCover)  ID3D11DepthStencilState_Release(dssCover);
        if (dssMask)   ID3D11DepthStencilState_Release(dssMask);
        if (dsv)       ID3D11DepthStencilView_Release(dsv);
        if (ds)        ID3D11Texture2D_Release(ds);
        if (stg)       ID3D11Texture2D_Release(stg);
        if (rtv)       ID3D11RenderTargetView_Release(rtv);
        if (rt)        ID3D11Texture2D_Release(rt);
    }

    BOOL allW3 = (capsOk && dawnOk && rwLoadOk && atomArrOk && psUavOk && stencilOk);
    printf("  [7h] Wave 3 Stencil & Typed UAVs (Caps=%s DawnRgba=%s RwLoadMod=%s AtomArrBuf=%s PsUav=%s StencilFold=%s) -> %s\n",
           capsOk    ? "OK" : "FAIL",
           dawnOk    ? "OK" : "FAIL",
           rwLoadOk  ? "OK" : "FAIL",
           atomArrOk ? "OK" : "FAIL",
           psUavOk   ? "OK" : "FAIL",
           stencilOk ? "OK" : "FAIL",
           allW3     ? "PASS" : "FAIL");
    return allW3;
}

static BOOL TestVertexIdClipDistAndDynSrv(ID3D11Device *Dev, ID3D11DeviceContext *Ctx)
{
    BOOL vidClipSrvOk  = FALSE;
    BOOL revVpOk       = FALSE;
    BOOL icbOobOk      = FALSE;
    BOOL subCopyZElide = FALSE;

    ID3D11Texture2D *rt = NULL, *stg = NULL, *ds = NULL;
    ID3D11RenderTargetView *rtv = NULL;
    ID3D11DepthStencilView *dsv = NULL;
    ID3D11DepthStencilState *dssGeq = NULL, *dssOff = NULL, *dssRoGeq = NULL;
    ID3D11VertexShader *vs = NULL;
    ID3D11PixelShader  *ps = NULL, *psIcb = NULL;
    ID3D11Buffer       *cb = NULL, *cbSmall = NULL, *dynBuf = NULL;
    ID3D11ShaderResourceView *dynSrv = NULL;

    D3D11_BUFFER_DESC cbd;
    memset(&cbd, 0, sizeof(cbd));
    cbd.ByteWidth      = 16u;
    cbd.Usage          = D3D11_USAGE_DYNAMIC;
    cbd.BindFlags      = D3D11_BIND_CONSTANT_BUFFER;
    cbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;

    float smallCbInit[8] = {
        0.10f, 0.10f, 0.10f, 0.0f,
        0.75f, 0.75f, 0.75f, 0.0f
    };

    /* 32 KB dynamic SRV buffer (> 16 KB arena threshold -> exercises DynBoRing + VC7_DIRTY_SRV) */
    D3D11_BUFFER_DESC dbd;
    memset(&dbd, 0, sizeof(dbd));
    dbd.ByteWidth      = 32768u;
    dbd.Usage          = D3D11_USAGE_DYNAMIC;
    dbd.BindFlags      = D3D11_BIND_SHADER_RESOURCE;
    dbd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;

    D3D11_SHADER_RESOURCE_VIEW_DESC srvd;
    memset(&srvd, 0, sizeof(srvd));
    srvd.Format              = DXGI_FORMAT_R32G32B32A32_UINT;
    srvd.ViewDimension       = D3D11_SRV_DIMENSION_BUFFER;
    srvd.Buffer.FirstElement = 0u;
    srvd.Buffer.NumElements  = 2048u;

    D3D11_TEXTURE2D_DESC dsd;
    memset(&dsd, 0, sizeof(dsd));
    dsd.Width            = 64u;
    dsd.Height           = 64u;
    dsd.MipLevels        = 1u;
    dsd.ArraySize        = 1u;
    dsd.Format           = DXGI_FORMAT_D32_FLOAT;
    dsd.SampleDesc.Count = 1u;
    dsd.Usage            = D3D11_USAGE_DEFAULT;
    dsd.BindFlags        = D3D11_BIND_DEPTH_STENCIL;

    D3D11_DEPTH_STENCIL_DESC dd;
    memset(&dd, 0, sizeof(dd));
    dd.DepthEnable    = TRUE;
    dd.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ALL;
    dd.DepthFunc      = D3D11_COMPARISON_GREATER_EQUAL;

    D3D11_DEPTH_STENCIL_DESC ddOff;
    memset(&ddOff, 0, sizeof(ddOff));
    ddOff.DepthEnable   = FALSE;
    ddOff.StencilEnable = FALSE;

    D3D11_DEPTH_STENCIL_DESC ddRo = dd;
    ddRo.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ZERO;

    cbSmall = CreateSimpleBuffer(
        Dev, D3D11_BIND_CONSTANT_BUFFER, D3D11_USAGE_DEFAULT, 0, smallCbInit, sizeof(smallCbInit));

    if (CreateRtAndStaging(Dev, 64, 64, DXGI_FORMAT_B8G8R8A8_UNORM, 0, &rt, &rtv, &stg) &&
        cbSmall != NULL &&
        SUCCEEDED(ID3D11Device_CreateTexture2D(Dev, &dsd, NULL, &ds)) &&
        SUCCEEDED(ID3D11Device_CreateDepthStencilView(Dev, (ID3D11Resource *)ds, NULL, &dsv)) &&
        SUCCEEDED(ID3D11Device_CreateDepthStencilState(Dev, &dd, &dssGeq)) &&
        SUCCEEDED(ID3D11Device_CreateDepthStencilState(Dev, &ddOff, &dssOff)) &&
        SUCCEEDED(ID3D11Device_CreateDepthStencilState(Dev, &ddRo, &dssRoGeq)) &&
        SUCCEEDED(ID3D11Device_CreateBuffer(Dev, &cbd, NULL, &cb)) &&
        SUCCEEDED(ID3D11Device_CreateBuffer(Dev, &dbd, NULL, &dynBuf)) &&
        SUCCEEDED(ID3D11Device_CreateShaderResourceView(Dev, (ID3D11Resource *)dynBuf, &srvd, &dynSrv)) &&
        SUCCEEDED(ID3D11Device_CreateVertexShader(Dev, g_VsVertexIdClipDxbc, sizeof(g_VsVertexIdClipDxbc), NULL, &vs)) &&
        SUCCEEDED(ID3D11Device_CreatePixelShader(Dev, g_PsDynTexelDxbc, sizeof(g_PsDynTexelDxbc), NULL, &ps)) &&
        SUCCEEDED(ID3D11Device_CreatePixelShader(Dev, g_PsIcbAndDynUboDxbc, sizeof(g_PsIcbAndDynUboDxbc), NULL, &psIcb))) {

        D3D11_VIEWPORT vp = { 0.0f, 0.0f, 64.0f, 64.0f, 0.0f, 1.0f };
        float clearBlue[4] = { 0.0f, 0.0f, 200.0f / 255.0f, 1.0f };
        ID3D11DeviceContext_ClearState(Ctx);
        ID3D11DeviceContext_RSSetViewports(Ctx, 1, &vp);
        ID3D11DeviceContext_OMSetRenderTargets(Ctx, 1, &rtv, NULL);
        ID3D11DeviceContext_ClearRenderTargetView(Ctx, rtv, clearBlue);
        /* Null input layout & no bound VB: fullscreen triangle generated purely from SV_VertexID */
        ID3D11DeviceContext_IASetInputLayout(Ctx, NULL);
        ID3D11DeviceContext_IASetPrimitiveTopology(Ctx, D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
        ID3D11DeviceContext_VSSetShader(Ctx, vs, NULL, 0);
        ID3D11DeviceContext_VSSetConstantBuffers(Ctx, 0, 1, &cb);
        ID3D11DeviceContext_PSSetShader(Ctx, ps, NULL, 0);
        ID3D11DeviceContext_PSSetShaderResources(Ctx, 0, 1, &dynSrv);

        D3D11_MAPPED_SUBRESOURCE m;
        /* Draw 1: StartVertexLocation=7, clip=(+x, +y) -> top-right quadrant only, DynSrv=(200, 40, 20, 255) */
        if (SUCCEEDED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)cb, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
            float c0[4] = { 1.0f, 1.0f, 0.5f, 1.0f };
            memcpy(m.pData, c0, sizeof(c0));
            ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)cb, 0);
        }
        if (SUCCEEDED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)dynBuf, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
            uint32_t u0[4] = { 200u, 40u, 20u, 255u };
            memcpy(m.pData, u0, sizeof(u0));
            ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)dynBuf, 0);
        }
        ID3D11DeviceContext_Draw(Ctx, 3u, 7u);

        /* Draw 2 (same render pass -> hotAp): StartVertexLocation=13, clip=(+x, -y) -> bottom-right only, DynSrv=(20, 220, 60, 255) */
        if (SUCCEEDED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)cb, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
            float c1[4] = { 1.0f, -1.0f, 0.5f, 1.0f };
            memcpy(m.pData, c1, sizeof(c1));
            ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)cb, 0);
        }
        if (SUCCEEDED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)dynBuf, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
            uint32_t u1[4] = { 20u, 220u, 60u, 255u };
            memcpy(m.pData, u1, sizeof(u1));
            ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)dynBuf, 0);
        }
        ID3D11DeviceContext_Draw(Ctx, 3u, 13u);

        uint32_t pxTL = 0u, pxBL = 0u, pxTR = 0u, pxBR = 0u;
        if (ReadPixelBgra(Ctx, rt, stg, 16, 16, &pxTL) &&
            ReadPixelBgra(Ctx, rt, stg, 16, 48, &pxBL) &&
            ReadPixelBgra(Ctx, rt, stg, 48, 16, &pxTR) &&
            ReadPixelBgra(Ctx, rt, stg, 48, 48, &pxBR)) {
            vidClipSrvOk = PixelNearBgra(pxTL, 0,   0,   200, 255, 2) &&
                           PixelNearBgra(pxBL, 0,   0,   200, 255, 2) &&
                           PixelNearBgra(pxTR, 200, 40,  20,  255, 2) &&
                           PixelNearBgra(pxBR, 20,  220, 60,  255, 2);
        }

        /* Sub-test 2: Reversed viewport depth (MinDepth=1, MaxDepth=0) + stale InputLayout/VB bound with SV_VertexID */
        static const D3D11_INPUT_ELEMENT_DESC dummyEl[2] = {
            { "POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT,    0,  0, D3D11_INPUT_PER_VERTEX_DATA, 0 },
            { "COLOR",    0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0 },
        };
        float tinyVbData[8] = { 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 1.0f };
        ID3D11InputLayout *staleIl = NULL;
        ID3D11Buffer *staleVb = CreateSimpleBuffer(
            Dev, D3D11_BIND_VERTEX_BUFFER, D3D11_USAGE_DEFAULT, 0, tinyVbData, sizeof(tinyVbData));
        if (staleVb && SUCCEEDED(ID3D11Device_CreateInputLayout(
                Dev, dummyEl, 2u, g_VsFullColorDxbc, sizeof(g_VsFullColorDxbc), &staleIl))) {
            UINT stStride = 28u, stOff = 0u;
            D3D11_VIEWPORT vpRev = { 0.0f, 0.0f, 64.0f, 64.0f, 1.0f, 0.0f };
            ID3D11DeviceContext_OMSetRenderTargets(Ctx, 1, &rtv, dsv);
            ID3D11DeviceContext_ClearRenderTargetView(Ctx, rtv, clearBlue);
            ID3D11DeviceContext_ClearDepthStencilView(Ctx, dsv, D3D11_CLEAR_DEPTH, 0.0f, 0u);
            ID3D11DeviceContext_OMSetDepthStencilState(Ctx, dssGeq, 0u);
            ID3D11DeviceContext_RSSetViewports(Ctx, 1, &vpRev);
            ID3D11DeviceContext_IASetInputLayout(Ctx, staleIl);
            ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &staleVb, &stStride, &stOff);
            if (SUCCEEDED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)cb, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
                /* clip=(0, 0) passes all pixels; z_ndc=0.25 maps to z_win = 1.0 + 0.25*(0-1) = 0.75 >= 0.0 */
                float c2[4] = { 0.0f, 0.0f, 0.25f, 1.0f };
                memcpy(m.pData, c2, sizeof(c2));
                ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)cb, 0);
            }
            ID3D11DeviceContext_Draw(Ctx, 3u, 19u);
            uint32_t pxRev = 0u;
            if (ReadPixelBgra(Ctx, rt, stg, 32, 32, &pxRev)) {
                revVpOk = PixelNearBgra(pxRev, 20, 220, 60, 255, 2);
            }
        }
        if (staleIl) ID3D11InputLayout_Release(staleIl);
        if (staleVb) ID3D11Buffer_Release(staleVb);

        /* Sub-test 3: Ubershader dcl_immediateConstantBuffer (icb) + static/dynamic OOB UBO zero-clamp */
        {
            ID3D11Buffer *psCbs[2] = { cb, cbSmall };
            ID3D11DeviceContext_OMSetRenderTargets(Ctx, 1, &rtv, NULL);
            ID3D11DeviceContext_OMSetDepthStencilState(Ctx, NULL, 0u);
            ID3D11DeviceContext_RSSetViewports(Ctx, 1, &vp);
            ID3D11DeviceContext_IASetInputLayout(Ctx, NULL);
            ID3D11DeviceContext_PSSetShader(Ctx, psIcb, NULL, 0);
            ID3D11DeviceContext_PSSetConstantBuffers(Ctx, 0, 2, psCbs);
            ID3D11DeviceContext_ClearRenderTargetView(Ctx, rtv, clearBlue);

            /* Left half (+x <= 0 -> clip.x = -x >= 0): icbIdx=1, uboIdx=0 (in-bounds) + static OOB [300]=0 -> (0.90, 0.35, 0.60, 1.0) */
            if (SUCCEEDED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)cb, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
                uint32_t packedIn = (0u << 4u) | 1u;
                float cIn[4] = { -1.0f, 0.0f, 0.5f, 0.0f };
                memcpy(&cIn[3], &packedIn, sizeof(uint32_t));
                memcpy(m.pData, cIn, sizeof(cIn));
                ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)cb, 0);
            }
            ID3D11DeviceContext_Draw(Ctx, 3u, 0u);

            /* Right half (+x >= 0 -> clip.x = +x >= 0): icbIdx=2, uboIdx=450 (dynamic OOB 7200B > 32B) + static OOB [300]=0 -> (0.15, 0.85, 0.35, 1.0) */
            if (SUCCEEDED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)cb, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
                uint32_t packedOob = (450u << 4u) | 2u;
                float cOob[4] = { 1.0f, 0.0f, 0.5f, 0.0f };
                memcpy(&cOob[3], &packedOob, sizeof(uint32_t));
                memcpy(m.pData, cOob, sizeof(cOob));
                ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)cb, 0);
            }
            ID3D11DeviceContext_Draw(Ctx, 3u, 0u);

            uint32_t pxIn = 0u, pxOob = 0u;
            if (ReadPixelBgra(Ctx, rt, stg, 16, 32, &pxIn) &&
                ReadPixelBgra(Ctx, rt, stg, 48, 32, &pxOob)) {
                icbOobOk = PixelNearBgra(pxIn,  230, 89,  153, 255, 3) &&
                           PixelNearBgra(pxOob, 38,  217, 89,  255, 3);
            }
        }

        /* Sub-test 4: 640x528 EFB dead-Z & read-only-Z elision + 64x64 sub-box CopySubresourceRegion MAP_READ_WRITE */
        {
            ID3D11Texture2D *efbRt = NULL, *efbDs = NULL, *efbStg = NULL;
            ID3D11RenderTargetView *efbRtv = NULL;
            ID3D11DepthStencilView *efbDsv = NULL;

            D3D11_TEXTURE2D_DESC efbDsd = dsd;
            efbDsd.Width  = 640u;
            efbDsd.Height = 528u;

            D3D11_TEXTURE2D_DESC efbStgd;
            memset(&efbStgd, 0, sizeof(efbStgd));
            efbStgd.Width            = 640u;
            efbStgd.Height           = 528u;
            efbStgd.MipLevels        = 1u;
            efbStgd.ArraySize        = 1u;
            efbStgd.Format           = DXGI_FORMAT_B8G8R8A8_UNORM;
            efbStgd.SampleDesc.Count = 1u;
            efbStgd.Usage            = D3D11_USAGE_STAGING;
            efbStgd.CPUAccessFlags   = D3D11_CPU_ACCESS_READ | D3D11_CPU_ACCESS_WRITE;

            if (CreateRtAndStaging(Dev, 640, 528, DXGI_FORMAT_B8G8R8A8_UNORM, 0, &efbRt, &efbRtv, NULL) &&
                SUCCEEDED(ID3D11Device_CreateTexture2D(Dev, &efbDsd, NULL, &efbDs)) &&
                SUCCEEDED(ID3D11Device_CreateDepthStencilView(Dev, (ID3D11Resource *)efbDs, NULL, &efbDsv)) &&
                SUCCEEDED(ID3D11Device_CreateTexture2D(Dev, &efbStgd, NULL, &efbStg))) {

                /* Pre-fill staging texture via D3D11_MAP_READ_WRITE with sentinel 0xDEADBEEF */
                if (SUCCEEDED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)efbStg, 0, D3D11_MAP_READ_WRITE, 0, &m))) {
                    for (UINT y = 0u; y < 528u; ++y) {
                        uint32_t *row = (uint32_t *)((uint8_t *)m.pData + (SIZE_T)y * m.RowPitch);
                        for (UINT x = 0u; x < 640u; ++x) {
                            row[x] = 0xDEADBEEFu;
                        }
                    }
                    ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)efbStg, 0);
                }

                D3D11_VIEWPORT vpEfb = { 0.0f, 0.0f, 640.0f, 528.0f, 0.0f, 1.0f };
                ID3D11DeviceContext_RSSetViewports(Ctx, 1, &vpEfb);
                ID3D11DeviceContext_PSSetShader(Ctx, ps, NULL, 0);

                /* Pass A: Clear efbDs to 0.0f and write z=0.50f via real draw, then Flush to DRAM */
                ID3D11DeviceContext_OMSetRenderTargets(Ctx, 1, &efbRtv, efbDsv);
                ID3D11DeviceContext_ClearRenderTargetView(Ctx, efbRtv, clearBlue);
                ID3D11DeviceContext_ClearDepthStencilView(Ctx, efbDsv, D3D11_CLEAR_DEPTH, 0.0f, 0u);
                ID3D11DeviceContext_OMSetDepthStencilState(Ctx, dssGeq, 0u);
                if (SUCCEEDED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)cb, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
                    float cWriteZ[4] = { 0.0f, 0.0f, 0.50f, 1.0f };
                    memcpy(m.pData, cWriteZ, sizeof(cWriteZ));
                    ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)cb, 0);
                }
                ID3D11DeviceContext_Draw(Ctx, 3u, 0u);
                ID3D11DeviceContext_Flush(Ctx);

                /* Pass B: Leave efbDsv bound with explicit DepthEnable=FALSE (dead-DSV Z load+store elision!) */
                ID3D11DeviceContext_OMSetDepthStencilState(Ctx, dssOff, 0u);
                if (SUCCEEDED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)dynBuf, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
                    uint32_t uGreen[4] = { 20u, 220u, 60u, 255u };
                    memcpy(m.pData, uGreen, sizeof(uGreen));
                    ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)dynBuf, 0);
                }
                ID3D11DeviceContext_Draw(Ctx, 3u, 0u);
                ID3D11DeviceContext_Flush(Ctx);

                /* Pass C: Read-only DepthFunc=GREATER_EQUAL (read-only Z store elision; efbDs must still hold 0.50f!):
                 * Draw red at z=0.25f (< 0.50f -> rejected!), then orange at z=0.75f on right half (>= 0.50f -> accepted!) */
                ID3D11DeviceContext_OMSetDepthStencilState(Ctx, dssRoGeq, 0u);
                if (SUCCEEDED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)cb, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
                    float cRej[4] = { 0.0f, 0.0f, 0.25f, 1.0f };
                    memcpy(m.pData, cRej, sizeof(cRej));
                    ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)cb, 0);
                }
                if (SUCCEEDED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)dynBuf, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
                    uint32_t uRed[4] = { 240u, 20u, 20u, 255u };
                    memcpy(m.pData, uRed, sizeof(uRed));
                    ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)dynBuf, 0);
                }
                ID3D11DeviceContext_Draw(Ctx, 3u, 0u);

                if (SUCCEEDED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)cb, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
                    float cPass[4] = { 1.0f, 0.0f, 0.75f, 1.0f };
                    memcpy(m.pData, cPass, sizeof(cPass));
                    ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)cb, 0);
                }
                if (SUCCEEDED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)dynBuf, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
                    uint32_t uOrange[4] = { 230u, 140u, 30u, 255u };
                    memcpy(m.pData, uOrange, sizeof(uOrange));
                    ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)dynBuf, 0);
                }
                ID3D11DeviceContext_Draw(Ctx, 3u, 0u);

                /* Two 64x64 sub-box EFB peeks into MAP_READ_WRITE staging texture */
                D3D11_BOX boxLeft  = { 128u,  64u, 0u, 192u, 128u, 1u }; /* x=128..192 (<320): green */
                D3D11_BOX boxRight = { 384u, 192u, 0u, 448u, 256u, 1u }; /* x=384..448 (>320): orange */
                ID3D11DeviceContext_CopySubresourceRegion(
                    Ctx, (ID3D11Resource *)efbStg, 0u, 128u, 64u, 0u, (ID3D11Resource *)efbRt, 0u, &boxLeft);
                uint32_t peekL = 0u, sentinelPre = 0u;
                if (SUCCEEDED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)efbStg, 0, D3D11_MAP_READ_WRITE, 0, &m))) {
                    peekL       = ((const uint32_t *)((const uint8_t *)m.pData + 96u * m.RowPitch))[160];
                    sentinelPre = ((const uint32_t *)((const uint8_t *)m.pData + 32u * m.RowPitch))[32];
                    ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)efbStg, 0);
                }

                ID3D11DeviceContext_CopySubresourceRegion(
                    Ctx, (ID3D11Resource *)efbStg, 0u, 384u, 192u, 0u, (ID3D11Resource *)efbRt, 0u, &boxRight);
                uint32_t peekR = 0u, sentinelPost = 0u;
                if (SUCCEEDED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)efbStg, 0, D3D11_MAP_READ_WRITE, 0, &m))) {
                    peekR        = ((const uint32_t *)((const uint8_t *)m.pData + 224u * m.RowPitch))[416];
                    sentinelPost = ((const uint32_t *)((const uint8_t *)m.pData + 32u * m.RowPitch))[32];
                    ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)efbStg, 0);
                }

                subCopyZElide = (sentinelPre == 0xDEADBEEFu) &&
                                (sentinelPost == 0xDEADBEEFu) &&
                                PixelNearBgra(peekL, 20,  220, 60, 255, 2) &&
                                PixelNearBgra(peekR, 230, 140, 30, 255, 2);
            }

            if (efbStg) ID3D11Texture2D_Release(efbStg);
            if (efbDsv) ID3D11DepthStencilView_Release(efbDsv);
            if (efbDs)  ID3D11Texture2D_Release(efbDs);
            if (efbRtv) ID3D11RenderTargetView_Release(efbRtv);
            if (efbRt)  ID3D11Texture2D_Release(efbRt);
        }
    }

    ID3D11DeviceContext_ClearState(Ctx);
    if (dynSrv)   ID3D11ShaderResourceView_Release(dynSrv);
    if (dynBuf)   ID3D11Buffer_Release(dynBuf);
    if (cbSmall)  ID3D11Buffer_Release(cbSmall);
    if (cb)       ID3D11Buffer_Release(cb);
    if (psIcb)    ID3D11PixelShader_Release(psIcb);
    if (ps)       ID3D11PixelShader_Release(ps);
    if (vs)       ID3D11VertexShader_Release(vs);
    if (dssRoGeq) ID3D11DepthStencilState_Release(dssRoGeq);
    if (dssOff)   ID3D11DepthStencilState_Release(dssOff);
    if (dssGeq)   ID3D11DepthStencilState_Release(dssGeq);
    if (dsv)      ID3D11DepthStencilView_Release(dsv);
    if (ds)       ID3D11Texture2D_Release(ds);
    if (stg)      ID3D11Texture2D_Release(stg);
    if (rtv)      ID3D11RenderTargetView_Release(rtv);
    if (rt)       ID3D11Texture2D_Release(rt);

    BOOL allOk = (vidClipSrvOk && revVpOk && icbOobOk && subCopyZElide);
    printf("  [7i] Dolphin SMG Gates (VidClipSrv=%s RevVp=%s IcbOob=%s SubCopyZElide=%s) -> %s\n",
           vidClipSrvOk  ? "OK" : "FAIL",
           revVpOk       ? "OK" : "FAIL",
           icbOobOk      ? "OK" : "FAIL",
           subCopyZElide ? "OK" : "FAIL",
           allOk         ? "PASS" : "FAIL");
    return allOk;
}

static int RunStressChildProcess(int ChildIdx, LPCWSTR ReadyEventName, LPCWSTR ReleaseEventName, LPCWSTR ShmName)
{
    HANDLE hReady   = OpenEventW(EVENT_MODIFY_STATE, FALSE, ReadyEventName);
    HANDLE hRelease = OpenEventW(SYNCHRONIZE, FALSE, ReleaseEventName);
    if (!hReady || !hRelease) {
        if (hReady)   CloseHandle(hReady);
        if (hRelease) CloseHandle(hRelease);
        return 10;
    }

    int rc = 0;
    ID3D11Device *dev = NULL;
    ID3D11DeviceContext *ctx = NULL;
    D3D_FEATURE_LEVEL fl = D3D_FEATURE_LEVEL_9_3;
    DXGI_ADAPTER_DESC desc;
    memset(&desc, 0, sizeof(desc));

    HWND hWnd = NULL;
    IDXGISwapChain1 *sc = NULL;
    ID3D11Texture2D *rtTex = NULL, *stgTex = NULL, *bbTex = NULL;
    ID3D11RenderTargetView *rtv = NULL, *bbRtv = NULL;
    ID3D11VertexShader *vs = NULL;
    ID3D11PixelShader  *ps = NULL;
    ID3D11InputLayout  *il = NULL;
    ID3D11Buffer *vb = NULL, *cb = NULL;

    if (!CreateHardwareDevice(&dev, &ctx, &fl, &desc)) {
        rc = 11;
        goto signal_and_exit;
    }

    /* Strictly verify hardware vc7umd11.dll and ZERO D3D10Warp.dll fallback */
    if (GetModuleHandleW(L"vc7umd11.dll") == NULL ||
        GetModuleHandleW(L"d3d10warp.dll") != NULL ||
        (fl != D3D_FEATURE_LEVEL_11_0 && fl != D3D_FEATURE_LEVEL_10_1)) {
        rc = 12;
        goto signal_and_exit;
    }

    /* 1. Exercise SV_DispatchThreadID compute shader */
    if (!TestComputeDispatchThreadId(dev, ctx, TRUE)) {
        rc = 13;
        goto signal_and_exit;
    }

    /* 2. Create a 128x128 swapchain + 2D quad render & present */
    WNDCLASSW wc;
    memset(&wc, 0, sizeof(wc));
    wc.lpfnWndProc   = TestWndProc;
    wc.hInstance     = GetModuleHandleW(NULL);
    wc.lpszClassName = L"Vc7StressChildWnd";
    RegisterClassW(&wc);

    hWnd = CreateWindowExW(
        0, wc.lpszClassName, L"VC7 Stress Child",
        WS_OVERLAPPEDWINDOW,
        CW_USEDEFAULT, CW_USEDEFAULT, 128, 128, NULL, NULL, wc.hInstance, NULL);
    if (hWnd) {
        IDXGIDevice *dxgiDev = NULL;
        IDXGIAdapter *adapter = NULL;
        IDXGIFactory2 *factory = NULL;
        if (SUCCEEDED(ID3D11Device_QueryInterface(dev, &kIidIdxgiDevice, (void **)&dxgiDev)) &&
            SUCCEEDED(IDXGIDevice_GetAdapter(dxgiDev, &adapter)) &&
            SUCCEEDED(IDXGIAdapter_GetParent(adapter, &kIidIdxgiFactory2, (void **)&factory))) {
            DXGI_SWAP_CHAIN_DESC1 scd;
            memset(&scd, 0, sizeof(scd));
            scd.Width            = 128;
            scd.Height           = 128;
            scd.Format           = DXGI_FORMAT_B8G8R8A8_UNORM;
            scd.SampleDesc.Count = 1;
            scd.BufferUsage      = DXGI_USAGE_RENDER_TARGET_OUTPUT;
            scd.BufferCount      = 2;
            scd.SwapEffect       = DXGI_SWAP_EFFECT_FLIP_DISCARD;
            scd.Scaling          = DXGI_SCALING_STRETCH;
            scd.AlphaMode        = DXGI_ALPHA_MODE_IGNORE;
            HRESULT hrSc = IDXGIFactory2_CreateSwapChainForHwnd(
                factory, (IUnknown *)dev, hWnd, &scd, NULL, NULL, &sc);
            if (FAILED(hrSc)) {
                scd.SwapEffect = DXGI_SWAP_EFFECT_DISCARD;
                hrSc = IDXGIFactory2_CreateSwapChainForHwnd(
                    factory, (IUnknown *)dev, hWnd, &scd, NULL, NULL, &sc);
            }
            if (SUCCEEDED(hrSc) && sc) {
                if (SUCCEEDED(IDXGISwapChain1_GetBuffer(sc, 0, &kIidId3d11Texture2D, (void **)&bbTex)) &&
                    SUCCEEDED(ID3D11Device_CreateRenderTargetView(dev, (ID3D11Resource *)bbTex, NULL, &bbRtv))) {
                    float clr[4] = { 0.1f, 0.2f, (float)((ChildIdx % 8) + 1) * 0.1f, 1.0f };
                    ID3D11DeviceContext_ClearRenderTargetView(ctx, bbRtv, clr);
                    (void)IDXGISwapChain1_Present(sc, 0, 0);
                }
            }
        }
        if (factory) IDXGIFactory2_Release(factory);
        if (adapter) IDXGIAdapter_Release(adapter);
        if (dxgiDev) IDXGIDevice_Release(dxgiDev);
    }

    /* 3. Render a 2D colored quad into a 128x128 RT and verify pixel readback */
    if (!CreateRtAndStaging(dev, 128, 128, DXGI_FORMAT_B8G8R8A8_UNORM, 0, &rtTex, &rtv, &stgTex)) {
        rc = 14;
        goto signal_and_exit;
    }
    if (FAILED(ID3D11Device_CreateVertexShader(dev, g_VsFullColorDxbc, sizeof(g_VsFullColorDxbc), NULL, &vs)) ||
        FAILED(ID3D11Device_CreatePixelShader(dev, g_PsFullColorDxbc, sizeof(g_PsFullColorDxbc), NULL, &ps))) {
        rc = 15;
        goto signal_and_exit;
    }
    static const D3D11_INPUT_ELEMENT_DESC elems[2] = {
        { "POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT,    0,  0, D3D11_INPUT_PER_VERTEX_DATA, 0 },
        { "COLOR",    0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0 },
    };
    if (FAILED(ID3D11Device_CreateInputLayout(dev, elems, 2, g_VsFullColorDxbc, sizeof(g_VsFullColorDxbc), &il))) {
        rc = 16;
        goto signal_and_exit;
    }

    uint8_t expR = (uint8_t)(40 + (ChildIdx * 7) % 180);
    uint8_t expG = (uint8_t)(60 + (ChildIdx * 11) % 160);
    uint8_t expB = (uint8_t)(80 + (ChildIdx * 13) % 140);
    float rf = (float)expR / 255.0f;
    float gf = (float)expG / 255.0f;
    float bf = (float)expB / 255.0f;
    POS_COL_VERT quad[6] = {
        { -1.0f, -1.0f, 0.5f, rf, gf, bf, 1.0f },
        { -1.0f,  1.0f, 0.5f, rf, gf, bf, 1.0f },
        {  1.0f,  1.0f, 0.5f, rf, gf, bf, 1.0f },
        { -1.0f, -1.0f, 0.5f, rf, gf, bf, 1.0f },
        {  1.0f,  1.0f, 0.5f, rf, gf, bf, 1.0f },
        {  1.0f, -1.0f, 0.5f, rf, gf, bf, 1.0f },
    };
    float tint[4] = { 1.0f, 1.0f, 1.0f, 1.0f };
    vb = CreateSimpleBuffer(dev, D3D11_BIND_VERTEX_BUFFER, D3D11_USAGE_DEFAULT, 0, quad, sizeof(quad));
    cb = CreateSimpleBuffer(dev, D3D11_BIND_CONSTANT_BUFFER, D3D11_USAGE_DEFAULT, 0, tint, sizeof(tint));
    if (!vb || !cb) {
        rc = 17;
        goto signal_and_exit;
    }

    D3D11_VIEWPORT vp = { 0.0f, 0.0f, 128.0f, 128.0f, 0.0f, 1.0f };
    UINT stride = sizeof(POS_COL_VERT), offset = 0;
    float clearBlack[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
    ID3D11DeviceContext_ClearRenderTargetView(ctx, rtv, clearBlack);
    ID3D11DeviceContext_OMSetRenderTargets(ctx, 1, &rtv, NULL);
    ID3D11DeviceContext_OMSetBlendState(ctx, NULL, NULL, 0xFFFFFFFFu);
    ID3D11DeviceContext_OMSetDepthStencilState(ctx, NULL, 0);
    ID3D11DeviceContext_RSSetState(ctx, NULL); /* Default D3D11_CULL_BACK, FrontCCW=FALSE */
    ID3D11DeviceContext_RSSetViewports(ctx, 1, &vp);
    ID3D11DeviceContext_IASetInputLayout(ctx, il);
    ID3D11DeviceContext_IASetPrimitiveTopology(ctx, D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    ID3D11DeviceContext_IASetVertexBuffers(ctx, 0, 1, &vb, &stride, &offset);
    ID3D11DeviceContext_VSSetShader(ctx, vs, NULL, 0);
    ID3D11DeviceContext_PSSetShader(ctx, ps, NULL, 0);
    ID3D11DeviceContext_PSSetConstantBuffers(ctx, 0, 1, &cb);
    ID3D11DeviceContext_Draw(ctx, 6, 0);

    uint32_t px = 0;
    if (!ReadPixelBgra(ctx, rtTex, stgTex, 32, 32, &px) ||
        !PixelNearBgra(px, expR, expG, expB, 255, 4)) {
        printf("[STRESS-CHILD %d] pixel mismatch: got=0x%08X exp=(R=%u,G=%u,B=%u,A=255)\n",
               ChildIdx, px, expR, expG, expB);
        rc = 18;
        goto signal_and_exit;
    }

    /* Confirm still zero WARP DLL loaded after swapchain + compute + 2D draw */
    if (GetModuleHandleW(L"d3d10warp.dll") != NULL) {
        rc = 19;
        goto signal_and_exit;
    }

    /* Record this child's live Segment 2 (NonLocal) GPU memory usage into parent shared memory */
    if (ShmName && ChildIdx >= 0 && ChildIdx < 64) {
        UINT64 myNonLocal = 0;
        IDXGIDevice *dxDev = NULL;
        IDXGIAdapter *dxAdp = NULL;
        IDXGIAdapter3 *dxAdp3 = NULL;
        if (SUCCEEDED(ID3D11Device_QueryInterface(dev, &kIidIdxgiDevice, (void **)&dxDev)) &&
            SUCCEEDED(IDXGIDevice_GetAdapter(dxDev, &dxAdp)) &&
            SUCCEEDED(IDXGIAdapter_QueryInterface(dxAdp, &kIidIdxgiAdapter3, (void **)&dxAdp3))) {
            DXGI_QUERY_VIDEO_MEMORY_INFO vmi;
            memset(&vmi, 0, sizeof(vmi));
            if (SUCCEEDED(IDXGIAdapter3_QueryVideoMemoryInfo(
                    dxAdp3, 0, DXGI_MEMORY_SEGMENT_GROUP_NON_LOCAL, &vmi))) {
                myNonLocal = vmi.CurrentUsage;
            }
        }
        if (dxAdp3) IDXGIAdapter3_Release(dxAdp3);
        if (dxAdp)  IDXGIAdapter_Release(dxAdp);
        if (dxDev)  IDXGIDevice_Release(dxDev);

        HANDLE hShm = OpenFileMappingW(FILE_MAP_WRITE, FALSE, ShmName);
        if (hShm) {
            UINT64 *arr = (UINT64 *)MapViewOfFile(hShm, FILE_MAP_WRITE, 0, 0, 64 * sizeof(UINT64));
            if (arr) {
                arr[ChildIdx] = myNonLocal;
                UnmapViewOfFile(arr);
            }
            CloseHandle(hShm);
        }
    }

    /* Hold device + swapchain + buffers live until parent measures peak Segment 2 commit */
    SetEvent(hReady);
    WaitForSingleObject(hRelease, 60000);
    goto cleanup;

signal_and_exit:
    SetEvent(hReady);

cleanup:
    if (cb)     ID3D11Buffer_Release(cb);
    if (vb)     ID3D11Buffer_Release(vb);
    if (il)     ID3D11InputLayout_Release(il);
    if (ps)     ID3D11PixelShader_Release(ps);
    if (vs)     ID3D11VertexShader_Release(vs);
    if (rtv)    ID3D11RenderTargetView_Release(rtv);
    if (stgTex) ID3D11Texture2D_Release(stgTex);
    if (rtTex)  ID3D11Texture2D_Release(rtTex);
    if (bbRtv)  ID3D11RenderTargetView_Release(bbRtv);
    if (bbTex)  ID3D11Texture2D_Release(bbTex);
    if (sc)     IDXGISwapChain1_Release(sc);
    if (hWnd)   DestroyWindow(hWnd);
    if (ctx)    ID3D11DeviceContext_Release(ctx);
    if (dev)    ID3D11Device_Release(dev);
    CloseHandle(hRelease);
    CloseHandle(hReady);
    return rc;
}

static int RunMultiProcStress(int Count)
{
    if (Count < 1) Count = 24;
    if (Count > 64) Count = 64;

    printf("=== RasPutWin GPU-PROD-WP1 Multi-Process Desktop RAM Gate (%d Concurrent Processes) ===\n", Count);

    UINT64 seg2CommitBase = 0, seg2ResBase = 0, seg2Limit = 0;
    if (!Vc7TestQuerySegment2Stats(&seg2CommitBase, &seg2ResBase, &seg2Limit)) {
        printf("[STRESS] FAIL: Could not query Segment 2 statistics via D3DKMT\n");
        return 1;
    }
    printf("[STRESS] Segment 2 CommitLimit=%.2f MB (Aperture Segment)\n",
           (double)seg2Limit / (1024.0 * 1024.0));

    /* Measure single idle ID3D11Device Segment 2 footprint (no 3D pass opened) */
    double idleDeviceMB = 999.0;
    double idleDxgiUsageMB = 0.0;
    {
        UINT64 preC = 0, preR = 0, postC = 0, postR = 0, lim = 0;
        Vc7TestQuerySegment2Stats(&preC, &preR, &lim);
        UINT64 preIdle = (preR > preC) ? preR : preC;
        ID3D11Device *idleDev = NULL;
        ID3D11DeviceContext *idleCtx = NULL;
        D3D_FEATURE_LEVEL idleFl = D3D_FEATURE_LEVEL_9_3;
        DXGI_ADAPTER_DESC idleDesc;
        memset(&idleDesc, 0, sizeof(idleDesc));
        if (!CreateHardwareDevice(&idleDev, &idleCtx, &idleFl, &idleDesc)) {
            printf("[STRESS] FAIL: Idle CreateHardwareDevice failed\n");
            return 1;
        }
        Vc7TestQuerySegment2Stats(&postC, &postR, &lim);
        UINT64 postIdle = (postR > postC) ? postR : postC;
        IDXGIDevice *dxDev = NULL;
        IDXGIAdapter *dxAdp = NULL;
        IDXGIAdapter3 *dxAdp3 = NULL;
        if (SUCCEEDED(ID3D11Device_QueryInterface(idleDev, &kIidIdxgiDevice, (void **)&dxDev)) &&
            SUCCEEDED(IDXGIDevice_GetAdapter(dxDev, &dxAdp)) &&
            SUCCEEDED(IDXGIAdapter_QueryInterface(dxAdp, &kIidIdxgiAdapter3, (void **)&dxAdp3))) {
            DXGI_QUERY_VIDEO_MEMORY_INFO vmi;
            memset(&vmi, 0, sizeof(vmi));
            if (SUCCEEDED(IDXGIAdapter3_QueryVideoMemoryInfo(
                    dxAdp3, 0, DXGI_MEMORY_SEGMENT_GROUP_NON_LOCAL, &vmi))) {
                idleDxgiUsageMB = (double)vmi.CurrentUsage / (1024.0 * 1024.0);
            }
        }
        if (dxAdp3) IDXGIAdapter3_Release(dxAdp3);
        if (dxAdp)  IDXGIAdapter_Release(dxAdp);
        if (dxDev)  IDXGIDevice_Release(dxDev);

        BOOL noWarp = (GetModuleHandleW(L"vc7umd11.dll") != NULL &&
                       GetModuleHandleW(L"d3d10warp.dll") == NULL);
        ID3D11DeviceContext_Release(idleCtx);
        ID3D11Device_Release(idleDev);
        idleDeviceMB = (postIdle >= preIdle)
                           ? ((double)(postIdle - preIdle) / (1024.0 * 1024.0))
                           : idleDxgiUsageMB;
        if (idleDxgiUsageMB > idleDeviceMB) {
            idleDeviceMB = idleDxgiUsageMB;
        }
        printf("[STRESS] Single Idle ID3D11Device Segment 2: segDelta=%.2f MB, dxgiNonLocal=%.2f MB (<= 8.00 MB), Hardware=%s -> %s\n",
               (postIdle >= preIdle) ? ((double)(postIdle - preIdle) / (1024.0 * 1024.0)) : 0.0,
               idleDxgiUsageMB, noWarp ? "vc7umd11" : "WARP",
               (noWarp && idleDeviceMB > 0.0 && idleDeviceMB <= 8.0) ? "PASS" : "FAIL");
        if (!noWarp || idleDeviceMB <= 0.0 || idleDeviceMB > 8.0) {
            printf("MULTI_PROC_STRESS: FAIL\n");
            return 1;
        }
    }

    WCHAR exePath[MAX_PATH];
    if (!GetModuleFileNameW(NULL, exePath, MAX_PATH)) {
        return 1;
    }

    DWORD pid = GetCurrentProcessId();
    WCHAR releaseName[96], shmName[96];
    swprintf_s(releaseName, 96, L"Local\\Vc7StressRelease_%lu", (unsigned long)pid);
    swprintf_s(shmName, 96, L"Local\\Vc7StressShm_%lu", (unsigned long)pid);
    HANDLE hRelease = CreateEventW(NULL, TRUE, FALSE, releaseName);
    HANDLE hShm = CreateFileMappingW(INVALID_HANDLE_VALUE, NULL, PAGE_READWRITE, 0,
                                     (DWORD)(64 * sizeof(UINT64)), shmName);
    UINT64 *childMemBytes = hShm
        ? (UINT64 *)MapViewOfFile(hShm, FILE_MAP_ALL_ACCESS, 0, 0, 64 * sizeof(UINT64))
        : NULL;
    if (!hRelease || !hShm || !childMemBytes) {
        printf("[STRESS] FAIL: CreateEventW/CreateFileMappingW err=%lu\n", (unsigned long)GetLastError());
        if (childMemBytes) UnmapViewOfFile(childMemBytes);
        if (hShm) CloseHandle(hShm);
        if (hRelease) CloseHandle(hRelease);
        return 1;
    }
    memset(childMemBytes, 0, 64 * sizeof(UINT64));

    HANDLE readyEvents[64];
    HANDLE childProcs[64];
    memset(readyEvents, 0, sizeof(readyEvents));
    memset(childProcs, 0, sizeof(childProcs));

    int spawned = 0;
    for (int i = 0; i < Count; ++i) {
        WCHAR readyName[96];
        swprintf_s(readyName, 96, L"Local\\Vc7StressReady_%lu_%d", (unsigned long)pid, i);
        readyEvents[i] = CreateEventW(NULL, TRUE, FALSE, readyName);
        if (!readyEvents[i]) {
            break;
        }

        WCHAR cmdLine[MAX_PATH + 320];
        swprintf_s(cmdLine, MAX_PATH + 320, L"\"%s\" --stress-child %d %s %s %s",
                   exePath, i, readyName, releaseName, shmName);

        STARTUPINFOW si;
        PROCESS_INFORMATION pi;
        memset(&si, 0, sizeof(si));
        memset(&pi, 0, sizeof(pi));
        si.cb = sizeof(si);
        if (!CreateProcessW(NULL, cmdLine, NULL, NULL, FALSE, 0, NULL, NULL, &si, &pi)) {
            printf("[STRESS] FAIL: CreateProcessW child %d err=%lu\n", i, (unsigned long)GetLastError());
            break;
        }
        CloseHandle(pi.hThread);
        childProcs[i] = pi.hProcess;
        spawned++;
    }

    /* Wait for all spawned children to become concurrently active */
    if (spawned > 0) {
        DWORD w = WaitForMultipleObjects((DWORD)spawned, readyEvents, TRUE, 60000);
        if (w == WAIT_TIMEOUT || w == WAIT_FAILED) {
            printf("[STRESS] WARN: WaitForMultipleObjects(ready) returned 0x%08lX\n", (unsigned long)w);
        }
    }

    /* Sample live Segment 2 (NonLocal) usage across ALL N simultaneously-active children */
    UINT64 totalChildrenBytes = 0, minChildBytes = UINT64_MAX, maxChildBytes = 0;
    for (int i = 0; i < spawned; ++i) {
        UINT64 b = childMemBytes[i];
        totalChildrenBytes += b;
        if (b < minChildBytes) minChildBytes = b;
        if (b > maxChildBytes) maxChildBytes = b;
    }
    if (spawned == 0) minChildBytes = 0;

    double totalChildrenMB = (double)totalChildrenBytes / (1024.0 * 1024.0);
    double avgPerChildMB   = (spawned > 0) ? (totalChildrenMB / (double)spawned) : 0.0;
    double minChildMB      = (double)minChildBytes / (1024.0 * 1024.0);
    double maxChildMB      = (double)maxChildBytes / (1024.0 * 1024.0);

    /* Release all children and collect exit codes */
    SetEvent(hRelease);
    int passed = 0;
    for (int i = 0; i < spawned; ++i) {
        WaitForSingleObject(childProcs[i], 30000);
        DWORD ec = 99;
        GetExitCodeProcess(childProcs[i], &ec);
        if (ec == 0) {
            passed++;
        } else {
            printf("[STRESS] Child %d FAILED (exit=%lu)\n", i, (unsigned long)ec);
        }
        CloseHandle(childProcs[i]);
        CloseHandle(readyEvents[i]);
    }
    UnmapViewOfFile(childMemBytes);
    CloseHandle(hShm);
    CloseHandle(hRelease);

    BOOL seg2Ok  = (totalChildrenMB > 0.0 && totalChildrenMB < 300.0);
    BOOL procsOk = (spawned == Count && passed == Count);
    BOOL idleOk  = (idleDeviceMB > 0.0 && idleDeviceMB <= 8.0);
    BOOL allOk   = (procsOk && seg2Ok && idleOk);

    printf("[STRESS] Concurrent Children: %d/%d hardware vc7umd11.dll (0 WARP)\n", passed, Count);
    printf("[STRESS] Segment 2 NonLocal Committed (24 Concurrent Active Procs): total=%.2f MB (< 300 MB), avg=%.2f MB/proc (min=%.2f, max=%.2f), idleDevice=%.2f MB (<= 8 MB), CommitLimit=%.2f MB\n",
           totalChildrenMB, avgPerChildMB, minChildMB, maxChildMB,
           idleDeviceMB, (double)seg2Limit / (1024.0 * 1024.0));
    printf("%s\n", allOk ? "MULTI_PROC_STRESS: PASS" : "MULTI_PROC_STRESS: FAIL");
    return allOk ? 0 : 1;
}

/* =========================================================================
 * Low-Integrity (S-1-16-4096) Sandbox UMD & Shader-Cache Fallback Smoke
 * ========================================================================= */

static void EnableSinglePrivilegeBestEffort(HANDLE hToken, LPCWSTR privName)
{
    TOKEN_PRIVILEGES tp;
    LUID luid;
    if (!LookupPrivilegeValueW(NULL, privName, &luid)) {
        return;
    }
    memset(&tp, 0, sizeof(tp));
    tp.PrivilegeCount           = 1;
    tp.Privileges[0].Luid       = luid;
    tp.Privileges[0].Attributes = SE_PRIVILEGE_ENABLED;
    (void)AdjustTokenPrivileges(hToken, FALSE, &tp, sizeof(tp), NULL, NULL);
}

static int RunLowIlChildProcess(void)
{
    HANDLE hTok = NULL;
    BYTE tmlBuf[128];
    DWORD cbTml = 0;
    DWORD rid = 0xFFFFFFFFUL;

    memset(tmlBuf, 0, sizeof(tmlBuf));
    if (OpenProcessToken(GetCurrentProcess(), TOKEN_QUERY, &hTok)) {
        if (GetTokenInformation(hTok, TokenIntegrityLevel, tmlBuf, sizeof(tmlBuf), &cbTml)) {
            const TOKEN_MANDATORY_LABEL *pTml = (const TOKEN_MANDATORY_LABEL *)tmlBuf;
            PUCHAR pSubCount = GetSidSubAuthorityCount(pTml->Label.Sid);
            if (pSubCount != NULL && *pSubCount > 0) {
                rid = *GetSidSubAuthority(pTml->Label.Sid, (DWORD)(*pSubCount - 1));
            }
        }
        CloseHandle(hTok);
    }

    if (rid > SECURITY_MANDATORY_LOW_RID) {
        printf("[LOW-IL] FAIL: child integrity RID=0x%lX exceeds Low Mandatory Level (0x%lX)\n",
               (unsigned long)rid, (unsigned long)SECURITY_MANDATORY_LOW_RID);
        return 30;
    }

    /* 1. Verify Low-IL token cannot write to Medium-IL %LOCALAPPDATA%, then force
     *    unwritable System32 path so any disk shader-cache open hits ACCESS_DENIED. */
    WCHAR origLocalAppData[MAX_PATH];
    DWORD origLen = GetEnvironmentVariableW(L"LOCALAPPDATA", origLocalAppData, MAX_PATH);
    DWORD probeWriteErr = ERROR_ACCESS_DENIED;
    if (origLen > 0 && origLen < (MAX_PATH - 40)) {
        WCHAR probePath[MAX_PATH];
        swprintf_s(probePath, MAX_PATH, L"%s\\rpw_lowil_cache_probe_%lu.tmp",
                   origLocalAppData, (unsigned long)GetCurrentProcessId());
        HANDLE hProbe = CreateFileW(
            probePath, GENERIC_WRITE, 0, NULL, CREATE_ALWAYS,
            FILE_ATTRIBUTE_TEMPORARY | FILE_FLAG_DELETE_ON_CLOSE, NULL);
        if (hProbe == INVALID_HANDLE_VALUE) {
            probeWriteErr = GetLastError();
        } else {
            probeWriteErr = 0;
            CloseHandle(hProbe);
        }
    }
    (void)SetEnvironmentVariableW(L"LOCALAPPDATA", L"C:\\Windows\\System32");

    /* 2. Create hardware D3D11 device and verify vc7umd11.dll (0 WARP fallback) */
    ID3D11Device *dev = NULL;
    ID3D11DeviceContext *ctx = NULL;
    D3D_FEATURE_LEVEL fl = D3D_FEATURE_LEVEL_9_3;
    DXGI_ADAPTER_DESC desc;
    memset(&desc, 0, sizeof(desc));

    if (!CreateHardwareDevice(&dev, &ctx, &fl, &desc)) {
        printf("[LOW-IL] FAIL: CreateHardwareDevice failed under Low-IL token (rid=0x%lX)\n",
               (unsigned long)rid);
        return 31;
    }

    BOOL umdOk = (GetModuleHandleW(L"vc7umd11.dll") != NULL &&
                  GetModuleHandleW(L"d3d10warp.dll") == NULL);
    BOOL gfxOk = TestGeometryBlendDepthStencilCb(dev, ctx);
    BOOL csOk  = TestComputeDispatchThreadId(dev, ctx, TRUE);

    ID3D11DeviceContext_Release(ctx);
    ID3D11Device_Release(dev);

    printf("[LOW-IL] Child: rid=0x%lX localAppDataWriteErr=%lu FL=0x%X UMD=%s Gfx=%d Cs=%d\n",
           (unsigned long)rid, (unsigned long)probeWriteErr, (unsigned)fl,
           umdOk ? "vc7umd11(0-WARP)" : "BAD", (int)gfxOk, (int)csOk);

    return (umdOk && gfxOk && csOk && probeWriteErr != 0) ? 0 : 32;
}

static int RunLowIlSmokeParent(void)
{
    WCHAR exePath[MAX_PATH];
    if (!GetModuleFileNameW(NULL, exePath, MAX_PATH)) {
        printf("[LOW-IL] FAIL: GetModuleFileNameW err=%lu\n", (unsigned long)GetLastError());
        printf("LOW_IL_SMOKE: FAIL\n");
        return 1;
    }

    HANDLE hSelf = NULL;
    DWORD desiredAccess = TOKEN_DUPLICATE | TOKEN_ADJUST_DEFAULT | TOKEN_QUERY |
                          TOKEN_ASSIGN_PRIMARY | TOKEN_ADJUST_PRIVILEGES;
    if (!OpenProcessToken(GetCurrentProcess(), desiredAccess, &hSelf)) {
        desiredAccess = TOKEN_DUPLICATE | TOKEN_ADJUST_DEFAULT | TOKEN_QUERY | TOKEN_ASSIGN_PRIMARY;
        if (!OpenProcessToken(GetCurrentProcess(), desiredAccess, &hSelf)) {
            printf("[LOW-IL] FAIL: OpenProcessToken err=%lu\n", (unsigned long)GetLastError());
            printf("LOW_IL_SMOKE: FAIL\n");
            return 1;
        }
    }

    EnableSinglePrivilegeBestEffort(hSelf, L"SeIncreaseQuotaPrivilege");
    EnableSinglePrivilegeBestEffort(hSelf, L"SeAssignPrimaryTokenPrivilege");

    HANDLE hLowTok = NULL;
    if (!DuplicateTokenEx(hSelf, MAXIMUM_ALLOWED, NULL, SecurityImpersonation, TokenPrimary, &hLowTok)) {
        printf("[LOW-IL] FAIL: DuplicateTokenEx err=%lu\n", (unsigned long)GetLastError());
        CloseHandle(hSelf);
        printf("LOW_IL_SMOKE: FAIL\n");
        return 1;
    }

    PSID pLowSid = NULL;
    if (!ConvertStringSidToSidW(L"S-1-16-4096", &pLowSid) || pLowSid == NULL) {
        printf("[LOW-IL] FAIL: ConvertStringSidToSidW(S-1-16-4096) err=%lu\n", (unsigned long)GetLastError());
        CloseHandle(hLowTok);
        CloseHandle(hSelf);
        printf("LOW_IL_SMOKE: FAIL\n");
        return 1;
    }

    TOKEN_MANDATORY_LABEL tml;
    memset(&tml, 0, sizeof(tml));
    tml.Label.Attributes = SE_GROUP_INTEGRITY;
    tml.Label.Sid        = pLowSid;
    if (!SetTokenInformation(
            hLowTok, TokenIntegrityLevel, &tml,
            (DWORD)(sizeof(tml) + GetLengthSid(pLowSid)))) {
        printf("[LOW-IL] FAIL: SetTokenInformation(TokenIntegrityLevel=Low) err=%lu\n",
               (unsigned long)GetLastError());
        LocalFree(pLowSid);
        CloseHandle(hLowTok);
        CloseHandle(hSelf);
        printf("LOW_IL_SMOKE: FAIL\n");
        return 1;
    }

    WCHAR cmdLine[MAX_PATH + 64];
    swprintf_s(cmdLine, MAX_PATH + 64, L"\"%s\" --low-il-child", exePath);

    STARTUPINFOW si;
    PROCESS_INFORMATION pi;
    memset(&si, 0, sizeof(si));
    memset(&pi, 0, sizeof(pi));
    si.cb = sizeof(si);

    BOOL launched = CreateProcessAsUserW(
        hLowTok, NULL, cmdLine, NULL, NULL, TRUE, 0, NULL, NULL, &si, &pi);
    DWORD launchErr = launched ? 0UL : GetLastError();

    LocalFree(pLowSid);
    CloseHandle(hLowTok);
    CloseHandle(hSelf);

    if (!launched) {
        printf("[LOW-IL] FAIL: CreateProcessAsUserW(--low-il-child) err=%lu\n", (unsigned long)launchErr);
        printf("LOW_IL_SMOKE: FAIL\n");
        return 1;
    }

    DWORD waitRc = WaitForSingleObject(pi.hProcess, 30000);
    DWORD exitCode = 99UL;
    if (waitRc == WAIT_OBJECT_0) {
        (void)GetExitCodeProcess(pi.hProcess, &exitCode);
    } else {
        printf("[LOW-IL] FAIL: WaitForSingleObject returned 0x%08lX (terminating child)\n",
               (unsigned long)waitRc);
        (void)TerminateProcess(pi.hProcess, 98);
    }
    CloseHandle(pi.hProcess);
    CloseHandle(pi.hThread);

    BOOL pass = (waitRc == WAIT_OBJECT_0 && exitCode == 0UL);
    printf("[LOW-IL] Low-Integrity Sandbox Hardware D3D11 + ShaderCache Fallback: childExit=%lu -> %s\n",
           (unsigned long)exitCode, pass ? "PASS" : "FAIL");
    printf("%s\n", pass ? "LOW_IL_SMOKE: PASS" : "LOW_IL_SMOKE: FAIL");
    return pass ? 0 : 1;
}

/* =========================================================================
 * D3D11 UX Microbenchmark Suite (--bench-ux)
 *
 * Measures concrete before/after throughput & frame p99 latency with strict
 * pixel + CRC32 sanity verification (0 visual regressions):
 *   (a) Dynamic CB/VB Map(DISCARD) + multi-draw batching (Dolphin / WebGL)
 *   (b) Single-TBDR-pass state-churn & redundant-bind draws (MotionMark)
 *   (c) Cold/warm shader-variant compile + in-device VariantCache switch
 *   (d) UIF 256x256 BGRA8 UpdateSubresource (full + sub-box) + draw
 * ========================================================================= */

typedef struct _BENCH_VERT {
    float x, y, z;
    float r, g, b, a;
    float u, v;
} BENCH_VERT;

typedef struct _BENCH_XFORM_CB {
    float offsetScale[4];
    float colorMod[4];
} BENCH_XFORM_CB;

static void BenchSortDoubles(double *Arr, UINT Count)
{
    for (UINT i = 1u; i < Count; ++i) {
        double key = Arr[i];
        UINT j = i;
        while (j > 0u && Arr[j - 1u] > key) {
            Arr[j] = Arr[j - 1u];
            --j;
        }
        Arr[j] = key;
    }
}

static uint32_t BenchCrc32Update(uint32_t Crc, const uint8_t *Data, size_t Len)
{
    uint32_t c = ~Crc;
    for (size_t i = 0; i < Len; ++i) {
        c ^= (uint32_t)Data[i];
        for (int b = 0; b < 8; ++b) {
            uint32_t mask = (uint32_t)(-(int32_t)(c & 1u));
            c = (c >> 1u) ^ (0xEDB88320u & mask);
        }
    }
    return ~c;
}

static BOOL BenchWaitGpuIdle(ID3D11DeviceContext *Ctx, ID3D11Query *EvQuery)
{
    ID3D11DeviceContext_End(Ctx, (ID3D11Asynchronous *)EvQuery);
    ID3D11DeviceContext_Flush(Ctx);
    LARGE_INTEGER qpf, t0, tNow;
    QueryPerformanceFrequency(&qpf);
    QueryPerformanceCounter(&t0);
    for (;;) {
        HRESULT hr = ID3D11DeviceContext_GetData(Ctx, (ID3D11Asynchronous *)EvQuery, NULL, 0, 0);
        if (hr == S_OK) {
            return TRUE;
        }
        if (hr != S_FALSE) {
            return FALSE;
        }
        QueryPerformanceCounter(&tNow);
        if (((double)(tNow.QuadPart - t0.QuadPart) / (double)qpf.QuadPart) > 10.0) {
            return FALSE;
        }
        SwitchToThread();
    }
}

static BOOL BenchReadSurfaceAndCrc(
    ID3D11DeviceContext *Ctx,
    ID3D11Texture2D *RtTex,
    ID3D11Texture2D *StgTex,
    UINT W, UINT H,
    uint32_t *OutCrc32,
    const UINT (*SampleCoords)[2],
    uint32_t *OutSamples,
    UINT SampleCount)
{
    ID3D11DeviceContext_CopyResource(Ctx, (ID3D11Resource *)StgTex, (ID3D11Resource *)RtTex);
    D3D11_MAPPED_SUBRESOURCE m;
    memset(&m, 0, sizeof(m));
    HRESULT hr = ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)StgTex, 0, D3D11_MAP_READ, 0, &m);
    if (FAILED(hr) || !m.pData) {
        return FALSE;
    }
    uint32_t crc = 0u;
    const uint8_t *base = (const uint8_t *)m.pData;
    for (UINT y = 0u; y < H; ++y) {
        crc = BenchCrc32Update(crc, base + (size_t)y * m.RowPitch, (size_t)W * 4u);
    }
    if (OutCrc32) {
        *OutCrc32 = crc;
    }
    for (UINT i = 0u; i < SampleCount; ++i) {
        UINT sx = SampleCoords[i][0];
        UINT sy = SampleCoords[i][1];
        const uint32_t *row = (const uint32_t *)(base + (size_t)sy * m.RowPitch);
        OutSamples[i] = row[sx];
    }
    ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)StgTex, 0);
    return TRUE;
}

static void BenchFillUnitQuad(BENCH_VERT OutQuad[6])
{
    static const BENCH_VERT kUnit[6] = {
        { -1.0f,  1.0f, 0.5f, 1.0f, 1.0f, 1.0f, 1.0f, 0.0f, 0.0f },
        {  1.0f,  1.0f, 0.5f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 0.0f },
        {  1.0f, -1.0f, 0.5f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f },
        { -1.0f,  1.0f, 0.5f, 1.0f, 1.0f, 1.0f, 1.0f, 0.0f, 0.0f },
        {  1.0f, -1.0f, 0.5f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f },
        { -1.0f, -1.0f, 0.5f, 1.0f, 1.0f, 1.0f, 1.0f, 0.0f, 1.0f },
    };
    memcpy(OutQuad, kUnit, sizeof(kUnit));
}

static BOOL BenchUx_DynamicDrawBurst(
    ID3D11Device *Dev,
    ID3D11DeviceContext *Ctx,
    ID3D11Query *EvQuery,
    double *OutDps,
    double *OutAvgMs,
    double *OutP99Ms,
    uint32_t *OutCrc)
{
    enum { kWarmupFrames = 4, kBenchFrames = 60, kDrawsPerFrame = 256 };
    ID3D11Texture2D *rt = NULL, *stg = NULL;
    ID3D11RenderTargetView *rtv = NULL;
    ID3D11VertexShader *vs = NULL;
    ID3D11PixelShader *ps = NULL;
    ID3D11InputLayout *il = NULL;
    ID3D11Buffer *dynVb = NULL, *dynVsCb = NULL, *dynPsCb = NULL;
    BOOL ok = FALSE;

    static const D3D11_INPUT_ELEMENT_DESC el[3] = {
        { "POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT,    0,  0, D3D11_INPUT_PER_VERTEX_DATA, 0 },
        { "COLOR",    0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0 },
        { "TEXCOORD", 0, DXGI_FORMAT_R32G32_FLOAT,       0, 28, D3D11_INPUT_PER_VERTEX_DATA, 0 },
    };

    if (!CreateRtAndStaging(Dev, 512, 512, DXGI_FORMAT_B8G8R8A8_UNORM, 0, &rt, &rtv, &stg) ||
        FAILED(ID3D11Device_CreateVertexShader(Dev, g_VsBenchXformDxbc, sizeof(g_VsBenchXformDxbc), NULL, &vs)) ||
        FAILED(ID3D11Device_CreatePixelShader(Dev, g_PsBenchLitDxbc, sizeof(g_PsBenchLitDxbc), NULL, &ps)) ||
        FAILED(ID3D11Device_CreateInputLayout(Dev, el, 3, g_VsBenchXformDxbc, sizeof(g_VsBenchXformDxbc), &il))) {
        printf("[BENCH-UX-1] FAIL: resource/shader creation failed\n");
        goto cleanup;
    }

    BENCH_VERT unitQuad[6];
    BenchFillUnitQuad(unitQuad);
    dynVb   = CreateSimpleBuffer(Dev, D3D11_BIND_VERTEX_BUFFER,   D3D11_USAGE_DYNAMIC, D3D11_CPU_ACCESS_WRITE, unitQuad, sizeof(unitQuad));
    dynVsCb = CreateSimpleBuffer(Dev, D3D11_BIND_CONSTANT_BUFFER, D3D11_USAGE_DYNAMIC, D3D11_CPU_ACCESS_WRITE, NULL, sizeof(BENCH_XFORM_CB));
    dynPsCb = CreateSimpleBuffer(Dev, D3D11_BIND_CONSTANT_BUFFER, D3D11_USAGE_DYNAMIC, D3D11_CPU_ACCESS_WRITE, NULL, 16u);
    if (!dynVb || !dynVsCb || !dynPsCb) {
        printf("[BENCH-UX-1] FAIL: dynamic buffer creation failed\n");
        goto cleanup;
    }

    D3D11_VIEWPORT vp = { 0.0f, 0.0f, 512.0f, 512.0f, 0.0f, 1.0f };
    UINT stride = sizeof(BENCH_VERT), off = 0u;
    float clearBg[4] = { 0.0f, 0.0f, 0.0f, 1.0f };

    LARGE_INTEGER qpf;
    QueryPerformanceFrequency(&qpf);
    double frameMs[kBenchFrames];
    double totalSec = 0.0;
    BOOL mapFailed = FALSE;

    for (UINT f = 0u; f < (UINT)(kWarmupFrames + kBenchFrames); ++f) {
        LARGE_INTEGER tf0, tf1;
        QueryPerformanceCounter(&tf0);

        ID3D11DeviceContext_OMSetRenderTargets(Ctx, 1, &rtv, NULL);
        ID3D11DeviceContext_RSSetViewports(Ctx, 1, &vp);
        ID3D11DeviceContext_OMSetBlendState(Ctx, NULL, NULL, 0xFFFFFFFFu);
        ID3D11DeviceContext_OMSetDepthStencilState(Ctx, NULL, 0);
        ID3D11DeviceContext_RSSetState(Ctx, NULL);
        ID3D11DeviceContext_ClearRenderTargetView(Ctx, rtv, clearBg);
        ID3D11DeviceContext_IASetInputLayout(Ctx, il);
        ID3D11DeviceContext_IASetPrimitiveTopology(Ctx, D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
        ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &dynVb, &stride, &off);
        ID3D11DeviceContext_VSSetShader(Ctx, vs, NULL, 0);
        ID3D11DeviceContext_PSSetShader(Ctx, ps, NULL, 0);
        ID3D11DeviceContext_VSSetConstantBuffers(Ctx, 1, 1, &dynVsCb);
        ID3D11DeviceContext_PSSetConstantBuffers(Ctx, 0, 1, &dynPsCb);

        for (UINT d = 0u; d < kDrawsPerFrame; ++d) {
            UINT gx = d & 15u;
            UINT gy = d >> 4u;
            float ndcX = ((float)(gx * 32u + 16u) / 256.0f) - 1.0f;
            float ndcY = 1.0f - ((float)(gy * 32u + 16u) / 256.0f);
            float colR = (float)((d & 1u) ? 1.0f : 0.0f);
            float colG = (float)((d & 2u) ? 1.0f : 0.0f);
            float colB = (float)((d & 4u) ? 1.0f : 0.5f);

            D3D11_MAPPED_SUBRESOURCE mv;
            if ((d & 3u) == 0u) {
                memset(&mv, 0, sizeof(mv));
                if (FAILED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)dynVb, 0, D3D11_MAP_WRITE_DISCARD, 0, &mv)) || !mv.pData) {
                    mapFailed = TRUE;
                    break;
                }
                memcpy(mv.pData, unitQuad, sizeof(unitQuad));
                ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)dynVb, 0);
            }

            memset(&mv, 0, sizeof(mv));
            if (FAILED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)dynVsCb, 0, D3D11_MAP_WRITE_DISCARD, 0, &mv)) || !mv.pData) {
                mapFailed = TRUE;
                break;
            }
            BENCH_XFORM_CB *xcb = (BENCH_XFORM_CB *)mv.pData;
            xcb->offsetScale[0] = ndcX;
            xcb->offsetScale[1] = ndcY;
            xcb->offsetScale[2] = 12.0f / 256.0f;
            xcb->offsetScale[3] = 12.0f / 256.0f;
            xcb->colorMod[0]    = colR;
            xcb->colorMod[1]    = colG;
            xcb->colorMod[2]    = colB;
            xcb->colorMod[3]    = 1.0f;
            ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)dynVsCb, 0);

            memset(&mv, 0, sizeof(mv));
            if (FAILED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)dynPsCb, 0, D3D11_MAP_WRITE_DISCARD, 0, &mv)) || !mv.pData) {
                mapFailed = TRUE;
                break;
            }
            float *tint = (float *)mv.pData;
            tint[0] = 1.0f; tint[1] = 1.0f; tint[2] = 1.0f; tint[3] = 1.0f;
            ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)dynPsCb, 0);

            ID3D11DeviceContext_Draw(Ctx, 6u, 0u);
        }

        if (mapFailed || !BenchWaitGpuIdle(Ctx, EvQuery)) {
            printf("[BENCH-UX-1] FAIL: Map/GPU sync error on frame %u\n", f);
            goto cleanup;
        }
        QueryPerformanceCounter(&tf1);

        if (f >= kWarmupFrames) {
            double dtSec = (double)(tf1.QuadPart - tf0.QuadPart) / (double)qpf.QuadPart;
            frameMs[f - kWarmupFrames] = dtSec * 1000.0;
            totalSec += dtSec;
        }
    }

    static const UINT kCheckCells[8] = { 0u, 17u, 51u, 85u, 136u, 170u, 204u, 255u };
    UINT sampleCoords[9][2];
    uint32_t samples[9];
    for (UINT i = 0u; i < 8u; ++i) {
        UINT d = kCheckCells[i];
        sampleCoords[i][0] = (d & 15u) * 32u + 16u;
        sampleCoords[i][1] = (d >> 4u) * 32u + 16u;
    }
    sampleCoords[8][0] = 1u;
    sampleCoords[8][1] = 1u;

    uint32_t crc32 = 0u;
    if (!BenchReadSurfaceAndCrc(Ctx, rt, stg, 512, 512, &crc32, sampleCoords, samples, 9u)) {
        printf("[BENCH-UX-1] FAIL: surface readback failed\n");
        goto cleanup;
    }

    UINT mismatches = 0u;
    for (UINT i = 0u; i < 8u; ++i) {
        UINT d = kCheckCells[i];
        uint8_t expR = (d & 1u) ? 255u : 0u;
        uint8_t expG = (d & 2u) ? 255u : 0u;
        uint8_t expB = (d & 4u) ? 255u : 128u;
        if (!PixelNearBgra(samples[i], expR, expG, expB, 255u, 3)) {
            mismatches++;
        }
    }
    if (!PixelNearBgra(samples[8], 0u, 0u, 0u, 255u, 2)) {
        mismatches++;
    }

    BenchSortDoubles(frameMs, kBenchFrames);
    double avgMs = (totalSec * 1000.0) / (double)kBenchFrames;
    double p50Ms = frameMs[(kBenchFrames - 1u) / 2u];
    double p95Ms = frameMs[((kBenchFrames - 1u) * 95u) / 100u];
    double p99Ms = frameMs[((kBenchFrames - 1u) * 99u) / 100u];
    double dps   = (totalSec > 0.0) ? ((double)(kBenchFrames * kDrawsPerFrame) / totalSec) : 0.0;

    ok = (mismatches == 0u && dps > 0.0);
    if (OutDps)   *OutDps   = dps;
    if (OutAvgMs) *OutAvgMs = avgMs;
    if (OutP99Ms) *OutP99Ms = p99Ms;
    if (OutCrc)   *OutCrc   = crc32;

    printf("[BENCH-UX-1/4] DynCB/VB Map(DISCARD) Burst (%ux%u draws): %.0f draws/s (avg=%.2fms p50=%.2fms p95=%.2fms p99=%.2fms crc=0x%08X mismatches=%u) -> %s\n",
           (unsigned)kBenchFrames, (unsigned)kDrawsPerFrame, dps, avgMs, p50Ms, p95Ms, p99Ms, crc32, mismatches,
           ok ? "PASS" : "FAIL");

cleanup:
    ID3D11DeviceContext_ClearState(Ctx);
    if (dynPsCb) ID3D11Buffer_Release(dynPsCb);
    if (dynVsCb) ID3D11Buffer_Release(dynVsCb);
    if (dynVb)   ID3D11Buffer_Release(dynVb);
    if (il)      ID3D11InputLayout_Release(il);
    if (ps)      ID3D11PixelShader_Release(ps);
    if (vs)      ID3D11VertexShader_Release(vs);
    if (stg)     ID3D11Texture2D_Release(stg);
    if (rtv)     ID3D11RenderTargetView_Release(rtv);
    if (rt)      ID3D11Texture2D_Release(rt);
    return ok;
}

static BOOL BenchUx_StateChurn(
    ID3D11Device *Dev,
    ID3D11DeviceContext *Ctx,
    ID3D11Query *EvQuery,
    double *OutDps,
    double *OutAvgMs,
    double *OutP99Ms,
    uint32_t *OutCrc)
{
    enum { kWarmupFrames = 3, kBenchFrames = 40, kDrawsPerFrame = 200 };
    ID3D11Texture2D *rt = NULL, *stg = NULL, *ds = NULL;
    ID3D11RenderTargetView *rtv = NULL;
    ID3D11DepthStencilView *dsv = NULL;
    ID3D11VertexShader *vs = NULL;
    ID3D11PixelShader *ps = NULL;
    ID3D11InputLayout *il = NULL;
    ID3D11Buffer *vb = NULL, *vsCb = NULL, *psCbOpaque = NULL, *psCbHalf = NULL;
    ID3D11BlendState *bsOpaque = NULL, *bsAlpha = NULL;
    ID3D11DepthStencilState *dssLess = NULL, *dssAlways = NULL;
    ID3D11RasterizerState *rsScissorOn = NULL, *rsScissorOff = NULL;
    ID3D11SamplerState *sampPt = NULL, *sampLin = NULL;
    ID3D11Texture2D *tex[4] = { NULL, NULL, NULL, NULL };
    ID3D11ShaderResourceView *srv[4] = { NULL, NULL, NULL, NULL };
    BOOL ok = FALSE;

    static const D3D11_INPUT_ELEMENT_DESC el[3] = {
        { "POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT,    0,  0, D3D11_INPUT_PER_VERTEX_DATA, 0 },
        { "COLOR",    0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0 },
        { "TEXCOORD", 0, DXGI_FORMAT_R32G32_FLOAT,       0, 28, D3D11_INPUT_PER_VERTEX_DATA, 0 },
    };

    D3D11_TEXTURE2D_DESC dsd;
    memset(&dsd, 0, sizeof(dsd));
    dsd.Width = 512; dsd.Height = 512; dsd.MipLevels = 1; dsd.ArraySize = 1;
    dsd.Format = DXGI_FORMAT_D24_UNORM_S8_UINT; dsd.SampleDesc.Count = 1;
    dsd.Usage = D3D11_USAGE_DEFAULT; dsd.BindFlags = D3D11_BIND_DEPTH_STENCIL;

    if (!CreateRtAndStaging(Dev, 512, 512, DXGI_FORMAT_B8G8R8A8_UNORM, 0, &rt, &rtv, &stg) ||
        FAILED(ID3D11Device_CreateTexture2D(Dev, &dsd, NULL, &ds)) ||
        FAILED(ID3D11Device_CreateDepthStencilView(Dev, (ID3D11Resource *)ds, NULL, &dsv)) ||
        FAILED(ID3D11Device_CreateVertexShader(Dev, g_VsBenchXformDxbc, sizeof(g_VsBenchXformDxbc), NULL, &vs)) ||
        FAILED(ID3D11Device_CreatePixelShader(Dev, g_PsBenchTexTintDxbc, sizeof(g_PsBenchTexTintDxbc), NULL, &ps)) ||
        FAILED(ID3D11Device_CreateInputLayout(Dev, el, 3, g_VsBenchXformDxbc, sizeof(g_VsBenchXformDxbc), &il))) {
        printf("[BENCH-UX-2] FAIL: RT/DS/shader creation failed\n");
        goto cleanup;
    }

    D3D11_BLEND_DESC bd;
    memset(&bd, 0, sizeof(bd));
    bd.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
    if (FAILED(ID3D11Device_CreateBlendState(Dev, &bd, &bsOpaque))) goto cleanup;
    bd.RenderTarget[0].BlendEnable    = TRUE;
    bd.RenderTarget[0].SrcBlend       = D3D11_BLEND_SRC_ALPHA;
    bd.RenderTarget[0].DestBlend      = D3D11_BLEND_INV_SRC_ALPHA;
    bd.RenderTarget[0].BlendOp        = D3D11_BLEND_OP_ADD;
    bd.RenderTarget[0].SrcBlendAlpha  = D3D11_BLEND_ONE;
    bd.RenderTarget[0].DestBlendAlpha = D3D11_BLEND_ZERO;
    bd.RenderTarget[0].BlendOpAlpha   = D3D11_BLEND_OP_ADD;
    if (FAILED(ID3D11Device_CreateBlendState(Dev, &bd, &bsAlpha))) goto cleanup;

    D3D11_DEPTH_STENCIL_DESC dssd;
    memset(&dssd, 0, sizeof(dssd));
    dssd.DepthEnable    = TRUE;
    dssd.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ALL;
    dssd.DepthFunc      = D3D11_COMPARISON_LESS_EQUAL;
    if (FAILED(ID3D11Device_CreateDepthStencilState(Dev, &dssd, &dssLess))) goto cleanup;
    dssd.DepthFunc      = D3D11_COMPARISON_ALWAYS;
    dssd.StencilEnable  = TRUE;
    dssd.StencilReadMask  = 0xFFu;
    dssd.StencilWriteMask = 0xFFu;
    dssd.FrontFace.StencilFailOp      = D3D11_STENCIL_OP_KEEP;
    dssd.FrontFace.StencilDepthFailOp = D3D11_STENCIL_OP_KEEP;
    dssd.FrontFace.StencilPassOp      = D3D11_STENCIL_OP_REPLACE;
    dssd.FrontFace.StencilFunc        = D3D11_COMPARISON_ALWAYS;
    dssd.BackFace                     = dssd.FrontFace;
    if (FAILED(ID3D11Device_CreateDepthStencilState(Dev, &dssd, &dssAlways))) goto cleanup;

    D3D11_RASTERIZER_DESC rsd;
    memset(&rsd, 0, sizeof(rsd));
    rsd.FillMode        = D3D11_FILL_SOLID;
    rsd.CullMode        = D3D11_CULL_BACK;
    rsd.DepthClipEnable = TRUE;
    rsd.ScissorEnable   = FALSE;
    if (FAILED(ID3D11Device_CreateRasterizerState(Dev, &rsd, &rsScissorOff))) goto cleanup;
    rsd.ScissorEnable   = TRUE;
    if (FAILED(ID3D11Device_CreateRasterizerState(Dev, &rsd, &rsScissorOn))) goto cleanup;

    D3D11_SAMPLER_DESC sd;
    memset(&sd, 0, sizeof(sd));
    sd.Filter         = D3D11_FILTER_MIN_MAG_MIP_POINT;
    sd.AddressU       = D3D11_TEXTURE_ADDRESS_CLAMP;
    sd.AddressV       = D3D11_TEXTURE_ADDRESS_CLAMP;
    sd.AddressW       = D3D11_TEXTURE_ADDRESS_CLAMP;
    sd.MaxLOD         = D3D11_FLOAT32_MAX;
    if (FAILED(ID3D11Device_CreateSamplerState(Dev, &sd, &sampPt))) goto cleanup;
    sd.Filter         = D3D11_FILTER_MIN_MAG_MIP_LINEAR;
    if (FAILED(ID3D11Device_CreateSamplerState(Dev, &sd, &sampLin))) goto cleanup;

    /* 4 solid 64x64 BGRA8 textures: Red, Green, Blue, Yellow */
    static const uint32_t kTexBgra[4] = { 0xFFFF0000u, 0xFF00FF00u, 0xFF0000FFu, 0xFFFFFF00u };
    uint32_t texPixels[64 * 64];
    for (UINT t = 0u; t < 4u; ++t) {
        for (UINT p = 0u; p < 64u * 64u; ++p) texPixels[p] = kTexBgra[t];
        D3D11_TEXTURE2D_DESC td;
        memset(&td, 0, sizeof(td));
        td.Width = 64; td.Height = 64; td.MipLevels = 1; td.ArraySize = 1;
        td.Format = DXGI_FORMAT_B8G8R8A8_UNORM; td.SampleDesc.Count = 1;
        td.Usage = D3D11_USAGE_DEFAULT; td.BindFlags = D3D11_BIND_SHADER_RESOURCE;
        D3D11_SUBRESOURCE_DATA initD = { texPixels, 64u * 4u, 0u };
        if (FAILED(ID3D11Device_CreateTexture2D(Dev, &td, &initD, &tex[t])) ||
            FAILED(ID3D11Device_CreateShaderResourceView(Dev, (ID3D11Resource *)tex[t], NULL, &srv[t]))) {
            goto cleanup;
        }
    }

    BENCH_VERT unitQuad[6];
    BenchFillUnitQuad(unitQuad);
    float opaqueTint[4] = { 1.0f, 1.0f, 1.0f, 1.0f };
    float halfTint[4]   = { 1.0f, 1.0f, 1.0f, 0.5f };
    vb         = CreateSimpleBuffer(Dev, D3D11_BIND_VERTEX_BUFFER,   D3D11_USAGE_DEFAULT, 0, unitQuad, sizeof(unitQuad));
    vsCb       = CreateSimpleBuffer(Dev, D3D11_BIND_CONSTANT_BUFFER, D3D11_USAGE_DYNAMIC, D3D11_CPU_ACCESS_WRITE, NULL, sizeof(BENCH_XFORM_CB));
    psCbOpaque = CreateSimpleBuffer(Dev, D3D11_BIND_CONSTANT_BUFFER, D3D11_USAGE_DEFAULT, 0, opaqueTint, sizeof(opaqueTint));
    psCbHalf   = CreateSimpleBuffer(Dev, D3D11_BIND_CONSTANT_BUFFER, D3D11_USAGE_DEFAULT, 0, halfTint,   sizeof(halfTint));
    if (!vb || !vsCb || !psCbOpaque || !psCbHalf) goto cleanup;

    D3D11_VIEWPORT vp = { 0.0f, 0.0f, 512.0f, 512.0f, 0.0f, 1.0f };
    UINT stride = sizeof(BENCH_VERT), off = 0u;
    float clearBg[4] = { 0.0f, 0.0f, 0.0f, 1.0f };

    LARGE_INTEGER qpf;
    QueryPerformanceFrequency(&qpf);
    double frameMs[kBenchFrames];
    double totalSec = 0.0;

    for (UINT f = 0u; f < (UINT)(kWarmupFrames + kBenchFrames); ++f) {
        LARGE_INTEGER tf0, tf1;
        QueryPerformanceCounter(&tf0);

        ID3D11DeviceContext_OMSetRenderTargets(Ctx, 1, &rtv, dsv);
        ID3D11DeviceContext_RSSetViewports(Ctx, 1, &vp);
        ID3D11DeviceContext_ClearRenderTargetView(Ctx, rtv, clearBg);
        ID3D11DeviceContext_ClearDepthStencilView(Ctx, dsv, D3D11_CLEAR_DEPTH | D3D11_CLEAR_STENCIL, 1.0f, 0u);
        ID3D11DeviceContext_IASetInputLayout(Ctx, il);
        ID3D11DeviceContext_IASetPrimitiveTopology(Ctx, D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
        ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &vb, &stride, &off);
        ID3D11DeviceContext_VSSetShader(Ctx, vs, NULL, 0);
        ID3D11DeviceContext_PSSetShader(Ctx, ps, NULL, 0);
        ID3D11DeviceContext_VSSetConstantBuffers(Ctx, 1, 1, &vsCb);

        for (UINT d = 0u; d < kDrawsPerFrame; ++d) {
            UINT gx = d & 15u;
            UINT gy = d >> 4u;
            float ndcX = ((float)(gx * 32u + 16u) / 256.0f) - 1.0f;
            float ndcY = 1.0f - ((float)(gy * 32u + 16u) / 256.0f);

            D3D11_MAPPED_SUBRESOURCE mv;
            memset(&mv, 0, sizeof(mv));
            if (FAILED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)vsCb, 0, D3D11_MAP_WRITE_DISCARD, 0, &mv)) || !mv.pData) {
                goto cleanup;
            }
            BENCH_XFORM_CB *xcb = (BENCH_XFORM_CB *)mv.pData;
            xcb->offsetScale[0] = ndcX;
            xcb->offsetScale[1] = ndcY;
            xcb->offsetScale[2] = 12.0f / 256.0f;
            xcb->offsetScale[3] = 12.0f / 256.0f;
            xcb->colorMod[0] = 1.0f; xcb->colorMod[1] = 1.0f; xcb->colorMod[2] = 1.0f; xcb->colorMod[3] = 1.0f;
            ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)vsCb, 0);

            if (d < 100u) {
                /* Active state churn: alternate scissor, blend, DS, SRV, sampler every draw */
                D3D11_RECT scRect = { (LONG)(gx * 32u), (LONG)(gy * 32u), (LONG)(gx * 32u + 32u), (LONG)(gy * 32u + 32u) };
                ID3D11DeviceContext_RSSetState(Ctx, (d & 1u) ? rsScissorOn : rsScissorOff);
                ID3D11DeviceContext_RSSetScissorRects(Ctx, 1, &scRect);
                ID3D11DeviceContext_OMSetBlendState(Ctx, (d & 1u) ? bsAlpha : bsOpaque, NULL, 0xFFFFFFFFu);
                ID3D11DeviceContext_OMSetDepthStencilState(Ctx, (d & 2u) ? dssAlways : dssLess, (d & 7u) + 1u);
                ID3D11Buffer *pcb = (d & 1u) ? psCbHalf : psCbOpaque;
                ID3D11DeviceContext_PSSetConstantBuffers(Ctx, 0, 1, &pcb);
                ID3D11DeviceContext_PSSetShaderResources(Ctx, 0, 1, &srv[d & 3u]);
                ID3D11SamplerState *sp = (d & 1u) ? sampLin : sampPt;
                ID3D11DeviceContext_PSSetSamplers(Ctx, 0, 1, &sp);
            } else {
                /* Redundant same-state re-binds (rewards UMD redundant state-dirtying elision) */
                UINT grp = ((d - 100u) / 25u) & 3u;
                D3D11_RECT fullRect = { 0, 0, 512, 512 };
                ID3D11DeviceContext_RSSetState(Ctx, rsScissorOff);
                ID3D11DeviceContext_RSSetScissorRects(Ctx, 1, &fullRect);
                ID3D11DeviceContext_OMSetBlendState(Ctx, bsOpaque, NULL, 0xFFFFFFFFu);
                ID3D11DeviceContext_OMSetDepthStencilState(Ctx, dssLess, 0u);
                ID3D11DeviceContext_PSSetConstantBuffers(Ctx, 0, 1, &psCbOpaque);
                ID3D11DeviceContext_PSSetShaderResources(Ctx, 0, 1, &srv[grp]);
                ID3D11DeviceContext_PSSetSamplers(Ctx, 0, 1, &sampPt);
            }

            ID3D11DeviceContext_Draw(Ctx, 6u, 0u);
        }

        if (!BenchWaitGpuIdle(Ctx, EvQuery)) {
            printf("[BENCH-UX-2] FAIL: GPU sync error on frame %u\n", f);
            goto cleanup;
        }
        QueryPerformanceCounter(&tf1);

        if (f >= kWarmupFrames) {
            double dtSec = (double)(tf1.QuadPart - tf0.QuadPart) / (double)qpf.QuadPart;
            frameMs[f - kWarmupFrames] = dtSec * 1000.0;
            totalSec += dtSec;
        }
    }

    static const UINT kCells[8] = { 0u, 1u, 2u, 3u, 100u, 125u, 150u, 175u };
    UINT sampleCoords[9][2];
    uint32_t samples[9];
    for (UINT i = 0u; i < 8u; ++i) {
        sampleCoords[i][0] = (kCells[i] & 15u) * 32u + 16u;
        sampleCoords[i][1] = (kCells[i] >> 4u) * 32u + 16u;
    }
    sampleCoords[8][0] = 500u;
    sampleCoords[8][1] = 500u;

    uint32_t crc32 = 0u;
    if (!BenchReadSurfaceAndCrc(Ctx, rt, stg, 512, 512, &crc32, sampleCoords, samples, 9u)) {
        goto cleanup;
    }

    UINT mismatches = 0u;
    if (!PixelNearBgra(samples[0], 255,   0,   0, 255, 4)) mismatches++; /* cell 0: Red opaque */
    if (!PixelNearBgra(samples[1],   0, 128,   0, 128, 4)) mismatches++; /* cell 1: Green 50% alpha */
    if (!PixelNearBgra(samples[2],   0,   0, 255, 255, 4)) mismatches++; /* cell 2: Blue opaque */
    if (!PixelNearBgra(samples[3], 128, 128,   0, 128, 4)) mismatches++; /* cell 3: Yellow 50% alpha */
    if (!PixelNearBgra(samples[4], 255,   0,   0, 255, 4)) mismatches++; /* cell 100: Red redundant */
    if (!PixelNearBgra(samples[5],   0, 255,   0, 255, 4)) mismatches++; /* cell 125: Green redundant */
    if (!PixelNearBgra(samples[6],   0,   0, 255, 255, 4)) mismatches++; /* cell 150: Blue redundant */
    if (!PixelNearBgra(samples[7], 255, 255,   0, 255, 4)) mismatches++; /* cell 175: Yellow redundant */
    if (!PixelNearBgra(samples[8],   0,   0,   0, 255, 2)) mismatches++; /* untouched bg */

    BenchSortDoubles(frameMs, kBenchFrames);
    double avgMs = (totalSec * 1000.0) / (double)kBenchFrames;
    double p99Ms = frameMs[((kBenchFrames - 1u) * 99u) / 100u];
    double dps   = (totalSec > 0.0) ? ((double)(kBenchFrames * kDrawsPerFrame) / totalSec) : 0.0;

    ok = (mismatches == 0u && dps > 0.0);
    if (OutDps)   *OutDps   = dps;
    if (OutAvgMs) *OutAvgMs = avgMs;
    if (OutP99Ms) *OutP99Ms = p99Ms;
    if (OutCrc)   *OutCrc   = crc32;

    printf("[BENCH-UX-2/4] Single-Pass State-Churn (%ux%u draws): %.0f draws/s (avg=%.2fms p99=%.2fms crc=0x%08X mismatches=%u) -> %s\n",
           (unsigned)kBenchFrames, (unsigned)kDrawsPerFrame, dps, avgMs, p99Ms, crc32, mismatches,
           ok ? "PASS" : "FAIL");

cleanup:
    ID3D11DeviceContext_ClearState(Ctx);
    for (UINT t = 0u; t < 4u; ++t) {
        if (srv[t]) ID3D11ShaderResourceView_Release(srv[t]);
        if (tex[t]) ID3D11Texture2D_Release(tex[t]);
    }
    if (sampLin)      ID3D11SamplerState_Release(sampLin);
    if (sampPt)       ID3D11SamplerState_Release(sampPt);
    if (rsScissorOff) ID3D11RasterizerState_Release(rsScissorOff);
    if (rsScissorOn)  ID3D11RasterizerState_Release(rsScissorOn);
    if (dssAlways)    ID3D11DepthStencilState_Release(dssAlways);
    if (dssLess)      ID3D11DepthStencilState_Release(dssLess);
    if (bsAlpha)      ID3D11BlendState_Release(bsAlpha);
    if (bsOpaque)     ID3D11BlendState_Release(bsOpaque);
    if (psCbHalf)     ID3D11Buffer_Release(psCbHalf);
    if (psCbOpaque)   ID3D11Buffer_Release(psCbOpaque);
    if (vsCb)         ID3D11Buffer_Release(vsCb);
    if (vb)           ID3D11Buffer_Release(vb);
    if (il)           ID3D11InputLayout_Release(il);
    if (ps)           ID3D11PixelShader_Release(ps);
    if (vs)           ID3D11VertexShader_Release(vs);
    if (dsv)          ID3D11DepthStencilView_Release(dsv);
    if (ds)           ID3D11Texture2D_Release(ds);
    if (stg)          ID3D11Texture2D_Release(stg);
    if (rtv)          ID3D11RenderTargetView_Release(rtv);
    if (rt)           ID3D11Texture2D_Release(rt);
    return ok;
}

static BOOL BenchRunShaderVariantPass(
    BOOL DoSwitchBench,
    double *OutCompileFirstDrawMs,
    double *OutSwitchUs)
{
    ID3D11Device *dev = NULL;
    ID3D11DeviceContext *ctx = NULL;
    D3D_FEATURE_LEVEL fl = D3D_FEATURE_LEVEL_9_3;
    DXGI_ADAPTER_DESC desc;
    memset(&desc, 0, sizeof(desc));

    ID3D11Query *evQuery = NULL;
    ID3D11Texture2D *rtBgra = NULL, *stgBgra = NULL, *rtRgba = NULL, *tex = NULL;
    ID3D11RenderTargetView *rtvBgra = NULL, *rtvRgba = NULL;
    ID3D11ShaderResourceView *srv = NULL;
    ID3D11VertexShader *vsCol = NULL, *vsBench = NULL;
    ID3D11PixelShader *psCol = NULL, *psLit = NULL, *psTex = NULL;
    ID3D11ComputeShader *cs = NULL;
    ID3D11InputLayout *ilBench = NULL;
    ID3D11Buffer *vb = NULL, *vsCb = NULL, *psCb = NULL;
    ID3D11BlendState *bsOpaque = NULL, *bsAlpha = NULL;
    ID3D11SamplerState *samp = NULL;
    BOOL ok = FALSE;

    if (!CreateHardwareDevice(&dev, &ctx, &fl, &desc)) {
        return FALSE;
    }

    D3D11_QUERY_DESC qd = { D3D11_QUERY_EVENT, 0 };
    if (FAILED(ID3D11Device_CreateQuery(dev, &qd, &evQuery)) ||
        !CreateRtAndStaging(dev, 64, 64, DXGI_FORMAT_B8G8R8A8_UNORM, 0, &rtBgra, &rtvBgra, &stgBgra) ||
        !CreateRtAndStaging(dev, 64, 64, DXGI_FORMAT_R8G8B8A8_UNORM, 0, &rtRgba, &rtvRgba, NULL)) {
        goto cleanup;
    }

    uint32_t solidCyan[16 * 16];
    for (UINT i = 0u; i < 256u; ++i) solidCyan[i] = 0xFF00FFFFu;
    D3D11_TEXTURE2D_DESC td;
    memset(&td, 0, sizeof(td));
    td.Width = 16; td.Height = 16; td.MipLevels = 1; td.ArraySize = 1;
    td.Format = DXGI_FORMAT_B8G8R8A8_UNORM; td.SampleDesc.Count = 1;
    td.Usage = D3D11_USAGE_DEFAULT; td.BindFlags = D3D11_BIND_SHADER_RESOURCE;
    D3D11_SUBRESOURCE_DATA initT = { solidCyan, 16u * 4u, 0u };
    if (FAILED(ID3D11Device_CreateTexture2D(dev, &td, &initT, &tex)) ||
        FAILED(ID3D11Device_CreateShaderResourceView(dev, (ID3D11Resource *)tex, NULL, &srv))) {
        goto cleanup;
    }

    D3D11_BLEND_DESC bd;
    memset(&bd, 0, sizeof(bd));
    bd.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
    if (FAILED(ID3D11Device_CreateBlendState(dev, &bd, &bsOpaque))) goto cleanup;
    bd.RenderTarget[0].BlendEnable    = TRUE;
    bd.RenderTarget[0].SrcBlend       = D3D11_BLEND_SRC_ALPHA;
    bd.RenderTarget[0].DestBlend      = D3D11_BLEND_INV_SRC_ALPHA;
    bd.RenderTarget[0].BlendOp        = D3D11_BLEND_OP_ADD;
    bd.RenderTarget[0].SrcBlendAlpha  = D3D11_BLEND_ONE;
    bd.RenderTarget[0].DestBlendAlpha = D3D11_BLEND_ZERO;
    bd.RenderTarget[0].BlendOpAlpha   = D3D11_BLEND_OP_ADD;
    if (FAILED(ID3D11Device_CreateBlendState(dev, &bd, &bsAlpha))) goto cleanup;

    D3D11_SAMPLER_DESC sd;
    memset(&sd, 0, sizeof(sd));
    sd.Filter = D3D11_FILTER_MIN_MAG_MIP_POINT;
    sd.AddressU = sd.AddressV = sd.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
    if (FAILED(ID3D11Device_CreateSamplerState(dev, &sd, &samp))) goto cleanup;

    BENCH_VERT unitQuad[6];
    BenchFillUnitQuad(unitQuad);
    BENCH_XFORM_CB xcbInit = { { 0.0f, 0.0f, 1.0f, 1.0f }, { 0.5f, 1.0f, 0.25f, 1.0f } };
    float tintInit[4] = { 1.0f, 1.0f, 1.0f, 1.0f };
    vb   = CreateSimpleBuffer(dev, D3D11_BIND_VERTEX_BUFFER,   D3D11_USAGE_DEFAULT, 0, unitQuad, sizeof(unitQuad));
    vsCb = CreateSimpleBuffer(dev, D3D11_BIND_CONSTANT_BUFFER, D3D11_USAGE_DEFAULT, 0, &xcbInit, sizeof(xcbInit));
    psCb = CreateSimpleBuffer(dev, D3D11_BIND_CONSTANT_BUFFER, D3D11_USAGE_DEFAULT, 0, tintInit, sizeof(tintInit));
    if (!vb || !vsCb || !psCb) goto cleanup;

    static const D3D11_INPUT_ELEMENT_DESC el[3] = {
        { "POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT,    0,  0, D3D11_INPUT_PER_VERTEX_DATA, 0 },
        { "COLOR",    0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0 },
        { "TEXCOORD", 0, DXGI_FORMAT_R32G32_FLOAT,       0, 28, D3D11_INPUT_PER_VERTEX_DATA, 0 },
    };

    LARGE_INTEGER qpf, t0, t1;
    QueryPerformanceFrequency(&qpf);
    QueryPerformanceCounter(&t0);

    if (FAILED(ID3D11Device_CreateVertexShader(dev, g_VsFullColorDxbc,  sizeof(g_VsFullColorDxbc),  NULL, &vsCol)) ||
        FAILED(ID3D11Device_CreatePixelShader(dev,  g_PsFullColorDxbc,  sizeof(g_PsFullColorDxbc),  NULL, &psCol)) ||
        FAILED(ID3D11Device_CreateVertexShader(dev, g_VsBenchXformDxbc, sizeof(g_VsBenchXformDxbc), NULL, &vsBench)) ||
        FAILED(ID3D11Device_CreatePixelShader(dev,  g_PsBenchLitDxbc,   sizeof(g_PsBenchLitDxbc),   NULL, &psLit)) ||
        FAILED(ID3D11Device_CreatePixelShader(dev,  g_PsBenchTexTintDxbc, sizeof(g_PsBenchTexTintDxbc), NULL, &psTex)) ||
        FAILED(ID3D11Device_CreateComputeShader(dev, g_CsDispatchTidDxbc, sizeof(g_CsDispatchTidDxbc), NULL, &cs)) ||
        FAILED(ID3D11Device_CreateInputLayout(dev, el, 3, g_VsBenchXformDxbc, sizeof(g_VsBenchXformDxbc), &ilBench))) {
        goto cleanup;
    }

    D3D11_VIEWPORT vp = { 0.0f, 0.0f, 64.0f, 64.0f, 0.0f, 1.0f };
    UINT stride = sizeof(BENCH_VERT), off = 0u;
    float clearBg[4] = { 0.0f, 0.0f, 0.0f, 1.0f };

    /* Exercise 8 distinct pipeline variants (2 RT formats x 2 blend states x 2 PS shaders) */
    ID3D11RenderTargetView *rtvs[2] = { rtvRgba, rtvBgra };
    ID3D11BlendState *blends[2]     = { bsOpaque, bsAlpha };
    ID3D11PixelShader *psh[2]       = { psTex, psLit };

    ID3D11DeviceContext_RSSetViewports(ctx, 1, &vp);
    ID3D11DeviceContext_IASetInputLayout(ctx, ilBench);
    ID3D11DeviceContext_IASetPrimitiveTopology(ctx, D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    ID3D11DeviceContext_IASetVertexBuffers(ctx, 0, 1, &vb, &stride, &off);
    ID3D11DeviceContext_VSSetShader(ctx, vsBench, NULL, 0);
    ID3D11DeviceContext_VSSetConstantBuffers(ctx, 1, 1, &vsCb);
    ID3D11DeviceContext_PSSetConstantBuffers(ctx, 0, 1, &psCb);
    ID3D11DeviceContext_PSSetShaderResources(ctx, 0, 1, &srv);
    ID3D11DeviceContext_PSSetSamplers(ctx, 0, 1, &samp);

    for (UINT ri = 0u; ri < 2u; ++ri) {
        ID3D11DeviceContext_OMSetRenderTargets(ctx, 1, &rtvs[ri], NULL);
        ID3D11DeviceContext_ClearRenderTargetView(ctx, rtvs[ri], clearBg);
        for (UINT bi = 0u; bi < 2u; ++bi) {
            ID3D11DeviceContext_OMSetBlendState(ctx, blends[bi], NULL, 0xFFFFFFFFu);
            for (UINT pi = 0u; pi < 2u; ++pi) {
                ID3D11DeviceContext_PSSetShader(ctx, psh[pi], NULL, 0);
                ID3D11DeviceContext_Draw(ctx, 6u, 0u);
            }
        }
    }

    if (!BenchWaitGpuIdle(ctx, evQuery)) {
        goto cleanup;
    }
    QueryPerformanceCounter(&t1);
    if (OutCompileFirstDrawMs) {
        *OutCompileFirstDrawMs = ((double)(t1.QuadPart - t0.QuadPart) * 1000.0) / (double)qpf.QuadPart;
    }

    /* Verify final draw on rtBgra (psLit opaque/alpha -> colorMod (0.5, 1.0, 0.25, 1.0) = (128, 255, 64)) */
    uint32_t px = 0u;
    if (!ReadPixelBgra(ctx, rtBgra, stgBgra, 32, 32, &px) ||
        !PixelNearBgra(px, 128u, 255u, 64u, 255u, 3)) {
        printf("[BENCH-UX-3] FAIL: shader variant pixel mismatch got=0x%08X\n", px);
        goto cleanup;
    }

    if (DoSwitchBench) {
        enum { kSwitchDraws = 1000 };
        LARGE_INTEGER ts0, ts1;
        ID3D11DeviceContext_OMSetRenderTargets(ctx, 1, &rtvBgra, NULL);
        QueryPerformanceCounter(&ts0);
        for (UINT i = 0u; i < kSwitchDraws; ++i) {
            ID3D11DeviceContext_OMSetBlendState(ctx, blends[i & 1u], NULL, 0xFFFFFFFFu);
            ID3D11DeviceContext_PSSetShader(ctx, psh[(i >> 1u) & 1u], NULL, 0);
            ID3D11DeviceContext_Draw(ctx, 6u, 0u);
        }
        if (!BenchWaitGpuIdle(ctx, evQuery)) {
            goto cleanup;
        }
        QueryPerformanceCounter(&ts1);
        if (OutSwitchUs) {
            *OutSwitchUs = ((double)(ts1.QuadPart - ts0.QuadPart) * 1000000.0) /
                           ((double)qpf.QuadPart * (double)kSwitchDraws);
        }
    }

    ok = TRUE;

cleanup:
    if (ctx) ID3D11DeviceContext_ClearState(ctx);
    if (samp)     ID3D11SamplerState_Release(samp);
    if (bsAlpha)  ID3D11BlendState_Release(bsAlpha);
    if (bsOpaque) ID3D11BlendState_Release(bsOpaque);
    if (psCb)     ID3D11Buffer_Release(psCb);
    if (vsCb)     ID3D11Buffer_Release(vsCb);
    if (vb)       ID3D11Buffer_Release(vb);
    if (ilBench)  ID3D11InputLayout_Release(ilBench);
    if (cs)       ID3D11ComputeShader_Release(cs);
    if (psTex)    ID3D11PixelShader_Release(psTex);
    if (psLit)    ID3D11PixelShader_Release(psLit);
    if (psCol)    ID3D11PixelShader_Release(psCol);
    if (vsBench)  ID3D11VertexShader_Release(vsBench);
    if (vsCol)    ID3D11VertexShader_Release(vsCol);
    if (srv)      ID3D11ShaderResourceView_Release(srv);
    if (tex)      ID3D11Texture2D_Release(tex);
    if (rtvRgba)  ID3D11RenderTargetView_Release(rtvRgba);
    if (rtRgba)   ID3D11Texture2D_Release(rtRgba);
    if (stgBgra)  ID3D11Texture2D_Release(stgBgra);
    if (rtvBgra)  ID3D11RenderTargetView_Release(rtvBgra);
    if (rtBgra)   ID3D11Texture2D_Release(rtBgra);
    if (evQuery)  ID3D11Query_Release(evQuery);
    if (ctx)      ID3D11DeviceContext_Release(ctx);
    if (dev)      ID3D11Device_Release(dev);
    return ok;
}

static BOOL BenchUx_ShaderVariants(
    double *OutColdMs,
    double *OutWarmMs,
    double *OutSwitchUs)
{
    double coldMs = 0.0, warmMs = 0.0, switchUs = 0.0;
    BOOL ok1 = BenchRunShaderVariantPass(FALSE, &coldMs, NULL);
    BOOL ok2 = ok1 ? BenchRunShaderVariantPass(TRUE, &warmMs, &switchUs) : FALSE;
    BOOL ok  = (ok1 && ok2);

    if (OutColdMs)   *OutColdMs   = coldMs;
    if (OutWarmMs)   *OutWarmMs   = warmMs;
    if (OutSwitchUs) *OutSwitchUs = switchUs;

    printf("[BENCH-UX-3/4] Shader-Variant Compile & Switch (6 shaders, 8 PSOs): cold=%.2fms warm=%.2fms switch=%.2fus/draw -> %s\n",
           coldMs, warmMs, switchUs, ok ? "PASS" : "FAIL");
    return ok;
}

static BOOL BenchUx_UifTextureUpload(
    ID3D11Device *Dev,
    ID3D11DeviceContext *Ctx,
    ID3D11Query *EvQuery,
    double *OutUps,
    double *OutMbps,
    double *OutAvgMs,
    double *OutP99Ms,
    uint32_t *OutCrc)
{
    enum { kWarmupFrames = 3, kBenchFrames = 60, kTexCount = 8 };
    ID3D11Texture2D *rt = NULL, *stg = NULL;
    ID3D11RenderTargetView *rtv = NULL;
    ID3D11VertexShader *vs = NULL;
    ID3D11PixelShader *ps = NULL;
    ID3D11InputLayout *il = NULL;
    ID3D11Buffer *vb = NULL, *vsCb = NULL, *psCb = NULL;
    ID3D11SamplerState *samp = NULL;
    ID3D11Texture2D *tex[kTexCount] = { 0 };
    ID3D11ShaderResourceView *srv[kTexCount] = { 0 };
    uint32_t *srcFull[kTexCount] = { 0 };
    uint32_t *srcSub[4] = { 0 };
    BOOL ok = FALSE;

    static const uint32_t kBaseBgra[kTexCount] = {
        0xFFFF0000u, 0xFF00FF00u, 0xFF0000FFu, 0xFFFFFF00u,
        0xFFFF00FFu, 0xFF00FFFFu, 0xFFFF8000u, 0xFF8000FFu
    };
    static const uint32_t kSubBgra[4] = {
        0xFF40C080u, 0xFFC04080u, 0xFF4080C0u, 0xFF80C040u
    };
    static const D3D11_INPUT_ELEMENT_DESC el[3] = {
        { "POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT,    0,  0, D3D11_INPUT_PER_VERTEX_DATA, 0 },
        { "COLOR",    0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0 },
        { "TEXCOORD", 0, DXGI_FORMAT_R32G32_FLOAT,       0, 28, D3D11_INPUT_PER_VERTEX_DATA, 0 },
    };

    if (!CreateRtAndStaging(Dev, 512, 512, DXGI_FORMAT_B8G8R8A8_UNORM, 0, &rt, &rtv, &stg) ||
        FAILED(ID3D11Device_CreateVertexShader(Dev, g_VsBenchXformDxbc, sizeof(g_VsBenchXformDxbc), NULL, &vs)) ||
        FAILED(ID3D11Device_CreatePixelShader(Dev, g_PsBenchTexTintDxbc, sizeof(g_PsBenchTexTintDxbc), NULL, &ps)) ||
        FAILED(ID3D11Device_CreateInputLayout(Dev, el, 3, g_VsBenchXformDxbc, sizeof(g_VsBenchXformDxbc), &il))) {
        goto cleanup;
    }

    D3D11_SAMPLER_DESC sd;
    memset(&sd, 0, sizeof(sd));
    sd.Filter = D3D11_FILTER_MIN_MAG_MIP_POINT;
    sd.AddressU = sd.AddressV = sd.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
    if (FAILED(ID3D11Device_CreateSamplerState(Dev, &sd, &samp))) goto cleanup;

    for (UINT i = 0u; i < kTexCount; ++i) {
        srcFull[i] = (uint32_t *)malloc(256u * 256u * sizeof(uint32_t));
        if (!srcFull[i]) goto cleanup;
        for (UINT p = 0u; p < 256u * 256u; ++p) srcFull[i][p] = kBaseBgra[i];

        D3D11_TEXTURE2D_DESC td;
        memset(&td, 0, sizeof(td));
        td.Width = 256; td.Height = 256; td.MipLevels = 1; td.ArraySize = 1;
        td.Format = DXGI_FORMAT_B8G8R8A8_UNORM; td.SampleDesc.Count = 1;
        td.Usage = D3D11_USAGE_DEFAULT; td.BindFlags = D3D11_BIND_SHADER_RESOURCE;
        D3D11_SUBRESOURCE_DATA initD = { srcFull[i], 256u * 4u, 0u };
        if (FAILED(ID3D11Device_CreateTexture2D(Dev, &td, &initD, &tex[i])) ||
            FAILED(ID3D11Device_CreateShaderResourceView(Dev, (ID3D11Resource *)tex[i], NULL, &srv[i]))) {
            goto cleanup;
        }
    }
    for (UINT i = 0u; i < 4u; ++i) {
        srcSub[i] = (uint32_t *)malloc(128u * 128u * sizeof(uint32_t));
        if (!srcSub[i]) goto cleanup;
        for (UINT p = 0u; p < 128u * 128u; ++p) srcSub[i][p] = kSubBgra[i];
    }

    BENCH_VERT unitQuad[6];
    BenchFillUnitQuad(unitQuad);
    float oneTint[4] = { 1.0f, 1.0f, 1.0f, 1.0f };
    vb   = CreateSimpleBuffer(Dev, D3D11_BIND_VERTEX_BUFFER,   D3D11_USAGE_DEFAULT, 0, unitQuad, sizeof(unitQuad));
    vsCb = CreateSimpleBuffer(Dev, D3D11_BIND_CONSTANT_BUFFER, D3D11_USAGE_DYNAMIC, D3D11_CPU_ACCESS_WRITE, NULL, sizeof(BENCH_XFORM_CB));
    psCb = CreateSimpleBuffer(Dev, D3D11_BIND_CONSTANT_BUFFER, D3D11_USAGE_DEFAULT, 0, oneTint, sizeof(oneTint));
    if (!vb || !vsCb || !psCb) goto cleanup;

    D3D11_VIEWPORT vp = { 0.0f, 0.0f, 512.0f, 512.0f, 0.0f, 1.0f };
    UINT stride = sizeof(BENCH_VERT), off = 0u;
    float clearBg[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
    const D3D11_BOX subBox = { 64u, 64u, 0u, 192u, 192u, 1u };

    LARGE_INTEGER qpf;
    QueryPerformanceFrequency(&qpf);
    double frameMs[kBenchFrames];
    double totalSec = 0.0;

    for (UINT f = 0u; f < (UINT)(kWarmupFrames + kBenchFrames); ++f) {
        LARGE_INTEGER tf0, tf1;
        QueryPerformanceCounter(&tf0);

        /* 4 full 256x256 uploads (1 MB) + 4 partial 128x128 sub-box uploads (256 KB) = 1.25 MB/frame */
        for (UINT i = 0u; i < 4u; ++i) {
            ID3D11DeviceContext_UpdateSubresource(Ctx, (ID3D11Resource *)tex[i], 0u, NULL, srcFull[i], 256u * 4u, 0u);
        }
        for (UINT i = 0u; i < 4u; ++i) {
            ID3D11DeviceContext_UpdateSubresource(Ctx, (ID3D11Resource *)tex[4u + i], 0u, &subBox, srcSub[i], 128u * 4u, 0u);
        }

        ID3D11DeviceContext_OMSetRenderTargets(Ctx, 1, &rtv, NULL);
        ID3D11DeviceContext_RSSetViewports(Ctx, 1, &vp);
        ID3D11DeviceContext_OMSetBlendState(Ctx, NULL, NULL, 0xFFFFFFFFu);
        ID3D11DeviceContext_OMSetDepthStencilState(Ctx, NULL, 0);
        ID3D11DeviceContext_RSSetState(Ctx, NULL);
        ID3D11DeviceContext_ClearRenderTargetView(Ctx, rtv, clearBg);
        ID3D11DeviceContext_IASetInputLayout(Ctx, il);
        ID3D11DeviceContext_IASetPrimitiveTopology(Ctx, D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
        ID3D11DeviceContext_IASetVertexBuffers(Ctx, 0, 1, &vb, &stride, &off);
        ID3D11DeviceContext_VSSetShader(Ctx, vs, NULL, 0);
        ID3D11DeviceContext_PSSetShader(Ctx, ps, NULL, 0);
        ID3D11DeviceContext_VSSetConstantBuffers(Ctx, 1, 1, &vsCb);
        ID3D11DeviceContext_PSSetConstantBuffers(Ctx, 0, 1, &psCb);
        ID3D11DeviceContext_PSSetSamplers(Ctx, 0, 1, &samp);

        /* Composite all 8 textures in a 4x2 grid (each tile 128x256 px) */
        for (UINT i = 0u; i < kTexCount; ++i) {
            UINT col = i & 3u;
            UINT row = i >> 2u;
            float ndcX = -0.75f + (float)col * 0.5f;
            float ndcY =  0.5f  - (float)row * 1.0f;

            D3D11_MAPPED_SUBRESOURCE mv;
            memset(&mv, 0, sizeof(mv));
            if (FAILED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)vsCb, 0, D3D11_MAP_WRITE_DISCARD, 0, &mv)) || !mv.pData) {
                goto cleanup;
            }
            BENCH_XFORM_CB *xcb = (BENCH_XFORM_CB *)mv.pData;
            xcb->offsetScale[0] = ndcX;
            xcb->offsetScale[1] = ndcY;
            xcb->offsetScale[2] = 0.25f;
            xcb->offsetScale[3] = 0.5f;
            xcb->colorMod[0] = 1.0f; xcb->colorMod[1] = 1.0f; xcb->colorMod[2] = 1.0f; xcb->colorMod[3] = 1.0f;
            ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)vsCb, 0);

            ID3D11DeviceContext_PSSetShaderResources(Ctx, 0, 1, &srv[i]);
            ID3D11DeviceContext_Draw(Ctx, 6u, 0u);
        }

        if (!BenchWaitGpuIdle(Ctx, EvQuery)) {
            printf("[BENCH-UX-4] FAIL: GPU sync error on frame %u\n", f);
            goto cleanup;
        }
        QueryPerformanceCounter(&tf1);

        if (f >= kWarmupFrames) {
            double dtSec = (double)(tf1.QuadPart - tf0.QuadPart) / (double)qpf.QuadPart;
            frameMs[f - kWarmupFrames] = dtSec * 1000.0;
            totalSec += dtSec;
        }
    }

    /* Verify all 4 full tiles + outer border & inner sub-box of all 4 partial tiles (12 sample points) */
    UINT sampleCoords[12][2];
    uint32_t samples[12];
    for (UINT i = 0u; i < 4u; ++i) {
        sampleCoords[i][0] = i * 128u + 64u;
        sampleCoords[i][1] = 128u;
    }
    for (UINT i = 0u; i < 4u; ++i) {
        sampleCoords[4u + i][0] = i * 128u + 16u;  /* outer border -> base color */
        sampleCoords[4u + i][1] = 256u + 32u;
        sampleCoords[8u + i][0] = i * 128u + 64u;  /* inner sub-box -> sub color */
        sampleCoords[8u + i][1] = 256u + 128u;
    }

    uint32_t crc32 = 0u;
    if (!BenchReadSurfaceAndCrc(Ctx, rt, stg, 512, 512, &crc32, sampleCoords, samples, 12u)) {
        goto cleanup;
    }

    UINT mismatches = 0u;
    for (UINT i = 0u; i < 8u; ++i) {
        uint32_t exp = kBaseBgra[i];
        if (!PixelNearBgra(samples[i], (uint8_t)(exp >> 16), (uint8_t)(exp >> 8), (uint8_t)exp, 255u, 3)) {
            mismatches++;
        }
    }
    for (UINT i = 0u; i < 4u; ++i) {
        uint32_t exp = kSubBgra[i];
        if (!PixelNearBgra(samples[8u + i], (uint8_t)(exp >> 16), (uint8_t)(exp >> 8), (uint8_t)exp, 255u, 3)) {
            mismatches++;
        }
    }

    BenchSortDoubles(frameMs, kBenchFrames);
    double avgMs    = (totalSec * 1000.0) / (double)kBenchFrames;
    double p99Ms    = frameMs[((kBenchFrames - 1u) * 99u) / 100u];
    double totalMb  = (double)kBenchFrames * 1.25;
    double ups      = (totalSec > 0.0) ? ((double)(kBenchFrames * kTexCount) / totalSec) : 0.0;
    double mbps     = (totalSec > 0.0) ? (totalMb / totalSec) : 0.0;

    ok = (mismatches == 0u && mbps > 0.0);
    if (OutUps)   *OutUps   = ups;
    if (OutMbps)  *OutMbps  = mbps;
    if (OutAvgMs) *OutAvgMs = avgMs;
    if (OutP99Ms) *OutP99Ms = p99Ms;
    if (OutCrc)   *OutCrc   = crc32;

    printf("[BENCH-UX-4/4] UIF UpdateSubresource+Draw (%ux8 uploads, %.1f MB): %.0f up/s %.1f MB/s (avg=%.2fms p99=%.2fms crc=0x%08X mismatches=%u) -> %s\n",
           (unsigned)kBenchFrames, totalMb, ups, mbps, avgMs, p99Ms, crc32, mismatches,
           ok ? "PASS" : "FAIL");

cleanup:
    ID3D11DeviceContext_ClearState(Ctx);
    for (UINT i = 0u; i < 4u; ++i) {
        if (srcSub[i]) free(srcSub[i]);
    }
    for (UINT i = 0u; i < kTexCount; ++i) {
        if (srcFull[i]) free(srcFull[i]);
        if (srv[i])     ID3D11ShaderResourceView_Release(srv[i]);
        if (tex[i])     ID3D11Texture2D_Release(tex[i]);
    }
    if (samp) ID3D11SamplerState_Release(samp);
    if (psCb) ID3D11Buffer_Release(psCb);
    if (vsCb) ID3D11Buffer_Release(vsCb);
    if (vb)   ID3D11Buffer_Release(vb);
    if (il)   ID3D11InputLayout_Release(il);
    if (ps)   ID3D11PixelShader_Release(ps);
    if (vs)   ID3D11VertexShader_Release(vs);
    if (stg)  ID3D11Texture2D_Release(stg);
    if (rtv)  ID3D11RenderTargetView_Release(rtv);
    if (rt)   ID3D11Texture2D_Release(rt);
    return ok;
}

static int RunBenchUxMode(void)
{
    printf("=== RasPutWin D3D11 UX Microbenchmark Suite (--bench-ux) ===\n");

    ID3D11Device *dev = NULL;
    ID3D11DeviceContext *ctx = NULL;
    ID3D11Query *evQuery = NULL;
    D3D_FEATURE_LEVEL fl = D3D_FEATURE_LEVEL_9_3;
    DXGI_ADAPTER_DESC desc;
    memset(&desc, 0, sizeof(desc));

    if (!CreateHardwareDevice(&dev, &ctx, &fl, &desc)) {
        printf("BENCH_UX: FAIL\n");
        return 1;
    }

    D3D11_QUERY_DESC qd = { D3D11_QUERY_EVENT, 0 };
    if (FAILED(ID3D11Device_CreateQuery(dev, &qd, &evQuery))) {
        ID3D11DeviceContext_Release(ctx);
        ID3D11Device_Release(dev);
        printf("BENCH_UX: FAIL\n");
        return 1;
    }

    double dynDps = 0.0, dynAvgMs = 0.0, dynP99Ms = 0.0;
    double churnDps = 0.0, churnAvgMs = 0.0, churnP99Ms = 0.0;
    double shaderColdMs = 0.0, shaderWarmMs = 0.0, shaderSwitchUs = 0.0;
    double uifUps = 0.0, uifMbps = 0.0, uifAvgMs = 0.0, uifP99Ms = 0.0;
    uint32_t dynCrc = 0u, churnCrc = 0u, uifCrc = 0u;

    BOOL ok1 = BenchUx_DynamicDrawBurst(dev, ctx, evQuery, &dynDps, &dynAvgMs, &dynP99Ms, &dynCrc);
    BOOL ok2 = BenchUx_StateChurn(dev, ctx, evQuery, &churnDps, &churnAvgMs, &churnP99Ms, &churnCrc);
    BOOL ok4 = BenchUx_UifTextureUpload(dev, ctx, evQuery, &uifUps, &uifMbps, &uifAvgMs, &uifP99Ms, &uifCrc);

    ID3D11Query_Release(evQuery);
    ID3D11DeviceContext_Release(ctx);
    ID3D11Device_Release(dev);

    /* Run shader-variant cold/warm benchmark after releasing primary device */
    BOOL ok3 = BenchUx_ShaderVariants(&shaderColdMs, &shaderWarmMs, &shaderSwitchUs);

    BOOL allOk = (ok1 && ok2 && ok3 && ok4);
    uint32_t combinedCrc = dynCrc ^ churnCrc ^ uifCrc;
    printf("BENCH_UX_SUMMARY: dyn_dps=%.1f dyn_avg_ms=%.2f dyn_p99_ms=%.2f churn_dps=%.1f churn_avg_ms=%.2f churn_p99_ms=%.2f shader_cold_ms=%.2f shader_warm_ms=%.2f shader_switch_us=%.2f uif_ups=%.1f uif_mbps=%.2f uif_avg_ms=%.2f uif_p99_ms=%.2f crc=0x%08X %s\n",
           dynDps, dynAvgMs, dynP99Ms,
           churnDps, churnAvgMs, churnP99Ms,
           shaderColdMs, shaderWarmMs, shaderSwitchUs,
           uifUps, uifMbps, uifAvgMs, uifP99Ms,
           combinedCrc, allOk ? "PASS" : "FAIL");
    printf("%s\n", allOk ? "BENCH_UX: PASS" : "BENCH_UX: FAIL");
    return allOk ? 0 : 1;
}

/* =========================================================================
 * Entry Point for --full / --bench-ux / --shared-child / --cache-child / --low-il-smoke / --multi-proc-stress
 * ========================================================================= */

int RunFullD3d11Mode(int argc, wchar_t **argv)
{
    for (int i = 1; i < argc; ++i) {
        if (_wcsicmp(argv[i], L"--bench-ux") == 0) {
            return RunBenchUxMode();
        }
        if (_wcsicmp(argv[i], L"--shared-child") == 0 && (i + 1) < argc) {
            return RunSharedChildProcess(argv[i + 1]);
        }
        if (_wcsicmp(argv[i], L"--cache-child") == 0) {
            return RunCacheChildProcess();
        }
        if (_wcsicmp(argv[i], L"--low-il-child") == 0) {
            return RunLowIlChildProcess();
        }
        if (_wcsicmp(argv[i], L"--low-il-smoke") == 0) {
            return RunLowIlSmokeParent();
        }
        if (_wcsicmp(argv[i], L"--stress-child") == 0 && (i + 4) < argc) {
            int idx = _wtoi(argv[i + 1]);
            return RunStressChildProcess(idx, argv[i + 2], argv[i + 3], argv[i + 4]);
        }
        if (_wcsicmp(argv[i], L"--multi-proc-stress") == 0) {
            int cnt = ((i + 1) < argc) ? _wtoi(argv[i + 1]) : 24;
            return RunMultiProcStress(cnt);
        }
    }

    printf("=== RasPutWin GPU-PROD-WP1 Full Public D3D11/DXGI Conformance Suite (FL 10_1) ===\n");

    ID3D11Device *dev = NULL;
    ID3D11DeviceContext *ctx = NULL;
    D3D_FEATURE_LEVEL fl = D3D_FEATURE_LEVEL_9_3;
    DXGI_ADAPTER_DESC desc;
    memset(&desc, 0, sizeof(desc));

    if (!CreateHardwareDevice(&dev, &ctx, &fl, &desc)) {
        return 1;
    }

    HMODULE hUmd = GetModuleHandleW(L"vc7umd11.dll");
    WCHAR umdPath[MAX_PATH] = { 0 };
    if (hUmd) {
        GetModuleFileNameW(hUmd, umdPath, MAX_PATH);
    }
    BOOL dirid13Ok = (hUmd != NULL &&
                      wcsstr(umdPath, L"DriverStore\\FileRepository\\vc7km.inf_arm64_") != NULL);
    BOOL fl101Ok   = (fl == D3D_FEATURE_LEVEL_11_0 || fl == D3D_FEATURE_LEVEL_10_1);

    printf("[FULL-1/7] Hardware Device: '%ls' (VID=0x%04X DID=0x%04X FL=0x%X), UMD='%ls' -> %s\n",
           desc.Description, desc.VendorId, desc.DeviceId, (unsigned)fl, umdPath,
           (dirid13Ok && fl101Ok) ? "PASS" : "FAIL");

    BOOL ok2 = TestGeometryBlendDepthStencilCb(dev, ctx);
    BOOL ok3 = Test4096CubeAndBc(dev, ctx);
    BOOL ok4 = TestCrossProcessSharedSurface(dev, ctx);
    BOOL ok5 = TestWarmShaderCacheChild();
    BOOL ok6 = TestSwapChain300Frames(dev, ctx);
    BOOL ok7 = TestFl10_1HardwareGates(dev, ctx);
    BOOL ok8  = TestComputeDispatchThreadId(dev, ctx, FALSE);
    BOOL ok9  = TestCullingAndA8RenderTarget(dev, ctx);
    BOOL ok10 = TestWave1PipelineOptimizations(dev, ctx);
    BOOL ok11 = TestWave3StencilsAndTypedUavs(dev, ctx);
    BOOL ok12 = TestVertexIdClipDistAndDynSrv(dev, ctx);

    ID3D11DeviceContext_Release(ctx);
    ID3D11Device_Release(dev);

    BOOL allOk = (dirid13Ok && fl101Ok && ok2 && ok3 && ok4 && ok5 && ok6 && ok7 && ok8 && ok9 && ok10 && ok11 && ok12);
    printf("%s\n", allOk ? "ALL D3D11 TESTS PASS" : "D3D11 FULL SUITE FAILED");
    return allOk ? 0 : 1;
}
