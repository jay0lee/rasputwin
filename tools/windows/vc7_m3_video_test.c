/*
 * RasPutWin - HEVC-WP2 D3D11VA VideoProcessor & NV12/P010 Verification Suite
 *
 * Tests on live VideoCore VII (BCM2712 V3D 7.1.6 Node 0):
 *   1. ExtendedResourceSharing == TRUE, ID3D11VideoDevice / ID3D11VideoContext1 QI,
 *      NV12 & P010 format support, decoder profile count == 0 (WP2 gate)
 *   2. Multi-plane NV12 & P010 resource UpdateSubresource / Map / CopySubresourceRegion /
 *      Planar SRV & Planar RTV (Luma + Chroma)
 *   3. Hardware VideoProcessorBlt PSNR (>= 48.0 dB) & SSIM (>= 0.995) across:
 *      - NV12 -> BGRA8/RGBA8 (BT.601 / BT.709 / BT.2020, Studio & Full)
 *      - P010 -> BGRA8 / R10G10B10A2 (BT.709 / BT.2020, Studio & Full)
 *      - Synthetic SAND128 8-bit (sand8) -> BGRA8
 *      - Synthetic P030 SAND128 10-bit 3-in-32b (sand30) -> BGRA8 & P010 Linear
 *      - 720p -> 1080p upscaling & 4K -> 1080p downscaling
 *      - Source crop, dest rect, TargetRect letterbox & background color fill
 *      - Rotation (90/180/270) & H/V mirror
 *      - Per-pixel RGBA + planar alpha substream compositing
 *      - RGB -> NV12 multi-plane output
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: MIT
 */

#define WIN32_LEAN_AND_MEAN
#define COBJMACROS
#include <windows.h>
#include <initguid.h>
#include <d3d11_1.h>
#include <dxva.h>
#include <dxgi1_5.h>
#include <dxgi1_4.h>
#include <dxgi1_3.h>
#include <mfapi.h>
#include <mfidl.h>
#include <mftransform.h>
#include <mfreadwrite.h>
#include <mfmediaengine.h>
#include <mferror.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <winternl.h>
#include <d3dkmthk.h>
#include "../../drivers/vc7km/vc7_abi.h"
#include "../../drivers/vc7km/vc7_escape.h"
#include "vc7_hevc_intra_vectors.h"
#include "vc7_m3_wave3_shaders_gen.h"

/* Minimal D3DKMT Escape thunk (loaded dynamically from gdi32.dll for zero extra link deps) */
typedef UINT32 VC7_D3DKMT_HANDLE;
typedef struct _VC7_D3DKMT_OPENADAPTERFROMLUID {
    LUID              AdapterLuid;
    VC7_D3DKMT_HANDLE hAdapter;
} VC7_D3DKMT_OPENADAPTERFROMLUID;
typedef struct _VC7_D3DKMT_CLOSEADAPTER {
    VC7_D3DKMT_HANDLE hAdapter;
} VC7_D3DKMT_CLOSEADAPTER;
typedef struct _VC7_D3DKMT_ESCAPE {
    VC7_D3DKMT_HANDLE hAdapter;
    VC7_D3DKMT_HANDLE hDevice;
    UINT32            Type;
    UINT32            Flags;
    VOID             *pPrivateDriverData;
    UINT32            PrivateDriverDataSize;
    VC7_D3DKMT_HANDLE hContext;
} VC7_D3DKMT_ESCAPE;
typedef LONG (NTAPI *PFN_D3DKMTOpenAdapterFromLuid)(VC7_D3DKMT_OPENADAPTERFROMLUID *);
typedef LONG (NTAPI *PFN_D3DKMTCloseAdapter)(const VC7_D3DKMT_CLOSEADAPTER *);
typedef LONG (NTAPI *PFN_D3DKMTEscape)(const VC7_D3DKMT_ESCAPE *);

/* Matches umd/vc7umd11/vc7umd11.h */
DEFINE_GUID(VC7_VP_STREAM_EXT_SAND128_GUID,
    0x7C563731u, 0x5341u, 0x4E44u,
    0x31u, 0x32u, 0x38u, 0x50u, 0x30u, 0x33u, 0x30u, 0x00u);

typedef struct _VC7_VP_STREAM_EXT_SAND128 {
    UINT32 TilingMode;
    UINT32 IsP030;
    UINT32 YColStrideRows;
    UINT32 UVColStrideRows;
    UINT32 Plane1OffsetBytes;
} VC7_VP_STREAM_EXT_SAND128;

#ifndef VC7_TILING_SAND128
#define VC7_TILING_SAND128 128u
#endif

#define MIN_PSNR_DB 48.0
#define MIN_SSIM    0.995

static int g_PassCount = 0;
static int g_FailCount = 0;

static void RecordResult(const char *Name, BOOL Ok, const char *Detail)
{
    if (Ok) {
        g_PassCount++;
        printf("[PASS] %-46s %s\n", Name, Detail ? Detail : "");
    } else {
        g_FailCount++;
        printf("[FAIL] %-46s %s\n", Name, Detail ? Detail : "");
    }
    fflush(stdout);
}

/* Steady-state ISR latency gate (#23):
 *   - Fast path: MaxIsrTimeUs <= 15 us passes unconditionally.
 *   - Preemption-tolerant path: wall-clock QPC (CNTPCT_EL0) inside Vc7InterruptRoutine
 *     cannot mask ARM64 GICv3 CLOCK_LEVEL / IPI_LEVEL PPIs or EL3 traps (~8-16 us).
 *     Accept isolated preemption spikes up to a 35 us hard ceiling ONLY when vc7km's
 *     packed ISR telemetry confirms steady average duration <= 12.0 us (120 tenths) AND
 *     >15 us outlier count <= max(2, IsrCount / 500) (<= 0.2% on endurance runs). */
static BOOL CheckSteadyIsrGate(const VC7_ESCAPE_PACKET *Base)
{
    if (Base == NULL) {
        return FALSE;
    }
    if (Base->MaxIsrTimeUs <= 15u) {
        return TRUE;
    }
    if (Base->MaxIsrTimeUs > 35u || Base->Reserved == 0u || Base->IsrCount == 0ull) {
        return FALSE;
    }
    {
        ULONG avgTenths   = Base->Reserved & 0xFFFFu;
        ULONG over15      = (Base->Reserved >> 24) & 0xFFu;
        ULONGLONG maxOutl = Base->IsrCount / 500ull;
        if (maxOutl < 2ull) {
            maxOutl = 2ull;
        }
        if (maxOutl > 254ull) {
            maxOutl = 254ull;
        }
        return (avgTenths > 0u && avgTenths <= 120u && (ULONGLONG)over15 <= maxOutl);
    }
}

static inline double Clamp01(double v)
{
    if (v <= 0.0) return 0.0;
    if (v >= 1.0) return 1.0;
    return v;
}

static inline uint8_t ToU8(double v)
{
    int x = (int)floor(Clamp01(v) * 255.0 + 0.5);
    if (x < 0) x = 0;
    if (x > 255) x = 255;
    return (uint8_t)x;
}

/* Smooth deterministic color-bar + gradient YUV test pattern (high spatial variety, low aliasing) */
static void GenerateTestYuvPattern(
    uint32_t W, uint32_t H, BOOL Is10Bit, BOOL IsFullRange,
    uint16_t *OutY, uint16_t *OutU, uint16_t *OutV)
{
    uint32_t cw = W / 2u;
    uint32_t ch = H / 2u;
    double yMin = Is10Bit ? (IsFullRange ? 0.0 : 64.0)   : (IsFullRange ? 0.0 : 16.0);
    double yMax = Is10Bit ? (IsFullRange ? 1023.0 : 940.0) : (IsFullRange ? 255.0 : 235.0);
    double cMin = Is10Bit ? (IsFullRange ? 0.0 : 64.0)   : (IsFullRange ? 0.0 : 16.0);
    double cMax = Is10Bit ? (IsFullRange ? 1023.0 : 960.0) : (IsFullRange ? 255.0 : 240.0);

    for (uint32_t y = 0; y < H; ++y) {
        double fy = (double)y / (double)(H > 1 ? H - 1 : 1);
        for (uint32_t x = 0; x < W; ++x) {
            double fx = (double)x / (double)(W > 1 ? W - 1 : 1);
            double wave = 0.5 + 0.35 * sin(fx * 6.2831853 * 2.0) * cos(fy * 6.2831853 * 1.5);
            double lum = 0.15 + 0.70 * (0.6 * fx + 0.4 * wave);
            double v = yMin + Clamp01(lum) * (yMax - yMin);
            OutY[y * W + x] = (uint16_t)floor(v + 0.5);
        }
    }

    for (uint32_t cy = 0; cy < ch; ++cy) {
        double fy = (double)cy / (double)(ch > 1 ? ch - 1 : 1);
        for (uint32_t cx = 0; cx < cw; ++cx) {
            double fx = (double)cx / (double)(cw > 1 ? cw - 1 : 1);
            double uNorm = 0.25 + 0.50 * fx;
            double vNorm = 0.25 + 0.50 * fy;
            OutU[cy * cw + cx] = (uint16_t)floor(cMin + Clamp01(uNorm) * (cMax - cMin) + 0.5);
            OutV[cy * cw + cx] = (uint16_t)floor(cMin + Clamp01(vNorm) * (cMax - cMin) + 0.5);
        }
    }
}

static void YuvToRgbRef(
    double Y, double Cb, double Cr,
    int Matrix, /* 0=601, 1=709, 2=2020 */
    BOOL Is10Bit, BOOL IsFullRange,
    double *OutR, double *OutG, double *OutB)
{
    double kr = (Matrix == 0) ? 0.2990 : ((Matrix == 2) ? 0.2627 : 0.2126);
    double kb = (Matrix == 0) ? 0.1140 : ((Matrix == 2) ? 0.0593 : 0.0722);
    double kg = 1.0 - kr - kb;

    double yp, cbp, crp;
    if (Is10Bit) {
        if (IsFullRange) {
            yp  = Y;
            cbp = Cb - 512.0 / 1023.0;
            crp = Cr - 512.0 / 1023.0;
        } else {
            yp  = (Y  - 64.0 / 1023.0) * (1023.0 / 876.0);
            cbp = (Cb - 512.0 / 1023.0) * (1023.0 / 896.0);
            crp = (Cr - 512.0 / 1023.0) * (1023.0 / 896.0);
        }
    } else {
        if (IsFullRange) {
            yp  = Y;
            cbp = Cb - 128.0 / 255.0;
            crp = Cr - 128.0 / 255.0;
        } else {
            yp  = (Y  - 16.0 / 255.0) * (255.0 / 219.0);
            cbp = (Cb - 128.0 / 255.0) * (255.0 / 224.0);
            crp = (Cr - 128.0 / 255.0) * (255.0 / 224.0);
        }
    }

    *OutR = Clamp01(yp + 2.0 * (1.0 - kr) * crp);
    *OutG = Clamp01(yp - (2.0 * kb * (1.0 - kb) / kg) * cbp - (2.0 * kr * (1.0 - kr) / kg) * crp);
    *OutB = Clamp01(yp + 2.0 * (1.0 - kb) * cbp);
}

static void RgbToYuvRef(
    double R, double G, double B,
    int Matrix, BOOL Is10Bit, BOOL IsFullRange,
    double *OutY, double *OutCb, double *OutCr)
{
    double kr = (Matrix == 0) ? 0.2990 : ((Matrix == 2) ? 0.2627 : 0.2126);
    double kb = (Matrix == 0) ? 0.1140 : ((Matrix == 2) ? 0.0593 : 0.0722);
    double kg = 1.0 - kr - kb;

    double yp  = kr * R + kg * G + kb * B;
    double cbp = (B - yp) / (2.0 * (1.0 - kb));
    double crp = (R - yp) / (2.0 * (1.0 - kr));

    if (Is10Bit) {
        if (IsFullRange) {
            *OutY  = Clamp01(yp);
            *OutCb = Clamp01(cbp + 512.0 / 1023.0);
            *OutCr = Clamp01(crp + 512.0 / 1023.0);
        } else {
            *OutY  = Clamp01(yp  * (876.0 / 1023.0) + 64.0 / 1023.0);
            *OutCb = Clamp01(cbp * (896.0 / 1023.0) + 512.0 / 1023.0);
            *OutCr = Clamp01(crp * (896.0 / 1023.0) + 512.0 / 1023.0);
        }
    } else {
        if (IsFullRange) {
            *OutY  = Clamp01(yp);
            *OutCb = Clamp01(cbp + 128.0 / 255.0);
            *OutCr = Clamp01(crp + 128.0 / 255.0);
        } else {
            *OutY  = Clamp01(yp  * (219.0 / 255.0) + 16.0 / 255.0);
            *OutCb = Clamp01(cbp * (224.0 / 255.0) + 128.0 / 255.0);
            *OutCr = Clamp01(crp * (224.0 / 255.0) + 128.0 / 255.0);
        }
    }
}

/* Compute exact PSNR (dB) and 8x8-block SSIM on normalized [0, 255] RGB buffers (3 bytes/px) */
static void ComputePsnrAndSsimRgb(
    const uint8_t *RefRgb, const uint8_t *ActRgb, uint32_t W, uint32_t H,
    double *OutPsnr, double *OutSsim)
{
    double mseSum = 0.0;
    uint64_t nSamples = (uint64_t)W * (uint64_t)H * 3ull;
    for (uint64_t i = 0; i < nSamples; ++i) {
        double d = (double)RefRgb[i] - (double)ActRgb[i];
        mseSum += d * d;
    }
    double mse = mseSum / (double)nSamples;
    *OutPsnr = (mse <= 1e-12) ? 99.99 : (10.0 * log10((255.0 * 255.0) / mse));

    const double C1 = (0.01 * 255.0) * (0.01 * 255.0);
    const double C2 = (0.03 * 255.0) * (0.03 * 255.0);
    double ssimSum = 0.0;
    uint64_t blocks = 0;

    for (uint32_t by = 0; by + 8u <= H; by += 8u) {
        for (uint32_t bx = 0; bx + 8u <= W; bx += 8u) {
            for (int c = 0; c < 3; ++c) {
                double mx = 0.0, my = 0.0;
                for (uint32_t y = 0; y < 8u; ++y) {
                    for (uint32_t x = 0; x < 8u; ++x) {
                        size_t idx = ((size_t)(by + y) * W + (bx + x)) * 3u + (size_t)c;
                        mx += (double)RefRgb[idx];
                        my += (double)ActRgb[idx];
                    }
                }
                mx /= 64.0;
                my /= 64.0;
                double vx = 0.0, vy = 0.0, vxy = 0.0;
                for (uint32_t y = 0; y < 8u; ++y) {
                    for (uint32_t x = 0; x < 8u; ++x) {
                        size_t idx = ((size_t)(by + y) * W + (bx + x)) * 3u + (size_t)c;
                        double dx = (double)RefRgb[idx] - mx;
                        double dy = (double)ActRgb[idx] - my;
                        vx  += dx * dx;
                        vy  += dy * dy;
                        vxy += dx * dy;
                    }
                }
                vx  /= 63.0;
                vy  /= 63.0;
                vxy /= 63.0;
                double num = (2.0 * mx * my + C1) * (2.0 * vxy + C2);
                double den = (mx * mx + my * my + C1) * (vx + vy + C2);
                ssimSum += (den > 0.0) ? (num / den) : 1.0;
                blocks++;
            }
        }
    }
    *OutSsim = (blocks > 0) ? (ssimSum / (double)blocks) : 1.0;
}

static double BilinearSamplePlane(
    const uint16_t *Plane, uint32_t W, uint32_t H,
    double sx, double sy, double minX, double minY, double maxX, double maxY, double invMaxVal)
{
    if (sx < minX) sx = minX;
    if (sx > maxX) sx = maxX;
    if (sy < minY) sy = minY;
    if (sy > maxY) sy = maxY;
    uint32_t x0 = (uint32_t)floor(sx);
    uint32_t y0 = (uint32_t)floor(sy);
    uint32_t x1 = (x0 + 1u <= (uint32_t)maxX) ? (x0 + 1u) : (uint32_t)maxX;
    uint32_t y1 = (y0 + 1u <= (uint32_t)maxY) ? (y0 + 1u) : (uint32_t)maxY;
    if (x1 >= W) x1 = W - 1u;
    if (y1 >= H) y1 = H - 1u;
    double fx = sx - floor(sx);
    double fy = sy - floor(sy);
    double v00 = (double)Plane[y0 * W + x0] * invMaxVal;
    double v10 = (double)Plane[y0 * W + x1] * invMaxVal;
    double v01 = (double)Plane[y1 * W + x0] * invMaxVal;
    double v11 = (double)Plane[y1 * W + x1] * invMaxVal;
    double top = v00 + (v10 - v00) * fx;
    double bot = v01 + (v11 - v01) * fx;
    return top + (bot - top) * fy;
}

/* Pack Y/U/V into Linear NV12 or P010, or SAND128 8-bit (sand8), or P030 SAND128 (sand30) */
static HRESULT UploadYuvToTexture(
    ID3D11Device *Dev, ID3D11DeviceContext *Ctx,
    ID3D11Texture2D *DstTex, DXGI_FORMAT Fmt,
    uint32_t W, uint32_t H,
    const uint16_t *Y, const uint16_t *U, const uint16_t *V,
    BOOL AsSand128, BOOL AsP030,
    VC7_VP_STREAM_EXT_SAND128 *OutSandExt)
{
    D3D11_TEXTURE2D_DESC sd;
    memset(&sd, 0, sizeof(sd));
    sd.Width            = W;
    sd.Height           = H;
    sd.MipLevels        = 1;
    sd.ArraySize        = 1;
    sd.Format           = Fmt;
    sd.SampleDesc.Count = 1;
    sd.Usage            = D3D11_USAGE_STAGING;
    sd.CPUAccessFlags   = D3D11_CPU_ACCESS_WRITE;

    ID3D11Texture2D *stg = NULL;
    HRESULT hr = ID3D11Device_CreateTexture2D(Dev, &sd, NULL, &stg);
    if (FAILED(hr)) return hr;

    D3D11_MAPPED_SUBRESOURCE map;
    hr = ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)stg, 0, D3D11_MAP_WRITE, 0, &map);
    if (FAILED(hr)) {
        ID3D11Texture2D_Release(stg);
        return hr;
    }

    uint32_t cw = W / 2u;
    uint32_t ch = H / 2u;
    uint8_t *base = (uint8_t *)map.pData;

    if (!AsSand128) {
        if (Fmt == DXGI_FORMAT_NV12) {
            for (uint32_t y = 0; y < H; ++y) {
                uint8_t *row = base + (size_t)y * map.RowPitch;
                for (uint32_t x = 0; x < W; ++x) row[x] = (uint8_t)(Y[y * W + x] & 0xFFu);
            }
            for (uint32_t cy = 0; cy < ch; ++cy) {
                uint8_t *row = base + (size_t)(H + cy) * map.RowPitch;
                for (uint32_t cx = 0; cx < cw; ++cx) {
                    row[cx * 2u + 0u] = (uint8_t)(U[cy * cw + cx] & 0xFFu);
                    row[cx * 2u + 1u] = (uint8_t)(V[cy * cw + cx] & 0xFFu);
                }
            }
        } else {
            for (uint32_t y = 0; y < H; ++y) {
                uint16_t *row = (uint16_t *)(base + (size_t)y * map.RowPitch);
                for (uint32_t x = 0; x < W; ++x) row[x] = (uint16_t)((Y[y * W + x] & 0x3FFu) << 6);
            }
            for (uint32_t cy = 0; cy < ch; ++cy) {
                uint16_t *row = (uint16_t *)(base + (size_t)(H + cy) * map.RowPitch);
                for (uint32_t cx = 0; cx < cw; ++cx) {
                    row[cx * 2u + 0u] = (uint16_t)((U[cy * cw + cx] & 0x3FFu) << 6);
                    row[cx * 2u + 1u] = (uint16_t)((V[cy * cw + cx] & 0x3FFu) << 6);
                }
            }
        }
    } else if (!AsP030) {
        /* 8-bit Broadcom SAND128 (sand8) */
        uint32_t numCols = (W + 127u) / 128u;
        uint32_t yStrideRows = H;
        uint32_t uvStrideRows = ch;
        uint32_t uvBase = numCols * yStrideRows * 128u;
        memset(base, 0, (size_t)map.RowPitch * (H + ch));
        for (uint32_t y = 0; y < H; ++y) {
            for (uint32_t x = 0; x < W; ++x) {
                uint32_t off = (((x >> 7) * yStrideRows + y) << 7) + (x & 127u);
                base[off] = (uint8_t)(Y[y * W + x] & 0xFFu);
            }
        }
        for (uint32_t cy = 0; cy < ch; ++cy) {
            for (uint32_t cx = 0; cx < cw; ++cx) {
                uint32_t off = uvBase + (((cx >> 6) * uvStrideRows + cy) << 7) + ((cx & 63u) << 1);
                base[off + 0u] = (uint8_t)(U[cy * cw + cx] & 0xFFu);
                base[off + 1u] = (uint8_t)(V[cy * cw + cx] & 0xFFu);
            }
        }
        if (OutSandExt) {
            OutSandExt->TilingMode        = VC7_TILING_SAND128;
            OutSandExt->IsP030            = 0u;
            OutSandExt->YColStrideRows    = yStrideRows;
            OutSandExt->UVColStrideRows   = uvStrideRows;
            OutSandExt->Plane1OffsetBytes = uvBase;
        }
    } else {
        /* 10-bit P030 Broadcom SAND128 (sand30: 3x 10-bit samples packed in bits [29:0] of u32) */
        uint32_t numCols = (W + 95u) / 96u;
        uint32_t yStrideRows = H;
        uint32_t uvStrideRows = ch;
        uint32_t uvBase = numCols * yStrideRows * 128u;
        memset(base, 0, (size_t)map.RowPitch * (H + ch));
        for (uint32_t y = 0; y < H; ++y) {
            for (uint32_t x = 0; x < W; ++x) {
                uint32_t col = x / 96u;
                uint32_t s = x - col * 96u;
                uint32_t widx = s / 3u;
                uint32_t comp = s - widx * 3u;
                uint32_t off = ((col * yStrideRows + y) << 7) + (widx << 2);
                uint32_t *wp = (uint32_t *)(base + off);
                *wp |= ((uint32_t)(Y[y * W + x] & 0x3FFu)) << (comp * 10u);
            }
        }
        for (uint32_t cy = 0; cy < ch; ++cy) {
            for (uint32_t cx = 0; cx < cw; ++cx) {
                uint32_t col = cx / 48u;
                uint32_t su = (cx - col * 48u) * 2u;
                uint32_t sv = su + 1u;
                uint32_t wu = su / 3u, cu = su - wu * 3u;
                uint32_t wv = sv / 3u, cv = sv - wv * 3u;
                uint32_t rowBase = uvBase + ((col * uvStrideRows + cy) << 7);
                uint32_t *wpU = (uint32_t *)(base + rowBase + (wu << 2));
                uint32_t *wpV = (uint32_t *)(base + rowBase + (wv << 2));
                *wpU |= ((uint32_t)(U[cy * cw + cx] & 0x3FFu)) << (cu * 10u);
                *wpV |= ((uint32_t)(V[cy * cw + cx] & 0x3FFu)) << (cv * 10u);
            }
        }
        if (OutSandExt) {
            OutSandExt->TilingMode        = VC7_TILING_SAND128;
            OutSandExt->IsP030            = 1u;
            OutSandExt->YColStrideRows    = yStrideRows;
            OutSandExt->UVColStrideRows   = uvStrideRows;
            OutSandExt->Plane1OffsetBytes = uvBase;
        }
    }

    ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)stg, 0);
    ID3D11DeviceContext_CopyResource(Ctx, (ID3D11Resource *)DstTex, (ID3D11Resource *)stg);
    ID3D11Texture2D_Release(stg);
    return S_OK;
}

static HRESULT ReadbackRgb8FromTexture(
    ID3D11Device *Dev, ID3D11DeviceContext *Ctx,
    ID3D11Texture2D *SrcTex, DXGI_FORMAT Fmt, uint32_t W, uint32_t H,
    uint8_t *OutRgb)
{
    D3D11_TEXTURE2D_DESC sd;
    memset(&sd, 0, sizeof(sd));
    sd.Width            = W;
    sd.Height           = H;
    sd.MipLevels        = 1;
    sd.ArraySize        = 1;
    sd.Format           = Fmt;
    sd.SampleDesc.Count = 1;
    sd.Usage            = D3D11_USAGE_STAGING;
    sd.CPUAccessFlags   = D3D11_CPU_ACCESS_READ;

    ID3D11Texture2D *stg = NULL;
    HRESULT hr = ID3D11Device_CreateTexture2D(Dev, &sd, NULL, &stg);
    if (FAILED(hr)) return hr;

    ID3D11DeviceContext_CopyResource(Ctx, (ID3D11Resource *)stg, (ID3D11Resource *)SrcTex);

    D3D11_MAPPED_SUBRESOURCE map;
    hr = ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)stg, 0, D3D11_MAP_READ, 0, &map);
    if (FAILED(hr)) {
        ID3D11Texture2D_Release(stg);
        return hr;
    }

    const uint8_t *base = (const uint8_t *)map.pData;
    for (uint32_t y = 0; y < H; ++y) {
        const uint8_t *row = base + (size_t)y * map.RowPitch;
        for (uint32_t x = 0; x < W; ++x) {
            uint8_t *dst = OutRgb + ((size_t)y * W + x) * 3u;
            if (Fmt == DXGI_FORMAT_B8G8R8A8_UNORM || Fmt == DXGI_FORMAT_B8G8R8X8_UNORM) {
                dst[0] = row[x * 4u + 2u];
                dst[1] = row[x * 4u + 1u];
                dst[2] = row[x * 4u + 0u];
            } else if (Fmt == DXGI_FORMAT_R8G8B8A8_UNORM) {
                dst[0] = row[x * 4u + 0u];
                dst[1] = row[x * 4u + 1u];
                dst[2] = row[x * 4u + 2u];
            } else if (Fmt == DXGI_FORMAT_R10G10B10A2_UNORM) {
                uint32_t w = ((const uint32_t *)row)[x];
                dst[0] = ToU8((double)(w & 0x3FFu) / 1023.0);
                dst[1] = ToU8((double)((w >> 10) & 0x3FFu) / 1023.0);
                dst[2] = ToU8((double)((w >> 20) & 0x3FFu) / 1023.0);
            }
        }
    }

    ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)stg, 0);
    ID3D11Texture2D_Release(stg);
    return S_OK;
}

static void RunYuvToRgbVpCase(
    const char *CaseName,
    ID3D11Device *Dev, ID3D11DeviceContext *Ctx,
    ID3D11VideoDevice *VDev, ID3D11VideoContext *VCtx, ID3D11VideoContext1 *VCtx1,
    DXGI_FORMAT SrcFmt, DXGI_FORMAT DstFmt,
    uint32_t SrcW, uint32_t SrcH, uint32_t DstW, uint32_t DstH,
    int Matrix, BOOL IsFullRange,
    BOOL AsSand128, BOOL AsP030,
    const RECT *pSrcRect, const RECT *pDstRect, const RECT *pTargetRect,
    const D3D11_VIDEO_COLOR_RGBA *pBgColor,
    D3D11_VIDEO_PROCESSOR_ROTATION Rot, BOOL FlipH, BOOL FlipV,
    BOOL WithAlphaSubstream)
{
    BOOL is10Bit = (SrcFmt == DXGI_FORMAT_P010 || AsP030);
    uint16_t *yBuf = (uint16_t *)malloc((size_t)SrcW * SrcH * sizeof(uint16_t));
    uint16_t *uBuf = (uint16_t *)malloc((size_t)(SrcW / 2u) * (SrcH / 2u) * sizeof(uint16_t));
    uint16_t *vBuf = (uint16_t *)malloc((size_t)(SrcW / 2u) * (SrcH / 2u) * sizeof(uint16_t));
    uint8_t *refRgb = (uint8_t *)malloc((size_t)DstW * DstH * 3u);
    uint8_t *actRgb = (uint8_t *)malloc((size_t)DstW * DstH * 3u);
    if (!yBuf || !uBuf || !vBuf || !refRgb || !actRgb) {
        RecordResult(CaseName, FALSE, "malloc failed");
        free(yBuf); free(uBuf); free(vBuf); free(refRgb); free(actRgb);
        return;
    }

    GenerateTestYuvPattern(SrcW, SrcH, is10Bit, IsFullRange, yBuf, uBuf, vBuf);

    D3D11_TEXTURE2D_DESC td;
    memset(&td, 0, sizeof(td));
    td.Width = SrcW; td.Height = SrcH; td.MipLevels = 1; td.ArraySize = 1;
    td.Format = SrcFmt; td.SampleDesc.Count = 1;
    td.Usage = D3D11_USAGE_DEFAULT;
    /* D3D11 runtime requires BindFlags == 0 or RENDER_TARGET/DECODER/VIDEO_ENCODER/UNORDERED_ACCESS for VPIV */
    td.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;

    ID3D11Texture2D *srcTex = NULL, *dstTex = NULL, *subTex = NULL;
    HRESULT hr = ID3D11Device_CreateTexture2D(Dev, &td, NULL, &srcTex);
    if (FAILED(hr)) {
        char msg[96]; sprintf(msg, "CreateTexture2D(src) hr=0x%08X", (unsigned)hr);
        RecordResult(CaseName, FALSE, msg);
        goto cleanup;
    }

    td.Width = DstW; td.Height = DstH; td.Format = DstFmt;
    td.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;
    hr = ID3D11Device_CreateTexture2D(Dev, &td, NULL, &dstTex);
    if (FAILED(hr)) {
        char msg[96]; sprintf(msg, "CreateTexture2D(dst) hr=0x%08X", (unsigned)hr);
        RecordResult(CaseName, FALSE, msg);
        goto cleanup;
    }

    VC7_VP_STREAM_EXT_SAND128 sandExt;
    memset(&sandExt, 0, sizeof(sandExt));
    hr = UploadYuvToTexture(Dev, Ctx, srcTex, SrcFmt, SrcW, SrcH, yBuf, uBuf, vBuf, AsSand128, AsP030, &sandExt);
    if (FAILED(hr)) {
        char msg[96]; sprintf(msg, "UploadYuv hr=0x%08X", (unsigned)hr);
        RecordResult(CaseName, FALSE, msg);
        goto cleanup;
    }

    /* Optional RGBA alpha substream (128x128 smooth alpha box) */
    uint8_t *subRgba = NULL;
    const uint32_t subW = 128u, subH = 128u;
    const uint32_t subDx0 = DstW / 4u, subDy0 = DstH / 4u;
    if (WithAlphaSubstream) {
        subRgba = (uint8_t *)malloc((size_t)subW * subH * 4u);
        for (uint32_t y = 0; y < subH; ++y) {
            for (uint32_t x = 0; x < subW; ++x) {
                uint8_t *p = subRgba + ((size_t)y * subW + x) * 4u;
                p[0] = (uint8_t)((x * 255u) / (subW - 1u));
                p[1] = 220u;
                p[2] = (uint8_t)((y * 255u) / (subH - 1u));
                p[3] = (uint8_t)(40u + ((x + y) * 180u) / (subW + subH - 2u));
            }
        }
        D3D11_TEXTURE2D_DESC subd;
        memset(&subd, 0, sizeof(subd));
        subd.Width = subW; subd.Height = subH; subd.MipLevels = 1; subd.ArraySize = 1;
        subd.Format = DXGI_FORMAT_R8G8B8A8_UNORM; subd.SampleDesc.Count = 1;
        subd.Usage = D3D11_USAGE_DEFAULT; subd.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;
        D3D11_SUBRESOURCE_DATA initD;
        initD.pSysMem = subRgba; initD.SysMemPitch = subW * 4u; initD.SysMemSlicePitch = 0;
        hr = ID3D11Device_CreateTexture2D(Dev, &subd, &initD, &subTex);
        if (FAILED(hr)) {
            free(subRgba);
            RecordResult(CaseName, FALSE, "CreateTexture2D(substream) failed");
            goto cleanup;
        }
    }

    D3D11_VIDEO_PROCESSOR_CONTENT_DESC cdesc;
    memset(&cdesc, 0, sizeof(cdesc));
    cdesc.InputFrameFormat = D3D11_VIDEO_FRAME_FORMAT_PROGRESSIVE;
    cdesc.InputWidth  = SrcW; cdesc.InputHeight  = SrcH;
    cdesc.OutputWidth = DstW; cdesc.OutputHeight = DstH;
    cdesc.Usage       = D3D11_VIDEO_USAGE_PLAYBACK_NORMAL;

    ID3D11VideoProcessorEnumerator *vpEnum = NULL;
    ID3D11VideoProcessor *vp = NULL;
    ID3D11VideoProcessorInputView *vpiv0 = NULL, *vpiv1 = NULL;
    ID3D11VideoProcessorOutputView *vpov = NULL;

    hr = ID3D11VideoDevice_CreateVideoProcessorEnumerator(VDev, &cdesc, &vpEnum);
    if (SUCCEEDED(hr)) hr = ID3D11VideoDevice_CreateVideoProcessor(VDev, vpEnum, 0, &vp);
    if (SUCCEEDED(hr)) {
        D3D11_VIDEO_PROCESSOR_INPUT_VIEW_DESC ivd;
        memset(&ivd, 0, sizeof(ivd));
        ivd.ViewDimension = D3D11_VPIV_DIMENSION_TEXTURE2D;
        hr = ID3D11VideoDevice_CreateVideoProcessorInputView(VDev, (ID3D11Resource *)srcTex, vpEnum, &ivd, &vpiv0);
    }
    if (SUCCEEDED(hr) && WithAlphaSubstream) {
        D3D11_VIDEO_PROCESSOR_INPUT_VIEW_DESC ivd;
        memset(&ivd, 0, sizeof(ivd));
        ivd.ViewDimension = D3D11_VPIV_DIMENSION_TEXTURE2D;
        hr = ID3D11VideoDevice_CreateVideoProcessorInputView(VDev, (ID3D11Resource *)subTex, vpEnum, &ivd, &vpiv1);
    }
    if (SUCCEEDED(hr)) {
        D3D11_VIDEO_PROCESSOR_OUTPUT_VIEW_DESC ovd;
        memset(&ovd, 0, sizeof(ovd));
        ovd.ViewDimension = D3D11_VPOV_DIMENSION_TEXTURE2D;
        hr = ID3D11VideoDevice_CreateVideoProcessorOutputView(VDev, (ID3D11Resource *)dstTex, vpEnum, &ovd, &vpov);
    }
    if (FAILED(hr)) {
        char msg[96]; sprintf(msg, "VP object creation failed hr=0x%08X", (unsigned)hr);
        RecordResult(CaseName, FALSE, msg);
        if (vpov) ID3D11VideoProcessorOutputView_Release(vpov);
        if (vpiv1) ID3D11VideoProcessorInputView_Release(vpiv1);
        if (vpiv0) ID3D11VideoProcessorInputView_Release(vpiv0);
        if (vp) ID3D11VideoProcessor_Release(vp);
        if (vpEnum) ID3D11VideoProcessorEnumerator_Release(vpEnum);
        free(subRgba);
        goto cleanup;
    }

    /* Configure color spaces via WDDM 2.0 VideoContext1 */
    DXGI_COLOR_SPACE_TYPE dxgiSrcCs = DXGI_COLOR_SPACE_YCBCR_STUDIO_G22_LEFT_P709;
    if (Matrix == 0) dxgiSrcCs = IsFullRange ? DXGI_COLOR_SPACE_YCBCR_FULL_G22_LEFT_P601  : DXGI_COLOR_SPACE_YCBCR_STUDIO_G22_LEFT_P601;
    if (Matrix == 1) dxgiSrcCs = IsFullRange ? DXGI_COLOR_SPACE_YCBCR_FULL_G22_LEFT_P709  : DXGI_COLOR_SPACE_YCBCR_STUDIO_G22_LEFT_P709;
    if (Matrix == 2) dxgiSrcCs = IsFullRange ? DXGI_COLOR_SPACE_YCBCR_FULL_G22_LEFT_P2020 : DXGI_COLOR_SPACE_YCBCR_STUDIO_G22_LEFT_P2020;

    ID3D11VideoContext1_VideoProcessorSetStreamColorSpace1(VCtx1, vp, 0, dxgiSrcCs);
    ID3D11VideoContext1_VideoProcessorSetOutputColorSpace1(VCtx1, vp, DXGI_COLOR_SPACE_RGB_FULL_G22_NONE_P709);

    if (AsSand128) {
        hr = ID3D11VideoContext_VideoProcessorSetStreamExtension(
            VCtx, vp, 0, &VC7_VP_STREAM_EXT_SAND128_GUID, sizeof(sandExt), &sandExt);
        if (FAILED(hr)) {
            RecordResult(CaseName, FALSE, "SetStreamExtension(SAND128) failed");
            goto cleanup_vp;
        }
    }

    if (pBgColor) {
        D3D11_VIDEO_COLOR vc;
        memset(&vc, 0, sizeof(vc));
        vc.RGBA = *pBgColor;
        ID3D11VideoContext_VideoProcessorSetOutputBackgroundColor(VCtx, vp, FALSE, &vc);
    }
    if (pTargetRect) {
        ID3D11VideoContext_VideoProcessorSetOutputTargetRect(VCtx, vp, TRUE, pTargetRect);
    }
    if (pSrcRect) {
        ID3D11VideoContext_VideoProcessorSetStreamSourceRect(VCtx, vp, 0, TRUE, pSrcRect);
    }
    if (pDstRect) {
        ID3D11VideoContext_VideoProcessorSetStreamDestRect(VCtx, vp, 0, TRUE, pDstRect);
    }
    if (Rot != D3D11_VIDEO_PROCESSOR_ROTATION_IDENTITY) {
        ID3D11VideoContext_VideoProcessorSetStreamRotation(VCtx, vp, 0, TRUE, Rot);
    }
    if (FlipH || FlipV) {
        ID3D11VideoContext1_VideoProcessorSetStreamMirror(VCtx1, vp, 0, TRUE, FlipH, FlipV);
    }

    D3D11_VIDEO_PROCESSOR_STREAM streams[2];
    memset(streams, 0, sizeof(streams));
    streams[0].Enable = TRUE;
    streams[0].pInputSurface = vpiv0;
    UINT streamCount = 1u;

    const float subPlanarAlpha = 0.75f;
    if (WithAlphaSubstream) {
        RECT subDst = { (LONG)subDx0, (LONG)subDy0, (LONG)(subDx0 + subW), (LONG)(subDy0 + subH) };
        ID3D11VideoContext1_VideoProcessorSetStreamColorSpace1(VCtx1, vp, 1, DXGI_COLOR_SPACE_RGB_FULL_G22_NONE_P709);
        ID3D11VideoContext_VideoProcessorSetStreamDestRect(VCtx, vp, 1, TRUE, &subDst);
        ID3D11VideoContext_VideoProcessorSetStreamAlpha(VCtx, vp, 1, TRUE, subPlanarAlpha);
        streams[1].Enable = TRUE;
        streams[1].pInputSurface = vpiv1;
        streamCount = 2u;
    }

    /* Pre-clear dst to known sentinel if TargetRect is a sub-rect */
    if (pTargetRect) {
        ID3D11RenderTargetView *rtv = NULL;
        if (SUCCEEDED(ID3D11Device_CreateRenderTargetView(Dev, (ID3D11Resource *)dstTex, NULL, &rtv))) {
            float sentinel[4] = { 0.1f, 0.2f, 0.3f, 1.0f };
            ID3D11DeviceContext_ClearRenderTargetView(Ctx, rtv, sentinel);
            ID3D11RenderTargetView_Release(rtv);
        }
    }

    hr = ID3D11VideoContext_VideoProcessorBlt(VCtx, vp, vpov, 0, streamCount, streams);
    if (FAILED(hr)) {
        char msg[96]; sprintf(msg, "VideoProcessorBlt failed hr=0x%08X", (unsigned)hr);
        RecordResult(CaseName, FALSE, msg);
        goto cleanup_vp;
    }

    hr = ReadbackRgb8FromTexture(Dev, Ctx, dstTex, DstFmt, DstW, DstH, actRgb);
    if (FAILED(hr)) {
        RecordResult(CaseName, FALSE, "Readback failed");
        goto cleanup_vp;
    }

    /* Build exact CPU reference image */
    {
        double bgR = pBgColor ? pBgColor->R : 0.0;
        double bgG = pBgColor ? pBgColor->G : 0.0;
        double bgB = pBgColor ? pBgColor->B : 0.0;
        RECT tr = pTargetRect ? *pTargetRect : (RECT){ 0, 0, (LONG)DstW, (LONG)DstH };
        RECT dr = pDstRect    ? *pDstRect    : (RECT){ 0, 0, (LONG)DstW, (LONG)DstH };
        RECT sr = pSrcRect    ? *pSrcRect    : (RECT){ 0, 0, (LONG)SrcW, (LONG)SrcH };
        double invMax = is10Bit ? (1.0 / 1023.0) : (1.0 / 255.0);
        double sw = (double)(sr.right - sr.left);
        double sh = (double)(sr.bottom - sr.top);
        double dw = (double)(dr.right - dr.left);
        double dh = (double)(dr.bottom - dr.top);

        for (uint32_t y = 0; y < DstH; ++y) {
            for (uint32_t x = 0; x < DstW; ++x) {
                double r, g, b;
                BOOL inTr = ((LONG)x >= tr.left && (LONG)x < tr.right && (LONG)y >= tr.top && (LONG)y < tr.bottom);
                if (!inTr) {
                    r = 0.1; g = 0.2; b = 0.3;
                } else if ((LONG)x >= dr.left && (LONG)x < dr.right && (LONG)y >= dr.top && (LONG)y < dr.bottom) {
                    double nx = ((double)((LONG)x - dr.left) + 0.5) / dw;
                    double ny = ((double)((LONG)y - dr.top)  + 0.5) / dh;
                    double u = nx, v = ny;
                    if (Rot == D3D11_VIDEO_PROCESSOR_ROTATION_90)       { u = ny; v = 1.0 - nx; }
                    else if (Rot == D3D11_VIDEO_PROCESSOR_ROTATION_180) { u = 1.0 - nx; v = 1.0 - ny; }
                    else if (Rot == D3D11_VIDEO_PROCESSOR_ROTATION_270) { u = 1.0 - ny; v = nx; }
                    if (FlipH) u = 1.0 - u;
                    if (FlipV) v = 1.0 - v;

                    double lx = (double)sr.left + u * sw - 0.5;
                    double ly = (double)sr.top  + v * sh - 0.5;
                    double cx = ((double)sr.left + u * sw) * 0.5 - 0.5;
                    double cy = ((double)sr.top  + v * sh) * 0.5 - 0.5;

                    double Ys  = BilinearSamplePlane(yBuf, SrcW, SrcH, lx, ly,
                                                     (double)sr.left, (double)sr.top,
                                                     (double)(sr.right - 1), (double)(sr.bottom - 1), invMax);
                    double Us  = BilinearSamplePlane(uBuf, SrcW / 2u, SrcH / 2u, cx, cy,
                                                     floor((double)sr.left * 0.5), floor((double)sr.top * 0.5),
                                                     floor((double)(sr.right - 1) * 0.5), floor((double)(sr.bottom - 1) * 0.5), invMax);
                    double Vs  = BilinearSamplePlane(vBuf, SrcW / 2u, SrcH / 2u, cx, cy,
                                                     floor((double)sr.left * 0.5), floor((double)sr.top * 0.5),
                                                     floor((double)(sr.right - 1) * 0.5), floor((double)(sr.bottom - 1) * 0.5), invMax);
                    YuvToRgbRef(Ys, Us, Vs, Matrix, is10Bit, IsFullRange, &r, &g, &b);
                } else {
                    r = bgR; g = bgG; b = bgB;
                }

                if (WithAlphaSubstream && inTr &&
                    x >= subDx0 && x < subDx0 + subW && y >= subDy0 && y < subDy0 + subH) {
                    const uint8_t *sp = subRgba + ((size_t)(y - subDy0) * subW + (x - subDx0)) * 4u;
                    double sa = ((double)sp[3] / 255.0) * (double)subPlanarAlpha;
                    r = ((double)sp[0] / 255.0) * sa + r * (1.0 - sa);
                    g = ((double)sp[1] / 255.0) * sa + g * (1.0 - sa);
                    b = ((double)sp[2] / 255.0) * sa + b * (1.0 - sa);
                }

                uint8_t *p = refRgb + ((size_t)y * DstW + x) * 3u;
                p[0] = ToU8(r);
                p[1] = ToU8(g);
                p[2] = ToU8(b);
            }
        }
    }

    {
        double psnr = 0.0, ssim = 0.0;
        ComputePsnrAndSsimRgb(refRgb, actRgb, DstW, DstH, &psnr, &ssim);
        char detail[128];
        sprintf(detail, "PSNR=%.2f dB, SSIM=%.5f", psnr, ssim);
        RecordResult(CaseName, (psnr >= MIN_PSNR_DB && ssim >= MIN_SSIM), detail);
    }

cleanup_vp:
    if (vpov) ID3D11VideoProcessorOutputView_Release(vpov);
    if (vpiv1) ID3D11VideoProcessorInputView_Release(vpiv1);
    if (vpiv0) ID3D11VideoProcessorInputView_Release(vpiv0);
    if (vp) ID3D11VideoProcessor_Release(vp);
    if (vpEnum) ID3D11VideoProcessorEnumerator_Release(vpEnum);
    free(subRgba);
cleanup:
    if (subTex) ID3D11Texture2D_Release(subTex);
    if (dstTex) ID3D11Texture2D_Release(dstTex);
    if (srcTex) ID3D11Texture2D_Release(srcTex);
    free(yBuf); free(uBuf); free(vBuf); free(refRgb); free(actRgb);
}

static void RunSand30ToP010DetileCase(
    ID3D11Device *Dev, ID3D11DeviceContext *Ctx,
    ID3D11VideoDevice *VDev, ID3D11VideoContext *VCtx, ID3D11VideoContext1 *VCtx1)
{
    const char *name = "SAND128-P030 -> P010 Linear detile";
    const uint32_t W = 384u, H = 216u;
    uint16_t *yBuf = (uint16_t *)malloc((size_t)W * H * sizeof(uint16_t));
    uint16_t *uBuf = (uint16_t *)malloc((size_t)(W / 2u) * (H / 2u) * sizeof(uint16_t));
    uint16_t *vBuf = (uint16_t *)malloc((size_t)(W / 2u) * (H / 2u) * sizeof(uint16_t));
    GenerateTestYuvPattern(W, H, TRUE, FALSE, yBuf, uBuf, vBuf);

    D3D11_TEXTURE2D_DESC td;
    memset(&td, 0, sizeof(td));
    td.Width = W; td.Height = H; td.MipLevels = 1; td.ArraySize = 1;
    td.Format = DXGI_FORMAT_P010; td.SampleDesc.Count = 1;
    td.Usage = D3D11_USAGE_DEFAULT;
    td.BindFlags = D3D11_BIND_SHADER_RESOURCE | D3D11_BIND_RENDER_TARGET;

    ID3D11Texture2D *srcTex = NULL, *dstTex = NULL, *stgTex = NULL;
    HRESULT hr = ID3D11Device_CreateTexture2D(Dev, &td, NULL, &srcTex);
    if (SUCCEEDED(hr)) hr = ID3D11Device_CreateTexture2D(Dev, &td, NULL, &dstTex);
    td.Usage = D3D11_USAGE_STAGING; td.BindFlags = 0; td.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
    if (SUCCEEDED(hr)) hr = ID3D11Device_CreateTexture2D(Dev, &td, NULL, &stgTex);

    VC7_VP_STREAM_EXT_SAND128 sandExt;
    memset(&sandExt, 0, sizeof(sandExt));
    if (SUCCEEDED(hr)) hr = UploadYuvToTexture(Dev, Ctx, srcTex, DXGI_FORMAT_P010, W, H, yBuf, uBuf, vBuf, TRUE, TRUE, &sandExt);

    D3D11_VIDEO_PROCESSOR_CONTENT_DESC cdesc;
    memset(&cdesc, 0, sizeof(cdesc));
    cdesc.InputWidth = W; cdesc.InputHeight = H; cdesc.OutputWidth = W; cdesc.OutputHeight = H;
    ID3D11VideoProcessorEnumerator *vpEnum = NULL;
    ID3D11VideoProcessor *vp = NULL;
    ID3D11VideoProcessorInputView *vpiv = NULL;
    ID3D11VideoProcessorOutputView *vpov = NULL;

    if (SUCCEEDED(hr)) hr = ID3D11VideoDevice_CreateVideoProcessorEnumerator(VDev, &cdesc, &vpEnum);
    if (SUCCEEDED(hr)) hr = ID3D11VideoDevice_CreateVideoProcessor(VDev, vpEnum, 0, &vp);
    if (SUCCEEDED(hr)) {
        D3D11_VIDEO_PROCESSOR_INPUT_VIEW_DESC ivd = { 0, D3D11_VPIV_DIMENSION_TEXTURE2D, { 0 } };
        hr = ID3D11VideoDevice_CreateVideoProcessorInputView(VDev, (ID3D11Resource *)srcTex, vpEnum, &ivd, &vpiv);
    }
    if (SUCCEEDED(hr)) {
        D3D11_VIDEO_PROCESSOR_OUTPUT_VIEW_DESC ovd = { D3D11_VPOV_DIMENSION_TEXTURE2D, { 0 } };
        hr = ID3D11VideoDevice_CreateVideoProcessorOutputView(VDev, (ID3D11Resource *)dstTex, vpEnum, &ovd, &vpov);
    }
    if (SUCCEEDED(hr)) {
        ID3D11VideoContext1_VideoProcessorSetStreamColorSpace1(VCtx1, vp, 0, DXGI_COLOR_SPACE_YCBCR_STUDIO_G22_LEFT_P2020);
        ID3D11VideoContext1_VideoProcessorSetOutputColorSpace1(VCtx1, vp, DXGI_COLOR_SPACE_YCBCR_STUDIO_G22_LEFT_P2020);
        hr = ID3D11VideoContext_VideoProcessorSetStreamExtension(VCtx, vp, 0, &VC7_VP_STREAM_EXT_SAND128_GUID, sizeof(sandExt), &sandExt);
    }
    if (SUCCEEDED(hr)) {
        D3D11_VIDEO_PROCESSOR_STREAM st;
        memset(&st, 0, sizeof(st));
        st.Enable = TRUE; st.pInputSurface = vpiv;
        hr = ID3D11VideoContext_VideoProcessorBlt(VCtx, vp, vpov, 0, 1, &st);
    }

    if (SUCCEEDED(hr)) {
        ID3D11DeviceContext_CopyResource(Ctx, (ID3D11Resource *)stgTex, (ID3D11Resource *)dstTex);
        D3D11_MAPPED_SUBRESOURCE map;
        hr = ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)stgTex, 0, D3D11_MAP_READ, 0, &map);
        if (SUCCEEDED(hr)) {
            uint64_t mismatches = 0;
            uint32_t maxDiff = 0;
            const uint8_t *base = (const uint8_t *)map.pData;
            for (uint32_t y = 0; y < H; ++y) {
                const uint16_t *row = (const uint16_t *)(base + (size_t)y * map.RowPitch);
                for (uint32_t x = 0; x < W; ++x) {
                    uint32_t act = row[x] >> 6;
                    uint32_t exp = yBuf[y * W + x] & 0x3FFu;
                    uint32_t d = (act > exp) ? (act - exp) : (exp - act);
                    if (d > maxDiff) maxDiff = d;
                    if (d > 1u || (row[x] & 0x3Fu) != 0u) mismatches++;
                }
            }
            for (uint32_t cy = 0; cy < H / 2u; ++cy) {
                const uint16_t *row = (const uint16_t *)(base + (size_t)(H + cy) * map.RowPitch);
                for (uint32_t cx = 0; cx < W / 2u; ++cx) {
                    uint32_t au = row[cx * 2u + 0u] >> 6;
                    uint32_t av = row[cx * 2u + 1u] >> 6;
                    uint32_t eu = uBuf[cy * (W / 2u) + cx] & 0x3FFu;
                    uint32_t ev = vBuf[cy * (W / 2u) + cx] & 0x3FFu;
                    uint32_t du = (au > eu) ? (au - eu) : (eu - au);
                    uint32_t dv = (av > ev) ? (av - ev) : (ev - av);
                    if (du > maxDiff) maxDiff = du;
                    if (dv > maxDiff) maxDiff = dv;
                    if (du > 1u || dv > 1u || (row[cx * 2u] & 0x3Fu) != 0u || (row[cx * 2u + 1u] & 0x3Fu) != 0u) {
                        mismatches++;
                    }
                }
            }
            ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)stgTex, 0);
            char detail[128];
            sprintf(detail, "max10bDiff=%u, mismatches=%llu", maxDiff, (unsigned long long)mismatches);
            RecordResult(name, mismatches == 0ull, detail);
        } else {
            RecordResult(name, FALSE, "Map staging failed");
        }
    } else {
        char msg[96]; sprintf(msg, "hr=0x%08X", (unsigned)hr);
        RecordResult(name, FALSE, msg);
    }

    if (vpov) ID3D11VideoProcessorOutputView_Release(vpov);
    if (vpiv) ID3D11VideoProcessorInputView_Release(vpiv);
    if (vp) ID3D11VideoProcessor_Release(vp);
    if (vpEnum) ID3D11VideoProcessorEnumerator_Release(vpEnum);
    if (stgTex) ID3D11Texture2D_Release(stgTex);
    if (dstTex) ID3D11Texture2D_Release(dstTex);
    if (srcTex) ID3D11Texture2D_Release(srcTex);
    free(yBuf); free(uBuf); free(vBuf);
}

static void RunRgbToNv12Case(
    ID3D11Device *Dev, ID3D11DeviceContext *Ctx,
    ID3D11VideoDevice *VDev, ID3D11VideoContext *VCtx, ID3D11VideoContext1 *VCtx1)
{
    const char *name = "BGRA8 -> NV12 multi-plane VPOV (BT.709)";
    const uint32_t W = 320u, H = 180u;
    uint8_t *srcBgra = (uint8_t *)malloc((size_t)W * H * 4u);
    for (uint32_t y = 0; y < H; ++y) {
        for (uint32_t x = 0; x < W; ++x) {
            uint8_t *p = srcBgra + ((size_t)y * W + x) * 4u;
            p[2] = (uint8_t)((x * 255u) / (W - 1u));
            p[1] = (uint8_t)((y * 255u) / (H - 1u));
            p[0] = (uint8_t)(255u - ((x * 128u) / (W - 1u)));
            p[3] = 255u;
        }
    }

    D3D11_TEXTURE2D_DESC td;
    memset(&td, 0, sizeof(td));
    td.Width = W; td.Height = H; td.MipLevels = 1; td.ArraySize = 1;
    td.Format = DXGI_FORMAT_B8G8R8A8_UNORM; td.SampleDesc.Count = 1;
    td.Usage = D3D11_USAGE_DEFAULT; td.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;
    D3D11_SUBRESOURCE_DATA initD = { srcBgra, W * 4u, 0 };

    ID3D11Texture2D *srcTex = NULL, *dstTex = NULL, *stgTex = NULL;
    HRESULT hr = ID3D11Device_CreateTexture2D(Dev, &td, &initD, &srcTex);
    td.Format = DXGI_FORMAT_NV12;
    td.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;
    if (SUCCEEDED(hr)) hr = ID3D11Device_CreateTexture2D(Dev, &td, NULL, &dstTex);
    td.Usage = D3D11_USAGE_STAGING; td.BindFlags = 0; td.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
    if (SUCCEEDED(hr)) hr = ID3D11Device_CreateTexture2D(Dev, &td, NULL, &stgTex);

    D3D11_VIDEO_PROCESSOR_CONTENT_DESC cdesc;
    memset(&cdesc, 0, sizeof(cdesc));
    cdesc.InputWidth = W; cdesc.InputHeight = H; cdesc.OutputWidth = W; cdesc.OutputHeight = H;
    ID3D11VideoProcessorEnumerator *vpEnum = NULL;
    ID3D11VideoProcessor *vp = NULL;
    ID3D11VideoProcessorInputView *vpiv = NULL;
    ID3D11VideoProcessorOutputView *vpov = NULL;

    if (SUCCEEDED(hr)) hr = ID3D11VideoDevice_CreateVideoProcessorEnumerator(VDev, &cdesc, &vpEnum);
    if (SUCCEEDED(hr)) hr = ID3D11VideoDevice_CreateVideoProcessor(VDev, vpEnum, 0, &vp);
    if (SUCCEEDED(hr)) {
        D3D11_VIDEO_PROCESSOR_INPUT_VIEW_DESC ivd = { 0, D3D11_VPIV_DIMENSION_TEXTURE2D, { 0 } };
        hr = ID3D11VideoDevice_CreateVideoProcessorInputView(VDev, (ID3D11Resource *)srcTex, vpEnum, &ivd, &vpiv);
    }
    if (SUCCEEDED(hr)) {
        D3D11_VIDEO_PROCESSOR_OUTPUT_VIEW_DESC ovd = { D3D11_VPOV_DIMENSION_TEXTURE2D, { 0 } };
        hr = ID3D11VideoDevice_CreateVideoProcessorOutputView(VDev, (ID3D11Resource *)dstTex, vpEnum, &ovd, &vpov);
    }
    if (SUCCEEDED(hr)) {
        ID3D11VideoContext1_VideoProcessorSetStreamColorSpace1(VCtx1, vp, 0, DXGI_COLOR_SPACE_RGB_FULL_G22_NONE_P709);
        ID3D11VideoContext1_VideoProcessorSetOutputColorSpace1(VCtx1, vp, DXGI_COLOR_SPACE_YCBCR_STUDIO_G22_LEFT_P709);
        D3D11_VIDEO_PROCESSOR_STREAM st;
        memset(&st, 0, sizeof(st));
        st.Enable = TRUE; st.pInputSurface = vpiv;
        hr = ID3D11VideoContext_VideoProcessorBlt(VCtx, vp, vpov, 0, 1, &st);
    }

    if (SUCCEEDED(hr)) {
        ID3D11DeviceContext_CopyResource(Ctx, (ID3D11Resource *)stgTex, (ID3D11Resource *)dstTex);
        D3D11_MAPPED_SUBRESOURCE map;
        hr = ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)stgTex, 0, D3D11_MAP_READ, 0, &map);
        if (SUCCEEDED(hr)) {
            uint8_t *refYuv = (uint8_t *)malloc((size_t)W * H * 3u);
            uint8_t *actYuv = (uint8_t *)malloc((size_t)W * H * 3u);
            const uint8_t *base = (const uint8_t *)map.pData;
            for (uint32_t y = 0; y < H; ++y) {
                for (uint32_t x = 0; x < W; ++x) {
                    const uint8_t *sp = srcBgra + ((size_t)y * W + x) * 4u;
                    double ry, ru, rv;
                    RgbToYuvRef(sp[2] / 255.0, sp[1] / 255.0, sp[0] / 255.0, 1, FALSE, FALSE, &ry, &ru, &rv);
                    uint8_t *rp = refYuv + ((size_t)y * W + x) * 3u;
                    uint8_t *ap = actYuv + ((size_t)y * W + x) * 3u;
                    rp[0] = ToU8(ry); rp[1] = ToU8(ru); rp[2] = ToU8(rv);
                    ap[0] = base[(size_t)y * map.RowPitch + x];
                    ap[1] = base[(size_t)(H + y / 2u) * map.RowPitch + (x / 2u) * 2u + 0u];
                    ap[2] = base[(size_t)(H + y / 2u) * map.RowPitch + (x / 2u) * 2u + 1u];
                }
            }
            ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)stgTex, 0);
            double psnr = 0.0, ssim = 0.0;
            ComputePsnrAndSsimRgb(refYuv, actYuv, W, H, &psnr, &ssim);
            char detail[128];
            sprintf(detail, "PSNR=%.2f dB, SSIM=%.5f", psnr, ssim);
            RecordResult(name, (psnr >= MIN_PSNR_DB && ssim >= MIN_SSIM), detail);
            free(refYuv); free(actYuv);
        }
    } else {
        char msg[96]; sprintf(msg, "hr=0x%08X", (unsigned)hr);
        RecordResult(name, FALSE, msg);
    }

    if (vpov) ID3D11VideoProcessorOutputView_Release(vpov);
    if (vpiv) ID3D11VideoProcessorInputView_Release(vpiv);
    if (vp) ID3D11VideoProcessor_Release(vp);
    if (vpEnum) ID3D11VideoProcessorEnumerator_Release(vpEnum);
    if (stgTex) ID3D11Texture2D_Release(stgTex);
    if (dstTex) ID3D11Texture2D_Release(dstTex);
    if (srcTex) ID3D11Texture2D_Release(srcTex);
    free(srcBgra);
}

static void RunPlanarResourceAndViewTests(ID3D11Device *Dev, ID3D11DeviceContext *Ctx)
{
    DXGI_FORMAT fmts[2] = { DXGI_FORMAT_NV12, DXGI_FORMAT_P010 };
    const char *names[2] = { "NV12 multi-plane copy/update/planar-SRV+RTV", "P010 multi-plane copy/update/planar-SRV+RTV" };

    for (int fi = 0; fi < 2; ++fi) {
        DXGI_FORMAT fmt = fmts[fi];
        BOOL is10 = (fmt == DXGI_FORMAT_P010);
        const uint32_t W = 256u, H = 144u;
        uint32_t bpp = is10 ? 2u : 1u;
        uint32_t srcPitch = W * bpp;
        uint8_t *cpuSrc = (uint8_t *)malloc((size_t)srcPitch * (H + H / 2u));
        for (uint32_t y = 0; y < H + H / 2u; ++y) {
            for (uint32_t x = 0; x < srcPitch; ++x) {
                cpuSrc[(size_t)y * srcPitch + x] = (uint8_t)((x * 3u + y * 7u + 19u) & 0xFFu);
            }
        }

        D3D11_TEXTURE2D_DESC td;
        memset(&td, 0, sizeof(td));
        td.Width = W; td.Height = H; td.MipLevels = 1; td.ArraySize = 1;
        td.Format = fmt; td.SampleDesc.Count = 1;
        td.Usage = D3D11_USAGE_DEFAULT;
        td.BindFlags = D3D11_BIND_SHADER_RESOURCE | D3D11_BIND_RENDER_TARGET;

        ID3D11Texture2D *tDef = NULL, *tCopy = NULL, *tStg = NULL;
        HRESULT hr = ID3D11Device_CreateTexture2D(Dev, &td, NULL, &tDef);
        if (SUCCEEDED(hr)) hr = ID3D11Device_CreateTexture2D(Dev, &td, NULL, &tCopy);
        td.Usage = D3D11_USAGE_STAGING; td.BindFlags = 0; td.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
        if (SUCCEEDED(hr)) hr = ID3D11Device_CreateTexture2D(Dev, &td, NULL, &tStg);

        BOOL ok = SUCCEEDED(hr);
        uint64_t copyMismatch = 0;
        if (ok) {
            ID3D11DeviceContext_UpdateSubresource(Ctx, (ID3D11Resource *)tDef, 0, NULL, cpuSrc, srcPitch, 0);
            ID3D11DeviceContext_CopySubresourceRegion(Ctx, (ID3D11Resource *)tCopy, 0, 0, 0, 0, (ID3D11Resource *)tDef, 0, NULL);
            ID3D11DeviceContext_CopyResource(Ctx, (ID3D11Resource *)tStg, (ID3D11Resource *)tCopy);

            D3D11_MAPPED_SUBRESOURCE map;
            hr = ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)tStg, 0, D3D11_MAP_READ, 0, &map);
            if (SUCCEEDED(hr)) {
                const uint8_t *base = (const uint8_t *)map.pData;
                for (uint32_t y = 0; y < H + H / 2u; ++y) {
                    if (memcmp(base + (size_t)y * map.RowPitch, cpuSrc + (size_t)y * srcPitch, srcPitch) != 0) {
                        copyMismatch++;
                    }
                }
                ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)tStg, 0);
            } else {
                ok = FALSE;
            }
        }

        /* Planar SRV + Planar RTV creation & ClearRenderTargetView on Plane 0 (Y) and Plane 1 (UV) */
        ID3D11ShaderResourceView *srvY = NULL, *srvUV = NULL;
        ID3D11RenderTargetView *rtvY = NULL, *rtvUV = NULL;
        if (ok && copyMismatch == 0) {
            D3D11_SHADER_RESOURCE_VIEW_DESC sd;
            memset(&sd, 0, sizeof(sd));
            sd.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
            sd.Texture2D.MipLevels = 1;
            sd.Format = is10 ? DXGI_FORMAT_R16_UNORM : DXGI_FORMAT_R8_UNORM;
            hr = ID3D11Device_CreateShaderResourceView(Dev, (ID3D11Resource *)tDef, &sd, &srvY);
            sd.Format = is10 ? DXGI_FORMAT_R16G16_UNORM : DXGI_FORMAT_R8G8_UNORM;
            if (SUCCEEDED(hr)) hr = ID3D11Device_CreateShaderResourceView(Dev, (ID3D11Resource *)tDef, &sd, &srvUV);

            D3D11_RENDER_TARGET_VIEW_DESC rd;
            memset(&rd, 0, sizeof(rd));
            rd.ViewDimension = D3D11_RTV_DIMENSION_TEXTURE2D;
            rd.Format = is10 ? DXGI_FORMAT_R16_UNORM : DXGI_FORMAT_R8_UNORM;
            if (SUCCEEDED(hr)) hr = ID3D11Device_CreateRenderTargetView(Dev, (ID3D11Resource *)tCopy, &rd, &rtvY);
            rd.Format = is10 ? DXGI_FORMAT_R16G16_UNORM : DXGI_FORMAT_R8G8_UNORM;
            if (SUCCEEDED(hr)) hr = ID3D11Device_CreateRenderTargetView(Dev, (ID3D11Resource *)tCopy, &rd, &rtvUV);

            if (SUCCEEDED(hr)) {
                float clrY[4]  = { 0.5f, 0.0f, 0.0f, 1.0f };
                float clrUV[4] = { 0.25f, 0.75f, 0.0f, 1.0f };
                ID3D11DeviceContext_ClearRenderTargetView(Ctx, rtvY, clrY);
                ID3D11DeviceContext_ClearRenderTargetView(Ctx, rtvUV, clrUV);
                ID3D11DeviceContext_CopyResource(Ctx, (ID3D11Resource *)tStg, (ID3D11Resource *)tCopy);

                D3D11_MAPPED_SUBRESOURCE map;
                hr = ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)tStg, 0, D3D11_MAP_READ, 0, &map);
                if (SUCCEEDED(hr)) {
                    const uint8_t *base = (const uint8_t *)map.pData;
                    if (!is10) {
                        uint8_t y0 = base[0];
                        uint8_t u0 = base[(size_t)H * map.RowPitch + 0u];
                        uint8_t v0 = base[(size_t)H * map.RowPitch + 1u];
                        if (abs((int)y0 - 128) > 1 || abs((int)u0 - 64) > 1 || abs((int)v0 - 191) > 1) {
                            ok = FALSE;
                        }
                    } else {
                        uint16_t y0 = *(const uint16_t *)(base);
                        uint16_t u0 = *(const uint16_t *)(base + (size_t)H * map.RowPitch + 0u);
                        uint16_t v0 = *(const uint16_t *)(base + (size_t)H * map.RowPitch + 2u);
                        if (abs((int)y0 - 32768) > 16 || abs((int)u0 - 16384) > 16 || abs((int)v0 - 49151) > 16) {
                            ok = FALSE;
                        }
                    }
                    ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)tStg, 0);
                } else {
                    ok = FALSE;
                }
            } else {
                ok = FALSE;
            }
        }

        char detail[128];
        sprintf(detail, "copyRowMismatches=%llu, planarSRV+RTV=%s",
                (unsigned long long)copyMismatch, ok ? "OK" : "FAIL");
        RecordResult(names[fi], ok && copyMismatch == 0ull, detail);

        if (rtvUV) ID3D11RenderTargetView_Release(rtvUV);
        if (rtvY)  ID3D11RenderTargetView_Release(rtvY);
        if (srvUV) ID3D11ShaderResourceView_Release(srvUV);
        if (srvY)  ID3D11ShaderResourceView_Release(srvY);
        if (tStg)  ID3D11Texture2D_Release(tStg);
        if (tCopy) ID3D11Texture2D_Release(tCopy);
        if (tDef)  ID3D11Texture2D_Release(tDef);
        free(cpuSrc);
    }
}

static BOOL EnableLoadDriverPrivilege(void)
{
    HANDLE hTok = NULL;
    if (!OpenProcessToken(GetCurrentProcess(), TOKEN_ADJUST_PRIVILEGES | TOKEN_QUERY, &hTok)) {
        return FALSE;
    }
    TOKEN_PRIVILEGES tp;
    memset(&tp, 0, sizeof(tp));
    BOOL ok = LookupPrivilegeValueW(NULL, L"SeLoadDriverPrivilege", &tp.Privileges[0].Luid);
    if (ok) {
        tp.PrivilegeCount = 1;
        tp.Privileges[0].Attributes = SE_PRIVILEGE_ENABLED;
        ok = AdjustTokenPrivileges(hTok, FALSE, &tp, sizeof(tp), NULL, NULL) &&
             (GetLastError() == ERROR_SUCCESS);
    }
    CloseHandle(hTok);
    return ok;
}

static BOOL RunVc7Escape(LUID AdapterLuid, void *Buf, UINT32 BufBytes, LONG *OutStatus)
{
    HMODULE hGdi = GetModuleHandleW(L"gdi32.dll");
    if (!hGdi) hGdi = LoadLibraryW(L"gdi32.dll");
    if (!hGdi) return FALSE;
    PFN_D3DKMTOpenAdapterFromLuid pOpen = (PFN_D3DKMTOpenAdapterFromLuid)(void *)GetProcAddress(hGdi, "D3DKMTOpenAdapterFromLuid");
    PFN_D3DKMTCloseAdapter pClose = (PFN_D3DKMTCloseAdapter)(void *)GetProcAddress(hGdi, "D3DKMTCloseAdapter");
    PFN_D3DKMTEscape pEsc = (PFN_D3DKMTEscape)(void *)GetProcAddress(hGdi, "D3DKMTEscape");
    if (!pOpen || !pClose || !pEsc) return FALSE;

    VC7_D3DKMT_OPENADAPTERFROMLUID oa;
    memset(&oa, 0, sizeof(oa));
    oa.AdapterLuid = AdapterLuid;
    LONG st = pOpen(&oa);
    if (st < 0 || oa.hAdapter == 0) {
        if (OutStatus) *OutStatus = st;
        return FALSE;
    }

    VC7_D3DKMT_ESCAPE esc;
    memset(&esc, 0, sizeof(esc));
    esc.hAdapter              = oa.hAdapter;
    esc.Type                  = 0u; /* D3DKMT_ESCAPE_DRIVERPRIVATE */
    esc.pPrivateDriverData    = Buf;
    esc.PrivateDriverDataSize = BufBytes;
    st = pEsc(&esc);

    VC7_D3DKMT_CLOSEADAPTER ca = { oa.hAdapter };
    pClose(&ca);
    if (OutStatus) *OutStatus = st;
    return (st >= 0) ? TRUE : FALSE;
}

typedef HRESULT (WINAPI *PFN_DCompCreateSurfaceHandle)(DWORD, SECURITY_ATTRIBUTES *, HANDLE *);
typedef HRESULT (STDAPICALLTYPE *PFN_DCompositionCreateDevice)(
    IDXGIDevice *dxgiDevice, REFIID iid, void **dcompositionDevice);

typedef struct VC7_DCompTarget VC7_DCompTarget;
typedef struct VC7_DCompVisual VC7_DCompVisual;
typedef struct VC7_DCompDevice VC7_DCompDevice;

typedef struct VC7_DCompTargetVtbl {
    HRESULT (STDMETHODCALLTYPE *QueryInterface)(VC7_DCompTarget *This, REFIID riid, void **ppvObject);
    ULONG   (STDMETHODCALLTYPE *AddRef)(VC7_DCompTarget *This);
    ULONG   (STDMETHODCALLTYPE *Release)(VC7_DCompTarget *This);
    HRESULT (STDMETHODCALLTYPE *SetRoot)(VC7_DCompTarget *This, VC7_DCompVisual *visual);
} VC7_DCompTargetVtbl;

struct VC7_DCompTarget {
    const VC7_DCompTargetVtbl *lpVtbl;
};

typedef struct VC7_D2D_MATRIX_3X2_F {
    float m11, m12;
    float m21, m22;
    float dx,  dy;
} VC7_D2D_MATRIX_3X2_F;

typedef struct VC7_DCompVisualVtbl {
    HRESULT (STDMETHODCALLTYPE *QueryInterface)(VC7_DCompVisual *This, REFIID riid, void **ppvObject);
    ULONG   (STDMETHODCALLTYPE *AddRef)(VC7_DCompVisual *This);
    ULONG   (STDMETHODCALLTYPE *Release)(VC7_DCompVisual *This);
    void   *Slot3_SetOffsetXAnim;
    void   *Slot4_SetOffsetXFloat;
    void   *Slot5_SetOffsetYAnim;
    void   *Slot6_SetOffsetYFloat;
    void   *Slot7_SetTransformObj;
    HRESULT (STDMETHODCALLTYPE *SetTransformMat)(VC7_DCompVisual *This, const VC7_D2D_MATRIX_3X2_F *matrix);
    void   *Slot9_SetTransformParent;
    void   *Slot10_SetEffect;
    void   *Slot11_SetBitmapInterpolationMode;
    void   *Slot12_SetBorderMode;
    void   *Slot13_SetClipObj;
    void   *Slot14_SetClipRect;
    HRESULT (STDMETHODCALLTYPE *SetContent)(VC7_DCompVisual *This, IUnknown *content);
} VC7_DCompVisualVtbl;

struct VC7_DCompVisual {
    const VC7_DCompVisualVtbl *lpVtbl;
};

typedef struct VC7_DCompDeviceVtbl {
    HRESULT (STDMETHODCALLTYPE *QueryInterface)(VC7_DCompDevice *This, REFIID riid, void **ppvObject);
    ULONG   (STDMETHODCALLTYPE *AddRef)(VC7_DCompDevice *This);
    ULONG   (STDMETHODCALLTYPE *Release)(VC7_DCompDevice *This);
    HRESULT (STDMETHODCALLTYPE *Commit)(VC7_DCompDevice *This);
    HRESULT (STDMETHODCALLTYPE *WaitForCommitCompletion)(VC7_DCompDevice *This);
    HRESULT (STDMETHODCALLTYPE *GetFrameStatistics)(VC7_DCompDevice *This, void *statistics);
    HRESULT (STDMETHODCALLTYPE *CreateTargetForHwnd)(VC7_DCompDevice *This, HWND hwnd, BOOL topmost, VC7_DCompTarget **target);
    HRESULT (STDMETHODCALLTYPE *CreateVisual)(VC7_DCompDevice *This, VC7_DCompVisual **visual);
    void   *Slot8_CreateSurface;
    void   *Slot9_CreateVirtualSurface;
    HRESULT (STDMETHODCALLTYPE *CreateSurfaceFromHandle)(VC7_DCompDevice *This, HANDLE handle, IUnknown **surface);
} VC7_DCompDeviceVtbl;

struct VC7_DCompDevice {
    const VC7_DCompDeviceVtbl *lpVtbl;
};

static const GUID kIidDCompDevice = {
    0xC37EA93Au, 0xE7AAu, 0x450Du, { 0xB1u, 0x6Fu, 0x97u, 0x46u, 0xCBu, 0x04u, 0x07u, 0xF3u }
};

static void RunDxgiNv12SwapChainCheck(ID3D11Device *Dev)
{
    IDXGIDevice *dxgiDev = NULL;
    IDXGIAdapter *dxgiAdp = NULL;
    IDXGIFactory2 *fac2 = NULL;
    IDXGIFactoryMedia *facMedia = NULL;
    IDXGISwapChain1 *sc1 = NULL;
    IDXGISwapChain3 *sc3 = NULL;
    IDXGISwapChainMedia *scMedia = NULL;
    HMODULE hDcomp = NULL;
    PFN_DCompCreateSurfaceHandle pfnSurf = NULL;
    HANDLE hCompSurf = NULL;
    DWORD sessId = 0xFFFFFFFFu;
    (void)ProcessIdToSessionId(GetCurrentProcessId(), &sessId);

    hDcomp = LoadLibraryW(L"dcomp.dll");
    if (hDcomp != NULL) {
        pfnSurf = (PFN_DCompCreateSurfaceHandle)(void *)GetProcAddress(hDcomp, "DCompositionCreateSurfaceHandle");
        if (pfnSurf != NULL) {
            (void)pfnSurf(0x0003u /* COMPOSITIONOBJECT_ALL_ACCESS */, NULL, &hCompSurf);
        }
    }

    HRESULT hr = ID3D11Device_QueryInterface(Dev, &IID_IDXGIDevice, (void **)&dxgiDev);
    if (SUCCEEDED(hr)) hr = IDXGIDevice_GetAdapter(dxgiDev, &dxgiAdp);
    if (SUCCEEDED(hr)) hr = IDXGIAdapter_GetParent(dxgiAdp, &IID_IDXGIFactory2, (void **)&fac2);
    if (SUCCEEDED(hr)) hr = IDXGIFactory2_QueryInterface(fac2, &IID_IDXGIFactoryMedia, (void **)&facMedia);
    if (FAILED(hr) || facMedia == NULL) {
        hr = CreateDXGIFactory1(&IID_IDXGIFactoryMedia, (void **)&facMedia);
    }
    if (SUCCEEDED(hr) && facMedia != NULL && hCompSurf != NULL) {
        DXGI_SWAP_CHAIN_DESC1 scd;
        memset(&scd, 0, sizeof(scd));
        scd.Width              = 640u;
        scd.Height             = 360u;
        scd.Format             = DXGI_FORMAT_NV12;
        scd.SampleDesc.Count   = 1u;
        scd.BufferUsage        = DXGI_USAGE_RENDER_TARGET_OUTPUT;
        scd.BufferCount        = 2u;
        scd.SwapEffect         = DXGI_SWAP_EFFECT_FLIP_SEQUENTIAL;
        scd.Scaling            = DXGI_SCALING_STRETCH;
        scd.AlphaMode          = DXGI_ALPHA_MODE_IGNORE;
        scd.Flags              = DXGI_SWAP_CHAIN_FLAG_YUV_VIDEO;

        HRESULT hrYuv = IDXGIFactoryMedia_CreateSwapChainForCompositionSurfaceHandle(
            facMedia, (IUnknown *)Dev, hCompSurf, &scd, NULL, &sc1);
        HRESULT hr0 = S_OK;
        hr = hrYuv;
        if (FAILED(hr) && hr != (HRESULT)0x887A0005u) {
            if (hCompSurf != NULL) {
                CloseHandle(hCompSurf);
                hCompSurf = NULL;
            }
            if (pfnSurf != NULL) {
                (void)pfnSurf(0x0003u /* COMPOSITIONOBJECT_ALL_ACCESS */, NULL, &hCompSurf);
            }
            if (hCompSurf != NULL) {
                scd.Flags = 0u;
                hr0 = IDXGIFactoryMedia_CreateSwapChainForCompositionSurfaceHandle(
                    facMedia, (IUnknown *)Dev, hCompSurf, &scd, NULL, &sc1);
                hr = hr0;
            }
        }
        if (FAILED(hr) && !(sessId == 0u && hr == (HRESULT)0x887A0022u)) {
            HRESULT hrRem = ID3D11Device_GetDeviceRemovedReason(Dev);
            printf("  [DIAG] IDXGIFactoryMedia NV12 SwapChain sess=%u hrYuv=0x%08X hr0=0x%08X rem=0x%08X hSurf=%p\n",
                   (unsigned)sessId, (unsigned)hrYuv, (unsigned)hr0, (unsigned)hrRem, (void *)hCompSurf);
        }
    } else if (SUCCEEDED(hr)) {
        hr = E_FAIL;
    }

    /* If invoked from headless SSH Session 0 (DXGI_ERROR_NOT_CURRENTLY_AVAILABLE = 0x887A0022),
     * automatically relay the live IDXGIFactoryMedia NV12 swapchain check into console Session 1. */
    if (sessId == 0u && hr == (HRESULT)0x887A0022u) {
        char exePath[MAX_PATH];
        if (GetModuleFileNameA(NULL, exePath, MAX_PATH) > 0u) {
            char psCmd[1024];
            FILE *fp = NULL;
            DeleteFileA("C:\\Windows\\Temp\\vc7_mpo3_sc.rc");
            DeleteFileA("C:\\Windows\\Temp\\vc7_mpo3_sc.log");
            fp = fopen("C:\\Windows\\Temp\\vc7_mpo3_sc.cmd", "wb");
            if (fp != NULL) {
                fprintf(fp, "@echo off\r\n\"%s\" test-mpo3-sc > C:\\Windows\\Temp\\vc7_mpo3_sc.log 2>&1\r\necho %%ERRORLEVEL%% > C:\\Windows\\Temp\\vc7_mpo3_sc.rc\r\n", exePath);
                fclose(fp);
                sprintf(psCmd,
                        "powershell.exe -NoProfile -NonInteractive -Command \""
                        "$u = (Get-CimInstance Win32_ComputerSystem).UserName; if (-not $u) { $u = 'piuser' }; "
                        "$a = New-ScheduledTaskAction -Execute 'cmd.exe' -Argument '/c C:\\Windows\\Temp\\vc7_mpo3_sc.cmd'; "
                        "$p = New-ScheduledTaskPrincipal -UserId $u -LogonType Interactive -RunLevel Highest; "
                        "Register-ScheduledTask -TaskName 'Vc7Mpo3ScRelay' -Action $a -Principal $p -Force | Out-Null; "
                        "Start-ScheduledTask -TaskName 'Vc7Mpo3ScRelay'; "
                        "for ($i=0; $i -lt 40; $i++) { if (Test-Path 'C:\\Windows\\Temp\\vc7_mpo3_sc.rc') { break }; Start-Sleep -Milliseconds 250 }; "
                        "Unregister-ScheduledTask -TaskName 'Vc7Mpo3ScRelay' -Confirm:$false -ErrorAction SilentlyContinue\"");
                (void)system(psCmd);
                fp = fopen("C:\\Windows\\Temp\\vc7_mpo3_sc.rc", "rb");
                if (fp != NULL) {
                    int rcRelay = 1;
                    BOOL gotRc = (fscanf(fp, "%d", &rcRelay) == 1);
                    fclose(fp);
                    if (gotRc) {
                        char detailRelay[192];
                        snprintf(detailRelay, sizeof(detailRelay), "relayed->Session1 %s (rc=%d)",
                                 (rcRelay == 0) ? "PASS" : "FAIL", rcRelay);
                        fp = fopen("C:\\Windows\\Temp\\vc7_mpo3_sc.log", "rb");
                        if (fp != NULL) {
                            char line[256];
                            while (fgets(line, sizeof(line), fp) != NULL) {
                                char *p = strstr(line, "mode=");
                                if (p == NULL) {
                                    p = strstr(line, "[DIAG]");
                                }
                                if (p != NULL) {
                                    size_t L = strlen(p);
                                    while (L > 0 && (p[L - 1] == '\r' || p[L - 1] == '\n')) p[--L] = '\0';
                                    snprintf(detailRelay, sizeof(detailRelay), "Session0->1 %s", p);
                                    if (strstr(p, "mode=") != NULL) {
                                        break;
                                    }
                                }
                            }
                            fclose(fp);
                        }
                        RecordResult("DXGI NV12 Flip SwapChain + MPO ColorSpace + Media",
                                     rcRelay == 0, detailRelay);
                        goto cleanup;
                    }
                }
            }
        }
    }

    {
        UINT cs601 = 0u, cs709 = 0u, cs2020 = 0u;
        UINT durSmall = 0u, durLarge = 0u;
        BOOL csOk = FALSE;
        BOOL durOk = FALSE;
        BOOL dcompOk = FALSE;
        if (SUCCEEDED(hr) && sc1 != NULL) {
            if (SUCCEEDED(IDXGISwapChain1_QueryInterface(sc1, &IID_IDXGISwapChain3, (void **)&sc3))) {
                HRESULT h601  = IDXGISwapChain3_CheckColorSpaceSupport(sc3, DXGI_COLOR_SPACE_YCBCR_STUDIO_G22_LEFT_P601, &cs601);
                HRESULT h709  = IDXGISwapChain3_CheckColorSpaceSupport(sc3, DXGI_COLOR_SPACE_YCBCR_STUDIO_G22_LEFT_P709, &cs709);
                HRESULT h2020 = IDXGISwapChain3_CheckColorSpaceSupport(sc3, DXGI_COLOR_SPACE_YCBCR_STUDIO_G22_LEFT_P2020, &cs2020);
                if (SUCCEEDED(h601) && SUCCEEDED(h709) && SUCCEEDED(h2020) &&
                    (cs601 & DXGI_SWAP_CHAIN_COLOR_SPACE_SUPPORT_FLAG_PRESENT) != 0u &&
                    (cs709 & DXGI_SWAP_CHAIN_COLOR_SPACE_SUPPORT_FLAG_PRESENT) != 0u &&
                    (cs2020 & DXGI_SWAP_CHAIN_COLOR_SPACE_SUPPORT_FLAG_PRESENT) != 0u) {
                    csOk = SUCCEEDED(IDXGISwapChain3_SetColorSpace1(sc3, DXGI_COLOR_SPACE_YCBCR_STUDIO_G22_LEFT_P709));
                }
            }
            if (SUCCEEDED(IDXGISwapChain1_QueryInterface(sc1, &IID_IDXGISwapChainMedia, (void **)&scMedia))) {
                HRESULT hDur = IDXGISwapChainMedia_CheckPresentDurationSupport(scMedia, 166667u, &durSmall, &durLarge);
                durOk = SUCCEEDED(hDur);
            }
            HWND             hwndSc   = NULL;
            VC7_DCompDevice *dcDev    = NULL;
            VC7_DCompTarget *dcTarget = NULL;
            VC7_DCompVisual *dcVisual = NULL;
            IUnknown        *dcSurf   = NULL;
            if (sessId != 0u && hDcomp != NULL && dxgiDev != NULL && hCompSurf != NULL) {
                WNDCLASSW wcSc;
                memset(&wcSc, 0, sizeof(wcSc));
                wcSc.lpfnWndProc   = DefWindowProcW;
                wcSc.hInstance     = GetModuleHandleW(NULL);
                wcSc.lpszClassName = L"Vc7MpoScWnd";
                (void)RegisterClassW(&wcSc);
                hwndSc = CreateWindowExW(
                    WS_EX_TOPMOST, L"Vc7MpoScWnd", L"Vc7MpoSc",
                    WS_POPUP | WS_VISIBLE, 120, 90, 640, 360,
                    NULL, NULL, wcSc.hInstance, NULL);
                if (hwndSc != NULL) {
                    ShowWindow(hwndSc, SW_SHOWNORMAL);
                    ShowWindow(hwndSc, SW_SHOW);
                    UpdateWindow(hwndSc);
                }
                PFN_DCompositionCreateDevice pfnDc =
                    (PFN_DCompositionCreateDevice)(void *)GetProcAddress(hDcomp, "DCompositionCreateDevice");
                if (pfnDc != NULL && hwndSc != NULL &&
                    SUCCEEDED(pfnDc(dxgiDev, &kIidDCompDevice, (void **)&dcDev)) && dcDev != NULL) {
                    if (SUCCEEDED(dcDev->lpVtbl->CreateTargetForHwnd(dcDev, hwndSc, TRUE, &dcTarget)) &&
                        dcTarget != NULL &&
                        SUCCEEDED(dcDev->lpVtbl->CreateVisual(dcDev, &dcVisual)) &&
                        dcVisual != NULL &&
                        SUCCEEDED(dcDev->lpVtbl->CreateSurfaceFromHandle(dcDev, hCompSurf, &dcSurf)) &&
                        dcSurf != NULL) {
                        (void)dcVisual->lpVtbl->SetContent(dcVisual, dcSurf);
                        (void)dcTarget->lpVtbl->SetRoot(dcTarget, dcVisual);
                        if (SUCCEEDED(dcDev->lpVtbl->Commit(dcDev))) {
                            dcompOk = TRUE;
                        }
                    }
                }
            }
            int numPresents = dcompOk ? 90 : 6;
            for (int f = 0; f < numPresents; ++f) {
                MSG msg;
                while (PeekMessageW(&msg, NULL, 0u, 0u, PM_REMOVE)) {
                    TranslateMessage(&msg);
                    DispatchMessageW(&msg);
                }
                ID3D11Texture2D *bb = NULL;
                if (SUCCEEDED(IDXGISwapChain1_GetBuffer(sc1, 0, &IID_ID3D11Texture2D, (void **)&bb))) {
                    ID3D11Texture2D_Release(bb);
                }
                hr = IDXGISwapChain1_Present(sc1, dcompOk ? 1u : 0u, 0u);
                if (FAILED(hr)) break;
            }
            if (dcSurf)   IUnknown_Release(dcSurf);
            if (dcVisual) dcVisual->lpVtbl->Release(dcVisual);
            if (dcTarget) dcTarget->lpVtbl->Release(dcTarget);
            if (dcDev)    dcDev->lpVtbl->Release(dcDev);
            if (hwndSc)   DestroyWindow(hwndSc);
        }
        char detail[224];
        sprintf(detail, "mode=MediaComp sess=%u dcomp=%d hr=0x%08X cs=(%X,%X,%X) csOk=%d dur=(%u,%u) durOk=%d",
                (unsigned)sessId, (int)dcompOk, (unsigned)hr,
                cs601, cs709, cs2020, (int)csOk, durSmall, durLarge, (int)durOk);
        RecordResult("DXGI NV12 Flip SwapChain + MPO ColorSpace + Media",
                     SUCCEEDED(hr) && csOk && durOk, detail);
    }

cleanup:
    if (scMedia)   IDXGISwapChainMedia_Release(scMedia);
    if (sc3)       IDXGISwapChain3_Release(sc3);
    if (sc1)       IDXGISwapChain1_Release(sc1);
    if (facMedia)  IDXGIFactoryMedia_Release(facMedia);
    if (fac2)      IDXGIFactory2_Release(fac2);
    if (dxgiAdp)   IDXGIAdapter_Release(dxgiAdp);
    if (dxgiDev)   IDXGIDevice_Release(dxgiDev);
    if (hCompSurf) CloseHandle(hCompSurf);
    if (hDcomp)    FreeLibrary(hDcomp);
}

static void RunMpo3Suite(
    LUID AdapterLuid,
    ID3D11Device *Dev, ID3D11DeviceContext *Ctx,
    ID3D11VideoDevice *VDev, ID3D11VideoContext *VCtx, ID3D11VideoContext1 *VCtx1)
{
    printf("\n--- Running HEVC-WP3 HVS6 Dynamic LBM/UPM & MPO3 Verification ---\n");
    (void)EnableLoadDriverPrivilege();

    /* 1. Check FORMAT_SUPPORT2 MPO & IDXGIFactoryMedia NV12 Flip SwapChain first
     *    (before ResetCounters so any Session-0 -> Session-1 TaskScheduler spawn does not skew DPC telemetry) */
    {
        D3D11_FEATURE_DATA_FORMAT_SUPPORT2 bgra2 = { DXGI_FORMAT_B8G8R8A8_UNORM, 0u };
        D3D11_FEATURE_DATA_FORMAT_SUPPORT2 nv122 = { DXGI_FORMAT_NV12, 0u };
        D3D11_FEATURE_DATA_FORMAT_SUPPORT2 p0102 = { DXGI_FORMAT_P010, 0u };
        D3D11_FEATURE_DATA_FORMAT_SUPPORT2 r10a2 = { DXGI_FORMAT_R10G10B10A2_UNORM, 0u };
        D3D11_FEATURE_DATA_FORMAT_SUPPORT2 yuy22 = { DXGI_FORMAT_YUY2, 0u };
        HRESULT h0 = ID3D11Device_CheckFeatureSupport(Dev, D3D11_FEATURE_FORMAT_SUPPORT2, &bgra2, sizeof(bgra2));
        HRESULT h1 = ID3D11Device_CheckFeatureSupport(Dev, D3D11_FEATURE_FORMAT_SUPPORT2, &nv122, sizeof(nv122));
        HRESULT h2 = ID3D11Device_CheckFeatureSupport(Dev, D3D11_FEATURE_FORMAT_SUPPORT2, &p0102, sizeof(p0102));
        HRESULT h3 = ID3D11Device_CheckFeatureSupport(Dev, D3D11_FEATURE_FORMAT_SUPPORT2, &r10a2, sizeof(r10a2));
        HRESULT h4 = ID3D11Device_CheckFeatureSupport(Dev, D3D11_FEATURE_FORMAT_SUPPORT2, &yuy22, sizeof(yuy22));
        const UINT mpoBit = 0x4000u; /* D3D11_FORMAT_SUPPORT2_MULTIPLANE_OVERLAY */
        char detail[224];
        sprintf(detail, "BGRA=0x%04X NV12=0x%04X P010=0x%04X RGB10A2=0x%04X YUY2=0x%04X (MPO=0x%04X)",
                bgra2.OutFormatSupport2, nv122.OutFormatSupport2, p0102.OutFormatSupport2,
                r10a2.OutFormatSupport2, yuy22.OutFormatSupport2, mpoBit);
        RecordResult("CheckFeatureSupport FORMAT_SUPPORT2 MPO (All 5 Formats)",
                     SUCCEEDED(h0) && SUCCEEDED(h1) && SUCCEEDED(h2) && SUCCEEDED(h3) && SUCCEEDED(h4) &&
                     ((bgra2.OutFormatSupport2 & mpoBit) != 0u) &&
                     ((nv122.OutFormatSupport2 & mpoBit) != 0u) &&
                     ((p0102.OutFormatSupport2 & mpoBit) != 0u) &&
                     ((r10a2.OutFormatSupport2 & mpoBit) != 0u) &&
                     ((yuy22.OutFormatSupport2 & mpoBit) != 0u),
                     detail);
    }

    RunDxgiNv12SwapChainCheck(Dev);

    /* 2. Reset telemetry counters & query baseline HVS6 sizing */
    {
        VC7_ESCAPE_PACKET rst;
        memset(&rst, 0, sizeof(rst));
        rst.Magic   = VC7_ESCAPE_MAGIC;
        rst.Version = VC7_ESCAPE_VERSION;
        rst.Op      = Vc7EscapeResetCounters;
        LONG st = 0;
        BOOL ok = RunVc7Escape(AdapterLuid, &rst, sizeof(rst), &st);
        char detail[96];
        sprintf(detail, "status=0x%08X", (unsigned)st);
        RecordResult("MPO3 Escape ResetCounters", ok, detail);
    }

    {
        VC7_MPO_ESCAPE_PACKET mp;
        memset(&mp, 0, sizeof(mp));
        mp.Base.Magic   = VC7_ESCAPE_MAGIC;
        mp.Base.Version = VC7_ESCAPE_VERSION;
        mp.Base.Op      = Vc7EscapeMpoDiag;
        mp.SubOp        = Vc7MpoEscQueryTelemetry;
        LONG st = 0;
        BOOL ok = RunVc7Escape(AdapterLuid, &mp, sizeof(mp), &st);
        char detail[224];
        sprintf(detail, "LBM=%u UBM=%u Active=%u Peak=%u MpoFlips=%u LegFlips=%u MpoMode=%u BAD=(%u,%u,%u,%u) HdlErr=%u",
                mp.HvsLbmSize, mp.HvsUbmSize, mp.HvsMpoActivePlanes, mp.HvsMpoPeakPlanes,
                mp.MpoFlips, mp.LegacyFlips, mp.MpoFlipModeActive,
                mp.BadCob, mp.BadLbm, mp.BadUpm, mp.BadAxi, mp.HandleError);
        RecordResult("HVS6 Baseline Sizing & SCALER6_BAD_* == 0",
                     ok && mp.HvsLbmSize >= 2048u && mp.HvsUbmSize >= 2048u &&
                     mp.BadCob == 0u && mp.BadLbm == 0u && mp.BadUpm == 0u &&
                     mp.BadAxi == 0u && mp.HandleError == 0u,
                     detail);
    }

    /* 4. Live HVS6 MPO3 Silicon Scanout Matrix: NV12 Lin, NV12 SAND128, P030 SAND128, P010 Lin x (1:1, 0.5x, 2.0x) */
    {
        static const struct {
            const char *Name;
            ULONG FmtCase;
            ULONG ScaleMode;
            ULONG CscSlot;
        } kCases[] = {
            { "HVS6 MPO3 NV12 Linear  1:1  (BT.601 Ltd)", 0u, 0u, 0u },
            { "HVS6 MPO3 NV12 Linear  0.5x (BT.709 Ltd)", 0u, 1u, 1u },
            { "HVS6 MPO3 NV12 Linear  2.0x (BT.709 Ful)", 0u, 2u, 4u },
            { "HVS6 MPO3 NV12 SAND128 1:1  (BT.709 Ltd)", 1u, 0u, 1u },
            { "HVS6 MPO3 NV12 SAND128 0.5x (BT.709 Ltd)", 1u, 1u, 1u },
            { "HVS6 MPO3 NV12 SAND128 2.0x (BT.2020 Ltd)",1u, 2u, 2u },
            { "HVS6 MPO3 P030 SAND128 1:1  (BT.2020 Ltd)",2u, 0u, 2u },
            { "HVS6 MPO3 P030 SAND128 0.5x (BT.2020 Ltd)",2u, 1u, 2u },
            { "HVS6 MPO3 P030 SAND128 2.0x (BT.2020 Ful)",2u, 2u, 5u },
            { "HVS6 MPO3 P010 Linear  1:1  (BT.709 Ltd)", 3u, 0u, 1u },
            { "HVS6 MPO3 P010 Linear  2.0x (BT.2020 Ltd)",3u, 2u, 2u },
            { "HVS6 MPO3 RGB10A2 Lin  1:1  (BT.709 RGB)", 4u, 0u, 0u },
            { "HVS6 MPO3 RGB10A2 Lin  0.5x (BT.709 RGB)", 4u, 1u, 0u },
            { "HVS6 MPO3 RGB10A2 Lin  2.0x (BT.2020 RGB)",4u, 2u, 0u },
            { "HVS6 MPO3 YUY2 MPO     1:1  (BT.709 Ltd)", 5u, 0u, 1u },
            { "HVS6 MPO3 YUY2 MPO     2.0x (BT.709 Ltd)", 5u, 2u, 1u }
        };
        for (size_t i = 0; i < sizeof(kCases) / sizeof(kCases[0]); ++i) {
            VC7_MPO_ESCAPE_PACKET mp;
            memset(&mp, 0, sizeof(mp));
            mp.Base.Magic    = VC7_ESCAPE_MAGIC;
            mp.Base.Version  = VC7_ESCAPE_VERSION;
            mp.Base.Op       = Vc7EscapeMpoDiag;
            mp.Base.TargetId = 0u;
            mp.Base.Param1   = kCases[i].FmtCase;
            mp.Base.Param2   = kCases[i].ScaleMode | (kCases[i].CscSlot << 8);
            mp.SubOp         = Vc7MpoEscTestLiveScanout;
            LONG st = 0;
            BOOL ok = RunVc7Escape(AdapterLuid, &mp, sizeof(mp), &st);
            BOOL pass = ok &&
                        mp.TestSupported == 1u &&
                        mp.TestPlanesActive >= 2u &&
                        mp.TestVsyncDelta >= 2u &&
                        mp.TestDlistWords >= 18u && mp.TestDlistWords <= 64u &&
                        mp.TestCtxWordMask != 0ull &&
                        mp.BadCob == 0u && mp.BadLbm == 0u &&
                        mp.BadUpm == 0u && mp.BadAxi == 0u &&
                        mp.HandleError == 0u;
            char detail[192];
            sprintf(detail, "supp=%u planes=%u vs=%u words=%u ctx=0x%llX BAD=(%u,%u,%u,%u)",
                    mp.TestSupported, mp.TestPlanesActive, mp.TestVsyncDelta,
                    mp.TestDlistWords, (unsigned long long)mp.TestCtxWordMask,
                    mp.BadCob, mp.BadLbm, mp.BadUpm, mp.BadAxi);
            RecordResult(kCases[i].Name, pass, detail);
        }
    }

    /* 5. Deliberate LBM Over-Budget Rejection -> Seamless HEVC-WP2 VideoProcessorBlt Fallback */
    {
        VC7_MPO_ESCAPE_PACKET mp;
        memset(&mp, 0, sizeof(mp));
        mp.Base.Magic    = VC7_ESCAPE_MAGIC;
        mp.Base.Version  = VC7_ESCAPE_VERSION;
        mp.Base.Op       = Vc7EscapeMpoDiag;
        mp.Base.TargetId = 0u;
        mp.SubOp         = Vc7MpoEscTestOverBudget;
        LONG st = 0;
        BOOL ok = RunVc7Escape(AdapterLuid, &mp, sizeof(mp), &st);
        char detail[128];
        sprintf(detail, "Supported=%u (expected 0), FailingPlane=%u, Rejected=%u",
                mp.TestSupported, mp.TestFailingPlane, mp.MpoCheckRejected);
        RecordResult("MPO3 Deliberate LBM Over-Budget -> Supported=FALSE",
                     ok && mp.TestSupported == 0u && mp.BadLbm == 0u && mp.BadUpm == 0u,
                     detail);

        /* Execute WP2 VideoProcessorBlt fallback on the exact same 1080p NV12 case */
        RunYuvToRgbVpCase("MPO3 Fallback -> WP2 VideoProcessorBlt (NV12)",
                          Dev, Ctx, VDev, VCtx, VCtx1,
                          DXGI_FORMAT_NV12, DXGI_FORMAT_B8G8R8A8_UNORM, 640, 360, 640, 360,
                          1, FALSE, FALSE, FALSE, NULL, NULL, NULL, NULL,
                          D3D11_VIDEO_PROCESSOR_ROTATION_IDENTITY, FALSE, FALSE, FALSE);
    }

    /* 6. Final Hard Gate Telemetry Check: HvsMpoActivePlanes >= 2, SCALER6_BAD_* == 0, ISR < 15 us, DPC < 50 us */
    {
        VC7_MPO_ESCAPE_PACKET mp;
        memset(&mp, 0, sizeof(mp));
        mp.Base.Magic   = VC7_ESCAPE_MAGIC;
        mp.Base.Version = VC7_ESCAPE_VERSION;
        mp.Base.Op      = Vc7EscapeMpoDiag;
        mp.SubOp        = Vc7MpoEscQueryTelemetry;
        LONG st = 0;
        BOOL ok = RunVc7Escape(AdapterLuid, &mp, sizeof(mp), &st);
        char detail[256];
        snprintf(detail, sizeof(detail),
                 "PeakPlanes=%u MpoFlips=%u Checks=%u Rej=%u BAD=(%u,%u,%u,%u) HdlErr=%u ISR(avg=%.1f max=%u >15=%u cpu=0x%X) MAX_DPC=%u us",
                 mp.HvsMpoPeakPlanes, mp.MpoFlips, mp.MpoCheckCalls, mp.MpoCheckRejected,
                 mp.BadCob, mp.BadLbm, mp.BadUpm, mp.BadAxi, mp.HandleError,
                 (double)(mp.Base.Reserved & 0xFFFFu) / 10.0,
                 mp.Base.MaxIsrTimeUs, (mp.Base.Reserved >> 24) & 0xFFu, (mp.Base.Reserved >> 16) & 0xFFu,
                 mp.Base.MaxDpcTimeUs);
        RecordResult("MPO3 Final Telemetry Gate (Planes>=2, BAD=0, Latency)",
                     ok &&
                     mp.HvsMpoPeakPlanes >= 2u &&
                     mp.MpoFlips > 0u &&
                     mp.BadCob == 0u && mp.BadLbm == 0u &&
                     mp.BadUpm == 0u && mp.BadAxi == 0u &&
                     mp.HandleError == 0u &&
                     CheckSteadyIsrGate(&mp.Base) &&
                     mp.Base.MaxDpcTimeUs <= 50u,
                     detail);
    }
}

/* =========================================================================
 * HEVC-WP4: WDDM Node 1 (BRCM2716) Intra Decode, Fuzz & Independent TDR Suite
 * ========================================================================= */

typedef NTSTATUS (APIENTRY *PFN_KmtOpenAdapterFromLuid)(D3DKMT_OPENADAPTERFROMLUID *);
typedef NTSTATUS (APIENTRY *PFN_KmtCloseAdapter)(const D3DKMT_CLOSEADAPTER *);
typedef NTSTATUS (APIENTRY *PFN_KmtQueryAdapterInfo)(const D3DKMT_QUERYADAPTERINFO *);
typedef NTSTATUS (APIENTRY *PFN_KmtCreateDevice)(D3DKMT_CREATEDEVICE *);
typedef NTSTATUS (APIENTRY *PFN_KmtDestroyDevice)(const D3DKMT_DESTROYDEVICE *);
typedef NTSTATUS (APIENTRY *PFN_KmtCreateContextVirtual)(D3DKMT_CREATECONTEXTVIRTUAL *);
typedef NTSTATUS (APIENTRY *PFN_KmtDestroyContext)(const D3DKMT_DESTROYCONTEXT *);
typedef NTSTATUS (APIENTRY *PFN_KmtCreateAllocation2)(D3DKMT_CREATEALLOCATION *);
typedef NTSTATUS (APIENTRY *PFN_KmtDestroyAllocation2)(const D3DKMT_DESTROYALLOCATION2 *);
typedef NTSTATUS (APIENTRY *PFN_KmtMakeResident)(D3DDDI_MAKERESIDENT *);
typedef NTSTATUS (APIENTRY *PFN_KmtEvict)(D3DKMT_EVICT *);
typedef NTSTATUS (APIENTRY *PFN_KmtLock2)(D3DKMT_LOCK2 *);
typedef NTSTATUS (APIENTRY *PFN_KmtUnlock2)(const D3DKMT_UNLOCK2 *);
typedef NTSTATUS (APIENTRY *PFN_KmtMapGpuVirtualAddress)(D3DDDI_MAPGPUVIRTUALADDRESS *);
typedef NTSTATUS (APIENTRY *PFN_KmtFreeGpuVirtualAddress)(const D3DKMT_FREEGPUVIRTUALADDRESS *);
typedef NTSTATUS (APIENTRY *PFN_KmtCreateSyncObject2)(D3DKMT_CREATESYNCHRONIZATIONOBJECT2 *);
typedef NTSTATUS (APIENTRY *PFN_KmtDestroySyncObject)(const D3DKMT_DESTROYSYNCHRONIZATIONOBJECT *);
typedef NTSTATUS (APIENTRY *PFN_KmtSubmitCommand)(const D3DKMT_SUBMITCOMMAND *);
typedef NTSTATUS (APIENTRY *PFN_KmtSignalSyncFromGpu2)(const D3DKMT_SIGNALSYNCHRONIZATIONOBJECTFROMGPU2 *);
typedef NTSTATUS (APIENTRY *PFN_KmtWaitSyncFromCpu)(const D3DKMT_WAITFORSYNCHRONIZATIONOBJECTFROMCPU *);
typedef NTSTATUS (APIENTRY *PFN_KmtEscape)(const D3DKMT_ESCAPE *);

typedef struct _VC7_KMT_API {
    HMODULE hGdi;
    PFN_KmtOpenAdapterFromLuid   OpenAdapterFromLuid;
    PFN_KmtCloseAdapter          CloseAdapter;
    PFN_KmtQueryAdapterInfo      QueryAdapterInfo;
    PFN_KmtCreateDevice          CreateDevice;
    PFN_KmtDestroyDevice         DestroyDevice;
    PFN_KmtCreateContextVirtual  CreateContextVirtual;
    PFN_KmtDestroyContext        DestroyContext;
    PFN_KmtCreateAllocation2     CreateAllocation2;
    PFN_KmtDestroyAllocation2    DestroyAllocation2;
    PFN_KmtMakeResident          MakeResident;
    PFN_KmtEvict                 Evict;
    PFN_KmtLock2                 Lock2;
    PFN_KmtUnlock2               Unlock2;
    PFN_KmtMapGpuVirtualAddress  MapGpuVa;
    PFN_KmtFreeGpuVirtualAddress FreeGpuVa;
    PFN_KmtCreateSyncObject2     CreateSyncObject2;
    PFN_KmtDestroySyncObject     DestroySyncObject;
    PFN_KmtSubmitCommand         SubmitCommand;
    PFN_KmtSignalSyncFromGpu2    SignalSyncFromGpu2;
    PFN_KmtWaitSyncFromCpu       WaitSyncFromCpu;
    PFN_KmtEscape                Escape;
} VC7_KMT_API;

static BOOL LoadVc7KmtApi(VC7_KMT_API *Api)
{
    memset(Api, 0, sizeof(*Api));
    Api->hGdi = LoadLibraryA("gdi32.dll");
    if (!Api->hGdi) return FALSE;
    Api->OpenAdapterFromLuid  = (PFN_KmtOpenAdapterFromLuid)GetProcAddress(Api->hGdi, "D3DKMTOpenAdapterFromLuid");
    Api->CloseAdapter         = (PFN_KmtCloseAdapter)GetProcAddress(Api->hGdi, "D3DKMTCloseAdapter");
    Api->QueryAdapterInfo     = (PFN_KmtQueryAdapterInfo)GetProcAddress(Api->hGdi, "D3DKMTQueryAdapterInfo");
    Api->CreateDevice         = (PFN_KmtCreateDevice)GetProcAddress(Api->hGdi, "D3DKMTCreateDevice");
    Api->DestroyDevice        = (PFN_KmtDestroyDevice)GetProcAddress(Api->hGdi, "D3DKMTDestroyDevice");
    Api->CreateContextVirtual = (PFN_KmtCreateContextVirtual)GetProcAddress(Api->hGdi, "D3DKMTCreateContextVirtual");
    Api->DestroyContext       = (PFN_KmtDestroyContext)GetProcAddress(Api->hGdi, "D3DKMTDestroyContext");
    Api->CreateAllocation2    = (PFN_KmtCreateAllocation2)GetProcAddress(Api->hGdi, "D3DKMTCreateAllocation2");
    Api->DestroyAllocation2   = (PFN_KmtDestroyAllocation2)GetProcAddress(Api->hGdi, "D3DKMTDestroyAllocation2");
    Api->MakeResident         = (PFN_KmtMakeResident)GetProcAddress(Api->hGdi, "D3DKMTMakeResident");
    Api->Evict                = (PFN_KmtEvict)GetProcAddress(Api->hGdi, "D3DKMTEvict");
    Api->Lock2                = (PFN_KmtLock2)GetProcAddress(Api->hGdi, "D3DKMTLock2");
    Api->Unlock2              = (PFN_KmtUnlock2)GetProcAddress(Api->hGdi, "D3DKMTUnlock2");
    Api->MapGpuVa             = (PFN_KmtMapGpuVirtualAddress)GetProcAddress(Api->hGdi, "D3DKMTMapGpuVirtualAddress");
    Api->FreeGpuVa            = (PFN_KmtFreeGpuVirtualAddress)GetProcAddress(Api->hGdi, "D3DKMTFreeGpuVirtualAddress");
    Api->CreateSyncObject2    = (PFN_KmtCreateSyncObject2)GetProcAddress(Api->hGdi, "D3DKMTCreateSynchronizationObject2");
    Api->DestroySyncObject    = (PFN_KmtDestroySyncObject)GetProcAddress(Api->hGdi, "D3DKMTDestroySynchronizationObject");
    Api->SubmitCommand        = (PFN_KmtSubmitCommand)GetProcAddress(Api->hGdi, "D3DKMTSubmitCommand");
    Api->SignalSyncFromGpu2   = (PFN_KmtSignalSyncFromGpu2)GetProcAddress(Api->hGdi, "D3DKMTSignalSynchronizationObjectFromGpu2");
    Api->WaitSyncFromCpu      = (PFN_KmtWaitSyncFromCpu)GetProcAddress(Api->hGdi, "D3DKMTWaitForSynchronizationObjectFromCpu");
    Api->Escape               = (PFN_KmtEscape)GetProcAddress(Api->hGdi, "D3DKMTEscape");
    return (Api->OpenAdapterFromLuid && Api->CloseAdapter && Api->QueryAdapterInfo &&
            Api->CreateDevice && Api->DestroyDevice && Api->CreateContextVirtual &&
            Api->DestroyContext && Api->CreateAllocation2 && Api->DestroyAllocation2 &&
            Api->MakeResident && Api->Evict &&
            Api->Lock2 && Api->Unlock2 && Api->MapGpuVa && Api->FreeGpuVa &&
            Api->CreateSyncObject2 && Api->DestroySyncObject && Api->SubmitCommand &&
            Api->SignalSyncFromGpu2 && Api->WaitSyncFromCpu && Api->Escape);
}

typedef struct _VC7_KMT_BUF {
    D3DKMT_HANDLE hResource;
    D3DKMT_HANDLE hAlloc;
    D3DGPU_VIRTUAL_ADDRESS GpuVa;
    void *CpuVa;
    UINT64 SizeBytes;
    UINT32 HevcSlotId;
    UINT32 ChromaOffset;
    UINT32 ColHeight;
    BOOL   IsResident;
} VC7_KMT_BUF;

static BOOL KmtWaitPagingFence(
    const VC7_KMT_API *Api, D3DKMT_HANDLE hDevice, D3DKMT_HANDLE hPagingSync, UINT64 FenceVal)
{
    if (!hPagingSync || FenceVal == 0ull) return TRUE;
    HANDLE hEvt = CreateEventW(NULL, FALSE, FALSE, NULL);
    D3DKMT_WAITFORSYNCHRONIZATIONOBJECTFROMCPU wt;
    memset(&wt, 0, sizeof(wt));
    wt.hDevice           = hDevice;
    wt.ObjectCount       = 1;
    wt.ObjectHandleArray = &hPagingSync;
    wt.FenceValueArray   = &FenceVal;
    wt.hAsyncEvent       = hEvt;
    NTSTATUS st = Api->WaitSyncFromCpu(&wt);
    if (st == 0 && hEvt != NULL) {
        if (WaitForSingleObject(hEvt, 5000) != WAIT_OBJECT_0) {
            st = (NTSTATUS)0xC00000B5L;
        }
    }
    if (hEvt) CloseHandle(hEvt);
    return (st == 0);
}

static volatile LONG g_NextHevcSlotId = 100;

static BOOL KmtCreateMappedBuf(
    const VC7_KMT_API *Api, D3DKMT_HANDLE hDevice, D3DKMT_HANDLE hPagingQueue,
    D3DKMT_HANDLE hPagingSync,
    UINT64 SizeBytes, BOOL IsSand128Dpb, UINT32 Width, UINT32 Height, UINT32 DxgiFmt, UINT16 ArraySize,
    VC7_KMT_BUF *OutBuf)
{
    memset(OutBuf, 0, sizeof(*OutBuf));
    UINT32 assignedSlot = 0u;
    VC7_ALLOC_PRIV priv;
    memset(&priv, 0, sizeof(priv));
    priv.Magic      = VC7_ALLOC_PRIV_MAGIC;
    priv.Version    = VC7_ALLOC_PRIV_VERSION;
    priv.Tier       = Vc7TierWriteCombined;
    priv.SizeBytes  = (SizeBytes + 4095ull) & ~4095ull;
    if (priv.SizeBytes == 0) priv.SizeBytes = 4096ull;
    priv.MipLevels  = 1;
    priv.ArraySize  = (ArraySize > 0) ? ArraySize : 1;
    priv.Width      = Width ? Width : (UINT32)priv.SizeBytes;
    priv.Height     = Height ? Height : 1u;
    priv.Format     = 21u; /* D3DDDIFMT_A8R8G8B8 */
    priv.DxgiFormat = DxgiFmt;
    if (IsSand128Dpb) {
        assignedSlot        = (UINT32)InterlockedIncrement(&g_NextHevcSlotId);
        priv.Flags          = VC7_ALLOC_FLAG_CONTIGUOUS_40BIT;
        priv.Layout         = 2u; /* Vc7LayoutSand128 */
        priv.TilingMode     = VC7_TILING_SAND128;
        priv.ModifierCookie = (UINT64)assignedSlot;
    } else {
        priv.Flags      = 0u;
        priv.Layout     = 0u;
        priv.TilingMode = VC7_TILING_RASTER;
    }

    D3DDDI_ALLOCATIONINFO2 ai;
    memset(&ai, 0, sizeof(ai));
    ai.pPrivateDriverData    = &priv;
    ai.PrivateDriverDataSize = sizeof(priv);

    D3DKMT_CREATEALLOCATION ca;
    memset(&ca, 0, sizeof(ca));
    ca.hDevice          = hDevice;
    ca.NumAllocations   = 1;
    ca.pAllocationInfo2 = &ai;
    NTSTATUS st = Api->CreateAllocation2(&ca);
    if (st != 0) {
        printf("  [KMT] CreateAllocation2 failed st=0x%08X\n", (unsigned)st);
        return FALSE;
    }

    OutBuf->hResource    = ca.hResource;
    OutBuf->hAlloc       = ai.hAllocation;
    OutBuf->SizeBytes    = priv.SizeBytes;
    OutBuf->HevcSlotId   = IsSand128Dpb ? assignedSlot : (UINT32)priv.ModifierCookie;
    OutBuf->ChromaOffset = priv.Plane1OffsetBytes;
    OutBuf->ColHeight    = priv.PitchBytes;

    if (!IsSand128Dpb) {
        D3DDDI_MAKERESIDENT mr;
        memset(&mr, 0, sizeof(mr));
        mr.hPagingQueue   = hPagingQueue;
        mr.NumAllocations = 1;
        mr.AllocationList = &OutBuf->hAlloc;
        st = Api->MakeResident(&mr);
        if ((st != 0 && st != 0x00000103 /* STATUS_PENDING */) ||
            (st == 0x00000103 && !KmtWaitPagingFence(Api, hDevice, hPagingSync, mr.PagingFenceValue))) {
            printf("  [KMT] MakeResident failed st=0x%08X\n", (unsigned)st);
            D3DKMT_DESTROYALLOCATION2 da;
            memset(&da, 0, sizeof(da));
            da.hDevice = hDevice;
            da.hResource = OutBuf->hResource;
            da.phAllocationList = &OutBuf->hAlloc;
            da.AllocationCount = 1;
            Api->DestroyAllocation2(&da);
            memset(OutBuf, 0, sizeof(*OutBuf));
            return FALSE;
        }
        OutBuf->IsResident = TRUE;

        D3DDDI_MAPGPUVIRTUALADDRESS map;
        memset(&map, 0, sizeof(map));
        map.hPagingQueue            = hPagingQueue;
        map.hAllocation             = OutBuf->hAlloc;
        map.SizeInPages             = priv.SizeBytes / 4096ull;
        map.Protection.Write        = 1;
        map.Protection.NoAccess     = 0;
        map.BaseAddress             = 0;
        map.MinimumAddress          = VC7_USER_GPU_VA_MIN;
        map.MaximumAddress          = VC7_USER_GPU_VA_LIMIT;
        st = Api->MapGpuVa(&map);
        if ((st != 0 && st != 0x00000103 /* STATUS_PENDING */) ||
            (st == 0x00000103 && !KmtWaitPagingFence(Api, hDevice, hPagingSync, map.PagingFenceValue))) {
            printf("  [KMT] MapGpuVirtualAddress failed st=0x%08X\n", (unsigned)st);
            D3DKMT_EVICT ev;
            memset(&ev, 0, sizeof(ev));
            ev.hDevice = hDevice;
            ev.NumAllocations = 1;
            ev.AllocationList = &OutBuf->hAlloc;
            Api->Evict(&ev);
            D3DKMT_DESTROYALLOCATION2 da;
            memset(&da, 0, sizeof(da));
            da.hDevice = hDevice;
            da.hResource = OutBuf->hResource;
            da.phAllocationList = &OutBuf->hAlloc;
            da.AllocationCount = 1;
            Api->DestroyAllocation2(&da);
            memset(OutBuf, 0, sizeof(*OutBuf));
            return FALSE;
        }
        OutBuf->GpuVa = map.VirtualAddress;

        D3DKMT_LOCK2 lk;
        memset(&lk, 0, sizeof(lk));
        lk.hDevice     = hDevice;
        lk.hAllocation = OutBuf->hAlloc;
        st = Api->Lock2(&lk);
        if (st != 0) {
            printf("  [KMT] Lock2 failed st=0x%08X\n", (unsigned)st);
            D3DKMT_EVICT ev;
            memset(&ev, 0, sizeof(ev));
            ev.hDevice = hDevice;
            ev.NumAllocations = 1;
            ev.AllocationList = &OutBuf->hAlloc;
            Api->Evict(&ev);
            D3DKMT_DESTROYALLOCATION2 da;
            memset(&da, 0, sizeof(da));
            da.hDevice = hDevice;
            da.hResource = OutBuf->hResource;
            da.phAllocationList = &OutBuf->hAlloc;
            da.AllocationCount = 1;
            Api->DestroyAllocation2(&da);
            memset(OutBuf, 0, sizeof(*OutBuf));
            return FALSE;
        }
        OutBuf->CpuVa = lk.pData;
        memset(OutBuf->CpuVa, 0, (size_t)OutBuf->SizeBytes);
    }
    return TRUE;
}

static void KmtDestroyMappedBuf(const VC7_KMT_API *Api, D3DKMT_HANDLE hDevice, VC7_KMT_BUF *Buf)
{
    if (!Buf->hAlloc) return;
    if (Buf->CpuVa) {
        D3DKMT_UNLOCK2 ul;
        memset(&ul, 0, sizeof(ul));
        ul.hDevice     = hDevice;
        ul.hAllocation = Buf->hAlloc;
        Api->Unlock2(&ul);
    }
    if (Buf->IsResident) {
        D3DKMT_EVICT ev;
        memset(&ev, 0, sizeof(ev));
        ev.hDevice        = hDevice;
        ev.NumAllocations = 1;
        ev.AllocationList = &Buf->hAlloc;
        Api->Evict(&ev);
    }
    D3DKMT_DESTROYALLOCATION2 da;
    memset(&da, 0, sizeof(da));
    da.hDevice                  = hDevice;
    da.hResource                = Buf->hResource;
    da.phAllocationList         = &Buf->hAlloc;
    da.AllocationCount          = 1;
    da.Flags.SynchronousDestroy = 1;
    Api->DestroyAllocation2(&da);
    memset(Buf, 0, sizeof(*Buf));
}

static BOOL QueryNode1Diag(
    const VC7_KMT_API *Api, D3DKMT_HANDLE hAdapter,
    ULONG SubOp, ULONG AllocSlot, ULONG Subslice, ULONG ByteOff, ULONG ByteCnt,
    VC7_NODE1_ESCAPE_PACKET *OutPkt)
{
    memset(OutPkt, 0, sizeof(*OutPkt));
    OutPkt->Base.Magic   = VC7_ESCAPE_MAGIC;
    OutPkt->Base.Version = VC7_ESCAPE_VERSION;
    OutPkt->Base.Op      = Vc7EscapeNode1Diag;
    OutPkt->SubOp        = SubOp;
    OutPkt->AllocSlot    = AllocSlot;
    OutPkt->Subslice     = Subslice;
    OutPkt->ByteOffset   = ByteOff;
    OutPkt->ByteCount    = ByteCnt;

    D3DKMT_ESCAPE esc;
    memset(&esc, 0, sizeof(esc));
    esc.hAdapter              = hAdapter;
    esc.Type                  = D3DKMT_ESCAPE_DRIVERPRIVATE;
    esc.pPrivateDriverData    = OutPkt;
    esc.PrivateDriverDataSize = sizeof(*OutPkt);
    return (Api->Escape(&esc) == 0);
}

static NTSTATUS SubmitSinglePacketAndWait(
    const VC7_KMT_API *Api, D3DKMT_HANDLE hDevice, D3DKMT_HANDLE hContext,
    D3DKMT_HANDLE hFence, volatile UINT64 *FenceCpuVa, UINT64 *NextFenceVal,
    VC7_KMT_BUF *CmdBuf, const VC7_CMD_PACKET *Pkt, BOOL WaitForFence, DWORD TimeoutMs)
{
    (void)hDevice;
    VC7_CMD_STREAM_HEADER hdr;
    hdr.Magic       = VC7_CMD_STREAM_MAGIC;
    hdr.Version     = VC7_CMD_STREAM_VERSION;
    hdr.PacketCount = 1u;
    hdr.TotalBytes  = sizeof(VC7_CMD_STREAM_HEADER) + sizeof(VC7_CMD_PACKET);
    memcpy(CmdBuf->CpuVa, &hdr, sizeof(hdr));
    memcpy((uint8_t *)CmdBuf->CpuVa + sizeof(hdr), Pkt, sizeof(*Pkt));
    MemoryBarrier();

    D3DKMT_SUBMITCOMMAND sub;
    memset(&sub, 0, sizeof(sub));
    sub.Commands             = CmdBuf->GpuVa;
    sub.CommandLength        = hdr.TotalBytes;
    sub.BroadcastContextCount = 1;
    sub.BroadcastContext[0]  = hContext;
    NTSTATUS st = Api->SubmitCommand(&sub);
    if (st != 0 || !WaitForFence) {
        return st;
    }

    UINT64 target = ++(*NextFenceVal);
    D3DKMT_SIGNALSYNCHRONIZATIONOBJECTFROMGPU2 sig;
    memset(&sig, 0, sizeof(sig));
    sig.ObjectCount           = 1;
    sig.ObjectHandleArray     = &hFence;
    sig.BroadcastContextCount = 1;
    sig.BroadcastContextArray = &hContext;
    sig.MonitoredFenceValueArray = &target;
    st = Api->SignalSyncFromGpu2(&sig);
    if (st != 0) return st;

    DWORD t0 = GetTickCount();
    while (*FenceCpuVa < target) {
        if ((GetTickCount() - t0) >= TimeoutMs) {
            return (NTSTATUS)0xC00000B5L; /* STATUS_IO_TIMEOUT */
        }
        Sleep(1);
    }
    return 0;
}

static void FillIntraPicDesc(VC7_HEVC_PIC_DESC *Pic, BOOL Is10Bit)
{
    memset(Pic, 0, sizeof(*Pic));
    Pic->Magic              = VC7_HEVC_PIC_DESC_MAGIC;
    Pic->Version            = VC7_HEVC_PIC_DESC_VERSION;
    Pic->TotalBytes         = sizeof(VC7_HEVC_PIC_DESC);
    Pic->PicFlags           = VC7_HEVC_PIC_FLAG_IS_REFERENCE;
    Pic->PicWidth           = Is10Bit ? VC7_INTRA_10BIT_W : VC7_INTRA_8BIT_W;
    Pic->PicHeight          = Is10Bit ? VC7_INTRA_10BIT_H : VC7_INTRA_8BIT_H;
    Pic->Log2MinLumaCbSize  = Is10Bit ? VC7_INTRA_10BIT_LOG2_MIN_CB : VC7_INTRA_8BIT_LOG2_MIN_CB;
    Pic->Log2MaxLumaCbSize  = Is10Bit ? VC7_INTRA_10BIT_LOG2_MAX_CB : VC7_INTRA_8BIT_LOG2_MAX_CB;
    Pic->Log2MinLumaTbSize  = Is10Bit ? VC7_INTRA_10BIT_LOG2_MIN_TB : VC7_INTRA_8BIT_LOG2_MIN_TB;
    Pic->Log2MaxLumaTbSize  = Is10Bit ? VC7_INTRA_10BIT_LOG2_MAX_TB : VC7_INTRA_8BIT_LOG2_MAX_TB;
    Pic->BitDepthLuma       = Is10Bit ? VC7_INTRA_10BIT_BITDEPTH : VC7_INTRA_8BIT_BITDEPTH;
    Pic->BitDepthChroma     = Pic->BitDepthLuma;
    Pic->MaxTransformHierarchyDepthIntra = Is10Bit ? VC7_INTRA_10BIT_MAX_TH_INTRA : VC7_INTRA_8BIT_MAX_TH_INTRA;
    Pic->MaxTransformHierarchyDepthInter = Is10Bit ? VC7_INTRA_10BIT_MAX_TH_INTER : VC7_INTRA_8BIT_MAX_TH_INTER;
    Pic->Log2MinCuQpDeltaSize = Pic->Log2MaxLumaCbSize;
    Pic->NumTileColumns     = 1;
    Pic->NumTileRows        = 1;
    Pic->CollocatedRefDpbIdx = 0xFF;
    Pic->CurrPoc            = 0;
    Pic->SliceCount         = 1;

    VC7_HEVC_SLICE_DESC *sl = &Pic->Slices[0];
    sl->BitstreamOffset  = 0;
    sl->BitstreamLength  = Is10Bit ? VC7_INTRA_10BIT_NAL_LEN : VC7_INTRA_8BIT_NAL_LEN;
    sl->CabacByteOffset  = Is10Bit ? VC7_INTRA_10BIT_CABAC_OFF : VC7_INTRA_8BIT_CABAC_OFF;
    sl->SliceSegmentAddr = 0;
    sl->Flags            = ((Is10Bit ? VC7_INTRA_10BIT_DEBLOCK_DIS : VC7_INTRA_8BIT_DEBLOCK_DIS) ? VC7_HEVC_SLICE_FLAG_DEBLOCK_DISABLED : 0u) |
                           ((Is10Bit ? VC7_INTRA_10BIT_LOOP_SLICES : VC7_INTRA_8BIT_LOOP_SLICES) ? VC7_HEVC_SLICE_FLAG_LOOP_ACROSS_SLICES : 0u);
    sl->SliceType        = 2; /* I-slice */
    sl->SliceQpY         = (CHAR)(Is10Bit ? VC7_INTRA_10BIT_SLICE_QP : VC7_INTRA_8BIT_SLICE_QP);
}

static BOOL VerifyIntraDecodeCase(
    const VC7_KMT_API *Api, D3DKMT_HANDLE hAdapter, D3DKMT_HANDLE hDevice,
    D3DKMT_HANDLE hPagingQueue, D3DKMT_HANDLE hPagingSync,
    D3DKMT_HANDLE hNode1Ctx, D3DKMT_HANDLE hNode0Ctx,
    D3DKMT_HANDLE hFence, volatile UINT64 *FenceCpuVa, UINT64 *NextFenceVal,
    VC7_KMT_BUF *CmdBuf, VC7_KMT_BUF *PicBuf, VC7_KMT_BUF *BsBuf,
    BOOL Is10Bit, BOOL TestDetileBind, const char *Label)
{
    VC7_KMT_BUF dpb;
    BOOL created = KmtCreateMappedBuf(Api, hDevice, hPagingQueue, hPagingSync, 4096, TRUE,
                                      64, 64, Is10Bit ? DXGI_FORMAT_P010 : DXGI_FORMAT_NV12, 1, &dpb);
    if (!created) {
        RecordResult(Label, FALSE, "Failed to allocate SAND128 DPB slice");
        return FALSE;
    }

    VC7_NODE1_ESCAPE_PACKET info;
    BOOL infoOk = QueryNode1Diag(Api, hAdapter, Vc7Node1EscQueryAllocInfo, dpb.HevcSlotId, 0, 0, 0, &info);
    BOOL physOk = infoOk && info.SlicePhysAddr != 0ull &&
                  (info.SlicePhysAddr & 63ull) == 0ull &&
                  info.SlicePhysAddr <= 0x3FFFFFFFFFull;
    if (!physOk) {
        char d[128];
        sprintf(d, "slot=%u phys=0x%llX infoOk=%d", dpb.HevcSlotId, (unsigned long long)info.SlicePhysAddr, infoOk);
        RecordResult(Label, FALSE, d);
        KmtDestroyMappedBuf(Api, hDevice, &dpb);
        return FALSE;
    }

    VC7_HEVC_PIC_DESC pic;
    FillIntraPicDesc(&pic, Is10Bit);
    memcpy(PicBuf->CpuVa, &pic, sizeof(pic));
    const uint8_t *nal = Is10Bit ? g_HevcIntraNal_10bit : g_HevcIntraNal_8bit;
    UINT32 nalLen      = Is10Bit ? VC7_INTRA_10BIT_NAL_LEN : VC7_INTRA_8BIT_NAL_LEN;
    memcpy(BsBuf->CpuVa, nal, nalLen);
    MemoryBarrier();

    VC7_CMD_PACKET pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.Opcode                       = Vc7CmdHevcDecode;
    pkt.SizeBytes                    = sizeof(pkt);
    pkt.u.HevcDecode.PicDescGpuVa    = PicBuf->GpuVa;
    pkt.u.HevcDecode.BitstreamGpuVa  = BsBuf->GpuVa;
    pkt.u.HevcDecode.BitstreamBytes  = nalLen;
    pkt.u.HevcDecode.PicDescBytes    = sizeof(pic);
    pkt.u.HevcDecode.OutputAllocSlot = dpb.HevcSlotId;
    pkt.u.HevcDecode.OutputSubslice  = 0;

    NTSTATUS st = SubmitSinglePacketAndWait(Api, hDevice, hNode1Ctx, hFence, FenceCpuVa, NextFenceVal,
                                            CmdBuf, &pkt, TRUE, 3000);
    if (st != 0) {
        char d[128];
        sprintf(d, "Submit/Wait failed st=0x%08X", (unsigned)st);
        RecordResult(Label, FALSE, d);
        KmtDestroyMappedBuf(Api, hDevice, &dpb);
        return FALSE;
    }

    /* Read back decoded SAND128 Luma (8192 B) and Chroma (4096 B) */
    uint8_t luma[8192];
    uint8_t chroma[4096];
    memset(luma, 0, sizeof(luma));
    memset(chroma, 0, sizeof(chroma));
    BOOL readOk = TRUE;
    for (UINT32 off = 0; off < 8192; off += 4096) {
        VC7_NODE1_ESCAPE_PACKET rd;
        if (!QueryNode1Diag(Api, hAdapter, Vc7Node1EscReadSlice, dpb.HevcSlotId, 0, off, 4096, &rd) ||
            rd.SliceBytesRead != 4096u) {
            readOk = FALSE;
            break;
        }
        memcpy(luma + off, rd.Data, 4096);
    }
    if (readOk) {
        VC7_NODE1_ESCAPE_PACKET rd;
        if (!QueryNode1Diag(Api, hAdapter, Vc7Node1EscReadSlice, dpb.HevcSlotId, 0, info.SliceChromaOffset, 4096, &rd) ||
            rd.SliceBytesRead != 4096u) {
            readOk = FALSE;
        } else {
            memcpy(chroma, rd.Data, 4096);
        }
    }

    int yMism = 0, uvMism = 0;
    int firstDiffX = -1, firstDiffY = -1, firstGot = 0, firstExp = 0;
    if (readOk) {
        if (!Is10Bit) {
            for (int y = 0; y < 64; y++) {
                for (int x = 0; x < 64; x++) {
                    int got = (int)luma[y * 128 + x];
                    int exp = (int)g_HevcIntraRefYuv_8bit[y * 64 + x];
                    if (got != exp) {
                        if (firstDiffX < 0) { firstDiffX = x; firstDiffY = y; firstGot = got; firstExp = exp; }
                        yMism++;
                    }
                }
            }
            for (int cy = 0; cy < 32; cy++) {
                for (int cx = 0; cx < 32; cx++) {
                    int gotU = (int)chroma[cy * 128 + cx * 2 + 0];
                    int gotV = (int)chroma[cy * 128 + cx * 2 + 1];
                    int expU = (int)g_HevcIntraRefYuv_8bit[4096 + cy * 32 + cx];
                    int expV = (int)g_HevcIntraRefYuv_8bit[5120 + cy * 32 + cx];
                    if (gotU != expU) uvMism++;
                    if (gotV != expV) uvMism++;
                }
            }
        } else {
            for (int y = 0; y < 64; y++) {
                const uint32_t *rowW = (const uint32_t *)(luma + y * 128);
                for (int x = 0; x < 64; x++) {
                    int got = (int)((rowW[x / 3] >> ((x % 3) * 10)) & 0x3FFu);
                    int exp = (int)g_HevcIntraRefYuv_10bit[y * 64 + x];
                    if (got != exp) {
                        if (firstDiffX < 0) { firstDiffX = x; firstDiffY = y; firstGot = got; firstExp = exp; }
                        yMism++;
                    }
                }
            }
            for (int cy = 0; cy < 32; cy++) {
                const uint32_t *rowW = (const uint32_t *)(chroma + cy * 128);
                for (int cx = 0; cx < 32; cx++) {
                    int sU = cx * 2 + 0;
                    int sV = cx * 2 + 1;
                    int gotU = (int)((rowW[sU / 3] >> ((sU % 3) * 10)) & 0x3FFu);
                    int gotV = (int)((rowW[sV / 3] >> ((sV % 3) * 10)) & 0x3FFu);
                    int expU = (int)g_HevcIntraRefYuv_10bit[4096 + cy * 32 + cx];
                    int expV = (int)g_HevcIntraRefYuv_10bit[5120 + cy * 32 + cx];
                    if (gotU != expU) uvMism++;
                    if (gotV != expV) uvMism++;
                }
            }
        }
    }

    /* Optional Node 0 Vc7CmdHevcDetileBind PTE bind + unbind test */
    BOOL bindOk = TRUE;
    if (TestDetileBind && hNode0Ctx) {
        VC7_KMT_BUF winBuf, n0Cmd;
        if (KmtCreateMappedBuf(Api, hDevice, hPagingQueue, hPagingSync, 16384, FALSE, 16384, 1, 0, 1, &winBuf) &&
            KmtCreateMappedBuf(Api, hDevice, hPagingQueue, hPagingSync, 4096, FALSE, 4096, 1, 0, 1, &n0Cmd)) {
            VC7_CMD_PACKET bp;
            memset(&bp, 0, sizeof(bp));
            bp.Opcode                          = Vc7CmdHevcDetileBind;
            bp.SizeBytes                       = sizeof(bp);
            bp.u.HevcDetileBind.TargetGpuVa    = winBuf.GpuVa;
            bp.u.HevcDetileBind.ByteLength     = 8192;
            bp.u.HevcDetileBind.SourceAllocSlot = dpb.HevcSlotId;
            bp.u.HevcDetileBind.SourceSubslice = 0;
            bp.u.HevcDetileBind.SourceByteOffset = 0;
            bp.u.HevcDetileBind.BindFlags      = VC7_HEVC_BIND_FLAG_READONLY;
            NTSTATUS bst1 = SubmitSinglePacketAndWait(Api, hDevice, hNode0Ctx, hFence, FenceCpuVa, NextFenceVal,
                                                      &n0Cmd, &bp, TRUE, 2000);
            bp.u.HevcDetileBind.BindFlags      = VC7_HEVC_BIND_FLAG_UNBIND;
            NTSTATUS bst2 = SubmitSinglePacketAndWait(Api, hDevice, hNode0Ctx, hFence, FenceCpuVa, NextFenceVal,
                                                      &n0Cmd, &bp, TRUE, 2000);
            bindOk = (bst1 == 0 && bst2 == 0);
            KmtDestroyMappedBuf(Api, hDevice, &n0Cmd);
            KmtDestroyMappedBuf(Api, hDevice, &winBuf);
        } else {
            bindOk = FALSE;
        }
    }

    VC7_NODE1_ESCAPE_PACKET tel;
    QueryNode1Diag(Api, hAdapter, Vc7Node1EscQueryTelemetry, 0, 0, 0, 0, &tel);

    KmtDestroyMappedBuf(Api, hDevice, &dpb);

    BOOL ok = readOk && (yMism == 0) && (uvMism == 0) && bindOk && (tel.MmuFaultCount == 0ull);
    char detail[256];
    sprintf(detail, "phys=0x%llX Y_mism=%d/4096 UV_mism=%d/2048 ctb=%u p1St=0x%X clk=%uMHz bind=%d first=(%d,%d:%d!=%d)",
            (unsigned long long)info.SlicePhysAddr, yMism, uvMism, tel.Node1LastCtbCount,
            tel.Node1LastP1Status, tel.HevcClockHz / 1000000u, bindOk ? 1 : 0,
            firstDiffX, firstDiffY, firstGot, firstExp);
    RecordResult(Label, ok, detail);
    return ok;
}

typedef struct _VC7_NODE1_KMT_ENV {
    VC7_KMT_API   Api;
    D3DKMT_HANDLE hAdapter;
    D3DKMT_HANDLE hDevice;
    D3DKMT_HANDLE hPagingQueue;
    D3DKMT_HANDLE hPagingSync;
    D3DKMT_HANDLE hNode0Ctx;
    D3DKMT_HANDLE hNode1Ctx;
    D3DKMT_HANDLE hFence;
    volatile UINT64 *FenceCpuVa;
    UINT64        NextFenceVal;
    VC7_KMT_BUF   CmdBuf;
    VC7_KMT_BUF   PicBuf;
    VC7_KMT_BUF   BsBuf;
} VC7_NODE1_KMT_ENV;

static BOOL InitNode1KmtEnv(LUID AdapterLuid, BOOL CreateNode1Ctx, VC7_NODE1_KMT_ENV *Env)
{
    memset(Env, 0, sizeof(*Env));
    if (!LoadVc7KmtApi(&Env->Api)) return FALSE;

    D3DKMT_OPENADAPTERFROMLUID oa;
    memset(&oa, 0, sizeof(oa));
    oa.AdapterLuid = AdapterLuid;
    if (Env->Api.OpenAdapterFromLuid(&oa) != 0) return FALSE;
    Env->hAdapter = oa.hAdapter;

    D3DKMT_CREATEDEVICE cd;
    memset(&cd, 0, sizeof(cd));
    cd.hAdapter = Env->hAdapter;
    if (Env->Api.CreateDevice(&cd) != 0) return FALSE;
    Env->hDevice = cd.hDevice;

    /* Create paging queue via D3DKMTCreatePagingQueue */
    typedef NTSTATUS (APIENTRY *PFN_CreatePQ)(D3DKMT_CREATEPAGINGQUEUE *);
    PFN_CreatePQ fnPq = (PFN_CreatePQ)GetProcAddress(Env->Api.hGdi, "D3DKMTCreatePagingQueue");
    if (!fnPq) return FALSE;
    D3DKMT_CREATEPAGINGQUEUE pq;
    memset(&pq, 0, sizeof(pq));
    pq.hDevice  = Env->hDevice;
    pq.Priority = D3DDDI_PAGINGQUEUE_PRIORITY_NORMAL;
    if (fnPq(&pq) != 0) return FALSE;
    Env->hPagingQueue = pq.hPagingQueue;
    Env->hPagingSync  = pq.hSyncObject;

    D3DKMT_CREATESYNCHRONIZATIONOBJECT2 cs;
    memset(&cs, 0, sizeof(cs));
    cs.hDevice = Env->hDevice;
    cs.Info.Type = D3DDDI_MONITORED_FENCE;
    cs.Info.MonitoredFence.InitialFenceValue = 0;
    if (Env->Api.CreateSyncObject2(&cs) != 0) return FALSE;
    Env->hFence     = cs.hSyncObject;
    Env->FenceCpuVa = (volatile UINT64 *)cs.Info.MonitoredFence.FenceValueCPUVirtualAddress;

    /* Node 0 virtual context */
    {
        VC7_CONTEXT_PRIV cpriv = { VC7_CTX_PRIV_MAGIC, VC7_CTX_PRIV_VERSION, VC7_ENGINE_MASK_V3D, 0u };
        D3DKMT_CREATECONTEXTVIRTUAL cc;
        memset(&cc, 0, sizeof(cc));
        cc.hDevice               = Env->hDevice;
        cc.NodeOrdinal           = VC7_NODE_V3D;
        cc.EngineAffinity        = VC7_ENGINE_MASK_V3D;
        cc.pPrivateDriverData    = &cpriv;
        cc.PrivateDriverDataSize = sizeof(cpriv);
        if (Env->Api.CreateContextVirtual(&cc) != 0) return FALSE;
        Env->hNode0Ctx = cc.hContext;
    }

    if (CreateNode1Ctx) {
        VC7_CONTEXT_PRIV cpriv = { VC7_CTX_PRIV_MAGIC, VC7_CTX_PRIV_VERSION, VC7_ENGINE_MASK_HEVC, 2u };
        D3DKMT_CREATECONTEXTVIRTUAL cc;
        memset(&cc, 0, sizeof(cc));
        cc.hDevice               = Env->hDevice;
        cc.NodeOrdinal           = VC7_NODE_HEVC;
        cc.EngineAffinity        = 1u;
        cc.pPrivateDriverData    = &cpriv;
        cc.PrivateDriverDataSize = sizeof(cpriv);
        if (Env->Api.CreateContextVirtual(&cc) != 0) return FALSE;
        Env->hNode1Ctx = cc.hContext;
    }

    if (!KmtCreateMappedBuf(&Env->Api, Env->hDevice, Env->hPagingQueue, Env->hPagingSync, 16384, FALSE, 16384, 1, 0, 1, &Env->CmdBuf) ||
        !KmtCreateMappedBuf(&Env->Api, Env->hDevice, Env->hPagingQueue, Env->hPagingSync, 65536, FALSE, 65536, 1, 0, 1, &Env->PicBuf) ||
        !KmtCreateMappedBuf(&Env->Api, Env->hDevice, Env->hPagingQueue, Env->hPagingSync, 65536, FALSE, 65536, 1, 0, 1, &Env->BsBuf)) {
        return FALSE;
    }
    return TRUE;
}

static void DestroyNode1KmtEnv(VC7_NODE1_KMT_ENV *Env)
{
    if (!Env->Api.hGdi) return;
    KmtDestroyMappedBuf(&Env->Api, Env->hDevice, &Env->BsBuf);
    KmtDestroyMappedBuf(&Env->Api, Env->hDevice, &Env->PicBuf);
    KmtDestroyMappedBuf(&Env->Api, Env->hDevice, &Env->CmdBuf);
    if (Env->hNode1Ctx) { D3DKMT_DESTROYCONTEXT dc = { Env->hNode1Ctx }; Env->Api.DestroyContext(&dc); }
    if (Env->hNode0Ctx) { D3DKMT_DESTROYCONTEXT dc = { Env->hNode0Ctx }; Env->Api.DestroyContext(&dc); }
    if (Env->hFence) { D3DKMT_DESTROYSYNCHRONIZATIONOBJECT ds = { Env->hFence }; Env->Api.DestroySyncObject(&ds); }
    if (Env->hPagingQueue) {
        typedef NTSTATUS (APIENTRY *PFN_DestroyPQ)(D3DDDI_DESTROYPAGINGQUEUE *);
        PFN_DestroyPQ fnDPq = (PFN_DestroyPQ)GetProcAddress(Env->Api.hGdi, "D3DKMTDestroyPagingQueue");
        if (fnDPq) { D3DDDI_DESTROYPAGINGQUEUE dpq = { Env->hPagingQueue }; fnDPq(&dpq); }
    }
    if (Env->hDevice) { D3DKMT_DESTROYDEVICE dd = { Env->hDevice }; Env->Api.DestroyDevice(&dd); }
    if (Env->hAdapter) { D3DKMT_CLOSEADAPTER ca = { Env->hAdapter }; Env->Api.CloseAdapter(&ca); }
}

static void RunNode1IntraSuite(LUID AdapterLuid)
{
    (void)EnableLoadDriverPrivilege();
    VC7_NODE1_KMT_ENV env;
    if (!InitNode1KmtEnv(AdapterLuid, FALSE, &env)) {
        RecordResult("Node1 KMT Environment Init", FALSE, "D3DKMT init failed");
        return;
    }

    /* Reset ISR/DPC peak latency counters after boot/init so steady-state Node 1 execution is measured */
    {
        VC7_ESCAPE_PACKET rst;
        memset(&rst, 0, sizeof(rst));
        rst.Magic   = VC7_ESCAPE_MAGIC;
        rst.Version = VC7_ESCAPE_VERSION;
        rst.Op      = Vc7EscapeResetCounters;
        LONG rstSt  = 0;
        (void)RunVc7Escape(AdapterLuid, &rst, sizeof(rst), &rstSt);
    }

    /* 1. Verify VC7_UMD_ADAPTER_INFO advertises ActiveNodeCount == 2 & VC7_FEAT_HEVC_NODE1 */
    {
        VC7_UMD_ADAPTER_INFO uInfo;
        memset(&uInfo, 0, sizeof(uInfo));
        D3DKMT_QUERYADAPTERINFO qa;
        memset(&qa, 0, sizeof(qa));
        qa.hAdapter              = env.hAdapter;
        qa.Type                  = KMTQAITYPE_UMDRIVERPRIVATE;
        qa.pPrivateDriverData    = &uInfo;
        qa.PrivateDriverDataSize = sizeof(uInfo);
        NTSTATUS st = env.Api.QueryAdapterInfo(&qa);
        char d[160];
        sprintf(d, "st=0x%X Nodes=%u Feat=0x%X sizeof(CMD)=%zu sizeof(ALLOC)=%zu sizeof(INFO)=%zu",
                (unsigned)st, uInfo.ActiveNodeCount, uInfo.FeatureFlags,
                sizeof(VC7_CMD_PACKET), sizeof(VC7_ALLOC_PRIV), sizeof(VC7_UMD_ADAPTER_INFO));
        RecordResult("Node1 AdapterInfo (ActiveNodeCount=2, FEAT_HEVC)",
                     st == 0 && uInfo.ActiveNodeCount == 2u &&
                     (uInfo.FeatureFlags & VC7_FEAT_HEVC_NODE1) != 0u &&
                     sizeof(VC7_CMD_PACKET) == 96 && sizeof(VC7_ALLOC_PRIV) == 96 &&
                     sizeof(VC7_UMD_ADAPTER_INFO) == 128,
                     d);
    }

    /* 2. Verify 0 B boot carveout BEFORE creating Node 1 context */
    {
        VC7_NODE1_ESCAPE_PACKET tel;
        BOOL ok = QueryNode1Diag(&env.Api, env.hAdapter, Vc7Node1EscQueryTelemetry, 0, 0, 0, 0, &tel);
        char d[160];
        sprintf(d, "Ready=%u Ctx=%u Slices=%u AllocB=%llu ScratchB=%llu",
                tel.Node1Ready, tel.HevcContextCount, tel.HevcActiveSlices,
                (unsigned long long)tel.HevcAllocatedBytes, (unsigned long long)tel.HevcScratchBytes);
        RecordResult("Node1 Pre-Context Idle RAM == 0 B (0 Carveout)",
                     ok && tel.Node1Ready == 1u && tel.HevcContextCount == 0u &&
                     tel.HevcActiveSlices == 0u && tel.HevcAllocatedBytes == 0ull &&
                     tel.HevcScratchBytes == 0ull,
                     d);
    }

    /* 3. Create Node 1 context & verify lazy 32 MB PU/COEFF scratch allocation */
    {
        VC7_CONTEXT_PRIV cpriv = { VC7_CTX_PRIV_MAGIC, VC7_CTX_PRIV_VERSION, VC7_ENGINE_MASK_HEVC, 2u };
        D3DKMT_CREATECONTEXTVIRTUAL cc;
        memset(&cc, 0, sizeof(cc));
        cc.hDevice               = env.hDevice;
        cc.NodeOrdinal           = VC7_NODE_HEVC;
        cc.EngineAffinity        = 1u;
        cc.pPrivateDriverData    = &cpriv;
        cc.PrivateDriverDataSize = sizeof(cpriv);
        NTSTATUS st = env.Api.CreateContextVirtual(&cc);
        env.hNode1Ctx = (st == 0) ? cc.hContext : 0;

        VC7_NODE1_ESCAPE_PACKET tel;
        QueryNode1Diag(&env.Api, env.hAdapter, Vc7Node1EscQueryTelemetry, 0, 0, 0, 0, &tel);
        char d[160];
        sprintf(d, "st=0x%X hCtx=0x%X Scratch=%llu MB BS=%llu MB Ctx=%u",
                (unsigned)st, env.hNode1Ctx,
                (unsigned long long)(tel.HevcScratchBytes >> 20),
                (unsigned long long)(tel.HevcBitstreamBytes >> 20),
                tel.HevcContextCount);
        RecordResult("Node1 Context Create + Lazy Tiered PU/COEFF/BS Scratch",
                     st == 0 && env.hNode1Ctx != 0 &&
                     tel.HevcScratchBytes >= (12ull * 1024ull * 1024ull) &&
                     tel.HevcBitstreamBytes >= (2ull * 1024ull * 1024ull) &&
                     tel.HevcContextCount == 1u,
                     d);
    }

    if (env.hNode1Ctx) {
        /* 4. Live 8-bit Main 64x64 Intra Decode + Node 0 DetileBind */
        VerifyIntraDecodeCase(&env.Api, env.hAdapter, env.hDevice, env.hPagingQueue, env.hPagingSync,
                              env.hNode1Ctx, env.hNode0Ctx, env.hFence, env.FenceCpuVa, &env.NextFenceVal,
                              &env.CmdBuf, &env.PicBuf, &env.BsBuf,
                              FALSE, TRUE, "Node1 Live 8-bit NV12 SAND128 Intra + DetileBind");

        /* 5. Live 10-bit Main10 64x64 Intra Decode */
        VerifyIntraDecodeCase(&env.Api, env.hAdapter, env.hDevice, env.hPagingQueue, env.hPagingSync,
                              env.hNode1Ctx, env.hNode0Ctx, env.hFence, env.FenceCpuVa, &env.NextFenceVal,
                              &env.CmdBuf, &env.PicBuf, &env.BsBuf,
                              TRUE, FALSE, "Node1 Live 10-bit P030 SAND128 Intra Decode");

        /* Destroy Node 1 context & verify 100% scratch/DPB freed */
        D3DKMT_DESTROYCONTEXT dc = { env.hNode1Ctx };
        env.Api.DestroyContext(&dc);
        env.hNode1Ctx = 0;

        VC7_NODE1_ESCAPE_PACKET tel;
        BOOL ok = QueryNode1Diag(&env.Api, env.hAdapter, Vc7Node1EscQueryTelemetry, 0, 0, 0, 0, &tel);
        for (int tries = 0; tries < 40 && ok && (tel.HevcActiveSlices != 0u || tel.HevcScratchBytes != 0ull); tries++) {
            Sleep(5);
            ok = QueryNode1Diag(&env.Api, env.hAdapter, Vc7Node1EscQueryTelemetry, 0, 0, 0, 0, &tel);
        }
        char d[240];
        snprintf(d, sizeof(d),
                 "Ctx=%u Slices=%u AllocB=%llu ScratchB=%llu Frames=%llu ISR(avg=%.1f max=%u >15=%u) MAX_DPC=%u us MMUFaults=%llu",
                 tel.HevcContextCount, tel.HevcActiveSlices,
                 (unsigned long long)tel.HevcAllocatedBytes, (unsigned long long)tel.HevcScratchBytes,
                 (unsigned long long)tel.Node1FramesDecoded,
                 (double)(tel.Base.Reserved & 0xFFFFu) / 10.0,
                 tel.Base.MaxIsrTimeUs, (tel.Base.Reserved >> 24) & 0xFFu,
                 tel.Base.MaxDpcTimeUs,
                 (unsigned long long)tel.MmuFaultCount);
        RecordResult("Node1 Teardown 0 Leaks + Latency Gate (<=15/<=50 us)",
                     ok && tel.HevcContextCount == 0u && tel.HevcActiveSlices == 0u &&
                     tel.HevcAllocatedBytes == 0ull && tel.HevcScratchBytes == 0ull &&
                     CheckSteadyIsrGate(&tel.Base) && tel.Base.MaxDpcTimeUs <= 50u &&
                     tel.MmuFaultCount == 0ull,
                     d);
    }

    DestroyNode1KmtEnv(&env);
}

static void RunNode1FuzzSuite(LUID AdapterLuid)
{
    VC7_NODE1_KMT_ENV env;
    if (!InitNode1KmtEnv(AdapterLuid, TRUE, &env)) {
        RecordResult("Node1 Fuzz KMT Init", FALSE, "D3DKMT init failed");
        return;
    }

    VC7_KMT_BUF dpb;
    if (!KmtCreateMappedBuf(&env.Api, env.hDevice, env.hPagingQueue, env.hPagingSync, 4096, TRUE, 64, 64, DXGI_FORMAT_NV12, 1, &dpb)) {
        RecordResult("Node1 Fuzz DPB Alloc", FALSE, "Failed");
        DestroyNode1KmtEnv(&env);
        return;
    }

    VC7_HEVC_PIC_DESC validPic;
    FillIntraPicDesc(&validPic, FALSE);
    memcpy(env.PicBuf.CpuVa, &validPic, sizeof(validPic));
    memcpy(env.BsBuf.CpuVa, g_HevcIntraNal_8bit, VC7_INTRA_8BIT_NAL_LEN);

    int totalCases = 0, rejectedCases = 0;

    /* A. Wrong-node rejections: HevcDecode on Node 0; 3D/kernel opcodes on Node 1 */
    {
        VC7_CMD_PACKET p;
        memset(&p, 0, sizeof(p));
        p.Opcode                       = Vc7CmdHevcDecode;
        p.SizeBytes                    = sizeof(p);
        p.u.HevcDecode.PicDescGpuVa    = env.PicBuf.GpuVa;
        p.u.HevcDecode.BitstreamGpuVa  = env.BsBuf.GpuVa;
        p.u.HevcDecode.BitstreamBytes  = VC7_INTRA_8BIT_NAL_LEN;
        p.u.HevcDecode.PicDescBytes    = sizeof(validPic);
        p.u.HevcDecode.OutputAllocSlot = dpb.HevcSlotId;
        NTSTATUS st = SubmitSinglePacketAndWait(&env.Api, env.hDevice, env.hNode0Ctx, env.hFence,
                                                env.FenceCpuVa, &env.NextFenceVal, &env.CmdBuf, &p, FALSE, 0);
        totalCases++;
        if (st != 0) rejectedCases++;
        char d[64];
        sprintf(d, "st=0x%08X (expected != 0)", (unsigned)st);
        RecordResult("Fuzz: Vc7CmdHevcDecode rejected on Node 0", st != 0, d);
    }

    {
        static const ULONG kBadNode1Ops[] = {
            Vc7CmdTfuBlit, Vc7CmdFill32, Vc7CmdCsdDispatch, Vc7CmdClSubmit,
            Vc7CmdGdiOp, Vc7CmdPagingCopy, Vc7CmdPagingFill, Vc7CmdSignalFence,
            Vc7CmdTimestamp, Vc7CmdHevcDetileBind, 99u
        };
        int subRej = 0;
        for (size_t i = 0; i < sizeof(kBadNode1Ops) / sizeof(kBadNode1Ops[0]); i++) {
            VC7_CMD_PACKET p;
            memset(&p, 0, sizeof(p));
            p.Opcode    = kBadNode1Ops[i];
            p.SizeBytes = sizeof(p);
            NTSTATUS st = SubmitSinglePacketAndWait(&env.Api, env.hDevice, env.hNode1Ctx, env.hFence,
                                                    env.FenceCpuVa, &env.NextFenceVal, &env.CmdBuf, &p, FALSE, 0);
            totalCases++;
            if (st != 0) { rejectedCases++; subRej++; }
        }
        char d[64];
        sprintf(d, "%d/%zu wrong-node opcodes rejected", subRej, sizeof(kBadNode1Ops) / sizeof(kBadNode1Ops[0]));
        RecordResult("Fuzz: All 3D/Kernel opcodes rejected on Node 1",
                     subRej == (int)(sizeof(kBadNode1Ops) / sizeof(kBadNode1Ops[0])), d);
    }

    /* B. Hostile VC7_HEVC_PIC_DESC / slice / VA / overflow mutations */
    for (int m = 0; m < 16; m++) {
        VC7_HEVC_PIC_DESC bad = validPic;
        VC7_CMD_PACKET p;
        memset(&p, 0, sizeof(p));
        p.Opcode                       = Vc7CmdHevcDecode;
        p.SizeBytes                    = sizeof(p);
        p.u.HevcDecode.PicDescGpuVa    = env.PicBuf.GpuVa;
        p.u.HevcDecode.BitstreamGpuVa  = env.BsBuf.GpuVa;
        p.u.HevcDecode.BitstreamBytes  = VC7_INTRA_8BIT_NAL_LEN;
        p.u.HevcDecode.PicDescBytes    = sizeof(bad);
        p.u.HevcDecode.OutputAllocSlot = dpb.HevcSlotId;
        p.u.HevcDecode.OutputSubslice  = 0;

        switch (m) {
        case 0:  bad.Magic = 0xDEADBEEFu; break;
        case 1:  bad.Version = 99u; break;
        case 2:  p.u.HevcDecode.PicDescBytes = 16u; break;
        case 3:  p.u.HevcDecode.PicDescGpuVa = 0x70000000ull; break;
        case 4:  p.u.HevcDecode.BitstreamGpuVa = 0x70000000ull; break;
        case 5:  p.u.HevcDecode.BitstreamBytes = 0u; break;
        case 6:  p.u.HevcDecode.BitstreamBytes = 32u * 1024u * 1024u; break;
        case 7:  bad.SliceCount = 0u; break;
        case 8:  bad.SliceCount = VC7_HEVC_MAX_SLICES + 1u; break;
        case 9:  bad.PicWidth = 17u; break;
        case 10: bad.BitDepthLuma = 9u; bad.BitDepthChroma = 9u; break;
        case 11: p.u.HevcDecode.OutputAllocSlot = 0x0BADF00Du; break;
        case 12: p.u.HevcDecode.OutputSubslice = 1u; break; /* ArraySize == 1 */
        case 13: bad.Slices[0].BitstreamOffset = 0xFFFFFFF0u; bad.Slices[0].BitstreamLength = 0x20u; break;
        case 14: bad.Slices[0].CabacByteOffset = bad.Slices[0].BitstreamLength; break;
        case 15: bad.Slices[0].SliceType = 1; bad.Slices[0].NumRefIdxL0Active = 1; bad.Slices[0].RefIdxL0[0] = 0; break; /* Unbound ref 0 */
        }

        memcpy(env.PicBuf.CpuVa, &bad, sizeof(bad));
        MemoryBarrier();
        NTSTATUS st = SubmitSinglePacketAndWait(&env.Api, env.hDevice, env.hNode1Ctx, env.hFence,
                                                env.FenceCpuVa, &env.NextFenceVal, &env.CmdBuf, &p, FALSE, 0);
        totalCases++;
        if (st != 0) rejectedCases++;
    }

    {
        char d[96];
        sprintf(d, "%d/%d hostile submissions rejected cleanly", rejectedCases, totalCases);
        RecordResult("Fuzz: 100% Hostile PicDesc/Slice/Overflow Rejected",
                     rejectedCases == totalCases, d);
    }

    KmtDestroyMappedBuf(&env.Api, env.hDevice, &dpb);
    DestroyNode1KmtEnv(&env);
}

typedef struct _VC7_NODE0_LOAD_CTX {
    ID3D11Device        *Dev;
    ID3D11DeviceContext *Ctx;
    volatile LONG        StopFlag;
    volatile LONG        FramesDone;
    volatile LONG        Errors;
} VC7_NODE0_LOAD_CTX;

static DWORD WINAPI Node0Continuous3dThread(LPVOID Param)
{
    VC7_NODE0_LOAD_CTX *lc = (VC7_NODE0_LOAD_CTX *)Param;
    D3D11_TEXTURE2D_DESC td;
    memset(&td, 0, sizeof(td));
    td.Width            = 256;
    td.Height           = 256;
    td.MipLevels        = 1;
    td.ArraySize        = 1;
    td.Format           = DXGI_FORMAT_B8G8R8A8_UNORM;
    td.SampleDesc.Count = 1;
    td.Usage            = D3D11_USAGE_DEFAULT;
    td.BindFlags        = D3D11_BIND_RENDER_TARGET;

    ID3D11Texture2D *rt = NULL;
    ID3D11RenderTargetView *rtv = NULL;
    if (FAILED(ID3D11Device_CreateTexture2D(lc->Dev, &td, NULL, &rt)) ||
        FAILED(ID3D11Device_CreateRenderTargetView(lc->Dev, (ID3D11Resource *)rt, NULL, &rtv))) {
        InterlockedIncrement(&lc->Errors);
        if (rt) ID3D11Texture2D_Release(rt);
        return 1;
    }

    UINT frame = 0;
    while (InterlockedCompareExchange(&lc->StopFlag, 0, 0) == 0) {
        FLOAT col[4] = { (FLOAT)((frame & 0xFF) / 255.0f), 0.25f, 0.75f, 1.0f };
        ID3D11DeviceContext_ClearRenderTargetView(lc->Ctx, rtv, col);
        ID3D11DeviceContext_Flush(lc->Ctx);
        if (FAILED(ID3D11Device_GetDeviceRemovedReason(lc->Dev))) {
            InterlockedIncrement(&lc->Errors);
            break;
        }
        InterlockedIncrement(&lc->FramesDone);
        frame++;
        Sleep(8);
    }

    ID3D11RenderTargetView_Release(rtv);
    ID3D11Texture2D_Release(rt);
    return 0;
}

static int RunNode1TdrOne(LUID AdapterLuid, int Iter)
{
    VC7_NODE1_KMT_ENV env;
    if (!InitNode1KmtEnv(AdapterLuid, TRUE, &env)) {
        return 1;
    }

    VC7_NODE1_ESCAPE_PACKET beforeTel, afterTel;
    QueryNode1Diag(&env.Api, env.hAdapter, Vc7Node1EscQueryTelemetry, 0, 0, 0, 0, &beforeTel);

    VC7_CMD_PACKET hangPkt;
    memset(&hangPkt, 0, sizeof(hangPkt));
    hangPkt.Opcode                = Vc7CmdTestHang;
    hangPkt.SizeBytes             = sizeof(hangPkt);
    hangPkt.u.TestHang.DurationMs = 3000u;
    hangPkt.u.TestHang.Cookie     = 0x48455643u + (ULONG)Iter;

    NTSTATUS stSub = SubmitSinglePacketAndWait(&env.Api, env.hDevice, env.hNode1Ctx, env.hFence,
                                               env.FenceCpuVa, &env.NextFenceVal, &env.CmdBuf, &hangPkt, FALSE, 0);
    if (stSub != 0) {
        printf("  [TDR_DIAG] Submit(Vc7CmdTestHang) returned st=0x%08X (ensure AllowTdrFaultInject=1)\n", (unsigned)stSub);
        DestroyNode1KmtEnv(&env);
        return 1;
    }

    BOOL didReset = FALSE;
    DWORD t0 = GetTickCount();
    while ((GetTickCount() - t0) < 10000u) {
        Sleep(100);
        QueryNode1Diag(&env.Api, env.hAdapter, Vc7Node1EscQueryTelemetry, 0, 0, 0, 0, &afterTel);
        if (afterTel.Node1TdrResetCount > beforeTel.Node1TdrResetCount) {
            didReset = TRUE;
            break;
        }
    }

    DestroyNode1KmtEnv(&env);
    return didReset ? 0 : 1;
}

static void RunNode1TdrSuite(LUID AdapterLuid, ID3D11Device *Dev, ID3D11DeviceContext *Ctx, int Iterations)
{
    (void)EnableLoadDriverPrivilege();
    if (Iterations < 1) Iterations = 1;
    if (Iterations > 20) Iterations = 20;

    WCHAR exePath[MAX_PATH];
    if (GetModuleFileNameW(NULL, exePath, MAX_PATH) == 0) {
        RecordResult("Node1 TDR GetModuleFileNameW", FALSE, "Failed");
        return;
    }

    {
        VC7_ESCAPE_PACKET rst;
        memset(&rst, 0, sizeof(rst));
        rst.Magic   = VC7_ESCAPE_MAGIC;
        rst.Version = VC7_ESCAPE_VERSION;
        rst.Op      = Vc7EscapeResetCounters;
        LONG rstSt  = 0;
        (void)RunVc7Escape(AdapterLuid, &rst, sizeof(rst), &rstSt);
    }

    VC7_NODE0_LOAD_CTX loadCtx;
    memset(&loadCtx, 0, sizeof(loadCtx));
    loadCtx.Dev = Dev;
    loadCtx.Ctx = Ctx;
    HANDLE hThread = CreateThread(NULL, 0, Node0Continuous3dThread, &loadCtx, 0, NULL);

    VC7_NODE1_KMT_ENV env;
    if (!InitNode1KmtEnv(AdapterLuid, TRUE, &env)) {
        InterlockedExchange(&loadCtx.StopFlag, 1);
        if (hThread) { WaitForSingleObject(hThread, 5000); CloseHandle(hThread); }
        RecordResult("Node1 TDR KMT Init", FALSE, "D3DKMT init failed");
        return;
    }

    VC7_NODE1_ESCAPE_PACKET tel0;
    QueryNode1Diag(&env.Api, env.hAdapter, Vc7Node1EscQueryTelemetry, 0, 0, 0, 0, &tel0);
    ULONG baseN1Tdr = tel0.Node1TdrResetCount;
    ULONG baseN0Tdr = tel0.Node0TdrResetCount;

    int recovered = 0;
    int postDecodeOk = 0;

    for (int iter = 0; iter < Iterations; iter++) {
        /* Spawn isolated child process to hang Node 1 so Windows VidSch 3-strike per-process TDR throttle never blocks parent */
        WCHAR cmdLine[MAX_PATH + 64];
        STARTUPINFOW si;
        PROCESS_INFORMATION pi;
        DWORD childExit = 1;
        memset(&si, 0, sizeof(si));
        si.cb = sizeof(si);
        memset(&pi, 0, sizeof(pi));
        _snwprintf(cmdLine, (sizeof(cmdLine) / sizeof(cmdLine[0])) - 1, L"\"%ls\" test-node1-tdr-one %d", exePath, iter);
        cmdLine[(sizeof(cmdLine) / sizeof(cmdLine[0])) - 1] = 0;

        if (CreateProcessW(exePath, cmdLine, NULL, NULL, FALSE, 0, NULL, NULL, &si, &pi)) {
            if (WaitForSingleObject(pi.hProcess, 20000) == WAIT_OBJECT_0) {
                GetExitCodeProcess(pi.hProcess, &childExit);
            } else {
                TerminateProcess(pi.hProcess, 1);
            }
            CloseHandle(pi.hThread);
            CloseHandle(pi.hProcess);
        }

        if (childExit == 0) {
            recovered++;
        }

        /* Prove live BRCM2716 silicon decode recovers immediately after Node 1 TDR reset */
        char lbl[96];
        sprintf(lbl, "Node1 TDR %d/%d Post-Reset Live 8-bit Decode", iter + 1, Iterations);
        if (VerifyIntraDecodeCase(&env.Api, env.hAdapter, env.hDevice, env.hPagingQueue, env.hPagingSync,
                                  env.hNode1Ctx, env.hNode0Ctx, env.hFence, env.FenceCpuVa, &env.NextFenceVal,
                                  &env.CmdBuf, &env.PicBuf, &env.BsBuf, FALSE, FALSE, lbl)) {
            postDecodeOk++;
        }
    }

    VC7_NODE1_ESCAPE_PACKET telStorm;
    QueryNode1Diag(&env.Api, env.hAdapter, Vc7Node1EscQueryTelemetry, 0, 0, 0, 0, &telStorm);

    /* Measure post-TDR steady-state simultaneous Node 0 3D + Node 1 HEVC decode ISR/DPC latency */
    {
        VC7_ESCAPE_PACKET rst;
        memset(&rst, 0, sizeof(rst));
        rst.Magic   = VC7_ESCAPE_MAGIC;
        rst.Version = VC7_ESCAPE_VERSION;
        rst.Op      = Vc7EscapeResetCounters;
        LONG rstSt  = 0;
        (void)RunVc7Escape(AdapterLuid, &rst, sizeof(rst), &rstSt);
    }
    BOOL postSteadyOk =
        VerifyIntraDecodeCase(&env.Api, env.hAdapter, env.hDevice, env.hPagingQueue, env.hPagingSync,
                              env.hNode1Ctx, env.hNode0Ctx, env.hFence, env.FenceCpuVa, &env.NextFenceVal,
                              &env.CmdBuf, &env.PicBuf, &env.BsBuf, FALSE, TRUE,
                              "Node1 Post-TDR Concurrent 3D + 8-bit Decode") &&
        VerifyIntraDecodeCase(&env.Api, env.hAdapter, env.hDevice, env.hPagingQueue, env.hPagingSync,
                              env.hNode1Ctx, env.hNode0Ctx, env.hFence, env.FenceCpuVa, &env.NextFenceVal,
                              &env.CmdBuf, &env.PicBuf, &env.BsBuf, TRUE, FALSE,
                              "Node1 Post-TDR Concurrent 3D + 10-bit Decode");

    InterlockedExchange(&loadCtx.StopFlag, 1);
    if (hThread) {
        WaitForSingleObject(hThread, 5000);
        CloseHandle(hThread);
    }

    VC7_NODE1_ESCAPE_PACKET telEnd;
    QueryNode1Diag(&env.Api, env.hAdapter, Vc7Node1EscQueryTelemetry, 0, 0, 0, 0, &telEnd);
    DestroyNode1KmtEnv(&env);

    ULONG deltaN1Tdr = telEnd.Node1TdrResetCount - baseN1Tdr;
    ULONG deltaN0Tdr = telEnd.Node0TdrResetCount - baseN0Tdr;
    char detail[256];
    sprintf(detail, "N1Tdr=%u/%d PostDec=%d/%d N0Tdr=%u N0Frames=%ld N0Err=%ld Steady=(%u,%u us) Storm=(%u,%u us)",
            deltaN1Tdr, Iterations, postDecodeOk, Iterations, deltaN0Tdr,
            (long)loadCtx.FramesDone, (long)loadCtx.Errors,
            telEnd.Base.MaxIsrTimeUs, telEnd.Base.MaxDpcTimeUs,
            telStorm.Base.MaxIsrTimeUs, telStorm.Base.MaxDpcTimeUs);
    RecordResult("Node1 Independent TDR Gate (10/10, 0 Node0 Resets)",
                 recovered == Iterations && postDecodeOk == Iterations && postSteadyOk &&
                 deltaN1Tdr >= (ULONG)Iterations && deltaN0Tdr == 0u &&
                 loadCtx.FramesDone > 20 && loadCtx.Errors == 0 &&
                 CheckSteadyIsrGate(&telEnd.Base) && telEnd.Base.MaxDpcTimeUs <= 50u,
                 detail);
}

/* =========================================================================
 * HEVC-WP5: D3D11VA HEVC Main & Main10 Conformance Verification Suite
 * ========================================================================= */

static const GUID kVc7HevcMainGuid = {
    0x5b11d51bu, 0x2f4cu, 0x4452u,
    { 0xbcu, 0xc3u, 0x09u, 0xf2u, 0xa1u, 0x16u, 0x0cu, 0xc0u }
};
static const GUID kVc7HevcMain10Guid = {
    0x107af0e0u, 0xef1au, 0x4d19u,
    { 0xabu, 0xa8u, 0x67u, 0xa1u, 0x63u, 0x07u, 0x3du, 0x13u }
};

static BOOL RunD3d11VaIntraCase(
    ID3D11Device *Dev,
    ID3D11DeviceContext *Ctx,
    ID3D11VideoDevice *VDev,
    ID3D11VideoContext *VCtx,
    BOOL Is10Bit,
    const char *Label)
{
    const GUID *profile = Is10Bit ? &kVc7HevcMain10Guid : &kVc7HevcMainGuid;
    DXGI_FORMAT fmt = Is10Bit ? DXGI_FORMAT_P010 : DXGI_FORMAT_NV12;
    UINT w = 64u, h = 64u;

    D3D11_VIDEO_DECODER_DESC desc;
    memset(&desc, 0, sizeof(desc));
    desc.Guid         = *profile;
    desc.SampleWidth  = w;
    desc.SampleHeight = h;
    desc.OutputFormat = fmt;

    UINT cfgCount = 0;
    HRESULT hr = ID3D11VideoDevice_GetVideoDecoderConfigCount(VDev, &desc, &cfgCount);
    if (FAILED(hr) || cfgCount == 0) {
        RecordResult(Label, FALSE, "GetVideoDecoderConfigCount failed");
        return FALSE;
    }
    D3D11_VIDEO_DECODER_CONFIG cfg;
    memset(&cfg, 0, sizeof(cfg));
    hr = ID3D11VideoDevice_GetVideoDecoderConfig(VDev, &desc, 0, &cfg);
    if (FAILED(hr) || cfg.ConfigBitstreamRaw != 1u) {
        RecordResult(Label, FALSE, "GetVideoDecoderConfig failed or ConfigBitstreamRaw != 1");
        return FALSE;
    }

    ID3D11VideoDecoder *dec = NULL;
    hr = ID3D11VideoDevice_CreateVideoDecoder(VDev, &desc, &cfg, &dec);
    if (FAILED(hr) || !dec) {
        char d[96]; sprintf(d, "CreateVideoDecoder failed hr=0x%08X", (unsigned)hr);
        RecordResult(Label, FALSE, d);
        return FALSE;
    }

    D3D11_TEXTURE2D_DESC td;
    memset(&td, 0, sizeof(td));
    td.Width            = w;
    td.Height           = h;
    td.MipLevels        = 1;
    td.ArraySize        = 2;
    td.Format           = fmt;
    td.SampleDesc.Count = 1;
    td.Usage            = D3D11_USAGE_DEFAULT;
    td.BindFlags        = D3D11_BIND_DECODER | D3D11_BIND_SHADER_RESOURCE;

    ID3D11Texture2D *dpbTex = NULL;
    hr = ID3D11Device_CreateTexture2D(Dev, &td, NULL, &dpbTex);
    if (FAILED(hr) || !dpbTex) {
        ID3D11VideoDecoder_Release(dec);
        RecordResult(Label, FALSE, "CreateTexture2D(BIND_DECODER) failed");
        return FALSE;
    }

    D3D11_VIDEO_DECODER_OUTPUT_VIEW_DESC vdovDesc;
    memset(&vdovDesc, 0, sizeof(vdovDesc));
    vdovDesc.DecodeProfile           = *profile;
    vdovDesc.ViewDimension           = D3D11_VDOV_DIMENSION_TEXTURE2D;
    vdovDesc.Texture2D.ArraySlice    = 1; /* Non-zero slice to verify ArraySlice routing */

    ID3D11VideoDecoderOutputView *vdov = NULL;
    hr = ID3D11VideoDevice_CreateVideoDecoderOutputView(VDev, (ID3D11Resource *)dpbTex, &vdovDesc, &vdov);
    if (FAILED(hr) || !vdov) {
        ID3D11Texture2D_Release(dpbTex);
        ID3D11VideoDecoder_Release(dec);
        RecordResult(Label, FALSE, "CreateVideoDecoderOutputView failed");
        return FALSE;
    }

    hr = ID3D11VideoContext_DecoderBeginFrame(VCtx, dec, vdov, 0, NULL);
    if (FAILED(hr)) {
        ID3D11VideoDecoderOutputView_Release(vdov);
        ID3D11Texture2D_Release(dpbTex);
        ID3D11VideoDecoder_Release(dec);
        RecordResult(Label, FALSE, "DecoderBeginFrame failed");
        return FALSE;
    }

    /* 1. Picture Parameters */
    void *pBuf = NULL;
    UINT bufSz = 0;
    DXVA_PicParams_HEVC pp;
    memset(&pp, 0, sizeof(pp));
    pp.PicWidthInMinCbsY  = (USHORT)(w >> 3);
    pp.PicHeightInMinCbsY = (USHORT)(h >> 3);
    pp.chroma_format_idc  = 1;
    pp.bit_depth_luma_minus8   = Is10Bit ? 2 : 0;
    pp.bit_depth_chroma_minus8 = Is10Bit ? 2 : 0;
    pp.log2_max_pic_order_cnt_lsb_minus4 = 4;
    pp.CurrPic.Index7Bits     = 1;
    pp.CurrPic.AssociatedFlag = 0;
    pp.log2_min_luma_coding_block_size_minus3     = 0; /* 8 */
    pp.log2_diff_max_min_luma_coding_block_size   = 3; /* 64 */
    pp.log2_min_transform_block_size_minus2       = 0; /* 4 */
    pp.log2_diff_max_min_transform_block_size     = 3; /* 32 */
    pp.max_transform_hierarchy_depth_inter        = 0;
    pp.max_transform_hierarchy_depth_intra        = 0;
    pp.sps_temporal_mvp_enabled_flag              = 1;
    pp.pps_loop_filter_across_slices_enabled_flag = 1;
    pp.pps_deblocking_filter_disabled_flag        = 1;
    pp.IrapPicFlag = 1;
    pp.IdrPicFlag  = 1;
    pp.IntraPicFlag = 1;
    for (int i = 0; i < 15; i++) pp.RefPicList[i].bPicEntry = 0xFF;
    for (int i = 0; i < 8; i++) {
        pp.RefPicSetStCurrBefore[i] = 0xFF;
        pp.RefPicSetStCurrAfter[i]  = 0xFF;
        pp.RefPicSetLtCurr[i]       = 0xFF;
    }

    hr = ID3D11VideoContext_GetDecoderBuffer(VCtx, dec, D3D11_VIDEO_DECODER_BUFFER_PICTURE_PARAMETERS, &bufSz, &pBuf);
    if (SUCCEEDED(hr) && pBuf && bufSz >= sizeof(pp)) {
        memcpy(pBuf, &pp, sizeof(pp));
        ID3D11VideoContext_ReleaseDecoderBuffer(VCtx, dec, D3D11_VIDEO_DECODER_BUFFER_PICTURE_PARAMETERS);
    }

    /* 2. Bitstream (prepend 3-byte Annex-B start code 00 00 01 to test start-code stripping!) */
    const uint8_t *nal = Is10Bit ? g_HevcIntraNal_10bit : g_HevcIntraNal_8bit;
    UINT nalLen        = Is10Bit ? VC7_INTRA_10BIT_NAL_LEN : VC7_INTRA_8BIT_NAL_LEN;
    UINT bsLen         = 3u + nalLen;
    if (SUCCEEDED(hr)) {
        hr = ID3D11VideoContext_GetDecoderBuffer(VCtx, dec, D3D11_VIDEO_DECODER_BUFFER_BITSTREAM, &bufSz, &pBuf);
        if (SUCCEEDED(hr) && pBuf && bufSz >= bsLen) {
            uint8_t *dst = (uint8_t *)pBuf;
            dst[0] = 0x00; dst[1] = 0x00; dst[2] = 0x01;
            memcpy(dst + 3, nal, nalLen);
            ID3D11VideoContext_ReleaseDecoderBuffer(VCtx, dec, D3D11_VIDEO_DECODER_BUFFER_BITSTREAM);
        }
    }

    /* 3. Slice Control */
    DXVA_Slice_HEVC_Short sc;
    memset(&sc, 0, sizeof(sc));
    sc.BSNALunitDataLocation = 0;
    sc.SliceBytesInBuffer    = bsLen;
    sc.wBadSliceChopping     = 0;
    if (SUCCEEDED(hr)) {
        hr = ID3D11VideoContext_GetDecoderBuffer(VCtx, dec, D3D11_VIDEO_DECODER_BUFFER_SLICE_CONTROL, &bufSz, &pBuf);
        if (SUCCEEDED(hr) && pBuf && bufSz >= sizeof(sc)) {
            memcpy(pBuf, &sc, sizeof(sc));
            ID3D11VideoContext_ReleaseDecoderBuffer(VCtx, dec, D3D11_VIDEO_DECODER_BUFFER_SLICE_CONTROL);
        }
    }

    D3D11_VIDEO_DECODER_BUFFER_DESC bds[3];
    memset(bds, 0, sizeof(bds));
    bds[0].BufferType = D3D11_VIDEO_DECODER_BUFFER_PICTURE_PARAMETERS;
    bds[0].DataSize   = sizeof(pp);
    bds[1].BufferType = D3D11_VIDEO_DECODER_BUFFER_BITSTREAM;
    bds[1].DataSize   = bsLen;
    bds[2].BufferType = D3D11_VIDEO_DECODER_BUFFER_SLICE_CONTROL;
    bds[2].DataSize   = sizeof(sc);

    if (SUCCEEDED(hr)) {
        hr = ID3D11VideoContext_SubmitDecoderBuffers(VCtx, dec, 3, bds);
    }
    if (SUCCEEDED(hr)) {
        hr = ID3D11VideoContext_DecoderEndFrame(VCtx, dec);
    }

    /* CopySubresourceRegion from SAND128 DPB slice 1 -> STAGING linear NV12/P010 */
    D3D11_TEXTURE2D_DESC stDesc = td;
    stDesc.ArraySize      = 1;
    stDesc.Usage          = D3D11_USAGE_STAGING;
    stDesc.BindFlags      = 0;
    stDesc.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
    ID3D11Texture2D *stg = NULL;
    if (SUCCEEDED(hr)) {
        hr = ID3D11Device_CreateTexture2D(Dev, &stDesc, NULL, &stg);
    }

    int yMism = 0, uvMism = 0, maxDiff = 0;
    int firstX = -1, firstY = -1, firstGot = 0, firstExp = 0;
    BOOL mapOk = FALSE;
    if (SUCCEEDED(hr) && stg) {
        ID3D11DeviceContext_CopySubresourceRegion(Ctx, (ID3D11Resource *)stg, 0, 0, 0, 0,
                                                  (ID3D11Resource *)dpbTex, 1, NULL);
        D3D11_MAPPED_SUBRESOURCE mr;
        memset(&mr, 0, sizeof(mr));
        if (SUCCEEDED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)stg, 0, D3D11_MAP_READ, 0, &mr))) {
            mapOk = TRUE;
            const uint8_t *base = (const uint8_t *)mr.pData;
            if (!Is10Bit) {
                for (UINT y = 0; y < h; y++) {
                    const uint8_t *row = base + y * mr.RowPitch;
                    for (UINT x = 0; x < w; x++) {
                        int got = (int)row[x];
                        int exp = (int)g_HevcIntraRefYuv_8bit[y * w + x];
                        int df  = abs(got - exp);
                        if (df > maxDiff) maxDiff = df;
                        if (df != 0) {
                            if (firstX < 0) { firstX = (int)x; firstY = (int)y; firstGot = got; firstExp = exp; }
                            yMism++;
                        }
                    }
                }
                const uint8_t *uvBase = base + h * mr.RowPitch;
                for (UINT cy = 0; cy < h / 2; cy++) {
                    const uint8_t *row = uvBase + cy * mr.RowPitch;
                    for (UINT cx = 0; cx < w / 2; cx++) {
                        int gotU = (int)row[cx * 2 + 0], gotV = (int)row[cx * 2 + 1];
                        int expU = (int)g_HevcIntraRefYuv_8bit[4096 + cy * 32 + cx];
                        int expV = (int)g_HevcIntraRefYuv_8bit[5120 + cy * 32 + cx];
                        int du = abs(gotU - expU), dv = abs(gotV - expV);
                        if (du > maxDiff) maxDiff = du;
                        if (dv > maxDiff) maxDiff = dv;
                        if (du != 0) uvMism++;
                        if (dv != 0) uvMism++;
                    }
                }
            } else {
                for (UINT y = 0; y < h; y++) {
                    const uint16_t *row = (const uint16_t *)(base + y * mr.RowPitch);
                    for (UINT x = 0; x < w; x++) {
                        int got = (int)(row[x] >> 6);
                        int exp = (int)g_HevcIntraRefYuv_10bit[y * w + x];
                        int df  = abs(got - exp);
                        if (df > maxDiff) maxDiff = df;
                        if (df != 0 || (row[x] & 0x3Fu) != 0u) {
                            if (firstX < 0) { firstX = (int)x; firstY = (int)y; firstGot = got; firstExp = exp; }
                            yMism++;
                        }
                    }
                }
                const uint8_t *uvBase = base + h * mr.RowPitch;
                for (UINT cy = 0; cy < h / 2; cy++) {
                    const uint16_t *row = (const uint16_t *)(uvBase + cy * mr.RowPitch);
                    for (UINT cx = 0; cx < w / 2; cx++) {
                        int gotU = (int)(row[cx * 2 + 0] >> 6), gotV = (int)(row[cx * 2 + 1] >> 6);
                        int expU = (int)g_HevcIntraRefYuv_10bit[4096 + cy * 32 + cx];
                        int expV = (int)g_HevcIntraRefYuv_10bit[5120 + cy * 32 + cx];
                        int du = abs(gotU - expU), dv = abs(gotV - expV);
                        if (du > maxDiff) maxDiff = du;
                        if (dv > maxDiff) maxDiff = dv;
                        if (du != 0 || (row[cx * 2 + 0] & 0x3Fu) != 0u) uvMism++;
                        if (dv != 0 || (row[cx * 2 + 1] & 0x3Fu) != 0u) uvMism++;
                    }
                }
            }
            ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)stg, 0);
        }
    }

    if (stg) ID3D11Texture2D_Release(stg);
    ID3D11VideoDecoderOutputView_Release(vdov);
    ID3D11Texture2D_Release(dpbTex);
    ID3D11VideoDecoder_Release(dec);

    BOOL ok = SUCCEEDED(hr) && mapOk && yMism == 0 && uvMism == 0 && maxDiff == 0;
    char detail[192];
    sprintf(detail, "hr=0x%08X Y_mism=%d UV_mism=%d max_abs_diff=%d first=(%d,%d:%d!=%d)",
            (unsigned)hr, yMism, uvMism, maxDiff, firstX, firstY, firstGot, firstExp);
    RecordResult(Label, ok, detail);
    return ok;
}

static BOOL FindFfmpegExe(char *OutPath, size_t OutCap)
{
    static const char *kRoots[] = { "V:\\HEVC_Baseline\\ff", "C:\\HEVC_Baseline\\ff" };
    for (size_t r = 0; r < sizeof(kRoots) / sizeof(kRoots[0]); ++r) {
        char direct1[MAX_PATH], direct2[MAX_PATH], pattern[MAX_PATH];
        _snprintf(direct1, sizeof(direct1), "%s\\ffmpeg.exe", kRoots[r]);
        _snprintf(direct2, sizeof(direct2), "%s\\bin\\ffmpeg.exe", kRoots[r]);
        if (GetFileAttributesA(direct1) != INVALID_FILE_ATTRIBUTES) {
            strncpy(OutPath, direct1, OutCap - 1);
            OutPath[OutCap - 1] = '\0';
            return TRUE;
        }
        if (GetFileAttributesA(direct2) != INVALID_FILE_ATTRIBUTES) {
            strncpy(OutPath, direct2, OutCap - 1);
            OutPath[OutCap - 1] = '\0';
            return TRUE;
        }
        _snprintf(pattern, sizeof(pattern), "%s\\*", kRoots[r]);
        WIN32_FIND_DATAA fd;
        HANDLE hf = FindFirstFileA(pattern, &fd);
        if (hf != INVALID_HANDLE_VALUE) {
            do {
                if ((fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) && fd.cFileName[0] != '.') {
                    char cand[MAX_PATH];
                    _snprintf(cand, sizeof(cand), "%s\\%s\\bin\\ffmpeg.exe", kRoots[r], fd.cFileName);
                    if (GetFileAttributesA(cand) != INVALID_FILE_ATTRIBUTES) {
                        strncpy(OutPath, cand, OutCap - 1);
                        OutPath[OutCap - 1] = '\0';
                        FindClose(hf);
                        return TRUE;
                    }
                }
            } while (FindNextFileA(hf, &fd));
            FindClose(hf);
        }
    }
    return FALSE;
}

static uint64_t Fnv1a64Update(uint64_t h, const uint8_t *buf, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        h ^= (uint64_t)buf[i];
        h *= 1099511628211ULL;
    }
    return h;
}

static BOOL CaptureCmdStdoutBuffer(
    const char *CmdLine,
    DWORD TimeoutMs,
    uint8_t **OutBuf,
    size_t *OutLen)
{
    *OutBuf = NULL;
    *OutLen = 0;

    SECURITY_ATTRIBUTES sa;
    memset(&sa, 0, sizeof(sa));
    sa.nLength        = sizeof(sa);
    sa.bInheritHandle = TRUE;

    HANDLE hRead = NULL, hWrite = NULL;
    if (!CreatePipe(&hRead, &hWrite, &sa, 1048576u)) {
        return FALSE;
    }
    (void)SetHandleInformation(hRead, HANDLE_FLAG_INHERIT, 0);

    HANDLE hNul = CreateFileA("NUL", GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE,
                              &sa, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);

    STARTUPINFOA si;
    PROCESS_INFORMATION pi;
    memset(&si, 0, sizeof(si));
    si.cb          = sizeof(si);
    si.dwFlags     = STARTF_USESTDHANDLES;
    si.hStdInput   = GetStdHandle(STD_INPUT_HANDLE);
    si.hStdOutput  = hWrite;
    si.hStdError   = (hNul != INVALID_HANDLE_VALUE) ? hNul : hWrite;
    memset(&pi, 0, sizeof(pi));

    char mutableCmd[1024];
    strncpy(mutableCmd, CmdLine, sizeof(mutableCmd) - 1);
    mutableCmd[sizeof(mutableCmd) - 1] = '\0';

    BOOL spawned = CreateProcessA(NULL, mutableCmd, NULL, NULL, TRUE,
                                  CREATE_NO_WINDOW, NULL, NULL, &si, &pi);
    CloseHandle(hWrite);
    if (hNul != INVALID_HANDLE_VALUE) {
        CloseHandle(hNul);
    }
    if (!spawned) {
        CloseHandle(hRead);
        return FALSE;
    }

    size_t cap = 4u * 1024u * 1024u;
    size_t len = 0u;
    uint8_t *buf = (uint8_t *)malloc(cap);
    BOOL allocOk = (buf != NULL);

    for (;;) {
        if (allocOk && (cap - len) < 262144u) {
            size_t newCap = (cap < (128u * 1024u * 1024u)) ? (cap * 2u) : (cap + 64u * 1024u * 1024u);
            uint8_t *nb = (uint8_t *)realloc(buf, newCap);
            if (!nb) {
                allocOk = FALSE;
            } else {
                buf = nb;
                cap = newCap;
            }
        }
        uint8_t discard[65536];
        DWORD got = 0;
        BOOL rdOk = allocOk
            ? ReadFile(hRead, buf + len, 262144u, &got, NULL)
            : ReadFile(hRead, discard, sizeof(discard), &got, NULL);
        if (!rdOk || got == 0u) {
            break;
        }
        if (allocOk) {
            len += (size_t)got;
        }
    }
    CloseHandle(hRead);

    DWORD waitRc = WaitForSingleObject(pi.hProcess, TimeoutMs);
    DWORD exitCode = 1;
    if (waitRc == WAIT_OBJECT_0) {
        GetExitCodeProcess(pi.hProcess, &exitCode);
    } else {
        TerminateProcess(pi.hProcess, 1);
    }
    CloseHandle(pi.hThread);
    CloseHandle(pi.hProcess);

    if (!allocOk || waitRc != WAIT_OBJECT_0 || exitCode != 0) {
        if (buf) free(buf);
        return FALSE;
    }
    *OutBuf = buf;
    *OutLen = len;
    return TRUE;
}

static BOOL CompareFfmpegD3d11VaVsSw(
    const char *FfmpegExe,
    const char *InputPath,
    BOOL Is10Bit,
    int MaxFrames,
    const char *Label)
{
    if (GetFileAttributesA(InputPath) == INVALID_FILE_ATTRIBUTES) {
        char d[160];
        sprintf(d, "Missing input file: %s", InputPath);
        RecordResult(Label, FALSE, d);
        return FALSE;
    }

    const char *pixFmt = Is10Bit ? "p010le" : "nv12";
    char cmdSw[1024], cmdHw[1024];
    _snprintf(cmdSw, sizeof(cmdSw),
              "\"%s\" -nostdin -nostats -v error -i \"%s\" -vframes %d -pix_fmt %s -f rawvideo pipe:1",
              FfmpegExe, InputPath, MaxFrames, pixFmt);
    _snprintf(cmdHw, sizeof(cmdHw),
              "\"%s\" -nostdin -nostats -v error -hwaccel d3d11va -hwaccel_output_format d3d11 -i \"%s\" -vframes %d -vf hwdownload,format=%s -f rawvideo pipe:1",
              FfmpegExe, InputPath, MaxFrames, pixFmt);

    uint8_t *bSw = NULL, *bHw = NULL;
    size_t totalBytesSw = 0, totalBytesHw = 0;
    BOOL swOk = CaptureCmdStdoutBuffer(cmdSw, 60000, &bSw, &totalBytesSw);
    BOOL hwOk = swOk && CaptureCmdStdoutBuffer(cmdHw, 60000, &bHw, &totalBytesHw);
    if (!swOk || !hwOk) {
        if (bSw) free(bSw);
        if (bHw) free(bHw);
        char d[128];
        sprintf(d, "ffmpeg pipe exec failed (swOk=%d hwOk=%d)", swOk ? 1 : 0, hwOk ? 1 : 0);
        RecordResult(Label, FALSE, d);
        return FALSE;
    }

    uint64_t hashSw = Fnv1a64Update(14695981039346656037ULL, bSw, totalBytesSw);
    uint64_t hashHw = Fnv1a64Update(14695981039346656037ULL, bHw, totalBytesHw);
    uint64_t mismCount = 0;
    int maxAbsDiff = 0;
    uint64_t firstOff = 0;
    int firstSwVal = 0, firstHwVal = 0;
    size_t nMin = (totalBytesSw < totalBytesHw) ? totalBytesSw : totalBytesHw;

    if (!Is10Bit) {
        for (size_t i = 0; i < nMin; i++) {
            int df = abs((int)bHw[i] - (int)bSw[i]);
            if (df > maxAbsDiff) maxAbsDiff = df;
            if (df != 0) {
                if (mismCount == 0) {
                    firstOff   = (uint64_t)i;
                    firstSwVal = bSw[i];
                    firstHwVal = bHw[i];
                }
                mismCount++;
            }
        }
    } else {
        const uint16_t *wSw = (const uint16_t *)bSw;
        const uint16_t *wHw = (const uint16_t *)bHw;
        size_t nWords = nMin / 2;
        for (size_t i = 0; i < nWords; i++) {
            int s10 = (int)(wSw[i] >> 6);
            int h10 = (int)(wHw[i] >> 6);
            int df  = abs(h10 - s10);
            if (df > maxAbsDiff) maxAbsDiff = df;
            if (df != 0 || wSw[i] != wHw[i]) {
                if (mismCount == 0) {
                    firstOff   = (uint64_t)(i * 2);
                    firstSwVal = s10;
                    firstHwVal = h10;
                }
                mismCount++;
            }
        }
    }
    if (totalBytesSw != totalBytesHw) {
        mismCount += (uint64_t)(totalBytesSw > totalBytesHw
                                    ? (totalBytesSw - totalBytesHw)
                                    : (totalBytesHw - totalBytesSw));
    }

    free(bSw);
    free(bHw);

    BOOL ok = (totalBytesSw > 0 && totalBytesSw == totalBytesHw &&
               mismCount == 0 && maxAbsDiff == 0 && hashSw == hashHw);
    char detail[224];
    sprintf(detail, "bytes=%llu mism=%llu max_abs_diff=%d hash=%016llX/%016llX first@%llu(%d!=%d)",
            (unsigned long long)totalBytesHw, (unsigned long long)mismCount, maxAbsDiff,
            (unsigned long long)hashHw, (unsigned long long)hashSw,
            (unsigned long long)firstOff, firstHwVal, firstSwVal);
    RecordResult(Label, ok, detail);
    return ok;
}

static void RunHevcConformanceSuite(
    LUID AdapterLuid,
    ID3D11Device *Dev,
    ID3D11DeviceContext *Ctx,
    ID3D11VideoDevice *VDev,
    ID3D11VideoContext *VCtx,
    VC7_NODE1_ESCAPE_PACKET *OutTelStorm)
{
    (void)EnableLoadDriverPrivilege();

    /* Reset ISR/DPC latency counters */
    {
        VC7_ESCAPE_PACKET rst;
        memset(&rst, 0, sizeof(rst));
        rst.Magic   = VC7_ESCAPE_MAGIC;
        rst.Version = VC7_ESCAPE_VERSION;
        rst.Op      = Vc7EscapeResetCounters;
        LONG rstSt  = 0;
        (void)RunVc7Escape(AdapterLuid, &rst, sizeof(rst), &rstSt);
    }

    /* 1. D3D11VA Profile, Format & Config Discovery */
    {
        UINT profCount = ID3D11VideoDevice_GetVideoDecoderProfileCount(VDev);
        GUID g0 = { 0 }, g1 = { 0 };
        BOOL gotMain = FALSE, gotMain10 = FALSE;
        for (UINT i = 0; i < profCount; i++) {
            GUID g;
            if (SUCCEEDED(ID3D11VideoDevice_GetVideoDecoderProfile(VDev, i, &g))) {
                if (i == 0) g0 = g;
                if (i == 1) g1 = g;
                if (memcmp(&g, &kVc7HevcMainGuid, sizeof(GUID)) == 0) gotMain = TRUE;
                if (memcmp(&g, &kVc7HevcMain10Guid, sizeof(GUID)) == 0) gotMain10 = TRUE;
            }
        }
        BOOL mainNv12 = FALSE, mainP010 = FALSE, m10Nv12 = FALSE, m10P010 = FALSE;
        ID3D11VideoDevice_CheckVideoDecoderFormat(VDev, &kVc7HevcMainGuid, DXGI_FORMAT_NV12, &mainNv12);
        ID3D11VideoDevice_CheckVideoDecoderFormat(VDev, &kVc7HevcMainGuid, DXGI_FORMAT_P010, &mainP010);
        ID3D11VideoDevice_CheckVideoDecoderFormat(VDev, &kVc7HevcMain10Guid, DXGI_FORMAT_NV12, &m10Nv12);
        ID3D11VideoDevice_CheckVideoDecoderFormat(VDev, &kVc7HevcMain10Guid, DXGI_FORMAT_P010, &m10P010);
        UINT nv12Caps = 0, p010Caps = 0;
        ID3D11Device_CheckFormatSupport(Dev, DXGI_FORMAT_NV12, &nv12Caps);
        ID3D11Device_CheckFormatSupport(Dev, DXGI_FORMAT_P010, &p010Caps);
        BOOL decOutCap = ((nv12Caps & D3D11_FORMAT_SUPPORT_DECODER_OUTPUT) != 0) &&
                         ((p010Caps & D3D11_FORMAT_SUPPORT_DECODER_OUTPUT) != 0);
        char d[192];
        sprintf(d, "count=%u Main=%d Main10=%d fmt(M:%d/%d M10:%d/%d) DEC_OUT=%d",
                profCount, gotMain, gotMain10, mainNv12, mainP010, m10Nv12, m10P010, decOutCap);
        RecordResult("D3D11VA HEVC Main & Main10 Profile/Format Caps",
                     profCount == 2u && gotMain && gotMain10 &&
                     mainNv12 && !mainP010 && m10Nv12 && m10P010 && decOutCap, d);
    }

    /* 2. Multi-frame ITU-T H.265 conformance vectors & 4K baseline clips via real ffmpeg -hwaccel d3d11va */
    char ffExe[MAX_PATH] = { 0 };
    if (FindFfmpegExe(ffExe, sizeof(ffExe))) {
        static const struct {
            const char *PrimaryPath;
            const char *FallbackPath;
            BOOL        Is10Bit;
            int         Frames;
            const char *Label;
        } kVecs[] = {
            { "V:\\HEVC_Baseline\\hevc_vectors\\vec_main8_bpyramid.h265",  "C:\\RasPutWinTest\\hevc_vectors\\vec_main8_bpyramid.h265",  FALSE, 16, "Conformance: Main 8-bit IDR/P/B-Pyramid (16f)" },
            { "V:\\HEVC_Baseline\\hevc_vectors\\vec_main10_bpyramid.h265", "C:\\RasPutWinTest\\hevc_vectors\\vec_main10_bpyramid.h265", TRUE,  16, "Conformance: Main10 10-bit IDR/P/B-Pyramid (16f)" },
            { "V:\\HEVC_Baseline\\hevc_vectors\\vec_main8_tiles_wpp.h265", "C:\\RasPutWinTest\\hevc_vectors\\vec_main8_tiles_wpp.h265", FALSE, 12, "Conformance: Main 8-bit Multi-Tile/WPP/WP (12f)" },
            { "V:\\HEVC_Baseline\\hevc_vectors\\vec_main8_custom_sl.h265", "C:\\RasPutWinTest\\hevc_vectors\\vec_main8_custom_sl.h265", FALSE,  8, "Conformance: Main 8-bit Scaling Lists (8f)" },
            { "V:\\HEVC_Baseline\\hevc_vectors\\vec_main10_wpp_wp.h265",   "C:\\RasPutWinTest\\hevc_vectors\\vec_main10_wpp_wp.h265",   TRUE,  12, "Conformance: Main10 10-bit WPP + WP (12f)" },
            { "V:\\HEVC_Baseline\\bbb_4kp60_8bit_22m.mp4",                 "C:\\HEVC_Baseline\\bbb_4kp60_8bit_22m.mp4",                 FALSE, 12, "Conformance: 4K 3840x2160 8-bit Main (12f)" },
            { "V:\\HEVC_Baseline\\bbb_4kp60_10bit_25m.mp4",                "C:\\HEVC_Baseline\\bbb_4kp60_10bit_25m.mp4",                TRUE,  12, "Conformance: 4K 3840x2160 10-bit Main10 (12f)" },
            { "V:\\HEVC_Baseline\\jellyfish_4k_hevc_10bit_120m.mkv",       "C:\\HEVC_Baseline\\jellyfish_4k_hevc_10bit_120m.mkv",       TRUE,  10, "Conformance: 4K 120Mbps 10-bit Jellyfish (10f)" }
        };
        for (size_t i = 0; i < sizeof(kVecs) / sizeof(kVecs[0]); i++) {
            const char *usePath = (GetFileAttributesA(kVecs[i].PrimaryPath) != INVALID_FILE_ATTRIBUTES)
                ? kVecs[i].PrimaryPath : kVecs[i].FallbackPath;
            CompareFfmpegD3d11VaVsSw(ffExe, usePath, kVecs[i].Is10Bit, kVecs[i].Frames, kVecs[i].Label);
        }
    } else {
        RecordResult("Find ffmpeg.exe for Multi-Frame Conformance", FALSE, "ffmpeg.exe not found under C:\\HEVC_Baseline\\ff");
    }

    VC7_NODE1_ESCAPE_PACKET telStorm;
    memset(&telStorm, 0, sizeof(telStorm));
    {
        VC7_KMT_API kmt;
        if (LoadVc7KmtApi(&kmt)) {
            D3DKMT_OPENADAPTERFROMLUID oa;
            memset(&oa, 0, sizeof(oa));
            oa.AdapterLuid = AdapterLuid;
            if (kmt.OpenAdapterFromLuid(&oa) == 0) {
                (void)QueryNode1Diag(&kmt, oa.hAdapter, Vc7Node1EscQueryTelemetry, 0, 0, 0, 0, &telStorm);
                D3DKMT_CLOSEADAPTER ca = { oa.hAdapter };
                kmt.CloseAdapter(&ca);
            }
        }
    }

    /* 3. Steady-state in-process D3D11VA decode + Node 0 detile + STAGING readback (matching Section 0.6 & WP4) */
    {
        VC7_ESCAPE_PACKET rst;
        memset(&rst, 0, sizeof(rst));
        rst.Magic   = VC7_ESCAPE_MAGIC;
        rst.Version = VC7_ESCAPE_VERSION;
        rst.Op      = Vc7EscapeResetCounters;
        LONG rstSt  = 0;
        (void)RunVc7Escape(AdapterLuid, &rst, sizeof(rst), &rstSt);
    }
    RunD3d11VaIntraCase(Dev, Ctx, VDev, VCtx, FALSE, "D3D11VA Direct 8-bit Main + Staging Readback");
    RunD3d11VaIntraCase(Dev, Ctx, VDev, VCtx, TRUE,  "D3D11VA Direct 10-bit Main10 + Staging Readback");
    ID3D11DeviceContext_ClearState(Ctx);
    ID3D11DeviceContext_Flush(Ctx);
    if (OutTelStorm) *OutTelStorm = telStorm;
}

static void CheckHevcConformanceTeardown(LUID AdapterLuid, const VC7_NODE1_ESCAPE_PACKET *pTelStorm)
{
    VC7_NODE1_ESCAPE_PACKET telStorm = *pTelStorm;
    /* 4. Final Hardware Telemetry Gate (0 MMU faults, 0 Phase-1 errors, 0 leaks, steady ISR/DPC < 15/50 us) */
    {
        VC7_KMT_API kmt;
        if (LoadVc7KmtApi(&kmt)) {
            D3DKMT_OPENADAPTERFROMLUID oa;
            memset(&oa, 0, sizeof(oa));
            oa.AdapterLuid = AdapterLuid;
            if (kmt.OpenAdapterFromLuid(&oa) == 0) {
                VC7_NODE1_ESCAPE_PACKET tel;
                BOOL ok = QueryNode1Diag(&kmt, oa.hAdapter, Vc7Node1EscQueryTelemetry, 0, 0, 0, 0, &tel);
                char d[256];
                sprintf(d, "Frames=%llu P1Err=%llu MMUFaults=%llu Slices=%u Ctx=%u Steady=(%u,%u us) Storm=(%u,%u us)",
                        (unsigned long long)tel.Node1FramesDecoded,
                        (unsigned long long)tel.Node1Phase1Errors,
                        (unsigned long long)tel.MmuFaultCount,
                        tel.HevcActiveSlices, tel.HevcContextCount,
                        tel.Base.MaxIsrTimeUs, tel.Base.MaxDpcTimeUs,
                        telStorm.Base.MaxIsrTimeUs, telStorm.Base.MaxDpcTimeUs);
                RecordResult("HEVC-WP5 Conformance Telemetry & Zero-Leak Gate",
                             ok && tel.Node1FramesDecoded > 0ull &&
                             telStorm.Node1Phase1Errors == 0ull &&
                             tel.Node1Phase1Errors == 0ull &&
                             telStorm.MmuFaultCount == 0ull &&
                             tel.MmuFaultCount == 0ull &&
                             tel.HevcActiveSlices == 0u &&
                             tel.HevcContextCount == 0u &&
                             CheckSteadyIsrGate(&tel.Base) &&
                             tel.Base.MaxDpcTimeUs <= 50u,
                             d);
                D3DKMT_CLOSEADAPTER ca = { oa.hAdapter };
                kmt.CloseAdapter(&ca);
            }
        }
    }
}

/* =========================================================================
 * HEVC-WP6: Media Foundation Hardware HEVC MFT Verification Suite
 * ========================================================================= */

static const GUID kClsidVc7HevcMft = {
    0x7c563736u, 0x4845u, 0x5643u,
    { 0x4du, 0x46u, 0x54u, 0x30u, 0x30u, 0x30u, 0x30u, 0x31u }
};
static const GUID kMfTimeFormatNull = { 0 };

static BOOL ResolveClipPaths(
    const char *FileName,
    char *OutNarrow,
    size_t NarrowCap,
    WCHAR *OutWide,
    size_t WideCap)
{
    static const char *kRoots[] = {
        "V:\\HEVC_Baseline",
        "C:\\HEVC_Baseline"
    };
    for (size_t i = 0; i < sizeof(kRoots) / sizeof(kRoots[0]); ++i) {
        char cand[MAX_PATH];
        _snprintf(cand, sizeof(cand), "%s\\%s", kRoots[i], FileName);
        cand[sizeof(cand) - 1] = '\0';
        if (GetFileAttributesA(cand) != INVALID_FILE_ATTRIBUTES) {
            strncpy(OutNarrow, cand, NarrowCap - 1);
            OutNarrow[NarrowCap - 1] = '\0';
            MultiByteToWideChar(CP_UTF8, 0, OutNarrow, -1, OutWide, (int)WideCap);
            return TRUE;
        }
    }
    return FALSE;
}

static void RunMfHevcClipGate(
    LUID AdapterLuid,
    const char *FfmpegExe,
    const char *ClipFileName,
    BOOL Is10Bit,
    const char *LabelPrefix)
{
    char narrowPath[MAX_PATH] = { 0 };
    WCHAR widePath[MAX_PATH]  = { 0 };
    char testName[128];

    if (!ResolveClipPaths(ClipFileName, narrowPath, sizeof(narrowPath), widePath, MAX_PATH)) {
        _snprintf(testName, sizeof(testName), "%s: Resolve Clip", LabelPrefix);
        RecordResult(testName, FALSE, ClipFileName);
        return;
    }

    /* Create an isolated per-session D3D11Device + IMFDXGIDeviceManager on VideoCore VII */
    IDXGIFactory1 *fac = NULL;
    IDXGIAdapter1 *adp = NULL;
    if (SUCCEEDED(CreateDXGIFactory1(&IID_IDXGIFactory1, (void **)&fac)) && fac) {
        for (UINT i = 0u; ; ++i) {
            IDXGIAdapter1 *cand = NULL;
            if (IDXGIFactory1_EnumAdapters1(fac, i, &cand) == DXGI_ERROR_NOT_FOUND) break;
            DXGI_ADAPTER_DESC1 d;
            if (SUCCEEDED(IDXGIAdapter1_GetDesc1(cand, &d)) &&
                d.AdapterLuid.LowPart == AdapterLuid.LowPart &&
                d.AdapterLuid.HighPart == AdapterLuid.HighPart) {
                adp = cand;
                break;
            }
            IDXGIAdapter1_Release(cand);
        }
        IDXGIFactory1_Release(fac);
    }

    D3D_FEATURE_LEVEL flReq[] = { D3D_FEATURE_LEVEL_10_1, D3D_FEATURE_LEVEL_10_0 };
    D3D_FEATURE_LEVEL flGot   = D3D_FEATURE_LEVEL_10_0;
    ID3D11Device *Dev = NULL;
    ID3D11DeviceContext *Ctx = NULL;
    HRESULT hr = adp ? D3D11CreateDevice((IDXGIAdapter *)adp, D3D_DRIVER_TYPE_UNKNOWN, NULL,
                                         D3D11_CREATE_DEVICE_VIDEO_SUPPORT, flReq, 2u,
                                         D3D11_SDK_VERSION, &Dev, &flGot, &Ctx)
                     : E_FAIL;
    if (adp) IDXGIAdapter1_Release(adp);
    if (FAILED(hr) || !Dev || !Ctx) {
        if (Ctx) ID3D11DeviceContext_Release(Ctx);
        if (Dev) ID3D11Device_Release(Dev);
        _snprintf(testName, sizeof(testName), "%s: CreateD3D11Session", LabelPrefix);
        RecordResult(testName, FALSE, "D3D11CreateDevice failed");
        return;
    }

    {
        ID3D10Multithread *mt = NULL;
        if (SUCCEEDED(ID3D11Device_QueryInterface(Dev, &IID_ID3D10Multithread, (void **)&mt)) && mt) {
            (void)ID3D10Multithread_SetMultithreadProtected(mt, TRUE);
            ID3D10Multithread_Release(mt);
        }
    }

    UINT resetToken = 0u;
    IMFDXGIDeviceManager *DxgiMgr = NULL;
    hr = MFCreateDXGIDeviceManager(&resetToken, &DxgiMgr);
    if (SUCCEEDED(hr) && DxgiMgr) {
        hr = IMFDXGIDeviceManager_ResetDevice(DxgiMgr, (IUnknown *)Dev, resetToken);
    }
    if (FAILED(hr) || !DxgiMgr) {
        if (DxgiMgr) IMFDXGIDeviceManager_Release(DxgiMgr);
        ID3D11DeviceContext_Release(Ctx);
        ID3D11Device_Release(Dev);
        _snprintf(testName, sizeof(testName), "%s: CreateDXGIManager", LabelPrefix);
        RecordResult(testName, FALSE, "MFCreateDXGIDeviceManager failed");
        return;
    }

    IMFAttributes *rdAttr = NULL;
    hr = MFCreateAttributes(&rdAttr, 4u);
    if (SUCCEEDED(hr)) {
        (void)IMFAttributes_SetUnknown(rdAttr, &MF_SOURCE_READER_D3D_MANAGER, (IUnknown *)DxgiMgr);
        (void)IMFAttributes_SetUINT32(rdAttr, &MF_READWRITE_ENABLE_HARDWARE_TRANSFORMS, TRUE);
    }

    IMFSourceReader *reader = NULL;
    if (SUCCEEDED(hr)) {
        hr = MFCreateSourceReaderFromURL(widePath, rdAttr, &reader);
    }
    if (rdAttr) IMFAttributes_Release(rdAttr);

    if (FAILED(hr) || !reader) {
        char d[128];
        sprintf(d, "MFCreateSourceReaderFromURL failed hr=0x%08X", (unsigned)hr);
        _snprintf(testName, sizeof(testName), "%s: CreateSourceReader", LabelPrefix);
        RecordResult(testName, FALSE, d);
        IMFDXGIDeviceManager_Release(DxgiMgr);
        ID3D11DeviceContext_Release(Ctx);
        ID3D11Device_Release(Dev);
        return;
    }

    /* Request native uncompressed hardware output subtype (NV12 for 8-bit, P010 for 10-bit) */
    const GUID *wantSub = Is10Bit ? &MFVideoFormat_P010 : &MFVideoFormat_NV12;
    {
        IMFMediaType *reqMt = NULL;
        if (SUCCEEDED(MFCreateMediaType(&reqMt))) {
            (void)IMFMediaType_SetGUID(reqMt, &MF_MT_MAJOR_TYPE, &MFMediaType_Video);
            (void)IMFMediaType_SetGUID(reqMt, &MF_MT_SUBTYPE, wantSub);
            hr = IMFSourceReader_SetCurrentMediaType(
                reader, (DWORD)MF_SOURCE_READER_FIRST_VIDEO_STREAM, NULL, reqMt);
            IMFMediaType_Release(reqMt);
        }
    }

    UINT32 outW = 0u, outH = 0u;
    GUID gotSub = { 0 };
    {
        IMFMediaType *curMt = NULL;
        if (SUCCEEDED(hr) &&
            SUCCEEDED(IMFSourceReader_GetCurrentMediaType(
                reader, (DWORD)MF_SOURCE_READER_FIRST_VIDEO_STREAM, &curMt)) && curMt) {
            (void)IMFMediaType_GetGUID(curMt, &MF_MT_SUBTYPE, &gotSub);
            UINT64 packedSz = 0ull;
            if (SUCCEEDED(IMFMediaType_GetUINT64(curMt, &MF_MT_FRAME_SIZE, &packedSz))) {
                outW = (UINT32)(packedSz >> 32);
                outH = (UINT32)(packedSz & 0xFFFFFFFFull);
            }
            IMFMediaType_Release(curMt);
        }
    }

    {
        char d[160];
        sprintf(d, "hr=0x%08X size=%ux%u fmt=%s",
                (unsigned)hr, outW, outH,
                (memcmp(&gotSub, &MFVideoFormat_P010, sizeof(GUID)) == 0) ? "P010" :
                (memcmp(&gotSub, &MFVideoFormat_NV12, sizeof(GUID)) == 0) ? "NV12" : "OTHER");
        _snprintf(testName, sizeof(testName), "%s: Output Negotiation", LabelPrefix);
        BOOL negOk = SUCCEEDED(hr) && outW == 3840u && outH == 2160u &&
                     memcmp(&gotSub, wantSub, sizeof(GUID)) == 0;
        RecordResult(testName, negOk, d);
        if (!negOk) {
            IMFSourceReader_Release(reader);
            IMFDXGIDeviceManager_Release(DxgiMgr);
            ID3D11DeviceContext_Release(Ctx);
            ID3D11Device_Release(Dev);
            return;
        }
    }

    /* Stage 1: Pure zero-copy 300-frame 4Kp60 throughput + PTS monotonicity gate */
    {
        LARGE_INTEGER freq, t0, t1;
        QueryPerformanceFrequency(&freq);
        QueryPerformanceCounter(&t0);

        const int kBenchTarget = 300;
        int benchFrames = 0;
        int benchDxgi   = 0;
        int benchInv    = 0;
        LONGLONG lastTs = -1ll;

        while (SUCCEEDED(hr) && benchFrames < kBenchTarget) {
            DWORD streamIdx = 0u, flags = 0u;
            LONGLONG ts = 0ll;
            IMFSample *samp = NULL;
            hr = IMFSourceReader_ReadSample(
                reader, (DWORD)MF_SOURCE_READER_FIRST_VIDEO_STREAM, 0u,
                &streamIdx, &flags, &ts, &samp);
            if (FAILED(hr) || (flags & MF_SOURCE_READERF_ENDOFSTREAM)) {
                if (samp) IMFSample_Release(samp);
                break;
            }
            if (!samp) continue;

            if (lastTs >= 0ll && ts <= lastTs) {
                benchInv++;
            }
            lastTs = ts;

            IMFMediaBuffer *mb = NULL;
            if (SUCCEEDED(IMFSample_GetBufferByIndex(samp, 0u, &mb)) && mb) {
                IMFDXGIBuffer *dxgiBuf = NULL;
                if (SUCCEEDED(IMFMediaBuffer_QueryInterface(mb, &IID_IMFDXGIBuffer, (void **)&dxgiBuf)) && dxgiBuf) {
                    benchDxgi++;
                    IMFDXGIBuffer_Release(dxgiBuf);
                }
                IMFMediaBuffer_Release(mb);
            }
            IMFSample_Release(samp);
            benchFrames++;
        }

        QueryPerformanceCounter(&t1);
        double sec = (double)(t1.QuadPart - t0.QuadPart) / (double)freq.QuadPart;
        double fps = (sec > 0.0) ? ((double)benchFrames / sec) : 0.0;

        char d[192];
        sprintf(d, "frames=%d dxgi=%d pts_inversions=%d time=%.3fs fps=%.2f (>=60.0)",
                benchFrames, benchDxgi, benchInv, sec, fps);
        _snprintf(testName, sizeof(testName), "%s: 4Kp60 Speed & PTS Order (>=60fps)", LabelPrefix);
        RecordResult(testName,
                     SUCCEEDED(hr) && benchFrames == kBenchTarget &&
                     benchDxgi == kBenchTarget && benchInv == 0 && fps >= 60.0,
                     d);
    }

    /* Stage 2: Seek/Flush to 0.0s, capture first 6 presentation-ordered frames (including B-frames),
     * let async Node 1 prefetch quiesce before Node 0 SAND128/P030 staging readback, & verify PSNR >= 48 dB */
    const int kPsnrFrames = 6;
    size_t rowBytes   = Is10Bit ? ((size_t)outW * 2u) : (size_t)outW;
    size_t frameBytes = (rowBytes * (size_t)outH * 3u) / 2u;
    uint8_t *hwYuv = (uint8_t *)malloc(frameBytes * (size_t)kPsnrFrames);

    PROPVARIANT pvZero;
    memset(&pvZero, 0, sizeof(pvZero));
    pvZero.vt            = VT_I8;
    pvZero.hVal.QuadPart = 0ll;
    hr = IMFSourceReader_SetCurrentPosition(reader, &kMfTimeFormatNull, &pvZero);

    IMFSample *heldSamples[6] = { NULL, NULL, NULL, NULL, NULL, NULL };
    int capturedFrames = 0;
    int dxgiWrappedFrames = 0;
    LONGLONG prevPts = -1ll;
    int ptsInversions = 0;

    while (SUCCEEDED(hr) && capturedFrames < kPsnrFrames && hwYuv) {
        DWORD streamIdx = 0u, flags = 0u;
        LONGLONG ts = 0ll;
        IMFSample *samp = NULL;
        hr = IMFSourceReader_ReadSample(
            reader, (DWORD)MF_SOURCE_READER_FIRST_VIDEO_STREAM, 0u,
            &streamIdx, &flags, &ts, &samp);
        if (FAILED(hr) || (flags & MF_SOURCE_READERF_ENDOFSTREAM)) {
            if (samp) IMFSample_Release(samp);
            break;
        }
        if (!samp) continue;

        if (prevPts >= 0ll && ts <= prevPts) {
            ptsInversions++;
        }
        prevPts = ts;
        heldSamples[capturedFrames++] = samp;
    }

    /* Quiesce IMFSourceReader async MFT worker & Node 1 lookahead before Node 0 staging readback */
    (void)IMFSourceReader_Flush(reader, (DWORD)MF_SOURCE_READER_FIRST_VIDEO_STREAM);
    Sleep(50);

    HANDLE hTestDev = NULL;
    (void)IMFDXGIDeviceManager_OpenDeviceHandle(DxgiMgr, &hTestDev);

    D3D11_TEXTURE2D_DESC stDesc;
    memset(&stDesc, 0, sizeof(stDesc));
    stDesc.Width            = outW;
    stDesc.Height           = outH;
    stDesc.MipLevels        = 1u;
    stDesc.ArraySize        = 1u;
    stDesc.Format           = Is10Bit ? DXGI_FORMAT_P010 : DXGI_FORMAT_NV12;
    stDesc.SampleDesc.Count = 1u;
    stDesc.Usage            = D3D11_USAGE_STAGING;
    stDesc.CPUAccessFlags   = D3D11_CPU_ACCESS_READ;
    ID3D11Texture2D *stgTex = NULL;

    {
        ID3D11Device *lkDev = NULL;
        if (hTestDev && SUCCEEDED(IMFDXGIDeviceManager_LockDevice(
                            DxgiMgr, hTestDev, &IID_ID3D11Device, (void **)&lkDev, TRUE))) {
            (void)ID3D11Device_CreateTexture2D(Dev, &stDesc, NULL, &stgTex);
            for (int f = 0; f < capturedFrames && stgTex && hwYuv; ++f) {
                IMFMediaBuffer *mb = NULL;
                if (SUCCEEDED(IMFSample_GetBufferByIndex(heldSamples[f], 0u, &mb)) && mb) {
                    IMFDXGIBuffer *dxgiBuf = NULL;
                    if (SUCCEEDED(IMFMediaBuffer_QueryInterface(mb, &IID_IMFDXGIBuffer, (void **)&dxgiBuf)) && dxgiBuf) {
                        ID3D11Texture2D *sliceTex = NULL;
                        UINT subIdx = 0u;
                        (void)IMFDXGIBuffer_GetSubresourceIndex(dxgiBuf, &subIdx);
                        if (SUCCEEDED(IMFDXGIBuffer_GetResource(dxgiBuf, &IID_ID3D11Texture2D, (void **)&sliceTex)) && sliceTex) {
                            dxgiWrappedFrames++;
                            ID3D11DeviceContext_CopySubresourceRegion(
                                Ctx, (ID3D11Resource *)stgTex, 0u, 0u, 0u, 0u,
                                (ID3D11Resource *)sliceTex, subIdx, NULL);
                            D3D11_MAPPED_SUBRESOURCE mr;
                            memset(&mr, 0, sizeof(mr));
                            if (SUCCEEDED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)stgTex, 0u, D3D11_MAP_READ, 0u, &mr))) {
                                uint8_t *dstBase = hwYuv + (size_t)f * frameBytes;
                                const uint8_t *srcY  = (const uint8_t *)mr.pData;
                                const uint8_t *srcUV = srcY + (size_t)outH * mr.RowPitch;
                                for (UINT32 y = 0u; y < outH; ++y) {
                                    memcpy(dstBase + (size_t)y * rowBytes, srcY + (size_t)y * mr.RowPitch, rowBytes);
                                }
                                uint8_t *dstUV = dstBase + (size_t)outH * rowBytes;
                                for (UINT32 cy = 0u; cy < outH / 2u; ++cy) {
                                    memcpy(dstUV + (size_t)cy * rowBytes, srcUV + (size_t)cy * mr.RowPitch, rowBytes);
                                }
                                ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)stgTex, 0u);
                            }
                            ID3D11Texture2D_Release(sliceTex);
                        }
                        IMFDXGIBuffer_Release(dxgiBuf);
                    }
                    IMFMediaBuffer_Release(mb);
                }
            }
            if (stgTex) {
                ID3D11Texture2D_Release(stgTex);
                stgTex = NULL;
            }
            ID3D11Device_Release(lkDev);
            (void)IMFDXGIDeviceManager_UnlockDevice(DxgiMgr, hTestDev, FALSE);
        }
    }

    for (int f = 0; f < capturedFrames; ++f) {
        if (heldSamples[f]) {
            IMFSample_Release(heldSamples[f]);
            heldSamples[f] = NULL;
        }
    }
    if (hTestDev) {
        (void)IMFDXGIDeviceManager_CloseDeviceHandle(DxgiMgr, hTestDev);
        hTestDev = NULL;
    }

    /* Release reader & per-session D3D11 device BEFORE spawning ffmpeg SW reference decode */
    IMFSourceReader_Release(reader);
    IMFDXGIDeviceManager_Release(DxgiMgr);
    ID3D11DeviceContext_Release(Ctx);
    ID3D11Device_Release(Dev);

    if (FfmpegExe && FfmpegExe[0] != '\0' && hwYuv && capturedFrames == kPsnrFrames) {
        const char *pixFmt = Is10Bit ? "p010le" : "nv12";
        char cmdSw[1024];
        _snprintf(cmdSw, sizeof(cmdSw),
                  "\"%s\" -nostdin -nostats -v error -i \"%s\" -vframes %d -pix_fmt %s -f rawvideo pipe:1",
                  FfmpegExe, narrowPath, kPsnrFrames, pixFmt);
        uint8_t *swYuv = NULL;
        size_t swBytes = 0u;
        BOOL swOk = CaptureCmdStdoutBuffer(cmdSw, 60000u, &swYuv, &swBytes);
        size_t expectedBytes = frameBytes * (size_t)kPsnrFrames;
        double psnrDb = 0.0;
        int maxDiff = 0;
        if (swOk && swYuv && swBytes == expectedBytes) {
            double mseSum = 0.0;
            if (!Is10Bit) {
                for (size_t i = 0u; i < expectedBytes; ++i) {
                    int df = abs((int)hwYuv[i] - (int)swYuv[i]);
                    if (df > maxDiff) maxDiff = df;
                    mseSum += (double)(df * df);
                }
                double mse = mseSum / (double)expectedBytes;
                psnrDb = (mse <= 1e-12) ? 99.99 : (10.0 * log10((255.0 * 255.0) / mse));
            } else {
                const uint16_t *hwW = (const uint16_t *)hwYuv;
                const uint16_t *swW = (const uint16_t *)swYuv;
                size_t nWords = expectedBytes / 2u;
                for (size_t i = 0u; i < nWords; ++i) {
                    int h10 = (int)(hwW[i] >> 6);
                    int s10 = (int)(swW[i] >> 6);
                    int df  = abs(h10 - s10);
                    if (df > maxDiff) maxDiff = df;
                    mseSum += (double)(df * df);
                }
                double mse = mseSum / (double)nWords;
                psnrDb = (mse <= 1e-12) ? 99.99 : (10.0 * log10((1023.0 * 1023.0) / mse));
            }
        }
        if (swYuv) free(swYuv);

        char d[192];
        sprintf(d, "frames=%d/%d dxgi=%d inv=%d PSNR=%.2f dB max_diff=%d",
                capturedFrames, kPsnrFrames, dxgiWrappedFrames, ptsInversions, psnrDb, maxDiff);
        _snprintf(testName, sizeof(testName), "%s: B-Frame PTS & PSNR (>=48dB)", LabelPrefix);
        RecordResult(testName,
                     swOk && capturedFrames == kPsnrFrames && dxgiWrappedFrames == kPsnrFrames &&
                     ptsInversions == 0 && psnrDb >= 48.0,
                     d);
    } else {
        _snprintf(testName, sizeof(testName), "%s: B-Frame PTS & PSNR (>=48dB)", LabelPrefix);
        RecordResult(testName, FALSE, "Failed to capture initial frames or locate ffmpeg.exe");
    }
    if (hwYuv) free(hwYuv);
}

static void RunMfHevcSuite(
    LUID AdapterLuid,
    const char *FilterArg)
{
    (void)EnableLoadDriverPrivilege();

    HRESULT hrCo = CoInitializeEx(NULL, COINIT_MULTITHREADED);
    HRESULT hrMf = MFStartup(MF_VERSION, MFSTARTUP_NOSOCKET);
    if (FAILED(hrMf)) {
        char d[64];
        sprintf(d, "MFStartup failed hr=0x%08X", (unsigned)hrMf);
        RecordResult("MFStartup", FALSE, d);
        if (SUCCEEDED(hrCo)) CoUninitialize();
        return;
    }

    /* Reset KMD ISR/DPC latency counters */
    {
        VC7_ESCAPE_PACKET rst;
        memset(&rst, 0, sizeof(rst));
        rst.Magic   = VC7_ESCAPE_MAGIC;
        rst.Version = VC7_ESCAPE_VERSION;
        rst.Op      = Vc7EscapeResetCounters;
        LONG rstSt  = 0;
        (void)RunVc7Escape(AdapterLuid, &rst, sizeof(rst), &rstSt);
    }

    /* 1. MFTEnumEx Hardware MFT Discovery (HEVC & HEVC_ES) + dirid 13 DriverStore & Foreign GPU Check */
    {
        MFT_REGISTER_TYPE_INFO hevcIn   = { MFMediaType_Video, MFVideoFormat_HEVC };
        MFT_REGISTER_TYPE_INFO hevcEsIn = { MFMediaType_Video, MFVideoFormat_HEVC_ES };
        IMFActivate **ppAct = NULL;
        UINT32 countHevc = 0u, countEs = 0u;
        BOOL foundVc7 = FALSE;
        BOOL inDriverStore = FALSE;
        BOOL asyncAttrOk = FALSE;
        BOOL foreignRejectedOk = FALSE;
        WCHAR gotName[256] = { 0 };
        WCHAR dllPath[MAX_PATH] = { 0 };

        HRESULT hr1 = MFTEnumEx(MFT_CATEGORY_VIDEO_DECODER, MFT_ENUM_FLAG_HARDWARE,
                                &hevcIn, NULL, &ppAct, &countHevc);
        if (SUCCEEDED(hr1) && ppAct) {
            for (UINT32 i = 0u; i < countHevc; ++i) {
                GUID clsid = { 0 };
                (void)IMFActivate_GetGUID(ppAct[i], &MFT_TRANSFORM_CLSID_Attribute, &clsid);
                (void)IMFActivate_GetString(ppAct[i], &MFT_FRIENDLY_NAME_Attribute, gotName, 255u, NULL);
                if (memcmp(&clsid, &kClsidVc7HevcMft, sizeof(GUID)) == 0 ||
                    wcsstr(gotName, L"RasPutWin VideoCore VII") != NULL) {
                    foundVc7 = TRUE;
                    IMFTransform *mft = NULL;
                    if (SUCCEEDED(IMFActivate_ActivateObject(ppAct[i], &IID_IMFTransform, (void **)&mft)) && mft) {
                        HMODULE hMod = GetModuleHandleW(L"vc7hevcmft.dll");
                        if (hMod && GetModuleFileNameW(hMod, dllPath, MAX_PATH) > 0u) {
                            if (wcsstr(dllPath, L"DriverStore\\FileRepository") != NULL ||
                                wcsstr(dllPath, L"driverstore\\filerepository") != NULL) {
                                inDriverStore = TRUE;
                            }
                        }

                        IMFAttributes *mftAttr = NULL;
                        if (SUCCEEDED(IMFTransform_GetAttributes(mft, &mftAttr)) && mftAttr) {
                            UINT32 isAsync = 0u, isDyn = 0u, isD3d11 = 0u;
                            (void)IMFAttributes_GetUINT32(mftAttr, &MF_TRANSFORM_ASYNC, &isAsync);
                            (void)IMFAttributes_GetUINT32(mftAttr, &MFT_SUPPORT_DYNAMIC_FORMAT_CHANGE, &isDyn);
                            (void)IMFAttributes_GetUINT32(mftAttr, &MF_SA_D3D11_AWARE, &isD3d11);
                            asyncAttrOk = (isAsync != 0u && isDyn != 0u && isD3d11 != 0u) ? TRUE : FALSE;
                            (void)IMFAttributes_SetUINT32(mftAttr, &MF_TRANSFORM_ASYNC_UNLOCK, TRUE);
                            IMFAttributes_Release(mftAttr);
                        }

                        /* Verify foreign WARP D3D11 device returns MF_E_UNSUPPORTED_D3D_TYPE */
                        ID3D11Device *warpDev = NULL;
                        ID3D11DeviceContext *warpCtx = NULL;
                        if (SUCCEEDED(D3D11CreateDevice(NULL, D3D_DRIVER_TYPE_WARP, NULL, 0u,
                                                        NULL, 0u, D3D11_SDK_VERSION,
                                                        &warpDev, NULL, &warpCtx)) && warpDev) {
                            UINT warpTok = 0u;
                            IMFDXGIDeviceManager *warpMgr = NULL;
                            if (SUCCEEDED(MFCreateDXGIDeviceManager(&warpTok, &warpMgr)) && warpMgr) {
                                (void)IMFDXGIDeviceManager_ResetDevice(warpMgr, (IUnknown *)warpDev, warpTok);
                                HRESULT hrWarp = IMFTransform_ProcessMessage(
                                    mft, MFT_MESSAGE_SET_D3D_MANAGER, (ULONG_PTR)warpMgr);
                                foreignRejectedOk = (hrWarp == MF_E_UNSUPPORTED_D3D_TYPE) ? TRUE : FALSE;
                                IMFDXGIDeviceManager_Release(warpMgr);
                            }
                            if (warpCtx) ID3D11DeviceContext_Release(warpCtx);
                            ID3D11Device_Release(warpDev);
                        }

                        IMFShutdown *sd = NULL;
                        if (SUCCEEDED(IMFTransform_QueryInterface(mft, &IID_IMFShutdown, (void **)&sd)) && sd) {
                            (void)IMFShutdown_Shutdown(sd);
                            IMFShutdown_Release(sd);
                        }
                        IMFTransform_Release(mft);
                    }
                }
                IMFActivate_Release(ppAct[i]);
            }
            CoTaskMemFree(ppAct);
            ppAct = NULL;
        }

        HRESULT hr2 = MFTEnumEx(MFT_CATEGORY_VIDEO_DECODER, MFT_ENUM_FLAG_HARDWARE,
                                &hevcEsIn, NULL, &ppAct, &countEs);
        if (SUCCEEDED(hr2) && ppAct) {
            for (UINT32 i = 0u; i < countEs; ++i) IMFActivate_Release(ppAct[i]);
            CoTaskMemFree(ppAct);
        }

        char detail[320];
        _snprintf(detail, sizeof(detail) - 1,
                  "HEVC=%u HEVC_ES=%u name='%ls' dirid13=%d async=%d warpReject=%d",
                  countHevc, countEs, gotName, inDriverStore, asyncAttrOk, foreignRejectedOk);
        detail[sizeof(detail) - 1] = '\0';
        RecordResult("MFTEnumEx(MFT_ENUM_FLAG_HARDWARE) Discovery & dirid13",
                     SUCCEEDED(hr1) && SUCCEEDED(hr2) && countHevc >= 1u && countEs >= 1u &&
                     foundVc7 && inDriverStore && asyncAttrOk && foreignRejectedOk,
                     detail);
    }

    /* 2. Direct MFVideoFormat_HEVC_ES (hvcC length-prefixed) + Drain + Flush Gate */
    {
        /* Build a valid ISO/IEC 14496-15 hvcC record + 4-byte length-prefixed 64x64 8-bit IDR AU
         * from g_HevcIntraNal_8bit? Note g_HevcIntraNal_8bit is a standalone slice NAL whose VPS/SPS/PPS
         * were passed via DXVA_PicParams, so extract VPS/SPS/PPS + IDR from bbb_4kp60_8bit_22m.mp4
         * via uncompressed reader packet 0 + sequence header and repackage as hvcC + 4B lengths! */
        char clip8[MAX_PATH] = { 0 };
        WCHAR wclip8[MAX_PATH] = { 0 };
        BOOL hvccGateOk = FALSE;
        char hvccDetail[224] = "clip missing";

        if (ResolveClipPaths("bbb_4kp60_8bit_22m.mp4", clip8, sizeof(clip8), wclip8, MAX_PATH)) {
            IMFSourceReader *rawRd = NULL;
            if (SUCCEEDED(MFCreateSourceReaderFromURL(wclip8, NULL, &rawRd)) && rawRd) {
                IMFMediaType *natMt = NULL;
                UINT8 *annexSeq = NULL;
                UINT32 annexSeqLen = 0u;
                if (SUCCEEDED(IMFSourceReader_GetNativeMediaType(
                        rawRd, (DWORD)MF_SOURCE_READER_FIRST_VIDEO_STREAM, 0u, &natMt)) && natMt) {
                    (void)IMFMediaType_GetAllocatedBlob(natMt, &MF_MT_MPEG_SEQUENCE_HEADER,
                                                        &annexSeq, &annexSeqLen);
                    IMFMediaType_Release(natMt);
                }

                DWORD rSi = 0u, rFl = 0u;
                LONGLONG rTs = 0ll;
                IMFSample *rawSamp = NULL;
                (void)IMFSourceReader_ReadSample(
                    rawRd, (DWORD)MF_SOURCE_READER_FIRST_VIDEO_STREAM, 0u,
                    &rSi, &rFl, &rTs, &rawSamp);

                if (annexSeq && annexSeqLen > 12u && rawSamp) {
                    /* Split Annex-B VPS/SPS/PPS from annexSeq into an ISO/IEC 14496-15 hvcC blob */
                    UINT8 hvcc[1024];
                    memset(hvcc, 0, sizeof(hvcc));
                    hvcc[0]  = 1u;    /* configurationVersion = 1 */
                    hvcc[1]  = 0x01u; /* Main profile */
                    hvcc[13] = 0xF0u;
                    hvcc[16] = 0xFDu; /* chromaFormat = 1 */
                    hvcc[17] = 0xF8u; /* bitDepthLumaMinus8 = 0 */
                    hvcc[18] = 0xF8u; /* bitDepthChromaMinus8 = 0 */
                    hvcc[21] = 0x03u; /* lengthSizeMinusOne = 3 (4-byte BE NALU lengths) */

                    UINT32 hPos = 23u;
                    UINT32 nArrays = 0u;
                    UINT32 p = 0u;
                    while (p + 4u <= annexSeqLen) {
                        while (p + 3u <= annexSeqLen &&
                               !(annexSeq[p] == 0u && annexSeq[p + 1u] == 0u && annexSeq[p + 2u] == 1u)) {
                            p++;
                        }
                        if (p + 3u > annexSeqLen) break;
                        p += 3u;
                        UINT32 s = p, e = annexSeqLen;
                        while (p + 3u <= annexSeqLen) {
                            if (annexSeq[p] == 0u && annexSeq[p + 1u] == 0u && annexSeq[p + 2u] == 1u) {
                                e = (p > s && annexSeq[p - 1u] == 0u) ? (p - 1u) : p;
                                break;
                            }
                            p++;
                        }
                        UINT32 nlen = e - s;
                        if (nlen >= 2u && hPos + 5u + nlen <= sizeof(hvcc)) {
                            hvcc[hPos + 0u] = (annexSeq[s] >> 1u) & 0x3Fu;
                            hvcc[hPos + 1u] = 0u;
                            hvcc[hPos + 2u] = 1u; /* numNalus = 1 */
                            hvcc[hPos + 3u] = (UINT8)((nlen >> 8u) & 0xFFu);
                            hvcc[hPos + 4u] = (UINT8)(nlen & 0xFFu);
                            memcpy(hvcc + hPos + 5u, annexSeq + s, nlen);
                            hPos += 5u + nlen;
                            nArrays++;
                        }
                    }
                    hvcc[22] = (UINT8)nArrays;

                    /* Convert rawSamp Annex-B NALUs -> 4-byte BE length-prefixed buffer */
                    IMFMediaBuffer *rmb = NULL;
                    BYTE *rp = NULL;
                    DWORD rcb = 0u;
                    if (SUCCEEDED(IMFSample_ConvertToContiguousBuffer(rawSamp, &rmb)) && rmb &&
                        SUCCEEDED(IMFMediaBuffer_Lock(rmb, &rp, NULL, &rcb)) && rp && rcb > 8u) {
                        UINT8 *lpBuf = (UINT8 *)malloc(rcb + 256u);
                        UINT32 lpLen = 0u;
                        UINT32 q = 0u;
                        while (lpBuf && q + 3u <= rcb) {
                            while (q + 3u <= rcb && !(rp[q] == 0u && rp[q + 1u] == 0u && rp[q + 2u] == 1u)) q++;
                            if (q + 3u > rcb) break;
                            q += 3u;
                            UINT32 ns = q, ne = rcb;
                            while (q + 3u <= rcb) {
                                if (rp[q] == 0u && rp[q + 1u] == 0u && rp[q + 2u] == 1u) {
                                    ne = (q > ns && rp[q - 1u] == 0u) ? (q - 1u) : q;
                                    break;
                                }
                                q++;
                            }
                            UINT32 nl = ne - ns;
                            if (nl >= 2u) {
                                lpBuf[lpLen + 0u] = (UINT8)((nl >> 24u) & 0xFFu);
                                lpBuf[lpLen + 1u] = (UINT8)((nl >> 16u) & 0xFFu);
                                lpBuf[lpLen + 2u] = (UINT8)((nl >> 8u)  & 0xFFu);
                                lpBuf[lpLen + 3u] = (UINT8)(nl & 0xFFu);
                                memcpy(lpBuf + lpLen + 4u, rp + ns, nl);
                                lpLen += 4u + nl;
                            }
                        }
                        (void)IMFMediaBuffer_Unlock(rmb);
                        IMFMediaBuffer_Release(rmb);

                        /* Instantiate Hardware MFT directly, configure MFVideoFormat_HEVC_ES + hvcC,
                         * decode 1 IDR frame, Drain (verify METransformDrainComplete), and Flush! */
                        MFT_REGISTER_TYPE_INFO esInfo = { MFMediaType_Video, MFVideoFormat_HEVC_ES };
                        IMFActivate **esAct = NULL;
                        UINT32 esCnt = 0u;
                        if (lpBuf && lpLen > 0u &&
                            SUCCEEDED(MFTEnumEx(MFT_CATEGORY_VIDEO_DECODER, MFT_ENUM_FLAG_HARDWARE,
                                                &esInfo, NULL, &esAct, &esCnt)) && esCnt > 0u) {
                            IMFTransform *mft = NULL;
                            if (SUCCEEDED(IMFActivate_ActivateObject(esAct[0], &IID_IMFTransform, (void **)&mft)) && mft) {
                                IMFAttributes *ma = NULL;
                                if (SUCCEEDED(IMFTransform_GetAttributes(mft, &ma)) && ma) {
                                    (void)IMFAttributes_SetUINT32(ma, &MF_TRANSFORM_ASYNC_UNLOCK, TRUE);
                                    IMFAttributes_Release(ma);
                                }

                                IMFMediaType *inMt = NULL, *outMt = NULL;
                                (void)MFCreateMediaType(&inMt);
                                (void)IMFMediaType_SetGUID(inMt, &MF_MT_MAJOR_TYPE, &MFMediaType_Video);
                                (void)IMFMediaType_SetGUID(inMt, &MF_MT_SUBTYPE, &MFVideoFormat_HEVC_ES);
                                (void)IMFMediaType_SetBlob(inMt, &MF_MT_MPEG_SEQUENCE_HEADER, hvcc, hPos);

                                HRESULT hIn  = IMFTransform_SetInputType(mft, 0u, inMt, 0u);
                                HRESULT hAv  = IMFTransform_GetOutputAvailableType(mft, 0u, 0u, &outMt);
                                HRESULT hOut = (SUCCEEDED(hAv) && outMt)
                                    ? IMFTransform_SetOutputType(mft, 0u, outMt, 0u) : E_FAIL;

                                IMFMediaEventGenerator *meg = NULL;
                                (void)IMFTransform_QueryInterface(mft, &IID_IMFMediaEventGenerator, (void **)&meg);
                                (void)IMFTransform_ProcessMessage(mft, MFT_MESSAGE_NOTIFY_BEGIN_STREAMING, 0u);
                                (void)IMFTransform_ProcessMessage(mft, MFT_MESSAGE_NOTIFY_START_OF_STREAM, 0u);

                                BOOL gotNeed = FALSE, gotHave = FALSE, gotDrain = FALSE;
                                if (SUCCEEDED(hIn) && SUCCEEDED(hOut) && meg) {
                                    IMFMediaEvent *ev = NULL;
                                    if (SUCCEEDED(IMFMediaEventGenerator_GetEvent(meg, 0u, &ev)) && ev) {
                                        MediaEventType met = 0;
                                        (void)IMFMediaEvent_GetType(ev, &met);
                                        gotNeed = (met == METransformNeedInput) ? TRUE : FALSE;
                                        IMFMediaEvent_Release(ev);
                                    }

                                    IMFSample *inS = NULL;
                                    IMFMediaBuffer *inB = NULL;
                                    BYTE *ibp = NULL;
                                    (void)MFCreateMemoryBuffer(lpLen, &inB);
                                    (void)IMFMediaBuffer_Lock(inB, &ibp, NULL, NULL);
                                    memcpy(ibp, lpBuf, lpLen);
                                    (void)IMFMediaBuffer_Unlock(inB);
                                    (void)IMFMediaBuffer_SetCurrentLength(inB, lpLen);
                                    (void)MFCreateSample(&inS);
                                    (void)IMFSample_AddBuffer(inS, inB);
                                    (void)IMFSample_SetSampleTime(inS, 123456ll);

                                    HRESULT hPi = IMFTransform_ProcessInput(mft, 0u, inS, 0u);
                                    IMFSample_Release(inS);
                                    IMFMediaBuffer_Release(inB);

                                    HRESULT hDr = IMFTransform_ProcessMessage(mft, MFT_MESSAGE_COMMAND_DRAIN, 0u);
                                    (void)hPi; (void)hDr;

                                    for (int step = 0; step < 6 && (!gotHave || !gotDrain); ++step) {
                                        ev = NULL;
                                        if (FAILED(IMFMediaEventGenerator_GetEvent(meg, 0u, &ev)) || !ev) break;
                                        MediaEventType met = 0;
                                        (void)IMFMediaEvent_GetType(ev, &met);
                                        IMFMediaEvent_Release(ev);
                                        if (met == METransformHaveOutput) {
                                            MFT_OUTPUT_DATA_BUFFER odb;
                                            DWORD st = 0u;
                                            memset(&odb, 0, sizeof(odb));
                                            if (SUCCEEDED(IMFTransform_ProcessOutput(mft, 0u, 1u, &odb, &st)) && odb.pSample) {
                                                LONGLONG outTs = 0ll;
                                                (void)IMFSample_GetSampleTime(odb.pSample, &outTs);
                                                if (outTs == 123456ll) gotHave = TRUE;
                                                IMFSample_Release(odb.pSample);
                                            }
                                        } else if (met == METransformDrainComplete) {
                                            gotDrain = TRUE;
                                        }
                                    }
                                }

                                HRESULT hFl = IMFTransform_ProcessMessage(mft, MFT_MESSAGE_COMMAND_FLUSH, 0u);
                                hvccGateOk = (gotNeed && gotHave && gotDrain && SUCCEEDED(hFl)) ? TRUE : FALSE;
                                sprintf(hvccDetail, "hvcC=%uB lp=%uB Need=%d Have=%d DrainComplete=%d Flush=0x%08X",
                                        hPos, lpLen, gotNeed, gotHave, gotDrain, (unsigned)hFl);

                                if (meg) IMFMediaEventGenerator_Release(meg);
                                if (outMt) IMFMediaType_Release(outMt);
                                if (inMt) IMFMediaType_Release(inMt);
                                IMFShutdown *sd = NULL;
                                if (SUCCEEDED(IMFTransform_QueryInterface(mft, &IID_IMFShutdown, (void **)&sd)) && sd) {
                                    (void)IMFShutdown_Shutdown(sd);
                                    IMFShutdown_Release(sd);
                                }
                                IMFTransform_Release(mft);
                            }
                            for (UINT32 i = 0u; i < esCnt; ++i) IMFActivate_Release(esAct[i]);
                            CoTaskMemFree(esAct);
                        }
                        if (lpBuf) free(lpBuf);
                    } else if (rmb) {
                        IMFMediaBuffer_Release(rmb);
                    }
                }
                if (rawSamp) IMFSample_Release(rawSamp);
                if (annexSeq) CoTaskMemFree(annexSeq);
                IMFSourceReader_Release(rawRd);
            }
        }
        RecordResult("MFVideoFormat_HEVC_ES (hvcC) + Drain & Flush", hvccGateOk, hvccDetail);
    }

    /* 3. Run isolated 4Kp60 8-bit & 10-bit MP4 SourceReader hardware decode gates */
    char ffExe[MAX_PATH] = { 0 };
    (void)FindFfmpegExe(ffExe, sizeof(ffExe));

    BOOL run8  = (!FilterArg || strcmp(FilterArg, "10bit") != 0);
    BOOL run10 = (!FilterArg || strcmp(FilterArg, "8bit")  != 0);

    if (run8) {
        RunMfHevcClipGate(AdapterLuid, ffExe,
                          "bbb_4kp60_8bit_22m.mp4", FALSE, "MF 4Kp60 8-bit MP4");
    }
    if (run10) {
        RunMfHevcClipGate(AdapterLuid, ffExe,
                          "bbb_4kp60_10bit_25m.mp4", TRUE, "MF 4Kp60 10-bit MP4");
    }

    /* Snapshot cumulative 600+ frame decode & teardown storm telemetry */
    VC7_NODE1_ESCAPE_PACKET telStorm;
    memset(&telStorm, 0, sizeof(telStorm));
    {
        VC7_KMT_API kmtStorm;
        if (LoadVc7KmtApi(&kmtStorm)) {
            D3DKMT_OPENADAPTERFROMLUID oaStorm;
            memset(&oaStorm, 0, sizeof(oaStorm));
            oaStorm.AdapterLuid = AdapterLuid;
            if (kmtStorm.OpenAdapterFromLuid(&oaStorm) == 0) {
                (void)QueryNode1Diag(&kmtStorm, oaStorm.hAdapter, Vc7Node1EscQueryTelemetry, 0, 0, 0, 0, &telStorm);
                D3DKMT_CLOSEADAPTER caStorm = { oaStorm.hAdapter };
                kmtStorm.CloseAdapter(&caStorm);
            }
        }
    }

    /* Measure steady-state 60 Hz ISR/DPC latency across direct zero-copy 4K 10-bit Hardware MFT
     * frames (isolated from multi-threaded MFWorkQueue lock-storm & teardown TLBI shootdowns) */
    VC7_NODE1_ESCAPE_PACKET telSteady;
    BOOL steadyOk = FALSE;
    memset(&telSteady, 0, sizeof(telSteady));
    {
        WCHAR steadyPath[MAX_PATH] = { 0 };
        char steadyNarrow[MAX_PATH] = { 0 };
        if (ResolveClipPaths("bbb_4kp60_10bit_25m.mp4", steadyNarrow, sizeof(steadyNarrow), steadyPath, MAX_PATH)) {
            UINT8 *seqBlob = NULL;
            UINT32 seqLen  = 0u;
            IMFSample *idrSamp = NULL;
            IMFSourceReader *rawRdS = NULL;
            if (SUCCEEDED(MFCreateSourceReaderFromURL(steadyPath, NULL, &rawRdS)) && rawRdS) {
                IMFMediaType *natMtS = NULL;
                if (SUCCEEDED(IMFSourceReader_GetNativeMediaType(
                        rawRdS, (DWORD)MF_SOURCE_READER_FIRST_VIDEO_STREAM, 0u, &natMtS)) && natMtS) {
                    (void)IMFMediaType_GetAllocatedBlob(natMtS, &MF_MT_MPEG_SEQUENCE_HEADER, &seqBlob, &seqLen);
                    IMFMediaType_Release(natMtS);
                }
                DWORD rSi = 0u, rFl = 0u;
                LONGLONG rTs = 0ll;
                (void)IMFSourceReader_ReadSample(
                    rawRdS, (DWORD)MF_SOURCE_READER_FIRST_VIDEO_STREAM, 0u, &rSi, &rFl, &rTs, &idrSamp);
                IMFSourceReader_Release(rawRdS);
            }

            IDXGIFactory1 *facS = NULL;
            IDXGIAdapter1 *adpS = NULL;
            if (idrSamp && seqBlob && seqLen > 8u &&
                SUCCEEDED(CreateDXGIFactory1(&IID_IDXGIFactory1, (void **)&facS)) && facS) {
                for (UINT i = 0u; ; ++i) {
                    IDXGIAdapter1 *cand = NULL;
                    if (IDXGIFactory1_EnumAdapters1(facS, i, &cand) == DXGI_ERROR_NOT_FOUND) break;
                    DXGI_ADAPTER_DESC1 d;
                    if (SUCCEEDED(IDXGIAdapter1_GetDesc1(cand, &d)) &&
                        d.AdapterLuid.LowPart == AdapterLuid.LowPart &&
                        d.AdapterLuid.HighPart == AdapterLuid.HighPart) {
                        adpS = cand;
                        break;
                    }
                    IDXGIAdapter1_Release(cand);
                }
                IDXGIFactory1_Release(facS);
            }
            D3D_FEATURE_LEVEL flReqS[] = { D3D_FEATURE_LEVEL_10_1, D3D_FEATURE_LEVEL_10_0 };
            D3D_FEATURE_LEVEL flGotS   = D3D_FEATURE_LEVEL_10_0;
            ID3D11Device *devS = NULL;
            ID3D11DeviceContext *ctxS = NULL;
            if (adpS && SUCCEEDED(D3D11CreateDevice((IDXGIAdapter *)adpS, D3D_DRIVER_TYPE_UNKNOWN, NULL,
                                                    D3D11_CREATE_DEVICE_VIDEO_SUPPORT, flReqS, 2u,
                                                    D3D11_SDK_VERSION, &devS, &flGotS, &ctxS))) {
                ID3D10Multithread *mtS = NULL;
                if (SUCCEEDED(ID3D11Device_QueryInterface(devS, &IID_ID3D10Multithread, (void **)&mtS)) && mtS) {
                    (void)ID3D10Multithread_SetMultithreadProtected(mtS, TRUE);
                    ID3D10Multithread_Release(mtS);
                }
                UINT tokS = 0u;
                IMFDXGIDeviceManager *mgrS = NULL;
                if (SUCCEEDED(MFCreateDXGIDeviceManager(&tokS, &mgrS)) && mgrS &&
                    SUCCEEDED(IMFDXGIDeviceManager_ResetDevice(mgrS, (IUnknown *)devS, tokS))) {
                    MFT_REGISTER_TYPE_INFO hevcInfoS = { MFMediaType_Video, MFVideoFormat_HEVC };
                    IMFActivate **actS = NULL;
                    UINT32 cntS = 0u;
                    if (SUCCEEDED(MFTEnumEx(MFT_CATEGORY_VIDEO_DECODER, MFT_ENUM_FLAG_HARDWARE,
                                            &hevcInfoS, NULL, &actS, &cntS)) && cntS > 0u) {
                        IMFTransform *mftS = NULL;
                        if (SUCCEEDED(IMFActivate_ActivateObject(actS[0], &IID_IMFTransform, (void **)&mftS)) && mftS) {
                            IMFAttributes *maS = NULL;
                            if (SUCCEEDED(IMFTransform_GetAttributes(mftS, &maS)) && maS) {
                                (void)IMFAttributes_SetUINT32(maS, &MF_TRANSFORM_ASYNC_UNLOCK, TRUE);
                                IMFAttributes_Release(maS);
                            }
                            (void)IMFTransform_ProcessMessage(mftS, MFT_MESSAGE_SET_D3D_MANAGER, (ULONG_PTR)mgrS);

                            IMFMediaType *inMtS = NULL, *outMtS = NULL;
                            (void)MFCreateMediaType(&inMtS);
                            (void)IMFMediaType_SetGUID(inMtS, &MF_MT_MAJOR_TYPE, &MFMediaType_Video);
                            (void)IMFMediaType_SetGUID(inMtS, &MF_MT_SUBTYPE, &MFVideoFormat_HEVC);
                            (void)IMFMediaType_SetBlob(inMtS, &MF_MT_MPEG_SEQUENCE_HEADER, seqBlob, seqLen);
                            HRESULT hInS  = IMFTransform_SetInputType(mftS, 0u, inMtS, 0u);
                            HRESULT hAvS  = IMFTransform_GetOutputAvailableType(mftS, 0u, 0u, &outMtS);
                            HRESULT hOutS = (SUCCEEDED(hAvS) && outMtS)
                                ? IMFTransform_SetOutputType(mftS, 0u, outMtS, 0u) : E_FAIL;

                            IMFMediaEventGenerator *megS = NULL;
                            (void)IMFTransform_QueryInterface(mftS, &IID_IMFMediaEventGenerator, (void **)&megS);
                            (void)IMFTransform_ProcessMessage(mftS, MFT_MESSAGE_NOTIFY_BEGIN_STREAMING, 0u);

                            int steadyDecoded = 0;
                            if (SUCCEEDED(hInS) && SUCCEEDED(hOutS) && megS) {
                                for (int iter = 0; iter < 10; ++iter) {
                                    if (iter == 2) {
                                        Sleep(16);
                                        VC7_ESCAPE_PACKET rstS;
                                        memset(&rstS, 0, sizeof(rstS));
                                        rstS.Magic   = VC7_ESCAPE_MAGIC;
                                        rstS.Version = VC7_ESCAPE_VERSION;
                                        rstS.Op      = Vc7EscapeResetCounters;
                                        LONG rstStS  = 0;
                                        (void)RunVc7Escape(AdapterLuid, &rstS, sizeof(rstS), &rstStS);
                                    }
                                    (void)IMFTransform_ProcessMessage(mftS, MFT_MESSAGE_NOTIFY_START_OF_STREAM, 0u);
                                    IMFMediaEvent *evS = NULL;
                                    if (FAILED(IMFMediaEventGenerator_GetEvent(megS, 0u, &evS)) || !evS) break;
                                    IMFMediaEvent_Release(evS);

                                    (void)IMFSample_SetSampleTime(idrSamp, (LONGLONG)iter * 166667ll);
                                    if (FAILED(IMFTransform_ProcessInput(mftS, 0u, idrSamp, 0u))) break;
                                    (void)IMFTransform_ProcessMessage(mftS, MFT_MESSAGE_COMMAND_DRAIN, 0u);

                                    BOOL gotFrame = FALSE, gotDrain = FALSE;
                                    for (int stp = 0; stp < 6 && (!gotFrame || !gotDrain); ++stp) {
                                        evS = NULL;
                                        if (FAILED(IMFMediaEventGenerator_GetEvent(megS, 0u, &evS)) || !evS) break;
                                        MediaEventType metS = 0;
                                        (void)IMFMediaEvent_GetType(evS, &metS);
                                        IMFMediaEvent_Release(evS);
                                        if (metS == METransformHaveOutput) {
                                            MFT_OUTPUT_DATA_BUFFER odbS;
                                            DWORD stFlags = 0u;
                                            memset(&odbS, 0, sizeof(odbS));
                                            if (SUCCEEDED(IMFTransform_ProcessOutput(mftS, 0u, 1u, &odbS, &stFlags)) &&
                                                odbS.pSample) {
                                                gotFrame = TRUE;
                                                IMFSample_Release(odbS.pSample);
                                            }
                                        } else if (metS == METransformDrainComplete) {
                                            gotDrain = TRUE;
                                        }
                                    }
                                    if (iter >= 2 && gotFrame && gotDrain) {
                                        steadyDecoded++;
                                    }
                                    Sleep(16);
                                }
                            }
                            if (steadyDecoded == 8) {
                                VC7_KMT_API kmtS;
                                if (LoadVc7KmtApi(&kmtS)) {
                                    D3DKMT_OPENADAPTERFROMLUID oaS;
                                    memset(&oaS, 0, sizeof(oaS));
                                    oaS.AdapterLuid = AdapterLuid;
                                    if (kmtS.OpenAdapterFromLuid(&oaS) == 0) {
                                        steadyOk = QueryNode1Diag(&kmtS, oaS.hAdapter,
                                                                  Vc7Node1EscQueryTelemetry, 0, 0, 0, 0, &telSteady);
                                        D3DKMT_CLOSEADAPTER caS = { oaS.hAdapter };
                                        kmtS.CloseAdapter(&caS);
                                    }
                                }
                            }
                            if (megS) IMFMediaEventGenerator_Release(megS);
                            if (outMtS) IMFMediaType_Release(outMtS);
                            if (inMtS) IMFMediaType_Release(inMtS);
                            IMFShutdown *sdS = NULL;
                            if (SUCCEEDED(IMFTransform_QueryInterface(mftS, &IID_IMFShutdown, (void **)&sdS)) && sdS) {
                                (void)IMFShutdown_Shutdown(sdS);
                                IMFShutdown_Release(sdS);
                            }
                            IMFTransform_Release(mftS);
                        }
                        for (UINT32 i = 0u; i < cntS; ++i) IMFActivate_Release(actS[i]);
                        CoTaskMemFree(actS);
                    }
                }
                if (mgrS) IMFDXGIDeviceManager_Release(mgrS);
                if (ctxS) ID3D11DeviceContext_Release(ctxS);
                if (devS) ID3D11Device_Release(devS);
            }
            if (adpS) IDXGIAdapter1_Release(adpS);
            if (idrSamp) IMFSample_Release(idrSamp);
            if (seqBlob) CoTaskMemFree(seqBlob);
        }
    }

    /* 4. Final Node 1 Telemetry, Zero-MMU-Fault & Zero-Leak Gate */
    {
        VC7_KMT_API kmt;
        if (LoadVc7KmtApi(&kmt)) {
            D3DKMT_OPENADAPTERFROMLUID oa;
            memset(&oa, 0, sizeof(oa));
            oa.AdapterLuid = AdapterLuid;
            if (kmt.OpenAdapterFromLuid(&oa) == 0) {
                VC7_NODE1_ESCAPE_PACKET tel;
                BOOL ok = QueryNode1Diag(&kmt, oa.hAdapter, Vc7Node1EscQueryTelemetry, 0, 0, 0, 0, &tel);
                ULONGLONG minFrames = (run8 && run10) ? 600ull : 300ull;
                char d[320];
                snprintf(d, sizeof(d),
                         "Frames=%llu P1Err=%llu MMUFaults=%llu Slices=%u Ctx=%u Steady=(avg=%.1f,max=%u,>15=%u,cpu=0x%X,%u us) Storm=(%u,%u us)",
                         (unsigned long long)tel.Node1FramesDecoded,
                         (unsigned long long)tel.Node1Phase1Errors,
                         (unsigned long long)tel.MmuFaultCount,
                         tel.HevcActiveSlices, tel.HevcContextCount,
                         (double)(telSteady.Base.Reserved & 0xFFFFu) / 10.0,
                         telSteady.Base.MaxIsrTimeUs,
                         (telSteady.Base.Reserved >> 24) & 0xFFu,
                         (telSteady.Base.Reserved >> 16) & 0xFFu,
                         telSteady.Base.MaxDpcTimeUs,
                         telStorm.Base.MaxIsrTimeUs, telStorm.Base.MaxDpcTimeUs);
                RecordResult("HEVC-WP6 Node1 Telemetry & Zero-Leak Gate",
                             ok && steadyOk && tel.Node1FramesDecoded >= minFrames &&
                             telStorm.Node1Phase1Errors == 0ull &&
                             telSteady.Node1Phase1Errors == 0ull &&
                             tel.Node1Phase1Errors == 0ull &&
                             telStorm.MmuFaultCount == 0ull &&
                             telSteady.MmuFaultCount == 0ull &&
                             tel.MmuFaultCount == 0ull &&
                             tel.HevcActiveSlices == 0u &&
                             tel.HevcContextCount == 0u &&
                             CheckSteadyIsrGate(&telSteady.Base) &&
                             telSteady.Base.MaxDpcTimeUs <= 50u,
                             d);
                D3DKMT_CLOSEADAPTER ca = { oa.hAdapter };
                kmt.CloseAdapter(&ca);
            }
        }
    }

    (void)MFShutdown();
    if (SUCCEEDED(hrCo)) CoUninitialize();
}

/* =========================================================================
 * Inbox Windows 11 IMFMediaEngine Fullscreen HDMI0 Playback & CPU/Drop Gate
 * ========================================================================= */

typedef struct _VC7_ME_NOTIFY {
    IMFMediaEngineNotify iface;
    volatile LONG        RefCount;
    volatile LONG        CanPlay;
    volatile LONG        Ended;
    volatile LONG        Error;
} VC7_ME_NOTIFY;

static HRESULT STDMETHODCALLTYPE Vc7MeNotify_QueryInterface(
    IMFMediaEngineNotify *This, REFIID riid, void **ppv)
{
    if (!ppv) return E_POINTER;
    if (memcmp(riid, &IID_IUnknown, sizeof(GUID)) == 0 ||
        memcmp(riid, &IID_IMFMediaEngineNotify, sizeof(GUID)) == 0) {
        *ppv = This;
        InterlockedIncrement(&((VC7_ME_NOTIFY *)This)->RefCount);
        return S_OK;
    }
    *ppv = NULL;
    return E_NOINTERFACE;
}

static ULONG STDMETHODCALLTYPE Vc7MeNotify_AddRef(IMFMediaEngineNotify *This)
{
    return (ULONG)InterlockedIncrement(&((VC7_ME_NOTIFY *)This)->RefCount);
}

static ULONG STDMETHODCALLTYPE Vc7MeNotify_Release(IMFMediaEngineNotify *This)
{
    return (ULONG)InterlockedDecrement(&((VC7_ME_NOTIFY *)This)->RefCount);
}

static HRESULT STDMETHODCALLTYPE Vc7MeNotify_EventNotify(
    IMFMediaEngineNotify *This, DWORD event, DWORD_PTR param1, DWORD param2)
{
    (void)param1; (void)param2;
    VC7_ME_NOTIFY *n = (VC7_ME_NOTIFY *)This;
    if (event == MF_MEDIA_ENGINE_EVENT_CANPLAY || event == MF_MEDIA_ENGINE_EVENT_CANPLAYTHROUGH) {
        InterlockedExchange(&n->CanPlay, 1);
    } else if (event == MF_MEDIA_ENGINE_EVENT_ENDED) {
        InterlockedExchange(&n->Ended, 1);
    } else if (event == MF_MEDIA_ENGINE_EVENT_ERROR) {
        InterlockedExchange(&n->Error, 1);
    }
    return S_OK;
}

static IMFMediaEngineNotifyVtbl g_Vc7MeNotifyVtbl = {
    Vc7MeNotify_QueryInterface,
    Vc7MeNotify_AddRef,
    Vc7MeNotify_Release,
    Vc7MeNotify_EventNotify
};

static uint64_t FileTimeToU64(const FILETIME *ft)
{
    return ((uint64_t)ft->dwHighDateTime << 32) | (uint64_t)ft->dwLowDateTime;
}

static int RunMfMediaEnginePlay(
    LUID AdapterLuid,
    ID3D11Device *Dev,
    ID3D11DeviceContext *Ctx,
    const char *ClipArg,
    int DurationSec,
    BOOL LoopForever,
    BOOL UseDcompHwnd,
    int WindowedMode)
{
    (void)Ctx;
    (void)EnableLoadDriverPrivilege();
    const char *clipName = (ClipArg && ClipArg[0]) ? ClipArg : "bbb_4kp60_10bit_25m.mp4";
    char narrowPath[MAX_PATH] = { 0 };
    WCHAR widePath[MAX_PATH]  = { 0 };
    if (GetFileAttributesA(clipName) != INVALID_FILE_ATTRIBUTES) {
        strncpy(narrowPath, clipName, sizeof(narrowPath) - 1);
        MultiByteToWideChar(CP_UTF8, 0, narrowPath, -1, widePath, MAX_PATH);
    } else if (!ResolveClipPaths(clipName, narrowPath, sizeof(narrowPath), widePath, MAX_PATH)) {
        printf("FATAL: Could not find clip '%s'\n", clipName);
        return 1;
    }

    HRESULT hrCo = CoInitializeEx(NULL, COINIT_MULTITHREADED);
    HRESULT hrMf = MFStartup(MF_VERSION, MFSTARTUP_NOSOCKET);
    if (FAILED(hrMf)) {
        printf("FATAL: MFStartup failed hr=0x%08X\n", (unsigned)hrMf);
        if (SUCCEEDED(hrCo)) CoUninitialize();
        return 1;
    }

    {
        ID3D10Multithread *mt = NULL;
        if (SUCCEEDED(ID3D11Device_QueryInterface(Dev, &IID_ID3D10Multithread, (void **)&mt)) && mt) {
            (void)ID3D10Multithread_SetMultithreadProtected(mt, TRUE);
            ID3D10Multithread_Release(mt);
        }
    }

    int scrW = GetSystemMetrics(SM_CXSCREEN);
    int scrH = GetSystemMetrics(SM_CYSCREEN);
    if (scrW <= 0) scrW = 1280;
    if (scrH <= 0) scrH = 720;

    int wndX = 0, wndY = 0, wndW = scrW, wndH = scrH;
    if (WindowedMode == 2) {
        wndW = 640;
        wndH = 360;
        wndX = (scrW > wndW + 24) ? ((scrW - wndW - 24) & ~15) : 0;
        wndY = (scrH > wndH + 64) ? ((scrH - wndH - 64) & ~15) : 0;
    } else if (WindowedMode != 0) {
        wndW = (scrW * 3) / 4;
        wndH = (scrH * 3) / 4;
        wndW &= ~15;
        wndH &= ~15;
        if (wndW < 640) wndW = 640;
        if (wndH < 360) wndH = 360;
        wndX = (scrW - wndW) / 2;
        wndY = (scrH - wndH) / 2;
    }

    WNDCLASSW wc;
    memset(&wc, 0, sizeof(wc));
    wc.lpfnWndProc   = DefWindowProcW;
    wc.hInstance     = GetModuleHandleW(NULL);
    wc.lpszClassName = L"Vc7MfPlayWnd";
    (void)RegisterClassW(&wc);

    HWND hwnd = CreateWindowExW(
        WS_EX_TOPMOST, L"Vc7MfPlayWnd", L"RasPutWin IMFMediaEngine 4Kp60 HEVC",
        WS_POPUP | WS_VISIBLE, wndX, wndY, wndW, wndH, NULL, NULL, wc.hInstance, NULL);
    {
        /* Disable Windows 11 rounded-corner clip geometry so DWM can promote YUV MPO3 */
        HMODULE hDwm = LoadLibraryW(L"dwmapi.dll");
        if (hDwm) {
            typedef HRESULT (WINAPI *PFN_DwmSetWindowAttribute)(HWND, DWORD, LPCVOID, DWORD);
            PFN_DwmSetWindowAttribute pfnDwmSetAttr =
                (PFN_DwmSetWindowAttribute)(void *)GetProcAddress(hDwm, "DwmSetWindowAttribute");
            if (pfnDwmSetAttr) {
                DWORD cornerPref = 1u; /* DWMWCP_DONOTROUND */
                (void)pfnDwmSetAttr(hwnd, 33u /* DWMWA_WINDOW_CORNER_PREFERENCE */, &cornerPref, sizeof(cornerPref));
            }
            FreeLibrary(hDwm);
        }
    }
    /* Call ShowWindow twice so STARTUPINFO wShowWindow=SW_HIDE from parent shells cannot hide hwnd */
    ShowWindow(hwnd, SW_SHOWNORMAL);
    ShowWindow(hwnd, SW_SHOW);
    BringWindowToTop(hwnd);
    SetForegroundWindow(hwnd);
    UpdateWindow(hwnd);
    SetCursorPos(scrW - 1, scrH - 1);

    IDXGISwapChain1 *swapChain   = NULL;
    HMODULE          hDcompMod   = NULL;
    VC7_DCompDevice *dcompDev    = NULL;
    VC7_DCompTarget *dcompTarget = NULL;
    VC7_DCompVisual *dcompVisual = NULL;

    if (UseDcompHwnd) {
        /* Let IMFMediaEngine own its DirectComposition target/visual on hwnd and commit per frame */
        (void)hDcompMod;
    } else {
        IDXGIDevice *dxgiDev = NULL;
        IDXGIAdapter *dxgiAdp = NULL;
        IDXGIFactory2 *dxgiFac = NULL;
        (void)ID3D11Device_QueryInterface(Dev, &IID_IDXGIDevice, (void **)&dxgiDev);
        if (dxgiDev) (void)IDXGIDevice_GetAdapter(dxgiDev, &dxgiAdp);
        if (dxgiAdp) (void)IDXGIAdapter_GetParent(dxgiAdp, &IID_IDXGIFactory2, (void **)&dxgiFac);

        DXGI_SWAP_CHAIN_DESC1 scd;
        memset(&scd, 0, sizeof(scd));
        scd.Width       = (UINT)wndW;
        scd.Height      = (UINT)wndH;
        scd.Format      = DXGI_FORMAT_B8G8R8A8_UNORM;
        scd.SampleDesc.Count = 1u;
        scd.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
        scd.BufferCount = 3u;
        scd.SwapEffect  = DXGI_SWAP_EFFECT_FLIP_DISCARD;
        scd.Scaling     = DXGI_SCALING_STRETCH;
        scd.AlphaMode   = DXGI_ALPHA_MODE_IGNORE;

        HRESULT hrSc = dxgiFac ? IDXGIFactory2_CreateSwapChainForHwnd(
            dxgiFac, (IUnknown *)Dev, hwnd, &scd, NULL, NULL, &swapChain) : E_FAIL;
        if (dxgiFac) IDXGIFactory2_Release(dxgiFac);
        if (dxgiAdp) IDXGIAdapter_Release(dxgiAdp);
        if (dxgiDev) IDXGIDevice_Release(dxgiDev);
        if (FAILED(hrSc) || !swapChain) {
            printf("FATAL: CreateSwapChainForHwnd failed hr=0x%08X\n", (unsigned)hrSc);
            DestroyWindow(hwnd);
            (void)MFShutdown();
            if (SUCCEEDED(hrCo)) CoUninitialize();
            return 1;
        }
    }

    UINT resetTok = 0u;
    IMFDXGIDeviceManager *dxgiMgr = NULL;
    (void)MFCreateDXGIDeviceManager(&resetTok, &dxgiMgr);
    (void)IMFDXGIDeviceManager_ResetDevice(dxgiMgr, (IUnknown *)Dev, resetTok);

    VC7_ME_NOTIFY notify;
    memset(&notify, 0, sizeof(notify));
    notify.iface.lpVtbl = &g_Vc7MeNotifyVtbl;
    notify.RefCount     = 1;

    IMFAttributes *meAttr = NULL;
    (void)MFCreateAttributes(&meAttr, 5u);
    (void)IMFAttributes_SetUnknown(meAttr, &MF_MEDIA_ENGINE_CALLBACK, (IUnknown *)&notify.iface);
    (void)IMFAttributes_SetUnknown(meAttr, &MF_MEDIA_ENGINE_DXGI_MANAGER, (IUnknown *)dxgiMgr);
    if (UseDcompHwnd) {
        if (dcompVisual) {
            (void)IMFAttributes_SetUnknown(meAttr, &MF_MEDIA_ENGINE_PLAYBACK_VISUAL, (IUnknown *)dcompVisual);
        } else {
            (void)IMFAttributes_SetUINT64(meAttr, &MF_MEDIA_ENGINE_PLAYBACK_HWND, (UINT64)(ULONG_PTR)hwnd);
        }
    } else {
        (void)IMFAttributes_SetUINT32(meAttr, &MF_MEDIA_ENGINE_VIDEO_OUTPUT_FORMAT, DXGI_FORMAT_B8G8R8A8_UNORM);
    }

    HRESULT hr = S_OK;

    IMFMediaEngineClassFactory *meFac = NULL;
    hr = CoCreateInstance(&CLSID_MFMediaEngineClassFactory, NULL, CLSCTX_INPROC_SERVER,
                          &IID_IMFMediaEngineClassFactory, (void **)&meFac);
    IMFMediaEngine *engine = NULL;
    if (SUCCEEDED(hr) && meFac) {
        hr = IMFMediaEngineClassFactory_CreateInstance(meFac, 0u, meAttr, &engine);
        IMFMediaEngineClassFactory_Release(meFac);
    }
    IMFAttributes_Release(meAttr);

    if (FAILED(hr) || !engine) {
        printf("FATAL: IMFMediaEngine CreateInstance failed hr=0x%08X\n", (unsigned)hr);
        IMFDXGIDeviceManager_Release(dxgiMgr);
        if (dcompVisual) dcompVisual->lpVtbl->Release(dcompVisual);
        if (dcompTarget) dcompTarget->lpVtbl->Release(dcompTarget);
        if (dcompDev)    dcompDev->lpVtbl->Release(dcompDev);
        if (hDcompMod)   FreeLibrary(hDcompMod);
        if (swapChain)   IDXGISwapChain1_Release(swapChain);
        DestroyWindow(hwnd);
        (void)MFShutdown();
        if (SUCCEEDED(hrCo)) CoUninitialize();
        return 1;
    }

    IMFMediaEngineEx *engineEx = NULL;
    (void)IMFMediaEngine_QueryInterface(engine, &IID_IMFMediaEngineEx, (void **)&engineEx);
    (void)IMFMediaEngine_SetMuted(engine, TRUE);
    if (LoopForever) {
        (void)IMFMediaEngine_SetLoop(engine, TRUE);
    }

    BSTR bstrUrl = SysAllocString(widePath);
    hr = IMFMediaEngine_SetSource(engine, bstrUrl);
    SysFreeString(bstrUrl);

    for (int waitMs = 0; waitMs < 5000 && InterlockedCompareExchange(&notify.CanPlay, 0, 0) == 0 &&
                         InterlockedCompareExchange(&notify.Error, 0, 0) == 0; waitMs += 10) {
        MSG msg;
        while (PeekMessageW(&msg, NULL, 0u, 0u, PM_REMOVE)) {
            TranslateMessage(&msg);
            DispatchMessageW(&msg);
        }
        Sleep(10);
    }

    if (InterlockedCompareExchange(&notify.Error, 0, 0) != 0) {
        printf("FATAL: IMFMediaEngine reported playback error on '%s'\n", narrowPath);
        if (engineEx) IMFMediaEngineEx_Release(engineEx);
        IMFMediaEngine_Shutdown(engine);
        IMFMediaEngine_Release(engine);
        IMFDXGIDeviceManager_Release(dxgiMgr);
        if (dcompVisual) dcompVisual->lpVtbl->Release(dcompVisual);
        if (dcompTarget) dcompTarget->lpVtbl->Release(dcompTarget);
        if (dcompDev)    dcompDev->lpVtbl->Release(dcompDev);
        if (hDcompMod)   FreeLibrary(hDcompMod);
        if (swapChain)   IDXGISwapChain1_Release(swapChain);
        DestroyWindow(hwnd);
        (void)MFShutdown();
        if (SUCCEEDED(hrCo)) CoUninitialize();
        return 1;
    }

    if (UseDcompHwnd && engineEx) {
        RECT normRect = { 0, 0, wndW, wndH };
        (void)IMFMediaEngineEx_UpdateVideoStream(engineEx, NULL, &normRect, NULL);
        if (dcompDev) (void)dcompDev->lpVtbl->Commit(dcompDev);
    }
    (void)IMFMediaEngine_Play(engine);

    /* Elevate render-pump thread above NORMAL_PRIORITY_CLASS OS maintenance threads
     * (TiWorker / w32time) during active 60 Hz SwapChain presentation, restoring on exit. */
    int origThreadPrio = GetThreadPriority(GetCurrentThread());
    if (origThreadPrio != THREAD_PRIORITY_ERROR_RETURN && origThreadPrio < THREAD_PRIORITY_ABOVE_NORMAL) {
        (void)SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_ABOVE_NORMAL);
    }

    HANDLE hHiResTimer = CreateWaitableTimerExW(
        NULL, NULL, 0x00000002u /* CREATE_WAITABLE_TIMER_HIGH_RESOLUTION */, TIMER_ALL_ACCESS);
    if (!hHiResTimer) {
        hHiResTimer = CreateWaitableTimerW(NULL, FALSE, NULL);
    }

    /* Warm up 1.5s so pipeline steady-state metrics exclude initial open */
    LARGE_INTEGER qpcFreq, tWarm, tCur;
    QueryPerformanceFrequency(&qpcFreq);
    QueryPerformanceCounter(&tWarm);
    MFARGB bg = { 0, 0, 0, 255 };
    RECT dstRect = { 0, 0, wndW, wndH };

    while (QueryPerformanceCounter(&tCur) &&
           ((double)(tCur.QuadPart - tWarm.QuadPart) / (double)qpcFreq.QuadPart) < 1.5) {
        MSG msg;
        while (PeekMessageW(&msg, NULL, 0u, 0u, PM_REMOVE)) {
            TranslateMessage(&msg);
            DispatchMessageW(&msg);
        }
        if (!UseDcompHwnd && swapChain) {
            LONGLONG pts = 0ll;
            LARGE_INTEGER tw0, tw1;
            QueryPerformanceCounter(&tw0);
            BOOL gotFrame = (IMFMediaEngine_OnVideoStreamTick(engine, &pts) == S_OK);
            if (gotFrame) {
                ID3D11Texture2D *bb = NULL;
                if (SUCCEEDED(IDXGISwapChain1_GetBuffer(swapChain, 0u, &IID_ID3D11Texture2D, (void **)&bb)) && bb) {
                    (void)IMFMediaEngine_TransferVideoFrame(engine, (IUnknown *)bb, NULL, &dstRect, &bg);
                    ID3D11Texture2D_Release(bb);
                }
                (void)IDXGISwapChain1_Present(swapChain, 0u, 0u);
            }
            QueryPerformanceCounter(&tw1);
            LONGLONG work100ns = ((tw1.QuadPart - tw0.QuadPart) * 10000000LL) / qpcFreq.QuadPart;
            if (hHiResTimer) {
                LARGE_INTEGER due;
                if (gotFrame) {
                    LONGLONG rem100ns = (work100ns >= 110000LL) ? 10000LL : (125000LL - work100ns);
                    if (rem100ns < 5000LL) rem100ns = 5000LL;
                    due.QuadPart = -rem100ns;
                } else {
                    due.QuadPart = -10000LL;
                }
                if (SetWaitableTimer(hHiResTimer, &due, 0, NULL, NULL, FALSE)) {
                    (void)WaitForSingleObject(hHiResTimer, 20u);
                }
            } else {
                Sleep(gotFrame ? ((work100ns >= 100000LL) ? 1u : 8u) : 1u);
            }
        } else {
            Sleep(15u);
        }
    }

    PROPVARIANT pvRend0, pvDrop0, pvRend1, pvDrop1;
    PropVariantInit(&pvRend0); PropVariantInit(&pvDrop0);
    PropVariantInit(&pvRend1); PropVariantInit(&pvDrop1);
    if (engineEx) {
        (void)IMFMediaEngineEx_GetStatistics(engineEx, MF_MEDIA_ENGINE_STATISTIC_FRAMES_RENDERED, &pvRend0);
        (void)IMFMediaEngineEx_GetStatistics(engineEx, MF_MEDIA_ENGINE_STATISTIC_FRAMES_DROPPED,  &pvDrop0);
    }

    FILETIME idle0, kern0, user0, idle1, kern1, user1;
    FILETIME pCreate, pExit, pKern0, pUser0, pKern1, pUser1;
    GetSystemTimes(&idle0, &kern0, &user0);
    GetProcessTimes(GetCurrentProcess(), &pCreate, &pExit, &pKern0, &pUser0);
    LARGE_INTEGER tStart;
    QueryPerformanceCounter(&tStart);

    ULONG peakActiveMpo = 0u;
    ULONG prevRend = pvRend0.ulVal;
    ULONG prevDrop = pvDrop0.ulVal;
    ULONG accumRend = 0u;
    ULONG accumDrop = 0u;
    ULONG swapChainTickFrames = 0u;
    LONGLONG xferTicks = 0LL;
    LONGLONG presTicks = 0LL;
    LONGLONG maxTickTicks = 0LL;
    long firstDropMs = -1L;
    int targetSec = (DurationSec > 0) ? DurationSec : 10;
    int pollStep = 0;
    while ((LoopForever && DurationSec <= 0) ||
           (QueryPerformanceCounter(&tCur) &&
            ((double)(tCur.QuadPart - tStart.QuadPart) / (double)qpcFreq.QuadPart) < (double)targetSec &&
            (LoopForever || InterlockedCompareExchange(&notify.Ended, 0, 0) == 0))) {
        MSG msg;
        while (PeekMessageW(&msg, NULL, 0u, 0u, PM_REMOVE)) {
            TranslateMessage(&msg);
            DispatchMessageW(&msg);
        }
        if (!UseDcompHwnd && swapChain) {
            LONGLONG pts = 0ll;
            LARGE_INTEGER tw0, tx0, tx1, tx2;
            QueryPerformanceCounter(&tw0);
            BOOL gotFrame = (IMFMediaEngine_OnVideoStreamTick(engine, &pts) == S_OK);
            if (gotFrame) {
                swapChainTickFrames++;
                QueryPerformanceCounter(&tx0);
                ID3D11Texture2D *bb = NULL;
                if (SUCCEEDED(IDXGISwapChain1_GetBuffer(swapChain, 0u, &IID_ID3D11Texture2D, (void **)&bb)) && bb) {
                    (void)IMFMediaEngine_TransferVideoFrame(engine, (IUnknown *)bb, NULL, &dstRect, &bg);
                    ID3D11Texture2D_Release(bb);
                }
                QueryPerformanceCounter(&tx1);
                (void)IDXGISwapChain1_Present(swapChain, 0u, 0u);
                QueryPerformanceCounter(&tx2);
                xferTicks += (tx1.QuadPart - tx0.QuadPart);
                presTicks += (tx2.QuadPart - tx1.QuadPart);
                LONGLONG totTick = (tx2.QuadPart - tw0.QuadPart);
                if (totTick > maxTickTicks) {
                    maxTickTicks = totTick;
                }
            } else {
                QueryPerformanceCounter(&tx2);
            }
            LONGLONG work100ns = ((tx2.QuadPart - tw0.QuadPart) * 10000000LL) / qpcFreq.QuadPart;
            if (hHiResTimer) {
                LARGE_INTEGER due;
                if (gotFrame) {
                    LONGLONG rem100ns = (work100ns >= 110000LL) ? 10000LL : (125000LL - work100ns);
                    if (rem100ns < 5000LL) rem100ns = 5000LL;
                    due.QuadPart = -rem100ns;
                } else {
                    due.QuadPart = -10000LL;
                }
                if (SetWaitableTimer(hHiResTimer, &due, 0, NULL, NULL, FALSE)) {
                    (void)WaitForSingleObject(hHiResTimer, 20u);
                }
            } else {
                Sleep(gotFrame ? ((work100ns >= 100000LL) ? 1u : 8u) : 1u);
            }
        } else {
            Sleep(25u);
        }
        if ((++pollStep & 31) == 0) {
            if (engineEx) {
                PROPVARIANT pvR, pvD;
                PropVariantInit(&pvR); PropVariantInit(&pvD);
                if (SUCCEEDED(IMFMediaEngineEx_GetStatistics(engineEx, MF_MEDIA_ENGINE_STATISTIC_FRAMES_RENDERED, &pvR))) {
                    if (pvR.ulVal >= prevRend) accumRend += (pvR.ulVal - prevRend);
                    else                       accumRend += pvR.ulVal;
                    prevRend = pvR.ulVal;
                }
                if (SUCCEEDED(IMFMediaEngineEx_GetStatistics(engineEx, MF_MEDIA_ENGINE_STATISTIC_FRAMES_DROPPED, &pvD))) {
                    if (pvD.ulVal >= prevDrop) accumDrop += (pvD.ulVal - prevDrop);
                    else                       accumDrop += pvD.ulVal;
                    prevDrop = pvD.ulVal;
                    if (accumDrop > 0u && firstDropMs < 0L) {
                        LARGE_INTEGER tDrop;
                        QueryPerformanceCounter(&tDrop);
                        firstDropMs = (long)(((tDrop.QuadPart - tStart.QuadPart) * 1000LL) / qpcFreq.QuadPart);
                    }
                }
            }
            VC7_MPO_ESCAPE_PACKET mpSnap;
            memset(&mpSnap, 0, sizeof(mpSnap));
            mpSnap.Base.Magic   = VC7_ESCAPE_MAGIC;
            mpSnap.Base.Version = VC7_ESCAPE_VERSION;
            mpSnap.Base.Op      = Vc7EscapeMpoDiag;
            mpSnap.SubOp        = Vc7MpoEscQueryTelemetry;
            LONG escSt = 0;
            if (RunVc7Escape(AdapterLuid, &mpSnap, sizeof(mpSnap), &escSt)) {
                if (mpSnap.HvsMpoActivePlanes > peakActiveMpo) {
                    peakActiveMpo = mpSnap.HvsMpoActivePlanes;
                }
            }
        }
    }

    if (hHiResTimer) {
        CloseHandle(hHiResTimer);
    }
    if (origThreadPrio != THREAD_PRIORITY_ERROR_RETURN && origThreadPrio < THREAD_PRIORITY_ABOVE_NORMAL) {
        (void)SetThreadPriority(GetCurrentThread(), origThreadPrio);
    }

    GetSystemTimes(&idle1, &kern1, &user1);
    GetProcessTimes(GetCurrentProcess(), &pCreate, &pExit, &pKern1, &pUser1);
    if (engineEx) {
        (void)IMFMediaEngineEx_GetStatistics(engineEx, MF_MEDIA_ENGINE_STATISTIC_FRAMES_RENDERED, &pvRend1);
        (void)IMFMediaEngineEx_GetStatistics(engineEx, MF_MEDIA_ENGINE_STATISTIC_FRAMES_DROPPED,  &pvDrop1);
        if (pvRend1.ulVal >= prevRend) accumRend += (pvRend1.ulVal - prevRend);
        else                           accumRend += pvRend1.ulVal;
        if (pvDrop1.ulVal >= prevDrop) accumDrop += (pvDrop1.ulVal - prevDrop);
        else                           accumDrop += pvDrop1.ulVal;
    }

    uint64_t dIdle = FileTimeToU64(&idle1) - FileTimeToU64(&idle0);
    uint64_t dKern = FileTimeToU64(&kern1) - FileTimeToU64(&kern0);
    uint64_t dUser = FileTimeToU64(&user1) - FileTimeToU64(&user0);
    uint64_t dTot  = dKern + dUser;
    double cpuPct  = (dTot > 0ull && dTot >= dIdle)
        ? (100.0 * (double)(dTot - dIdle) / (double)dTot) : 0.0;
    uint64_t dpTot = (FileTimeToU64(&pKern1) - FileTimeToU64(&pKern0)) +
                     (FileTimeToU64(&pUser1) - FileTimeToU64(&pUser0));
    double procPct = (dTot > 0ull) ? (100.0 * (double)dpTot / (double)dTot) : 0.0;

    ULONG rendered = (!UseDcompHwnd && swapChain && accumRend == 0u) ? swapChainTickFrames : accumRend;
    ULONG dropped  = accumDrop;
    if (dropped > 0u && firstDropMs < 0L) {
        LARGE_INTEGER tEndDrop;
        QueryPerformanceCounter(&tEndDrop);
        firstDropMs = (long)(((tEndDrop.QuadPart - tStart.QuadPart) * 1000LL) / qpcFreq.QuadPart);
    }
    double tickDenom = (swapChainTickFrames > 0u) ? (double)swapChainTickFrames : 1.0;
    double avgXferMs = ((double)xferTicks * 1000.0) / ((double)qpcFreq.QuadPart * tickDenom);
    double avgPresMs = ((double)presTicks * 1000.0) / ((double)qpcFreq.QuadPart * tickDenom);
    double maxTickMs = ((double)maxTickTicks * 1000.0) / (double)qpcFreq.QuadPart;

    char detail[384];
    _snprintf_s(detail, sizeof(detail), _TRUNCATE,
                "clip=%s wnd=%dx%d mode=%s activeMpo=%lu rendered=%lu dropped=%lu xfer=%.2fms pres=%.2fms maxTick=%.2fms firstDropMs=%ld mean_cpu=%.2f%% (proc=%.2f%% <12.0%%)",
                clipName, wndW, wndH, UseDcompHwnd ? "DCompYUV" : "SwapChain",
                (unsigned long)peakActiveMpo, (unsigned long)rendered, (unsigned long)dropped,
                avgXferMs, avgPresMs, maxTickMs, firstDropMs, cpuPct, procPct);
    ULONG minExpectedFrames = (strstr(clipName, "4kp30") != NULL || strstr(clipName, "jellyfish") != NULL)
        ? (ULONG)(targetSec * 25) : (ULONG)(targetSec * 50);
    BOOL cpuOk = LoopForever ? (procPct < 12.0) : (cpuPct < 12.0);
    RecordResult("Inbox IMFMediaEngine 4K HDMI0 Playback (<12% CPU, 0 Drops)",
                 rendered >= minExpectedFrames && dropped == 0u && cpuOk,
                 detail);

    if (engineEx) IMFMediaEngineEx_Release(engineEx);
    (void)IMFMediaEngine_Shutdown(engine);
    IMFMediaEngine_Release(engine);
    IMFDXGIDeviceManager_Release(dxgiMgr);
    if (dcompTarget) (void)dcompTarget->lpVtbl->SetRoot(dcompTarget, NULL);
    if (dcompDev)    (void)dcompDev->lpVtbl->Commit(dcompDev);
    if (dcompVisual) dcompVisual->lpVtbl->Release(dcompVisual);
    if (dcompTarget) dcompTarget->lpVtbl->Release(dcompTarget);
    if (dcompDev)    dcompDev->lpVtbl->Release(dcompDev);
    if (hDcompMod)   FreeLibrary(hDcompMod);
    if (swapChain)   IDXGISwapChain1_Release(swapChain);
    DestroyWindow(hwnd);
    (void)MFShutdown();
    if (SUCCEEDED(hrCo)) CoUninitialize();
    return (g_FailCount == 0) ? 0 : 1;
}

/* =========================================================================
 * HEVC-WP7: CI Offline MFT/ABI Smoke, Live Telemetry & 50x 4K10 Leak Torture
 * ========================================================================= */

typedef HRESULT (STDAPICALLTYPE *PFN_Vc7DllGetClassObject)(REFCLSID, REFIID, LPVOID *);
typedef HRESULT (STDAPICALLTYPE *PFN_Vc7DllCanUnloadNow)(void);

typedef struct _VC7_SYS_POOLTAG {
    UCHAR  Tag[4];
    ULONG  PagedAllocs;
    ULONG  PagedFrees;
    SIZE_T PagedUsed;
    ULONG  NonPagedAllocs;
    ULONG  NonPagedFrees;
    SIZE_T NonPagedUsed;
} VC7_SYS_POOLTAG;

typedef struct _VC7_SYS_POOLTAG_INFO {
    ULONG           Count;
    VC7_SYS_POOLTAG TagInfo[1];
} VC7_SYS_POOLTAG_INFO;

typedef LONG (NTAPI *PFN_Vc7NtQuerySystemInformation)(
    ULONG SystemInformationClass,
    PVOID SystemInformation,
    ULONG SystemInformationLength,
    PULONG ReturnLength);

static BOOL QueryPoolTag7cVR(
    BOOL *OutSupported,
    BOOL *OutFound,
    SIZE_T *OutNonPagedBytes,
    LONG *OutActiveNonPagedAllocs)
{
    *OutSupported            = FALSE;
    *OutFound                = FALSE;
    *OutNonPagedBytes        = 0u;
    *OutActiveNonPagedAllocs = 0;

    HMODULE hNtdll = GetModuleHandleW(L"ntdll.dll");
    if (!hNtdll) return FALSE;
    PFN_Vc7NtQuerySystemInformation pfnQsi =
        (PFN_Vc7NtQuerySystemInformation)(void *)GetProcAddress(hNtdll, "NtQuerySystemInformation");
    if (!pfnQsi) return FALSE;

    ULONG cap = 2u * 1024u * 1024u;
    uint8_t *buf = NULL;
    LONG st = -1;
    for (int tries = 0; tries < 4; ++tries) {
        buf = (uint8_t *)malloc(cap);
        if (!buf) return FALSE;
        ULONG retLen = 0u;
        st = pfnQsi(22u /* SystemPoolTagInformation */, buf, cap, &retLen);
        if (st == 0) break;
        free(buf);
        buf = NULL;
        if ((ULONG)st == 0xC0000004u /* STATUS_INFO_LENGTH_MISMATCH */ && retLen > cap) {
            cap = retLen + 262144u;
            continue;
        }
        return FALSE;
    }
    if (!buf) return FALSE;

    *OutSupported = TRUE;
    const VC7_SYS_POOLTAG_INFO *info = (const VC7_SYS_POOLTAG_INFO *)buf;
    for (ULONG i = 0u; i < info->Count; ++i) {
        const VC7_SYS_POOLTAG *t = &info->TagInfo[i];
        if (memcmp(t->Tag, "RVc7", 4) == 0 || memcmp(t->Tag, "7cVR", 4) == 0) {
            *OutFound = TRUE;
            *OutNonPagedBytes += t->NonPagedUsed;
            *OutActiveNonPagedAllocs += (LONG)(t->NonPagedAllocs - t->NonPagedFrees);
        }
    }
    free(buf);
    return TRUE;
}

static int RunCiOfflineSuite(const char *MftDllArg)
{
    const char *dllNarrow = (MftDllArg && MftDllArg[0]) ? MftDllArg : "vc7hevcmft.dll";
    WCHAR dllWide[MAX_PATH] = { 0 };
    MultiByteToWideChar(CP_UTF8, 0, dllNarrow, -1, dllWide, MAX_PATH);

    printf("--- Running HEVC-WP7 Native ARM64 Offline ABI & Hardware MFT Suite ---\n");

    /* 1. Frozen ABI size invariants */
    {
        BOOL abiOk = (sizeof(VC7_UMD_ADAPTER_INFO) == 128u) &&
                     (sizeof(VC7_ALLOC_PRIV) == 96u) &&
                     (sizeof(VC7_CONTEXT_PRIV) == 16u) &&
                     (sizeof(VC7_CMD_PACKET) == 96u) &&
                     (sizeof(VC7_CMD_STREAM_HEADER) == 16u);
        char d[192];
        sprintf(d, "INFO=%zu ALLOC=%zu CTX=%zu CMD=%zu HDR=%zu",
                sizeof(VC7_UMD_ADAPTER_INFO), sizeof(VC7_ALLOC_PRIV),
                sizeof(VC7_CONTEXT_PRIV), sizeof(VC7_CMD_PACKET),
                sizeof(VC7_CMD_STREAM_HEADER));
        RecordResult("Frozen VC7 Kernel/UMD ABI Struct Sizes", abiOk, d);
    }

    HRESULT hrCo = CoInitializeEx(NULL, COINIT_MULTITHREADED);
    HRESULT hrMf = MFStartup(MF_VERSION, MFSTARTUP_NOSOCKET);
    RecordResult("Offline MFStartup", SUCCEEDED(hrMf), SUCCEEDED(hrMf) ? "OK" : "MFStartup failed");
    if (FAILED(hrMf)) {
        if (SUCCEEDED(hrCo)) CoUninitialize();
        return 1;
    }

    HMODULE hMft = LoadLibraryW(dllWide);
    if (!hMft) {
        char d[320];
        _snprintf(d, sizeof(d) - 1, "LoadLibraryW('%s') failed err=%lu", dllNarrow, (unsigned long)GetLastError());
        d[sizeof(d) - 1] = '\0';
        RecordResult("LoadLibrary(vc7hevcmft.dll)", FALSE, d);
        (void)MFShutdown();
        if (SUCCEEDED(hrCo)) CoUninitialize();
        return 1;
    }

    PFN_Vc7DllGetClassObject pfnGco =
        (PFN_Vc7DllGetClassObject)(void *)GetProcAddress(hMft, "DllGetClassObject");
    PFN_Vc7DllCanUnloadNow pfnUnload =
        (PFN_Vc7DllCanUnloadNow)(void *)GetProcAddress(hMft, "DllCanUnloadNow");
    RecordResult("vc7hevcmft Exports (DllGetClassObject, DllCanUnloadNow)",
                 pfnGco != NULL && pfnUnload != NULL, dllNarrow);

    if (pfnGco && pfnUnload) {
        IClassFactory *cf = NULL;
        IMFTransform *mft = NULL;
        HRESULT hrCf = pfnGco(&kClsidVc7HevcMft, &IID_IClassFactory, (void **)&cf);
        HRESULT hrInst = (SUCCEEDED(hrCf) && cf)
            ? IClassFactory_CreateInstance(cf, NULL, &IID_IMFTransform, (void **)&mft)
            : E_FAIL;
        {
            char d[128];
            sprintf(d, "hrCf=0x%08X hrInst=0x%08X", (unsigned)hrCf, (unsigned)hrInst);
            RecordResult("vc7hevcmft IClassFactory -> IMFTransform", SUCCEEDED(hrInst) && mft != NULL, d);
        }

        if (SUCCEEDED(hrInst) && mft) {
            UINT32 isAsync = 0u, isDyn = 0u, isD3d11 = 0u;
            IMFAttributes *attr = NULL;
            if (SUCCEEDED(IMFTransform_GetAttributes(mft, &attr)) && attr) {
                (void)IMFAttributes_GetUINT32(attr, &MF_TRANSFORM_ASYNC, &isAsync);
                (void)IMFAttributes_GetUINT32(attr, &MFT_SUPPORT_DYNAMIC_FORMAT_CHANGE, &isDyn);
                (void)IMFAttributes_GetUINT32(attr, &MF_SA_D3D11_AWARE, &isD3d11);
                (void)IMFAttributes_SetUINT32(attr, &MF_TRANSFORM_ASYNC_UNLOCK, TRUE);
                IMFAttributes_Release(attr);
            }
            {
                char d[128];
                sprintf(d, "ASYNC=%u DYN_FMT=%u D3D11_AWARE=%u", isAsync, isDyn, isD3d11);
                RecordResult("vc7hevcmft Async & D3D11-Aware Attributes",
                             isAsync != 0u && isDyn != 0u && isD3d11 != 0u, d);
            }

            /* Verify HEVC + HEVC_ES input types */
            BOOL gotHevc = FALSE, gotHevcEs = FALSE;
            for (DWORD ti = 0u; ti < 4u; ++ti) {
                IMFMediaType *inMt = NULL;
                if (FAILED(IMFTransform_GetInputAvailableType(mft, 0u, ti, &inMt)) || !inMt) break;
                GUID sub = { 0 };
                if (SUCCEEDED(IMFMediaType_GetGUID(inMt, &MF_MT_SUBTYPE, &sub))) {
                    if (memcmp(&sub, &MFVideoFormat_HEVC, sizeof(GUID)) == 0) gotHevc = TRUE;
                    if (memcmp(&sub, &MFVideoFormat_HEVC_ES, sizeof(GUID)) == 0) gotHevcEs = TRUE;
                }
                IMFMediaType_Release(inMt);
            }
            {
                char d[96];
                sprintf(d, "HEVC=%d HEVC_ES=%d", gotHevc ? 1 : 0, gotHevcEs ? 1 : 0);
                RecordResult("vc7hevcmft Input Subtypes (HEVC + HEVC_ES)", gotHevc && gotHevcEs, d);
            }

            /* Verify foreign WARP adapter is cleanly rejected with MF_E_UNSUPPORTED_D3D_TYPE */
            ID3D11Device *warpDev = NULL;
            ID3D11DeviceContext *warpCtx = NULL;
            HRESULT hrWarp = E_FAIL;
            if (SUCCEEDED(D3D11CreateDevice(NULL, D3D_DRIVER_TYPE_WARP, NULL, 0u,
                                            NULL, 0u, D3D11_SDK_VERSION,
                                            &warpDev, NULL, &warpCtx)) && warpDev) {
                UINT warpTok = 0u;
                IMFDXGIDeviceManager *warpMgr = NULL;
                if (SUCCEEDED(MFCreateDXGIDeviceManager(&warpTok, &warpMgr)) && warpMgr) {
                    (void)IMFDXGIDeviceManager_ResetDevice(warpMgr, (IUnknown *)warpDev, warpTok);
                    hrWarp = IMFTransform_ProcessMessage(
                        mft, MFT_MESSAGE_SET_D3D_MANAGER, (ULONG_PTR)warpMgr);
                    IMFDXGIDeviceManager_Release(warpMgr);
                }
                if (warpCtx) ID3D11DeviceContext_Release(warpCtx);
                ID3D11Device_Release(warpDev);
            }
            {
                char d[96];
                sprintf(d, "hrWarp=0x%08X (expected 0x%08X)",
                        (unsigned)hrWarp, (unsigned)MF_E_UNSUPPORTED_D3D_TYPE);
                RecordResult("vc7hevcmft Foreign WARP Device Rejection",
                             hrWarp == MF_E_UNSUPPORTED_D3D_TYPE, d);
            }

            IMFShutdown *sd = NULL;
            if (SUCCEEDED(IMFTransform_QueryInterface(mft, &IID_IMFShutdown, (void **)&sd)) && sd) {
                (void)IMFShutdown_Shutdown(sd);
                IMFShutdown_Release(sd);
            }
            IMFTransform_Release(mft);
        }
        if (cf) IClassFactory_Release(cf);

        HRESULT hrCanUnload = pfnUnload();
        char d[96];
        sprintf(d, "DllCanUnloadNow=0x%08X (expected S_OK)", (unsigned)hrCanUnload);
        RecordResult("vc7hevcmft Zero COM Ref Leak (DllCanUnloadNow == S_OK)",
                     hrCanUnload == S_OK, d);
    }

    FreeLibrary(hMft);
    (void)MFShutdown();
    if (SUCCEEDED(hrCo)) CoUninitialize();

    printf("=== SUMMARY: %d PASSED, %d FAILED ===\n", g_PassCount, g_FailCount);
    if (g_FailCount == 0) {
        printf("M3_VIDEO_CI_OFFLINE_SMOKE: PASS\n");
        return 0;
    }
    return 1;
}

static int RunTelemetryCmd(LUID AdapterLuid, BOOL DoReset)
{
    (void)EnableLoadDriverPrivilege();

    if (DoReset) {
        VC7_ESCAPE_PACKET rst;
        memset(&rst, 0, sizeof(rst));
        rst.Magic   = VC7_ESCAPE_MAGIC;
        rst.Version = VC7_ESCAPE_VERSION;
        rst.Op      = Vc7EscapeResetCounters;
        LONG rstSt  = 0;
        (void)RunVc7Escape(AdapterLuid, &rst, sizeof(rst), &rstSt);
    }

    VC7_KMT_API kmt;
    if (!LoadVc7KmtApi(&kmt)) {
        printf("FATAL: LoadVc7KmtApi failed\n");
        return 1;
    }

    D3DKMT_OPENADAPTERFROMLUID oa;
    memset(&oa, 0, sizeof(oa));
    oa.AdapterLuid = AdapterLuid;
    if (kmt.OpenAdapterFromLuid(&oa) != 0) {
        printf("FATAL: OpenAdapterFromLuid failed\n");
        return 1;
    }

    VC7_UMD_ADAPTER_INFO uInfo;
    memset(&uInfo, 0, sizeof(uInfo));
    {
        D3DKMT_QUERYADAPTERINFO qa;
        memset(&qa, 0, sizeof(qa));
        qa.hAdapter              = oa.hAdapter;
        qa.Type                  = KMTQAITYPE_UMDRIVERPRIVATE;
        qa.pPrivateDriverData    = &uInfo;
        qa.PrivateDriverDataSize = sizeof(uInfo);
        (void)kmt.QueryAdapterInfo(&qa);
    }

    VC7_MPO_ESCAPE_PACKET mpo;
    memset(&mpo, 0, sizeof(mpo));
    mpo.Base.Magic   = VC7_ESCAPE_MAGIC;
    mpo.Base.Version = VC7_ESCAPE_VERSION;
    mpo.Base.Op      = Vc7EscapeMpoDiag;
    mpo.SubOp        = Vc7MpoEscQueryTelemetry;
    {
        D3DKMT_ESCAPE esc;
        memset(&esc, 0, sizeof(esc));
        esc.hAdapter              = oa.hAdapter;
        esc.Type                  = D3DKMT_ESCAPE_DRIVERPRIVATE;
        esc.pPrivateDriverData    = &mpo;
        esc.PrivateDriverDataSize = sizeof(mpo);
        (void)kmt.Escape(&esc);
    }

    VC7_NODE1_ESCAPE_PACKET n1;
    (void)QueryNode1Diag(&kmt, oa.hAdapter, Vc7Node1EscQueryTelemetry, 0, 0, 0, 0, &n1);

    D3DKMT_CLOSEADAPTER ca = { oa.hAdapter };
    kmt.CloseAdapter(&ca);

    BOOL poolSupp = FALSE, poolFound = FALSE;
    SIZE_T poolBytes = 0u;
    LONG poolAllocs = 0;
    (void)QueryPoolTag7cVR(&poolSupp, &poolFound, &poolBytes, &poolAllocs);

    printf("TELEMETRY_JSON: {\"DriverBuildHex\":\"0x%08X\",\"ActiveNodeCount\":%u,"
           "\"HvsMpoActivePlanes\":%u,\"HvsMpoPeakPlanes\":%u,\"MpoFlips\":%u,\"LegacyFlips\":%u,\"MpoMode\":%u,"
           "\"MpoCheckCalls\":%u,\"MpoCheckRejected\":%u,"
           "\"BadCob\":%u,\"BadLbm\":%u,\"BadUpm\":%u,\"BadAxi\":%u,\"HandleError\":%u,"
           "\"Node1FramesDecoded\":%llu,\"Node1Phase1Errors\":%llu,\"MmuFaultCount\":%llu,"
           "\"Node1TdrResets\":%u,\"Node0TdrResets\":%u,"
           "\"HevcContextCount\":%u,\"HevcActiveSlices\":%u,\"HevcAllocatedBytes\":%llu,\"HevcScratchBytes\":%llu,"
           "\"HevcClockMHz\":%u,\"MaxIsrUs\":%u,\"AvgIsrTenthsUs\":%u,\"IsrOver15Us\":%u,\"IsrCpuMask\":%u,\"MaxDpcUs\":%u,"
           "\"PoolTagSupported\":%d,\"PoolTagFound\":%d,\"Pool7cVRBytes\":%llu,\"Pool7cVRAllocs\":%ld}\n",
           (unsigned)uInfo.DriverBuildNumber, (unsigned)uInfo.ActiveNodeCount,
           (unsigned)mpo.HvsMpoActivePlanes, (unsigned)mpo.HvsMpoPeakPlanes,
           (unsigned)mpo.MpoFlips, (unsigned)mpo.LegacyFlips, (unsigned)mpo.MpoFlipModeActive,
           (unsigned)mpo.MpoCheckCalls, (unsigned)mpo.MpoCheckRejected,
           (unsigned)mpo.BadCob, (unsigned)mpo.BadLbm, (unsigned)mpo.BadUpm, (unsigned)mpo.BadAxi,
           (unsigned)mpo.HandleError,
           (unsigned long long)n1.Node1FramesDecoded,
           (unsigned long long)n1.Node1Phase1Errors,
           (unsigned long long)n1.MmuFaultCount,
           (unsigned)n1.Node1TdrResetCount, (unsigned)n1.Node0TdrResetCount,
           (unsigned)n1.HevcContextCount, (unsigned)n1.HevcActiveSlices,
           (unsigned long long)n1.HevcAllocatedBytes, (unsigned long long)n1.HevcScratchBytes,
           (unsigned)(n1.HevcClockHz / 1000000u),
           (unsigned)n1.Base.MaxIsrTimeUs,
           (unsigned)(n1.Base.Reserved & 0xFFFFu),
           (unsigned)((n1.Base.Reserved >> 24) & 0xFFu),
           (unsigned)((n1.Base.Reserved >> 16) & 0xFFu),
           (unsigned)n1.Base.MaxDpcTimeUs,
           poolSupp ? 1 : 0, poolFound ? 1 : 0,
           (unsigned long long)poolBytes, (long)poolAllocs);
    return 0;
}

static BOOL RunSingle4k10MftCycle(
    LUID AdapterLuid,
    const UINT8 *SeqBlob,
    UINT32 SeqLen,
    IMFSample **InSamples,
    int InSampleCount,
    int *OutDecodedCount)
{
    *OutDecodedCount = 0;

    IDXGIFactory1 *fac = NULL;
    IDXGIAdapter1 *adp = NULL;
    if (SUCCEEDED(CreateDXGIFactory1(&IID_IDXGIFactory1, (void **)&fac)) && fac) {
        for (UINT i = 0u; ; ++i) {
            IDXGIAdapter1 *cand = NULL;
            if (IDXGIFactory1_EnumAdapters1(fac, i, &cand) == DXGI_ERROR_NOT_FOUND) break;
            DXGI_ADAPTER_DESC1 d;
            if (SUCCEEDED(IDXGIAdapter1_GetDesc1(cand, &d)) &&
                d.AdapterLuid.LowPart == AdapterLuid.LowPart &&
                d.AdapterLuid.HighPart == AdapterLuid.HighPart) {
                adp = cand;
                break;
            }
            IDXGIAdapter1_Release(cand);
        }
        IDXGIFactory1_Release(fac);
    }
    if (!adp) return FALSE;

    D3D_FEATURE_LEVEL flReq[] = { D3D_FEATURE_LEVEL_10_1, D3D_FEATURE_LEVEL_10_0 };
    D3D_FEATURE_LEVEL flGot   = D3D_FEATURE_LEVEL_10_0;
    ID3D11Device *dev = NULL;
    ID3D11DeviceContext *ctx = NULL;
    HRESULT hr = D3D11CreateDevice((IDXGIAdapter *)adp, D3D_DRIVER_TYPE_UNKNOWN, NULL,
                                   D3D11_CREATE_DEVICE_VIDEO_SUPPORT, flReq, 2u,
                                   D3D11_SDK_VERSION, &dev, &flGot, &ctx);
    IDXGIAdapter1_Release(adp);
    if (FAILED(hr) || !dev || !ctx) {
        if (ctx) ID3D11DeviceContext_Release(ctx);
        if (dev) ID3D11Device_Release(dev);
        return FALSE;
    }

    {
        ID3D10Multithread *mt = NULL;
        if (SUCCEEDED(ID3D11Device_QueryInterface(dev, &IID_ID3D10Multithread, (void **)&mt)) && mt) {
            (void)ID3D10Multithread_SetMultithreadProtected(mt, TRUE);
            ID3D10Multithread_Release(mt);
        }
    }

    UINT tok = 0u;
    IMFDXGIDeviceManager *mgr = NULL;
    BOOL cycleOk = FALSE;
    if (SUCCEEDED(MFCreateDXGIDeviceManager(&tok, &mgr)) && mgr &&
        SUCCEEDED(IMFDXGIDeviceManager_ResetDevice(mgr, (IUnknown *)dev, tok))) {
        MFT_REGISTER_TYPE_INFO hevcIn = { MFMediaType_Video, MFVideoFormat_HEVC };
        IMFActivate **acts = NULL;
        UINT32 actCnt = 0u;
        if (SUCCEEDED(MFTEnumEx(MFT_CATEGORY_VIDEO_DECODER, MFT_ENUM_FLAG_HARDWARE,
                                &hevcIn, NULL, &acts, &actCnt)) && actCnt > 0u) {
            IMFTransform *mft = NULL;
            if (SUCCEEDED(IMFActivate_ActivateObject(acts[0], &IID_IMFTransform, (void **)&mft)) && mft) {
                IMFAttributes *ma = NULL;
                if (SUCCEEDED(IMFTransform_GetAttributes(mft, &ma)) && ma) {
                    (void)IMFAttributes_SetUINT32(ma, &MF_TRANSFORM_ASYNC_UNLOCK, TRUE);
                    IMFAttributes_Release(ma);
                }
                HRESULT hMgr = IMFTransform_ProcessMessage(mft, MFT_MESSAGE_SET_D3D_MANAGER, (ULONG_PTR)mgr);

                IMFMediaType *inMt = NULL, *outMt = NULL;
                (void)MFCreateMediaType(&inMt);
                (void)IMFMediaType_SetGUID(inMt, &MF_MT_MAJOR_TYPE, &MFMediaType_Video);
                (void)IMFMediaType_SetGUID(inMt, &MF_MT_SUBTYPE, &MFVideoFormat_HEVC);
                (void)IMFMediaType_SetUINT64(inMt, &MF_MT_FRAME_SIZE, ((UINT64)3840u << 32) | 2160ull);
                (void)IMFMediaType_SetBlob(inMt, &MF_MT_MPEG_SEQUENCE_HEADER, SeqBlob, SeqLen);

                HRESULT hIn = SUCCEEDED(hMgr) ? IMFTransform_SetInputType(mft, 0u, inMt, 0u) : E_FAIL;
                HRESULT hOut = E_FAIL;
                if (SUCCEEDED(hIn)) {
                    for (DWORD oi = 0u; oi < 4u; ++oi) {
                        IMFMediaType *candOut = NULL;
                        if (FAILED(IMFTransform_GetOutputAvailableType(mft, 0u, oi, &candOut)) || !candOut) break;
                        GUID sub = { 0 };
                        (void)IMFMediaType_GetGUID(candOut, &MF_MT_SUBTYPE, &sub);
                        if (memcmp(&sub, &MFVideoFormat_P010, sizeof(GUID)) == 0) {
                            outMt = candOut;
                            hOut = IMFTransform_SetOutputType(mft, 0u, outMt, 0u);
                            break;
                        }
                        IMFMediaType_Release(candOut);
                    }
                }

                IMFMediaEventGenerator *meg = NULL;
                (void)IMFTransform_QueryInterface(mft, &IID_IMFMediaEventGenerator, (void **)&meg);
                if (SUCCEEDED(hIn) && SUCCEEDED(hOut) && meg) {
                    (void)IMFTransform_ProcessMessage(mft, MFT_MESSAGE_NOTIFY_BEGIN_STREAMING, 0u);
                    (void)IMFTransform_ProcessMessage(mft, MFT_MESSAGE_NOTIFY_START_OF_STREAM, 0u);

                    int fed = 0;
                    int decoded = 0;
                    BOOL drainSent = FALSE;
                    BOOL drainDone = FALSE;

                    for (int guard = 0; guard < 64 && !drainDone; ++guard) {
                        IMFMediaEvent *ev = NULL;
                        if (FAILED(IMFMediaEventGenerator_GetEvent(meg, 0u, &ev)) || !ev) break;
                        MediaEventType met = 0;
                        (void)IMFMediaEvent_GetType(ev, &met);
                        IMFMediaEvent_Release(ev);

                        if (met == METransformNeedInput) {
                            if (fed < InSampleCount) {
                                if (FAILED(IMFTransform_ProcessInput(mft, 0u, InSamples[fed], 0u))) break;
                                fed++;
                                if (fed == InSampleCount && !drainSent) {
                                    (void)IMFTransform_ProcessMessage(mft, MFT_MESSAGE_COMMAND_DRAIN, 0u);
                                    drainSent = TRUE;
                                }
                            }
                        } else if (met == METransformHaveOutput) {
                            MFT_OUTPUT_DATA_BUFFER odb;
                            DWORD stFlags = 0u;
                            memset(&odb, 0, sizeof(odb));
                            if (SUCCEEDED(IMFTransform_ProcessOutput(mft, 0u, 1u, &odb, &stFlags)) && odb.pSample) {
                                IMFMediaBuffer *mb = NULL;
                                if (SUCCEEDED(IMFSample_GetBufferByIndex(odb.pSample, 0u, &mb)) && mb) {
                                    IMFDXGIBuffer *dxgiBuf = NULL;
                                    if (SUCCEEDED(IMFMediaBuffer_QueryInterface(mb, &IID_IMFDXGIBuffer, (void **)&dxgiBuf)) && dxgiBuf) {
                                        decoded++;
                                        IMFDXGIBuffer_Release(dxgiBuf);
                                    }
                                    IMFMediaBuffer_Release(mb);
                                }
                                IMFSample_Release(odb.pSample);
                            }
                        } else if (met == METransformDrainComplete) {
                            drainDone = TRUE;
                        }
                    }

                    *OutDecodedCount = decoded;
                    cycleOk = (fed == InSampleCount && drainDone && decoded >= InSampleCount);
                }

                if (meg) IMFMediaEventGenerator_Release(meg);
                if (outMt) IMFMediaType_Release(outMt);
                if (inMt) IMFMediaType_Release(inMt);
                IMFShutdown *sd = NULL;
                if (SUCCEEDED(IMFTransform_QueryInterface(mft, &IID_IMFShutdown, (void **)&sd)) && sd) {
                    (void)IMFShutdown_Shutdown(sd);
                    IMFShutdown_Release(sd);
                }
                IMFTransform_Release(mft);
            }
            for (UINT32 i = 0u; i < actCnt; ++i) IMFActivate_Release(acts[i]);
            CoTaskMemFree(acts);
        }
    }

    if (mgr) IMFDXGIDeviceManager_Release(mgr);
    ID3D11DeviceContext_Release(ctx);
    ID3D11Device_Release(dev);
    return cycleOk;
}

static int RunHevcLeakSuite(LUID AdapterLuid, int Iterations)
{
    (void)EnableLoadDriverPrivilege();
    if (Iterations < 1) Iterations = 50;

    printf("--- Running HEVC-WP7 %dx 4Kp60 10-bit Decoder Open/Decode/Close Leak Torture ---\n", Iterations);

    char narrowPath[MAX_PATH] = { 0 };
    WCHAR widePath[MAX_PATH]  = { 0 };
    if (!ResolveClipPaths("bbb_4kp60_10bit_25m.mp4", narrowPath, sizeof(narrowPath), widePath, MAX_PATH)) {
        RecordResult("4K10 Leak Torture: Locate bbb_4kp60_10bit_25m.mp4", FALSE, "Clip missing");
        return 1;
    }

    HRESULT hrCo = CoInitializeEx(NULL, COINIT_MULTITHREADED);
    HRESULT hrMf = MFStartup(MF_VERSION, MFSTARTUP_NOSOCKET);
    if (FAILED(hrMf)) {
        RecordResult("4K10 Leak Torture: MFStartup", FALSE, "Failed");
        if (SUCCEEDED(hrCo)) CoUninitialize();
        return 1;
    }

    /* Pre-load 4Kp60 10-bit sequence header + 6 compressed packets (IDR + P/B GOP) */
    const int kClipPackets = 6;
    IMFSample *pkts[6] = { NULL, NULL, NULL, NULL, NULL, NULL };
    int pktCount = 0;
    UINT8 *seqBlob = NULL;
    UINT32 seqLen  = 0u;

    {
        IMFSourceReader *rawRd = NULL;
        if (SUCCEEDED(MFCreateSourceReaderFromURL(widePath, NULL, &rawRd)) && rawRd) {
            IMFMediaType *natMt = NULL;
            if (SUCCEEDED(IMFSourceReader_GetNativeMediaType(
                    rawRd, (DWORD)MF_SOURCE_READER_FIRST_VIDEO_STREAM, 0u, &natMt)) && natMt) {
                (void)IMFMediaType_GetAllocatedBlob(natMt, &MF_MT_MPEG_SEQUENCE_HEADER, &seqBlob, &seqLen);
                IMFMediaType_Release(natMt);
            }
            while (pktCount < kClipPackets) {
                DWORD si = 0u, fl = 0u;
                LONGLONG ts = 0ll;
                IMFSample *s = NULL;
                if (FAILED(IMFSourceReader_ReadSample(
                        rawRd, (DWORD)MF_SOURCE_READER_FIRST_VIDEO_STREAM, 0u, &si, &fl, &ts, &s)) ||
                    (fl & MF_SOURCE_READERF_ENDOFSTREAM)) {
                    if (s) IMFSample_Release(s);
                    break;
                }
                if (s) pkts[pktCount++] = s;
            }
            IMFSourceReader_Release(rawRd);
        }
    }

    if (!seqBlob || seqLen < 16u || pktCount < kClipPackets) {
        RecordResult("4K10 Leak Torture: Preload 4Kp60 10-bit Access Units", FALSE, "Short read");
        for (int i = 0; i < pktCount; ++i) IMFSample_Release(pkts[i]);
        if (seqBlob) CoTaskMemFree(seqBlob);
        (void)MFShutdown();
        if (SUCCEEDED(hrCo)) CoUninitialize();
        return 1;
    }

    VC7_KMT_API kmt;
    D3DKMT_OPENADAPTERFROMLUID oa;
    memset(&oa, 0, sizeof(oa));
    oa.AdapterLuid = AdapterLuid;
    if (!LoadVc7KmtApi(&kmt) || kmt.OpenAdapterFromLuid(&oa) != 0) {
        RecordResult("4K10 Leak Torture: OpenAdapterFromLuid", FALSE, "Failed");
        for (int i = 0; i < pktCount; ++i) IMFSample_Release(pkts[i]);
        CoTaskMemFree(seqBlob);
        (void)MFShutdown();
        if (SUCCEEDED(hrCo)) CoUninitialize();
        return 1;
    }

    /* Warm-up 1 cycle so COM/MF worker threads initialize before pool baseline snapshot */
    {
        int warmOut = 0;
        (void)RunSingle4k10MftCycle(AdapterLuid, seqBlob, seqLen, pkts, pktCount, &warmOut);
        for (int w = 0; w < 50; ++w) {
            VC7_NODE1_ESCAPE_PACKET wt;
            if (QueryNode1Diag(&kmt, oa.hAdapter, Vc7Node1EscQueryTelemetry, 0, 0, 0, 0, &wt) &&
                wt.HevcActiveSlices == 0u && wt.HevcContextCount == 0u) {
                break;
            }
            Sleep(10);
        }
    }

    VC7_NODE1_ESCAPE_PACKET tel0;
    (void)QueryNode1Diag(&kmt, oa.hAdapter, Vc7Node1EscQueryTelemetry, 0, 0, 0, 0, &tel0);
    BOOL poolSupp0 = FALSE, poolFound0 = FALSE;
    SIZE_T poolBytes0 = 0u;
    LONG poolAllocs0  = 0;
    (void)QueryPoolTag7cVR(&poolSupp0, &poolFound0, &poolBytes0, &poolAllocs0);

    LARGE_INTEGER freq, t0, t1;
    QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&t0);

    int okCycles = 0;
    int totalFrames = 0;
    for (int iter = 0; iter < Iterations; ++iter) {
        int decCnt = 0;
        if (RunSingle4k10MftCycle(AdapterLuid, seqBlob, seqLen, pkts, pktCount, &decCnt)) {
            okCycles++;
            totalFrames += decCnt;
        } else {
            printf("  [WARN] Cycle %d/%d failed (decCnt=%d)\n", iter + 1, Iterations, decCnt);
            break;
        }
        if (((iter + 1) % 10) == 0 || (iter + 1) == Iterations) {
            VC7_NODE1_ESCAPE_PACKET mid;
            (void)QueryNode1Diag(&kmt, oa.hAdapter, Vc7Node1EscQueryTelemetry, 0, 0, 0, 0, &mid);
            printf("  [LEAK_PROGRESS] %d/%d 4Kp60-10b instances OK (frames=%d, Slices=%u, Ctx=%u, MMUFaults=%llu)\n",
                   iter + 1, Iterations, totalFrames, mid.HevcActiveSlices, mid.HevcContextCount,
                   (unsigned long long)mid.MmuFaultCount);
            fflush(stdout);
        }
    }

    QueryPerformanceCounter(&t1);
    double elapsedSec = (double)(t1.QuadPart - t0.QuadPart) / (double)freq.QuadPart;

    VC7_NODE1_ESCAPE_PACKET tel1;
    memset(&tel1, 0, sizeof(tel1));
    for (int w = 0; w < 50; ++w) {
        if (QueryNode1Diag(&kmt, oa.hAdapter, Vc7Node1EscQueryTelemetry, 0, 0, 0, 0, &tel1) &&
            tel1.HevcActiveSlices == 0u && tel1.HevcContextCount == 0u &&
            tel1.HevcAllocatedBytes == 0ull && tel1.HevcScratchBytes == 0ull) {
            break;
        }
        Sleep(10);
    }

    BOOL poolSupp1 = FALSE, poolFound1 = FALSE;
    SIZE_T poolBytes1 = 0u;
    LONG poolAllocs1  = 0;
    (void)QueryPoolTag7cVR(&poolSupp1, &poolFound1, &poolBytes1, &poolAllocs1);

    LONGLONG poolByteDelta = (LONGLONG)poolBytes1 - (LONGLONG)poolBytes0;
    LONG poolAllocDelta    = poolAllocs1 - poolAllocs0;
    ULONGLONG hwFramesDelta = (tel1.Node1FramesDecoded >= tel0.Node1FramesDecoded)
        ? (tel1.Node1FramesDecoded - tel0.Node1FramesDecoded) : 0ull;

    BOOL poolOk = (!poolFound0 && !poolFound1) || (poolByteDelta <= 0ll && poolAllocDelta <= 0);
    BOOL gateOk = (okCycles == Iterations) &&
                  (totalFrames >= Iterations * kClipPackets) &&
                  (hwFramesDelta >= (ULONGLONG)(Iterations * kClipPackets)) &&
                  (tel1.Node1Phase1Errors == tel0.Node1Phase1Errors) &&
                  (tel1.MmuFaultCount == 0ull) &&
                  (tel1.HevcActiveSlices == 0u) &&
                  (tel1.HevcContextCount == 0u) &&
                  (tel1.HevcAllocatedBytes == 0ull) &&
                  (tel1.HevcScratchBytes == 0ull) &&
                  poolOk;

    {
        char detail[320];
        sprintf(detail, "ok=%d/%d frames=%d(hw+%llu) time=%.2fs Slices=%u Ctx=%u AllocB=%llu ScratchB=%llu "
                        "MMU=%llu P1Err=%llu Pool7cVR_delta=%lldB(%ld allocs, found=%d)",
                okCycles, Iterations, totalFrames, (unsigned long long)hwFramesDelta, elapsedSec,
                tel1.HevcActiveSlices, tel1.HevcContextCount,
                (unsigned long long)tel1.HevcAllocatedBytes, (unsigned long long)tel1.HevcScratchBytes,
                (unsigned long long)tel1.MmuFaultCount, (unsigned long long)tel1.Node1Phase1Errors,
                (long long)poolByteDelta, (long)poolAllocDelta, poolFound1 ? 1 : 0);
        RecordResult("50x 4Kp60 10-bit Decoder Open/Decode/Close Leak Gate", gateOk, detail);
    }

    {
        D3DKMT_CLOSEADAPTER ca = { oa.hAdapter };
        kmt.CloseAdapter(&ca);
    }
    for (int i = 0; i < pktCount; ++i) IMFSample_Release(pkts[i]);
    CoTaskMemFree(seqBlob);
    (void)MFShutdown();
    if (SUCCEEDED(hrCo)) CoUninitialize();

    printf("=== SUMMARY: %d PASSED, %d FAILED ===\n", g_PassCount, g_FailCount);
    return (g_FailCount == 0) ? 0 : 1;
}

#ifndef DXGI_SHARED_RESOURCE_READ
#define DXGI_SHARED_RESOURCE_READ (0x80000000L)
#endif

static int RunCrossProcSand128Child(
    ID3D11Device *Dev,
    ID3D11DeviceContext *Ctx,
    ID3D11VideoDevice *VDev,
    ID3D11VideoContext *VCtx,
    ID3D11VideoContext1 *VCtx1,
    HANDLE hShared,
    BOOL Is10Bit)
{
    const UINT w = 64u, h = 64u;
    DXGI_FORMAT fmt = Is10Bit ? DXGI_FORMAT_P010 : DXGI_FORMAT_NV12;

    ID3D11Device1 *dev1 = NULL;
    HRESULT hr = ID3D11Device_QueryInterface(Dev, &IID_ID3D11Device1, (void **)&dev1);
    if (FAILED(hr) || !dev1) {
        printf("  [CHILD] QI ID3D11Device1 failed hr=0x%08X\n", (unsigned)hr);
        return 10;
    }

    ID3D11Texture2D *sharedTex = NULL;
    hr = ID3D11Device1_OpenSharedResource1(dev1, hShared, &IID_ID3D11Texture2D, (void **)&sharedTex);
    ID3D11Device1_Release(dev1);
    if (FAILED(hr) || !sharedTex) {
        printf("  [CHILD] OpenSharedResource1 failed hr=0x%08X\n", (unsigned)hr);
        return 11;
    }

    /* 1. Cross-process CopySubresourceRegion detile -> STAGING linear NV12/P010 */
    D3D11_TEXTURE2D_DESC stDesc;
    memset(&stDesc, 0, sizeof(stDesc));
    stDesc.Width            = w;
    stDesc.Height           = h;
    stDesc.MipLevels        = 1u;
    stDesc.ArraySize        = 1u;
    stDesc.Format           = fmt;
    stDesc.SampleDesc.Count = 1u;
    stDesc.Usage            = D3D11_USAGE_STAGING;
    stDesc.CPUAccessFlags   = D3D11_CPU_ACCESS_READ;

    ID3D11Texture2D *stg = NULL;
    hr = ID3D11Device_CreateTexture2D(Dev, &stDesc, NULL, &stg);
    if (FAILED(hr) || !stg) {
        ID3D11Texture2D_Release(sharedTex);
        printf("  [CHILD] CreateTexture2D(STAGING) failed hr=0x%08X\n", (unsigned)hr);
        return 12;
    }

    ID3D11DeviceContext_CopySubresourceRegion(Ctx, (ID3D11Resource *)stg, 0u, 0u, 0u, 0u,
                                              (ID3D11Resource *)sharedTex, 0u, NULL);
    D3D11_MAPPED_SUBRESOURCE mr;
    memset(&mr, 0, sizeof(mr));
    hr = ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)stg, 0u, D3D11_MAP_READ, 0u, &mr);
    if (FAILED(hr)) {
        ID3D11Texture2D_Release(stg);
        ID3D11Texture2D_Release(sharedTex);
        printf("  [CHILD] Map(STAGING) failed hr=0x%08X\n", (unsigned)hr);
        return 13;
    }

    int mism = 0;
    const uint8_t *base = (const uint8_t *)mr.pData;
    if (!Is10Bit) {
        for (UINT y = 0; y < h; y++) {
            const uint8_t *row = base + y * mr.RowPitch;
            for (UINT x = 0; x < w; x++) {
                if (row[x] != g_HevcIntraRefYuv_8bit[y * w + x]) mism++;
            }
        }
        const uint8_t *uvBase = base + h * mr.RowPitch;
        for (UINT cy = 0; cy < h / 2u; cy++) {
            const uint8_t *row = uvBase + cy * mr.RowPitch;
            for (UINT cx = 0; cx < w / 2u; cx++) {
                if (row[cx * 2u + 0u] != g_HevcIntraRefYuv_8bit[4096u + cy * 32u + cx]) mism++;
                if (row[cx * 2u + 1u] != g_HevcIntraRefYuv_8bit[5120u + cy * 32u + cx]) mism++;
            }
        }
    } else {
        for (UINT y = 0; y < h; y++) {
            const uint16_t *row = (const uint16_t *)(base + y * mr.RowPitch);
            for (UINT x = 0; x < w; x++) {
                if ((row[x] >> 6) != g_HevcIntraRefYuv_10bit[y * w + x] || (row[x] & 0x3Fu) != 0u) mism++;
            }
        }
        const uint8_t *uvBase = base + h * mr.RowPitch;
        for (UINT cy = 0; cy < h / 2u; cy++) {
            const uint16_t *row = (const uint16_t *)(uvBase + cy * mr.RowPitch);
            for (UINT cx = 0; cx < w / 2u; cx++) {
                if ((row[cx * 2u + 0u] >> 6) != g_HevcIntraRefYuv_10bit[4096u + cy * 32u + cx] ||
                    (row[cx * 2u + 0u] & 0x3Fu) != 0u) mism++;
                if ((row[cx * 2u + 1u] >> 6) != g_HevcIntraRefYuv_10bit[5120u + cy * 32u + cx] ||
                    (row[cx * 2u + 1u] & 0x3Fu) != 0u) mism++;
            }
        }
    }
    ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)stg, 0u);
    ID3D11Texture2D_Release(stg);
    if (mism != 0) {
        ID3D11Texture2D_Release(sharedTex);
        printf("  [CHILD] Cross-process CopySubresourceRegion YUV mismatch=%d\n", mism);
        return 14;
    }

    /* 2. Cross-process VideoProcessorBlt (exact Chrome GPU -> dwm.exe Vc7CmdHevcDetileBind path!) */
    D3D11_TEXTURE2D_DESC rtDesc;
    memset(&rtDesc, 0, sizeof(rtDesc));
    rtDesc.Width            = w;
    rtDesc.Height           = h;
    rtDesc.MipLevels        = 1u;
    rtDesc.ArraySize        = 1u;
    rtDesc.Format           = DXGI_FORMAT_B8G8R8A8_UNORM;
    rtDesc.SampleDesc.Count = 1u;
    rtDesc.Usage            = D3D11_USAGE_DEFAULT;
    rtDesc.BindFlags        = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;

    ID3D11Texture2D *dstTex = NULL;
    hr = ID3D11Device_CreateTexture2D(Dev, &rtDesc, NULL, &dstTex);
    if (FAILED(hr) || !dstTex) {
        ID3D11Texture2D_Release(sharedTex);
        printf("  [CHILD] CreateTexture2D(dst BGRA8) failed hr=0x%08X\n", (unsigned)hr);
        return 15;
    }

    D3D11_VIDEO_PROCESSOR_CONTENT_DESC cdesc;
    memset(&cdesc, 0, sizeof(cdesc));
    cdesc.InputFrameFormat = D3D11_VIDEO_FRAME_FORMAT_PROGRESSIVE;
    cdesc.InputWidth       = w;
    cdesc.InputHeight      = h;
    cdesc.OutputWidth      = w;
    cdesc.OutputHeight     = h;
    cdesc.Usage            = D3D11_VIDEO_USAGE_PLAYBACK_NORMAL;

    ID3D11VideoProcessorEnumerator *vpEnum = NULL;
    ID3D11VideoProcessor *vp = NULL;
    ID3D11VideoProcessorInputView *vpiv = NULL;
    ID3D11VideoProcessorOutputView *vpov = NULL;
    hr = ID3D11VideoDevice_CreateVideoProcessorEnumerator(VDev, &cdesc, &vpEnum);
    if (SUCCEEDED(hr)) hr = ID3D11VideoDevice_CreateVideoProcessor(VDev, vpEnum, 0u, &vp);
    if (SUCCEEDED(hr)) {
        D3D11_VIDEO_PROCESSOR_INPUT_VIEW_DESC ivd;
        memset(&ivd, 0, sizeof(ivd));
        ivd.ViewDimension = D3D11_VPIV_DIMENSION_TEXTURE2D;
        ivd.Texture2D.ArraySlice = 0u;
        hr = ID3D11VideoDevice_CreateVideoProcessorInputView(VDev, (ID3D11Resource *)sharedTex, vpEnum, &ivd, &vpiv);
    }
    if (SUCCEEDED(hr)) {
        D3D11_VIDEO_PROCESSOR_OUTPUT_VIEW_DESC ovd;
        memset(&ovd, 0, sizeof(ovd));
        ovd.ViewDimension = D3D11_VPOV_DIMENSION_TEXTURE2D;
        hr = ID3D11VideoDevice_CreateVideoProcessorOutputView(VDev, (ID3D11Resource *)dstTex, vpEnum, &ovd, &vpov);
    }
    if (SUCCEEDED(hr)) {
        ID3D11VideoContext1_VideoProcessorSetStreamColorSpace1(
            VCtx1, vp, 0u, DXGI_COLOR_SPACE_YCBCR_STUDIO_G22_LEFT_P709);
        ID3D11VideoContext1_VideoProcessorSetOutputColorSpace1(
            VCtx1, vp, DXGI_COLOR_SPACE_RGB_FULL_G22_NONE_P709);
        D3D11_VIDEO_PROCESSOR_STREAM strm;
        memset(&strm, 0, sizeof(strm));
        strm.Enable = TRUE;
        strm.pInputSurface = vpiv;
        hr = ID3D11VideoContext_VideoProcessorBlt(VCtx, vp, vpov, 0u, 1u, &strm);
    }

    uint8_t actRgb[64u * 64u * 3u];
    uint8_t refRgb[64u * 64u * 3u];
    memset(actRgb, 0, sizeof(actRgb));
    memset(refRgb, 0, sizeof(refRgb));
    if (SUCCEEDED(hr)) {
        hr = ReadbackRgb8FromTexture(Dev, Ctx, dstTex, DXGI_FORMAT_B8G8R8A8_UNORM, w, h, actRgb);
    }

    HRESULT hrRemoved = ID3D11Device_GetDeviceRemovedReason(Dev);
    if (vpov)   ID3D11VideoProcessorOutputView_Release(vpov);
    if (vpiv)   ID3D11VideoProcessorInputView_Release(vpiv);
    if (vp)     ID3D11VideoProcessor_Release(vp);
    if (vpEnum) ID3D11VideoProcessorEnumerator_Release(vpEnum);
    ID3D11Texture2D_Release(dstTex);

    if (FAILED(hr) || FAILED(hrRemoved)) {
        ID3D11Texture2D_Release(sharedTex);
        printf("  [CHILD] Cross-process VideoProcessorBlt failed hr=0x%08X removed=0x%08X\n",
               (unsigned)hr, (unsigned)hrRemoved);
        return 16;
    }

    uint16_t yPlane[64u * 64u];
    uint16_t uPlane[32u * 32u];
    uint16_t vPlane[32u * 32u];
    for (UINT i = 0; i < w * h; ++i) {
        yPlane[i] = Is10Bit ? g_HevcIntraRefYuv_10bit[i] : (uint16_t)g_HevcIntraRefYuv_8bit[i];
    }
    for (UINT i = 0; i < (w / 2u) * (h / 2u); ++i) {
        uPlane[i] = Is10Bit ? g_HevcIntraRefYuv_10bit[4096u + i] : (uint16_t)g_HevcIntraRefYuv_8bit[4096u + i];
        vPlane[i] = Is10Bit ? g_HevcIntraRefYuv_10bit[5120u + i] : (uint16_t)g_HevcIntraRefYuv_8bit[5120u + i];
    }
    double invMax = Is10Bit ? (1.0 / 1023.0) : (1.0 / 255.0);
    for (UINT y = 0; y < h; ++y) {
        for (UINT x = 0; x < w; ++x) {
            double cx = ((double)x + 0.5) * 0.5 - 0.5;
            double cy = ((double)y + 0.5) * 0.5 - 0.5;
            double Ys = (double)yPlane[y * w + x] * invMax;
            double Us = BilinearSamplePlane(uPlane, w / 2u, h / 2u, cx, cy, 0.0, 0.0, 31.0, 31.0, invMax);
            double Vs = BilinearSamplePlane(vPlane, w / 2u, h / 2u, cx, cy, 0.0, 0.0, 31.0, 31.0, invMax);
            double r = 0.0, g = 0.0, b = 0.0;
            YuvToRgbRef(Ys, Us, Vs, 1, Is10Bit, FALSE, &r, &g, &b);
            uint8_t *p = refRgb + ((size_t)y * w + x) * 3u;
            p[0] = ToU8(r);
            p[1] = ToU8(g);
            p[2] = ToU8(b);
        }
    }

    double psnr = 0.0, ssim = 0.0;
    ComputePsnrAndSsimRgb(refRgb, actRgb, w, h, &psnr, &ssim);

    /* 3. Cross-process Planar SRV creation on shared SAND128 texture */
    D3D11_SHADER_RESOURCE_VIEW_DESC srvDesc;
    memset(&srvDesc, 0, sizeof(srvDesc));
    srvDesc.Format                    = Is10Bit ? DXGI_FORMAT_R16_UNORM : DXGI_FORMAT_R8_UNORM;
    srvDesc.ViewDimension             = D3D11_SRV_DIMENSION_TEXTURE2D;
    srvDesc.Texture2D.MostDetailedMip = 0u;
    srvDesc.Texture2D.MipLevels       = 1u;
    ID3D11ShaderResourceView *ySrv = NULL;
    HRESULT hrSrv = ID3D11Device_CreateShaderResourceView(Dev, (ID3D11Resource *)sharedTex, &srvDesc, &ySrv);
    if (ySrv) ID3D11ShaderResourceView_Release(ySrv);

    ID3D11Texture2D_Release(sharedTex);

    if (psnr < MIN_PSNR_DB || ssim < MIN_SSIM || FAILED(hrSrv)) {
        printf("  [CHILD] Cross-process VP quality/SRV fail: PSNR=%.2f SSIM=%.5f hrSrv=0x%08X\n",
               psnr, ssim, (unsigned)hrSrv);
        return 17;
    }
    printf("  [CHILD] PASS (%s): YUV_mism=0 VP_PSNR=%.2f dB SSIM=%.5f SRV=0x%08X\n",
           Is10Bit ? "10-bit P010 SAND128" : "8-bit NV12 SAND128", psnr, ssim, (unsigned)hrSrv);
    fflush(stdout);
    return 0;
}

static BOOL RunCrossProcOneCase(
    ID3D11Device *Dev,
    ID3D11VideoDevice *VDev,
    ID3D11VideoContext *VCtx,
    BOOL Is10Bit,
    const char *Label)
{
    const GUID *profile = Is10Bit ? &kVc7HevcMain10Guid : &kVc7HevcMainGuid;
    DXGI_FORMAT fmt = Is10Bit ? DXGI_FORMAT_P010 : DXGI_FORMAT_NV12;
    const UINT w = 64u, h = 64u;

    WCHAR exePath[MAX_PATH];
    if (GetModuleFileNameW(NULL, exePath, MAX_PATH) == 0u) {
        RecordResult(Label, FALSE, "GetModuleFileNameW failed");
        return FALSE;
    }

    D3D11_VIDEO_DECODER_DESC desc;
    memset(&desc, 0, sizeof(desc));
    desc.Guid         = *profile;
    desc.SampleWidth  = w;
    desc.SampleHeight = h;
    desc.OutputFormat = fmt;

    D3D11_VIDEO_DECODER_CONFIG cfg;
    memset(&cfg, 0, sizeof(cfg));
    HRESULT hr = ID3D11VideoDevice_GetVideoDecoderConfig(VDev, &desc, 0u, &cfg);
    ID3D11VideoDecoder *dec = NULL;
    if (SUCCEEDED(hr)) {
        hr = ID3D11VideoDevice_CreateVideoDecoder(VDev, &desc, &cfg, &dec);
    }
    if (FAILED(hr) || !dec) {
        RecordResult(Label, FALSE, "CreateVideoDecoder failed");
        return FALSE;
    }

    D3D11_TEXTURE2D_DESC td;
    memset(&td, 0, sizeof(td));
    td.Width            = w;
    td.Height           = h;
    td.MipLevels        = 1u;
    td.ArraySize        = 1u;
    td.Format           = fmt;
    td.SampleDesc.Count = 1u;
    td.Usage            = D3D11_USAGE_DEFAULT;
    td.BindFlags        = D3D11_BIND_DECODER | D3D11_BIND_SHADER_RESOURCE;
    td.MiscFlags        = D3D11_RESOURCE_MISC_SHARED | D3D11_RESOURCE_MISC_SHARED_NTHANDLE;

    ID3D11Texture2D *dpbTex = NULL;
    hr = ID3D11Device_CreateTexture2D(Dev, &td, NULL, &dpbTex);
    if (FAILED(hr) || !dpbTex) {
        ID3D11VideoDecoder_Release(dec);
        char d[96]; sprintf(d, "CreateTexture2D(SHARED_NTHANDLE|DECODER) failed hr=0x%08X", (unsigned)hr);
        RecordResult(Label, FALSE, d);
        return FALSE;
    }

    D3D11_VIDEO_DECODER_OUTPUT_VIEW_DESC vdovDesc;
    memset(&vdovDesc, 0, sizeof(vdovDesc));
    vdovDesc.DecodeProfile        = *profile;
    vdovDesc.ViewDimension        = D3D11_VDOV_DIMENSION_TEXTURE2D;
    vdovDesc.Texture2D.ArraySlice = 0u;

    ID3D11VideoDecoderOutputView *vdov = NULL;
    hr = ID3D11VideoDevice_CreateVideoDecoderOutputView(VDev, (ID3D11Resource *)dpbTex, &vdovDesc, &vdov);
    if (SUCCEEDED(hr)) {
        hr = ID3D11VideoContext_DecoderBeginFrame(VCtx, dec, vdov, 0u, NULL);
    }

    if (SUCCEEDED(hr)) {
        void *pBuf = NULL;
        UINT bufSz = 0u;
        DXVA_PicParams_HEVC pp;
        memset(&pp, 0, sizeof(pp));
        pp.PicWidthInMinCbsY  = (USHORT)(w >> 3);
        pp.PicHeightInMinCbsY = (USHORT)(h >> 3);
        pp.chroma_format_idc  = 1;
        pp.bit_depth_luma_minus8   = Is10Bit ? 2 : 0;
        pp.bit_depth_chroma_minus8 = Is10Bit ? 2 : 0;
        pp.log2_max_pic_order_cnt_lsb_minus4 = 4;
        pp.CurrPic.Index7Bits     = 0;
        pp.CurrPic.AssociatedFlag = 0;
        pp.log2_min_luma_coding_block_size_minus3     = 0;
        pp.log2_diff_max_min_luma_coding_block_size   = 3;
        pp.log2_min_transform_block_size_minus2       = 0;
        pp.log2_diff_max_min_transform_block_size     = 3;
        pp.sps_temporal_mvp_enabled_flag              = 1;
        pp.pps_loop_filter_across_slices_enabled_flag = 1;
        pp.pps_deblocking_filter_disabled_flag        = 1;
        pp.IrapPicFlag  = 1;
        pp.IdrPicFlag   = 1;
        pp.IntraPicFlag = 1;
        for (int i = 0; i < 15; i++) pp.RefPicList[i].bPicEntry = 0xFF;
        for (int i = 0; i < 8; i++) {
            pp.RefPicSetStCurrBefore[i] = 0xFF;
            pp.RefPicSetStCurrAfter[i]  = 0xFF;
            pp.RefPicSetLtCurr[i]       = 0xFF;
        }

        const uint8_t *nal = Is10Bit ? g_HevcIntraNal_10bit : g_HevcIntraNal_8bit;
        UINT nalLen        = Is10Bit ? VC7_INTRA_10BIT_NAL_LEN : VC7_INTRA_8BIT_NAL_LEN;
        UINT bsLen         = 3u + nalLen;
        DXVA_Slice_HEVC_Short sc;
        memset(&sc, 0, sizeof(sc));
        sc.BSNALunitDataLocation = 0;
        sc.SliceBytesInBuffer    = bsLen;

        hr = ID3D11VideoContext_GetDecoderBuffer(VCtx, dec, D3D11_VIDEO_DECODER_BUFFER_PICTURE_PARAMETERS, &bufSz, &pBuf);
        if (SUCCEEDED(hr) && pBuf && bufSz >= sizeof(pp)) {
            memcpy(pBuf, &pp, sizeof(pp));
            ID3D11VideoContext_ReleaseDecoderBuffer(VCtx, dec, D3D11_VIDEO_DECODER_BUFFER_PICTURE_PARAMETERS);
        }
        if (SUCCEEDED(hr)) {
            hr = ID3D11VideoContext_GetDecoderBuffer(VCtx, dec, D3D11_VIDEO_DECODER_BUFFER_BITSTREAM, &bufSz, &pBuf);
            if (SUCCEEDED(hr) && pBuf && bufSz >= bsLen) {
                uint8_t *dst = (uint8_t *)pBuf;
                dst[0] = 0x00; dst[1] = 0x00; dst[2] = 0x01;
                memcpy(dst + 3, nal, nalLen);
                ID3D11VideoContext_ReleaseDecoderBuffer(VCtx, dec, D3D11_VIDEO_DECODER_BUFFER_BITSTREAM);
            }
        }
        if (SUCCEEDED(hr)) {
            hr = ID3D11VideoContext_GetDecoderBuffer(VCtx, dec, D3D11_VIDEO_DECODER_BUFFER_SLICE_CONTROL, &bufSz, &pBuf);
            if (SUCCEEDED(hr) && pBuf && bufSz >= sizeof(sc)) {
                memcpy(pBuf, &sc, sizeof(sc));
                ID3D11VideoContext_ReleaseDecoderBuffer(VCtx, dec, D3D11_VIDEO_DECODER_BUFFER_SLICE_CONTROL);
            }
        }

        D3D11_VIDEO_DECODER_BUFFER_DESC bds[3];
        memset(bds, 0, sizeof(bds));
        bds[0].BufferType = D3D11_VIDEO_DECODER_BUFFER_PICTURE_PARAMETERS;
        bds[0].DataSize   = sizeof(pp);
        bds[1].BufferType = D3D11_VIDEO_DECODER_BUFFER_BITSTREAM;
        bds[1].DataSize   = bsLen;
        bds[2].BufferType = D3D11_VIDEO_DECODER_BUFFER_SLICE_CONTROL;
        bds[2].DataSize   = sizeof(sc);
        if (SUCCEEDED(hr)) hr = ID3D11VideoContext_SubmitDecoderBuffers(VCtx, dec, 3u, bds);
        if (SUCCEEDED(hr)) hr = ID3D11VideoContext_DecoderEndFrame(VCtx, dec);
    }

    IDXGIResource1 *res1 = NULL;
    HANDLE hRaw = NULL, hInheritable = NULL;
    if (SUCCEEDED(hr)) {
        hr = ID3D11Texture2D_QueryInterface(dpbTex, &IID_IDXGIResource1, (void **)&res1);
        if (SUCCEEDED(hr) && res1) {
            hr = IDXGIResource1_CreateSharedHandle(res1, NULL, DXGI_SHARED_RESOURCE_READ, NULL, &hRaw);
            IDXGIResource1_Release(res1);
        }
    }
    if (SUCCEEDED(hr) && hRaw) {
        if (!DuplicateHandle(GetCurrentProcess(), hRaw, GetCurrentProcess(), &hInheritable,
                             0u, TRUE, DUPLICATE_SAME_ACCESS)) {
            hr = HRESULT_FROM_WIN32(GetLastError());
        }
    }

    DWORD childExit = 99u;
    if (SUCCEEDED(hr) && hInheritable) {
        WCHAR cmdLine[MAX_PATH + 128];
        STARTUPINFOW si;
        PROCESS_INFORMATION pi;
        memset(&si, 0, sizeof(si));
        si.cb = sizeof(si);
        memset(&pi, 0, sizeof(pi));
        _snwprintf(cmdLine, (sizeof(cmdLine) / sizeof(cmdLine[0])) - 1,
                   L"\"%ls\" test-crossproc-child 0x%llX %d",
                   exePath, (unsigned long long)(uintptr_t)hInheritable, Is10Bit ? 1 : 0);
        cmdLine[(sizeof(cmdLine) / sizeof(cmdLine[0])) - 1] = 0;

        if (CreateProcessW(exePath, cmdLine, NULL, NULL, TRUE, 0u, NULL, NULL, &si, &pi)) {
            if (WaitForSingleObject(pi.hProcess, 15000u) == WAIT_OBJECT_0) {
                GetExitCodeProcess(pi.hProcess, &childExit);
            } else {
                TerminateProcess(pi.hProcess, 98u);
                childExit = 98u;
            }
            CloseHandle(pi.hThread);
            CloseHandle(pi.hProcess);
        } else {
            childExit = 97u;
        }
    }

    if (hInheritable) CloseHandle(hInheritable);
    if (hRaw) CloseHandle(hRaw);
    if (vdov) ID3D11VideoDecoderOutputView_Release(vdov);
    ID3D11Texture2D_Release(dpbTex);
    ID3D11VideoDecoder_Release(dec);

    char d[128];
    sprintf(d, "hr=0x%08X childExit=%lu", (unsigned)hr, (unsigned long)childExit);
    RecordResult(Label, SUCCEEDED(hr) && childExit == 0u, d);
    return (SUCCEEDED(hr) && childExit == 0u);
}

static void RunCrossProcSand128AndBoundsSuite(
    LUID AdapterLuid,
    ID3D11Device *Dev,
    ID3D11DeviceContext *Ctx,
    ID3D11VideoDevice *VDev,
    ID3D11VideoContext *VCtx)
{
    (void)AdapterLuid;
    (void)EnableLoadDriverPrivilege();

    /* 1. Verify 8K (7680x4320), >4096 (4098x2160), odd (3841x2160), and <16 (8x8) cleanly decline HW decode */
    {
        static const struct { UINT W; UINT H; DXGI_FORMAT Fmt; } kBadShapes[] = {
            { 7680u, 4320u, DXGI_FORMAT_NV12 },
            { 7680u, 4320u, DXGI_FORMAT_P010 },
            { 4098u, 2160u, DXGI_FORMAT_NV12 },
            { 3840u, 4098u, DXGI_FORMAT_P010 },
            { 3841u, 2160u, DXGI_FORMAT_NV12 },
            {    8u,    8u, DXGI_FORMAT_NV12 },
            { 3840u, 2160u, DXGI_FORMAT_B8G8R8A8_UNORM }
        };
        int declinedCfg = 0;
        for (size_t i = 0; i < sizeof(kBadShapes) / sizeof(kBadShapes[0]); ++i) {
            D3D11_VIDEO_DECODER_DESC bd;
            memset(&bd, 0, sizeof(bd));
            bd.Guid         = (kBadShapes[i].Fmt == DXGI_FORMAT_P010) ? kVc7HevcMain10Guid : kVc7HevcMainGuid;
            bd.SampleWidth  = kBadShapes[i].W;
            bd.SampleHeight = kBadShapes[i].H;
            bd.OutputFormat = kBadShapes[i].Fmt;
            UINT cnt = 99u;
            HRESULT hrC = ID3D11VideoDevice_GetVideoDecoderConfigCount(VDev, &bd, &cnt);
            if (FAILED(hrC) || cnt == 0u) declinedCfg++;
        }

        D3D11_TEXTURE2D_DESC td8k;
        memset(&td8k, 0, sizeof(td8k));
        td8k.Width            = 7680u;
        td8k.Height           = 4320u;
        td8k.MipLevels        = 1u;
        td8k.ArraySize        = 4u;
        td8k.Format           = DXGI_FORMAT_NV12;
        td8k.SampleDesc.Count = 1u;
        td8k.Usage            = D3D11_USAGE_DEFAULT;
        td8k.BindFlags        = D3D11_BIND_DECODER;
        ID3D11Texture2D *tex8k = NULL;
        HRESULT hr8k = ID3D11Device_CreateTexture2D(Dev, &td8k, NULL, &tex8k);
        if (tex8k) ID3D11Texture2D_Release(tex8k);

        int totalBad = (int)(sizeof(kBadShapes) / sizeof(kBadShapes[0]));
        char d[128];
        sprintf(d, "declinedCfg=%d/%d 8kTexHr=0x%08X", declinedCfg, totalBad, (unsigned)hr8k);
        RecordResult("8K / >4096 / Odd / Non-YUV Decoder Clean Fallback",
                     declinedCfg == totalBad && FAILED(hr8k), d);
    }

    /* 2. Cross-process SHARED_NTHANDLE SAND128 8-bit NV12 & 10-bit P010 -> child VideoProcessorBlt + Copy + SRV */
    RunCrossProcOneCase(Dev, VDev, VCtx, FALSE, "Cross-Process SHARED_NTHANDLE SAND128 8-bit -> Child VP+Copy");
    RunCrossProcOneCase(Dev, VDev, VCtx, TRUE,  "Cross-Process SHARED_NTHANDLE SAND128 10-bit -> Child VP+Copy");
    ID3D11DeviceContext_ClearState(Ctx);
    ID3D11DeviceContext_Flush(Ctx);
}

static void CheckCrossProcSand128Teardown(LUID AdapterLuid)
{
    /* 3. Verify 0 MMU faults, 0 TDRs, and 0 leaked ContigSlices after cross-process close */
    {
        VC7_KMT_API kmt;
        if (LoadVc7KmtApi(&kmt)) {
            D3DKMT_OPENADAPTERFROMLUID oa;
            memset(&oa, 0, sizeof(oa));
            oa.AdapterLuid = AdapterLuid;
            if (kmt.OpenAdapterFromLuid(&oa) == 0) {
                VC7_NODE1_ESCAPE_PACKET tel;
                BOOL ok = FALSE;
                for (int w = 0; w < 30; ++w) {
                    ok = QueryNode1Diag(&kmt, oa.hAdapter, Vc7Node1EscQueryTelemetry, 0, 0, 0, 0, &tel);
                    if (ok && tel.HevcActiveSlices == 0u) break;
                    Sleep(10);
                }
                char d[160];
                sprintf(d, "Slices=%u MMUFaults=%llu N0Tdr=%u N1Tdr=%u P1Err=%llu",
                        tel.HevcActiveSlices, (unsigned long long)tel.MmuFaultCount,
                        tel.Node0TdrResetCount, tel.Node1TdrResetCount,
                        (unsigned long long)tel.Node1Phase1Errors);
                RecordResult("Cross-Process SAND128 Teardown & Zero-Fault Gate",
                             ok && tel.HevcActiveSlices == 0u &&
                             tel.MmuFaultCount == 0ull &&
                             tel.Node0TdrResetCount == 0u &&
                             tel.Node1TdrResetCount == 0u &&
                             tel.Node1Phase1Errors == 0ull, d);
                D3DKMT_CLOSEADAPTER ca = { oa.hAdapter };
                kmt.CloseAdapter(&ca);
            }
        }
    }
}

static BOOL QueryWddm2TelemetrySnapEx(
    LUID AdapterLuid, VC7_WDDM2_ESCAPE_PACKET *OutW2, BOOL PerProcessCl)
{
    memset(OutW2, 0, sizeof(*OutW2));
    OutW2->Base.Magic   = VC7_ESCAPE_MAGIC;
    OutW2->Base.Version = VC7_ESCAPE_VERSION;
    OutW2->Base.Op      = Vc7EscapeQueryWddm2Telemetry;
    OutW2->Base.Param0  = PerProcessCl ? 1UL : 0UL;
    LONG st = 0;
    return RunVc7Escape(AdapterLuid, OutW2, sizeof(*OutW2), &st);
}

static BOOL QueryWddm2TelemetrySnap(LUID AdapterLuid, VC7_WDDM2_ESCAPE_PACKET *OutW2)
{
    return QueryWddm2TelemetrySnapEx(AdapterLuid, OutW2, FALSE);
}

static void RunWave2Suite(
    LUID AdapterLuid,
    ID3D11Device *Dev, ID3D11DeviceContext *Ctx,
    ID3D11VideoDevice *VDev, ID3D11VideoContext *VCtx)
{
    printf("\n--- Running Wave 2 (BD-04 Zero-Copy SAND128, BD-05 3-Tier DVFS, BD-06 RGB10A2/YUY2) ---\n");
    (void)EnableLoadDriverPrivilege();

    /* [W2-1] BD-06: IDXGIOutput3::CheckOverlaySupport across all 5 Chrome/Edge formats */
    {
        IDXGIDevice *dxgiDev = NULL;
        IDXGIAdapter *dxgiAdp = NULL;
        IDXGIOutput *out0 = NULL;
        IDXGIOutput3 *out3 = NULL;
        UINT fBgra = 0u, fNv12 = 0u, fP010 = 0u, fRgb10 = 0u, fYuy2 = 0u;
        BOOL qOk = FALSE;
        if (SUCCEEDED(ID3D11Device_QueryInterface(Dev, &IID_IDXGIDevice, (void **)&dxgiDev)) && dxgiDev) {
            if (SUCCEEDED(IDXGIDevice_GetAdapter(dxgiDev, &dxgiAdp)) && dxgiAdp) {
                if (SUCCEEDED(IDXGIAdapter_EnumOutputs(dxgiAdp, 0u, &out0)) && out0) {
                    if (SUCCEEDED(IDXGIOutput_QueryInterface(out0, &IID_IDXGIOutput3, (void **)&out3)) && out3) {
                        qOk = SUCCEEDED(IDXGIOutput3_CheckOverlaySupport(out3, DXGI_FORMAT_B8G8R8A8_UNORM, (IUnknown *)Dev, &fBgra)) &&
                              SUCCEEDED(IDXGIOutput3_CheckOverlaySupport(out3, DXGI_FORMAT_NV12,           (IUnknown *)Dev, &fNv12)) &&
                              SUCCEEDED(IDXGIOutput3_CheckOverlaySupport(out3, DXGI_FORMAT_P010,           (IUnknown *)Dev, &fP010)) &&
                              SUCCEEDED(IDXGIOutput3_CheckOverlaySupport(out3, DXGI_FORMAT_R10G10B10A2_UNORM, (IUnknown *)Dev, &fRgb10)) &&
                              SUCCEEDED(IDXGIOutput3_CheckOverlaySupport(out3, DXGI_FORMAT_YUY2,           (IUnknown *)Dev, &fYuy2));
                        IDXGIOutput3_Release(out3);
                    }
                    IDXGIOutput_Release(out0);
                }
                IDXGIAdapter_Release(dxgiAdp);
            }
            IDXGIDevice_Release(dxgiDev);
        }
        const UINT kScale = DXGI_OVERLAY_SUPPORT_FLAG_SCALING;
        char d[192];
        sprintf(d, "BGRA=0x%X NV12=0x%X P010=0x%X RGB10A2=0x%X YUY2=0x%X (need SCALING=0x%X)",
                fBgra, fNv12, fP010, fRgb10, fYuy2, kScale);
        RecordResult("[W2-1] IDXGIOutput3::CheckOverlaySupport (All 5 Formats SCALING)",
                     qOk && ((fBgra & kScale) != 0u) && ((fNv12 & kScale) != 0u) &&
                     ((fP010 & kScale) != 0u) && ((fRgb10 & kScale) != 0u) && ((fYuy2 & kScale) != 0u),
                     d);
    }

    /* [W2-2] BD-04: Zero-3D-Copy SAND128 (NV12 & P030) Swapchain Aliasing + Cross-Device Deferred Detile */
    for (int is10 = 0; is10 <= 1; ++is10) {
        const GUID *prof = is10 ? &kVc7HevcMain10Guid : &kVc7HevcMainGuid;
        DXGI_FORMAT fmt  = is10 ? DXGI_FORMAT_P010 : DXGI_FORMAT_NV12;
        UINT w = 64u, h = 64u;

        D3D11_VIDEO_DECODER_DESC vdd = { *prof, w, h, fmt };
        D3D11_VIDEO_DECODER_CONFIG vcfg;
        memset(&vcfg, 0, sizeof(vcfg));
        ID3D11VideoDecoder *dec = NULL;
        ID3D11Texture2D *dpbTex = NULL, *mpoSwap = NULL, *stg = NULL;
        ID3D11VideoDecoderOutputView *vdov = NULL;
        BOOL ok = FALSE;
        ULONGLONG clDelta = 999ull, tfuDelta = 0ull;
        int maxDiff = 999;

        if (SUCCEEDED(ID3D11VideoDevice_GetVideoDecoderConfig(VDev, &vdd, 0u, &vcfg)) &&
            SUCCEEDED(ID3D11VideoDevice_CreateVideoDecoder(VDev, &vdd, &vcfg, &dec)) && dec) {
            D3D11_TEXTURE2D_DESC td;
            memset(&td, 0, sizeof(td));
            td.Width = w; td.Height = h; td.MipLevels = 1; td.ArraySize = 2;
            td.Format = fmt; td.SampleDesc.Count = 1; td.Usage = D3D11_USAGE_DEFAULT;
            td.BindFlags = D3D11_BIND_DECODER | D3D11_BIND_SHADER_RESOURCE;
            if (SUCCEEDED(ID3D11Device_CreateTexture2D(Dev, &td, NULL, &dpbTex)) && dpbTex) {
                D3D11_VIDEO_DECODER_OUTPUT_VIEW_DESC vdo;
                memset(&vdo, 0, sizeof(vdo));
                vdo.DecodeProfile = *prof;
                vdo.ViewDimension = D3D11_VDOV_DIMENSION_TEXTURE2D;
                vdo.Texture2D.ArraySlice = 1;
                if (SUCCEEDED(ID3D11VideoDevice_CreateVideoDecoderOutputView(VDev, (ID3D11Resource *)dpbTex, &vdo, &vdov)) && vdov &&
                    SUCCEEDED(ID3D11VideoContext_DecoderBeginFrame(VCtx, dec, vdov, 0, NULL))) {
                    void *pBuf = NULL; UINT bufSz = 0;
                    DXVA_PicParams_HEVC pp; memset(&pp, 0, sizeof(pp));
                    pp.PicWidthInMinCbsY = (USHORT)(w >> 3); pp.PicHeightInMinCbsY = (USHORT)(h >> 3);
                    pp.chroma_format_idc = 1;
                    pp.bit_depth_luma_minus8 = is10 ? 2 : 0; pp.bit_depth_chroma_minus8 = is10 ? 2 : 0;
                    pp.log2_max_pic_order_cnt_lsb_minus4 = 4; pp.CurrPic.Index7Bits = 1;
                    pp.log2_diff_max_min_luma_coding_block_size = 3;
                    pp.log2_diff_max_min_transform_block_size = 3;
                    pp.sps_temporal_mvp_enabled_flag = 1;
                    pp.pps_loop_filter_across_slices_enabled_flag = 1;
                    pp.pps_deblocking_filter_disabled_flag = 1;
                    pp.IrapPicFlag = 1; pp.IdrPicFlag = 1; pp.IntraPicFlag = 1;
                    for (int i = 0; i < 15; i++) pp.RefPicList[i].bPicEntry = 0xFF;
                    for (int i = 0; i < 8; i++) { pp.RefPicSetStCurrBefore[i] = 0xFF; pp.RefPicSetStCurrAfter[i] = 0xFF; pp.RefPicSetLtCurr[i] = 0xFF; }
                    if (SUCCEEDED(ID3D11VideoContext_GetDecoderBuffer(VCtx, dec, D3D11_VIDEO_DECODER_BUFFER_PICTURE_PARAMETERS, &bufSz, &pBuf))) {
                        memcpy(pBuf, &pp, sizeof(pp));
                        ID3D11VideoContext_ReleaseDecoderBuffer(VCtx, dec, D3D11_VIDEO_DECODER_BUFFER_PICTURE_PARAMETERS);
                    }
                    const uint8_t *nal = is10 ? g_HevcIntraNal_10bit : g_HevcIntraNal_8bit;
                    UINT nalLen = is10 ? VC7_INTRA_10BIT_NAL_LEN : VC7_INTRA_8BIT_NAL_LEN;
                    UINT bsLen  = 3u + nalLen;
                    if (SUCCEEDED(ID3D11VideoContext_GetDecoderBuffer(VCtx, dec, D3D11_VIDEO_DECODER_BUFFER_BITSTREAM, &bufSz, &pBuf))) {
                        uint8_t *dst = (uint8_t *)pBuf; dst[0] = 0; dst[1] = 0; dst[2] = 1;
                        memcpy(dst + 3, nal, nalLen);
                        ID3D11VideoContext_ReleaseDecoderBuffer(VCtx, dec, D3D11_VIDEO_DECODER_BUFFER_BITSTREAM);
                    }
                    DXVA_Slice_HEVC_Short sc = { 0, bsLen, 0 };
                    if (SUCCEEDED(ID3D11VideoContext_GetDecoderBuffer(VCtx, dec, D3D11_VIDEO_DECODER_BUFFER_SLICE_CONTROL, &bufSz, &pBuf))) {
                        memcpy(pBuf, &sc, sizeof(sc));
                        ID3D11VideoContext_ReleaseDecoderBuffer(VCtx, dec, D3D11_VIDEO_DECODER_BUFFER_SLICE_CONTROL);
                    }
                    D3D11_VIDEO_DECODER_BUFFER_DESC bds[3];
                    memset(bds, 0, sizeof(bds));
                    bds[0].BufferType = D3D11_VIDEO_DECODER_BUFFER_PICTURE_PARAMETERS;
                    bds[0].DataSize   = sizeof(pp);
                    bds[1].BufferType = D3D11_VIDEO_DECODER_BUFFER_BITSTREAM;
                    bds[1].DataSize   = bsLen;
                    bds[2].BufferType = D3D11_VIDEO_DECODER_BUFFER_SLICE_CONTROL;
                    bds[2].DataSize   = sizeof(sc);
                    (void)ID3D11VideoContext_SubmitDecoderBuffers(VCtx, dec, 3, bds);
                    (void)ID3D11VideoContext_DecoderEndFrame(VCtx, dec);
                }

                /* Create shared Segment-1 MPO YUV swapchain surface */
                D3D11_TEXTURE2D_DESC swd = td;
                swd.ArraySize = 1;
                swd.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;
                swd.MiscFlags = D3D11_RESOURCE_MISC_SHARED | D3D11_RESOURCE_MISC_SHARED_NTHANDLE;
                if (SUCCEEDED(ID3D11Device_CreateTexture2D(Dev, &swd, NULL, &mpoSwap)) && mpoSwap) {
                    ID3D11DeviceContext_Flush(Ctx);
                    Sleep(20);
                    VC7_WDDM2_ESCAPE_PACKET w0, w1;
                    (void)QueryWddm2TelemetrySnap(AdapterLuid, &w0);
                    for (int f = 0; f < 10; ++f) {
                        ID3D11DeviceContext_CopySubresourceRegion(
                            Ctx, (ID3D11Resource *)mpoSwap, 0, 0, 0, 0,
                            (ID3D11Resource *)dpbTex, 1, NULL);
                    }
                    ID3D11DeviceContext_Flush(Ctx);
                    Sleep(25);
                    (void)QueryWddm2TelemetrySnap(AdapterLuid, &w1);
                    clDelta  = w1.Node0ClJobs  - w0.Node0ClJobs;
                    tfuDelta = w1.Node0TfuJobs - w0.Node0TfuJobs;

                    /* Verify cross-device DWM-style shared open + SAND128 tag sync via VideoProcessorBlt */
                    BOOL xdevVpOk = FALSE;
                    IDXGIResource1 *res1 = NULL;
                    HANDLE hNt = NULL;
                    if (SUCCEEDED(ID3D11Texture2D_QueryInterface(mpoSwap, &IID_IDXGIResource1, (void **)&res1)) && res1) {
                        (void)IDXGIResource1_CreateSharedHandle(res1, NULL, GENERIC_ALL, NULL, &hNt);
                        IDXGIResource1_Release(res1);
                    }
                    if (hNt != NULL) {
                        IDXGIDevice *dxd = NULL; IDXGIAdapter *dxa = NULL;
                        ID3D11Device *dev2 = NULL; ID3D11DeviceContext *ctx2 = NULL;
                        ID3D11Device1 *dev2_1 = NULL; ID3D11Texture2D *openTex = NULL;
                        if (SUCCEEDED(ID3D11Device_QueryInterface(Dev, &IID_IDXGIDevice, (void **)&dxd)) && dxd &&
                            SUCCEEDED(IDXGIDevice_GetAdapter(dxd, &dxa)) && dxa &&
                            SUCCEEDED(D3D11CreateDevice(dxa, D3D_DRIVER_TYPE_UNKNOWN, NULL, D3D11_CREATE_DEVICE_VIDEO_SUPPORT | D3D11_CREATE_DEVICE_BGRA_SUPPORT, NULL, 0, D3D11_SDK_VERSION, &dev2, NULL, &ctx2)) &&
                            SUCCEEDED(ID3D11Device_QueryInterface(dev2, &IID_ID3D11Device1, (void **)&dev2_1)) &&
                            SUCCEEDED(ID3D11Device1_OpenSharedResource1(dev2_1, hNt, &IID_ID3D11Texture2D, (void **)&openTex)) && openTex) {
                            ID3D11VideoDevice *vd2 = NULL; ID3D11VideoContext *vc2 = NULL;
                            ID3D11Texture2D *bg2 = NULL;
                            D3D11_TEXTURE2D_DESC bgd = swd;
                            bgd.Format = DXGI_FORMAT_B8G8R8A8_UNORM;
                            bgd.MiscFlags = 0;
                            if (SUCCEEDED(ID3D11Device_QueryInterface(dev2, &IID_ID3D11VideoDevice, (void **)&vd2)) &&
                                SUCCEEDED(ID3D11DeviceContext_QueryInterface(ctx2, &IID_ID3D11VideoContext, (void **)&vc2)) &&
                                SUCCEEDED(ID3D11Device_CreateTexture2D(dev2, &bgd, NULL, &bg2)) && bg2) {
                                D3D11_VIDEO_PROCESSOR_CONTENT_DESC vcd2 = { D3D11_VIDEO_FRAME_FORMAT_PROGRESSIVE, {0}, w, h, {0}, w, h, D3D11_VIDEO_USAGE_PLAYBACK_NORMAL };
                                ID3D11VideoProcessorEnumerator *vpe2 = NULL;
                                ID3D11VideoProcessor *vp2 = NULL;
                                ID3D11VideoProcessorInputView *iv2 = NULL;
                                ID3D11VideoProcessorOutputView *ov2 = NULL;
                                D3D11_VIDEO_PROCESSOR_INPUT_VIEW_DESC ivd2 = { 0, D3D11_VPIV_DIMENSION_TEXTURE2D, { { 0, 0 } } };
                                D3D11_VIDEO_PROCESSOR_OUTPUT_VIEW_DESC ovd2 = { D3D11_VPOV_DIMENSION_TEXTURE2D, { { 0 } } };
                                if (SUCCEEDED(ID3D11VideoDevice_CreateVideoProcessorEnumerator(vd2, &vcd2, &vpe2)) &&
                                    SUCCEEDED(ID3D11VideoDevice_CreateVideoProcessor(vd2, vpe2, 0, &vp2)) &&
                                    SUCCEEDED(ID3D11VideoDevice_CreateVideoProcessorInputView(vd2, (ID3D11Resource *)openTex, vpe2, &ivd2, &iv2)) &&
                                    SUCCEEDED(ID3D11VideoDevice_CreateVideoProcessorOutputView(vd2, (ID3D11Resource *)bg2, vpe2, &ovd2, &ov2))) {
                                    D3D11_VIDEO_PROCESSOR_STREAM st2;
                                    memset(&st2, 0, sizeof(st2));
                                    st2.Enable = TRUE;
                                    st2.pInputSurface = iv2;
                                    if (SUCCEEDED(ID3D11VideoContext_VideoProcessorBlt(vc2, vp2, ov2, 0, 1, &st2))) {
                                        ID3D11DeviceContext_Flush(ctx2);
                                        xdevVpOk = TRUE;
                                    }
                                }
                                if (ov2)  ID3D11VideoProcessorOutputView_Release(ov2);
                                if (iv2)  ID3D11VideoProcessorInputView_Release(iv2);
                                if (vp2)  ID3D11VideoProcessor_Release(vp2);
                                if (vpe2) ID3D11VideoProcessorEnumerator_Release(vpe2);
                            }
                            if (bg2) ID3D11Texture2D_Release(bg2);
                            if (vc2) ID3D11VideoContext_Release(vc2);
                            if (vd2) ID3D11VideoDevice_Release(vd2);
                            ID3D11Texture2D_Release(openTex);
                        }
                        if (dev2_1) ID3D11Device1_Release(dev2_1);
                        if (ctx2)   ID3D11DeviceContext_Release(ctx2);
                        if (dev2)   ID3D11Device_Release(dev2);
                        if (dxa)    IDXGIAdapter_Release(dxa);
                        if (dxd)    IDXGIDevice_Release(dxd);
                        CloseHandle(hNt);
                    }

                    /* Also verify deferred detile materialization on CopyResource -> STAGING */
                    D3D11_TEXTURE2D_DESC std2 = swd;
                    std2.Usage = D3D11_USAGE_STAGING; std2.BindFlags = 0; std2.MiscFlags = 0;
                    std2.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
                    if (xdevVpOk && SUCCEEDED(ID3D11Device_CreateTexture2D(Dev, &std2, NULL, &stg)) && stg) {
                        ID3D11DeviceContext_CopyResource(Ctx, (ID3D11Resource *)stg, (ID3D11Resource *)mpoSwap);
                        D3D11_MAPPED_SUBRESOURCE mr;
                        if (SUCCEEDED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)stg, 0, D3D11_MAP_READ, 0, &mr))) {
                            maxDiff = 0;
                            const uint8_t *base = (const uint8_t *)mr.pData;
                            for (UINT y = 0; y < h; ++y) {
                                for (UINT x = 0; x < w; ++x) {
                                    int got = is10
                                        ? (int)(((const uint16_t *)(base + y * mr.RowPitch))[x] >> 6)
                                        : (int)(base + y * mr.RowPitch)[x];
                                    int exp = is10
                                        ? (int)g_HevcIntraRefYuv_10bit[y * w + x]
                                        : (int)g_HevcIntraRefYuv_8bit[y * w + x];
                                    int df = abs(got - exp);
                                    if (df > maxDiff) maxDiff = df;
                                }
                            }
                            ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)stg, 0);
                            ok = (clDelta == 0ull && tfuDelta >= 20ull && maxDiff == 0);
                        }
                    }
                }
            }
        }
        if (stg)     ID3D11Texture2D_Release(stg);
        if (mpoSwap) ID3D11Texture2D_Release(mpoSwap);
        if (vdov)    ID3D11VideoDecoderOutputView_Release(vdov);
        if (dpbTex)  ID3D11Texture2D_Release(dpbTex);
        if (dec)     ID3D11VideoDecoder_Release(dec);

        char d[192];
        sprintf(d, "10Frames Node0ClDelta=%llu (expect 0) TfuDelta=%llu ReadbackMaxDiff=%d",
                (unsigned long long)clDelta, (unsigned long long)tfuDelta, maxDiff);
        RecordResult(is10 ? "[W2-2b] BD-04 Zero-3D-Copy P030 Swapchain + Deferred Detile"
                          : "[W2-2a] BD-04 Zero-3D-Copy NV12 SAND128 Swapchain + Deferred Detile",
                     ok, d);
    }

    /* [W2-3] BD-05: 3-Tier Workload-Aware GPU Clock Governor (500 MHz TFU / 650 MHz Mid / Max Boost) */
    {
        Sleep(850);
        D3D11_TEXTURE2D_DESC td;
        memset(&td, 0, sizeof(td));
        td.Width = 512; td.Height = 512; td.MipLevels = 1; td.ArraySize = 1;
        td.Format = DXGI_FORMAT_B8G8R8A8_UNORM; td.SampleDesc.Count = 1;
        td.Usage = D3D11_USAGE_STAGING; td.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
        ID3D11Texture2D *tSrc = NULL, *tDst = NULL, *rtA = NULL;
        ID3D11RenderTargetView *rtvA = NULL;
        (void)ID3D11Device_CreateTexture2D(Dev, &td, NULL, &tSrc);
        td.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
        (void)ID3D11Device_CreateTexture2D(Dev, &td, NULL, &tDst);
        td.Usage = D3D11_USAGE_DEFAULT; td.CPUAccessFlags = 0; td.BindFlags = D3D11_BIND_RENDER_TARGET;
        (void)ID3D11Device_CreateTexture2D(Dev, &td, NULL, &rtA);
        if (rtA) (void)ID3D11Device_CreateRenderTargetView(Dev, (ID3D11Resource *)rtA, NULL, &rtvA);

        VC7_WDDM2_ESCAPE_PACKET wIdle, wTfu, wMid, wMax;
        (void)QueryWddm2TelemetrySnap(AdapterLuid, &wIdle);

        for (int i = 0; i < 30 && tSrc && tDst; ++i) {
            ID3D11DeviceContext_CopyResource(Ctx, (ID3D11Resource *)tDst, (ID3D11Resource *)tSrc);
            ID3D11DeviceContext_Flush(Ctx);
            Sleep(16);
        }
        (void)QueryWddm2TelemetrySnap(AdapterLuid, &wTfu);
        ULONG tfuLvl = (wTfu.ReservedExt2 >> 16) & 0xFFFFu;
        ULONG tfuMHz = wTfu.ReservedExt / 1000000u;

        Sleep(850);
        if (rtvA) {
            const FLOAT c1[4] = { 0.2f, 0.4f, 0.6f, 1.0f };
            ID3D11DeviceContext_ClearRenderTargetView(Ctx, rtvA, c1);
            D3D11_BOX b1 = { 0, 0, 0, 4, 4, 1 };
            ID3D11DeviceContext_CopySubresourceRegion(Ctx, (ID3D11Resource *)tDst, 0, 0, 0, 0, (ID3D11Resource *)rtA, 0, &b1);
            ID3D11DeviceContext_Flush(Ctx);
            Sleep(15);
        }
        (void)QueryWddm2TelemetrySnap(AdapterLuid, &wMid);
        ULONG midLvl = (wMid.ReservedExt2 >> 16) & 0xFFFFu;
        ULONG midMHz = wMid.ReservedExt / 1000000u;

        for (int b = 0; b < 4 && rtvA; ++b) {
            const FLOAT cb[4] = { 0.1f * (FLOAT)b, 0.5f, 0.2f, 1.0f };
            ID3D11DeviceContext_ClearRenderTargetView(Ctx, rtvA, cb);
            D3D11_BOX b1 = { 0, 0, 0, 4, 4, 1 };
            ID3D11DeviceContext_CopySubresourceRegion(Ctx, (ID3D11Resource *)tDst, 0, 0, 0, 0, (ID3D11Resource *)rtA, 0, &b1);
            ID3D11DeviceContext_Flush(Ctx);
            Sleep(4);
        }
        Sleep(15);
        (void)QueryWddm2TelemetrySnap(AdapterLuid, &wMax);
        ULONG maxLvl = (wMax.ReservedExt2 >> 16) & 0xFFFFu;
        ULONG maxMHz = wMax.ReservedExt / 1000000u;

        if (rtvA) ID3D11RenderTargetView_Release(rtvA);
        if (rtA)  ID3D11Texture2D_Release(rtA);
        if (tDst) ID3D11Texture2D_Release(tDst);
        if (tSrc) ID3D11Texture2D_Release(tSrc);

        char d[224];
        sprintf(d, "TFU=(Lvl=%u,%u MHz) Light3D=(Lvl=%u,%u MHz) Burst3D=(Lvl=%u,%u MHz)",
                tfuLvl, tfuMHz, midLvl, midMHz, maxLvl, maxMHz);
        BOOL tfuNo3d = (wTfu.Node0ClJobs == wIdle.Node0ClJobs && wTfu.Node0CsdJobs == wIdle.Node0CsdJobs);
        BOOL passGov = (!tfuNo3d || (tfuLvl == 0u && tfuMHz <= 550u)) &&
                       (midLvl >= 1u && midMHz >= 600u) &&
                       (maxLvl == 2u && maxMHz >= 750u && maxMHz >= midMHz);
        RecordResult("[W2-3] BD-05 3-Tier GPU Clock Governor (TFU 500 / Mid 650 / Max Boost)", passGov, d);
    }

    /* [W2-4] BD-06: YUY2 -> R10G10B10A2 Hardware VideoProcessorBlt */
    {
        const UINT yw = 320u, yh = 180u;
        uint8_t *yuy2Sys = (uint8_t *)malloc((size_t)yw * 2u * yh);
        uint8_t *refRgb  = (uint8_t *)malloc((size_t)yw * yh * 3u);
        uint8_t *actRgb  = (uint8_t *)malloc((size_t)yw * yh * 3u);
        BOOL yuy2Ok = FALSE;
        double psnrDb = 0.0, ssimVal = 0.0;

        if (yuy2Sys && refRgb && actRgb) {
            for (UINT y = 0; y < yh; ++y) {
                for (UINT cx = 0; cx < yw / 2u; ++cx) {
                    uint8_t y0 = (uint8_t)(16u + ((cx * 2u * 219u) / yw));
                    uint8_t y1 = (uint8_t)(16u + (((cx * 2u + 1u) * 219u) / yw));
                    uint8_t u0 = (uint8_t)(64u + ((y * 128u) / yh));
                    uint8_t v0 = (uint8_t)(192u - ((y * 128u) / yh));
                    size_t off = ((size_t)y * (yw / 2u) + cx) * 4u;
                    yuy2Sys[off + 0] = y0;
                    yuy2Sys[off + 1] = u0;
                    yuy2Sys[off + 2] = y1;
                    yuy2Sys[off + 3] = v0;

                    for (int sub = 0; sub < 2; ++sub) {
                        double yn = ((double)(sub ? y1 : y0) - 16.0) / 219.0;
                        double cb = ((double)u0 - 128.0) / 224.0;
                        double cr = ((double)v0 - 128.0) / 224.0;
                        double r = yn + 1.5748 * cr;
                        double g = yn - 0.187324 * cb - 0.468124 * cr;
                        double b = yn + 1.8556 * cb;
                        uint8_t *rp = refRgb + ((size_t)y * yw + cx * 2u + (UINT)sub) * 3u;
                        rp[0] = ToU8(r); rp[1] = ToU8(g); rp[2] = ToU8(b);
                    }
                }
            }

            D3D11_TEXTURE2D_DESC ytd;
            memset(&ytd, 0, sizeof(ytd));
            ytd.Width = yw; ytd.Height = yh; ytd.MipLevels = 1; ytd.ArraySize = 1;
            ytd.Format = DXGI_FORMAT_YUY2; ytd.SampleDesc.Count = 1;
            ytd.Usage = D3D11_USAGE_DEFAULT;
            ytd.BindFlags = 0;
            ytd.MiscFlags = D3D11_RESOURCE_MISC_SHARED;
            D3D11_SUBRESOURCE_DATA initD = { yuy2Sys, yw * 2u, 0u };
            ID3D11Texture2D *yTex = NULL, *rgb10Dst = NULL;
            if (SUCCEEDED(ID3D11Device_CreateTexture2D(Dev, &ytd, &initD, &yTex)) && yTex) {
                ytd.Format = DXGI_FORMAT_R10G10B10A2_UNORM;
                ytd.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;
                ytd.MiscFlags = 0;
                if (SUCCEEDED(ID3D11Device_CreateTexture2D(Dev, &ytd, NULL, &rgb10Dst)) && rgb10Dst) {
                    D3D11_VIDEO_PROCESSOR_CONTENT_DESC vcd;
                    memset(&vcd, 0, sizeof(vcd));
                    vcd.InputFrameFormat = D3D11_VIDEO_FRAME_FORMAT_PROGRESSIVE;
                    vcd.InputWidth = yw; vcd.InputHeight = yh;
                    vcd.OutputWidth = yw; vcd.OutputHeight = yh;
                    ID3D11VideoProcessorEnumerator *vpe = NULL;
                    ID3D11VideoProcessor *vp = NULL;
                    ID3D11VideoProcessorInputView *vpiv = NULL;
                    ID3D11VideoProcessorOutputView *vpov = NULL;
                    if (SUCCEEDED(ID3D11VideoDevice_CreateVideoProcessorEnumerator(VDev, &vcd, &vpe)) && vpe &&
                        SUCCEEDED(ID3D11VideoDevice_CreateVideoProcessor(VDev, vpe, 0, &vp)) && vp) {
                        D3D11_VIDEO_PROCESSOR_INPUT_VIEW_DESC ivd;
                        memset(&ivd, 0, sizeof(ivd));
                        ivd.ViewDimension = D3D11_VPIV_DIMENSION_TEXTURE2D;
                        D3D11_VIDEO_PROCESSOR_OUTPUT_VIEW_DESC ovd;
                        memset(&ovd, 0, sizeof(ovd));
                        ovd.ViewDimension = D3D11_VPOV_DIMENSION_TEXTURE2D;
                        if (SUCCEEDED(ID3D11VideoDevice_CreateVideoProcessorInputView(VDev, (ID3D11Resource *)yTex, vpe, &ivd, &vpiv)) &&
                            SUCCEEDED(ID3D11VideoDevice_CreateVideoProcessorOutputView(VDev, (ID3D11Resource *)rgb10Dst, vpe, &ovd, &vpov))) {
                            D3D11_VIDEO_PROCESSOR_COLOR_SPACE scs;
                            memset(&scs, 0, sizeof(scs));
                            scs.YCbCr_Matrix = 1;
                            scs.Nominal_Range = D3D11_VIDEO_PROCESSOR_NOMINAL_RANGE_16_235;
                            ID3D11VideoContext_VideoProcessorSetStreamColorSpace(VCtx, vp, 0, &scs);
                            D3D11_VIDEO_PROCESSOR_STREAM strm;
                            memset(&strm, 0, sizeof(strm));
                            strm.Enable = TRUE;
                            strm.pInputSurface = vpiv;
                            if (SUCCEEDED(ID3D11VideoContext_VideoProcessorBlt(VCtx, vp, vpov, 0, 1, &strm)) &&
                                SUCCEEDED(ReadbackRgb8FromTexture(Dev, Ctx, rgb10Dst, DXGI_FORMAT_R10G10B10A2_UNORM, yw, yh, actRgb))) {
                                ComputePsnrAndSsimRgb(refRgb, actRgb, yw, yh, &psnrDb, &ssimVal);
                                yuy2Ok = (psnrDb >= MIN_PSNR_DB && ssimVal >= MIN_SSIM);
                            }
                        }
                    }
                    if (vpov) ID3D11VideoProcessorOutputView_Release(vpov);
                    if (vpiv) ID3D11VideoProcessorInputView_Release(vpiv);
                    if (vp)   ID3D11VideoProcessor_Release(vp);
                    if (vpe)  ID3D11VideoProcessorEnumerator_Release(vpe);
                    ID3D11Texture2D_Release(rgb10Dst);
                }
                ID3D11Texture2D_Release(yTex);
            }
        }
        free(yuy2Sys); free(refRgb); free(actRgb);
        char d[128];
        sprintf(d, "YUY2->RGB10A2 PSNR=%.2f dB, SSIM=%.5f", psnrDb, ssimVal);
        RecordResult("[W2-4] BD-06 YUY2 -> R10G10B10A2 Hardware VideoProcessorBlt", yuy2Ok, d);
    }

    /* [W2-5] VLC Regression: Odd-Width 997x561 R10G10B10A2 Flip Swapchain Render + Pitch Integrity */
    {
        const UINT ow = 997u, oh = 561u;
        BOOL oddOk = FALSE;
        int maxDiff = 999;
        HWND hwnd = CreateWindowExW(
            WS_EX_TOPMOST, L"STATIC", L"Vc7OddRgb10Test",
            WS_POPUP | WS_VISIBLE, 16, 16, (int)ow, (int)oh,
            NULL, NULL, GetModuleHandleW(NULL), NULL);
        IDXGIDevice *dxd = NULL; IDXGIAdapter *dxa = NULL; IDXGIFactory2 *dxf2 = NULL;
        IDXGISwapChain1 *sc = NULL; ID3D11Texture2D *bb = NULL;
        ID3D11RenderTargetView *rtv = NULL; ID3D11DeviceContext1 *ctx1 = NULL;
        uint8_t *act = (uint8_t *)malloc((size_t)ow * oh * 3u);

        if (hwnd && act &&
            SUCCEEDED(ID3D11Device_QueryInterface(Dev, &IID_IDXGIDevice, (void **)&dxd)) && dxd &&
            SUCCEEDED(IDXGIDevice_GetAdapter(dxd, &dxa)) && dxa &&
            SUCCEEDED(IDXGIAdapter_GetParent(dxa, &IID_IDXGIFactory2, (void **)&dxf2)) && dxf2) {
            DXGI_SWAP_CHAIN_DESC1 scd;
            memset(&scd, 0, sizeof(scd));
            scd.Width = ow; scd.Height = oh;
            scd.Format = DXGI_FORMAT_R10G10B10A2_UNORM;
            scd.SampleDesc.Count = 1;
            scd.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
            scd.BufferCount = 2;
            scd.SwapEffect  = DXGI_SWAP_EFFECT_FLIP_DISCARD;
            scd.Scaling     = DXGI_SCALING_STRETCH;
            scd.AlphaMode   = DXGI_ALPHA_MODE_IGNORE;
            if (SUCCEEDED(IDXGIFactory2_CreateSwapChainForHwnd(dxf2, (IUnknown *)Dev, hwnd, &scd, NULL, NULL, &sc)) && sc &&
                SUCCEEDED(IDXGISwapChain1_GetBuffer(sc, 0, &IID_ID3D11Texture2D, (void **)&bb)) && bb &&
                SUCCEEDED(ID3D11Device_CreateRenderTargetView(Dev, (ID3D11Resource *)bb, NULL, &rtv)) && rtv &&
                SUCCEEDED(ID3D11DeviceContext_QueryInterface(Ctx, &IID_ID3D11DeviceContext1, (void **)&ctx1)) && ctx1) {
                const FLOAT bg[4] = { 0.125f, 0.250f, 0.750f, 1.0f };
                const FLOAT fg[4] = { 0.875f, 0.500f, 0.125f, 1.0f };
                D3D11_RECT bar = { 300, 50, 650, 500 };
                ID3D11DeviceContext_ClearRenderTargetView(Ctx, rtv, bg);
                ID3D11DeviceContext1_ClearView(ctx1, (ID3D11View *)rtv, fg, &bar, 1);
                /* Read back bb BEFORE FLIP_DISCARD Present rotates buffer 0 to the next backbuffer,
                 * then Present to exercise live HVS6 odd-width RGB10A2 scanout! */
                if (SUCCEEDED(ReadbackRgb8FromTexture(Dev, Ctx, bb, DXGI_FORMAT_R10G10B10A2_UNORM, ow, oh, act))) {
                    (void)IDXGISwapChain1_Present(sc, 1, 0);
                    maxDiff = 0;
                    for (UINT y = 0; y < oh; ++y) {
                        for (UINT x = 0; x < ow; ++x) {
                            BOOL inBar = (x >= 300u && x < 650u && y >= 50u && y < 500u);
                            int er = inBar ? 223 : 32;
                            int eg = inBar ? 128 : 64;
                            int eb = inBar ? 32  : 191;
                            const uint8_t *p = act + ((size_t)y * ow + x) * 3u;
                            int d0 = abs((int)p[0] - er);
                            int d1 = abs((int)p[1] - eg);
                            int d2 = abs((int)p[2] - eb);
                            if (d0 > maxDiff) maxDiff = d0;
                            if (d1 > maxDiff) maxDiff = d1;
                            if (d2 > maxDiff) maxDiff = d2;
                        }
                    }
                    oddOk = (maxDiff <= 2);
                }
            }
        }
        free(act);
        if (ctx1) ID3D11DeviceContext1_Release(ctx1);
        if (rtv)  ID3D11RenderTargetView_Release(rtv);
        if (bb)   ID3D11Texture2D_Release(bb);
        if (sc)   IDXGISwapChain1_Release(sc);
        if (dxf2) IDXGIFactory2_Release(dxf2);
        if (dxa)  IDXGIAdapter_Release(dxa);
        if (dxd)  IDXGIDevice_Release(dxd);
        if (hwnd) { DestroyWindow(hwnd); Sleep(120); }

        char d[128];
        sprintf(d, "997x561 R10G10B10A2 FLIP_DISCARD ReadbackMaxDiff=%d (expect <=2)", maxDiff);
        RecordResult("[W2-5] Odd-Width 997x561 R10G10B10A2 MPO Swapchain Pitch Integrity", oddOk, d);
    }

    /* [W2-6] VLC Regression: Private BIND_SRV|BIND_RT P010 Single-Detile (2 CL/frame, not 4) */
    {
        UINT w = 64u, h = 64u;
        D3D11_VIDEO_DECODER_DESC vdd = { kVc7HevcMain10Guid, w, h, DXGI_FORMAT_P010 };
        D3D11_VIDEO_DECODER_CONFIG vcfg;
        memset(&vcfg, 0, sizeof(vcfg));
        ID3D11VideoDecoder *dec = NULL;
        ID3D11Texture2D *dpbTex = NULL, *vlcQuadTex = NULL, *stg = NULL;
        ID3D11VideoDecoderOutputView *vdov = NULL;
        BOOL vlcOk = FALSE;
        ULONGLONG clDelta = 999ull, tfuDelta = 999ull;
        int maxDiff = 999;

        if (SUCCEEDED(ID3D11VideoDevice_GetVideoDecoderConfig(VDev, &vdd, 0u, &vcfg)) &&
            SUCCEEDED(ID3D11VideoDevice_CreateVideoDecoder(VDev, &vdd, &vcfg, &dec)) && dec) {
            D3D11_TEXTURE2D_DESC td;
            memset(&td, 0, sizeof(td));
            td.Width = w; td.Height = h; td.MipLevels = 1; td.ArraySize = 2;
            td.Format = DXGI_FORMAT_P010; td.SampleDesc.Count = 1; td.Usage = D3D11_USAGE_DEFAULT;
            td.BindFlags = D3D11_BIND_DECODER | D3D11_BIND_SHADER_RESOURCE;
            if (SUCCEEDED(ID3D11Device_CreateTexture2D(Dev, &td, NULL, &dpbTex)) && dpbTex) {
                D3D11_VIDEO_DECODER_OUTPUT_VIEW_DESC vdo;
                memset(&vdo, 0, sizeof(vdo));
                vdo.DecodeProfile = kVc7HevcMain10Guid;
                vdo.ViewDimension = D3D11_VDOV_DIMENSION_TEXTURE2D;
                vdo.Texture2D.ArraySlice = 1;
                if (SUCCEEDED(ID3D11VideoDevice_CreateVideoDecoderOutputView(VDev, (ID3D11Resource *)dpbTex, &vdo, &vdov)) && vdov &&
                    SUCCEEDED(ID3D11VideoContext_DecoderBeginFrame(VCtx, dec, vdov, 0, NULL))) {
                    void *pBuf = NULL; UINT bufSz = 0;
                    DXVA_PicParams_HEVC pp; memset(&pp, 0, sizeof(pp));
                    pp.PicWidthInMinCbsY = (USHORT)(w >> 3); pp.PicHeightInMinCbsY = (USHORT)(h >> 3);
                    pp.chroma_format_idc = 1; pp.bit_depth_luma_minus8 = 2; pp.bit_depth_chroma_minus8 = 2;
                    pp.log2_max_pic_order_cnt_lsb_minus4 = 4; pp.CurrPic.Index7Bits = 1;
                    pp.log2_diff_max_min_luma_coding_block_size = 3;
                    pp.log2_diff_max_min_transform_block_size = 3;
                    pp.sps_temporal_mvp_enabled_flag = 1;
                    pp.pps_loop_filter_across_slices_enabled_flag = 1;
                    pp.pps_deblocking_filter_disabled_flag = 1;
                    pp.IrapPicFlag = 1; pp.IdrPicFlag = 1; pp.IntraPicFlag = 1;
                    for (int i = 0; i < 15; i++) pp.RefPicList[i].bPicEntry = 0xFF;
                    for (int i = 0; i < 8; i++) { pp.RefPicSetStCurrBefore[i] = 0xFF; pp.RefPicSetStCurrAfter[i] = 0xFF; pp.RefPicSetLtCurr[i] = 0xFF; }
                    if (SUCCEEDED(ID3D11VideoContext_GetDecoderBuffer(VCtx, dec, D3D11_VIDEO_DECODER_BUFFER_PICTURE_PARAMETERS, &bufSz, &pBuf))) {
                        memcpy(pBuf, &pp, sizeof(pp));
                        ID3D11VideoContext_ReleaseDecoderBuffer(VCtx, dec, D3D11_VIDEO_DECODER_BUFFER_PICTURE_PARAMETERS);
                    }
                    UINT bsLen = 3u + VC7_INTRA_10BIT_NAL_LEN;
                    if (SUCCEEDED(ID3D11VideoContext_GetDecoderBuffer(VCtx, dec, D3D11_VIDEO_DECODER_BUFFER_BITSTREAM, &bufSz, &pBuf))) {
                        uint8_t *dst = (uint8_t *)pBuf; dst[0] = 0; dst[1] = 0; dst[2] = 1;
                        memcpy(dst + 3, g_HevcIntraNal_10bit, VC7_INTRA_10BIT_NAL_LEN);
                        ID3D11VideoContext_ReleaseDecoderBuffer(VCtx, dec, D3D11_VIDEO_DECODER_BUFFER_BITSTREAM);
                    }
                    DXVA_Slice_HEVC_Short scs = { 0, bsLen, 0 };
                    if (SUCCEEDED(ID3D11VideoContext_GetDecoderBuffer(VCtx, dec, D3D11_VIDEO_DECODER_BUFFER_SLICE_CONTROL, &bufSz, &pBuf))) {
                        memcpy(pBuf, &scs, sizeof(scs));
                        ID3D11VideoContext_ReleaseDecoderBuffer(VCtx, dec, D3D11_VIDEO_DECODER_BUFFER_SLICE_CONTROL);
                    }
                    D3D11_VIDEO_DECODER_BUFFER_DESC bds[3] = {
                        { D3D11_VIDEO_DECODER_BUFFER_PICTURE_PARAMETERS, 0, 0, sizeof(pp),  0, 0, 0, 0, {0} },
                        { D3D11_VIDEO_DECODER_BUFFER_BITSTREAM,          0, 0, bsLen,       0, 0, 0, 0, {0} },
                        { D3D11_VIDEO_DECODER_BUFFER_SLICE_CONTROL,      0, 0, sizeof(scs), 0, 0, 0, 0, {0} }
                    };
                    (void)ID3D11VideoContext_SubmitDecoderBuffers(VCtx, dec, 3, bds);
                    (void)ID3D11VideoContext_DecoderEndFrame(VCtx, dec);
                }

                D3D11_TEXTURE2D_DESC qtd = td;
                qtd.ArraySize = 1;
                qtd.BindFlags = D3D11_BIND_SHADER_RESOURCE | D3D11_BIND_RENDER_TARGET;
                qtd.MiscFlags = 0;
                if (SUCCEEDED(ID3D11Device_CreateTexture2D(Dev, &qtd, NULL, &vlcQuadTex)) && vlcQuadTex) {
                    /* Warm up 1 copy + event fence so shader upload, ShadowUifBo alloc, and DWM settle */
                    D3D11_QUERY_DESC qd = { D3D11_QUERY_EVENT, 0u };
                    ID3D11Query *evQ = NULL;
                    (void)ID3D11Device_CreateQuery(Dev, &qd, &evQ);
                    ID3D11DeviceContext_CopySubresourceRegion(
                        Ctx, (ID3D11Resource *)vlcQuadTex, 0, 0, 0, 0, (ID3D11Resource *)dpbTex, 1, NULL);
                    if (evQ) {
                        ID3D11DeviceContext_End(Ctx, (ID3D11Asynchronous *)evQ);
                        ID3D11DeviceContext_Flush(Ctx);
                        BOOL done = FALSE;
                        for (int wt = 0; wt < 200 && ID3D11DeviceContext_GetData(Ctx, (ID3D11Asynchronous *)evQ, &done, sizeof(done), 0) == S_FALSE; ++wt) {
                            Sleep(2);
                        }
                    } else {
                        ID3D11DeviceContext_Flush(Ctx);
                        Sleep(30);
                    }

                    VC7_WDDM2_ESCAPE_PACKET w0, w1;
                    (void)QueryWddm2TelemetrySnap(AdapterLuid, &w0);
                    for (int f = 0; f < 10; ++f) {
                        ID3D11DeviceContext_CopySubresourceRegion(
                            Ctx, (ID3D11Resource *)vlcQuadTex, 0, 0, 0, 0, (ID3D11Resource *)dpbTex, 1, NULL);
                    }
                    if (evQ) {
                        ID3D11DeviceContext_End(Ctx, (ID3D11Asynchronous *)evQ);
                        ID3D11DeviceContext_Flush(Ctx);
                        BOOL done = FALSE;
                        for (int wt = 0; wt < 200 && ID3D11DeviceContext_GetData(Ctx, (ID3D11Asynchronous *)evQ, &done, sizeof(done), 0) == S_FALSE; ++wt) {
                            Sleep(2);
                        }
                        ID3D11Query_Release(evQ);
                    } else {
                        ID3D11DeviceContext_Flush(Ctx);
                        Sleep(40);
                    }
                    (void)QueryWddm2TelemetrySnap(AdapterLuid, &w1);
                    clDelta  = w1.Node0ClJobs  - w0.Node0ClJobs;  /* 10 * 2 = 20 (was 40 before fix!) */
                    tfuDelta = w1.Node0TfuJobs - w0.Node0TfuJobs; /* 0 wasted 25 MB TFU copies! */

                    /* Verify deferred ShadowUifBo -> Linear Bo sync on CopyResource -> STAGING */
                    D3D11_TEXTURE2D_DESC std2 = qtd;
                    std2.Usage = D3D11_USAGE_STAGING; std2.BindFlags = 0; std2.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
                    if (SUCCEEDED(ID3D11Device_CreateTexture2D(Dev, &std2, NULL, &stg)) && stg) {
                        ID3D11DeviceContext_CopyResource(Ctx, (ID3D11Resource *)stg, (ID3D11Resource *)vlcQuadTex);
                        D3D11_MAPPED_SUBRESOURCE mr;
                        if (SUCCEEDED(ID3D11DeviceContext_Map(Ctx, (ID3D11Resource *)stg, 0, D3D11_MAP_READ, 0, &mr))) {
                            maxDiff = 0;
                            const uint8_t *base = (const uint8_t *)mr.pData;
                            for (UINT y = 0; y < h; ++y) {
                                for (UINT x = 0; x < w; ++x) {
                                    int got = (int)(((const uint16_t *)(base + y * mr.RowPitch))[x] >> 6);
                                    int exp = (int)g_HevcIntraRefYuv_10bit[y * w + x];
                                    int df  = abs(got - exp);
                                    if (df > maxDiff) maxDiff = df;
                                }
                            }
                            ID3D11DeviceContext_Unmap(Ctx, (ID3D11Resource *)stg, 0);
                            vlcOk = (clDelta >= 18ull && clDelta <= 24ull && tfuDelta <= 2ull && maxDiff == 0);
                        }
                    }
                }
            }
        }
        if (stg)        ID3D11Texture2D_Release(stg);
        if (vlcQuadTex) ID3D11Texture2D_Release(vlcQuadTex);
        if (vdov)       ID3D11VideoDecoderOutputView_Release(vdov);
        if (dpbTex)     ID3D11Texture2D_Release(dpbTex);
        if (dec)        ID3D11VideoDecoder_Release(dec);

        char d[160];
        sprintf(d, "10Frames Node0ClDelta=%llu TfuDelta=%llu (expect ~20 CL, 0 TFU) ReadbackMaxDiff=%d",
                (unsigned long long)clDelta, (unsigned long long)tfuDelta, maxDiff);
        RecordResult("[W2-6] VLC Private BIND_SRV|BIND_RT P030 Single-Detile + Deferred Sync", vlcOk, d);
    }
}

typedef struct _VC7_W3_VERT {
    float x, y, z;
    float r, g, b, a;
} VC7_W3_VERT;

static void RunWave3MpoPoolTest(LUID AdapterLuid, ID3D11Device *Dev11, ID3D11DeviceContext *Ctx11)
{
    DWORD sessId = 0xFFFFFFFFu;
    (void)ProcessIdToSessionId(GetCurrentProcessId(), &sessId);
    if (sessId == 0u) {
        char exePath[MAX_PATH];
        if (GetModuleFileNameA(NULL, exePath, MAX_PATH) > 0u) {
            char psCmd[1024];
            FILE *fp = NULL;
            DeleteFileA("C:\\Windows\\Temp\\vc7_w3_mpo.rc");
            DeleteFileA("C:\\Windows\\Temp\\vc7_w3_mpo.log");
            fp = fopen("C:\\Windows\\Temp\\vc7_w3_mpo.cmd", "wb");
            if (fp != NULL) {
                fprintf(fp, "@echo off\r\n\"%s\" test-wave3-mpo > C:\\Windows\\Temp\\vc7_w3_mpo.log 2>&1\r\necho %%ERRORLEVEL%% > C:\\Windows\\Temp\\vc7_w3_mpo.rc\r\n", exePath);
                fclose(fp);
                sprintf(psCmd,
                        "powershell.exe -NoProfile -NonInteractive -Command \""
                        "$u = (Get-CimInstance Win32_ComputerSystem).UserName; if (-not $u) { $u = 'piuser' }; "
                        "$a = New-ScheduledTaskAction -Execute 'cmd.exe' -Argument '/c C:\\Windows\\Temp\\vc7_w3_mpo.cmd'; "
                        "$p = New-ScheduledTaskPrincipal -UserId $u -LogonType Interactive -RunLevel Highest; "
                        "Register-ScheduledTask -TaskName 'Vc7Wave3MpoRelay' -Action $a -Principal $p -Force | Out-Null; "
                        "Start-ScheduledTask -TaskName 'Vc7Wave3MpoRelay'; "
                        "for ($i=0; $i -lt 80; $i++) { if (Test-Path 'C:\\Windows\\Temp\\vc7_w3_mpo.rc') { break }; Start-Sleep -Milliseconds 250 }; "
                        "Unregister-ScheduledTask -TaskName 'Vc7Wave3MpoRelay' -Confirm:$false -ErrorAction SilentlyContinue\"");
                (void)system(psCmd);
                fp = fopen("C:\\Windows\\Temp\\vc7_w3_mpo.rc", "rb");
                if (fp != NULL) {
                    int rcRelay = 1;
                    BOOL gotRc = (fscanf(fp, "%d", &rcRelay) == 1);
                    fclose(fp);
                    if (gotRc) {
                        char detailRelay[240];
                        snprintf(detailRelay, sizeof(detailRelay), "relayed->Session1 %s (rc=%d)",
                                 (rcRelay == 0) ? "PASS" : "FAIL", rcRelay);
                        fp = fopen("C:\\Windows\\Temp\\vc7_w3_mpo.log", "rb");
                        if (fp != NULL) {
                            char line[256];
                            while (fgets(line, sizeof(line), fp) != NULL) {
                                char *p = strstr(line, "AllocMB=");
                                if (p != NULL) {
                                    size_t L = strlen(p);
                                    while (L > 0 && (p[L - 1] == '\r' || p[L - 1] == '\n')) p[--L] = '\0';
                                    snprintf(detailRelay, sizeof(detailRelay), "Session0->1 %s", p);
                                    break;
                                }
                            }
                            fclose(fp);
                        }
                        RecordResult("[W3-3] BD-09 >340MB 4K P010 Eviction + TFU Paging + MPO3",
                                     rcRelay == 0, detailRelay);
                        return;
                    }
                }
            }
        }
    }

    /* Running in Interactive Console Session:
     * Allocate 6 x 4K P010 SharedImage textures (~152 MB) + 4 x 4K P010 BufferCount=2
     * FLIP_DISCARD DComp swapchains (~203 MB) = ~355 MB > 256 MB Segment 1! */
    ID3D11Texture2D *bgShared[6] = { NULL, NULL, NULL, NULL, NULL, NULL };
    IDXGIResource   *bgDxgi[6]   = { NULL, NULL, NULL, NULL, NULL, NULL };
    HANDLE           hSurf[4]    = { NULL, NULL, NULL, NULL };
    IDXGISwapChain1 *sc4k[4]     = { NULL, NULL, NULL, NULL };
    IDXGIDevice     *dxDev       = NULL;
    IDXGIDevice2    *dxDev2      = NULL;
    IDXGIDevice4    *dxDev4      = NULL;
    IDXGIAdapter    *dxAdp       = NULL;
    IDXGIFactory2   *fac2        = NULL;
    IDXGIFactoryMedia *facMedia  = NULL;
    HMODULE          hDcomp      = LoadLibraryW(L"dcomp.dll");
    PFN_DCompCreateSurfaceHandle pfnSurf = hDcomp
        ? (PFN_DCompCreateSurfaceHandle)(void *)GetProcAddress(hDcomp, "DCompositionCreateSurfaceHandle")
        : NULL;
    PFN_DCompositionCreateDevice pfnDc = hDcomp
        ? (PFN_DCompositionCreateDevice)(void *)GetProcAddress(hDcomp, "DCompositionCreateDevice")
        : NULL;

    UINT sharedCreated = 0u, scCreated = 0u;
    BOOL offerOk = FALSE, reclaimOk = FALSE, dcompOk = FALSE;
    ULONGLONG pagDelta = 0ull, tfuDelta = 0ull, mmuDelta = 99ull;
    VC7_MPO_ESCAPE_PACKET mp;
    memset(&mp, 0, sizeof(mp));

    if (SUCCEEDED(ID3D11Device_QueryInterface(Dev11, &IID_IDXGIDevice, (void **)&dxDev)) &&
        SUCCEEDED(ID3D11Device_QueryInterface(Dev11, &IID_IDXGIDevice2, (void **)&dxDev2)) &&
        SUCCEEDED(IDXGIDevice_GetAdapter(dxDev, &dxAdp)) &&
        SUCCEEDED(IDXGIAdapter_GetParent(dxAdp, &IID_IDXGIFactory2, (void **)&fac2))) {
        (void)ID3D11Device_QueryInterface(Dev11, &IID_IDXGIDevice4, (void **)&dxDev4);
        if (FAILED(IDXGIFactory2_QueryInterface(fac2, &IID_IDXGIFactoryMedia, (void **)&facMedia))) {
            (void)CreateDXGIFactory1(&IID_IDXGIFactoryMedia, (void **)&facMedia);
        }
    }

    D3D11_TEXTURE2D_DESC td4k;
    memset(&td4k, 0, sizeof(td4k));
    td4k.Width            = 3840u;
    td4k.Height           = 2160u;
    td4k.MipLevels        = 1u;
    td4k.ArraySize        = 1u;
    td4k.Format           = DXGI_FORMAT_P010;
    td4k.SampleDesc.Count = 1u;
    td4k.Usage            = D3D11_USAGE_DEFAULT;
    td4k.BindFlags        = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;
    td4k.MiscFlags        = D3D11_RESOURCE_MISC_SHARED | D3D11_RESOURCE_MISC_SHARED_NTHANDLE;

    for (UINT i = 0u; i < 6u; ++i) {
        if (SUCCEEDED(ID3D11Device_CreateTexture2D(Dev11, &td4k, NULL, &bgShared[i])) && bgShared[i]) {
            (void)ID3D11Texture2D_QueryInterface(bgShared[i], &IID_IDXGIResource, (void **)&bgDxgi[i]);
            sharedCreated++;
        }
    }

    if (facMedia && pfnSurf) {
        DXGI_SWAP_CHAIN_DESC1 scd;
        memset(&scd, 0, sizeof(scd));
        scd.Width            = 3840u;
        scd.Height           = 2160u;
        scd.Format           = DXGI_FORMAT_P010;
        scd.SampleDesc.Count = 1u;
        scd.BufferUsage      = DXGI_USAGE_RENDER_TARGET_OUTPUT;
        scd.BufferCount      = 2u;
        scd.SwapEffect       = DXGI_SWAP_EFFECT_FLIP_SEQUENTIAL;
        scd.Scaling          = DXGI_SCALING_STRETCH;
        scd.AlphaMode        = DXGI_ALPHA_MODE_IGNORE;
        scd.Flags            = DXGI_SWAP_CHAIN_FLAG_YUV_VIDEO;

        for (UINT s = 0u; s < 4u; ++s) {
            scd.Flags = DXGI_SWAP_CHAIN_FLAG_YUV_VIDEO;
            if (SUCCEEDED(pfnSurf(0x0003u, NULL, &hSurf[s])) && hSurf[s]) {
                HRESULT hSc = IDXGIFactoryMedia_CreateSwapChainForCompositionSurfaceHandle(
                    facMedia, (IUnknown *)Dev11, hSurf[s], &scd, NULL, &sc4k[s]);
                if (FAILED(hSc)) {
                    CloseHandle(hSurf[s]);
                    hSurf[s] = NULL;
                    if (SUCCEEDED(pfnSurf(0x0003u, NULL, &hSurf[s])) && hSurf[s]) {
                        scd.Flags = 0u;
                        hSc = IDXGIFactoryMedia_CreateSwapChainForCompositionSurfaceHandle(
                            facMedia, (IUnknown *)Dev11, hSurf[s], &scd, NULL, &sc4k[s]);
                    }
                }
                if (SUCCEEDED(hSc) && sc4k[s]) {
                    /* Initialize planar Y/UV RTV on backbuffer 0 (exercises Segment-2 spillover writes too!) */
                    ID3D11Texture2D *bb = NULL;
                    if (SUCCEEDED(IDXGISwapChain1_GetBuffer(sc4k[s], 0, &IID_ID3D11Texture2D, (void **)&bb)) && bb) {
                        D3D11_RENDER_TARGET_VIEW_DESC yd, uvd;
                        memset(&yd, 0, sizeof(yd));
                        yd.Format = DXGI_FORMAT_R16_UNORM;
                        yd.ViewDimension = D3D11_RTV_DIMENSION_TEXTURE2D;
                        uvd = yd;
                        uvd.Format = DXGI_FORMAT_R16G16_UNORM;
                        ID3D11RenderTargetView *yRtv = NULL, *uvRtv = NULL;
                        if (SUCCEEDED(ID3D11Device_CreateRenderTargetView(Dev11, (ID3D11Resource *)bb, &yd, &yRtv)) &&
                            SUCCEEDED(ID3D11Device_CreateRenderTargetView(Dev11, (ID3D11Resource *)bb, &uvd, &uvRtv))) {
                            float yc[4]  = { 0.45f, 0.0f, 0.0f, 1.0f };
                            float uvc[4] = { 0.35f, 0.60f, 0.0f, 1.0f };
                            ID3D11DeviceContext_ClearRenderTargetView(Ctx11, yRtv, yc);
                            ID3D11DeviceContext_ClearRenderTargetView(Ctx11, uvRtv, uvc);
                        }
                        if (uvRtv) ID3D11RenderTargetView_Release(uvRtv);
                        if (yRtv)  ID3D11RenderTargetView_Release(yRtv);
                        ID3D11Texture2D_Release(bb);
                    }
                    scCreated++;
                }
            }
        }
    }
    ID3D11DeviceContext_Flush(Ctx11);
    Sleep(20);

    /* Reset KMD telemetry BEFORE demoting background pool & promoting foreground SwapChain 3
     * (whose backbuffers spilled into Segment 2 once Segment 1's 256 MB filled!) */
    {
        VC7_ESCAPE_PACKET rst;
        memset(&rst, 0, sizeof(rst));
        rst.Magic = VC7_ESCAPE_MAGIC; rst.Version = VC7_ESCAPE_VERSION; rst.Op = Vc7EscapeResetCounters;
        LONG st = 0;
        (void)RunVc7Escape(AdapterLuid, &rst, sizeof(rst), &st);
    }
    VC7_WDDM2_ESCAPE_PACKET w0, w1;
    memset(&w0, 0, sizeof(w0));
    memset(&w1, 0, sizeof(w1));
    (void)QueryWddm2TelemetrySnap(AdapterLuid, &w0);

    /* Demote background 4K P010 SharedImage textures & background swapchains 0..1 to LOW priority,
     * OfferResources1 2 of the 6 background SharedImage textures (~50.8 MB), and leave the remaining
     * ~152 MB of LOW-priority Segment-1 allocations live so promoting sc4k[2..3] (~101.6 MB) forces
     * BOTH discard of offered surfaces AND live VidMm DXGK_OPERATION_VIRTUAL_TRANSFER eviction! */
    for (UINT i = 0u; i < sharedCreated; ++i) {
        if (bgDxgi[i]) {
            (void)IDXGIResource_SetEvictionPriority(bgDxgi[i], DXGI_RESOURCE_PRIORITY_LOW);
        }
    }
    for (UINT s = 0u; s < 2u && s < scCreated; ++s) {
        for (UINT bi = 0u; bi < 2u; ++bi) {
            ID3D11Texture2D *bb = NULL;
            if (sc4k[s] && SUCCEEDED(IDXGISwapChain1_GetBuffer(sc4k[s], bi, &IID_ID3D11Texture2D, (void **)&bb)) && bb) {
                IDXGIResource *bbRes = NULL;
                if (SUCCEEDED(ID3D11Texture2D_QueryInterface(bb, &IID_IDXGIResource, (void **)&bbRes)) && bbRes) {
                    (void)IDXGIResource_SetEvictionPriority(bbRes, DXGI_RESOURCE_PRIORITY_LOW);
                    IDXGIResource_Release(bbRes);
                }
                ID3D11Texture2D_Release(bb);
            }
        }
    }
    if (sharedCreated == 6u) {
        if (dxDev4) {
            offerOk = SUCCEEDED(IDXGIDevice4_OfferResources1(
                dxDev4, 2u, bgDxgi, DXGI_OFFER_RESOURCE_PRIORITY_NORMAL, 0u));
        } else if (dxDev2) {
            offerOk = SUCCEEDED(IDXGIDevice2_OfferResources(
                dxDev2, 2u, bgDxgi, DXGI_OFFER_RESOURCE_PRIORITY_NORMAL));
        }
    }

    if (scCreated == 4u && pfnDc && dxDev && hSurf[3]) {
        /* Present both backbuffers of sc4k[2] and foreground sc4k[3] (~101.6 MB > 50.8 MB offered)
         * BEFORE binding hSurf[3] to DComp (matching Chromium SwapChainPresenter::PresentToSwapChain)
         * so BoostAndEnsureMpoResidency evicts live LOW-priority Segment-1 surfaces and promotes
         * sc4k[2..3] from Segment 2 -> Segment 1 via hardware TFU Vc7CmdPagingCopy while this
         * process holds the sole residency reference. */
        for (UINT ps = 2u; ps < 4u; ++ps) {
            IDXGISwapChain3 *sc3Init = NULL;
            if (SUCCEEDED(IDXGISwapChain1_QueryInterface(sc4k[ps], &IID_IDXGISwapChain3, (void **)&sc3Init)) && sc3Init) {
                (void)IDXGISwapChain3_SetColorSpace1(sc3Init, DXGI_COLOR_SPACE_YCBCR_STUDIO_G22_LEFT_P2020);
                IDXGISwapChain3_Release(sc3Init);
            }
            for (int initF = 0; initF < 2; ++initF) {
                ID3D11Texture2D *bb = NULL;
                if (SUCCEEDED(IDXGISwapChain1_GetBuffer(sc4k[ps], 0, &IID_ID3D11Texture2D, (void **)&bb)) && bb) {
                    D3D11_RENDER_TARGET_VIEW_DESC yd, uvd;
                    memset(&yd, 0, sizeof(yd));
                    yd.Format = DXGI_FORMAT_R16_UNORM;
                    yd.ViewDimension = D3D11_RTV_DIMENSION_TEXTURE2D;
                    uvd = yd;
                    uvd.Format = DXGI_FORMAT_R16G16_UNORM;
                    ID3D11RenderTargetView *yRtv = NULL, *uvRtv = NULL;
                    if (SUCCEEDED(ID3D11Device_CreateRenderTargetView(Dev11, (ID3D11Resource *)bb, &yd, &yRtv)) &&
                        SUCCEEDED(ID3D11Device_CreateRenderTargetView(Dev11, (ID3D11Resource *)bb, &uvd, &uvRtv))) {
                        float yc[4]  = { 0.42f, 0.0f, 0.0f, 1.0f };
                        float uvc[4] = { 0.35f, 0.60f, 0.0f, 1.0f };
                        ID3D11DeviceContext_ClearRenderTargetView(Ctx11, yRtv, yc);
                        ID3D11DeviceContext_ClearRenderTargetView(Ctx11, uvRtv, uvc);
                    }
                    if (uvRtv) ID3D11RenderTargetView_Release(uvRtv);
                    if (yRtv)  ID3D11RenderTargetView_Release(yRtv);
                    ID3D11Texture2D_Release(bb);
                }
                (void)IDXGISwapChain1_Present(sc4k[ps], 0u, 0u);
            }
        }

        WNDCLASSW wcW3;
        memset(&wcW3, 0, sizeof(wcW3));
        wcW3.lpfnWndProc   = DefWindowProcW;
        wcW3.hInstance     = GetModuleHandleW(NULL);
        wcW3.lpszClassName = L"Vc7Wave3MpoWnd";
        (void)RegisterClassW(&wcW3);
        HWND hwnd = CreateWindowExW(
            WS_EX_TOPMOST | 0x00200000L /* WS_EX_NOREDIRECTIONBITMAP */, L"Vc7Wave3MpoWnd", L"Vc7Wave3Mpo",
            WS_POPUP | WS_VISIBLE, 80, 60, 960, 540,
            NULL, NULL, wcW3.hInstance, NULL);
        if (hwnd) {
            HMODULE hDwm = LoadLibraryW(L"dwmapi.dll");
            if (hDwm) {
                typedef HRESULT (WINAPI *PFN_DwmSetWindowAttribute)(HWND, DWORD, LPCVOID, DWORD);
                PFN_DwmSetWindowAttribute pfnDwmSetAttr =
                    (PFN_DwmSetWindowAttribute)(void *)GetProcAddress(hDwm, "DwmSetWindowAttribute");
                if (pfnDwmSetAttr) {
                    DWORD cornerPref = 1u; /* DWMWCP_DONOTROUND */
                    (void)pfnDwmSetAttr(hwnd, 33u /* DWMWA_WINDOW_CORNER_PREFERENCE */, &cornerPref, sizeof(cornerPref));
                }
                FreeLibrary(hDwm);
            }
            ShowWindow(hwnd, SW_SHOWNORMAL);
            ShowWindow(hwnd, SW_SHOW);
            BringWindowToTop(hwnd);
            SetForegroundWindow(hwnd);
            UpdateWindow(hwnd);
            int scrW = GetSystemMetrics(SM_CXSCREEN);
            int scrH = GetSystemMetrics(SM_CYSCREEN);
            if (scrW > 1 && scrH > 1) {
                SetCursorPos(scrW - 1, scrH - 1);
            }
        }
        VC7_DCompDevice *dcDev = NULL;
        VC7_DCompTarget *dcTarget = NULL;
        VC7_DCompVisual *dcVis = NULL;
        IUnknown *dcSurf = NULL;
        if (hwnd && SUCCEEDED(pfnDc(dxDev, &kIidDCompDevice, (void **)&dcDev)) && dcDev &&
            SUCCEEDED(dcDev->lpVtbl->CreateTargetForHwnd(dcDev, hwnd, TRUE, &dcTarget)) && dcTarget &&
            SUCCEEDED(dcDev->lpVtbl->CreateVisual(dcDev, &dcVis)) && dcVis &&
            SUCCEEDED(dcDev->lpVtbl->CreateSurfaceFromHandle(dcDev, hSurf[3], &dcSurf)) && dcSurf) {
            VC7_D2D_MATRIX_3X2_F scaleMat = { 960.0f / 3840.0f, 0.0f, 0.0f, 540.0f / 2160.0f, 0.0f, 0.0f };
            (void)dcVis->lpVtbl->SetTransformMat(dcVis, &scaleMat);
            (void)dcVis->lpVtbl->SetContent(dcVis, dcSurf);
            (void)dcTarget->lpVtbl->SetRoot(dcTarget, dcVis);
            if (SUCCEEDED(dcDev->lpVtbl->Commit(dcDev))) {
                dcompOk = TRUE;
            }
        }
        for (int f = 0; f < 120 && dcompOk; ++f) {
            MSG msg;
            while (PeekMessageW(&msg, NULL, 0u, 0u, PM_REMOVE)) {
                TranslateMessage(&msg);
                DispatchMessageW(&msg);
            }
            ID3D11Texture2D *bb = NULL;
            if (SUCCEEDED(IDXGISwapChain1_GetBuffer(sc4k[3], 0, &IID_ID3D11Texture2D, (void **)&bb)) && bb) {
                D3D11_RENDER_TARGET_VIEW_DESC yd;
                memset(&yd, 0, sizeof(yd));
                yd.Format = DXGI_FORMAT_R16_UNORM;
                yd.ViewDimension = D3D11_RTV_DIMENSION_TEXTURE2D;
                ID3D11RenderTargetView *yRtv = NULL;
                if (SUCCEEDED(ID3D11Device_CreateRenderTargetView(Dev11, (ID3D11Resource *)bb, &yd, &yRtv)) && yRtv) {
                    float yc[4] = { 0.40f + 0.002f * (float)(f & 31), 0.0f, 0.0f, 1.0f };
                    ID3D11DeviceContext_ClearRenderTargetView(Ctx11, yRtv, yc);
                    ID3D11RenderTargetView_Release(yRtv);
                }
                ID3D11Texture2D_Release(bb);
            }
            if (FAILED(IDXGISwapChain1_Present(sc4k[3], 1u, 0u))) {
                break;
            }
        }
        Sleep(30);
        if (dcSurf)   IUnknown_Release(dcSurf);
        if (dcVis)    dcVis->lpVtbl->Release(dcVis);
        if (dcTarget) dcTarget->lpVtbl->Release(dcTarget);
        if (dcDev)    dcDev->lpVtbl->Release(dcDev);
        if (hwnd)     DestroyWindow(hwnd);
    }

    (void)QueryWddm2TelemetrySnap(AdapterLuid, &w1);
    pagDelta = w1.Node0PagingOps - w0.Node0PagingOps;
    tfuDelta = w1.Node0TfuJobs   - w0.Node0TfuJobs;
    mmuDelta = w1.MmuFaultCount  - w0.MmuFaultCount;

    {
        LONG st = 0;
        mp.Base.Magic   = VC7_ESCAPE_MAGIC;
        mp.Base.Version = VC7_ESCAPE_VERSION;
        mp.Base.Op      = Vc7EscapeMpoDiag;
        mp.SubOp        = Vc7MpoEscQueryTelemetry;
        (void)RunVc7Escape(AdapterLuid, &mp, sizeof(mp), &st);
    }

    /* Reclaim the 2 offered background 4K P010 SharedImage textures (test ReclaimResources1 if available) */
    if (offerOk && sharedCreated == 6u) {
        if (dxDev4) {
            DXGI_RECLAIM_RESOURCE_RESULTS resArr[2];
            memset(resArr, 0, sizeof(resArr));
            reclaimOk = SUCCEEDED(IDXGIDevice4_ReclaimResources1(dxDev4, 2u, bgDxgi, resArr));
        } else if (dxDev2) {
            BOOL discArr[2] = { 0 };
            reclaimOk = SUCCEEDED(IDXGIDevice2_ReclaimResources(dxDev2, 2u, bgDxgi, discArr));
        }
    }

    for (UINT s = 0u; s < 4u; ++s) {
        if (sc4k[s])  IDXGISwapChain1_Release(sc4k[s]);
        if (hSurf[s]) CloseHandle(hSurf[s]);
    }
    for (UINT i = 0u; i < 6u; ++i) {
        if (bgDxgi[i])   IDXGIResource_Release(bgDxgi[i]);
        if (bgShared[i]) ID3D11Texture2D_Release(bgShared[i]);
    }
    if (facMedia) IDXGIFactoryMedia_Release(facMedia);
    if (fac2)     IDXGIFactory2_Release(fac2);
    if (dxAdp)    IDXGIAdapter_Release(dxAdp);
    if (dxDev4)   IDXGIDevice4_Release(dxDev4);
    if (dxDev2)   IDXGIDevice2_Release(dxDev2);
    if (dxDev)    IDXGIDevice_Release(dxDev);
    if (hDcomp)   FreeLibrary(hDcomp);

    double totalMB = (double)(sharedCreated + scCreated * 2u) * 25.4;
    BOOL pass = (sharedCreated == 6u && scCreated == 4u &&
                 offerOk && reclaimOk && dcompOk &&
                 pagDelta > 0ull && tfuDelta > 0ull &&
                 mp.MpoFlips > 0u && mp.HvsMpoPeakPlanes >= 2u &&
                 mp.BadCob == 0u && mp.BadLbm == 0u && mp.BadUpm == 0u &&
                 mp.BadAxi == 0u && mp.HandleError == 0u &&
                 CheckSteadyIsrGate(&mp.Base) && mp.Base.MaxDpcTimeUs <= 80u &&
                 mmuDelta == 0ull);
    char d[256];
    snprintf(d, sizeof(d),
             "AllocMB=%.1f (%u+%ux2) Offer=%d Reclaim=%d Paging=%llu TFU=%llu MpoFlips=%u Planes=%u BAD=(%u,%u,%u,%u) DPC=%uus MMU=%llu",
             totalMB, sharedCreated, scCreated, (int)offerOk, (int)reclaimOk,
             (unsigned long long)pagDelta, (unsigned long long)tfuDelta,
             mp.MpoFlips, mp.HvsMpoPeakPlanes,
             mp.BadCob, mp.BadLbm, mp.BadUpm, mp.BadAxi,
             mp.Base.MaxDpcTimeUs, (unsigned long long)mmuDelta);
    RecordResult("[W3-3] BD-09 >340MB 4K P010 Eviction + TFU Paging + MPO3", pass, d);
}

static void RunWave3Suite(LUID AdapterLuid, BOOL MpoOnly)
{
    (void)EnableLoadDriverPrivilege();

    /* Create a dedicated D3D_FEATURE_LEVEL_11_0 device for SM 5.0 UAVs & Wave 3 gates */
    IDXGIFactory1 *fac = NULL;
    IDXGIAdapter1 *adp = NULL;
    if (SUCCEEDED(CreateDXGIFactory1(&IID_IDXGIFactory1, (void **)&fac))) {
        for (UINT i = 0u; ; ++i) {
            IDXGIAdapter1 *c = NULL;
            if (IDXGIFactory1_EnumAdapters1(fac, i, &c) == DXGI_ERROR_NOT_FOUND) break;
            DXGI_ADAPTER_DESC1 desc;
            IDXGIAdapter1_GetDesc1(c, &desc);
            if (desc.AdapterLuid.LowPart == AdapterLuid.LowPart &&
                desc.AdapterLuid.HighPart == AdapterLuid.HighPart) {
                adp = c;
                break;
            }
            IDXGIAdapter1_Release(c);
        }
        IDXGIFactory1_Release(fac);
    }
    D3D_FEATURE_LEVEL flReq = D3D_FEATURE_LEVEL_11_0, flGot = D3D_FEATURE_LEVEL_10_0;
    ID3D11Device *dev11 = NULL;
    ID3D11DeviceContext *ctx11 = NULL;
    HRESULT hr11 = D3D11CreateDevice(
        (IDXGIAdapter *)adp, adp ? D3D_DRIVER_TYPE_UNKNOWN : D3D_DRIVER_TYPE_HARDWARE,
        NULL, D3D11_CREATE_DEVICE_VIDEO_SUPPORT | D3D11_CREATE_DEVICE_BGRA_SUPPORT,
        &flReq, 1u, D3D11_SDK_VERSION, &dev11, &flGot, &ctx11);
    if (adp) IDXGIAdapter1_Release(adp);
    if (FAILED(hr11) || !dev11 || !ctx11 || flGot < D3D_FEATURE_LEVEL_11_0) {
        RecordResult("Wave 3 D3D11 FL 11_0 Device", FALSE, "Failed to create FL 11_0 device");
        if (ctx11) ID3D11DeviceContext_Release(ctx11);
        if (dev11) ID3D11Device_Release(dev11);
        return;
    }

    if (MpoOnly) {
        RunWave3MpoPoolTest(AdapterLuid, dev11, ctx11);
        ID3D11DeviceContext_Release(ctx11);
        ID3D11Device_Release(dev11);
        return;
    }

    /* [W3-1] BD-07: 1080p 400-Path Dynamic SVG Stencil-Then-Cover Benchmark (>=30 fps, <=2 CL/frame) */
    {
        const UINT kPaths  = 400u;
        const UINT kFrames = 30u;
        D3D11_TEXTURE2D_DESC rtd, dsd;
        memset(&rtd, 0, sizeof(rtd));
        rtd.Width = 1920u; rtd.Height = 1080u; rtd.MipLevels = 1u; rtd.ArraySize = 1u;
        rtd.Format = DXGI_FORMAT_B8G8R8A8_UNORM; rtd.SampleDesc.Count = 1u;
        rtd.Usage = D3D11_USAGE_DEFAULT; rtd.BindFlags = D3D11_BIND_RENDER_TARGET;
        dsd = rtd;
        dsd.Format = DXGI_FORMAT_D24_UNORM_S8_UINT;
        dsd.BindFlags = D3D11_BIND_DEPTH_STENCIL;

        ID3D11Texture2D *rt = NULL, *ds = NULL, *stg = NULL;
        ID3D11RenderTargetView *rtv = NULL;
        ID3D11DepthStencilView *dsv = NULL;
        ID3D11DepthStencilState *dssMask = NULL, *dssCover = NULL;
        ID3D11BlendState *bsNoColor = NULL;
        ID3D11RasterizerState *rsScissor = NULL;
        ID3D11VertexShader *vs = NULL;
        ID3D11PixelShader  *ps = NULL;
        ID3D11InputLayout  *il = NULL;
        ID3D11Buffer       *vb = NULL;
        ID3D11Query        *evQ = NULL;

        D3D11_DEPTH_STENCIL_DESC md;
        memset(&md, 0, sizeof(md));
        md.StencilEnable                = TRUE;
        md.StencilReadMask              = 0xFFu;
        md.StencilWriteMask             = 0xFFu;
        md.FrontFace.StencilFailOp      = D3D11_STENCIL_OP_KEEP;
        md.FrontFace.StencilDepthFailOp = D3D11_STENCIL_OP_KEEP;
        md.FrontFace.StencilPassOp      = D3D11_STENCIL_OP_INVERT;
        md.FrontFace.StencilFunc        = D3D11_COMPARISON_ALWAYS;
        md.BackFace                     = md.FrontFace;

        D3D11_DEPTH_STENCIL_DESC cd = md;
        cd.FrontFace.StencilPassOp = D3D11_STENCIL_OP_ZERO;
        cd.FrontFace.StencilFunc   = D3D11_COMPARISON_NOT_EQUAL;
        cd.BackFace                = cd.FrontFace;

        D3D11_BLEND_DESC bnc;
        memset(&bnc, 0, sizeof(bnc));
        bnc.RenderTarget[0].RenderTargetWriteMask = 0u;

        D3D11_RASTERIZER_DESC rsd;
        memset(&rsd, 0, sizeof(rsd));
        rsd.FillMode        = D3D11_FILL_SOLID;
        rsd.CullMode        = D3D11_CULL_NONE;
        rsd.DepthClipEnable = TRUE;
        rsd.ScissorEnable   = TRUE;

        D3D11_QUERY_DESC qd = { D3D11_QUERY_EVENT, 0u };
        VC7_W3_VERT *verts = (VC7_W3_VERT *)malloc(kPaths * 6u * sizeof(VC7_W3_VERT));
        D3D11_RECT  *pathRects = (D3D11_RECT *)malloc(kPaths * sizeof(D3D11_RECT));
        double fps = 0.0, clPerFrame = 999.0;
        BOOL pxOk = FALSE;
        ULONGLONG mmuDelta = 99ull;

        if (verts && pathRects &&
            SUCCEEDED(ID3D11Device_CreateTexture2D(dev11, &rtd, NULL, &rt)) &&
            SUCCEEDED(ID3D11Device_CreateRenderTargetView(dev11, (ID3D11Resource *)rt, NULL, &rtv)) &&
            SUCCEEDED(ID3D11Device_CreateTexture2D(dev11, &dsd, NULL, &ds)) &&
            SUCCEEDED(ID3D11Device_CreateDepthStencilView(dev11, (ID3D11Resource *)ds, NULL, &dsv)) &&
            SUCCEEDED(ID3D11Device_CreateDepthStencilState(dev11, &md, &dssMask)) &&
            SUCCEEDED(ID3D11Device_CreateDepthStencilState(dev11, &cd, &dssCover)) &&
            SUCCEEDED(ID3D11Device_CreateBlendState(dev11, &bnc, &bsNoColor)) &&
            SUCCEEDED(ID3D11Device_CreateRasterizerState(dev11, &rsd, &rsScissor)) &&
            SUCCEEDED(ID3D11Device_CreateVertexShader(dev11, g_W3VsPathDxbc, sizeof(g_W3VsPathDxbc), NULL, &vs)) &&
            SUCCEEDED(ID3D11Device_CreatePixelShader(dev11, g_W3PsCoverDxbc, sizeof(g_W3PsCoverDxbc), NULL, &ps)) &&
            SUCCEEDED(ID3D11Device_CreateQuery(dev11, &qd, &evQ))) {
            static const D3D11_INPUT_ELEMENT_DESC el[2] = {
                { "POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT,    0,  0, D3D11_INPUT_PER_VERTEX_DATA, 0 },
                { "COLOR",    0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0 },
            };
            /* 25x16 = 400 Skia/ANGLE SVG icon/glyph paths across 1920x1080 (each path 48x36 px) */
            for (UINT p = 0u; p < kPaths; ++p) {
                UINT gx = p % 25u, gy = p / 25u;
                LONG px0 = (LONG)(gx * 76u + 14u);
                LONG px1 = (LONG)(gx * 76u + 62u);
                LONG py0 = (LONG)(gy * 66u + 14u);
                LONG py1 = (LONG)(gy * 66u + 50u);
                pathRects[p].left   = px0;
                pathRects[p].top    = py0;
                pathRects[p].right  = px1;
                pathRects[p].bottom = py1;
                float x0 = -1.0f + ((float)px0 / 960.0f);
                float x1 = -1.0f + ((float)px1 / 960.0f);
                float y0 =  1.0f - ((float)py0 / 540.0f);
                float y1 =  1.0f - ((float)py1 / 540.0f);
                VC7_W3_VERT *v = &verts[p * 6u];
                VC7_W3_VERT c0 = { x0, y0, 0.5f, 0.25f, 0.75f, 0.5f, 1.0f };
                VC7_W3_VERT c1 = { x1, y0, 0.5f, 0.25f, 0.75f, 0.5f, 1.0f };
                VC7_W3_VERT c2 = { x0, y1, 0.5f, 0.25f, 0.75f, 0.5f, 1.0f };
                VC7_W3_VERT c3 = { x1, y1, 0.5f, 0.25f, 0.75f, 0.5f, 1.0f };
                v[0] = c0; v[1] = c1; v[2] = c2;
                v[3] = c2; v[4] = c1; v[5] = c3;
            }
            D3D11_BUFFER_DESC vbd;
            memset(&vbd, 0, sizeof(vbd));
            vbd.ByteWidth = kPaths * 6u * sizeof(VC7_W3_VERT);
            vbd.Usage     = D3D11_USAGE_DEFAULT;
            vbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
            D3D11_SUBRESOURCE_DATA vsd = { verts, 0u, 0u };
            rtd.Usage = D3D11_USAGE_STAGING; rtd.BindFlags = 0u; rtd.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
            if (SUCCEEDED(ID3D11Device_CreateInputLayout(dev11, el, 2, g_W3VsPathDxbc, sizeof(g_W3VsPathDxbc), &il)) &&
                SUCCEEDED(ID3D11Device_CreateBuffer(dev11, &vbd, &vsd, &vb)) &&
                SUCCEEDED(ID3D11Device_CreateTexture2D(dev11, &rtd, NULL, &stg))) {
                D3D11_VIEWPORT vp = { 0.0f, 0.0f, 1920.0f, 1080.0f, 0.0f, 1.0f };
                UINT stride = sizeof(VC7_W3_VERT), off = 0u;
                float bg[4] = { 0.125f, 0.125f, 0.125f, 1.0f };
                ID3D11DeviceContext_RSSetViewports(ctx11, 1, &vp);
                ID3D11DeviceContext_RSSetState(ctx11, rsScissor);
                ID3D11DeviceContext_IASetInputLayout(ctx11, il);
                ID3D11DeviceContext_IASetVertexBuffers(ctx11, 0, 1, &vb, &stride, &off);
                ID3D11DeviceContext_IASetPrimitiveTopology(ctx11, D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
                ID3D11DeviceContext_VSSetShader(ctx11, vs, NULL, 0);

                /* Warm up 2 frames to ramp GPU DVFS and compile pipeline variants */
                for (UINT wf = 0u; wf < 2u; ++wf) {
                    ID3D11DeviceContext_OMSetRenderTargets(ctx11, 1, &rtv, dsv);
                    ID3D11DeviceContext_ClearRenderTargetView(ctx11, rtv, bg);
                    ID3D11DeviceContext_ClearDepthStencilView(ctx11, dsv, D3D11_CLEAR_STENCIL, 1.0f, 0u);
                    for (UINT p = 0u; p < kPaths; ++p) {
                        ID3D11DeviceContext_ClearDepthStencilView(ctx11, dsv, D3D11_CLEAR_STENCIL, 1.0f, 0u);
                        ID3D11DeviceContext_RSSetScissorRects(ctx11, 1, &pathRects[p]);
                        ID3D11DeviceContext_OMSetBlendState(ctx11, bsNoColor, NULL, 0xFFFFFFFFu);
                        ID3D11DeviceContext_OMSetDepthStencilState(ctx11, dssMask, 0u);
                        ID3D11DeviceContext_PSSetShader(ctx11, NULL, NULL, 0);
                        ID3D11DeviceContext_Draw(ctx11, 6u, p * 6u);

                        ID3D11DeviceContext_OMSetBlendState(ctx11, NULL, NULL, 0xFFFFFFFFu);
                        ID3D11DeviceContext_OMSetDepthStencilState(ctx11, dssCover, 0u);
                        ID3D11DeviceContext_PSSetShader(ctx11, ps, NULL, 0);
                        ID3D11DeviceContext_Draw(ctx11, 6u, p * 6u);
                    }
                    ID3D11DeviceContext_Flush(ctx11);
                }
                ID3D11DeviceContext_End(ctx11, (ID3D11Asynchronous *)evQ);
                ID3D11DeviceContext_Flush(ctx11);
                {
                    BOOL done = FALSE;
                    while (ID3D11DeviceContext_GetData(ctx11, (ID3D11Asynchronous *)evQ, &done, sizeof(done), 0) == S_FALSE) {
                        Sleep(1);
                    }
                }

                VC7_WDDM2_ESCAPE_PACKET w0, w1;
                LARGE_INTEGER freq, t0, t1;
                QueryPerformanceFrequency(&freq);
                (void)QueryWddm2TelemetrySnapEx(AdapterLuid, &w0, TRUE);
                QueryPerformanceCounter(&t0);

                for (UINT f = 0u; f < kFrames; ++f) {
                    ID3D11DeviceContext_OMSetRenderTargets(ctx11, 1, &rtv, dsv);
                    ID3D11DeviceContext_ClearRenderTargetView(ctx11, rtv, bg);
                    ID3D11DeviceContext_ClearDepthStencilView(ctx11, dsv, D3D11_CLEAR_STENCIL, 1.0f, 0u);
                    for (UINT p = 0u; p < kPaths; ++p) {
                        ID3D11DeviceContext_ClearDepthStencilView(ctx11, dsv, D3D11_CLEAR_STENCIL, 1.0f, 0u);
                        ID3D11DeviceContext_RSSetScissorRects(ctx11, 1, &pathRects[p]);
                        ID3D11DeviceContext_OMSetBlendState(ctx11, bsNoColor, NULL, 0xFFFFFFFFu);
                        ID3D11DeviceContext_OMSetDepthStencilState(ctx11, dssMask, 0u);
                        ID3D11DeviceContext_PSSetShader(ctx11, NULL, NULL, 0);
                        ID3D11DeviceContext_Draw(ctx11, 6u, p * 6u);

                        ID3D11DeviceContext_OMSetBlendState(ctx11, NULL, NULL, 0xFFFFFFFFu);
                        ID3D11DeviceContext_OMSetDepthStencilState(ctx11, dssCover, 0u);
                        ID3D11DeviceContext_PSSetShader(ctx11, ps, NULL, 0);
                        ID3D11DeviceContext_Draw(ctx11, 6u, p * 6u);
                    }
                    ID3D11DeviceContext_Flush(ctx11);
                }
                ID3D11DeviceContext_End(ctx11, (ID3D11Asynchronous *)evQ);
                ID3D11DeviceContext_Flush(ctx11);
                {
                    BOOL done = FALSE;
                    while (ID3D11DeviceContext_GetData(ctx11, (ID3D11Asynchronous *)evQ, &done, sizeof(done), 0) == S_FALSE) {
                        Sleep(1);
                    }
                }
                QueryPerformanceCounter(&t1);
                (void)QueryWddm2TelemetrySnapEx(AdapterLuid, &w1, TRUE);

                double sec = (double)(t1.QuadPart - t0.QuadPart) / (double)freq.QuadPart;
                fps        = (sec > 0.0) ? ((double)kFrames / sec) : 0.0;
                clPerFrame = (double)(w1.Node0ClJobs - w0.Node0ClJobs) / (double)kFrames;
                mmuDelta   = w1.MmuFaultCount - w0.MmuFaultCount;

                ID3D11DeviceContext_CopyResource(ctx11, (ID3D11Resource *)stg, (ID3D11Resource *)rt);
                D3D11_MAPPED_SUBRESOURCE mr;
                if (SUCCEEDED(ID3D11DeviceContext_Map(ctx11, (ID3D11Resource *)stg, 0, D3D11_MAP_READ, 0, &mr))) {
                    /* Path 0 interior at (38, 32), background at (4, 4) */
                    const uint8_t *pIn  = (const uint8_t *)mr.pData + 32u * mr.RowPitch + 38u * 4u;
                    const uint8_t *pOut = (const uint8_t *)mr.pData + 4u  * mr.RowPitch + 4u  * 4u;
                    pxOk = (abs((int)pIn[2] - 64) <= 2 && abs((int)pIn[1] - 191) <= 2 && abs((int)pIn[0] - 128) <= 2 &&
                            abs((int)pOut[2] - 32) <= 2 && abs((int)pOut[1] - 32) <= 2 && abs((int)pOut[0] - 32) <= 2);
                    ID3D11DeviceContext_Unmap(ctx11, (ID3D11Resource *)stg, 0);
                }
            }
        }
        ID3D11DeviceContext_ClearState(ctx11);
        if (pathRects) free(pathRects);
        if (verts)     free(verts);
        if (evQ)       ID3D11Query_Release(evQ);
        if (stg)       ID3D11Texture2D_Release(stg);
        if (vb)        ID3D11Buffer_Release(vb);
        if (il)        ID3D11InputLayout_Release(il);
        if (ps)        ID3D11PixelShader_Release(ps);
        if (vs)        ID3D11VertexShader_Release(vs);
        if (rsScissor) ID3D11RasterizerState_Release(rsScissor);
        if (bsNoColor) ID3D11BlendState_Release(bsNoColor);
        if (dssCover)  ID3D11DepthStencilState_Release(dssCover);
        if (dssMask)   ID3D11DepthStencilState_Release(dssMask);
        if (dsv)       ID3D11DepthStencilView_Release(dsv);
        if (ds)        ID3D11Texture2D_Release(ds);
        if (rtv)       ID3D11RenderTargetView_Release(rtv);
        if (rt)        ID3D11Texture2D_Release(rt);

        char d[192];
        snprintf(d, sizeof(d), "400pathsx30f fps=%.2f (>=30.0) CL/frame=%.2f (<=2.5, was 400) px=%d MMU=%llu",
                 fps, clPerFrame, (int)pxOk, (unsigned long long)mmuDelta);
        RecordResult("[W3-1] BD-07 400-Path 1080p SVG Stencil Folding (>=30fps)",
                     fps >= 30.0 && clPerFrame <= 2.5 && pxOk && mmuDelta == 0ull, d);
    }

    /* [W3-2] BD-08: Dawn WebGPU offscreenRgba [64,192,128,255] + Typed RWTexture2D/Array/Buffer + PS UAV */
    {
        VC7_WDDM2_ESCAPE_PACKET w0, w1;
        (void)QueryWddm2TelemetrySnap(AdapterLuid, &w0);

        D3D11_FEATURE_DATA_D3D11_OPTIONS2 opts2;
        memset(&opts2, 0, sizeof(opts2));
        BOOL capsOk = SUCCEEDED(ID3D11Device_CheckFeatureSupport(
                          dev11, D3D11_FEATURE_D3D11_OPTIONS2, &opts2, sizeof(opts2))) &&
                      opts2.TypedUAVLoadAdditionalFormats;
        BOOL dawnRgbaOk = FALSE, dawnBgraOk = FALSE, rwModOk = FALSE, atomArrOk = FALSE, psUavOk = FALSE;

        ID3D11ComputeShader *csDawn = NULL, *csMod = NULL, *csAA = NULL;
        (void)ID3D11Device_CreateComputeShader(dev11, g_W3CsDawnRgbaDxbc, sizeof(g_W3CsDawnRgbaDxbc), NULL, &csDawn);
        (void)ID3D11Device_CreateComputeShader(dev11, g_W3CsImgLoadModDxbc, sizeof(g_W3CsImgLoadModDxbc), NULL, &csMod);
        (void)ID3D11Device_CreateComputeShader(dev11, g_W3CsImgAtomArrDxbc, sizeof(g_W3CsImgAtomArrDxbc), NULL, &csAA);

        const DXGI_FORMAT fmts[2] = { DXGI_FORMAT_R8G8B8A8_UNORM, DXGI_FORMAT_B8G8R8A8_UNORM };
        for (UINT fi = 0u; fi < 2u && csDawn && csMod; ++fi) {
            D3D11_TEXTURE2D_DESC td;
            memset(&td, 0, sizeof(td));
            td.Width = 64u; td.Height = 64u; td.MipLevels = 1u; td.ArraySize = 1u;
            td.Format = fmts[fi]; td.SampleDesc.Count = 1u;
            td.Usage = D3D11_USAGE_DEFAULT; td.BindFlags = D3D11_BIND_UNORDERED_ACCESS | D3D11_BIND_SHADER_RESOURCE;
            ID3D11Texture2D *tex = NULL, *stg = NULL;
            ID3D11UnorderedAccessView *uav = NULL;
            if (SUCCEEDED(ID3D11Device_CreateTexture2D(dev11, &td, NULL, &tex)) &&
                SUCCEEDED(ID3D11Device_CreateUnorderedAccessView(dev11, (ID3D11Resource *)tex, NULL, &uav))) {
                td.Usage = D3D11_USAGE_STAGING; td.BindFlags = 0u; td.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
                if (SUCCEEDED(ID3D11Device_CreateTexture2D(dev11, &td, NULL, &stg))) {
                    ID3D11DeviceContext_CSSetShader(ctx11, csDawn, NULL, 0);
                    ID3D11DeviceContext_CSSetUnorderedAccessViews(ctx11, 0, 1, &uav, NULL);
                    ID3D11DeviceContext_Dispatch(ctx11, 8, 8, 1);
                    ID3D11UnorderedAccessView *nu = NULL;
                    ID3D11DeviceContext_CSSetUnorderedAccessViews(ctx11, 0, 1, &nu, NULL);

                    ID3D11DeviceContext_CopyResource(ctx11, (ID3D11Resource *)stg, (ID3D11Resource *)tex);
                    D3D11_MAPPED_SUBRESOURCE mr;
                    if (SUCCEEDED(ID3D11DeviceContext_Map(ctx11, (ID3D11Resource *)stg, 0, D3D11_MAP_READ, 0, &mr))) {
                        UINT bad = 0u;
                        for (UINT y = 0u; y < 64u; ++y) {
                            const uint8_t *row = (const uint8_t *)mr.pData + y * mr.RowPitch;
                            for (UINT x = 0u; x < 64u; ++x) {
                                uint8_t r = (fi == 1u) ? row[x * 4u + 2u] : row[x * 4u + 0u];
                                uint8_t g = row[x * 4u + 1u];
                                uint8_t b = (fi == 1u) ? row[x * 4u + 0u] : row[x * 4u + 2u];
                                uint8_t a = row[x * 4u + 3u];
                                if (r != 64u || g != 192u || b != 128u || a != 255u) bad++;
                            }
                        }
                        ID3D11DeviceContext_Unmap(ctx11, (ID3D11Resource *)stg, 0);
                        if (fi == 0u) dawnRgbaOk = (bad == 0u);
                        else          dawnBgraOk = (bad == 0u);
                    }

                    /* Follow with in-place Load+Modify+Store on BGRA8! */
                    if (fi == 1u && dawnBgraOk) {
                        ID3D11DeviceContext_CSSetShader(ctx11, csMod, NULL, 0);
                        ID3D11DeviceContext_CSSetUnorderedAccessViews(ctx11, 0, 1, &uav, NULL);
                        ID3D11DeviceContext_Dispatch(ctx11, 8, 8, 1);
                        ID3D11DeviceContext_CSSetUnorderedAccessViews(ctx11, 0, 1, &nu, NULL);
                        ID3D11DeviceContext_CopyResource(ctx11, (ID3D11Resource *)stg, (ID3D11Resource *)tex);
                        if (SUCCEEDED(ID3D11DeviceContext_Map(ctx11, (ID3D11Resource *)stg, 0, D3D11_MAP_READ, 0, &mr))) {
                            const uint8_t *p = (const uint8_t *)mr.pData;
                            /* R: 64/255+0.25 ~ 128, G: 192/255*0.5 ~ 96, B: 1.0-128/255 ~ 127, A: 255 */
                            rwModOk = (abs((int)p[2] - 128) <= 2 && abs((int)p[1] - 96) <= 2 &&
                                       abs((int)p[0] - 127) <= 2 && p[3] == 255u);
                            ID3D11DeviceContext_Unmap(ctx11, (ID3D11Resource *)stg, 0);
                        }
                    }
                }
            }
            if (stg) ID3D11Texture2D_Release(stg);
            if (uav) ID3D11UnorderedAccessView_Release(uav);
            if (tex) ID3D11Texture2D_Release(tex);
        }

        if (csAA) {
            uint32_t zeroInit[64];
            memset(zeroInit, 0, sizeof(zeroInit));
            D3D11_SUBRESOURCE_DATA sd0 = { zeroInit, 8u * 4u, 0u };
            D3D11_TEXTURE2D_DESC tdA = { 8u, 8u, 1u, 1u, DXGI_FORMAT_R32_UINT, { 1u, 0u }, D3D11_USAGE_DEFAULT, D3D11_BIND_UNORDERED_ACCESS, 0u, 0u };
            D3D11_TEXTURE2D_DESC tdR = { 8u, 8u, 1u, 3u, DXGI_FORMAT_R8G8B8A8_UNORM, { 1u, 0u }, D3D11_USAGE_DEFAULT, D3D11_BIND_UNORDERED_ACCESS, 0u, 0u };
            float bInit[64 * 4];
            for (UINT i = 0u; i < 64u; ++i) { bInit[i * 4u] = 0.25f; bInit[i * 4u + 1u] = 0.5f; bInit[i * 4u + 2u] = 0.0f; bInit[i * 4u + 3u] = 1.0f; }
            D3D11_BUFFER_DESC bd = { sizeof(bInit), D3D11_USAGE_DEFAULT, D3D11_BIND_UNORDERED_ACCESS, 0u, 0u, 0u };
            D3D11_SUBRESOURCE_DATA bsd = { bInit, 0u, 0u };
            ID3D11Texture2D *tA = NULL, *tR = NULL, *sA = NULL, *sR = NULL;
            ID3D11Buffer *bT = NULL, *sB = NULL;
            ID3D11UnorderedAccessView *u3[3] = { NULL, NULL, NULL };
            D3D11_UNORDERED_ACCESS_VIEW_DESC udR = { DXGI_FORMAT_R8G8B8A8_UNORM, D3D11_UAV_DIMENSION_TEXTURE2DARRAY, { 0 } };
            udR.Texture2DArray.ArraySize = 3u;
            D3D11_UNORDERED_ACCESS_VIEW_DESC udB = { DXGI_FORMAT_R32G32B32A32_FLOAT, D3D11_UAV_DIMENSION_BUFFER, { 0 } };
            udB.Buffer.NumElements = 64u;
            if (SUCCEEDED(ID3D11Device_CreateTexture2D(dev11, &tdA, &sd0, &tA)) &&
                SUCCEEDED(ID3D11Device_CreateTexture2D(dev11, &tdR, NULL, &tR)) &&
                SUCCEEDED(ID3D11Device_CreateBuffer(dev11, &bd, &bsd, &bT)) &&
                SUCCEEDED(ID3D11Device_CreateUnorderedAccessView(dev11, (ID3D11Resource *)tA, NULL, &u3[0])) &&
                SUCCEEDED(ID3D11Device_CreateUnorderedAccessView(dev11, (ID3D11Resource *)tR, &udR, &u3[1])) &&
                SUCCEEDED(ID3D11Device_CreateUnorderedAccessView(dev11, (ID3D11Resource *)bT, &udB, &u3[2]))) {
                tdA.Usage = D3D11_USAGE_STAGING; tdA.BindFlags = 0u; tdA.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
                tdR.Usage = D3D11_USAGE_STAGING; tdR.BindFlags = 0u; tdR.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
                bd.Usage  = D3D11_USAGE_STAGING; bd.BindFlags  = 0u; bd.CPUAccessFlags  = D3D11_CPU_ACCESS_READ;
                if (SUCCEEDED(ID3D11Device_CreateTexture2D(dev11, &tdA, NULL, &sA)) &&
                    SUCCEEDED(ID3D11Device_CreateTexture2D(dev11, &tdR, NULL, &sR)) &&
                    SUCCEEDED(ID3D11Device_CreateBuffer(dev11, &bd, NULL, &sB))) {
                    ID3D11DeviceContext_CSSetShader(ctx11, csAA, NULL, 0);
                    ID3D11DeviceContext_CSSetUnorderedAccessViews(ctx11, 0, 3, u3, NULL);
                    ID3D11DeviceContext_Dispatch(ctx11, 1, 1, 1);
                    ID3D11UnorderedAccessView *n3[3] = { NULL, NULL, NULL };
                    ID3D11DeviceContext_CSSetUnorderedAccessViews(ctx11, 0, 3, n3, NULL);
                    ID3D11DeviceContext_CopyResource(ctx11, (ID3D11Resource *)sA, (ID3D11Resource *)tA);
                    ID3D11DeviceContext_CopyResource(ctx11, (ID3D11Resource *)sR, (ID3D11Resource *)tR);
                    ID3D11DeviceContext_CopyResource(ctx11, (ID3D11Resource *)sB, (ID3D11Resource *)bT);
                    D3D11_MAPPED_SUBRESOURCE mr;
                    BOOL ok1 = FALSE, ok2 = FALSE, ok3 = FALSE;
                    if (SUCCEEDED(ID3D11DeviceContext_Map(ctx11, (ID3D11Resource *)sA, 0, D3D11_MAP_READ, 0, &mr))) {
                        ok1 = (((const uint32_t *)mr.pData)[0] == 192u);
                        ID3D11DeviceContext_Unmap(ctx11, (ID3D11Resource *)sA, 0);
                    }
                    if (SUCCEEDED(ID3D11DeviceContext_Map(ctx11, (ID3D11Resource *)sR, 2, D3D11_MAP_READ, 0, &mr))) {
                        const uint8_t *p = (const uint8_t *)mr.pData;
                        ok2 = (abs((int)p[0] - 191) <= 2 && abs((int)p[1] - 32) <= 2 && abs((int)p[2] - 96) <= 2);
                        ID3D11DeviceContext_Unmap(ctx11, (ID3D11Resource *)sR, 2);
                    }
                    if (SUCCEEDED(ID3D11DeviceContext_Map(ctx11, (ID3D11Resource *)sB, 0, D3D11_MAP_READ, 0, &mr))) {
                        const float *f = (const float *)mr.pData;
                        ok3 = (fabsf(f[0] - 0.75f) < 1e-4f && fabsf(f[1] - 0.75f) < 1e-4f && fabsf(f[2] - 0.75f) < 1e-4f);
                        ID3D11DeviceContext_Unmap(ctx11, (ID3D11Resource *)sB, 0);
                    }
                    atomArrOk = (ok1 && ok2 && ok3);
                }
            }
            if (sB) ID3D11Buffer_Release(sB);
            if (sR) ID3D11Texture2D_Release(sR);
            if (sA) ID3D11Texture2D_Release(sA);
            for (int k = 0; k < 3; ++k) if (u3[k]) ID3D11UnorderedAccessView_Release(u3[k]);
            if (bT) ID3D11Buffer_Release(bT);
            if (tR) ID3D11Texture2D_Release(tR);
            if (tA) ID3D11Texture2D_Release(tA);
        }

        /* PS UAV OMSetRenderTargetsAndUnorderedAccessViews */
        {
            D3D11_TEXTURE2D_DESC rtd = { 32u, 32u, 1u, 1u, DXGI_FORMAT_B8G8R8A8_UNORM, { 1u, 0u }, D3D11_USAGE_DEFAULT, D3D11_BIND_RENDER_TARGET, 0u, 0u };
            D3D11_TEXTURE2D_DESC utd = { 32u, 32u, 1u, 1u, DXGI_FORMAT_R8G8B8A8_UNORM, { 1u, 0u }, D3D11_USAGE_DEFAULT, D3D11_BIND_UNORDERED_ACCESS, 0u, 0u };
            ID3D11Texture2D *rt0 = NULL, *uTex = NULL, *sU = NULL;
            ID3D11RenderTargetView *rtv0 = NULL;
            ID3D11UnorderedAccessView *uav1 = NULL;
            ID3D11VertexShader *vs = NULL;
            ID3D11PixelShader  *psU = NULL;
            ID3D11InputLayout  *il = NULL;
            ID3D11Buffer       *vb = NULL;
            static const D3D11_INPUT_ELEMENT_DESC el[2] = {
                { "POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT,    0,  0, D3D11_INPUT_PER_VERTEX_DATA, 0 },
                { "COLOR",    0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0 },
            };
            static const VC7_W3_VERT qv[4] = {
                { -1.0f,  1.0f, 0.5f, 1.0f, 0.0f, 0.0f, 1.0f },
                {  1.0f,  1.0f, 0.5f, 1.0f, 0.0f, 0.0f, 1.0f },
                { -1.0f, -1.0f, 0.5f, 1.0f, 0.0f, 0.0f, 1.0f },
                {  1.0f, -1.0f, 0.5f, 1.0f, 0.0f, 0.0f, 1.0f },
            };
            D3D11_BUFFER_DESC vbd = { sizeof(qv), D3D11_USAGE_DEFAULT, D3D11_BIND_VERTEX_BUFFER, 0u, 0u, 0u };
            D3D11_SUBRESOURCE_DATA vsd = { qv, 0u, 0u };
            if (SUCCEEDED(ID3D11Device_CreateTexture2D(dev11, &rtd, NULL, &rt0)) &&
                SUCCEEDED(ID3D11Device_CreateRenderTargetView(dev11, (ID3D11Resource *)rt0, NULL, &rtv0)) &&
                SUCCEEDED(ID3D11Device_CreateTexture2D(dev11, &utd, NULL, &uTex)) &&
                SUCCEEDED(ID3D11Device_CreateUnorderedAccessView(dev11, (ID3D11Resource *)uTex, NULL, &uav1)) &&
                SUCCEEDED(ID3D11Device_CreateVertexShader(dev11, g_W3VsPathDxbc, sizeof(g_W3VsPathDxbc), NULL, &vs)) &&
                SUCCEEDED(ID3D11Device_CreatePixelShader(dev11, g_W3PsUavWriteDxbc, sizeof(g_W3PsUavWriteDxbc), NULL, &psU)) &&
                SUCCEEDED(ID3D11Device_CreateInputLayout(dev11, el, 2, g_W3VsPathDxbc, sizeof(g_W3VsPathDxbc), &il)) &&
                SUCCEEDED(ID3D11Device_CreateBuffer(dev11, &vbd, &vsd, &vb))) {
                utd.Usage = D3D11_USAGE_STAGING; utd.BindFlags = 0u; utd.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
                if (SUCCEEDED(ID3D11Device_CreateTexture2D(dev11, &utd, NULL, &sU))) {
                    D3D11_VIEWPORT vp = { 0.0f, 0.0f, 32.0f, 32.0f, 0.0f, 1.0f };
                    UINT stride = sizeof(VC7_W3_VERT), off = 0u;
                    ID3D11DeviceContext_ClearState(ctx11);
                    ID3D11DeviceContext_RSSetViewports(ctx11, 1, &vp);
                    ID3D11DeviceContext_OMSetRenderTargetsAndUnorderedAccessViews(ctx11, 1, &rtv0, NULL, 1, 1, &uav1, NULL);
                    ID3D11DeviceContext_IASetInputLayout(ctx11, il);
                    ID3D11DeviceContext_IASetVertexBuffers(ctx11, 0, 1, &vb, &stride, &off);
                    ID3D11DeviceContext_IASetPrimitiveTopology(ctx11, D3D11_PRIMITIVE_TOPOLOGY_TRIANGLESTRIP);
                    ID3D11DeviceContext_VSSetShader(ctx11, vs, NULL, 0);
                    ID3D11DeviceContext_PSSetShader(ctx11, psU, NULL, 0);
                    ID3D11DeviceContext_Draw(ctx11, 4, 0);
                    ID3D11DeviceContext_ClearState(ctx11);
                    ID3D11DeviceContext_CopyResource(ctx11, (ID3D11Resource *)sU, (ID3D11Resource *)uTex);
                    D3D11_MAPPED_SUBRESOURCE mr;
                    if (SUCCEEDED(ID3D11DeviceContext_Map(ctx11, (ID3D11Resource *)sU, 0, D3D11_MAP_READ, 0, &mr))) {
                        const uint8_t *p = (const uint8_t *)mr.pData + 16u * mr.RowPitch + 16u * 4u;
                        psUavOk = (abs((int)p[0] - 64) <= 2 && abs((int)p[1] - 191) <= 2 && abs((int)p[2] - 128) <= 2 && p[3] == 255u);
                        ID3D11DeviceContext_Unmap(ctx11, (ID3D11Resource *)sU, 0);
                    }
                }
            }
            if (sU)   ID3D11Texture2D_Release(sU);
            if (vb)   ID3D11Buffer_Release(vb);
            if (il)   ID3D11InputLayout_Release(il);
            if (psU)  ID3D11PixelShader_Release(psU);
            if (vs)   ID3D11VertexShader_Release(vs);
            if (uav1) ID3D11UnorderedAccessView_Release(uav1);
            if (uTex) ID3D11Texture2D_Release(uTex);
            if (rtv0) ID3D11RenderTargetView_Release(rtv0);
            if (rt0)  ID3D11Texture2D_Release(rt0);
        }

        if (csAA)   ID3D11ComputeShader_Release(csAA);
        if (csMod)  ID3D11ComputeShader_Release(csMod);
        if (csDawn) ID3D11ComputeShader_Release(csDawn);
        ID3D11DeviceContext_Flush(ctx11);
        Sleep(10);
        (void)QueryWddm2TelemetrySnap(AdapterLuid, &w1);
        ULONGLONG csdDelta = w1.Node0CsdJobs  - w0.Node0CsdJobs;
        ULONGLONG mmuDelta = w1.MmuFaultCount - w0.MmuFaultCount;

        char d[200];
        snprintf(d, sizeof(d), "Caps=%d DawnRGBA=%d DawnBGRA=%d LoadMod=%d AtomArrBuf=%d PsUAV=%d CSD=%llu MMU=%llu",
                 (int)capsOk, (int)dawnRgbaOk, (int)dawnBgraOk, (int)rwModOk, (int)atomArrOk, (int)psUavOk,
                 (unsigned long long)csdDelta, (unsigned long long)mmuDelta);
        RecordResult("[W3-2] BD-08 Dawn WebGPU offscreenRgba + SM5.0 RWTexture2D/PS UAV",
                     capsOk && dawnRgbaOk && dawnBgraOk && rwModOk && atomArrOk && psUavOk &&
                     csdDelta >= 4ull && mmuDelta == 0ull, d);
    }

    /* [W3-3] BD-09: >340 MB 4K P010 MPO Pool Pressure, Offer/Reclaim, TFU Paging & Live MPO3 */
    RunWave3MpoPoolTest(AdapterLuid, dev11, ctx11);

    ID3D11DeviceContext_Release(ctx11);
    ID3D11Device_Release(dev11);
}

int main(int argc, char **argv)
{
    const char *mode = (argc >= 2) ? argv[1] : "test-vp-all";
    LUID adapterLuid = { 0, 0 };
    printf("=== RasPutWin vc7_m3_video_test (%s) ===\n", mode);

    if (strcmp(mode, "--ci-offline") == 0) {
        const char *mftDll = NULL;
        for (int i = 2; i < argc; ++i) {
            if (strcmp(argv[i], "--mft") == 0 && (i + 1) < argc) {
                mftDll = argv[++i];
            } else if (mftDll == NULL) {
                mftDll = argv[i];
            }
        }
        return RunCiOfflineSuite(mftDll);
    }

    IDXGIFactory1 *factory = NULL;
    HRESULT hr = CreateDXGIFactory1(&IID_IDXGIFactory1, (void **)&factory);
    if (FAILED(hr)) {
        printf("FATAL: CreateDXGIFactory1 failed hr=0x%08X\n", (unsigned)hr);
        return 1;
    }

    IDXGIAdapter1 *vc7Adapter = NULL;
    for (UINT i = 0; ; ++i) {
        IDXGIAdapter1 *cand = NULL;
        if (IDXGIFactory1_EnumAdapters1(factory, i, &cand) == DXGI_ERROR_NOT_FOUND) break;
        DXGI_ADAPTER_DESC1 desc;
        IDXGIAdapter1_GetDesc1(cand, &desc);
        printf("  EnumAdapter[%u]: '%ls' (VID=0x%08X PID=0x%08X Flags=0x%X)\n",
               i, desc.Description, desc.VendorId, desc.DeviceId, desc.Flags);
        if ((desc.Flags & DXGI_ADAPTER_FLAG_SOFTWARE) == 0 &&
            (desc.VendorId == 0x14E4u ||
             desc.VendorId == 0x4252434Du /* 'BRCM' */ ||
             desc.VendorId == 0x4D435242u ||
             wcsstr(desc.Description, L"VideoCore") != NULL ||
             wcsstr(desc.Description, L"RasPutWin") != NULL ||
             wcsstr(desc.Description, L"Broadcom") != NULL)) {
            vc7Adapter  = cand;
            adapterLuid = desc.AdapterLuid;
            printf("Selected Adapter[%u]: %ls (VID=0x%08X PID=0x%08X)\n",
                   i, desc.Description, desc.VendorId, desc.DeviceId);
            break;
        }
        IDXGIAdapter1_Release(cand);
    }
    IDXGIFactory1_Release(factory);
    if (!vc7Adapter) {
        printf("FATAL: VideoCore VII adapter (VID 0x14E4) not found!\n");
        return 1;
    }

    if (strcmp(mode, "test-node1-tdr-one") == 0) {
        IDXGIAdapter1_Release(vc7Adapter);
        return RunNode1TdrOne(adapterLuid, (argc >= 3) ? atoi(argv[2]) : 0);
    }

    if (strcmp(mode, "test-telemetry") == 0) {
        BOOL doReset = (argc >= 3 && strcmp(argv[2], "--reset") == 0) ? TRUE : FALSE;
        IDXGIAdapter1_Release(vc7Adapter);
        return RunTelemetryCmd(adapterLuid, doReset);
    }

    if (strcmp(mode, "test-hevc-leak") == 0) {
        int iters = (argc >= 3) ? atoi(argv[2]) : 50;
        IDXGIAdapter1_Release(vc7Adapter);
        return RunHevcLeakSuite(adapterLuid, iters);
    }

    D3D_FEATURE_LEVEL flReq[] = { D3D_FEATURE_LEVEL_10_1, D3D_FEATURE_LEVEL_10_0 };
    D3D_FEATURE_LEVEL flGot = D3D_FEATURE_LEVEL_10_0;
    ID3D11Device *dev = NULL;
    ID3D11DeviceContext *ctx = NULL;
    hr = D3D11CreateDevice(
        (IDXGIAdapter *)vc7Adapter, D3D_DRIVER_TYPE_UNKNOWN, NULL,
        D3D11_CREATE_DEVICE_VIDEO_SUPPORT | D3D11_CREATE_DEVICE_BGRA_SUPPORT,
        flReq, 2, D3D11_SDK_VERSION,
        &dev, &flGot, &ctx);
    IDXGIAdapter1_Release(vc7Adapter);
    if (FAILED(hr)) {
        printf("FATAL: D3D11CreateDevice(VIDEO_SUPPORT) failed hr=0x%08X\n", (unsigned)hr);
        return 1;
    }

    /* 1. Caps & Video Device QI Gate */
    {
        D3D11_FEATURE_DATA_D3D11_OPTIONS opts;
        memset(&opts, 0, sizeof(opts));
        hr = ID3D11Device_CheckFeatureSupport(dev, D3D11_FEATURE_D3D11_OPTIONS, &opts, sizeof(opts));
        char detail[96];
        sprintf(detail, "hr=0x%08X ExtendedResourceSharing=%d", (unsigned)hr, (int)opts.ExtendedResourceSharing);
        RecordResult("D3D11_OPTIONS.ExtendedResourceSharing", SUCCEEDED(hr) && opts.ExtendedResourceSharing, detail);
    }

    ID3D11VideoDevice *vdev = NULL;
    ID3D11VideoContext *vctx = NULL;
    ID3D11VideoContext1 *vctx1 = NULL;
    HRESULT hrVd  = ID3D11Device_QueryInterface(dev, &IID_ID3D11VideoDevice, (void **)&vdev);
    HRESULT hrVc  = ID3D11DeviceContext_QueryInterface(ctx, &IID_ID3D11VideoContext, (void **)&vctx);
    HRESULT hrVc1 = ID3D11DeviceContext_QueryInterface(ctx, &IID_ID3D11VideoContext1, (void **)&vctx1);
    {
        char detail[128];
        sprintf(detail, "VDev=0x%08X VCtx=0x%08X VCtx1=0x%08X", (unsigned)hrVd, (unsigned)hrVc, (unsigned)hrVc1);
        RecordResult("QI ID3D11VideoDevice/Context/Context1", SUCCEEDED(hrVd) && SUCCEEDED(hrVc) && SUCCEEDED(hrVc1), detail);
    }
    if (FAILED(hrVd) || FAILED(hrVc) || FAILED(hrVc1)) {
        goto done;
    }

    if (strcmp(mode, "test-node1-intra") == 0) {
        RunNode1IntraSuite(adapterLuid);
        goto done;
    }

    if (strcmp(mode, "test-node1-fuzz") == 0) {
        RunNode1FuzzSuite(adapterLuid);
        goto done;
    }

    if (strcmp(mode, "test-node1-tdr") == 0) {
        int iters = (argc >= 3) ? atoi(argv[2]) : 10;
        RunNode1TdrSuite(adapterLuid, dev, ctx, iters);
        goto done;
    }

    if (strcmp(mode, "test-mpo3-sc") == 0) {
        RunDxgiNv12SwapChainCheck(dev);
        goto done;
    }

    if (strcmp(mode, "test-crossproc-child") == 0) {
        HANDLE hShared = (argc >= 3) ? (HANDLE)(uintptr_t)strtoull(argv[2], NULL, 16) : NULL;
        BOOL is10 = (argc >= 4 && atoi(argv[3]) != 0) ? TRUE : FALSE;
        int rc = RunCrossProcSand128Child(dev, ctx, vdev, vctx, vctx1, hShared, is10);
        ID3D11VideoContext1_Release(vctx1);
        ID3D11VideoContext_Release(vctx);
        ID3D11VideoDevice_Release(vdev);
        ID3D11DeviceContext_Release(ctx);
        ID3D11Device_Release(dev);
        return rc;
    }

    if (strcmp(mode, "test-crossproc-sand128") == 0) {
        RunCrossProcSand128AndBoundsSuite(adapterLuid, dev, ctx, vdev, vctx);
        ID3D11VideoContext1_Release(vctx1); vctx1 = NULL;
        ID3D11VideoContext_Release(vctx);   vctx  = NULL;
        ID3D11VideoDevice_Release(vdev);    vdev  = NULL;
        ID3D11DeviceContext_Release(ctx);   ctx   = NULL;
        ID3D11Device_Release(dev);          dev   = NULL;
        CheckCrossProcSand128Teardown(adapterLuid);
        goto done;
    }

    if (strcmp(mode, "test-hevc-conformance") == 0) {
        VC7_NODE1_ESCAPE_PACKET telStorm;
        memset(&telStorm, 0, sizeof(telStorm));
        RunHevcConformanceSuite(adapterLuid, dev, ctx, vdev, vctx, &telStorm);
        ID3D11VideoContext1_Release(vctx1); vctx1 = NULL;
        ID3D11VideoContext_Release(vctx);   vctx  = NULL;
        ID3D11VideoDevice_Release(vdev);    vdev  = NULL;
        ID3D11DeviceContext_Release(ctx);   ctx   = NULL;
        ID3D11Device_Release(dev);          dev   = NULL;
        CheckHevcConformanceTeardown(adapterLuid, &telStorm);
        goto done;
    }

    if (strcmp(mode, "test-mf-hevc") == 0) {
        RunMfHevcSuite(adapterLuid, (argc >= 3) ? argv[2] : NULL);
        goto done;
    }

    if (strcmp(mode, "test-mf-play") == 0) {
        const char *clip = (argc >= 3) ? argv[2] : "bbb_4kp60_10bit_25m.mp4";
        int sec = (argc >= 4) ? atoi(argv[3]) : 10;
        BOOL loopInf = FALSE;
        BOOL useDcomp = FALSE;
        int winMode = 0;
        for (int ai = 4; ai < argc; ++ai) {
            if (strcmp(argv[ai], "--loop") == 0) loopInf = TRUE;
            else if (strcmp(argv[ai], "--dcomp") == 0) useDcomp = TRUE;
            else if (strcmp(argv[ai], "--windowed") == 0) winMode = 1;
            else if (strcmp(argv[ai], "--pip") == 0) winMode = 2;
        }
        (void)RunMfMediaEnginePlay(adapterLuid, dev, ctx, clip, sec, loopInf, useDcomp, winMode);
        goto done;
    }

    if (strcmp(mode, "test-wave2") == 0) {
        RunWave2Suite(adapterLuid, dev, ctx, vdev, vctx);
        goto done;
    }

    if (strcmp(mode, "test-wave3") == 0 || strcmp(mode, "test-wave3-mpo") == 0) {
        RunWave3Suite(adapterLuid, strcmp(mode, "test-wave3-mpo") == 0);
        goto done;
    }

    if (strcmp(mode, "test-mpo3") == 0) {
        RunMpo3Suite(adapterLuid, dev, ctx, vdev, vctx, vctx1);
        goto done;
    }

    {
        UINT profCount = ID3D11VideoDevice_GetVideoDecoderProfileCount(vdev);
        char detail[64];
        sprintf(detail, "ProfileCount=%u (0 pre-WP5, 2 in WP5+)", profCount);
        RecordResult("Decoder ProfileCount (0 or 2)", profCount == 0u || profCount == 2u, detail);
    }

    {
        UINT nv12Supp = 0, p010Supp = 0;
        HRESULT h1 = ID3D11Device_CheckFormatSupport(dev, DXGI_FORMAT_NV12, &nv12Supp);
        HRESULT h2 = ID3D11Device_CheckFormatSupport(dev, DXGI_FORMAT_P010, &p010Supp);
        UINT need = D3D11_FORMAT_SUPPORT_TEXTURE2D | D3D11_FORMAT_SUPPORT_SHADER_SAMPLE | D3D11_FORMAT_SUPPORT_RENDER_TARGET;
        char detail[128];
        sprintf(detail, "NV12=0x%08X P010=0x%08X", nv12Supp, p010Supp);
        RecordResult("CheckFormatSupport(NV12, P010)",
                     SUCCEEDED(h1) && SUCCEEDED(h2) && ((nv12Supp & need) == need) && ((p010Supp & need) == need),
                     detail);
    }

    /* 2. Multi-plane NV12 & P010 resource/copy/update/planar-SRV+RTV */
    RunPlanarResourceAndViewTests(dev, ctx);

    /* 3. VideoProcessorBlt full matrix */
    RunYuvToRgbVpCase("NV12 -> BGRA8 (BT.601 Studio)", dev, ctx, vdev, vctx, vctx1,
                      DXGI_FORMAT_NV12, DXGI_FORMAT_B8G8R8A8_UNORM, 320, 180, 320, 180,
                      0, FALSE, FALSE, FALSE, NULL, NULL, NULL, NULL,
                      D3D11_VIDEO_PROCESSOR_ROTATION_IDENTITY, FALSE, FALSE, FALSE);

    RunYuvToRgbVpCase("NV12 -> BGRA8 (BT.601 Full)", dev, ctx, vdev, vctx, vctx1,
                      DXGI_FORMAT_NV12, DXGI_FORMAT_B8G8R8A8_UNORM, 320, 180, 320, 180,
                      0, TRUE, FALSE, FALSE, NULL, NULL, NULL, NULL,
                      D3D11_VIDEO_PROCESSOR_ROTATION_IDENTITY, FALSE, FALSE, FALSE);

    RunYuvToRgbVpCase("NV12 -> BGRA8 (BT.709 Studio)", dev, ctx, vdev, vctx, vctx1,
                      DXGI_FORMAT_NV12, DXGI_FORMAT_B8G8R8A8_UNORM, 320, 180, 320, 180,
                      1, FALSE, FALSE, FALSE, NULL, NULL, NULL, NULL,
                      D3D11_VIDEO_PROCESSOR_ROTATION_IDENTITY, FALSE, FALSE, FALSE);

    RunYuvToRgbVpCase("NV12 -> RGBA8 (BT.709 Full)", dev, ctx, vdev, vctx, vctx1,
                      DXGI_FORMAT_NV12, DXGI_FORMAT_R8G8B8A8_UNORM, 320, 180, 320, 180,
                      1, TRUE, FALSE, FALSE, NULL, NULL, NULL, NULL,
                      D3D11_VIDEO_PROCESSOR_ROTATION_IDENTITY, FALSE, FALSE, FALSE);

    RunYuvToRgbVpCase("NV12 -> BGRA8 (BT.2020 Studio)", dev, ctx, vdev, vctx, vctx1,
                      DXGI_FORMAT_NV12, DXGI_FORMAT_B8G8R8A8_UNORM, 320, 180, 320, 180,
                      2, FALSE, FALSE, FALSE, NULL, NULL, NULL, NULL,
                      D3D11_VIDEO_PROCESSOR_ROTATION_IDENTITY, FALSE, FALSE, FALSE);

    RunYuvToRgbVpCase("P010 -> BGRA8 (BT.709 Studio)", dev, ctx, vdev, vctx, vctx1,
                      DXGI_FORMAT_P010, DXGI_FORMAT_B8G8R8A8_UNORM, 320, 180, 320, 180,
                      1, FALSE, FALSE, FALSE, NULL, NULL, NULL, NULL,
                      D3D11_VIDEO_PROCESSOR_ROTATION_IDENTITY, FALSE, FALSE, FALSE);

    RunYuvToRgbVpCase("P010 -> R10G10B10A2 (BT.2020 Studio)", dev, ctx, vdev, vctx, vctx1,
                      DXGI_FORMAT_P010, DXGI_FORMAT_R10G10B10A2_UNORM, 320, 180, 320, 180,
                      2, FALSE, FALSE, FALSE, NULL, NULL, NULL, NULL,
                      D3D11_VIDEO_PROCESSOR_ROTATION_IDENTITY, FALSE, FALSE, FALSE);

    RunYuvToRgbVpCase("P010 -> R10G10B10A2 (BT.2020 Full)", dev, ctx, vdev, vctx, vctx1,
                      DXGI_FORMAT_P010, DXGI_FORMAT_R10G10B10A2_UNORM, 320, 180, 320, 180,
                      2, TRUE, FALSE, FALSE, NULL, NULL, NULL, NULL,
                      D3D11_VIDEO_PROCESSOR_ROTATION_IDENTITY, FALSE, FALSE, FALSE);

    RunYuvToRgbVpCase("SAND128-8 (sand8) -> BGRA8 (BT.709)", dev, ctx, vdev, vctx, vctx1,
                      DXGI_FORMAT_NV12, DXGI_FORMAT_B8G8R8A8_UNORM, 384, 216, 384, 216,
                      1, FALSE, TRUE, FALSE, NULL, NULL, NULL, NULL,
                      D3D11_VIDEO_PROCESSOR_ROTATION_IDENTITY, FALSE, FALSE, FALSE);

    RunYuvToRgbVpCase("SAND128-P030 (sand30) -> BGRA8 (BT.2020)", dev, ctx, vdev, vctx, vctx1,
                      DXGI_FORMAT_P010, DXGI_FORMAT_B8G8R8A8_UNORM, 384, 216, 384, 216,
                      2, FALSE, TRUE, TRUE, NULL, NULL, NULL, NULL,
                      D3D11_VIDEO_PROCESSOR_ROTATION_IDENTITY, FALSE, FALSE, FALSE);

    RunSand30ToP010DetileCase(dev, ctx, vdev, vctx, vctx1);

    /* Scaling gates: 720p -> 1080p and 4K -> 1080p */
    RunYuvToRgbVpCase("NV12 720p -> 1080p upscale (BT.709)", dev, ctx, vdev, vctx, vctx1,
                      DXGI_FORMAT_NV12, DXGI_FORMAT_B8G8R8A8_UNORM, 1280, 720, 1920, 1080,
                      1, FALSE, FALSE, FALSE, NULL, NULL, NULL, NULL,
                      D3D11_VIDEO_PROCESSOR_ROTATION_IDENTITY, FALSE, FALSE, FALSE);

    RunYuvToRgbVpCase("P010 4K -> 1080p downscale (BT.2020)", dev, ctx, vdev, vctx, vctx1,
                      DXGI_FORMAT_P010, DXGI_FORMAT_B8G8R8A8_UNORM, 3840, 2160, 1920, 1080,
                      2, FALSE, FALSE, FALSE, NULL, NULL, NULL, NULL,
                      D3D11_VIDEO_PROCESSOR_ROTATION_IDENTITY, FALSE, FALSE, FALSE);

    /* Source crop + Dest rect + TargetRect letterbox + Background color */
    {
        RECT sr = { 32, 16, 288, 160 };
        RECT dr = { 48, 40, 352, 200 };
        RECT tr = { 16, 16, 384, 224 };
        D3D11_VIDEO_COLOR_RGBA bg = { 0.05f, 0.15f, 0.40f, 1.0f };
        RunYuvToRgbVpCase("NV12 Crop + Letterbox + TargetRect + Bg", dev, ctx, vdev, vctx, vctx1,
                          DXGI_FORMAT_NV12, DXGI_FORMAT_B8G8R8A8_UNORM, 320, 180, 400, 240,
                          1, FALSE, FALSE, FALSE, &sr, &dr, &tr, &bg,
                          D3D11_VIDEO_PROCESSOR_ROTATION_IDENTITY, FALSE, FALSE, FALSE);
    }

    /* Rotation & Mirror */
    RunYuvToRgbVpCase("NV12 Rotate 90 CW", dev, ctx, vdev, vctx, vctx1,
                      DXGI_FORMAT_NV12, DXGI_FORMAT_B8G8R8A8_UNORM, 256, 128, 128, 256,
                      1, FALSE, FALSE, FALSE, NULL, NULL, NULL, NULL,
                      D3D11_VIDEO_PROCESSOR_ROTATION_90, FALSE, FALSE, FALSE);

    RunYuvToRgbVpCase("NV12 Rotate 180 + MirrorH", dev, ctx, vdev, vctx, vctx1,
                      DXGI_FORMAT_NV12, DXGI_FORMAT_B8G8R8A8_UNORM, 256, 144, 256, 144,
                      1, FALSE, FALSE, FALSE, NULL, NULL, NULL, NULL,
                      D3D11_VIDEO_PROCESSOR_ROTATION_180, TRUE, FALSE, FALSE);

    RunYuvToRgbVpCase("NV12 Rotate 270 CW + MirrorV", dev, ctx, vdev, vctx, vctx1,
                      DXGI_FORMAT_NV12, DXGI_FORMAT_B8G8R8A8_UNORM, 256, 128, 128, 256,
                      1, FALSE, FALSE, FALSE, NULL, NULL, NULL, NULL,
                      D3D11_VIDEO_PROCESSOR_ROTATION_270, FALSE, TRUE, FALSE);

    /* Alpha Substream */
    RunYuvToRgbVpCase("NV12 + RGBA8 Alpha Substream (0.75 planar)", dev, ctx, vdev, vctx, vctx1,
                      DXGI_FORMAT_NV12, DXGI_FORMAT_B8G8R8A8_UNORM, 320, 180, 320, 180,
                      1, FALSE, FALSE, FALSE, NULL, NULL, NULL, NULL,
                      D3D11_VIDEO_PROCESSOR_ROTATION_IDENTITY, FALSE, FALSE, TRUE);

    /* RGB -> NV12 multi-plane output */
    RunRgbToNv12Case(dev, ctx, vdev, vctx, vctx1);

done:
    if (vctx1) ID3D11VideoContext1_Release(vctx1);
    if (vctx)  ID3D11VideoContext_Release(vctx);
    if (vdev)  ID3D11VideoDevice_Release(vdev);
    if (ctx)   ID3D11DeviceContext_Release(ctx);
    if (dev)   ID3D11Device_Release(dev);

    printf("=== SUMMARY: %d PASSED, %d FAILED ===\n", g_PassCount, g_FailCount);
    return (g_FailCount == 0) ? 0 : 1;
}
