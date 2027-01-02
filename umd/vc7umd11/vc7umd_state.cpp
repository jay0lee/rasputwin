/*
 * RasPutWin - VideoCore VII D3D11 UMD State, Shaders & Queries (vc7umd_state.cpp)
 *
 * Implements:
 *   - Shaders: CreateVertexShader, CreatePixelShader, CreateComputeShader,
 *     CreateGeometryShader (+ StreamOutput clean FL 9_3 rejection), DestroyShader
 *     via Vc7V3dWrapD3d11TokensToDxbc + two-tier BLAKE3 VC7_SHADER_CACHE
 *   - Pipeline States: InputLayout, BlendState (11.1/10.1/10.0), RasterizerState
 *     (2.0/11.1/10.0), DepthStencilState, Sampler (V3D 7.1 32B descriptor packing)
 *   - Queries: EVENT, TIMESTAMP (Vc7CmdTimestamp -> 64 KB cached QueryPoolBo),
 *     TIMESTAMPDISJOINT, OCCLUSION, OCCLUSIONPREDICATE
 *   - All IA/VS/PS/CS/GS/OM/RS state-binding DDIs (including SetConstantBuffers1
 *     pFirstConstant/pNumConstants byte ranges and dirty bitmask tracking)
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: MIT
 */

#include "vc7umd11.h"
#include <string.h>

#ifndef DXGI_DDI_ERR_WASSTILLDRAWING
#define DXGI_DDI_ERR_WASSTILLDRAWING ((HRESULT)0x887A000AL)
#endif

namespace {

static VC7_COMPARE_FUNC ConvertCompareFunc(D3D10_DDI_COMPARISON_FUNC Fn)
{
    switch (Fn) {
    case D3D10_DDI_COMPARISON_NEVER:         return VC7_CMP_NEVER;
    case D3D10_DDI_COMPARISON_LESS:          return VC7_CMP_LESS;
    case D3D10_DDI_COMPARISON_EQUAL:         return VC7_CMP_EQUAL;
    case D3D10_DDI_COMPARISON_LESS_EQUAL:    return VC7_CMP_LEQUAL;
    case D3D10_DDI_COMPARISON_GREATER:       return VC7_CMP_GREATER;
    case D3D10_DDI_COMPARISON_NOT_EQUAL:     return VC7_CMP_NOTEQUAL;
    case D3D10_DDI_COMPARISON_GREATER_EQUAL: return VC7_CMP_GEQUAL;
    case D3D10_DDI_COMPARISON_ALWAYS:        return VC7_CMP_ALWAYS;
    default:                                 return VC7_CMP_ALWAYS;
    }
}

static VC7_STENCIL_OP ConvertStencilOp(D3D10_DDI_STENCIL_OP Op)
{
    switch (Op) {
    case D3D10_DDI_STENCIL_OP_KEEP:     return VC7_SOP_KEEP;
    case D3D10_DDI_STENCIL_OP_ZERO:     return VC7_SOP_ZERO;
    case D3D10_DDI_STENCIL_OP_REPLACE:  return VC7_SOP_REPLACE;
    case D3D10_DDI_STENCIL_OP_INCR_SAT: return VC7_SOP_INCR_SAT;
    case D3D10_DDI_STENCIL_OP_DECR_SAT: return VC7_SOP_DECR_SAT;
    case D3D10_DDI_STENCIL_OP_INVERT:   return VC7_SOP_INVERT;
    case D3D10_DDI_STENCIL_OP_INCR:     return VC7_SOP_INCR;
    case D3D10_DDI_STENCIL_OP_DECR:     return VC7_SOP_DECR;
    default:                            return VC7_SOP_KEEP;
    }
}

static VC7_BLEND_FACTOR ConvertBlendFactor(D3D10_DDI_BLEND Blend)
{
    switch (Blend) {
    case D3D10_DDI_BLEND_ZERO:             return VC7_BF_ZERO;
    case D3D10_DDI_BLEND_ONE:              return VC7_BF_ONE;
    case D3D10_DDI_BLEND_SRC_COLOR:        return VC7_BF_SRC_COLOR;
    case D3D10_DDI_BLEND_INV_SRC_COLOR:    return VC7_BF_INV_SRC_COLOR;
    case D3D10_DDI_BLEND_SRC_ALPHA:        return VC7_BF_SRC_ALPHA;
    case D3D10_DDI_BLEND_INV_SRC_ALPHA:    return VC7_BF_INV_SRC_ALPHA;
    case D3D10_DDI_BLEND_DEST_ALPHA:       return VC7_BF_DST_ALPHA;
    case D3D10_DDI_BLEND_INV_DEST_ALPHA:   return VC7_BF_INV_DST_ALPHA;
    case D3D10_DDI_BLEND_DEST_COLOR:       return VC7_BF_DST_COLOR;
    case D3D10_DDI_BLEND_INV_DEST_COLOR:   return VC7_BF_INV_DST_COLOR;
    case D3D10_DDI_BLEND_SRC_ALPHASAT:     return VC7_BF_SRC_ALPHA_SAT;
    case D3D10_DDI_BLEND_BLEND_FACTOR:     return VC7_BF_CONST_COLOR;
    case D3D10_DDI_BLEND_INVBLEND_FACTOR:  return VC7_BF_INV_CONST_COLOR;
    case D3D10_DDI_BLEND_ALPHA_FACTOR:     return VC7_BF_CONST_ALPHA;
    case D3D10_DDI_BLEND_INVALPHA_FACTOR:  return VC7_BF_INV_CONST_ALPHA;
    case D3D10_DDI_BLEND_SRC1_COLOR:       return VC7_BF_SRC1_COLOR;
    case D3D10_DDI_BLEND_INV_SRC1_COLOR:   return VC7_BF_INV_SRC1_COLOR;
    case D3D10_DDI_BLEND_SRC1_ALPHA:       return VC7_BF_SRC1_ALPHA;
    case D3D10_DDI_BLEND_INV_SRC1_ALPHA:   return VC7_BF_INV_SRC1_ALPHA;
    default:                               return VC7_BF_ONE;
    }
}

static VC7_BLEND_OP ConvertBlendOp(D3D10_DDI_BLEND_OP Op)
{
    switch (Op) {
    case D3D10_DDI_BLEND_OP_ADD:          return VC7_BOP_ADD;
    case D3D10_DDI_BLEND_OP_SUBTRACT:     return VC7_BOP_SUB;
    case D3D10_DDI_BLEND_OP_REV_SUBTRACT: return VC7_BOP_REV_SUB;
    case D3D10_DDI_BLEND_OP_MIN:          return VC7_BOP_MIN;
    case D3D10_DDI_BLEND_OP_MAX:          return VC7_BOP_MAX;
    default:                              return VC7_BOP_ADD;
    }
}

static VC7_CULL_MODE ConvertCullMode(D3D10_DDI_CULL_MODE Mode)
{
    switch (Mode) {
    case D3D10_DDI_CULL_FRONT: return VC7_CULL_FRONT;
    case D3D10_DDI_CULL_BACK:  return VC7_CULL_BACK;
    case D3D10_DDI_CULL_NONE:
    default:                   return VC7_CULL_NONE;
    }
}

static VC7_WRAP_MODE ConvertAddressMode(D3D10_DDI_TEXTURE_ADDRESS_MODE Mode)
{
    switch (Mode) {
    case D3D10_DDI_TEXTURE_ADDRESS_WRAP:       return VC7_WRAP_REPEAT;
    case D3D10_DDI_TEXTURE_ADDRESS_MIRROR:     return VC7_WRAP_MIRROR;
    case D3D10_DDI_TEXTURE_ADDRESS_CLAMP:      return VC7_WRAP_CLAMP;
    case D3D10_DDI_TEXTURE_ADDRESS_BORDER:     return VC7_WRAP_BORDER;
    case D3D10_DDI_TEXTURE_ADDRESS_MIRRORONCE: return VC7_WRAP_MIRROR_ONCE;
    default:                                   return VC7_WRAP_CLAMP;
    }
}

static INT32 AllocQuerySlot(VC7_UMD_DEVICE *Dev)
{
    if (!Dev || !Dev->QueryPoolBo.CpuPtr) {
        return -1;
    }
    AcquireSRWLockExclusive(&Dev->QueryLock);
    INT32 found = -1;
    const UINT32 wordCount = VC7_UMD_QUERY_SLOT_COUNT / 64u;
    for (UINT32 w = 0u; w < wordCount; ++w) {
        UINT64 bits = Dev->QuerySlotBitmap[w];
        if (bits != ~0ull) {
            for (UINT32 b = 0u; b < 64u; ++b) {
                if ((bits & (1ull << b)) == 0ull) {
                    Dev->QuerySlotBitmap[w] = bits | (1ull << b);
                    found = (INT32)(w * 64u + b);
                    break;
                }
            }
            if (found >= 0) {
                break;
            }
        }
    }
    ReleaseSRWLockExclusive(&Dev->QueryLock);
    return found;
}

static void FreeQuerySlot(VC7_UMD_DEVICE *Dev, INT32 Slot)
{
    if (!Dev || Slot < 0 || (UINT32)Slot >= VC7_UMD_QUERY_SLOT_COUNT) {
        return;
    }
    AcquireSRWLockExclusive(&Dev->QueryLock);
    UINT32 w = (UINT32)Slot / 64u;
    UINT32 b = (UINT32)Slot % 64u;
    Dev->QuerySlotBitmap[w] &= ~(1ull << b);
    ReleaseSRWLockExclusive(&Dev->QueryLock);
}

static VC7_QUERY_SLOT_DATA *GetQuerySlotCpu(VC7_UMD_DEVICE *Dev, INT32 Slot)
{
    if (!Dev || !Dev->QueryPoolBo.CpuPtr || Slot < 0 || (UINT32)Slot >= VC7_UMD_QUERY_SLOT_COUNT) {
        return NULL;
    }
    return (VC7_QUERY_SLOT_DATA *)((UINT8 *)Dev->QueryPoolBo.CpuPtr +
                                   (SIZE_T)(UINT32)Slot * VC7_UMD_QUERY_SLOT_BYTES);
}

static UINT64 GetQuerySlotGpuVa(VC7_UMD_DEVICE *Dev, INT32 Slot)
{
    if (!Dev || !Dev->QueryPoolBo.GpuVa || Slot < 0 || (UINT32)Slot >= VC7_UMD_QUERY_SLOT_COUNT) {
        return 0ull;
    }
    return Dev->QueryPoolBo.GpuVa + (UINT64)(UINT32)Slot * VC7_UMD_QUERY_SLOT_BYTES;
}

static void ConvertSigEntries11_1(
    const D3D11_1DDIARG_SIGNATURE_ENTRY2 *Src,
    UINT Count,
    VC7_D3D11_SIG_ENTRY *Dst,
    UINT MaxDst)
{
    UINT n = (Count < MaxDst) ? Count : MaxDst;
    for (UINT i = 0u; i < n; ++i) {
        Dst[i].SystemValue           = (uint32_t)Src[i].SystemValue;
        Dst[i].Register              = Src[i].Register;
        Dst[i].Mask                  = Src[i].Mask;
        Dst[i].RegisterComponentType = (uint8_t)Src[i].RegisterComponentType;
        Dst[i].MinPrecision          = (uint8_t)Src[i].MinPrecision;
        Dst[i].Reserved              = 0u;
    }
}

static void ConvertSigEntries10(
    const D3D10DDIARG_SIGNATURE_ENTRY *Src,
    UINT Count,
    VC7_D3D11_SIG_ENTRY *Dst,
    UINT MaxDst)
{
    UINT n = (Count < MaxDst) ? Count : MaxDst;
    for (UINT i = 0u; i < n; ++i) {
        Dst[i].SystemValue           = (uint32_t)Src[i].SystemValue;
        Dst[i].Register              = Src[i].Register;
        Dst[i].Mask                  = Src[i].Mask;
        Dst[i].RegisterComponentType = 3u; /* FLOAT default in D3D10 DDI */
        Dst[i].MinPrecision          = 0u;
        Dst[i].Reserved              = 0u;
    }
}

static void CreateGraphicsShaderCommon(
    VC7_UMD_DEVICE *Dev,
    VC7_SHADER_STAGE Stage,
    CONST UINT *pCode,
    const VC7_D3D11_SIG_ENTRY *InSig,
    UINT InCount,
    const VC7_D3D11_SIG_ENTRY *OutSig,
    UINT OutCount,
    D3D10DDI_HSHADER hShader)
{
    VC7_UMD_SHADER *sh = (VC7_UMD_SHADER *)hShader.pDrvPrivate;
    if (!Dev || Dev->Magic != VC7_UMD_DEVICE_MAGIC || !sh || !pCode || pCode[1] < 2u) {
        Vc7UmdSetError(Dev, E_INVALIDARG);
        return;
    }

    memset(sh, 0, sizeof(*sh));
    sh->Magic = VC7_UMD_SHADER_MAGIC;
    sh->Stage = Stage;

    UINT32 dwordCount = pCode[1];
    if (!Vc7V3dWrapD3d11TokensToDxbc(
            pCode, dwordCount,
            InSig, InCount,
            OutSig, OutCount,
            &sh->DxbcBytes, &sh->DxbcSize)) {
        Vc7UmdSetError(Dev, E_INVALIDARG);
        return;
    }

    /* Pre-translate & validate via L1 BLAKE3 DXBC->SPIR-V cache */
    UINT32 stageTag = (Stage == Vc7ShaderStageVertex)   ? 0x53563756u
                    : (Stage == Vc7ShaderStageGeometry) ? 0x47533756u
                                                        : 0x53463756u;
    const UINT32 *spirvWords = NULL;
    UINT32 wordCount = 0u;
    char errBuf[256] = { 0 };
    const BOOL traceStage   = Dev->TraceEnabled;
    const UINT64 prevMisses = traceStage ? Dev->ShaderCache.Stats.StageMisses : 0ull;
    const LONGLONG tStage0  = traceStage ? Vc7UmdTraceQpcNow() : 0LL;
    if (!Vc7UmdShaderCacheGetOrTranslateDxbcEx(
            Dev->Adapter, &Dev->ShaderCache, stageTag,
            sh->DxbcBytes, sh->DxbcSize,
            &sh->StageKey, &spirvWords, &wordCount,
            errBuf, sizeof(errBuf))) {
        Vc7V3dFreeBuffer(sh->DxbcBytes);
        sh->DxbcBytes = NULL;
        sh->DxbcSize  = 0u;
        Vc7UmdSetError(Dev, E_INVALIDARG);
        return;
    }

    if (Stage == Vc7ShaderStageGeometry) {
        PVC7_V3D_COMPILER comp = Dev->Adapter ? Vc7UmdAdapterGetCompiler(Dev->Adapter) : NULL;
        if (comp && !Vc7V3dValidateGeometrySpirv(comp, spirvWords, wordCount, "main", errBuf, sizeof(errBuf))) {
            Vc7V3dFreeBuffer(sh->DxbcBytes);
            sh->DxbcBytes = NULL;
            sh->DxbcSize  = 0u;
            Vc7UmdSetError(Dev, E_INVALIDARG);
            return;
        }
    }
    if (traceStage && Dev->ShaderCache.Stats.StageMisses > prevMisses) {
        Vc7UmdTraceAddShaderCompileTicks(Dev, Vc7UmdTraceQpcNow() - tStage0, FALSE);
    }

    sh->SpirvWords         = spirvWords;
    sh->SpirvWordCount     = wordCount;
    sh->StageKeyValid      = TRUE;
    sh->UsesTypedUavImages = (Stage == Vc7ShaderStagePixel &&
                              Vc7V3dSpirvUsesStorageImages(spirvWords, wordCount)) ? TRUE : FALSE;
    sh->Valid              = TRUE;
}

static void SetStageConstantBuffersCommon(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_STAGE_BINDINGS *Stage,
    UINT StartSlot,
    UINT NumBuffers,
    CONST D3D10DDI_HRESOURCE *phBuffers,
    CONST UINT *pFirstConstant,
    CONST UINT *pNumConstants)
{
    if (!Dev || Dev->Magic != VC7_UMD_DEVICE_MAGIC || !Stage) {
        return;
    }
    BOOL changed = FALSE;
    for (UINT i = 0u; i < NumBuffers; ++i) {
        UINT slot = StartSlot + i;
        if (slot >= VC7_UMD_MAX_CB_SLOTS) {
            break;
        }
        VC7_UMD_RESOURCE *res = phBuffers ? (VC7_UMD_RESOURCE *)phBuffers[i].pDrvPrivate : NULL;
        if (res && res->Magic != VC7_UMD_RESOURCE_MAGIC) {
            res = NULL;
        }
        UINT32 newOff = 0u;
        UINT32 newSz  = 0u;
        if (res) {
            /* D3D11.1 constants are 16-byte float4 vectors */
            UINT32 firstConst = pFirstConstant ? pFirstConstant[i] : 0u;
            UINT32 numConsts  = pNumConstants  ? pNumConstants[i]  : 0u;
            newOff = (firstConst <= 4096u) ? (firstConst * 16u) : (UINT32)res->SizeBytes;
            newSz  = (numConsts > 0u)
                ? ((numConsts <= 4096u) ? (numConsts * 16u) : (UINT32)res->SizeBytes)
                : (UINT32)res->SizeBytes;
        }
        if (Stage->Cb[slot] != res ||
            Stage->CbOffsetBytes[slot] != newOff ||
            Stage->CbSizeBytes[slot] != newSz) {
            Stage->Cb[slot]            = res;
            Stage->CbOffsetBytes[slot] = newOff;
            Stage->CbSizeBytes[slot]   = newSz;
            changed                    = TRUE;
        }
    }
    if (changed && Stage != &Dev->State.CsStage) {
        Dev->DirtyFlags |= VC7_DIRTY_CB;
    }
}

static void SetStageShaderResourcesCommon(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_STAGE_BINDINGS *Stage,
    UINT Offset,
    UINT NumViews,
    CONST D3D10DDI_HSHADERRESOURCEVIEW *phViews)
{
    if (!Dev || Dev->Magic != VC7_UMD_DEVICE_MAGIC || !Stage) {
        return;
    }
    BOOL changed = FALSE;
    for (UINT i = 0u; i < NumViews; ++i) {
        UINT slot = Offset + i;
        if (slot >= VC7_UMD_MAX_SRV_SLOTS) {
            break;
        }
        VC7_UMD_SRV *srv = phViews ? (VC7_UMD_SRV *)phViews[i].pDrvPrivate : NULL;
        if (srv && srv->Magic != VC7_UMD_SRV_MAGIC) {
            srv = NULL;
        }
        if (Stage->Srv[slot] != srv) {
            Stage->Srv[slot] = srv;
            changed          = TRUE;
            if (srv != NULL && (slot + 1u) > Stage->MaxSrvBoundPlus1) {
                Stage->MaxSrvBoundPlus1 = slot + 1u;
            }
        }
    }
    if (changed) {
        while (Stage->MaxSrvBoundPlus1 > 0u &&
               Stage->Srv[Stage->MaxSrvBoundPlus1 - 1u] == NULL) {
            Stage->MaxSrvBoundPlus1--;
        }
        if (Stage != &Dev->State.CsStage) {
            Dev->DirtyFlags |= VC7_DIRTY_SRV;
        }
    }
}

static void SetStageSamplersCommon(
    VC7_UMD_DEVICE *Dev,
    VC7_UMD_STAGE_BINDINGS *Stage,
    UINT Offset,
    UINT NumSamplers,
    CONST D3D10DDI_HSAMPLER *phSamplers)
{
    if (!Dev || Dev->Magic != VC7_UMD_DEVICE_MAGIC || !Stage) {
        return;
    }
    BOOL changed = FALSE;
    for (UINT i = 0u; i < NumSamplers; ++i) {
        UINT slot = Offset + i;
        if (slot >= VC7_UMD_MAX_SAMPLER_SLOTS) {
            break;
        }
        VC7_UMD_SAMPLER *samp = phSamplers ? (VC7_UMD_SAMPLER *)phSamplers[i].pDrvPrivate : NULL;
        if (samp && samp->Magic != VC7_UMD_SAMPLER_MAGIC) {
            samp = NULL;
        }
        if (Stage->Sampler[slot] != samp) {
            Stage->Sampler[slot] = samp;
            changed              = TRUE;
        }
    }
    if (changed && Stage != &Dev->State.CsStage) {
        Dev->DirtyFlags |= VC7_DIRTY_SAMPLER;
    }
}

static void CreateRasterizerCommon(
    VC7_UMD_DEVICE *Dev,
    D3D10_DDI_FILL_MODE FillMode,
    D3D10_DDI_CULL_MODE CullMode,
    BOOL FrontCounterClockwise,
    INT DepthBias,
    FLOAT DepthBiasClamp,
    FLOAT SlopeScaledDepthBias,
    BOOL DepthClipEnable,
    BOOL ScissorEnable,
    BOOL MultisampleEnable,
    BOOL AntialiasedLineEnable,
    D3D10DDI_HRASTERIZERSTATE hState)
{
    VC7_UMD_RASTERIZER_STATE *rs = (VC7_UMD_RASTERIZER_STATE *)hState.pDrvPrivate;
    if (!Dev || Dev->Magic != VC7_UMD_DEVICE_MAGIC || !rs) {
        Vc7UmdSetError(Dev, E_INVALIDARG);
        return;
    }

    memset(rs, 0, sizeof(*rs));
    rs->Magic                       = VC7_UMD_RAST_MAGIC;
    rs->State.CullMode              = ConvertCullMode(CullMode);
    rs->State.FrontCounterClockwise = FrontCounterClockwise ? true : false;
    rs->State.DepthClipEnable       = DepthClipEnable ? true : false;
    rs->State.Wireframe             = (FillMode == D3D10_DDI_FILL_WIREFRAME) ? true : false;
    rs->State.DepthBias             = (float)DepthBias;
    rs->State.SlopeScaledDepthBias  = SlopeScaledDepthBias;
    rs->State.DepthBiasClamp        = DepthBiasClamp;
    rs->State.MultisampleEnable     = MultisampleEnable ? true : false;
    rs->ScissorEnable               = ScissorEnable;
    rs->MultisampleEnable           = MultisampleEnable;
    rs->AntialiasedLineEnable       = AntialiasedLineEnable;
}

static void CreateQueryCommon(
    VC7_UMD_DEVICE *Dev,
    D3D10DDI_QUERY QueryType,
    UINT MiscFlags,
    D3D10DDI_HQUERY hQuery)
{
    VC7_UMD_QUERY *q = (VC7_UMD_QUERY *)hQuery.pDrvPrivate;
    if (!Dev || Dev->Magic != VC7_UMD_DEVICE_MAGIC || !q) {
        Vc7UmdSetError(Dev, E_INVALIDARG);
        return;
    }

    memset(q, 0, sizeof(*q));
    q->Magic     = VC7_UMD_QUERY_MAGIC;
    q->Type      = QueryType;
    q->MiscFlags = MiscFlags;
    q->PoolSlot  = -1;

    switch (QueryType) {
    case D3D10DDI_QUERY_TIMESTAMP:
    case D3D10DDI_QUERY_OCCLUSION:
    case D3D10DDI_QUERY_OCCLUSIONPREDICATE:
        q->PoolSlot = AllocQuerySlot(Dev);
        if (q->PoolSlot < 0) {
            q->Magic = 0u;
            Vc7UmdSetError(Dev, E_OUTOFMEMORY);
            return;
        }
        {
            VC7_QUERY_SLOT_DATA *slotCpu = GetQuerySlotCpu(Dev, q->PoolSlot);
            if (slotCpu) {
                memset(slotCpu, 0, sizeof(*slotCpu));
            }
        }
        break;
    default:
        break;
    }
}

static void UnlinkActiveOcclusionQuery(VC7_UMD_DEVICE *Dev, VC7_UMD_QUERY *Query)
{
    if (!Dev || !Query) {
        return;
    }
    VC7_UMD_QUERY **pp = &Dev->ActiveOcclusionHead;
    while (*pp) {
        if (*pp == Query) {
            *pp = Query->ActiveNext;
            Query->ActiveNext = NULL;
            return;
        }
        pp = &(*pp)->ActiveNext;
    }
}

#define VC7_MAX_STAGE_IO_SIG_ENTRIES 256u
#define VC7_STACK_STAGE_IO_SIG_CAP   32u

static void CreateGraphicsShader11_1WithSigs(
    VC7_UMD_DEVICE *Dev,
    VC7_SHADER_STAGE Stage,
    CONST UINT *pCode,
    CONST D3D11_1DDIARG_STAGE_IO_SIGNATURES *pSignatures,
    D3D10DDI_HSHADER hShader)
{
    VC7_D3D11_SIG_ENTRY inStack[VC7_STACK_STAGE_IO_SIG_CAP];
    VC7_D3D11_SIG_ENTRY outStack[VC7_STACK_STAGE_IO_SIG_CAP];
    VC7_D3D11_SIG_ENTRY *inHeap  = NULL;
    VC7_D3D11_SIG_ENTRY *outHeap = NULL;
    VC7_D3D11_SIG_ENTRY *inPtr   = inStack;
    VC7_D3D11_SIG_ENTRY *outPtr  = outStack;
    UINT inCount = 0u, outCount = 0u;

    if (pSignatures) {
        if (pSignatures->pInputSignature && pSignatures->NumInputSignatureEntries > 0u) {
            inCount = (pSignatures->NumInputSignatureEntries <= VC7_MAX_STAGE_IO_SIG_ENTRIES)
                ? pSignatures->NumInputSignatureEntries : VC7_MAX_STAGE_IO_SIG_ENTRIES;
            if (inCount > VC7_STACK_STAGE_IO_SIG_CAP) {
                inHeap = (VC7_D3D11_SIG_ENTRY *)HeapAlloc(
                    GetProcessHeap(), 0, (SIZE_T)inCount * sizeof(VC7_D3D11_SIG_ENTRY));
                if (!inHeap) {
                    Vc7UmdSetError(Dev, E_OUTOFMEMORY);
                    return;
                }
                inPtr = inHeap;
            }
            ConvertSigEntries11_1(pSignatures->pInputSignature, inCount, inPtr, inCount);
        }
        if (pSignatures->pOutputSignature && pSignatures->NumOutputSignatureEntries > 0u) {
            outCount = (pSignatures->NumOutputSignatureEntries <= VC7_MAX_STAGE_IO_SIG_ENTRIES)
                ? pSignatures->NumOutputSignatureEntries : VC7_MAX_STAGE_IO_SIG_ENTRIES;
            if (outCount > VC7_STACK_STAGE_IO_SIG_CAP) {
                outHeap = (VC7_D3D11_SIG_ENTRY *)HeapAlloc(
                    GetProcessHeap(), 0, (SIZE_T)outCount * sizeof(VC7_D3D11_SIG_ENTRY));
                if (!outHeap) {
                    if (inHeap) HeapFree(GetProcessHeap(), 0, inHeap);
                    Vc7UmdSetError(Dev, E_OUTOFMEMORY);
                    return;
                }
                outPtr = outHeap;
            }
            ConvertSigEntries11_1(pSignatures->pOutputSignature, outCount, outPtr, outCount);
        }
    }

    CreateGraphicsShaderCommon(Dev, Stage, pCode, inPtr, inCount, outPtr, outCount, hShader);
    if (outHeap) HeapFree(GetProcessHeap(), 0, outHeap);
    if (inHeap)  HeapFree(GetProcessHeap(), 0, inHeap);
}

static void CreateGraphicsShader10WithSigs(
    VC7_UMD_DEVICE *Dev,
    VC7_SHADER_STAGE Stage,
    CONST UINT *pCode,
    CONST D3D10DDIARG_STAGE_IO_SIGNATURES *pSignatures,
    D3D10DDI_HSHADER hShader)
{
    VC7_D3D11_SIG_ENTRY inStack[VC7_STACK_STAGE_IO_SIG_CAP];
    VC7_D3D11_SIG_ENTRY outStack[VC7_STACK_STAGE_IO_SIG_CAP];
    VC7_D3D11_SIG_ENTRY *inHeap  = NULL;
    VC7_D3D11_SIG_ENTRY *outHeap = NULL;
    VC7_D3D11_SIG_ENTRY *inPtr   = inStack;
    VC7_D3D11_SIG_ENTRY *outPtr  = outStack;
    UINT inCount = 0u, outCount = 0u;

    if (pSignatures) {
        if (pSignatures->pInputSignature && pSignatures->NumInputSignatureEntries > 0u) {
            inCount = (pSignatures->NumInputSignatureEntries <= VC7_MAX_STAGE_IO_SIG_ENTRIES)
                ? pSignatures->NumInputSignatureEntries : VC7_MAX_STAGE_IO_SIG_ENTRIES;
            if (inCount > VC7_STACK_STAGE_IO_SIG_CAP) {
                inHeap = (VC7_D3D11_SIG_ENTRY *)HeapAlloc(
                    GetProcessHeap(), 0, (SIZE_T)inCount * sizeof(VC7_D3D11_SIG_ENTRY));
                if (!inHeap) {
                    Vc7UmdSetError(Dev, E_OUTOFMEMORY);
                    return;
                }
                inPtr = inHeap;
            }
            ConvertSigEntries10(pSignatures->pInputSignature, inCount, inPtr, inCount);
        }
        if (pSignatures->pOutputSignature && pSignatures->NumOutputSignatureEntries > 0u) {
            outCount = (pSignatures->NumOutputSignatureEntries <= VC7_MAX_STAGE_IO_SIG_ENTRIES)
                ? pSignatures->NumOutputSignatureEntries : VC7_MAX_STAGE_IO_SIG_ENTRIES;
            if (outCount > VC7_STACK_STAGE_IO_SIG_CAP) {
                outHeap = (VC7_D3D11_SIG_ENTRY *)HeapAlloc(
                    GetProcessHeap(), 0, (SIZE_T)outCount * sizeof(VC7_D3D11_SIG_ENTRY));
                if (!outHeap) {
                    if (inHeap) HeapFree(GetProcessHeap(), 0, inHeap);
                    Vc7UmdSetError(Dev, E_OUTOFMEMORY);
                    return;
                }
                outPtr = outHeap;
            }
            ConvertSigEntries10(pSignatures->pOutputSignature, outCount, outPtr, outCount);
        }
    }

    CreateGraphicsShaderCommon(Dev, Stage, pCode, inPtr, inCount, outPtr, outCount, hShader);
    if (outHeap) HeapFree(GetProcessHeap(), 0, outHeap);
    if (inHeap)  HeapFree(GetProcessHeap(), 0, inHeap);
}

} /* anonymous namespace */

/* =========================================================================
 * Shader Creation & Destruction DDIs
 * ========================================================================= */

extern "C" SIZE_T APIENTRY Vc7CalcPrivateShaderSize11_1(
    D3D10DDI_HDEVICE hDevice, _In_reads_(pCode[1]) CONST UINT *pCode,
    _In_ CONST D3D11_1DDIARG_STAGE_IO_SIGNATURES *pSignatures)
{
    (void)hDevice; (void)pCode; (void)pSignatures;
    return sizeof(VC7_UMD_SHADER);
}

extern "C" SIZE_T APIENTRY Vc7CalcPrivateShaderSize10(
    D3D10DDI_HDEVICE hDevice, _In_reads_(pCode[1]) CONST UINT *pCode,
    _In_ CONST D3D10DDIARG_STAGE_IO_SIGNATURES *pSignatures)
{
    (void)hDevice; (void)pCode; (void)pSignatures;
    return sizeof(VC7_UMD_SHADER);
}

extern "C" VOID APIENTRY Vc7CreateVertexShader11_1(
    D3D10DDI_HDEVICE hDevice, _In_reads_(pCode[1]) CONST UINT *pCode,
    D3D10DDI_HSHADER hShader, D3D10DDI_HRTSHADER hRTShader,
    _In_ CONST D3D11_1DDIARG_STAGE_IO_SIGNATURES *pSignatures)
{
    (void)hRTShader;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    CreateGraphicsShader11_1WithSigs(dev, Vc7ShaderStageVertex, pCode, pSignatures, hShader);
}

extern "C" VOID APIENTRY Vc7CreateVertexShader10(
    D3D10DDI_HDEVICE hDevice, _In_reads_(pCode[1]) CONST UINT *pCode,
    D3D10DDI_HSHADER hShader, D3D10DDI_HRTSHADER hRTShader,
    _In_ CONST D3D10DDIARG_STAGE_IO_SIGNATURES *pSignatures)
{
    (void)hRTShader;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    CreateGraphicsShader10WithSigs(dev, Vc7ShaderStageVertex, pCode, pSignatures, hShader);
}

extern "C" VOID APIENTRY Vc7CreatePixelShader11_1(
    D3D10DDI_HDEVICE hDevice, _In_reads_(pCode[1]) CONST UINT *pCode,
    D3D10DDI_HSHADER hShader, D3D10DDI_HRTSHADER hRTShader,
    _In_ CONST D3D11_1DDIARG_STAGE_IO_SIGNATURES *pSignatures)
{
    (void)hRTShader;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    CreateGraphicsShader11_1WithSigs(dev, Vc7ShaderStagePixel, pCode, pSignatures, hShader);
}

extern "C" VOID APIENTRY Vc7CreatePixelShader10(
    D3D10DDI_HDEVICE hDevice, _In_reads_(pCode[1]) CONST UINT *pCode,
    D3D10DDI_HSHADER hShader, D3D10DDI_HRTSHADER hRTShader,
    _In_ CONST D3D10DDIARG_STAGE_IO_SIGNATURES *pSignatures)
{
    (void)hRTShader;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    CreateGraphicsShader10WithSigs(dev, Vc7ShaderStagePixel, pCode, pSignatures, hShader);
}

extern "C" VOID APIENTRY Vc7CreateGeometryShader11_1(
    D3D10DDI_HDEVICE hDevice, _In_reads_(pCode[1]) CONST UINT *pCode,
    D3D10DDI_HSHADER hShader, D3D10DDI_HRTSHADER hRTShader,
    _In_ CONST D3D11_1DDIARG_STAGE_IO_SIGNATURES *pSignatures)
{
    (void)hRTShader;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_SHADER *sh = (VC7_UMD_SHADER *)hShader.pDrvPrivate;
    if (!pCode) {
        if (sh) {
            memset(sh, 0, sizeof(*sh));
            sh->Magic = VC7_UMD_SHADER_MAGIC;
            sh->Stage = Vc7ShaderStageGeometry;
        }
        return;
    }
    CreateGraphicsShader11_1WithSigs(dev, Vc7ShaderStageGeometry, pCode, pSignatures, hShader);
}

extern "C" VOID APIENTRY Vc7CreateGeometryShader10(
    D3D10DDI_HDEVICE hDevice, _In_reads_(pCode[1]) CONST UINT *pCode,
    D3D10DDI_HSHADER hShader, D3D10DDI_HRTSHADER hRTShader,
    _In_ CONST D3D10DDIARG_STAGE_IO_SIGNATURES *pSignatures)
{
    (void)hRTShader;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_SHADER *sh = (VC7_UMD_SHADER *)hShader.pDrvPrivate;
    if (!pCode) {
        if (sh) {
            memset(sh, 0, sizeof(*sh));
            sh->Magic = VC7_UMD_SHADER_MAGIC;
            sh->Stage = Vc7ShaderStageGeometry;
        }
        return;
    }
    CreateGraphicsShader10WithSigs(dev, Vc7ShaderStageGeometry, pCode, pSignatures, hShader);
}

extern "C" SIZE_T APIENTRY Vc7CalcPrivateGeometryShaderWithStreamOutput11_1(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11DDIARG_CREATEGEOMETRYSHADERWITHSTREAMOUTPUT *pCreate,
    _In_ CONST D3D11_1DDIARG_STAGE_IO_SIGNATURES *pSignatures)
{
    (void)hDevice; (void)pCreate; (void)pSignatures;
    return sizeof(VC7_UMD_SHADER);
}

extern "C" VOID APIENTRY Vc7CreateGeometryShaderWithStreamOutput11_1(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11DDIARG_CREATEGEOMETRYSHADERWITHSTREAMOUTPUT *pCreate,
    D3D10DDI_HSHADER hShader, D3D10DDI_HRTSHADER hRTShader,
    _In_ CONST D3D11_1DDIARG_STAGE_IO_SIGNATURES *pSignatures)
{
    const UINT *code = pCreate ? pCreate->pShaderCode : NULL;
    Vc7CreateGeometryShader11_1(hDevice, code, hShader, hRTShader, pSignatures);
}

extern "C" SIZE_T APIENTRY Vc7CalcPrivateGeometryShaderWithStreamOutput11(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11DDIARG_CREATEGEOMETRYSHADERWITHSTREAMOUTPUT *pCreate,
    _In_ CONST D3D10DDIARG_STAGE_IO_SIGNATURES *pSignatures)
{
    (void)hDevice; (void)pCreate; (void)pSignatures;
    return sizeof(VC7_UMD_SHADER);
}

extern "C" VOID APIENTRY Vc7CreateGeometryShaderWithStreamOutput11(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11DDIARG_CREATEGEOMETRYSHADERWITHSTREAMOUTPUT *pCreate,
    D3D10DDI_HSHADER hShader, D3D10DDI_HRTSHADER hRTShader,
    _In_ CONST D3D10DDIARG_STAGE_IO_SIGNATURES *pSignatures)
{
    const UINT *code = pCreate ? pCreate->pShaderCode : NULL;
    Vc7CreateGeometryShader10(hDevice, code, hShader, hRTShader, pSignatures);
}

extern "C" VOID APIENTRY Vc7CreateComputeShader(
    D3D10DDI_HDEVICE hDevice, _In_reads_(pCode[1]) CONST UINT *pCode,
    D3D10DDI_HSHADER hShader, D3D10DDI_HRTSHADER hRTShader)
{
    (void)hRTShader;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_SHADER *sh = (VC7_UMD_SHADER *)hShader.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC || !sh || !pCode || pCode[1] < 2u) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }

    memset(sh, 0, sizeof(*sh));
    sh->Magic = VC7_UMD_SHADER_MAGIC;
    sh->Stage = Vc7ShaderStageCompute;

    if (!Vc7V3dWrapD3d11TokensToDxbc(
            pCode, pCode[1], NULL, 0u, NULL, 0u,
            &sh->DxbcBytes, &sh->DxbcSize)) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }

    char errBuf[256] = { 0 };
    const BOOL traceStage   = dev->TraceEnabled;
    const UINT64 prevMisses = traceStage ? dev->ShaderCache.Stats.StageMisses : 0ull;
    const LONGLONG tStage0  = traceStage ? Vc7UmdTraceQpcNow() : 0LL;
    if (!Vc7UmdShaderCacheGetOrTranslateDxbcEx(
            dev->Adapter, &dev->ShaderCache, 0x53433756u,
            sh->DxbcBytes, sh->DxbcSize,
            &sh->StageKey, &sh->SpirvWords, &sh->SpirvWordCount,
            errBuf, sizeof(errBuf))) {
        Vc7V3dFreeBuffer(sh->DxbcBytes);
        sh->DxbcBytes = NULL;
        sh->DxbcSize  = 0u;
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }
    if (traceStage && dev->ShaderCache.Stats.StageMisses > prevMisses) {
        Vc7UmdTraceAddShaderCompileTicks(dev, Vc7UmdTraceQpcNow() - tStage0, FALSE);
    }
    sh->StageKeyValid      = TRUE;
    sh->UsesTypedUavImages = Vc7V3dSpirvUsesStorageImages(sh->SpirvWords, sh->SpirvWordCount)
                                 ? TRUE : FALSE;

    sh->CompiledCompute = Vc7UmdShaderCacheGetOrCompileComputeEx(
        dev, &sh->StageKey, sh->DxbcBytes, sh->DxbcSize,
        sh->SpirvWords, sh->SpirvWordCount, NULL, errBuf, sizeof(errBuf));
    if (!sh->CompiledCompute) {
        Vc7V3dFreeBuffer(sh->DxbcBytes);
        sh->DxbcBytes = NULL;
        sh->DxbcSize  = 0u;
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }

    sh->LastCompiledCompute = sh->CompiledCompute;
    sh->Valid = TRUE;
}

extern "C" VOID APIENTRY Vc7DestroyShader(D3D10DDI_HDEVICE hDevice, D3D10DDI_HSHADER hShader)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_SHADER *sh = (VC7_UMD_SHADER *)hShader.pDrvPrivate;
    if (!sh || sh->Magic != VC7_UMD_SHADER_MAGIC) {
        return;
    }
    if (dev && dev->Magic == VC7_UMD_DEVICE_MAGIC) {
        if (dev->LastCompiledVs == sh || dev->LastCompiledPs == sh || dev->LastCompiledGs == sh) {
            dev->LastCompiledVs   = NULL;
            dev->LastCompiledPs   = NULL;
            dev->LastCompiledGs   = NULL;
            dev->LastCompiledProg = NULL;
        }
        for (UINT32 vi = 0u; vi < VC7_UMD_VARIANT_CACHE_SIZE; ++vi) {
            VC7_SHADER_VARIANT_SLOT *vsSlot = &dev->VariantCache[vi];
            if (vsSlot->Prog != NULL &&
                (vsSlot->Vs == sh || vsSlot->Gs == sh || vsSlot->Ps == sh)) {
                vsSlot->Vs   = NULL;
                vsSlot->Gs   = NULL;
                vsSlot->Ps   = NULL;
                vsSlot->Prog = NULL;
            }
        }
        if (dev->State.Vs == sh) { dev->State.Vs = NULL; dev->DirtyFlags |= VC7_DIRTY_VS; }
        if (dev->State.Ps == sh) { dev->State.Ps = NULL; dev->DirtyFlags |= VC7_DIRTY_PS; }
        if (dev->State.Cs == sh) { dev->State.Cs = NULL; dev->DirtyFlags |= VC7_DIRTY_CS; }
        if (dev->State.Gs == sh) { dev->State.Gs = NULL; dev->DirtyFlags |= VC7_DIRTY_GS; }
    }
    if (sh->DxbcBytes) {
        Vc7V3dFreeBuffer(sh->DxbcBytes);
        sh->DxbcBytes = NULL;
        sh->DxbcSize  = 0u;
    }
    sh->SpirvWords          = NULL;
    sh->SpirvWordCount      = 0u;
    sh->CompiledCompute     = NULL;
    sh->LastCompiledCompute = NULL;
    sh->Valid               = FALSE;
    sh->Magic               = 0u;
}

/* =========================================================================
 * Input Layout, Blend, DepthStencil, Rasterizer & Sampler State DDIs
 * ========================================================================= */

extern "C" SIZE_T APIENTRY Vc7CalcPrivateElementLayoutSize(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10DDIARG_CREATEELEMENTLAYOUT *pCreate)
{
    (void)hDevice; (void)pCreate;
    return sizeof(VC7_UMD_ELEMENT_LAYOUT);
}

extern "C" VOID APIENTRY Vc7CreateElementLayout(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10DDIARG_CREATEELEMENTLAYOUT *pCreate,
    D3D10DDI_HELEMENTLAYOUT hLayout, D3D10DDI_HRTELEMENTLAYOUT hRTLayout)
{
    (void)hRTLayout;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_ELEMENT_LAYOUT *il = (VC7_UMD_ELEMENT_LAYOUT *)hLayout.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC || !il || !pCreate) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }

    memset(il, 0, sizeof(*il));
    il->Magic = VC7_UMD_LAYOUT_MAGIC;

    UINT count = pCreate->NumElements;
    if (count > VC7_MAX_VERTEX_ATTRIBS) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }
    if (count > 0u && !pCreate->pVertexElements) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }

    for (UINT i = 0u; i < count; ++i) {
        const D3D10DDIARG_INPUT_ELEMENT_DESC *src = &pCreate->pVertexElements[i];
        VC7_UMD_INPUT_ELEMENT *dst = &il->Elements[i];
        VC7_VERTEX_FORMAT vfmt = VC7_VFMT_R32G32B32A32_FLOAT;
        BOOL isBgra = FALSE;
        if (!Vc7UmdDxgiToVertexFormat(src->Format, &vfmt, &isBgra)) {
            Vc7UmdSetError(dev, E_INVALIDARG);
            return;
        }
        dst->InputSlot            = src->InputSlot;
        dst->AlignedByteOffset    = src->AlignedByteOffset;
        dst->DxgiFormat           = src->Format;
        dst->Vc7Format            = vfmt;
        dst->PerInstance          = (src->InputSlotClass == D3D10_DDI_INPUT_PER_INSTANCE_DATA);
        dst->InstanceDataStepRate = dst->PerInstance ? src->InstanceDataStepRate : 0u;
        dst->InputRegister        = src->InputRegister;
        dst->IsBgra               = isBgra;
        if (isBgra && src->InputRegister < 32u) {
            il->VaSwapRbMask |= (1u << src->InputRegister);
        }
    }
    il->NumElements = count;
}

extern "C" VOID APIENTRY Vc7DestroyElementLayout(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HELEMENTLAYOUT hLayout)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_ELEMENT_LAYOUT *il = (VC7_UMD_ELEMENT_LAYOUT *)hLayout.pDrvPrivate;
    if (il) {
        if (dev && dev->Magic == VC7_UMD_DEVICE_MAGIC && dev->State.InputLayout == il) {
            dev->State.InputLayout = NULL;
            dev->DirtyFlags |= VC7_DIRTY_LAYOUT;
        }
        il->Magic = 0u;
    }
}

extern "C" SIZE_T APIENTRY Vc7CalcPrivateBlendStateSize11_1(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11_1_DDI_BLEND_DESC *pDesc)
{
    (void)hDevice; (void)pDesc;
    return sizeof(VC7_UMD_BLEND_STATE);
}

extern "C" VOID APIENTRY Vc7CreateBlendState11_1(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11_1_DDI_BLEND_DESC *pDesc,
    D3D10DDI_HBLENDSTATE hState, D3D10DDI_HRTBLENDSTATE hRTState)
{
    (void)hRTState;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_BLEND_STATE *bs = (VC7_UMD_BLEND_STATE *)hState.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC || !bs || !pDesc) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }

    memset(bs, 0, sizeof(*bs));
    bs->Magic                  = VC7_UMD_BLEND_MAGIC;
    bs->AlphaToCoverageEnable  = pDesc->AlphaToCoverageEnable;
    bs->IndependentBlendEnable = pDesc->IndependentBlendEnable;

    for (UINT i = 0u; i < VC7_UMD_MAX_RTVS; ++i) {
        UINT srcIdx = pDesc->IndependentBlendEnable ? i : 0u;
        const D3D11_1_DDI_RENDER_TARGET_BLEND_DESC *src = &pDesc->RenderTarget[srcIdx];
        VC7_BLEND_STATE *dst = &bs->Rt[i];
        dst->Enabled   = src->BlendEnable ? true : false;
        dst->ColorOp   = ConvertBlendOp(src->BlendOp);
        dst->SrcColor  = ConvertBlendFactor(src->SrcBlend);
        dst->DstColor  = ConvertBlendFactor(src->DestBlend);
        dst->AlphaOp   = ConvertBlendOp(src->BlendOpAlpha);
        dst->SrcAlpha  = ConvertBlendFactor(src->SrcBlendAlpha);
        dst->DstAlpha  = ConvertBlendFactor(src->DestBlendAlpha);
        dst->WriteMask = src->RenderTargetWriteMask & 0xFu;
    }
}

extern "C" SIZE_T APIENTRY Vc7CalcPrivateBlendStateSize10_1(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10_1_DDI_BLEND_DESC *pDesc)
{
    (void)hDevice; (void)pDesc;
    return sizeof(VC7_UMD_BLEND_STATE);
}

extern "C" VOID APIENTRY Vc7CreateBlendState10_1(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10_1_DDI_BLEND_DESC *pDesc,
    D3D10DDI_HBLENDSTATE hState, D3D10DDI_HRTBLENDSTATE hRTState)
{
    (void)hRTState;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_BLEND_STATE *bs = (VC7_UMD_BLEND_STATE *)hState.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC || !bs || !pDesc) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }

    memset(bs, 0, sizeof(*bs));
    bs->Magic                  = VC7_UMD_BLEND_MAGIC;
    bs->AlphaToCoverageEnable  = pDesc->AlphaToCoverageEnable;
    bs->IndependentBlendEnable = pDesc->IndependentBlendEnable;

    for (UINT i = 0u; i < VC7_UMD_MAX_RTVS; ++i) {
        UINT srcIdx = pDesc->IndependentBlendEnable ? i : 0u;
        const D3D10_DDI_RENDER_TARGET_BLEND_DESC1 *src = &pDesc->RenderTarget[srcIdx];
        VC7_BLEND_STATE *dst = &bs->Rt[i];
        dst->Enabled   = src->BlendEnable ? true : false;
        dst->ColorOp   = ConvertBlendOp(src->BlendOp);
        dst->SrcColor  = ConvertBlendFactor(src->SrcBlend);
        dst->DstColor  = ConvertBlendFactor(src->DestBlend);
        dst->AlphaOp   = ConvertBlendOp(src->BlendOpAlpha);
        dst->SrcAlpha  = ConvertBlendFactor(src->SrcBlendAlpha);
        dst->DstAlpha  = ConvertBlendFactor(src->DestBlendAlpha);
        dst->WriteMask = src->RenderTargetWriteMask & 0xFu;
    }
}

extern "C" SIZE_T APIENTRY Vc7CalcPrivateBlendStateSize10(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10_DDI_BLEND_DESC *pDesc)
{
    (void)hDevice; (void)pDesc;
    return sizeof(VC7_UMD_BLEND_STATE);
}

extern "C" VOID APIENTRY Vc7CreateBlendState10(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10_DDI_BLEND_DESC *pDesc,
    D3D10DDI_HBLENDSTATE hState, D3D10DDI_HRTBLENDSTATE hRTState)
{
    (void)hRTState;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_BLEND_STATE *bs = (VC7_UMD_BLEND_STATE *)hState.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC || !bs || !pDesc) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }

    memset(bs, 0, sizeof(*bs));
    bs->Magic                  = VC7_UMD_BLEND_MAGIC;
    bs->AlphaToCoverageEnable  = pDesc->AlphaToCoverageEnable;
    bs->IndependentBlendEnable = FALSE;

    for (UINT i = 0u; i < VC7_UMD_MAX_RTVS; ++i) {
        VC7_BLEND_STATE *dst = &bs->Rt[i];
        dst->Enabled   = pDesc->BlendEnable[i] ? true : false;
        dst->ColorOp   = ConvertBlendOp(pDesc->BlendOp);
        dst->SrcColor  = ConvertBlendFactor(pDesc->SrcBlend);
        dst->DstColor  = ConvertBlendFactor(pDesc->DestBlend);
        dst->AlphaOp   = ConvertBlendOp(pDesc->BlendOpAlpha);
        dst->SrcAlpha  = ConvertBlendFactor(pDesc->SrcBlendAlpha);
        dst->DstAlpha  = ConvertBlendFactor(pDesc->DestBlendAlpha);
        dst->WriteMask = pDesc->RenderTargetWriteMask[i] & 0xFu;
    }
}

extern "C" VOID APIENTRY Vc7DestroyBlendState(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HBLENDSTATE hState)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_BLEND_STATE *bs = (VC7_UMD_BLEND_STATE *)hState.pDrvPrivate;
    if (bs) {
        if (dev && dev->Magic == VC7_UMD_DEVICE_MAGIC && dev->State.BlendState == bs) {
            dev->State.BlendState = NULL;
            dev->DirtyFlags |= VC7_DIRTY_BLEND;
        }
        bs->Magic = 0u;
    }
}

extern "C" SIZE_T APIENTRY Vc7CalcPrivateDepthStencilStateSize(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10_DDI_DEPTH_STENCIL_DESC *pDesc)
{
    (void)hDevice; (void)pDesc;
    return sizeof(VC7_UMD_DEPTH_STENCIL_STATE);
}

extern "C" VOID APIENTRY Vc7CreateDepthStencilState(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10_DDI_DEPTH_STENCIL_DESC *pDesc,
    D3D10DDI_HDEPTHSTENCILSTATE hState, D3D10DDI_HRTDEPTHSTENCILSTATE hRTState)
{
    (void)hRTState;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_DEPTH_STENCIL_STATE *ds = (VC7_UMD_DEPTH_STENCIL_STATE *)hState.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC || !ds || !pDesc) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }

    memset(ds, 0, sizeof(*ds));
    ds->Magic                  = VC7_UMD_DEPTH_MAGIC;
    ds->State.DepthTestEnable  = pDesc->DepthEnable ? true : false;
    ds->State.DepthWriteEnable = (pDesc->DepthEnable && pDesc->DepthWriteMask != D3D10_DDI_DEPTH_WRITE_MASK_ZERO)
        ? true : false;
    ds->State.DepthFunc        = ConvertCompareFunc(pDesc->DepthFunc);
    ds->State.StencilEnable    = pDesc->StencilEnable ? true : false;
    ds->State.StencilReadMask  = pDesc->StencilReadMask;
    ds->State.StencilWriteMask = pDesc->StencilWriteMask;
    ds->State.Front.FailOp      = ConvertStencilOp(pDesc->FrontFace.StencilFailOp);
    ds->State.Front.DepthFailOp = ConvertStencilOp(pDesc->FrontFace.StencilDepthFailOp);
    ds->State.Front.PassOp      = ConvertStencilOp(pDesc->FrontFace.StencilPassOp);
    ds->State.Front.Func        = ConvertCompareFunc(pDesc->FrontFace.StencilFunc);
    ds->State.Back.FailOp       = ConvertStencilOp(pDesc->BackFace.StencilFailOp);
    ds->State.Back.DepthFailOp  = ConvertStencilOp(pDesc->BackFace.StencilDepthFailOp);
    ds->State.Back.PassOp       = ConvertStencilOp(pDesc->BackFace.StencilPassOp);
    ds->State.Back.Func         = ConvertCompareFunc(pDesc->BackFace.StencilFunc);
}

extern "C" VOID APIENTRY Vc7DestroyDepthStencilState(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HDEPTHSTENCILSTATE hState)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_DEPTH_STENCIL_STATE *ds = (VC7_UMD_DEPTH_STENCIL_STATE *)hState.pDrvPrivate;
    if (ds) {
        if (dev && dev->Magic == VC7_UMD_DEVICE_MAGIC && dev->State.DepthStencilState == ds) {
            dev->State.DepthStencilState = NULL;
            dev->DirtyFlags |= VC7_DIRTY_DEPTH_STENCIL;
        }
        ds->Magic = 0u;
    }
}

extern "C" SIZE_T APIENTRY Vc7CalcPrivateRasterizerStateSize20(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3DWDDM2_0DDI_RASTERIZER_DESC *pDesc)
{
    (void)hDevice; (void)pDesc;
    return sizeof(VC7_UMD_RASTERIZER_STATE);
}

extern "C" VOID APIENTRY Vc7CreateRasterizerState20(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3DWDDM2_0DDI_RASTERIZER_DESC *pDesc,
    D3D10DDI_HRASTERIZERSTATE hState, D3D10DDI_HRTRASTERIZERSTATE hRTState)
{
    (void)hRTState;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!pDesc) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }
    CreateRasterizerCommon(
        dev, pDesc->FillMode, pDesc->CullMode, pDesc->FrontCounterClockwise,
        pDesc->DepthBias, pDesc->DepthBiasClamp, pDesc->SlopeScaledDepthBias,
        pDesc->DepthClipEnable, pDesc->ScissorEnable, pDesc->MultisampleEnable,
        pDesc->AntialiasedLineEnable, hState);
}

extern "C" SIZE_T APIENTRY Vc7CalcPrivateRasterizerStateSize11_1(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11_1_DDI_RASTERIZER_DESC *pDesc)
{
    (void)hDevice; (void)pDesc;
    return sizeof(VC7_UMD_RASTERIZER_STATE);
}

extern "C" VOID APIENTRY Vc7CreateRasterizerState11_1(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D11_1_DDI_RASTERIZER_DESC *pDesc,
    D3D10DDI_HRASTERIZERSTATE hState, D3D10DDI_HRTRASTERIZERSTATE hRTState)
{
    (void)hRTState;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!pDesc) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }
    CreateRasterizerCommon(
        dev, pDesc->FillMode, pDesc->CullMode, pDesc->FrontCounterClockwise,
        pDesc->DepthBias, pDesc->DepthBiasClamp, pDesc->SlopeScaledDepthBias,
        pDesc->DepthClipEnable, pDesc->ScissorEnable, pDesc->MultisampleEnable,
        pDesc->AntialiasedLineEnable, hState);
}

extern "C" SIZE_T APIENTRY Vc7CalcPrivateRasterizerStateSize10(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10_DDI_RASTERIZER_DESC *pDesc)
{
    (void)hDevice; (void)pDesc;
    return sizeof(VC7_UMD_RASTERIZER_STATE);
}

extern "C" VOID APIENTRY Vc7CreateRasterizerState10(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10_DDI_RASTERIZER_DESC *pDesc,
    D3D10DDI_HRASTERIZERSTATE hState, D3D10DDI_HRTRASTERIZERSTATE hRTState)
{
    (void)hRTState;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!pDesc) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }
    CreateRasterizerCommon(
        dev, pDesc->FillMode, pDesc->CullMode, pDesc->FrontCounterClockwise,
        pDesc->DepthBias, pDesc->DepthBiasClamp, pDesc->SlopeScaledDepthBias,
        pDesc->DepthClipEnable, pDesc->ScissorEnable, pDesc->MultisampleEnable,
        pDesc->AntialiasedLineEnable, hState);
}

extern "C" VOID APIENTRY Vc7DestroyRasterizerState(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRASTERIZERSTATE hState)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_RASTERIZER_STATE *rs = (VC7_UMD_RASTERIZER_STATE *)hState.pDrvPrivate;
    if (rs) {
        if (dev && dev->Magic == VC7_UMD_DEVICE_MAGIC && dev->State.RasterizerState == rs) {
            dev->State.RasterizerState = NULL;
            dev->DirtyFlags |= VC7_DIRTY_RASTER;
        }
        rs->Magic = 0u;
    }
}

extern "C" SIZE_T APIENTRY Vc7CalcPrivateSamplerSize(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10_DDI_SAMPLER_DESC *pDesc)
{
    (void)hDevice; (void)pDesc;
    return sizeof(VC7_UMD_SAMPLER);
}

extern "C" VOID APIENTRY Vc7CreateSampler(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10_DDI_SAMPLER_DESC *pDesc,
    D3D10DDI_HSAMPLER hSampler, D3D10DDI_HRTSAMPLER hRTSampler)
{
    (void)hRTSampler;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_SAMPLER *s = (VC7_UMD_SAMPLER *)hSampler.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC || !s || !pDesc) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }

    memset(s, 0, sizeof(*s));
    s->Magic = VC7_UMD_SAMPLER_MAGIC;

    UINT f = (UINT)pDesc->Filter;
    BOOL mipLinear     = ((f & 0x03u) != 0u);
    BOOL magLinear     = (((f >> 2) & 0x03u) != 0u);
    BOOL minLinear     = (((f >> 4) & 0x03u) != 0u);
    BOOL isAniso       = ((f & 0x40u) != 0u);
    BOOL compareEnable = (((f >> 7) & 0x03u) == 1u);

    s->MagNearest    = !magLinear;
    s->MinNearest    = !minLinear;
    s->MipNearest    = !mipLinear;
    s->CompareEnable = compareEnable;
    s->MaxAnisotropy = isAniso ? ((pDesc->MaxAnisotropy > 1u) ? pDesc->MaxAnisotropy : 1u) : 1u;

    (void)Vc7V3dPackSamplerState71Ex(
        s->MagNearest ? true : false,
        s->MinNearest ? true : false,
        s->MipNearest ? true : false,
        ConvertAddressMode(pDesc->AddressU),
        ConvertAddressMode(pDesc->AddressV),
        ConvertAddressMode(pDesc->AddressW),
        pDesc->MinLOD,
        pDesc->MaxLOD,
        pDesc->MipLODBias,
        s->MaxAnisotropy,
        compareEnable ? true : false,
        ConvertCompareFunc(pDesc->ComparisonFunc),
        pDesc->BorderColor,
        s->SamplerStateBytes);
}

extern "C" VOID APIENTRY Vc7DestroySampler(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HSAMPLER hSampler)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_SAMPLER *s = (VC7_UMD_SAMPLER *)hSampler.pDrvPrivate;
    if (s) {
        if (dev && dev->Magic == VC7_UMD_DEVICE_MAGIC) {
            VC7_UMD_STAGE_BINDINGS *stages[4] = {
                &dev->State.VsStage, &dev->State.PsStage,
                &dev->State.CsStage, &dev->State.GsStage
            };
            BOOL wasBound = FALSE;
            for (UINT st = 0u; st < 4u; ++st) {
                for (UINT i = 0u; i < VC7_UMD_MAX_SAMPLER_SLOTS; ++i) {
                    if (stages[st]->Sampler[i] == s) {
                        stages[st]->Sampler[i] = NULL;
                        wasBound = TRUE;
                    }
                }
            }
            if (wasBound) {
                dev->DirtyFlags |= VC7_DIRTY_SAMPLER;
            }
        }
        s->Magic = 0u;
    }
}

/* =========================================================================
 * Query DDIs (EVENT, TIMESTAMP, TIMESTAMPDISJOINT, OCCLUSION)
 * ========================================================================= */

extern "C" SIZE_T APIENTRY Vc7CalcPrivateQuerySize20(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3DWDDM2_0DDIARG_CREATEQUERY *pCreate)
{
    (void)hDevice; (void)pCreate;
    return sizeof(VC7_UMD_QUERY);
}

extern "C" VOID APIENTRY Vc7CreateQuery20(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3DWDDM2_0DDIARG_CREATEQUERY *pCreate,
    D3D10DDI_HQUERY hQuery, D3D10DDI_HRTQUERY hRTQuery)
{
    (void)hRTQuery;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!pCreate) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }
    CreateQueryCommon(dev, pCreate->Query, pCreate->MiscFlags, hQuery);
}

extern "C" SIZE_T APIENTRY Vc7CalcPrivateQuerySize10(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10DDIARG_CREATEQUERY *pCreate)
{
    (void)hDevice; (void)pCreate;
    return sizeof(VC7_UMD_QUERY);
}

extern "C" VOID APIENTRY Vc7CreateQuery10(
    D3D10DDI_HDEVICE hDevice, _In_ CONST D3D10DDIARG_CREATEQUERY *pCreate,
    D3D10DDI_HQUERY hQuery, D3D10DDI_HRTQUERY hRTQuery)
{
    (void)hRTQuery;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!pCreate) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }
    CreateQueryCommon(dev, pCreate->Query, pCreate->MiscFlags, hQuery);
}

extern "C" VOID APIENTRY Vc7DestroyQuery(D3D10DDI_HDEVICE hDevice, D3D10DDI_HQUERY hQuery)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_QUERY *q = (VC7_UMD_QUERY *)hQuery.pDrvPrivate;
    if (!q || q->Magic != VC7_UMD_QUERY_MAGIC) {
        return;
    }
    if (dev && dev->Magic == VC7_UMD_DEVICE_MAGIC) {
        UnlinkActiveOcclusionQuery(dev, q);
        if (dev->State.PredicateQuery == q) {
            dev->State.PredicateQuery = NULL;
            dev->State.PredicateValue = FALSE;
        }
        if (q->PoolSlot >= 0) {
            if (!dev->DeviceLost && q->TargetFenceValue > 0ull) {
                BOOL retired = (dev->pFenceCpuVa &&
                                *(volatile UINT64 *)dev->pFenceCpuVa >= q->TargetFenceValue);
                if (!retired) {
                    if (q->TargetFenceValue > dev->NextFenceValue) {
                        (void)Vc7UmdEndPass(dev);
                        Vc7UmdFlushAllPendingClears(dev);
                        if (dev->RingInitialized && dev->Ring[dev->CurRingSlot].PacketCount > 0u) {
                            (void)Vc7UmdFlushCommandStream(dev, FALSE);
                        }
                        if (q->TargetFenceValue > dev->NextFenceValue) {
                            q->TargetFenceValue = dev->NextFenceValue;
                        }
                    }
                    if (q->TargetFenceValue > 0ull &&
                        (!dev->pFenceCpuVa ||
                         *(volatile UINT64 *)dev->pFenceCpuVa < q->TargetFenceValue)) {
                        (void)Vc7UmdWaitFenceValue(dev, q->TargetFenceValue);
                    }
                }
            }
            FreeQuerySlot(dev, q->PoolSlot);
            q->PoolSlot = -1;
        }
    }
    q->Magic = 0u;
}

extern "C" VOID APIENTRY Vc7QueryBegin(D3D10DDI_HDEVICE hDevice, D3D10DDI_HQUERY hQuery)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_QUERY *q = (VC7_UMD_QUERY *)hQuery.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC || !q || q->Magic != VC7_UMD_QUERY_MAGIC) {
        return;
    }
    q->Active    = TRUE;
    q->Ended     = FALSE;
    q->PollCount = 0u;
    q->Disjoint  = dev->DeviceLost;

    VC7_QUERY_SLOT_DATA *slotCpu = GetQuerySlotCpu(dev, q->PoolSlot);
    if (slotCpu) {
        slotCpu->OcclusionSamples = 0ull;
    }
    if (q->Type == D3D10DDI_QUERY_OCCLUSION || q->Type == D3D10DDI_QUERY_OCCLUSIONPREDICATE) {
        UnlinkActiveOcclusionQuery(dev, q);
        q->ActiveNext = dev->ActiveOcclusionHead;
        dev->ActiveOcclusionHead = q;
    }
}

extern "C" VOID APIENTRY Vc7QueryEnd(D3D10DDI_HDEVICE hDevice, D3D10DDI_HQUERY hQuery)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_QUERY *q = (VC7_UMD_QUERY *)hQuery.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC || !q || q->Magic != VC7_UMD_QUERY_MAGIC) {
        return;
    }

    UnlinkActiveOcclusionQuery(dev, q);
    q->Active    = FALSE;
    q->Ended     = TRUE;
    q->PollCount = 0u;

    switch (q->Type) {
    case D3D10DDI_QUERY_EVENT: {
        /* Keep ActivePass open across mid-frame D3D11_QUERY_EVENT markers (such as Chromium's
         * GL_COMMANDS_COMPLETED_CHROMIUM command-buffer slice fences) so a single WebGL frame
         * stays inside one V3D TBDR render pass instead of forcing multiple full-screen tile
         * buffer DRAM stores/loads per frame. */
        BOOL hasPending = dev->ActivePass.Active ||
                          (dev->PendingClearCount > 0u) ||
                          (dev->RingInitialized && dev->Ring[dev->CurRingSlot].PacketCount > 0u);
        q->TargetFenceValue = hasPending ? (dev->NextFenceValue + 1ull) : dev->NextFenceValue;
        break;
    }

    case D3D10DDI_QUERY_TIMESTAMPDISJOINT: {
        /* Keep ActivePass open across D3D11_QUERY_TIMESTAMP_DISJOINT slices (Frequency is constant
         * 54 MHz QPF and Disjoint tracks DeviceLost), avoiding mid-frame TBDR pass splits and extra
         * kernel command submissions in Chromium/ANGLE and DWM. */
        BOOL hasPending = dev->ActivePass.Active ||
                          (dev->PendingClearCount > 0u) ||
                          (dev->RingInitialized && dev->Ring[dev->CurRingSlot].PacketCount > 0u);
        q->TargetFenceValue = hasPending ? (dev->NextFenceValue + 1ull) : dev->NextFenceValue;
        if (dev->DeviceLost) {
            q->Disjoint = TRUE;
        }
        break;
    }

    case D3D10DDI_QUERY_TIMESTAMP: {
        (void)Vc7UmdEndPass(dev);
        Vc7UmdFlushAllPendingClears(dev);
        UINT64 slotGpuVa = GetQuerySlotGpuVa(dev, q->PoolSlot);
        if (dev->RingInitialized && slotGpuVa != 0ull) {
            VC7_CMD_PACKET pkt;
            memset(&pkt, 0, sizeof(pkt));
            pkt.Opcode                     = Vc7CmdTimestamp;
            pkt.Flags                      = (dev->QueryPoolBo.Tier == Vc7TierCachedReadback) ? VC7_CMD_FLAG_DST_CACHED : 0u;
            pkt.SizeBytes                  = sizeof(VC7_CMD_PACKET);
            pkt.u.Timestamp.DstGpuVa       = slotGpuVa;
            pkt.u.Timestamp.FrequencyGpuVa = slotGpuVa + sizeof(UINT64);
            if (SUCCEEDED(Vc7UmdAppendPacket(dev, &pkt))) {
                (void)Vc7UmdFlushCommandStream(dev, FALSE);
            }
        }
        q->TargetFenceValue = dev->NextFenceValue;
        if (dev->DeviceLost) {
            q->Disjoint = TRUE;
        }
        break;
    }

    case D3D10DDI_QUERY_OCCLUSION:
    case D3D10DDI_QUERY_OCCLUSIONPREDICATE:
    default:
        (void)Vc7UmdEndPass(dev);
        Vc7UmdFlushAllPendingClears(dev);
        if (dev->RingInitialized && dev->Ring[dev->CurRingSlot].PacketCount > 0u) {
            (void)Vc7UmdFlushCommandStream(dev, FALSE);
        }
        q->TargetFenceValue = dev->NextFenceValue;
        break;
    }
}

extern "C" VOID APIENTRY Vc7QueryGetData(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HQUERY hQuery,
    _Out_writes_bytes_all_opt_(DataSize) VOID *pData, UINT DataSize, UINT Flags)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_UMD_QUERY *q = (VC7_UMD_QUERY *)hQuery.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC || !q || q->Magic != VC7_UMD_QUERY_MAGIC) {
        Vc7UmdSetError(dev, E_INVALIDARG);
        return;
    }

    BOOL ready = (q->TargetFenceValue == 0ull) ||
                 (dev->pFenceCpuVa && *(volatile UINT64 *)dev->pFenceCpuVa >= q->TargetFenceValue);
    if (!ready) {
        UINT32 polls = ++q->PollCount;
        BOOL unsubmitted = (q->TargetFenceValue > dev->NextFenceValue);
        if (((Flags & D3D10_DDI_GET_DATA_DO_NOT_FLUSH) == 0u) ||
            (unsubmitted && polls >= 8u)) {
            (void)Vc7UmdEndPass(dev);
            Vc7UmdFlushAllPendingClears(dev);
            if (dev->RingInitialized && dev->Ring[dev->CurRingSlot].PacketCount > 0u) {
                (void)Vc7UmdFlushCommandStream(dev, FALSE);
            }
            if (!dev->ActivePass.Active &&
                dev->PendingClearCount == 0u &&
                (!dev->RingInitialized || dev->Ring[dev->CurRingSlot].PacketCount == 0u) &&
                q->TargetFenceValue > dev->NextFenceValue) {
                q->TargetFenceValue = dev->NextFenceValue;
            }
        }
        ready = (q->TargetFenceValue == 0ull) ||
                (dev->pFenceCpuVa && *(volatile UINT64 *)dev->pFenceCpuVa >= q->TargetFenceValue);
        if (!ready && polls >= 16u) {
            const LONGLONG tYield0 = dev->TraceEnabled ? Vc7UmdTraceQpcNow() : 0LL;
            Vc7UmdYieldShortWait(dev);
            if (dev->TraceEnabled) {
                Vc7UmdTraceAddReadbackWaitTicks(dev, Vc7UmdTraceQpcNow() - tYield0);
            }
            ready = (q->TargetFenceValue == 0ull) ||
                    (dev->pFenceCpuVa && *(volatile UINT64 *)dev->pFenceCpuVa >= q->TargetFenceValue);
        }
        if (!ready) {
            Vc7UmdSetError(dev, DXGI_DDI_ERR_WASSTILLDRAWING);
            return;
        }
    }

    if (!pData || DataSize == 0u) {
        return;
    }

    VC7_QUERY_SLOT_DATA *slotCpu = GetQuerySlotCpu(dev, q->PoolSlot);
    switch (q->Type) {
    case D3D10DDI_QUERY_EVENT: {
        BOOL val = TRUE;
        SIZE_T copySz = (DataSize < sizeof(val)) ? DataSize : sizeof(val);
        memcpy(pData, &val, copySz);
        break;
    }

    case D3D10DDI_QUERY_TIMESTAMP: {
        UINT64 ts = slotCpu ? *(volatile UINT64 *)&slotCpu->Timestamp : 0ull;
        SIZE_T copySz = (DataSize < sizeof(ts)) ? DataSize : sizeof(ts);
        memcpy(pData, &ts, copySz);
        break;
    }

    case D3D10DDI_QUERY_TIMESTAMPDISJOINT: {
        D3D10_DDI_QUERY_DATA_TIMESTAMP_DISJOINT dj;
        memset(&dj, 0, sizeof(dj));
        UINT64 freq = slotCpu ? *(volatile UINT64 *)&slotCpu->Frequency : 0ull;
        if (freq == 0ull) {
            LARGE_INTEGER qpf;
            if (QueryPerformanceFrequency(&qpf)) {
                freq = (UINT64)qpf.QuadPart;
            }
        }
        dj.Frequency = freq;
        dj.Disjoint  = (q->Disjoint || dev->DeviceLost) ? TRUE : FALSE;
        SIZE_T copySz = (DataSize < sizeof(dj)) ? DataSize : sizeof(dj);
        memcpy(pData, &dj, copySz);
        break;
    }

    case D3D10DDI_QUERY_OCCLUSION: {
        UINT64 samples = slotCpu ? *(volatile UINT64 *)&slotCpu->OcclusionSamples : 0ull;
        SIZE_T copySz = (DataSize < sizeof(samples)) ? DataSize : sizeof(samples);
        memcpy(pData, &samples, copySz);
        break;
    }

    case D3D10DDI_QUERY_OCCLUSIONPREDICATE: {
        UINT64 samples = slotCpu ? *(volatile UINT64 *)&slotCpu->OcclusionSamples : 0ull;
        BOOL passed = (samples != 0ull) ? TRUE : FALSE;
        SIZE_T copySz = (DataSize < sizeof(passed)) ? DataSize : sizeof(passed);
        memcpy(pData, &passed, copySz);
        break;
    }

    default:
        memset(pData, 0, DataSize);
        break;
    }
}

/* =========================================================================
 * Pipeline State-Binding DDIs
 * ========================================================================= */

extern "C" VOID APIENTRY Vc7IaSetInputLayout(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HELEMENTLAYOUT hLayout)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC) {
        return;
    }
    VC7_UMD_ELEMENT_LAYOUT *il = (VC7_UMD_ELEMENT_LAYOUT *)hLayout.pDrvPrivate;
    if (il && il->Magic != VC7_UMD_LAYOUT_MAGIC) {
        il = NULL;
    }
    if (dev->State.InputLayout == il) {
        return;
    }
    dev->State.InputLayout = il;
    dev->DirtyFlags |= VC7_DIRTY_LAYOUT;
}

extern "C" VOID APIENTRY Vc7IaSetVertexBuffers(
    D3D10DDI_HDEVICE hDevice, UINT StartBuffer, UINT NumBuffers,
    _In_reads_(NumBuffers) CONST D3D10DDI_HRESOURCE *phBuffers,
    _In_reads_(NumBuffers) CONST UINT *pStrides,
    _In_reads_(NumBuffers) CONST UINT *pOffsets)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC) {
        return;
    }
    BOOL changed = FALSE;
    for (UINT i = 0u; i < NumBuffers; ++i) {
        UINT slot = StartBuffer + i;
        if (slot >= VC7_UMD_MAX_VB_SLOTS) {
            break;
        }
        VC7_UMD_RESOURCE *res = phBuffers ? (VC7_UMD_RESOURCE *)phBuffers[i].pDrvPrivate : NULL;
        if (res && res->Magic != VC7_UMD_RESOURCE_MAGIC) {
            res = NULL;
        }
        UINT stride = pStrides ? pStrides[i] : 0u;
        UINT offset = pOffsets ? pOffsets[i] : 0u;
        if (dev->State.VertexBuffers[slot] != res ||
            dev->State.VbStrides[slot] != stride ||
            dev->State.VbOffsets[slot] != offset) {
            dev->State.VertexBuffers[slot] = res;
            dev->State.VbStrides[slot]     = stride;
            dev->State.VbOffsets[slot]     = offset;
            changed                        = TRUE;
        }
    }
    if (changed) {
        dev->DirtyFlags |= VC7_DIRTY_VB;
    }
}

extern "C" VOID APIENTRY Vc7IaSetIndexBuffer(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRESOURCE hBuffer, DXGI_FORMAT Format, UINT Offset)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC) {
        return;
    }
    VC7_UMD_RESOURCE *res = (VC7_UMD_RESOURCE *)hBuffer.pDrvPrivate;
    if (res && res->Magic != VC7_UMD_RESOURCE_MAGIC) {
        res = NULL;
    }
    if (dev->State.IndexBuffer == res &&
        dev->State.IndexFormat == Format &&
        dev->State.IndexOffsetBytes == Offset) {
        return;
    }
    dev->State.IndexBuffer      = res;
    dev->State.IndexFormat      = Format;
    dev->State.IndexOffsetBytes = Offset;
    dev->DirtyFlags |= VC7_DIRTY_IB;
}

extern "C" VOID APIENTRY Vc7IaSetTopology(
    D3D10DDI_HDEVICE hDevice, D3D10_DDI_PRIMITIVE_TOPOLOGY Topology)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC) {
        return;
    }
    if (dev->State.Topology == Topology) {
        return;
    }
    dev->State.Topology = Topology;
    dev->DirtyFlags |= VC7_DIRTY_TOPOLOGY;
}

extern "C" VOID APIENTRY Vc7VsSetShader(D3D10DDI_HDEVICE hDevice, D3D10DDI_HSHADER hShader)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC) { return; }
    VC7_UMD_SHADER *sh = (VC7_UMD_SHADER *)hShader.pDrvPrivate;
    VC7_UMD_SHADER *resolved = (sh && sh->Magic == VC7_UMD_SHADER_MAGIC) ? sh : NULL;
    if (dev->State.Vs == resolved) { return; }
    dev->State.Vs = resolved;
    dev->DirtyFlags |= VC7_DIRTY_VS;
}

extern "C" VOID APIENTRY Vc7PsSetShader(D3D10DDI_HDEVICE hDevice, D3D10DDI_HSHADER hShader)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC) { return; }
    VC7_UMD_SHADER *sh = (VC7_UMD_SHADER *)hShader.pDrvPrivate;
    VC7_UMD_SHADER *resolved = (sh && sh->Magic == VC7_UMD_SHADER_MAGIC) ? sh : NULL;
    if (dev->State.Ps == resolved) { return; }
    dev->State.Ps = resolved;
    dev->DirtyFlags |= VC7_DIRTY_PS;
}

extern "C" VOID APIENTRY Vc7CsSetShader(D3D10DDI_HDEVICE hDevice, D3D10DDI_HSHADER hShader)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC) { return; }
    VC7_UMD_SHADER *sh = (VC7_UMD_SHADER *)hShader.pDrvPrivate;
    VC7_UMD_SHADER *resolved = (sh && sh->Magic == VC7_UMD_SHADER_MAGIC) ? sh : NULL;
    if (dev->State.Cs == resolved) { return; }
    dev->State.Cs = resolved;
    dev->DirtyFlags |= VC7_DIRTY_CS;
}

extern "C" VOID APIENTRY Vc7GsSetShader(D3D10DDI_HDEVICE hDevice, D3D10DDI_HSHADER hShader)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC) { return; }
    VC7_UMD_SHADER *sh = (VC7_UMD_SHADER *)hShader.pDrvPrivate;
    VC7_UMD_SHADER *resolved = (sh && sh->Magic == VC7_UMD_SHADER_MAGIC) ? sh : NULL;
    if (dev->State.Gs == resolved) { return; }
    dev->State.Gs = resolved;
    dev->DirtyFlags |= VC7_DIRTY_GS;
}

extern "C" VOID APIENTRY Vc7VsSetShaderWithIfaces(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HSHADER hShader, UINT NumClassInstances,
    _In_reads_(NumClassInstances) CONST UINT *pIfaces,
    _In_reads_(NumClassInstances) CONST D3D11DDIARG_POINTERDATA *pPointerData)
{
    (void)NumClassInstances; (void)pIfaces; (void)pPointerData;
    Vc7VsSetShader(hDevice, hShader);
}

extern "C" VOID APIENTRY Vc7PsSetShaderWithIfaces(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HSHADER hShader, UINT NumClassInstances,
    _In_reads_(NumClassInstances) CONST UINT *pIfaces,
    _In_reads_(NumClassInstances) CONST D3D11DDIARG_POINTERDATA *pPointerData)
{
    (void)NumClassInstances; (void)pIfaces; (void)pPointerData;
    Vc7PsSetShader(hDevice, hShader);
}

extern "C" VOID APIENTRY Vc7CsSetShaderWithIfaces(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HSHADER hShader, UINT NumClassInstances,
    _In_reads_(NumClassInstances) CONST UINT *pIfaces,
    _In_reads_(NumClassInstances) CONST D3D11DDIARG_POINTERDATA *pPointerData)
{
    (void)NumClassInstances; (void)pIfaces; (void)pPointerData;
    Vc7CsSetShader(hDevice, hShader);
}

extern "C" VOID APIENTRY Vc7GsSetShaderWithIfaces(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HSHADER hShader, UINT NumClassInstances,
    _In_reads_(NumClassInstances) CONST UINT *pIfaces,
    _In_reads_(NumClassInstances) CONST D3D11DDIARG_POINTERDATA *pPointerData)
{
    (void)NumClassInstances; (void)pIfaces; (void)pPointerData;
    Vc7GsSetShader(hDevice, hShader);
}

extern "C" VOID APIENTRY Vc7VsSetConstantBuffers11_1(
    D3D10DDI_HDEVICE hDevice, UINT StartSlot, UINT NumBuffers,
    _In_reads_(NumBuffers) CONST D3D10DDI_HRESOURCE *phBuffers,
    _In_reads_opt_(NumBuffers) CONST UINT *pFirstConstant,
    _In_reads_opt_(NumBuffers) CONST UINT *pNumConstants)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    SetStageConstantBuffersCommon(dev, dev ? &dev->State.VsStage : NULL,
                                  StartSlot, NumBuffers, phBuffers, pFirstConstant, pNumConstants);
}

extern "C" VOID APIENTRY Vc7PsSetConstantBuffers11_1(
    D3D10DDI_HDEVICE hDevice, UINT StartSlot, UINT NumBuffers,
    _In_reads_(NumBuffers) CONST D3D10DDI_HRESOURCE *phBuffers,
    _In_reads_opt_(NumBuffers) CONST UINT *pFirstConstant,
    _In_reads_opt_(NumBuffers) CONST UINT *pNumConstants)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    SetStageConstantBuffersCommon(dev, dev ? &dev->State.PsStage : NULL,
                                  StartSlot, NumBuffers, phBuffers, pFirstConstant, pNumConstants);
}

extern "C" VOID APIENTRY Vc7CsSetConstantBuffers11_1(
    D3D10DDI_HDEVICE hDevice, UINT StartSlot, UINT NumBuffers,
    _In_reads_(NumBuffers) CONST D3D10DDI_HRESOURCE *phBuffers,
    _In_reads_opt_(NumBuffers) CONST UINT *pFirstConstant,
    _In_reads_opt_(NumBuffers) CONST UINT *pNumConstants)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    SetStageConstantBuffersCommon(dev, dev ? &dev->State.CsStage : NULL,
                                  StartSlot, NumBuffers, phBuffers, pFirstConstant, pNumConstants);
}

extern "C" VOID APIENTRY Vc7GsSetConstantBuffers11_1(
    D3D10DDI_HDEVICE hDevice, UINT StartSlot, UINT NumBuffers,
    _In_reads_(NumBuffers) CONST D3D10DDI_HRESOURCE *phBuffers,
    _In_reads_opt_(NumBuffers) CONST UINT *pFirstConstant,
    _In_reads_opt_(NumBuffers) CONST UINT *pNumConstants)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    SetStageConstantBuffersCommon(dev, dev ? &dev->State.GsStage : NULL,
                                  StartSlot, NumBuffers, phBuffers, pFirstConstant, pNumConstants);
}

extern "C" VOID APIENTRY Vc7VsSetConstantBuffers10(
    D3D10DDI_HDEVICE hDevice, UINT StartSlot, UINT NumBuffers,
    _In_reads_(NumBuffers) CONST D3D10DDI_HRESOURCE *phBuffers)
{
    Vc7VsSetConstantBuffers11_1(hDevice, StartSlot, NumBuffers, phBuffers, NULL, NULL);
}

extern "C" VOID APIENTRY Vc7PsSetConstantBuffers10(
    D3D10DDI_HDEVICE hDevice, UINT StartSlot, UINT NumBuffers,
    _In_reads_(NumBuffers) CONST D3D10DDI_HRESOURCE *phBuffers)
{
    Vc7PsSetConstantBuffers11_1(hDevice, StartSlot, NumBuffers, phBuffers, NULL, NULL);
}

extern "C" VOID APIENTRY Vc7CsSetConstantBuffers10(
    D3D10DDI_HDEVICE hDevice, UINT StartSlot, UINT NumBuffers,
    _In_reads_(NumBuffers) CONST D3D10DDI_HRESOURCE *phBuffers)
{
    Vc7CsSetConstantBuffers11_1(hDevice, StartSlot, NumBuffers, phBuffers, NULL, NULL);
}

extern "C" VOID APIENTRY Vc7GsSetConstantBuffers10(
    D3D10DDI_HDEVICE hDevice, UINT StartSlot, UINT NumBuffers,
    _In_reads_(NumBuffers) CONST D3D10DDI_HRESOURCE *phBuffers)
{
    Vc7GsSetConstantBuffers11_1(hDevice, StartSlot, NumBuffers, phBuffers, NULL, NULL);
}

extern "C" VOID APIENTRY Vc7VsSetShaderResources(
    D3D10DDI_HDEVICE hDevice, UINT Offset, UINT NumViews,
    _In_reads_(NumViews) CONST D3D10DDI_HSHADERRESOURCEVIEW *phViews)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    SetStageShaderResourcesCommon(dev, dev ? &dev->State.VsStage : NULL, Offset, NumViews, phViews);
}

extern "C" VOID APIENTRY Vc7PsSetShaderResources(
    D3D10DDI_HDEVICE hDevice, UINT Offset, UINT NumViews,
    _In_reads_(NumViews) CONST D3D10DDI_HSHADERRESOURCEVIEW *phViews)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    SetStageShaderResourcesCommon(dev, dev ? &dev->State.PsStage : NULL, Offset, NumViews, phViews);
}

extern "C" VOID APIENTRY Vc7CsSetShaderResources(
    D3D10DDI_HDEVICE hDevice, UINT Offset, UINT NumViews,
    _In_reads_(NumViews) CONST D3D10DDI_HSHADERRESOURCEVIEW *phViews)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    SetStageShaderResourcesCommon(dev, dev ? &dev->State.CsStage : NULL, Offset, NumViews, phViews);
}

extern "C" VOID APIENTRY Vc7GsSetShaderResources(
    D3D10DDI_HDEVICE hDevice, UINT Offset, UINT NumViews,
    _In_reads_(NumViews) CONST D3D10DDI_HSHADERRESOURCEVIEW *phViews)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    SetStageShaderResourcesCommon(dev, dev ? &dev->State.GsStage : NULL, Offset, NumViews, phViews);
}

extern "C" VOID APIENTRY Vc7VsSetSamplers(
    D3D10DDI_HDEVICE hDevice, UINT Offset, UINT NumSamplers,
    _In_reads_(NumSamplers) CONST D3D10DDI_HSAMPLER *phSamplers)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    SetStageSamplersCommon(dev, dev ? &dev->State.VsStage : NULL, Offset, NumSamplers, phSamplers);
}

extern "C" VOID APIENTRY Vc7PsSetSamplers(
    D3D10DDI_HDEVICE hDevice, UINT Offset, UINT NumSamplers,
    _In_reads_(NumSamplers) CONST D3D10DDI_HSAMPLER *phSamplers)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    SetStageSamplersCommon(dev, dev ? &dev->State.PsStage : NULL, Offset, NumSamplers, phSamplers);
}

extern "C" VOID APIENTRY Vc7CsSetSamplers(
    D3D10DDI_HDEVICE hDevice, UINT Offset, UINT NumSamplers,
    _In_reads_(NumSamplers) CONST D3D10DDI_HSAMPLER *phSamplers)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    SetStageSamplersCommon(dev, dev ? &dev->State.CsStage : NULL, Offset, NumSamplers, phSamplers);
}

extern "C" VOID APIENTRY Vc7GsSetSamplers(
    D3D10DDI_HDEVICE hDevice, UINT Offset, UINT NumSamplers,
    _In_reads_(NumSamplers) CONST D3D10DDI_HSAMPLER *phSamplers)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    SetStageSamplersCommon(dev, dev ? &dev->State.GsStage : NULL, Offset, NumSamplers, phSamplers);
}

extern "C" VOID APIENTRY Vc7CsSetUnorderedAccessViews(
    D3D10DDI_HDEVICE hDevice, UINT Offset, UINT NumViews,
    _In_reads_(NumViews) CONST D3D11DDI_HUNORDEREDACCESSVIEW *phViews,
    _In_reads_(NumViews) CONST UINT *pUAVInitialCounts)
{
    (void)pUAVInitialCounts;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC) {
        return;
    }
    for (UINT i = 0u; i < NumViews; ++i) {
        UINT slot = Offset + i;
        if (slot >= VC7_UMD_MAX_UAV_SLOTS) {
            break;
        }
        VC7_UMD_UAV *uav = phViews ? (VC7_UMD_UAV *)phViews[i].pDrvPrivate : NULL;
        if (uav && uav->Magic != VC7_UMD_UAV_MAGIC) {
            uav = NULL;
        }
        dev->State.CsUavs[slot] = uav;
    }
}

extern "C" VOID APIENTRY Vc7SetRenderTargets11(
    D3D10DDI_HDEVICE hDevice,
    _In_reads_(NumRTVs) CONST D3D10DDI_HRENDERTARGETVIEW *phRTVs,
    UINT NumRTVs, UINT ClearSlots, D3D10DDI_HDEPTHSTENCILVIEW hDSV,
    _In_reads_(NumUAVs) CONST D3D11DDI_HUNORDEREDACCESSVIEW *phUAVs,
    _In_reads_(NumUAVs) CONST UINT *pUAVInitialCounts,
    UINT UAVIndex, UINT NumUAVs, UINT UAVFirsttoSet, UINT UAVNumberUpdated)
{
    (void)pUAVInitialCounts;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC) {
        return;
    }

    BOOL changed    = FALSE;
    BOOL uavChanged = FALSE;
    UINT boundRtvs  = (NumRTVs < VC7_UMD_MAX_RTVS) ? NumRTVs : VC7_UMD_MAX_RTVS;
    for (UINT i = 0u; i < boundRtvs; ++i) {
        VC7_UMD_RTV *rtv = phRTVs ? (VC7_UMD_RTV *)phRTVs[i].pDrvPrivate : NULL;
        if (rtv && rtv->Magic != VC7_UMD_RTV_MAGIC) {
            rtv = NULL;
        }
        if (dev->State.Rtvs[i] != rtv) {
            dev->State.Rtvs[i] = rtv;
            changed = TRUE;
        }
    }
    UINT clearEnd = boundRtvs + ClearSlots;
    if (clearEnd > VC7_UMD_MAX_RTVS) {
        clearEnd = VC7_UMD_MAX_RTVS;
    }
    for (UINT i = boundRtvs; i < clearEnd; ++i) {
        if (dev->State.Rtvs[i] != NULL) {
            dev->State.Rtvs[i] = NULL;
            changed = TRUE;
        }
    }
    UINT effNumRtvs = 0u;
    for (UINT i = 0u; i < VC7_UMD_MAX_RTVS; ++i) {
        if (dev->State.Rtvs[i] != NULL) {
            effNumRtvs = i + 1u;
        }
    }
    dev->State.NumRtvs = effNumRtvs;

    VC7_UMD_DSV *dsv = (VC7_UMD_DSV *)hDSV.pDrvPrivate;
    if (dsv && dsv->Magic != VC7_UMD_DSV_MAGIC) {
        dsv = NULL;
    }
    if (dev->State.Dsv != dsv) {
        dev->State.Dsv = dsv;
        changed = TRUE;
    }

    if (UAVNumberUpdated > 0u) {
        UINT rangeEnd = UAVFirsttoSet + UAVNumberUpdated;
        if (rangeEnd > VC7_UMD_MAX_UAV_SLOTS) {
            rangeEnd = VC7_UMD_MAX_UAV_SLOTS;
        }
        for (UINT slot = UAVFirsttoSet; slot < rangeEnd; ++slot) {
            if (slot < UAVIndex || slot >= (UAVIndex + NumUAVs)) {
                if (dev->State.OmUavs[slot] != NULL) {
                    dev->State.OmUavs[slot] = NULL;
                    uavChanged = TRUE;
                }
            }
        }
    }
    for (UINT i = 0u; i < NumUAVs; ++i) {
        UINT slot = UAVIndex + i;
        if (slot >= VC7_UMD_MAX_UAV_SLOTS) {
            break;
        }
        VC7_UMD_UAV *uav = phUAVs ? (VC7_UMD_UAV *)phUAVs[i].pDrvPrivate : NULL;
        if (uav && uav->Magic != VC7_UMD_UAV_MAGIC) {
            uav = NULL;
        }
        if (dev->State.OmUavs[slot] != uav) {
            dev->State.OmUavs[slot] = uav;
            uavChanged = TRUE;
        }
    }

    if (changed) {
        dev->DirtyFlags |= VC7_DIRTY_RT;
    }
    if (uavChanged) {
        dev->DirtyFlags |= (VC7_DIRTY_RT | VC7_DIRTY_UAV);
    }
}

extern "C" VOID APIENTRY Vc7SetRenderTargets10(
    D3D10DDI_HDEVICE hDevice,
    _In_reads_(NumRTVs) CONST D3D10DDI_HRENDERTARGETVIEW *phRTVs,
    UINT NumRTVs, UINT ClearSlots, D3D10DDI_HDEPTHSTENCILVIEW hDSV)
{
    Vc7SetRenderTargets11(hDevice, phRTVs, NumRTVs, ClearSlots, hDSV,
                          NULL, NULL, 0u, 0u, 0u, VC7_UMD_MAX_UAV_SLOTS);
}

static BOOL BlendFactorIsConst(VC7_BLEND_FACTOR Bf)
{
    return (Bf == VC7_BF_CONST_COLOR ||
            Bf == VC7_BF_INV_CONST_COLOR ||
            Bf == VC7_BF_CONST_ALPHA ||
            Bf == VC7_BF_INV_CONST_ALPHA) ? TRUE : FALSE;
}

static BOOL BlendStateUsesConstFactor(const VC7_UMD_BLEND_STATE *Bs)
{
    if (!Bs) {
        return FALSE;
    }
    UINT count = Bs->IndependentBlendEnable ? VC7_UMD_MAX_RTVS : 1u;
    for (UINT i = 0u; i < count; ++i) {
        if (!Bs->Rt[i].Enabled) {
            continue;
        }
        if (BlendFactorIsConst(Bs->Rt[i].SrcColor) ||
            BlendFactorIsConst(Bs->Rt[i].DstColor) ||
            BlendFactorIsConst(Bs->Rt[i].SrcAlpha) ||
            BlendFactorIsConst(Bs->Rt[i].DstAlpha)) {
            return TRUE;
        }
    }
    return FALSE;
}

extern "C" VOID APIENTRY Vc7SetBlendState(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HBLENDSTATE hState,
    CONST FLOAT BlendFactor[4], UINT SampleMask)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC) {
        return;
    }
    VC7_UMD_BLEND_STATE *bs = (VC7_UMD_BLEND_STATE *)hState.pDrvPrivate;
    if (bs && bs->Magic != VC7_UMD_BLEND_MAGIC) {
        bs = NULL;
    }
    const FLOAT defFactor[4] = { 1.0f, 1.0f, 1.0f, 1.0f };
    const FLOAT *srcFactor   = BlendFactor ? BlendFactor : defFactor;
    if (dev->State.BlendState == bs &&
        ((dev->State.SampleMask & 0xFu) == (SampleMask & 0xFu))) {
        BOOL factorSame = (memcmp(dev->State.BlendFactor, srcFactor, 4u * sizeof(FLOAT)) == 0);
        if (factorSame || !BlendStateUsesConstFactor(bs)) {
            if (!factorSame) {
                memcpy(dev->State.BlendFactor, srcFactor, 4u * sizeof(FLOAT));
            }
            dev->State.SampleMask = SampleMask;
            return;
        }
    }
    dev->State.BlendState = bs;
    memcpy(dev->State.BlendFactor, srcFactor, 4u * sizeof(FLOAT));
    dev->State.SampleMask = SampleMask;
    dev->DirtyFlags |= VC7_DIRTY_BLEND;
}

extern "C" VOID APIENTRY Vc7SetDepthStencilState(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HDEPTHSTENCILSTATE hState, UINT StencilRef)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC) {
        return;
    }
    VC7_UMD_DEPTH_STENCIL_STATE *ds = (VC7_UMD_DEPTH_STENCIL_STATE *)hState.pDrvPrivate;
    if (ds && ds->Magic != VC7_UMD_DEPTH_MAGIC) {
        ds = NULL;
    }
    UINT ref8 = StencilRef & 0xFFu;
    if (dev->State.DepthStencilState == ds) {
        if (dev->State.StencilRef == ref8) {
            return;
        }
        if (!ds || !ds->State.StencilEnable) {
            dev->State.StencilRef = ref8;
            return;
        }
    }
    dev->State.DepthStencilState = ds;
    dev->State.StencilRef        = ref8;
    dev->DirtyFlags |= VC7_DIRTY_DEPTH_STENCIL;
}

extern "C" VOID APIENTRY Vc7SetRasterizerState(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HRASTERIZERSTATE hState)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC) {
        return;
    }
    VC7_UMD_RASTERIZER_STATE *rs = (VC7_UMD_RASTERIZER_STATE *)hState.pDrvPrivate;
    if (rs && rs->Magic != VC7_UMD_RAST_MAGIC) {
        rs = NULL;
    }
    if (dev->State.RasterizerState == rs) {
        return;
    }
    dev->State.RasterizerState = rs;
    dev->DirtyFlags |= VC7_DIRTY_RASTER;
}

extern "C" VOID APIENTRY Vc7SetViewports(
    D3D10DDI_HDEVICE hDevice, UINT NumViewports, UINT ClearViewports,
    _In_reads_(NumViewports) CONST D3D10_DDI_VIEWPORT *pViewports)
{
    (void)ClearViewports;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC) {
        return;
    }
    UINT n = (NumViewports < VC7_UMD_MAX_VIEWPORTS) ? NumViewports : VC7_UMD_MAX_VIEWPORTS;
    if (dev->State.NumViewports == n &&
        (n == 0u || (pViewports && memcmp(dev->State.Viewports, pViewports, n * sizeof(D3D10_DDI_VIEWPORT)) == 0))) {
        return;
    }
    if (pViewports && n > 0u) {
        memcpy(dev->State.Viewports, pViewports, n * sizeof(D3D10_DDI_VIEWPORT));
    }
    if (n < VC7_UMD_MAX_VIEWPORTS) {
        memset(&dev->State.Viewports[n], 0, (VC7_UMD_MAX_VIEWPORTS - n) * sizeof(D3D10_DDI_VIEWPORT));
    }
    dev->State.NumViewports = n;
    dev->DirtyFlags |= VC7_DIRTY_VIEWPORT;
}

extern "C" VOID APIENTRY Vc7SetScissorRects(
    D3D10DDI_HDEVICE hDevice, UINT NumRects, UINT ClearRects,
    _In_reads_(NumRects) CONST D3D10_DDI_RECT *pRects)
{
    (void)ClearRects;
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC) {
        return;
    }
    UINT n = (NumRects < VC7_UMD_MAX_SCISSORS) ? NumRects : VC7_UMD_MAX_SCISSORS;
    if (dev->State.NumScissorRects == n &&
        (n == 0u || (pRects && memcmp(dev->State.ScissorRects, pRects, n * sizeof(D3D10_DDI_RECT)) == 0))) {
        return;
    }
    if (pRects && n > 0u) {
        memcpy(dev->State.ScissorRects, pRects, n * sizeof(D3D10_DDI_RECT));
    }
    if (n < VC7_UMD_MAX_SCISSORS) {
        memset(&dev->State.ScissorRects[n], 0, (VC7_UMD_MAX_SCISSORS - n) * sizeof(D3D10_DDI_RECT));
    }
    dev->State.NumScissorRects = n;
    dev->DirtyFlags |= VC7_DIRTY_SCISSOR;
}

extern "C" VOID APIENTRY Vc7SetPredication(
    D3D10DDI_HDEVICE hDevice, D3D10DDI_HQUERY hQuery, BOOL PredicateValue)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC) {
        return;
    }
    VC7_UMD_QUERY *q = (VC7_UMD_QUERY *)hQuery.pDrvPrivate;
    if (q && q->Magic != VC7_UMD_QUERY_MAGIC) {
        q = NULL;
    }
    dev->State.PredicateQuery = q;
    dev->State.PredicateValue = PredicateValue;
}
