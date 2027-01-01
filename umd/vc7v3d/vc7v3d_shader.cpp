/*
 * RasPutWin - V3D 7.1.6 Shader Compiler Pipeline (vc7v3d_shader.cpp)
 *
 * Implements:
 *   - D3D11 UMD unwrapped token + ISGN/OSGN -> DXBC container wrapper
 *   - DXBC -> SPIR-V via MIT doitsujin/dxbc-spirv (with deterministic set=0 slot map)
 *   - SPIR-V -> NIR (Mesa vtn) -> V3D 7.1 NIR lowering -> Broadcom v3d_compile (ver=71)
 *   - Flat CRC32-checked binary cache serialization for D3DWDDM2_2DDI ShaderCache
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: MIT
 */

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

#ifndef VC7_ENABLE_DEBUG_DUMPS
#define VC7_ENABLE_DEBUG_DUMPS 0
#endif

#include "vc7v3d.h"
#include "../../drivers/vc7km/vc7_abi.h"

#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <vector>
#include <string>
#include <algorithm>

/* dxbc-spirv (MIT) */
#include "dxbc/dxbc_container.h"
#include "dxbc/dxbc_converter.h"
#include "ir/ir_legalize.h"
#include "spirv/spirv_builder.h"
#include "spirv/spirv_mapping.h"

/* Mesa 26.3.2 (MIT) — headers provide their own extern "C" guards */
#include "vulkan/vulkan_core.h"
#include "util/ralloc.h"
#include "util/crc32.h"
#include "util/u_math.h"
#include "compiler/glsl_types.h"
#include "compiler/nir/nir.h"
#include "compiler/nir/nir_builder.h"
#include "compiler/spirv/nir_spirv.h"
#include "compiler/spirv/spirv_info.h"
#include "gallium/include/pipe/p_defines.h"
#include "util/format/u_format.h"
#include "broadcom/common/v3d_device_info.h"
#include "broadcom/common/v3d_limits.h"
#include "broadcom/common/v3d_util.h"
#if defined(VC7_ENABLE_DEBUG_DUMPS) && VC7_ENABLE_DEBUG_DUMPS
extern "C" {
#include "broadcom/qpu/qpu_disasm.h"
}
#endif
extern "C" {
#include "broadcom/compiler/v3d_compiler.h"
}

#define VC7_NIR_CACHE_SLOTS       64u
#define VC7_QPU_STAGE_CACHE_SLOTS 64u
#define VC7_NIR_CACHE_MAX_WORDS   65536u

struct Vc7StageMaps {
    uint8_t ImageFormats[VC7_MAX_UAVS];
    uint8_t UboSlot[VC7_MAX_CBVS];
    uint8_t UboCount;
    uint8_t TexSlot[VC7_MAX_SRVS];
    uint8_t TexCount;
    uint8_t SampSlot[VC7_MAX_SAMPLERS];
    uint8_t SampCount;
    uint8_t SsboSlot[VC7_MAX_SSBOS];
    uint8_t SsboCount;
    uint8_t ImgSlot[VC7_MAX_UAVS];
    uint8_t ImgCount;
    uint8_t UcpEnables;
};

struct Vc7PreparedNirEntry {
    void        *RallocCtx;
    nir_shader  *Nir;
    uint32_t    *SpirvCopy;
    uint32_t     WordCount;
    uint32_t     SpirvCrc32;
    uint64_t     LastUseTick;
    uint8_t      Stage;
    uint8_t      DualSourceBlend;
    uint8_t      AlphaOnlyMask;
    uint8_t      ImageFormats[VC7_MAX_UAVS];
    char         EntryName[32];
    Vc7StageMaps Maps;
};

enum Vc7QpuCacheKind : uint8_t {
    Vc7QpuKindNone  = 0,
    Vc7QpuKindFs    = 1,
    Vc7QpuKindVs    = 2,
    Vc7QpuKindCoord = 3
};

struct Vc7QpuStageCacheEntry {
    uint64_t             *Code;
    uint32_t              CodeBytes;
    struct v3d_prog_data *ProgData; /* ralloc-owned by v3d_compile; immutable once cached */
    uint32_t             *SpirvCopy;
    uint32_t              WordCount;
    uint32_t              SpirvCrc32;
    uint64_t              LastUseTick;
    Vc7QpuCacheKind       Kind;
    uint8_t               DualSourceBlend;
    uint8_t               AlphaOnlyMask;
    uint8_t               ImageFormats[VC7_MAX_UAVS];
    char                  EntryName[32];
    union {
        struct v3d_fs_key Fs;
        struct v3d_vs_key Vs;
    } Key;
    Vc7StageMaps          Maps;
};

struct _VC7_V3D_COMPILER {
    SRWLOCK Lock;
    struct v3d_device_info DevInfo;
    const struct v3d_compiler *Compiler;
    int NextProgramId;
    uint64_t NirCacheTick;
    Vc7PreparedNirEntry NirCache[VC7_NIR_CACHE_SLOTS];
    uint64_t QpuCacheTick;
    Vc7QpuStageCacheEntry QpuCache[VC7_QPU_STAGE_CACHE_SLOTS];
};

static void
SetErr(char *ErrBuf, size_t ErrBufSize, const char *Msg)
{
    if (ErrBuf != nullptr && ErrBufSize > 0) {
        snprintf(ErrBuf, ErrBufSize, "%s", Msg ? Msg : "unknown error");
    }
}

/* =========================================================================
 * Deterministic D3D11 -> SPIR-V Set 0 Resource Mapper for dxbc-spirv
 * ========================================================================= */

class Vc7ResourceMapping final : public dxbc_spv::spirv::ResourceMapping {
public:
    dxbc_spv::spirv::DescriptorBinding mapDescriptor(
        dxbc_spv::ir::ScalarType type,
        uint32_t /*regSpace*/,
        uint32_t regIndex) override
    {
        dxbc_spv::spirv::DescriptorBinding out = {};
        out.set = 0u;
        switch (type) {
        case dxbc_spv::ir::ScalarType::eCbv:
            out.binding = VC7_BIND_CBV_BASE + (regIndex % VC7_MAX_CBVS);
            break;
        case dxbc_spv::ir::ScalarType::eSrv:
            out.binding = VC7_BIND_SRV_BASE + (regIndex % VC7_MAX_SRVS);
            break;
        case dxbc_spv::ir::ScalarType::eSampler:
            out.binding = VC7_BIND_SAMPLER_BASE + (regIndex % VC7_MAX_SAMPLERS);
            break;
        case dxbc_spv::ir::ScalarType::eUav:
        case dxbc_spv::ir::ScalarType::eUavCounter:
            out.binding = VC7_BIND_UAV_BASE + (regIndex % VC7_MAX_UAVS);
            break;
        default:
            out.binding = regIndex;
            break;
        }
        return out;
    }

    uint32_t mapPushData(dxbc_spv::ir::ShaderStageMask /*stages*/) override {
        return 0u;
    }
};

class Vc7QuietLogger final : public dxbc_spv::util::Logger {
public:
    std::string LastError;
    dxbc_spv::util::LogLevel getMinimumSeverity() override {
        return dxbc_spv::util::LogLevel::eError;
    }
    void message(dxbc_spv::util::LogLevel severity, const char *msg) override {
        if (severity == dxbc_spv::util::LogLevel::eError && msg != nullptr) {
            LastError = msg;
        }
    }
};

/* =========================================================================
 * Compiler Lifecycle
 * ========================================================================= */

extern "C" bool
Vc7V3dCompilerCreate(
    const struct _VC7_UMD_ADAPTER_INFO *AdapterInfo,
    PVC7_V3D_COMPILER *OutCompiler
)
{
    if (OutCompiler == nullptr) {
        return false;
    }
    *OutCompiler = nullptr;

    glsl_type_singleton_init_or_ref();

    PVC7_V3D_COMPILER ctx = (PVC7_V3D_COMPILER)calloc(1, sizeof(VC7_V3D_COMPILER));
    if (ctx == nullptr) {
        glsl_type_singleton_decref();
        return false;
    }

    /* Populate struct v3d_device_info matching Mesa v3d_device_info.c for V3D 7.1.6 */
    uint32_t ident0 = (AdapterInfo && AdapterInfo->V3dCore0Ident0) ? AdapterInfo->V3dCore0Ident0 : 0x07443356u;
    uint32_t ident1 = (AdapterInfo && AdapterInfo->V3dCore0Ident1) ? AdapterInfo->V3dCore0Ident1 : 0x81001441u;
    uint32_t hubId3 = (AdapterInfo && AdapterInfo->V3dHubIdent3)   ? AdapterInfo->V3dHubIdent3   : 0x00000700u;

    uint32_t major = (ident0 >> 24) & 0xffu;
    uint32_t minor = ident1 & 0xfu;
    ctx->DevInfo.ver = major * 10u + minor;
    if (ctx->DevInfo.ver != 71u) {
        ctx->DevInfo.ver = 71u;
    }
    ctx->DevInfo.vpm_size             = ((ident1 >> 28) & 0xfu) * 8192u;
    if (ctx->DevInfo.vpm_size == 0) {
        ctx->DevInfo.vpm_size = 65536u;
    }
    ctx->DevInfo.qpu_count            = ((ident1 >> 4) & 0xfu) * ((ident1 >> 8) & 0xfu);
    if (ctx->DevInfo.qpu_count == 0) {
        ctx->DevInfo.qpu_count = 16u;
    }
    ctx->DevInfo.has_accumulators     = false; /* ver == 71 */
    ctx->DevInfo.page_size            = 4096u;
    ctx->DevInfo.max_render_targets   = V3D_MAX_RENDER_TARGETS(71);
    ctx->DevInfo.max_framebuffer_size = V3D_MAX_FRAMEBUFFER_SIZE(71);
    ctx->DevInfo.clipper_xy_granularity = 64.0f;
    ctx->DevInfo.cle_readahead        = (AdapterInfo && AdapterInfo->CleReadaheadBytes) ? AdapterInfo->CleReadaheadBytes : 1024u;
    ctx->DevInfo.rev                  = (hubId3 >> 8) & 0xffu;
    ctx->DevInfo.compat_rev           = (hubId3 >> 16) & 0xffu;

    /* Record silicon ident so vc7v3d_draw emits GL_SHADER_STATE_RECORD_DRAW_INDEX on 2712D0 (V3D 7.1.10+) */
    Vc7V3dSetDeviceIdent(ident0, ident1, hubId3);

    /* 0 inline uniform buffers; UBOs come directly from QUNIFORM_UBO_ADDR */
    ctx->Compiler = v3d_compiler_init(&ctx->DevInfo, 0);
    if (ctx->Compiler == nullptr) {
        free(ctx);
        glsl_type_singleton_decref();
        return false;
    }

    InitializeSRWLock(&ctx->Lock);
    ctx->NextProgramId = 1;
    *OutCompiler = ctx;
    return true;
}

extern "C" void
Vc7V3dCompilerDestroy(PVC7_V3D_COMPILER Compiler)
{
    if (Compiler == nullptr) {
        return;
    }
    for (uint32_t i = 0u; i < VC7_NIR_CACHE_SLOTS; ++i) {
        if (Compiler->NirCache[i].RallocCtx != nullptr) {
            ralloc_free(Compiler->NirCache[i].RallocCtx);
            Compiler->NirCache[i].RallocCtx = nullptr;
            Compiler->NirCache[i].Nir       = nullptr;
            Compiler->NirCache[i].SpirvCopy = nullptr;
        }
    }
    for (uint32_t i = 0u; i < VC7_QPU_STAGE_CACHE_SLOTS; ++i) {
        Vc7QpuStageCacheEntry *qe = &Compiler->QpuCache[i];
        if (qe->Code != nullptr) {
            free(qe->Code);
        }
        if (qe->ProgData != nullptr) {
            ralloc_free(qe->ProgData);
        }
        if (qe->SpirvCopy != nullptr) {
            free(qe->SpirvCopy);
        }
        memset(qe, 0, sizeof(*qe));
    }
    if (Compiler->Compiler != nullptr) {
        v3d_compiler_free(Compiler->Compiler);
    }
    free(Compiler);
    glsl_type_singleton_decref();
}

/* =========================================================================
 * D3D11 UMD Unwrapped Token -> DXBC Container Wrapper
 * ========================================================================= */

static const char *
SemanticNameForSystemValue(uint32_t sysVal, bool isInput, uint32_t regIdx)
{
    switch (sysVal) {
    case 1u:  return "SV_Position";
    case 2u:  return "SV_ClipDistance";
    case 3u:  return "SV_CullDistance";
    case 4u:  return "SV_RenderTargetArrayIndex";
    case 5u:  return "SV_ViewportArrayIndex";
    case 6u:  return "SV_VertexID";
    case 7u:  return "SV_PrimitiveID";
    case 8u:  return "SV_InstanceID";
    case 9u:  return "SV_IsFrontFace";
    case 10u: return "SV_SampleIndex";
    case 64u: return "SV_Target";
    case 65u: return "SV_Depth";
    case 66u: return "SV_Coverage";
    case 67u: return "SV_DepthGreaterEqual";
    case 68u: return "SV_DepthLessEqual";
    case 69u: return "SV_StencilRef";
    default:
        return isInput ? "TEXCOORD" : ((regIdx == 0) ? "SV_Target" : "TEXCOORD");
    }
}

static std::vector<uint8_t>
BuildSigChunk(const VC7_D3D11_SIG_ENTRY *Entries, uint32_t Count, bool IsInput, bool IsPixelOut)
{
    std::vector<uint8_t> buf;
    uint32_t headerBytes = 8u + Count * 24u;
    std::vector<uint32_t> nameOffsets(Count, 0u);
    std::vector<uint32_t> semIndices(Count, 0u);
    std::vector<uint32_t> sysValues(Count, 0u);
    std::vector<uint8_t> stringTable;

    for (uint32_t i = 0; i < Count; i++) {
        uint32_t sv = Entries[i].SystemValue;
        const char *name;
        uint32_t semIdx = 0;
        if (IsPixelOut && sv == 0u && Entries[i].Register == 0xFFFFFFFFu) {
            if (Entries[i].RegisterComponentType == 1u) {
                sv   = 66u; /* D3D10_SB_NAME_COVERAGE */
                name = "SV_Coverage";
            } else {
                sv   = 65u; /* D3D10_SB_NAME_DEPTH */
                name = "SV_Depth";
            }
            semIdx = 0u;
        } else if (IsPixelOut && sv == 0u) {
            sv     = 64u; /* D3D10_SB_NAME_TARGET */
            name   = "SV_Target";
            semIdx = Entries[i].Register;
        } else if (sv == 0u) {
            name   = "ATTRIBUTE";
            semIdx = i;
        } else {
            name   = SemanticNameForSystemValue(sv, IsInput, Entries[i].Register);
            semIdx = (sv == 64u) ? Entries[i].Register : 0u;
        }
        nameOffsets[i] = headerBytes + (uint32_t)stringTable.size();
        semIndices[i]  = semIdx;
        sysValues[i]   = sv;
        size_t len = strlen(name) + 1;
        stringTable.insert(stringTable.end(), (const uint8_t *)name, (const uint8_t *)name + len);
    }
    while ((stringTable.size() & 3u) != 0u) {
        stringTable.push_back(0u);
    }

    auto pushU32 = [&](uint32_t v) {
        uint8_t b[4] = { (uint8_t)(v), (uint8_t)(v >> 8), (uint8_t)(v >> 16), (uint8_t)(v >> 24) };
        buf.insert(buf.end(), b, b + 4);
    };

    pushU32(Count);
    pushU32(8u); /* offset to elements */
    for (uint32_t i = 0; i < Count; i++) {
        uint32_t compType = Entries[i].RegisterComponentType;
        if (compType == 0u) compType = 3u; /* FLOAT */
        uint8_t mask = Entries[i].Mask ? Entries[i].Mask : 0xFu;
        uint8_t rwMask = IsInput ? mask : (uint8_t)(0xFu & ~mask);
        pushU32(nameOffsets[i]);
        pushU32(semIndices[i]);
        pushU32(sysValues[i]);
        pushU32(compType);
        pushU32(Entries[i].Register);
        uint32_t packedMask = (uint32_t)mask | ((uint32_t)rwMask << 8);
        pushU32(packedMask);
    }
    buf.insert(buf.end(), stringTable.begin(), stringTable.end());
    return buf;
}

extern "C" bool
Vc7V3dWrapD3d11TokensToDxbc(
    const uint32_t *CodeTokens,
    uint32_t CodeDwordCount,
    const VC7_D3D11_SIG_ENTRY *InputSig,
    uint32_t InputCount,
    const VC7_D3D11_SIG_ENTRY *OutputSig,
    uint32_t OutputCount,
    uint8_t **OutDxbcBytes,
    uint32_t *OutDxbcSize
)
{
    if (CodeTokens == nullptr || CodeDwordCount < 2 ||
        CodeDwordCount > (UINT32_MAX / 4u) ||
        InputCount > 256u || OutputCount > 256u ||
        OutDxbcBytes == nullptr || OutDxbcSize == nullptr) {
        return false;
    }
    *OutDxbcBytes = nullptr;
    *OutDxbcSize = 0;

    /* Already a full DXBC container? Copy directly. */
    if (CodeTokens[0] == 0x43425844u) {
        uint32_t bytes = CodeDwordCount * 4u;
        uint8_t *copy = (uint8_t *)malloc(bytes);
        if (!copy) return false;
        memcpy(copy, CodeTokens, bytes);
        *OutDxbcBytes = copy;
        *OutDxbcSize = bytes;
        return true;
    }

    uint32_t verToken = CodeTokens[0];
    uint32_t progType = (verToken >> 16) & 0xFFFFu; /* 0=PS, 1=VS, 5=CS */
    uint32_t majorVer = (verToken >> 4) & 0xFu;
    uint32_t declaredDwords = CodeTokens[1];
    if (declaredDwords >= 2u && declaredDwords <= CodeDwordCount) {
        CodeDwordCount = declaredDwords;
    }

    struct Chunk {
        uint32_t FourCC;
        std::vector<uint8_t> Data;
    };
    std::vector<Chunk> chunks;

    if (progType != 5u) {
        Chunk isgn = { 0x4E475349u /* 'ISGN' */, BuildSigChunk(InputSig, InputCount, true, false) };
        Chunk osgn = { 0x4E47534Fu /* 'OSGN' */, BuildSigChunk(OutputSig, OutputCount, false, progType == 0u) };
        chunks.push_back(std::move(isgn));
        chunks.push_back(std::move(osgn));
    }

    Chunk codeChunk;
    codeChunk.FourCC = (majorVer >= 5u) ? 0x58454853u /* 'SHEX' */ : 0x52444853u /* 'SHDR' */;
    codeChunk.Data.resize(CodeDwordCount * 4u);
    memcpy(codeChunk.Data.data(), CodeTokens, CodeDwordCount * 4u);
    chunks.push_back(std::move(codeChunk));

    uint32_t numChunks = (uint32_t)chunks.size();
    uint32_t headerSize = 32u + numChunks * 4u;
    uint32_t totalSize = headerSize;
    std::vector<uint32_t> offsets(numChunks);
    for (uint32_t i = 0; i < numChunks; i++) {
        offsets[i] = totalSize;
        totalSize += 8u + (uint32_t)chunks[i].Data.size();
    }

    uint8_t *out = (uint8_t *)calloc(1, totalSize);
    if (!out) return false;

    auto writeU32 = [&](uint32_t off, uint32_t v) {
        memcpy(out + off, &v, 4);
    };

    writeU32(0, 0x43425844u); /* 'DXBC' */
    /* Bytes 4..19: MD5 hash (zeroed; dxbc-spirv validates container structure, not proprietary MD5) */
    writeU32(20, 1u);         /* version = 1 */
    writeU32(24, totalSize);
    writeU32(28, numChunks);
    for (uint32_t i = 0; i < numChunks; i++) {
        writeU32(32u + i * 4u, offsets[i]);
        writeU32(offsets[i], chunks[i].FourCC);
        writeU32(offsets[i] + 4u, (uint32_t)chunks[i].Data.size());
        if (!chunks[i].Data.empty()) {
            memcpy(out + offsets[i] + 8u, chunks[i].Data.data(), chunks[i].Data.size());
        }
    }

    *OutDxbcBytes = out;
    *OutDxbcSize = totalSize;
    return true;
}

/* =========================================================================
 * DXBC -> SPIR-V via doitsujin/dxbc-spirv
 * ========================================================================= */

extern "C" bool
Vc7V3dDxbcToSpirv(
    const void *DxbcData,
    uint32_t DxbcSize,
    uint32_t **OutSpirvWords,
    uint32_t *OutWordCount,
    char *ErrBuf,
    size_t ErrBufSize
)
{
    if (DxbcData == nullptr || DxbcSize < 32u || OutSpirvWords == nullptr || OutWordCount == nullptr) {
        SetErr(ErrBuf, ErrBufSize, "Invalid DXBC buffer");
        return false;
    }
    *OutSpirvWords = nullptr;
    *OutWordCount = 0;

    Vc7QuietLogger logger;
    dxbc_spv::util::ByteReader reader(DxbcData, DxbcSize);
    dxbc_spv::dxbc::Container container(reader);
    if (!container) {
        SetErr(ErrBuf, ErrBufSize, "Invalid DXBC container header");
        return false;
    }

    dxbc_spv::ir::Builder builder;
    dxbc_spv::dxbc::Converter::Options dxbcOpts = {};
    dxbcOpts.includeDebugNames = false;
    dxbcOpts.name = "vc7_shader";

    dxbc_spv::dxbc::Converter converter(std::move(container), dxbcOpts);
    if (!converter.convertShader(builder)) {
        SetErr(ErrBuf, ErrBufSize, logger.LastError.empty() ? "dxbc-spirv convertShader failed" : logger.LastError.c_str());
        return false;
    }

    dxbc_spv::ir::CompileOptions compOpts = {};
    compOpts.bufferOptions.useTypedForSparseFeedback = false;
    compOpts.bufferIndexing.allowDynamicIndexing = true;
    compOpts.cseOptions.relocateDescriptorLoad = true;
    compOpts.cseOptions.resolveOverlappingLoads = true;
    compOpts.descriptorIndexing.optimizeDescriptorIndexing = true;
    dxbc_spv::ir::legalizeIr(builder, compOpts);

    Vc7ResourceMapping mapping;
    dxbc_spv::spirv::SpirvBuilder::Options spvOpts = {};
    spvOpts.includeDebugNames = false;
    spvOpts.nvRawAccessChains = false;

    dxbc_spv::spirv::SpirvBuilder spvBuilder(builder, mapping, spvOpts);
    spvBuilder.buildSpirvBinary();

    size_t spvBytes = 0;
    spvBuilder.getSpirvBinary(spvBytes, nullptr);
    if (spvBytes == 0 || (spvBytes & 3u) != 0) {
        SetErr(ErrBuf, ErrBufSize, "dxbc-spirv produced empty SPIR-V");
        return false;
    }

    uint32_t *words = (uint32_t *)malloc(spvBytes);
    if (!words) {
        SetErr(ErrBuf, ErrBufSize, "Out of memory allocating SPIR-V");
        return false;
    }
    spvBuilder.getSpirvBinary(spvBytes, words);
    *OutSpirvWords = words;
    *OutWordCount = (uint32_t)(spvBytes / 4u);
    return true;
}

extern "C" bool
Vc7V3dSpirvUsesStorageImages(
    const uint32_t *SpirvWords,
    uint32_t WordCount
)
{
    if (SpirvWords == nullptr || WordCount < 5u || SpirvWords[0] != 0x07230203u) {
        return false;
    }
    uint32_t off = 5u;
    while (off < WordCount) {
        uint32_t w0 = SpirvWords[off];
        uint32_t wc = w0 >> 16;
        uint32_t op = w0 & 0xFFFFu;
        if (wc == 0u || off + wc > WordCount) {
            break;
        }
        /* SpvOpTypeImage (25): [0]=hdr, [1]=id, [2]=sampledType, [3]=dim, [4]=depth,
         * [5]=arrayed, [6]=ms, [7]=sampled (2 = storage image / RWTexture / RWBuffer), [8]=format */
        if (op == 25u && wc >= 9u && SpirvWords[off + 7u] == 2u) {
            return true;
        }
        off += wc;
    }
    return false;
}

/* =========================================================================
 * NIR Lowering & V3D 7.1.6 Descriptor Remapping
 * ========================================================================= */

static enum pipe_format
Vc7ToImagePipeFormat(VC7_PIXEL_FORMAT Fmt, const nir_intrinsic_instr *Intr)
{
    switch (Fmt) {
    case VC7_FMT_B8G8R8A8_UNORM:
    case VC7_FMT_B8G8R8X8_UNORM:
    case VC7_FMT_R8G8B8A8_UNORM:     return PIPE_FORMAT_R8G8B8A8_UNORM;
    case VC7_FMT_R8G8B8A8_SNORM:     return PIPE_FORMAT_R8G8B8A8_SNORM;
    case VC7_FMT_R8G8B8A8_UINT:      return PIPE_FORMAT_R8G8B8A8_UINT;
    case VC7_FMT_R8G8B8A8_SINT:      return PIPE_FORMAT_R8G8B8A8_SINT;
    case VC7_FMT_R10G10B10A2_UNORM:  return PIPE_FORMAT_R10G10B10A2_UNORM;
    case VC7_FMT_R10G10B10A2_UINT:   return PIPE_FORMAT_R10G10B10A2_UINT;
    case VC7_FMT_R11G11B10_FLOAT:    return PIPE_FORMAT_R11G11B10_FLOAT;
    case VC7_FMT_B5G6R5_UNORM:       return PIPE_FORMAT_B5G6R5_UNORM;
    case VC7_FMT_B5G5R5A1_UNORM:     return PIPE_FORMAT_B5G5R5A1_UNORM;
    case VC7_FMT_B4G4R4A4_UNORM:     return PIPE_FORMAT_B4G4R4A4_UNORM;
    case VC7_FMT_R16G16B16A16_FLOAT: return PIPE_FORMAT_R16G16B16A16_FLOAT;
    case VC7_FMT_R16G16B16A16_UNORM: return PIPE_FORMAT_R16G16B16A16_UNORM;
    case VC7_FMT_R16G16B16A16_SNORM: return PIPE_FORMAT_R16G16B16A16_SNORM;
    case VC7_FMT_R16G16B16A16_UINT:  return PIPE_FORMAT_R16G16B16A16_UINT;
    case VC7_FMT_R16G16B16A16_SINT:  return PIPE_FORMAT_R16G16B16A16_SINT;
    case VC7_FMT_R32G32B32A32_FLOAT: return PIPE_FORMAT_R32G32B32A32_FLOAT;
    case VC7_FMT_R32G32B32A32_UINT:  return PIPE_FORMAT_R32G32B32A32_UINT;
    case VC7_FMT_R32G32B32A32_SINT:  return PIPE_FORMAT_R32G32B32A32_SINT;
    case VC7_FMT_R32G32_FLOAT:       return PIPE_FORMAT_R32G32_FLOAT;
    case VC7_FMT_R32G32_UINT:        return PIPE_FORMAT_R32G32_UINT;
    case VC7_FMT_R32G32_SINT:        return PIPE_FORMAT_R32G32_SINT;
    case VC7_FMT_R16G16_FLOAT:       return PIPE_FORMAT_R16G16_FLOAT;
    case VC7_FMT_R16G16_UNORM:       return PIPE_FORMAT_R16G16_UNORM;
    case VC7_FMT_R16G16_SNORM:       return PIPE_FORMAT_R16G16_SNORM;
    case VC7_FMT_R16G16_UINT:        return PIPE_FORMAT_R16G16_UINT;
    case VC7_FMT_R16G16_SINT:        return PIPE_FORMAT_R16G16_SINT;
    case VC7_FMT_R32_FLOAT:          return PIPE_FORMAT_R32_FLOAT;
    case VC7_FMT_R32_UINT:           return PIPE_FORMAT_R32_UINT;
    case VC7_FMT_R32_SINT:           return PIPE_FORMAT_R32_SINT;
    case VC7_FMT_R16_FLOAT:          return PIPE_FORMAT_R16_FLOAT;
    case VC7_FMT_R16_UNORM:          return PIPE_FORMAT_R16_UNORM;
    case VC7_FMT_R16_SNORM:          return PIPE_FORMAT_R16_SNORM;
    case VC7_FMT_R16_UINT:           return PIPE_FORMAT_R16_UINT;
    case VC7_FMT_R16_SINT:           return PIPE_FORMAT_R16_SINT;
    case VC7_FMT_R8G8_UNORM:         return PIPE_FORMAT_R8G8_UNORM;
    case VC7_FMT_R8G8_SNORM:         return PIPE_FORMAT_R8G8_SNORM;
    case VC7_FMT_R8G8_UINT:          return PIPE_FORMAT_R8G8_UINT;
    case VC7_FMT_R8G8_SINT:          return PIPE_FORMAT_R8G8_SINT;
    case VC7_FMT_R8_UNORM:
    case VC7_FMT_A8_UNORM:           return PIPE_FORMAT_R8_UNORM;
    case VC7_FMT_R8_SNORM:           return PIPE_FORMAT_R8_SNORM;
    case VC7_FMT_R8_UINT:            return PIPE_FORMAT_R8_UINT;
    case VC7_FMT_R8_SINT:            return PIPE_FORMAT_R8_SINT;
    default: {
        nir_alu_type st   = Intr ? nir_intrinsic_src_type(Intr) : nir_type_float32;
        nir_alu_type base = nir_alu_type_get_base_type(st);
        if (base == nir_type_uint) return PIPE_FORMAT_R32G32B32A32_UINT;
        if (base == nir_type_int)  return PIPE_FORMAT_R32G32B32A32_SINT;
        return PIPE_FORMAT_R32G32B32A32_FLOAT;
    }
    }
}

static uint8_t
AddSlotUnique(uint8_t *Map, uint8_t *Count, uint8_t MaxCount, uint8_t Slot)
{
    for (uint8_t i = 0; i < *Count; i++) {
        if (Map[i] == Slot) {
            return i;
        }
    }
    if (*Count < MaxCount) {
        uint8_t idx = (*Count)++;
        Map[idx] = Slot;
        return idx;
    }
    return 0;
}

static uint32_t
BindingToD3dSlot(uint32_t Binding, uint32_t Base, uint32_t MaxSlots)
{
    if (Binding >= Base && Binding < Base + MaxSlots) {
        return Binding - Base;
    }
    return Binding % MaxSlots;
}

/* Lower Vulkan resource_index / load_vulkan_descriptor / deref tex -> flat V3D 7.1 indices */
static bool
LowerVc7DescriptorsInstr(nir_builder *b, nir_instr *instr, void *data)
{
    Vc7StageMaps *maps = (Vc7StageMaps *)data;
    if (instr->type == nir_instr_type_intrinsic) {
        nir_intrinsic_instr *intr = nir_instr_as_intrinsic(instr);
        if (intr->intrinsic == nir_intrinsic_vulkan_resource_index) {
            uint32_t binding = nir_intrinsic_binding(intr);
            uint32_t arrOff  = nir_src_is_const(intr->src[0]) ? nir_src_as_uint(intr->src[0]) : 0u;
            nir_descriptor_type dtype = nir_intrinsic_desc_type(intr);
            uint32_t idx = 0;
            if (dtype == nir_descriptor_type_uniform_buffer) {
                uint8_t slot = (uint8_t)BindingToD3dSlot(binding + arrOff, VC7_BIND_CBV_BASE, VC7_MAX_CBVS);
                /* NIR UBO index is 0-based: Mesa nir_to_vir adds +1 for QUNIFORM_UBO_ADDR
                 * (unit 0 = push constants), and WriteUniformStream maps back via UboSlot[unit - 1]. */
                idx = (uint32_t)AddSlotUnique(maps->UboSlot, &maps->UboCount, VC7_MAX_CBVS, slot);
            } else {
                uint8_t slot = 0u;
                if (binding >= VC7_BIND_SRV_BASE && binding < (VC7_BIND_SRV_BASE + VC7_MAX_SRVS)) {
                    /* D3D11 StructuredBuffer / ByteAddressBuffer SRV (t0..t31) */
                    slot = (uint8_t)(VC7_SSBO_SRV_FLAG | ((binding + arrOff - VC7_BIND_SRV_BASE) % VC7_MAX_SRVS));
                } else {
                    slot = (uint8_t)BindingToD3dSlot(binding + arrOff, VC7_BIND_UAV_BASE, VC7_MAX_UAVS);
                }
                idx = (uint32_t)AddSlotUnique(maps->SsboSlot, &maps->SsboCount, VC7_MAX_SSBOS, slot);
            }
            b->cursor = nir_before_instr(instr);
            nir_def *val = nir_imm_ivec2(b, (int)idx, 0);
            if (intr->def.num_components == 1) {
                val = nir_imm_int(b, (int)idx);
            }
            nir_def_replace(&intr->def, val);
            return true;
        }
        if (intr->intrinsic == nir_intrinsic_load_vulkan_descriptor) {
            b->cursor = nir_before_instr(instr);
            nir_def *src = intr->src[0].ssa;
            nir_def *rep = (intr->def.num_components == src->num_components)
                               ? src
                               : nir_channel(b, src, 0);
            nir_def_replace(&intr->def, rep);
            return true;
        }
        if (intr->intrinsic == nir_intrinsic_vulkan_resource_reindex) {
            b->cursor = nir_before_instr(instr);
            nir_def *base = intr->src[0].ssa;
            nir_def *off  = intr->src[1].ssa;
            nir_def *rep  = nir_iadd(b, base, off);
            nir_def_replace(&intr->def, rep);
            return true;
        }
        /* dxbc-spirv lowers SV_VertexID to VertexIndex - BaseVertex (SYSTEM_VALUE_FIRST_VERTEX).
         * V3D 7.1 lacks nir_intrinsic_load_first_vertex/base_vertex, so route it to QUNIFORM_DRAW_ID
         * where Vc7V3dPassEmitDraw supplies StartVertexLocation (non-indexed) or BaseVertex (indexed). */
        if (intr->intrinsic == nir_intrinsic_load_deref) {
            nir_variable *var = nir_intrinsic_get_var(intr, 0);
            if (var && var->data.mode == nir_var_system_value) {
                if (var->data.location == SYSTEM_VALUE_FIRST_VERTEX ||
                    var->data.location == SYSTEM_VALUE_BASE_VERTEX) {
                    b->cursor = nir_before_instr(instr);
                    nir_def_replace(&intr->def, nir_load_draw_id(b));
                    return true;
                }
                /* dxbc-spirv lowers SV_InstanceID to InstanceIndex - BaseInstance, whereas V3D 7.1's
                 * VCD pushes c->iid as already 0-based (0 .. InstanceCount - 1). Fold BaseInstance
                 * to 0 so SV_InstanceID == iid regardless of StartInstanceLocation. */
                if (var->data.location == SYSTEM_VALUE_BASE_INSTANCE) {
                    b->cursor = nir_before_instr(instr);
                    nir_def_replace(&intr->def, nir_imm_int(b, 0));
                    return true;
                }
            }
        }
        if (intr->intrinsic == nir_intrinsic_load_first_vertex ||
            intr->intrinsic == nir_intrinsic_load_base_vertex) {
            b->cursor = nir_before_instr(instr);
            nir_def_replace(&intr->def, nir_load_draw_id(b));
            return true;
        }
        if (intr->intrinsic == nir_intrinsic_load_base_instance) {
            b->cursor = nir_before_instr(instr);
            nir_def_replace(&intr->def, nir_imm_int(b, 0));
            return true;
        }
        /* D3D11 DirectCompute dispatches always start at base global/workgroup ID (0, 0, 0). */
        if (intr->intrinsic == nir_intrinsic_load_base_global_invocation_id ||
            intr->intrinsic == nir_intrinsic_load_base_workgroup_id) {
            b->cursor = nir_before_instr(instr);
            nir_def_replace(&intr->def, nir_imm_zero(b, intr->def.num_components, intr->def.bit_size));
            return true;
        }
        /* BD-08: Lower D3D11/SPIR-V RWTexture / RWBuffer image_deref_* intrinsics to V3D 7.1 TMU image ops */
        if (intr->intrinsic == nir_intrinsic_image_deref_samples) {
            b->cursor = nir_before_instr(instr);
            nir_def_replace(&intr->def, nir_imm_int(b, 1));
            return true;
        }
        if (intr->intrinsic == nir_intrinsic_image_deref_load ||
            intr->intrinsic == nir_intrinsic_image_deref_store ||
            intr->intrinsic == nir_intrinsic_image_deref_atomic ||
            intr->intrinsic == nir_intrinsic_image_deref_atomic_swap ||
            intr->intrinsic == nir_intrinsic_image_deref_size) {
            nir_deref_instr *deref = nir_src_as_deref(intr->src[0]);
            uint32_t baseIdx       = 0u;
            uint32_t arrayElements = 1u;
            while (deref && deref->deref_type != nir_deref_type_var) {
                nir_deref_instr *parent = nir_deref_instr_parent(deref);
                if (!parent) {
                    break;
                }
                if (deref->deref_type == nir_deref_type_array && nir_src_is_const(deref->arr.index)) {
                    baseIdx += nir_src_as_uint(deref->arr.index) * arrayElements;
                }
                if (glsl_type_is_array(parent->type)) {
                    arrayElements *= glsl_get_length(parent->type);
                }
                deref = parent;
            }
            nir_variable *var = deref ? nir_deref_instr_get_variable(deref) : nullptr;
            uint8_t slot = var
                ? (uint8_t)BindingToD3dSlot(var->data.binding + baseIdx, VC7_BIND_UAV_BASE, VC7_MAX_UAVS)
                : 0u;

            b->cursor = nir_before_instr(instr);
            if (intr->intrinsic == nir_intrinsic_image_deref_store) {
                VC7_PIXEL_FORMAT boundFmt = (slot < VC7_MAX_UAVS)
                    ? (VC7_PIXEL_FORMAT)maps->ImageFormats[slot]
                    : VC7_FMT_UNKNOWN;
                enum pipe_format curFmt = nir_intrinsic_format(intr);
                bool isBgraStore = (boundFmt == VC7_FMT_B8G8R8A8_UNORM ||
                                    boundFmt == VC7_FMT_B8G8R8X8_UNORM ||
                                    curFmt == PIPE_FORMAT_B8G8R8A8_UNORM ||
                                    curFmt == PIPE_FORMAT_B8G8R8X8_UNORM);
                if (isBgraStore) {
                    nir_def *val = intr->src[3].ssa;
                    if (val->num_components >= 3u) {
                        unsigned swiz[4] = { 2u, 1u, 0u, (val->num_components >= 4u) ? 3u : 0u };
                        nir_def *swz = nir_swizzle(b, val, swiz, val->num_components);
                        if (val->num_components >= 4u &&
                            (boundFmt == VC7_FMT_B8G8R8X8_UNORM || curFmt == PIPE_FORMAT_B8G8R8X8_UNORM)) {
                            swz = nir_vector_insert_imm(b, swz, nir_imm_float(b, 1.0f), 3u);
                        }
                        nir_src_rewrite(&intr->src[3], swz);
                    }
                    nir_intrinsic_set_format(intr, PIPE_FORMAT_R8G8B8A8_UNORM);
                } else if (boundFmt == VC7_FMT_A8_UNORM) {
                    nir_def *val = intr->src[3].ssa;
                    if (val->num_components >= 4u) {
                        unsigned swiz[4] = { 3u, 3u, 3u, 3u };
                        nir_src_rewrite(&intr->src[3], nir_swizzle(b, val, swiz, val->num_components));
                    }
                    nir_intrinsic_set_format(intr, PIPE_FORMAT_R8_UNORM);
                } else if (curFmt == PIPE_FORMAT_NONE) {
                    nir_intrinsic_set_format(intr, Vc7ToImagePipeFormat(boundFmt, intr));
                }
            }

            uint8_t imgIdx = AddSlotUnique(maps->ImgSlot, &maps->ImgCount, VC7_MAX_UAVS, slot);
            if ((uint8_t)(imgIdx + 1u) > b->shader->info.num_images) {
                b->shader->info.num_images = (uint8_t)(imgIdx + 1u);
            }
            nir_rewrite_image_intrinsic(intr, nir_imm_int(b, (int)imgIdx), nir_image_intrinsic_type_default);
            return true;
        }
    } else if (instr->type == nir_instr_type_tex) {
        nir_tex_instr *tex = nir_instr_as_tex(instr);
        bool progress = false;
        int texDerefIdx = nir_tex_instr_src_index(tex, nir_tex_src_texture_deref);
        if (texDerefIdx >= 0) {
            nir_deref_instr *deref = nir_src_as_deref(tex->src[texDerefIdx].src);
            nir_variable *var = deref ? nir_deref_instr_get_variable(deref) : nullptr;
            if (var) {
                uint8_t slot = (uint8_t)BindingToD3dSlot(var->data.binding, VC7_BIND_SRV_BASE, VC7_MAX_SRVS);
                tex->texture_index = AddSlotUnique(maps->TexSlot, &maps->TexCount, VC7_MAX_SRVS, slot);
                nir_tex_instr_remove_src(tex, (unsigned)texDerefIdx);
                progress = true;
            }
        }
        int sampDerefIdx = nir_tex_instr_src_index(tex, nir_tex_src_sampler_deref);
        if (sampDerefIdx >= 0) {
            nir_deref_instr *deref = nir_src_as_deref(tex->src[sampDerefIdx].src);
            nir_variable *var = deref ? nir_deref_instr_get_variable(deref) : nullptr;
            if (var) {
                uint8_t slot = (uint8_t)BindingToD3dSlot(var->data.binding, VC7_BIND_SAMPLER_BASE, VC7_MAX_SAMPLERS);
                tex->sampler_index = AddSlotUnique(maps->SampSlot, &maps->SampCount, VC7_MAX_SAMPLERS, slot);
                nir_tex_instr_remove_src(tex, (unsigned)sampDerefIdx);
                progress = true;
            }
        }
        return progress;
    }
    return false;
}

static BOOL CALLBACK
InitVc7NirOptionsOnce(PINIT_ONCE /*InitOnce*/, PVOID /*Parameter*/, PVOID *Context)
{
    static nir_shader_compiler_options options = {};
    options.lower_uadd_sat = true;
    options.lower_usub_sat = true;
    options.lower_iadd_sat = true;
    options.lower_extract_byte = true;
    options.lower_extract_word = true;
    options.lower_insert_byte = true;
    options.lower_insert_word = true;
    options.lower_bitfield_insert = true;
    options.lower_bitfield_extract = true;
    options.lower_bitfield_reverse = true;
    options.lower_bit_count = true;
    options.lower_cs_local_id_to_index = true;
    options.lower_ffract = true;
    options.lower_fmod = true;
    options.lower_pack_unorm_2x16 = true;
    options.lower_pack_snorm_2x16 = true;
    options.lower_unpack_unorm_2x16 = true;
    options.lower_unpack_snorm_2x16 = true;
    options.lower_pack_unorm_4x8 = true;
    options.lower_pack_snorm_4x8 = true;
    options.lower_unpack_unorm_4x8 = true;
    options.lower_unpack_snorm_4x8 = true;
    options.lower_pack_half_2x16 = true;
    options.lower_unpack_half_2x16 = true;
    options.lower_pack_32_2x16 = true;
    options.lower_pack_32_2x16_split = true;
    options.lower_unpack_32_2x16_split = true;
    options.lower_mul_2x32_64 = true;
    options.lower_fdiv = true;
    options.lower_find_lsb = true;
    options.lower_flrp16 = true;
    options.lower_flrp32 = true;
    options.lower_fpow = true;
    options.lower_fsqrt = true;
    options.lower_ifind_msb = true;
    options.lower_isign = true;
    options.lower_mul_high = true;
    options.lower_wpos_pntc = false;
    options.lower_to_scalar = true;
    options.lower_device_index_to_zero = true;
    options.lower_fquantize2f16 = true;
    options.lower_ufind_msb = true;
    options.lower_uadd_carry = true;
    options.lower_usub_borrow = true;
    options.has_fsub = true;
    options.has_isub = true;
    options.has_imul24 = true;
    options.has_umul24 = true;
    options.has_uclz = true;
    options.vertex_id_zero_based = false;
    options.lower_interpolate_at = true;
    options.max_unroll_iterations = 16;
    options.force_indirect_unrolling = (nir_variable_mode)(nir_var_shader_in | nir_var_function_temp);
    options.divergence_analysis_options = nir_divergence_multiple_workgroup_per_compute_subgroup;
    options.discard_is_demote = true;
    options.scalarize_ddx = true;
    options.lower_int64_options = (nir_lower_int64_options)~0u;
    options.lower_fsat = false; /* V3D 7.1 has native fsat */
    options.has_udot_4x8 = true;
    options.has_sdot_4x8 = true;
    options.has_sudot_4x8 = true;
    if (Context) {
        *Context = (PVOID)&options;
    }
    return TRUE;
}

static const nir_shader_compiler_options *
GetVc7NirOptions(void)
{
    static INIT_ONCE s_Once = INIT_ONCE_STATIC_INIT;
    PVOID ctx = nullptr;
    (void)InitOnceExecuteOnce(&s_Once, InitVc7NirOptionsOnce, nullptr, &ctx);
    return (const nir_shader_compiler_options *)ctx;
}

static bool
LowerVc7AlphaOnlyOutputsInstr(nir_builder *b, nir_instr *instr, void *data)
{
    uint8_t alphaOnlyMask = *(const uint8_t *)data;
    if (instr->type != nir_instr_type_intrinsic) {
        return false;
    }
    nir_intrinsic_instr *intr = nir_instr_as_intrinsic(instr);
    if (intr->intrinsic != nir_intrinsic_store_output) {
        return false;
    }
    nir_io_semantics sem = nir_intrinsic_io_semantics(intr);
    if (sem.location < FRAG_RESULT_DATA0 ||
        sem.location >= (FRAG_RESULT_DATA0 + VC7_MAX_RENDER_TARGETS)) {
        return false;
    }
    uint32_t rt = (uint32_t)(sem.location - FRAG_RESULT_DATA0);
    if ((alphaOnlyMask & (1u << rt)) == 0u) {
        return false;
    }

    unsigned comp = nir_intrinsic_component(intr);
    nir_def *val  = intr->src[0].ssa;
    b->cursor     = nir_before_instr(instr);

    nir_def *a;
    if (comp <= 3u && (comp + val->num_components) > 3u) {
        a = nir_channel(b, val, 3u - comp);
    } else {
        a = nir_imm_zero(b, 1, val->bit_size);
    }

    nir_def *splat = nir_vec4(b, a, a, a, a);
    intr->num_components = 4;
    nir_src_rewrite(&intr->src[0], splat);
    nir_intrinsic_set_component(intr, 0);
    nir_intrinsic_set_write_mask(intr, 0xf);
    return true;
}

static BOOL CALLBACK
InitVc7SpirvCapsOnce(PINIT_ONCE /*InitOnce*/, PVOID /*Parameter*/, PVOID *Context)
{
    static struct spirv_capabilities spvCaps = {};
    spvCaps.Shader = true;
    spvCaps.Geometry = true;
    spvCaps.Matrix = true;
    spvCaps.ImageQuery = true;
    spvCaps.DerivativeControl = true;
    spvCaps.Sampled1D = true;
    spvCaps.Image1D = true;
    spvCaps.SampledBuffer = true;
    spvCaps.ImageBuffer = true;
    spvCaps.SampledCubeArray = true;
    spvCaps.ImageCubeArray = true;
    spvCaps.ImageGatherExtended = true;
    spvCaps.SampleRateShading = true;
    spvCaps.ImageMSArray = true;
    spvCaps.StorageImageMultisample = true;
    spvCaps.ShaderLayer = true;
    spvCaps.ShaderViewportIndex = true;
    spvCaps.MultiViewport = true;
    spvCaps.StorageImageReadWithoutFormat = true;
    spvCaps.StorageImageWriteWithoutFormat = true;
    spvCaps.ClipDistance = true;
    spvCaps.CullDistance = true;
    spvCaps.DrawParameters = true;
    spvCaps.GroupNonUniform = true;
    spvCaps.VariablePointers = true;
    spvCaps.VariablePointersStorageBuffer = true;
    spvCaps.SignedZeroInfNanPreserve = true;
    spvCaps.DemoteToHelperInvocation = true;
    /* dxbc-spirv always declares PhysicalStorageBuffer64 addressing + Vulkan memory model */
    spvCaps.PhysicalStorageBufferAddresses = true;
    spvCaps.VulkanMemoryModel = true;
    spvCaps.VulkanMemoryModelDeviceScope = true;
    if (Context) {
        *Context = (PVOID)&spvCaps;
    }
    return TRUE;
}

static const struct spirv_capabilities *
GetVc7SpirvCaps(void)
{
    static INIT_ONCE s_Once = INIT_ONCE_STATIC_INIT;
    PVOID ctx = nullptr;
    (void)InitOnceExecuteOnce(&s_Once, InitVc7SpirvCapsOnce, nullptr, &ctx);
    return (const struct spirv_capabilities *)ctx;
}

static nir_shader *
SpirvToPreparedNir(
    const struct v3d_compiler *Compiler,
    const uint32_t *Words,
    uint32_t WordCount,
    mesa_shader_stage Stage,
    const char *EntryPoint,
    bool DualSourceBlend,
    uint8_t AlphaOnlyMask,
    const uint8_t *ImageFormats,
    Vc7StageMaps *OutMaps,
    char *ErrBuf,
    size_t ErrBufSize
)
{
    const struct spirv_capabilities *spvCapsPtr = GetVc7SpirvCaps();

    struct Vc7SpirvDbgCtx {
        char  *Buf;
        size_t Size;
        bool   HasError;
    } dbgCtx = { ErrBuf, ErrBufSize, false };
    auto spirvDebugCb = [](void *priv, enum nir_spirv_debug_level level, size_t spirvOffset, const char *message) {
        Vc7SpirvDbgCtx *ctx = (Vc7SpirvDbgCtx *)priv;
        if (!message) return;
#if defined(VC7_ENABLE_DEBUG_DUMPS) && VC7_ENABLE_DEBUG_DUMPS
        if (getenv("VC7_SPIRV_DEBUG") != nullptr || level >= NIR_SPIRV_DEBUG_LEVEL_ERROR) {
            fprintf(stderr, "vc7v3d spirv[%s @%zu]: %s\n",
                    level >= NIR_SPIRV_DEBUG_LEVEL_ERROR ? "ERROR" : (level == NIR_SPIRV_DEBUG_LEVEL_WARNING ? "WARN" : "INFO"),
                    spirvOffset, message);
        }
#endif
        if (level >= NIR_SPIRV_DEBUG_LEVEL_ERROR && ctx && ctx->Buf && ctx->Size > 0) {
            snprintf(ctx->Buf, ctx->Size, "spirv_to_nir @%zu: %s", spirvOffset, message);
            ctx->HasError = true;
        }
    };

    struct spirv_to_nir_options spvOpts = {};
    spvOpts.environment = NIR_SPIRV_VULKAN;
    spvOpts.capabilities = spvCapsPtr;
    spvOpts.ubo_addr_format = nir_address_format_32bit_index_offset;
    spvOpts.ssbo_addr_format = nir_address_format_32bit_index_offset;
    spvOpts.phys_ssbo_addr_format = nir_address_format_64bit_global;
    spvOpts.push_const_addr_format = nir_address_format_logical;
    spvOpts.shared_addr_format = nir_address_format_32bit_offset;
    spvOpts.debug.func = spirvDebugCb;
    spvOpts.debug.private_data = &dbgCtx;
    spvOpts.skip_os_break_in_debug_build = true;

#if defined(VC7_ENABLE_DEBUG_DUMPS) && VC7_ENABLE_DEBUG_DUMPS
    if (getenv("VC7_DUMP_SPIRV") != nullptr) {
        char path[260];
        snprintf(path, sizeof(path), "C:\\RasPutWinTest\\dump_stage%d.spv", (int)Stage);
        FILE *f = fopen(path, "wb");
        if (f) {
            fwrite(Words, 4, WordCount, f);
            fclose(f);
        }
    }
#endif

    nir_shader *nir = spirv_to_nir(
        Words,
        WordCount,
        nullptr,
        Stage,
        EntryPoint ? EntryPoint : "main",
        &spvOpts,
        GetVc7NirOptions()
    );
    if (!nir) {
        if (!dbgCtx.HasError) {
            SetErr(ErrBuf, ErrBufSize, "spirv_to_nir failed (no diagnostic)");
        }
        return nullptr;
    }

    /* Standard Mesa Vulkan -> V3D pre-processing */
    struct nir_lower_sysvals_to_varyings_options sysOpts = {};
    sysOpts.frag_coord   = true;
    sysOpts.point_coord  = true;
    sysOpts.layer_id     = true;
    sysOpts.primitive_id = (Stage == MESA_SHADER_FRAGMENT);
    NIR_PASS(_, nir, nir_lower_sysvals_to_varyings, &sysOpts);

    nir->info.separate_shader = true;

    NIR_PASS(_, nir, nir_lower_variable_initializers,
             (nir_variable_mode)(nir_var_shader_out | nir_var_function_temp | nir_var_shader_temp));
    NIR_PASS(_, nir, nir_lower_returns);
    NIR_PASS(_, nir, nir_inline_functions);
    nir_remove_non_entrypoints(nir);
    NIR_PASS(_, nir, nir_opt_copy_prop);
    NIR_PASS(_, nir, nir_opt_deref);
    NIR_PASS(_, nir, nir_lower_vars_to_ssa);
    NIR_PASS(_, nir, nir_lower_io_vars_to_temporaries, nir_shader_get_entrypoint(nir), nir_var_shader_out);

    /* Lower indirect variable indexing and flatten local arrays */
    NIR_PASS(_, nir, nir_lower_indirect_derefs_to_if_else_trees,
             (nir_variable_mode)(nir_var_function_temp | nir_var_shader_temp), UINT32_MAX);
    NIR_PASS(_, nir, nir_split_var_copies);
    NIR_PASS(_, nir, nir_lower_var_copies);
    NIR_PASS(_, nir, nir_lower_global_vars_to_local);
    NIR_PASS(_, nir, nir_lower_vars_to_ssa);

    /* Lower explicit UBO / SSBO / Shared IO */
    NIR_PASS(_, nir, nir_lower_explicit_io, (nir_variable_mode)(nir_var_mem_ubo | nir_var_mem_ssbo),
             nir_address_format_32bit_index_offset);
    NIR_PASS(_, nir, nir_lower_explicit_io, nir_var_mem_shared,
             nir_address_format_32bit_offset);

    /* Lower system values before descriptor/base-offset folding across all stages so:
     *   - SV_VertexID / SV_InstanceID / SV_PrimitiveID lower to load_vertex_id / load_instance_id
     *   - SYSTEM_VALUE_FIRST_VERTEX / SYSTEM_VALUE_BASE_INSTANCE lower to load_first_vertex /
     *     load_base_instance before LowerVc7DescriptorsInstr folds them to QUNIFORM_DRAW_ID / 0. */
    NIR_PASS(_, nir, nir_lower_system_values);
    if (Stage == MESA_SHADER_COMPUTE) {
        nir_lower_compute_system_values_options csSysOpts = {};
        csSysOpts.has_base_global_invocation_id = false;
        csSysOpts.has_base_workgroup_id         = false;
        NIR_PASS(_, nir, nir_lower_compute_system_values, &csSysOpts);
    }

    /* Remap Vulkan descriptor bindings -> flat V3D indices */
    memset(OutMaps, 0, sizeof(*OutMaps));
    if (ImageFormats != nullptr) {
        memcpy(OutMaps->ImageFormats, ImageFormats, VC7_MAX_UAVS);
    }
    nir_shader_instructions_pass(nir, LowerVc7DescriptorsInstr, nir_metadata_control_flow, OutMaps);

    /* D3D11 buffer robustness for dynamic UBO / SSBO loads (e.g. Ubershaders):
     * Fold constant offset expressions first so static CB loads stay untouched (0 overhead,
     * clamped to DummyZeroGpuVa in WriteUniformStream), while dynamic runtime-indexed loads
     * clamp the hardware address to 0 and select D3D11-compliant 0 when out of bounds. */
    NIR_PASS(_, nir, nir_opt_copy_prop);
    NIR_PASS(_, nir, nir_opt_constant_folding);
    auto lowerD3d11DynamicBufLoad = [](nir_builder *b, nir_intrinsic_instr *intr, void * /*cbData*/) -> bool {
        if (intr->intrinsic != nir_intrinsic_load_ubo &&
            intr->intrinsic != nir_intrinsic_load_ssbo) {
            return false;
        }
        if (nir_src_is_const(intr->src[1])) {
            return false;
        }
        b->cursor            = nir_before_instr(&intr->instr);
        unsigned numComps    = intr->def.num_components;
        unsigned bitSize     = intr->def.bit_size;
        uint32_t accessBytes = numComps * (bitSize / 8u);
        nir_def *bufIdx      = intr->src[0].ssa;
        nir_def *origOff     = intr->src[1].ssa;
        nir_def *bufSize     = (intr->intrinsic == nir_intrinsic_load_ubo)
                                   ? nir_get_ubo_size(b, 32, bufIdx)
                                   : nir_get_ssbo_size(b, 32, bufIdx);
        nir_def *maxOff      = nir_iadd_imm(b, origOff, (int64_t)(accessBytes > 0u ? (accessBytes - 1u) : 0u));
        nir_def *inBounds    = nir_iand(b, nir_ult(b, origOff, bufSize), nir_ult(b, maxOff, bufSize));
        nir_def *clampedOff  = nir_bcsel(b, inBounds, origOff, nir_imm_int(b, 0));

        nir_instr *clonedInstr        = nir_instr_clone(b->shader, &intr->instr);
        nir_intrinsic_instr *clonedOp = nir_instr_as_intrinsic(clonedInstr);
        nir_builder_instr_insert(b, clonedInstr);
        nir_src_rewrite(&clonedOp->src[1], clampedOff);

        nir_def *zeroScalar = nir_imm_zero(b, 1, bitSize);
        nir_def *comps[NIR_MAX_VEC_COMPONENTS];
        for (unsigned c = 0u; c < numComps; ++c) {
            comps[c] = nir_bcsel(b, inBounds, nir_channel(b, &clonedOp->def, c), zeroScalar);
        }
        nir_def_replace(&intr->def, nir_vec(b, comps, numComps));
        return true;
    };
    nir_shader_intrinsics_pass(nir, lowerD3d11DynamicBufLoad, nir_metadata_control_flow, nullptr);

    /* Lower shader I/O variables matching Mesa v3dv_pipeline.c:1031-1064 */
    if (Stage == MESA_SHADER_VERTEX) {
        NIR_PASS(_, nir, nir_lower_io_array_vars_to_elements_no_indirects, false);
        /* Deterministic location -> driver_location mapping so vattr_sizes[loc] matches VC7_VERTEX_ATTR.Location */
        nir->num_inputs = 0;
        nir_foreach_shader_in_variable(var, nir) {
            uint32_t loc = (var->data.location >= VERT_ATTRIB_GENERIC0)
                               ? ((uint32_t)var->data.location - (uint32_t)VERT_ATTRIB_GENERIC0)
                               : (uint32_t)var->data.location;
            var->data.driver_location = loc;
            if (loc + 1u > nir->num_inputs) {
                nir->num_inputs = loc + 1u;
            }
        }
        nir_assign_io_var_locations(nir, nir_var_shader_out);
        /* Note: do NOT call nir_lower_io on MESA_SHADER_VERTEX — v3d_compile runs v3d_nir_lower_io itself! */
    } else if (Stage == MESA_SHADER_FRAGMENT) {
        NIR_PASS(_, nir, nir_lower_io_array_vars_to_elements_no_indirects, false);
        NIR_PASS(_, nir, nir_remove_dead_variables, nir_var_shader_out, nullptr);
        if (DualSourceBlend) {
            /* D3D10/11 HLSL dual-source blending outputs SV_Target0 (FRAG_RESULT_DATA0) and
             * SV_Target1 (FRAG_RESULT_DATA1); remap DATA1 -> DATA0/index=1 for nir_lower_blend. */
            nir_foreach_shader_out_variable(var, nir) {
                if (var->data.location == FRAG_RESULT_DATA1) {
                    var->data.location = FRAG_RESULT_DATA0;
                    var->data.index    = 1;
                }
            }
        }
        nir_assign_io_var_locations(nir, nir_var_shader_in);
        nir_assign_io_var_locations(nir, nir_var_shader_out);
        auto typeSizeVec4 = [](const struct glsl_type *type, bool bindless) -> unsigned {
            (void)bindless;
            return (unsigned)glsl_count_attribute_slots(type, false);
        };
        NIR_PASS(_, nir, nir_lower_io, (nir_variable_mode)(nir_var_shader_in | nir_var_shader_out),
                 typeSizeVec4, (nir_lower_io_options)0);
        if (AlphaOnlyMask != 0u) {
            /* V3D 7.1 TLB stores single-channel 8-bit RTs as R8 (channel 0), whereas D3D11
             * DXGI_FORMAT_A8_UNORM writes coverage to SV_Target[rt].a (channel 3). */
            nir_foreach_shader_out_variable(var, nir) {
                if (var->data.location >= FRAG_RESULT_DATA0 &&
                    var->data.location < (int)(FRAG_RESULT_DATA0 + VC7_MAX_RENDER_TARGETS)) {
                    uint32_t rt = (uint32_t)(var->data.location - FRAG_RESULT_DATA0);
                    if ((AlphaOnlyMask & (1u << rt)) != 0u) {
                        var->type               = glsl_vec4_type();
                        var->data.location_frac = 0;
                    }
                }
            }
            nir_shader_instructions_pass(nir, LowerVc7AlphaOnlyOutputsInstr,
                                         nir_metadata_control_flow, &AlphaOnlyMask);
        }
    } else if (Stage == MESA_SHADER_GEOMETRY) {
        NIR_PASS(_, nir, nir_lower_io_array_vars_to_elements_no_indirects, false);
        nir_assign_io_var_locations(nir, nir_var_shader_in);
        nir_assign_io_var_locations(nir, nir_var_shader_out);
    }

    /* For FS, nir_lower_io already ran: the in/out variables have no derefs left but the
     * V3D backend (ntq_setup_fs_inputs / ntq_setup_outputs) still needs them to emit
     * varyings and TLB color writes, so never strip FS I/O variables here. */
    nir_variable_mode deadModes = (nir_variable_mode)(nir_var_uniform | nir_var_mem_ubo | nir_var_mem_ssbo |
                                                      nir_var_shader_temp | nir_var_function_temp);
    if (Stage != MESA_SHADER_FRAGMENT) {
        deadModes = (nir_variable_mode)(deadModes | nir_var_shader_in | nir_var_shader_out);
    }
    NIR_PASS(_, nir, nir_remove_dead_variables, deadModes, nullptr);
    NIR_PASS(_, nir, nir_opt_dce);
    NIR_PASS(_, nir, nir_opt_constant_folding);

    /* Populate nir->info (including system_values_read for uses_vid / uses_iid / uses_pid,
     * outputs_written, inputs_read, and fs.uses_discard), matching Mesa v3dv_pipeline.c. */
    nir_shader_gather_info(nir, nir_shader_get_entrypoint(nir));
    if (OutMaps->ImgCount > nir->info.num_images) {
        nir->info.num_images = OutMaps->ImgCount;
    }
    if (Stage == MESA_SHADER_VERTEX || Stage == MESA_SHADER_GEOMETRY) {
        uint8_t ucpEnables = 0u;
        nir_foreach_shader_out_variable(var, nir) {
            if (var->data.location == VARYING_SLOT_CLIP_DIST0) {
                if (var->data.compact && glsl_type_is_array(var->type)) {
                    unsigned len = glsl_get_length(var->type);
                    if (len > 8u) len = 8u;
                    ucpEnables |= (uint8_t)((((1u << len) - 1u) << var->data.location_frac) & 0xFFu);
                } else {
                    unsigned comps = glsl_get_vector_elements(var->type);
                    if (comps == 0u) comps = 4u;
                    ucpEnables |= (uint8_t)((((1u << comps) - 1u) << var->data.location_frac) & 0xFFu);
                }
            } else if (var->data.location == VARYING_SLOT_CLIP_DIST1) {
                unsigned comps = glsl_get_vector_elements(var->type);
                if (comps == 0u) comps = 4u;
                ucpEnables |= (uint8_t)((((1u << comps) - 1u) << (4u + var->data.location_frac)) & 0xFFu);
            }
        }
        OutMaps->UcpEnables = ucpEnables;
    }
    if (Stage == MESA_SHADER_FRAGMENT) {
        /* V3D's ntq_setup_fs_inputs still iterates nir_var_shader_in variables, and
         * nir_lower_clip_fs (run in v3d_nir_lower_fs_late) only creates the compact
         * VARYING_SLOT_CLIP_DIST0 variable when !shader->info.io_lowered. */
        nir->info.io_lowered = false;
    }

    (void)Compiler;
    return nir;
}

/*
 * Caller MUST hold Compiler->Lock exclusively.
 * Caches up to 16 prepared NIR stage templates (each owned by an isolated ralloc root
 * context and NEVER mutated after insertion) and returns a fresh nir_shader_clone(nullptr, ...)
 * so shared VS reuse and FS blend/format/MSAA variant compiles skip spirv_to_nir + 25 NIR passes.
 */
static bool
PeekStageMapsInNirCacheLocked(
    PVC7_V3D_COMPILER Compiler,
    const uint32_t *Words,
    uint32_t WordCount,
    uint32_t SpirvCrc32,
    mesa_shader_stage Stage,
    const char *EntryName,
    Vc7StageMaps *OutMaps
)
{
    if (!Compiler || !Words || WordCount == 0u || WordCount > VC7_NIR_CACHE_MAX_WORDS || !EntryName || !OutMaps) {
        return false;
    }
    const size_t byteBytes = (size_t)WordCount * sizeof(uint32_t);
    uint8_t zeroImgFmt[VC7_MAX_UAVS] = {};
    for (uint32_t i = 0u; i < VC7_NIR_CACHE_SLOTS; ++i) {
        Vc7PreparedNirEntry *e = &Compiler->NirCache[i];
        if (e->Nir != nullptr &&
            e->Stage == (uint8_t)Stage &&
            e->WordCount == WordCount &&
            e->SpirvCrc32 == SpirvCrc32 &&
            e->DualSourceBlend == 0u &&
            e->AlphaOnlyMask == 0u &&
            memcmp(e->ImageFormats, zeroImgFmt, VC7_MAX_UAVS) == 0 &&
            strcmp(e->EntryName, EntryName) == 0 &&
            memcmp(e->SpirvCopy, Words, byteBytes) == 0) {
            e->LastUseTick = ++Compiler->NirCacheTick;
            *OutMaps       = e->Maps;
            return true;
        }
    }
    return false;
}

static nir_shader *
GetOrPrepareStageNirLocked(
    PVC7_V3D_COMPILER Compiler,
    const uint32_t *Words,
    uint32_t WordCount,
    mesa_shader_stage Stage,
    const char *EntryPoint,
    bool DualSourceBlend,
    uint8_t AlphaOnlyMask,
    const uint8_t *ImageFormats,
    Vc7StageMaps *OutMaps,
    char *ErrBuf,
    size_t ErrBufSize
)
{
    const char *ep = (EntryPoint && EntryPoint[0] != '\0') ? EntryPoint : "main";
    size_t epLen   = strlen(ep);
    if (!Compiler || !Words || WordCount == 0u || !OutMaps) {
        SetErr(ErrBuf, ErrBufSize, "Invalid arguments to GetOrPrepareStageNirLocked");
        return nullptr;
    }

    if (WordCount > VC7_NIR_CACHE_MAX_WORDS || epLen >= sizeof(Compiler->NirCache[0].EntryName)) {
        return SpirvToPreparedNir(
            Compiler->Compiler, Words, WordCount, Stage, ep,
            DualSourceBlend, AlphaOnlyMask, ImageFormats, OutMaps, ErrBuf, ErrBufSize);
    }

    uint8_t imgFmt[VC7_MAX_UAVS];
    if (ImageFormats != nullptr) {
        memcpy(imgFmt, ImageFormats, VC7_MAX_UAVS);
    } else {
        memset(imgFmt, 0, VC7_MAX_UAVS);
    }
    const uint8_t swFlag   = DualSourceBlend ? 1u : 0u;
    const size_t byteBytes = (size_t)WordCount * sizeof(uint32_t);
    const uint32_t crc     = util_hash_crc32(Words, byteBytes);

    for (uint32_t i = 0u; i < VC7_NIR_CACHE_SLOTS; ++i) {
        Vc7PreparedNirEntry *e = &Compiler->NirCache[i];
        if (e->Nir != nullptr &&
            e->Stage == (uint8_t)Stage &&
            e->WordCount == WordCount &&
            e->SpirvCrc32 == crc &&
            e->DualSourceBlend == swFlag &&
            e->AlphaOnlyMask == AlphaOnlyMask &&
            memcmp(e->ImageFormats, imgFmt, VC7_MAX_UAVS) == 0 &&
            strcmp(e->EntryName, ep) == 0 &&
            memcmp(e->SpirvCopy, Words, byteBytes) == 0) {
            nir_shader *cloned = nir_shader_clone(nullptr, e->Nir);
            if (!cloned) {
                SetErr(ErrBuf, ErrBufSize, "Out of memory cloning cached NIR stage");
                return nullptr;
            }
            e->LastUseTick = ++Compiler->NirCacheTick;
            *OutMaps       = e->Maps;
            return cloned;
        }
    }

    nir_shader *prepared = SpirvToPreparedNir(
        Compiler->Compiler, Words, WordCount, Stage, ep,
        DualSourceBlend, AlphaOnlyMask, ImageFormats, OutMaps, ErrBuf, ErrBufSize);
    if (!prepared) {
        return nullptr;
    }

    void *rctx = ralloc_context(nullptr);
    uint32_t *spvCopy = rctx ? ralloc_array(rctx, uint32_t, WordCount) : nullptr;
    nir_shader *tmpl  = (rctx && spvCopy) ? nir_shader_clone(rctx, prepared) : nullptr;
    if (tmpl != nullptr) {
        uint32_t victimIdx = 0u;
        uint64_t oldestTick = Compiler->NirCache[0].Nir ? Compiler->NirCache[0].LastUseTick : 0ull;
        for (uint32_t i = 0u; i < VC7_NIR_CACHE_SLOTS; ++i) {
            if (Compiler->NirCache[i].Nir == nullptr) {
                victimIdx = i;
                break;
            }
            if (Compiler->NirCache[i].LastUseTick < oldestTick) {
                oldestTick = Compiler->NirCache[i].LastUseTick;
                victimIdx  = i;
            }
        }
        Vc7PreparedNirEntry *dst = &Compiler->NirCache[victimIdx];
        if (dst->RallocCtx != nullptr) {
            ralloc_free(dst->RallocCtx);
        }
        memset(dst, 0, sizeof(*dst));
        memcpy(spvCopy, Words, byteBytes);
        memcpy(dst->EntryName, ep, epLen + 1u);
        memcpy(dst->ImageFormats, imgFmt, VC7_MAX_UAVS);
        dst->RallocCtx       = rctx;
        dst->Nir             = tmpl;
        dst->SpirvCopy       = spvCopy;
        dst->WordCount       = WordCount;
        dst->SpirvCrc32      = crc;
        dst->LastUseTick     = ++Compiler->NirCacheTick;
        dst->Stage           = (uint8_t)Stage;
        dst->DualSourceBlend = swFlag;
        dst->AlphaOnlyMask   = AlphaOnlyMask;
        dst->Maps            = *OutMaps;
    } else if (rctx != nullptr) {
        ralloc_free(rctx);
    }

    return prepared;
}

static void
FreeQpuBinary(VC7_QPU_BINARY *Bin)
{
    if (!Bin) return;
    free(Bin->Code);
    free(Bin->UniformContents);
    free(Bin->UniformData);
    memset(Bin, 0, sizeof(*Bin));
}

static bool
CopyProgDataToBinary(
    const uint64_t *QpuCode,
    uint32_t QpuBytes,
    const struct v3d_prog_data *BaseData,
    mesa_shader_stage Stage,
    const Vc7StageMaps *Maps,
    VC7_QPU_BINARY *OutBin
)
{
    memset(OutBin, 0, sizeof(*OutBin));
    if (QpuCode && QpuBytes > 0) {
        OutBin->Code = (uint64_t *)malloc(QpuBytes);
        if (!OutBin->Code) {
            return false;
        }
        memcpy(OutBin->Code, QpuCode, QpuBytes);
        OutBin->CodeBytes = QpuBytes;
    }
    if (BaseData) {
        OutBin->Threads     = BaseData->threads;
        OutBin->SingleSeg   = BaseData->single_seg;
        OutBin->TmuDirtyRcl = BaseData->tmu_dirty_rcl;
        OutBin->SpillSize   = BaseData->spill_size;

        uint32_t ucnt = BaseData->uniforms.count;
        if (ucnt > 0) {
            OutBin->UniformContents = (uint32_t *)malloc(ucnt * sizeof(uint32_t));
            OutBin->UniformData     = (uint32_t *)malloc(ucnt * sizeof(uint32_t));
            if (!OutBin->UniformContents || !OutBin->UniformData) {
                FreeQpuBinary(OutBin);
                return false;
            }
            for (uint32_t i = 0; i < ucnt; i++) {
                OutBin->UniformContents[i] = (uint32_t)BaseData->uniforms.contents[i];
                OutBin->UniformData[i]     = BaseData->uniforms.data[i];
            }
            OutBin->UniformCount = ucnt;
        }

        if (Stage == MESA_SHADER_VERTEX) {
            const struct v3d_vs_prog_data *vs = (const struct v3d_vs_prog_data *)BaseData;
            OutBin->VpmInputSize  = vs->vpm_input_size;
            OutBin->VpmOutputSize = vs->vpm_output_size;
            OutBin->UsesVid       = vs->uses_vid;
            OutBin->UsesIid       = vs->uses_iid;
            OutBin->UsesBiid      = vs->uses_biid;
            OutBin->WritesPsiz    = vs->writes_psiz;
            for (uint32_t i = 0; i < VC7_MAX_VERTEX_ATTRIBS && i < V3D_MAX_VS_INPUTS / 4; i++) {
                OutBin->VattrSizes[i] = vs->vattr_sizes[i];
            }
        } else if (Stage == MESA_SHADER_GEOMETRY) {
            const struct v3d_gs_prog_data *gs = (const struct v3d_gs_prog_data *)BaseData;
            OutBin->VpmOutputSize    = gs->vpm_output_size;
            OutBin->WritesPsiz       = gs->writes_psiz;
            OutBin->GsOutPrimType    = gs->out_prim_type;
            OutBin->GsNumInvocations = gs->num_invocations;
            OutBin->GsUsesPid        = gs->uses_pid;
        } else if (Stage == MESA_SHADER_FRAGMENT) {
            const struct v3d_fs_prog_data *fs = (const struct v3d_fs_prog_data *)BaseData;
            OutBin->FsNumInputs             = fs->num_inputs;
            OutBin->FsWritesZ               = fs->writes_z;
            OutBin->FsDisableEz             = fs->disable_ez;
            OutBin->FsUsesCenterW           = fs->uses_center_w;
            OutBin->FsUsesImplicitPointLine = fs->uses_implicit_point_line_varyings;
            OutBin->FsLockScoreboardOnFirstThrsw = fs->lock_scoreboard_on_first_thrsw;
            OutBin->FsUsesPid               = fs->uses_pid;
            for (size_t i = 0; i < 4 && i < ARRAY_SIZE(fs->flat_shade_flags); i++) {
                OutBin->FsFlatShadeFlags[i]     = fs->flat_shade_flags[i];
                OutBin->FsNoperspectiveFlags[i] = fs->noperspective_flags[i];
                OutBin->FsCentroidFlags[i]      = fs->centroid_flags[i];
            }
        } else if (Stage == MESA_SHADER_COMPUTE) {
            const struct v3d_compute_prog_data *cs = (const struct v3d_compute_prog_data *)BaseData;
            OutBin->CsLocalSize[0]       = cs->local_size[0];
            OutBin->CsLocalSize[1]       = cs->local_size[1];
            OutBin->CsLocalSize[2]       = cs->local_size[2];
            OutBin->CsSharedSize         = cs->shared_size;
            OutBin->CsCanUseSupergroups  = cs->can_use_supergroups;
        }
    }

    if (Maps) {
        memcpy(OutBin->UboSlotMap, Maps->UboSlot, sizeof(OutBin->UboSlotMap));
        OutBin->UboCount = Maps->UboCount;
        memcpy(OutBin->TexSlotMap, Maps->TexSlot, sizeof(OutBin->TexSlotMap));
        OutBin->TexCount = Maps->TexCount;
        memcpy(OutBin->SampSlotMap, Maps->SampSlot, sizeof(OutBin->SampSlotMap));
        OutBin->SampCount = Maps->SampCount;
        memcpy(OutBin->SsboSlotMap, Maps->SsboSlot, sizeof(OutBin->SsboSlotMap));
        OutBin->SsboCount = Maps->SsboCount;
        memcpy(OutBin->ImgSlotMap, Maps->ImgSlot, sizeof(OutBin->ImgSlotMap));
        OutBin->ImgCount = Maps->ImgCount;
    }
    return true;
}

static void
DumpQpuIfRequested(const struct v3d_device_info *DevInfo, const uint64_t *Code, uint32_t Bytes, const char *Label)
{
#if defined(VC7_ENABLE_DEBUG_DUMPS) && VC7_ENABLE_DEBUG_DUMPS
    if (getenv("VC7_DUMP_QPU") == nullptr || Code == nullptr) {
        return;
    }
    fprintf(stderr, "=== QPU %s (%u instrs) ===\n", Label, Bytes / 8u);
    for (uint32_t i = 0; i < Bytes / 8u; i++) {
        fprintf(stderr, "  %3u: %016llx  %s\n", i, (unsigned long long)Code[i], v3d_qpu_disasm(DevInfo, Code[i]));
    }
#else
    (void)DevInfo;
    (void)Code;
    (void)Bytes;
    (void)Label;
#endif
}

static void
QuietV3dDebug(const char * /*msg*/, void * /*data*/)
{
}

static enum pipe_format
Vc7ToCanonicalPipeFormat(VC7_PIXEL_FORMAT Fmt)
{
    /* V3D tile buffer holds canonical RGBA channel order (R/B swap happens at TLB load/store). */
    switch (Fmt) {
    case VC7_FMT_B8G8R8A8_SRGB:
    case VC7_FMT_R8G8B8A8_SRGB:      return PIPE_FORMAT_R8G8B8A8_SRGB;
    case VC7_FMT_R10G10B10A2_UNORM:  return PIPE_FORMAT_R10G10B10A2_UNORM;
    case VC7_FMT_R11G11B10_FLOAT:    return PIPE_FORMAT_R11G11B10_FLOAT;
    case VC7_FMT_R16G16B16A16_FLOAT: return PIPE_FORMAT_R16G16B16A16_FLOAT;
    case VC7_FMT_R16G16B16A16_UNORM: return PIPE_FORMAT_R16G16B16A16_UNORM;
    case VC7_FMT_R16G16B16A16_SNORM: return PIPE_FORMAT_R16G16B16A16_SNORM;
    case VC7_FMT_R16G16_FLOAT:       return PIPE_FORMAT_R16G16_FLOAT;
    case VC7_FMT_R16G16_UNORM:       return PIPE_FORMAT_R16G16_UNORM;
    case VC7_FMT_R16G16_SNORM:       return PIPE_FORMAT_R16G16_SNORM;
    case VC7_FMT_R16_FLOAT:          return PIPE_FORMAT_R16_FLOAT;
    case VC7_FMT_R16_UNORM:          return PIPE_FORMAT_R16_UNORM;
    case VC7_FMT_R16_SNORM:          return PIPE_FORMAT_R16_SNORM;
    case VC7_FMT_R8G8_UNORM:         return PIPE_FORMAT_R8G8_UNORM;
    case VC7_FMT_R8G8_SNORM:         return PIPE_FORMAT_R8G8_SNORM;
    case VC7_FMT_R8_UNORM:
    case VC7_FMT_A8_UNORM:           return PIPE_FORMAT_R8_UNORM;
    case VC7_FMT_R8_SNORM:           return PIPE_FORMAT_R8_SNORM;
    case VC7_FMT_R8G8B8A8_SNORM:     return PIPE_FORMAT_R8G8B8A8_SNORM;
    case VC7_FMT_B5G6R5_UNORM:       return PIPE_FORMAT_R5G6B5_UNORM;
    case VC7_FMT_B5G5R5A1_UNORM:     return PIPE_FORMAT_R5G5B5A1_UNORM;
    case VC7_FMT_B4G4R4A4_UNORM:     return PIPE_FORMAT_R4G4B4A4_UNORM;
    default:                         return PIPE_FORMAT_R8G8B8A8_UNORM;
    }
}

static enum pipe_blend_func
Vc7ToPipeBlendFunc(VC7_BLEND_OP Op)
{
    switch (Op) {
    case VC7_BOP_ADD:     return PIPE_BLEND_ADD;
    case VC7_BOP_SUB:     return PIPE_BLEND_SUBTRACT;
    case VC7_BOP_REV_SUB: return PIPE_BLEND_REVERSE_SUBTRACT;
    case VC7_BOP_MIN:     return PIPE_BLEND_MIN;
    case VC7_BOP_MAX:     return PIPE_BLEND_MAX;
    default:              return PIPE_BLEND_ADD;
    }
}

static enum pipe_blendfactor
Vc7ToPipeBlendFactor(VC7_BLEND_FACTOR Bf)
{
    switch (Bf) {
    case VC7_BF_ZERO:            return PIPE_BLENDFACTOR_ZERO;
    case VC7_BF_ONE:             return PIPE_BLENDFACTOR_ONE;
    case VC7_BF_SRC_COLOR:       return PIPE_BLENDFACTOR_SRC_COLOR;
    case VC7_BF_INV_SRC_COLOR:   return PIPE_BLENDFACTOR_INV_SRC_COLOR;
    case VC7_BF_DST_COLOR:       return PIPE_BLENDFACTOR_DST_COLOR;
    case VC7_BF_INV_DST_COLOR:   return PIPE_BLENDFACTOR_INV_DST_COLOR;
    case VC7_BF_SRC_ALPHA:       return PIPE_BLENDFACTOR_SRC_ALPHA;
    case VC7_BF_INV_SRC_ALPHA:   return PIPE_BLENDFACTOR_INV_SRC_ALPHA;
    case VC7_BF_DST_ALPHA:       return PIPE_BLENDFACTOR_DST_ALPHA;
    case VC7_BF_INV_DST_ALPHA:   return PIPE_BLENDFACTOR_INV_DST_ALPHA;
    case VC7_BF_CONST_COLOR:     return PIPE_BLENDFACTOR_CONST_COLOR;
    case VC7_BF_INV_CONST_COLOR: return PIPE_BLENDFACTOR_INV_CONST_COLOR;
    case VC7_BF_CONST_ALPHA:     return PIPE_BLENDFACTOR_CONST_ALPHA;
    case VC7_BF_INV_CONST_ALPHA: return PIPE_BLENDFACTOR_INV_CONST_ALPHA;
    case VC7_BF_SRC_ALPHA_SAT:   return PIPE_BLENDFACTOR_SRC_ALPHA_SATURATE;
    case VC7_BF_SRC1_COLOR:      return PIPE_BLENDFACTOR_SRC1_COLOR;
    case VC7_BF_INV_SRC1_COLOR:  return PIPE_BLENDFACTOR_INV_SRC1_COLOR;
    case VC7_BF_SRC1_ALPHA:      return PIPE_BLENDFACTOR_SRC1_ALPHA;
    case VC7_BF_INV_SRC1_ALPHA:  return PIPE_BLENDFACTOR_INV_SRC1_ALPHA;
    default:                     return PIPE_BLENDFACTOR_ONE;
    }
}

/*
 * Per-stage compiled QPU binary cache (FS, VS, COORD).
 * Caller MUST hold Compiler->Lock exclusively.
 * On hit, CopyProgDataToBinary deep-copies QPU bytes & uniforms into caller-owned memory
 * before Compiler->Lock is released, so LRU eviction never frees memory under an in-flight caller.
 */
static Vc7QpuStageCacheEntry *
FindQpuStageCacheLocked(
    PVC7_V3D_COMPILER Compiler,
    Vc7QpuCacheKind Kind,
    const uint32_t *Words,
    uint32_t WordCount,
    uint32_t SpirvCrc32,
    const char *EntryName,
    const void *KeyBytes,
    size_t KeySize,
    uint8_t DualSourceBlend,
    uint8_t AlphaOnlyMask,
    const uint8_t ImageFormats[VC7_MAX_UAVS]
)
{
    if (!Compiler || !Words || WordCount == 0u || WordCount > VC7_NIR_CACHE_MAX_WORDS || !EntryName || !KeyBytes) {
        return nullptr;
    }
    const size_t spvBytes = (size_t)WordCount * sizeof(uint32_t);
    for (uint32_t i = 0u; i < VC7_QPU_STAGE_CACHE_SLOTS; ++i) {
        Vc7QpuStageCacheEntry *e = &Compiler->QpuCache[i];
        if (e->Kind != Kind ||
            e->Code == nullptr ||
            e->ProgData == nullptr ||
            e->WordCount != WordCount ||
            e->SpirvCrc32 != SpirvCrc32 ||
            e->DualSourceBlend != DualSourceBlend ||
            e->AlphaOnlyMask != AlphaOnlyMask) {
            continue;
        }
        const void *entryKey = (Kind == Vc7QpuKindFs) ? (const void *)&e->Key.Fs : (const void *)&e->Key.Vs;
        if (memcmp(entryKey, KeyBytes, KeySize) != 0) {
            continue;
        }
        if (Kind == Vc7QpuKindFs && ImageFormats != nullptr &&
            memcmp(e->ImageFormats, ImageFormats, VC7_MAX_UAVS) != 0) {
            continue;
        }
        if (strcmp(e->EntryName, EntryName) != 0) {
            continue;
        }
        if (memcmp(e->SpirvCopy, Words, spvBytes) != 0) {
            continue;
        }
        e->LastUseTick = ++Compiler->QpuCacheTick;
        return e;
    }
    return nullptr;
}

static bool
InsertQpuStageCacheLocked(
    PVC7_V3D_COMPILER Compiler,
    Vc7QpuCacheKind Kind,
    const uint32_t *Words,
    uint32_t WordCount,
    uint32_t SpirvCrc32,
    const char *EntryName,
    const void *KeyBytes,
    size_t KeySize,
    uint8_t DualSourceBlend,
    uint8_t AlphaOnlyMask,
    const uint8_t ImageFormats[VC7_MAX_UAVS],
    uint64_t *Code,
    uint32_t CodeBytes,
    struct v3d_prog_data *ProgData,
    const Vc7StageMaps *Maps
)
{
    if (!Compiler || !Words || WordCount == 0u || WordCount > VC7_NIR_CACHE_MAX_WORDS ||
        !EntryName || !KeyBytes || !Code || !ProgData || !Maps) {
        return false;
    }
    size_t epLen = strlen(EntryName);
    if (epLen >= sizeof(Compiler->QpuCache[0].EntryName)) {
        return false;
    }
    const size_t spvBytes = (size_t)WordCount * sizeof(uint32_t);
    uint32_t *spvCopy = (uint32_t *)malloc(spvBytes);
    if (!spvCopy) {
        return false;
    }
    memcpy(spvCopy, Words, spvBytes);

    uint32_t victimIdx = 0u;
    uint64_t oldestTick = (Compiler->QpuCache[0].Kind != Vc7QpuKindNone) ? Compiler->QpuCache[0].LastUseTick : 0ull;
    for (uint32_t i = 0u; i < VC7_QPU_STAGE_CACHE_SLOTS; ++i) {
        if (Compiler->QpuCache[i].Kind == Vc7QpuKindNone) {
            victimIdx = i;
            break;
        }
        if (Compiler->QpuCache[i].LastUseTick < oldestTick) {
            oldestTick = Compiler->QpuCache[i].LastUseTick;
            victimIdx  = i;
        }
    }

    Vc7QpuStageCacheEntry *dst = &Compiler->QpuCache[victimIdx];
    if (dst->Code != nullptr) {
        free(dst->Code);
    }
    if (dst->ProgData != nullptr) {
        ralloc_free(dst->ProgData);
    }
    if (dst->SpirvCopy != nullptr) {
        free(dst->SpirvCopy);
    }
    memset(dst, 0, sizeof(*dst));

    dst->Code            = Code;
    dst->CodeBytes       = CodeBytes;
    dst->ProgData        = ProgData;
    dst->SpirvCopy       = spvCopy;
    dst->WordCount       = WordCount;
    dst->SpirvCrc32      = SpirvCrc32;
    dst->LastUseTick     = ++Compiler->QpuCacheTick;
    dst->Kind            = Kind;
    dst->DualSourceBlend = DualSourceBlend;
    dst->AlphaOnlyMask   = AlphaOnlyMask;
    if (ImageFormats != nullptr) {
        memcpy(dst->ImageFormats, ImageFormats, VC7_MAX_UAVS);
    }
    memcpy(dst->EntryName, EntryName, epLen + 1u);
    if (Kind == Vc7QpuKindFs) {
        memcpy(&dst->Key.Fs, KeyBytes, KeySize);
    } else {
        memcpy(&dst->Key.Vs, KeyBytes, KeySize);
    }
    dst->Maps = *Maps;
    return true;
}

extern "C" bool
Vc7V3dCompileGraphicsSpirvEx(
    PVC7_V3D_COMPILER Compiler,
    const uint32_t *VsSpirv, uint32_t VsWords, const char *VsEntry,
    const uint32_t *GsSpirv, uint32_t GsWords, const char *GsEntry,
    const uint32_t *FsSpirv, uint32_t FsWords, const char *FsEntry,
    const VC7_FS_COMPILE_KEY *Key,
    VC7_COMPILED_GRAPHICS *OutProg,
    char *ErrBuf,
    size_t ErrBufSize
)
{
    if (!Compiler || !VsSpirv || !FsSpirv || !OutProg) {
        SetErr(ErrBuf, ErrBufSize, "Invalid arguments to Vc7V3dCompileGraphicsSpirvEx");
        return false;
    }
    memset(OutProg, 0, sizeof(*OutProg));

    const bool hasGs            = (GsSpirv != nullptr && GsWords > 0u);
    const bool swBlend          = (Key != nullptr && Key->SoftwareBlend);
    const uint8_t swFlag        = swBlend ? 1u : 0u;
    const uint8_t alphaOnlyMask = Key ? Key->AlphaOnlyMask : 0u;
    const char *vsEp            = (VsEntry && VsEntry[0] != '\0') ? VsEntry : "main";
    const char *fsEp            = (FsEntry && FsEntry[0] != '\0') ? FsEntry : "main";
    uint8_t fsImgFormats[VC7_MAX_UAVS];
    if (Key != nullptr) {
        memcpy(fsImgFormats, Key->ImageFormats, VC7_MAX_UAVS);
    } else {
        memset(fsImgFormats, 0, VC7_MAX_UAVS);
    }
    const bool canCacheVs = (VsWords > 0u && VsWords <= VC7_NIR_CACHE_MAX_WORDS &&
                             strlen(vsEp) < sizeof(Compiler->QpuCache[0].EntryName));
    const bool canCacheFs = (FsWords > 0u && FsWords <= VC7_NIR_CACHE_MAX_WORDS &&
                             strlen(fsEp) < sizeof(Compiler->QpuCache[0].EntryName));
    const uint32_t vsCrc  = canCacheVs ? util_hash_crc32(VsSpirv, (size_t)VsWords * sizeof(uint32_t)) : 0u;
    const uint32_t fsCrc  = canCacheFs ? util_hash_crc32(FsSpirv, (size_t)FsWords * sizeof(uint32_t)) : 0u;

    AcquireSRWLockExclusive(&Compiler->Lock);

    Vc7StageMaps vsMaps = {}, gsMaps = {}, fsMaps = {};
    nir_shader *vsNir    = nullptr;
    nir_shader *coordNir = nullptr;
    nir_shader *gsNir    = nullptr;
    nir_shader *gsBinNir = nullptr;
    nir_shader *fsNir    = nullptr;

    struct v3d_prog_data *fsProgData    = nullptr;
    struct v3d_prog_data *gsProgData    = nullptr;
    struct v3d_prog_data *gsBinProgData = nullptr;
    struct v3d_prog_data *vsProgData    = nullptr;
    struct v3d_prog_data *csProgData    = nullptr;
    uint64_t *fsCode    = nullptr;
    uint64_t *gsCode    = nullptr;
    uint64_t *gsBinCode = nullptr;
    uint64_t *vsCode    = nullptr;
    uint64_t *csCode    = nullptr;
    uint32_t fsCodeBytes = 0u, gsCodeBytes = 0u, gsBinCodeBytes = 0u, vsCodeBytes = 0u, csCodeBytes = 0u;
    bool fsFromCache = false, vsFromCache = false, csFromCache = false;
    int progId = Compiler->NextProgramId++;

    auto cleanupAll = [&]() {
        if (!csFromCache) { free(csCode); if (csProgData) ralloc_free(csProgData); }
        if (!vsFromCache) { free(vsCode); if (vsProgData) ralloc_free(vsProgData); }
        if (!fsFromCache) { free(fsCode); if (fsProgData) ralloc_free(fsProgData); }
        if (gsBinCode)    { free(gsBinCode); }
        if (gsBinProgData){ ralloc_free(gsBinProgData); }
        if (gsCode)       { free(gsCode); }
        if (gsProgData)   { ralloc_free(gsProgData); }
        if (gsBinNir)     { ralloc_free(gsBinNir); }
        if (gsNir)        { ralloc_free(gsNir); }
        if (coordNir)     { ralloc_free(coordNir); }
        if (vsNir)        { ralloc_free(vsNir); }
        if (fsNir)        { ralloc_free(fsNir); }
        ReleaseSRWLockExclusive(&Compiler->Lock);
    };

    if (hasGs) {
        gsNir = GetOrPrepareStageNirLocked(
            Compiler, GsSpirv, GsWords, MESA_SHADER_GEOMETRY, GsEntry, false, 0u, nullptr, &gsMaps, ErrBuf, ErrBufSize);
        if (!gsNir) {
            cleanupAll();
            return false;
        }
    }

    /* 1. Compile (or fetch cached) Fragment Shader first so we get fs_prog_data->input_slots!
     * V3D 7.1 has no fixed-function user clip plane hardware; extract active SV_ClipDistance planes
     * from the last pre-rasterizer stage (peeking NirCache without cloning when warm). */
    uint8_t ucpEnables = 0u;
    if (hasGs) {
        ucpEnables = gsMaps.UcpEnables;
    } else if (canCacheVs &&
               PeekStageMapsInNirCacheLocked(Compiler, VsSpirv, VsWords, vsCrc, MESA_SHADER_VERTEX, vsEp, &vsMaps)) {
        ucpEnables = vsMaps.UcpEnables;
    } else {
        vsNir = GetOrPrepareStageNirLocked(
            Compiler, VsSpirv, VsWords, MESA_SHADER_VERTEX, vsEp, false, 0u, nullptr, &vsMaps, ErrBuf, ErrBufSize);
        if (!vsNir) {
            cleanupAll();
            return false;
        }
        ucpEnables = vsMaps.UcpEnables;
    }

    struct v3d_fs_key fsKey;
    memset(&fsKey, 0, sizeof(fsKey));
    fsKey.base.sampler_is_32b = (Key && Key->SamplerIs32b != 0) ? Key->SamplerIs32b : 0xFFFFFFFFu;
    fsKey.cbufs               = (Key && Key->CbufMask != 0) ? Key->CbufMask : 0x1u;
    fsKey.swap_color_rb       = Key ? Key->SwapColorRbMask : 0u;
    fsKey.f32_color_rb        = Key ? Key->F32ColorRbMask : 0u;
    fsKey.norm_16             = Key ? Key->Norm16Mask : 0u;
    fsKey.snorm               = Key ? Key->SnormMask : 0u;
    fsKey.ucp_enables         = ucpEnables;
    if (hasGs && gsNir) {
        fsKey.is_points = (gsNir->info.gs.output_primitive == MESA_PRIM_POINTS);
        fsKey.is_lines  = (gsNir->info.gs.output_primitive == MESA_PRIM_LINE_STRIP ||
                           gsNir->info.gs.output_primitive == MESA_PRIM_LINES);
    } else {
        fsKey.is_points = Key ? Key->IsPoints : false;
        fsKey.is_lines  = Key ? Key->IsLines : false;
    }
    fsKey.msaa                     = Key ? Key->Msaa : false;
    fsKey.sample_alpha_to_coverage = Key ? Key->SampleAlphaToCoverage : false;
    fsKey.point_coord_upper_left   = true;
    fsKey.has_gs                   = hasGs;
    /* A zeroed key means PIPE_LOGICOP_CLEAR (0): the FS would read the TLB and write 0.
     * D3D11 / Vulkan default with logic ops disabled is COPY (matches v3dv). */
    fsKey.logicop_func = PIPE_LOGICOP_COPY;
    if (swBlend && Key) {
        fsKey.software_blend            = true;
        fsKey.color_fmt[0].format       = Vc7ToCanonicalPipeFormat(Key->Rt0Format);
        fsKey.color_fmt[0].swizzle[0]   = PIPE_SWIZZLE_X;
        fsKey.color_fmt[0].swizzle[1]   = PIPE_SWIZZLE_Y;
        fsKey.color_fmt[0].swizzle[2]   = PIPE_SWIZZLE_Z;
        fsKey.color_fmt[0].swizzle[3]   = PIPE_SWIZZLE_W;
        if (Key->Rt0Format == VC7_FMT_A8_UNORM) {
            auto mapA8Factor = [](VC7_BLEND_FACTOR bf) -> enum pipe_blendfactor {
                switch (bf) {
                case VC7_BF_DST_ALPHA:      return PIPE_BLENDFACTOR_DST_COLOR;
                case VC7_BF_INV_DST_ALPHA:  return PIPE_BLENDFACTOR_INV_DST_COLOR;
                case VC7_BF_SRC1_ALPHA:     return PIPE_BLENDFACTOR_SRC1_COLOR;
                case VC7_BF_INV_SRC1_ALPHA: return PIPE_BLENDFACTOR_INV_SRC1_COLOR;
                case VC7_BF_SRC_ALPHA_SAT:  return PIPE_BLENDFACTOR_ONE;
                default:                    return Vc7ToPipeBlendFactor(bf);
                }
            };
            fsKey.blend[0].rgb_func         = Vc7ToPipeBlendFunc(Key->BlendAlphaOp);
            fsKey.blend[0].rgb_src_factor   = mapA8Factor(Key->BlendSrcAlpha);
            fsKey.blend[0].rgb_dst_factor   = mapA8Factor(Key->BlendDstAlpha);
            fsKey.blend[0].alpha_func       = Vc7ToPipeBlendFunc(Key->BlendAlphaOp);
            fsKey.blend[0].alpha_src_factor = PIPE_BLENDFACTOR_ONE;
            fsKey.blend[0].alpha_dst_factor = PIPE_BLENDFACTOR_ZERO;
        } else {
            fsKey.blend[0].rgb_func         = Vc7ToPipeBlendFunc(Key->BlendColorOp);
            fsKey.blend[0].rgb_src_factor   = Vc7ToPipeBlendFactor(Key->BlendSrcColor);
            fsKey.blend[0].rgb_dst_factor   = Vc7ToPipeBlendFactor(Key->BlendDstColor);
            fsKey.blend[0].alpha_func       = Vc7ToPipeBlendFunc(Key->BlendAlphaOp);
            fsKey.blend[0].alpha_src_factor = Vc7ToPipeBlendFactor(Key->BlendSrcAlpha);
            fsKey.blend[0].alpha_dst_factor = Vc7ToPipeBlendFactor(Key->BlendDstAlpha);
        }
    }

    if (canCacheFs) {
        Vc7QpuStageCacheEntry *hit = FindQpuStageCacheLocked(
            Compiler, Vc7QpuKindFs, FsSpirv, FsWords, fsCrc, fsEp,
            &fsKey, sizeof(fsKey), swFlag, alphaOnlyMask, fsImgFormats);
        if (hit != nullptr) {
            fsCode      = hit->Code;
            fsCodeBytes = hit->CodeBytes;
            fsProgData  = hit->ProgData;
            fsMaps      = hit->Maps;
            fsFromCache = true;
        }
    }
    if (!fsFromCache) {
        fsNir = GetOrPrepareStageNirLocked(
            Compiler, FsSpirv, FsWords, MESA_SHADER_FRAGMENT, fsEp, swBlend, alphaOnlyMask,
            Key ? Key->ImageFormats : nullptr, &fsMaps, ErrBuf, ErrBufSize);
        if (!fsNir) {
            cleanupAll();
            return false;
        }
        fsCode = v3d_compile(
            Compiler->Compiler,
            &fsKey.base,
            &fsProgData,
            fsNir,
            QuietV3dDebug,
            nullptr,
            progId, 0,
            &fsCodeBytes
        );
        if (!fsCode || !fsProgData) {
            cleanupAll();
            SetErr(ErrBuf, ErrBufSize, "v3d_compile(FS) failed");
            return false;
        }
    }
    struct v3d_fs_prog_data *fsData = (struct v3d_fs_prog_data *)fsProgData;

    /* 2. Optional Geometry Shader (RCL + BCL binning) matched to FS input_slots */
    if (hasGs) {
        gsBinNir = nir_shader_clone(nullptr, gsNir);
        if (!gsBinNir) {
            cleanupAll();
            SetErr(ErrBuf, ErrBufSize, "Out of memory cloning GS NIR");
            return false;
        }
        const bool gsWritesPsiz = (gsNir->info.outputs_written & VARYING_BIT_PSIZ) != 0;

        struct v3d_gs_key gsKey;
        memset(&gsKey, 0, sizeof(gsKey));
        gsKey.base.sampler_is_32b         = fsKey.base.sampler_is_32b;
        gsKey.base.is_last_geometry_stage = true;
        gsKey.is_coord                    = false;
        gsKey.per_vertex_point_size       = gsWritesPsiz;
        gsKey.num_used_outputs            = fsData->num_inputs;
        for (uint32_t i = 0; i < fsData->num_inputs && i < V3D_MAX_FS_INPUTS; i++) {
            gsKey.used_outputs[i] = fsData->input_slots[i];
        }

        gsCode = v3d_compile(
            Compiler->Compiler,
            &gsKey.base,
            &gsProgData,
            gsNir,
            QuietV3dDebug,
            nullptr,
            progId, 3,
            &gsCodeBytes
        );
        if (!gsCode || !gsProgData) {
            cleanupAll();
            SetErr(ErrBuf, ErrBufSize, "v3d_compile(GS) failed");
            return false;
        }

        struct v3d_gs_key gsBinKey;
        memset(&gsBinKey, 0, sizeof(gsBinKey));
        gsBinKey.base.sampler_is_32b         = fsKey.base.sampler_is_32b;
        gsBinKey.base.is_last_geometry_stage = true;
        gsBinKey.is_coord                    = true;
        gsBinKey.per_vertex_point_size       = gsWritesPsiz;
        gsBinKey.num_used_outputs            = 0;

        gsBinCode = v3d_compile(
            Compiler->Compiler,
            &gsBinKey.base,
            &gsBinProgData,
            gsBinNir,
            QuietV3dDebug,
            nullptr,
            progId, 4,
            &gsBinCodeBytes
        );
        if (!gsBinCode || !gsBinProgData) {
            cleanupAll();
            SetErr(ErrBuf, ErrBufSize, "v3d_compile(GS_BIN) failed");
            return false;
        }
    }

    /* 3. Build VS & COORD lookup keys (per_vertex_point_size is a pure function of VsSpirv+vsEp) */
    const uint32_t shiftedVaSwapMask = Key
        ? (uint32_t)(((uint64_t)Key->VaSwapRbMask) << (uint32_t)VERT_ATTRIB_GENERIC0)
        : 0u;

    struct v3d_vs_key vsLookupKey;
    memset(&vsLookupKey, 0, sizeof(vsLookupKey));
    vsLookupKey.base.sampler_is_32b         = fsKey.base.sampler_is_32b;
    vsLookupKey.base.is_last_geometry_stage = !hasGs;
    vsLookupKey.is_coord                    = false;
    vsLookupKey.va_swap_rb_mask             = shiftedVaSwapMask;
    vsLookupKey.clamp_color                 = Key ? Key->ClampColor : false;
    if (hasGs) {
        const struct v3d_gs_prog_data *gsData = (const struct v3d_gs_prog_data *)gsProgData;
        vsLookupKey.num_used_outputs = gsData->num_inputs;
        for (uint32_t i = 0; i < gsData->num_inputs && i < V3D_MAX_ANY_STAGE_INPUTS; i++) {
            vsLookupKey.used_outputs[i] = gsData->input_slots[i];
        }
    } else {
        vsLookupKey.num_used_outputs = fsData->num_inputs;
        for (uint32_t i = 0; i < fsData->num_inputs && i < V3D_MAX_ANY_STAGE_INPUTS; i++) {
            vsLookupKey.used_outputs[i] = fsData->input_slots[i];
        }
    }

    struct v3d_vs_key csLookupKey;
    memset(&csLookupKey, 0, sizeof(csLookupKey));
    csLookupKey.base.sampler_is_32b         = vsLookupKey.base.sampler_is_32b;
    csLookupKey.base.is_last_geometry_stage = !hasGs;
    csLookupKey.is_coord                    = true;
    csLookupKey.va_swap_rb_mask             = vsLookupKey.va_swap_rb_mask;
    if (hasGs) {
        const struct v3d_gs_prog_data *gsBinData = (const struct v3d_gs_prog_data *)gsBinProgData;
        csLookupKey.num_used_outputs = gsBinData->num_inputs;
        for (uint32_t i = 0; i < gsBinData->num_inputs && i < V3D_MAX_ANY_STAGE_INPUTS; i++) {
            csLookupKey.used_outputs[i] = gsBinData->input_slots[i];
        }
    } else {
        csLookupKey.num_used_outputs = 0;
    }

    if (canCacheVs) {
        Vc7QpuStageCacheEntry *vsHit = FindQpuStageCacheLocked(
            Compiler, Vc7QpuKindVs, VsSpirv, VsWords, vsCrc, vsEp,
            &vsLookupKey, sizeof(vsLookupKey), 0u, 0u, nullptr);
        if (vsHit != nullptr) {
            vsCode      = vsHit->Code;
            vsCodeBytes = vsHit->CodeBytes;
            vsProgData  = vsHit->ProgData;
            vsMaps      = vsHit->Maps;
            vsFromCache = true;
        }
        Vc7QpuStageCacheEntry *csHit = FindQpuStageCacheLocked(
            Compiler, Vc7QpuKindCoord, VsSpirv, VsWords, vsCrc, vsEp,
            &csLookupKey, sizeof(csLookupKey), 0u, 0u, nullptr);
        if (csHit != nullptr) {
            csCode      = csHit->Code;
            csCodeBytes = csHit->CodeBytes;
            csProgData  = csHit->ProgData;
            if (!vsFromCache) {
                vsMaps = csHit->Maps;
            }
            csFromCache = true;
        }
    }

    if (!vsFromCache || !csFromCache) {
        if (vsNir == nullptr) {
            vsNir = GetOrPrepareStageNirLocked(
                Compiler, VsSpirv, VsWords, MESA_SHADER_VERTEX, vsEp, false, 0u, nullptr, &vsMaps, ErrBuf, ErrBufSize);
            if (!vsNir) {
                cleanupAll();
                return false;
            }
        }
        const bool vsWritesPsiz = (vsNir->info.outputs_written & VARYING_BIT_PSIZ) != 0;

        if (!vsFromCache && !csFromCache) {
            coordNir = nir_shader_clone(nullptr, vsNir);
            if (!coordNir) {
                cleanupAll();
                SetErr(ErrBuf, ErrBufSize, "Out of memory cloning VS NIR");
                return false;
            }
        }

        if (!vsFromCache) {
            struct v3d_vs_key vsKey = vsLookupKey;
            vsKey.per_vertex_point_size = vsWritesPsiz;
            vsCode = v3d_compile(
                Compiler->Compiler,
                &vsKey.base,
                &vsProgData,
                vsNir,
                QuietV3dDebug,
                nullptr,
                progId, 1,
                &vsCodeBytes
            );
            if (!vsCode || !vsProgData) {
                cleanupAll();
                SetErr(ErrBuf, ErrBufSize, "v3d_compile(VS) failed");
                return false;
            }
        }

        if (!csFromCache) {
            nir_shader *coordInput = coordNir ? coordNir : vsNir;
            struct v3d_vs_key csKey = csLookupKey;
            csKey.per_vertex_point_size = vsWritesPsiz;
            csCode = v3d_compile(
                Compiler->Compiler,
                &csKey.base,
                &csProgData,
                coordInput,
                QuietV3dDebug,
                nullptr,
                progId, 2,
                &csCodeBytes
            );
            if (!csCode || !csProgData) {
                cleanupAll();
                SetErr(ErrBuf, ErrBufSize, "v3d_compile(COORD) failed");
                return false;
            }
        }
    }

    /* Compute V3D 7.1 VPM allocation config via Mesa v3d_compute_vpm_config */
    struct vpm_config vpmBin = {}, vpmVs = {};
    v3d_compute_vpm_config(
        &Compiler->DevInfo,
        (struct v3d_vs_prog_data *)csProgData,
        (struct v3d_vs_prog_data *)vsProgData,
        (struct v3d_gs_prog_data *)gsBinProgData,
        (struct v3d_gs_prog_data *)gsProgData,
        &vpmBin,
        &vpmVs
    );

    DumpQpuIfRequested(&Compiler->DevInfo, csCode, csCodeBytes, "COORD");
    DumpQpuIfRequested(&Compiler->DevInfo, vsCode, vsCodeBytes, "VS");
    if (hasGs) {
        DumpQpuIfRequested(&Compiler->DevInfo, gsBinCode, gsBinCodeBytes, "GS_BIN");
        DumpQpuIfRequested(&Compiler->DevInfo, gsCode,    gsCodeBytes,    "GS");
    }
    DumpQpuIfRequested(&Compiler->DevInfo, fsCode, fsCodeBytes, "FS");

    bool copyOk =
        CopyProgDataToBinary(csCode, csCodeBytes, csProgData, MESA_SHADER_VERTEX,   &vsMaps, &OutProg->Coord) &&
        CopyProgDataToBinary(vsCode, vsCodeBytes, vsProgData, MESA_SHADER_VERTEX,   &vsMaps, &OutProg->Vs) &&
        CopyProgDataToBinary(fsCode, fsCodeBytes, fsProgData, MESA_SHADER_FRAGMENT, &fsMaps, &OutProg->Fs);
    OutProg->Fs.FsSoftwareBlend = swBlend;
    OutProg->HasGs = hasGs;
    if (copyOk && hasGs) {
        copyOk =
            CopyProgDataToBinary(gsBinCode, gsBinCodeBytes, gsBinProgData, MESA_SHADER_GEOMETRY, &gsMaps, &OutProg->GsBin) &&
            CopyProgDataToBinary(gsCode,    gsCodeBytes,    gsProgData,    MESA_SHADER_GEOMETRY, &gsMaps, &OutProg->Gs);
    }

    OutProg->VpmBinAs      = vpmBin.As;
    OutProg->VpmBinVc      = vpmBin.Vc;
    OutProg->VpmBinVe      = vpmBin.Ve;
    OutProg->VpmVsAs       = vpmVs.As;
    OutProg->VpmVsVc       = vpmVs.Vc;
    OutProg->VpmVsVe       = vpmVs.Ve;
    OutProg->VpmBinGsWidth = vpmBin.gs_width;
    OutProg->VpmBinGd      = vpmBin.Gd;
    OutProg->VpmBinGv      = vpmBin.Gv;
    OutProg->VpmGsWidth    = vpmVs.gs_width;
    OutProg->VpmGd         = vpmVs.Gd;
    OutProg->VpmGv         = vpmVs.Gv;

    /* Insert newly-compiled stages AFTER CopyProgDataToBinary completes so LRU eviction
     * can never touch an in-flight pointer. */
    if (copyOk) {
        if (!fsFromCache && canCacheFs &&
            InsertQpuStageCacheLocked(
                Compiler, Vc7QpuKindFs, FsSpirv, FsWords, fsCrc, fsEp,
                &fsKey, sizeof(fsKey), swFlag, alphaOnlyMask, fsImgFormats,
                fsCode, fsCodeBytes, fsProgData, &fsMaps)) {
            fsFromCache = true;
        }
        if (!vsFromCache && canCacheVs &&
            InsertQpuStageCacheLocked(
                Compiler, Vc7QpuKindVs, VsSpirv, VsWords, vsCrc, vsEp,
                &vsLookupKey, sizeof(vsLookupKey), 0u, 0u, nullptr,
                vsCode, vsCodeBytes, vsProgData, &vsMaps)) {
            vsFromCache = true;
        }
        if (!csFromCache && canCacheVs &&
            InsertQpuStageCacheLocked(
                Compiler, Vc7QpuKindCoord, VsSpirv, VsWords, vsCrc, vsEp,
                &csLookupKey, sizeof(csLookupKey), 0u, 0u, nullptr,
                csCode, csCodeBytes, csProgData, &vsMaps)) {
            csFromCache = true;
        }
    }

    cleanupAll();
    if (!copyOk) {
        Vc7V3dFreeGraphics(OutProg);
        SetErr(ErrBuf, ErrBufSize, "Out of memory copying QPU graphics binary");
        return false;
    }
    return true;
}

extern "C" bool
Vc7V3dCompileGraphicsSpirv(
    PVC7_V3D_COMPILER Compiler,
    const uint32_t *VsSpirv, uint32_t VsWords, const char *VsEntry,
    const uint32_t *FsSpirv, uint32_t FsWords, const char *FsEntry,
    const VC7_FS_COMPILE_KEY *Key,
    VC7_COMPILED_GRAPHICS *OutProg,
    char *ErrBuf,
    size_t ErrBufSize
)
{
    return Vc7V3dCompileGraphicsSpirvEx(
        Compiler,
        VsSpirv, VsWords, VsEntry,
        nullptr, 0u, nullptr,
        FsSpirv, FsWords, FsEntry,
        Key,
        OutProg,
        ErrBuf,
        ErrBufSize);
}

extern "C" bool
Vc7V3dCompileGraphicsDxbcEx(
    PVC7_V3D_COMPILER Compiler,
    const void *VsDxbc, uint32_t VsDxbcSize,
    const void *GsDxbc, uint32_t GsDxbcSize,
    const void *FsDxbc, uint32_t FsDxbcSize,
    const VC7_FS_COMPILE_KEY *Key,
    VC7_COMPILED_GRAPHICS *OutProg,
    char *ErrBuf,
    size_t ErrBufSize
)
{
    uint32_t *vsSpv = nullptr, *gsSpv = nullptr, *fsSpv = nullptr;
    uint32_t vsWords = 0, gsWords = 0, fsWords = 0;

    if (!Vc7V3dDxbcToSpirv(VsDxbc, VsDxbcSize, &vsSpv, &vsWords, ErrBuf, ErrBufSize)) {
        return false;
    }
    if (GsDxbc != nullptr && GsDxbcSize > 0u) {
        if (!Vc7V3dDxbcToSpirv(GsDxbc, GsDxbcSize, &gsSpv, &gsWords, ErrBuf, ErrBufSize)) {
            free(vsSpv);
            return false;
        }
    }
    if (!Vc7V3dDxbcToSpirv(FsDxbc, FsDxbcSize, &fsSpv, &fsWords, ErrBuf, ErrBufSize)) {
        free(gsSpv);
        free(vsSpv);
        return false;
    }

    bool ok = Vc7V3dCompileGraphicsSpirvEx(
        Compiler,
        vsSpv, vsWords, "main",
        gsSpv, gsWords, gsSpv ? "main" : nullptr,
        fsSpv, fsWords, "main",
        Key,
        OutProg,
        ErrBuf,
        ErrBufSize
    );
    free(vsSpv);
    free(gsSpv);
    free(fsSpv);
    return ok;
}

extern "C" bool
Vc7V3dCompileGraphicsDxbc(
    PVC7_V3D_COMPILER Compiler,
    const void *VsDxbc, uint32_t VsDxbcSize,
    const void *FsDxbc, uint32_t FsDxbcSize,
    const VC7_FS_COMPILE_KEY *Key,
    VC7_COMPILED_GRAPHICS *OutProg,
    char *ErrBuf,
    size_t ErrBufSize
)
{
    return Vc7V3dCompileGraphicsDxbcEx(
        Compiler,
        VsDxbc, VsDxbcSize,
        nullptr, 0u,
        FsDxbc, FsDxbcSize,
        Key,
        OutProg,
        ErrBuf,
        ErrBufSize
    );
}

extern "C" bool
Vc7V3dCompileComputeSpirvEx(
    PVC7_V3D_COMPILER Compiler,
    const uint32_t *CsSpirv, uint32_t CsWords, const char *CsEntry,
    const VC7_CS_COMPILE_KEY *Key,
    VC7_COMPILED_COMPUTE *OutProg,
    char *ErrBuf,
    size_t ErrBufSize
)
{
    if (!Compiler || !CsSpirv || !OutProg) {
        SetErr(ErrBuf, ErrBufSize, "Invalid arguments to Vc7V3dCompileComputeSpirvEx");
        return false;
    }
    memset(OutProg, 0, sizeof(*OutProg));

    AcquireSRWLockExclusive(&Compiler->Lock);
    Vc7StageMaps csMaps = {};
    nir_shader *csNir = GetOrPrepareStageNirLocked(
        Compiler, CsSpirv, CsWords, MESA_SHADER_COMPUTE, CsEntry, false, 0u,
        Key ? Key->ImageFormats : nullptr, &csMaps, ErrBuf, ErrBufSize);
    if (!csNir) {
        ReleaseSRWLockExclusive(&Compiler->Lock);
        return false;
    }

    struct v3d_key csKey = {};
    csKey.sampler_is_32b = 0xFFFFFFFFu;

    struct v3d_prog_data *csProgData = nullptr;
    uint32_t csCodeBytes = 0;
    int progId = Compiler->NextProgramId++;
    uint64_t *csCode = v3d_compile(
        Compiler->Compiler,
        &csKey,
        &csProgData,
        csNir,
        QuietV3dDebug,
        nullptr,
        progId, 0,
        &csCodeBytes
    );
    if (!csCode || !csProgData) {
        free(csCode);
        if (csProgData) ralloc_free(csProgData);
        ralloc_free(csNir);
        ReleaseSRWLockExclusive(&Compiler->Lock);
        SetErr(ErrBuf, ErrBufSize, "v3d_compile(CS) failed");
        return false;
    }

    bool copyOk = CopyProgDataToBinary(csCode, csCodeBytes, csProgData, MESA_SHADER_COMPUTE, &csMaps, &OutProg->Cs);
    free(csCode);
    ralloc_free(csProgData);
    ralloc_free(csNir);
    ReleaseSRWLockExclusive(&Compiler->Lock);
    if (!copyOk) {
        Vc7V3dFreeCompute(OutProg);
        SetErr(ErrBuf, ErrBufSize, "Out of memory copying QPU compute binary");
        return false;
    }
    return true;
}

extern "C" bool
Vc7V3dCompileComputeSpirv(
    PVC7_V3D_COMPILER Compiler,
    const uint32_t *CsSpirv, uint32_t CsWords, const char *CsEntry,
    VC7_COMPILED_COMPUTE *OutProg,
    char *ErrBuf,
    size_t ErrBufSize
)
{
    return Vc7V3dCompileComputeSpirvEx(Compiler, CsSpirv, CsWords, CsEntry, nullptr, OutProg, ErrBuf, ErrBufSize);
}

extern "C" bool
Vc7V3dCompileComputeDxbcEx(
    PVC7_V3D_COMPILER Compiler,
    const void *CsDxbc, uint32_t CsDxbcSize,
    const VC7_CS_COMPILE_KEY *Key,
    VC7_COMPILED_COMPUTE *OutProg,
    char *ErrBuf,
    size_t ErrBufSize
)
{
    uint32_t *csSpv = nullptr;
    uint32_t csWords = 0;
    if (!Vc7V3dDxbcToSpirv(CsDxbc, CsDxbcSize, &csSpv, &csWords, ErrBuf, ErrBufSize)) {
        return false;
    }
    bool ok = Vc7V3dCompileComputeSpirvEx(Compiler, csSpv, csWords, "main", Key, OutProg, ErrBuf, ErrBufSize);
    free(csSpv);
    return ok;
}

extern "C" bool
Vc7V3dCompileComputeDxbc(
    PVC7_V3D_COMPILER Compiler,
    const void *CsDxbc, uint32_t CsDxbcSize,
    VC7_COMPILED_COMPUTE *OutProg,
    char *ErrBuf,
    size_t ErrBufSize
)
{
    return Vc7V3dCompileComputeDxbcEx(Compiler, CsDxbc, CsDxbcSize, nullptr, OutProg, ErrBuf, ErrBufSize);
}

extern "C" bool
Vc7V3dValidateGeometrySpirv(
    PVC7_V3D_COMPILER Compiler,
    const uint32_t *GsSpirv, uint32_t GsWords, const char *GsEntry,
    char *ErrBuf,
    size_t ErrBufSize
)
{
    if (!Compiler || !GsSpirv || GsWords == 0) {
        SetErr(ErrBuf, ErrBufSize, "Invalid arguments to Vc7V3dValidateGeometrySpirv");
        return false;
    }
    AcquireSRWLockExclusive(&Compiler->Lock);
    Vc7StageMaps gsMaps = {};
    nir_shader *gsNir = SpirvToPreparedNir(
        Compiler->Compiler, GsSpirv, GsWords, MESA_SHADER_GEOMETRY, GsEntry, false, 0u,
        nullptr, &gsMaps, ErrBuf, ErrBufSize);
    if (!gsNir) {
        ReleaseSRWLockExclusive(&Compiler->Lock);
        return false;
    }
    ralloc_free(gsNir);
    ReleaseSRWLockExclusive(&Compiler->Lock);
    return true;
}

extern "C" void
Vc7V3dFreeGraphics(VC7_COMPILED_GRAPHICS *Prog)
{
    if (!Prog) return;
    FreeQpuBinary(&Prog->Coord);
    FreeQpuBinary(&Prog->Vs);
    FreeQpuBinary(&Prog->Fs);
    FreeQpuBinary(&Prog->GsBin);
    FreeQpuBinary(&Prog->Gs);
    memset(Prog, 0, sizeof(*Prog));
}

extern "C" void
Vc7V3dFreeCompute(VC7_COMPILED_COMPUTE *Prog)
{
    if (!Prog) return;
    FreeQpuBinary(&Prog->Cs);
    memset(Prog, 0, sizeof(*Prog));
}

extern "C" void
Vc7V3dFreeBuffer(void *Ptr)
{
    free(Ptr);
}

/* =========================================================================
 * Binary Shader Cache Serialization (for D3DWDDM2_2DDI ShaderCache)
 * ========================================================================= */

#define VC7_BLOB_MAGIC   0x42513756u /* 'V7QB' */
#define VC7_BLOB_VERSION 5u

struct Vc7BlobHeader {
    uint32_t Magic;
    uint32_t Version;
    uint32_t TotalBytes;
    uint32_t Crc32;
    uint32_t HasGs;
    uint32_t VpmBinAs, VpmBinVc, VpmBinVe;
    uint32_t VpmVsAs,  VpmVsVc,  VpmVsVe;
    uint32_t VpmBinGsWidth, VpmBinGd, VpmBinGv;
    uint32_t VpmGsWidth,    VpmGd,    VpmGv;
};

static size_t
QpuBinSerializedSize(const VC7_QPU_BINARY &Bin)
{
    size_t n = sizeof(VC7_QPU_BINARY);
    if (Bin.CodeBytes > 0u && Bin.Code != nullptr) {
        n += (size_t)Bin.CodeBytes;
    }
    if (Bin.UniformCount > 0u && Bin.UniformContents != nullptr && Bin.UniformData != nullptr) {
        n += (size_t)Bin.UniformCount * 2u * sizeof(uint32_t);
    }
    return n;
}

static void
WriteQpuBin(uint8_t *Dst, size_t &Off, const VC7_QPU_BINARY &Bin)
{
    VC7_QPU_BINARY hdr = Bin;
    hdr.Code = nullptr;
    hdr.UniformContents = nullptr;
    hdr.UniformData = nullptr;
    memcpy(Dst + Off, &hdr, sizeof(hdr));
    Off += sizeof(hdr);
    if (Bin.CodeBytes > 0u && Bin.Code != nullptr) {
        memcpy(Dst + Off, Bin.Code, Bin.CodeBytes);
        Off += Bin.CodeBytes;
    }
    if (Bin.UniformCount > 0u && Bin.UniformContents != nullptr && Bin.UniformData != nullptr) {
        const size_t ub = (size_t)Bin.UniformCount * sizeof(uint32_t);
        memcpy(Dst + Off, Bin.UniformContents, ub);
        Off += ub;
        memcpy(Dst + Off, Bin.UniformData, ub);
        Off += ub;
    }
}

static bool
ReadQpuBin(const uint8_t *Buf, size_t Total, size_t &Off, VC7_QPU_BINARY *OutBin)
{
    if (Off + sizeof(VC7_QPU_BINARY) > Total) return false;
    memcpy(OutBin, Buf + Off, sizeof(VC7_QPU_BINARY));
    Off += sizeof(VC7_QPU_BINARY);
    OutBin->Code = nullptr;
    OutBin->UniformContents = nullptr;
    OutBin->UniformData = nullptr;

    if (OutBin->CodeBytes > 0) {
        if (Off + OutBin->CodeBytes > Total) return false;
        OutBin->Code = (uint64_t *)malloc(OutBin->CodeBytes);
        if (!OutBin->Code) return false;
        memcpy(OutBin->Code, Buf + Off, OutBin->CodeBytes);
        Off += OutBin->CodeBytes;
    }
    if (OutBin->UniformCount > 0) {
        if ((size_t)OutBin->UniformCount > (Total - Off) / (2u * sizeof(uint32_t))) {
            FreeQpuBinary(OutBin);
            return false;
        }
        size_t ub = (size_t)OutBin->UniformCount * sizeof(uint32_t);
        if (Off + ub * 2u > Total) {
            FreeQpuBinary(OutBin);
            return false;
        }
        OutBin->UniformContents = (uint32_t *)malloc(ub);
        OutBin->UniformData     = (uint32_t *)malloc(ub);
        if (!OutBin->UniformContents || !OutBin->UniformData) {
            FreeQpuBinary(OutBin);
            return false;
        }
        memcpy(OutBin->UniformContents, Buf + Off, ub); Off += ub;
        memcpy(OutBin->UniformData,     Buf + Off, ub); Off += ub;
    }
    return true;
}

extern "C" bool
Vc7V3dSerializeGraphics(const VC7_COMPILED_GRAPHICS *Prog, uint8_t **OutBlob, uint32_t *OutBytes)
{
    if (!Prog || !OutBlob || !OutBytes) return false;
    size_t totalBytes = sizeof(Vc7BlobHeader) +
                        QpuBinSerializedSize(Prog->Coord) +
                        QpuBinSerializedSize(Prog->Vs) +
                        QpuBinSerializedSize(Prog->Fs);
    if (Prog->HasGs) {
        totalBytes += QpuBinSerializedSize(Prog->GsBin) +
                      QpuBinSerializedSize(Prog->Gs);
    }
    if (totalBytes > (size_t)UINT32_MAX) {
        return false;
    }

    uint8_t *out = (uint8_t *)malloc(totalBytes);
    if (!out) return false;

    size_t off = sizeof(Vc7BlobHeader);
    WriteQpuBin(out, off, Prog->Coord);
    WriteQpuBin(out, off, Prog->Vs);
    WriteQpuBin(out, off, Prog->Fs);
    if (Prog->HasGs) {
        WriteQpuBin(out, off, Prog->GsBin);
        WriteQpuBin(out, off, Prog->Gs);
    }

    Vc7BlobHeader hdr = {};
    hdr.Magic         = VC7_BLOB_MAGIC;
    hdr.Version       = VC7_BLOB_VERSION;
    hdr.TotalBytes    = (uint32_t)totalBytes;
    hdr.HasGs         = Prog->HasGs ? 1u : 0u;
    hdr.VpmBinAs      = Prog->VpmBinAs;
    hdr.VpmBinVc      = Prog->VpmBinVc;
    hdr.VpmBinVe      = Prog->VpmBinVe;
    hdr.VpmVsAs       = Prog->VpmVsAs;
    hdr.VpmVsVc       = Prog->VpmVsVc;
    hdr.VpmVsVe       = Prog->VpmVsVe;
    hdr.VpmBinGsWidth = Prog->VpmBinGsWidth;
    hdr.VpmBinGd      = Prog->VpmBinGd;
    hdr.VpmBinGv      = Prog->VpmBinGv;
    hdr.VpmGsWidth    = Prog->VpmGsWidth;
    hdr.VpmGd         = Prog->VpmGd;
    hdr.VpmGv         = Prog->VpmGv;
    hdr.Crc32         = util_hash_crc32(out + sizeof(hdr), totalBytes - sizeof(hdr));
    memcpy(out, &hdr, sizeof(hdr));

    *OutBlob  = out;
    *OutBytes = (uint32_t)totalBytes;
    return true;
}

extern "C" bool
Vc7V3dDeserializeGraphics(const void *Blob, uint32_t Bytes, VC7_COMPILED_GRAPHICS *OutProg)
{
    if (!Blob || Bytes < sizeof(Vc7BlobHeader) || !OutProg) return false;
    memset(OutProg, 0, sizeof(*OutProg));
    const uint8_t *p = (const uint8_t *)Blob;
    Vc7BlobHeader hdr;
    memcpy(&hdr, p, sizeof(hdr));
    if (hdr.Magic != VC7_BLOB_MAGIC || hdr.Version != VC7_BLOB_VERSION || hdr.TotalBytes != Bytes) {
        return false;
    }
    uint32_t crc = util_hash_crc32(p + sizeof(hdr), Bytes - sizeof(hdr));
    if (crc != hdr.Crc32) {
        return false;
    }
    size_t off = sizeof(hdr);
    if (!ReadQpuBin(p, Bytes, off, &OutProg->Coord) ||
        !ReadQpuBin(p, Bytes, off, &OutProg->Vs) ||
        !ReadQpuBin(p, Bytes, off, &OutProg->Fs)) {
        Vc7V3dFreeGraphics(OutProg);
        return false;
    }
    OutProg->HasGs = (hdr.HasGs != 0u);
    if (OutProg->HasGs) {
        if (!ReadQpuBin(p, Bytes, off, &OutProg->GsBin) ||
            !ReadQpuBin(p, Bytes, off, &OutProg->Gs)) {
            Vc7V3dFreeGraphics(OutProg);
            return false;
        }
    }
    if (off != Bytes) {
        Vc7V3dFreeGraphics(OutProg);
        return false;
    }
    OutProg->VpmBinAs      = hdr.VpmBinAs;
    OutProg->VpmBinVc      = hdr.VpmBinVc;
    OutProg->VpmBinVe      = hdr.VpmBinVe;
    OutProg->VpmVsAs       = hdr.VpmVsAs;
    OutProg->VpmVsVc       = hdr.VpmVsVc;
    OutProg->VpmVsVe       = hdr.VpmVsVe;
    OutProg->VpmBinGsWidth = hdr.VpmBinGsWidth;
    OutProg->VpmBinGd      = hdr.VpmBinGd;
    OutProg->VpmBinGv      = hdr.VpmBinGv;
    OutProg->VpmGsWidth    = hdr.VpmGsWidth;
    OutProg->VpmGd         = hdr.VpmGd;
    OutProg->VpmGv         = hdr.VpmGv;
    return true;
}

#define VC7_COMPUTE_BLOB_MAGIC   0x43513756u /* 'V7QC' */
#define VC7_COMPUTE_BLOB_VERSION 4u

struct Vc7ComputeBlobHeader {
    uint32_t Magic;
    uint32_t Version;
    uint32_t TotalBytes;
    uint32_t Crc32;
};

extern "C" bool
Vc7V3dSerializeCompute(const VC7_COMPILED_COMPUTE *Prog, uint8_t **OutBlob, uint32_t *OutBytes)
{
    if (!Prog || !OutBlob || !OutBytes) return false;
    *OutBlob = nullptr;
    *OutBytes = 0;

    size_t totalBytes = sizeof(Vc7ComputeBlobHeader) + QpuBinSerializedSize(Prog->Cs);
    if (totalBytes > (size_t)UINT32_MAX) {
        return false;
    }
    uint8_t *out = (uint8_t *)malloc(totalBytes);
    if (!out) return false;

    size_t off = sizeof(Vc7ComputeBlobHeader);
    WriteQpuBin(out, off, Prog->Cs);

    Vc7ComputeBlobHeader hdr = {};
    hdr.Magic      = VC7_COMPUTE_BLOB_MAGIC;
    hdr.Version    = VC7_COMPUTE_BLOB_VERSION;
    hdr.TotalBytes = (uint32_t)totalBytes;
    hdr.Crc32      = util_hash_crc32(out + sizeof(hdr), totalBytes - sizeof(hdr));
    memcpy(out, &hdr, sizeof(hdr));

    *OutBlob  = out;
    *OutBytes = (uint32_t)totalBytes;
    return true;
}

extern "C" bool
Vc7V3dDeserializeCompute(const void *Blob, uint32_t Bytes, VC7_COMPILED_COMPUTE *OutProg)
{
    if (!Blob || Bytes < sizeof(Vc7ComputeBlobHeader) || !OutProg) return false;
    memset(OutProg, 0, sizeof(*OutProg));

    const uint8_t *p = (const uint8_t *)Blob;
    Vc7ComputeBlobHeader hdr;
    memcpy(&hdr, p, sizeof(hdr));
    if (hdr.Magic != VC7_COMPUTE_BLOB_MAGIC ||
        hdr.Version != VC7_COMPUTE_BLOB_VERSION ||
        hdr.TotalBytes != Bytes) {
        return false;
    }
    uint32_t crc = util_hash_crc32(p + sizeof(hdr), Bytes - sizeof(hdr));
    if (crc != hdr.Crc32) {
        return false;
    }
    size_t off = sizeof(hdr);
    if (!ReadQpuBin(p, Bytes, off, &OutProg->Cs) || off != Bytes) {
        Vc7V3dFreeCompute(OutProg);
        return false;
    }
    return true;
}

/* =========================================================================
 * Built-in V3D 7.1 CSD BC1 / BC2 / BC3 -> RGBA8 Compute Shader (built via NIR)
 * ========================================================================= */

/*
 * Builds a clean NIR compute shader (local_size = 8x8x1, 1 invocation = 1 4x4 block!)
 *   UBO[0] (D3D b0): uvec4 { blocksX, blocksY, dstPitchPx, packedDims(widthPx | (heightPx << 16)) }
 *   SSBO[0] (D3D u0): input compressed BC1 (8B/blk) or BC2/BC3 (16B/blk) uint32[]
 *   SSBO[1] (D3D u1): output linear RGBA8 uint32[] (clipped strictly to px < widthPx && py < heightPx)
 */
extern "C" bool
Vc7V3dCompileBuiltInBcDecodeCs(
    PVC7_V3D_COMPILER Compiler,
    VC7_BC_FORMAT BcFormat,
    VC7_COMPILED_COMPUTE *OutProg,
    char *ErrBuf,
    size_t ErrBufSize
)
{
    if (!Compiler || !OutProg) {
        SetErr(ErrBuf, ErrBufSize, "Invalid args");
        return false;
    }
    bool isBc1 = (BcFormat == VC7_BC1_UNORM);
    bool isBc2 = (BcFormat == VC7_BC2_UNORM);
    bool isBc3 = (BcFormat == VC7_BC3_UNORM);
    if (!isBc1 && !isBc2 && !isBc3) {
        SetErr(ErrBuf, ErrBufSize, "Unsupported BC format");
        return false;
    }
    bool hasAlphaBlock = (isBc2 || isBc3);
    memset(OutProg, 0, sizeof(*OutProg));

    AcquireSRWLockExclusive(&Compiler->Lock);
    const char *shaderName = isBc1 ? "vc7_bc1_decode" : (isBc2 ? "vc7_bc2_decode" : "vc7_bc3_decode");
    nir_builder b = nir_builder_init_simple_shader(MESA_SHADER_COMPUTE, GetVc7NirOptions(), shaderName);
    b.shader->info.workgroup_size[0] = 8;
    b.shader->info.workgroup_size[1] = 8;
    b.shader->info.workgroup_size[2] = 1;
    b.shader->info.num_ubos = 1;
    b.shader->info.num_ssbos = 2;

    nir_def *gid = nir_load_global_invocation_id(&b, 32);
    nir_def *bx  = nir_channel(&b, gid, 0);
    nir_def *by  = nir_channel(&b, gid, 1);

    auto emitLoadUbo = [&](uint32_t numComp, nir_def *idx, nir_def *off, uint32_t alignMul, uint32_t range) -> nir_def * {
        nir_intrinsic_instr *intr = nir_intrinsic_instr_create(b.shader, nir_intrinsic_load_ubo);
        intr->num_components = (uint8_t)numComp;
        intr->src[0] = nir_src_for_ssa(idx);
        intr->src[1] = nir_src_for_ssa(off);
        nir_intrinsic_set_align(intr, alignMul, 0);
        nir_intrinsic_set_range_base(intr, 0);
        nir_intrinsic_set_range(intr, range);
        nir_def_init(&intr->instr, &intr->def, numComp, 32);
        nir_builder_instr_insert(&b, &intr->instr);
        return &intr->def;
    };
    auto emitLoadSsbo = [&](uint32_t numComp, nir_def *idx, nir_def *off, uint32_t alignMul) -> nir_def * {
        nir_intrinsic_instr *intr = nir_intrinsic_instr_create(b.shader, nir_intrinsic_load_ssbo);
        intr->num_components = (uint8_t)numComp;
        intr->src[0] = nir_src_for_ssa(idx);
        intr->src[1] = nir_src_for_ssa(off);
        nir_intrinsic_set_align(intr, alignMul, 0);
        nir_def_init(&intr->instr, &intr->def, numComp, 32);
        nir_builder_instr_insert(&b, &intr->instr);
        return &intr->def;
    };
    auto emitStoreSsbo = [&](nir_def *val, nir_def *idx, nir_def *off, uint32_t writeMask, uint32_t alignMul) {
        nir_intrinsic_instr *intr = nir_intrinsic_instr_create(b.shader, nir_intrinsic_store_ssbo);
        intr->num_components = val->num_components;
        intr->src[0] = nir_src_for_ssa(val);
        intr->src[1] = nir_src_for_ssa(idx);
        intr->src[2] = nir_src_for_ssa(off);
        nir_intrinsic_set_write_mask(intr, writeMask);
        nir_intrinsic_set_align(intr, alignMul, 0);
        nir_builder_instr_insert(&b, &intr->instr);
    };

    /* Load params from UBO[0] offset 0: uvec4(blocksX, blocksY, dstPitchPx, widthPx | (heightPx << 16)) */
    nir_def *params     = emitLoadUbo(4, nir_imm_int(&b, 0), nir_imm_int(&b, 0), 16, 16);
    nir_def *blocksX    = nir_channel(&b, params, 0);
    nir_def *blocksY    = nir_channel(&b, params, 1);
    nir_def *dstPitch   = nir_channel(&b, params, 2);
    nir_def *packedDims = nir_channel(&b, params, 3);
    nir_def *widthPx    = nir_iand_imm(&b, packedDims, 0xFFFF);
    nir_def *heightPx   = nir_ushr_imm(&b, packedDims, 16);

    nir_def *inBounds = nir_iand(&b, nir_ult(&b, bx, blocksX), nir_ult(&b, by, blocksY));
    nir_push_if(&b, inBounds);
    {
        nir_def *blkIdx = nir_iadd(&b, nir_imul(&b, by, blocksX), bx);
        nir_def *srcByteOff = nir_ishl_imm(&b, blkIdx, hasAlphaBlock ? 4 : 3);

        nir_def *alphaLo = nullptr;
        nir_def *alphaHi = nullptr;
        nir_def *cWord0  = nullptr;
        nir_def *cWord1  = nullptr;

        if (hasAlphaBlock) {
            nir_def *blk4 = emitLoadSsbo(4, nir_imm_int(&b, 0), srcByteOff, 4);
            alphaLo = nir_channel(&b, blk4, 0);
            alphaHi = nir_channel(&b, blk4, 1);
            cWord0  = nir_channel(&b, blk4, 2);
            cWord1  = nir_channel(&b, blk4, 3);
        } else {
            nir_def *blk2 = emitLoadSsbo(2, nir_imm_int(&b, 0), srcByteOff, 4);
            cWord0  = nir_channel(&b, blk2, 0);
            cWord1  = nir_channel(&b, blk2, 1);
        }

        /* Decode RGB565 endpoints c0, c1 */
        nir_def *c0 = nir_iand_imm(&b, cWord0, 0xFFFF);
        nir_def *c1 = nir_ushr_imm(&b, cWord0, 16);

        auto unpack565 = [&](nir_def *c, nir_def **rOut, nir_def **gOut, nir_def **bOut) {
            nir_def *r5 = nir_iand_imm(&b, nir_ushr_imm(&b, c, 11), 31);
            nir_def *g6 = nir_iand_imm(&b, nir_ushr_imm(&b, c, 5),  63);
            nir_def *b5 = nir_iand_imm(&b, c, 31);
            *rOut = nir_ior(&b, nir_ishl_imm(&b, r5, 3), nir_ushr_imm(&b, r5, 2));
            *gOut = nir_ior(&b, nir_ishl_imm(&b, g6, 2), nir_ushr_imm(&b, g6, 4));
            *bOut = nir_ior(&b, nir_ishl_imm(&b, b5, 3), nir_ushr_imm(&b, b5, 2));
        };

        nir_def *r0, *g0, *b0, *r1, *g1, *b1;
        unpack565(c0, &r0, &g0, &b0);
        unpack565(c1, &r1, &g1, &b1);

        /* BC2 and BC3 ALWAYS use 4-color opaque interpolation even when c0 <= c1 (D3D11 spec) */
        nir_def *gtMode = hasAlphaBlock ? nir_imm_true(&b) : nir_ult(&b, c1, c0);
        nir_def *r2, *g2, *b2, *r3, *g3, *b3;
        if (hasAlphaBlock) {
            r2 = nir_udiv_imm(&b, nir_iadd_imm(&b, nir_iadd(&b, nir_imul_imm(&b, r0, 2), r1), 1), 3);
            g2 = nir_udiv_imm(&b, nir_iadd_imm(&b, nir_iadd(&b, nir_imul_imm(&b, g0, 2), g1), 1), 3);
            b2 = nir_udiv_imm(&b, nir_iadd_imm(&b, nir_iadd(&b, nir_imul_imm(&b, b0, 2), b1), 1), 3);
            r3 = nir_udiv_imm(&b, nir_iadd_imm(&b, nir_iadd(&b, r0, nir_imul_imm(&b, r1, 2)), 1), 3);
            g3 = nir_udiv_imm(&b, nir_iadd_imm(&b, nir_iadd(&b, g0, nir_imul_imm(&b, g1, 2)), 1), 3);
            b3 = nir_udiv_imm(&b, nir_iadd_imm(&b, nir_iadd(&b, b0, nir_imul_imm(&b, b1, 2)), 1), 3);
        } else {
            r2 = nir_bcsel(&b, gtMode,
                nir_udiv_imm(&b, nir_iadd_imm(&b, nir_iadd(&b, nir_imul_imm(&b, r0, 2), r1), 1), 3),
                nir_ushr_imm(&b, nir_iadd(&b, r0, r1), 1));
            g2 = nir_bcsel(&b, gtMode,
                nir_udiv_imm(&b, nir_iadd_imm(&b, nir_iadd(&b, nir_imul_imm(&b, g0, 2), g1), 1), 3),
                nir_ushr_imm(&b, nir_iadd(&b, g0, g1), 1));
            b2 = nir_bcsel(&b, gtMode,
                nir_udiv_imm(&b, nir_iadd_imm(&b, nir_iadd(&b, nir_imul_imm(&b, b0, 2), b1), 1), 3),
                nir_ushr_imm(&b, nir_iadd(&b, b0, b1), 1));
            r3 = nir_bcsel(&b, gtMode,
                nir_udiv_imm(&b, nir_iadd_imm(&b, nir_iadd(&b, r0, nir_imul_imm(&b, r1, 2)), 1), 3),
                nir_imm_int(&b, 0));
            g3 = nir_bcsel(&b, gtMode,
                nir_udiv_imm(&b, nir_iadd_imm(&b, nir_iadd(&b, g0, nir_imul_imm(&b, g1, 2)), 1), 3),
                nir_imm_int(&b, 0));
            b3 = nir_bcsel(&b, gtMode,
                nir_udiv_imm(&b, nir_iadd_imm(&b, nir_iadd(&b, b0, nir_imul_imm(&b, b1, 2)), 1), 3),
                nir_imm_int(&b, 0));
        }

        /* Hoist BC3 alpha palette computation once per 4x4 block */
        nir_def *a0 = nullptr, *a1 = nullptr;
        nir_def *aP2 = nullptr, *aP3 = nullptr, *aP4 = nullptr, *aP5 = nullptr, *aP6 = nullptr, *aP7 = nullptr;
        if (isBc3) {
            a0 = nir_iand_imm(&b, alphaLo, 0xFF);
            a1 = nir_iand_imm(&b, nir_ushr_imm(&b, alphaLo, 8), 0xFF);
            nir_def *aGt = nir_ult(&b, a1, a0);
            aP2 = nir_bcsel(&b, aGt,
                nir_udiv_imm(&b, nir_iadd_imm(&b, nir_iadd(&b, nir_imul_imm(&b, a0, 6), a1), 3), 7),
                nir_udiv_imm(&b, nir_iadd_imm(&b, nir_iadd(&b, nir_imul_imm(&b, a0, 4), a1), 2), 5));
            aP3 = nir_bcsel(&b, aGt,
                nir_udiv_imm(&b, nir_iadd_imm(&b, nir_iadd(&b, nir_imul_imm(&b, a0, 5), nir_imul_imm(&b, a1, 2)), 3), 7),
                nir_udiv_imm(&b, nir_iadd_imm(&b, nir_iadd(&b, nir_imul_imm(&b, a0, 3), nir_imul_imm(&b, a1, 2)), 2), 5));
            aP4 = nir_bcsel(&b, aGt,
                nir_udiv_imm(&b, nir_iadd_imm(&b, nir_iadd(&b, nir_imul_imm(&b, a0, 4), nir_imul_imm(&b, a1, 3)), 3), 7),
                nir_udiv_imm(&b, nir_iadd_imm(&b, nir_iadd(&b, nir_imul_imm(&b, a0, 2), nir_imul_imm(&b, a1, 3)), 2), 5));
            aP5 = nir_bcsel(&b, aGt,
                nir_udiv_imm(&b, nir_iadd_imm(&b, nir_iadd(&b, nir_imul_imm(&b, a0, 3), nir_imul_imm(&b, a1, 4)), 3), 7),
                nir_udiv_imm(&b, nir_iadd_imm(&b, nir_iadd(&b, a0, nir_imul_imm(&b, a1, 4)), 2), 5));
            aP6 = nir_bcsel(&b, aGt,
                nir_udiv_imm(&b, nir_iadd_imm(&b, nir_iadd(&b, nir_imul_imm(&b, a0, 2), nir_imul_imm(&b, a1, 5)), 3), 7),
                nir_imm_int(&b, 0));
            aP7 = nir_bcsel(&b, aGt,
                nir_udiv_imm(&b, nir_iadd_imm(&b, nir_iadd(&b, a0, nir_imul_imm(&b, a1, 6)), 3), 7),
                nir_imm_int(&b, 255));
        }

        /* Unroll all 16 texels (4x4 block) directly with per-texel mip-tail bounds guard */
        for (uint32_t ty = 0; ty < 4; ty++) {
            nir_def *py = nir_iadd_imm(&b, nir_ishl_imm(&b, by, 2), ty);
            nir_def *rowBase = nir_imul(&b, py, dstPitch);
            for (uint32_t tx = 0; tx < 4; tx++) {
                uint32_t ti = ty * 4u + tx;
                nir_def *code = nir_iand_imm(&b, nir_ushr_imm(&b, cWord1, ti * 2u), 3);

                nir_def *is1 = nir_ieq_imm(&b, code, 1);
                nir_def *is2 = nir_ieq_imm(&b, code, 2);
                nir_def *is3 = nir_ieq_imm(&b, code, 3);

                nir_def *pr = nir_bcsel(&b, is3, r3, nir_bcsel(&b, is2, r2, nir_bcsel(&b, is1, r1, r0)));
                nir_def *pg = nir_bcsel(&b, is3, g3, nir_bcsel(&b, is2, g2, nir_bcsel(&b, is1, g1, g0)));
                nir_def *pb = nir_bcsel(&b, is3, b3, nir_bcsel(&b, is2, b2, nir_bcsel(&b, is1, b1, b0)));
                nir_def *pa;

                if (isBc1) {
                    pa = nir_bcsel(&b, nir_iand(&b, nir_inot(&b, gtMode), is3),
                                   nir_imm_int(&b, 0), nir_imm_int(&b, 255));
                } else if (isBc2) {
                    /* Explicit 4-bit alpha per texel: expand (a4 << 4) | a4 (exact a4 * 17) */
                    nir_def *a4 = (ti < 8u)
                        ? nir_iand_imm(&b, nir_ushr_imm(&b, alphaLo, ti * 4u), 0xF)
                        : nir_iand_imm(&b, nir_ushr_imm(&b, alphaHi, (ti - 8u) * 4u), 0xF);
                    pa = nir_ior(&b, nir_ishl_imm(&b, a4, 4), a4);
                } else {
                    /* Extract 3-bit alpha index for texel ti from 48-bit stream starting at alphaLo[16..31], alphaHi[0..31] */
                    uint32_t bitPos = 16u + ti * 3u;
                    nir_def *aIdx;
                    if (bitPos + 3u <= 32u) {
                        aIdx = nir_iand_imm(&b, nir_ushr_imm(&b, alphaLo, bitPos), 7);
                    } else if (bitPos >= 32u) {
                        aIdx = nir_iand_imm(&b, nir_ushr_imm(&b, alphaHi, bitPos - 32u), 7);
                    } else {
                        /* Straddles bit 31..32 (bitPos == 31) */
                        nir_def *loPart = nir_ushr_imm(&b, alphaLo, 31);
                        nir_def *hiPart = nir_ishl_imm(&b, nir_iand_imm(&b, alphaHi, 3), 1);
                        aIdx = nir_ior(&b, loPart, hiPart);
                    }

                    pa = a0;
                    pa = nir_bcsel(&b, nir_ieq_imm(&b, aIdx, 1), a1,  pa);
                    pa = nir_bcsel(&b, nir_ieq_imm(&b, aIdx, 2), aP2, pa);
                    pa = nir_bcsel(&b, nir_ieq_imm(&b, aIdx, 3), aP3, pa);
                    pa = nir_bcsel(&b, nir_ieq_imm(&b, aIdx, 4), aP4, pa);
                    pa = nir_bcsel(&b, nir_ieq_imm(&b, aIdx, 5), aP5, pa);
                    pa = nir_bcsel(&b, nir_ieq_imm(&b, aIdx, 6), aP6, pa);
                    pa = nir_bcsel(&b, nir_ieq_imm(&b, aIdx, 7), aP7, pa);
                }

                nir_def *rgba = nir_ior(&b,
                    nir_ior(&b, pr, nir_ishl_imm(&b, pg, 8)),
                    nir_ior(&b, nir_ishl_imm(&b, pb, 16), nir_ishl_imm(&b, pa, 24)));

                nir_def *px = nir_iadd_imm(&b, nir_ishl_imm(&b, bx, 2), tx);
                nir_def *pxOk = nir_iand(&b, nir_ult(&b, px, widthPx), nir_ult(&b, py, heightPx));
                nir_push_if(&b, pxOk);
                {
                    nir_def *dstByteOff = nir_ishl_imm(&b, nir_iadd(&b, rowBase, px), 2);
                    emitStoreSsbo(rgba, nir_imm_int(&b, 1), dstByteOff, 1, 4);
                }
                nir_pop_if(&b, nullptr);
            }
        }
    }
    nir_pop_if(&b, nullptr);

    struct v3d_key csKey = {};
    csKey.sampler_is_32b = 0xFFFFFFFFu;
    struct v3d_prog_data *csProgData = nullptr;
    uint32_t csCodeBytes = 0;
    int progId = Compiler->NextProgramId++;
    uint64_t *csCode = v3d_compile(
        Compiler->Compiler,
        &csKey,
        &csProgData,
        b.shader,
        QuietV3dDebug,
        nullptr,
        progId, 0,
        &csCodeBytes
    );
    if (!csCode || !csProgData) {
        free(csCode);
        if (csProgData) ralloc_free(csProgData);
        ralloc_free(b.shader);
        ReleaseSRWLockExclusive(&Compiler->Lock);
        SetErr(ErrBuf, ErrBufSize, "v3d_compile(BC decode CS) failed");
        return false;
    }

    DumpQpuIfRequested(&Compiler->DevInfo, csCode, csCodeBytes, shaderName);

    Vc7StageMaps maps = {};
    maps.UboCount = 1;  maps.UboSlot[0]  = 0;
    maps.SsboCount = 2; maps.SsboSlot[0] = 0; maps.SsboSlot[1] = 1;

    bool copyOk = CopyProgDataToBinary(csCode, csCodeBytes, csProgData, MESA_SHADER_COMPUTE, &maps, &OutProg->Cs);
    free(csCode);
    ralloc_free(csProgData);
    ralloc_free(b.shader);
    ReleaseSRWLockExclusive(&Compiler->Lock);
    if (!copyOk) {
        Vc7V3dFreeCompute(OutProg);
        SetErr(ErrBuf, ErrBufSize, "Out of memory copying BC decode QPU binary");
        return false;
    }
    return true;
}
