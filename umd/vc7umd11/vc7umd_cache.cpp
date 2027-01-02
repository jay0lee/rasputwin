/*
 * RasPutWin - VideoCore VII D3D11 UMD Two-Tier BLAKE3 Shader Cache (vc7umd_cache.cpp)
 *
 * Implements:
 *   - Clean-room BLAKE3-256 cryptographic hash (zero external dependencies)
 *   - Thread-safe (SRWLOCK) two-level in-memory cache:
 *       L1: StageKey (BuildSalt + StageTag + DXBC) -> SPIR-V words
 *       L2: ProgramKey (BuildSalt + StageKeys + VC7_FS_COMPILE_KEY) ->
 *           VC7_COMPILED_GRAPHICS / VC7_COMPILED_COMPUTE + ShaderSlab GPU VAs
 *   - D3DWDDM2_2DDI runtime shader cache session DDIs & GetValue/StoreValue backing
 *     with CRC32 blob validation via Vc7V3dSerialize/Deserialize (zero raw disk I/O!)
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: MIT
 */

#include "vc7umd11.h"
#include <string.h>

/* =========================================================================
 * Clean-Room BLAKE3-256 Implementation (Spec-Exact, Zero External Deps)
 * ========================================================================= */

namespace {

static const UINT32 kBlake3Iv[8] = {
    0x6A09E667u, 0xBB67AE85u, 0x3C6EF372u, 0xA54FF53Au,
    0x510E527Fu, 0x9B05688Cu, 0x1F83D9ABu, 0x5BE0CD19u
};

static const UINT8 kBlake3MsgPerm[16] = {
    2, 6, 3, 10, 7, 0, 4, 13, 1, 11, 12, 5, 9, 14, 15, 8
};

static const UINT32 kBlake3FlagChunkStart = 1u << 0;
static const UINT32 kBlake3FlagChunkEnd   = 1u << 1;
static const UINT32 kBlake3FlagParent     = 1u << 2;
static const UINT32 kBlake3FlagRoot       = 1u << 3;

static inline UINT32 Rotr32(UINT32 x, UINT32 n)
{
    return (x >> n) | (x << (32u - n));
}

static inline UINT32 LoadLe32(const UINT8 *p)
{
    return ((UINT32)p[0]) |
           ((UINT32)p[1] << 8) |
           ((UINT32)p[2] << 16) |
           ((UINT32)p[3] << 24);
}

static inline void StoreLe32(UINT8 *p, UINT32 w)
{
    p[0] = (UINT8)(w & 0xFFu);
    p[1] = (UINT8)((w >> 8) & 0xFFu);
    p[2] = (UINT8)((w >> 16) & 0xFFu);
    p[3] = (UINT8)((w >> 24) & 0xFFu);
}

static inline void Blake3G(UINT32 state[16], size_t a, size_t b, size_t c, size_t d,
                           UINT32 mx, UINT32 my)
{
    state[a] = state[a] + state[b] + mx;
    state[d] = Rotr32(state[d] ^ state[a], 16);
    state[c] = state[c] + state[d];
    state[b] = Rotr32(state[b] ^ state[c], 12);
    state[a] = state[a] + state[b] + my;
    state[d] = Rotr32(state[d] ^ state[a], 8);
    state[c] = state[c] + state[d];
    state[b] = Rotr32(state[b] ^ state[c], 7);
}

static void Blake3Round(UINT32 state[16], const UINT32 m[16])
{
    /* Columns */
    Blake3G(state, 0, 4,  8, 12, m[0],  m[1]);
    Blake3G(state, 1, 5,  9, 13, m[2],  m[3]);
    Blake3G(state, 2, 6, 10, 14, m[4],  m[5]);
    Blake3G(state, 3, 7, 11, 15, m[6],  m[7]);
    /* Diagonals */
    Blake3G(state, 0, 5, 10, 15, m[8],  m[9]);
    Blake3G(state, 1, 6, 11, 12, m[10], m[11]);
    Blake3G(state, 2, 7,  8, 13, m[12], m[13]);
    Blake3G(state, 3, 4,  9, 14, m[14], m[15]);
}

static void Blake3Compress(const UINT32 cv[8], const UINT8 block[64],
                           UINT8 blockLen, UINT64 counter, UINT32 flags,
                           UINT32 out[16])
{
    UINT32 m[16];
    for (int i = 0; i < 16; ++i) {
        m[i] = LoadLe32(block + i * 4);
    }

    UINT32 state[16] = {
        cv[0], cv[1], cv[2], cv[3],
        cv[4], cv[5], cv[6], cv[7],
        kBlake3Iv[0], kBlake3Iv[1], kBlake3Iv[2], kBlake3Iv[3],
        (UINT32)counter, (UINT32)(counter >> 32),
        (UINT32)blockLen, flags
    };

    for (int r = 0; r < 7; ++r) {
        Blake3Round(state, m);
        if (r < 6) {
            UINT32 perm[16];
            for (int i = 0; i < 16; ++i) {
                perm[i] = m[kBlake3MsgPerm[i]];
            }
            memcpy(m, perm, sizeof(m));
        }
    }

    for (int i = 0; i < 8; ++i) {
        state[i] ^= state[i + 8];
        state[i + 8] ^= cv[i];
    }
    memcpy(out, state, sizeof(state));
}

struct Blake3ChunkState {
    UINT32 Cv[8];
    UINT64 ChunkCounter;
    UINT8  Buf[64];
    UINT8  BufLen;
    UINT8  BlocksCompressed;
};

struct Blake3Output {
    UINT32 InputCv[8];
    UINT8  Block[64];
    UINT8  BlockLen;
    UINT64 Counter;
    UINT32 Flags;
};

static void ChunkInit(Blake3ChunkState *cs, UINT64 chunkCounter)
{
    memcpy(cs->Cv, kBlake3Iv, sizeof(cs->Cv));
    cs->ChunkCounter     = chunkCounter;
    memset(cs->Buf, 0, sizeof(cs->Buf));
    cs->BufLen           = 0;
    cs->BlocksCompressed = 0;
}

static size_t ChunkLen(const Blake3ChunkState *cs)
{
    return (size_t)cs->BlocksCompressed * 64u + (size_t)cs->BufLen;
}

static void ChunkUpdate(Blake3ChunkState *cs, const UINT8 *input, size_t len)
{
    while (len > 0) {
        if (cs->BufLen == 64u) {
            UINT32 out[16];
            UINT32 flags = (cs->BlocksCompressed == 0) ? kBlake3FlagChunkStart : 0u;
            Blake3Compress(cs->Cv, cs->Buf, 64u, cs->ChunkCounter, flags, out);
            memcpy(cs->Cv, out, 8u * sizeof(UINT32));
            cs->BlocksCompressed++;
            memset(cs->Buf, 0, sizeof(cs->Buf));
            cs->BufLen = 0;
        }
        size_t take = 64u - (size_t)cs->BufLen;
        if (take > len) {
            take = len;
        }
        memcpy(cs->Buf + cs->BufLen, input, take);
        cs->BufLen = (UINT8)(cs->BufLen + take);
        input += take;
        len   -= take;
    }
}

static Blake3Output ChunkOutput(const Blake3ChunkState *cs)
{
    Blake3Output o;
    memcpy(o.InputCv, cs->Cv, sizeof(o.InputCv));
    memcpy(o.Block, cs->Buf, sizeof(o.Block));
    o.BlockLen = cs->BufLen;
    o.Counter  = cs->ChunkCounter;
    o.Flags    = kBlake3FlagChunkEnd | ((cs->BlocksCompressed == 0) ? kBlake3FlagChunkStart : 0u);
    return o;
}

static void OutputChainingValue(const Blake3Output *o, UINT32 outCv[8])
{
    UINT32 words[16];
    Blake3Compress(o->InputCv, o->Block, o->BlockLen, o->Counter, o->Flags, words);
    memcpy(outCv, words, 8u * sizeof(UINT32));
}

static void OutputRootBytes(const Blake3Output *o, UINT8 outBytes[32])
{
    UINT32 words[16];
    Blake3Compress(o->InputCv, o->Block, o->BlockLen, 0, o->Flags | kBlake3FlagRoot, words);
    for (int i = 0; i < 8; ++i) {
        StoreLe32(outBytes + i * 4, words[i]);
    }
}

static Blake3Output ParentOutput(const UINT32 leftCv[8], const UINT32 rightCv[8])
{
    Blake3Output o;
    memcpy(o.InputCv, kBlake3Iv, sizeof(o.InputCv));
    for (int i = 0; i < 8; ++i) {
        StoreLe32(o.Block + i * 4, leftCv[i]);
        StoreLe32(o.Block + 32 + i * 4, rightCv[i]);
    }
    o.BlockLen = 64u;
    o.Counter  = 0;
    o.Flags    = kBlake3FlagParent;
    return o;
}

struct Blake3Hasher {
    Blake3ChunkState Chunk;
    UINT32           CvStack[54][8];
    UINT8            CvStackLen;
};

static void HasherInit(Blake3Hasher *h)
{
    ChunkInit(&h->Chunk, 0);
    h->CvStackLen = 0;
}

static void HasherAddChunkCv(Blake3Hasher *h, UINT32 newCv[8], UINT64 totalChunks)
{
    while ((totalChunks & 1ull) == 0) {
        h->CvStackLen--;
        Blake3Output parent = ParentOutput(h->CvStack[h->CvStackLen], newCv);
        OutputChainingValue(&parent, newCv);
        totalChunks >>= 1;
    }
    memcpy(h->CvStack[h->CvStackLen], newCv, 8u * sizeof(UINT32));
    h->CvStackLen++;
}

static void HasherUpdate(Blake3Hasher *h, const void *data, size_t len)
{
    const UINT8 *p = (const UINT8 *)data;
    while (len > 0) {
        if (ChunkLen(&h->Chunk) == 1024u) {
            Blake3Output co = ChunkOutput(&h->Chunk);
            UINT32 cv[8];
            OutputChainingValue(&co, cv);
            UINT64 totalChunks = h->Chunk.ChunkCounter + 1ull;
            HasherAddChunkCv(h, cv, totalChunks);
            ChunkInit(&h->Chunk, totalChunks);
        }
        size_t want = 1024u - ChunkLen(&h->Chunk);
        size_t take = (len < want) ? len : want;
        ChunkUpdate(&h->Chunk, p, take);
        p   += take;
        len -= take;
    }
}

static void HasherFinalize(const Blake3Hasher *h, VC7_BLAKE3_HASH *outHash)
{
    Blake3Output out = ChunkOutput(&h->Chunk);
    UINT8 stackLen = h->CvStackLen;
    while (stackLen > 0) {
        stackLen--;
        UINT32 rightCv[8];
        OutputChainingValue(&out, rightCv);
        out = ParentOutput(h->CvStack[stackLen], rightCv);
    }
    OutputRootBytes(&out, outHash->Bytes);
}

static inline UINT32 HashBucket(const VC7_BLAKE3_HASH *Key)
{
    UINT32 h = LoadLe32(Key->Bytes);
    return h & (VC7_UMD_CACHE_BUCKETS - 1u);
}

static inline BOOL HashEqual(const VC7_BLAKE3_HASH *A, const VC7_BLAKE3_HASH *B)
{
    return memcmp(A->Bytes, B->Bytes, sizeof(A->Bytes)) == 0;
}

static void SetErr(char *ErrBuf, SIZE_T ErrBufSize, const char *Msg)
{
    if (!ErrBuf || ErrBufSize == 0 || !Msg) {
        return;
    }
    SIZE_T n = strlen(Msg);
    if (n >= ErrBufSize) {
        n = ErrBufSize - 1;
    }
    memcpy(ErrBuf, Msg, n);
    ErrBuf[n] = '\0';
}

static BOOL UploadStageCodeToSlabLocked(
    VC7_UMD_DEVICE *Dev,
    VC7_SHADER_CACHE *Cache,
    const VOID *Code,
    UINT32 CodeBytes,
    UINT32 *OutGpuVa)
{
    *OutGpuVa = 0u;
    if (!Code || CodeBytes == 0u) {
        return TRUE;
    }

    /* Deduplicate identical QPU shader machine code in ShaderSlab by BLAKE3 hash so
     * shader variants sharing VS/Coord/FS/GS QPU code reuse the exact same BO address
     * and QPU I-cache lines with zero duplicate WC allocations. */
    VC7_BLAKE3_HASH codeHash;
    Blake3Hasher hc;
    HasherInit(&hc);
    HasherUpdate(&hc, &CodeBytes, sizeof(CodeBytes));
    HasherUpdate(&hc, Code, CodeBytes);
    HasherFinalize(&hc, &codeHash);

    UINT32 bucket = HashBucket(&codeHash);
    for (VC7_CODE_BO_CACHE_ENTRY *ce = Cache->CodeBuckets[bucket]; ce; ce = ce->Next) {
        if (ce->CodeBytes == CodeBytes && HashEqual(&ce->CodeHash, &codeHash)) {
            *OutGpuVa = ce->GpuVa;
            InterlockedIncrement64((volatile LONG64 *)&Cache->Stats.CodeBoHits);
            return TRUE;
        }
    }

    UINT32 gpuVa = 0u;
    if (FAILED(Vc7UmdShaderSlabUpload(Dev, Code, CodeBytes, &gpuVa))) {
        return FALSE;
    }

    VC7_CODE_BO_CACHE_ENTRY *entry = (VC7_CODE_BO_CACHE_ENTRY *)HeapAlloc(
        GetProcessHeap(), HEAP_ZERO_MEMORY, sizeof(VC7_CODE_BO_CACHE_ENTRY));
    if (entry) {
        entry->CodeHash  = codeHash;
        entry->CodeBytes = CodeBytes;
        entry->GpuVa     = gpuVa;
        entry->Next      = Cache->CodeBuckets[bucket];
        Cache->CodeBuckets[bucket] = entry;
    }

    *OutGpuVa = gpuVa;
    InterlockedIncrement64((volatile LONG64 *)&Cache->Stats.CodeBoUploads);
    return TRUE;
}

static BOOL UploadGraphicsProgramToSlab(VC7_UMD_DEVICE *Dev, VC7_PROG_CACHE_ENTRY *Entry)
{
    if (!Dev || !Entry || Entry->Uploaded) {
        return TRUE;
    }
    if (!Dev->RingInitialized || !Dev->SlabHead) {
        /* Unit-test or mock-device mode without GPU BO slab */
        return TRUE;
    }

    VC7_SHADER_CACHE *cache = &Dev->ShaderCache;
    UINT32 coordVa = 0u;
    UINT32 vsVa    = 0u;
    UINT32 fsVa    = 0u;
    UINT32 gsBinVa = 0u;
    UINT32 gsVa    = 0u;

    if (!UploadStageCodeToSlabLocked(Dev, cache, Entry->Graphics.Coord.Code,
                                     Entry->Graphics.Coord.CodeBytes, &coordVa) ||
        !UploadStageCodeToSlabLocked(Dev, cache, Entry->Graphics.Vs.Code,
                                     Entry->Graphics.Vs.CodeBytes, &vsVa) ||
        !UploadStageCodeToSlabLocked(Dev, cache, Entry->Graphics.Fs.Code,
                                     Entry->Graphics.Fs.CodeBytes, &fsVa)) {
        return FALSE;
    }
    if (Entry->Graphics.HasGs) {
        if (!UploadStageCodeToSlabLocked(Dev, cache, Entry->Graphics.GsBin.Code,
                                         Entry->Graphics.GsBin.CodeBytes, &gsBinVa) ||
            !UploadStageCodeToSlabLocked(Dev, cache, Entry->Graphics.Gs.Code,
                                         Entry->Graphics.Gs.CodeBytes, &gsVa)) {
            return FALSE;
        }
    }

    Entry->CoordCodeGpuVa = coordVa;
    Entry->VsCodeGpuVa    = vsVa;
    Entry->FsCodeGpuVa    = fsVa;
    Entry->GsBinCodeGpuVa = gsBinVa;
    Entry->GsCodeGpuVa    = gsVa;
    Entry->Uploaded       = TRUE;
    return TRUE;
}

static BOOL UploadComputeProgramToSlab(VC7_UMD_DEVICE *Dev, VC7_PROG_CACHE_ENTRY *Entry)
{
    if (!Dev || !Entry || Entry->Uploaded) {
        return TRUE;
    }
    if (!Dev->RingInitialized || !Dev->SlabHead) {
        return TRUE;
    }

    UINT32 csVa = 0u;
    if (!UploadStageCodeToSlabLocked(Dev, &Dev->ShaderCache, Entry->Compute.Cs.Code,
                                     Entry->Compute.Cs.CodeBytes, &csVa)) {
        return FALSE;
    }

    Entry->CsCodeGpuVa = csVa;
    Entry->Uploaded    = TRUE;
    return TRUE;
}

static BOOL TryAdapterProgCacheGet(
    VC7_UMD_ADAPTER *Adapter,
    const VC7_BLAKE3_HASH *Key,
    BOOL IsCompute,
    UINT8 **OutBlob,
    UINT32 *OutBytes)
{
    *OutBlob  = NULL;
    *OutBytes = 0u;
    if (!Adapter || !Adapter->ProgCacheEnabled || !Key) {
        return FALSE;
    }

    UINT32 bucket = HashBucket(Key);
    AcquireSRWLockShared(&Adapter->ProgCacheLock);
    for (VC7_ADAPTER_PROG_ENTRY *e = Adapter->ProgCacheBuckets[bucket]; e; e = e->Next) {
        if (e->IsCompute == IsCompute && HashEqual(&e->Key, Key) && e->Blob && e->BlobBytes > 0u) {
            UINT8 *copy = (UINT8 *)HeapAlloc(GetProcessHeap(), 0, e->BlobBytes);
            if (copy) {
                memcpy(copy, e->Blob, e->BlobBytes);
                *OutBlob  = copy;
                *OutBytes = e->BlobBytes;
            }
            ReleaseSRWLockShared(&Adapter->ProgCacheLock);
            return (*OutBlob != NULL);
        }
    }
    ReleaseSRWLockShared(&Adapter->ProgCacheLock);
    return FALSE;
}

static VOID EvictOneAdapterProgLocked(VC7_UMD_ADAPTER *Adapter, UINT32 StartBucket)
{
    for (UINT32 step = 0u; step < VC7_UMD_CACHE_BUCKETS; ++step) {
        UINT32 b = (StartBucket + step) & (VC7_UMD_CACHE_BUCKETS - 1u);
        VC7_ADAPTER_PROG_ENTRY **pp = &Adapter->ProgCacheBuckets[b];
        if (!*pp) {
            continue;
        }
        /* Evict oldest (bucket tail) entry; callers only hold independent copies */
        while ((*pp)->Next != NULL) {
            pp = &(*pp)->Next;
        }
        VC7_ADAPTER_PROG_ENTRY *victim = *pp;
        *pp = NULL;
        if (Adapter->ProgCacheCount > 0u) {
            Adapter->ProgCacheCount--;
        }
        if (Adapter->ProgCacheBytes >= victim->BlobBytes) {
            Adapter->ProgCacheBytes -= victim->BlobBytes;
        } else {
            Adapter->ProgCacheBytes = 0ull;
        }
        if (victim->Blob) {
            HeapFree(GetProcessHeap(), 0, victim->Blob);
        }
        HeapFree(GetProcessHeap(), 0, victim);
        return;
    }
}

static VOID TryAdapterProgCacheStore(
    VC7_UMD_ADAPTER *Adapter,
    const VC7_BLAKE3_HASH *Key,
    BOOL IsCompute,
    const VOID *Blob,
    UINT32 BlobBytes)
{
    if (!Adapter || !Adapter->ProgCacheEnabled || !Key || !Blob ||
        BlobBytes == 0u || BlobBytes > (4u * 1024u * 1024u)) {
        return;
    }

    UINT32 bucket = HashBucket(Key);
    AcquireSRWLockExclusive(&Adapter->ProgCacheLock);
    for (VC7_ADAPTER_PROG_ENTRY *e = Adapter->ProgCacheBuckets[bucket]; e; e = e->Next) {
        if (e->IsCompute == IsCompute && HashEqual(&e->Key, Key)) {
            ReleaseSRWLockExclusive(&Adapter->ProgCacheLock);
            return;
        }
    }
    while ((Adapter->ProgCacheCount >= VC7_UMD_ADAPTER_PROG_MAX_ENTRIES ||
            Adapter->ProgCacheBytes + (UINT64)BlobBytes > VC7_UMD_ADAPTER_PROG_MAX_BYTES) &&
           Adapter->ProgCacheCount > 0u) {
        EvictOneAdapterProgLocked(Adapter, bucket + 1u);
    }
    UINT8 *buf = (UINT8 *)HeapAlloc(GetProcessHeap(), 0, BlobBytes);
    VC7_ADAPTER_PROG_ENTRY *ne = (VC7_ADAPTER_PROG_ENTRY *)HeapAlloc(
        GetProcessHeap(), HEAP_ZERO_MEMORY, sizeof(VC7_ADAPTER_PROG_ENTRY));
    if (!buf || !ne) {
        if (buf) HeapFree(GetProcessHeap(), 0, buf);
        if (ne)  HeapFree(GetProcessHeap(), 0, ne);
        ReleaseSRWLockExclusive(&Adapter->ProgCacheLock);
        return;
    }
    memcpy(buf, Blob, BlobBytes);
    ne->Key       = *Key;
    ne->IsCompute = IsCompute;
    ne->Blob      = buf;
    ne->BlobBytes = BlobBytes;
    ne->Next      = Adapter->ProgCacheBuckets[bucket];
    Adapter->ProgCacheBuckets[bucket] = ne;
    Adapter->ProgCacheCount++;
    Adapter->ProgCacheBytes += (UINT64)BlobBytes;
    ReleaseSRWLockExclusive(&Adapter->ProgCacheLock);
}

static BOOL TryAdapterStageCacheGet(
    VC7_UMD_ADAPTER *Adapter,
    const VC7_BLAKE3_HASH *Key,
    UINT32 **OutSpirvCopy,
    UINT32 *OutWordCount)
{
    *OutSpirvCopy = NULL;
    *OutWordCount = 0u;
    if (!Adapter || !Adapter->ProgCacheEnabled || !Key) {
        return FALSE;
    }

    UINT32 bucket = HashBucket(Key);
    AcquireSRWLockShared(&Adapter->ProgCacheLock);
    for (VC7_ADAPTER_STAGE_ENTRY *e = Adapter->StageCacheBuckets[bucket]; e; e = e->Next) {
        if (HashEqual(&e->Key, Key) && e->SpirvWords && e->WordCount > 0u) {
            SIZE_T bytes = (SIZE_T)e->WordCount * sizeof(UINT32);
            UINT32 *copy = (UINT32 *)HeapAlloc(GetProcessHeap(), 0, bytes);
            if (copy) {
                memcpy(copy, e->SpirvWords, bytes);
                *OutSpirvCopy = copy;
                *OutWordCount = e->WordCount;
            }
            ReleaseSRWLockShared(&Adapter->ProgCacheLock);
            return (*OutSpirvCopy != NULL);
        }
    }
    ReleaseSRWLockShared(&Adapter->ProgCacheLock);
    return FALSE;
}

static VOID EvictOneAdapterStageLocked(VC7_UMD_ADAPTER *Adapter, UINT32 StartBucket)
{
    for (UINT32 step = 0u; step < VC7_UMD_CACHE_BUCKETS; ++step) {
        UINT32 b = (StartBucket + step) & (VC7_UMD_CACHE_BUCKETS - 1u);
        VC7_ADAPTER_STAGE_ENTRY **pp = &Adapter->StageCacheBuckets[b];
        if (!*pp) {
            continue;
        }
        while ((*pp)->Next != NULL) {
            pp = &(*pp)->Next;
        }
        VC7_ADAPTER_STAGE_ENTRY *victim = *pp;
        *pp = NULL;
        UINT64 vBytes = (UINT64)victim->WordCount * sizeof(UINT32);
        if (Adapter->StageCacheCount > 0u) {
            Adapter->StageCacheCount--;
        }
        if (Adapter->StageCacheBytes >= vBytes) {
            Adapter->StageCacheBytes -= vBytes;
        } else {
            Adapter->StageCacheBytes = 0ull;
        }
        if (victim->SpirvWords) {
            HeapFree(GetProcessHeap(), 0, victim->SpirvWords);
        }
        HeapFree(GetProcessHeap(), 0, victim);
        return;
    }
}

static VOID TryAdapterStageCacheStore(
    VC7_UMD_ADAPTER *Adapter,
    const VC7_BLAKE3_HASH *Key,
    const UINT32 *SpirvWords,
    UINT32 WordCount)
{
    UINT64 byteLen = (UINT64)WordCount * sizeof(UINT32);
    if (!Adapter || !Adapter->ProgCacheEnabled || !Key || !SpirvWords ||
        WordCount == 0u || byteLen > (2ull * 1024ull * 1024ull)) {
        return;
    }

    UINT32 bucket = HashBucket(Key);
    AcquireSRWLockExclusive(&Adapter->ProgCacheLock);
    for (VC7_ADAPTER_STAGE_ENTRY *e = Adapter->StageCacheBuckets[bucket]; e; e = e->Next) {
        if (HashEqual(&e->Key, Key)) {
            ReleaseSRWLockExclusive(&Adapter->ProgCacheLock);
            return;
        }
    }
    while ((Adapter->StageCacheCount >= VC7_UMD_ADAPTER_STAGE_MAX_ENTRIES ||
            Adapter->StageCacheBytes + byteLen > VC7_UMD_ADAPTER_STAGE_MAX_BYTES) &&
           Adapter->StageCacheCount > 0u) {
        EvictOneAdapterStageLocked(Adapter, bucket + 1u);
    }
    UINT32 *buf = (UINT32 *)HeapAlloc(GetProcessHeap(), 0, (SIZE_T)byteLen);
    VC7_ADAPTER_STAGE_ENTRY *ne = (VC7_ADAPTER_STAGE_ENTRY *)HeapAlloc(
        GetProcessHeap(), HEAP_ZERO_MEMORY, sizeof(VC7_ADAPTER_STAGE_ENTRY));
    if (!buf || !ne) {
        if (buf) HeapFree(GetProcessHeap(), 0, buf);
        if (ne)  HeapFree(GetProcessHeap(), 0, ne);
        ReleaseSRWLockExclusive(&Adapter->ProgCacheLock);
        return;
    }
    memcpy(buf, SpirvWords, (SIZE_T)byteLen);
    ne->Key        = *Key;
    ne->SpirvWords = buf;
    ne->WordCount  = WordCount;
    ne->Next       = Adapter->StageCacheBuckets[bucket];
    Adapter->StageCacheBuckets[bucket] = ne;
    Adapter->StageCacheCount++;
    Adapter->StageCacheBytes += byteLen;
    ReleaseSRWLockExclusive(&Adapter->ProgCacheLock);
}

static inline BOOL IsSandboxCacheDeniedHr(HRESULT Hr)
{
    return (Hr == (HRESULT)0x80070005L /* E_ACCESSDENIED */ ||
            Hr == (HRESULT)0xC0000022L /* STATUS_ACCESS_DENIED */ ||
            Hr == (HRESULT)0xD0000022L /* HRESULT_FROM_NT(STATUS_ACCESS_DENIED) */ ||
            Hr == E_NOTIMPL) ? TRUE : FALSE;
}

static BOOL TryRuntimeCacheGet(
    VC7_UMD_DEVICE *Dev,
    const VC7_BLAKE3_HASH *Key,
    UINT8 *ScratchBuf,
    UINT32 ScratchCap,
    UINT8 **OutBlob,
    UINT32 *OutBytes,
    BOOL *OutHeapAllocated)
{
    *OutBlob          = NULL;
    *OutBytes         = 0;
    *OutHeapAllocated = FALSE;

    if (!Dev || !Dev->HasWddm22UMCallbacks ||
        !Dev->UMCallbacks.pfnShaderCacheGetValueCb ||
        !Dev->ActiveCacheSession || !Dev->ActiveCacheSession->Active ||
        Dev->ActiveCacheSession->ReadDisabled) {
        return FALSE;
    }

    D3DWDDM2_2DDI_SHADERCACHE_HASH ddiHash;
    memcpy(ddiHash.Hash, Key->Bytes, sizeof(ddiHash.Hash));

    SIZE_T valueLen = 0;
    HRESULT hr = Dev->UMCallbacks.pfnShaderCacheGetValueCb(
        Dev->ActiveCacheSession->hRtSession,
        &ddiHash,
        Key->Bytes,
        sizeof(Key->Bytes),
        NULL,
        &valueLen);
    if (FAILED(hr) || valueLen == 0 || valueLen > (16u * 1024u * 1024u)) {
        if (IsSandboxCacheDeniedHr(hr)) {
            Dev->ActiveCacheSession->ReadDisabled = TRUE;
        }
        return FALSE;
    }

    UINT8 *buf     = NULL;
    BOOL heapAlloc = FALSE;
    if (ScratchBuf != NULL && valueLen <= (SIZE_T)ScratchCap) {
        buf = ScratchBuf;
    } else {
        buf = (UINT8 *)HeapAlloc(GetProcessHeap(), 0, valueLen);
        if (!buf) {
            return FALSE;
        }
        heapAlloc = TRUE;
    }

    SIZE_T actualLen = valueLen;
    hr = Dev->UMCallbacks.pfnShaderCacheGetValueCb(
        Dev->ActiveCacheSession->hRtSession,
        &ddiHash,
        Key->Bytes,
        sizeof(Key->Bytes),
        buf,
        &actualLen);
    if (FAILED(hr) || actualLen == 0 || actualLen > valueLen) {
        if (heapAlloc) {
            HeapFree(GetProcessHeap(), 0, buf);
        }
        if (IsSandboxCacheDeniedHr(hr)) {
            Dev->ActiveCacheSession->ReadDisabled = TRUE;
        }
        return FALSE;
    }

    *OutBlob          = buf;
    *OutBytes         = (UINT32)actualLen;
    *OutHeapAllocated = heapAlloc;
    return TRUE;
}

static VOID TryRuntimeCacheStore(
    VC7_UMD_DEVICE *Dev,
    const VC7_BLAKE3_HASH *Key,
    const VOID *Blob,
    UINT32 BlobBytes)
{
    if (!Dev || !Blob || BlobBytes == 0 ||
        !Dev->HasWddm22UMCallbacks ||
        !Dev->UMCallbacks.pfnShaderCacheStoreValueCb ||
        !Dev->ActiveCacheSession || !Dev->ActiveCacheSession->Active ||
        Dev->ActiveCacheSession->WriteDisabled) {
        return;
    }

    D3DWDDM2_2DDI_SHADERCACHE_HASH ddiHash;
    memcpy(ddiHash.Hash, Key->Bytes, sizeof(ddiHash.Hash));

    HRESULT hr = Dev->UMCallbacks.pfnShaderCacheStoreValueCb(
        Dev->ActiveCacheSession->hRtSession,
        &ddiHash,
        Key->Bytes,
        sizeof(Key->Bytes),
        Blob,
        BlobBytes);
    if (SUCCEEDED(hr)) {
        Dev->ActiveCacheSession->ConsecutiveWriteFails = 0u;
        InterlockedIncrement64((volatile LONG64 *)&Dev->ShaderCache.Stats.RuntimeStores);
    } else if (IsSandboxCacheDeniedHr(hr)) {
        Dev->ActiveCacheSession->WriteDisabled = TRUE;
    } else if (++Dev->ActiveCacheSession->ConsecutiveWriteFails >= 8u) {
        Dev->ActiveCacheSession->WriteDisabled = TRUE;
    }
}

} /* anonymous namespace */

/* =========================================================================
 * Public BLAKE3 & Cache Functions
 * ========================================================================= */

extern "C" VOID Vc7UmdBlake3Hash(const VOID *Data, SIZE_T Len, VC7_BLAKE3_HASH *OutHash)
{
    if (!OutHash) {
        return;
    }
    Blake3Hasher h;
    HasherInit(&h);
    if (Data && Len > 0) {
        HasherUpdate(&h, Data, Len);
    }
    HasherFinalize(&h, OutHash);
}

extern "C" VOID Vc7UmdShaderCacheInit(VC7_SHADER_CACHE *Cache, const VC7_UMD_ADAPTER_INFO *Info)
{
    if (!Cache) {
        return;
    }
    memset(Cache, 0, sizeof(*Cache));
    InitializeSRWLock(&Cache->Lock);

    Cache->BuildSalt[0] = VC7_UMD_CACHE_SCHEMA_VER;
    if (Info) {
        Cache->BuildSalt[1] = Info->DriverBuildNumber;
        Cache->BuildSalt[2] = Info->V3dHubIdent0 ^ Info->V3dHubIdent3;
        Cache->BuildSalt[3] = Info->V3dCore0Ident0;
        Cache->BuildSalt[4] = Info->V3dCore0Ident1;
        Cache->BuildSalt[5] = Info->V3dCore0Ident2;
    }
}

extern "C" VOID Vc7UmdShaderCacheDestroy(VC7_SHADER_CACHE *Cache)
{
    if (!Cache) {
        return;
    }

    AcquireSRWLockExclusive(&Cache->Lock);
    for (UINT32 i = 0; i < VC7_UMD_CACHE_BUCKETS; ++i) {
        VC7_STAGE_CACHE_ENTRY *se = Cache->StageBuckets[i];
        while (se) {
            VC7_STAGE_CACHE_ENTRY *next = se->Next;
            if (se->SpirvWords) {
                if (se->HeapOwned) {
                    HeapFree(GetProcessHeap(), 0, se->SpirvWords);
                } else {
                    Vc7V3dFreeBuffer(se->SpirvWords);
                }
            }
            HeapFree(GetProcessHeap(), 0, se);
            se = next;
        }
        Cache->StageBuckets[i] = NULL;

        VC7_PROG_CACHE_ENTRY *pe = Cache->ProgBuckets[i];
        while (pe) {
            VC7_PROG_CACHE_ENTRY *next = pe->Next;
            if (pe->IsCompute) {
                Vc7V3dFreeCompute(&pe->Compute);
            } else {
                Vc7V3dFreeGraphics(&pe->Graphics);
            }
            HeapFree(GetProcessHeap(), 0, pe);
            pe = next;
        }
        Cache->ProgBuckets[i] = NULL;

        VC7_CODE_BO_CACHE_ENTRY *ce = Cache->CodeBuckets[i];
        while (ce) {
            VC7_CODE_BO_CACHE_ENTRY *next = ce->Next;
            HeapFree(GetProcessHeap(), 0, ce);
            ce = next;
        }
        Cache->CodeBuckets[i] = NULL;
    }
    ReleaseSRWLockExclusive(&Cache->Lock);
}

extern "C" VOID Vc7UmdAdapterProgCacheDestroy(VC7_UMD_ADAPTER *Adapter)
{
    if (!Adapter || !Adapter->ProgCacheEnabled) {
        return;
    }
    AcquireSRWLockExclusive(&Adapter->ProgCacheLock);
    for (UINT32 i = 0u; i < VC7_UMD_CACHE_BUCKETS; ++i) {
        VC7_ADAPTER_PROG_ENTRY *e = Adapter->ProgCacheBuckets[i];
        while (e) {
            VC7_ADAPTER_PROG_ENTRY *next = e->Next;
            if (e->Blob) {
                HeapFree(GetProcessHeap(), 0, e->Blob);
            }
            HeapFree(GetProcessHeap(), 0, e);
            e = next;
        }
        Adapter->ProgCacheBuckets[i] = NULL;

        VC7_ADAPTER_STAGE_ENTRY *se = Adapter->StageCacheBuckets[i];
        while (se) {
            VC7_ADAPTER_STAGE_ENTRY *next = se->Next;
            if (se->SpirvWords) {
                HeapFree(GetProcessHeap(), 0, se->SpirvWords);
            }
            HeapFree(GetProcessHeap(), 0, se);
            se = next;
        }
        Adapter->StageCacheBuckets[i] = NULL;
    }
    Adapter->ProgCacheCount  = 0u;
    Adapter->ProgCacheBytes  = 0ull;
    Adapter->StageCacheCount = 0u;
    Adapter->StageCacheBytes = 0ull;
    Adapter->ProgCacheEnabled = FALSE;
    ReleaseSRWLockExclusive(&Adapter->ProgCacheLock);
}

extern "C" VOID Vc7UmdShaderCacheComputeStageKey(
    const VC7_SHADER_CACHE *Cache,
    UINT32 StageTag,
    const VOID *DxbcData,
    UINT32 DxbcSize,
    VC7_BLAKE3_HASH *OutStageKey)
{
    if (!Cache || !DxbcData || DxbcSize == 0u || !OutStageKey) {
        return;
    }
    Blake3Hasher h;
    HasherInit(&h);
    HasherUpdate(&h, Cache->BuildSalt, sizeof(Cache->BuildSalt));
    HasherUpdate(&h, &StageTag, sizeof(StageTag));
    HasherUpdate(&h, DxbcData, DxbcSize);
    HasherFinalize(&h, OutStageKey);
}

static BOOL GetOrTranslateDxbcInternal(
    VC7_UMD_ADAPTER *Adapter,
    VC7_SHADER_CACHE *Cache,
    UINT32 StageTag,
    const VC7_BLAKE3_HASH *PrecomputedKey,
    const VOID *DxbcData,
    UINT32 DxbcSize,
    VC7_BLAKE3_HASH *OutStageKey,
    const UINT32 **OutSpirvWords,
    UINT32 *OutWordCount,
    char *ErrBuf,
    SIZE_T ErrBufSize)
{
    if (!Cache || !DxbcData || DxbcSize == 0 || !OutStageKey || !OutSpirvWords || !OutWordCount) {
        SetErr(ErrBuf, ErrBufSize, "Invalid argument to GetOrTranslateDxbc");
        return FALSE;
    }

    if (PrecomputedKey != NULL) {
        *OutStageKey = *PrecomputedKey;
    } else {
        Blake3Hasher h;
        HasherInit(&h);
        HasherUpdate(&h, Cache->BuildSalt, sizeof(Cache->BuildSalt));
        HasherUpdate(&h, &StageTag, sizeof(StageTag));
        HasherUpdate(&h, DxbcData, DxbcSize);
        HasherFinalize(&h, OutStageKey);
    }

    UINT32 bucket = HashBucket(OutStageKey);

    /* Fast path: per-device shared read lock */
    AcquireSRWLockShared(&Cache->Lock);
    for (VC7_STAGE_CACHE_ENTRY *e = Cache->StageBuckets[bucket]; e; e = e->Next) {
        if (HashEqual(&e->Key, OutStageKey)) {
            *OutSpirvWords = e->SpirvWords;
            *OutWordCount  = e->WordCount;
            ReleaseSRWLockShared(&Cache->Lock);
            InterlockedIncrement64((volatile LONG64 *)&Cache->Stats.StageHits);
            return TRUE;
        }
    }
    ReleaseSRWLockShared(&Cache->Lock);

    /* Cross-device in-process Adapter L1 stage cache lookup (copies into independent heap buffer) */
    UINT32 *spirvWords = NULL;
    UINT32 wordCount   = 0;
    BOOL heapOwned     = FALSE;
    if (Adapter && TryAdapterStageCacheGet(Adapter, OutStageKey, &spirvWords, &wordCount)) {
        heapOwned = TRUE;
    } else {
        /* Cold miss: translate DXBC -> SPIR-V outside the cache lock */
        if (!Vc7V3dDxbcToSpirv(DxbcData, DxbcSize, &spirvWords, &wordCount, ErrBuf, ErrBufSize)) {
            return FALSE;
        }
        if (Adapter) {
            TryAdapterStageCacheStore(Adapter, OutStageKey, spirvWords, wordCount);
        }
    }

    VC7_STAGE_CACHE_ENTRY *newEntry = (VC7_STAGE_CACHE_ENTRY *)HeapAlloc(
        GetProcessHeap(), HEAP_ZERO_MEMORY, sizeof(VC7_STAGE_CACHE_ENTRY));
    if (!newEntry) {
        if (heapOwned) {
            HeapFree(GetProcessHeap(), 0, spirvWords);
        } else {
            Vc7V3dFreeBuffer(spirvWords);
        }
        SetErr(ErrBuf, ErrBufSize, "Out of memory allocating stage cache entry");
        return FALSE;
    }
    newEntry->Key        = *OutStageKey;
    newEntry->SpirvWords = spirvWords;
    newEntry->WordCount  = wordCount;
    newEntry->HeapOwned  = heapOwned;

    AcquireSRWLockExclusive(&Cache->Lock);
    for (VC7_STAGE_CACHE_ENTRY *e = Cache->StageBuckets[bucket]; e; e = e->Next) {
        if (HashEqual(&e->Key, OutStageKey)) {
            *OutSpirvWords = e->SpirvWords;
            *OutWordCount  = e->WordCount;
            ReleaseSRWLockExclusive(&Cache->Lock);
            if (newEntry->HeapOwned) {
                HeapFree(GetProcessHeap(), 0, newEntry->SpirvWords);
            } else {
                Vc7V3dFreeBuffer(newEntry->SpirvWords);
            }
            HeapFree(GetProcessHeap(), 0, newEntry);
            InterlockedIncrement64((volatile LONG64 *)&Cache->Stats.StageHits);
            return TRUE;
        }
    }
    newEntry->Next = Cache->StageBuckets[bucket];
    Cache->StageBuckets[bucket] = newEntry;
    *OutSpirvWords = newEntry->SpirvWords;
    *OutWordCount  = newEntry->WordCount;
    ReleaseSRWLockExclusive(&Cache->Lock);

    if (heapOwned) {
        InterlockedIncrement64((volatile LONG64 *)&Cache->Stats.StageHits);
    } else {
        InterlockedIncrement64((volatile LONG64 *)&Cache->Stats.StageMisses);
    }
    return TRUE;
}

extern "C" BOOL Vc7UmdShaderCacheGetOrTranslateDxbcEx(
    VC7_UMD_ADAPTER *Adapter,
    VC7_SHADER_CACHE *Cache,
    UINT32 StageTag,
    const VOID *DxbcData,
    UINT32 DxbcSize,
    VC7_BLAKE3_HASH *OutStageKey,
    const UINT32 **OutSpirvWords,
    UINT32 *OutWordCount,
    char *ErrBuf,
    SIZE_T ErrBufSize)
{
    return GetOrTranslateDxbcInternal(
        Adapter, Cache, StageTag, NULL, DxbcData, DxbcSize,
        OutStageKey, OutSpirvWords, OutWordCount, ErrBuf, ErrBufSize);
}

extern "C" BOOL Vc7UmdShaderCacheGetOrTranslateDxbc(
    VC7_SHADER_CACHE *Cache,
    UINT32 StageTag,
    const VOID *DxbcData,
    UINT32 DxbcSize,
    VC7_BLAKE3_HASH *OutStageKey,
    const UINT32 **OutSpirvWords,
    UINT32 *OutWordCount,
    char *ErrBuf,
    SIZE_T ErrBufSize)
{
    return Vc7UmdShaderCacheGetOrTranslateDxbcEx(
        NULL, Cache, StageTag, DxbcData, DxbcSize,
        OutStageKey, OutSpirvWords, OutWordCount, ErrBuf, ErrBufSize);
}

extern "C" const VC7_PROG_CACHE_ENTRY *Vc7UmdShaderCacheGetOrCompileGraphicsPrehashed(
    VC7_UMD_DEVICE *Dev,
    const VC7_BLAKE3_HASH *VsStageKey,
    const VOID *VsDxbc,
    UINT32 VsDxbcSize,
    const UINT32 *VsSpirv,
    UINT32 VsSpirvWords,
    const VC7_BLAKE3_HASH *GsStageKey,
    const VOID *GsDxbc,
    UINT32 GsDxbcSize,
    const UINT32 *GsSpirv,
    UINT32 GsSpirvWords,
    const VC7_BLAKE3_HASH *FsStageKey,
    const VOID *FsDxbc,
    UINT32 FsDxbcSize,
    const UINT32 *FsSpirv,
    UINT32 FsSpirvWords,
    const VC7_FS_COMPILE_KEY *Key,
    char *ErrBuf,
    SIZE_T ErrBufSize)
{
    if (!Dev || !Dev->Adapter || !VsDxbc || VsDxbcSize == 0 ||
        !FsDxbc || FsDxbcSize == 0 || !Key) {
        SetErr(ErrBuf, ErrBufSize, "Invalid argument to GetOrCompileGraphicsPrehashed");
        return NULL;
    }

    const BOOL hasGs = (GsDxbc != NULL && GsDxbcSize > 0u);
    VC7_SHADER_CACHE *cache = &Dev->ShaderCache;

    /* Reuse pre-hashed StageKeys when provided by VC7_UMD_SHADER (zero per-switch DXBC hashing!) */
    VC7_BLAKE3_HASH vsStageKey, gsStageKey, fsStageKey, progKey;
    memset(&gsStageKey, 0, sizeof(gsStageKey));
    {
        UINT32 vsTag = 0x53563756u; /* 'V7VS' */
        UINT32 gsTag = 0x47533756u; /* 'V7SG' */
        UINT32 fsTag = 0x53463756u; /* 'V7FS' */
        UINT32 pgTag = 0x50473756u; /* 'V7GP' */

        if (VsStageKey) {
            vsStageKey = *VsStageKey;
        } else {
            Vc7UmdShaderCacheComputeStageKey(cache, vsTag, VsDxbc, VsDxbcSize, &vsStageKey);
        }

        if (hasGs) {
            if (GsStageKey) {
                gsStageKey = *GsStageKey;
            } else {
                Vc7UmdShaderCacheComputeStageKey(cache, gsTag, GsDxbc, GsDxbcSize, &gsStageKey);
            }
        }

        if (FsStageKey) {
            fsStageKey = *FsStageKey;
        } else {
            Vc7UmdShaderCacheComputeStageKey(cache, fsTag, FsDxbc, FsDxbcSize, &fsStageKey);
        }

        VC7_FS_COMPILE_KEY cleanKey = *Key;
        cleanKey.Pad0[0] = 0u;
        cleanKey.Pad0[1] = 0u;
        cleanKey.Pad1    = 0u;

        Blake3Hasher hp;
        HasherInit(&hp);
        HasherUpdate(&hp, cache->BuildSalt, sizeof(cache->BuildSalt));
        HasherUpdate(&hp, &pgTag, sizeof(pgTag));
        HasherUpdate(&hp, vsStageKey.Bytes, sizeof(vsStageKey.Bytes));
        HasherUpdate(&hp, gsStageKey.Bytes, sizeof(gsStageKey.Bytes));
        HasherUpdate(&hp, fsStageKey.Bytes, sizeof(fsStageKey.Bytes));
        HasherUpdate(&hp, &cleanKey, sizeof(cleanKey));
        HasherFinalize(&hp, &progKey);
    }

    UINT32 bucket = HashBucket(&progKey);

    /* Tier 1: In-memory SRWLOCK hash lookup */
    AcquireSRWLockShared(&cache->Lock);
    for (VC7_PROG_CACHE_ENTRY *e = cache->ProgBuckets[bucket]; e; e = e->Next) {
        if (!e->IsCompute && HashEqual(&e->Key, &progKey)) {
            ReleaseSRWLockShared(&cache->Lock);
            InterlockedIncrement64((volatile LONG64 *)&cache->Stats.ProgMemHits);
            if (Dev->TraceEnabled) {
                Vc7UmdTraceIncShaderCacheHit(Dev);
            }
            return e;
        }
    }
    ReleaseSRWLockShared(&cache->Lock);

    /* Tier 2: D3DWDDM2_2DDI runtime shader cache lookup (CRC32-protected blob) */
    VC7_COMPILED_GRAPHICS prog;
    memset(&prog, 0, sizeof(prog));
    BOOL fromRuntimeCache = FALSE;
    BOOL fromAdapterCache = FALSE;
    BOOL runtimeCorrupt   = FALSE;

    UINT8 stackBlob[8192];
    UINT8 *cachedBlob  = NULL;
    UINT32 cachedBytes = 0;
    BOOL blobHeapOwned = FALSE;
    if (TryRuntimeCacheGet(Dev, &progKey, stackBlob, (UINT32)sizeof(stackBlob),
                           &cachedBlob, &cachedBytes, &blobHeapOwned)) {
        if (Vc7V3dDeserializeGraphics(cachedBlob, cachedBytes, &prog)) {
            fromRuntimeCache = TRUE;
        } else {
            InterlockedIncrement64((volatile LONG64 *)&cache->Stats.RuntimeCorruptRejects);
            runtimeCorrupt = TRUE;
            memset(&prog, 0, sizeof(prog));
        }
        if (blobHeapOwned) {
            HeapFree(GetProcessHeap(), 0, cachedBlob);
        }
    }

    /* Tier 2.5: Adapter-wide cross-device serialized cache fallback (when runtime cache missed) */
    if (!fromRuntimeCache && !runtimeCorrupt) {
        UINT8 *adBlob = NULL;
        UINT32 adBytes = 0u;
        if (TryAdapterProgCacheGet(Dev->Adapter, &progKey, FALSE, &adBlob, &adBytes)) {
            if (Vc7V3dDeserializeGraphics(adBlob, adBytes, &prog)) {
                fromAdapterCache = TRUE;
            } else {
                memset(&prog, 0, sizeof(prog));
            }
            HeapFree(GetProcessHeap(), 0, adBlob);
        }
    }

    /* Cold miss: L1 DXBC->SPIR-V + Mesa V3D 7.1 compile + serialize to runtime/adapter caches */
    const BOOL traceCompile = (!fromRuntimeCache && !fromAdapterCache && Dev->TraceEnabled) ? TRUE : FALSE;
    const LONGLONG tComp0   = traceCompile ? Vc7UmdTraceQpcNow() : 0LL;
    if (!fromRuntimeCache && !fromAdapterCache) {
        const UINT32 *vsSpirv = (VsSpirv && VsSpirvWords > 0u) ? VsSpirv : NULL;
        UINT32 vsWords        = vsSpirv ? VsSpirvWords : 0u;
        const UINT32 *gsSpirv = (hasGs && GsSpirv && GsSpirvWords > 0u) ? GsSpirv : NULL;
        UINT32 gsWords        = gsSpirv ? GsSpirvWords : 0u;
        const UINT32 *fsSpirv = (FsSpirv && FsSpirvWords > 0u) ? FsSpirv : NULL;
        UINT32 fsWords        = fsSpirv ? FsSpirvWords : 0u;
        VC7_BLAKE3_HASH tmpKey;

        if (!vsSpirv &&
            !GetOrTranslateDxbcInternal(Dev->Adapter, cache, 0x53563756u, &vsStageKey, VsDxbc, VsDxbcSize,
                                        &tmpKey, &vsSpirv, &vsWords, ErrBuf, ErrBufSize)) {
            return NULL;
        }
        if (hasGs && !gsSpirv) {
            if (!GetOrTranslateDxbcInternal(Dev->Adapter, cache, 0x47533756u, &gsStageKey, GsDxbc, GsDxbcSize,
                                            &tmpKey, &gsSpirv, &gsWords, ErrBuf, ErrBufSize)) {
                return NULL;
            }
        }
        if (!fsSpirv &&
            !GetOrTranslateDxbcInternal(Dev->Adapter, cache, 0x53463756u, &fsStageKey, FsDxbc, FsDxbcSize,
                                        &tmpKey, &fsSpirv, &fsWords, ErrBuf, ErrBufSize)) {
            return NULL;
        }

        PVC7_V3D_COMPILER comp = Vc7UmdAdapterGetCompiler(Dev->Adapter);
        if (!comp) {
            SetErr(ErrBuf, ErrBufSize, "Failed to obtain V3D 7.1 compiler");
            return NULL;
        }

        AcquireSRWLockExclusive(&Dev->Adapter->CompilerLock);
        bool ok = Vc7V3dCompileGraphicsSpirvEx(
            comp,
            vsSpirv, vsWords, "main",
            gsSpirv, gsWords, hasGs ? "main" : NULL,
            fsSpirv, fsWords, "main",
            Key,
            &prog,
            ErrBuf, ErrBufSize);
        ReleaseSRWLockExclusive(&Dev->Adapter->CompilerLock);
        if (!ok) {
            return NULL;
        }

        uint8_t *serBlob = NULL;
        uint32_t serBytes = 0;
        if (Vc7V3dSerializeGraphics(&prog, &serBlob, &serBytes)) {
            TryRuntimeCacheStore(Dev, &progKey, serBlob, serBytes);
            TryAdapterProgCacheStore(Dev->Adapter, &progKey, FALSE, serBlob, serBytes);
            Vc7V3dFreeBuffer(serBlob);
        }
    }

    VC7_PROG_CACHE_ENTRY *newEntry = (VC7_PROG_CACHE_ENTRY *)HeapAlloc(
        GetProcessHeap(), HEAP_ZERO_MEMORY, sizeof(VC7_PROG_CACHE_ENTRY));
    if (!newEntry) {
        Vc7V3dFreeGraphics(&prog);
        SetErr(ErrBuf, ErrBufSize, "Out of memory allocating graphics cache entry");
        return NULL;
    }

    newEntry->Key       = progKey;
    newEntry->IsCompute = FALSE;
    newEntry->Graphics  = prog;

    AcquireSRWLockExclusive(&cache->Lock);
    for (VC7_PROG_CACHE_ENTRY *e = cache->ProgBuckets[bucket]; e; e = e->Next) {
        if (!e->IsCompute && HashEqual(&e->Key, &progKey)) {
            ReleaseSRWLockExclusive(&cache->Lock);
            Vc7V3dFreeGraphics(&newEntry->Graphics);
            HeapFree(GetProcessHeap(), 0, newEntry);
            InterlockedIncrement64((volatile LONG64 *)&cache->Stats.ProgMemHits);
            if (Dev->TraceEnabled) {
                Vc7UmdTraceIncShaderCacheHit(Dev);
            }
            return e;
        }
    }
    if (!UploadGraphicsProgramToSlab(Dev, newEntry)) {
        ReleaseSRWLockExclusive(&cache->Lock);
        Vc7V3dFreeGraphics(&newEntry->Graphics);
        HeapFree(GetProcessHeap(), 0, newEntry);
        SetErr(ErrBuf, ErrBufSize, "Failed to upload graphics QPU code to ShaderSlab");
        return NULL;
    }
    newEntry->Next = cache->ProgBuckets[bucket];
    cache->ProgBuckets[bucket] = newEntry;
    ReleaseSRWLockExclusive(&cache->Lock);

    if (fromRuntimeCache) {
        InterlockedIncrement64((volatile LONG64 *)&cache->Stats.ProgRuntimeHits);
        if (Dev->TraceEnabled) {
            Vc7UmdTraceIncShaderCacheHit(Dev);
        }
    } else if (fromAdapterCache) {
        InterlockedIncrement64((volatile LONG64 *)&cache->Stats.AdapterHits);
        if (Dev->TraceEnabled) {
            Vc7UmdTraceIncShaderCacheHit(Dev);
        }
    } else {
        InterlockedIncrement64((volatile LONG64 *)&cache->Stats.ProgMisses);
        if (traceCompile) {
            Vc7UmdTraceIncShaderCacheMiss(Dev);
            Vc7UmdTraceAddShaderCompileTicks(Dev, Vc7UmdTraceQpcNow() - tComp0, TRUE);
        }
    }
    return newEntry;
}

extern "C" const VC7_PROG_CACHE_ENTRY *Vc7UmdShaderCacheGetOrCompileGraphicsEx(
    VC7_UMD_DEVICE *Dev,
    const VOID *VsDxbc,
    UINT32 VsDxbcSize,
    const VOID *GsDxbc,
    UINT32 GsDxbcSize,
    const VOID *FsDxbc,
    UINT32 FsDxbcSize,
    const VC7_FS_COMPILE_KEY *Key,
    char *ErrBuf,
    SIZE_T ErrBufSize)
{
    return Vc7UmdShaderCacheGetOrCompileGraphicsPrehashed(
        Dev,
        NULL, VsDxbc, VsDxbcSize, NULL, 0u,
        NULL, GsDxbc, GsDxbcSize, NULL, 0u,
        NULL, FsDxbc, FsDxbcSize, NULL, 0u,
        Key, ErrBuf, ErrBufSize);
}

extern "C" const VC7_PROG_CACHE_ENTRY *Vc7UmdShaderCacheGetOrCompileGraphics(
    VC7_UMD_DEVICE *Dev,
    const VOID *VsDxbc,
    UINT32 VsDxbcSize,
    const VOID *FsDxbc,
    UINT32 FsDxbcSize,
    const VC7_FS_COMPILE_KEY *Key,
    char *ErrBuf,
    SIZE_T ErrBufSize)
{
    return Vc7UmdShaderCacheGetOrCompileGraphicsEx(
        Dev, VsDxbc, VsDxbcSize, NULL, 0u, FsDxbc, FsDxbcSize, Key, ErrBuf, ErrBufSize);
}

extern "C" const VC7_PROG_CACHE_ENTRY *Vc7UmdShaderCacheGetOrCompileComputeEx(
    VC7_UMD_DEVICE *Dev,
    const VC7_BLAKE3_HASH *CsStageKey,
    const VOID *CsDxbc,
    UINT32 CsDxbcSize,
    const UINT32 *CsSpirv,
    UINT32 CsSpirvWords,
    const VC7_CS_COMPILE_KEY *Key,
    char *ErrBuf,
    SIZE_T ErrBufSize)
{
    if (!Dev || !Dev->Adapter || !CsDxbc || CsDxbcSize == 0) {
        SetErr(ErrBuf, ErrBufSize, "Invalid argument to GetOrCompileComputeEx");
        return NULL;
    }

    VC7_SHADER_CACHE *cache = &Dev->ShaderCache;
    VC7_BLAKE3_HASH csStageKey, progKey;
    {
        UINT32 csTag = 0x53433756u; /* 'V7CS' */
        UINT32 pgTag = 0x50433756u; /* 'V7CP' */

        if (CsStageKey) {
            csStageKey = *CsStageKey;
        } else {
            Vc7UmdShaderCacheComputeStageKey(cache, csTag, CsDxbc, CsDxbcSize, &csStageKey);
        }

        Blake3Hasher hp;
        HasherInit(&hp);
        HasherUpdate(&hp, cache->BuildSalt, sizeof(cache->BuildSalt));
        HasherUpdate(&hp, &pgTag, sizeof(pgTag));
        HasherUpdate(&hp, csStageKey.Bytes, sizeof(csStageKey.Bytes));
        if (Key != NULL) {
            HasherUpdate(&hp, Key->ImageFormats, sizeof(Key->ImageFormats));
        }
        HasherFinalize(&hp, &progKey);
    }

    UINT32 bucket = HashBucket(&progKey);

    /* Tier 1: In-memory lookup */
    AcquireSRWLockShared(&cache->Lock);
    for (VC7_PROG_CACHE_ENTRY *e = cache->ProgBuckets[bucket]; e; e = e->Next) {
        if (e->IsCompute && HashEqual(&e->Key, &progKey)) {
            ReleaseSRWLockShared(&cache->Lock);
            InterlockedIncrement64((volatile LONG64 *)&cache->Stats.ProgMemHits);
            if (Dev->TraceEnabled) {
                Vc7UmdTraceIncShaderCacheHit(Dev);
            }
            return e;
        }
    }
    ReleaseSRWLockShared(&cache->Lock);

    /* Tier 2: D3DWDDM2_2DDI runtime cache lookup */
    VC7_COMPILED_COMPUTE prog;
    memset(&prog, 0, sizeof(prog));
    BOOL fromRuntimeCache = FALSE;
    BOOL fromAdapterCache = FALSE;
    BOOL runtimeCorrupt   = FALSE;

    UINT8 stackBlob[8192];
    UINT8 *cachedBlob  = NULL;
    UINT32 cachedBytes = 0;
    BOOL blobHeapOwned = FALSE;
    if (TryRuntimeCacheGet(Dev, &progKey, stackBlob, (UINT32)sizeof(stackBlob),
                           &cachedBlob, &cachedBytes, &blobHeapOwned)) {
        if (Vc7V3dDeserializeCompute(cachedBlob, cachedBytes, &prog)) {
            fromRuntimeCache = TRUE;
        } else {
            InterlockedIncrement64((volatile LONG64 *)&cache->Stats.RuntimeCorruptRejects);
            runtimeCorrupt = TRUE;
            memset(&prog, 0, sizeof(prog));
        }
        if (blobHeapOwned) {
            HeapFree(GetProcessHeap(), 0, cachedBlob);
        }
    }

    if (!fromRuntimeCache && !runtimeCorrupt) {
        UINT8 *adBlob = NULL;
        UINT32 adBytes = 0u;
        if (TryAdapterProgCacheGet(Dev->Adapter, &progKey, TRUE, &adBlob, &adBytes)) {
            if (Vc7V3dDeserializeCompute(adBlob, adBytes, &prog)) {
                fromAdapterCache = TRUE;
            } else {
                memset(&prog, 0, sizeof(prog));
            }
            HeapFree(GetProcessHeap(), 0, adBlob);
        }
    }

    const BOOL traceCompile = (!fromRuntimeCache && !fromAdapterCache && Dev->TraceEnabled) ? TRUE : FALSE;
    const LONGLONG tComp0   = traceCompile ? Vc7UmdTraceQpcNow() : 0LL;
    if (!fromRuntimeCache && !fromAdapterCache) {
        const UINT32 *csSpirv = (CsSpirv && CsSpirvWords > 0u) ? CsSpirv : NULL;
        UINT32 csWords        = csSpirv ? CsSpirvWords : 0u;
        VC7_BLAKE3_HASH tmpKey;
        if (!csSpirv &&
            !GetOrTranslateDxbcInternal(Dev->Adapter, cache, 0x53433756u, &csStageKey, CsDxbc, CsDxbcSize,
                                        &tmpKey, &csSpirv, &csWords, ErrBuf, ErrBufSize)) {
            return NULL;
        }

        PVC7_V3D_COMPILER comp = Vc7UmdAdapterGetCompiler(Dev->Adapter);
        if (!comp) {
            SetErr(ErrBuf, ErrBufSize, "Failed to obtain V3D 7.1 compiler");
            return NULL;
        }

        AcquireSRWLockExclusive(&Dev->Adapter->CompilerLock);
        bool ok = Vc7V3dCompileComputeSpirvEx(comp, csSpirv, csWords, "main", Key,
                                              &prog, ErrBuf, ErrBufSize);
        ReleaseSRWLockExclusive(&Dev->Adapter->CompilerLock);
        if (!ok) {
            return NULL;
        }

        uint8_t *serBlob = NULL;
        uint32_t serBytes = 0;
        if (Vc7V3dSerializeCompute(&prog, &serBlob, &serBytes)) {
            TryRuntimeCacheStore(Dev, &progKey, serBlob, serBytes);
            TryAdapterProgCacheStore(Dev->Adapter, &progKey, TRUE, serBlob, serBytes);
            Vc7V3dFreeBuffer(serBlob);
        }
    }

    VC7_PROG_CACHE_ENTRY *newEntry = (VC7_PROG_CACHE_ENTRY *)HeapAlloc(
        GetProcessHeap(), HEAP_ZERO_MEMORY, sizeof(VC7_PROG_CACHE_ENTRY));
    if (!newEntry) {
        Vc7V3dFreeCompute(&prog);
        SetErr(ErrBuf, ErrBufSize, "Out of memory allocating compute cache entry");
        return NULL;
    }

    newEntry->Key       = progKey;
    newEntry->IsCompute = TRUE;
    newEntry->Compute   = prog;

    AcquireSRWLockExclusive(&cache->Lock);
    for (VC7_PROG_CACHE_ENTRY *e = cache->ProgBuckets[bucket]; e; e = e->Next) {
        if (e->IsCompute && HashEqual(&e->Key, &progKey)) {
            ReleaseSRWLockExclusive(&cache->Lock);
            Vc7V3dFreeCompute(&newEntry->Compute);
            HeapFree(GetProcessHeap(), 0, newEntry);
            InterlockedIncrement64((volatile LONG64 *)&cache->Stats.ProgMemHits);
            if (Dev->TraceEnabled) {
                Vc7UmdTraceIncShaderCacheHit(Dev);
            }
            return e;
        }
    }
    if (!UploadComputeProgramToSlab(Dev, newEntry)) {
        ReleaseSRWLockExclusive(&cache->Lock);
        Vc7V3dFreeCompute(&newEntry->Compute);
        HeapFree(GetProcessHeap(), 0, newEntry);
        SetErr(ErrBuf, ErrBufSize, "Failed to upload compute QPU code to ShaderSlab");
        return NULL;
    }
    newEntry->Next = cache->ProgBuckets[bucket];
    cache->ProgBuckets[bucket] = newEntry;
    ReleaseSRWLockExclusive(&cache->Lock);

    if (fromRuntimeCache) {
        InterlockedIncrement64((volatile LONG64 *)&cache->Stats.ProgRuntimeHits);
        if (Dev->TraceEnabled) {
            Vc7UmdTraceIncShaderCacheHit(Dev);
        }
    } else if (fromAdapterCache) {
        InterlockedIncrement64((volatile LONG64 *)&cache->Stats.AdapterHits);
        if (Dev->TraceEnabled) {
            Vc7UmdTraceIncShaderCacheHit(Dev);
        }
    } else {
        InterlockedIncrement64((volatile LONG64 *)&cache->Stats.ProgMisses);
        if (traceCompile) {
            Vc7UmdTraceIncShaderCacheMiss(Dev);
            Vc7UmdTraceAddShaderCompileTicks(Dev, Vc7UmdTraceQpcNow() - tComp0, TRUE);
        }
    }
    return newEntry;
}

extern "C" const VC7_PROG_CACHE_ENTRY *Vc7UmdShaderCacheGetOrCompileCompute(
    VC7_UMD_DEVICE *Dev,
    const VOID *CsDxbc,
    UINT32 CsDxbcSize,
    char *ErrBuf,
    SIZE_T ErrBufSize)
{
    return Vc7UmdShaderCacheGetOrCompileComputeEx(
        Dev, NULL, CsDxbc, CsDxbcSize, NULL, 0u, NULL, ErrBuf, ErrBufSize);
}

/* =========================================================================
 * WDDM 2.2 ShaderCache Session DDI Entry Points
 * ========================================================================= */

extern "C" SIZE_T APIENTRY Vc7CalcPrivateShaderCacheSessionSize(D3D10DDI_HDEVICE hDevice)
{
    (void)hDevice;
    return sizeof(VC7_SHADER_CACHE_SESSION);
}

extern "C" VOID APIENTRY Vc7CreateShaderCacheSession(
    D3D10DDI_HDEVICE hDevice,
    D3DWDDM2_2DDI_HCACHESESSION hCacheSession,
    D3DWDDM2_2DDI_HRTCACHESESSION hRtCacheSession)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_SHADER_CACHE_SESSION *sess = (VC7_SHADER_CACHE_SESSION *)hCacheSession.pDrvPrivate;
    if (!sess) {
        return;
    }

    memset(sess, 0, sizeof(*sess));
    sess->hRtSession = hRtCacheSession;
    sess->Active     = (hRtCacheSession.handle != NULL) ? TRUE : FALSE;

    if (dev && dev->Magic == VC7_UMD_DEVICE_MAGIC &&
        dev->HasWddm22UMCallbacks &&
        dev->UMCallbacks.pfnShaderCacheAddRefCb && sess->Active) {
        dev->UMCallbacks.pfnShaderCacheAddRefCb(sess->hRtSession);
    }
}

extern "C" VOID APIENTRY Vc7DestroyShaderCacheSession(
    D3D10DDI_HDEVICE hDevice,
    D3DWDDM2_2DDI_HCACHESESSION hCacheSession)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    VC7_SHADER_CACHE_SESSION *sess = (VC7_SHADER_CACHE_SESSION *)hCacheSession.pDrvPrivate;
    if (!sess) {
        return;
    }

    if (dev && dev->Magic == VC7_UMD_DEVICE_MAGIC) {
        if (dev->ActiveCacheSession == sess) {
            dev->ActiveCacheSession = NULL;
        }
        if (dev->HasWddm22UMCallbacks &&
            dev->UMCallbacks.pfnShaderCacheReleaseCb && sess->Active) {
            dev->UMCallbacks.pfnShaderCacheReleaseCb(sess->hRtSession);
        }
    }
    sess->Active            = FALSE;
    sess->hRtSession.handle = NULL;
}

extern "C" VOID APIENTRY Vc7SetShaderCacheSession(
    D3D10DDI_HDEVICE hDevice,
    D3DWDDM2_2DDI_HCACHESESSION hCacheSession)
{
    VC7_UMD_DEVICE *dev = (VC7_UMD_DEVICE *)hDevice.pDrvPrivate;
    if (!dev || dev->Magic != VC7_UMD_DEVICE_MAGIC) {
        return;
    }
    dev->ActiveCacheSession = (VC7_SHADER_CACHE_SESSION *)hCacheSession.pDrvPrivate;
}
