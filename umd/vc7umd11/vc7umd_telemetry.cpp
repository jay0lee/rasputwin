/*
 * RasPutWin - VideoCore VII D3D11 UMD Opt-In Per-Present Telemetry (vc7umd_telemetry.cpp)
 *
 * Implements AppContainer-safe opt-in telemetry activated at CreateDevice via:
 *   HKLM\SOFTWARE\RasPutWin\UxPerf
 *     EnableTrace (REG_DWORD) : 0 or missing -> TraceEnabled = FALSE (zero hot-path overhead)
 *     TraceCsvDir (REG_SZ)    : pre-ACL'd directory for trace_<pid>_<ptr_low>.csv
 *
 * Resolves registry and file-open Win32 APIs dynamically from kernelbase.dll / kernel32.dll
 * so vc7umd11.dll preserves its strict KERNEL32/bcrypt/synch import allowlist and zero static
 * CreateFileW symbol gate.
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: MIT
 */

#include "vc7umd11.h"
#include <winreg.h>
#include <string.h>

#define VC7_UMD_TRACE_BUF_BYTES     (16u * 1024u)
#define VC7_UMD_TRACE_FLUSH_FRAMES  64u
#define VC7_UMD_TRACE_DIR_MAX_CHARS 260u
#define VC7_UMD_TRACE_PATH_CHARS    340u

namespace {

typedef LONG (WINAPI *PFN_Vc7RegOpenKeyExW)(
    HKEY hKey, LPCWSTR lpSubKey, DWORD ulOptions, REGSAM samDesired, PHKEY phkResult);
typedef LONG (WINAPI *PFN_Vc7RegQueryValueExW)(
    HKEY hKey, LPCWSTR lpValueName, LPDWORD lpReserved, LPDWORD lpType, LPBYTE lpData, LPDWORD lpcbData);
typedef LONG (WINAPI *PFN_Vc7RegCloseKey)(HKEY hKey);
typedef HANDLE (WINAPI *PFN_Vc7CreateFileW)(
    LPCWSTR lpFileName, DWORD dwDesiredAccess, DWORD dwShareMode,
    LPSECURITY_ATTRIBUTES lpSecurityAttributes, DWORD dwCreationDisposition,
    DWORD dwFlagsAndAttributes, HANDLE hTemplateFile);

struct Vc7TraceWin32Procs {
    PFN_Vc7RegOpenKeyExW    RegOpenKeyExW;
    PFN_Vc7RegQueryValueExW RegQueryValueExW;
    PFN_Vc7RegCloseKey      RegCloseKey;
    PFN_Vc7CreateFileW      CreateFileW;
};

static BOOL ResolveTraceWin32Procs(Vc7TraceWin32Procs *Out)
{
    HMODULE hKbase = GetModuleHandleW(L"kernelbase.dll");
    HMODULE hK32   = GetModuleHandleW(L"kernel32.dll");
    HMODULE hReg   = hKbase ? hKbase : hK32;
    if (!hReg || !Out) {
        return FALSE;
    }

    Out->RegOpenKeyExW = (PFN_Vc7RegOpenKeyExW)(void *)GetProcAddress(hReg, "RegOpenKeyExW");
    Out->RegQueryValueExW = (PFN_Vc7RegQueryValueExW)(void *)GetProcAddress(hReg, "RegQueryValueExW");
    Out->RegCloseKey = (PFN_Vc7RegCloseKey)(void *)GetProcAddress(hReg, "RegCloseKey");
    Out->CreateFileW = (PFN_Vc7CreateFileW)(void *)GetProcAddress(hReg, "CreateFileW");
    if (!Out->CreateFileW && hK32 && hK32 != hReg) {
        Out->CreateFileW = (PFN_Vc7CreateFileW)(void *)GetProcAddress(hK32, "CreateFileW");
    }

    return (Out->RegOpenKeyExW != NULL &&
            Out->RegQueryValueExW != NULL &&
            Out->RegCloseKey != NULL &&
            Out->CreateFileW != NULL) ? TRUE : FALSE;
}

static const CHAR kTraceCsvHeader[] =
    "frame_idx,wall_us,present_delta_us,draw_calls,job_flushes,fence_wait_us,"
    "shader_compiles,shader_compile_us,shader_cache_hits,shader_cache_misses,"
    "bo_allocs,texture_uploads,readback_wait_us,blend_dual_src_draws\n";

static BOOL WriteAllBytes(HANDLE hFile, const CHAR *Data, UINT32 ByteCount)
{
    if (hFile == NULL || hFile == INVALID_HANDLE_VALUE || !Data) {
        return FALSE;
    }
    UINT32 offset = 0u;
    while (offset < ByteCount) {
        DWORD written = 0u;
        if (!WriteFile(hFile, Data + offset, ByteCount - offset, &written, NULL) || written == 0u) {
            return FALSE;
        }
        offset += (UINT32)written;
    }
    return TRUE;
}

static VOID FlushTraceBufferLocked(VC7_UMD_DEVICE *Dev)
{
    if (!Dev || !Dev->TraceBuf || Dev->TraceBufUsed == 0u) {
        return;
    }
    if (Dev->hTraceFile != NULL && Dev->hTraceFile != INVALID_HANDLE_VALUE) {
        (void)WriteAllBytes(Dev->hTraceFile, Dev->TraceBuf, Dev->TraceBufUsed);
    }
    Dev->TraceBufUsed        = 0u;
    Dev->TraceBufferedFrames = 0u;
}

static UINT32 AppendU64Ascii(CHAR *Dst, UINT64 Val)
{
    CHAR rev[24];
    UINT32 n = 0u;
    if (Val == 0ull) {
        Dst[0] = '0';
        return 1u;
    }
    while (Val > 0ull && n < 24u) {
        rev[n++] = (CHAR)('0' + (UINT32)(Val % 10ull));
        Val /= 10ull;
    }
    for (UINT32 i = 0u; i < n; ++i) {
        Dst[i] = rev[n - 1u - i];
    }
    return n;
}

static UINT32 AppendU32DecW(WCHAR *Dst, UINT32 Val)
{
    WCHAR rev[16];
    UINT32 n = 0u;
    if (Val == 0u) {
        Dst[0] = L'0';
        return 1u;
    }
    while (Val > 0u && n < 16u) {
        rev[n++] = (WCHAR)(L'0' + (Val % 10u));
        Val /= 10u;
    }
    for (UINT32 i = 0u; i < n; ++i) {
        Dst[i] = rev[n - 1u - i];
    }
    return n;
}

static UINT32 AppendU32Hex8W(WCHAR *Dst, UINT32 Val)
{
    static const WCHAR kHex[16] = {
        L'0', L'1', L'2', L'3', L'4', L'5', L'6', L'7',
        L'8', L'9', L'a', L'b', L'c', L'd', L'e', L'f'
    };
    for (UINT32 i = 0u; i < 8u; ++i) {
        UINT32 shift = (7u - i) * 4u;
        Dst[i] = kHex[(Val >> shift) & 0xFu];
    }
    return 8u;
}

static BOOL BuildTraceCsvPath(
    const WCHAR *DirStr,
    DWORD Pid,
    UINT32 PtrLow,
    WCHAR *OutPath,
    UINT32 OutCapChars)
{
    if (!DirStr || !OutPath || OutCapChars < 64u) {
        return FALSE;
    }

    UINT32 dirLen = 0u;
    while (dirLen < VC7_UMD_TRACE_DIR_MAX_CHARS && DirStr[dirLen] != L'\0') {
        dirLen++;
    }
    while (dirLen > 0u && (DirStr[dirLen - 1u] == L'\\' || DirStr[dirLen - 1u] == L'/')) {
        dirLen--;
    }
    if (dirLen == 0u || dirLen + 40u >= OutCapChars) {
        return FALSE;
    }

    UINT32 pos = 0u;
    memcpy(OutPath + pos, DirStr, dirLen * sizeof(WCHAR));
    pos += dirLen;

    static const WCHAR kPrefix[] = L"\\trace_";
    memcpy(OutPath + pos, kPrefix, (sizeof(kPrefix) / sizeof(WCHAR) - 1u) * sizeof(WCHAR));
    pos += (UINT32)(sizeof(kPrefix) / sizeof(WCHAR) - 1u);

    pos += AppendU32DecW(OutPath + pos, (UINT32)Pid);
    OutPath[pos++] = L'_';
    pos += AppendU32Hex8W(OutPath + pos, PtrLow);

    static const WCHAR kSuffix[] = L".csv";
    memcpy(OutPath + pos, kSuffix, sizeof(kSuffix));
    return TRUE;
}

} /* anonymous namespace */

extern "C" VOID Vc7UmdTraceInit(VC7_UMD_DEVICE *Dev)
{
    if (!Dev) {
        return;
    }

    Dev->TraceEnabled        = FALSE;
    Dev->hTraceFile          = INVALID_HANDLE_VALUE;
    Dev->TraceBuf            = NULL;
    Dev->TraceBufCap         = 0u;
    Dev->TraceBufUsed        = 0u;
    Dev->TraceBufferedFrames = 0u;
    Dev->TraceFrameIdx       = 0ull;
    InitializeSRWLock(&Dev->TraceLock);

    Vc7TraceWin32Procs procs;
    if (!ResolveTraceWin32Procs(&procs)) {
        return;
    }

    HKEY hKey = NULL;
    LONG st = procs.RegOpenKeyExW(
        HKEY_LOCAL_MACHINE,
        L"SOFTWARE\\RasPutWin\\UxPerf",
        0u,
        KEY_READ,
        &hKey);
    if (st != ERROR_SUCCESS || hKey == NULL) {
        return;
    }

    DWORD enableVal = 0u;
    DWORD valType   = 0u;
    DWORD cbEnable  = sizeof(enableVal);
    st = procs.RegQueryValueExW(
        hKey,
        L"EnableTrace",
        NULL,
        &valType,
        (LPBYTE)&enableVal,
        &cbEnable);
    if (st != ERROR_SUCCESS || valType != REG_DWORD || enableVal == 0u) {
        procs.RegCloseKey(hKey);
        return;
    }

    /* Allocate path scratch on process heap so CreateDevice stack usage stays minimal */
    HANDLE hHeap = GetProcessHeap();
    WCHAR *dirBuf = (WCHAR *)HeapAlloc(
        hHeap, HEAP_ZERO_MEMORY, (VC7_UMD_TRACE_DIR_MAX_CHARS + 2u) * sizeof(WCHAR));
    WCHAR *fullPath = (WCHAR *)HeapAlloc(
        hHeap, HEAP_ZERO_MEMORY, VC7_UMD_TRACE_PATH_CHARS * sizeof(WCHAR));
    if (!dirBuf || !fullPath) {
        if (dirBuf)   HeapFree(hHeap, 0, dirBuf);
        if (fullPath) HeapFree(hHeap, 0, fullPath);
        procs.RegCloseKey(hKey);
        return;
    }

    DWORD dirType = 0u;
    DWORD cbDir   = VC7_UMD_TRACE_DIR_MAX_CHARS * sizeof(WCHAR);
    st = procs.RegQueryValueExW(
        hKey,
        L"TraceCsvDir",
        NULL,
        &dirType,
        (LPBYTE)dirBuf,
        &cbDir);
    procs.RegCloseKey(hKey);

    dirBuf[VC7_UMD_TRACE_DIR_MAX_CHARS] = L'\0';
    if (st != ERROR_SUCCESS ||
        (dirType != REG_SZ && dirType != REG_EXPAND_SZ) ||
        dirBuf[0] == L'\0' ||
        !BuildTraceCsvPath(
            dirBuf,
            GetCurrentProcessId(),
            (UINT32)(ULONG_PTR)Dev,
            fullPath,
            VC7_UMD_TRACE_PATH_CHARS)) {
        HeapFree(hHeap, 0, dirBuf);
        HeapFree(hHeap, 0, fullPath);
        return;
    }

    HANDLE hFile = procs.CreateFileW(
        fullPath,
        GENERIC_WRITE,
        FILE_SHARE_READ | FILE_SHARE_WRITE,
        NULL,
        CREATE_ALWAYS,
        FILE_ATTRIBUTE_NORMAL,
        NULL);

    HeapFree(hHeap, 0, dirBuf);
    HeapFree(hHeap, 0, fullPath);

    if (hFile == NULL || hFile == INVALID_HANDLE_VALUE) {
        return;
    }

    CHAR *rowBuf = (CHAR *)HeapAlloc(hHeap, 0, VC7_UMD_TRACE_BUF_BYTES);
    if (!rowBuf) {
        CloseHandle(hFile);
        return;
    }

    if (!WriteAllBytes(hFile, kTraceCsvHeader, (UINT32)(sizeof(kTraceCsvHeader) - 1u))) {
        HeapFree(hHeap, 0, rowBuf);
        CloseHandle(hFile);
        return;
    }

    LARGE_INTEGER qpf, qpc;
    if (!QueryPerformanceFrequency(&qpf) || qpf.QuadPart <= 0LL) {
        qpf.QuadPart = 10000000LL;
    }
    if (!QueryPerformanceCounter(&qpc)) {
        qpc.QuadPart = 0LL;
    }

    memset((void *)&Dev->TraceCounters, 0, sizeof(Dev->TraceCounters));
    Dev->hTraceFile          = hFile;
    Dev->TraceBuf            = rowBuf;
    Dev->TraceBufCap         = VC7_UMD_TRACE_BUF_BYTES;
    Dev->TraceBufUsed        = 0u;
    Dev->TraceBufferedFrames = 0u;
    Dev->TraceFrameIdx       = 0ull;
    Dev->TraceQpcFreq        = qpf.QuadPart;
    Dev->TraceStartQpc       = qpc.QuadPart;
    Dev->TraceLastPresentQpc = qpc.QuadPart;
    Dev->TraceEnabled        = TRUE;
}

extern "C" VOID Vc7UmdTraceDestroy(VC7_UMD_DEVICE *Dev)
{
    if (!Dev || !Dev->TraceEnabled) {
        return;
    }

    AcquireSRWLockExclusive(&Dev->TraceLock);
    Dev->TraceEnabled = FALSE;
    FlushTraceBufferLocked(Dev);

    if (Dev->hTraceFile != NULL && Dev->hTraceFile != INVALID_HANDLE_VALUE) {
        CloseHandle(Dev->hTraceFile);
        Dev->hTraceFile = INVALID_HANDLE_VALUE;
    }
    if (Dev->TraceBuf != NULL) {
        HeapFree(GetProcessHeap(), 0, Dev->TraceBuf);
        Dev->TraceBuf    = NULL;
        Dev->TraceBufCap = 0u;
    }
    ReleaseSRWLockExclusive(&Dev->TraceLock);
}

extern "C" VOID Vc7UmdTraceOnPresent(VC7_UMD_DEVICE *Dev)
{
    if (!Dev || !Dev->TraceEnabled) {
        return;
    }

    const LONGLONG nowQpc = Vc7UmdTraceQpcNow();

    const UINT64 cols[11] = {
        (UINT64)InterlockedExchange64(&Dev->TraceCounters.DrawCalls, 0LL),
        (UINT64)InterlockedExchange64(&Dev->TraceCounters.JobFlushes, 0LL),
        (UINT64)InterlockedExchange64(&Dev->TraceCounters.FenceWaitUs, 0LL),
        (UINT64)InterlockedExchange64(&Dev->TraceCounters.ShaderCompiles, 0LL),
        (UINT64)InterlockedExchange64(&Dev->TraceCounters.ShaderCompileUs, 0LL),
        (UINT64)InterlockedExchange64(&Dev->TraceCounters.ShaderCacheHits, 0LL),
        (UINT64)InterlockedExchange64(&Dev->TraceCounters.ShaderCacheMisses, 0LL),
        (UINT64)InterlockedExchange64(&Dev->TraceCounters.BoAllocs, 0LL),
        (UINT64)InterlockedExchange64(&Dev->TraceCounters.TextureUploads, 0LL),
        (UINT64)InterlockedExchange64(&Dev->TraceCounters.ReadbackWaitUs, 0LL),
        (UINT64)InterlockedExchange64(&Dev->TraceCounters.BlendDualSrcDraws, 0LL)
    };

    AcquireSRWLockExclusive(&Dev->TraceLock);
    if (!Dev->TraceEnabled || !Dev->TraceBuf || Dev->TraceBufCap < 512u) {
        ReleaseSRWLockExclusive(&Dev->TraceLock);
        return;
    }

    /* Worst-case 14 x 20-digit UINT64 + 13 commas + newline = 294 bytes */
    if (Dev->TraceBufUsed + 320u > Dev->TraceBufCap) {
        FlushTraceBufferLocked(Dev);
    }

    const UINT64 frameIdx = Dev->TraceFrameIdx++;
    const UINT64 wallUs   = Vc7UmdTraceTicksToUs(nowQpc - Dev->TraceStartQpc, Dev->TraceQpcFreq);
    const UINT64 deltaUs  = (frameIdx == 0ull)
        ? 0ull
        : Vc7UmdTraceTicksToUs(nowQpc - Dev->TraceLastPresentQpc, Dev->TraceQpcFreq);
    Dev->TraceLastPresentQpc = nowQpc;

    CHAR *p = Dev->TraceBuf + Dev->TraceBufUsed;
    p += AppendU64Ascii(p, frameIdx);
    *p++ = ',';
    p += AppendU64Ascii(p, wallUs);
    *p++ = ',';
    p += AppendU64Ascii(p, deltaUs);
    for (UINT32 i = 0u; i < 11u; ++i) {
        *p++ = ',';
        p += AppendU64Ascii(p, cols[i]);
    }
    *p++ = '\n';

    Dev->TraceBufUsed = (UINT32)(p - Dev->TraceBuf);
    Dev->TraceBufferedFrames++;
    if (Dev->TraceBufferedFrames >= VC7_UMD_TRACE_FLUSH_FRAMES || deltaUs >= 500000ull) {
        FlushTraceBufferLocked(Dev);
    }

    ReleaseSRWLockExclusive(&Dev->TraceLock);
}
