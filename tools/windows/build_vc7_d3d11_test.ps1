param(
    [string]$RepoRoot = "",
    [string]$DepsRoot = ""
)
$ErrorActionPreference = "Stop"

if (-not $RepoRoot) {
    $RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
}
if (-not $DepsRoot) {
    if ($env:RASPUTWIN_DEPS) { $DepsRoot = $env:RASPUTWIN_DEPS }
    elseif (Test-Path "C:\RasPutWin_deps") { $DepsRoot = "C:\RasPutWin_deps" }
    else { $DepsRoot = Join-Path (Split-Path $RepoRoot -Parent) "RasPutWin_deps" }
}

. (Join-Path $PSScriptRoot "Resolve-BuildToolchain.ps1")
$tc       = Resolve-RasPutWinToolchain -RequireWdk
$msvcRoot = $tc.MsvcRoot
$clExe    = $tc.ClExe
$linkExe  = $tc.LinkExe
$dumpbin  = $tc.DumpBin
$kitInc   = $tc.KitInc
$kitLib   = $tc.KitLib
$fxcExe   = $tc.FxcExe

$outDir   = Join-Path $RepoRoot "tools\windows\out\arm64"
$vc7Lib   = Join-Path $RepoRoot "umd\vc7v3d\out\arm64\vc7v3d.lib"
New-Item -ItemType Directory -Force -Path $outDir | Out-Null

# =============================================================================
# 1. Compile embedded HLSL smoke shaders via WDK fxc.exe
# =============================================================================
Write-Host "=== [1/3] Compiling M2.3 D3D11 smoke shaders via fxc.exe ===" -ForegroundColor Cyan

$gfxHlsl = @"
struct VSIn {
    float2 pos : POSITION;
    float4 col : COLOR0;
};
struct VSOut {
    float4 pos : SV_Position;
    float4 col : COLOR0;
};
VSOut VSMain(VSIn i) {
    VSOut o;
    o.pos = float4(i.pos.x, i.pos.y, 0.5, 1.0);
    o.col = i.col;
    return o;
}
float4 PSMain(VSOut i) : SV_Target {
    return i.col;
}
"@

$csHlsl = @"
RWByteAddressBuffer gOut : register(u0);
RWByteAddressBuffer gOut1 : register(u1);
RWByteAddressBuffer gOut2 : register(u2);
RWByteAddressBuffer gOut3 : register(u3);
[numthreads(8, 1, 1)]
void CSMain(uint3 gid : SV_GroupID, uint3 gtid : SV_GroupThreadID) {
    uint idx = gid.x * 8u + gtid.x;
    gOut.Store(idx * 4u, idx ^ 0xA5A55A5Au);
}
[numthreads(8, 2, 1)]
void CSDispatchTid(uint3 tid : SV_DispatchThreadID) {
    uint idx = tid.y * 32u + tid.x;
    gOut.Store(idx * 4u, (tid.x << 16u) | (tid.y << 8u) | (idx ^ 0x5Au));
}
[numthreads(16, 1, 1)]
void CSMultiUav4(uint3 tid : SV_DispatchThreadID) {
    uint i = tid.x;
    gOut.Store(i * 4u,  0x11000000u | (i * 3u + 1u));
    gOut1.Store(i * 4u, 0x22000000u | (i * 5u + 2u));
    gOut2.Store(i * 4u, 0x33000000u | (i * 7u + 3u));
    gOut3.Store(i * 4u, 0x44000000u | (i * 11u + 4u));
}
"@

$fullHlsl = @"
cbuffer TintCB : register(b0) {
    float4 gTint;
};
struct VSColIn {
    float3 pos : POSITION;
    float4 col : COLOR0;
};
struct VSColOut {
    float4 pos : SV_Position;
    float4 col : COLOR0;
};
VSColOut VSFullColor(VSColIn i) {
    VSColOut o;
    o.pos = float4(i.pos, 1.0);
    o.col = i.col;
    return o;
}
float4 PSFullColor(VSColOut i) : SV_Target {
    return i.col * gTint;
}

struct VSTexIn {
    float3 pos : POSITION;
    float2 uv  : TEXCOORD0;
};
struct VSTexOut {
    float4 pos : SV_Position;
    float2 uv  : TEXCOORD0;
};
Texture2D gTex2D : register(t0);
SamplerState gSamp : register(s0);
VSTexOut VSFullTex(VSTexIn i) {
    VSTexOut o;
    o.pos = float4(i.pos, 1.0);
    o.uv  = i.uv;
    return o;
}
float4 PSFullTex(VSTexOut i) : SV_Target {
    return gTex2D.Sample(gSamp, i.uv);
}

struct VSCubeIn {
    float3 pos : POSITION;
    float3 dir : TEXCOORD0;
};
struct VSCubeOut {
    float4 pos : SV_Position;
    float3 dir : TEXCOORD0;
};
TextureCube gTexCube : register(t0);
VSCubeOut VSFullCube(VSCubeIn i) {
    VSCubeOut o;
    o.pos = float4(i.pos, 1.0);
    o.dir = i.dir;
    return o;
}
float4 PSFullCube(VSCubeOut i) : SV_Target {
    return gTexCube.Sample(gSamp, i.dir);
}

Texture2DMS<float4, 4> gTexMs : register(t0);
float4 PSMsaaLoad(VSTexOut i) : SV_Target {
    int2 xy = int2(i.pos.xy);
    float4 c = gTexMs.Load(xy, 0) + gTexMs.Load(xy, 1) + gTexMs.Load(xy, 2) + gTexMs.Load(xy, 3);
    return c * 0.25;
}

struct Mrt8Out {
    float4 t0 : SV_Target0;
    float4 t1 : SV_Target1;
    float4 t2 : SV_Target2;
    float4 t3 : SV_Target3;
    float4 t4 : SV_Target4;
    float4 t5 : SV_Target5;
    float4 t6 : SV_Target6;
    float4 t7 : SV_Target7;
};
Mrt8Out PSMrt8(VSTexOut i) {
    Mrt8Out o;
    o.t0 = float4(1.0, 0.0, 0.0, 1.0);
    o.t1 = float4(0.0, 1.0, 0.0, 1.0);
    o.t2 = float4(0.0, 0.0, 1.0, 1.0);
    o.t3 = float4(1.0, 1.0, 0.0, 1.0);
    o.t4 = float4(1.0, 0.0, 1.0, 1.0);
    o.t5 = float4(0.0, 1.0, 1.0, 1.0);
    o.t6 = float4(0.5, 0.25, 0.75, 1.0);
    o.t7 = float4(0.25, 0.75, 0.5, 1.0);
    return o;
}

Texture3D gTex3D : register(t0);
float4 PSTex3D(VSTexOut i) : SV_Target {
    return gTex3D.SampleLevel(gSamp, float3(i.uv, gTint.x), gTint.y);
}

RWTexture2D<float4> gDawnOut : register(u0);
[numthreads(8, 8, 1)]
void CSDawnOffscreenRgba(uint3 tid : SV_DispatchThreadID) {
    gDawnOut[tid.xy] = float4(64.0 / 255.0, 192.0 / 255.0, 128.0 / 255.0, 1.0);
}

RWTexture2D<float4> gImgRw : register(u0);
[numthreads(8, 8, 1)]
void CSImgLoadModStore(uint3 tid : SV_DispatchThreadID) {
    float4 v = gImgRw[tid.xy];
    gImgRw[tid.xy] = float4(v.x + 0.25, v.y * 0.5, 1.0 - v.z, 1.0);
}

RWTexture2D<uint>        gAtomImg  : register(u0);
RWTexture2DArray<float4> gArrImg   : register(u1);
RWBuffer<float4>         gTypedBuf : register(u2);
[numthreads(8, 8, 1)]
void CSImgAtomicAndArray(uint3 tid : SV_DispatchThreadID) {
    uint oldVal;
    InterlockedAdd(gAtomImg[uint2(0, 0)], 3u, oldVal);
    uint w, h, elems;
    gArrImg.GetDimensions(w, h, elems);
    if (tid.x < w && tid.y < h) {
        for (uint z = 0u; z < elems; ++z) {
            gArrImg[uint3(tid.xy, z)] = float4((float)(z + 1u) * 0.25, (float)w / 64.0, (float)elems / 8.0, 1.0);
        }
    }
    uint lin = tid.y * 8u + tid.x;
    if (lin < 64u) {
        float4 bv = gTypedBuf[lin];
        gTypedBuf[lin] = float4(bv.x + 0.5, bv.y + 0.25, 0.75, 1.0);
    }
}

RWTexture2D<float4> gPsImgUav : register(u1);
float4 PSUavWrite(VSColOut i) : SV_Target0 {
    int2 xy = int2(i.pos.xy);
    gPsImgUav[xy] = float4(0.25, 0.75, 0.5, 1.0);
    return i.col * gTint;
}

struct VSVidClipOut {
    float4 pos  : SV_Position;
    float2 clip : SV_ClipDistance0;
};
Buffer<uint4> gDynTexel : register(t0);
VSVidClipOut VSVertexIdClip(uint vid : SV_VertexID) {
    VSVidClipOut o;
    float2 xy = float2((vid == 2u) ? 3.0 : -1.0, (vid == 1u) ? 3.0 : -1.0);
    o.pos  = float4(xy, gTint.z, 1.0);
    o.clip = float2(xy.x * gTint.x, xy.y * gTint.y);
    return o;
}
float4 PSDynTexel(VSVidClipOut i) : SV_Target0 {
    uint4 u = gDynTexel.Load(0);
    return float4(u) / 255.0;
}

cbuffer DynUboCB : register(b1) {
    float4 gDynArr[512];
};
float4 PSIcbAndDynUbo(VSVidClipOut i) : SV_Target0 {
    static const float4 kIcb[4] = {
        float4(0.10, 0.20, 0.30, 1.0),
        float4(0.80, 0.25, 0.50, 1.0),
        float4(0.15, 0.85, 0.35, 1.0),
        float4(0.90, 0.70, 0.10, 1.0)
    };
    uint packed = asuint(gTint.w);
    uint icbIdx = packed & 3u;
    uint uboIdx = packed >> 4u;
    return kIcb[icbIdx] + gDynArr[uboIdx] + gDynArr[300];
}
"@

$benchHlsl = @"
cbuffer TintCB : register(b0) {
    float4 gTint;
};
cbuffer BenchXformCB : register(b1) {
    float4 gOffsetScale;
    float4 gColorMod;
};
Texture2D gTex2D : register(t0);
SamplerState gSamp : register(s0);
struct VSBenchIn {
    float3 pos : POSITION;
    float4 col : COLOR0;
    float2 uv  : TEXCOORD0;
};
struct VSBenchOut {
    float4 pos : SV_Position;
    float4 col : COLOR0;
    float2 uv  : TEXCOORD0;
};
VSBenchOut VSBenchXform(VSBenchIn i) {
    VSBenchOut o;
    float2 p = i.pos.xy * gOffsetScale.zw + gOffsetScale.xy;
    o.pos = float4(p, i.pos.z, 1.0);
    o.col = i.col * gColorMod;
    o.uv  = i.uv;
    return o;
}
float4 PSBenchLit(VSBenchOut i) : SV_Target {
    return float4(saturate(i.col.rgb * gTint.rgb), i.col.a * gTint.a);
}
float4 PSBenchTexTint(VSBenchOut i) : SV_Target {
    float4 t = gTex2D.Sample(gSamp, i.uv);
    return float4(t.rgb * gTint.rgb, t.a * gTint.a);
}
"@

$gfxPath   = Join-Path $outDir "d3d11_smoke_gfx.hlsl"
$csPath    = Join-Path $outDir "d3d11_smoke_cs.hlsl"
$fullPath  = Join-Path $outDir "d3d11_full_shaders.hlsl"
$benchPath = Join-Path $outDir "d3d11_bench_shaders.hlsl"
[System.IO.File]::WriteAllText($gfxPath,   $gfxHlsl,   [System.Text.UTF8Encoding]::new($false))
[System.IO.File]::WriteAllText($csPath,    $csHlsl,    [System.Text.UTF8Encoding]::new($false))
[System.IO.File]::WriteAllText($fullPath,  $fullHlsl,  [System.Text.UTF8Encoding]::new($false))
[System.IO.File]::WriteAllText($benchPath, $benchHlsl, [System.Text.UTF8Encoding]::new($false))

function Compile-FxcToCArray([string]$HlslPath, [string]$Profile, [string]$Entry, [string]$ArrayName) {
    $binPath = Join-Path $outDir "$ArrayName.dxbc"
    & $fxcExe /nologo /T $Profile /E $Entry /O3 /Fo $binPath $HlslPath | Out-Null
    if ($LASTEXITCODE -ne 0) { throw "fxc failed for $ArrayName ($LASTEXITCODE)" }
    $bytes = [System.IO.File]::ReadAllBytes($binPath)
    $sb = New-Object System.Text.StringBuilder
    [void]$sb.AppendLine("static const unsigned char $ArrayName[$($bytes.Length)] = {")
    for ($i = 0; $i -lt $bytes.Length; $i += 16) {
        $end = [Math]::Min($i + 16, $bytes.Length)
        $chunk = for ($j = $i; $j -lt $end; $j++) { "0x{0:X2}" -f $bytes[$j] }
        [void]$sb.AppendLine("    " + ($chunk -join ", ") + ",")
    }
    [void]$sb.AppendLine("};")
    return $sb.ToString()
}

$genH = New-Object System.Text.StringBuilder
[void]$genH.AppendLine("/* Auto-generated by build_vc7_d3d11_test.ps1 via WDK fxc.exe */")
[void]$genH.AppendLine("#pragma once")
[void]$genH.AppendLine((Compile-FxcToCArray $gfxPath  "vs_4_0"           "VSMain"      "g_VsSmokeDxbc"))
[void]$genH.AppendLine((Compile-FxcToCArray $gfxPath  "ps_4_0"           "PSMain"      "g_PsSmokeDxbc"))
[void]$genH.AppendLine((Compile-FxcToCArray $csPath   "cs_4_0"           "CSMain"        "g_CsSmokeDxbc"))
[void]$genH.AppendLine((Compile-FxcToCArray $csPath   "cs_4_0"           "CSDispatchTid" "g_CsDispatchTidDxbc"))
[void]$genH.AppendLine((Compile-FxcToCArray $csPath   "cs_5_0"           "CSMultiUav4"   "g_CsMultiUav4Dxbc"))
[void]$genH.AppendLine((Compile-FxcToCArray $fullPath "vs_4_0_level_9_3" "VSFullColor" "g_VsFullColorDxbc"))
[void]$genH.AppendLine((Compile-FxcToCArray $fullPath "ps_4_0_level_9_3" "PSFullColor" "g_PsFullColorDxbc"))
[void]$genH.AppendLine((Compile-FxcToCArray $fullPath "vs_4_0_level_9_3" "VSFullTex"   "g_VsFullTexDxbc"))
[void]$genH.AppendLine((Compile-FxcToCArray $fullPath "ps_4_0_level_9_3" "PSFullTex"   "g_PsFullTexDxbc"))
[void]$genH.AppendLine((Compile-FxcToCArray $fullPath "vs_4_0_level_9_3" "VSFullCube"  "g_VsFullCubeDxbc"))
[void]$genH.AppendLine((Compile-FxcToCArray $fullPath "ps_4_0_level_9_3" "PSFullCube"  "g_PsFullCubeDxbc"))
[void]$genH.AppendLine((Compile-FxcToCArray $fullPath "ps_4_1"           "PSMsaaLoad"  "g_PsMsaaLoadDxbc"))
[void]$genH.AppendLine((Compile-FxcToCArray $fullPath "ps_4_1"           "PSMrt8"      "g_PsMrt8Dxbc"))
[void]$genH.AppendLine((Compile-FxcToCArray $fullPath "ps_4_1"           "PSTex3D"     "g_PsTex3dDxbc"))
[void]$genH.AppendLine((Compile-FxcToCArray $fullPath "cs_5_0"           "CSDawnOffscreenRgba" "g_CsDawnRgbaDxbc"))
[void]$genH.AppendLine((Compile-FxcToCArray $fullPath "cs_5_0"           "CSImgLoadModStore"   "g_CsImgLoadModStoreDxbc"))
[void]$genH.AppendLine((Compile-FxcToCArray $fullPath "cs_5_0"           "CSImgAtomicAndArray" "g_CsImgAtomicArrayDxbc"))
[void]$genH.AppendLine((Compile-FxcToCArray $fullPath "ps_5_0"           "PSUavWrite"          "g_PsUavWriteDxbc"))
[void]$genH.AppendLine((Compile-FxcToCArray $fullPath  "vs_4_0"           "VSVertexIdClip"      "g_VsVertexIdClipDxbc"))
[void]$genH.AppendLine((Compile-FxcToCArray $fullPath  "ps_4_0"           "PSDynTexel"          "g_PsDynTexelDxbc"))
[void]$genH.AppendLine((Compile-FxcToCArray $fullPath  "ps_4_0"           "PSIcbAndDynUbo"      "g_PsIcbAndDynUboDxbc"))
[void]$genH.AppendLine((Compile-FxcToCArray $benchPath "vs_4_0_level_9_3" "VSBenchXform"        "g_VsBenchXformDxbc"))
[void]$genH.AppendLine((Compile-FxcToCArray $benchPath "ps_4_0_level_9_3" "PSBenchLit"          "g_PsBenchLitDxbc"))
[void]$genH.AppendLine((Compile-FxcToCArray $benchPath "ps_4_0_level_9_3" "PSBenchTexTint"      "g_PsBenchTexTintDxbc"))
[System.IO.File]::WriteAllText((Join-Path $outDir "vc7_d3d11_test_shaders_gen.h"), $genH.ToString(), [System.Text.UTF8Encoding]::new($false))

# =============================================================================
# 2. Compile vc7_d3d11_test.c + vc7umd_cache.cpp (unit harness) ARM64 /MT
# =============================================================================
Write-Host "=== [2/3] Compiling vc7_d3d11_test.c & vc7umd_cache unit obj (ARM64 /MT /W4 /WX) ===" -ForegroundColor Cyan

& $clExe /nologo /c /O2 /MT /W4 /WX /wd4201 /wd4214 /utf-8 `
  /D_ARM64_ /DARM64 /D_WIN64 /D_UNICODE /DUNICODE `
  /external:anglebrackets /external:W0 `
  "/I$(Join-Path $RepoRoot 'drivers\vc7km')" "/I$(Join-Path $RepoRoot 'umd\vc7v3d')" "/I$(Join-Path $RepoRoot 'umd\vc7umd11')" "/I$outDir" `
  "/external:I$msvcRoot\include" "/external:I$kitInc\um" "/external:I$kitInc\shared" "/external:I$kitInc\ucrt" `
  "/Fo$outDir\vc7_d3d11_test.obj" `
  (Join-Path $RepoRoot "tools\windows\vc7_d3d11_test.c")
if ($LASTEXITCODE -ne 0) { throw "cl failed on vc7_d3d11_test.c ($LASTEXITCODE)" }

& $clExe /nologo /c /O2 /MT /W4 /WX /wd4201 /wd4214 /utf-8 `
  /D_ARM64_ /DARM64 /D_WIN64 /D_UNICODE /DUNICODE `
  /external:anglebrackets /external:W0 `
  "/I$outDir" `
  "/external:I$msvcRoot\include" "/external:I$kitInc\um" "/external:I$kitInc\shared" "/external:I$kitInc\ucrt" `
  "/Fo$outDir\vc7_d3d11_full.obj" `
  (Join-Path $RepoRoot "tools\windows\vc7_d3d11_full.c")
if ($LASTEXITCODE -ne 0) { throw "cl failed on vc7_d3d11_full.c ($LASTEXITCODE)" }

& $clExe /nologo /c /O2 /MT /W4 /WX /wd4201 /wd4214 /EHs-c- /GR- /Zc:sizedDealloc- /utf-8 `
  /D_ARM64_ /DARM64 /D_WIN64 /D_UNICODE /DUNICODE `
  /external:anglebrackets /external:W0 `
  "/I$(Join-Path $RepoRoot 'drivers\vc7km')" "/I$(Join-Path $RepoRoot 'umd\vc7v3d')" "/I$(Join-Path $RepoRoot 'umd\vc7umd11')" `
  "/external:I$msvcRoot\include" "/external:I$kitInc\um" "/external:I$kitInc\shared" "/external:I$kitInc\ucrt" `
  "/Fo$outDir\vc7umd_cache_unit.obj" `
  (Join-Path $RepoRoot "umd\vc7umd11\vc7umd_cache.cpp")
if ($LASTEXITCODE -ne 0) { throw "cl failed on vc7umd_cache.cpp ($LASTEXITCODE)" }

# =============================================================================
# 3. Link vc7_d3d11_test.exe (ARM64 static /MT) & Verify Dependencies
# =============================================================================
Write-Host "=== [3/3] Linking vc7_d3d11_test.exe (ARM64 static /MT) ===" -ForegroundColor Cyan
$exePath = Join-Path $outDir "vc7_d3d11_test.exe"

& $linkExe /nologo /MACHINE:ARM64 /SUBSYSTEM:CONSOLE `
  /NODEFAULTLIB:msvcrt /NODEFAULTLIB:msvcprt /NODEFAULTLIB:vcruntime /NODEFAULTLIB:ucrt `
  "/LIBPATH:$msvcRoot\lib\arm64" "/LIBPATH:$kitLib\um\arm64" "/LIBPATH:$kitLib\ucrt\arm64" `
  "/OUT:$exePath" `
  "$outDir\vc7_d3d11_test.obj" `
  "$outDir\vc7_d3d11_full.obj" `
  "$outDir\vc7umd_cache_unit.obj" `
  "$vc7Lib" `
  "$DepsRoot\out_arm64\libmesa_v3d71_arm64.lib" `
  "$DepsRoot\out_arm64\libdxbc_spirv_arm64.lib" `
  libcmt.lib libcpmt.lib libvcruntime.lib libucrt.lib `
  kernel32.lib user32.lib gdi32.lib d3d11.lib dxgi.lib bcrypt.lib Synchronization.lib wintrust.lib
if ($LASTEXITCODE -ne 0) { throw "link failed ($LASTEXITCODE)" }

$depsOut = & $dumpbin /NOLOGO /DEPENDENTS $exePath
($depsOut -join "`n").Trim() | Write-Host
$badDeps = $depsOut | Select-String -Pattern "vcruntime140|msvcp140|ucrtbase|ws2_32"
if ($badDeps) {
    throw "FATAL: vc7_d3d11_test.exe has forbidden DLL imports: $($badDeps -join ', ')"
}

Remove-Item "$outDir\vc7_d3d11_test.obj","$outDir\vc7_d3d11_full.obj","$outDir\vc7umd_cache_unit.obj","$outDir\d3d11_*.hlsl","$outDir\*.dxbc","$outDir\vc7_d3d11_test_shaders_gen.h" -Force -ErrorAction SilentlyContinue
Write-ArtifactSummary -LiteralPaths @($exePath)
Write-Host "=== BUILD SUCCESS: vc7_d3d11_test.exe (static /MT clean) ===" -ForegroundColor Green
