param(
    [string]$RepoRoot = "",
    [string]$SymStoreDir = "",
    [switch]$Analyze,
    [switch]$StrictAnalyze
)
$ErrorActionPreference = "Stop"

if (-not $RepoRoot) {
    $RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
}
if (-not $SymStoreDir) {
    $SymStoreDir = Join-Path $RepoRoot "SymStore"
}

$srcDir  = Join-Path $RepoRoot "umd\vc7hevcmft"
$outDir  = Join-Path $srcDir "out\arm64"
$defFile = Join-Path $srcDir "vc7hevcmft.def"

if (Test-Path $outDir) { Remove-Item $outDir -Recurse -Force }
New-Item -ItemType Directory -Force -Path $outDir | Out-Null

$cert = Get-ChildItem Cert:\LocalMachine\My |
    Where-Object { $_.Subject -eq "CN=RasPutWin Kernel Driver Signing CA, O=RasPutWin Project" } |
    Select-Object -First 1
if (-not $cert) { throw "RasPutWin Kernel Driver Signing CA not found in LocalMachine\My" }

. (Join-Path $PSScriptRoot "Resolve-BuildToolchain.ps1")
$tc       = Resolve-RasPutWinToolchain -RequireWdk -RequireSpectre
$msvcRoot = $tc.MsvcRoot
$clExe    = $tc.ClExe
$linkExe  = $tc.LinkExe
$dumpbin  = $tc.DumpBin
$kitInc   = $tc.KitInc
$kitLib   = $tc.KitLib
$signTool = $tc.SignTool
$symStore = $tc.SymStore

$cppFiles = Get-ChildItem -Path $srcDir -File |
    Where-Object { $_.Extension -in @(".c", ".cpp") } |
    Sort-Object Name |
    Select-Object -ExpandProperty FullName
if (-not $cppFiles) { throw "No .c/.cpp source files found in $srcDir" }

# =============================================================================
# 1. Compile vc7hevcmft sources (MSVC ARM64 /O2 /MT /W4 /WX /EHs-c- /GR-)
# =============================================================================
Write-Host "=== [1/4] Compiling vc7hevcmft.dll (ARM64 /MT /W4 /WX /Qspectre) ===" -ForegroundColor Cyan
$objFiles = @()
foreach ($src in $cppFiles) {
    $base = [System.IO.Path]::GetFileNameWithoutExtension($src)
    $obj  = Join-Path $outDir "$base.obj"
    $objFiles += $obj

    $clArgs = @(
        "/nologo", "/c", "/Zi", "/O2", "/MT", "/W4", "/WX", "/Qspectre",
        "/wd4201", "/wd4214", "/EHs-c-", "/GR-", "/Zc:sizedDealloc-",
        "/Gy", "/GF", "/utf-8",
        "/D_ARM64_", "/DARM64", "/D_WIN64", "/D_UNICODE", "/DUNICODE",
        "/external:anglebrackets", "/external:W0",
        "/I$srcDir",
        "/external:I$msvcRoot\include",
        "/external:I$kitInc\um",
        "/external:I$kitInc\shared",
        "/external:I$kitInc\ucrt"
    )
    if ($Analyze -or $StrictAnalyze) {
        $clArgs += @("/analyze", "/analyze:external-")
        if (-not $StrictAnalyze) {
            $clArgs += "/analyze:WX-"
        }
    }
    $clArgs += @(
        "/Fo$obj",
        "/Fd$outDir\vc7hevcmft.pdb",
        $src
    )
    & $clExe $clArgs
    if ($LASTEXITCODE -ne 0) { throw "cl.exe failed on $src ($LASTEXITCODE)" }
}

# =============================================================================
# 2. Link vc7hevcmft.dll (Static /MT CRT + /INTEGRITYCHECK)
# =============================================================================
Write-Host "=== [2/4] Linking vc7hevcmft.dll (ARM64 static /MT, /INTEGRITYCHECK) ===" -ForegroundColor Cyan
$dllPath = Join-Path $outDir "vc7hevcmft.dll"
$pdbPath = Join-Path $outDir "vc7hevcmft.pdb"
$vc7Inf  = Join-Path $RepoRoot "drivers\vc7km\vc7km.inf"
$vc7Meta = Get-RasPutWinInfMetadata -InfPath $vc7Inf
$mftDesc = if ($vc7Meta.Strings.ContainsKey("vc7hevcmft.friendlyname")) {
    $vc7Meta.Strings["vc7hevcmft.friendlyname"]
} else {
    "RasPutWin VideoCore VII HEVC Hardware Decoder MFT"
}
$verRes = New-RasPutWinVersionResource -Toolchain $tc -OutDir $outDir -BinaryFileName "vc7hevcmft.dll" `
    -InfPath $vc7Inf -FileDescription $mftDesc

$linkArgs = @(
    "/NOLOGO", "/DLL", "/MACHINE:ARM64", "/DEBUG", "/PDBALTPATH:%_PDB%", "/BREPRO", "/RELEASE",
    "/INTEGRITYCHECK", "/DYNAMICBASE", "/HIGHENTROPYVA", "/NXCOMPAT",
    "/OPT:REF", "/OPT:ICF",
    "/DEF:$defFile",
    "/NODEFAULTLIB:msvcrt", "/NODEFAULTLIB:msvcprt",
    "/NODEFAULTLIB:vcruntime", "/NODEFAULTLIB:ucrt",
    "/LIBPATH:$msvcRoot\lib\spectre\arm64",
    "/LIBPATH:$msvcRoot\lib\arm64",
    "/LIBPATH:$kitLib\um\arm64",
    "/LIBPATH:$kitLib\ucrt\arm64",
    "/OUT:$dllPath",
    "/PDB:$pdbPath",
    $verRes
) + $objFiles + @(
    "libcmt.lib", "libcpmt.lib", "libvcruntime.lib", "libucrt.lib",
    "mfplat.lib", "mfuuid.lib", "evr.lib", "d3d11.lib", "dxgi.lib",
    "ole32.lib", "kernel32.lib"
)
try {
    Invoke-QuietTool -FilePath $linkExe -ToolArgs $linkArgs -FailureContext "link.exe vc7hevcmft.dll"
} finally {
    Remove-Item -LiteralPath $verRes -Force -ErrorAction SilentlyContinue
}

# =============================================================================
# 3. Enforce Static DLL Dependency & Export Gates
# =============================================================================
Write-Host "=== [3/4] Verifying vc7hevcmft.dll imports & COM exports ===" -ForegroundColor Cyan
$depsOut = & $dumpbin /NOLOGO /DEPENDENTS $dllPath
($depsOut -join "`n").Trim() | Write-Host
$importedDlls = @()
foreach ($line in $depsOut) {
    $trim = $line.Trim()
    if ($trim -match "^[A-Za-z0-9._-]+\.dll$") {
        $importedDlls += $trim
    }
}
if ($importedDlls.Count -eq 0) {
    throw "FATAL: Could not parse imported DLL list from dumpbin /dependents!"
}
$forbiddenDlls = @()
foreach ($dll in $importedDlls) {
    if ($dll -notmatch "^(KERNEL32\.dll|MFPlat\.DLL|EVR\.dll|d3d11\.dll|dxgi\.dll|ole32\.dll|api-ms-win-core-.*\.dll)$") {
        $forbiddenDlls += $dll
    }
}
if ($forbiddenDlls.Count -gt 0) {
    throw "FATAL: vc7hevcmft.dll imports forbidden/dynamic-CRT DLL(s): $($forbiddenDlls -join ', ')"
}
Write-Host "Import allowlist PASS: $($importedDlls -join ', ')" -ForegroundColor Green

$expOut = & $dumpbin /NOLOGO /EXPORTS $dllPath
($expOut -join "`n").Trim() | Write-Host
$exportedNames = @()
foreach ($line in $expOut) {
    if ($line -match "^\s+\d+\s+[0-9A-Fa-f]+\s+[0-9A-Fa-f]+\s+(\S+)") {
        $exportedNames += $Matches[1]
    }
}
$sortedExports = ($exportedNames | Sort-Object) -join ","
if ($sortedExports -ne "DllCanUnloadNow,DllGetClassObject") {
    throw "FATAL: vc7hevcmft.dll exports must be strictly [DllCanUnloadNow, DllGetClassObject], got: [$sortedExports]"
}
Write-Host "Export allowlist PASS: [$sortedExports]" -ForegroundColor Green

# =============================================================================
# 4. Sign vc7hevcmft.dll with RasPutWin Kernel Driver Signing CA & Verify
# =============================================================================
Write-Host "=== [4/4] Signing vc7hevcmft.dll & Archiving Symbols ===" -ForegroundColor Cyan
Invoke-QuietTool -FilePath $signTool -ToolArgs @("sign", "/q", "/sm", "/s", "My", "/sha1", $cert.Thumbprint, "/fd", "SHA256", $dllPath) -FailureContext "signtool sign vc7hevcmft.dll"
Invoke-QuietTool -FilePath $signTool -ToolArgs @("verify", "/pa", "/v", $dllPath) -FailureContext "signtool verify /pa vc7hevcmft.dll"

Remove-Item "$outDir\*.obj","$outDir\*.exp","$outDir\*.lib","$outDir\*.nativecodeanalysis.xml" -Force -ErrorAction SilentlyContinue
if ($SymStoreDir -and (Test-Path $symStore)) {
    New-Item -ItemType Directory -Force -Path $SymStoreDir | Out-Null
    & $symStore add /f $dllPath /s $SymStoreDir /t "RasPutWin" /c "vc7hevcmft" | Out-Null
    & $symStore add /f $pdbPath /s $SymStoreDir /t "RasPutWin" /c "vc7hevcmft" | Out-Null
}

Write-ArtifactSummary -LiteralPaths @($dllPath, $pdbPath)
Write-Host "=== BUILD SUCCESS: vc7hevcmft.dll (static /MT, INTEGRITYCHECK, dirid 13 COM MFT) ===" -ForegroundColor Green
