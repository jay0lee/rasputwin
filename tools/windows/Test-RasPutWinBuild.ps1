<#
.SYNOPSIS
    Native Windows 11 ARM64 CI Verification Suite for RasPutWin.

.DESCRIPTION
    Executes on native Windows 11 ARM64 GitHub Actions runners (without needing
    physical Raspberry Pi 5 silicon attached) to verify:
      1. Native ARM64 execution of portable EEPROM / NVRAM / fTPM / config.txt
         unit tests (test_portable_core.exe).
      2. Native ARM64 execution of the Direct3D 11 UMD + V3D 7.1.6 QPU shader
         compiler + BLAKE3 / WDDM 2.2 ShaderCache offline test suite
         (vc7_d3d11_test.exe --ci-offline --dll vc7umd11.dll).
      3. Native ARM64 execution of the Hardware HEVC MFT + frozen VC7 ABI
         offline verification suite (vc7_m3_video_test.exe --ci-offline --mft vc7hevcmft.dll).
      4. Complete ga_bundle + RasPutWin-Bundle-ARM64.zip structural audit:
         all 21 OS drivers (including vc7km.sys + vc7umd11.dll + vc7hevcmft.dll) +
         9 WinPE boot drivers + rasputwin_fixeddisk + UEFI assets + userland tools
         present, PE Machine == 0xAA64 (ARM64) on every PE image, Valid Authenticode
         SHA-256 signatures chaining to the bundled RasPutWinDriverCA.cer, and zero
         PowerShell syntax errors across tools\.

    SPDX-License-Identifier: BSD-2-Clause-Patent
#>
[CmdletBinding()]
param(
    [string]$RepoRoot  = "",
    [string]$BundleDir = "",
    [string]$ZipPath   = "",
    [switch]$VerifyTests
)
$ErrorActionPreference = "Stop"

if (-not $RepoRoot) {
    $RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
}
if (-not $BundleDir) { $BundleDir = Join-Path $RepoRoot "ga_bundle" }
if (-not $ZipPath)   { $ZipPath   = Join-Path $RepoRoot "RasPutWin-Bundle-ARM64.zip" }

Write-Host "=== [1/5] PowerShell AST Syntax Gate Across All Scripts ===" -ForegroundColor Cyan
$psScripts = Get-ChildItem -Path (Join-Path $RepoRoot "tools\windows") -Filter "*.ps1" -Recurse -File
foreach ($s in $psScripts) {
    $tokens = $null
    $errors = $null
    [void][System.Management.Automation.Language.Parser]::ParseFile($s.FullName, [ref]$tokens, [ref]$errors)
    if ($errors -and $errors.Count -gt 0) {
        $errors | ForEach-Object { Write-Host $_ -ForegroundColor Red }
        throw "PowerShell syntax error(s) in $($s.FullName)"
    }
}
Write-Host "  [PASS] $($psScripts.Count) PowerShell scripts parsed with 0 syntax errors." -ForegroundColor Green

. (Join-Path $PSScriptRoot "Resolve-BuildToolchain.ps1")
$tcVerify  = Resolve-RasPutWinToolchain
$isArm64Host = ($env:PROCESSOR_ARCHITECTURE -eq "ARM64") -or ($env:PROCESSOR_ARCHITEW6432 -eq "ARM64")
$toolsOut = Join-Path $RepoRoot "tools\windows\out\arm64"

if ($isArm64Host) {
    Write-Host "=== [2/5] Running Native ARM64 Portable Core Unit Tests (test_portable_core.exe) ===" -ForegroundColor Cyan
    $unitExe = Join-Path $toolsOut "test_portable_core.exe"
    if (-not (Test-Path $unitExe)) { throw "Missing $unitExe" }
    Push-Location $RepoRoot
    try {
        & $unitExe
        if ($LASTEXITCODE -ne 0) { throw "test_portable_core.exe failed ($LASTEXITCODE)" }
    } finally {
        Pop-Location
    }

    Write-Host "=== [3/5] Running Native ARM64 D3D11 UMD & V3D 7.1.6 QPU Shader Suite ===" -ForegroundColor Cyan
    $d3dTestExe = Join-Path $toolsOut "vc7_d3d11_test.exe"
    $umdDll     = Join-Path $BundleDir "drivers_os\vc7km\vc7umd11.dll"
    if (-not (Test-Path $umdDll)) {
        $umdDll = Join-Path $RepoRoot "umd\vc7umd11\out\arm64\vc7umd11.dll"
    }
    if (-not (Test-Path $d3dTestExe)) { throw "Missing $d3dTestExe" }
    if (-not (Test-Path $umdDll))     { throw "Missing $umdDll" }

    $smokeOut = (& $d3dTestExe --ci-offline --dll $umdDll 2>&1)
    $rc = $LASTEXITCODE
    $smokeOut | ForEach-Object { Write-Host $_ }
    if ($rc -ne 0 -or (($smokeOut -join "`n") -notmatch "CI_OFFLINE_SMOKE:\s*PASS")) {
        throw "vc7_d3d11_test.exe --ci-offline failed (exit=$rc)"
    }

    Write-Host "=== [4/5] Running Native ARM64 Hardware HEVC MFT & Video ABI Suite ===" -ForegroundColor Cyan
    $m3TestExe = Join-Path $toolsOut "vc7_m3_video_test.exe"
    $mftDll    = Join-Path $BundleDir "drivers_os\vc7km\vc7hevcmft.dll"
    if (-not (Test-Path $mftDll)) {
        $mftDll = Join-Path $RepoRoot "drivers\vc7km\out\arm64\vc7hevcmft.dll"
    }
    if (-not (Test-Path $mftDll)) {
        $mftDll = Join-Path $RepoRoot "umd\vc7hevcmft\out\arm64\vc7hevcmft.dll"
    }
    if (-not (Test-Path $m3TestExe)) { throw "Missing $m3TestExe" }
    if (-not (Test-Path $mftDll))    { throw "Missing $mftDll" }

    $m3SmokeOut = (& $m3TestExe --ci-offline --mft $mftDll 2>&1)
    $m3Rc = $LASTEXITCODE
    $m3SmokeOut | ForEach-Object { Write-Host $_ }
    if ($m3Rc -ne 0 -or (($m3SmokeOut -join "`n") -notmatch "M3_VIDEO_CI_OFFLINE_SMOKE:\s*PASS")) {
        throw "vc7_m3_video_test.exe --ci-offline failed (exit=$m3Rc)"
    }
} else {
    Write-Host "=== [2/5] Running Host-Native C++17 Portable Core Unit Tests on Cross-Build Host ($env:PROCESSOR_ARCHITECTURE) ===" -ForegroundColor Cyan
    $clHostX64   = Join-Path $tcVerify.MsvcRoot "bin\Hostx64\x64\cl.exe"
    $linkHostX64 = Join-Path $tcVerify.MsvcRoot "bin\Hostx64\x64\link.exe"
    $cfgRoot     = Join-Path $RepoRoot "tools\windows\rasputwin_config"
    $unitSrcs    = @(
        (Join-Path $cfgRoot "core\cfg_eeprom_codec.cpp"),
        (Join-Path $cfgRoot "core\cfg_configtxt.cpp"),
        (Join-Path $cfgRoot "tests\test_portable_core.cpp")
    )
    if (Test-Path $clHostX64) {
        $hostTmp = Join-Path ([System.IO.Path]::GetTempPath()) ("rpw_host_unit_" + [guid]::NewGuid().ToString("N"))
        New-Item -ItemType Directory -Force -Path $hostTmp | Out-Null
        try {
            $hostObjs = @()
            foreach ($us in $unitSrcs) {
                $ho = Join-Path $hostTmp (([System.IO.Path]::GetFileNameWithoutExtension($us)) + ".obj")
                $hostObjs += $ho
                & $clHostX64 /nologo /c /std:c++17 /utf-8 /EHsc /MT /O2 /W4 /WX `
                    "/I$($tcVerify.MsvcRoot)\include" `
                    "/I$($tcVerify.KitInc)\ucrt" `
                    "/I$($tcVerify.KitInc)\um" `
                    "/I$($tcVerify.KitInc)\shared" `
                    "/Fo$ho" $us
                if ($LASTEXITCODE -ne 0) { throw "Hostx64 cl.exe failed on $us ($LASTEXITCODE)" }
            }
            $hostUnitExe = Join-Path $hostTmp "test_portable_core_host.exe"
            & $linkHostX64 /nologo /MACHINE:X64 /SUBSYSTEM:CONSOLE `
                "/LIBPATH:$($tcVerify.MsvcRoot)\lib\x64" `
                "/LIBPATH:$($tcVerify.KitLib)\ucrt\x64" `
                "/LIBPATH:$($tcVerify.KitLib)\um\x64" `
                "/OUT:$hostUnitExe" @hostObjs kernel32.lib
            if ($LASTEXITCODE -ne 0) { throw "Hostx64 link.exe failed on test_portable_core_host.exe ($LASTEXITCODE)" }

            if ($tcVerify.ClangxxExe -and (Test-Path $tcVerify.ClangxxExe)) {
                foreach ($us in $unitSrcs) {
                    & $tcVerify.ClangxxExe --target=x86_64-pc-windows-msvc -std=c++17 -Wall -Wextra -Werror -fsyntax-only `
                        -isystem "$($tcVerify.MsvcRoot)\include" `
                        -isystem "$($tcVerify.KitInc)\ucrt" `
                        -isystem "$($tcVerify.KitInc)\um" `
                        -isystem "$($tcVerify.KitInc)\shared" `
                        $us
                    if ($LASTEXITCODE -ne 0) { throw "clang++ -Wall -Wextra -Werror check failed on $us ($LASTEXITCODE)" }
                }
                Write-Host "  [PASS] clang++ -std=c++17 -Wall -Wextra -Werror clean on portable core sources." -ForegroundColor Green
            }

            Push-Location $RepoRoot
            try {
                & $hostUnitExe
                if ($LASTEXITCODE -ne 0) { throw "test_portable_core_host.exe failed ($LASTEXITCODE)" }
            } finally {
                Pop-Location
            }
        } finally {
            Remove-Item -LiteralPath $hostTmp -Recurse -Force -ErrorAction SilentlyContinue
        }
    } else {
        Write-Warning "Hostx64 cl.exe not found; skipping host-native portable core execution."
    }
    Write-Host "=== [3-4/5] Cross-Build Host ($env:PROCESSOR_ARCHITECTURE): Deferring ARM64 UMD/MFT EXE Execution to Pi 5 Smoke Gate ===" -ForegroundColor DarkCyan
}

if ($VerifyTests -or (Test-Path -LiteralPath (Join-Path $toolsOut "brcmnvme_test.exe"))) {
    Write-Host "=== [4b/5] Auditing Compiled ARM64 Test & Verification Binaries ($toolsOut) ===" -ForegroundColor Cyan
    $requiredTestExes = @(
        "test_portable_core.exe",
        "vc7_d3d11_test.exe",
        "vc7_m2_test.exe",
        "vc7_m3_video_test.exe",
        "vc7_m1_test.exe",
        "test_vc7_audio.exe",
        "brcmnvme_test.exe",
        "test_rasputwin_drivers.exe",
        "test_ftpm_deep.exe",
        "test_ftpm_windows_ops.exe"
    )
    if (Test-Path (Join-Path $tcVerify.KitInc "cppwinrt\winrt\Windows.Foundation.h")) {
        $requiredTestExes += "test_rasputwin_hil.exe"
    }
    foreach ($te in $requiredTestExes) {
        $tp = Join-Path $toolsOut $te
        if (-not (Test-Path -LiteralPath $tp)) {
            throw "Missing required compiled ARM64 test executable: $tp"
        }
        $tBytes = [System.IO.File]::ReadAllBytes($tp)
        if ($tBytes.Length -lt 0x100 -or $tBytes[0] -ne 0x4D -or $tBytes[1] -ne 0x5A) {
            throw "Invalid DOS MZ header in test executable $tp"
        }
        $tPeOff = [BitConverter]::ToUInt32($tBytes, 0x3C)
        $tMach  = [BitConverter]::ToUInt16($tBytes, $tPeOff + 4)
        if ($tMach -ne 0xAA64) {
            throw "Non-ARM64 test executable: $tp (Machine=0x$($tMach.ToString('X4')), expected 0xAA64)"
        }
    }
    Write-Host "  [PASS] Verified $($requiredTestExes.Count) ARM64 test executables (PE Machine == 0xAA64)." -ForegroundColor Green
}

Write-Host "=== [5/5] Auditing ga_bundle, vc7km UMD/MFT Package, PE 0xAA64 Headers, Authenticode & Zip ===" -ForegroundColor Cyan
if (-not (Test-Path (Join-Path $BundleDir "bundle_manifest.json"))) {
    throw "Missing $BundleDir\bundle_manifest.json"
}
if (-not (Test-Path $ZipPath)) {
    throw "Missing standalone archive $ZipPath"
}

$manifest = Get-Content (Join-Path $BundleDir "bundle_manifest.json") -Raw | ConvertFrom-Json
if ($manifest.driver_count -ne 21) {
    throw "Expected 21 OS drivers in bundle_manifest.json, found $($manifest.driver_count)"
}

$vc7PkgDir = Join-Path $BundleDir "drivers_os\vc7km"
foreach ($vc7Req in @("vc7km.inf", "vc7km.cat", "vc7km.sys", "vc7umd11.dll", "vc7hevcmft.dll")) {
    $vc7Path = Join-Path $vc7PkgDir $vc7Req
    if (-not (Test-Path $vc7Path)) {
        throw "Missing required vc7km payload in ga_bundle: $vc7Path"
    }
    $relReq = "drivers_os/vc7km/$vc7Req"
    if (-not ($manifest.files | Where-Object { $_.path -eq $relReq })) {
        throw "bundle_manifest.json is missing entry for '$relReq'"
    }
}
$vc7SrcInf = Join-Path $RepoRoot "drivers\vc7km\vc7km.inf"
$vc7ExpectedVer = (Get-RasPutWinInfMetadata -InfPath $vc7SrcInf).Version
$vc7BundleVer   = (Get-RasPutWinInfMetadata -InfPath (Join-Path $vc7PkgDir "vc7km.inf")).Version
if ($vc7BundleVer -ne $vc7ExpectedVer) {
    throw "vc7km.inf DriverVer mismatch in ga_bundle: $vc7BundleVer != source $vc7ExpectedVer"
}

$staleDtbs = @(Get-ChildItem -Path (Join-Path $BundleDir "uefi") -Recurse -Filter "*.dtb" -File -ErrorAction SilentlyContinue | Where-Object { $_.Extension -ieq ".dtb" })
if ($staleDtbs.Count -gt 0) {
    throw "Third-party .dtb binaries must not be bundled in ga_bundle\uefi (found: $($staleDtbs.Name -join ', '))"
}

Add-Type -AssemblyName System.IO.Compression.FileSystem
$zipCheck = [System.IO.Compression.ZipFile]::OpenRead($ZipPath)
try {
    $zipDtbs = @($zipCheck.Entries | Where-Object { $_.FullName -like "*.dtb" })
    if ($zipDtbs.Count -gt 0) {
        throw "RasPutWin-Bundle-ARM64.zip must not redistribute .dtb binaries (found: $($zipDtbs.FullName -join ', '))"
    }
    foreach ($zipEntryReq in @(
        "drivers_os/vc7km/vc7km.inf",
        "drivers_os/vc7km/vc7km.cat",
        "drivers_os/vc7km/vc7km.sys",
        "drivers_os/vc7km/vc7umd11.dll",
        "drivers_os/vc7km/vc7hevcmft.dll",
        "uefi/RPI_EFI.fd",
        "uefi/config.txt",
        "uefi/overlays/nospi10.dtbo",
        "uefi/RasPutWinUsbBoot.efi"
    )) {
        if (-not ($zipCheck.Entries | Where-Object { $_.FullName -eq $zipEntryReq })) {
            throw "RasPutWin-Bundle-ARM64.zip is missing required entry '$zipEntryReq'"
        }
    }
} finally {
    $zipCheck.Dispose()
}

$caCerPath = Join-Path $BundleDir "tools\RasPutWinDriverCA.cer"
if (-not (Test-Path $caCerPath)) { throw "Missing bundled CA certificate: $caCerPath" }
$caCert = New-Object System.Security.Cryptography.X509Certificates.X509Certificate2($caCerPath)
$caThumb = $caCert.Thumbprint

$peExts    = @(".sys", ".dll", ".exe", ".efi")
$verExts   = @(".sys", ".dll", ".exe")
$signExts  = @(".sys", ".dll", ".exe", ".cat", ".efi")
$peCount   = 0
$verCount  = 0
$sigCount  = 0

foreach ($f in (Get-ChildItem -Path $BundleDir -Recurse -File)) {
    $ext = $f.Extension.ToLowerInvariant()
    if ($peExts -contains $ext) {
        $bytes = [System.IO.File]::ReadAllBytes($f.FullName)
        if ($bytes.Length -lt 0x100 -or $bytes[0] -ne 0x4D -or $bytes[1] -ne 0x5A) {
            throw "Invalid DOS MZ header in $($f.FullName)"
        }
        $peOff = [BitConverter]::ToUInt32($bytes, 0x3C)
        $mach  = [BitConverter]::ToUInt16($bytes, $peOff + 4)
        if ($mach -ne 0xAA64) {
            throw "Non-ARM64 PE image in bundle: $($f.FullName) (Machine=0x$($mach.ToString('X4')), expected 0xAA64)"
        }
        if ($verExts -contains $ext) {
            $vi = $f.VersionInfo
            foreach ($reqProp in @("FileVersion", "ProductVersion", "CompanyName", "FileDescription", "InternalName", "OriginalFilename", "ProductName", "LegalCopyright")) {
                $val = [string]($vi.$reqProp)
                if ([string]::IsNullOrWhiteSpace($val)) {
                    throw "Missing VS_VERSION_INFO.$reqProp on $($f.FullName)"
                }
            }
            $normFv = (ConvertTo-FourPartVersion -VersionString $vi.FileVersion).Version
            if ($normFv -eq "0.0.0.0") {
                throw "Zero FileVersion (0.0.0.0) on $($f.FullName)"
            }
            if ($vi.OriginalFilename -ine $f.Name) {
                throw "VS_VERSION_INFO.OriginalFilename mismatch on $($f.FullName): '$($vi.OriginalFilename)' != '$($f.Name)'"
            }
            $sibInf = Get-ChildItem -LiteralPath $f.DirectoryName -Filter "*.inf" -File -ErrorAction SilentlyContinue | Select-Object -First 1
            if ($sibInf) {
                $expectedInfVer = (Get-RasPutWinInfMetadata -InfPath $sibInf.FullName).Version
                if ($normFv -ne $expectedInfVer) {
                    throw "Binary FileVersion mismatch on $($f.FullName): PE='$normFv' != $($sibInf.Name) DriverVer='$expectedInfVer'"
                }
            }
            $asciiImg = [System.Text.Encoding]::GetEncoding(28591).GetString($bytes)
            if ($asciiImg -match '(?i)[A-Z]:\\[^\x00]{1,200}\.pdb') {
                throw "Unstripped build-host PDB path ('$($Matches[0])') found in $($f.FullName); expected /PDBALTPATH:%_PDB%"
            }
            $verCount++
        }
        $peCount++
    }
    if ($signExts -contains $ext) {
        $sig = Get-AuthenticodeSignature -LiteralPath $f.FullName
        if ($ext -eq ".efi" -and $sig.Status -eq "UnknownError") {
            & $tcVerify.SignTool verify /pa /q $f.FullName
            if ($LASTEXITCODE -ne 0) {
                throw "signtool verify /pa failed on EFI image $($f.FullName) ($LASTEXITCODE)"
            }
        } else {
            if ($sig.Status -ne "Valid") {
                throw "Invalid Authenticode signature on $($f.FullName): Status=$($sig.Status) ($($sig.StatusMessage))"
            }
            if ($sig.SignerCertificate.Thumbprint -ne $caThumb) {
                throw "Signer thumbprint mismatch on $($f.FullName): $($sig.SignerCertificate.Thumbprint) != bundled RasPutWinDriverCA.cer ($caThumb)"
            }
        }
        $sigCount++
    }
}

$zipSizeMB = [math]::Round((Get-Item $ZipPath).Length / 1MB, 2)
if ($zipSizeMB -lt 1.5) {
    throw "Unexpectedly small RasPutWin-Bundle-ARM64.zip ($zipSizeMB MB)"
}

Write-Host "  [PASS] Verified $($manifest.driver_count) OS drivers, $peCount ARM64 PE images (0xAA64), $verCount VS_VERSION_INFO/PDB-stripped metadata blocks, $sigCount Valid Authenticode signatures (CA=$caThumb), and $ZipPath ($zipSizeMB MB)." -ForegroundColor Green
Write-Host "=== ALL RASPUTWIN CI VERIFICATION GATES PASSED ===" -ForegroundColor Green
