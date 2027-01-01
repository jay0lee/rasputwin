<#
.SYNOPSIS
    Builds all 22 RasPutWin ARM64 kernel/user-mode drivers, UEFI boot shims,
    GUI/CLI userland tools, and optionally assembles ga_bundle + RasPutWin-Bundle-ARM64.zip.
#>
[CmdletBinding()]
param(
    [string]$RepoRoot = "",
    [string]$DepsRoot = "",
    [switch]$Analyze,
    [switch]$StrictAnalyze,
    [switch]$BuildTests,
    [switch]$SyncBundle,
    [switch]$CreateZip
)
$ErrorActionPreference = "Stop"
$runAnalyze = [bool]($Analyze -or $StrictAnalyze)

if (-not $RepoRoot) {
    $RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
}

$kmdfBuilder = Join-Path $PSScriptRoot "build_kmdf_driver.ps1"
$standardKmdfDrivers = @(
    "rp1bus",
    "rp1core",
    "rp1clk",
    "rp1adc",
    "rp1pwm",
    "rp1gpio",
    "rp1i2c",
    "rp1spi",
    "rp1uart",
    "bcm2712mbox",
    "bcm2712pm",
    "bcm2712rng",
    "bcm2712bth",
    "rasputwin_fixeddisk"
)

Write-Host "=== [1/7] Building 14 Standard KMDF Drivers ===" -ForegroundColor Cyan
foreach ($drv in $standardKmdfDrivers) {
    & $kmdfBuilder -DriverName $drv -RepoRoot $RepoRoot -Analyze:$runAnalyze
}

Write-Host "=== [2/7] Building RP1 Gigabit Ethernet (rp1eth) ===" -ForegroundColor Cyan
& (Join-Path $PSScriptRoot "build_rp1eth.ps1") -RepoRoot $RepoRoot -Analyze:$runAnalyze

Write-Host "=== [3/7] Building BCM2712 GPIO & CYW43455 SDIO/WiFiCx Stack ===" -ForegroundColor Cyan
& (Join-Path $PSScriptRoot "build_brcm_wifi.ps1") -RepoRoot $RepoRoot -Analyze:$runAnalyze

Write-Host "=== [4/7] Building Pure StorPort NVMe Miniport (brcmnvme) ===" -ForegroundColor Cyan
& (Join-Path $PSScriptRoot "build_brcmnvme.ps1") -RepoRoot $RepoRoot -Analyze:$runAnalyze

Write-Host "=== [5/7] Building Dual-HDMI WaveRT Audio (vc7aud + rasputwin_system) ===" -ForegroundColor Cyan
& (Join-Path $PSScriptRoot "build_vc7aud.ps1") -RepoRoot $RepoRoot -Analyze:$runAnalyze

Write-Host "=== [6/7] Building VideoCore VII V3D 7.1 Core, D3D11 UMD, Hardware HEVC MFT & WDDM 2.7 KMD ===" -ForegroundColor Cyan
& (Join-Path $PSScriptRoot "build_vc7v3d.ps1") -RepoRoot $RepoRoot -DepsRoot $DepsRoot
& (Join-Path $PSScriptRoot "build_vc7umd11.ps1") -RepoRoot $RepoRoot -DepsRoot $DepsRoot -Analyze:$runAnalyze -StrictAnalyze:$StrictAnalyze
& (Join-Path $PSScriptRoot "build_vc7hevcmft.ps1") -RepoRoot $RepoRoot -Analyze:$runAnalyze -StrictAnalyze:$StrictAnalyze
& (Join-Path $PSScriptRoot "build_vc7_gpu.ps1") -DriverName "vc7km" -RepoRoot $RepoRoot -Analyze:$runAnalyze

Write-Host "=== [7/7] Building UEFI Boot Shims & Userland Utilities ===" -ForegroundColor Cyan
& (Join-Path $PSScriptRoot "build_usb_boot.ps1") -RepoRoot $RepoRoot
& (Join-Path $PSScriptRoot "build_flipsd_mbr.ps1") -RepoRoot $RepoRoot
& (Join-Path $PSScriptRoot "build_launcher.ps1") -RepoRoot $RepoRoot -Sign
& (Join-Path $PSScriptRoot "build_rasputwin_config.ps1") -RepoRoot $RepoRoot -Sign
& (Join-Path $PSScriptRoot "build_diag.ps1") -RepoRoot $RepoRoot -Sign

if ($BuildTests) {
    Write-Host "=== [Optional] Building Hardware & Driver Verification Suites ===" -ForegroundColor Cyan
    & (Join-Path $PSScriptRoot "build_brcmnvme_test.ps1") -RepoRoot $RepoRoot
    & (Join-Path $PSScriptRoot "build_vc7_audio_test.ps1") -RepoRoot $RepoRoot
    & (Join-Path $PSScriptRoot "build_vc7_m1_test.ps1") -RepoRoot $RepoRoot
    & (Join-Path $PSScriptRoot "build_vc7_m2_test.ps1") -RepoRoot $RepoRoot -DepsRoot $DepsRoot
    & (Join-Path $PSScriptRoot "build_vc7_d3d11_test.ps1") -RepoRoot $RepoRoot -DepsRoot $DepsRoot
    & (Join-Path $PSScriptRoot "build_vc7_m3_video_test.ps1") -RepoRoot $RepoRoot
}

if ($SyncBundle -or $CreateZip) {
    & (Join-Path $PSScriptRoot "sync_ga_bundle.ps1") -RepoRoot $RepoRoot -CreateZip:$CreateZip
}

Write-Host "=== ALL RASPUTWIN ARM64 BUILDS SUCCEEDED ===" -ForegroundColor Green
