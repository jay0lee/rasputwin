param(
    [switch]$Analyze,
    [string]$RepoRoot = "",
    [string[]]$Targets = @("bcm2712gpio", "brcmfmac_sdio", "brcmfmac")
)
$ErrorActionPreference = "Stop"

if (-not $RepoRoot) {
    $RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
}

. (Join-Path $PSScriptRoot "Resolve-BuildToolchain.ps1")
$tc      = Resolve-RasPutWinToolchain -RequireWdk -RequireSpectre
$kitRoot = $tc.KitBase
$netIncFile = Get-ChildItem "$kitRoot\Include" -Filter "netadaptercx.h" -Recurse |
    Sort-Object { if ($_.FullName -match '\\2\.1\\') { 0 } else { 1 } }, FullName |
    Select-Object -First 1
if (-not $netIncFile) { throw "Could not find netadaptercx.h under $kitRoot\Include" }
$netInc = $netIncFile.DirectoryName

$netExtFile = Get-ChildItem "$kitRoot\Include" -Filter "extension.h" -Recurse |
    Where-Object { $_.Directory.Name -eq "net" } |
    Sort-Object FullName -Descending |
    Select-Object -First 1

$wifiIncFile = Get-ChildItem "$kitRoot\Include" -Filter "wificx.h" -Recurse |
    Where-Object { $_.FullName -match '\\km\\' } |
    Sort-Object { if ($_.FullName -match '\\1\.1\\') { 0 } else { 1 } }, FullName |
    Select-Object -First 1
if (-not $wifiIncFile) { throw "Could not find km wificx.h under $kitRoot\Include" }
$wifiInc = $wifiIncFile.DirectoryName

$tlvIncFile = Get-ChildItem "$kitRoot\Include" -Filter "TlvGeneratorParser.hpp" -Recurse |
    Where-Object { $_.FullName -match '\\km\\wlan\\2\.0\\' } |
    Select-Object -First 1
if (-not $tlvIncFile) { throw "Could not find km\wlan\2.0\TlvGeneratorParser.hpp" }
$tlvInc = $tlvIncFile.DirectoryName

$netLibDir = (Get-ChildItem "$kitRoot\Lib" -Filter "NetAdapterCx*.lib" -Recurse |
    Where-Object { $_.FullName -match 'arm64' } |
    Sort-Object { if ($_.FullName -match '\\2\.1\\') { 0 } else { 1 } }, FullName |
    Select-Object -First 1).DirectoryName
$wifiLibDir = (Get-ChildItem "$kitRoot\Lib" -Filter "wificxstub.lib" -Recurse |
    Where-Object { $_.FullName -match '\\km\\arm64\\wificx\\1\.1\\' } |
    Select-Object -First 1).DirectoryName
$tlvLibDir = (Get-ChildItem "$kitRoot\Lib" -Filter "WificxTLVGenParse.lib" -Recurse |
    Where-Object { $_.FullName -match '\\km\\arm64\\wlan\\2\.0\\' } |
    Select-Object -First 1).DirectoryName

$builder = Join-Path $PSScriptRoot "build_kmdf_driver.ps1"

foreach ($t in $Targets) {
    if ($t -eq "bcm2712gpio") {
        & $builder -DriverName "bcm2712gpio" -RepoRoot $RepoRoot -Analyze:$Analyze
    } elseif ($t -eq "brcmfmac_sdio") {
        & $builder -DriverName "brcmfmac_sdio" -RepoRoot $RepoRoot -ExtraLibs @("sdbus.lib") -Analyze:$Analyze
    } elseif ($t -eq "brcmfmac") {
        $incList = @($netInc, $wifiInc, $tlvInc)
        if ($netExtFile) { $incList += $netExtFile.Directory.Parent.FullName }
        $netLibs = @(Get-ChildItem $netLibDir -Filter "*.lib" | Select-Object -ExpandProperty Name)
        $wifiLibs = $netLibs + @("wificxstub.lib", "WificxTLVGenParse.lib", "ndis.lib", "sdbus.lib")
        & $builder -DriverName "brcmfmac" `
            -RepoRoot $RepoRoot `
            -ExtraIncludes $incList `
            -ExtraDefines @("NET_ADAPTER_CX_VERSION_MAJOR=2", "NET_ADAPTER_CX_VERSION_MINOR=1", "WIFI_VERSION_MAJOR=1", "WIFI_VERSION_MINOR=1") `
            -ExtraLibPaths @($netLibDir, $wifiLibDir, $tlvLibDir) `
            -ExtraLibs $wifiLibs `
            -Analyze:$Analyze
    } else {
        throw "Unknown target: $t"
    }
}
