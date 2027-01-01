@echo off
REM RasPutWin Live Driver, Config & Firmware Updater (Version: 1.4.0)
setlocal
set "SCRIPT_DIR=%~dp0"

set "DRV_DIR="
if exist "%SCRIPT_DIR%Drivers" set "DRV_DIR=%SCRIPT_DIR%Drivers"
if not defined DRV_DIR if exist "%SCRIPT_DIR%..\drivers_os" set "DRV_DIR=%SCRIPT_DIR%..\drivers_os"
if not defined DRV_DIR if exist "%SCRIPT_DIR%ga_bundle\drivers_os" set "DRV_DIR=%SCRIPT_DIR%ga_bundle\drivers_os"

if not defined DRV_DIR (
    echo ERROR: Could not find Drivers or drivers_os folder near %SCRIPT_DIR%
    exit /b 1
)

echo === Updating RasPutWin Drivers from %DRV_DIR% (Leaf-to-Provider Order) ===
set "HAS_SUBDIRS="
for /d %%D in ("%DRV_DIR%\*") do set "HAS_SUBDIRS=1"
if defined HAS_SUBDIRS (
    REM Tier 1: Upgrade leaf & independent client drivers first so EvtIoTargetQueryRemove
    REM         handlers are active before mid-level/root bus providers restart.
    for /d %%D in ("%DRV_DIR%\*") do (
        if /i not "%%~nxD"=="brcmfmac_sdio" if /i not "%%~nxD"=="bcm2712gpio" if /i not "%%~nxD"=="rp1gpio" if /i not "%%~nxD"=="vc7km" if /i not "%%~nxD"=="rp1clk" if /i not "%%~nxD"=="rp1core" if /i not "%%~nxD"=="rp1bus" if /i not "%%~nxD"=="bcm2712mbox" (
            if exist "%%~fD\*.inf" pnputil /add-driver "%%~fD\*.inf" /install
        )
    )
    REM Tier 2: Mid-level GPIO, SDIO backplane, and display/HPD providers
    for %%P in (brcmfmac_sdio bcm2712gpio rp1gpio vc7km) do (
        if exist "%DRV_DIR%\%%P\*.inf" pnputil /add-driver "%DRV_DIR%\%%P\*.inf" /install
    )
    REM Tier 3: Root RP1 southbridge clock/IRQ/bus & mailbox providers
    for %%R in (rp1clk rp1core rp1bus bcm2712mbox) do (
        if exist "%DRV_DIR%\%%R\*.inf" pnputil /add-driver "%DRV_DIR%\%%R\*.inf" /install
    )
) else (
    pnputil /add-driver "%DRV_DIR%\*.inf" /subdirs /install
)

set "TOOLS_DIR="
if exist "%SCRIPT_DIR%Tools\rasputwin_config.exe" set "TOOLS_DIR=%SCRIPT_DIR%Tools"
if not defined TOOLS_DIR if exist "%SCRIPT_DIR%rasputwin_config.exe" set "TOOLS_DIR=%SCRIPT_DIR:~0,-1%"
if not defined TOOLS_DIR if exist "%SCRIPT_DIR%ga_bundle\tools\rasputwin_config.exe" set "TOOLS_DIR=%SCRIPT_DIR%ga_bundle\tools"

echo.
echo === Installing RasPutWin Tools ===
if defined TOOLS_DIR (
    if not exist "C:\Program Files\RasPutWin" mkdir "C:\Program Files\RasPutWin"
    if exist "%TOOLS_DIR%\rasputwin_config.exe" copy /Y "%TOOLS_DIR%\rasputwin_config.exe" "C:\Program Files\RasPutWin\rasputwin_config.exe" >nul
    if exist "%TOOLS_DIR%\rasputwin_diag.exe" copy /Y "%TOOLS_DIR%\rasputwin_diag.exe" "C:\Program Files\RasPutWin\rasputwin_diag.exe" >nul
)

set "FW_DIR="
if exist "%SCRIPT_DIR%Firmware\RPI_EFI.fd" set "FW_DIR=%SCRIPT_DIR%Firmware"
if not defined FW_DIR if exist "%SCRIPT_DIR%..\uefi\RPI_EFI.fd" set "FW_DIR=%SCRIPT_DIR%..\uefi"
if not defined FW_DIR if exist "%SCRIPT_DIR%ga_bundle\uefi\RPI_EFI.fd" set "FW_DIR=%SCRIPT_DIR%ga_bundle\uefi"

echo.
echo === Syncing RPI_EFI.fd ^& BCM2712 Device Trees to System ESP ===
if defined FW_DIR (
    mountvol S: /S >nul 2>&1
    if exist "S:\EFI" (
        if not exist "S:\overlays" mkdir "S:\overlays"
        if exist "%FW_DIR%\RPI_EFI.fd" copy /Y "%FW_DIR%\RPI_EFI.fd" "S:\RPI_EFI.fd" >nul
        if exist "%FW_DIR%\config.txt" copy /Y "%FW_DIR%\config.txt" "S:\config.txt" >nul
        if exist "%FW_DIR%\bcm2712-rpi-5-b.dtb" (
            for %%F in ("%FW_DIR%\bcm2712*.dtb") do copy /Y "%%~fF" "S:\%%~nxF" >nul
            if exist "%FW_DIR%\COPYING.linux" copy /Y "%FW_DIR%\COPYING.linux" "S:\COPYING.linux" >nul
            for %%O in ("%FW_DIR%\overlays\*") do copy /Y "%%~fO" "S:\overlays\%%~nxO" >nul
        ) else (
            powershell -NoProfile -ExecutionPolicy Bypass -Command "$ErrorActionPreference='Stop'; function Test-Fdt($p,$min,$max,$mk){ if(-not(Test-Path -LiteralPath $p)){return $false}; $b=[IO.File]::ReadAllBytes($p); if($b.Length -lt $min -or $b.Length -gt $max -or $b[0]-ne 0xD0 -or $b[1]-ne 0x0D -or $b[2]-ne 0xFE -or $b[3]-ne 0xED){return $false}; $l=([int]$b[4]-shl 24)-bor([int]$b[5]-shl 16)-bor([int]$b[6]-shl 8)-bor[int]$b[7]; if($l -ne $b.Length){return $false}; $s=[Text.Encoding]::GetEncoding(28591).GetString($b); foreach($m in $mk){ if($s.IndexOf($m,[StringComparison]::Ordinal)-lt 0){return $false} }; return $true }; $names=@(); $tj=Join-Path $env:TEMP 'rpw_dtbs.json'; & curl.exe -sL --fail --max-time 15 -H 'User-Agent: RasPutWin-Updater' -o $tj 'https://api.github.com/repos/raspberrypi/firmware/contents/boot?ref=stable'; if($LASTEXITCODE -eq 0 -and (Test-Path $tj)){ try{ $names=@((Get-Content $tj -Raw | ConvertFrom-Json) | Where-Object { $_.type -eq 'file' -and $_.name -match '^bcm2712[a-z0-9_-]*\.dtb$' } | ForEach-Object { [string]$_.name } | Sort-Object -Unique) }catch{} }; Remove-Item $tj -Force -EA SilentlyContinue; if($names.Count -lt 2){ $names=@('bcm2712-d-rpi-5-b.dtb','bcm2712-rpi-5-b.dtb','bcm2712-rpi-500.dtb','bcm2712-rpi-cm5-cm4io.dtb','bcm2712-rpi-cm5-cm5io.dtb','bcm2712-rpi-cm5l-cm4io.dtb','bcm2712-rpi-cm5l-cm5io.dtb','bcm2712d0-rpi-5-b.dtb') }; $base='https://raw.githubusercontent.com/raspberrypi/firmware/stable/boot'; foreach($n in $names){ $t=Join-Path $env:TEMP ('rpw_'+$n); & curl.exe -sL --fail --retry 2 -o $t ($base+'/'+$n); if($LASTEXITCODE -eq 0 -and (Test-Fdt $t 32768 126976 @('brcm,bcm2712',('spi10'+[char]0)))){ Copy-Item $t ('S:\'+$n) -Force }; Remove-Item $t -Force -EA SilentlyContinue }; foreach($ov in @(@{Rel='overlays/overlay_map.dtb';Dst='S:\overlays\overlay_map.dtb';Min=512;Mk=@('bcm2712')},@{Rel='overlays/bcm2712d0.dtbo';Dst='S:\overlays\bcm2712d0.dtbo';Min=256;Mk=@('brcm,bcm2712')})){ $t=Join-Path $env:TEMP ('rpw_'+[IO.Path]::GetFileName($ov.Dst)); & curl.exe -sL --fail --retry 2 -o $t ($base+'/'+$ov.Rel); if($LASTEXITCODE -eq 0 -and (Test-Fdt $t $ov.Min 65536 $ov.Mk)){ Copy-Item $t $ov.Dst -Force }; Remove-Item $t -Force -EA SilentlyContinue }; $tl=Join-Path $env:TEMP 'rpw_COPYING.linux'; & curl.exe -sL --fail --retry 2 -o $tl ($base+'/COPYING.linux'); if($LASTEXITCODE -eq 0 -and (Test-Path $tl) -and (Get-Item $tl).Length -ge 1024){ Copy-Item $tl 'S:\COPYING.linux' -Force }; Remove-Item $tl -Force -EA SilentlyContinue"
        )
        if exist "%FW_DIR%\overlays\nospi10.dtbo" copy /Y "%FW_DIR%\overlays\nospi10.dtbo" "S:\overlays\nospi10.dtbo" >nul
        mountvol S: /D >nul 2>&1
        echo Synced RPI_EFI.fd, BCM2712 DTBs, and overlays onto ESP.
    )
)

echo.
echo === Renewing Ethernet DHCP ===
ipconfig /renew Ethernet >nul 2>&1

echo.
echo Done! Reboot once ("shutdown /r /t 0") to activate updated drivers and firmware.
endlocal
exit /b 0
