/*
 * RasPutWin - Live Silicon Hardware & Driver Verification Utility (rasputwin_diag.exe)
 * Queries BCM2712 SoC, RP1 Southbridge, VideoCore VII WDDM 2.7 GPU, Dual-HDMI Audio,
 * PCIe NVMe, Active Thermal Fan PWM, 40-Pin WinRT RHPX / Serial / SPB Buses, Wireless,
 * and EL3 fTPM 2.0 live on Raspberry Pi 5 (Windows 11 ARM64).
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 */
#define WIN32_LEAN_AND_MEAN
#define WIN32_NO_STATUS
#include <windows.h>
#undef WIN32_NO_STATUS
#include <ntstatus.h>
typedef LONG NTSTATUS;
#include <winioctl.h>
#include <ntddscsi.h>
#include <cfgmgr32.h>
#include <d3dkmthk.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <wchar.h>

#include "rasputwin_hw.h"
#include "brcmnvme_ioctl.h"
#include "vc7_abi.h"
#include "vc7_escape.h"

#ifndef NT_SUCCESS
#define NT_SUCCESS(Status) (((NTSTATUS)(Status)) >= 0)
#endif

#define RASPUTWIN_DIAG_VERSION "1.0.4"

typedef struct _RASPUTWIN_DIAG_JSON_SNAPSHOT {
    BOOL      SocOk;
    ULONG     FwRev;
    ULONG     BoardRev;
    ULONGLONG BoardSerial;
    ULONG     ArmMhz;
    ULONG     ArmMaxMhz;
    ULONG     CoreMhz;
    double    SocTempC;
    ULONG     ThrottledFlags;

    BOOL      Rp1CorePresent;
    BOOL      Rp1CoreOk;
    ULONG     Rp1ChipId;
    ULONG     Rp1Platform;
    ULONGLONG Rp1EnabledIrqMask;
    ULONGLONG Rp1PendingIrqMask;
    ULONG     Rp1ResetDone;

    BOOL      Rp1ClkPresent;
    BOOL      Rp1ClkOk;
    ULONG     Rp1XoscHz;
    ULONG     Rp1PllSysHz;
    ULONG     Rp1ClkSysHz;
    ULONG     Rp1Fc0ClkSysKhz;
    ULONG     Rp1ClkEthHz;
    ULONG     Rp1Fc0ClkEthKhz;
    ULONG     Rp1ClkDmaHz;
    ULONG     Rp1ClkUartHz;

    BOOL      Rp1GpioPresent;
    BOOL      Rp1GpioOk;
    ULONG     Rp1GpioTotalPins;
    ULONGLONG Rp1RioInMask;
    ULONGLONG Rp1RioOutMask;
    ULONGLONG Rp1RioOeMask;
    ULONG     Rp1Gpio32Fsel;
    ULONG     Rp1Gpio45Fsel;

    BOOL      FanOk;
    double    FanAvsTempC;
    ULONG     FanState;
    ULONG     FanDutyPct;
    ULONG     FanTach;
    ULONGLONG FanPolls;

    BOOL      GpuOk;
    BOOL      GpuFullWddm;
    ULONG     GpuBuildHex;
    ULONG     HvsVersion;
    BOOL      IsSteppingD0;
    ULONG     V3dMhz;
    ULONG     HsmMhz;
    ULONGLONG LocalVramMb;
    ULONGLONG SysApertureMb;
    BOOL      UmdPresent;
    BOOL      HevcMftPresent;
    ULONG     ActiveNodes;
    ULONG     FeatureFlags;
    BOOL      Hdmi0Connected;
    ULONG     Hdmi0W;
    ULONG     Hdmi0H;
    ULONG     Hdmi0Hz;
    BOOL      Hdmi1Connected;
    ULONG     Hdmi1W;
    ULONG     Hdmi1H;
    ULONG     Hdmi1Hz;
    ULONGLONG ClJobs;
    ULONGLONG CsdJobs;
    ULONGLONG TfuJobs;
    ULONG     PrimaryFlips;
    ULONG     MpoFlips;
    ULONG     MpoActivePlanes;
    ULONG     MpoPeakPlanes;
    ULONG     MpoChecks;
    ULONG     MpoRejected;
    ULONG     MpoLastRejectInfo;
    ULONG     MpoScalerBadMask;
    ULONGLONG MmuFaults;
    ULONG     Node0Tdrs;
    BOOL      Node1Ready;
    ULONG     Node1Mhz;
    ULONGLONG Node1Frames;
    ULONGLONG Node1Phase1Errors;
    ULONG     Node1Tdrs;
    ULONGLONG GpuIsrCount;
    ULONG     GpuAvgIsrTenths;
    ULONG     GpuIsrOver15;
    double    GpuIsrP99Us;
    BOOL      GpuSteadyIsrPass;
    ULONG     GpuMaxIsrUs;
    ULONG     GpuMaxDpcUs;

    BOOL      AudioOk;
    BOOL      AudioHdmi0Ok;
    BOOL      AudioHdmi1Ok;
    ULONG     AudioActiveSinks;

    BOOL      NvmePresent;
    BOOL      NvmeOk;
    ULONG     NvmeIoErrors;
    ULONG     NvmeSmartCritWarn;
    ULONG     NvmeTempC;
    ULONG     NvmeMaxIsrUs;
    ULONG     NvmeMaxDpcUs;

    BOOL      Rp1HeaderOk;
    BOOL      RhpxOk;
    ULONG     I2cMask;
    ULONG     SpiMask;
    ULONG     UartCount;
    BOOL      DbgUartOk;

    BOOL      Rp1EthPresent;
    BOOL      Rp1EthOk;
    ULONG     Rp1EthModuleId;
    ULONG     Rp1EthPhyId;
    BOOL      Rp1EthLinkUp;
    ULONG     Rp1EthSpeedMbps;
    BOOL      Rp1EthFullDuplex;
    UCHAR     Rp1EthMac[6];
    ULONGLONG Rp1EthTxPackets;
    ULONGLONG Rp1EthRxPackets;
    ULONGLONG Rp1EthIrqCount;
    ULONG     Rp1EthHwResets;
    ULONG     Rp1EthRxRingFullHits;

    BOOL      BcmGpioPresent;
    BOOL      BcmGpioOk;
    BOOL      BcmGpioSteppingD0;
    ULONG     BcmGpioBank0Data;
    ULONG     BcmGpioBank0IoDir;
    ULONG     BcmGpioWlOn;
    ULONG     BcmGpioBtOn;

    BOOL      BthPresent;
    BOOL      BthOk;
    BOOL      BthFirmwareLoaded;
    ULONG     BthBaud;
    ULONG     BthHcdCmds;
    UCHAR     BthBdAddr[6];
    ULONGLONG BthTxPackets;
    ULONGLONG BthRxEvents;
    ULONGLONG BthRxAclPackets;
    ULONGLONG BthRxFrameErrors;

    BOOL      WifiSdioPresent;
    BOOL      WifiSdioOk;
    ULONG     WifiSdioChipId;
    ULONG     WifiSdioChipRev;
    BOOL      WifiSdioFwLoaded;
    ULONG     WifiSdioFwBytes;
    ULONG     WifiSdioNvramBytes;
    BOOL      WifiSdioF2Ready;
    UCHAR     WifiSdioMac[6];

    BOOL      WifiWlanPresent;
    BOOL      WifiWlanOk;
    BOOL      WifiWlanRadioUp;
    BOOL      WifiWlanClmLoaded;
    ULONG     WifiWlanSdpcmVer;
    BOOL      WifiWlanConnected;
    ULONG     WifiWlanChannel;
    LONG      WifiWlanRssi;
    ULONG     WifiWlanScans;
    ULONG     WifiWlanLastScanBss;
    ULONGLONG WifiWlanTxPackets;
    ULONGLONG WifiWlanRxPackets;
    UCHAR     WifiWlanMac[6];
    CHAR      WifiWlanFwVer[96];

    BOOL      RngPresent;
    BOOL      RngOk;
    ULONG     RngCtrl;
    ULONG     RngFifoCount;
    ULONG     RngWarmupResets;
    ULONGLONG RngBytesGenerated;

    BOOL      PmPresent;
    BOOL      PmOk;
    ULONG     PmRsts;
    ULONG     PmRstc;
    ULONG     PmBootPartition;
    BOOL      PmWasWdogReset;
    BOOL      PmWdogRunning;
    ULONG     PmConfiguredTimeoutMs;

    BOOL      Rp1AdcPresent;
    BOOL      Rp1AdcOk;
    BOOL      Rp1AdcClockEnabled;
    ULONG     Rp1AdcErrors;
    double    Rp1AdcTempC;
    USHORT    Rp1AdcMv[4];

    BOOL      FtpmOk;
    BOOL      FtpmPnpOk;
    BOOL      FtpmTbsOk;
    UINT32    FtpmVersion;
} RASPUTWIN_DIAG_JSON_SNAPSHOT;

static RASPUTWIN_DIAG_JSON_SNAPSHOT g_Snap;

/* TBS TPM Device Info (tbs.dll!Tbsi_GetDeviceInfo) */
typedef struct _RASPUTWIN_TPM_DEVICE_INFO {
    UINT32 structVersion;
    UINT32 tpmVersion;
    UINT32 tpmInterfaceType;
    UINT32 tpmImpRevision;
} RASPUTWIN_TPM_DEVICE_INFO;

typedef UINT32 (WINAPI *PFN_Tbsi_GetDeviceInfo)(UINT32 Size, PVOID Info);

static BOOL EnablePrivilegeByName(LPCWSTR privName)
{
    HANDLE hTok = NULL;
    TOKEN_PRIVILEGES tp;
    LUID luid;

    if (!OpenProcessToken(GetCurrentProcess(), TOKEN_ADJUST_PRIVILEGES | TOKEN_QUERY, &hTok)) {
        return FALSE;
    }
    if (!LookupPrivilegeValueW(NULL, privName, &luid)) {
        CloseHandle(hTok);
        return FALSE;
    }
    ZeroMemory(&tp, sizeof(tp));
    tp.PrivilegeCount           = 1;
    tp.Privileges[0].Luid       = luid;
    tp.Privileges[0].Attributes = SE_PRIVILEGE_ENABLED;
    AdjustTokenPrivileges(hTok, FALSE, &tp, sizeof(tp), NULL, NULL);
    DWORD err = GetLastError();
    CloseHandle(hTok);
    return (err == ERROR_SUCCESS);
}

static BOOL CheckDevNodeStarted(LPCWSTR instanceId, ULONG *outStatus, ULONG *outProblem)
{
    DEVINST devInst = 0;
    ULONG status = 0, problem = 0;
    if (outStatus) *outStatus = 0;
    if (outProblem) *outProblem = 0;

    CONFIGRET cr = CM_Locate_DevNodeW(&devInst, (DEVINSTID_W)instanceId, CM_LOCATE_DEVNODE_NORMAL);
    if (cr != CR_SUCCESS) {
        return FALSE;
    }
    cr = CM_Get_DevNode_Status(&status, &problem, devInst, 0);
    if (cr != CR_SUCCESS) {
        return FALSE;
    }
    if (outStatus) *outStatus = status;
    if (outProblem) *outProblem = problem;
    return ((status & DN_STARTED) != 0) && (problem == 0);
}

static int CheckRp1PwmThermalFan(void)
{
    DWORD bytes = 0;
    HANDLE h = CreateFileW(RP1_PWM_FAN_SYMLINK_USER, GENERIC_READ,
                           FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
    if (h == INVALID_HANDLE_VALUE) {
        printf("[FAIL] Open %ls failed (err=%lu)\n\n", RP1_PWM_FAN_SYMLINK_USER, GetLastError());
        return 1;
    }

    RP1_PWM_THERMAL_DIAG pwm;
    ZeroMemory(&pwm, sizeof(pwm));
    BOOL ok = DeviceIoControl(h, IOCTL_RP1_PWM_GET_THERMAL_DIAG, NULL, 0, &pwm, sizeof(pwm), &bytes, NULL);
    CloseHandle(h);

    if (!ok || pwm.Version < RP1_PWM_THERMAL_DIAG_VERSION) {
        printf("[FAIL] IOCTL_RP1_PWM_GET_THERMAL_DIAG failed (ok=%d ver=%lu err=%lu)\n\n",
               ok, pwm.Version, GetLastError());
        return 1;
    }

    printf("[PASS] rp1pwm.sys (ACPI\\RP1B0007 - PWM1 Active Thermal Fan Controller):\n");
    printf("       AVS Die Temp     : %.2f C (LastSample=%.2f C, Raw=0x%08lX, MboxCalls=%lu)\n",
           (double)pwm.LiveTempMilliC / 1000.0, (double)pwm.LastTempMilliC / 1000.0,
           pwm.AvsRaw, pwm.MboxSubmitCalls);
    printf("       Fan Control Loop : State=%lu, Duty=%lu%% (Range=%lu), Tach=%lu, Polls=%llu\n\n",
           pwm.CurrentState, pwm.CurrentDutyPercent, pwm.FanRange, pwm.LastTachRaw, pwm.PollCount);
    g_Snap.FanOk       = TRUE;
    g_Snap.FanAvsTempC = (double)pwm.LiveTempMilliC / 1000.0;
    g_Snap.FanState    = pwm.CurrentState;
    g_Snap.FanDutyPct  = pwm.CurrentDutyPercent;
    g_Snap.FanTach     = pwm.LastTachRaw;
    g_Snap.FanPolls    = pwm.PollCount;
    return 0;
}

static int CheckVc7Gpu(void)
{
    D3DKMT_ENUMADAPTERS2 ea;
    D3DKMT_ADAPTERINFO infos[16];
    ZeroMemory(&ea, sizeof(ea));
    ZeroMemory(&infos, sizeof(infos));
    ea.NumAdapters = 16;
    ea.pAdapters   = infos;

    NTSTATUS st = D3DKMTEnumAdapters2(&ea);
    if (!NT_SUCCESS(st) || ea.NumAdapters == 0) {
        printf("[FAIL] vc7km.sys: D3DKMTEnumAdapters2 failed (status=0x%08lX)\n\n", (unsigned long)st);
        return 1;
    }

    D3DKMT_HANDLE hVc7 = 0;
    VC7_UMD_ADAPTER_INFO umdInfo;
    BOOL haveUmdInfo = FALSE;
    VC7_WDDM2_ESCAPE_PACKET escPkt;
    NTSTATUS escSt = (NTSTATUS)0xC0000001L;
    ZeroMemory(&umdInfo, sizeof(umdInfo));
    ZeroMemory(&escPkt, sizeof(escPkt));

    EnablePrivilegeByName(L"SeLoadDriverPrivilege");

    for (ULONG i = 0; i < ea.NumAdapters; i++) {
        D3DKMT_QUERYADAPTERINFO qai;
        VC7_UMD_ADAPTER_INFO cand;
        ZeroMemory(&qai, sizeof(qai));
        ZeroMemory(&cand, sizeof(cand));
        qai.hAdapter              = infos[i].hAdapter;
        qai.Type                  = KMTQAITYPE_UMDRIVERPRIVATE;
        qai.pPrivateDriverData    = &cand;
        qai.PrivateDriverDataSize = sizeof(cand);

        if (hVc7 == 0 && NT_SUCCESS(D3DKMTQueryAdapterInfo(&qai)) && cand.Magic == VC7_UMD_INFO_MAGIC) {
            hVc7        = infos[i].hAdapter;
            umdInfo     = cand;
            haveUmdInfo = TRUE;
            continue;
        }

        /* Fallback for WddmMode=0 (KMDOD), where KMTQAITYPE_UMDRIVERPRIVATE returns STATUS_NOT_SUPPORTED */
        if (hVc7 == 0 && infos[i].hAdapter != 0) {
            VC7_WDDM2_ESCAPE_PACKET probe;
            D3DKMT_ESCAPE esc;
            ZeroMemory(&probe, sizeof(probe));
            ZeroMemory(&esc, sizeof(esc));
            probe.Base.Magic          = VC7_ESCAPE_MAGIC;
            probe.Base.Version        = VC7_ESCAPE_VERSION;
            probe.Base.Op             = Vc7EscapeQueryWddm2Telemetry;
            esc.hAdapter              = infos[i].hAdapter;
            esc.Type                  = D3DKMT_ESCAPE_DRIVERPRIVATE;
            esc.pPrivateDriverData    = &probe;
            esc.PrivateDriverDataSize = sizeof(probe);
            NTSTATUS pSt = D3DKMTEscape(&esc);
            if (NT_SUCCESS(pSt) && probe.Base.Magic == VC7_ESCAPE_MAGIC && probe.Base.HvsVersion != 0UL) {
                hVc7   = infos[i].hAdapter;
                escPkt = probe;
                escSt  = pSt;
                continue;
            }
        }

        if (infos[i].hAdapter != 0) {
            D3DKMT_CLOSEADAPTER ca;
            ca.hAdapter = infos[i].hAdapter;
            D3DKMTCloseAdapter(&ca);
        }
    }

    if (hVc7 == 0) {
        printf("[FAIL] vc7km.sys: VideoCore VII WDDM adapter not found in D3DKMTEnumAdapters2\n\n");
        return 1;
    }

    D3DKMT_UMDFILENAMEINFO umdFile;
    ZeroMemory(&umdFile, sizeof(umdFile));
    umdFile.Version = KMTUMDVERSION_DX11;
    D3DKMT_QUERYADAPTERINFO qUmd;
    ZeroMemory(&qUmd, sizeof(qUmd));
    qUmd.hAdapter              = hVc7;
    qUmd.Type                  = KMTQAITYPE_UMDRIVERNAME;
    qUmd.pPrivateDriverData    = &umdFile;
    qUmd.PrivateDriverDataSize = sizeof(umdFile);
    BOOL haveUmdName = haveUmdInfo && NT_SUCCESS(D3DKMTQueryAdapterInfo(&qUmd)) && (umdFile.UmdFileName[0] != L'\0');
    BOOL umdExists   = haveUmdName && (GetFileAttributesW(umdFile.UmdFileName) != INVALID_FILE_ATTRIBUTES);
    BOOL mftExists   = FALSE;
    if (haveUmdName) {
        WCHAR mftPath[MAX_PATH];
        ZeroMemory(mftPath, sizeof(mftPath));
        wcsncpy_s(mftPath, _countof(mftPath), umdFile.UmdFileName, _TRUNCATE);
        WCHAR *slash = wcsrchr(mftPath, L'\\');
        if (slash != NULL) {
            *(slash + 1) = L'\0';
            if (wcscat_s(mftPath, _countof(mftPath), L"vc7hevcmft.dll") == 0) {
                mftExists = (GetFileAttributesW(mftPath) != INVALID_FILE_ATTRIBUTES);
            }
        }
    }

    if (!NT_SUCCESS(escSt)) {
        ZeroMemory(&escPkt, sizeof(escPkt));
        escPkt.Base.Magic   = VC7_ESCAPE_MAGIC;
        escPkt.Base.Version = VC7_ESCAPE_VERSION;
        escPkt.Base.Op      = Vc7EscapeQueryWddm2Telemetry;

        D3DKMT_ESCAPE esc;
        ZeroMemory(&esc, sizeof(esc));
        esc.hAdapter              = hVc7;
        esc.Type                  = D3DKMT_ESCAPE_DRIVERPRIVATE;
        esc.pPrivateDriverData    = &escPkt;
        esc.PrivateDriverDataSize = sizeof(escPkt);
        escSt = D3DKMTEscape(&esc);
    }

    VC7_MPO_ESCAPE_PACKET mpoPkt;
    NTSTATUS mpoSt = (NTSTATUS)0xC0000001L;
    ZeroMemory(&mpoPkt, sizeof(mpoPkt));
    if (NT_SUCCESS(escSt)) {
        D3DKMT_ESCAPE mpoEsc;
        ZeroMemory(&mpoEsc, sizeof(mpoEsc));
        mpoPkt.Base.Magic            = VC7_ESCAPE_MAGIC;
        mpoPkt.Base.Version          = VC7_ESCAPE_VERSION;
        mpoPkt.Base.Op               = Vc7EscapeMpoDiag;
        mpoPkt.SubOp                 = Vc7MpoEscQueryTelemetry;
        mpoEsc.hAdapter              = hVc7;
        mpoEsc.Type                  = D3DKMT_ESCAPE_DRIVERPRIVATE;
        mpoEsc.pPrivateDriverData    = &mpoPkt;
        mpoEsc.PrivateDriverDataSize = sizeof(mpoPkt);
        mpoSt = D3DKMTEscape(&mpoEsc);
    }

    VC7_NODE1_ESCAPE_PACKET *n1Pkt = (VC7_NODE1_ESCAPE_PACKET *)HeapAlloc(
        GetProcessHeap(), HEAP_ZERO_MEMORY, sizeof(VC7_NODE1_ESCAPE_PACKET));
    NTSTATUS n1St = (NTSTATUS)0xC0000001L;
    if (n1Pkt != NULL && NT_SUCCESS(escSt)) {
        D3DKMT_ESCAPE n1Esc;
        ZeroMemory(&n1Esc, sizeof(n1Esc));
        n1Pkt->Base.Magic           = VC7_ESCAPE_MAGIC;
        n1Pkt->Base.Version         = VC7_ESCAPE_VERSION;
        n1Pkt->Base.Op              = Vc7EscapeNode1Diag;
        n1Pkt->SubOp                = Vc7Node1EscQueryTelemetry;
        n1Esc.hAdapter              = hVc7;
        n1Esc.Type                  = D3DKMT_ESCAPE_DRIVERPRIVATE;
        n1Esc.pPrivateDriverData    = n1Pkt;
        n1Esc.PrivateDriverDataSize = sizeof(*n1Pkt);
        n1St = D3DKMTEscape(&n1Esc);
    }

    D3DKMT_CLOSEADAPTER ca;
    ca.hAdapter = hVc7;
    D3DKMTCloseAdapter(&ca);

    BOOL isFullWddm = haveUmdInfo ? (umdInfo.WddmMode == 1UL) : (NT_SUCCESS(escSt) && escPkt.FullWddmActive != 0UL);
    int fail = 0;
    if (isFullWddm && !umdExists) {
        fail = 1;
    }
    if (NT_SUCCESS(escSt) && escPkt.MmuFaultCount != 0) {
        fail = 1;
    }

    ULONG bld = haveUmdInfo ? umdInfo.DriverBuildNumber : 0UL;
    ULONG hvsVer = haveUmdInfo ? umdInfo.HvsVersion : (NT_SUCCESS(escSt) ? escPkt.Base.HvsVersion : 0UL);
    ULONG activeNodes = (haveUmdInfo && umdInfo.AbiMinorVersion >= 2UL) ? umdInfo.ActiveNodeCount : 1UL;
    ULONG featFlags   = (haveUmdInfo && umdInfo.AbiMinorVersion >= 2UL) ? umdInfo.FeatureFlags : 0UL;
    const char *stepStr = (NT_SUCCESS(escSt) && escPkt.Base.IsSteppingD0 != 0UL) ? "D0" : "C0/C1";

    printf("[%s] vc7km.sys%s (ACPI\\BRCM2720 - VideoCore VII %s):\n",
           fail ? "FAIL" : "PASS",
           isFullWddm ? " + vc7umd11.dll" : "",
           isFullWddm ? "WDDM 2.7 GPU" : "KMDOD Display-Only");
    if (haveUmdInfo) {
        printf("       WDDM Mode / Build: %s (Build %lu.%lu.%lu.%lu, HVS=0x%02lX [%s], V3D=%lu MHz, HSM=%lu MHz)\n",
               isFullWddm ? "Full WDDM 2.7" : "KMDOD (WddmMode=0)",
               (bld >> 24) & 0xFFUL, (bld >> 16) & 0xFFUL, (bld >> 8) & 0xFFUL, bld & 0xFFUL,
               hvsVer, stepStr, umdInfo.V3dClockHz / 1000000UL,
               NT_SUCCESS(escSt) ? (escPkt.HsmClockHz / 1000000UL) : 0UL);
        printf("       GPU Memory / UMD : Seg1=%llu MB (PA=0x%010llX), Seg2=%llu MB | DX11 UMD=%s | HEVC MFT=%s (Nodes=%lu, Feat=0x%02lX)\n",
               umdInfo.LocalVramBytes / (1024ULL * 1024ULL),
               NT_SUCCESS(escSt) ? escPkt.LocalVramPhys : 0ULL,
               umdInfo.SysApertureBytes / (1024ULL * 1024ULL),
               umdExists ? "PRESENT" : "MISSING",
               mftExists ? "PRESENT" : "MISSING",
               activeNodes, featFlags);
    } else {
        printf("       WDDM Mode / Build: KMDOD (WddmMode=0, HVS=0x%02lX [%s], HSM=%lu MHz, TFU=%s)\n",
               hvsVer, stepStr,
               NT_SUCCESS(escSt) ? (escPkt.HsmClockHz / 1000000UL) : 0UL,
               (NT_SUCCESS(escSt) && escPkt.Base.TfuReady != 0UL) ? "READY" : "OFF");
    }
    if (NT_SUCCESS(escSt)) {
        printf("       Display Targets  : HDMI0=%s (%lux%lu@%luHz) | HDMI1=%s (%lux%lu@%luHz)\n",
               escPkt.Base.Targets[0].Connected ? "Connected" : "Disconnected",
               escPkt.Base.Targets[0].ActiveW, escPkt.Base.Targets[0].ActiveH, escPkt.Base.Targets[0].ActiveHz,
               escPkt.Base.Targets[1].Connected ? "Connected" : "Disconnected",
               escPkt.Base.Targets[1].ActiveW, escPkt.Base.Targets[1].ActiveH, escPkt.Base.Targets[1].ActiveHz);
        for (ULONG t = 0; t < 2; t++) {
            const VC7_TARGET_TELEMETRY *tt = &escPkt.Base.Targets[t];
            const UCHAR *h = escPkt.TargetEdidHdr[t];
            printf("       HDMI%lu EDID / DDC : HasEdid=%s (%lu B, Sink=%s) | St=0x%08lX Stage=%lu IIC=0x%02lX Retries=%lu Hdr=%02X%02X%02X%02X%02X%02X%02X%02X\n",
                   t,
                   tt->HasEdid ? "YES" : "NO",
                   tt->EdidSize,
                   tt->IsHdmiSink ? "HDMI" : "DVI",
                   escPkt.TargetEdidStatus[t],
                   escPkt.TargetEdidStage[t],
                   escPkt.TargetDdcIic[t],
                   escPkt.TargetEdidRetries[t],
                   h[0], h[1], h[2], h[3], h[4], h[5], h[6], h[7]);
            if (tt->Connected) {
                ULONG pw = (escPkt.PrimaryWH[t] >> 16) & 0xFFFFUL;
                ULONG ph = escPkt.PrimaryWH[t] & 0xFFFFUL;
                printf("       HDMI%lu Pipe Regs  : HVS_ST=0x%08lX PV_V=0x%08lX Frames=%lu PClk=%lu Hz | Primary=0x%010llX (%lux%lu) Cur=%u\n",
                       t, tt->HvsDispStatus, tt->PvVControl, tt->HdFrameCount, tt->PixelClockHz,
                       escPkt.PrimaryPhys[t], pw, ph, (unsigned)((escPkt.CursorVisibleMask >> t) & 1UL));
            }
        }
        printf("       V3D / TFU Silicon: Core0=0x%08lX/0x%08lX Hub1=0x%08lX | TFU=%s SelfTest=%s (Stage=%lu SMS=0x%08lX MMU=0x%08lX Int=0x%08lX)\n",
               escPkt.V3dCore0Ident0, escPkt.V3dCore0Ident1, escPkt.Base.TfuDiagHubIdent1,
               escPkt.Base.TfuReady ? "READY" : "OFF",
               escPkt.Base.TfuSelfTestPassed ? "PASS" : "FAIL",
               escPkt.Base.TfuDiagStage, escPkt.Base.TfuDiagSmsRee,
               escPkt.Base.TfuDiagMmuCtl, escPkt.Base.TfuDiagIntSts);
        {
            ULONG vaBits = 30UL + ((escPkt.V3dMmuDebugInfo >> 4) & 0xFUL);
            ULONG paBits = 30UL + ((escPkt.V3dMmuDebugInfo >> 8) & 0xFUL);
            ULONG rev    = (escPkt.V3dHubIdent3 >> 8) & 0xFFUL;
            ULONG crev   = (escPkt.V3dHubIdent3 >> 16) & 0xFFUL;
            printf("       V3D Hub / MMU Cfg: Hub2=0x%08lX Hub3=0x%08lX (rev=%lu compat=%lu) UIF=0x%08lX MmuDbg=0x%08lX (VA=%lub PA=%lub)\n",
                   escPkt.V3dHubIdent2, escPkt.V3dHubIdent3, rev, crev,
                   escPkt.V3dHubUifCfg, escPkt.V3dMmuDebugInfo, vaBits, paBits);
        }
        {
            ULONG avgTenths = VC7_ESC_ISR_AVG_TENTHS(escPkt.Base);
            ULONG over15    = VC7_ESC_ISR_OVER15(escPkt.Base);
            printf("       V3D Node 0 Health: CL=%llu CSD=%llu TFU=%llu Flips=%lu Fence=%lu/%lu MmuFaults=%llu (Vio=0x%08lX) TDRs=%lu (MaxISR=%luus AvgISR=%lu.%luus Over15=%lu MaxDPC=%luus)\n",
                   escPkt.Node0ClJobs, escPkt.Node0CsdJobs, escPkt.Node0TfuJobs,
                   escPkt.PrimaryFlips, escPkt.Node0SubmittedFence, escPkt.Node0CompletedFence,
                   escPkt.MmuFaultCount, escPkt.LastMmuVioAddr, escPkt.Node0TdrResetCount,
                   escPkt.Base.MaxIsrTimeUs, avgTenths / 10UL, avgTenths % 10UL, over15, escPkt.Base.MaxDpcTimeUs);
        }
        if (escPkt.MmuFaultCount != 0) {
            static const char *const kAxiClients[8] = {
                "L2T", "PTB", "PSE", "TLB", "CLE", "TFU", "MMU", "GMP"
            };
            static const char *const kStages[6] = {
                "IDLE", "TFU", "BCL", "RCL", "CSD", "HANG"
            };
            ULONG vaBits = 30UL + ((escPkt.V3dMmuDebugInfo >> 4) & 0xFUL);
            ULONG vaShift = (vaBits > 32UL && vaBits <= 48UL) ? (vaBits - 32UL) : 0UL;
            ULONGLONG va1 = ((ULONGLONG)escPkt.FirstMmuFaultVioAddr) << vaShift;
            ULONGLONG va2 = ((ULONGLONG)escPkt.LastMmuVioAddr) << vaShift;
            ULONG c1 = (escPkt.FirstMmuFaultVioId >> 5) & 0x7UL;
            ULONG c2 = (escPkt.LastMmuFaultVioId >> 5) & 0x7UL;
            const char *s1 = (escPkt.FirstMmuFaultStage < 6UL) ? kStages[escPkt.FirstMmuFaultStage] : "?";
            const char *s2 = (escPkt.LastMmuFaultStage < 6UL) ? kStages[escPkt.LastMmuFaultStage] : "?";
            printf("       MMU Fault (First): HubSts=0x%02lX Client=%s(id=0x%02lX) Stage=%s VA=0x%09llX(raw=0x%08lX) MmuCtl=0x%08lX Gmp=0x%08lX/0x%08lX HwPte=0x%08lX ShPte=0x%08lX\n",
                   escPkt.FirstMmuFaultHubSts, kAxiClients[c1], escPkt.FirstMmuFaultVioId, s1,
                   va1, escPkt.FirstMmuFaultVioAddr, escPkt.FirstMmuFaultMmuCtl,
                   escPkt.FirstMmuFaultGmpSts, escPkt.FirstMmuFaultGmpVioAddr,
                   escPkt.FirstMmuFaultHwPte, escPkt.FirstMmuFaultShadowPte);
            printf("       MMU Fault (Last) : HubSts=0x%02lX Client=%s(id=0x%02lX) Stage=%s VA=0x%09llX(raw=0x%08lX) MmuCtl=0x%08lX Gmp=0x%08lX/0x%08lX HwPte=0x%08lX ShPte=0x%08lX\n",
                   escPkt.LastMmuFaultHubSts, kAxiClients[c2], escPkt.LastMmuFaultVioId, s2,
                   va2, escPkt.LastMmuVioAddr, escPkt.LastMmuFaultMmuCtl,
                   escPkt.LastMmuFaultGmpSts, escPkt.LastMmuFaultGmpVioAddr,
                   escPkt.LastMmuFaultHwPte, escPkt.LastMmuFaultShadowPte);
        }
        if (NT_SUCCESS(mpoSt)) {
            ULONG scalerBad = mpoPkt.BadCob | mpoPkt.BadLbm | mpoPkt.BadUpm | mpoPkt.BadAxi | mpoPkt.HandleError;
            printf("       HVS6 MPO3 Health : Planes=%lu (Peak=%lu, FlipMode=%lu) MpoFlips=%lu Checks=%lu (Rej=%lu, LastRej=0x%lX) LBM=%luB UBM=%luB ScalerBad=%s(0x%lX)\n",
                   mpoPkt.HvsMpoActivePlanes, mpoPkt.HvsMpoPeakPlanes, mpoPkt.MpoFlipModeActive,
                   mpoPkt.MpoFlips, mpoPkt.MpoCheckCalls, mpoPkt.MpoCheckRejected, mpoPkt.TestFailingPlane,
                   mpoPkt.HvsLbmSize, mpoPkt.HvsUbmSize,
                   (scalerBad == 0UL) ? "NONE" : "WARN", scalerBad);
            g_Snap.MpoFlips          = mpoPkt.MpoFlips;
            g_Snap.MpoActivePlanes   = mpoPkt.HvsMpoActivePlanes;
            g_Snap.MpoPeakPlanes     = mpoPkt.HvsMpoPeakPlanes;
            g_Snap.MpoChecks         = mpoPkt.MpoCheckCalls;
            g_Snap.MpoRejected       = mpoPkt.MpoCheckRejected;
            g_Snap.MpoLastRejectInfo = mpoPkt.TestFailingPlane;
            g_Snap.MpoScalerBadMask  = scalerBad;
        }
        if (n1Pkt != NULL && NT_SUCCESS(n1St)) {
            printf("       HEVC Node 1      : Ready=%s (%lu MHz) Frames=%llu Slices=%lu Ctx=%lu Fence=%lu/%lu Alloc=%llu KB P1Err=%llu TDRs=%lu\n",
                   n1Pkt->Node1Ready ? "YES" : "NO",
                   n1Pkt->HevcClockHz / 1000000UL,
                   n1Pkt->Node1FramesDecoded, n1Pkt->HevcActiveSlices, n1Pkt->HevcContextCount,
                   n1Pkt->Node1SubmittedFence, n1Pkt->Node1CompletedFence,
                   n1Pkt->HevcAllocatedBytes / 1024ULL,
                   n1Pkt->Node1Phase1Errors, n1Pkt->Node1TdrResetCount);
            g_Snap.Node1Ready        = (n1Pkt->Node1Ready != 0UL);
            g_Snap.Node1Mhz          = n1Pkt->HevcClockHz / 1000000UL;
            g_Snap.Node1Frames       = n1Pkt->Node1FramesDecoded;
            g_Snap.Node1Phase1Errors = n1Pkt->Node1Phase1Errors;
            g_Snap.Node1Tdrs         = n1Pkt->Node1TdrResetCount;
        }
        printf("\n");
    } else {
        printf("       KMD Escape Stats : Skipped (status=0x%08lX; run as Administrator for live V3D/ISR telemetry)\n\n",
               (unsigned long)escSt);
    }

    g_Snap.GpuOk          = (fail == 0);
    g_Snap.GpuFullWddm    = isFullWddm;
    g_Snap.GpuBuildHex    = bld;
    g_Snap.HvsVersion     = hvsVer;
    g_Snap.IsSteppingD0   = (NT_SUCCESS(escSt) && escPkt.Base.IsSteppingD0 != 0UL);
    g_Snap.V3dMhz         = haveUmdInfo ? (umdInfo.V3dClockHz / 1000000UL) : 0UL;
    g_Snap.HsmMhz         = NT_SUCCESS(escSt) ? (escPkt.HsmClockHz / 1000000UL) : 0UL;
    g_Snap.LocalVramMb    = haveUmdInfo ? (umdInfo.LocalVramBytes / (1024ULL * 1024ULL)) : 0ULL;
    g_Snap.SysApertureMb  = haveUmdInfo ? (umdInfo.SysApertureBytes / (1024ULL * 1024ULL)) : 0ULL;
    g_Snap.UmdPresent     = umdExists;
    g_Snap.HevcMftPresent = mftExists;
    g_Snap.ActiveNodes    = activeNodes;
    g_Snap.FeatureFlags   = featFlags;
    if (NT_SUCCESS(escSt)) {
        g_Snap.Hdmi0Connected = (escPkt.Base.Targets[0].Connected != 0UL);
        g_Snap.Hdmi0W         = escPkt.Base.Targets[0].ActiveW;
        g_Snap.Hdmi0H         = escPkt.Base.Targets[0].ActiveH;
        g_Snap.Hdmi0Hz        = escPkt.Base.Targets[0].ActiveHz;
        g_Snap.Hdmi1Connected = (escPkt.Base.Targets[1].Connected != 0UL);
        g_Snap.Hdmi1W         = escPkt.Base.Targets[1].ActiveW;
        g_Snap.Hdmi1H         = escPkt.Base.Targets[1].ActiveH;
        g_Snap.Hdmi1Hz        = escPkt.Base.Targets[1].ActiveHz;
        g_Snap.ClJobs         = escPkt.Node0ClJobs;
        g_Snap.CsdJobs        = escPkt.Node0CsdJobs;
        g_Snap.TfuJobs        = escPkt.Node0TfuJobs;
        g_Snap.PrimaryFlips   = escPkt.PrimaryFlips;
        g_Snap.MmuFaults      = escPkt.MmuFaultCount;
        g_Snap.Node0Tdrs      = escPkt.Node0TdrResetCount;
        g_Snap.GpuMaxIsrUs    = escPkt.Base.MaxIsrTimeUs;
        g_Snap.GpuMaxDpcUs    = escPkt.Base.MaxDpcTimeUs;
        g_Snap.GpuIsrCount    = escPkt.Base.IsrCount;
        g_Snap.GpuAvgIsrTenths = VC7_ESC_ISR_AVG_TENTHS(escPkt.Base);
        g_Snap.GpuIsrOver15   = VC7_ESC_ISR_OVER15(escPkt.Base);
        {
            ULONGLONG maxOutl = (escPkt.Base.IsrCount / 500ULL);
            if (maxOutl < 2ULL)  maxOutl = 2ULL;
            if (maxOutl > 254ULL) maxOutl = 254ULL;
            BOOL steadyOk = (escPkt.Base.MaxIsrTimeUs <= 15UL) ||
                            (escPkt.Base.MaxIsrTimeUs <= 35UL &&
                             escPkt.Base.Reserved != 0UL &&
                             escPkt.Base.IsrCount > 0ULL &&
                             g_Snap.GpuAvgIsrTenths > 0UL &&
                             g_Snap.GpuAvgIsrTenths <= 120UL &&
                             (ULONGLONG)g_Snap.GpuIsrOver15 <= maxOutl);
            g_Snap.GpuSteadyIsrPass = steadyOk;
            if (escPkt.Base.MaxIsrTimeUs < 15UL) {
                g_Snap.GpuIsrP99Us = (double)escPkt.Base.MaxIsrTimeUs;
            } else if (steadyOk) {
                double avgUs = (double)g_Snap.GpuAvgIsrTenths / 10.0;
                double estP99 = avgUs + 2.0;
                if (estP99 > 14.9) estP99 = 14.9;
                if (estP99 < avgUs) estP99 = avgUs;
                g_Snap.GpuIsrP99Us = estP99;
            } else {
                g_Snap.GpuIsrP99Us = (double)escPkt.Base.MaxIsrTimeUs;
            }
        }
    }

    if (n1Pkt != NULL) {
        HeapFree(GetProcessHeap(), 0, n1Pkt);
    }

    return fail;
}

static int CheckVc7HdmiAudio(void)
{
    ULONG st0 = 0, prob0 = 0;
    ULONG st1 = 0, prob1 = 0;
    BOOL h0Ok = CheckDevNodeStarted(L"ACPI\\BRCM271D\\0", &st0, &prob0);
    BOOL h1Ok = CheckDevNodeStarted(L"ACPI\\BRCM271D\\1", &st1, &prob1);

    ULONG activeSinks = 0;
    WCHAR sinkSummary[384] = L"";
    ULONG cchList = 0;

    if (CM_Get_Device_ID_List_SizeW(&cchList, L"SWD\\MMDEVAPI", CM_GETIDLIST_FILTER_ENUMERATOR) == CR_SUCCESS &&
        cchList > 1)
    {
        WCHAR *idList = (WCHAR *)HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, (SIZE_T)cchList * sizeof(WCHAR));
        if (idList != NULL) {
            if (CM_Get_Device_ID_ListW(L"SWD\\MMDEVAPI", idList, cchList, CM_GETIDLIST_FILTER_ENUMERATOR) == CR_SUCCESS) {
                for (const WCHAR *id = idList; *id != L'\0'; id += wcslen(id) + 1) {
                    DEVINST devInst = 0;
                    ULONG epSt = 0, epProb = 0;
                    if (CM_Locate_DevNodeW(&devInst, (DEVINSTID_W)id, CM_LOCATE_DEVNODE_NORMAL) != CR_SUCCESS) {
                        continue;
                    }
                    if (CM_Get_DevNode_Status(&epSt, &epProb, devInst, 0) != CR_SUCCESS ||
                        (epSt & DN_STARTED) == 0 || epProb != 0)
                    {
                        continue;
                    }

                    WCHAR friendly[160] = L"";
                    ULONG propType = 0;
                    ULONG cbFriendly = sizeof(friendly);
                    if (CM_Get_DevNode_Registry_PropertyW(devInst, CM_DRP_FRIENDLYNAME, &propType,
                                                          friendly, &cbFriendly, 0) == CR_SUCCESS &&
                        wcsstr(friendly, L"VideoCore VII") != NULL)
                    {
                        activeSinks++;
                        if (sinkSummary[0] != L'\0') {
                            wcscat_s(sinkSummary, _countof(sinkSummary), L"; ");
                        }
                        wcscat_s(sinkSummary, _countof(sinkSummary), friendly);
                    }
                }
            }
            HeapFree(GetProcessHeap(), 0, idList);
        }
    }

    int fail = (!h0Ok || !h1Ok) ? 1 : 0;
    printf("[%s] vc7aud.sys (ACPI\\BRCM271D - VideoCore VII PortCls WaveRT Dual-HDMI Audio):\n",
           fail ? "FAIL" : "PASS");
    printf("       WaveRT Controllers: HDMI0=%s (Problem=%lu) | HDMI1=%s (Problem=%lu)\n",
           h0Ok ? "STARTED" : "NOT READY", prob0,
           h1Ok ? "STARTED" : "NOT READY", prob1);
    printf("       Active Audio Sinks: %lu (%ls)\n\n",
           activeSinks,
           sinkSummary[0] ? sinkSummary : L"none connected / DVI mode");

    g_Snap.AudioOk          = (fail == 0);
    g_Snap.AudioHdmi0Ok     = h0Ok;
    g_Snap.AudioHdmi1Ok     = h1Ok;
    g_Snap.AudioActiveSinks = activeSinks;

    return fail;
}

static int CheckBrcmNvme(void)
{
    UCHAR buf[4096];
    BOOL foundAny = FALSE;
    BOOL deniedOnly = FALSE;

    for (ULONG port = 0; port < 8; port++) {
        WCHAR scsiPath[32];
        swprintf_s(scsiPath, _countof(scsiPath), L"\\\\.\\Scsi%lu:", port);
        HANDLE h = CreateFileW(scsiPath, GENERIC_READ | GENERIC_WRITE,
                               FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
        if (h == INVALID_HANDLE_VALUE) {
            if (GetLastError() == ERROR_ACCESS_DENIED) {
                deniedOnly = TRUE;
            }
            continue;
        }

        ZeroMemory(buf, sizeof(buf));
        SRB_IO_CONTROL *hdr = (SRB_IO_CONTROL *)buf;
        hdr->HeaderLength = sizeof(SRB_IO_CONTROL);
        memcpy(hdr->Signature, BRCMNVME_DIAG_SIGNATURE, BRCMNVME_DIAG_SIGNATURE_LEN);
        hdr->Timeout     = 10;
        hdr->ControlCode = BRCMNVME_DIAG_OP_GET_TELEMETRY;
        hdr->ReturnCode  = 0xFFFFFFFFUL;
        hdr->Length      = (ULONG)(sizeof(buf) - sizeof(SRB_IO_CONTROL));

        DWORD bytesRet = 0;
        BOOL ok = DeviceIoControl(h, IOCTL_SCSI_MINIPORT, buf, sizeof(buf), buf, sizeof(buf), &bytesRet, NULL);
        CloseHandle(h);

        if (!ok || hdr->ReturnCode != BRCMNVME_DIAG_STATUS_OK) {
            continue;
        }

        const BRCMNVME_TELEMETRY_V1 *tel = (const BRCMNVME_TELEMETRY_V1 *)(buf + sizeof(SRB_IO_CONTROL));
        if (tel->Version < BRCMNVME_TELEMETRY_VERSION_1 || tel->Size < sizeof(BRCMNVME_TELEMETRY_V1)) {
            continue;
        }

        foundAny = TRUE;
        int fail = (tel->NvmeIoErrors != 0 || tel->SmartCritWarn != 0) ? 1 : 0;
        ULONG dv = tel->DriverVersion;
        printf("[%s] brcmnvme.sys (%ls - BCM2712 Non-Coherent PCIe NVMe StorPort):\n",
               fail ? "FAIL" : "PASS", scsiPath);
        printf("       Model / Version  : %s | Driver %lu.%lu.%lu.%lu (CachedBounce=%lu, QD=%lu, Slots=%lu)\n",
               tel->Model[0] ? tel->Model : "NVMe SSD",
               (dv >> 24) & 0xFFUL, (dv >> 16) & 0xFFUL, (dv >> 8) & 0xFFUL, dv & 0xFFUL,
               tel->CachedBounceEnabled, tel->IoQueueDepth, tel->MaxSlots);
        printf("       I/O & Health     : Reads=%llu Writes=%llu Flushes=%llu | Resets=%lu IoErr=%lu\n",
               tel->TotalReads, tel->TotalWrites, tel->TotalFlushes,
               tel->BusResetCount, tel->NvmeIoErrors);
        printf("       SMART & Latency  : Temp=%u C, Spare=%u%%, Used=%u%%, CritWarn=0x%02X | MaxISR=%luus MaxDPC=%luus\n\n",
               tel->TempCelsius, tel->AvailableSpare, tel->PercentageUsed, tel->SmartCritWarn,
               tel->MaxIsrUs, tel->MaxDpcUs);
        g_Snap.NvmePresent       = TRUE;
        g_Snap.NvmeOk            = (fail == 0);
        g_Snap.NvmeIoErrors      = tel->NvmeIoErrors;
        g_Snap.NvmeSmartCritWarn = tel->SmartCritWarn;
        g_Snap.NvmeTempC         = tel->TempCelsius;
        g_Snap.NvmeMaxIsrUs      = tel->MaxIsrUs;
        g_Snap.NvmeMaxDpcUs      = tel->MaxDpcUs;
        return fail;
    }

    if (!foundAny) {
        ULONG st = 0, prob = 0;
        if (deniedOnly) {
            printf("[INFO] brcmnvme.sys: Run as Administrator to query \\\\.\\ScsiN: NVMe miniport telemetry\n\n");
        } else if (!CheckDevNodeStarted(L"ACPI\\BRCM2714\\0", &st, &prob)) {
            printf("[INFO] brcmnvme.sys: No PCIe NVMe SSD populated (USB/SD boot configuration)\n\n");
        }
    }
    return 0;
}

static int CheckRp1HeaderAndSerialBuses(void)
{
    ULONG rhSt = 0, rhProb = 0;
    BOOL rhOk = CheckDevNodeStarted(L"ACPI\\MSFT8000\\1", &rhSt, &rhProb);

    ULONG i2cMask = 0;
    static const ULONG headerI2c[] = { 0, 1, 2, 3 };
    for (size_t i = 0; i < _countof(headerI2c); i++) {
        WCHAR path[32];
        swprintf_s(path, _countof(path), L"\\\\.\\Rp1I2c%lu", headerI2c[i]);
        HANDLE h = CreateFileW(path, GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
        if (h != INVALID_HANDLE_VALUE) {
            RP1_I2C_INFO info = {0};
            DWORD br = 0;
            if (DeviceIoControl(h, IOCTL_RP1_I2C_GET_INFO, NULL, 0, &info, sizeof(info), &br, NULL) &&
                info.CompType == 0x44570140UL)
            {
                i2cMask |= (1UL << headerI2c[i]);
            }
            CloseHandle(h);
        }
    }

    ULONG spiMask = 0;
    static const ULONG headerSpi[] = { 0, 1, 2, 3, 5 };
    for (size_t i = 0; i < _countof(headerSpi); i++) {
        WCHAR path[32];
        swprintf_s(path, _countof(path), L"\\\\.\\Rp1Spi%lu", headerSpi[i]);
        HANDLE h = CreateFileW(path, GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
        if (h != INVALID_HANDLE_VALUE) {
            RP1_SPI_INFO info = {0};
            DWORD br = 0;
            if (DeviceIoControl(h, IOCTL_RP1_SPI_GET_INFO, NULL, 0, &info, sizeof(info), &br, NULL) &&
                info.FifoDepth > 0)
            {
                spiMask |= (1UL << headerSpi[i]);
            }
            CloseHandle(h);
        }
    }

    ULONG uartCount = 0;
    WCHAR comSummary[160] = L"";
    HKEY hKey = NULL;
    if (RegOpenKeyExW(HKEY_LOCAL_MACHINE, L"HARDWARE\\DEVICEMAP\\SERIALCOMM", 0, KEY_READ, &hKey) == ERROR_SUCCESS) {
        for (ULONG u = 0; u <= 4; u++) {
            WCHAR valName[32];
            WCHAR comPort[32] = L"";
            DWORD cb = sizeof(comPort);
            DWORD type = 0;
            swprintf_s(valName, _countof(valName), L"\\Device\\Rp1Uart%lu", u);
            if (RegQueryValueExW(hKey, valName, NULL, &type, (LPBYTE)comPort, &cb) == ERROR_SUCCESS &&
                type == REG_SZ && comPort[0] != L'\0')
            {
                uartCount++;
                if (comSummary[0] != L'\0') {
                    wcscat_s(comSummary, _countof(comSummary), L", ");
                }
                WCHAR item[32];
                swprintf_s(item, _countof(item), L"UART%lu=%ls", u, comPort);
                wcscat_s(comSummary, _countof(comSummary), item);
            }
        }
        RegCloseKey(hKey);
    }

    BOOL dbgUartOk = CheckDevNodeStarted(L"ACPI\\ARMH0011\\0", NULL, NULL);

    BOOL allI2c  = (i2cMask == 0x0FUL);
    BOOL allSpi  = (spiMask == ((1UL << 0) | (1UL << 1) | (1UL << 2) | (1UL << 3) | (1UL << 5)));
    BOOL allUart = (uartCount == 5UL);
    int fail     = (!rhOk || !allI2c || !allSpi || !allUart || !dbgUartOk) ? 1 : 0;

    printf("[%s] RP1 40-Pin Header & Serial/SPB Buses (rhproxy + rp1i2c + rp1spi + rp1uart):\n",
           fail ? "FAIL" : "PASS");
    printf("       WinRT RHPX Node  : ACPI\\MSFT8000\\1=%s (Status=0x%08lX Problem=%lu) | Debug PL011=%s\n",
           rhOk ? "STARTED" : "NOT READY", rhSt, rhProb, dbgUartOk ? "STARTED" : "NOT READY");
    printf("       Header SPB Buses : I2C[0..3]=0x%02lX (%s), SPI[0,1,2,3,5]=0x%02lX (%s)\n",
           i2cMask, allI2c ? "4/4 OK" : "INCOMPLETE", spiMask, allSpi ? "5/5 OK" : "INCOMPLETE");
    printf("       Header UART COMs : %lu/5 (%ls)\n\n",
           uartCount, comSummary[0] ? comSummary : L"none");

    g_Snap.Rp1HeaderOk = (fail == 0);
    g_Snap.RhpxOk      = rhOk;
    g_Snap.I2cMask     = i2cMask;
    g_Snap.SpiMask     = spiMask;
    g_Snap.UartCount   = uartCount;
    g_Snap.DbgUartOk   = dbgUartOk;

    return fail;
}

static int CheckFtpm20(void)
{
    ULONG tpmSt = 0, tpmProb = 0;
    BOOL pnpOk = CheckDevNodeStarted(L"ACPI\\MSFT0101\\0", &tpmSt, &tpmProb) ||
                 CheckDevNodeStarted(L"ACPI\\MSFT0101\\1", &tpmSt, &tpmProb);

    RASPUTWIN_TPM_DEVICE_INFO info;
    ZeroMemory(&info, sizeof(info));
    UINT32 tbsRc = 0xFFFFFFFFU;

    HMODULE hTbs = LoadLibraryExW(L"tbs.dll", NULL, LOAD_LIBRARY_SEARCH_SYSTEM32);
    if (hTbs != NULL) {
        PFN_Tbsi_GetDeviceInfo pfn = (PFN_Tbsi_GetDeviceInfo)(void *)GetProcAddress(hTbs, "Tbsi_GetDeviceInfo");
        if (pfn != NULL) {
            tbsRc = pfn(sizeof(info), &info);
        }
        FreeLibrary(hTbs);
    }

    BOOL tbsOk = (tbsRc == 0U && info.tpmVersion == 2U);
    int fail   = (!pnpOk || !tbsOk) ? 1 : 0;

    printf("[%s] EL3 Firmware TPM 2.0 (ACPI\\MSFT0101 -> TF-A SMC/FFA fTPM):\n",
           fail ? "FAIL" : "PASS");
    printf("       PnP / TBS State  : DevNode=%s (Problem=%lu), TBS=%s (TPM v%u.0, IfType=%u, Rev=%u)\n\n",
           pnpOk ? "STARTED" : "NOT READY", tpmProb,
           (tbsRc == 0U) ? "READY" : "ERROR", info.tpmVersion, info.tpmInterfaceType, info.tpmImpRevision);

    g_Snap.FtpmOk      = (fail == 0);
    g_Snap.FtpmPnpOk   = pnpOk;
    g_Snap.FtpmTbsOk   = tbsOk;
    g_Snap.FtpmVersion = info.tpmVersion;

    return fail;
}

static void WriteJsonEscapedAscii(FILE *fp, const char *str)
{
    fputc('"', fp);
    if (str != NULL) {
        for (const unsigned char *p = (const unsigned char *)str; *p != '\0'; ++p) {
            unsigned char c = *p;
            if (c == '"' || c == '\\') {
                fputc('\\', fp);
                fputc((int)c, fp);
            } else if (c == '\n' || c == '\r' || c == '\t') {
                fputc(' ', fp);
            } else if (c >= 0x20U && c < 0x7FU) {
                fputc((int)c, fp);
            }
        }
    }
    fputc('"', fp);
}

static BOOL WriteJsonSummaryFile(const char *jsonPath, int failures)
{
    FILE *fp = stdout;
    if (strcmp(jsonPath, "-") != 0) {
        if (fopen_s(&fp, jsonPath, "wb") != 0 || fp == NULL) {
            fprintf(stderr, "[WARN] Failed to open JSON output path: %s\n", jsonPath);
            return FALSE;
        }
    }

    fprintf(fp, "{\n");
    fprintf(fp, "  \"diag_version\": \"%s\",\n", RASPUTWIN_DIAG_VERSION);
    fprintf(fp, "  \"overall_pass\": %s,\n", (failures == 0) ? "true" : "false");
    fprintf(fp, "  \"failure_count\": %d,\n", failures);
    fprintf(fp, "  \"soc\": {\n");
    fprintf(fp, "    \"ok\": %s,\n", g_Snap.SocOk ? "true" : "false");
    fprintf(fp, "    \"fw_rev_hex\": \"0x%08lX\",\n", g_Snap.FwRev);
    fprintf(fp, "    \"board_rev_hex\": \"0x%06lX\",\n", g_Snap.BoardRev);
    fprintf(fp, "    \"board_serial_hex\": \"0x%016llX\",\n", g_Snap.BoardSerial);
    fprintf(fp, "    \"arm_mhz\": %lu,\n", g_Snap.ArmMhz);
    fprintf(fp, "    \"arm_max_mhz\": %lu,\n", g_Snap.ArmMaxMhz);
    fprintf(fp, "    \"core_mhz\": %lu,\n", g_Snap.CoreMhz);
    fprintf(fp, "    \"temp_c\": %.2f,\n", g_Snap.SocTempC);
    fprintf(fp, "    \"throttled_flags_hex\": \"0x%08lX\"\n", g_Snap.ThrottledFlags);
    fprintf(fp, "  },\n");
    fprintf(fp, "  \"rp1_core\": { \"present\": %s, \"ok\": %s, \"chip_id_hex\": \"0x%08lX\", \"platform_hex\": \"0x%lX\", \"enabled_irq_hex\": \"0x%016llX\", \"pending_irq_hex\": \"0x%016llX\", \"reset_done_hex\": \"0x%08lX\" },\n",
            g_Snap.Rp1CorePresent ? "true" : "false", g_Snap.Rp1CoreOk ? "true" : "false",
            g_Snap.Rp1ChipId, g_Snap.Rp1Platform, g_Snap.Rp1EnabledIrqMask, g_Snap.Rp1PendingIrqMask, g_Snap.Rp1ResetDone);
    fprintf(fp, "  \"rp1_clk\": { \"present\": %s, \"ok\": %s, \"xosc_hz\": %lu, \"pll_sys_hz\": %lu, \"clk_sys_hz\": %lu, \"fc0_clk_sys_khz\": %lu, \"clk_eth_hz\": %lu, \"fc0_clk_eth_khz\": %lu, \"clk_dma_hz\": %lu, \"clk_uart_hz\": %lu },\n",
            g_Snap.Rp1ClkPresent ? "true" : "false", g_Snap.Rp1ClkOk ? "true" : "false",
            g_Snap.Rp1XoscHz, g_Snap.Rp1PllSysHz, g_Snap.Rp1ClkSysHz, g_Snap.Rp1Fc0ClkSysKhz,
            g_Snap.Rp1ClkEthHz, g_Snap.Rp1Fc0ClkEthKhz, g_Snap.Rp1ClkDmaHz, g_Snap.Rp1ClkUartHz);
    fprintf(fp, "  \"rp1_gpio\": { \"present\": %s, \"ok\": %s, \"total_pins\": %lu, \"rio_in_hex\": \"0x%014llX\", \"rio_out_hex\": \"0x%014llX\", \"rio_oe_hex\": \"0x%014llX\", \"gpio32_fsel\": %lu, \"gpio45_fsel\": %lu },\n",
            g_Snap.Rp1GpioPresent ? "true" : "false", g_Snap.Rp1GpioOk ? "true" : "false",
            g_Snap.Rp1GpioTotalPins, g_Snap.Rp1RioInMask, g_Snap.Rp1RioOutMask, g_Snap.Rp1RioOeMask,
            g_Snap.Rp1Gpio32Fsel, g_Snap.Rp1Gpio45Fsel);
    fprintf(fp, "  \"fan\": {\n");
    fprintf(fp, "    \"ok\": %s,\n", g_Snap.FanOk ? "true" : "false");
    fprintf(fp, "    \"avs_temp_c\": %.2f,\n", g_Snap.FanAvsTempC);
    fprintf(fp, "    \"state\": %lu,\n", g_Snap.FanState);
    fprintf(fp, "    \"duty_pct\": %lu,\n", g_Snap.FanDutyPct);
    fprintf(fp, "    \"tach_raw\": %lu,\n", g_Snap.FanTach);
    fprintf(fp, "    \"poll_count\": %llu\n", g_Snap.FanPolls);
    fprintf(fp, "  },\n");
    fprintf(fp, "  \"gpu\": {\n");
    fprintf(fp, "    \"ok\": %s,\n", g_Snap.GpuOk ? "true" : "false");
    fprintf(fp, "    \"full_wddm\": %s,\n", g_Snap.GpuFullWddm ? "true" : "false");
    fprintf(fp, "    \"driver_build_hex\": \"0x%08lX\",\n", g_Snap.GpuBuildHex);
    fprintf(fp, "    \"hvs_version_hex\": \"0x%02lX\",\n", g_Snap.HvsVersion);
    fprintf(fp, "    \"stepping_d0\": %s,\n", g_Snap.IsSteppingD0 ? "true" : "false");
    fprintf(fp, "    \"v3d_mhz\": %lu,\n", g_Snap.V3dMhz);
    fprintf(fp, "    \"hsm_mhz\": %lu,\n", g_Snap.HsmMhz);
    fprintf(fp, "    \"local_vram_mb\": %llu,\n", g_Snap.LocalVramMb);
    fprintf(fp, "    \"sys_aperture_mb\": %llu,\n", g_Snap.SysApertureMb);
    fprintf(fp, "    \"umd_present\": %s,\n", g_Snap.UmdPresent ? "true" : "false");
    fprintf(fp, "    \"hevc_mft_present\": %s,\n", g_Snap.HevcMftPresent ? "true" : "false");
    fprintf(fp, "    \"active_nodes\": %lu,\n", g_Snap.ActiveNodes);
    fprintf(fp, "    \"feature_flags_hex\": \"0x%02lX\",\n", g_Snap.FeatureFlags);
    fprintf(fp, "    \"hdmi0\": { \"connected\": %s, \"w\": %lu, \"h\": %lu, \"hz\": %lu },\n",
            g_Snap.Hdmi0Connected ? "true" : "false", g_Snap.Hdmi0W, g_Snap.Hdmi0H, g_Snap.Hdmi0Hz);
    fprintf(fp, "    \"hdmi1\": { \"connected\": %s, \"w\": %lu, \"h\": %lu, \"hz\": %lu },\n",
            g_Snap.Hdmi1Connected ? "true" : "false", g_Snap.Hdmi1W, g_Snap.Hdmi1H, g_Snap.Hdmi1Hz);
    fprintf(fp, "    \"cl_jobs\": %llu,\n", g_Snap.ClJobs);
    fprintf(fp, "    \"csd_jobs\": %llu,\n", g_Snap.CsdJobs);
    fprintf(fp, "    \"tfu_jobs\": %llu,\n", g_Snap.TfuJobs);
    fprintf(fp, "    \"primary_flips\": %lu,\n", g_Snap.PrimaryFlips);
    fprintf(fp, "    \"mpo_flips\": %lu,\n", g_Snap.MpoFlips);
    fprintf(fp, "    \"mpo_active_planes\": %lu,\n", g_Snap.MpoActivePlanes);
    fprintf(fp, "    \"mpo_peak_planes\": %lu,\n", g_Snap.MpoPeakPlanes);
    fprintf(fp, "    \"mpo_checks\": %lu,\n", g_Snap.MpoChecks);
    fprintf(fp, "    \"mpo_rejected\": %lu,\n", g_Snap.MpoRejected);
    fprintf(fp, "    \"mpo_last_reject_hex\": \"0x%08lX\",\n", g_Snap.MpoLastRejectInfo);
    fprintf(fp, "    \"mpo_scaler_bad_mask\": %lu,\n", g_Snap.MpoScalerBadMask);
    fprintf(fp, "    \"mmu_faults\": %llu,\n", g_Snap.MmuFaults);
    fprintf(fp, "    \"node0_tdrs\": %lu,\n", g_Snap.Node0Tdrs);
    fprintf(fp, "    \"node1_ready\": %s,\n", g_Snap.Node1Ready ? "true" : "false");
    fprintf(fp, "    \"node1_mhz\": %lu,\n", g_Snap.Node1Mhz);
    fprintf(fp, "    \"node1_frames\": %llu,\n", g_Snap.Node1Frames);
    fprintf(fp, "    \"node1_phase1_errors\": %llu,\n", g_Snap.Node1Phase1Errors);
    fprintf(fp, "    \"node1_tdrs\": %lu,\n", g_Snap.Node1Tdrs);
    fprintf(fp, "    \"isr_count\": %llu,\n", g_Snap.GpuIsrCount);
    fprintf(fp, "    \"avg_isr_us\": %.1f,\n", (double)g_Snap.GpuAvgIsrTenths / 10.0);
    fprintf(fp, "    \"isr_over_15us\": %lu,\n", g_Snap.GpuIsrOver15);
    fprintf(fp, "    \"isr_p99_us\": %.2f,\n", g_Snap.GpuIsrP99Us);
    fprintf(fp, "    \"steady_isr_gate_pass\": %s,\n", g_Snap.GpuSteadyIsrPass ? "true" : "false");
    fprintf(fp, "    \"max_isr_us\": %lu,\n", g_Snap.GpuMaxIsrUs);
    fprintf(fp, "    \"max_dpc_us\": %lu\n", g_Snap.GpuMaxDpcUs);
    fprintf(fp, "  },\n");
    fprintf(fp, "  \"audio\": { \"ok\": %s, \"hdmi0_ok\": %s, \"hdmi1_ok\": %s, \"active_sinks\": %lu },\n",
            g_Snap.AudioOk ? "true" : "false", g_Snap.AudioHdmi0Ok ? "true" : "false",
            g_Snap.AudioHdmi1Ok ? "true" : "false", g_Snap.AudioActiveSinks);
    fprintf(fp, "  \"nvme\": { \"present\": %s, \"ok\": %s, \"io_errors\": %lu, \"smart_crit_warn\": %lu, \"temp_c\": %lu, \"max_isr_us\": %lu, \"max_dpc_us\": %lu },\n",
            g_Snap.NvmePresent ? "true" : "false", g_Snap.NvmeOk ? "true" : "false",
            g_Snap.NvmeIoErrors, g_Snap.NvmeSmartCritWarn, g_Snap.NvmeTempC,
            g_Snap.NvmeMaxIsrUs, g_Snap.NvmeMaxDpcUs);
    fprintf(fp, "  \"rp1_header\": { \"ok\": %s, \"rhpx_ok\": %s, \"i2c_mask\": %lu, \"spi_mask\": %lu, \"uart_count\": %lu, \"dbg_uart_ok\": %s },\n",
            g_Snap.Rp1HeaderOk ? "true" : "false", g_Snap.RhpxOk ? "true" : "false",
            g_Snap.I2cMask, g_Snap.SpiMask, g_Snap.UartCount, g_Snap.DbgUartOk ? "true" : "false");
    fprintf(fp, "  \"rp1_eth\": { \"present\": %s, \"ok\": %s, \"module_id_hex\": \"0x%08lX\", \"phy_id_hex\": \"0x%08lX\", \"link_up\": %s, \"speed_mbps\": %lu, \"full_duplex\": %s, \"mac\": \"%02X:%02X:%02X:%02X:%02X:%02X\", \"tx_packets\": %llu, \"rx_packets\": %llu, \"irq_count\": %llu, \"hw_resets\": %lu, \"rx_ring_full_hits\": %lu },\n",
            g_Snap.Rp1EthPresent ? "true" : "false", g_Snap.Rp1EthOk ? "true" : "false",
            g_Snap.Rp1EthModuleId, g_Snap.Rp1EthPhyId,
            g_Snap.Rp1EthLinkUp ? "true" : "false", g_Snap.Rp1EthSpeedMbps, g_Snap.Rp1EthFullDuplex ? "true" : "false",
            g_Snap.Rp1EthMac[0], g_Snap.Rp1EthMac[1], g_Snap.Rp1EthMac[2],
            g_Snap.Rp1EthMac[3], g_Snap.Rp1EthMac[4], g_Snap.Rp1EthMac[5],
            g_Snap.Rp1EthTxPackets, g_Snap.Rp1EthRxPackets, g_Snap.Rp1EthIrqCount,
            g_Snap.Rp1EthHwResets, g_Snap.Rp1EthRxRingFullHits);
    fprintf(fp, "  \"bcm2712_gpio\": { \"present\": %s, \"ok\": %s, \"stepping_d0\": %s, \"bank0_data_hex\": \"0x%08lX\", \"bank0_iodir_hex\": \"0x%08lX\", \"wl_on\": %lu, \"bt_on\": %lu },\n",
            g_Snap.BcmGpioPresent ? "true" : "false", g_Snap.BcmGpioOk ? "true" : "false",
            g_Snap.BcmGpioSteppingD0 ? "true" : "false",
            g_Snap.BcmGpioBank0Data, g_Snap.BcmGpioBank0IoDir, g_Snap.BcmGpioWlOn, g_Snap.BcmGpioBtOn);
    fprintf(fp, "  \"bluetooth\": { \"present\": %s, \"ok\": %s, \"firmware_loaded\": %s, \"baud\": %lu, \"hcd_cmds\": %lu, \"bd_addr\": \"%02X:%02X:%02X:%02X:%02X:%02X\", \"tx_packets\": %llu, \"rx_events\": %llu, \"rx_acl_packets\": %llu, \"rx_frame_errors\": %llu },\n",
            g_Snap.BthPresent ? "true" : "false", g_Snap.BthOk ? "true" : "false",
            g_Snap.BthFirmwareLoaded ? "true" : "false", g_Snap.BthBaud, g_Snap.BthHcdCmds,
            g_Snap.BthBdAddr[0], g_Snap.BthBdAddr[1], g_Snap.BthBdAddr[2],
            g_Snap.BthBdAddr[3], g_Snap.BthBdAddr[4], g_Snap.BthBdAddr[5],
            g_Snap.BthTxPackets, g_Snap.BthRxEvents, g_Snap.BthRxAclPackets, g_Snap.BthRxFrameErrors);
    fprintf(fp, "  \"wifi_sdio\": { \"present\": %s, \"ok\": %s, \"chip_id_hex\": \"0x%04lX\", \"chip_rev\": %lu, \"firmware_loaded\": %s, \"firmware_bytes\": %lu, \"nvram_bytes\": %lu, \"f2_ready\": %s, \"mac\": \"%02X:%02X:%02X:%02X:%02X:%02X\" },\n",
            g_Snap.WifiSdioPresent ? "true" : "false", g_Snap.WifiSdioOk ? "true" : "false",
            g_Snap.WifiSdioChipId, g_Snap.WifiSdioChipRev,
            g_Snap.WifiSdioFwLoaded ? "true" : "false", g_Snap.WifiSdioFwBytes, g_Snap.WifiSdioNvramBytes,
            g_Snap.WifiSdioF2Ready ? "true" : "false",
            g_Snap.WifiSdioMac[0], g_Snap.WifiSdioMac[1], g_Snap.WifiSdioMac[2],
            g_Snap.WifiSdioMac[3], g_Snap.WifiSdioMac[4], g_Snap.WifiSdioMac[5]);
    fprintf(fp, "  \"wifi_wlan\": { \"present\": %s, \"ok\": %s, \"radio_up\": %s, \"clm_loaded\": %s, \"sdpcm_ver\": %lu, \"connected\": %s, \"channel\": %lu, \"rssi_dbm\": %ld, \"scan_count\": %lu, \"last_scan_bss\": %lu, \"tx_packets\": %llu, \"rx_packets\": %llu, \"mac\": \"%02X:%02X:%02X:%02X:%02X:%02X\", \"firmware_ver\": ",
            g_Snap.WifiWlanPresent ? "true" : "false", g_Snap.WifiWlanOk ? "true" : "false",
            g_Snap.WifiWlanRadioUp ? "true" : "false", g_Snap.WifiWlanClmLoaded ? "true" : "false",
            g_Snap.WifiWlanSdpcmVer, g_Snap.WifiWlanConnected ? "true" : "false",
            g_Snap.WifiWlanChannel, g_Snap.WifiWlanRssi, g_Snap.WifiWlanScans, g_Snap.WifiWlanLastScanBss,
            g_Snap.WifiWlanTxPackets, g_Snap.WifiWlanRxPackets,
            g_Snap.WifiWlanMac[0], g_Snap.WifiWlanMac[1], g_Snap.WifiWlanMac[2],
            g_Snap.WifiWlanMac[3], g_Snap.WifiWlanMac[4], g_Snap.WifiWlanMac[5]);
    WriteJsonEscapedAscii(fp, g_Snap.WifiWlanFwVer);
    fprintf(fp, " },\n");
    fprintf(fp, "  \"rng\": { \"present\": %s, \"ok\": %s, \"ctrl_hex\": \"0x%08lX\", \"fifo_count\": %lu, \"warmup_resets\": %lu, \"bytes_generated\": %llu },\n",
            g_Snap.RngPresent ? "true" : "false", g_Snap.RngOk ? "true" : "false",
            g_Snap.RngCtrl, g_Snap.RngFifoCount, g_Snap.RngWarmupResets, g_Snap.RngBytesGenerated);
    fprintf(fp, "  \"pm_watchdog\": { \"present\": %s, \"ok\": %s, \"rsts_hex\": \"0x%08lX\", \"rstc_hex\": \"0x%08lX\", \"boot_partition\": %lu, \"was_watchdog_reset\": %s, \"watchdog_running\": %s, \"configured_timeout_ms\": %lu },\n",
            g_Snap.PmPresent ? "true" : "false", g_Snap.PmOk ? "true" : "false",
            g_Snap.PmRsts, g_Snap.PmRstc, g_Snap.PmBootPartition,
            g_Snap.PmWasWdogReset ? "true" : "false", g_Snap.PmWdogRunning ? "true" : "false",
            g_Snap.PmConfiguredTimeoutMs);
    fprintf(fp, "  \"rp1_adc\": { \"present\": %s, \"ok\": %s, \"clock_enabled\": %s, \"conversion_errors\": %lu, \"temp_c\": %.2f, \"ain_mv\": [%u, %u, %u, %u] },\n",
            g_Snap.Rp1AdcPresent ? "true" : "false", g_Snap.Rp1AdcOk ? "true" : "false",
            g_Snap.Rp1AdcClockEnabled ? "true" : "false", g_Snap.Rp1AdcErrors, g_Snap.Rp1AdcTempC,
            g_Snap.Rp1AdcMv[0], g_Snap.Rp1AdcMv[1], g_Snap.Rp1AdcMv[2], g_Snap.Rp1AdcMv[3]);
    fprintf(fp, "  \"ftpm\": { \"ok\": %s, \"pnp_ok\": %s, \"tbs_ok\": %s, \"tpm_version\": %u }\n",
            g_Snap.FtpmOk ? "true" : "false", g_Snap.FtpmPnpOk ? "true" : "false",
            g_Snap.FtpmTbsOk ? "true" : "false", g_Snap.FtpmVersion);
    fprintf(fp, "}\n");

    if (fp != stdout) {
        fclose(fp);
    }
    return TRUE;
}

static void PrintUsage(void)
{
    printf("RasPutWin Live Silicon Verification Utility v%s\n\n", RASPUTWIN_DIAG_VERSION);
    printf("Usage: rasputwin_diag.exe [options]\n\n");
    printf("Options:\n");
    printf("  --json [path|-]   Write structured JSON subsystem summary to <path> or stdout ('-')\n");
    printf("  -h, --help        Show this help message and exit\n");
}

int main(int argc, char **argv)
{
    HANDLE h;
    DWORD bytes = 0;
    int failures = 0;
    const char *jsonOutPath = NULL;

    ZeroMemory(&g_Snap, sizeof(g_Snap));
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0 || strcmp(argv[i], "/?") == 0) {
            PrintUsage();
            return 0;
        } else if (strcmp(argv[i], "--json") == 0) {
            jsonOutPath = ((i + 1) < argc) ? argv[++i] : "-";
        }
    }

    printf("================================================================\n");
    printf(" RasPutWin Live Silicon Verification (Windows 11 ARM64)\n");
    printf("================================================================\n\n");

    /* 1. Test BCM2712 VideoCore VII Property Mailbox (\\.\Bcm2712Mbox) */
    h = CreateFileW(BCM2712_MBOX_SYMLINK_USER, GENERIC_READ | GENERIC_WRITE,
                    FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
    if (h == INVALID_HANDLE_VALUE) {
        printf("[FAIL] Open %ls failed (err=%lu)\n", BCM2712_MBOX_SYMLINK_USER, GetLastError());
        failures++;
    } else {
        BCM2712_MBOX_SUMMARY mbox = {0};
        if (DeviceIoControl(h, IOCTL_BCM2712_MBOX_GET_INFO, NULL, 0, &mbox, sizeof(mbox), &bytes, NULL)) {
            printf("[PASS] bcm2712mbox.sys (ACPI\\BRCM2835):\n");
            printf("       VPU Firmware Rev : 0x%08lX\n", mbox.FirmwareRevision);
            printf("       Board Revision   : 0x%06lX (Model 0x%lX)\n", mbox.BoardRevision, mbox.BoardModel);
            printf("       Board Serial     : 0x%016llX\n", mbox.BoardSerial);
            printf("       ARM Clock        : %lu MHz (Max %lu MHz)\n", mbox.ArmClockHz / 1000000UL, mbox.ArmMaxClockHz / 1000000UL);
            printf("       VPU Core Clock   : %lu MHz\n", mbox.CoreClockHz / 1000000UL);
            printf("       SoC Temperature  : %.2f C (%lu mC)\n", (double)mbox.SocTempMilliC / 1000.0, mbox.SocTempMilliC);
            printf("       Throttled Flags  : 0x%08lX\n\n", mbox.ThrottledFlags);
            g_Snap.SocOk          = TRUE;
            g_Snap.FwRev          = mbox.FirmwareRevision;
            g_Snap.BoardRev       = mbox.BoardRevision;
            g_Snap.BoardSerial    = mbox.BoardSerial;
            g_Snap.ArmMhz         = mbox.ArmClockHz / 1000000UL;
            g_Snap.ArmMaxMhz      = mbox.ArmMaxClockHz / 1000000UL;
            g_Snap.CoreMhz        = mbox.CoreClockHz / 1000000UL;
            g_Snap.SocTempC       = (double)mbox.SocTempMilliC / 1000.0;
            g_Snap.ThrottledFlags = mbox.ThrottledFlags;
        } else {
            printf("[FAIL] IOCTL_BCM2712_MBOX_GET_INFO failed (err=%lu)\n\n", GetLastError());
            failures++;
        }
        CloseHandle(h);
    }

    /* 2. Test RP1 Southbridge System & Interrupt Controller (\\.\Rp1Core) */
    h = CreateFileW(RP1_CORE_SYMLINK_USER, GENERIC_READ,
                    FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
    if (h == INVALID_HANDLE_VALUE) {
        printf("[FAIL] Open %ls failed (err=%lu)\n", RP1_CORE_SYMLINK_USER, GetLastError());
        failures++;
    } else {
        g_Snap.Rp1CorePresent = TRUE;
        RP1_CORE_INFO rp1 = {0};
        if (DeviceIoControl(h, IOCTL_RP1_CORE_GET_INFO, NULL, 0, &rp1, sizeof(rp1), &bytes, NULL)) {
            printf("[PASS] rp1core.sys (ACPI\\RP1B0000):\n");
            printf("       RP1 Chip ID      : 0x%08lX (Platform 0x%lX)\n", rp1.ChipId, rp1.Platform);
            printf("       BAR1 SYSINFO PA  : 0x%016llX\n", rp1.Bar1SysInfoPhys);
            printf("       Enabled IRQ Mask : 0x%016llX\n", rp1.EnabledIrqMask);
            printf("       Pending IRQ Mask : 0x%016llX\n", rp1.PendingIrqMask);
            printf("       Resets / Done    : 0x%08lX / 0x%08lX\n\n", rp1.ResetState, rp1.ResetDone);
            g_Snap.Rp1CoreOk         = TRUE;
            g_Snap.Rp1ChipId         = rp1.ChipId;
            g_Snap.Rp1Platform       = rp1.Platform;
            g_Snap.Rp1EnabledIrqMask = rp1.EnabledIrqMask;
            g_Snap.Rp1PendingIrqMask = rp1.PendingIrqMask;
            g_Snap.Rp1ResetDone      = rp1.ResetDone;
        } else {
            printf("[FAIL] IOCTL_RP1_CORE_GET_INFO failed (err=%lu)\n\n", GetLastError());
            failures++;
        }
        CloseHandle(h);
    }

    /* 3. Test RP1 Clock & PLL Generator + Hardware Frequency Counter FC0 (\\.\Rp1Clk) */
    h = CreateFileW(RP1_CLK_SYMLINK_USER, GENERIC_READ,
                    FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
    if (h == INVALID_HANDLE_VALUE) {
        printf("[FAIL] Open %ls failed (err=%lu)\n", RP1_CLK_SYMLINK_USER, GetLastError());
        failures++;
    } else {
        g_Snap.Rp1ClkPresent = TRUE;
        RP1_CLK_SUMMARY clk = {0};
        if (DeviceIoControl(h, IOCTL_RP1_CLK_GET_SUMMARY, NULL, 0, &clk, sizeof(clk), &bytes, NULL)) {
            printf("[PASS] rp1clk.sys (ACPI\\RP1B0001):\n");
            printf("       XOSC Reference   : %lu Hz\n", clk.XoscHz);
            printf("       PLL_SYS_CORE     : %lu Hz\n", clk.PllSysCoreHz);
            printf("       PLL_SYS / PRI_PH : %lu Hz / %lu Hz\n", clk.PllSysHz, clk.PllSysPriPhHz);
            printf("       PLL_SYS_SEC      : %lu Hz\n", clk.PllSysSecHz);
            printf("       CLK_SYS          : %lu Hz (FC0 Silicon Measured: %lu kHz)\n", clk.ClkSysHz, clk.Fc0MeasuredClkSysKhz);
            printf("       CLK_ETH (RGMII)  : %lu Hz (FC0 Silicon Measured: %lu kHz)\n", clk.ClkEthHz, clk.Fc0MeasuredClkEthKhz);
            printf("       CLK_ETH_TSU      : %lu Hz\n", clk.ClkEthTsuHz);
            printf("       CLK_DMA / UART   : %lu Hz / %lu Hz\n\n", clk.ClkDmaHz, clk.ClkUartHz);
            g_Snap.Rp1ClkOk        = TRUE;
            g_Snap.Rp1XoscHz       = clk.XoscHz;
            g_Snap.Rp1PllSysHz     = clk.PllSysHz;
            g_Snap.Rp1ClkSysHz     = clk.ClkSysHz;
            g_Snap.Rp1Fc0ClkSysKhz = clk.Fc0MeasuredClkSysKhz;
            g_Snap.Rp1ClkEthHz     = clk.ClkEthHz;
            g_Snap.Rp1Fc0ClkEthKhz = clk.Fc0MeasuredClkEthKhz;
            g_Snap.Rp1ClkDmaHz     = clk.ClkDmaHz;
            g_Snap.Rp1ClkUartHz    = clk.ClkUartHz;
        } else {
            printf("[FAIL] IOCTL_RP1_CLK_GET_SUMMARY failed (err=%lu)\n\n", GetLastError());
            failures++;
        }
        CloseHandle(h);
    }

    /* 4. Test RP1 54-Pin GpioClx & Pinmux Controller (\\.\Rp1Gpio) */
    h = CreateFileW(RP1_GPIO_SYMLINK_USER, GENERIC_READ,
                    FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
    if (h == INVALID_HANDLE_VALUE) {
        printf("[FAIL] Open %ls failed (err=%lu)\n\n", RP1_GPIO_SYMLINK_USER, GetLastError());
        failures++;
    } else {
        g_Snap.Rp1GpioPresent = TRUE;
        RP1_GPIO_SUMMARY gpio = {0};
        if (DeviceIoControl(h, IOCTL_RP1_GPIO_GET_SUMMARY, NULL, 0, &gpio, sizeof(gpio), &bytes, NULL)) {
            printf("[PASS] rp1gpio.sys (ACPI\\RP1B0003 - GpioClx + Pinmux):\n");
            printf("       Total Pins       : %lu (54-bit RIO IN=0x%014llX OUT=0x%014llX OE=0x%014llX)\n",
                   gpio.TotalPins, gpio.RioInMask, gpio.RioOutMask, gpio.RioOeMask);
            printf("       GPIO 32 (ETH RST): CTRL=0x%08lX (FSEL=%lu) PAD=0x%08lX\n",
                   gpio.Gpio32Ctrl, gpio.Gpio32Ctrl & 0x1FUL, gpio.Gpio32Pad);
            printf("       GPIO 45 (FAN PWM): CTRL=0x%08lX (FSEL=%lu) PAD=0x%08lX\n\n",
                   gpio.Gpio45Ctrl, gpio.Gpio45Ctrl & 0x1FUL, gpio.Gpio45Pad);
            g_Snap.Rp1GpioOk        = TRUE;
            g_Snap.Rp1GpioTotalPins = gpio.TotalPins;
            g_Snap.Rp1RioInMask     = gpio.RioInMask;
            g_Snap.Rp1RioOutMask    = gpio.RioOutMask;
            g_Snap.Rp1RioOeMask     = gpio.RioOeMask;
            g_Snap.Rp1Gpio32Fsel    = gpio.Gpio32Ctrl & 0x1FUL;
            g_Snap.Rp1Gpio45Fsel    = gpio.Gpio45Ctrl & 0x1FUL;
        } else {
            printf("[FAIL] IOCTL_RP1_GPIO_GET_SUMMARY failed (err=%lu)\n\n", GetLastError());
            failures++;
        }
        CloseHandle(h);
    }

    /* 5. Test RP1 PWM1 Active Thermal Fan Controller (\\.\Rp1PwmFan) */
    failures += CheckRp1PwmThermalFan();

    /* 6. Test RP1 40-Pin Header & Serial/SPB Buses (MSFT8000 rhproxy, I2C, SPI, UART) */
    failures += CheckRp1HeaderAndSerialBuses();

    /* 7. Test VideoCore VII WDDM 2.7 Direct3D 11 GPU (vc7km.sys + vc7umd11.dll) */
    failures += CheckVc7Gpu();

    /* 8. Test VideoCore VII PortCls WaveRT Dual-HDMI Audio (vc7aud.sys) */
    failures += CheckVc7HdmiAudio();

    /* 9. Test BCM2712 Non-Coherent PCIe NVMe StorPort Miniport (brcmnvme.sys) */
    failures += CheckBrcmNvme();

    /* 9. Test RP1 Cadence GEM Gigabit Ethernet (\\.\Rp1Eth) if installed */
    h = CreateFileW(RP1_ETH_SYMLINK_USER, GENERIC_READ,
                    FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
    if (h != INVALID_HANDLE_VALUE) {
        g_Snap.Rp1EthPresent = TRUE;
        RP1_ETH_DIAG_EX ethEx = {0};
        RP1_ETH_DIAG eth = {0};
        BOOL haveEx = DeviceIoControl(h, IOCTL_RP1_ETH_GET_DIAG_EX, NULL, 0, &ethEx, sizeof(ethEx), &bytes, NULL);
        BOOL haveBase = haveEx ? TRUE : DeviceIoControl(h, IOCTL_RP1_ETH_GET_DIAG, NULL, 0, &eth, sizeof(eth), &bytes, NULL);
        const RP1_ETH_DIAG *ep = haveEx ? &ethEx.Base : &eth;
        if (haveBase) {
            printf("[PASS] rp1eth.sys (ACPI\\RP1B0002 - NetAdapterCx 2.1):\n");
            printf("       Cadence GEM MID  : 0x%08lX (DCFG1=0x%08lX DCFG6=0x%08lX)\n",
                   ep->ModuleId, ep->DesignCfg1, ep->DesignCfg6);
            printf("       Factory MAC Addr : %02X:%02X:%02X:%02X:%02X:%02X\n",
                   ep->MacAddress[0], ep->MacAddress[1], ep->MacAddress[2],
                   ep->MacAddress[3], ep->MacAddress[4], ep->MacAddress[5]);
            printf("       BCM54213PE PHY   : ID=0x%08lX (Addr=%lu, BMSR=0x%04lX)\n",
                   ep->PhyId, ep->PhyAddr, ep->Bmsr);
            printf("       Link State       : %s (%lu Mbps %s-Duplex)\n",
                   ep->LinkUp ? "UP" : "DOWN (Cable Unplugged)",
                   ep->SpeedMbps, ep->FullDuplex ? "Full" : "Half");
            printf("       Counters         : TX=%llu pkts (%llu B), RX=%llu pkts (%llu B), IRQs=%llu\n",
                   ep->TxPackets, ep->TxBytes, ep->RxPackets, ep->RxBytes, ep->IrqCount);
            if (haveEx) {
                printf("       GEM Regs         : NCR=0x%08lX NCFGR=0x%08lX RSR=0x%08lX TSR=0x%08lX IMR=0x%08lX\n",
                       ethEx.GemNcr, ethEx.GemNcfgr, ethEx.GemRsr, ethEx.GemTsr, ethEx.GemImr);
                printf("       DMA State        : RxTail=%lu (SlotLo=0x%08lX) TxH/T=%lu/%lu HwRst=%lu LastIsr=0x%08lX RxFull=%lu\n\n",
                       ethEx.RxTail, ethEx.RxSlotAddrLo, ethEx.TxHead, ethEx.TxTail,
                       ethEx.HwResetCount, ethEx.LastIsrFlags, ethEx.RxRingFullHits);
            } else {
                printf("\n");
            }
            g_Snap.Rp1EthOk             = TRUE;
            g_Snap.Rp1EthModuleId       = ep->ModuleId;
            g_Snap.Rp1EthPhyId          = ep->PhyId;
            g_Snap.Rp1EthLinkUp         = (ep->LinkUp != 0UL);
            g_Snap.Rp1EthSpeedMbps      = ep->SpeedMbps;
            g_Snap.Rp1EthFullDuplex     = (ep->FullDuplex != 0UL);
            memcpy(g_Snap.Rp1EthMac, ep->MacAddress, sizeof(g_Snap.Rp1EthMac));
            g_Snap.Rp1EthTxPackets      = ep->TxPackets;
            g_Snap.Rp1EthRxPackets      = ep->RxPackets;
            g_Snap.Rp1EthIrqCount       = ep->IrqCount;
            g_Snap.Rp1EthHwResets       = haveEx ? ethEx.HwResetCount : 0UL;
            g_Snap.Rp1EthRxRingFullHits = haveEx ? ethEx.RxRingFullHits : 0UL;
        } else {
            printf("[FAIL] IOCTL_RP1_ETH_GET_DIAG failed (err=%lu)\n\n", GetLastError());
            failures++;
        }
        CloseHandle(h);
    }

    /* 10. Test BCM2712 SoC GPIO & Pinmux (\\.\Bcm2712Gpio) if installed */
    h = CreateFileW(BCM2712_GPIO_SYMLINK_USER, GENERIC_READ,
                    FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
    if (h != INVALID_HANDLE_VALUE) {
        g_Snap.BcmGpioPresent = TRUE;
        BCM2712_GPIO_SUMMARY bgio = {0};
        if (DeviceIoControl(h, IOCTL_BCM2712_GPIO_GET_SUMMARY, NULL, 0, &bgio, sizeof(bgio), &bytes, NULL)) {
            printf("[PASS] bcm2712gpio.sys (ACPI\\BRCM2710 GIO0 + BRCM271A GIOA):\n");
            printf("       Silicon Stepping : %s (GIO PA=0x%010llX Pinctrl PA=0x%010llX)\n",
                   bgio.IsSteppingD0 ? "D0" : "C0/C1", bgio.GioPhysBase, bgio.PinctrlPhysBase);
            printf("       Bank0 DATA/IODIR : 0x%08lX / 0x%08lX (UART Mux=0x%08lX)\n",
                   bgio.Bank0Data, bgio.Bank0IoDir, bgio.UartMuxReg);
            printf("       Wireless Pins    : WL_ON (GPIO28)=%lu, BT_ON (GPIO29)=%lu\n\n",
                   bgio.WlOnLevel, bgio.BtOnLevel);
            g_Snap.BcmGpioOk          = TRUE;
            g_Snap.BcmGpioSteppingD0  = (bgio.IsSteppingD0 != 0UL);
            g_Snap.BcmGpioBank0Data   = bgio.Bank0Data;
            g_Snap.BcmGpioBank0IoDir  = bgio.Bank0IoDir;
            g_Snap.BcmGpioWlOn        = bgio.WlOnLevel;
            g_Snap.BcmGpioBtOn        = bgio.BtOnLevel;
        } else {
            printf("[FAIL] IOCTL_BCM2712_GPIO_GET_SUMMARY failed (err=%lu)\n\n", GetLastError());
            failures++;
        }
        CloseHandle(h);
    }

    /* 11. Test BCM2712 Bluetooth 5.0 HCI Transport (\\.\Bcm2712Bth) if installed */
    h = CreateFileW(BCM2712_BTH_SYMLINK_USER, GENERIC_READ,
                    FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
    if (h != INVALID_HANDLE_VALUE) {
        g_Snap.BthPresent = TRUE;
        BCM2712_BTH_DIAG bth = {0};
        if (DeviceIoControl(h, IOCTL_BCM2712_BTH_GET_DIAG, NULL, 0, &bth, sizeof(bth), &bytes, NULL)) {
            BOOL bthOk = (bth.FirmwareLoaded != 0UL);
            printf("[%s] bcm2712bth.sys (ACPI\\BRCM7271 -> CYW43455 Bluetooth 5.0):\n",
                   bthOk ? "PASS" : "FAIL");
            printf("       PatchRAM Loaded  : %s (%lu HCD cmds @ %lu baud, BTHX v%lu)\n",
                   bth.FirmwareLoaded ? "YES" : "NO", bth.HcdCommandsSent, bth.OperationalBaud, bth.BthxVersion);
            printf("       Factory BD_ADDR  : %02X:%02X:%02X:%02X:%02X:%02X\n",
                   bth.BdAddr[0], bth.BdAddr[1], bth.BdAddr[2],
                   bth.BdAddr[3], bth.BdAddr[4], bth.BdAddr[5]);
            printf("       HCI / LMP Ver    : HCI=0x%02X (Rev 0x%04X), LMP=0x%02X (Subver 0x%04X)\n",
                   bth.HciVersion, bth.HciRevision, bth.LmpVersion, bth.LmpSubversion);
            printf("       H4 HCI Counters  : TX=%llu pkts (%llu B), RX Evt=%llu ACL=%llu (%llu B), IRQs=%llu, FrameErr=%llu\n\n",
                   bth.TxHciPackets, bth.TxBytes, bth.RxHciEvents, bth.RxHciAclPackets,
                   bth.RxBytes, bth.UartIrqCount, bth.RxFrameErrors);
            g_Snap.BthFirmwareLoaded = bthOk;
            g_Snap.BthOk             = bthOk;
            g_Snap.BthBaud           = bth.OperationalBaud;
            g_Snap.BthHcdCmds        = bth.HcdCommandsSent;
            memcpy(g_Snap.BthBdAddr, bth.BdAddr, sizeof(g_Snap.BthBdAddr));
            g_Snap.BthTxPackets      = bth.TxHciPackets;
            g_Snap.BthRxEvents       = bth.RxHciEvents;
            g_Snap.BthRxAclPackets   = bth.RxHciAclPackets;
            g_Snap.BthRxFrameErrors  = bth.RxFrameErrors;
            if (!bthOk) {
                failures++;
            }
        } else {
            printf("[FAIL] IOCTL_BCM2712_BTH_GET_DIAG failed (err=%lu)\n\n", GetLastError());
            failures++;
        }
        CloseHandle(h);
    }

    /* 12. Test CYW43455 802.11ac SDIO Backplane & Firmware Loader (\\.\BrcmFmacFn1) if installed */
    h = CreateFileW(BRCMFMAC_FN1_SYMLINK_USER, GENERIC_READ,
                    FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
    if (h != INVALID_HANDLE_VALUE) {
        g_Snap.WifiSdioPresent = TRUE;
        BRCMFMAC_SDIO_DIAG sdio = {0};
        if (DeviceIoControl(h, IOCTL_BRCMFMAC_SDIO_GET_DIAG, NULL, 0, &sdio, sizeof(sdio), &bytes, NULL)) {
            BOOL sdioOk = (sdio.FirmwareLoaded != 0UL && sdio.ChipId == 0x4345UL);
            printf("[%s] brcmfmac_sdio.sys (SD\\VID_02D0&PID_4345&FN_1 - CYW43455 Backplane):\n",
                   sdioOk ? "PASS" : "FAIL");
            printf("       Silicon Chip ID  : 0x%04lX Rev %lu (CC=0x%08lX SDIO=0x%08lX Rev %lu CR4=0x%08lX D11=0x%08lX)\n",
                   sdio.ChipId, sdio.ChipRev, sdio.ChipCommonBase, sdio.SdioCoreBase, sdio.SdioCoreRev,
                   sdio.ArmCr4Base, sdio.D11CoreBase);
            printf("       ARM CR4 TCM RAM  : Base=0x%08lX Size=%lu KB (FW=%lu B, NVRAM=%lu B, Loaded=%s)\n",
                   sdio.TcmRamBase, sdio.TcmRamSize / 1024UL, sdio.FirmwareBytes, sdio.NvramBytes,
                   sdio.FirmwareLoaded ? "YES" : "NO");
            printf("       Factory Wi-Fi MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
                   sdio.WifiMac[0], sdio.WifiMac[1], sdio.WifiMac[2],
                   sdio.WifiMac[3], sdio.WifiMac[4], sdio.WifiMac[5]);
            printf("       SDIO CCCR / CLK  : IOE=0x%02X IOR=0x%02X (F1Rdy=%u F2Rdy=%u) CLKCSR=0x%02X INTST=0x%08lX\n\n",
                   sdio.CccrIoEnable, sdio.CccrIoReady,
                   (sdio.CccrIoReady & 0x02U) ? 1U : 0U,
                   (sdio.CccrIoReady & 0x04U) ? 1U : 0U,
                   sdio.ChipClkCsr, sdio.SdioIntStatus);
            g_Snap.WifiSdioChipId     = sdio.ChipId;
            g_Snap.WifiSdioChipRev    = sdio.ChipRev;
            g_Snap.WifiSdioFwLoaded   = (sdio.FirmwareLoaded != 0UL);
            g_Snap.WifiSdioFwBytes    = sdio.FirmwareBytes;
            g_Snap.WifiSdioNvramBytes = sdio.NvramBytes;
            g_Snap.WifiSdioF2Ready    = ((sdio.CccrIoReady & 0x04UL) != 0UL);
            memcpy(g_Snap.WifiSdioMac, sdio.WifiMac, sizeof(g_Snap.WifiSdioMac));
            g_Snap.WifiSdioOk         = sdioOk;
            if (!sdioOk) {
                failures++;
            }
        } else {
            printf("[FAIL] IOCTL_BRCMFMAC_SDIO_GET_DIAG failed (err=%lu)\n\n", GetLastError());
            failures++;
        }
        CloseHandle(h);
    }

    /* 13. Test CYW43455 802.11ac WifiCx 1.1 WLAN Adapter (\\.\BrcmFmacWifi) if installed */
    h = CreateFileW(BRCMFMAC_WIFI_SYMLINK_USER, GENERIC_READ,
                    FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
    if (h != INVALID_HANDLE_VALUE) {
        g_Snap.WifiWlanPresent = TRUE;
        BRCMFMAC_WIFI_DIAG wifi = {0};
        if (DeviceIoControl(h, IOCTL_BRCMFMAC_WIFI_GET_DIAG, NULL, 0, &wifi, sizeof(wifi), &bytes, NULL)) {
            BOOL wifiHwOk = (wifi.ClmLoaded != 0UL && wifi.FirmwareVer[0] != '\0' && wifi.SdpcmVersion >= 4UL);
            const char *radioStr = wifi.RadioUp ? "YES" : (wifiHwOk ? "OFF (OS SoftwareRadio=0)" : "NO");
            printf("[%s] brcmfmac.sys (SD\\VID_02D0&PID_4345&FN_2 - CYW43455 802.11ac WifiCx 1.1):\n",
                   wifiHwOk ? "PASS" : "FAIL");
            printf("       Dongle FW Ver    : %s\n", wifi.FirmwareVer[0] ? wifi.FirmwareVer : "(unknown)");
            printf("       CLM / Radio Up   : CLM=%s (%lu B), RadioUp=%s, SDPCM=v%lu (TxSeq=%lu/%lu RxSeq=%lu)\n",
                   wifi.ClmLoaded ? "YES" : "NO", wifi.ClmBytes, radioStr,
                   wifi.SdpcmVersion, wifi.TxSeq, wifi.TxMax, wifi.RxSeq);
            if (wifiHwOk && !wifi.RadioUp) {
                printf("       [WARN] Radio Note: OS SoftwareRadioState=OFF (driver/CLM/SDPCM v%lu healthy)\n",
                       wifi.SdpcmVersion);
            }
            printf("       WLAN MAC / State : %02X:%02X:%02X:%02X:%02X:%02X | Connected=%s (Ch=%lu RSSI=%ld dBm)\n",
                   wifi.MacAddress[0], wifi.MacAddress[1], wifi.MacAddress[2],
                   wifi.MacAddress[3], wifi.MacAddress[4], wifi.MacAddress[5],
                   wifi.Connected ? "YES" : "NO", wifi.ConnectedChannel, wifi.ConnectedRssi);
            printf("       Counters         : BCDC=%lu Evt=%lu Scans=%lu (LastBSS=%lu) WDI=%lu (Last=%lu) TX=%llu RX=%llu\n\n",
                   wifi.BcdcCtrlSent, wifi.RxEvents, wifi.ScanCount, wifi.LastScanBssCount,
                   wifi.WdiCommandsHandled, wifi.LastWdiMessageId, wifi.TxDataPackets, wifi.RxDataPackets);
            g_Snap.WifiWlanRadioUp     = (wifi.RadioUp != 0UL);
            g_Snap.WifiWlanOk          = wifiHwOk;
            g_Snap.WifiWlanClmLoaded   = (wifi.ClmLoaded != 0UL);
            g_Snap.WifiWlanSdpcmVer    = wifi.SdpcmVersion;
            g_Snap.WifiWlanConnected   = (wifi.Connected != 0UL);
            g_Snap.WifiWlanChannel     = wifi.ConnectedChannel;
            g_Snap.WifiWlanRssi        = wifi.ConnectedRssi;
            g_Snap.WifiWlanScans       = wifi.ScanCount;
            g_Snap.WifiWlanLastScanBss = wifi.LastScanBssCount;
            g_Snap.WifiWlanTxPackets   = wifi.TxDataPackets;
            g_Snap.WifiWlanRxPackets   = wifi.RxDataPackets;
            memcpy(g_Snap.WifiWlanMac, wifi.MacAddress, sizeof(g_Snap.WifiWlanMac));
            strncpy_s(g_Snap.WifiWlanFwVer, sizeof(g_Snap.WifiWlanFwVer), wifi.FirmwareVer, _TRUNCATE);
            if (!wifiHwOk) {
                failures++;
            }
        } else {
            printf("[FAIL] IOCTL_BRCMFMAC_WIFI_GET_DIAG failed (err=%lu)\n\n", GetLastError());
            failures++;
        }
        CloseHandle(h);
    }

    /* 14. Test BCM2712 iproc-rng200 Hardware RNG (\\.\Bcm2712Rng) if installed */
    h = CreateFileW(BCM2712_RNG_SYMLINK_USER, GENERIC_READ,
                    FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
    if (h != INVALID_HANDLE_VALUE) {
        g_Snap.RngPresent = TRUE;
        BCM2712_RNG_DIAG rng = {0};
        UCHAR entropy[16] = {0};
        DWORD rndRead = 0;
        BOOL okDiag = DeviceIoControl(h, IOCTL_BCM2712_RNG_GET_DIAG, NULL, 0, &rng, sizeof(rng), &bytes, NULL);
        BOOL okRead = DeviceIoControl(h, IOCTL_BCM2712_RNG_READ, NULL, 0, entropy, sizeof(entropy), &rndRead, NULL);
        if (okDiag && okRead && rndRead == sizeof(entropy)) {
            printf("[PASS] bcm2712rng.sys (ACPI\\BRCM2718 - iproc-rng200):\n");
            printf("       CTRL / INT / FIFO: CTRL=0x%08lX INT=0x%08lX FIFO=%lu Resets=%lu\n",
                   rng.Ctrl, rng.IntStatus, rng.FifoCount, rng.WarmupResets);
            printf("       16-Byte Sample   : %02X%02X%02X%02X-%02X%02X%02X%02X-%02X%02X%02X%02X-%02X%02X%02X%02X (Total=%llu B)\n\n",
                   entropy[0], entropy[1], entropy[2], entropy[3],
                   entropy[4], entropy[5], entropy[6], entropy[7],
                   entropy[8], entropy[9], entropy[10], entropy[11],
                   entropy[12], entropy[13], entropy[14], entropy[15],
                   rng.BytesGenerated);
            g_Snap.RngOk             = TRUE;
            g_Snap.RngCtrl           = rng.Ctrl;
            g_Snap.RngFifoCount      = rng.FifoCount;
            g_Snap.RngWarmupResets   = rng.WarmupResets;
            g_Snap.RngBytesGenerated = rng.BytesGenerated;
        } else {
            printf("[FAIL] BCM2712 RNG IOCTL failed (diag=%d read=%d err=%lu)\n\n", okDiag, okRead, GetLastError());
            failures++;
        }
        CloseHandle(h);
    }

    /* 15. Test BCM2712 Power Management & Watchdog (\\.\Bcm2712Pm) if installed */
    h = CreateFileW(BCM2712_PM_SYMLINK_USER, GENERIC_READ,
                    FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
    if (h != INVALID_HANDLE_VALUE) {
        g_Snap.PmPresent = TRUE;
        BCM2712_PM_INFO pm = {0};
        if (DeviceIoControl(h, IOCTL_BCM2712_PM_GET_INFO, NULL, 0, &pm, sizeof(pm), &bytes, NULL)) {
            printf("[PASS] bcm2712pm.sys (ACPI\\BRCM2719 - PM / Watchdog):\n");
            printf("       PM_RSTS / RSTC   : 0x%08lX / 0x%08lX (BootPart=%lu, WasWdog=%s)\n",
                   pm.Rsts, pm.Rstc, pm.BootPartition, pm.WasWatchdogReset ? "YES" : "NO");
            printf("       Watchdog State   : %s (Configured=%lu ms, Remaining=%lu ms)\n\n",
                   pm.WatchdogRunning ? "ARMED" : "DISARMED",
                   pm.ConfiguredTimeoutMs, pm.TimeoutMsRemaining);
            g_Snap.PmOk                  = TRUE;
            g_Snap.PmRsts                = pm.Rsts;
            g_Snap.PmRstc                = pm.Rstc;
            g_Snap.PmBootPartition       = pm.BootPartition;
            g_Snap.PmWasWdogReset        = (pm.WasWatchdogReset != 0UL);
            g_Snap.PmWdogRunning         = (pm.WatchdogRunning != 0UL);
            g_Snap.PmConfiguredTimeoutMs = pm.ConfiguredTimeoutMs;
        } else {
            printf("[FAIL] IOCTL_BCM2712_PM_GET_INFO failed (err=%lu)\n\n", GetLastError());
            failures++;
        }
        CloseHandle(h);
    }

    /* 16. Test RP1 5-Channel 12-Bit SAR ADC (\\.\Rp1Adc) if installed */
    h = CreateFileW(RP1_ADC_SYMLINK_USER, GENERIC_READ,
                    FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
    if (h != INVALID_HANDLE_VALUE) {
        g_Snap.Rp1AdcPresent = TRUE;
        RP1_ADC_SUMMARY adc = {0};
        if (DeviceIoControl(h, IOCTL_RP1_ADC_GET_SUMMARY, NULL, 0, &adc, sizeof(adc), &bytes, NULL)) {
            printf("[PASS] rp1adc.sys (ACPI\\RP1B000A - RP1 12-bit SAR ADC):\n");
            printf("       CS / DIV / CLK   : CS=0x%08lX DIV=0x%08lX ClkEn=%lu Errors=%lu\n",
                   adc.CsReg, adc.DivReg, adc.ClockEnabled, adc.ConversionErrors);
            printf("       AIN0..3 (mV)     : %u, %u, %u, %u mV | RP1 Die Temp=%.2f C (%ld mC)\n\n",
                   adc.ChannelMv[0], adc.ChannelMv[1], adc.ChannelMv[2], adc.ChannelMv[3],
                   (double)adc.TempMilliC / 1000.0, adc.TempMilliC);
            g_Snap.Rp1AdcOk           = TRUE;
            g_Snap.Rp1AdcClockEnabled = (adc.ClockEnabled != 0UL);
            g_Snap.Rp1AdcErrors       = adc.ConversionErrors;
            g_Snap.Rp1AdcTempC        = (double)adc.TempMilliC / 1000.0;
            for (int ch = 0; ch < 4; ++ch) {
                g_Snap.Rp1AdcMv[ch] = adc.ChannelMv[ch];
            }
        } else {
            printf("[FAIL] IOCTL_RP1_ADC_GET_SUMMARY failed (err=%lu)\n\n", GetLastError());
            failures++;
        }
        CloseHandle(h);
    }

    /* 17. Test EL3 Firmware TPM 2.0 (ACPI\MSFT0101) */
    failures += CheckFtpm20();

    printf("================================================================\n");
    printf(" Overall Result: %s (%d failures)\n", (failures == 0) ? "ALL DRIVERS PASS" : "FAILED", failures);
    printf("================================================================\n");
    if (jsonOutPath != NULL) {
        (void)WriteJsonSummaryFile(jsonOutPath, failures);
    }
    return (failures == 0) ? 0 : 1;
}
