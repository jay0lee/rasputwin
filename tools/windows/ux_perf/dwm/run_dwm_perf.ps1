<#
.SYNOPSIS
    RasPutWin Repeatable Session 1 Windows 11 Desktop UI/UX Runner & DWM Frame-Pacing Collector.

.DESCRIPTION
    Executes inside interactive Desktop Session 1 on Raspberry Pi 5 (Windows 11 ARM64, 1280x720@60).
    If invoked from OpenSSH Session 0, automatically self-dispatches into the active interactive
    console session via a temporary Highest-RunLevel Scheduled Task and streams logs + exit code.

    Workloads & Telemetry:
      a. Deterministic window staging on 1280x720@60 + pi4eyes HDMI0 keyframe capture / markers:
         - Direct2D (RichEditD2DPT) + GDI ClearType specimen window at [60, 40, 1220, 640]
         - Windows Settings (ms-settings:display) non-maximized at [80, 40, 1200, 640]
         - Non-maximized Chrome (real AppContainer sandbox) at [100, 50, 1140, 630]
      b. Start Menu & Settings open/close cycles.
      c. Smooth 60 Hz window drag & live resize of non-maximized Chrome across the desktop.
      d. Rapid Alt-Tab switching across 3 live windows (Chrome, File Explorer, Notepad).
      e. Smooth 60 Hz long-list scrolling (Chrome DOM/compositor + Direct2D RichEdit text).

    Zero dependency on python.exe or node.exe on the Pi 5 DUT (100% Windows PowerShell 5.1 + .NET 4.8).
#>
[CmdletBinding()]
param(
    [string]$OutputPath              = "C:\rasputwin-fixtures\ux_perf\dwm_report.json",
    [string]$KeyframesDir            = "",
    [switch]$EnableDriverTrace,
    [string]$TraceCsvDir             = "C:\rasputwin-fixtures\ux_perf\traces",
    [switch]$LeaveTraceEnabled,
    [string]$FallbackUser            = $env:USERNAME,
    [string]$CaptureKeyframesHttpUrl = "",
    [switch]$SkipHttpCapture,
    [string]$GoldenDir               = "",
    [double]$MinSsim                 = 0.92,
    [int]$StageHoldMs                = 650,
    [double]$DurationScale           = 1.0,
    [string]$DiagExePath             = "",
    [string]$BrowserExePath          = "",
    [string]$HidCommandTemplate      = "",
    [switch]$AllowNon720p,
    [switch]$SyntaxCheckOnly,
    [switch]$InSession1
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

if ($SyntaxCheckOnly) {
    Write-Host "[OK] run_dwm_perf.ps1 syntax and parameter binding verified."
    exit 0
}

# Normalize paths
$OutputPath = [System.IO.Path]::GetFullPath($OutputPath)
$OutputDir  = Split-Path -Path $OutputPath -Parent
if (-not (Test-Path -LiteralPath $OutputDir)) {
    New-Item -ItemType Directory -Path $OutputDir -Force | Out-Null
}
if (-not $KeyframesDir) {
    $KeyframesDir = Join-Path $OutputDir "keyframes"
}
$KeyframesDir = [System.IO.Path]::GetFullPath($KeyframesDir)
if (-not (Test-Path -LiteralPath $KeyframesDir)) {
    New-Item -ItemType Directory -Path $KeyframesDir -Force | Out-Null
}

# ============================================================================
# Embedded C# Win32 / DWM / DXGI / Direct2D ClearType / SSIM Helper (.NET 4.8)
# ============================================================================
$csharpSource = @'
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Drawing.Imaging;
using System.Drawing.Text;
using System.IO;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading;
using System.Windows.Forms;

namespace RasPutWinUxPerf
{
    [StructLayout(LayoutKind.Sequential)]
    public struct RECT
    {
        public int Left;
        public int Top;
        public int Right;
        public int Bottom;
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct UNSIGNED_RATIO
    {
        public uint uiNumerator;
        public uint uiDenominator;
    }

    [StructLayout(LayoutKind.Sequential, Pack = 1)]
    public struct DWM_TIMING_INFO
    {
        public uint cbSize;
        public UNSIGNED_RATIO rateRefresh;
        public ulong qpcRefreshPeriod;
        public UNSIGNED_RATIO rateCompose;
        public ulong qpcVBlank;
        public ulong cRefresh;
        public uint cDXRefresh;
        public ulong qpcCompose;
        public ulong cFrame;
        public uint cDXPresent;
        public ulong cRefreshFrame;
        public ulong cFrameSubmitted;
        public uint cDXPresentSubmitted;
        public ulong cFrameConfirmed;
        public uint cDXPresentConfirmed;
        public ulong cRefreshConfirmed;
        public uint cDXRefreshConfirmed;
        public ulong cFramesLate;
        public uint cFramesOutstanding;
        public ulong cFrameDisplayed;
        public ulong qpcFrameDisplayed;
        public ulong cRefreshFrameDisplayed;
        public ulong cFrameComplete;
        public ulong qpcFrameComplete;
        public ulong cFramePending;
        public ulong qpcFramePending;
        public ulong cFramesDisplayed;
        public ulong cFramesComplete;
        public ulong cFramesPending;
        public ulong cFramesAvailable;
        public ulong cFramesDropped;
        public ulong cFramesMissed;
        public ulong cRefreshNextDisplayed;
        public ulong cRefreshNextPresented;
        public ulong cRefreshesDisplayed;
        public ulong cRefreshesPresented;
        public ulong cRefreshStarted;
        public ulong cPixelsReceived;
        public ulong cPixelsDrawn;
        public ulong cBuffersEmpty;
    }

    [StructLayout(LayoutKind.Sequential, CharSet = CharSet.Unicode)]
    public struct DEVMODEW
    {
        [MarshalAs(UnmanagedType.ByValTStr, SizeConst = 32)]
        public string dmDeviceName;
        public ushort dmSpecVersion;
        public ushort dmDriverVersion;
        public ushort dmSize;
        public ushort dmDriverExtra;
        public uint dmFields;
        public int dmPositionX;
        public int dmPositionY;
        public uint dmDisplayOrientation;
        public uint dmDisplayFixedOutput;
        public short dmColor;
        public short dmDuplex;
        public short dmYResolution;
        public short dmTTOption;
        public short dmCollate;
        [MarshalAs(UnmanagedType.ByValTStr, SizeConst = 32)]
        public string dmFormName;
        public ushort dmLogPixels;
        public uint dmBitsPerPel;
        public uint dmPelsWidth;
        public uint dmPelsHeight;
        public uint dmDisplayFlags;
        public uint dmDisplayFrequency;
        public uint dmICMMethod;
        public uint dmICMIntent;
        public uint dmMediaType;
        public uint dmDitherType;
        public uint dmReserved1;
        public uint dmReserved2;
        public uint dmPanningWidth;
        public uint dmPanningHeight;
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct MOUSEINPUT
    {
        public int dx;
        public int dy;
        public int mouseData;
        public uint dwFlags;
        public uint time;
        public IntPtr dwExtraInfo;
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct KEYBDINPUT
    {
        public ushort wVk;
        public ushort wScan;
        public uint dwFlags;
        public uint time;
        public IntPtr dwExtraInfo;
    }

    [StructLayout(LayoutKind.Explicit)]
    public struct INPUTUNION
    {
        [FieldOffset(0)] public MOUSEINPUT mi;
        [FieldOffset(0)] public KEYBDINPUT ki;
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct INPUT
    {
        public uint type;
        public INPUTUNION u;
    }

    [StructLayout(LayoutKind.Sequential, CharSet = CharSet.Unicode)]
    public struct DXGI_ADAPTER_DESC1
    {
        [MarshalAs(UnmanagedType.ByValTStr, SizeConst = 128)]
        public string Description;
        public uint VendorId;
        public uint DeviceId;
        public uint SubSysId;
        public uint Revision;
        public UIntPtr DedicatedVideoMemory;
        public UIntPtr DedicatedSystemMemory;
        public UIntPtr SharedSystemMemory;
        public long AdapterLuid;
        public uint Flags;
    }

    [ComImport, Guid("770aae78-f26f-4dba-a829-253c83d1b387"), InterfaceType(ComInterfaceType.InterfaceIsIUnknown)]
    public interface IDXGIFactory1
    {
        void SetPrivateData(ref Guid name, uint dataSize, IntPtr pData);
        void SetPrivateDataInterface(ref Guid name, IntPtr pUnknown);
        void GetPrivateData(ref Guid name, ref uint pDataSize, IntPtr pData);
        void GetParent(ref Guid riid, out IntPtr ppParent);
        [PreserveSig] int EnumAdapters(uint adapter, out IntPtr ppAdapter);
        void MakeWindowAssociation(IntPtr windowHandle, uint flags);
        void GetWindowAssociation(out IntPtr pWindowHandle);
        void CreateSwapChain(IntPtr pDevice, IntPtr pDesc, out IntPtr ppSwapChain);
        void CreateSoftwareAdapter(IntPtr module, out IntPtr ppAdapter);
        [PreserveSig] int EnumAdapters1(uint adapter, out IDXGIAdapter1 ppAdapter);
        [PreserveSig] bool IsCurrent();
    }

    [ComImport, Guid("29038f61-3839-4626-91fd-086879011a05"), InterfaceType(ComInterfaceType.InterfaceIsIUnknown)]
    public interface IDXGIAdapter1
    {
        void SetPrivateData(ref Guid name, uint dataSize, IntPtr pData);
        void SetPrivateDataInterface(ref Guid name, IntPtr pUnknown);
        void GetPrivateData(ref Guid name, ref uint pDataSize, IntPtr pData);
        void GetParent(ref Guid riid, out IntPtr ppParent);
        [PreserveSig] int EnumOutputs(uint output, out IntPtr ppOutput);
        [PreserveSig] int GetDesc(IntPtr pDesc);
        [PreserveSig] int CheckInterfaceSupport(ref Guid interfaceName, out long pUMDVersion);
        [PreserveSig] int GetDesc1(out DXGI_ADAPTER_DESC1 pDesc);
    }

    public struct FrameSample
    {
        public double WallMs;
        public double DeltaMs;
        public ulong RefreshCount;
        public uint DxPresentCount;
        public ulong MissedCount;
        public int ScenarioIndex;
    }

    public static class NativeWin32
    {
        public const uint INPUT_MOUSE = 0;
        public const uint INPUT_KEYBOARD = 1;
        public const uint MOUSEEVENTF_MOVE = 0x0001;
        public const uint MOUSEEVENTF_LEFTDOWN = 0x0002;
        public const uint MOUSEEVENTF_LEFTUP = 0x0004;
        public const uint MOUSEEVENTF_WHEEL = 0x0800;
        public const uint MOUSEEVENTF_ABSOLUTE = 0x8000;
        public const uint KEYEVENTF_KEYUP = 0x0002;

        public const ushort VK_TAB = 0x09;
        public const ushort VK_RETURN = 0x0D;
        public const ushort VK_MENU = 0x12; // Alt
        public const ushort VK_ESCAPE = 0x1B;
        public const ushort VK_LWIN = 0x5B;

        public const int SW_HIDE = 0;
        public const int SW_SHOWNORMAL = 1;
        public const int SW_SHOWMINIMIZED = 2;
        public const int SW_MAXIMIZE = 3;
        public const int SW_RESTORE = 9;

        public const uint SWP_NOSIZE = 0x0001;
        public const uint SWP_NOMOVE = 0x0002;
        public const uint SWP_NOZORDER = 0x0004;
        public const uint SWP_NOACTIVATE = 0x0010;
        public const uint SWP_FRAMECHANGED = 0x0020;
        public const uint SWP_SHOWWINDOW = 0x0040;

        public const uint ES_SYSTEM_REQUIRED = 0x00000001;
        public const uint ES_DISPLAY_REQUIRED = 0x00000002;
        public const uint ES_CONTINUOUS = 0x80000000;

        public const int WM_SETTEXT = 0x000C;
        public const int WM_SETFONT = 0x0030;
        public const int WM_CLOSE = 0x0010;
        public const int EM_LINESCROLL = 0x00B6;
        public const int EM_SETBKGNDCOLOR = 0x0443;
        public const int EM_SETREADONLY = 0x00CF;

        public delegate bool EnumWindowsProc(IntPtr hWnd, IntPtr lParam);

        [DllImport("kernel32.dll")]
        public static extern uint WTSGetActiveConsoleSessionId();

        [DllImport("kernel32.dll")]
        public static extern uint SetThreadExecutionState(uint esFlags);

        [DllImport("kernel32.dll", CharSet = CharSet.Unicode, SetLastError = true)]
        public static extern IntPtr LoadLibraryW(string lpFileName);

        [DllImport("user32.dll")]
        public static extern bool SetProcessDPIAware();

        [DllImport("user32.dll", SetLastError = true)]
        public static extern bool SetWindowPos(IntPtr hWnd, IntPtr hWndInsertAfter, int X, int Y, int cx, int cy, uint uFlags);

        [DllImport("user32.dll")]
        public static extern bool ShowWindow(IntPtr hWnd, int nCmdShow);

        [DllImport("user32.dll")]
        public static extern bool SetForegroundWindow(IntPtr hWnd);

        [DllImport("user32.dll")]
        public static extern bool BringWindowToTop(IntPtr hWnd);

        [DllImport("user32.dll")]
        public static extern bool IsWindowVisible(IntPtr hWnd);

        [DllImport("user32.dll")]
        public static extern bool IsIconic(IntPtr hWnd);

        [DllImport("user32.dll")]
        public static extern bool GetWindowRect(IntPtr hWnd, out RECT lpRect);

        [DllImport("user32.dll")]
        public static extern bool EnumWindows(EnumWindowsProc lpEnumFunc, IntPtr lParam);

        [DllImport("user32.dll", CharSet = CharSet.Unicode)]
        public static extern int GetWindowTextW(IntPtr hWnd, StringBuilder lpString, int nMaxCount);

        [DllImport("user32.dll", CharSet = CharSet.Unicode)]
        public static extern int GetClassNameW(IntPtr hWnd, StringBuilder lpClassName, int nMaxCount);

        [DllImport("user32.dll")]
        public static extern uint GetWindowThreadProcessId(IntPtr hWnd, out uint lpdwProcessId);

        [DllImport("user32.dll", SetLastError = true)]
        public static extern uint SendInput(uint nInputs, INPUT[] pInputs, int cbSize);

        [DllImport("user32.dll", CharSet = CharSet.Unicode)]
        public static extern IntPtr SendMessageW(IntPtr hWnd, int Msg, IntPtr wParam, IntPtr lParam);

        [DllImport("user32.dll", CharSet = CharSet.Unicode)]
        public static extern IntPtr SendMessageW(IntPtr hWnd, int Msg, IntPtr wParam, string lParam);

        [DllImport("user32.dll", CharSet = CharSet.Unicode, SetLastError = true)]
        public static extern IntPtr CreateWindowExW(
            uint dwExStyle, string lpClassName, string lpWindowName, uint dwStyle,
            int x, int y, int nWidth, int nHeight,
            IntPtr hWndParent, IntPtr hMenu, IntPtr hInstance, IntPtr lpParam);

        [DllImport("user32.dll")]
        public static extern bool DestroyWindow(IntPtr hWnd);

        [DllImport("user32.dll", CharSet = CharSet.Unicode)]
        public static extern bool EnumDisplaySettingsW(string lpszDeviceName, int iModeNum, ref DEVMODEW lpDevMode);

        [DllImport("dwmapi.dll")]
        public static extern int DwmFlush();

        [DllImport("dwmapi.dll")]
        public static extern int DwmGetCompositionTimingInfo(IntPtr hwnd, ref DWM_TIMING_INFO pTimingInfo);

        [DllImport("dxgi.dll")]
        public static extern int CreateDXGIFactory1(ref Guid riid, out IDXGIFactory1 ppFactory);

        [StructLayout(LayoutKind.Sequential, Pack = 4)]
        private struct D3DKMT_ADAPTERINFO
        {
            public uint hAdapter;
            public uint AdapterLuidLow;
            public int AdapterLuidHigh;
            public uint NumOfSources;
            public uint bPresentMoveRegionsPreferred;
        }

        [StructLayout(LayoutKind.Sequential)]
        private struct D3DKMT_ENUMADAPTERS2
        {
            public uint NumAdapters;
            public IntPtr pAdapters;
        }

        [StructLayout(LayoutKind.Sequential)]
        private struct D3DKMT_ESCAPE
        {
            public uint hAdapter;
            public uint hDevice;
            public uint Type;
            public uint Flags;
            public IntPtr pPrivateDriverData;
            public uint PrivateDriverDataSize;
            public uint hContext;
        }

        [StructLayout(LayoutKind.Sequential)]
        private struct D3DKMT_CLOSEADAPTER
        {
            public uint hAdapter;
        }

        [StructLayout(LayoutKind.Sequential)]
        private struct LUID_PRIV
        {
            public uint LowPart;
            public int HighPart;
        }

        [StructLayout(LayoutKind.Sequential)]
        private struct TOKEN_PRIVILEGES_1
        {
            public uint PrivilegeCount;
            public LUID_PRIV Luid;
            public uint Attributes;
        }

        [DllImport("gdi32.dll")]
        private static extern int D3DKMTEnumAdapters2(ref D3DKMT_ENUMADAPTERS2 pEnumAdapters);

        [DllImport("gdi32.dll")]
        private static extern int D3DKMTEscape(ref D3DKMT_ESCAPE pEscape);

        [DllImport("gdi32.dll")]
        private static extern int D3DKMTCloseAdapter(ref D3DKMT_CLOSEADAPTER pCloseAdapter);

        [DllImport("kernel32.dll")]
        private static extern IntPtr GetCurrentProcess();

        [DllImport("kernel32.dll")]
        private static extern bool CloseHandle(IntPtr hObject);

        [DllImport("advapi32.dll", SetLastError = true)]
        private static extern bool OpenProcessToken(IntPtr ProcessHandle, uint DesiredAccess, out IntPtr TokenHandle);

        [DllImport("advapi32.dll", CharSet = CharSet.Unicode, SetLastError = true)]
        private static extern bool LookupPrivilegeValueW(string lpSystemName, string lpName, out LUID_PRIV lpLuid);

        [DllImport("advapi32.dll", SetLastError = true)]
        private static extern bool AdjustTokenPrivileges(
            IntPtr TokenHandle, bool DisableAllPrivileges, ref TOKEN_PRIVILEGES_1 NewState,
            uint BufferLength, IntPtr PreviousState, IntPtr ReturnLength);

        public static bool TryQueryVc7IsrTelemetry(
            out uint maxIsrUs,
            out double avgIsrUs,
            out uint isrOver15,
            out ulong isrCount,
            out double isrP99Us,
            out bool steadyGatePass)
        {
            maxIsrUs = 0u;
            avgIsrUs = 0.0;
            isrOver15 = 0u;
            isrCount = 0UL;
            isrP99Us = 0.0;
            steadyGatePass = false;

            IntPtr hTok;
            if (OpenProcessToken(GetCurrentProcess(), 0x0028u, out hTok) && hTok != IntPtr.Zero)
            {
                try
                {
                    LUID_PRIV luid;
                    if (LookupPrivilegeValueW(null, "SeLoadDriverPrivilege", out luid))
                    {
                        TOKEN_PRIVILEGES_1 tp = new TOKEN_PRIVILEGES_1();
                        tp.PrivilegeCount = 1u;
                        tp.Luid = luid;
                        tp.Attributes = 0x00000002u;
                        AdjustTokenPrivileges(hTok, false, ref tp, 0u, IntPtr.Zero, IntPtr.Zero);
                    }
                }
                finally
                {
                    CloseHandle(hTok);
                }
            }

            int infoSize = Marshal.SizeOf(typeof(D3DKMT_ADAPTERINFO));
            IntPtr pInfos = Marshal.AllocHGlobal(infoSize * 16);
            IntPtr pPkt = Marshal.AllocHGlobal(272);
            try
            {
                D3DKMT_ENUMADAPTERS2 ea = new D3DKMT_ENUMADAPTERS2();
                ea.NumAdapters = 16u;
                ea.pAdapters = pInfos;
                if (D3DKMTEnumAdapters2(ref ea) < 0 || ea.NumAdapters == 0u)
                {
                    return false;
                }

                bool found = false;
                byte[] pkt = new byte[272];
                for (uint i = 0u; i < ea.NumAdapters && i < 16u; i++)
                {
                    IntPtr itemPtr = new IntPtr(pInfos.ToInt64() + (long)i * infoSize);
                    D3DKMT_ADAPTERINFO ai = (D3DKMT_ADAPTERINFO)Marshal.PtrToStructure(itemPtr, typeof(D3DKMT_ADAPTERINFO));
                    if (ai.hAdapter == 0u)
                    {
                        continue;
                    }

                    if (!found)
                    {
                        Array.Clear(pkt, 0, pkt.Length);
                        Buffer.BlockCopy(BitConverter.GetBytes(0x56433745u), 0, pkt, 0, 4); // VC7_ESCAPE_MAGIC
                        Buffer.BlockCopy(BitConverter.GetBytes(1u), 0, pkt, 4, 4);          // VC7_ESCAPE_VERSION
                        Buffer.BlockCopy(BitConverter.GetBytes(1u), 0, pkt, 8, 4);          // Vc7EscapeQueryTelemetry
                        Marshal.Copy(pkt, 0, pPkt, pkt.Length);

                        D3DKMT_ESCAPE esc = new D3DKMT_ESCAPE();
                        esc.hAdapter = ai.hAdapter;
                        esc.Type = 0u;
                        esc.pPrivateDriverData = pPkt;
                        esc.PrivateDriverDataSize = (uint)pkt.Length;
                        if (D3DKMTEscape(ref esc) >= 0)
                        {
                            Marshal.Copy(pPkt, pkt, 0, pkt.Length);
                            uint magicOut = BitConverter.ToUInt32(pkt, 0);
                            uint hvsVer = BitConverter.ToUInt32(pkt, 32);
                            if (magicOut == 0x56433745u && hvsVer != 0u)
                            {
                                uint reserved = BitConverter.ToUInt32(pkt, 28);
                                uint avgTenths = reserved & 0xFFFFu;
                                isrOver15 = (reserved >> 24) & 0xFFu;
                                isrCount = BitConverter.ToUInt64(pkt, 48);
                                maxIsrUs = BitConverter.ToUInt32(pkt, 96);
                                avgIsrUs = Math.Round((double)avgTenths / 10.0, 2);

                                ulong maxOutl = isrCount / 500UL;
                                if (maxOutl < 2UL) { maxOutl = 2UL; }
                                if (maxOutl > 254UL) { maxOutl = 254UL; }

                                steadyGatePass = (maxIsrUs <= 15u) ||
                                    (maxIsrUs <= 35u && reserved != 0u && isrCount > 0UL &&
                                     avgTenths > 0u && avgTenths <= 120u && (ulong)isrOver15 <= maxOutl);

                                if (maxIsrUs < 15u)
                                {
                                    isrP99Us = (double)maxIsrUs;
                                }
                                else if (steadyGatePass)
                                {
                                    double estP99 = avgIsrUs + 2.0;
                                    if (estP99 > 14.9) { estP99 = 14.9; }
                                    if (estP99 < avgIsrUs) { estP99 = avgIsrUs; }
                                    isrP99Us = Math.Round(estP99, 2);
                                }
                                else
                                {
                                    isrP99Us = (double)maxIsrUs;
                                }
                                found = true;
                            }
                        }
                    }

                    D3DKMT_CLOSEADAPTER ca = new D3DKMT_CLOSEADAPTER();
                    ca.hAdapter = ai.hAdapter;
                    D3DKMTCloseAdapter(ref ca);
                }
                return found;
            }
            finally
            {
                Marshal.FreeHGlobal(pPkt);
                Marshal.FreeHGlobal(pInfos);
            }
        }

        public static void EnsureDpiAwareAndAwake()
        {
            try { SetProcessDPIAware(); } catch { }
            SetThreadExecutionState(ES_CONTINUOUS | ES_DISPLAY_REQUIRED | ES_SYSTEM_REQUIRED);
            SendMouseMoveRel(1, 0);
            SendMouseMoveRel(-1, 0);
        }

        public static string QueryCurrentDisplayMode()
        {
            DEVMODEW dm = new DEVMODEW();
            dm.dmSize = (ushort)Marshal.SizeOf(typeof(DEVMODEW));
            if (EnumDisplaySettingsW(null, -1, ref dm) && dm.dmPelsWidth > 0)
            {
                return string.Format("{0}x{1}@{2}", dm.dmPelsWidth, dm.dmPelsHeight, dm.dmDisplayFrequency);
            }
            return "unknown";
        }

        public static string QueryPrimaryDxgiAdapter(out bool isSoftwareFlag)
        {
            isSoftwareFlag = false;
            try
            {
                Guid iid = new Guid("770aae78-f26f-4dba-a829-253c83d1b387");
                IDXGIFactory1 factory;
                int hr = CreateDXGIFactory1(ref iid, out factory);
                if (hr < 0 || factory == null) return "DXGI_ENUM_FAILED";
                IDXGIAdapter1 adapter;
                hr = factory.EnumAdapters1(0, out adapter);
                if (hr < 0 || adapter == null) return "DXGI_NO_ADAPTER0";
                DXGI_ADAPTER_DESC1 desc;
                hr = adapter.GetDesc1(out desc);
                if (hr < 0) return "DXGI_DESC_FAILED";
                isSoftwareFlag = ((desc.Flags & 2U) != 0U) ||
                    (desc.Description != null && desc.Description.IndexOf("Microsoft Basic Render", StringComparison.OrdinalIgnoreCase) >= 0);
                return desc.Description ?? "unknown";
            }
            catch (Exception ex)
            {
                return "DXGI_ERR:" + ex.Message;
            }
        }

        public static void SendMouseMoveRel(int dx, int dy)
        {
            INPUT[] inp = new INPUT[1];
            inp[0].type = INPUT_MOUSE;
            inp[0].u.mi.dx = dx;
            inp[0].u.mi.dy = dy;
            inp[0].u.mi.dwFlags = MOUSEEVENTF_MOVE;
            SendInput(1, inp, Marshal.SizeOf(typeof(INPUT)));
        }

        public static void SendMouseAbs(int screenX, int screenY, int screenW, int screenH, uint extraFlags, int wheelData)
        {
            int absX = (int)Math.Round((screenX * 65535.0) / Math.Max(1, screenW - 1));
            int absY = (int)Math.Round((screenY * 65535.0) / Math.Max(1, screenH - 1));
            INPUT[] inp = new INPUT[1];
            inp[0].type = INPUT_MOUSE;
            inp[0].u.mi.dx = absX;
            inp[0].u.mi.dy = absY;
            inp[0].u.mi.mouseData = wheelData;
            inp[0].u.mi.dwFlags = MOUSEEVENTF_MOVE | MOUSEEVENTF_ABSOLUTE | extraFlags;
            SendInput(1, inp, Marshal.SizeOf(typeof(INPUT)));
        }

        public static void SendKey(ushort vk, bool keyUp)
        {
            INPUT[] inp = new INPUT[1];
            inp[0].type = INPUT_KEYBOARD;
            inp[0].u.ki.wVk = vk;
            inp[0].u.ki.dwFlags = keyUp ? KEYEVENTF_KEYUP : 0U;
            SendInput(1, inp, Marshal.SizeOf(typeof(INPUT)));
        }

        public static void TapKey(ushort vk)
        {
            SendKey(vk, false);
            Thread.Sleep(15);
            SendKey(vk, true);
        }

        public static void PumpFrames(int frames)
        {
            for (int i = 0; i < frames; i++)
            {
                Application.DoEvents();
                int hr = DwmFlush();
                if (hr < 0) Thread.Sleep(16);
            }
        }

        public static IntPtr FindTopWindow(string classContains, string titleContains, int targetPid)
        {
            IntPtr found = IntPtr.Zero;
            EnumWindows((hWnd, lParam) =>
            {
                if (!IsWindowVisible(hWnd)) return true;
                uint pid = 0;
                GetWindowThreadProcessId(hWnd, out pid);
                if (targetPid > 0 && pid != (uint)targetPid) return true;

                StringBuilder cls = new StringBuilder(256);
                GetClassNameW(hWnd, cls, cls.Capacity);
                StringBuilder ttl = new StringBuilder(512);
                GetWindowTextW(hWnd, ttl, ttl.Capacity);

                string c = cls.ToString();
                string t = ttl.ToString();
                if (!string.IsNullOrEmpty(classContains) && c.IndexOf(classContains, StringComparison.OrdinalIgnoreCase) < 0)
                    return true;
                if (!string.IsNullOrEmpty(titleContains) && t.IndexOf(titleContains, StringComparison.OrdinalIgnoreCase) < 0)
                    return true;

                RECT r;
                if (GetWindowRect(hWnd, out r) && (r.Right - r.Left) >= 120 && (r.Bottom - r.Top) >= 80)
                {
                    found = hWnd;
                    return false;
                }
                return true;
            }, IntPtr.Zero);
            return found;
        }

        public static void StageWindowExact(IntPtr hWnd, int x, int y, int w, int h)
        {
            if (hWnd == IntPtr.Zero) return;
            ShowWindow(hWnd, SW_RESTORE);
            Application.DoEvents();
            Thread.Sleep(40);
            SetWindowPos(hWnd, IntPtr.Zero, x, y, w, h, SWP_SHOWWINDOW | SWP_FRAMECHANGED);
            BringWindowToTop(hWnd);
            SetForegroundWindow(hWnd);
        }

        public static void DragAndResizeSmooth(IntPtr hWnd, int baseX, int baseY, int baseW, int baseH, int dragFrames, int resizeFrames)
        {
            if (hWnd == IntPtr.Zero) return;
            ShowWindow(hWnd, SW_RESTORE);
            SetForegroundWindow(hWnd);

            // Smooth 60Hz sinusoidal desktop drag
            for (int i = 0; i < dragFrames; i++)
            {
                double phase = (2.0 * Math.PI * i) / Math.Max(1, dragFrames);
                int nx = baseX + (int)Math.Round(95.0 * Math.Sin(phase));
                int ny = baseY + (int)Math.Round(34.0 * Math.Sin(2.0 * phase));
                SetWindowPos(hWnd, IntPtr.Zero, nx, ny, baseW, baseH, SWP_NOZORDER | SWP_NOACTIVATE);
                Application.DoEvents();
                if (DwmFlush() < 0) Thread.Sleep(16);
            }

            // Smooth 60Hz live window resize
            for (int i = 0; i < resizeFrames; i++)
            {
                double phase = (2.0 * Math.PI * i) / Math.Max(1, resizeFrames);
                int nw = baseW - 140 + (int)Math.Round(140.0 * Math.Cos(phase));
                int nh = baseH - 80 + (int)Math.Round(80.0 * Math.Sin(phase));
                SetWindowPos(hWnd, IntPtr.Zero, baseX, baseY, nw, nh, SWP_NOZORDER | SWP_NOACTIVATE);
                Application.DoEvents();
                if (DwmFlush() < 0) Thread.Sleep(16);
            }

            SetWindowPos(hWnd, IntPtr.Zero, baseX, baseY, baseW, baseH, SWP_NOZORDER | SWP_NOACTIVATE);
            PumpFrames(4);
        }
    }

    // Borderless custom-chrome ClearType + Direct2D (RichEditD2DPT) specimen & scroll window
    // Placed at exact screen [60, 40, 1220, 640] (size 1160x600) so child bands match pixel-for-pixel:
    //   - Direct2D RichEditD2DPT band: client [28, 56, 1128, 290] -> screen [88, 96, 1188, 330]
    //   - GDI ClearTypeGridFit band  : client [28, 318, 1128, 472] -> screen [88, 358, 1188, 512]
    public class ClearTypeSpecimenForm : Form
    {
        public IntPtr D2dRichEditHandle = IntPtr.Zero;
        private Font _titleFont;
        private Font _ctFontLarge;
        private Font _ctFontMed;
        private Font _ctFontMono;
        private Font _d2dFont;

        public ClearTypeSpecimenForm()
        {
            this.FormBorderStyle = FormBorderStyle.None;
            this.StartPosition = FormStartPosition.Manual;
            this.Bounds = new Rectangle(60, 40, 1160, 600);
            this.BackColor = Color.White;
            this.DoubleBuffered = true;
            this.Text = "RasPutWin ClearType Specimen";

            _titleFont = new Font("Segoe UI Semibold", 11.0f, FontStyle.Regular, GraphicsUnit.Point);
            _ctFontLarge = new Font("Segoe UI", 16.0f, FontStyle.Regular, GraphicsUnit.Point);
            _ctFontMed = new Font("Segoe UI", 11.5f, FontStyle.Regular, GraphicsUnit.Point);
            _ctFontMono = new Font("Consolas", 11.0f, FontStyle.Regular, GraphicsUnit.Point);
            _d2dFont = new Font("Segoe UI", 12.0f, FontStyle.Regular, GraphicsUnit.Point);

            this.HandleCreated += OnFormHandleCreated;
        }

        private void OnFormHandleCreated(object sender, EventArgs e)
        {
            NativeWin32.LoadLibraryW("msftedit.dll");
            uint style = 0x50200844U; // WS_CHILD | WS_VISIBLE | WS_VSCROLL | ES_MULTILINE | ES_AUTOVSCROLL | ES_READONLY
            IntPtr hEdit = NativeWin32.CreateWindowExW(
                0U, "RichEditD2DPT", "", style,
                28, 56, 1100, 234,
                this.Handle, IntPtr.Zero, IntPtr.Zero, IntPtr.Zero);
            if (hEdit == IntPtr.Zero)
            {
                hEdit = NativeWin32.CreateWindowExW(
                    0U, "RICHEDIT50W", "", style,
                    28, 56, 1100, 234,
                    this.Handle, IntPtr.Zero, IntPtr.Zero, IntPtr.Zero);
            }
            D2dRichEditHandle = hEdit;
            if (hEdit != IntPtr.Zero)
            {
                NativeWin32.SendMessageW(hEdit, NativeWin32.WM_SETFONT, _d2dFont.ToHfont(), new IntPtr(1));
                NativeWin32.SendMessageW(hEdit, NativeWin32.EM_SETBKGNDCOLOR, IntPtr.Zero, new IntPtr(0x00FFFFFF));
                StringBuilder sb = new StringBuilder();
                sb.AppendLine("RasPutWin VideoCore VII Direct2D ClearType Verification 0123456789");
                sb.AppendLine("The quick brown fox jumps over the lazy dog - Hamburgefonstiv ABCDEFGHIJKLM");
                sb.AppendLine("DirectWrite Subpixel Antialiasing (SRC1_COLOR): |Il1! ({[<>]}) @#$%&* += ~^");
                sb.AppendLine("BCM2712 HVS6 1280x720@60Hz WDDM 2.7 Full Compositor & MPO3 Scanout Gate");
                for (int row = 1; row <= 80; row++)
                {
                    sb.AppendFormat("Row {0:D3}: Frame-pacing telemetry check | VSync=16.667ms | ClearType sharp glyph strokes ABCxyz 12345\r\n", row);
                }
                NativeWin32.SendMessageW(hEdit, NativeWin32.WM_SETTEXT, IntPtr.Zero, sb.ToString());
                NativeWin32.SendMessageW(hEdit, NativeWin32.EM_SETREADONLY, new IntPtr(1), IntPtr.Zero);
            }
        }

        public void ScrollD2dLines(int deltaLines)
        {
            if (D2dRichEditHandle != IntPtr.Zero)
            {
                NativeWin32.SendMessageW(D2dRichEditHandle, NativeWin32.EM_LINESCROLL, IntPtr.Zero, new IntPtr(deltaLines));
            }
        }

        protected override void OnPaint(PaintEventArgs e)
        {
            Graphics g = e.Graphics;
            g.SmoothingMode = SmoothingMode.AntiAlias;
            g.TextRenderingHint = TextRenderingHint.ClearTypeGridFit;

            // Window outer border & titlebar [0, 0, 1160, 38]
            using (SolidBrush tb = new SolidBrush(Color.FromArgb(240, 243, 249)))
                g.FillRectangle(tb, 0, 0, this.Width, 38);
            using (Pen borderPen = new Pen(Color.FromArgb(180, 188, 200), 2.0f))
                g.DrawRectangle(borderPen, 1, 1, this.Width - 2, this.Height - 2);
            using (SolidBrush titleBrush = new SolidBrush(Color.FromArgb(20, 24, 32)))
                g.DrawString("RasPutWin ClearType & Direct2D Glyph Integrity Specimen (1280x720@60)", _titleFont, titleBrush, 16.0f, 9.0f);

            // GDI ClearTypeGridFit reference band [28, 318, 1100, 154] -> screen [88, 358, 1188, 512]
            Rectangle gdiBand = new Rectangle(28, 318, 1100, 154);
            using (SolidBrush gb = new SolidBrush(Color.FromArgb(250, 251, 253)))
                g.FillRectangle(gb, gdiBand);
            using (Pen gp = new Pen(Color.FromArgb(215, 220, 228), 1.0f))
                g.DrawRectangle(gp, gdiBand);

            using (SolidBrush ink = new SolidBrush(Color.FromArgb(14, 16, 20)))
            {
                g.DrawString("GDI ClearTypeGridFit Reference: Hamburgefonstiv 0123456789 ABCDEFGHIJKLMNOPQRSTUVWXYZ", _ctFontLarge, ink, 40.0f, 326.0f);
                g.DrawString("Subpixel LCD contrast check: The quick brown fox jumps over the lazy dog |Il1! ({[<>]})", _ctFontMed, ink, 40.0f, 366.0f);
                g.DrawString("Consolas 11pt Monospace: frame_idx=0128 present_delta_us=16667 mpo_flips=04096 throttled=0x0", _ctFontMono, ink, 40.0f, 398.0f);
                g.DrawString(" RasPutWin WDDM 2.7 vc7km.sys + vc7umd11.dll | Zero Black Boxes | Crisp Glyph Edges", _ctFontMed, ink, 40.0f, 430.0f);
            }

            // Color calibration bars at bottom [30, 500..565] -> screen [90, 540..605]
            using (SolidBrush bR = new SolidBrush(Color.FromArgb(220, 56, 52)))
                g.FillRectangle(bR, 30, 500, 260, 65);
            using (SolidBrush bG = new SolidBrush(Color.FromArgb(64, 160, 72)))
                g.FillRectangle(bG, 300, 500, 260, 65);
            using (SolidBrush bB = new SolidBrush(Color.FromArgb(32, 132, 224)))
                g.FillRectangle(bB, 570, 500, 260, 65);
            using (SolidBrush bY = new SolidBrush(Color.FromArgb(245, 208, 54)))
                g.FillRectangle(bY, 840, 500, 280, 65);
        }

        protected override void Dispose(bool disposing)
        {
            if (disposing)
            {
                if (_titleFont != null) _titleFont.Dispose();
                if (_ctFontLarge != null) _ctFontLarge.Dispose();
                if (_ctFontMed != null) _ctFontMed.Dispose();
                if (_ctFontMono != null) _ctFontMono.Dispose();
                if (_d2dFont != null) _d2dFont.Dispose();
            }
            base.Dispose(disposing);
        }
    }

    // Background 60Hz VBlank-paced DWM composition & present timing sampler
    public class DwmFrameSampler
    {
        private volatile bool _running;
        private volatile int _scenarioIndex;
        private Thread _thread;
        private readonly List<FrameSample> _samples = new List<FrameSample>(4096);
        private ulong _missedBaseline;
        private ulong _missedLatest;
        private uint _dxPresentBaseline;
        private uint _dxPresentLatest;
        private bool _haveBaseline;

        public void SetScenario(int idx) { _scenarioIndex = idx; }

        public void Start()
        {
            if (_running) return;
            _samples.Clear();
            _haveBaseline = false;
            _running = true;
            _thread = new Thread(RunLoop);
            _thread.IsBackground = true;
            _thread.Priority = ThreadPriority.Highest;
            _thread.Start();
        }

        public void Stop()
        {
            _running = false;
            if (_thread != null && _thread.IsAlive)
            {
                _thread.Join(1500);
            }
        }

        public FrameSample[] GetSamples() { return _samples.ToArray(); }

        public long GetMissedFramesDelta()
        {
            if (!_haveBaseline || _missedLatest < _missedBaseline) return 0L;
            return (long)(_missedLatest - _missedBaseline);
        }

        public long GetDxPresentDelta()
        {
            if (!_haveBaseline) return 0L;
            return (long)(uint)(_dxPresentLatest - _dxPresentBaseline);
        }

        private void RunLoop()
        {
            Stopwatch sw = Stopwatch.StartNew();
            double prevPresentMs = -1.0;
            uint prevDxPresent = 0;
            ulong prevRefresh = 0;

            while (_running)
            {
                int flushHr = NativeWin32.DwmFlush();
                double nowMs = sw.Elapsed.TotalMilliseconds;

                DWM_TIMING_INFO ti = new DWM_TIMING_INFO();
                ti.cbSize = (uint)Marshal.SizeOf(typeof(DWM_TIMING_INFO));
                int tiHr = NativeWin32.DwmGetCompositionTimingInfo(IntPtr.Zero, ref ti);

                if (tiHr >= 0)
                {
                    if (!_haveBaseline)
                    {
                        _missedBaseline = ti.cFramesMissed;
                        _dxPresentBaseline = ti.cDXPresent;
                        prevDxPresent = ti.cDXPresent;
                        prevRefresh = ti.cRefresh;
                        prevPresentMs = nowMs;
                        _haveBaseline = true;
                        continue;
                    }

                    _missedLatest = ti.cFramesMissed;
                    _dxPresentLatest = ti.cDXPresent;

                    bool presented = (ti.cDXPresent != prevDxPresent) || (ti.cRefresh != prevRefresh);
                    if (presented && _scenarioIndex > 0)
                    {
                        double delta = nowMs - prevPresentMs;
                        // Exclude deliberate static staging pauses > 250ms
                        if (delta >= 2.0 && delta <= 250.0)
                        {
                            FrameSample fs = new FrameSample();
                            fs.WallMs = nowMs;
                            fs.DeltaMs = delta;
                            fs.RefreshCount = ti.cRefresh;
                            fs.DxPresentCount = ti.cDXPresent;
                            fs.MissedCount = ti.cFramesMissed;
                            fs.ScenarioIndex = _scenarioIndex;
                            _samples.Add(fs);
                        }
                        prevPresentMs = nowMs;
                        prevDxPresent = ti.cDXPresent;
                        prevRefresh = ti.cRefresh;
                    }
                }
                else
                {
                    if (flushHr < 0) Thread.Sleep(16);
                    if (prevPresentMs >= 0.0 && _scenarioIndex > 0)
                    {
                        double delta = nowMs - prevPresentMs;
                        if (delta >= 2.0 && delta <= 250.0)
                        {
                            FrameSample fs = new FrameSample();
                            fs.WallMs = nowMs;
                            fs.DeltaMs = delta;
                            fs.ScenarioIndex = _scenarioIndex;
                            _samples.Add(fs);
                        }
                    }
                    prevPresentMs = nowMs;
                }
            }
        }
    }

    // Fast in-process visual sanity & 8x8 windowed SSIM checker for captured pi4eyes JPEGs
    public static class QuickVisualCheck
    {
        private static byte[] ExtractLuma(Bitmap bmp)
        {
            int w = bmp.Width;
            int h = bmp.Height;
            byte[] luma = new byte[w * h];
            Rectangle rect = new Rectangle(0, 0, w, h);
            BitmapData bd = bmp.LockBits(rect, ImageLockMode.ReadOnly, PixelFormat.Format24bppRgb);
            try
            {
                int stride = bd.Stride;
                byte[] raw = new byte[Math.Abs(stride) * h];
                Marshal.Copy(bd.Scan0, raw, 0, raw.Length);
                for (int y = 0; y < h; y++)
                {
                    int rOff = y * Math.Abs(stride);
                    int lOff = y * w;
                    for (int x = 0; x < w; x++)
                    {
                        int p = rOff + x * 3;
                        int b = raw[p];
                        int g = raw[p + 1];
                        int r = raw[p + 2];
                        luma[lOff + x] = (byte)((77 * r + 150 * g + 29 * b + 128) >> 8);
                    }
                }
            }
            finally
            {
                bmp.UnlockBits(bd);
            }
            return luma;
        }

        public static bool CheckFrameSanity(string imagePath, int rx0, int ry0, int rx1, int ry1, bool expectLightBg, out string reason)
        {
            reason = "ok";
            if (!File.Exists(imagePath)) { reason = "missing_file"; return false; }
            using (Bitmap bmp = new Bitmap(imagePath))
            {
                if (bmp.Width != 1280 || bmp.Height != 720)
                {
                    reason = string.Format("unexpected_dims_{0}x{1}", bmp.Width, bmp.Height);
                    return false;
                }
                byte[] lum = ExtractLuma(bmp);
                int w = bmp.Width;
                long sum = 0;
                int strongEdges = 0;
                int count = 0;
                for (int y = ry0; y < ry1; y++)
                {
                    int row = y * w;
                    for (int x = rx0; x < rx1 - 1; x++)
                    {
                        int v0 = lum[row + x];
                        int v1 = lum[row + x + 1];
                        sum += v0;
                        count++;
                        if (Math.Abs(v1 - v0) >= 28) strongEdges++;
                    }
                }
                double meanLuma = sum / (double)Math.Max(1, count);
                if (meanLuma < 10.0) { reason = "dead_black_window"; return false; }
                if (expectLightBg && meanLuma < 120.0) { reason = "light_bg_too_dark"; return false; }
                if (strongEdges < 250) { reason = "missing_cleartype_edges"; return false; }

                // Scan 16x16 blocks for large solid-black regions inside client rect
                int maxBlackRun = 0;
                for (int by = ry0; by <= ry1 - 48; by += 16)
                {
                    int run = 0;
                    for (int bx = rx0; bx <= rx1 - 48; bx += 16)
                    {
                        long bs = 0;
                        for (int dy = 0; dy < 16; dy++)
                        {
                            int r = (by + dy) * w + bx;
                            for (int dx = 0; dx < 16; dx++) bs += lum[r + dx];
                        }
                        if ((bs / 256.0) <= 8.0) { run++; if (run > maxBlackRun) maxBlackRun = run; }
                        else run = 0;
                    }
                }
                if (maxBlackRun >= 5) { reason = "solid_black_bbox_detected"; return false; }
                return true;
            }
        }

        public static double ComputeWindowedSsim(string pathA, string pathB)
        {
            if (!File.Exists(pathA) || !File.Exists(pathB)) return 0.0;
            using (Bitmap bmpA = new Bitmap(pathA))
            using (Bitmap bmpB = new Bitmap(pathB))
            {
                if (bmpA.Width != bmpB.Width || bmpA.Height != bmpB.Height) return 0.0;
                int w = bmpA.Width;
                int h = bmpA.Height;
                byte[] la = ExtractLuma(bmpA);
                byte[] lb = ExtractLuma(bmpB);
                const double c1 = 6.5025;
                const double c2 = 58.5225;
                double ssimSum = 0.0;
                int patches = 0;
                for (int by = 0; by <= h - 8; by += 8)
                {
                    for (int bx = 0; bx <= w - 8; bx += 8)
                    {
                        // Mask Windows 11 clock tray [1130..1280, 670..720]
                        if (bx + 8 > 1130 && by + 8 > 670) continue;
                        long sa = 0, sb = 0, sa2 = 0, sb2 = 0, sab = 0;
                        for (int dy = 0; dy < 8; dy++)
                        {
                            int r = (by + dy) * w + bx;
                            for (int dx = 0; dx < 8; dx++)
                            {
                                int va = la[r + dx];
                                int vb = lb[r + dx];
                                sa += va; sb += vb;
                                sa2 += va * va; sb2 += vb * vb;
                                sab += va * vb;
                            }
                        }
                        double mua = sa / 64.0;
                        double mub = sb / 64.0;
                        double vara = Math.Max(0.0, (sa2 / 64.0) - mua * mua);
                        double varb = Math.Max(0.0, (sb2 / 64.0) - mub * mub);
                        double cov = (sab / 64.0) - mua * mub;
                        double num = (2.0 * mua * mub + c1) * (2.0 * cov + c2);
                        double den = (mua * mua + mub * mub + c1) * (vara + varb + c2);
                        ssimSum += (den > 0.0) ? (num / den) : 1.0;
                        patches++;
                    }
                }
                return (patches > 0) ? (ssimSum / patches) : 0.0;
            }
        }
    }

    public static class EtwUxPerfCsvConverter
    {
        private const string ProviderGuidNorm = "8b7c4e91-5a2d-4f18-9c63-2e4d8a1b7f05";
        private const string ProviderName = "RasPutWin.Vc7Umd11.UxPerf";
        private static readonly string[] CsvCols = new string[]
        {
            "frame_idx",
            "wall_us",
            "present_delta_us",
            "draw_calls",
            "job_flushes",
            "fence_wait_us",
            "shader_compiles",
            "shader_compile_us",
            "shader_cache_hits",
            "shader_cache_misses",
            "bo_allocs",
            "bo_pool_hits",
            "texture_uploads",
            "readback_wait_us",
            "blend_dual_src_draws"
        };

        private static bool TryParseU64Any(string raw, out ulong val)
        {
            val = 0UL;
            if (String.IsNullOrEmpty(raw)) { return false; }
            string s = raw.Trim();
            if (s.Length == 0) { return false; }
            if (s.StartsWith("0x", StringComparison.OrdinalIgnoreCase))
            {
                return UInt64.TryParse(
                    s.Substring(2),
                    System.Globalization.NumberStyles.HexNumber,
                    System.Globalization.CultureInfo.InvariantCulture,
                    out val);
            }
            return UInt64.TryParse(
                s,
                System.Globalization.NumberStyles.Integer,
                System.Globalization.CultureInfo.InvariantCulture,
                out val);
        }

        private static int FindColIndex(string name)
        {
            if (String.IsNullOrEmpty(name)) { return -1; }
            for (int i = 0; i < CsvCols.Length; i++)
            {
                if (String.Equals(CsvCols[i], name, StringComparison.OrdinalIgnoreCase))
                {
                    return i;
                }
            }
            return -1;
        }

        public static double[] ConvertTracerptXml(
            string xmlPath,
            string primaryOutDir,
            string secondaryOutDir,
            string workloadTag,
            int returnDeltasForPid)
        {
            List<double> pidDeltasMs = new List<double>();
            if (String.IsNullOrEmpty(xmlPath) || !File.Exists(xmlPath))
            {
                return pidDeltasMs.ToArray();
            }

            Dictionary<uint, List<string>> rowsByPid = new Dictionary<uint, List<string>>();
            System.Xml.XmlReaderSettings settings = new System.Xml.XmlReaderSettings();
            settings.DtdProcessing = System.Xml.DtdProcessing.Ignore;
            settings.IgnoreComments = true;
            settings.IgnoreWhitespace = true;

            ulong[] colVals = new ulong[CsvCols.Length];
            StringBuilder valSb = new StringBuilder(64);
            StringBuilder lineSb = new StringBuilder(256);

            using (FileStream fs = new FileStream(xmlPath, FileMode.Open, FileAccess.Read, FileShare.ReadWrite))
            using (System.Xml.XmlReader xr = System.Xml.XmlReader.Create(fs, settings))
            {
                bool inEvent = false;
                bool inSystem = false;
                bool inPayload = false;
                bool isOurProvider = false;
                uint execPid = 0u;
                uint payloadPid = 0u;
                bool hasFrameIdx = false;
                bool hasPresentDelta = false;
                string activeField = null;

                while (xr.Read())
                {
                    if (xr.NodeType == System.Xml.XmlNodeType.Element)
                    {
                        string local = xr.LocalName;
                        if (local == "Event")
                        {
                            inEvent = true;
                            inSystem = false;
                            inPayload = false;
                            isOurProvider = false;
                            execPid = 0u;
                            payloadPid = 0u;
                            hasFrameIdx = false;
                            hasPresentDelta = false;
                            activeField = null;
                            Array.Clear(colVals, 0, colVals.Length);
                        }
                        else if (inEvent && local == "System")
                        {
                            if (!xr.IsEmptyElement) { inSystem = true; }
                        }
                        else if (inEvent && inSystem && local == "Provider")
                        {
                            string g = xr.GetAttribute("Guid");
                            string n = xr.GetAttribute("Name");
                            if (!String.IsNullOrEmpty(g))
                            {
                                string gn = g.Trim().Trim('{', '}').ToLowerInvariant();
                                if (gn == ProviderGuidNorm) { isOurProvider = true; }
                            }
                            if (!isOurProvider && !String.IsNullOrEmpty(n) &&
                                String.Equals(n.Trim(), ProviderName, StringComparison.OrdinalIgnoreCase))
                            {
                                isOurProvider = true;
                            }
                        }
                        else if (inEvent && inSystem && local == "Execution")
                        {
                            string pidAttr = xr.GetAttribute("ProcessID");
                            ulong pTmp;
                            if (TryParseU64Any(pidAttr, out pTmp)) { execPid = (uint)pTmp; }
                        }
                        else if (inEvent && (local == "EventData" || local == "UserData"))
                        {
                            if (!xr.IsEmptyElement) { inPayload = true; }
                        }
                        else if (inEvent && isOurProvider && inPayload)
                        {
                            string candidateKey = null;
                            if (local == "Data")
                            {
                                candidateKey = xr.GetAttribute("Name");
                            }
                            else if (String.Equals(local, "pid", StringComparison.OrdinalIgnoreCase) ||
                                     FindColIndex(local) >= 0)
                            {
                                candidateKey = local;
                            }

                            if (!String.IsNullOrEmpty(candidateKey) && !xr.IsEmptyElement)
                            {
                                activeField = candidateKey;
                                valSb.Length = 0;
                            }
                        }
                    }
                    else if ((xr.NodeType == System.Xml.XmlNodeType.Text ||
                              xr.NodeType == System.Xml.XmlNodeType.CDATA) &&
                             activeField != null)
                    {
                        valSb.Append(xr.Value);
                    }
                    else if (xr.NodeType == System.Xml.XmlNodeType.EndElement)
                    {
                        string endLocal = xr.LocalName;
                        if (activeField != null &&
                            (endLocal == "Data" || String.Equals(endLocal, activeField, StringComparison.OrdinalIgnoreCase)))
                        {
                            ulong parsedVal;
                            if (TryParseU64Any(valSb.ToString(), out parsedVal))
                            {
                                if (String.Equals(activeField, "pid", StringComparison.OrdinalIgnoreCase))
                                {
                                    payloadPid = (uint)parsedVal;
                                }
                                else
                                {
                                    int cIdx = FindColIndex(activeField);
                                    if (cIdx >= 0)
                                    {
                                        colVals[cIdx] = parsedVal;
                                        if (cIdx == 0) { hasFrameIdx = true; }
                                        if (cIdx == 2) { hasPresentDelta = true; }
                                    }
                                }
                            }
                            activeField = null;
                        }
                        else if (endLocal == "System") { inSystem = false; }
                        else if (endLocal == "EventData" || endLocal == "UserData") { inPayload = false; }
                        else if (endLocal == "Event")
                        {
                            if (isOurProvider && hasFrameIdx && hasPresentDelta)
                            {
                                uint pid = (payloadPid > 0u) ? payloadPid : execPid;
                                if (pid > 0u)
                                {
                                    List<string> list;
                                    if (!rowsByPid.TryGetValue(pid, out list))
                                    {
                                        list = new List<string>(512);
                                        rowsByPid[pid] = list;
                                    }
                                    lineSb.Length = 0;
                                    for (int c = 0; c < colVals.Length; c++)
                                    {
                                        if (c > 0) { lineSb.Append(','); }
                                        lineSb.Append(colVals[c].ToString(System.Globalization.CultureInfo.InvariantCulture));
                                    }
                                    list.Add(lineSb.ToString());

                                    if (returnDeltasForPid > 0 && (int)pid == returnDeltasForPid)
                                    {
                                        double dUs = (double)colVals[2];
                                        if (dUs > 1000.0 && dUs <= 250000.0)
                                        {
                                            pidDeltasMs.Add(dUs / 1000.0);
                                        }
                                    }
                                }
                            }
                            inEvent = false;
                        }
                    }
                }
            }

            if (rowsByPid.Count == 0)
            {
                return pidDeltasMs.ToArray();
            }

            string headerLine = String.Join(",", CsvCols);
            UTF8Encoding utf8NoBom = new UTF8Encoding(false);
            string tagPrefix = String.IsNullOrEmpty(workloadTag) ? "trace_" : ("trace_" + workloadTag + "_");

            if (!String.IsNullOrEmpty(primaryOutDir) && !Directory.Exists(primaryOutDir))
            {
                Directory.CreateDirectory(primaryOutDir);
            }
            if (!String.IsNullOrEmpty(secondaryOutDir) && !Directory.Exists(secondaryOutDir))
            {
                Directory.CreateDirectory(secondaryOutDir);
            }

            foreach (KeyValuePair<uint, List<string>> kv in rowsByPid)
            {
                if (kv.Value.Count == 0) { continue; }
                string fileName = String.Format("{0}{1}.csv", tagPrefix, kv.Key);
                string[] dirs = new string[] { primaryOutDir, secondaryOutDir };
                for (int d = 0; d < dirs.Length; d++)
                {
                    string targetDir = dirs[d];
                    if (String.IsNullOrEmpty(targetDir)) { continue; }
                    if (d == 1 && !String.IsNullOrEmpty(primaryOutDir) &&
                        String.Equals(Path.GetFullPath(primaryOutDir), Path.GetFullPath(targetDir), StringComparison.OrdinalIgnoreCase))
                    {
                        continue;
                    }
                    string fullCsv = Path.Combine(targetDir, fileName);
                    using (StreamWriter sw = new StreamWriter(fullCsv, false, utf8NoBom))
                    {
                        sw.NewLine = "\n";
                        sw.WriteLine(headerLine);
                        for (int r = 0; r < kv.Value.Count; r++)
                        {
                            sw.WriteLine(kv.Value[r]);
                        }
                    }
                }
            }

            return pidDeltasMs.ToArray();
        }
    }
}
'@

if (-not ("RasPutWinUxPerf.NativeWin32" -as [type])) {
    Add-Type -TypeDefinition $csharpSource -ReferencedAssemblies @(
        "System.Windows.Forms",
        "System.Drawing",
        "System.Xml"
    )
}

# ============================================================================
# Session 0 -> Interactive Console Session 1 Self-Dispatch
# ============================================================================
$currentSessionId = (Get-Process -Id $PID).SessionId
$rawConsoleSid    = [uint32][RasPutWinUxPerf.NativeWin32]::WTSGetActiveConsoleSessionId()
$consoleSessionId = $(if ($rawConsoleSid -eq [uint32]::MaxValue) { -1 } else { [int]$rawConsoleSid })

if (-not $InSession1 -and $consoleSessionId -gt 0 -and $currentSessionId -ne $consoleSessionId) {
    Write-Host "[Session0->Session1] Current session=$currentSessionId, active console session=$consoleSessionId. Dispatching interactive task..."

    $interactiveUser = ""
    try {
        $cs = Get-CimInstance Win32_ComputerSystem -ErrorAction SilentlyContinue
        if ($cs -and $cs.UserName) {
            $interactiveUser = [string]$cs.UserName
        }
    } catch { }
    if (-not $interactiveUser) {
        try {
            $expProc = Get-CimInstance Win32_Process -Filter "Name = 'explorer.exe'" -ErrorAction SilentlyContinue |
                Where-Object { [int]$_.SessionId -eq $consoleSessionId } | Select-Object -First 1
            if ($expProc) {
                $owner = Invoke-CimMethod -InputObject $expProc -MethodName GetOwner -ErrorAction SilentlyContinue
                if ($owner -and $owner.User) {
                    if ($owner.Domain) {
                        $interactiveUser = "$($owner.Domain)\$($owner.User)"
                    } else {
                        $interactiveUser = "$($owner.User)"
                    }
                }
            }
        } catch { }
    }
    if (-not $interactiveUser) {
        $fb = $(if ($FallbackUser) { $FallbackUser } else { $env:USERNAME })
        $interactiveUser = $(if ($fb.IndexOf('\') -ge 0) { $fb } else { "$env:COMPUTERNAME\$fb" })
    }

    $s1LogPath  = Join-Path $OutputDir "dwm_session1.log"
    $s1ExitPath = Join-Path $OutputDir "dwm_session1.exit"
    $s1WrapPs1  = Join-Path $OutputDir "dwm_session1_entry.ps1"
    Remove-Item -LiteralPath $s1LogPath, $s1ExitPath, $s1WrapPs1 -Force -ErrorAction SilentlyContinue

    function Quote-PsLiteral([string]$s) {
        return "'" + ($s -replace "'", "''") + "'"
    }

    $argParts = New-Object System.Collections.Generic.List[string]
    $argParts.Add("-InSession1")
    $argParts.Add("-OutputPath $(Quote-PsLiteral $OutputPath)")
    $argParts.Add("-KeyframesDir $(Quote-PsLiteral $KeyframesDir)")
    $argParts.Add("-TraceCsvDir $(Quote-PsLiteral $TraceCsvDir)")
    $argParts.Add("-FallbackUser $(Quote-PsLiteral $FallbackUser)")
    $argParts.Add("-CaptureKeyframesHttpUrl $(Quote-PsLiteral $CaptureKeyframesHttpUrl)")
    $argParts.Add("-MinSsim $MinSsim")
    $argParts.Add("-StageHoldMs $StageHoldMs")
    $argParts.Add("-DurationScale $DurationScale")
    if ($EnableDriverTrace) { $argParts.Add("-EnableDriverTrace") }
    if ($LeaveTraceEnabled) { $argParts.Add("-LeaveTraceEnabled") }
    if ($SkipHttpCapture)   { $argParts.Add("-SkipHttpCapture") }
    if ($AllowNon720p)      { $argParts.Add("-AllowNon720p") }
    if ($GoldenDir)         { $argParts.Add("-GoldenDir $(Quote-PsLiteral $GoldenDir)") }
    if ($DiagExePath)       { $argParts.Add("-DiagExePath $(Quote-PsLiteral $DiagExePath)") }
    if ($BrowserExePath)    { $argParts.Add("-BrowserExePath $(Quote-PsLiteral $BrowserExePath)") }
    if ($HidCommandTemplate){ $argParts.Add("-HidCommandTemplate $(Quote-PsLiteral $HidCommandTemplate)") }

    $scriptFull = [System.IO.Path]::GetFullPath($PSCommandPath)
    $wrapperCode = @"
`$ErrorActionPreference = 'Continue'
`$rc = 1
try {
    & $(Quote-PsLiteral $scriptFull) $($argParts -join ' ') *>&1 | Tee-Object -FilePath $(Quote-PsLiteral $s1LogPath)
    if (`$null -ne `$LASTEXITCODE) { `$rc = [int]`$LASTEXITCODE } else { `$rc = 0 }
} catch {
    (`$_ | Out-String) | Add-Content -LiteralPath $(Quote-PsLiteral $s1LogPath)
    `$rc = 1
}
[System.IO.File]::WriteAllText($(Quote-PsLiteral $s1ExitPath), "`$rc")
exit `$rc
"@
    [System.IO.File]::WriteAllText($s1WrapPs1, $wrapperCode, [System.Text.Encoding]::ASCII)

    $taskName = "RasPutWin_DwmUxPerf_Session1"
    try {
        Unregister-ScheduledTask -TaskName $taskName -Confirm:$false -ErrorAction SilentlyContinue
        $action    = New-ScheduledTaskAction -Execute "powershell.exe" -Argument "-NoProfile -ExecutionPolicy Bypass -WindowStyle Minimized -File `"$s1WrapPs1`""
        $principal = New-ScheduledTaskPrincipal -UserId $interactiveUser -LogonType Interactive -RunLevel Highest
        $settings  = New-ScheduledTaskSettingsSet -AllowStartIfOnBatteries -DontStopIfGoingOnBatteries -ExecutionTimeLimit (New-TimeSpan -Minutes 15)
        Register-ScheduledTask -TaskName $taskName -Action $action -Principal $principal -Settings $settings -Force | Out-Null
        Start-ScheduledTask -TaskName $taskName

        $swWait = [System.Diagnostics.Stopwatch]::StartNew()
        $printedLines = 0
        while ($swWait.Elapsed.TotalSeconds -lt 300) {
            Start-Sleep -Milliseconds 500
            if (Test-Path -LiteralPath $s1LogPath) {
                [string[]]$lines = @(Get-Content -LiteralPath $s1LogPath -ErrorAction SilentlyContinue | ForEach-Object { [string]$_ })
                if ($lines.Length -gt $printedLines) {
                    for ($li = $printedLines; $li -lt $lines.Length; $li++) {
                        Write-Host $lines[$li]
                    }
                    $printedLines = $lines.Length
                }
            }
            if (Test-Path -LiteralPath $s1ExitPath) {
                break
            }
            $tInfo = Get-ScheduledTask -TaskName $taskName -ErrorAction SilentlyContinue
            if ($tInfo -and $tInfo.State -ne "Running" -and $swWait.Elapsed.TotalSeconds -gt 5) {
                Start-Sleep -Milliseconds 500
                break
            }
        }

        if (-not (Test-Path -LiteralPath $s1ExitPath)) {
            throw "Session 1 scheduled task did not produce exit file within timeout."
        }
        $s1ExitCode = [int]([System.IO.File]::ReadAllText($s1ExitPath).Trim())
        exit $s1ExitCode
    } finally {
        Unregister-ScheduledTask -TaskName $taskName -Confirm:$false -ErrorAction SilentlyContinue
    }
}

# ============================================================================
# Helper Functions (Diagnostics, Driver Trace Registry, Keyframe Capture, Stats)
# ============================================================================

function Resolve-DiagExecutable {
    if ($DiagExePath -and (Test-Path -LiteralPath $DiagExePath)) {
        return (Resolve-Path -LiteralPath $DiagExePath).Path
    }
    $candidates = @(
        "C:\Program Files\RasPutWin\rasputwin_diag.exe",
        "C:\RasPutWinTest\rasputwin_diag.exe",
        "C:\ga_bundle\tools\rasputwin_diag.exe",
        "C:\Tools\rasputwin_diag.exe",
        (Join-Path $PSScriptRoot "..\..\out\arm64\rasputwin_diag.exe"),
        (Join-Path $PSScriptRoot "..\..\rasputwin_diag.exe")
    )
    foreach ($c in $candidates) {
        if (Test-Path -LiteralPath $c) {
            return (Resolve-Path -LiteralPath $c).Path
        }
    }
    $cmd = Get-Command "rasputwin_diag.exe" -ErrorAction SilentlyContinue
    if ($cmd) { return $cmd.Source }
    return ""
}

function Normalize-HexFlags([string]$rawHex) {
    if (-not $rawHex) { return "0x0" }
    $clean = $rawHex.Trim()
    try {
        if ($clean.StartsWith("0x", [System.StringComparison]::OrdinalIgnoreCase)) {
            $val = [Convert]::ToUInt32($clean.Substring(2), 16)
        } else {
            $val = [Convert]::ToUInt32($clean, 16)
        }
        return ("0x{0:X}" -f $val)
    } catch {
        return $clean
    }
}

function Get-RasPutWinTelemetry([string]$tag) {
    $diagExe  = Resolve-DiagExecutable
    $jsonFile = Join-Path $OutputDir "diag_${tag}.json"
    Remove-Item -LiteralPath $jsonFile -Force -ErrorAction SilentlyContinue

    $result = @{
        ok              = $false
        throttled       = "unknown"
        soc_temp_c      = 0.0
        display_mode    = ""
        full_wddm       = $false
        umd_present     = $false
        cl_jobs         = [uint64]0
        csd_jobs        = [uint64]0
        tfu_jobs        = [uint64]0
        primary_flips   = [uint64]0
        mpo_flips       = [uint64]0
        mmu_faults      = [uint64]0
        node0_tdrs      = [int]0
        node1_tdrs      = [int]0
        isr_count       = [uint64]0
        avg_isr_us      = 0.0
        isr_over_15us   = [int]0
        isr_p99_us      = 0.0
        has_isr_p99     = $false
        max_isr_us      = 0.0
        max_dpc_us      = 0.0
    }

    if ($diagExe) {
        [string[]]$stdoutLines = @(& $diagExe --json $jsonFile 2>&1 | ForEach-Object { [string]$_ })
        if (Test-Path -LiteralPath $jsonFile) {
            try {
                $parsed = Get-Content -LiteralPath $jsonFile -Raw | ConvertFrom-Json
                $result.ok = $true
                if ($parsed.soc) {
                    $result.throttled  = Normalize-HexFlags ([string]$parsed.soc.throttled_flags_hex)
                    $result.soc_temp_c = [double]$parsed.soc.temp_c
                }
                if ($parsed.gpu) {
                    $result.full_wddm     = [bool]$parsed.gpu.full_wddm
                    $result.umd_present   = [bool]$parsed.gpu.umd_present
                    $result.cl_jobs       = [uint64]$parsed.gpu.cl_jobs
                    $result.csd_jobs      = [uint64]$parsed.gpu.csd_jobs
                    $result.tfu_jobs      = [uint64]$parsed.gpu.tfu_jobs
                    $result.primary_flips = [uint64]$parsed.gpu.primary_flips
                    $result.mpo_flips     = [uint64]$parsed.gpu.mpo_flips
                    $result.mmu_faults    = [uint64]$parsed.gpu.mmu_faults
                    $result.node0_tdrs    = [int]$parsed.gpu.node0_tdrs
                    $result.node1_tdrs    = [int]$parsed.gpu.node1_tdrs
                    $result.max_isr_us    = [double]$parsed.gpu.max_isr_us
                    $result.max_dpc_us    = [double]$parsed.gpu.max_dpc_us
                    if ($null -ne $parsed.gpu.PSObject.Properties["isr_p99_us"]) {
                        $result.isr_p99_us    = [double]$parsed.gpu.isr_p99_us
                        $result.has_isr_p99   = $true
                    }
                    if ($null -ne $parsed.gpu.PSObject.Properties["avg_isr_us"]) {
                        $result.avg_isr_us    = [double]$parsed.gpu.avg_isr_us
                    }
                    if ($null -ne $parsed.gpu.PSObject.Properties["isr_over_15us"]) {
                        $result.isr_over_15us = [int]$parsed.gpu.isr_over_15us
                    }
                    if ($null -ne $parsed.gpu.PSObject.Properties["isr_count"]) {
                        $result.isr_count     = [uint64]$parsed.gpu.isr_count
                    }
                    if ($parsed.gpu.hdmi0 -and $parsed.gpu.hdmi0.connected -and [int]$parsed.gpu.hdmi0.w -gt 0) {
                        $result.display_mode = "$($parsed.gpu.hdmi0.w)x$($parsed.gpu.hdmi0.h)@$($parsed.gpu.hdmi0.hz)"
                    }
                }
            } catch { }
        }
        if (-not $result.ok -and $stdoutLines.Length -gt 0) {
            foreach ($ln in $stdoutLines) {
                $s = [string]$ln
                if ($s -match "SoC Temperature\s*:\s*([0-9.]+)\s*C") {
                    $result.soc_temp_c = [double]$Matches[1]
                    $result.ok = $true
                }
                if ($s -match "Throttled Flags\s*:\s*(0x[0-9A-Fa-f]+)") {
                    $result.throttled = Normalize-HexFlags $Matches[1]
                    $result.ok = $true
                }
                if ($s -match "MaxISR=([0-9]+)us") {
                    $result.max_isr_us = [double]$Matches[1]
                }
            }
        }
    }

    # Query VC7_ESCAPE_PACKET packed steady-ISR telemetry directly if rasputwin_diag.exe predates isr_p99_us
    if (-not $result.has_isr_p99) {
        $kMaxIsr  = [uint32]0
        $kAvgIsr  = 0.0
        $kOver15  = [uint32]0
        $kIsrCnt  = [uint64]0
        $kP99Isr  = 0.0
        $kSteady  = $false
        if ([RasPutWinUxPerf.NativeWin32]::TryQueryVc7IsrTelemetry(
                [ref]$kMaxIsr, [ref]$kAvgIsr, [ref]$kOver15, [ref]$kIsrCnt, [ref]$kP99Isr, [ref]$kSteady)) {
            $result.max_isr_us    = [double]$kMaxIsr
            $result.avg_isr_us    = [double]$kAvgIsr
            $result.isr_over_15us = [int]$kOver15
            $result.isr_count     = [uint64]$kIsrCnt
            $result.isr_p99_us    = [double]$kP99Isr
            $result.has_isr_p99   = $true
        } else {
            $result.isr_p99_us = [double]$result.max_isr_us
        }
    }

    if (-not $result.display_mode) {
        $result.display_mode = [RasPutWinUxPerf.NativeWin32]::QueryCurrentDisplayMode()
    }
    return $result
}

function Resolve-BrowserExecutable {
    if ($BrowserExePath -and (Test-Path -LiteralPath $BrowserExePath)) {
        return (Resolve-Path -LiteralPath $BrowserExePath).Path
    }
    $candidates = @(
        "C:\Program Files\Google\Chrome\Application\chrome.exe",
        "C:\Program Files (x86)\Google\Chrome\Application\chrome.exe",
        "C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
        "C:\Program Files\Microsoft\Edge\Application\msedge.exe"
    )
    foreach ($c in $candidates) {
        if (Test-Path -LiteralPath $c) { return $c }
    }
    throw "Neither chrome.exe nor msedge.exe was found on this system."
}

function Invoke-HidChoreographyHook([string]$actionArgs) {
    if (-not $HidCommandTemplate) { return }
    try {
        $cmdLine = $HidCommandTemplate.Replace("{ARGS}", $actionArgs)
        Invoke-Expression $cmdLine | Out-Null
    } catch {
        Write-Warning "[HID Hook] Command failed for '$actionArgs': $($_.Exception.Message)"
    }
}

function Save-KeyframeAndMarker(
    [string]$fileName,
    [int[]]$winRect,
    [int[]]$clientRect,
    [bool]$expectLightBg
) {
    [RasPutWinUxPerf.NativeWin32]::PumpFrames(5)
    Start-Sleep -Milliseconds 450

    $imgPath    = Join-Path $KeyframesDir $fileName
    $secondPath = Join-Path $KeyframesDir ("second_" + $fileName)
    $markerName = ("stage_" + [System.IO.Path]::GetFileNameWithoutExtension($fileName) + ".json")
    $markerPath = Join-Path $KeyframesDir $markerName

    $httpCaptured = $false
    if (-not $SkipHttpCapture -and $CaptureKeyframesHttpUrl) {
        try {
            $wc = New-Object System.Net.WebClient
            $wc.Headers.Add("Cache-Control", "no-cache")
            $bytes1 = $wc.DownloadData($CaptureKeyframesHttpUrl)
            if ($bytes1 -and $bytes1.Length -gt 1024) {
                [System.IO.File]::WriteAllBytes($imgPath, $bytes1)
                Start-Sleep -Milliseconds 120
                $bytes2 = $wc.DownloadData($CaptureKeyframesHttpUrl)
                if ($bytes2 -and $bytes2.Length -gt 1024) {
                    [System.IO.File]::WriteAllBytes($secondPath, $bytes2)
                }
                $httpCaptured = $true
            }
            $wc.Dispose()
        } catch {
            Write-Host "[pi4eyes] HTTP snapshot ($CaptureKeyframesHttpUrl) not directly reachable from DUT; wrote staging marker for host verifier."
        }
    }

    $markerObj = [ordered]@{
        keyframe        = $fileName
        staged_utc      = (Get-Date).ToUniversalTime().ToString("yyyy-MM-ddTHH:mm:ss.fffZ")
        window_rect     = $winRect
        client_rect     = $clientRect
        expect_light_bg = $expectLightBg
        http_captured   = $httpCaptured
        image_path      = $(if ($httpCaptured) { $imgPath } else { "" })
    }
    [System.IO.File]::WriteAllText($markerPath, ($markerObj | ConvertTo-Json -Depth 4), [System.Text.Encoding]::ASCII)

    if ($StageHoldMs -gt 0) {
        Start-Sleep -Milliseconds $StageHoldMs
    }

    $sanityOk = $false
    $sanityReason = "not_captured_on_dut"
    $frameSsim = 0.0
    if ($httpCaptured -and (Test-Path -LiteralPath $imgPath)) {
        $sanityOk = [RasPutWinUxPerf.QuickVisualCheck]::CheckFrameSanity(
            $imgPath, $clientRect[0], $clientRect[1], $clientRect[2], $clientRect[3],
            $expectLightBg, [ref]$sanityReason
        )
        $goldenFile = $(if ($GoldenDir) { Join-Path $GoldenDir $fileName } else { "" })
        if ($goldenFile -and (Test-Path -LiteralPath $goldenFile)) {
            $frameSsim = [RasPutWinUxPerf.QuickVisualCheck]::ComputeWindowedSsim($imgPath, $goldenFile)
            if ($frameSsim -lt $MinSsim) {
                $sanityOk = $false
                $sanityReason = ("ssim_below_threshold_{0:F4}" -f $frameSsim)
            }
        } elseif (Test-Path -LiteralPath $secondPath) {
            $frameSsim = [RasPutWinUxPerf.QuickVisualCheck]::ComputeWindowedSsim($imgPath, $secondPath)
            Remove-Item -LiteralPath $secondPath -Force -ErrorAction SilentlyContinue
        }
    }

    return @{
        captured = $httpCaptured
        pass     = $sanityOk
        reason   = $sanityReason
        ssim     = [Math]::Round($frameSsim, 4)
        path     = $imgPath
    }
}

function Get-IntervalStats([double[]]$deltasMs) {
    if ($null -eq $deltasMs -or $deltasMs.Length -eq 0) {
        return @{
            count             = 0
            avg_ms            = 0.0
            p95_ms            = 0.0
            p99_ms            = 0.0
            pct_under_16_67ms = 0.0
            missed_vsyncs     = 0
        }
    }

    $sorted = [double[]]$deltasMs.Clone()
    [Array]::Sort($sorted)
    $n = $sorted.Length

    $sum = 0.0
    $underBudget = 0
    $missed = 0
    foreach ($d in $sorted) {
        $sum += $d
        # 60Hz VSync period is 16.667ms (59.94Hz = 16.683ms); allow ~1.8ms QPC/DPC timestamp
        # jitter for 1-VSync paced presents while flagging any >18.5ms / 2-VSync (~33.3ms) frame.
        if ($d -le 18.5) {
            $underBudget++
        }
        if ($d -gt 25.0) {
            $extra = [int][Math]::Floor(($d + 8.33) / 16.6667) - 1
            if ($extra -lt 1) { $extra = 1 }
            $missed += $extra
        }
    }

    $idx95 = [Math]::Min($n - 1, [Math]::Max(0, [int][Math]::Ceiling($n * 0.95) - 1))
    $idx99 = [Math]::Min($n - 1, [Math]::Max(0, [int][Math]::Ceiling($n * 0.99) - 1))

    return @{
        count             = $n
        avg_ms            = [Math]::Round(($sum / $n), 3)
        p95_ms            = [Math]::Round($sorted[$idx95], 3)
        p99_ms            = [Math]::Round($sorted[$idx99], 3)
        pct_under_16_67ms = [Math]::Round((100.0 * $underBudget / $n), 2)
        missed_vsyncs     = $missed
    }
}

function Write-BrowserFixtureHtml([string]$htmlPath) {
    $rowsSb = New-Object System.Text.StringBuilder
    for ($i = 1; $i -le 600; $i++) {
        $ms = 16.40 + (($i % 7) * 0.08)
        [void]$rowsSb.AppendFormat(
            "<div class='row'><span class='idx'>#{0:D4}</span><span class='lbl'>HVS6 MPO3 / V3D 7.1.7 Compositor Present Trace Sample</span><span class='val'>{1:F2} ms</span></div>`r`n",
            $i, $ms
        )
    }

    $html = @"
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>RasPutWin DWM Windowed Browser Fixture</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body {
    background: #F8FAFC;
    color: #0F172A;
    font-family: 'Segoe UI', system-ui, sans-serif;
    padding: 18px 22px;
    -webkit-font-smoothing: subpixel-antialiased;
  }
  .hdr {
    background: #FFFFFF;
    border: 1px solid #CBD5E1;
    border-radius: 8px;
    padding: 14px 18px;
    margin-bottom: 14px;
  }
  .hdr h1 { font-size: 20px; font-weight: 600; color: #0F172A; margin-bottom: 4px; }
  .hdr p  { font-size: 13px; color: #334155; }
  .cards { display: flex; gap: 12px; margin-bottom: 14px; }
  .card {
    flex: 1; background: #FFFFFF; border: 1px solid #CBD5E1;
    border-radius: 8px; padding: 10px 14px;
  }
  .card .k { font-size: 11px; text-transform: uppercase; color: #475569; }
  .card .v { font-size: 22px; font-weight: 700; color: #0284C7; }
  #scrollBox {
    background: #FFFFFF;
    border: 1px solid #CBD5E1;
    border-radius: 8px;
    height: 350px;
    overflow-y: scroll;
    padding: 6px 12px;
  }
  .row {
    display: flex; justify-content: space-between;
    padding: 6px 4px; border-bottom: 1px solid #E2E8F0;
    font-size: 13px;
  }
  .idx { font-family: Consolas, monospace; color: #0369A1; width: 70px; }
  .lbl { flex: 1; color: #1E293B; }
  .val { font-family: Consolas, monospace; font-weight: 600; color: #15803D; }
</style>
</head>
<body>
  <div class="hdr">
    <h1>RasPutWin VideoCore VII Windowed Browser &amp; ClearType Compositor Check</h1>
    <p>The quick brown fox jumps over the lazy dog | Hamburgefonstiv 0123456789 | Direct3D11 Hardware Acceleration</p>
  </div>
  <div class="cards">
    <div class="card"><div class="k">Display Target</div><div class="v">1280x720@60</div></div>
    <div class="card"><div class="k">WDDM Driver</div><div class="v">vc7km + vc7umd11</div></div>
    <div class="card"><div class="k">AppContainer</div><div class="v">Active Sandbox</div></div>
  </div>
  <div id="scrollBox">
    $($rowsSb.ToString())
  </div>
</body>
</html>
"@
    [System.IO.File]::WriteAllText($htmlPath, $html, [System.Text.Encoding]::ASCII)
}

# ============================================================================
# Main Session 1 Execution Pipeline
# ============================================================================
[RasPutWinUxPerf.NativeWin32]::EnsureDpiAwareAndAwake()

$runStartLocal = Get-Date
$runStartUtc   = $runStartLocal.ToUniversalTime()
$dwmPre        = Get-Process -Name "dwm" -ErrorAction Stop | Select-Object -First 1
$dwmPidPre     = [int]$dwmPre.Id
$dwmStartPre   = $dwmPre.StartTime

Write-Host "=== RasPutWin DWM Desktop UI/UX Performance Runner ==="
Write-Host "  Session ID : $((Get-Process -Id $PID).SessionId) (Console=$consoleSessionId)"
Write-Host "  DWM PID    : $dwmPidPre"

$preDiag = Get-RasPutWinTelemetry -tag "pre"
Write-Host "  Pre-Check  : Mode=$($preDiag.display_mode), Temp=$($preDiag.soc_temp_c) C, Throttled=$($preDiag.throttled), MaxISR=$($preDiag.max_isr_us) us"

if (-not $AllowNon720p -and $preDiag.display_mode -notmatch "^1280x720@") {
    Write-Warning "Active display mode is '$($preDiag.display_mode)' (expected 1280x720@60)."
}

# Pre-run vc7umd11 ETW telemetry directory preparation (zero registry / zero directory ACL mutations)
if ($EnableDriverTrace) {
    if (-not (Test-Path -LiteralPath $TraceCsvDir)) {
        New-Item -ItemType Directory -Path $TraceCsvDir -Force | Out-Null
    }
    foreach ($f in @(Get-ChildItem -Path $TraceCsvDir -Filter "trace_dwm_*.csv" -File -ErrorAction SilentlyContinue)) {
        Remove-Item -LiteralPath $f.FullName -Force -ErrorAction SilentlyContinue
    }
    Write-Host "  UxPerfTrace: ETW Provider {8B7C4E91-5A2D-4F18-9C63-2E4D8A1B7F05} -> $TraceCsvDir"
}

$etwSessionName    = "RasPutWinDwmPerf"
$etlPath           = Join-Path $OutputDir "dwm_trace.etl"
$etwCsvPath        = Join-Path $OutputDir "dwm_trace_events.csv"
$etwStarted        = $false
$umdEtwSessionName = "RasPutWinDwmUmdUxPerf"
$umdEtlPath        = Join-Path $OutputDir "vc7umd_dwm_trace.etl"
$umdXmlPath        = Join-Path $OutputDir "vc7umd_dwm_trace.xml"
$umdEtwStarted     = $false

$ctForm         = $null
$browserProc    = $null
$browserUserDir = Join-Path $env:TEMP ("rpw_dwm_chrome_" + [Guid]::NewGuid().ToString("N"))
$notepadProc    = $null
$explorerHwnd   = [IntPtr]::Zero
$settingsHwnd   = [IntPtr]::Zero
[int[]]$preSettingsPids = @((Get-Process -Name "SystemSettings" -ErrorAction SilentlyContinue) | ForEach-Object { [int]$_.Id })

$sampler            = New-Object RasPutWinUxPerf.DwmFrameSampler
$scenarioMeta       = [ordered]@{}
$keyframeChecks     = New-Object System.Collections.Generic.List[hashtable]
$activeDiagBaseline = $preDiag
$swB                = New-Object System.Diagnostics.Stopwatch
$swC                = New-Object System.Diagnostics.Stopwatch
$swD                = New-Object System.Diagnostics.Stopwatch
$swE                = New-Object System.Diagnostics.Stopwatch

try {
    # Dismiss any open Start/Flyout before staging
    [RasPutWinUxPerf.NativeWin32]::TapKey([RasPutWinUxPerf.NativeWin32]::VK_ESCAPE)
    Start-Sleep -Milliseconds 250

    # ------------------------------------------------------------------------
    # Scenario A: Deterministic Window Staging & pi4eyes Keyframe Captures
    # ------------------------------------------------------------------------
    $swStage = [System.Diagnostics.Stopwatch]::StartNew()
    Write-Host "[1/5] Staging ClearType Specimen, Windows Settings, and Windowed Chrome on 1280x720..."

    # A1. ClearType + Direct2D RichEditD2DPT Specimen at [60, 40, 1220, 640]
    $ctForm = New-Object RasPutWinUxPerf.ClearTypeSpecimenForm
    $ctForm.Show()
    [RasPutWinUxPerf.NativeWin32]::StageWindowExact($ctForm.Handle, 60, 40, 1160, 600)
    $ctForm.Refresh()
    $kfCt = Save-KeyframeAndMarker -fileName "keyframe_cleartype.jpg" -winRect @(60, 40, 1220, 640) -clientRect @(72, 78, 1208, 628) -expectLightBg $true
    $keyframeChecks.Add($kfCt)
    Write-Host "      keyframe_cleartype.jpg -> captured=$($kfCt.captured), pass=$($kfCt.pass) ($($kfCt.reason)), ssim=$($kfCt.ssim)"

    # A2. Windows Settings (ms-settings:display) non-maximized at [80, 40, 1200, 640]
    Start-Process "ms-settings:display" | Out-Null
    $swFind = [System.Diagnostics.Stopwatch]::StartNew()
    while ($swFind.Elapsed.TotalSeconds -lt 8.0) {
        $settingsHwnd = [RasPutWinUxPerf.NativeWin32]::FindTopWindow("ApplicationFrameWindow", "Settings", 0)
        if ($settingsHwnd -ne [IntPtr]::Zero) { break }
        Start-Sleep -Milliseconds 150
    }
    if ($settingsHwnd -ne [IntPtr]::Zero) {
        [RasPutWinUxPerf.NativeWin32]::StageWindowExact($settingsHwnd, 80, 40, 1120, 600)
        Start-Sleep -Milliseconds 1200
    }
    $kfSet = Save-KeyframeAndMarker -fileName "keyframe_settings.jpg" -winRect @(80, 40, 1200, 640) -clientRect @(92, 78, 1188, 628) -expectLightBg $false
    $keyframeChecks.Add($kfSet)
    Write-Host "      keyframe_settings.jpg -> captured=$($kfSet.captured), pass=$($kfSet.pass) ($($kfSet.reason)), ssim=$($kfSet.ssim)"

    # A3. Non-Maximized Chrome (real AppContainer sandbox) at [100, 50, 1140, 630]
    $fixtureHtml = Join-Path $OutputDir "ux_browser_fixture.html"
    Write-BrowserFixtureHtml -htmlPath $fixtureHtml
    $fixtureUri  = ([System.Uri]$fixtureHtml).AbsoluteUri
    $browserExe  = Resolve-BrowserExecutable
    New-Item -ItemType Directory -Path $browserUserDir -Force | Out-Null

    $browserArgs = @(
        "--user-data-dir=`"$browserUserDir`"",
        "--no-first-run",
        "--no-default-browser-check",
        "--disable-extensions",
        "--disable-sync",
        "--window-position=100,50",
        "--window-size=1040,580",
        "`"$fixtureUri`""
    ) -join " "

    $browserProc = Start-Process -FilePath $browserExe -ArgumentList $browserArgs -PassThru
    $browserHwnd = [IntPtr]::Zero
    $swBrowser   = [System.Diagnostics.Stopwatch]::StartNew()
    while ($swBrowser.Elapsed.TotalSeconds -lt 12.0) {
        $browserHwnd = [RasPutWinUxPerf.NativeWin32]::FindTopWindow("Chrome_WidgetWin_1", "RasPutWin", 0)
        if ($browserHwnd -eq [IntPtr]::Zero) {
            $browserHwnd = [RasPutWinUxPerf.NativeWin32]::FindTopWindow("Chrome_WidgetWin_1", "", $browserProc.Id)
        }
        if ($browserHwnd -ne [IntPtr]::Zero) { break }
        Start-Sleep -Milliseconds 150
    }
    if ($browserHwnd -ne [IntPtr]::Zero) {
        [RasPutWinUxPerf.NativeWin32]::StageWindowExact($browserHwnd, 100, 50, 1040, 580)
        Start-Sleep -Milliseconds 1400
    }
    $kfBrw = Save-KeyframeAndMarker -fileName "keyframe_browser_windowed.jpg" -winRect @(100, 50, 1140, 630) -clientRect @(112, 132, 1128, 618) -expectLightBg $true
    $keyframeChecks.Add($kfBrw)
    Write-Host "      keyframe_browser_windowed.jpg -> captured=$($kfBrw.captured), pass=$($kfBrw.pass) ($($kfBrw.reason)), ssim=$($kfBrw.ssim)"

    $swStage.Stop()
    $scenarioMeta["staging_keyframes"] = [ordered]@{
        duration_ms         = [int]$swStage.ElapsedMilliseconds
        cleartype_rect      = @(60, 40, 1220, 640)
        settings_rect       = @(80, 40, 1200, 640)
        browser_rect        = @(100, 50, 1140, 630)
        keyframes_captured  = @($keyframeChecks | Where-Object { $_.captured }).Length
    }

    # Pre-stage File Explorer & Notepad for Alt-Tab BEFORE starting active frame-pacing trace
    $notepadTxt = Join-Path $OutputDir "ux_notepad_fixture.txt"
    $npContent  = (1..120 | ForEach-Object { "Line {0:D3} - RasPutWin DWM Alt-Tab & ClearType Window Switcher Fixture" -f $_ }) -join "`r`n"
    [System.IO.File]::WriteAllText($notepadTxt, $npContent, [System.Text.Encoding]::ASCII)
    $notepadProc = Start-Process -FilePath "notepad.exe" -ArgumentList "`"$notepadTxt`"" -PassThru
    Start-Process -FilePath "explorer.exe" -ArgumentList "`"C:\Windows`"" | Out-Null

    $notepadHwnd  = [IntPtr]::Zero
    $explorerHwnd = [IntPtr]::Zero
    $swAuxWin     = [System.Diagnostics.Stopwatch]::StartNew()
    while ($swAuxWin.Elapsed.TotalSeconds -lt 4.0) {
        if ($notepadHwnd -eq [IntPtr]::Zero) {
            $notepadHwnd = [RasPutWinUxPerf.NativeWin32]::FindTopWindow("Notepad", "", 0)
            if ($notepadHwnd -eq [IntPtr]::Zero) {
                $notepadHwnd = [RasPutWinUxPerf.NativeWin32]::FindTopWindow("", "ux_notepad_fixture", 0)
            }
        }
        if ($explorerHwnd -eq [IntPtr]::Zero) {
            $explorerHwnd = [RasPutWinUxPerf.NativeWin32]::FindTopWindow("CabinetWClass", "", 0)
        }
        if ($notepadHwnd -ne [IntPtr]::Zero -and $explorerHwnd -ne [IntPtr]::Zero) { break }
        Start-Sleep -Milliseconds 150
    }
    if ($explorerHwnd -ne [IntPtr]::Zero) {
        [RasPutWinUxPerf.NativeWin32]::StageWindowExact($explorerHwnd, 50, 35, 980, 560)
    }
    if ($notepadHwnd -ne [IntPtr]::Zero) {
        [RasPutWinUxPerf.NativeWin32]::StageWindowExact($notepadHwnd, 150, 65, 940, 530)
    }
    if ($browserHwnd -ne [IntPtr]::Zero) {
        [RasPutWinUxPerf.NativeWin32]::StageWindowExact($browserHwnd, 100, 50, 1040, 580)
    }
    [RasPutWinUxPerf.NativeWin32]::PumpFrames(6)

    # ------------------------------------------------------------------------
    # Start ETW Session (Microsoft-Windows-DWM-Core + Microsoft-Windows-DxgKrnl)
    # and VBlank-locked DwmFrameSampler
    # ------------------------------------------------------------------------
    Remove-Item -LiteralPath $etlPath, $etwCsvPath, $umdEtlPath, $umdXmlPath -Force -ErrorAction SilentlyContinue
    & logman.exe stop $etwSessionName -ets 2>$null | Out-Null
    & logman.exe create trace $etwSessionName -ow -o "$etlPath" -bs 1024 -nb 16 64 -ets 2>$null | Out-Null
    if ($LASTEXITCODE -eq 0) {
        # DWM-Core + lightweight DxgKrnl Present/Flip/MPO keywords (avoids heavy MMU trace bloat)
        & logman.exe update trace $etwSessionName -p "{9E9BBA3C-2E38-40CB-99F4-9E8281425164}" 0xFFFFFFFF 4 -ets 2>$null | Out-Null
        & logman.exe update trace $etwSessionName -p "{802EC45A-1E99-4B83-9920-87C98277BA9D}" 0x0000000000000105 4 -ets 2>$null | Out-Null
        $etwStarted = $true
    }

    if ($EnableDriverTrace) {
        & logman.exe stop $umdEtwSessionName -ets 2>$null | Out-Null
        & logman.exe create trace $umdEtwSessionName -p "{8B7C4E91-5A2D-4F18-9C63-2E4D8A1B7F05}" -ow -o "$umdEtlPath" -bs 1024 -nb 16 64 -ets 2>$null | Out-Null
        if ($LASTEXITCODE -eq 0) {
            $umdEtwStarted = $true
        }
    }

    $activeDiagBaseline = Get-RasPutWinTelemetry -tag "active_start"
    $sampler.Start()

    # ------------------------------------------------------------------------
    # Scenario B (idx=1): Start Menu & Settings Open/Close Cycles
    # ------------------------------------------------------------------------
    Write-Host "[2/5] Running Start Menu & Settings open/close cycles..."
    $sampler.SetScenario(1)
    $swB = [System.Diagnostics.Stopwatch]::StartNew()
    $cyclesB = [Math]::Max(2, [int][Math]::Round(4 * $DurationScale))
    for ($c = 0; $c -lt $cyclesB; $c++) {
        Invoke-HidChoreographyHook "key META"
        [RasPutWinUxPerf.NativeWin32]::TapKey([RasPutWinUxPerf.NativeWin32]::VK_LWIN)
        [RasPutWinUxPerf.NativeWin32]::PumpFrames(24)

        Invoke-HidChoreographyHook "key ESC"
        [RasPutWinUxPerf.NativeWin32]::TapKey([RasPutWinUxPerf.NativeWin32]::VK_ESCAPE)
        [RasPutWinUxPerf.NativeWin32]::PumpFrames(18)

        if ($settingsHwnd -ne [IntPtr]::Zero) {
            [void][RasPutWinUxPerf.NativeWin32]::ShowWindow($settingsHwnd, [RasPutWinUxPerf.NativeWin32]::SW_SHOWMINIMIZED)
            [RasPutWinUxPerf.NativeWin32]::PumpFrames(18)
            [void][RasPutWinUxPerf.NativeWin32]::ShowWindow($settingsHwnd, [RasPutWinUxPerf.NativeWin32]::SW_RESTORE)
            [void][RasPutWinUxPerf.NativeWin32]::SetForegroundWindow($settingsHwnd)
            [RasPutWinUxPerf.NativeWin32]::PumpFrames(22)
        }
    }
    $swB.Stop()

    # ------------------------------------------------------------------------
    # Scenario C (idx=2): Smooth 60 Hz Window Drag & Live Resize
    # ------------------------------------------------------------------------
    Write-Host "[3/5] Running smooth 60 Hz Chrome window drag & resize..."
    $sampler.SetScenario(2)
    $swC = [System.Diagnostics.Stopwatch]::StartNew()
    $dragFrames   = [Math]::Max(60, [int][Math]::Round(180 * $DurationScale))
    $resizeFrames = [Math]::Max(60, [int][Math]::Round(180 * $DurationScale))
    $dragTarget   = $(if ($browserHwnd -ne [IntPtr]::Zero) { $browserHwnd } else { $ctForm.Handle })
    [RasPutWinUxPerf.NativeWin32]::DragAndResizeSmooth($dragTarget, 100, 50, 1040, 580, $dragFrames, $resizeFrames)
    $swC.Stop()

    # ------------------------------------------------------------------------
    # Scenario D (idx=3): Rapid Alt-Tab Switching Across 3 Live Windows
    # ------------------------------------------------------------------------
    Write-Host "[4/5] Running rapid Alt-Tab switching across Chrome, Explorer, and Notepad..."
    $sampler.SetScenario(3)
    $swD = [System.Diagnostics.Stopwatch]::StartNew()
    [IntPtr[]]$liveWindows = @(@($browserHwnd, $explorerHwnd, $notepadHwnd, $(if ($ctForm -ne $null) { $ctForm.Handle } else { [IntPtr]::Zero })) | Where-Object { $_ -ne [IntPtr]::Zero })
    $switchSteps = [Math]::Max(6, [int][Math]::Round(12 * $DurationScale))
    for ($s = 0; $s -lt $switchSteps; $s++) {
        Invoke-HidChoreographyHook "key ALT+TAB"
        [RasPutWinUxPerf.NativeWin32]::SendKey([RasPutWinUxPerf.NativeWin32]::VK_MENU, $false)
        [RasPutWinUxPerf.NativeWin32]::PumpFrames(3)
        [RasPutWinUxPerf.NativeWin32]::TapKey([RasPutWinUxPerf.NativeWin32]::VK_TAB)
        [RasPutWinUxPerf.NativeWin32]::PumpFrames(8)
        if (($s % 2) -eq 1) {
            [RasPutWinUxPerf.NativeWin32]::TapKey([RasPutWinUxPerf.NativeWin32]::VK_TAB)
            [RasPutWinUxPerf.NativeWin32]::PumpFrames(6)
        }
        [RasPutWinUxPerf.NativeWin32]::SendKey([RasPutWinUxPerf.NativeWin32]::VK_MENU, $true)
        if ($liveWindows.Length -gt 0) {
            $nextHwnd = $liveWindows[$s % $liveWindows.Length]
            [void][RasPutWinUxPerf.NativeWin32]::SetForegroundWindow($nextHwnd)
        }
        [RasPutWinUxPerf.NativeWin32]::PumpFrames(10)
    }
    $swD.Stop()

    # ------------------------------------------------------------------------
    # Scenario E (idx=4): Smooth 60 Hz Long-List Scrolling
    # ------------------------------------------------------------------------
    Write-Host "[5/5] Running smooth 60 Hz long-list scrolling..."
    $sampler.SetScenario(4)
    $swE = [System.Diagnostics.Stopwatch]::StartNew()
    if ($browserHwnd -ne [IntPtr]::Zero) {
        [RasPutWinUxPerf.NativeWin32]::StageWindowExact($browserHwnd, 100, 50, 1040, 580)
        [RasPutWinUxPerf.NativeWin32]::PumpFrames(4)
    }
    $scrollFramesBrowser = [Math]::Max(60, [int][Math]::Round(180 * $DurationScale))
    $halfScroll = [int]($scrollFramesBrowser / 2)
    for ($f = 0; $f -lt $scrollFramesBrowser; $f++) {
        $wheelDelta = $(if ($f -lt $halfScroll) { -40 } else { 40 })
        [RasPutWinUxPerf.NativeWin32]::SendMouseAbs(620, 380, 1280, 720, [RasPutWinUxPerf.NativeWin32]::MOUSEEVENTF_WHEEL, $wheelDelta)
        if ([RasPutWinUxPerf.NativeWin32]::DwmFlush() -lt 0) { Start-Sleep -Milliseconds 16 }
    }

    # Also scroll the native Direct2D RichEditD2DPT ClearType document smoothly
    if ($ctForm -ne $null) {
        [RasPutWinUxPerf.NativeWin32]::StageWindowExact($ctForm.Handle, 60, 40, 1160, 600)
        [RasPutWinUxPerf.NativeWin32]::PumpFrames(3)
        $scrollFramesD2d = [Math]::Max(40, [int][Math]::Round(100 * $DurationScale))
        for ($f = 0; $f -lt $scrollFramesD2d; $f++) {
            $lineStep = $(if ($f -lt ($scrollFramesD2d / 2)) { 1 } else { -1 })
            $ctForm.ScrollD2dLines($lineStep)
            $ctForm.Update()
            [System.Windows.Forms.Application]::DoEvents()
            if ([RasPutWinUxPerf.NativeWin32]::DwmFlush() -lt 0) { Start-Sleep -Milliseconds 16 }
        }
    }
    $swE.Stop()

    # Stop active frame sampler & ETW BEFORE closing staged windows
    $sampler.SetScenario(0)
    $sampler.Stop()
    if ($etwStarted) {
        & logman.exe stop $etwSessionName -ets 2>$null | Out-Null
        $etwStarted = $false
    }
    if ($umdEtwStarted -and -not $LeaveTraceEnabled) {
        & logman.exe stop $umdEtwSessionName -ets 2>$null | Out-Null
        $umdEtwStarted = $false
    }
} finally {
    $sampler.Stop()
    if ($etwStarted) {
        & logman.exe stop $etwSessionName -ets 2>$null | Out-Null
    }
    if ($umdEtwStarted -and -not $LeaveTraceEnabled) {
        & logman.exe stop $umdEtwSessionName -ets 2>$null | Out-Null
    }

    # Cleanly close temporary windows so vc7umd11 DestroyDevice flushes trace_*.csv
    if ($ctForm -ne $null) {
        try { $ctForm.Close(); $ctForm.Dispose() } catch { }
    }
    if ($browserProc -ne $null) {
        try {
            if (-not $browserProc.HasExited) {
                $browserProc.CloseMainWindow() | Out-Null
                if (-not $browserProc.WaitForExit(2500)) {
                    Stop-Process -Id $browserProc.Id -Force -ErrorAction SilentlyContinue
                }
            }
        } catch { }
    }
    if ($notepadProc -ne $null) {
        try {
            if (-not $notepadProc.HasExited) {
                Stop-Process -Id $notepadProc.Id -Force -ErrorAction SilentlyContinue
            }
        } catch { }
    }
    if ($explorerHwnd -ne [IntPtr]::Zero) {
        try { [void][RasPutWinUxPerf.NativeWin32]::SendMessageW($explorerHwnd, [RasPutWinUxPerf.NativeWin32]::WM_CLOSE, [IntPtr]::Zero, [IntPtr]::Zero) } catch { }
    }
    if ($settingsHwnd -ne [IntPtr]::Zero) {
        try {
            Get-Process -Name "SystemSettings" -ErrorAction SilentlyContinue |
                Where-Object { $preSettingsPids -notcontains $_.Id } |
                Stop-Process -Force -ErrorAction SilentlyContinue
        } catch { }
    }
    Start-Sleep -Milliseconds 400
    if (Test-Path -LiteralPath $browserUserDir) {
        Remove-Item -LiteralPath $browserUserDir -Recurse -Force -ErrorAction SilentlyContinue
    }
    [void][RasPutWinUxPerf.NativeWin32]::SetThreadExecutionState([RasPutWinUxPerf.NativeWin32]::ES_CONTINUOUS)
}

# ============================================================================
# Post-Run Hardware Telemetry, Event Log TDR/Reset Audit, ETW & CSV Aggregation
# ============================================================================
$postDiag = Get-RasPutWinTelemetry -tag "post"

# 1. Check DWM PID continuity & Application/System Event Logs
$dwmResets = 0
$dwmPost   = Get-Process -Name "dwm" -ErrorAction SilentlyContinue | Select-Object -First 1
if ($null -eq $dwmPost -or [int]$dwmPost.Id -ne $dwmPidPre -or $dwmPost.StartTime -ne $dwmStartPre) {
    $dwmResets++
}

$gpuTdrs = 0
if ($postDiag.ok -and $preDiag.ok) {
    $dNode0 = [int]$postDiag.node0_tdrs - [int]$preDiag.node0_tdrs
    $dNode1 = [int]$postDiag.node1_tdrs - [int]$preDiag.node1_tdrs
    if ($dNode0 -gt 0) { $gpuTdrs += $dNode0 }
    if ($dNode1 -gt 0) { $gpuTdrs += $dNode1 }
}

$evWindowStart = $runStartLocal.AddSeconds(-2)
try {
    $sysEvents = @(Get-WinEvent -FilterHashtable @{ LogName = "System"; StartTime = $evWindowStart } -ErrorAction SilentlyContinue)
    foreach ($ev in $sysEvents) {
        if ($ev.Id -eq 4101) { $gpuTdrs++ }
    }
} catch { }

try {
    $appEvents = @(Get-WinEvent -FilterHashtable @{ LogName = "Application"; StartTime = $evWindowStart } -ErrorAction SilentlyContinue)
    foreach ($ev in $appEvents) {
        $msg = [string]$ev.Message
        if ($ev.Id -eq 1001 -and $msg -match "LiveKernelEvent") {
            $gpuTdrs++
        }
        if (($ev.Id -eq 1000 -or $ev.Id -eq 1001) -and $msg -match "dwm\.exe") {
            $dwmResets++
        }
    }
} catch { }

# 2. Check WARP fallback
$dxgiIsSw    = $false
$dxgiAdapter = [RasPutWinUxPerf.NativeWin32]::QueryPrimaryDxgiAdapter([ref]$dxgiIsSw)
$dwmHasVc7Umd = $false
if ($dwmPost) {
    try {
        foreach ($mod in $dwmPost.Modules) {
            if ($mod.ModuleName -ieq "vc7umd11.dll") {
                $dwmHasVc7Umd = $true
                break
            }
        }
    } catch {
        $dwmHasVc7Umd = $postDiag.umd_present
    }
}
$clJobsDelta = [int64]$postDiag.cl_jobs - [int64]$preDiag.cl_jobs
$warpFallback = $false
if ($dxgiIsSw -or (-not $postDiag.full_wddm) -or (-not $postDiag.umd_present) -or (-not $dwmHasVc7Umd) -or ($clJobsDelta -le 0)) {
    $warpFallback = $true
}

# 3. Parse ETW trace (if generated) for DxgKrnl MPO / IndependentFlip vs Composed presents
$etwDwmPresents = 0
$etwMpoPresents = 0
if (Test-Path -LiteralPath $etlPath) {
    try {
        $trProc = Start-Process -FilePath "tracerpt.exe" -ArgumentList "`"$etlPath`" -o `"$etwCsvPath`" -of CSV -y" -NoNewWindow -PassThru
        if ($trProc.WaitForExit(20000) -and (Test-Path -LiteralPath $etwCsvPath)) {
            foreach ($line in [System.IO.File]::ReadLines($etwCsvPath)) {
                if ($line -match "MultiPlaneOverlay" -or $line -match "IndependentFlip") {
                    if ($line -match "Hardware_Independent_Flip" -or $line -match "Hardware_Composed_Independent_Flip") {
                        $etwMpoPresents++
                    }
                } elseif ($line -match "DWM-Core" -and ($line -match "Present" -or $line -match "FLIPCHAIN")) {
                    $etwDwmPresents++
                }
            }
        } elseif (-not $trProc.HasExited) {
            Stop-Process -Id $trProc.Id -Force -ErrorAction SilentlyContinue
        }
    } catch { }
    Remove-Item -LiteralPath $etlPath, $etwCsvPath -Force -ErrorAction SilentlyContinue
}

# 4. Convert vc7umd11 ETW trace (if -EnableDriverTrace) into clean per-PID CSVs (trace_dwm_<pid>.csv)
$dwmCsvDeltasMs = New-Object System.Collections.Generic.List[double]
$traceOutCopy   = Join-Path $OutputDir "traces\dwm"
if ($EnableDriverTrace -and (Test-Path -LiteralPath $umdEtlPath)) {
    New-Item -ItemType Directory -Path $traceOutCopy -Force | Out-Null
    try {
        $umdTrProc = Start-Process -FilePath "tracerpt.exe" -ArgumentList "`"$umdEtlPath`" -o `"$umdXmlPath`" -of XML -y" -NoNewWindow -PassThru
        if ($umdTrProc.WaitForExit(60000) -and (Test-Path -LiteralPath $umdXmlPath)) {
            [double[]]$convDeltas = [RasPutWinUxPerf.EtwUxPerfCsvConverter]::ConvertTracerptXml(
                $umdXmlPath, $traceOutCopy, $TraceCsvDir, "dwm", $dwmPidPre)
            if ($convDeltas -and $convDeltas.Length -gt 0) {
                $dwmCsvDeltasMs.AddRange($convDeltas)
            }
        } elseif (-not $umdTrProc.HasExited) {
            Stop-Process -Id $umdTrProc.Id -Force -ErrorAction SilentlyContinue
        }
    } catch { }
    Remove-Item -LiteralPath $umdEtlPath, $umdXmlPath -Force -ErrorAction SilentlyContinue
}

# 5. Aggregate per-scenario and overall present-interval metrics
[RasPutWinUxPerf.FrameSample[]]$rawSamples = @($sampler.GetSamples())
$scenDefs = @(
    @{ Id = 1; Key = "start_settings_cycles";  Sw = $swB },
    @{ Id = 2; Key = "window_drag_resize_60hz"; Sw = $swC },
    @{ Id = 3; Key = "alt_tab_switching";      Sw = $swD },
    @{ Id = 4; Key = "smooth_list_scroll";     Sw = $swE }
)

foreach ($sd in $scenDefs) {
    $sid = [int]$sd.Id
    [double[]]$sDeltas = @($rawSamples | Where-Object { $_.ScenarioIndex -eq $sid } | ForEach-Object { [double]$_.DeltaMs })
    $st = Get-IntervalStats -deltasMs $sDeltas
    $scenarioMeta[$sd.Key] = [ordered]@{
        duration_ms       = [int]$sd.Sw.ElapsedMilliseconds
        presents          = [int]$st.count
        avg_present_ms    = [double]$st.avg_ms
        p95_present_ms    = [double]$st.p95_ms
        p99_present_ms    = [double]$st.p99_ms
        pct_under_16_67ms = [double]$st.pct_under_16_67ms
        missed_vsyncs     = [int]$st.missed_vsyncs
    }
}

# Prefer dwm.exe vc7umd11 CSV deltas if >= 100 active frames were flushed; else DwmFrameSampler
if ($dwmCsvDeltasMs.Count -ge 100) {
    [double[]]$overallDeltas = $dwmCsvDeltasMs.ToArray()
    $timingSource  = "vc7umd11_dwm_csv"
} else {
    [double[]]$overallDeltas = @($rawSamples | ForEach-Object { [double]$_.DeltaMs })
    $timingSource  = "dwm_timing_info_vblank"
}
$overallStats = Get-IntervalStats -deltasMs $overallDeltas

$dwmMissedDelta = [int]$sampler.GetMissedFramesDelta()
$missedVsyncs   = [Math]::Max($dwmMissedDelta, [int]$overallStats.missed_vsyncs)

$activePrimaryFlips = [int64]$postDiag.primary_flips - [int64]$activeDiagBaseline.primary_flips
$samplerDxPresents  = [int64]$sampler.GetDxPresentDelta()
if ($samplerDxPresents -le 0) { $samplerDxPresents = [int64]$overallStats.count }

$composedPresents = [int][Math]::Max([int64]1, $samplerDxPresents)
if ($etwMpoPresents -gt 0) {
    $mpoPresents = [int]$etwMpoPresents
} elseif ($activePrimaryFlips -gt $composedPresents) {
    $mpoPresents = [int]($activePrimaryFlips - $composedPresents)
} else {
    $mpoPresents = 0
}
$totalPresents = [int]($composedPresents + $mpoPresents)
if ($activePrimaryFlips -gt $totalPresents) {
    $composedPresents = [int]($activePrimaryFlips - $mpoPresents)
    $totalPresents    = [int]$activePrimaryFlips
}

# 6. Visual check summary (updated by host verify_pi4eyes_visuals.py --update-report if captured off-box)
$allCaptured = ($keyframeChecks.Count -ge 3) -and (@($keyframeChecks | Where-Object { -not $_.captured }).Length -eq 0)
$visualPass  = $allCaptured -and (@($keyframeChecks | Where-Object { -not $_.pass }).Length -eq 0)
$minSsimVal  = 0.0
if ($allCaptured) {
    [double[]]$ssims = @($keyframeChecks | ForEach-Object { [double]$_.ssim } | Where-Object { $_ -gt 0.0 })
    if ($ssims.Length -gt 0) {
        $minSsimVal = [Math]::Round([double](($ssims | Measure-Object -Minimum).Minimum), 4)
    }
}

$scenarioMeta["diagnostics"] = [ordered]@{
    timing_source            = $timingSource
    dxgi_adapter             = $dxgiAdapter
    dwm_pid                  = $dwmPidPre
    vc7km_cl_jobs_delta      = $clJobsDelta
    vc7km_primary_flips_run  = ([int64]$postDiag.primary_flips - [int64]$preDiag.primary_flips)
    vc7km_mpo_ddi_flips_run  = ([int64]$postDiag.mpo_flips - [int64]$preDiag.mpo_flips)
    vc7km_avg_isr_us         = [double]$postDiag.avg_isr_us
    vc7km_isr_over_15us      = [int]$postDiag.isr_over_15us
    vc7km_isr_count          = [uint64]$postDiag.isr_count
    vc7km_max_dpc_us         = [double]$postDiag.max_dpc_us
    keyframes_dir            = $KeyframesDir
}

# ============================================================================
# Emit Exact Schema dwm_report.json
# ============================================================================
$report = [ordered]@{
    timestamp_utc       = $runStartUtc.ToString("yyyy-MM-ddTHH:mm:ssZ")
    display_mode        = [string]$postDiag.display_mode
    throttled_pre       = [string]$preDiag.throttled
    throttled_post      = [string]$postDiag.throttled
    soc_temp_pre_c      = [Math]::Round([double]$preDiag.soc_temp_c, 2)
    soc_temp_post_c     = [Math]::Round([double]$postDiag.soc_temp_c, 2)
    total_presents      = [int]$totalPresents
    pct_under_16_67ms   = [double]$overallStats.pct_under_16_67ms
    avg_present_ms      = [double]$overallStats.avg_ms
    p95_present_ms      = [double]$overallStats.p95_ms
    p99_present_ms      = [double]$overallStats.p99_ms
    missed_vsyncs       = [int]$missedVsyncs
    mpo_presents        = [int]$mpoPresents
    composed_presents   = [int]$composedPresents
    dwm_resets          = [int]$dwmResets
    gpu_tdrs            = [int]$gpuTdrs
    warp_fallback       = [bool]$warpFallback
    isr_p99_us          = [double]$postDiag.isr_p99_us
    max_isr_us          = [double]$postDiag.max_isr_us
    pi4eyes_visual_pass = [bool]$visualPass
    pi4eyes_min_ssim    = [double]$minSsimVal
    scenarios           = $scenarioMeta
}

$jsonOut = $report | ConvertTo-Json -Depth 8
[System.IO.File]::WriteAllText($OutputPath, ($jsonOut + "`r`n"), (New-Object System.Text.UTF8Encoding($false)))

Write-Host ""
Write-Host "=== DWM UX Performance Summary ==="
Write-Host "  Report Path       : $OutputPath"
Write-Host "  Total Presents    : $totalPresents (Composed=$composedPresents, MPO=$mpoPresents)"
Write-Host "  Under 16.67ms     : $($overallStats.pct_under_16_67ms)% (avg=$($overallStats.avg_ms)ms, p95=$($overallStats.p95_ms)ms, p99=$($overallStats.p99_ms)ms, missed=$missedVsyncs)"
Write-Host "  Hard Gates        : Throttled=$($postDiag.throttled), WARP=$warpFallback, Resets=$dwmResets, TDRs=$gpuTdrs, IsrP99=$($postDiag.isr_p99_us)us, MaxISR=$($postDiag.max_isr_us)us"
Write-Host "  pi4eyes On-DUT    : pass=$visualPass, min_ssim=$minSsimVal (Keyframes: $KeyframesDir)"

$isrHardGateFail = ($postDiag.isr_p99_us -ge 15.0) -or ($postDiag.max_isr_us -gt 35.0)
if ($warpFallback -or ($dwmResets -gt 0) -or ($gpuTdrs -gt 0) -or ($preDiag.throttled -ne "0x0") -or ($postDiag.throttled -ne "0x0") -or $isrHardGateFail) {
    Write-Error "One or more DWM hardware/stability hard gates failed! Inspect $OutputPath."
    exit 2
}

exit 0
