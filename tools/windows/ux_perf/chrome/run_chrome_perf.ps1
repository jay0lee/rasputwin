<#
.SYNOPSIS
    Unattended Session 1 Chrome/Edge ARM64 UX & GPU Benchmark Runner for RasPutWin (Pi 5 Windows 11 ARM64).

.DESCRIPTION
    Drives official ARM64 Google Chrome (and optionally Microsoft Edge) inside interactive Desktop Session 1
    with full AppContainer/Low-Integrity sandboxing intact over Chrome DevTools Protocol (CDP):
      1. Self-dispatches from OpenSSH Session 0 into interactive Session 1 via Scheduled Task if needed.
      2. Enforces Hardware Acceleration Gate (CDP SystemInfo.getInfo + WebGL UNMASKED_RENDERER_WEBGL on
         ANGLE VideoCore VII Direct3D11; exits non-zero immediately on WARP / Basic Render / SwiftShader).
      3. Supports zero-I/O opt-in vc7umd11 per-present telemetry (-EnableDriverTrace via ETW TraceLogging
         provider RasPutWin.Vc7Umd11.UxPerf {8B7C4E91-5A2D-4F18-9C63-2E4D8A1B7F05} -> logman.exe / tracerpt.exe
         per-PID CSV conversion with zero registry or directory ACL mutations).
      4. Enforces Thermal/Power Gate (pre/post ThrottledFlags == 0x0 and soc_temp_c via rasputwin_diag.exe).
      5. Runs MotionMark 1.3.1 (composite + all 8 subtests), Speedometer 3.0 (composite + 20 suite subtests,
         plus optional Edge Speedometer 3.0), and 60s 1080p60 H.264 + HEVC loopback HTTP playback with 1 Hz
         CPU sampling, getVideoPlaybackQuality() frame-drop metrics, and Node 1 + CDP HEVC HW decode verification.
#>
[CmdletBinding()]
param(
    [string]$OutJson = "C:\rasputwin-fixtures\ux_perf\chrome_report.json",
    [string]$FixturesDir = "C:\rasputwin-fixtures\ux_perf",
    [string]$TraceCsvDir = "C:\rasputwin-fixtures\ux_perf\traces",
    [string]$ChromeExe = "C:\Program Files\Google\Chrome\Application\chrome.exe",
    [string]$EdgeExe = "",
    [int]$CdpPort = 9222,
    [int]$HttpPort = 18080,
    [int]$VideoDurationSec = 60,
    [string]$MotionMarkUrl = "https://browserbench.org/MotionMark1.3.1/",
    [string]$SpeedometerUrl = "https://browserbench.org/Speedometer3.0/",
    [int]$MotionMarkTimeoutSec = 900,
    [int]$SpeedometerTimeoutSec = 900,
    [string]$FallbackUser = $env:USERNAME,
    [string]$CaptureKeyframesHttpUrl = "",
    [switch]$EnableDriverTrace,
    [switch]$IncludeEdge,
    [switch]$SkipMotionMark,
    [switch]$SkipSpeedometer,
    [switch]$SkipVideo,
    [switch]$InSession1Worker,
    [string]$WorkerDoneFile = ""
)

Set-StrictMode -Version 2.0
$ErrorActionPreference = "Stop"

Add-Type -AssemblyName System.Web.Extensions

if (-not ("RasPutWinUxChrome.NativeHelpers" -as [type])) {
    $csharpSource = @'
using System;
using System.Collections.Generic;
using System.IO;
using System.Net;
using System.Net.Sockets;
using System.Net.WebSockets;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using System.Web.Script.Serialization;

namespace RasPutWinUxChrome
{
    public static class NativeHelpers
    {
        [DllImport("kernel32.dll")]
        public static extern uint WTSGetActiveConsoleSessionId();

        [DllImport("kernel32.dll")]
        private static extern uint SetThreadExecutionState(uint esFlags);

        [DllImport("user32.dll")]
        private static extern IntPtr GetDC(IntPtr hWnd);

        [DllImport("user32.dll")]
        private static extern int ReleaseDC(IntPtr hWnd, IntPtr hDC);

        [DllImport("gdi32.dll")]
        private static extern int GetDeviceCaps(IntPtr hdc, int nIndex);

        [DllImport("user32.dll")]
        private static extern bool SetCursorPos(int X, int Y);

        [DllImport("user32.dll")]
        private static extern bool SetForegroundWindow(IntPtr hWnd);

        [DllImport("user32.dll")]
        private static extern bool IsIconic(IntPtr hWnd);

        [DllImport("user32.dll")]
        private static extern bool ShowWindow(IntPtr hWnd, int nCmdShow);

        [DllImport("kernel32.dll", SetLastError = true)]
        private static extern IntPtr OpenProcess(uint dwDesiredAccess, bool bInheritHandle, int dwProcessId);

        [DllImport("kernel32.dll", SetLastError = true)]
        private static extern bool CloseHandle(IntPtr hObject);

        [DllImport("advapi32.dll", SetLastError = true)]
        private static extern bool OpenProcessToken(IntPtr ProcessHandle, uint DesiredAccess, out IntPtr TokenHandle);

        [DllImport("advapi32.dll", SetLastError = true)]
        private static extern bool GetTokenInformation(
            IntPtr TokenHandle,
            int TokenInformationClass,
            IntPtr TokenInformation,
            int TokenInformationLength,
            out int ReturnLength);

        [DllImport("advapi32.dll")]
        private static extern IntPtr GetSidSubAuthorityCount(IntPtr pSid);

        [DllImport("advapi32.dll")]
        private static extern IntPtr GetSidSubAuthority(IntPtr pSid, uint nSubAuthority);

        [DllImport("kernel32.dll", CharSet = CharSet.Unicode, SetLastError = true)]
        private static extern IntPtr CreateFileW(
            string lpFileName,
            uint dwDesiredAccess,
            uint dwShareMode,
            IntPtr lpSecurityAttributes,
            uint dwCreationDisposition,
            uint dwFlagsAndAttributes,
            IntPtr hTemplateFile);

        [DllImport("kernel32.dll", SetLastError = true)]
        private static extern bool DeviceIoControl(
            IntPtr hDevice,
            uint dwIoControlCode,
            IntPtr lpInBuffer,
            int nInBufferSize,
            [Out] byte[] lpOutBuffer,
            int nOutBufferSize,
            out int lpBytesReturned,
            IntPtr lpOverlapped);

        public static void PreventDisplaySleep()
        {
            SetThreadExecutionState(0x80000003u);
        }

        public static void RestoreSleepPolicy()
        {
            SetThreadExecutionState(0x80000000u);
        }

        public static string GetPrimaryDisplayMode(out int width, out int height, out int refreshHz)
        {
            width = 0;
            height = 0;
            refreshHz = 0;
            IntPtr hdc = GetDC(IntPtr.Zero);
            if (hdc != IntPtr.Zero)
            {
                try
                {
                    int deskW = GetDeviceCaps(hdc, 118); // DESKTOPHORZRES
                    int deskH = GetDeviceCaps(hdc, 117); // DESKTOPVERTRES
                    int logW = GetDeviceCaps(hdc, 8);    // HORZRES
                    int logH = GetDeviceCaps(hdc, 10);   // VERTRES
                    int hz = GetDeviceCaps(hdc, 116);    // VREFRESH
                    width = (deskW > 0) ? deskW : logW;
                    height = (deskH > 0) ? deskH : logH;
                    refreshHz = (hz > 1) ? hz : 60;
                }
                finally
                {
                    ReleaseDC(IntPtr.Zero, hdc);
                }
            }
            if (width <= 0 || height <= 0)
            {
                return "unknown";
            }
            return String.Format("{0}x{1}@{2}", width, height, refreshHz);
        }

        public static void MoveCursorToBottomRight()
        {
            int w;
            int h;
            int hz;
            GetPrimaryDisplayMode(out w, out h, out hz);
            if (w > 10 && h > 10)
            {
                SetCursorPos(w - 2, h - 2);
            }
        }

        public static void FocusWindowHandle(IntPtr hwnd)
        {
            if (hwnd == IntPtr.Zero)
            {
                return;
            }
            if (IsIconic(hwnd))
            {
                ShowWindow(hwnd, 9); // SW_RESTORE
            }
            SetForegroundWindow(hwnd);
        }

        public static bool InspectProcessSandbox(int pid, out bool isAppContainer, out uint integrityRid)
        {
            isAppContainer = false;
            integrityRid = 0xFFFFFFFFu;

            IntPtr hProc = OpenProcess(0x1000u, false, pid); // PROCESS_QUERY_LIMITED_INFORMATION
            if (hProc == IntPtr.Zero)
            {
                return false;
            }
            try
            {
                IntPtr hTok;
                if (!OpenProcessToken(hProc, 0x0008u, out hTok) || hTok == IntPtr.Zero) // TOKEN_QUERY
                {
                    return false;
                }
                try
                {
                    int retLen;
                    IntPtr pAc = Marshal.AllocHGlobal(4);
                    try
                    {
                        if (GetTokenInformation(hTok, 29, pAc, 4, out retLen)) // TokenIsAppContainer
                        {
                            isAppContainer = (Marshal.ReadInt32(pAc) != 0);
                        }
                    }
                    finally
                    {
                        Marshal.FreeHGlobal(pAc);
                    }

                    int tilLen = 0;
                    GetTokenInformation(hTok, 25, IntPtr.Zero, 0, out tilLen); // TokenIntegrityLevel
                    if (tilLen > 0)
                    {
                        IntPtr pTil = Marshal.AllocHGlobal(tilLen);
                        try
                        {
                            if (GetTokenInformation(hTok, 25, pTil, tilLen, out retLen))
                            {
                                IntPtr pSid = Marshal.ReadIntPtr(pTil);
                                if (pSid != IntPtr.Zero)
                                {
                                    IntPtr pCount = GetSidSubAuthorityCount(pSid);
                                    if (pCount != IntPtr.Zero)
                                    {
                                        byte count = Marshal.ReadByte(pCount);
                                        if (count > 0)
                                        {
                                            IntPtr pSub = GetSidSubAuthority(pSid, (uint)(count - 1));
                                            if (pSub != IntPtr.Zero)
                                            {
                                                integrityRid = (uint)Marshal.ReadInt32(pSub);
                                            }
                                        }
                                    }
                                }
                            }
                        }
                        finally
                        {
                            Marshal.FreeHGlobal(pTil);
                        }
                    }
                    return isAppContainer || (integrityRid <= 0x1000u); // Low (0x1000) or Untrusted (0x0000)
                }
                finally
                {
                    CloseHandle(hTok);
                }
            }
            finally
            {
                CloseHandle(hProc);
            }
        }

        public static bool TryQueryMboxDirect(out double tempC, out uint throttledFlags)
        {
            tempC = 0.0;
            throttledFlags = 0u;
            IntPtr h = CreateFileW("\\\\.\\Bcm2712Mbox", 0xC0000000u, 3u, IntPtr.Zero, 3u, 0u, IntPtr.Zero);
            if (h == IntPtr.Zero || h == new IntPtr(-1))
            {
                h = CreateFileW("\\\\.\\Bcm2712Mbox", 0x80000000u, 3u, IntPtr.Zero, 3u, 0u, IntPtr.Zero);
            }
            if (h == IntPtr.Zero || h == new IntPtr(-1))
            {
                return false;
            }
            try
            {
                byte[] buf = new byte[64];
                int bytesRet = 0;
                // IOCTL_BCM2712_MBOX_GET_INFO = CTL_CODE(0x8271, 0x801, METHOD_BUFFERED, FILE_READ_ACCESS) = 0x82716004
                if (!DeviceIoControl(h, 0x82716004u, IntPtr.Zero, 0, buf, 40, out bytesRet, IntPtr.Zero) || bytesRet < 40)
                {
                    return false;
                }
                uint tempMilliC = BitConverter.ToUInt32(buf, 32);
                throttledFlags = BitConverter.ToUInt32(buf, 36);
                tempC = Math.Round((double)tempMilliC / 1000.0, 2);
                return true;
            }
            finally
            {
                CloseHandle(h);
            }
        }
    }

    public sealed class CdpSession : IDisposable
    {
        private ClientWebSocket _ws;
        private int _nextId;
        private byte[] _recvBuf;
        private Task<WebSocketReceiveResult> _pendingRecv;
        private List<string> _events;
        private JavaScriptSerializer _jss;

        public CdpSession(string wsUrl, int connectTimeoutMs)
        {
            _ws = new ClientWebSocket();
            _ws.Options.KeepAliveInterval = TimeSpan.FromSeconds(20);
            _nextId = 1;
            _recvBuf = new byte[65536];
            _pendingRecv = null;
            _events = new List<string>();
            _jss = new JavaScriptSerializer();
            _jss.MaxJsonLength = 67108864;
            _jss.RecursionLimit = 256;

            using (CancellationTokenSource cts = new CancellationTokenSource(connectTimeoutMs))
            {
                _ws.ConnectAsync(new Uri(wsUrl), cts.Token).GetAwaiter().GetResult();
            }
        }

        public string[] GetCapturedEvents()
        {
            return _events.ToArray();
        }

        public void ClearCapturedEvents()
        {
            _events.Clear();
        }

        private string ReceiveNextMessage(int timeoutMs)
        {
            DateTime deadline = DateTime.UtcNow.AddMilliseconds(timeoutMs);
            using (MemoryStream ms = new MemoryStream())
            {
                while (true)
                {
                    int remainMs = (int)(deadline - DateTime.UtcNow).TotalMilliseconds;
                    if (remainMs <= 0)
                    {
                        return null;
                    }
                    if (_pendingRecv == null)
                    {
                        _pendingRecv = _ws.ReceiveAsync(new ArraySegment<byte>(_recvBuf), CancellationToken.None);
                    }
                    if (!_pendingRecv.Wait(remainMs))
                    {
                        return null;
                    }
                    WebSocketReceiveResult res = _pendingRecv.GetAwaiter().GetResult();
                    _pendingRecv = null;

                    if (res.MessageType == WebSocketMessageType.Close)
                    {
                        throw new IOException("CDP WebSocket closed by browser.");
                    }
                    if (res.Count > 0)
                    {
                        ms.Write(_recvBuf, 0, res.Count);
                    }
                    if (res.EndOfMessage)
                    {
                        return Encoding.UTF8.GetString(ms.ToArray());
                    }
                }
            }
        }

        public string SendCommand(string method, string paramsJson, int timeoutMs)
        {
            if (String.IsNullOrEmpty(paramsJson))
            {
                paramsJson = "{}";
            }
            int reqId = _nextId++;
            string payload = String.Format("{{\"id\":{0},\"method\":\"{1}\",\"params\":{2}}}", reqId, method, paramsJson);
            byte[] sendBytes = Encoding.UTF8.GetBytes(payload);

            using (CancellationTokenSource cts = new CancellationTokenSource(timeoutMs))
            {
                _ws.SendAsync(new ArraySegment<byte>(sendBytes), WebSocketMessageType.Text, true, cts.Token).GetAwaiter().GetResult();
            }

            DateTime deadline = DateTime.UtcNow.AddMilliseconds(timeoutMs);
            while (true)
            {
                int remainMs = (int)(deadline - DateTime.UtcNow).TotalMilliseconds;
                if (remainMs <= 0)
                {
                    throw new TimeoutException(String.Format("CDP command '{0}' timed out after {1} ms.", method, timeoutMs));
                }
                string msg = ReceiveNextMessage(remainMs);
                if (msg == null)
                {
                    throw new TimeoutException(String.Format("CDP command '{0}' timed out waiting for reply.", method));
                }

                Dictionary<string, object> top = null;
                try
                {
                    top = _jss.DeserializeObject(msg) as Dictionary<string, object>;
                }
                catch
                {
                    top = null;
                }

                if (top != null && top.ContainsKey("id") && top["id"] != null)
                {
                    int gotId = Convert.ToInt32(top["id"]);
                    if (gotId == reqId)
                    {
                        if (top.ContainsKey("error") && top["error"] != null)
                        {
                            throw new InvalidOperationException(String.Format("CDP error in '{0}': {1}", method, msg));
                        }
                        return msg;
                    }
                }
                else
                {
                    if (_events.Count < 8192)
                    {
                        _events.Add(msg);
                    }
                }
            }
        }

        public void DrainEvents(int maxWaitMs)
        {
            DateTime deadline = DateTime.UtcNow.AddMilliseconds(maxWaitMs);
            while (true)
            {
                int remainMs = (int)(deadline - DateTime.UtcNow).TotalMilliseconds;
                if (remainMs <= 0)
                {
                    break;
                }
                string msg = ReceiveNextMessage(Math.Min(remainMs, 100));
                if (msg == null)
                {
                    break;
                }
                if (_events.Count < 8192)
                {
                    _events.Add(msg);
                }
            }
        }

        public void Dispose()
        {
            if (_ws != null)
            {
                try
                {
                    if (_ws.State == WebSocketState.Open && _pendingRecv == null)
                    {
                        using (CancellationTokenSource cts = new CancellationTokenSource(500))
                        {
                            _ws.CloseAsync(WebSocketCloseStatus.NormalClosure, "done", cts.Token).GetAwaiter().GetResult();
                        }
                    }
                }
                catch
                {
                }
                try
                {
                    _ws.Dispose();
                }
                catch
                {
                }
                _ws = null;
            }
        }
    }

    public sealed class LoopbackVideoServer : IDisposable
    {
        private string _rootDir;
        private byte[] _playerHtmlBytes;
        private TcpListener _listener;
        private Thread _acceptThread;
        private volatile bool _running;
        private int _port;

        public int Port
        {
            get { return _port; }
        }

        public LoopbackVideoServer(string rootDir, string playerHtml, int preferredPort)
        {
            _rootDir = Path.GetFullPath(rootDir);
            _playerHtmlBytes = Encoding.UTF8.GetBytes(playerHtml);
            _running = true;

            try
            {
                _listener = new TcpListener(IPAddress.Loopback, preferredPort);
                _listener.Start();
            }
            catch
            {
                _listener = new TcpListener(IPAddress.Loopback, 0);
                _listener.Start();
            }

            _port = ((IPEndPoint)_listener.LocalEndpoint).Port;
            _acceptThread = new Thread(AcceptLoop);
            _acceptThread.IsBackground = true;
            _acceptThread.Start();
        }

        private void AcceptLoop()
        {
            while (_running)
            {
                TcpClient client = null;
                try
                {
                    client = _listener.AcceptTcpClient();
                    ThreadPool.QueueUserWorkItem(HandleClientCallback, client);
                }
                catch
                {
                    if (client != null)
                    {
                        try { client.Close(); } catch { }
                    }
                    if (!_running)
                    {
                        break;
                    }
                }
            }
        }

        private void HandleClientCallback(object state)
        {
            TcpClient client = (TcpClient)state;
            try
            {
                client.NoDelay = true;
                client.ReceiveTimeout = 10000;
                client.SendTimeout = 30000;
                using (NetworkStream ns = client.GetStream())
                {
                    HandleHttpRequest(ns);
                }
            }
            catch
            {
            }
            finally
            {
                try { client.Close(); } catch { }
            }
        }

        private static string ReadHttpHeaders(NetworkStream ns)
        {
            MemoryStream ms = new MemoryStream();
            byte[] one = new byte[1];
            int matchState = 0;
            while (ms.Length < 16384)
            {
                int r = ns.Read(one, 0, 1);
                if (r <= 0)
                {
                    break;
                }
                byte b = one[0];
                ms.WriteByte(b);
                if ((matchState == 0 || matchState == 2) && b == (byte)'\r')
                {
                    matchState++;
                }
                else if ((matchState == 1 || matchState == 3) && b == (byte)'\n')
                {
                    matchState++;
                    if (matchState == 4)
                    {
                        break;
                    }
                }
                else
                {
                    matchState = (b == (byte)'\r') ? 1 : 0;
                }
            }
            return Encoding.ASCII.GetString(ms.ToArray());
        }

        private static void WriteAsciiHeaders(NetworkStream ns, string headerBlock)
        {
            byte[] hdr = Encoding.ASCII.GetBytes(headerBlock);
            ns.Write(hdr, 0, hdr.Length);
        }

        private void HandleHttpRequest(NetworkStream ns)
        {
            string rawHeaders = ReadHttpHeaders(ns);
            if (String.IsNullOrEmpty(rawHeaders))
            {
                return;
            }
            string[] lines = rawHeaders.Split(new string[] { "\r\n" }, StringSplitOptions.RemoveEmptyEntries);
            if (lines.Length == 0)
            {
                return;
            }

            string[] reqParts = lines[0].Split(' ');
            if (reqParts.Length < 2)
            {
                return;
            }
            string method = reqParts[0].ToUpperInvariant();
            if (method != "GET" && method != "HEAD")
            {
                WriteAsciiHeaders(ns, "HTTP/1.1 405 Method Not Allowed\r\nContent-Length: 0\r\nConnection: close\r\n\r\n");
                return;
            }

            string rawTarget = reqParts[1];
            int qIdx = rawTarget.IndexOf('?');
            string urlPath = (qIdx >= 0) ? rawTarget.Substring(0, qIdx) : rawTarget;
            urlPath = Uri.UnescapeDataString(urlPath);

            if (urlPath == "/" || urlPath.Equals("/video_player.html", StringComparison.OrdinalIgnoreCase))
            {
                string hdr = String.Format(
                    "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\nContent-Length: {0}\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n",
                    _playerHtmlBytes.Length);
                WriteAsciiHeaders(ns, hdr);
                if (method != "HEAD")
                {
                    ns.Write(_playerHtmlBytes, 0, _playerHtmlBytes.Length);
                }
                return;
            }

            if (urlPath.Equals("/favicon.ico", StringComparison.OrdinalIgnoreCase))
            {
                WriteAsciiHeaders(ns, "HTTP/1.1 204 No Content\r\nContent-Length: 0\r\nConnection: close\r\n\r\n");
                return;
            }

            string relName = urlPath.TrimStart('/');
            if (relName.Length == 0 || relName.IndexOf("..", StringComparison.Ordinal) >= 0 ||
                relName.IndexOf('/') >= 0 || relName.IndexOf('\\') >= 0)
            {
                WriteAsciiHeaders(ns, "HTTP/1.1 403 Forbidden\r\nContent-Length: 0\r\nConnection: close\r\n\r\n");
                return;
            }

            string fullPath = Path.GetFullPath(Path.Combine(_rootDir, relName));
            if (!fullPath.StartsWith(_rootDir, StringComparison.OrdinalIgnoreCase) || !File.Exists(fullPath))
            {
                WriteAsciiHeaders(ns, "HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n");
                return;
            }

            string rangeHeader = null;
            for (int i = 1; i < lines.Length; i++)
            {
                if (lines[i].StartsWith("Range:", StringComparison.OrdinalIgnoreCase))
                {
                    rangeHeader = lines[i].Substring(6).Trim();
                    break;
                }
            }

            string contentType = fullPath.EndsWith(".mp4", StringComparison.OrdinalIgnoreCase)
                ? "video/mp4"
                : "application/octet-stream";

            using (FileStream fs = new FileStream(fullPath, FileMode.Open, FileAccess.Read, FileShare.ReadWrite))
            {
                long fileLen = fs.Length;
                long start = 0;
                long end = fileLen - 1;
                bool isPartial = false;

                if (!String.IsNullOrEmpty(rangeHeader) &&
                    rangeHeader.StartsWith("bytes=", StringComparison.OrdinalIgnoreCase) &&
                    fileLen > 0)
                {
                    string spec = rangeHeader.Substring(6).Trim();
                    int commaIdx = spec.IndexOf(',');
                    if (commaIdx >= 0)
                    {
                        spec = spec.Substring(0, commaIdx).Trim();
                    }
                    int dashIdx = spec.IndexOf('-');
                    if (dashIdx >= 0)
                    {
                        string left = spec.Substring(0, dashIdx).Trim();
                        string right = spec.Substring(dashIdx + 1).Trim();
                        long parsedStart;
                        long parsedEnd;
                        if (left.Length == 0 && right.Length > 0 && Int64.TryParse(right, out parsedEnd))
                        {
                            long suffixLen = Math.Min(parsedEnd, fileLen);
                            start = Math.Max(0L, fileLen - suffixLen);
                            end = fileLen - 1;
                            isPartial = true;
                        }
                        else if (left.Length > 0 && Int64.TryParse(left, out parsedStart))
                        {
                            start = parsedStart;
                            if (right.Length > 0 && Int64.TryParse(right, out parsedEnd))
                            {
                                end = Math.Min(parsedEnd, fileLen - 1);
                            }
                            else
                            {
                                end = fileLen - 1;
                            }
                            isPartial = true;
                        }
                    }
                }

                if (isPartial && (start < 0 || start >= fileLen || end < start))
                {
                    string badHdr = String.Format(
                        "HTTP/1.1 416 Range Not Satisfiable\r\nContent-Range: bytes */{0}\r\nContent-Length: 0\r\nConnection: close\r\n\r\n",
                        fileLen);
                    WriteAsciiHeaders(ns, badHdr);
                    return;
                }

                long sendCount = (fileLen == 0) ? 0 : (end - start + 1);
                if (isPartial)
                {
                    string partHdr = String.Format(
                        "HTTP/1.1 206 Partial Content\r\nContent-Type: {0}\r\nAccept-Ranges: bytes\r\nContent-Range: bytes {1}-{2}/{3}\r\nContent-Length: {4}\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n",
                        contentType, start, end, fileLen, sendCount);
                    WriteAsciiHeaders(ns, partHdr);
                }
                else
                {
                    string okHdr = String.Format(
                        "HTTP/1.1 200 OK\r\nContent-Type: {0}\r\nAccept-Ranges: bytes\r\nContent-Length: {1}\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n",
                        contentType, sendCount);
                    WriteAsciiHeaders(ns, okHdr);
                }

                if (method != "HEAD" && sendCount > 0)
                {
                    fs.Seek(start, SeekOrigin.Begin);
                    byte[] chunk = new byte[65536];
                    long remaining = sendCount;
                    while (remaining > 0)
                    {
                        int toRead = (int)Math.Min((long)chunk.Length, remaining);
                        int got = fs.Read(chunk, 0, toRead);
                        if (got <= 0)
                        {
                            break;
                        }
                        ns.Write(chunk, 0, got);
                        remaining -= got;
                    }
                }
            }
        }

        public void Dispose()
        {
            _running = false;
            if (_listener != null)
            {
                try { _listener.Stop(); } catch { }
                _listener = null;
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
            if (String.IsNullOrEmpty(raw))
            {
                return false;
            }
            string s = raw.Trim();
            if (s.Length == 0)
            {
                return false;
            }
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
            if (String.IsNullOrEmpty(name))
            {
                return -1;
            }
            for (int i = 0; i < CsvCols.Length; i++)
            {
                if (String.Equals(CsvCols[i], name, StringComparison.OrdinalIgnoreCase))
                {
                    return i;
                }
            }
            return -1;
        }

        public static int ConvertTracerptXml(
            string xmlPath,
            string primaryOutDir,
            string secondaryOutDir,
            string workloadTag,
            int[] excludePids)
        {
            if (String.IsNullOrEmpty(xmlPath) || !File.Exists(xmlPath))
            {
                return 0;
            }

            HashSet<uint> excluded = new HashSet<uint>();
            if (excludePids != null)
            {
                for (int i = 0; i < excludePids.Length; i++)
                {
                    if (excludePids[i] > 0)
                    {
                        excluded.Add((uint)excludePids[i]);
                    }
                }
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
                            if (!xr.IsEmptyElement)
                            {
                                inSystem = true;
                            }
                        }
                        else if (inEvent && inSystem && local == "Provider")
                        {
                            string g = xr.GetAttribute("Guid");
                            string n = xr.GetAttribute("Name");
                            if (!String.IsNullOrEmpty(g))
                            {
                                string gn = g.Trim().Trim('{', '}').ToLowerInvariant();
                                if (gn == ProviderGuidNorm)
                                {
                                    isOurProvider = true;
                                }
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
                            if (TryParseU64Any(pidAttr, out pTmp))
                            {
                                execPid = (uint)pTmp;
                            }
                        }
                        else if (inEvent && (local == "EventData" || local == "UserData"))
                        {
                            if (!xr.IsEmptyElement)
                            {
                                inPayload = true;
                            }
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
                        else if (endLocal == "System")
                        {
                            inSystem = false;
                        }
                        else if (endLocal == "EventData" || endLocal == "UserData")
                        {
                            inPayload = false;
                        }
                        else if (endLocal == "Event")
                        {
                            if (isOurProvider && hasFrameIdx && hasPresentDelta)
                            {
                                uint pid = (payloadPid > 0u) ? payloadPid : execPid;
                                if (pid > 0u && !excluded.Contains(pid))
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
                                        if (c > 0)
                                        {
                                            lineSb.Append(',');
                                        }
                                        lineSb.Append(colVals[c].ToString(System.Globalization.CultureInfo.InvariantCulture));
                                    }
                                    list.Add(lineSb.ToString());
                                }
                            }
                            inEvent = false;
                        }
                    }
                }
            }

            if (rowsByPid.Count == 0)
            {
                return 0;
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

            int filesWritten = 0;
            foreach (KeyValuePair<uint, List<string>> kv in rowsByPid)
            {
                if (kv.Value.Count == 0)
                {
                    continue;
                }
                string fileName = String.Format("{0}{1}.csv", tagPrefix, kv.Key);
                string[] dirs = new string[] { primaryOutDir, secondaryOutDir };
                for (int d = 0; d < dirs.Length; d++)
                {
                    string targetDir = dirs[d];
                    if (String.IsNullOrEmpty(targetDir))
                    {
                        continue;
                    }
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
                filesWritten++;
            }

            return filesWritten;
        }
    }
}
'@
    Add-Type -TypeDefinition $csharpSource -ReferencedAssemblies @("System.dll", "System.Core.dll", "System.Xml.dll", "System.Web.Extensions.dll")
}

function Write-Step {
    param([string]$Message)
    $ts = (Get-Date).ToUniversalTime().ToString("HH:mm:ss")
    Write-Host "[$ts][chrome-perf] $Message"
}

function New-JsonSerializer {
    $jss = New-Object System.Web.Script.Serialization.JavaScriptSerializer
    $jss.MaxJsonLength = 67108864
    $jss.RecursionLimit = 256
    return $jss
}

function Write-Utf8NoBom {
    param(
        [string]$Path,
        [string]$Text
    )
    $parent = Split-Path -Parent $Path
    if ($parent -and -not (Test-Path -LiteralPath $parent)) {
        New-Item -ItemType Directory -Force -Path $parent | Out-Null
    }
    $utf8NoBom = New-Object System.Text.UTF8Encoding($false)
    [System.IO.File]::WriteAllText($Path, $Text, $utf8NoBom)
}

function Save-ChromeReport {
    param(
        [System.Collections.IDictionary]$Report,
        [string]$Path
    )
    $json = $Report | ConvertTo-Json -Depth 10
    Write-Utf8NoBom -Path $Path -Text ($json + "`n")
}

function Test-IsAdministrator {
    $id = [System.Security.Principal.WindowsIdentity]::GetCurrent()
    $pr = New-Object System.Security.Principal.WindowsPrincipal($id)
    return $pr.IsInRole([System.Security.Principal.WindowsBuiltInRole]::Administrator)
}

function Resolve-InteractiveDesktopUser {
    param([int]$TargetSessionId)
    try {
        $cs = Get-CimInstance -ClassName Win32_ComputerSystem -ErrorAction Stop
        if ($cs -and $cs.UserName) {
            return [string]$cs.UserName
        }
    } catch {}

    try {
        $expProc = Get-CimInstance -ClassName Win32_Process -Filter "Name='explorer.exe'" -ErrorAction Stop |
            Where-Object { $_.SessionId -eq $TargetSessionId } |
            Select-Object -First 1
        if ($expProc) {
            $owner = Invoke-CimMethod -InputObject $expProc -MethodName GetOwner -ErrorAction Stop
            if ($owner -and $owner.User) {
                if ($owner.Domain) {
                    return "$($owner.Domain)\$($owner.User)"
                }
                return [string]$owner.User
            }
        }
    } catch {}

    $fb = if ($FallbackUser) { $FallbackUser } else { $env:USERNAME }
    if ($fb.IndexOf('\') -ge 0) {
        return $fb
    }
    return "$env:COMPUTERNAME\$fb"
}

$script:UmdEtwSessionName = "RasPutWinChromeUmdUxPerf"
$script:UmdEtwProviderGuid = "{8B7C4E91-5A2D-4F18-9C63-2E4D8A1B7F05}"

function Start-UmdEtwWorkloadSession {
    param(
        [string]$CsvDir,
        [string]$WorkloadTag
    )
    if (-not $CsvDir) {
        return ""
    }
    if (-not (Test-Path -LiteralPath $CsvDir)) {
        New-Item -ItemType Directory -Force -Path $CsvDir | Out-Null
    }
    $etlPath = Join-Path $CsvDir "etw_${WorkloadTag}.etl"
    Remove-Item -LiteralPath $etlPath -Force -ErrorAction SilentlyContinue
    & logman.exe stop $script:UmdEtwSessionName -ets 2>$null | Out-Null
    & logman.exe create trace $script:UmdEtwSessionName -p $script:UmdEtwProviderGuid -o "$etlPath" -bs 1024 -nb 16 64 -ow -ets 2>$null | Out-Null
    if ($LASTEXITCODE -ne 0) {
        throw "logman.exe create trace $($script:UmdEtwSessionName) failed (exit $LASTEXITCODE)"
    }
    return $etlPath
}

function Stop-AndConvertUmdEtwWorkloadSession {
    param(
        [string]$EtlPath,
        [string]$CsvDir,
        [string]$ReportPath,
        [string]$WorkloadTag
    )
    & logman.exe stop $script:UmdEtwSessionName -ets 2>$null | Out-Null
    if (-not $EtlPath -or -not (Test-Path -LiteralPath $EtlPath)) {
        return
    }
    $xmlPath = [System.IO.Path]::ChangeExtension($EtlPath, ".xml")
    Remove-Item -LiteralPath $xmlPath -Force -ErrorAction SilentlyContinue
    try {
        $trProc = Start-Process -FilePath "tracerpt.exe" -ArgumentList "`"$EtlPath`" -o `"$xmlPath`" -of XML -y" -NoNewWindow -PassThru
        if ($trProc.WaitForExit(60000) -and (Test-Path -LiteralPath $xmlPath)) {
            $reportDir = Split-Path -Parent $ReportPath
            $archiveDir = Join-Path $reportDir "traces"
            [int[]]$dwmPids = @((Get-Process -Name "dwm" -ErrorAction SilentlyContinue) | ForEach-Object { [int]$_.Id })
            $written = [RasPutWinUxChrome.EtwUxPerfCsvConverter]::ConvertTracerptXml(
                $xmlPath, $CsvDir, $archiveDir, $WorkloadTag, $dwmPids)
            Write-Step "Converted ETW session '$WorkloadTag' -> $written per-PID CSV trace(s)."
        } elseif (-not $trProc.HasExited) {
            Stop-Process -Id $trProc.Id -Force -ErrorAction SilentlyContinue
        }
    } finally {
        Remove-Item -LiteralPath $EtlPath, $xmlPath -Force -ErrorAction SilentlyContinue
    }
}

# =========================================================================
# Session 0 -> Interactive Desktop Session 1 Self-Dispatch
# =========================================================================
$currentSessionId = (Get-Process -Id $PID).SessionId
$rawConsoleSid = [uint32][RasPutWinUxChrome.NativeHelpers]::WTSGetActiveConsoleSessionId()
$activeConsoleSessionId = if ($rawConsoleSid -eq [uint32]::MaxValue -or $rawConsoleSid -eq [uint32]0) { 0 } else { [int]$rawConsoleSid }
if ($activeConsoleSessionId -le 0) {
    $dwmProc = Get-Process -Name dwm -ErrorAction SilentlyContinue | Where-Object { $_.SessionId -gt 0 } | Select-Object -First 1
    if ($dwmProc) {
        $activeConsoleSessionId = [int]$dwmProc.SessionId
    } else {
        $activeConsoleSessionId = 1
    }
}

if (-not $InSession1Worker -and ($currentSessionId -eq 0 -or $currentSessionId -ne $activeConsoleSessionId)) {
    $interactiveUser = Resolve-InteractiveDesktopUser -TargetSessionId $activeConsoleSessionId
    Write-Step "Running in Session $currentSessionId (non-interactive); self-dispatching into Desktop Session $activeConsoleSessionId as '$interactiveUser'..."

    $dispatchDir = Join-Path $FixturesDir "_session1_dispatch"
    New-Item -ItemType Directory -Force -Path $dispatchDir | Out-Null
    $runStamp = [Guid]::NewGuid().ToString("N").Substring(0, 12)
    $launcherPs1 = Join-Path $dispatchDir "run_s1_$runStamp.ps1"
    $workerLog = Join-Path $dispatchDir "run_s1_$runStamp.log"
    $doneFile = Join-Path $dispatchDir "run_s1_$runStamp.done.json"
    $taskName = "RasPutWin_ChromePerf_S1_$runStamp"

    $scriptPathEsc = $PSCommandPath.Replace("'", "''")
    $outJsonEsc = $OutJson.Replace("'", "''")
    $fixturesEsc = $FixturesDir.Replace("'", "''")
    $traceDirEsc = $TraceCsvDir.Replace("'", "''")
    $chromeEsc = $ChromeExe.Replace("'", "''")
    $edgeEsc = $EdgeExe.Replace("'", "''")
    $mmUrlEsc = $MotionMarkUrl.Replace("'", "''")
    $spUrlEsc = $SpeedometerUrl.Replace("'", "''")
    $fbUserEsc = $FallbackUser.Replace("'", "''")
    $kfHttpEsc = $CaptureKeyframesHttpUrl.Replace("'", "''")
    $doneEsc = $doneFile.Replace("'", "''")
    $logEsc = $workerLog.Replace("'", "''")

    $switchLines = @("-InSession1Worker", "-WorkerDoneFile '$doneEsc'")
    if ($EnableDriverTrace) { $switchLines += "-EnableDriverTrace" }
    if ($IncludeEdge)       { $switchLines += "-IncludeEdge" }
    if ($SkipMotionMark)    { $switchLines += "-SkipMotionMark" }
    if ($SkipSpeedometer)   { $switchLines += "-SkipSpeedometer" }
    if ($SkipVideo)         { $switchLines += "-SkipVideo" }
    $switchesJoined = $switchLines -join " "

    $launcherContent = @"
`$ErrorActionPreference = 'Continue'
`$code = 1
try {
    & '$scriptPathEsc' -OutJson '$outJsonEsc' -FixturesDir '$fixturesEsc' -TraceCsvDir '$traceDirEsc' -ChromeExe '$chromeEsc' -EdgeExe '$edgeEsc' -CdpPort $CdpPort -HttpPort $HttpPort -VideoDurationSec $VideoDurationSec -MotionMarkUrl '$mmUrlEsc' -SpeedometerUrl '$spUrlEsc' -MotionMarkTimeoutSec $MotionMarkTimeoutSec -SpeedometerTimeoutSec $SpeedometerTimeoutSec -FallbackUser '$fbUserEsc' -CaptureKeyframesHttpUrl '$kfHttpEsc' $switchesJoined *>> '$logEsc'
    if (`$null -ne `$LASTEXITCODE) { `$code = [int]`$LASTEXITCODE } else { `$code = 0 }
} catch {
    (`$_ | Out-String) | Out-File -FilePath '$logEsc' -Append -Encoding utf8
    `$code = 1
} finally {
    if (-not (Test-Path -LiteralPath '$doneEsc')) {
        `$doneJson = '{"exit_code":' + `$code + '}'
        [System.IO.File]::WriteAllText('$doneEsc', `$doneJson, (New-Object System.Text.UTF8Encoding(`$false)))
    }
}
exit `$code
"@
    Write-Utf8NoBom -Path $launcherPs1 -Text $launcherContent

    $runLevel = if (Test-IsAdministrator) { "Highest" } else { "Limited" }
    $workerExitCode = 1
    try {
        $action = New-ScheduledTaskAction -Execute "powershell.exe" -Argument "-NoProfile -ExecutionPolicy Bypass -WindowStyle Minimized -File `"$launcherPs1`""
        $principal = New-ScheduledTaskPrincipal -UserId $interactiveUser -LogonType Interactive -RunLevel $runLevel
        $settings = New-ScheduledTaskSettingsSet -AllowStartIfOnBatteries -DontStopIfGoingOnBatteries -StartWhenAvailable -ExecutionTimeLimit (New-TimeSpan -Hours 2)
        Register-ScheduledTask -TaskName $taskName -Action $action -Principal $principal -Settings $settings -Force | Out-Null
        Start-ScheduledTask -TaskName $taskName

        $maxWaitSec = $MotionMarkTimeoutSec + $SpeedometerTimeoutSec + ($VideoDurationSec * 2) + 300
        $deadline = (Get-Date).AddSeconds($maxWaitSec)
        $logLineCount = 0
        $idleReadyChecks = 0

        while ((Get-Date) -lt $deadline) {
            Start-Sleep -Seconds 2

            if (Test-Path -LiteralPath $workerLog) {
                $lines = @(Get-Content -LiteralPath $workerLog -ErrorAction SilentlyContinue)
                if ($lines.Count -gt $logLineCount) {
                    for ($idx = $logLineCount; $idx -lt $lines.Count; $idx++) {
                        Write-Host $lines[$idx]
                    }
                    $logLineCount = $lines.Count
                }
            }

            if (Test-Path -LiteralPath $doneFile) {
                $doneRaw = Get-Content -LiteralPath $doneFile -Raw -Encoding UTF8
                $jssDone = New-JsonSerializer
                $doneObj = $jssDone.DeserializeObject($doneRaw)
                $workerExitCode = [int]$doneObj["exit_code"]
                break
            }

            $taskObj = Get-ScheduledTask -TaskName $taskName -ErrorAction SilentlyContinue
            $tState = if ($taskObj) { [string]$taskObj.State } else { "" }
            if ($tState -eq "Ready") {
                $idleReadyChecks++
                if ($idleReadyChecks -ge 4 -and -not (Test-Path -LiteralPath $doneFile)) {
                    $tInfo = Get-ScheduledTaskInfo -TaskName $taskName -ErrorAction SilentlyContinue
                    $lastRes = if ($tInfo) { $tInfo.LastTaskResult } else { -1 }
                    throw "Session 1 Scheduled Task '$taskName' exited without completion marker (LastTaskResult=$lastRes)."
                }
            } else {
                $idleReadyChecks = 0
            }
        }

        if (-not (Test-Path -LiteralPath $doneFile)) {
            throw "Timed out after $maxWaitSec s waiting for Session 1 worker '$taskName'."
        }

        if (Test-Path -LiteralPath $workerLog) {
            $lines = @(Get-Content -LiteralPath $workerLog -ErrorAction SilentlyContinue)
            for ($idx = $logLineCount; $idx -lt $lines.Count; $idx++) {
                Write-Host $lines[$idx]
            }
        }
    } finally {
        Unregister-ScheduledTask -TaskName $taskName -Confirm:$false -ErrorAction SilentlyContinue
        Remove-Item -LiteralPath $launcherPs1, $doneFile, $workerLog -Force -ErrorAction SilentlyContinue
    }

    exit $workerExitCode
}

# =========================================================================
# Interactive Desktop Session 1 Execution
# =========================================================================

function Format-ThrottledHex {
    param([uint32]$Flags)
    if ($Flags -eq 0) {
        return "0x0"
    }
    return ("0x{0:x}" -f $Flags)
}

function Resolve-DiagExecutable {
    $candidates = @(
        "C:\Program Files\RasPutWin\rasputwin_diag.exe",
        "C:\RasPutWinTest\rasputwin_diag.exe",
        "C:\rasputwin-fixtures\rasputwin_diag.exe",
        (Join-Path $PSScriptRoot "..\..\out\arm64\rasputwin_diag.exe"),
        (Join-Path $PSScriptRoot "..\..\..\..\ga_bundle\tools\rasputwin_diag.exe")
    )
    foreach ($c in $candidates) {
        if ($c -and (Test-Path -LiteralPath $c)) {
            return (Resolve-Path -LiteralPath $c).Path
        }
    }
    $cmd = Get-Command "rasputwin_diag.exe" -ErrorAction SilentlyContinue
    if ($cmd -and $cmd.Source) {
        return $cmd.Source
    }
    return ""
}

function Get-HardwareTelemetrySnapshot {
    $diagExe = Resolve-DiagExecutable
    $snap = @{
        ok            = $false
        temp_c        = $null
        throttled_u32 = [uint32]0
        throttled_hex = "0x0"
        display_mode  = ""
        node1_ready   = $false
        node1_frames  = $null
    }

    if ($diagExe) {
        $tmpJson = Join-Path $env:TEMP ("rpw_diag_" + [Guid]::NewGuid().ToString("N") + ".json")
        try {
            $stdoutLines = @(& $diagExe --json $tmpJson 2>&1)
            $stdoutText = $stdoutLines -join "`n"

            if (Test-Path -LiteralPath $tmpJson) {
                $rawJson = Get-Content -LiteralPath $tmpJson -Raw -Encoding UTF8
                if ($rawJson -and $rawJson.Trim().StartsWith("{")) {
                    $jssDiag = New-JsonSerializer
                    $parsed = $jssDiag.DeserializeObject($rawJson)
                    if ($parsed -and $parsed.ContainsKey("soc") -and $parsed["soc"]) {
                        $soc = $parsed["soc"]
                        if ($soc.ContainsKey("ok") -and [bool]$soc["ok"]) {
                            $snap.ok = $true
                            $snap.temp_c = [math]::Round([double]$soc["temp_c"], 2)
                            $hexStr = ([string]$soc["throttled_flags_hex"]) -replace '^0x', ''
                            $snap.throttled_u32 = [Convert]::ToUInt32($hexStr, 16)
                            $snap.throttled_hex = Format-ThrottledHex -Flags $snap.throttled_u32
                        }
                    }
                    if ($parsed -and $parsed.ContainsKey("gpu") -and $parsed["gpu"]) {
                        $gpu = $parsed["gpu"]
                        $h1 = if ($gpu.ContainsKey("hdmi1")) { $gpu["hdmi1"] } else { $null }
                        $h0 = if ($gpu.ContainsKey("hdmi0")) { $gpu["hdmi0"] } else { $null }
                        if ($h1 -and [bool]$h1["connected"] -and [int]$h1["w"] -gt 0) {
                            $snap.display_mode = "$($h1['w'])x$($h1['h'])@$($h1['hz'])"
                        } elseif ($h0 -and [bool]$h0["connected"] -and [int]$h0["w"] -gt 0) {
                            $snap.display_mode = "$($h0['w'])x$($h0['h'])@$($h0['hz'])"
                        }
                        if ($gpu.ContainsKey("node1_ready") -and $null -ne $gpu["node1_ready"]) {
                            $snap.node1_ready = [bool]$gpu["node1_ready"]
                        }
                        if ($gpu.ContainsKey("node1_frames") -and $null -ne $gpu["node1_frames"]) {
                            $snap.node1_frames = [int64]$gpu["node1_frames"]
                        }
                    }
                }
            }

            if (-not $snap.ok -and $stdoutText) {
                $mTemp = [regex]::Match($stdoutText, 'SoC Temperature\s*:\s*([0-9]+(?:\.[0-9]+)?)\s*C')
                $mThr = [regex]::Match($stdoutText, 'Throttled Flags\s*:\s*0x([0-9A-Fa-f]+)')
                if ($mTemp.Success -and $mThr.Success) {
                    $snap.ok = $true
                    $snap.temp_c = [math]::Round([double]$mTemp.Groups[1].Value, 2)
                    $snap.throttled_u32 = [Convert]::ToUInt32($mThr.Groups[1].Value, 16)
                    $snap.throttled_hex = Format-ThrottledHex -Flags $snap.throttled_u32
                }
            }
            if ($null -eq $snap.node1_frames -and $stdoutText) {
                $mN1 = [regex]::Match($stdoutText, 'HEVC Node 1\s*:\s*Ready=(YES|NO)\s*\([^\)]*\)\s*Frames=(\d+)')
                if ($mN1.Success) {
                    $snap.node1_ready = ($mN1.Groups[1].Value -eq "YES")
                    $snap.node1_frames = [int64]$mN1.Groups[2].Value
                }
            }
        } finally {
            Remove-Item -LiteralPath $tmpJson -Force -ErrorAction SilentlyContinue
        }
    }

    if (-not $snap.ok) {
        $mboxTemp = 0.0
        $mboxThr = [uint32]0
        if ([RasPutWinUxChrome.NativeHelpers]::TryQueryMboxDirect([ref]$mboxTemp, [ref]$mboxThr)) {
            $snap.ok = $true
            $snap.temp_c = $mboxTemp
            $snap.throttled_u32 = $mboxThr
            $snap.throttled_hex = Format-ThrottledHex -Flags $mboxThr
        }
    }

    if (-not $snap.ok) {
        throw "Unable to read BCM2712 SoC temperature / ThrottledFlags via rasputwin_diag.exe or \\.\Bcm2712Mbox."
    }
    return $snap
}

function Clear-PreviousChromeTraceCsvs {
    param([string]$CsvDir)
    if (-not $CsvDir -or -not (Test-Path -LiteralPath $CsvDir)) {
        return
    }
    $files = @(Get-ChildItem -LiteralPath $CsvDir -Filter "trace_*.csv" -File -ErrorAction SilentlyContinue)
    foreach ($f in $files) {
        if ($f.Name -match '^trace_(motionmark|speedometer|edge|video)_') {
            Remove-Item -LiteralPath $f.FullName -Force -ErrorAction SilentlyContinue
        }
    }
}

function Invoke-CdpHttpJson {
    param(
        [string]$Url,
        [string]$Method = "GET",
        [int]$TimeoutMs = 5000
    )
    $req = [System.Net.HttpWebRequest]::Create($Url)
    $req.Method = $Method
    $req.Timeout = $TimeoutMs
    $req.ReadWriteTimeout = $TimeoutMs
    $req.KeepAlive = $false
    $resp = $req.GetResponse()
    try {
        $stream = $resp.GetResponseStream()
        $reader = New-Object System.IO.StreamReader($stream, [System.Text.Encoding]::UTF8)
        try {
            $body = $reader.ReadToEnd()
        } finally {
            $reader.Dispose()
        }
    } finally {
        $resp.Close()
    }
    $jss = New-JsonSerializer
    return $jss.DeserializeObject($body)
}

function Start-SandboxedBrowser {
    param(
        [string]$ExePath,
        [string]$ProcessNameNoExt,
        [int]$Port,
        [string]$ProfileParentDir
    )
    if (-not (Test-Path -LiteralPath $ExePath)) {
        throw "Browser executable not found: $ExePath"
    }

    # Ensure no stale instance holds the remote debugging port
    $existing = @(Get-Process -Name $ProcessNameNoExt -ErrorAction SilentlyContinue)
    if ($existing.Count -gt 0) {
        Write-Step "Closing $($existing.Count) pre-existing $ProcessNameNoExt process(es) before clean launch..."
        $existing | Stop-Process -Force -ErrorAction SilentlyContinue
        Start-Sleep -Milliseconds 1200
    }

    $profileDir = Join-Path $ProfileParentDir ("profile_" + $ProcessNameNoExt + "_" + [Guid]::NewGuid().ToString("N").Substring(0, 8))
    New-Item -ItemType Directory -Force -Path $profileDir | Out-Null

    # Strict sandbox policy: NEVER pass --no-sandbox or --disable-gpu-sandbox
    $browserArgs = @(
        "--remote-debugging-port=$Port",
        "--remote-allow-origins=*",
        "--user-data-dir=`"$profileDir`"",
        "--disable-extensions",
        "--no-first-run",
        "--no-default-browser-check",
        "--disable-search-engine-choice-screen",
        "--autoplay-policy=no-user-gesture-required",
        "--start-fullscreen",
        "about:blank"
    )
    $joinedArgs = $browserArgs -join " "
    if ($joinedArgs -match '--no-sandbox|--disable-gpu-sandbox') {
        throw "SECURITY INVARIANT VIOLATION: sandbox-disabling flag detected in launch arguments."
    }

    $proc = Start-Process -FilePath $ExePath -ArgumentList $browserArgs -PassThru

    $versionInfo = $null
    $deadline = (Get-Date).AddSeconds(25)
    while ((Get-Date) -lt $deadline) {
        Start-Sleep -Milliseconds 400
        try {
            $versionInfo = Invoke-CdpHttpJson -Url "http://127.0.0.1:$Port/json/version" -Method "GET" -TimeoutMs 2500
            if ($versionInfo -and $versionInfo["webSocketDebuggerUrl"]) {
                break
            }
        } catch {
            $versionInfo = $null
        }
    }
    if (-not $versionInfo -or -not $versionInfo["webSocketDebuggerUrl"]) {
        Stop-Process -Id $proc.Id -Force -ErrorAction SilentlyContinue
        throw "Timed out waiting for CDP endpoint on http://127.0.0.1:$Port/json/version for $ExePath"
    }

    $pageWsUrl = ""
    $targetDeadline = (Get-Date).AddSeconds(15)
    while ((Get-Date) -lt $targetDeadline) {
        try {
            $targets = Invoke-CdpHttpJson -Url "http://127.0.0.1:$Port/json/list" -Method "GET" -TimeoutMs 3000
            foreach ($t in @($targets)) {
                if ($t -and $t["type"] -eq "page" -and $t["webSocketDebuggerUrl"]) {
                    $u = [string]$t["url"]
                    if ($u -notlike "devtools://*" -and $u -notlike "chrome-extension://*") {
                        $pageWsUrl = [string]$t["webSocketDebuggerUrl"]
                        break
                    }
                }
            }
            if ($pageWsUrl) {
                break
            }
            try {
                $newTab = Invoke-CdpHttpJson -Url "http://127.0.0.1:$Port/json/new?about:blank" -Method "PUT" -TimeoutMs 3000
                if ($newTab -and $newTab["webSocketDebuggerUrl"]) {
                    $pageWsUrl = [string]$newTab["webSocketDebuggerUrl"]
                    break
                }
            } catch {}
        } catch {}
        Start-Sleep -Milliseconds 400
    }
    if (-not $pageWsUrl) {
        Stop-Process -Id $proc.Id -Force -ErrorAction SilentlyContinue
        throw "Unable to locate a CDP page target WebSocket URL on port $Port."
    }

    # Bring browser main window to foreground in Session 1 and park cursor in corner
    Start-Sleep -Milliseconds 500
    $winProcs = @(Get-Process -Name $ProcessNameNoExt -ErrorAction SilentlyContinue | Where-Object { $_.MainWindowHandle -ne [IntPtr]::Zero })
    foreach ($wp in $winProcs) {
        [RasPutWinUxChrome.NativeHelpers]::FocusWindowHandle($wp.MainWindowHandle)
    }
    [RasPutWinUxChrome.NativeHelpers]::MoveCursorToBottomRight()

    return @{
        Process        = $proc
        ProcessName    = $ProcessNameNoExt
        ProfileDir     = $profileDir
        BrowserWsUrl   = [string]$versionInfo["webSocketDebuggerUrl"]
        PageWsUrl      = $pageWsUrl
        BrowserField   = [string]$versionInfo["Browser"]
    }
}

function Stop-SandboxedBrowser {
    param([hashtable]$Handle)
    if (-not $Handle) {
        return
    }
    if ($Handle.BrowserWsUrl) {
        $bCdp = $null
        try {
            $bCdp = New-Object RasPutWinUxChrome.CdpSession($Handle.BrowserWsUrl, 3000)
            [void]$bCdp.SendCommand("Browser.close", "{}", 3000)
        } catch {
        } finally {
            if ($bCdp) { $bCdp.Dispose() }
        }
    }

    # Allow GPU process to execute DestroyDevice cleanly and flush buffered trace_*.csv rows
    $waitDeadline = (Get-Date).AddSeconds(6)
    while ((Get-Date) -lt $waitDeadline) {
        $rem = @(Get-Process -Name $Handle.ProcessName -ErrorAction SilentlyContinue)
        if ($rem.Count -eq 0) {
            break
        }
        Start-Sleep -Milliseconds 250
    }

    $stragglers = @(Get-Process -Name $Handle.ProcessName -ErrorAction SilentlyContinue)
    if ($stragglers.Count -gt 0) {
        $stragglers | Stop-Process -Force -ErrorAction SilentlyContinue
        Start-Sleep -Milliseconds 500
    }

    if ($Handle.ProfileDir -and (Test-Path -LiteralPath $Handle.ProfileDir)) {
        Remove-Item -LiteralPath $Handle.ProfileDir -Recurse -Force -ErrorAction SilentlyContinue
    }
}

function Invoke-CdpEval {
    param(
        [RasPutWinUxChrome.CdpSession]$PageCdp,
        [string]$Expression,
        [bool]$AwaitPromise = $false,
        [int]$TimeoutMs = 20000
    )
    $jss = New-JsonSerializer
    $paramsDict = @{
        expression    = $Expression
        returnByValue = $true
        awaitPromise  = $AwaitPromise
    }
    $paramsJson = $jss.Serialize($paramsDict)
    $rawResp = $PageCdp.SendCommand("Runtime.evaluate", $paramsJson, $TimeoutMs)
    $respObj = $jss.DeserializeObject($rawResp)
    $resRoot = $respObj["result"]
    if ($resRoot -and $resRoot.ContainsKey("exceptionDetails") -and $null -ne $resRoot["exceptionDetails"]) {
        $excJson = $jss.Serialize($resRoot["exceptionDetails"])
        throw "JavaScript exception during Runtime.evaluate: $excJson"
    }
    if ($resRoot -and $resRoot.ContainsKey("result") -and $null -ne $resRoot["result"]) {
        $inner = $resRoot["result"]
        if ($inner.ContainsKey("value")) {
            return $inner["value"]
        }
    }
    return $null
}

function Invoke-CdpNavigateAndWait {
    param(
        [RasPutWinUxChrome.CdpSession]$PageCdp,
        [string]$Url,
        [int]$TimeoutSec = 45
    )
    $jss = New-JsonSerializer
    [void]$PageCdp.SendCommand("Page.enable", "{}", 10000)
    [void]$PageCdp.SendCommand("Runtime.enable", "{}", 10000)
    [void]$PageCdp.SendCommand("Page.bringToFront", "{}", 5000)

    $navJson = $jss.Serialize(@{ url = $Url })
    $navRespRaw = $PageCdp.SendCommand("Page.navigate", $navJson, 25000)
    $navResp = $jss.DeserializeObject($navRespRaw)
    if ($navResp["result"] -and $navResp["result"].ContainsKey("errorText") -and $navResp["result"]["errorText"]) {
        throw "Page.navigate('$Url') failed: $($navResp['result']['errorText'])"
    }

    $deadline = (Get-Date).AddSeconds($TimeoutSec)
    while ((Get-Date) -lt $deadline) {
        Start-Sleep -Milliseconds 500
        try {
            $rs = Invoke-CdpEval -PageCdp $PageCdp -Expression "document.readyState" -TimeoutMs 5000
            if ($rs -eq "complete") {
                return
            }
        } catch {}
    }
    throw "Timed out waiting for document.readyState == 'complete' on $Url"
}

function Test-BrowserSandboxIntegrity {
    param(
        [string]$ProcessNameNoExt,
        [int]$ExpectedSessionId,
        [string]$BrowserCommandLine
    )
    if ($BrowserCommandLine -match '(?i)(--no-sandbox|--disable-gpu-sandbox|--disable-seccomp-filter-sandbox)') {
        return $false
    }

    $procs = @(Get-Process -Name $ProcessNameNoExt -ErrorAction SilentlyContinue)
    if ($procs.Count -lt 2) {
        return $false
    }

    try {
        $cimProcs = @(Get-CimInstance -ClassName Win32_Process -Filter "Name='${ProcessNameNoExt}.exe'" -ErrorAction Stop)
        foreach ($cp in $cimProcs) {
            $cmd = [string]$cp.CommandLine
            if ($cmd -match '(?i)(--no-sandbox|--disable-gpu-sandbox)') {
                return $false
            }
        }
    } catch {}

    $sandboxedChildCount = 0
    foreach ($p in $procs) {
        if ($p.SessionId -ne $ExpectedSessionId -or $p.SessionId -le 0) {
            return $false
        }
        $isAc = [bool]$false
        $rid = [uint32]::MaxValue
        if ([RasPutWinUxChrome.NativeHelpers]::InspectProcessSandbox($p.Id, [ref]$isAc, [ref]$rid)) {
            $sandboxedChildCount++
        }
    }
    return ($sandboxedChildCount -ge 1)
}

function Test-HardwareAccelerationGate {
    param(
        [string]$BrowserWsUrl,
        [RasPutWinUxChrome.CdpSession]$PageCdp
    )
    $jss = New-JsonSerializer
    $sysInfo = $null
    $bCdp = New-Object RasPutWinUxChrome.CdpSession($BrowserWsUrl, 10000)
    try {
        $rawSys = $bCdp.SendCommand("SystemInfo.getInfo", "{}", 10000)
        $sysParsed = $jss.DeserializeObject($rawSys)
        $sysInfo = $sysParsed["result"]
    } finally {
        $bCdp.Dispose()
    }

    $webglExpr = @'
(() => {
  const info = {
    ok: false,
    renderer: '',
    vendor: '',
    innerWidth: Number(window.innerWidth || 0),
    innerHeight: Number(window.innerHeight || 0),
    dpr: Number(window.devicePixelRatio || 1)
  };
  const canvas = document.createElement('canvas');
  const gl = canvas.getContext('webgl2') || canvas.getContext('webgl') || canvas.getContext('experimental-webgl');
  if (!gl) return info;
  const dbg = gl.getExtension('WEBGL_debug_renderer_info');
  info.ok = true;
  info.renderer = String(dbg ? gl.getParameter(dbg.UNMASKED_RENDERER_WEBGL) : gl.getParameter(gl.RENDERER));
  info.vendor = String(dbg ? gl.getParameter(dbg.UNMASKED_VENDOR_WEBGL) : gl.getParameter(gl.VENDOR));
  return info;
})()
'@
    $glInfo = Invoke-CdpEval -PageCdp $PageCdp -Expression $webglExpr -TimeoutMs 10000
    $renderer = if ($glInfo -and $glInfo["renderer"]) { [string]$glInfo["renderer"] } else { "" }
    $innerW = if ($glInfo -and $glInfo["innerWidth"]) { [int]$glInfo["innerWidth"] } else { 0 }
    $innerH = if ($glInfo -and $glInfo["innerHeight"]) { [int]$glInfo["innerHeight"] } else { 0 }
    $dpr = if ($glInfo -and $glInfo["dpr"]) { [double]$glInfo["dpr"] } else { 1.0 }

    $viewportStr = if ($dpr -eq 1.0) { "${innerW}x${innerH}" } else { "${innerW}x${innerH}@${dpr}x" }

    $cmdLine = ""
    $auxRenderer = ""
    $gpuCompositing = ""
    $softwareRendering = $false
    $activeDeviceStr = ""

    if ($sysInfo) {
        if ($sysInfo.ContainsKey("commandLine") -and $sysInfo["commandLine"]) {
            $cmdLine = [string]$sysInfo["commandLine"]
        }
        if ($sysInfo.ContainsKey("gpu") -and $sysInfo["gpu"]) {
            $gpu = $sysInfo["gpu"]
            if ($gpu.ContainsKey("auxAttributes") -and $gpu["auxAttributes"]) {
                $aux = $gpu["auxAttributes"]
                if ($aux.ContainsKey("glRenderer") -and $aux["glRenderer"]) {
                    $auxRenderer = [string]$aux["glRenderer"]
                }
                if ($aux.ContainsKey("softwareRendering") -and $aux["softwareRendering"]) {
                    $softwareRendering = [bool]$aux["softwareRendering"]
                }
            }
            if ($gpu.ContainsKey("featureStatus") -and $gpu["featureStatus"]) {
                $fs = $gpu["featureStatus"]
                if ($fs.ContainsKey("gpu_compositing") -and $fs["gpu_compositing"]) {
                    $gpuCompositing = [string]$fs["gpu_compositing"]
                }
            }
            if ($gpu.ContainsKey("devices") -and $gpu["devices"]) {
                $devs = @($gpu["devices"])
                $activeDev = $null
                foreach ($d in $devs) {
                    if ($d -and $d.ContainsKey("active") -and [bool]$d["active"]) {
                        $activeDev = $d
                        break
                    }
                }
                if (-not $activeDev -and $devs.Count -gt 0) {
                    $activeDev = $devs[0]
                }
                if ($activeDev -and $activeDev.ContainsKey("deviceString")) {
                    $activeDeviceStr = [string]$activeDev["deviceString"]
                }
            }
        }
    }

    $badSwPattern = '(?i)(WARP|Microsoft Basic Render|SwiftShader|Disabled|Software only)'
    $hasSwFallback = $false
    if (-not $glInfo -or -not [bool]$glInfo["ok"] -or [string]::IsNullOrWhiteSpace($renderer)) {
        $hasSwFallback = $true
    }
    if ($softwareRendering) {
        $hasSwFallback = $true
    }
    if ($renderer -match $badSwPattern) {
        $hasSwFallback = $true
    }
    if ($auxRenderer -and ($auxRenderer -match $badSwPattern)) {
        $hasSwFallback = $true
    }
    if ($activeDeviceStr -and ($activeDeviceStr -match '(?i)(Microsoft Basic Render|WARP)')) {
        $hasSwFallback = $true
    }
    if ($gpuCompositing -and ($gpuCompositing -notmatch '(?i)^enabled' -or $gpuCompositing -match '(?i)software')) {
        $hasSwFallback = $true
    }
    if ($renderer -notmatch '(?i)ANGLE' -or $renderer -notmatch '(?i)VideoCore VII' -or $renderer -notmatch '(?i)Direct3D11') {
        $hasSwFallback = $true
    }

    return @{
        warp_fallback   = $hasSwFallback
        gl_renderer     = $renderer
        viewport        = $viewportStr
        command_line    = $cmdLine
        gpu_compositing = $gpuCompositing
    }
}

function Invoke-MotionMarkWorkload {
    param(
        [RasPutWinUxChrome.CdpSession]$PageCdp,
        [string]$Url,
        [int]$TimeoutSec
    )
    Write-Step "Navigating to MotionMark 1.3.1 ($Url)..."
    $loaded = $false
    for ($attempt = 1; $attempt -le 3; $attempt++) {
        try {
            Invoke-CdpNavigateAndWait -PageCdp $PageCdp -Url $Url -TimeoutSec 45
            $loaded = $true
            break
        } catch {
            Write-Step "MotionMark navigation attempt $attempt failed: $($_.Exception.Message)"
            Start-Sleep -Seconds 3
        }
    }
    if (-not $loaded) {
        throw "Failed to load MotionMark URL: $Url"
    }

    [RasPutWinUxChrome.NativeHelpers]::MoveCursorToBottomRight()

    $readyExpr = @'
(() => {
  const btn = document.getElementById('start-button');
  const ctrlOk = typeof window.benchmarkController === 'object' && window.benchmarkController !== null &&
                 typeof window.benchmarkController.startBenchmark === 'function';
  return {
    ctrlOk: ctrlOk,
    btnReady: Boolean(btn && !btn.disabled)
  };
})()
'@
    $initDeadline = (Get-Date).AddSeconds(20)
    $ctrlReady = $false
    while ((Get-Date) -lt $initDeadline) {
        $st = Invoke-CdpEval -PageCdp $PageCdp -Expression $readyExpr -TimeoutMs 8000
        if ($st -and [bool]$st["ctrlOk"]) {
            $ctrlReady = $true
            if ([bool]$st["btnReady"]) {
                break
            }
        }
        Start-Sleep -Milliseconds 600
    }
    if (-not $ctrlReady) {
        throw "MotionMark window.benchmarkController did not initialize on $Url"
    }

    Write-Step "Starting MotionMark 1.3.1 via window.benchmarkController.startBenchmark()..."
    [void](Invoke-CdpEval -PageCdp $PageCdp -Expression "(() => { window.benchmarkController.startBenchmark(); return true; })()" -TimeoutMs 15000)

    $pollExpr = @'
(() => {
  const required = ['Multiply', 'Canvas Arcs', 'Leaves', 'Paths', 'Canvas Lines', 'Images', 'Design', 'Suits'];
  const resultsSec = document.querySelector('section#results.selected');
  if (!resultsSec) {
    const frame = document.querySelector('#test-container iframe');
    return {
      done: false,
      activeFrame: frame ? String(frame.getAttribute('src') || '') : ''
    };
  }
  const round2 = (n) => Math.round(Number(n) * 100) / 100;
  let overall = null;
  const subtests = {};
  if (window.benchmarkRunnerClient && window.benchmarkRunnerClient.results) {
    const dash = window.benchmarkRunnerClient.results;
    if (typeof dash.score === 'number' && isFinite(dash.score)) {
      overall = round2(dash.score);
    }
    const iters = dash.results;
    if (Array.isArray(iters) && iters.length > 0 && iters[0]) {
      const testsObj = iters[0].testsResults || iters[0].tests || {};
      for (const suiteName of Object.keys(testsObj)) {
        const suite = testsObj[suiteName] || {};
        for (const testName of Object.keys(suite)) {
          const entry = suite[testName];
          if (entry && typeof entry.score === 'number' && isFinite(entry.score)) {
            subtests[testName] = round2(entry.score);
          }
        }
      }
    }
  }
  if (overall === null) {
    const scoreEl = document.querySelector('#results .score');
    if (scoreEl) {
      const parsed = parseFloat(String(scoreEl.textContent || '').trim());
      if (isFinite(parsed)) overall = round2(parsed);
    }
  }
  const nameCells = Array.from(document.querySelectorAll('#results-header tbody tr td:not(.suites-separator)'));
  const scoreCells = Array.from(document.querySelectorAll('#results-score tbody tr td:not(.suites-separator)'));
  for (let i = 0; i < Math.min(nameCells.length, scoreCells.length); i++) {
    const k = String(nameCells[i].textContent || '').trim();
    const v = parseFloat(String(scoreCells[i].textContent || '').trim());
    if (k && !(k in subtests) && isFinite(v)) {
      subtests[k] = round2(v);
    }
  }
  const ordered = {};
  const missing = [];
  for (const k of required) {
    if (typeof subtests[k] === 'number' && isFinite(subtests[k])) {
      ordered[k] = subtests[k];
    } else {
      missing.push(k);
    }
  }
  return {
    done: true,
    score: overall,
    subtests: ordered,
    missing: missing
  };
})()
'@

    $lastStage = ""
    $runDeadline = (Get-Date).AddSeconds($TimeoutSec)
    while ((Get-Date) -lt $runDeadline) {
        Start-Sleep -Seconds 3
        $res = Invoke-CdpEval -PageCdp $PageCdp -Expression $pollExpr -TimeoutMs 15000
        if (-not $res) {
            continue
        }
        if ([bool]$res["done"]) {
            $missing = @($res["missing"])
            if ($null -eq $res["score"] -or $missing.Count -gt 0) {
                throw "MotionMark completed with incomplete results (score=$($res['score']), missing=$($missing -join ','))."
            }
            $mmSub = [ordered]@{}
            foreach ($k in @("Multiply", "Canvas Arcs", "Leaves", "Paths", "Canvas Lines", "Images", "Design", "Suits")) {
                $mmSub[$k] = [math]::Round([double]$res["subtests"][$k], 2)
            }
            $mmScore = [math]::Round([double]$res["score"], 2)
            Write-Step "MotionMark 1.3.1 complete: composite=$mmScore"
            return @{
                score    = $mmScore
                subtests = $mmSub
            }
        } else {
            $curStage = [string]$res["activeFrame"]
            if ($curStage -and $curStage -ne $lastStage) {
                Write-Step "MotionMark stage active: $curStage"
                $lastStage = $curStage
            }
        }
    }
    throw "MotionMark 1.3.1 timed out after $TimeoutSec seconds."
}

function Invoke-Speedometer3Workload {
    param(
        [RasPutWinUxChrome.CdpSession]$PageCdp,
        [string]$Url,
        [int]$TimeoutSec,
        [string]$Label = "Chrome"
    )
    Write-Step "[$Label] Navigating to Speedometer 3.0 ($Url)..."
    $loaded = $false
    for ($attempt = 1; $attempt -le 3; $attempt++) {
        try {
            Invoke-CdpNavigateAndWait -PageCdp $PageCdp -Url $Url -TimeoutSec 45
            $loaded = $true
            break
        } catch {
            Write-Step "[$Label] Speedometer navigation attempt $attempt failed: $($_.Exception.Message)"
            Start-Sleep -Seconds 3
        }
    }
    if (-not $loaded) {
        throw "[$Label] Failed to load Speedometer 3.0 URL: $Url"
    }

    [RasPutWinUxChrome.NativeHelpers]::MoveCursorToBottomRight()

    $startExpr = @'
(() => {
  const btn = document.querySelector('.start-tests-button');
  const client = globalThis.benchmarkClient;
  if (document.readyState !== 'complete' || !btn || !client) {
    return { ready: false, started: false };
  }
  if (!client._isRunning && !client._hasResults) {
    btn.click();
  }
  return {
    ready: true,
    started: Boolean(client._isRunning || client._hasResults)
  };
})()
'@
    $started = $false
    $startDeadline = (Get-Date).AddSeconds(25)
    while ((Get-Date) -lt $startDeadline) {
        $st = Invoke-CdpEval -PageCdp $PageCdp -Expression $startExpr -TimeoutMs 10000
        if ($st -and [bool]$st["started"]) {
            $started = $true
            break
        }
        Start-Sleep -Milliseconds 600
    }
    if (-not $started) {
        throw "[$Label] Speedometer 3.0 failed to start after clicking .start-tests-button."
    }
    Write-Step "[$Label] Speedometer 3.0 running..."

    $pollExpr = @'
(() => {
  const resEl = document.querySelector('#result-number');
  const resText = resEl ? String(resEl.textContent || '').trim() : '';
  const client = globalThis.benchmarkClient;
  const isRunning = client ? Boolean(client._isRunning) : false;
  if (!resText || isRunning) {
    const lbl = document.getElementById('info-label');
    const prog = document.getElementById('info-progress');
    return {
      done: false,
      suite: lbl ? String(lbl.textContent || '').trim() : '',
      progress: prog ? String(prog.textContent || '').trim() : ''
    };
  }
  const round2 = (n) => Math.round(Number(n) * 100) / 100;
  let score = parseFloat(resText);
  if (!isFinite(score) && client && client.metrics && client.metrics.Score && isFinite(client.metrics.Score.mean)) {
    score = client.metrics.Score.mean;
  }
  score = isFinite(score) ? round2(score) : null;
  const subtests = {};
  if (client && client.metrics) {
    const metricsList = Object.values(client.metrics);
    for (const m of metricsList) {
      if (m && !m.parent && Array.isArray(m.children) && m.children.length > 0 && typeof m.mean === 'number' && isFinite(m.mean)) {
        subtests[String(m.name)] = round2(m.mean);
      }
    }
  }
  if (Object.keys(subtests).length === 0 && client && Array.isArray(client._measuredValuesList) && client._measuredValuesList.length > 0) {
    const sums = {};
    const counts = {};
    for (const iter of client._measuredValuesList) {
      if (!iter || !iter.tests) continue;
      for (const sName of Object.keys(iter.tests)) {
        const total = iter.tests[sName] ? iter.tests[sName].total : NaN;
        if (typeof total === 'number' && isFinite(total)) {
          sums[sName] = (sums[sName] || 0) + total;
          counts[sName] = (counts[sName] || 0) + 1;
        }
      }
    }
    for (const sName of Object.keys(sums)) {
      subtests[sName] = round2(sums[sName] / counts[sName]);
    }
  }
  return {
    done: true,
    score: score,
    subtests: subtests
  };
})()
'@

    $pollCount = 0
    $runDeadline = (Get-Date).AddSeconds($TimeoutSec)
    while ((Get-Date) -lt $runDeadline) {
        Start-Sleep -Seconds 3
        $pollCount++
        $res = Invoke-CdpEval -PageCdp $PageCdp -Expression $pollExpr -TimeoutMs 15000
        if (-not $res) {
            continue
        }
        if ([bool]$res["done"]) {
            if ($null -eq $res["score"]) {
                throw "[$Label] Speedometer 3.0 finished without a valid numeric #result-number."
            }
            $spScore = [math]::Round([double]$res["score"], 2)
            $spSub = [ordered]@{}
            if ($res["subtests"]) {
                foreach ($entry in $res["subtests"].GetEnumerator()) {
                    $spSub[[string]$entry.Key] = [math]::Round([double]$entry.Value, 2)
                }
            }
            Write-Step "[$Label] Speedometer 3.0 complete: score=$spScore ($($spSub.Count) suites)"
            return @{
                score    = $spScore
                subtests = $spSub
            }
        } elseif (($pollCount % 4) -eq 0 -and $res["progress"]) {
            Write-Step "[$Label] Speedometer progress: $($res['progress']) ($($res['suite']))"
        }
    }
    throw "[$Label] Speedometer 3.0 timed out after $TimeoutSec seconds."
}

function Test-CdpMediaHwDecode {
    param([string[]]$CdpEvents)
    $sawPlatformTrue = $false
    $sawHwDecoderName = $false
    $sawSwDecoder = $false

    foreach ($ev in @($CdpEvents)) {
        if (-not $ev -or $ev.IndexOf("Media.", [StringComparison]::Ordinal) -lt 0) {
            continue
        }
        if ($ev -match '"kIsPlatformVideoDecoder"\s*,\s*"value"\s*:\s*(true|"true")' -or
            $ev -match '"is_platform_decoder"\s*:\s*true') {
            $sawPlatformTrue = $true
        }
        if ($ev -match '(?i)(D3D11VideoDecoder|MediaFoundationVideoDecoder|DXVAVideoDecoder)') {
            $sawHwDecoderName = $true
        }
        if ($ev -match '(?i)(FFmpegVideoDecoder|VpxVideoDecoder|Dav1dVideoDecoder|Gav1VideoDecoder)') {
            $sawSwDecoder = $true
        }
    }
    return (($sawPlatformTrue -or $sawHwDecoderName) -and (-not $sawSwDecoder))
}

function Invoke-Video1080p60Workload {
    param(
        [RasPutWinUxChrome.CdpSession]$PageCdp,
        [int]$ServerPort,
        [string]$ClipFileName,
        [int]$DurationSec,
        [bool]$VerifyHevcHwDecode
    )
    $node1Pre = $null
    if ($VerifyHevcHwDecode) {
        try {
            $preSnap = Get-HardwareTelemetrySnapshot
            $node1Pre = $preSnap.node1_frames
        } catch {}
    }

    $PageCdp.ClearCapturedEvents()
    try {
        [void]$PageCdp.SendCommand("Media.enable", "{}", 5000)
    } catch {}

    $playerUrl = "http://127.0.0.1:$ServerPort/video_player.html?src=$([Uri]::EscapeDataString($ClipFileName))"
    Write-Step "Starting 1080p60 video playback ($ClipFileName, ${DurationSec}s) via $playerUrl..."
    Invoke-CdpNavigateAndWait -PageCdp $PageCdp -Url $playerUrl -TimeoutSec 25

    $jss = New-JsonSerializer
    # Dispatch trusted click inside viewport so <video> enters HTML5 element fullscreen cleanly
    try {
        $pressParams = $jss.Serialize(@{ type = "mousePressed"; x = 400; y = 300; button = "left"; clickCount = 1 })
        $relParams   = $jss.Serialize(@{ type = "mouseReleased"; x = 400; y = 300; button = "left"; clickCount = 1 })
        [void]$PageCdp.SendCommand("Input.dispatchMouseEvent", $pressParams, 5000)
        [void]$PageCdp.SendCommand("Input.dispatchMouseEvent", $relParams, 5000)
    } catch {}
    [RasPutWinUxChrome.NativeHelpers]::MoveCursorToBottomRight()

    # Wait for active frame decode & presentation, then latch steady-state baseline immediately
    $playReady = $false
    $waitPlayDeadline = (Get-Date).AddSeconds(20)
    while ((Get-Date) -lt $waitPlayDeadline) {
        Start-Sleep -Milliseconds 250
        $q = Invoke-CdpEval -PageCdp $PageCdp -Expression "window.__rpwSampleQuality ? window.__rpwSampleQuality() : null" -TimeoutMs 5000
        if ($q) {
            if ($q["error"]) {
                throw "Video playback error on ${ClipFileName}: $($q['error'])"
            }
            if ([bool]$q["playing"] -and [int]$q["rawTotal"] -ge 5) {
                $playReady = $true
                break
            }
        }
    }
    if (-not $playReady) {
        throw "Video element failed to reach active 1080p60 playback on $ClipFileName."
    }

    [void](Invoke-CdpEval -PageCdp $PageCdp -Expression "window.__rpwResetBaseline()" -TimeoutMs 5000)

    $cpuCounter = New-Object System.Diagnostics.PerformanceCounter("Processor", "% Processor Time", "_Total", $true)
    try {
        # Prime counter baseline at t=0
        [void]$cpuCounter.NextValue()
        $cpuSamples = New-Object System.Collections.Generic.List[double]

        for ($sec = 1; $sec -le $DurationSec; $sec++) {
            Start-Sleep -Milliseconds 1000
            $sample = [double]$cpuCounter.NextValue()
            if (-not [double]::IsNaN($sample) -and -not [double]::IsInfinity($sample)) {
                $cpuSamples.Add($sample)
            }
            if (($sec % 15) -eq 0 -and $sec -lt $DurationSec) {
                $midQ = Invoke-CdpEval -PageCdp $PageCdp -Expression "window.__rpwSampleQuality()" -TimeoutMs 5000
                if ($midQ -and $midQ["error"]) {
                    throw "Video playback error mid-run on ${ClipFileName}: $($midQ['error'])"
                }
            }
        }
    } finally {
        $cpuCounter.Dispose()
    }

    $finalQ = Invoke-CdpEval -PageCdp $PageCdp -Expression "window.__rpwSampleQuality()" -TimeoutMs 10000
    if (-not $finalQ) {
        throw "Failed to read getVideoPlaybackQuality() after ${DurationSec}s on $ClipFileName."
    }
    if ($finalQ["error"]) {
        throw "Video error on ${ClipFileName}: $($finalQ['error'])"
    }

    $droppedFrames = [int]$finalQ["droppedFrames"]
    $totalFrames   = [int]$finalQ["totalFrames"]
    if ($totalFrames -le 0) {
        throw "Zero video frames presented during ${DurationSec}s playback of $ClipFileName."
    }
    $droppedPct = [math]::Round(($droppedFrames * 100.0) / [double]$totalFrames, 2)

    $avgCpu = 0.0
    if ($cpuSamples.Count -gt 0) {
        $sumCpu = 0.0
        foreach ($v in $cpuSamples) { $sumCpu += $v }
        $avgCpu = [math]::Round($sumCpu / [double]$cpuSamples.Count, 2)
    }

    $resultObj = [ordered]@{
        dropped_frames = $droppedFrames
        total_frames   = $totalFrames
        dropped_pct    = $droppedPct
        cpu_pct        = $avgCpu
    }

    if ($VerifyHevcHwDecode) {
        $PageCdp.DrainEvents(300)
        $cdpEvents = $PageCdp.GetCapturedEvents()
        $cdpHwOk = Test-CdpMediaHwDecode -CdpEvents $cdpEvents

        $node1Delta = [int64]-1
        $node1Ready = $false
        try {
            $postSnap = Get-HardwareTelemetrySnapshot
            $node1Ready = [bool]$postSnap.node1_ready
            if ($null -ne $node1Pre -and $null -ne $postSnap.node1_frames) {
                $node1Delta = [int64]$postSnap.node1_frames - [int64]$node1Pre
            }
        } catch {}

        $hwVerified = $false
        if ($node1Delta -ge 0) {
            # Authoritative BCM2712 Node 1 silicon frame counter available
            $hwVerified = ($node1Ready -and $node1Delta -ge [math]::Max(30, [int]($totalFrames * 0.5)))
        } else {
            $hwVerified = $cdpHwOk
        }

        $resultObj["hw_decode_verified"] = [bool]$hwVerified
        Write-Step "HEVC 1080p60 complete: dropped=$droppedFrames/$totalFrames (${droppedPct}%), cpu=${avgCpu}%, node1_delta=$node1Delta, cdp_hw=$cdpHwOk, hw_decode_verified=$hwVerified"
    } else {
        Write-Step "H.264 1080p60 complete: dropped=$droppedFrames/$totalFrames (${droppedPct}%), cpu=${avgCpu}%"
    }

    return $resultObj
}

function Get-VideoPlayerHtmlText {
    $htmlFile = Join-Path $PSScriptRoot "video_player.html"
    if (Test-Path -LiteralPath $htmlFile) {
        return [System.IO.File]::ReadAllText($htmlFile, [System.Text.Encoding]::UTF8)
    }
    return @'
<!DOCTYPE html><html><head><meta charset="utf-8"><style>html,body{margin:0;padding:0;width:100vw;height:100vh;background:#000;overflow:hidden;cursor:none;}video{display:block;width:100vw;height:100vh;object-fit:contain;background:#000;}</style></head>
<body><video id="v" muted playsinline loop preload="auto"></video><script>
(function(){var v=document.getElementById('v'),src=(new URLSearchParams(location.search)).get('src')||'',st={baseD:0,baseT:0,err:null};
function rq(){var q=v.getVideoPlaybackQuality?v.getVideoPlaybackQuality():{droppedVideoFrames:v.webkitDroppedFrameCount||0,totalVideoFrames:v.webkitDecodedFrameCount||0};return{d:Number(q.droppedVideoFrames||0),t:Number(q.totalVideoFrames||0)};}
v.addEventListener('error',function(){st.err=v.error?('MediaError('+v.error.code+')'):'VideoError';});
document.addEventListener('click',function(){if(!document.fullscreenElement&&v.requestFullscreen){v.requestFullscreen().catch(function(){});}if(v.paused&&src){v.play().catch(function(){});}});
window.__rpwResetBaseline=function(){var q=rq();st.baseD=q.d;st.baseT=q.t;return st;};
window.__rpwSampleQuality=function(){var q=rq(),d=Math.max(0,q.d-st.baseD),t=Math.max(0,q.t-st.baseT);return{playing:Boolean(!v.paused&&!v.ended&&v.readyState>=2),rawDropped:q.d,rawTotal:q.t,droppedFrames:d,totalFrames:t,droppedPct:t>0?(d*100/t):0,error:st.err};};
if(src){v.src='/'+src.replace(/^\/+/,'');v.play().catch(function(e){st.err=String(e);});}else{st.err='Missing src';}})();
</script></body></html>
'@
}

# =========================================================================
# Main Benchmark Orchestration (Interactive Session 1)
# =========================================================================
$exitCode = 0
$activeBrowser = $null
$videoServer = $null
$profileRoot = Join-Path $FixturesDir "_profiles"
New-Item -ItemType Directory -Force -Path $profileRoot | Out-Null

$dispW = 0
$dispH = 0
$dispHz = 0
$winDisplayMode = [RasPutWinUxChrome.NativeHelpers]::GetPrimaryDisplayMode([ref]$dispW, [ref]$dispH, [ref]$dispHz)

$report = [ordered]@{
    timestamp_utc           = (Get-Date).ToUniversalTime().ToString("yyyy-MM-ddTHH:mm:ssZ")
    browser                 = "Google Chrome"
    browser_version         = ""
    sandbox_verified        = $false
    warp_fallback           = $false
    gl_renderer             = ""
    display_mode            = $winDisplayMode
    viewport                = ""
    throttled_pre           = "0x0"
    throttled_post          = "0x0"
    soc_temp_pre_c          = $null
    soc_temp_post_c         = $null
    motionmark_score        = $null
    motionmark_subtests     = [ordered]@{
        "Multiply"     = $null
        "Canvas Arcs"  = $null
        "Leaves"       = $null
        "Paths"        = $null
        "Canvas Lines" = $null
        "Images"       = $null
        "Design"       = $null
        "Suits"        = $null
    }
    speedometer3_score      = $null
    speedometer3_subtests   = [ordered]@{}
    edge_speedometer3_score = $null
    video_1080p60_h264      = $null
    video_1080p60_hevc      = $null
}

try {
    [RasPutWinUxChrome.NativeHelpers]::PreventDisplaySleep()
    Write-Step "Session $currentSessionId interactive worker started (DisplayMode=$winDisplayMode)."

    # 1. Pre-run Thermal / Power Gate
    $preHw = Get-HardwareTelemetrySnapshot
    $report["throttled_pre"] = $preHw.throttled_hex
    $report["soc_temp_pre_c"] = $preHw.temp_c
    if ($winDisplayMode -eq "unknown" -and $preHw.display_mode) {
        $report["display_mode"] = $preHw.display_mode
    }
    Write-Step "Pre-run SoC telemetry: temp=$($preHw.temp_c) C, throttled=$($preHw.throttled_hex)"

    # 2. Opt-in vc7umd11 ETW Telemetry Setup (Zero File/Registry/ACL Mutations in UMD)
    if ($EnableDriverTrace) {
        Write-Step "Preparing vc7umd11 ETW per-present telemetry ($($script:UmdEtwProviderGuid)) -> $TraceCsvDir..."
        Clear-PreviousChromeTraceCsvs -CsvDir $TraceCsvDir
    }

    # 3. Launch Clean Sandboxed Chrome + Verify Hardware Acceleration Gate + MotionMark 1.3.1
    $etlMm = if ($EnableDriverTrace) { Start-UmdEtwWorkloadSession -CsvDir $TraceCsvDir -WorkloadTag "motionmark" } else { "" }
    $activeBrowser = Start-SandboxedBrowser -ExePath $ChromeExe -ProcessNameNoExt "chrome" -Port $CdpPort -ProfileParentDir $profileRoot
    if ($activeBrowser.BrowserField -match '/(.+)$') {
        $report["browser_version"] = $Matches[1].Trim()
    } else {
        $report["browser_version"] = (Get-Item -LiteralPath $ChromeExe).VersionInfo.ProductVersion
    }

    $pageCdp = New-Object RasPutWinUxChrome.CdpSession($activeBrowser.PageWsUrl, 15000)
    try {
        [void]$pageCdp.SendCommand("Page.enable", "{}", 10000)
        [void]$pageCdp.SendCommand("Runtime.enable", "{}", 10000)

        $hwGate = Test-HardwareAccelerationGate -BrowserWsUrl $activeBrowser.BrowserWsUrl -PageCdp $pageCdp
        $report["gl_renderer"] = $hwGate.gl_renderer
        $report["viewport"] = $hwGate.viewport
        $report["warp_fallback"] = [bool]$hwGate.warp_fallback

        $sandboxOk = Test-BrowserSandboxIntegrity -ProcessNameNoExt "chrome" -ExpectedSessionId $currentSessionId -BrowserCommandLine $hwGate.command_line
        $report["sandbox_verified"] = [bool]$sandboxOk
        Write-Step "Chrome $($report['browser_version']) gate: renderer='$($hwGate.gl_renderer)', viewport=$($hwGate.viewport), sandbox_verified=$sandboxOk, warp_fallback=$($hwGate.warp_fallback)"

        if ($hwGate.warp_fallback) {
            $exitCode = 2
            throw "CRITICAL GATE FAILURE: Software/WARP fallback detected ('$($hwGate.gl_renderer)'). Exiting immediately."
        }

        if (-not $sandboxOk) {
            $exitCode = 4
            throw "CRITICAL GATE FAILURE: Chrome AppContainer/Low-Integrity sandbox verification failed."
        }

        if ($preHw.throttled_u32 -ne 0) {
            $exitCode = 3
            throw "THERMAL/POWER GATE FAILURE: Pre-run ThrottledFlags=$($preHw.throttled_hex) != 0x0."
        }

        if (-not $SkipMotionMark) {
            $mmRes = Invoke-MotionMarkWorkload -PageCdp $pageCdp -Url $MotionMarkUrl -TimeoutSec $MotionMarkTimeoutSec
            $report["motionmark_score"] = $mmRes.score
            $report["motionmark_subtests"] = $mmRes.subtests
        }
    } finally {
        $pageCdp.Dispose()
    }
    Stop-SandboxedBrowser -Handle $activeBrowser
    $activeBrowser = $null
    if ($EnableDriverTrace) {
        Stop-AndConvertUmdEtwWorkloadSession -EtlPath $etlMm -CsvDir $TraceCsvDir -ReportPath $OutJson -WorkloadTag "motionmark"
    }

    # 4. Speedometer 3.0 (Clean Sandboxed Chrome Instance)
    if (-not $SkipSpeedometer) {
        $etlSp = if ($EnableDriverTrace) { Start-UmdEtwWorkloadSession -CsvDir $TraceCsvDir -WorkloadTag "speedometer3" } else { "" }
        $activeBrowser = Start-SandboxedBrowser -ExePath $ChromeExe -ProcessNameNoExt "chrome" -Port $CdpPort -ProfileParentDir $profileRoot
        $pageCdp = New-Object RasPutWinUxChrome.CdpSession($activeBrowser.PageWsUrl, 15000)
        try {
            $spRes = Invoke-Speedometer3Workload -PageCdp $pageCdp -Url $SpeedometerUrl -TimeoutSec $SpeedometerTimeoutSec -Label "Chrome"
            $report["speedometer3_score"] = $spRes.score
            $report["speedometer3_subtests"] = $spRes.subtests
        } finally {
            $pageCdp.Dispose()
        }
        Stop-SandboxedBrowser -Handle $activeBrowser
        $activeBrowser = $null
        if ($EnableDriverTrace) {
            Stop-AndConvertUmdEtwWorkloadSession -EtlPath $etlSp -CsvDir $TraceCsvDir -ReportPath $OutJson -WorkloadTag "speedometer3"
        }
    }

    # 5. Optional Microsoft Edge Speedometer 3.0 (-IncludeEdge)
    if ($IncludeEdge -and -not $SkipSpeedometer) {
        $resolvedEdge = $EdgeExe
        if (-not $resolvedEdge) {
            foreach ($candEdge in @(
                "C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
                "C:\Program Files\Microsoft\Edge\Application\msedge.exe"
            )) {
                if (Test-Path -LiteralPath $candEdge) {
                    $resolvedEdge = $candEdge
                    break
                }
            }
        }
        if ($resolvedEdge -and (Test-Path -LiteralPath $resolvedEdge)) {
            $etlEdge = if ($EnableDriverTrace) { Start-UmdEtwWorkloadSession -CsvDir $TraceCsvDir -WorkloadTag "edge_speedometer3" } else { "" }
            $activeBrowser = Start-SandboxedBrowser -ExePath $resolvedEdge -ProcessNameNoExt "msedge" -Port $CdpPort -ProfileParentDir $profileRoot
            $pageCdp = New-Object RasPutWinUxChrome.CdpSession($activeBrowser.PageWsUrl, 15000)
            try {
                $edgeRes = Invoke-Speedometer3Workload -PageCdp $pageCdp -Url $SpeedometerUrl -TimeoutSec $SpeedometerTimeoutSec -Label "Edge"
                $report["edge_speedometer3_score"] = $edgeRes.score
            } finally {
                $pageCdp.Dispose()
            }
            Stop-SandboxedBrowser -Handle $activeBrowser
            $activeBrowser = $null
            if ($EnableDriverTrace) {
                Stop-AndConvertUmdEtwWorkloadSession -EtlPath $etlEdge -CsvDir $TraceCsvDir -ReportPath $OutJson -WorkloadTag "edge_speedometer3"
            }
        } else {
            Write-Step "[WARN] -IncludeEdge specified, but msedge.exe is not installed on this image; skipping Edge Speedometer 3.0."
        }
    }

    # 6. 1080p60 Loopback HTTP Video Playback (H.264 + HEVC, 60s each)
    if (-not $SkipVideo) {
        $h264Clip = "test_1080p60_h264.mp4"
        $hevcClip = "test_1080p60_hevc.mp4"
        $h264Path = Join-Path $FixturesDir $h264Clip
        $hevcPath = Join-Path $FixturesDir $hevcClip
        if (-not (Test-Path -LiteralPath $h264Path)) {
            throw "Missing required 1080p60 H.264 fixture: $h264Path"
        }
        if (-not (Test-Path -LiteralPath $hevcPath)) {
            throw "Missing required 1080p60 HEVC fixture: $hevcPath"
        }

        $playerHtmlText = Get-VideoPlayerHtmlText
        $videoServer = New-Object RasPutWinUxChrome.LoopbackVideoServer($FixturesDir, $playerHtmlText, $HttpPort)
        Write-Step "Loopback HTTP video server listening on http://127.0.0.1:$($videoServer.Port)/ (root=$FixturesDir)"

        # 6a. H.264 1080p60
        $etlH264 = if ($EnableDriverTrace) { Start-UmdEtwWorkloadSession -CsvDir $TraceCsvDir -WorkloadTag "video_h264" } else { "" }
        $activeBrowser = Start-SandboxedBrowser -ExePath $ChromeExe -ProcessNameNoExt "chrome" -Port $CdpPort -ProfileParentDir $profileRoot
        $pageCdp = New-Object RasPutWinUxChrome.CdpSession($activeBrowser.PageWsUrl, 15000)
        try {
            $report["video_1080p60_h264"] = Invoke-Video1080p60Workload `
                -PageCdp $pageCdp `
                -ServerPort $videoServer.Port `
                -ClipFileName $h264Clip `
                -DurationSec $VideoDurationSec `
                -VerifyHevcHwDecode $false
        } finally {
            $pageCdp.Dispose()
        }
        Stop-SandboxedBrowser -Handle $activeBrowser
        $activeBrowser = $null
        if ($EnableDriverTrace) {
            Stop-AndConvertUmdEtwWorkloadSession -EtlPath $etlH264 -CsvDir $TraceCsvDir -ReportPath $OutJson -WorkloadTag "video_h264"
        }

        # 6b. HEVC 1080p60
        $etlHevc = if ($EnableDriverTrace) { Start-UmdEtwWorkloadSession -CsvDir $TraceCsvDir -WorkloadTag "video_hevc" } else { "" }
        $activeBrowser = Start-SandboxedBrowser -ExePath $ChromeExe -ProcessNameNoExt "chrome" -Port $CdpPort -ProfileParentDir $profileRoot
        $pageCdp = New-Object RasPutWinUxChrome.CdpSession($activeBrowser.PageWsUrl, 15000)
        try {
            $report["video_1080p60_hevc"] = Invoke-Video1080p60Workload `
                -PageCdp $pageCdp `
                -ServerPort $videoServer.Port `
                -ClipFileName $hevcClip `
                -DurationSec $VideoDurationSec `
                -VerifyHevcHwDecode $true
        } finally {
            $pageCdp.Dispose()
        }
        Stop-SandboxedBrowser -Handle $activeBrowser
        $activeBrowser = $null
        if ($EnableDriverTrace) {
            Stop-AndConvertUmdEtwWorkloadSession -EtlPath $etlHevc -CsvDir $TraceCsvDir -ReportPath $OutJson -WorkloadTag "video_hevc"
        }

        $videoServer.Dispose()
        $videoServer = $null
    }

    # 7. Post-run Thermal / Power Gate & Report Write
    $postHw = Get-HardwareTelemetrySnapshot
    $report["throttled_post"] = $postHw.throttled_hex
    $report["soc_temp_post_c"] = $postHw.temp_c
    Write-Step "Post-run SoC telemetry: temp=$($postHw.temp_c) C, throttled=$($postHw.throttled_hex)"

    Save-ChromeReport -Report $report -Path $OutJson
    Write-Step "Wrote benchmark report to $OutJson"

    if ($postHw.throttled_u32 -ne 0) {
        $exitCode = 3
        throw "THERMAL/POWER GATE FAILURE: Post-run ThrottledFlags=$($postHw.throttled_hex) != 0x0 (run invalid)."
    }
} catch {
    Write-Host "[ERROR][chrome-perf] $($_.Exception.Message)"
    Write-Host ($_.ScriptStackTrace | Out-String)
    try {
        $errSnap = Get-HardwareTelemetrySnapshot
        $report["throttled_post"] = $errSnap.throttled_hex
        $report["soc_temp_post_c"] = $errSnap.temp_c
    } catch {}
    try {
        Save-ChromeReport -Report $report -Path $OutJson
    } catch {}
    if ($exitCode -eq 0) {
        $exitCode = 1
    }
} finally {
    if ($activeBrowser) {
        try { Stop-SandboxedBrowser -Handle $activeBrowser } catch {}
    }
    if ($videoServer) {
        try { $videoServer.Dispose() } catch {}
    }
    if ($EnableDriverTrace) {
        try {
            & logman.exe stop $script:UmdEtwSessionName -ets 2>$null | Out-Null
        } catch {}
    }
    try { [RasPutWinUxChrome.NativeHelpers]::RestoreSleepPolicy() } catch {}
    if (Test-Path -LiteralPath $profileRoot) {
        Remove-Item -LiteralPath $profileRoot -Recurse -Force -ErrorAction SilentlyContinue
    }
    if ($WorkerDoneFile) {
        try {
            Write-Utf8NoBom -Path $WorkerDoneFile -Text ("{`"exit_code`":$exitCode}")
        } catch {}
    }
}

exit $exitCode
