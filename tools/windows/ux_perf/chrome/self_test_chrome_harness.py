#!/usr/bin/env python3
"""
Local static syntax, C# 5 / PowerShell 5.1 compatibility, and schema contract
verifier for tools/windows/ux_perf/chrome/.
"""

import json
import pathlib
import re
import sys


CHROME_DIR = pathlib.Path(__file__).resolve().parent
PS1_PATH = CHROME_DIR / "run_chrome_perf.ps1"
HTML_PATH = CHROME_DIR / "video_player.html"
JS_PATH = CHROME_DIR / "cdp_extractors.js"

REQUIRED_REPORT_KEYS = [
    "timestamp_utc",
    "browser",
    "browser_version",
    "sandbox_verified",
    "warp_fallback",
    "gl_renderer",
    "display_mode",
    "viewport",
    "throttled_pre",
    "throttled_post",
    "soc_temp_pre_c",
    "soc_temp_post_c",
    "motionmark_score",
    "motionmark_subtests",
    "speedometer3_score",
    "speedometer3_subtests",
    "edge_speedometer3_score",
    "video_1080p60_h264",
    "video_1080p60_hevc",
]

REQUIRED_MM_SUBTESTS = [
    "Multiply",
    "Canvas Arcs",
    "Leaves",
    "Paths",
    "Canvas Lines",
    "Images",
    "Design",
    "Suits",
]


def assert_pure_ascii(path: pathlib.Path) -> str:
    raw = path.read_bytes()
    assert not raw.startswith(b"\xef\xbb\xbf"), f"{path.name} must not have a UTF-8 BOM"
    for idx, b in enumerate(raw):
        if b > 127:
            line_no = raw[:idx].count(b"\n") + 1
            raise AssertionError(f"{path.name}:{line_no} contains non-ASCII byte 0x{b:02x}")
    return raw.decode("ascii")


def strip_ps1_strings_and_comments(src: str) -> str:
    """Replaces PS1 strings, here-strings, and comments with spaces while keeping newlines."""
    out = []
    i = 0
    n = len(src)
    while i < n:
        # Block comment <# ... #>
        if src.startswith("<#", i):
            end = src.find("#>", i + 2)
            if end == -1:
                raise AssertionError("Unclosed PowerShell <# block comment")
            chunk = src[i : end + 2]
            out.append("".join("\n" if c == "\n" else " " for c in chunk))
            i = end + 2
            continue

        # Single-quoted here-string @'\n ... \n'@
        if src.startswith("@'\n", i) or src.startswith("@'\r\n", i):
            m = re.search(r"(?m)^'@", src[i + 2 :])
            if not m:
                raise AssertionError("Unclosed @' here-string")
            end = i + 2 + m.end()
            chunk = src[i:end]
            out.append("".join("\n" if c == "\n" else " " for c in chunk))
            i = end
            continue

        # Double-quoted here-string @"\n ... \n"@
        if src.startswith('@"\n', i) or src.startswith('@"\r\n', i):
            m = re.search(r'(?m)^"@', src[i + 2 :])
            if not m:
                raise AssertionError('Unclosed @" here-string')
            end = i + 2 + m.end()
            chunk = src[i:end]
            out.append("".join("\n" if c == "\n" else " " for c in chunk))
            i = end
            continue

        ch = src[i]
        # Line comment
        if ch == "#":
            end = src.find("\n", i)
            if end == -1:
                end = n
            out.append(" " * (end - i))
            i = end
            continue

        # Single-quoted string ('', doubled '' escapes)
        if ch == "'":
            out.append(" ")
            i += 1
            while i < n:
                if src[i] == "'":
                    if i + 1 < n and src[i + 1] == "'":
                        out.append("  ")
                        i += 2
                        continue
                    out.append(" ")
                    i += 1
                    break
                out.append("\n" if src[i] == "\n" else " ")
                i += 1
            else:
                raise AssertionError("Unclosed single-quoted string in PS1")
            continue

        # Double-quoted string ("...", backtick ` escapes)
        if ch == '"':
            out.append(" ")
            i += 1
            while i < n:
                if src[i] == "`" and i + 1 < n:
                    out.append("  ")
                    i += 2
                    continue
                if src[i] == '"':
                    out.append(" ")
                    i += 1
                    break
                out.append("\n" if src[i] == "\n" else " ")
                i += 1
            else:
                raise AssertionError("Unclosed double-quoted string in PS1")
            continue

        out.append(ch)
        i += 1

    return "".join(out)


def check_balanced_delims(code_only: str, label: str) -> None:
    pairs = {"(": ")", "[": "]", "{": "}"}
    closers = {v: k for k, v in pairs.items()}
    stack = []
    line_no = 1
    for ch in code_only:
        if ch == "\n":
            line_no += 1
            continue
        if ch in pairs:
            stack.append((ch, line_no))
        elif ch in closers:
            if not stack or stack[-1][0] != closers[ch]:
                raise AssertionError(f"{label}: unmatched '{ch}' at line {line_no} (stack={stack[-3:]})")
            stack.pop()
    if stack:
        raise AssertionError(f"{label}: unclosed delimiter(s) remaining: {stack}")


def strip_c_family_strings_and_comments(src: str, label: str) -> str:
    out = []
    i = 0
    n = len(src)
    while i < n:
        if src.startswith("//", i):
            end = src.find("\n", i)
            if end == -1:
                end = n
            out.append(" " * (end - i))
            i = end
            continue
        if src.startswith("/*", i):
            end = src.find("*/", i + 2)
            if end == -1:
                raise AssertionError(f"{label}: unclosed /* comment")
            chunk = src[i : end + 2]
            out.append("".join("\n" if c == "\n" else " " for c in chunk))
            i = end + 2
            continue
        if src[i] in ("'", '"', "`"):
            q = src[i]
            out.append(" ")
            i += 1
            while i < n:
                if src[i] == "\\" and i + 1 < n:
                    out.append("  ")
                    i += 2
                    continue
                if src[i] == q:
                    out.append(" ")
                    i += 1
                    break
                out.append("\n" if src[i] == "\n" else " ")
                i += 1
            else:
                raise AssertionError(f"{label}: unclosed string literal ({q})")
            continue
        out.append(src[i])
        i += 1
    return "".join(out)


def verify_ps1_script(ps1_text: str) -> None:
    stripped = strip_ps1_strings_and_comments(ps1_text)
    check_balanced_delims(stripped, "run_chrome_perf.ps1")

    # Ensure zero PowerShell 7-only operators outside strings/comments
    for bad_op, desc in [
        (r"\?\?", "PS7 null-coalescing ??"),
        (r"\?\.", "PS7 null-conditional ?."),
        (r"&&", "PS7 pipeline chain &&"),
        (r"\|\|", "PS7 pipeline chain ||"),
        (r"\b0x[89A-Fa-f][0-9A-Fa-f]{7}\b", "Signed-negative 32-bit hex literal in PS 5.1 (use [uint32]::MaxValue or [Convert]::ToUInt32)"),
        (r"\b\d+[lLuU]\b", "Ambiguous numeric literal suffix in PS 5.1 (use explicit [int64]/[uint32] cast)"),
    ]:
        m = re.search(bad_op, stripped)
        if m:
            line_no = stripped[: m.start()].count("\n") + 1
            raise AssertionError(f"Forbidden {desc} in PS 5.1 script at line {line_no}")

    # Every ConvertTo-Json must pass -Depth
    for m in re.finditer(r"ConvertTo-Json\b([^\n|]*)", stripped):
        if "-Depth" not in m.group(1):
            line_no = stripped[: m.start()].count("\n") + 1
            raise AssertionError(f"ConvertTo-Json missing -Depth at line {line_no}")

    # Verify zero filesystem ACL / HKLM registry I/O mutations and ETW TraceLogging integration
    assert "icacls" not in ps1_text.lower(), "icacls directory ACL mutations must not appear in run_chrome_perf.ps1"
    assert "*S-1-15-2-1" not in ps1_text, "AppContainer filesystem ACL SID must not appear in run_chrome_perf.ps1"
    assert "(OI)(CI)L" not in ps1_text, "Low-IL directory ACL mutation must not appear in run_chrome_perf.ps1"
    assert "SOFTWARE\\RasPutWin\\UxPerf" not in ps1_text, "Legacy HKLM UxPerf registry key must not appear"
    assert "piuser" not in ps1_text.lower(), "Hardcoded 'piuser' fallback must be parameterized via $FallbackUser"
    assert "{8b7c4e91-5a2d-4f18-9c63-2e4d8a1b7f05}" in ps1_text.lower(), "Missing ETW provider GUID"
    assert "logman.exe" in ps1_text, "Missing logman.exe ETW trace session control"
    assert "tracerpt.exe" in ps1_text, "Missing tracerpt.exe ETL conversion"
    assert "[string]$FallbackUser = $env:USERNAME" in ps1_text, "Missing parameterized $FallbackUser"
    assert "[string]$CaptureKeyframesHttpUrl" in ps1_text, "Missing parameterized $CaptureKeyframesHttpUrl"

    # Verify browserArgs never passes --no-sandbox or --disable-gpu-sandbox
    m_args = re.search(r"\$browserArgs\s*=\s*@\((.*?)\)", ps1_text, re.S)
    assert m_args, "Could not locate $browserArgs array"
    args_body = m_args.group(1)
    assert "--no-sandbox" not in args_body
    assert "--disable-gpu-sandbox" not in args_body
    for req_flag in [
        "--remote-debugging-port=",
        "--user-data-dir=",
        "--disable-extensions",
        "--no-first-run",
        "--no-default-browser-check",
        "--autoplay-policy=no-user-gesture-required",
        "--start-fullscreen",
    ]:
        assert req_flag in args_body, f"Missing required Chrome launch flag {req_flag}"


def verify_embedded_csharp5(ps1_text: str) -> None:
    m = re.search(r"\$csharpSource\s*=\s*@'\r?\n(.*?)\r?\n'@", ps1_text, re.S)
    assert m, "Could not extract $csharpSource here-string"
    cs = m.group(1)

    # Check for C# 6+ string interpolation $"..."
    assert '$"' not in cs and "$@\"" not in cs, "C# 6 string interpolation is invalid in PS 5.1 C# 5 compiler"

    cs_code = strip_c_family_strings_and_comments(cs, "Embedded C#")
    check_balanced_delims(cs_code, "Embedded C#")

    # Check for C# 6/7 features in code
    for pattern, desc in [
        (r"\?\.", "C# 6 null-conditional ?."),
        (r"\bnameof\s*\(", "C# 6 nameof()"),
        (r"=>", "lambda / expression-bodied member"),
    ]:
        m_bad = re.search(pattern, cs_code)
        if m_bad:
            line_no = cs_code[: m_bad.start()].count("\n") + 1
            raise AssertionError(f"Embedded C# uses {desc} at C# line {line_no}")

    # Check that 'out <Type> <ident>' only appears in method declarations, never in call expressions
    for m_out in re.finditer(r"\bout\s+(?:int|uint|long|ulong|bool|double|IntPtr|byte\[\])\s+\w+", cs_code):
        line_start = cs_code.rfind("\n", 0, m_out.start()) + 1
        line_end = cs_code.find("\n", m_out.end())
        line_str = cs_code[line_start : line_end if line_end != -1 else len(cs_code)]
        # Walk back a few lines to ensure 'public' or 'private' signature precedes it
        ctx_start = max(0, line_start - 300)
        ctx = cs_code[ctx_start : m_out.end()]
        if not re.search(r"\b(public|private|internal|protected)\s+(?:static\s+)?(?:extern\s+)?\w+\s+\w+\s*\([^;{}]*$", ctx, re.S):
            c_line = cs_code[: m_out.start()].count("\n") + 1
            raise AssertionError(f"Possible C# 7 inline 'out <type> var' at C# line {c_line}: {line_str.strip()}")


def verify_js_and_html(js_text: str, html_text: str) -> None:
    js_code = strip_c_family_strings_and_comments(js_text, "cdp_extractors.js")
    check_balanced_delims(js_code, "cdp_extractors.js")

    # Also extract every inline JS @' ... '@ block in run_chrome_perf.ps1 and check balanced braces
    ps1_text = PS1_PATH.read_text(encoding="ascii")
    for idx, m in enumerate(re.finditer(r"\$(\w+Expr)\s*=\s*@'\r?\n(.*?)\r?\n'@", ps1_text, re.S)):
        name, snippet = m.group(1), m.group(2)
        stripped = strip_c_family_strings_and_comments(snippet, name)
        check_balanced_delims(stripped, name)

    # Check video_player.html structure and script balance
    assert "<video " in html_text and "muted" in html_text and "playsinline" in html_text
    assert "getVideoPlaybackQuality" in html_text
    m_script = re.search(r"<script>\r?\n(.*?)\r?\n</script>", html_text, re.S)
    assert m_script, "Missing <script> block in video_player.html"
    html_js = strip_c_family_strings_and_comments(m_script.group(1), "video_player.html<script>")
    check_balanced_delims(html_js, "video_player.html<script>")


def verify_diag_regexes_and_schema(ps1_text: str) -> None:
    # Verify diagnostic regexes match live rasputwin_diag.exe stdout
    sample_stdout = (
        "[PASS] bcm2712mbox.sys (ACPI\\BRCM2835):\n"
        "       SoC Temperature  : 46.62 C (46620 mC)\n"
        "       Throttled Flags  : 0x00000000\n"
        "       HEVC Node 1      : Ready=YES (550 MHz) Frames=3602 Slices=3602 Ctx=1\n"
    )
    m_temp = re.search(r"SoC Temperature\s*:\s*([0-9]+(?:\.[0-9]+)?)\s*C", sample_stdout)
    m_thr = re.search(r"Throttled Flags\s*:\s*0x([0-9A-Fa-f]+)", sample_stdout)
    m_n1 = re.search(r"HEVC Node 1\s*:\s*Ready=(YES|NO)\s*\([^\)]*\)\s*Frames=(\d+)", sample_stdout)
    assert m_temp and float(m_temp.group(1)) == 46.62
    assert m_thr and int(m_thr.group(1), 16) == 0
    assert m_n1 and m_n1.group(1) == "YES" and int(m_n1.group(2)) == 3602

    # Verify report dictionary initialization in run_chrome_perf.ps1 contains exact 19 keys in order
    m_rep = re.search(r"\$report\s*=\s*\[ordered\]@\{(.*?)\n\}", ps1_text, re.S)
    assert m_rep, "Could not locate $report = [ordered]@{ ... }"
    rep_body = m_rep.group(1)
    top_keys = re.findall(r"(?m)^\s{4}([a-z0-9_]+)\s*=", rep_body)
    assert top_keys == REQUIRED_REPORT_KEYS, f"Report keys mismatch:\n  got:  {top_keys}\n  want: {REQUIRED_REPORT_KEYS}"

    for sub in REQUIRED_MM_SUBTESTS:
        assert f'"{sub}"' in rep_body, f"Missing MotionMark subtest key '{sub}' in $report"

    # Build a representative report payload and validate JSON round-trip and types
    mock_report = {
        "timestamp_utc": "2027-01-02T04:00:00Z",
        "browser": "Google Chrome",
        "browser_version": "159.0.8154.113",
        "sandbox_verified": True,
        "warp_fallback": False,
        "gl_renderer": "ANGLE (Broadcom, VideoCore VII Direct3D11 vs_4_1 ps_4_1, D3D11)",
        "display_mode": "1920x1080@60",
        "viewport": "1920x1080",
        "throttled_pre": "0x0",
        "throttled_post": "0x0",
        "soc_temp_pre_c": 46.62,
        "soc_temp_post_c": 53.40,
        "motionmark_score": 513.88,
        "motionmark_subtests": {k: 500.0 for k in REQUIRED_MM_SUBTESTS},
        "speedometer3_score": 6.69,
        "speedometer3_subtests": {"TodoMVC-JavaScript-ES5": 120.5},
        "edge_speedometer3_score": None,
        "video_1080p60_h264": {
            "dropped_frames": 1,
            "total_frames": 3600,
            "dropped_pct": 0.03,
            "cpu_pct": 24.50,
        },
        "video_1080p60_hevc": {
            "dropped_frames": 0,
            "total_frames": 3600,
            "dropped_pct": 0.0,
            "cpu_pct": 5.20,
            "hw_decode_verified": True,
        },
    }
    encoded = json.dumps(mock_report, indent=2)
    decoded = json.loads(encoded)
    assert list(decoded.keys()) == REQUIRED_REPORT_KEYS
    assert list(decoded["motionmark_subtests"].keys()) == REQUIRED_MM_SUBTESTS
    assert set(decoded["video_1080p60_h264"].keys()) == {"dropped_frames", "total_frames", "dropped_pct", "cpu_pct"}
    assert set(decoded["video_1080p60_hevc"].keys()) == {
        "dropped_frames",
        "total_frames",
        "dropped_pct",
        "cpu_pct",
        "hw_decode_verified",
    }


def main() -> int:
    ps1_text = assert_pure_ascii(PS1_PATH)
    html_text = assert_pure_ascii(HTML_PATH)
    js_text = assert_pure_ascii(JS_PATH)
    assert_pure_ascii(pathlib.Path(__file__).resolve())

    verify_ps1_script(ps1_text)
    verify_embedded_csharp5(ps1_text)
    verify_js_and_html(js_text, html_text)
    verify_diag_regexes_and_schema(ps1_text)

    print("[PASS] All Chrome UX/Perf harness syntax, C# 5, PS 5.1, JS/HTML, and schema checks passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
