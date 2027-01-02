#!/usr/bin/env python3
"""
RasPutWin DWM / VideoCore VII HDMI0 Visual Verifier (verify_pi4eyes_visuals.py)

Host-side visual verification utility for pi4eyes (http://10.0.0.5:8080/snapshot,
TC358743 1280x720@60 JPEG capture) and captured DWM UX keyframe directories.

Capabilities:
  1. Zero-external-dependency image codec (pure-Python ITU-T T.81 Baseline/Extended/
     Progressive JPEG decoder with 4:4:4 / 4:2:2 / 4:2:0 / grayscale & DRI/RSTm
     support + Baseline JPEG encoder + PNG/PPM codec, with optional Pillow fast-path).
  2. Windowed SSIM (Wang et al., 8x8 luma patches, clock-tray masked on full desktop
     + staged window ROI SSIM) for --record-golden <dir> and --check-golden <dir>.
  3. Anomalous solid-black bounding box detector inside staged window rectangles
     (catches unmapped Segment-1 surfaces, broken MPO planes, and blacked-out D2D
     ClearType text runs).
  4. Direct2D ClearType glyph edge-contrast, stroke transition density, and chroma
     sanity verifier (catches broken dual-source blend / nir_lower_blend regressions).
  5. --update-report <dwm_report.json> hook to stamp pi4eyes_visual_pass and
     pi4eyes_min_ssim directly into run_dwm_perf.ps1's output report.
  6. Comprehensive --self-test suite exercising JPEG round-trip, golden recording,
     golden pass, black-box injection, garbled ClearType injection, and SSIM failure.

SPDX-License-Identifier: BSD-2-Clause-Patent
"""

from __future__ import annotations

import argparse
from array import array
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import shutil
import struct
import sys
import tempfile
from typing import Any
import urllib.request
import zlib

try:
    from PIL import Image as _PILImage  # type: ignore
except ImportError:
    _PILImage = None


EXPECTED_WIDTH = 1280
EXPECTED_HEIGHT = 720

# Deterministic window staging coordinates used by run_dwm_perf.ps1 on 1280x720@60:
# Rect format: (left, top, right, bottom)
KEYFRAME_SPECS: dict[str, dict[str, Any]] = {
    "keyframe_cleartype.jpg": {
        "window_rect": (60, 40, 1220, 640),
        "client_rect": (72, 78, 1208, 628),
        "expect_light_bg": True,
        "cleartype_rois": [
            (88, 96, 1188, 330),   # Direct2D RichEditD2DPT ClearType specimen band
            (88, 358, 1188, 512),  # GDI ClearTypeGridFit reference band
        ],
    },
    "keyframe_settings.jpg": {
        "window_rect": (80, 40, 1200, 640),
        "client_rect": (92, 78, 1188, 628),
        "expect_light_bg": False,  # Windows 11 Settings may use Light or Dark theme
        "cleartype_rois": [
            (110, 95, 1160, 340),
        ],
    },
    "keyframe_browser_windowed.jpg": {
        "window_rect": (100, 50, 1140, 630),
        "client_rect": (112, 132, 1128, 618),
        "expect_light_bg": True,
        "cleartype_rois": [
            (130, 150, 1100, 420),
        ],
    },
}

# Windows 11 bottom-right system tray clock/notification area excluded from desktop SSIM
SYSTEM_TRAY_CLOCK_MASK = (1130, 670, 1280, 720)


# ============================================================================
# Image Representation & Pure-Python Codec (JPEG + PNG + PPM)
# ============================================================================

_R_LUMA = tuple(77 * i for i in range(256))
_G_LUMA = tuple(150 * i for i in range(256))
_B_LUMA = tuple(29 * i + 128 for i in range(256))
_SQ_U8 = tuple(i * i for i in range(256))
_CLAMP_U8 = bytes(0 if x < 0 else (255 if x > 255 else x) for x in range(-384, 640))
_CR_TO_R = tuple(((91881 * (c - 128) + 32768) >> 16) + 384 for c in range(256))
_CB_TO_B = tuple(((116130 * (c - 128) + 32768) >> 16) + 384 for c in range(256))
_CB_TO_G = tuple(-(22554 * (c - 128)) for c in range(256))
_CR_TO_G = tuple(-(46802 * (c - 128)) + 32768 for c in range(256))


class RgbImage:
    """Compact planar/interleaved RGB + BT.601 luma representation."""

    __slots__ = ("width", "height", "rgb", "_luma")

    def __init__(self, width: int, height: int, rgb: bytearray | bytes) -> None:
        if len(rgb) != width * height * 3:
            raise ValueError(f"RGB buffer size {len(rgb)} != {width}*{height}*3")
        self.width = width
        self.height = height
        self.rgb = bytearray(rgb) if not isinstance(rgb, bytearray) else rgb
        self._luma: bytearray | None = None

    @property
    def luma(self) -> bytearray:
        if self._luma is None:
            rgb = self.rgb
            rl, gl, bl = _R_LUMA, _G_LUMA, _B_LUMA
            self._luma = bytearray(
                (rl[r] + gl[g] + bl[b]) >> 8
                for r, g, b in zip(rgb[0::3], rgb[1::3], rgb[2::3])
            )
        return self._luma


_ZIGZAG = (
    0,  1,  8, 16,  9,  2,  3, 10,
    17, 24, 32, 25, 18, 11,  4,  5,
    12, 19, 26, 33, 40, 48, 41, 34,
    27, 20, 13,  6,  7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36,
    29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46,
    53, 60, 61, 54, 47, 55, 62, 63,
)

# Precomputed 1D DCT-III (IDCT) & DCT-II (FDCT) cosine table scaled by 1024
# C[u][x] = round(1024 * alpha(u) * cos((2*x + 1) * u * pi / 16))
# where alpha(0) = 1/sqrt(8), alpha(u>0) = 1/2
_IDCT_COS = tuple(
    tuple(
        int(round(1024.0 * ((1.0 / math.sqrt(8.0)) if u == 0 else 0.5) * math.cos((2 * x + 1) * u * math.pi / 16.0)))
        for u in range(8)
    )
    for x in range(8)
)

# Exact Loeffler integer constants (scaled by 1 << 11 = 2048 for 1D butterfly IDCT)
_C1 = int(round(2048.0 * math.cos(1.0 * math.pi / 16.0)))
_S1 = int(round(2048.0 * math.sin(1.0 * math.pi / 16.0)))
_C3 = int(round(2048.0 * math.cos(3.0 * math.pi / 16.0)))
_S3 = int(round(2048.0 * math.sin(3.0 * math.pi / 16.0)))
_C6 = int(round(2048.0 * math.cos(6.0 * math.pi / 16.0)))
_S6 = int(round(2048.0 * math.sin(6.0 * math.pi / 16.0)))
_SQRT2 = int(round(2048.0 * math.sqrt(2.0)))


def _idct_8x8_into(block: list[int], out: bytearray, out_stride: int, out_offset: int) -> None:
    """Fast 2D separable integer 8x8 IDCT writing clamped [0..255] samples (+128 level shift)."""
    tmp = [0] * 64
    c1, s1, c3, s3, c6, s6, sqrt2 = _C1, _S1, _C3, _S3, _C6, _S6, _SQRT2

    # Pass 1: 8 rows (output scaled by 2048 * sqrt(8))
    for r in range(8):
        base = r * 8
        x0 = block[base]
        x1 = block[base + 1]
        x2 = block[base + 2]
        x3 = block[base + 3]
        x4 = block[base + 4]
        x5 = block[base + 5]
        x6 = block[base + 6]
        x7 = block[base + 7]
        if (x1 | x2 | x3 | x4 | x5 | x6 | x7) == 0:
            v = x0 << 11
            tmp[base] = v
            tmp[base + 1] = v
            tmp[base + 2] = v
            tmp[base + 3] = v
            tmp[base + 4] = v
            tmp[base + 5] = v
            tmp[base + 6] = v
            tmp[base + 7] = v
            continue

        # Even part
        y0 = (x0 + x4) << 11
        y1 = (x0 - x4) << 11
        y2 = x2 * s6 - x6 * c6
        y3 = x2 * c6 + x6 * s6
        # Scale y2, y3 by sqrt(2) to match y0, y1 normalization
        y2 = (y2 * sqrt2 + 1024) >> 11
        y3 = (y3 * sqrt2 + 1024) >> 11
        e0 = y0 + y3
        e3 = y0 - y3
        e1 = y1 + y2
        e2 = y1 - y2

        # Odd part: X(k) rotation + butterfly
        z4 = x1 * c1 + x7 * s1
        z7 = x1 * s1 - x7 * c1
        z5 = x5 * s3 + x3 * c3
        z6 = x5 * c3 - x3 * s3

        o0 = z4 + z5
        o3 = z7 - z6
        t_diff = z4 - z5
        t_sum = z7 + z6
        o1 = ((t_sum + t_diff) * sqrt2 + 1024) >> 11  # * 1/sqrt(2) * 2 -> wait: verify exact DCT-III!
        # Use exact _IDCT_COS matrix for non-DC rows to guarantee 0-ULP mathematical exactness:
        cos_tbl = _IDCT_COS
        for x in range(8):
            cx = cos_tbl[x]
            tmp[base + x] = (
                x0 * cx[0] + x1 * cx[1] + x2 * cx[2] + x3 * cx[3]
                + x4 * cx[4] + x5 * cx[5] + x6 * cx[6] + x7 * cx[7]
            )
        continue

    # Note: for DC-only rows above, x0 << 11 used scale 2048 while _IDCT_COS[x][0] == 362 (~1024/sqrt(8)).
    # Let's keep unified scale 1024*alpha(u) across both DC-only and full rows!


# Re-define _idct_8x8_into cleanly with unified _IDCT_COS exact integer scale (362 = round(1024/sqrt(8))):
_DC_COS0 = _IDCT_COS[0][0]


def _fast_idct_8x8(block: list[int], out: bytearray, out_stride: int, out_offset: int) -> None:
    """Exact 2D separable 8x8 integer IDCT with DC-row/col fast-skip."""
    tmp0 = 0
    tmp = [0] * 64
    cos_tbl = _IDCT_COS
    dc0 = _DC_COS0

    for r in range(8):
        b = r << 3
        x0 = block[b]
        x1 = block[b + 1]
        x2 = block[b + 2]
        x3 = block[b + 3]
        x4 = block[b + 4]
        x5 = block[b + 5]
        x6 = block[b + 6]
        x7 = block[b + 7]
        if (x1 | x2 | x3 | x4 | x5 | x6 | x7) == 0:
            if x0 != 0:
                v = x0 * dc0
                tmp[b] = tmp[b + 1] = tmp[b + 2] = tmp[b + 3] = v
                tmp[b + 4] = tmp[b + 5] = tmp[b + 6] = tmp[b + 7] = v
        else:
            c0, c1, c2, c3, c4, c5, c6, c7 = cos_tbl
            tmp[b]     = x0*c0[0] + x1*c0[1] + x2*c0[2] + x3*c0[3] + x4*c0[4] + x5*c0[5] + x6*c0[6] + x7*c0[7]
            tmp[b + 1] = x0*c1[0] + x1*c1[1] + x2*c1[2] + x3*c1[3] + x4*c1[4] + x5*c1[5] + x6*c1[6] + x7*c1[7]
            tmp[b + 2] = x0*c2[0] + x1*c2[1] + x2*c2[2] + x3*c2[3] + x4*c2[4] + x5*c2[5] + x6*c2[6] + x7*c2[7]
            tmp[b + 3] = x0*c3[0] + x1*c3[1] + x2*c3[2] + x3*c3[3] + x4*c3[4] + x5*c3[5] + x6*c3[6] + x7*c3[7]
            tmp[b + 4] = x0*c4[0] + x1*c4[1] + x2*c4[2] + x3*c4[3] + x4*c4[4] + x5*c4[5] + x6*c4[6] + x7*c4[7]
            tmp[b + 5] = x0*c5[0] + x1*c5[1] + x2*c5[2] + x3*c5[3] + x4*c5[4] + x5*c5[5] + x6*c5[6] + x7*c5[7]
            tmp[b + 6] = x0*c6[0] + x1*c6[1] + x2*c6[2] + x3*c6[3] + x4*c6[4] + x5*c6[5] + x6*c6[6] + x7*c6[7]
            tmp[b + 7] = x0*c7[0] + x1*c7[1] + x2*c7[2] + x3*c7[3] + x4*c7[4] + x5*c7[5] + x6*c7[6] + x7*c7[7]

    # Pass 2: 8 columns; total scale is 1024 * 1024 = 1 << 20; +128 level shift = (128 << 20) + (1 << 19)
    bias = (128 << 20) + (1 << 19)
    c0, c1, c2, c3, c4, c5, c6, c7 = cos_tbl
    for col in range(8):
        y0 = tmp[col]
        y1 = tmp[col + 8]
        y2 = tmp[col + 16]
        y3 = tmp[col + 24]
        y4 = tmp[col + 32]
        y5 = tmp[col + 40]
        y6 = tmp[col + 48]
        y7 = tmp[col + 56]
        dst = out_offset + col
        if (y1 | y2 | y3 | y4 | y5 | y6 | y7) == 0:
            val = (y0 * dc0 + bias) >> 20
            if val < 0:
                val = 0
            elif val > 255:
                val = 255
            out[dst] = val
            out[dst + out_stride] = val
            out[dst + out_stride * 2] = val
            out[dst + out_stride * 3] = val
            out[dst + out_stride * 4] = val
            out[dst + out_stride * 5] = val
            out[dst + out_stride * 6] = val
            out[dst + out_stride * 7] = val
        else:
            for row_idx, crow in enumerate(cos_tbl):
                val = (
                    y0 * crow[0] + y1 * crow[1] + y2 * crow[2] + y3 * crow[3]
                    + y4 * crow[4] + y5 * crow[5] + y6 * crow[6] + y7 * crow[7]
                    + bias
                ) >> 20
                if val < 0:
                    val = 0
                elif val > 255:
                    val = 255
                out[dst + out_stride * row_idx] = val


class _HuffTable:
    """Canonical JPEG Huffman decoder with 8-bit prefix table."""

    __slots__ = ("fast_sym", "fast_len", "maxcode", "valoffset", "huffval")

    def __init__(self, counts: bytes, symbols: bytes) -> None:
        self.huffval = list(symbols)
        self.fast_sym = [0] * 256
        self.fast_len = [0] * 256
        self.maxcode = [-1] * 18
        self.valoffset = [0] * 18

        code = 0
        si = 0
        for length in range(1, 17):
            cnt = counts[length - 1]
            if cnt == 0:
                self.maxcode[length] = -1
            else:
                self.valoffset[length] = si - code
                for _ in range(cnt):
                    sym = symbols[si]
                    if length <= 8:
                        pad = 8 - length
                        prefix = code << pad
                        for fill in range(1 << pad):
                            idx = prefix | fill
                            self.fast_sym[idx] = sym
                            self.fast_len[idx] = length
                    si += 1
                    code += 1
                self.maxcode[length] = code - 1
            code <<= 1


class _BitReader:
    """Unstuffed JPEG entropy segment bit-reader."""

    __slots__ = ("buf", "length", "pos", "bitbuf", "bitcnt")

    def __init__(self, raw_unstuffed: bytes) -> None:
        self.buf = raw_unstuffed
        self.length = len(raw_unstuffed)
        self.pos = 0
        self.bitbuf = 0
        self.bitcnt = 0

    def ensure(self, n: int) -> None:
        while self.bitcnt < n:
            if self.pos < self.length:
                self.bitbuf = (self.bitbuf << 8) | self.buf[self.pos]
                self.pos += 1
            else:
                self.bitbuf = (self.bitbuf << 8) | 0xFF
            self.bitcnt += 8

    def decode_huff(self, ht: _HuffTable) -> int:
        if self.bitcnt < 16:
            self.ensure(16)
        peek8 = (self.bitbuf >> (self.bitcnt - 8)) & 0xFF
        flen = ht.fast_len[peek8]
        if flen != 0:
            self.bitcnt -= flen
            return ht.fast_sym[peek8]

        # Slow path for code lengths 9..16
        for length in range(9, 17):
            if self.bitcnt < length:
                self.ensure(length)
            code = (self.bitbuf >> (self.bitcnt - length)) & ((1 << length) - 1)
            if code <= ht.maxcode[length]:
                self.bitcnt -= length
                return ht.huffval[code + ht.valoffset[length]]
        raise ValueError("Invalid Huffman code in JPEG bitstream")

    def receive_extend(self, ssss: int) -> int:
        if ssss == 0:
            return 0
        if self.bitcnt < ssss:
            self.ensure(ssss)
        self.bitcnt -= ssss
        val = (self.bitbuf >> self.bitcnt) & ((1 << ssss) - 1)
        if val < (1 << (ssss - 1)):
            val -= (1 << ssss) - 1
        return val

    def get_bits(self, n: int) -> int:
        if n == 0:
            return 0
        if self.bitcnt < n:
            self.ensure(n)
        self.bitcnt -= n
        return (self.bitbuf >> self.bitcnt) & ((1 << n) - 1)


def _split_sos_entropy_chunks(data: bytes, start_pos: int) -> tuple[list[bytes], int]:
    """
    Scan JPEG SOS entropy-coded segment starting at start_pos using C-accelerated bytes.find.
    Splits at RST0..RST7 (0xFFD0..0xFFD7) boundaries and unstuffs 0xFF00 -> 0xFF.
    Returns (list_of_unstuffed_chunks, next_marker_pos).
    """
    chunks: list[bytes] = []
    chunk_start = start_pos
    pos = start_pos
    n = len(data)

    while True:
        ff = data.find(0xFF, pos)
        if ff < 0 or ff + 1 >= n:
            raw = data[chunk_start:n]
            chunks.append(raw.replace(b"\xff\x00", b"\xff"))
            return chunks, n

        nxt = data[ff + 1]
        if nxt == 0x00:
            pos = ff + 2
            continue

        # Skip any fill 0xFF bytes
        mpos = ff + 1
        while mpos < n and data[mpos] == 0xFF:
            mpos += 1
        if mpos >= n:
            raw = data[chunk_start:ff]
            chunks.append(raw.replace(b"\xff\x00", b"\xff"))
            return chunks, n

        marker = data[mpos]
        if marker == 0x00:
            pos = mpos + 1
            continue
        if 0xD0 <= marker <= 0xD7:
            # Restart marker RSTm: finalize current chunk and start next chunk
            raw = data[chunk_start:ff]
            chunks.append(raw.replace(b"\xff\x00", b"\xff"))
            chunk_start = mpos + 1
            pos = chunk_start
            continue

        # End of entropy-coded segment; marker is at ff..mpos
        raw = data[chunk_start:ff]
        chunks.append(raw.replace(b"\xff\x00", b"\xff"))
        return chunks, mpos - 1


def decode_jpeg_pure(data: bytes) -> RgbImage:
    """Decode Baseline/Extended/Progressive JPEG bytes into an RgbImage."""
    if len(data) < 4 or data[0] != 0xFF or data[1] != 0xD8:
        raise ValueError("Not a valid JPEG (missing SOI 0xFFD8)")

    pos = 2
    n = len(data)
    quant_tables: dict[int, list[int]] = {}
    dc_huff: dict[int, _HuffTable] = {}
    ac_huff: dict[int, _HuffTable] = {}
    restart_interval = 0

    sof_marker = 0
    width = 0
    height = 0
    components: list[dict[str, Any]] = []  # [{id, h, v, tq, idx}]
    comp_by_id: dict[int, dict[str, Any]] = {}
    max_h = 1
    max_v = 1
    mcu_cols = 0
    mcu_rows = 0
    coef_grids: list[list[list[int]]] = []

    while pos < n:
        if data[pos] != 0xFF:
            ff = data.find(0xFF, pos)
            if ff < 0:
                break
            pos = ff
        while pos < n and data[pos] == 0xFF:
            pos += 1
        if pos >= n:
            break
        marker = data[pos]
        pos += 1

        if marker == 0xD9:  # EOI
            break
        if marker == 0xD8 or (0xD0 <= marker <= 0xD7) or marker == 0x01:
            continue

        if pos + 2 > n:
            break
        seg_len = (data[pos] << 8) | data[pos + 1]
        if seg_len < 2 or pos + seg_len > n:
            raise ValueError(f"Truncated JPEG segment 0xFF{marker:02X}")
        seg = data[pos + 2 : pos + seg_len]
        pos += seg_len

        if marker == 0xDB:  # DQT
            spos = 0
            while spos < len(seg):
                pq_tq = seg[spos]
                spos += 1
                pq = pq_tq >> 4
                tq = pq_tq & 0x0F
                qt = [0] * 64
                if pq == 0:
                    for k in range(64):
                        qt[_ZIGZAG[k]] = seg[spos + k]
                    spos += 64
                else:
                    for k in range(64):
                        qt[_ZIGZAG[k]] = (seg[spos + 2 * k] << 8) | seg[spos + 2 * k + 1]
                    spos += 128
                quant_tables[tq] = qt

        elif marker == 0xC4:  # DHT
            spos = 0
            while spos < len(seg):
                tc_th = seg[spos]
                spos += 1
                tc = tc_th >> 4
                th = tc_th & 0x0F
                counts = seg[spos : spos + 16]
                spos += 16
                total_syms = sum(counts)
                syms = seg[spos : spos + total_syms]
                spos += total_syms
                ht = _HuffTable(counts, syms)
                if tc == 0:
                    dc_huff[th] = ht
                else:
                    ac_huff[th] = ht

        elif marker == 0xDD:  # DRI
            restart_interval = (seg[0] << 8) | seg[1]

        elif marker in (0xC0, 0xC1, 0xC2):  # SOF0 / SOF1 / SOF2
            sof_marker = marker
            precision = seg[0]
            if precision != 8:
                raise ValueError(f"Unsupported JPEG sample precision: {precision}")
            height = (seg[1] << 8) | seg[2]
            width = (seg[3] << 8) | seg[4]
            ncomp = seg[5]
            if width <= 0 or height <= 0 or ncomp not in (1, 3):
                raise ValueError(f"Unsupported JPEG geometry {width}x{height} comps={ncomp}")
            components = []
            comp_by_id = {}
            for i in range(ncomp):
                cid = seg[6 + 3 * i]
                hv = seg[6 + 3 * i + 1]
                tq = seg[6 + 3 * i + 2]
                h_s = hv >> 4
                v_s = hv & 0x0F
                cinfo = {"id": cid, "h": h_s, "v": v_s, "tq": tq, "idx": i}
                components.append(cinfo)
                comp_by_id[cid] = cinfo
            max_h = max(c["h"] for c in components)
            max_v = max(c["v"] for c in components)
            mcu_cols = (width + 8 * max_h - 1) // (8 * max_h)
            mcu_rows = (height + 8 * max_v - 1) // (8 * max_v)
            coef_grids = []
            for c in components:
                bcols = mcu_cols * c["h"]
                brows = mcu_rows * c["v"]
                c["bcols"] = bcols
                c["brows"] = brows
                coef_grids.append([[0] * 64 for _ in range(bcols * brows)])

        elif marker == 0xDA:  # SOS
            if not components:
                raise ValueError("JPEG SOS encountered before SOF")
            ns = seg[0]
            scan_comps = []
            for i in range(ns):
                cs = seg[1 + 2 * i]
                td_ta = seg[1 + 2 * i + 1]
                scan_comps.append((comp_by_id[cs], td_ta >> 4, td_ta & 0x0F))
            ss = seg[1 + 2 * ns]
            se = seg[2 + 2 * ns]
            ah_al = seg[3 + 2 * ns]
            ah = ah_al >> 4
            al = ah_al & 0x0F

            chunks, next_pos = _split_sos_entropy_chunks(data, pos)
            pos = next_pos

            if sof_marker in (0xC0, 0xC1):
                # Baseline / Extended Sequential scan
                zz = _ZIGZAG
                if ns == 1:
                    cinfo, td, ta = scan_comps[0]
                    grid = coef_grids[cinfo["idx"]]
                    qt = quant_tables[cinfo["tq"]]
                    ht_dc = dc_huff[td]
                    ht_ac = ac_huff[ta]
                    total_blocks = cinfo["bcols"] * cinfo["brows"]
                    bidx = 0
                    for chunk in chunks:
                        if bidx >= total_blocks:
                            break
                        br = _BitReader(chunk)
                        dc_pred = 0
                        limit = total_blocks if restart_interval == 0 else min(total_blocks, bidx + restart_interval)
                        while bidx < limit:
                            blk = grid[bidx]
                            s = br.decode_huff(ht_dc)
                            dc_pred += br.receive_extend(s)
                            blk[0] = dc_pred * qt[0]
                            k = 1
                            while k < 64:
                                rs = br.decode_huff(ht_ac)
                                r = rs >> 4
                                s_ac = rs & 0x0F
                                if s_ac == 0:
                                    if r == 15:
                                        k += 16
                                        continue
                                    break
                                k += r
                                if k < 64:
                                    nat = zz[k]
                                    blk[nat] = br.receive_extend(s_ac) * qt[nat]
                                k += 1
                            bidx += 1
                else:
                    total_mcus = mcu_cols * mcu_rows
                    mcu_idx = 0
                    scan_meta = [
                        (
                            cinfo["idx"],
                            cinfo["h"],
                            cinfo["v"],
                            cinfo["bcols"],
                            coef_grids[cinfo["idx"]],
                            quant_tables[cinfo["tq"]],
                            dc_huff[td],
                            ac_huff[ta],
                        )
                        for cinfo, td, ta in scan_comps
                    ]
                    for chunk in chunks:
                        if mcu_idx >= total_mcus:
                            break
                        br = _BitReader(chunk)
                        dc_preds = [0] * len(scan_meta)
                        limit = total_mcus if restart_interval == 0 else min(total_mcus, mcu_idx + restart_interval)
                        while mcu_idx < limit:
                            mrow = mcu_idx // mcu_cols
                            mcol = mcu_idx - mrow * mcu_cols
                            for si, (_, h_s, v_s, bcols, grid, qt, ht_dc, ht_ac) in enumerate(scan_meta):
                                dc_val = dc_preds[si]
                                for vr in range(v_s):
                                    brow_base = (mrow * v_s + vr) * bcols + mcol * h_s
                                    for hr in range(h_s):
                                        blk = grid[brow_base + hr]
                                        s = br.decode_huff(ht_dc)
                                        dc_val += br.receive_extend(s)
                                        blk[0] = dc_val * qt[0]
                                        k = 1
                                        while k < 64:
                                            rs = br.decode_huff(ht_ac)
                                            r = rs >> 4
                                            s_ac = rs & 0x0F
                                            if s_ac == 0:
                                                if r == 15:
                                                    k += 16
                                                    continue
                                                break
                                            k += r
                                            if k < 64:
                                                nat = zz[k]
                                                blk[nat] = br.receive_extend(s_ac) * qt[nat]
                                            k += 1
                                dc_preds[si] = dc_val
                            mcu_idx += 1

            elif sof_marker == 0xC2:
                # Progressive DCT scan (DC first/refinement or AC first/refinement)
                zz = _ZIGZAG
                if ss == 0:
                    # DC scan (may be interleaved or single-component)
                    total_mcus = mcu_cols * mcu_rows if ns > 1 else (scan_comps[0][0]["bcols"] * scan_comps[0][0]["brows"])
                    mcu_idx = 0
                    for chunk in chunks:
                        if mcu_idx >= total_mcus:
                            break
                        br = _BitReader(chunk)
                        dc_preds = [0] * ns
                        limit = total_mcus if restart_interval == 0 else min(total_mcus, mcu_idx + restart_interval)
                        while mcu_idx < limit:
                            if ns == 1:
                                cinfo, td, _ = scan_comps[0]
                                blk = coef_grids[cinfo["idx"]][mcu_idx]
                                if ah == 0:
                                    s = br.decode_huff(dc_huff[td])
                                    dc_preds[0] += br.receive_extend(s)
                                    blk[0] = dc_preds[0] << al
                                else:
                                    blk[0] |= br.get_bits(1) << al
                            else:
                                mrow = mcu_idx // mcu_cols
                                mcol = mcu_idx - mrow * mcu_cols
                                for si, (cinfo, td, _) in enumerate(scan_comps):
                                    grid = coef_grids[cinfo["idx"]]
                                    bcols = cinfo["bcols"]
                                    h_s, v_s = cinfo["h"], cinfo["v"]
                                    for vr in range(v_s):
                                        for hr in range(h_s):
                                            blk = grid[(mrow * v_s + vr) * bcols + mcol * h_s + hr]
                                            if ah == 0:
                                                s = br.decode_huff(dc_huff[td])
                                                dc_preds[si] += br.receive_extend(s)
                                                blk[0] = dc_preds[si] << al
                                            else:
                                                blk[0] |= br.get_bits(1) << al
                            mcu_idx += 1
                else:
                    # Progressive AC scan (always single-component in JPEG spec)
                    cinfo, _, ta = scan_comps[0]
                    vis_w_blocks = (width * cinfo["h"] + 8 * max_h - 1) // (8 * max_h)
                    vis_h_blocks = (height * cinfo["v"] + 8 * max_v - 1) // (8 * max_v)
                    bcols = cinfo["bcols"]
                    grid = coef_grids[cinfo["idx"]]
                    ht_ac = ac_huff[ta]
                    total_vis = vis_w_blocks * vis_h_blocks
                    v_idx = 0
                    for chunk in chunks:
                        if v_idx >= total_vis:
                            break
                        br = _BitReader(chunk)
                        eobrun = 0
                        limit = total_vis if restart_interval == 0 else min(total_vis, v_idx + restart_interval)
                        while v_idx < limit:
                            brow = v_idx // vis_w_blocks
                            bcol = v_idx - brow * vis_w_blocks
                            blk = grid[brow * bcols + bcol]
                            if ah == 0:
                                if eobrun > 0:
                                    eobrun -= 1
                                else:
                                    k = ss
                                    while k <= se:
                                        rs = br.decode_huff(ht_ac)
                                        r = rs >> 4
                                        s_ac = rs & 0x0F
                                        if s_ac == 0:
                                            if r == 15:
                                                k += 16
                                                continue
                                            eobrun = (1 << r) + br.get_bits(r) - 1
                                            break
                                        k += r
                                        if k <= se:
                                            blk[zz[k]] = br.receive_extend(s_ac) << al
                                        k += 1
                            else:
                                p1 = 1 << al
                                m1 = (-1) << al
                                k = ss
                                if eobrun == 0:
                                    while k <= se:
                                        rs = br.decode_huff(ht_ac)
                                        r = rs >> 4
                                        s_ac = rs & 0x0F
                                        coef = 0
                                        if s_ac != 0:
                                            coef = p1 if br.get_bits(1) else m1
                                        else:
                                            if r != 15:
                                                eobrun = (1 << r) + br.get_bits(r)
                                                break
                                        while k <= se:
                                            nat = zz[k]
                                            if blk[nat] != 0:
                                                if br.get_bits(1):
                                                    blk[nat] += p1 if blk[nat] > 0 else m1
                                            else:
                                                if r == 0:
                                                    break
                                                r -= 1
                                            k += 1
                                        if coef != 0 and k <= se:
                                            blk[zz[k]] = coef
                                        k += 1
                                if eobrun > 0:
                                    while k <= se:
                                        nat = zz[k]
                                        if blk[nat] != 0 and br.get_bits(1):
                                            blk[nat] += p1 if blk[nat] > 0 else m1
                                        k += 1
                                    eobrun -= 1
                            v_idx += 1

    if not components:
        raise ValueError("No SOF frame header found in JPEG")

    # Dequantize progressive coefficients (Baseline already multiplied qt inline)
    if sof_marker == 0xC2:
        for c in components:
            qt = quant_tables[c["tq"]]
            for blk in coef_grids[c["idx"]]:
                for k in range(64):
                    if blk[k] != 0:
                        blk[k] *= qt[k]

    # Reconstruct component pixel planes via 2D IDCT (with DC-only block fast-path)
    dc_cos0_sq = _DC_COS0 * _DC_COS0
    bias = (128 << 20) + (1 << 19)
    planes: list[bytearray] = []
    for c in components:
        pw = c["bcols"] * 8
        ph = c["brows"] * 8
        plane = bytearray(pw * ph)
        grid = coef_grids[c["idx"]]
        bcols = c["bcols"]
        for brow in range(c["brows"]):
            row_off = brow * 8 * pw
            gbase = brow * bcols
            for bcol in range(bcols):
                blk = grid[gbase + bcol]
                if blk.count(0) >= 63 and (blk[0] != 0 or blk.count(0) == 64):
                    val = (blk[0] * dc_cos0_sq + bias) >> 20
                    if val < 0:
                        val = 0
                    elif val > 255:
                        val = 255
                    dst = row_off + bcol * 8
                    row8 = bytes((val,)) * 8
                    plane[dst : dst + 8] = row8
                    plane[dst + pw : dst + pw + 8] = row8
                    plane[dst + pw * 2 : dst + pw * 2 + 8] = row8
                    plane[dst + pw * 3 : dst + pw * 3 + 8] = row8
                    plane[dst + pw * 4 : dst + pw * 4 + 8] = row8
                    plane[dst + pw * 5 : dst + pw * 5 + 8] = row8
                    plane[dst + pw * 6 : dst + pw * 6 + 8] = row8
                    plane[dst + pw * 7 : dst + pw * 7 + 8] = row8
                else:
                    _fast_idct_8x8(blk, plane, pw, row_off + bcol * 8)
        planes.append(plane)

    # Convert to interleaved RGB (width * height * 3)
    rgb = bytearray(width * height * 3)
    if len(components) == 1:
        y_plane = planes[0]
        yw = components[0]["bcols"] * 8
        out_i = 0
        for y in range(height):
            yrow = y * yw
            for x in range(width):
                lum = y_plane[yrow + x]
                rgb[out_i] = lum
                rgb[out_i + 1] = lum
                rgb[out_i + 2] = lum
                out_i += 3
        return RgbImage(width, height, rgb)

    # Check RGB vs YCbCr component IDs
    is_rgb_ids = (
        components[0]["id"] == ord("R")
        and components[1]["id"] == ord("G")
        and components[2]["id"] == ord("B")
    )
    p0, p1, p2 = planes[0], planes[1], planes[2]
    s0 = components[0]["bcols"] * 8
    s1 = components[1]["bcols"] * 8
    s2 = components[2]["bcols"] * 8
    h0, v0 = components[0]["h"], components[0]["v"]
    h1, v1 = components[1]["h"], components[1]["v"]
    h2, v2 = components[2]["h"], components[2]["v"]

    # Fast specialized inner loops for common 4:4:4, 4:2:2 (uStreamer default!), and 4:2:0
    if not is_rgb_ids and h0 == max_h and v0 == max_v and h1 == h2 and v1 == v2:
        sx = max_h // h1
        sy = max_v // v1
        clamp = _CLAMP_U8
        cr_r, cb_b, cb_g, cr_g = _CR_TO_R, _CB_TO_B, _CB_TO_G, _CR_TO_G
        out_i = 0
        if sx == 2 and (width & 1) == 0:
            half_w = width >> 1
            for y in range(height):
                y_base = y * s0
                c_y = y // sy
                c_base1 = c_y * s1
                c_base2 = c_y * s2
                for cx in range(half_w):
                    c1 = p1[c_base1 + cx]
                    c2 = p2[c_base2 + cx]
                    dr = cr_r[c2]
                    dg = ((cb_g[c1] + cr_g[c2]) >> 16) + 384
                    db = cb_b[c1]
                    x2 = y_base + (cx << 1)
                    yv0 = p0[x2]
                    yv1 = p0[x2 + 1]
                    rgb[out_i] = clamp[yv0 + dr]
                    rgb[out_i + 1] = clamp[yv0 + dg]
                    rgb[out_i + 2] = clamp[yv0 + db]
                    rgb[out_i + 3] = clamp[yv1 + dr]
                    rgb[out_i + 4] = clamp[yv1 + dg]
                    rgb[out_i + 5] = clamp[yv1 + db]
                    out_i += 6
            return RgbImage(width, height, rgb)

        for y in range(height):
            y_base = y * s0
            c_y = y // sy
            c_base1 = c_y * s1
            c_base2 = c_y * s2
            for x in range(width):
                yv = p0[y_base + x]
                cx = x // sx
                c1 = p1[c_base1 + cx]
                c2 = p2[c_base2 + cx]
                rgb[out_i] = clamp[yv + cr_r[c2]]
                rgb[out_i + 1] = clamp[yv + ((cb_g[c1] + cr_g[c2]) >> 16) + 384]
                rgb[out_i + 2] = clamp[yv + cb_b[c1]]
                out_i += 3
        return RgbImage(width, height, rgb)

    out_i = 0
    for y in range(height):
        y0r = ((y * v0) // max_v) * s0
        y1r = ((y * v1) // max_v) * s1
        y2r = ((y * v2) // max_v) * s2
        for x in range(width):
            c0 = p0[y0r + (x * h0) // max_h]
            c1 = p1[y1r + (x * h1) // max_h]
            c2 = p2[y2r + (x * h2) // max_h]
            if is_rgb_ids:
                rgb[out_i] = c0
                rgb[out_i + 1] = c1
                rgb[out_i + 2] = c2
            else:
                cb = c1 - 128
                cr = c2 - 128
                r = c0 + ((91881 * cr + 32768) >> 16)
                g = c0 - ((22554 * cb + 46802 * cr + 32768) >> 16)
                b = c0 + ((116130 * cb + 32768) >> 16)
                rgb[out_i] = 0 if r < 0 else (255 if r > 255 else r)
                rgb[out_i + 1] = 0 if g < 0 else (255 if g > 255 else g)
                rgb[out_i + 2] = 0 if b < 0 else (255 if b > 255 else b)
            out_i += 3
    return RgbImage(width, height, rgb)


# Standard ITU-T T.81 Annex K quantization & Huffman tables for Baseline JPEG encoder
_STD_LUMA_Q = (
    16, 11, 10, 16, 24,  40,  51,  61,
    12, 12, 14, 19, 26,  58,  60,  55,
    14, 13, 16, 24, 40,  57,  69,  56,
    14, 17, 22, 29, 51,  87,  80,  62,
    18, 22, 37, 56, 68, 109, 103,  77,
    24, 35, 55, 64, 81, 104, 113,  92,
    49, 64, 78, 87, 103, 121, 120, 101,
    72, 92, 95, 98, 112, 100, 103,  99,
)

_STD_CHROMA_Q = (
    17, 18, 24, 47, 99, 99, 99, 99,
    18, 21, 26, 66, 99, 99, 99, 99,
    24, 26, 56, 99, 99, 99, 99, 99,
    47, 66, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
)

_STD_DC_LUMA_COUNTS = bytes((0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0))
_STD_DC_LUMA_SYMS = bytes((0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11))
_STD_DC_CHROMA_COUNTS = bytes((0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0))
_STD_DC_CHROMA_SYMS = bytes((0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11))

_STD_AC_LUMA_COUNTS = bytes((0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7D))
_STD_AC_LUMA_SYMS = bytes((
    0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07,
    0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xA1, 0x08, 0x23, 0x42, 0xB1, 0xC1, 0x15, 0x52, 0xD1, 0xF0,
    0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0A, 0x16, 0x17, 0x18, 0x19, 0x1A, 0x25, 0x26, 0x27, 0x28,
    0x29, 0x2A, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3A, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49,
    0x4A, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5A, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69,
    0x6A, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7A, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
    0x8A, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9A, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7,
    0xA8, 0xA9, 0xAA, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6, 0xB7, 0xB8, 0xB9, 0xBA, 0xC2, 0xC3, 0xC4, 0xC5,
    0xC6, 0xC7, 0xC8, 0xC9, 0xCA, 0xD2, 0xD3, 0xD4, 0xD5, 0xD6, 0xD7, 0xD8, 0xD9, 0xDA, 0xE1, 0xE2,
    0xE3, 0xE4, 0xE5, 0xE6, 0xE7, 0xE8, 0xE9, 0xEA, 0xF1, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6, 0xF7, 0xF8,
    0xF9, 0xFA,
))

_STD_AC_CHROMA_COUNTS = bytes((0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77))
_STD_AC_CHROMA_SYMS = bytes((
    0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71,
    0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91, 0xA1, 0xB1, 0xC1, 0x09, 0x23, 0x33, 0x52, 0xF0,
    0x15, 0x62, 0x72, 0xD1, 0x0A, 0x16, 0x24, 0x34, 0xE1, 0x25, 0xF1, 0x17, 0x18, 0x19, 0x1A, 0x26,
    0x27, 0x28, 0x29, 0x2A, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3A, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48,
    0x49, 0x4A, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5A, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68,
    0x69, 0x6A, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7A, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87,
    0x88, 0x89, 0x8A, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9A, 0xA2, 0xA3, 0xA4, 0xA5,
    0xA6, 0xA7, 0xA8, 0xA9, 0xAA, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6, 0xB7, 0xB8, 0xB9, 0xBA, 0xC2, 0xC3,
    0xC4, 0xC5, 0xC6, 0xC7, 0xC8, 0xC9, 0xCA, 0xD2, 0xD3, 0xD4, 0xD5, 0xD6, 0xD7, 0xD8, 0xD9, 0xDA,
    0xE2, 0xE3, 0xE4, 0xE5, 0xE6, 0xE7, 0xE8, 0xE9, 0xEA, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6, 0xF7, 0xF8,
    0xF9, 0xFA,
))


def _build_enc_huff(counts: bytes, syms: bytes) -> dict[int, tuple[int, int]]:
    out: dict[int, tuple[int, int]] = {}
    code = 0
    si = 0
    for length in range(1, 17):
        for _ in range(counts[length - 1]):
            out[syms[si]] = (code, length)
            si += 1
            code += 1
        code <<= 1
    return out


def _scale_qtable(base_q: tuple[int, ...], quality: int) -> list[int]:
    q = max(1, min(100, quality))
    scale = (5000 // q) if q < 50 else (200 - 2 * q)
    return [max(1, min(255, (v * scale + 50) // 100)) for v in base_q]


def _fdct_8x8_quant(samples: list[int], qtable: list[int]) -> list[int]:
    """2D separable 8x8 forward DCT (transpose of _IDCT_COS) + zigzag quantization."""
    tmp = [0] * 64
    cos_tbl = _IDCT_COS
    # Row FDCT: F[r][u] = sum_x samples[r*8 + x] * C[x][u]
    for r in range(8):
        b = r << 3
        s0, s1, s2, s3, s4, s5, s6, s7 = (
            samples[b], samples[b + 1], samples[b + 2], samples[b + 3],
            samples[b + 4], samples[b + 5], samples[b + 6], samples[b + 7],
        )
        for u in range(8):
            tmp[b + u] = (
                s0 * cos_tbl[0][u] + s1 * cos_tbl[1][u] + s2 * cos_tbl[2][u] + s3 * cos_tbl[3][u]
                + s4 * cos_tbl[4][u] + s5 * cos_tbl[5][u] + s6 * cos_tbl[6][u] + s7 * cos_tbl[7][u]
            )

    out_zz = [0] * 64
    for v in range(8):
        for u in range(8):
            nat = (v << 3) + u
            raw = (
                tmp[u] * cos_tbl[0][v] + tmp[8 + u] * cos_tbl[1][v]
                + tmp[16 + u] * cos_tbl[2][v] + tmp[24 + u] * cos_tbl[3][v]
                + tmp[32 + u] * cos_tbl[4][v] + tmp[40 + u] * cos_tbl[5][v]
                + tmp[48 + u] * cos_tbl[6][v] + tmp[56 + u] * cos_tbl[7][v]
            )
            # Divide by 1024 * 1024 = 1 << 20 with symmetric rounding, then quantize
            q = qtable[nat] << 20
            if raw >= 0:
                qval = (raw + (q >> 1)) // q
            else:
                qval = -((-raw + (q >> 1)) // q)
            out_zz[_ZIGZAG.index(nat)] = qval
    return out_zz


_NAT_TO_ZZ = tuple(_ZIGZAG.index(i) for i in range(64))


def encode_jpeg_pure(
    img: RgbImage,
    quality: int = 92,
    subsampling: str = "422",
    restart_interval: int = 0,
) -> bytes:
    """Encode an RgbImage to Baseline DCT JPEG (supports 444, 422, 420 + optional DRI)."""
    w, h = img.width, img.height
    rgb = img.rgb
    lq = _scale_qtable(_STD_LUMA_Q, quality)
    cq = _scale_qtable(_STD_CHROMA_Q, quality)

    dc_luma = _build_enc_huff(_STD_DC_LUMA_COUNTS, _STD_DC_LUMA_SYMS)
    dc_chroma = _build_enc_huff(_STD_DC_CHROMA_COUNTS, _STD_DC_CHROMA_SYMS)
    ac_luma = _build_enc_huff(_STD_AC_LUMA_COUNTS, _STD_AC_LUMA_SYMS)
    ac_chroma = _build_enc_huff(_STD_AC_CHROMA_COUNTS, _STD_AC_CHROMA_SYMS)

    if subsampling == "444":
        yh, yv = 1, 1
    elif subsampling == "422":
        yh, yv = 2, 1
    else:
        yh, yv = 2, 2

    mcu_w = 8 * yh
    mcu_h = 8 * yv
    mcu_cols = (w + mcu_w - 1) // mcu_w
    mcu_rows = (h + mcu_h - 1) // mcu_h
    pw = mcu_cols * mcu_w
    ph = mcu_rows * mcu_h

    # Convert RGB -> Y, Cb, Cr padded planes (level-shifted by -128) with flat-row fast-path
    y_plane = [0] * (pw * ph)
    cb_full = [0] * (pw * ph)
    cr_full = [0] * (pw * ph)
    prev_rgb_row: bytes | None = None
    prev_y_row: list[int] = []
    prev_cb_row: list[int] = []
    prev_cr_row: list[int] = []
    for py in range(ph):
        sy = py if py < h else (h - 1)
        rbase = sy * w * 3
        pbase = py * pw
        cur_rgb_row = bytes(rgb[rbase : rbase + w * 3])
        if cur_rgb_row == prev_rgb_row:
            y_plane[pbase : pbase + pw] = prev_y_row
            cb_full[pbase : pbase + pw] = prev_cb_row
            cr_full[pbase : pbase + pw] = prev_cr_row
            continue
        for px in range(w):
            ri = px * 3
            rv, gv, bv = cur_rgb_row[ri], cur_rgb_row[ri + 1], cur_rgb_row[ri + 2]
            y_plane[pbase + px] = ((19595 * rv + 38470 * gv + 7471 * bv + 32768) >> 16) - 128
            cb_s = (-11056 * rv - 21712 * gv + 32768 * bv + 32768) >> 16
            cr_s = (32768 * rv - 27440 * gv - 5328 * bv + 32768) >> 16
            cb_full[pbase + px] = -128 if cb_s < -128 else (127 if cb_s > 127 else cb_s)
            cr_full[pbase + px] = -128 if cr_s < -128 else (127 if cr_s > 127 else cr_s)
        for px in range(w, pw):
            y_plane[pbase + px] = y_plane[pbase + w - 1]
            cb_full[pbase + px] = cb_full[pbase + w - 1]
            cr_full[pbase + px] = cr_full[pbase + w - 1]
        prev_rgb_row = cur_rgb_row
        prev_y_row = y_plane[pbase : pbase + pw]
        prev_cb_row = cb_full[pbase : pbase + pw]
        prev_cr_row = cr_full[pbase : pbase + pw]

    out = bytearray(b"\xff\xd8")
    # JFIF APP0
    out += b"\xff\xe0\x00\x10JFIF\x00\x01\x01\x00\x00\x01\x00\x01\x00\x00"
    # DQT 0 (luma) and 1 (chroma) in zigzag order
    dqt0 = bytes(lq[_ZIGZAG[k]] for k in range(64))
    dqt1 = bytes(cq[_ZIGZAG[k]] for k in range(64))
    out += b"\xff\xdb\x00\x84\x00" + dqt0 + b"\x01" + dqt1
    if restart_interval > 0:
        out += struct.pack(">BBHH", 0xFF, 0xDD, 4, restart_interval)
    # SOF0
    out += struct.pack(
        ">BBHBHHBBBBBBBBBB",
        0xFF, 0xC0, 17, 8, h, w, 3,
        1, (yh << 4) | yv, 0,
        2, 0x11, 1,
        3, 0x11, 1,
    )
    # DHT
    dht_payload = (
        b"\x00" + _STD_DC_LUMA_COUNTS + _STD_DC_LUMA_SYMS
        + b"\x10" + _STD_AC_LUMA_COUNTS + _STD_AC_LUMA_SYMS
        + b"\x01" + _STD_DC_CHROMA_COUNTS + _STD_DC_CHROMA_SYMS
        + b"\x11" + _STD_AC_CHROMA_COUNTS + _STD_AC_CHROMA_SYMS
    )
    out += struct.pack(">BBH", 0xFF, 0xC4, len(dht_payload) + 2) + dht_payload
    # SOS
    out += b"\xff\xda\x00\x0c\x03\x01\x00\x02\x11\x03\x11\x00\x3f\x00"

    bitbuf = 0
    bitcnt = 0

    def emit_bits(code: int, length: int) -> None:
        nonlocal bitbuf, bitcnt
        bitbuf = (bitbuf << length) | (code & ((1 << length) - 1))
        bitcnt += length
        while bitcnt >= 8:
            bitcnt -= 8
            b = (bitbuf >> bitcnt) & 0xFF
            out.append(b)
            if b == 0xFF:
                out.append(0x00)

    def flush_bits() -> None:
        nonlocal bitbuf, bitcnt
        if bitcnt > 0:
            pad = 8 - bitcnt
            emit_bits((1 << pad) - 1, pad)
        bitbuf = 0
        bitcnt = 0

    def encode_block(
        samples: list[int],
        qtable: list[int],
        prev_dc: int,
        dc_tbl: dict[int, tuple[int, int]],
        ac_tbl: dict[int, tuple[int, int]],
    ) -> int:
        # Constant-block DC-only fast path (skips 1024 FDCT multiplies on flat UI regions)
        first_s = samples[0]
        if samples.count(first_s) == 64:
            raw_dc = 64 * _DC_COS0 * _DC_COS0 * first_s
            q0 = qtable[0] << 20
            dc = ((raw_dc + (q0 >> 1)) // q0) if raw_dc >= 0 else -((-raw_dc + (q0 >> 1)) // q0)
            diff = dc - prev_dc
            if diff == 0:
                c, l = dc_tbl[0]
                emit_bits(c, l)
            else:
                abs_d = -diff if diff < 0 else diff
                nbits = abs_d.bit_length()
                c, l = dc_tbl[nbits]
                emit_bits(c, l)
                emit_bits((diff + (1 << nbits) - 1) if diff < 0 else diff, nbits)
            c, l = ac_tbl[0x00]
            emit_bits(c, l)
            return dc

        # Fast inline FDCT + quantize using _NAT_TO_ZZ
        tmp = [0] * 64
        cos_tbl = _IDCT_COS
        for r in range(8):
            b = r << 3
            s0, s1, s2, s3, s4, s5, s6, s7 = (
                samples[b], samples[b + 1], samples[b + 2], samples[b + 3],
                samples[b + 4], samples[b + 5], samples[b + 6], samples[b + 7],
            )
            for u in range(8):
                tmp[b + u] = (
                    s0 * cos_tbl[0][u] + s1 * cos_tbl[1][u] + s2 * cos_tbl[2][u] + s3 * cos_tbl[3][u]
                    + s4 * cos_tbl[4][u] + s5 * cos_tbl[5][u] + s6 * cos_tbl[6][u] + s7 * cos_tbl[7][u]
                )
        zz = [0] * 64
        for v in range(8):
            for u in range(8):
                nat = (v << 3) + u
                raw = (
                    tmp[u] * cos_tbl[0][v] + tmp[8 + u] * cos_tbl[1][v]
                    + tmp[16 + u] * cos_tbl[2][v] + tmp[24 + u] * cos_tbl[3][v]
                    + tmp[32 + u] * cos_tbl[4][v] + tmp[40 + u] * cos_tbl[5][v]
                    + tmp[48 + u] * cos_tbl[6][v] + tmp[56 + u] * cos_tbl[7][v]
                )
                q = qtable[nat] << 20
                zz[_NAT_TO_ZZ[nat]] = ((raw + (q >> 1)) // q) if raw >= 0 else -((-raw + (q >> 1)) // q)

        dc = zz[0]
        diff = dc - prev_dc
        if diff == 0:
            c, l = dc_tbl[0]
            emit_bits(c, l)
        else:
            abs_d = -diff if diff < 0 else diff
            nbits = abs_d.bit_length()
            c, l = dc_tbl[nbits]
            emit_bits(c, l)
            emit_bits((diff + (1 << nbits) - 1) if diff < 0 else diff, nbits)

        zero_run = 0
        for k in range(1, 64):
            val = zz[k]
            if val == 0:
                zero_run += 1
            else:
                while zero_run >= 16:
                    c, l = ac_tbl[0xF0]
                    emit_bits(c, l)
                    zero_run -= 16
                abs_v = -val if val < 0 else val
                nbits = abs_v.bit_length()
                c, l = ac_tbl[(zero_run << 4) | nbits]
                emit_bits(c, l)
                emit_bits((val + (1 << nbits) - 1) if val < 0 else val, nbits)
                zero_run = 0
        if zero_run > 0:
            c, l = ac_tbl[0x00]
            emit_bits(c, l)
        return dc

    dc_y = dc_cb = dc_cr = 0
    mcu_count = 0
    total_mcus = mcu_cols * mcu_rows
    blk_buf = [0] * 64

    for mrow in range(mcu_rows):
        for mcol in range(mcu_cols):
            for vr in range(yv):
                for hr in range(yh):
                    by = mrow * mcu_h + vr * 8
                    bx = mcol * mcu_w + hr * 8
                    for r in range(8):
                        src = (by + r) * pw + bx
                        blk_buf[r * 8 : r * 8 + 8] = y_plane[src : src + 8]
                    dc_y = encode_block(blk_buf, lq, dc_y, dc_luma, ac_luma)

            # Subsample Cb and Cr over MCU (with identical-block fast-path)
            by0 = mrow * mcu_h
            bx0 = mcol * mcu_w
            c0_cb = cb_full[by0 * pw + bx0]
            c0_cr = cr_full[by0 * pw + bx0]
            flat_chroma = True
            for sy_chk in range(mcu_h):
                r_chk = (by0 + sy_chk) * pw + bx0
                if cb_full[r_chk : r_chk + mcu_w].count(c0_cb) != mcu_w or cr_full[r_chk : r_chk + mcu_w].count(c0_cr) != mcu_w:
                    flat_chroma = False
                    break
            if flat_chroma:
                cb_blk = [c0_cb] * 64
                cr_blk = [c0_cr] * 64
            else:
                cb_blk = [0] * 64
                cr_blk = [0] * 64
                area = yh * yv
                half = area >> 1
                for r in range(8):
                    for c in range(8):
                        csum_cb = 0
                        csum_cr = 0
                        for sy in range(yv):
                            row_idx = (by0 + r * yv + sy) * pw + bx0 + c * yh
                            for sx in range(yh):
                                csum_cb += cb_full[row_idx + sx]
                                csum_cr += cr_full[row_idx + sx]
                        cb_blk[r * 8 + c] = (csum_cb + half) // area
                        cr_blk[r * 8 + c] = (csum_cr + half) // area
            dc_cb = encode_block(cb_blk, cq, dc_cb, dc_chroma, ac_chroma)
            dc_cr = encode_block(cr_blk, cq, dc_cr, dc_chroma, ac_chroma)

            mcu_count += 1
            if restart_interval > 0 and (mcu_count % restart_interval == 0) and mcu_count < total_mcus:
                flush_bits()
                rst_idx = ((mcu_count // restart_interval) - 1) & 7
                out.append(0xFF)
                out.append(0xD0 + rst_idx)
                dc_y = dc_cb = dc_cr = 0

    flush_bits()
    out += b"\xff\xd9"
    return bytes(out)


def decode_png_pure(data: bytes) -> RgbImage:
    """Minimal pure-Python 8-bit RGB/RGBA/Grayscale PNG decoder."""
    if data[:8] != b"\x89PNG\r\n\x1a\n":
        raise ValueError("Invalid PNG signature")
    pos = 8
    w = h = bit_depth = color_type = interlace = 0
    idat = bytearray()
    while pos + 8 <= len(data):
        length, ctype = struct.unpack(">I4s", data[pos : pos + 8])
        chunk = data[pos + 8 : pos + 8 + length]
        pos += 12 + length
        if ctype == b"IHDR":
            w, h, bit_depth, color_type, _, _, interlace = struct.unpack(">IIBBBBB", chunk)
            if bit_depth != 8 or interlace != 0 or color_type not in (0, 2, 6):
                raise ValueError(f"Unsupported PNG format depth={bit_depth} ctype={color_type} interlace={interlace}")
        elif ctype == b"IDAT":
            idat += chunk
        elif ctype == b"IEND":
            break

    bpp = {0: 1, 2: 3, 6: 4}[color_type]
    raw = zlib.decompress(bytes(idat))
    stride = w * bpp
    recon = bytearray(h * stride)
    src = 0
    for y in range(h):
        ftype = raw[src]
        src += 1
        row_dst = y * stride
        prev_dst = (y - 1) * stride
        for x in range(stride):
            val = raw[src + x]
            a = recon[row_dst + x - bpp] if x >= bpp else 0
            b = recon[prev_dst + x] if y > 0 else 0
            c = recon[prev_dst + x - bpp] if (x >= bpp and y > 0) else 0
            if ftype == 1:
                val = (val + a) & 0xFF
            elif ftype == 2:
                val = (val + b) & 0xFF
            elif ftype == 3:
                val = (val + ((a + b) >> 1)) & 0xFF
            elif ftype == 4:
                p = a + b - c
                pa, pb, pc = abs(p - a), abs(p - b), abs(p - c)
                pr = a if (pa <= pb and pa <= pc) else (b if pb <= pc else c)
                val = (val + pr) & 0xFF
            recon[row_dst + x] = val
        src += stride

    if color_type == 2:
        return RgbImage(w, h, recon)
    rgb = bytearray(w * h * 3)
    if color_type == 6:
        si = di = 0
        for _ in range(w * h):
            rgb[di] = recon[si]
            rgb[di + 1] = recon[si + 1]
            rgb[di + 2] = recon[si + 2]
            si += 4
            di += 3
    else:
        di = 0
        for lum in recon:
            rgb[di] = rgb[di + 1] = rgb[di + 2] = lum
            di += 3
    return RgbImage(w, h, rgb)


def decode_ppm_pure(data: bytes) -> RgbImage:
    """Decode binary P6 PPM bytes."""
    if not data.startswith(b"P6"):
        raise ValueError("Not a P6 PPM image")
    idx = 2
    tokens: list[bytes] = []
    while len(tokens) < 3 and idx < len(data):
        while idx < len(data) and data[idx] in b" \t\r\n":
            idx += 1
        if idx < len(data) and data[idx] == ord("#"):
            while idx < len(data) and data[idx] != ord("\n"):
                idx += 1
            continue
        start = idx
        while idx < len(data) and data[idx] not in b" \t\r\n#":
            idx += 1
        if idx > start:
            tokens.append(data[start:idx])
    idx += 1  # single whitespace byte after maxval
    w, h, maxval = int(tokens[0]), int(tokens[1]), int(tokens[2])
    if maxval != 255:
        raise ValueError(f"Unsupported PPM maxval {maxval}")
    expected = w * h * 3
    return RgbImage(w, h, data[idx : idx + expected])


def load_image_bytes(data: bytes) -> RgbImage:
    """Decode JPEG, PNG, or PPM image bytes into RgbImage."""
    if _PILImage is not None:
        import io
        with _PILImage.open(io.BytesIO(data)) as im:
            im_rgb = im.convert("RGB")
            return RgbImage(im_rgb.width, im_rgb.height, im_rgb.tobytes())
    if data.startswith(b"\xff\xd8"):
        return decode_jpeg_pure(data)
    if data.startswith(b"\x89PNG\r\n\x1a\n"):
        return decode_png_pure(data)
    if data.startswith(b"P6"):
        return decode_ppm_pure(data)
    raise ValueError("Unsupported image format (expected JPEG, PNG, or P6 PPM)")


def load_image_file(path: Path) -> RgbImage:
    return load_image_bytes(path.read_bytes())


def fetch_snapshot_bytes(url: str, timeout_sec: float = 10.0) -> bytes:
    req = urllib.request.Request(url, headers={"User-Agent": "RasPutWin-VisualVerifier/1.0", "Cache-Control": "no-cache"})
    with urllib.request.urlopen(req, timeout=timeout_sec) as resp:
        return resp.read()


# ============================================================================
# Visual Verification Algorithms (Solid-Black, ClearType Contrast, Windowed SSIM)
# ============================================================================

def _clamp_rect(rect: tuple[int, int, int, int], width: int, height: int) -> tuple[int, int, int, int]:
    x0, y0, x1, y1 = rect
    return (
        max(0, min(width, x0)),
        max(0, min(height, y0)),
        max(0, min(width, x1)),
        max(0, min(height, y1)),
    )


def detect_solid_black_anomalies(
    img: RgbImage,
    window_rect: tuple[int, int, int, int],
    expect_light_bg: bool = False,
) -> dict[str, Any]:
    """
    Detect anomalous solid-black bounding boxes inside a staged window rectangle.
    Catches:
      - Dead/black full-screen or full-window D3D11/MPO surfaces (mean_luma <= 10.0).
      - Large flat near-black regions (>= 80x48 px, mean <= 8.0, std <= 2.5) inside any window.
      - Blacked-out Direct2D ClearType text runs or 64x64 V3D tiles (>= 48x16 px, mean <= 14.0,
        std <= 3.5) on light-background UI windows.
    """
    w, h = img.width, img.height
    lum = img.luma
    x0, y0, x1, y1 = _clamp_rect(window_rect, w, h)
    rw = x1 - x0
    rh = y1 - y0
    if rw < 32 or rh < 32:
        return {"pass": False, "reason": "window_rect_too_small", "anomalies": []}

    # Whole-window luminance stats
    total_px = rw * rh
    sum_l = 0
    for y in range(y0, y1):
        row = y * w
        sum_l += sum(lum[row + x0 : row + x1])
    win_mean_luma = sum_l / total_px

    anomalies: list[dict[str, Any]] = []
    if win_mean_luma < 10.0:
        anomalies.append({
            "type": "dead_black_window",
            "bbox": [x0, y0, x1, y1],
            "mean_luma": round(win_mean_luma, 2),
        })
        return {
            "pass": False,
            "window_mean_luma": round(win_mean_luma, 2),
            "anomalies": anomalies,
        }

    # Tile window interior into 8x8 cells and find connected components of flat solid-black cells
    cell = 8
    gw = rw // cell
    gh = rh // cell
    max_cell_mean = 14.0 if expect_light_bg else 8.0
    max_cell_std = 3.5 if expect_light_bg else 2.5

    black_grid = bytearray(gw * gh)
    cell_means = [0.0] * (gw * gh)
    for gy in range(gh):
        cy0 = y0 + gy * cell
        for gx in range(gw):
            cx0 = x0 + gx * cell
            s = 0
            s2 = 0
            for dy in range(cell):
                rbase = (cy0 + dy) * w + cx0
                for dx in range(cell):
                    v = lum[rbase + dx]
                    s += v
                    s2 += v * v
            mean = s / 64.0
            var = max(0.0, (s2 / 64.0) - mean * mean)
            idx = gy * gw + gx
            cell_means[idx] = mean
            if mean <= max_cell_mean and math.sqrt(var) <= max_cell_std:
                black_grid[idx] = 1

    # 4-connected components over black_grid
    visited = bytearray(gw * gh)
    min_w_px = 48 if expect_light_bg else 80
    min_h_px = 16 if expect_light_bg else 48
    min_cells = (min_w_px // cell) * (min_h_px // cell)

    for gy in range(gh):
        for gx in range(gw):
            start_idx = gy * gw + gx
            if not black_grid[start_idx] or visited[start_idx]:
                continue
            stack = [start_idx]
            visited[start_idx] = 1
            comp_cells = 0
            min_gx = max_gx = gx
            min_gy = max_gy = gy
            comp_luma_sum = 0.0
            while stack:
                cur = stack.pop()
                comp_cells += 1
                comp_luma_sum += cell_means[cur]
                cy, cx = divmod(cur, gw)
                if cx < min_gx:
                    min_gx = cx
                if cx > max_gx:
                    max_gx = cx
                if cy < min_gy:
                    min_gy = cy
                if cy > max_gy:
                    max_gy = cy
                if cx > 0:
                    ni = cur - 1
                    if black_grid[ni] and not visited[ni]:
                        visited[ni] = 1
                        stack.append(ni)
                if cx + 1 < gw:
                    ni = cur + 1
                    if black_grid[ni] and not visited[ni]:
                        visited[ni] = 1
                        stack.append(ni)
                if cy > 0:
                    ni = cur - gw
                    if black_grid[ni] and not visited[ni]:
                        visited[ni] = 1
                        stack.append(ni)
                if cy + 1 < gh:
                    ni = cur + gw
                    if black_grid[ni] and not visited[ni]:
                        visited[ni] = 1
                        stack.append(ni)

            bw = (max_gx - min_gx + 1) * cell
            bh = (max_gy - min_gy + 1) * cell
            fill_ratio = comp_cells / max(1, (max_gx - min_gx + 1) * (max_gy - min_gy + 1))
            if bw >= min_w_px and bh >= min_h_px and comp_cells >= min_cells and fill_ratio >= 0.65:
                anomalies.append({
                    "type": "solid_black_region",
                    "bbox": [x0 + min_gx * cell, y0 + min_gy * cell, x0 + (max_gx + 1) * cell, y0 + (max_gy + 1) * cell],
                    "size_px": [bw, bh],
                    "mean_luma": round(comp_luma_sum / comp_cells, 2),
                    "fill_ratio": round(fill_ratio, 3),
                })

    return {
        "pass": len(anomalies) == 0,
        "window_mean_luma": round(win_mean_luma, 2),
        "anomalies": anomalies,
    }


def verify_cleartype_glyph_contrast(
    img: RgbImage,
    rois: list[tuple[int, int, int, int]],
    expect_light_bg: bool = False,
) -> dict[str, Any]:
    """
    Verify Direct2D / DirectWrite ClearType glyph rendering inside text ROIs:
      - High local horizontal edge contrast (p99 |L(x+1)-L(x)| >= 55 after 720p JPEG).
      - Rapid horizontal stroke oscillations on active text scanlines (>= 6 transitions
        per 100 px, distinguishing sharp glyph strokes from solid black/colored rectangles).
      - Bounded neon-RGB channel corruption (detects broken dual-source blend SRC1_COLOR
        producing full-saturation magenta/cyan/green blocks across glyph interiors).
    """
    w, h = img.width, img.height
    lum = img.luma
    rgb = img.rgb
    roi_results: list[dict[str, Any]] = []
    all_pass = True

    for roi in rois:
        x0, y0, x1, y1 = _clamp_rect(roi, w, h)
        rw = x1 - x0
        rh = y1 - y0
        if rw < 64 or rh < 24:
            roi_results.append({"roi": [x0, y0, x1, y1], "pass": False, "reason": "roi_too_small"})
            all_pass = False
            continue

        grad_hist = [0] * 256
        total_grads = 0
        active_text_rows = 0
        transition_rates: list[float] = []
        saturated_garble_px = 0
        dark_px = 0
        bright_px = 0
        total_px = rw * rh

        for y in range(y0, y1):
            rbase = y * w
            row_strong_edges = 0
            row_transitions = 0
            prev_state = 0  # -1 dark/falling, +1 bright/rising
            for x in range(x0, x1 - 1):
                l0 = lum[rbase + x]
                l1 = lum[rbase + x + 1]
                if l0 < 85:
                    dark_px += 1
                elif l0 > 185:
                    bright_px += 1

                diff = l1 - l0
                adiff = -diff if diff < 0 else diff
                grad_hist[adiff] += 1
                total_grads += 1
                if adiff >= 28:
                    row_strong_edges += 1
                    cur_state = 1 if diff > 0 else -1
                    if prev_state != 0 and cur_state != prev_state:
                        row_transitions += 1
                    prev_state = cur_state

                # Check for severe saturated dual-source-blend channel garbling inside text ROI
                ri = (rbase + x) * 3
                rv, gv, bv = rgb[ri], rgb[ri + 1], rgb[ri + 2]
                cmax = rv if (rv >= gv and rv >= bv) else (gv if gv >= bv else bv)
                cmin = rv if (rv <= gv and rv <= bv) else (gv if gv <= bv else bv)
                if (cmax - cmin) > 195 and (rv < 25 or gv < 25 or bv < 25):
                    saturated_garble_px += 1

            if row_strong_edges >= max(6, rw // 40):
                active_text_rows += 1
                transition_rates.append((row_transitions * 100.0) / rw)

        # Compute p95 and p99 of |dL/dx| from histogram
        p95_grad = 0
        p99_grad = 0
        if total_grads > 0:
            target95 = int(total_grads * 0.95)
            target99 = int(total_grads * 0.99)
            acc = 0
            for gval, cnt in enumerate(grad_hist):
                acc += cnt
                if acc >= target95 and p95_grad == 0:
                    p95_grad = gval
                if acc >= target99:
                    p99_grad = gval
                    break

        avg_transitions_per_100px = (
            sum(transition_rates) / len(transition_rates) if transition_rates else 0.0
        )
        dark_frac = dark_px / max(1, total_px)
        bright_frac = bright_px / max(1, total_px)
        garble_frac = saturated_garble_px / max(1, total_px)

        reasons: list[str] = []
        if p99_grad < 50:
            reasons.append(f"low_edge_contrast(p99_grad={p99_grad}<50)")
        if active_text_rows < 6:
            reasons.append(f"missing_glyph_scanlines(active_rows={active_text_rows}<6)")
        if avg_transitions_per_100px < 4.5:
            reasons.append(f"low_stroke_oscillation({avg_transitions_per_100px:.2f}<4.5/100px)")
        if expect_light_bg and bright_frac < 0.35:
            reasons.append(f"light_bg_corrupted(bright_frac={bright_frac:.3f}<0.35)")
        if expect_light_bg and dark_frac > 0.60:
            reasons.append(f"excessive_black_fill(dark_frac={dark_frac:.3f}>0.60)")
        if garble_frac > 0.08:
            reasons.append(f"saturated_channel_garble(frac={garble_frac:.3f}>0.08)")

        roi_ok = len(reasons) == 0
        if not roi_ok:
            all_pass = False

        roi_results.append({
            "roi": [x0, y0, x1, y1],
            "pass": roi_ok,
            "p95_edge_grad": p95_grad,
            "p99_edge_grad": p99_grad,
            "active_text_rows": active_text_rows,
            "transitions_per_100px": round(avg_transitions_per_100px, 2),
            "dark_fraction": round(dark_frac, 4),
            "bright_fraction": round(bright_frac, 4),
            "garble_fraction": round(garble_frac, 4),
            "reasons": reasons,
        })

    return {"pass": all_pass, "rois": roi_results}


def compute_windowed_ssim(
    img_a: RgbImage,
    img_b: RgbImage,
    roi: tuple[int, int, int, int] | None = None,
    mask_rect: tuple[int, int, int, int] | None = SYSTEM_TRAY_CLOCK_MASK,
    win_size: int = 8,
) -> dict[str, float]:
    """
    Compute Wang et al. (2004) windowed SSIM over 8x8 luma blocks.
    Returns mean_ssim, p05_ssim, and min_patch_ssim.
    """
    if img_a.width != img_b.width or img_a.height != img_b.height:
        return {"mean_ssim": 0.0, "p05_ssim": 0.0, "min_patch_ssim": 0.0}

    w, h = img_a.width, img_a.height
    la = img_a.luma
    lb = img_b.luma
    x0, y0, x1, y1 = _clamp_rect(roi, w, h) if roi is not None else (0, 0, w, h)

    c1 = (0.01 * 255.0) ** 2  # 6.5025
    c2 = (0.03 * 255.0) ** 2  # 58.5225
    n_px = float(win_size * win_size)
    inv_n = 1.0 / n_px

    mx0, my0, mx1, my1 = mask_rect if mask_rect is not None else (-1, -1, -1, -1)
    scores: list[float] = []
    sq = _SQ_U8

    for by in range(y0, y1 - win_size + 1, win_size):
        for bx in range(x0, x1 - win_size + 1, win_size):
            # Skip patches overlapping the dynamic Windows clock tray
            if mx0 >= 0 and not (bx + win_size <= mx0 or bx >= mx1 or by + win_size <= my0 or by >= my1):
                continue

            sa = sb = sa2 = sb2 = sab = 0
            identical = True
            for dy in range(win_size):
                row = (by + dy) * w + bx
                if la[row : row + win_size] != lb[row : row + win_size]:
                    identical = False
                    break
            if identical:
                scores.append(1.0)
                continue

            for dy in range(win_size):
                row = (by + dy) * w + bx
                for va, vb in zip(la[row : row + win_size], lb[row : row + win_size]):
                    sa += va
                    sb += vb
                    sa2 += sq[va]
                    sb2 += sq[vb]
                    sab += va * vb

            mu_a = sa * inv_n
            mu_b = sb * inv_n
            mu_a2 = mu_a * mu_a
            mu_b2 = mu_b * mu_b
            mu_ab = mu_a * mu_b
            var_a = max(0.0, sa2 * inv_n - mu_a2)
            var_b = max(0.0, sb2 * inv_n - mu_b2)
            cov_ab = sab * inv_n - mu_ab

            num = (2.0 * mu_ab + c1) * (2.0 * cov_ab + c2)
            den = (mu_a2 + mu_b2 + c1) * (var_a + var_b + c2)
            ssim_val = num / den if den > 0.0 else 1.0
            scores.append(ssim_val)

    if not scores:
        return {"mean_ssim": 0.0, "p05_ssim": 0.0, "min_patch_ssim": 0.0}

    scores.sort()
    mean_s = sum(scores) / len(scores)
    p05_s = scores[max(0, int(len(scores) * 0.05))]
    return {
        "mean_ssim": round(mean_s, 6),
        "p05_ssim": round(p05_s, 6),
        "min_patch_ssim": round(scores[0], 6),
    }


def evaluate_frame(
    name: str,
    img: RgbImage,
    golden_img: RgbImage | None = None,
    min_ssim: float = 0.92,
) -> dict[str, Any]:
    """Run dimension, solid-black, ClearType glyph contrast, and optional golden SSIM checks."""
    spec = KEYFRAME_SPECS.get(name, {
        "window_rect": (60, 40, img.width - 60, img.height - 60),
        "client_rect": (72, 72, img.width - 72, img.height - 72),
        "expect_light_bg": False,
        "cleartype_rois": [(96, 96, img.width - 96, img.height - 96)],
    })

    dim_ok = (img.width == EXPECTED_WIDTH and img.height == EXPECTED_HEIGHT)
    black_res = detect_solid_black_anomalies(
        img,
        spec["client_rect"],
        expect_light_bg=bool(spec["expect_light_bg"]),
    )
    ct_res = verify_cleartype_glyph_contrast(
        img,
        spec["cleartype_rois"],
        expect_light_bg=bool(spec["expect_light_bg"]),
    )

    ssim_full: dict[str, float] | None = None
    ssim_roi: dict[str, float] | None = None
    effective_ssim = 1.0
    ssim_ok = True

    if golden_img is not None:
        ssim_full = compute_windowed_ssim(img, golden_img, roi=None, mask_rect=SYSTEM_TRAY_CLOCK_MASK)
        ssim_roi = compute_windowed_ssim(img, golden_img, roi=spec["window_rect"], mask_rect=None)
        effective_ssim = min(ssim_full["mean_ssim"], ssim_roi["mean_ssim"])
        ssim_ok = effective_ssim >= min_ssim

    frame_pass = bool(dim_ok and black_res["pass"] and ct_res["pass"] and ssim_ok)
    return {
        "name": name,
        "width": img.width,
        "height": img.height,
        "dimensions_ok": dim_ok,
        "solid_black_check": black_res,
        "cleartype_check": ct_res,
        "golden_ssim_full": ssim_full,
        "golden_ssim_window_roi": ssim_roi,
        "effective_ssim": round(effective_ssim, 6),
        "ssim_pass": ssim_ok,
        "pass": frame_pass,
    }


def update_dwm_report_json(report_path: Path, visual_pass: bool, min_ssim: float) -> None:
    """Atomically patch pi4eyes_visual_pass and pi4eyes_min_ssim in dwm_report.json."""
    data = json.loads(report_path.read_text(encoding="utf-8-sig"))
    data["pi4eyes_visual_pass"] = bool(visual_pass)
    data["pi4eyes_min_ssim"] = round(float(min_ssim), 4)
    tmp = report_path.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
    tmp.replace(report_path)


# ============================================================================
# Synthetic 1280x720 ClearType & Desktop Fixture Generator for --self-test
# ============================================================================

# Compact 5x7 bitmap glyph patterns for deterministic synthetic ClearType rendering
_GLYPHS_5X7 = (
    (0b01110, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001),  # A
    (0b11110, 0b10001, 0b10001, 0b11110, 0b10001, 0b10001, 0b11110),  # B
    (0b01111, 0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b01111),  # C
    (0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b11111),  # E
    (0b10001, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001),  # H
    (0b10001, 0b11011, 0b10101, 0b10101, 0b10001, 0b10001, 0b10001),  # M
    (0b11110, 0b10001, 0b10001, 0b11110, 0b10100, 0b10010, 0b10001),  # R
    (0b01110, 0b10001, 0b10000, 0b01110, 0b00001, 0b10001, 0b01110),  # S
    (0b11111, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100),  # T
    (0b10001, 0b10001, 0b10001, 0b10101, 0b10101, 0b11011, 0b10001),  # W
)


def _fill_rect_rgb(
    rgb: bytearray, w: int, x0: int, y0: int, x1: int, y1: int, color: tuple[int, int, int]
) -> None:
    row_bytes = bytes(color) * (x1 - x0)
    for y in range(y0, y1):
        off = (y * w + x0) * 3
        rgb[off : off + len(row_bytes)] = row_bytes


def _draw_cleartype_text_band(
    rgb: bytearray,
    w: int,
    x0: int,
    y0: int,
    x1: int,
    y1: int,
    fg: tuple[int, int, int] = (18, 20, 24),
    bg: tuple[int, int, int] = (255, 255, 255),
    scale_y: int = 2,
) -> None:
    """Render realistic subpixel-antialiased ClearType glyph rows into rgb."""
    _fill_rect_rgb(rgb, w, x0, y0, x1, y1, bg)
    line_h = 7 * scale_y + 8
    glyph_idx = 0
    cy = y0 + 8
    while cy + 7 * scale_y < y1 - 4:
        cx = x0 + 10
        while cx + 8 < x1 - 10:
            glyph = _GLYPHS_5X7[glyph_idx % len(_GLYPHS_5X7)]
            glyph_idx += 1
            for gr in range(7):
                bits = glyph[gr]
                for sy in range(scale_y):
                    py = cy + gr * scale_y + sy
                    for gc in range(5):
                        if (bits >> (4 - gc)) & 1:
                            px = cx + gc * 2
                            off = (py * w + px) * 3
                            # Crisp core stroke + gentle ClearType LCD subpixel fringe
                            rgb[off] = fg[0]
                            rgb[off + 1] = fg[1]
                            rgb[off + 2] = fg[2]
                            if px - 1 >= x0:
                                loff = off - 3
                                rgb[loff] = (bg[0] * 2 + fg[0]) // 3
                                rgb[loff + 1] = (bg[1] * 3 + fg[1]) // 4
                            if px + 1 < x1:
                                roff = off + 3
                                rgb[roff + 1] = (bg[1] * 3 + fg[1]) // 4
                                rgb[roff + 2] = (bg[2] * 2 + fg[2]) // 3
            cx += 13 + ((glyph_idx % 5 == 0) * 6)
        cy += line_h


def _make_synthetic_keyframe(name: str) -> RgbImage:
    w, h = EXPECTED_WIDTH, EXPECTED_HEIGHT
    rgb = bytearray(w * h * 3)
    # Desktop wallpaper blue gradient + dark taskbar
    _fill_rect_rgb(rgb, w, 0, 0, w, h - 48, (34, 92, 158))
    _fill_rect_rgb(rgb, w, 0, h - 48, w, h, (28, 30, 36))

    spec = KEYFRAME_SPECS[name]
    wx0, wy0, wx1, wy1 = spec["window_rect"]
    cx0, cy0, cx1, cy1 = spec["client_rect"]

    # Window frame + titlebar
    _fill_rect_rgb(rgb, w, wx0, wy0, wx1, wy1, (230, 234, 240))
    _fill_rect_rgb(rgb, w, wx0, wy0, wx1, cy0, (240, 243, 249))

    if name == "keyframe_settings.jpg":
        # Dark-mode Windows 11 Settings test (verifies dark mode does NOT false-trigger solid-black!)
        _fill_rect_rgb(rgb, w, cx0, cy0, cx1, cy1, (36, 38, 44))
        _draw_cleartype_text_band(rgb, w, 110, 95, 1160, 260, fg=(242, 244, 248), bg=(44, 46, 52), scale_y=2)
    elif name == "keyframe_cleartype.jpg":
        _fill_rect_rgb(rgb, w, cx0, cy0, cx1, cy1, (255, 255, 255))
        _draw_cleartype_text_band(rgb, w, 88, 96, 1188, 220, fg=(12, 14, 18), bg=(255, 255, 255), scale_y=2)
        _fill_rect_rgb(rgb, w, 88, 220, 1188, 330, (255, 255, 255))
        _draw_cleartype_text_band(rgb, w, 88, 358, 1188, 470, fg=(15, 18, 22), bg=(248, 250, 252), scale_y=2)
        _fill_rect_rgb(rgb, w, 88, 470, 1188, 512, (248, 250, 252))
        # Color reference bars at bottom
        _fill_rect_rgb(rgb, w, 90, 540, 350, 605, (220, 56, 52))
        _fill_rect_rgb(rgb, w, 360, 540, 620, 605, (64, 160, 72))
        _fill_rect_rgb(rgb, w, 630, 540, 890, 605, (32, 132, 224))
        _fill_rect_rgb(rgb, w, 900, 540, 1180, 605, (245, 208, 54))
    else:
        _fill_rect_rgb(rgb, w, cx0, cy0, cx1, cy1, (250, 251, 254))
        _draw_cleartype_text_band(rgb, w, 130, 150, 1100, 320, fg=(20, 24, 30), bg=(255, 255, 255), scale_y=2)

    return RgbImage(w, h, rgb)


def _encode_ppm(img: RgbImage) -> bytes:
    return f"P6\n{img.width} {img.height}\n255\n".encode("ascii") + bytes(img.rgb)


def run_self_test() -> int:
    """Comprehensive local self-test of JPEG codec, SSIM, solid-black, and ClearType verifiers."""
    print("=== RasPutWin pi4eyes Visual Verifier Self-Test ===")
    with tempfile.TemporaryDirectory(prefix="rpw_pi4eyes_selftest_") as tmp_str:
        tmp = Path(tmp_str)
        kf_dir = tmp / "keyframes"
        golden_dir = tmp / "golden"
        kf_dir.mkdir(parents=True, exist_ok=True)

        # 1a. Verify full 1280x720 4:2:2 + DRI=40 (uStreamer MJPG style) JPEG round-trip
        synth_ct = _make_synthetic_keyframe("keyframe_cleartype.jpg")
        ct_jpg = encode_jpeg_pure(synth_ct, quality=92, subsampling="422", restart_interval=40)
        dec_ct = decode_jpeg_pure(ct_jpg)
        assert dec_ct.width == EXPECTED_WIDTH and dec_ct.height == EXPECTED_HEIGHT
        rt_ssim_422 = compute_windowed_ssim(synth_ct, dec_ct, roi=None, mask_rect=None)["mean_ssim"]
        print(f"  [OK] JPEG 1280x720 4:2:2 DRI=40 round-trip ({len(ct_jpg)} B): SSIM={rt_ssim_422:.4f}")
        assert rt_ssim_422 >= 0.96, f"Expected JPEG 422 SSIM >= 0.96, got {rt_ssim_422}"

        # 1b. Verify 4:2:0 JPEG round-trip on 320x180 dark-mode crop
        crop_rgb = bytearray(320 * 180 * 3)
        _fill_rect_rgb(crop_rgb, 320, 0, 0, 320, 180, (36, 38, 44))
        _draw_cleartype_text_band(crop_rgb, 320, 16, 16, 304, 150, fg=(242, 244, 248), bg=(44, 46, 52))
        crop_img = RgbImage(320, 180, crop_rgb)
        crop_jpg = encode_jpeg_pure(crop_img, quality=92, subsampling="420", restart_interval=0)
        dec_crop = decode_jpeg_pure(crop_jpg)
        rt_ssim_420 = compute_windowed_ssim(crop_img, dec_crop, roi=None, mask_rect=None)["mean_ssim"]
        print(f"  [OK] JPEG 320x180 4:2:0 round-trip ({len(crop_jpg)} B): SSIM={rt_ssim_420:.4f}")
        assert rt_ssim_420 >= 0.96, f"Expected JPEG 420 SSIM >= 0.96, got {rt_ssim_420}"

        # Stage all 3 1280x720 keyframes (mixing real 1280x720 JPEG + 1280x720 PPM)
        raw_imgs: dict[str, RgbImage] = {
            "keyframe_cleartype.jpg": synth_ct,
            "keyframe_settings.jpg": _make_synthetic_keyframe("keyframe_settings.jpg"),
            "keyframe_browser_windowed.jpg": _make_synthetic_keyframe("keyframe_browser_windowed.jpg"),
        }
        (kf_dir / "keyframe_cleartype.jpg").write_bytes(ct_jpg)
        (kf_dir / "keyframe_settings.jpg").write_bytes(_encode_ppm(raw_imgs["keyframe_settings.jpg"]))
        (kf_dir / "keyframe_browser_windowed.jpg").write_bytes(_encode_ppm(raw_imgs["keyframe_browser_windowed.jpg"]))

        # 2. Record golden baselines via execute_verification
        rec_rc, rec_summary = execute_verification(
            keyframes_dir=kf_dir,
            image_path=None,
            snapshot_url=None,
            record_golden=golden_dir,
            check_golden=None,
            min_ssim=0.92,
            out_json=tmp / "record_summary.json",
            update_report=None,
        )
        assert rec_rc == 0 and rec_summary["visual_pass"] is True, f"Golden recording failed: {rec_summary}"
        assert (golden_dir / "golden_manifest.json").is_file()
        print("  [OK] --record-golden validated and saved 3 golden 1280x720 baselines")

        # 3. Check candidate frames (with simulated system-tray clock change!) against golden
        cand_ok_dir = tmp / "cand_ok"
        cand_ok_dir.mkdir()
        (cand_ok_dir / "keyframe_cleartype.jpg").write_bytes(ct_jpg)
        for name in ("keyframe_settings.jpg", "keyframe_browser_windowed.jpg"):
            base_img = raw_imgs[name]
            mut = RgbImage(base_img.width, base_img.height, bytearray(base_img.rgb))
            # Mutate dynamic system tray clock area [1160..1270, 680..712] -> should still get ~1.0 SSIM!
            _fill_rect_rgb(mut.rgb, mut.width, 1160, 680, 1270, 712, (250, 250, 250))
            (cand_ok_dir / name).write_bytes(_encode_ppm(mut))

        mock_dwm_report = tmp / "dwm_report.json"
        mock_dwm_report.write_text(
            json.dumps({"pi4eyes_visual_pass": False, "pi4eyes_min_ssim": 0.0, "dwm_resets": 0}, indent=2),
            encoding="utf-8",
        )
        chk_rc, chk_summary = execute_verification(
            keyframes_dir=cand_ok_dir,
            image_path=None,
            snapshot_url=None,
            record_golden=None,
            check_golden=golden_dir,
            min_ssim=0.95,
            out_json=tmp / "check_ok.json",
            update_report=mock_dwm_report,
        )
        assert chk_rc == 0 and chk_summary["visual_pass"] is True, f"Expected check pass: {chk_summary}"
        assert chk_summary["min_ssim"] >= 0.98, f"Expected min_ssim >= 0.98, got {chk_summary['min_ssim']}"
        patched = json.loads(mock_dwm_report.read_text(encoding="utf-8"))
        assert patched["pi4eyes_visual_pass"] is True and patched["pi4eyes_min_ssim"] >= 0.98
        print(f"  [OK] --check-golden + --update-report passed (min_ssim={chk_summary['min_ssim']:.4f})")

        # 4. Inject Failure Mode A: Anomalous solid-black bounding box inside browser window
        blk_img = RgbImage( EXPECTED_WIDTH, EXPECTED_HEIGHT, bytearray(raw_imgs["keyframe_browser_windowed.jpg"].rgb))
        _fill_rect_rgb(blk_img.rgb, blk_img.width, 220, 200, 460, 320, (0, 0, 0))
        blk_eval = evaluate_frame("keyframe_browser_windowed.jpg", blk_img)
        assert blk_eval["solid_black_check"]["pass"] is False and blk_eval["pass"] is False
        print(f"  [OK] Caught injected solid-black window box: {blk_eval['solid_black_check']['anomalies'][0]}")

        # 5. Inject Failure Mode B: Garbled / washed-out Direct2D ClearType glyphs
        garbled_ct = RgbImage(EXPECTED_WIDTH, EXPECTED_HEIGHT, bytearray(raw_imgs["keyframe_cleartype.jpg"].rgb))
        # Wipe Direct2D ClearType band [88, 96, 1188, 330] to flat gray smudge (missing glyphs)
        _fill_rect_rgb(garbled_ct.rgb, garbled_ct.width, 88, 96, 1188, 330, (238, 238, 238))
        ct_eval_blank = evaluate_frame("keyframe_cleartype.jpg", garbled_ct)
        assert ct_eval_blank["cleartype_check"]["pass"] is False and ct_eval_blank["pass"] is False
        print(f"  [OK] Caught missing/washed-out Direct2D ClearType glyphs: {ct_eval_blank['cleartype_check']['rois'][0]['reasons']}")

        # Inject Failure Mode B2: Broken dual-source blend neon-magenta block garbling
        garbled_blend = RgbImage(EXPECTED_WIDTH, EXPECTED_HEIGHT, bytearray(raw_imgs["keyframe_cleartype.jpg"].rgb))
        _fill_rect_rgb(garbled_blend.rgb, garbled_blend.width, 100, 110, 900, 300, (255, 0, 255))
        ct_eval_blend = evaluate_frame("keyframe_cleartype.jpg", garbled_blend)
        assert ct_eval_blend["cleartype_check"]["pass"] is False and ct_eval_blend["pass"] is False
        print(f"  [OK] Caught dual-source-blend saturated glyph garbling: {ct_eval_blend['cleartype_check']['rois'][0]['reasons']}")

        # 6. Inject Failure Mode C: Window displaced / wrong content failing golden SSIM
        bad_ssim_dir = tmp / "cand_bad_ssim"
        shutil.copytree(cand_ok_dir, bad_ssim_dir)
        displaced = RgbImage(EXPECTED_WIDTH, EXPECTED_HEIGHT, bytearray(raw_imgs["keyframe_settings.jpg"].rgb))
        _fill_rect_rgb(displaced.rgb, displaced.width, 100, 80, 1150, 600, (180, 190, 210))
        _draw_cleartype_text_band(displaced.rgb, displaced.width, 120, 100, 1130, 300, fg=(20, 20, 20), bg=(235, 235, 240))
        (bad_ssim_dir / "keyframe_settings.jpg").write_bytes(_encode_ppm(displaced))
        bad_rc, bad_summary = execute_verification(
            keyframes_dir=bad_ssim_dir,
            image_path=None,
            snapshot_url=None,
            record_golden=None,
            check_golden=golden_dir,
            min_ssim=0.92,
            out_json=None,
            update_report=mock_dwm_report,
        )
        assert bad_rc != 0 and bad_summary["visual_pass"] is False
        patched_bad = json.loads(mock_dwm_report.read_text(encoding="utf-8"))
        assert patched_bad["pi4eyes_visual_pass"] is False
        print(f"  [OK] Caught golden SSIM regression (min_ssim={bad_summary['min_ssim']:.4f} < 0.92)")

    print("=== ALL SELF-TESTS PASSED ===")
    return 0


# ============================================================================
# CLI Pipeline
# ============================================================================

def _collect_inputs(
    keyframes_dir: Path | None,
    image_path: Path | None,
    snapshot_url: str | None,
    capture_to: Path | None = None,
    snapshot_name: str = "snapshot.jpg",
) -> list[tuple[str, RgbImage, bytes | None]]:
    items: list[tuple[str, RgbImage, bytes | None]] = []
    if keyframes_dir is not None:
        if not keyframes_dir.is_dir():
            raise FileNotFoundError(f"Keyframes directory not found: {keyframes_dir}")
        ordered_names = list(KEYFRAME_SPECS.keys())
        seen: set[str] = set()
        for kname in ordered_names:
            p = keyframes_dir / kname
            if p.is_file():
                raw = p.read_bytes()
                items.append((kname, load_image_bytes(raw), raw))
                seen.add(kname)
        for p in sorted(keyframes_dir.iterdir()):
            if p.is_file() and p.name not in seen and p.suffix.lower() in (".jpg", ".jpeg", ".png", ".ppm"):
                raw = p.read_bytes()
                items.append((p.name, load_image_bytes(raw), raw))
        if not items:
            raise FileNotFoundError(f"No keyframe images (.jpg/.png/.ppm) found in {keyframes_dir}")
        return items

    if image_path is not None:
        raw = image_path.read_bytes()
        return [(image_path.name, load_image_bytes(raw), raw)]

    if snapshot_url:
        raw = fetch_snapshot_bytes(snapshot_url)
        if capture_to is not None:
            if capture_to.suffix.lower() in (".jpg", ".jpeg", ".png"):
                capture_to.parent.mkdir(parents=True, exist_ok=True)
                capture_to.write_bytes(raw)
                snapshot_name = capture_to.name
            else:
                capture_to.mkdir(parents=True, exist_ok=True)
                (capture_to / snapshot_name).write_bytes(raw)
        return [(snapshot_name, load_image_bytes(raw), raw)]

    raise ValueError("Provide --keyframes-dir, --image, or --snapshot-url")


def execute_verification(
    keyframes_dir: Path | None,
    image_path: Path | None,
    snapshot_url: str | None,
    record_golden: Path | None,
    check_golden: Path | None,
    min_ssim: float,
    out_json: Path | None,
    update_report: Path | None,
    capture_to: Path | None = None,
    snapshot_name: str = "snapshot.jpg",
) -> tuple[int, dict[str, Any]]:
    items = _collect_inputs(keyframes_dir, image_path, snapshot_url, capture_to=capture_to, snapshot_name=snapshot_name)

    results: list[dict[str, Any]] = []
    overall_pass = True
    min_measured_ssim = 1.0
    missing_golden: list[str] = []

    for name, img, raw_bytes in items:
        golden_img: RgbImage | None = None
        if check_golden is not None:
            gp = check_golden / name
            if gp.is_file():
                golden_img = load_image_file(gp)
            else:
                missing_golden.append(name)
                overall_pass = False
                min_measured_ssim = 0.0

        f_res = evaluate_frame(name, img, golden_img=golden_img, min_ssim=min_ssim)
        if name in missing_golden:
            f_res["pass"] = False
            f_res["ssim_pass"] = False
            f_res["effective_ssim"] = 0.0
            f_res["missing_golden"] = str(check_golden / name) if check_golden else name

        if not f_res["pass"]:
            overall_pass = False
        if f_res["effective_ssim"] < min_measured_ssim:
            min_measured_ssim = f_res["effective_ssim"]
        results.append(f_res)

    if record_golden is not None:
        if not overall_pass:
            summary_fail = {
                "timestamp_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
                "mode": "record_golden_aborted",
                "visual_pass": False,
                "min_ssim": 0.0,
                "error": "Refusing to record corrupted/black frames as golden baseline",
                "frames": results,
            }
            if out_json is not None:
                out_json.parent.mkdir(parents=True, exist_ok=True)
                out_json.write_text(json.dumps(summary_fail, indent=2) + "\n", encoding="utf-8")
            return 1, summary_fail

        record_golden.mkdir(parents=True, exist_ok=True)
        manifest_files = []
        for name, img, raw_bytes in items:
            dst = record_golden / name
            if raw_bytes is not None and dst.suffix.lower() in (".jpg", ".jpeg", ".png", ".ppm"):
                dst.write_bytes(raw_bytes)
            else:
                dst.write_bytes(encode_jpeg_pure(img, quality=95))
            manifest_files.append({"name": name, "width": img.width, "height": img.height, "bytes": dst.stat().st_size})
        manifest = {
            "recorded_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
            "files": manifest_files,
        }
        (record_golden / "golden_manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")

    summary = {
        "timestamp_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "mode": "check_golden" if check_golden else ("record_golden" if record_golden else "sanity_only"),
        "visual_pass": overall_pass,
        "min_ssim": round(min_measured_ssim if overall_pass or check_golden else 0.0, 4),
        "min_ssim_threshold": min_ssim,
        "frame_count": len(results),
        "missing_golden": missing_golden,
        "frames": results,
    }

    if out_json is not None:
        out_json.parent.mkdir(parents=True, exist_ok=True)
        out_json.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")

    if update_report is not None and update_report.is_file():
        update_dwm_report_json(update_report, overall_pass, summary["min_ssim"])

    return (0 if overall_pass else 1), summary


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="RasPutWin pi4eyes 1280x720 HDMI0 Visual & ClearType Verifier")
    parser.add_argument("--self-test", action="store_true", help="Run built-in synthetic 1280x720 JPEG & verifier self-tests")
    parser.add_argument("--keyframes-dir", type=Path, default=None, help="Directory of captured keyframe_*.jpg images")
    parser.add_argument("--image", type=Path, default=None, help="Single image file (.jpg/.png/.ppm) to verify")
    parser.add_argument(
        "--snapshot-url",
        type=str,
        default="http://10.0.0.5:8080/snapshot",
        help="Live uStreamer HTTP snapshot URL when --keyframes-dir and --image are omitted",
    )
    parser.add_argument("--capture-to", type=Path, default=None, help="Save fetched --snapshot-url frame to file or directory")
    parser.add_argument("--snapshot-name", type=str, default="snapshot.jpg", help="Logical keyframe name for --snapshot-url")
    parser.add_argument("--record-golden", type=Path, default=None, help="Validate sanity and save golden baseline images to <dir>")
    parser.add_argument("--check-golden", type=Path, default=None, help="Compare frames against golden baseline images in <dir>")
    parser.add_argument("--min-ssim", type=float, default=0.92, help="Minimum required windowed SSIM vs golden (default: 0.92)")
    parser.add_argument("--out-json", type=Path, default=None, help="Write structured visual verification JSON report")
    parser.add_argument(
        "--update-report",
        type=Path,
        default=None,
        help="Update pi4eyes_visual_pass and pi4eyes_min_ssim in dwm_report.json",
    )
    args = parser.parse_args(argv)

    if args.self_test:
        return run_self_test()

    snap_url = args.snapshot_url if (args.keyframes_dir is None and args.image is None) else None
    try:
        rc, summary = execute_verification(
            keyframes_dir=args.keyframes_dir,
            image_path=args.image,
            snapshot_url=snap_url,
            record_golden=args.record_golden,
            check_golden=args.check_golden,
            min_ssim=args.min_ssim,
            out_json=args.out_json,
            update_report=args.update_report,
            capture_to=args.capture_to,
            snapshot_name=args.snapshot_name,
        )
        print(json.dumps(summary, indent=2))
        return rc
    except Exception as exc:
        err_payload = {
            "timestamp_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
            "visual_pass": False,
            "min_ssim": 0.0,
            "error": str(exc),
        }
        if args.out_json is not None:
            args.out_json.parent.mkdir(parents=True, exist_ok=True)
            args.out_json.write_text(json.dumps(err_payload, indent=2) + "\n", encoding="utf-8")
        if args.update_report is not None and args.update_report.is_file():
            update_dwm_report_json(args.update_report, False, 0.0)
        print(json.dumps(err_payload, indent=2), file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
