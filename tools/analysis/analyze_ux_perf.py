#!/usr/bin/env python3
"""
RasPutWin UX & Graphics Performance Analyzer (tools/analysis/analyze_ux_perf.py)

Ingests Chrome/Edge CDP benchmark reports, DWM desktop frame-pacing reports,
vc7umd11 opt-in per-present CSV traces, RPi OS ceiling references, optional
baseline reports, and optional blocked-bottleneck lists to:
  1. Enforce hardware/thermal/visual hard gates.
  2. Evaluate parity targets against the RPi OS Chrome 159 ceiling and rank all
     8 MotionMark 1.3.1 subtests to spotlight laggards (e.g. Paths, Leaves).
  3. Classify frame-time spikes (present_delta_us > 20000) across 7 categories.
  4. Enforce the GPU-Actionable Dispatch Guard (>= 5% wall time OR >= 10% of
     spike frames) and pivot past OS 4KB-page CPU-bound gaps in Speedometer 3.
  5. Evaluate candidate layers against main and active swarm/verified-ux
     baselines (>= 3% merge gate + zero-regression check).
  6. Emit Phase 2 stop-loop signals and append structured Markdown logs.

SPDX-License-Identifier: BSD-2-Clause-Patent
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import hashlib
import json
import os
import re
import sys
import tempfile
import unittest
from pathlib import Path
from typing import Any

DEFAULT_RPI_REF_PATH = Path("/home/jay/RasPutWin/artifacts/rpi_os_reference.json")

FALLBACK_RPI_OS_REFERENCE: dict[str, Any] = {
    "os": "Debian GNU/Linux 13 (trixie) [fallback]",
    "browser": "chrome-stable",
    "chromium_version": "Google Chrome 159",
    "display": "1920x1080@60",
    "throttled_flags": "0x0",
    "motionmark_score": 1295.71,
    "speedometer3_score": 8.93,
    "video_1080p60_dropped_pct": 0.03,
    "video_1080p60_cpu_pct": 25.13,
}

CANONICAL_MOTIONMARK_SUBTESTS: tuple[str, ...] = (
    "Multiply",
    "Canvas Arcs",
    "Leaves",
    "Paths",
    "Canvas Lines",
    "Images",
    "Design",
    "Suits",
)

SPIKE_THRESHOLD_US = 20_000.0

SPIKE_CLASSES: tuple[str, ...] = (
    "shader_compile_stall",
    "job_flush_storm",
    "bo_alloc_churn",
    "texture_upload_stall",
    "readback_fence_stall",
    "dual_src_blend_cost",
    "cpu_ipc_bound",
)

GPU_SPIKE_CLASSES: frozenset[str] = frozenset(
    c for c in SPIKE_CLASSES if c != "cpu_ipc_bound"
)

CSV_REQUIRED_COLUMNS: tuple[str, ...] = (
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
    "texture_uploads",
    "readback_wait_us",
    "blend_dual_src_draws",
)

CSV_OPTIONAL_COLUMNS: tuple[str, ...] = (
    "bo_pool_hits",
)

CSV_ALL_COLUMNS: tuple[str, ...] = (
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
    "blend_dual_src_draws",
)

GPU_WALL_PCT_GUARD = 5.0
GPU_SPIKE_PCT_GUARD = 10.0
MERGE_GATE_MIN_GAIN_PCT = 3.0
DEFAULT_REGRESSION_TOL_PCT = 2.0


def _to_float(val: Any, default: float = 0.0) -> float:
    if val is None or isinstance(val, bool):
        return default
    if isinstance(val, (int, float)):
        return float(val)
    if isinstance(val, dict):
        for k in ("score", "value", "mean", "median"):
            if k in val:
                return _to_float(val[k], default)
        return default
    try:
        return float(str(val).strip())
    except (ValueError, TypeError):
        return default


def _to_int(val: Any, default: int = 0) -> int:
    if val is None or isinstance(val, bool):
        return default
    if isinstance(val, int):
        return val
    try:
        return int(float(str(val).strip()))
    except (ValueError, TypeError):
        return default


def _normalize_throttled(val: Any) -> str:
    """Normalize throttled flag representations ('0x0', '0x00000', 0) -> '0x0'."""
    if val is None:
        return "0x0"
    if isinstance(val, int):
        return "0x0" if val == 0 else hex(val)
    s = str(val).strip().lower()
    if not s:
        return "0x0"
    try:
        parsed = int(s, 16) if s.startswith("0x") else int(s, 0)
        return "0x0" if parsed == 0 else f"0x{parsed:x}"
    except ValueError:
        return s


def load_json_file(path: Path) -> Any:
    with path.open("r", encoding="utf-8") as f:
        return json.load(f)


def load_rpi_reference(
    rpi_ref_path: Path | None, warnings: list[str]
) -> dict[str, Any]:
    target = rpi_ref_path or DEFAULT_RPI_REF_PATH
    if not target.is_file():
        msg = (
            f"RPi OS reference file missing at '{target}'; "
            "using built-in Chrome 159 ceiling constants."
        )
        print(f"WARNING: {msg}", file=sys.stderr)
        warnings.append(msg)
        return dict(FALLBACK_RPI_OS_REFERENCE)

    try:
        raw = load_json_file(target)
    except Exception as exc:  # noqa: BLE001
        msg = (
            f"Failed to parse RPi OS reference '{target}' ({exc}); "
            "using built-in Chrome 159 ceiling constants."
        )
        print(f"WARNING: {msg}", file=sys.stderr)
        warnings.append(msg)
        return dict(FALLBACK_RPI_OS_REFERENCE)

    if isinstance(raw, dict) and isinstance(raw.get("rpi_os_reference"), dict):
        raw = raw["rpi_os_reference"]

    merged = dict(FALLBACK_RPI_OS_REFERENCE)
    if isinstance(raw, dict):
        merged.update(raw)
    return merged


def parse_blocked_list(blocked_path: Path | None, warnings: list[str]) -> set[str]:
    """Return normalized identifier keys for bottlenecks blocked (>=2x fail or frozen)."""
    blocked: set[str] = set()
    if blocked_path is None:
        return blocked
    if not blocked_path.is_file():
        msg = f"Blocked-list file '{blocked_path}' not found; treating as empty."
        print(f"WARNING: {msg}", file=sys.stderr)
        warnings.append(msg)
        return blocked

    raw = load_json_file(blocked_path)
    items: list[Any] = []
    if isinstance(raw, list):
        items = raw
    elif isinstance(raw, dict):
        if isinstance(raw.get("blocked"), list):
            items = raw["blocked"]
        elif isinstance(raw.get("bottlenecks"), list):
            items = raw["bottlenecks"]
        else:
            for k, v in raw.items():
                if isinstance(v, dict):
                    entry = dict(v)
                    entry.setdefault("id", k)
                    items.append(entry)
                elif v is True or (isinstance(v, int) and v >= 2):
                    items.append(k)
                elif isinstance(v, str) and v.lower() in ("blocked", "abi_frozen"):
                    items.append(k)

    for item in items:
        if isinstance(item, str):
            blocked.add(item.strip().lower())
            continue
        if isinstance(item, dict):
            status = str(item.get("status", "")).strip().lower()
            failures = _to_int(item.get("failures", item.get("fail_count", 0)), 0)
            is_blocked = (
                status in ("blocked", "abi_frozen", "frozen", "rejected_2x")
                or failures >= 2
                or bool(item.get("blocked", False))
                or ("status" not in item and "failures" not in item and "fail_count" not in item)
            )
            if is_blocked:
                for key_field in ("id", "bottleneck", "name", "spike_class", "category"):
                    val = item.get(key_field)
                    if isinstance(val, str) and val.strip():
                        blocked.add(val.strip().lower())
                wl = str(item.get("workload", "")).strip().lower()
                sc = str(item.get("spike_class", item.get("category", ""))).strip().lower()
                sub = str(item.get("subtest", "")).strip().lower()
                if wl and sc:
                    blocked.add(f"{wl}:{sc}")
                if wl and sub and sc:
                    blocked.add(f"{wl}:{sub}:{sc}")
    return blocked


def is_candidate_blocked(
    workload: str,
    spike_class: str,
    blocked_keys: set[str],
    subtest: str | None = None,
    candidate_id: str | None = None,
) -> bool:
    wl = workload.lower()
    sc = spike_class.lower()
    probes = {
        sc,
        f"{wl}:{sc}",
    }
    if subtest:
        sub = subtest.lower()
        probes.add(f"{wl}:{sub}")
        probes.add(f"{wl}:{sub}:{sc}")
    if candidate_id:
        probes.add(candidate_id.lower())
    return bool(probes & blocked_keys)


def classify_spike_frame(row: dict[str, float]) -> str:
    """
    Classify a spike frame (present_delta_us > 20000) into one of:
      shader_compile_stall, job_flush_storm, bo_alloc_churn,
      texture_upload_stall, readback_fence_stall, dual_src_blend_cost,
      or cpu_ipc_bound.
    """
    delta_us = max(row.get("present_delta_us", 0.0), 1.0)
    draws = row.get("draw_calls", 0.0)
    flushes = row.get("job_flushes", 0.0)
    fence_us = row.get("fence_wait_us", 0.0)
    compiles = row.get("shader_compiles", 0.0)
    compile_us = row.get("shader_compile_us", 0.0)
    cache_misses = row.get("shader_cache_misses", 0.0)
    bo_allocs = row.get("bo_allocs", 0.0)
    tex_uploads = row.get("texture_uploads", 0.0)
    readback_us = row.get("readback_wait_us", 0.0)
    dual_src = row.get("blend_dual_src_draws", 0.0)

    candidates: dict[str, float] = {}

    if (
        compiles >= 1.0
        and (compile_us >= 1500.0 or compile_us / delta_us >= 0.08 or cache_misses >= 1.0)
    ) or compile_us >= 2000.0:
        candidates["shader_compile_stall"] = (
            compile_us + 1800.0 * compiles + 600.0 * cache_misses
        )

    if (
        readback_us >= 1500.0
        or fence_us >= 2500.0
        or (readback_us + fence_us) / delta_us >= 0.12
    ):
        candidates["readback_fence_stall"] = 1.5 * readback_us + fence_us

    if dual_src >= 8.0 or (
        dual_src >= 2.0 and draws > 0.0 and (dual_src / draws) >= 0.15
    ):
        candidates["dual_src_blend_cost"] = dual_src * 350.0 + (
            4000.0 * (dual_src / max(draws, 1.0))
        )

    if flushes >= 6.0 or (
        flushes >= 4.0 and draws > 0.0 and (flushes / draws) >= 0.25
    ):
        candidates["job_flush_storm"] = flushes * 450.0

    if bo_allocs >= 6.0:
        candidates["bo_alloc_churn"] = bo_allocs * 400.0

    if tex_uploads >= 6.0:
        candidates["texture_upload_stall"] = tex_uploads * 350.0

    if not candidates:
        return "cpu_ipc_bound"

    return max(candidates.items(), key=lambda kv: (kv[1], kv[0]))[0]


def estimate_frame_gpu_us(row: dict[str, float]) -> float:
    """
    Estimate GPU/UMD/KMD microseconds in a frame from direct wait/compile timers
    plus conservative UMD/KMD per-operation costs for untimed counters.
    """
    measured_us = (
        row.get("fence_wait_us", 0.0)
        + row.get("shader_compile_us", 0.0)
        + row.get("readback_wait_us", 0.0)
    )
    modeled_umd_kmd_us = (
        row.get("job_flushes", 0.0) * 80.0
        + row.get("bo_allocs", 0.0) * 50.0
        + row.get("texture_uploads", 0.0) * 60.0
        + row.get("blend_dual_src_draws", 0.0) * 25.0
        + row.get("draw_calls", 0.0) * 4.0
        + row.get("shader_cache_misses", 0.0) * 100.0
    )
    total = measured_us + modeled_umd_kmd_us
    delta_us = row.get("present_delta_us", 0.0)
    if delta_us > 0.0:
        return min(total, delta_us)
    return total


def infer_trace_workload(csv_path: Path, traces_root: Path, dwm_pid: int | None) -> str:
    rel = str(csv_path.relative_to(traces_root)).lower()
    name = csv_path.stem.lower()

    if dwm_pid is not None and re.search(rf"(?:^|_)({dwm_pid})(?:_|$)", name):
        return "dwm"
    if "dwm" in rel:
        return "dwm"
    if "edge_speedometer" in rel:
        return "edge_speedometer3"
    if "motionmark" in rel or re.search(r"(?:^|[_/])mm(?:[_/]|$)", rel):
        return "motionmark"
    if "speedometer" in rel or "sp3" in rel:
        return "speedometer3"
    if "hevc" in rel or "h265" in rel:
        return "video_1080p60_hevc"
    if "h264" in rel or "avc" in rel:
        return "video_1080p60_h264"
    if "video" in rel:
        return "video_shared"
    return "untagged"


def parse_single_trace_csv(
    csv_path: Path, warnings: list[str]
) -> dict[str, Any] | None:
    rows: list[dict[str, float]] = []
    try:
        with csv_path.open("r", encoding="utf-8", newline="") as f:
            reader = csv.DictReader(f)
            if not reader.fieldnames:
                return None
            fields = {c.strip() for c in reader.fieldnames if c}
            missing = [c for c in CSV_REQUIRED_COLUMNS if c not in fields]
            if missing:
                msg = f"Skipping '{csv_path}': missing CSV columns {missing}"
                warnings.append(msg)
                return None
            for raw_row in reader:
                parsed = {
                    col: _to_float(raw_row.get(col), 0.0)
                    for col in CSV_ALL_COLUMNS
                }
                rows.append(parsed)
    except Exception as exc:  # noqa: BLE001
        warnings.append(f"Error reading trace CSV '{csv_path}': {exc}")
        return None

    if not rows:
        return None

    wall_values = [r["wall_us"] for r in rows]
    wall_span_us = max(wall_values) - min(wall_values)
    sum_delta_us = sum(max(r["present_delta_us"], 0.0) for r in rows)
    wall_us = max(wall_span_us, sum_delta_us, 1.0)

    spike_counts = {c: 0 for c in SPIKE_CLASSES}
    total_spikes = 0
    total_gpu_us = 0.0
    totals = {col: 0.0 for col in CSV_ALL_COLUMNS if col not in ("frame_idx", "wall_us")}

    for r in rows:
        for col in totals:
            totals[col] += r[col]
        total_gpu_us += estimate_frame_gpu_us(r)
        if r["present_delta_us"] > SPIKE_THRESHOLD_US:
            total_spikes += 1
            cls = classify_spike_frame(r)
            spike_counts[cls] += 1

    gpu_spikes = sum(spike_counts[c] for c in GPU_SPIKE_CLASSES)
    return {
        "file": str(csv_path),
        "frames": len(rows),
        "wall_us": wall_us,
        "gpu_umd_kmd_us": total_gpu_us,
        "gpu_wall_pct": round(min(100.0, 100.0 * total_gpu_us / wall_us), 3),
        "total_spikes": total_spikes,
        "gpu_spikes": gpu_spikes,
        "gpu_spike_pct": round(
            (100.0 * gpu_spikes / total_spikes) if total_spikes > 0 else 0.0, 3
        ),
        "spike_counts": spike_counts,
        "totals": totals,
    }


def aggregate_trace_summaries(
    summaries: list[dict[str, Any]], explicit_wall_us: float | None = None
) -> dict[str, Any]:
    if not summaries:
        return {
            "trace_files": [],
            "frames": 0,
            "wall_us": explicit_wall_us or 0.0,
            "gpu_umd_kmd_us": 0.0,
            "gpu_wall_pct": 0.0,
            "total_spikes": 0,
            "gpu_spikes": 0,
            "gpu_spike_pct": 0.0,
            "spike_counts": {c: 0 for c in SPIKE_CLASSES},
            "dominant_gpu_spike_class": None,
            "dominant_spike_class": None,
            "totals": {
                col: 0.0
                for col in CSV_ALL_COLUMNS
                if col not in ("frame_idx", "wall_us")
            },
        }

    frames = sum(s["frames"] for s in summaries)
    trace_wall_us = sum(s["wall_us"] for s in summaries)
    wall_us = max(trace_wall_us, explicit_wall_us or 0.0, 1.0)
    gpu_us = sum(s["gpu_umd_kmd_us"] for s in summaries)

    spike_counts = {c: 0 for c in SPIKE_CLASSES}
    totals = {
        col: 0.0
        for col in CSV_ALL_COLUMNS
        if col not in ("frame_idx", "wall_us")
    }
    for s in summaries:
        for c in SPIKE_CLASSES:
            spike_counts[c] += s["spike_counts"].get(c, 0)
        for col in totals:
            totals[col] += s["totals"].get(col, 0.0)

    total_spikes = sum(spike_counts.values())
    gpu_spikes = sum(spike_counts[c] for c in GPU_SPIKE_CLASSES)

    gpu_nonzero = [(c, spike_counts[c]) for c in SPIKE_CLASSES if c in GPU_SPIKE_CLASSES and spike_counts[c] > 0]
    all_nonzero = [(c, spike_counts[c]) for c in SPIKE_CLASSES if spike_counts[c] > 0]

    dom_gpu = max(gpu_nonzero, key=lambda kv: kv[1])[0] if gpu_nonzero else None
    dom_any = max(all_nonzero, key=lambda kv: kv[1])[0] if all_nonzero else None

    if dom_gpu is None and gpu_us > 0.0:
        # Derive dominant UMD/KMD contributor from cumulative counters when there are no >20ms spikes
        counter_scores = {
            "shader_compile_stall": totals["shader_compile_us"] + totals["shader_compiles"] * 1500.0,
            "readback_fence_stall": totals["readback_wait_us"] * 1.5 + totals["fence_wait_us"],
            "dual_src_blend_cost": totals["blend_dual_src_draws"] * 25.0,
            "job_flush_storm": totals["job_flushes"] * 80.0,
            "bo_alloc_churn": totals["bo_allocs"] * 50.0,
            "texture_upload_stall": totals["texture_uploads"] * 60.0,
        }
        best_cls, best_val = max(counter_scores.items(), key=lambda kv: kv[1])
        if best_val > 0.0:
            dom_gpu = best_cls

    return {
        "trace_files": [s["file"] for s in summaries],
        "frames": frames,
        "wall_us": round(wall_us, 2),
        "gpu_umd_kmd_us": round(gpu_us, 2),
        "gpu_wall_pct": round(min(100.0, 100.0 * gpu_us / wall_us), 3),
        "total_spikes": total_spikes,
        "gpu_spikes": gpu_spikes,
        "gpu_spike_pct": round(
            (100.0 * gpu_spikes / total_spikes) if total_spikes > 0 else 0.0, 3
        ),
        "spike_counts": spike_counts,
        "dominant_gpu_spike_class": dom_gpu,
        "dominant_spike_class": dom_any,
        "totals": {k: round(v, 2) for k, v in totals.items()},
    }


def load_traces_by_workload(
    traces_dir: Path | None,
    dwm_report: dict[str, Any] | None,
    chrome_report: dict[str, Any] | None,
    warnings: list[str],
) -> dict[str, dict[str, Any]]:
    buckets: dict[str, list[dict[str, Any]]] = {
        "motionmark": [],
        "speedometer3": [],
        "edge_speedometer3": [],
        "video_1080p60_h264": [],
        "video_1080p60_hevc": [],
        "video_shared": [],
        "dwm": [],
        "untagged": [],
    }
    all_summaries: list[dict[str, Any]] = []

    dwm_pid: int | None = None
    if dwm_report:
        raw_pid = dwm_report.get("dwm_pid")
        if raw_pid is None and isinstance(dwm_report.get("scenarios"), dict):
            diag = dwm_report["scenarios"].get("diagnostics")
            if isinstance(diag, dict):
                raw_pid = diag.get("dwm_pid")
        if raw_pid is not None:
            dwm_pid = _to_int(raw_pid, -1)
            if dwm_pid <= 0:
                dwm_pid = None

    if traces_dir is not None:
        if not traces_dir.is_dir():
            msg = f"Traces directory '{traces_dir}' does not exist; telemetry empty."
            print(f"WARNING: {msg}", file=sys.stderr)
            warnings.append(msg)
        else:
            raw_csv_files = [
                p
                for p in traces_dir.rglob("*.csv")
                if p.is_file() and "trace" in p.name.lower()
            ]
            # Prefer workload-tagged paths before untagged copies when deduplicating identical files
            csv_files = sorted(
                raw_csv_files,
                key=lambda p: (
                    1 if infer_trace_workload(p, traces_dir, dwm_pid) == "untagged" else 0,
                    str(p),
                ),
            )
            seen_hashes: set[str] = set()
            for csv_path in csv_files:
                try:
                    digest = hashlib.sha256(csv_path.read_bytes()).hexdigest()
                except OSError:
                    continue
                if digest in seen_hashes:
                    continue
                seen_hashes.add(digest)
                summary = parse_single_trace_csv(csv_path, warnings)
                if summary is None:
                    continue
                wl = infer_trace_workload(csv_path, traces_dir, dwm_pid)
                buckets[wl].append(summary)
                all_summaries.append(summary)

    has_any_tagged_chrome = bool(
        buckets["motionmark"]
        or buckets["speedometer3"]
        or buckets["video_1080p60_h264"]
        or buckets["video_1080p60_hevc"]
        or buckets["video_shared"]
    )

    def _explicit_wall(wl_key: str) -> float | None:
        if not chrome_report:
            return None
        if wl_key == "speedometer3" and "speedometer3_wall_ms" in chrome_report:
            return _to_float(chrome_report["speedometer3_wall_ms"]) * 1000.0
        if wl_key in ("video_1080p60_h264", "video_1080p60_hevc"):
            v = chrome_report.get(wl_key)
            if isinstance(v, dict):
                if "duration_s" in v:
                    return _to_float(v["duration_s"]) * 1_000_000.0
                total_frames = _to_float(v.get("total_frames"), 0.0)
                if total_frames > 0:
                    return (total_frames / 60.0) * 1_000_000.0
        return None

    mm_list = buckets["motionmark"] or (
        buckets["untagged"] if not has_any_tagged_chrome else []
    )
    # Speedometer 3 uses explicit speedometer traces; only falls back to untagged if
    # Chrome report ONLY ran Speedometer 3 (motionmark_score absent/0).
    only_sp3 = bool(
        chrome_report
        and _to_float(chrome_report.get("speedometer3_score"), 0.0) > 0.0
        and _to_float(chrome_report.get("motionmark_score"), 0.0) <= 0.0
    )
    sp3_list = buckets["speedometer3"] or (
        buckets["untagged"] if (not has_any_tagged_chrome and only_sp3) else []
    )
    h264_list = (
        buckets["video_1080p60_h264"]
        or buckets["video_shared"]
        or (buckets["untagged"] if not has_any_tagged_chrome else [])
    )
    hevc_list = (
        buckets["video_1080p60_hevc"]
        or buckets["video_shared"]
        or (buckets["untagged"] if not has_any_tagged_chrome else [])
    )
    dwm_list = buckets["dwm"] or buckets["untagged"]

    return {
        "motionmark": aggregate_trace_summaries(mm_list, _explicit_wall("motionmark")),
        "speedometer3": aggregate_trace_summaries(sp3_list, _explicit_wall("speedometer3")),
        "video_1080p60_h264": aggregate_trace_summaries(
            h264_list, _explicit_wall("video_1080p60_h264")
        ),
        "video_1080p60_hevc": aggregate_trace_summaries(
            hevc_list, _explicit_wall("video_1080p60_hevc")
        ),
        "dwm": aggregate_trace_summaries(dwm_list),
        "all": aggregate_trace_summaries(all_summaries),
    }


def evaluate_hard_gates(
    chrome_report: dict[str, Any] | None, dwm_report: dict[str, Any] | None
) -> dict[str, Any]:
    failures: list[str] = []

    throttled_fields: list[tuple[str, str]] = []
    if chrome_report:
        for k in ("throttled_pre", "throttled_post", "throttled"):
            if k in chrome_report and chrome_report[k] is not None:
                throttled_fields.append((f"chrome.{k}", _normalize_throttled(chrome_report[k])))
    if dwm_report:
        for k in ("throttled_pre", "throttled_post", "throttled"):
            if k in dwm_report and dwm_report[k] is not None:
                throttled_fields.append((f"dwm.{k}", _normalize_throttled(dwm_report[k])))

    bad_throttled = [(src, v) for src, v in throttled_fields if v != "0x0"]
    throttled_status = bad_throttled[0][1] if bad_throttled else "0x0"
    if bad_throttled:
        for src, v in bad_throttled:
            failures.append(f"{src} == {v} (expected 0x0)")

    warp_chrome = bool(chrome_report.get("warp_fallback", False)) if chrome_report else False
    warp_dwm = bool(dwm_report.get("warp_fallback", False)) if dwm_report else False
    warp_fallback = warp_chrome or warp_dwm
    if warp_fallback:
        failures.append("warp_fallback == true")

    dwm_resets = _to_int(dwm_report.get("dwm_resets", 0), 0) if dwm_report else 0
    if dwm_resets > 0:
        failures.append(f"dwm_resets == {dwm_resets} (> 0)")

    gpu_tdrs = _to_int(dwm_report.get("gpu_tdrs", 0), 0) if dwm_report else 0
    if gpu_tdrs > 0:
        failures.append(f"gpu_tdrs == {gpu_tdrs} (> 0)")

    max_isr_us = _to_float(dwm_report.get("max_isr_us", 0.0), 0.0) if dwm_report else 0.0
    has_isr_p99 = bool(
        dwm_report is not None
        and (
            dwm_report.get("isr_p99_us") is not None
            or dwm_report.get("IsrP99DurationUs") is not None
        )
    )
    isr_p99_us: float | None = None
    if has_isr_p99 and dwm_report is not None:
        raw_p99 = dwm_report.get("isr_p99_us")
        if raw_p99 is None:
            raw_p99 = dwm_report.get("IsrP99DurationUs")
        isr_p99_us = _to_float(raw_p99, max_isr_us)

    if dwm_report:
        if isr_p99_us is not None:
            if isr_p99_us >= 15.0:
                failures.append(f"isr_p99_us == {isr_p99_us:.2f} (>= 15.0)")
            elif max_isr_us > 35.0:
                failures.append(f"max_isr_us == {max_isr_us:.2f} (> 35.0 steady-ISR ceiling)")
        elif max_isr_us >= 15.0:
            failures.append(f"max_isr_us == {max_isr_us:.2f} (>= 15.0)")

    pi4eyes_visual_pass = (
        bool(dwm_report.get("pi4eyes_visual_pass", True)) if dwm_report else True
    )
    if dwm_report and "pi4eyes_visual_pass" in dwm_report and not pi4eyes_visual_pass:
        failures.append("pi4eyes_visual_pass == false")

    return {
        "passed": len(failures) == 0,
        "failures": failures,
        "throttled": throttled_status,
        "warp_fallback": warp_fallback,
        "dwm_resets": dwm_resets,
        "gpu_tdrs": gpu_tdrs,
        "isr_p99_us": isr_p99_us if isr_p99_us is not None else max_isr_us,
        "max_isr_us": max_isr_us,
        "pi4eyes_visual_pass": pi4eyes_visual_pass,
    }


def rank_motionmark_subtests(
    subtests_raw: dict[str, Any] | None,
) -> list[dict[str, Any]]:
    raw = subtests_raw if isinstance(subtests_raw, dict) else {}
    norm_lookup = {re.sub(r"\s+", " ", k.strip().lower()): v for k, v in raw.items()}

    entries: list[dict[str, Any]] = []
    for name in CANONICAL_MOTIONMARK_SUBTESTS:
        key_norm = name.lower()
        score = _to_float(norm_lookup.get(key_norm), 0.0)
        entries.append({"subtest": name, "score": round(score, 3)})

    # Include any extra subtest keys if reported unexpectedly
    known_norms = {n.lower() for n in CANONICAL_MOTIONMARK_SUBTESTS}
    for k, v in raw.items():
        if re.sub(r"\s+", " ", k.strip().lower()) not in known_norms:
            entries.append({"subtest": k.strip(), "score": round(_to_float(v, 0.0), 3)})

    positive_scores = [e["score"] for e in entries if e["score"] > 0.0]
    mean_score = (sum(positive_scores) / len(positive_scores)) if positive_scores else 0.0

    # Sort ascending by score so worst laggards (e.g. Paths, Leaves) are rank #1, #2
    entries.sort(key=lambda e: (e["score"], e["subtest"]))
    for idx, entry in enumerate(entries, start=1):
        entry["laggard_rank"] = idx
        entry["pct_of_subtest_mean"] = (
            round(100.0 * entry["score"] / mean_score, 2) if mean_score > 0.0 else 0.0
        )
        entry["is_laggard"] = bool(
            mean_score > 0.0 and entry["score"] < 0.85 * mean_score
        ) or idx <= 2
    return entries


def extract_raw_metrics(
    chrome_report: dict[str, Any] | None, dwm_report: dict[str, Any] | None
) -> dict[str, Any]:
    mm_score = _to_float(chrome_report.get("motionmark_score"), 0.0) if chrome_report else 0.0
    mm_subtests: dict[str, float] = {}
    if chrome_report and isinstance(chrome_report.get("motionmark_subtests"), dict):
        for r in rank_motionmark_subtests(chrome_report["motionmark_subtests"]):
            mm_subtests[r["subtest"]] = r["score"]

    sp3_score = _to_float(chrome_report.get("speedometer3_score"), 0.0) if chrome_report else 0.0
    sp3_subtests: dict[str, float] = {}
    if chrome_report and isinstance(chrome_report.get("speedometer3_subtests"), dict):
        for k, v in chrome_report["speedometer3_subtests"].items():
            sp3_subtests[str(k)] = round(_to_float(v, 0.0), 3)
    edge_sp3 = (
        _to_float(chrome_report.get("edge_speedometer3_score"), 0.0)
        if chrome_report and chrome_report.get("edge_speedometer3_score") is not None
        else None
    )

    h264 = chrome_report.get("video_1080p60_h264", {}) if chrome_report else {}
    if not isinstance(h264, dict):
        h264 = {}
    h264_dropped = _to_float(
        h264.get("dropped_pct"),
        (100.0 * _to_float(h264.get("dropped_frames")) / max(_to_float(h264.get("total_frames")), 1.0))
        if "dropped_frames" in h264
        else 0.0,
    )
    h264_cpu = _to_float(h264.get("cpu_pct"), 0.0)

    hevc = chrome_report.get("video_1080p60_hevc", {}) if chrome_report else {}
    if not isinstance(hevc, dict):
        hevc = {}
    hevc_dropped = _to_float(
        hevc.get("dropped_pct"),
        (100.0 * _to_float(hevc.get("dropped_frames")) / max(_to_float(hevc.get("total_frames")), 1.0))
        if "dropped_frames" in hevc
        else 0.0,
    )
    hevc_cpu = _to_float(hevc.get("cpu_pct"), 0.0)
    hevc_hw = bool(hevc.get("hw_decode_verified", True)) if hevc else True

    dwm_under = _to_float(dwm_report.get("pct_under_16_67ms"), 0.0) if dwm_report else 0.0
    dwm_avg = _to_float(dwm_report.get("avg_present_ms"), 0.0) if dwm_report else 0.0
    dwm_p95 = _to_float(dwm_report.get("p95_present_ms"), 0.0) if dwm_report else 0.0
    dwm_p99 = _to_float(dwm_report.get("p99_present_ms"), 0.0) if dwm_report else 0.0
    dwm_missed = _to_int(dwm_report.get("missed_vsyncs"), 0) if dwm_report else 0
    dwm_mpo = _to_int(dwm_report.get("mpo_presents"), 0) if dwm_report else 0
    dwm_composed = _to_int(dwm_report.get("composed_presents"), 0) if dwm_report else 0
    dwm_ssim = _to_float(dwm_report.get("pi4eyes_min_ssim"), 1.0) if dwm_report else 1.0

    return {
        "motionmark_score": round(mm_score, 3),
        "motionmark_subtests": mm_subtests,
        "speedometer3_score": round(sp3_score, 3),
        "speedometer3_subtests": sp3_subtests,
        "edge_speedometer3_score": round(edge_sp3, 3) if edge_sp3 is not None else None,
        "video_1080p60_h264_dropped_pct": round(h264_dropped, 3),
        "video_1080p60_h264_cpu_pct": round(h264_cpu, 3),
        "video_1080p60_hevc_dropped_pct": round(hevc_dropped, 3),
        "video_1080p60_hevc_cpu_pct": round(hevc_cpu, 3),
        "video_1080p60_hevc_hw_decode": hevc_hw,
        "dwm_pct_under_16_67ms": round(dwm_under, 3),
        "dwm_avg_present_ms": round(dwm_avg, 3),
        "dwm_p95_present_ms": round(dwm_p95, 3),
        "dwm_p99_present_ms": round(dwm_p99, 3),
        "dwm_missed_vsyncs": dwm_missed,
        "dwm_mpo_presents": dwm_mpo,
        "dwm_composed_presents": dwm_composed,
        "pi4eyes_min_ssim": round(dwm_ssim, 4),
    }


def evaluate_parity_targets(
    metrics: dict[str, Any],
    rpi_ref: dict[str, Any],
    ranked_mm_subtests: list[dict[str, Any]],
    has_chrome: bool,
    has_dwm: bool,
) -> dict[str, Any]:
    ref_mm = _to_float(rpi_ref.get("motionmark_score"), 1295.71)
    ref_sp3 = _to_float(rpi_ref.get("speedometer3_score"), 8.93)
    ref_h264_cpu = _to_float(rpi_ref.get("video_1080p60_cpu_pct"), 25.13)

    mm_target = round(0.95 * ref_mm, 2)
    mm_score = metrics["motionmark_score"]
    mm_pct = round(100.0 * mm_score / ref_mm, 2) if ref_mm > 0 else 0.0
    mm_pass = bool(has_chrome and mm_score >= 0.95 * ref_mm - 1e-6)

    sp3_target = round(0.90 * ref_sp3, 2)
    sp3_score = metrics["speedometer3_score"]
    sp3_pct = round(100.0 * sp3_score / ref_sp3, 2) if ref_sp3 > 0 else 0.0
    sp3_pass = bool(has_chrome and sp3_score >= 0.90 * ref_sp3 - 1e-6)

    h264_cpu_limit = round(ref_h264_cpu + 15.0, 2)
    h264_drop = metrics["video_1080p60_h264_dropped_pct"]
    h264_cpu = metrics["video_1080p60_h264_cpu_pct"]
    h264_pass = bool(has_chrome and h264_drop < 1.0 and h264_cpu <= h264_cpu_limit + 1e-6)

    hevc_drop = metrics["video_1080p60_hevc_dropped_pct"]
    hevc_cpu = metrics["video_1080p60_hevc_cpu_pct"]
    hevc_hw = metrics["video_1080p60_hevc_hw_decode"]
    hevc_pass = bool(has_chrome and hevc_drop < 1.0 and hevc_cpu < 10.0 and hevc_hw)

    dwm_under = metrics["dwm_pct_under_16_67ms"]
    dwm_pass = bool(has_dwm and dwm_under >= 95.0 - 1e-6)

    return {
        "motionmark": {
            "score": mm_score,
            "rpi_os_ceiling": ref_mm,
            "target_score_95pct": mm_target,
            "stretch_score_100pct": ref_mm,
            "pct_of_rpi_os": mm_pct,
            "passed": mm_pass if has_chrome else None,
            "ranked_subtests": ranked_mm_subtests,
            "laggard_subtests": [s["subtest"] for s in ranked_mm_subtests[:2]],
        },
        "speedometer3": {
            "score": sp3_score,
            "edge_score": metrics["edge_speedometer3_score"],
            "rpi_os_ceiling": ref_sp3,
            "target_score_90pct": sp3_target,
            "pct_of_rpi_os": sp3_pct,
            "passed": sp3_pass if has_chrome else None,
            "ranked_subtests": sorted(
                [{"subtest": k, "score": v} for k, v in metrics["speedometer3_subtests"].items()],
                key=lambda item: (item["score"], item["subtest"]),
            ),
        },
        "video_1080p60_h264": {
            "dropped_pct": h264_drop,
            "cpu_pct": h264_cpu,
            "max_dropped_pct": 1.0,
            "max_cpu_pct": h264_cpu_limit,
            "rpi_os_cpu_pct": ref_h264_cpu,
            "passed": h264_pass if has_chrome else None,
        },
        "video_1080p60_hevc": {
            "dropped_pct": hevc_drop,
            "cpu_pct": hevc_cpu,
            "hw_decode_verified": hevc_hw,
            "max_dropped_pct": 1.0,
            "max_cpu_pct": 10.0,
            "passed": hevc_pass if has_chrome else None,
        },
        "dwm_ui": {
            "pct_under_16_67ms": dwm_under,
            "target_pct_under_16_67ms": 95.0,
            "avg_present_ms": metrics["dwm_avg_present_ms"],
            "p95_present_ms": metrics["dwm_p95_present_ms"],
            "p99_present_ms": metrics["dwm_p99_present_ms"],
            "missed_vsyncs": metrics["dwm_missed_vsyncs"],
            "mpo_presents": metrics["dwm_mpo_presents"],
            "composed_presents": metrics["dwm_composed_presents"],
            "pi4eyes_min_ssim": metrics["pi4eyes_min_ssim"],
            "passed": dwm_pass if has_dwm else None,
        },
    }


def build_dispatch_and_stop_plan(
    parity: dict[str, Any],
    traces: dict[str, dict[str, Any]],
    hard_gates: dict[str, Any],
    blocked_keys: set[str],
    has_chrome: bool,
    has_dwm: bool,
) -> dict[str, Any]:
    prioritized: list[dict[str, Any]] = []
    blocked_bottlenecks: list[dict[str, Any]] = []
    non_gpu_gaps: list[dict[str, Any]] = []
    phase3b_issues: list[dict[str, Any]] = []

    def _is_gpu_actionable(t_summary: dict[str, Any], workload_name: str) -> bool:
        if workload_name == "speedometer3":
            return t_summary["gpu_wall_pct"] >= GPU_WALL_PCT_GUARD
        return (
            t_summary["gpu_wall_pct"] >= GPU_WALL_PCT_GUARD
            or t_summary["gpu_spike_pct"] >= GPU_SPIKE_PCT_GUARD
        )

    # 1. Speedometer 3 check (OS 4KB page CPU-bound pivot rule)
    if has_chrome and parity["speedometer3"]["passed"] is False:
        sp3_trace = traces["speedometer3"]
        if not _is_gpu_actionable(sp3_trace, "speedometer3"):
            issue_entry = {
                "workload": "speedometer3",
                "classification": "os_4kb_page_cpu_bound",
                "score": parity["speedometer3"]["score"],
                "target_score": parity["speedometer3"]["target_score_90pct"],
                "gpu_wall_pct": sp3_trace["gpu_wall_pct"],
                "gpu_spike_pct": sp3_trace["gpu_spike_pct"],
                "action": (
                    "Defer to Phase 3b Issue (Windows ARM64 4KB page / V8 / IPC CPU bound; "
                    "GPU/UMD/KMD telemetry < 5% of wall time). Pivot immediately to "
                    "GPU-actionable bottlenecks in MotionMark, DWM, or 1080p60 video."
                ),
            }
            non_gpu_gaps.append(issue_entry)
            phase3b_issues.append(issue_entry)
        else:
            spike_cls = sp3_trace["dominant_gpu_spike_class"] or "job_flush_storm"
            cand_id = f"speedometer3:{spike_cls}"
            gap_pct = max(
                0.0,
                100.0
                * (parity["speedometer3"]["target_score_90pct"] - parity["speedometer3"]["score"])
                / max(parity["speedometer3"]["target_score_90pct"], 1e-6),
            )
            entry = {
                "id": cand_id,
                "workload": "speedometer3",
                "subtest": None,
                "bottleneck_class": spike_cls,
                "gpu_actionable": True,
                "gpu_wall_pct": sp3_trace["gpu_wall_pct"],
                "gpu_spike_pct": sp3_trace["gpu_spike_pct"],
                "gap_pct": round(gap_pct, 2),
                "priority_score": round(gap_pct + 0.5 * sp3_trace["gpu_wall_pct"], 2),
            }
            if is_candidate_blocked("speedometer3", spike_cls, blocked_keys, candidate_id=cand_id):
                entry["blocked"] = True
                blocked_bottlenecks.append(entry)
            else:
                prioritized.append(entry)

    # 2. MotionMark 1.3.1 check & subtest laggard spotlighting
    if has_chrome and parity["motionmark"]["passed"] is False:
        mm_trace = traces["motionmark"]
        if _is_gpu_actionable(mm_trace, "motionmark"):
            ranked_subs = parity["motionmark"]["ranked_subtests"]
            laggards = ranked_subs[:2] if ranked_subs else [{"subtest": "Paths", "score": 0.0}]
            mm_gap_pct = max(
                0.0,
                100.0
                * (parity["motionmark"]["target_score_95pct"] - parity["motionmark"]["score"])
                / max(parity["motionmark"]["target_score_95pct"], 1e-6),
            )
            gpu_classes = sorted(
                (
                    (c, mm_trace["spike_counts"][c])
                    for c in GPU_SPIKE_CLASSES
                    if mm_trace["spike_counts"][c] > 0
                ),
                key=lambda kv: (-kv[1], kv[0]),
            )
            ordered_classes = [c for c, _ in gpu_classes]
            if not ordered_classes:
                ordered_classes = [mm_trace["dominant_gpu_spike_class"] or "job_flush_storm"]

            primary_laggard = laggards[0]["subtest"]
            for idx, spike_cls in enumerate(ordered_classes):
                sub_target = laggards[min(idx, len(laggards) - 1)]["subtest"]
                cand_id = f"motionmark:{sub_target}:{spike_cls}"
                prio = (
                    mm_gap_pct * 1.5
                    + mm_trace["gpu_wall_pct"] * 0.6
                    + mm_trace["gpu_spike_pct"] * 0.3
                    - idx * 5.0
                )
                entry = {
                    "id": cand_id,
                    "workload": "motionmark",
                    "subtest": sub_target,
                    "laggard_subtests": [s["subtest"] for s in laggards],
                    "bottleneck_class": spike_cls,
                    "gpu_actionable": True,
                    "gpu_wall_pct": mm_trace["gpu_wall_pct"],
                    "gpu_spike_pct": mm_trace["gpu_spike_pct"],
                    "gap_pct": round(mm_gap_pct, 2),
                    "priority_score": round(prio, 2),
                    "summary": (
                        f"MotionMark ({parity['motionmark']['score']:.2f} vs "
                        f"{parity['motionmark']['target_score_95pct']:.2f}) laggard "
                        f"'{sub_target}' (overall top laggard '{primary_laggard}') "
                        f"exhibits {spike_cls} ({mm_trace['gpu_wall_pct']:.1f}% GPU wall, "
                        f"{mm_trace['gpu_spike_pct']:.1f}% GPU spikes)."
                    ),
                }
                if is_candidate_blocked(
                    "motionmark", spike_cls, blocked_keys, subtest=sub_target, candidate_id=cand_id
                ):
                    entry["blocked"] = True
                    blocked_bottlenecks.append(entry)
                else:
                    prioritized.append(entry)
        else:
            non_gpu_gaps.append(
                {
                    "workload": "motionmark",
                    "classification": "cpu_ipc_bound",
                    "score": parity["motionmark"]["score"],
                    "target_score": parity["motionmark"]["target_score_95pct"],
                    "gpu_wall_pct": mm_trace["gpu_wall_pct"],
                    "gpu_spike_pct": mm_trace["gpu_spike_pct"],
                }
            )

    # 3. DWM Desktop UI check
    if has_dwm and parity["dwm_ui"]["passed"] is False:
        dwm_trace = traces["dwm"]
        if _is_gpu_actionable(dwm_trace, "dwm"):
            dwm_gap = max(0.0, 95.0 - parity["dwm_ui"]["pct_under_16_67ms"])
            gpu_classes = sorted(
                (
                    (c, dwm_trace["spike_counts"][c])
                    for c in GPU_SPIKE_CLASSES
                    if dwm_trace["spike_counts"][c] > 0
                ),
                key=lambda kv: (-kv[1], kv[0]),
            )
            ordered_classes = [c for c, _ in gpu_classes] or [
                dwm_trace["dominant_gpu_spike_class"] or "dual_src_blend_cost"
            ]
            for idx, spike_cls in enumerate(ordered_classes):
                cand_id = f"dwm:{spike_cls}"
                prio = (
                    dwm_gap * 2.0
                    + dwm_trace["gpu_wall_pct"] * 0.5
                    + dwm_trace["gpu_spike_pct"] * 0.35
                    - idx * 5.0
                )
                entry = {
                    "id": cand_id,
                    "workload": "dwm",
                    "subtest": None,
                    "bottleneck_class": spike_cls,
                    "gpu_actionable": True,
                    "gpu_wall_pct": dwm_trace["gpu_wall_pct"],
                    "gpu_spike_pct": dwm_trace["gpu_spike_pct"],
                    "gap_pct": round(dwm_gap, 2),
                    "priority_score": round(prio, 2),
                    "summary": (
                        f"DWM frame pacing ({parity['dwm_ui']['pct_under_16_67ms']:.2f}% < 95.0%, "
                        f"p95={parity['dwm_ui']['p95_present_ms']:.2f}ms, "
                        f"p99={parity['dwm_ui']['p99_present_ms']:.2f}ms) driven by {spike_cls}."
                    ),
                }
                if is_candidate_blocked("dwm", spike_cls, blocked_keys, candidate_id=cand_id):
                    entry["blocked"] = True
                    blocked_bottlenecks.append(entry)
                else:
                    prioritized.append(entry)
        else:
            non_gpu_gaps.append(
                {
                    "workload": "dwm",
                    "classification": "cpu_ipc_bound",
                    "pct_under_16_67ms": parity["dwm_ui"]["pct_under_16_67ms"],
                    "gpu_wall_pct": dwm_trace["gpu_wall_pct"],
                    "gpu_spike_pct": dwm_trace["gpu_spike_pct"],
                }
            )

    # 4. 1080p60 Video (H.264 & HEVC) checks
    for wl_key, label in (
        ("video_1080p60_h264", "1080p60 H.264"),
        ("video_1080p60_hevc", "1080p60 HEVC"),
    ):
        if has_chrome and parity[wl_key]["passed"] is False:
            v_trace = traces[wl_key]
            if _is_gpu_actionable(v_trace, wl_key):
                spike_cls = v_trace["dominant_gpu_spike_class"] or "texture_upload_stall"
                cand_id = f"{wl_key}:{spike_cls}"
                cpu_excess = max(
                    0.0, parity[wl_key]["cpu_pct"] - parity[wl_key]["max_cpu_pct"]
                )
                drop_excess = max(0.0, parity[wl_key]["dropped_pct"] - 1.0) * 5.0
                prio = (
                    (cpu_excess + drop_excess + 5.0) * 1.4
                    + v_trace["gpu_wall_pct"] * 0.5
                    + v_trace["gpu_spike_pct"] * 0.25
                )
                entry = {
                    "id": cand_id,
                    "workload": wl_key,
                    "subtest": None,
                    "bottleneck_class": spike_cls,
                    "gpu_actionable": True,
                    "gpu_wall_pct": v_trace["gpu_wall_pct"],
                    "gpu_spike_pct": v_trace["gpu_spike_pct"],
                    "gap_pct": round(cpu_excess + drop_excess, 2),
                    "priority_score": round(prio, 2),
                    "summary": (
                        f"{label} (dropped={parity[wl_key]['dropped_pct']:.2f}%, "
                        f"CPU={parity[wl_key]['cpu_pct']:.2f}% vs <= {parity[wl_key]['max_cpu_pct']:.2f}%) "
                        f"exhibits {spike_cls}."
                    ),
                }
                if is_candidate_blocked(wl_key, spike_cls, blocked_keys, candidate_id=cand_id):
                    entry["blocked"] = True
                    blocked_bottlenecks.append(entry)
                else:
                    prioritized.append(entry)
            else:
                non_gpu_gaps.append(
                    {
                        "workload": wl_key,
                        "classification": "cpu_ipc_bound",
                        "dropped_pct": parity[wl_key]["dropped_pct"],
                        "cpu_pct": parity[wl_key]["cpu_pct"],
                        "gpu_wall_pct": v_trace["gpu_wall_pct"],
                        "gpu_spike_pct": v_trace["gpu_spike_pct"],
                    }
                )

    prioritized.sort(key=lambda item: (-item["priority_score"], item["id"]))

    gpu_target_checks: list[bool] = []
    if has_chrome:
        gpu_target_checks.extend(
            [
                bool(parity["motionmark"]["passed"]),
                bool(parity["video_1080p60_h264"]["passed"]),
                bool(parity["video_1080p60_hevc"]["passed"]),
            ]
        )
        # Speedometer 3 only counts as an unmet GPU target if it failed AND was GPU-actionable
        if parity["speedometer3"]["passed"] is False and _is_gpu_actionable(
            traces["speedometer3"], "speedometer3"
        ):
            gpu_target_checks.append(False)
    if has_dwm:
        gpu_target_checks.append(bool(parity["dwm_ui"]["passed"]))

    all_gpu_targets_met = bool(gpu_target_checks) and all(gpu_target_checks)

    stop_loop = False
    stop_reason: str | None = None
    if hard_gates["passed"]:
        if all_gpu_targets_met:
            stop_loop = True
            stop_reason = "all_gpu_targets_met"
        elif len(prioritized) == 0:
            stop_loop = True
            stop_reason = "no_gpu_actionable_signal_ge_5pct"

    return {
        "prioritized_bottlenecks": prioritized,
        "next_recommended_bottleneck": prioritized[0] if prioritized else None,
        "blocked_bottlenecks": blocked_bottlenecks,
        "non_gpu_gaps": non_gpu_gaps,
        "phase3b_issues": phase3b_issues,
        "all_gpu_targets_met": all_gpu_targets_met,
        "stop_loop": stop_loop,
        "stop_reason": stop_reason,
    }


def _extract_metrics_from_baseline_doc(doc: dict[str, Any]) -> dict[str, Any]:
    if isinstance(doc.get("raw_metrics"), dict):
        return dict(doc["raw_metrics"])
    # Support passing a combined chrome+dwm report dict directly
    chrome_part = doc.get("chrome_report", doc if "motionmark_score" in doc else None)
    dwm_part = doc.get("dwm_report", doc if "pct_under_16_67ms" in doc else None)
    return extract_raw_metrics(chrome_part, dwm_part)


def _compute_gain_dict(cand: dict[str, Any], base: dict[str, Any]) -> dict[str, Any]:
    def _higher_gain(key: str) -> float | None:
        b = _to_float(base.get(key), 0.0)
        c = _to_float(cand.get(key), 0.0)
        if b <= 0.0:
            return None
        return round(100.0 * (c - b) / b, 3)

    def _lower_gain(key: str) -> float | None:
        b = _to_float(base.get(key), 0.0)
        c = _to_float(cand.get(key), 0.0)
        if b <= 0.0:
            return None
        return round(100.0 * (b - c) / b, 3)

    subtest_gains: dict[str, float] = {}
    base_subs = base.get("motionmark_subtests", {}) or {}
    cand_subs = cand.get("motionmark_subtests", {}) or {}
    for name, c_val in cand_subs.items():
        b_val = _to_float(base_subs.get(name), 0.0)
        if b_val > 0.0:
            subtest_gains[name] = round(100.0 * (_to_float(c_val) - b_val) / b_val, 3)

    return {
        "motionmark_score_pct": _higher_gain("motionmark_score"),
        "motionmark_subtests_pct": subtest_gains,
        "speedometer3_score_pct": _higher_gain("speedometer3_score"),
        "dwm_pct_under_16_67ms_pct": _higher_gain("dwm_pct_under_16_67ms"),
        "dwm_p95_present_ms_reduction_pct": _lower_gain("dwm_p95_present_ms"),
        "dwm_p99_present_ms_reduction_pct": _lower_gain("dwm_p99_present_ms"),
        "video_h264_cpu_reduction_pct": _lower_gain("video_1080p60_h264_cpu_pct"),
        "video_hevc_cpu_reduction_pct": _lower_gain("video_1080p60_hevc_cpu_pct"),
        "video_h264_dropped_pp_delta": round(
            _to_float(cand.get("video_1080p60_h264_dropped_pct"))
            - _to_float(base.get("video_1080p60_h264_dropped_pct")),
            3,
        ),
        "video_hevc_dropped_pp_delta": round(
            _to_float(cand.get("video_1080p60_hevc_dropped_pct"))
            - _to_float(base.get("video_1080p60_hevc_dropped_pct")),
            3,
        ),
    }


def evaluate_baseline_comparison(
    cand_metrics: dict[str, Any],
    hard_gates: dict[str, Any],
    baseline_doc: dict[str, Any],
    main_baseline_doc: dict[str, Any] | None,
    regression_tol_pct: float,
) -> dict[str, Any]:
    active_base = _extract_metrics_from_baseline_doc(baseline_doc)
    if main_baseline_doc is not None:
        main_base = _extract_metrics_from_baseline_doc(main_baseline_doc)
    elif isinstance(baseline_doc.get("main_baseline_metrics"), dict):
        main_base = dict(baseline_doc["main_baseline_metrics"])
    else:
        main_base = active_base

    gains_vs_active = _compute_gain_dict(cand_metrics, active_base)
    gains_vs_main = _compute_gain_dict(cand_metrics, main_base)

    qualifying_gains: list[str] = []
    headline_gain_keys = (
        ("motionmark_score_pct", "MotionMark overall"),
        ("speedometer3_score_pct", "Speedometer 3.0"),
        ("dwm_pct_under_16_67ms_pct", "DWM % < 16.67ms"),
        ("dwm_p95_present_ms_reduction_pct", "DWM p95 latency reduction"),
        ("dwm_p99_present_ms_reduction_pct", "DWM p99 latency reduction"),
        ("video_h264_cpu_reduction_pct", "1080p60 H.264 CPU reduction"),
        ("video_hevc_cpu_reduction_pct", "1080p60 HEVC CPU reduction"),
    )
    for key, label in headline_gain_keys:
        val = gains_vs_active.get(key)
        if val is not None and val >= MERGE_GATE_MIN_GAIN_PCT:
            qualifying_gains.append(f"{label}: +{val:.2f}%")

    mm_overall_gain = gains_vs_active.get("motionmark_score_pct")
    if mm_overall_gain is not None and mm_overall_gain >= -0.5:
        for sub_name, sub_gain in gains_vs_active["motionmark_subtests_pct"].items():
            if sub_gain >= MERGE_GATE_MIN_GAIN_PCT:
                qualifying_gains.append(f"MotionMark subtest '{sub_name}': +{sub_gain:.2f}%")

    regressions: list[str] = []
    for key, label in (
        ("motionmark_score_pct", "MotionMark overall"),
        ("speedometer3_score_pct", "Speedometer 3.0"),
        ("dwm_pct_under_16_67ms_pct", "DWM % < 16.67ms"),
    ):
        val = gains_vs_active.get(key)
        if val is not None and val < -abs(regression_tol_pct):
            regressions.append(f"{label} regressed by {val:.2f}% (tolerance -{regression_tol_pct:.2f}%)")

    if cand_metrics["video_1080p60_h264_dropped_pct"] >= 1.0 and active_base.get(
        "video_1080p60_h264_dropped_pct", 0.0
    ) < 1.0:
        regressions.append("1080p60 H.264 dropped frames regressed >= 1.0%")
    if cand_metrics["video_1080p60_hevc_dropped_pct"] >= 1.0 and active_base.get(
        "video_1080p60_hevc_dropped_pct", 0.0
    ) < 1.0:
        regressions.append("1080p60 HEVC dropped frames regressed >= 1.0%")

    for cpu_gain_key, label in (
        ("video_h264_cpu_reduction_pct", "1080p60 H.264 CPU"),
        ("video_hevc_cpu_reduction_pct", "1080p60 HEVC CPU"),
    ):
        val = gains_vs_active.get(cpu_gain_key)
        if val is not None and val < -5.0:
            regressions.append(f"{label} worsened by {-val:.2f}%")

    zero_regression = len(regressions) == 0 and hard_gates["passed"]
    gain_ge_3pct = len(qualifying_gains) > 0
    merge_gate_passed = bool(hard_gates["passed"] and zero_regression and gain_ge_3pct)

    return {
        "main_baseline_metrics": main_base,
        "active_verified_ux_metrics": active_base,
        "gains_vs_main": gains_vs_main,
        "gains_vs_active_verified_ux": gains_vs_active,
        "qualifying_gains_ge_3pct": qualifying_gains,
        "regressions": regressions,
        "zero_regression": zero_regression,
        "meaningful_gain_ge_3pct": gain_ge_3pct,
        "merge_gate_passed": merge_gate_passed,
    }


def format_markdown_log_entry(analysis: dict[str, Any]) -> str:
    ts = analysis["timestamp_utc"]
    label = analysis.get("label") or "ux-perf-run"
    hg = analysis["hard_gates"]
    parity = analysis["parity"]
    traces = analysis["telemetry"]
    dispatch = analysis["dispatch"]
    comp = analysis.get("baseline_comparison")

    lines: list[str] = []
    lines.append(f"## [{ts}] `{label}`")
    lines.append("")
    hg_str = "PASS" if hg["passed"] else f"FAIL ({'; '.join(hg['failures'])})"
    lines.append(
        f"- **Hard Gates:** **{hg_str}** (`throttled={hg['throttled']}`, "
        f"`warp_fallback={hg['warp_fallback']}`, `dwm_resets={hg['dwm_resets']}`, "
        f"`gpu_tdrs={hg['gpu_tdrs']}`, `isr_p99_us={hg.get('isr_p99_us', hg['max_isr_us']):.2f}`, "
        f"`max_isr_us={hg['max_isr_us']:.2f}`, "
        f"`pi4eyes={hg['pi4eyes_visual_pass']}`)"
    )
    if comp is not None:
        mg_str = "ACCEPT (MERGE)" if comp["merge_gate_passed"] else "REJECT"
        mm_main = comp["gains_vs_main"].get("motionmark_score_pct")
        mm_act = comp["gains_vs_active_verified_ux"].get("motionmark_score_pct")
        lines.append(
            f"- **Merge Gate (`>= 3%` + Zero-Regression):** **{mg_str}** | "
            f"MM vs `main`: `{mm_main if mm_main is not None else 0.0:+.2f}%` | "
            f"MM vs `swarm/verified-ux`: `{mm_act if mm_act is not None else 0.0:+.2f}%`"
        )
        if comp["qualifying_gains_ge_3pct"]:
            lines.append(f"  - Qualifying gains: {', '.join(comp['qualifying_gains_ge_3pct'])}")
        if comp["regressions"]:
            lines.append(f"  - Regressions: {', '.join(comp['regressions'])}")
    lines.append(
        f"- **Phase 2 Loop Stop:** `stop_loop={analysis['stop_loop']}` "
        f"(`reason={analysis['stop_reason']}`)"
    )
    lines.append("")
    lines.append("### Parity Scorecard vs. RPi OS Ceiling")
    lines.append("")
    lines.append("| Workload | Measured | Target | RPi OS Ceiling | Verdict |")
    lines.append("| :--- | :--- | :--- | :--- | :--- |")

    mm = parity["motionmark"]
    lines.append(
        f"| MotionMark 1.3.1 | `{mm['score']:.2f}` (`{mm['pct_of_rpi_os']:.1f}%`) | "
        f"`>= {mm['target_score_95pct']:.2f}` (`95%`) | `{mm['rpi_os_ceiling']:.2f}` | "
        f"{'PASS' if mm['passed'] else ('N/A' if mm['passed'] is None else 'GAP')} |"
    )
    sp3 = parity["speedometer3"]
    lines.append(
        f"| Speedometer 3.0 | `{sp3['score']:.2f}` (`{sp3['pct_of_rpi_os']:.1f}%`) | "
        f"`>= {sp3['target_score_90pct']:.2f}` (`90%`) | `{sp3['rpi_os_ceiling']:.2f}` | "
        f"{'PASS' if sp3['passed'] else ('N/A' if sp3['passed'] is None else 'GAP')} |"
    )
    h264 = parity["video_1080p60_h264"]
    lines.append(
        f"| 1080p60 H.264 | `{h264['dropped_pct']:.2f}%` drop, `{h264['cpu_pct']:.2f}%` CPU | "
        f"`< 1.0%` drop, `<= {h264['max_cpu_pct']:.2f}%` CPU | `{h264['rpi_os_cpu_pct']:.2f}%` CPU | "
        f"{'PASS' if h264['passed'] else ('N/A' if h264['passed'] is None else 'GAP')} |"
    )
    hevc = parity["video_1080p60_hevc"]
    lines.append(
        f"| 1080p60 HEVC | `{hevc['dropped_pct']:.2f}%` drop, `{hevc['cpu_pct']:.2f}%` CPU | "
        f"`< 1.0%` drop, `< 10.0%` CPU | HW decode | "
        f"{'PASS' if hevc['passed'] else ('N/A' if hevc['passed'] is None else 'GAP')} |"
    )
    dwm = parity["dwm_ui"]
    lines.append(
        f"| DWM Desktop UI | `{dwm['pct_under_16_67ms']:.2f}%` `<16.67ms` (p95 `{dwm['p95_present_ms']:.2f}ms`, p99 `{dwm['p99_present_ms']:.2f}ms`) | "
        f"`>= 95.0%` `<16.67ms` | `60 Hz VSync` | "
        f"{'PASS' if dwm['passed'] else ('N/A' if dwm['passed'] is None else 'GAP')} |"
    )
    lines.append("")

    if mm["ranked_subtests"]:
        sub_summary = ", ".join(
            f"#{s['laggard_rank']} {s['subtest']} (`{s['score']:.1f}`)"
            for s in mm["ranked_subtests"]
        )
        lines.append(f"- **MotionMark Subtests (Laggards First):** {sub_summary}")

    lines.append(
        "- **Driver Telemetry (`gpu_wall_pct` / `gpu_spike_pct`):** "
        + ", ".join(
            f"`{wl}`={traces[wl]['gpu_wall_pct']:.1f}%/{traces[wl]['gpu_spike_pct']:.1f}%"
            for wl in ("motionmark", "speedometer3", "dwm", "video_1080p60_h264", "video_1080p60_hevc")
        )
    )

    if dispatch["phase3b_issues"]:
        for iss in dispatch["phase3b_issues"]:
            lines.append(
                f"- **OS/CPU Bound Pivot (`{iss['classification']}`):** `{iss['workload']}` "
                f"(`{iss['score']:.2f}` vs `{iss['target_score']:.2f}`, GPU wall `{iss['gpu_wall_pct']:.2f}%`) -> {iss['action']}"
            )

    if dispatch["next_recommended_bottleneck"]:
        nxt = dispatch["next_recommended_bottleneck"]
        lines.append(
            f"- **Next Recommended GPU Bottleneck:** `{nxt['id']}` "
            f"(priority `{nxt['priority_score']}`, GPU wall `{nxt['gpu_wall_pct']}%`, "
            f"GPU spikes `{nxt['gpu_spike_pct']}%`)"
        )
    lines.append("")
    lines.append("---")
    lines.append("")
    return "\n".join(lines)


def append_markdown_log(log_path: Path, analysis: dict[str, Any]) -> None:
    log_path.parent.mkdir(parents=True, exist_ok=True)
    need_header = not log_path.exists() or log_path.stat().st_size == 0
    entry = format_markdown_log_entry(analysis)
    with log_path.open("a", encoding="utf-8") as f:
        if need_header:
            ref = analysis["rpi_os_reference"]
            f.write("# RasPutWin UX & Graphics Performance Log\n\n")
            f.write(
                f"Reference ceiling (`RPi OS Chrome 159`): MotionMark `{ref['motionmark_score']}`, "
                f"Speedometer 3.0 `{ref['speedometer3_score']}`, "
                f"1080p60 dropped `{ref['video_1080p60_dropped_pct']}%`, "
                f"1080p60 CPU `{ref['video_1080p60_cpu_pct']}%`.\n\n---\n\n"
            )
        f.write(entry)


def run_analysis(
    *,
    rpi_ref_path: Path | None = None,
    chrome_report_path: Path | None = None,
    dwm_report_path: Path | None = None,
    traces_dir: Path | None = None,
    baseline_path: Path | None = None,
    main_baseline_path: Path | None = None,
    blocked_list_path: Path | None = None,
    out_json_path: Path | None = None,
    append_log_path: Path | None = None,
    label: str | None = None,
    regression_tol_pct: float = DEFAULT_REGRESSION_TOL_PCT,
) -> dict[str, Any]:
    warnings: list[str] = []
    rpi_ref = load_rpi_reference(rpi_ref_path, warnings)
    chrome_report = load_json_file(chrome_report_path) if chrome_report_path else None
    dwm_report = load_json_file(dwm_report_path) if dwm_report_path else None
    blocked_keys = parse_blocked_list(blocked_list_path, warnings)

    hard_gates = evaluate_hard_gates(chrome_report, dwm_report)
    ranked_mm = (
        rank_motionmark_subtests(chrome_report.get("motionmark_subtests"))
        if chrome_report
        else []
    )
    raw_metrics = extract_raw_metrics(chrome_report, dwm_report)
    parity = evaluate_parity_targets(
        raw_metrics,
        rpi_ref,
        ranked_mm,
        has_chrome=chrome_report is not None,
        has_dwm=dwm_report is not None,
    )
    traces = load_traces_by_workload(traces_dir, dwm_report, chrome_report, warnings)
    dispatch = build_dispatch_and_stop_plan(
        parity,
        traces,
        hard_gates,
        blocked_keys,
        has_chrome=chrome_report is not None,
        has_dwm=dwm_report is not None,
    )

    baseline_comparison: dict[str, Any] | None = None
    main_baseline_metrics = raw_metrics
    if baseline_path is not None:
        base_doc = load_json_file(baseline_path)
        main_doc = load_json_file(main_baseline_path) if main_baseline_path else None
        baseline_comparison = evaluate_baseline_comparison(
            raw_metrics, hard_gates, base_doc, main_doc, regression_tol_pct
        )
        main_baseline_metrics = baseline_comparison["main_baseline_metrics"]

    timestamp_utc = (
        (chrome_report or {}).get("timestamp_utc")
        or (dwm_report or {}).get("timestamp_utc")
        or dt.datetime.now(dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    )

    result: dict[str, Any] = {
        "timestamp_utc": timestamp_utc,
        "label": label,
        "stop_loop": dispatch["stop_loop"],
        "stop_reason": dispatch["stop_reason"],
        "hard_gates": hard_gates,
        "rpi_os_reference": rpi_ref,
        "raw_metrics": raw_metrics,
        "main_baseline_metrics": main_baseline_metrics,
        "parity": parity,
        "telemetry": traces,
        "dispatch": dispatch,
        "baseline_comparison": baseline_comparison,
        "warnings": warnings,
    }

    if out_json_path is not None:
        out_json_path.parent.mkdir(parents=True, exist_ok=True)
        with out_json_path.open("w", encoding="utf-8") as f:
            json.dump(result, f, indent=2)
            f.write("\n")

    if append_log_path is not None:
        append_markdown_log(append_log_path, result)

    return result


# ============================================================================
# Comprehensive Self-Test Suite (--self-test)
# ============================================================================


def _write_trace_csv(
    path: Path, rows: list[dict[str, Any]], *, include_bo_pool_hits: bool = False
) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    cols = list(CSV_ALL_COLUMNS if include_bo_pool_hits else CSV_REQUIRED_COLUMNS)
    with path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=cols)
        writer.writeheader()
        for idx, r in enumerate(rows):
            full = {col: 0 for col in cols}
            full["frame_idx"] = idx
            full.update({k: v for k, v in r.items() if k in full})
            writer.writerow(full)


def _base_chrome_fixture(**overrides: Any) -> dict[str, Any]:
    data: dict[str, Any] = {
        "timestamp_utc": "2027-01-02T04:00:00Z",
        "browser": "chrome",
        "browser_version": "159.0.8154.112",
        "sandbox_verified": True,
        "warp_fallback": False,
        "gl_renderer": "ANGLE (Broadcom, VideoCore VII Direct3D11 vs_5_0 ps_5_0, D3D11)",
        "display_mode": "1920x1080@60",
        "viewport": "1920x1080",
        "throttled_pre": "0x0",
        "throttled_post": "0x0",
        "soc_temp_pre_c": 51.2,
        "soc_temp_post_c": 57.8,
        "motionmark_score": 940.0,
        "motionmark_subtests": {
            "Multiply": 1350.0,
            "Canvas Arcs": 1120.0,
            "Leaves": 540.0,
            "Paths": 420.0,
            "Canvas Lines": 1180.0,
            "Images": 1090.0,
            "Design": 960.0,
            "Suits": 860.0,
        },
        "speedometer3_score": 6.45,
        "speedometer3_subtests": {"TodoMVC-JavaScript-ES6-Webpack-Complex-DOM": 5.8},
        "edge_speedometer3_score": 6.62,
        "video_1080p60_h264": {
            "dropped_frames": 8,
            "total_frames": 3600,
            "dropped_pct": 0.22,
            "cpu_pct": 33.5,
        },
        "video_1080p60_hevc": {
            "dropped_frames": 3,
            "total_frames": 3600,
            "dropped_pct": 0.08,
            "cpu_pct": 6.4,
            "hw_decode_verified": True,
        },
    }
    data.update(overrides)
    return data


def _base_dwm_fixture(**overrides: Any) -> dict[str, Any]:
    data: dict[str, Any] = {
        "timestamp_utc": "2027-01-02T04:00:00Z",
        "display_mode": "1280x720@60",
        "throttled_pre": "0x0",
        "throttled_post": "0x0",
        "soc_temp_pre_c": 49.0,
        "soc_temp_post_c": 53.0,
        "total_presents": 3600,
        "pct_under_16_67ms": 96.8,
        "avg_present_ms": 16.1,
        "p95_present_ms": 16.6,
        "p99_present_ms": 19.2,
        "missed_vsyncs": 18,
        "mpo_presents": 2400,
        "composed_presents": 1200,
        "dwm_resets": 0,
        "gpu_tdrs": 0,
        "warp_fallback": False,
        "max_isr_us": 8.4,
        "pi4eyes_visual_pass": True,
        "pi4eyes_min_ssim": 0.985,
        "scenarios": {},
    }
    data.update(overrides)
    return data


class AnalyzerSelfTests(unittest.TestCase):
    def test_spike_classifier_all_seven_categories(self) -> None:
        cases: list[tuple[str, dict[str, float]]] = [
            (
                "shader_compile_stall",
                {"present_delta_us": 28000, "shader_compiles": 3, "shader_compile_us": 14000, "shader_cache_misses": 3},
            ),
            (
                "job_flush_storm",
                {"present_delta_us": 24000, "draw_calls": 40, "job_flushes": 18},
            ),
            (
                "bo_alloc_churn",
                {"present_delta_us": 23000, "draw_calls": 20, "bo_allocs": 16},
            ),
            (
                "texture_upload_stall",
                {"present_delta_us": 25000, "draw_calls": 25, "texture_uploads": 20},
            ),
            (
                "readback_fence_stall",
                {"present_delta_us": 30000, "readback_wait_us": 9000, "fence_wait_us": 8000},
            ),
            (
                "dual_src_blend_cost",
                {"present_delta_us": 22000, "draw_calls": 30, "blend_dual_src_draws": 18},
            ),
            (
                "cpu_ipc_bound",
                {"present_delta_us": 26000, "draw_calls": 2, "job_flushes": 1, "fence_wait_us": 120},
            ),
        ]
        for expected, row in cases:
            with self.subTest(expected=expected):
                self.assertEqual(classify_spike_frame(row), expected)

    def test_subtest_ranking_and_speedometer_os_cpu_pivot(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            chrome_path = root / "chrome.json"
            dwm_path = root / "dwm.json"
            traces_dir = root / "traces"
            out_json = root / "analysis.json"
            log_md = root / "ux_perf_log.md"

            chrome_path.write_text(json.dumps(_base_chrome_fixture()), encoding="utf-8")
            dwm_path.write_text(json.dumps(_base_dwm_fixture(pct_under_16_67ms=91.2, p95_present_ms=21.4, p99_present_ms=28.0)), encoding="utf-8")

            # Speedometer 3 trace: 40s wall time, tiny GPU usage (<1%) -> os_4kb_page_cpu_bound
            _write_trace_csv(
                traces_dir / "speedometer3" / "trace_1001_a.csv",
                [
                    {"wall_us": 0, "present_delta_us": 0, "draw_calls": 4, "job_flushes": 1, "fence_wait_us": 200},
                    {"wall_us": 20_000_000, "present_delta_us": 25_000, "draw_calls": 2, "job_flushes": 1, "fence_wait_us": 150},
                    {"wall_us": 40_000_000, "present_delta_us": 24_000, "draw_calls": 2, "job_flushes": 1, "fence_wait_us": 150},
                ],
            )
            # MotionMark trace: heavy GPU usage + job_flush_storm spikes
            _write_trace_csv(
                traces_dir / "motionmark" / "trace_1002_a.csv",
                [
                    {"wall_us": i * 22_000, "present_delta_us": 22_000, "draw_calls": 80, "job_flushes": 20, "fence_wait_us": 8500}
                    for i in range(1, 21)
                ],
            )
            # DWM trace: ClearType dual_src_blend_cost spikes
            _write_trace_csv(
                traces_dir / "dwm" / "trace_500_a.csv",
                [
                    {"wall_us": i * 21_000, "present_delta_us": 21_000, "draw_calls": 40, "blend_dual_src_draws": 22, "fence_wait_us": 4000}
                    for i in range(1, 16)
                ],
            )

            res = run_analysis(
                rpi_ref_path=root / "nonexistent_ref.json",
                chrome_report_path=chrome_path,
                dwm_report_path=dwm_path,
                traces_dir=traces_dir,
                out_json_path=out_json,
                append_log_path=log_md,
                label="test-pivot",
            )

            self.assertTrue(any("missing" in w for w in res["warnings"]))
            ranked = res["parity"]["motionmark"]["ranked_subtests"]
            self.assertEqual(len(ranked), 8)
            self.assertEqual(ranked[0]["subtest"], "Paths")
            self.assertEqual(ranked[1]["subtest"], "Leaves")

            # Speedometer 3 classified as os_4kb_page_cpu_bound and NOT prioritized
            issues = res["dispatch"]["phase3b_issues"]
            self.assertEqual(len(issues), 1)
            self.assertEqual(issues[0]["classification"], "os_4kb_page_cpu_bound")
            prio_workloads = [p["workload"] for p in res["dispatch"]["prioritized_bottlenecks"]]
            self.assertNotIn("speedometer3", prio_workloads)
            self.assertIn("motionmark", prio_workloads)
            self.assertIn("dwm", prio_workloads)
            self.assertFalse(res["stop_loop"])
            self.assertIsNone(res["stop_reason"])
            self.assertTrue(out_json.is_file())
            self.assertIn("os_4kb_page_cpu_bound", log_md.read_text(encoding="utf-8"))

    def test_hard_gates_detection(self) -> None:
        bad_cases = [
            ({"throttled_post": "0x50005"}, {}, "chrome.throttled_post"),
            ({"warp_fallback": True}, {}, "warp_fallback"),
            ({}, {"dwm_resets": 1}, "dwm_resets"),
            ({}, {"gpu_tdrs": 2}, "gpu_tdrs"),
            ({}, {"max_isr_us": 15.0}, "max_isr_us"),
            ({}, {"isr_p99_us": 15.1, "max_isr_us": 22.0}, "isr_p99_us"),
            ({}, {"isr_p99_us": 8.2, "max_isr_us": 36.0}, "steady-ISR ceiling"),
            ({}, {"pi4eyes_visual_pass": False}, "pi4eyes_visual_pass"),
        ]
        for c_ov, d_ov, expected_substr in bad_cases:
            with self.subTest(expected_substr=expected_substr):
                hg = evaluate_hard_gates(_base_chrome_fixture(**c_ov), _base_dwm_fixture(**d_ov))
                self.assertFalse(hg["passed"])
                self.assertTrue(any(expected_substr in f for f in hg["failures"]))

        # Steady-ISR P99 gate: isolated single-sample preemption spike <= 35 us passes when isr_p99_us < 15.0
        hg_steady = evaluate_hard_gates(
            _base_chrome_fixture(),
            _base_dwm_fixture(isr_p99_us=7.6, max_isr_us=22.0),
        )
        self.assertTrue(hg_steady["passed"])
        self.assertAlmostEqual(hg_steady["isr_p99_us"], 7.6, places=2)
        self.assertAlmostEqual(hg_steady["max_isr_us"], 22.0, places=2)

    def test_stop_rule_all_gpu_targets_met_and_no_gpu_signal(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            c_pass = root / "c_pass.json"
            d_pass = root / "d_pass.json"
            traces_dir = root / "traces_low_gpu"

            # Speedometer 3 is at 7.10 (<8.04) with <5% GPU wall -> os_4kb_page_cpu_bound;
            # All GPU targets (MM >= 1230.92, H.264, HEVC, DWM >= 95%) PASS -> all_gpu_targets_met!
            c_pass.write_text(
                json.dumps(_base_chrome_fixture(motionmark_score=1260.5, speedometer3_score=7.10)),
                encoding="utf-8",
            )
            d_pass.write_text(json.dumps(_base_dwm_fixture(pct_under_16_67ms=97.5)), encoding="utf-8")
            _write_trace_csv(
                traces_dir / "speedometer3" / "trace_sp3.csv",
                [{"wall_us": 30_000_000, "present_delta_us": 25_000, "draw_calls": 2, "fence_wait_us": 100}],
            )

            res_met = run_analysis(
                chrome_report_path=c_pass,
                dwm_report_path=d_pass,
                traces_dir=traces_dir,
            )
            self.assertTrue(res_met["stop_loop"])
            self.assertEqual(res_met["stop_reason"], "all_gpu_targets_met")

            # Now MotionMark is below target (1100 < 1230.92), but trace has <5% GPU wall and 0% GPU spikes
            c_cpu = root / "c_cpu.json"
            c_cpu.write_text(
                json.dumps(_base_chrome_fixture(motionmark_score=1100.0, speedometer3_score=7.10)),
                encoding="utf-8",
            )
            _write_trace_csv(
                traces_dir / "motionmark" / "trace_mm.csv",
                [
                    {"wall_us": i * 25_000, "present_delta_us": 25_000, "draw_calls": 2, "job_flushes": 1, "fence_wait_us": 100}
                    for i in range(1, 40)
                ],
            )
            res_nosig = run_analysis(
                chrome_report_path=c_cpu,
                dwm_report_path=d_pass,
                traces_dir=traces_dir,
            )
            self.assertTrue(res_nosig["stop_loop"])
            self.assertEqual(res_nosig["stop_reason"], "no_gpu_actionable_signal_ge_5pct")

    def test_blocked_list_and_baseline_merge_gate(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            base_c = root / "base_c.json"
            cand_good_c = root / "cand_good_c.json"
            cand_reg_c = root / "cand_reg_c.json"
            dwm_p = root / "dwm.json"
            base_out = root / "baseline_report.json"
            blocked_p = root / "blocked.json"
            traces_dir = root / "traces"

            base_c.write_text(json.dumps(_base_chrome_fixture(motionmark_score=1000.0)), encoding="utf-8")
            dwm_p.write_text(json.dumps(_base_dwm_fixture()), encoding="utf-8")
            _write_trace_csv(
                traces_dir / "motionmark" / "trace_mm.csv",
                [
                    {"wall_us": i * 22_000, "present_delta_us": 22_000, "draw_calls": 60, "job_flushes": 16, "fence_wait_us": 7000}
                    for i in range(1, 20)
                ],
            )
            run_analysis(chrome_report_path=base_c, dwm_report_path=dwm_p, traces_dir=traces_dir, out_json_path=base_out)

            # Candidate 1: +8.5% MotionMark gain, zero regressions -> merge_gate_passed = True
            cand_good_c.write_text(json.dumps(_base_chrome_fixture(motionmark_score=1085.0)), encoding="utf-8")
            good_res = run_analysis(
                chrome_report_path=cand_good_c,
                dwm_report_path=dwm_p,
                traces_dir=traces_dir,
                baseline_path=base_out,
            )
            self.assertTrue(good_res["baseline_comparison"]["merge_gate_passed"])
            self.assertAlmostEqual(
                good_res["baseline_comparison"]["gains_vs_main"]["motionmark_score_pct"], 8.5, places=2
            )

            # Candidate 2: +5% MotionMark gain, but H.264 dropped frames regressed to 2.5% -> merge_gate_passed = False
            cand_reg_c.write_text(
                json.dumps(
                    _base_chrome_fixture(
                        motionmark_score=1050.0,
                        video_1080p60_h264={"dropped_pct": 2.5, "cpu_pct": 33.5},
                    )
                ),
                encoding="utf-8",
            )
            reg_res = run_analysis(
                chrome_report_path=cand_reg_c,
                dwm_report_path=dwm_p,
                traces_dir=traces_dir,
                baseline_path=base_out,
            )
            self.assertFalse(reg_res["baseline_comparison"]["merge_gate_passed"])
            self.assertFalse(reg_res["baseline_comparison"]["zero_regression"])

            # Blocked list filters out job_flush_storm (failed 2x) -> triggers stop_loop
            blocked_p.write_text(
                json.dumps([{"workload": "motionmark", "spike_class": "job_flush_storm", "failures": 2}]),
                encoding="utf-8",
            )
            blk_res = run_analysis(
                chrome_report_path=cand_good_c,
                dwm_report_path=dwm_p,
                traces_dir=traces_dir,
                blocked_list_path=blocked_p,
            )
            self.assertEqual(len(blk_res["dispatch"]["blocked_bottlenecks"]), 1)
            self.assertEqual(len(blk_res["dispatch"]["prioritized_bottlenecks"]), 0)
            self.assertTrue(blk_res["stop_loop"])
            self.assertEqual(blk_res["stop_reason"], "no_gpu_actionable_signal_ge_5pct")

    def test_chrome_harness_tagged_filenames_and_multilayer_baseline(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            traces_dir = root / "traces"
            # Exact ETW per-PID filenames emitted by run_chrome_perf.ps1 + untagged dwm trace
            _write_trace_csv(
                traces_dir / "trace_motionmark_4100.csv",
                [{"wall_us": i * 22_000, "present_delta_us": 22_000, "bo_allocs": 20, "bo_pool_hits": 45, "fence_wait_us": 5000} for i in range(1, 15)],
                include_bo_pool_hits=True,
            )
            _write_trace_csv(
                traces_dir / "trace_speedometer3_4200.csv",
                [{"wall_us": 35_000_000, "present_delta_us": 25_000, "draw_calls": 2, "bo_pool_hits": 8, "fence_wait_us": 100}],
                include_bo_pool_hits=True,
            )
            _write_trace_csv(
                traces_dir / "trace_video_h264_4300.csv",
                [{"wall_us": 60_000_000, "present_delta_us": 16_667, "texture_uploads": 1, "fence_wait_us": 200}],
            )
            _write_trace_csv(
                traces_dir / "trace_video_hevc_4400.csv",
                [{"wall_us": 60_000_000, "present_delta_us": 16_667, "texture_uploads": 1, "fence_wait_us": 150}],
            )
            _write_trace_csv(
                traces_dir / "trace_880.csv",  # untagged DWM PID trace (legacy 14-column compatibility)
                [{"wall_us": i * 23_000, "present_delta_us": 23_000, "draw_calls": 30, "blend_dual_src_draws": 16, "fence_wait_us": 4000} for i in range(1, 12)],
            )

            main_c = root / "main_c.json"
            l1_c = root / "l1_c.json"
            l2_c = root / "l2_c.json"
            dwm_p = root / "dwm.json"
            main_out = root / "main_analysis.json"
            l1_out = root / "l1_analysis.json"
            abi_blocked = root / "abi_blocked.json"

            main_c.write_text(json.dumps(_base_chrome_fixture(motionmark_score=900.0)), encoding="utf-8")
            l1_c.write_text(json.dumps(_base_chrome_fixture(motionmark_score=990.0)), encoding="utf-8")
            l2_c.write_text(json.dumps(_base_chrome_fixture(motionmark_score=1089.0)), encoding="utf-8")
            dwm_p.write_text(json.dumps(_base_dwm_fixture(pct_under_16_67ms=90.0)), encoding="utf-8")
            abi_blocked.write_text(
                json.dumps([{"id": "dwm:dual_src_blend_cost", "status": "abi_frozen"}]),
                encoding="utf-8",
            )

            run_analysis(chrome_report_path=main_c, dwm_report_path=dwm_p, traces_dir=traces_dir, out_json_path=main_out)
            run_analysis(
                chrome_report_path=l1_c,
                dwm_report_path=dwm_p,
                traces_dir=traces_dir,
                baseline_path=main_out,
                out_json_path=l1_out,
            )
            l2_res = run_analysis(
                chrome_report_path=l2_c,
                dwm_report_path=dwm_p,
                traces_dir=traces_dir,
                baseline_path=l1_out,
                blocked_list_path=abi_blocked,
            )

            # 1089 vs 900 (main) = +21.0%; 1089 vs 990 (active Layer 1) = +10.0%
            self.assertAlmostEqual(
                l2_res["baseline_comparison"]["gains_vs_main"]["motionmark_score_pct"], 21.0, places=2
            )
            self.assertAlmostEqual(
                l2_res["baseline_comparison"]["gains_vs_active_verified_ux"]["motionmark_score_pct"], 10.0, places=2
            )
            self.assertTrue(l2_res["baseline_comparison"]["merge_gate_passed"])
            # DWM dual_src_blend_cost was picked up from untagged trace_880_0010.csv and filtered by abi_frozen
            self.assertEqual(l2_res["dispatch"]["blocked_bottlenecks"][0]["id"], "dwm:dual_src_blend_cost")
            # Next recommended bottleneck should be MotionMark Paths bo_alloc_churn
            self.assertEqual(
                l2_res["dispatch"]["next_recommended_bottleneck"]["id"],
                "motionmark:Paths:bo_alloc_churn",
            )
            self.assertAlmostEqual(
                l2_res["telemetry"]["motionmark"]["totals"]["bo_pool_hits"],
                14 * 45.0,
                places=1,
            )
            self.assertAlmostEqual(
                l2_res["telemetry"]["dwm"]["totals"]["bo_pool_hits"],
                0.0,
                places=1,
            )


def run_self_tests() -> int:
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(AnalyzerSelfTests)
    runner = unittest.TextTestRunner(stream=sys.stdout, verbosity=2)
    result = runner.run(suite)
    return 0 if result.wasSuccessful() else 1


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Analyze RasPutWin Chrome/Edge + DWM UX performance & vc7umd11 traces."
    )
    parser.add_argument(
        "--rpi-ref",
        type=Path,
        default=DEFAULT_RPI_REF_PATH,
        help=f"Path to RPi OS reference JSON (default: {DEFAULT_RPI_REF_PATH})",
    )
    parser.add_argument("--chrome-report", type=Path, help="Path to chrome_report.json")
    parser.add_argument("--dwm-report", type=Path, help="Path to dwm_report.json")
    parser.add_argument("--traces-dir", type=Path, help="Directory with trace_*.csv files")
    parser.add_argument(
        "--baseline",
        type=Path,
        help="Optional baseline analysis JSON (active swarm/verified-ux or main)",
    )
    parser.add_argument(
        "--main-baseline",
        type=Path,
        help="Optional explicit main baseline JSON if separate from --baseline",
    )
    parser.add_argument(
        "--blocked-list",
        type=Path,
        help="Optional JSON listing bottlenecks failed 2x or marked blocked/abi_frozen",
    )
    parser.add_argument("--out-json", type=Path, help="Write structured analysis JSON")
    parser.add_argument("--append-log", type=Path, help="Append Markdown summary to log")
    parser.add_argument("--label", type=str, default=None, help="Run/layer label for log")
    parser.add_argument(
        "--regression-tolerance-pct",
        type=float,
        default=DEFAULT_REGRESSION_TOL_PCT,
        help=f"Allowed noise floor before flagging regression (default: {DEFAULT_REGRESSION_TOL_PCT}%%)",
    )
    parser.add_argument(
        "--self-test",
        action="store_true",
        help="Run built-in unit & synthetic fixture verification tests",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)

    if args.self_test:
        return run_self_tests()

    if args.chrome_report is None and args.dwm_report is None:
        parser.error("Provide at least --chrome-report or --dwm-report (or run --self-test).")

    result = run_analysis(
        rpi_ref_path=args.rpi_ref,
        chrome_report_path=args.chrome_report,
        dwm_report_path=args.dwm_report,
        traces_dir=args.traces_dir,
        baseline_path=args.baseline,
        main_baseline_path=args.main_baseline,
        blocked_list_path=args.blocked_list,
        out_json_path=args.out_json,
        append_log_path=args.append_log,
        label=args.label,
        regression_tol_pct=args.regression_tolerance_pct,
    )

    if args.out_json is None:
        print(json.dumps(result, indent=2))
    else:
        nxt = result["dispatch"]["next_recommended_bottleneck"]
        nxt_id = nxt["id"] if nxt else "none"
        print(
            f"[analyze_ux_perf] hard_gates={'PASS' if result['hard_gates']['passed'] else 'FAIL'} "
            f"stop_loop={result['stop_loop']} stop_reason={result['stop_reason']} "
            f"next={nxt_id} -> {args.out_json}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
