#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""End-to-end PRF1 binary performance trace analyzer for TB376FC.

Parses `.prf1` binary captures pulled via USB DebugLog (CMD_PERF_CTRL 0x8E /
CMD_PERF_PULL 0x8F) from `drivers/common/Tb376fcPerfTrace.{h,c}` and emits:
  - Structured JSON summary (per-scenario & overall FPS, P50/P90/P95/P99/P99.9,
    1% Low FPS, >8.33/16.67/33.33/50/100 ms jank counts, GPU/KMD/WUS/DPU/Touch
    stage latencies, CPU OPP transitions, RenderPass GMEM/SYSMEM stats,
    slowest 30 frames breakdown, and automatic stall root-cause classification,
    excluding idle/screen-off pauses)
  - Per-frame CSV table (`--csv-out`)
  - Perfetto / Chrome Trace Event JSON (`--perfetto-out`)
  - Human-readable Markdown report (`--markdown-out`)
"""
from __future__ import annotations

import argparse
from bisect import bisect_left
from collections import Counter, defaultdict
import csv
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import struct
import sys
import tempfile
from typing import Any

sys.dont_write_bytecode = True

# Locked PRF1 binary ABI constants (drivers/common/Tb376fcPerfTrace.h)
PRF1_MAGIC = 0x50524631
PRF1_VERSION = 1
PRF1_HEADER_BYTES = 64
PRF1_EVENT_BYTES = 32
PRF1_HEADER_STRUCT = struct.Struct("<8I3Q2I")
PRF1_EVENT_STRUCT = struct.Struct("<QI2H2IQ")

HDR_FLAG_ENABLED = 1 << 0
HDR_FLAG_ALLOCATED = 1 << 1
HDR_FLAG_WRAPPED = 1 << 2
HDR_FLAG_BOOT_ARG = 1 << 3

FLAG_IRQ_CTX = 0x0010
FLAG_GPU_CLK = 0x0020
FLAG_END = 0x0040
FLAG_BEGIN = 0x0080

RP_FLAG_GMEM = 0x0100
RP_FLAG_SYSMEM = 0x0200
RP_FLAG_LOAD = 0x0400
RP_FLAG_STORE = 0x0800
RP_FLAG_AGGREGATED = 0x1000

EVT_TOUCH_REPORT = 1
EVT_HID_DISPATCH = 2
EVT_METAL_COMMIT = 3
EVT_METAL_WUS_WAIT = 4
EVT_M2V_ENCODE_DONE = 5
EVT_KMD_SUBMIT_ENTER = 6
EVT_KMD_LOCK_ACQUIRED = 7
EVT_KMD_RB_WRITE = 8
EVT_GPU_EXEC_SPAN = 9
EVT_FENCE_IRQ = 10
EVT_DPU_VALIDATE = 11
EVT_DPU_FLIP_SUBMIT = 12
EVT_DPU_LATCH = 13
EVT_CPU_FREQ_CHANGE = 14
EVT_RENDER_PASS_STATS = 15
EVT_SCENARIO_MARKER = 16

EVENT_TYPE_NAMES: dict[int, str] = {
    EVT_TOUCH_REPORT: "TOUCH_REPORT",
    EVT_HID_DISPATCH: "HID_DISPATCH",
    EVT_METAL_COMMIT: "METAL_COMMIT",
    EVT_METAL_WUS_WAIT: "METAL_WUS_WAIT",
    EVT_M2V_ENCODE_DONE: "M2V_ENCODE_DONE",
    EVT_KMD_SUBMIT_ENTER: "KMD_SUBMIT_ENTER",
    EVT_KMD_LOCK_ACQUIRED: "KMD_LOCK_ACQUIRED",
    EVT_KMD_RB_WRITE: "KMD_RB_WRITE",
    EVT_GPU_EXEC_SPAN: "GPU_EXEC_SPAN",
    EVT_FENCE_IRQ: "FENCE_IRQ",
    EVT_DPU_VALIDATE: "DPU_VALIDATE",
    EVT_DPU_FLIP_SUBMIT: "DPU_FLIP_SUBMIT",
    EVT_DPU_LATCH: "DPU_LATCH",
    EVT_CPU_FREQ_CHANGE: "CPU_FREQ_CHANGE",
    EVT_RENDER_PASS_STATS: "RENDER_PASS_STATS",
    EVT_SCENARIO_MARKER: "SCENARIO_MARKER",
}

USER_EVENT_TYPES: tuple[tuple[int, str], ...] = (
    (EVT_HID_DISPATCH, "HID_DISPATCH"),
    (EVT_METAL_COMMIT, "METAL_COMMIT"),
    (EVT_METAL_WUS_WAIT, "METAL_WUS_WAIT"),
    (EVT_M2V_ENCODE_DONE, "M2V_ENCODE_DONE"),
    (EVT_RENDER_PASS_STATS, "RENDER_PASS_STATS"),
)

SCENARIO_NAMES: dict[int, str] = {
    0: "UNSCOPED",
    1: "HOME_SWIPE",
    2: "CONTROL_CENTER",
    3: "TODAY_VIEW",
    4: "MULTITASK_SWITCH",
    5: "VERTICAL_SCROLL",
    6: "PINCH_PAN",
}

SCENARIO_PHASE_INSTANT = 0
SCENARIO_PHASE_START = 1
SCENARIO_PHASE_STOP = 2

DEFAULT_IDLE_GAP_MS = 500.0
ACTIVE_FREEZE_THRESHOLD_MS = 500.0
DEFAULT_MIN_FRAMES = 10
DEFAULT_TOUCH_IDLE_GAP_MS = 200.0
DEFAULT_TOUCH_IDLE_QUIET_MS = 350.0
DEFAULT_ACTIVE_TOUCH_TAIL_MS = 250.0
DEFAULT_ACTIVE_GESTURE_TAIL_MS = 150.0
DEFAULT_INTER_GESTURE_REST_MS = 40.0
SCHEMA_VERSION = 1


@dataclass(frozen=True)
class PerfHeader:
    magic: int
    version: int
    header_bytes: int
    event_bytes: int
    timebase_hz: int
    gpu_clk_hz: int
    ring_cap: int
    count: int
    total_written: int
    dropped: int
    start_seq: int
    flags: int
    reserved: int


@dataclass(frozen=True)
class PerfEvent:
    seq: int
    ts_ticks: int
    ts_ms: float
    pid: int
    ev_type: int
    cpu_flags: int
    arg0: int
    arg1: int
    aux: int


@dataclass
class FrameRecord:
    frame_idx: int
    scenario_id: int
    scenario_name: str
    latch_ts_ms: float
    frame_time_ms: float
    fps_inst: float
    gpu_exec_ms: float
    kmd_queue_wait_ms: float
    kmd_sw_wait_ms: float
    gpu_rb_queue_wait_ms: float
    kmd_lock_wait_ms: float
    wus_wait_ms: float
    m2v_encode_ms: float
    hid_to_metal_ms: float
    fence_irq_delay_ms: float
    dpu_latch_wait_ms: float
    touch_to_latch_ms: float
    prev_latch_to_kmd_ms: float
    irq_to_flip_ms: float
    cb_count: int
    active_touch: bool
    active_gesture: bool
    active_freeze: bool
    fence_id: int
    surface_id: int
    root_cause: str
    root_cause_detail: str


def scenario_name_for(scenario_id: int) -> str:
    return SCENARIO_NAMES.get(scenario_id, f"SCENARIO_{scenario_id}")


def parse_prf1_bytes(data: bytes, *, allow_truncated: bool = False) -> tuple[PerfHeader, list[PerfEvent]]:
    if len(data) < PRF1_HEADER_BYTES:
        raise ValueError(f"PRF1 trace too short: {len(data)} B < {PRF1_HEADER_BYTES} B header")

    fields = PRF1_HEADER_STRUCT.unpack_from(data, 0)
    hdr = PerfHeader(*fields)
    if hdr.magic != PRF1_MAGIC:
        raise ValueError(f"Invalid PRF1 magic: 0x{hdr.magic:08x} (expected 0x{PRF1_MAGIC:08x})")
    if hdr.version != PRF1_VERSION:
        raise ValueError(f"Unsupported PRF1 version: {hdr.version}")
    if hdr.header_bytes != PRF1_HEADER_BYTES or hdr.event_bytes != PRF1_EVENT_BYTES:
        raise ValueError(f"Unexpected PRF1 layout: header={hdr.header_bytes} event={hdr.event_bytes}")
    if hdr.timebase_hz == 0 or hdr.gpu_clk_hz == 0 or hdr.ring_cap == 0:
        raise ValueError("PRF1 header has zero clock frequency or ring capacity")
    if hdr.count > hdr.ring_cap:
        raise ValueError(f"PRF1 header count ({hdr.count}) exceeds ring capacity ({hdr.ring_cap})")

    expected_bytes = PRF1_HEADER_BYTES + hdr.count * PRF1_EVENT_BYTES
    avail_events = (len(data) - PRF1_HEADER_BYTES) // PRF1_EVENT_BYTES
    if len(data) < expected_bytes:
        if not allow_truncated:
            raise ValueError(
                f"PRF1 trace truncated: got {len(data)} B, expected {expected_bytes} B "
                f"({avail_events}/{hdr.count} events)"
            )
        read_count = min(hdr.count, avail_events)
    else:
        read_count = hdr.count

    ticks_to_ms = 1000.0 / float(hdr.timebase_hz)
    raw_events: list[PerfEvent] = []
    off = PRF1_HEADER_BYTES
    base_ts = 0
    if read_count > 0:
        first_ts = PRF1_EVENT_STRUCT.unpack_from(data, off)[0]
        base_ts = first_ts

    # First pass unpack, find minimum timestamp so relative ts_ms is always >= 0
    unpacked: list[tuple[int, int, int, int, int, int, int]] = []
    for i in range(read_count):
        ev = PRF1_EVENT_STRUCT.unpack_from(data, off)
        off += PRF1_EVENT_BYTES
        if ev[0] < base_ts:
            base_ts = ev[0]
        unpacked.append(ev)

    for i, (ts_ticks, pid, ev_type, cpu_flags, arg0, arg1, aux) in enumerate(unpacked):
        raw_events.append(
            PerfEvent(
                seq=hdr.start_seq + i,
                ts_ticks=ts_ticks,
                ts_ms=(ts_ticks - base_ts) * ticks_to_ms,
                pid=pid,
                ev_type=ev_type,
                cpu_flags=cpu_flags,
                arg0=arg0,
                arg1=arg1,
                aux=aux,
            )
        )

    # Multi-CPU lock acquisitions can reorder adjacent timestamps by a few us; sort stably.
    raw_events.sort(key=lambda e: (e.ts_ticks, e.seq))
    return hdr, raw_events


def _percentile(sorted_vals: list[float], pct: float) -> float:
    if not sorted_vals:
        return 0.0
    if len(sorted_vals) == 1:
        return round(sorted_vals[0], 4)
    rank = (pct / 100.0) * (len(sorted_vals) - 1)
    lo = int(math.floor(rank))
    hi = min(len(sorted_vals) - 1, lo + 1)
    frac = rank - lo
    val = sorted_vals[lo] + frac * (sorted_vals[hi] - sorted_vals[lo])
    return round(val, 4)


def _stage_stats(vals: list[float]) -> dict[str, Any]:
    if not vals:
        return {"count": 0, "mean": 0.0, "p50": 0.0, "p95": 0.0, "p99": 0.0, "max": 0.0}
    s = sorted(vals)
    return {
        "count": len(s),
        "mean": round(sum(s) / len(s), 4),
        "p50": _percentile(s, 50.0),
        "p95": _percentile(s, 95.0),
        "p99": _percentile(s, 99.0),
        "max": round(s[-1], 4),
    }


def _ticks_or_us_to_ms(ev: PerfEvent, timebase_hz: int, gpu_clk_hz: int) -> float:
    if ev.aux > 0:
        if ev.cpu_flags & FLAG_GPU_CLK:
            return (float(ev.aux) * 1000.0) / float(gpu_clk_hz)
        return (float(ev.aux) * 1000.0) / float(timebase_hz)
    if ev.arg1 > 0:
        return float(ev.arg1) / 1000.0
    return 0.0


def _decode_cpu_freq_change(ev: PerfEvent) -> tuple[int, int, float, int, float]:
    """Decode CPU_FREQ_CHANGE (type=14): returns (cluster, opp, freq_mhz, reason, ramp_ms)."""
    cluster = ev.arg0 & 0xFF
    opp = (ev.arg0 >> 8) & 0xFF
    reason = (ev.arg0 >> 16) & 0xFFFF
    if reason == 0:
        reason = (ev.cpu_flags >> 8) & 0xFF
    raw_freq = ev.arg1 if ev.arg1 > 0 else (ev.aux & 0xFFFFFFFF)
    if raw_freq == 0:
        freq_mhz = 0.0
    elif raw_freq > 10_000_000:  # Hz
        freq_mhz = round(raw_freq / 1_000_000.0, 2)
    elif raw_freq > 10_000:  # kHz
        freq_mhz = round(raw_freq / 1000.0, 2)
    else:
        freq_mhz = float(raw_freq)
    ramp_us = (ev.aux & 0xFFFFFFFF) if ev.arg1 > 0 else 0
    ramp_ms = float(ramp_us) / 1000.0
    return cluster, opp, freq_mhz, reason, ramp_ms


def _classify_frame_stall(
    frame_time_ms: float,
    gpu_exec_ms: float,
    kmd_queue_wait_ms: float,
    kmd_lock_wait_ms: float,
    wus_wait_ms: float,
    m2v_encode_ms: float,
    fence_irq_delay_ms: float,
    dpu_latch_wait_ms: float,
    *,
    hid_to_metal_ms: float = 0.0,
    has_userspace_events: bool = False,
) -> tuple[str, str]:
    if frame_time_ms <= 8.3334:
        return "ON_BUDGET", f"120Hz budget met ({frame_time_ms:.2f}ms)"
    if frame_time_ms <= 16.6667:
        # Mild 8.33..16.67ms frame (60-120Hz): still note top contributor
        top_name, top_val = max(
            (
                ("gpu_exec", gpu_exec_ms),
                ("kmd_queue_wait", kmd_queue_wait_ms),
                ("wus_wait", wus_wait_ms),
                ("dpu_latch_wait", dpu_latch_wait_ms),
                ("kmd_lock_wait", kmd_lock_wait_ms),
                ("m2v_encode", m2v_encode_ms),
                ("hid_to_metal", hid_to_metal_ms),
            ),
            key=lambda kv: kv[1],
        )
        return (
            "MODERATE_8_TO_16MS",
            f"frame={frame_time_ms:.2f}ms (top={top_name}:{top_val:.2f}ms)",
        )

    # Significant stall (>16.67ms): identify dominant bottleneck.
    # Userspace-instrumented causes only fire when real samples exist.
    if wus_wait_ms >= 4.0 and wus_wait_ms >= 0.30 * frame_time_ms:
        return (
            "METAL_WUS_SYNC_WAIT",
            f"wus_wait={wus_wait_ms:.2f}ms ({100.0 * wus_wait_ms / frame_time_ms:.0f}% of frame)",
        )
    if m2v_encode_ms >= 4.0 and m2v_encode_ms >= 0.25 * frame_time_ms:
        return (
            "M2V_ENCODE_CPU",
            f"m2v_encode={m2v_encode_ms:.2f}ms ({100.0 * m2v_encode_ms / frame_time_ms:.0f}% of frame)",
        )
    if hid_to_metal_ms >= 6.0 and hid_to_metal_ms >= 0.30 * frame_time_ms:
        return (
            "HID_TO_METAL_CPU",
            f"hid_to_metal={hid_to_metal_ms:.2f}ms ({100.0 * hid_to_metal_ms / frame_time_ms:.0f}% of frame)",
        )
    if kmd_lock_wait_ms >= 3.0 and kmd_lock_wait_ms >= 0.25 * frame_time_ms:
        return (
            "KMD_LOCK_CONTENTION",
            f"kmd_lock_wait={kmd_lock_wait_ms:.2f}ms ({100.0 * kmd_lock_wait_ms / frame_time_ms:.0f}% of frame)",
        )
    if kmd_queue_wait_ms >= 5.0 and kmd_queue_wait_ms >= gpu_exec_ms:
        return (
            "KMD_QUEUE_BACKLOG",
            f"kmd_queue_wait={kmd_queue_wait_ms:.2f}ms vs gpu_exec={gpu_exec_ms:.2f}ms",
        )
    if gpu_exec_ms >= 8.0 and gpu_exec_ms >= 0.40 * frame_time_ms:
        return (
            "GPU_EXEC_BOUND",
            f"gpu_exec={gpu_exec_ms:.2f}ms ({100.0 * gpu_exec_ms / frame_time_ms:.0f}% of frame)",
        )
    if dpu_latch_wait_ms >= 8.0 and gpu_exec_ms < 8.0 and kmd_queue_wait_ms < 5.0:
        return (
            "DPU_LATCH_OVERSHOOT",
            f"dpu_latch_wait={dpu_latch_wait_ms:.2f}ms while gpu_exec={gpu_exec_ms:.2f}ms",
        )
    if fence_irq_delay_ms >= 3.0:
        return (
            "FENCE_IRQ_DELAY",
            f"fence_irq_delay={fence_irq_delay_ms:.2f}ms",
        )
    measured_total = (
        gpu_exec_ms
        + kmd_queue_wait_ms
        + kmd_lock_wait_ms
        + wus_wait_ms
        + m2v_encode_ms
        + hid_to_metal_ms
        + dpu_latch_wait_ms
    )
    cpu_gap_ms = max(0.0, frame_time_ms - measured_total)
    if measured_total < 4.0 or (cpu_gap_ms >= 8.0 and cpu_gap_ms >= 0.50 * frame_time_ms):
        if not has_userspace_events:
            return (
                "UNINSTRUMENTED_USERSPACE_GAP",
                f"uninstrumented_gap={cpu_gap_ms:.2f}ms ({100.0 * cpu_gap_ms / frame_time_ms:.0f}% of frame; "
                f"userspace_events=0; gpu={gpu_exec_ms:.2f}ms queue={kmd_queue_wait_ms:.2f}ms latch={dpu_latch_wait_ms:.2f}ms)",
            )
        return (
            "CPU_ENCODE_OR_APP_BOUND",
            f"cpu/app_gap={cpu_gap_ms:.2f}ms ({100.0 * cpu_gap_ms / frame_time_ms:.0f}% of frame; "
            f"gpu={gpu_exec_ms:.2f}ms queue={kmd_queue_wait_ms:.2f}ms wus={wus_wait_ms:.2f}ms "
            f"m2v={m2v_encode_ms:.2f}ms hid2mtl={hid_to_metal_ms:.2f}ms latch={dpu_latch_wait_ms:.2f}ms)",
        )
    return (
        "MULTI_FACTOR_STALL",
        f"gpu={gpu_exec_ms:.2f}ms queue={kmd_queue_wait_ms:.2f}ms wus={wus_wait_ms:.2f}ms "
        f"m2v={m2v_encode_ms:.2f}ms latch={dpu_latch_wait_ms:.2f}ms",
    )


def _extract_scenario_windows(events: list[PerfEvent]) -> list[tuple[int, float, float]]:
    """Return active (scenario_id, start_ms, stop_ms) windows from SCENARIO_MARKER events."""
    windows: list[tuple[int, float, float]] = []
    open_scenarios: dict[int, float] = {}
    last_ts = events[-1].ts_ms if events else 0.0

    for ev in events:
        if ev.ev_type != EVT_SCENARIO_MARKER:
            continue
        sid = ev.arg0
        phase = ev.arg1
        if phase == SCENARIO_PHASE_START:
            if sid in open_scenarios:
                windows.append((sid, open_scenarios[sid], ev.ts_ms))
            open_scenarios[sid] = ev.ts_ms
        elif phase == SCENARIO_PHASE_STOP:
            if sid in open_scenarios:
                windows.append((sid, open_scenarios.pop(sid), ev.ts_ms))

    # Close any unclosed START marker at end of trace
    for sid, start_ms in open_scenarios.items():
        windows.append((sid, start_ms, last_ts))

    windows.sort(key=lambda w: (w[1], w[2]))
    return windows


def _scenario_for_ts(ts_ms: float, windows: list[tuple[int, float, float]]) -> tuple[int, int]:
    """Return (scenario_id, window_idx) containing ts_ms, or (0, -1) if unscoped."""
    for idx, (sid, start_ms, stop_ms) in enumerate(windows):
        if start_ms <= ts_ms <= stop_ms:
            return sid, idx
    return 0, -1


def _summarize_cpu_dist(counts: Counter[int]) -> dict[str, Any]:
    total = sum(counts.values())
    eff = counts.get(0, 0) + counts.get(1, 0)
    perf = sum(counts.get(c, 0) for c in (2, 3, 4, 5, 6))
    prime = counts.get(7, 0)
    return {
        "total": total,
        "by_cpu": {str(k): v for k, v in sorted(counts.items())},
        "eff_cluster_count": eff,
        "eff_cluster_pct": round(100.0 * eff / total, 2) if total > 0 else 0.0,
        "perf_cluster_count": perf,
        "perf_cluster_pct": round(100.0 * perf / total, 2) if total > 0 else 0.0,
        "prime_cluster_count": prime,
        "prime_cluster_pct": round(100.0 * prime / total, 2) if total > 0 else 0.0,
    }


def _summarize_gpu_opp_dist(counts: Counter[int]) -> dict[str, Any]:
    total = sum(counts.values())
    if total == 0:
        return {
            "total": 0,
            "by_opp": {},
            "weighted_avg_opp": 0.0,
            "min_opp": 0,
            "max_opp": 0,
            "top_opp": 0,
        }
    weighted = sum(opp * cnt for opp, cnt in counts.items()) / float(total)
    top_opp = max(counts.items(), key=lambda kv: (kv[1], kv[0]))[0]
    return {
        "total": total,
        "by_opp": {str(k): v for k, v in sorted(counts.items())},
        "weighted_avg_opp": round(weighted, 2),
        "min_opp": min(counts.keys()),
        "max_opp": max(counts.keys()),
        "top_opp": top_opp,
    }


def analyze_trace(
    hdr: PerfHeader,
    events: list[PerfEvent],
    *,
    idle_gap_ms: float = DEFAULT_IDLE_GAP_MS,
    touch_idle_gap_ms: float = DEFAULT_TOUCH_IDLE_GAP_MS,
    min_frames: int = DEFAULT_MIN_FRAMES,
) -> tuple[dict[str, Any], list[FrameRecord], list[dict[str, Any]]]:
    """Analyze parsed PRF1 trace -> (json_summary, frame_records, perfetto_events)."""
    windows = _extract_scenario_windows(events)
    type_counts = Counter(EVENT_TYPE_NAMES.get(e.ev_type, f"TYPE_{e.ev_type}") for e in events)
    user_event_counts: dict[str, int] = {
        name: int(type_counts.get(name, 0)) for _, name in USER_EVENT_TYPES
    }
    has_userspace_events = any(
        user_event_counts[name] > 0
        for name in ("HID_DISPATCH", "METAL_COMMIT", "METAL_WUS_WAIT", "M2V_ENCODE_DONE")
    )

    # Choose canonical frame completion event
    has_dpu_latch = any(e.ev_type == EVT_DPU_LATCH for e in events)
    has_dpu_flip = any(e.ev_type == EVT_DPU_FLIP_SUBMIT for e in events)
    has_fence_irq = any(e.ev_type == EVT_FENCE_IRQ for e in events)
    if has_dpu_latch:
        frame_ev_type: int | None = EVT_DPU_LATCH
        frame_source = "DPU_LATCH"
    elif has_dpu_flip:
        frame_ev_type = EVT_DPU_FLIP_SUBMIT
        frame_source = "DPU_FLIP_SUBMIT"
    elif has_fence_irq:
        frame_ev_type = EVT_FENCE_IRQ
        frame_source = "FENCE_IRQ"
    else:
        frame_ev_type = None
        frame_source = "NONE"

    # Per-scenario stage collectors
    stage_samples: dict[str, dict[str, list[float]]] = defaultdict(
        lambda: {
            "gpu_exec_ms": [],
            "kmd_queue_wait_ms": [],
            "kmd_sw_wait_ms": [],
            "gpu_rb_queue_wait_ms": [],
            "kmd_lock_wait_ms": [],
            "wus_wait_ms": [],
            "dpu_latch_wait_ms": [],
            "touch_to_latch_ms": [],
            "hid_dispatch_ms": [],
            "hid_to_metal_ms": [],
            "m2v_encode_ms": [],
            "fence_irq_delay_ms": [],
        }
    )
    cpu_opp_data: dict[str, dict[int, list[float]]] = defaultdict(lambda: defaultdict(list))
    cpu_opp_reasons: dict[str, Counter[int]] = defaultdict(Counter)
    comp_cpu_counts: dict[str, Counter[int]] = defaultdict(Counter)
    noncomp_cpu_counts: dict[str, Counter[int]] = defaultdict(Counter)
    gpu_opp_counts: dict[str, Counter[int]] = defaultdict(Counter)
    rp_stats: dict[str, dict[str, int]] = defaultdict(
        lambda: {
            "passes": 0,
            "gmem_passes": 0,
            "sysmem_passes": 0,
            "load_passes": 0,
            "store_passes": 0,
            "total_draws": 0,
            "total_tiles": 0,
            "total_gmem_bytes": 0,
        }
    )
    rp_rt_dims: dict[str, Counter[str]] = defaultdict(Counter)

    # -------------------------------------------------------------------------
    # Pass 1: Build exact fence correlation table across the full trace.
    # KMD emits GPU_EXEC_SPAN (9) lazily when a later submit retires fence F
    # (often 100-300 ms later during idle, or after DPU_LATCH for fence F!).
    # Therefore true HW RB0 queue wait MUST be anchored on FENCE_IRQ.ts (10),
    # NEVER on lazy GPU_EXEC_SPAN.ts!
    # -------------------------------------------------------------------------
    pending_submit_by_pid: dict[int, list[float]] = defaultdict(list)
    enter_ts_by_fence: dict[int, float] = {}
    rb_write_ev_by_fence: dict[int, PerfEvent] = {}
    kmd_sw_wait_by_fence: dict[int, float] = {}
    gpu_exec_ev_by_fence: dict[int, PerfEvent] = {}
    gpu_exec_by_fence: dict[int, float] = {}
    irq_ts_by_fence_exact: dict[int, float] = {}
    irq_timeline_ts: list[float] = []
    irq_timeline_fence: list[int] = []
    scenario_has_touch: set[str] = set()

    for ev in events:
        if ev.ev_type == EVT_TOUCH_REPORT:
            sid, _ = _scenario_for_ts(ev.ts_ms, windows)
            scenario_has_touch.add(scenario_name_for(sid))
        elif ev.ev_type == EVT_KMD_SUBMIT_ENTER:
            pending_submit_by_pid[ev.pid].append(ev.ts_ms)
            if len(pending_submit_by_pid[ev.pid]) > 64:
                pending_submit_by_pid[ev.pid].pop(0)
        elif ev.ev_type == EVT_KMD_RB_WRITE:
            fence_id = ev.arg0
            rb_write_ev_by_fence[fence_id] = ev
            if pending_submit_by_pid[ev.pid]:
                t_enter = pending_submit_by_pid[ev.pid].pop(0)
                enter_ts_by_fence[fence_id] = t_enter
                kmd_sw_wait_by_fence[fence_id] = max(0.0, ev.ts_ms - t_enter)
        elif ev.ev_type == EVT_FENCE_IRQ:
            fence_id = ev.arg0
            if fence_id not in irq_ts_by_fence_exact:
                irq_ts_by_fence_exact[fence_id] = ev.ts_ms
            irq_timeline_ts.append(ev.ts_ms)
            irq_timeline_fence.append(fence_id)
        elif ev.ev_type == EVT_GPU_EXEC_SPAN:
            fence_id = ev.arg0
            gpu_exec_ev_by_fence[fence_id] = ev
            if ev.aux > 0 and ((ev.cpu_flags & FLAG_GPU_CLK) or ev.arg1 == 0):
                exec_ms = (float(ev.aux) * 1000.0) / float(hdr.gpu_clk_hz)
            elif ev.arg1 > 0:
                exec_ms = float(ev.arg1) / 1000.0
            else:
                exec_ms = 0.0
            gpu_exec_by_fence[fence_id] = exec_ms

    # Compute exact FENCE_IRQ completion timestamp & true HW RB0 queue wait per fence
    fence_irq_ts_resolved: dict[int, float] = {}
    gpu_rb_qwait_by_fence: dict[int, float] = {}
    kmd_qwait_by_fence: dict[int, float] = {}

    for fence_id, rb_ev in rb_write_ev_by_fence.items():
        rb_ts = rb_ev.ts_ms
        irq_ts = irq_ts_by_fence_exact.get(fence_id)
        if irq_ts is None or irq_ts < rb_ts:
            # Handle coalesced/batched FENCE_IRQ where completedFence >= fence_id
            irq_ts = None
            pos = bisect_left(irq_timeline_ts, rb_ts)
            while pos < len(irq_timeline_ts):
                # Wrap-safe signed 32-bit comparison (completed >= fence_id)
                diff = (irq_timeline_fence[pos] - fence_id) & 0xFFFFFFFF
                if diff < 0x80000000:
                    irq_ts = irq_timeline_ts[pos]
                    break
                pos += 1
        if irq_ts is not None:
            fence_irq_ts_resolved[fence_id] = irq_ts

        sw_wait = kmd_sw_wait_by_fence.get(fence_id, 0.0)
        if irq_ts is not None and fence_id in gpu_exec_by_fence:
            exec_ms = gpu_exec_by_fence[fence_id]
            rb_to_irq_ms = max(0.0, irq_ts - rb_ts)
            rb_qwait = max(0.0, rb_to_irq_ms - exec_ms)
            gpu_rb_qwait_by_fence[fence_id] = rb_qwait
            kmd_qwait_by_fence[fence_id] = sw_wait + rb_qwait
        elif fence_id in kmd_sw_wait_by_fence:
            gpu_rb_qwait_by_fence[fence_id] = 0.0
            kmd_qwait_by_fence[fence_id] = sw_wait

    # Perfetto / Chrome Trace Event output
    perfetto_events: list[dict[str, Any]] = [
        {"name": "process_name", "ph": "M", "pid": 1, "args": {"name": "Touch / Input"}},
        {"name": "process_name", "ph": "M", "pid": 2, "args": {"name": "Metal / M2V"}},
        {"name": "process_name", "ph": "M", "pid": 3, "args": {"name": "Adreno KMD / GPU"}},
        {"name": "process_name", "ph": "M", "pid": 4, "args": {"name": "DPU Display Scanout"}},
        {"name": "process_name", "ph": "M", "pid": 5, "args": {"name": "CPU EPSS / Benchmarks"}},
    ]

    for sid, start_ms, stop_ms in windows:
        dur_us = max(1.0, (stop_ms - start_ms) * 1000.0)
        perfetto_events.append(
            {
                "name": f"SCENARIO:{scenario_name_for(sid)}",
                "cat": "scenario",
                "ph": "X",
                "pid": 5,
                "tid": 1,
                "ts": round(start_ms * 1000.0, 2),
                "dur": round(dur_us, 2),
                "args": {"scenario_id": sid},
            }
        )

    def _record_stage(sc_name: str, key: str, val_ms: float) -> None:
        stage_samples["__OVERALL__"][key].append(val_ms)
        if sc_name != "__OVERALL__":
            stage_samples[sc_name][key].append(val_ms)

    # Record per-fence GPU/KMD stage metrics & Perfetto spans anchored to true
    # submit/completion timestamps (never lazy GPU_EXEC_SPAN retirement timestamps).
    for fence_id, exec_ms in gpu_exec_by_fence.items():
        rb_ev = rb_write_ev_by_fence.get(fence_id)
        gex_ev = gpu_exec_ev_by_fence[fence_id]
        anchor_ts_ms = rb_ev.ts_ms if rb_ev is not None else gex_ev.ts_ms
        f_sid, _ = _scenario_for_ts(anchor_ts_ms, windows)
        f_sc = scenario_name_for(f_sid)
        _record_stage(f_sc, "gpu_exec_ms", exec_ms)
        if fence_id in kmd_sw_wait_by_fence:
            _record_stage(f_sc, "kmd_sw_wait_ms", kmd_sw_wait_by_fence[fence_id])
        if fence_id in gpu_rb_qwait_by_fence:
            _record_stage(f_sc, "gpu_rb_queue_wait_ms", gpu_rb_qwait_by_fence[fence_id])
        if fence_id in kmd_qwait_by_fence:
            _record_stage(f_sc, "kmd_queue_wait_ms", kmd_qwait_by_fence[fence_id])

        end_ts_ms = fence_irq_ts_resolved.get(fence_id, gex_ev.ts_ms)
        perfetto_events.append(
            {
                "name": f"GPU_EXEC#{fence_id}",
                "cat": "gpu",
                "ph": "X",
                "pid": 3,
                "tid": 4,
                "ts": max(0.0, round((end_ts_ms - exec_ms) * 1000.0, 2)),
                "dur": max(1.0, round(exec_ms * 1000.0, 2)),
                "args": {
                    "pid": gex_ev.pid,
                    "fence_id": fence_id,
                    "exec_ms": round(exec_ms, 3),
                    "kmd_sw_wait_ms": round(kmd_sw_wait_by_fence.get(fence_id, 0.0), 3),
                    "gpu_rb_queue_wait_ms": round(gpu_rb_qwait_by_fence.get(fence_id, 0.0), 3),
                    "queue_wait_ms": round(kmd_qwait_by_fence.get(fence_id, 0.0), 3),
                },
            }
        )

    # -------------------------------------------------------------------------
    # Pass 2: Walk timeline for non-fence events, CPU/OPP histograms & frames.
    # -------------------------------------------------------------------------
    surface_by_swap: dict[int, int] = {}
    flip_submit_by_swap: dict[int, tuple[float, int, int]] = {}  # swapId -> (ts_ms, fenceId, surfaceId)
    last_flip_submit: tuple[float, int, int] | None = None
    last_touch_ts_ms: float | None = None
    last_hid_dispatch_ts_ms: float | None = None
    last_hid_dispatch_win_idx: int = -2
    finger_down = False
    last_touch_up_ts_ms: float | None = None
    new_down_in_gap_ts_ms: float | None = None
    prev_was_in_gesture = False
    touches_since_prev_frame = 0
    active_touches_since_prev_frame = 0

    # Accumulators within current frame window (reset after each frame boundary)
    win_fences: list[int] = []
    win_gpu_exec: list[float] = []
    win_kmd_qwait: list[float] = []
    win_kmd_sw_wait: list[float] = []
    win_gpu_rb_qwait: list[float] = []
    win_kmd_lock: list[float] = []
    win_wus: list[float] = []
    win_m2v: list[float] = []
    win_hid_to_metal: list[float] = []
    win_irq_delay: list[float] = []

    frame_records: list[FrameRecord] = []
    scenario_idle_excluded_ms: dict[str, float] = defaultdict(float)
    scenario_inter_gesture_pauses: Counter[str] = Counter()
    active_freeze_counts: Counter[str] = Counter()
    window_frame_counts: Counter[int] = Counter()
    total_idle_excluded_ms = 0.0
    prev_frame_ts_ms: float | None = None
    prev_window_idx: int = -2

    for ev in events:
        sid, win_idx = _scenario_for_ts(ev.ts_ms, windows)
        sc_name = scenario_name_for(sid)
        ts_us = round(ev.ts_ms * 1000.0, 2)

        if ev.ev_type == EVT_TOUCH_REPORT:
            if ev.arg1 != 0:
                act_cnt = (ev.arg1 >> 16) & 0xFF
                t_status = (ev.arg1 >> 8) & 0xFF
                if act_cnt > 0:
                    if not finger_down or t_status == 1:
                        new_down_in_gap_ts_ms = ev.ts_ms
                    finger_down = True
                    active_touches_since_prev_frame += 1
                else:
                    if finger_down:
                        last_touch_up_ts_ms = ev.ts_ms
                    finger_down = False
            else:
                # Untagged synthetic touch report: treat as active contact
                if not finger_down:
                    new_down_in_gap_ts_ms = ev.ts_ms
                finger_down = True
                active_touches_since_prev_frame += 1
            last_touch_ts_ms = ev.ts_ms
            touches_since_prev_frame += 1
            perfetto_events.append(
                {
                    "name": "TOUCH_REPORT",
                    "cat": "input",
                    "ph": "i",
                    "s": "t",
                    "pid": 1,
                    "tid": 1,
                    "ts": ts_us,
                    "args": {"arg0": ev.arg0, "arg1": ev.arg1},
                }
            )
        elif ev.ev_type == EVT_HID_DISPATCH:
            hid_dur_ms = _ticks_or_us_to_ms(ev, hdr.timebase_hz, hdr.gpu_clk_hz)
            if hid_dur_ms > 0.0:
                _record_stage(sc_name, "hid_dispatch_ms", hid_dur_ms)
            last_hid_dispatch_ts_ms = ev.ts_ms
            last_hid_dispatch_win_idx = win_idx
            perfetto_events.append(
                {
                    "name": "HID_DISPATCH",
                    "cat": "input",
                    "ph": "i",
                    "s": "t",
                    "pid": 1,
                    "tid": 2,
                    "ts": ts_us,
                    "args": {
                        "arg0": ev.arg0,
                        "arg1": ev.arg1,
                        "dur_ms": round(hid_dur_ms, 3),
                    },
                }
            )
        elif ev.ev_type == EVT_METAL_COMMIT:
            if (
                last_hid_dispatch_ts_ms is not None
                and win_idx == last_hid_dispatch_win_idx
            ):
                h2m_ms = ev.ts_ms - last_hid_dispatch_ts_ms
                if 0.0 <= h2m_ms <= 5000.0:
                    _record_stage(sc_name, "hid_to_metal_ms", h2m_ms)
                    win_hid_to_metal.append(h2m_ms)
                last_hid_dispatch_ts_ms = None
            perfetto_events.append(
                {
                    "name": "METAL_COMMIT",
                    "cat": "metal",
                    "ph": "i",
                    "s": "t",
                    "pid": 2,
                    "tid": max(1, ev.pid),
                    "ts": ts_us,
                    "args": {"pid": ev.pid, "cmdbuf": ev.arg0, "surface": ev.arg1},
                }
            )
        elif ev.ev_type == EVT_METAL_WUS_WAIT:
            wus_ms = _ticks_or_us_to_ms(ev, hdr.timebase_hz, hdr.gpu_clk_hz)
            if wus_ms > 0.0:
                _record_stage(sc_name, "wus_wait_ms", wus_ms)
                win_wus.append(wus_ms)
                perfetto_events.append(
                    {
                        "name": "METAL_WUS_WAIT",
                        "cat": "metal",
                        "ph": "X",
                        "pid": 2,
                        "tid": max(1, ev.pid),
                        "ts": max(0.0, round(ts_us - wus_ms * 1000.0, 2)),
                        "dur": round(wus_ms * 1000.0, 2),
                        "args": {"pid": ev.pid, "reason": ev.arg0, "wait_ms": round(wus_ms, 3)},
                    }
                )
        elif ev.ev_type == EVT_M2V_ENCODE_DONE:
            enc_ms = _ticks_or_us_to_ms(ev, hdr.timebase_hz, hdr.gpu_clk_hz)
            if enc_ms > 0.0:
                _record_stage(sc_name, "m2v_encode_ms", enc_ms)
                win_m2v.append(enc_ms)
                perfetto_events.append(
                    {
                        "name": "M2V_ENCODE",
                        "cat": "metal",
                        "ph": "X",
                        "pid": 2,
                        "tid": max(1, ev.pid),
                        "ts": max(0.0, round(ts_us - enc_ms * 1000.0, 2)),
                        "dur": round(enc_ms * 1000.0, 2),
                        "args": {"pid": ev.pid, "arg0": ev.arg0},
                    }
                )
        elif ev.ev_type == EVT_KMD_SUBMIT_ENTER:
            cpu_id = ev.cpu_flags & 0xF
            is_comp = bool((ev.arg0 >> 16) & 1) or bool(ev.cpu_flags & 0x100)
            target_map = comp_cpu_counts if is_comp else noncomp_cpu_counts
            target_map["__OVERALL__"][cpu_id] += 1
            if sc_name != "__OVERALL__":
                target_map[sc_name][cpu_id] += 1
            perfetto_events.append(
                {
                    "name": "KMD_QueueDepth",
                    "cat": "kmd",
                    "ph": "C",
                    "pid": 3,
                    "tid": 1,
                    "ts": ts_us,
                    "args": {
                        "total_depth": ev.arg1,
                        "sw_pending": ev.aux >> 32,
                        "rb0_inflight": ev.aux & 0xFFFFFFFF,
                    },
                }
            )
        elif ev.ev_type == EVT_KMD_LOCK_ACQUIRED:
            lock_ms = _ticks_or_us_to_ms(ev, hdr.timebase_hz, hdr.gpu_clk_hz)
            _record_stage(sc_name, "kmd_lock_wait_ms", lock_ms)
            win_kmd_lock.append(lock_ms)
            if lock_ms > 0.0:
                perfetto_events.append(
                    {
                        "name": "KMD_LOCK_WAIT",
                        "cat": "kmd",
                        "ph": "X",
                        "pid": 3,
                        "tid": 2,
                        "ts": max(0.0, round(ts_us - lock_ms * 1000.0, 2)),
                        "dur": round(lock_ms * 1000.0, 2),
                        "args": {"pid": ev.pid, "client_id": ev.arg0 & 0xFFFF},
                    }
                )
        elif ev.ev_type == EVT_KMD_RB_WRITE:
            fence_id = ev.arg0
            gpu_opp = (ev.arg1 >> 16) & 0xFFFF
            gpu_opp_counts["__OVERALL__"][gpu_opp] += 1
            if sc_name != "__OVERALL__":
                gpu_opp_counts[sc_name][gpu_opp] += 1
            win_fences.append(fence_id)
            if fence_id in gpu_exec_by_fence:
                win_gpu_exec.append(gpu_exec_by_fence[fence_id])
            if fence_id in kmd_qwait_by_fence:
                win_kmd_qwait.append(kmd_qwait_by_fence[fence_id])
            if fence_id in kmd_sw_wait_by_fence:
                win_kmd_sw_wait.append(kmd_sw_wait_by_fence[fence_id])
            if fence_id in gpu_rb_qwait_by_fence:
                win_gpu_rb_qwait.append(gpu_rb_qwait_by_fence[fence_id])
            perfetto_events.append(
                {
                    "name": "KMD_RB_WRITE",
                    "cat": "kmd",
                    "ph": "i",
                    "s": "t",
                    "pid": 3,
                    "tid": 3,
                    "ts": ts_us,
                    "args": {
                        "pid": ev.pid,
                        "fence_id": fence_id,
                        "ib_count": ev.arg1 & 0xFFFF,
                        "gpu_opp": gpu_opp,
                        "dwords": ev.aux >> 32,
                        "preceding_pid": ev.aux & 0xFFFFFFFF,
                    },
                }
            )
        elif ev.ev_type == EVT_GPU_EXEC_SPAN:
            # Handled in Pass 1 (anchored to KMD_RB_WRITE / FENCE_IRQ, not lazy retire ts).
            pass
        elif ev.ev_type == EVT_FENCE_IRQ:
            irq_ms = _ticks_or_us_to_ms(ev, hdr.timebase_hz, hdr.gpu_clk_hz)
            _record_stage(sc_name, "fence_irq_delay_ms", irq_ms)
            win_irq_delay.append(irq_ms)
            perfetto_events.append(
                {
                    "name": "FENCE_IRQ",
                    "cat": "kmd",
                    "ph": "i",
                    "s": "t",
                    "pid": 3,
                    "tid": 5,
                    "ts": ts_us,
                    "args": {"fence_id": ev.arg0, "irq_delay_ms": round(irq_ms, 3)},
                }
            )
        elif ev.ev_type == EVT_DPU_VALIDATE:
            swap_id = ev.arg0
            surf_id = (ev.aux >> 32) & 0xFFFFFFFF
            if surf_id == 0:
                surf_id = ev.arg1
            surface_by_swap[swap_id] = surf_id
            perfetto_events.append(
                {
                    "name": "DPU_VALIDATE",
                    "cat": "dpu",
                    "ph": "i",
                    "s": "t",
                    "pid": 4,
                    "tid": 1,
                    "ts": ts_us,
                    "args": {
                        "swap_id": swap_id,
                        "val_floor_fence": ev.arg1,
                        "surface_id": surf_id,
                        "dpu_frame": (ev.aux >> 16) & 0xFFFF,
                        "scanline": ev.aux & 0xFFFF,
                        "accepted": bool(ev.cpu_flags & 0x100),
                    },
                }
            )
        elif ev.ev_type == EVT_DPU_FLIP_SUBMIT:
            swap_id = ev.arg0
            fence_id = ev.arg1
            surface_id = surface_by_swap.get(swap_id, 0)
            gpu_wait_us = ev.aux & 0xFFFFFFFF
            flip_submit_by_swap[swap_id] = (ev.ts_ms, fence_id, surface_id)
            last_flip_submit = (ev.ts_ms, fence_id, surface_id)
            perfetto_events.append(
                {
                    "name": "DPU_FLIP_SUBMIT",
                    "cat": "dpu",
                    "ph": "i",
                    "s": "t",
                    "pid": 4,
                    "tid": 2,
                    "ts": ts_us,
                    "args": {
                        "swap_id": swap_id,
                        "surface_id": surface_id,
                        "target_fence": fence_id,
                        "gpu_wait_us": gpu_wait_us,
                        "dpu_frame": (ev.aux >> 48) & 0xFFFF,
                        "scanline": (ev.aux >> 32) & 0xFFFF,
                        "used_surf_fence": bool(ev.cpu_flags & 0x2000),
                        "caught_late": bool(ev.cpu_flags & 0x4000),
                    },
                }
            )
        elif ev.ev_type == EVT_CPU_FREQ_CHANGE:
            cluster, opp, freq_mhz, reason, ramp_ms = _decode_cpu_freq_change(ev)
            cpu_opp_data["__OVERALL__"][cluster].append(freq_mhz)
            cpu_opp_data[sc_name][cluster].append(freq_mhz)
            cpu_opp_reasons["__OVERALL__"][reason] += 1
            cpu_opp_reasons[sc_name][reason] += 1
            perfetto_events.append(
                {
                    "name": f"CPU_Cluster{cluster}_MHz",
                    "cat": "cpu",
                    "ph": "C",
                    "pid": 5,
                    "tid": 10 + cluster,
                    "ts": ts_us,
                    "args": {
                        "freq_mhz": freq_mhz,
                        "opp": opp,
                        "reason": reason,
                        "ramp_ms": round(ramp_ms, 3),
                    },
                }
            )
        elif ev.ev_type == EVT_RENDER_PASS_STATS:
            rt_w = (ev.arg0 >> 16) & 0xFFFF
            rt_h = ev.arg0 & 0xFFFF
            dims_str = f"{rt_w}x{rt_h}" if (rt_w > 0 and rt_h > 0) else "unknown"
            draws = ev.aux & 0xFFFF
            tiles = (ev.aux >> 16) & 0xFFFF
            gmem_bytes = ev.aux >> 32
            if ev.cpu_flags & RP_FLAG_AGGREGATED:
                n_passes = max(1, ev.arg1 & 0xFFFF)
                n_gmem = min(n_passes, (ev.arg1 >> 16) & 0xFFFF)
                n_sysmem = n_passes - n_gmem
                n_load = n_gmem if (ev.cpu_flags & RP_FLAG_LOAD) else 0
                n_store = n_gmem if (ev.cpu_flags & RP_FLAG_STORE) else 0
            else:
                n_passes = 1
                n_gmem = 1 if (ev.cpu_flags & RP_FLAG_GMEM) else 0
                n_sysmem = 1 if (ev.cpu_flags & RP_FLAG_SYSMEM) else 0
                n_load = 1 if (ev.cpu_flags & RP_FLAG_LOAD) else 0
                n_store = 1 if (ev.cpu_flags & RP_FLAG_STORE) else 0
            for bucket in ("__OVERALL__", sc_name):
                st = rp_stats[bucket]
                st["passes"] += n_passes
                st["gmem_passes"] += n_gmem
                st["sysmem_passes"] += n_sysmem
                st["load_passes"] += n_load
                st["store_passes"] += n_store
                st["total_draws"] += draws
                st["total_tiles"] += tiles
                st["total_gmem_bytes"] += gmem_bytes
                rp_rt_dims[bucket][dims_str] += n_passes

        # Frame boundary processing
        if frame_ev_type is not None and ev.ev_type == frame_ev_type:
            swap_id = ev.arg0
            latch_wait_ms = 0.0
            flip_submit_ts_ms: float | None = None
            fence_id = ev.arg1
            surface_id = 0

            if frame_ev_type == EVT_DPU_LATCH:
                surface_id = surface_by_swap.pop(swap_id, 0)
                matched = flip_submit_by_swap.pop(swap_id, None) or last_flip_submit
                aux_wait_us = ev.aux & 0xFFFFFFFF
                raw_phase = (ev.aux >> 32) & 0xFFFF
                phase_err_lines = raw_phase - 0x10000 if raw_phase >= 0x8000 else raw_phase
                latch_scanline = (ev.aux >> 48) & 0xFFFF
                if matched is not None:
                    submit_ts_ms, m_fence, m_surf = matched
                    flip_submit_ts_ms = submit_ts_ms
                    latch_wait_ms = max(0.0, ev.ts_ms - submit_ts_ms)
                    if m_fence != 0:
                        fence_id = m_fence
                    if m_surf != 0:
                        surface_id = m_surf
                    if matched == last_flip_submit:
                        last_flip_submit = None
                    _record_stage(sc_name, "dpu_latch_wait_ms", latch_wait_ms)
                    perfetto_events.append(
                        {
                            "name": f"DPU_LATCH_WAIT#{swap_id}",
                            "cat": "dpu",
                            "ph": "X",
                            "pid": 4,
                            "tid": 3,
                            "ts": round(submit_ts_ms * 1000.0, 2),
                            "dur": max(1.0, round(latch_wait_ms * 1000.0, 2)),
                            "args": {
                                "swap_id": swap_id,
                                "fence_id": fence_id,
                                "surface_id": surface_id,
                                "dpu_frame": ev.arg1,
                                "scanline": latch_scanline,
                                "phase_err_lines": phase_err_lines,
                                "timed_out": bool(ev.cpu_flags & 0x1000),
                            },
                        }
                    )
                elif aux_wait_us > 0:
                    latch_wait_ms = float(aux_wait_us) / 1000.0
                    _record_stage(sc_name, "dpu_latch_wait_ms", latch_wait_ms)

            dt_since_touch = (ev.ts_ms - last_touch_ts_ms) if last_touch_ts_ms is not None else None
            touch_to_latch = 0.0
            if dt_since_touch is not None and 0.0 <= dt_since_touch <= 250.0 and touches_since_prev_frame > 0:
                touch_to_latch = dt_since_touch
                _record_stage(sc_name, "touch_to_latch_ms", touch_to_latch)
            is_active_touch = (
                touches_since_prev_frame > 0
                or finger_down
                or (dt_since_touch is not None and 0.0 <= dt_since_touch <= DEFAULT_ACTIVE_TOUCH_TAIL_MS)
            )
            in_gesture_now = (
                finger_down
                or (last_touch_up_ts_ms is not None and 0.0 <= (ev.ts_ms - last_touch_up_ts_ms) <= DEFAULT_ACTIVE_GESTURE_TAIL_MS)
                or (last_touch_up_ts_ms is None and dt_since_touch is not None and 0.0 <= dt_since_touch <= DEFAULT_ACTIVE_GESTURE_TAIL_MS)
            )

            # Determine inter-frame delta, excluding only genuinely quiet idle/screen-off gaps.
            # NEVER exclude a gap when touch input occurred during the gap, finger is down,
            # or we are inside an active gesture; active-input >500ms freezes must remain
            # visible in both Raw and Active-Gesture distributions.
            if prev_frame_ts_ms is not None and win_idx == prev_window_idx:
                dt_ms = ev.ts_ms - prev_frame_ts_ms
                has_active_input = (
                    active_touches_since_prev_frame > 0
                    or finger_down
                    or in_gesture_now
                )
                is_genuinely_quiet = (
                    not has_active_input
                    and (dt_since_touch is None or dt_since_touch > DEFAULT_TOUCH_IDLE_QUIET_MS)
                )
                is_idle_gap = (dt_ms > idle_gap_ms) and is_genuinely_quiet
                is_touch_quiet_idle = (
                    touch_idle_gap_ms > 0.0
                    and sc_name in scenario_has_touch
                    and dt_ms > touch_idle_gap_ms
                    and is_genuinely_quiet
                )
                is_active_freeze = (dt_ms > ACTIVE_FREEZE_THRESHOLD_MS) and has_active_input
                rest_before_new_down = (
                    new_down_in_gap_ts_ms is not None
                    and (new_down_in_gap_ts_ms - prev_frame_ts_ms) > DEFAULT_INTER_GESTURE_REST_MS
                )
                if rest_before_new_down and in_gesture_now and not is_active_freeze:
                    scenario_inter_gesture_pauses["__OVERALL__"] += 1
                    scenario_inter_gesture_pauses[sc_name] += 1

                is_active_gesture = is_active_freeze or (
                    in_gesture_now
                    and prev_was_in_gesture
                    and not rest_before_new_down
                    and not is_touch_quiet_idle
                )

                if is_idle_gap or is_touch_quiet_idle:
                    total_idle_excluded_ms += dt_ms
                    scenario_idle_excluded_ms[sc_name] += dt_ms
                elif dt_ms > 0.0:
                    if is_active_freeze:
                        active_freeze_counts["__OVERALL__"] += 1
                        active_freeze_counts[sc_name] += 1
                        is_active_touch = True
                    if win_idx >= 0:
                        window_frame_counts[win_idx] += 1
                    # Include ALL compositor CBs that executed for this frame (e.g., 2-CB blur + composite)
                    frame_fences: list[int] = list(win_fences)
                    if fence_id != 0 and fence_id not in frame_fences:
                        frame_fences.append(fence_id)
                    cb_count = max(1, len(frame_fences)) if frame_fences else 0
                    if len(frame_fences) > 1:
                        # Only sum CBs belonging to this frame (submitted before flip_submit_ts_ms if known)
                        rel_fences = [
                            fid for fid in frame_fences
                            if fid == fence_id
                            or (
                                fid in rb_write_ev_by_fence
                                and (flip_submit_ts_ms is None or rb_write_ev_by_fence[fid].ts_ms <= flip_submit_ts_ms)
                            )
                        ]
                        cb_count = max(1, len(rel_fences))
                        f_gpu = sum(gpu_exec_by_fence.get(fid, 0.0) for fid in rel_fences)
                        f_qwait = sum(kmd_qwait_by_fence.get(fid, 0.0) for fid in rel_fences)
                        f_sw_wait = sum(kmd_sw_wait_by_fence.get(fid, 0.0) for fid in rel_fences)
                        f_rb_qwait = sum(gpu_rb_qwait_by_fence.get(fid, 0.0) for fid in rel_fences)
                        first_ent_candidates = [enter_ts_by_fence[fid] for fid in rel_fences if fid in enter_ts_by_fence]
                        first_ent_ts = min(first_ent_candidates) if first_ent_candidates else enter_ts_by_fence.get(fence_id)
                    else:
                        f_gpu = gpu_exec_by_fence.get(fence_id, max(win_gpu_exec) if win_gpu_exec else 0.0)
                        f_qwait = kmd_qwait_by_fence.get(fence_id, max(win_kmd_qwait) if win_kmd_qwait else 0.0)
                        f_sw_wait = kmd_sw_wait_by_fence.get(fence_id, max(win_kmd_sw_wait) if win_kmd_sw_wait else 0.0)
                        f_rb_qwait = gpu_rb_qwait_by_fence.get(fence_id, max(win_gpu_rb_qwait) if win_gpu_rb_qwait else 0.0)
                        first_ent_ts = enter_ts_by_fence.get(fence_id)

                    prev_to_kmd_ms = (first_ent_ts - prev_frame_ts_ms) if first_ent_ts is not None else 0.0
                    tgt_irq_ts = fence_irq_ts_resolved.get(fence_id)
                    irq_to_flip_ms = (
                        max(0.0, flip_submit_ts_ms - tgt_irq_ts)
                        if (flip_submit_ts_ms is not None and tgt_irq_ts is not None)
                        else 0.0
                    )
                    f_lock = max(win_kmd_lock) if win_kmd_lock else 0.0
                    f_wus = sum(win_wus) if win_wus else 0.0
                    f_m2v = sum(win_m2v) if win_m2v else 0.0
                    f_h2m = max(win_hid_to_metal) if win_hid_to_metal else 0.0
                    f_irq = max(win_irq_delay) if win_irq_delay else 0.0

                    cause, detail = _classify_frame_stall(
                        dt_ms,
                        f_gpu,
                        f_qwait,
                        f_lock,
                        f_wus,
                        f_m2v,
                        f_irq,
                        latch_wait_ms,
                        hid_to_metal_ms=f_h2m,
                        has_userspace_events=has_userspace_events,
                    )
                    fr = FrameRecord(
                        frame_idx=len(frame_records),
                        scenario_id=sid,
                        scenario_name=sc_name,
                        latch_ts_ms=round(ev.ts_ms, 4),
                        frame_time_ms=round(dt_ms, 4),
                        fps_inst=round(1000.0 / dt_ms, 2),
                        gpu_exec_ms=round(f_gpu, 4),
                        kmd_queue_wait_ms=round(f_qwait, 4),
                        kmd_sw_wait_ms=round(f_sw_wait, 4),
                        gpu_rb_queue_wait_ms=round(f_rb_qwait, 4),
                        kmd_lock_wait_ms=round(f_lock, 4),
                        wus_wait_ms=round(f_wus, 4),
                        m2v_encode_ms=round(f_m2v, 4),
                        hid_to_metal_ms=round(f_h2m, 4),
                        fence_irq_delay_ms=round(f_irq, 4),
                        dpu_latch_wait_ms=round(latch_wait_ms, 4),
                        touch_to_latch_ms=round(touch_to_latch, 4),
                        prev_latch_to_kmd_ms=round(prev_to_kmd_ms, 4),
                        irq_to_flip_ms=round(irq_to_flip_ms, 4),
                        cb_count=cb_count,
                        active_touch=is_active_touch,
                        active_gesture=is_active_gesture,
                        active_freeze=is_active_freeze,
                        fence_id=fence_id,
                        surface_id=surface_id,
                        root_cause=cause,
                        root_cause_detail=detail,
                    )
                    frame_records.append(fr)
                    perfetto_events.append(
                        {
                            "name": "FrameTime_ms",
                            "cat": "dpu",
                            "ph": "C",
                            "pid": 4,
                            "tid": 4,
                            "ts": ts_us,
                            "args": {"ms": round(dt_ms, 3)},
                        }
                    )

            prev_frame_ts_ms = ev.ts_ms
            prev_window_idx = win_idx
            prev_was_in_gesture = in_gesture_now
            new_down_in_gap_ts_ms = None
            touches_since_prev_frame = 0
            active_touches_since_prev_frame = 0
            win_fences.clear()
            win_gpu_exec.clear()
            win_kmd_qwait.clear()
            win_kmd_sw_wait.clear()
            win_gpu_rb_qwait.clear()
            win_kmd_lock.clear()
            win_wus.clear()
            win_m2v.clear()
            win_hid_to_metal.clear()
            win_irq_delay.clear()

    def _summarize_bucket(
        sc_id: int,
        sc_name: str,
        bucket_key: str,
        frames: list[FrameRecord],
        idle_ms: float,
    ) -> dict[str, Any]:
        ft = sorted(f.frame_time_ms for f in frames)
        n = len(ft)
        active_ms = sum(ft)
        active_s = round(active_ms / 1000.0, 4)
        fps_avg = round((n / (active_ms / 1000.0)), 2) if active_ms > 0.0 else 0.0

        # Exact 1% Low FPS: mean of slowest ceil(N * 0.01) frames
        if n > 0:
            slow_k = max(1, int(math.ceil(n * 0.01)))
            slow_mean = sum(ft[-slow_k:]) / slow_k
            fps_1pct_low = round(1000.0 / slow_mean, 2) if slow_mean > 0.0 else 0.0
            ft_stats = {
                "mean": round(active_ms / n, 4),
                "min": round(ft[0], 4),
                "p50": _percentile(ft, 50.0),
                "p90": _percentile(ft, 90.0),
                "p95": _percentile(ft, 95.0),
                "p99": _percentile(ft, 99.0),
                "p99_9": _percentile(ft, 99.9),
                "max": round(ft[-1], 4),
            }
        else:
            fps_1pct_low = 0.0
            ft_stats = {"mean": 0.0, "min": 0.0, "p50": 0.0, "p90": 0.0, "p95": 0.0, "p99": 0.0, "p99_9": 0.0, "max": 0.0}

        thresholds = (
            ("gt_8_33ms", 8.3334),
            ("gt_16_67ms", 16.6667),
            ("gt_33_33ms", 33.3334),
            ("gt_50ms", 50.0),
            ("gt_100ms", 100.0),
        )
        jank_counts = {k: sum(1 for x in ft if x > thr) for k, thr in thresholds}
        jank_pct = {k: round((100.0 * c / n), 2) if n > 0 else 0.0 for k, c in jank_counts.items()}

        st_map = stage_samples[bucket_key]
        stages = {k: _stage_stats(v) for k, v in st_map.items()}

        opp_clusters: dict[str, Any] = {}
        total_opp_trans = 0
        for cid, freqs in sorted(cpu_opp_data[bucket_key].items()):
            total_opp_trans += len(freqs)
            nz = [x for x in freqs if x > 0.0]
            opp_clusters[str(cid)] = {
                "transitions": len(freqs),
                "min_mhz": round(min(nz), 2) if nz else 0.0,
                "max_mhz": round(max(nz), 2) if nz else 0.0,
                "avg_mhz": round(sum(nz) / len(nz), 2) if nz else 0.0,
                "last_mhz": round(nz[-1], 2) if nz else 0.0,
            }

        stall_counts = Counter(
            f.root_cause for f in frames if f.frame_time_ms > 16.6667
        )

        def _subset_frame_summary(sub: list[FrameRecord]) -> dict[str, Any]:
            sft = sorted(f.frame_time_ms for f in sub)
            sn = len(sft)
            sms = sum(sft)
            if sn > 0:
                sk = max(1, int(math.ceil(sn * 0.01)))
                smean = sum(sft[-sk:]) / sk
                ft_dict = {
                    "mean": round(sms / sn, 4),
                    "min": round(sft[0], 4),
                    "p50": _percentile(sft, 50.0),
                    "p90": _percentile(sft, 90.0),
                    "p95": _percentile(sft, 95.0),
                    "p99": _percentile(sft, 99.0),
                    "p99_9": _percentile(sft, 99.9),
                    "max": round(sft[-1], 4),
                }
                fps_a = round((sn / (sms / 1000.0)), 2) if sms > 0.0 else 0.0
                fps_l = round(1000.0 / smean, 2) if smean > 0.0 else 0.0
                jk = {k: sum(1 for x in sft if x > thr) for k, thr in thresholds}
                gpu_tot_s = sorted(f.gpu_exec_ms for f in sub)
                lat_s = sorted(f.dpu_latch_wait_ms for f in sub)
                avg_cb = round(sum(f.cb_count for f in sub) / float(sn), 2)
            else:
                ft_dict = {"mean": 0.0, "min": 0.0, "p50": 0.0, "p90": 0.0, "p95": 0.0, "p99": 0.0, "p99_9": 0.0, "max": 0.0}
                fps_a = 0.0
                fps_l = 0.0
                jk = {k: 0 for k, _ in thresholds}
                gpu_tot_s = []
                lat_s = []
                avg_cb = 0.0
            return {
                "frame_count": sn,
                "duration_s": round(sms / 1000.0, 4),
                "fps_avg": fps_a,
                "fps_1pct_low": fps_l,
                "p50_ms": ft_dict["p50"],
                "p95_ms": ft_dict["p95"],
                "p99_ms": ft_dict["p99"],
                "max_ms": ft_dict["max"],
                "gt_16_67ms": jk["gt_16_67ms"],
                "gt_33_33ms": jk["gt_33_33ms"],
                "frame_time_ms": ft_dict,
                "jank_counts": jk,
                "avg_cb_per_frame": avg_cb,
                "gpu_total_p50_ms": _percentile(gpu_tot_s, 50.0),
                "gpu_total_p95_ms": _percentile(gpu_tot_s, 95.0),
                "latch_p95_ms": _percentile(lat_s, 95.0),
            }

        # Active-touch subset (frames during active touch or within 250ms deceleration tail)
        active_touch_summary = _subset_frame_summary([f for f in frames if f.active_touch])

        # Active-gesture subset (strictly active moving gesture + <150ms tail, excluding inter-swipe static pauses)
        ag_frames = [f for f in frames if f.active_gesture]
        active_gesture_summary = _subset_frame_summary(ag_frames)
        active_gesture_summary["excluded_inter_gesture_pauses"] = scenario_inter_gesture_pauses[bucket_key]
        ag_slow = [f for f in ag_frames if 14.0 <= f.frame_time_ms <= 45.0]
        if ag_slow:
            sn = float(len(ag_slow))
            active_gesture_summary["anatomy_14_to_45ms"] = {
                "count": len(ag_slow),
                "avg_frame_ms": round(sum(f.frame_time_ms for f in ag_slow) / sn, 3),
                "avg_prev_latch_to_kmd_ms": round(sum(f.prev_latch_to_kmd_ms for f in ag_slow) / sn, 3),
                "avg_kmd_sw_wait_ms": round(sum(f.kmd_sw_wait_ms for f in ag_slow) / sn, 3),
                "avg_gpu_total_ms": round(sum(f.gpu_exec_ms for f in ag_slow) / sn, 3),
                "avg_gpu_rb_qwait_ms": round(sum(f.gpu_rb_queue_wait_ms for f in ag_slow) / sn, 3),
                "avg_irq_to_flip_ms": round(sum(f.irq_to_flip_ms for f in ag_slow) / sn, 3),
                "avg_flip_to_latch_ms": round(sum(f.dpu_latch_wait_ms for f in ag_slow) / sn, 3),
                "avg_cb_per_frame": round(sum(f.cb_count for f in ag_slow) / sn, 2),
            }
        else:
            active_gesture_summary["anatomy_14_to_45ms"] = {"count": 0}

        rp_raw = rp_stats[bucket_key]
        rp_passes = rp_raw["passes"]
        rp_summary = {
            **rp_raw,
            "gmem_pct": round(100.0 * rp_raw["gmem_passes"] / rp_passes, 2) if rp_passes > 0 else 0.0,
            "sysmem_pct": round(100.0 * rp_raw["sysmem_passes"] / rp_passes, 2) if rp_passes > 0 else 0.0,
            "avg_draws_per_pass": round(rp_raw["total_draws"] / rp_passes, 2) if rp_passes > 0 else 0.0,
            "avg_tiles_per_pass": round(rp_raw["total_tiles"] / rp_passes, 2) if rp_passes > 0 else 0.0,
            "avg_gmem_bytes_per_pass": round(rp_raw["total_gmem_bytes"] / rp_passes, 1) if rp_passes > 0 else 0.0,
            "top_rt_dims": [
                {
                    "dims": dim,
                    "passes": cnt,
                    "pct": round(100.0 * cnt / rp_passes, 2),
                }
                for dim, cnt in rp_rt_dims[bucket_key].most_common(8)
            ],
        }

        return {
            "scenario_id": sc_id,
            "scenario_name": sc_name,
            "duration_s": active_s,
            "idle_excluded_s": round(idle_ms / 1000.0, 4),
            "active_freeze_count": active_freeze_counts[bucket_key],
            "frame_count": n,
            "fps_avg": fps_avg,
            "fps_1pct_low": fps_1pct_low,
            "frame_time_ms": ft_stats,
            "jank_counts": jank_counts,
            "jank_pct": jank_pct,
            "active_touch": active_touch_summary,
            "active_gesture": active_gesture_summary,
            "stage_latencies_ms": stages,
            "compositor_cpu_dist": _summarize_cpu_dist(comp_cpu_counts[bucket_key]),
            "non_compositor_cpu_dist": _summarize_cpu_dist(noncomp_cpu_counts[bucket_key]),
            "gpu_opp_dist": _summarize_gpu_opp_dist(gpu_opp_counts[bucket_key]),
            "cpu_opp": {
                "transitions": total_opp_trans,
                "clusters": opp_clusters,
                "reason_counts": {str(r): c for r, c in sorted(cpu_opp_reasons[bucket_key].items())},
            },
            "render_pass_stats": rp_summary,
            "stall_causes": dict(sorted(stall_counts.items(), key=lambda kv: (-kv[1], kv[0]))),
        }

    overall = _summarize_bucket(0, "OVERALL", "__OVERALL__", frame_records, total_idle_excluded_ms)

    # Group per-scenario buckets
    frames_by_scenario: dict[str, list[FrameRecord]] = defaultdict(list)
    scenario_ids_by_name: dict[str, int] = {}
    for sid, _, _ in windows:
        nm = scenario_name_for(sid)
        scenario_ids_by_name[nm] = sid
    for fr in frame_records:
        frames_by_scenario[fr.scenario_name].append(fr)
        scenario_ids_by_name[fr.scenario_name] = fr.scenario_id

    scenarios_out: dict[str, Any] = {}
    for nm in sorted(scenario_ids_by_name, key=lambda k: (scenario_ids_by_name[k], k)):
        sid = scenario_ids_by_name[nm]
        scenarios_out[nm] = _summarize_bucket(
            sid, nm, nm, frames_by_scenario[nm], scenario_idle_excluded_ms[nm]
        )

    slowest_30 = [
        asdict(f)
        for f in sorted(frame_records, key=lambda r: (-r.frame_time_ms, r.frame_idx))[:30]
    ]

    stall_total = sum(overall["stall_causes"].values())
    dominant_cause = "NONE"
    if overall["stall_causes"]:
        dominant_cause = next(iter(overall["stall_causes"].keys()))

    missing_scenarios: list[str] = []
    for w_idx, (w_sid, _, _) in enumerate(windows):
        if window_frame_counts[w_idx] == 0:
            nm = scenario_name_for(w_sid)
            if nm not in missing_scenarios:
                missing_scenarios.append(nm)

    invalid_reasons: list[str] = []
    if frame_source == "NONE":
        invalid_reasons.append(
            "frame_source=NONE (no DPU_LATCH, DPU_FLIP_SUBMIT, or FENCE_IRQ events)"
        )
    if overall["frame_count"] < min_frames:
        invalid_reasons.append(
            f"overall.frame_count={overall['frame_count']} < min_frames={min_frames}"
        )
    if overall["duration_s"] <= 0.0:
        invalid_reasons.append(f"active_duration_s={overall['duration_s']} <= 0")
    if missing_scenarios:
        invalid_reasons.append(
            f"started scenario window(s) produced 0 frames: {', '.join(missing_scenarios)}"
        )

    is_valid = len(invalid_reasons) == 0
    validity = {
        "valid": is_valid,
        "status": "VALID" if is_valid else "INVALID",
        "invalid_reasons": invalid_reasons,
        "min_frames": min_frames,
        "frame_count": overall["frame_count"],
        "active_duration_s": overall["duration_s"],
        "frame_source": frame_source,
        "missing_scenarios": missing_scenarios,
        "active_freeze_count": active_freeze_counts["__OVERALL__"],
        "user_event_counts": user_event_counts,
    }

    trace_dur_s = round((events[-1].ts_ms - events[0].ts_ms) / 1000.0, 4) if len(events) >= 2 else 0.0
    summary = {
        "schema_version": SCHEMA_VERSION,
        "validity": validity,
        "header": {
            "magic": f"0x{hdr.magic:08x}",
            "version": hdr.version,
            "timebase_hz": hdr.timebase_hz,
            "gpu_clk_hz": hdr.gpu_clk_hz,
            "ring_cap": hdr.ring_cap,
            "event_count": len(events),
            "header_count": hdr.count,
            "total_written": hdr.total_written,
            "dropped": hdr.dropped,
            "start_seq": hdr.start_seq,
            "wrapped": bool(hdr.flags & HDR_FLAG_WRAPPED),
            "flags": hdr.flags,
            "frame_source": frame_source,
            "idle_gap_threshold_ms": idle_gap_ms,
            "trace_duration_s": trace_dur_s,
            "active_duration_s": overall["duration_s"],
            "idle_excluded_s": overall["idle_excluded_s"],
            "event_type_counts": dict(sorted(type_counts.items())),
            "user_event_counts": user_event_counts,
        },
        "overall": overall,
        "scenarios": scenarios_out,
        "slowest_frames": slowest_30,
        "stall_root_cause_summary": {
            "stalled_frames_gt_16_67ms": stall_total,
            "dominant_cause": dominant_cause,
            "causes": {
                k: {
                    "count": v,
                    "pct_of_stalls": round(100.0 * v / stall_total, 2) if stall_total > 0 else 0.0,
                }
                for k, v in overall["stall_causes"].items()
            },
        },
    }
    return summary, frame_records, perfetto_events


def write_csv(path: Path, frames: list[FrameRecord]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = [
        "frame_idx",
        "scenario_id",
        "scenario_name",
        "latch_ts_ms",
        "frame_time_ms",
        "fps_inst",
        "gpu_exec_ms",
        "kmd_queue_wait_ms",
        "kmd_sw_wait_ms",
        "gpu_rb_queue_wait_ms",
        "kmd_lock_wait_ms",
        "wus_wait_ms",
        "m2v_encode_ms",
        "hid_to_metal_ms",
        "fence_irq_delay_ms",
        "dpu_latch_wait_ms",
        "touch_to_latch_ms",
        "prev_latch_to_kmd_ms",
        "irq_to_flip_ms",
        "cb_count",
        "active_touch",
        "active_gesture",
        "active_freeze",
        "fence_id",
        "surface_id",
        "root_cause",
        "root_cause_detail",
    ]
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for fr in frames:
            writer.writerow(asdict(fr))


def write_perfetto(path: Path, summary: dict[str, Any], trace_events: list[dict[str, Any]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "displayTimeUnit": "ms",
        "metadata": {
            "generator": "tb376fc-analyze_perf_trace",
            "schema_version": SCHEMA_VERSION,
            "header": summary["header"],
        },
        "traceEvents": trace_events,
    }
    path.write_text(json.dumps(payload, separators=(",", ":")) + "\n", encoding="utf-8")


def _fmt_stage_val(stage: dict[str, Any] | None, stat_key: str = "p95") -> str:
    if not stage or int(stage.get("count", 0)) == 0:
        return "N/A"
    return f"{float(stage.get(stat_key, 0.0)):.2f}"


def render_markdown(summary: dict[str, Any]) -> str:
    hdr = summary["header"]
    ov = summary["overall"]
    val = summary.get("validity", {})
    ue_counts = val.get("user_event_counts") or hdr.get("user_event_counts") or {}
    wus_present = int(ue_counts.get("METAL_WUS_WAIT", 0)) > 0
    m2v_present = int(ue_counts.get("M2V_ENCODE_DONE", 0)) > 0
    gpu_present = int(ov.get("stage_latencies_ms", {}).get("gpu_exec_ms", {}).get("count", 0)) > 0

    status_str = val.get("status", "VALID" if ov["frame_count"] > 0 else "INVALID")
    invalid_reasons = val.get("invalid_reasons", [])
    validity_line = (
        f"- **Validity**: **{status_str}**"
        + (f" ({'; '.join(invalid_reasons)})" if invalid_reasons else "")
    )
    ue_summary = ", ".join(f"{name}={int(ue_counts.get(name, 0))}" for _, name in USER_EVENT_TYPES)
    if ov["frame_count"] > 0:
        overall_line = (
            f"- **Overall**: {ov['frame_count']} frames, **FPS avg={ov['fps_avg']:.2f}**, **1% Low={ov['fps_1pct_low']:.2f}**, "
            f"P50={ov['frame_time_ms']['p50']:.2f}ms, P95={ov['frame_time_ms']['p95']:.2f}ms, "
            f"P99={ov['frame_time_ms']['p99']:.2f}ms, P99.9={ov['frame_time_ms']['p99_9']:.2f}ms"
        )
    else:
        overall_line = "- **Overall**: 0 frames (FPS avg=N/A, 1% Low=N/A, P50=N/A, P95=N/A, P99=N/A, P99.9=N/A)"

    lines: list[str] = [
        "# TB376FC End-to-End Performance Trace Summary",
        "",
        validity_line,
        f"- **Events**: {hdr['event_count']} retained / {hdr['total_written']} written (dropped={hdr['dropped']}, wrapped={hdr['wrapped']})",
        f"- **Duration**: trace={hdr['trace_duration_s']:.3f}s, active={hdr['active_duration_s']:.3f}s, "
        f"idle_excluded={hdr['idle_excluded_s']:.3f}s, active_freezes_gt_500ms={val.get('active_freeze_count', ov.get('active_freeze_count', 0))} "
        f"(frame_source={hdr['frame_source']})",
        overall_line,
        f"- **Jank frames**: >8.33ms={ov['jank_counts']['gt_8_33ms']}, >16.67ms={ov['jank_counts']['gt_16_67ms']}, "
        f">33.33ms={ov['jank_counts']['gt_33_33ms']}, >50ms={ov['jank_counts']['gt_50ms']}, >100ms={ov['jank_counts']['gt_100ms']}",
        f"- **Userspace events**: {ue_summary}",
        "",
        "## Per-Scenario Breakdown",
        "",
        "| Scenario | Frames | Avg FPS | 1% Low | P50 (ms) | P95 (ms) | P99 (ms) | >16.67ms | >33.33ms | GPU P95 | Queue P95 | WUS P95 | M2V P95 | Latch P95 |",
        "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for name, sc in summary["scenarios"].items():
        ft = sc["frame_time_ms"]
        st = sc["stage_latencies_ms"]
        jk = sc["jank_counts"]
        if sc["frame_count"] > 0:
            fps_s = f"{sc['fps_avg']:.2f}"
            low_s = f"{sc['fps_1pct_low']:.2f}"
            p50_s = f"{ft['p50']:.2f}"
            p95_s = f"{ft['p95']:.2f}"
            p99_s = f"{ft['p99']:.2f}"
        else:
            fps_s = low_s = p50_s = p95_s = p99_s = "N/A"
        lines.append(
            f"| {name} | {sc['frame_count']} | {fps_s} | {low_s} | "
            f"{p50_s} | {p95_s} | {p99_s} | "
            f"{jk['gt_16_67ms']} | {jk['gt_33_33ms']} | "
            f"{_fmt_stage_val(st.get('gpu_exec_ms'), 'p95')} | "
            f"{_fmt_stage_val(st.get('kmd_queue_wait_ms'), 'p95')} | "
            f"{_fmt_stage_val(st.get('wus_wait_ms'), 'p95')} | "
            f"{_fmt_stage_val(st.get('m2v_encode_ms'), 'p95')} | "
            f"{_fmt_stage_val(st.get('dpu_latch_wait_ms'), 'p95')} |"
        )

    lines.extend(
        [
            "",
            "## Active-Gesture Breakdown (Excluding Inter-Swipe Static Pauses)",
            "",
            "| Scenario | Frames | Excl. Pauses | Avg FPS | 1% Low | P50 (ms) | P95 (ms) | P99 (ms) | Max (ms) | >16.67ms | CB/frm | GPU Total P95 | Latch P95 |",
            "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
        ]
    )
    for name, sc in summary["scenarios"].items():
        ag = sc.get("active_gesture", {})
        if not ag or ag.get("frame_count", 0) == 0:
            continue
        lines.append(
            f"| {name} | {ag['frame_count']} | {ag.get('excluded_inter_gesture_pauses', 0)} | "
            f"{ag['fps_avg']:.2f} | {ag['fps_1pct_low']:.2f} | {ag['p50_ms']:.2f} | "
            f"{ag['p95_ms']:.2f} | {ag['p99_ms']:.2f} | {ag['max_ms']:.2f} | "
            f"{ag['gt_16_67ms']} | {ag['avg_cb_per_frame']:.2f} | "
            f"{ag['gpu_total_p95_ms']:.2f} | {ag['latch_p95_ms']:.2f} |"
        )

    # RenderPass GMEM vs SYSMEM summary section
    ov_rp = ov.get("render_pass_stats", {})
    lines.extend(
        [
            "",
            "## Render Pass Stats (GMEM vs SYSMEM)",
            "",
        ]
    )
    if int(ov_rp.get("passes", 0)) == 0:
        lines.append("- **RenderPass telemetry**: N/A (0 `RENDER_PASS_STATS` events captured)")
    else:
        gmem_mib = ov_rp["total_gmem_bytes"] / (1024.0 * 1024.0)
        avg_gmem_kib = ov_rp.get("avg_gmem_bytes_per_pass", 0.0) / 1024.0
        top_dims_str = ", ".join(
            f"`{d['dims']}` ({d['passes']}, {d['pct']:.1f}%)"
            for d in ov_rp.get("top_rt_dims", [])[:5]
        ) or "N/A"
        lines.extend(
            [
                f"- **Overall**: passes={ov_rp['passes']}, GMEM={ov_rp['gmem_passes']} ({ov_rp.get('gmem_pct', 0.0):.1f}%), "
                f"SYSMEM={ov_rp['sysmem_passes']} ({ov_rp.get('sysmem_pct', 0.0):.1f}%), "
                f"load={ov_rp['load_passes']}, store={ov_rp['store_passes']}",
                f"- **Workload**: draws={ov_rp['total_draws']} (avg {ov_rp.get('avg_draws_per_pass', 0.0):.2f}/pass), "
                f"tiles={ov_rp['total_tiles']} (avg {ov_rp.get('avg_tiles_per_pass', 0.0):.2f}/pass), "
                f"Est. DRAM={gmem_mib:.2f} MiB (avg {avg_gmem_kib:.1f} KiB/pass)",
                f"- **Top RT dims**: {top_dims_str}",
                "",
                "| Scenario | Passes | GMEM (%) | SYSMEM (%) | Draws | Tiles | Est. DRAM (MiB) | Top RT Dim |",
                "| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |",
            ]
        )
        for name, sc in summary["scenarios"].items():
            srp = sc.get("render_pass_stats", {})
            if int(srp.get("passes", 0)) == 0:
                lines.append(f"| {name} | 0 | N/A | N/A | N/A | N/A | N/A | N/A |")
                continue
            top_d = srp.get("top_rt_dims", [])
            top_d_s = f"`{top_d[0]['dims']}`" if top_d else "N/A"
            lines.append(
                f"| {name} | {srp['passes']} | {srp['gmem_passes']} ({srp.get('gmem_pct', 0.0):.1f}%) | "
                f"{srp['sysmem_passes']} ({srp.get('sysmem_pct', 0.0):.1f}%) | "
                f"{srp['total_draws']} | {srp['total_tiles']} | "
                f"{srp['total_gmem_bytes'] / (1024.0 * 1024.0):.2f} | {top_d_s} |"
            )

    rc = summary["stall_root_cause_summary"]
    ccpu = ov["compositor_cpu_dist"]
    gopp = ov["gpu_opp_dist"]
    lines.extend(
        [
            "",
            "## Compositor (`backboardd`) CPU Core & GPU OPP Distribution",
            "",
            f"- **Compositor CPU submits** (`n={ccpu['total']}`): "
            f"Eff(0-1)={ccpu['eff_cluster_count']} ({ccpu['eff_cluster_pct']:.1f}%), "
            f"Perf(2-6)={ccpu['perf_cluster_count']} ({ccpu['perf_cluster_pct']:.1f}%), "
            f"Prime(7)={ccpu['prime_cluster_count']} ({ccpu['prime_cluster_pct']:.1f}%) — "
            f"per-CPU: `{ccpu['by_cpu']}`",
            f"- **GPU OPP (`KMD_RB_WRITE`)** (`n={gopp['total']}`): "
            + (
                f"avg={gopp['weighted_avg_opp']:.2f}, top=OPP {gopp['top_opp']}, range=[{gopp['min_opp']}..{gopp['max_opp']}] — "
                f"dist: `{gopp['by_opp']}`"
                if gopp["total"] > 0
                else "N/A (0 KMD_RB_WRITE events)"
            ),
            "",
            "## Stall Root-Cause Classification (>16.67 ms)",
            "",
            f"- **Total stalled frames**: {rc['stalled_frames_gt_16_67ms']} (dominant: `{rc['dominant_cause']}`)",
        ]
    )
    for cause, info in rc["causes"].items():
        lines.append(f"- `{cause}`: {info['count']} frames ({info['pct_of_stalls']:.1f}%)")

    lines.extend(
        [
            "",
            "## Slowest 30 Frames",
            "",
            "| # | Scenario | ts (ms) | Frame (ms) | GPU (ms) | Queue (ms) | WUS (ms) | M2V (ms) | Latch (ms) | Root Cause | Detail |",
            "| ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- | --- |",
        ]
    )
    for fr in summary["slowest_frames"]:
        gpu_s = f"{fr['gpu_exec_ms']:.2f}" if gpu_present else "N/A"
        wus_s = f"{fr['wus_wait_ms']:.2f}" if wus_present else "N/A"
        m2v_s = f"{fr['m2v_encode_ms']:.2f}" if m2v_present else "N/A"
        lines.append(
            f"| {fr['frame_idx']} | {fr['scenario_name']} | {fr['latch_ts_ms']:.1f} | "
            f"{fr['frame_time_ms']:.2f} | {gpu_s} | {fr['kmd_queue_wait_ms']:.2f} | "
            f"{wus_s} | {m2v_s} | {fr['dpu_latch_wait_ms']:.2f} | "
            f"`{fr['root_cause']}` | {fr['root_cause_detail']} |"
        )
    return "\n".join(lines) + "\n"


def _build_synthetic_prf1() -> bytes:
    """Build a deterministic synthetic PRF1 trace exercising all 16 events, 2 scenarios,
    a 2.5s idle/screen-off pause, and 4 distinct stall root causes."""
    tb_hz = 24_000_000
    gpu_hz = 19_200_000
    ev_list: list[tuple[int, int, int, int, int, int, int]] = []

    def ms_to_tb(ms: float) -> int:
        return int(round(ms * tb_hz / 1000.0))

    def ms_to_gpu(ms: float) -> int:
        return int(round(ms * gpu_hz / 1000.0))

    def emit(t_ms: float, ev_type: int, pid: int = 100, cpu_flags: int = 1, arg0: int = 0, arg1: int = 0, aux: int = 0) -> None:
        ev_list.append((ms_to_tb(t_ms), pid, ev_type, cpu_flags, arg0, arg1, aux))

    t = 100.0
    fence = 1
    swap = 1

    # Scenario 1: HOME_SWIPE (40 frames: mostly 8.33ms, plus 2 KMD queue backlog stalls, 1 WUS stall, and a 2.5s idle gap)
    emit(t, EVT_SCENARIO_MARKER, 0, 0, 1, SCENARIO_PHASE_START, 0)
    emit(t + 1.0, EVT_CPU_FREQ_CHANGE, 0, 0, 0, 2400, 0)
    emit(t + 2.0, EVT_CPU_FREQ_CHANGE, 0, 0, 1, 3014, 0)
    t += 5.0

    for i in range(40):
        # Inject a genuinely quiet 2500ms screen-off / idle pause before frame 20
        # (finger lifted at end of frame 19, 0 touches during gap -> must be excluded!).
        if i == 20:
            t += 2500.0
        # Inject a 291ms inter-swipe static pause (finger UP -> 225ms quiet -> new TOUCH_DOWN -> 66ms drag slop) before frame 34
        if i == 34:
            emit(t + 1.0, EVT_TOUCH_REPORT, 0, 0, i, (1 << 24) | (0 << 16) | (3 << 8), 0)
            t += 225.0
            emit(t, EVT_TOUCH_REPORT, 0, 0, i, (1 << 24) | (1 << 16) | (1 << 8), 0)
            t += 57.67
        dt = 8.33
        gpu_ms = 2.8
        qwait_ms = 0.6
        wus_ms = 0.0
        latch_wait_ms = 1.2

        if i in (10, 11):
            # Injected KMD_QUEUE_BACKLOG stall
            dt = 36.0
            gpu_ms = 3.5
            qwait_ms = 24.0
            latch_wait_ms = 2.0
        elif i == 28:
            # Injected METAL_WUS_SYNC_WAIT stall
            dt = 42.0
            gpu_ms = 3.0
            qwait_ms = 1.0
            wus_ms = 22.0
            latch_wait_ms = 1.5

        t_frame_end = t + dt
        if i == 0 or i == 21:
            emit(t + 0.5, EVT_TOUCH_REPORT, 0, 0, i, (1 << 24) | (1 << 16) | (1 << 8), 0)
            emit(t + 0.8, EVT_HID_DISPATCH, 0, 0, i, 0, ms_to_tb(0.15))
        elif i != 20 and i % 2 == 0:
            emit(t + 0.5, EVT_TOUCH_REPORT, 0, 0, i, (1 << 24) | (1 << 16) | (2 << 8), 0)
            emit(t + 0.8, EVT_HID_DISPATCH, 0, 0, i, 0, ms_to_tb(0.15))
        emit(t + 1.0, EVT_METAL_COMMIT, 200, 2, swap, 0x100 + (i & 3), 0)
        if wus_ms > 0.0:
            emit(t + 1.2 + wus_ms, EVT_METAL_WUS_WAIT, 200, 2, 1, int(wus_ms * 1000), ms_to_tb(wus_ms))
        emit(t + 1.5, EVT_M2V_ENCODE_DONE, 200, 2, swap, 600, ms_to_tb(0.6))
        t_rb = t_frame_end - latch_wait_ms - gpu_ms - qwait_ms
        emit(t_rb - 0.1, EVT_KMD_SUBMIT_ENTER, 200, 0x100 | (i & 7), (1 | (1 << 16)), 4, (2 << 32) | 2)
        emit(t_rb - 0.05, EVT_KMD_LOCK_ACQUIRED, 200, 0x100 | (i & 7), 1, ms_to_tb(0.05), ms_to_tb(0.05))
        emit(t_rb, EVT_KMD_RB_WRITE, 200, 0x100 | (i & 7), fence, (1 | (8 << 16)), (256 << 32) | 199)
        t_gpu_done = t_frame_end - latch_wait_ms
        # Real KMD behavior: FENCE_IRQ arrives immediately at t_gpu_done, whereas GPU_EXEC_SPAN
        # is retired lazily 250ms later on a subsequent submit! Queue wait MUST ignore lazy GPU_EXEC.ts.
        emit(t_gpu_done, EVT_FENCE_IRQ, 0, FLAG_IRQ_CTX | 1, fence, 100, ms_to_tb(0.1))
        emit(t_gpu_done + 250.0, EVT_GPU_EXEC_SPAN, 200, FLAG_GPU_CLK | 0x102, fence, int(gpu_ms * 1000), ms_to_gpu(gpu_ms))
        emit(t_gpu_done - 0.1, EVT_DPU_VALIDATE, 0, 0x101, swap, fence, ((0x100 + (i & 3)) << 32) | (swap << 16) | 120)
        emit(t_gpu_done, EVT_DPU_FLIP_SUBMIT, 0, 0x2001, swap, fence, (swap << 48) | (140 << 32) | 300)
        emit(t_frame_end, EVT_DPU_LATCH, 0, 0x0001, swap, swap, (200 << 48) | (0 << 32) | int(latch_wait_ms * 1000))
        emit(
            t_frame_end - 0.5,
            EVT_RENDER_PASS_STATS,
            200,
            RP_FLAG_GMEM | RP_FLAG_STORE,
            (3504 << 16) | 2190,
            0,
            (18 | (120 << 16) | (2_400_000 << 32)),
        )
        if i == 19:
            # Lift finger cleanly before the 2500ms quiet screen-off idle gap
            emit(t_frame_end + 0.2, EVT_TOUCH_REPORT, 0, 0, i, (1 << 24) | (0 << 16) | (3 << 8), 0)

        t = t_frame_end
        fence += 1
        swap += 1

    emit(t + 1.0, EVT_TOUCH_REPORT, 0, 0, 39, (1 << 24) | (0 << 16) | (3 << 8), 0)
    emit(t + 2.0, EVT_SCENARIO_MARKER, 0, 0, 1, SCENARIO_PHASE_STOP, 0)
    t += 800.0  # Gap between scenarios

    # Scenario 2: CONTROL_CENTER (25 frames: GPU_EXEC_BOUND blur stalls + DPU_LATCH_OVERSHOOT stall)
    emit(t, EVT_SCENARIO_MARKER, 0, 0, 2, SCENARIO_PHASE_START, 0)
    emit(t + 1.0, EVT_CPU_FREQ_CHANGE, 0, 0, 1, 3200, 0)
    t += 5.0

    for i in range(25):
        dt = 8.33
        gpu_ms = 4.5
        qwait_ms = 0.5
        latch_wait_ms = 1.0
        rp_flags = RP_FLAG_GMEM | RP_FLAG_LOAD | RP_FLAG_STORE

        if i in (5, 6, 7):
            # Injected GPU_EXEC_BOUND blur stall
            dt = 28.0
            gpu_ms = 21.0
            qwait_ms = 1.0
            latch_wait_ms = 1.5
            rp_flags = RP_FLAG_SYSMEM | RP_FLAG_LOAD | RP_FLAG_STORE
        elif i == 15:
            # Injected DPU_LATCH_OVERSHOOT stall
            dt = 55.0
            gpu_ms = 3.2
            qwait_ms = 0.8
            latch_wait_ms = 44.0

        t_frame_end = t + dt
        t_rb = t_frame_end - latch_wait_ms - gpu_ms - qwait_ms
        t_gpu_done = t_frame_end - latch_wait_ms
        emit(t_rb - 0.05, EVT_KMD_SUBMIT_ENTER, 200, 0x107, (1 | (1 << 16)), 2, (0 << 32) | 1)
        emit(t_rb, EVT_KMD_RB_WRITE, 200, 0x107, fence, (2 | (10 << 16)), (512 << 32) | 200)
        emit(t_gpu_done, EVT_FENCE_IRQ, 0, FLAG_IRQ_CTX | 1, fence, 50, ms_to_tb(0.05))
        emit(t_gpu_done + 180.0, EVT_GPU_EXEC_SPAN, 200, FLAG_GPU_CLK | 0x107, fence, int(gpu_ms * 1000), ms_to_gpu(gpu_ms))
        emit(t_gpu_done - 0.1, EVT_DPU_VALIDATE, 0, 0x101, swap, fence, ((0x200 + (i & 3)) << 32) | (swap << 16) | 90)
        emit(t_gpu_done, EVT_DPU_FLIP_SUBMIT, 0, 0x2001, swap, fence, (swap << 48) | (100 << 32) | 400)
        emit(t_frame_end, EVT_DPU_LATCH, 0, 0x0001, swap, swap, (180 << 48) | (0 << 32) | int(latch_wait_ms * 1000))
        emit(t_frame_end - 0.3, EVT_RENDER_PASS_STATS, 200, rp_flags, (3504 << 16) | 2190, 0, (40 | (160 << 16) | (3_200_000 << 32)))
        t = t_frame_end
        fence += 1
        swap += 1

    emit(t + 2.0, EVT_SCENARIO_MARKER, 0, 0, 2, SCENARIO_PHASE_STOP, 0)

    hdr_bytes = PRF1_HEADER_STRUCT.pack(
        PRF1_MAGIC,
        PRF1_VERSION,
        PRF1_HEADER_BYTES,
        PRF1_EVENT_BYTES,
        tb_hz,
        gpu_hz,
        65536,
        len(ev_list),
        len(ev_list),
        0,
        0,
        HDR_FLAG_ALLOCATED,
        0,
    )
    body = b"".join(PRF1_EVENT_STRUCT.pack(*ev) for ev in ev_list)
    return hdr_bytes + body


def run_self_test() -> int:
    raw = _build_synthetic_prf1()
    hdr, events = parse_prf1_bytes(raw)
    summary, frames, perfetto_events = analyze_trace(hdr, events)

    # 1. Verify validity, scenario count & quiet idle exclusion
    assert summary["schema_version"] == SCHEMA_VERSION
    assert summary["validity"]["valid"] is True
    assert summary["validity"]["status"] == "VALID"
    assert summary["validity"]["invalid_reasons"] == []
    assert summary["validity"]["missing_scenarios"] == []
    assert summary["validity"]["active_freeze_count"] == 0
    assert summary["validity"]["user_event_counts"]["RENDER_PASS_STATS"] == 65
    assert set(summary["scenarios"].keys()) == {"HOME_SWIPE", "CONTROL_CENTER"}, summary["scenarios"].keys()
    hs = summary["scenarios"]["HOME_SWIPE"]
    cc = summary["scenarios"]["CONTROL_CENTER"]
    # HOME_SWIPE had 40 latches -> 39 intervals, minus 1 excluded quiet 2.5s idle pause = 38 active frames!
    assert hs["frame_count"] == 38, f"expected 38 active HOME_SWIPE frames, got {hs['frame_count']}"
    assert hs["idle_excluded_s"] >= 2.4, f"expected >=2.4s idle excluded, got {hs['idle_excluded_s']}"
    # CONTROL_CENTER had 25 latches -> 24 active frames
    assert cc["frame_count"] == 24, f"expected 24 CONTROL_CENTER frames, got {cc['frame_count']}"
    assert summary["overall"]["frame_count"] == 62

    # 2. Verify jank counts & root causes (plus active_gesture inter-swipe pause exclusion!)
    assert hs["jank_counts"]["gt_33_33ms"] == 4, hs["jank_counts"]  # 2 queue + 1 WUS + 1 291ms inter-swipe gap
    assert hs["active_gesture"]["excluded_inter_gesture_pauses"] >= 1, hs["active_gesture"]
    assert hs["active_gesture"]["jank_counts"]["gt_100ms"] == 0, hs["active_gesture"]
    assert hs["active_gesture"]["frame_time_ms"]["max"] < 50.0, hs["active_gesture"]
    assert hs["active_touch"]["frame_time_ms"]["p50"] > 0.0, hs["active_touch"]
    assert cc["jank_counts"]["gt_16_67ms"] == 4, cc["jank_counts"]
    assert cc["jank_counts"]["gt_50ms"] == 1, cc["jank_counts"]

    causes = summary["overall"]["stall_causes"]
    assert causes.get("KMD_QUEUE_BACKLOG") == 2, causes
    assert causes.get("METAL_WUS_SYNC_WAIT") == 1, causes
    assert causes.get("GPU_EXEC_BOUND") == 3, causes
    assert causes.get("DPU_LATCH_OVERSHOOT") == 1, causes
    assert summary["stall_root_cause_summary"]["stalled_frames_gt_16_67ms"] == 8

    # 3. Verify stage latency schema & values (including lazy GPU_EXEC_SPAN immunity!)
    for key in (
        "gpu_exec_ms",
        "kmd_queue_wait_ms",
        "kmd_sw_wait_ms",
        "gpu_rb_queue_wait_ms",
        "kmd_lock_wait_ms",
        "wus_wait_ms",
        "dpu_latch_wait_ms",
        "touch_to_latch_ms",
        "hid_dispatch_ms",
        "hid_to_metal_ms",
        "m2v_encode_ms",
        "fence_irq_delay_ms",
    ):
        st = summary["overall"]["stage_latencies_ms"][key]
        assert set(st.keys()) == {"count", "mean", "p50", "p95", "p99", "max"}
    # Lazy GPU_EXEC_SPAN was delayed by +180..250ms, so true gpu_rb_queue_wait_ms P50 MUST stay < 2ms (not ~250ms!)
    assert hs["stage_latencies_ms"]["gpu_rb_queue_wait_ms"]["p50"] < 2.0, hs["stage_latencies_ms"]["gpu_rb_queue_wait_ms"]
    assert hs["stage_latencies_ms"]["gpu_rb_queue_wait_ms"]["max"] >= 23.0, hs["stage_latencies_ms"]["gpu_rb_queue_wait_ms"]
    assert hs["stage_latencies_ms"]["gpu_rb_queue_wait_ms"]["max"] < 30.0, hs["stage_latencies_ms"]["gpu_rb_queue_wait_ms"]
    assert cc["stage_latencies_ms"]["gpu_rb_queue_wait_ms"]["max"] < 3.0, cc["stage_latencies_ms"]["gpu_rb_queue_wait_ms"]
    assert hs["stage_latencies_ms"]["wus_wait_ms"]["max"] >= 21.5
    assert cc["stage_latencies_ms"]["gpu_exec_ms"]["max"] >= 20.5
    assert cc["stage_latencies_ms"]["dpu_latch_wait_ms"]["max"] >= 43.0
    assert summary["overall"]["cpu_opp"]["transitions"] == 3
    assert summary["overall"]["compositor_cpu_dist"]["total"] == 65
    assert summary["overall"]["gpu_opp_dist"]["by_opp"] == {"8": 40, "10": 25}
    assert hs["active_touch"]["frame_count"] == 38
    assert cc["render_pass_stats"]["sysmem_passes"] == 3
    assert hs["render_pass_stats"]["gmem_passes"] == 40
    assert summary["overall"]["render_pass_stats"]["top_rt_dims"][0]["dims"] == "3504x2190"

    # 4. Verify slowest 30 frames ordering & file exports (JSON, CSV, Perfetto, Markdown)
    assert len(summary["slowest_frames"]) == 30
    assert summary["slowest_frames"][0]["active_gesture"] is False  # 291ms inter-swipe pause!
    assert summary["slowest_frames"][1]["root_cause"] == "DPU_LATCH_OVERSHOOT"
    assert summary["slowest_frames"][2]["root_cause"] == "METAL_WUS_SYNC_WAIT"
    md_preview = render_markdown(summary)
    assert "## Active-Gesture Breakdown" in md_preview
    assert "## Render Pass Stats (GMEM vs SYSMEM)" in md_preview
    assert "3504x2190" in md_preview

    with tempfile.TemporaryDirectory(prefix="tb376fc-perf-selftest-") as td:
        tdir = Path(td)
        prf_path = tdir / "synth.prf1"
        json_path = tdir / "summary.json"
        csv_path = tdir / "frames.csv"
        perfetto_path = tdir / "trace.perfetto.json"
        md_path = tdir / "report.md"

        prf_path.write_bytes(raw)
        json_path.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        write_csv(csv_path, frames)
        write_perfetto(perfetto_path, summary, perfetto_events)
        md_path.write_text(render_markdown(summary), encoding="utf-8")

        loaded_json = json.loads(json_path.read_text(encoding="utf-8"))
        assert loaded_json["overall"]["frame_count"] == 62
        with csv_path.open("r", encoding="utf-8") as cf:
            rows = list(csv.DictReader(cf))
        assert len(rows) == 62
        loaded_perf = json.loads(perfetto_path.read_text(encoding="utf-8"))
        phases = {e["ph"] for e in loaded_perf["traceEvents"]}
        assert {"M", "X", "i", "C"}.issubset(phases), phases

    # 5. Verify empty valid trace (0 events -> INVALID) & corrupted magic rejection
    empty_hdr = PRF1_HEADER_STRUCT.pack(
        PRF1_MAGIC, PRF1_VERSION, PRF1_HEADER_BYTES, PRF1_EVENT_BYTES,
        24_000_000, 19_200_000, 65536, 0, 0, 0, 0, 0, 0
    )
    eh, ee = parse_prf1_bytes(empty_hdr)
    es, ef, _ = analyze_trace(eh, ee)
    assert es["overall"]["frame_count"] == 0 and len(ef) == 0
    assert es["header"]["frame_source"] == "NONE"
    assert es["validity"]["valid"] is False
    assert es["validity"]["status"] == "INVALID"
    assert len(es["validity"]["invalid_reasons"]) >= 3
    empty_md = render_markdown(es)
    assert "**INVALID**" in empty_md and "N/A" in empty_md

    try:
        parse_prf1_bytes(b"NOPE" + empty_hdr[4:])
        raise AssertionError("expected ValueError on bad PRF1 magic")
    except ValueError:
        pass

    print(
        f"PASS: analyze_perf_trace --self-test "
        f"(frames={summary['overall']['frame_count']}, "
        f"idle_excluded={summary['overall']['idle_excluded_s']:.2f}s, "
        f"stalls={summary['stall_root_cause_summary']['stalled_frames_gt_16_67ms']}, "
        f"perfetto_events={len(perfetto_events)})"
    )
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Analyze TB376FC PRF1 binary performance traces.")
    ap.add_argument("input", nargs="?", type=Path, help="Input .prf1 binary trace file")
    ap.add_argument("--json-out", type=Path, default=None, help="Output JSON summary path")
    ap.add_argument("--csv-out", type=Path, default=None, help="Output per-frame CSV path")
    ap.add_argument("--perfetto-out", type=Path, default=None, help="Output Perfetto/Chrome trace JSON path")
    ap.add_argument("--markdown-out", type=Path, default=None, help="Output Markdown summary path")
    ap.add_argument("--idle-gap-ms", type=float, default=DEFAULT_IDLE_GAP_MS, help="Inter-frame gap threshold (ms) treated as idle/screen-off when genuinely quiet")
    ap.add_argument("--touch-idle-gap-ms", type=float, default=DEFAULT_TOUCH_IDLE_GAP_MS, help="Quiet zero-touch inter-frame gap threshold (ms) treated as idle (0 to disable)")
    ap.add_argument("--min-frames", type=int, default=DEFAULT_MIN_FRAMES, help="Minimum overall active frame count required for VALID status (default: 10)")
    ap.add_argument("--allow-truncated", action="store_true", help="Parse complete events even if file is truncated")
    ap.add_argument("--print-json", action="store_true", help="Print JSON summary to stdout")
    ap.add_argument("--self-test", action="store_true", help="Run built-in synthetic trace verification suite")
    args = ap.parse_args(argv)

    if args.self_test:
        return run_self_test()
    if args.input is None:
        ap.error("input .prf1 trace path is required unless --self-test is passed")

    raw = args.input.read_bytes()
    hdr, events = parse_prf1_bytes(raw, allow_truncated=args.allow_truncated)
    summary, frames, perfetto_events = analyze_trace(
        hdr,
        events,
        idle_gap_ms=args.idle_gap_ms,
        touch_idle_gap_ms=args.touch_idle_gap_ms,
        min_frames=args.min_frames,
    )

    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    if args.csv_out is not None:
        write_csv(args.csv_out, frames)
    if args.perfetto_out is not None:
        write_perfetto(args.perfetto_out, summary, perfetto_events)
    if args.markdown_out is not None:
        args.markdown_out.parent.mkdir(parents=True, exist_ok=True)
        args.markdown_out.write_text(render_markdown(summary), encoding="utf-8")

    if args.print_json:
        print(json.dumps(summary, indent=2))
    else:
        print(render_markdown(summary), end="")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
