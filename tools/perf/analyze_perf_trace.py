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
from bisect import bisect_left, bisect_right
from collections import Counter, defaultdict
import csv
from dataclasses import asdict, dataclass, field
import json
import math
from pathlib import Path
import struct
import sys
import tempfile
from typing import Any, Sequence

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
HDR_FLAG_LEAN = 1 << 4

FLAG_IRQ_CTX = 0x0010
FLAG_GPU_CLK = 0x0020
FLAG_END = 0x0040
FLAG_BEGIN = 0x0080

RP_FLAG_GMEM = 0x0100
RP_FLAG_SYSMEM = 0x0200
RP_FLAG_LOAD = 0x0400
RP_FLAG_STORE = 0x0800
RP_FLAG_AGGREGATED = 0x1000
# V2 per-pass flags on EVT_RENDER_PASS_GPU_SPAN (18)
RP_FLAG_UBWC_COLOR = 0x1000
RP_FLAG_BLEND_EN = 0x2000
RP_FLAG_HAS_DEPTH = 0x4000
RP_FLAG_PASS_FLAGS_V2 = 0x8000

M2V_FLAG_SPLIT_V2 = 0x0100
M2V_FLAG_COMPOSITOR = 0x0200
M2V_FLAG_ASYNC_ENC = 0x0400
M2V_FLAG_TRUE_THREAD_CPU = 0x0800
M2V_FLAG_WALL_DETAIL = 0x1000

BIND_FLAG_COALESCED = 0x0100

SHADER_META_FLAG_STATIC_V2 = 0x0080
SHADER_META_FLAG_GMEM = 0x0100
SHADER_META_FLAG_HAS_DEPTH = 0x0200
SHADER_META_FLAG_BLEND_EN = 0x0400
SHADER_META_FLAG_HAS_SPILLS = 0x0800
SHADER_META_FLAG_LOAD_OP_LOAD = 0x1000
SHADER_META_FLAG_STORE_OP_STORE = 0x2000
SHADER_META_FLAG_IS_COMPUTE = 0x4000
SHADER_META_FLAG_UBWC_COLOR = 0x8000

CAUSAL_EDGE_TOLERANCE_MS = 0.05
CAUSAL_MISBIND_WARN_THRESHOLD_MS = 1.0
CAUSAL_MISBIND_WARN_THRESHOLD_PCT = 5.0
EXCESS_TIME_BUDGET_MS = 33.33
FOUR_SCENE_CONTINUITY_SCENARIOS: tuple[str, ...] = (
    "HOME_SWIPE",
    "CONTROL_CENTER",
    "TODAY_VIEW",
    "MULTITASK_SWITCH",
)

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
EVT_METAL_CPU_DETAIL = 17
EVT_RENDER_PASS_GPU_SPAN = 18
EVT_THERMAL_SAMPLE = 19
EVT_METAL_CB_FENCE_BIND = 20
EVT_SHADER_META = 21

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
    EVT_METAL_CPU_DETAIL: "METAL_CPU_DETAIL",
    EVT_RENDER_PASS_GPU_SPAN: "RENDER_PASS_GPU_SPAN",
    EVT_THERMAL_SAMPLE: "THERMAL_SAMPLE",
    EVT_METAL_CB_FENCE_BIND: "METAL_CB_FENCE_BIND",
    EVT_SHADER_META: "SHADER_META",
}

VK_FORMAT_NAMES: dict[int, str] = {
    0: "UNDEFINED",
    4: "R5G6B5_UNORM",
    9: "R8_UNORM",
    16: "R8G8_UNORM",
    37: "RGBA8_UNORM",
    43: "RGBA8_SRGB",
    44: "BGRA8_UNORM",
    50: "BGRA8_SRGB",
    58: "A2R10G10B10_UNORM",
    64: "A2B10G10R10_UNORM",
    70: "R16_UNORM",
    76: "R16_SFLOAT",
    77: "R16G16_UNORM",
    83: "R16G16_SFLOAT",
    91: "RGBA16_UNORM",
    97: "RGBA16F",
    100: "R32_SFLOAT",
    103: "R32G32_SFLOAT",
    109: "RGBA32F",
    122: "B10G11R11_UFLOAT",
    124: "D16_UNORM",
    126: "D32_SFLOAT",
    127: "S8_UINT",
    129: "D24_UNORM_S8_UINT",
    130: "D32_SFLOAT_S8_UINT",
}


def vk_format_name(fmt: int) -> str:
    return VK_FORMAT_NAMES.get(fmt, f"VK_FMT_{fmt}")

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
SCENARIO_PHASE_TRANSITION = 3

PHASE_ID_NONE = 0
PHASE_ID_DOWN = 1
PHASE_ID_DRAG = 2
PHASE_ID_CONSTANT_HOLD = 3
PHASE_ID_RELEASE = 4
PHASE_ID_INERTIA = 5
PHASE_ID_TRANSITION = 6
PHASE_ID_IDLE = 7

PHASE_NAMES: dict[int, str] = {
    PHASE_ID_NONE: "unknown",
    PHASE_ID_DOWN: "down",
    PHASE_ID_DRAG: "drag",
    PHASE_ID_CONSTANT_HOLD: "constant_hold",
    PHASE_ID_RELEASE: "release",
    PHASE_ID_INERTIA: "inertia",
    PHASE_ID_TRANSITION: "transition",
    PHASE_ID_IDLE: "idle",
}

ACTIVE_MOTION_PHASES: frozenset[str] = frozenset({"down", "drag", "release", "inertia"})

SCENARIO_SUBSTEP_NAMES: dict[int, dict[int, str]] = {
    2: {1: "open_drag", 2: "live_scrub", 3: "dismiss"},
    3: {1: "open", 2: "scrub", 3: "flick_up", 4: "flick_down", 5: "return_left"},
    4: {1: "ascent", 2: "ease_out", 3: "hold", 4: "scrub", 5: "dismiss_tap", 6: "dismiss_swipe"},
    5: {1: "osc_up", 2: "osc_down", 3: "flick_up", 4: "flick_down"},
}

VERTICAL_SCROLL_SPLASH_MAX_WINDOW_MS = 6000.0
VERTICAL_SCROLL_STEADY_FRAME_MS = 20.0
VERTICAL_SCROLL_STEADY_STREAK = 5

SETTINGS_APP_TOKENS: frozenset[str] = frozenset({
    "settings",
    "preferences",
    "com.apple.preferences",
    "com.apple.settings",
})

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
class MetalCbRecord:
    pid: int
    commit_index: int
    kmd_fence_id: int = 0
    kmd_fence_ids: list[int] = field(default_factory=list)
    candidate_kmd_fence_ids: list[int] = field(default_factory=list)
    rejected_fence_edges: list[tuple[int, str]] = field(default_factory=list)
    surface_id: int = 0
    is_compositor: bool = False
    is_async: bool = False
    is_split_v2: bool = False
    is_true_thread_cpu: bool = False
    commit_ts_ms: float | None = None
    encode_done_ts_ms: float | None = None
    encode_cpu_ms: float = 0.0
    caller_cpu_ms: float = 0.0
    encode_wall_ms: float = 0.0
    caller_wall_ms: float = 0.0
    caller_preempt_or_wait_ms: float = 0.0
    queue_wait_ms: float = 0.0
    commit_wall_ms: float = 0.0
    cb_lifetime_ms: float = 0.0
    has_encode_done: bool = False
    has_cpu_detail: bool = False
    has_wall_detail: bool = False

    def critical_cpu_ms(self) -> float:
        # Note: for async CBs, max(encode, caller) is an overlap estimate, not a measured critical path.
        if self.is_async:
            return max(self.encode_cpu_ms, self.caller_cpu_ms)
        return self.encode_cpu_ms + self.caller_cpu_ms

    def created_ts_ms(self) -> float | None:
        inferred: float | None = None
        if (
            self.encode_done_ts_ms is not None
            and self.cb_lifetime_ms > 0.0
            and (self.has_cpu_detail or not self.is_split_v2)
        ):
            inferred = self.encode_done_ts_ms - self.cb_lifetime_ms
        if inferred is not None and self.commit_ts_ms is not None:
            return min(inferred, self.commit_ts_ms)
        if inferred is not None:
            return inferred
        if self.commit_ts_ms is not None:
            return self.commit_ts_ms
        return None


@dataclass
class ContactEpisode:
    episode_id: int
    down_ts_ms: float
    up_ts_ms: float | None = None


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
    metal_encode_cpu_ms: float
    metal_caller_cpu_ms: float
    metal_queue_wait_ms: float
    metal_commit_wall_ms: float
    metal_cb_lifetime_ms: float
    m2v_split_v2: bool
    m2v_true_thread_cpu: bool
    encode_thread_wall_ms: float
    caller_wall_ms: float
    caller_preempt_or_wait_ms: float
    hid_to_metal_ms: float
    fence_irq_delay_ms: float
    dpu_latch_wait_ms: float
    touch_to_latch_ms: float
    last_touch_to_latch_ms: float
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
    phase: str = "unknown"
    substep: str = ""
    phase_source: str = "none"
    input_span_ms: float = 0.0
    touch_move_count: int = 0
    touch_stationary_moves: int = 0
    touch_displacement_px: float = 0.0
    rejected_cb_edges: int = 0
    contact_episode_id: int = 0


def phase_name_for(phase_id: int) -> str:
    return PHASE_NAMES.get(phase_id, "unknown")


def substep_name_for(scenario_id: int, substep_id: int) -> str:
    if substep_id == 0:
        return ""
    table = SCENARIO_SUBSTEP_NAMES.get(scenario_id)
    if table and substep_id in table:
        return table[substep_id]
    return f"substep_{substep_id}"


def _compute_excess_time_stats(frames: list[FrameRecord]) -> dict[str, Any]:
    excess_ms = sum(max(f.frame_time_ms - EXCESS_TIME_BUDGET_MS, 0.0) for f in frames)
    dur_ms = sum(f.frame_time_ms for f in frames)
    dur_min = dur_ms / 60000.0
    rate_per_min = (excess_ms / dur_min) if dur_min > 0.0 else 0.0
    return {
        "excess_time_gt_33_33ms_ms": round(excess_ms, 4),
        "excess_time_ms_per_min": round(rate_per_min, 4),
        "active_motion_s": round(dur_ms / 1000.0, 4),
    }


def _extract_phase_markers(
    events: list[PerfEvent],
    windows: list[tuple[int, float, float]],
) -> tuple[list[tuple[float, int, int, int, int, int]], dict[int, list[tuple[float, int, int, int]]]]:
    """Extract explicit SCENARIO_MARKER phase transitions (arg1 == 3).

    Returns (all_markers, markers_by_window_idx) where each per-window entry is
    (ts_ms, scenario_id, phase_id, substep_id).
    """
    all_markers: list[tuple[float, int, int, int, int, int]] = []
    by_win: dict[int, list[tuple[float, int, int, int]]] = defaultdict(list)
    for ev in events:
        if ev.ev_type != EVT_SCENARIO_MARKER or ev.arg1 != SCENARIO_PHASE_TRANSITION:
            continue
        sid = ev.arg0
        phase_id = ev.aux & 0xFF
        substep_id = (ev.aux >> 8) & 0xFF
        rep_idx = (ev.aux >> 16) & 0xFFFF
        profile_id = (ev.aux >> 32) & 0xFFFF
        all_markers.append((ev.ts_ms, sid, phase_id, substep_id, rep_idx, profile_id))
        _, win_idx = _scenario_for_ts(ev.ts_ms, windows)
        by_win[win_idx].append((ev.ts_ms, sid, phase_id, substep_id))
    return all_markers, by_win


def _resolve_explicit_phase_for_interval(
    win_markers: list[tuple[float, int, int, int]],
    start_ms: float,
    end_ms: float,
    scenario_id: int,
) -> tuple[str, str]:
    """Return dominant-duration (phase_name, substep_name) across [start_ms, end_ms]."""
    if not win_markers or end_ms <= start_ms:
        return "unknown", ""
    cur_phase = PHASE_ID_NONE
    cur_substep = 0
    durations: dict[tuple[int, int], float] = defaultdict(float)
    seg_start = start_ms
    for m_ts, _m_sid, m_phase, m_sub in win_markers:
        if m_ts <= start_ms:
            cur_phase = m_phase
            cur_substep = m_sub
            continue
        if m_ts >= end_ms:
            break
        if m_ts > seg_start:
            durations[(cur_phase, cur_substep)] += (m_ts - seg_start)
            seg_start = m_ts
        cur_phase = m_phase
        cur_substep = m_sub
    if end_ms > seg_start:
        durations[(cur_phase, cur_substep)] += (end_ms - seg_start)
    if not durations:
        return phase_name_for(cur_phase), substep_name_for(scenario_id, cur_substep)
    # Pick dominant phase+substep by overlap duration (preferring known over unknown on ties)
    best_key = max(durations.items(), key=lambda kv: (kv[1], 1 if kv[0][0] != PHASE_ID_NONE else 0))[0]
    return phase_name_for(best_key[0]), substep_name_for(scenario_id, best_key[1])


_EVIDENCE_ERROR_STATUS_TOKENS: frozenset[str] = frozenset({
    "error",
    "err",
    "fail",
    "failed",
    "invalid",
    "unverified",
    "safari",
    "home",
    "unknown",
    "aborted",
    "timeout",
})
_EVIDENCE_PASS_STATUS_TOKENS: frozenset[str] = frozenset({
    "pass",
    "passed",
    "ok",
    "valid",
    "verified",
    "settings",
    "preferences",
    "true",
})


def _evidence_frames_confirm_settings(frames: Any, doc: dict[str, Any]) -> bool:
    """When structured scene frames are present, confirm Settings capture is included."""
    if not isinstance(frames, list) or len(frames) == 0:
        return True
    has_tag_or_name = any(
        isinstance(f, dict) and ("tag" in f or "name" in f)
        for f in frames
    )
    if not has_tag_or_name:
        return True
    for f in frames:
        if not isinstance(f, dict):
            continue
        raw_tag = f.get("tag")
        if raw_tag is not None:
            try:
                if int(raw_tag) in (65, 66):
                    return True
            except (TypeError, ValueError):
                pass
        fname = str(f.get("name", "") or "").strip().lower()
        if "settings" in fname or "preferences" in fname:
            return True
    if (
        doc.get("settings_verified") is True
        or doc.get("settings_ok") is True
        or doc.get("settings_passed") is True
        or str(doc.get("foreground_app", "") or "").strip().lower() in SETTINGS_APP_TOKENS
        or str(doc.get("observed_app", "") or "").strip().lower() in SETTINGS_APP_TOKENS
    ):
        return True
    return False


def validate_foreground_settings_evidence(
    evidence: str | Path | None,
    *,
    base_dirs: Sequence[Path] = (),
) -> dict[str, Any]:
    """Strictly validate on-disk JSON visual/app-state evidence for foreground Settings.

    Supports both `visual_summary.json` (with `validation: {valid, status, reasons}` and
    `frames`) and `validate_fbcap` JSON outputs (`valid: true`/`status: "VALID"` or
    `validate_fbcap: "VALID"`), while rejecting missing/unreadable/malformed files,
    non-VALID results, error statuses, and failed Settings checks.
    """
    def _fail(
        reason: str,
        detail: str,
        *,
        resolved_path: str | None = None,
        schema: str | None = None,
        fbcap_status: str | None = None,
    ) -> dict[str, Any]:
        return {
            "valid": False,
            "reason": reason,
            "detail": detail,
            "resolved_path": resolved_path,
            "schema": schema,
            "fbcap_status": fbcap_status,
        }

    if evidence is None or not isinstance(evidence, (str, Path)):
        return _fail("evidence_path_missing", "foreground_settings_evidence is missing or empty")
    raw_ev = str(evidence).strip()
    if not raw_ev:
        return _fail("evidence_path_missing", "foreground_settings_evidence is empty")

    ev_path = Path(raw_ev)
    candidates: list[Path] = []
    if ev_path.is_absolute():
        candidates.append(ev_path)
    else:
        for bd in base_dirs:
            if bd is not None:
                candidates.append(Path(bd) / ev_path)
        candidates.append(ev_path)

    resolved: Path | None = None
    seen: set[str] = set()
    for cand in candidates:
        key = str(cand)
        if key in seen:
            continue
        seen.add(key)
        try:
            if cand.exists() and cand.is_file():
                resolved = cand.resolve()
                break
        except OSError:
            continue

    if resolved is None:
        return _fail("evidence_file_missing", f"evidence file does not exist: {raw_ev}")

    try:
        raw_text = resolved.read_text(encoding="utf-8")
    except (OSError, UnicodeDecodeError) as exc:
        return _fail(
            "evidence_file_unreadable",
            f"failed to read evidence file '{resolved}': {exc}",
            resolved_path=str(resolved),
        )

    try:
        doc = json.loads(raw_text)
    except json.JSONDecodeError as exc:
        return _fail(
            "evidence_invalid_json",
            f"malformed JSON in '{resolved}': {exc}",
            resolved_path=str(resolved),
        )

    if not isinstance(doc, dict):
        return _fail(
            "evidence_invalid_json",
            f"evidence JSON root must be an object in '{resolved}'",
            resolved_path=str(resolved),
        )

    if doc.get("error"):
        return _fail(
            "evidence_error_status",
            f"evidence JSON reports error: {doc.get('error')}",
            resolved_path=str(resolved),
        )

    top_status = doc.get("status")
    if isinstance(top_status, str):
        st_low = top_status.strip().lower()
        if st_low in _EVIDENCE_ERROR_STATUS_TOKENS:
            return _fail(
                "evidence_error_status",
                f"evidence JSON has non-passing top-level status='{top_status}'",
                resolved_path=str(resolved),
                fbcap_status=top_status.strip().upper(),
            )
    elif isinstance(top_status, dict):
        if (
            int(top_status.get("panic_flag", 0) or 0) != 0
            or bool(top_status.get("error"))
            or top_status.get("ok") is False
        ):
            return _fail(
                "evidence_error_status",
                "evidence JSON status object indicates error or panic",
                resolved_path=str(resolved),
            )

    if doc.get("safari_suspected") is True:
        return _fail(
            "evidence_settings_check_failed",
            "evidence JSON flags safari_suspected=true",
            resolved_path=str(resolved),
        )
    for bkey in ("settings_verified", "settings_ok", "settings_passed", "foreground_settings_verified"):
        if doc.get(bkey) is False:
            return _fail(
                "evidence_settings_check_failed",
                f"evidence JSON flags {bkey}=false",
                resolved_path=str(resolved),
            )

    settings_chk = doc.get("settings_check")
    if settings_chk is False:
        return _fail(
            "evidence_settings_check_failed",
            "evidence JSON flags settings_check=false",
            resolved_path=str(resolved),
        )
    elif isinstance(settings_chk, str):
        if settings_chk.strip().lower() not in _EVIDENCE_PASS_STATUS_TOKENS:
            return _fail(
                "evidence_settings_check_failed",
                f"evidence JSON has settings_check='{settings_chk}'",
                resolved_path=str(resolved),
            )
    elif isinstance(settings_chk, dict):
        sc_st = str(settings_chk.get("status", "") or "").strip().lower()
        if (
            settings_chk.get("valid") is False
            or settings_chk.get("passed") is False
            or settings_chk.get("ok") is False
            or settings_chk.get("verified") is False
            or (sc_st and sc_st not in _EVIDENCE_PASS_STATUS_TOKENS)
        ):
            return _fail(
                "evidence_settings_check_failed",
                f"evidence JSON settings_check object failed ({settings_chk})",
                resolved_path=str(resolved),
            )

    for akey in ("foreground_app", "observed_app", "bundle_id", "app"):
        aval = doc.get(akey)
        if isinstance(aval, str) and aval.strip():
            if aval.strip().lower() not in SETTINGS_APP_TOKENS:
                return _fail(
                    "evidence_settings_check_failed",
                    f"evidence JSON reports non-Settings {akey}='{aval}'",
                    resolved_path=str(resolved),
                )

    nested_fg = doc.get("foreground_settings")
    if isinstance(nested_fg, dict):
        n_st = str(nested_fg.get("status", "") or "").strip().lower()
        if (
            nested_fg.get("safari_suspected") is True
            or nested_fg.get("verified") is False
            or nested_fg.get("valid_for_vertical_scroll") is False
            or n_st in _EVIDENCE_ERROR_STATUS_TOKENS
        ):
            return _fail(
                "evidence_settings_check_failed",
                f"evidence JSON nested foreground_settings failed (status='{n_st}')",
                resolved_path=str(resolved),
            )

    if isinstance(doc.get("validation"), dict):
        val = doc["validation"]
        val_valid = val.get("valid")
        val_status = str(val.get("status", "") or "").strip().upper()
        val_reasons = val.get("reasons")
        reasons_ok = val_reasons is None or (isinstance(val_reasons, list) and len(val_reasons) == 0)
        status_ok = (val_status == "VALID") or ("status" not in val and val_valid is True)
        if val_valid is not True or not status_ok or not reasons_ok:
            return _fail(
                "evidence_validation_not_valid",
                f"visual_summary validation failed (valid={val_valid!r}, status={val_status!r}, reasons={val_reasons!r})",
                resolved_path=str(resolved),
                schema="visual_summary",
                fbcap_status=val_status or "INVALID",
            )
        frames = doc.get("frames")
        if not frames and isinstance(val.get("parsed"), dict):
            frames = val["parsed"].get("frames")
        if not _evidence_frames_confirm_settings(frames, doc):
            return _fail(
                "evidence_settings_frame_missing",
                "visual_summary contains scene frames but no Settings capture frame (tag 65/66 or settings name)",
                resolved_path=str(resolved),
                schema="visual_summary",
                fbcap_status="VALID",
            )
        return {
            "valid": True,
            "reason": None,
            "detail": None,
            "resolved_path": str(resolved),
            "schema": "visual_summary",
            "fbcap_status": "VALID",
        }

    if "validate_fbcap" in doc:
        vf = doc["validate_fbcap"]
        vf_ok = False
        vf_st = "INVALID"
        if isinstance(vf, str):
            vf_st = vf.strip().upper()
            vf_ok = vf_st == "VALID"
        elif isinstance(vf, dict):
            vf_st = str(vf.get("status", "") or "").strip().upper()
            vf_reasons = vf.get("reasons")
            reasons_ok = vf_reasons is None or (isinstance(vf_reasons, list) and len(vf_reasons) == 0)
            vf_ok = (vf.get("valid") is True) and (vf_st in ("", "VALID")) and reasons_ok
        if not vf_ok:
            return _fail(
                "evidence_validation_not_valid",
                f"validate_fbcap check is not VALID (value={vf!r})",
                resolved_path=str(resolved),
                schema="validate_fbcap",
                fbcap_status=vf_st or "INVALID",
            )
        frames = doc.get("frames")
        if not frames and isinstance(vf, dict) and isinstance(vf.get("parsed"), dict):
            frames = vf["parsed"].get("frames")
        if not _evidence_frames_confirm_settings(frames, doc):
            return _fail(
                "evidence_settings_frame_missing",
                "validate_fbcap evidence contains scene frames but no Settings capture frame",
                resolved_path=str(resolved),
                schema="validate_fbcap",
                fbcap_status="VALID",
            )
        return {
            "valid": True,
            "reason": None,
            "detail": None,
            "resolved_path": str(resolved),
            "schema": "validate_fbcap",
            "fbcap_status": "VALID",
        }

    if "valid" in doc:
        d_valid = doc.get("valid")
        d_status = str(doc.get("status", "") or "").strip().upper() if isinstance(doc.get("status"), str) else ""
        d_reasons = doc.get("reasons")
        reasons_ok = d_reasons is None or (isinstance(d_reasons, list) and len(d_reasons) == 0)
        status_ok = d_status in ("", "VALID")
        if d_valid is not True or not status_ok or not reasons_ok:
            return _fail(
                "evidence_validation_not_valid",
                f"fbcap validation JSON is not VALID (valid={d_valid!r}, status={d_status!r}, reasons={d_reasons!r})",
                resolved_path=str(resolved),
                schema="validate_fbcap",
                fbcap_status=d_status or "INVALID",
            )
        frames = doc.get("frames")
        if not frames and isinstance(doc.get("parsed"), dict):
            frames = doc["parsed"].get("frames")
        if not _evidence_frames_confirm_settings(frames, doc):
            return _fail(
                "evidence_settings_frame_missing",
                "fbcap validation JSON contains scene frames but no Settings capture frame",
                resolved_path=str(resolved),
                schema="validate_fbcap",
                fbcap_status="VALID",
            )
        return {
            "valid": True,
            "reason": None,
            "detail": None,
            "resolved_path": str(resolved),
            "schema": "validate_fbcap",
            "fbcap_status": "VALID",
        }

    return _fail(
        "evidence_validation_not_valid",
        f"evidence JSON '{resolved}' does not contain a passing visual_summary or validate_fbcap result",
        resolved_path=str(resolved),
    )


def _evaluate_settings_foreground(
    manifest: dict[str, Any] | None,
    scenarios_present: set[str],
    require_settings_foreground: bool,
    *,
    manifest_dir: Path | None = None,
    evidence_root: Path | None = None,
) -> dict[str, Any]:
    """Verify foreground Settings app evidence for VERTICAL_SCROLL & 5-scene aggregate.

    Accepts usb_perf_client.py's manifest['foreground_settings'] schema and common aliases.
    A process that merely exists or an unverified/missing evidence path is insufficient;
    whenever status=='verified', the referenced evidence JSON file is strictly validated
    on disk and downgraded to 'unverified' / valid_for_vertical_scroll=False on failure.
    """
    has_vs = "VERTICAL_SCROLL" in scenarios_present
    if not has_vs:
        return {
            "applicable": False,
            "checked": False,
            "valid": True,
            "status": "NOT_APPLICABLE",
            "effective_status": "not_applicable",
            "valid_for_vertical_scroll": True,
            "observed_app": None,
            "evidence": None,
            "evidence_valid": False,
            "evidence_resolved_path": None,
            "rejection_reason": None,
            "reason": None,
        }

    if manifest is None and not require_settings_foreground:
        return {
            "applicable": True,
            "checked": False,
            "valid": None,
            "status": "UNCHECKED",
            "effective_status": "unchecked",
            "valid_for_vertical_scroll": None,
            "observed_app": None,
            "evidence": None,
            "evidence_valid": False,
            "evidence_resolved_path": None,
            "rejection_reason": None,
            "reason": "no manifest/app-state foreground Settings evidence supplied",
        }

    base_dirs = [d for d in (evidence_root, manifest_dir) if d is not None]

    fs_obj: Any = None
    if isinstance(manifest, dict):
        for key in (
            "foreground_settings",
            "settings_foreground",
            "vertical_scroll_foreground",
            "foreground_app",
            "foreground_bundle_id",
        ):
            if key in manifest and manifest[key] is not None:
                fs_obj = manifest[key]
                break

    if fs_obj is None:
        return {
            "applicable": True,
            "checked": True,
            "valid": False,
            "status": "INVALID",
            "effective_status": "unverified",
            "valid_for_vertical_scroll": False,
            "observed_app": "unknown",
            "evidence": None,
            "evidence_valid": False,
            "evidence_resolved_path": None,
            "rejection_reason": "manifest_foreground_settings_missing",
            "reason": "unknown foreground app (VERTICAL_SCROLL and 5-scene aggregate require verified foreground Settings)",
        }

    if isinstance(fs_obj, str):
        tok = fs_obj.strip()
        tok_low = tok.lower()
        if tok_low in SETTINGS_APP_TOKENS:
            return {
                "applicable": True,
                "checked": True,
                "valid": False,
                "status": "INVALID",
                "effective_status": "unverified",
                "valid_for_vertical_scroll": False,
                "observed_app": tok,
                "evidence": None,
                "evidence_valid": False,
                "evidence_resolved_path": None,
                "rejection_reason": "evidence_path_missing",
                "reason": "bare foreground Settings string lacks validated on-disk visual/app-state evidence JSON",
            }
        return {
            "applicable": True,
            "checked": True,
            "valid": False,
            "status": "INVALID",
            "effective_status": "unverified",
            "valid_for_vertical_scroll": False,
            "observed_app": tok or "unknown",
            "evidence": None,
            "evidence_valid": False,
            "evidence_resolved_path": None,
            "rejection_reason": "wrong_foreground_app",
            "reason": f"foreground app '{tok or 'unknown'}' is not Settings (VERTICAL_SCROLL and 5-scene aggregate INVALID)",
        }

    if not isinstance(fs_obj, dict):
        return {
            "applicable": True,
            "checked": True,
            "valid": False,
            "status": "INVALID",
            "effective_status": "unverified",
            "valid_for_vertical_scroll": False,
            "observed_app": "unknown",
            "evidence": None,
            "evidence_valid": False,
            "evidence_resolved_path": None,
            "rejection_reason": "malformed_foreground_settings",
            "reason": "malformed foreground_settings manifest entry",
        }

    raw_status = str(fs_obj.get("status", "") or "").strip().lower()
    raw_app = str(
        fs_obj.get("foreground_app")
        or fs_obj.get("app")
        or fs_obj.get("bundle_id")
        or fs_obj.get("observed_app")
        or ""
    ).strip()
    app_low = raw_app.lower()
    verified_flag = fs_obj.get("verified")
    valid_vs_flag = fs_obj.get("valid_for_vertical_scroll")
    safari_suspected = bool(fs_obj.get("safari_suspected", False))
    process_exists_only = bool(fs_obj.get("process_exists_only", False))
    evidence = fs_obj.get("evidence") or fs_obj.get("evidence_source")
    manifest_rej = fs_obj.get("rejection_reason")

    if process_exists_only:
        return {
            "applicable": True,
            "checked": True,
            "valid": False,
            "status": "INVALID",
            "effective_status": "unverified",
            "valid_for_vertical_scroll": False,
            "observed_app": raw_app or raw_status or "unknown",
            "evidence": evidence,
            "evidence_valid": False,
            "evidence_resolved_path": None,
            "rejection_reason": "process_exists_only",
            "reason": "process_exists_only is insufficient (foreground Settings not proven)",
        }

    if safari_suspected or raw_status in ("safari", "safari_suspected") or "safari" in app_low:
        return {
            "applicable": True,
            "checked": True,
            "valid": False,
            "status": "INVALID",
            "effective_status": "safari_suspected",
            "valid_for_vertical_scroll": False,
            "observed_app": raw_app or "safari",
            "evidence": evidence,
            "evidence_valid": False,
            "evidence_resolved_path": None,
            "rejection_reason": "safari_suspected",
            "reason": "wrong foreground app 'safari' (VERTICAL_SCROLL and 5-scene aggregate INVALID)",
        }

    if raw_status in ("home", "unknown", "unverified", "invalid", "wrong_app") or verified_flag is False or valid_vs_flag is False:
        obs = raw_app or raw_status or "unknown"
        rej = str(manifest_rej) if manifest_rej else f"status_{raw_status or 'unverified'}"
        return {
            "applicable": True,
            "checked": True,
            "valid": False,
            "status": "INVALID",
            "effective_status": "unverified",
            "valid_for_vertical_scroll": False,
            "observed_app": obs,
            "evidence": evidence,
            "evidence_valid": False,
            "evidence_resolved_path": None,
            "rejection_reason": rej,
            "reason": f"foreground Settings unverified/invalid ({rej}; status='{raw_status or 'unknown'}', observed_app='{obs}')",
        }

    is_settings_status = raw_status in ("verified", "valid", "settings", "preferences")
    is_settings_app = (app_low in SETTINGS_APP_TOKENS) if app_low else True
    if verified_flag is True and (is_settings_status or (not raw_status and app_low in SETTINGS_APP_TOKENS)) and is_settings_app:
        ev_check = validate_foreground_settings_evidence(evidence, base_dirs=base_dirs)
        if not ev_check["valid"]:
            rej = str(ev_check["reason"])
            return {
                "applicable": True,
                "checked": True,
                "valid": False,
                "status": "INVALID",
                "effective_status": "unverified",
                "valid_for_vertical_scroll": False,
                "observed_app": raw_app or "unverified",
                "evidence": evidence,
                "evidence_valid": False,
                "evidence_resolved_path": ev_check["resolved_path"],
                "rejection_reason": rej,
                "reason": f"{rej}: {ev_check['detail']}",
            }
        return {
            "applicable": True,
            "checked": True,
            "valid": True,
            "status": "VALID",
            "effective_status": "verified",
            "valid_for_vertical_scroll": True,
            "observed_app": raw_app or "Settings",
            "evidence": evidence,
            "evidence_valid": True,
            "evidence_resolved_path": ev_check["resolved_path"],
            "rejection_reason": None,
            "reason": None,
        }

    obs = raw_app or raw_status or "unknown"
    return {
        "applicable": True,
        "checked": True,
        "valid": False,
        "status": "INVALID",
        "effective_status": "unverified",
        "valid_for_vertical_scroll": False,
        "observed_app": obs,
        "evidence": evidence,
        "evidence_valid": False,
        "evidence_resolved_path": None,
        "rejection_reason": f"status_{raw_status or 'unverified'}",
        "reason": f"foreground Settings not explicitly verified (status='{raw_status or 'unknown'}', observed_app='{obs}')",
    }


def _split_vertical_scroll_subphases(
    vs_frames: list[FrameRecord],
    vs_win_start_ms: float | None,
    vs_first_touch_ms: float | None,
) -> tuple[str, float | None, list[FrameRecord], list[FrameRecord]]:
    """Partition VERTICAL_SCROLL frames into `launch_splash` vs `steady_scroll`.

    Uses explicit phase/substep tags and the scenario touch timeline first (leading
    `transition`/`idle`/`launch_splash` or pre-touch frames), then detects the initial
    launch/resume splash tail within the opening window until sustained steady-scroll
    cadence engages. Preserves an exact partition without altering aggregate metrics.
    """
    if not vs_frames:
        return "none", None, [], []

    window_start = (
        vs_win_start_ms
        if vs_win_start_ms is not None
        else (vs_frames[0].latch_ts_ms - vs_frames[0].frame_time_ms)
    )

    explicit_prefix_end = 0
    while explicit_prefix_end < len(vs_frames):
        fr = vs_frames[explicit_prefix_end]
        is_explicit_splash = (
            fr.phase in ("transition", "idle")
            or fr.substep == "launch_splash"
            or (vs_first_touch_ms is not None and fr.latch_ts_ms < vs_first_touch_ms)
        )
        if not is_explicit_splash:
            break
        explicit_prefix_end += 1

    remaining_n = len(vs_frames) - explicit_prefix_end
    if remaining_n <= 0:
        return "explicit_phase_or_pretouch", None, list(vs_frames), []

    if remaining_n >= 10:
        steady_k = VERTICAL_SCROLL_STEADY_STREAK
    elif remaining_n >= 3:
        steady_k = min(VERTICAL_SCROLL_STEADY_STREAK, max(3, remaining_n // 2))
    else:
        steady_k = remaining_n

    cadence_onset_idx: int | None = None
    streak = 0
    for idx in range(explicit_prefix_end, len(vs_frames)):
        fr = vs_frames[idx]
        if (fr.latch_ts_ms - window_start) > VERTICAL_SCROLL_SPLASH_MAX_WINDOW_MS and streak == 0:
            break
        if (
            fr.frame_time_ms <= VERTICAL_SCROLL_STEADY_FRAME_MS
            and fr.phase not in ("transition", "idle")
            and fr.substep != "launch_splash"
        ):
            streak += 1
            if streak >= steady_k:
                cadence_onset_idx = idx - (steady_k - 1)
                break
        else:
            streak = 0

    if cadence_onset_idx is not None:
        split_idx = cadence_onset_idx
        if split_idx == explicit_prefix_end and explicit_prefix_end > 0:
            source = "explicit_phase_or_pretouch"
        elif split_idx > explicit_prefix_end and explicit_prefix_end > 0:
            source = "explicit_phase_and_cadence"
        else:
            source = "touch_timeline_and_cadence"
    else:
        split_idx = explicit_prefix_end
        source = (
            "explicit_phase_or_pretouch"
            if explicit_prefix_end > 0
            else "touch_timeline_fallback_all_steady"
        )

    launch_frames = vs_frames[:split_idx]
    steady_frames = vs_frames[split_idx:]
    steady_onset_rel_ms = (
        round(max(0.0, steady_frames[0].latch_ts_ms - window_start), 2)
        if steady_frames
        else None
    )
    return source, steady_onset_rel_ms, launch_frames, steady_frames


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


def _fence_is_newer(cand: int, ref: int) -> bool:
    """Wrap-safe 32-bit fence ordering: True iff cand was submitted strictly after ref."""
    if cand == ref or cand == 0 or ref == 0:
        return False
    return ((cand - ref) & 0xFFFFFFFF) < 0x80000000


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
    metal_queue_wait_ms: float = 0.0,
    metal_cb_lifetime_ms: float = 0.0,
    metal_caller_preempt_or_wait_ms: float = 0.0,
    metal_encode_wall_ms: float = 0.0,
    metal_encode_cpu_ms: float = 0.0,
    has_split_v2_m2v: bool = True,
    has_true_thread_cpu: bool = False,
    has_legacy_unsplit_m2v: bool = False,
    has_userspace_events: bool = False,
) -> tuple[str, str]:
    effective_metal_cpu_ms = m2v_encode_ms if has_split_v2_m2v else 0.0
    effective_metal_qwait_ms = metal_queue_wait_ms if has_split_v2_m2v else 0.0
    enc_preempt_ms = (
        max(0.0, metal_encode_wall_ms - metal_encode_cpu_ms)
        if (has_true_thread_cpu and metal_encode_wall_ms > 0.0)
        else 0.0
    )
    effective_preempt_wait_ms = (
        max(metal_caller_preempt_or_wait_ms, enc_preempt_ms)
        if has_split_v2_m2v
        else 0.0
    )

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
                ("cpu_preempt_or_wait", effective_preempt_wait_ms),
                ("metal_cpu", effective_metal_cpu_ms),
                ("metal_queue_wait", effective_metal_qwait_ms),
                ("hid_to_metal", hid_to_metal_ms),
            ),
            key=lambda kv: kv[1],
        )
        return (
            "MODERATE_8_TO_16MS",
            f"frame={frame_time_ms:.2f}ms (top={top_name}:{top_val:.2f}ms)",
        )

    # Significant stall (>16.67ms): fair dominant-stage classification.
    # Never let a smaller CPU stage preempt a larger measured GPU/preempt/queue/latch stage,
    # and never blame M2V_ENCODE_CPU when only legacy unsplit CB-lifetime events exist.
    cpu_src_tag = "true_thread_cpu" if has_true_thread_cpu else "wall_fallback"
    stage_budgets: list[tuple[float, int, str, float, float, str]] = [
        (
            gpu_exec_ms,
            0,
            "GPU_EXEC_BOUND",
            6.0,
            0.25,
            f"gpu_exec={gpu_exec_ms:.2f}ms ({100.0 * gpu_exec_ms / frame_time_ms:.0f}% of frame)",
        ),
        (
            kmd_queue_wait_ms,
            1,
            "KMD_QUEUE_BACKLOG",
            5.0,
            0.25,
            f"kmd_queue_wait={kmd_queue_wait_ms:.2f}ms vs gpu_exec={gpu_exec_ms:.2f}ms",
        ),
        (
            wus_wait_ms,
            2,
            "METAL_WUS_SYNC_WAIT",
            4.0,
            0.25,
            f"wus_wait={wus_wait_ms:.2f}ms ({100.0 * wus_wait_ms / frame_time_ms:.0f}% of frame)",
        ),
        (
            effective_preempt_wait_ms,
            3,
            "CPU_PREEMPT_OR_WAIT",
            4.0,
            0.25,
            f"preempt_or_wait={effective_preempt_wait_ms:.2f}ms "
            f"({100.0 * effective_preempt_wait_ms / frame_time_ms:.0f}% of frame; "
            f"metal_cpu={effective_metal_cpu_ms:.2f}ms)",
        ),
        (
            effective_metal_cpu_ms,
            4,
            "M2V_ENCODE_CPU",
            4.0,
            0.25,
            f"metal_cpu={effective_metal_cpu_ms:.2f}ms "
            f"({100.0 * effective_metal_cpu_ms / frame_time_ms:.0f}% of frame; {cpu_src_tag})",
        ),
        (
            effective_metal_qwait_ms,
            5,
            "METAL_ENCODE_QUEUE_WAIT",
            4.0,
            0.25,
            f"metal_queue_wait={effective_metal_qwait_ms:.2f}ms ({100.0 * effective_metal_qwait_ms / frame_time_ms:.0f}% of frame)",
        ),
        (
            dpu_latch_wait_ms,
            6,
            "DPU_LATCH_OVERSHOOT",
            8.0,
            0.25,
            f"dpu_latch_wait={dpu_latch_wait_ms:.2f}ms while gpu_exec={gpu_exec_ms:.2f}ms",
        ),
        (
            hid_to_metal_ms,
            7,
            "HID_TO_METAL_CPU",
            6.0,
            0.30,
            f"hid_to_metal={hid_to_metal_ms:.2f}ms ({100.0 * hid_to_metal_ms / frame_time_ms:.0f}% of frame)",
        ),
        (
            kmd_lock_wait_ms,
            8,
            "KMD_LOCK_CONTENTION",
            3.0,
            0.25,
            f"kmd_lock_wait={kmd_lock_wait_ms:.2f}ms ({100.0 * kmd_lock_wait_ms / frame_time_ms:.0f}% of frame)",
        ),
        (
            fence_irq_delay_ms,
            9,
            "FENCE_IRQ_DELAY",
            3.0,
            0.25,
            f"fence_irq_delay={fence_irq_delay_ms:.2f}ms",
        ),
    ]

    max_stage_ms = max(item[0] for item in stage_budgets)
    if max_stage_ms > 0.0:
        dominant_candidates = [
            item
            for item in stage_budgets
            if item[0] >= max_stage_ms - 1e-9
            and item[0] >= item[3]
            and item[0] >= item[4] * frame_time_ms
        ]
        if dominant_candidates:
            dominant_candidates.sort(key=lambda item: (-item[0], item[1]))
            winner = dominant_candidates[0]
            return winner[2], winner[5]

    measured_total = (
        gpu_exec_ms
        + kmd_queue_wait_ms
        + kmd_lock_wait_ms
        + wus_wait_ms
        + effective_preempt_wait_ms
        + effective_metal_cpu_ms
        + effective_metal_qwait_ms
        + hid_to_metal_ms
        + dpu_latch_wait_ms
    )
    cpu_gap_ms = max(0.0, frame_time_ms - measured_total)
    if measured_total < 4.0 or (cpu_gap_ms >= 8.0 and cpu_gap_ms >= 0.50 * frame_time_ms):
        if has_legacy_unsplit_m2v and not has_split_v2_m2v:
            return (
                "UNSPLIT_CB_LIFETIME_OR_APP_GAP",
                f"unsplit_gap={cpu_gap_ms:.2f}ms ({100.0 * cpu_gap_ms / frame_time_ms:.0f}% of frame; "
                f"legacy_cb_lifetime={metal_cb_lifetime_ms:.2f}ms; "
                f"gpu={gpu_exec_ms:.2f}ms queue={kmd_queue_wait_ms:.2f}ms latch={dpu_latch_wait_ms:.2f}ms)",
            )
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
            f"preempt={effective_preempt_wait_ms:.2f}ms metal_cpu={effective_metal_cpu_ms:.2f}ms "
            f"mtl_qwait={effective_metal_qwait_ms:.2f}ms hid2mtl={hid_to_metal_ms:.2f}ms latch={dpu_latch_wait_ms:.2f}ms)",
        )
    return (
        "MULTI_FACTOR_STALL",
        f"gpu={gpu_exec_ms:.2f}ms queue={kmd_queue_wait_ms:.2f}ms wus={wus_wait_ms:.2f}ms "
        f"preempt={effective_preempt_wait_ms:.2f}ms metal_cpu={effective_metal_cpu_ms:.2f}ms "
        f"mtl_qwait={effective_metal_qwait_ms:.2f}ms latch={dpu_latch_wait_ms:.2f}ms",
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


def _m2v_cpu_time_source(
    true_cpu_count: int,
    split_v2_enc_count: int,
    split_v2_count: int,
    legacy_unsplit_count: int,
) -> str:
    if true_cpu_count > 0:
        if split_v2_enc_count > 0 and true_cpu_count < split_v2_enc_count:
            return "MIXED_THREAD_AND_WALL"
        return "THREAD_EXTENDED_INFO"
    if split_v2_count > 0 or legacy_unsplit_count > 0:
        return "WALL_CLOCK_FALLBACK"
    return "NONE"


def _format_shader_flags(sm: dict[str, Any] | None, pass_flags: dict[str, Any] | None = None) -> str:
    if not sm and not pass_flags:
        return "-"
    pf = pass_flags if isinstance(pass_flags, dict) else (sm if isinstance(sm, dict) else {})
    sf = sm if isinstance(sm, dict) else {}
    toks: list[str] = []
    if pf.get("has_depth"):
        toks.append("DEPTH")
    if pf.get("blend_en"):
        toks.append("BLEND")
    if pf.get("load_op_load"):
        toks.append("LOAD")
    if pf.get("store_op_store"):
        toks.append("STORE")
    if pf.get("ubwc_color"):
        toks.append("UBWC")
    if sf.get("is_compute"):
        toks.append("COMP")
    if sf.get("has_spills"):
        toks.append("SPILL")
    return ",".join(toks) if toks else "NONE"


def _summarize_metal_cb_role(bucket: dict[str, Any]) -> dict[str, Any]:
    cpu_src = _m2v_cpu_time_source(
        int(bucket["true_thread_cpu_count"]),
        int(bucket["split_v2_enc_count"]),
        int(bucket["split_v2_count"]),
        int(bucket["legacy_unsplit_count"]),
    )
    return {
        "cb_count": int(bucket["cb_count"]),
        "split_v2_count": int(bucket["split_v2_count"]),
        "split_v2_enc_count": int(bucket["split_v2_enc_count"]),
        "true_thread_cpu_count": int(bucket["true_thread_cpu_count"]),
        "wall_detail_count": int(bucket["wall_detail_count"]),
        "legacy_unsplit_count": int(bucket["legacy_unsplit_count"]),
        "async_count": int(bucket["async_count"]),
        "cpu_time_source": cpu_src,
        "pids": sorted(int(p) for p in bucket["pids"]),
        "m2v_encode_ms": _stage_stats(bucket["m2v_encode_ms"]),
        "metal_encode_cpu_ms": _stage_stats(bucket["metal_encode_cpu_ms"]),
        "metal_caller_cpu_ms": _stage_stats(bucket["metal_caller_cpu_ms"]),
        "encode_thread_wall_ms": _stage_stats(bucket["encode_thread_wall_ms"]),
        "caller_wall_ms": _stage_stats(bucket["caller_wall_ms"]),
        "caller_preempt_or_wait_ms": _stage_stats(bucket["caller_preempt_or_wait_ms"]),
        "metal_queue_wait_ms": _stage_stats(bucket["metal_queue_wait_ms"]),
        "metal_commit_wall_ms": _stage_stats(bucket["metal_commit_wall_ms"]),
        "metal_cb_lifetime_ms": _stage_stats(bucket["metal_cb_lifetime_ms"]),
        "true_cpu_ms": {
            "encode_thread_cpu_ms": _stage_stats(bucket["true_encode_thread_cpu_ms"]),
            "caller_cpu_ms": _stage_stats(bucket["true_caller_cpu_ms"]),
            "async_critical_cpu_ms": _stage_stats(bucket["true_async_critical_cpu_ms"]),
        },
        "wall_clock_ms": {
            "encode_thread_wall_ms": _stage_stats(bucket["encode_thread_wall_ms"]),
            "caller_wall_ms": _stage_stats(bucket["caller_wall_ms"]),
            "caller_preempt_or_wait_ms": _stage_stats(bucket["caller_preempt_or_wait_ms"]),
            "cb_lifetime_ms": _stage_stats(bucket["metal_cb_lifetime_ms"]),
            "encode_queue_wait_ms": _stage_stats(bucket["metal_queue_wait_ms"]),
            "commit_wall_ms": _stage_stats(bucket["metal_commit_wall_ms"]),
        },
    }


def _m2v_timing_mode(split_v2_count: int, legacy_unsplit_count: int) -> str:
    if split_v2_count > 0 and legacy_unsplit_count == 0:
        return "split_v2"
    if legacy_unsplit_count > 0 and split_v2_count == 0:
        return "legacy_unsplit"
    if split_v2_count > 0 and legacy_unsplit_count > 0:
        return "mixed"
    return "none"


def analyze_trace(
    hdr: PerfHeader,
    events: list[PerfEvent],
    *,
    idle_gap_ms: float = DEFAULT_IDLE_GAP_MS,
    touch_idle_gap_ms: float = DEFAULT_TOUCH_IDLE_GAP_MS,
    min_frames: int = DEFAULT_MIN_FRAMES,
    allow_diagnostic_frame_source: bool = False,
    manifest: dict[str, Any] | None = None,
    manifest_dir: Path | None = None,
    evidence_root: Path | None = None,
    require_settings_foreground: bool = False,
    build_perfetto: bool = False,
) -> tuple[dict[str, Any], list[FrameRecord], list[dict[str, Any]]]:
    """Analyze parsed PRF1 trace -> (json_summary, frame_records, perfetto_events)."""
    windows = _extract_scenario_windows(events)
    all_phase_markers, phase_markers_by_win = _extract_phase_markers(events, windows)
    type_counts = Counter(EVENT_TYPE_NAMES.get(e.ev_type, f"TYPE_{e.ev_type}") for e in events)
    user_event_counts: dict[str, int] = {
        name: int(type_counts.get(name, 0)) for _, name in USER_EVENT_TYPES
    }
    has_userspace_events = any(
        user_event_counts[name] > 0
        for name in ("HID_DISPATCH", "METAL_COMMIT", "METAL_WUS_WAIT", "M2V_ENCODE_DONE")
    ) or int(type_counts.get("METAL_CPU_DETAIL", 0)) > 0 or int(type_counts.get("METAL_CB_FENCE_BIND", 0)) > 0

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
            "last_touch_to_latch_ms": [],
            "hid_dispatch_ms": [],
            "hid_to_metal_ms": [],
            "m2v_encode_ms": [],
            "metal_encode_cpu_ms": [],
            "metal_caller_cpu_ms": [],
            "encode_thread_wall_ms": [],
            "caller_wall_ms": [],
            "caller_preempt_or_wait_ms": [],
            "metal_queue_wait_ms": [],
            "metal_commit_wall_ms": [],
            "metal_cb_lifetime_ms": [],
            "fence_irq_delay_ms": [],
        }
    )

    def _new_metal_role_bucket() -> dict[str, Any]:
        return {
            "cb_count": 0,
            "split_v2_count": 0,
            "split_v2_enc_count": 0,
            "true_thread_cpu_count": 0,
            "wall_detail_count": 0,
            "legacy_unsplit_count": 0,
            "async_count": 0,
            "pids": set(),
            "m2v_encode_ms": [],
            "metal_encode_cpu_ms": [],
            "metal_caller_cpu_ms": [],
            "true_encode_thread_cpu_ms": [],
            "true_caller_cpu_ms": [],
            "true_async_critical_cpu_ms": [],
            "encode_thread_wall_ms": [],
            "caller_wall_ms": [],
            "caller_preempt_or_wait_ms": [],
            "metal_queue_wait_ms": [],
            "metal_commit_wall_ms": [],
            "metal_cb_lifetime_ms": [],
        }

    metal_cb_role_data: dict[str, dict[str, dict[str, Any]]] = defaultdict(
        lambda: {
            "compositor": _new_metal_role_bucket(),
            "non_compositor": _new_metal_role_bucket(),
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
    # Pass 1a: Build exact fence correlation table & compositor PID set.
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
    compositor_pids: set[int] = set()
    flip_target_fences: set[int] = set()
    bind_fences_by_cb: dict[tuple[int, int], list[int]] = defaultdict(list)
    bind_cbs_by_fence: dict[tuple[int, int], list[int]] = defaultdict(list)
    bind_meta_by_key: dict[tuple[int, int, int], tuple[bool, int, int, int]] = {}
    has_any_fence_bind_event = False

    for ev in events:
        if ev.ev_type == EVT_TOUCH_REPORT:
            sid, _ = _scenario_for_ts(ev.ts_ms, windows)
            scenario_has_touch.add(scenario_name_for(sid))
        elif ev.ev_type == EVT_KMD_SUBMIT_ENTER:
            if ev.pid != 0 and (bool((ev.arg0 >> 16) & 1) or bool(ev.cpu_flags & 0x100)):
                compositor_pids.add(ev.pid)
            pending_submit_by_pid[ev.pid].append(ev.ts_ms)
            if len(pending_submit_by_pid[ev.pid]) > 64:
                pending_submit_by_pid[ev.pid].pop(0)
        elif ev.ev_type == EVT_KMD_RB_WRITE:
            fence_id = ev.arg0
            rb_write_ev_by_fence[fence_id] = ev
            if ev.pid != 0 and bool(ev.cpu_flags & 0x100):
                compositor_pids.add(ev.pid)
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
            if ev.pid != 0 and bool(ev.cpu_flags & 0x100):
                compositor_pids.add(ev.pid)
            if ev.aux > 0 and ((ev.cpu_flags & FLAG_GPU_CLK) or ev.arg1 == 0):
                exec_ms = (float(ev.aux) * 1000.0) / float(hdr.gpu_clk_hz)
            elif ev.arg1 > 0:
                exec_ms = float(ev.arg1) / 1000.0
            else:
                exec_ms = 0.0
            gpu_exec_by_fence[fence_id] = exec_ms
        elif ev.ev_type == EVT_DPU_FLIP_SUBMIT:
            if ev.arg1 != 0:
                flip_target_fences.add(ev.arg1)
        elif ev.ev_type == EVT_METAL_CB_FENCE_BIND:
            has_any_fence_bind_event = True
            cb_id = ev.arg0
            fid = ev.arg1
            if cb_id != 0 and fid != 0:
                f_list = bind_fences_by_cb[(ev.pid, cb_id)]
                if fid not in f_list:
                    f_list.append(fid)
                c_list = bind_cbs_by_fence[(ev.pid, fid)]
                if cb_id not in c_list:
                    c_list.append(cb_id)
                flag_coal = bool(ev.cpu_flags & BIND_FLAG_COALESCED)
                vk_cnt = ev.aux & 0xFFFFFFFF
                cb_idx = (ev.aux >> 32) & 0xFFFF
                uniq_cnt = (ev.aux >> 48) & 0xFFFF
                bkey = (ev.pid, cb_id, fid)
                prev_meta = bind_meta_by_key.get(bkey)
                if prev_meta is None:
                    bind_meta_by_key[bkey] = (flag_coal, vk_cnt, cb_idx, uniq_cnt)
                else:
                    bind_meta_by_key[bkey] = (
                        prev_meta[0] or flag_coal,
                        max(prev_meta[1], vk_cnt),
                        prev_meta[2],
                        max(prev_meta[3], uniq_cnt),
                    )
        elif ev.ev_type in (
            EVT_METAL_COMMIT,
            EVT_METAL_WUS_WAIT,
            EVT_M2V_ENCODE_DONE,
            EVT_METAL_CPU_DETAIL,
        ):
            if ev.pid != 0 and bool(ev.cpu_flags & M2V_FLAG_COMPOSITOR):
                compositor_pids.add(ev.pid)

    for fid in flip_target_fences:
        rb_ev = rb_write_ev_by_fence.get(fid)
        if rb_ev is not None and rb_ev.pid != 0:
            compositor_pids.add(rb_ev.pid)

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

    # Perfetto / Chrome Trace Event output (only materialized when build_perfetto=True / --perfetto-out)
    perfetto_events: list[dict[str, Any]] = (
        [
            {"name": "process_name", "ph": "M", "pid": 1, "args": {"name": "Touch / Input"}},
            {"name": "process_name", "ph": "M", "pid": 2, "args": {"name": "Metal / M2V"}},
            {"name": "process_name", "ph": "M", "pid": 3, "args": {"name": "Adreno KMD / GPU"}},
            {"name": "process_name", "ph": "M", "pid": 4, "args": {"name": "DPU Display Scanout"}},
            {"name": "process_name", "ph": "M", "pid": 5, "args": {"name": "CPU EPSS / Benchmarks"}},
        ]
        if build_perfetto
        else []
    )

    if build_perfetto:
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

    # -------------------------------------------------------------------------
    # Pass 1b: Pair METAL_COMMIT / M2V_ENCODE_DONE / METAL_CPU_DETAIL (regular
    # and M2V_FLAG_WALL_DETAIL companion) per (pid, commitIndex), then bind
    # CB <-> KMD fence authoritatively from EVT_METAL_CB_FENCE_BIND (20) when
    # present (falling back to legacy inline kmdFenceId only when absent).
    # -------------------------------------------------------------------------
    def _is_comp_metal(ev: PerfEvent) -> bool:
        return bool(ev.cpu_flags & M2V_FLAG_COMPOSITOR) or (
            ev.pid != 0 and ev.pid in compositor_pids
        )

    has_exact_fence_binds = has_any_fence_bind_event and bool(bind_meta_by_key)
    active_cb_by_key: dict[tuple[int, int], MetalCbRecord] = {}
    cb_by_fence: dict[int, list[MetalCbRecord]] = defaultdict(list)
    cb_by_ev_seq: dict[int, MetalCbRecord] = {}
    all_metal_cbs: list[MetalCbRecord] = []

    def _add_candidate_cb_fence(rec: MetalCbRecord, fid: int) -> None:
        if fid == 0:
            return
        if fid not in rec.candidate_kmd_fence_ids:
            rec.candidate_kmd_fence_ids.append(fid)

    for ev in events:
        if ev.ev_type == EVT_METAL_COMMIT:
            kmd_fence = 0 if has_exact_fence_binds else ((ev.aux >> 32) & 0xFFFFFFFF)
            surf_id = ev.arg1 if (ev.arg1 != 0 and (ev.arg1 & 0x80000000) == 0) else 0
            is_comp = _is_comp_metal(ev)
            is_async = bool(ev.cpu_flags & M2V_FLAG_ASYNC_ENC)
            key = (ev.pid, ev.arg0)
            rec = active_cb_by_key.get(key)
            if not (
                rec is not None
                and rec.commit_ts_ms is None
                and (kmd_fence == 0 or not rec.candidate_kmd_fence_ids or kmd_fence in rec.candidate_kmd_fence_ids)
            ):
                rec = MetalCbRecord(pid=ev.pid, commit_index=ev.arg0)
                active_cb_by_key[key] = rec
                all_metal_cbs.append(rec)
            rec.commit_ts_ms = ev.ts_ms
            if surf_id != 0 and rec.surface_id == 0:
                rec.surface_id = surf_id
            rec.is_compositor = rec.is_compositor or is_comp
            rec.is_async = rec.is_async or is_async
            if not has_exact_fence_binds:
                _add_candidate_cb_fence(rec, kmd_fence)
            cb_by_ev_seq[ev.seq] = rec
        elif ev.ev_type == EVT_M2V_ENCODE_DONE:
            is_v2 = bool(ev.cpu_flags & M2V_FLAG_SPLIT_V2)
            kmd_fence = 0 if has_exact_fence_binds else (ev.arg1 if is_v2 else 0)
            is_comp = _is_comp_metal(ev)
            is_async = bool(ev.cpu_flags & M2V_FLAG_ASYNC_ENC)
            is_true_cpu = bool(ev.cpu_flags & M2V_FLAG_TRUE_THREAD_CPU)
            key = (ev.pid, ev.arg0)
            rec = active_cb_by_key.get(key)
            if not (
                rec is not None
                and not rec.has_encode_done
                and (kmd_fence == 0 or not rec.candidate_kmd_fence_ids or kmd_fence in rec.candidate_kmd_fence_ids)
            ):
                rec = MetalCbRecord(pid=ev.pid, commit_index=ev.arg0)
                active_cb_by_key[key] = rec
                all_metal_cbs.append(rec)
            rec.encode_done_ts_ms = ev.ts_ms
            rec.has_encode_done = True
            rec.is_compositor = rec.is_compositor or is_comp
            rec.is_async = rec.is_async or is_async
            if is_v2:
                rec.is_split_v2 = True
                rec.is_true_thread_cpu = rec.is_true_thread_cpu or is_true_cpu
                rec.encode_cpu_ms = float(ev.aux & 0xFFFFFFFF) / 1000.0
                rec.caller_cpu_ms = float((ev.aux >> 32) & 0xFFFFFFFF) / 1000.0
                if not has_exact_fence_binds:
                    _add_candidate_cb_fence(rec, kmd_fence)
            else:
                rec.cb_lifetime_ms = _ticks_or_us_to_ms(ev, hdr.timebase_hz, hdr.gpu_clk_hz)
            cb_by_ev_seq[ev.seq] = rec
        elif ev.ev_type == EVT_METAL_CPU_DETAIL:
            is_comp = _is_comp_metal(ev)
            is_async = bool(ev.cpu_flags & M2V_FLAG_ASYNC_ENC)
            is_true_cpu = bool(ev.cpu_flags & M2V_FLAG_TRUE_THREAD_CPU)
            is_wall_detail = bool(ev.cpu_flags & M2V_FLAG_WALL_DETAIL)
            key = (ev.pid, ev.arg0)
            rec = active_cb_by_key.get(key)
            if is_wall_detail:
                if not (rec is not None and not rec.has_wall_detail):
                    rec = MetalCbRecord(pid=ev.pid, commit_index=ev.arg0)
                    active_cb_by_key[key] = rec
                    all_metal_cbs.append(rec)
                rec.has_wall_detail = True
                rec.is_split_v2 = True
                rec.is_compositor = rec.is_compositor or is_comp
                rec.is_async = rec.is_async or is_async
                rec.is_true_thread_cpu = rec.is_true_thread_cpu or is_true_cpu
                if rec.encode_done_ts_ms is None:
                    rec.encode_done_ts_ms = ev.ts_ms
                rec.caller_wall_ms = float(ev.arg1) / 1000.0
                rec.encode_wall_ms = float(ev.aux & 0xFFFFFFFF) / 1000.0
                rec.caller_preempt_or_wait_ms = float((ev.aux >> 32) & 0xFFFFFFFF) / 1000.0
            else:
                if not (rec is not None and not rec.has_cpu_detail):
                    rec = MetalCbRecord(pid=ev.pid, commit_index=ev.arg0)
                    active_cb_by_key[key] = rec
                    all_metal_cbs.append(rec)
                rec.has_cpu_detail = True
                rec.is_split_v2 = True
                rec.is_compositor = rec.is_compositor or is_comp
                rec.is_async = rec.is_async or is_async
                rec.is_true_thread_cpu = rec.is_true_thread_cpu or is_true_cpu
                if rec.encode_done_ts_ms is None:
                    rec.encode_done_ts_ms = ev.ts_ms
                rec.cb_lifetime_ms = float(ev.arg1) / 1000.0
                rec.queue_wait_ms = float(ev.aux & 0xFFFFFFFF) / 1000.0
                rec.commit_wall_ms = float((ev.aux >> 32) & 0xFFFFFFFF) / 1000.0
            cb_by_ev_seq[ev.seq] = rec

    if has_exact_fence_binds:
        for rec in all_metal_cbs:
            for fid in bind_fences_by_cb.get((rec.pid, rec.commit_index), ()):
                _add_candidate_cb_fence(rec, fid)

    # Strict physical CB <-> KMD fence edge admission (NEVER doubles as a warning threshold!).
    # Require matching PID/identity, actual KMD_RB_WRITE evidence, and causal ordering
    # (rb_write >= cb_created - CAUSAL_EDGE_TOLERANCE_MS). Impossible/unverified edges are
    # rejected from stage attribution WITHOUT dropping valid DPU_LATCH display frames.
    cb_fence_edges_total = 0
    cb_fence_edges_checked = 0
    cb_fence_edges_admitted = 0
    cb_fence_edges_rejected = 0
    cb_fence_rejected_reasons: Counter[str] = Counter()
    rejected_edges_by_fence: Counter[int] = Counter()

    def _admit_cb_fence_edge(rec: MetalCbRecord, fid: int) -> tuple[bool, str | None, float | None]:
        if fid == 0:
            return False, "missing_fence_id", None
        if rec.commit_index == 0:
            return False, "missing_cb_identity", None
        rb_ev = rb_write_ev_by_fence.get(fid)
        if rb_ev is None:
            return False, "missing_rb_write", None
        if rb_ev.pid == 0 or rec.pid == 0:
            return False, "missing_pid_identity", None
        if rb_ev.pid != rec.pid:
            return False, "pid_mismatch", None
        created_ts = rec.created_ts_ms()
        if created_ts is None:
            return False, "missing_cb_create_ts", None
        delta_ms = rb_ev.ts_ms - created_ts
        if delta_ms < -CAUSAL_EDGE_TOLERANCE_MS:
            return False, "rb_before_cb_create", delta_ms
        return True, None, delta_ms

    for rec in all_metal_cbs:
        for fid in rec.candidate_kmd_fence_ids:
            cb_fence_edges_total += 1
            admitted, reject_reason, delta_ms = _admit_cb_fence_edge(rec, fid)
            if delta_ms is not None:
                cb_fence_edges_checked += 1
            if admitted:
                cb_fence_edges_admitted += 1
                if fid not in rec.kmd_fence_ids:
                    rec.kmd_fence_ids.append(fid)
                    if rec.kmd_fence_id == 0:
                        rec.kmd_fence_id = fid
                    cb_by_fence[fid].append(rec)
            else:
                cb_fence_edges_rejected += 1
                reason_key = reject_reason or "unknown"
                cb_fence_rejected_reasons[reason_key] += 1
                rec.rejected_fence_edges.append((fid, reason_key))
                if fid != 0:
                    rejected_edges_by_fence[fid] += 1

    for rec in all_metal_cbs:
        for fid in rec.kmd_fence_ids:
            rb_ev = rb_write_ev_by_fence.get(fid)
            if rb_ev is not None:
                if bool(rb_ev.cpu_flags & 0x100) or (rb_ev.pid != 0 and rb_ev.pid in compositor_pids):
                    rec.is_compositor = True
                    break

    # Causal CB <-> KMD Fence validation telemetry (raw candidates + strict edge admission counts)
    cb_total = len(all_metal_cbs)
    cb_fence_bound_count = sum(1 for rec in all_metal_cbs if rec.candidate_kmd_fence_ids)
    cb_fence_admitted_cb_count = sum(1 for rec in all_metal_cbs if rec.kmd_fence_ids)
    cb_fence_bound_pct = round(100.0 * cb_fence_bound_count / cb_total, 2) if cb_total > 0 else 0.0
    if has_exact_fence_binds:
        binding_source = "turnip_queue_submit_exact"
    elif cb_fence_bound_count > 0:
        binding_source = "legacy_inline_fence"
    else:
        binding_source = "none"

    cb_fence_causal_checked = 0
    cb_fence_causal_ok_count = 0
    cb_fence_rb_before_create_1ms_count = 0
    cb_fence_rb_before_create_10us_count = 0
    multi_fence_cb_count = 0

    for rec in all_metal_cbs:
        if len(rec.kmd_fence_ids) > 1:
            multi_fence_cb_count += 1
        if not rec.candidate_kmd_fence_ids:
            continue
        rb_ts_list = [
            rb_write_ev_by_fence[fid].ts_ms
            for fid in rec.candidate_kmd_fence_ids
            if fid in rb_write_ev_by_fence
            and (rb_write_ev_by_fence[fid].pid == 0 or rec.pid == 0 or rb_write_ev_by_fence[fid].pid == rec.pid)
        ]
        if not rb_ts_list:
            continue
        created_ts = rec.created_ts_ms()
        if created_ts is None:
            continue
        cb_fence_causal_checked += 1
        earliest_rb_ts = min(rb_ts_list)
        delta_ms = earliest_rb_ts - created_ts
        if delta_ms >= -CAUSAL_EDGE_TOLERANCE_MS:
            cb_fence_causal_ok_count += 1
        if delta_ms < -CAUSAL_MISBIND_WARN_THRESHOLD_MS:
            cb_fence_rb_before_create_1ms_count += 1
        if delta_ms < -0.01:
            cb_fence_rb_before_create_10us_count += 1

    cb_fence_causal_ok_pct = (
        round(100.0 * cb_fence_causal_ok_count / cb_fence_causal_checked, 2)
        if cb_fence_causal_checked > 0
        else 0.0
    )
    cb_fence_rb_before_create_1ms_pct = (
        round(100.0 * cb_fence_rb_before_create_1ms_count / cb_fence_causal_checked, 2)
        if cb_fence_causal_checked > 0
        else 0.0
    )
    cb_fence_edges_admitted_pct = (
        round(100.0 * cb_fence_edges_admitted / cb_fence_edges_total, 2)
        if cb_fence_edges_total > 0
        else 0.0
    )
    cb_fence_edges_unknown = (
        cb_fence_rejected_reasons.get("missing_rb_write", 0)
        + cb_fence_rejected_reasons.get("missing_cb_create_ts", 0)
        + cb_fence_rejected_reasons.get("missing_pid_identity", 0)
        + cb_fence_rejected_reasons.get("missing_cb_identity", 0)
    )
    coalesced_submit_binds = 0
    if has_exact_fence_binds:
        for (b_pid, _b_cid, b_fid), (flag_coal, _vk_cnt, _cb_idx, uniq_cnt) in bind_meta_by_key.items():
            if flag_coal or uniq_cnt > 1 or len(bind_cbs_by_fence.get((b_pid, b_fid), ())) > 1:
                coalesced_submit_binds += 1

    causal_fence_misbind = (
        cb_fence_causal_checked > 0
        and cb_fence_rb_before_create_1ms_pct > CAUSAL_MISBIND_WARN_THRESHOLD_PCT
    )
    trace_warnings: list[dict[str, Any]] = []
    if causal_fence_misbind:
        trace_warnings.append(
            {
                "code": "CAUSAL_FENCE_MISBIND",
                "scope": "metal_correlation",
                "metric": "cb_fence_rb_before_create_1ms_pct",
                "value_pct": cb_fence_rb_before_create_1ms_pct,
                "threshold_pct": CAUSAL_MISBIND_WARN_THRESHOLD_PCT,
                "reason": (
                    f"CAUSAL_FENCE_MISBIND: {cb_fence_rb_before_create_1ms_count}/"
                    f"{cb_fence_causal_checked} ({cb_fence_rb_before_create_1ms_pct:.2f}%) "
                    f"bound Metal CBs have KMD_RB_WRITE >1.0ms before cb_created_ts "
                    f"(threshold >{CAUSAL_MISBIND_WARN_THRESHOLD_PCT:.1f}%; "
                    f"binding_source={binding_source})"
                ),
            }
        )

    metal_correlation: dict[str, Any] = {
        "binding_source": binding_source,
        "cb_total": cb_total,
        "cb_fence_bound_count": cb_fence_bound_count,
        "cb_fence_admitted_cb_count": cb_fence_admitted_cb_count,
        "cb_fence_bound_pct": cb_fence_bound_pct,
        "cb_fence_causal_checked": cb_fence_causal_checked,
        "cb_fence_causal_ok_count": cb_fence_causal_ok_count,
        "cb_fence_causal_ok_pct": cb_fence_causal_ok_pct,
        "cb_fence_rb_before_create_1ms_count": cb_fence_rb_before_create_1ms_count,
        "cb_fence_rb_before_create_1ms_pct": cb_fence_rb_before_create_1ms_pct,
        "cb_fence_rb_before_create_10us_count": cb_fence_rb_before_create_10us_count,
        "cb_fence_edges_total": cb_fence_edges_total,
        "cb_fence_edges_checked": cb_fence_edges_checked,
        "cb_fence_edges_admitted": cb_fence_edges_admitted,
        "cb_fence_edges_rejected": cb_fence_edges_rejected,
        "cb_fence_edges_admitted_pct": cb_fence_edges_admitted_pct,
        "cb_fence_edges_unknown": cb_fence_edges_unknown,
        "cb_fence_rejected_reasons": dict(
            sorted(cb_fence_rejected_reasons.items(), key=lambda kv: (-kv[1], kv[0]))
        ),
        "causal_edge_tolerance_ms": CAUSAL_EDGE_TOLERANCE_MS,
        "causal_misbind_warn_threshold_ms": CAUSAL_MISBIND_WARN_THRESHOLD_MS,
        "causal_misbind_warn_threshold_pct": CAUSAL_MISBIND_WARN_THRESHOLD_PCT,
        "coalesced_submit_binds": coalesced_submit_binds,
        "multi_fence_cb_count": multi_fence_cb_count,
        "causal_fence_misbind": causal_fence_misbind,
        "warnings": [w["code"] for w in trace_warnings if w["scope"] == "metal_correlation"],
    }

    any_compositor_cb = any(rec.is_compositor for rec in all_metal_cbs)
    trace_has_split_v2_m2v = any(
        rec.is_split_v2 and (rec.has_encode_done or rec.has_cpu_detail or rec.has_wall_detail)
        for rec in all_metal_cbs
    )
    trace_has_legacy_m2v = any(
        (not rec.is_split_v2) and rec.has_encode_done
        for rec in all_metal_cbs
    )

    for rec in all_metal_cbs:
        if not (rec.has_encode_done or rec.has_cpu_detail or rec.has_wall_detail):
            continue
        rb_ev = None
        for fid in rec.kmd_fence_ids:
            rb_ev = rb_write_ev_by_fence.get(fid)
            if rb_ev is not None:
                break
        if rb_ev is not None:
            anchor_ts_ms = rb_ev.ts_ms
        elif rec.commit_ts_ms is not None:
            anchor_ts_ms = rec.commit_ts_ms
        elif rec.encode_done_ts_ms is not None:
            anchor_ts_ms = rec.encode_done_ts_ms
        else:
            anchor_ts_ms = 0.0
        cb_sid, _ = _scenario_for_ts(anchor_ts_ms, windows)
        cb_sc = scenario_name_for(cb_sid)
        role_key = "compositor" if rec.is_compositor else "non_compositor"
        target_buckets = ["__OVERALL__"]
        if cb_sc != "__OVERALL__":
            target_buckets.append(cb_sc)
        cb_crit_ms = rec.critical_cpu_ms()
        for bkey in target_buckets:
            rb = metal_cb_role_data[bkey][role_key]
            rb["cb_count"] += 1
            if rec.pid != 0:
                rb["pids"].add(rec.pid)
            if rec.is_async:
                rb["async_count"] += 1
            if rec.is_split_v2:
                rb["split_v2_count"] += 1
                if rec.has_encode_done:
                    rb["split_v2_enc_count"] += 1
                    rb["metal_encode_cpu_ms"].append(rec.encode_cpu_ms)
                    rb["metal_caller_cpu_ms"].append(rec.caller_cpu_ms)
                    rb["m2v_encode_ms"].append(cb_crit_ms)
                    if rec.is_true_thread_cpu:
                        rb["true_thread_cpu_count"] += 1
                        rb["true_encode_thread_cpu_ms"].append(rec.encode_cpu_ms)
                        rb["true_caller_cpu_ms"].append(rec.caller_cpu_ms)
                        rb["true_async_critical_cpu_ms"].append(cb_crit_ms)
                    elif not rec.has_wall_detail:
                        rb["encode_thread_wall_ms"].append(rec.encode_cpu_ms)
                        rb["caller_wall_ms"].append(rec.caller_cpu_ms)
                if rec.has_wall_detail:
                    rb["wall_detail_count"] += 1
                    rb["encode_thread_wall_ms"].append(rec.encode_wall_ms)
                    rb["caller_wall_ms"].append(rec.caller_wall_ms)
                    rb["caller_preempt_or_wait_ms"].append(rec.caller_preempt_or_wait_ms)
                if rec.has_cpu_detail:
                    rb["metal_queue_wait_ms"].append(rec.queue_wait_ms)
                    rb["metal_commit_wall_ms"].append(rec.commit_wall_ms)
                    rb["metal_cb_lifetime_ms"].append(rec.cb_lifetime_ms)
            else:
                rb["legacy_unsplit_count"] += 1
                rb["metal_cb_lifetime_ms"].append(rec.cb_lifetime_ms)

        include_in_pipeline_stage = rec.is_compositor or (
            not any_compositor_cb and not compositor_pids
        )
        if include_in_pipeline_stage:
            if rec.is_split_v2:
                if rec.has_encode_done:
                    _record_stage(cb_sc, "metal_encode_cpu_ms", rec.encode_cpu_ms)
                    _record_stage(cb_sc, "metal_caller_cpu_ms", rec.caller_cpu_ms)
                    _record_stage(cb_sc, "m2v_encode_ms", cb_crit_ms)
                if rec.has_wall_detail:
                    _record_stage(cb_sc, "encode_thread_wall_ms", rec.encode_wall_ms)
                    _record_stage(cb_sc, "caller_wall_ms", rec.caller_wall_ms)
                    _record_stage(cb_sc, "caller_preempt_or_wait_ms", rec.caller_preempt_or_wait_ms)
                if rec.has_cpu_detail:
                    _record_stage(cb_sc, "metal_queue_wait_ms", rec.queue_wait_ms)
                    _record_stage(cb_sc, "metal_commit_wall_ms", rec.commit_wall_ms)
                    _record_stage(cb_sc, "metal_cb_lifetime_ms", rec.cb_lifetime_ms)
            else:
                _record_stage(cb_sc, "metal_cb_lifetime_ms", rec.cb_lifetime_ms)

    # -------------------------------------------------------------------------
    # Pass 1c: Parse RENDER_PASS_GPU_SPAN (18), THERMAL_SAMPLE (19) &
    # SHADER_META (21) across the full trace.
    # Strictly scope SHADER_META lookup by (capture/session, PID, unambiguous sig12):
    #   - NEVER cross-match another process's SHADER_META entry!
    #   - If >=2 distinct static IR3 tuples collide on the same (pid, sig12),
    #     mark that (pid, sig12) COLLIDED/UNKNOWN instead of picking one arbitrarily.
    #   - Separate static IR3 metadata (STATIC_V2 = 0x0080) from per-pass flags
    #     (RP_FLAG_PASS_FLAGS_V2 = 0x8000 on EVT_RENDER_PASS_GPU_SPAN).
    # -------------------------------------------------------------------------
    rp_gpu_groups: dict[tuple[str, int, str, int, str, int], dict[str, Any]] = {}
    rp_gpu_total_ms = 0.0
    rp_gpu_span_count = 0
    shader_meta_event_count = 0
    shader_meta_by_pid_sig: dict[tuple[int, int], dict[str, Any]] = {}
    shader_meta_identities_by_pid_sig: dict[tuple[int, int], set[tuple[Any, ...]]] = defaultdict(set)
    shader_meta_collided_keys: set[tuple[int, int]] = set()

    thm_cpu_vals: list[float] = []
    thm_gpu_vals: list[float] = []
    thm_peak_vals: list[float] = []
    thm_batt_vals: list[float] = []
    thm_opp_vals: list[int] = []
    thm_epss_tiers: Counter[int] = Counter()
    thm_cap_samples = 0
    thm_sample_count = 0

    for ev in events:
        if ev.ev_type == EVT_SHADER_META:
            shader_meta_event_count += 1
            sm_sig12 = ev.arg0 & 0xFFF
            sm_fs_instrs = (ev.arg0 >> 12) & 0xFFF
            sm_fs_tex_cat5 = (ev.arg0 >> 24) & 0xFF
            sm_fs_max_reg = ev.arg1 & 0xFF
            sm_fs_max_half_reg = (ev.arg1 >> 8) & 0xFF
            sm_fs_max_waves = (ev.arg1 >> 16) & 0xFF
            sm_arg1_hi8 = (ev.arg1 >> 24) & 0xFF
            sm_fs_sstall = ev.aux & 0xFFF
            sm_fs_systall = (ev.aux >> 12) & 0xFFF
            sm_pvtmem_bytes = (ev.aux >> 24) & 0xFFFF
            sm_num_samp = (ev.aux >> 40) & 0xFF
            sm_aux_hi16 = (ev.aux >> 48) & 0xFFFF
            sm_static_v2 = bool(ev.cpu_flags & SHADER_META_FLAG_STATIC_V2)
            sm_has_spills = bool(ev.cpu_flags & SHADER_META_FLAG_HAS_SPILLS) or (sm_pvtmem_bytes > 0)
            sm_is_compute = bool(ev.cpu_flags & SHADER_META_FLAG_IS_COMPUTE)

            if sm_static_v2:
                sm_hash24 = (sm_aux_hi16 << 8) | sm_arg1_hi8
                static_identity = (
                    sm_hash24,
                    sm_fs_instrs,
                    sm_fs_tex_cat5,
                    sm_fs_max_reg,
                    sm_fs_max_half_reg,
                    sm_fs_max_waves,
                    sm_fs_sstall,
                    sm_fs_systall,
                    sm_pvtmem_bytes,
                    sm_num_samp,
                    sm_is_compute,
                    sm_has_spills,
                )
                sm_entry: dict[str, Any] = {
                    "pid": ev.pid,
                    "sig12": sm_sig12,
                    "static_v2": True,
                    "fs_instrs": sm_fs_instrs,
                    "fs_tex_cat5": sm_fs_tex_cat5,
                    "fs_max_reg": sm_fs_max_reg,
                    "fs_max_half_reg": sm_fs_max_half_reg,
                    "fs_max_waves": sm_fs_max_waves,
                    "fs_sstall": sm_fs_sstall,
                    "fs_systall": sm_fs_systall,
                    "pvtmem_bytes": sm_pvtmem_bytes,
                    "num_samp": sm_num_samp,
                    "has_spills": sm_has_spills,
                    "is_compute": sm_is_compute,
                    "shader_hash24": sm_hash24,
                    "shader_hash24_hex": f"0x{sm_hash24:06x}",
                    "blake3_hash16": sm_aux_hi16,
                    "blake3_hash16_hex": f"0x{sm_aux_hi16:04x}",
                }
            else:
                static_identity = (
                    sm_aux_hi16,
                    sm_fs_instrs,
                    sm_fs_tex_cat5,
                    sm_fs_max_reg,
                    sm_fs_max_half_reg,
                    sm_fs_max_waves,
                    sm_fs_sstall,
                    sm_fs_systall,
                    sm_pvtmem_bytes,
                    sm_num_samp,
                    sm_is_compute,
                    sm_has_spills,
                )
                sm_entry = {
                    "pid": ev.pid,
                    "sig12": sm_sig12,
                    "static_v2": False,
                    "fs_instrs": sm_fs_instrs,
                    "fs_tex_cat5": sm_fs_tex_cat5,
                    "fs_max_reg": sm_fs_max_reg,
                    "fs_max_half_reg": sm_fs_max_half_reg,
                    "fs_max_waves": sm_fs_max_waves,
                    "color_fmt": sm_arg1_hi8,
                    "color_fmt_name": vk_format_name(sm_arg1_hi8),
                    "fs_sstall": sm_fs_sstall,
                    "fs_systall": sm_fs_systall,
                    "pvtmem_bytes": sm_pvtmem_bytes,
                    "num_samp": sm_num_samp,
                    "gmem": bool(ev.cpu_flags & SHADER_META_FLAG_GMEM),
                    "has_depth": bool(ev.cpu_flags & SHADER_META_FLAG_HAS_DEPTH),
                    "blend_en": bool(ev.cpu_flags & SHADER_META_FLAG_BLEND_EN),
                    "has_spills": sm_has_spills,
                    "load_op_load": bool(ev.cpu_flags & SHADER_META_FLAG_LOAD_OP_LOAD),
                    "store_op_store": bool(ev.cpu_flags & SHADER_META_FLAG_STORE_OP_STORE),
                    "is_compute": sm_is_compute,
                    "ubwc_color": bool(ev.cpu_flags & SHADER_META_FLAG_UBWC_COLOR),
                    "blake3_hash16": sm_aux_hi16,
                    "blake3_hash16_hex": f"0x{sm_aux_hi16:04x}",
                }
            if ev.pid != 0:
                skey = (ev.pid, sm_sig12)
                ident_set = shader_meta_identities_by_pid_sig[skey]
                ident_set.add(static_identity)
                if len(ident_set) >= 2:
                    shader_meta_collided_keys.add(skey)
                    shader_meta_by_pid_sig.pop(skey, None)
                else:
                    shader_meta_by_pid_sig[skey] = sm_entry
        elif ev.ev_type == EVT_RENDER_PASS_GPU_SPAN:
            w16 = (ev.arg0 >> 16) & 0xFFFF
            h16 = ev.arg0 & 0xFFFF
            dims_str = f"{w16}x{h16}" if (w16 > 0 and h16 > 0) else "unknown"
            kmd_fence = ev.arg1
            ticks24 = ev.aux & 0xFFFFFF
            gpu_ms = (float(ticks24) * 1000.0) / float(hdr.gpu_clk_hz)
            color_fmt8 = (ev.aux >> 24) & 0xFF
            draws12 = (ev.aux >> 32) & 0xFFF
            tiles8 = (ev.aux >> 44) & 0xFF
            sig12 = (ev.aux >> 52) & 0xFFF
            if ev.cpu_flags & RP_FLAG_GMEM:
                mode_str = "GMEM"
            elif ev.cpu_flags & RP_FLAG_SYSMEM:
                mode_str = "SYSMEM"
            else:
                mode_str = "UNKNOWN"

            rb_ev = rb_write_ev_by_fence.get(kmd_fence) if kmd_fence != 0 else None
            anchor_ts_ms = rb_ev.ts_ms if rb_ev is not None else ev.ts_ms
            rp_sid, _ = _scenario_for_ts(anchor_ts_ms, windows)
            rp_sc = scenario_name_for(rp_sid)
            span_pid = ev.pid if ev.pid != 0 else (rb_ev.pid if rb_ev is not None else 0)

            has_pass_v2 = bool(ev.cpu_flags & RP_FLAG_PASS_FLAGS_V2)
            gkey = (rp_sc, span_pid, dims_str, color_fmt8, mode_str, sig12)
            grp = rp_gpu_groups.get(gkey)
            if grp is None:
                grp = {
                    "gpu_ms": [],
                    "draws_sum": 0,
                    "tiles_sum": 0,
                    "pids": Counter(),
                    "v2_flag_spans": 0,
                    "pass_gmem_cnt": 0,
                    "pass_sysmem_cnt": 0,
                    "pass_load_cnt": 0,
                    "pass_store_cnt": 0,
                    "pass_ubwc_cnt": 0,
                    "pass_blend_cnt": 0,
                    "pass_depth_cnt": 0,
                }
                rp_gpu_groups[gkey] = grp
            grp["gpu_ms"].append(gpu_ms)
            grp["draws_sum"] += draws12
            grp["tiles_sum"] += tiles8
            if span_pid != 0:
                grp["pids"][span_pid] += 1
            if ev.cpu_flags & RP_FLAG_GMEM:
                grp["pass_gmem_cnt"] += 1
            if ev.cpu_flags & RP_FLAG_SYSMEM:
                grp["pass_sysmem_cnt"] += 1
            if ev.cpu_flags & RP_FLAG_LOAD:
                grp["pass_load_cnt"] += 1
            if ev.cpu_flags & RP_FLAG_STORE:
                grp["pass_store_cnt"] += 1
            if has_pass_v2:
                grp["v2_flag_spans"] += 1
                if ev.cpu_flags & RP_FLAG_UBWC_COLOR:
                    grp["pass_ubwc_cnt"] += 1
                if ev.cpu_flags & RP_FLAG_BLEND_EN:
                    grp["pass_blend_cnt"] += 1
                if ev.cpu_flags & RP_FLAG_HAS_DEPTH:
                    grp["pass_depth_cnt"] += 1
            rp_gpu_total_ms += gpu_ms
            rp_gpu_span_count += 1

            span_end_ms = fence_irq_ts_resolved.get(kmd_fence, anchor_ts_ms)
            if build_perfetto:
                perfetto_events.append(
                    {
                        "name": f"RP_GPU_{dims_str}_{mode_str}_0x{sig12:03x}",
                        "cat": "gpu_rp",
                        "ph": "X",
                        "pid": 3,
                        "tid": 6,
                        "ts": max(0.0, round((span_end_ms - gpu_ms) * 1000.0, 2)),
                        "dur": max(1.0, round(gpu_ms * 1000.0, 2)),
                        "args": {
                            "scenario": rp_sc,
                            "pid": span_pid,
                            "dims": dims_str,
                            "color_fmt": color_fmt8,
                            "color_fmt_name": vk_format_name(color_fmt8),
                            "mode": mode_str,
                            "draws": draws12,
                            "tiles": tiles8,
                            "pipeline_sig": f"0x{sig12:03x}",
                            "kmd_fence_id": kmd_fence,
                            "gpu_ms": round(gpu_ms, 4),
                        },
                    }
                )
        elif ev.ev_type == EVT_THERMAL_SAMPLE:
            thm_sample_count += 1
            cpu_dc = (ev.arg0 >> 16) & 0xFFFF
            gpu_dc = ev.arg0 & 0xFFFF
            peak_dc = (ev.arg1 >> 16) & 0xFFFF
            cap_mask = (ev.arg1 >> 8) & 0xFF
            gpu_opp = ev.arg1 & 0xFF
            batt_dc = (ev.aux >> 16) & 0xFFFF
            epss_tier = ev.aux & 0xFFFF
            if cpu_dc > 0:
                thm_cpu_vals.append(cpu_dc / 10.0)
            if gpu_dc > 0:
                thm_gpu_vals.append(gpu_dc / 10.0)
            if peak_dc > 0:
                thm_peak_vals.append(peak_dc / 10.0)
            if batt_dc > 0:
                thm_batt_vals.append(batt_dc / 10.0)
            if cap_mask != 0:
                thm_cap_samples += 1
            thm_opp_vals.append(gpu_opp)
            thm_epss_tiers[epss_tier] += 1
            if build_perfetto:
                perfetto_events.append(
                    {
                        "name": "Thermal_Temp_C",
                        "cat": "thermal",
                        "ph": "C",
                        "pid": 5,
                        "tid": 20,
                        "ts": round(ev.ts_ms * 1000.0, 2),
                        "args": {
                            "cpu_c": round(cpu_dc / 10.0, 1),
                            "gpu_c": round(gpu_dc / 10.0, 1),
                            "peak_c": round(peak_dc / 10.0, 1),
                            "batt_c": round(batt_dc / 10.0, 1),
                            "cap_mask": cap_mask,
                            "gpu_opp": gpu_opp,
                            "epss_tier": epss_tier,
                        },
                    }
                )

    def _resolve_shader_meta_scoped(span_pid: int, sig12_val: int) -> tuple[dict[str, Any] | None, str]:
        if span_pid == 0 or sig12_val == 0:
            return None, "UNKNOWN"
        skey = (span_pid, sig12_val)
        if skey in shader_meta_collided_keys:
            return None, "COLLIDED"
        hit = shader_meta_by_pid_sig.get(skey)
        if hit is not None:
            return dict(hit), "MATCHED"
        return None, "UNKNOWN"

    top_gpu_render_passes: list[dict[str, Any]] = []
    if rp_gpu_groups:
        ranked_rp: list[tuple[float, float, int, tuple[str, int, str, int, str, int], dict[str, Any]]] = []
        for gkey, grp in rp_gpu_groups.items():
            vals = grp["gpu_ms"]
            tot_ms = sum(vals)
            max_ms = max(vals)
            ranked_rp.append((tot_ms, max_ms, len(vals), gkey, grp))
        ranked_rp.sort(key=lambda item: (-item[0], -item[1], -item[2], item[3]))
        for rank_idx, (tot_ms, max_ms, cnt, gkey, grp) in enumerate(ranked_rp[:20], start=1):
            rp_sc, span_pid, dims_str, color_fmt8, mode_str, sig12 = gkey
            s_vals = sorted(grp["gpu_ms"])
            share_pct = (100.0 * tot_ms / rp_gpu_total_ms) if rp_gpu_total_ms > 0.0 else 0.0
            sm, sm_status = _resolve_shader_meta_scoped(span_pid, sig12)
            has_v2_pass_flags = grp["v2_flag_spans"] > 0
            if has_v2_pass_flags:
                pass_flags: dict[str, Any] = {
                    "source": "RP_GPU_SPAN_V2",
                    "gmem": grp["pass_gmem_cnt"] > 0,
                    "sysmem": grp["pass_sysmem_cnt"] > 0,
                    "load_op_load": grp["pass_load_cnt"] > 0,
                    "store_op_store": grp["pass_store_cnt"] > 0,
                    "ubwc_color": grp["pass_ubwc_cnt"] > 0,
                    "blend_en": grp["pass_blend_cnt"] > 0,
                    "has_depth": grp["pass_depth_cnt"] > 0,
                    "color_fmt": color_fmt8,
                    "color_fmt_name": vk_format_name(color_fmt8),
                }
            elif sm is not None and not sm.get("static_v2", False):
                pass_flags = {
                    "source": "SHADER_META_LEGACY",
                    "gmem": grp["pass_gmem_cnt"] > 0 or bool(sm.get("gmem")),
                    "sysmem": grp["pass_sysmem_cnt"] > 0,
                    "load_op_load": grp["pass_load_cnt"] > 0 or bool(sm.get("load_op_load")),
                    "store_op_store": grp["pass_store_cnt"] > 0 or bool(sm.get("store_op_store")),
                    "ubwc_color": bool(sm.get("ubwc_color")),
                    "blend_en": bool(sm.get("blend_en")),
                    "has_depth": bool(sm.get("has_depth")),
                    "color_fmt": color_fmt8,
                    "color_fmt_name": vk_format_name(color_fmt8),
                }
            else:
                pass_flags = {
                    "source": "RP_GPU_SPAN_LEGACY",
                    "gmem": grp["pass_gmem_cnt"] > 0,
                    "sysmem": grp["pass_sysmem_cnt"] > 0,
                    "load_op_load": grp["pass_load_cnt"] > 0,
                    "store_op_store": grp["pass_store_cnt"] > 0,
                    "ubwc_color": False,
                    "blend_en": False,
                    "has_depth": False,
                    "color_fmt": color_fmt8,
                    "color_fmt_name": vk_format_name(color_fmt8),
                }
            top_gpu_render_passes.append(
                {
                    "rank": rank_idx,
                    "scenario": rp_sc,
                    "pid": span_pid,
                    "dims": dims_str,
                    "color_fmt": color_fmt8,
                    "color_fmt_name": vk_format_name(color_fmt8),
                    "mode": mode_str,
                    "pipeline_sig12": sig12,
                    "pipeline_sig_hex": f"sig=0x{sig12:03x}",
                    "count": cnt,
                    "total_gpu_ms": round(tot_ms, 4),
                    "share_pct": round(share_pct, 2),
                    "mean_gpu_ms": round(tot_ms / cnt, 4),
                    "p50_gpu_ms": _percentile(s_vals, 50.0),
                    "p95_gpu_ms": _percentile(s_vals, 95.0),
                    "max_gpu_ms": round(max_ms, 4),
                    "avg_draws": round(grp["draws_sum"] / float(cnt), 2),
                    "avg_tiles": round(grp["tiles_sum"] / float(cnt), 2),
                    "pass_flags": pass_flags,
                    "shader_meta_status": sm_status,
                    "shader_meta": sm,
                }
            )

    def _agg_opt(vals: list[float]) -> tuple[float | None, float | None, float | None]:
        if not vals:
            return None, None, None
        return round(min(vals), 2), round(sum(vals) / len(vals), 2), round(max(vals), 2)

    cpu_t_min, cpu_t_avg, cpu_t_max = _agg_opt(thm_cpu_vals)
    gpu_t_min, gpu_t_avg, gpu_t_max = _agg_opt(thm_gpu_vals)
    _, _, peak_t_max = _agg_opt(thm_peak_vals)
    batt_t_min, _, batt_t_max = _agg_opt(thm_batt_vals)
    opp_t_min = min(thm_opp_vals) if thm_opp_vals else None
    opp_t_avg = round(sum(thm_opp_vals) / len(thm_opp_vals), 2) if thm_opp_vals else None
    opp_t_max = max(thm_opp_vals) if thm_opp_vals else None
    thermal_telemetry: dict[str, Any] = {
        "samples": thm_sample_count,
        "cpu_c_min": cpu_t_min,
        "cpu_c_avg": cpu_t_avg,
        "cpu_c_max": cpu_t_max,
        "gpu_c_min": gpu_t_min,
        "gpu_c_avg": gpu_t_avg,
        "gpu_c_max": gpu_t_max,
        "peak_c_max": peak_t_max,
        "batt_c_min": batt_t_min,
        "batt_c_max": batt_t_max,
        "cap_samples": thm_cap_samples,
        "opp_min": opp_t_min,
        "opp_avg": opp_t_avg,
        "opp_max": opp_t_max,
        "epss_tier_dist": {str(k): v for k, v in sorted(thm_epss_tiers.items())},
    }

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
        if build_perfetto:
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
    all_touch_ts_ms: list[float] = []
    all_touch_events: list[tuple[float, int, str]] = []  # (ts_ms, contact_episode_id, kind)
    contact_episodes: dict[int, ContactEpisode] = {}
    next_contact_episode_id = 1
    current_contact_episode_id: int | None = None
    last_touch_episode_id: int | None = None
    input_causality_stats: dict[str, Any] = {
        "frames_with_causal_touch": 0,
        "frames_with_any_touch_no_causal_anchor": 0,
        "frames_post_submit_touch_excluded": 0,
        "frames_post_flip_touch_excluded": 0,
        "frames_only_post_cutoff_touch_rejected": 0,
        "frames_cross_gesture_touch_rejected": 0,
        "contact_episodes_total": 0,
        "proxy_semantics": "causal_upper_bound_proxy",
        "metric_note": (
            "touch_to_latch_ms is a causal upper-bound proxy anchored to the latest touch "
            "report at or before earliest submission/flip within the active contact episode "
            "(never crossing a completed finger-up gap into a prior episode)."
        ),
    }
    last_hid_dispatch_ts_ms: float | None = None
    last_hid_dispatch_win_idx: int = -2
    finger_down = False
    finger_down_at_prev_frame = False
    last_touch_up_ts_ms: float | None = None
    first_lift_in_gap_ts_ms: float | None = None
    new_down_in_gap_ts_ms: float | None = None
    prev_was_in_gesture = False
    touches_since_prev_frame = 0
    active_touches_since_prev_frame = 0
    prev_contact_xy: tuple[int, int] | None = None
    prev_touch_win_idx: int = -2
    contact_stationary_streak = 0
    last_move_was_stationary = False
    win_touch_down_count = 0
    win_touch_release_count = 0
    win_touch_move_count = 0
    win_touch_moving_moves = 0
    win_touch_stationary_moves = 0
    win_touch_displacement_px = 0.0
    win_first_touch_ts_ms: float | None = None
    win_last_touch_ts_ms: float | None = None

    # Accumulators within current frame window (reset after each frame boundary)
    win_fences: list[int] = []
    win_gpu_exec: list[float] = []
    win_kmd_qwait: list[float] = []
    win_kmd_sw_wait: list[float] = []
    win_gpu_rb_qwait: list[float] = []
    win_kmd_lock_events: list[tuple[int, bool, float]] = []
    win_wus_events: list[tuple[int, int, bool, float]] = []
    win_fallback_cbs: list[MetalCbRecord] = []
    win_fallback_cb_ids: set[int] = set()
    claimed_fallback_cb_ids: set[int] = set()
    claimed_bound_cb_ids: set[int] = set()
    attributed_fences: set[int] = set()
    win_hid_to_metal: list[float] = []
    win_irq_delay: list[float] = []

    frame_records: list[FrameRecord] = []
    first_touch_ts_by_scenario: dict[str, float] = {}
    scenario_start_ts_by_name: dict[str, float] = {}
    for w_sid, w_start_ms, _ in windows:
        scenario_start_ts_by_name.setdefault(scenario_name_for(w_sid), w_start_ms)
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
            if sc_name not in first_touch_ts_by_scenario:
                first_touch_ts_by_scenario[sc_name] = ev.ts_ms
            if win_idx != prev_touch_win_idx:
                prev_contact_xy = None
                contact_stationary_streak = 0
                last_move_was_stationary = False
                prev_touch_win_idx = win_idx
            has_xy = ev.arg0 != 0
            tx = (ev.arg0 >> 16) & 0xFFFF
            ty = ev.arg0 & 0xFFFF
            if win_first_touch_ts_ms is None:
                win_first_touch_ts_ms = ev.ts_ms
            win_last_touch_ts_ms = ev.ts_ms
            if ev.arg1 != 0:
                act_cnt = (ev.arg1 >> 16) & 0xFF
                touch_st = (ev.arg1 >> 8) & 0xFF
                if act_cnt > 0:
                    is_down_ev = (touch_st == 1) or (not finger_down)
                    if current_contact_episode_id is None:
                        touch_ep_id = next_contact_episode_id
                        next_contact_episode_id += 1
                        contact_episodes[touch_ep_id] = ContactEpisode(touch_ep_id, ev.ts_ms, None)
                        current_contact_episode_id = touch_ep_id
                        touch_ep_kind = "down"
                    elif touch_st == 1:
                        contact_episodes[current_contact_episode_id].up_ts_ms = (
                            last_touch_ts_ms if last_touch_ts_ms is not None else ev.ts_ms
                        )
                        touch_ep_id = next_contact_episode_id
                        next_contact_episode_id += 1
                        contact_episodes[touch_ep_id] = ContactEpisode(touch_ep_id, ev.ts_ms, None)
                        current_contact_episode_id = touch_ep_id
                        touch_ep_kind = "down"
                    else:
                        touch_ep_id = current_contact_episode_id
                        touch_ep_kind = "move"
                    if not finger_down:
                        if new_down_in_gap_ts_ms is None:
                            new_down_in_gap_ts_ms = ev.ts_ms
                    finger_down = True
                    active_touches_since_prev_frame += 1
                    if is_down_ev:
                        win_touch_down_count += 1
                        prev_contact_xy = (tx, ty) if has_xy else None
                        contact_stationary_streak = 0
                        last_move_was_stationary = False
                    else:
                        win_touch_move_count += 1
                        if has_xy and prev_contact_xy is not None:
                            dx = tx - prev_contact_xy[0]
                            dy = ty - prev_contact_xy[1]
                            if dx == 0 and dy == 0:
                                win_touch_stationary_moves += 1
                                contact_stationary_streak += 1
                                last_move_was_stationary = True
                            else:
                                win_touch_moving_moves += 1
                                win_touch_displacement_px += math.hypot(dx, dy)
                                contact_stationary_streak = 0
                                last_move_was_stationary = False
                            prev_contact_xy = (tx, ty)
                        else:
                            win_touch_moving_moves += 1
                            contact_stationary_streak = 0
                            last_move_was_stationary = False
                            if has_xy:
                                prev_contact_xy = (tx, ty)
                else:
                    if current_contact_episode_id is not None:
                        touch_ep_id = current_contact_episode_id
                        contact_episodes[touch_ep_id].up_ts_ms = ev.ts_ms
                        current_contact_episode_id = None
                    else:
                        touch_ep_id = next_contact_episode_id
                        next_contact_episode_id += 1
                        contact_episodes[touch_ep_id] = ContactEpisode(touch_ep_id, ev.ts_ms, ev.ts_ms)
                    touch_ep_kind = "up"
                    if finger_down:
                        last_touch_up_ts_ms = ev.ts_ms
                        if first_lift_in_gap_ts_ms is None:
                            first_lift_in_gap_ts_ms = ev.ts_ms
                    finger_down = False
                    win_touch_release_count += 1
                    prev_contact_xy = None
                    contact_stationary_streak = 0
                    last_move_was_stationary = False
            else:
                # Untagged synthetic touch report: treat as active contact
                was_down = finger_down
                if current_contact_episode_id is None:
                    touch_ep_id = next_contact_episode_id
                    next_contact_episode_id += 1
                    contact_episodes[touch_ep_id] = ContactEpisode(touch_ep_id, ev.ts_ms, None)
                    current_contact_episode_id = touch_ep_id
                    touch_ep_kind = "down"
                else:
                    touch_ep_id = current_contact_episode_id
                    touch_ep_kind = "move"
                if not finger_down:
                    if new_down_in_gap_ts_ms is None:
                        new_down_in_gap_ts_ms = ev.ts_ms
                finger_down = True
                active_touches_since_prev_frame += 1
                if not was_down:
                    win_touch_down_count += 1
                    prev_contact_xy = (tx, ty) if has_xy else None
                    contact_stationary_streak = 0
                    last_move_was_stationary = False
                else:
                    win_touch_move_count += 1
                    if has_xy and prev_contact_xy is not None:
                        dx = tx - prev_contact_xy[0]
                        dy = ty - prev_contact_xy[1]
                        if dx == 0 and dy == 0:
                            win_touch_stationary_moves += 1
                            contact_stationary_streak += 1
                            last_move_was_stationary = True
                        else:
                            win_touch_moving_moves += 1
                            win_touch_displacement_px += math.hypot(dx, dy)
                            contact_stationary_streak = 0
                            last_move_was_stationary = False
                        prev_contact_xy = (tx, ty)
                    else:
                        win_touch_moving_moves += 1
                        contact_stationary_streak = 0
                        last_move_was_stationary = False
                        if has_xy:
                            prev_contact_xy = (tx, ty)
            last_touch_ts_ms = ev.ts_ms
            last_touch_episode_id = touch_ep_id
            all_touch_ts_ms.append(ev.ts_ms)
            all_touch_events.append((ev.ts_ms, touch_ep_id, touch_ep_kind))
            touches_since_prev_frame += 1
            if build_perfetto:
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
            if build_perfetto:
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
            is_comp_commit = _is_comp_metal(ev) or (not compositor_pids and not any_compositor_cb)
            if (
                is_comp_commit
                and last_hid_dispatch_ts_ms is not None
                and win_idx == last_hid_dispatch_win_idx
            ):
                h2m_ms = ev.ts_ms - last_hid_dispatch_ts_ms
                if 0.0 <= h2m_ms <= 5000.0:
                    _record_stage(sc_name, "hid_to_metal_ms", h2m_ms)
                    win_hid_to_metal.append(h2m_ms)
                last_hid_dispatch_ts_ms = None
            if build_perfetto:
                perfetto_events.append(
                    {
                        "name": "METAL_COMMIT",
                        "cat": "metal",
                        "ph": "i",
                        "s": "t",
                        "pid": 2,
                        "tid": max(1, ev.pid),
                        "ts": ts_us,
                        "args": {
                            "pid": ev.pid,
                            "cmdbuf": ev.arg0,
                            "surface": ev.arg1,
                            "kmd_fence_id": (ev.aux >> 32) & 0xFFFFFFFF,
                            "compositor": _is_comp_metal(ev),
                        },
                    }
                )
        elif ev.ev_type == EVT_METAL_WUS_WAIT:
            wus_ms = _ticks_or_us_to_ms(ev, hdr.timebase_hz, hdr.gpu_clk_hz)
            wus_is_comp = _is_comp_metal(ev)
            wus_commit16 = (ev.arg0 >> 16) & 0xFFFF
            if wus_ms > 0.0:
                if wus_is_comp or (not compositor_pids and not any_compositor_cb):
                    _record_stage(sc_name, "wus_wait_ms", wus_ms)
                win_wus_events.append((ev.pid, wus_commit16, wus_is_comp, wus_ms))
                if build_perfetto:
                    perfetto_events.append(
                        {
                            "name": "METAL_WUS_WAIT",
                            "cat": "metal",
                            "ph": "X",
                            "pid": 2,
                            "tid": max(1, ev.pid),
                            "ts": max(0.0, round(ts_us - wus_ms * 1000.0, 2)),
                            "dur": round(wus_ms * 1000.0, 2),
                            "args": {
                                "pid": ev.pid,
                                "reason": ev.arg0 & 0xFF,
                                "action": (ev.arg0 >> 8) & 0xFF,
                                "commit_index_low16": wus_commit16,
                                "compositor": wus_is_comp,
                                "wait_ms": round(wus_ms, 3),
                            },
                        }
                    )
        elif ev.ev_type == EVT_M2V_ENCODE_DONE:
            rec = cb_by_ev_seq.get(ev.seq)
            if rec is not None and not rec.candidate_kmd_fence_ids and id(rec) not in win_fallback_cb_ids:
                win_fallback_cb_ids.add(id(rec))
                win_fallback_cbs.append(rec)
            is_v2 = bool(ev.cpu_flags & M2V_FLAG_SPLIT_V2)
            if build_perfetto:
                if is_v2:
                    enc_cpu_ms = float(ev.aux & 0xFFFFFFFF) / 1000.0
                    caller_cpu_ms = float((ev.aux >> 32) & 0xFFFFFFFF) / 1000.0
                    is_async_ev = bool(ev.cpu_flags & M2V_FLAG_ASYNC_ENC)
                    tot_cpu_ms = max(enc_cpu_ms, caller_cpu_ms) if is_async_ev else (enc_cpu_ms + caller_cpu_ms)
                    if tot_cpu_ms > 0.0:
                        perfetto_events.append(
                            {
                                "name": "M2V_ENCODE_CPU",
                                "cat": "metal",
                                "ph": "X",
                                "pid": 2,
                                "tid": max(1, ev.pid),
                                "ts": max(0.0, round(ts_us - tot_cpu_ms * 1000.0, 2)),
                                "dur": round(tot_cpu_ms * 1000.0, 2),
                                "args": {
                                    "pid": ev.pid,
                                    "commit_index": ev.arg0,
                                    "kmd_fence_id": rec.kmd_fence_id if rec is not None else ev.arg1,
                                    "encode_cpu_ms": round(enc_cpu_ms, 3),
                                    "caller_cpu_ms": round(caller_cpu_ms, 3),
                                    "critical_cpu_ms": round(tot_cpu_ms, 3),
                                    "true_thread_cpu": bool(ev.cpu_flags & M2V_FLAG_TRUE_THREAD_CPU),
                                    "compositor": _is_comp_metal(ev),
                                    "async": is_async_ev,
                                },
                            }
                        )
                else:
                    life_ms = _ticks_or_us_to_ms(ev, hdr.timebase_hz, hdr.gpu_clk_hz)
                    if life_ms > 0.0:
                        perfetto_events.append(
                            {
                                "name": "M2V_CB_LIFETIME_LEGACY",
                                "cat": "metal",
                                "ph": "X",
                                "pid": 2,
                                "tid": max(1, ev.pid),
                                "ts": max(0.0, round(ts_us - life_ms * 1000.0, 2)),
                                "dur": round(life_ms * 1000.0, 2),
                                "args": {
                                    "pid": ev.pid,
                                    "commit_index": ev.arg0,
                                    "legacy_unsplit": True,
                                    "cb_lifetime_ms": round(life_ms, 3),
                                },
                            }
                        )
        elif ev.ev_type == EVT_METAL_CPU_DETAIL:
            rec = cb_by_ev_seq.get(ev.seq)
            if rec is not None and not rec.candidate_kmd_fence_ids and id(rec) not in win_fallback_cb_ids:
                win_fallback_cb_ids.add(id(rec))
                win_fallback_cbs.append(rec)
            if build_perfetto:
                if ev.cpu_flags & M2V_FLAG_WALL_DETAIL:
                    caller_wall_ms = float(ev.arg1) / 1000.0
                    enc_wall_ms = float(ev.aux & 0xFFFFFFFF) / 1000.0
                    preempt_ms = float((ev.aux >> 32) & 0xFFFFFFFF) / 1000.0
                    if preempt_ms > 0.0:
                        perfetto_events.append(
                            {
                                "name": "METAL_CALLER_PREEMPT_OR_WAIT",
                                "cat": "metal",
                                "ph": "X",
                                "pid": 2,
                                "tid": max(1, ev.pid),
                                "ts": max(0.0, round(ts_us - preempt_ms * 1000.0, 2)),
                                "dur": round(preempt_ms * 1000.0, 2),
                                "args": {
                                    "pid": ev.pid,
                                    "commit_index": ev.arg0,
                                    "caller_wall_ms": round(caller_wall_ms, 3),
                                    "encode_wall_ms": round(enc_wall_ms, 3),
                                    "caller_preempt_or_wait_ms": round(preempt_ms, 3),
                                    "compositor": _is_comp_metal(ev),
                                },
                            }
                        )
                else:
                    qwait_ms = float(ev.aux & 0xFFFFFFFF) / 1000.0
                    commit_wall_ms = float((ev.aux >> 32) & 0xFFFFFFFF) / 1000.0
                    cb_life_ms = float(ev.arg1) / 1000.0
                    if qwait_ms > 0.0:
                        perfetto_events.append(
                            {
                                "name": "METAL_ENCODE_QUEUE_WAIT",
                                "cat": "metal",
                                "ph": "X",
                                "pid": 2,
                                "tid": max(1, ev.pid),
                                "ts": max(0.0, round(ts_us - qwait_ms * 1000.0, 2)),
                                "dur": round(qwait_ms * 1000.0, 2),
                                "args": {
                                    "pid": ev.pid,
                                    "commit_index": ev.arg0,
                                    "cb_lifetime_ms": round(cb_life_ms, 3),
                                    "queue_wait_ms": round(qwait_ms, 3),
                                    "commit_wall_ms": round(commit_wall_ms, 3),
                                    "compositor": _is_comp_metal(ev),
                                },
                            }
                        )
        elif ev.ev_type == EVT_METAL_CB_FENCE_BIND:
            if build_perfetto:
                perfetto_events.append(
                    {
                        "name": "METAL_CB_FENCE_BIND",
                        "cat": "metal",
                        "ph": "i",
                        "s": "t",
                        "pid": 2,
                        "tid": max(1, ev.pid),
                        "ts": ts_us,
                        "args": {
                            "pid": ev.pid,
                            "metal_cb_id": ev.arg0,
                            "kmd_fence_id": ev.arg1,
                            "coalesced": bool(ev.cpu_flags & BIND_FLAG_COALESCED),
                            "vk_cmdbuf_count": ev.aux & 0xFFFFFFFF,
                            "cb_idx_in_submit": (ev.aux >> 32) & 0xFFFF,
                            "unique_cb_count_in_submit": (ev.aux >> 48) & 0xFFFF,
                        },
                    }
                )
        elif ev.ev_type == EVT_KMD_SUBMIT_ENTER:
            cpu_id = ev.cpu_flags & 0xF
            is_comp = bool((ev.arg0 >> 16) & 1) or bool(ev.cpu_flags & 0x100)
            target_map = comp_cpu_counts if is_comp else noncomp_cpu_counts
            target_map["__OVERALL__"][cpu_id] += 1
            if sc_name != "__OVERALL__":
                target_map[sc_name][cpu_id] += 1
            if build_perfetto:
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
            lock_is_comp = bool(ev.cpu_flags & 0x100) or (ev.pid != 0 and ev.pid in compositor_pids)
            win_kmd_lock_events.append((ev.pid, lock_is_comp, lock_ms))
            if build_perfetto and lock_ms > 0.0:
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
            if build_perfetto:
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
        elif ev.ev_type in (EVT_GPU_EXEC_SPAN, EVT_RENDER_PASS_GPU_SPAN, EVT_THERMAL_SAMPLE, EVT_SHADER_META):
            # Handled in Pass 1 (anchored to submit/completion timestamps).
            pass
        elif ev.ev_type == EVT_FENCE_IRQ:
            irq_ms = _ticks_or_us_to_ms(ev, hdr.timebase_hz, hdr.gpu_clk_hz)
            _record_stage(sc_name, "fence_irq_delay_ms", irq_ms)
            win_irq_delay.append(irq_ms)
            if build_perfetto:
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
            if build_perfetto:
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
            if build_perfetto:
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
            if build_perfetto:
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
            target_kmd_fence = 0
            surface_id = 0
            carry_fences: list[int] = []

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
                        target_kmd_fence = m_fence
                    if m_surf != 0:
                        surface_id = m_surf
                    if matched == last_flip_submit:
                        last_flip_submit = None
                    _record_stage(sc_name, "dpu_latch_wait_ms", latch_wait_ms)
                    if build_perfetto:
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
            elif frame_ev_type == EVT_DPU_FLIP_SUBMIT:
                if fence_id != 0:
                    target_kmd_fence = fence_id
            elif frame_ev_type == EVT_FENCE_IRQ:
                fence_id = ev.arg0
                if fence_id != 0:
                    target_kmd_fence = fence_id

            dt_since_touch = (ev.ts_ms - last_touch_ts_ms) if last_touch_ts_ms is not None else None
            last_touch_to_latch = 0.0
            if dt_since_touch is not None and 0.0 <= dt_since_touch <= 250.0 and touches_since_prev_frame > 0:
                last_touch_to_latch = dt_since_touch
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
            # Genuine mid-drag >500ms freezes remain visible in Raw + Active-Gesture, while a
            # finger-lift inter-gesture rest (>40ms quiet before a new touch-down) is ONLY an
            # active freeze if the response AFTER the new touch-down itself exceeds 500ms.
            emitted_frame = False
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

                if new_down_in_gap_ts_ms is not None:
                    if not finger_down_at_prev_frame:
                        rest_before_new_down = (
                            (new_down_in_gap_ts_ms - prev_frame_ts_ms) > DEFAULT_INTER_GESTURE_REST_MS
                        )
                    elif first_lift_in_gap_ts_ms is not None:
                        pre_lift_ms = first_lift_in_gap_ts_ms - prev_frame_ts_ms
                        rest_after_lift_ms = new_down_in_gap_ts_ms - first_lift_in_gap_ts_ms
                        rest_before_new_down = (
                            pre_lift_ms <= ACTIVE_FREEZE_THRESHOLD_MS
                            and rest_after_lift_ms > DEFAULT_INTER_GESTURE_REST_MS
                        )
                    else:
                        rest_before_new_down = False
                else:
                    rest_before_new_down = False

                if rest_before_new_down:
                    is_active_freeze = (
                        new_down_in_gap_ts_ms is not None
                        and (ev.ts_ms - new_down_in_gap_ts_ms) > ACTIVE_FREEZE_THRESHOLD_MS
                    )
                else:
                    is_active_freeze = (dt_ms > ACTIVE_FREEZE_THRESHOLD_MS) and has_active_input

                if rest_before_new_down and not is_active_freeze:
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

                    # Determine this frame's compositor PID from target fence -> KMD_RB_WRITE
                    frame_comp_pid: int | None = None
                    if fence_id != 0 and fence_id in rb_write_ev_by_fence and rb_write_ev_by_fence[fence_id].pid != 0:
                        frame_comp_pid = rb_write_ev_by_fence[fence_id].pid
                    elif len(compositor_pids) == 1:
                        frame_comp_pid = next(iter(compositor_pids))

                    def _pid_matches_compositor(pid_val: int, comp_flag: bool) -> bool:
                        if frame_comp_pid is not None:
                            return (pid_val == frame_comp_pid) or (pid_val == 0 and comp_flag)
                        if compositor_pids:
                            return (pid_val in compositor_pids) or comp_flag
                        return True

                    # Build rel_fences strictly belonging to compositor's DPU_LATCH fence chain.
                    # Never pull fences belonging to a previous (already-attributed) or future
                    # (post-flip / newer-fence) frame into this frame; carry future fences forward.
                    target_rb_ev = rb_write_ev_by_fence.get(target_kmd_fence) if target_kmd_fence != 0 else None
                    frame_fences: list[int] = list(win_fences)
                    if target_kmd_fence != 0 and target_kmd_fence not in frame_fences:
                        frame_fences.append(target_kmd_fence)
                    elif target_kmd_fence == 0 and fence_id != 0 and fence_id not in frame_fences:
                        frame_fences.append(fence_id)
                    rel_fences: list[int] = []
                    for fid in frame_fences:
                        if fid == 0 or fid in rel_fences or fid in attributed_fences:
                            continue
                        if fid == target_kmd_fence or (target_kmd_fence == 0 and fid == fence_id):
                            rel_fences.append(fid)
                            continue
                        rb_ev = rb_write_ev_by_fence.get(fid)
                        if rb_ev is None:
                            continue
                        if not _pid_matches_compositor(rb_ev.pid, bool(rb_ev.cpu_flags & 0x100)):
                            continue
                        is_future_fence = (
                            (flip_submit_ts_ms is not None and rb_ev.ts_ms > flip_submit_ts_ms)
                            or (target_rb_ev is not None and rb_ev.ts_ms > target_rb_ev.ts_ms)
                            or (target_kmd_fence != 0 and _fence_is_newer(fid, target_kmd_fence))
                        )
                        if is_future_fence:
                            if fid not in carry_fences:
                                carry_fences.append(fid)
                            continue
                        rel_fences.append(fid)
                    attributed_fences.update(rel_fences)

                    cb_count = len(rel_fences)
                    if len(rel_fences) > 1:
                        f_gpu = sum(gpu_exec_by_fence.get(fid, 0.0) for fid in rel_fences)
                        f_qwait = sum(kmd_qwait_by_fence.get(fid, 0.0) for fid in rel_fences)
                        f_sw_wait = sum(kmd_sw_wait_by_fence.get(fid, 0.0) for fid in rel_fences)
                        f_rb_qwait = sum(gpu_rb_qwait_by_fence.get(fid, 0.0) for fid in rel_fences)
                        first_ent_candidates = [enter_ts_by_fence[fid] for fid in rel_fences if fid in enter_ts_by_fence]
                        first_ent_ts = min(first_ent_candidates) if first_ent_candidates else enter_ts_by_fence.get(fence_id)
                    elif len(rel_fences) == 1:
                        sole_fid = rel_fences[0]
                        f_gpu = gpu_exec_by_fence.get(sole_fid, 0.0)
                        f_qwait = kmd_qwait_by_fence.get(sole_fid, 0.0)
                        f_sw_wait = kmd_sw_wait_by_fence.get(sole_fid, 0.0)
                        f_rb_qwait = gpu_rb_qwait_by_fence.get(sole_fid, 0.0)
                        first_ent_ts = enter_ts_by_fence.get(sole_fid)
                    else:
                        f_gpu = gpu_exec_by_fence.get(fence_id, max(win_gpu_exec) if win_gpu_exec else 0.0)
                        f_qwait = kmd_qwait_by_fence.get(fence_id, max(win_kmd_qwait) if win_kmd_qwait else 0.0)
                        f_sw_wait = kmd_sw_wait_by_fence.get(fence_id, max(win_kmd_sw_wait) if win_kmd_sw_wait else 0.0)
                        f_rb_qwait = gpu_rb_qwait_by_fence.get(fence_id, max(win_gpu_rb_qwait) if win_gpu_rb_qwait else 0.0)
                        first_ent_ts = enter_ts_by_fence.get(fence_id)

                    # Authoritative fence correlation for Metal/M2V CBs (1:1, coalesced many:1,
                    # and split 1:many; never cross-PID summed and never double-counted across frames!)
                    matched_cbs: list[MetalCbRecord] = []
                    seen_matched_cb_ids: set[int] = set()
                    unmatched_fence_count = 0
                    for fid in rel_fences:
                        fence_cbs = cb_by_fence.get(fid)
                        matched_for_fid = False
                        if fence_cbs:
                            rb_ev = rb_write_ev_by_fence.get(fid)
                            for rec in fence_cbs:
                                if rb_ev is not None and rb_ev.pid != 0 and rec.pid != 0 and rb_ev.pid != rec.pid:
                                    continue
                                if id(rec) in seen_matched_cb_ids or id(rec) in claimed_bound_cb_ids:
                                    matched_for_fid = True
                                    continue
                                seen_matched_cb_ids.add(id(rec))
                                claimed_bound_cb_ids.add(id(rec))
                                matched_cbs.append(rec)
                                matched_for_fid = True
                        if not matched_for_fid:
                            unmatched_fence_count += 1

                    # Fallback ONLY when exact Turnip bindings are absent and kmdFenceId == 0
                    # (legacy archives): strictly compositor-PID-filtered inside this frame's window.
                    if (not has_exact_fence_binds) and (unmatched_fence_count > 0 or not rel_fences) and win_fallback_cbs:
                        fb_candidates: list[MetalCbRecord] = []
                        seen_pid_commit: set[tuple[int, int]] = {
                            (c.pid, c.commit_index) for c in matched_cbs
                        }
                        for rec in win_fallback_cbs:
                            if id(rec) in claimed_fallback_cb_ids or id(rec) in seen_matched_cb_ids:
                                continue
                            if (rec.pid, rec.commit_index) in seen_pid_commit:
                                continue
                            if not _pid_matches_compositor(rec.pid, rec.is_compositor):
                                continue
                            if surface_id != 0 and rec.surface_id != 0 and rec.surface_id != surface_id:
                                continue
                            if flip_submit_ts_ms is not None and rec.commit_ts_ms is not None:
                                if rec.commit_ts_ms > flip_submit_ts_ms + 2.0:
                                    continue
                            if target_rb_ev is not None:
                                fb_created = rec.created_ts_ms()
                                if fb_created is not None and (target_rb_ev.ts_ms - fb_created) < -CAUSAL_EDGE_TOLERANCE_MS:
                                    continue
                            seen_pid_commit.add((rec.pid, rec.commit_index))
                            fb_candidates.append(rec)
                        if surface_id != 0:
                            # Prefer exact surface_id matches first when available
                            fb_candidates.sort(
                                key=lambda c: (0 if c.surface_id == surface_id else 1, c.encode_done_ts_ms or 0.0)
                            )
                        cap_n = unmatched_fence_count if rel_fences else len(fb_candidates)
                        for rec in fb_candidates[:cap_n]:
                            claimed_fallback_cb_ids.add(id(rec))
                            seen_matched_cb_ids.add(id(rec))
                            matched_cbs.append(rec)

                    v2_enc_cbs = [c for c in matched_cbs if c.is_split_v2 and c.has_encode_done]
                    v2_det_cbs = [c for c in matched_cbs if c.is_split_v2 and c.has_cpu_detail]
                    v2_wall_cbs = [c for c in matched_cbs if c.has_wall_detail]
                    leg_cbs = [c for c in matched_cbs if (not c.is_split_v2) and c.has_encode_done]

                    frame_has_split_v2 = bool(v2_enc_cbs or v2_det_cbs or v2_wall_cbs)
                    frame_has_true_cpu = bool(v2_enc_cbs) and all(c.is_true_thread_cpu for c in v2_enc_cbs)
                    frame_has_legacy_unsplit = (not frame_has_split_v2) and bool(leg_cbs)

                    f_enc_cpu = sum(c.encode_cpu_ms for c in v2_enc_cbs)
                    f_caller_cpu = sum(c.caller_cpu_ms for c in v2_enc_cbs)
                    # Async CBs run caller + EncodeThread concurrently; sum their per-CB
                    # critical path max(enc, caller) rather than double-counting parallel threads.
                    f_m2v = (
                        sum(c.critical_cpu_ms() for c in v2_enc_cbs)
                        if v2_enc_cbs
                        else 0.0
                    )
                    f_enc_wall = sum(c.encode_wall_ms for c in v2_wall_cbs)
                    f_caller_wall = sum(c.caller_wall_ms for c in v2_wall_cbs)
                    f_caller_preempt = sum(c.caller_preempt_or_wait_ms for c in v2_wall_cbs)
                    f_mtl_qwait = sum(c.queue_wait_ms for c in v2_det_cbs)
                    f_commit_wall = sum(c.commit_wall_ms for c in v2_det_cbs)
                    life_vals = [c.cb_lifetime_ms for c in v2_det_cbs if c.cb_lifetime_ms > 0.0]
                    if not life_vals and leg_cbs:
                        life_vals = [c.cb_lifetime_ms for c in leg_cbs if c.cb_lifetime_ms > 0.0]
                    f_cb_life = max(life_vals) if life_vals else 0.0

                    # Per-frame compositor WUS wait (by (pid, commitIndex) when tagged, else compositor PID)
                    matched_cb_keys16 = {(c.pid, c.commit_index & 0xFFFF) for c in matched_cbs}
                    frame_wus_vals: list[float] = []
                    for w_pid, w_cid16, w_comp, w_ms in win_wus_events:
                        if w_cid16 != 0 and matched_cb_keys16:
                            if (w_pid, w_cid16) in matched_cb_keys16:
                                frame_wus_vals.append(w_ms)
                        elif _pid_matches_compositor(w_pid, w_comp):
                            frame_wus_vals.append(w_ms)
                    f_wus = sum(frame_wus_vals) if frame_wus_vals else 0.0

                    # Per-frame compositor KMD lock wait
                    frame_lock_vals = [
                        l_ms
                        for l_pid, l_comp, l_ms in win_kmd_lock_events
                        if _pid_matches_compositor(l_pid, l_comp)
                    ]
                    f_lock = max(frame_lock_vals) if frame_lock_vals else 0.0

                    prev_to_kmd_ms = (first_ent_ts - prev_frame_ts_ms) if first_ent_ts is not None else 0.0
                    tgt_irq_ts = fence_irq_ts_resolved.get(fence_id)
                    irq_to_flip_ms = (
                        max(0.0, flip_submit_ts_ms - tgt_irq_ts)
                        if (flip_submit_ts_ms is not None and tgt_irq_ts is not None)
                        else 0.0
                    )
                    f_h2m = max(win_hid_to_metal) if win_hid_to_metal else 0.0
                    f_irq = max(win_irq_delay) if win_irq_delay else 0.0

                    # Causal input-to-latch latency: strictly anchor to the latest touch
                    # arriving AT OR BEFORE this frame's earliest generation/submission event
                    # (min of Metal commit, KMD submit enter, KMD RB write, and DPU flip submit).
                    # Never attribute a post-submit or post-flip touch to a frame that was
                    # already rendered/submitted before that touch arrived.
                    if last_touch_to_latch > 0.0:
                        _record_stage(sc_name, "last_touch_to_latch_ms", last_touch_to_latch)
                    commit_ts_list = [c.commit_ts_ms for c in matched_cbs if c.commit_ts_ms is not None]
                    rb_ts_list = [
                        rb_write_ev_by_fence[fid].ts_ms
                        for fid in rel_fences
                        if fid in rb_write_ev_by_fence
                    ]
                    submit_candidates: list[float] = []
                    if commit_ts_list:
                        submit_candidates.append(min(commit_ts_list))
                    if first_ent_ts is not None:
                        submit_candidates.append(first_ent_ts)
                    if rb_ts_list:
                        submit_candidates.append(min(rb_ts_list))
                    earliest_submit_ts = min(submit_candidates) if submit_candidates else None
                    cutoff_candidates = list(submit_candidates)
                    if flip_submit_ts_ms is not None:
                        cutoff_candidates.append(flip_submit_ts_ms)
                    causal_cutoff_ts_ms = min(cutoff_candidates) if cutoff_candidates else None

                    if last_touch_to_latch > 0.0 and last_touch_ts_ms is not None:
                        if earliest_submit_ts is not None and last_touch_ts_ms > earliest_submit_ts:
                            input_causality_stats["frames_post_submit_touch_excluded"] += 1
                        if flip_submit_ts_ms is not None and last_touch_ts_ms > flip_submit_ts_ms:
                            input_causality_stats["frames_post_flip_touch_excluded"] += 1

                    touch_to_latch = 0.0
                    attributed_episode_id = 0
                    frame_episode_id = (
                        current_contact_episode_id if finger_down else last_touch_episode_id
                    )
                    if causal_cutoff_ts_ms is not None and all_touch_ts_ms:
                        idx_t = bisect_right(all_touch_ts_ms, causal_cutoff_ts_ms) - 1
                        if idx_t >= 0:
                            cand_t, cand_ep_id, _cand_kind = all_touch_events[idx_t]
                            cand_ep = contact_episodes[cand_ep_id]
                            dt_causal = ev.ts_ms - cand_t
                            ep_active_at_cutoff = (
                                cand_ep.up_ts_ms is None
                                or cand_ep.up_ts_ms > causal_cutoff_ts_ms
                            )
                            ep_lifted_in_frame_before_cutoff = (
                                cand_ep.up_ts_ms is not None
                                and prev_frame_ts_ms < cand_ep.up_ts_ms <= causal_cutoff_ts_ms
                            )
                            same_episode = (
                                frame_episode_id is not None
                                and cand_ep_id == frame_episode_id
                            )
                            # Causal upper-bound proxy: only attribute a touch <= causal_cutoff
                            # while a contact is active or a touch report arrived in this frame
                            # window, AND strictly within the current active contact episode
                            # (never crossing a completed finger-up gap into a prior gesture).
                            if 0.0 <= dt_causal <= 250.0 and (
                                touches_since_prev_frame > 0 or finger_down
                            ):
                                if same_episode and (
                                    ep_active_at_cutoff or ep_lifted_in_frame_before_cutoff
                                ):
                                    touch_to_latch = dt_causal
                                    attributed_episode_id = cand_ep_id
                                    _record_stage(sc_name, "touch_to_latch_ms", touch_to_latch)
                                    input_causality_stats["frames_with_causal_touch"] += 1
                                else:
                                    input_causality_stats["frames_cross_gesture_touch_rejected"] += 1
                                    if last_touch_to_latch > 0.0:
                                        input_causality_stats["frames_only_post_cutoff_touch_rejected"] += 1
                            elif last_touch_to_latch > 0.0:
                                input_causality_stats["frames_only_post_cutoff_touch_rejected"] += 1
                        elif last_touch_to_latch > 0.0:
                            input_causality_stats["frames_only_post_cutoff_touch_rejected"] += 1
                    elif last_touch_to_latch > 0.0:
                        input_causality_stats["frames_with_any_touch_no_causal_anchor"] += 1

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
                        metal_queue_wait_ms=f_mtl_qwait,
                        metal_cb_lifetime_ms=f_cb_life,
                        metal_caller_preempt_or_wait_ms=f_caller_preempt,
                        metal_encode_wall_ms=f_enc_wall,
                        metal_encode_cpu_ms=f_enc_cpu,
                        has_split_v2_m2v=frame_has_split_v2,
                        has_true_thread_cpu=frame_has_true_cpu,
                        has_legacy_unsplit_m2v=(
                            frame_has_legacy_unsplit
                            or (trace_has_legacy_m2v and not trace_has_split_v2_m2v)
                        ),
                        has_userspace_events=has_userspace_events,
                    )
                    frame_rejected_cb_edges = sum(
                        rejected_edges_by_fence.get(fid, 0) for fid in rel_fences
                    )
                    frame_input_span_ms = (
                        max(0.0, win_last_touch_ts_ms - win_first_touch_ts_ms)
                        if (win_first_touch_ts_ms is not None and win_last_touch_ts_ms is not None)
                        else 0.0
                    )
                    frame_phase = "unknown"
                    frame_substep = ""
                    frame_phase_source = "none"
                    win_markers = phase_markers_by_win.get(win_idx)
                    if win_markers:
                        exp_phase, exp_substep = _resolve_explicit_phase_for_interval(
                            win_markers, prev_frame_ts_ms, ev.ts_ms, sid
                        )
                        if exp_phase != "unknown":
                            frame_phase = exp_phase
                            frame_substep = exp_substep
                            frame_phase_source = "explicit_marker"
                    if frame_phase == "unknown" and sc_name in scenario_has_touch:
                        frame_phase_source = "touch_delta_fallback"
                        if win_touch_moving_moves > 0 and (
                            win_touch_moving_moves >= win_touch_stationary_moves
                            or win_touch_displacement_px >= 4.0
                        ):
                            frame_phase = "drag"
                        elif (
                            (win_touch_stationary_moves >= 2 and win_touch_moving_moves == 0)
                            or (
                                win_touch_stationary_moves > 0
                                and win_touch_moving_moves == 0
                                and win_touch_down_count == 0
                                and win_touch_release_count == 0
                            )
                            or (
                                win_touch_down_count == 0
                                and win_touch_release_count == 0
                                and win_touch_move_count == 0
                                and finger_down
                                and last_move_was_stationary
                            )
                        ):
                            frame_phase = "constant_hold"
                        elif win_touch_release_count > 0 and win_touch_moving_moves == 0:
                            frame_phase = "release"
                        elif win_touch_down_count > 0 and win_touch_moving_moves == 0:
                            frame_phase = "down"
                        elif finger_down:
                            frame_phase = "constant_hold" if last_move_was_stationary else "drag"
                        else:
                            since_up = (
                                (ev.ts_ms - last_touch_up_ts_ms)
                                if last_touch_up_ts_ms is not None
                                else None
                            )
                            if since_up is not None and 0.0 <= since_up <= 250.0:
                                frame_phase = "inertia"
                            elif since_up is not None and 250.0 < since_up <= 650.0:
                                frame_phase = "transition"
                            else:
                                frame_phase = "idle"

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
                        metal_encode_cpu_ms=round(f_enc_cpu, 4),
                        metal_caller_cpu_ms=round(f_caller_cpu, 4),
                        metal_queue_wait_ms=round(f_mtl_qwait, 4),
                        metal_commit_wall_ms=round(f_commit_wall, 4),
                        metal_cb_lifetime_ms=round(f_cb_life, 4),
                        m2v_split_v2=frame_has_split_v2,
                        m2v_true_thread_cpu=frame_has_true_cpu,
                        encode_thread_wall_ms=round(f_enc_wall, 4),
                        caller_wall_ms=round(f_caller_wall, 4),
                        caller_preempt_or_wait_ms=round(f_caller_preempt, 4),
                        hid_to_metal_ms=round(f_h2m, 4),
                        fence_irq_delay_ms=round(f_irq, 4),
                        dpu_latch_wait_ms=round(latch_wait_ms, 4),
                        touch_to_latch_ms=round(touch_to_latch, 4),
                        last_touch_to_latch_ms=round(last_touch_to_latch, 4),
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
                        phase=frame_phase,
                        substep=frame_substep,
                        phase_source=frame_phase_source,
                        input_span_ms=round(frame_input_span_ms, 4),
                        touch_move_count=win_touch_move_count,
                        touch_stationary_moves=win_touch_stationary_moves,
                        touch_displacement_px=round(win_touch_displacement_px, 2),
                        rejected_cb_edges=frame_rejected_cb_edges,
                        contact_episode_id=attributed_episode_id,
                    )
                    frame_records.append(fr)
                    emitted_frame = True
                    if build_perfetto:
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

            if not emitted_frame:
                # Anchor latch (first frame in window) or idle-excluded boundary: mark its own
                # target/earlier fences consumed while carrying strictly newer pipelined fences
                # forward to the next frame so they are never lost or misattributed.
                anchor_target_rb = (
                    rb_write_ev_by_fence.get(target_kmd_fence) if target_kmd_fence != 0 else None
                )
                if target_kmd_fence != 0:
                    attributed_fences.add(target_kmd_fence)
                    for rec in cb_by_fence.get(target_kmd_fence, ()):
                        claimed_bound_cb_ids.add(id(rec))
                for fid in win_fences:
                    if fid == 0 or fid == target_kmd_fence or fid in attributed_fences:
                        continue
                    rb_ev = rb_write_ev_by_fence.get(fid)
                    if rb_ev is None:
                        continue
                    is_comp_rb = bool(rb_ev.cpu_flags & 0x100) or (
                        rb_ev.pid != 0 and rb_ev.pid in compositor_pids
                    )
                    if not is_comp_rb and compositor_pids:
                        continue
                    is_future = (
                        (flip_submit_ts_ms is not None and rb_ev.ts_ms > flip_submit_ts_ms)
                        or (anchor_target_rb is not None and rb_ev.ts_ms > anchor_target_rb.ts_ms)
                        or (target_kmd_fence != 0 and _fence_is_newer(fid, target_kmd_fence))
                    )
                    if is_future:
                        if fid not in carry_fences:
                            carry_fences.append(fid)
                    else:
                        attributed_fences.add(fid)
                        for rec in cb_by_fence.get(fid, ()):
                            claimed_bound_cb_ids.add(id(rec))

            prev_frame_ts_ms = ev.ts_ms
            prev_window_idx = win_idx
            prev_was_in_gesture = in_gesture_now
            finger_down_at_prev_frame = finger_down
            first_lift_in_gap_ts_ms = None
            new_down_in_gap_ts_ms = None
            touches_since_prev_frame = 0
            active_touches_since_prev_frame = 0
            win_touch_down_count = 0
            win_touch_release_count = 0
            win_touch_move_count = 0
            win_touch_moving_moves = 0
            win_touch_stationary_moves = 0
            win_touch_displacement_px = 0.0
            win_first_touch_ts_ms = None
            win_last_touch_ts_ms = None
            win_fences[:] = carry_fences
            win_gpu_exec.clear()
            win_kmd_qwait.clear()
            win_kmd_sw_wait.clear()
            win_gpu_rb_qwait.clear()
            win_kmd_lock_events.clear()
            win_wus_events.clear()
            win_fallback_cbs.clear()
            win_fallback_cb_ids.clear()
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
            ex_sub = _compute_excess_time_stats(sub)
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
                "excess_time_gt_33_33ms_ms": ex_sub["excess_time_gt_33_33ms_ms"],
                "excess_time_ms_per_min": ex_sub["excess_time_ms_per_min"],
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

        # Per-phase & per-substep breakdown (never erases any long interval!)
        phase_frames_map: dict[str, list[FrameRecord]] = defaultdict(list)
        substep_frames_map: dict[str, list[FrameRecord]] = defaultdict(list)
        phase_sources_seen: set[str] = set()
        for f in frames:
            phase_frames_map[f.phase].append(f)
            if f.substep:
                substep_frames_map[f.substep].append(f)
            if f.phase_source and f.phase_source != "none":
                phase_sources_seen.add(f.phase_source)

        phase_order = [
            "down",
            "drag",
            "constant_hold",
            "release",
            "inertia",
            "transition",
            "idle",
            "unknown",
        ]
        phases_out: dict[str, Any] = {}
        for pname in phase_order + sorted(k for k in phase_frames_map if k not in phase_order):
            p_list = phase_frames_map.get(pname)
            if not p_list:
                continue
            p_sum = _subset_frame_summary(p_list)
            p_sum["avg_displacement_px"] = round(
                sum(f.touch_displacement_px for f in p_list) / float(len(p_list)), 2
            )
            p_sum["stationary_move_frames"] = sum(
                1 for f in p_list if f.touch_stationary_moves > 0
            )
            p_sum["rejected_cb_edges"] = sum(f.rejected_cb_edges for f in p_list)
            phases_out[pname] = p_sum

        substeps_out: dict[str, Any] = {}
        for sname_key in sorted(substep_frames_map):
            substeps_out[sname_key] = _subset_frame_summary(substep_frames_map[sname_key])

        if len(phase_sources_seen) > 1:
            bucket_phase_source = "mixed"
        elif len(phase_sources_seen) == 1:
            bucket_phase_source = next(iter(phase_sources_seen))
        else:
            bucket_phase_source = "none"

        raw_excess = _compute_excess_time_stats(frames)
        active_motion_frames = ag_frames if ag_frames else frames
        active_motion_excess = _compute_excess_time_stats(active_motion_frames)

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

        mcb_comp = _summarize_metal_cb_role(metal_cb_role_data[bucket_key]["compositor"])
        mcb_noncomp = _summarize_metal_cb_role(metal_cb_role_data[bucket_key]["non_compositor"])
        b_v2_cnt = mcb_comp["split_v2_count"] + mcb_noncomp["split_v2_count"]
        b_v2_enc_cnt = mcb_comp["split_v2_enc_count"] + mcb_noncomp["split_v2_enc_count"]
        b_true_cpu_cnt = mcb_comp["true_thread_cpu_count"] + mcb_noncomp["true_thread_cpu_count"]
        b_leg_cnt = mcb_comp["legacy_unsplit_count"] + mcb_noncomp["legacy_unsplit_count"]
        metal_cb_summary = {
            "timing_mode": _m2v_timing_mode(b_v2_cnt, b_leg_cnt),
            "cpu_time_source": _m2v_cpu_time_source(b_true_cpu_cnt, b_v2_enc_cnt, b_v2_cnt, b_leg_cnt),
            "compositor": mcb_comp,
            "non_compositor": mcb_noncomp,
        }

        bucket_out: dict[str, Any] = {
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
            "excess_time_gt_33_33ms_ms": raw_excess["excess_time_gt_33_33ms_ms"],
            "excess_time_ms_per_min": raw_excess["excess_time_ms_per_min"],
            "active_motion_excess_time": active_motion_excess,
            "active_touch": active_touch_summary,
            "active_gesture": active_gesture_summary,
            "phase_source": bucket_phase_source,
            "phases": phases_out,
            "substeps": substeps_out,
            "stage_latencies_ms": stages,
            "metal_cb_stats": metal_cb_summary,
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
        if sc_name == "VERTICAL_SCROLL":
            sub_src, onset_rel_ms, splash_fr, steady_fr = _split_vertical_scroll_subphases(
                frames,
                scenario_start_ts_by_name.get("VERTICAL_SCROLL"),
                first_touch_ts_by_scenario.get("VERTICAL_SCROLL"),
            )
            splash_sum = _subset_frame_summary(splash_fr)
            steady_sum = _subset_frame_summary(steady_fr)
            splash_ms = sum(f.frame_time_ms for f in splash_fr)
            steady_ms = sum(f.frame_time_ms for f in steady_fr)
            splash_sum["share_of_frames_pct"] = round(100.0 * len(splash_fr) / n, 2) if n > 0 else 0.0
            splash_sum["share_of_duration_pct"] = (
                round(100.0 * splash_ms / active_ms, 2) if active_ms > 0.0 else 0.0
            )
            steady_sum["share_of_frames_pct"] = round(100.0 * len(steady_fr) / n, 2) if n > 0 else 0.0
            steady_sum["share_of_duration_pct"] = (
                round(100.0 * steady_ms / active_ms, 2) if active_ms > 0.0 else 0.0
            )
            bucket_out["scroll_subphases"] = {
                "classification_source": sub_src,
                "steady_onset_rel_ms": onset_rel_ms,
                "launch_splash": splash_sum,
                "steady_scroll": steady_sum,
            }
        return bucket_out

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

    # 4-scene pooled continuity metric (HOME_SWIPE, CONTROL_CENTER, TODAY_VIEW, MULTITASK_SWITCH)
    # alongside raw and Active-Gesture distributions.
    def _summarize_pooled_frames(p_frames: list[FrameRecord]) -> dict[str, Any]:
        pft = sorted(f.frame_time_ms for f in p_frames)
        pn = len(pft)
        pms = sum(pft)
        p_thresholds = (
            ("gt_8_33ms", 8.3334),
            ("gt_16_67ms", 16.6667),
            ("gt_33_33ms", 33.3334),
            ("gt_50ms", 50.0),
            ("gt_100ms", 100.0),
        )
        if pn > 0:
            pk = max(1, int(math.ceil(pn * 0.01)))
            p_slow = sum(pft[-pk:]) / pk
            pooled_fps = round((1000.0 * pn) / pms, 2) if pms > 0.0 else 0.0
            fps_1pct = round(1000.0 / p_slow, 2) if p_slow > 0.0 else 0.0
            ft_d = {
                "mean": round(pms / pn, 4),
                "min": round(pft[0], 4),
                "p50": _percentile(pft, 50.0),
                "p90": _percentile(pft, 90.0),
                "p95": _percentile(pft, 95.0),
                "p99": _percentile(pft, 99.0),
                "p99_9": _percentile(pft, 99.9),
                "max": round(pft[-1], 4),
            }
            jk_d = {k: sum(1 for x in pft if x > thr) for k, thr in p_thresholds}
        else:
            pooled_fps = 0.0
            fps_1pct = 0.0
            ft_d = {"mean": 0.0, "min": 0.0, "p50": 0.0, "p90": 0.0, "p95": 0.0, "p99": 0.0, "p99_9": 0.0, "max": 0.0}
            jk_d = {k: 0 for k, _ in p_thresholds}
        ex_d = _compute_excess_time_stats(p_frames)
        return {
            "frame_count": pn,
            "duration_s": round(pms / 1000.0, 4),
            "pooled_fps": pooled_fps,
            "fps_1pct_low": fps_1pct,
            "p50_ms": ft_d["p50"],
            "p95_ms": ft_d["p95"],
            "p99_ms": ft_d["p99"],
            "max_ms": ft_d["max"],
            "frame_time_ms": ft_d,
            "jank_counts": jk_d,
            "excess_time_gt_33_33ms_ms": ex_d["excess_time_gt_33_33ms_ms"],
            "excess_time_ms_per_min": ex_d["excess_time_ms_per_min"],
            "active_motion_s": ex_d["active_motion_s"],
        }

    four_scene_raw_frames = [
        f for f in frame_records if f.scenario_name in FOUR_SCENE_CONTINUITY_SCENARIOS
    ]
    four_scene_ag_frames = [f for f in four_scene_raw_frames if f.active_gesture]
    four_scene_included = [
        sc for sc in FOUR_SCENE_CONTINUITY_SCENARIOS
        if sc in scenarios_out and int(scenarios_out[sc].get("frame_count", 0)) > 0
    ]
    four_scene_missing = [
        sc for sc in FOUR_SCENE_CONTINUITY_SCENARIOS if sc not in four_scene_included
    ]
    four_scene_ag_summary = _summarize_pooled_frames(four_scene_ag_frames)
    four_scene_raw_summary = _summarize_pooled_frames(four_scene_raw_frames)
    four_scene_pooled_continuity: dict[str, Any] = {
        "scenarios_target": list(FOUR_SCENE_CONTINUITY_SCENARIOS),
        "scenarios_included": four_scene_included,
        "scenarios_missing": four_scene_missing,
        "complete": len(four_scene_missing) == 0,
        **four_scene_ag_summary,
        "active_gesture": four_scene_ag_summary,
        "raw": four_scene_raw_summary,
    }

    settings_fg_ver = _evaluate_settings_foreground(
        manifest,
        set(scenarios_out.keys()),
        require_settings_foreground,
        manifest_dir=manifest_dir,
        evidence_root=evidence_root,
    )
    if settings_fg_ver["applicable"] and "VERTICAL_SCROLL" in scenarios_out:
        scenarios_out["VERTICAL_SCROLL"]["validity"] = {
            "valid": settings_fg_ver["valid"],
            "status": settings_fg_ver["status"],
            "effective_status": settings_fg_ver.get("effective_status"),
            "valid_for_vertical_scroll": settings_fg_ver.get("valid_for_vertical_scroll"),
            "observed_app": settings_fg_ver["observed_app"],
            "evidence": settings_fg_ver["evidence"],
            "evidence_valid": settings_fg_ver.get("evidence_valid", False),
            "evidence_resolved_path": settings_fg_ver.get("evidence_resolved_path"),
            "rejection_reason": settings_fg_ver.get("rejection_reason"),
            "reason": settings_fg_ver["reason"],
        }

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
    elif frame_source != "DPU_LATCH" and not allow_diagnostic_frame_source:
        invalid_reasons.append(
            f"non_canonical_frame_source={frame_source} (formal smoothness acceptance requires DPU_LATCH)"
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

    structural_valid = len(invalid_reasons) == 0
    if settings_fg_ver["applicable"] and settings_fg_ver["valid"] is False:
        invalid_reasons.append(f"settings_foreground_invalid: {settings_fg_ver['reason']}")

    is_valid = len(invalid_reasons) == 0
    four_scene_valid = (
        structural_valid
        and len(four_scene_missing) == 0
        and four_scene_ag_summary["frame_count"] > 0
    )
    vertical_scroll_valid: bool | None = (
        settings_fg_ver["valid"] if settings_fg_ver["applicable"] else None
    )
    five_scene_valid = (
        is_valid
        and len(four_scene_missing) == 0
        and ("VERTICAL_SCROLL" in scenarios_out)
        and int(scenarios_out["VERTICAL_SCROLL"].get("frame_count", 0)) > 0
        and (vertical_scroll_valid is not False)
    )
    validity = {
        "valid": is_valid,
        "status": "VALID" if is_valid else "INVALID",
        "invalid_reasons": invalid_reasons,
        "min_frames": min_frames,
        "frame_count": overall["frame_count"],
        "active_duration_s": overall["duration_s"],
        "frame_source": frame_source,
        "canonical_frame_source": frame_source == "DPU_LATCH",
        "allow_diagnostic_frame_source": allow_diagnostic_frame_source,
        "missing_scenarios": missing_scenarios,
        "active_freeze_count": active_freeze_counts["__OVERALL__"],
        "user_event_counts": user_event_counts,
        "vertical_scroll_valid": vertical_scroll_valid,
        "four_scene_valid": four_scene_valid,
        "five_scene_valid": five_scene_valid,
        "settings_foreground_status": settings_fg_ver["status"],
    }

    input_causality_stats["contact_episodes_total"] = len(contact_episodes)
    trace_dur_s = round((events[-1].ts_ms - events[0].ts_ms) / 1000.0, 4) if len(events) >= 2 else 0.0
    metal_correlation["cpu_time_source"] = overall["metal_cb_stats"]["cpu_time_source"]
    shader_meta_unique_sigs = len({sig for (_p, sig) in shader_meta_by_pid_sig})
    lean_mode = bool(hdr.flags & HDR_FLAG_LEAN)
    rp_gpu_profile = {
        "span_count": rp_gpu_span_count,
        "total_measured_gpu_ms": round(rp_gpu_total_ms, 4),
        "unique_groups": len(rp_gpu_groups),
        "shader_meta_events": shader_meta_event_count,
        "shader_meta_unique_sigs": shader_meta_unique_sigs,
        "shader_meta_unique_keys": len(shader_meta_by_pid_sig),
        "shader_meta_collisions": len(shader_meta_collided_keys),
        "top_passes": top_gpu_render_passes,
    }
    summary = {
        "schema_version": SCHEMA_VERSION,
        "validity": validity,
        "settings_foreground_verification": settings_fg_ver,
        "warnings": trace_warnings,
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
            "lean_mode": lean_mode,
            "trace_mode": "lean" if lean_mode else "full",
            "flags": hdr.flags,
            "frame_source": frame_source,
            "m2v_timing_mode": overall["metal_cb_stats"]["timing_mode"],
            "cpu_time_source": overall["metal_cb_stats"]["cpu_time_source"],
            "idle_gap_threshold_ms": idle_gap_ms,
            "trace_duration_s": trace_dur_s,
            "active_duration_s": overall["duration_s"],
            "idle_excluded_s": overall["idle_excluded_s"],
            "phase_marker_count": len(all_phase_markers),
            "event_type_counts": dict(sorted(type_counts.items())),
            "user_event_counts": user_event_counts,
        },
        "metal_correlation": metal_correlation,
        "input_latency_causality": input_causality_stats,
        "four_scene_pooled_continuity": four_scene_pooled_continuity,
        "overall": overall,
        "scenarios": scenarios_out,
        "top_gpu_render_passes": top_gpu_render_passes,
        "gpu_render_pass_span_summary": {
            "span_count": rp_gpu_span_count,
            "total_measured_gpu_ms": round(rp_gpu_total_ms, 4),
            "unique_groups": len(rp_gpu_groups),
            "shader_meta_events": shader_meta_event_count,
            "shader_meta_unique_sigs": shader_meta_unique_sigs,
            "shader_meta_unique_keys": len(shader_meta_by_pid_sig),
            "shader_meta_collisions": len(shader_meta_collided_keys),
        },
        "render_pass_gpu_profile": rp_gpu_profile,
        "thermal_telemetry": thermal_telemetry,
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
        "metal_encode_cpu_ms",
        "metal_caller_cpu_ms",
        "metal_queue_wait_ms",
        "metal_commit_wall_ms",
        "metal_cb_lifetime_ms",
        "m2v_split_v2",
        "m2v_true_thread_cpu",
        "encode_thread_wall_ms",
        "caller_wall_ms",
        "caller_preempt_or_wait_ms",
        "hid_to_metal_ms",
        "fence_irq_delay_ms",
        "dpu_latch_wait_ms",
        "touch_to_latch_ms",
        "last_touch_to_latch_ms",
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
        "phase",
        "substep",
        "phase_source",
        "input_span_ms",
        "touch_move_count",
        "touch_stationary_moves",
        "touch_displacement_px",
        "rejected_cb_edges",
        "contact_episode_id",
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
    m2v_v2_present = int(ov.get("stage_latencies_ms", {}).get("m2v_encode_ms", {}).get("count", 0)) > 0
    preempt_present = int(ov.get("stage_latencies_ms", {}).get("caller_preempt_or_wait_ms", {}).get("count", 0)) > 0
    gpu_present = int(ov.get("stage_latencies_ms", {}).get("gpu_exec_ms", {}).get("count", 0)) > 0
    m2v_mode = hdr.get("m2v_timing_mode") or ov.get("metal_cb_stats", {}).get("timing_mode", "none")
    cpu_time_src = hdr.get("cpu_time_source") or ov.get("metal_cb_stats", {}).get("cpu_time_source", "NONE")
    mc = summary.get("metal_correlation", {})

    status_str = val.get("status", "VALID" if ov["frame_count"] > 0 else "INVALID")
    invalid_reasons = val.get("invalid_reasons", [])
    validity_line = (
        f"- **Validity**: **{status_str}**"
        + (f" ({'; '.join(invalid_reasons)})" if invalid_reasons else "")
    )
    ue_summary = ", ".join(f"{name}={int(ue_counts.get(name, 0))}" for _, name in USER_EVENT_TYPES)
    if m2v_mode == "legacy_unsplit":
        m2v_mode_note = "`legacy_unsplit` (CB lifetime only; pure CPU encode requires SPLIT_V2)"
    else:
        m2v_mode_note = f"`{m2v_mode}`"
    if cpu_time_src == "THREAD_EXTENDED_INFO":
        cpu_src_note = "`THREAD_EXTENDED_INFO` (kernel-accounted true per-thread CPU)"
    elif cpu_time_src == "WALL_CLOCK_FALLBACK":
        cpu_src_note = "`WALL_CLOCK_FALLBACK` (legacy wall-clock active time; includes preemption/lock wait)"
    else:
        cpu_src_note = f"`{cpu_time_src}`"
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
        f"- **Events**: {hdr['event_count']} retained / {hdr['total_written']} written (dropped={hdr['dropped']}, wrapped={hdr['wrapped']}, mode=`{hdr.get('trace_mode', 'full')}`)",
        f"- **Duration**: trace={hdr['trace_duration_s']:.3f}s, active={hdr['active_duration_s']:.3f}s, "
        f"idle_excluded={hdr['idle_excluded_s']:.3f}s, active_freezes_gt_500ms={val.get('active_freeze_count', ov.get('active_freeze_count', 0))} "
        f"(frame_source={hdr['frame_source']})",
        overall_line,
        f"- **Jank frames**: >8.33ms={ov['jank_counts']['gt_8_33ms']}, >16.67ms={ov['jank_counts']['gt_16_67ms']}, "
        f">33.33ms={ov['jank_counts']['gt_33_33ms']}, >50ms={ov['jank_counts']['gt_50ms']}, >100ms={ov['jank_counts']['gt_100ms']} "
        f"(excess >33.33ms: {ov.get('excess_time_gt_33_33ms_ms', 0.0):.1f} ms, {ov.get('excess_time_ms_per_min', 0.0):.1f} ms/min)",
        f"- **Userspace events**: {ue_summary} (M2V timing: {m2v_mode_note}; CPU source: {cpu_src_note})",
    ]
    fg_ver = summary.get("settings_foreground_verification")
    if isinstance(fg_ver, dict) and fg_ver.get("applicable"):
        rej_s = (
            f", rejection_reason=`{fg_ver['rejection_reason']}`"
            if fg_ver.get("rejection_reason")
            else ""
        )
        lines.append(
            f"- **Settings foreground verification (`VERTICAL_SCROLL`)**: `{fg_ver.get('status', 'UNCHECKED')}` "
            f"(effective=`{fg_ver.get('effective_status', 'unknown')}`, observed=`{fg_ver.get('observed_app')}`, "
            f"evidence=`{fg_ver.get('evidence')}`{rej_s}"
            + (f", reason={fg_ver['reason']}" if fg_ver.get("reason") else "")
            + ")"
        )
    fsc = summary.get("four_scene_pooled_continuity")
    if isinstance(fsc, dict) and int(fsc.get("frame_count", 0)) > 0:
        fsc_raw = fsc.get("raw", {})
        lines.append(
            f"- **4-Scene Pooled Continuity** ({len(fsc.get('scenarios_included', []))}/4 scenes, complete={fsc.get('complete', False)}): "
            f"AG **pooled_fps={fsc['pooled_fps']:.2f}**, P99={fsc['p99_ms']:.2f}ms, "
            f"excess={fsc.get('excess_time_ms_per_min', 0.0):.1f} ms/min "
            f"(raw pooled_fps={fsc_raw.get('pooled_fps', 0.0):.2f}, P99={fsc_raw.get('p99_ms', 0.0):.2f}ms)"
        )
    ic = summary.get("input_latency_causality")
    if isinstance(ic, dict) and (
        int(ic.get("frames_with_causal_touch", 0)) > 0
        or int(ic.get("contact_episodes_total", 0)) > 0
        or int(ic.get("frames_cross_gesture_touch_rejected", 0)) > 0
    ):
        ov_ttl = ov.get("stage_latencies_ms", {}).get("touch_to_latch_ms", {})
        ttl_s = (
            f"P50={ov_ttl['p50']:.2f}ms, P95={ov_ttl['p95']:.2f}ms, P99={ov_ttl['p99']:.2f}ms, max={ov_ttl['max']:.2f}ms"
            if int(ov_ttl.get("count", 0)) > 0
            else "N/A"
        )
        lines.append(
            f"- **Touch-to-latch (`touch_to_latch_ms`, causal upper-bound proxy)**: {ttl_s} "
            f"(causal_frames={ic.get('frames_with_causal_touch', 0)}, episodes={ic.get('contact_episodes_total', 0)}, "
            f"post_submit_excluded={ic.get('frames_post_submit_touch_excluded', 0)}, "
            f"post_flip_excluded={ic.get('frames_post_flip_touch_excluded', 0)}, "
            f"cross_gesture_rejected={ic.get('frames_cross_gesture_touch_rejected', 0)}, "
            f"only_post_cutoff_rejected={ic.get('frames_only_post_cutoff_touch_rejected', 0)}; "
            f"*causal upper-bound proxy anchored to latest same-episode touch <= earliest submit/flip*)"
        )
    if mc and (int(mc.get("cb_total", 0)) > 0 or mc.get("binding_source", "none") != "none"):
        rej_reasons = mc.get("cb_fence_rejected_reasons") or {}
        rej_note = (
            f", rejected_reasons=`{rej_reasons}`"
            if rej_reasons
            else ""
        )
        lines.append(
            f"- **Metal CB<->Fence correlation**: source=`{mc.get('binding_source', 'none')}`, "
            f"bound={mc.get('cb_fence_bound_count', 0)}/{mc.get('cb_total', 0)} ({mc.get('cb_fence_bound_pct', 0.0):.1f}%), "
            f"edges_admitted={mc.get('cb_fence_edges_admitted', 0)}/{mc.get('cb_fence_edges_total', 0)} "
            f"(checked={mc.get('cb_fence_edges_checked', 0)}, rejected={mc.get('cb_fence_edges_rejected', 0)}, "
            f"unknown={mc.get('cb_fence_edges_unknown', 0)}{rej_note}), "
            f"causal_ok={mc.get('cb_fence_causal_ok_count', 0)}/{mc.get('cb_fence_causal_checked', 0)} "
            f"({mc.get('cb_fence_causal_ok_pct', 0.0):.1f}%), "
            f"rb_before_create>1ms={mc.get('cb_fence_rb_before_create_1ms_count', 0)} "
            f"({mc.get('cb_fence_rb_before_create_1ms_pct', 0.0):.2f}%), "
            f"coalesced_binds={mc.get('coalesced_submit_binds', 0)}, "
            f"multi_fence_cbs={mc.get('multi_fence_cb_count', 0)}"
        )
    if mc.get("causal_fence_misbind"):
        lines.append(
            f"- **WARNING (`CAUSAL_FENCE_MISBIND`)**: "
            f"{mc.get('cb_fence_rb_before_create_1ms_count', 0)}/{mc.get('cb_fence_causal_checked', 0)} "
            f"({mc.get('cb_fence_rb_before_create_1ms_pct', 0.0):.2f}%) bound Metal CBs have "
            f"`KMD_RB_WRITE` >1.0ms before `cb_created_ts` (exceeds >{CAUSAL_MISBIND_WARN_THRESHOLD_PCT:.1f}% threshold; "
            f"binding_source=`{mc.get('binding_source', 'none')}`)"
        )
    lines.extend(
        [
            "",
            "## Per-Scenario Breakdown",
            "",
            "| Scenario | Frames | Avg FPS | 1% Low | P50 (ms) | P95 (ms) | P99 (ms) | >16.67ms | >33.33ms | GPU P95 | Queue P95 | WUS P95 | M2V P95 | Latch P95 |",
            "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
        ]
    )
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

    # Per-phase breakdown table (explicit phase sub-markers or touch-delta fallback)
    phase_rows: list[str] = []
    for name, sc in summary["scenarios"].items():
        phases = sc.get("phases") or {}
        psrc = sc.get("phase_source", "none")
        for pname, pdata in phases.items():
            if pname == "unknown" and psrc == "none":
                continue
            phase_rows.append(
                f"| {name} | `{pname}` | `{psrc}` | {pdata['frame_count']} | "
                f"{pdata['fps_avg']:.2f} | {pdata['p50_ms']:.2f} | {pdata['p95_ms']:.2f} | "
                f"{pdata['p99_ms']:.2f} | {pdata['max_ms']:.2f} | "
                f"{pdata.get('excess_time_gt_33_33ms_ms', 0.0):.1f} | "
                f"{pdata.get('excess_time_ms_per_min', 0.0):.1f} |"
            )
    if phase_rows:
        lines.extend(
            [
                "",
                "## Per-Phase Breakdown (Explicit Markers & Touch-Delta Fallback)",
                "",
                "| Scenario | Phase | Source | Frames | Avg FPS | P50 (ms) | P95 (ms) | P99 (ms) | Max (ms) | Excess >33.33ms (ms) | Excess (ms/min) |",
                "| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
                *phase_rows,
            ]
        )

    vs_sc = summary["scenarios"].get("VERTICAL_SCROLL")
    vs_sub = vs_sc.get("scroll_subphases") if isinstance(vs_sc, dict) else None
    if isinstance(vs_sub, dict) and int(vs_sc.get("frame_count", 0)) > 0:
        onset_ms = vs_sub.get("steady_onset_rel_ms")
        onset_s = f"+{float(onset_ms):.1f} ms" if onset_ms is not None else "N/A"
        lines.extend(
            [
                "",
                "## VERTICAL_SCROLL Sub-Phase Breakdown (`launch_splash` vs `steady_scroll`)",
                "",
                f"- **Classification**: `{vs_sub.get('classification_source', 'none')}` "
                f"(steady_scroll onset: {onset_s} after scenario start; aggregate `VERTICAL_SCROLL` metrics unchanged)",
                "",
                "| Sub-Phase | Frames | Share (%) | Duration (s) | Avg FPS | 1% Low | P50 (ms) | P95 (ms) | P99 (ms) | Max (ms) | >16.67ms | >33.33ms |",
                "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
            ]
        )
        for sp_key in ("launch_splash", "steady_scroll"):
            sp = vs_sub.get(sp_key) or {}
            sp_n = int(sp.get("frame_count", 0))
            if sp_n > 0:
                fps_s = f"{sp['fps_avg']:.2f}"
                low_s = f"{sp['fps_1pct_low']:.2f}"
                p50_s = f"{sp['p50_ms']:.2f}"
                p95_s = f"{sp['p95_ms']:.2f}"
                p99_s = f"{sp['p99_ms']:.2f}"
                max_s = f"{sp['max_ms']:.2f}"
            else:
                fps_s = low_s = p50_s = p95_s = p99_s = max_s = "N/A"
            lines.append(
                f"| `{sp_key}` | {sp_n} | {sp.get('share_of_frames_pct', 0.0):.1f}% | "
                f"{sp.get('duration_s', 0.0):.3f} | {fps_s} | {low_s} | {p50_s} | {p95_s} | {p99_s} | {max_s} | "
                f"{sp.get('gt_16_67ms', 0)} | {sp.get('gt_33_33ms', 0)} |"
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

    # Top-20 Heaviest GPU Render Passes (19.2 MHz HW Timestamps)
    rp_profile = summary.get("render_pass_gpu_profile", {})
    top_rp_gpu = rp_profile.get("top_passes", summary.get("top_gpu_render_passes", []))
    rp_gpu_meta = summary.get("gpu_render_pass_span_summary", rp_profile)
    lines.extend(
        [
            "",
            "## Top-20 Heaviest GPU Render Passes (19.2 MHz HW Timestamps)",
            "",
        ]
    )
    if not top_rp_gpu:
        lines.append("- N/A (0 `RENDER_PASS_GPU_SPAN` events captured)")
    else:
        sm_ev_cnt = int(rp_gpu_meta.get("shader_meta_events", 0))
        sm_uniq = int(rp_gpu_meta.get("shader_meta_unique_sigs", 0))
        sm_note = f"; shader_meta={sm_ev_cnt} events ({sm_uniq} unique sigs)" if sm_ev_cnt > 0 else ""
        lines.extend(
            [
                f"- **Measured spans**: {rp_gpu_meta.get('span_count', 0)} spans across "
                f"{rp_gpu_meta.get('unique_groups', len(top_rp_gpu))} unique pass signatures "
                f"(total measured pass GPU time={rp_gpu_meta.get('total_measured_gpu_ms', 0.0):.2f} ms{sm_note})",
                "",
                "| # | Scenario | Dims | Format | Mode | Pipeline | Count | Total GPU (ms) | Share (%) | Mean (ms) | P50 (ms) | P95 (ms) | Max (ms) | Avg Draws | Avg Tiles | Instrs | Tex | Reg/HReg | Waves | SS/SY | Spill | Flags |",
                "| ---: | --- | --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- | ---: | --- | ---: | --- |",
            ]
        )
        for row in top_rp_gpu:
            sm = row.get("shader_meta")
            pf = row.get("pass_flags")
            sm_st = row.get("shader_meta_status", "MATCHED" if isinstance(sm, dict) else "UNKNOWN")
            if isinstance(sm, dict):
                instrs_s = str(sm.get("fs_instrs", 0))
                tex_s = str(sm.get("fs_tex_cat5", 0))
                reg_s = f"{sm.get('fs_max_reg', 0)}/{sm.get('fs_max_half_reg', 0)}"
                waves_s = str(sm.get("fs_max_waves", 0))
                stall_s = f"{sm.get('fs_sstall', 0)}/{sm.get('fs_systall', 0)}"
                pvt_b = int(sm.get("pvtmem_bytes", 0))
                spill_s = f"{pvt_b}B" if pvt_b > 0 else ("SPILL" if sm.get("has_spills") else "0")
                flags_s = _format_shader_flags(sm, pf)
            else:
                instrs_s = "COLLIDED" if sm_st == "COLLIDED" else "-"
                tex_s = reg_s = waves_s = stall_s = spill_s = "-"
                flags_s = _format_shader_flags(None, pf) if isinstance(pf, dict) else "-"
            lines.append(
                f"| {row['rank']} | {row['scenario']} | `{row['dims']}` | `{row['color_fmt_name']}` | "
                f"{row['mode']} | `{row['pipeline_sig_hex']}` | {row['count']} | "
                f"{row['total_gpu_ms']:.2f} | {row['share_pct']:.1f}% | {row['mean_gpu_ms']:.2f} | "
                f"{row['p50_gpu_ms']:.2f} | {row['p95_gpu_ms']:.2f} | {row['max_gpu_ms']:.2f} | "
                f"{row['avg_draws']:.1f} | {row['avg_tiles']:.1f} | "
                f"{instrs_s} | {tex_s} | {reg_s} | {waves_s} | {stall_s} | {spill_s} | {flags_s} |"
            )

    # Metal CB <-> KMD Fence Causal Correlation Section
    if mc and int(mc.get("cb_total", 0)) > 0:
        lines.extend(
            [
                "",
                "## Metal CB <-> KMD Fence Causal Correlation",
                "",
                f"- **Binding source**: `{mc.get('binding_source', 'none')}` | "
                f"**Bound CBs**: {mc.get('cb_fence_bound_count', 0)}/{mc.get('cb_total', 0)} ({mc.get('cb_fence_bound_pct', 0.0):.2f}%)",
                f"- **Causal invariant (`rb_write_ts >= cb_created_ts - 0.05ms`)**: "
                f"{mc.get('cb_fence_causal_ok_count', 0)}/{mc.get('cb_fence_causal_checked', 0)} ({mc.get('cb_fence_causal_ok_pct', 0.0):.2f}%)",
                f"- **Causal violations**: `rb < create - 1.0ms` = {mc.get('cb_fence_rb_before_create_1ms_count', 0)} "
                f"({mc.get('cb_fence_rb_before_create_1ms_pct', 0.0):.2f}%), "
                f"`rb < create - 10us` = {mc.get('cb_fence_rb_before_create_10us_count', 0)}",
                f"- **Multi-CB / Multi-Fence submits**: coalesced_submit_binds={mc.get('coalesced_submit_binds', 0)}, "
                f"multi_fence_cb_count={mc.get('multi_fence_cb_count', 0)}",
            ]
        )
        if mc.get("causal_fence_misbind"):
            lines.append(
                f"- **WARNING (`CAUSAL_FENCE_MISBIND`)**: `cb_fence_rb_before_create_1ms_pct="
                f"{mc.get('cb_fence_rb_before_create_1ms_pct', 0.0):.2f}%` exceeds "
                f">{CAUSAL_MISBIND_WARN_THRESHOLD_PCT:.1f}%; inline fence correlation is stale/non-causal."
            )

    # Metal / M2V CB Timing Breakdown (Compositor vs Non-Compositor Apps)
    mcb_stats = ov.get("metal_cb_stats", {})
    mcb_comp = mcb_stats.get("compositor", {})
    mcb_app = mcb_stats.get("non_compositor", {})
    if int(mcb_comp.get("cb_count", 0)) > 0 or int(mcb_app.get("cb_count", 0)) > 0:
        cpu_hdr = (
            "### True Per-Thread CPU Timing (`THREAD_EXTENDED_INFO`)"
            if cpu_time_src == "THREAD_EXTENDED_INFO"
            else f"### M2V Encode Timing (`{cpu_time_src}`)"
        )
        lines.extend(
            [
                "",
                "## Metal / M2V Command Buffer Timing (Compositor vs App)",
                "",
                f"- **Timing mode**: {m2v_mode_note} | **CPU time source**: {cpu_src_note}",
                "",
                cpu_hdr,
                "",
                "| Role | CBs | Split V2 | True CPU | Legacy | Async | Enc Thread CPU P95 | Caller CPU P95 | Async Crit CPU P95 |",
                "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
            ]
        )
        for role_label, rdata in (("Compositor", mcb_comp), ("Non-Compositor Apps", mcb_app)):
            if int(rdata.get("cb_count", 0)) <= 0:
                continue
            tcpu = rdata.get("true_cpu_ms", {})
            use_true = int(rdata.get("true_thread_cpu_count", 0)) > 0
            enc_st = tcpu.get("encode_thread_cpu_ms") if use_true else rdata.get("metal_encode_cpu_ms")
            cal_st = tcpu.get("caller_cpu_ms") if use_true else rdata.get("metal_caller_cpu_ms")
            crit_st = tcpu.get("async_critical_cpu_ms") if use_true else rdata.get("m2v_encode_ms")
            lines.append(
                f"| {role_label} | {rdata['cb_count']} | {rdata['split_v2_count']} | "
                f"{rdata.get('true_thread_cpu_count', 0)} | {rdata['legacy_unsplit_count']} | "
                f"{rdata['async_count']} | "
                f"{_fmt_stage_val(enc_st, 'p95')} | "
                f"{_fmt_stage_val(cal_st, 'p95')} | "
                f"{_fmt_stage_val(crit_st, 'p95')} |"
            )
        lines.extend(
            [
                "",
                "### Wall-Clock, Preemption & Queue Timing",
                "",
                "| Role | Enc Thread Wall P95 | Caller Wall P95 | Caller Preempt/Wait P95 | Encode Queue Wait P95 | Commit Wall P95 | CB Lifetime P95 |",
                "| --- | ---: | ---: | ---: | ---: | ---: | ---: |",
            ]
        )
        for role_label, rdata in (("Compositor", mcb_comp), ("Non-Compositor Apps", mcb_app)):
            if int(rdata.get("cb_count", 0)) <= 0:
                continue
            wclk = rdata.get("wall_clock_ms", {})
            lines.append(
                f"| {role_label} | "
                f"{_fmt_stage_val(wclk.get('encode_thread_wall_ms', rdata.get('encode_thread_wall_ms')), 'p95')} | "
                f"{_fmt_stage_val(wclk.get('caller_wall_ms', rdata.get('caller_wall_ms')), 'p95')} | "
                f"{_fmt_stage_val(wclk.get('caller_preempt_or_wait_ms', rdata.get('caller_preempt_or_wait_ms')), 'p95')} | "
                f"{_fmt_stage_val(wclk.get('encode_queue_wait_ms', rdata.get('metal_queue_wait_ms')), 'p95')} | "
                f"{_fmt_stage_val(wclk.get('commit_wall_ms', rdata.get('metal_commit_wall_ms')), 'p95')} | "
                f"{_fmt_stage_val(wclk.get('cb_lifetime_ms', rdata.get('metal_cb_lifetime_ms')), 'p95')} |"
            )

    # Full-Trace Thermal Telemetry (EVT_THERMAL_SAMPLE)
    thm = summary.get("thermal_telemetry", {})
    if int(thm.get("samples", 0)) > 0:
        cpu_s = (
            f"{thm['cpu_c_min']:.1f} / {thm['cpu_c_avg']:.1f} / {thm['cpu_c_max']:.1f} °C"
            if thm.get("cpu_c_max") is not None
            else "N/A"
        )
        gpu_s = (
            f"{thm['gpu_c_min']:.1f} / {thm['gpu_c_avg']:.1f} / {thm['gpu_c_max']:.1f} °C"
            if thm.get("gpu_c_max") is not None
            else "N/A"
        )
        peak_s = f"{thm['peak_c_max']:.1f} °C" if thm.get("peak_c_max") is not None else "N/A"
        batt_s = (
            f"{thm['batt_c_min']:.1f}..{thm['batt_c_max']:.1f} °C"
            if thm.get("batt_c_max") is not None
            else "N/A"
        )
        opp_s = (
            f"{thm['opp_min']} / {thm['opp_avg']:.2f} / {thm['opp_max']}"
            if thm.get("opp_max") is not None
            else "N/A"
        )
        lines.extend(
            [
                "",
                "## Thermal Telemetry",
                "",
                f"- **Samples**: {thm['samples']} (thermal-capped samples={thm['cap_samples']})",
                f"- **CPU (min/avg/max)**: {cpu_s} | **GPU (min/avg/max)**: {gpu_s} | **Peak max**: {peak_s}",
                f"- **Battery (min..max)**: {batt_s} | **GPU OPP (min/avg/max)**: {opp_s}",
            ]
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
            "| # | Scenario | ts (ms) | Frame (ms) | GPU (ms) | Queue (ms) | WUS (ms) | M2V (ms) | Preempt (ms) | Latch (ms) | Root Cause | Detail |",
            "| ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- | --- |",
        ]
    )
    for fr in summary["slowest_frames"]:
        gpu_s = f"{fr['gpu_exec_ms']:.2f}" if gpu_present else "N/A"
        wus_s = f"{fr['wus_wait_ms']:.2f}" if wus_present else "N/A"
        m2v_s = f"{fr['m2v_encode_ms']:.2f}" if (m2v_v2_present or fr.get("m2v_split_v2")) else "N/A"
        pre_s = f"{fr.get('caller_preempt_or_wait_ms', 0.0):.2f}" if (preempt_present or fr.get("m2v_true_thread_cpu")) else "N/A"
        lines.append(
            f"| {fr['frame_idx']} | {fr['scenario_name']} | {fr['latch_ts_ms']:.1f} | "
            f"{fr['frame_time_ms']:.2f} | {gpu_s} | {fr['kmd_queue_wait_ms']:.2f} | "
            f"{wus_s} | {m2v_s} | {pre_s} | {fr['dpu_latch_wait_ms']:.2f} | "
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
        emit(
            t + 1.0,
            EVT_METAL_COMMIT,
            200,
            M2V_FLAG_COMPOSITOR | M2V_FLAG_ASYNC_ENC,
            swap,
            0x100 + (i & 3),
            1,
        )
        if wus_ms > 0.0:
            emit(
                t + 1.2 + wus_ms,
                EVT_METAL_WUS_WAIT,
                200,
                M2V_FLAG_COMPOSITOR,
                1 | ((swap & 0xFFFF) << 16),
                int(wus_ms * 1000),
                ms_to_tb(wus_ms),
            )
        emit(
            t + 1.5,
            EVT_M2V_ENCODE_DONE,
            200,
            M2V_FLAG_SPLIT_V2 | M2V_FLAG_COMPOSITOR | M2V_FLAG_ASYNC_ENC | M2V_FLAG_TRUE_THREAD_CPU,
            swap,
            0,
            400 | (200 << 32),
        )
        emit(
            t + 1.5,
            EVT_METAL_CPU_DETAIL,
            200,
            M2V_FLAG_SPLIT_V2 | M2V_FLAG_COMPOSITOR | M2V_FLAG_ASYNC_ENC | M2V_FLAG_TRUE_THREAD_CPU,
            swap,
            1800,
            150 | (700 << 32),
        )
        emit(
            t + 1.5,
            EVT_METAL_CPU_DETAIL,
            200,
            M2V_FLAG_SPLIT_V2 | M2V_FLAG_COMPOSITOR | M2V_FLAG_ASYNC_ENC | M2V_FLAG_TRUE_THREAD_CPU | M2V_FLAG_WALL_DETAIL,
            swap,
            320,
            460 | (120 << 32),
        )
        if i == 5:
            # Non-compositor app CB (PID 350) with long CB lifetime — must NOT pollute compositor frame!
            emit(
                t + 1.6,
                EVT_M2V_ENCODE_DONE,
                350,
                M2V_FLAG_SPLIT_V2 | M2V_FLAG_TRUE_THREAD_CPU,
                9001,
                0,
                300 | (150 << 32),
            )
            emit(
                t + 1.6,
                EVT_METAL_CPU_DETAIL,
                350,
                M2V_FLAG_SPLIT_V2 | M2V_FLAG_TRUE_THREAD_CPU,
                9001,
                45000,
                200 | (500 << 32),
            )
            emit(
                t + 1.65,
                EVT_METAL_CB_FENCE_BIND,
                350,
                0,
                9001,
                99999,
                1 | (0 << 32) | (1 << 48),
            )
        t_rb = t_frame_end - latch_wait_ms - gpu_ms - qwait_ms
        emit(t_rb - 0.1, EVT_KMD_SUBMIT_ENTER, 200, 0x100 | (i & 7), (1 | (1 << 16)), 4, (2 << 32) | 2)
        emit(t_rb - 0.05, EVT_KMD_LOCK_ACQUIRED, 200, 0x100 | (i & 7), 1, ms_to_tb(0.05), ms_to_tb(0.05))
        emit(t_rb, EVT_KMD_RB_WRITE, 200, 0x100 | (i & 7), fence, (1 | (8 << 16)), (256 << 32) | 199)
        emit(t_rb + 0.02, EVT_METAL_CB_FENCE_BIND, 200, 0, swap, fence, 1 | (0 << 32) | (1 << 48))
        if i == 0:
            emit(
                t_rb + 0.03,
                EVT_SHADER_META,
                200,
                SHADER_META_FLAG_GMEM | SHADER_META_FLAG_BLEND_EN | SHADER_META_FLAG_STORE_OP_STORE | SHADER_META_FLAG_UBWC_COLOR,
                0x3A7 | (128 << 12) | (4 << 24),
                12 | (8 << 8) | (16 << 16) | (44 << 24),
                10 | (6 << 12) | (0 << 24) | (2 << 40) | (0xBEEF << 48),
            )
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
        emit(
            t_frame_end + 10.0,
            EVT_RENDER_PASS_GPU_SPAN,
            200,
            RP_FLAG_GMEM | RP_FLAG_STORE | FLAG_GPU_CLK,
            (3504 << 16) | 2190,
            fence,
            (ms_to_gpu(gpu_ms) & 0xFFFFFF) | (44 << 24) | (18 << 32) | (120 << 44) | (0x3A7 << 52),
        )
        if i in (0, 15, 30):
            emit(
                t_frame_end,
                EVT_THERMAL_SAMPLE,
                0,
                0,
                (620 << 16) | 580,
                (660 << 16) | (0 << 8) | 8,
                (345 << 16) | 2,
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
        emit(
            t_frame_end + 10.0,
            EVT_RENDER_PASS_GPU_SPAN,
            200,
            (rp_flags & 0x0F00) | FLAG_GPU_CLK,
            (3504 << 16) | 2190,
            fence,
            (ms_to_gpu(gpu_ms) & 0xFFFFFF) | (97 << 24) | (40 << 32) | (160 << 44) | (0x7B2 << 52),
        )
        if i == 0:
            emit(
                t_rb + 0.03,
                EVT_SHADER_META,
                200,
                SHADER_META_FLAG_GMEM | SHADER_META_FLAG_HAS_DEPTH | SHADER_META_FLAG_BLEND_EN | SHADER_META_FLAG_LOAD_OP_LOAD | SHADER_META_FLAG_STORE_OP_STORE,
                0x7B2 | (420 << 12) | (16 << 24),
                24 | (16 << 8) | (8 << 16) | (97 << 24),
                48 | (32 << 12) | (64 << 24) | (4 << 40) | (0xCAFE << 48),
            )
        if i in (5, 15):
            emit(
                t_frame_end,
                EVT_THERMAL_SAMPLE,
                0,
                0,
                (760 << 16) | 710,
                (800 << 16) | (1 << 8) | 10,
                (365 << 16) | 1,
            )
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
    summary_default, _, default_perfetto = analyze_trace(hdr, events)
    assert default_perfetto == [], f"expected empty perfetto events by default, got {len(default_perfetto)}"
    summary, frames, perfetto_events = analyze_trace(hdr, events, build_perfetto=True)
    assert summary_default["overall"]["frame_count"] == summary["overall"]["frame_count"]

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
        "metal_encode_cpu_ms",
        "metal_caller_cpu_ms",
        "encode_thread_wall_ms",
        "caller_wall_ms",
        "caller_preempt_or_wait_ms",
        "metal_queue_wait_ms",
        "metal_commit_wall_ms",
        "metal_cb_lifetime_ms",
        "fence_irq_delay_ms",
    ):
        st = summary["overall"]["stage_latencies_ms"][key]
        assert set(st.keys()) == {"count", "mean", "p50", "p95", "p99", "max"}
    # Verify Metal split v2, TRUE_THREAD_CPU, async stage critical-path, and causal correlation
    assert summary["header"]["m2v_timing_mode"] == "split_v2"
    assert summary["header"]["cpu_time_source"] == "THREAD_EXTENDED_INFO"
    mc_ov = summary["metal_correlation"]
    assert mc_ov["binding_source"] == "turnip_queue_submit_exact"
    assert mc_ov["cb_fence_causal_checked"] == 40
    assert mc_ov["cb_fence_causal_ok_pct"] == 100.0
    assert mc_ov["cb_fence_rb_before_create_1ms_count"] == 0
    assert mc_ov["causal_fence_misbind"] is False
    # Async CB (enc=0.4ms, caller=0.2ms) stage latency MUST be max(0.4, 0.2)=0.4ms, NOT 0.6ms!
    assert abs(summary["overall"]["stage_latencies_ms"]["m2v_encode_ms"]["p50"] - 0.4) < 1e-4
    assert abs(summary["overall"]["stage_latencies_ms"]["caller_preempt_or_wait_ms"]["p50"] - 0.12) < 1e-4
    mcb_ov = summary["overall"]["metal_cb_stats"]
    assert mcb_ov["cpu_time_source"] == "THREAD_EXTENDED_INFO"
    assert mcb_ov["compositor"]["cb_count"] == 40
    assert mcb_ov["non_compositor"]["cb_count"] == 1
    assert mcb_ov["non_compositor"]["pids"] == [350]
    assert summary["overall"]["stage_latencies_ms"]["metal_cb_lifetime_ms"]["max"] < 5.0
    # Verify Top-20 GPU render passes, shader_meta join & thermal telemetry
    assert len(summary["top_gpu_render_passes"]) >= 3
    assert len(summary["render_pass_gpu_profile"]["top_passes"]) == len(summary["top_gpu_render_passes"])
    top_rp0 = summary["render_pass_gpu_profile"]["top_passes"][0]
    assert top_rp0["color_fmt_name"] in ("BGRA8_UNORM", "RGBA16F")
    assert top_rp0["pipeline_sig_hex"].startswith("sig=0x")
    assert top_rp0["shader_meta"] is not None
    assert top_rp0["shader_meta"]["fs_instrs"] in (128, 420)
    thm_ov = summary["thermal_telemetry"]
    assert thm_ov["samples"] == 5
    assert thm_ov["cap_samples"] == 2
    assert thm_ov["peak_c_max"] == 80.0
    assert thm_ov["opp_min"] == 8 and thm_ov["opp_max"] == 10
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
    assert "## Top-20 Heaviest GPU Render Passes (19.2 MHz HW Timestamps)" in md_preview
    assert "## Thermal Telemetry" in md_preview
    assert "3504x2190" in md_preview
    assert "BGRA8_UNORM" in md_preview
    assert "RGBA16F" in md_preview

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
    ap.add_argument(
        "--allow-diagnostic-frame-source",
        action="store_true",
        default=False,
        help="Allow non-canonical diagnostic frame sources (DPU_FLIP_SUBMIT / FENCE_IRQ) to pass validity; formal acceptance requires DPU_LATCH",
    )
    ap.add_argument(
        "--manifest",
        type=Path,
        default=None,
        help="Optional benchmark manifest JSON path (used for foreground Settings verification and run metadata)",
    )
    ap.add_argument(
        "--evidence-root",
        type=Path,
        default=None,
        help="Optional root directory used to resolve relative foreground_settings evidence JSON paths",
    )
    ap.add_argument(
        "--require-settings-foreground",
        action="store_true",
        default=False,
        help="Require verified foreground Settings app evidence in --manifest for VERTICAL_SCROLL and 5-scene validity",
    )
    ap.add_argument("--allow-truncated", action="store_true", help="Parse complete events even if file is truncated")
    ap.add_argument("--print-json", action="store_true", help="Print JSON summary to stdout")
    ap.add_argument("--self-test", action="store_true", help="Run built-in synthetic trace verification suite")
    args = ap.parse_args(argv)

    if args.self_test:
        return run_self_test()
    if args.input is None:
        ap.error("input .prf1 trace path is required unless --self-test is passed")

    manifest_data: dict[str, Any] | None = None
    manifest_dir: Path | None = None
    if args.manifest is not None:
        manifest_dir = args.manifest.resolve().parent
        manifest_data = json.loads(args.manifest.read_text(encoding="utf-8"))

    raw = args.input.read_bytes()
    hdr, events = parse_prf1_bytes(raw, allow_truncated=args.allow_truncated)
    summary, frames, perfetto_events = analyze_trace(
        hdr,
        events,
        idle_gap_ms=args.idle_gap_ms,
        touch_idle_gap_ms=args.touch_idle_gap_ms,
        min_frames=args.min_frames,
        allow_diagnostic_frame_source=args.allow_diagnostic_frame_source,
        manifest=manifest_data,
        manifest_dir=manifest_dir,
        evidence_root=args.evidence_root,
        require_settings_foreground=args.require_settings_foreground,
        build_perfetto=(args.perfetto_out is not None),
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
