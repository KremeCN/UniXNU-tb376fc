#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Host-side TDBG v1 USB Performance Trace & Benchmark Client for TB376FC.

Communicates with Tb376fcUsbDebugLog over SM8735 DWC3.1 Interface 1 Bulk
endpoints EP 0x02 (OUT) / EP 0x82 (IN) using the 28-byte CRC-32 TDBG v1 wire
protocol:
  - 0x81 CMD_PING      : connectivity check ("PONG" + echo)
  - 0x82 CMD_STATUS    : 40-byte debuglog ring/session telemetry
  - 0x86 CMD_SWIPE     : trigger deterministic benchmark profiles (1..15)
  - 0x8A CMD_PWRKEY    : trigger synthetic 120 ms power-key pulse ("KEY1" -> "OKKY")
  - 0x8E CMD_PERF_CTRL : "PRF0" header, "PRFE" enable, "PRFD" disable, "PRFR" reset
  - 0x8F CMD_PERF_PULL : "PRFP" [+ le32(startOffset)] -> "OKPP" + le32(totalBytes)
                         followed by PKT_PERF_DATA (0x0B) chunks

Run `--self-test` for strictly offline verification using the built-in
MockTdbgTransport (touches ZERO USB devices).
"""

from __future__ import annotations

import argparse
import ctypes
import dataclasses
import errno
import fcntl
import importlib.util
import json
import os
import re
import struct
import sys
import tempfile
import time
import zlib
from pathlib import Path
from typing import Any, Callable, Optional, Sequence

sys.dont_write_bytecode = True

# =============================================================================
# TDBG v1 Wire Protocol Constants (drivers/connectivity/usb/Tb376fcUsbDebugLog.h)
# =============================================================================
USB_VID_APPLE = 0x05AC
USB_PID_TB376FC = 0x12A8
USB_DBG_INTERFACE = 1
USB_EP_DBG_OUT = 0x02
USB_EP_DBG_IN = 0x82

TDBG_MAGIC = 0x47424454  # "TDBG" little-endian
TDBG_MAGIC_BYTES = b"TDBG"
TDBG_VERSION = 1
TDBG_HEADER_BYTES = 28
TDBG_HEADER_FMT = "<IBBBBIQHHI"  # 28 B: magic, ver, type, level, flags, seq, ts, len, rsv, crc32
TDBG_HEADER_NOCRC_FMT = "<IBBBBIQHH"  # first 24 B covered by CRC-32
TDBG_ABS_MAX_PAYLOAD = 4068

# Device -> Host packet types (0x01..0x7F)
PKT_LOG_DATA = 0x01
PKT_HEARTBEAT = 0x02
PKT_CMD_REPLY = 0x03
PKT_PANIC_FLUSH = 0x04
PKT_DROP_NOTICE = 0x05
PKT_PERF_DATA = 0x0B

# Host -> Device command opcodes (0x80..0xFF)
CMD_PING = 0x81
CMD_STATUS = 0x82
CMD_FLUSH = 0x83
CMD_SET_LEVEL = 0x84
CMD_SWIPE = 0x86
CMD_PWRKEY = 0x8A
CMD_PERF_CTRL = 0x8E
CMD_PERF_PULL = 0x8F

# Severity levels
LVL_INFO = 6

# Frame header flags
FLAG_TRUNCATED = 1 << 0
FLAG_PANIC = 1 << 1
FLAG_DROPPED_BEFORE = 1 << 2
FLAG_REPLY_ERROR = 1 << 3
FLAG_CHUNK_LAST = 0x80

# PerfTrace binary format ("PRF1") & USB control/pull opcodes
PERF_MAGIC = 0x50524631  # "PRF1" little-endian
PERF_VERSION = 1
PERF_HEADER_BYTES = 64
PERF_EVENT_BYTES = 32
PERF_HEADER_FMT = "<8I3Q2I"  # 64 B packed LE
PERF_EVENT_FMT = "<QIHHIIQ"  # 32 B packed LE
PERF_PULL_MAX_DATA = 3520
PERF_DEFAULT_TIMEBASE_HZ = 24_000_000
PERF_DEFAULT_GPU_CLK_HZ = 19_200_000
PERF_DEFAULT_RING_CAP = 262144

PERF_CTRL_HEADER = b"PRF0"
PERF_CTRL_ENABLE = b"PRFE"
PERF_CTRL_DISABLE = b"PRFD"
PERF_CTRL_RESET = b"PRFR"
PERF_PULL_MAGIC = b"PRFP"
PWRKEY_MAGIC = b"KEY1"

# Metal / M2V sub-flags packed into cpuFlags[15:8]
M2V_FLAG_SPLIT_V2 = 0x0100
M2V_FLAG_COMPOSITOR = 0x0200
M2V_FLAG_ASYNC_ENC = 0x0400

# PerfTrace event types relevant to benchmark harness & readiness/userspace gates
EVT_TOUCH_REPORT = 1
EVT_HID_DISPATCH = 2
EVT_METAL_COMMIT = 3
EVT_METAL_WUS_WAIT = 4
EVT_M2V_ENCODE_DONE = 5
EVT_KMD_RB_WRITE = 8
EVT_FENCE_IRQ = 10
EVT_DPU_FLIP_SUBMIT = 12
EVT_DPU_LATCH = 13
EVT_CPU_FREQ_CHANGE = 14
EVT_RENDER_PASS_STATS = 15
EVT_SCENARIO_MARKER = 16
EVT_METAL_CPU_DETAIL = 17
EVT_RENDER_PASS_GPU_SPAN = 18
EVT_THERMAL_SAMPLE = 19
MARKER_START = 1
MARKER_END = 2

USERSPACE_EVENT_NAMES: dict[int, str] = {
    EVT_HID_DISPATCH: "HID_DISPATCH",
    EVT_METAL_COMMIT: "METAL_COMMIT",
    EVT_METAL_WUS_WAIT: "METAL_WUS_WAIT",
    EVT_M2V_ENCODE_DONE: "M2V_ENCODE_DONE",
    EVT_RENDER_PASS_STATS: "RENDER_PASS_STATS",
}
DEFAULT_REQUIRED_USERSPACE_EVENTS: tuple[str, ...] = (
    "HID_DISPATCH",
    "METAL_COMMIT",
    "M2V_ENCODE_DONE",
    "RENDER_PASS_STATS",
)

# Canonical benchmark profile & scenario maps (matches Tb376fcBenchGestures.h)
BENCH_PROFILES: dict[str, int] = {
    "full": 5,
    "full_suite": 5,
    "pure": 6,
    "pure_suite": 6,
    "home_swipe": 10,
    "control_center": 11,
    "today_view": 12,
    "multitask_switch": 13,
    "vertical_scroll": 14,
    "pinch_pan": 15,
}

BENCH_PROFILE_DURATION_S: dict[int, float] = {
    5: 68.0,
    6: 64.0,
    10: 17.0,
    11: 12.0,
    12: 12.0,
    13: 12.5,
    14: 17.5,
    15: 14.0,
}

SCENARIO_NAMES: dict[int, str] = {
    1: "HOME_SWIPE",
    2: "CONTROL_CENTER",
    3: "TODAY_VIEW",
    4: "MULTITASK_SWITCH",
    5: "VERTICAL_SCROLL",
    6: "PINCH_PAN",
}


class TdbgProtocolError(RuntimeError):
    """Raised on wire-protocol framing, CRC, or device reply errors."""


@dataclasses.dataclass(frozen=True)
class TdbgFrame:
    pkt_type: int
    payload: bytes
    seq: int = 0
    timestamp: int = 0
    level: int = LVL_INFO
    flags: int = 0
    version: int = TDBG_VERSION


@dataclasses.dataclass(frozen=True)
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

    @classmethod
    def from_bytes(cls, raw: bytes) -> "PerfHeader":
        if len(raw) < PERF_HEADER_BYTES:
            raise TdbgProtocolError(
                f"PerfHeader truncated: expected {PERF_HEADER_BYTES} B, got {len(raw)} B"
            )
        vals = struct.unpack_from(PERF_HEADER_FMT, raw, 0)
        hdr = cls(*vals)
        if hdr.magic != PERF_MAGIC:
            raise TdbgProtocolError(f"Bad PerfHeader magic: 0x{hdr.magic:08x}")
        if hdr.version != PERF_VERSION:
            raise TdbgProtocolError(f"Unsupported PerfHeader version: {hdr.version}")
        if hdr.header_bytes != PERF_HEADER_BYTES or hdr.event_bytes != PERF_EVENT_BYTES:
            raise TdbgProtocolError(
                f"Unexpected PerfHeader geometry: hdr={hdr.header_bytes} evt={hdr.event_bytes}"
            )
        return hdr

    def to_bytes(self) -> bytes:
        return struct.pack(
            PERF_HEADER_FMT,
            self.magic,
            self.version,
            self.header_bytes,
            self.event_bytes,
            self.timebase_hz,
            self.gpu_clk_hz,
            self.ring_cap,
            self.count,
            self.total_written,
            self.dropped,
            self.start_seq,
            self.flags,
            self.reserved,
        )

    def expected_blob_bytes(self) -> int:
        return self.header_bytes + self.count * self.event_bytes

    def to_dict(self) -> dict[str, int]:
        return dataclasses.asdict(self)


@dataclasses.dataclass(frozen=True)
class PerfEvent:
    ts_ticks: int
    pid: int
    event_type: int
    cpu_flags: int
    arg0: int
    arg1: int
    aux: int

    @classmethod
    def from_bytes(cls, raw: bytes, offset: int = 0) -> "PerfEvent":
        if len(raw) - offset < PERF_EVENT_BYTES:
            raise TdbgProtocolError("PerfEvent truncated")
        return cls(*struct.unpack_from(PERF_EVENT_FMT, raw, offset))

    def to_bytes(self) -> bytes:
        return struct.pack(
            PERF_EVENT_FMT,
            self.ts_ticks,
            self.pid,
            self.event_type,
            self.cpu_flags,
            self.arg0,
            self.arg1,
            self.aux,
        )


@dataclasses.dataclass(frozen=True)
class DebugStatus:
    total_written: int
    dropped_bytes: int
    tx_frames_sent: int
    rx_cmds_processed: int
    smmu_fault_count: int
    min_log_level: int
    panic_flag: int
    ring_used: int

    @classmethod
    def from_bytes(cls, raw: bytes) -> "DebugStatus":
        if len(raw) < 40:
            raise TdbgProtocolError(f"CMD_STATUS reply too short: {len(raw)} B")
        tw, db, tx, rx, sf, lvl, pf, used = struct.unpack_from("<4QIBBH", raw, 0)
        return cls(tw, db, tx, rx, sf, lvl, pf, used)

    def to_dict(self) -> dict[str, int]:
        return dataclasses.asdict(self)


# =============================================================================
# TDBG Frame Codec
# =============================================================================
def compute_tdbg_crc32(hdr24: bytes, payload: bytes) -> int:
    crc = zlib.crc32(hdr24, 0)
    if payload:
        crc = zlib.crc32(payload, crc)
    return crc & 0xFFFFFFFF


def encode_tdbg_frame(
    pkt_type: int,
    payload: bytes = b"",
    *,
    seq: int = 1,
    timestamp: int = 0,
    level: int = LVL_INFO,
    flags: int = 0,
    version: int = TDBG_VERSION,
) -> bytes:
    if len(payload) > TDBG_ABS_MAX_PAYLOAD:
        raise TdbgProtocolError(
            f"TDBG payload {len(payload)} exceeds max {TDBG_ABS_MAX_PAYLOAD}"
        )
    hdr24 = struct.pack(
        TDBG_HEADER_NOCRC_FMT,
        TDBG_MAGIC,
        version & 0xFF,
        pkt_type & 0xFF,
        level & 0xFF,
        flags & 0xFF,
        seq & 0xFFFFFFFF,
        timestamp & 0xFFFFFFFFFFFFFFFF,
        len(payload),
        0,
    )
    crc = compute_tdbg_crc32(hdr24, payload)
    return hdr24 + struct.pack("<I", crc) + payload


def decode_tdbg_frame(buf: bytes, offset: int = 0) -> tuple[TdbgFrame, int]:
    if len(buf) - offset < TDBG_HEADER_BYTES:
        raise TdbgProtocolError(
            f"Incomplete TDBG header: {len(buf) - offset} < {TDBG_HEADER_BYTES}"
        )
    magic, version, pkt_type, level, flags, seq, ts, pay_len, reserved, crc = (
        struct.unpack_from(TDBG_HEADER_FMT, buf, offset)
    )
    if magic != TDBG_MAGIC:
        raise TdbgProtocolError(f"Bad TDBG magic: 0x{magic:08x}")
    if version != TDBG_VERSION:
        raise TdbgProtocolError(f"Unsupported TDBG version: {version}")
    if reserved != 0:
        raise TdbgProtocolError(f"Non-zero TDBG reserved field: 0x{reserved:04x}")
    if pay_len > TDBG_ABS_MAX_PAYLOAD:
        raise TdbgProtocolError(f"TDBG payloadLen {pay_len} exceeds max {TDBG_ABS_MAX_PAYLOAD}")
    total_len = TDBG_HEADER_BYTES + pay_len
    if len(buf) - offset < total_len:
        raise TdbgProtocolError(
            f"Truncated TDBG payload: need {total_len} B, have {len(buf) - offset} B"
        )
    hdr24 = buf[offset : offset + 24]
    payload = buf[offset + TDBG_HEADER_BYTES : offset + total_len]
    calc_crc = compute_tdbg_crc32(hdr24, payload)
    if calc_crc != crc:
        raise TdbgProtocolError(
            f"TDBG CRC-32 mismatch: wire=0x{crc:08x} calc=0x{calc_crc:08x}"
        )
    return (
        TdbgFrame(
            pkt_type=pkt_type,
            payload=payload,
            seq=seq,
            timestamp=ts,
            level=level,
            flags=flags,
            version=version,
        ),
        offset + total_len,
    )


def decode_tdbg_stream(raw: bytes) -> list[TdbgFrame]:
    """Decode one or more concatenated TDBG frames from a single USB read."""
    frames: list[TdbgFrame] = []
    pos = 0
    while pos < len(raw):
        # Resync to next "TDBG" magic if stray padding precedes a frame.
        if raw[pos : pos + 4] != TDBG_MAGIC_BYTES:
            nxt = raw.find(TDBG_MAGIC_BYTES, pos)
            if nxt < 0:
                raise TdbgProtocolError(f"No TDBG magic found in {len(raw) - pos} trailing bytes")
            pos = nxt
        frame, pos = decode_tdbg_frame(raw, pos)
        frames.append(frame)
    return frames


def resolve_profile(spec: str | int) -> int:
    if isinstance(spec, int):
        prof = spec
    else:
        key = spec.strip().lower().replace("-", "_")
        if key in BENCH_PROFILES:
            prof = BENCH_PROFILES[key]
        else:
            try:
                prof = int(key, 0)
            except ValueError as exc:
                valid = ", ".join(sorted(BENCH_PROFILES.keys()))
                raise ValueError(f"Unknown swipe profile '{spec}' (valid: 1..15 or {valid})") from exc
    if prof < 1 or prof > 15:
        raise ValueError(f"CMD_SWIPE profile {prof} out of valid range 1..15")
    return prof


# =============================================================================
# Offline PRF1 Inspection, Userspace Gate & Thermal Log Parsers
# =============================================================================
_THM_LINE_RE = re.compile(
    r"\[tb376fc-gpu-thm\].*?cpu=([0-9]+(?:\.[0-9]+)?)C\s+"
    r"gpu=([0-9]+(?:\.[0-9]+)?)C\s+pk=([0-9]+(?:\.[0-9]+)?)C"
    r"(?:\s+cap=(\d+))?"
)
_TSENS_LINE_RE = re.compile(
    r"\[tb376fc-tsens-ro\].*?cpu=([0-9]+(?:\.[0-9]+)?)C\s+"
    r"gpu=([0-9]+(?:\.[0-9]+)?)C\s+max=([0-9]+(?:\.[0-9]+)?)C"
)
_GPU_TSENS_RE = re.compile(r"\[tb376fc-gpu\].*?tsens=([0-9]+(?:\.[0-9]+)?)C")


def parse_thermal_telemetry(log_text: str) -> dict[str, Any]:
    """Parse kernel thermal telemetry lines streamed over TDBG PKT_LOG_DATA."""
    cpu_vals: list[float] = []
    gpu_vals: list[float] = []
    peak_vals: list[float] = []
    cap_events = 0

    for line in log_text.splitlines():
        m = _THM_LINE_RE.search(line)
        if m:
            cpu_vals.append(float(m.group(1)))
            gpu_vals.append(float(m.group(2)))
            peak_vals.append(float(m.group(3)))
            if m.group(4) is not None and int(m.group(4)) > 0:
                cap_events += 1
            continue
        m = _TSENS_LINE_RE.search(line)
        if m:
            cpu_vals.append(float(m.group(1)))
            gpu_vals.append(float(m.group(2)))
            peak_vals.append(float(m.group(3)))
            continue
        m = _GPU_TSENS_RE.search(line)
        if m:
            peak_vals.append(float(m.group(1)))

    def _agg(vals: list[float]) -> tuple[Optional[float], Optional[float], Optional[float]]:
        if not vals:
            return None, None, None
        return round(min(vals), 2), round(max(vals), 2), round(sum(vals) / len(vals), 2)

    cpu_min, cpu_max, cpu_avg = _agg(cpu_vals)
    gpu_min, gpu_max, gpu_avg = _agg(gpu_vals)
    _, pk_max, _ = _agg(peak_vals)
    return {
        "samples": max(len(cpu_vals), len(gpu_vals), len(peak_vals)),
        "cpu_c_min": cpu_min,
        "cpu_c_max": cpu_max,
        "cpu_c_avg": cpu_avg,
        "gpu_c_min": gpu_min,
        "gpu_c_max": gpu_max,
        "gpu_c_avg": gpu_avg,
        "peak_c_max": pk_max,
        "cap_events": cap_events,
    }


def _load_analyzer_module() -> Any:
    mod_name = "_tb376fc_analyze_perf_trace"
    existing = sys.modules.get(mod_name)
    if existing is not None:
        return existing
    analyzer_path = Path(__file__).resolve().parent / "analyze_perf_trace.py"
    spec = importlib.util.spec_from_file_location(mod_name, str(analyzer_path))
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Failed to load sibling analyzer: {analyzer_path}")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[mod_name] = mod
    spec.loader.exec_module(mod)
    return mod


def parse_required_userspace_spec(spec: Optional[str]) -> tuple[str, ...]:
    if not spec:
        return DEFAULT_REQUIRED_USERSPACE_EVENTS
    valid_names = set(USERSPACE_EVENT_NAMES.values())
    names: list[str] = []
    for tok in spec.split(","):
        nm = tok.strip().upper()
        if not nm:
            continue
        if nm not in valid_names:
            raise ValueError(
                f"Unknown userspace PRF1 event '{nm}' (valid: {', '.join(sorted(valid_names))})"
            )
        if nm not in names:
            names.append(nm)
    return tuple(names) if names else DEFAULT_REQUIRED_USERSPACE_EVENTS


def inspect_prf1_blob(blob: bytes) -> dict[str, Any]:
    """Quickly parse PRF1 header + events for readiness & userspace event gates."""
    hdr = PerfHeader.from_bytes(blob)
    user_counts: dict[str, int] = {name: 0 for name in USERSPACE_EVENT_NAMES.values()}
    dpu_latches = 0
    dpu_flips = 0
    fence_irqs = 0
    latch_ticks: list[int] = []
    ticks_to_ms = 1000.0 / float(hdr.timebase_hz) if hdr.timebase_hz > 0 else 0.0

    for idx in range(hdr.count):
        ev = PerfEvent.from_bytes(blob, PERF_HEADER_BYTES + idx * PERF_EVENT_BYTES)
        uname = USERSPACE_EVENT_NAMES.get(ev.event_type)
        if uname is not None:
            user_counts[uname] += 1
        if ev.event_type == EVT_DPU_LATCH:
            dpu_latches += 1
            latch_ticks.append(ev.ts_ticks)
        elif ev.event_type == EVT_DPU_FLIP_SUBMIT:
            dpu_flips += 1
        elif ev.event_type == EVT_FENCE_IRQ:
            fence_irqs += 1

    max_latch_gap_ms = 0.0
    if len(latch_ticks) >= 2 and ticks_to_ms > 0.0:
        latch_ticks.sort()
        for prev_t, cur_t in zip(latch_ticks, latch_ticks[1:]):
            gap_ms = (cur_t - prev_t) * ticks_to_ms
            if gap_ms > max_latch_gap_ms:
                max_latch_gap_ms = gap_ms

    return {
        "header": hdr.to_dict(),
        "dpu_latches": dpu_latches,
        "dpu_flips": dpu_flips,
        "fence_irqs": fence_irqs,
        "max_latch_gap_ms": round(max_latch_gap_ms, 3),
        "user_event_counts": user_counts,
    }


def check_userspace_events(
    user_event_counts: dict[str, int],
    *,
    required_events: Optional[Sequence[str]] = None,
) -> dict[str, Any]:
    req = tuple(required_events) if required_events else DEFAULT_REQUIRED_USERSPACE_EVENTS
    missing = [name for name in req if int(user_event_counts.get(name, 0)) <= 0]
    return {
        "ok": len(missing) == 0,
        "required": list(req),
        "missing": missing,
        "counts": {name: int(user_event_counts.get(name, 0)) for name in USERSPACE_EVENT_NAMES.values()},
    }


def render_soak_markdown(manifest: dict[str, Any]) -> str:
    """Render a concise Markdown table summarizing per-run soak validity, OPP, and thermals."""
    lines: list[str] = [
        "# TB376FC Sustained Performance Soak Report",
        "",
        f"- **Profile**: `{manifest['profile']}` | **Target duration**: {manifest['soak_minutes']:.1f} min | "
        f"**Elapsed**: {manifest['total_elapsed_s']:.1f} s",
        f"- **Runs**: {manifest['valid_runs']}/{manifest['runs_completed']} valid "
        f"(all_valid={manifest['all_valid']}, active_freezes={manifest['total_active_freezes']}, "
        f"any_panic={manifest['any_panic']}, smmu_faults={manifest['total_smmu_faults']})",
    ]
    if manifest.get("readiness"):
        rdy = manifest["readiness"]
        lines.append(
            f"- **Pre-run readiness gate**: ready={rdy['ready']} in {rdy['elapsed_s']:.2f}s "
            f"(polls={rdy['polls']}, latches={rdy['total_dpu_latches']}, flips={rdy['total_dpu_flips']})"
        )
    lines.extend(
        [
            "",
            "| Run | Offset (s) | Status | Frames | FPS Avg | P99 (ms) | Freezes | GPU OPP (avg/range) | CPU/GPU/Peak (°C) | Caps | SMMU Faults |",
            "| ---: | ---: | --- | ---: | ---: | ---: | ---: | --- | --- | ---: | ---: |",
        ]
    )
    for run in manifest.get("runs", []):
        val = run["validity"]
        perf = run["performance"]
        gopp = run["opp"]["gpu_opp"]
        thm = run["thermal"]
        dev = run["device_status"]
        opp_s = (
            f"{gopp['weighted_avg_opp']:.2f} [{gopp['min_opp']}..{gopp['max_opp']}]"
            if int(gopp.get("total", 0)) > 0
            else "N/A"
        )
        if int(thm.get("samples", 0)) > 0:
            c_s = f"{thm['cpu_c_max']:.1f}" if thm["cpu_c_max"] is not None else "N/A"
            g_s = f"{thm['gpu_c_max']:.1f}" if thm["gpu_c_max"] is not None else "N/A"
            p_s = f"{thm['peak_c_max']:.1f}" if thm["peak_c_max"] is not None else "N/A"
            thm_s = f"{c_s} / {g_s} / {p_s}"
        else:
            thm_s = "N/A"
        fps_s = f"{perf['fps_avg']:.2f}" if val["frame_count"] > 0 else "N/A"
        p99_s = f"{perf['p99_ms']:.2f}" if val["frame_count"] > 0 else "N/A"
        lines.append(
            f"| {run['run_index']} | {run['started_offset_s']:.1f} | **{val['status']}** | "
            f"{val['frame_count']} | {fps_s} | {p99_s} | {val['active_freeze_count']} | "
            f"{opp_s} | {thm_s} | {thm['cap_events']} | {dev['smmu_fault_count']} |"
        )
    lines.append("")
    return "\n".join(lines)


# =============================================================================
# Pluggable USB Transport Abstraction
# =============================================================================
class UsbTransport:
    def write_ep(self, data: bytes, timeout_ms: int = 2000) -> int:
        raise NotImplementedError

    def read_ep(self, max_bytes: int = 4096, timeout_ms: int = 2000) -> bytes:
        raise NotImplementedError

    def close(self) -> None:
        pass

    def __enter__(self) -> "UsbTransport":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()


class PyUsbTransport(UsbTransport):
    """Live USB Bulk EP 0x02/0x82 transport backed by pyusb (lazy-imported)."""

    def __init__(
        self,
        vid: int = USB_VID_APPLE,
        pid: int = USB_PID_TB376FC,
        interface: int = USB_DBG_INTERFACE,
        ep_out: int = USB_EP_DBG_OUT,
        ep_in: int = USB_EP_DBG_IN,
    ) -> None:
        import usb.core  # type: ignore
        import usb.util  # type: ignore

        self._usb_core = usb.core
        self._usb_util = usb.util
        self._interface = interface
        self._ep_out = ep_out
        self._ep_in = ep_in

        dev = usb.core.find(idVendor=vid, idProduct=pid)
        if dev is None:
            raise TdbgProtocolError(f"USB device {vid:04x}:{pid:04x} not found")
        self._dev = dev
        try:
            if dev.is_kernel_driver_active(interface):
                dev.detach_kernel_driver(interface)
        except (NotImplementedError, usb.core.USBError):
            pass
        usb.util.claim_interface(dev, interface)

    def write_ep(self, data: bytes, timeout_ms: int = 2000) -> int:
        return int(self._dev.write(self._ep_out, data, timeout=timeout_ms))

    def read_ep(self, max_bytes: int = 4096, timeout_ms: int = 2000) -> bytes:
        try:
            return bytes(self._dev.read(self._ep_in, max_bytes, timeout=timeout_ms))
        except self._usb_core.USBTimeoutError:
            return b""

    def close(self) -> None:
        if getattr(self, "_dev", None) is not None:
            try:
                self._usb_util.release_interface(self._dev, self._interface)
            except Exception:
                pass
            try:
                self._usb_util.dispose_resources(self._dev)
            except Exception:
                pass
            self._dev = None


class _UsbdevfsBulkTransfer(ctypes.Structure):
    _fields_ = [
        ("ep", ctypes.c_uint32),
        ("len", ctypes.c_uint32),
        ("timeout", ctypes.c_uint32),
        ("data", ctypes.c_void_p),
    ]


class LinuxUsbfsTransport(UsbTransport):
    """Pure-stdlib Linux usbdevfs transport fallback when pyusb is absent."""

    _IOCTL_CLAIMINTERFACE = 0x8004550F
    _IOCTL_RELEASEINTERFACE = 0x80045510
    _IOCTL_BULK = 0xC0185502

    def __init__(
        self,
        vid: int = USB_VID_APPLE,
        pid: int = USB_PID_TB376FC,
        interface: int = USB_DBG_INTERFACE,
        ep_out: int = USB_EP_DBG_OUT,
        ep_in: int = USB_EP_DBG_IN,
        dev_path: Optional[str] = None,
    ) -> None:
        self._interface = interface
        self._ep_out = ep_out
        self._ep_in = ep_in
        path = dev_path or self._find_usbfs_device(vid, pid)
        if not path:
            raise TdbgProtocolError(f"USB device {vid:04x}:{pid:04x} not found in /sys/bus/usb")
        self._fd = os.open(path, os.O_RDWR)
        try:
            iface_buf = struct.pack("<I", interface)
            fcntl.ioctl(self._fd, self._IOCTL_CLAIMINTERFACE, iface_buf)
        except OSError:
            os.close(self._fd)
            self._fd = -1
            raise

    @staticmethod
    def _find_usbfs_device(vid: int, pid: int) -> Optional[str]:
        usb_root = Path("/sys/bus/usb/devices")
        if not usb_root.exists():
            return None
        want_v = f"{vid:04x}"
        want_p = f"{pid:04x}"
        for entry in sorted(usb_root.iterdir()):
            v_file = entry / "idVendor"
            p_file = entry / "idProduct"
            b_file = entry / "busnum"
            d_file = entry / "devnum"
            if not (v_file.exists() and p_file.exists() and b_file.exists() and d_file.exists()):
                continue
            try:
                if v_file.read_text().strip().lower() == want_v and p_file.read_text().strip().lower() == want_p:
                    bus = int(b_file.read_text().strip())
                    dev = int(d_file.read_text().strip())
                    return f"/dev/bus/usb/{bus:03d}/{dev:03d}"
            except OSError:
                continue
        return None

    def write_ep(self, data: bytes, timeout_ms: int = 2000) -> int:
        buf = ctypes.create_string_buffer(data, len(data))
        xfer = _UsbdevfsBulkTransfer(
            ep=self._ep_out,
            len=len(data),
            timeout=timeout_ms,
            data=ctypes.addressof(buf),
        )
        return int(fcntl.ioctl(self._fd, self._IOCTL_BULK, xfer))

    def read_ep(self, max_bytes: int = 4096, timeout_ms: int = 2000) -> bytes:
        buf = ctypes.create_string_buffer(max_bytes)
        xfer = _UsbdevfsBulkTransfer(
            ep=self._ep_in,
            len=max_bytes,
            timeout=timeout_ms,
            data=ctypes.addressof(buf),
        )
        try:
            n = int(fcntl.ioctl(self._fd, self._IOCTL_BULK, xfer))
            return buf.raw[:n]
        except OSError as exc:
            if exc.errno in (errno.ETIMEDOUT, errno.EAGAIN):
                return b""
            raise

    def close(self) -> None:
        if getattr(self, "_fd", -1) >= 0:
            try:
                fcntl.ioctl(self._fd, self._IOCTL_RELEASEINTERFACE, struct.pack("<I", self._interface))
            except OSError:
                pass
            os.close(self._fd)
            self._fd = -1


def open_live_transport(
    transport_kind: str = "auto",
    *,
    vid: int = USB_VID_APPLE,
    pid: int = USB_PID_TB376FC,
    dev_path: Optional[str] = None,
) -> UsbTransport:
    if transport_kind == "pyusb":
        return PyUsbTransport(vid=vid, pid=pid)
    if transport_kind == "usbfs":
        return LinuxUsbfsTransport(vid=vid, pid=pid, dev_path=dev_path)
    if transport_kind == "auto":
        try:
            return PyUsbTransport(vid=vid, pid=pid)
        except ImportError:
            return LinuxUsbfsTransport(vid=vid, pid=pid, dev_path=dev_path)
        except ValueError as exc:
            if type(exc).__name__ == "NoBackendError":
                return LinuxUsbfsTransport(vid=vid, pid=pid, dev_path=dev_path)
            raise
    raise ValueError(f"Unsupported transport kind: {transport_kind}")


# =============================================================================
# High-Level TDBG Perf Client
# =============================================================================
class UsbPerfClient:
    """Clean client for TDBG v1 perf-trace control, trace pull, swipe & pwrkey."""

    def __init__(
        self,
        transport: UsbTransport,
        *,
        log_callback: Optional[Callable[[bytes], None]] = None,
    ) -> None:
        self._tp = transport
        self._seq = 0
        self._log_cb = log_callback
        self._rx_queue: list[TdbgFrame] = []
        self._capture_log_chunks: Optional[list[bytes]] = None

    def _next_seq(self) -> int:
        self._seq = (self._seq + 1) & 0xFFFFFFFF
        return self._seq

    def _send_cmd(self, opcode: int, payload: bytes = b"", timeout_ms: int = 2000) -> None:
        frame = encode_tdbg_frame(opcode, payload, seq=self._next_seq())
        written = self._tp.write_ep(frame, timeout_ms=timeout_ms)
        if written != len(frame):
            raise TdbgProtocolError(f"Short Bulk OUT write: {written}/{len(frame)} B")

    def _read_next_frame(self, timeout_ms: int = 2000) -> Optional[TdbgFrame]:
        if self._rx_queue:
            return self._rx_queue.pop(0)
        raw = self._tp.read_ep(4096, timeout_ms=timeout_ms)
        if not raw:
            return None
        frames = decode_tdbg_stream(raw)
        if not frames:
            return None
        self._rx_queue.extend(frames[1:])
        return frames[0]

    def _handle_background_frame(self, frame: TdbgFrame) -> None:
        if frame.pkt_type in (PKT_LOG_DATA, PKT_PANIC_FLUSH):
            if self._capture_log_chunks is not None:
                self._capture_log_chunks.append(frame.payload)
            if self._log_cb is not None:
                self._log_cb(frame.payload)

    def _wait_and_drain_logs(
        self,
        duration_s: float,
        *,
        sleep_fn: Callable[[float], None] = time.sleep,
        monotonic_fn: Callable[[], float] = time.monotonic,
    ) -> None:
        """Wait for duration_s while draining background TDBG log frames cleanly."""
        bg_types = (PKT_LOG_DATA, PKT_PANIC_FLUSH, PKT_HEARTBEAT, PKT_DROP_NOTICE)

        def _quick_drain() -> None:
            for _ in range(64):
                frame = self._read_next_frame(timeout_ms=1)
                if frame is None:
                    break
                if frame.pkt_type in bg_types:
                    self._handle_background_frame(frame)
                else:
                    self._rx_queue.insert(0, frame)
                    break

        if duration_s <= 0.0:
            _quick_drain()
            return
        if sleep_fn is not time.sleep or monotonic_fn is not time.monotonic:
            sleep_fn(duration_s)
            _quick_drain()
            return
        deadline = monotonic_fn() + duration_s
        while True:
            rem_s = deadline - monotonic_fn()
            if rem_s <= 0.0:
                break
            rem_ms = max(10, min(250, int(rem_s * 1000.0)))
            frame = self._read_next_frame(timeout_ms=rem_ms)
            if frame is None:
                continue
            if frame.pkt_type in bg_types:
                self._handle_background_frame(frame)
            else:
                self._rx_queue.insert(0, frame)
                time.sleep(min(0.05, max(0.0, deadline - monotonic_fn())))

    def _await_cmd_reply(self, timeout_s: float = 5.0) -> TdbgFrame:
        deadline = time.monotonic() + timeout_s
        while True:
            rem_ms = max(50, int((deadline - time.monotonic()) * 1000))
            frame = self._read_next_frame(timeout_ms=min(rem_ms, 500))
            if frame is None:
                if time.monotonic() >= deadline:
                    raise TdbgProtocolError("Timed out waiting for PKT_CMD_REPLY")
                continue
            if frame.pkt_type == PKT_CMD_REPLY:
                return frame
            self._handle_background_frame(frame)
            if time.monotonic() >= deadline:
                raise TdbgProtocolError("Timed out waiting for PKT_CMD_REPLY (only background traffic)")

    def _cmd_exchange(self, opcode: int, payload: bytes = b"", timeout_s: float = 5.0) -> TdbgFrame:
        self._send_cmd(opcode, payload, timeout_ms=int(timeout_s * 1000))
        return self._await_cmd_reply(timeout_s=timeout_s)

    def ping(self, echo: bytes = b"", timeout_s: float = 3.0) -> bytes:
        rep = self._cmd_exchange(CMD_PING, echo, timeout_s=timeout_s)
        if (rep.flags & FLAG_REPLY_ERROR) != 0 or not rep.payload.startswith(b"PONG"):
            raise TdbgProtocolError(f"CMD_PING failed: flags=0x{rep.flags:02x} payload={rep.payload!r}")
        return rep.payload[4:]

    def status(self, timeout_s: float = 3.0) -> DebugStatus:
        rep = self._cmd_exchange(CMD_STATUS, b"", timeout_s=timeout_s)
        if (rep.flags & FLAG_REPLY_ERROR) != 0:
            raise TdbgProtocolError(f"CMD_STATUS failed: flags=0x{rep.flags:02x}")
        return DebugStatus.from_bytes(rep.payload)

    def swipe(self, profile: str | int, timeout_s: float = 5.0) -> int:
        prof = resolve_profile(profile)
        rep = self._cmd_exchange(CMD_SWIPE, bytes([prof]), timeout_s=timeout_s)
        expected = b"OKSW" + bytes([prof])
        if (rep.flags & FLAG_REPLY_ERROR) != 0 or rep.payload != expected:
            raise TdbgProtocolError(
                f"CMD_SWIPE({prof}) rejected: flags=0x{rep.flags:02x} payload={rep.payload!r}"
            )
        return prof

    def pwrkey(self, timeout_s: float = 5.0) -> None:
        rep = self._cmd_exchange(CMD_PWRKEY, PWRKEY_MAGIC, timeout_s=timeout_s)
        if (rep.flags & FLAG_REPLY_ERROR) != 0 or rep.payload != b"OKKY":
            raise TdbgProtocolError(
                f"CMD_PWRKEY rejected: flags=0x{rep.flags:02x} payload={rep.payload!r}"
            )

    def _perf_ctrl(self, req: bytes, ok_prefix: bytes, timeout_s: float = 5.0) -> PerfHeader:
        rep = self._cmd_exchange(CMD_PERF_CTRL, req, timeout_s=timeout_s)
        if (rep.flags & FLAG_REPLY_ERROR) != 0 or not rep.payload.startswith(ok_prefix):
            detail = rep.payload[:4].decode("ascii", errors="replace")
            if len(rep.payload) >= 8 and rep.payload.startswith(b"NOPE"):
                err_code = struct.unpack_from("<i", rep.payload, 4)[0]
                raise TdbgProtocolError(
                    f"CMD_PERF_CTRL({req.decode('ascii')}) failed: {detail} err={err_code}"
                )
            raise TdbgProtocolError(
                f"CMD_PERF_CTRL({req.decode('ascii')}) failed: flags=0x{rep.flags:02x} payload={rep.payload!r}"
            )
        if len(rep.payload) < 4 + PERF_HEADER_BYTES:
            raise TdbgProtocolError(
                f"CMD_PERF_CTRL({req.decode('ascii')}) reply truncated: {len(rep.payload)} B"
            )
        return PerfHeader.from_bytes(rep.payload[4 : 4 + PERF_HEADER_BYTES])

    def perf_header(self, timeout_s: float = 5.0) -> PerfHeader:
        return self._perf_ctrl(PERF_CTRL_HEADER, b"OKP0", timeout_s=timeout_s)

    def perf_enable(self, timeout_s: float = 5.0) -> PerfHeader:
        return self._perf_ctrl(PERF_CTRL_ENABLE, b"OKPE", timeout_s=timeout_s)

    def perf_disable(self, timeout_s: float = 5.0) -> PerfHeader:
        return self._perf_ctrl(PERF_CTRL_DISABLE, b"OKPD", timeout_s=timeout_s)

    def perf_reset(self, timeout_s: float = 5.0) -> PerfHeader:
        return self._perf_ctrl(PERF_CTRL_RESET, b"OKPR", timeout_s=timeout_s)

    def _start_pull_stream(self, start_offset: int, timeout_s: float) -> int:
        if start_offset < 0:
            raise ValueError(f"Invalid start_offset: {start_offset}")
        payload = PERF_PULL_MAGIC if start_offset == 0 else (PERF_PULL_MAGIC + struct.pack("<I", start_offset))
        rep = self._cmd_exchange(CMD_PERF_PULL, payload, timeout_s=timeout_s)
        if len(rep.payload) < 8:
            raise TdbgProtocolError(
                f"CMD_PERF_PULL reply invalid: flags=0x{rep.flags:02x} payload={rep.payload!r}"
            )
        tag = rep.payload[:4]
        total_bytes = struct.unpack_from("<I", rep.payload, 4)[0]
        if (rep.flags & FLAG_REPLY_ERROR) != 0 or tag != b"OKPP":
            raise TdbgProtocolError(
                f"CMD_PERF_PULL(offset={start_offset}) rejected: "
                f"tag={tag!r} total_bytes={total_bytes} flags=0x{rep.flags:02x}"
            )
        if total_bytes < PERF_HEADER_BYTES:
            raise TdbgProtocolError(f"CMD_PERF_PULL returned implausible total_bytes={total_bytes}")
        return total_bytes

    def perf_pull(
        self,
        *,
        start_offset: int = 0,
        resume_retries: int = 3,
        timeout_s: float = 30.0,
        validate_blob: bool = True,
    ) -> tuple[bytes, PerfHeader | None]:
        """Pull the full `.prf1` binary trace (or slice from `start_offset`) with gap recovery."""
        total_bytes = self._start_pull_stream(start_offset, timeout_s=min(timeout_s, 5.0))
        expected_slice_len = total_bytes - start_offset
        buf = bytearray(total_bytes)
        received = bytearray(total_bytes)  # 1 per byte received
        for idx in range(start_offset):
            received[idx] = 1

        def first_missing_offset() -> int:
            try:
                return received.index(0, start_offset)
            except ValueError:
                return total_bytes

        attempts_left = max(0, resume_retries)
        deadline = time.monotonic() + timeout_s
        while True:
            got_last = False
            stall_deadline = min(deadline, time.monotonic() + 3.0)
            while True:
                rem_ms = max(25, int((stall_deadline - time.monotonic()) * 1000))
                frame = self._read_next_frame(timeout_ms=min(rem_ms, 250))
                if frame is None:
                    if time.monotonic() >= stall_deadline or time.monotonic() >= deadline:
                        break
                    continue
                if frame.pkt_type != PKT_PERF_DATA:
                    self._handle_background_frame(frame)
                    continue
                if len(frame.payload) < 5:
                    raise TdbgProtocolError(f"Malformed PKT_PERF_DATA chunk len={len(frame.payload)}")
                chunk_off = struct.unpack_from("<I", frame.payload, 0)[0]
                chunk_data = frame.payload[4:]
                chunk_end = chunk_off + len(chunk_data)
                if chunk_off >= total_bytes or chunk_end > total_bytes:
                    raise TdbgProtocolError(
                        f"PKT_PERF_DATA out of bounds: off={chunk_off} len={len(chunk_data)} total={total_bytes}"
                    )
                buf[chunk_off:chunk_end] = chunk_data
                received[chunk_off:chunk_end] = b"\x01" * len(chunk_data)
                stall_deadline = min(deadline, time.monotonic() + 3.0)
                if (frame.flags & FLAG_CHUNK_LAST) != 0:
                    got_last = True
                    break

            missing_at = first_missing_offset()
            if missing_at >= total_bytes:
                break
            if attempts_left <= 0 or time.monotonic() >= deadline:
                missing_cnt = received[start_offset:].count(0)
                raise TdbgProtocolError(
                    f"Incomplete perf trace pull: missing {missing_cnt}/{expected_slice_len} B "
                    f"(first gap at offset {missing_at}, got_last={got_last})"
                )
            attempts_left -= 1
            retry_total = self._start_pull_stream(missing_at, timeout_s=min(5.0, max(0.5, deadline - time.monotonic())))
            if retry_total != total_bytes:
                raise TdbgProtocolError(
                    f"Trace size changed during resume pull: {total_bytes} -> {retry_total}"
                )

        out = bytes(buf[start_offset:total_bytes])
        hdr: Optional[PerfHeader] = None
        if start_offset == 0 and validate_blob:
            hdr = PerfHeader.from_bytes(out)
            if hdr.expected_blob_bytes() != len(out):
                raise TdbgProtocolError(
                    f"Pulled .prf1 size mismatch: header expects {hdr.expected_blob_bytes()} B, got {len(out)} B"
                )
        return out, hdr

    def wait_for_display_ready(
        self,
        *,
        timeout_s: float = 60.0,
        poll_interval_s: float = 1.0,
        min_flips: int = 2,
        stable_polls: int = 2,
        max_stall_ms: float = 500.0,
        require_dpu_latch: bool = True,
        sleep_fn: Callable[[float], None] = time.sleep,
        monotonic_fn: Callable[[], float] = time.monotonic,
    ) -> dict[str, Any]:
        """Pre-run SpringBoard/display readiness gate.

        Polls PerfTrace windows until live DPU display progress is observed
        and `stable_polls` consecutive windows EACH show live progress inside
        that window (`win_latches > 0` when `require_dpu_latch=True`, else
        `win_latches > 0 or win_flips > 0`) with zero panics and no
        >max_stall_ms display stall, preventing cold-boot or frozen-screen
        contamination of Run 1.
        """
        if timeout_s <= 0.0:
            raise ValueError(f"timeout_s must be > 0 (got {timeout_s})")
        if poll_interval_s < 0.0:
            raise ValueError(f"poll_interval_s must be >= 0 (got {poll_interval_s})")
        if min_flips < 1:
            raise ValueError(f"min_flips must be >= 1 (got {min_flips})")
        if stable_polls < 1:
            raise ValueError(f"stable_polls must be >= 1 (got {stable_polls})")

        t0 = monotonic_fn()
        deadline = t0 + timeout_s
        self.ping(b"RDY")
        last_status = self.status()
        if last_status.panic_flag != 0:
            raise TdbgProtocolError(
                f"Device reported panic_flag={last_status.panic_flag} during readiness gate"
            )

        total_latches = 0
        total_flips = 0
        polls = 0
        seen_live_flips = False
        consecutive_stable = 0

        while True:
            self.perf_enable()
            self.perf_reset()
            rem = max(0.0, deadline - monotonic_fn())
            wait_step = min(poll_interval_s, rem) if poll_interval_s > 0.0 else 0.0
            self._wait_and_drain_logs(
                wait_step, sleep_fn=sleep_fn, monotonic_fn=monotonic_fn
            )
            blob, _ = self.perf_pull()
            info = inspect_prf1_blob(blob)
            polls += 1
            win_latches = int(info["dpu_latches"])
            win_flips = int(info["dpu_flips"])
            max_gap = float(info["max_latch_gap_ms"])
            total_latches += win_latches
            total_flips += win_flips

            last_status = self.status()
            if last_status.panic_flag != 0:
                raise TdbgProtocolError(
                    f"Device panicked during readiness gate (panic_flag={last_status.panic_flag})"
                )

            if require_dpu_latch:
                progress = total_latches
                win_has_progress = win_latches > 0
            else:
                progress = total_latches if total_latches > 0 else total_flips
                win_has_progress = (win_latches > 0) or (win_flips > 0)

            if progress >= min_flips:
                seen_live_flips = True

            if seen_live_flips and win_has_progress and max_gap <= max_stall_ms:
                consecutive_stable += 1
            else:
                consecutive_stable = 0

            if seen_live_flips and consecutive_stable >= stable_polls:
                self.perf_reset()
                return {
                    "ready": True,
                    "elapsed_s": round(max(0.0, monotonic_fn() - t0), 3),
                    "polls": polls,
                    "total_dpu_latches": total_latches,
                    "total_dpu_flips": total_flips,
                    "stable_polls": consecutive_stable,
                    "require_dpu_latch": require_dpu_latch,
                    "panic_flag": last_status.panic_flag,
                    "smmu_fault_count": last_status.smmu_fault_count,
                }

            if monotonic_fn() >= deadline:
                raise TdbgProtocolError(
                    f"SpringBoard/display readiness gate timed out after "
                    f"{monotonic_fn() - t0:.1f}s (polls={polls}, "
                    f"dpu_latches={total_latches}, dpu_flips={total_flips}, "
                    f"stable_polls={consecutive_stable}/{stable_polls})"
                )

    def run_benchmark(
        self,
        profile: str | int,
        out_path: Path,
        *,
        wait_s: Optional[float] = None,
        settle_s: float = 0.5,
        reset_before: bool = True,
        disable_after: bool = True,
        wait_ready: bool = False,
        ready_timeout_s: float = 60.0,
        ready_poll_s: float = 1.0,
        ready_min_flips: int = 2,
        ready_stable_polls: int = 2,
        ready_require_dpu_latch: bool = True,
        require_userspace_events: bool = False,
        required_userspace_events: Optional[Sequence[str]] = None,
        sleep_fn: Callable[[float], None] = time.sleep,
        monotonic_fn: Callable[[], float] = time.monotonic,
    ) -> dict[str, Any]:
        """Run a full [wait_ready ->] enable -> reset -> swipe -> wait -> disable -> pull cycle."""
        prof = resolve_profile(profile)
        readiness: Optional[dict[str, Any]] = None
        if wait_ready:
            readiness = self.wait_for_display_ready(
                timeout_s=ready_timeout_s,
                poll_interval_s=ready_poll_s,
                min_flips=ready_min_flips,
                stable_polls=ready_stable_polls,
                require_dpu_latch=ready_require_dpu_latch,
                sleep_fn=sleep_fn,
                monotonic_fn=monotonic_fn,
            )

        log_chunks: list[bytes] = []
        prev_capture = self._capture_log_chunks
        self._capture_log_chunks = log_chunks
        try:
            self.perf_enable()
            if reset_before:
                self.perf_reset()
            self.swipe(prof)
            dur_s = BENCH_PROFILE_DURATION_S.get(prof, 15.0) if wait_s is None else wait_s
            if dur_s > 0.0:
                self._wait_and_drain_logs(
                    dur_s, sleep_fn=sleep_fn, monotonic_fn=monotonic_fn
                )
            if settle_s > 0.0:
                self._wait_and_drain_logs(
                    settle_s, sleep_fn=sleep_fn, monotonic_fn=monotonic_fn
                )
            else:
                self._wait_and_drain_logs(
                    0.0, sleep_fn=sleep_fn, monotonic_fn=monotonic_fn
                )
            if disable_after:
                self.perf_disable()
            blob, hdr = self.perf_pull()
        finally:
            self._capture_log_chunks = prev_capture

        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_bytes(blob)

        info = inspect_prf1_blob(blob)
        ue_check = check_userspace_events(
            info["user_event_counts"],
            required_events=required_userspace_events,
        )
        if require_userspace_events and not ue_check["ok"]:
            raise TdbgProtocolError(
                f"Required userspace PRF1 events missing in {out_path.name}: "
                f"{', '.join(ue_check['missing'])} (observed={ue_check['counts']})"
            )

        log_text = b"".join(log_chunks).decode("utf-8", errors="replace")
        thermal = parse_thermal_telemetry(log_text)
        return {
            "profile": prof,
            "output_path": str(out_path),
            "bytes_written": len(blob),
            "header": hdr.to_dict() if hdr is not None else None,
            "user_event_counts": info["user_event_counts"],
            "userspace_check": ue_check,
            "thermal": thermal,
            "readiness": readiness,
        }

    def run_soak(
        self,
        profile: str | int,
        out_dir: Path,
        *,
        soak_minutes: float,
        cooldown_s: float = 5.0,
        wait_s: Optional[float] = None,
        settle_s: float = 0.5,
        wait_ready: bool = True,
        ready_timeout_s: float = 60.0,
        ready_poll_s: float = 1.0,
        ready_min_flips: int = 2,
        ready_stable_polls: int = 2,
        ready_require_dpu_latch: bool = True,
        require_userspace_events: bool = False,
        required_userspace_events: Optional[Sequence[str]] = None,
        min_frames: int = 10,
        max_runs: Optional[int] = None,
        sleep_fn: Callable[[float], None] = time.sleep,
        monotonic_fn: Callable[[], float] = time.monotonic,
    ) -> dict[str, Any]:
        """Run a sustained multi-run soak for `soak_minutes`, recording thermal/OPP/validity stats."""
        if soak_minutes <= 0.0:
            raise ValueError(f"soak_minutes must be > 0 (got {soak_minutes})")
        if cooldown_s < 0.0:
            raise ValueError(f"cooldown_s must be >= 0 (got {cooldown_s})")

        prof = resolve_profile(profile)
        out_dir.mkdir(parents=True, exist_ok=True)
        analyzer = _load_analyzer_module()

        readiness: Optional[dict[str, Any]] = None
        if wait_ready:
            readiness = self.wait_for_display_ready(
                timeout_s=ready_timeout_s,
                poll_interval_s=ready_poll_s,
                min_flips=ready_min_flips,
                stable_polls=ready_stable_polls,
                require_dpu_latch=ready_require_dpu_latch,
                sleep_fn=sleep_fn,
                monotonic_fn=monotonic_fn,
            )

        soak_start = monotonic_fn()
        soak_deadline = soak_start + (soak_minutes * 60.0)
        runs: list[dict[str, Any]] = []
        run_idx = 0

        while True:
            run_idx += 1
            run_start = monotonic_fn()
            trace_path = out_dir / f"run_{run_idx:02d}.prf1"
            summary_path = out_dir / f"run_{run_idx:02d}.summary.json"

            bench_res = self.run_benchmark(
                prof,
                trace_path,
                wait_s=wait_s,
                settle_s=settle_s,
                reset_before=True,
                disable_after=True,
                wait_ready=False,
                require_userspace_events=False,
                required_userspace_events=required_userspace_events,
                sleep_fn=sleep_fn,
                monotonic_fn=monotonic_fn,
            )

            raw_blob = trace_path.read_bytes()
            phdr, pevs = analyzer.parse_prf1_bytes(raw_blob)
            summary, _, _ = analyzer.analyze_trace(phdr, pevs, min_frames=min_frames)
            summary_path.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")

            dev_st = self.status()
            val = summary["validity"]
            ov = summary["overall"]
            ue_check = bench_res["userspace_check"]
            run_valid = bool(val["valid"]) and (
                (not require_userspace_events) or bool(ue_check["ok"])
            ) and (dev_st.panic_flag == 0)

            run_thermal = bench_res["thermal"]
            trace_thm = summary.get("thermal_telemetry")
            if (
                int(run_thermal.get("samples", 0)) == 0
                and isinstance(trace_thm, dict)
                and int(trace_thm.get("samples", 0)) > 0
            ):
                run_thermal = {
                    "samples": int(trace_thm["samples"]),
                    "cpu_c_min": trace_thm.get("cpu_c_min"),
                    "cpu_c_max": trace_thm.get("cpu_c_max"),
                    "cpu_c_avg": trace_thm.get("cpu_c_avg"),
                    "gpu_c_min": trace_thm.get("gpu_c_min"),
                    "gpu_c_max": trace_thm.get("gpu_c_max"),
                    "gpu_c_avg": trace_thm.get("gpu_c_avg"),
                    "peak_c_max": trace_thm.get("peak_c_max"),
                    "cap_events": int(trace_thm.get("cap_samples", 0)),
                }

            run_entry = {
                "run_index": run_idx,
                "started_offset_s": round(max(0.0, run_start - soak_start), 2),
                "duration_s": round(max(0.0, monotonic_fn() - run_start), 2),
                "trace_path": str(trace_path),
                "summary_path": str(summary_path),
                "run_valid": run_valid,
                "validity": val,
                "performance": {
                    "fps_avg": ov["fps_avg"],
                    "fps_1pct_low": ov["fps_1pct_low"],
                    "p50_ms": ov["frame_time_ms"]["p50"],
                    "p95_ms": ov["frame_time_ms"]["p95"],
                    "p99_ms": ov["frame_time_ms"]["p99"],
                    "max_ms": ov["frame_time_ms"]["max"],
                    "gt_16_67ms": ov["jank_counts"]["gt_16_67ms"],
                },
                "opp": {
                    "gpu_opp": ov["gpu_opp_dist"],
                    "cpu_opp": ov["cpu_opp"],
                },
                "thermal": run_thermal,
                "userspace_check": ue_check,
                "device_status": {
                    "smmu_fault_count": dev_st.smmu_fault_count,
                    "panic_flag": dev_st.panic_flag,
                    "ring_dropped": int(summary["header"]["dropped"]),
                },
            }
            runs.append(run_entry)

            if dev_st.panic_flag != 0:
                break
            if max_runs is not None and run_idx >= max_runs:
                break
            now = monotonic_fn()
            if now >= soak_deadline:
                break
            if cooldown_s > 0.0:
                rem = soak_deadline - now
                self._wait_and_drain_logs(
                    min(cooldown_s, rem), sleep_fn=sleep_fn, monotonic_fn=monotonic_fn
                )
                if monotonic_fn() >= soak_deadline:
                    break

        valid_runs = sum(1 for r in runs if r["run_valid"])
        invalid_runs = len(runs) - valid_runs
        total_freezes = sum(int(r["validity"]["active_freeze_count"]) for r in runs)
        any_panic = any(int(r["device_status"]["panic_flag"]) != 0 for r in runs)
        max_smmu_faults = max((int(r["device_status"]["smmu_fault_count"]) for r in runs), default=0)
        all_ue_ok = all(bool(r["userspace_check"]["ok"]) for r in runs)

        cpu_maxes = [r["thermal"]["cpu_c_max"] for r in runs if r["thermal"]["cpu_c_max"] is not None]
        gpu_maxes = [r["thermal"]["gpu_c_max"] for r in runs if r["thermal"]["gpu_c_max"] is not None]
        pk_maxes = [r["thermal"]["peak_c_max"] for r in runs if r["thermal"]["peak_c_max"] is not None]
        gpu_opps = [
            float(r["opp"]["gpu_opp"]["weighted_avg_opp"])
            for r in runs
            if int(r["opp"]["gpu_opp"].get("total", 0)) > 0
        ]

        manifest: dict[str, Any] = {
            "profile": prof,
            "out_dir": str(out_dir),
            "soak_minutes": soak_minutes,
            "total_elapsed_s": round(max(0.0, monotonic_fn() - soak_start), 2),
            "runs_completed": len(runs),
            "valid_runs": valid_runs,
            "invalid_runs": invalid_runs,
            "all_valid": (len(runs) > 0 and invalid_runs == 0),
            "require_userspace_events": require_userspace_events,
            "all_userspace_ok": all_ue_ok,
            "total_active_freezes": total_freezes,
            "any_panic": any_panic,
            "total_smmu_faults": max_smmu_faults,
            "readiness": readiness,
            "thermal_summary": {
                "cpu_c_peak": max(cpu_maxes) if cpu_maxes else None,
                "gpu_c_peak": max(gpu_maxes) if gpu_maxes else None,
                "peak_c_max": max(pk_maxes) if pk_maxes else None,
                "total_cap_events": sum(int(r["thermal"]["cap_events"]) for r in runs),
            },
            "opp_summary": {
                "gpu_opp_avg_across_runs": round(sum(gpu_opps) / len(gpu_opps), 2) if gpu_opps else None,
                "gpu_opp_min_run_avg": round(min(gpu_opps), 2) if gpu_opps else None,
                "gpu_opp_max_run_avg": round(max(gpu_opps), 2) if gpu_opps else None,
            },
            "runs": runs,
        }
        (out_dir / "soak_manifest.json").write_text(
            json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8"
        )
        (out_dir / "soak_report.md").write_text(
            render_soak_markdown(manifest), encoding="utf-8"
        )
        return manifest


# =============================================================================
# Offline Mock Transport (exact device-side TDBG + PerfTrace state machine)
# =============================================================================
class MockTdbgTransport(UsbTransport):
    """In-memory emulator of Tb376fcUsbDebugLog + Tb376fcPerfTrace for --self-test."""

    def __init__(
        self,
        *,
        inject_log_chatter: bool = True,
        drop_chunk_once_index: int = -1,
        fail_enable_oom: bool = False,
        header_unavailable: bool = False,
        emit_dpu_on_reset: int = 0,
        readiness_delay_polls: int = 0,
        readiness_stall_polls: int = 0,
        readiness_latch_sequence: Optional[Sequence[int]] = None,
        readiness_flip_sequence: Optional[Sequence[int]] = None,
        emit_rich_swipe_trace: bool = False,
        emit_userspace_events: bool = False,
    ) -> None:
        self.inject_log_chatter = inject_log_chatter
        self.drop_chunk_once_index = drop_chunk_once_index
        self.fail_enable_oom = fail_enable_oom
        self.header_unavailable = header_unavailable
        self.emit_dpu_on_reset = emit_dpu_on_reset
        self.readiness_delay_polls = readiness_delay_polls
        self.readiness_stall_polls = readiness_stall_polls
        self.readiness_latch_sequence = (
            list(readiness_latch_sequence) if readiness_latch_sequence is not None else None
        )
        self.readiness_flip_sequence = (
            list(readiness_flip_sequence) if readiness_flip_sequence is not None else None
        )
        self.emit_rich_swipe_trace = emit_rich_swipe_trace
        self.emit_userspace_events = emit_userspace_events

        self.enabled = False
        self.ring_allocated = False
        self.events: list[PerfEvent] = []
        self.total_written = 0
        self.dropped = 0
        self.start_seq = 0
        self.swipe_history: list[int] = []
        self.pwrkey_count = 0
        self.tx_seq = 0
        self.rx_cmds = 0
        self.tx_queue: list[bytes] = []
        self._tick = 24_000_000
        self._chunks_dropped = 0
        self._reset_poll_idx = 0
        self._swipe_run_seq = 0

    def _next_tx_seq(self) -> int:
        self.tx_seq += 1
        return self.tx_seq

    def _enqueue(self, pkt_type: int, payload: bytes, flags: int = 0, level: int = LVL_INFO) -> None:
        frame = encode_tdbg_frame(
            pkt_type, payload, seq=self._next_tx_seq(), timestamp=self._tick, level=level, flags=flags
        )
        self.tx_queue.append(frame)

    def _build_header(self) -> PerfHeader:
        flags = 0x1 if self.enabled else 0x0
        if self.dropped > 0:
            flags |= 0x2
        return PerfHeader(
            magic=PERF_MAGIC,
            version=PERF_VERSION,
            header_bytes=PERF_HEADER_BYTES,
            event_bytes=PERF_EVENT_BYTES,
            timebase_hz=PERF_DEFAULT_TIMEBASE_HZ,
            gpu_clk_hz=PERF_DEFAULT_GPU_CLK_HZ,
            ring_cap=PERF_DEFAULT_RING_CAP,
            count=len(self.events),
            total_written=self.total_written,
            dropped=self.dropped,
            start_seq=self.start_seq,
            flags=flags,
            reserved=0,
        )

    def _serialize_perf_blob(self) -> bytes:
        parts = [self._build_header().to_bytes()]
        for ev in self.events:
            parts.append(ev.to_bytes())
        return b"".join(parts)

    def record_event(
        self,
        event_type: int,
        *,
        pid: int = 0,
        cpu_flags: int = 0,
        arg0: int = 0,
        arg1: int = 0,
        aux: int = 0,
        dt_ticks: int = 200_000,
    ) -> None:
        if not self.enabled:
            return
        self._tick += dt_ticks
        self.events.append(
            PerfEvent(self._tick, pid, event_type, cpu_flags, arg0, arg1, aux)
        )
        self.total_written += 1

    def _simulate_swipe_events(self, profile: int) -> None:
        if not self.enabled:
            return
        if profile in (5, 6):
            scenarios = [1, 2, 3, 4, 5]
        elif 10 <= profile <= 15:
            scenarios = [profile - 9]
        else:
            scenarios = []
        self._swipe_run_seq += 1
        if self.emit_rich_swipe_trace:
            temp_cpu = 64.0 + self._swipe_run_seq * 2.0
            temp_gpu = 58.0 + self._swipe_run_seq * 2.5
            temp_pk = max(temp_cpu, temp_gpu) + 3.0
            cap = 1 if temp_pk >= 72.0 else 0
            self._enqueue(
                PKT_LOG_DATA,
                f"[tb376fc-gpu-thm] #{self._swipe_run_seq} cpu={temp_cpu:.1f}C "
                f"gpu={temp_gpu:.1f}C pk={temp_pk:.1f}C cap={cap}(c={cap},g=0) epss=t2(sw=100)\n".encode("ascii"),
            )
            fence = 1
            swap = 1
            for sid in scenarios:
                self.record_event(EVT_SCENARIO_MARKER, arg0=sid, arg1=MARKER_START, aux=(profile << 32))
                self.record_event(EVT_CPU_FREQ_CHANGE, arg0=(2 << 8) | 1, arg1=2400, aux=0, dt_ticks=24_000)
                for step in range(6):
                    x = 490 + step * 10
                    y = 800 + step * 50
                    self.record_event(
                        EVT_TOUCH_REPORT,
                        arg0=(x << 16) | y,
                        arg1=(1 << 24) | (1 << 16) | ((1 if step == 0 else 2) << 8),
                        aux=step + 1,
                        dt_ticks=20_000,
                    )
                    if self.emit_userspace_events:
                        self.record_event(EVT_HID_DISPATCH, arg0=step + 1, arg1=0, aux=3600, dt_ticks=4_000)
                        self.record_event(
                            EVT_METAL_COMMIT,
                            pid=200,
                            cpu_flags=M2V_FLAG_COMPOSITOR,
                            arg0=swap,
                            arg1=0x100,
                            aux=1 | (fence << 32),
                            dt_ticks=12_000,
                        )
                        self.record_event(
                            EVT_M2V_ENCODE_DONE,
                            pid=200,
                            cpu_flags=M2V_FLAG_SPLIT_V2 | M2V_FLAG_COMPOSITOR,
                            arg0=swap,
                            arg1=fence,
                            aux=400 | (200 << 32),
                            dt_ticks=14_400,
                        )
                        self.record_event(
                            EVT_METAL_CPU_DETAIL,
                            pid=200,
                            cpu_flags=M2V_FLAG_SPLIT_V2 | M2V_FLAG_COMPOSITOR,
                            arg0=swap,
                            arg1=1200,
                            aux=100 | (650 << 32),
                            dt_ticks=0,
                        )
                        self.record_event(
                            EVT_RENDER_PASS_STATS,
                            pid=200,
                            cpu_flags=0x0900,
                            arg0=(3504 << 16) | 2190,
                            arg1=0,
                            aux=12 | (96 << 16) | (2_000_000 << 32),
                            dt_ticks=4_000,
                        )
                    self.record_event(
                        EVT_KMD_RB_WRITE,
                        pid=200,
                        cpu_flags=0x0103,
                        arg0=fence,
                        arg1=1 | (10 << 16),
                        aux=128 << 32,
                        dt_ticks=24_000,
                    )
                    self.record_event(EVT_FENCE_IRQ, arg0=fence, arg1=50, aux=1200, dt_ticks=48_000)
                    self.record_event(EVT_DPU_FLIP_SUBMIT, arg0=swap, arg1=fence, aux=200, dt_ticks=12_000)
                    self.record_event(EVT_DPU_LATCH, arg0=swap, arg1=swap, aux=1000, dt_ticks=64_000)
                    fence += 1
                    swap += 1
                self.record_event(
                    EVT_TOUCH_REPORT,
                    arg0=(490 << 16) | 800,
                    arg1=(1 << 24) | (0 << 16) | (3 << 8),
                    aux=99,
                    dt_ticks=10_000,
                )
                self.record_event(EVT_SCENARIO_MARKER, arg0=sid, arg1=MARKER_END, aux=(profile << 32) | 1000)
            return
        for sid in scenarios:
            self.record_event(EVT_SCENARIO_MARKER, arg0=sid, arg1=MARKER_START, aux=(profile << 32))
            for step in range(4):
                x = 630 + step * 500
                y = 1095
                self.record_event(
                    EVT_TOUCH_REPORT,
                    arg0=(x << 16) | y,
                    arg1=(1 << 24) | (1 << 16) | (2 << 8),
                    aux=step + 1,
                    dt_ticks=192_000,
                )
            self.record_event(EVT_SCENARIO_MARKER, arg0=sid, arg1=MARKER_END, aux=(profile << 32) | 1000)

    def _enqueue_pull_chunks(self, blob: bytes, start_offset: int) -> None:
        off = start_offset
        total = len(blob)
        chunk_idx = 0
        while off < total:
            rem = total - off
            take = min(rem, PERF_PULL_MAX_DATA)
            # Match firmware ZLP-avoidance rule: never emit exact 512B USB HS multiple
            if ((TDBG_HEADER_BYTES + 4 + take) & 511) == 0 and take > 1:
                take -= 1
            chunk_payload = struct.pack("<I", off) + blob[off : off + take]
            off += take
            is_last = off >= total
            flags = FLAG_CHUNK_LAST if is_last else 0
            if self.inject_log_chatter and (chunk_idx % 3 == 1):
                self._enqueue(PKT_LOG_DATA, f"[mock-log] chunk={chunk_idx}\n".encode("ascii"))
            if chunk_idx == self.drop_chunk_once_index and self._chunks_dropped == 0:
                self._chunks_dropped += 1
            else:
                self._enqueue(PKT_PERF_DATA, chunk_payload, flags=flags)
            chunk_idx += 1

    def write_ep(self, data: bytes, timeout_ms: int = 2000) -> int:
        frame, _ = decode_tdbg_frame(data, 0)
        self.rx_cmds += 1
        if self.inject_log_chatter:
            self._enqueue(PKT_LOG_DATA, b"[mock-log] background line\n")
            if (self.rx_cmds % 2) == 0:
                self._enqueue(PKT_HEARTBEAT, b"HB")

        op = frame.pkt_type
        pay = frame.payload

        if op == CMD_PING:
            self._enqueue(PKT_CMD_REPLY, b"PONG" + pay[:240])
        elif op == CMD_STATUS:
            status_pay = struct.pack("<4QIBBH", 4096, 0, self.tx_seq, self.rx_cmds, 0, 7, 0, 128)
            self._enqueue(PKT_CMD_REPLY, status_pay)
        elif op == CMD_SWIPE:
            if len(pay) == 1 and 1 <= pay[0] <= 15:
                self.swipe_history.append(pay[0])
                self._simulate_swipe_events(pay[0])
                self._enqueue(PKT_CMD_REPLY, b"OKSW" + pay)
            else:
                self._enqueue(PKT_CMD_REPLY, b"ERR", flags=FLAG_REPLY_ERROR)
        elif op == CMD_PWRKEY:
            if pay == PWRKEY_MAGIC:
                self.pwrkey_count += 1
                self._enqueue(PKT_CMD_REPLY, b"OKKY")
            else:
                self._enqueue(PKT_CMD_REPLY, b"ERR", flags=FLAG_REPLY_ERROR)
        elif op == CMD_PERF_CTRL:
            if pay == PERF_CTRL_HEADER:
                if self.header_unavailable:
                    self._enqueue(PKT_CMD_REPLY, b"NOP0", flags=FLAG_REPLY_ERROR)
                else:
                    self._enqueue(PKT_CMD_REPLY, b"OKP0" + self._build_header().to_bytes())
            elif pay == PERF_CTRL_ENABLE:
                if self.fail_enable_oom:
                    self._enqueue(PKT_CMD_REPLY, b"NOPE" + struct.pack("<i", -15), flags=FLAG_REPLY_ERROR)
                else:
                    self.ring_allocated = True
                    self.enabled = True
                    self._enqueue(PKT_CMD_REPLY, b"OKPE" + self._build_header().to_bytes())
            elif pay == PERF_CTRL_DISABLE:
                self.enabled = False
                self._enqueue(PKT_CMD_REPLY, b"OKPD" + self._build_header().to_bytes())
            elif pay == PERF_CTRL_RESET:
                self.events.clear()
                self.total_written = 0
                self.dropped = 0
                self.start_seq = 0
                if self.enabled and (
                    self.readiness_latch_sequence is not None
                    or self.readiness_flip_sequence is not None
                ):
                    poll_no = self._reset_poll_idx
                    self._reset_poll_idx += 1
                    n_latches = 0
                    if self.readiness_latch_sequence is not None:
                        n_latches = (
                            self.readiness_latch_sequence[poll_no]
                            if poll_no < len(self.readiness_latch_sequence)
                            else 0
                        )
                    n_flips = 0
                    if self.readiness_flip_sequence is not None:
                        n_flips = (
                            self.readiness_flip_sequence[poll_no]
                            if poll_no < len(self.readiness_flip_sequence)
                            else 0
                        )
                    for idx in range(n_flips):
                        self.record_event(
                            EVT_DPU_FLIP_SUBMIT,
                            arg0=idx + 1,
                            arg1=idx + 1,
                            aux=200,
                            dt_ticks=200_000,
                        )
                    for idx in range(n_latches):
                        self.record_event(
                            EVT_DPU_LATCH,
                            arg0=idx + 1,
                            arg1=idx + 1,
                            aux=1000,
                            dt_ticks=200_000,
                        )
                elif self.enabled and self.emit_dpu_on_reset > 0:
                    poll_no = self._reset_poll_idx
                    self._reset_poll_idx += 1
                    if poll_no >= self.readiness_delay_polls:
                        stall = poll_no < (self.readiness_delay_polls + self.readiness_stall_polls)
                        for idx in range(self.emit_dpu_on_reset):
                            # 8.33ms normal cadence vs 750ms boot-storm stall gap
                            dt_t = (18_000_000 if (stall and idx == 1) else 200_000)
                            self.record_event(
                                EVT_DPU_LATCH,
                                arg0=idx + 1,
                                arg1=idx + 1,
                                aux=1000,
                                dt_ticks=dt_t,
                            )
                self._enqueue(PKT_CMD_REPLY, b"OKPR" + self._build_header().to_bytes())
            else:
                self._enqueue(PKT_CMD_REPLY, b"ERR", flags=FLAG_REPLY_ERROR)
        elif op == CMD_PERF_PULL:
            if len(pay) == 4 and pay == PERF_PULL_MAGIC:
                start_off = 0
            elif len(pay) == 8 and pay[:4] == PERF_PULL_MAGIC:
                start_off = struct.unpack_from("<I", pay, 4)[0]
            else:
                self._enqueue(PKT_CMD_REPLY, b"ERR", flags=FLAG_REPLY_ERROR)
                return len(data)
            blob = self._serialize_perf_blob()
            total = len(blob)
            if start_off >= total:
                self._enqueue(PKT_CMD_REPLY, b"NOPP" + struct.pack("<I", total), flags=FLAG_REPLY_ERROR)
            else:
                self._enqueue(PKT_CMD_REPLY, b"OKPP" + struct.pack("<I", total))
                self._enqueue_pull_chunks(blob, start_off)
        else:
            self._enqueue(PKT_CMD_REPLY, b"UNK", flags=FLAG_REPLY_ERROR)
        return len(data)

    def read_ep(self, max_bytes: int = 4096, timeout_ms: int = 2000) -> bytes:
        if not self.tx_queue:
            return b""
        # Occasionally concatenate two small frames to verify multi-frame stream decoding.
        first = self.tx_queue.pop(0)
        if self.tx_queue and len(first) + len(self.tx_queue[0]) <= max_bytes and len(first) < 256:
            first = first + self.tx_queue.pop(0)
        return first


# =============================================================================
# Offline Self-Test Suite (zero USB hardware access)
# =============================================================================
def run_self_test() -> int:
    # 1. Codec round-trip, CRC rejection, malformed header rejection, multi-frame stream
    raw = encode_tdbg_frame(CMD_PING, b"hello-perf", seq=42, timestamp=123456789)
    assert len(raw) == TDBG_HEADER_BYTES + 10
    dec, next_off = decode_tdbg_frame(raw, 0)
    assert next_off == len(raw)
    assert dec.pkt_type == CMD_PING and dec.payload == b"hello-perf" and dec.seq == 42

    corrupted = bytearray(raw)
    corrupted[-1] ^= 0x01
    try:
        decode_tdbg_frame(bytes(corrupted), 0)
        raise AssertionError("Corrupted CRC should have failed")
    except TdbgProtocolError as exc:
        assert "CRC-32 mismatch" in str(exc)

    for bad_hdr, want_err in (
        (b"XXXX" + raw[4:], "Bad TDBG magic"),
        (raw[:4] + b"\x02" + raw[5:], "Unsupported TDBG version"),
        (raw[:22] + b"\x01\x00" + raw[24:], "Non-zero TDBG reserved"),
    ):
        try:
            decode_tdbg_frame(bad_hdr, 0)
            raise AssertionError(f"Expected failure: {want_err}")
        except TdbgProtocolError as exc:
            assert want_err in str(exc)

    f1 = encode_tdbg_frame(PKT_LOG_DATA, b"line1\n", seq=1)
    f2 = encode_tdbg_frame(PKT_CMD_REPLY, b"PONG", seq=2)
    stream_frames = decode_tdbg_stream(f1 + f2)
    assert len(stream_frames) == 2 and stream_frames[1].payload == b"PONG"

    # 2. Basic commands: PING, STATUS, PWRKEY, SWIPE (1..15 valid, 0 & 16 rejected)
    logs: list[bytes] = []
    mock = MockTdbgTransport(inject_log_chatter=True)
    client = UsbPerfClient(mock, log_callback=logs.append)
    assert client.ping(b"abc") == b"abc"
    st = client.status()
    assert st.total_written == 4096 and st.rx_cmds_processed >= 2
    client.pwrkey()
    assert mock.pwrkey_count == 1
    assert len(logs) >= 2  # Interleaved log chatter was delivered cleanly

    for prof in (1, 5, 6, 10, 11, 12, 13, 14, 15):
        assert client.swipe(prof) == prof
    assert client.swipe("pinch_pan") == 15
    assert client.swipe("home-swipe") == 10
    for bad_prof in (0, 16, 255):
        try:
            resolve_profile(bad_prof)
            raise AssertionError(f"Expected bad profile {bad_prof} to fail")
        except ValueError:
            pass
    # Also verify raw wire rejection for out-of-range profile
    bad_rep = client._cmd_exchange(CMD_SWIPE, bytes([16]))
    assert (bad_rep.flags & FLAG_REPLY_ERROR) != 0 and bad_rep.payload == b"ERR"

    # 3. CMD_PERF_CTRL: PRF0, PRFE, PRFD, PRFR + error paths (NOPE / NOP0 / ERR)
    h0 = client.perf_header()
    assert h0.magic == PERF_MAGIC and h0.count == 0
    he = client.perf_enable()
    assert (he.flags & 0x1) != 0
    mock.record_event(EVT_TOUCH_REPORT, arg0=(1752 << 16) | 1095, arg1=0x01010100, aux=1)
    hd = client.perf_disable()
    assert (hd.flags & 0x1) == 0 and hd.count == 1  # disable preserves ring
    hr = client.perf_reset()
    assert hr.count == 0 and hr.total_written == 0

    oom_client = UsbPerfClient(MockTdbgTransport(fail_enable_oom=True))
    try:
        oom_client.perf_enable()
        raise AssertionError("Expected NOPE OOM error")
    except TdbgProtocolError as exc:
        assert "NOPE" in str(exc) and "-15" in str(exc)

    unavail_client = UsbPerfClient(MockTdbgTransport(header_unavailable=True))
    try:
        unavail_client.perf_header()
        raise AssertionError("Expected NOP0 error")
    except TdbgProtocolError as exc:
        assert "NOP0" in str(exc)

    # 4. Empty-ring pull (count=0, 64B header-only .prf1) & out-of-range NOPP
    empty_blob, empty_hdr = client.perf_pull()
    assert empty_hdr is not None and empty_hdr.count == 0 and len(empty_blob) == PERF_HEADER_BYTES
    try:
        client.perf_pull(start_offset=PERF_HEADER_BYTES)
        raise AssertionError("Expected NOPP for start_offset == total_bytes")
    except TdbgProtocolError as exc:
        assert "NOPP" in str(exc)

    # 5. Large multi-chunk pull (> 70 KiB, > 20 chunks) with ZLP-avoidance check
    big_mock = MockTdbgTransport(inject_log_chatter=True)
    big_client = UsbPerfClient(big_mock)
    big_client.perf_enable()
    for i in range(2200):  # 64 + 2200*32 = 70,464 B (> 20 chunks)
        big_mock.record_event(
            EVT_TOUCH_REPORT,
            pid=100 + (i % 7),
            arg0=i,
            arg1=i ^ 0x5A5A,
            aux=i * 17,
        )
    # Verify ZLP-avoidance: no raw PKT_PERF_DATA frame is an exact 512B USB HS multiple
    zlp_check_mock = MockTdbgTransport(inject_log_chatter=False)
    zlp_check_mock._enqueue_pull_chunks(b"\x00" * (512 * 10 - 32), 0)
    assert len(zlp_check_mock.tx_queue) >= 2
    for raw_chunk_frame in zlp_check_mock.tx_queue:
        assert (len(raw_chunk_frame) % 512) != 0, f"Exact 512B frame emitted: {len(raw_chunk_frame)}"

    big_client.perf_disable()
    blob, hdr = big_client.perf_pull()
    assert hdr is not None and hdr.count == 2200 and len(blob) == 64 + 2200 * 32
    ev_last = PerfEvent.from_bytes(blob, 64 + 2199 * 32)
    assert ev_last.arg0 == 2199 and ev_last.aux == 2199 * 17

    # Also test explicit resume slice from arbitrary offset
    slice_off = 4096
    partial, partial_hdr = big_client.perf_pull(start_offset=slice_off)
    assert partial_hdr is None and partial == blob[slice_off:]

    # 6. Automatic gap-recovery resume when a chunk is dropped mid-stream!
    drop_mock = MockTdbgTransport(inject_log_chatter=True, drop_chunk_once_index=3)
    drop_client = UsbPerfClient(drop_mock)
    drop_client.perf_enable()
    for i in range(800):  # 25,664 B (~8 chunks)
        drop_mock.record_event(EVT_TOUCH_REPORT, arg0=i, aux=i + 1)
    drop_client.perf_disable()
    recovered_blob, recovered_hdr = drop_client.perf_pull(resume_retries=2)
    assert recovered_hdr is not None and recovered_hdr.count == 800
    assert drop_mock._chunks_dropped == 1
    assert recovered_blob == drop_mock._serialize_perf_blob()

    # 7. End-to-end run_benchmark(profile=5) -> verified .prf1 file with markers 1..5
    bench_mock = MockTdbgTransport(inject_log_chatter=True)
    bench_client = UsbPerfClient(bench_mock)
    with tempfile.TemporaryDirectory(prefix="tb376fc_perf_client_test_") as td:
        out_file = Path(td) / "full_suite.prf1"
        summary = bench_client.run_benchmark(
            "full",
            out_file,
            wait_s=0.0,
            settle_s=0.0,
            sleep_fn=lambda _: None,
        )
        assert summary["profile"] == 5
        assert out_file.exists()
        raw_out = out_file.read_bytes()
        parsed_hdr = PerfHeader.from_bytes(raw_out)
        assert parsed_hdr.count == 30  # 5 scenarios * (START + 4 touch + END)
        starts: list[int] = []
        ends: list[int] = []
        touches = 0
        for idx in range(parsed_hdr.count):
            ev = PerfEvent.from_bytes(raw_out, PERF_HEADER_BYTES + idx * PERF_EVENT_BYTES)
            if ev.event_type == EVT_SCENARIO_MARKER and ev.arg1 == MARKER_START:
                starts.append(ev.arg0)
            elif ev.event_type == EVT_SCENARIO_MARKER and ev.arg1 == MARKER_END:
                ends.append(ev.arg0)
            elif ev.event_type == EVT_TOUCH_REPORT:
                touches += 1
        assert starts == [1, 2, 3, 4, 5] and ends == [1, 2, 3, 4, 5] and touches == 20

    # 8. Pre-run SpringBoard/display readiness gate (cold boot -> stall -> stable -> ready; timeout fail)
    fake_clock = [0.0]

    def _adv(dt: float) -> None:
        fake_clock[0] += dt

    rdy_mock = MockTdbgTransport(
        inject_log_chatter=True,
        emit_dpu_on_reset=4,
        readiness_delay_polls=2,
        readiness_stall_polls=1,
    )
    rdy_client = UsbPerfClient(rdy_mock)
    rdy_res = rdy_client.wait_for_display_ready(
        timeout_s=20.0,
        poll_interval_s=1.0,
        min_flips=2,
        stable_polls=2,
        sleep_fn=_adv,
        monotonic_fn=lambda: fake_clock[0],
    )
    assert rdy_res["ready"] is True
    assert rdy_res["polls"] == 5  # 2 cold (0 flips) + 1 stall (reset) + 2 stable
    assert rdy_res["total_dpu_latches"] >= 8

    # Readiness timeout when display never flips
    stuck_clock = [0.0]
    stuck_mock = MockTdbgTransport(inject_log_chatter=False, emit_dpu_on_reset=0)
    stuck_client = UsbPerfClient(stuck_mock)
    try:
        stuck_client.wait_for_display_ready(
            timeout_s=3.0,
            poll_interval_s=1.0,
            sleep_fn=lambda dt: stuck_clock.__setitem__(0, stuck_clock[0] + dt),
            monotonic_fn=lambda: stuck_clock[0],
        )
        raise AssertionError("Expected readiness gate timeout on 0-flip device")
    except TdbgProtocolError as exc:
        assert "timed out" in str(exc)

    # Frozen-screen [3, 0, 0] MUST reset consecutive_stable = 0 and time out (NEVER ready=True!)
    frozen_clock = [0.0]
    frozen_mock = MockTdbgTransport(
        inject_log_chatter=False,
        readiness_latch_sequence=[3, 0, 0],
    )
    frozen_client = UsbPerfClient(frozen_mock)
    try:
        frozen_client.wait_for_display_ready(
            timeout_s=3.0,
            poll_interval_s=1.0,
            min_flips=2,
            stable_polls=2,
            sleep_fn=lambda dt: frozen_clock.__setitem__(0, frozen_clock[0] + dt),
            monotonic_fn=lambda: frozen_clock[0],
        )
        raise AssertionError("Expected readiness gate timeout on [3, 0, 0] frozen screen")
    except TdbgProtocolError as exc:
        assert "timed out" in str(exc) and "stable_polls=0/2" in str(exc)

    # Recovery after zero-latch stall window: [3, 0, 2, 2] -> ready in 4 polls
    rec_clock = [0.0]
    rec_mock = MockTdbgTransport(
        inject_log_chatter=False,
        readiness_latch_sequence=[3, 0, 2, 2],
    )
    rec_client = UsbPerfClient(rec_mock)
    rec_res = rec_client.wait_for_display_ready(
        timeout_s=10.0,
        poll_interval_s=1.0,
        min_flips=2,
        stable_polls=2,
        sleep_fn=lambda dt: rec_clock.__setitem__(0, rec_clock[0] + dt),
        monotonic_fn=lambda: rec_clock[0],
    )
    assert rec_res["ready"] is True and rec_res["polls"] == 4 and rec_res["total_dpu_latches"] == 7

    # 9. --require-userspace-events gate (fails without userspace events, passes with them)
    with tempfile.TemporaryDirectory(prefix="tb376fc_ue_gate_") as td:
        tdir = Path(td)
        no_ue_client = UsbPerfClient(MockTdbgTransport(emit_rich_swipe_trace=True, emit_userspace_events=False))
        try:
            no_ue_client.run_benchmark(
                "full",
                tdir / "no_ue.prf1",
                wait_s=0.0,
                settle_s=0.0,
                require_userspace_events=True,
                sleep_fn=lambda _: None,
            )
            raise AssertionError("Expected failure when required userspace events are absent")
        except TdbgProtocolError as exc:
            assert "HID_DISPATCH" in str(exc) and "RENDER_PASS_STATS" in str(exc)

        ue_client = UsbPerfClient(MockTdbgTransport(emit_rich_swipe_trace=True, emit_userspace_events=True))
        ue_res = ue_client.run_benchmark(
            "full",
            tdir / "with_ue.prf1",
            wait_s=0.0,
            settle_s=0.0,
            require_userspace_events=True,
            sleep_fn=lambda _: None,
        )
        assert ue_res["userspace_check"]["ok"] is True
        assert ue_res["user_event_counts"]["RENDER_PASS_STATS"] > 0
        assert ue_res["thermal"]["samples"] >= 1

    # 10. Sustained --soak-minutes runner recording per-run thermal/OPP/validity stats
    soak_clock = [0.0]

    def _soak_sleep(dt: float) -> None:
        soak_clock[0] += dt

    soak_mock = MockTdbgTransport(
        inject_log_chatter=True,
        emit_dpu_on_reset=4,
        readiness_delay_polls=1,
        emit_rich_swipe_trace=True,
        emit_userspace_events=True,
    )
    soak_client = UsbPerfClient(soak_mock)
    with tempfile.TemporaryDirectory(prefix="tb376fc_soak_test_") as td:
        soak_dir = Path(td) / "soak"
        manifest = soak_client.run_soak(
            "full",
            soak_dir,
            soak_minutes=0.5,  # 30s virtual soak
            cooldown_s=5.0,
            wait_s=10.0,
            settle_s=0.5,
            wait_ready=True,
            ready_poll_s=1.0,
            require_userspace_events=True,
            sleep_fn=_soak_sleep,
            monotonic_fn=lambda: soak_clock[0],
        )
        assert manifest["runs_completed"] == 2
        assert manifest["all_valid"] is True
        assert manifest["all_userspace_ok"] is True
        assert manifest["readiness"]["ready"] is True
        assert manifest["thermal_summary"]["cpu_c_peak"] is not None
        assert manifest["opp_summary"]["gpu_opp_avg_across_runs"] == 10.0
        assert (soak_dir / "soak_manifest.json").exists()
        assert (soak_dir / "soak_report.md").exists()
        assert (soak_dir / "run_01.summary.json").exists()
        assert (soak_dir / "run_02.summary.json").exists()

    print(
        "[PASS] usb_perf_client.py --self-test: 10/10 checks passed "
        "(TDBG codec/CRC, 0x81/0x82/0x86/0x8A/0x8E/0x8F, 70 KiB chunk pull, "
        "gap-recovery resume, readiness gate, userspace-events gate, sustained soak)"
    )
    return 0


# =============================================================================
# CLI Entrypoint
# =============================================================================
def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="TB376FC TDBG v1 USB Performance Trace & Benchmark Client"
    )
    p.add_argument(
        "--self-test",
        action="store_true",
        help="Run strictly offline mock-transport verification suite (zero USB access)",
    )
    p.add_argument(
        "--transport",
        choices=("auto", "pyusb", "usbfs"),
        default="auto",
        help="USB backend for live hardware commands (default: auto)",
    )
    p.add_argument("--dev-path", default=None, help="Explicit /dev/bus/usb/BBB/DDD path for usbfs")
    p.add_argument("--json", action="store_true", help="Emit machine-readable JSON output")

    sub = p.add_subparsers(dest="cmd")
    sub.add_parser("ping", help="Send CMD_PING (0x81)")
    sub.add_parser("status", help="Query CMD_STATUS (0x82)")
    sub.add_parser("header", help="Query 64B PerfTrace header via CMD_PERF_CTRL PRF0 (0x8E)")
    sub.add_parser("enable", help="Enable PerfTrace capture via CMD_PERF_CTRL PRFE (0x8E)")
    sub.add_parser("disable", help="Disable PerfTrace capture via CMD_PERF_CTRL PRFD (0x8E)")
    sub.add_parser("reset", help="Reset PerfTrace ring via CMD_PERF_CTRL PRFR (0x8E)")

    p_pull = sub.add_parser("pull", help="Pull .prf1 trace via CMD_PERF_PULL PRFP (0x8F)")
    p_pull.add_argument("-o", "--output", required=True, help="Output .prf1 file path")
    p_pull.add_argument("--offset", type=int, default=0, help="Resume byte offset (default: 0)")
    p_pull.add_argument("--timeout-s", type=float, default=30.0, help="Pull timeout in seconds")
    p_pull.add_argument(
        "--require-userspace-events",
        action="store_true",
        help="Fail non-zero if pulled trace is missing required userspace PRF1 instrumentation events",
    )
    p_pull.add_argument(
        "--userspace-events",
        default=None,
        help="Comma-separated list of userspace PRF1 events to require (default: HID_DISPATCH,METAL_COMMIT,M2V_ENCODE_DONE,RENDER_PASS_STATS)",
    )

    p_rdy = sub.add_parser(
        "wait-ready",
        help="Wait until SpringBoard/DPU shows live flip progress and post-boot stability",
    )
    p_rdy.add_argument("--timeout-s", type=float, default=60.0, help="Readiness timeout in seconds (default: 60)")
    p_rdy.add_argument("--poll-s", type=float, default=1.0, help="Probe window seconds (default: 1.0)")
    p_rdy.add_argument("--min-flips", type=int, default=2, help="Minimum live DPU flips/latches required (default: 2)")
    p_rdy.add_argument("--stable-polls", type=int, default=2, help="Consecutive stall-free polls required (default: 2)")
    p_rdy.add_argument("--max-stall-ms", type=float, default=500.0, help="Max allowed latch gap during stability check (default: 500ms)")
    p_rdy.add_argument(
        "--allow-flip-only",
        action="store_true",
        default=False,
        help="Allow DPU_FLIP_SUBMIT-only windows to satisfy readiness when DPU_LATCH is absent (diagnostic only)",
    )

    p_swipe = sub.add_parser("swipe", help="Trigger CMD_SWIPE (0x86) gesture profile 1..15")
    p_swipe.add_argument(
        "profile",
        help="Profile number (1..15) or name (full, pure, home_swipe, control_center, "
        "today_view, multitask_switch, vertical_scroll, pinch_pan)",
    )

    sub.add_parser("pwrkey", help="Send CMD_PWRKEY (0x8A KEY1) 120 ms synthetic power key")

    p_bench = sub.add_parser(
        "bench",
        help="Run enable -> reset -> swipe -> wait -> disable -> pull (single run or --soak-minutes)",
    )
    p_bench.add_argument("profile", help="Benchmark profile number (5, 6, 10..15) or scenario name")
    p_bench.add_argument("-o", "--output", required=True, help="Output .prf1 trace path (or output directory for --soak-minutes)")
    p_bench.add_argument("--wait-s", type=float, default=None, help="Override gesture wait seconds")
    p_bench.add_argument("--settle-s", type=float, default=0.5, help="Post-gesture settle seconds")
    p_bench.add_argument("--no-reset", action="store_true", help="Do not reset ring before swipe")
    p_bench.add_argument("--keep-enabled", action="store_true", help="Keep PerfTrace enabled after pull")
    p_bench.add_argument(
        "--wait-ready",
        action="store_true",
        help="Run pre-run SpringBoard/display readiness gate before Run 1",
    )
    p_bench.add_argument(
        "--no-wait-ready",
        action="store_true",
        help="Skip pre-run readiness gate in --soak-minutes mode",
    )
    p_bench.add_argument("--ready-timeout-s", type=float, default=60.0, help="Readiness gate timeout seconds (default: 60)")
    p_bench.add_argument("--ready-poll-s", type=float, default=1.0, help="Readiness probe window seconds (default: 1.0)")
    p_bench.add_argument("--ready-min-flips", type=int, default=2, help="Minimum DPU flips for readiness (default: 2)")
    p_bench.add_argument("--ready-stable-polls", type=int, default=2, help="Consecutive stable polls for readiness (default: 2)")
    p_bench.add_argument(
        "--require-userspace-events",
        action="store_true",
        help="Fail non-zero if captured trace lacks required userspace PRF1 events",
    )
    p_bench.add_argument(
        "--userspace-events",
        default=None,
        help="Comma-separated list of userspace PRF1 events to require",
    )
    p_bench.add_argument(
        "--soak-minutes",
        type=float,
        default=None,
        help="Run sustained soak for N minutes (e.g. 15..30), recording per-run thermal/OPP/validity stats into -o directory",
    )
    p_bench.add_argument(
        "--soak-cooldown-s",
        type=float,
        default=5.0,
        help="Cooldown seconds between soak runs (default: 5.0)",
    )
    p_bench.add_argument(
        "--max-runs",
        type=int,
        default=None,
        help="Optional upper bound on soak run count",
    )
    p_bench.add_argument(
        "--min-frames",
        type=int,
        default=10,
        help="Minimum overall active frame count per soak run for VALID status (default: 10)",
    )
    return p


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    if args.self_test:
        return run_self_test()
    if not args.cmd:
        parser.print_help()
        return 2

    exit_code = 0
    with open_live_transport(args.transport, dev_path=args.dev_path) as tp:
        client = UsbPerfClient(tp)
        result: object
        if args.cmd == "ping":
            echo = client.ping(b"TB376FC")
            result = {"pong": echo.decode("ascii", errors="replace")}
        elif args.cmd == "status":
            result = client.status().to_dict()
        elif args.cmd == "header":
            result = client.perf_header().to_dict()
        elif args.cmd == "enable":
            result = client.perf_enable().to_dict()
        elif args.cmd == "disable":
            result = client.perf_disable().to_dict()
        elif args.cmd == "reset":
            result = client.perf_reset().to_dict()
        elif args.cmd == "wait-ready":
            result = client.wait_for_display_ready(
                timeout_s=args.timeout_s,
                poll_interval_s=args.poll_s,
                min_flips=args.min_flips,
                stable_polls=args.stable_polls,
                max_stall_ms=args.max_stall_ms,
                require_dpu_latch=not args.allow_flip_only,
            )
        elif args.cmd == "pull":
            blob, hdr = client.perf_pull(start_offset=args.offset, timeout_s=args.timeout_s)
            out_path = Path(args.output)
            out_path.parent.mkdir(parents=True, exist_ok=True)
            out_path.write_bytes(blob)
            ue_check: Optional[dict[str, Any]] = None
            if args.offset == 0:
                info = inspect_prf1_blob(blob)
                req_evts = parse_required_userspace_spec(args.userspace_events)
                ue_check = check_userspace_events(info["user_event_counts"], required_events=req_evts)
                if args.require_userspace_events and not ue_check["ok"]:
                    raise TdbgProtocolError(
                        f"Required userspace PRF1 events missing in {out_path.name}: "
                        f"{', '.join(ue_check['missing'])} (observed={ue_check['counts']})"
                    )
            result = {
                "output": str(out_path),
                "bytes": len(blob),
                "offset": args.offset,
                "header": hdr.to_dict() if hdr is not None else None,
                "userspace_check": ue_check,
            }
        elif args.cmd == "swipe":
            prof = client.swipe(args.profile)
            result = {"profile": prof, "ok": True}
        elif args.cmd == "pwrkey":
            client.pwrkey()
            result = {"pwrkey": "OKKY"}
        elif args.cmd == "bench":
            req_evts = parse_required_userspace_spec(args.userspace_events)
            if args.soak_minutes is not None:
                do_wait_ready = (not args.no_wait_ready) or args.wait_ready
                soak_res = client.run_soak(
                    args.profile,
                    Path(args.output),
                    soak_minutes=args.soak_minutes,
                    cooldown_s=args.soak_cooldown_s,
                    wait_s=args.wait_s,
                    settle_s=args.settle_s,
                    wait_ready=do_wait_ready,
                    ready_timeout_s=args.ready_timeout_s,
                    ready_poll_s=args.ready_poll_s,
                    ready_min_flips=args.ready_min_flips,
                    ready_stable_polls=args.ready_stable_polls,
                    require_userspace_events=args.require_userspace_events,
                    required_userspace_events=req_evts,
                    min_frames=args.min_frames,
                    max_runs=args.max_runs,
                )
                result = soak_res
                if (
                    not soak_res["all_valid"]
                    or soak_res["any_panic"]
                    or (args.require_userspace_events and not soak_res["all_userspace_ok"])
                ):
                    exit_code = 1
            else:
                result = client.run_benchmark(
                    args.profile,
                    Path(args.output),
                    wait_s=args.wait_s,
                    settle_s=args.settle_s,
                    reset_before=not args.no_reset,
                    disable_after=not args.keep_enabled,
                    wait_ready=args.wait_ready,
                    ready_timeout_s=args.ready_timeout_s,
                    ready_poll_s=args.ready_poll_s,
                    ready_min_flips=args.ready_min_flips,
                    ready_stable_polls=args.ready_stable_polls,
                    require_userspace_events=args.require_userspace_events,
                    required_userspace_events=req_evts,
                )
        else:
            parser.error(f"Unknown command: {args.cmd}")
            return 2

    if args.json:
        print(json.dumps(result, indent=2, sort_keys=True))
    else:
        print(json.dumps(result, sort_keys=True))
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
