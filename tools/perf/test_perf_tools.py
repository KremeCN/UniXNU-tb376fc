#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Unit tests for TB376FC PerfTrace analyzer, A/B comparator, and USB perf client.

Strictly offline — touches zero USB devices, zero hardware, and zero external files.
Covers:
  - Zero-frame / hung trace validity gating in analyze_perf_trace.py & compare_ab_runs.py
  - Invalid baseline fail-loud rejection & INVALID ranking strictly below REGRESSION
  - Active-touch >500ms freeze preservation in Raw + Active-Gesture vs quiet idle exclusion
  - Userspace PRF1 event parsing, N/A Markdown rendering when sample count == 0,
    RENDER_PASS_STATS (GMEM/SYSMEM/draws/tiles/GMEM bytes/top RT dims), and stall
    root-cause attribution (METAL_WUS_SYNC_WAIT, M2V_ENCODE_CPU, HID_TO_METAL_CPU,
    UNINSTRUMENTED_USERSPACE_GAP)
  - Pre-run SpringBoard/display readiness gate, --require-userspace-events gate,
    kernel thermal log parsing, and sustained --soak-minutes runner
"""
from __future__ import annotations

import contextlib
import io
import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest

sys.dont_write_bytecode = True

PERF_DIR = Path(__file__).resolve().parent
if str(PERF_DIR) not in sys.path:
    sys.path.insert(0, str(PERF_DIR))

import analyze_perf_trace as apt  # noqa: E402
import compare_ab_runs as cab  # noqa: E402
import usb_perf_client as upc  # noqa: E402


TB_HZ = 24_000_000
GPU_HZ = 19_200_000


def _ms_to_tb(ms: float) -> int:
    return int(round(ms * TB_HZ / 1000.0))


def _ms_to_gpu(ms: float) -> int:
    return int(round(ms * GPU_HZ / 1000.0))


def _pack_prf1(events: list[tuple[int, int, int, int, int, int, int]]) -> bytes:
    hdr = apt.PRF1_HEADER_STRUCT.pack(
        apt.PRF1_MAGIC,
        apt.PRF1_VERSION,
        apt.PRF1_HEADER_BYTES,
        apt.PRF1_EVENT_BYTES,
        TB_HZ,
        GPU_HZ,
        65536,
        len(events),
        len(events),
        0,
        0,
        apt.HDR_FLAG_ALLOCATED,
        0,
    )
    body = b"".join(apt.PRF1_EVENT_STRUCT.pack(*ev) for ev in events)
    return hdr + body


def _touch_arg1(active: int, status: int) -> int:
    return (1 << 24) | ((active & 0xFF) << 16) | ((status & 0xFF) << 8)


def _emit_simple_frame(
    ev_list: list[tuple[int, int, int, int, int, int, int]],
    *,
    t_start_ms: float,
    dt_ms: float,
    fence: int,
    swap: int,
    gpu_ms: float = 2.5,
    qwait_ms: float = 0.2,
    latch_ms: float = 1.0,
    emit_userspace: bool = False,
    wus_ms: float = 0.0,
    m2v_ms: float = 0.6,
    m2v_split_v2: bool = True,
    m2v_caller_cpu_ms: float = 0.2,
    m2v_queue_wait_ms: float = 0.1,
    m2v_commit_wall_ms: float = 0.7,
    m2v_cb_lifetime_ms: float = 1.5,
    hid_to_metal_ms: float = 0.2,
    emit_hid: bool = False,
    rp_flags: int = apt.RP_FLAG_GMEM | apt.RP_FLAG_STORE,
    rp_dims: tuple[int, int] = (3504, 2190),
    rp_draws: int = 16,
    rp_tiles: int = 96,
    rp_gmem_bytes: int = 2_000_000,
) -> float:
    t_end = t_start_ms + dt_ms
    if emit_userspace:
        if emit_hid:
            ev_list.append((_ms_to_tb(t_start_ms + 0.5), 0, apt.EVT_HID_DISPATCH, 0, swap, 0, _ms_to_tb(0.1)))
        t_commit = t_start_ms + 0.5 + hid_to_metal_ms
        if m2v_split_v2:
            ev_list.append((
                _ms_to_tb(t_commit),
                200,
                apt.EVT_METAL_COMMIT,
                apt.M2V_FLAG_COMPOSITOR,
                swap,
                0x100,
                1 | (fence << 32),
            ))
            if wus_ms > 0.0:
                ev_list.append((
                    _ms_to_tb(t_commit + 0.2 + wus_ms),
                    200,
                    apt.EVT_METAL_WUS_WAIT,
                    apt.M2V_FLAG_COMPOSITOR,
                    1 | ((swap & 0xFFFF) << 16),
                    int(wus_ms * 1000),
                    _ms_to_tb(wus_ms),
                ))
            if m2v_ms > 0.0:
                caller_ms = min(m2v_caller_cpu_ms, m2v_ms)
                enc_ms = max(0.0, m2v_ms - caller_ms)
                ev_list.append((
                    _ms_to_tb(t_commit + 0.3 + m2v_ms),
                    200,
                    apt.EVT_M2V_ENCODE_DONE,
                    apt.M2V_FLAG_SPLIT_V2 | apt.M2V_FLAG_COMPOSITOR,
                    swap,
                    fence,
                    int(round(enc_ms * 1000)) | (int(round(caller_ms * 1000)) << 32),
                ))
                ev_list.append((
                    _ms_to_tb(t_commit + 0.3 + m2v_ms),
                    200,
                    apt.EVT_METAL_CPU_DETAIL,
                    apt.M2V_FLAG_SPLIT_V2 | apt.M2V_FLAG_COMPOSITOR,
                    swap,
                    int(round(m2v_cb_lifetime_ms * 1000)),
                    int(round(m2v_queue_wait_ms * 1000)) | (int(round(m2v_commit_wall_ms * 1000)) << 32),
                ))
        else:
            ev_list.append((_ms_to_tb(t_commit), 200, apt.EVT_METAL_COMMIT, 2, swap, 0x100, 1))
            if wus_ms > 0.0:
                ev_list.append((_ms_to_tb(t_commit + 0.2 + wus_ms), 200, apt.EVT_METAL_WUS_WAIT, 2, 1, int(wus_ms * 1000), _ms_to_tb(wus_ms)))
            if m2v_ms > 0.0:
                ev_list.append((_ms_to_tb(t_commit + 0.3 + m2v_ms), 200, apt.EVT_M2V_ENCODE_DONE, 2, swap, int(m2v_ms * 1000), _ms_to_tb(m2v_ms)))
        ev_list.append((
            _ms_to_tb(t_end - 0.3),
            200,
            apt.EVT_RENDER_PASS_STATS,
            rp_flags,
            (rp_dims[0] << 16) | rp_dims[1],
            0,
            rp_draws | (rp_tiles << 16) | (rp_gmem_bytes << 32),
        ))
    t_gpu_done = t_end - latch_ms
    t_rb = max(t_start_ms + 0.2, t_gpu_done - gpu_ms - qwait_ms)
    ev_list.append((_ms_to_tb(t_rb - 0.05), 200, apt.EVT_KMD_SUBMIT_ENTER, 0x103, 1 | (1 << 16), 1, 1))
    ev_list.append((_ms_to_tb(t_rb), 200, apt.EVT_KMD_RB_WRITE, 0x103, fence, 1 | (10 << 16), 128 << 32))
    ev_list.append((_ms_to_tb(t_gpu_done), 0, apt.EVT_FENCE_IRQ, apt.FLAG_IRQ_CTX | 1, fence, 50, _ms_to_tb(0.05)))
    ev_list.append((_ms_to_tb(t_gpu_done + 10.0), 200, apt.EVT_GPU_EXEC_SPAN, apt.FLAG_GPU_CLK | 0x103, fence, int(gpu_ms * 1000), _ms_to_gpu(gpu_ms)))
    ev_list.append((_ms_to_tb(t_gpu_done), 0, apt.EVT_DPU_FLIP_SUBMIT, 0x2001, swap, fence, 200))
    ev_list.append((_ms_to_tb(t_end), 0, apt.EVT_DPU_LATCH, 1, swap, swap, int(latch_ms * 1000)))
    return t_end


class TestTraceValidityAndComparator(unittest.TestCase):
    def test_zero_frame_cpu_only_trace_is_invalid(self) -> None:
        ev_list: list[tuple[int, int, int, int, int, int, int]] = []
        for i in range(20):
            ev_list.append((_ms_to_tb(100.0 + i * 500.0), 0, apt.EVT_CPU_FREQ_CHANGE, 0, i & 3, 2400, 0))
        ev_list.append((_ms_to_tb(250.0), 0, apt.EVT_TOUCH_REPORT, 0, (100 << 16) | 100, _touch_arg1(1, 1), 1))

        hdr, evs = apt.parse_prf1_bytes(_pack_prf1(ev_list))
        summary, frames, _ = apt.analyze_trace(hdr, evs)

        self.assertEqual(len(frames), 0)
        self.assertEqual(summary["header"]["frame_source"], "NONE")
        val = summary["validity"]
        self.assertFalse(val["valid"])
        self.assertEqual(val["status"], "INVALID")
        self.assertEqual(val["frame_count"], 0)
        self.assertEqual(val["active_duration_s"], 0.0)
        self.assertGreaterEqual(len(val["invalid_reasons"]), 3)
        self.assertTrue(any("frame_source=NONE" in r for r in val["invalid_reasons"]))
        self.assertEqual(
            val["user_event_counts"],
            {
                "HID_DISPATCH": 0,
                "METAL_COMMIT": 0,
                "METAL_WUS_WAIT": 0,
                "M2V_ENCODE_DONE": 0,
                "RENDER_PASS_STATS": 0,
            },
        )
        md = apt.render_markdown(summary)
        self.assertIn("**INVALID**", md)
        self.assertIn("FPS avg=N/A", md)

    def test_below_min_frames_and_zero_frame_scenario_window_invalid(self) -> None:
        ev_list: list[tuple[int, int, int, int, int, int, int]] = []
        t = 100.0
        ev_list.append((_ms_to_tb(t), 0, apt.EVT_SCENARIO_MARKER, 0, 1, apt.SCENARIO_PHASE_START, 0))
        t += 5.0
        for i in range(6):  # 5 intervals < default min_frames=10
            t = _emit_simple_frame(ev_list, t_start_ms=t, dt_ms=8.33, fence=i + 1, swap=i + 1)
        ev_list.append((_ms_to_tb(t + 2.0), 0, apt.EVT_SCENARIO_MARKER, 0, 1, apt.SCENARIO_PHASE_STOP, 0))

        hdr, evs = apt.parse_prf1_bytes(_pack_prf1(ev_list))
        s_def, _, _ = apt.analyze_trace(hdr, evs)
        self.assertFalse(s_def["validity"]["valid"])
        self.assertTrue(any("min_frames=10" in r for r in s_def["validity"]["invalid_reasons"]))

        s_low, _, _ = apt.analyze_trace(hdr, evs, min_frames=5)
        self.assertTrue(s_low["validity"]["valid"])

        # Add a second started scenario window that produces 0 frames -> INVALID
        ev_list.append((_ms_to_tb(t + 100.0), 0, apt.EVT_SCENARIO_MARKER, 0, 5, apt.SCENARIO_PHASE_START, 0))
        ev_list.append((_ms_to_tb(t + 2000.0), 0, apt.EVT_SCENARIO_MARKER, 0, 5, apt.SCENARIO_PHASE_STOP, 0))
        hdr2, evs2 = apt.parse_prf1_bytes(_pack_prf1(ev_list))
        s_miss, _, _ = apt.analyze_trace(hdr2, evs2, min_frames=5)
        self.assertFalse(s_miss["validity"]["valid"])
        self.assertEqual(s_miss["validity"]["missing_scenarios"], ["VERTICAL_SCROLL"])

    def test_compare_ab_hung_partial_missing_and_invalid_baseline(self) -> None:
        base_doc = cab._make_synthetic_summary(
            fps_avg=112.0, fps_1pct=72.0, p50=8.35, p95=11.4, p99=14.8, p99_9=21.5,
            jank8_pct=6.5, jank16_pct=0.8, jank16_cnt=11, wus_p99=4.8, dpu_p99=3.2, gpu_p99=5.4,
        )
        reg_doc = cab._make_synthetic_summary(
            fps_avg=100.0, fps_1pct=55.0, p50=8.6, p95=14.0, p99=17.5, p99_9=26.0,
            jank8_pct=12.0, jank16_pct=2.0, jank16_cnt=28, wus_p99=6.0, dpu_p99=4.5, gpu_p99=6.5,
        )
        # Legacy-style hung summary (no 'validity' key, frame_source="FENCE_IRQ" but 0 frames)
        legacy_hung = {
            "schema_version": 1,
            "header": {"event_count": 109, "total_written": 109, "dropped": 0, "wrapped": False, "frame_source": "FENCE_IRQ", "active_duration_s": 0.0, "idle_excluded_s": 0.0},
            "overall": {
                "scenario_id": 0, "scenario_name": "OVERALL", "duration_s": 0.0, "idle_excluded_s": 0.0,
                "frame_count": 0, "fps_avg": 0.0, "fps_1pct_low": 0.0,
                "frame_time_ms": {k: 0.0 for k in cab.FRAME_TIME_KEYS},
                "jank_counts": {k: 0 for k in cab.JANK_KEYS},
                "jank_pct": {k: 0.0 for k in cab.JANK_KEYS},
                "stage_latencies_ms": {}, "stall_causes": {},
            },
            "scenarios": {},
        }
        missing_sc_doc = json.loads(json.dumps(base_doc))
        del missing_sc_doc["scenarios"]["VERTICAL_SCROLL"]

        report = cab.compare_variants(
            {
                "BASE": [("b1.json", base_doc), ("b2.json", base_doc)],
                "REGR": [("r1.json", reg_doc), ("r2.json", reg_doc)],
                "HUNG": [("h1.json", legacy_hung), ("h2.json", legacy_hung)],
                "PARTIAL": [("p1.json", base_doc), ("p2.json", legacy_hung)],
                "MISS_SC": [("m1.json", missing_sc_doc), ("m2.json", missing_sc_doc)],
            },
            baseline_name="BASE",
        )
        self.assertTrue(report["any_invalid"])
        self.assertTrue(report["any_regression"])
        for inv_name in ("HUNG", "PARTIAL", "MISS_SC"):
            vd = report["variants"][inv_name]
            self.assertEqual(vd["verdict"], "INVALID")
            self.assertEqual(vd["overall_deltas"], {})
            self.assertEqual(vd["scenario_deltas"], {})
            # Strictly ranked below REGRESSION
            self.assertGreater(report["ranking"].index(inv_name), report["ranking"].index("REGR"))

        self.assertEqual(report["variants"]["PARTIAL"]["valid_run_count"], 1)
        self.assertEqual(report["variants"]["PARTIAL"]["invalid_run_count"], 1)

        md = cab.render_markdown(report)
        for inv_name in ("HUNG", "PARTIAL", "MISS_SC"):
            rows = [ln for ln in md.splitlines() if ln.startswith(f"| `{inv_name}` |")]
            self.assertTrue(rows)
            self.assertTrue(all("-100.0%" not in ln for ln in rows), rows)

        # Invalid baseline MUST raise InvalidBaselineError and fail CLI loudly
        with self.assertRaises(cab.InvalidBaselineError):
            cab.compare_variants(
                {"HUNG": [("h1.json", legacy_hung)], "OK": [("ok.json", base_doc)]},
                baseline_name="HUNG",
            )

        with tempfile.TemporaryDirectory(prefix="tb376fc-test-ab-") as td:
            tdir = Path(td)
            (tdir / "base.json").write_text(json.dumps(base_doc), encoding="utf-8")
            (tdir / "hung.json").write_text(json.dumps(legacy_hung), encoding="utf-8")
            rc_fail = cab.main([
                "--variant", f"BASE={tdir / 'base.json'}",
                "--variant", f"HUNG={tdir / 'hung.json'}",
                "--baseline", "BASE",
                "--fail-on-regression",
                "--quiet",
            ])
            self.assertEqual(rc_fail, 1)

            err_buf = io.StringIO()
            with contextlib.redirect_stderr(err_buf):
                rc_bad_base = cab.main([
                    "--variant", f"HUNG={tdir / 'hung.json'}",
                    "--variant", f"BASE={tdir / 'base.json'}",
                    "--baseline", "HUNG",
                    "--quiet",
                ])
            self.assertEqual(rc_bad_base, 1)
            self.assertIn("INVALID", err_buf.getvalue())


class TestActiveFreezeAndUserspaceAttribution(unittest.TestCase):
    def test_active_touch_freeze_kept_and_quiet_idle_excluded(self) -> None:
        ev_list: list[tuple[int, int, int, int, int, int, int]] = []
        t = 100.0
        fence = 1
        swap = 1
        ev_list.append((_ms_to_tb(t), 0, apt.EVT_SCENARIO_MARKER, 0, 1, apt.SCENARIO_PHASE_START, 0))
        t += 5.0

        # 1. Start active finger swipe (frames 0..9)
        ev_list.append((_ms_to_tb(t + 0.5), 0, apt.EVT_TOUCH_REPORT, 0, 1, _touch_arg1(1, 1), 1))
        for i in range(10):
            if i > 0:
                ev_list.append((_ms_to_tb(t + 0.5), 0, apt.EVT_TOUCH_REPORT, 0, i + 1, _touch_arg1(1, 2), i + 1))
            t = _emit_simple_frame(ev_list, t_start_ms=t, dt_ms=8.33, fence=fence, swap=swap)
            fence += 1
            swap += 1

        # 2. Active-touch 750ms freeze (finger moving continuously during freeze)
        for k in range(1, 70):
            ev_list.append((_ms_to_tb(t + k * 8.33), 0, apt.EVT_TOUCH_REPORT, 0, k, _touch_arg1(1, 2), 100 + k))
        t = _emit_simple_frame(ev_list, t_start_ms=t, dt_ms=750.0, fence=fence, swap=swap)
        fence += 1
        swap += 1

        # 3. Active-touch 910ms freeze where finger moves for 700ms then lifts 210ms before latch recovery
        for k in range(1, 60):
            ev_list.append((_ms_to_tb(t + k * 10.0), 0, apt.EVT_TOUCH_REPORT, 0, k, _touch_arg1(1, 2), 200 + k))
        ev_list.append((_ms_to_tb(t + 700.0), 0, apt.EVT_TOUCH_REPORT, 0, 0, _touch_arg1(0, 3), 299))
        t = _emit_simple_frame(ev_list, t_start_ms=t, dt_ms=910.0, fence=fence, swap=swap)
        fence += 1
        swap += 1

        # 4. Held stationary finger freeze (finger DOWN, 0 move reports during 650ms gap)
        ev_list.append((_ms_to_tb(t + 1.0), 0, apt.EVT_TOUCH_REPORT, 0, 1, _touch_arg1(1, 1), 300))
        t = _emit_simple_frame(ev_list, t_start_ms=t, dt_ms=8.33, fence=fence, swap=swap)
        fence += 1
        swap += 1
        t = _emit_simple_frame(ev_list, t_start_ms=t, dt_ms=650.0, fence=fence, swap=swap)
        fence += 1
        swap += 1

        # 5. Clean finger lift + 2500ms genuinely quiet idle gap -> MUST be excluded as idle!
        ev_list.append((_ms_to_tb(t + 0.5), 0, apt.EVT_TOUCH_REPORT, 0, 0, _touch_arg1(0, 3), 301))
        t += 2500.0
        t = _emit_simple_frame(ev_list, t_start_ms=t, dt_ms=8.33, fence=fence, swap=swap)
        fence += 1
        swap += 1
        for i in range(5):
            t = _emit_simple_frame(ev_list, t_start_ms=t, dt_ms=8.33, fence=fence, swap=swap)
            fence += 1
            swap += 1

        ev_list.append((_ms_to_tb(t + 2.0), 0, apt.EVT_SCENARIO_MARKER, 0, 1, apt.SCENARIO_PHASE_STOP, 0))

        hdr, evs = apt.parse_prf1_bytes(_pack_prf1(ev_list))
        summary, frames, _ = apt.analyze_trace(hdr, evs)

        self.assertTrue(summary["validity"]["valid"])
        self.assertEqual(summary["validity"]["active_freeze_count"], 3)
        self.assertEqual(summary["overall"]["active_freeze_count"], 3)
        hs = summary["scenarios"]["HOME_SWIPE"]
        self.assertEqual(hs["active_freeze_count"], 3)
        # Quiet 2500ms pause excluded, none of the 3 active freezes excluded!
        self.assertGreaterEqual(hs["idle_excluded_s"], 2.4)
        self.assertLess(hs["idle_excluded_s"], 2.7)
        # All 3 freezes present in BOTH Raw and Active-Gesture distributions!
        self.assertGreaterEqual(hs["frame_time_ms"]["max"], 909.0)
        self.assertGreaterEqual(hs["active_gesture"]["frame_time_ms"]["max"], 909.0)
        freeze_frames = [f for f in frames if f.active_freeze]
        self.assertEqual(len(freeze_frames), 3)
        self.assertTrue(all(f.active_gesture for f in freeze_frames))
        self.assertTrue(all(f.active_touch for f in freeze_frames))

    def test_zero_userspace_events_na_and_uninstrumented_gap(self) -> None:
        ev_list: list[tuple[int, int, int, int, int, int, int]] = []
        t = 100.0
        ev_list.append((_ms_to_tb(t), 0, apt.EVT_SCENARIO_MARKER, 0, 1, apt.SCENARIO_PHASE_START, 0))
        t += 5.0
        for i in range(15):
            dt = 38.0 if i == 7 else 8.33
            t = _emit_simple_frame(
                ev_list, t_start_ms=t, dt_ms=dt, fence=i + 1, swap=i + 1,
                gpu_ms=2.5, qwait_ms=0.2, latch_ms=1.5, emit_userspace=False,
            )
        ev_list.append((_ms_to_tb(t + 2.0), 0, apt.EVT_SCENARIO_MARKER, 0, 1, apt.SCENARIO_PHASE_STOP, 0))

        hdr, evs = apt.parse_prf1_bytes(_pack_prf1(ev_list))
        summary, _, _ = apt.analyze_trace(hdr, evs)
        self.assertEqual(summary["overall"]["stall_causes"].get("UNINSTRUMENTED_USERSPACE_GAP"), 1)
        self.assertNotIn("CPU_ENCODE_OR_APP_BOUND", summary["overall"]["stall_causes"])

        md = apt.render_markdown(summary)
        self.assertIn("N/A (0 `RENDER_PASS_STATS` events captured)", md)
        hs_line = [ln for ln in md.splitlines() if ln.startswith("| HOME_SWIPE |")]
        self.assertTrue(hs_line)
        self.assertIn("| N/A | N/A |", hs_line[0])

    def test_instrumented_userspace_stalls_and_render_pass_summary(self) -> None:
        ev_list: list[tuple[int, int, int, int, int, int, int]] = []
        t = 100.0
        ev_list.append((_ms_to_tb(t), 0, apt.EVT_SCENARIO_MARKER, 0, 2, apt.SCENARIO_PHASE_START, 0))
        t += 5.0
        for i in range(16):
            kw: dict[str, object] = {
                "dt_ms": 8.33,
                "gpu_ms": 2.5,
                "qwait_ms": 0.2,
                "latch_ms": 1.0,
                "emit_userspace": True,
                "emit_hid": True,
                "rp_flags": apt.RP_FLAG_GMEM | apt.RP_FLAG_LOAD | apt.RP_FLAG_STORE,
                "rp_dims": (3504, 2190),
                "rp_draws": 20,
                "rp_tiles": 120,
                "rp_gmem_bytes": 2_097_152,
            }
            if i == 3:
                kw.update({"dt_ms": 40.0, "wus_ms": 22.0})
            elif i == 6:
                kw.update({"dt_ms": 34.0, "m2v_ms": 15.0})
            elif i == 9:
                kw.update({"dt_ms": 36.0, "hid_to_metal_ms": 18.0})
            elif i == 12:
                kw.update({"dt_ms": 42.0, "rp_flags": apt.RP_FLAG_SYSMEM | apt.RP_FLAG_STORE, "rp_dims": (876, 548), "rp_draws": 5, "rp_tiles": 16, "rp_gmem_bytes": 0})
            t = _emit_simple_frame(ev_list, t_start_ms=t, fence=i + 1, swap=i + 1, **kw)  # type: ignore[arg-type]
        ev_list.append((_ms_to_tb(t + 2.0), 0, apt.EVT_SCENARIO_MARKER, 0, 2, apt.SCENARIO_PHASE_STOP, 0))

        hdr, evs = apt.parse_prf1_bytes(_pack_prf1(ev_list))
        summary, _, _ = apt.analyze_trace(hdr, evs)
        causes = summary["overall"]["stall_causes"]
        self.assertEqual(causes.get("METAL_WUS_SYNC_WAIT"), 1, causes)
        self.assertEqual(causes.get("M2V_ENCODE_CPU"), 1, causes)
        self.assertEqual(causes.get("HID_TO_METAL_CPU"), 1, causes)
        self.assertEqual(causes.get("CPU_ENCODE_OR_APP_BOUND"), 1, causes)
        self.assertNotIn("UNINSTRUMENTED_USERSPACE_GAP", causes)

        rp = summary["overall"]["render_pass_stats"]
        self.assertEqual(rp["passes"], 16)
        self.assertEqual(rp["gmem_passes"], 15)
        self.assertEqual(rp["sysmem_passes"], 1)
        self.assertEqual(rp["top_rt_dims"][0]["dims"], "3504x2190")
        self.assertEqual(rp["top_rt_dims"][0]["passes"], 15)
        self.assertEqual(rp["top_rt_dims"][1]["dims"], "876x548")

        md = apt.render_markdown(summary)
        self.assertIn("## Render Pass Stats (GMEM vs SYSMEM)", md)
        self.assertIn("`3504x2190`", md)
        self.assertIn("`876x548`", md)


class TestUsbPerfClientReadinessAndSoak(unittest.TestCase):
    def test_parse_thermal_telemetry_real_kernel_lines(self) -> None:
        log = (
            "[tb376fc-tsens-ro] init okMask=0x7 valid=1 cpu=51.7C gpu=37.8C max=51.7C\n"
            "[tb376fc-gpu-thm] #4 cpu=78C gpu=75C pk=82C cap=1(c=1,g=0) epss=t1(sw=844)\n"
            "[tb376fc-gpu-thm] #5 cpu=74.5C gpu=70.5C pk=80C cap=0(c=0,g=0) epss=t2(sw=850)\n"
            "[tb376fc-gpu] #6 dfps=120Hz tsens=83C\n"
        )
        thm = upc.parse_thermal_telemetry(log)
        self.assertEqual(thm["samples"], 4)
        self.assertAlmostEqual(thm["cpu_c_min"], 51.7)
        self.assertAlmostEqual(thm["cpu_c_max"], 78.0)
        self.assertAlmostEqual(thm["gpu_c_max"], 75.0)
        self.assertAlmostEqual(thm["peak_c_max"], 83.0)
        self.assertEqual(thm["cap_events"], 1)

        empty = upc.parse_thermal_telemetry("no thermal lines here\n")
        self.assertEqual(empty["samples"], 0)
        self.assertIsNone(empty["cpu_c_max"])

    def test_userspace_event_gate_and_custom_spec(self) -> None:
        counts = {
            "HID_DISPATCH": 50,
            "METAL_COMMIT": 40,
            "METAL_WUS_WAIT": 0,
            "M2V_ENCODE_DONE": 40,
            "RENDER_PASS_STATS": 80,
        }
        # Default required set passes even when METAL_WUS_WAIT == 0 (0 sync stalls is healthy!)
        chk = upc.check_userspace_events(counts)
        self.assertTrue(chk["ok"])
        self.assertEqual(chk["missing"], [])

        # Custom strict all-5 spec catches METAL_WUS_WAIT == 0
        strict_req = upc.parse_required_userspace_spec(
            "HID_DISPATCH,METAL_COMMIT,METAL_WUS_WAIT,M2V_ENCODE_DONE,RENDER_PASS_STATS"
        )
        chk_strict = upc.check_userspace_events(counts, required_events=strict_req)
        self.assertFalse(chk_strict["ok"])
        self.assertEqual(chk_strict["missing"], ["METAL_WUS_WAIT"])

        with self.assertRaises(ValueError):
            upc.parse_required_userspace_spec("BOGUS_EVENT")

    def test_soak_runner_flags_invalid_hung_runs(self) -> None:
        clock = [0.0]
        mock = upc.MockTdbgTransport(
            inject_log_chatter=False,
            emit_rich_swipe_trace=False,  # Emits only markers + touch -> 0 DPU frames -> INVALID!
        )
        client = upc.UsbPerfClient(mock)
        with tempfile.TemporaryDirectory(prefix="tb376fc-soak-inv-") as td:
            out_dir = Path(td) / "soak_inv"
            manifest = client.run_soak(
                "full",
                out_dir,
                soak_minutes=0.2,
                cooldown_s=1.0,
                wait_s=5.0,
                settle_s=0.0,
                wait_ready=False,
                max_runs=2,
                sleep_fn=lambda dt: clock.__setitem__(0, clock[0] + dt),
                monotonic_fn=lambda: clock[0],
            )
            self.assertEqual(manifest["runs_completed"], 2)
            self.assertFalse(manifest["all_valid"])
            self.assertEqual(manifest["valid_runs"], 0)
            self.assertEqual(manifest["invalid_runs"], 2)
            self.assertTrue((out_dir / "soak_manifest.json").exists())
            self.assertIn("**INVALID**", (out_dir / "soak_report.md").read_text(encoding="utf-8"))

    def test_compare_does_not_flag_drop_count_when_rate_strictly_improves(self) -> None:
        base_doc = cab._make_synthetic_summary(
            fps_avg=89.3, fps_1pct=12.0, p50=8.35, p95=16.7, p99=43.8, p99_9=60.0,
            jank8_pct=58.0, jank16_pct=11.36, jank16_cnt=101, wus_p99=1.0, dpu_p99=8.3, gpu_p99=10.0,
        )
        fast_doc = cab._make_synthetic_summary(
            fps_avg=100.0, fps_1pct=16.7, p50=8.34, p95=16.7, p99=33.3, p99_9=50.0,
            jank8_pct=57.0, jank16_pct=7.88, jank16_cnt=117, wus_p99=0.8, dpu_p99=8.3, gpu_p99=9.0,
        )
        # Drop rate improved -3.48 pp (-30.6%) even though higher FPS yielded +16 raw >16.67ms frames
        report = cab.compare_variants(
            {
                "BASE": [("b1.json", base_doc), ("b2.json", base_doc)],
                "FAST": [("f1.json", fast_doc), ("f2.json", fast_doc)],
            },
            baseline_name="BASE",
        )
        fast_cmp = report["variants"]["FAST"]
        self.assertEqual(fast_cmp["verdict"], "IMPROVED")
        self.assertEqual(fast_cmp["regressions"], [])


class TestExactCorrelationFairStallsAndNewTelemetry(unittest.TestCase):
    def test_cross_pid_m2v_isolation_and_exact_fence_correlation(self) -> None:
        ev_list: list[tuple[int, int, int, int, int, int, int]] = []
        t = 100.0
        fence = 1
        swap = 1
        ev_list.append((_ms_to_tb(t), 0, apt.EVT_SCENARIO_MARKER, 0, 2, apt.SCENARIO_PHASE_START, 0))
        t += 5.0

        for i in range(14):
            t_end = t + 8.33
            # Compositor PID 200 submits 2 CBs: blur (f_blur) + composite (f_comp)
            f_blur = fence
            f_comp = fence + 1
            f_app = fence + 2
            fence += 3

            t_rb1 = t + 1.0
            t_rb2 = t + 3.0
            t_gpu_done = t_end - 1.0

            # Background app PID 350 submits a heavy long-lived CB during the exact same frame window!
            ev_list.append((_ms_to_tb(t + 0.8), 350, apt.EVT_METAL_COMMIT, 0, 5000 + i, 0x900, 1 | (f_app << 32)))
            ev_list.append((_ms_to_tb(t + 1.5), 350, apt.EVT_KMD_SUBMIT_ENTER, 0x002, 5, 1, 1))
            ev_list.append((_ms_to_tb(t + 1.6), 350, apt.EVT_KMD_RB_WRITE, 0x002, f_app, 1 | (6 << 16), 64 << 32))
            ev_list.append((_ms_to_tb(t + 2.0), 350, apt.EVT_GPU_EXEC_SPAN, apt.FLAG_GPU_CLK | 0x002, f_app, 19000, _ms_to_gpu(19.0)))
            ev_list.append((_ms_to_tb(t + 2.1), 350, apt.EVT_METAL_WUS_WAIT, 0, 1 | (((5000 + i) & 0xFFFF) << 16), 25000, _ms_to_tb(25.0)))
            ev_list.append((_ms_to_tb(t + 2.2), 350, apt.EVT_M2V_ENCODE_DONE, apt.M2V_FLAG_SPLIT_V2, 5000 + i, f_app, 9000 | (6000 << 32)))
            ev_list.append((_ms_to_tb(t + 2.2), 350, apt.EVT_METAL_CPU_DETAIL, apt.M2V_FLAG_SPLIT_V2, 5000 + i, 85000, 12000 | (15000 << 32)))
            if i == 0:
                # Second app PID 410 CB
                ev_list.append((_ms_to_tb(t + 2.5), 410, apt.EVT_M2V_ENCODE_DONE, apt.M2V_FLAG_SPLIT_V2, 7001, 0, 5000 | (4000 << 32)))
                ev_list.append((_ms_to_tb(t + 2.5), 410, apt.EVT_METAL_CPU_DETAIL, apt.M2V_FLAG_SPLIT_V2, 7001, 60000, 8000 | (9000 << 32)))

            # Compositor CB 1 (blur): commit + KMD + late-flushed split M2V (0.2ms AFTER DPU_LATCH!)
            cb1 = swap * 2
            cb2 = swap * 2 + 1
            ev_list.append((_ms_to_tb(t + 0.5), 200, apt.EVT_METAL_COMMIT, apt.M2V_FLAG_COMPOSITOR | apt.M2V_FLAG_ASYNC_ENC, cb1, 0x100, 1 | (f_blur << 32)))
            ev_list.append((_ms_to_tb(t_rb1 - 0.05), 200, apt.EVT_KMD_SUBMIT_ENTER, 0x103, 1 | (1 << 16), 1, 1))
            ev_list.append((_ms_to_tb(t_rb1), 200, apt.EVT_KMD_RB_WRITE, 0x103, f_blur, 1 | (10 << 16), 128 << 32))
            ev_list.append((_ms_to_tb(t_rb1 + 1.5), 0, apt.EVT_FENCE_IRQ, apt.FLAG_IRQ_CTX | 1, f_blur, 20, _ms_to_tb(0.02)))
            ev_list.append((_ms_to_tb(t_rb1 + 12.0), 200, apt.EVT_GPU_EXEC_SPAN, apt.FLAG_GPU_CLK | 0x103, f_blur, 1400, _ms_to_gpu(1.4)))
            ev_list.append((_ms_to_tb(t_end + 0.2), 200, apt.EVT_M2V_ENCODE_DONE, apt.M2V_FLAG_SPLIT_V2 | apt.M2V_FLAG_COMPOSITOR | apt.M2V_FLAG_ASYNC_ENC, cb1, f_blur, 400 | (200 << 32)))
            ev_list.append((_ms_to_tb(t_end + 0.2), 200, apt.EVT_METAL_CPU_DETAIL, apt.M2V_FLAG_SPLIT_V2 | apt.M2V_FLAG_COMPOSITOR | apt.M2V_FLAG_ASYNC_ENC, cb1, 1500, 100 | (650 << 32)))

            # Compositor CB 2 (composite): commit + KMD + split M2V + DPU flip/latch targeting f_comp
            ev_list.append((_ms_to_tb(t + 2.5), 200, apt.EVT_METAL_COMMIT, apt.M2V_FLAG_COMPOSITOR, cb2, 0x100, 1 | (f_comp << 32)))
            ev_list.append((_ms_to_tb(t_rb2 - 0.05), 200, apt.EVT_KMD_SUBMIT_ENTER, 0x103, 1 | (1 << 16), 1, 1))
            ev_list.append((_ms_to_tb(t_rb2), 200, apt.EVT_KMD_RB_WRITE, 0x103, f_comp, 1 | (10 << 16), 128 << 32))
            ev_list.append((_ms_to_tb(t_gpu_done), 0, apt.EVT_FENCE_IRQ, apt.FLAG_IRQ_CTX | 1, f_comp, 20, _ms_to_tb(0.02)))
            ev_list.append((_ms_to_tb(t_gpu_done + 12.0), 200, apt.EVT_GPU_EXEC_SPAN, apt.FLAG_GPU_CLK | 0x103, f_comp, 1600, _ms_to_gpu(1.6)))
            ev_list.append((_ms_to_tb(t_rb2 + 0.1), 200, apt.EVT_M2V_ENCODE_DONE, apt.M2V_FLAG_SPLIT_V2 | apt.M2V_FLAG_COMPOSITOR, cb2, f_comp, 500 | (300 << 32)))
            ev_list.append((_ms_to_tb(t_rb2 + 0.1), 200, apt.EVT_METAL_CPU_DETAIL, apt.M2V_FLAG_SPLIT_V2 | apt.M2V_FLAG_COMPOSITOR, cb2, 1800, 150 | (850 << 32)))

            ev_list.append((_ms_to_tb(t_gpu_done), 0, apt.EVT_DPU_FLIP_SUBMIT, 0x2001, swap, f_comp, 200))
            ev_list.append((_ms_to_tb(t_end), 0, apt.EVT_DPU_LATCH, 1, swap, swap, 1000))
            t = t_end
            swap += 1

        ev_list.append((_ms_to_tb(t + 2.0), 0, apt.EVT_SCENARIO_MARKER, 0, 2, apt.SCENARIO_PHASE_STOP, 0))
        hdr, evs = apt.parse_prf1_bytes(_pack_prf1(ev_list))
        summary, frames, _ = apt.analyze_trace(hdr, evs)

        self.assertTrue(summary["validity"]["valid"])
        self.assertEqual(len(frames), 13)
        self.assertEqual(summary["header"]["m2v_timing_mode"], "split_v2")
        for fr in frames:
            self.assertEqual(fr.cb_count, 2)
            self.assertTrue(fr.m2v_split_v2)
            self.assertAlmostEqual(fr.gpu_exec_ms, 3.0, places=2)  # 1.4 + 1.6 (NOT +19.0 app GPU!)
            self.assertAlmostEqual(fr.metal_encode_cpu_ms, 0.9, places=3)  # 0.4 + 0.5
            self.assertAlmostEqual(fr.metal_caller_cpu_ms, 0.5, places=3)  # 0.2 + 0.3
            self.assertAlmostEqual(fr.m2v_encode_ms, 1.2, places=3)  # max(0.4,0.2)[async] + (0.5+0.3)[sync] (NOT +15ms app!)
            self.assertAlmostEqual(fr.metal_queue_wait_ms, 0.25, places=3)  # 0.1 + 0.15
            self.assertAlmostEqual(fr.metal_commit_wall_ms, 1.5, places=3)  # 0.65 + 0.85
            self.assertAlmostEqual(fr.metal_cb_lifetime_ms, 1.8, places=3)  # max(1.5, 1.8) (NOT 85ms!)
            self.assertEqual(fr.wus_wait_ms, 0.0)  # App PID 350's 25ms WUS excluded!

        mcb = summary["overall"]["metal_cb_stats"]
        self.assertEqual(mcb["timing_mode"], "split_v2")
        self.assertEqual(mcb["compositor"]["cb_count"], 28)
        self.assertEqual(mcb["compositor"]["async_count"], 14)
        self.assertEqual(mcb["compositor"]["pids"], [200])
        self.assertEqual(mcb["non_compositor"]["cb_count"], 15)
        self.assertEqual(mcb["non_compositor"]["pids"], [350, 410])
        self.assertGreaterEqual(mcb["non_compositor"]["metal_cb_lifetime_ms"]["max"], 84.0)
        self.assertLess(summary["overall"]["stage_latencies_ms"]["metal_cb_lifetime_ms"]["max"], 3.0)
        self.assertIn("Metal / M2V Command Buffer Timing", apt.render_markdown(summary))

    def test_legacy_unsplit_m2v_fallback_pid_filtered_and_never_blames_m2v_cpu(self) -> None:
        ev_list: list[tuple[int, int, int, int, int, int, int]] = []
        t = 100.0
        ev_list.append((_ms_to_tb(t), 0, apt.EVT_SCENARIO_MARKER, 0, 1, apt.SCENARIO_PHASE_START, 0))
        t += 5.0
        for i in range(14):
            dt = 8.33
            gpu = 2.5
            cb_life = 1.2
            if i == 4:
                # 34ms stall with large legacy CB lifetime (18ms) -> MUST NOT blame M2V_ENCODE_CPU!
                dt = 34.0
                gpu = 2.5
                cb_life = 18.0
            elif i == 8:
                # 28ms stall with heavy GPU (20ms) and legacy CB lifetime (24ms) -> GPU_EXEC_BOUND!
                dt = 28.0
                gpu = 20.0
                cb_life = 24.0
            # Inject unrelated background app PID 350 long-lived legacy CB (45ms) in same frame window
            ev_list.append((_ms_to_tb(t + 1.0), 350, apt.EVT_M2V_ENCODE_DONE, 0, 8000 + i, 45000, _ms_to_tb(45.0)))
            t = _emit_simple_frame(
                ev_list,
                t_start_ms=t,
                dt_ms=dt,
                fence=i + 1,
                swap=i + 1,
                gpu_ms=gpu,
                emit_userspace=True,
                m2v_split_v2=False,
                m2v_ms=cb_life,
            )
        ev_list.append((_ms_to_tb(t + 2.0), 0, apt.EVT_SCENARIO_MARKER, 0, 1, apt.SCENARIO_PHASE_STOP, 0))
        hdr, evs = apt.parse_prf1_bytes(_pack_prf1(ev_list))
        summary, frames, _ = apt.analyze_trace(hdr, evs)

        self.assertEqual(summary["header"]["m2v_timing_mode"], "legacy_unsplit")
        stages = summary["overall"]["stage_latencies_ms"]
        self.assertEqual(stages["m2v_encode_ms"]["count"], 0)
        self.assertEqual(stages["metal_cb_lifetime_ms"]["count"], 14)
        self.assertLess(stages["metal_cb_lifetime_ms"]["max"], 30.0)  # App PID 350's 45ms excluded!

        causes = summary["overall"]["stall_causes"]
        self.assertNotIn("M2V_ENCODE_CPU", causes)
        self.assertEqual(causes.get("UNSPLIT_CB_LIFETIME_OR_APP_GAP"), 1, causes)
        self.assertEqual(causes.get("GPU_EXEC_BOUND"), 1, causes)
        for fr in frames:
            self.assertFalse(fr.m2v_split_v2)
            self.assertEqual(fr.m2v_encode_ms, 0.0)
            self.assertLess(fr.metal_cb_lifetime_ms, 30.0)

        md = apt.render_markdown(summary)
        self.assertIn("legacy_unsplit", md)

    def test_fair_dominant_stage_stall_classification(self) -> None:
        # 1. GPU (12ms) > Metal CPU (5ms) on 20ms frame -> MUST be GPU_EXEC_BOUND, NOT M2V_ENCODE_CPU!
        c, _ = apt._classify_frame_stall(
            20.0, 12.0, 0.5, 0.1, 0.0, 5.0, 0.05, 1.5,
            has_split_v2_m2v=True, has_userspace_events=True,
        )
        self.assertEqual(c, "GPU_EXEC_BOUND")

        # 2. GPU (7.0ms) > Metal CPU (6.5ms) on 25ms frame -> smaller CPU must never preempt larger GPU!
        c, _ = apt._classify_frame_stall(
            25.0, 7.0, 0.5, 0.1, 0.0, 6.5, 0.05, 1.5,
            has_split_v2_m2v=True, has_userspace_events=True,
        )
        self.assertEqual(c, "GPU_EXEC_BOUND")

        # 3. True split-v2 Metal CPU (12ms) > GPU (5ms) -> M2V_ENCODE_CPU
        c, _ = apt._classify_frame_stall(
            22.0, 5.0, 0.5, 0.1, 0.0, 12.0, 0.05, 1.5,
            has_split_v2_m2v=True, has_userspace_events=True,
        )
        self.assertEqual(c, "M2V_ENCODE_CPU")

        # 4. Metal encode queue wait (13ms) dominant -> METAL_ENCODE_QUEUE_WAIT
        c, _ = apt._classify_frame_stall(
            24.0, 5.0, 0.5, 0.1, 0.0, 2.0, 0.05, 1.5,
            metal_queue_wait_ms=13.0, has_split_v2_m2v=True, has_userspace_events=True,
        )
        self.assertEqual(c, "METAL_ENCODE_QUEUE_WAIT")

        # 5. GPU (12ms) > WUS wait (8ms) -> GPU_EXEC_BOUND (WUS must not preempt larger GPU!)
        c, _ = apt._classify_frame_stall(
            24.0, 12.0, 0.5, 0.1, 8.0, 1.0, 0.05, 1.5,
            has_split_v2_m2v=True, has_userspace_events=True,
        )
        self.assertEqual(c, "GPU_EXEC_BOUND")

        # 6. WUS wait (14ms) > GPU (6ms) -> METAL_WUS_SYNC_WAIT
        c, _ = apt._classify_frame_stall(
            24.0, 6.0, 0.5, 0.1, 14.0, 1.0, 0.05, 1.5,
            has_split_v2_m2v=True, has_userspace_events=True,
        )
        self.assertEqual(c, "METAL_WUS_SYNC_WAIT")

        # 7. Legacy unsplit M2V never blames M2V_ENCODE_CPU even if m2v_encode_ms=18ms
        c_gpu, _ = apt._classify_frame_stall(
            24.0, 12.0, 0.5, 0.1, 0.0, 18.0, 0.05, 1.5,
            metal_cb_lifetime_ms=18.0, has_split_v2_m2v=False,
            has_legacy_unsplit_m2v=True, has_userspace_events=True,
        )
        self.assertEqual(c_gpu, "GPU_EXEC_BOUND")
        c_gap, _ = apt._classify_frame_stall(
            34.0, 2.0, 0.5, 0.1, 0.0, 18.0, 0.05, 1.0,
            metal_cb_lifetime_ms=18.0, has_split_v2_m2v=False,
            has_legacy_unsplit_m2v=True, has_userspace_events=True,
        )
        self.assertEqual(c_gap, "UNSPLIT_CB_LIFETIME_OR_APP_GAP")

    def test_inter_gesture_finger_lift_rest_not_active_freeze_vs_real_post_down_freeze(self) -> None:
        ev_list: list[tuple[int, int, int, int, int, int, int]] = []
        t = 100.0
        fence = 1
        swap = 1
        ev_list.append((_ms_to_tb(t), 0, apt.EVT_SCENARIO_MARKER, 0, 1, apt.SCENARIO_PHASE_START, 0))
        t += 5.0

        # Active swipe 1 (6 frames)
        ev_list.append((_ms_to_tb(t + 0.5), 0, apt.EVT_TOUCH_REPORT, 0, 1, _touch_arg1(1, 1), 1))
        for i in range(6):
            if i > 0:
                ev_list.append((_ms_to_tb(t + 0.5), 0, apt.EVT_TOUCH_REPORT, 0, i + 1, _touch_arg1(1, 2), i + 1))
            t = _emit_simple_frame(ev_list, t_start_ms=t, dt_ms=8.33, fence=fence, swap=swap)
            fence += 1
            swap += 1

        # Case A: Clean finger lift BEFORE gap -> 600ms quiet inter-gesture rest -> new TOUCH_DOWN -> 25ms fast response!
        # Total dt_ms = 625ms (>500ms), but response after new touch-down is only 25ms -> NOT an active freeze!
        ev_list.append((_ms_to_tb(t + 1.0), 0, apt.EVT_TOUCH_REPORT, 0, 0, _touch_arg1(0, 3), 50))
        ev_list.append((_ms_to_tb(t + 600.0), 0, apt.EVT_TOUCH_REPORT, 0, 1, _touch_arg1(1, 1), 51))
        t = _emit_simple_frame(ev_list, t_start_ms=t, dt_ms=625.0, fence=fence, swap=swap)
        fence += 1
        swap += 1

        # Continue active swipe 2 (3 normal frames)
        for i in range(3):
            ev_list.append((_ms_to_tb(t + 0.5), 0, apt.EVT_TOUCH_REPORT, 0, i + 1, _touch_arg1(1, 2), 60 + i))
            t = _emit_simple_frame(ev_list, t_start_ms=t, dt_ms=8.33, fence=fence, swap=swap)
            fence += 1
            swap += 1

        # Case B: Finger lifted -> 200ms rest -> new TOUCH_DOWN -> 550ms freeze AFTER new touch-down -> IS an active freeze!
        ev_list.append((_ms_to_tb(t + 1.0), 0, apt.EVT_TOUCH_REPORT, 0, 0, _touch_arg1(0, 3), 70))
        ev_list.append((_ms_to_tb(t + 200.0), 0, apt.EVT_TOUCH_REPORT, 0, 1, _touch_arg1(1, 1), 71))
        t = _emit_simple_frame(ev_list, t_start_ms=t, dt_ms=750.0, fence=fence, swap=swap)
        fence += 1
        swap += 1

        # Case C: Genuine mid-drag 640ms freeze while finger stays continuously down -> IS an active freeze!
        for k in range(1, 60):
            ev_list.append((_ms_to_tb(t + k * 10.0), 0, apt.EVT_TOUCH_REPORT, 0, k, _touch_arg1(1, 2), 100 + k))
        t = _emit_simple_frame(ev_list, t_start_ms=t, dt_ms=640.0, fence=fence, swap=swap)
        fence += 1
        swap += 1

        # Finish with a few normal frames
        for i in range(3):
            ev_list.append((_ms_to_tb(t + 0.5), 0, apt.EVT_TOUCH_REPORT, 0, i + 1, _touch_arg1(1, 2), 200 + i))
            t = _emit_simple_frame(ev_list, t_start_ms=t, dt_ms=8.33, fence=fence, swap=swap)
            fence += 1
            swap += 1

        ev_list.append((_ms_to_tb(t + 2.0), 0, apt.EVT_SCENARIO_MARKER, 0, 1, apt.SCENARIO_PHASE_STOP, 0))
        hdr, evs = apt.parse_prf1_bytes(_pack_prf1(ev_list))
        summary, frames, _ = apt.analyze_trace(hdr, evs)

        # Exactly 2 genuine active freezes (Case B 550ms post-down + Case C 640ms mid-drag), NOT Case A (625ms rest)!
        self.assertEqual(summary["validity"]["active_freeze_count"], 2)
        hs = summary["scenarios"]["HOME_SWIPE"]
        self.assertEqual(hs["active_gesture"]["excluded_inter_gesture_pauses"], 1)

        rest_frames = [f for f in frames if 620.0 <= f.frame_time_ms <= 630.0]
        self.assertEqual(len(rest_frames), 1)
        self.assertFalse(rest_frames[0].active_freeze)
        self.assertFalse(rest_frames[0].active_gesture)

        freeze_frames = [f for f in frames if f.active_freeze]
        self.assertEqual(len(freeze_frames), 2)
        self.assertEqual(sorted(round(f.frame_time_ms) for f in freeze_frames), [640, 750])
        self.assertTrue(all(f.active_gesture for f in freeze_frames))

    def test_strict_dpu_latch_validity_gate_and_cross_source_comparison_protection(self) -> None:
        # Build FENCE_IRQ-only trace (20 events -> 19 frames, 0 DPU_LATCH)
        fence_evs: list[tuple[int, int, int, int, int, int, int]] = []
        t = 100.0
        fence_evs.append((_ms_to_tb(t), 0, apt.EVT_SCENARIO_MARKER, 0, 1, apt.SCENARIO_PHASE_START, 0))
        t += 5.0
        for i in range(20):
            fence_evs.append((_ms_to_tb(t), 0, apt.EVT_FENCE_IRQ, apt.FLAG_IRQ_CTX | 1, i + 1, 50, _ms_to_tb(0.05)))
            t += 8.33
        fence_evs.append((_ms_to_tb(t + 2.0), 0, apt.EVT_SCENARIO_MARKER, 0, 1, apt.SCENARIO_PHASE_STOP, 0))
        hdr_f, evs_f = apt.parse_prf1_bytes(_pack_prf1(fence_evs))

        # Formal acceptance mode (default): MUST be INVALID, yet still compute diagnostic stats!
        s_formal, _, _ = apt.analyze_trace(hdr_f, evs_f)
        self.assertEqual(s_formal["header"]["frame_source"], "FENCE_IRQ")
        self.assertFalse(s_formal["validity"]["valid"])
        self.assertEqual(s_formal["validity"]["status"], "INVALID")
        self.assertIn(
            "non_canonical_frame_source=FENCE_IRQ (formal smoothness acceptance requires DPU_LATCH)",
            s_formal["validity"]["invalid_reasons"],
        )
        self.assertEqual(s_formal["overall"]["frame_count"], 19)
        self.assertGreater(s_formal["overall"]["fps_avg"], 100.0)

        # Diagnostic opt-in via API and CLI flag --allow-diagnostic-frame-source -> VALID
        s_diag, _, _ = apt.analyze_trace(hdr_f, evs_f, allow_diagnostic_frame_source=True)
        self.assertTrue(s_diag["validity"]["valid"])
        self.assertEqual(s_diag["validity"]["status"], "VALID")

        with tempfile.TemporaryDirectory(prefix="tb376fc-diag-cli-") as td:
            tdir = Path(td)
            prf_p = tdir / "fence_only.prf1"
            json_formal_p = tdir / "formal.json"
            json_diag_p = tdir / "diag.json"
            prf_p.write_bytes(_pack_prf1(fence_evs))

            with contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(apt.main([str(prf_p), "--json-out", str(json_formal_p)]), 0)
                self.assertEqual(
                    apt.main([str(prf_p), "--allow-diagnostic-frame-source", "--json-out", str(json_diag_p)]),
                    0,
                )
            self.assertFalse(json.loads(json_formal_p.read_text(encoding="utf-8"))["validity"]["valid"])
            self.assertTrue(json.loads(json_diag_p.read_text(encoding="utf-8"))["validity"]["valid"])

        # In compare_ab_runs.py: reject != DPU_LATCH as INVALID and forbid cross-source comparisons
        dpu_doc = cab._make_synthetic_summary(
            fps_avg=115.0, fps_1pct=90.0, p50=8.33, p95=9.5, p99=11.0, p99_9=14.0,
            jank8_pct=3.0, jank16_pct=0.2, jank16_cnt=3, wus_p99=1.0, dpu_p99=1.5, gpu_p99=4.5,
            frame_source="DPU_LATCH",
        )
        flip_doc = cab._make_synthetic_summary(
            fps_avg=119.0, fps_1pct=105.0, p50=8.33, p95=8.5, p99=9.0, p99_9=10.0,
            jank8_pct=0.5, jank16_pct=0.0, jank16_cnt=0, wus_p99=0.5, dpu_p99=0.5, gpu_p99=4.0,
            frame_source="DPU_FLIP_SUBMIT",
        )
        fence_doc = cab._make_synthetic_summary(
            fps_avg=119.5, fps_1pct=110.0, p50=8.33, p95=8.4, p99=8.8, p99_9=9.5,
            jank8_pct=0.2, jank16_pct=0.0, jank16_cnt=0, wus_p99=0.4, dpu_p99=0.4, gpu_p99=3.8,
            frame_source="FENCE_IRQ",
        )
        rep = cab.compare_variants(
            {
                "A": [("a1.json", dpu_doc)],
                "FLIP_ONLY": [("f1.json", flip_doc)],
                "FENCE_ONLY": [("g1.json", fence_doc)],
            },
            baseline_name="A",
        )
        self.assertTrue(rep["any_invalid"])
        self.assertEqual(rep["variants"]["FLIP_ONLY"]["verdict"], "INVALID")
        self.assertEqual(rep["variants"]["FENCE_ONLY"]["verdict"], "INVALID")
        self.assertEqual(rep["variants"]["FLIP_ONLY"]["overall_deltas"], {})

        # Non-canonical baseline raises InvalidBaselineError
        with self.assertRaises(cab.InvalidBaselineError):
            cab.compare_variants({"BASE": [("b1.json", flip_doc)], "VAR": [("v1.json", dpu_doc)]}, baseline_name="BASE")

        # Mixed frame_source within baseline raises InvalidBaselineError
        with self.assertRaises(cab.InvalidBaselineError):
            cab.compare_variants(
                {"BASE": [("b1.json", dpu_doc), ("b2.json", flip_doc)], "VAR": [("v1.json", dpu_doc)]},
                baseline_name="BASE",
            )

        # Even with allow_diagnostic_frame_source=True, mismatched frame_source comparison is forbidden!
        rep_mm = cab.compare_variants(
            {"FLIP_BASE": [("b1.json", flip_doc)], "FENCE_VAR": [("v1.json", fence_doc)]},
            baseline_name="FLIP_BASE",
            allow_diagnostic_frame_source=True,
        )
        self.assertTrue(rep_mm["any_invalid"])
        self.assertEqual(rep_mm["variants"]["FENCE_VAR"]["verdict"], "INVALID")
        self.assertTrue(any("mismatched_frame_source=FENCE_IRQ" in r for r in rep_mm["variants"]["FENCE_VAR"]["invalid_reasons"]))

    def test_top20_gpu_render_passes_and_thermal_telemetry(self) -> None:
        ev_list: list[tuple[int, int, int, int, int, int, int]] = []
        t = 100.0
        ev_list.append((_ms_to_tb(t), 0, apt.EVT_SCENARIO_MARKER, 0, 2, apt.SCENARIO_PHASE_START, 0))
        t += 5.0

        for i in range(12):
            t = _emit_simple_frame(ev_list, t_start_ms=t, dt_ms=8.33, fence=i + 1, swap=i + 1)

        # Emit 25 distinct render pass signatures (join via fence=1..12, including late-reaped ts AFTER scenario STOP!)
        formats = (44, 50, 37, 97, 9, 201)
        t_after_stop = t + 50.0
        for g in range(25):
            fmt = formats[g % len(formats)]
            mode_flag = apt.RP_FLAG_GMEM if (g % 2 == 0) else apt.RP_FLAG_SYSMEM
            sig12 = 0x100 + g
            w, h = (3504, 2190) if g < 5 else (876 + g * 16, 548)
            # Group 0 is heaviest: 3 instances of 4.0ms = 12.0ms total; others descend cleanly
            n_inst = 3 if g == 0 else 1
            dur_ms = 4.0 if g == 0 else (3.5 - g * 0.1)
            for k in range(n_inst):
                ev_list.append((
                    _ms_to_tb(t_after_stop + g * 0.5 + k * 0.1),  # Reaped AFTER SCENARIO_PHASE_STOP!
                    200,
                    apt.EVT_RENDER_PASS_GPU_SPAN,
                    mode_flag | apt.RP_FLAG_STORE | apt.FLAG_GPU_CLK,
                    (w << 16) | h,
                    (g % 12) + 1,  # kmdFenceId inside CONTROL_CENTER!
                    (_ms_to_gpu(dur_ms) & 0xFFFFFF) | (fmt << 24) | ((10 + g) << 32) | ((32 + g) << 44) | (sig12 << 52),
                ))

        # Emit 4 EVT_THERMAL_SAMPLE records (deci-C)
        thermal_rows = (
            (550, 500, 580, 0, 6, 330, 3),
            (680, 640, 720, 0, 8, 355, 2),
            (790, 750, 830, 1, 10, 370, 1),
            (810, 760, 845, 5, 11, 380, 0),
        )
        for idx, (cpu_dc, gpu_dc, pk_dc, cap_m, opp, batt_dc, tier) in enumerate(thermal_rows):
            ev_list.append((
                _ms_to_tb(110.0 + idx * 20.0),
                0,
                apt.EVT_THERMAL_SAMPLE,
                0,
                (cpu_dc << 16) | gpu_dc,
                (pk_dc << 16) | (cap_m << 8) | opp,
                (batt_dc << 16) | tier,
            ))

        ev_list.append((_ms_to_tb(t + 2.0), 0, apt.EVT_SCENARIO_MARKER, 0, 2, apt.SCENARIO_PHASE_STOP, 0))
        hdr, evs = apt.parse_prf1_bytes(_pack_prf1(ev_list))
        summary, _, _ = apt.analyze_trace(hdr, evs)

        top_rp = summary["top_gpu_render_passes"]
        self.assertEqual(len(top_rp), 20)
        self.assertEqual(summary["gpu_render_pass_span_summary"]["unique_groups"], 25)
        self.assertEqual(summary["gpu_render_pass_span_summary"]["span_count"], 27)
        # Heaviest group must be rank 1, joined to CONTROL_CENTER via kmdFenceId despite late reap ts!
        self.assertEqual(top_rp[0]["rank"], 1)
        self.assertEqual(top_rp[0]["scenario"], "CONTROL_CENTER")
        self.assertEqual(top_rp[0]["dims"], "3504x2190")
        self.assertEqual(top_rp[0]["color_fmt_name"], "BGRA8_UNORM")
        self.assertEqual(top_rp[0]["mode"], "GMEM")
        self.assertEqual(top_rp[0]["pipeline_sig_hex"], "sig=0x100")
        self.assertEqual(top_rp[0]["count"], 3)
        self.assertAlmostEqual(top_rp[0]["total_gpu_ms"], 12.0, places=2)
        self.assertAlmostEqual(top_rp[0]["mean_gpu_ms"], 4.0, places=2)
        # Strictly descending total_gpu_ms
        for a, b in zip(top_rp, top_rp[1:]):
            self.assertGreaterEqual(a["total_gpu_ms"], b["total_gpu_ms"])
        fmt_names = {r["color_fmt_name"] for r in top_rp}
        self.assertTrue({"BGRA8_UNORM", "BGRA8_SRGB", "RGBA8_UNORM", "RGBA16F", "R8_UNORM", "VK_FMT_201"}.issubset(fmt_names))

        thm = summary["thermal_telemetry"]
        self.assertEqual(thm["samples"], 4)
        self.assertAlmostEqual(thm["cpu_c_min"], 55.0)
        self.assertAlmostEqual(thm["cpu_c_max"], 81.0)
        self.assertAlmostEqual(thm["cpu_c_avg"], 70.75)
        self.assertAlmostEqual(thm["gpu_c_min"], 50.0)
        self.assertAlmostEqual(thm["gpu_c_max"], 76.0)
        self.assertAlmostEqual(thm["peak_c_max"], 84.5)
        self.assertAlmostEqual(thm["batt_c_min"], 33.0)
        self.assertAlmostEqual(thm["batt_c_max"], 38.0)
        self.assertEqual(thm["cap_samples"], 2)
        self.assertEqual(thm["opp_min"], 6)
        self.assertEqual(thm["opp_max"], 11)
        self.assertAlmostEqual(thm["opp_avg"], 8.75)

        md = apt.render_markdown(summary)
        self.assertIn("## Top-20 Heaviest GPU Render Passes (19.2 MHz HW Timestamps)", md)
        self.assertIn("`BGRA8_UNORM`", md)
        self.assertIn("`RGBA16F`", md)
        self.assertIn("`sig=0x100`", md)
        self.assertIn("## Thermal Telemetry", md)
        self.assertIn("84.5 °C", md)

    def test_wait_for_display_ready_rejects_frozen_3_0_0_and_ring_cap_widened(self) -> None:
        self.assertEqual(upc.PERF_DEFAULT_RING_CAP, 262144)

        # [3, 0, 0] MUST reset consecutive_stable = 0 and NEVER return ready=True!
        clock = [0.0]
        frozen_mock = upc.MockTdbgTransport(
            inject_log_chatter=False,
            readiness_latch_sequence=[3, 0, 0],
        )
        frozen_client = upc.UsbPerfClient(frozen_mock)
        with self.assertRaises(upc.TdbgProtocolError) as ctx:
            frozen_client.wait_for_display_ready(
                timeout_s=3.0,
                poll_interval_s=1.0,
                min_flips=2,
                stable_polls=2,
                require_dpu_latch=True,
                sleep_fn=lambda dt: clock.__setitem__(0, clock[0] + dt),
                monotonic_fn=lambda: clock[0],
            )
        self.assertIn("stable_polls=0/2", str(ctx.exception))

        # Recovery [3, 0, 0, 2, 2] -> resets on zeros, passes only after 2 consecutive live windows (poll 5)
        clock2 = [0.0]
        rec_mock = upc.MockTdbgTransport(
            inject_log_chatter=False,
            readiness_latch_sequence=[3, 0, 0, 2, 2],
        )
        res = upc.UsbPerfClient(rec_mock).wait_for_display_ready(
            timeout_s=10.0,
            poll_interval_s=1.0,
            min_flips=2,
            stable_polls=2,
            require_dpu_latch=True,
            sleep_fn=lambda dt: clock2.__setitem__(0, clock2[0] + dt),
            monotonic_fn=lambda: clock2[0],
        )
        self.assertTrue(res["ready"])
        self.assertEqual(res["polls"], 5)
        self.assertEqual(res["total_dpu_latches"], 7)

        # Flip-only windows: rejected when require_dpu_latch=True, allowed when require_dpu_latch=False
        clock3 = [0.0]
        flip_only_mock = upc.MockTdbgTransport(
            inject_log_chatter=False,
            readiness_latch_sequence=[0, 0, 0],
            readiness_flip_sequence=[3, 3, 3],
        )
        with self.assertRaises(upc.TdbgProtocolError):
            upc.UsbPerfClient(flip_only_mock).wait_for_display_ready(
                timeout_s=3.0,
                poll_interval_s=1.0,
                min_flips=2,
                stable_polls=2,
                require_dpu_latch=True,
                sleep_fn=lambda dt: clock3.__setitem__(0, clock3[0] + dt),
                monotonic_fn=lambda: clock3[0],
            )

        clock4 = [0.0]
        flip_ok_mock = upc.MockTdbgTransport(
            inject_log_chatter=False,
            readiness_latch_sequence=[0, 0],
            readiness_flip_sequence=[3, 3],
        )
        res_flip = upc.UsbPerfClient(flip_ok_mock).wait_for_display_ready(
            timeout_s=5.0,
            poll_interval_s=1.0,
            min_flips=2,
            stable_polls=2,
            require_dpu_latch=False,
            sleep_fn=lambda dt: clock4.__setitem__(0, clock4[0] + dt),
            monotonic_fn=lambda: clock4[0],
        )
        self.assertTrue(res_flip["ready"])
        self.assertEqual(res_flip["polls"], 2)

        # Even with require_dpu_latch=False, flip-only [3, 0, 0] MUST still reset and time out!
        clock5 = [0.0]
        flip_frozen_mock = upc.MockTdbgTransport(
            inject_log_chatter=False,
            readiness_latch_sequence=[0, 0, 0],
            readiness_flip_sequence=[3, 0, 0],
        )
        with self.assertRaises(upc.TdbgProtocolError) as ctx5:
            upc.UsbPerfClient(flip_frozen_mock).wait_for_display_ready(
                timeout_s=3.0,
                poll_interval_s=1.0,
                min_flips=2,
                stable_polls=2,
                require_dpu_latch=False,
                sleep_fn=lambda dt: clock5.__setitem__(0, clock5[0] + dt),
                monotonic_fn=lambda: clock5[0],
            )
        self.assertIn("stable_polls=0/2", str(ctx5.exception))

    def test_async_parallel_m2v_critical_path_no_double_count(self) -> None:
        # Async CB (caller + EncodeThread concurrent) must report critical path max(enc, caller)
        # instead of summing parallel threads, while preserving individual encode/caller columns.
        ev_list: list[tuple[int, int, int, int, int, int, int]] = []
        t = 100.0
        ev_list.append((_ms_to_tb(t), 0, apt.EVT_SCENARIO_MARKER, 0, 2, apt.SCENARIO_PHASE_START, 0))
        t += 5.0
        for i in range(12):
            fence = i + 1
            swap = i + 1
            # Frame interval = 25.0 ms, GPU exec = 14.0 ms (dominant!),
            # async caller = 9.0 ms, async encode = 7.0 ms -> max=9.0ms (<14.0ms GPU, NOT 16.0ms!)
            flags_v2_async = apt.M2V_FLAG_SPLIT_V2 | apt.M2V_FLAG_COMPOSITOR | apt.M2V_FLAG_ASYNC_ENC
            ev_list.append((_ms_to_tb(t + 1.0), 200, apt.EVT_METAL_COMMIT, flags_v2_async, 1000 + i, 0x1234, (fence << 32) | 4))
            ev_list.append((
                _ms_to_tb(t + 2.0),
                200,
                apt.EVT_M2V_ENCODE_DONE,
                flags_v2_async,
                1000 + i,
                fence,
                (7000 & 0xFFFFFFFF) | (9000 << 32),  # enc=7.0ms, caller=9.0ms
            ))
            ev_list.append((
                _ms_to_tb(t + 2.0),
                200,
                apt.EVT_METAL_CPU_DETAIL,
                flags_v2_async,
                1000 + i,
                10000,  # cb_lifetime = 10.0ms
                (500 & 0xFFFFFFFF) | (800 << 32),  # qwait=0.5ms, commit_wall=0.8ms
            ))
            t = _emit_simple_frame(ev_list, t_start_ms=t, dt_ms=25.0, fence=fence, swap=swap, gpu_ms=14.0)
        ev_list.append((_ms_to_tb(t + 2.0), 0, apt.EVT_SCENARIO_MARKER, 0, 2, apt.SCENARIO_PHASE_STOP, 0))

        hdr, evs = apt.parse_prf1_bytes(_pack_prf1(ev_list))
        summary, frames, _ = apt.analyze_trace(hdr, evs)
        self.assertTrue(summary["validity"]["valid"])
        self.assertGreaterEqual(len(frames), 10)
        sample = frames[5]
        self.assertAlmostEqual(sample.metal_encode_cpu_ms, 7.0, places=3)
        self.assertAlmostEqual(sample.metal_caller_cpu_ms, 9.0, places=3)
        # Critical path is max(7.0, 9.0) = 9.0 ms, NOT 7.0 + 9.0 = 16.0 ms!
        self.assertAlmostEqual(sample.m2v_encode_ms, 9.0, places=3)
        # Because GPU (14.0 ms) > async M2V critical path (9.0 ms), GPU_EXEC_BOUND must win!
        self.assertEqual(sample.root_cause, "GPU_EXEC_BOUND")


class TestCausalFenceTrueCpuAndShaderMeta(unittest.TestCase):
    def test_async_submit_lag_legacy_misbind_vs_exact_cb_fence_bind(self) -> None:
        # Simulate real metal2vulkan async submit lag: nmb_command_buffer_commit returns
        # 0.15ms BEFORE vkQueueSubmit runs.
        # Case A (legacy inline fence): CB i reads previous fence i-1 -> rb_write < cb_created - 1ms!
        ev_legacy: list[tuple[int, int, int, int, int, int, int]] = []
        t = 100.0
        ev_legacy.append((_ms_to_tb(t), 0, apt.EVT_SCENARIO_MARKER, 0, 2, apt.SCENARIO_PHASE_START, 0))
        t += 5.0
        flags_legacy = apt.M2V_FLAG_SPLIT_V2 | apt.M2V_FLAG_COMPOSITOR | apt.M2V_FLAG_ASYNC_ENC
        # Emit an initial fence 1 before CB 101 even exists
        t = _emit_simple_frame(ev_legacy, t_start_ms=t, dt_ms=16.67, fence=1, swap=1, gpu_ms=3.0)
        for i in range(12):
            cb_id = 101 + i
            prev_fence = 1 + i
            own_fence = 2 + i
            # CB created at t+1.0, commits at t+2.0 (lifetime=1.0ms), erroneously carries prev_fence!
            ev_legacy.append((_ms_to_tb(t + 1.8), 200, apt.EVT_METAL_COMMIT, flags_legacy, cb_id, 0x1234, (prev_fence << 32) | 4))
            ev_legacy.append((_ms_to_tb(t + 2.0), 200, apt.EVT_M2V_ENCODE_DONE, flags_legacy, cb_id, prev_fence, (1500 & 0xFFFFFFFF) | (2000 << 32)))
            ev_legacy.append((_ms_to_tb(t + 2.0), 200, apt.EVT_METAL_CPU_DETAIL, flags_legacy, cb_id, 1000, (100 & 0xFFFFFFFF) | (200 << 32)))
            # Actual vkQueueSubmit for own_fence arrives 0.15ms after encode_done (at t+2.15)
            t = _emit_simple_frame(ev_legacy, t_start_ms=t + 2.15, dt_ms=16.67, fence=own_fence, swap=2 + i, gpu_ms=3.5)
        ev_legacy.append((_ms_to_tb(t + 2.0), 0, apt.EVT_SCENARIO_MARKER, 0, 2, apt.SCENARIO_PHASE_STOP, 0))

        hdr_l, evs_l = apt.parse_prf1_bytes(_pack_prf1(ev_legacy))
        sum_l, _, _ = apt.analyze_trace(hdr_l, evs_l)
        mc_l = sum_l["metal_correlation"]
        self.assertEqual(mc_l["binding_source"], "legacy_inline_fence")
        self.assertEqual(mc_l["cpu_time_source"], "WALL_CLOCK_FALLBACK")
        self.assertGreater(mc_l["cb_fence_rb_before_create_1ms_count"], 10)
        self.assertTrue(mc_l["causal_fence_misbind"])
        self.assertIn("CAUSAL_FENCE_MISBIND", mc_l["warnings"])

        # Case B (authoritative EVT_METAL_CB_FENCE_BIND): inline fence=0, Turnip emits bind strictly
        # after darwin_queue_submit() returns own_fence!
        ev_exact: list[tuple[int, int, int, int, int, int, int]] = []
        t = 100.0
        ev_exact.append((_ms_to_tb(t), 0, apt.EVT_SCENARIO_MARKER, 0, 2, apt.SCENARIO_PHASE_START, 0))
        t += 5.0
        flags_true = apt.M2V_FLAG_SPLIT_V2 | apt.M2V_FLAG_COMPOSITOR | apt.M2V_FLAG_ASYNC_ENC | apt.M2V_FLAG_TRUE_THREAD_CPU
        for i in range(12):
            cb_id = 500 + i
            own_fence = 10 + i
            ev_exact.append((_ms_to_tb(t + 1.8), 200, apt.EVT_METAL_COMMIT, flags_true, cb_id, 0x1234, 4))
            ev_exact.append((_ms_to_tb(t + 2.0), 200, apt.EVT_M2V_ENCODE_DONE, flags_true, cb_id, 0, (1800 & 0xFFFFFFFF) | (2400 << 32)))
            ev_exact.append((_ms_to_tb(t + 2.0), 200, apt.EVT_METAL_CPU_DETAIL, flags_true, cb_id, 1500, (120 & 0xFFFFFFFF) | (200 << 32)))
            # Actual KMD submit happens at t+2.15ms, then Turnip emits EVT_METAL_CB_FENCE_BIND at t+2.25ms
            t_submit = t + 2.15
            ev_exact.append((_ms_to_tb(t_submit + 0.10), 200, apt.EVT_METAL_CB_FENCE_BIND, 0, cb_id, own_fence, 2 | (0 << 32) | (1 << 48)))
            t = _emit_simple_frame(ev_exact, t_start_ms=t_submit, dt_ms=16.67, fence=own_fence, swap=1 + i, gpu_ms=3.5)
        ev_exact.append((_ms_to_tb(t + 2.0), 0, apt.EVT_SCENARIO_MARKER, 0, 2, apt.SCENARIO_PHASE_STOP, 0))

        hdr_e, evs_e = apt.parse_prf1_bytes(_pack_prf1(ev_exact))
        sum_e, frames_e, _ = apt.analyze_trace(hdr_e, evs_e)
        mc_e = sum_e["metal_correlation"]
        self.assertEqual(mc_e["binding_source"], "turnip_queue_submit_exact")
        self.assertEqual(mc_e["cpu_time_source"], "THREAD_EXTENDED_INFO")
        self.assertEqual(mc_e["cb_fence_bound_count"], 12)
        self.assertAlmostEqual(mc_e["cb_fence_causal_ok_pct"], 100.0, places=2)
        self.assertEqual(mc_e["cb_fence_rb_before_create_1ms_count"], 0)
        self.assertFalse(mc_e["causal_fence_misbind"])
        self.assertGreaterEqual(len(frames_e), 10)
        self.assertAlmostEqual(frames_e[5].m2v_encode_ms, 2.4, places=2)

    def test_coalesced_multi_cb_and_split_multi_fence_binds(self) -> None:
        ev_list: list[tuple[int, int, int, int, int, int, int]] = []
        t = 100.0
        ev_list.append((_ms_to_tb(t), 0, apt.EVT_SCENARIO_MARKER, 0, 2, apt.SCENARIO_PHASE_START, 0))
        t += 5.0
        flags_true = apt.M2V_FLAG_SPLIT_V2 | apt.M2V_FLAG_COMPOSITOR | apt.M2V_FLAG_ASYNC_ENC | apt.M2V_FLAG_TRUE_THREAD_CPU
        # 10 normal frames + 1 coalesced (CB 700 + CB 701 -> fence 20) + 1 split (CB 702 -> fences 21, 22)
        for i in range(10):
            cb_id = 600 + i
            fence = 1 + i
            ev_list.append((_ms_to_tb(t + 0.5), 200, apt.EVT_METAL_COMMIT, flags_true, cb_id, 0x100, 2))
            ev_list.append((_ms_to_tb(t + 0.8), 200, apt.EVT_M2V_ENCODE_DONE, flags_true, cb_id, 0, (1000 & 0xFFFFFFFF) | (1500 << 32)))
            ev_list.append((_ms_to_tb(t + 0.8), 200, apt.EVT_METAL_CPU_DETAIL, flags_true, cb_id, 700, (50 & 0xFFFFFFFF) | (100 << 32)))
            ev_list.append((_ms_to_tb(t + 1.0), 200, apt.EVT_METAL_CB_FENCE_BIND, 0, cb_id, fence, 1 | (0 << 32) | (1 << 48)))
            t = _emit_simple_frame(ev_list, t_start_ms=t + 0.9, dt_ms=16.67, fence=fence, swap=1 + i, gpu_ms=2.5)
        # Coalesced: CB 700 & CB 701 -> fence 20
        for idx, cid in enumerate((700, 701)):
            ev_list.append((_ms_to_tb(t + 0.3 + idx * 0.2), 200, apt.EVT_METAL_COMMIT, flags_true, cid, 0x100, 1))
            ev_list.append((_ms_to_tb(t + 0.5 + idx * 0.2), 200, apt.EVT_M2V_ENCODE_DONE, flags_true, cid, 0, (800 & 0xFFFFFFFF) | (1200 << 32)))
            ev_list.append((_ms_to_tb(t + 0.5 + idx * 0.2), 200, apt.EVT_METAL_CPU_DETAIL, flags_true, cid, 400, (30 & 0xFFFFFFFF) | (60 << 32)))
            ev_list.append((_ms_to_tb(t + 1.1), 200, apt.EVT_METAL_CB_FENCE_BIND, apt.BIND_FLAG_COALESCED, cid, 20, 2 | (idx << 32) | (2 << 48)))
        t = _emit_simple_frame(ev_list, t_start_ms=t + 1.0, dt_ms=16.67, fence=20, swap=11, gpu_ms=3.0)
        # Split: CB 702 -> fences 21 and 22
        ev_list.append((_ms_to_tb(t + 0.3), 200, apt.EVT_METAL_COMMIT, flags_true, 702, 0x100, 3))
        ev_list.append((_ms_to_tb(t + 0.6), 200, apt.EVT_M2V_ENCODE_DONE, flags_true, 702, 0, (1100 & 0xFFFFFFFF) | (1600 << 32)))
        ev_list.append((_ms_to_tb(t + 0.6), 200, apt.EVT_METAL_CPU_DETAIL, flags_true, 702, 500, (40 & 0xFFFFFFFF) | (80 << 32)))
        ev_list.append((_ms_to_tb(t + 0.8), 200, apt.EVT_METAL_CB_FENCE_BIND, 0, 702, 21, 1 | (0 << 32) | (1 << 48)))
        ev_list.append((_ms_to_tb(t + 3.5), 200, apt.EVT_METAL_CB_FENCE_BIND, 0, 702, 22, 1 | (0 << 32) | (1 << 48)))
        t = _emit_simple_frame(ev_list, t_start_ms=t + 0.7, dt_ms=16.67, fence=21, swap=12, gpu_ms=2.0)
        t = _emit_simple_frame(ev_list, t_start_ms=t + 0.2, dt_ms=16.67, fence=22, swap=13, gpu_ms=2.0)
        ev_list.append((_ms_to_tb(t + 2.0), 0, apt.EVT_SCENARIO_MARKER, 0, 2, apt.SCENARIO_PHASE_STOP, 0))

        hdr, evs = apt.parse_prf1_bytes(_pack_prf1(ev_list))
        summary, _, _ = apt.analyze_trace(hdr, evs)
        mc = summary["metal_correlation"]
        self.assertEqual(mc["binding_source"], "turnip_queue_submit_exact")
        self.assertEqual(mc["coalesced_submit_binds"], 2)
        self.assertEqual(mc["multi_fence_cb_count"], 1)
        self.assertAlmostEqual(mc["cb_fence_causal_ok_pct"], 100.0, places=2)

    def test_stage_latency_async_max_vs_sync_sum_and_wall_preempt_separation(self) -> None:
        # Verify stage-level M2V P95 uses max(enc, caller) for async CBs (NOT enc+caller sum!)
        # and separates true thread CPU time from wall-clock preemption/wait (WALL_DETAIL).
        ev_list: list[tuple[int, int, int, int, int, int, int]] = []
        t = 100.0
        ev_list.append((_ms_to_tb(t), 0, apt.EVT_SCENARIO_MARKER, 0, 2, apt.SCENARIO_PHASE_START, 0))
        t += 5.0
        flags_async = apt.M2V_FLAG_SPLIT_V2 | apt.M2V_FLAG_COMPOSITOR | apt.M2V_FLAG_ASYNC_ENC | apt.M2V_FLAG_TRUE_THREAD_CPU
        flags_wall = flags_async | apt.M2V_FLAG_WALL_DETAIL
        for i in range(12):
            cb_id = 800 + i
            fence = 1 + i
            # True thread CPU: caller=3.0ms, enc=2.0ms -> critical path = max(3.0, 2.0) = 3.0ms!
            # Wall active: caller_wall=19.0ms (16.0ms preempted!), enc_wall=2.5ms
            ev_list.append((_ms_to_tb(t + 0.5), 200, apt.EVT_METAL_COMMIT, flags_async, cb_id, 0x200, 4))
            ev_list.append((_ms_to_tb(t + 0.8), 200, apt.EVT_M2V_ENCODE_DONE, flags_async, cb_id, 0, (2000 & 0xFFFFFFFF) | (3000 << 32)))
            ev_list.append((_ms_to_tb(t + 0.8), 200, apt.EVT_METAL_CPU_DETAIL, flags_async, cb_id, 19500, (100 & 0xFFFFFFFF) | (200 << 32)))
            ev_list.append((_ms_to_tb(t + 0.8), 200, apt.EVT_METAL_CPU_DETAIL, flags_wall, cb_id, 19000, (2500 & 0xFFFFFFFF) | (16000 << 32)))
            ev_list.append((_ms_to_tb(t + 1.0), 200, apt.EVT_METAL_CB_FENCE_BIND, 0, cb_id, fence, 1 | (0 << 32) | (1 << 48)))
            t = _emit_simple_frame(ev_list, t_start_ms=t + 0.9, dt_ms=25.0, fence=fence, swap=1 + i, gpu_ms=4.0)
        ev_list.append((_ms_to_tb(t + 2.0), 0, apt.EVT_SCENARIO_MARKER, 0, 2, apt.SCENARIO_PHASE_STOP, 0))

        hdr, evs = apt.parse_prf1_bytes(_pack_prf1(ev_list))
        summary, frames, _ = apt.analyze_trace(hdr, evs)
        cc = summary["scenarios"]["CONTROL_CENTER"]
        # Stage M2V P95 MUST be ~3.0ms (max of 3.0 & 2.0), NEVER 5.0ms (sum) and NEVER 19.0ms (wall)!
        self.assertAlmostEqual(cc["stage_latencies_ms"]["m2v_encode_ms"]["p95"], 3.0, places=2)
        self.assertAlmostEqual(cc["stage_latencies_ms"]["caller_preempt_or_wait_ms"]["p95"], 16.0, places=2)
        self.assertTrue(frames[5].m2v_true_thread_cpu)
        self.assertAlmostEqual(frames[5].metal_caller_cpu_ms, 3.0, places=2)
        self.assertAlmostEqual(frames[5].caller_wall_ms, 19.0, places=2)
        self.assertAlmostEqual(frames[5].caller_preempt_or_wait_ms, 16.0, places=2)
        # Preemption (16ms) dominates over true CPU (3ms) and GPU (4ms), so NEVER blame M2V_ENCODE_CPU!
        self.assertNotEqual(frames[5].root_cause, "M2V_ENCODE_CPU")

    def test_shader_meta_join_into_top20_gpu_render_passes(self) -> None:
        ev_list: list[tuple[int, int, int, int, int, int, int]] = []
        t = 100.0
        ev_list.append((_ms_to_tb(t), 0, apt.EVT_SCENARIO_MARKER, 0, 2, apt.SCENARIO_PHASE_START, 0))
        t += 5.0
        for i in range(12):
            t = _emit_simple_frame(ev_list, t_start_ms=t, dt_ms=16.67, fence=i + 1, swap=i + 1, gpu_ms=4.0)
        # Emit EVT_SHADER_META (21) for sig12=0xaec
        sig12 = 0xAEC
        sm_flags = (
            apt.SHADER_META_FLAG_GMEM
            | apt.SHADER_META_FLAG_BLEND_EN
            | apt.SHADER_META_FLAG_LOAD_OP_LOAD
            | apt.SHADER_META_FLAG_STORE_OP_STORE
            | apt.SHADER_META_FLAG_UBWC_COLOR
        )
        sm_arg0 = (sig12 & 0xFFF) | ((420 & 0xFFF) << 12) | ((18 & 0xFF) << 24)
        sm_arg1 = (24 & 0xFF) | ((12 & 0xFF) << 8) | ((8 & 0xFF) << 16) | ((44 & 0xFF) << 24)
        sm_aux = (30 & 0xFFF) | ((14 & 0xFFF) << 12) | ((256 & 0xFFFF) << 24) | ((6 & 0xFF) << 40) | ((0xBEEF & 0xFFFF) << 48)
        ev_list.append((_ms_to_tb(110.0), 200, apt.EVT_SHADER_META, sm_flags, sm_arg0, sm_arg1, sm_aux))
        for k in range(5):
            ev_list.append((
                _ms_to_tb(120.0 + k * 5.0),
                200,
                apt.EVT_RENDER_PASS_GPU_SPAN,
                apt.RP_FLAG_GMEM | apt.RP_FLAG_STORE | apt.FLAG_GPU_CLK,
                (3504 << 16) | 2190,
                k + 1,
                (_ms_to_gpu(4.5) & 0xFFFFFF) | (44 << 24) | (6 << 32) | (33 << 44) | (sig12 << 52),
            ))
        ev_list.append((_ms_to_tb(t + 2.0), 0, apt.EVT_SCENARIO_MARKER, 0, 2, apt.SCENARIO_PHASE_STOP, 0))

        hdr, evs = apt.parse_prf1_bytes(_pack_prf1(ev_list))
        summary, _, _ = apt.analyze_trace(hdr, evs)
        top0 = summary["top_gpu_render_passes"][0]
        self.assertEqual(top0["pipeline_sig_hex"], "sig=0xaec")
        sm = top0["shader_meta"]
        self.assertIsNotNone(sm)
        self.assertEqual(sm["fs_instrs"], 420)
        self.assertEqual(sm["fs_tex_cat5"], 18)
        self.assertEqual(sm["fs_max_reg"], 24)
        self.assertEqual(sm["fs_max_half_reg"], 12)
        self.assertEqual(sm["fs_max_waves"], 8)
        self.assertEqual(sm["fs_sstall"], 30)
        self.assertEqual(sm["fs_systall"], 14)
        self.assertEqual(sm["pvtmem_bytes"], 256)
        self.assertEqual(sm["num_samp"], 6)
        self.assertTrue(sm["blend_en"])
        self.assertTrue(sm["ubwc_color"])
        md = apt.render_markdown(summary)
        self.assertIn("`sig=0xaec`", md)
        self.assertIn("420", md)
        self.assertIn("24/12", md)


class TestLeanModeAndCausalAttribution(unittest.TestCase):
    def _pack_with_flags(
        self,
        events: list[tuple[int, int, int, int, int, int, int]],
        hdr_flags: int = apt.HDR_FLAG_ALLOCATED,
    ) -> bytes:
        hdr = apt.PRF1_HEADER_STRUCT.pack(
            apt.PRF1_MAGIC,
            apt.PRF1_VERSION,
            apt.PRF1_HEADER_BYTES,
            apt.PRF1_EVENT_BYTES,
            TB_HZ,
            GPU_HZ,
            65536,
            len(events),
            len(events),
            0,
            0,
            hdr_flags,
            0,
        )
        body = b"".join(apt.PRF1_EVENT_STRUCT.pack(*ev) for ev in events)
        return hdr + body

    def test_reject_impossible_cb_fence_edges_keeps_valid_latch_frames(self) -> None:
        # 24 valid frames so misbind rate stays < 5% (proving the 1.0ms / >5% warning
        # threshold NEVER doubles as an edge admission rule!), plus:
        # - RB at cb_created - 0.5ms -> REJECTED (rb_before_cb_create), frame KEPT, CPU=0
        # - Wrong PID -> REJECTED (pid_mismatch), frame KEPT, CPU=0
        # - Missing RB -> REJECTED (missing_rb_write), counted in cb_fence_edges_unknown
        # - Split submit (1 CB -> 2 fences) & Shared/Coalesced submit (2 CBs -> 1 fence) -> ADMITTED
        ev_list: list[tuple[int, int, int, int, int, int, int]] = []
        t = 100.0
        ev_list.append((_ms_to_tb(t), 0, apt.EVT_SCENARIO_MARKER, 0, 2, apt.SCENARIO_PHASE_START, 0))
        t += 5.0
        flags_true = (
            apt.M2V_FLAG_SPLIT_V2
            | apt.M2V_FLAG_COMPOSITOR
            | apt.M2V_FLAG_ASYNC_ENC
            | apt.M2V_FLAG_TRUE_THREAD_CPU
        )
        fence = 1
        swap = 1
        cb_id = 100

        # 24 normal valid frames (exact causal binds)
        for _ in range(24):
            ev_list.append((_ms_to_tb(t + 0.4), 200, apt.EVT_METAL_COMMIT, flags_true, cb_id, 0x100, 1))
            ev_list.append((_ms_to_tb(t + 0.7), 200, apt.EVT_M2V_ENCODE_DONE, flags_true, cb_id, 0, 900 | (500 << 32)))
            ev_list.append((_ms_to_tb(t + 0.7), 200, apt.EVT_METAL_CPU_DETAIL, flags_true, cb_id, 500, 50 | (100 << 32)))
            ev_list.append((_ms_to_tb(t + 1.0), 200, apt.EVT_METAL_CB_FENCE_BIND, 0, cb_id, fence, 1 | (0 << 32) | (1 << 48)))
            t = _emit_simple_frame(ev_list, t_start_ms=t + 0.8, dt_ms=16.67, fence=fence, swap=swap, gpu_ms=3.0)
            fence += 1
            swap += 1
            cb_id += 1

        # Edge case 1: RB at cb_created - 0.5ms (within 1ms warn window, MUST still reject!)
        bad_time_fence = fence
        t_bad_start = t
        # _emit_simple_frame places KMD_RB_WRITE at t_end - latch(1.0) - gpu(3.5) - qwait(0.2) = t_start + 15.3ms
        t = _emit_simple_frame(ev_list, t_start_ms=t_bad_start, dt_ms=20.0, fence=bad_time_fence, swap=swap, gpu_ms=3.5)
        t_rb_bad = t_bad_start + 15.3
        # CB created at t_rb_bad + 0.5ms (rb_write - create = -0.5ms!) with huge bogus 80ms CPU
        ev_list.append((_ms_to_tb(t_rb_bad + 0.5), 200, apt.EVT_METAL_COMMIT, flags_true, cb_id, 0x100, 1))
        ev_list.append((_ms_to_tb(t_rb_bad + 1.5), 200, apt.EVT_M2V_ENCODE_DONE, flags_true, cb_id, 0, 80000 | (1000 << 32)))
        ev_list.append((_ms_to_tb(t_rb_bad + 1.5), 200, apt.EVT_METAL_CPU_DETAIL, flags_true, cb_id, 1000, 50 | (100 << 32)))
        ev_list.append((_ms_to_tb(t_rb_bad + 1.6), 200, apt.EVT_METAL_CB_FENCE_BIND, 0, cb_id, bad_time_fence, 1 | (0 << 32) | (1 << 48)))
        fence += 1
        swap += 1
        cb_id += 1

        # Edge case 2: Wrong PID (CB pid=350 bound to compositor fence pid=200) -> pid_mismatch
        bad_pid_fence = fence
        ev_list.append((_ms_to_tb(t + 0.3), 350, apt.EVT_METAL_COMMIT, apt.M2V_FLAG_SPLIT_V2 | apt.M2V_FLAG_TRUE_THREAD_CPU, cb_id, 0x200, 1))
        ev_list.append((_ms_to_tb(t + 0.6), 350, apt.EVT_M2V_ENCODE_DONE, apt.M2V_FLAG_SPLIT_V2 | apt.M2V_FLAG_TRUE_THREAD_CPU, cb_id, 0, 45000 | (500 << 32)))
        ev_list.append((_ms_to_tb(t + 0.6), 350, apt.EVT_METAL_CPU_DETAIL, apt.M2V_FLAG_SPLIT_V2 | apt.M2V_FLAG_TRUE_THREAD_CPU, cb_id, 400, 20 | (40 << 32)))
        ev_list.append((_ms_to_tb(t + 1.0), 350, apt.EVT_METAL_CB_FENCE_BIND, 0, cb_id, bad_pid_fence, 1 | (0 << 32) | (1 << 48)))
        t = _emit_simple_frame(ev_list, t_start_ms=t + 0.8, dt_ms=17.2, fence=bad_pid_fence, swap=swap, gpu_ms=3.2)
        fence += 1
        swap += 1
        cb_id += 1

        # Edge case 3: Missing RB event (CB bound to non-existent fence 99999)
        ev_list.append((_ms_to_tb(t + 0.2), 200, apt.EVT_METAL_COMMIT, flags_true, cb_id, 0x100, 1))
        ev_list.append((_ms_to_tb(t + 0.5), 200, apt.EVT_M2V_ENCODE_DONE, flags_true, cb_id, 0, 1200 | (600 << 32)))
        ev_list.append((_ms_to_tb(t + 0.5), 200, apt.EVT_METAL_CPU_DETAIL, flags_true, cb_id, 400, 20 | (40 << 32)))
        ev_list.append((_ms_to_tb(t + 0.6), 200, apt.EVT_METAL_CB_FENCE_BIND, 0, cb_id, 99999, 1 | (0 << 32) | (1 << 48)))
        cb_id += 1

        # Edge case 4: Shared/coalesced submit (2 CBs -> 1 valid fence)
        coal_fence = fence
        for idx in range(2):
            ev_list.append((_ms_to_tb(t + 0.2 + idx * 0.1), 200, apt.EVT_METAL_COMMIT, flags_true, cb_id + idx, 0x100, 1))
            ev_list.append((_ms_to_tb(t + 0.5 + idx * 0.1), 200, apt.EVT_M2V_ENCODE_DONE, flags_true, cb_id + idx, 0, 1100 | (400 << 32)))
            ev_list.append((_ms_to_tb(t + 0.5 + idx * 0.1), 200, apt.EVT_METAL_CPU_DETAIL, flags_true, cb_id + idx, 350, 20 | (40 << 32)))
            ev_list.append((_ms_to_tb(t + 0.9), 200, apt.EVT_METAL_CB_FENCE_BIND, apt.BIND_FLAG_COALESCED, cb_id + idx, coal_fence, 2 | (idx << 32) | (2 << 48)))
        t = _emit_simple_frame(ev_list, t_start_ms=t + 0.8, dt_ms=16.67, fence=coal_fence, swap=swap, gpu_ms=3.0)
        fence += 1
        swap += 1
        cb_id += 2

        # Edge case 5: Split submit (1 CB -> 2 valid fences)
        split_f1, split_f2 = fence, fence + 1
        ev_list.append((_ms_to_tb(t + 0.2), 200, apt.EVT_METAL_COMMIT, flags_true, cb_id, 0x100, 2))
        ev_list.append((_ms_to_tb(t + 0.5), 200, apt.EVT_M2V_ENCODE_DONE, flags_true, cb_id, 0, 1400 | (700 << 32)))
        ev_list.append((_ms_to_tb(t + 0.5), 200, apt.EVT_METAL_CPU_DETAIL, flags_true, cb_id, 400, 20 | (40 << 32)))
        ev_list.append((_ms_to_tb(t + 0.9), 200, apt.EVT_METAL_CB_FENCE_BIND, 0, cb_id, split_f1, 1 | (0 << 32) | (1 << 48)))
        ev_list.append((_ms_to_tb(t + 2.5), 200, apt.EVT_METAL_CB_FENCE_BIND, 0, cb_id, split_f2, 1 | (0 << 32) | (1 << 48)))
        t = _emit_simple_frame(ev_list, t_start_ms=t + 0.8, dt_ms=16.67, fence=split_f1, swap=swap, gpu_ms=2.2)
        t = _emit_simple_frame(ev_list, t_start_ms=t + 0.2, dt_ms=16.67, fence=split_f2, swap=swap + 1, gpu_ms=2.2)
        ev_list.append((_ms_to_tb(t + 2.0), 0, apt.EVT_SCENARIO_MARKER, 0, 2, apt.SCENARIO_PHASE_STOP, 0))

        hdr, evs = apt.parse_prf1_bytes(_pack_prf1(ev_list))
        summary, frames, _ = apt.analyze_trace(hdr, evs)
        self.assertTrue(summary["validity"]["valid"])
        mc = summary["metal_correlation"]
        # 24 normal + 1 bad_time + 1 bad_pid + 1 missing_rb + 2 coalesced + 2 split = 31 edges total
        self.assertEqual(mc["cb_fence_edges_total"], 31)
        self.assertEqual(mc["cb_fence_edges_admitted"], 28)
        self.assertEqual(mc["cb_fence_edges_rejected"], 3)
        self.assertEqual(mc["cb_fence_edges_checked"], 29)  # 28 admitted + 1 rb_before_cb_create
        self.assertEqual(mc["cb_fence_edges_unknown"], 1)   # missing_rb_write
        self.assertEqual(mc["cb_fence_rejected_reasons"], {
            "missing_rb_write": 1,
            "pid_mismatch": 1,
            "rb_before_cb_create": 1,
        })
        # Warning threshold was NOT crossed (0 >1ms violations, 0%), yet the -0.5ms edge was STILL rejected!
        self.assertFalse(mc["causal_fence_misbind"])

        by_fence = {f.fence_id: f for f in frames}
        # Both bad-edge frames MUST stay in frame_records with valid latch/GPU metrics and 0 bogus CPU!
        self.assertIn(bad_time_fence, by_fence)
        f_bad_time = by_fence[bad_time_fence]
        self.assertAlmostEqual(f_bad_time.frame_time_ms, 20.0, places=2)
        self.assertAlmostEqual(f_bad_time.gpu_exec_ms, 3.5, places=2)
        self.assertEqual(f_bad_time.m2v_encode_ms, 0.0)
        self.assertEqual(f_bad_time.rejected_cb_edges, 1)

        self.assertIn(bad_pid_fence, by_fence)
        f_bad_pid = by_fence[bad_pid_fence]
        self.assertAlmostEqual(f_bad_pid.frame_time_ms, 18.0, places=2)
        self.assertEqual(f_bad_pid.m2v_encode_ms, 0.0)
        self.assertEqual(f_bad_pid.rejected_cb_edges, 1)

        # Coalesced (2 CBs * 1.1ms = 2.2ms) & split (1 CB = 1.4ms on first fence, not double-counted on 2nd)
        self.assertAlmostEqual(by_fence[coal_fence].m2v_encode_ms, 2.2, places=2)
        self.assertAlmostEqual(by_fence[split_f1].m2v_encode_ms, 1.4, places=2)
        self.assertEqual(by_fence[split_f2].m2v_encode_ms, 0.0)

    def test_causal_misbind_keeps_25ms_latch_rejects_308ms_cpu(self) -> None:
        # Synthetic reproduction of a causal-order misbind where a later CB is mistakenly
        # tagged with an earlier fence (CONTROL_CENTER, DPU_LATCH dt=25.0265ms, fence=5287, RB=25314.378ms,
        # GPU=5.902ms, latch_wait=8.3752ms, legacy inline CB 3188 created at 25320.695ms with
        # 308.705ms enc CPU and 309.846ms lifetime -> rb_write - create = -6.317ms!).
        ev_list: list[tuple[int, int, int, int, int, int, int]] = []
        t0 = 25000.0
        ev_list.append((_ms_to_tb(t0), 0, apt.EVT_SCENARIO_MARKER, 0, 2, apt.SCENARIO_PHASE_START, 0))
        t = 25130.0
        for i in range(11):
            t = _emit_simple_frame(ev_list, t_start_ms=t, dt_ms=14.0, fence=5275 + i, swap=5275 + i, gpu_ms=4.0)
        # Anchor frame immediately preceding frame 2226 at 25303.6980ms
        t_prev_latch = 25303.6980
        ev_list.append((_ms_to_tb(t_prev_latch - 10.0), 64, apt.EVT_KMD_RB_WRITE, 0x107, 5286, 1 | (8 << 16), 256 << 32))
        ev_list.append((_ms_to_tb(t_prev_latch - 5.0), 0, apt.EVT_FENCE_IRQ, apt.FLAG_IRQ_CTX | 1, 5286, 50, _ms_to_tb(0.05)))
        ev_list.append((_ms_to_tb(t_prev_latch - 5.0), 64, apt.EVT_GPU_EXEC_SPAN, apt.FLAG_GPU_CLK | 0x107, 5286, 4000, _ms_to_gpu(4.0)))
        ev_list.append((_ms_to_tb(t_prev_latch - 5.0), 0, apt.EVT_DPU_FLIP_SUBMIT, 0x2001, 5286, 5286, (5286 << 48) | (100 << 32) | 100))
        ev_list.append((_ms_to_tb(t_prev_latch), 0, apt.EVT_DPU_LATCH, 0x0001, 5286, 5286, (180 << 48) | 5000))

        # Frame 2226 itself: latch at 25328.7245ms (dt=25.0265ms), RB=25314.378ms, GPU=5.902ms, latch_wait=8.3752ms
        t_rb = 25314.3780
        t_gpu_done = t_rb + 5.9020
        t_flip = 25328.7245 - 8.3752
        t_latch = 25328.7245
        ev_list.append((_ms_to_tb(t_rb - 0.05), 64, apt.EVT_KMD_SUBMIT_ENTER, 0x107, 1 | (1 << 16), 1, 1))
        ev_list.append((_ms_to_tb(t_rb), 64, apt.EVT_KMD_RB_WRITE, 0x107, 5287, 1 | (8 << 16), 256 << 32))
        ev_list.append((_ms_to_tb(t_gpu_done), 0, apt.EVT_FENCE_IRQ, apt.FLAG_IRQ_CTX | 1, 5287, 50, _ms_to_tb(0.05)))
        ev_list.append((_ms_to_tb(t_gpu_done + 10.0), 64, apt.EVT_GPU_EXEC_SPAN, apt.FLAG_GPU_CLK | 0x107, 5287, 5902, _ms_to_gpu(5.902)))
        ev_list.append((_ms_to_tb(t_flip), 0, apt.EVT_DPU_FLIP_SUBMIT, 0x2001, 5287, 5287, (5287 << 48) | (100 << 32) | 100))
        ev_list.append((_ms_to_tb(t_latch), 0, apt.EVT_DPU_LATCH, 0x0001, 5287, 5287, (180 << 48) | 8375))

        # Stale legacy inline CB 3188 bound to fence 5287, committed at 25629.831ms, encode_done at 25630.541ms,
        # cb_lifetime = 309.846ms -> inferred created_ts = 25320.695ms (6.317ms AFTER RB 25314.378ms!)
        flags_leg = apt.M2V_FLAG_SPLIT_V2 | apt.M2V_FLAG_COMPOSITOR | apt.M2V_FLAG_ASYNC_ENC
        ev_list.append((_ms_to_tb(25629.831), 64, apt.EVT_METAL_COMMIT, flags_leg, 3188, 0x400, (5287 << 32) | 1))
        ev_list.append((_ms_to_tb(25630.541), 64, apt.EVT_M2V_ENCODE_DONE, flags_leg, 3188, 5287, 308705 | (1141 << 32)))
        ev_list.append((_ms_to_tb(25630.541), 64, apt.EVT_METAL_CPU_DETAIL, flags_leg, 3188, 309846, 50 | (710 << 32)))
        ev_list.append((_ms_to_tb(25640.0), 0, apt.EVT_SCENARIO_MARKER, 0, 2, apt.SCENARIO_PHASE_STOP, 0))

        hdr, evs = apt.parse_prf1_bytes(_pack_prf1(ev_list))
        summary, frames, _ = apt.analyze_trace(hdr, evs)
        self.assertTrue(summary["validity"]["valid"])
        matches = [f for f in frames if f.fence_id == 5287]
        self.assertEqual(len(matches), 1)
        f2226 = matches[0]
        # Must KEEP the valid 25.03ms latch frame and REJECT the impossible 308.70ms CPU attribution!
        self.assertAlmostEqual(f2226.frame_time_ms, 25.0265, places=3)
        self.assertAlmostEqual(f2226.gpu_exec_ms, 5.902, places=3)
        self.assertAlmostEqual(f2226.dpu_latch_wait_ms, 8.3752, places=3)
        self.assertEqual(f2226.m2v_encode_ms, 0.0)
        self.assertEqual(f2226.metal_encode_cpu_ms, 0.0)
        self.assertEqual(f2226.metal_cb_lifetime_ms, 0.0)
        self.assertEqual(f2226.rejected_cb_edges, 1)
        self.assertNotEqual(f2226.root_cause, "M2V_ENCODE_CPU")
        self.assertEqual(f2226.root_cause, "DPU_LATCH_OVERSHOOT")
        mc = summary["metal_correlation"]
        self.assertEqual(mc["cb_fence_rejected_reasons"].get("rb_before_cb_create"), 1)
        self.assertEqual(mc["cb_fence_edges_admitted"], 0)

    def test_explicit_phase_submarkers_and_touch_delta_fallback_with_excess_time(self) -> None:
        ev_list: list[tuple[int, int, int, int, int, int, int]] = []
        t = 100.0
        fence = 1
        swap = 1

        # Scenario 1: MULTITASK_SWITCH (sid=4) with NO explicit phase markers (touch-delta fallback mode)
        # Moving drag -> 12 zero-delta repeated MOVEs across a 400.015ms hold interval + RELEASE -> inertia
        ev_list.append((_ms_to_tb(t), 0, apt.EVT_SCENARIO_MARKER, 0, 4, apt.SCENARIO_PHASE_START, 0))
        t += 5.0
        # Anchor latch + DOWN at (1752, 2100)
        ev_list.append((_ms_to_tb(t + 0.5), 0, apt.EVT_TOUCH_REPORT, 0, (1752 << 16) | 2100, _touch_arg1(1, 1), 1))
        t = _emit_simple_frame(ev_list, t_start_ms=t, dt_ms=10.0, fence=fence, swap=swap, gpu_ms=2.0)
        fence += 1
        swap += 1
        # 5 moving drag frames (y changes by -50px each frame, 1 frame is 50ms -> 16.67ms excess!)
        for k in range(5):
            y_pos = 2050 - k * 50
            dt = 50.0 if k == 2 else 16.67
            ev_list.append((_ms_to_tb(t + 2.0), 0, apt.EVT_TOUCH_REPORT, 0, (1752 << 16) | y_pos, _touch_arg1(1, 2), 2 + k))
            t = _emit_simple_frame(ev_list, t_start_ms=t, dt_ms=dt, fence=fence, swap=swap, gpu_ms=2.5)
            fence += 1
            swap += 1
        # 400.015ms constant hold with 12 zero-delta MOVE reports at (1752, 1850) + RELEASE
        t_hold_start = t
        for m in range(12):
            ev_list.append((_ms_to_tb(t_hold_start + 10.0 + m * 25.0), 0, apt.EVT_TOUCH_REPORT, 0, (1752 << 16) | 1850, _touch_arg1(1, 2), 20 + m))
        ev_list.append((_ms_to_tb(t_hold_start + 315.0), 0, apt.EVT_TOUCH_REPORT, 0, (1752 << 16) | 1850, _touch_arg1(0, 3), 32))
        t = _emit_simple_frame(ev_list, t_start_ms=t_hold_start, dt_ms=400.015, fence=fence, swap=swap, gpu_ms=2.5)
        fence += 1
        swap += 1
        # 3 post-release inertia frames (within 250ms of release)
        for _ in range(3):
            t = _emit_simple_frame(ev_list, t_start_ms=t, dt_ms=16.67, fence=fence, swap=swap, gpu_ms=2.0)
            fence += 1
            swap += 1
        ev_list.append((_ms_to_tb(t + 2.0), 0, apt.EVT_SCENARIO_MARKER, 0, 4, apt.SCENARIO_PHASE_STOP, 0))
        t += 100.0

        # Scenario 2: TODAY_VIEW (sid=3) with EXPLICIT phase sub-markers (arg1 == 3) + substeps!
        ev_list.append((_ms_to_tb(t), 0, apt.EVT_SCENARIO_MARKER, 0, 3, apt.SCENARIO_PHASE_START, 0))
        t += 5.0
        # Anchor frame
        t = _emit_simple_frame(ev_list, t_start_ms=t, dt_ms=10.0, fence=fence, swap=swap, gpu_ms=2.0)
        fence += 1
        swap += 1
        # Explicit DRAG + OPEN substep (4 frames, one 43.33ms -> exactly 10.0ms excess)
        ev_list.append((_ms_to_tb(t + 0.1), 0, apt.EVT_SCENARIO_MARKER, 0, 3, apt.SCENARIO_PHASE_TRANSITION, (2 & 0xFF) | (1 << 8)))
        for k in range(4):
            dt = 43.33 if k == 1 else 16.67
            t = _emit_simple_frame(ev_list, t_start_ms=t, dt_ms=dt, fence=fence, swap=swap, gpu_ms=2.5)
            fence += 1
            swap += 1
        # Explicit INERTIA + FLICK_UP substep (4 frames at 10.0ms -> 0 excess)
        ev_list.append((_ms_to_tb(t + 0.1), 0, apt.EVT_SCENARIO_MARKER, 0, 3, apt.SCENARIO_PHASE_TRANSITION, (5 & 0xFF) | (3 << 8)))
        for _ in range(4):
            t = _emit_simple_frame(ev_list, t_start_ms=t, dt_ms=10.0, fence=fence, swap=swap, gpu_ms=2.0)
            fence += 1
            swap += 1
        ev_list.append((_ms_to_tb(t + 2.0), 0, apt.EVT_SCENARIO_MARKER, 0, 3, apt.SCENARIO_PHASE_STOP, 0))

        hdr, evs = apt.parse_prf1_bytes(_pack_prf1(ev_list))
        summary, frames, _ = apt.analyze_trace(hdr, evs)
        self.assertTrue(summary["validity"]["valid"])
        self.assertEqual(summary["header"]["phase_marker_count"], 2)

        mt = summary["scenarios"]["MULTITASK_SWITCH"]
        self.assertEqual(mt["phase_source"], "touch_delta_fallback")
        self.assertIn("drag", mt["phases"])
        self.assertIn("constant_hold", mt["phases"])
        self.assertIn("inertia", mt["phases"])
        # 400.015ms hold interval MUST be preserved (not erased!), classified as constant_hold
        hold_frames = [f for f in frames if f.scenario_name == "MULTITASK_SWITCH" and f.phase == "constant_hold"]
        self.assertEqual(len(hold_frames), 1)
        self.assertAlmostEqual(hold_frames[0].frame_time_ms, 400.015, places=3)
        self.assertTrue(hold_frames[0].active_gesture)
        self.assertEqual(hold_frames[0].touch_stationary_moves, 12)
        self.assertEqual(hold_frames[0].touch_displacement_px, 0.0)
        # Excess time check on constant_hold: (400.015 - 33.33) = 366.685ms
        self.assertAlmostEqual(mt["phases"]["constant_hold"]["excess_time_gt_33_33ms_ms"], 366.685, places=2)
        # Drag excess time: (50.0 - 33.33) = 16.67ms
        self.assertAlmostEqual(mt["phases"]["drag"]["excess_time_gt_33_33ms_ms"], 16.67, places=2)

        tv = summary["scenarios"]["TODAY_VIEW"]
        self.assertEqual(tv["phase_source"], "explicit_marker")
        self.assertEqual(tv["phases"]["drag"]["frame_count"], 4)
        self.assertEqual(tv["phases"]["inertia"]["frame_count"], 4)
        self.assertIn("open", tv["substeps"])
        self.assertIn("flick_up", tv["substeps"])
        # Exact excess time for TODAY_VIEW drag: 43.33 - 33.33 = 10.0ms over (43.33 + 3*16.67) = 93.34ms
        self.assertAlmostEqual(tv["phases"]["drag"]["excess_time_gt_33_33ms_ms"], 10.0, places=3)
        expected_rate = 10.0 / (93.34 / 60000.0)
        self.assertAlmostEqual(tv["phases"]["drag"]["excess_time_ms_per_min"], expected_rate, places=1)
        md = apt.render_markdown(summary)
        self.assertIn("## Per-Phase Breakdown", md)
        self.assertIn("`constant_hold`", md)

    def _build_five_scene_trace(self, *, hdr_flags: int = apt.HDR_FLAG_ALLOCATED) -> tuple[apt.PerfHeader, list[apt.PerfEvent], bytes]:
        ev_list: list[tuple[int, int, int, int, int, int, int]] = []
        t = 100.0
        fence = 1
        swap = 1
        # (scenario_id, frame_dts_ms)
        plan = [
            (1, [10.0, 10.0, 10.0, 10.0, 20.0]),  # HOME_SWIPE: 5 frames, sum=60ms
            (2, [10.0, 10.0, 20.0, 20.0, 40.0]),  # CONTROL_CENTER: 5 frames, sum=100ms
            (3, [10.0, 10.0, 10.0, 15.0, 15.0]),  # TODAY_VIEW: 5 frames, sum=60ms
            (4, [10.0, 15.0, 15.0, 20.0, 50.0]),  # MULTITASK_SWITCH: 5 frames, sum=110ms
            (5, [8.33, 8.33, 8.33, 8.33, 8.33]),  # VERTICAL_SCROLL: 5 frames (excluded from 4-scene!)
        ]
        for sid, dts in plan:
            ev_list.append((_ms_to_tb(t), 0, apt.EVT_SCENARIO_MARKER, 0, sid, apt.SCENARIO_PHASE_START, 0))
            t += 5.0
            # Anchor frame with touch down so all subsequent frames are active_gesture=True
            ev_list.append((_ms_to_tb(t + 1.0), 0, apt.EVT_TOUCH_REPORT, 0, (1000 << 16) | 1000, _touch_arg1(1, 1), swap))
            t = _emit_simple_frame(ev_list, t_start_ms=t, dt_ms=10.0, fence=fence, swap=swap, gpu_ms=2.0)
            fence += 1
            swap += 1
            for k, dt in enumerate(dts):
                ev_list.append((_ms_to_tb(t + 1.0), 0, apt.EVT_TOUCH_REPORT, 0, (1000 << 16) | (1050 + k * 20), _touch_arg1(1, 2), swap))
                t = _emit_simple_frame(ev_list, t_start_ms=t, dt_ms=dt, fence=fence, swap=swap, gpu_ms=2.0)
                fence += 1
                swap += 1
            ev_list.append((_ms_to_tb(t + 0.5), 0, apt.EVT_TOUCH_REPORT, 0, (1000 << 16) | 1200, _touch_arg1(0, 3), swap))
            ev_list.append((_ms_to_tb(t + 2.0), 0, apt.EVT_SCENARIO_MARKER, 0, sid, apt.SCENARIO_PHASE_STOP, 0))
            t += 200.0
        raw = self._pack_with_flags(ev_list, hdr_flags=hdr_flags)
        hdr, evs = apt.parse_prf1_bytes(raw)
        return hdr, evs, raw

    def test_four_scene_pooled_continuity_exact_math(self) -> None:
        hdr, evs, _ = self._build_five_scene_trace()
        summary, _, _ = apt.analyze_trace(hdr, evs)
        fsc = summary["four_scene_pooled_continuity"]
        self.assertTrue(fsc["complete"])
        self.assertEqual(fsc["scenarios_included"], ["HOME_SWIPE", "CONTROL_CENTER", "TODAY_VIEW", "MULTITASK_SWITCH"])
        self.assertEqual(fsc["scenarios_missing"], [])
        # 20 frames across the 4 scenes (excluding VERTICAL_SCROLL), sum(dt_ms) = 60+100+60+110 = 330ms
        self.assertEqual(fsc["frame_count"], 20)
        self.assertAlmostEqual(fsc["pooled_fps"], round(1000.0 * 20 / 330.0, 2), places=2)
        self.assertAlmostEqual(fsc["max_ms"], 50.0, places=2)
        self.assertGreater(fsc["p99_ms"], 40.0)
        # Excess >33.33ms: (40-33.33) + (50-33.33) = 23.34ms
        self.assertAlmostEqual(fsc["excess_time_gt_33_33ms_ms"], 23.34, places=2)
        self.assertEqual(fsc["raw"]["frame_count"], 20)

    def test_settings_foreground_verification_negative_and_positive_fixtures(self) -> None:
        hdr, evs, _ = self._build_five_scene_trace()

        with tempfile.TemporaryDirectory(prefix="tb376fc-fg-ev-") as td:
            tdir = Path(td)
            valid_ev = tdir / "visual_summary.json"
            valid_ev.write_text(
                json.dumps(
                    {
                        "status": None,
                        "validation": {"valid": True, "status": "VALID", "reasons": []},
                        "frames": [
                            {"tag": 61, "name": "tag61_home_start", "flips": 200},
                            {"tag": 65, "name": "tag65_settings_start", "flips": 1200},
                            {"tag": 66, "name": "tag66_settings_end", "flips": 2400},
                        ],
                    }
                ),
                encoding="utf-8",
            )

            # 1. Positive fixture: verified foreground Settings with real on-disk VALID visual_summary.json
            ok_manifest = {
                "foreground_settings": {
                    "applicable": True,
                    "status": "verified",
                    "verified": True,
                    "valid_for_vertical_scroll": True,
                    "safari_suspected": False,
                    "evidence": str(valid_ev),
                }
            }
            sum_ok, _, _ = apt.analyze_trace(hdr, evs, manifest=ok_manifest, require_settings_foreground=True)
            self.assertTrue(sum_ok["validity"]["valid"])
            self.assertTrue(sum_ok["validity"]["vertical_scroll_valid"])
            self.assertTrue(sum_ok["validity"]["four_scene_valid"])
            self.assertTrue(sum_ok["validity"]["five_scene_valid"])
            self.assertEqual(sum_ok["scenarios"]["VERTICAL_SCROLL"]["validity"]["status"], "VALID")
            self.assertTrue(sum_ok["settings_foreground_verification"]["evidence_valid"])

            # 2. Negative fixture: Safari in foreground -> INVALID for VERTICAL_SCROLL & 5-scene!
            safari_manifest = {
                "foreground_settings": {
                    "applicable": True,
                    "status": "safari",
                    "verified": False,
                    "valid_for_vertical_scroll": False,
                    "safari_suspected": True,
                    "evidence": "safari_tab_bar_detected",
                }
            }
            sum_safari, _, _ = apt.analyze_trace(hdr, evs, manifest=safari_manifest, require_settings_foreground=True)
            self.assertFalse(sum_safari["validity"]["valid"])
            self.assertEqual(sum_safari["validity"]["status"], "INVALID")
            self.assertFalse(sum_safari["validity"]["vertical_scroll_valid"])
            self.assertFalse(sum_safari["validity"]["five_scene_valid"])
            self.assertTrue(sum_safari["validity"]["four_scene_valid"])
            self.assertEqual(sum_safari["scenarios"]["VERTICAL_SCROLL"]["validity"]["status"], "INVALID")
            self.assertTrue(any("safari" in r.lower() for r in sum_safari["validity"]["invalid_reasons"]))

            # 3. Negative fixture: unknown / missing manifest with require_settings_foreground=True
            sum_unk, _, _ = apt.analyze_trace(hdr, evs, manifest=None, require_settings_foreground=True)
            self.assertFalse(sum_unk["validity"]["valid"])
            self.assertFalse(sum_unk["validity"]["vertical_scroll_valid"])
            self.assertFalse(sum_unk["validity"]["five_scene_valid"])

            # 4. Negative fixture: process_exists_only=True is NOT sufficient proof of foreground Settings
            proc_only_manifest = {
                "foreground_settings": {
                    "status": "verified",
                    "verified": True,
                    "process_exists_only": True,
                    "evidence": str(valid_ev),
                }
            }
            sum_proc, _, _ = apt.analyze_trace(hdr, evs, manifest=proc_only_manifest, require_settings_foreground=True)
            self.assertFalse(sum_proc["validity"]["valid"])
            self.assertFalse(sum_proc["validity"]["vertical_scroll_valid"])

            # 5. End-to-end A/B comparator check: Safari-foreground variant MUST be INVALID (never a Settings win!)
            report = cab.compare_variants(
                {
                    "A": [("a1.json", sum_ok), ("a2.json", sum_ok)],
                    "B_safari": [("b1.json", sum_safari), ("b2.json", sum_safari)],
                },
                baseline_name="A",
            )
            self.assertEqual(report["variants"]["B_safari"]["verdict"], "INVALID")
            with self.assertRaises(cab.InvalidBaselineError):
                cab.compare_variants({"A": [("a1.json", sum_safari)]}, baseline_name="A")

    def test_scoped_shader_meta_v2_separation_and_collision_detection(self) -> None:
        ev_list: list[tuple[int, int, int, int, int, int, int]] = []
        t = 100.0
        ev_list.append((_ms_to_tb(t), 0, apt.EVT_SCENARIO_MARKER, 0, 2, apt.SCENARIO_PHASE_START, 0))
        t += 5.0
        for i in range(12):
            t = _emit_simple_frame(ev_list, t_start_ms=t, dt_ms=16.67, fence=i + 1, swap=i + 1, gpu_ms=3.0)

        # 1. V2 static SHADER_META (pid=200, sig=0x3A7, hash24=0xCAFE42) + V2 per-pass RP_GPU_SPAN
        sig_ok = 0x3A7
        sm_v2_arg0 = sig_ok | (192 << 12) | (8 << 24)
        sm_v2_arg1 = 16 | (0 << 8) | (12 << 16) | (0x42 << 24)  # shaderHashLo8 = 0x42
        sm_v2_aux = 12 | (6 << 12) | (0 << 24) | (4 << 40) | (0xCAFE << 48)
        ev_list.append((_ms_to_tb(110.0), 200, apt.EVT_SHADER_META, apt.SHADER_META_FLAG_STATIC_V2, sm_v2_arg0, sm_v2_arg1, sm_v2_aux))
        ev_list.append((
            _ms_to_tb(120.0),
            200,
            apt.EVT_RENDER_PASS_GPU_SPAN,
            apt.RP_FLAG_GMEM | apt.RP_FLAG_STORE | apt.RP_FLAG_UBWC_COLOR | apt.RP_FLAG_BLEND_EN | apt.RP_FLAG_HAS_DEPTH | apt.RP_FLAG_PASS_FLAGS_V2 | apt.FLAG_GPU_CLK,
            (3504 << 16) | 2190,
            1,
            (_ms_to_gpu(5.0) & 0xFFFFFF) | (44 << 24) | (6 << 32) | (33 << 44) | (sig_ok << 52),
        ))

        # 2. Cross-PID isolation: PID 300 emits SHADER_META for sig=0x555, PID 200 emits RP span for sig=0x555
        sig_xpid = 0x555
        ev_list.append((_ms_to_tb(111.0), 300, apt.EVT_SHADER_META, apt.SHADER_META_FLAG_STATIC_V2, sig_xpid | (88 << 12) | (2 << 24), 8 | (16 << 16) | (0x11 << 24), 4 | (2 << 12) | (0x1234 << 48)))
        ev_list.append((
            _ms_to_tb(121.0),
            200,
            apt.EVT_RENDER_PASS_GPU_SPAN,
            apt.RP_FLAG_SYSMEM | apt.RP_FLAG_STORE | apt.RP_FLAG_PASS_FLAGS_V2 | apt.FLAG_GPU_CLK,
            (2880 << 16) | 1800,
            2,
            (_ms_to_gpu(4.0) & 0xFFFFFF) | (44 << 24) | (4 << 32) | (0 << 44) | (sig_xpid << 52),
        ))

        # 3. Same-PID 12-bit sig collision: PID 200 emits TWO distinct static shaders with sig=0x777
        sig_coll = 0x777
        ev_list.append((_ms_to_tb(112.0), 200, apt.EVT_SHADER_META, apt.SHADER_META_FLAG_STATIC_V2, sig_coll | (100 << 12) | (4 << 24), 10 | (16 << 16) | (0xAA << 24), 5 | (3 << 12) | (0xAAAA << 48)))
        ev_list.append((_ms_to_tb(113.0), 200, apt.EVT_SHADER_META, apt.SHADER_META_FLAG_STATIC_V2, sig_coll | (240 << 12) | (9 << 24), 20 | (8 << 16) | (0xBB << 24), 15 | (9 << 12) | (0xBBBB << 48)))
        ev_list.append((
            _ms_to_tb(122.0),
            200,
            apt.EVT_RENDER_PASS_GPU_SPAN,
            apt.RP_FLAG_GMEM | apt.RP_FLAG_LOAD | apt.RP_FLAG_STORE | apt.RP_FLAG_PASS_FLAGS_V2 | apt.FLAG_GPU_CLK,
            (1754 << 16) | 1098,
            3,
            (_ms_to_gpu(3.0) & 0xFFFFFF) | (44 << 24) | (3 << 32) | (12 << 44) | (sig_coll << 52),
        ))
        ev_list.append((_ms_to_tb(t + 2.0), 0, apt.EVT_SCENARIO_MARKER, 0, 2, apt.SCENARIO_PHASE_STOP, 0))

        hdr, evs = apt.parse_prf1_bytes(_pack_prf1(ev_list))
        summary, _, _ = apt.analyze_trace(hdr, evs)
        by_sig = {r["pipeline_sig12"]: r for r in summary["top_gpu_render_passes"]}

        # V2 separation: static metadata in shader_meta, per-pass flags in pass_flags
        r_ok = by_sig[sig_ok]
        self.assertEqual(r_ok["shader_meta_status"], "MATCHED")
        self.assertTrue(r_ok["shader_meta"]["static_v2"])
        self.assertEqual(r_ok["shader_meta"]["shader_hash24"], 0xCAFE42)
        self.assertNotIn("ubwc_color", r_ok["shader_meta"])
        self.assertNotIn("blend_en", r_ok["shader_meta"])
        self.assertEqual(r_ok["pass_flags"]["source"], "RP_GPU_SPAN_V2")
        self.assertTrue(r_ok["pass_flags"]["ubwc_color"])
        self.assertTrue(r_ok["pass_flags"]["blend_en"])
        self.assertTrue(r_ok["pass_flags"]["has_depth"])

        # Cross-PID isolation
        r_xpid = by_sig[sig_xpid]
        self.assertIsNone(r_xpid["shader_meta"])
        self.assertEqual(r_xpid["shader_meta_status"], "UNKNOWN")

        # Same-PID collision
        r_coll = by_sig[sig_coll]
        self.assertIsNone(r_coll["shader_meta"])
        self.assertEqual(r_coll["shader_meta_status"], "COLLIDED")
        self.assertEqual(summary["render_pass_gpu_profile"]["shader_meta_collisions"], 1)
        md = apt.render_markdown(summary)
        self.assertIn("COLLIDED", md)
        self.assertIn("DEPTH,BLEND,STORE,UBWC", md)

    def test_default_no_perfetto_export_and_lean_header_flag(self) -> None:
        _, _, raw_lean = self._build_five_scene_trace(
            hdr_flags=apt.HDR_FLAG_ALLOCATED | apt.HDR_FLAG_LEAN
        )
        with tempfile.TemporaryDirectory(prefix="tb376fc-perf-cli-") as td:
            tdir = Path(td)
            prf_path = tdir / "lean.prf1"
            json_path = tdir / "summary.json"
            mf_path = tdir / "manifest.json"
            perf_path = tdir / "trace.perfetto.json"
            prf_path.write_bytes(raw_lean)
            ev_path = tdir / "visual_summary.json"
            ev_path.write_text(
                json.dumps(
                    {
                        "status": None,
                        "validation": {"valid": True, "status": "VALID", "reasons": []},
                        "frames": [
                            {"tag": 61, "name": "tag61_home_start", "flips": 200},
                            {"tag": 65, "name": "tag65_settings_start", "flips": 1200},
                            {"tag": 66, "name": "tag66_settings_end", "flips": 2400},
                        ],
                    }
                ),
                encoding="utf-8",
            )
            mf_path.write_text(
                json.dumps(
                    {
                        "foreground_settings": {
                            "status": "verified",
                            "verified": True,
                            "valid_for_vertical_scroll": True,
                            "evidence": "visual_summary.json",
                        }
                    }
                ),
                encoding="utf-8",
            )

            # Default CLI invocation without --perfetto-out must NOT create any .perfetto.json file
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                rc = apt.main([
                    str(prf_path),
                    "--json-out", str(json_path),
                    "--manifest", str(mf_path),
                    "--require-settings-foreground",
                ])
            self.assertEqual(rc, 0)
            self.assertFalse(perf_path.exists())
            self.assertEqual(list(tdir.glob("*.perfetto.json")), [])
            loaded = json.loads(json_path.read_text(encoding="utf-8"))
            self.assertTrue(loaded["validity"]["valid"])
            self.assertTrue(loaded["header"]["lean_mode"])
            self.assertEqual(loaded["header"]["trace_mode"], "lean")

            # Explicit --perfetto-out MUST write valid Perfetto JSON
            buf2 = io.StringIO()
            with contextlib.redirect_stdout(buf2):
                rc2 = apt.main([str(prf_path), "--perfetto-out", str(perf_path)])
            self.assertEqual(rc2, 0)
            self.assertTrue(perf_path.exists())
            loaded_perf = json.loads(perf_path.read_text(encoding="utf-8"))
            self.assertGreater(len(loaded_perf["traceEvents"]), 10)

    def test_causal_touch_to_latch_excludes_post_flip_and_post_submit_touches(self) -> None:
        # Replays the exact causality hazard where a touch arrives AFTER KMD_RB_WRITE
        # and AFTER DPU_FLIP_SUBMIT (before DPU_LATCH). touch_to_latch_ms MUST anchor
        # strictly to the prior touch <= min(commit, KMD submit, RB write, flip submit)
        # and never attribute the post-flip touch as the cause of the already-submitted frame.
        ev_list: list[tuple[int, int, int, int, int, int, int]] = []
        t0 = 56700.0
        ev_list.append((_ms_to_tb(t0), 0, apt.EVT_SCENARIO_MARKER, 0, 5, apt.SCENARIO_PHASE_START, 0))
        # Anchor frame at t=56760.0 ms with initial touch down at t=56750.0 ms
        ev_list.append((_ms_to_tb(56750.0), 0, apt.EVT_TOUCH_REPORT, 0, (400 << 16) | 900, (1 << 24) | (1 << 16) | (1 << 8), 0))
        ev_list.append((_ms_to_tb(56752.0), 64, apt.EVT_KMD_SUBMIT_ENTER, 0x100, (1 << 16) | 1, 1, 0))
        ev_list.append((_ms_to_tb(56752.2), 64, apt.EVT_KMD_RB_WRITE, 0x100, 100, (1 << 16) | 1, 1))
        ev_list.append((_ms_to_tb(56755.0), 64, apt.EVT_GPU_EXEC_SPAN, 0x100, 100, 3000, 2000))
        ev_list.append((_ms_to_tb(56755.1), 0, apt.EVT_FENCE_IRQ, 0, 100, 50, 0))
        ev_list.append((_ms_to_tb(56755.5), 0, apt.EVT_DPU_FLIP_SUBMIT, 0, 1, 100, 10))
        ev_list.append((_ms_to_tb(56760.0), 0, apt.EVT_DPU_LATCH, 0, 1, 1, 0))

        # Frame under test (post-flip touch timing structure):
        #   prior causal touch: 56772.887 ms
        #   KMD submit / RB:    56774.205 ms
        #   DPU flip submit:    56778.538 ms
        #   POST-FLIP touch:    56781.220 ms (MUST NOT be used for causal touch_to_latch_ms!)
        #   DPU latch:          56786.977 ms
        ev_list.append((_ms_to_tb(56772.887), 0, apt.EVT_TOUCH_REPORT, 0, (400 << 16) | 920, (1 << 24) | (1 << 16) | (2 << 8), 0))
        ev_list.append((_ms_to_tb(56774.000), 64, apt.EVT_KMD_SUBMIT_ENTER, 0x100, (1 << 16) | 1, 1, 0))
        ev_list.append((_ms_to_tb(56774.205), 64, apt.EVT_KMD_RB_WRITE, 0x100, 101, (1 << 16) | 1, 1))
        ev_list.append((_ms_to_tb(56778.100), 64, apt.EVT_GPU_EXEC_SPAN, 0x100, 101, 3500, 3500))
        ev_list.append((_ms_to_tb(56778.200), 0, apt.EVT_FENCE_IRQ, 0, 101, 50, 0))
        ev_list.append((_ms_to_tb(56778.538), 0, apt.EVT_DPU_FLIP_SUBMIT, 0, 2, 101, 10))
        ev_list.append((_ms_to_tb(56781.220), 0, apt.EVT_TOUCH_REPORT, 0, (400 << 16) | 940, (1 << 24) | (1 << 16) | (2 << 8), 0))
        ev_list.append((_ms_to_tb(56786.977), 0, apt.EVT_DPU_LATCH, 0, 2, 2, 0))
        ev_list.append((_ms_to_tb(56795.0), 0, apt.EVT_SCENARIO_MARKER, 0, 5, apt.SCENARIO_PHASE_STOP, 0))

        hdr, events = apt.parse_prf1_bytes(_pack_prf1(ev_list))
        summary, frames, _ = apt.analyze_trace(hdr, events, min_frames=1, build_perfetto=False)
        self.assertEqual(len(frames), 1)
        fr = frames[0]
        # Causal latency must be 56786.977 - 56772.887 = 14.090 ms, NOT 5.757 ms!
        self.assertAlmostEqual(fr.touch_to_latch_ms, 56786.977 - 56772.887, delta=0.05)
        self.assertAlmostEqual(fr.last_touch_to_latch_ms, 56786.977 - 56781.220, delta=0.05)
        self.assertGreater(fr.touch_to_latch_ms, 13.5)
        ic = summary["input_latency_causality"]
        self.assertEqual(ic["frames_with_causal_touch"], 1)
        self.assertEqual(ic["frames_post_submit_touch_excluded"], 1)
        self.assertEqual(ic["frames_post_flip_touch_excluded"], 1)

    def test_causal_touch_to_latch_rejects_only_post_cutoff_touch(self) -> None:
        # When the ONLY touch in the trace arrives AFTER KMD submit and DPU flip submit,
        # touch_to_latch_ms MUST remain 0.0 and NOT enter stage_latencies_ms["touch_to_latch_ms"].
        ev_list: list[tuple[int, int, int, int, int, int, int]] = []
        ev_list.append((_ms_to_tb(1000.0), 0, apt.EVT_SCENARIO_MARKER, 0, 5, apt.SCENARIO_PHASE_START, 0))
        # Anchor frame with no touch
        ev_list.append((_ms_to_tb(1005.0), 64, apt.EVT_KMD_SUBMIT_ENTER, 0x100, (1 << 16) | 1, 1, 0))
        ev_list.append((_ms_to_tb(1005.1), 64, apt.EVT_KMD_RB_WRITE, 0x100, 1, (1 << 16) | 1, 1))
        ev_list.append((_ms_to_tb(1007.0), 0, apt.EVT_DPU_FLIP_SUBMIT, 0, 1, 1, 10))
        ev_list.append((_ms_to_tb(1010.0), 0, apt.EVT_DPU_LATCH, 0, 1, 1, 0))
        # Second frame: GPU submit at 1012.0, flip at 1015.0, FIRST touch at 1017.0 (post-flip!), latch at 1018.33
        ev_list.append((_ms_to_tb(1012.0), 64, apt.EVT_KMD_SUBMIT_ENTER, 0x100, (1 << 16) | 1, 1, 0))
        ev_list.append((_ms_to_tb(1012.1), 64, apt.EVT_KMD_RB_WRITE, 0x100, 2, (1 << 16) | 1, 1))
        ev_list.append((_ms_to_tb(1015.0), 0, apt.EVT_DPU_FLIP_SUBMIT, 0, 2, 2, 10))
        ev_list.append((_ms_to_tb(1017.0), 0, apt.EVT_TOUCH_REPORT, 0, (400 << 16) | 900, (1 << 24) | (1 << 16) | (1 << 8), 0))
        ev_list.append((_ms_to_tb(1018.33), 0, apt.EVT_DPU_LATCH, 0, 2, 2, 0))
        ev_list.append((_ms_to_tb(1025.0), 0, apt.EVT_SCENARIO_MARKER, 0, 5, apt.SCENARIO_PHASE_STOP, 0))

        hdr, events = apt.parse_prf1_bytes(_pack_prf1(ev_list))
        summary, frames, _ = apt.analyze_trace(hdr, events, min_frames=1, build_perfetto=False)
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].touch_to_latch_ms, 0.0)
        self.assertAlmostEqual(frames[0].last_touch_to_latch_ms, 1.33, delta=0.05)
        self.assertEqual(summary["overall"]["stage_latencies_ms"]["touch_to_latch_ms"]["count"], 0)
        self.assertEqual(summary["input_latency_causality"]["frames_only_post_cutoff_touch_rejected"], 1)

    def test_causal_touch_to_latch_excludes_post_lift_inertia_coasting(self) -> None:
        # Post-lift coasting frames (finger_down=False, no new touch in window) must NOT
        # pollute touch_to_latch_ms with 100..250 ms finger-lift age.
        ev_list: list[tuple[int, int, int, int, int, int, int]] = []
        ev_list.append((_ms_to_tb(2000.0), 0, apt.EVT_SCENARIO_MARKER, 0, 5, apt.SCENARIO_PHASE_START, 0))
        # Down + release at 2005..2010 ms, anchor latch at 2015 ms
        ev_list.append((_ms_to_tb(2005.0), 0, apt.EVT_TOUCH_REPORT, 0, (400 << 16) | 900, (1 << 24) | (1 << 16) | (1 << 8), 0))
        ev_list.append((_ms_to_tb(2010.0), 0, apt.EVT_TOUCH_REPORT, 0, (400 << 16) | 850, (1 << 24) | (0 << 16) | (3 << 8), 0))
        ev_list.append((_ms_to_tb(2011.0), 64, apt.EVT_KMD_SUBMIT_ENTER, 0x100, (1 << 16) | 1, 1, 0))
        ev_list.append((_ms_to_tb(2011.2), 64, apt.EVT_KMD_RB_WRITE, 0x100, 1, (1 << 16) | 1, 1))
        ev_list.append((_ms_to_tb(2013.0), 0, apt.EVT_DPU_FLIP_SUBMIT, 0, 1, 1, 10))
        ev_list.append((_ms_to_tb(2015.0), 0, apt.EVT_DPU_LATCH, 0, 1, 1, 0))
        # Post-lift inertia frame 150 ms later (within 250 ms active-gesture tail, but finger is UP!)
        ev_list.append((_ms_to_tb(2160.0), 64, apt.EVT_KMD_SUBMIT_ENTER, 0x100, (1 << 16) | 1, 1, 0))
        ev_list.append((_ms_to_tb(2160.2), 64, apt.EVT_KMD_RB_WRITE, 0x100, 2, (1 << 16) | 1, 1))
        ev_list.append((_ms_to_tb(2162.0), 0, apt.EVT_DPU_FLIP_SUBMIT, 0, 2, 2, 10))
        ev_list.append((_ms_to_tb(2165.0), 0, apt.EVT_DPU_LATCH, 0, 2, 2, 0))
        ev_list.append((_ms_to_tb(2175.0), 0, apt.EVT_SCENARIO_MARKER, 0, 5, apt.SCENARIO_PHASE_STOP, 0))

        hdr, events = apt.parse_prf1_bytes(_pack_prf1(ev_list))
        summary, frames, _ = apt.analyze_trace(hdr, events, min_frames=1, build_perfetto=False)
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].touch_to_latch_ms, 0.0)
        self.assertEqual(summary["overall"]["stage_latencies_ms"]["touch_to_latch_ms"]["count"], 0)

    def test_fbcap_stream_validator_rejects_stuck_boot_logo_and_accepts_live_scenes(self) -> None:
        def _pack_fbcap(frame_specs: list[tuple[int, int, int, int, int, int, int]]) -> bytes:
            # (tag, w, h, flips, slot, comp_bytes, fnv64)
            chunks = []
            for tag, w, h, flips, slot, comp_b, fnv64 in frame_specs:
                hdr = struct.pack(
                    "<4s11I",
                    b"FRM1",
                    tag,
                    w,
                    h,
                    w * 4,
                    0,
                    flips,
                    slot,
                    comp_b,
                    fnv64 & 0xFFFFFFFF,
                    (fnv64 >> 32) & 0xFFFFFFFF,
                    1000,
                )
                payload = b"\x00" * comp_b
                pad = (-len(payload)) & 3
                chunks.append(hdr + payload + (b"\x00" * pad))
            body = b"".join(chunks)
            stream_hdr = struct.pack("<8sII", b"FBCAP001", 16 + len(body), len(frame_specs))
            return stream_hdr + body

        # Stuck boot-logo capture (flips=[4,4,4], duplicate hash across Home/CC/Today) MUST FAIL
        bad_raw = _pack_fbcap([
            (15, 3504, 2190, 0, 0xFFFFFFFF, 4000, 0x1111),
            (61, 3504, 2190, 4, 2, 11451, 0x076ADB5D5D5D2E7A),
            (62, 3504, 2190, 4, 2, 11451, 0x076ADB5D5D5D2E7A),
            (63, 3504, 2190, 4, 2, 11451, 0x076ADB5D5D5D2E7A),
        ])
        bad_res = upc.validate_fbcap_stream(bad_raw)
        self.assertFalse(bad_res["valid"])
        joined_reasons = " ".join(bad_res["reasons"])
        self.assertIn("pre_springboard_low_flips", joined_reasons)
        self.assertIn("static_flips_no_progression", joined_reasons)
        self.assertIn("duplicate_scene_hash", joined_reasons)

        # Valid progressing multi-scene capture MUST PASS
        good_raw = _pack_fbcap([
            (15, 3504, 2190, 0, 0xFFFFFFFF, 4380, 0x1111),
            (61, 3504, 2190, 470, 1, 200000, 0xAAA1),
            (62, 3504, 2190, 1991, 3, 220000, 0xBBB2),
            (63, 3504, 2190, 2540, 1, 240000, 0xCCC3),
            (66, 3504, 2190, 4781, 1, 150000, 0xDDD4),
        ])
        good_res = upc.validate_fbcap_stream(good_raw)
        self.assertTrue(good_res["valid"], good_res)
        self.assertEqual(good_res["ui_frame_count"], 4)
        self.assertEqual(good_res["unique_ui_hashes"], 4)
        self.assertEqual(good_res["warnings"], [])

    def test_strict_foreground_settings_evidence_validation_and_evidence_root(self) -> None:
        hdr, evs, raw_trace = self._build_five_scene_trace()
        info = upc.inspect_prf1_blob(raw_trace)
        ue_check = upc.check_userspace_events(info["user_event_counts"], required_events=())

        with tempfile.TemporaryDirectory(prefix="tb376fc-strict-ev-") as td:
            root = Path(td)
            run_dir = root / "run_01"
            ev_dir = root / "visual_capture"
            run_dir.mkdir(parents=True, exist_ok=True)
            ev_dir.mkdir(parents=True, exist_ok=True)
            out_prf = run_dir / "trace.prf1"
            out_prf.write_bytes(raw_trace)

            def _mk_manifest(ev_ref: str | None, *, evidence_root: Path | None = None) -> dict[str, Any]:
                return upc.build_run_manifest(
                    profile=5,
                    out_path=out_prf,
                    blob=raw_trace,
                    info=info,
                    lean_requested=False,
                    log_text="",
                    start_status=None,
                    end_status=None,
                    ue_check=ue_check,
                    readiness=None,
                    foreground_settings_status="verified",
                    foreground_settings_evidence=ev_ref,
                    evidence_root=evidence_root,
                    manifest_dir=run_dir,
                )

            # 1. Missing evidence file (e.g. nonexistent fbcap_validation.json) -> forced downgrade!
            m_missing = _mk_manifest("fbcap_validation.json")
            fg_m = m_missing["foreground_settings"]
            self.assertEqual(fg_m["status"], "unverified")
            self.assertFalse(fg_m["verified"])
            self.assertFalse(fg_m["valid_for_vertical_scroll"])
            self.assertEqual(fg_m["rejection_reason"], "evidence_file_missing")

            # Even if a stale manifest on disk claims verified=True with a missing path,
            # analyze_perf_trace MUST re-validate and force downgrade!
            stale_manifest = {
                "foreground_settings": {
                    "applicable": True,
                    "status": "verified",
                    "verified": True,
                    "valid_for_vertical_scroll": True,
                    "evidence": "fbcap_validation.json",
                }
            }
            s_missing, _, _ = apt.analyze_trace(
                hdr, evs, manifest=stale_manifest, manifest_dir=run_dir, require_settings_foreground=True
            )
            self.assertFalse(s_missing["validity"]["valid"])
            self.assertFalse(s_missing["validity"]["vertical_scroll_valid"])
            self.assertEqual(s_missing["settings_foreground_verification"]["effective_status"], "unverified")
            self.assertEqual(s_missing["settings_foreground_verification"]["rejection_reason"], "evidence_file_missing")

            # 2. Empty evidence path -> evidence_path_missing
            m_empty = _mk_manifest("")
            self.assertEqual(m_empty["foreground_settings"]["status"], "unverified")
            self.assertFalse(m_empty["foreground_settings"]["valid_for_vertical_scroll"])
            self.assertEqual(m_empty["foreground_settings"]["rejection_reason"], "evidence_path_missing")

            # 3. Malformed JSON -> evidence_invalid_json
            bad_json = ev_dir / "malformed.json"
            bad_json.write_text("{not valid json", encoding="utf-8")
            m_badjson = _mk_manifest(str(bad_json))
            self.assertEqual(m_badjson["foreground_settings"]["status"], "unverified")
            self.assertFalse(m_badjson["foreground_settings"]["valid_for_vertical_scroll"])
            self.assertEqual(m_badjson["foreground_settings"]["rejection_reason"], "evidence_invalid_json")
            s_badjson, _, _ = apt.analyze_trace(
                hdr,
                evs,
                manifest={"foreground_settings": {"status": "verified", "verified": True, "evidence": str(bad_json)}},
                require_settings_foreground=True,
            )
            self.assertFalse(s_badjson["validity"]["valid"])
            self.assertEqual(s_badjson["settings_foreground_verification"]["rejection_reason"], "evidence_invalid_json")

            # 4. INVALID visual_summary.json -> evidence_validation_not_valid
            inv_vs = ev_dir / "invalid_visual_summary.json"
            inv_vs.write_text(
                json.dumps(
                    {
                        "status": None,
                        "validation": {
                            "valid": False,
                            "status": "INVALID",
                            "reasons": ["duplicate_scene_hash"],
                        },
                        "frames": [{"tag": 65, "name": "tag65_settings_start"}],
                    }
                ),
                encoding="utf-8",
            )
            m_inv = _mk_manifest(str(inv_vs))
            self.assertEqual(m_inv["foreground_settings"]["status"], "unverified")
            self.assertFalse(m_inv["foreground_settings"]["valid_for_vertical_scroll"])
            self.assertEqual(m_inv["foreground_settings"]["rejection_reason"], "evidence_validation_not_valid")

            # 5. VALID visual_summary.json without Settings frames -> evidence_settings_frame_missing
            no_settings_vs = ev_dir / "no_settings_frames.json"
            no_settings_vs.write_text(
                json.dumps(
                    {
                        "status": None,
                        "validation": {"valid": True, "status": "VALID", "reasons": []},
                        "frames": [
                            {"tag": 61, "name": "tag61_home_start", "flips": 200},
                            {"tag": 62, "name": "tag62_control_center", "flips": 800},
                        ],
                    }
                ),
                encoding="utf-8",
            )
            m_noset = _mk_manifest(str(no_settings_vs))
            self.assertEqual(m_noset["foreground_settings"]["status"], "unverified")
            self.assertEqual(m_noset["foreground_settings"]["rejection_reason"], "evidence_settings_frame_missing")

            # 6. validate_fbcap JSON with failed Settings check -> evidence_settings_check_failed
            bad_settings_chk = ev_dir / "bad_settings_check.json"
            bad_settings_chk.write_text(
                json.dumps({"validate_fbcap": "VALID", "settings_check": "FAIL"}),
                encoding="utf-8",
            )
            m_badchk = _mk_manifest(str(bad_settings_chk))
            self.assertEqual(m_badchk["foreground_settings"]["status"], "unverified")
            self.assertEqual(m_badchk["foreground_settings"]["rejection_reason"], "evidence_settings_check_failed")

            # 7. Valid visual_summary.json resolved via relative path + --evidence-root -> verified!
            good_vs = ev_dir / "visual_summary.json"
            good_vs.write_text(
                json.dumps(
                    {
                        "status": None,
                        "validation": {
                            "valid": True,
                            "status": "VALID",
                            "reasons": [],
                            "warnings": [],
                            "total_frames": 7,
                            "ui_frame_count": 6,
                        },
                        "frames": [
                            {"tag": 15, "name": "tag15", "flips": 0},
                            {"tag": 61, "name": "tag61_home_start", "flips": 204},
                            {"tag": 65, "name": "tag65_settings_start", "flips": 2977},
                            {"tag": 66, "name": "tag66_settings_end", "flips": 4051},
                        ],
                    }
                ),
                encoding="utf-8",
            )
            m_good_root = _mk_manifest("visual_capture/visual_summary.json", evidence_root=root)
            self.assertEqual(m_good_root["foreground_settings"]["status"], "verified")
            self.assertTrue(m_good_root["foreground_settings"]["verified"])
            self.assertTrue(m_good_root["foreground_settings"]["valid_for_vertical_scroll"])
            self.assertIsNone(m_good_root["foreground_settings"]["rejection_reason"])

            # Verify CLI --manifest + --evidence-root succeeds for relative archived evidence path
            mf_path = run_dir / "trace.manifest.json"
            mf_path.write_text(json.dumps(m_good_root), encoding="utf-8")
            json_out = run_dir / "summary.json"
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                rc = apt.main([
                    str(out_prf),
                    "--manifest", str(mf_path),
                    "--evidence-root", str(root),
                    "--require-settings-foreground",
                    "--json-out", str(json_out),
                ])
            self.assertEqual(rc, 0)
            loaded_sum = json.loads(json_out.read_text(encoding="utf-8"))
            self.assertTrue(loaded_sum["validity"]["valid"])
            self.assertTrue(loaded_sum["validity"]["vertical_scroll_valid"])
            self.assertEqual(loaded_sum["settings_foreground_verification"]["effective_status"], "verified")

            # 8. Valid validate_fbcap JSON schema (`{"validate_fbcap": "VALID", "settings_check": "PASS"}`)
            good_vf = run_dir / "fbcap_validation.json"
            good_vf.write_text(
                json.dumps({"validate_fbcap": "VALID", "settings_check": "PASS"}),
                encoding="utf-8",
            )
            m_good_vf = _mk_manifest("fbcap_validation.json")
            self.assertEqual(m_good_vf["foreground_settings"]["status"], "verified")
            self.assertTrue(m_good_vf["foreground_settings"]["valid_for_vertical_scroll"])
            s_good_vf, _, _ = apt.analyze_trace(
                hdr, evs, manifest=m_good_vf, manifest_dir=run_dir, require_settings_foreground=True
            )
            self.assertTrue(s_good_vf["validity"]["valid"])
            self.assertTrue(s_good_vf["validity"]["vertical_scroll_valid"])

    def test_cross_gesture_touch_to_latch_blocks_prior_episode_and_keeps_same_episode_lift(self) -> None:
        # Replays the exact cross-gesture hazard:
        #   Episode 1: down -> move -> lift at 5874.68 ms
        #   Coasting inertia frames from 5883 ms .. 6075.21 ms (finger UP)
        #   Next frame submits at 6076.49 ms (RB write 6076.51 ms), then Episode 2 finger-down
        #   arrives at 6076.76 ms (post-submit!), flip at 6079.81 ms, latch at 6083.53 ms.
        # Prior Episode 1's lift (~208.85 ms earlier) MUST NOT be attributed to this latch,
        # while genuine same-episode lift and same-episode drag frames MUST remain attributed.
        ev_list: list[tuple[int, int, int, int, int, int, int]] = []
        ev_list.append((_ms_to_tb(5840.0), 0, apt.EVT_SCENARIO_MARKER, 0, 1, apt.SCENARIO_PHASE_START, 0))

        # Anchor frame during Episode 1 drag (latch at 5866.87 ms)
        ev_list.append((_ms_to_tb(5850.0), 0, apt.EVT_TOUCH_REPORT, 0, (1000 << 16) | 1095, _touch_arg1(1, 1), 0))
        ev_list.append((_ms_to_tb(5858.0), 0, apt.EVT_TOUCH_REPORT, 0, (920 << 16) | 1095, _touch_arg1(1, 2), 0))
        ev_list.append((_ms_to_tb(5860.0), 64, apt.EVT_KMD_SUBMIT_ENTER, 0x100, (1 << 16) | 1, 1, 0))
        ev_list.append((_ms_to_tb(5860.1), 64, apt.EVT_KMD_RB_WRITE, 0x100, 100, (1 << 16) | 1, 1))
        ev_list.append((_ms_to_tb(5863.0), 0, apt.EVT_DPU_FLIP_SUBMIT, 0, 1, 100, 10))
        ev_list.append((_ms_to_tb(5866.87), 0, apt.EVT_DPU_LATCH, 0, 1, 1, 0))

        # Frame 0: genuine same-episode lift frame (lift at 5874.68 ms <= KMD submit at 5876.0 ms, latch at 5883.53 ms)
        ev_list.append((_ms_to_tb(5874.683), 0, apt.EVT_TOUCH_REPORT, 0, (840 << 16) | 1095, _touch_arg1(0, 3), 0))
        ev_list.append((_ms_to_tb(5876.0), 64, apt.EVT_KMD_SUBMIT_ENTER, 0x100, (1 << 16) | 1, 1, 0))
        ev_list.append((_ms_to_tb(5876.1), 64, apt.EVT_KMD_RB_WRITE, 0x100, 101, (1 << 16) | 1, 1))
        ev_list.append((_ms_to_tb(5879.0), 0, apt.EVT_DPU_FLIP_SUBMIT, 0, 2, 101, 10))
        ev_list.append((_ms_to_tb(5883.534), 0, apt.EVT_DPU_LATCH, 0, 2, 2, 0))

        # Coasting inertia frames (finger UP) up to 6075.208 ms
        t_cur = 5883.534
        fence = 102
        swap = 3
        for _ in range(23):
            t_next = t_cur + 8.3336
            ev_list.append((_ms_to_tb(t_next - 7.0), 64, apt.EVT_KMD_SUBMIT_ENTER, 0x100, (1 << 16) | 1, 1, 0))
            ev_list.append((_ms_to_tb(t_next - 6.9), 64, apt.EVT_KMD_RB_WRITE, 0x100, fence, (1 << 16) | 1, 1))
            ev_list.append((_ms_to_tb(t_next - 3.7), 0, apt.EVT_DPU_FLIP_SUBMIT, 0, swap, fence, 10))
            ev_list.append((_ms_to_tb(t_next), 0, apt.EVT_DPU_LATCH, 0, swap, swap, 0))
            t_cur = t_next
            fence += 1
            swap += 1

        # Cross-gesture hazard frame (latch at 6083.534 ms):
        #   KMD submit / RB write at 6076.489 / 6076.514 ms
        #   Episode 2 finger-down arrives at 6076.760 ms (post-submit!)
        #   Flip at 6079.813 ms, Latch at 6083.534 ms
        ev_list.append((_ms_to_tb(6076.489), 64, apt.EVT_KMD_SUBMIT_ENTER, 0x100, (1 << 16) | 1, 1, 0))
        ev_list.append((_ms_to_tb(6076.514), 64, apt.EVT_KMD_RB_WRITE, 0x100, fence, (1 << 16) | 1, 1))
        ev_list.append((_ms_to_tb(6076.760), 0, apt.EVT_TOUCH_REPORT, 0, (2873 << 16) | 1095, _touch_arg1(1, 1), 0))
        ev_list.append((_ms_to_tb(6079.813), 0, apt.EVT_DPU_FLIP_SUBMIT, 0, swap, fence, 10))
        ev_list.append((_ms_to_tb(6083.534), 0, apt.EVT_DPU_LATCH, 0, swap, swap, 0))
        fence += 1
        swap += 1

        # Next frame in Episode 2 (latch at 6091.893 ms):
        #   KMD submit at 6084.669 ms -> causally anchored to Episode 2 down at 6076.760 ms!
        #   Post-submit move at 6086.113 ms (same episode, excluded by cutoff)
        ev_list.append((_ms_to_tb(6084.669), 64, apt.EVT_KMD_SUBMIT_ENTER, 0x100, (1 << 16) | 1, 1, 0))
        ev_list.append((_ms_to_tb(6084.680), 64, apt.EVT_KMD_RB_WRITE, 0x100, fence, (1 << 16) | 1, 1))
        ev_list.append((_ms_to_tb(6086.113), 0, apt.EVT_TOUCH_REPORT, 0, (2817 << 16) | 1095, _touch_arg1(1, 2), 0))
        ev_list.append((_ms_to_tb(6087.928), 0, apt.EVT_DPU_FLIP_SUBMIT, 0, swap, fence, 10))
        ev_list.append((_ms_to_tb(6091.893), 0, apt.EVT_DPU_LATCH, 0, swap, swap, 0))
        ev_list.append((_ms_to_tb(6100.0), 0, apt.EVT_SCENARIO_MARKER, 0, 1, apt.SCENARIO_PHASE_STOP, 0))

        hdr, events = apt.parse_prf1_bytes(_pack_prf1(ev_list))
        summary, frames, _ = apt.analyze_trace(hdr, events, min_frames=1, build_perfetto=False)

        # Frame 0: genuine Episode 1 lift-to-latch frame MUST stay attributed (~8.85 ms)
        lift_frame = frames[0]
        self.assertAlmostEqual(lift_frame.touch_to_latch_ms, 5883.534 - 5874.683, delta=0.05)
        self.assertEqual(lift_frame.contact_episode_id, 1)

        # Cross-gesture frame (second-to-last frame): MUST NOT jump ~208.85 ms back to Episode 1 lift!
        # (parse_prf1_bytes normalizes timestamps relative to first event t0=5840.0 ms)
        cross_frame = frames[-2]
        self.assertAlmostEqual(cross_frame.latch_ts_ms, 6083.534 - 5840.0, delta=0.05)
        self.assertEqual(cross_frame.touch_to_latch_ms, 0.0)
        self.assertEqual(cross_frame.contact_episode_id, 0)
        self.assertAlmostEqual(cross_frame.last_touch_to_latch_ms, 6083.534 - 6076.760, delta=0.05)

        # Following Episode 2 drag frame (last frame): MUST be causally attributed to Episode 2 down (~15.13 ms)
        ep2_frame = frames[-1]
        self.assertAlmostEqual(ep2_frame.touch_to_latch_ms, 6091.893 - 6076.760, delta=0.05)
        self.assertEqual(ep2_frame.contact_episode_id, 2)

        # Also verify genuine same-episode lift-after-cutoff (drag active at submit, lift before latch)
        ev_lift_after: list[tuple[int, int, int, int, int, int, int]] = [
            (_ms_to_tb(1000.0), 0, apt.EVT_SCENARIO_MARKER, 0, 5, apt.SCENARIO_PHASE_START, 0),
            (_ms_to_tb(1002.0), 0, apt.EVT_TOUCH_REPORT, 0, (490 << 16) | 1200, _touch_arg1(1, 1), 0),
            (_ms_to_tb(1004.0), 64, apt.EVT_KMD_SUBMIT_ENTER, 0x100, (1 << 16) | 1, 1, 0),
            (_ms_to_tb(1004.1), 64, apt.EVT_KMD_RB_WRITE, 0x100, 1, (1 << 16) | 1, 1),
            (_ms_to_tb(1007.0), 0, apt.EVT_DPU_FLIP_SUBMIT, 0, 1, 1, 10),
            (_ms_to_tb(1010.0), 0, apt.EVT_DPU_LATCH, 0, 1, 1, 0),
            # Move at 1011.0, KMD submit at 1013.0, lift at 1016.0 (after cutoff!), latch at 1018.33
            (_ms_to_tb(1011.0), 0, apt.EVT_TOUCH_REPORT, 0, (490 << 16) | 1150, _touch_arg1(1, 2), 0),
            (_ms_to_tb(1013.0), 64, apt.EVT_KMD_SUBMIT_ENTER, 0x100, (1 << 16) | 1, 1, 0),
            (_ms_to_tb(1013.1), 64, apt.EVT_KMD_RB_WRITE, 0x100, 2, (1 << 16) | 1, 1),
            (_ms_to_tb(1015.0), 0, apt.EVT_DPU_FLIP_SUBMIT, 0, 2, 2, 10),
            (_ms_to_tb(1016.0), 0, apt.EVT_TOUCH_REPORT, 0, (490 << 16) | 1150, _touch_arg1(0, 3), 0),
            (_ms_to_tb(1018.33), 0, apt.EVT_DPU_LATCH, 0, 2, 2, 0),
            (_ms_to_tb(1025.0), 0, apt.EVT_SCENARIO_MARKER, 0, 5, apt.SCENARIO_PHASE_STOP, 0),
        ]
        hdr_la, evs_la = apt.parse_prf1_bytes(_pack_prf1(ev_lift_after))
        sum_la, frames_la, _ = apt.analyze_trace(hdr_la, evs_la, min_frames=1, build_perfetto=False)
        self.assertEqual(len(frames_la), 1)
        self.assertAlmostEqual(frames_la[0].touch_to_latch_ms, 1018.33 - 1011.0, delta=0.05)
        self.assertEqual(frames_la[0].contact_episode_id, 1)
        self.assertEqual(sum_la["input_latency_causality"]["frames_cross_gesture_touch_rejected"], 0)

        # Causality stats & proxy documentation in JSON + Markdown
        ic = summary["input_latency_causality"]
        self.assertEqual(ic["contact_episodes_total"], 2)
        self.assertEqual(ic["frames_with_causal_touch"], 2)
        self.assertEqual(ic["frames_cross_gesture_touch_rejected"], 1)
        self.assertEqual(ic["proxy_semantics"], "causal_upper_bound_proxy")
        self.assertIn("causal upper-bound proxy", ic["metric_note"])
        self.assertLess(summary["scenarios"]["HOME_SWIPE"]["stage_latencies_ms"]["touch_to_latch_ms"]["max"], 20.0)
        md = apt.render_markdown(summary)
        self.assertIn("causal upper-bound proxy", md)

    def test_header_flags_allocated_wrapped_and_lean_decoding(self) -> None:
        # Verify canonical Tb376fcPerfTrace.h bit layout across both analyzer and USB client:
        #   0x01=ENABLED, 0x02=ALLOCATED, 0x04=WRAPPED, 0x08=BOOT_ARG, 0x10=LEAN
        self.assertEqual(apt.HDR_FLAG_ALLOCATED, 0x02)
        self.assertEqual(apt.HDR_FLAG_WRAPPED, 0x04)
        self.assertEqual(apt.HDR_FLAG_LEAN, 0x10)
        self.assertEqual(upc.PERF_HDR_FLAG_ALLOCATED, 0x02)
        self.assertEqual(upc.PERF_HDR_FLAG_WRAPPED, 0x04)
        self.assertEqual(upc.PERF_HDR_FLAG_LEAN, 0x10)

        cases = [
            (0x02, False, False, "full"),   # ALLOCATED only (not wrapped, not lean)
            (0x06, True, False, "full"),    # ALLOCATED | WRAPPED (wrapped, not lean)
            (0x12, False, True, "lean"),    # ALLOCATED | LEAN (lean, not wrapped)
            (0x16, True, True, "lean"),     # ALLOCATED | WRAPPED | LEAN (lean + wrapped)
            (0x1A, False, True, "lean"),    # ALLOCATED | BOOT_ARG | LEAN (not wrapped, lean)
        ]
        with tempfile.TemporaryDirectory(prefix="tb376fc-hdr-flags-") as td:
            tdir = Path(td)
            for flags, want_wrapped, want_lean, want_mode in cases:
                hdr, evs, raw = self._build_five_scene_trace(hdr_flags=flags)
                summary, _, _ = apt.analyze_trace(hdr, evs)
                self.assertEqual(summary["header"]["flags"], flags)
                self.assertEqual(summary["header"]["wrapped"], want_wrapped, f"flags=0x{flags:x}")
                self.assertEqual(summary["header"]["lean_mode"], want_lean, f"flags=0x{flags:x}")
                self.assertEqual(summary["header"]["trace_mode"], want_mode, f"flags=0x{flags:x}")

                info = upc.inspect_prf1_blob(raw)
                self.assertEqual(info["header_wrapped"], want_wrapped, f"flags=0x{flags:x}")
                self.assertEqual(info["header_lean"], want_lean, f"flags=0x{flags:x}")

                mf = upc.build_run_manifest(
                    profile=5,
                    out_path=tdir / f"f_{flags:x}.prf1",
                    blob=raw,
                    info=info,
                    lean_requested=False,
                    log_text="",
                    start_status=None,
                    end_status=None,
                    ue_check=upc.check_userspace_events(info["user_event_counts"], required_events=()),
                    readiness=None,
                )
                self.assertEqual(mf["health"]["ring_wrapped"], want_wrapped, f"flags=0x{flags:x}")
                self.assertEqual(mf["header_lean_flag_set"], want_lean, f"flags=0x{flags:x}")
                self.assertEqual(mf["trace_mode"], want_mode, f"flags=0x{flags:x}")

    def test_vertical_scroll_launch_splash_vs_steady_scroll_breakdown(self) -> None:
        # 1. Cold-launch splash prefix (6 slow frames @ 50..100ms) followed by 12 steady 120Hz frames
        ev_list: list[tuple[int, int, int, int, int, int, int]] = []
        t = 1000.0
        fence = 1
        swap = 1
        ev_list.append((_ms_to_tb(t), 0, apt.EVT_SCENARIO_MARKER, 0, 5, apt.SCENARIO_PHASE_START, 0))
        t += 5.0
        ev_list.append((_ms_to_tb(t + 1.0), 0, apt.EVT_TOUCH_REPORT, 0, (490 << 16) | 1795, _touch_arg1(1, 1), 0))
        t = _emit_simple_frame(ev_list, t_start_ms=t, dt_ms=16.67, fence=fence, swap=swap, gpu_ms=2.0)
        fence += 1
        swap += 1

        splash_dts = [66.67, 83.33, 50.0, 100.0, 58.33, 75.0]
        steady_dts = [8.33] * 12
        for k, dt in enumerate(splash_dts + steady_dts):
            ev_list.append((_ms_to_tb(t + 1.0), 0, apt.EVT_TOUCH_REPORT, 0, (490 << 16) | (1780 - k * 10), _touch_arg1(1, 2), 0))
            t = _emit_simple_frame(ev_list, t_start_ms=t, dt_ms=dt, fence=fence, swap=swap, gpu_ms=2.0)
            fence += 1
            swap += 1
        ev_list.append((_ms_to_tb(t + 0.5), 0, apt.EVT_TOUCH_REPORT, 0, (490 << 16) | 1600, _touch_arg1(0, 3), 0))
        ev_list.append((_ms_to_tb(t + 2.0), 0, apt.EVT_SCENARIO_MARKER, 0, 5, apt.SCENARIO_PHASE_STOP, 0))

        hdr, events = apt.parse_prf1_bytes(_pack_prf1(ev_list))
        summary, _, _ = apt.analyze_trace(hdr, events, min_frames=1, build_perfetto=False)
        vs = summary["scenarios"]["VERTICAL_SCROLL"]
        # Aggregate VERTICAL_SCROLL metrics remain untouched (all 18 frames)
        self.assertEqual(vs["frame_count"], 18)
        all_dur_s = (sum(splash_dts) + sum(steady_dts)) / 1000.0
        self.assertAlmostEqual(vs["fps_avg"], round(18.0 / all_dur_s, 2), delta=0.1)

        sp = vs["scroll_subphases"]
        self.assertEqual(sp["classification_source"], "touch_timeline_and_cadence")
        self.assertIsNotNone(sp["steady_onset_rel_ms"])
        self.assertEqual(sp["launch_splash"]["frame_count"], 6)
        self.assertEqual(sp["steady_scroll"]["frame_count"], 12)
        self.assertEqual(
            sp["launch_splash"]["frame_count"] + sp["steady_scroll"]["frame_count"],
            vs["frame_count"],
        )
        self.assertLess(sp["launch_splash"]["fps_avg"], 20.0)
        self.assertGreater(sp["steady_scroll"]["fps_avg"], 115.0)
        self.assertLess(sp["steady_scroll"]["p99_ms"], 9.0)
        self.assertGreater(sp["launch_splash"]["p99_ms"], 90.0)
        md = apt.render_markdown(summary)
        self.assertIn("## VERTICAL_SCROLL Sub-Phase Breakdown", md)
        self.assertIn("`launch_splash`", md)
        self.assertIn("`steady_scroll`", md)

        # 2. Explicit TRANSITION phase prefix followed by DRAG steady scroll
        ev_exp: list[tuple[int, int, int, int, int, int, int]] = []
        t2 = 2000.0
        f2 = 1
        s2 = 1
        ev_exp.append((_ms_to_tb(t2), 0, apt.EVT_SCENARIO_MARKER, 0, 5, apt.SCENARIO_PHASE_START, 0))
        ev_exp.append((_ms_to_tb(t2 + 0.5), 0, apt.EVT_SCENARIO_MARKER, 0, 5, apt.SCENARIO_PHASE_TRANSITION, apt.PHASE_ID_TRANSITION))
        t2 = _emit_simple_frame(ev_exp, t_start_ms=t2 + 1.0, dt_ms=16.67, fence=f2, swap=s2, gpu_ms=1.0)
        f2 += 1
        s2 += 1
        for _ in range(3):
            t2 = _emit_simple_frame(ev_exp, t_start_ms=t2, dt_ms=16.67, fence=f2, swap=s2, gpu_ms=1.0)
            f2 += 1
            s2 += 1
        ev_exp.append((_ms_to_tb(t2 + 0.2), 0, apt.EVT_SCENARIO_MARKER, 0, 5, apt.SCENARIO_PHASE_TRANSITION, apt.PHASE_ID_DRAG | (1 << 8)))
        ev_exp.append((_ms_to_tb(t2 + 0.3), 0, apt.EVT_TOUCH_REPORT, 0, (490 << 16) | 1795, _touch_arg1(1, 1), 0))
        for k in range(8):
            ev_exp.append((_ms_to_tb(t2 + 1.0), 0, apt.EVT_TOUCH_REPORT, 0, (490 << 16) | (1780 - k * 15), _touch_arg1(1, 2), 0))
            t2 = _emit_simple_frame(ev_exp, t_start_ms=t2, dt_ms=8.33, fence=f2, swap=s2, gpu_ms=2.0)
            f2 += 1
            s2 += 1
        ev_exp.append((_ms_to_tb(t2 + 2.0), 0, apt.EVT_SCENARIO_MARKER, 0, 5, apt.SCENARIO_PHASE_STOP, 0))
        hdr2, evs2 = apt.parse_prf1_bytes(_pack_prf1(ev_exp))
        sum2, _, _ = apt.analyze_trace(hdr2, evs2, min_frames=1, build_perfetto=False)
        sp2 = sum2["scenarios"]["VERTICAL_SCROLL"]["scroll_subphases"]
        self.assertEqual(sp2["classification_source"], "explicit_phase_or_pretouch")
        self.assertEqual(sp2["launch_splash"]["frame_count"], 3)
        self.assertEqual(sp2["steady_scroll"]["frame_count"], 8)

        # 3. Already-steady scroll from frame 0 (no splash) -> launch_splash has 0 frames
        hdr3, evs3, _ = self._build_five_scene_trace()
        sum3, _, _ = apt.analyze_trace(hdr3, evs3)
        sp3 = sum3["scenarios"]["VERTICAL_SCROLL"]["scroll_subphases"]
        self.assertEqual(sp3["launch_splash"]["frame_count"], 0)
        self.assertEqual(sp3["steady_scroll"]["frame_count"], 5)


if __name__ == "__main__":
    unittest.main()
