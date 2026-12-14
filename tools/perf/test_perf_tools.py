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


if __name__ == "__main__":
    unittest.main()
