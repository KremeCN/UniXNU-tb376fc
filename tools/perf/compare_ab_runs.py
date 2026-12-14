#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""A/B Performance Benchmark Run Aggregator & Regression Detector for TB376FC.

Ingests repeated JSON summaries produced by `tools/perf/analyze_perf_trace.py`
across benchmark variants (e.g., A..J, 3x repeated runs per variant), computes:
  - Per-metric mean, median, min, max, min-max spread, spread %, and sample stdev
  - Absolute (ms / fps / percentage-point) and relative (%) deltas vs baseline
  - Per-scenario and overall regression flags (>5% P99 frame-time increase or
    frame-drop / jank-rate increase) plus ring-drop and high-variance warnings
  - Pipeline stage latency deltas (GPU exec, KMD queue/lock, WUS wait, DPU
    latch wait, touch-to-latch, M2V encode, fence IRQ delay)
  - Clean Markdown report + structured JSON report

Run `--self-test` for strictly offline synthetic 3x A/B/C/D verification.
"""

from __future__ import annotations

import argparse
import contextlib
import glob
import io
import json
import math
import statistics
import sys
import tempfile
from pathlib import Path
from typing import Any, Optional, Sequence

sys.dont_write_bytecode = True

SCHEMA_VERSION = 1
DEFAULT_MIN_FRAMES = 10
CANONICAL_FRAME_SOURCE = "DPU_LATCH"
CAUSAL_MISBIND_WARN_THRESHOLD_PCT = 5.0


class InvalidBaselineError(ValueError):
    """Raised when the baseline variant itself fails validity gates."""

FRAME_TIME_KEYS = ("mean", "min", "p50", "p90", "p95", "p99", "p99_9", "max")
JANK_KEYS = ("gt_8_33ms", "gt_16_67ms", "gt_33_33ms", "gt_50ms", "gt_100ms")
STAGE_KEYS = (
    "gpu_exec_ms",
    "kmd_queue_wait_ms",
    "kmd_lock_wait_ms",
    "wus_wait_ms",
    "dpu_latch_wait_ms",
    "touch_to_latch_ms",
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
)
SCENARIO_ORDER = (
    "HOME_SWIPE",
    "CONTROL_CENTER",
    "TODAY_VIEW",
    "MULTITASK_SWITCH",
    "VERTICAL_SCROLL",
    "PINCH_PAN",
)


def compute_series_stats(values: Sequence[float]) -> dict[str, Any]:
    nums = [float(v) for v in values if v is not None and not math.isnan(float(v))]
    if not nums:
        return {
            "n": 0,
            "mean": 0.0,
            "median": 0.0,
            "min": 0.0,
            "max": 0.0,
            "spread": 0.0,
            "spread_pct": 0.0,
            "stdev": 0.0,
            "values": [],
        }
    mean_v = statistics.fmean(nums)
    med_v = statistics.median(nums)
    min_v = min(nums)
    max_v = max(nums)
    spread = max_v - min_v
    spread_pct = (spread / abs(mean_v) * 100.0) if abs(mean_v) > 1e-12 else 0.0
    stdev_v = statistics.stdev(nums) if len(nums) >= 2 else 0.0
    return {
        "n": len(nums),
        "mean": round(mean_v, 4),
        "median": round(med_v, 4),
        "min": round(min_v, 4),
        "max": round(max_v, 4),
        "spread": round(spread, 4),
        "spread_pct": round(spread_pct, 2),
        "stdev": round(stdev_v, 4),
        "values": [round(x, 4) for x in nums],
    }


def compute_delta(var_stats: dict[str, Any], base_stats: dict[str, Any]) -> dict[str, Any]:
    if int(var_stats.get("n", 0)) == 0 or int(base_stats.get("n", 0)) == 0:
        return {
            "baseline_median": None,
            "variant_median": None,
            "delta_median_abs": None,
            "delta_median_pct": None,
            "baseline_mean": None,
            "variant_mean": None,
            "delta_mean_abs": None,
            "delta_mean_pct": None,
        }
    v_med = float(var_stats["median"])
    b_med = float(base_stats["median"])
    v_mean = float(var_stats["mean"])
    b_mean = float(base_stats["mean"])

    d_med_abs = v_med - b_med
    d_mean_abs = v_mean - b_mean
    d_med_pct: Optional[float] = None
    if abs(b_med) > 1e-12:
        d_med_pct = (d_med_abs / abs(b_med)) * 100.0
    elif abs(v_med) <= 1e-12:
        d_med_pct = 0.0

    d_mean_pct: Optional[float] = None
    if abs(b_mean) > 1e-12:
        d_mean_pct = (d_mean_abs / abs(b_mean)) * 100.0
    elif abs(v_mean) <= 1e-12:
        d_mean_pct = 0.0

    return {
        "baseline_median": round(b_med, 4),
        "variant_median": round(v_med, 4),
        "delta_median_abs": round(d_med_abs, 4),
        "delta_median_pct": round(d_med_pct, 2) if d_med_pct is not None else None,
        "baseline_mean": round(b_mean, 4),
        "variant_mean": round(v_mean, 4),
        "delta_mean_abs": round(d_mean_abs, 4),
        "delta_mean_pct": round(d_mean_pct, 2) if d_mean_pct is not None else None,
    }


def _extract_stage_metric(entry: dict[str, Any], stage_key: str, stat_key: str) -> Optional[float]:
    stages = entry.get("stage_latencies_ms")
    if not isinstance(stages, dict) or stage_key not in stages:
        return None
    val = stages[stage_key]
    if isinstance(val, dict):
        if stat_key in val:
            return float(val[stat_key])
        if "mean" in val:
            return float(val["mean"])
        return None
    if isinstance(val, (int, float)):
        return float(val)
    return None


def aggregate_scope(entries: Sequence[dict[str, Any]]) -> dict[str, Any]:
    """Aggregate repeated runs of a single scope (`overall` or one scenario)."""
    if not entries:
        return {}

    def collect(getter) -> list[float]:
        out: list[float] = []
        for e in entries:
            v = getter(e)
            if v is not None:
                out.append(float(v))
        return out

    ft_stats = {
        k: compute_series_stats(collect(lambda e, key=k: e.get("frame_time_ms", {}).get(key)))
        for k in FRAME_TIME_KEYS
    }
    jank_count_stats = {
        k: compute_series_stats(collect(lambda e, key=k: e.get("jank_counts", {}).get(key)))
        for k in JANK_KEYS
    }
    jank_pct_stats = {
        k: compute_series_stats(collect(lambda e, key=k: e.get("jank_pct", {}).get(key)))
        for k in JANK_KEYS
    }

    stage_stats: dict[str, dict[str, Any]] = {}
    for sk in STAGE_KEYS:
        mean_vals = collect(lambda e, key=sk: _extract_stage_metric(e, key, "mean"))
        p50_vals = collect(lambda e, key=sk: _extract_stage_metric(e, key, "p50"))
        p95_vals = collect(lambda e, key=sk: _extract_stage_metric(e, key, "p95"))
        p99_vals = collect(lambda e, key=sk: _extract_stage_metric(e, key, "p99"))
        max_vals = collect(lambda e, key=sk: _extract_stage_metric(e, key, "max"))
        cnt_vals = collect(lambda e, key=sk: _extract_stage_metric(e, key, "count"))
        if any((mean_vals, p50_vals, p95_vals, p99_vals, max_vals)):
            stage_stats[sk] = {
                "count": compute_series_stats(cnt_vals),
                "mean": compute_series_stats(mean_vals),
                "p50": compute_series_stats(p50_vals),
                "p95": compute_series_stats(p95_vals),
                "p99": compute_series_stats(p99_vals),
                "max": compute_series_stats(max_vals),
            }

    stall_totals: dict[str, float] = {}
    for e in entries:
        sc = e.get("stall_causes")
        if isinstance(sc, dict):
            for ck, cv in sc.items():
                if isinstance(cv, (int, float)):
                    stall_totals[ck] = stall_totals.get(ck, 0.0) + float(cv)
    stall_means = {k: round(v / len(entries), 2) for k, v in sorted(stall_totals.items())}

    return {
        "run_count": len(entries),
        "duration_s": compute_series_stats(collect(lambda e: e.get("duration_s"))),
        "idle_excluded_s": compute_series_stats(collect(lambda e: e.get("idle_excluded_s"))),
        "frame_count": compute_series_stats(collect(lambda e: e.get("frame_count"))),
        "fps_avg": compute_series_stats(collect(lambda e: e.get("fps_avg"))),
        "fps_1pct_low": compute_series_stats(collect(lambda e: e.get("fps_1pct_low"))),
        "frame_time_ms": ft_stats,
        "jank_counts": jank_count_stats,
        "jank_pct": jank_pct_stats,
        "stage_latencies_ms": stage_stats,
        "stall_causes_mean": stall_means,
    }


def compare_scope(
    scope_name: str,
    var_agg: dict[str, Any],
    base_agg: dict[str, Any],
    *,
    p99_regress_pct: float = 5.0,
    drop_regress_pct: float = 5.0,
    drop_regress_abs_pp: float = 0.10,
    drop_8ms_abs_pp: float = 0.25,
    spread_warn_pct: float = 15.0,
) -> tuple[dict[str, Any], list[dict[str, Any]], list[dict[str, Any]]]:
    """Compute deltas vs baseline and evaluate regression + variance flags."""
    deltas: dict[str, Any] = {
        "fps_avg": compute_delta(var_agg["fps_avg"], base_agg["fps_avg"]),
        "fps_1pct_low": compute_delta(var_agg["fps_1pct_low"], base_agg["fps_1pct_low"]),
        "frame_time_ms": {
            k: compute_delta(var_agg["frame_time_ms"][k], base_agg["frame_time_ms"][k])
            for k in FRAME_TIME_KEYS
        },
        "jank_counts": {
            k: compute_delta(var_agg["jank_counts"][k], base_agg["jank_counts"][k])
            for k in JANK_KEYS
        },
        "jank_pct": {
            k: compute_delta(var_agg["jank_pct"][k], base_agg["jank_pct"][k])
            for k in JANK_KEYS
        },
        "stage_latencies_ms": {},
    }

    for sk in STAGE_KEYS:
        if sk in var_agg.get("stage_latencies_ms", {}) and sk in base_agg.get("stage_latencies_ms", {}):
            deltas["stage_latencies_ms"][sk] = {
                stat: compute_delta(
                    var_agg["stage_latencies_ms"][sk][stat],
                    base_agg["stage_latencies_ms"][sk][stat],
                )
                for stat in ("mean", "p50", "p95", "p99", "max")
            }

    regressions: list[dict[str, Any]] = []
    warnings: list[dict[str, Any]] = []

    # 1. P99 frame-time regression (> p99_regress_pct, default >5%)
    p99_d = deltas["frame_time_ms"]["p99"]
    p99_pct = p99_d["delta_median_pct"]
    if p99_pct is not None and p99_pct > p99_regress_pct:
        regressions.append(
            {
                "code": "REGRESSION_P99",
                "scope": scope_name,
                "metric": "frame_time_ms.p99",
                "baseline": p99_d["baseline_median"],
                "variant": p99_d["variant_median"],
                "delta_abs": p99_d["delta_median_abs"],
                "delta_pct": p99_pct,
                "reason": (
                    f"P99 frame time regressed by +{p99_d['delta_median_abs']:.2f} ms "
                    f"(+{p99_pct:.2f}% > +{p99_regress_pct:.1f}%)"
                ),
            }
        )

    # 2. Frame drop / jank rate increases (>16.67ms, >8.33ms, >33.33ms, >50ms, >100ms)
    drop_checks = (
        ("gt_8_33ms", drop_8ms_abs_pp, "missed-120Hz (>8.33ms) jank rate"),
        ("gt_16_67ms", drop_regress_abs_pp, "dropped-frame (>16.67ms) rate"),
        ("gt_33_33ms", drop_regress_abs_pp, "severe-jank (>33.33ms) rate"),
        ("gt_50ms", drop_regress_abs_pp, "hitch (>50ms) rate"),
        ("gt_100ms", drop_regress_abs_pp, "freeze (>100ms) rate"),
    )
    for jkey, min_abs_pp, label in drop_checks:
        jd = deltas["jank_pct"][jkey]
        d_abs = float(jd["delta_median_abs"])
        d_pct = jd["delta_median_pct"]
        if d_abs <= 0.0:
            continue
        is_reg = False
        if d_pct is None:
            # Baseline was 0.0%; flag if variant introduced measurable drops >= min_abs_pp
            is_reg = d_abs >= min_abs_pp
        elif d_pct > drop_regress_pct and d_abs >= min_abs_pp:
            is_reg = True
        if is_reg:
            pct_str = f"+{d_pct:.2f}%" if d_pct is not None else "NEW"
            regressions.append(
                {
                    "code": "REGRESSION_DROPS",
                    "scope": scope_name,
                    "metric": f"jank_pct.{jkey}",
                    "baseline": jd["baseline_median"],
                    "variant": jd["variant_median"],
                    "delta_abs": jd["delta_median_abs"],
                    "delta_pct": d_pct,
                    "reason": (
                        f"{label} increased by +{d_abs:.2f} pp ({pct_str}: "
                        f"{jd['baseline_median']:.2f}% -> {jd['variant_median']:.2f}%)"
                    ),
                }
            )

    # Also check raw >16.67ms frame-drop count if jank_pct was missing/tiny on long runs,
    # but never flag raw count when the normalized >16.67ms drop rate strictly improved
    # (higher FPS over the same window delivers more total frames).
    cnt16_d = deltas["jank_counts"]["gt_16_67ms"]
    rate16_d = deltas["jank_pct"]["gt_16_67ms"]
    if (
        not any(r["metric"] == "jank_pct.gt_16_67ms" for r in regressions)
        and float(rate16_d["delta_median_abs"]) >= 0.0
    ):
        c_abs = float(cnt16_d["delta_median_abs"])
        c_pct = cnt16_d["delta_median_pct"]
        if c_abs >= 2.0 and (c_pct is None or c_pct > drop_regress_pct):
            pct_str = f"+{c_pct:.2f}%" if c_pct is not None else "NEW"
            regressions.append(
                {
                    "code": "REGRESSION_DROP_COUNT",
                    "scope": scope_name,
                    "metric": "jank_counts.gt_16_67ms",
                    "baseline": cnt16_d["baseline_median"],
                    "variant": cnt16_d["variant_median"],
                    "delta_abs": cnt16_d["delta_median_abs"],
                    "delta_pct": c_pct,
                    "reason": (
                        f">16.67ms drop count increased by +{c_abs:.1f} frames ({pct_str}: "
                        f"{cnt16_d['baseline_median']:.1f} -> {cnt16_d['variant_median']:.1f})"
                    ),
                }
            )

    # 3. High run-to-run variance warnings
    if var_agg["frame_time_ms"]["p99"]["n"] >= 2:
        sp = float(var_agg["frame_time_ms"]["p99"]["spread_pct"])
        if sp > spread_warn_pct:
            warnings.append(
                {
                    "code": "WARN_HIGH_SPREAD",
                    "scope": scope_name,
                    "metric": "frame_time_ms.p99",
                    "spread_pct": sp,
                    "reason": (
                        f"High run-to-run P99 spread {sp:.1f}% "
                        f"(min={var_agg['frame_time_ms']['p99']['min']:.2f} ms, "
                        f"max={var_agg['frame_time_ms']['p99']['max']:.2f} ms)"
                    ),
                }
            )

    return deltas, regressions, warnings


def _extract_frame_source(doc: dict[str, Any]) -> str:
    hdr = doc.get("header")
    if isinstance(hdr, dict) and hdr.get("frame_source"):
        return str(hdr["frame_source"]).strip().upper()
    val = doc.get("validity")
    if isinstance(val, dict) and val.get("frame_source"):
        return str(val["frame_source"]).strip().upper()
    return "UNKNOWN"


def validate_run_summary(
    source: str,
    doc: dict[str, Any],
    *,
    min_frames: int = DEFAULT_MIN_FRAMES,
    required_scenarios: Sequence[str] = (),
    allow_diagnostic_frame_source: bool = False,
    expected_frame_source: Optional[str] = None,
) -> list[str]:
    """Validate a single PerfTrace summary JSON; return list of failure reasons (empty = VALID)."""
    reasons: list[str] = []

    def _add(msg: str) -> None:
        if msg not in reasons:
            reasons.append(msg)

    val = doc.get("validity")
    if isinstance(val, dict):
        status = str(val.get("status", "")).upper()
        if val.get("valid") is False or status == "INVALID":
            raw_reasons = val.get("invalid_reasons")
            if isinstance(raw_reasons, list) and raw_reasons:
                for r in raw_reasons:
                    _add(str(r))
            else:
                _add("validity.status=INVALID")

    frame_source = _extract_frame_source(doc)
    if frame_source == "NONE":
        _add("header.frame_source=NONE")
    elif frame_source != CANONICAL_FRAME_SOURCE and not allow_diagnostic_frame_source:
        _add(
            f"non_canonical_frame_source={frame_source} "
            f"(formal smoothness acceptance requires {CANONICAL_FRAME_SOURCE})"
        )
    if expected_frame_source is not None and frame_source != expected_frame_source:
        _add(
            f"mismatched_frame_source={frame_source} "
            f"(baseline uses {expected_frame_source})"
        )

    hdr = doc.get("header")
    if isinstance(hdr, dict):
        if "active_duration_s" in hdr:
            try:
                if float(hdr["active_duration_s"]) <= 0.0:
                    _add(f"header.active_duration_s={hdr['active_duration_s']} <= 0")
            except (TypeError, ValueError):
                _add("header.active_duration_s invalid")

    ov = doc.get("overall")
    if not isinstance(ov, dict):
        _add("missing overall summary")
    else:
        try:
            fc = int(ov.get("frame_count", 0))
        except (TypeError, ValueError):
            fc = 0
        if fc < min_frames:
            _add(f"overall.frame_count={fc} < min_frames={min_frames}")
        try:
            dur = float(ov.get("duration_s", 0.0))
        except (TypeError, ValueError):
            dur = 0.0
        if dur <= 0.0:
            _add(f"overall.duration_s={dur} <= 0")

    scs = doc.get("scenarios")
    if isinstance(scs, dict):
        for sname, sdata in scs.items():
            if sname == "UNSCOPED" or not isinstance(sdata, dict):
                continue
            try:
                sfc = int(sdata.get("frame_count", 0))
            except (TypeError, ValueError):
                sfc = 0
            if sfc <= 0:
                _add(f"scenario '{sname}' produced 0 frames")

    for req_sc in required_scenarios:
        if not isinstance(scs, dict) or req_sc not in scs or not isinstance(scs[req_sc], dict):
            _add(f"missing required baseline scenario '{req_sc}'")
        else:
            try:
                sfc = int(scs[req_sc].get("frame_count", 0))
            except (TypeError, ValueError):
                sfc = 0
            if sfc <= 0:
                _add(f"required baseline scenario '{req_sc}' produced 0 frames")

    return reasons


def _verdict_rank_tier(verdict: str) -> int:
    if verdict in ("IMPROVED", "BASELINE", "NEUTRAL"):
        return 0
    if verdict == "REGRESSION":
        return 1
    return 2  # INVALID always ranks dead last (strictly below REGRESSION)


def compare_variants(
    variant_runs: dict[str, list[tuple[str, dict[str, Any]]]],
    *,
    baseline_name: Optional[str] = None,
    min_frames: int = DEFAULT_MIN_FRAMES,
    p99_regress_pct: float = 5.0,
    drop_regress_pct: float = 5.0,
    drop_regress_abs_pp: float = 0.10,
    drop_8ms_abs_pp: float = 0.25,
    spread_warn_pct: float = 15.0,
    allow_diagnostic_frame_source: bool = False,
) -> dict[str, Any]:
    if not variant_runs:
        raise ValueError("No variant runs supplied")

    ordered_names = list(variant_runs.keys())
    if baseline_name is None:
        baseline_name = "A" if "A" in variant_runs else ordered_names[0]
    if baseline_name not in variant_runs:
        raise ValueError(f"Baseline variant '{baseline_name}' not found in {ordered_names}")
    if not variant_runs[baseline_name]:
        raise InvalidBaselineError(f"Baseline variant '{baseline_name}' has zero run JSONs")

    # Enforce uniform frame_source across baseline runs
    base_frame_sources = sorted(
        {_extract_frame_source(doc) for _, doc in variant_runs[baseline_name]}
    )
    if len(base_frame_sources) > 1:
        raise InvalidBaselineError(
            f"Baseline variant '{baseline_name}' has mismatched frame_source values across runs: "
            + ", ".join(base_frame_sources)
        )
    base_frame_source = base_frame_sources[0]

    # Determine required named scenarios from baseline runs (excluding UNSCOPED)
    base_named_scenarios_set: set[str] = set()
    for _, doc in variant_runs[baseline_name]:
        sc = doc.get("scenarios")
        if isinstance(sc, dict):
            for sname, sdata in sc.items():
                if sname != "UNSCOPED" and isinstance(sdata, dict) and int(sdata.get("frame_count", 0)) > 0:
                    base_named_scenarios_set.add(sname)
    required_scenarios = [s for s in SCENARIO_ORDER if s in base_named_scenarios_set]
    required_scenarios.extend(sorted(s for s in base_named_scenarios_set if s not in SCENARIO_ORDER))

    # Fail loudly if the baseline itself is invalid
    baseline_errors: list[str] = []
    for src, doc in variant_runs[baseline_name]:
        reasons = validate_run_summary(
            src,
            doc,
            min_frames=min_frames,
            required_scenarios=required_scenarios,
            allow_diagnostic_frame_source=allow_diagnostic_frame_source,
            expected_frame_source=base_frame_source,
        )
        if reasons:
            baseline_errors.append(f"{Path(src).name}: {'; '.join(reasons)}")
    if baseline_errors:
        raise InvalidBaselineError(
            f"Baseline variant '{baseline_name}' is INVALID ({len(baseline_errors)}/"
            f"{len(variant_runs[baseline_name])} run(s) failed validation): "
            + " | ".join(baseline_errors)
        )

    # Collect union of all scenario names in canonical order first, then sorted extras
    all_scenarios_set: set[str] = set()
    for runs in variant_runs.values():
        for _, doc in runs:
            sc = doc.get("scenarios")
            if isinstance(sc, dict):
                all_scenarios_set.update(sc.keys())
    scenario_names = [s for s in SCENARIO_ORDER if s in all_scenarios_set]
    scenario_names.extend(sorted(s for s in all_scenarios_set if s not in SCENARIO_ORDER))

    # First pass: validate & aggregate every variant independently
    agg_map: dict[str, dict[str, Any]] = {}
    for vname, runs in variant_runs.items():
        if not runs:
            raise ValueError(f"Variant '{vname}' has zero run JSONs")
        source_files = [src for src, _ in runs]
        headers = [doc.get("header", {}) for _, doc in runs]
        v_frame_sources = sorted({_extract_frame_source(doc) for _, doc in runs})
        overall_entries = [doc["overall"] for _, doc in runs if isinstance(doc.get("overall"), dict)]
        if not overall_entries:
            raise ValueError(f"Variant '{vname}' missing 'overall' section in run summaries")

        invalid_runs: list[dict[str, Any]] = []
        valid_run_count = 0
        for src, doc in runs:
            reasons = validate_run_summary(
                src,
                doc,
                min_frames=min_frames,
                required_scenarios=required_scenarios,
                allow_diagnostic_frame_source=allow_diagnostic_frame_source,
                expected_frame_source=base_frame_source,
            )
            if reasons:
                invalid_runs.append({"source": src, "reasons": reasons})
            else:
                valid_run_count += 1

        scen_aggs: dict[str, dict[str, Any]] = {}
        for sname in scenario_names:
            sentries = [
                doc["scenarios"][sname]
                for _, doc in runs
                if isinstance(doc.get("scenarios"), dict) and isinstance(doc["scenarios"].get(sname), dict)
            ]
            if sentries:
                scen_aggs[sname] = aggregate_scope(sentries)

        hdr_stats = {
            "event_count": compute_series_stats([float(h.get("event_count", 0)) for h in headers]),
            "dropped": compute_series_stats([float(h.get("dropped", 0)) for h in headers]),
            "active_duration_s": compute_series_stats([float(h.get("active_duration_s", 0.0)) for h in headers]),
            "idle_excluded_s": compute_series_stats([float(h.get("idle_excluded_s", 0.0)) for h in headers]),
            "any_wrapped": any(bool(h.get("wrapped", False)) for h in headers),
            "frame_sources": v_frame_sources,
        }

        binding_sources_set: set[str] = set()
        cpu_time_sources_set: set[str] = set()
        causal_ok_pcts: list[float] = []
        misbind_1ms_pcts: list[float] = []
        misbind_run_count = 0
        max_misbind_pct = 0.0
        for _, doc in runs:
            h_doc = doc.get("header")
            if isinstance(h_doc, dict) and h_doc.get("cpu_time_source"):
                cpu_time_sources_set.add(str(h_doc["cpu_time_source"]))
            else:
                ov_doc = doc.get("overall")
                if isinstance(ov_doc, dict):
                    mcb_doc = ov_doc.get("metal_cb_stats")
                    if isinstance(mcb_doc, dict) and mcb_doc.get("cpu_time_source"):
                        cpu_time_sources_set.add(str(mcb_doc["cpu_time_source"]))
            mc = doc.get("metal_correlation")
            if isinstance(mc, dict):
                if mc.get("binding_source"):
                    binding_sources_set.add(str(mc["binding_source"]))
                if mc.get("cpu_time_source"):
                    cpu_time_sources_set.add(str(mc["cpu_time_source"]))
                checked = int(mc.get("cb_fence_causal_checked", 0))
                if checked > 0:
                    ok_pct = float(mc.get("cb_fence_causal_ok_pct", 0.0))
                    bad_pct = float(mc.get("cb_fence_rb_before_create_1ms_pct", 0.0))
                    causal_ok_pcts.append(ok_pct)
                    misbind_1ms_pcts.append(bad_pct)
                    if bad_pct > CAUSAL_MISBIND_WARN_THRESHOLD_PCT or bool(mc.get("causal_fence_misbind", False)):
                        misbind_run_count += 1
                        if bad_pct > max_misbind_pct:
                            max_misbind_pct = bad_pct

        binding_sources = sorted(binding_sources_set)
        cpu_time_sources = sorted(cpu_time_sources_set)
        metal_corr_agg: dict[str, Any] = {
            "binding_sources": binding_sources,
            "cpu_time_sources": cpu_time_sources,
            "causal_ok_pct": compute_series_stats(causal_ok_pcts),
            "rb_before_create_1ms_pct": compute_series_stats(misbind_1ms_pcts),
            "misbind_run_count": misbind_run_count,
        }

        warnings: list[dict[str, Any]] = []
        if hdr_stats["dropped"]["max"] > 0:
            warnings.append(
                {
                    "code": "WARN_RING_DROPPED",
                    "scope": "header",
                    "metric": "header.dropped",
                    "max_dropped": hdr_stats["dropped"]["max"],
                    "reason": f"PerfTrace ring dropped up to {int(hdr_stats['dropped']['max'])} events",
                }
            )
        if misbind_run_count > 0:
            warnings.append(
                {
                    "code": "CAUSAL_FENCE_MISBIND",
                    "scope": "metal_correlation",
                    "metric": "metal_correlation.cb_fence_rb_before_create_1ms_pct",
                    "max_misbind_pct": round(max_misbind_pct, 2),
                    "affected_runs": misbind_run_count,
                    "reason": (
                        f"CAUSAL_FENCE_MISBIND: {misbind_run_count}/{len(runs)} run(s) have "
                        f"KMD_RB_WRITE >1.0ms before cb_created_ts up to {max_misbind_pct:.2f}% "
                        f"(>{CAUSAL_MISBIND_WARN_THRESHOLD_PCT:.1f}% threshold; "
                        f"binding_source={','.join(binding_sources) or 'unknown'})"
                    ),
                }
            )
        if len(runs) < 3:
            warnings.append(
                {
                    "code": "WARN_FEW_REPEATS",
                    "scope": "header",
                    "metric": "run_count",
                    "run_count": len(runs),
                    "reason": f"Only {len(runs)} run(s) provided (recommended: 3x repeats)",
                }
            )

        flat_invalid_reasons = [
            f"{Path(ir['source']).name}: {'; '.join(ir['reasons'])}"
            for ir in invalid_runs
        ]
        variant_valid = valid_run_count > 0 and len(invalid_runs) == 0

        agg_map[vname] = {
            "variant": vname,
            "run_count": len(runs),
            "valid_run_count": valid_run_count,
            "invalid_run_count": len(invalid_runs),
            "valid": variant_valid,
            "validity": {
                "valid": variant_valid,
                "status": "VALID" if variant_valid else "INVALID",
                "valid_run_count": valid_run_count,
                "invalid_run_count": len(invalid_runs),
                "total_run_count": len(runs),
                "invalid_runs": invalid_runs,
                "reasons": flat_invalid_reasons,
            },
            "invalid_reasons": flat_invalid_reasons,
            "source_files": source_files,
            "header_stats": hdr_stats,
            "metal_correlation": metal_corr_agg,
            "overall": aggregate_scope(overall_entries),
            "scenarios": scen_aggs,
            "warnings": warnings,
        }

    # Second pass: compute deltas, regressions & verdict vs baseline
    base_data = agg_map[baseline_name]
    out_variants: dict[str, dict[str, Any]] = {}
    any_regression = False
    any_invalid = False

    for vname in ordered_names:
        vdata = agg_map[vname]
        regressions: list[dict[str, Any]] = []
        warnings = list(vdata["warnings"])

        if vname == baseline_name:
            verdict = "BASELINE"
            overall_deltas = compare_scope(
                "overall", vdata["overall"], base_data["overall"],
                p99_regress_pct=p99_regress_pct,
                drop_regress_pct=drop_regress_pct,
                drop_regress_abs_pp=drop_regress_abs_pp,
                drop_8ms_abs_pp=drop_8ms_abs_pp,
                spread_warn_pct=spread_warn_pct,
            )[0]
            scen_deltas = {
                sname: compare_scope(
                    sname, vdata["scenarios"][sname], base_data["scenarios"][sname],
                    p99_regress_pct=p99_regress_pct,
                    drop_regress_pct=drop_regress_pct,
                    drop_regress_abs_pp=drop_regress_abs_pp,
                    drop_8ms_abs_pp=drop_8ms_abs_pp,
                    spread_warn_pct=spread_warn_pct,
                )[0]
                for sname in vdata["scenarios"]
                if sname in base_data["scenarios"]
            }
            # Still surface baseline variance warning
            if vdata["overall"]["frame_time_ms"]["p99"]["n"] >= 2:
                sp = float(vdata["overall"]["frame_time_ms"]["p99"]["spread_pct"])
                if sp > spread_warn_pct:
                    warnings.append(
                        {
                            "code": "WARN_HIGH_SPREAD",
                            "scope": "overall",
                            "metric": "frame_time_ms.p99",
                            "spread_pct": sp,
                            "reason": f"Baseline P99 run-to-run spread is {sp:.1f}%",
                        }
                    )
        elif not vdata["valid"]:
            # Invalid/hung/0-frame/incomplete variant: NEVER IMPROVED or NEUTRAL,
            # NEVER compute bogus -100% P99 improvement on 0.0!
            verdict = "INVALID"
            any_invalid = True
            overall_deltas = {}
            scen_deltas = {}
        else:
            overall_deltas, ov_reg, ov_warn = compare_scope(
                "overall",
                vdata["overall"],
                base_data["overall"],
                p99_regress_pct=p99_regress_pct,
                drop_regress_pct=drop_regress_pct,
                drop_regress_abs_pp=drop_regress_abs_pp,
                drop_8ms_abs_pp=drop_8ms_abs_pp,
                spread_warn_pct=spread_warn_pct,
            )
            regressions.extend(ov_reg)
            warnings.extend(ov_warn)

            scen_deltas = {}
            for sname in scenario_names:
                if sname in vdata["scenarios"] and sname in base_data["scenarios"]:
                    sd, sreg, swarn = compare_scope(
                        sname,
                        vdata["scenarios"][sname],
                        base_data["scenarios"][sname],
                        p99_regress_pct=p99_regress_pct,
                        drop_regress_pct=drop_regress_pct,
                        drop_regress_abs_pp=drop_regress_abs_pp,
                        drop_8ms_abs_pp=drop_8ms_abs_pp,
                        spread_warn_pct=spread_warn_pct,
                    )
                    scen_deltas[sname] = sd
                    regressions.extend(sreg)
                    warnings.extend(swarn)

            if regressions:
                verdict = "REGRESSION"
                any_regression = True
            else:
                p99_pct = overall_deltas["frame_time_ms"]["p99"]["delta_median_pct"]
                low_pct = overall_deltas["fps_1pct_low"]["delta_median_pct"]
                d16_abs = overall_deltas["jank_pct"]["gt_16_67ms"]["delta_median_abs"]
                d8_abs = overall_deltas["jank_pct"]["gt_8_33ms"]["delta_median_abs"]
                improved = (
                    (p99_pct is not None and p99_pct <= -3.0)
                    or (low_pct is not None and low_pct >= 3.0)
                    or (d16_abs is not None and d16_abs <= -0.20)
                    or (d8_abs is not None and d8_abs <= -0.50)
                )
                verdict = "IMPROVED" if improved else "NEUTRAL"

        out_variants[vname] = {
            **vdata,
            "verdict": verdict,
            "overall_deltas": overall_deltas,
            "scenario_deltas": scen_deltas,
            "regressions": regressions,
            "warnings": warnings,
        }

    ranking = sorted(
        ordered_names,
        key=lambda vn: (
            _verdict_rank_tier(out_variants[vn]["verdict"]),
            (
                float("inf")
                if out_variants[vn]["verdict"] == "INVALID"
                else out_variants[vn]["overall"]["frame_time_ms"]["p99"]["median"]
            ),
            -out_variants[vn]["overall"]["fps_1pct_low"]["median"],
            vn,
        ),
    )

    return {
        "schema_version": SCHEMA_VERSION,
        "baseline": baseline_name,
        "baseline_frame_source": base_frame_source,
        "required_scenarios": required_scenarios,
        "scenario_names": scenario_names,
        "any_regression": any_regression,
        "any_invalid": any_invalid,
        "thresholds": {
            "min_frames": min_frames,
            "p99_regress_pct": p99_regress_pct,
            "drop_regress_pct": drop_regress_pct,
            "drop_regress_abs_pp": drop_regress_abs_pp,
            "drop_8ms_abs_pp": drop_8ms_abs_pp,
            "spread_warn_pct": spread_warn_pct,
            "require_canonical_frame_source": not allow_diagnostic_frame_source,
        },
        "ranking": ranking,
        "variants": out_variants,
    }


# =============================================================================
# Markdown Report Formatter
# =============================================================================
def _fmt_delta(delta: Optional[dict[str, Any]], unit: str = "ms", is_base: bool = False) -> str:
    if is_base:
        return "base"
    if not delta or delta.get("delta_median_abs") is None:
        return "N/A"
    d_abs = float(delta["delta_median_abs"])
    d_pct = delta["delta_median_pct"]
    sign = "+" if d_abs > 0 else ""
    if d_pct is None:
        return f"{sign}{d_abs:.2f}{unit} (NEW)" if abs(d_abs) > 1e-9 else f"0.00{unit}"
    psign = "+" if d_pct > 0 else ""
    return f"{sign}{d_abs:.2f}{unit} ({psign}{d_pct:.1f}%)"


def _fmt_stat_spread(st: dict[str, Any], decimals: int = 2) -> str:
    med = float(st["median"])
    lo = float(st["min"])
    hi = float(st["max"])
    if st["n"] <= 1:
        return f"{med:.{decimals}f}"
    return f"{med:.{decimals}f} [{lo:.{decimals}f}..{hi:.{decimals}f}]"


def render_markdown(report: dict[str, Any]) -> str:
    base = report["baseline"]
    variants: dict[str, dict[str, Any]] = report["variants"]
    scen_names: list[str] = report["scenario_names"]
    th = report["thresholds"]

    lines: list[str] = []
    lines.append("# TB376FC A/B Performance Benchmark Comparison")
    lines.append("")
    lines.append(
        f"- **Baseline**: `{base}` | **Variants**: {', '.join(f'`{v}`' for v in variants)} | "
        f"**Ranking (valid no-regression, lowest P99; INVALID last)**: {' > '.join(f'`{v}`' for v in report['ranking'])}"
    )
    lines.append(
        f"- **Validity & regression gates**: `frame_source == {report.get('baseline_frame_source', CANONICAL_FRAME_SOURCE)}` "
        f"(no cross-source comparison), `min_frames >= {th.get('min_frames', DEFAULT_MIN_FRAMES)}`, "
        f"`active_duration_s > 0`, full baseline scenario coverage; "
        f"P99 `> +{th['p99_regress_pct']:.1f}%` OR drop/jank rate "
        f"`> +{th['drop_regress_pct']:.1f}%` (min `+{th['drop_regress_abs_pp']:.2f} pp` for `>16.67ms`, "
        f"`+{th['drop_8ms_abs_pp']:.2f} pp` for `>8.33ms`)"
    )
    lines.append("")

    # 1. Overall Summary Table
    lines.append("## Overall Summary (Median [Min..Max] across Repeated Runs)")
    lines.append("")
    lines.append(
        "| Variant | N | FPS Avg | 1% Low | P50 (ms) | P95 (ms) | P99 (ms) | P99 Δ vs Base | "
        "P99.9 (ms) | >8.33ms % | >16.67ms % (Δ) | Verdict |"
    )
    lines.append("|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|")
    for vname, vd in variants.items():
        ov = vd["overall"]
        od = vd["overall_deltas"]
        is_base = vname == base
        verdict = vd["verdict"]
        verdict_badge = {
            "BASELINE": "BASELINE",
            "IMPROVED": "PASS (IMPROVED)",
            "NEUTRAL": "PASS (NEUTRAL)",
            "REGRESSION": "**REGRESSION**",
            "INVALID": "**INVALID**",
        }.get(verdict, verdict)
        if verdict == "INVALID":
            n_str = f"{vd.get('valid_run_count', 0)}/{vd['run_count']}"
            has_frames = float(ov["frame_count"]["max"]) > 0.0
            fps_s = _fmt_stat_spread(ov["fps_avg"], 1) if has_frames else "N/A"
            low_s = _fmt_stat_spread(ov["fps_1pct_low"], 1) if has_frames else "N/A"
            p50_s = f"{ov['frame_time_ms']['p50']['median']:.2f}" if has_frames else "N/A"
            p95_s = f"{ov['frame_time_ms']['p95']['median']:.2f}" if has_frames else "N/A"
            p99_s = _fmt_stat_spread(ov["frame_time_ms"]["p99"], 2) if has_frames else "N/A"
            p999_s = f"{ov['frame_time_ms']['p99_9']['median']:.2f}" if has_frames else "N/A"
            j8_s = f"{ov['jank_pct']['gt_8_33ms']['median']:.2f}%" if has_frames else "N/A"
            j16_s = f"{ov['jank_pct']['gt_16_67ms']['median']:.2f}% (N/A)" if has_frames else "N/A"
            lines.append(
                f"| `{vname}` | {n_str} | {fps_s} | {low_s} | {p50_s} | {p95_s} | {p99_s} "
                f"| N/A (INVALID) | {p999_s} | {j8_s} | {j16_s} | {verdict_badge} |"
            )
            continue
        lines.append(
            f"| `{vname}` | {vd['run_count']} "
            f"| {_fmt_stat_spread(ov['fps_avg'], 1)} "
            f"| {_fmt_stat_spread(ov['fps_1pct_low'], 1)} "
            f"| {ov['frame_time_ms']['p50']['median']:.2f} "
            f"| {ov['frame_time_ms']['p95']['median']:.2f} "
            f"| {_fmt_stat_spread(ov['frame_time_ms']['p99'], 2)} "
            f"| {_fmt_delta(od.get('frame_time_ms', {}).get('p99'), 'ms', is_base)} "
            f"| {ov['frame_time_ms']['p99_9']['median']:.2f} "
            f"| {ov['jank_pct']['gt_8_33ms']['median']:.2f}% "
            f"| {ov['jank_pct']['gt_16_67ms']['median']:.2f}% ({_fmt_delta(od.get('jank_pct', {}).get('gt_16_67ms'), 'pp', is_base)}) "
            f"| {verdict_badge} |"
        )
    lines.append("")

    # 2. Overall Stage Latency Breakdown Table
    present_stages = [
        sk for sk in STAGE_KEYS
        if any(sk in vd["overall"].get("stage_latencies_ms", {}) for vd in variants.values())
    ]
    if present_stages:
        lines.append("## Overall Pipeline Stage Latencies (Median Mean / P99, ΔP99 vs Base)")
        lines.append("")
        hdr = "| Variant | " + " | ".join(sk.replace("_ms", "") for sk in present_stages) + " |"
        sep = "|---|" + "|".join("---:" for _ in present_stages) + "|"
        lines.append(hdr)
        lines.append(sep)
        for vname, vd in variants.items():
            is_base = vname == base
            is_invalid = vd["verdict"] == "INVALID"
            cells: list[str] = []
            for sk in present_stages:
                st = vd["overall"].get("stage_latencies_ms", {}).get(sk)
                sd = vd["overall_deltas"].get("stage_latencies_ms", {}).get(sk)
                if not st or float(st.get("count", {}).get("max", 0.0)) <= 0.0:
                    cells.append("N/A")
                    continue
                p99_v = st["p99"]["median"]
                mean_v = st["mean"]["median"]
                if is_base or is_invalid or not sd:
                    cells.append(f"{mean_v:.2f} / {p99_v:.2f}ms")
                else:
                    cells.append(f"{mean_v:.2f} / {p99_v:.2f}ms ({_fmt_delta(sd['p99'], 'ms', False)})")
            lines.append(f"| `{vname}` | " + " | ".join(cells) + " |")
        lines.append("")

    # 2b. Metal Correlation & CPU Time Source Table (when present)
    has_metal_corr = any(
        vd.get("metal_correlation", {}).get("binding_sources")
        or vd.get("metal_correlation", {}).get("cpu_time_sources")
        or int(vd.get("metal_correlation", {}).get("causal_ok_pct", {}).get("n", 0)) > 0
        for vd in variants.values()
    )
    if has_metal_corr:
        lines.append("## Metal Correlation & CPU Timing Source")
        lines.append("")
        lines.append("| Variant | Binding Source | CPU Time Source | Causal OK (%) | RB < Create - 1ms (%) | Misbind Flag |")
        lines.append("|---|---|---|---|---:|---|")
        for vname, vd in variants.items():
            mc = vd.get("metal_correlation", {})
            bsrc = ", ".join(mc.get("binding_sources", [])) or "N/A"
            csrc = ", ".join(mc.get("cpu_time_sources", [])) or "N/A"
            ok_st = mc.get("causal_ok_pct", {})
            bad_st = mc.get("rb_before_create_1ms_pct", {})
            ok_s = f"{ok_st['median']:.2f}%" if int(ok_st.get("n", 0)) > 0 else "N/A"
            bad_s = f"{bad_st['max']:.2f}%" if int(bad_st.get("n", 0)) > 0 else "N/A"
            flag_s = "**CAUSAL_FENCE_MISBIND**" if int(mc.get("misbind_run_count", 0)) > 0 else "OK"
            lines.append(f"| `{vname}` | `{bsrc}` | `{csrc}` | {ok_s} | {bad_s} | {flag_s} |")
        lines.append("")

    # 3. Per-Scenario Comparison Tables
    if scen_names:
        lines.append("## Per-Scenario Breakdown")
        lines.append("")
        for sname in scen_names:
            lines.append(f"### {sname}")
            lines.append("")
            lines.append(
                "| Variant | N | FPS Avg | 1% Low | P50 (ms) | P99 (ms) [min..max] | P99 Δ vs Base | "
                ">8.33ms % | >16.67ms % (Δ) | Flags |"
            )
            lines.append("|---|---:|---:|---:|---:|---:|---:|---:|---:|---|")
            for vname, vd in variants.items():
                is_invalid = vd["verdict"] == "INVALID"
                sc = vd["scenarios"].get(sname)
                if not sc or float(sc["frame_count"]["max"]) <= 0.0:
                    flag_s = "INVALID (missing)" if is_invalid else "missing"
                    lines.append(f"| `{vname}` | 0 | N/A | N/A | N/A | N/A | N/A | N/A | N/A | {flag_s} |")
                    continue
                is_base = vname == base
                sd = vd["scenario_deltas"].get(sname)
                p99_delta_str = "N/A (INVALID)" if is_invalid else (_fmt_delta(sd["frame_time_ms"]["p99"], "ms", is_base) if sd else "-")
                j16_delta_str = "N/A" if is_invalid else (_fmt_delta(sd["jank_pct"]["gt_16_67ms"], "pp", is_base) if sd else "-")
                sc_regs = [r["code"] for r in vd["regressions"] if r["scope"] == sname]
                if is_invalid:
                    flag_str = "INVALID"
                elif sc_regs:
                    flag_str = ", ".join(sc_regs)
                else:
                    flag_str = "base" if is_base else "OK"
                lines.append(
                    f"| `{vname}` | {sc['run_count']} "
                    f"| {sc['fps_avg']['median']:.1f} "
                    f"| {sc['fps_1pct_low']['median']:.1f} "
                    f"| {sc['frame_time_ms']['p50']['median']:.2f} "
                    f"| {_fmt_stat_spread(sc['frame_time_ms']['p99'], 2)} "
                    f"| {p99_delta_str} "
                    f"| {sc['jank_pct']['gt_8_33ms']['median']:.2f}% "
                    f"| {sc['jank_pct']['gt_16_67ms']['median']:.2f}% ({j16_delta_str}) "
                    f"| {flag_str} |"
                )
            lines.append("")

    # 4. Regressions & Warnings Section
    lines.append("## Regression & Data-Quality Flags")
    lines.append("")
    found_any = False
    for vname, vd in variants.items():
        for reason in vd.get("invalid_reasons", []):
            found_any = True
            lines.append(f"- **[INVALID] `{vname}`**: {reason}")
        for reg in vd["regressions"]:
            found_any = True
            lines.append(f"- **[REGRESSION] `{vname}` ({reg['scope']})**: {reg['reason']}")
        for warn in vd["warnings"]:
            found_any = True
            lines.append(f"- **[WARNING] `{vname}` ({warn['scope']})**: {warn['reason']}")
    if not found_any:
        lines.append("- None (0 invalid, 0 regressions, 0 warnings).")
    lines.append("")
    return "\n".join(lines)


# =============================================================================
# Input Loading Helpers
# =============================================================================
def _expand_variant_paths(spec: str) -> list[Path]:
    paths: list[Path] = []
    for raw_token in spec.split(","):
        token = raw_token.strip()
        if not token:
            continue
        p = Path(token)
        if p.is_dir():
            paths.extend(
                jf for jf in sorted(p.glob("*.json")) if not jf.name.endswith(".perfetto.json")
            )
        elif any(ch in token for ch in "*?[]"):
            paths.extend(
                Path(m)
                for m in sorted(glob.glob(token))
                if not m.endswith(".perfetto.json")
            )
        else:
            paths.append(p)
    return paths


def _is_perf_summary_doc(doc: Any) -> bool:
    return isinstance(doc, dict) and isinstance(doc.get("overall"), dict)


def load_variants_from_args(
    variant_specs: Sequence[str],
    input_dir: Optional[str],
) -> dict[str, list[tuple[str, dict[str, Any]]]]:
    result: dict[str, list[tuple[str, dict[str, Any]]]] = {}

    if input_dir:
        root = Path(input_dir)
        if not root.is_dir():
            raise FileNotFoundError(f"Input directory not found: {input_dir}")
        for child in sorted(root.iterdir()):
            if child.is_dir():
                matched: list[tuple[str, dict[str, Any]]] = []
                for jf in sorted(child.glob("*.json")):
                    if jf.name.endswith(".perfetto.json"):
                        continue
                    doc = json.loads(jf.read_text(encoding="utf-8"))
                    if _is_perf_summary_doc(doc):
                        matched.append((str(jf), doc))
                if matched:
                    result[child.name] = matched

    for spec in variant_specs:
        if "=" not in spec:
            raise ValueError(f"Invalid --variant spec '{spec}' (expected NAME=file1.json,file2.json or NAME=dir)")
        vname, rhs = spec.split("=", 1)
        vname = vname.strip()
        if not vname:
            raise ValueError(f"Empty variant name in '{spec}'")
        jfiles = _expand_variant_paths(rhs)
        if not jfiles:
            raise FileNotFoundError(f"No JSON files matched for variant '{vname}': {rhs}")
        loaded = result.setdefault(vname, [])
        for jf in jfiles:
            doc = json.loads(jf.read_text(encoding="utf-8"))
            if _is_perf_summary_doc(doc):
                loaded.append((str(jf), doc))
        if not loaded:
            raise ValueError(f"No valid PerfTrace summary JSONs found for variant '{vname}': {rhs}")

    return result


# =============================================================================
# Offline Self-Test Suite (synthetic 3x A/B/C/D summaries)
# =============================================================================
def _make_synthetic_summary(
    *,
    fps_avg: float,
    fps_1pct: float,
    p50: float,
    p95: float,
    p99: float,
    p99_9: float,
    jank8_pct: float,
    jank16_pct: float,
    jank16_cnt: int,
    wus_p99: float,
    dpu_p99: float,
    gpu_p99: float,
    dropped_ring: int = 0,
    cc_p99_override: Optional[float] = None,
    cc_jank16_override: Optional[float] = None,
    frame_source: str = CANONICAL_FRAME_SOURCE,
) -> dict[str, Any]:
    def mk_scope(sid: int, sname: str, sc_p99: float, sc_j16: float, sc_j16_cnt: int) -> dict[str, Any]:
        return {
            "scenario_id": sid,
            "scenario_name": sname,
            "duration_s": 12.0,
            "idle_excluded_s": 0.4,
            "frame_count": 1400,
            "fps_avg": fps_avg,
            "fps_1pct_low": fps_1pct,
            "frame_time_ms": {
                "mean": round(p50 + 0.35, 3),
                "min": 7.9,
                "p50": p50,
                "p90": round((p50 + p95) * 0.5, 3),
                "p95": p95,
                "p99": sc_p99,
                "p99_9": max(sc_p99 + 1.5, p99_9),
                "max": max(sc_p99 + 4.0, p99_9 + 2.0),
            },
            "jank_counts": {
                "gt_8_33ms": int(round(1400 * jank8_pct / 100.0)),
                "gt_16_67ms": sc_j16_cnt,
                "gt_33_33ms": 1 if sc_j16 >= 1.5 else 0,
                "gt_50ms": 0,
                "gt_100ms": 0,
            },
            "jank_pct": {
                "gt_8_33ms": jank8_pct,
                "gt_16_67ms": sc_j16,
                "gt_33_33ms": 0.07 if sc_j16 >= 1.5 else 0.0,
                "gt_50ms": 0.0,
                "gt_100ms": 0.0,
            },
            "stage_latencies_ms": {
                "gpu_exec_ms": {"count": 1400, "mean": gpu_p99 * 0.55, "p50": gpu_p99 * 0.5, "p95": gpu_p99 * 0.9, "p99": gpu_p99, "max": gpu_p99 * 1.2},
                "kmd_queue_wait_ms": {"count": 1400, "mean": 0.4, "p50": 0.3, "p95": 0.8, "p99": 1.1, "max": 2.0},
                "kmd_lock_wait_ms": {"count": 1400, "mean": 0.12, "p50": 0.08, "p95": 0.25, "p99": 0.4, "max": 0.9},
                "wus_wait_ms": {"count": 1400, "mean": wus_p99 * 0.45, "p50": wus_p99 * 0.4, "p95": wus_p99 * 0.85, "p99": wus_p99, "max": wus_p99 * 1.15},
                "dpu_latch_wait_ms": {"count": 1400, "mean": dpu_p99 * 0.5, "p50": dpu_p99 * 0.45, "p95": dpu_p99 * 0.88, "p99": dpu_p99, "max": dpu_p99 * 1.2},
                "touch_to_latch_ms": {"count": 1400, "mean": 11.2, "p50": 10.5, "p95": 15.0, "p99": sc_p99 + 2.0, "max": sc_p99 + 5.0},
                "m2v_encode_ms": {"count": 1400, "mean": 0.9, "p50": 0.85, "p95": 1.4, "p99": 1.8, "max": 2.5},
                "fence_irq_delay_ms": {"count": 1400, "mean": 0.08, "p50": 0.06, "p95": 0.14, "p99": 0.22, "max": 0.5},
            },
            "cpu_opp": {},
            "render_pass_stats": {},
            "stall_causes": {"wus_sync_stall": 12 if wus_p99 > 3.0 else 2, "gpu_bound": 4},
        }

    cc_p99 = cc_p99_override if cc_p99_override is not None else p99 + 1.2
    cc_j16 = cc_jank16_override if cc_jank16_override is not None else jank16_pct + 0.3
    cc_j16_cnt = int(round(1400 * cc_j16 / 100.0))

    return {
        "schema_version": 1,
        "header": {
            "event_count": 48000,
            "total_written": 48000 + dropped_ring,
            "dropped": dropped_ring,
            "wrapped": dropped_ring > 0,
            "timebase_hz": 24_000_000,
            "gpu_clk_hz": 19_200_000,
            "frame_source": frame_source,
            "trace_duration_s": 62.0,
            "active_duration_s": 60.0,
            "idle_excluded_s": 2.0,
        },
        "overall": mk_scope(0, "OVERALL", p99, jank16_pct, jank16_cnt),
        "scenarios": {
            "HOME_SWIPE": mk_scope(1, "HOME_SWIPE", p99 - 0.8, max(0.0, jank16_pct - 0.2), max(0, jank16_cnt - 3)),
            "CONTROL_CENTER": mk_scope(2, "CONTROL_CENTER", cc_p99, cc_j16, cc_j16_cnt),
            "TODAY_VIEW": mk_scope(3, "TODAY_VIEW", p99 + 0.3, jank16_pct, jank16_cnt),
            "MULTITASK_SWITCH": mk_scope(4, "MULTITASK_SWITCH", p99 + 0.5, jank16_pct + 0.1, jank16_cnt + 1),
            "VERTICAL_SCROLL": mk_scope(5, "VERTICAL_SCROLL", p99 - 0.5, max(0.0, jank16_pct - 0.1), max(0, jank16_cnt - 1)),
        },
        "slowest_frames": [],
        "stall_root_cause_summary": {},
    }


def run_self_test() -> int:
    with tempfile.TemporaryDirectory(prefix="tb376fc_compare_ab_test_") as td:
        root = Path(td)
        # Variant A (Baseline, 3x repeats)
        a_dir = root / "A"
        a_dir.mkdir()
        for idx, jitter in enumerate((-0.15, 0.0, 0.20), start=1):
            doc = _make_synthetic_summary(
                fps_avg=112.0 + jitter,
                fps_1pct=72.0 + jitter,
                p50=8.35,
                p95=11.40 + jitter,
                p99=14.80 + jitter,
                p99_9=21.5,
                jank8_pct=6.50,
                jank16_pct=0.80,
                jank16_cnt=11,
                wus_p99=4.8,
                dpu_p99=3.2,
                gpu_p99=5.4,
            )
            (a_dir / f"run{idx}.json").write_text(json.dumps(doc), encoding="utf-8")

        # Variant B (Clear win: -24% P99, lower WUS/DPU wait, fewer drops)
        b_dir = root / "B"
        b_dir.mkdir()
        for idx, jitter in enumerate((-0.10, 0.0, 0.12), start=1):
            doc = _make_synthetic_summary(
                fps_avg=118.4 + jitter,
                fps_1pct=94.0 + jitter,
                p50=8.33,
                p95=9.10 + jitter,
                p99=11.20 + jitter,
                p99_9=14.5,
                jank8_pct=2.10,
                jank16_pct=0.15,
                jank16_cnt=2,
                wus_p99=1.1,
                dpu_p99=1.4,
                gpu_p99=5.2,
            )
            (b_dir / f"run{idx}.json").write_text(json.dumps(doc), encoding="utf-8")

        # Variant C (Overall P99 regression +12% AND >16.67ms drop increase)
        c_dir = root / "C"
        c_dir.mkdir()
        for idx, jitter in enumerate((-0.20, 0.0, 0.25), start=1):
            doc = _make_synthetic_summary(
                fps_avg=104.0 + jitter,
                fps_1pct=58.0 + jitter,
                p50=8.50,
                p95=13.20 + jitter,
                p99=16.60 + jitter,
                p99_9=27.0,
                jank8_pct=11.20,
                jank16_pct=1.80,
                jank16_cnt=25,
                wus_p99=6.1,
                dpu_p99=4.5,
                gpu_p99=6.2,
                dropped_ring=12 if idx == 2 else 0,
            )
            (c_dir / f"run{idx}.json").write_text(json.dumps(doc), encoding="utf-8")

        # Variant D (Neutral overall, but localized CONTROL_CENTER P99 regression +9%!)
        d_dir = root / "D"
        d_dir.mkdir()
        for idx, jitter in enumerate((-0.05, 0.0, 0.08), start=1):
            doc = _make_synthetic_summary(
                fps_avg=112.2 + jitter,
                fps_1pct=72.1 + jitter,
                p50=8.35,
                p95=11.35 + jitter,
                p99=14.75 + jitter,
                p99_9=21.2,
                jank8_pct=6.45,
                jank16_pct=0.78,
                jank16_cnt=11,
                wus_p99=4.7,
                dpu_p99=3.1,
                gpu_p99=5.3,
                cc_p99_override=17.50 + jitter,
                cc_jank16_override=1.55,
            )
            (d_dir / f"run{idx}.json").write_text(json.dumps(doc), encoding="utf-8")

        # Stray non-summary JSON inside a variant dir must be skipped cleanly
        (a_dir / "capture.meta.json").write_text(json.dumps({"profile": 5}), encoding="utf-8")

        loaded = load_variants_from_args([], str(root))
        assert list(loaded.keys()) == ["A", "B", "C", "D"]
        assert len(loaded["A"]) == 3

        # Also verify explicit --variant NAME=file1,file2,file3 and NAME=dir syntax
        explicit = load_variants_from_args(
            [
                f"A={a_dir / 'run1.json'},{a_dir / 'run2.json'},{a_dir / 'run3.json'}",
                f"B={b_dir}",
            ],
            None,
        )
        assert list(explicit.keys()) == ["A", "B"] and len(explicit["A"]) == 3 and len(explicit["B"]) == 3

        report = compare_variants(loaded, baseline_name="A")

        assert report["baseline"] == "A"
        assert report["any_regression"] is True
        assert report["variants"]["A"]["verdict"] == "BASELINE"
        assert report["variants"]["B"]["verdict"] == "IMPROVED"
        assert report["variants"]["C"]["verdict"] == "REGRESSION"
        assert report["variants"]["D"]["verdict"] == "REGRESSION"

        # Verify exact median & min-max spread math on A
        a_p99 = report["variants"]["A"]["overall"]["frame_time_ms"]["p99"]
        assert a_p99["n"] == 3
        assert abs(a_p99["median"] - 14.80) < 1e-4
        assert abs(a_p99["min"] - 14.65) < 1e-4
        assert abs(a_p99["max"] - 15.00) < 1e-4
        assert abs(a_p99["spread"] - 0.35) < 1e-4

        # Verify B's delta vs A: 11.20 - 14.80 = -3.60 ms (-24.32%)
        b_p99_d = report["variants"]["B"]["overall_deltas"]["frame_time_ms"]["p99"]
        assert abs(b_p99_d["delta_median_abs"] - (-3.60)) < 1e-3
        assert abs(b_p99_d["delta_median_pct"] - (-24.32)) < 0.05
        assert report["ranking"][0] == "B"

        # Verify C flagged both REGRESSION_P99, REGRESSION_DROPS, and WARN_RING_DROPPED
        c_reg_codes = {r["code"] for r in report["variants"]["C"]["regressions"]}
        c_warn_codes = {w["code"] for w in report["variants"]["C"]["warnings"]}
        assert "REGRESSION_P99" in c_reg_codes
        assert "REGRESSION_DROPS" in c_reg_codes
        assert "WARN_RING_DROPPED" in c_warn_codes

        # Verify D caught scenario-local CONTROL_CENTER regression even though overall was neutral
        d_cc_regs = [r for r in report["variants"]["D"]["regressions"] if r["scope"] == "CONTROL_CENTER"]
        assert len(d_cc_regs) >= 2

        # Verify Markdown & JSON rendering round-trip cleanly
        md = render_markdown(report)
        assert "## Overall Summary" in md
        assert "## Overall Pipeline Stage Latencies" in md
        assert "### CONTROL_CENTER" in md
        assert "**REGRESSION**" in md
        assert "PASS (IMPROVED)" in md

        out_json = root / "comparison.json"
        out_md = root / "comparison.md"
        rc = main(
            [
                "--input-dir",
                str(root),
                "--baseline",
                "A",
                "--out-json",
                str(out_json),
                "--out-md",
                str(out_md),
                "--quiet",
            ]
        )
        assert rc == 0 and out_json.exists() and out_md.exists()
        parsed = json.loads(out_json.read_text(encoding="utf-8"))
        assert parsed["ranking"][0] == "B"

        rc_fail = main(["--input-dir", str(root), "--baseline", "A", "--fail-on-regression", "--quiet"])
        assert rc_fail == 1

        # Variant E (0-frame hung capture): MUST be INVALID, NEVER IMPROVED, no -100%, ranked dead last!
        e_dir = root / "E"
        e_dir.mkdir()
        hung_doc = {
            "schema_version": 1,
            "validity": {
                "valid": False,
                "status": "INVALID",
                "invalid_reasons": ["frame_source=NONE", "overall.frame_count=0 < min_frames=10"],
            },
            "header": {
                "event_count": 109,
                "total_written": 109,
                "dropped": 0,
                "wrapped": False,
                "frame_source": "NONE",
                "active_duration_s": 0.0,
                "idle_excluded_s": 0.0,
            },
            "overall": {
                "scenario_id": 0,
                "scenario_name": "OVERALL",
                "duration_s": 0.0,
                "idle_excluded_s": 0.0,
                "frame_count": 0,
                "fps_avg": 0.0,
                "fps_1pct_low": 0.0,
                "frame_time_ms": {k: 0.0 for k in FRAME_TIME_KEYS},
                "jank_counts": {k: 0 for k in JANK_KEYS},
                "jank_pct": {k: 0.0 for k in JANK_KEYS},
                "stage_latencies_ms": {},
                "stall_causes": {},
            },
            "scenarios": {},
        }
        (e_dir / "run1.json").write_text(json.dumps(hung_doc), encoding="utf-8")
        (e_dir / "run2.json").write_text(json.dumps(hung_doc), encoding="utf-8")

        loaded_with_e = load_variants_from_args([], str(root))
        rep_e = compare_variants(loaded_with_e, baseline_name="A")
        assert rep_e["any_invalid"] is True
        assert rep_e["variants"]["E"]["verdict"] == "INVALID"
        assert rep_e["variants"]["E"]["overall_deltas"] == {}
        assert rep_e["ranking"][-1] == "E"  # Dead last, strictly below REGRESSION (C, D)
        assert rep_e["ranking"].index("E") > rep_e["ranking"].index("C")
        assert rep_e["ranking"].index("E") > rep_e["ranking"].index("D")
        md_e = render_markdown(rep_e)
        assert "**INVALID**" in md_e
        e_rows = [ln for ln in md_e.splitlines() if ln.startswith("| `E` |")]
        assert e_rows and all("-100.0%" not in ln for ln in e_rows), e_rows

        # Only A (baseline) + E (INVALID) -> --fail-on-regression MUST exit non-zero even with 0 regressions!
        rc_inv = main([
            "--variant", f"A={a_dir}",
            "--variant", f"E={e_dir}",
            "--baseline", "A",
            "--fail-on-regression",
            "--quiet",
        ])
        assert rc_inv == 1

        # Invalid baseline MUST fail loudly!
        err_buf = io.StringIO()
        with contextlib.redirect_stderr(err_buf):
            rc_bad_base = main([
                "--variant", f"E={e_dir}",
                "--variant", f"B={b_dir}",
                "--baseline", "E",
                "--quiet",
            ])
        assert rc_bad_base == 1
        assert "Baseline variant 'E' is INVALID" in err_buf.getvalue()

        # Non-canonical frame_source (e.g. FENCE_IRQ) MUST be INVALID even with 1400 frames,
        # and mismatched frame_source comparisons MUST be forbidden!
        fence_doc = _make_synthetic_summary(
            fps_avg=119.5, fps_1pct=105.0, p50=8.33, p95=8.5, p99=9.0, p99_9=10.0,
            jank8_pct=0.5, jank16_pct=0.0, jank16_cnt=0, wus_p99=0.5, dpu_p99=0.5, gpu_p99=4.0,
            frame_source="FENCE_IRQ",
        )
        flip_doc = _make_synthetic_summary(
            fps_avg=118.0, fps_1pct=98.0, p50=8.33, p95=8.8, p99=9.8, p99_9=11.0,
            jank8_pct=1.0, jank16_pct=0.05, jank16_cnt=1, wus_p99=0.8, dpu_p99=0.8, gpu_p99=4.5,
            frame_source="DPU_FLIP_SUBMIT",
        )
        rep_nc = compare_variants(
            {"A": loaded["A"], "FENCE_VAR": [("f1.json", fence_doc)]},
            baseline_name="A",
        )
        assert rep_nc["any_invalid"] is True
        assert rep_nc["variants"]["FENCE_VAR"]["verdict"] == "INVALID"
        assert any("non_canonical_frame_source=FENCE_IRQ" in r for r in rep_nc["variants"]["FENCE_VAR"]["invalid_reasons"])
        assert any("mismatched_frame_source=FENCE_IRQ" in r for r in rep_nc["variants"]["FENCE_VAR"]["invalid_reasons"])

        try:
            compare_variants(
                {"FENCE_BASE": [("f1.json", fence_doc)], "B": loaded["B"]},
                baseline_name="FENCE_BASE",
            )
            raise AssertionError("Non-canonical FENCE_IRQ baseline should have failed")
        except InvalidBaselineError as exc:
            assert "non_canonical_frame_source=FENCE_IRQ" in str(exc)

        rep_mm = compare_variants(
            {"FLIP_BASE": [("fl1.json", flip_doc)], "FENCE_VAR": [("fe1.json", fence_doc)]},
            baseline_name="FLIP_BASE",
            allow_diagnostic_frame_source=True,
        )
        assert rep_mm["any_invalid"] is True
        assert rep_mm["variants"]["FENCE_VAR"]["verdict"] == "INVALID"
        assert any("mismatched_frame_source=FENCE_IRQ" in r for r in rep_mm["variants"]["FENCE_VAR"]["invalid_reasons"])

        # CAUSAL_FENCE_MISBIND warning propagation (>5% rb_before_create_1ms_pct surfaces warning without INVALID!)
        misbind_doc = json.loads(json.dumps(loaded["A"][0][1]))
        misbind_doc["header"]["cpu_time_source"] = "WALL_CLOCK_FALLBACK"
        misbind_doc["metal_correlation"] = {
            "binding_source": "legacy_inline_fence",
            "cb_total": 1000,
            "cb_fence_bound_count": 1000,
            "cb_fence_bound_pct": 100.0,
            "cb_fence_causal_checked": 1000,
            "cb_fence_causal_ok_count": 120,
            "cb_fence_causal_ok_pct": 12.0,
            "cb_fence_rb_before_create_1ms_count": 850,
            "cb_fence_rb_before_create_1ms_pct": 85.0,
            "cb_fence_rb_before_create_10us_count": 880,
            "coalesced_submit_binds": 0,
            "multi_fence_cb_count": 0,
            "causal_fence_misbind": True,
            "warnings": ["CAUSAL_FENCE_MISBIND"],
        }
        exact_doc = json.loads(json.dumps(loaded["B"][0][1]))
        exact_doc["header"]["cpu_time_source"] = "THREAD_EXTENDED_INFO"
        exact_doc["metal_correlation"] = {
            "binding_source": "turnip_queue_submit_exact",
            "cb_total": 1000,
            "cb_fence_bound_count": 1000,
            "cb_fence_bound_pct": 100.0,
            "cb_fence_causal_checked": 1000,
            "cb_fence_causal_ok_count": 1000,
            "cb_fence_causal_ok_pct": 100.0,
            "cb_fence_rb_before_create_1ms_count": 0,
            "cb_fence_rb_before_create_1ms_pct": 0.0,
            "cb_fence_rb_before_create_10us_count": 0,
            "coalesced_submit_binds": 10,
            "multi_fence_cb_count": 2,
            "causal_fence_misbind": False,
            "warnings": [],
        }
        rep_mc = compare_variants(
            {"LEGACY": [("l1.json", misbind_doc)], "EXACT": [("e1.json", exact_doc)]},
            baseline_name="LEGACY",
        )
        assert rep_mc["variants"]["LEGACY"]["verdict"] == "BASELINE"
        assert rep_mc["variants"]["EXACT"]["verdict"] == "IMPROVED"
        assert any(w["code"] == "CAUSAL_FENCE_MISBIND" for w in rep_mc["variants"]["LEGACY"]["warnings"])
        assert not any(w["code"] == "CAUSAL_FENCE_MISBIND" for w in rep_mc["variants"]["EXACT"]["warnings"])
        md_mc = render_markdown(rep_mc)
        assert "CAUSAL_FENCE_MISBIND" in md_mc
        assert "## Metal Correlation & CPU Timing Source" in md_mc

    print(
        "[PASS] compare_ab_runs.py --self-test: 3x A/B/C/D/E aggregation, "
        "median/mean/min-max spread, ms/% deltas, >5% P99 & drop regression gates, "
        "INVALID 0-frame/hung/bad-baseline gating, stage latencies, Markdown + JSON verified"
    )
    return 0


# =============================================================================
# CLI Entrypoint
# =============================================================================
def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Aggregate repeated TB376FC PerfTrace JSON summaries across A/B variants"
    )
    p.add_argument(
        "--self-test",
        action="store_true",
        help="Run strictly offline synthetic A/B/C/D verification suite",
    )
    p.add_argument(
        "--input-dir",
        default=None,
        help="Directory containing per-variant subdirectories (e.g. A/*.json, B/*.json)",
    )
    p.add_argument(
        "--variant",
        action="append",
        default=[],
        help="Variant spec NAME=path1.json,path2.json or NAME=dir (repeatable)",
    )
    p.add_argument(
        "--baseline",
        default=None,
        help="Baseline variant name (defaults to 'A' if present, else first variant)",
    )
    p.add_argument("--out-md", default=None, help="Write Markdown report to this path")
    p.add_argument("--out-json", default=None, help="Write structured JSON report to this path")
    p.add_argument(
        "--min-frames",
        type=int,
        default=DEFAULT_MIN_FRAMES,
        help=f"Minimum overall active frame count per run for VALID status (default: {DEFAULT_MIN_FRAMES})",
    )
    p.add_argument(
        "--p99-regress-pct",
        type=float,
        default=5.0,
        help="Flag P99 regression when median increases by more than this %% (default: 5.0)",
    )
    p.add_argument(
        "--drop-regress-pct",
        type=float,
        default=5.0,
        help="Flag frame-drop regression when relative increase exceeds this %% (default: 5.0)",
    )
    p.add_argument(
        "--drop-regress-abs-pp",
        type=float,
        default=0.10,
        help="Minimum absolute percentage-point increase for >16.67ms drop flag (default: 0.10)",
    )
    p.add_argument(
        "--fail-on-regression",
        action="store_true",
        help="Exit with code 1 if any non-baseline variant is INVALID or triggers a regression flag",
    )
    p.add_argument("--quiet", action="store_true", help="Suppress printing Markdown report to stdout")
    return p


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    if args.self_test:
        return run_self_test()

    if not args.input_dir and not args.variant:
        parser.print_help()
        return 2

    variant_runs = load_variants_from_args(args.variant, args.input_dir)
    try:
        report = compare_variants(
            variant_runs,
            baseline_name=args.baseline,
            min_frames=args.min_frames,
            p99_regress_pct=args.p99_regress_pct,
            drop_regress_pct=args.drop_regress_pct,
            drop_regress_abs_pp=args.drop_regress_abs_pp,
        )
    except InvalidBaselineError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    md = render_markdown(report)

    if args.out_md:
        out_md = Path(args.out_md)
        out_md.parent.mkdir(parents=True, exist_ok=True)
        out_md.write_text(md, encoding="utf-8")
    if args.out_json:
        out_json = Path(args.out_json)
        out_json.parent.mkdir(parents=True, exist_ok=True)
        out_json.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    if not args.quiet and not args.out_md:
        print(md)
    elif not args.quiet:
        print(
            f"Wrote comparison report: baseline={report['baseline']} "
            f"variants={len(report['variants'])} any_regression={report['any_regression']} "
            f"any_invalid={report['any_invalid']}"
        )

    if args.fail_on_regression and (report["any_regression"] or report["any_invalid"]):
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
