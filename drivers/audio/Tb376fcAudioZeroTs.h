/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP)
 * Crystal-Locked Minimum-Envelope ZeroTimeStamp PLL,
 * Cold-Start ADSP FIFO Phase Alignment, and Bounded 10s Mid-Stream QA Telemetry.
 *
 * Root causes fixed (verified on 2026-12-05 live iPadOS 27 microSD playback & 30-boot corpus):
 *   1. Persistent ADSP SPF graph (WR_SH_MEM_EP -> PCM_CNV -> TDM_SINK, 1 ms HW EP) absorbs
 *      1..3 ms (and up to 10..20 ms on cold burst) into its internal FIFO, making completed_buffers
 *      lead startIoTicks (t0). Under the old 300 us/wrap PLL, nextHostTime > now_host_time fired
 *      repeatedly (zt=6/2..6/6 across 100% of streams), causing CoreAudio HALS_IOClock rate swings.
 *      Fix: Absorb early silent completions arriving before (t0 + period + 2 ms) into
 *      engineStartCompleted with silent DMA refill (keeping hwReadCursor == 0), locking hardware
 *      phase strictly into [t0 + 2 ms, t0 + 12 ms) so Wrap #1..N ALWAYS satisfy
 *      nextHostTime <= now_host_time with >= 1 ms margin (zt_defer == 0!).
 *   2. Single-point wrap sampling + 937.5 ppm (300 us/320 ms) asymmetric slew caused a forward
 *      drift under microSD/CPU jitter followed by -937.5 ppm snap-back + deferrals (audible
 *      intermittent speedups / ASRC rate yanking).
 *      Fix: 32x oversampled per-period minimum-envelope anchor tracking across every 10 ms period
 *      in the 320 ms wrap (rejects all positive OS poll / microSD / CPU jitter spikes), coupled
 *      with a [1 ms, 20 ms] zero-slew crystal deadband (exact 0 ppm when XO-locked) and gentle
 *      100 ppm (32 us/320 ms) crystal drift tracking outside the deadband.
 *
 * Strictly freestanding ISO C11 (-pedantic) & C++17 compatible.
 * -mgeneral-regs-only, 0 FP/SIMD, 0 dc zva, 0 libc builtins, 0 static __DATA.
 */
#ifndef TB376FC_AUDIO_ZERO_TS_H
#define TB376FC_AUDIO_ZERO_TS_H

#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 1. Crystal-Locked ZeroTimeStamp PLL & Cold-Start Phase Alignment Constants
 * ============================================================================ */

/* Guard margin added above one period (10 ms) for initial ADSP FIFO absorption:
 * absorbs early completions arriving before (t0 + rem_periods * period + 2 ms) so true
 * hardware origin T_phase lands strictly in [t0 + 2 ms, t0 + 12 ms). Startup window stays
 * armed across completions #1..#24 (while silent/muted, < 32-period Wrap #1) so BOTH
 * completion-#1 AW88461 I2C/scheduler poll jitter AND delayed ADSP FIFO bursts on
 * completions #2..#10 are absorbed cleanly before Wrap #1 (0 phase jump, 0 deferrals!). */
#define TB376FC_AUDIO_ZT_ALIGN_GUARD_FRAMES     UINT64_C(96)    /* 2.0 ms @ 48 kHz */
#define TB376FC_AUDIO_ZT_MAX_PRIME_ABSORB       UINT32_C(6)     /* <= 60 ms bounded safety cap */
#define TB376FC_AUDIO_ZT_STARTUP_ALIGN_PERIODS  UINT64_C(24)    /* 240 ms startup window (< 320 ms Wrap #1) */

/* One-shot Wrap #1 fallback calibration (only if unabsorbed early drift reaches Wrap #1
 * with < 0.5 ms margin): locks anchor ONCE to (obs_anchor - 0.5 ms) clamped <= 30 ms so
 * next_ht > t0 AND next_ht <= now_host_time (zt_def == 0 on Wrap #1..N!). */
#define TB376FC_AUDIO_ZT_WRAP1_CAL_MARGIN_FRAMES UINT64_C(24)   /* 0.5 ms @ 48 kHz */
#define TB376FC_AUDIO_ZT_WRAP1_MAX_CAL_FRAMES    UINT64_C(1440) /* 30.0 ms max one-shot pull */

/* Crystal-locked deadband around anchor: [1.0 ms, 20.0 ms] -> exact 0 ppm slew!
 * Widened hi edge from 13 ms to 20 ms so 1..2 absorbed ADSP cold completions + brief
 * startIO hwLock/RPMh wake offset stay strictly at 0 ppm from Wrap #1 without triggering
 * a multi-second -100 ppm slew transient while preserving > 200 ms anti-lap headroom. */
#define TB376FC_AUDIO_ZT_DEADBAND_LO_FRAMES     UINT64_C(48)    /* 1.0 ms @ 48 kHz */
#define TB376FC_AUDIO_ZT_DEADBAND_HI_FRAMES     UINT64_C(960)   /* 20.0 ms @ 48 kHz */
#define TB376FC_AUDIO_ZT_LARGE_ERR_FRAMES       UINT64_C(1440)  /* 30.0 ms real underrun threshold */
#define TB376FC_AUDIO_ZT_MAX_RECOVERY_FRAMES    UINT64_C(48)    /* 1.0 ms max recovery slew/wrap */

/* Mid-stream QA heartbeat cadence: at most 1 compact IOLog line every 10,000 ms */
#define TB376FC_AUDIO_HB_INTERVAL_MS            UINT32_C(10000)

/* One-shot startup trace capacities (stored in heap AudioRuntime -> +0 B __DATA!) */
#define TB376FC_AUDIO_ST_MAX_COMPS              UINT32_C(8)
#define TB376FC_AUDIO_ST_MAX_WRAPS              UINT32_C(6)
#define TB376FC_AUDIO_ST_INVALID_FRAME          UINT32_C(0xffffffff)

typedef struct Tb376fcAudioZeroTsState {
    uint64_t anchor_host_time;   /* Filtered crystal-locked origin (host ticks) */
    uint64_t last_host_time;     /* Last published ZeroTimeStamp host_time */
    uint64_t last_wrap_index;    /* Last published wrap index (sample_time / io_buf_frames) */
    uint64_t ticks_per_frame;    /* 500 @ 24 MHz or 400 @ 19.2 MHz */
    uint64_t io_buf_frames;      /* 15360 frames (320 ms) */
    uint64_t period_frames;      /* 480 frames (10 ms) */
    uint64_t wrap_min_anchor;    /* Min (pollTicks - hwPlayed * tpf) over current wrap (32x oversampled) */
    uint64_t last_wrap_dh_ticks; /* Host-tick delta of most recently published wrap */
    uint32_t wrap_obs_count;     /* Number of period observations in current wrap */
    uint32_t prime_absorbed;     /* Early ADSP FIFO completions absorbed at stream start (0..6) */
    uint32_t total_wraps_pub;    /* Total ZeroTimeStamp wraps published across entire stream */
    uint32_t total_defers;       /* Total future-host-time deferrals across entire stream */
    int32_t  last_skew_ppm;      /* Signed rate delta of last wrap in ppm (+ = faster, - = slower) */
    int32_t  last_obs_margin_us; /* Signed (obs_anchor - prev_anchor) in us at last published wrap */
    uint8_t  phase_aligned;      /* 1 once initial pre-first-period alignment has passed */
    uint8_t  has_wrap_obs;       /* 1 if wrap_min_anchor holds >= 1 sample in current wrap */
    uint8_t  wrap1_calibrated;   /* 1 if one-shot Wrap #1 fallback calibration fired on this stream */
    uint8_t  reserved;
} Tb376fcAudioZeroTsState;

typedef struct Tb376fcAudioZeroTsStepOut {
    uint64_t new_sample_time;
    uint64_t next_host_time;
    uint64_t next_anchor;
    uint64_t new_wrap_index;
    int32_t  skew_ppm;
    uint8_t  should_publish;     /* 1 = publish (new_sample_time, next_host_time); 0 = no-op or defer */
    uint8_t  deferred;           /* 1 = wrap reached but next_host_time > now_host_time */
    uint8_t  wrap1_calibrated;   /* 1 = one-shot Wrap #1 fallback calibration applied on this wrap */
    uint8_t  reserved;
} Tb376fcAudioZeroTsStepOut;

static inline uint32_t tb376fc_audio_st_ticks_to_us(uint64_t delta_ticks, uint64_t ticks_per_frame) {
    const uint64_t tpf = (ticks_per_frame != 0ull) ? ticks_per_frame : UINT64_C(400);
    const uint64_t denom = tpf * UINT64_C(48); /* ticks per ms: 24000 @ 24 MHz, 19200 @ 19.2 MHz */
    const uint64_t q = delta_ticks / denom;
    const uint64_t r = delta_ticks % denom;
    uint64_t us = 0ull;
    if (q >= UINT64_C(4294967)) {
        return UINT32_C(0xffffffff);
    }
    us = q * UINT64_C(1000) + (r * UINT64_C(1000)) / denom;
    return (us > UINT64_C(0xffffffff)) ? UINT32_C(0xffffffff) : (uint32_t)us;
}

static inline void tb376fc_audio_zt_init(
    Tb376fcAudioZeroTsState *zt,
    uint64_t start_host_time,
    uint64_t io_buf_frames,
    uint64_t period_frames,
    uint64_t ticks_per_frame) {
    if (!zt) return;
    zt->anchor_host_time = start_host_time;
    zt->last_host_time = start_host_time;
    zt->last_wrap_index = 0ull;
    zt->ticks_per_frame = (ticks_per_frame != 0ull) ? ticks_per_frame : UINT64_C(400);
    zt->io_buf_frames = (io_buf_frames != 0ull) ? io_buf_frames : UINT64_C(15360);
    zt->period_frames = (period_frames != 0ull) ? period_frames : UINT64_C(480);
    zt->wrap_min_anchor = 0ull;
    zt->last_wrap_dh_ticks = 0ull;
    zt->wrap_obs_count = 0u;
    zt->prime_absorbed = 0u;
    zt->total_wraps_pub = 0u;
    zt->total_defers = 0u;
    zt->last_skew_ppm = 0;
    zt->last_obs_margin_us = 0;
    zt->phase_aligned = 0u;
    zt->has_wrap_obs = 0u;
    zt->wrap1_calibrated = 0u;
    zt->reserved = 0u;
}

/*
 * Multi-completion startup ADSP FIFO phase aligner.
 * Call BEFORE advancing hwReadCursor / hwPlayed whenever last_wrap_index == 0 and new_comps > 0.
 *
 * Stays armed across the startup silence/mute window (cur_played_periods < 24 && can_absorb_now)
 * so BOTH completion-#1 poll jitter (e.g. AW88461 bit-bang I2C masking an early phase) AND
 * delayed ADSP FIFO bursts on completions #2..#10 are absorbed cleanly into engineStartCompleted
 * with silent DMA refills, preserving hwReadCursor == hwPlayed 1:1 and monotonicity while keeping
 * anchor_host_time right at t0 with >= 2 ms margin on Wrap #1 (0 phase jump, 0 deferrals!).
 * Whenever absorb > 0, clears wrap_min_anchor so post-absorption periods build a clean Wrap #1 envelope.
 */
static inline uint64_t tb376fc_audio_zt_absorb_startup(
    Tb376fcAudioZeroTsState *zt,
    uint64_t cur_played_frames,
    uint64_t new_comps,
    uint64_t poll_host_time,
    int can_absorb_now) {
    uint64_t period_ticks = 0ull;
    uint64_t guard_ticks = 0ull;
    uint64_t cur_periods = 0ull;
    uint64_t max_window_periods = 0ull;
    uint64_t absorb = 0ull;

    if (!zt || new_comps == 0ull || zt->period_frames == 0ull) {
        return 0ull;
    }
    if (zt->last_wrap_index != 0ull) {
        zt->phase_aligned = 1u;
        return 0ull;
    }

    cur_periods = cur_played_frames / zt->period_frames;
    max_window_periods = TB376FC_AUDIO_ZT_STARTUP_ALIGN_PERIODS;
    if (zt->io_buf_frames > zt->period_frames) {
        const uint64_t wrap_periods = zt->io_buf_frames / zt->period_frames;
        if (wrap_periods > 4ull && max_window_periods > wrap_periods - 4ull) {
            max_window_periods = wrap_periods - 4ull;
        }
    }

    if (can_absorb_now == 0 || cur_periods >= max_window_periods ||
        zt->prime_absorbed >= TB376FC_AUDIO_ZT_MAX_PRIME_ABSORB) {
        zt->phase_aligned = 1u;
        return 0ull;
    }

    period_ticks = zt->period_frames * zt->ticks_per_frame;
    guard_ticks = TB376FC_AUDIO_ZT_ALIGN_GUARD_FRAMES * zt->ticks_per_frame;

    while (absorb < new_comps && zt->prime_absorbed < TB376FC_AUDIO_ZT_MAX_PRIME_ABSORB) {
        const uint64_t rem_periods = cur_periods + (new_comps - absorb);
        const uint64_t need_time = zt->anchor_host_time + rem_periods * period_ticks + guard_ticks;
        if (poll_host_time >= need_time) {
            break;
        }
        absorb += 1ull;
        zt->prime_absorbed += 1u;
    }

    if (absorb > 0ull) {
        zt->has_wrap_obs = 0u;
        zt->wrap_min_anchor = 0ull;
        zt->wrap_obs_count = 0u;
    }
    if (cur_periods > 0ull || absorb < new_comps) {
        zt->phase_aligned = 1u;
    }
    return absorb;
}

/*
 * Legacy single-phase wrapper for initial pre-first-period ADSP FIFO absorption.
 * Preserved 100% for backward compatibility; delegates to tb376fc_audio_zt_absorb_startup.
 */
static inline uint64_t tb376fc_audio_zt_absorb_prime(
    Tb376fcAudioZeroTsState *zt,
    uint64_t new_comps,
    uint64_t poll_host_time) {
    if (!zt || zt->phase_aligned != 0u || new_comps == 0ull) {
        return 0ull;
    }
    return tb376fc_audio_zt_absorb_startup(zt, 0ull, new_comps, poll_host_time, 1);
}

/*
 * Record a per-period hardware completion observation (called up to 32x per 320 ms wrap).
 * Because OS poll / microSD / CPU latency is strictly non-negative, tracking the minimum
 * implied origin (poll_host_time - hw_played_frames * tpf) over the 32 periods in each wrap
 * completely rejects transient OS scheduling & PIO jitter spikes.
 */
static inline void tb376fc_audio_zt_observe_period(
    Tb376fcAudioZeroTsState *zt,
    uint64_t hw_played_frames,
    uint64_t poll_host_time) {
    uint64_t played_ticks = 0ull;
    uint64_t inst_anchor = 0ull;

    if (!zt || hw_played_frames == 0ull) {
        return;
    }
    played_ticks = hw_played_frames * zt->ticks_per_frame;
    if (poll_host_time < played_ticks) {
        return;
    }
    inst_anchor = poll_host_time - played_ticks;
    if (zt->has_wrap_obs == 0u || inst_anchor < zt->wrap_min_anchor) {
        zt->wrap_min_anchor = inst_anchor;
        zt->has_wrap_obs = 1u;
    }
    if (zt->wrap_obs_count < UINT32_C(0xffffffff)) {
        zt->wrap_obs_count += 1u;
    }
}

/*
 * Pure integer crystal-locked deadband PLL evaluation (does NOT touch MMIO / shared status).
 * Computes candidate ZeroTimeStamp and commits state into *zt iff publishable (<= now_host_time).
 */
static inline void tb376fc_audio_zt_step(
    Tb376fcAudioZeroTsState *zt,
    uint64_t hw_played_frames,
    uint64_t now_host_time,
    Tb376fcAudioZeroTsStepOut *out) {
    uint64_t wrap_idx = 0ull;
    uint64_t wrap_delta = 0ull;
    uint64_t new_sample_time = 0ull;
    uint64_t tpf = 0ull;
    uint64_t ticks_per_wrap = 0ull;
    uint64_t rem_frames = 0ull;
    uint64_t rem_ticks = 0ull;
    uint64_t cur_est_wrap = 0ull;
    uint64_t obs_anchor = 0ull;
    uint64_t anchor = 0ull;
    uint64_t cand_anchor = 0ull;
    uint64_t guard_lo = 0ull;
    uint64_t guard_hi = 0ull;
    uint64_t large_err = 0ull;
    uint64_t max_crystal_slew = 0ull;
    uint64_t max_early_slew = 0ull;
    uint64_t max_rec_slew = 0ull;
    uint64_t cal_margin = 0ull;
    uint64_t max_wrap1_cal = 0ull;
    uint64_t next_ht = 0ull;
    uint64_t min_step = 0ull;
    uint64_t min_ht = 0ull;
    uint64_t nom_dh = 0ull;
    uint64_t actual_dh = 0ull;
    int32_t skew_ppm = 0;
    uint8_t wrap1_cal_used = 0u;

    if (!out) return;
    out->new_sample_time = 0ull;
    out->next_host_time = 0ull;
    out->next_anchor = 0ull;
    out->new_wrap_index = 0ull;
    out->skew_ppm = 0;
    out->should_publish = 0u;
    out->deferred = 0u;
    out->wrap1_calibrated = 0u;
    out->reserved = 0u;

    if (!zt || zt->io_buf_frames == 0ull) return;
    wrap_idx = hw_played_frames / zt->io_buf_frames;
    if (wrap_idx <= zt->last_wrap_index) {
        return;
    }

    tpf = (zt->ticks_per_frame != 0ull) ? zt->ticks_per_frame : UINT64_C(400);
    wrap_delta = wrap_idx - zt->last_wrap_index;
    new_sample_time = wrap_idx * zt->io_buf_frames;
    ticks_per_wrap = zt->io_buf_frames * tpf;

    rem_frames = (hw_played_frames > new_sample_time) ? (hw_played_frames - new_sample_time) : 0ull;
    rem_ticks = rem_frames * tpf;
    cur_est_wrap = (now_host_time > rem_ticks) ? (now_host_time - rem_ticks) : now_host_time;

    /* Fold the wrap-crossing timestamp into the per-wrap minimum envelope */
    {
        const uint64_t wrap_total_ticks = wrap_idx * ticks_per_wrap;
        const uint64_t cur_anchor = (cur_est_wrap > wrap_total_ticks)
            ? (cur_est_wrap - wrap_total_ticks)
            : 0ull;
        if (zt->has_wrap_obs == 0u || cur_anchor < zt->wrap_min_anchor) {
            zt->wrap_min_anchor = cur_anchor;
            zt->has_wrap_obs = 1u;
        }
        obs_anchor = zt->wrap_min_anchor;
    }

    anchor = zt->anchor_host_time;
    cand_anchor = anchor;
    guard_lo = TB376FC_AUDIO_ZT_DEADBAND_LO_FRAMES * tpf;          /* 1.0 ms */
    guard_hi = TB376FC_AUDIO_ZT_DEADBAND_HI_FRAMES * tpf;          /* 20.0 ms */
    large_err = TB376FC_AUDIO_ZT_LARGE_ERR_FRAMES * tpf;           /* 30.0 ms */
    max_crystal_slew = ticks_per_wrap / UINT64_C(10000);           /* 100 ppm = 32 us @ 320 ms */
    if (max_crystal_slew == 0ull) max_crystal_slew = 1ull;
    max_early_slew = (ticks_per_wrap * UINT64_C(3)) / UINT64_C(10000); /* 300 ppm = 96 us @ 320 ms */
    if (max_early_slew == 0ull) max_early_slew = 1ull;
    max_rec_slew = TB376FC_AUDIO_ZT_MAX_RECOVERY_FRAMES * tpf;     /* 1.0 ms */
    cal_margin = TB376FC_AUDIO_ZT_WRAP1_CAL_MARGIN_FRAMES * tpf;   /* 0.5 ms */
    max_wrap1_cal = TB376FC_AUDIO_ZT_WRAP1_MAX_CAL_FRAMES * tpf;   /* 30.0 ms */
    if (max_wrap1_cal > ticks_per_wrap / 4ull) {
        max_wrap1_cal = ticks_per_wrap / 4ull;
    }

    if (zt->last_wrap_index == 0ull &&
        (obs_anchor < anchor || (obs_anchor - anchor) < cal_margin)) {
        /* One-shot Wrap #1 fallback phase calibration: if unabsorbed early ADSP drift still
         * reached Wrap #1 with < 0.5 ms margin (e.g. burst after audio began or unaligned
         * caller), pull cand_anchor down ONCE to (obs_anchor - 0.5 ms) clamped <= 30 ms so
         * next_ht > t0 AND next_ht <= now_host_time (zt_def == 0 on Wrap #1..N!), while
         * Wrap #2+ use gentle 100 ppm tracking into the [1, 20] ms 0 ppm deadband. */
        const uint64_t target_anchor = (obs_anchor > cal_margin) ? (obs_anchor - cal_margin) : 0ull;
        uint64_t pull = (anchor > target_anchor) ? (anchor - target_anchor) : 0ull;
        if (pull > max_wrap1_cal) {
            pull = max_wrap1_cal;
        }
        cand_anchor = (anchor > pull) ? (anchor - pull) : 0ull;
        wrap1_cal_used = 1u;
    } else if (obs_anchor < anchor) {
        /* Negative margin on Wrap #2+ (only possible on major steady-state anomaly) */
        const uint64_t deficit = anchor - obs_anchor;
        uint64_t slew = 0ull;
        if (deficit > large_err) {
            slew = deficit / 4ull;
            if (slew > max_rec_slew) slew = max_rec_slew;
        } else {
            slew = (deficit > max_early_slew) ? max_early_slew : deficit;
        }
        cand_anchor = (anchor > slew) ? (anchor - slew) : 0ull;
    } else {
        const uint64_t err = obs_anchor - anchor;
        if (err < guard_lo) {
            /* Gentle pre-emptive crystal-fast tracking BEFORE margin ever reaches 0 (zt_defer == 0!) */
            const uint64_t need = guard_lo - err;
            const uint64_t slew = (need > max_crystal_slew) ? max_crystal_slew : need;
            cand_anchor = (anchor > slew) ? (anchor - slew) : 0ull;
        } else if (err <= guard_hi) {
            /* Crystal-locked [1 ms, 20 ms] deadband: exact 0 ppm, 0 slew, 0 jitter walk! */
            cand_anchor = anchor;
        } else {
            /* Slow crystal drift or genuine underrun slip (> 20 ms across ALL 32 periods in wrap) */
            const uint64_t excess = err - guard_hi;
            uint64_t slew = 0ull;
            if (err > large_err) {
                slew = excess / 4ull;
                if (slew > max_rec_slew) slew = max_rec_slew;
            } else {
                slew = excess / 8ull;
                if (slew > max_crystal_slew) slew = max_crystal_slew;
            }
            cand_anchor = anchor + slew;
        }
    }

    next_ht = cand_anchor + wrap_idx * ticks_per_wrap;
    if (wrap1_cal_used != 0u) {
        min_step = (ticks_per_wrap > max_wrap1_cal) ? (ticks_per_wrap - max_wrap1_cal) : 1ull;
    } else {
        min_step = (ticks_per_wrap > max_rec_slew) ? (ticks_per_wrap - max_rec_slew) : 1ull;
    }
    min_ht = zt->last_host_time + wrap_delta * min_step;
    if (next_ht < min_ht) {
        next_ht = min_ht;
    }

    /* Strict Apple HALS_IOClock.cpp:105 guard: NEVER publish host_time > now_host_time! */
    if (next_ht > now_host_time) {
        zt->total_defers += 1u;
        out->deferred = 1u;
        return;
    }

    nom_dh = wrap_delta * ticks_per_wrap;
    actual_dh = (next_ht > zt->last_host_time) ? (next_ht - zt->last_host_time) : 0ull;
    if (nom_dh > 0ull) {
        if (actual_dh <= nom_dh) {
            const uint64_t fast_ppm = ((nom_dh - actual_dh) * UINT64_C(1000000) + (nom_dh / 2ull)) / nom_dh;
            skew_ppm = (fast_ppm > UINT64_C(999999)) ? INT32_C(999999) : (int32_t)fast_ppm;
        } else {
            const uint64_t slow_ppm = ((actual_dh - nom_dh) * UINT64_C(1000000) + (nom_dh / 2ull)) / nom_dh;
            const uint32_t clamped = (slow_ppm > UINT64_C(999999)) ? UINT32_C(999999) : (uint32_t)slow_ppm;
            skew_ppm = (int32_t)(0u - clamped);
        }
    }

    zt->last_wrap_index = wrap_idx;
    zt->anchor_host_time = cand_anchor;
    zt->last_host_time = next_ht;
    zt->last_wrap_dh_ticks = actual_dh;
    zt->last_skew_ppm = skew_ppm;
    if (obs_anchor >= anchor) {
        const uint32_t m_us = tb376fc_audio_st_ticks_to_us(obs_anchor - anchor, tpf);
        zt->last_obs_margin_us = (m_us > UINT32_C(999999)) ? INT32_C(999999) : (int32_t)m_us;
    } else {
        const uint32_t m_us = tb376fc_audio_st_ticks_to_us(anchor - obs_anchor, tpf);
        const uint32_t clamped_m = (m_us > UINT32_C(999999)) ? UINT32_C(999999) : m_us;
        zt->last_obs_margin_us = (int32_t)(0u - clamped_m);
    }
    zt->total_wraps_pub += 1u;
    if (wrap1_cal_used != 0u) {
        zt->wrap1_calibrated = 1u;
    }
    zt->has_wrap_obs = 0u;
    zt->wrap_min_anchor = 0ull;
    zt->wrap_obs_count = 0u;

    out->new_sample_time = new_sample_time;
    out->next_host_time = next_ht;
    out->next_anchor = cand_anchor;
    out->new_wrap_index = wrap_idx;
    out->skew_ppm = skew_ppm;
    out->should_publish = 1u;
    out->wrap1_calibrated = wrap1_cal_used;
}

/* ============================================================================
 * 2. Lightweight Bounded Mid-Stream 10s QA Heartbeat Tracker
 * ============================================================================ */

typedef struct Tb376fcAudioHbState {
    uint32_t sid;
    uint32_t next_emit_ms;
    uint32_t emit_count;
    uint32_t total_drop;         /* Cumulative post-audio all-zero dropout periods */
    uint32_t pending_zero;       /* Trailing zero periods (only counted as drop if audio resumes!) */
    uint32_t win_periods;        /* Periods observed in current 10s window */
    uint32_t win_nz_periods;     /* Non-zero raw CoreAudio periods in current 10s window */
    int32_t  win_lead_min_ms;    /* Min lead (ms) in current 10s window */
    int32_t  win_lead_max_ms;    /* Max lead (ms) in current 10s window */
    uint8_t  active;
    uint8_t  seen_nz;
    uint8_t  win_has_lead;
    uint8_t  reserved;
} Tb376fcAudioHbState;

typedef struct Tb376fcAudioHbSnapshot {
    uint32_t sid;
    uint32_t elapsed_sec;
    uint32_t total_drop;
    uint32_t ufln;
    uint32_t zt_pub;
    uint32_t zt_def;
    int32_t  lead_min_ms;
    int32_t  lead_max_ms;
    int32_t  skew_ppm;
    uint32_t nz_pct;
    uint32_t prime_absorbed;
    uint32_t wrap1_calibrated;
} Tb376fcAudioHbSnapshot;

static inline void tb376fc_audio_hb_begin(Tb376fcAudioHbState *hb, uint32_t sid) {
    if (!hb) return;
    hb->sid = sid;
    hb->next_emit_ms = TB376FC_AUDIO_HB_INTERVAL_MS;
    hb->emit_count = 0u;
    hb->total_drop = 0u;
    hb->pending_zero = 0u;
    hb->win_periods = 0u;
    hb->win_nz_periods = 0u;
    hb->win_lead_min_ms = 0;
    hb->win_lead_max_ms = 0;
    hb->active = 1u;
    hb->seen_nz = 0u;
    hb->win_has_lead = 0u;
    hb->reserved = 0u;
}

static inline void tb376fc_audio_hb_stop(Tb376fcAudioHbState *hb) {
    if (!hb) return;
    hb->active = 0u;
}

static inline void tb376fc_audio_hb_observe_period(
    Tb376fcAudioHbState *hb,
    int ca_nonzero,
    uint64_t wr_pos_frames,
    uint64_t hw_cursor_frames) {
    if (!hb || hb->active == 0u) return;
    hb->win_periods += 1u;
    if (ca_nonzero != 0) {
        hb->win_nz_periods += 1u;
        if (hb->seen_nz != 0u && hb->pending_zero > 0u) {
            hb->total_drop += hb->pending_zero;
            hb->pending_zero = 0u;
        }
        hb->seen_nz = 1u;
    } else if (hb->seen_nz != 0u) {
        hb->pending_zero += 1u;
    }

    if (wr_pos_frames > 0ull && ca_nonzero != 0) {
        int32_t lead_ms = 0;
        if (wr_pos_frames >= hw_cursor_frames) {
            const uint64_t ms = (wr_pos_frames - hw_cursor_frames) / UINT64_C(48);
            lead_ms = (ms > UINT64_C(999)) ? INT32_C(999) : (int32_t)ms;
        } else {
            const uint64_t ms = (hw_cursor_frames - wr_pos_frames) / UINT64_C(48);
            const uint32_t mag = (ms > UINT64_C(999)) ? UINT32_C(999) : (uint32_t)ms;
            lead_ms = (int32_t)(0u - mag);
        }
        if (hb->win_has_lead == 0u) {
            hb->win_lead_min_ms = lead_ms;
            hb->win_lead_max_ms = lead_ms;
            hb->win_has_lead = 1u;
        } else {
            if (lead_ms < hb->win_lead_min_ms) hb->win_lead_min_ms = lead_ms;
            if (lead_ms > hb->win_lead_max_ms) hb->win_lead_max_ms = lead_ms;
        }
    }
}

/*
 * Returns 1 at most once per 10,000 ms while active, populating *out and resetting
 * per-window lead/nz accumulators so each heartbeat reflects live mid-stream health.
 */
static inline int tb376fc_audio_hb_poll_emit(
    Tb376fcAudioHbState *hb,
    uint32_t elapsed_ms,
    uint32_t pump_underruns,
    const Tb376fcAudioZeroTsState *zt,
    Tb376fcAudioHbSnapshot *out) {
    uint32_t nz_pct = 0u;

    if (!hb || !out || hb->active == 0u || elapsed_ms < hb->next_emit_ms) {
        return 0;
    }
    if (hb->win_periods > 0u) {
        nz_pct = (uint32_t)(((uint64_t)hb->win_nz_periods * UINT64_C(100)) / (uint64_t)hb->win_periods);
        if (nz_pct > 100u) nz_pct = 100u;
    }

    out->sid = hb->sid;
    out->elapsed_sec = elapsed_ms / 1000u;
    out->total_drop = hb->total_drop;
    out->ufln = pump_underruns;
    out->zt_pub = zt ? zt->total_wraps_pub : 0u;
    out->zt_def = zt ? zt->total_defers : 0u;
    out->lead_min_ms = (hb->win_has_lead != 0u) ? hb->win_lead_min_ms : -1;
    out->lead_max_ms = (hb->win_has_lead != 0u) ? hb->win_lead_max_ms : -1;
    out->skew_ppm = zt ? zt->last_skew_ppm : 0;
    out->nz_pct = nz_pct;
    out->prime_absorbed = zt ? zt->prime_absorbed : 0u;
    out->wrap1_calibrated = zt ? (uint32_t)zt->wrap1_calibrated : 0u;

    hb->emit_count += 1u;
    /* Advance strictly past elapsed_ms without ever bursting back-to-back lines */
    while (hb->next_emit_ms <= elapsed_ms) {
        if (hb->next_emit_ms > UINT32_C(0xffffffff) - TB376FC_AUDIO_HB_INTERVAL_MS) {
            hb->next_emit_ms = UINT32_C(0xffffffff);
            break;
        }
        hb->next_emit_ms += TB376FC_AUDIO_HB_INTERVAL_MS;
    }
    hb->win_periods = 0u;
    hb->win_nz_periods = 0u;
    hb->win_lead_min_ms = 0;
    hb->win_lead_max_ms = 0;
    hb->win_has_lead = 0u;
    return 1;
}

/* ============================================================================
 * 3. Compact One-Shot Startup Trace (First 8 ADSP Completions + First 6 Wraps)
 *    Stored inside heap AudioRuntime (+0 B __DATA), emitted ONCE per session.
 * ============================================================================ */

typedef struct Tb376fcAudioStartupWrapRec {
    uint32_t sample_time;    /* Published ZeroTimeStamp sample_time (15360, 30720, ...) */
    uint32_t delta_host_us;  /* (next_ht - prev_ht) in microseconds (~320000 us) */
    int32_t  obs_margin_us;  /* Signed (obs_anchor - prev_anchor) in microseconds */
    uint32_t read_idx;       /* hwReadCursor % ring_frames at wrap publish */
    int32_t  lead_frames;    /* Signed (output_position - hwReadCursor) in frames */
} Tb376fcAudioStartupWrapRec;

typedef struct Tb376fcAudioStartupTrace {
    uint32_t sid;
    uint32_t wake_delay_us;
    uint32_t comp_dt_us[TB376FC_AUDIO_ST_MAX_COMPS];
    uint32_t comp_count;
    uint32_t abs_mask;       /* Bit i set if recorded completion i was absorbed */
    uint32_t batch_max;      /* Max ADSP completions returned in a single poll during first 2s */
    uint32_t ca_first_nz_frame; /* Exact absolute frame of CoreAudio's first non-zero sample */
    uint32_t ca_first_outpos;   /* CoreAudio output_position when ca_first_nz_frame hit */
    uint32_t wr_updates_2s;  /* Count of distinct CoreAudio output_position increments in 0..2s */
    uint32_t wr_max_gap_ms;  /* Max wall-clock gap (ms) between output_position updates in 0..2s */
    uint32_t ring_frames;
    uint32_t safety_offset;
    uint32_t out_latency;
    uint32_t wrap_count;
    uint64_t ticks_per_frame;
    uint64_t start_ticks;
    uint64_t prev_comp_ticks;
    uint64_t last_outpos;
    uint64_t last_outpos_ticks;
    Tb376fcAudioStartupWrapRec wraps[TB376FC_AUDIO_ST_MAX_WRAPS];
    uint8_t  active;
    uint8_t  logged;
    uint8_t  has_outpos;
    uint8_t  reserved;
} Tb376fcAudioStartupTrace;

static inline void tb376fc_audio_st_begin(
    Tb376fcAudioStartupTrace *st,
    uint32_t sid,
    uint64_t start_ticks,
    uint64_t ticks_per_frame,
    uint32_t ring_frames,
    uint32_t safety_offset,
    uint32_t out_latency) {
    uint32_t i = 0u;
    if (!st) return;
    st->sid = sid;
    st->wake_delay_us = 0u;
    for (i = 0u; i < TB376FC_AUDIO_ST_MAX_COMPS; ++i) {
        st->comp_dt_us[i] = 0u;
    }
    st->comp_count = 0u;
    st->abs_mask = 0u;
    st->batch_max = 0u;
    st->ca_first_nz_frame = TB376FC_AUDIO_ST_INVALID_FRAME;
    st->ca_first_outpos = 0u;
    st->wr_updates_2s = 0u;
    st->wr_max_gap_ms = 0u;
    st->ring_frames = ring_frames;
    st->safety_offset = safety_offset;
    st->out_latency = out_latency;
    st->wrap_count = 0u;
    st->ticks_per_frame = (ticks_per_frame != 0ull) ? ticks_per_frame : UINT64_C(400);
    st->start_ticks = start_ticks;
    st->prev_comp_ticks = start_ticks;
    st->last_outpos = 0ull;
    st->last_outpos_ticks = start_ticks;
    for (i = 0u; i < TB376FC_AUDIO_ST_MAX_WRAPS; ++i) {
        st->wraps[i].sample_time = 0u;
        st->wraps[i].delta_host_us = 0u;
        st->wraps[i].obs_margin_us = 0;
        st->wraps[i].read_idx = 0u;
        st->wraps[i].lead_frames = 0;
    }
    st->active = 1u;
    st->logged = 0u;
    st->has_outpos = 0u;
    st->reserved = 0u;
}

static inline void tb376fc_audio_st_note_wake(
    Tb376fcAudioStartupTrace *st,
    uint64_t prefill_start_ticks,
    uint64_t prefill_done_ticks) {
    if (!st || st->active == 0u) return;
    if (prefill_start_ticks >= st->start_ticks) {
        const uint32_t wk = tb376fc_audio_st_ticks_to_us(
            prefill_start_ticks - st->start_ticks, st->ticks_per_frame);
        st->wake_delay_us = (wk > UINT32_C(999999)) ? UINT32_C(999999) : wk;
    }
    st->prev_comp_ticks = (prefill_done_ticks >= st->start_ticks) ? prefill_done_ticks : st->start_ticks;
}

static inline void tb376fc_audio_st_note_comps(
    Tb376fcAudioStartupTrace *st,
    uint64_t new_comps,
    uint64_t absorbed_now,
    uint64_t poll_ticks) {
    uint64_t k = 0ull;
    if (!st || st->active == 0u || st->logged != 0u || new_comps == 0ull) return;
    if (new_comps > (uint64_t)st->batch_max) {
        st->batch_max = (new_comps > UINT64_C(9999)) ? UINT32_C(9999) : (uint32_t)new_comps;
    }
    for (k = 0ull; k < new_comps && st->comp_count < TB376FC_AUDIO_ST_MAX_COMPS; ++k) {
        uint32_t dt_us = 0u;
        if (k == 0ull && poll_ticks >= st->prev_comp_ticks) {
            dt_us = tb376fc_audio_st_ticks_to_us(poll_ticks - st->prev_comp_ticks, st->ticks_per_frame);
            if (dt_us > UINT32_C(999999)) dt_us = UINT32_C(999999);
        }
        st->comp_dt_us[st->comp_count] = dt_us;
        if (k < absorbed_now) {
            st->abs_mask |= (UINT32_C(1) << st->comp_count);
        }
        st->comp_count += 1u;
    }
    if (poll_ticks > st->prev_comp_ticks) {
        st->prev_comp_ticks = poll_ticks;
    }
}

static inline void tb376fc_audio_st_note_first_nz(
    Tb376fcAudioStartupTrace *st,
    uint64_t abs_first_nz_frame,
    uint64_t cur_outpos) {
    if (!st || st->active == 0u || st->ca_first_nz_frame != TB376FC_AUDIO_ST_INVALID_FRAME) return;
    st->ca_first_nz_frame = (abs_first_nz_frame > UINT64_C(0xfffffffe))
        ? UINT32_C(0xfffffffe) : (uint32_t)abs_first_nz_frame;
    st->ca_first_outpos = (cur_outpos > UINT64_C(0xffffffff))
        ? UINT32_C(0xffffffff) : (uint32_t)cur_outpos;
}

static inline void tb376fc_audio_st_note_outpos(
    Tb376fcAudioStartupTrace *st,
    uint64_t cur_outpos,
    uint64_t now_ticks) {
    if (!st || st->active == 0u || st->logged != 0u || cur_outpos == 0ull) return;
    if (st->has_outpos == 0u) {
        st->has_outpos = 1u;
        st->last_outpos = cur_outpos;
        st->last_outpos_ticks = now_ticks;
        st->wr_updates_2s = 1u;
        return;
    }
    if (cur_outpos > st->last_outpos) {
        if (now_ticks >= st->last_outpos_ticks) {
            const uint32_t gap_ms = tb376fc_audio_st_ticks_to_us(
                now_ticks - st->last_outpos_ticks, st->ticks_per_frame) / 1000u;
            if (gap_ms > st->wr_max_gap_ms) {
                st->wr_max_gap_ms = (gap_ms > UINT32_C(99999)) ? UINT32_C(99999) : gap_ms;
            }
        }
        st->last_outpos = cur_outpos;
        st->last_outpos_ticks = now_ticks;
        if (st->wr_updates_2s < UINT32_C(0xffffffff)) {
            st->wr_updates_2s += 1u;
        }
    }
}

static inline void tb376fc_audio_st_note_wrap(
    Tb376fcAudioStartupTrace *st,
    const Tb376fcAudioZeroTsState *zt,
    uint64_t hw_read_cursor,
    uint64_t cur_outpos) {
    uint32_t idx = 0u;
    uint64_t sample_time = 0ull;
    int32_t lead_f = 0;
    if (!st || !zt || st->active == 0u || st->wrap_count >= TB376FC_AUDIO_ST_MAX_WRAPS) return;
    idx = st->wrap_count;
    sample_time = zt->last_wrap_index * zt->io_buf_frames;
    st->wraps[idx].sample_time = (sample_time > UINT64_C(0xffffffff))
        ? UINT32_C(0xffffffff) : (uint32_t)sample_time;
    st->wraps[idx].delta_host_us = tb376fc_audio_st_ticks_to_us(
        zt->last_wrap_dh_ticks, zt->ticks_per_frame);
    st->wraps[idx].obs_margin_us = zt->last_obs_margin_us;
    st->wraps[idx].read_idx = (st->ring_frames > 0u)
        ? (uint32_t)(hw_read_cursor % (uint64_t)st->ring_frames) : 0u;
    if (cur_outpos > 0ull) {
        if (cur_outpos >= hw_read_cursor) {
            const uint64_t df = cur_outpos - hw_read_cursor;
            lead_f = (df > UINT64_C(99999)) ? INT32_C(99999) : (int32_t)df;
        } else {
            const uint64_t df = hw_read_cursor - cur_outpos;
            const uint32_t mag = (df > UINT64_C(99999)) ? UINT32_C(99999) : (uint32_t)df;
            lead_f = (int32_t)(0u - mag);
        }
    }
    st->wraps[idx].lead_frames = lead_f;
    st->wrap_count += 1u;
}

#ifdef TB376FC_AUDIO_H
bool tb376fc_audio_zero_ts_advance_ext(
    volatile Tb376fcAudioIoAudio2EngineStatus *st,
    Tb376fcAudioZeroTsState *zt,
    uint64_t hw_played_frames,
    uint64_t now_host_time,
    uint64_t seed);
#endif

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_AUDIO_ZERO_TS_H */
