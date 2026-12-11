// SPDX-License-Identifier: BSD-2-Clause-Patent
// Strictly Read-Only Audio First-2s Waveform, Per-Channel & Unmute-Latency QA Probe.
// Freestanding integer-only (0 FP/SIMD, 0 dc zva, 0 libc builtins).
#ifndef TB376FC_AUDIO_QA_PROBE_H
#define TB376FC_AUDIO_QA_PROBE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

static constexpr uint32_t kTb376fcAudioQaMaxPeriods = 200u;        // 200 x 10 ms = 2000 ms
static constexpr uint32_t kTb376fcAudioQaBuckets = 40u;            // 40 x 50 ms = 2000 ms
static constexpr uint32_t kTb376fcAudioQaPeriodsPerBucket = 5u;    // 5 x 10 ms = 50 ms
static constexpr uint32_t kTb376fcAudioQaPartialZeroRun = 16u;     // >= 16 consecutive zero frames (~0.33 ms @ 48 kHz)
static constexpr uint32_t kTb376fcAudioQaDxPeriods = 48u;          // 48 x 10 ms = 480 ms per-period fault map from p0
static constexpr uint32_t kTb376fcAudioQaChannels = 4u;            // 4 TDM slots: ch0..ch3

struct Tb376fcAudioQaState {
    uint32_t sid;
    uint64_t start_ticks;
    uint32_t t_pre_ms;
    uint32_t t_aw_on_ms;
    int32_t t_first_ca_nz_ms;
    int32_t t_first_dma_nz_ms;
    uint16_t aw_r04;
    uint16_t aw_r05;
    uint32_t periods_2s;
    uint32_t total_periods;
    uint32_t nz_periods_2s;
    uint32_t dropout_2s;
    uint32_t partial_zero_2s;
    uint32_t underruns_2s;
    uint32_t ca_zeros_2s;
    uint32_t max_abs;            // 16-bit full scale 0..32768 (= abs(q31) >> 16, min 1 if q31 != 0)
    uint64_t nz_mean_abs_sum;    // sum of integer period mean-abs16 across nz_periods_2s
    uint32_t last_pump_underruns;
    uint32_t pending_zero_count;
    uint64_t pending_zero_bucket_mask;
    uint64_t dropout_bucket_mask;
    uint64_t underrun_bucket_mask;
    uint16_t bucket_peak[kTb376fcAudioQaBuckets];
    int32_t min_lead_ms;         // min CoreAudio (output_position - hwReadCursor) / 48 during active PCM
    int32_t max_lead_ms;         // max CoreAudio (output_position - hwReadCursor) / 48 during active PCM
    uint32_t zt_wraps;           // ZeroTimeStamp wraps published in first 2s
    uint32_t zt_defer;           // ZeroTimeStamp future-host-time deferrals in first 2s
    int32_t dx_first_nz_pidx;    // first raw non-zero period index (p0)
    int32_t dx_first_fault_pidx; // first post-p0 zero or partial-zero period index (fd)
    uint32_t dx_last_nz_pidx;    // last raw non-zero period index (ln)
    int32_t dx_lead_p0;          // lead (ms) at p0
    int32_t dx_lead_fault;       // lead (ms) right at fd (even if ca_nonzero==false!)
    int32_t dx_lead_resume;      // lead (ms) at first non-zero period after fd
    uint32_t dx_raw_peak_after_fault; // peak raw S24 magnitude on periods strictly after fd
    uint32_t dx_map_len;
    char dx_map[kTb376fcAudioQaDxPeriods + 1u];
    uint32_t ch_nz[kTb376fcAudioQaChannels]; // Per-slot non-zero raw CoreAudio sample counts (ch0..ch3) in first 2s
    uint32_t tdm_nz[kTb376fcAudioQaChannels]; // Per-slot post-matrix TDM output sample counts (slot0..slot3) in first 2s
    uint8_t mat_code;            // Active 4-speaker matrix code (0=bypass, 12..15=stereo+ori, 22..25=quad+ori)
    bool active;
    bool aw_on_done;
    bool seen_nz_dma;
    bool seen_nz_cont;           // continuity stream (raw PCM if supplied, else tdm32) saw non-zero
    bool pending_tail_pz;
    bool has_lead;
    bool dx_has_l0;
    bool dx_has_ld;
    bool dx_has_lr;
    bool logged_2s;
};

static inline void tb376fcAudioQaBegin(
    Tb376fcAudioQaState *qa,
    uint32_t sid,
    uint64_t start_ticks,
    uint32_t init_pump_underruns) {
    if (!qa) return;
    qa->sid = sid;
    qa->start_ticks = start_ticks;
    qa->t_pre_ms = 0u;
    qa->t_aw_on_ms = 0u;
    qa->t_first_ca_nz_ms = -1;
    qa->t_first_dma_nz_ms = -1;
    qa->aw_r04 = 0u;
    qa->aw_r05 = 0u;
    qa->periods_2s = 0u;
    qa->total_periods = 0u;
    qa->nz_periods_2s = 0u;
    qa->dropout_2s = 0u;
    qa->partial_zero_2s = 0u;
    qa->underruns_2s = 0u;
    qa->ca_zeros_2s = 0u;
    qa->max_abs = 0u;
    qa->nz_mean_abs_sum = 0ull;
    qa->last_pump_underruns = init_pump_underruns;
    qa->pending_zero_count = 0u;
    qa->pending_zero_bucket_mask = 0ull;
    qa->dropout_bucket_mask = 0ull;
    qa->underrun_bucket_mask = 0ull;
    for (uint32_t i = 0u; i < kTb376fcAudioQaBuckets; ++i) {
        qa->bucket_peak[i] = 0u;
    }
    qa->min_lead_ms = 0;
    qa->max_lead_ms = 0;
    qa->zt_wraps = 0u;
    qa->zt_defer = 0u;
    qa->dx_first_nz_pidx = -1;
    qa->dx_first_fault_pidx = -1;
    qa->dx_last_nz_pidx = 0u;
    qa->dx_lead_p0 = -1;
    qa->dx_lead_fault = -1;
    qa->dx_lead_resume = -1;
    qa->dx_raw_peak_after_fault = 0u;
    qa->dx_map_len = 0u;
    for (uint32_t i = 0u; i <= kTb376fcAudioQaDxPeriods; ++i) {
        qa->dx_map[i] = '\0';
    }
    for (uint32_t c = 0u; c < kTb376fcAudioQaChannels; ++c) {
        qa->ch_nz[c] = 0u;
        qa->tdm_nz[c] = 0u;
    }
    qa->mat_code = 0u;
    qa->active = true;
    qa->aw_on_done = false;
    qa->seen_nz_dma = false;
    qa->seen_nz_cont = false;
    qa->pending_tail_pz = false;
    qa->has_lead = false;
    qa->dx_has_l0 = false;
    qa->dx_has_ld = false;
    qa->dx_has_lr = false;
    qa->logged_2s = false;
}

static inline void tb376fcAudioQaNotePrefillDone(Tb376fcAudioQaState *qa, uint32_t now_ms) {
    if (!qa || !qa->active) return;
    qa->t_pre_ms = now_ms;
}

static inline void tb376fcAudioQaNoteAwOn(
    Tb376fcAudioQaState *qa,
    uint32_t now_ms,
    uint16_t r04,
    uint16_t r05) {
    if (!qa || !qa->active) return;
    qa->t_aw_on_ms = now_ms;
    qa->aw_r04 = r04;
    qa->aw_r05 = r05;
    qa->aw_on_done = true;
}

static inline void tb376fcAudioQaObserveUnderruns(
    Tb376fcAudioQaState *qa,
    uint32_t cur_pump_underruns) {
    if (!qa || !qa->active) return;
    if (cur_pump_underruns <= qa->last_pump_underruns) return;
    const uint32_t delta = cur_pump_underruns - qa->last_pump_underruns;
    qa->last_pump_underruns = cur_pump_underruns;
    if (qa->total_periods <= kTb376fcAudioQaMaxPeriods && !qa->logged_2s) {
        qa->underruns_2s += delta;
        uint32_t b = (qa->periods_2s > 0u)
            ? ((qa->periods_2s - 1u) / kTb376fcAudioQaPeriodsPerBucket)
            : 0u;
        if (b >= kTb376fcAudioQaBuckets) b = kTb376fcAudioQaBuckets - 1u;
        qa->underrun_bucket_mask |= (1ull << b);
    }
}

static inline void tb376fcAudioQaNoteWriteLead(
    Tb376fcAudioQaState *qa,
    uint64_t wr_pos_frames,
    uint64_t hw_cursor_frames,
    bool ca_nonzero) {
    if (!qa || !qa->active || wr_pos_frames == 0ull) return;
    if (qa->periods_2s > kTb376fcAudioQaMaxPeriods || qa->logged_2s) return;
    int32_t leadMs = 0;
    if (wr_pos_frames >= hw_cursor_frames) {
        const uint64_t ms = (wr_pos_frames - hw_cursor_frames) / 48ull;
        leadMs = (ms > 999ull) ? 999 : static_cast<int32_t>(ms);
    } else {
        const uint64_t ms = (hw_cursor_frames - wr_pos_frames) / 48ull;
        const uint32_t mag = (ms > 999ull) ? 999u : static_cast<uint32_t>(ms);
        leadMs = static_cast<int32_t>(0u - mag);
    }
    if (ca_nonzero) {
        if (!qa->has_lead) {
            qa->min_lead_ms = leadMs;
            qa->max_lead_ms = leadMs;
            qa->has_lead = true;
        } else {
            if (leadMs < qa->min_lead_ms) qa->min_lead_ms = leadMs;
            if (leadMs > qa->max_lead_ms) qa->max_lead_ms = leadMs;
        }
        if (qa->dx_first_nz_pidx >= 0 && !qa->dx_has_l0) {
            qa->dx_lead_p0 = leadMs;
            qa->dx_has_l0 = true;
        }
    }
    if (qa->dx_first_fault_pidx >= 0) {
        if (!qa->dx_has_ld) {
            qa->dx_lead_fault = leadMs;
            qa->dx_has_ld = true;
        } else if (ca_nonzero && !qa->dx_has_lr &&
                   qa->periods_2s > static_cast<uint32_t>(qa->dx_first_fault_pidx) + 1u) {
            qa->dx_lead_resume = leadMs;
            qa->dx_has_lr = true;
        }
    }
}

static inline void tb376fcAudioQaNoteZeroTs(
    Tb376fcAudioQaState *qa,
    bool published) {
    if (!qa || !qa->active) return;
    if (qa->total_periods > kTb376fcAudioQaMaxPeriods || qa->logged_2s) return;
    if (published) {
        qa->zt_wraps += 1u;
    } else {
        qa->zt_defer += 1u;
    }
}

static inline void tb376fcAudioQaNoteMatrix(Tb376fcAudioQaState *qa, uint8_t mat_code) {
    if (!qa || !qa->active) return;
    qa->mat_code = mat_code;
}

static inline void tb376fcAudioQaObservePeriodEx(
    Tb376fcAudioQaState *qa,
    const int32_t *tdm32,
    const int32_t *raw_s32,
    uint32_t period_frames,
    uint32_t channels,
    bool ca_nonzero,
    uint32_t now_ms) {
    if (!qa || !qa->active) return;

    if (ca_nonzero && qa->t_first_ca_nz_ms < 0) {
        qa->t_first_ca_nz_ms = static_cast<int32_t>(now_ms);
    }

    const bool in2sWindow = (qa->periods_2s < kTb376fcAudioQaMaxPeriods);
    const uint32_t totalSamples = period_frames * channels;
    uint32_t periodMax16 = 0u;
    uint64_t periodSum16 = 0ull;
    if (tdm32 && period_frames > 0u && channels > 0u) {
        for (uint32_t i = 0u; i < totalSamples; ++i) {
            const int32_t s = tdm32[i];
            if (s == 0) continue;
            if (in2sWindow) {
                const uint32_t c = (channels == kTb376fcAudioQaChannels) ? (i & 3u) : (i % channels);
                if (c < kTb376fcAudioQaChannels) {
                    qa->tdm_nz[c] += 1u;
                }
            }
            const uint32_t mag32 = (s < 0)
                ? (0u - static_cast<uint32_t>(s))
                : static_cast<uint32_t>(s);
            uint32_t mag16 = mag32 >> 16u;
            if (mag16 == 0u) mag16 = 1u; // preserve non-zero detection for sub-16-bit S24 signals
            if (mag16 > periodMax16) periodMax16 = mag16;
            periodSum16 += static_cast<uint64_t>(mag16);
        }
    }

    /* Continuity (drop & pz) is measured on raw pre-volume CoreAudio ring PCM when supplied,
     * eliminating false-positive zero runs from low-volume Q15 truncation (e.g. lock.caf @ vol=23). */
    const int32_t *contBuf = raw_s32 ? raw_s32 : tdm32;
    uint32_t zeroRun = 0u;
    uint32_t nzFramesInPeriod = 0u;
    uint32_t rawMaxS24 = 0u;
    bool seenNzInPeriod = false;
    bool hasLeadOrMidZeroGap = false;
    if (contBuf && period_frames > 0u && channels > 0u) {
        for (uint32_t f = 0u; f < period_frames; ++f) {
            const uint32_t base = f * channels;
            bool frameNz = false;
            for (uint32_t c = 0u; c < channels; ++c) {
                const int32_t s = contBuf[base + c];
                if (s == 0) continue;
                frameNz = true;
                if (in2sWindow && c < kTb376fcAudioQaChannels) {
                    qa->ch_nz[c] += 1u;
                }
                const uint32_t mag32 = (s < 0)
                    ? (0u - static_cast<uint32_t>(s))
                    : static_cast<uint32_t>(s);
                uint32_t mag24 = mag32 >> 8u;
                if (mag24 == 0u) mag24 = 1u;
                if (mag24 > rawMaxS24) rawMaxS24 = mag24;
            }
            if (frameNz) {
                nzFramesInPeriod += 1u;
                if (zeroRun >= kTb376fcAudioQaPartialZeroRun) {
                    /* Interior zero gap (audio -> >=16 zeros -> audio), OR leading zero gap
                     * after audio was already active in an earlier period (qa->seen_nz_cont). */
                    if (seenNzInPeriod || qa->seen_nz_cont) {
                        hasLeadOrMidZeroGap = true;
                    }
                }
                zeroRun = 0u;
                seenNzInPeriod = true;
            } else {
                zeroRun += 1u;
            }
        }
    }
    const bool hasTailZeroGap = seenNzInPeriod && (zeroRun >= kTb376fcAudioQaPartialZeroRun);

    if (periodMax16 > 0u && qa->aw_on_done && qa->t_first_dma_nz_ms < 0) {
        qa->t_first_dma_nz_ms = static_cast<int32_t>(now_ms);
    }

    qa->total_periods += 1u;

    if (qa->periods_2s >= kTb376fcAudioQaMaxPeriods) {
        return;
    }

    const uint32_t pIdx = qa->periods_2s;
    const uint32_t bucket = pIdx / kTb376fcAudioQaPeriodsPerBucket;
    qa->periods_2s = pIdx + 1u;

    if (!ca_nonzero) {
        qa->ca_zeros_2s += 1u;
    }

    if (qa->dx_first_nz_pidx < 0 && seenNzInPeriod) {
        qa->dx_first_nz_pidx = static_cast<int32_t>(pIdx);
    }
    if (qa->dx_first_nz_pidx >= 0) {
        const uint32_t rel = pIdx - static_cast<uint32_t>(qa->dx_first_nz_pidx);
        if (rel < kTb376fcAudioQaDxPeriods) {
            char mch = '0';
            if (seenNzInPeriod) {
                if (hasLeadOrMidZeroGap || hasTailZeroGap) mch = 'P';
                else if (nzFramesInPeriod == period_frames) mch = 'F';
                else mch = 'e';
            }
            qa->dx_map[rel] = mch;
            qa->dx_map_len = rel + 1u;
            qa->dx_map[qa->dx_map_len] = '\0';
        }
        if (seenNzInPeriod) {
            qa->dx_last_nz_pidx = pIdx;
            if (qa->dx_first_fault_pidx >= 0 &&
                pIdx > static_cast<uint32_t>(qa->dx_first_fault_pidx) &&
                rawMaxS24 > qa->dx_raw_peak_after_fault) {
                qa->dx_raw_peak_after_fault = rawMaxS24;
            }
            if (qa->dx_first_fault_pidx < 0 && hasLeadOrMidZeroGap) {
                qa->dx_first_fault_pidx = static_cast<int32_t>(pIdx);
            }
        } else if (qa->seen_nz_cont && qa->dx_first_fault_pidx < 0) {
            qa->dx_first_fault_pidx = static_cast<int32_t>(pIdx);
        }
    }

    if (seenNzInPeriod) {
        if (qa->seen_nz_cont && qa->pending_zero_count > 0u) {
            qa->dropout_2s += qa->pending_zero_count;
            qa->dropout_bucket_mask |= qa->pending_zero_bucket_mask;
            qa->pending_zero_count = 0u;
            qa->pending_zero_bucket_mask = 0ull;
        }
        if (qa->pending_tail_pz) {
            qa->partial_zero_2s += 1u;
            qa->pending_tail_pz = false;
        }
        if (hasLeadOrMidZeroGap) {
            qa->partial_zero_2s += 1u;
        } else if (hasTailZeroGap) {
            qa->pending_tail_pz = true;
        }
        qa->seen_nz_cont = true;
    } else if (qa->seen_nz_cont) {
        qa->pending_zero_count += 1u;
        qa->pending_zero_bucket_mask |= (1ull << bucket);
    }

    if (periodMax16 > 0u) {
        qa->seen_nz_dma = true;
        qa->nz_periods_2s += 1u;
        if (periodMax16 > qa->max_abs) {
            qa->max_abs = periodMax16;
        }
        const uint32_t mean16 = (totalSamples > 0u)
            ? static_cast<uint32_t>(periodSum16 / static_cast<uint64_t>(totalSamples))
            : 0u;
        qa->nz_mean_abs_sum += static_cast<uint64_t>(mean16);
        const uint16_t clamped = (periodMax16 > 65535u) ? 65535u : static_cast<uint16_t>(periodMax16);
        if (clamped > qa->bucket_peak[bucket]) {
            qa->bucket_peak[bucket] = clamped;
        }
    }
}

static inline void tb376fcAudioQaObservePeriod(
    Tb376fcAudioQaState *qa,
    const int32_t *tdm32,
    uint32_t period_frames,
    uint32_t channels,
    bool ca_nonzero,
    uint32_t now_ms) {
    tb376fcAudioQaObservePeriodEx(qa, tdm32, nullptr, period_frames, channels, ca_nonzero, now_ms);
}

static inline uint32_t tb376fcAudioQaMeanAbs(const Tb376fcAudioQaState *qa) {
    if (!qa || qa->nz_periods_2s == 0u) return 0u;
    return static_cast<uint32_t>(qa->nz_mean_abs_sum / static_cast<uint64_t>(qa->nz_periods_2s));
}

static inline void tb376fcAudioQaFormatTimeline(
    const Tb376fcAudioQaState *qa,
    char out[kTb376fcAudioQaBuckets + 1u]) {
    if (!out) return;
    if (!qa || qa->periods_2s == 0u) {
        out[0] = '-';
        out[1] = '\0';
        return;
    }
    uint32_t nb = (qa->periods_2s + kTb376fcAudioQaPeriodsPerBucket - 1u) / kTb376fcAudioQaPeriodsPerBucket;
    if (nb > kTb376fcAudioQaBuckets) nb = kTb376fcAudioQaBuckets;
    for (uint32_t b = 0u; b < nb; ++b) {
        const uint64_t bit = 1ull << b;
        char ch = '0';
        if ((qa->underrun_bucket_mask & bit) != 0ull) {
            ch = 'U';
        } else if ((qa->dropout_bucket_mask & bit) != 0ull) {
            ch = 'D';
        } else {
            const uint32_t pk = qa->bucket_peak[b];
            if (pk == 0u) ch = '0';
            else if (pk < 256u) ch = '.';
            else if (pk < 2048u) ch = ':';
            else if (pk < 8192u) ch = '+';
            else ch = '#';
        }
        out[b] = ch;
    }
    out[nb] = '\0';
}

#endif  // TB376FC_AUDIO_QA_PROBE_H
