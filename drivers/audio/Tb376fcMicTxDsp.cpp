// SPDX-License-Identifier: BSD-2-Clause-Patent
// Microphone TX DSP: Integer-Only Input Gain Ramp, S16/S32 Capture Format Converter,
// Exact Integer RMS/Peak/DC/Clipping/Ambient Telemetry, Lockless IOAudio2 Input Ring Producer,
// and Crystal-Locked 24 MHz (tpf=500) / 19.2 MHz (tpf=400) ZeroTimeStamp PLL.
// Strictly -mgeneral-regs-only, 0 FP/SIMD, 0 dc zva, 0 WC-unsafe builtins.
#include "Tb376fcMicTxInternal.h"

namespace {

using namespace tb376fc_mic_detail;

/* 101-entry monotonic Q15 input gain LUT over [-30.0 dB .. 0.0 dB]:
 * index 0 => 0 (mute); index g in 1..100 => round(32768 * 10^((-30.0 * (1 - g/100)) / 20)). */
static const uint16_t kGainPctToQ15[101] = {
        0u,  1073u,  1110u,  1149u,  1189u,  1231u,  1274u,  1319u,  1365u,  1413u,
     1462u,  1514u,  1567u,  1622u,  1679u,  1738u,  1799u,  1862u,  1927u,  1995u,
     2065u,  2138u,  2213u,  2291u,  2371u,  2454u,  2541u,  2630u,  2722u,  2818u,
     2917u,  3020u,  3126u,  3236u,  3349u,  3467u,  3589u,  3715u,  3846u,  3981u,
     4121u,  4266u,  4416u,  4571u,  4731u,  4898u,  5070u,  5248u,  5432u,  5623u,
     5821u,  6025u,  6237u,  6456u,  6683u,  6918u,  7161u,  7413u,  7673u,  7943u,
     8222u,  8511u,  8810u,  9120u,  9440u,  9772u, 10116u, 10471u, 10839u, 11220u,
    11614u, 12022u, 12445u, 12882u, 13335u, 13804u, 14289u, 14791u, 15311u, 15849u,
    16406u, 16982u, 17579u, 18197u, 18836u, 19498u, 20183u, 20893u, 21627u, 22387u,
    23174u, 23988u, 24831u, 25704u, 26607u, 27542u, 28510u, 29512u, 30549u, 31623u,
    32768u
};

static inline uint32_t absI32(int32_t v) {
    if (v >= 0) return static_cast<uint32_t>(v);
    return 0u - static_cast<uint32_t>(v);
}

static uint32_t isqrt64(uint64_t n) {
    uint64_t rem = n;
    uint64_t res = 0ull;
    uint64_t bit = UINT64_C(1) << 62;
    while (bit > rem) bit >>= 2;
    while (bit != 0ull) {
        if (rem >= res + bit) {
            rem -= res + bit;
            res = (res >> 1) + bit;
        } else {
            res >>= 1;
        }
        bit >>= 2;
    }
    return static_cast<uint32_t>(res);
}

static inline int32_t applyGainQ15S32(int32_t sampleQ31, uint32_t gainQ15) {
    if (gainQ15 == 0u) return 0;
    if (gainQ15 == TB376FC_MIC_Q15_UNITY) return sampleQ31;
    const bool neg = (sampleQ31 < 0);
    const uint64_t mag = static_cast<uint64_t>(absI32(sampleQ31));
    uint64_t scaled = (mag * static_cast<uint64_t>(gainQ15)) >> 15;
    if (scaled > UINT64_C(0x7fffffff)) scaled = UINT64_C(0x7fffffff);
    const uint32_t u = static_cast<uint32_t>(scaled);
    return neg ? static_cast<int32_t>(0u - u) : static_cast<int32_t>(u);
}

static inline int32_t avgTwoI32(int32_t a, int32_t b) {
    /* Exact overflow-free average of two signed int32_t values using unsigned arithmetic */
    const uint64_t ua = static_cast<uint64_t>(static_cast<int64_t>(a));
    const uint64_t ub = static_cast<uint64_t>(static_cast<int64_t>(b));
    const uint64_t sum = ua + ub;
    const bool neg = ((sum >> 63) != 0ull);
    if (!neg) {
        return static_cast<int32_t>(static_cast<uint32_t>(sum >> 1));
    }
    const uint64_t mag = (0ull - sum) >> 1;
    return static_cast<int32_t>(0u - static_cast<uint32_t>(mag));
}

static inline int64_t shiftRightSigned64(int64_t v, uint32_t shift) {
    if (v >= 0) return static_cast<int64_t>(static_cast<uint64_t>(v) >> shift);
    const uint64_t mag = 0ull - static_cast<uint64_t>(v);
    return static_cast<int64_t>(0ull - (mag >> shift));
}

static inline int32_t applyDcBlockS32(int32_t raw, int64_t *estQ8, bool seedNow) {
    /* Pure uint64_t two's-complement add/sub avoids kernel -fsanitize=signed-integer-overflow hooks */
    const uint64_t uRaw = static_cast<uint64_t>(static_cast<int64_t>(raw));
    const uint64_t uSQ8 = uRaw << 8;
    if (seedNow) {
        *estQ8 = static_cast<int64_t>(uSQ8);
        return 0;
    }
    const uint64_t uEst = static_cast<uint64_t>(*estQ8);
    const int64_t errQ8 = static_cast<int64_t>(uSQ8 - uEst);
    const uint64_t uStep = static_cast<uint64_t>(shiftRightSigned64(errQ8, 10u));
    const uint64_t uNextEst = uEst + uStep; /* alpha = 2^-10 -> fc ~= 7.46 Hz @ 48 kHz */
    *estQ8 = static_cast<int64_t>(uNextEst);
    const uint64_t uDc = static_cast<uint64_t>(shiftRightSigned64(static_cast<int64_t>(uNextEst), 8u));
    int64_t ac = static_cast<int64_t>(uRaw - uDc);
    if (ac > INT64_C(2147483647)) ac = INT64_C(2147483647);
    if (ac < INT64_C(-2147483647)) ac = INT64_C(-2147483647);
    return static_cast<int32_t>(ac);
}

static inline int16_t s32ToS16Sat(int32_t q31) {
    if (q31 >= 0) {
        const uint32_t mag = static_cast<uint32_t>(q31) >> 16;
        return (mag > 32767u) ? 32767 : static_cast<int16_t>(mag);
    }
    const uint32_t mag = absI32(q31) >> 16;
    if (mag >= 32768u) return -32768;
    return static_cast<int16_t>(0 - static_cast<int32_t>(mag));
}

static inline int32_t s16ToS32Q31(int16_t s16) {
    return static_cast<int32_t>(static_cast<uint32_t>(static_cast<int32_t>(s16)) << 16);
}

static inline void writeZeroTsPair(
    volatile Tb376fcMicIoAudio2EngineStatus *st,
    uint64_t sampleTime,
    uint64_t hostTime) {
#if defined(__aarch64__)
    __atomic_thread_fence(__ATOMIC_RELEASE);
    asm volatile(
        "stp %0, %1, [%2]"
        :
        : "r"(sampleTime), "r"(hostTime), "r"(st)
        : "memory");
    __atomic_thread_fence(__ATOMIC_RELEASE);
#else
    __atomic_thread_fence(__ATOMIC_RELEASE);
    st->sample_time = sampleTime;
    st->host_time = hostTime;
    __atomic_thread_fence(__ATOMIC_RELEASE);
#endif
}

}  // namespace

extern "C" uint32_t tb376fc_mic_gain_pct_to_q15(uint32_t gain_pct) {
    if (gain_pct == 0u) return 0u;
    const uint32_t clamped = (gain_pct > 100u) ? 100u : gain_pct;
    return static_cast<uint32_t>(kGainPctToQ15[clamped]);
}

extern "C" void tb376fc_mic_gain_init(Tb376fcMicGainState *gs, uint32_t gain_pct, bool muted) {
    if (!gs) return;
    zeroMem(gs, sizeof(*gs));
    gs->muted = muted;
    gs->target_gain_q15 = muted ? 0u : tb376fc_mic_gain_pct_to_q15(gain_pct);
    gs->current_gain_q15 = 0u;
    gs->ramp_step_q15 = 64u; /* ~10.6 ms smooth ramp at 48 kHz */
}

extern "C" int tb376fc_mic_convert_pcm(
    Tb376fcMicGainState *gs,
    const void *src_pcm,
    Tb376fcMicPcmFormat src_fmt,
    void *dst_pcm,
    Tb376fcMicPcmFormat dst_fmt,
    uint32_t frames) {
    if (!dst_pcm || (frames > 0u && !src_pcm)) return TB376FC_MIC_ERR_ARG;
    const uint32_t sCh = fmtChannels(src_fmt);
    const uint32_t sBits = fmtBitsPerSample(src_fmt);
    const uint32_t dCh = fmtChannels(dst_fmt);
    const uint32_t dBits = fmtBitsPerSample(dst_fmt);
    if (sCh == 0u || sBits == 0u || dCh == 0u || dBits == 0u) return TB376FC_MIC_ERR_ARG;

    const uint8_t *src = static_cast<const uint8_t *>(src_pcm);
    uint8_t *dst = static_cast<uint8_t *>(dst_pcm);
    const uint32_t sStep = (sBits >> 3) * sCh;
    const uint32_t dStep = (dBits >> 3) * dCh;

    for (uint32_t f = 0u; f < frames; ++f) {
        uint32_t gainQ15 = TB376FC_MIC_Q15_UNITY;
        if (gs) {
            const uint32_t target = gs->muted ? 0u : gs->target_gain_q15;
            const uint32_t step = (gs->ramp_step_q15 == 0u) ? 64u : gs->ramp_step_q15;
            if (gs->current_gain_q15 < target) {
                const uint32_t rem = target - gs->current_gain_q15;
                gs->current_gain_q15 += (rem < step) ? rem : step;
            } else if (gs->current_gain_q15 > target) {
                const uint32_t rem = gs->current_gain_q15 - target;
                gs->current_gain_q15 -= (rem < step) ? rem : step;
            }
            gainQ15 = gs->current_gain_q15;
        }

        const uint8_t *sp = src + static_cast<size_t>(f) * sStep;
        int32_t ch0 = 0, ch1 = 0, ch2 = 0, ch3 = 0;
        if (sBits == 32u) {
            ch0 = static_cast<int32_t>(rdLe32(sp));
            ch1 = (sCh >= 2u) ? static_cast<int32_t>(rdLe32(sp + 4u)) : ch0;
            ch2 = (sCh == 4u) ? static_cast<int32_t>(rdLe32(sp + 8u)) : ch0;
            ch3 = (sCh == 4u) ? static_cast<int32_t>(rdLe32(sp + 12u)) : ch1;
        } else {
            ch0 = s16ToS32Q31(static_cast<int16_t>(rdLe16(sp)));
            ch1 = (sCh >= 2u) ? s16ToS32Q31(static_cast<int16_t>(rdLe16(sp + 2u))) : ch0;
            ch2 = (sCh == 4u) ? s16ToS32Q31(static_cast<int16_t>(rdLe16(sp + 4u))) : ch0;
            ch3 = (sCh == 4u) ? s16ToS32Q31(static_cast<int16_t>(rdLe16(sp + 6u))) : ch1;
        }

        if (gs && gs->dc_block_enable) {
            const bool seedNow = !gs->dc_seeded;
            ch0 = applyDcBlockS32(ch0, &gs->dc_est_q8[0], seedNow);
            ch1 = applyDcBlockS32(ch1, &gs->dc_est_q8[1], seedNow);
            if (sCh == 4u) {
                ch2 = applyDcBlockS32(ch2, &gs->dc_est_q8[2], seedNow);
                ch3 = applyDcBlockS32(ch3, &gs->dc_est_q8[3], seedNow);
            } else {
                ch2 = ch0;
                ch3 = ch1;
            }
            gs->dc_seeded = true;
        }

        ch0 = applyGainQ15S32(ch0, gainQ15);
        ch1 = applyGainQ15S32(ch1, gainQ15);
        if (dCh == 4u) {
            ch2 = (sCh == 4u) ? applyGainQ15S32(ch2, gainQ15) : ch0;
            ch3 = (sCh == 4u) ? applyGainQ15S32(ch3, gainQ15) : ch1;
        }

        uint8_t *dp = dst + static_cast<size_t>(f) * dStep;
        if (dBits == 32u) {
            if (dCh == 4u) {
                wrLe32(dp + 0u, static_cast<uint32_t>(ch0));
                wrLe32(dp + 4u, static_cast<uint32_t>(ch1));
                wrLe32(dp + 8u, static_cast<uint32_t>(ch2));
                wrLe32(dp + 12u, static_cast<uint32_t>(ch3));
            } else if (dCh == 2u) {
                wrLe32(dp + 0u, static_cast<uint32_t>(ch0));
                wrLe32(dp + 4u, static_cast<uint32_t>(ch1));
            } else {
                wrLe32(dp + 0u, static_cast<uint32_t>(avgTwoI32(ch0, ch1)));
            }
        } else {
            if (dCh == 4u) {
                wrLe16(dp + 0u, static_cast<uint16_t>(s32ToS16Sat(ch0)));
                wrLe16(dp + 2u, static_cast<uint16_t>(s32ToS16Sat(ch1)));
                wrLe16(dp + 4u, static_cast<uint16_t>(s32ToS16Sat(ch2)));
                wrLe16(dp + 6u, static_cast<uint16_t>(s32ToS16Sat(ch3)));
            } else if (dCh == 2u) {
                wrLe16(dp + 0u, static_cast<uint16_t>(s32ToS16Sat(ch0)));
                wrLe16(dp + 2u, static_cast<uint16_t>(s32ToS16Sat(ch1)));
            } else {
                wrLe16(dp + 0u, static_cast<uint16_t>(s32ToS16Sat(avgTwoI32(ch0, ch1))));
            }
        }
    }
    return TB376FC_MIC_OK;
}

extern "C" int tb376fc_mic_analyze_pcm(
    const void *pcm,
    Tb376fcMicPcmFormat fmt,
    uint32_t frames,
    Tb376fcMicPcmStats *out_stats) {
    if (!out_stats || (frames > 0u && !pcm)) return TB376FC_MIC_ERR_ARG;
    const uint32_t ch = fmtChannels(fmt);
    const uint32_t bits = fmtBitsPerSample(fmt);
    if (ch == 0u || bits == 0u) return TB376FC_MIC_ERR_ARG;
    zeroMem(out_stats, sizeof(*out_stats));
    out_stats->frames = frames;
    if (frames == 0u) return TB376FC_MIC_OK;

    const uint8_t *raw = static_cast<const uint8_t *>(pcm);
    const uint32_t step = (bits >> 3) * ch;
    const uint32_t clipThresh = (bits == 32u) ? UINT32_C(0x7ff00000) : UINT32_C(32700);
    uint64_t sumSqScaled = 0ull; /* shifted down by 8 bits for 32-bit PCM to prevent uint64 overflow */
    uint64_t posCh0 = 0ull, negCh0 = 0ull, posCh1 = 0ull, negCh1 = 0ull;
    int32_t prevCh0 = 0;
    uint32_t acTransitions = 0u;

    for (uint32_t f = 0u; f < frames; ++f) {
        const uint8_t *p = raw + static_cast<size_t>(f) * step;
        int32_t s[4] = { 0, 0, 0, 0 };
        if (bits == 32u) {
            for (uint32_t c = 0u; c < ch; ++c) {
                s[c] = static_cast<int32_t>(rdLe32(p + static_cast<size_t>(c) * 4u));
            }
        } else {
            for (uint32_t c = 0u; c < ch; ++c) {
                s[c] = static_cast<int32_t>(static_cast<int16_t>(rdLe16(p + static_cast<size_t>(c) * 2u)));
            }
        }
        const int32_t s0 = s[0];
        const int32_t s1 = (ch >= 2u) ? s[1] : s0;
        bool frameNz = false;
        for (uint32_t c = 0u; c < ch; ++c) {
            if (s[c] != 0) frameNz = true;
            const uint32_t ac = absI32(s[c]);
            if (ac > out_stats->peak_abs) out_stats->peak_abs = ac;
            if (ac >= clipThresh) out_stats->clipped_samples += 1u;
            const uint64_t qc = (bits == 32u) ? static_cast<uint64_t>(ac >> 8) : static_cast<uint64_t>(ac);
            sumSqScaled += qc * qc;
        }
        if (frameNz) out_stats->nonzero_frames += 1u;
        if (f > 0u && s0 != prevCh0) acTransitions += 1u;
        prevCh0 = s0;

        const uint32_t a0 = absI32(s0);
        const uint32_t a1 = absI32(s1);
        if (s0 >= 0) posCh0 += static_cast<uint64_t>(a0);
        else negCh0 += static_cast<uint64_t>(a0);
        if (s1 >= 0) posCh1 += static_cast<uint64_t>(a1);
        else negCh1 += static_cast<uint64_t>(a1);
    }

    const uint64_t totalSamples = static_cast<uint64_t>(frames) * static_cast<uint64_t>(ch);
    const uint32_t rmsBase = isqrt64(sumSqScaled / totalSamples);
    out_stats->rms_abs = (bits == 32u) ? (rmsBase << 8) : rmsBase;
    const uint64_t nF = static_cast<uint64_t>(frames);
    if (posCh0 >= negCh0) {
        out_stats->dc_mean_ch0 = static_cast<int32_t>(static_cast<uint32_t>((posCh0 - negCh0) / nF));
    } else {
        out_stats->dc_mean_ch0 = static_cast<int32_t>(0u - static_cast<uint32_t>((negCh0 - posCh0) / nF));
    }
    if (posCh1 >= negCh1) {
        out_stats->dc_mean_ch1 = static_cast<int32_t>(static_cast<uint32_t>((posCh1 - negCh1) / nF));
    } else {
        out_stats->dc_mean_ch1 = static_cast<int32_t>(0u - static_cast<uint32_t>((negCh1 - posCh1) / nF));
    }
    /* Ambient detected iff live varying non-zero waveform (not dead silence and not DC-stuck rail) */
    out_stats->ambient_detected =
        (out_stats->nonzero_frames > 0u) &&
        (acTransitions > 0u) &&
        (out_stats->clipped_samples < totalSamples);
    return TB376FC_MIC_OK;
}

extern "C" int tb376fc_mic_ring_init(
    Tb376fcMicPcmRing *ring,
    uint8_t *buf,
    uint32_t capacity_frames,
    uint32_t frame_bytes) {
    if (!ring || !buf || capacity_frames == 0u || frame_bytes == 0u) return TB376FC_MIC_ERR_ARG;
    zeroMem(ring, sizeof(*ring));
    ring->buf = buf;
    ring->capacity_frames = capacity_frames;
    ring->frame_bytes = frame_bytes;
    tb376fc_mic_volatile_zero(buf, static_cast<size_t>(capacity_frames) * static_cast<size_t>(frame_bytes));
    return TB376FC_MIC_OK;
}

extern "C" int tb376fc_mic_ring_reconfig(
    Tb376fcMicPcmRing *ring,
    uint32_t new_frame_bytes,
    size_t backing_bytes) {
    if (!ring || !ring->buf || ring->capacity_frames == 0u ||
        new_frame_bytes == 0u || new_frame_bytes > 16u ||
        (new_frame_bytes & 1u) != 0u) {
        return TB376FC_MIC_ERR_ARG;
    }
    const size_t need = static_cast<size_t>(ring->capacity_frames) * static_cast<size_t>(new_frame_bytes);
    if (need > backing_bytes) {
        return TB376FC_MIC_ERR_BOUNDS;
    }
    ring->frame_bytes = new_frame_bytes;
    ring->hw_write_cursor = 0ull;
    tb376fc_mic_volatile_zero(ring->buf, backing_bytes);
    return TB376FC_MIC_OK;
}

extern "C" uint32_t tb376fc_mic_ioa2_produce_period(
    Tb376fcMicPcmRing *ring,
    volatile Tb376fcMicIoAudio2EngineStatus *opt_status,
    const void *src_pcm,
    uint32_t period_frames,
    uint64_t *io_nonzero_frames) {
    if (!ring || !ring->buf || !src_pcm || ring->capacity_frames == 0u ||
        ring->frame_bytes == 0u || ring->frame_bytes > 16u ||
        period_frames == 0u || period_frames > ring->capacity_frames) {
        return 0u;
    }
    const uint8_t *src = static_cast<const uint8_t *>(src_pcm);
    uint64_t cur = ring->hw_write_cursor;
    uint32_t nzFrames = 0u;
    const bool aligned32 =
        ((reinterpret_cast<uintptr_t>(ring->buf) & 3u) == 0u) &&
        ((reinterpret_cast<uintptr_t>(src) & 3u) == 0u) &&
        ((ring->frame_bytes & 3u) == 0u);

    if (aligned32) {
        const uint32_t wordsPerFrame = ring->frame_bytes >> 2;
        volatile uint32_t *ring32 = reinterpret_cast<volatile uint32_t *>(ring->buf);
        const uint32_t *src32 = reinterpret_cast<const uint32_t *>(src);
        for (uint32_t i = 0u; i < period_frames; ++i) {
            const uint32_t slot = static_cast<uint32_t>(cur % static_cast<uint64_t>(ring->capacity_frames));
            volatile uint32_t *dstSlot = ring32 + static_cast<size_t>(slot) * wordsPerFrame;
            const uint32_t *srcSlot = src32 + static_cast<size_t>(i) * wordsPerFrame;
            uint32_t acc = 0u;
            for (uint32_t w = 0u; w < wordsPerFrame; ++w) {
                const uint32_t v = srcSlot[w];
                dstSlot[w] = v;
                acc |= v;
            }
            if (acc != 0u) nzFrames += 1u;
            cur += 1ull;
        }
    } else {
        for (uint32_t i = 0u; i < period_frames; ++i) {
            const uint32_t slot = static_cast<uint32_t>(cur % static_cast<uint64_t>(ring->capacity_frames));
            volatile uint8_t *dstSlot = ring->buf + static_cast<size_t>(slot) * ring->frame_bytes;
            const uint8_t *srcSlot = src + static_cast<size_t>(i) * ring->frame_bytes;
            uint8_t acc = 0u;
            for (uint32_t b = 0u; b < ring->frame_bytes; ++b) {
                const uint8_t v = srcSlot[b];
                dstSlot[b] = v;
                acc |= v;
            }
            if (acc != 0u) nzFrames += 1u;
            cur += 1ull;
        }
    }
    __atomic_thread_fence(__ATOMIC_RELEASE);
    ring->hw_write_cursor = cur;
    ring->total_frames_written += static_cast<uint64_t>(period_frames);
    if (opt_status) {
        opt_status->input_position = cur;
        __atomic_thread_fence(__ATOMIC_RELEASE);
    }
    if (io_nonzero_frames) {
        *io_nonzero_frames += static_cast<uint64_t>(nzFrames);
    }
    return nzFrames;
}

static_assert(offsetof(Tb376fcMicIoAudio2EngineStatus, sample_time) == 0u,
              "IOAudio2EngineStatus.sample_time must be at offset 0");
static_assert(offsetof(Tb376fcMicIoAudio2EngineStatus, host_time) == 8u,
              "IOAudio2EngineStatus.host_time must be at offset 8");
static_assert(sizeof(Tb376fcMicIoAudio2EngineStatus) == TB376FC_MIC_ENGINE_STATUS_BYTES,
              "IOAudio2EngineStatus must be exact 40 bytes");

extern "C" void tb376fc_mic_zero_ts_reset(
    volatile Tb376fcMicIoAudio2EngineStatus *st,
    uint64_t anchor_host_time,
    uint64_t seed) {
    if (!st) return;
    st->input_position = 0ull;
    st->output_position = 0ull;
    writeZeroTsPair(st, 0ull, anchor_host_time);
    st->seed = seed;
    __atomic_thread_fence(__ATOMIC_RELEASE);
}

extern "C" bool tb376fc_mic_zero_ts_advance_pll(
    volatile Tb376fcMicIoAudio2EngineStatus *st,
    uint64_t hw_captured_frames,
    uint64_t now_host_time,
    uint64_t io_buf_frames,
    uint64_t seed,
    uint64_t *io_anchor_host_time,
    uint64_t *io_last_host_time,
    uint64_t *io_last_wrap_index,
    uint64_t *io_pending_obs_time,
    uint64_t ticks_per_frame) {
    if (!st || io_buf_frames == 0ull || !io_anchor_host_time || !io_last_host_time || !io_last_wrap_index) {
        return false;
    }
    const uint64_t wrapIdx = hw_captured_frames / io_buf_frames;
    if (wrapIdx <= *io_last_wrap_index) return false;

    const uint64_t tpf = (ticks_per_frame != 0ull) ? ticks_per_frame : TB376FC_MIC_TICKS_PER_FRAME_24M;
    const uint64_t wrapDelta = wrapIdx - *io_last_wrap_index;
    const uint64_t newSampleTime = wrapIdx * io_buf_frames;
    const uint64_t ticksPerWrap = io_buf_frames * tpf;
    const uint64_t nominal = *io_anchor_host_time + wrapIdx * ticksPerWrap;

    const uint64_t remFrames = (hw_captured_frames > newSampleTime) ? (hw_captured_frames - newSampleTime) : 0ull;
    const uint64_t remTicks = remFrames * tpf;
    const uint64_t curEstWrap = (now_host_time > remTicks) ? (now_host_time - remTicks) : now_host_time;

    uint64_t estWrapTime = curEstWrap;
    if (io_pending_obs_time) {
        if (*io_pending_obs_time == 0ull || curEstWrap < *io_pending_obs_time) {
            *io_pending_obs_time = curEstWrap;
        }
        estWrapTime = *io_pending_obs_time;
    }

    const bool early = (estWrapTime < nominal);
    const uint64_t absErr = early ? (nominal - estWrapTime) : (estWrapTime - nominal);
    uint64_t maxNormalSlew = (ticksPerWrap * 3ull) / 3200ull; /* 0.09375%/wrap */
    if (maxNormalSlew == 0ull) maxNormalSlew = 1ull;
    const uint64_t largeErrThresh = tpf * 1440ull; /* 30 ms */
    const uint64_t maxRecoverySlew = tpf * 48ull;  /* 1 ms  */
    uint64_t slewMag = 0ull;
    if (absErr > largeErrThresh) {
        slewMag = absErr / 4ull;
        if (slewMag > maxRecoverySlew) slewMag = maxRecoverySlew;
    } else if (early) {
        slewMag = (absErr > maxNormalSlew) ? maxNormalSlew : absErr;
    } else {
        slewMag = absErr / 16ull;
        if (slewMag > maxNormalSlew) slewMag = maxNormalSlew;
    }

    uint64_t candAnchor = *io_anchor_host_time;
    if (early) {
        candAnchor = (candAnchor > slewMag) ? (candAnchor - slewMag) : 0ull;
    } else {
        candAnchor += slewMag;
    }

    uint64_t nextHostTime = candAnchor + wrapIdx * ticksPerWrap;
    const uint64_t minStep = (ticksPerWrap > maxRecoverySlew) ? (ticksPerWrap - maxRecoverySlew) : 1ull;
    const uint64_t minHostTime = *io_last_host_time + wrapDelta * minStep;
    if (nextHostTime < minHostTime) nextHostTime = minHostTime;

    /* CoreAudio HALS_IOClock::Update rejects host_time > now: defer until wall-clock catches up */
    if (nextHostTime > now_host_time) return false;

    *io_last_wrap_index = wrapIdx;
    *io_anchor_host_time = candAnchor;
    *io_last_host_time = nextHostTime;
    if (io_pending_obs_time) *io_pending_obs_time = 0ull;

    st->seed = seed;
    writeZeroTsPair(st, newSampleTime, nextHostTime);
    return true;
}
