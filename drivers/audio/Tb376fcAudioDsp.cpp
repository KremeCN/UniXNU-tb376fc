// SPDX-License-Identifier: BSD-2-Clause-Patent
// Audio DSP: Integer-Only -6 dBFS Limiter, -60..0 dB Log Volume LUT + Attenuation Cap,
// Lockless 40 B IOAudio2 Zero-Timestamp & Erase-Behind Ring Consumer, Quarter-Wave Q15 Chime.
// Strictly -mgeneral-regs-only, 0 FP/SIMD instructions, 0 dc zva.
#include "Tb376fcAudioInternal.h"
#include "Tb376fcAudioZeroTs.h"

namespace {

using namespace tb376fc_audio_detail;

/* Exact 65-entry Q15 quarter-wave sine LUT: round(sin(k * pi / 128) * 32767) for k = 0..64 */
static const uint16_t kQuarterSineQ15[65] = {
        0u,   804u,  1608u,  2410u,  3212u,  4011u,  4808u,  5602u,
     6393u,  7179u,  7962u,  8739u,  9512u, 10278u, 11039u, 11793u,
    12539u, 13279u, 14010u, 14732u, 15446u, 16151u, 16846u, 17530u,
    18204u, 18868u, 19519u, 20159u, 20787u, 21403u, 22005u, 22594u,
    23170u, 23731u, 24279u, 24811u, 25329u, 25832u, 26319u, 26790u,
    27245u, 27683u, 28105u, 28510u, 28898u, 29268u, 29621u, 29956u,
    30273u, 30571u, 30852u, 31113u, 31356u, 31580u, 31785u, 31971u,
    32137u, 32285u, 32412u, 32521u, 32609u, 32678u, 32728u, 32757u,
    32767u
};

/* Calibrated 101-entry perceptual Q15 LUT over [-48.0 dB .. 0.0 dB]:
 * index 0 => 0 (digital mute); index v in 1..100 => round(32768 * 10^((-48.0 * (1 - v/100)^1.75) / 20)).
 * Strictly monotonic across 0..100: 50% -> -14.3 dB (6338), 60% -> -9.7 dB (10779),
 * 63% (iPadOS Lock Sound default) -> -8.4 dB (12422), 75% -> -4.2 dB (20106), 100% -> 0.0 dB (32768). */
static const uint16_t kVolPctToQ15[101] = {
        0u,   144u,   158u,   174u,   191u,   210u,   230u,   252u,   276u,   302u,
      331u,   362u,   395u,   431u,   470u,   512u,   558u,   607u,   660u,   717u,
      779u,   845u,   916u,   992u,  1073u,  1161u,  1254u,  1355u,  1462u,  1576u,
     1697u,  1827u,  1965u,  2112u,  2268u,  2433u,  2608u,  2794u,  2991u,  3198u,
     3418u,  3649u,  3893u,  4150u,  4420u,  4703u,  5001u,  5313u,  5639u,  5981u,
     6338u,  6710u,  7098u,  7502u,  7921u,  8357u,  8810u,  9278u,  9762u, 10263u,
    10779u, 11312u, 11859u, 12422u, 12999u, 13590u, 14195u, 14812u, 15442u, 16082u,
    16734u, 17394u, 18063u, 18738u, 19420u, 20106u, 20794u, 21484u, 22174u, 22861u,
    23545u, 24223u, 24892u, 25552u, 26200u, 26834u, 27450u, 28048u, 28624u, 29176u,
    29701u, 30197u, 30660u, 31088u, 31477u, 31824u, 32127u, 32379u, 32576u, 32711u,
    32768u
};

/* Exact 31-entry daytime attenuation cap Q15 LUT: round(32768 * 10^(-db / 20)) for db = 0..30. */
static const uint16_t kCapDbToQ15[31] = {
   32768u, 29205u, 26029u, 23198u, 20675u, 18427u, 16423u, 14637u,
   13045u, 11627u, 10362u,  9235u,  8231u,  7336u,  6538u,  5827u,
    5193u,  4629u,  4125u,  3677u,  3277u,  2920u,  2603u,  2320u,
    2068u,  1843u,  1642u,  1464u,  1305u,  1163u,  1036u
};

static int32_t evalSineQ15(uint32_t phase_q16) {
    const uint32_t idx256 = (phase_q16 >> 16) & 0xffu;
    const uint32_t frac = phase_q16 & 0xffffu;
    const uint32_t quad = idx256 >> 6; /* 0..3 */
    const uint32_t pos = idx256 & 0x3fu;
    uint32_t i0 = pos;
    uint32_t i1 = pos + 1u;
    if ((quad & 1u) != 0u) {
        i0 = 64u - pos;
        i1 = 63u - pos;
    }
    const uint32_t y0 = static_cast<uint32_t>(kQuarterSineQ15[i0]);
    const uint32_t y1 = static_cast<uint32_t>(kQuarterSineQ15[i1]);
    uint32_t interp = y0;
    if (y1 >= y0) {
        interp = y0 + static_cast<uint32_t>((static_cast<uint64_t>(y1 - y0) * static_cast<uint64_t>(frac)) >> 16);
    } else {
        interp = y0 - static_cast<uint32_t>((static_cast<uint64_t>(y0 - y1) * static_cast<uint64_t>(frac)) >> 16);
    }
    return ((quad & 2u) != 0u) ? static_cast<int32_t>(0u - interp) : static_cast<int32_t>(interp);
}

static inline int32_t signExtend24(int32_t raw) {
    const uint32_t u = static_cast<uint32_t>(raw) & 0x00ffffffu;
    return static_cast<int32_t>((u ^ 0x00800000u) - 0x00800000u);
}

static inline int32_t q31ToS24(int32_t q31) {
    /* Arithmetic-safe shift right by 8 (signed Q31 -> signed Q23 S24) without UB */
    if (q31 >= 0) {
        return static_cast<int32_t>(static_cast<uint32_t>(q31) >> 8);
    }
    const uint32_t mag = 0u - static_cast<uint32_t>(q31);
    const uint32_t shifted = mag >> 8;
    return static_cast<int32_t>(0u - shifted);
}

static uint32_t calcStepQ16(uint32_t freq_hz) {
    const uint64_t clamped = (freq_hz > 12000u) ? 12000ull : static_cast<uint64_t>(freq_hz);
    return static_cast<uint32_t>((clamped * UINT64_C(16777216)) / TB376FC_AUDIO_SAMPLE_RATE_HZ);
}

}  // namespace

extern "C" int32_t tb376fc_audio_s24_to_q31(int32_t s24) {
    int32_t clamped = s24;
    if (clamped > TB376FC_AUDIO_S24_FULL_SCALE) {
        clamped = TB376FC_AUDIO_S24_FULL_SCALE;
    } else if (clamped < -8388608) {
        clamped = -8388608;
    }
    return static_cast<int32_t>(static_cast<uint32_t>(clamped) << 8);
}

extern "C" void tb376fc_audio_dsp_init(Tb376fcAudioDspLimiter *dsp, uint32_t ramp_frames) {
    if (!dsp) return;
    zeroMem(dsp, sizeof(*dsp));
    dsp->muted = true; /* Mandatory mute-on-start! */
    dsp->ramp_down_to_mute = false;
    dsp->target_gain_q15 = TB376FC_AUDIO_Q15_UNITY;
    dsp->current_gain_q15 = 0u;
    dsp->ramp_frames = (ramp_frames == 0u) ? TB376FC_AUDIO_DEFAULT_RAMP_FRAMES : ramp_frames;
    const uint32_t step = (TB376FC_AUDIO_Q15_UNITY + dsp->ramp_frames - 1u) / dsp->ramp_frames;
    dsp->ramp_step_q15 = (step == 0u) ? 1u : step;
    dsp->ceiling_s24 = TB376FC_AUDIO_S24_MINUS6DB_LIMIT;
    dsp->knee_s24 = TB376FC_AUDIO_S24_KNEE_START;
}

extern "C" void tb376fc_audio_dsp_set_mute(
    Tb376fcAudioDspLimiter *dsp,
    bool mute,
    bool immediate) {
    if (!dsp) return;
    if (mute) {
        if (immediate) {
            dsp->muted = true;
            dsp->ramp_down_to_mute = false;
            dsp->current_gain_q15 = 0u;
        } else {
            dsp->ramp_down_to_mute = true;
        }
    } else {
        dsp->muted = false;
        dsp->ramp_down_to_mute = false;
    }
}

extern "C" void tb376fc_audio_dsp_set_gain_q15(Tb376fcAudioDspLimiter *dsp, uint32_t gain_q15) {
    if (!dsp) return;
    dsp->target_gain_q15 = (gain_q15 > TB376FC_AUDIO_Q15_UNITY)
        ? TB376FC_AUDIO_Q15_UNITY : gain_q15;
}

extern "C" uint32_t tb376fc_audio_vol_pct_to_q15(uint32_t vol_pct, uint32_t cap_db) {
    if (vol_pct == 0u) return 0u;
    const uint32_t v = (vol_pct > 100u) ? 100u : vol_pct;
    const uint32_t c = (cap_db > TB376FC_AUDIO_MAX_CAP_DB) ? TB376FC_AUDIO_MAX_CAP_DB : cap_db;
    const uint64_t base = static_cast<uint64_t>(kVolPctToQ15[v]);
    const uint64_t cap = static_cast<uint64_t>(kCapDbToQ15[c]);
    const uint32_t scaled = static_cast<uint32_t>((base * cap + 16384ull) >> 15);
    return (scaled == 0u) ? 1u : scaled;
}

extern "C" int32_t tb376fc_audio_dsp_limit_sample_s24(
    Tb376fcAudioDspLimiter *dsp,
    int32_t s24_in) {
    if (!dsp) return 0;
    const bool neg = (s24_in < 0);
    const uint64_t inMag = neg
        ? (0ull - static_cast<uint64_t>(static_cast<int64_t>(s24_in)))
        : static_cast<uint64_t>(s24_in);
    uint64_t mag = (inMag * static_cast<uint64_t>(dsp->current_gain_q15)) >> 15;

    const uint64_t knee = (dsp->knee_s24 > 0) ? static_cast<uint64_t>(dsp->knee_s24) : 0ull;
    const uint64_t ceil = (dsp->ceiling_s24 > 0 && dsp->ceiling_s24 <= TB376FC_AUDIO_S24_MINUS6DB_LIMIT)
        ? static_cast<uint64_t>(dsp->ceiling_s24)
        : static_cast<uint64_t>(TB376FC_AUDIO_S24_MINUS6DB_LIMIT);
    if (mag > knee) {
        mag = knee + ((mag - knee) >> 2);
        if (mag > ceil) {
            mag = ceil;
            dsp->clipped_samples += 1ull;
        }
    }
    const int32_t mag32 = static_cast<int32_t>(mag);
    if (mag32 > dsp->peak_abs_s24) dsp->peak_abs_s24 = mag32;
    return neg ? static_cast<int32_t>(0u - static_cast<uint32_t>(mag32)) : mag32;
}

extern "C" int tb376fc_audio_dsp_process_to_tdm32(
    Tb376fcAudioDspLimiter *dsp,
    const void *src_pcm,
    Tb376fcAudioPcmFormat src_fmt,
    int32_t *dst_tdm32,
    uint32_t frames) {
    if (!dsp || !dst_tdm32 || (frames > 0u && !src_pcm)) return TB376FC_AUDIO_ERR_ARG;
    if (src_fmt != TB376FC_AUDIO_FMT_S32_LE &&
        src_fmt != TB376FC_AUDIO_FMT_S24_LE &&
        src_fmt != TB376FC_AUDIO_FMT_S16_LE &&
        src_fmt != TB376FC_AUDIO_FMT_STEREO_S32 &&
        src_fmt != TB376FC_AUDIO_FMT_STEREO_S24 &&
        src_fmt != TB376FC_AUDIO_FMT_STEREO_S16) {
        return TB376FC_AUDIO_ERR_ARG;
    }

    const uint8_t *src = static_cast<const uint8_t *>(src_pcm);
    for (uint32_t f = 0u; f < frames; ++f) {
        if (dsp->muted) {
            dsp->current_gain_q15 = 0u;
        } else if (dsp->ramp_down_to_mute) {
            if (dsp->current_gain_q15 <= dsp->ramp_step_q15) {
                dsp->current_gain_q15 = 0u;
                dsp->muted = true;
                dsp->ramp_down_to_mute = false;
            } else {
                dsp->current_gain_q15 -= dsp->ramp_step_q15;
            }
        } else if (dsp->current_gain_q15 < dsp->target_gain_q15) {
            const uint32_t rem = dsp->target_gain_q15 - dsp->current_gain_q15;
            dsp->current_gain_q15 += (rem < dsp->ramp_step_q15) ? rem : dsp->ramp_step_q15;
        } else if (dsp->current_gain_q15 > dsp->target_gain_q15) {
            const uint32_t rem = dsp->current_gain_q15 - dsp->target_gain_q15;
            dsp->current_gain_q15 -= (rem < dsp->ramp_step_q15) ? rem : dsp->ramp_step_q15;
        }

        int32_t s24[4] = { 0, 0, 0, 0 };
        if (src_fmt == TB376FC_AUDIO_FMT_S32_LE) {
            for (uint32_t ch = 0u; ch < 4u; ++ch) {
                s24[ch] = q31ToS24(static_cast<int32_t>(rdLe32(src + (f * 4u + ch) * 4u)));
            }
        } else if (src_fmt == TB376FC_AUDIO_FMT_S24_LE) {
            for (uint32_t ch = 0u; ch < 4u; ++ch) {
                s24[ch] = signExtend24(static_cast<int32_t>(rdLe32(src + (f * 4u + ch) * 4u)));
            }
        } else if (src_fmt == TB376FC_AUDIO_FMT_S16_LE) {
            for (uint32_t ch = 0u; ch < 4u; ++ch) {
                const int16_t v16 = static_cast<int16_t>(rdLe16(src + (f * 4u + ch) * 2u));
                s24[ch] = static_cast<int32_t>(static_cast<uint32_t>(static_cast<int32_t>(v16)) << 8);
            }
        } else if (src_fmt == TB376FC_AUDIO_FMT_STEREO_S32) {
            const int32_t l = q31ToS24(static_cast<int32_t>(rdLe32(src + (f * 2u + 0u) * 4u)));
            const int32_t r = q31ToS24(static_cast<int32_t>(rdLe32(src + (f * 2u + 1u) * 4u)));
            s24[0] = l; s24[1] = l; s24[2] = r; s24[3] = r;
        } else if (src_fmt == TB376FC_AUDIO_FMT_STEREO_S24) {
            const int32_t l = signExtend24(static_cast<int32_t>(rdLe32(src + (f * 2u + 0u) * 4u)));
            const int32_t r = signExtend24(static_cast<int32_t>(rdLe32(src + (f * 2u + 1u) * 4u)));
            s24[0] = l; s24[1] = l; s24[2] = r; s24[3] = r;
        } else {
            const int32_t l = static_cast<int32_t>(static_cast<uint32_t>(static_cast<int32_t>(
                static_cast<int16_t>(rdLe16(src + (f * 2u + 0u) * 2u)))) << 8);
            const int32_t r = static_cast<int32_t>(static_cast<uint32_t>(static_cast<int32_t>(
                static_cast<int16_t>(rdLe16(src + (f * 2u + 1u) * 2u)))) << 8);
            s24[0] = l; s24[1] = l; s24[2] = r; s24[3] = r;
        }

        for (uint32_t ch = 0u; ch < 4u; ++ch) {
            const int32_t limS24 = (dsp->current_gain_q15 == 0u)
                ? 0 : tb376fc_audio_dsp_limit_sample_s24(dsp, s24[ch]);
            dst_tdm32[f * 4u + ch] = tb376fc_audio_s24_to_q31(limS24);
        }
        dsp->frames_processed += 1ull;
    }
    return TB376FC_AUDIO_OK;
}

extern "C" int tb376fc_audio_apply_volume_control_log(
    bool engine_wanted,
    uint32_t volume_pct,
    bool muted,
    uint32_t cap_db,
    uint32_t *io_target_vol_pct,
    bool *io_target_muted,
    uint32_t *io_target_gain_q15,
    Tb376fcAudioDspLimiter *opt_dsp) {
    const uint32_t clampedVol = (volume_pct > 100u) ? 100u : volume_pct;
    const bool effMuted = muted || !engine_wanted || (clampedVol == 0u);
    const uint32_t q15 = effMuted ? 0u : tb376fc_audio_vol_pct_to_q15(clampedVol, cap_db);
    if (io_target_vol_pct) *io_target_vol_pct = clampedVol;
    if (io_target_muted) *io_target_muted = muted;
    if (io_target_gain_q15) *io_target_gain_q15 = q15;
    if (opt_dsp) {
        tb376fc_audio_dsp_set_gain_q15(opt_dsp, q15);
        tb376fc_audio_dsp_set_mute(opt_dsp, effMuted, !engine_wanted);
    }
    return TB376FC_AUDIO_OK;
}

extern "C" int tb376fc_audio_apply_volume_control(
    bool engine_wanted,
    uint32_t volume_pct,
    bool muted,
    uint32_t *io_target_vol_pct,
    bool *io_target_muted,
    Tb376fcAudioDspLimiter *opt_dsp,
    const Tb376fcAudioHwOps *opt_hw_ops,
    Tb376fcAudioAwState *opt_aw_state,
    bool *io_stream_hw_on) {
    const uint32_t clampedVol = (volume_pct > 100u) ? 100u : volume_pct;
    if (io_target_vol_pct) *io_target_vol_pct = clampedVol;
    if (io_target_muted) *io_target_muted = muted;
    if (opt_dsp) {
        const uint32_t q15 = tb376fc_audio_vol_pct_to_q15(clampedVol, TB376FC_AUDIO_DEFAULT_CAP_DB);
        tb376fc_audio_dsp_set_gain_q15(opt_dsp, q15);
        tb376fc_audio_dsp_set_mute(opt_dsp, muted || !engine_wanted || (clampedVol == 0u), !engine_wanted);
    }
    if (!opt_hw_ops || !opt_aw_state || !io_stream_hw_on) {
        return TB376FC_AUDIO_OK;
    }
    /* Iron Law: AW88461 MUST remain strictly hardware-muted (0xf353) whenever engine_wanted == false! */
    if (!engine_wanted) {
        if (*io_stream_hw_on) {
            const int rc = tb376fc_audio_aw_set_stream_active(opt_hw_ops, opt_aw_state, false, 0u);
            *io_stream_hw_on = false;
            return rc;
        }
        return TB376FC_AUDIO_OK;
    }
    /* Silent safety switch (hw-mute=1): keep AW88461 strictly hardware-muted (0xf353) with 0 I2C writes. */
    if (opt_aw_state->hw_mute_locked) {
        *io_stream_hw_on = false;
        return TB376FC_AUDIO_OK;
    }
    /* Power ON AW88461 once to fixed safe operating level (0x7250) on startIO transition, and
     * perform 100% of live slider volume & mute control in integer Q15 DSP (ZERO live I2C glitches!). */
    if (!(*io_stream_hw_on)) {
        const int rc = tb376fc_audio_aw_set_stream_active(
            opt_hw_ops, opt_aw_state, true, TB376FC_AUDIO_HW_FIXED_VOL_PCT);
        if (rc == TB376FC_AUDIO_OK && opt_aw_state->powered_on && !opt_aw_state->muted) {
            *io_stream_hw_on = true;
        }
        return rc;
    }
    return TB376FC_AUDIO_OK;
}

extern "C" void tb376fc_audio_tone_init(
    Tb376fcAudioToneGen *gen,
    uint32_t freq_hz,
    int32_t amplitude_s24,
    uint32_t duration_ms,
    bool two_note_chime) {
    if (!gen) return;
    zeroMem(gen, sizeof(*gen));
    const uint32_t f0 = (freq_hz == 0u) ? TB376FC_AUDIO_CHIME_FREQ_A4_HZ : freq_hz;
    gen->step_q16 = calcStepQ16(f0);
    int32_t amp = (amplitude_s24 <= 0) ? TB376FC_AUDIO_S24_CHIME_MINUS18DB : amplitude_s24;
    if (amp > TB376FC_AUDIO_S24_CHIME_MINUS18DB) {
        amp = TB376FC_AUDIO_S24_CHIME_MINUS18DB; /* Hard cap test chime at -18.06 dBFS! */
    }
    gen->amplitude_s24 = amp;
    const uint32_t dur = (duration_ms == 0u) ? TB376FC_AUDIO_CHIME_DEFAULT_MS : duration_ms;
    gen->total_frames = (dur * (TB376FC_AUDIO_SAMPLE_RATE_HZ / 1000u));
    gen->fade_frames = TB376FC_AUDIO_DEFAULT_RAMP_FRAMES;
    if (gen->fade_frames * 4u > gen->total_frames) {
        gen->fade_frames = (gen->total_frames / 4u > 0u) ? (gen->total_frames / 4u) : 1u;
    }
    gen->two_note_chime = two_note_chime;
}

extern "C" uint32_t tb376fc_audio_tone_render_tdm32(
    Tb376fcAudioToneGen *gen,
    Tb376fcAudioDspLimiter *dsp,
    int32_t *dst_tdm32,
    uint32_t max_frames) {
    if (!gen || !dst_tdm32 || max_frames == 0u) return 0u;
    uint32_t outCount = 0u;
    const uint32_t half = gen->total_frames / 2u;

    for (uint32_t i = 0u; i < max_frames; ++i) {
        if (gen->rendered_frames >= gen->total_frames) {
            dst_tdm32[i * 4u + 0u] = 0;
            dst_tdm32[i * 4u + 1u] = 0;
            dst_tdm32[i * 4u + 2u] = 0;
            dst_tdm32[i * 4u + 3u] = 0;
            continue;
        }
        const uint32_t pos = gen->rendered_frames;
        if (gen->two_note_chime && pos == half && half > 0u) {
            gen->step_q16 = calcStepQ16(TB376FC_AUDIO_CHIME_FREQ_E5_HZ);
            gen->phase_q16 = 0u; /* Clean phase-0 start at zero-amplitude boundary between notes */
        }
        const int32_t sQ15 = evalSineQ15(gen->phase_q16);
        gen->phase_q16 = (gen->phase_q16 + gen->step_q16) & 0x00ffffffu;

        /* Apply gentle fade-in / fade-out envelope on each note */
        const uint32_t noteLen = (gen->two_note_chime && half > 0u) ? half : gen->total_frames;
        const uint32_t notePos = (gen->two_note_chime && pos >= half) ? (pos - half) : pos;
        uint32_t envNum = gen->fade_frames;
        if (notePos < gen->fade_frames) {
            envNum = notePos;
        } else if (noteLen > gen->fade_frames && notePos > noteLen - gen->fade_frames) {
            envNum = (noteLen > notePos) ? (noteLen - notePos) : 0u;
        }

        const bool sNeg = (sQ15 < 0);
        const uint64_t sMag = sNeg
            ? (0ull - static_cast<uint64_t>(static_cast<int64_t>(sQ15)))
            : static_cast<uint64_t>(sQ15);
        uint64_t mag = (sMag * static_cast<uint64_t>(gen->amplitude_s24)) >> 15;
        if (gen->fade_frames > 0u && envNum < gen->fade_frames) {
            mag = (mag * static_cast<uint64_t>(envNum)) / static_cast<uint64_t>(gen->fade_frames);
        }
        int32_t outSample = sNeg
            ? static_cast<int32_t>(0u - static_cast<uint32_t>(mag))
            : static_cast<int32_t>(mag);
        if (dsp) {
            if (dsp->muted) {
                tb376fc_audio_dsp_set_mute(dsp, false, false);
            }
            if (!dsp->ramp_down_to_mute && dsp->current_gain_q15 < dsp->target_gain_q15) {
                const uint32_t next = dsp->current_gain_q15 + dsp->ramp_step_q15;
                dsp->current_gain_q15 = (next > dsp->target_gain_q15) ? dsp->target_gain_q15 : next;
            }
            outSample = tb376fc_audio_dsp_limit_sample_s24(dsp, outSample);
            dsp->frames_processed += 1ull;
        }
        const int32_t q31Sample = tb376fc_audio_s24_to_q31(outSample);
        dst_tdm32[i * 4u + 0u] = q31Sample;
        dst_tdm32[i * 4u + 1u] = q31Sample;
        dst_tdm32[i * 4u + 2u] = q31Sample;
        dst_tdm32[i * 4u + 3u] = q31Sample;
        gen->rendered_frames += 1u;
        outCount += 1u;
    }
    return outCount;
}

extern "C" uint64_t tb376fc_audio_clock_ticks_to_frames_48k(uint64_t delta_ticks_19m2) {
    return delta_ticks_19m2 / TB376FC_AUDIO_TICKS_PER_FRAME_48K;
}

extern "C" uint64_t tb376fc_audio_clock_frames_to_ticks_48k(uint64_t frames_48k) {
    return frames_48k * TB376FC_AUDIO_TICKS_PER_FRAME_48K;
}

extern "C" uint64_t tb376fc_audio_clock_ticks_to_us(uint64_t ticks_19m2) {
    const uint64_t q = ticks_19m2 / TB376FC_AUDIO_CNTVCT_HZ;
    const uint64_t r = ticks_19m2 % TB376FC_AUDIO_CNTVCT_HZ;
    return q * UINT64_C(1000000) + (r * UINT64_C(1000000)) / TB376FC_AUDIO_CNTVCT_HZ;
}

extern "C" int tb376fc_audio_ring_init(
    Tb376fcAudioPcmRing *ring,
    uint8_t *buf,
    uint32_t capacity_frames,
    uint32_t frame_bytes) {
    if (!ring || !buf || capacity_frames == 0u || frame_bytes == 0u) return TB376FC_AUDIO_ERR_ARG;
    zeroMem(ring, sizeof(*ring));
    ring->buf = buf;
    ring->capacity_frames = capacity_frames;
    ring->frame_bytes = frame_bytes;
    zeroMem(buf, static_cast<size_t>(capacity_frames) * static_cast<size_t>(frame_bytes));
    return TB376FC_AUDIO_OK;
}

extern "C" uint32_t tb376fc_audio_ring_avail_read(const Tb376fcAudioPcmRing *ring) {
    if (!ring || ring->capacity_frames == 0u) return 0u;
    const uint32_t used = ring->write_pos - ring->read_pos;
    return (used > ring->capacity_frames) ? ring->capacity_frames : used;
}

extern "C" uint32_t tb376fc_audio_ring_avail_write(const Tb376fcAudioPcmRing *ring) {
    if (!ring || ring->capacity_frames == 0u) return 0u;
    return ring->capacity_frames - tb376fc_audio_ring_avail_read(ring);
}

extern "C" uint32_t tb376fc_audio_ring_write_frames(
    Tb376fcAudioPcmRing *ring,
    const void *src,
    uint32_t frames) {
    if (!ring || !ring->buf || (!src && frames > 0u)) return 0u;
    const uint32_t space = tb376fc_audio_ring_avail_write(ring);
    const uint32_t toWrite = (frames > space) ? space : frames;
    if (frames > space) ring->overruns += 1u;
    const uint8_t *s = static_cast<const uint8_t *>(src);
    uint32_t wp = ring->write_pos;
    for (uint32_t i = 0u; i < toWrite; ++i) {
        const uint32_t slot = wp % ring->capacity_frames;
        copyMem(ring->buf + static_cast<size_t>(slot) * ring->frame_bytes,
                s + static_cast<size_t>(i) * ring->frame_bytes, ring->frame_bytes);
        wp += 1u;
    }
    __atomic_thread_fence(__ATOMIC_RELEASE);
    ring->write_pos = wp;
    return toWrite;
}

extern "C" uint32_t tb376fc_audio_ring_read_frames(
    Tb376fcAudioPcmRing *ring,
    void *dst,
    uint32_t frames) {
    if (!ring || !ring->buf || (!dst && frames > 0u)) return 0u;
    const uint32_t avail = tb376fc_audio_ring_avail_read(ring);
    const uint32_t toRead = (frames > avail) ? avail : frames;
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    uint8_t *d = static_cast<uint8_t *>(dst);
    uint32_t rp = ring->read_pos;
    for (uint32_t i = 0u; i < toRead; ++i) {
        const uint32_t slot = rp % ring->capacity_frames;
        copyMem(d + static_cast<size_t>(i) * ring->frame_bytes,
                ring->buf + static_cast<size_t>(slot) * ring->frame_bytes, ring->frame_bytes);
        rp += 1u;
    }
    if (toRead < frames) {
        ring->underruns += 1u;
        zeroMem(d + static_cast<size_t>(toRead) * ring->frame_bytes,
                static_cast<size_t>(frames - toRead) * ring->frame_bytes);
    }
    ring->read_pos = rp;
    ring->total_frames_rendered += toRead;
    return toRead;
}

extern "C" void tb376fc_audio_update_engine_status(
    const Tb376fcAudioPcmRing *ring,
    uint64_t now_ticks_19m2,
    uint32_t seed,
    bool running,
    Tb376fcAudioEngineStatus *out_status) {
    if (!out_status) return;
    zeroMem(out_status, sizeof(*out_status));
    out_status->host_time = now_ticks_19m2;
    out_status->timestamp_seed = seed;
    out_status->engine_running = running ? 1u : 0u;
    if (!ring || ring->capacity_frames == 0u) return;
    if (running && now_ticks_19m2 >= ring->anchor_ticks_19m2) {
        const uint64_t elapsedFrames = tb376fc_audio_clock_ticks_to_frames_48k(
            now_ticks_19m2 - ring->anchor_ticks_19m2);
        out_status->sample_time = elapsedFrames;
        out_status->client_output_pos = static_cast<uint32_t>(elapsedFrames % ring->capacity_frames);
    } else {
        out_status->sample_time = ring->total_frames_rendered;
        out_status->client_output_pos = ring->read_pos % ring->capacity_frames;
    }
}

static_assert(offsetof(Tb376fcAudioIoAudio2EngineStatus, sample_time) == 0u,
              "IOAudio2EngineStatus.sample_time must be at offset 0");
static_assert(offsetof(Tb376fcAudioIoAudio2EngineStatus, host_time) == 8u,
              "IOAudio2EngineStatus.host_time must be at offset 8");

static inline void writeZeroTsPair(
    volatile Tb376fcAudioIoAudio2EngineStatus *st,
    uint64_t sampleTime,
    uint64_t hostTime) {
#if defined(__aarch64__)
    /* Single 16-byte stp (single-copy atomic on ARMv8.4-LSE2 when 16B-aligned, which
     * IOAudio2EngineStatus is — page-aligned on iPadOS) eliminates any torn-read window
     * against CoreAudio's lock-free HALS_IOA2Engine2::GetZeroTimeStamp() 2-pass reader! */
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

extern "C" void tb376fc_audio_zero_ts_reset(
    volatile Tb376fcAudioIoAudio2EngineStatus *st,
    uint64_t anchor_host_time,
    uint64_t seed) {
    if (!st) return;
    st->input_position = 0ull;
    st->output_position = 0ull;
    writeZeroTsPair(st, 0ull, anchor_host_time);
    st->seed = seed;
    __atomic_thread_fence(__ATOMIC_RELEASE);
}

extern "C" bool tb376fc_audio_zero_ts_advance(
    volatile Tb376fcAudioIoAudio2EngineStatus *st,
    uint64_t hw_played_frames,
    uint64_t now_host_time,
    uint64_t io_buf_frames,
    uint64_t seed,
    uint64_t *io_last_wrap_index) {
    if (!st || io_buf_frames == 0ull || !io_last_wrap_index) return false;
    const uint64_t wrapIdx = hw_played_frames / io_buf_frames;
    if (wrapIdx <= *io_last_wrap_index) return false;
    *io_last_wrap_index = wrapIdx;
    const uint64_t newSampleTime = wrapIdx * io_buf_frames;
    st->seed = seed;
    writeZeroTsPair(st, newSampleTime, now_host_time);
    return true;
}

extern "C" bool tb376fc_audio_zero_ts_advance_pll_obs(
    volatile Tb376fcAudioIoAudio2EngineStatus *st,
    uint64_t hw_played_frames,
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
    const uint64_t wrapIdx = hw_played_frames / io_buf_frames;
    if (wrapIdx <= *io_last_wrap_index) return false;

    const uint64_t tpf = (ticks_per_frame != 0ull) ? ticks_per_frame : TB376FC_AUDIO_TICKS_PER_FRAME_48K;
    const uint64_t wrapDelta = wrapIdx - *io_last_wrap_index;
    const uint64_t newSampleTime = wrapIdx * io_buf_frames;
    const uint64_t ticksPerWrap = io_buf_frames * tpf;
    const uint64_t nominal = *io_anchor_host_time + wrapIdx * ticksPerWrap;

    /* Back-project observed now_host_time to the exact wrap boundary when multiple 10 ms periods
     * completed together during an OS scheduler jitter spike (prevents false +10 ms phase error!). */
    const uint64_t remFrames = (hw_played_frames > newSampleTime) ? (hw_played_frames - newSampleTime) : 0ull;
    const uint64_t remTicks = remFrames * tpf;
    const uint64_t curEstWrap = (now_host_time > remTicks) ? (now_host_time - remTicks) : now_host_time;

    /* Preserve the earliest hardware wrap timestamp across deferral retries so anchor converges
     * BACKWARD onto true free-running LPAIF DMA phase instead of drifting forward on retry polls! */
    uint64_t estWrapTime = curEstWrap;
    if (io_pending_obs_time) {
        if (*io_pending_obs_time == 0ull || curEstWrap < *io_pending_obs_time) {
            *io_pending_obs_time = curEstWrap;
        }
        estWrapTime = *io_pending_obs_time;
    }

    /* AUD-ZT-01 Crystal-locked deadband integer PLL (supports 19.2 MHz [tpf=400] & 24.0 MHz [tpf=500]
     * derived from the exact same 19.2 MHz XO as ADSP LPAIF):
     * - [1.0 ms, 13.0 ms] positive phase margin deadband -> exact 0 ppm (0 slew, 0 jitter walk!).
     * - Approaching < 1.0 ms margin -> gentle pre-emptive <= 100 ppm (32 us @ 320 ms) slew BEFORE
     *   nextHostTime can ever exceed now_host_time.
     * - > 13.0 ms slow drift -> gentle <= 100 ppm (32 us @ 320 ms); > 30 ms underrun -> <= 1 ms/wrap.
     * - Negative margin (early wrap on unaligned caller) -> bounded <= 300 ppm (96 us @ 320 ms). */
    const bool early = (estWrapTime < nominal);
    const uint64_t absErr = early ? (nominal - estWrapTime) : (estWrapTime - nominal);
    const uint64_t guardLo = TB376FC_AUDIO_ZT_DEADBAND_LO_FRAMES * tpf;          /* 1.0 ms */
    const uint64_t guardHi = TB376FC_AUDIO_ZT_DEADBAND_HI_FRAMES * tpf;          /* 13.0 ms */
    uint64_t maxCrystalSlew = ticksPerWrap / UINT64_C(10000);                    /* 100 ppm = 32 us @ 320 ms */
    if (maxCrystalSlew == 0ull) maxCrystalSlew = 1ull;
    uint64_t maxEarlySlew = (ticksPerWrap * UINT64_C(3)) / UINT64_C(10000);      /* 300 ppm = 96 us @ 320 ms */
    if (maxEarlySlew == 0ull) maxEarlySlew = 1ull;
    const uint64_t largeErrThresh = TB376FC_AUDIO_ZT_LARGE_ERR_FRAMES * tpf;     /* 30.0 ms */
    const uint64_t maxRecoverySlew = TB376FC_AUDIO_ZT_MAX_RECOVERY_FRAMES * tpf; /* 1.0 ms */

    uint64_t candAnchor = *io_anchor_host_time;
    if (early) {
        uint64_t slewMag = 0ull;
        if (absErr > largeErrThresh) {
            slewMag = absErr / 4ull;
            if (slewMag > maxRecoverySlew) slewMag = maxRecoverySlew;
        } else {
            slewMag = (absErr > maxEarlySlew) ? maxEarlySlew : absErr;
        }
        candAnchor = (candAnchor > slewMag) ? (candAnchor - slewMag) : 0ull;
    } else if (absErr < guardLo) {
        const uint64_t need = guardLo - absErr;
        const uint64_t slewMag = (need > maxCrystalSlew) ? maxCrystalSlew : need;
        candAnchor = (candAnchor > slewMag) ? (candAnchor - slewMag) : 0ull;
    } else if (absErr > guardHi) {
        const uint64_t excess = absErr - guardHi;
        uint64_t slewMag = 0ull;
        if (absErr > largeErrThresh) {
            slewMag = excess / 4ull;
            if (slewMag > maxRecoverySlew) slewMag = maxRecoverySlew;
        } else {
            slewMag = excess / 8ull;
            if (slewMag > maxCrystalSlew) slewMag = maxCrystalSlew;
        }
        candAnchor += slewMag;
    }

    uint64_t nextHostTime = candAnchor + wrapIdx * ticksPerWrap;
    const uint64_t minStep = (ticksPerWrap > maxRecoverySlew) ? (ticksPerWrap - maxRecoverySlew) : 1ull;
    const uint64_t minHostTime = *io_last_host_time + wrapDelta * minStep;
    if (nextHostTime < minHostTime) {
        nextHostTime = minHostTime;
    }

    /* Apple CoreAudio HALS_IOClock::Update (HALS_IOClock.cpp:105) rejects ANY host_time > now
     * and resets the IO clock during Wraps 1..3 (mUpdateCount < 4)! Defer publishing until
     * wall-clock reaches nextHostTime (<= 10 ms), while keeping *io_pending_obs_time intact. */
    if (nextHostTime > now_host_time) {
        return false;
    }

    *io_last_wrap_index = wrapIdx;
    *io_anchor_host_time = candAnchor;
    *io_last_host_time = nextHostTime;
    if (io_pending_obs_time) {
        *io_pending_obs_time = 0ull;
    }

    st->seed = seed;
    writeZeroTsPair(st, newSampleTime, nextHostTime);
    return true;
}

extern "C" bool tb376fc_audio_zero_ts_advance_ext(
    volatile Tb376fcAudioIoAudio2EngineStatus *st,
    Tb376fcAudioZeroTsState *zt,
    uint64_t hw_played_frames,
    uint64_t now_host_time,
    uint64_t seed) {
    if (!st || !zt) return false;
    Tb376fcAudioZeroTsStepOut step;
    tb376fc_audio_zt_step(zt, hw_played_frames, now_host_time, &step);
    if (step.should_publish == 0u) {
        return false;
    }
    st->seed = seed;
    writeZeroTsPair(st, step.new_sample_time, step.next_host_time);
    return true;
}

extern "C" bool tb376fc_audio_zero_ts_advance_pll(
    volatile Tb376fcAudioIoAudio2EngineStatus *st,
    uint64_t hw_played_frames,
    uint64_t now_host_time,
    uint64_t io_buf_frames,
    uint64_t seed,
    uint64_t *io_anchor_host_time,
    uint64_t *io_last_host_time,
    uint64_t *io_last_wrap_index) {
    return tb376fc_audio_zero_ts_advance_pll_obs(
        st, hw_played_frames, now_host_time, io_buf_frames, seed,
        io_anchor_host_time, io_last_host_time, io_last_wrap_index, nullptr,
        TB376FC_AUDIO_TICKS_PER_FRAME_48K);
}

extern "C" uint32_t tb376fc_audio_ioa2_consume_period(
    uint8_t *ring_buf,
    uint32_t cap_frames,
    uint32_t frame_bytes,
    uint64_t *io_hw_cursor,
    void *dst_pcm,
    uint32_t period_frames,
    uint64_t *io_nonzero_frames) {
    if (!ring_buf || !io_hw_cursor || !dst_pcm || cap_frames == 0u || frame_bytes == 0u || period_frames == 0u) {
        return 0u;
    }
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    uint8_t *dst = static_cast<uint8_t *>(dst_pcm);
    uint64_t cur = *io_hw_cursor;
    uint32_t nzFrames = 0u;
    const bool aligned32 =
        ((reinterpret_cast<uintptr_t>(ring_buf) & 3u) == 0u) &&
        ((reinterpret_cast<uintptr_t>(dst) & 3u) == 0u) &&
        ((frame_bytes & 3u) == 0u);
    if (aligned32) {
        const uint32_t wordsPerFrame = frame_bytes >> 2;
        volatile uint32_t *ring32 = reinterpret_cast<volatile uint32_t *>(ring_buf);
        volatile uint32_t *dst32 = reinterpret_cast<volatile uint32_t *>(dst);
        for (uint32_t i = 0u; i < period_frames; ++i) {
            const uint32_t slot = static_cast<uint32_t>(cur % static_cast<uint64_t>(cap_frames));
            volatile uint32_t *srcSlot = ring32 + static_cast<size_t>(slot) * wordsPerFrame;
            volatile uint32_t *dstSlot = dst32 + static_cast<size_t>(i) * wordsPerFrame;
            uint32_t acc = 0u;
            for (uint32_t w = 0u; w < wordsPerFrame; ++w) {
                const uint32_t v = srcSlot[w];
                dstSlot[w] = v;
                acc |= v;
                srcSlot[w] = 0u; /* Atomic 32-bit erase-behind so stale audio never replays */
            }
            if (acc != 0u) {
                nzFrames += 1u;
            }
            cur += 1ull;
        }
    } else {
        for (uint32_t i = 0u; i < period_frames; ++i) {
            const uint32_t slot = static_cast<uint32_t>(cur % static_cast<uint64_t>(cap_frames));
            volatile uint8_t *srcSlot = ring_buf + static_cast<size_t>(slot) * frame_bytes;
            volatile uint8_t *dstSlot = dst + static_cast<size_t>(i) * frame_bytes;
            uint8_t acc = 0u;
            for (uint32_t b = 0u; b < frame_bytes; ++b) {
                const uint8_t v = srcSlot[b];
                dstSlot[b] = v;
                acc |= v;
                srcSlot[b] = 0u;
            }
            if (acc != 0u) {
                nzFrames += 1u;
            }
            cur += 1ull;
        }
    }
    __atomic_thread_fence(__ATOMIC_RELEASE);
    *io_hw_cursor = cur;
    if (io_nonzero_frames) {
        *io_nonzero_frames += static_cast<uint64_t>(nzFrames);
    }
    return nzFrames;
}
