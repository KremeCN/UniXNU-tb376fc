/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP)
 * Audio Startup 5-Second PCM + 256-Period Timeline Tap ('AUDT')
 * and USB DebugLog CMD_AUDIO_TAP_PULL (0x8C, PKT 0x09) Framing Helper.
 *
 * Design invariants:
 *   - Strictly freestanding ISO C11 (-pedantic) & C++17 compatible.
 *   - -mgeneral-regs-only, 0 FP/SIMD, 0 dc zva, 0 libc builtins, 0 static __DATA.
 *   - Stored exclusively in heap memory (IOMallocData), +0 B kernel __DATA in Audio.
 *   - Captures:
 *       1) 256-entry per-period timeline (0..2.56s @ 10 ms/period, 16 B/rec = 4,096 B)
 *       2) 5.0-second 8 kHz int16 mono PCM tap starting at first non-zero CoreAudio
 *          period (ca_nz): 6-sample boxcar decimation of exact post-ringBuf / pre-ADSP
 *          mono mix ((s0 + s1 + s2 + s3) / 4), 40,000 samples = 80,000 B.
 *   - Serialized wire payload ('AUDT' v1):
 *       64 B LE header + timeline_count * 16 B + pcm_samples * 2 B <= 84,160 B.
 *       Protected by IEEE 802.3 CRC-32 over header[0..59] + body.
 */
#ifndef TB376FC_AUDIO_TAP_H
#define TB376FC_AUDIO_TAP_H

#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 1. AUDT Wire Format & Tap Geometry Constants
 * ============================================================================ */
#define TB376FC_AUDIO_TAP_MAGIC_U32         UINT32_C(0x54445541) /* "AUDT" LE */
#define TB376FC_AUDIO_TAP_VERSION           UINT16_C(1)
#define TB376FC_AUDIO_TAP_HEADER_BYTES      UINT32_C(64)
#define TB376FC_AUDIO_TAP_TIMELINE_CAP      UINT32_C(256)        /* 256 x 10 ms = 2.56 s */
#define TB376FC_AUDIO_TAP_TIMELINE_REC_B    UINT32_C(16)
#define TB376FC_AUDIO_TAP_DECIM_FACTOR      UINT32_C(6)          /* 48000 / 6 = 8000 Hz */
#define TB376FC_AUDIO_TAP_PCM_RATE_HZ       UINT32_C(8000)
#define TB376FC_AUDIO_TAP_SRC_RATE_HZ       UINT32_C(48000)
#define TB376FC_AUDIO_TAP_PCM_CAP_SAMPLES   UINT32_C(40000)      /* 5.000 s @ 8 kHz */
#define TB376FC_AUDIO_TAP_MAX_SERIAL_BYTES  \
    (TB376FC_AUDIO_TAP_HEADER_BYTES + \
     TB376FC_AUDIO_TAP_TIMELINE_CAP * TB376FC_AUDIO_TAP_TIMELINE_REC_B + \
     TB376FC_AUDIO_TAP_PCM_CAP_SAMPLES * UINT32_C(2))            /* 84,160 B */

/* USB-DBG CMD_AUDIO_TAP_PULL (0x8C, magic "AUDT", reply "OKAU"/"NOAU", PKT 0x09) */
#define TB376FC_USBDBG_CMD_AUDIO_TAP_PULL   UINT8_C(0x8C)
#define TB376FC_USBDBG_PKT_AUDIO_TAP_DATA   UINT8_C(0x09)
#define TB376FC_USBDBG_AUD_PULL_FLAG_LAST   UINT8_C(0x80)
#define TB376FC_USBDBG_AUD_PULL_MAX_DATA    UINT32_C(3520)
/* 64-byte aligned staging buffer cap >= TB376FC_AUDIO_TAP_MAX_SERIAL_BYTES (84,160 B) */
#define TB376FC_AUDIO_TAP_PULL_BUF_CAP      UINT32_C(84224)

/* Per-period timeline flags (Tb376fcAudioTapPeriodRec.flags) */
#define TB376FC_AUDIO_TAP_FLAG_CA_NZ        UINT16_C(0x0001)
#define TB376FC_AUDIO_TAP_FLAG_DMA_NZ       UINT16_C(0x0002)
#define TB376FC_AUDIO_TAP_FLAG_DSP_READY    UINT16_C(0x0004)
#define TB376FC_AUDIO_TAP_FLAG_AW_ON        UINT16_C(0x0008)
#define TB376FC_AUDIO_TAP_FLAG_ZT_WRAP      UINT16_C(0x0010)
#define TB376FC_AUDIO_TAP_FLAG_UNDERRUN     UINT16_C(0x0020)
#define TB376FC_AUDIO_TAP_FLAG_PCM_REC      UINT16_C(0x0040)
#define TB376FC_AUDIO_TAP_FLAG_ABSORBED     UINT16_C(0x0080)
#define TB376FC_AUDIO_TAP_FLAG_OUTPOS_ADV   UINT16_C(0x0100)
#define TB376FC_AUDIO_TAP_FLAG_SLOT_SHIFT   UINT16_C(9)
#define TB376FC_AUDIO_TAP_FLAG_SLOT_MASK    UINT16_C(0x0E00)
#define TB376FC_AUDIO_TAP_FLAG_RING_WRAP    UINT16_C(0x1000)

/* Header summary flags (header +0x38) */
#define TB376FC_AUDIO_TAP_SUM_ACTIVE        UINT32_C(0x00000001)
#define TB376FC_AUDIO_TAP_SUM_PCM_FULL      UINT32_C(0x00000002)
#define TB376FC_AUDIO_TAP_SUM_TL_FULL       UINT32_C(0x00000004)
#define TB376FC_AUDIO_TAP_SUM_HW_MUTE       UINT32_C(0x00000008)
#define TB376FC_AUDIO_TAP_SUM_NOPAS         UINT32_C(0x00000010)
#define TB376FC_AUDIO_TAP_SUM_PCM_STARTED   UINT32_C(0x00000020)

/* Exact 16-byte per-period timeline record */
typedef struct Tb376fcAudioTapPeriodRec {
    uint32_t t_us;              /* +0x00: microseconds since startIO */
    uint8_t  comp_batch;        /* +0x04: ADSP completions observed in triggering poll (0..255) */
    uint8_t  in_flight;         /* +0x05: ADSP in_flight count BEFORE this period's submit (0..255) */
    int16_t  lead_frames;       /* +0x06: clamped (output_position - hwReadCursor) in frames */
    uint16_t period_rms_u16;    /* +0x08: true integer RMS (0..32768) of pre-ADSP TDM mono signal */
    uint16_t period_zero_samps; /* +0x0A: all-zero frame count (0..480) in raw CoreAudio period */
    uint16_t raw_peak_u16;      /* +0x0C: peak abs16 (0..32768) of raw CoreAudio period */
    uint16_t flags;             /* +0x0E: TB376FC_AUDIO_TAP_FLAG_* bitmask */
} Tb376fcAudioTapPeriodRec;

typedef struct Tb376fcAudioTap {
    uint32_t sid;
    uint32_t ring_frames;
    uint32_t safety_offset;
    uint32_t out_latency;
    uint32_t period_frames;
    uint64_t start_ticks;
    uint64_t ticks_per_frame;
    uint64_t last_outpos;
    uint32_t tl_count;
    uint32_t pcm_count;
    uint32_t pcm_start_us;
    uint32_t ca_first_nz_frame;
    uint32_t ca_first_outpos;
    uint32_t abs_count;
    uint32_t ufln_count;
    uint8_t  valid;
    uint8_t  active;
    uint8_t  pcm_started;
    uint8_t  hw_mute;
    uint8_t  nopas;
    uint8_t  reserved[3];
    Tb376fcAudioTapPeriodRec timeline[TB376FC_AUDIO_TAP_TIMELINE_CAP];
    int16_t  pcm8k[TB376FC_AUDIO_TAP_PCM_CAP_SAMPLES];
} Tb376fcAudioTap;

typedef struct Tb376fcAudioTapPullCursor {
    uint32_t active;
    uint32_t offset;
    uint32_t total_bytes;
    uint32_t chunks_emitted;
} Tb376fcAudioTapPullCursor;

/* ============================================================================
 * 2. Pure-Integer Utilities (0 FP/SIMD, 0 libc, 0 static tables)
 * ============================================================================ */
static inline void tb376fc_audio_tap_wr_le16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8u) & 0xffu);
}

static inline void tb376fc_audio_tap_wr_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8u) & 0xffu);
    p[2] = (uint8_t)((v >> 16u) & 0xffu);
    p[3] = (uint8_t)((v >> 24u) & 0xffu);
}

static inline uint32_t tb376fc_audio_tap_ticks_to_us(uint64_t delta_ticks, uint64_t ticks_per_frame) {
    const uint64_t tpf = (ticks_per_frame != 0ull) ? ticks_per_frame : UINT64_C(500);
    const uint64_t denom = tpf * UINT64_C(48);
    const uint64_t q = delta_ticks / denom;
    const uint64_t r = delta_ticks % denom;
    uint64_t us = 0ull;
    if (q >= UINT64_C(4294967)) {
        return UINT32_C(0xffffffff);
    }
    us = q * UINT64_C(1000) + (r * UINT64_C(1000)) / denom;
    return (us > UINT64_C(0xffffffff)) ? UINT32_C(0xffffffff) : (uint32_t)us;
}

static inline uint32_t tb376fc_audio_tap_isqrt64(uint64_t x) {
    uint64_t rem = x;
    uint64_t res = 0ull;
    uint64_t bit = UINT64_C(1) << 62u;
    while (bit > rem) {
        bit >>= 2u;
    }
    while (bit != 0ull) {
        if (rem >= res + bit) {
            rem -= res + bit;
            res = (res >> 1u) + bit;
        } else {
            res >>= 1u;
        }
        bit >>= 2u;
    }
    return (res > UINT64_C(0xffffffff)) ? UINT32_C(0xffffffff) : (uint32_t)res;
}

static inline uint32_t tb376fc_audio_tap_crc32_update(uint32_t crc, const uint8_t *data, uint32_t len) {
    uint32_t c = crc;
    uint32_t i = 0u;
    if (!data) return c;
    for (i = 0u; i < len; ++i) {
        uint32_t b = 0u;
        c ^= (uint32_t)data[i];
        for (b = 0u; b < 8u; ++b) {
            const uint32_t mask = (uint32_t)(0u - (c & 1u));
            c = (c >> 1u) ^ (UINT32_C(0xEDB88320) & mask);
        }
    }
    return c;
}

static inline int32_t tb376fc_audio_tap_tdm4_to_mono16(
    int32_t s0,
    int32_t s1,
    int32_t s2,
    int32_t s3) {
    /* Exact signed (s0 + s1 + s2 + s3) / (4 * 65536), arithmetic-safe without UB */
    const int64_t sum = (int64_t)s0 + (int64_t)s1 + (int64_t)s2 + (int64_t)s3;
    int32_t m = 0;
    if (sum >= 0) {
        m = (int32_t)((uint64_t)sum >> 18u);
    } else {
        const uint64_t mag = (uint64_t)(-(sum + 1)) + UINT64_C(1);
        m = -(int32_t)(mag >> 18u);
    }
    if (m > 32767) m = 32767;
    if (m < -32768) m = -32768;
    return m;
}

static inline uint32_t tb376fc_audio_tap_abs32_to_u16(int32_t s) {
    uint32_t mag32 = 0u;
    uint32_t mag16 = 0u;
    if (s == 0) return 0u;
    mag32 = (s < 0) ? (0u - (uint32_t)s) : (uint32_t)s;
    mag16 = mag32 >> 16u;
    return (mag16 == 0u) ? 1u : mag16;
}

/* ============================================================================
 * 3. Tap Capture Lifecycle (Begin / Record Period / Mark Wrap / Stop / Serialize)
 * ============================================================================ */
static inline void tb376fc_audio_tap_begin(
    Tb376fcAudioTap *tap,
    uint32_t sid,
    uint64_t start_ticks,
    uint64_t ticks_per_frame,
    uint32_t period_frames,
    uint32_t ring_frames,
    uint32_t safety_offset,
    uint32_t out_latency,
    uint8_t hw_mute,
    uint8_t nopas) {
    if (!tap) return;
    tap->sid = sid;
    tap->ring_frames = ring_frames;
    tap->safety_offset = safety_offset;
    tap->out_latency = out_latency;
    tap->period_frames = (period_frames != 0u) ? period_frames : UINT32_C(480);
    tap->start_ticks = start_ticks;
    tap->ticks_per_frame = (ticks_per_frame != 0ull) ? ticks_per_frame : UINT64_C(500);
    tap->last_outpos = 0ull;
    tap->tl_count = 0u;
    tap->pcm_count = 0u;
    tap->pcm_start_us = 0u;
    tap->ca_first_nz_frame = UINT32_C(0xffffffff);
    tap->ca_first_outpos = 0u;
    tap->abs_count = 0u;
    tap->ufln_count = 0u;
    tap->valid = 1u;
    tap->active = 1u;
    tap->pcm_started = 0u;
    tap->hw_mute = (hw_mute != 0u) ? 1u : 0u;
    tap->nopas = (nopas != 0u) ? 1u : 0u;
    tap->reserved[0] = 0u;
    tap->reserved[1] = 0u;
    tap->reserved[2] = 0u;
}

static inline void tb376fc_audio_tap_stop(Tb376fcAudioTap *tap) {
    if (!tap) return;
    tap->active = 0u;
    /* Keep valid=1 and all recorded data intact for post-playback 0x8C pull! */
}

static inline int tb376fc_audio_tap_needs_work(const Tb376fcAudioTap *tap) {
    if (!tap || tap->active == 0u) return 0;
    return (tap->tl_count < TB376FC_AUDIO_TAP_TIMELINE_CAP ||
            tap->pcm_count < TB376FC_AUDIO_TAP_PCM_CAP_SAMPLES) ? 1 : 0;
}

static inline void tb376fc_audio_tap_record_period(
    Tb376fcAudioTap *tap,
    const int32_t *tdm32,
    const int32_t *raw_s32,
    uint32_t period_frames,
    uint64_t now_ticks,
    uint32_t comp_batch,
    uint32_t in_flight,
    uint64_t outpos_frames,
    uint64_t read_cursor_after,
    int ca_nonzero,
    uint16_t base_flags,
    uint32_t total_absorbed,
    uint32_t total_underruns) {
    uint32_t t_us = 0u;
    uint32_t f = 0u;
    uint32_t zero_frames = 0u;
    uint32_t raw_peak16 = 0u;
    uint64_t tdm_sq_sum = 0ull;
    int dma_nz = 0;
    uint16_t rec_flags = base_flags;
    int need_tl = 0;
    int need_pcm = 0;

    if (!tap || tap->active == 0u || period_frames == 0u) return;

    tap->abs_count = total_absorbed;
    tap->ufln_count = total_underruns;

    need_tl = (tap->tl_count < TB376FC_AUDIO_TAP_TIMELINE_CAP) ? 1 : 0;
    if (tap->pcm_started == 0u && ca_nonzero != 0) {
        tap->pcm_started = 1u;
        if (now_ticks >= tap->start_ticks) {
            tap->pcm_start_us = tb376fc_audio_tap_ticks_to_us(
                now_ticks - tap->start_ticks, tap->ticks_per_frame);
        }
        if (tap->ca_first_nz_frame == UINT32_C(0xffffffff)) {
            const uint64_t read_start = (read_cursor_after >= (uint64_t)period_frames)
                ? (read_cursor_after - (uint64_t)period_frames) : 0ull;
            uint32_t first_off = 0u;
            if (raw_s32 != NULL) {
                for (f = 0u; f < period_frames; ++f) {
                    const uint32_t b = f * 4u;
                    if (raw_s32[b] != 0 || raw_s32[b + 1u] != 0 ||
                        raw_s32[b + 2u] != 0 || raw_s32[b + 3u] != 0) {
                        first_off = f;
                        break;
                    }
                }
            }
            {
                const uint64_t abs_f = read_start + (uint64_t)first_off;
                tap->ca_first_nz_frame = (abs_f > UINT64_C(0xfffffffe))
                    ? UINT32_C(0xfffffffe) : (uint32_t)abs_f;
                tap->ca_first_outpos = (outpos_frames > UINT64_C(0xffffffff))
                    ? UINT32_C(0xffffffff) : (uint32_t)outpos_frames;
            }
        }
    }
    need_pcm = (tap->pcm_started != 0u && tap->pcm_count < TB376FC_AUDIO_TAP_PCM_CAP_SAMPLES) ? 1 : 0;

    if (!need_tl && !need_pcm) {
        return;
    }

    if (now_ticks >= tap->start_ticks) {
        t_us = tb376fc_audio_tap_ticks_to_us(now_ticks - tap->start_ticks, tap->ticks_per_frame);
    }

    /* 1. Compute per-period timeline metrics when within first 256 periods (0..2.56s) */
    if (need_tl) {
        const int32_t *raw_src = (raw_s32 != NULL) ? raw_s32 : tdm32;
        for (f = 0u; f < period_frames; ++f) {
            const uint32_t b = f * 4u;
            if (raw_src != NULL) {
                const int32_t r0 = raw_src[b + 0u];
                const int32_t r1 = raw_src[b + 1u];
                const int32_t r2 = raw_src[b + 2u];
                const int32_t r3 = raw_src[b + 3u];
                if (r0 == 0 && r1 == 0 && r2 == 0 && r3 == 0) {
                    zero_frames += 1u;
                } else {
                    const uint32_t p0 = tb376fc_audio_tap_abs32_to_u16(r0);
                    const uint32_t p1 = tb376fc_audio_tap_abs32_to_u16(r1);
                    const uint32_t p2 = tb376fc_audio_tap_abs32_to_u16(r2);
                    const uint32_t p3 = tb376fc_audio_tap_abs32_to_u16(r3);
                    if (p0 > raw_peak16) raw_peak16 = p0;
                    if (p1 > raw_peak16) raw_peak16 = p1;
                    if (p2 > raw_peak16) raw_peak16 = p2;
                    if (p3 > raw_peak16) raw_peak16 = p3;
                }
            }
            if (tdm32 != NULL) {
                const int32_t d0 = tdm32[b + 0u];
                const int32_t d1 = tdm32[b + 1u];
                const int32_t d2 = tdm32[b + 2u];
                const int32_t d3 = tdm32[b + 3u];
                if (d0 != 0 || d1 != 0 || d2 != 0 || d3 != 0) {
                    const int32_t m = tb376fc_audio_tap_tdm4_to_mono16(d0, d1, d2, d3);
                    const int64_t m64 = (int64_t)m;
                    dma_nz = 1;
                    tdm_sq_sum += (uint64_t)(m64 * m64);
                }
            }
        }

        if (ca_nonzero != 0) rec_flags |= TB376FC_AUDIO_TAP_FLAG_CA_NZ;
        if (dma_nz != 0) rec_flags |= TB376FC_AUDIO_TAP_FLAG_DMA_NZ;
        if (need_pcm != 0) rec_flags |= TB376FC_AUDIO_TAP_FLAG_PCM_REC;
        if (outpos_frames > tap->last_outpos) {
            rec_flags |= TB376FC_AUDIO_TAP_FLAG_OUTPOS_ADV;
            tap->last_outpos = outpos_frames;
        }
        if (tap->ring_frames > 0u && (read_cursor_after % (uint64_t)tap->ring_frames) < (uint64_t)period_frames) {
            rec_flags |= TB376FC_AUDIO_TAP_FLAG_RING_WRAP;
        }

        {
            Tb376fcAudioTapPeriodRec *rec = &tap->timeline[tap->tl_count];
            const uint32_t rms = (period_frames > 0u)
                ? tb376fc_audio_tap_isqrt64(tdm_sq_sum / (uint64_t)period_frames) : 0u;
            int32_t lead_clamped = 0;
            if (outpos_frames > 0ull) {
                if (outpos_frames >= read_cursor_after) {
                    const uint64_t d = outpos_frames - read_cursor_after;
                    lead_clamped = (d > UINT64_C(32767)) ? 32767 : (int32_t)d;
                } else {
                    const uint64_t d = read_cursor_after - outpos_frames;
                    lead_clamped = (d >= UINT64_C(32768)) ? -32768 : -(int32_t)d;
                }
            }
            rec->t_us = t_us;
            rec->comp_batch = (comp_batch > 255u) ? UINT8_C(255) : (uint8_t)comp_batch;
            rec->in_flight = (in_flight > 255u) ? UINT8_C(255) : (uint8_t)in_flight;
            rec->lead_frames = (int16_t)lead_clamped;
            rec->period_rms_u16 = (rms > 65535u) ? UINT16_C(65535) : (uint16_t)rms;
            rec->period_zero_samps = (zero_frames > 65535u) ? UINT16_C(65535) : (uint16_t)zero_frames;
            rec->raw_peak_u16 = (raw_peak16 > 65535u) ? UINT16_C(65535) : (uint16_t)raw_peak16;
            rec->flags = rec_flags;
            tap->tl_count += 1u;
        }
    }

    /* 2. Decimate 48 kHz -> 8 kHz (6-sample boxcar anti-aliased mono int16) for 5.0 s */
    if (need_pcm) {
        const int32_t *pcm_src = (tdm32 != NULL) ? tdm32 : raw_s32;
        if (pcm_src != NULL) {
            const uint32_t dec_n = period_frames / TB376FC_AUDIO_TAP_DECIM_FACTOR;
            uint32_t k = 0u;
            for (k = 0u; k < dec_n && tap->pcm_count < TB376FC_AUDIO_TAP_PCM_CAP_SAMPLES; ++k) {
                int32_t acc = 0;
                uint32_t j = 0u;
                const uint32_t base_f = k * TB376FC_AUDIO_TAP_DECIM_FACTOR;
                for (j = 0u; j < TB376FC_AUDIO_TAP_DECIM_FACTOR; ++j) {
                    const uint32_t b = (base_f + j) * 4u;
                    acc += tb376fc_audio_tap_tdm4_to_mono16(
                        pcm_src[b + 0u], pcm_src[b + 1u], pcm_src[b + 2u], pcm_src[b + 3u]);
                }
                /* Exact integer rounding toward zero over 6 samples */
                {
                    int32_t avg = acc / (int32_t)TB376FC_AUDIO_TAP_DECIM_FACTOR;
                    if (avg > 32767) avg = 32767;
                    if (avg < -32768) avg = -32768;
                    tap->pcm8k[tap->pcm_count] = (int16_t)avg;
                    tap->pcm_count += 1u;
                }
            }
        }
    }
}

static inline void tb376fc_audio_tap_mark_last_wrap(Tb376fcAudioTap *tap) {
    if (!tap || tap->active == 0u || tap->tl_count == 0u) return;
    if (tap->tl_count <= TB376FC_AUDIO_TAP_TIMELINE_CAP) {
        tap->timeline[tap->tl_count - 1u].flags |= TB376FC_AUDIO_TAP_FLAG_ZT_WRAP;
    }
}

/*
 * Serializes the captured tap into out_buf (LE binary 'AUDT' v1 + CRC-32).
 * Returns total bytes written (64 + tl*16 + pcm*2), or 0 if invalid/empty/out_cap too small.
 */
static inline uint32_t tb376fc_audio_tap_serialize(
    const Tb376fcAudioTap *tap,
    uint8_t *out_buf,
    uint32_t out_cap) {
    uint32_t tl_n = 0u;
    uint32_t pcm_n = 0u;
    uint32_t total = 0u;
    uint32_t summary = 0u;
    uint32_t off = 0u;
    uint32_t i = 0u;
    uint32_t crc = UINT32_C(0xffffffff);

    if (!tap || !out_buf || tap->valid == 0u) return 0u;
    tl_n = (tap->tl_count > TB376FC_AUDIO_TAP_TIMELINE_CAP)
        ? TB376FC_AUDIO_TAP_TIMELINE_CAP : tap->tl_count;
    pcm_n = (tap->pcm_count > TB376FC_AUDIO_TAP_PCM_CAP_SAMPLES)
        ? TB376FC_AUDIO_TAP_PCM_CAP_SAMPLES : tap->pcm_count;
    if (tl_n == 0u && pcm_n == 0u) return 0u;

    total = TB376FC_AUDIO_TAP_HEADER_BYTES +
            tl_n * TB376FC_AUDIO_TAP_TIMELINE_REC_B +
            pcm_n * UINT32_C(2);
    if (total > out_cap || total > TB376FC_AUDIO_TAP_PULL_BUF_CAP) {
        return 0u;
    }

    if (tap->active != 0u) summary |= TB376FC_AUDIO_TAP_SUM_ACTIVE;
    if (pcm_n >= TB376FC_AUDIO_TAP_PCM_CAP_SAMPLES) summary |= TB376FC_AUDIO_TAP_SUM_PCM_FULL;
    if (tl_n >= TB376FC_AUDIO_TAP_TIMELINE_CAP) summary |= TB376FC_AUDIO_TAP_SUM_TL_FULL;
    if (tap->hw_mute != 0u) summary |= TB376FC_AUDIO_TAP_SUM_HW_MUTE;
    if (tap->nopas != 0u) summary |= TB376FC_AUDIO_TAP_SUM_NOPAS;
    if (tap->pcm_started != 0u) summary |= TB376FC_AUDIO_TAP_SUM_PCM_STARTED;
    summary |= (((tap->abs_count > 255u) ? 255u : tap->abs_count) << 8u);
    summary |= (((tap->ufln_count > 255u) ? 255u : tap->ufln_count) << 16u);

    tb376fc_audio_tap_wr_le32(out_buf + 0x00u, TB376FC_AUDIO_TAP_MAGIC_U32);
    tb376fc_audio_tap_wr_le16(out_buf + 0x04u, TB376FC_AUDIO_TAP_VERSION);
    tb376fc_audio_tap_wr_le16(out_buf + 0x06u, (uint16_t)TB376FC_AUDIO_TAP_HEADER_BYTES);
    tb376fc_audio_tap_wr_le32(out_buf + 0x08u, tap->sid);
    tb376fc_audio_tap_wr_le32(out_buf + 0x0Cu, TB376FC_AUDIO_TAP_PCM_RATE_HZ);
    tb376fc_audio_tap_wr_le32(out_buf + 0x10u, TB376FC_AUDIO_TAP_SRC_RATE_HZ);
    tb376fc_audio_tap_wr_le32(out_buf + 0x14u, tap->period_frames);
    tb376fc_audio_tap_wr_le32(out_buf + 0x18u, tap->ring_frames);
    tb376fc_audio_tap_wr_le32(out_buf + 0x1Cu, tap->safety_offset);
    tb376fc_audio_tap_wr_le32(out_buf + 0x20u, tap->out_latency);
    tb376fc_audio_tap_wr_le32(out_buf + 0x24u, tl_n);
    tb376fc_audio_tap_wr_le32(out_buf + 0x28u, pcm_n);
    tb376fc_audio_tap_wr_le32(out_buf + 0x2Cu, tap->pcm_start_us);
    tb376fc_audio_tap_wr_le32(out_buf + 0x30u, tap->ca_first_nz_frame);
    tb376fc_audio_tap_wr_le32(out_buf + 0x34u, tap->ca_first_outpos);
    tb376fc_audio_tap_wr_le32(out_buf + 0x38u, summary);
    tb376fc_audio_tap_wr_le32(out_buf + 0x3Cu, 0u); /* filled with CRC-32 below */

    off = TB376FC_AUDIO_TAP_HEADER_BYTES;
    for (i = 0u; i < tl_n; ++i) {
        const Tb376fcAudioTapPeriodRec *r = &tap->timeline[i];
        tb376fc_audio_tap_wr_le32(out_buf + off + 0x00u, r->t_us);
        out_buf[off + 0x04u] = r->comp_batch;
        out_buf[off + 0x05u] = r->in_flight;
        tb376fc_audio_tap_wr_le16(out_buf + off + 0x06u, (uint16_t)r->lead_frames);
        tb376fc_audio_tap_wr_le16(out_buf + off + 0x08u, r->period_rms_u16);
        tb376fc_audio_tap_wr_le16(out_buf + off + 0x0Au, r->period_zero_samps);
        tb376fc_audio_tap_wr_le16(out_buf + off + 0x0Cu, r->raw_peak_u16);
        tb376fc_audio_tap_wr_le16(out_buf + off + 0x0Eu, r->flags);
        off += TB376FC_AUDIO_TAP_TIMELINE_REC_B;
    }
    for (i = 0u; i < pcm_n; ++i) {
        tb376fc_audio_tap_wr_le16(out_buf + off, (uint16_t)tap->pcm8k[i]);
        off += 2u;
    }

    crc = tb376fc_audio_tap_crc32_update(crc, out_buf, 0x3Cu);
    crc = tb376fc_audio_tap_crc32_update(crc, out_buf + TB376FC_AUDIO_TAP_HEADER_BYTES,
                                         total - TB376FC_AUDIO_TAP_HEADER_BYTES);
    tb376fc_audio_tap_wr_le32(out_buf + 0x3Cu, crc ^ UINT32_C(0xffffffff));
    return total;
}

/* ============================================================================
 * 4. USB DebugLog CMD_AUDIO_TAP_PULL (0x8C, magic "AUDT", reply "OKAU"/"NOAU")
 * ============================================================================ */
static inline int tb376fc_audio_tap_pull_is_valid_req(const uint8_t *payload, uint16_t payload_len) {
    if (!payload || payload_len != 4u) {
        return 0;
    }
    return (payload[0] == (uint8_t)'A' &&
            payload[1] == (uint8_t)'U' &&
            payload[2] == (uint8_t)'D' &&
            payload[3] == (uint8_t)'T') ? 1 : 0;
}

static inline void tb376fc_audio_tap_pull_encode_reply(
    uint32_t total_bytes,
    uint8_t out_reply[8],
    uint8_t *out_is_error) {
    if (!out_reply) return;
    if (total_bytes > 0u && total_bytes <= TB376FC_AUDIO_TAP_PULL_BUF_CAP) {
        out_reply[0] = (uint8_t)'O';
        out_reply[1] = (uint8_t)'K';
        out_reply[2] = (uint8_t)'A';
        out_reply[3] = (uint8_t)'U';
        out_reply[4] = (uint8_t)(total_bytes & 0xffu);
        out_reply[5] = (uint8_t)((total_bytes >> 8u) & 0xffu);
        out_reply[6] = (uint8_t)((total_bytes >> 16u) & 0xffu);
        out_reply[7] = (uint8_t)((total_bytes >> 24u) & 0xffu);
        if (out_is_error) *out_is_error = 0u;
    } else {
        out_reply[0] = (uint8_t)'N';
        out_reply[1] = (uint8_t)'O';
        out_reply[2] = (uint8_t)'A';
        out_reply[3] = (uint8_t)'U';
        out_reply[4] = 0u;
        out_reply[5] = 0u;
        out_reply[6] = 0u;
        out_reply[7] = 0u;
        if (out_is_error) *out_is_error = 1u;
    }
}

static inline void tb376fc_audio_tap_pull_begin(
    Tb376fcAudioTapPullCursor *cur,
    uint32_t total_bytes) {
    if (!cur) return;
    cur->offset = 0u;
    cur->chunks_emitted = 0u;
    if (total_bytes > 0u && total_bytes <= TB376FC_AUDIO_TAP_PULL_BUF_CAP) {
        cur->total_bytes = total_bytes;
        cur->active = 1u;
    } else {
        cur->total_bytes = 0u;
        cur->active = 0u;
    }
}

static inline int tb376fc_audio_tap_pull_next_chunk(
    Tb376fcAudioTapPullCursor *cur,
    const uint8_t *src_buf,
    uint32_t usbdbg_hdr_bytes,
    uint8_t *out_chunk,
    uint32_t out_chunk_cap,
    uint32_t *out_payload_len,
    uint8_t *out_flags) {
    uint32_t rem = 0u;
    uint32_t max_take = TB376FC_USBDBG_AUD_PULL_MAX_DATA;
    uint32_t take = 0u;
    uint32_t i = 0u;
    int is_last = 0;

    if (out_payload_len) *out_payload_len = 0u;
    if (out_flags) *out_flags = 0u;
    if (!cur || !src_buf || !out_chunk || out_chunk_cap < 5u) {
        return 0;
    }
    if (cur->active == 0u || cur->offset >= cur->total_bytes ||
        cur->total_bytes > TB376FC_AUDIO_TAP_PULL_BUF_CAP) {
        cur->active = 0u;
        return 0;
    }

    if (out_chunk_cap - 4u < max_take) {
        max_take = out_chunk_cap - 4u;
    }
    rem = cur->total_bytes - cur->offset;
    take = (rem > max_take) ? max_take : rem;

    /* Avoid exact 512-byte USB Bulk HS MPS multiple so every frame terminates cleanly without ZLP */
    if (((usbdbg_hdr_bytes + 4u + take) & 511u) == 0u && take > 1u) {
        take -= 1u;
    }

    out_chunk[0] = (uint8_t)(cur->offset & 0xffu);
    out_chunk[1] = (uint8_t)((cur->offset >> 8u) & 0xffu);
    out_chunk[2] = (uint8_t)((cur->offset >> 16u) & 0xffu);
    out_chunk[3] = (uint8_t)((cur->offset >> 24u) & 0xffu);
    for (i = 0u; i < take; ++i) {
        out_chunk[4u + i] = src_buf[cur->offset + i];
    }

    cur->offset += take;
    cur->chunks_emitted += 1u;
    is_last = (cur->offset >= cur->total_bytes) ? 1 : 0;
    if (is_last) {
        cur->active = 0u;
    }
    if (out_payload_len) *out_payload_len = 4u + take;
    if (out_flags) *out_flags = is_last ? TB376FC_USBDBG_AUD_PULL_FLAG_LAST : 0u;
    return 1;
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* TB376FC_AUDIO_TAP_H */
