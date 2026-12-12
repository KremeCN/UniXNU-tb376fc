/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Pure-Integer Freestanding 4-Speaker Orientation-Aware TDM Matrix
 *
 * Physical TB376FC AW88461 TDM-4 wiring (verified from running.dts & aw882xx_acf.bin):
 *   slot 0 (0x34, GPIO 38)  = left-up    (+X, +Y) in default LandscapeLeft (display-rotation=270)
 *   slot 1 (0x36, GPIO 128) = left-down  (-X, +Y) in default LandscapeLeft
 *   slot 2 (0x35, GPIO 175) = right-up   (+X, -Y) in default LandscapeLeft
 *   slot 3 (0x37, GPIO 15)  = right-down (-X, -Y) in default LandscapeLeft
 *
 * Live iPadOS 24A446 silicon proof (live-gpu3-v5-silent.log L1655: ch=43107/43116/0/0) showed
 * VirtualAudio writes 2-ch stereo [L, R, 0, 0] into the 4-ch S32_LE ring. Without this matrix,
 * slots 2 & 3 (both right-edge speakers) stay 100% silent while slot 0/1 play L/R on the left edge.
 *
 * Orientation enum matches TB376FC_IMU_ORIENT_* / TB376FC_HID2_ORIENT_* (1:1):
 *   2 = Portrait            (90 deg CW  from LandscapeLeft): stereo [R, L, R, L], quad [FR, FL, RR, RL]
 *   3 = PortraitUpsideDown  (90 deg CCW from LandscapeLeft): stereo [L, R, L, R], quad [RL, RR, FL, FR]
 *   4 = LandscapeLeft       (default upright TB376FC)      : stereo [L, L, R, R], quad [FL, RL, FR, RR]
 *   5 = LandscapeRight      (180 deg inverted landscape)   : stereo [R, R, L, L], quad [RR, FR, RL, FL]
 *   1/6/7 (Ambiguous / FaceUp / FaceDown): hold last planar orientation (default LandscapeLeft).
 *
 * Strictly freestanding ISO C11 / C++17, -mgeneral-regs-only, 0 FP/SIMD, 0 libc, 0 static __DATA.
 */
#ifndef TB376FC_AUDIO_MATRIX_H
#define TB376FC_AUDIO_MATRIX_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Exact match to TB376FC_IMU_ORIENT_* */
#define TB376FC_AUDIO_ORI_AMBIGUOUS            UINT8_C(1)
#define TB376FC_AUDIO_ORI_PORTRAIT             UINT8_C(2)
#define TB376FC_AUDIO_ORI_PORTRAIT_UPSIDE_DOWN UINT8_C(3)
#define TB376FC_AUDIO_ORI_LANDSCAPE_LEFT       UINT8_C(4)
#define TB376FC_AUDIO_ORI_LANDSCAPE_RIGHT      UINT8_C(5)
#define TB376FC_AUDIO_ORI_FACE_UP              UINT8_C(6)
#define TB376FC_AUDIO_ORI_FACE_DOWN            UINT8_C(7)

/* Active TDM matrix operating mode */
#define TB376FC_AUDIO_MAT_BYPASS               UINT8_C(0) /* tb376fc-audio-4sp=0: raw 1:1 passthrough */
#define TB376FC_AUDIO_MAT_STEREO_4SP           UINT8_C(1) /* Stereo [L, R, 0, 0] -> all 4 speakers */
#define TB376FC_AUDIO_MAT_QUAD_4SP             UINT8_C(2) /* Quad [FL, FR, RL, RR] -> rotated 4 speakers */

/* Smooth 20 ms Q15 crossfade @ 48 kHz on orientation rotation (zero clicks) */
#define TB376FC_AUDIO_MAT_XFADE_FRAMES         UINT16_C(960)

typedef struct Tb376fcAudioMatrixState {
    uint8_t  enabled;         /* 1 = active (default), 0 = raw passthrough (tb376fc-audio-4sp=0) */
    uint8_t  stream_mode;     /* TB376FC_AUDIO_MAT_BYPASS / STEREO_4SP / QUAD_4SP */
    uint8_t  cur_orient;      /* Active planar orientation: 2=P, 3=PUD, 4=LL, 5=LR */
    uint8_t  prev_orient;     /* Previous planar orientation during crossfade */
    uint16_t xfade_rem;       /* Remaining crossfade frames (0..xfade_total) */
    uint16_t xfade_total;     /* Total crossfade frames (default 960 = 20 ms) */
    uint8_t  seen_quad_nz;    /* Latched 1 once non-zero ch2 or ch3 seen in current stream */
    uint8_t  reserved_pad[3];
    uint32_t orient_switches; /* Number of planar orientation transitions in current stream */
} Tb376fcAudioMatrixState;

static inline uint8_t tb376fc_audio_matrix_planar_orient(
    uint32_t raw_orient,
    uint8_t fallback_planar) {
    if (raw_orient >= (uint32_t)TB376FC_AUDIO_ORI_PORTRAIT &&
        raw_orient <= (uint32_t)TB376FC_AUDIO_ORI_LANDSCAPE_RIGHT) {
        return (uint8_t)raw_orient;
    }
    if (fallback_planar >= TB376FC_AUDIO_ORI_PORTRAIT &&
        fallback_planar <= TB376FC_AUDIO_ORI_LANDSCAPE_RIGHT) {
        return fallback_planar;
    }
    return TB376FC_AUDIO_ORI_LANDSCAPE_LEFT;
}

static inline void tb376fc_audio_matrix_slot_map(
    uint8_t planar_orient,
    uint8_t is_quad,
    uint8_t out_src_idx[4]) {
    if (is_quad == 0u) {
        /* Stereo input [0=L, 1=R] -> TDM [slot0=L-up, slot1=L-down, slot2=R-up, slot3=R-down] */
        switch (planar_orient) {
            case TB376FC_AUDIO_ORI_LANDSCAPE_RIGHT:
                out_src_idx[0] = 1u; out_src_idx[1] = 1u; out_src_idx[2] = 0u; out_src_idx[3] = 0u;
                break;
            case TB376FC_AUDIO_ORI_PORTRAIT:
                out_src_idx[0] = 1u; out_src_idx[1] = 0u; out_src_idx[2] = 1u; out_src_idx[3] = 0u;
                break;
            case TB376FC_AUDIO_ORI_PORTRAIT_UPSIDE_DOWN:
                out_src_idx[0] = 0u; out_src_idx[1] = 1u; out_src_idx[2] = 0u; out_src_idx[3] = 1u;
                break;
            case TB376FC_AUDIO_ORI_LANDSCAPE_LEFT:
            default:
                out_src_idx[0] = 0u; out_src_idx[1] = 0u; out_src_idx[2] = 1u; out_src_idx[3] = 1u;
                break;
        }
    } else {
        /* Quad input [0=FL, 1=FR, 2=RL, 3=RR] -> TDM [slot0=L-up, slot1=L-down, slot2=R-up, slot3=R-down] */
        switch (planar_orient) {
            case TB376FC_AUDIO_ORI_LANDSCAPE_RIGHT:
                out_src_idx[0] = 3u; out_src_idx[1] = 1u; out_src_idx[2] = 2u; out_src_idx[3] = 0u;
                break;
            case TB376FC_AUDIO_ORI_PORTRAIT:
                out_src_idx[0] = 1u; out_src_idx[1] = 0u; out_src_idx[2] = 3u; out_src_idx[3] = 2u;
                break;
            case TB376FC_AUDIO_ORI_PORTRAIT_UPSIDE_DOWN:
                out_src_idx[0] = 2u; out_src_idx[1] = 3u; out_src_idx[2] = 0u; out_src_idx[3] = 1u;
                break;
            case TB376FC_AUDIO_ORI_LANDSCAPE_LEFT:
            default:
                out_src_idx[0] = 0u; out_src_idx[1] = 2u; out_src_idx[2] = 1u; out_src_idx[3] = 3u;
                break;
        }
    }
}

static inline void tb376fc_audio_matrix_reset_stream(
    Tb376fcAudioMatrixState *st,
    uint8_t enabled,
    uint32_t cur_raw_orient,
    uint16_t xfade_frames) {
    if (!st) return;
    const uint8_t ori = tb376fc_audio_matrix_planar_orient(cur_raw_orient, st->cur_orient);
    st->enabled = (enabled != 0u) ? 1u : 0u;
    st->stream_mode = st->enabled ? TB376FC_AUDIO_MAT_STEREO_4SP : TB376FC_AUDIO_MAT_BYPASS;
    st->cur_orient = ori;
    st->prev_orient = ori;
    st->xfade_rem = 0u;
    st->xfade_total = (xfade_frames > 0u) ? xfade_frames : TB376FC_AUDIO_MAT_XFADE_FRAMES;
    st->seen_quad_nz = 0u;
    st->reserved_pad[0] = 0u;
    st->reserved_pad[1] = 0u;
    st->reserved_pad[2] = 0u;
    st->orient_switches = 0u;
}

static inline void tb376fc_audio_matrix_init(
    Tb376fcAudioMatrixState *st,
    uint8_t enabled,
    uint32_t init_raw_orient) {
    if (!st) return;
    st->cur_orient = TB376FC_AUDIO_ORI_LANDSCAPE_LEFT;
    tb376fc_audio_matrix_reset_stream(st, enabled, init_raw_orient, TB376FC_AUDIO_MAT_XFADE_FRAMES);
}

/* Compact telemetry code for [tb376fc-audio-qa] `m=%u`:
 *   0  = bypass (tb376fc-audio-4sp=0)
 *   12/13/14/15 = stereo-4sp + Portrait/PortraitUD/LandscapeLeft/LandscapeRight
 *   22/23/24/25 = quad-4sp   + Portrait/PortraitUD/LandscapeLeft/LandscapeRight */
static inline uint8_t tb376fc_audio_matrix_qa_code(const Tb376fcAudioMatrixState *st) {
    if (!st || st->enabled == 0u || st->stream_mode == TB376FC_AUDIO_MAT_BYPASS) {
        return 0u;
    }
    return (uint8_t)((st->stream_mode * 10u) + st->cur_orient);
}

static inline int32_t tb376fc_audio_matrix_blend_q15(
    int32_t s_old,
    int32_t s_new,
    uint32_t w_old_q15,
    uint32_t w_new_q15) {
    if (s_old == s_new) return s_new;
    const int64_t mix = (int64_t)s_old * (int64_t)w_old_q15 +
                        (int64_t)s_new * (int64_t)w_new_q15;
    int64_t res;
    if (mix >= 0) {
        res = (int64_t)((uint64_t)mix >> 15u);
    } else {
        const uint64_t mag = (uint64_t)(-(mix + 1)) + 1ull;
        res = -(int64_t)(mag >> 15u);
    }
    if (res > INT32_MAX) return INT32_MAX;
    if (res < INT32_MIN) return INT32_MIN;
    return (int32_t)res;
}

/* Apply orientation-aware 4-speaker TDM routing in-place on post-limiter Q31 `tdm32[frames * 4]`.
 * `raw_s32` (optional pre-volume CoreAudio S32_LE buffer) is used for latch-safe stereo vs 4-ch
 * detection even while DSP gain is muted/low. */
static inline void tb376fc_audio_matrix_apply_tdm32(
    Tb376fcAudioMatrixState *st,
    int32_t *tdm32,
    const int32_t *raw_s32,
    uint32_t frames,
    uint32_t raw_orient,
    int is_pre_expanded_stereo) {
    if (!st || !tdm32 || frames == 0u) return;
    if (st->enabled == 0u) {
        st->stream_mode = TB376FC_AUDIO_MAT_BYPASS;
        return;
    }

    if (is_pre_expanded_stereo == 0 && st->seen_quad_nz == 0u) {
        const int32_t *probe = raw_s32 ? raw_s32 : tdm32;
        for (uint32_t f = 0u; f < frames; ++f) {
            const uint32_t base = f * 4u;
            if (probe[base + 2u] != 0 || probe[base + 3u] != 0) {
                st->seen_quad_nz = 1u;
                break;
            }
        }
    }

    const uint8_t is_quad = (is_pre_expanded_stereo == 0 && st->seen_quad_nz != 0u) ? 1u : 0u;
    st->stream_mode = is_quad ? TB376FC_AUDIO_MAT_QUAD_4SP : TB376FC_AUDIO_MAT_STEREO_4SP;

    const uint8_t target_ori = tb376fc_audio_matrix_planar_orient(raw_orient, st->cur_orient);
    if (target_ori != st->cur_orient) {
        if (st->cur_orient >= TB376FC_AUDIO_ORI_PORTRAIT &&
            st->cur_orient <= TB376FC_AUDIO_ORI_LANDSCAPE_RIGHT) {
            st->prev_orient = st->cur_orient;
            st->cur_orient = target_ori;
            st->xfade_rem = (st->xfade_total > 0u) ? st->xfade_total : TB376FC_AUDIO_MAT_XFADE_FRAMES;
            st->orient_switches += 1u;
        } else {
            st->cur_orient = target_ori;
            st->prev_orient = target_ori;
            st->xfade_rem = 0u;
        }
    }

    uint8_t new_map[4] = { 0u, 0u, 1u, 1u };
    uint8_t old_map[4] = { 0u, 0u, 1u, 1u };
    tb376fc_audio_matrix_slot_map(st->cur_orient, is_quad, new_map);
    if (st->xfade_rem > 0u) {
        tb376fc_audio_matrix_slot_map(st->prev_orient, is_quad, old_map);
    }

    const uint32_t xtot = (st->xfade_total > 0u) ? (uint32_t)st->xfade_total : (uint32_t)TB376FC_AUDIO_MAT_XFADE_FRAMES;
    for (uint32_t f = 0u; f < frames; ++f) {
        const uint32_t base = f * 4u;
        int32_t in4[4];
        if (is_pre_expanded_stereo != 0) {
            /* Pre-expanded STEREO_* format from AudioDsp has [L, L, R, R] */
            in4[0] = tdm32[base + 0u];
            in4[1] = tdm32[base + 2u];
            in4[2] = 0;
            in4[3] = 0;
        } else {
            in4[0] = tdm32[base + 0u];
            in4[1] = tdm32[base + 1u];
            in4[2] = tdm32[base + 2u];
            in4[3] = tdm32[base + 3u];
        }

        if (st->xfade_rem == 0u) {
            tdm32[base + 0u] = in4[new_map[0]];
            tdm32[base + 1u] = in4[new_map[1]];
            tdm32[base + 2u] = in4[new_map[2]];
            tdm32[base + 3u] = in4[new_map[3]];
        } else {
            const uint32_t w_old = (uint32_t)(((uint64_t)st->xfade_rem * 32768ull) / (uint64_t)xtot);
            const uint32_t w_new = 32768u - w_old;
            tdm32[base + 0u] = tb376fc_audio_matrix_blend_q15(in4[old_map[0]], in4[new_map[0]], w_old, w_new);
            tdm32[base + 1u] = tb376fc_audio_matrix_blend_q15(in4[old_map[1]], in4[new_map[1]], w_old, w_new);
            tdm32[base + 2u] = tb376fc_audio_matrix_blend_q15(in4[old_map[2]], in4[new_map[2]], w_old, w_new);
            tdm32[base + 3u] = tb376fc_audio_matrix_blend_q15(in4[old_map[3]], in4[new_map[3]], w_old, w_new);
            st->xfade_rem -= 1u;
        }
    }
}

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_AUDIO_MATRIX_H */
