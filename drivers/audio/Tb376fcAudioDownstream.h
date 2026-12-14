/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP)
 * iPadOS 27.0.1 (24A446, xnu-12377.121.6, arm64e)
 *
 * Downstream Audio Lifecycle & Diagnostics Header
 *
 * Addresses the 100%-bisected downstream startup stutter/speedup path (strictly
 * downstream of dstTdm32 -> dmaBuf -> ADSP SPF -> TDM_SINK -> Quad AW88461):
 *   1. ADSP SPF per-stream quiesce (WR_SH_MEM_EP_EOS -> GRAPH_STOP -> GRAPH_FLUSH)
 *      and clean resume (SET_CFG -> GRAPH_PREPARE -> GRAPH_START -> WR_MEDIA_FMT)
 *      eliminating 20,000+ idle 1 ms TDM underruns between boot/streams.
 *   2. Exact DONE_V2 status error & FIFO token-order verification across all RX paths.
 *   3. Extended p256..p512 (2.56..5.12 s) pump timing window & non-blocking RO
 *      AW88461 SYSST (0x01) / SYSINT (0x02) health capture.
 *
 * Freestanding ISO C11 + C++17 header: 0 libc, 0 FP/SIMD, 0 dc zva, 0 static __DATA.
 */
#ifndef TB376FC_AUDIO_DOWNSTREAM_H
#define TB376FC_AUDIO_DOWNSTREAM_H

#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* Verified in stock Android libar-gsl.so:0x37114..0x371a8 & 0x226a4..0x22778 */
#define TB376FC_AUDIO_DATA_CMD_WR_SH_MEM_EP_EOS    UINT32_C(0x04001002)
#define TB376FC_AUDIO_WR_EOS_POLICY_LAST           UINT32_C(1)
#define TB376FC_AUDIO_DATA_RSP_WR_EOS_RENDERED     UINT32_C(0x05001001)

#define TB376FC_AUDIO_SPF_TOK_FIFO_CAP             UINT32_C(16)
#define TB376FC_AUDIO_WIN_START_PERIOD             UINT32_C(256)
#define TB376FC_AUDIO_WIN_END_PERIOD               UINT32_C(512)
#define TB376FC_AUDIO_AW_POLL_1S_PERIOD            UINT32_C(100)
#define TB376FC_AUDIO_AW_POLL_4S_PERIOD            UINT32_C(400)
#define TB376FC_AUDIO_DT_STALL_THRESH_US           UINT32_C(20000)

#define TB376FC_AUDIO_OBS_SAMPLE_AW_1S             UINT32_C(1u << 0)
#define TB376FC_AUDIO_OBS_SAMPLE_AW_4S             UINT32_C(1u << 1)
#define TB376FC_AUDIO_OBS_EMIT_5S                  UINT32_C(1u << 2)

#define TB376FC_AUDIO_AW_SLOT_1S                   UINT32_C(0)
#define TB376FC_AUDIO_AW_SLOT_4S                   UINT32_C(1)
#define TB376FC_AUDIO_AW_SLOT_STOP                 UINT32_C(2)

typedef struct Tb376fcAudioSpfDiag {
    uint32_t tok_fifo[TB376FC_AUDIO_SPF_TOK_FIFO_CAP];
    uint32_t tok_head;
    uint32_t tok_count;
    uint32_t done_count;
    uint32_t done_err_count;
    uint32_t done_last_err;
    uint32_t done_ooo_count;
    uint32_t done_last_ooo_tok;
    uint32_t eos_rendered_count;
    int32_t eos_rc;
    int32_t stop_rc;
    int32_t flush_rc;
    int32_t setcfg_rc;
    int32_t prep_rc;
    int32_t start_rc;
    int32_t mf_rc;
    uint32_t stop_status;
    uint32_t flush_status;
    uint32_t prep_status;
    uint32_t start_status;
    uint32_t mf_status;
    uint32_t stream_cycles;
    uint32_t graph_quiesced; /* 0=running, 1=2-SG stopped+flushed, 2=SG_PLAYBACK stopped+flushed */
} Tb376fcAudioSpfDiag;

typedef struct Tb376fcAudioDownstreamWin {
    uint32_t sid;
    uint32_t total_periods;
    uint32_t p256_periods;
    uint32_t p256_max_dt_us;
    uint32_t p256_max_batch;
    uint32_t p256_min_in_flight;
    uint32_t p256_dt_gt20ms;
    uint64_t last_period_ticks;
    uint64_t ticks_per_frame;
    uint16_t aw_sysst_1s;
    uint16_t aw_sysint_1s;
    uint16_t aw_sysst_4s;
    uint16_t aw_sysint_4s;
    uint16_t aw_sysst_stop;
    uint16_t aw_sysint_stop;
    uint8_t active;
    uint8_t aw_sampled_1s;
    uint8_t aw_sampled_4s;
    uint8_t aw_sampled_stop;
    uint8_t logged_2s;
    uint8_t logged_5s;
    uint8_t reserved[2];
} Tb376fcAudioDownstreamWin;

static inline void tb376fc_audio_spf_diag_init(Tb376fcAudioSpfDiag *d) {
    uint32_t i;
    if (!d) return;
    for (i = 0u; i < TB376FC_AUDIO_SPF_TOK_FIFO_CAP; ++i) {
        d->tok_fifo[i] = 0u;
    }
    d->tok_head = 0u;
    d->tok_count = 0u;
    d->done_count = 0u;
    d->done_err_count = 0u;
    d->done_last_err = 0u;
    d->done_ooo_count = 0u;
    d->done_last_ooo_tok = 0u;
    d->eos_rendered_count = 0u;
    d->eos_rc = 0;
    d->stop_rc = 0;
    d->flush_rc = 0;
    d->setcfg_rc = 0;
    d->prep_rc = 0;
    d->start_rc = 0;
    d->mf_rc = 0;
    d->stop_status = 0u;
    d->flush_status = 0u;
    d->prep_status = 0u;
    d->start_status = 0u;
    d->mf_status = 0u;
    d->stream_cycles = 0u;
    d->graph_quiesced = 0u;
}

static inline void tb376fc_audio_spf_diag_clear_fifo(Tb376fcAudioSpfDiag *d) {
    uint32_t i;
    if (!d) return;
    for (i = 0u; i < TB376FC_AUDIO_SPF_TOK_FIFO_CAP; ++i) {
        d->tok_fifo[i] = 0u;
    }
    d->tok_head = 0u;
    d->tok_count = 0u;
}

static inline void tb376fc_audio_spf_diag_reset_stream(Tb376fcAudioSpfDiag *d) {
    if (!d) return;
    tb376fc_audio_spf_diag_clear_fifo(d);
    d->done_count = 0u;
    d->done_err_count = 0u;
    d->done_last_err = 0u;
    d->done_ooo_count = 0u;
    d->done_last_ooo_tok = 0u;
}

static inline void tb376fc_audio_spf_diag_note_submit(Tb376fcAudioSpfDiag *d, uint32_t tok) {
    uint32_t tail;
    if (!d) return;
    if (d->tok_count >= TB376FC_AUDIO_SPF_TOK_FIFO_CAP) {
        /* Evict oldest entry cleanly if caller submits > 16 uncompleted periods */
        d->tok_head = (d->tok_head + 1u) % TB376FC_AUDIO_SPF_TOK_FIFO_CAP;
        d->tok_count -= 1u;
    }
    tail = (d->tok_head + d->tok_count) % TB376FC_AUDIO_SPF_TOK_FIFO_CAP;
    d->tok_fifo[tail] = tok;
    d->tok_count += 1u;
}

static inline void tb376fc_audio_spf_diag_note_done(
    Tb376fcAudioSpfDiag *d,
    uint32_t tok,
    uint32_t status) {
    uint32_t i;
    uint32_t found = TB376FC_AUDIO_SPF_TOK_FIFO_CAP;
    if (!d) return;
    d->done_count += 1u;
    if (status != 0u) {
        d->done_err_count += 1u;
        d->done_last_err = status;
    }
    if (d->tok_count > 0u && d->tok_fifo[d->tok_head] == tok) {
        d->tok_head = (d->tok_head + 1u) % TB376FC_AUDIO_SPF_TOK_FIFO_CAP;
        d->tok_count -= 1u;
        return;
    }
    /* Out-of-order or untracked DONE_V2 token */
    d->done_ooo_count += 1u;
    d->done_last_ooo_tok = tok;
    for (i = 0u; i < d->tok_count; ++i) {
        const uint32_t idx = (d->tok_head + i) % TB376FC_AUDIO_SPF_TOK_FIFO_CAP;
        if (d->tok_fifo[idx] == tok) {
            found = i;
            break;
        }
    }
    if (found < d->tok_count) {
        /* Remove matched entry while preserving relative order of remaining tokens */
        for (i = found; i + 1u < d->tok_count; ++i) {
            const uint32_t cur = (d->tok_head + i) % TB376FC_AUDIO_SPF_TOK_FIFO_CAP;
            const uint32_t nxt = (d->tok_head + i + 1u) % TB376FC_AUDIO_SPF_TOK_FIFO_CAP;
            d->tok_fifo[cur] = d->tok_fifo[nxt];
        }
        d->tok_count -= 1u;
    }
}

static inline uint32_t tb376fc_audio_st4_ticks_to_us(uint64_t dt_ticks, uint64_t ticks_per_frame) {
    /* 48 kHz: 48 frames == 1000 us => us = dt_ticks * 1000 / (ticks_per_frame * 48) */
    const uint64_t tpf = (ticks_per_frame > 0ull) ? ticks_per_frame : UINT64_C(500);
    const uint64_t denom = tpf * UINT64_C(48);
    if (dt_ticks > (UINT64_MAX / UINT64_C(1000))) {
        const uint64_t q = dt_ticks / denom;
        const uint64_t us = q * UINT64_C(1000);
        return (us > UINT32_MAX) ? UINT32_MAX : (uint32_t)us;
    }
    {
        const uint64_t us = (dt_ticks * UINT64_C(1000)) / denom;
        return (us > UINT32_MAX) ? UINT32_MAX : (uint32_t)us;
    }
}

static inline void tb376fc_audio_st4_win_begin(
    Tb376fcAudioDownstreamWin *w,
    uint32_t sid,
    uint64_t ticks_per_frame) {
    if (!w) return;
    w->sid = sid;
    w->total_periods = 0u;
    w->p256_periods = 0u;
    w->p256_max_dt_us = 0u;
    w->p256_max_batch = 0u;
    w->p256_min_in_flight = 0xffu;
    w->p256_dt_gt20ms = 0u;
    w->last_period_ticks = 0ull;
    w->ticks_per_frame = (ticks_per_frame > 0ull) ? ticks_per_frame : UINT64_C(500);
    w->aw_sysst_1s = 0u;
    w->aw_sysint_1s = 0u;
    w->aw_sysst_4s = 0u;
    w->aw_sysint_4s = 0u;
    w->aw_sysst_stop = 0u;
    w->aw_sysint_stop = 0u;
    w->active = 1u;
    w->aw_sampled_1s = 0u;
    w->aw_sampled_4s = 0u;
    w->aw_sampled_stop = 0u;
    w->logged_2s = 0u;
    w->logged_5s = 0u;
    w->reserved[0] = 0u;
    w->reserved[1] = 0u;
}

static inline uint32_t tb376fc_audio_st4_win_observe_period(
    Tb376fcAudioDownstreamWin *w,
    uint64_t now_ticks,
    uint32_t comp_batch,
    uint32_t in_flight) {
    uint32_t actions = 0u;
    uint32_t idx;
    uint32_t dt_us = 0u;
    if (!w || w->active == 0u) return 0u;

    idx = w->total_periods;
    if (w->last_period_ticks != 0ull && now_ticks >= w->last_period_ticks) {
        dt_us = tb376fc_audio_st4_ticks_to_us(now_ticks - w->last_period_ticks, w->ticks_per_frame);
    }
    w->last_period_ticks = now_ticks;
    w->total_periods = idx + 1u;

    if (idx >= TB376FC_AUDIO_WIN_START_PERIOD && idx < TB376FC_AUDIO_WIN_END_PERIOD) {
        w->p256_periods += 1u;
        if (dt_us > w->p256_max_dt_us) {
            w->p256_max_dt_us = dt_us;
        }
        if (comp_batch > w->p256_max_batch) {
            w->p256_max_batch = comp_batch;
        }
        if (in_flight < w->p256_min_in_flight) {
            w->p256_min_in_flight = in_flight;
        }
        if (dt_us > TB376FC_AUDIO_DT_STALL_THRESH_US) {
            w->p256_dt_gt20ms += 1u;
        }
    }

    if (w->aw_sampled_1s == 0u && w->total_periods >= TB376FC_AUDIO_AW_POLL_1S_PERIOD) {
        actions |= TB376FC_AUDIO_OBS_SAMPLE_AW_1S;
    }
    if (w->aw_sampled_4s == 0u && w->total_periods >= TB376FC_AUDIO_AW_POLL_4S_PERIOD) {
        actions |= TB376FC_AUDIO_OBS_SAMPLE_AW_4S;
    }
    if (w->logged_5s == 0u && w->total_periods >= TB376FC_AUDIO_WIN_END_PERIOD) {
        actions |= TB376FC_AUDIO_OBS_EMIT_5S;
    }
    return actions;
}

static inline void tb376fc_audio_st4_win_note_aw(
    Tb376fcAudioDownstreamWin *w,
    uint32_t slot,
    uint16_t sysst,
    uint16_t sysint) {
    if (!w) return;
    if (slot == TB376FC_AUDIO_AW_SLOT_1S) {
        w->aw_sysst_1s = sysst;
        w->aw_sysint_1s = sysint;
        w->aw_sampled_1s = 1u;
    } else if (slot == TB376FC_AUDIO_AW_SLOT_4S) {
        w->aw_sysst_4s = sysst;
        w->aw_sysint_4s = sysint;
        w->aw_sampled_4s = 1u;
    } else if (slot == TB376FC_AUDIO_AW_SLOT_STOP) {
        w->aw_sysst_stop = sysst;
        w->aw_sysint_stop = sysint;
        w->aw_sampled_stop = 1u;
    }
}

/* Forward declarations for C/C++ callers (implemented in Tb376fcAudio*.cpp) */
struct Tb376fcAudioSpfSession;
struct Tb376fcAudioHwOps;

void tb376fc_audio_spf_set_diag(
    const struct Tb376fcAudioSpfSession *sess,
    Tb376fcAudioSpfDiag *diag);

int tb376fc_audio_spf_build_wr_eos(
    uint32_t src_port,
    uint32_t dst_ep_port,
    uint32_t token,
    uint32_t eos_policy,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len);

int tb376fc_audio_spf_build_graph_flush(
    uint32_t apm_port,
    uint32_t src_port,
    uint32_t token,
    uint32_t subgraph_id,
    uint8_t *out_buf,
    size_t out_cap,
    uint32_t *out_len);

int tb376fc_audio_spf_stream_quiesce(
    struct Tb376fcAudioSpfSession *sess,
    Tb376fcAudioSpfDiag *diag,
    uint32_t max_polls,
    uint32_t poll_delay_us);

int tb376fc_audio_spf_stream_resume(
    struct Tb376fcAudioSpfSession *sess,
    Tb376fcAudioSpfDiag *diag,
    uint32_t max_polls,
    uint32_t poll_delay_us);

int tb376fc_audio_aw_read_diag_ch(
    const struct Tb376fcAudioHwOps *ops,
    uint32_t ch_idx,
    uint16_t *out_sysst,
    uint16_t *out_sysint);

/* Disjoint DisplayPort Audio GPR client port & side-RX sentinel LCID
 * (coexists with Speaker 0x2001 and Mic 0x2002 -> 0xfffe; zero touch to AW88461) */
#define TB376FC_AUDIO_GPR_PORT_DP_CLIENT           UINT32_C(0x00002005)
#define TB376FC_AUDIO_GPR_DP_SENTINEL_LCID         UINT16_C(0xfffd)

int tb376fc_audio_gpr_dp_recv(
    void *out_buf,
    uint32_t out_cap,
    uint32_t *out_len);

int tb376fc_audio_rpmh_stream_hold(bool hold);
int tb376fc_audio_rpmh_mic_hold(bool hold);

static inline bool tb376fc_audio_rpmh_guard_should_wake(
    uint32_t remaining_refcount,
    uint32_t panel_on,
    bool revoted) {
    return revoted || (remaining_refcount == 0u && panel_on == 0u);
}

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_AUDIO_DOWNSTREAM_H */
