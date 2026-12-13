/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP)
 * Pure-Logic Standby SoC Audio & Power Policy Header
 *
 * Strictly freestanding ISO C11 (-pedantic) + C++17 compatible:
 *   - 0 floating-point / SIMD instructions
 *   - 0 libc builtins (_memcpy/_memset/_bzero avoided via explicit loops)
 *   - 0 dynamic allocations
 *
 * Covers 3 standby audio/power policy levers:
 *   1. Audio refcounted cx/mx/xo RPMh sleep release & wake re-vote
 *      (gated on tb376fc-a1-tier >= 4, strict invariant cxCollapseAllowed == 0
 *       whenever usb_online == 1, structural firewall blocking mxc.lvl/ldob2/ldob4/mmcx/MM0).
 *   2. Staged PSCI CPU_SUSPEND idle planner & state encoder (tb376fc-psci-idle=0|1|2):
 *      - =0: exact existing WFI behavior (default fail-closed fallback)
 *      - =1 (Stage 4A-1): PSCI CPU_SUSPEND (0xC4000001) CPU retention (0x00000000, bit 30 = 0)
 *      - =2 (Stage 4A-2): PSCI CPU_SUSPEND core power-collapse (0x40000003) ONLY when
 *        powerdown_verified_safe == 1 & valid warm-boot entry PA; otherwise cleanly caps
 *        to Stage 4A-1 retention with explicit documented SM8735P blocker flags.
 *   3. USB DebugLog CMD_PWRKEY (0x8A, magic "KEY1", reply "OKKY") validator/encoder &
 *      120 ms synthetic Power-key (0x0C/0x30) consumption hook for automated S2Idle cycles.
 */
#ifndef TB376FC_STANDBY_AUDIO_POWER_H
#define TB376FC_STANDBY_AUDIO_POWER_H

#if !defined(MACH_KERNEL_PRIVATE)
#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif
#else
#include <stdint.h>
#include <stdbool.h>
#ifndef UINT8_C
#define UINT8_C(x)  ((uint8_t)(x))
#endif
#ifndef UINT16_C
#define UINT16_C(x) ((uint16_t)(x))
#endif
#ifndef UINT32_C
#define UINT32_C(x) (x##U)
#endif
#ifndef UINT64_C
#define UINT64_C(x) (x##ULL)
#endif
#ifndef INT32_C
#define INT32_C(x)  (x)
#endif
#ifndef INT64_C
#define INT64_C(x)  (x##LL)
#endif
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 0. Pure-Integer Boot-Arg Parser & Tier Helpers (Self-Contained)
 * ============================================================================ */
#define TB376FC_T4_TIER_MIN_AUDIO_RPMH      UINT32_C(4)
#define TB376FC_T4_TIER_STAGE_3A1           UINT32_C(31)
#define TB376FC_T4_TIER_STAGE_3A2           UINT32_C(32)
#define TB376FC_T4_S2IDLE_STATE_ACTIVE      UINT32_C(0)
#define TB376FC_T4_S2IDLE_STATE_SLEEP       UINT32_C(3)

static inline int tb376fc_t4_is_space(char c) {
    return (c == ' ' || c == '\t' || c == '\r' || c == '\n') ? 1 : 0;
}

static inline int tb376fc_t4_parse_u32_bootarg(
    const char *boot_args,
    const char *key,
    uint32_t *out_val) {
    size_t key_len = 0U;
    const char *p = boot_args;
    int found = 0;
    uint32_t last_val = 0U;

    if (!boot_args || !key || !key[0] || !out_val) {
        return 0;
    }
    while (key[key_len] != '\0') {
        key_len++;
    }

    while (*p != '\0') {
        while (*p != '\0' && tb376fc_t4_is_space(*p)) {
            p++;
        }
        if (*p == '\0') {
            break;
        }
        {
            const char *tok = p;
            size_t tok_len = 0U;
            while (p[tok_len] != '\0' && !tb376fc_t4_is_space(p[tok_len])) {
                tok_len++;
            }
            p += tok_len;

            if (tok_len > key_len + 1U && tok[key_len] == '=') {
                size_t i = 0U;
                int match = 1;
                for (i = 0U; i < key_len; ++i) {
                    if (tok[i] != key[i]) {
                        match = 0;
                        break;
                    }
                }
                if (match) {
                    const char *vp = tok + key_len + 1U;
                    size_t vlen = tok_len - key_len - 1U;
                    uint32_t acc = 0U;
                    int valid = 1;
                    size_t j = 0U;
                    if (vlen == 0U || vlen > 10U) {
                        valid = 0;
                    }
                    for (j = 0U; j < vlen && valid; ++j) {
                        const char ch = vp[j];
                        if (ch < '0' || ch > '9') {
                            valid = 0;
                            break;
                        }
                        {
                            const uint32_t d = (uint32_t)(ch - '0');
                            if (acc > (UINT32_C(0xffffffff) - d) / 10U) {
                                valid = 0;
                                break;
                            }
                            acc = acc * 10U + d;
                        }
                    }
                    if (valid) {
                        found = 1;
                        last_val = acc;
                    }
                }
            }
        }
    }

    if (found) {
        *out_val = last_val;
    }
    return found;
}

static inline uint32_t tb376fc_t4_effective_major_tier(uint32_t raw_tier) {
    if (raw_tier == TB376FC_T4_TIER_STAGE_3A1 || raw_tier == TB376FC_T4_TIER_STAGE_3A2) {
        return 3U;
    }
    return (raw_tier <= 4U) ? raw_tier : 4U;
}

/* ============================================================================
 * 1. Audio Tier-4 Refcounted cx/mx/xo RPMh Manager (SM8735P cmd-db Verified)
 * ============================================================================ */

/* Allowed Audio Tier-4 sleep-release ARC rails (APPS_RSC_DRV2 0x17a20000) */
#define TB376FC_T4_RPMH_ADDR_CX_LVL         UINT32_C(0x00030000)
#define TB376FC_T4_RPMH_ADDR_MX_LVL         UINT32_C(0x00030010)
#define TB376FC_T4_RPMH_ADDR_XO_LVL         UINT32_C(0x000300e0)

/* Explicitly forbidden shared SoC / Display / PMIC VRM rails (NEVER touch from Audio!) */
#define TB376FC_T4_RPMH_FORBID_MMCX_LVL     UINT32_C(0x00030080)
#define TB376FC_T4_RPMH_FORBID_MXC_LVL      UINT32_C(0x000300a0)
#define TB376FC_T4_RPMH_FORBID_MM0_BCM      UINT32_C(0x00050028)
#define TB376FC_T4_RPMH_FORBID_LDOB2_BASE   UINT32_C(0x00040500)
#define TB376FC_T4_RPMH_FORBID_LDOB2_END    UINT32_C(0x00040520)
#define TB376FC_T4_RPMH_FORBID_LDOB4_BASE   UINT32_C(0x00040e00)
#define TB376FC_T4_RPMH_FORBID_LDOB4_END    UINT32_C(0x00040e20)
#define TB376FC_T4_RPMH_FORBID_VRM_MXC_BASE UINT32_C(0x00043600)
#define TB376FC_T4_RPMH_FORBID_VRM_MXC_END  UINT32_C(0x00043620)

#define TB376FC_T4_AUDIO_CX_ACTIVE_NOWIFI      UINT32_C(7)
#define TB376FC_T4_AUDIO_CX_ACTIVE_WIFI        UINT32_C(9)
#define TB376FC_T4_AUDIO_MX_ACTIVE             UINT32_C(9)
#define TB376FC_T4_AUDIO_XO_ACTIVE             UINT32_C(3)
#define TB376FC_T4_AUDIO_RPMH_IDLE_HOLD_MS     UINT32_C(200)
#define TB376FC_T4_AUDIO_RPMH_BATCH_LEN        UINT32_C(3)

/* AUD-SLEEP-01 / AUD-RAMP-01 / AUD-POP-01 / AUD-ZT-01 constants */
#define TB376FC_T4_AUDIO_ACTIVE_POLL_MS        UINT32_C(2)
#define TB376FC_T4_AUDIO_IDLE_POLL_MS          UINT32_C(50)
#define TB376FC_T4_AUDIO_PRE_DROP_POLL_MS      UINT32_C(250)
#define TB376FC_T4_AUDIO_SLEEP_POLL_MS         UINT32_C(5000)
#define TB376FC_T4_AUDIO_DEEP_SLEEP_POLL_MS    UINT32_C(5000)
#define TB376FC_T4_AUDIO_NORMAL_PREFILL        UINT32_C(4)
#define TB376FC_T4_AUDIO_STEADY_PREFILL        UINT32_C(6)   /* 60 ms constant (2 free slots in 8-slot DMA ring) */
#define TB376FC_T4_AUDIO_COLD_PREFILL          TB376FC_T4_AUDIO_STEADY_PREFILL
#define TB376FC_T4_AUDIO_OUTPUT_LATENCY        UINT32_C(3360) /* 7 * 480 = 70 ms (60 ms steady SPF pipeline + 10 ms period) */
#define TB376FC_T4_AUDIO_STOP_FADEOUT_FRAMES   UINT32_C(320) /* 6.67 ms @ 48 kHz */

enum {
    TB376FC_T4_RPMH_ACTION_NONE   = 0U,
    TB376FC_T4_RPMH_ACTION_DROP   = 1U,
    TB376FC_T4_RPMH_ACTION_REVOTE = 2U
};

typedef struct Tb376fcT4RpmhCmd {
    uint32_t addr;
    uint32_t data;
    uint32_t wait;
} Tb376fcT4RpmhCmd;

typedef struct Tb376fcAudioRpmhEnv {
    uint32_t a1_tier;
    uint32_t panel_on;
    uint32_t s2idle_state;
    uint32_t usb_online;
    uint32_t audio_wanted;
    uint32_t hw_busy;
    uint64_t now_ms;
} Tb376fcAudioRpmhEnv;

typedef struct Tb376fcAudioRpmhRefcount {
    uint32_t active_cx_lvl;
    uint32_t active_mx_lvl;
    uint32_t active_xo_lvl;
    uint32_t refcount;
    uint32_t voted_active;
    uint32_t cx_collapse_allowed;
    uint32_t idle_hold_ms;
    uint32_t sleep_eligible;
    uint64_t sleep_eligible_since_ms;
    uint64_t last_release_ms;
    uint32_t acquire_count;
    uint32_t release_count;
    uint32_t revote_count;
    uint32_t sleep_drop_count;
    uint32_t usb_block_count;
    uint32_t underflow_guards;
    uint32_t overflow_guards;
    uint32_t firewall_blocks;
} Tb376fcAudioRpmhRefcount;

static inline int tb376fc_t4_audio_rpmh_addr_is_forbidden(uint32_t addr) {
    if (addr == TB376FC_T4_RPMH_FORBID_MXC_LVL ||
        addr == TB376FC_T4_RPMH_FORBID_MMCX_LVL ||
        addr == TB376FC_T4_RPMH_FORBID_MM0_BCM) {
        return 1;
    }
    if ((addr >= TB376FC_T4_RPMH_FORBID_LDOB2_BASE && addr < TB376FC_T4_RPMH_FORBID_LDOB2_END) ||
        (addr >= TB376FC_T4_RPMH_FORBID_LDOB4_BASE && addr < TB376FC_T4_RPMH_FORBID_LDOB4_END) ||
        (addr >= TB376FC_T4_RPMH_FORBID_VRM_MXC_BASE && addr < TB376FC_T4_RPMH_FORBID_VRM_MXC_END)) {
        return 1;
    }
    return 0;
}

/* Positive allowlist: Audio T4 sleep/wake batch may ONLY touch cx.lvl, mx.lvl, xo.lvl. */
static inline int tb376fc_t4_audio_rpmh_addr_is_allowed(uint32_t addr) {
    if (tb376fc_t4_audio_rpmh_addr_is_forbidden(addr)) {
        return 0;
    }
    return (addr == TB376FC_T4_RPMH_ADDR_CX_LVL ||
            addr == TB376FC_T4_RPMH_ADDR_MX_LVL ||
            addr == TB376FC_T4_RPMH_ADDR_XO_LVL) ? 1 : 0;
}

static inline int tb376fc_t4_audio_rpmh_validate_batch(
    const Tb376fcT4RpmhCmd *cmds,
    uint32_t count) {
    uint32_t i = 0U;
    if (!cmds || count == 0U || count > TB376FC_T4_AUDIO_RPMH_BATCH_LEN) {
        return 0;
    }
    for (i = 0U; i < count; ++i) {
        if (!tb376fc_t4_audio_rpmh_addr_is_allowed(cmds[i].addr)) {
            return 0;
        }
    }
    return 1;
}

static inline void tb376fc_t4_audio_rpmh_init(
    Tb376fcAudioRpmhRefcount *st,
    uint32_t wifi_enabled,
    uint32_t idle_hold_ms) {
    if (!st) {
        return;
    }
    st->active_cx_lvl = (wifi_enabled != 0U)
        ? TB376FC_T4_AUDIO_CX_ACTIVE_WIFI
        : TB376FC_T4_AUDIO_CX_ACTIVE_NOWIFI;
    st->active_mx_lvl = TB376FC_T4_AUDIO_MX_ACTIVE;
    st->active_xo_lvl = TB376FC_T4_AUDIO_XO_ACTIVE;
    st->refcount = 0U;
    st->voted_active = 1U;
    st->cx_collapse_allowed = 0U;
    st->idle_hold_ms = idle_hold_ms;
    st->sleep_eligible = 0U;
    st->sleep_eligible_since_ms = 0ULL;
    st->last_release_ms = 0ULL;
    st->acquire_count = 0U;
    st->release_count = 0U;
    st->revote_count = 0U;
    st->sleep_drop_count = 0U;
    st->usb_block_count = 0U;
    st->underflow_guards = 0U;
    st->overflow_guards = 0U;
    st->firewall_blocks = 0U;
}

static inline void tb376fc_t4_audio_rpmh_note_boot_voted(
    Tb376fcAudioRpmhRefcount *st,
    uint32_t wifi_enabled,
    uint64_t now_ms) {
    if (!st) {
        return;
    }
    st->active_cx_lvl = (wifi_enabled != 0U)
        ? TB376FC_T4_AUDIO_CX_ACTIVE_WIFI
        : TB376FC_T4_AUDIO_CX_ACTIVE_NOWIFI;
    st->active_mx_lvl = TB376FC_T4_AUDIO_MX_ACTIVE;
    st->active_xo_lvl = TB376FC_T4_AUDIO_XO_ACTIVE;
    st->voted_active = 1U;
    st->sleep_eligible = 0U;
    st->last_release_ms = now_ms;
}

/*
 * STRICT SILICON INVARIANT:
 *   cxCollapseAllowed == 0 unconditionally whenever usb_online == 1,
 *   or whenever a1_tier < 4, panel is on (and not in S2Idle sleep),
 *   audio is active/busy, or any ADSP/SPF/I2S/GLINK holder refcount > 0.
 */
static inline uint32_t tb376fc_t4_audio_cx_collapse_allowed(
    const Tb376fcAudioRpmhEnv *env,
    uint32_t refcount) {
    if (!env) {
        return 0U;
    }
    if (env->usb_online != 0U) {
        return 0U;
    }
    if (tb376fc_t4_effective_major_tier(env->a1_tier) < TB376FC_T4_TIER_MIN_AUDIO_RPMH) {
        return 0U;
    }
    if (env->panel_on != 0U && env->s2idle_state != TB376FC_T4_S2IDLE_STATE_SLEEP) {
        return 0U;
    }
    if (env->audio_wanted != 0U || env->hw_busy != 0U || refcount != 0U) {
        return 0U;
    }
    return 1U;
}

static inline void tb376fc_t4_audio_rpmh_fill_active_batch(
    const Tb376fcAudioRpmhRefcount *st,
    Tb376fcT4RpmhCmd out_cmds[TB376FC_T4_AUDIO_RPMH_BATCH_LEN],
    uint32_t *out_count) {
    if (!st || !out_cmds || !out_count) {
        if (out_count) *out_count = 0U;
        return;
    }
    out_cmds[0].addr = TB376FC_T4_RPMH_ADDR_CX_LVL;
    out_cmds[0].data = st->active_cx_lvl;
    out_cmds[0].wait = 1U;
    out_cmds[1].addr = TB376FC_T4_RPMH_ADDR_MX_LVL;
    out_cmds[1].data = st->active_mx_lvl;
    out_cmds[1].wait = 1U;
    out_cmds[2].addr = TB376FC_T4_RPMH_ADDR_XO_LVL;
    out_cmds[2].data = st->active_xo_lvl;
    out_cmds[2].wait = 1U;
    *out_count = TB376FC_T4_AUDIO_RPMH_BATCH_LEN;
}

static inline void tb376fc_t4_audio_rpmh_fill_sleep_batch(
    Tb376fcT4RpmhCmd out_cmds[TB376FC_T4_AUDIO_RPMH_BATCH_LEN],
    uint32_t *out_count) {
    if (!out_cmds || !out_count) {
        if (out_count) *out_count = 0U;
        return;
    }
    out_cmds[0].addr = TB376FC_T4_RPMH_ADDR_CX_LVL;
    out_cmds[0].data = 0U;
    out_cmds[0].wait = 1U;
    out_cmds[1].addr = TB376FC_T4_RPMH_ADDR_MX_LVL;
    out_cmds[1].data = 0U;
    out_cmds[1].wait = 1U;
    out_cmds[2].addr = TB376FC_T4_RPMH_ADDR_XO_LVL;
    out_cmds[2].data = 0U;
    out_cmds[2].wait = 1U;
    *out_count = TB376FC_T4_AUDIO_RPMH_BATCH_LEN;
}

/*
 * Acquire a balanced RPMh hold BEFORE any ADSP/SPF/I2S/GLINK access.
 * If rails were released during S2Idle sleep (voted_active == 0), sets
 * *out_need_revote = 1 and populates out_cmds[0..2] to restore cx/mx/xo
 * synchronously BEFORE hardware access proceeds.
 */
static inline int tb376fc_t4_audio_rpmh_acquire(
    Tb376fcAudioRpmhRefcount *st,
    uint64_t now_ms,
    uint32_t *out_need_revote,
    Tb376fcT4RpmhCmd out_cmds[TB376FC_T4_AUDIO_RPMH_BATCH_LEN],
    uint32_t *out_cmd_count) {
    (void)now_ms;
    if (out_need_revote) *out_need_revote = 0U;
    if (out_cmd_count) *out_cmd_count = 0U;
    if (!st) {
        return 0;
    }
    if (st->refcount == UINT32_C(0xffffffff)) {
        st->overflow_guards++;
        return 0;
    }
    st->refcount++;
    st->acquire_count++;
    st->cx_collapse_allowed = 0U;
    st->sleep_eligible = 0U;
    if (st->voted_active == 0U) {
        if (out_need_revote) *out_need_revote = 1U;
        if (out_cmds && out_cmd_count) {
            tb376fc_t4_audio_rpmh_fill_active_batch(st, out_cmds, out_cmd_count);
        }
    }
    return 1;
}

static inline void tb376fc_t4_audio_rpmh_commit_revote(
    Tb376fcAudioRpmhRefcount *st,
    int hw_ok) {
    if (!st) {
        return;
    }
    if (hw_ok != 0) {
        st->voted_active = 1U;
        st->revote_count++;
    }
}

static inline void tb376fc_t4_audio_rpmh_commit_drop(
    Tb376fcAudioRpmhRefcount *st,
    int hw_ok) {
    if (!st) {
        return;
    }
    if (hw_ok != 0) {
        st->voted_active = 0U;
        st->sleep_drop_count++;
    }
}

/* Balanced release after ADSP/SPF/I2S/GLINK access; guards against underflow. */
static inline int tb376fc_t4_audio_rpmh_release(
    Tb376fcAudioRpmhRefcount *st,
    uint64_t now_ms) {
    if (!st) {
        return 0;
    }
    if (st->refcount == 0U) {
        st->underflow_guards++;
        return 0;
    }
    st->refcount--;
    st->release_count++;
    st->last_release_ms = now_ms;
    return 1;
}

/*
 * Periodic S2Idle/wake evaluator called by audioWorkerThread under hwLock.
 * Never drops rails when usb_online == 1 (cxCollapseAllowed == 0), tier < 4,
 * refcount > 0, or within idle_hold_ms of last ADSP/GLINK/audio release.
 */
static inline uint32_t tb376fc_t4_audio_rpmh_poll_sleep(
    Tb376fcAudioRpmhRefcount *st,
    const Tb376fcAudioRpmhEnv *env,
    Tb376fcT4RpmhCmd out_cmds[TB376FC_T4_AUDIO_RPMH_BATCH_LEN],
    uint32_t *out_cmd_count) {
    uint32_t allowed = 0U;
    if (out_cmd_count) *out_cmd_count = 0U;
    if (!st || !env) {
        return TB376FC_T4_RPMH_ACTION_NONE;
    }

    allowed = tb376fc_t4_audio_cx_collapse_allowed(env, st->refcount);
    st->cx_collapse_allowed = allowed;

    if (env->usb_online != 0U &&
        tb376fc_t4_effective_major_tier(env->a1_tier) >= TB376FC_T4_TIER_MIN_AUDIO_RPMH &&
        (env->panel_on == 0U || env->s2idle_state == TB376FC_T4_S2IDLE_STATE_SLEEP)) {
        st->usb_block_count++;
    }

    /* Wake or USB-online or audio-active while rails are dropped -> re-vote immediately! */
    if (st->voted_active == 0U && allowed == 0U) {
        st->sleep_eligible = 0U;
        if (out_cmds && out_cmd_count) {
            tb376fc_t4_audio_rpmh_fill_active_batch(st, out_cmds, out_cmd_count);
        }
        return TB376FC_T4_RPMH_ACTION_REVOTE;
    }

    if (allowed == 0U) {
        st->sleep_eligible = 0U;
        return TB376FC_T4_RPMH_ACTION_NONE;
    }

    /* Eligible to collapse cx/mx/xo during unplugged S2Idle once idle_hold_ms elapses */
    if (st->voted_active != 0U) {
        if (st->sleep_eligible == 0U) {
            st->sleep_eligible = 1U;
            st->sleep_eligible_since_ms = env->now_ms;
        }
        if (env->now_ms >= st->sleep_eligible_since_ms &&
            (env->now_ms - st->sleep_eligible_since_ms) >= (uint64_t)st->idle_hold_ms &&
            env->now_ms >= st->last_release_ms &&
            (env->now_ms - st->last_release_ms) >= (uint64_t)st->idle_hold_ms) {
            if (out_cmds && out_cmd_count) {
                tb376fc_t4_audio_rpmh_fill_sleep_batch(out_cmds, out_cmd_count);
            }
            return TB376FC_T4_RPMH_ACTION_DROP;
        }
    }
    return TB376FC_T4_RPMH_ACTION_NONE;
}

/*
 * AUD-SLEEP-01: Audio worker S2Idle poll-backoff calculator.
 *  - Post-T4 RPMh drop (panel_on == 0 && rpmh_voted_active == 0): 5000 ms (0.2 Hz, 10x fewer wakeups),
 *    woken instantaneously via IOLockWakeup on startIO, GLINK revote, or tb376fc_audio_notify_wake().
 *  - Pre-drop eligible (panel_on == 0 && rpmh_voted_active != 0 && cx_collapse_allowed != 0): 250 ms
 *    so the 200 ms idle_hold_ms debounce fires promptly on the very next poll.
 *  - USB-blocked / pre-T4 sleep (panel_on == 0 && cx_collapse_allowed == 0): 5000 ms (0.2 Hz;
 *    woken instantaneously via IOLockWakeup on startIO, GLINK revote, or tb376fc_audio_notify_wake()).
 *  - Screen wake while rails are still dropped (panel_on != 0 && rpmh_voted_active == 0): 0 ms
 *    (immediate non-lagging re-vote pass without sleeping!).
 */
static inline uint32_t tb376fc_t4_audio_idle_poll_ms(
    uint32_t a1_tier,
    uint32_t audio_wanted,
    uint32_t panel_on,
    uint32_t hw_busy,
    uint32_t rpmh_voted_active,
    uint32_t cx_collapse_allowed) {
    if (tb376fc_t4_effective_major_tier(a1_tier) < 1U) {
        return TB376FC_T4_AUDIO_ACTIVE_POLL_MS;
    }
    if (audio_wanted != 0U || hw_busy != 0U) {
        return TB376FC_T4_AUDIO_ACTIVE_POLL_MS;
    }
    if (panel_on != 0U) {
        return (rpmh_voted_active == 0U) ? 0U : TB376FC_T4_AUDIO_IDLE_POLL_MS;
    }
    if (rpmh_voted_active == 0U) {
        return TB376FC_T4_AUDIO_DEEP_SLEEP_POLL_MS;
    }
    if (cx_collapse_allowed != 0U) {
        return TB376FC_T4_AUDIO_PRE_DROP_POLL_MS;
    }
    return TB376FC_T4_AUDIO_SLEEP_POLL_MS;
}

/*
 * Guarded variant for the Audio worker loop: keeps immediate 0 ms re-check when
 * panel_on flipped 0->1 after poll_sleep, but backs off to TB376FC_T4_AUDIO_IDLE_POLL_MS
 * (50 ms) if an RPMh wake revote was just attempted and failed so a transient RPMh TCS
 * error never causes a 0 ms CPU tight-spin and IOLog storm.
 */
static inline uint32_t tb376fc_t4_audio_idle_poll_ms_ex(
    uint32_t a1_tier,
    uint32_t audio_wanted,
    uint32_t panel_on,
    uint32_t hw_busy,
    uint32_t rpmh_voted_active,
    uint32_t cx_collapse_allowed,
    uint32_t revote_failed) {
    const uint32_t ms = tb376fc_t4_audio_idle_poll_ms(
        a1_tier, audio_wanted, panel_on, hw_busy, rpmh_voted_active, cx_collapse_allowed);
    if (ms == 0U && revote_failed != 0U) {
        return TB376FC_T4_AUDIO_IDLE_POLL_MS;
    }
    return ms;
}

/*
 * AUD-SLEEP-02: True 0 Hz indefinite S2Idle park predicate for audioWorkerThread.
 * Eligible ONLY when:
 *   - tier >= 1, audio_wanted == 0, hw_busy == 0, has_panel_sym != 0, panel_on == 0
 *   - AND EITHER:
 *       (a) post-T4 RPMh drop (rpmh_voted_active == 0), OR
 *       (b) USB-blocked / pre-T4 sleep (cx_collapse_allowed == 0 && rpmh_refcount == 0).
 * Pre-drop 200 ms hold (rpmh_voted_active != 0 && cx_collapse_allowed != 0) or an
 * in-flight GLINK/DP hold (rpmh_refcount > 0) stays finite so cx/mx/xo drops promptly
 * once idle_hold_ms elapses. Woken instantaneously via wakeAudioWorker() on display
 * wake, SmartBattery USB online edge, startIO, GLINK/DP RPMh revote/release, or stop.
 */
static inline int tb376fc_t4_audio_should_sleep_indefinitely(
    uint32_t a1_tier,
    uint32_t audio_wanted,
    uint32_t has_panel_sym,
    uint32_t panel_on,
    uint32_t hw_busy,
    uint32_t rpmh_voted_active,
    uint32_t cx_collapse_allowed,
    uint32_t rpmh_refcount) {
    if (tb376fc_t4_effective_major_tier(a1_tier) < 1U) {
        return 0;
    }
    if (audio_wanted != 0U || hw_busy != 0U || has_panel_sym == 0U || panel_on != 0U) {
        return 0;
    }
    if (rpmh_voted_active == 0U) {
        return 1;
    }
    if (cx_collapse_allowed == 0U && rpmh_refcount == 0U) {
        return 1;
    }
    return 0;
}

/*
 * AUD-RAMP-01 + AUD-ZT-01: Constant stream prefill target (60 ms = 6 periods within
 * the 8-slot DMA ring). Keeping target_in_flight strictly constant from startIO through
 * stopIO eliminates the old 7->4 mid-stream step-down at aw_on (which froze hwReadCursor
 * for 30 ms while ZeroTimeStamp kept advancing), leaves 2 free slots (20 ms) for stopIO
 * fade-out + trailing silence, and maintains 60 ms underrun immunity during both cold
 * amp bringup and heavy steady-state CPU/microSD load.
 */
static inline uint32_t tb376fc_t4_audio_cold_prefill_target(
    uint32_t hw_muted,
    uint32_t stream_hw_on,
    uint32_t dma_slots) {
    uint32_t target = TB376FC_T4_AUDIO_STEADY_PREFILL;
    (void)hw_muted;
    (void)stream_hw_on;
    if (dma_slots > 0U && target > dma_slots) {
        target = dma_slots;
    }
    return target;
}

/*
 * AUD-POP-01: Compute per-frame Q15 ramp-down step so stopIO smoothly fades
 * current_gain_q15 -> 0 in exact fade_frames (~6.67 ms = 320 frames @ 48 kHz),
 * leaving the tail of the 480-frame (10 ms) period cleanly zeroed before amp HMUTE.
 */
static inline uint32_t tb376fc_t4_audio_stop_fade_step(
    uint32_t current_gain_q15,
    uint32_t fade_frames) {
    uint32_t frames = (fade_frames == 0U) ? TB376FC_T4_AUDIO_STOP_FADEOUT_FRAMES : fade_frames;
    uint32_t step = 0U;
    if (current_gain_q15 == 0U) {
        return 0U;
    }
    step = (current_gain_q15 + frames - 1U) / frames;
    return (step == 0U) ? 1U : step;
}

/* ============================================================================
 * 2. Staged PSCI CPU_SUSPEND Planner & Encoder (tb376fc-psci-idle=0|1|2)
 * ============================================================================ */
#define TB376FC_PSCI_FN_VERSION                 UINT64_C(0x84000000)
#define TB376FC_PSCI_FN_FEATURES                UINT64_C(0x8400000A)
#define TB376FC_PSCI_FN_CPU_SUSPEND_64          UINT64_C(0xC4000001)

#define TB376FC_PSCI_RET_SUCCESS                INT64_C(0)
#define TB376FC_PSCI_RET_NOT_SUPPORTED          INT64_C(-1)
#define TB376FC_PSCI_RET_INVALID_PARAMS         INT64_C(-2)
#define TB376FC_PSCI_RET_DENIED                 INT64_C(-3)
#define TB376FC_PSCI_RET_INVALID_ADDRESS        INT64_C(-9)

#define TB376FC_PSCI_VERSION_1_0                INT32_C(0x00010000)
#define TB376FC_PSCI_FEAT_OS_INITIATED_BIT      INT32_C(1 << 0)
#define TB376FC_PSCI_FEAT_EXTENDED_STATEID_BIT  INT32_C(1 << 1)

/* ARM DEN0022D CPU_SUSPEND power_state encodings (verified vs SM8735P running.dts:735-855) */
#define TB376FC_PSCI_STATE_TYPE_POWERDOWN_BIT   UINT32_C(1u << 30)
#define TB376FC_PSCI_ORIG_POWERDOWN_BIT         UINT32_C(1u << 16)
#define TB376FC_PSCI_STATE_RETENTION            UINT32_C(0x00000000) /* bit 30 = 0: safe no-context-loss */
#define TB376FC_PSCI_STATE_PC                   UINT32_C(0x40000003) /* bit 30 = 1: SM8735P GOLD_OFF pc */
#define TB376FC_PSCI_STATE_RAIL_PC              UINT32_C(0x40000004) /* SM8735P GOLD_RAIL_OFF */
#define TB376FC_PSCI_STATE_L3_OFF               UINT32_C(0x41000044) /* SM8735P CLUSTER_PWR_DN */
#define TB376FC_PSCI_STATE_CX_RET               UINT32_C(0x41001344) /* SM8735P CX_RET */

#define TB376FC_PSCI_IDLE_MODE_WFI              UINT32_C(0) /* Default safe fallback: exact WFI */
#define TB376FC_PSCI_IDLE_MODE_RETENTION        UINT32_C(1) /* Stage 4A-1: CPU retention (bit 30=0) */
#define TB376FC_PSCI_IDLE_MODE_PC               UINT32_C(2) /* Stage 4A-2: core pc (0x40000003) */

#define TB376FC_PSCI_RET_MIN_RESIDENCY_US       UINT64_C(250)
#define TB376FC_PSCI_PC_MIN_RESIDENCY_US        UINT64_C(4500) /* > 4011 us (0xfab) GOLD_OFF min-residency */
#define TB376FC_PSCI_MAX_CONSECUTIVE_ERRORS     UINT32_C(4)

/* Documented SM8735P / UniXNU 24A446 Stage 4A-2 (0x40000003) safety blockers */
#define TB376FC_PSCI_CAP_NONE                   UINT32_C(0)
#define TB376FC_PSCI_CAP_LOCAL_TIMER_STOP       UINT32_C(1u << 0)
#define TB376FC_PSCI_CAP_NO_GIC_RESUME          UINT32_C(1u << 1)
#define TB376FC_PSCI_CAP_NO_ENTRY_PA            UINT32_C(1u << 2)
#define TB376FC_PSCI_CAP_UNVERIFIED_FW          UINT32_C(1u << 3)
#define TB376FC_PSCI_CAP_NO_EXTENDED_STATEID    UINT32_C(1u << 4)
#define TB376FC_PSCI_CAP_SM8735P_BLOCKERS \
    (TB376FC_PSCI_CAP_LOCAL_TIMER_STOP | TB376FC_PSCI_CAP_NO_GIC_RESUME | TB376FC_PSCI_CAP_UNVERIFIED_FW)

enum {
    TB376FC_PSCI_ACTION_WFI       = 0U,
    TB376FC_PSCI_ACTION_RETENTION = 1U,
    TB376FC_PSCI_ACTION_PC        = 2U
};

typedef struct Tb376fcPsciIdleDecision {
    uint32_t action;
    uint32_t power_state;
    uint64_t fn_id;
    uint64_t entry_point_pa;
    uint64_t context_id;
} Tb376fcPsciIdleDecision;

static inline uint32_t tb376fc_psci_idle_parse_bootargs(const char *boot_args) {
    uint32_t raw = 0U;
    if (!tb376fc_t4_parse_u32_bootarg(boot_args, "tb376fc-psci-idle", &raw)) {
        return TB376FC_PSCI_IDLE_MODE_WFI;
    }
    if (raw >= TB376FC_PSCI_IDLE_MODE_PC) {
        return TB376FC_PSCI_IDLE_MODE_PC;
    }
    return raw;
}

static inline int tb376fc_psci_state_is_powerdown(uint32_t power_state) {
    return ((power_state & TB376FC_PSCI_STATE_TYPE_POWERDOWN_BIT) != 0U) ? 1 : 0;
}

static inline int tb376fc_psci_state_is_safe_retention(uint32_t power_state) {
    return ((power_state & TB376FC_PSCI_STATE_TYPE_POWERDOWN_BIT) == 0U &&
            (power_state & TB376FC_PSCI_ORIG_POWERDOWN_BIT) == 0U &&
            power_state == TB376FC_PSCI_STATE_RETENTION) ? 1 : 0;
}

/*
 * Resolves requested tb376fc-psci-idle mode against probed PSCI firmware
 * capabilities and SM8735P warm-resume safety verification:
 *   - requested=0 -> WFI (0)
 *   - PSCI missing / version < 1.0 / CPU_SUSPEND unsupported -> fail-closed WFI (0)
 *   - requested=1 -> Stage 4A-1 retention (1, power_state=0x00000000, bit 30=0)
 *   - requested=2 -> Stage 4A-2 pc (2, 0x40000003) ONLY if powerdown_verified_safe==1
 *                    AND warm_entry_pa is 4-byte aligned non-zero AND extended StateID supported;
 *                    otherwise cleanly caps to Stage 4A-1 retention (1) with explicit reason mask.
 */
static inline void tb376fc_psci_idle_resolve_mode(
    uint32_t requested_mode,
    int psci_available,
    int32_t psci_version,
    int32_t psci_suspend_features,
    int powerdown_verified_safe,
    uint64_t warm_entry_pa,
    uint32_t *out_effective_mode,
    uint32_t *out_cap_reasons) {
    uint32_t eff = TB376FC_PSCI_IDLE_MODE_WFI;
    uint32_t reasons = TB376FC_PSCI_CAP_NONE;

    if (requested_mode == TB376FC_PSCI_IDLE_MODE_WFI) {
        eff = TB376FC_PSCI_IDLE_MODE_WFI;
    } else if (!psci_available || psci_version < TB376FC_PSCI_VERSION_1_0 || psci_suspend_features < 0) {
        eff = TB376FC_PSCI_IDLE_MODE_WFI;
        reasons = TB376FC_PSCI_CAP_UNVERIFIED_FW;
    } else if (requested_mode == TB376FC_PSCI_IDLE_MODE_RETENTION) {
        eff = TB376FC_PSCI_IDLE_MODE_RETENTION;
    } else {
        if (!powerdown_verified_safe) {
            reasons |= TB376FC_PSCI_CAP_SM8735P_BLOCKERS;
        }
        if (warm_entry_pa == 0ULL || (warm_entry_pa & 3ULL) != 0ULL) {
            reasons |= TB376FC_PSCI_CAP_NO_ENTRY_PA;
        }
        if ((psci_suspend_features & TB376FC_PSCI_FEAT_EXTENDED_STATEID_BIT) == 0) {
            reasons |= TB376FC_PSCI_CAP_NO_EXTENDED_STATEID;
        }
        eff = (reasons == TB376FC_PSCI_CAP_NONE)
            ? TB376FC_PSCI_IDLE_MODE_PC
            : TB376FC_PSCI_IDLE_MODE_RETENTION;
    }

    if (out_effective_mode) *out_effective_mode = eff;
    if (out_cap_reasons) *out_cap_reasons = reasons;
}

static inline void tb376fc_psci_idle_plan(
    uint32_t effective_mode,
    int runtime_disabled,
    int irq_pending,
    int sigp_disabled,
    uint64_t remaining_us,
    uint64_t warm_entry_pa,
    Tb376fcPsciIdleDecision *out) {
    if (!out) {
        return;
    }
    out->action = TB376FC_PSCI_ACTION_WFI;
    out->power_state = 0U;
    out->fn_id = 0ULL;
    out->entry_point_pa = 0ULL;
    out->context_id = 0ULL;

    if (effective_mode == TB376FC_PSCI_IDLE_MODE_WFI ||
        runtime_disabled != 0 ||
        irq_pending != 0 ||
        sigp_disabled != 0) {
        return;
    }
    if (effective_mode >= TB376FC_PSCI_IDLE_MODE_PC &&
        remaining_us >= TB376FC_PSCI_PC_MIN_RESIDENCY_US &&
        warm_entry_pa != 0ULL &&
        (warm_entry_pa & 3ULL) == 0ULL) {
        out->action = TB376FC_PSCI_ACTION_PC;
        out->fn_id = TB376FC_PSCI_FN_CPU_SUSPEND_64;
        out->power_state = TB376FC_PSCI_STATE_PC;
        out->entry_point_pa = warm_entry_pa;
        out->context_id = 0ULL;
        return;
    }
    if (effective_mode >= TB376FC_PSCI_IDLE_MODE_RETENTION &&
        remaining_us >= TB376FC_PSCI_RET_MIN_RESIDENCY_US) {
        out->action = TB376FC_PSCI_ACTION_RETENTION;
        out->fn_id = TB376FC_PSCI_FN_CPU_SUSPEND_64;
        out->power_state = TB376FC_PSCI_STATE_RETENTION;
        out->entry_point_pa = 0ULL;
        out->context_id = 0ULL;
    }
}

/*
 * Handles PSCI CPU_SUSPEND return code:
 *   - 0 (SUCCESS): returns 1 (idle satisfied inline; skip WFI fallback)
 *   - non-zero error: increments *io_err_count; permanently latches *io_disabled=1
 *     on NOT_SUPPORTED / INVALID_PARAMS / INVALID_ADDRESS or >= 4 errors;
 *     returns 0 (caller falls back immediately to WFI Idle_context()).
 */
static inline int tb376fc_psci_idle_on_result(
    int64_t psci_rc,
    uint32_t *io_err_count,
    uint32_t *io_disabled) {
    if (psci_rc == TB376FC_PSCI_RET_SUCCESS) {
        return 1;
    }
    if (io_err_count) {
        if (*io_err_count < UINT32_C(0xffffffff)) {
            (*io_err_count)++;
        }
    }
    if (io_disabled) {
        if (psci_rc == TB376FC_PSCI_RET_NOT_SUPPORTED ||
            psci_rc == TB376FC_PSCI_RET_INVALID_PARAMS ||
            psci_rc == TB376FC_PSCI_RET_INVALID_ADDRESS ||
            (io_err_count && *io_err_count >= TB376FC_PSCI_MAX_CONSECUTIVE_ERRORS)) {
            *io_disabled = 1U;
        }
    }
    return 0;
}

/* ============================================================================
 * 3. USB DebugLog CMD_PWRKEY (0x8A, magic "KEY1", reply "OKKY") Framing Helper
 * ============================================================================ */
#define TB376FC_USBDBG_CMD_PWRKEY           UINT8_C(0x8A)
#define TB376FC_USBDBG_PWRKEY_MAGIC_LEN     UINT16_C(4)
#define TB376FC_USBDBG_PWRKEY_REPLY_OK_LEN  UINT16_C(4)
#define TB376FC_USBDBG_PWRKEY_REPLY_ERR_LEN UINT16_C(3)
#define TB376FC_USBDBG_PWRKEY_HOLD_MS       UINT32_C(120)

static inline int tb376fc_pwrkey_is_valid_req(const uint8_t *payload, uint16_t payload_len) {
    if (!payload || payload_len != TB376FC_USBDBG_PWRKEY_MAGIC_LEN) {
        return 0;
    }
    return (payload[0] == (uint8_t)'K' &&
            payload[1] == (uint8_t)'E' &&
            payload[2] == (uint8_t)'Y' &&
            payload[3] == (uint8_t)'1') ? 1 : 0;
}

static inline void tb376fc_pwrkey_encode_reply(
    int valid,
    uint8_t out_reply[4],
    uint16_t *out_len,
    uint8_t *out_is_error) {
    if (out_len) *out_len = 0U;
    if (out_is_error) *out_is_error = 1U;
    if (!out_reply) {
        return;
    }
    if (valid != 0) {
        out_reply[0] = (uint8_t)'O';
        out_reply[1] = (uint8_t)'K';
        out_reply[2] = (uint8_t)'K';
        out_reply[3] = (uint8_t)'Y';
        if (out_len) *out_len = TB376FC_USBDBG_PWRKEY_REPLY_OK_LEN;
        if (out_is_error) *out_is_error = 0U;
    } else {
        out_reply[0] = (uint8_t)'E';
        out_reply[1] = (uint8_t)'R';
        out_reply[2] = (uint8_t)'R';
        out_reply[3] = 0U;
        if (out_len) *out_len = TB376FC_USBDBG_PWRKEY_REPLY_ERR_LEN;
        if (out_is_error) *out_is_error = 1U;
    }
}

/* ============================================================================
 * 4. USB DebugLog CMD_OTG_RING_PULL (0x8B, magic "OTGR", reply "OKOG"/"NOOG")
 *    Unified Persistent OTG / DP Alt-Mode Diagnostic Ring Chunking Helper
 * ============================================================================ */
#define TB376FC_USBDBG_CMD_OTG_RING_PULL    UINT8_C(0x8B)
#define TB376FC_USBDBG_PKT_OTG_RING_DATA    UINT8_C(0x08)
#define TB376FC_USBDBG_OTG_PULL_FLAG_LAST   UINT8_C(0x80)
#define TB376FC_USBDBG_OTG_PULL_MAX_DATA    UINT32_C(3520)
/* Full OTGR serialized capacity: 20 B header + 256 * 24 B records = 6,164 B (pad to 6,208 B) */
#define TB376FC_OTG_RING_PULL_BUF_CAP       UINT32_C(6208)

typedef struct Tb376fcOtgRingPullCursor {
    uint32_t active;
    uint32_t offset;
    uint32_t total_bytes;
    uint32_t chunks_emitted;
} Tb376fcOtgRingPullCursor;

static inline int tb376fc_otg_ring_pull_is_valid_req(const uint8_t *payload, uint16_t payload_len) {
    if (!payload || payload_len != 4U) {
        return 0;
    }
    return (payload[0] == (uint8_t)'O' &&
            payload[1] == (uint8_t)'T' &&
            payload[2] == (uint8_t)'G' &&
            payload[3] == (uint8_t)'R') ? 1 : 0;
}

static inline void tb376fc_otg_ring_pull_encode_reply(
    uint32_t total_bytes,
    uint8_t out_reply[8],
    uint8_t *out_is_error) {
    if (!out_reply) {
        return;
    }
    if (total_bytes > 0U && total_bytes <= TB376FC_OTG_RING_PULL_BUF_CAP) {
        out_reply[0] = (uint8_t)'O';
        out_reply[1] = (uint8_t)'K';
        out_reply[2] = (uint8_t)'O';
        out_reply[3] = (uint8_t)'G';
        out_reply[4] = (uint8_t)(total_bytes & 0xffU);
        out_reply[5] = (uint8_t)((total_bytes >> 8U) & 0xffU);
        out_reply[6] = (uint8_t)((total_bytes >> 16U) & 0xffU);
        out_reply[7] = (uint8_t)((total_bytes >> 24U) & 0xffU);
        if (out_is_error) *out_is_error = 0U;
    } else {
        out_reply[0] = (uint8_t)'N';
        out_reply[1] = (uint8_t)'O';
        out_reply[2] = (uint8_t)'O';
        out_reply[3] = (uint8_t)'G';
        out_reply[4] = 0U;
        out_reply[5] = 0U;
        out_reply[6] = 0U;
        out_reply[7] = 0U;
        if (out_is_error) *out_is_error = 1U;
    }
}

static inline void tb376fc_otg_ring_pull_begin(
    Tb376fcOtgRingPullCursor *cur,
    uint32_t total_bytes) {
    if (!cur) {
        return;
    }
    cur->offset = 0U;
    cur->chunks_emitted = 0U;
    if (total_bytes > 0U && total_bytes <= TB376FC_OTG_RING_PULL_BUF_CAP) {
        cur->total_bytes = total_bytes;
        cur->active = 1U;
    } else {
        cur->total_bytes = 0U;
        cur->active = 0U;
    }
}

static inline int tb376fc_otg_ring_pull_next_chunk(
    Tb376fcOtgRingPullCursor *cur,
    const uint8_t *src_buf,
    uint32_t usbdbg_hdr_bytes,
    uint8_t *out_chunk,
    uint32_t out_chunk_cap,
    uint32_t *out_payload_len,
    uint8_t *out_flags) {
    uint32_t rem = 0U;
    uint32_t max_take = TB376FC_USBDBG_OTG_PULL_MAX_DATA;
    uint32_t take = 0U;
    uint32_t i = 0U;
    int is_last = 0;

    if (out_payload_len) *out_payload_len = 0U;
    if (out_flags) *out_flags = 0U;
    if (!cur || !src_buf || !out_chunk || out_chunk_cap < 5U) {
        return 0;
    }
    if (cur->active == 0U || cur->offset >= cur->total_bytes ||
        cur->total_bytes > TB376FC_OTG_RING_PULL_BUF_CAP) {
        cur->active = 0U;
        return 0;
    }

    if (out_chunk_cap - 4U < max_take) {
        max_take = out_chunk_cap - 4U;
    }
    rem = cur->total_bytes - cur->offset;
    take = (rem > max_take) ? max_take : rem;

    /* Avoid exact 512-byte USB Bulk HS MPS multiple so every frame terminates cleanly without ZLP */
    if (((usbdbg_hdr_bytes + 4U + take) & 511U) == 0U && take > 1U) {
        take -= 1U;
    }

    out_chunk[0] = (uint8_t)(cur->offset & 0xffU);
    out_chunk[1] = (uint8_t)((cur->offset >> 8U) & 0xffU);
    out_chunk[2] = (uint8_t)((cur->offset >> 16U) & 0xffU);
    out_chunk[3] = (uint8_t)((cur->offset >> 24U) & 0xffU);
    for (i = 0U; i < take; ++i) {
        out_chunk[4U + i] = src_buf[cur->offset + i];
    }

    cur->offset += take;
    cur->chunks_emitted++;
    is_last = (cur->offset >= cur->total_bytes) ? 1 : 0;
    if (is_last) {
        cur->active = 0U;
    }
    if (out_payload_len) *out_payload_len = 4U + take;
    if (out_flags) *out_flags = is_last ? TB376FC_USBDBG_OTG_PULL_FLAG_LAST : 0U;
    return 1;
}

/* ============================================================================
 * 6. USB DebugLog CMD_E2E_RING_PULL (0x8D, magic "E2ER", reply "OKE2"/"NOE2")
 *    Persistent 128-entry CRC-32 E2E Probe Ring Puller (PKT 0x0A chunks)
 * ============================================================================ */
#define TB376FC_USBDBG_CMD_E2E_RING_PULL    UINT8_C(0x8D)
#define TB376FC_USBDBG_PKT_E2E_RING_DATA    UINT8_C(0x0A)
#define TB376FC_USBDBG_E2E_PULL_FLAG_LAST   UINT8_C(0x80)
#define TB376FC_USBDBG_E2E_PULL_MAX_DATA    UINT32_C(3520)
/* Full E2ER serialized capacity: 20 B header + 128 * 176 B records = 22,548 B (pad to 23,072 B) */
#define TB376FC_E2E_RING_PULL_BUF_CAP       UINT32_C(23072)

typedef struct Tb376fcE2eRingPullCursor {
    uint32_t active;
    uint32_t offset;
    uint32_t total_bytes;
    uint32_t chunks_emitted;
} Tb376fcE2eRingPullCursor;

static inline int tb376fc_e2e_ring_pull_is_valid_req(const uint8_t *payload, uint16_t payload_len) {
    if (!payload || payload_len != 4U) {
        return 0;
    }
    return (payload[0] == (uint8_t)'E' &&
            payload[1] == (uint8_t)'2' &&
            payload[2] == (uint8_t)'E' &&
            payload[3] == (uint8_t)'R') ? 1 : 0;
}

static inline void tb376fc_e2e_ring_pull_encode_reply(
    uint32_t total_bytes,
    uint8_t out_reply[8],
    uint8_t *out_is_error) {
    if (!out_reply) {
        return;
    }
    if (total_bytes > 0U && total_bytes <= TB376FC_E2E_RING_PULL_BUF_CAP) {
        out_reply[0] = (uint8_t)'O';
        out_reply[1] = (uint8_t)'K';
        out_reply[2] = (uint8_t)'E';
        out_reply[3] = (uint8_t)'2';
        out_reply[4] = (uint8_t)(total_bytes & 0xffU);
        out_reply[5] = (uint8_t)((total_bytes >> 8U) & 0xffU);
        out_reply[6] = (uint8_t)((total_bytes >> 16U) & 0xffU);
        out_reply[7] = (uint8_t)((total_bytes >> 24U) & 0xffU);
        if (out_is_error) *out_is_error = 0U;
    } else {
        out_reply[0] = (uint8_t)'N';
        out_reply[1] = (uint8_t)'O';
        out_reply[2] = (uint8_t)'E';
        out_reply[3] = (uint8_t)'2';
        out_reply[4] = 0U;
        out_reply[5] = 0U;
        out_reply[6] = 0U;
        out_reply[7] = 0U;
        if (out_is_error) *out_is_error = 1U;
    }
}

static inline void tb376fc_e2e_ring_pull_begin(
    Tb376fcE2eRingPullCursor *cur,
    uint32_t total_bytes) {
    if (!cur) {
        return;
    }
    cur->offset = 0U;
    cur->chunks_emitted = 0U;
    if (total_bytes > 0U && total_bytes <= TB376FC_E2E_RING_PULL_BUF_CAP) {
        cur->total_bytes = total_bytes;
        cur->active = 1U;
    } else {
        cur->total_bytes = 0U;
        cur->active = 0U;
    }
}

static inline int tb376fc_e2e_ring_pull_next_chunk(
    Tb376fcE2eRingPullCursor *cur,
    const uint8_t *src_buf,
    uint32_t usbdbg_hdr_bytes,
    uint8_t *out_chunk,
    uint32_t out_chunk_cap,
    uint32_t *out_payload_len,
    uint8_t *out_flags) {
    uint32_t rem = 0U;
    uint32_t max_take = TB376FC_USBDBG_E2E_PULL_MAX_DATA;
    uint32_t take = 0U;
    uint32_t i = 0U;
    int is_last = 0;

    if (out_payload_len) *out_payload_len = 0U;
    if (out_flags) *out_flags = 0U;
    if (!cur || !src_buf || !out_chunk || out_chunk_cap < 5U) {
        return 0;
    }
    if (cur->active == 0U || cur->offset >= cur->total_bytes ||
        cur->total_bytes > TB376FC_E2E_RING_PULL_BUF_CAP) {
        cur->active = 0U;
        return 0;
    }

    if (out_chunk_cap - 4U < max_take) {
        max_take = out_chunk_cap - 4U;
    }
    rem = cur->total_bytes - cur->offset;
    take = (rem > max_take) ? max_take : rem;

    /* Avoid exact 512-byte USB Bulk HS MPS multiple so every frame terminates cleanly without ZLP */
    if (((usbdbg_hdr_bytes + 4U + take) & 511U) == 0U && take > 1U) {
        take -= 1U;
    }

    out_chunk[0] = (uint8_t)(cur->offset & 0xffU);
    out_chunk[1] = (uint8_t)((cur->offset >> 8U) & 0xffU);
    out_chunk[2] = (uint8_t)((cur->offset >> 16U) & 0xffU);
    out_chunk[3] = (uint8_t)((cur->offset >> 24U) & 0xffU);
    for (i = 0U; i < take; ++i) {
        out_chunk[4U + i] = src_buf[cur->offset + i];
    }

    cur->offset += take;
    cur->chunks_emitted++;
    is_last = (cur->offset >= cur->total_bytes) ? 1 : 0;
    if (is_last) {
        cur->active = 0U;
    }
    if (out_payload_len) *out_payload_len = 4U + take;
    if (out_flags) *out_flags = is_last ? TB376FC_USBDBG_E2E_PULL_FLAG_LAST : 0U;
    return 1;
}

/* ============================================================================
 * 7. Cover-Wake Zero-Swallow SpmiKeys Injection Guard
 *    & 600 ms Global Inter-Source Wake Cooldown (+0 B __DATA)
 * ============================================================================ */
#define TB376FC_T4_KEYS_WAKE_COOLDOWN_MS      UINT32_C(600)
#define TB376FC_T4_KEYS_FIRST_TICK_MAX_DT_MS  UINT32_C(10)
#define TB376FC_T4_KEYS_ERR_WAKE_COOLDOWN     (-11)

typedef struct Tb376fcT4KeysInjectGuard {
    uint64_t inject_armed_ms;
    uint64_t last_wake_inject_ms;
    uint8_t  inject_first_tick_pending;
    uint8_t  has_last_wake_inject;
    uint8_t  reserved[6];
} Tb376fcT4KeysInjectGuard;

static inline void tb376fc_t4_keys_inject_guard_init(Tb376fcT4KeysInjectGuard *g) {
    uint32_t i = 0U;
    if (!g) {
        return;
    }
    g->inject_armed_ms = 0ULL;
    g->last_wake_inject_ms = 0ULL;
    g->inject_first_tick_pending = 0U;
    g->has_last_wake_inject = 0U;
    for (i = 0U; i < 6U; ++i) {
        g->reserved[i] = 0U;
    }
}

/* RC7: Enforce 600 ms global inter-source wake cooldown while display is OFF (panel_on == 0)
 * so concurrent Hall + Touch LPWG wake injections can never issue back-to-back Power toggles. */
static inline int tb376fc_t4_keys_wake_cooldown_active(
    const Tb376fcT4KeysInjectGuard *g,
    uint32_t is_power_mask,
    uint32_t panel_on,
    uint64_t now_ms,
    uint32_t *out_elapsed_ms) {
    if (out_elapsed_ms) {
        *out_elapsed_ms = 0U;
    }
    if (!g || is_power_mask == 0U || panel_on != 0U || g->has_last_wake_inject == 0U) {
        return 0;
    }
    if (now_ms >= g->last_wake_inject_ms) {
        const uint64_t elapsed = now_ms - g->last_wake_inject_ms;
        if (elapsed < (uint64_t)TB376FC_T4_KEYS_WAKE_COOLDOWN_MS) {
            if (out_elapsed_ms) {
                *out_elapsed_ms = (uint32_t)elapsed;
            }
            return 1;
        }
    }
    return 0;
}

static inline void tb376fc_t4_keys_inject_note_armed(
    Tb376fcT4KeysInjectGuard *g,
    uint32_t is_power_mask,
    uint32_t panel_on,
    uint64_t now_ms) {
    if (!g) {
        return;
    }
    g->inject_armed_ms = now_ms;
    g->inject_first_tick_pending = 1U;
    if (panel_on == 0U && is_power_mask != 0U) {
        g->last_wake_inject_ms = now_ms;
        g->has_last_wake_inject = 1U;
    } else if (panel_on != 0U) {
        g->has_last_wake_inject = 0U;
    }
}

/* RC2: Never consume pollMs=200ms (or 40ms) on tick 0 of a newly armed injection.
 * Clamps first-tick consume dt to <= 10 ms and <= elapsed since inject_armed_ms,
 * and caps any active-injection tick to <= 10 ms so 80 ms / 40 ms presses always cross
 * the 20 ms debounce threshold cleanly without ever being swallowed. */
static inline uint32_t tb376fc_t4_keys_compute_inject_dt_ms(
    Tb376fcT4KeysInjectGuard *g,
    uint32_t remaining_ms,
    uint32_t poll_ms,
    int woke_early,
    int usb_pwrkey_req,
    int hall_standby_act,
    uint64_t now_ms) {
    uint32_t dt = (woke_early || usb_pwrkey_req || hall_standby_act)
        ? TB376FC_T4_KEYS_FIRST_TICK_MAX_DT_MS
        : poll_ms;
    if (remaining_ms > 0U) {
        if (g && g->inject_first_tick_pending != 0U) {
            g->inject_first_tick_pending = 0U;
            if (dt > TB376FC_T4_KEYS_FIRST_TICK_MAX_DT_MS) {
                dt = TB376FC_T4_KEYS_FIRST_TICK_MAX_DT_MS;
            }
            if (now_ms >= g->inject_armed_ms) {
                const uint64_t elapsed = now_ms - g->inject_armed_ms;
                if (elapsed < (uint64_t)dt) {
                    dt = (uint32_t)elapsed;
                }
            }
        } else if (dt > TB376FC_T4_KEYS_FIRST_TICK_MAX_DT_MS) {
            dt = TB376FC_T4_KEYS_FIRST_TICK_MAX_DT_MS;
        }
    } else if (g) {
        g->inject_first_tick_pending = 0U;
    }
    return dt;
}

static inline uint32_t tb376fc_t4_keys_compute_state_dt_ms(
    uint32_t poll_ms,
    uint8_t effective_mask,
    uint8_t stable_mask,
    uint8_t inject_mask,
    int woke_early,
    int usb_pwrkey_req,
    int hall_standby_act) {
    const uint32_t base_dt =
        (woke_early || usb_pwrkey_req || hall_standby_act || inject_mask != 0U)
            ? TB376FC_T4_KEYS_FIRST_TICK_MAX_DT_MS
            : poll_ms;
    if (poll_ms > TB376FC_T4_KEYS_FIRST_TICK_MAX_DT_MS && effective_mask != stable_mask) {
        return TB376FC_T4_KEYS_FIRST_TICK_MAX_DT_MS;
    }
    return base_dt;
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* TB376FC_STANDBY_AUDIO_POWER_H */
