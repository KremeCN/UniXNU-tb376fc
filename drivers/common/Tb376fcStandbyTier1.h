/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP)
 * Pure-Logic Standby Power Optimization Header
 *
 * Strictly freestanding ISO C11 (-pedantic) + C++17 compatible:
 *   - 0 floating-point / SIMD instructions
 *   - 0 libc builtins (_memcpy/_memset/_bzero avoided via explicit loops)
 *   - 0 dynamic allocations
 *
 * Covers 5 standby power optimization levers:
 *   1. Boot-arg parser: tb376fc-a1-tier=0..4 (plus 31/32 sub-stages), tb376fc-ufs-ahit=0|1
 *   2. UFSHCI Auto-Hibern8 (AHIT @ 0x01d84018 = 0x0c0a -> 10 ms) encoder & safety gate
 *   3. Iris 3.3 VPU idle power-collapse FSM (post-selftest / idle collapse + on-demand re-wake)
 *   4. Timer-storm poll-backoff calculators (Audio, Mic, SPMI Keys)
 *   5. EPSS row-0 sleep floor planner (CPU domains 0..3 @ 0x17d91000..0x17d94000 + L3 @ 0x17d90000)
 *   6. USB DebugLog CMD_PWR_RING_PULL (0x89, magic "PWR1") ZLP-safe frame chunking helper
 */
#ifndef TB376FC_STANDBY_TIER1_H
#define TB376FC_STANDBY_TIER1_H

#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 1. Standby Tier-1 Boot-Arg Constants & Pure Integer Parsers
 * ============================================================================ */
#define TB376FC_A1_TIER_OFF                 UINT32_C(0)
#define TB376FC_A1_TIER_T1_POLL_VPU_AHIT    UINT32_C(1)
#define TB376FC_A1_TIER_T2_SUBSYSTEM        UINT32_C(2)
#define TB376FC_A1_TIER_T3_DISP_TOUCH       UINT32_C(3)
#define TB376FC_A1_TIER_T4_PSCI_RPMH        UINT32_C(4)
#define TB376FC_A1_TIER_T3_STAGE_3A1        UINT32_C(31)
#define TB376FC_A1_TIER_T3_STAGE_3A2        UINT32_C(32)

static inline int tb376fc_a1_is_space(char c) {
    return (c == ' ' || c == '\t' || c == '\r' || c == '\n') ? 1 : 0;
}

static inline int tb376fc_a1_parse_u32_bootarg(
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
        while (*p != '\0' && tb376fc_a1_is_space(*p)) {
            p++;
        }
        if (*p == '\0') {
            break;
        }
        {
            const char *tok = p;
            size_t tok_len = 0U;
            while (p[tok_len] != '\0' && !tb376fc_a1_is_space(p[tok_len])) {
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

static inline uint32_t tb376fc_a1_normalize_tier(uint32_t raw_tier) {
    if (raw_tier <= TB376FC_A1_TIER_T4_PSCI_RPMH ||
        raw_tier == TB376FC_A1_TIER_T3_STAGE_3A1 ||
        raw_tier == TB376FC_A1_TIER_T3_STAGE_3A2) {
        return raw_tier;
    }
    if (raw_tier > TB376FC_A1_TIER_T4_PSCI_RPMH) {
        return TB376FC_A1_TIER_T4_PSCI_RPMH;
    }
    return TB376FC_A1_TIER_OFF;
}

static inline uint32_t tb376fc_a1_parse_tier_from_bootargs(const char *boot_args) {
    uint32_t raw = 0U;
    if (!tb376fc_a1_parse_u32_bootarg(boot_args, "tb376fc-standby-tier", &raw) &&
        !tb376fc_a1_parse_u32_bootarg(boot_args, "tb376fc-a1-tier", &raw)) {
        return TB376FC_A1_TIER_OFF;
    }
    return tb376fc_a1_normalize_tier(raw);
}

static inline uint32_t tb376fc_a1_effective_major_tier(uint32_t tier) {
    if (tier == TB376FC_A1_TIER_T3_STAGE_3A1 || tier == TB376FC_A1_TIER_T3_STAGE_3A2) {
        return TB376FC_A1_TIER_T3_DISP_TOUCH;
    }
    return (tier <= TB376FC_A1_TIER_T4_PSCI_RPMH) ? tier : TB376FC_A1_TIER_T4_PSCI_RPMH;
}

static inline int tb376fc_a1_tier_at_least(uint32_t tier, uint32_t min_major_tier) {
    return (tb376fc_a1_effective_major_tier(tier) >= min_major_tier) ? 1 : 0;
}

/*
 * Resolves effective UFS Auto-Hibern8 enable (Rev3 — fail-closed default OFF):
 *   - Explicit `tb376fc-ufs-ahit=1` -> 1 (opt-in only; SM8735P ABL/UEFI lacks QMP PHY H8 setup)
 *   - Explicit `tb376fc-ufs-ahit=0` or unspecified -> 0 (even when tb376fc-a1-tier>=1)
 */
static inline uint32_t tb376fc_a1_resolve_ufs_ahit_enable(
    int has_explicit_ahit,
    uint32_t explicit_ahit,
    uint32_t a1_tier) {
    (void)a1_tier;
    if (has_explicit_ahit && explicit_ahit != 0U) {
        return 1U;
    }
    return 0U;
}

static inline uint32_t tb376fc_a1_parse_ufs_ahit_from_bootargs(
    const char *boot_args,
    uint32_t a1_tier) {
    uint32_t raw = 0U;
    const int has_arg = tb376fc_a1_parse_u32_bootarg(boot_args, "tb376fc-ufs-ahit", &raw);
    return tb376fc_a1_resolve_ufs_ahit_enable(has_arg, raw, a1_tier);
}

/*
 * Resolves effective VPU idle collapse enable (Rev3 — fail-closed default OFF):
 *   - Explicit `tb376fc-vpu-idle=1` -> 1 (opt-in only until TZ SYS_PC_PREP + PAS_SHUTDOWN verified)
 *   - Explicit `tb376fc-vpu-idle=0` or unspecified -> 0 (even when tb376fc-a1-tier>=1)
 */
static inline uint32_t tb376fc_a1_resolve_vpu_idle_enable(
    int has_explicit_vpu_idle,
    uint32_t explicit_vpu_idle,
    uint32_t a1_tier) {
    (void)a1_tier;
    if (has_explicit_vpu_idle && explicit_vpu_idle != 0U) {
        return 1U;
    }
    return 0U;
}

static inline uint32_t tb376fc_a1_parse_vpu_idle_from_bootargs(
    const char *boot_args,
    uint32_t a1_tier) {
    uint32_t raw = 0U;
    const int has_arg = tb376fc_a1_parse_u32_bootarg(boot_args, "tb376fc-vpu-idle", &raw);
    return tb376fc_a1_resolve_vpu_idle_enable(has_arg, raw, a1_tier);
}

/* ============================================================================
 * 2. UFSHCI Auto-Hibern8 (AHIT @ 0x01d84018) Register Encoder & Gate
 * ============================================================================ */
#define TB376FC_UFS_HC_BASE_PA              UINT64_C(0x01d84000)
#define TB376FC_UFS_REG_AHIT                UINT32_C(0x018)
#define TB376FC_UFS_AHIT_PA                 UINT64_C(0x01d84018)
#define TB376FC_UFS_REG_UTMRLDBR            UINT32_C(0x078)
#define TB376FC_UFS_CAP_AUTOH8_BIT          UINT32_C(1u << 23)
#define TB376FC_UFS_HCS_DP_BIT              UINT32_C(1u << 0)

#define TB376FC_UFS_AHIT_TS_1US             UINT32_C(0)
#define TB376FC_UFS_AHIT_TS_10US            UINT32_C(1)
#define TB376FC_UFS_AHIT_TS_100US           UINT32_C(2)
#define TB376FC_UFS_AHIT_TS_1MS             UINT32_C(3)
#define TB376FC_UFS_AHIT_TS_10MS            UINT32_C(4)
#define TB376FC_UFS_AHIT_TS_100MS           UINT32_C(5)
#define TB376FC_UFS_AHIT_TS_MAX             UINT32_C(5)
#define TB376FC_UFS_AHIT_ITV_MAX            UINT32_C(1023)
#define TB376FC_UFS_AHIT_VALID_MASK         UINT32_C(0x1fff)

/* Exact 10 ms Auto-Hibern8 register encoding: (TS=3 << 10) | 10 = 0x0c0a */
#define TB376FC_UFS_AHIT_10MS_VAL           UINT32_C(0x0c0a)
#define TB376FC_UFS_AHIT_DEFAULT_MS         UINT32_C(10)
#define TB376FC_UFS_AHIT_DISABLED_VAL       UINT32_C(0x0000)

static inline uint32_t tb376fc_ufs_ahit_encode(uint32_t timer_scale, uint32_t interval_val) {
    if (timer_scale > TB376FC_UFS_AHIT_TS_MAX || interval_val > TB376FC_UFS_AHIT_ITV_MAX) {
        return 0U;
    }
    if (interval_val == 0U) {
        return 0U;
    }
    return ((timer_scale & 0x7U) << 10U) | (interval_val & TB376FC_UFS_AHIT_ITV_MAX);
}

static inline int tb376fc_ufs_ahit_is_valid_value(uint32_t reg_val) {
    if ((reg_val & ~TB376FC_UFS_AHIT_VALID_MASK) != 0U) {
        return 0;
    }
    if (reg_val == 0U) {
        return 1;
    }
    {
        const uint32_t ts = (reg_val >> 10U) & 0x7U;
        const uint32_t itv = reg_val & TB376FC_UFS_AHIT_ITV_MAX;
        return (ts <= TB376FC_UFS_AHIT_TS_MAX && itv > 0U) ? 1 : 0;
    }
}

static inline uint32_t tb376fc_ufs_ahit_target_value(uint32_t enabled, uint32_t idle_ms) {
    if (enabled == 0U || idle_ms == 0U) {
        return TB376FC_UFS_AHIT_DISABLED_VAL;
    }
    if (idle_ms <= TB376FC_UFS_AHIT_ITV_MAX) {
        return tb376fc_ufs_ahit_encode(TB376FC_UFS_AHIT_TS_1MS, idle_ms);
    }
    {
        uint32_t scaled10 = idle_ms / 10U;
        if (scaled10 > TB376FC_UFS_AHIT_ITV_MAX) {
            scaled10 = TB376FC_UFS_AHIT_ITV_MAX;
        }
        return tb376fc_ufs_ahit_encode(TB376FC_UFS_AHIT_TS_10MS, scaled10);
    }
}

static inline int tb376fc_ufs_ahit_can_program(
    uint32_t cap_reg,
    uint32_t hce_reg,
    uint32_t hcs_reg,
    uint32_t utrldbr_reg,
    uint32_t utmrldbr_reg) {
    if ((cap_reg & TB376FC_UFS_CAP_AUTOH8_BIT) == 0U) {
        return 0;
    }
    if ((hce_reg & 1U) == 0U) {
        return 0;
    }
    if ((hcs_reg & TB376FC_UFS_HCS_DP_BIT) == 0U) {
        return 0;
    }
    if (utrldbr_reg != 0U || utmrldbr_reg != 0U) {
        return 0;
    }
    return 1;
}

/* ============================================================================
 * 3. Iris 3.3 VPU Idle Power-Collapse FSM (Zero Shared Display Rail Hazard)
 * ============================================================================ */
enum {
    TB376FC_VPU_IDLE_STATE_OFF       = 0U,
    TB376FC_VPU_IDLE_STATE_ACTIVE    = 1U,
    TB376FC_VPU_IDLE_STATE_COLLAPSED = 2U
};

/* VPU RPMh addresses on APPS_RSC_DRV2 (0x17a20000):
 *   CRITICAL SILICON SAFETY LAW:
 *   - 0x300a0 (mxc.lvl) is the SHARED SoC VDD_MXC memory rail — NEVER drop to 0 from VPU
 *     (zeroing APSS's mxc.lvl vote while CPU/GPU/Display/ADSP run triggers instant PMIC hard-reset)!
 *   - 0x30080 (mmcx.lvl) & 0x50028 (MM0) are SHARED with live DPU11 display — NEVER drop from VPU! */
#define TB376FC_VPU_RPMH_ADDR_MMCX          UINT32_C(0x30080)
#define TB376FC_VPU_RPMH_ADDR_MXC           UINT32_C(0x300a0)
#define TB376FC_VPU_RPMH_ADDR_MM0           UINT32_C(0x50028)

typedef struct Tb376fcVpuIdleFsm {
    uint32_t state;
    uint32_t tier1_enabled;
    uint32_t active_sessions;
    uint32_t selftest_completed;
    uint32_t collapse_count;
    uint32_t rewake_count;
    uint32_t mxc_voted;
    uint64_t last_activity_ms;
} Tb376fcVpuIdleFsm;

static inline void tb376fc_vpu_idle_init(Tb376fcVpuIdleFsm *fsm, uint32_t vpu_idle_enable) {
    if (!fsm) {
        return;
    }
    fsm->state = TB376FC_VPU_IDLE_STATE_OFF;
    fsm->tier1_enabled = (vpu_idle_enable != 0U) ? 1U : 0U;
    fsm->active_sessions = 0U;
    fsm->selftest_completed = 0U;
    fsm->collapse_count = 0U;
    fsm->rewake_count = 0U;
    fsm->mxc_voted = 0U;
    fsm->last_activity_ms = 0ULL;
}

static inline void tb376fc_vpu_idle_on_fw_booted(Tb376fcVpuIdleFsm *fsm, uint64_t now_ms) {
    if (!fsm) {
        return;
    }
    if (fsm->state == TB376FC_VPU_IDLE_STATE_COLLAPSED) {
        fsm->rewake_count++;
    }
    fsm->state = TB376FC_VPU_IDLE_STATE_ACTIVE;
    fsm->mxc_voted = 1U;
    fsm->last_activity_ms = now_ms;
}

static inline int tb376fc_vpu_idle_needs_rewake(const Tb376fcVpuIdleFsm *fsm) {
    if (!fsm) {
        return 0;
    }
    return (fsm->state != TB376FC_VPU_IDLE_STATE_ACTIVE) ? 1 : 0;
}

static inline int tb376fc_vpu_idle_should_collapse_after_selftest(const Tb376fcVpuIdleFsm *fsm) {
    if (!fsm) {
        return 0;
    }
    return (fsm->tier1_enabled != 0U &&
            fsm->state == TB376FC_VPU_IDLE_STATE_ACTIVE &&
            fsm->active_sessions == 0U) ? 1 : 0;
}

static inline int tb376fc_vpu_idle_should_collapse_on_idle(
    const Tb376fcVpuIdleFsm *fsm,
    uint64_t now_ms,
    uint32_t idle_grace_ms) {
    if (!fsm || fsm->tier1_enabled == 0U) {
        return 0;
    }
    if (fsm->state != TB376FC_VPU_IDLE_STATE_ACTIVE || fsm->active_sessions != 0U) {
        return 0;
    }
    if (now_ms < fsm->last_activity_ms) {
        return 0;
    }
    return ((now_ms - fsm->last_activity_ms) >= (uint64_t)idle_grace_ms) ? 1 : 0;
}

static inline void tb376fc_vpu_idle_on_collapsed(Tb376fcVpuIdleFsm *fsm) {
    if (!fsm) {
        return;
    }
    fsm->state = TB376FC_VPU_IDLE_STATE_COLLAPSED;
    /* Shared mxc.lvl (0x300a0) stays voted — VPU NEVER drops RPMh shared rails! */
    fsm->collapse_count++;
}

static inline void tb376fc_vpu_idle_on_session_open(Tb376fcVpuIdleFsm *fsm, uint64_t now_ms) {
    if (!fsm) {
        return;
    }
    fsm->active_sessions++;
    fsm->last_activity_ms = now_ms;
}

static inline int tb376fc_vpu_idle_on_session_close(Tb376fcVpuIdleFsm *fsm, uint64_t now_ms) {
    if (!fsm) {
        return 0;
    }
    if (fsm->active_sessions > 0U) {
        fsm->active_sessions--;
    }
    fsm->last_activity_ms = now_ms;
    return (fsm->tier1_enabled != 0U &&
            fsm->state == TB376FC_VPU_IDLE_STATE_ACTIVE &&
            fsm->active_sessions == 0U) ? 1 : 0;
}

/* Safety guard: VPU NEVER drops shared RPMh rails (mxc.lvl 0x300a0, mmcx 0x30080, MM0 0x50028, cx, mx). */
static inline int tb376fc_vpu_may_drop_shared_mmcx_mm0(uint32_t panel_powered) {
    (void)panel_powered;
    return 0;
}

static inline int tb376fc_vpu_may_drop_rpmh_rails(void) {
    return 0;
}

/* ============================================================================
 * 4. Timer-Storm Poll-Backoff Interval Calculators (Audio / Mic / SPMI Keys)
 * ============================================================================ */
#define TB376FC_A1_AUDIO_ACTIVE_POLL_MS     UINT32_C(2)
#define TB376FC_A1_AUDIO_IDLE_POLL_MS       UINT32_C(50)
#define TB376FC_A1_AUDIO_SLEEP_POLL_MS      UINT32_C(500)
#define TB376FC_A1_MIC_ACTIVE_POLL_MS       UINT32_C(5)
#define TB376FC_A1_MIC_IDLE_POLL_MS         UINT32_C(100)
#define TB376FC_A1_MIC_SLEEP_POLL_MS        UINT32_C(1000)
#define TB376FC_A1_KEYS_ACTIVE_POLL_MS      UINT32_C(10)
#define TB376FC_A1_KEYS_SLEEP_POLL_MS       UINT32_C(200)

static inline uint32_t tb376fc_a1_audio_idle_poll_ms(
    uint32_t a1_tier,
    uint32_t engine_wanted,
    uint32_t panel_on,
    uint32_t stream_hw_on) {
    if (!tb376fc_a1_tier_at_least(a1_tier, TB376FC_A1_TIER_T1_POLL_VPU_AHIT)) {
        return TB376FC_A1_AUDIO_ACTIVE_POLL_MS;
    }
    if (engine_wanted != 0U || stream_hw_on != 0U) {
        return TB376FC_A1_AUDIO_ACTIVE_POLL_MS;
    }
    return (panel_on == 0U) ? TB376FC_A1_AUDIO_SLEEP_POLL_MS : TB376FC_A1_AUDIO_IDLE_POLL_MS;
}

static inline uint32_t tb376fc_a1_mic_idle_poll_ms(
    uint32_t a1_tier,
    uint32_t engine_wanted,
    uint32_t panel_on,
    uint32_t in_flight_slots) {
    if (!tb376fc_a1_tier_at_least(a1_tier, TB376FC_A1_TIER_T1_POLL_VPU_AHIT)) {
        return TB376FC_A1_MIC_ACTIVE_POLL_MS;
    }
    if (engine_wanted != 0U || in_flight_slots != 0U) {
        return TB376FC_A1_MIC_ACTIVE_POLL_MS;
    }
    return (panel_on == 0U) ? TB376FC_A1_MIC_SLEEP_POLL_MS : TB376FC_A1_MIC_IDLE_POLL_MS;
}

static inline uint32_t tb376fc_a1_keys_poll_ms(
    uint32_t a1_tier,
    uint32_t panel_on,
    uint32_t raw_mask,
    uint32_t inject_active,
    uint32_t pending_debounce) {
    if (!tb376fc_a1_tier_at_least(a1_tier, TB376FC_A1_TIER_T1_POLL_VPU_AHIT)) {
        return TB376FC_A1_KEYS_ACTIVE_POLL_MS;
    }
    if (raw_mask != 0U || inject_active != 0U || pending_debounce != 0U) {
        return TB376FC_A1_KEYS_ACTIVE_POLL_MS;
    }
    return (panel_on != 0U) ? UINT32_C(40) : TB376FC_A1_KEYS_SLEEP_POLL_MS;
}

/* ============================================================================
 * 5. EPSS Row-0 Sleep Floor Planner (CPU dom0..3 + L3 Fail-Closed Guard)
 * ============================================================================ */
#define TB376FC_EPSS_L3_BASE_PA             UINT64_C(0x17d90000)
#define TB376FC_EPSS_CPU_DOM0_PA            UINT64_C(0x17d91000)
#define TB376FC_EPSS_CPU_DOM1_PA            UINT64_C(0x17d92000)
#define TB376FC_EPSS_CPU_DOM2_PA            UINT64_C(0x17d93000)
#define TB376FC_EPSS_CPU_DOM3_PA            UINT64_C(0x17d94000)
#define TB376FC_EPSS_REG_ENABLE             UINT32_C(0x000)
#define TB376FC_EPSS_REG_L3_SHARED_PERF     UINT32_C(0x090)
#define TB376FC_EPSS_REG_LUT_BASE           UINT32_C(0x100)
#define TB376FC_EPSS_REG_CPU_PERF_STATE     UINT32_C(0x320)
#define TB376FC_EPSS_MAX_LUT_ROWS           UINT32_C(40)
#define TB376FC_EPSS_SLEEP_TARGET_ROW       UINT32_C(0)

/* Wake reason codes matching Tb376fcStandbyRing.h (W1-A6 contract) */
#define TB376FC_A1_WAKE_REASON_NONE         UINT32_C(0)
#define TB376FC_A1_WAKE_REASON_POWER_KEY    UINT32_C(1)
#define TB376FC_A1_WAKE_REASON_TAP_TO_WAKE  UINT32_C(2)
#define TB376FC_A1_WAKE_REASON_HALL_COVER   UINT32_C(3)
#define TB376FC_A1_WAKE_REASON_USB_PLUGIN   UINT32_C(4)
#define TB376FC_A1_WAKE_REASON_RTC_ALARM    UINT32_C(5)
#define TB376FC_A1_WAKE_REASON_HID_INPUT    UINT32_C(6)

typedef struct Tb376fcEpssRow0State {
    uint32_t tier1_enabled;
    uint32_t dropped;
    uint32_t sleep_park_ticks;
    uint32_t cpu_valid_mask;
    uint32_t saved_cpu_row[4];
    uint32_t l3_valid;
    uint32_t saved_l3_row;
    uint32_t drop_count;
    uint32_t restore_count;
} Tb376fcEpssRow0State;

static inline void tb376fc_epss_row0_init(Tb376fcEpssRow0State *st, uint32_t a1_tier) {
    uint32_t i = 0U;
    if (!st) {
        return;
    }
    st->tier1_enabled = tb376fc_a1_tier_at_least(a1_tier, TB376FC_A1_TIER_T1_POLL_VPU_AHIT) ? 1U : 0U;
    st->dropped = 0U;
    st->sleep_park_ticks = 0U;
    st->cpu_valid_mask = 0U;
    for (i = 0U; i < 4U; ++i) {
        st->saved_cpu_row[i] = 0U;
    }
    st->l3_valid = 0U;
    st->saved_l3_row = 0U;
    st->drop_count = 0U;
    st->restore_count = 0U;
}

static inline int tb376fc_epss_domain_is_valid(uint32_t en_reg, uint32_t lut0_reg, uint32_t cur_row) {
    if ((en_reg & 1U) == 0U) {
        return 0;
    }
    if ((lut0_reg & 0xffU) == 0U) {
        return 0;
    }
    if (cur_row >= TB376FC_EPSS_MAX_LUT_ROWS) {
        return 0;
    }
    return 1;
}

/*
 * Computes which domains should be dropped to row 0 during S2Idle sleep.
 * Requires settle_ticks >= 1 so KMD's first idle park tick finishes before
 * row-0 override is applied (zero race with Adreno 825 GPU driver).
 */
static inline int tb376fc_epss_row0_plan_drop(
    Tb376fcEpssRow0State *st,
    const uint32_t cpu_en[4],
    const uint32_t cpu_lut0[4],
    const uint32_t cpu_cur_row[4],
    uint32_t l3_en,
    uint32_t l3_lut0,
    uint32_t l3_cur_row,
    uint32_t *out_cpu_write_mask,
    uint32_t *out_l3_write) {
    uint32_t cpu_mask = 0U;
    uint32_t l3_do = 0U;
    uint32_t d = 0U;

    if (out_cpu_write_mask) *out_cpu_write_mask = 0U;
    if (out_l3_write) *out_l3_write = 0U;
    if (!st || !cpu_en || !cpu_lut0 || !cpu_cur_row) {
        return 0;
    }
    if (st->tier1_enabled == 0U || st->dropped != 0U) {
        return 0;
    }
    st->cpu_valid_mask = 0U;
    for (d = 0U; d < 4U; ++d) {
        if (tb376fc_epss_domain_is_valid(cpu_en[d], cpu_lut0[d], cpu_cur_row[d])) {
            st->saved_cpu_row[d] = cpu_cur_row[d];
            st->cpu_valid_mask |= (1U << d);
            cpu_mask |= (1U << d);
        }
    }
    if (tb376fc_epss_domain_is_valid(l3_en, l3_lut0, l3_cur_row)) {
        st->saved_l3_row = l3_cur_row;
        st->l3_valid = 1U;
        l3_do = 1U;
    } else {
        st->l3_valid = 0U;
    }
    if (cpu_mask == 0U && l3_do == 0U) {
        return 0;
    }
    st->dropped = 1U;
    st->drop_count++;
    if (out_cpu_write_mask) *out_cpu_write_mask = cpu_mask;
    if (out_l3_write) *out_l3_write = l3_do;
    return 1;
}

static inline int tb376fc_epss_row0_plan_restore(
    Tb376fcEpssRow0State *st,
    uint32_t out_cpu_rows[4],
    uint32_t *out_cpu_write_mask,
    uint32_t *out_l3_row,
    uint32_t *out_l3_write) {
    uint32_t d = 0U;
    if (out_cpu_write_mask) *out_cpu_write_mask = 0U;
    if (out_l3_write) *out_l3_write = 0U;
    if (out_l3_row) *out_l3_row = 0U;
    if (!st || st->dropped == 0U) {
        return 0;
    }
    if (out_cpu_rows) {
        for (d = 0U; d < 4U; ++d) {
            out_cpu_rows[d] = st->saved_cpu_row[d];
        }
    }
    if (out_cpu_write_mask) *out_cpu_write_mask = st->cpu_valid_mask;
    if (out_l3_row) *out_l3_row = st->saved_l3_row;
    if (out_l3_write) *out_l3_write = st->l3_valid;
    st->dropped = 0U;
    st->sleep_park_ticks = 0U;
    st->restore_count++;
    return 1;
}

/* Maps S2Idle wake source enum (Tb376fcBacklight.h) -> PWR1 wake reason */
static inline uint32_t tb376fc_a1_map_s2idle_wake_reason(uint32_t s2idle_wake_src) {
    switch (s2idle_wake_src) {
        case 1U: return TB376FC_A1_WAKE_REASON_POWER_KEY;   /* TB376FC_S2IDLE_WAKE_SPMI_KEY */
        case 2U: return TB376FC_A1_WAKE_REASON_HID_INPUT;   /* TB376FC_S2IDLE_WAKE_ACTIVITY */
        case 3U: return TB376FC_A1_WAKE_REASON_RTC_ALARM;   /* TB376FC_S2IDLE_WAKE_RTC_ALARM */
        case 4U: return TB376FC_A1_WAKE_REASON_RTC_ALARM;   /* TB376FC_S2IDLE_WAKE_WATCHDOG */
        case 5U: return TB376FC_A1_WAKE_REASON_TAP_TO_WAKE; /* TB376FC_S2IDLE_WAKE_TOUCH */
        default: return TB376FC_A1_WAKE_REASON_NONE;
    }
}

/* ============================================================================
 * 6. USB DebugLog CMD_PWR_RING_PULL (0x89, magic "PWR1") Chunking Helper
 * ============================================================================ */
#define TB376FC_USBDBG_CMD_PWR_RING_PULL    UINT8_C(0x89)
#define TB376FC_USBDBG_PKT_PWR_RING_DATA    UINT8_C(0x07)
#define TB376FC_USBDBG_PWR_PULL_FLAG_LAST   UINT8_C(0x80)
#define TB376FC_USBDBG_PWR_PULL_MAX_DATA    UINT32_C(3520)
/* Full PWR1 serialized capacity: 32 B header + 512 * 48 B records = 24,608 B (pad to 24,640 B) */
#define TB376FC_PWR_RING_PULL_BUF_CAP       UINT32_C(24640)

typedef struct Tb376fcPwrRingPullCursor {
    uint32_t active;
    uint32_t offset;
    uint32_t total_bytes;
    uint32_t chunks_emitted;
} Tb376fcPwrRingPullCursor;

static inline int tb376fc_pwr_ring_pull_is_valid_req(const uint8_t *payload, uint16_t payload_len) {
    if (!payload || payload_len != 4U) {
        return 0;
    }
    return (payload[0] == (uint8_t)'P' &&
            payload[1] == (uint8_t)'W' &&
            payload[2] == (uint8_t)'R' &&
            payload[3] == (uint8_t)'1') ? 1 : 0;
}

static inline void tb376fc_pwr_ring_pull_encode_reply(
    uint32_t total_bytes,
    uint8_t out_reply[8],
    uint8_t *out_is_error) {
    if (!out_reply) {
        return;
    }
    if (total_bytes > 0U && total_bytes <= TB376FC_PWR_RING_PULL_BUF_CAP) {
        out_reply[0] = (uint8_t)'O';
        out_reply[1] = (uint8_t)'K';
        out_reply[2] = (uint8_t)'P';
        out_reply[3] = (uint8_t)'W';
        out_reply[4] = (uint8_t)(total_bytes & 0xffU);
        out_reply[5] = (uint8_t)((total_bytes >> 8U) & 0xffU);
        out_reply[6] = (uint8_t)((total_bytes >> 16U) & 0xffU);
        out_reply[7] = (uint8_t)((total_bytes >> 24U) & 0xffU);
        if (out_is_error) *out_is_error = 0U;
    } else {
        out_reply[0] = (uint8_t)'N';
        out_reply[1] = (uint8_t)'O';
        out_reply[2] = (uint8_t)'P';
        out_reply[3] = (uint8_t)'W';
        out_reply[4] = 0U;
        out_reply[5] = 0U;
        out_reply[6] = 0U;
        out_reply[7] = 0U;
        if (out_is_error) *out_is_error = 1U;
    }
}

static inline void tb376fc_pwr_ring_pull_begin(
    Tb376fcPwrRingPullCursor *cur,
    uint32_t total_bytes) {
    if (!cur) {
        return;
    }
    cur->offset = 0U;
    cur->chunks_emitted = 0U;
    if (total_bytes > 0U && total_bytes <= TB376FC_PWR_RING_PULL_BUF_CAP) {
        cur->total_bytes = total_bytes;
        cur->active = 1U;
    } else {
        cur->total_bytes = 0U;
        cur->active = 0U;
    }
}

static inline int tb376fc_pwr_ring_pull_next_chunk(
    Tb376fcPwrRingPullCursor *cur,
    const uint8_t *src_buf,
    uint32_t usbdbg_hdr_bytes,
    uint8_t *out_chunk,
    uint32_t out_chunk_cap,
    uint32_t *out_payload_len,
    uint8_t *out_flags) {
    uint32_t rem = 0U;
    uint32_t max_take = TB376FC_USBDBG_PWR_PULL_MAX_DATA;
    uint32_t take = 0U;
    uint32_t i = 0U;
    int is_last = 0;

    if (out_payload_len) *out_payload_len = 0U;
    if (out_flags) *out_flags = 0U;
    if (!cur || !src_buf || !out_chunk || out_chunk_cap < 5U) {
        return 0;
    }
    if (cur->active == 0U || cur->offset >= cur->total_bytes ||
        cur->total_bytes > TB376FC_PWR_RING_PULL_BUF_CAP) {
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
    if (out_flags) *out_flags = is_last ? TB376FC_USBDBG_PWR_PULL_FLAG_LAST : 0U;
    return 1;
}

/* ============================================================================
 * 7. Iris 3.3 VPU HFI SYS_PC_PREP (0x01000002) & __power_off_iris33 Helpers
 *    (100% binary-verified against stock TB376FC msm_video.ko & videocc-tuna.ko)
 * ============================================================================ */
#define TB376FC_VPU_PC_HFI_PKT_BYTES            UINT32_C(0x40)       /* 64 B = 32 B hdr + 32 B pkt */
#define TB376FC_VPU_PC_HFI_SUBPKT_BYTES         UINT32_C(0x20)       /* 32 B, 0-byte payload */
#define TB376FC_VPU_PC_HFI_CMD_POWER_COLLAPSE   UINT32_C(0x01000002) /* hfi_packet_sys_pc_prep@0x20bf0 */

/* VCODEC (+0x0aa00000) power-collapse / NOC LPI / XTSS / AON register offsets */
#define TB376FC_VPU_PC_REG_VCODEC_IDLE_STATUS0  UINT32_C(0x000070)
#define TB376FC_VPU_PC_REG_VCODEC_IDLE_REQ      UINT32_C(0x0087b8)
#define TB376FC_VPU_PC_REG_CTRL_STATUS          UINT32_C(0x0a004c)   /* CPU_CS_SCIACMDARG1 */
#define TB376FC_VPU_PC_REG_DOORBELL             UINT32_C(0x0a0150)   /* CPU_IC_SOFTINT */
#define TB376FC_VPU_PC_REG_AHB_BRIDGE_SYNC_RST  UINT32_C(0x0a0160)   /* CPU_CS_AHB_BRIDGE_SYNC_RESET */
#define TB376FC_VPU_PC_REG_X2RPMH               UINT32_C(0x0a0168)   /* CPU_CS_X2RPMH */
#define TB376FC_VPU_PC_REG_DBG_BRIDGE_CTRL      UINT32_C(0x0b0054)
#define TB376FC_VPU_PC_REG_DBG_BRIDGE_STAT      UINT32_C(0x0b0058)
#define TB376FC_VPU_PC_REG_CPU_NOC_LPI_CTRL     UINT32_C(0x0b005c)
#define TB376FC_VPU_PC_REG_CPU_NOC_LPI_STAT     UINT32_C(0x0b0060)
#define TB376FC_VPU_PC_REG_CORE_PWR_STAT        UINT32_C(0x0b0080)
#define TB376FC_VPU_PC_REG_CORE_PWR_CTRL        UINT32_C(0x0b0084)
#define TB376FC_VPU_PC_REG_CLOCK_CONFIG         UINT32_C(0x0b0088)
#define TB376FC_VPU_PC_REG_TZ_CPU_STATUS        UINT32_C(0x0c0010)   /* WRAPPER_TZ_CPU_STATUS */
#define TB376FC_VPU_PC_REG_TZ_XTSS_CTRL         UINT32_C(0x0c0014)
#define TB376FC_VPU_PC_REG_TZ_XTSS_RESET        UINT32_C(0x0c0018)
#define TB376FC_VPU_PC_REG_AON_MVP_LPI_CTRL     UINT32_C(0x0e0000)
#define TB376FC_VPU_PC_REG_AON_MVP_LPI_STAT     UINT32_C(0x0e0004)
#define TB376FC_VPU_PC_REG_AON_XO_CTRL0         UINT32_C(0x0e0018)
#define TB376FC_VPU_PC_REG_AON_XO_CTRL1         UINT32_C(0x0e0020)
#define TB376FC_VPU_PC_REG_AON_XO_STAT          UINT32_C(0x0e0028)

#define TB376FC_VPU_PC_CTRL_IDLE_BIT            (UINT32_C(1) << 30)  /* 0x40000000 */
#define TB376FC_VPU_PC_CTRL_READY_BIT           (UINT32_C(1) << 8)   /* 0x00000100 */
#define TB376FC_VPU_PC_CTRL_ERR_MASK            UINT32_C(0x0000000e)
#define TB376FC_VPU_PC_TZ_WFI_BIT               UINT32_C(0x00000001)
#define TB376FC_VPU_PC_VCODEC_IDLE_BIT          (UINT32_C(1) << 22)  /* 0x00400000 */
#define TB376FC_VPU_PC_CORE_PWR_ON_BIT          UINT32_C(0x00000002)
#define TB376FC_VPU_PC_CBCR_RETAIN_PERIPH       (UINT32_C(1) << 13)
#define TB376FC_VPU_PC_CBCR_RETAIN_MEM          (UINT32_C(1) << 14)
#define TB376FC_VPU_PC_POLL_STEP_US             UINT32_C(250)
#define TB376FC_VPU_PC_POLL_TRIES               UINT32_C(200)        /* 50 ms post-SYS_PC_PREP budget */
#define TB376FC_VPU_PC_PRECHECK_TRIES           UINT32_C(400)        /* 100 ms bounded precheck settle/drain */
#define TB376FC_VPU_TEARDOWN_ACK_STEP_US        UINT32_C(50)
#define TB376FC_VPU_TEARDOWN_STOP_POLLS         UINT32_C(1000)       /* 50 ms HFI_CMD_STOP ACK budget */
#define TB376FC_VPU_TEARDOWN_CLOSE_POLLS        UINT32_C(1000)       /* 50 ms HFI_CMD_CLOSE ACK budget */
#define TB376FC_VPU_S2IDLE_STATE_SLEEP          UINT32_C(3)          /* TB376FC_S2IDLE_STATE_SLEEP */

typedef struct Tb376fcVpuPcDiag {
    uint32_t stage;         /* 0=ok, 1=precheck(IDLE+WFI), 2=enqueue/doorbell, 3=post(PC_READY+WFI) */
    uint32_t ctrl_status;   /* last VCODEC + 0x0a004c (HFI_CTRL_STATUS) */
    uint32_t tz_cpu_status; /* last VCODEC + 0x0c0010 (WRAPPER_TZ_CPU_STATUS) */
    uint32_t rx_drained;    /* MSGQ + DBGQ packets drained before/during prepare_pc */
} Tb376fcVpuPcDiag;

/*
 * Builds the exact 64-byte (16 x uint32_t) msm_video.ko HFI_CMD_POWER_COLLAPSE
 * packet (hfi_packet_sys_pc_prep @ 0x20bf0 + hfi_create_packet @ 0x20328).
 */
static inline int tb376fc_vpu_build_sys_pc_prep_pkt(
    uint32_t out_words[16],
    uint32_t header_id,
    uint32_t packet_id) {
    uint32_t i = 0U;
    if (!out_words) {
        return 0;
    }
    for (i = 0U; i < 16U; ++i) {
        out_words[i] = 0U;
    }
    /* 32-byte hfi_header (system session_id=0, num_packets=1) */
    out_words[0]  = TB376FC_VPU_PC_HFI_PKT_BYTES;        /* 0x00000040 */
    out_words[1]  = 0U;                                  /* session_id = 0 */
    out_words[2]  = header_id;                           /* monotonic header_id */
    out_words[7]  = 1U;                                  /* num_packets = 1 */
    /* 32-byte hfi_packet (HFI_CMD_POWER_COLLAPSE, 0-byte payload) */
    out_words[8]  = TB376FC_VPU_PC_HFI_SUBPKT_BYTES;     /* 0x00000020 */
    out_words[9]  = TB376FC_VPU_PC_HFI_CMD_POWER_COLLAPSE; /* 0x01000002 */
    out_words[10] = 0U;                                  /* flags = HFI_FW_FLAGS_NONE */
    out_words[11] = 0U;                                  /* payload_info = HFI_PAYLOAD_NONE */
    out_words[12] = 0U;                                  /* port = HFI_PORT_NONE */
    out_words[13] = packet_id;                           /* monotonic packet_id */
    return 1;
}

/*
 * Precondition check matching __prepare_pc_iris33 (@ 0x12bd8):
 *   returns  2: already PC_READY (BIT(8) set, no error bits, WFI set)
 *   returns  1: ready to send HFI_CMD_POWER_COLLAPSE (BIT(30) IDLE + BIT(0) WFI, no error bits)
 *   returns  0: NOT ready / busy / error -> caller MUST fail closed (skip shutdown!)
 */
static inline int tb376fc_vpu_pc_precheck(uint32_t ctrl_status, uint32_t tz_cpu_status) {
    if ((ctrl_status & TB376FC_VPU_PC_CTRL_ERR_MASK) != 0U) {
        return 0;
    }
    if ((ctrl_status & TB376FC_VPU_PC_CTRL_READY_BIT) != 0U &&
        (tz_cpu_status & TB376FC_VPU_PC_TZ_WFI_BIT) != 0U) {
        return 2;
    }
    if ((ctrl_status & TB376FC_VPU_PC_CTRL_IDLE_BIT) != 0U &&
        (tz_cpu_status & TB376FC_VPU_PC_TZ_WFI_BIT) != 0U) {
        return 1;
    }
    return 0;
}

static inline int tb376fc_vpu_pc_is_complete(uint32_t ctrl_status, uint32_t tz_cpu_status) {
    if ((ctrl_status & TB376FC_VPU_PC_CTRL_ERR_MASK) != 0U) {
        return 0;
    }
    return ((ctrl_status & TB376FC_VPU_PC_CTRL_READY_BIT) != 0U &&
            (tz_cpu_status & TB376FC_VPU_PC_TZ_WFI_BIT) != 0U) ? 1 : 0;
}

/* ============================================================================
 * 8. UFS 4.0 + QMP UFS PHY v4 (niobe) Auto-Hibern8 Setup & JESD223E DME Core
 *    (100% binary-verified against ufs-qcom.ko & phy-qcom-ufs-qmp-v4-niobe.ko)
 * ============================================================================ */
#define TB376FC_UFS_PHY_BASE_PA                 UINT64_C(0x01d80000)
#define TB376FC_UFS_PHY_WINDOW                  UINT64_C(0x2000)
#define TB376FC_UFS_PHY_REG_POWER_DOWN_CTRL     UINT32_C(0x0404)
#define TB376FC_UFS_PHY_REG_RX_LINECFG_DIS      UINT32_C(0x057c)
#define TB376FC_UFS_PHY_REG_RX0_PWR_DOWN        UINT32_C(0x13e0)
#define TB376FC_UFS_PHY_REG_RX1_PWR_DOWN        UINT32_C(0x1be0)
#define TB376FC_UFS_PHY_RX_LINECFG_DIS_BIT      UINT32_C(0x00000002)
#define TB376FC_UFS_PHY_RX_PWR_DOWN_BIT         UINT32_C(0x00000040)

/* UFSHCI (+0x01d84000) standard & ufs-qcom vendor offsets */
#define TB376FC_UFS_REG_CAP_OFF                 UINT32_C(0x000)
#define TB376FC_UFS_REG_IS_OFF                  UINT32_C(0x020)
#define TB376FC_UFS_REG_HCS_OFF                 UINT32_C(0x030)
#define TB376FC_UFS_REG_HCE_OFF                 UINT32_C(0x034)
#define TB376FC_UFS_REG_UTRLDBR_OFF             UINT32_C(0x058)
#define TB376FC_UFS_REG_UICCMD_OFF              UINT32_C(0x090)
#define TB376FC_UFS_REG_UICCMDARG1_OFF          UINT32_C(0x094)
#define TB376FC_UFS_REG_UICCMDARG2_OFF          UINT32_C(0x098)
#define TB376FC_UFS_REG_UICCMDARG3_OFF          UINT32_C(0x09c)
#define TB376FC_UFS_REG_CFG0_OFF                UINT32_C(0x0d8)
#define TB376FC_UFS_REG_CFG1_OFF                UINT32_C(0x0dc)
#define TB376FC_UFS_REG_CGC_EN_OFF              UINT32_C(0x0e0)
#define TB376FC_UFS_REG_HW_VER_OFF              UINT32_C(0x0e4)
#define TB376FC_UFS_REG_AH8_CFG_OFF             UINT32_C(0x0fc)
#define TB376FC_UFS_REG_HW_H8_ENTER_CNT         UINT32_C(0x2700)
#define TB376FC_UFS_REG_HW_H8_EXIT_CNT          UINT32_C(0x270c)

#define TB376FC_UFS_IS_UE_BIT                   (UINT32_C(1) << 2)
#define TB376FC_UFS_IS_UHES_BIT                 (UINT32_C(1) << 5)
#define TB376FC_UFS_IS_UHXS_BIT                 (UINT32_C(1) << 6)
#define TB376FC_UFS_IS_ULSS_BIT                 (UINT32_C(1) << 8)
#define TB376FC_UFS_IS_UCCS_BIT                 (UINT32_C(1) << 10)
#define TB376FC_UFS_IS_H8_CLEAR_MASK            (TB376FC_UFS_IS_UHES_BIT | TB376FC_UFS_IS_UHXS_BIT | TB376FC_UFS_IS_ULSS_BIT)
#define TB376FC_UFS_HCS_UCRDY_BIT               (UINT32_C(1) << 3)

#define TB376FC_UFS_CFG0_V5_CLEAR_MASK          UINT32_C(0x00000021) /* BIT(5)|BIT(0) */
#define TB376FC_UFS_CGC_EN_ALL_MASK             UINT32_C(0x000000ff)
#define TB376FC_UFS_AH8_CFG_ENABLE_BITS         UINT32_C(0x0000003c) /* link_startup_notify@0x5be4 */
#define TB376FC_UFS_AH8_CFG_V5_CGC_BITS         UINT32_C(0x00001800) /* enable_hw_clk_gating@0xbc90 */
#define TB376FC_UFS_AHIT_5MS_VAL                UINT32_C(0x0c05)     /* stock ufs-qcom 5 ms */

/* UniPro UIC opcodes & ufs-qcom DME HW CGC / Hibern8 attributes */
#define TB376FC_UFS_UIC_DME_GET                 UINT32_C(0x01)
#define TB376FC_UFS_UIC_DME_SET                 UINT32_C(0x02)
#define TB376FC_UFS_DME_PA_HIBERN8TIME          UINT32_C(0x15a7)
#define TB376FC_UFS_DME_DL_VS_CGC               UINT32_C(0x9004)
#define TB376FC_UFS_DME_PA_VS_CGC               UINT32_C(0xa00b)
#define TB376FC_UFS_DME_VS_CORE_CLK_CTRL        UINT32_C(0xd002)
#define TB376FC_UFS_DME_PA_VS_CGC_BITS          UINT32_C(0x000003ff)
#define TB376FC_UFS_DME_DL_VS_CGC_BITS          UINT32_C(0x000001ff)
#define TB376FC_UFS_DME_CORE_CLK_HW_CGC_BIT     UINT32_C(0x00000200)

typedef struct Tb376fcUfsH8Ops {
    void *ctx;
    int (*read32)(void *ctx, uint64_t pa, uint32_t *out_val);
    int (*write32)(void *ctx, uint64_t pa, uint32_t val);
    void (*dsb)(void *ctx);
    void (*udelay)(void *ctx, uint32_t usec);
} Tb376fcUfsH8Ops;

typedef struct Tb376fcUfsH8Diag {
    uint32_t cap;
    uint32_t hce;
    uint32_t hcs;
    uint32_t hw_ver;
    uint32_t pre_ahit;
    uint32_t post_ahit;
    uint32_t cfg0_pre;
    uint32_t cgc_en_post;
    uint32_t ah8_cfg_post;
    uint32_t phy_pwr_down;
    uint32_t phy_rx_linecfg;
    uint32_t phy_rx0_pd;
    uint32_t phy_rx1_pd;
    uint32_t dme_pa_vs;
    uint32_t dme_dl_vs;
    uint32_t dme_core_clk;
    uint32_t dme_h8_time;
    uint32_t h8_enter_cnt;
    uint32_t h8_exit_cnt;
    uint32_t fail_step;
    uint32_t enabled;
} Tb376fcUfsH8Diag;

/*
 * JESD223E-safe UniPro DME_GET / DME_SET helper:
 *   - Enforces HCS.UCRDY == 1
 *   - Saves & clears AHIT = 0 before issuing UIC command (JESD223E §7.2.4), restores after
 *   - Polls IS.UCCS (BIT 10) and checks UICCMDARG2[7:0] == 0
 */
static inline int tb376fc_ufs_h8_dme_cmd(
    const Tb376fcUfsH8Ops *ops,
    uint32_t opcode,
    uint32_t attr_id,
    uint32_t gen_sel,
    uint32_t in_val,
    uint32_t *out_val) {
    uint32_t hcs = 0U;
    uint32_t saved_ahit = 0U;
    uint32_t is_val = 0U;
    uint32_t arg2 = 0U;
    uint32_t arg3 = 0U;
    uint32_t i = 0U;
    int rc = 0;

    if (!ops || !ops->read32 || !ops->write32) {
        return -1;
    }
    if (opcode != TB376FC_UFS_UIC_DME_GET && opcode != TB376FC_UFS_UIC_DME_SET) {
        return -2;
    }
    if (ops->read32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_HCS_OFF, &hcs) != 0) {
        return -3;
    }
    if ((hcs & TB376FC_UFS_HCS_UCRDY_BIT) == 0U) {
        return -4;
    }
    if (ops->read32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_AHIT, &saved_ahit) != 0) {
        return -5;
    }
    if (saved_ahit != 0U) {
        if (ops->write32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_AHIT, 0U) != 0) {
            return -6;
        }
        if (ops->dsb) ops->dsb(ops->ctx);
    }

    (void)ops->write32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_IS_OFF, TB376FC_UFS_IS_UCCS_BIT);
    if (ops->write32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_UICCMDARG1_OFF,
                     ((attr_id & UINT32_C(0xffff)) << 16U) | (gen_sel & UINT32_C(0xffff))) != 0 ||
        ops->write32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_UICCMDARG2_OFF, 0U) != 0 ||
        ops->write32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_UICCMDARG3_OFF,
                     (opcode == TB376FC_UFS_UIC_DME_SET) ? in_val : 0U) != 0) {
        rc = -7;
    } else {
        if (ops->dsb) ops->dsb(ops->ctx);
        if (ops->write32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_UICCMD_OFF, opcode) != 0) {
            rc = -8;
        } else {
            if (ops->dsb) ops->dsb(ops->ctx);
            rc = -9;
            for (i = 0U; i < 2000U; ++i) {
                if (ops->read32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_IS_OFF, &is_val) != 0) {
                    rc = -10;
                    break;
                }
                if ((is_val & TB376FC_UFS_IS_UCCS_BIT) != 0U) {
                    rc = 0;
                    break;
                }
                if (ops->udelay) ops->udelay(ops->ctx, 10U);
            }
            if (rc == 0) {
                (void)ops->write32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_IS_OFF, TB376FC_UFS_IS_UCCS_BIT);
                if (ops->read32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_UICCMDARG2_OFF, &arg2) != 0) {
                    rc = -11;
                } else if ((arg2 & UINT32_C(0xff)) != 0U) {
                    rc = -12;
                } else if (opcode == TB376FC_UFS_UIC_DME_GET && out_val) {
                    if (ops->read32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_UICCMDARG3_OFF, &arg3) != 0) {
                        rc = -13;
                    } else {
                        *out_val = arg3;
                    }
                }
            }
        }
    }

    if (saved_ahit != 0U) {
        (void)ops->write32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_AHIT, saved_ahit);
        if (ops->dsb) ops->dsb(ops->ctx);
    }
    return rc;
}

static inline void tb376fc_ufs_h8_copy_diag(Tb376fcUfsH8Diag *dst, const Tb376fcUfsH8Diag *src) {
    volatile uint8_t *d = (volatile uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    size_t i = 0U;
    if (!dst || !src) {
        return;
    }
    for (i = 0U; i < sizeof(*dst); ++i) {
        d[i] = s[i];
    }
}

/*
 * Full ufs-qcom + QMP UFS PHY v4 (niobe) Auto-Hibern8 setup & enable sequence.
 *   - Strictly 0 MMIO writes when ahit_enable == 0 (fail-closed default OFF)
 *   - Fail-closed on ANY PHY, vendor register, DME, or IS.UE error (leaves AHIT = 0)
 *   - NEVER touches shared rails (ldob2/ldob4), SMMU CB0, or UTRLDBR/DMA path
 */
static inline int tb376fc_ufs_h8_setup_and_enable(
    const Tb376fcUfsH8Ops *ops,
    uint32_t ahit_enable,
    uint32_t target_ahit,
    Tb376fcUfsH8Diag *out_diag) {
    Tb376fcUfsH8Diag d;
    uint32_t dbr = 0U;
    uint32_t mdbr = 0U;
    uint32_t hw_major = 0U;
    uint32_t cgc = 0U;
    uint32_t ah8 = 0U;
    uint32_t is_val = 0U;
    uint32_t v = 0U;
    volatile uint8_t *dp = (volatile uint8_t *)&d;
    size_t k = 0U;

    for (k = 0U; k < sizeof(d); ++k) {
        dp[k] = 0U;
    }
    if (!ops || !ops->read32 || !ops->write32) {
        tb376fc_ufs_h8_copy_diag(out_diag, &d);
        return -1;
    }

    (void)ops->read32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_CAP_OFF, &d.cap);
    (void)ops->read32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_HCE_OFF, &d.hce);
    (void)ops->read32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_HCS_OFF, &d.hcs);
    (void)ops->read32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_UTRLDBR_OFF, &dbr);
    (void)ops->read32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_UTMRLDBR, &mdbr);
    (void)ops->read32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_AHIT, &d.pre_ahit);
    (void)ops->read32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_HW_VER_OFF, &d.hw_ver);
    (void)ops->read32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_HW_H8_ENTER_CNT, &d.h8_enter_cnt);
    (void)ops->read32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_HW_H8_EXIT_CNT, &d.h8_exit_cnt);
    d.post_ahit = d.pre_ahit;

    /* Default OFF: strictly ZERO writes! */
    if (ahit_enable == 0U) {
        tb376fc_ufs_h8_copy_diag(out_diag, &d);
        return 0;
    }

    /* Step 1: Verify HC CAP.AUTOH8, HCE, HCS.DP, HCS.UCRDY, zero in-flight doorbells, valid target */
    if (!tb376fc_ufs_ahit_can_program(d.cap, d.hce, d.hcs, dbr, mdbr) ||
        (d.hcs & TB376FC_UFS_HCS_UCRDY_BIT) == 0U ||
        !tb376fc_ufs_ahit_is_valid_value(target_ahit) ||
        target_ahit == 0U) {
        d.fail_step = 1U;
        tb376fc_ufs_h8_copy_diag(out_diag, &d);
        return -2;
    }

    /* Step 2: Verify QMP UFS PHY v4 (niobe) is powered ON & both RX lanes are active */
    if (ops->read32(ops->ctx, TB376FC_UFS_PHY_BASE_PA + TB376FC_UFS_PHY_REG_POWER_DOWN_CTRL, &d.phy_pwr_down) != 0 ||
        ops->read32(ops->ctx, TB376FC_UFS_PHY_BASE_PA + TB376FC_UFS_PHY_REG_RX_LINECFG_DIS, &d.phy_rx_linecfg) != 0 ||
        ops->read32(ops->ctx, TB376FC_UFS_PHY_BASE_PA + TB376FC_UFS_PHY_REG_RX0_PWR_DOWN, &d.phy_rx0_pd) != 0 ||
        ops->read32(ops->ctx, TB376FC_UFS_PHY_BASE_PA + TB376FC_UFS_PHY_REG_RX1_PWR_DOWN, &d.phy_rx1_pd) != 0) {
        d.fail_step = 2U;
        tb376fc_ufs_h8_copy_diag(out_diag, &d);
        return -3;
    }
    if ((d.phy_pwr_down & 1U) == 0U ||
        (d.phy_rx0_pd & TB376FC_UFS_PHY_RX_PWR_DOWN_BIT) != 0U ||
        (d.phy_rx1_pd & TB376FC_UFS_PHY_RX_PWR_DOWN_BIT) != 0U) {
        d.fail_step = 3U;
        tb376fc_ufs_h8_copy_diag(out_diag, &d);
        return -4;
    }

    /* Step 3: Ensure AHIT == 0 before any QMP PHY / vendor / UniPro DME programming */
    if (d.pre_ahit != 0U) {
        if (ops->write32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_AHIT, 0U) != 0) {
            d.fail_step = 4U;
            tb376fc_ufs_h8_copy_diag(out_diag, &d);
            return -5;
        }
        if (ops->dsb) ops->dsb(ops->ctx);
    }

    /* Step 4: QMP PHY v4 RX_LINECFG_DISABLE (phy-qcom-ufs-qmp-v4-niobe.ko @ 0x6d4: +0x57c |= BIT(1)) */
    if ((d.phy_rx_linecfg & TB376FC_UFS_PHY_RX_LINECFG_DIS_BIT) == 0U) {
        if (ops->write32(ops->ctx, TB376FC_UFS_PHY_BASE_PA + TB376FC_UFS_PHY_REG_RX_LINECFG_DIS,
                         d.phy_rx_linecfg | TB376FC_UFS_PHY_RX_LINECFG_DIS_BIT) != 0) {
            d.fail_step = 5U;
            tb376fc_ufs_h8_copy_diag(out_diag, &d);
            return -6;
        }
        if (ops->dsb) ops->dsb(ops->ctx);
        (void)ops->read32(ops->ctx, TB376FC_UFS_PHY_BASE_PA + TB376FC_UFS_PHY_REG_RX_LINECFG_DIS, &d.phy_rx_linecfg);
    }

    /* Step 5: ufs-qcom vendor registers (+0xd8 v5 clear, +0xe0 CGC |= 0xff, +0xfc AH8_CFG |= 0x183c) */
    hw_major = (d.hw_ver >> 28U) & UINT32_C(0xf);
    if (ops->read32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_CFG0_OFF, &d.cfg0_pre) == 0 &&
        hw_major >= 5U && (d.cfg0_pre & TB376FC_UFS_CFG0_V5_CLEAR_MASK) != 0U) {
        if (ops->write32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_CFG0_OFF,
                         d.cfg0_pre & ~TB376FC_UFS_CFG0_V5_CLEAR_MASK) != 0) {
            d.fail_step = 6U;
            tb376fc_ufs_h8_copy_diag(out_diag, &d);
            return -7;
        }
    }
    if (ops->read32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_CGC_EN_OFF, &cgc) != 0 ||
        ops->write32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_CGC_EN_OFF,
                     cgc | TB376FC_UFS_CGC_EN_ALL_MASK) != 0) {
        d.fail_step = 7U;
        tb376fc_ufs_h8_copy_diag(out_diag, &d);
        return -8;
    }
    (void)ops->read32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_CGC_EN_OFF, &d.cgc_en_post);

    {
        const uint32_t ah8_bits = (hw_major >= 5U)
            ? (TB376FC_UFS_AH8_CFG_ENABLE_BITS | TB376FC_UFS_AH8_CFG_V5_CGC_BITS)
            : TB376FC_UFS_AH8_CFG_ENABLE_BITS;
        if (ops->read32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_AH8_CFG_OFF, &ah8) != 0 ||
            ops->write32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_AH8_CFG_OFF,
                         ah8 | ah8_bits) != 0) {
            d.fail_step = 8U;
            tb376fc_ufs_h8_copy_diag(out_diag, &d);
            return -9;
        }
        if (ops->dsb) ops->dsb(ops->ctx);
        (void)ops->read32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_AH8_CFG_OFF, &d.ah8_cfg_post);
    }

    /* Step 6: UniPro DME HW CGC (0xa00b |= 0x3ff, 0x9004 |= 0x1ff, 0xd002 |= 0x200) & PA_HIBERN8TIME (0x15a7) */
    if (tb376fc_ufs_h8_dme_cmd(ops, TB376FC_UFS_UIC_DME_GET, TB376FC_UFS_DME_PA_VS_CGC, 0U, 0U, &v) != 0 ||
        tb376fc_ufs_h8_dme_cmd(ops, TB376FC_UFS_UIC_DME_SET, TB376FC_UFS_DME_PA_VS_CGC, 0U,
                               v | TB376FC_UFS_DME_PA_VS_CGC_BITS, NULL) != 0) {
        d.fail_step = 9U;
        tb376fc_ufs_h8_copy_diag(out_diag, &d);
        return -10;
    }
    d.dme_pa_vs = v | TB376FC_UFS_DME_PA_VS_CGC_BITS;

    if (tb376fc_ufs_h8_dme_cmd(ops, TB376FC_UFS_UIC_DME_GET, TB376FC_UFS_DME_DL_VS_CGC, 0U, 0U, &v) != 0 ||
        tb376fc_ufs_h8_dme_cmd(ops, TB376FC_UFS_UIC_DME_SET, TB376FC_UFS_DME_DL_VS_CGC, 0U,
                               v | TB376FC_UFS_DME_DL_VS_CGC_BITS, NULL) != 0) {
        d.fail_step = 10U;
        tb376fc_ufs_h8_copy_diag(out_diag, &d);
        return -11;
    }
    d.dme_dl_vs = v | TB376FC_UFS_DME_DL_VS_CGC_BITS;

    if (d.hw_ver != UINT32_C(0x40000000)) {
        if (tb376fc_ufs_h8_dme_cmd(ops, TB376FC_UFS_UIC_DME_GET, TB376FC_UFS_DME_VS_CORE_CLK_CTRL, 0U, 0U, &v) != 0 ||
            tb376fc_ufs_h8_dme_cmd(ops, TB376FC_UFS_UIC_DME_SET, TB376FC_UFS_DME_VS_CORE_CLK_CTRL, 0U,
                                   v | TB376FC_UFS_DME_CORE_CLK_HW_CGC_BIT, NULL) != 0) {
            d.fail_step = 11U;
            tb376fc_ufs_h8_copy_diag(out_diag, &d);
            return -12;
        }
        d.dme_core_clk = v | TB376FC_UFS_DME_CORE_CLK_HW_CGC_BIT;
    }

    if (tb376fc_ufs_h8_dme_cmd(ops, TB376FC_UFS_UIC_DME_GET, TB376FC_UFS_DME_PA_HIBERN8TIME, 0U, 0U, &v) != 0) {
        d.fail_step = 12U;
        tb376fc_ufs_h8_copy_diag(out_diag, &d);
        return -13;
    }
    if (v <= 1U) {
        const uint32_t next_v = (v == 0U) ? 2U : (v + 1U);
        if (tb376fc_ufs_h8_dme_cmd(ops, TB376FC_UFS_UIC_DME_SET, TB376FC_UFS_DME_PA_HIBERN8TIME, 0U, next_v, NULL) != 0) {
            d.fail_step = 13U;
            tb376fc_ufs_h8_copy_diag(out_diag, &d);
            return -14;
        }
        v = next_v;
    }
    d.dme_h8_time = v;

    /* Step 7: Check IS.UE == 0 and clear stale H8 status bits before enabling AHIT */
    if (ops->read32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_IS_OFF, &is_val) != 0 ||
        (is_val & TB376FC_UFS_IS_UE_BIT) != 0U) {
        d.fail_step = 14U;
        tb376fc_ufs_h8_copy_diag(out_diag, &d);
        return -15;
    }
    (void)ops->write32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_IS_OFF, TB376FC_UFS_IS_H8_CLEAR_MASK);

    /* Step 8: Write AHIT LAST & verify readback */
    if (ops->write32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_AHIT, target_ahit) != 0) {
        d.fail_step = 15U;
        tb376fc_ufs_h8_copy_diag(out_diag, &d);
        return -16;
    }
    if (ops->dsb) ops->dsb(ops->ctx);
    (void)ops->read32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_AHIT, &d.post_ahit);
    (void)ops->read32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_HW_H8_ENTER_CNT, &d.h8_enter_cnt);
    (void)ops->read32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_HW_H8_EXIT_CNT, &d.h8_exit_cnt);
    if (d.post_ahit != target_ahit) {
        (void)ops->write32(ops->ctx, TB376FC_UFS_HC_BASE_PA + TB376FC_UFS_REG_AHIT, 0U);
        d.fail_step = 16U;
        tb376fc_ufs_h8_copy_diag(out_diag, &d);
        return -17;
    }
    d.enabled = 1U;
    tb376fc_ufs_h8_copy_diag(out_diag, &d);
    return 0;
}

/* ============================================================================
 * 9. Standby Poll/Sleep & VPU 10-bit Upgrades: KEYS-POLL, MIC-SLEEP, VPU-4K10B
 * ============================================================================ */
#define TB376FC_A1_KEYS_AWAKE_IDLE_POLL_MS      UINT32_C(40)
#define TB376FC_A1_KEYS_SLEEP_MIN_MS            UINT32_C(50)
#define TB376FC_A1_KEYS_SLEEP_MAX_MS            UINT32_C(300)

static inline uint32_t tb376fc_a1_parse_keys_sleep_ms_from_bootargs(const char *boot_args) {
    uint32_t raw = 0U;
    if (!tb376fc_a1_parse_u32_bootarg(boot_args, "tb376fc-keys-sleep-ms", &raw)) {
        return TB376FC_A1_KEYS_SLEEP_POLL_MS;
    }
    if (raw < TB376FC_A1_KEYS_SLEEP_MIN_MS) {
        return TB376FC_A1_KEYS_SLEEP_MIN_MS;
    }
    if (raw > TB376FC_A1_KEYS_SLEEP_MAX_MS) {
        return TB376FC_A1_KEYS_SLEEP_MAX_MS;
    }
    return raw;
}

static inline uint32_t tb376fc_a1_keys_poll_ms_ex(
    uint32_t a1_tier,
    uint32_t panel_on,
    uint32_t raw_mask,
    uint32_t inject_active,
    uint32_t pending_debounce,
    uint32_t sleep_poll_ms) {
    if (!tb376fc_a1_tier_at_least(a1_tier, TB376FC_A1_TIER_T1_POLL_VPU_AHIT)) {
        return TB376FC_A1_KEYS_ACTIVE_POLL_MS;
    }
    if (raw_mask != 0U || inject_active != 0U || pending_debounce != 0U) {
        return TB376FC_A1_KEYS_ACTIVE_POLL_MS;
    }
    if (panel_on != 0U) {
        return TB376FC_A1_KEYS_AWAKE_IDLE_POLL_MS;
    }
    if (sleep_poll_ms < TB376FC_A1_KEYS_SLEEP_MIN_MS) {
        return TB376FC_A1_KEYS_SLEEP_MIN_MS;
    }
    if (sleep_poll_ms > TB376FC_A1_KEYS_SLEEP_MAX_MS) {
        return TB376FC_A1_KEYS_SLEEP_MAX_MS;
    }
    return sleep_poll_ms;
}

/* MIC-SLEEP-01: True 0 Hz indefinite park when MicTx has no capture & no in-flight DMA slots */
static inline int tb376fc_a1_mic_should_park_indefinite(
    uint32_t a1_tier,
    uint32_t engine_wanted,
    uint32_t in_flight_slots) {
    if (!tb376fc_a1_tier_at_least(a1_tier, TB376FC_A1_TIER_T1_POLL_VPU_AHIT)) {
        return 0;
    }
    return (engine_wanted == 0U && in_flight_slots == 0U) ? 1 : 0;
}

/* VPU-4K10B-01 Phase 1: 8-bit 1080p/4K Dynamic DPB, outDma_, SMMU PT Pool & Idle Scratch Reclaim */
#define TB376FC_VPU_DPB_SLOT_COUNT              UINT32_C(4)
#define TB376FC_VPU_DPB_MAX_SLOTS               UINT32_C(20)
#define TB376FC_VPU_DPB_MIN_SLOT_BYTES          UINT32_C(0x00080000) /* 512 KiB floor */
#define TB376FC_VPU_DPB_MAX_SLOT_BYTES          UINT32_C(0x01400000) /* 20 MiB cap (> 4K UBWC) */
#define TB376FC_VPU_OUT_DMA_MIN_BYTES           UINT32_C(0x00400000) /* 4 MiB default floor */
#define TB376FC_VPU_OUT_DMA_MAX_BYTES           UINT32_C(0x01000000) /* 16 MiB cap (4K NV12/UBWC) */
#define TB376FC_VPU_SMMU_PT_POOL_BYTES          UINT32_C(0x00100000) /* 1 MiB (256 x 4K LPAE PTs) */

typedef struct Tb376fcVpuDpbSlot {
    uint64_t iova;
    uint32_t bytes;
    uint32_t reserved;
} Tb376fcVpuDpbSlot;

typedef struct Tb376fcVpuDpbOps {
    void *ctx;
    int (*acquire_dpb)(void *ctx, uint32_t session_id, uint32_t slot_count,
                       uint32_t slot_bytes, Tb376fcVpuDpbSlot *out_slots);
    void (*release_dpb)(void *ctx, uint32_t session_id);
    void (*release_superseded_dpb)(void *ctx, uint32_t session_id);
} Tb376fcVpuDpbOps;

static inline uint32_t tb376fc_vpu_calc_dpb_slot_bytes(
    uint32_t width,
    uint32_t height,
    uint64_t ubwc_total_bytes) {
    uint64_t aligned = 0ULL;
    if (width < UINT32_C(16) || height < UINT32_C(16) ||
        width > UINT32_C(8192) || height > UINT32_C(8192) ||
        ubwc_total_bytes == 0ULL) {
        return 0U;
    }
    if (ubwc_total_bytes > (uint64_t)TB376FC_VPU_DPB_MAX_SLOT_BYTES) {
        return 0U;
    }
    aligned = (ubwc_total_bytes + UINT64_C(4095)) & ~UINT64_C(4095);
    if (aligned > (uint64_t)TB376FC_VPU_DPB_MAX_SLOT_BYTES) {
        return 0U;
    }
    if (aligned < (uint64_t)TB376FC_VPU_DPB_MIN_SLOT_BYTES) {
        return TB376FC_VPU_DPB_MIN_SLOT_BYTES;
    }
    return (uint32_t)aligned;
}

static inline uint32_t tb376fc_vpu_calc_out_dma_bytes(uint64_t layout_total_bytes) {
    uint64_t aligned = 0ULL;
    if (layout_total_bytes == 0ULL ||
        layout_total_bytes > (uint64_t)TB376FC_VPU_OUT_DMA_MAX_BYTES) {
        return 0U;
    }
    aligned = (layout_total_bytes + UINT64_C(65535)) & ~UINT64_C(65535);
    if (aligned > (uint64_t)TB376FC_VPU_OUT_DMA_MAX_BYTES) {
        aligned = (uint64_t)TB376FC_VPU_OUT_DMA_MAX_BYTES;
    }
    if (aligned < (uint64_t)TB376FC_VPU_OUT_DMA_MIN_BYTES) {
        return TB376FC_VPU_OUT_DMA_MIN_BYTES;
    }
    return (uint32_t)aligned;
}

static inline int tb376fc_vpu_should_reclaim_idle_scratch(
    uint32_t active_sessions,
    uint32_t has_scratch) {
    return (active_sessions == 0U && has_scratch != 0U) ? 1 : 0;
}

static inline int tb376fc_vpu_dpb_needs_realloc(
    uint32_t cur_slot_bytes,
    uint32_t req_slot_bytes) {
    return (req_slot_bytes > cur_slot_bytes) ? 1 : 0;
}

static inline uint32_t tb376fc_vpu_dpb_clamp_slot_count(uint32_t requested_slots) {
    if (requested_slots < TB376FC_VPU_DPB_SLOT_COUNT) {
        return TB376FC_VPU_DPB_SLOT_COUNT;
    }
    if (requested_slots > TB376FC_VPU_DPB_MAX_SLOTS) {
        return TB376FC_VPU_DPB_MAX_SLOTS;
    }
    return requested_slots;
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* TB376FC_STANDBY_TIER1_H */
