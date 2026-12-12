/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP)
 * Tier-2A — DWC3 QSCRATCH VBUS-Track & PHY Suspend Pure-Logic Header
 *
 * Strictly freestanding ISO C11 (-pedantic) + C++17 compatible:
 *   - 0 floating-point / SIMD instructions
 *   - 0 libc builtins (_memcpy/_memset/_bzero avoided via explicit loops)
 *   - 0 dynamic allocations
 *
 * Hardware map & bit definitions binary-verified from:
 *   - analysis/runtime/root-capture/running.dts (ssusb@a600000, dwc3@a600000)
 *   - stock TB376FC dwc3-msm.ko (dwc3_override_vbus_status @ 0x9e7c/0x9eb0/0x9efc)
 *   - DWC3 VBUS-track & PHY suspend specification
 *
 * Hardware Safety Invariants (NEVER VIOLATED):
 *   - NEVER touch GCC_USB30_PRIM_BCR (0x00139000), GCC_QUSB2PHY_PRIM_BCR (0x00112000),
 *     or any GCC/RPMh register (shared ldob2/ldob4 rails strictly untouched).
 *   - NEVER set GCTL.CORESOFTRESET, GUSB2PHYCFG0.PHYSOFTRST, or GUSB3PIPECTL0.PHYSOFTRST.
 *   - ALWAYS preserve QSCRATCH HS_PHY_CTRL bit 28 (SW_SESSVLD_SEL) so SW retains control.
 *   - Fail-closed default OFF unless tb376fc-usb-vbus-track=1 OR (tb376fc-a1-tier >= 2
 *     without explicit tb376fc-usb-vbus-track=0).
 */
#ifndef TB376FC_DWC3_VBUS_TRACK_H
#define TB376FC_DWC3_VBUS_TRACK_H

#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 1. Verified Hardware Addresses, Register Masks & Policy Thresholds
 * ============================================================================ */
#define TB376FC_USB_VBUS_DWC3_BASE_PA           UINT64_C(0x0a600000)
#define TB376FC_USB_VBUS_QSCRATCH_BASE_PA       UINT64_C(0x0a6f8800)

/* Permitted QSCRATCH & DWC3 register physical addresses */
#define TB376FC_USB_VBUS_QSCRATCH_HS_PA         UINT64_C(0x0a6f8810) /* QSCRATCH +0x10 (+0x810 from page) */
#define TB376FC_USB_VBUS_QSCRATCH_SS_PA         UINT64_C(0x0a6f8830) /* QSCRATCH +0x30 (+0x830 from page) */
#define TB376FC_USB_VBUS_DWC3_GCTL_PA           UINT64_C(0x0a60c110)
#define TB376FC_USB_VBUS_DWC3_GUSB2_PA          UINT64_C(0x0a60c200)
#define TB376FC_USB_VBUS_DWC3_GUSB3_PA          UINT64_C(0x0a60c2c0)
#define TB376FC_USB_VBUS_DWC3_DCTL_PA           UINT64_C(0x0a60c704)
#define TB376FC_USB_VBUS_DWC3_DSTS_PA           UINT64_C(0x0a60c70c)

/* Forbidden physical windows (MUST NEVER be written by USB VBUS-track code) */
#define TB376FC_USB_VBUS_FORBIDDEN_GCC_LO       UINT64_C(0x00100000)
#define TB376FC_USB_VBUS_FORBIDDEN_GCC_HI       UINT64_C(0x00200000)
#define TB376FC_USB_VBUS_GCC_QUSB2PHY_BCR_PA    UINT64_C(0x00112000)
#define TB376FC_USB_VBUS_GCC_USB30_PRIM_BCR_PA  UINT64_C(0x00139000)
#define TB376FC_USB_VBUS_FORBIDDEN_TLMM_GAP_LO  UINT64_C(0x0f000000)
#define TB376FC_USB_VBUS_FORBIDDEN_TLMM_GAP_HI  UINT64_C(0x0f100000)
#define TB376FC_USB_VBUS_FORBIDDEN_RPMH_LO      UINT64_C(0x17a00000) /* APPS_RSC_DRV2 / shared ldob2/ldob4 */
#define TB376FC_USB_VBUS_FORBIDDEN_RPMH_HI      UINT64_C(0x17b00000)
#define TB376FC_USB_VBUS_FORBIDDEN_RDUMP_LO     UINT64_C(0xfc800000)
#define TB376FC_USB_VBUS_FORBIDDEN_RDUMP_HI     UINT64_C(0xfd000000)

/* QSCRATCH VBUS override bits (dwc3-msm.ko dwc3_override_vbus_status) */
#define TB376FC_USB_VBUS_HS_UTMI_VBUS_VALID     (UINT32_C(1) << 20)
#define TB376FC_USB_VBUS_HS_SW_SESSVLD_SEL      (UINT32_C(1) << 28)
#define TB376FC_USB_VBUS_SS_LANE0_PWR_PRESENT   (UINT32_C(1) << 24)

/* DWC3 PHY suspend & reset guard bits */
#define TB376FC_USB_VBUS_GCTL_CORESOFTRESET     (UINT32_C(1) << 11)
#define TB376FC_USB_VBUS_GUSB2_SUSPHY           (UINT32_C(1) << 6)
#define TB376FC_USB_VBUS_GUSB2_PHYSOFTRST       (UINT32_C(1) << 31)
#define TB376FC_USB_VBUS_GUSB3_SUSPHY           (UINT32_C(1) << 17)
#define TB376FC_USB_VBUS_GUSB3_PHYSOFTRST       (UINT32_C(1) << 31)
#define TB376FC_USB_VBUS_DCTL_RUN_STOP          (UINT32_C(1) << 31)
#define TB376FC_USB_VBUS_DCTL_CSFTRST           (UINT32_C(1) << 30)
#define TB376FC_USB_VBUS_DSTS_DEVCTRLHLT        (UINT32_C(1) << 22)

/* VBUS debounce, hysteresis, edge timing & poll cadence (Spec Section 1.2.3 & 1.3 T2-2A) */
#define TB376FC_USB_VBUS_UNPLUG_MAX_MV          UINT32_C(2000)  /* absent when online==0 && vbus < 2000 mV */
#define TB376FC_USB_VBUS_REPLUG_MIN_MV          UINT32_C(4000)  /* present when online==1 || vbus >= 4000 mV */
#define TB376FC_USB_VBUS_DEBOUNCE_SAMPLES       UINT32_C(2)     /* 2 consecutive distinct samples to suspend */
#define TB376FC_USB_VBUS_PHY_WAKE_SETTLE_US     UINT32_C(1000)  /* 1 ms settle after clearing SUSPHY */
#define TB376FC_USB_VBUS_REPLUG_EDGE_US         UINT32_C(20000) /* 20 ms disconnect->connect edge on replug */
#define TB376FC_USB_VBUS_SUSPENDED_POLL_MS      UINT32_C(1000)  /* 1 Hz poll while VBUS-suspended */
#define TB376FC_USB_VBUS_PWR_SRC_ADSP_BATTMGR   UINT32_C(2)     /* TB376FC_PWR_SRC_ADSP_BATTMGR */

/* USB-SLEEP-01: S2Idle tethered poll backoff & NCM TX gate (states match Tb376fcRtcBacklightS2Idle.h) */
#define TB376FC_USB_S2IDLE_STATE_ACTIVE         UINT32_C(0)
#define TB376FC_USB_S2IDLE_STATE_DIMMED         UINT32_C(1)
#define TB376FC_USB_S2IDLE_STATE_BLANKED        UINT32_C(2)
#define TB376FC_USB_S2IDLE_STATE_QUIESCED       UINT32_C(3)
#define TB376FC_USB_S2IDLE_STATE_WAKING         UINT32_C(4)
#define TB376FC_USB_S2IDLE_POLL_MS              UINT32_C(500)   /* 2 Hz tethered S2Idle (<500ms RBT1/KEY1, >>10ms L3-off) */
#define TB376FC_USB_S2IDLE_DBG_BURST_QUIET_MS   UINT32_C(10)    /* <=10 ms 1ms-burst after sleep entry or host DBG RX cmd */

/* Standby tier constants (consistent with Tb376fcStandbyTier1.h) */
#define TB376FC_USB_VBUS_A1_TIER_T2             UINT32_C(2)
#define TB376FC_USB_VBUS_A1_TIER_T3             UINT32_C(3)
#define TB376FC_USB_VBUS_A1_TIER_T4             UINT32_C(4)
#define TB376FC_USB_VBUS_A1_TIER_STAGE_3A1      UINT32_C(31)
#define TB376FC_USB_VBUS_A1_TIER_STAGE_3A2      UINT32_C(32)

/* FSM States & Actions */
enum {
    TB376FC_USB_VBUS_STATE_ACTIVE    = 0U,
    TB376FC_USB_VBUS_STATE_SUSPENDED = 1U
};

enum {
    TB376FC_USB_VBUS_ACT_NONE    = 0U,
    TB376FC_USB_VBUS_ACT_SUSPEND = 1U,
    TB376FC_USB_VBUS_ACT_RESUME  = 2U
};

/* ============================================================================
 * 2. Boot-Arg Gating Logic (Default OFF; =0 Kill-Switch Overrides a1-tier >= 2)
 * ============================================================================ */
static inline int tb376fc_usb_vbus_is_space(char c) {
    return (c == ' ' || c == '\t' || c == '\r' || c == '\n') ? 1 : 0;
}

static inline int tb376fc_usb_vbus_parse_u32_bootarg(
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
        while (*p != '\0' && tb376fc_usb_vbus_is_space(*p)) {
            p++;
        }
        if (*p == '\0') {
            break;
        }
        {
            const char *tok = p;
            size_t tok_len = 0U;
            while (p[tok_len] != '\0' && !tb376fc_usb_vbus_is_space(p[tok_len])) {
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

static inline uint32_t tb376fc_usb_vbus_effective_major_tier(uint32_t raw_tier) {
    if (raw_tier == TB376FC_USB_VBUS_A1_TIER_STAGE_3A1 ||
        raw_tier == TB376FC_USB_VBUS_A1_TIER_STAGE_3A2) {
        return TB376FC_USB_VBUS_A1_TIER_T3;
    }
    if (raw_tier > TB376FC_USB_VBUS_A1_TIER_T4) {
        return TB376FC_USB_VBUS_A1_TIER_T4;
    }
    return raw_tier;
}

/*
 * Exact VBUS-track enable gate:
 *   - Explicit tb376fc-usb-vbus-track=0 -> 0 (ALWAYS bypasses to exact DWC3 behavior)
 *   - Explicit tb376fc-usb-vbus-track=1 (or nonzero) -> 1
 *   - Unset tb376fc-usb-vbus-track -> 1 iff tb376fc-a1-tier >= 2 (incl. 31/32), else 0 (default OFF)
 */
static inline uint32_t tb376fc_usb_vbus_resolve_enable(
    int has_explicit_vbus_track,
    uint32_t explicit_vbus_track,
    int has_a1_tier,
    uint32_t raw_a1_tier) {
    if (has_explicit_vbus_track) {
        return (explicit_vbus_track != 0U) ? 1U : 0U;
    }
    if (has_a1_tier &&
        tb376fc_usb_vbus_effective_major_tier(raw_a1_tier) >= TB376FC_USB_VBUS_A1_TIER_T2) {
        return 1U;
    }
    return 0U;
}

static inline uint32_t tb376fc_usb_vbus_parse_enable_from_bootargs(const char *boot_args) {
    uint32_t vbus_arg = 0U;
    uint32_t tier_arg = 0U;
    const int has_vbus = tb376fc_usb_vbus_parse_u32_bootarg(
        boot_args, "tb376fc-usb-vbus-track", &vbus_arg);
    const int has_tier = tb376fc_usb_vbus_parse_u32_bootarg(
        boot_args, "tb376fc-a1-tier", &tier_arg);
    return tb376fc_usb_vbus_resolve_enable(has_vbus, vbus_arg, has_tier, tier_arg);
}

/* ============================================================================
 * 3. Register Bitmask Encoders & Structural Hardware Safety Firewall
 * ============================================================================ */
static inline int tb376fc_usb_vbus_is_forbidden_write_pa(uint64_t pa) {
    if (pa >= TB376FC_USB_VBUS_FORBIDDEN_GCC_LO && pa < TB376FC_USB_VBUS_FORBIDDEN_GCC_HI) {
        return 1; /* Blocks GCC_USB30_PRIM_BCR (0x139000), GCC_QUSB2PHY_PRIM_BCR (0x112000), all GCC */
    }
    if (pa >= TB376FC_USB_VBUS_FORBIDDEN_TLMM_GAP_LO && pa < TB376FC_USB_VBUS_FORBIDDEN_TLMM_GAP_HI) {
        return 1;
    }
    if (pa >= TB376FC_USB_VBUS_FORBIDDEN_RPMH_LO && pa < TB376FC_USB_VBUS_FORBIDDEN_RPMH_HI) {
        return 1; /* Blocks APPS_RSC_DRV2 / shared ldob2 & ldob4 rails */
    }
    if (pa >= TB376FC_USB_VBUS_FORBIDDEN_RDUMP_LO && pa < TB376FC_USB_VBUS_FORBIDDEN_RDUMP_HI) {
        return 1;
    }
    return 0;
}

/* QSCRATCH HS_PHY_CTRL (+0x810): keep SW_SESSVLD_SEL (bit 28) set; clear/set UTMI_VBUS_VALID (bit 20) */
static inline uint32_t tb376fc_usb_qscratch_hs_suspend_val(uint32_t cur_hs) {
    return (cur_hs | TB376FC_USB_VBUS_HS_SW_SESSVLD_SEL) & ~TB376FC_USB_VBUS_HS_UTMI_VBUS_VALID;
}

static inline uint32_t tb376fc_usb_qscratch_hs_resume_val(uint32_t cur_hs) {
    return cur_hs | TB376FC_USB_VBUS_HS_SW_SESSVLD_SEL | TB376FC_USB_VBUS_HS_UTMI_VBUS_VALID;
}

/* QSCRATCH SS_PHY_CTRL (+0x830): clear/set LANE0_PWR_PRESENT (bit 24) */
static inline uint32_t tb376fc_usb_qscratch_ss_suspend_val(uint32_t cur_ss) {
    return cur_ss & ~TB376FC_USB_VBUS_SS_LANE0_PWR_PRESENT;
}

static inline uint32_t tb376fc_usb_qscratch_ss_resume_val(uint32_t cur_ss) {
    return cur_ss | TB376FC_USB_VBUS_SS_LANE0_PWR_PRESENT;
}

/* DWC3 GUSB2PHYCFG0 (+0xc200): set/clear SUSPHY (bit 6); ALWAYS keep PHYSOFTRST (bit 31) clear */
static inline uint32_t tb376fc_usb_gusb2_suspend_val(uint32_t cur_gusb2) {
    return (cur_gusb2 | TB376FC_USB_VBUS_GUSB2_SUSPHY) & ~TB376FC_USB_VBUS_GUSB2_PHYSOFTRST;
}

static inline uint32_t tb376fc_usb_gusb2_resume_val(uint32_t cur_gusb2) {
    return cur_gusb2 & ~(TB376FC_USB_VBUS_GUSB2_SUSPHY | TB376FC_USB_VBUS_GUSB2_PHYSOFTRST);
}

/* DWC3 GUSB3PIPECTL0 (+0xc2c0): set/clear SUSPHY (bit 17); ALWAYS keep PHYSOFTRST (bit 31) clear */
static inline uint32_t tb376fc_usb_gusb3_suspend_val(uint32_t cur_gusb3) {
    return (cur_gusb3 | TB376FC_USB_VBUS_GUSB3_SUSPHY) & ~TB376FC_USB_VBUS_GUSB3_PHYSOFTRST;
}

static inline uint32_t tb376fc_usb_gusb3_resume_val(uint32_t cur_gusb3) {
    return cur_gusb3 & ~(TB376FC_USB_VBUS_GUSB3_SUSPHY | TB376FC_USB_VBUS_GUSB3_PHYSOFTRST);
}

/* Positive write validator for VBUS-track register writes */
static inline int tb376fc_usb_vbus_is_safe_reg_write(uint64_t pa, uint32_t val) {
    if (tb376fc_usb_vbus_is_forbidden_write_pa(pa)) {
        return 0;
    }
    if (pa == TB376FC_USB_VBUS_QSCRATCH_HS_PA) {
        return ((val & TB376FC_USB_VBUS_HS_SW_SESSVLD_SEL) != 0U) ? 1 : 0;
    }
    if (pa == TB376FC_USB_VBUS_QSCRATCH_SS_PA) {
        return 1;
    }
    if (pa == TB376FC_USB_VBUS_DWC3_GUSB2_PA) {
        return ((val & TB376FC_USB_VBUS_GUSB2_PHYSOFTRST) == 0U) ? 1 : 0;
    }
    if (pa == TB376FC_USB_VBUS_DWC3_GUSB3_PA) {
        return ((val & TB376FC_USB_VBUS_GUSB3_PHYSOFTRST) == 0U) ? 1 : 0;
    }
    if (pa == TB376FC_USB_VBUS_DWC3_GCTL_PA) {
        return ((val & TB376FC_USB_VBUS_GCTL_CORESOFTRESET) == 0U) ? 1 : 0;
    }
    if (pa == TB376FC_USB_VBUS_DWC3_DCTL_PA) {
        return 1;
    }
    return 0;
}

/* ============================================================================
 * 4. 2-Sample Debounce VBUS-Track State Machine (Pure Integer, 48 B POD)
 * ============================================================================ */
typedef struct Tb376fcUsbVbusSample {
    uint32_t telemetry_valid;   /* 1 iff authoritative ADSP battmgr (src==2) has published */
    uint32_t sample_seq;        /* monotonic update counter (tb376fc_pwr_update_count) */
    uint32_t usb_online;        /* 0 or 1 from ADSP USB_ONLINE (0x0032 prop 0) */
    uint32_t has_vbus_mv;       /* 1 if explicit usb_vbus_mv provided, 0 if online-only */
    uint32_t usb_vbus_mv;       /* mV from ADSP USB_VOLT_NOW (0x0032 prop 1) */
    uint32_t otg_host_active;   /* 1 if USB OTG host mode owns DWC3 (forbids peripheral suspend) */
} Tb376fcUsbVbusSample;

typedef struct Tb376fcUsbVbusFsm {
    uint32_t enabled;
    uint32_t state;             /* TB376FC_USB_VBUS_STATE_ACTIVE / SUSPENDED */
    uint32_t absent_streak;     /* consecutive distinct absent samples (0..2) */
    uint32_t has_last_seq;
    uint32_t last_sample_seq;
    uint32_t suspend_count;
    uint32_t resume_count;
    uint32_t suspend_err_count;
    uint32_t resume_err_count;
    uint32_t otg_skip_count;
    uint32_t last_usb_online;
    uint32_t last_usb_vbus_mv;
} Tb376fcUsbVbusFsm;

static inline void tb376fc_usb_vbus_fsm_init(Tb376fcUsbVbusFsm *fsm, uint32_t enabled) {
    if (!fsm) {
        return;
    }
    fsm->enabled = (enabled != 0U) ? 1U : 0U;
    fsm->state = TB376FC_USB_VBUS_STATE_ACTIVE;
    fsm->absent_streak = 0U;
    fsm->has_last_seq = 0U;
    fsm->last_sample_seq = 0U;
    fsm->suspend_count = 0U;
    fsm->resume_count = 0U;
    fsm->suspend_err_count = 0U;
    fsm->resume_err_count = 0U;
    fsm->otg_skip_count = 0U;
    fsm->last_usb_online = 1U;
    fsm->last_usb_vbus_mv = 5000U;
}

static inline uint32_t tb376fc_usb_vbus_fsm_step(
    Tb376fcUsbVbusFsm *fsm,
    const Tb376fcUsbVbusSample *sample) {
    int vbus_absent = 0;
    int vbus_present = 0;

    if (!fsm || !sample || fsm->enabled == 0U) {
        return TB376FC_USB_VBUS_ACT_NONE;
    }
    if (sample->otg_host_active != 0U) {
        fsm->absent_streak = 0U;
        fsm->otg_skip_count++;
        return TB376FC_USB_VBUS_ACT_NONE;
    }
    if (sample->telemetry_valid == 0U) {
        fsm->absent_streak = 0U;
        return TB376FC_USB_VBUS_ACT_NONE;
    }
    if (sample->has_vbus_mv != 0U) {
        vbus_absent = (sample->usb_online == 0U &&
                       sample->usb_vbus_mv < TB376FC_USB_VBUS_UNPLUG_MAX_MV) ? 1 : 0;
        vbus_present = (sample->usb_online != 0U ||
                        sample->usb_vbus_mv >= TB376FC_USB_VBUS_REPLUG_MIN_MV) ? 1 : 0;
    } else {
        vbus_absent = (sample->usb_online == 0U) ? 1 : 0;
        vbus_present = (sample->usb_online != 0U) ? 1 : 0;
    }

    /*
     * Suspended -> Active: immediate 1-sample resume on VBUS return regardless of
     * sample_seq repeat (eliminates SmartBattery updateStatus() -> last_usb_online
     * store ordering race so replug never waits an extra 2-5 s poll period!).
     */
    if (fsm->state == TB376FC_USB_VBUS_STATE_SUSPENDED) {
        fsm->has_last_seq = 1U;
        fsm->last_sample_seq = sample->sample_seq;
        fsm->last_usb_online = (sample->usb_online != 0U) ? 1U : 0U;
        fsm->last_usb_vbus_mv = sample->usb_vbus_mv;
        if (vbus_present) {
            fsm->absent_streak = 0U;
            return TB376FC_USB_VBUS_ACT_RESUME;
        }
        return TB376FC_USB_VBUS_ACT_NONE;
    }

    /*
     * Active state:
     *   - VBUS present clears any pending absent_streak immediately (even on same seq).
     *   - VBUS absent ONLY advances the 2-sample debounce on a NEW sample_seq so a
     *     single ADSP/PMIC glitch sample polled repeatedly can never trigger suspend.
     */
    if (vbus_present) {
        fsm->absent_streak = 0U;
        fsm->has_last_seq = 1U;
        fsm->last_sample_seq = sample->sample_seq;
        fsm->last_usb_online = (sample->usb_online != 0U) ? 1U : 0U;
        fsm->last_usb_vbus_mv = sample->usb_vbus_mv;
        return TB376FC_USB_VBUS_ACT_NONE;
    }

    if (fsm->has_last_seq != 0U && sample->sample_seq == fsm->last_sample_seq) {
        return TB376FC_USB_VBUS_ACT_NONE;
    }

    fsm->has_last_seq = 1U;
    fsm->last_sample_seq = sample->sample_seq;
    fsm->last_usb_online = (sample->usb_online != 0U) ? 1U : 0U;
    fsm->last_usb_vbus_mv = sample->usb_vbus_mv;

    if (vbus_absent) {
        if (fsm->absent_streak < TB376FC_USB_VBUS_DEBOUNCE_SAMPLES) {
            fsm->absent_streak++;
        }
        if (fsm->absent_streak >= TB376FC_USB_VBUS_DEBOUNCE_SAMPLES) {
            return TB376FC_USB_VBUS_ACT_SUSPEND;
        }
    } else {
        /* Hysteresis deadband [2000, 4000) mV: reset absent debounce counter */
        fsm->absent_streak = 0U;
    }
    return TB376FC_USB_VBUS_ACT_NONE;
}

static inline void tb376fc_usb_vbus_fsm_commit_suspend(Tb376fcUsbVbusFsm *fsm, uint32_t hw_ok) {
    if (!fsm) {
        return;
    }
    fsm->absent_streak = 0U;
    if (hw_ok != 0U) {
        fsm->state = TB376FC_USB_VBUS_STATE_SUSPENDED;
        fsm->suspend_count++;
    } else {
        fsm->suspend_err_count++;
    }
}

static inline void tb376fc_usb_vbus_fsm_commit_resume(Tb376fcUsbVbusFsm *fsm, uint32_t hw_ok) {
    if (!fsm) {
        return;
    }
    fsm->absent_streak = 0U;
    if (hw_ok != 0U) {
        fsm->state = TB376FC_USB_VBUS_STATE_ACTIVE;
        fsm->resume_count++;
    } else {
        fsm->resume_err_count++;
        /* Allow retry on next sample/tick if transient HW error occurred */
        fsm->has_last_seq = 0U;
    }
}

/*
 * Synchronize VBUS FSM state after OTG Host exit runs DWC3 Device soft-reset:
 * HW is now ACTIVE (DCTL.RUN_STOP=1, SUSPHY=0), so force FSM back to ACTIVE
 * while preserving enabled flag and telemetry counters so subsequent unplugged
 * S2Idle cleanly re-triggers 2-sample debounce -> ACT_SUSPEND.
 */
static inline void tb376fc_usb_vbus_fsm_on_host_exit_reset(Tb376fcUsbVbusFsm *fsm) {
    if (!fsm) {
        return;
    }
    fsm->state = TB376FC_USB_VBUS_STATE_ACTIVE;
    fsm->absent_streak = 0U;
    fsm->has_last_seq = 0U;
}

/* ============================================================================
 * 5. Poll Sleep Interval Calculator (Exact DWC3 Adaptive + S2Idle 500 ms + 1000 ms Suspended)
 * ============================================================================ */
static inline uint32_t tb376fc_usb_s2idle_is_asleep(uint32_t s2idle_state) {
    return (s2idle_state == TB376FC_USB_S2IDLE_STATE_BLANKED ||
            s2idle_state == TB376FC_USB_S2IDLE_STATE_QUIESCED) ? 1U : 0U;
}

#define TB376FC_USB_S2IDLE_HB_MS                UINT32_C(60000)

static inline uint32_t tb376fc_usb_s2idle_should_gate_ncm(
    uint32_t vbus_track_enabled,
    uint32_t vbus_suspended,
    uint32_t s2idle_state) {
    if (vbus_track_enabled == 0U || vbus_suspended != 0U) {
        return 0U;
    }
    return tb376fc_usb_s2idle_is_asleep(s2idle_state);
}

/*
 * Stretch tethered USB-DBG periodic heartbeat logging from 5 s to 60 s during
 * S2Idle (matching Wi-Fi S2Idle heartbeat cadence) while preserving explicit
 * disable (base_hb_ms == 0), tb376fc-usb-vbus-track=0 rollback, and custom
 * intervals >= 60 s. Host RX commands (RBT1/KEY1/PWR1/FBCAP) still poll at 500 ms.
 */
static inline uint32_t tb376fc_usb_s2idle_effective_hb_ms(
    uint32_t base_hb_ms,
    uint32_t vbus_track_enabled,
    uint32_t s2idle_state) {
    if (base_hb_ms == 0U) {
        return 0U;
    }
    if (vbus_track_enabled != 0U && tb376fc_usb_s2idle_is_asleep(s2idle_state) != 0U) {
        return (base_hb_ms > TB376FC_USB_S2IDLE_HB_MS) ? base_hb_ms : TB376FC_USB_S2IDLE_HB_MS;
    }
    return base_hb_ms;
}

static inline uint32_t tb376fc_usb_vbus_compute_poll_sleep_ms_s2idle(
    uint32_t vbus_track_enabled,
    uint32_t vbus_suspended,
    uint32_t usb_adaptive,
    uint32_t configured,
    uint32_t s2idle_state,
    uint32_t active,
    uint32_t dbg_rx_active,
    uint32_t *in_out_quiet_ms,
    uint32_t prev_sleep_ms) {
    /* Priority 1: Unplugged VBUS PHY-suspended -> 1000 ms (1 Hz) regardless of S2Idle state */
    if (vbus_track_enabled != 0U && vbus_suspended != 0U) {
        if (in_out_quiet_ms) {
            *in_out_quiet_ms = 0U;
        }
        return TB376FC_USB_VBUS_SUSPENDED_POLL_MS;
    }
    /* Priority 2 (USB-SLEEP-01): Tethered S2Idle sleep (state 2=BLANKED or 3=QUIESCED).
     *   - Preserves explicit tb376fc-usb-vbus-track=0 rollback (vbus_track_enabled == 0 bypasses).
     *   - Unsolicited en0 NCM TX / outbound DBG TX / DWC3 events (active) NEVER reset quiet_ms.
     *   - Incoming host USB-DBG RX command (dbg_rx_active, e.g. KEY1/PING) gets brief <=10 ms
     *     1 ms burst turnaround, then locks cleanly to 500 ms (2 Hz -> cuts tethered S2Idle wakes -60%). */
    if (vbus_track_enabled != 0U && tb376fc_usb_s2idle_is_asleep(s2idle_state) != 0U) {
        if (dbg_rx_active != 0U) {
            if (in_out_quiet_ms) {
                *in_out_quiet_ms = 0U;
            }
            return 1U;
        }
        if (in_out_quiet_ms) {
            uint32_t q = *in_out_quiet_ms;
            if (prev_sleep_ms >= TB376FC_USB_S2IDLE_POLL_MS) {
                if (q < TB376FC_USB_S2IDLE_DBG_BURST_QUIET_MS) {
                    q = TB376FC_USB_S2IDLE_DBG_BURST_QUIET_MS;
                }
                *in_out_quiet_ms = q;
                return TB376FC_USB_S2IDLE_POLL_MS;
            }
            if (q < TB376FC_USB_S2IDLE_DBG_BURST_QUIET_MS) {
                const uint32_t step = (prev_sleep_ms > 0U) ? prev_sleep_ms : 1U;
                q = (step > TB376FC_USB_S2IDLE_DBG_BURST_QUIET_MS - q)
                        ? TB376FC_USB_S2IDLE_DBG_BURST_QUIET_MS
                        : (q + step);
                *in_out_quiet_ms = q;
                if (q < TB376FC_USB_S2IDLE_DBG_BURST_QUIET_MS) {
                    return 1U;
                }
            }
        }
        return TB376FC_USB_S2IDLE_POLL_MS;
    }
    /* Priority 3: Awake VBUS-present (exact sealed DWC3 adaptive parity) */
    if (usb_adaptive == 0U) {
        return 1U;
    }
    if (active != 0U) {
        if (in_out_quiet_ms) {
            *in_out_quiet_ms = 0U;
        }
        return 1U;
    }
    {
        uint32_t q = in_out_quiet_ms ? *in_out_quiet_ms : 0U;
        if (q < 1000U) {
            if (prev_sleep_ms > 1000U - q) {
                q = 1000U;
            } else {
                q += prev_sleep_ms;
            }
        }
        if (in_out_quiet_ms) {
            *in_out_quiet_ms = q;
        }
        if (q < 50U) {
            return 1U;
        }
        return (configured != 0U) ? 5U : 20U;
    }
}

static inline uint32_t tb376fc_usb_vbus_compute_poll_sleep_ms(
    uint32_t vbus_track_enabled,
    uint32_t vbus_suspended,
    uint32_t usb_adaptive,
    uint32_t configured,
    uint32_t active,
    uint32_t *in_out_quiet_ms,
    uint32_t prev_sleep_ms) {
    return tb376fc_usb_vbus_compute_poll_sleep_ms_s2idle(
        vbus_track_enabled,
        vbus_suspended,
        usb_adaptive,
        configured,
        TB376FC_USB_S2IDLE_STATE_ACTIVE,
        active,
        0U,
        in_out_quiet_ms,
        prev_sleep_ms);
}

/* ============================================================================
 * 6. Pure-Logic QSCRATCH + DWC3 PHY Suspend / Resume Register Sequencer
 * ============================================================================ */
typedef struct Tb376fcUsbVbusRegOps {
    void *ctx;
    int (*read32)(void *ctx, uint64_t phys_addr, uint32_t *out_val);
    int (*write32)(void *ctx, uint64_t phys_addr, uint32_t val);
    void (*dsb)(void *ctx);
    void (*udelay)(void *ctx, uint32_t usec);
} Tb376fcUsbVbusRegOps;

typedef struct Tb376fcUsbVbusRegSnap {
    uint32_t hs_before;
    uint32_t hs_after;
    uint32_t ss_before;
    uint32_t ss_after;
    uint32_t gusb2_before;
    uint32_t gusb2_after;
    uint32_t gusb3_before;
    uint32_t gusb3_after;
} Tb376fcUsbVbusRegSnap;

static inline int tb376fc_usb_vbus_reg_write_checked(
    const Tb376fcUsbVbusRegOps *ops,
    uint64_t pa,
    uint32_t val) {
    if (!ops || !ops->write32) {
        return -1;
    }
    if (!tb376fc_usb_vbus_is_safe_reg_write(pa, val)) {
        return -2;
    }
    return (ops->write32(ops->ctx, pa, val) == 0) ? 0 : -3;
}

/*
 * Step 2-3 of VBUS-loss suspend (called AFTER DCTL.RUN_STOP=0 & DSTS.DEVCTRLHLT=1):
 *   1. Clear QSCRATCH HS_PHY_CTRL bit 20 (keeping SW_SESSVLD_SEL bit 28 set)
 *   2. Clear QSCRATCH SS_PHY_CTRL bit 24 (LANE0_PWR_PRESENT) + dsb
 *   3. Set GUSB2PHYCFG0.SUSPHY (bit 6) & GUSB3PIPECTL0.SUSPHY (bit 17) + dsb
 */
static inline int tb376fc_usb_vbus_hw_enter_phy_suspend(
    const Tb376fcUsbVbusRegOps *ops,
    Tb376fcUsbVbusRegSnap *out_snap) {
    uint32_t hs = 0U, ss = 0U, g2 = 0U, g3 = 0U;
    uint32_t new_hs = 0U, new_ss = 0U, new_g2 = 0U, new_g3 = 0U;

    if (!ops || !ops->read32 || !ops->write32) {
        return -1;
    }
    if (ops->read32(ops->ctx, TB376FC_USB_VBUS_QSCRATCH_HS_PA, &hs) != 0 ||
        ops->read32(ops->ctx, TB376FC_USB_VBUS_QSCRATCH_SS_PA, &ss) != 0 ||
        ops->read32(ops->ctx, TB376FC_USB_VBUS_DWC3_GUSB2_PA, &g2) != 0 ||
        ops->read32(ops->ctx, TB376FC_USB_VBUS_DWC3_GUSB3_PA, &g3) != 0) {
        return -3;
    }

    new_hs = tb376fc_usb_qscratch_hs_suspend_val(hs);
    new_ss = tb376fc_usb_qscratch_ss_suspend_val(ss);
    new_g2 = tb376fc_usb_gusb2_suspend_val(g2);
    new_g3 = tb376fc_usb_gusb3_suspend_val(g3);

    if (tb376fc_usb_vbus_reg_write_checked(ops, TB376FC_USB_VBUS_QSCRATCH_HS_PA, new_hs) != 0 ||
        tb376fc_usb_vbus_reg_write_checked(ops, TB376FC_USB_VBUS_QSCRATCH_SS_PA, new_ss) != 0) {
        return -3;
    }
    if (ops->dsb) {
        ops->dsb(ops->ctx);
    }

    if (tb376fc_usb_vbus_reg_write_checked(ops, TB376FC_USB_VBUS_DWC3_GUSB2_PA, new_g2) != 0 ||
        tb376fc_usb_vbus_reg_write_checked(ops, TB376FC_USB_VBUS_DWC3_GUSB3_PA, new_g3) != 0) {
        return -3;
    }
    if (ops->dsb) {
        ops->dsb(ops->ctx);
    }

    if (out_snap) {
        out_snap->hs_before = hs;
        out_snap->hs_after = new_hs;
        out_snap->ss_before = ss;
        out_snap->ss_after = new_ss;
        out_snap->gusb2_before = g2;
        out_snap->gusb2_after = new_g2;
        out_snap->gusb3_before = g3;
        out_snap->gusb3_after = new_g3;
    }
    return 0;
}

/*
 * Step 1-2 of VBUS-return resume (called BEFORE initPeripheralRegisters / DCTL.RUN_STOP=1):
 *   1. Clear GUSB2PHYCFG0.SUSPHY & GUSB3PIPECTL0.SUSPHY + dsb + 1 ms PHY settle
 *   2. Enforce clean QSCRATCH VBUS low -> 20 ms debounce edge -> high
 *      (HS_PHY_CTRL bits 28|20, SS_PHY_CTRL bit 24) + dsb
 */
static inline int tb376fc_usb_vbus_hw_exit_phy_suspend_and_edge(
    const Tb376fcUsbVbusRegOps *ops,
    Tb376fcUsbVbusRegSnap *out_snap) {
    uint32_t hs = 0U, ss = 0U, g2 = 0U, g3 = 0U;
    uint32_t new_g2 = 0U, new_g3 = 0U;
    uint32_t low_hs = 0U, low_ss = 0U, hi_hs = 0U, hi_ss = 0U;

    if (!ops || !ops->read32 || !ops->write32) {
        return -1;
    }
    if (ops->read32(ops->ctx, TB376FC_USB_VBUS_DWC3_GUSB2_PA, &g2) != 0 ||
        ops->read32(ops->ctx, TB376FC_USB_VBUS_DWC3_GUSB3_PA, &g3) != 0) {
        return -3;
    }

    new_g2 = tb376fc_usb_gusb2_resume_val(g2);
    new_g3 = tb376fc_usb_gusb3_resume_val(g3);
    if (tb376fc_usb_vbus_reg_write_checked(ops, TB376FC_USB_VBUS_DWC3_GUSB2_PA, new_g2) != 0 ||
        tb376fc_usb_vbus_reg_write_checked(ops, TB376FC_USB_VBUS_DWC3_GUSB3_PA, new_g3) != 0) {
        return -3;
    }
    if (ops->dsb) {
        ops->dsb(ops->ctx);
    }
    if (ops->udelay) {
        ops->udelay(ops->ctx, TB376FC_USB_VBUS_PHY_WAKE_SETTLE_US);
    }

    if (ops->read32(ops->ctx, TB376FC_USB_VBUS_QSCRATCH_HS_PA, &hs) != 0 ||
        ops->read32(ops->ctx, TB376FC_USB_VBUS_QSCRATCH_SS_PA, &ss) != 0) {
        return -3;
    }
    low_hs = tb376fc_usb_qscratch_hs_suspend_val(hs);
    low_ss = tb376fc_usb_qscratch_ss_suspend_val(ss);
    hi_hs = tb376fc_usb_qscratch_hs_resume_val(hs);
    hi_ss = tb376fc_usb_qscratch_ss_resume_val(ss);

    if (tb376fc_usb_vbus_reg_write_checked(ops, TB376FC_USB_VBUS_QSCRATCH_HS_PA, low_hs) != 0 ||
        tb376fc_usb_vbus_reg_write_checked(ops, TB376FC_USB_VBUS_QSCRATCH_SS_PA, low_ss) != 0) {
        return -3;
    }
    if (ops->dsb) {
        ops->dsb(ops->ctx);
    }
    if (ops->udelay) {
        ops->udelay(ops->ctx, TB376FC_USB_VBUS_REPLUG_EDGE_US);
    }

    if (tb376fc_usb_vbus_reg_write_checked(ops, TB376FC_USB_VBUS_QSCRATCH_HS_PA, hi_hs) != 0 ||
        tb376fc_usb_vbus_reg_write_checked(ops, TB376FC_USB_VBUS_QSCRATCH_SS_PA, hi_ss) != 0) {
        return -3;
    }
    if (ops->dsb) {
        ops->dsb(ops->ctx);
    }

    if (out_snap) {
        out_snap->hs_before = hs;
        out_snap->hs_after = hi_hs;
        out_snap->ss_before = ss;
        out_snap->ss_after = hi_ss;
        out_snap->gusb2_before = g2;
        out_snap->gusb2_after = new_g2;
        out_snap->gusb3_before = g3;
        out_snap->gusb3_after = new_g3;
    }
    return 0;
}

/* ============================================================================
 * 7. Monotonic Wall-Clock Time Helpers (HYG-01: Real Ns/Sec & Heartbeat Drift Fix)
 * ============================================================================ */
#define TB376FC_USB_NS_PER_SEC                  UINT64_C(1000000000)
#define TB376FC_USB_NS_PER_MS                   UINT64_C(1000000)
#define TB376FC_USB_DEFAULT_TIMEBASE_HZ         UINT64_C(24000000)

static inline uint64_t tb376fc_usb_ns_to_sec(uint64_t delta_ns) {
    return delta_ns / TB376FC_USB_NS_PER_SEC;
}

static inline uint64_t tb376fc_usb_ns_to_ms(uint64_t delta_ns) {
    return delta_ns / TB376FC_USB_NS_PER_MS;
}

static inline uint64_t tb376fc_usb_ticks_to_sec_hz(
    uint64_t now_ticks,
    uint64_t start_ticks,
    uint64_t timebase_hz) {
    const uint64_t hz = (timebase_hz != UINT64_C(0)) ? timebase_hz : TB376FC_USB_DEFAULT_TIMEBASE_HZ;
    if (now_ticks <= start_ticks) {
        return UINT64_C(0);
    }
    return (now_ticks - start_ticks) / hz;
}

/* ============================================================================
 * 8. DWC3 Device-vs-OTG-Host Concurrent Poll Gate
 * ============================================================================ */
static inline uint32_t tb376fc_usb_should_poll_device(
    uint32_t usb_suspended,
    uint32_t otg_host_active) {
    return (usb_suspended == 0U && otg_host_active == 0U) ? 1U : 0U;
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* TB376FC_DWC3_VBUS_TRACK_H */
