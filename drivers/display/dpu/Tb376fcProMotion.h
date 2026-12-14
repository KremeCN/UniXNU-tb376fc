/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / CSOT NT36536)
 * (W1-A2) — Pure-VFP Adaptive ProMotion (60<->120 Hz + Stylus 120 Hz Boost)
 * & Synchronized VSync PLL Re-Anchor + Underrun/Skew Auto-Fallback Watchdog.
 *
 * Verified against:
 *   - analysis/runtime/root-capture/running.dts (qcom,mdss_dsi_csot_nt36536_144hz_vid)
 *   - drivers/specs/spec_a1_a2_a6_power_disp_chg.md (Section 2)
 *   - drivers/specs/spec_s1_stylus_master.md (tb376fc_touch_stylus_active synergy)
 *
 * Freestanding C11 -pedantic & C++17 compatible:
 *   - 0 FP/SIMD (-mgeneral-regs-only safe)
 *   - 0 dynamic allocation, 0 libc builtins
 *   - 0 impact on NativeLegacyDisplay class layout (file-scope POD state only; c2_idx == 6)
 */
#ifndef TB376FC_PROMOTION_H
#define TB376FC_PROMOTION_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Boot-arg modes (tb376fc-promotion=0|1|2) */
enum {
    TB376FC_PROMO_MODE_OFF       = 0U, /* Fixed tb376fc-dfps=120 (kill-switch) */
    TB376FC_PROMO_MODE_60_120    = 1U, /* Production default: adaptive Pure-VFP 60<->120 Hz */
    TB376FC_PROMO_MODE_30_60_120 = 2U  /* Experimental: adds 30 Hz static reading tier */
};

/* Governor FSM states */
enum {
    TB376FC_PROMO_STATE_OFF      = 0U,
    TB376FC_PROMO_STATE_HIGH_120 = 1U,
    TB376FC_PROMO_STATE_LOW_60   = 2U,
    TB376FC_PROMO_STATE_LOW_30   = 3U,
    TB376FC_PROMO_STATE_STANDBY  = 4U,
    TB376FC_PROMO_STATE_FAULTED  = 5U
};

/* Switch reason codes (for telemetry & diagnostics) */
enum {
    TB376FC_PROMO_REASON_NONE        = 0U,
    TB376FC_PROMO_REASON_TOUCH       = 1U,
    TB376FC_PROMO_REASON_STYLUS      = 2U,
    TB376FC_PROMO_REASON_FLIP_BURST  = 3U,
    TB376FC_PROMO_REASON_EXT_BOOST   = 4U,
    TB376FC_PROMO_REASON_BACKLIGHT   = 5U,
    TB376FC_PROMO_REASON_WAKE_HOLD   = 6U,
    TB376FC_PROMO_REASON_IDLE_DROP   = 7U,
    TB376FC_PROMO_REASON_LOW_FPS_VID = 8U,
    TB376FC_PROMO_REASON_STATIC_30   = 9U,
    TB376FC_PROMO_REASON_WATCHDOG    = 10U,
    TB376FC_PROMO_REASON_EXT_MIRROR  = 11U
};

/* Binary-verified CSOT NT36536 Pure-VFP timing constants (htotal_pclk = 624 = 0x270) */
#define TB376FC_PROMO_HTOTAL_PCLK_VFP    UINT32_C(624)
#define TB376FC_PROMO_VTOTAL_120HZ       UINT32_C(2440)
#define TB376FC_PROMO_VTOTAL_60HZ        UINT32_C(4880)
#define TB376FC_PROMO_VTOTAL_30HZ        UINT32_C(9760)

#define TB376FC_PROMO_DSI_TOT_120HZ      UINT32_C(0x0987026f)
#define TB376FC_PROMO_INTF_VP_120HZ      UINT32_C(0x00173b80)
#define TB376FC_PROMO_INTF_PFS_120HZ     UINT32_C(0x00173911)
#define TB376FC_PROMO_INTF_DR_120HZ      UINT32_C(0x00000987)

#define TB376FC_PROMO_DSI_TOT_60HZ       UINT32_C(0x130f026f)
#define TB376FC_PROMO_INTF_VP_60HZ       UINT32_C(0x002e7700)
#define TB376FC_PROMO_INTF_PFS_60HZ      UINT32_C(0x002e7491)
#define TB376FC_PROMO_INTF_DR_60HZ       UINT32_C(0x0000130f)

#define TB376FC_PROMO_DSI_TOT_30HZ       UINT32_C(0x261f026f)
#define TB376FC_PROMO_INTF_VP_30HZ       UINT32_C(0x005cee00)
#define TB376FC_PROMO_INTF_PFS_30HZ      UINT32_C(0x005ceb91)
#define TB376FC_PROMO_INTF_DR_30HZ       UINT32_C(0x0000261f)

/* Opt-in experimental 144 Hz dfps_custom constants (htotal_pclk = 560, vtotal = 2270; TURBO 660 MHz) */
#define TB376FC_PROMO_HTOTAL_PCLK_144HZ  UINT32_C(560)
#define TB376FC_PROMO_VTOTAL_144HZ       UINT32_C(2270)
#define TB376FC_PROMO_DSI_ACTH_144HZ     UINT32_C(0x01f40020)
#define TB376FC_PROMO_DSI_ACTV_144HZ     UINT32_C(0x08c40036)
#define TB376FC_PROMO_DSI_TOT_144HZ      UINT32_C(0x08dd022f)
#define TB376FC_PROMO_INTF_HS_144HZ      UINT32_C(0x02300010)
#define TB376FC_PROMO_INTF_VP_144HZ      UINT32_C(0x001365a0)
#define TB376FC_PROMO_INTF_VS_144HZ      UINT32_C(0x00007620)
#define TB376FC_PROMO_INTF_VE_144HZ      UINT32_C(0x00132cbf)
#define TB376FC_PROMO_INTF_HCTL_144HZ    UINT32_C(0x01f30020)
#define TB376FC_PROMO_INTF_PFS_144HZ     UINT32_C(0x00136371)
#define TB376FC_PROMO_INTF_DR_144HZ      UINT32_C(0x000008dd)
#define TB376FC_PROMO_PLL0_L_1980MHZ     UINT32_C(0x00440067)
#define TB376FC_PROMO_PLL0_ALPHA_1980MHZ UINT32_C(0x00002000)
#define TB376FC_PROMO_MDP_CLK_144HZ_MHZ  UINT32_C(660)
#define TB376FC_PROMO_MMCX_LVL_TURBO     UINT32_C(7)

/* Register offsets (relative to DSI0/DSI1, INTF1/INTF2, CTL0 bases) */
#define TB376FC_PROMO_DSI_REG_TOTAL      UINT32_C(0x02c)
#define TB376FC_PROMO_DSI_REG_TFLUSH     UINT32_C(0x1e4)
#define TB376FC_PROMO_DSI_REG_TDB_MODE   UINT32_C(0x1e8)
#define TB376FC_PROMO_INTF_REG_CFG       UINT32_C(0x004)
#define TB376FC_PROMO_INTF_REG_VP        UINT32_C(0x00c)
#define TB376FC_PROMO_INTF_REG_FCNT      UINT32_C(0x0ac)
#define TB376FC_PROMO_INTF_REG_LCNT      UINT32_C(0x0b0)
#define TB376FC_PROMO_INTF_REG_PFS       UINT32_C(0x170)
#define TB376FC_PROMO_INTF_REG_DR        UINT32_C(0x420)
#define TB376FC_PROMO_INTF_CFG_PFS_BIT   UINT32_C(0x80000000)
#define TB376FC_PROMO_CTL0_REG_FLUSH     UINT32_C(0x018)
#define TB376FC_PROMO_CTL0_REG_INTF_FL   UINT32_C(0x110)
#define TB376FC_PROMO_CTL0_INTF12_MASK   UINT32_C(0x6)
#define TB376FC_PROMO_CTL0_FLUSH_MASK    UINT32_C(0x80000003) /* VIG0|VIG1|ACTIVE_CTL_FLUSH */

/* Safe mid-active line window margins (lines @ 3.407 us/line => >= 1.19 ms / 1.33 ms away from VSync) */
#define TB376FC_PROMO_SAFE_LINE_MIN      UINT32_C(350)
#define TB376FC_PROMO_SAFE_LINE_TAIL_PAD UINT32_C(390)

/* Default hysteresis & watchdog parameters */
#define TB376FC_PROMO_TOUCH_HOLD_MS      UINT32_C(1500)
#define TB376FC_PROMO_STYLUS_HOLD_MS     UINT32_C(1500)
#define TB376FC_PROMO_FLIP_IDLE_MS       UINT32_C(1000)
#define TB376FC_PROMO_MIN_HIGH_DWELL_MS  UINT32_C(2500) /* DISP-PACING-04: anti-ping-pong 120<->60 Hz dwell */
#define TB376FC_PROMO_WAKE_HOLD_MS       UINT32_C(2000)
#define TB376FC_PROMO_STATIC_30_HOLD_MS  UINT32_C(5000)
#define TB376FC_PROMO_BURST_WIN_MS       UINT32_C(21)  /* >45 fps (strictly below 30 fps 33 ms!) */
#define TB376FC_PROMO_BURST_MIN_FLIPS    UINT32_C(2)
#define TB376FC_PROMO_LOW_FPS_MIN_DT_MS  UINT32_C(22)  /* <= 45 fps steady content (disjoint from burst!) */
#define TB376FC_PROMO_LOW_FPS_MAX_DT_MS  UINT32_C(1000) /* >= 1 fps (covers 24/30 fps video & 2 Hz caret) */
#define TB376FC_PROMO_LOW_FPS_STREAK     UINT32_C(16)
#define TB376FC_PROMO_MAX_SKEW_LINES     UINT32_C(4)
#define TB376FC_PROMO_DB_CLEAR_FRAMES    UINT32_C(3)

typedef struct Tb376fcPromoVfpTiming {
    uint32_t hz;
    uint32_t htotalPclk;
    uint32_t vtotal;
    uint32_t dsiTotal;
    uint32_t intfVp;
    uint32_t intfPfs;
    uint32_t intfDr;
    uint8_t  isPureVfp;
    uint8_t  reserved[3];
} Tb376fcPromoVfpTiming;

typedef struct Tb376fcPromoCustom144Timing {
    uint32_t hz;
    uint32_t htotalPclk;
    uint32_t vtotal;
    uint32_t dsiActiveH;
    uint32_t dsiActiveV;
    uint32_t dsiTotal;
    uint32_t intfHsyncCtl;
    uint32_t intfVp;
    uint32_t intfDisplayVStart;
    uint32_t intfDisplayVEnd;
    uint32_t intfDisplayHctl;
    uint32_t intfPfs;
    uint32_t intfDr;
    uint32_t pll0LVal;
    uint32_t pll0AlphaVal;
    uint32_t reqMdpClkMhz;
    uint32_t reqMmcxLvl;
    uint8_t  isPureVfp;
    uint8_t  reserved[3];
} Tb376fcPromoCustom144Timing;

typedef struct Tb376fcPromoConfig {
    uint32_t touchHoldMs;
    uint32_t stylusHoldMs;
    uint32_t flipIdleMs;
    uint32_t minHighDwellMs;
    uint32_t wakeHoldMs;
    uint32_t static30HoldMs;
    uint32_t burstWindowMs;
    uint32_t burstMinFlips;
    uint32_t lowFpsMinDtMs;
    uint32_t lowFpsMaxDtMs;
    uint32_t lowFpsConsecFrames;
    uint32_t maxSkewLines;
} Tb376fcPromoConfig;

typedef struct Tb376fcPromoInputs {
    uint64_t nowMs;
    uint32_t touchSeq;
    uint32_t touchCount;
    uint32_t stylusActive;
    uint32_t externalBoostSeq;
    uint32_t flipCount;
    uint32_t blReqCount;
    uint8_t  panelPowered;
    uint8_t  swapInFlight;
    uint8_t  extDisplayActive;
    uint8_t  reserved[1];
} Tb376fcPromoInputs;

/* PROMO-SLEEP-01: Filter backlight HW writes so only brightening (curLevel > prevLevel)
 * advances blReqCount; dim-to-sleep fade and ambient dim-down never bounce 60 -> 120 Hz. */
typedef struct Tb376fcPromoBlFilter {
    uint32_t lastHwWrites;
    uint32_t lastLevel;
    uint32_t brightSeq;
    uint8_t  initialized;
    uint8_t  reserved[3];
} Tb376fcPromoBlFilter;

typedef struct Tb376fcPromoDecision {
    uint32_t targetHz;
    uint32_t reason;
    uint8_t  needSwitch;
    uint8_t  deferredBusy;
    uint8_t  reserved[2];
} Tb376fcPromoDecision;

typedef struct Tb376fcPromoState {
    Tb376fcPromoConfig cfg;
    uint32_t mode;
    uint32_t fsmState;
    uint32_t currentHz;
    uint32_t pendingTargetHz;
    uint32_t pendingReason;
    uint32_t lastTouchSeq;
    uint32_t lastExtBoostSeq;
    uint32_t lastFlipCount;
    uint32_t lastBlReqCount;
    uint32_t burstFlipAccum;
    uint32_t slowFlipStreak;
    uint64_t highEnteredMs;
    uint64_t low60EnteredMs;
    uint64_t lastTouchMs;
    uint64_t lastStylusMs;
    uint64_t lastFlipMs;
    uint64_t holdUntilMs;
    uint64_t burstWindowStartMs;
    uint32_t switchFrameAnchor;
    uint32_t preSwitchUf0;
    uint32_t preSwitchUf1;
    uint32_t switchesTo120;
    uint32_t switchesTo60;
    uint32_t switchesTo30;
    uint32_t stylusBoosts;
    uint32_t faults;
    uint8_t  hwReady;
    uint8_t  dbClearPending;
    uint8_t  faultLatched;
    uint8_t  panelWasPowered;
} Tb376fcPromoState;

typedef struct Tb376fcPromoPllAnchor {
    uint32_t hwVtotal;
    uint32_t vsyncHz;
    uint32_t hwLatchLine;
    uint8_t  hwHaveLastSample;
    uint8_t  reserved[3];
    uint64_t vsyncInterval;
    uint64_t hwPeriodTicks;
    uint64_t vsyncNext;
} Tb376fcPromoPllAnchor;

typedef struct Tb376fcPromoHwOps {
    void     *ctx;
    uint32_t (*rdDsi)(void *ctx, uint32_t idx, uint32_t off);
    void     (*wrDsi)(void *ctx, uint32_t idx, uint32_t off, uint32_t val);
    uint32_t (*rdIntf)(void *ctx, uint32_t idx, uint32_t off);
    void     (*wrIntf)(void *ctx, uint32_t idx, uint32_t off, uint32_t val);
    uint32_t (*rdCtl0)(void *ctx, uint32_t off);
    void     (*wrCtl0)(void *ctx, uint32_t off, uint32_t val);
    void     (*dsbSt)(void *ctx);
    void     (*dsbSy)(void *ctx);
    void     (*delayUs)(void *ctx, uint32_t us);
    uint32_t (*irqDisable)(void *ctx);
    void     (*irqRestore)(void *ctx, uint32_t token);
} Tb376fcPromoHwOps;

static inline Tb376fcPromoConfig tb376fc_promo_default_config(void) {
    Tb376fcPromoConfig c;
    c.touchHoldMs        = TB376FC_PROMO_TOUCH_HOLD_MS;
    c.stylusHoldMs       = TB376FC_PROMO_STYLUS_HOLD_MS;
    c.flipIdleMs         = TB376FC_PROMO_FLIP_IDLE_MS;
    c.minHighDwellMs     = TB376FC_PROMO_MIN_HIGH_DWELL_MS;
    c.wakeHoldMs         = TB376FC_PROMO_WAKE_HOLD_MS;
    c.static30HoldMs     = TB376FC_PROMO_STATIC_30_HOLD_MS;
    c.burstWindowMs      = TB376FC_PROMO_BURST_WIN_MS;
    c.burstMinFlips      = TB376FC_PROMO_BURST_MIN_FLIPS;
    c.lowFpsMinDtMs      = TB376FC_PROMO_LOW_FPS_MIN_DT_MS;
    c.lowFpsMaxDtMs      = TB376FC_PROMO_LOW_FPS_MAX_DT_MS;
    c.lowFpsConsecFrames = TB376FC_PROMO_LOW_FPS_STREAK;
    c.maxSkewLines       = TB376FC_PROMO_MAX_SKEW_LINES;
    return c;
}

static inline bool tb376fc_promo_get_vfp_timing(uint32_t hz, Tb376fcPromoVfpTiming *out) {
    if (!out) return false;
    out->htotalPclk = TB376FC_PROMO_HTOTAL_PCLK_VFP;
    out->isPureVfp  = 1U;
    out->reserved[0] = 0U;
    out->reserved[1] = 0U;
    out->reserved[2] = 0U;
    if (hz == 120U) {
        out->hz       = 120U;
        out->vtotal   = TB376FC_PROMO_VTOTAL_120HZ;
        out->dsiTotal = TB376FC_PROMO_DSI_TOT_120HZ;
        out->intfVp   = TB376FC_PROMO_INTF_VP_120HZ;
        out->intfPfs  = TB376FC_PROMO_INTF_PFS_120HZ;
        out->intfDr   = TB376FC_PROMO_INTF_DR_120HZ;
        return true;
    }
    if (hz == 60U) {
        out->hz       = 60U;
        out->vtotal   = TB376FC_PROMO_VTOTAL_60HZ;
        out->dsiTotal = TB376FC_PROMO_DSI_TOT_60HZ;
        out->intfVp   = TB376FC_PROMO_INTF_VP_60HZ;
        out->intfPfs  = TB376FC_PROMO_INTF_PFS_60HZ;
        out->intfDr   = TB376FC_PROMO_INTF_DR_60HZ;
        return true;
    }
    if (hz == 30U) {
        out->hz       = 30U;
        out->vtotal   = TB376FC_PROMO_VTOTAL_30HZ;
        out->dsiTotal = TB376FC_PROMO_DSI_TOT_30HZ;
        out->intfVp   = TB376FC_PROMO_INTF_VP_30HZ;
        out->intfPfs  = TB376FC_PROMO_INTF_PFS_30HZ;
        out->intfDr   = TB376FC_PROMO_INTF_DR_30HZ;
        return true;
    }
    return false;
}

static inline void tb376fc_promo_get_144hz_custom_timing(Tb376fcPromoCustom144Timing *out) {
    if (!out) return;
    out->hz                = 144U;
    out->htotalPclk        = TB376FC_PROMO_HTOTAL_PCLK_144HZ;
    out->vtotal            = TB376FC_PROMO_VTOTAL_144HZ;
    out->dsiActiveH        = TB376FC_PROMO_DSI_ACTH_144HZ;
    out->dsiActiveV        = TB376FC_PROMO_DSI_ACTV_144HZ;
    out->dsiTotal          = TB376FC_PROMO_DSI_TOT_144HZ;
    out->intfHsyncCtl      = TB376FC_PROMO_INTF_HS_144HZ;
    out->intfVp            = TB376FC_PROMO_INTF_VP_144HZ;
    out->intfDisplayVStart = TB376FC_PROMO_INTF_VS_144HZ;
    out->intfDisplayVEnd   = TB376FC_PROMO_INTF_VE_144HZ;
    out->intfDisplayHctl   = TB376FC_PROMO_INTF_HCTL_144HZ;
    out->intfPfs           = TB376FC_PROMO_INTF_PFS_144HZ;
    out->intfDr            = TB376FC_PROMO_INTF_DR_144HZ;
    out->pll0LVal          = TB376FC_PROMO_PLL0_L_1980MHZ;
    out->pll0AlphaVal      = TB376FC_PROMO_PLL0_ALPHA_1980MHZ;
    out->reqMdpClkMhz      = TB376FC_PROMO_MDP_CLK_144HZ_MHZ;
    out->reqMmcxLvl        = TB376FC_PROMO_MMCX_LVL_TURBO;
    out->isPureVfp         = 0U;
    out->reserved[0]       = 0U;
    out->reserved[1]       = 0U;
    out->reserved[2]       = 0U;
}

static inline bool tb376fc_promo_line_in_safe_window(uint32_t curLine, uint32_t curVtotal) {
    if (curVtotal < (TB376FC_PROMO_SAFE_LINE_MIN + TB376FC_PROMO_SAFE_LINE_TAIL_PAD + 100U)) {
        return false;
    }
    return (curLine >= TB376FC_PROMO_SAFE_LINE_MIN) &&
           (curLine <= (curVtotal - TB376FC_PROMO_SAFE_LINE_TAIL_PAD));
}

static inline uint32_t tb376fc_promo_circular_skew(uint32_t line1, uint32_t line2, uint32_t vtotal) {
    uint32_t d = (line1 >= line2) ? (line1 - line2) : (line2 - line1);
    if (vtotal > 0U && d > (vtotal >> 1)) {
        d = (d < vtotal) ? (vtotal - d) : d;
    }
    return d;
}

static inline void tb376fc_promo_init(
    Tb376fcPromoState *st,
    uint32_t mode,
    uint32_t bootHz,
    uint8_t hwReady,
    uint64_t nowMs,
    const Tb376fcPromoConfig *cfgOpt) {
    if (!st) return;
    st->cfg                = cfgOpt ? *cfgOpt : tb376fc_promo_default_config();
    st->mode               = (mode <= TB376FC_PROMO_MODE_30_60_120) ? mode : TB376FC_PROMO_MODE_60_120;
    st->hwReady            = (hwReady != 0U && bootHz == 120U) ? 1U : 0U;
    st->currentHz          = (bootHz == 120U || bootHz == 60U || bootHz == 30U) ? bootHz : 120U;
    st->fsmState           = (st->mode != TB376FC_PROMO_MODE_OFF && st->hwReady != 0U)
                                 ? TB376FC_PROMO_STATE_HIGH_120
                                 : TB376FC_PROMO_STATE_OFF;
    st->pendingTargetHz    = 0U;
    st->pendingReason      = TB376FC_PROMO_REASON_NONE;
    st->lastTouchSeq       = 0U;
    st->lastExtBoostSeq    = 0U;
    st->lastFlipCount      = 0U;
    st->lastBlReqCount     = 0U;
    st->burstFlipAccum     = 0U;
    st->slowFlipStreak     = 0U;
    st->highEnteredMs      = nowMs;
    st->low60EnteredMs     = nowMs;
    st->lastTouchMs        = nowMs;
    st->lastStylusMs       = 0ULL;
    st->lastFlipMs         = nowMs;
    st->holdUntilMs        = nowMs + st->cfg.wakeHoldMs;
    st->burstWindowStartMs = nowMs;
    st->switchFrameAnchor  = 0U;
    st->preSwitchUf0       = 0U;
    st->preSwitchUf1       = 0U;
    st->switchesTo120      = 0U;
    st->switchesTo60       = 0U;
    st->switchesTo30       = 0U;
    st->stylusBoosts       = 0U;
    st->faults             = 0U;
    st->dbClearPending     = 0U;
    st->faultLatched       = 0U;
    st->panelWasPowered    = 1U;
}

static inline void tb376fc_promo_on_power_change(
    Tb376fcPromoState *st,
    uint8_t panelPowered,
    uint64_t nowMs) {
    if (!st) return;
    if (panelPowered == 0U) {
        st->panelWasPowered = 0U;
        st->pendingTargetHz = 0U;
        st->pendingReason   = TB376FC_PROMO_REASON_NONE;
        st->dbClearPending  = 0U;
        st->slowFlipStreak  = 0U;
        st->burstFlipAccum  = 0U;
        if (st->faultLatched == 0U && st->mode != TB376FC_PROMO_MODE_OFF) {
            st->fsmState = TB376FC_PROMO_STATE_STANDBY;
        }
    } else {
        st->panelWasPowered = 1U;
        st->currentHz       = 120U;
        st->pendingTargetHz = 0U;
        st->pendingReason   = TB376FC_PROMO_REASON_NONE;
        st->dbClearPending  = 0U;
        st->highEnteredMs   = nowMs;
        st->lastFlipMs      = nowMs;
        st->holdUntilMs     = nowMs + st->cfg.wakeHoldMs;
        st->slowFlipStreak  = 0U;
        st->burstFlipAccum  = 0U;
        if (st->faultLatched != 0U) {
            st->fsmState = TB376FC_PROMO_STATE_FAULTED;
        } else if (st->mode != TB376FC_PROMO_MODE_OFF && st->hwReady != 0U) {
            st->fsmState = TB376FC_PROMO_STATE_HIGH_120;
        } else {
            st->fsmState = TB376FC_PROMO_STATE_OFF;
        }
    }
}

static inline void tb376fc_promo_bl_filter_on_sleep(Tb376fcPromoBlFilter *flt) {
    if (!flt) return;
    flt->lastLevel   = 0U;
    flt->initialized = 1U;
}

static inline uint32_t tb376fc_promo_filter_bl_bright_seq(
    Tb376fcPromoBlFilter *flt,
    uint8_t panelPowered,
    uint32_t hwWrites,
    uint32_t curLevel) {
    if (!flt) return 0U;
    if (panelPowered == 0U) {
        flt->lastHwWrites = hwWrites;
        flt->lastLevel    = 0U;
        flt->initialized  = 1U;
        return flt->brightSeq;
    }
    if (flt->initialized == 0U) {
        flt->lastHwWrites = hwWrites;
        flt->lastLevel    = curLevel;
        flt->initialized  = 1U;
        return flt->brightSeq;
    }
    if (hwWrites != flt->lastHwWrites) {
        const uint32_t prevLevel = flt->lastLevel;
        flt->lastHwWrites = hwWrites;
        flt->lastLevel    = curLevel;
        if (curLevel > prevLevel) {
            flt->brightSeq += 1U;
        }
    }
    return flt->brightSeq;
}

static inline void tb376fc_promo_step(
    Tb376fcPromoState *st,
    const Tb376fcPromoInputs *in,
    Tb376fcPromoDecision *out) {
    if (!out) return;
    out->targetHz     = (st && st->currentHz != 0U) ? st->currentHz : 120U;
    out->reason       = TB376FC_PROMO_REASON_NONE;
    out->needSwitch   = 0U;
    out->deferredBusy = 0U;
    if (!st || !in) return;

    if (st->mode == TB376FC_PROMO_MODE_OFF || st->hwReady == 0U || st->faultLatched != 0U) {
        out->targetHz = 120U;
        return;
    }

    if (in->panelPowered == 0U) {
        if (st->panelWasPowered != 0U) {
            tb376fc_promo_on_power_change(st, 0U, in->nowMs);
        }
        return;
    }
    if (st->panelWasPowered == 0U) {
        tb376fc_promo_on_power_change(st, 1U, in->nowMs);
        st->lastTouchSeq    = in->touchSeq;
        st->lastExtBoostSeq = in->externalBoostSeq;
        st->lastFlipCount   = in->flipCount;
        st->lastBlReqCount  = in->blReqCount;
        out->targetHz       = 120U;
        return;
    }

    const uint64_t nowMs = in->nowMs;
    bool touchNow   = false;
    bool stylusNow  = (in->stylusActive != 0U);
    bool extBoost   = false;
    bool blChanged  = false;
    bool flipBurst  = false;

    if (in->touchCount > 0U || in->touchSeq != st->lastTouchSeq) {
        touchNow         = true;
        st->lastTouchSeq = in->touchSeq;
        st->lastTouchMs  = nowMs;
        st->slowFlipStreak = 0U;
    }
    if (stylusNow) {
        st->lastStylusMs   = nowMs;
        st->slowFlipStreak = 0U;
    }
    if (in->externalBoostSeq != st->lastExtBoostSeq) {
        extBoost            = true;
        st->lastExtBoostSeq = in->externalBoostSeq;
        st->lastTouchMs     = nowMs;
        st->slowFlipStreak  = 0U;
    }
    if (in->blReqCount != st->lastBlReqCount) {
        blChanged          = true;
        st->lastBlReqCount = in->blReqCount;
        if (nowMs + st->cfg.wakeHoldMs > st->holdUntilMs) {
            st->holdUntilMs = nowMs + st->cfg.wakeHoldMs;
        }
        st->slowFlipStreak = 0U;
    }
    if (in->flipCount != st->lastFlipCount) {
        const uint32_t dFlips = in->flipCount - st->lastFlipCount;
        const uint64_t dtMs   = (nowMs >= st->lastFlipMs) ? (nowMs - st->lastFlipMs) : 0ULL;
        st->lastFlipCount     = in->flipCount;
        st->lastFlipMs        = nowMs;

        if (nowMs < st->burstWindowStartMs || (nowMs - st->burstWindowStartMs) > st->cfg.burstWindowMs) {
            st->burstWindowStartMs = nowMs;
            st->burstFlipAccum     = dFlips;
        } else {
            st->burstFlipAccum += dFlips;
        }
        if (st->burstFlipAccum >= st->cfg.burstMinFlips) {
            flipBurst = true;
        }

        if (st->currentHz == 120U) {
            if (dFlips == 1U && dtMs >= st->cfg.lowFpsMinDtMs && dtMs <= st->cfg.lowFpsMaxDtMs) {
                if (st->slowFlipStreak < st->cfg.lowFpsConsecFrames) {
                    st->slowFlipStreak += 1U;
                }
            } else if (dFlips > 1U || dtMs < st->cfg.lowFpsMinDtMs) {
                st->slowFlipStreak = 0U;
            }
        }
    }

    /* 1. Determine desired refresh target */
    uint32_t wantHz     = st->currentHz;
    uint32_t wantReason = TB376FC_PROMO_REASON_NONE;

    const bool wakeHoldActive = (nowMs < st->holdUntilMs);
    const bool boostAny = stylusNow || touchNow || extBoost || blChanged || flipBurst || wakeHoldActive;

    if (in->extDisplayActive != 0U) {
        /* Clamp disp0 to 60 Hz while mirroring to a 60 Hz external DP display so
         * QuartzCore IOMFBDisplay::clone_update (0.95 * 16.67 ms = 15.83 ms threshold)
         * never enters the 120 Hz vs 60 Hz 0xea retry / unrendered page-ring loop. */
        wantHz     = 60U;
        wantReason = TB376FC_PROMO_REASON_EXT_MIRROR;
    } else if (st->currentHz != 120U) {
        if (boostAny) {
            wantHz = 120U;
            if (stylusNow)       wantReason = TB376FC_PROMO_REASON_STYLUS;
            else if (touchNow)   wantReason = TB376FC_PROMO_REASON_TOUCH;
            else if (extBoost)   wantReason = TB376FC_PROMO_REASON_EXT_BOOST;
            else if (flipBurst)  wantReason = TB376FC_PROMO_REASON_FLIP_BURST;
            else if (blChanged)  wantReason = TB376FC_PROMO_REASON_BACKLIGHT;
            else                 wantReason = TB376FC_PROMO_REASON_WAKE_HOLD;
        } else if (st->pendingTargetHz == 120U) {
            /* Retain any previously deferred 120 Hz boost until commit succeeds */
            wantHz     = 120U;
            wantReason = (st->pendingReason != TB376FC_PROMO_REASON_NONE)
                             ? st->pendingReason
                             : TB376FC_PROMO_REASON_TOUCH;
        } else if (st->currentHz == 60U && st->mode == TB376FC_PROMO_MODE_30_60_120) {
            const bool touchQuiet  = (nowMs >= st->lastTouchMs)  && ((nowMs - st->lastTouchMs)  >= st->cfg.static30HoldMs);
            const bool stylusQuiet = (st->lastStylusMs == 0ULL)  || ((nowMs >= st->lastStylusMs) && ((nowMs - st->lastStylusMs) >= st->cfg.static30HoldMs));
            const bool flipQuiet   = (nowMs >= st->lastFlipMs)   && ((nowMs - st->lastFlipMs)   >= st->cfg.static30HoldMs);
            const bool dwell60Ok   = (nowMs >= st->low60EnteredMs) && ((nowMs - st->low60EnteredMs) >= st->cfg.minHighDwellMs);
            if (touchQuiet && stylusQuiet && flipQuiet && dwell60Ok) {
                wantHz     = 30U;
                wantReason = TB376FC_PROMO_REASON_STATIC_30;
            }
        }
    } else {
        /* Currently at 120 Hz: check full hysteresis conditions before ramping down to 60 Hz */
        const bool touchQuiet  = !touchNow  && (nowMs >= st->lastTouchMs)  && ((nowMs - st->lastTouchMs)  >= st->cfg.touchHoldMs);
        const bool stylusQuiet = !stylusNow && ((st->lastStylusMs == 0ULL) || ((nowMs >= st->lastStylusMs) && ((nowMs - st->lastStylusMs) >= st->cfg.stylusHoldMs)));
        const bool dwellHighOk = !wakeHoldActive && (nowMs >= st->highEnteredMs) && ((nowMs - st->highEnteredMs) >= st->cfg.minHighDwellMs);
        const bool flipIdle    = (nowMs >= st->lastFlipMs) && ((nowMs - st->lastFlipMs) >= st->cfg.flipIdleMs);
        const bool lowFpsVideo = (st->slowFlipStreak >= st->cfg.lowFpsConsecFrames);
        if (touchQuiet && stylusQuiet && dwellHighOk && (flipIdle || lowFpsVideo)) {
            wantHz     = 60U;
            wantReason = flipIdle ? TB376FC_PROMO_REASON_IDLE_DROP : TB376FC_PROMO_REASON_LOW_FPS_VID;
        }
    }

    if (wantHz == st->currentHz) {
        st->pendingTargetHz = 0U;
        st->pendingReason   = TB376FC_PROMO_REASON_NONE;
        out->targetHz       = st->currentHz;
        return;
    }

    /* 2. Serialize against in-flight SSPP flips or pending DSI DB clear */
    if (in->swapInFlight != 0U || st->dbClearPending != 0U) {
        st->pendingTargetHz = wantHz;
        st->pendingReason   = wantReason;
        out->targetHz       = wantHz;
        out->reason         = wantReason;
        out->needSwitch     = 0U;
        out->deferredBusy   = 1U;
        return;
    }

    out->targetHz     = wantHz;
    out->reason       = wantReason;
    out->needSwitch   = 1U;
    out->deferredBusy = 0U;
}

static inline void tb376fc_promo_on_switch_deferred(
    Tb376fcPromoState *st,
    uint32_t targetHz,
    uint32_t reason) {
    if (!st) return;
    st->pendingTargetHz = targetHz;
    st->pendingReason   = reason;
}

static inline void tb376fc_promo_on_switch_committed(
    Tb376fcPromoState *st,
    uint32_t newHz,
    uint32_t reason,
    uint32_t frameAnchor,
    uint32_t preUf0,
    uint32_t preUf1,
    uint64_t nowMs) {
    if (!st) return;
    st->currentHz         = newHz;
    st->pendingTargetHz   = 0U;
    st->pendingReason     = TB376FC_PROMO_REASON_NONE;
    st->dbClearPending    = 1U;
    st->switchFrameAnchor = frameAnchor;
    st->preSwitchUf0      = preUf0;
    st->preSwitchUf1      = preUf1;
    st->slowFlipStreak    = 0U;
    if (newHz == 120U) {
        st->fsmState      = TB376FC_PROMO_STATE_HIGH_120;
        st->highEnteredMs = nowMs;
        st->switchesTo120 += 1U;
        if (reason == TB376FC_PROMO_REASON_STYLUS) {
            st->stylusBoosts += 1U;
        }
    } else if (newHz == 60U) {
        st->fsmState       = TB376FC_PROMO_STATE_LOW_60;
        st->low60EnteredMs = nowMs;
        st->switchesTo60  += 1U;
    } else if (newHz == 30U) {
        st->fsmState      = TB376FC_PROMO_STATE_LOW_30;
        st->switchesTo30 += 1U;
    }
}

/*
 * Check post-switch underrun delta & dual-DSI line skew watchdog.
 * Returns true if a fault occurred and the governor has latched fixed 120 Hz!
 */
static inline bool tb376fc_promo_watchdog_check(
    Tb376fcPromoState *st,
    uint32_t postUf0,
    uint32_t postUf1,
    uint32_t skewLines) {
    if (!st) return false;
    const bool ufDelta  = (postUf0 > st->preSwitchUf0) || (postUf1 > st->preSwitchUf1);
    const bool badSkew  = (skewLines > st->cfg.maxSkewLines);
    if (ufDelta || badSkew) {
        st->faults         += 1U;
        st->faultLatched    = 1U;
        st->fsmState        = TB376FC_PROMO_STATE_FAULTED;
        st->pendingTargetHz = 0U;
        st->pendingReason   = TB376FC_PROMO_REASON_WATCHDOG;
        return true;
    }
    return false;
}

/*
 * Synchronized VSync PLL re-anchor across Pure-VFP transitions (30 / 60 / 120 Hz).
 * Fixes the +/-5% PLL lock window mismatch when hardware vtotal changes dynamically.
 */
static inline bool tb376fc_promo_reanchor_pll(
    uint32_t oldVtotal,
    uint64_t oldPeriodTicks,
    uint32_t oldLatchLine,
    uint32_t newHz,
    uint64_t ticksPerSec,
    uint64_t nowTicks,
    uint32_t curLine,
    Tb376fcPromoPllAnchor *out) {
    if (!out || ticksPerSec == 0ULL) return false;
    Tb376fcPromoVfpTiming tm;
    if (!tb376fc_promo_get_vfp_timing(newHz, &tm)) return false;

    const uint64_t nominalInterval = ticksPerSec / (uint64_t)newHz;
    if (nominalInterval == 0ULL) return false;

    uint64_t scaledPeriod = nominalInterval;
    if (oldVtotal > 0U && oldPeriodTicks > 0ULL) {
        const uint64_t cand = (oldPeriodTicks * (uint64_t)tm.vtotal + ((uint64_t)oldVtotal >> 1)) / (uint64_t)oldVtotal;
        const uint64_t lo = (nominalInterval * 95ULL) / 100ULL;
        const uint64_t hi = (nominalInterval * 105ULL) / 100ULL;
        if (cand >= lo && cand <= hi) {
            scaledPeriod = cand;
        }
    }

    /* Preserve physical distance from VSync rollover 0 across Pure-VFP vtotal changes */
    uint32_t mappedLatch = 0U;
    if (oldVtotal > 0U && oldLatchLine > (oldVtotal >> 1) && (oldVtotal - oldLatchLine) < tm.vtotal) {
        mappedLatch = tm.vtotal - (oldVtotal - oldLatchLine);
    } else if (oldLatchLine < tm.vtotal) {
        mappedLatch = oldLatchLine;
    } else {
        mappedLatch = oldLatchLine % tm.vtotal;
    }

    /*
     * Phase-snap next VSync deadline to the exact double-buffered hardware rollover:
     * current Frame N finishes scanning oldVtotal lines at oldPeriodTicks, then latches
     * newVtotal (tm.vtotal) at rollover line 0.
     */
    uint64_t nextDeadline = nowTicks + scaledPeriod;
    if (oldVtotal > 0U && oldPeriodTicks > 0ULL && curLine > 0U && curLine < oldVtotal) {
        const uint64_t remTicksOld =
            ((uint64_t)(oldVtotal - curLine) * oldPeriodTicks) / (uint64_t)oldVtotal;
        int64_t latchOffsetTicks = 0;
        if (mappedLatch <= (tm.vtotal >> 1)) {
            latchOffsetTicks = (int64_t)(((uint64_t)mappedLatch * scaledPeriod) / (uint64_t)tm.vtotal);
        } else {
            latchOffsetTicks = -(int64_t)(((uint64_t)(tm.vtotal - mappedLatch) * scaledPeriod) / (uint64_t)tm.vtotal);
        }
        int64_t deltaTicks = (int64_t)remTicksOld + latchOffsetTicks;
        const int64_t minLead = (int64_t)(scaledPeriod / 4ULL);
        while (deltaTicks < minLead) {
            deltaTicks += (int64_t)scaledPeriod;
        }
        nextDeadline = nowTicks + (uint64_t)deltaTicks;
    }

    out->hwVtotal         = tm.vtotal;
    out->vsyncHz          = newHz;
    out->hwLatchLine      = mappedLatch;
    out->hwHaveLastSample = 0U;
    out->reserved[0]      = 0U;
    out->reserved[1]      = 0U;
    out->reserved[2]      = 0U;
    out->vsyncInterval    = nominalInterval;
    out->hwPeriodTicks    = scaledPeriod;
    out->vsyncNext        = nextDeadline;
    return true;
}

/*
 * Fast non-blocking Pure-VFP hardware commit (Phase A):
 *   - Writes ONLY the 4 VFP-varying timing registers on DSI0/1 + INTF1/2 + CTL0_FLUSH
 *   - Never touches H-timing (ACTIVE_H / HSYNC_CTL / DISPLAY_HCTL) or DSPP PCC/GC flush!
 *   - Bounds line-window wait to <= maxWaitIters * 50 us (zero IOSleep on workloop!).
 * Returns true if committed atomically; false if line remained inside VBlank rollover window
 * (caller simply retries on next vsyncTick with zero visual glitch).
 */
static inline bool tb376fc_promo_hw_commit_vfp(
    const Tb376fcPromoHwOps *ops,
    uint32_t curVtotal,
    uint32_t targetHz,
    const uint32_t intfCfg[2],
    uint32_t maxWaitIters,
    uint32_t *outFrameAnchor) {
    if (!ops || !ops->rdIntf || !ops->wrDsi || !ops->wrIntf || !ops->wrCtl0 ||
        !ops->dsbSt || !ops->dsbSy || !ops->irqDisable || !ops->irqRestore || !intfCfg) {
        return false;
    }
    Tb376fcPromoVfpTiming tm;
    if (!tb376fc_promo_get_vfp_timing(targetHz, &tm)) return false;

    for (uint32_t attempt = 0U; attempt <= maxWaitIters; ++attempt) {
        const uint32_t preLine = ops->rdIntf(ops->ctx, 0U, TB376FC_PROMO_INTF_REG_LCNT) & 0xffffU;
        if (!tb376fc_promo_line_in_safe_window(preLine, curVtotal)) {
            if (attempt < maxWaitIters && ops->delayUs) {
                ops->delayUs(ops->ctx, 50U);
            }
            continue;
        }
        const uint32_t irqTok = ops->irqDisable(ops->ctx);
        const uint32_t line = ops->rdIntf(ops->ctx, 0U, TB376FC_PROMO_INTF_REG_LCNT) & 0xffffU;
        if (!tb376fc_promo_line_in_safe_window(line, curVtotal)) {
            ops->irqRestore(ops->ctx, irqTok);
            if (attempt < maxWaitIters && ops->delayUs) {
                ops->delayUs(ops->ctx, 50U);
            }
            continue;
        }
        const uint32_t fc = ops->rdIntf(ops->ctx, 0U, TB376FC_PROMO_INTF_REG_FCNT);

        /* 1. DSI0 + DSI1 double-buffered VTotal update */
        ops->wrDsi(ops->ctx, 0U, TB376FC_PROMO_DSI_REG_TDB_MODE, 1U);
        ops->wrDsi(ops->ctx, 1U, TB376FC_PROMO_DSI_REG_TDB_MODE, 1U);
        ops->wrDsi(ops->ctx, 0U, TB376FC_PROMO_DSI_REG_TOTAL, tm.dsiTotal);
        ops->wrDsi(ops->ctx, 1U, TB376FC_PROMO_DSI_REG_TOTAL, tm.dsiTotal);
        ops->dsbSt(ops->ctx);
        ops->wrDsi(ops->ctx, 0U, TB376FC_PROMO_DSI_REG_TFLUSH, 1U);
        ops->wrDsi(ops->ctx, 1U, TB376FC_PROMO_DSI_REG_TFLUSH, 1U);

        /* 2. INTF1 + INTF2 VFP period / PROG_FETCH_START / PROG_DR_START */
        ops->wrIntf(ops->ctx, 0U, TB376FC_PROMO_INTF_REG_VP, tm.intfVp);
        ops->wrIntf(ops->ctx, 1U, TB376FC_PROMO_INTF_REG_VP, tm.intfVp);
        if ((intfCfg[0] & TB376FC_PROMO_INTF_CFG_PFS_BIT) != 0U) {
            ops->wrIntf(ops->ctx, 0U, TB376FC_PROMO_INTF_REG_PFS, tm.intfPfs);
        }
        if ((intfCfg[1] & TB376FC_PROMO_INTF_CFG_PFS_BIT) != 0U) {
            ops->wrIntf(ops->ctx, 1U, TB376FC_PROMO_INTF_REG_PFS, tm.intfPfs);
        }
        ops->wrIntf(ops->ctx, 0U, TB376FC_PROMO_INTF_REG_DR, tm.intfDr);
        ops->wrIntf(ops->ctx, 1U, TB376FC_PROMO_INTF_REG_DR, tm.intfDr);
        ops->wrIntf(ops->ctx, 0U, TB376FC_PROMO_INTF_REG_CFG, intfCfg[0]);
        ops->wrIntf(ops->ctx, 1U, TB376FC_PROMO_INTF_REG_CFG, intfCfg[1]);
        ops->dsbSt(ops->ctx);

        /* 3. CTL0 atomic INTF1+INTF2 + VIG0+VIG1 flush (leaves CTL_DSPP0/1_FL untouched!) */
        ops->wrCtl0(ops->ctx, TB376FC_PROMO_CTL0_REG_INTF_FL, TB376FC_PROMO_CTL0_INTF12_MASK);
        ops->wrCtl0(ops->ctx, TB376FC_PROMO_CTL0_REG_FLUSH, TB376FC_PROMO_CTL0_FLUSH_MASK);
        ops->dsbSy(ops->ctx);
        ops->irqRestore(ops->ctx, irqTok);

        if (outFrameAnchor) *outFrameAnchor = fc;
        return true;
    }
    return false;
}

/*
 * Non-blocking Phase B cleanup: once CTL0_FLUSH clears and >= 3 frames elapsed,
 * clears DSI_TIMING_DB_MODE back to 0 and samples instantaneous dual-DSI skew.
 */
static inline bool tb376fc_promo_hw_try_finish_db_clear(
    const Tb376fcPromoHwOps *ops,
    Tb376fcPromoState *st,
    uint32_t curVtotal,
    uint32_t *outSkewLines) {
    if (outSkewLines) *outSkewLines = 0U;
    if (!ops || !st || st->dbClearPending == 0U || !ops->rdCtl0 || !ops->rdIntf || !ops->wrDsi ||
        !ops->dsbSy || !ops->irqDisable || !ops->irqRestore) {
        return false;
    }
    const uint32_t fl = ops->rdCtl0(ops->ctx, TB376FC_PROMO_CTL0_REG_FLUSH);
    const uint32_t fc = ops->rdIntf(ops->ctx, 0U, TB376FC_PROMO_INTF_REG_FCNT);
    if ((fl & TB376FC_PROMO_CTL0_FLUSH_MASK) != 0U) return false;
    if ((uint32_t)(fc - st->switchFrameAnchor) < TB376FC_PROMO_DB_CLEAR_FRAMES) return false;

    const uint32_t irqTok = ops->irqDisable(ops->ctx);
    ops->wrDsi(ops->ctx, 0U, TB376FC_PROMO_DSI_REG_TDB_MODE, 0U);
    ops->wrDsi(ops->ctx, 1U, TB376FC_PROMO_DSI_REG_TDB_MODE, 0U);
    ops->dsbSy(ops->ctx);
    const uint32_t l1 = ops->rdIntf(ops->ctx, 0U, TB376FC_PROMO_INTF_REG_LCNT) & 0xffffU;
    const uint32_t l2 = ops->rdIntf(ops->ctx, 1U, TB376FC_PROMO_INTF_REG_LCNT) & 0xffffU;
    ops->irqRestore(ops->ctx, irqTok);

    st->dbClearPending = 0U;
    if (outSkewLines) {
        *outSkewLines = tb376fc_promo_circular_skew(l1, l2, curVtotal);
    }
    return true;
}

/*
 * Adaptive workloop timer cadence (ms) for standalone ProMotion timer
 * (iPadOS 27 RenderServer paces via IOMFBDisplayRefresh + swaps without
 * registering legacy selector-72 vsync clients, so vsyncTick stays idle).
 * Returns 0 ms when timer MUST be stopped (disabled, asleep, or fault-latched).
 */
static inline uint32_t tb376fc_promo_next_poll_ms(
    const Tb376fcPromoState *st,
    bool commitDeferredWindow) {
    if (!st || st->mode == TB376FC_PROMO_MODE_OFF || st->hwReady == 0U) {
        return 0U;
    }
    if (st->faultLatched != 0U && st->dbClearPending == 0U) {
        return 0U;
    }
    if (st->panelWasPowered == 0U) {
        return 0U;
    }
    if (commitDeferredWindow) {
        return 3U;  /* > 2.52 ms VBlank rollover zone -> guaranteed safe active window hit */
    }
    if (st->dbClearPending != 0U) {
        return 25U; /* Phase B DB clear + watchdog after >= 3 frames */
    }
    if (st->currentHz != 120U) {
        return 16U; /* Low-Hz awake: <= 1 frame (< 16 ms) touch/stylus/burst ramp-up */
    }
    return 50U;     /* High-120 Hz awake: lightweight 20 Hz idle check */
}

/*
 * Decide whether latchTick() (right after CTL0_FLUSH clears and before kickSwapQueue()
 * chains the next swap under dpu-early=1) should run stepProMotionLocked(..., postLatchIdle=true).
 * Prevents continuous 60 Hz swap streams from starving 60/30 -> 120 Hz ramp-up while keeping
 * steady 120 Hz internal-only frames at zero overhead.
 */
static inline bool tb376fc_promo_should_step_post_latch(
    const Tb376fcPromoState *st,
    uint8_t extDisplayActive,
    uint32_t touchCount,
    uint32_t touchSeq,
    uint32_t stylusActive,
    uint32_t externalBoostSeq,
    uint32_t flipCount) {
    if (!st || st->mode == TB376FC_PROMO_MODE_OFF ||
        st->hwReady == 0U || st->faultLatched != 0U ||
        st->panelWasPowered == 0U) {
        return false;
    }
    if (extDisplayActive != 0U) {
        return st->currentHz != 60U;
    }
    if (st->currentHz == 120U) {
        return false;
    }
    return (st->pendingTargetHz == 120U) ||
           (touchCount > 0U) ||
           (touchSeq != st->lastTouchSeq) ||
           (stylusActive != 0U) ||
           (externalBoostSeq != st->lastExtBoostSeq) ||
           (flipCount != st->lastFlipCount);
}

/*
 * Decide whether the lock-free touch/stylus boost IOInterruptEventSource should be armed
 * so first finger-down from idle 60/30 Hz wakes the display workloop in < 1 ms instead of
 * waiting for the 16 ms polling timer.
 */
static inline bool tb376fc_promo_should_arm_boost_wake(
    const Tb376fcPromoState *st,
    uint8_t extDisplayActive) {
    if (!st || st->mode == TB376FC_PROMO_MODE_OFF ||
        st->hwReady == 0U || st->faultLatched != 0U ||
        st->panelWasPowered == 0U) {
        return false;
    }
    if (extDisplayActive != 0U) {
        return false;
    }
    return st->currentHz != 120U;
}

/*
 * Count genuinely active (tip-down) fingers from Novatek seqlock snapshot.
 * Novatek finger-up & palm-cancel frames emit contactCount=1 with tipDown=0
 * (native_touch_ids[i] == 0), so native_touch_count stays non-zero after lift!
 */
static inline uint32_t tb376fc_promo_count_active_fingers(
    uint32_t reportedCount,
    const int *touchIds,
    uint32_t maxSlots) {
    if (!touchIds || reportedCount == 0U || maxSlots == 0U) {
        return 0U;
    }
    const uint32_t lim = (reportedCount < maxSlots) ? reportedCount : maxSlots;
    uint32_t active = 0U;
    for (uint32_t i = 0U; i < lim; ++i) {
        if (touchIds[i] != 0) {
            active += 1U;
        }
    }
    return active;
}

/*
 * Rotation Parity (disp0 == dispext0):
 * 24A446 IOMobileFramebuffer swap_submit@0xfffffe000a28e970 stores per-layer
 * transform[0..7] at req + 616 + 4*layer (lower 3 bits = transform enum).
 * DPU VIG0/VIG1 direct scanout cannot apply hardware rotation/flip transforms;
 * disp0 must reject any non-zero transform[layer] so WindowServer/QuartzCore
 * falls back to GPU composition, matching dispext0 (Tb376fcDpAltMode.cpp:8017).
 */
#define TB376FC_SWAP_REQ_TRANSFORM_OFF   UINT32_C(616)
#define TB376FC_SWAP_REQ_TRANSFORM_MASK  UINT32_C(0x7)

static inline uint32_t tb376fc_swap_req_layer_transform_off(uint32_t layer) {
    return TB376FC_SWAP_REQ_TRANSFORM_OFF + (UINT32_C(4) * layer);
}

static inline uint32_t tb376fc_swap_req_decode_transform(uint32_t rawWord) {
    return rawWord & TB376FC_SWAP_REQ_TRANSFORM_MASK;
}

static inline uint32_t tb376fc_swap_req_transform_allowed(uint32_t rawWord) {
    return (tb376fc_swap_req_decode_transform(rawWord) == 0U) ? 1U : 0U;
}

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_PROMOTION_H */
