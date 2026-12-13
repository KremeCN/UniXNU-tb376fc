/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / Novatek NT36536 TDDI)
 * Tier-3B — NT36536 TDDI LPWG ({0x50,0x13}) / Deep Sleep ({0x50,0x11})
 * + GPIO 176 TLMM Edge-Latch Wake State Machine & Hardware Safety Firewall.
 *
 * Binary-verified ground truth:
 *   - Stock nvt_touch.ko:
 *       * nvt_panel_notifier_callback (0x5b08..0x6160):
 *           - PRE-BLANK (early_trigger=1): Touch suspends BEFORE DSI DCS 0x28/0x10!
 *           - LPWG Tap-to-Wake: EVENT_BUF_ADDR (0x130900) + 0x50 <- 0x13 ({0x50,0x13}, wire {0xD0,0x13}) + 50 ms
 *           - Deep Sleep:       EVENT_BUF_ADDR (0x130900) + 0x50 <- 0x11 ({0x50,0x11}, wire {0xD0,0x11}) + 50 ms
 *           - POST-UNBLANK (early_trigger=0): Touch resumes AFTER DSI DCS 0x11/0x29 -> poll 0x130960 in [0xA1..0xAF]
 *       * nvt_ts_wakeup_gesture_report (0x16d8..0x1a78) & nvt_ts_work_func (0x5484..0x5558):
 *           - Two's-complement checksum over buf[1..65], gesture_id = buf[1] >> 3
 *           - Extended gesture: gesture_id == 0x1E && buf[2] == 1 -> gesture_id = buf[3]
 *           - Valid wake gesture IDs: 0x0C..0x19 (0x0F=Double Click, 0x19=Pen Tap, 0x0C..0x18=gestures)
 *       * nvt_change_mode (0x7f90): normal exit {0x50,0x00} + 20 ms -> {0x51,0xBB} + 20 ms
 *   - Stock pinctrl-msm.ko + pinctrl-tuna.ko (tuna_groups[176]):
 *       * GPIO 176 safe TLMM tile = 0x0f100000 + 176 * 0x1000 = 0x0f1b0000
 *       * +0x00 CFG, +0x04 IN_OUT, +0x08 INTR_CFG, +0x0C INTR_STATUS
 *       * INTR_CFG bits: bit0=INTR_ENABLE (kept 0 so no GIC storm), bit1=INTR_POL_CTL,
 *         bits[3:2]=INTR_DECT_CTL (3=dual-edge), bit4=INTR_RAW_STATUS_EN (latches INTR_STATUS!)
 *       * INTR_STATUS bit0: intr_ack_high == 0 -> WRITE-ZERO-TO-CLEAR (W0C: write 0x0)!
 *
 * ABSOLUTE TDDI SAFETY INVARIANT:
 *   NEVER cut VDDI (GPIO 58) / VEEN (GPIO 10) / VDDP (GPIO 11) or toggle RESET (GPIO 14 / 189),
 *   and NEVER access forbidden TLMM gap [0x0f000000, 0x0f100000)!
 *
 * Freestanding C11 -pedantic & C++17 compatible, 0 FP/SIMD, 0 dynamic alloc, 0 WC-unsafe builtins.
 */
#ifndef TB376FC_TDDI_LPWG_H
#define TB376FC_TDDI_LPWG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Boot-arg modes (tb376fc-touch-lpwg) */
enum {
    TB376FC_TDDI_LPWG_MODE_OFF              = 0U, /* LPWG disabled fallback */
    TB376FC_TDDI_LPWG_MODE_LPWG             = 1U, /* {0x50,0x13} LPWG if tap-wake & cover open, else {0x50,0x11} */
    TB376FC_TDDI_LPWG_MODE_FORCE_DEEP_SLEEP = 2U  /* Always {0x50,0x11} Deep Sleep */
};

/* TDDI power state machine */
enum {
    TB376FC_TDDI_STATE_ACTIVE         = 0U,
    TB376FC_TDDI_STATE_SLEEP_ENTERING = 1U,
    TB376FC_TDDI_STATE_LPWG           = 2U,
    TB376FC_TDDI_STATE_DEEP_SLEEP     = 3U,
    TB376FC_TDDI_STATE_WAKING         = 4U
};

/* TDDI rail/reset operations validated by safety firewall */
enum {
    TB376FC_TDDI_OP_ENTER_LPWG            = 1U,
    TB376FC_TDDI_OP_ENTER_DEEP_SLEEP      = 2U,
    TB376FC_TDDI_OP_EXIT_SLEEP            = 3U,
    TB376FC_TDDI_OP_CUT_VDDI_GPIO58       = 10U, /* FORBIDDEN */
    TB376FC_TDDI_OP_CUT_VEEN_GPIO10       = 11U, /* FORBIDDEN */
    TB376FC_TDDI_OP_CUT_VDDP_GPIO11       = 12U, /* FORBIDDEN */
    TB376FC_TDDI_OP_TOGGLE_RESET_GPIO14   = 13U, /* FORBIDDEN */
    TB376FC_TDDI_OP_TOGGLE_TP_RST_GPIO189 = 14U  /* FORBIDDEN */
};

/* Resume method diagnostics */
enum {
    TB376FC_TDDI_RESUME_NONE          = 0U,
    TB376FC_TDDI_RESUME_DCS_RESET_OK  = 1U,
    TB376FC_TDDI_RESUME_MODE_EXIT_00  = 2U,
    TB376FC_TDDI_RESUME_SW_RESET_55   = 3U,
    TB376FC_TDDI_RESUME_FW_RELOAD     = 4U,
    TB376FC_TDDI_RESUME_BEST_EFFORT   = 5U
};

/* Return codes */
enum {
    TB376FC_TDDI_OK                 = 0,
    TB376FC_TDDI_ERR_PARAM          = -1,
    TB376FC_TDDI_ERR_FORBIDDEN_PA   = -2,
    TB376FC_TDDI_ERR_FORBIDDEN_RAIL = -3,
    TB376FC_TDDI_ERR_SPI_IO         = -4,
    TB376FC_TDDI_ERR_TLMM_IO        = -5,
    TB376FC_TDDI_ERR_RESUME_TIMEOUT = -6,
    TB376FC_TDDI_ERR_DISABLED       = -7
};

/* Novatek NT36536 SPI register & host command constants */
#define TB376FC_TDDI_EVENT_BUF_ADDR         UINT32_C(0x130900)
#define TB376FC_TDDI_HOST_CMD_OFF           UINT32_C(0x50)
#define TB376FC_TDDI_SUB_CMD_OFF            UINT32_C(0x51)
#define TB376FC_TDDI_RESET_COMPLETE_OFF     UINT32_C(0x60)
#define TB376FC_TDDI_HOST_CMD_ADDR          (TB376FC_TDDI_EVENT_BUF_ADDR + TB376FC_TDDI_HOST_CMD_OFF)
#define TB376FC_TDDI_SUB_CMD_ADDR           (TB376FC_TDDI_EVENT_BUF_ADDR + TB376FC_TDDI_SUB_CMD_OFF)
#define TB376FC_TDDI_RESET_COMPLETE_ADDR    (TB376FC_TDDI_EVENT_BUF_ADDR + TB376FC_TDDI_RESET_COMPLETE_OFF)
#define TB376FC_TDDI_SWRST_SIF_ADDR         UINT32_C(0x1FB43E)

#define TB376FC_TDDI_SPI_PAGE_CMD           UINT8_C(0xFF)
#define TB376FC_TDDI_SPI_WRITE_BIT          UINT8_C(0x80)
#define TB376FC_TDDI_CMD_NORMAL_MODE        UINT8_C(0x00)
#define TB376FC_TDDI_CMD_DEEP_SLEEP         UINT8_C(0x11)
#define TB376FC_TDDI_CMD_LPWG_WAKEUP        UINT8_C(0x13)
#define TB376FC_TDDI_CMD_PEN_WAKEUP         UINT8_C(0x7D)
#define TB376FC_TDDI_SUB_MODE_EXIT          UINT8_C(0xBB)
#define TB376FC_TDDI_SWRST_SW_VAL           UINT8_C(0x55)
#define TB376FC_TDDI_PEN_WAKE_ACK_POLL_MAX  UINT32_C(40)

#define TB376FC_TDDI_RESET_STATE_INIT       UINT8_C(0xA0)
#define TB376FC_TDDI_RESET_STATE_REK        UINT8_C(0xA1)
#define TB376FC_TDDI_RESET_STATE_MAX        UINT8_C(0xAF)

#define TB376FC_TDDI_EVENT_BUF_BYTES        UINT32_C(109)
#define TB376FC_TDDI_GESTURE_EXT_ID         UINT8_C(0x1E)
#define TB376FC_TDDI_GESTURE_ID_MIN         UINT8_C(0x0C)
#define TB376FC_TDDI_GESTURE_DOUBLE_CLICK   UINT8_C(0x0F)
#define TB376FC_TDDI_GESTURE_PEN_TAP        UINT8_C(0x19)
#define TB376FC_TDDI_GESTURE_ID_MAX         UINT8_C(0x19)

/* Verified timing constants (ms) */
#define TB376FC_TDDI_POST_CMD_SETTLE_MS     UINT32_C(50)
#define TB376FC_TDDI_MODE_EXIT_DELAY_MS     UINT32_C(20)
#define TB376FC_TDDI_SWRST_DELAY_MS         UINT32_C(15)
#define TB376FC_TDDI_RESUME_POLL_MS         UINT32_C(10)
#define TB376FC_TDDI_RESUME_POLL_MAX        UINT32_C(25)
#define TB376FC_TDDI_REK_POLL_MS            UINT32_C(5)
#define TB376FC_TDDI_REK_POLL_MAX           UINT32_C(40)  /* 40 x 5 ms = 200 ms budget for 0xA0 -> [0xA1..0xAF] */
#define TB376FC_TDDI_POST_RESET_REK_POLL_MAX TB376FC_TDDI_REK_POLL_MAX
#define TB376FC_TDDI_LPWG_POLL_MS           UINT32_C(250)  /* 4 Hz (-68% vs 80 ms): GPIO176 INTR_ENABLE=0 W0C latch poll */
#define TB376FC_TDDI_DEEP_SLEEP_POLL_MS     UINT32_C(5000) /* 0.2 Hz (-96% vs 200 ms): instant wake via IOLockWakeup */
#define TB376FC_TDDI_POST_SLEEP_GUARD_MS    UINT64_C(700)
#define TB376FC_TDDI_WAKE_COOLDOWN_MS       UINT64_C(1200)
#define TB376FC_TDDI_COVER_OPEN_HOLDOFF_MS  UINT64_C(600)

/* TOUCH-POLISH-01: Active screen-ON polling & GPIO 176 edge-latch gating constants */
#define TB376FC_TOUCH_ACTIVE_POLL_DEFAULT_MS UINT32_C(4)     /* 250 Hz (-50% vs 2 ms / 500 Hz; >240 Hz stylus) */
#define TB376FC_TOUCH_COOLDOWN_POLL_MS       UINT32_C(8)     /* 125 Hz post-lift cooldown when IRQ-latch proven */
#define TB376FC_TOUCH_IDLE_POLL_MS           UINT32_C(16)    /* 62.5 Hz screen-ON idle wakeup (<=16 ms + Hall poll) */
#define TB376FC_TOUCH_ACTIVE_FALLBACK_US     UINT64_C(8000)  /* 125 Hz active fallback when IRQ-latch proven */
#define TB376FC_TOUCH_COOLDOWN_FALLBACK_US   UINT64_C(32000) /* 31 Hz cooldown fallback when IRQ-latch proven */
#define TB376FC_TOUCH_IDLE_FALLBACK_US       UINT64_C(64000) /* 15.6 Hz idle fallback (-75% idle SPI DMA!) */
#define TB376FC_TOUCH_LEGACY_ACTIVE_US       UINT64_C(4000)
#define TB376FC_TOUCH_LEGACY_IDLE_US         UINT64_C(16000)

/* SM8735P TLMM physical address & GPIO constants */
#define TB376FC_TDDI_TLMM_FORBIDDEN_BEGIN   UINT64_C(0x0f000000)
#define TB376FC_TDDI_TLMM_FORBIDDEN_END     UINT64_C(0x0f100000)
#define TB376FC_TDDI_TLMM_SAFE_BASE         UINT64_C(0x0f100000)
#define TB376FC_TDDI_TLMM_SAFE_END          UINT64_C(0x0f200000)
#define TB376FC_TDDI_TLMM_STRIDE            UINT64_C(0x00001000)
#define TB376FC_TDDI_TLMM_GPIO_COUNT        UINT32_C(256)

#define TB376FC_TDDI_TLMM_REG_CFG           UINT32_C(0x0000)
#define TB376FC_TDDI_TLMM_REG_IN_OUT        UINT32_C(0x0004)
#define TB376FC_TDDI_TLMM_REG_INTR_CFG      UINT32_C(0x0008)
#define TB376FC_TDDI_TLMM_REG_INTR_STATUS   UINT32_C(0x000c)

#define TB376FC_TDDI_GPIO_IRQ               UINT32_C(176)
#define TB376FC_TDDI_GPIO_FORBIDDEN_VEEN    UINT32_C(10)
#define TB376FC_TDDI_GPIO_FORBIDDEN_VDDP    UINT32_C(11)
#define TB376FC_TDDI_GPIO_FORBIDDEN_RESET   UINT32_C(14)
#define TB376FC_TDDI_GPIO_FORBIDDEN_VDDI    UINT32_C(58)
#define TB376FC_TDDI_GPIO_FORBIDDEN_TP_RST  UINT32_C(189)

#define TB376FC_TDDI_GPIO176_TILE_PA        (TB376FC_TDDI_TLMM_SAFE_BASE + ((uint64_t)TB376FC_TDDI_GPIO_IRQ * TB376FC_TDDI_TLMM_STRIDE))
#define TB376FC_TDDI_GPIO176_CFG_PA         (TB376FC_TDDI_GPIO176_TILE_PA + TB376FC_TDDI_TLMM_REG_CFG)
#define TB376FC_TDDI_GPIO176_IN_OUT_PA      (TB376FC_TDDI_GPIO176_TILE_PA + TB376FC_TDDI_TLMM_REG_IN_OUT)
#define TB376FC_TDDI_GPIO176_INTR_CFG_PA    (TB376FC_TDDI_GPIO176_TILE_PA + TB376FC_TDDI_TLMM_REG_INTR_CFG)
#define TB376FC_TDDI_GPIO176_INTR_ST_PA     (TB376FC_TDDI_GPIO176_TILE_PA + TB376FC_TDDI_TLMM_REG_INTR_STATUS)

/* Verified pinctrl-tuna.ko / pinctrl-msm.ko INTR_CFG & INTR_STATUS bitfields */
#define TB376FC_TDDI_TLMM_IN_BIT                UINT32_C(0x00000001)
#define TB376FC_TDDI_TLMM_INTR_ENABLE_BIT       UINT32_C(0x00000001) /* bit 0: keep 0 (no GIC IRQ) */
#define TB376FC_TDDI_TLMM_INTR_POL_BIT          UINT32_C(0x00000002) /* bit 1: polarity */
#define TB376FC_TDDI_TLMM_INTR_DECT_LEVEL       UINT32_C(0x00000000) /* bits[3:2]=00 level */
#define TB376FC_TDDI_TLMM_INTR_DECT_POS_EDGE    UINT32_C(0x00000004) /* bits[3:2]=01 rising edge */
#define TB376FC_TDDI_TLMM_INTR_DECT_NEG_EDGE    UINT32_C(0x00000008) /* bits[3:2]=10 falling edge */
#define TB376FC_TDDI_TLMM_INTR_DECT_DUAL_EDGE   UINT32_C(0x0000000C) /* bits[3:2]=11 dual edge */
#define TB376FC_TDDI_TLMM_INTR_RAW_STATUS_BIT   UINT32_C(0x00000010) /* bit 4: latch into INTR_STATUS */
#define TB376FC_TDDI_TLMM_INTR_LOW5_MASK        UINT32_C(0x0000001F)
#define TB376FC_TDDI_TLMM_INTR_TARGET_MASK      UINT32_C(0x00000700) /* bits[10:8]: INTR_TARGET (tuna_groups[176]+0x40) */
#define TB376FC_TDDI_TLMM_INTR_TARGET_APPS      UINT32_C(0x00000300) /* kpss_val=3 (APPS) instead of reset 7 (NONE)! */
#define TB376FC_TDDI_TLMM_INTR_STATUS_BIT       UINT32_C(0x00000001)
#define TB376FC_TDDI_TLMM_INTR_STATUS_W0C_VAL   UINT32_C(0x00000000) /* intr_ack_high==0 -> W0C! */

typedef struct Tb376fcTddiHwOps {
    void *ctx;
    int (*spiWrite)(void *ctx, uint32_t addr, const uint8_t *data, size_t len);
    int (*spiRead8)(void *ctx, uint32_t addr, uint8_t *outVal);
    int (*spiReadEvent)(void *ctx, uint8_t *buf, size_t len);
    int (*tlmmRead32)(void *ctx, uint64_t physAddr, uint32_t *outVal);
    int (*tlmmWrite32)(void *ctx, uint64_t physAddr, uint32_t val);
    void (*sleepMs)(void *ctx, uint32_t ms);
    void (*cancelContacts)(void *ctx);
    int (*injectPowerWake)(void *ctx);
    int (*reloadFirmware)(void *ctx);
} Tb376fcTddiHwOps;

typedef struct Tb376fcTddiLpwgState {
    uint32_t mode;
    uint32_t state;
    uint8_t  lastSleepCmd;
    uint8_t  lastWakeGestureId;
    uint8_t  lastResumeMethod;
    uint8_t  lastResetState;
    uint8_t  sawDcsAsleep;
    uint8_t  irqLatchArmed;
    uint8_t  savedIntrCfgValid;
    uint8_t  lastIrqInLevel;
    uint8_t  penWakeAcked;
    uint8_t  postResetFwLoaded;
    uint8_t  postResetFwState;
    uint8_t  postResetDeferredReload;
    uint32_t savedIntrCfg;
    uint32_t lastArmedIntrCfg;
    uint32_t lastInvalidPktHead;
    uint64_t sleepEnterMs;
    uint64_t sleepSettledMs;
    uint64_t lastWakeInjectMs;
    uint32_t sleepEnterCount;
    uint32_t wakeExitCount;
    uint32_t sleepCancels;
    uint32_t spiSilencedTicks;
    uint32_t gpio176IrqCount;
    uint32_t lpwgWakeCount;
    uint32_t coverBlockedCount;
    uint32_t coverHoldoffIgnoredCount;
    uint32_t guardIgnoredCount;
    uint32_t cooldownIgnoredCount;
    uint32_t invalidGestureCount;
    uint32_t resumeFallbackCount;
    uint32_t forbiddenOpRejects;
    uint32_t postResetSkipReloadCount;
} Tb376fcTddiLpwgState;

static inline void tb376fcTddiZeroBytes(void *dst, size_t len) {
    if (!dst || len == 0U) {
        return;
    }
    volatile uint8_t *p = (volatile uint8_t *)dst;
    for (size_t i = 0U; i < len; ++i) {
        p[i] = 0U;
    }
}

static inline uint32_t tb376fcTddiResolveLpwgMode(
    bool hasLpwgArg,
    uint32_t lpwgArg,
    bool hasTierArg,
    uint32_t tierArg) {
    if (hasLpwgArg) {
        if (lpwgArg == TB376FC_TDDI_LPWG_MODE_OFF) {
            return TB376FC_TDDI_LPWG_MODE_OFF;
        }
        return (lpwgArg <= TB376FC_TDDI_LPWG_MODE_FORCE_DEEP_SLEEP)
                   ? lpwgArg
                   : TB376FC_TDDI_LPWG_MODE_LPWG;
    }
    if (hasTierArg && tierArg >= 3U) {
        return TB376FC_TDDI_LPWG_MODE_LPWG;
    }
    return TB376FC_TDDI_LPWG_MODE_OFF;
}

static inline void tb376fcTddiLpwgInit(Tb376fcTddiLpwgState *st, uint32_t mode) {
    if (!st) {
        return;
    }
    tb376fcTddiZeroBytes(st, sizeof(*st));
    st->mode = (mode <= TB376FC_TDDI_LPWG_MODE_FORCE_DEEP_SLEEP)
                   ? mode
                   : TB376FC_TDDI_LPWG_MODE_LPWG;
    st->state = TB376FC_TDDI_STATE_ACTIVE;
    st->lastIrqInLevel = 1U;
}

/* Structural TLMM safety firewall: strictly forbids [0x0f000000,0x0f100000) and TDDI rails/reset/reserved GPIOs. */
static inline bool tb376fcTddiIsForbiddenGpio(uint32_t gpio) {
    if (gpio >= TB376FC_TDDI_TLMM_GPIO_COUNT) {
        return true;
    }
    switch (gpio) {
        /* TDDI power & reset rails — NEVER cut or toggle during LPWG/sleep! */
        case TB376FC_TDDI_GPIO_FORBIDDEN_VEEN:   /* GPIO 10 */
        case TB376FC_TDDI_GPIO_FORBIDDEN_VDDP:   /* GPIO 11 */
        case TB376FC_TDDI_GPIO_FORBIDDEN_RESET:  /* GPIO 14 */
        case TB376FC_TDDI_GPIO_FORBIDDEN_VDDI:   /* GPIO 58 */
        case TB376FC_TDDI_GPIO_FORBIDDEN_TP_RST: /* GPIO 189 */
        /* SM8735P TZ/XPU reserved GPIOs from running.dts */
        case 4U:
        case 5U:
        case 6U:
        case 7U:
        case 54U:
        case 82U:
        case 83U:
            return true;
        default:
            return false;
    }
}

static inline bool tb376fcTddiIsSafeTlmmReadPa(uint64_t physAddr) {
    if ((physAddr & 3ULL) != 0ULL) {
        return false;
    }
    if (physAddr < TB376FC_TDDI_TLMM_SAFE_BASE ||
        physAddr > (TB376FC_TDDI_TLMM_SAFE_END - 4ULL)) {
        return false;
    }
    return true;
}

static inline bool tb376fcTddiIsPermittedDriverTlmmWritePa(uint64_t physAddr) {
    if (!tb376fcTddiIsSafeTlmmReadPa(physAddr)) {
        return false;
    }
    const uint32_t gpio = (uint32_t)((physAddr - TB376FC_TDDI_TLMM_SAFE_BASE) / TB376FC_TDDI_TLMM_STRIDE);
    return !tb376fcTddiIsForbiddenGpio(gpio);
}

static inline bool tb376fcTddiIsPermittedLpwgTlmmWritePa(uint64_t physAddr) {
    return (physAddr == TB376FC_TDDI_GPIO176_INTR_CFG_PA) ||
           (physAddr == TB376FC_TDDI_GPIO176_INTR_ST_PA);
}

static inline int tb376fcTddiValidateRailOp(Tb376fcTddiLpwgState *st, uint32_t op) {
    if (op == TB376FC_TDDI_OP_ENTER_LPWG ||
        op == TB376FC_TDDI_OP_ENTER_DEEP_SLEEP ||
        op == TB376FC_TDDI_OP_EXIT_SLEEP) {
        return TB376FC_TDDI_OK;
    }
    if (st) {
        st->forbiddenOpRejects++;
    }
    return TB376FC_TDDI_ERR_FORBIDDEN_RAIL;
}

static inline int tb376fcTddiSafeTlmmRead32(
    Tb376fcTddiLpwgState *st,
    const Tb376fcTddiHwOps *ops,
    uint64_t physAddr,
    uint32_t *outVal) {
    if (!ops || !ops->tlmmRead32 || !outVal) {
        return TB376FC_TDDI_ERR_PARAM;
    }
    if (!tb376fcTddiIsSafeTlmmReadPa(physAddr)) {
        if (st) {
            st->forbiddenOpRejects++;
        }
        return TB376FC_TDDI_ERR_FORBIDDEN_PA;
    }
    return (ops->tlmmRead32(ops->ctx, physAddr, outVal) == 0)
               ? TB376FC_TDDI_OK
               : TB376FC_TDDI_ERR_TLMM_IO;
}

static inline int tb376fcTddiSafeLpwgTlmmWrite32(
    Tb376fcTddiLpwgState *st,
    const Tb376fcTddiHwOps *ops,
    uint64_t physAddr,
    uint32_t val) {
    if (!ops || !ops->tlmmWrite32) {
        return TB376FC_TDDI_ERR_PARAM;
    }
    if (!tb376fcTddiIsPermittedLpwgTlmmWritePa(physAddr)) {
        if (st) {
            st->forbiddenOpRejects++;
        }
        return TB376FC_TDDI_ERR_FORBIDDEN_PA;
    }
    return (ops->tlmmWrite32(ops->ctx, physAddr, val) == 0)
               ? TB376FC_TDDI_OK
               : TB376FC_TDDI_ERR_TLMM_IO;
}

/* Wire protocol encoders (Novatek NT36536 XDATA page + host command) */
static inline void tb376fcTddiEncodePageSelect(uint32_t addr, uint8_t outWire[3]) {
    if (!outWire) {
        return;
    }
    outWire[0] = TB376FC_TDDI_SPI_PAGE_CMD;
    outWire[1] = (uint8_t)((addr >> 15) & 0xFFU);
    outWire[2] = (uint8_t)((addr >> 7) & 0xFFU);
}

static inline uint32_t tb376fcTddiSelectSleepCmd(
    const Tb376fcTddiLpwgState *st,
    bool tapWakeEnabled,
    bool coverClosed,
    uint8_t outLogical[2],
    uint8_t outWire[2]) {
    const bool useLpwg = (st != NULL) &&
                         (st->mode == TB376FC_TDDI_LPWG_MODE_LPWG) &&
                         tapWakeEnabled &&
                         !coverClosed;
    const uint8_t cmdByte = useLpwg ? TB376FC_TDDI_CMD_LPWG_WAKEUP : TB376FC_TDDI_CMD_DEEP_SLEEP;
    if (outLogical) {
        outLogical[0] = (uint8_t)TB376FC_TDDI_HOST_CMD_OFF;
        outLogical[1] = cmdByte;
    }
    if (outWire) {
        outWire[0] = (uint8_t)(TB376FC_TDDI_HOST_CMD_OFF | TB376FC_TDDI_SPI_WRITE_BIT);
        outWire[1] = cmdByte;
    }
    return useLpwg ? TB376FC_TDDI_STATE_LPWG : TB376FC_TDDI_STATE_DEEP_SLEEP;
}

static inline bool tb376fcTddiIsSpiSilenced(const Tb376fcTddiLpwgState *st) {
    if (!st || st->mode == TB376FC_TDDI_LPWG_MODE_OFF) {
        return false;
    }
    return (st->state == TB376FC_TDDI_STATE_SLEEP_ENTERING) ||
           (st->state == TB376FC_TDDI_STATE_LPWG) ||
           (st->state == TB376FC_TDDI_STATE_DEEP_SLEEP);
}

/* RC6 companion guard: Display is live & awake ONLY when panel is powered AND
 * neither DCS sleep (0x28/0x10) nor DSI ULPS teardown is active. */
static inline bool tb376fcTddiIsDisplayLiveAwake(
    bool panelPowered,
    bool dcsAsleep,
    bool dsiUlps) {
    return panelPowered && !dcsAsleep && !dsiUlps;
}

/* RC6 companion guard: Decide whether the touch poll thread may exit TDDI sleep.
 *
 * Under RC6, NativeLegacyDisplay keeps tb376fc_display_panel_powered == 1 across the
 * entire ~160 ms tb376fcDispUlpsRunSleep() sequence (Step 2 touchOnSleep -> Step 3
 * dcs_asleep=1 -> DCS 0x28/0x10 -> ULPS -> panel_powered=0).
 *
 * The poll thread MUST NEVER trigger wake(poll) / SPI fw-reload while:
 *   1. Display is not live-awake (!panelPowered || dcsAsleep || dsiUlps), OR
 *   2. Display entered sleep via onDisplaySleepHook() (dispSleepPending == true) and has
 *      not yet issued onDisplayWakeHook() (dispWakeRequested == false) — closing BOTH
 *      the 50 ms enterTddiLpwgSleep("disp") window / pre-Step-3 gap AND the ~160 ms
 *      (dcs_asleep=1, panel_powered=1) ULPS sleep-teardown window!
 *
 * Standalone Stage-OFF display (which never invokes onDisplaySleepHook / onDisplayWakeHook)
 * keeps dispSleepPending == false and still wakes cleanly via wake(poll) once
 * tb376fcTddiIsDisplayLiveAwake() returns true. */
static inline bool tb376fcTddiShouldPollWake(
    const Tb376fcTddiLpwgState *st,
    bool panelPowered,
    bool dcsAsleep,
    bool dsiUlps,
    bool dispSleepPending,
    bool dispWakeRequested) {
    if (!st || st->mode == TB376FC_TDDI_LPWG_MODE_OFF) {
        return false;
    }
    if (st->state == TB376FC_TDDI_STATE_ACTIVE) {
        return false;
    }
    if (!tb376fcTddiIsDisplayLiveAwake(panelPowered, dcsAsleep, dsiUlps)) {
        return false;
    }
    if (dispSleepPending && !dispWakeRequested) {
        return false;
    }
    return true;
}

/* TOUCH-SLEEP-01: S2Idle interruptible sleep cadence selector.
 * - Active LPWG, SLEEP_ENTERING, or ACTIVE-while-sleep-pending (in LPWG mode) with
 *   cover open & tap-wake enabled: 250 ms (4 Hz, -68% vs 80 ms) because GPIO 176
 *   intentionally keeps TLMM INTR_ENABLE=0 (no GIC IRQ, W0C RAW_STATUS latch poll).
 *   Returning 250 ms during SLEEP_ENTERING / ACTIVE-transition prevents a 5000 ms
 *   Tap-to-Wake / Pen-Tap-to-Wake stall if pollLoop() sleeps while enterTddiLpwgSleep()
 *   is mid-50 ms settle.
 * - Deep Sleep ({0x50,0x11}), force-deep-sleep mode, Smart Cover closed, or tap-wake
 *   disabled: 5000 ms (0.2 Hz, -96% vs 200 ms) with 0 ms instant wake via
 *   onDisplayWakeHook() -> IOLockWakeup.
 * - Transient WAKING state: 10 ms defensive fallback. */
static inline uint32_t tb376fcTddiSleepPollMs(
    const Tb376fcTddiLpwgState *st,
    bool coverClosed,
    bool tapWakeEnabled) {
    if (!st) {
        return TB376FC_TDDI_DEEP_SLEEP_POLL_MS;
    }
    if (st->state == TB376FC_TDDI_STATE_WAKING) {
        return TB376FC_TDDI_RESUME_POLL_MS;
    }
    if (!coverClosed && tapWakeEnabled) {
        if (st->state == TB376FC_TDDI_STATE_LPWG) {
            return TB376FC_TDDI_LPWG_POLL_MS;
        }
        if ((st->state == TB376FC_TDDI_STATE_SLEEP_ENTERING ||
             st->state == TB376FC_TDDI_STATE_ACTIVE) &&
            st->mode == TB376FC_TDDI_LPWG_MODE_LPWG) {
            return TB376FC_TDDI_LPWG_POLL_MS;
        }
    }
    return TB376FC_TDDI_DEEP_SLEEP_POLL_MS;
}

/* TOUCH-SLEEP-02: True 0 Hz indefinite S2Idle park predicate for Novatek touch.
 * Eligible ONLY when display is confirmed asleep (hasPanelSym && !dispLiveAwake),
 * no boot HID/stylus sync is pending, and EITHER:
 *   - TDDI LPWG is enabled and hardware is in TB376FC_TDDI_STATE_DEEP_SLEEP ({0x50,0x11},
 *     where digitizer is powered down and cannot tap-wake until display wakes), OR
 *   - TDDI LPWG is disabled and tap-to-wake is disabled.
 * Active LPWG (250 ms GPIO 176 W0C latch poll) and cover-closed-mid-LPWG stay finite. */
static inline bool tb376fcTddiShouldSleepIndefinitely(
    bool lpwgEnabled,
    uint8_t tddiState,
    bool tapWakeEnabled,
    bool hasPanelSym,
    bool dispLiveAwake,
    bool bootSyncPending) {
    if (!hasPanelSym || dispLiveAwake || bootSyncPending) {
        return false;
    }
    if (lpwgEnabled) {
        return (tddiState == TB376FC_TDDI_STATE_DEEP_SLEEP);
    }
    return !tapWakeEnabled;
}

/* TOUCH-POLISH-01: Arm GPIO 176 TLMM dual-edge RAW_STATUS latch for active screen-ON touch/stylus.
 * Uses the exact silicon-proven 0x35e config (INTR_ENABLE=0 -> 0 GIC IRQ, TARGET=APPS, DUAL_EDGE,
 * RAW_STATUS_EN=1, W0C INTR_STATUS clear) routed through the structural TLMM safety firewall. */
static inline int tb376fcTddiArmGpio176ActiveLatch(
    const Tb376fcTddiHwOps *ops,
    uint32_t *outArmedCfg) {
    if (outArmedCfg) {
        *outArmedCfg = 0U;
    }
    if (!ops || !ops->tlmmRead32 || !ops->tlmmWrite32) {
        return TB376FC_TDDI_ERR_PARAM;
    }
    uint32_t curCfg = 0U;
    int rc = tb376fcTddiSafeTlmmRead32(NULL, ops, TB376FC_TDDI_GPIO176_INTR_CFG_PA, &curCfg);
    if (rc != TB376FC_TDDI_OK) {
        return rc;
    }
    const uint32_t armCfg =
        (curCfg & ~(TB376FC_TDDI_TLMM_INTR_LOW5_MASK | TB376FC_TDDI_TLMM_INTR_TARGET_MASK)) |
        TB376FC_TDDI_TLMM_INTR_TARGET_APPS |
        TB376FC_TDDI_TLMM_INTR_POL_BIT |
        TB376FC_TDDI_TLMM_INTR_DECT_DUAL_EDGE |
        TB376FC_TDDI_TLMM_INTR_RAW_STATUS_BIT;
    rc = tb376fcTddiSafeLpwgTlmmWrite32(NULL, ops, TB376FC_TDDI_GPIO176_INTR_CFG_PA, armCfg);
    if (rc != TB376FC_TDDI_OK) {
        return rc;
    }
    rc = tb376fcTddiSafeLpwgTlmmWrite32(NULL, ops, TB376FC_TDDI_GPIO176_INTR_ST_PA,
                                       TB376FC_TDDI_TLMM_INTR_STATUS_W0C_VAL);
    if (rc != TB376FC_TDDI_OK) {
        return rc;
    }
    if (outArmedCfg) {
        uint32_t rb = armCfg;
        (void)tb376fcTddiSafeTlmmRead32(NULL, ops, TB376FC_TDDI_GPIO176_INTR_CFG_PA, &rb);
        *outArmedCfg = rb;
    }
    return TB376FC_TDDI_OK;
}

/* TOUCH-POLISH-01: Screen-ON active/cooldown/idle wakeup & SPI fallback cadence selector.
 * Self-verifying: only extends SPI fallback intervals once GPIO 176 RAW_STATUS latch has produced
 * a real touch/stylus frame (irqLatchProven==true) and tb376fc-touch-irq-gate!=0. */
static inline void tb376fcTddiComputeActiveCadence(
    uint32_t activeMs,
    bool hasActiveInput,
    bool inCooldown,
    bool irqGateEnabled,
    bool irqLatchProven,
    uint32_t *outSleepMs,
    uint64_t *outFallbackUs) {
    uint32_t clampedAct = activeMs;
    if (clampedAct < 1U) {
        clampedAct = 1U;
    } else if (clampedAct > 8U) {
        clampedAct = 8U;
    }
    const bool gated = irqGateEnabled && irqLatchProven;
    uint32_t sleepMs = TB376FC_TOUCH_IDLE_POLL_MS;
    uint64_t fallbackUs = TB376FC_TOUCH_LEGACY_IDLE_US;

    if (hasActiveInput) {
        sleepMs = clampedAct;
        const uint64_t actUs = (uint64_t)clampedAct * UINT64_C(1000);
        const uint64_t baseActUs = (actUs >= TB376FC_TOUCH_LEGACY_ACTIVE_US)
                                       ? actUs
                                       : TB376FC_TOUCH_LEGACY_ACTIVE_US;
        fallbackUs = gated ? TB376FC_TOUCH_ACTIVE_FALLBACK_US : baseActUs;
    } else if (inCooldown) {
        sleepMs = gated ? TB376FC_TOUCH_COOLDOWN_POLL_MS : TB376FC_TOUCH_ACTIVE_POLL_DEFAULT_MS;
        fallbackUs = gated ? TB376FC_TOUCH_COOLDOWN_FALLBACK_US : TB376FC_TOUCH_LEGACY_IDLE_US;
    } else {
        sleepMs = TB376FC_TOUCH_IDLE_POLL_MS;
        fallbackUs = gated ? TB376FC_TOUCH_IDLE_FALLBACK_US : TB376FC_TOUCH_LEGACY_IDLE_US;
    }

    if (outSleepMs) {
        *outSleepMs = sleepMs;
    }
    if (outFallbackUs) {
        *outFallbackUs = fallbackUs;
    }
}

/* Parse NT36536 LPWG wakeup gesture event packet (nvt_ts_work_func + nvt_ts_wakeup_gesture_report). */
static inline bool tb376fcTddiParseWakeupGesture(
    const uint8_t *pktBuf,
    size_t pktLen,
    uint8_t *outGestureId) {
    if (outGestureId) {
        *outGestureId = 0U;
    }
    if (!pktBuf || pktLen < 66U) {
        return false;
    }
    /* Reject idle (0x77 x6) and ESD recovery (0xFD/0xFE x6) headers */
    bool all77 = true;
    bool allEsd = true;
    for (size_t i = 1U; i <= 6U; ++i) {
        if (pktBuf[i] != 0x77U) {
            all77 = false;
        }
        if (pktBuf[i] != 0xFDU && pktBuf[i] != 0xFEU) {
            allEsd = false;
        }
    }
    if (all77 || allEsd) {
        return false;
    }
    /* Reject HostDL request magic 0x5555AAAA at buf[17..20] */
    if (pktBuf[17] == 0xAAU && pktBuf[18] == 0xAAU &&
        pktBuf[19] == 0x55U && pktBuf[20] == 0x55U) {
        return false;
    }
    /* Verify two's-complement checksum over buf[1..65] */
    uint32_t sum = 0U;
    for (size_t i = 1U; i <= 65U; ++i) {
        sum += (uint32_t)pktBuf[i];
    }
    if ((sum & 0xFFU) != 0U) {
        return false;
    }
    uint8_t gid = (uint8_t)(pktBuf[1] >> 3);
    if (gid == TB376FC_TDDI_GESTURE_EXT_ID && pktBuf[2] == 0x01U) {
        gid = pktBuf[3];
    }
    if (gid < TB376FC_TDDI_GESTURE_ID_MIN || gid > TB376FC_TDDI_GESTURE_ID_MAX) {
        return false;
    }
    if (outGestureId) {
        *outGestureId = gid;
    }
    return true;
}

/* Arm GPIO 176 TLMM dual-edge raw-status latch (no GIC IRQ unmask, W0C status clear). */
static inline int tb376fcTddiArmGpio176Wake(
    Tb376fcTddiLpwgState *st,
    const Tb376fcTddiHwOps *ops) {
    if (!st || !ops) {
        return TB376FC_TDDI_ERR_PARAM;
    }
    uint32_t curCfg = 0U;
    int rc = tb376fcTddiSafeTlmmRead32(st, ops, TB376FC_TDDI_GPIO176_INTR_CFG_PA, &curCfg);
    if (rc != TB376FC_TDDI_OK) {
        return rc;
    }
    if (st->savedIntrCfgValid == 0U) {
        st->savedIntrCfg = curCfg;
        st->savedIntrCfgValid = 1U;
    }
    /* Keep bit0 (INTR_ENABLE)=0 to prevent unhandled GIC IRQ; route INTR_TARGET=3 (APPS, verified
     * from pinctrl-tuna.ko tuna_groups[176]+0x40=0x0c063a00) + POL=1, DECT=dual-edge(3), RAW_STATUS_EN=1 */
    const uint32_t armCfg =
        (curCfg & ~(TB376FC_TDDI_TLMM_INTR_LOW5_MASK | TB376FC_TDDI_TLMM_INTR_TARGET_MASK)) |
        TB376FC_TDDI_TLMM_INTR_TARGET_APPS |
        TB376FC_TDDI_TLMM_INTR_POL_BIT |
        TB376FC_TDDI_TLMM_INTR_DECT_DUAL_EDGE |
        TB376FC_TDDI_TLMM_INTR_RAW_STATUS_BIT;
    rc = tb376fcTddiSafeLpwgTlmmWrite32(st, ops, TB376FC_TDDI_GPIO176_INTR_CFG_PA, armCfg);
    if (rc != TB376FC_TDDI_OK) {
        return rc;
    }
    uint32_t rbCfg = armCfg;
    (void)tb376fcTddiSafeTlmmRead32(st, ops, TB376FC_TDDI_GPIO176_INTR_CFG_PA, &rbCfg);
    st->lastArmedIntrCfg = rbCfg;
    /* Clear any pre-sleep latched edge via verified W0C write (0x0 -> 0x0f1b000c) */
    rc = tb376fcTddiSafeLpwgTlmmWrite32(st, ops, TB376FC_TDDI_GPIO176_INTR_ST_PA,
                                       TB376FC_TDDI_TLMM_INTR_STATUS_W0C_VAL);
    if (rc != TB376FC_TDDI_OK) {
        return rc;
    }
    uint32_t inOut = 0U;
    if (tb376fcTddiSafeTlmmRead32(st, ops, TB376FC_TDDI_GPIO176_IN_OUT_PA, &inOut) == TB376FC_TDDI_OK) {
        st->lastIrqInLevel = (uint8_t)((inOut & TB376FC_TDDI_TLMM_IN_BIT) ? 1U : 0U);
    }
    st->irqLatchArmed = 1U;
    return TB376FC_TDDI_OK;
}

/* Poll GPIO 176 TLMM latch + live pin (ZERO SPI traffic!). */
static inline int tb376fcTddiPollGpio176Wake(
    Tb376fcTddiLpwgState *st,
    const Tb376fcTddiHwOps *ops,
    uint8_t irqActiveLevel,
    bool *outTriggered) {
    if (outTriggered) {
        *outTriggered = false;
    }
    if (!st || !ops) {
        return TB376FC_TDDI_ERR_PARAM;
    }
    uint32_t intrSt = 0U;
    int rc = tb376fcTddiSafeTlmmRead32(st, ops, TB376FC_TDDI_GPIO176_INTR_ST_PA, &intrSt);
    if (rc != TB376FC_TDDI_OK) {
        return rc;
    }
    const bool latched = (intrSt & TB376FC_TDDI_TLMM_INTR_STATUS_BIT) != 0U;
    if (latched) {
        (void)tb376fcTddiSafeLpwgTlmmWrite32(st, ops, TB376FC_TDDI_GPIO176_INTR_ST_PA,
                                             TB376FC_TDDI_TLMM_INTR_STATUS_W0C_VAL);
    }
    bool liveEdge = false;
    uint32_t inOut = 0U;
    if (tb376fcTddiSafeTlmmRead32(st, ops, TB376FC_TDDI_GPIO176_IN_OUT_PA, &inOut) == TB376FC_TDDI_OK) {
        const uint8_t curLevel = (uint8_t)((inOut & TB376FC_TDDI_TLMM_IN_BIT) ? 1U : 0U);
        const uint8_t actLvl = (irqActiveLevel != 0U) ? 1U : 0U;
        if (curLevel == actLvl && st->lastIrqInLevel != actLvl) {
            liveEdge = true;
        }
        st->lastIrqInLevel = curLevel;
    }
    if (outTriggered) {
        *outTriggered = (latched || liveEdge);
    }
    return TB376FC_TDDI_OK;
}

static inline int tb376fcTddiDisarmGpio176Wake(
    Tb376fcTddiLpwgState *st,
    const Tb376fcTddiHwOps *ops) {
    if (!st || !ops) {
        return TB376FC_TDDI_ERR_PARAM;
    }
    if (st->irqLatchArmed == 0U && st->savedIntrCfgValid == 0U) {
        return TB376FC_TDDI_OK;
    }
    (void)tb376fcTddiSafeLpwgTlmmWrite32(st, ops, TB376FC_TDDI_GPIO176_INTR_ST_PA,
                                         TB376FC_TDDI_TLMM_INTR_STATUS_W0C_VAL);
    int rc = TB376FC_TDDI_OK;
    if (st->savedIntrCfgValid != 0U) {
        const uint32_t restoreCfg = st->savedIntrCfg & ~TB376FC_TDDI_TLMM_INTR_ENABLE_BIT;
        rc = tb376fcTddiSafeLpwgTlmmWrite32(st, ops, TB376FC_TDDI_GPIO176_INTR_CFG_PA, restoreCfg);
    }
    st->irqLatchArmed = 0U;
    return rc;
}

static inline int tb376fcTddiEnterSleep(
    Tb376fcTddiLpwgState *st,
    const Tb376fcTddiHwOps *ops,
    bool tapWakeEnabled,
    bool coverClosed,
    uint64_t nowMs) {
    if (!st || !ops || !ops->spiWrite) {
        return TB376FC_TDDI_ERR_PARAM;
    }
    if (st->mode == TB376FC_TDDI_LPWG_MODE_OFF) {
        return TB376FC_TDDI_ERR_DISABLED;
    }
    if (st->state == TB376FC_TDDI_STATE_LPWG || st->state == TB376FC_TDDI_STATE_DEEP_SLEEP) {
        return TB376FC_TDDI_OK;
    }

    uint8_t logicalCmd[2] = {0U, 0U};
    uint8_t wireCmd[2] = {0U, 0U};
    const uint32_t targetState = tb376fcTddiSelectSleepCmd(st, tapWakeEnabled, coverClosed, logicalCmd, wireCmd);
    const uint32_t railOp = (targetState == TB376FC_TDDI_STATE_LPWG)
                                ? TB376FC_TDDI_OP_ENTER_LPWG
                                : TB376FC_TDDI_OP_ENTER_DEEP_SLEEP;
    int rc = tb376fcTddiValidateRailOp(st, railOp);
    if (rc != TB376FC_TDDI_OK) {
        return rc;
    }

    /* Immediately silence periodic SPI polling BEFORE cancelling contacts & issuing sleep cmd */
    st->state = TB376FC_TDDI_STATE_SLEEP_ENTERING;
    st->sawDcsAsleep = 0U;
    st->postResetFwLoaded = 0U;
    st->postResetFwState = 0U;
    st->postResetDeferredReload = 0U;
    if (ops->cancelContacts) {
        ops->cancelContacts(ops->ctx);
        st->sleepCancels++;
    }

    /* Stock nvt_touch.ko nvt_panel_notifier_callback (0x5ce4..0x5cf0):
     * Before {0x50, 0x13} LPWG, send nvt_pen_wakeup_set(1) -> {0x7D, 0x01} to EVENT_BUF_ADDR + 0x50
     * so AP501U screen-off Pen-Tap (gesture ID 0x19) is armed alongside finger Double-Click (0x0F)! */
    st->penWakeAcked = 0U;
    if (targetState == TB376FC_TDDI_STATE_LPWG) {
        const uint8_t penWakeCmd[2] = { TB376FC_TDDI_CMD_PEN_WAKEUP, UINT8_C(0x01) };
        if (ops->spiWrite(ops->ctx, TB376FC_TDDI_HOST_CMD_ADDR, penWakeCmd, 2U) == 0 && ops->spiRead8) {
            for (uint32_t p = 0U; p < TB376FC_TDDI_PEN_WAKE_ACK_POLL_MAX; ++p) {
                uint8_t ack = 0xFFU;
                if (ops->spiRead8(ops->ctx, TB376FC_TDDI_HOST_CMD_ADDR, &ack) == 0 && ack == 0x00U) {
                    st->penWakeAcked = 1U;
                    break;
                }
                if (ops->sleepMs && (p + 1U) < TB376FC_TDDI_PEN_WAKE_ACK_POLL_MAX) {
                    ops->sleepMs(ops->ctx, 1U);
                }
            }
        }
    }

    /* Write {0x50, 0x13} (LPWG) or {0x50, 0x11} (Deep Sleep) to EVENT_BUF_ADDR + 0x50 */
    const uint8_t cmdVal = logicalCmd[1];
    if (ops->spiWrite(ops->ctx, TB376FC_TDDI_HOST_CMD_ADDR, &cmdVal, 1U) != 0) {
        st->state = TB376FC_TDDI_STATE_ACTIVE;
        return TB376FC_TDDI_ERR_SPI_IO;
    }
    st->lastSleepCmd = cmdVal;
    st->sleepEnterMs = nowMs;

    /* Stock nvt_touch.ko (0x5efc): msleep(50) settle before DSI DCS 0x28/0x10 */
    if (ops->sleepMs) {
        ops->sleepMs(ops->ctx, TB376FC_TDDI_POST_CMD_SETTLE_MS);
    }
    st->sleepSettledMs = nowMs + TB376FC_TDDI_POST_CMD_SETTLE_MS;

    if (ops->tlmmRead32 && ops->tlmmWrite32) {
        if (targetState == TB376FC_TDDI_STATE_LPWG) {
            (void)tb376fcTddiArmGpio176Wake(st, ops);
        } else {
            (void)tb376fcTddiSafeLpwgTlmmWrite32(st, ops, TB376FC_TDDI_GPIO176_INTR_ST_PA,
                                                 TB376FC_TDDI_TLMM_INTR_STATUS_W0C_VAL);
            st->irqLatchArmed = 0U;
        }
    }

    st->state = targetState;
    st->sleepEnterCount++;
    return TB376FC_TDDI_OK;
}

typedef struct Tb376fcTddiCoverHoldoffState {
    uint8_t  lastCoverClosed;
    uint8_t  reserved[7];
    uint64_t coverOpenedAtMs;
} Tb376fcTddiCoverHoldoffState;

static inline bool tb376fcTddiCoverHoldoffTrack(
    Tb376fcTddiCoverHoldoffState *h,
    bool coverClosed,
    uint64_t nowMs) {
    if (!h) {
        return false;
    }
    if (coverClosed) {
        h->lastCoverClosed = 1U;
        h->coverOpenedAtMs = 0ULL;
        return false;
    }
    if (h->lastCoverClosed != 0U) {
        h->lastCoverClosed = 0U;
        h->coverOpenedAtMs = (nowMs != 0ULL) ? nowMs : 1ULL;
    }
    if (h->coverOpenedAtMs != 0ULL) {
        if (nowMs >= h->coverOpenedAtMs &&
            (nowMs - h->coverOpenedAtMs) < TB376FC_TDDI_COVER_OPEN_HOLDOFF_MS) {
            return true;
        }
        h->coverOpenedAtMs = 0ULL;
    }
    return false;
}

static inline int tb376fcTddiStepAsleepEx(
    Tb376fcTddiLpwgState *st,
    const Tb376fcTddiHwOps *ops,
    bool coverClosed,
    bool coverOpenHoldoff,
    bool dcsAsleep,
    uint8_t irqActiveLevel,
    uint64_t nowMs,
    bool *outWoke,
    uint8_t *outGestureId) {
    if (outWoke) {
        *outWoke = false;
    }
    if (outGestureId) {
        *outGestureId = 0U;
    }
    if (!st || !ops) {
        return TB376FC_TDDI_ERR_PARAM;
    }
    if (st->mode == TB376FC_TDDI_LPWG_MODE_OFF) {
        return TB376FC_TDDI_ERR_DISABLED;
    }
    if (dcsAsleep) {
        st->sawDcsAsleep = 1U;
    }
    if (!tb376fcTddiIsSpiSilenced(st)) {
        return TB376FC_TDDI_OK;
    }
    st->spiSilencedTicks++;

    /* Deep Sleep ({0x50,0x11}): strictly 0 SPI traffic, no tap wake */
    if (st->state != TB376FC_TDDI_STATE_LPWG) {
        return TB376FC_TDDI_OK;
    }

    /* LPWG ({0x50,0x13}): read ONLY TLMM GPIO 176 (0 SPI traffic unless IRQ edge latched!) */
    bool triggered = false;
    const int pollRc = tb376fcTddiPollGpio176Wake(st, ops, irqActiveLevel, &triggered);
    if (pollRc != TB376FC_TDDI_OK) {
        return pollRc;
    }
    if (!triggered) {
        return TB376FC_TDDI_OK;
    }

    st->gpio176IrqCount++;
    if (coverClosed) {
        st->coverBlockedCount++;
        return TB376FC_TDDI_OK;
    }
    /* Suppress tap-wake power injection right after smart-cover open (or during an
     * in-flight display wake) so folio lift never races Hall wake or trips key cooldown. */
    if (coverOpenHoldoff) {
        st->coverHoldoffIgnoredCount++;
        return TB376FC_TDDI_OK;
    }
    if (nowMs < st->sleepEnterMs + TB376FC_TDDI_POST_SLEEP_GUARD_MS) {
        st->guardIgnoredCount++;
        return TB376FC_TDDI_OK;
    }
    if (st->lastWakeInjectMs != 0ULL &&
        nowMs < st->lastWakeInjectMs + TB376FC_TDDI_WAKE_COOLDOWN_MS) {
        st->cooldownIgnoredCount++;
        return TB376FC_TDDI_OK;
    }

    if (!ops->spiReadEvent) {
        return TB376FC_TDDI_ERR_PARAM;
    }
    uint8_t pkt[TB376FC_TDDI_EVENT_BUF_BYTES];
    volatile uint8_t *vpkt = pkt;
    for (size_t i = 0U; i < sizeof(pkt); ++i) {
        vpkt[i] = 0U;
    }
    if (ops->spiReadEvent(ops->ctx, pkt, sizeof(pkt)) != 0) {
        return TB376FC_TDDI_ERR_SPI_IO;
    }
    uint8_t gid = 0U;
    if (!tb376fcTddiParseWakeupGesture(pkt, sizeof(pkt), &gid)) {
        st->invalidGestureCount++;
        st->lastInvalidPktHead = ((uint32_t)pkt[1] << 24) |
                                 ((uint32_t)pkt[2] << 16) |
                                 ((uint32_t)pkt[3] << 8) |
                                 (uint32_t)pkt[4];
        return TB376FC_TDDI_OK;
    }

    st->lastWakeInjectMs = nowMs;
    st->lastWakeGestureId = gid;
    st->lpwgWakeCount++;
    if (ops->injectPowerWake) {
        (void)ops->injectPowerWake(ops->ctx);
    }
    if (outWoke) {
        *outWoke = true;
    }
    if (outGestureId) {
        *outGestureId = gid;
    }
    return TB376FC_TDDI_OK;
}

static inline int tb376fcTddiStepAsleep(
    Tb376fcTddiLpwgState *st,
    const Tb376fcTddiHwOps *ops,
    bool coverClosed,
    bool dcsAsleep,
    uint8_t irqActiveLevel,
    uint64_t nowMs,
    bool *outWoke,
    uint8_t *outGestureId) {
    return tb376fcTddiStepAsleepEx(
        st, ops, coverClosed, false, dcsAsleep, irqActiveLevel, nowMs, outWoke, outGestureId);
}

static inline bool tb376fcTddiPollResetCompleteInterval(
    Tb376fcTddiLpwgState *st,
    const Tb376fcTddiHwOps *ops,
    uint8_t minState,
    uint32_t maxPolls,
    uint32_t pollMs) {
    if (!ops || !ops->spiRead8) {
        return false;
    }
    for (uint32_t i = 0U; i < maxPolls; ++i) {
        uint8_t val = 0U;
        if (ops->spiRead8(ops->ctx, TB376FC_TDDI_RESET_COMPLETE_ADDR, &val) == 0) {
            if (st) {
                st->lastResetState = val;
            }
            if (val >= minState && val <= TB376FC_TDDI_RESET_STATE_MAX) {
                return true;
            }
        } else if (st) {
            st->lastResetState = 0U;
        }
        if (ops->sleepMs && (i + 1U) < maxPolls && pollMs > 0U) {
            ops->sleepMs(ops->ctx, pollMs);
        }
    }
    return false;
}

static inline bool tb376fcTddiPollResetComplete(
    Tb376fcTddiLpwgState *st,
    const Tb376fcTddiHwOps *ops,
    uint8_t minState,
    uint32_t maxPolls) {
    return tb376fcTddiPollResetCompleteInterval(
        st, ops, minState, maxPolls, TB376FC_TDDI_RESUME_POLL_MS);
}

/* Exact stock nvt_touch.ko nvt_clear_fw_status (0xfd4) + nvt_check_fw_status (0x1100):
 * Writes 0x00 to EVENT_BUF+0x51 (0x130951) and verifies running NT36536 FW actively updates
 * 0x130951 to 0xA0..0xAF ((val & 0xF0) == 0xA0). Defeats stale 0x130960==0xA3 when NT36536
 * is still halted in Deep Sleep ({0x50,0x11}) across DCS-only Stage 3A-2 sleep/wake! */
static inline bool tb376fcTddiVerifyFwAlive(
    const Tb376fcTddiHwOps *ops,
    uint32_t maxPolls) {
    if (!ops || !ops->spiWrite || !ops->spiRead8) {
        return false;
    }
    const uint8_t zero = 0x00U;
    if (ops->spiWrite(ops->ctx, TB376FC_TDDI_SUB_CMD_ADDR, &zero, 1U) != 0) {
        return false;
    }
    for (uint32_t i = 0U; i < maxPolls; ++i) {
        if (ops->sleepMs) {
            ops->sleepMs(ops->ctx, TB376FC_TDDI_RESUME_POLL_MS);
        }
        uint8_t fwSt = 0U;
        if (ops->spiRead8(ops->ctx, TB376FC_TDDI_SUB_CMD_ADDR, &fwSt) == 0 &&
            (fwSt & UINT8_C(0xF0)) == TB376FC_TDDI_RESET_STATE_INIT) {
            return true;
        }
    }
    return false;
}

/* Display Step 2.5a hook: clear any stale post-reset FW flags and disarm GPIO 176 before GPIO 14 pulse. */
static inline int tb376fcTddiPreReset(
    Tb376fcTddiLpwgState *st,
    const Tb376fcTddiHwOps *ops) {
    if (!st) {
        return TB376FC_TDDI_ERR_PARAM;
    }
    if (st->mode == TB376FC_TDDI_LPWG_MODE_OFF) {
        return TB376FC_TDDI_ERR_DISABLED;
    }
    st->postResetFwLoaded = 0U;
    st->postResetFwState = 0U;
    st->postResetDeferredReload = 0U;
    if (st->state == TB376FC_TDDI_STATE_LPWG) {
        if (ops && ops->tlmmWrite32) {
            (void)tb376fcTddiDisarmGpio176Wake(st, ops);
        }
        st->state = TB376FC_TDDI_STATE_DEEP_SLEEP;
    } else if (st->state == TB376FC_TDDI_STATE_ACTIVE) {
        /* Display is about to pulse GPIO 14 hard-reset -> silence SPI until Step 8 reloads FW. */
        st->state = TB376FC_TDDI_STATE_DEEP_SLEEP;
    }
    return TB376FC_TDDI_OK;
}

/* Display Step 2.5c deferred-reload hook (live-silicon proven D3A root cause):
 * On NT36536 TDDI, running synchronous SPI FW download + BOOT_RDY BEFORE Display Step 3a
 * (42-cmd CSOT on-stream FF 26/27 + 0x11 SLPOUT + 0x29 DISPON + DSI Video ON) permanently
 * wedges the Touch MCU in INIT (0xA0), failing 7B/01, 7B/04/02 (rc=-3), and 7D/01 (pen=0)
 * even 10+ s later (stock nvt_update_firmware_work only calls async queue_delayed_work_on,
 * so nvt_boot_ready runs AFTER on-cmds/SLPOUT). Recording deferred reload here returns in
 * <1 us (cutting ~100 ms from display turn-on) and tells Step 8 ExitSleep to skip dead
 * Steps 1-3 (VerifyFwAlive + 0x55) and execute the ONE AND ONLY spi fw-reload cleanly AFTER
 * DCS 0x11/0x29 + DSI Video ON, followed by [0xA1..0xAF] REK readiness polling. */
static inline void tb376fcTddiNotePostResetDeferred(Tb376fcTddiLpwgState *st) {
    if (!st) {
        return;
    }
    st->postResetDeferredReload = 1U;
    st->postResetFwLoaded = 0U;
    st->postResetFwState = 0U;
}

/* Display Step 2.5c hook: record whether post-GPIO-14-reset SPI FW reload succeeded before DCS 0x11/0x29. */
static inline void tb376fcTddiNotePostResetFwLoad(
    Tb376fcTddiLpwgState *st,
    bool ok,
    uint8_t resetState) {
    if (!st) {
        return;
    }
    st->postResetDeferredReload = 0U;
    if (ok) {
        st->postResetFwLoaded = 1U;
        st->postResetFwState = resetState;
        st->lastResetState = resetState;
    } else {
        st->postResetFwLoaded = 0U;
        st->postResetFwState = 0U;
    }
}

static inline int tb376fcTddiExitSleep(
    Tb376fcTddiLpwgState *st,
    const Tb376fcTddiHwOps *ops,
    bool dcsWasAsleep,
    uint64_t nowMs) {
    (void)nowMs;
    if (!st || !ops) {
        return TB376FC_TDDI_ERR_PARAM;
    }
    if (st->mode == TB376FC_TDDI_LPWG_MODE_OFF) {
        return TB376FC_TDDI_ERR_DISABLED;
    }
    if (st->state == TB376FC_TDDI_STATE_ACTIVE) {
        return TB376FC_TDDI_OK;
    }
    int rc = tb376fcTddiValidateRailOp(st, TB376FC_TDDI_OP_EXIT_SLEEP);
    if (rc != TB376FC_TDDI_OK) {
        return rc;
    }

    const bool wasDeepSleep = (st->state == TB376FC_TDDI_STATE_DEEP_SLEEP);
    const bool usedDcs = dcsWasAsleep || (st->sawDcsAsleep != 0U);
    const bool hadPostResetFw = (st->postResetFwLoaded != 0U);
    const bool hadPostResetDeferred = (st->postResetDeferredReload != 0U);
    st->postResetFwLoaded = 0U;
    st->postResetFwState = 0U;
    st->postResetDeferredReload = 0U;
    st->state = TB376FC_TDDI_STATE_WAKING;

    if (ops->tlmmWrite32) {
        (void)tb376fcTddiDisarmGpio176Wake(st, ops);
    }

    bool ready = false;
    uint8_t method = TB376FC_TDDI_RESUME_BEST_EFFORT;

    /* Fast path (if an explicit caller already loaded FW in Step 2.5c):
     * Match stock nvt_touch.ko nvt_panel_notifier_callback @ 0x5d70 -> nvt_check_fw_reset_state(0xA1):
     * poll 0x130960 every 5 ms up to 200 ms (40 x 5 ms) strictly for NORMAL_RUN [0xA1..0xAF]!
     * NEVER accept wedged 0xA0 (INIT) — live D3A proved FW stuck at 0xA0 rejects 7B/01, 7B/04/02,
     * and 7D/01 indefinitely. If 0x130960 fails to reach [0xA1..0xAF], skip destructive 0x55 and
     * fall straight to Step 4 SPI FW reload! */
    if (hadPostResetFw) {
        st->lastResetState = 0U;
        if (tb376fcTddiPollResetCompleteInterval(st, ops, TB376FC_TDDI_RESET_STATE_REK,
                                                 TB376FC_TDDI_REK_POLL_MAX,
                                                 TB376FC_TDDI_REK_POLL_MS)) {
            ready = true;
            method = TB376FC_TDDI_RESUME_DCS_RESET_OK;
            st->postResetSkipReloadCount++;
        }
    }

    /* Step 1 (non-post-reset path): If Display sent DCS 0x11/0x29 without Step 2.5b/2.5c reset+FW
     * download/deferral, check 0x130960 in [0xA0..0xAF] AND verify FW is executing via 0x130951 so
     * stale SRAM 0xA3 in Deep Sleep cannot fool us. */
    if (!ready && !hadPostResetFw && !hadPostResetDeferred && usedDcs) {
        if (tb376fcTddiPollResetComplete(st, ops, TB376FC_TDDI_RESET_STATE_INIT,
                                         TB376FC_TDDI_RESUME_POLL_MAX) &&
            tb376fcTddiVerifyFwAlive(ops, 6U)) {
            ready = true;
            method = TB376FC_TDDI_RESUME_DCS_RESET_OK;
        }
    }

    /* Step 2: Explicit Novatek normal-mode exit {0x50,0x00} + 20ms -> {0x51,0xBB} + 20ms (nvt_change_mode). */
    if (!ready && !hadPostResetFw && !hadPostResetDeferred && !wasDeepSleep && ops->spiWrite) {
        const uint8_t normVal = TB376FC_TDDI_CMD_NORMAL_MODE;
        const uint8_t exitVal = TB376FC_TDDI_SUB_MODE_EXIT;
        if (ops->spiWrite(ops->ctx, TB376FC_TDDI_HOST_CMD_ADDR, &normVal, 1U) == 0) {
            if (ops->sleepMs) ops->sleepMs(ops->ctx, TB376FC_TDDI_MODE_EXIT_DELAY_MS);
            (void)ops->spiWrite(ops->ctx, TB376FC_TDDI_SUB_CMD_ADDR, &exitVal, 1U);
            if (ops->sleepMs) ops->sleepMs(ops->ctx, TB376FC_TDDI_MODE_EXIT_DELAY_MS);
            if (tb376fcTddiPollResetComplete(st, ops, TB376FC_TDDI_RESET_STATE_INIT, 5U) &&
                tb376fcTddiVerifyFwAlive(ops, 5U)) {
                ready = true;
                method = TB376FC_TDDI_RESUME_MODE_EXIT_00;
            }
        }
    }

    /* Step 3: SPI-only SW reset (0x55 -> 0x1FB43E, ZERO GPIO 14/189 toggle, ZERO rail cut!). */
    if (!ready && !hadPostResetFw && !hadPostResetDeferred && ops->spiWrite) {
        const uint8_t swVal = TB376FC_TDDI_SWRST_SW_VAL;
        if (ops->spiWrite(ops->ctx, TB376FC_TDDI_SWRST_SIF_ADDR, &swVal, 1U) == 0) {
            if (ops->sleepMs) ops->sleepMs(ops->ctx, TB376FC_TDDI_SWRST_DELAY_MS);
            if (tb376fcTddiPollResetComplete(st, ops, TB376FC_TDDI_RESET_STATE_INIT, 15U) &&
                tb376fcTddiVerifyFwAlive(ops, 6U)) {
                ready = true;
                method = TB376FC_TDDI_RESUME_SW_RESET_55;
            }
        }
    }

    /* Step 4: SPI-only Bootloader Reset (0x69) + HW-CRC FW reload (SINGLE reload per wake when
     * deferred from Step 2.5c, executing strictly AFTER DCS 0x11/0x29 + DSI Video ON so NT36536
     * TCON/LHB is live; ZERO GPIO 14/189 toggle, ZERO VDDI/VEEN/VDDP rail cut!).
     * Immediately poll 0x130960 every 5 ms up to 200 ms for NORMAL_RUN [0xA1..0xAF] (exact stock
     * nvt_check_fw_reset_state(0xA1)) before returning so stylus host_cmd(resume) 7B/01+7B/04/02
     * always hit a live NT36536 main loop! */
    if (!ready && ops->reloadFirmware) {
        if (ops->reloadFirmware(ops->ctx) == 0) {
            ready = true;
            method = TB376FC_TDDI_RESUME_FW_RELOAD;
            if (hadPostResetDeferred) {
                st->postResetSkipReloadCount++;
            }
            if (ops->spiRead8) {
                st->lastResetState = 0U;
                (void)tb376fcTddiPollResetCompleteInterval(
                    st, ops, TB376FC_TDDI_RESET_STATE_REK,
                    TB376FC_TDDI_REK_POLL_MAX, TB376FC_TDDI_REK_POLL_MS);
            }
        }
    }

    if (!ready) {
        st->resumeFallbackCount++;
    }
    st->lastResumeMethod = method;
    st->sawDcsAsleep = 0U;
    st->state = TB376FC_TDDI_STATE_ACTIVE;
    st->wakeExitCount++;
    return ready ? TB376FC_TDDI_OK : TB376FC_TDDI_ERR_RESUME_TIMEOUT;
}

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_TDDI_LPWG_H */
