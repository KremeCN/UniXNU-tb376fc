/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / CSOT NT36536)
 * Tier-3A — NT36536 DCS 0x28/0x10 + INTF_1/2 Stop +
 * Dual-DSI / DSI_PHY0/1 ULPS + Display-Exclusive RPMh Release & Exact Reverse Wake.
 *
 * Binary-verified ground truth:
 *   - running.dts (qcom,mdss_dsi_csot_nt36536_144hz_vid):
 *       * qcom,mdss-dsi-off-command = 0x05 DCS 0x28 (16 ms) -> 0x05 DCS 0x10 (120 ms) (LP mode)
 *       * qcom,mdss-dsi-on-command tail = 0x05 DCS 0x11 (120 ms) -> 0x05 DCS 0x29 (20 ms) (LP mode)
 *       * mdss_dsi0@0x0ae94000, mdss_dsi1@0x0ae96000 (qcom,dsi-ctrl-hw-v2.9)
 *       * mdss_dsi_phy0@0x0ae95000, mdss_dsi_phy1@0x0ae97000 (qcom,dsi-phy-v5.2)
 *   - Stock TB376FC msm_drm.ko:
 *       * dsi_ctrl_hw_cmn_kickoff_fifo_command (0x14d058): FIFO CMD TX via +0x15c=0x00030006,
 *         +0x17c (4B embedded short pkt + 4B pad), +0x03c (EMBEDDED|LP), +0x04c=4, +0x090=1,
 *         poll +0x110 BIT(0) CMD_MODE_DMA_DONE (ZERO DMA buffer, ZERO SMMU CB2 dependency!)
 *       * dsi_ctrl_hw_cmn_ulps_request (0x14bedc) / ulps_exit (0x14bf64): +0x0ac, +0x0a8
 *       * dsi_phy_hw_v5_0_ulps_request (0x13f50c) / ulps_exit (0x13f6e8):
 *         +0x1b4 |= 0x4, +0x0a4 = 0x1f, 100 us, +0x214 = 0; reverse +0x214 restore,
 *         +0x0a8 = 0x1f, 1000 us, clear +0x0a4/+0x0a8, pulse +0x0ac = 0x1f -> 0, 100 us,
 *         toggle +0x01c resync FIFO 0 -> 1.
 *   - android16-120hz-dpu.json & cmd-db.txt:
 *       * DISP_CC_MDSS_MDP_CLK_SRC (0x0af08150/0x0af08154): 0x00100105 (600 MHz) <-> 0x00100001 (XO)
 *       * Display-exclusive RPMh release allowlist ONLY: mmcx.lvl (0x30080), MC0 (0x50000),
 *         SH0 (0x50004), MM0 (0x50028). NEVER release shared ldob2 (0x40500), ldob4 (0x40e00),
 *         mxc.lvl (0x300a0), vrm.mxc (0x43600), mx.lvl (0x30010), cx.lvl (0x30000), xo.lvl (0x300e0)!
 *
 * Touch<->Display Hook Contract:
 *   - Sleep: Backlight OFF -> tb376fc_touch_on_display_sleep() (DSI still active!) ->
 *            tb376fc_display_dcs_asleep = 1 -> DCS 0x28 (16ms) -> DCS 0x10 (120ms) ->
 *            INTF_1/2 stop -> [3A-2: DSI/PHY ULPS (tb376fc_display_dsi_ulps = 1) ->
 *            MDP_CLK->XO -> display-exclusive RPMh release]
 *   - Wake:  [3A-2: restore display RPMh + MDP_CLK=600MHz -> exit DSI_PHY0/1 + DSI0/1 ULPS
 *            (tb376fc_display_dsi_ulps = 0) STRICTLY BEFORE DCS!] ->
 *            DCS 0x11 (120ms) -> DCS 0x29 (20ms) -> INTF_1/2 start ->
 *            GC LUT + ProMotion restore -> Backlight ON ->
 *            tb376fc_display_dcs_asleep = 0 STRICTLY BEFORE tb376fc_touch_on_display_wake()!
 *
 * Freestanding C11 -pedantic & C++17 compatible, 0 FP/SIMD, 0 dynamic alloc, 0 WC-unsafe builtins.
 */
#ifndef TB376FC_DISP_ULPS_H
#define TB376FC_DISP_ULPS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Standby Tier-3A display ULPS stage decoding (tb376fc-a1-tier) */
enum {
    TB376FC_DISP_A1_STAGE_OFF = 0U,   /* tier <= 2: s2park=1 fallback */
    TB376FC_DISP_A1_STAGE_3A1 = 31U,  /* a1-tier == 31: DCS 0x28/0x10 + INTF_1/2 stop (no ULPS/RPMh drop) */
    TB376FC_DISP_A1_STAGE_3A2 = 32U   /* a1-tier == 32 or >= 3 (except 31): + DSI/PHY ULPS + MDP_CLK XO + RPMh release */
};

/* Display Tier-3A sleep state machine */
enum {
    TB376FC_DISP_ULPS_STATE_AWAKE         = 0U,
    TB376FC_DISP_ULPS_STATE_DCS_ASLEEP    = 1U, /* Stage 3A-1 asleep */
    TB376FC_DISP_ULPS_STATE_ULPS_RPMH_OFF = 2U  /* Stage 3A-2 asleep */
};

/* Return codes */
enum {
    TB376FC_DISP_ULPS_OK                 = 0,
    TB376FC_DISP_ULPS_ERR_PARAM          = -1,
    TB376FC_DISP_ULPS_ERR_FORBIDDEN_PA   = -2,
    TB376FC_DISP_ULPS_ERR_FORBIDDEN_RAIL = -3,
    TB376FC_DISP_ULPS_ERR_BAD_ORDER      = -4,
    TB376FC_DISP_ULPS_ERR_DSI_DISABLED   = -5,
    TB376FC_DISP_ULPS_ERR_DCS_TIMEOUT    = -6,
    TB376FC_DISP_ULPS_ERR_INTF_TIMEOUT   = -7,
    TB376FC_DISP_ULPS_ERR_ULPS_FAIL      = -8,
    TB376FC_DISP_ULPS_ERR_CLK_FAIL       = -9,
    TB376FC_DISP_ULPS_ERR_RPMH_FAIL      = -10
};

/* ============================================================================
 * Physical Address Constants & Hardware Safety Windows (SM8735P / TunaP)
 * ============================================================================ */
#define TB376FC_DISP_PA_CTL0                 UINT64_C(0x000000000ae16000)
#define TB376FC_DISP_PA_INTF1                UINT64_C(0x000000000ae36000)
#define TB376FC_DISP_PA_INTF2                UINT64_C(0x000000000ae37000)
#define TB376FC_DISP_PA_DSI0                 UINT64_C(0x000000000ae94000)
#define TB376FC_DISP_PA_DSI_PHY0             UINT64_C(0x000000000ae95000)
#define TB376FC_DISP_PA_DSI1                 UINT64_C(0x000000000ae96000)
#define TB376FC_DISP_PA_DSI_PHY1             UINT64_C(0x000000000ae97000)
#define TB376FC_DISP_PA_DISP_CC              UINT64_C(0x000000000af00000)
#define TB376FC_DISP_PA_GPIO14_RESET         UINT64_C(0x000000000f10e000) /* WAKE-ONLY NT36536 RESET (pinctrl-tuna tuna_groups[14]) */
#define TB376FC_DISP_PA_APPS_RSC_DRV2        UINT64_C(0x0000000017a20000)

/* Wake-only GPIO 14 TLMM register offsets & bitfields (pinctrl-tuna.ko) */
#define TB376FC_DISP_TLMM_REG_CFG            UINT32_C(0x0000)
#define TB376FC_DISP_TLMM_REG_IN_OUT         UINT32_C(0x0004)
#define TB376FC_DISP_TLMM_CFG_FUNC_MASK      UINT32_C(0x0000003c)
#define TB376FC_DISP_TLMM_CFG_OE_BIT         (UINT32_C(1) << 9)
#define TB376FC_DISP_TLMM_IO_OUT_BIT         (UINT32_C(1) << 1)

/* Strictly forbidden physical windows — NEVER map or touch! */
#define TB376FC_DISP_FORBIDDEN_TLMM_BEGIN    UINT64_C(0x000000000f000000)
#define TB376FC_DISP_FORBIDDEN_TLMM_GAP_END  UINT64_C(0x000000000f100000)
#define TB376FC_DISP_FORBIDDEN_TLMM_ALL_END  UINT64_C(0x000000000f200000)
#define TB376FC_DISP_FORBIDDEN_RDUMP_BEGIN   UINT64_C(0x00000000fc800000)
#define TB376FC_DISP_FORBIDDEN_RDUMP_END     UINT64_C(0x00000000fd000000)
#define TB376FC_DISP_FORBIDDEN_SPLASH_END    UINT64_C(0x00000000ff400000)
#define TB376FC_DISP_FORBIDDEN_HIGH_BEGIN    UINT64_C(0x00000009f4110000)
#define TB376FC_DISP_FORBIDDEN_HIGH_END      UINT64_C(0x0000000a00000000)

/* ============================================================================
 * DSI Controller v2.9 (0x0ae94000 / 0x0ae96000) Offsets & Bitfields
 * ============================================================================ */
#define TB376FC_DSI_REG_CTRL                 UINT32_C(0x0004)
#define TB376FC_DSI_REG_STATUS               UINT32_C(0x0008)
#define TB376FC_DSI_REG_CMD_DMA_CTRL         UINT32_C(0x003c)
#define TB376FC_DSI_REG_DMA_CMD_LEN          UINT32_C(0x004c)
#define TB376FC_DSI_REG_TRIG_CTRL            UINT32_C(0x0084)
#define TB376FC_DSI_REG_CMD_DMA_SW_TRIG      UINT32_C(0x0090)
#define TB376FC_DSI_REG_LANE_STATUS          UINT32_C(0x00a8)
#define TB376FC_DSI_REG_LANE_CTRL            UINT32_C(0x00ac)
#define TB376FC_DSI_REG_INT_CTRL             UINT32_C(0x0110)
#define TB376FC_DSI_REG_SOFT_RESET           UINT32_C(0x0118)
#define TB376FC_DSI_REG_CLK_CTRL             UINT32_C(0x011c)
#define TB376FC_DSI_CLK_CTRL_RESET_OR_VAL    UINT32_C(0x00200b3f)
#define TB376FC_DSI_REG_TPG_MAIN_CTRL        UINT32_C(0x015c)
#define TB376FC_DSI_REG_TPG_CMD_FIFO         UINT32_C(0x017c)
#define TB376FC_DSI_REG_CMD_FIFO_RESET       UINT32_C(0x01ec)
#define TB376FC_DSI_REG_CMD_DMA_CTRL2        UINT32_C(0x0390)

#define TB376FC_DSI_CTRL_EN                  (UINT32_C(1) << 0)
#define TB376FC_DSI_CTRL_VID_MODE_EN         (UINT32_C(1) << 1)
#define TB376FC_DSI_CTRL_CMD_MODE_EN         (UINT32_C(1) << 2)
#define TB376FC_DSI_STATUS_CMD_BUSY_MASK     UINT32_C(0x00000003)
#define TB376FC_DSI_STATUS_VID_BUSY_BIT      (UINT32_C(1) << 3)
#define TB376FC_DSI_DMA_CTRL_LP_MODE         (UINT32_C(1) << 26)
#define TB376FC_DSI_DMA_CTRL_EMBEDDED        (UINT32_C(1) << 28)
#define TB376FC_DSI_DMA_CTRL_BCAST_MASTER    (UINT32_C(1) << 30)
#define TB376FC_DSI_DMA_CTRL_BCAST_EN        (UINT32_C(1) << 31)
#define TB376FC_DSI_DMA_CTRL_KEEP_MASK       UINT32_C(0x2bffffff)
#define TB376FC_DSI_DMA_CTRL2_NON_EMBEDDED   (UINT32_C(1) << 1)
#define TB376FC_DSI_TRIG_CTRL_SW_KEEP_MASK   UINT32_C(0xfff0fff0)
#define TB376FC_DSI_TRIG_CTRL_SW_VAL         UINT32_C(0x00000004)
#define TB376FC_DSI_CLK_CTRL_ACTIVE_VAL      UINT32_C(0x0000023f)
#define TB376FC_DSI_INT_CMD_DMA_DONE         (UINT32_C(1) << 0)
#define TB376FC_DSI_INT_PRESERVE_MASK        UINT32_C(0xeeffffff)
#define TB376FC_DSI_TPG_FIFO_TX_VAL          UINT32_C(0x00030006)
#define TB376FC_DSI_TPG_IDLE_VAL             UINT32_C(0x00000004)
#define TB376FC_DSI_LANE_ALL_MASK            UINT32_C(0x0000001f) /* D0..D3 + CLK */
#define TB376FC_DSI_LANE_STATUS_ULPS_MASK    UINT32_C(0x00001f00) /* 0 when all 5 lanes in ULPS */
#define TB376FC_DSI_LANE_CTRL_CLK_HS_FORCE   UINT32_C(0x01000000)

/* ============================================================================
 * DSI PHY v5.2 (0x0ae95000 / 0x0ae97000) Offsets & Bitfields
 * ============================================================================ */
#define TB376FC_PHY_REG_RBUF_CTRL            UINT32_C(0x001c)
#define TB376FC_PHY_REG_LANE_CTRL1           UINT32_C(0x00a4) /* ULPS_REQ */
#define TB376FC_PHY_REG_LANE_CTRL2           UINT32_C(0x00a8) /* ULPS_EXIT */
#define TB376FC_PHY_REG_LANE_CTRL3           UINT32_C(0x00ac) /* ULPS_CLEAR */
#define TB376FC_PHY_REG_LANE_STATUS0         UINT32_C(0x0148)
#define TB376FC_PHY_REG_CMN_CTRL2            UINT32_C(0x01b4)
#define TB376FC_PHY_REG_LN0_CFG1             UINT32_C(0x0214)

#define TB376FC_PHY_CMN_CTRL2_ULPS_CLAMP     UINT32_C(0x00000004)
#define TB376FC_PHY_ULPS_ALL_LANES           UINT32_C(0x0000001f)

/* ============================================================================
 * INTF_1/2, CTL_0 & DISP_CC_MDSS_MDP_CLK_SRC Offsets
 * ============================================================================ */
#define TB376FC_INTF_REG_TIMING_EN           UINT32_C(0x0000)
#define TB376FC_INTF_REG_FRAME_COUNT         UINT32_C(0x00ac)
#define TB376FC_INTF_REG_STATUS              UINT32_C(0x026c)
#define TB376FC_CTL0_REG_FLUSH               UINT32_C(0x0018)
#define TB376FC_CTL0_REG_INTF_FLUSH          UINT32_C(0x0110)
#define TB376FC_CTL0_INTF12_MASK             UINT32_C(0x00000006)
#define TB376FC_CTL0_ACTIVE_FLUSH_MASK       UINT32_C(0x80000003) /* VIG0|VIG1|ACTIVE_CTL_FLUSH */

#define TB376FC_DISPCC_REG_MDP_CBCR          UINT32_C(0x8010)
#define TB376FC_DISPCC_REG_MDP_CMD_RCGR      UINT32_C(0x8150)
#define TB376FC_DISPCC_REG_MDP_CFG_RCGR      UINT32_C(0x8154)
#define TB376FC_DISPCC_RCG_UPDATE_BIT        UINT32_C(0x00000001)
#define TB376FC_DISPCC_RCG_SRC_DIV_MASK      UINT32_C(0x0000371f)
#define TB376FC_DISPCC_MDP_CFG_600MHZ_VAL    UINT32_C(0x00100105)
#define TB376FC_DISPCC_MDP_CFG_XO_VAL        UINT32_C(0x00100001)
#define TB376FC_DISPCC_MDP_SRC_DIV_600MHZ    UINT32_C(0x00000105)
#define TB376FC_DISPCC_MDP_SRC_DIV_XO        UINT32_C(0x00000001)

/* ============================================================================
 * NT36536 MIPI DCS Commands & Verified Delays (running.dts:29809)
 * ============================================================================ */
#define TB376FC_MIPI_DT_DCS_SHORT_0          UINT8_C(0x05)
#define TB376FC_MIPI_DT_PPS                  UINT8_C(0x0a)
#define TB376FC_MIPI_DT_DCS_SHORT_1          UINT8_C(0x15)
#define TB376FC_MIPI_DT_DCS_LONG             UINT8_C(0x39)
#define TB376FC_MIPI_DCS_SLEEP_IN            UINT8_C(0x10)
#define TB376FC_MIPI_DCS_SLEEP_OUT           UINT8_C(0x11)
#define TB376FC_MIPI_DCS_DISPLAY_OFF         UINT8_C(0x28)
#define TB376FC_MIPI_DCS_DISPLAY_ON          UINT8_C(0x29)
#define TB376FC_DSI_QCOM_EMBED_LONG_FLAG     UINT8_C(0x40)
#define TB376FC_DSI_QCOM_EMBED_LAST_FLAG     UINT8_C(0x80)

#define TB376FC_NT36536_DELAY_DISP_OFF_MS    UINT32_C(16)
#define TB376FC_NT36536_DELAY_SLEEP_IN_MS    UINT32_C(120)
#define TB376FC_NT36536_DELAY_SLEEP_OUT_MS   UINT32_C(120)
#define TB376FC_NT36536_DELAY_DISP_ON_MS     UINT32_C(20)
#define TB376FC_DSI_ULPS_ENTER_US            UINT32_C(100)
#define TB376FC_DSI_ULPS_EXIT_WAKEUP_US      UINT32_C(1000)
#define TB376FC_DSI_ULPS_EXIT_SETTLE_US      UINT32_C(100)

/* ============================================================================
 * SM8735P cmd-db RPMh Addresses: Display-Exclusive Allowlist vs Shared Forbidden
 * ============================================================================ */
/* ALLOWED display-exclusive release set */
#define TB376FC_DISP_RPMH_MMCX_LVL           UINT32_C(0x00030080)
#define TB376FC_DISP_RPMH_MMCX_MIN_SVS       UINT32_C(1)          /* Lowest powered corner: preserves DSI0/1 + PHY0/1 regs! */
#define TB376FC_DISP_RPMH_BCM_MC0            UINT32_C(0x00050000)
#define TB376FC_DISP_RPMH_BCM_SH0            UINT32_C(0x00050004)
#define TB376FC_DISP_RPMH_BCM_MM0            UINT32_C(0x00050028)
#define TB376FC_DISP_RPMH_BCM_ZERO_COMMIT    UINT32_C(0x40000000) /* Legacy: VALID=0 wedges SM8735P keepalive MC0/SH0 TCS! */
#define TB376FC_DISP_RPMH_BCM_FLOOR_COMMIT   UINT32_C(0x60004001) /* COMMIT=1, VALID=1, X=1, Y=1: lowest keepalive OPP! */

/* FORBIDDEN shared rails — NEVER release from Display! */
#define TB376FC_DISP_RPMH_FORBIDDEN_CX_LVL   UINT32_C(0x00030000)
#define TB376FC_DISP_RPMH_FORBIDDEN_MX_LVL   UINT32_C(0x00030010)
#define TB376FC_DISP_RPMH_FORBIDDEN_MXC_LVL  UINT32_C(0x000300a0)
#define TB376FC_DISP_RPMH_FORBIDDEN_XO_LVL   UINT32_C(0x000300e0)
#define TB376FC_DISP_RPMH_FORBIDDEN_LDOB2    UINT32_C(0x00040500)
#define TB376FC_DISP_RPMH_FORBIDDEN_LDOB4    UINT32_C(0x00040e00)
#define TB376FC_DISP_RPMH_FORBIDDEN_VRM_MXC  UINT32_C(0x00043600)

typedef struct Tb376fcDispUlpsHwOps {
    void     *ctx;
    uint32_t (*rdDsi)(void *ctx, uint32_t idx, uint32_t off);
    void     (*wrDsi)(void *ctx, uint32_t idx, uint32_t off, uint32_t val);
    uint32_t (*rdPhy)(void *ctx, uint32_t idx, uint32_t off);
    void     (*wrPhy)(void *ctx, uint32_t idx, uint32_t off, uint32_t val);
    uint32_t (*rdIntf)(void *ctx, uint32_t idx, uint32_t off);
    void     (*wrIntf)(void *ctx, uint32_t idx, uint32_t off, uint32_t val);
    uint32_t (*rdCtl0)(void *ctx, uint32_t off);
    void     (*wrCtl0)(void *ctx, uint32_t off, uint32_t val);
    uint32_t (*rdDispCc)(void *ctx, uint32_t off);
    void     (*wrDispCc)(void *ctx, uint32_t off, uint32_t val);
    uint32_t (*rdResetGpio)(void *ctx, uint32_t off);
    void     (*wrResetGpio)(void *ctx, uint32_t off, uint32_t val);
    int      (*rpmhSendCmd)(void *ctx, uint32_t addr, uint32_t data, bool wait);
    int      (*rpmhRestoreFloor)(void *ctx);
    void     (*setBacklight)(void *ctx, uint32_t on);
    void     (*touchOnSleep)(void *ctx);
    void     (*touchPreReset)(void *ctx);
    void     (*touchPostResetFwLoad)(void *ctx);
    void     (*touchOnWake)(void *ctx);
    void     (*setDcsAsleep)(void *ctx, uint32_t val);
    void     (*setDsiUlps)(void *ctx, uint32_t val);
    void     (*restoreGcAndPromotion)(void *ctx);
    void     (*dsbSt)(void *ctx);
    void     (*dsbSy)(void *ctx);
    void     (*delayUs)(void *ctx, uint32_t us);
    void     (*sleepMs)(void *ctx, uint32_t ms);
    uint32_t (*irqDisable)(void *ctx);
    void     (*irqRestore)(void *ctx, uint32_t token);
} Tb376fcDispUlpsHwOps;

typedef struct Tb376fcDispUlpsState {
    uint32_t stage;              /* TB376FC_DISP_A1_STAGE_* */
    uint32_t state;              /* TB376FC_DISP_ULPS_STATE_* */
    uint32_t dcsAsleep;          /* Mirrors tb376fc_display_dcs_asleep (0/1) */
    uint32_t dsiUlps;            /* Mirrors tb376fc_display_dsi_ulps (0/1) */
    uint32_t intfStopped;        /* 1 when INTF_1/2 timing engine stopped */
    uint32_t mdpClkParked;       /* 1 when DISP_CC_MDSS_MDP_CLK_SRC switched to XO */
    uint32_t rpmhReleased;       /* 1 when display-exclusive RPMh votes released */
    uint32_t savedDsiCtrl[2];    /* Saved DSI0/1 +0x004 (clean video-mode bits, CMD_MODE_EN=0) */
    uint32_t savedIntf2TimingEn; /* Saved INTF2 +0x000 (0 on stock SM8735P Split-Display) */
    uint32_t savedPhyLn0Cfg[2];  /* Saved DSI_PHY0/1 +0x214 */
    uint32_t savedMdpCfgRcgr;    /* Saved DISP_CC +0x8154 */
    uint32_t dcsSleeps;
    uint32_t dcsWakes;
    uint32_t ulpsEntries;
    uint32_t ulpsExits;
    uint32_t rpmhReleases;
    uint32_t rpmhRestores;
    uint32_t errors;
    uint32_t forbiddenRejects;
    uint32_t orderViolations;
    uint32_t lastFailStep;
    uint32_t lastFailDoneMask;
    uint32_t lastFailDsi0St;
    uint32_t lastFailDsi1St;
    uint32_t lastFailDsi0Int;
    uint32_t lastFailDsi1Int;
} Tb376fcDispUlpsState;

static inline void tb376fc_disp_ulps_zero_bytes(void *dst, size_t len) {
    if (!dst || len == 0U) {
        return;
    }
    volatile uint8_t *p = (volatile uint8_t *)dst;
    for (size_t i = 0U; i < len; ++i) {
        p[i] = 0U;
    }
}

static inline uint32_t tb376fc_disp_a1_resolve_stage(
    bool hasTierArg,
    uint32_t tierArg,
    bool hasKillArg,
    uint32_t killArg) {
    if (hasKillArg && killArg == 0U) {
        return TB376FC_DISP_A1_STAGE_OFF;
    }
    if (!hasTierArg || tierArg <= 2U) {
        return TB376FC_DISP_A1_STAGE_OFF;
    }
    if (tierArg == TB376FC_DISP_A1_STAGE_3A1) {
        return TB376FC_DISP_A1_STAGE_3A1;
    }
    return TB376FC_DISP_A1_STAGE_3A2;
}

static inline void tb376fc_disp_ulps_init(Tb376fcDispUlpsState *st, uint32_t stage) {
    if (!st) {
        return;
    }
    tb376fc_disp_ulps_zero_bytes(st, sizeof(*st));
    if (stage == TB376FC_DISP_A1_STAGE_3A1 || stage == TB376FC_DISP_A1_STAGE_3A2) {
        st->stage = stage;
    } else {
        st->stage = TB376FC_DISP_A1_STAGE_OFF;
    }
    st->state = TB376FC_DISP_ULPS_STATE_AWAKE;
    st->savedMdpCfgRcgr = TB376FC_DISPCC_MDP_CFG_600MHZ_VAL;
}

/* Structural PA safety firewall: rejects disp_rdump, splash, TLMM, high-DRAM tail, wraparound. */
static inline bool tb376fc_disp_ulps_ranges_overlap(
    uint64_t pa,
    uint64_t len,
    uint64_t rBegin,
    uint64_t rEnd) {
    if (len == 0ULL) {
        return true;
    }
    if ((len - 1ULL) > (UINT64_MAX - pa)) {
        return true;
    }
    const uint64_t end = pa + len;
    return (pa < rEnd) && (end > rBegin);
}

static inline bool tb376fc_disp_ulps_is_forbidden_pa(uint64_t pa, uint64_t len) {
    if (len == 0ULL || (len - 1ULL) > (UINT64_MAX - pa)) {
        return true;
    }
    if (tb376fc_disp_ulps_ranges_overlap(pa, len, TB376FC_DISP_FORBIDDEN_RDUMP_BEGIN, TB376FC_DISP_FORBIDDEN_SPLASH_END)) {
        return true;
    }
    /* Strict TLMM allowlist: ONLY exact 4KB page of GPIO 14 (NT36536 wake-only RESET) is allowed;
     * forbidden TLMM gap [0x0f000000,0x0f100000) and ALL other GPIOs (VDDI/VEEN/VDDP/BL_EN/TP_RST) remain blocked! */
    if (tb376fc_disp_ulps_ranges_overlap(pa, len, TB376FC_DISP_FORBIDDEN_TLMM_BEGIN, TB376FC_DISP_FORBIDDEN_TLMM_ALL_END)) {
        if (!(pa == TB376FC_DISP_PA_GPIO14_RESET && len == UINT64_C(0x1000))) {
            return true;
        }
    }
    if (tb376fc_disp_ulps_ranges_overlap(pa, len, TB376FC_DISP_FORBIDDEN_HIGH_BEGIN, TB376FC_DISP_FORBIDDEN_HIGH_END)) {
        return true;
    }
    return false;
}

/* Strict RPMh release allowlist: ONLY display-exclusive mmcx.lvl / MC0 / SH0 / MM0 may be released! */
static inline bool tb376fc_disp_ulps_is_allowed_release_rpmh(uint32_t addr) {
    switch (addr) {
        case TB376FC_DISP_RPMH_MMCX_LVL:
        case TB376FC_DISP_RPMH_BCM_MC0:
        case TB376FC_DISP_RPMH_BCM_SH0:
        case TB376FC_DISP_RPMH_BCM_MM0:
            return true;
        default:
            return false;
    }
}

static inline int tb376fc_disp_ulps_rpmh_send_release(
    Tb376fcDispUlpsState *st,
    const Tb376fcDispUlpsHwOps *ops,
    uint32_t addr,
    uint32_t data,
    bool wait) {
    if (!tb376fc_disp_ulps_is_allowed_release_rpmh(addr)) {
        if (st) {
            st->forbiddenRejects += 1U;
        }
        return TB376FC_DISP_ULPS_ERR_FORBIDDEN_RAIL;
    }
    if (!ops || !ops->rpmhSendCmd) {
        return TB376FC_DISP_ULPS_ERR_PARAM;
    }
    return (ops->rpmhSendCmd(ops->ctx, addr, data, wait) == 0)
               ? TB376FC_DISP_ULPS_OK
               : TB376FC_DISP_ULPS_ERR_RPMH_FAIL;
}

/* Encode 4-byte Qualcomm dsi-ctrl-hw-v2.9 embedded DCS Short Write (0-param) word */
static inline uint32_t tb376fc_disp_ulps_encode_dcs_short0_word(uint8_t dcsCmd) {
    return (uint32_t)dcsCmd |
           ((uint32_t)TB376FC_MIPI_DT_DCS_SHORT_0 << 16) |
           ((uint32_t)TB376FC_DSI_QCOM_EMBED_LAST_FLAG << 24);
}

/*
 * Exact stock running.dts:29812 qcom,mdss_dsi_csot_nt36536_144hz_vid timing@0
 * qcom,mdss-dsi-on-command (417 bytes, 42 commands: vendor pages FF 20/26/23/E0/F0/27/25/10,
 * porch 3B, DSC 90/91/92, B2/B3, ending in 0x05 DCS 0x11 [120 ms] -> 0x05 DCS 0x29 [20 ms]).
 * Format per command: [dt, last, vc, ack, wait_ms, len_hi, len_lo, payload[len]].
 */
static const uint8_t kTb376fcNt36536OnCmdStream[417] = {
    0x15,0x01,0x00,0x00,0x00,0x00,0x02,0xff,0x20,
    0x15,0x01,0x00,0x00,0x00,0x00,0x02,0xfb,0x01,
    0x15,0x01,0x00,0x00,0x00,0x00,0x02,0x78,0xd3,
    0x15,0x01,0x00,0x00,0x00,0x00,0x02,0xff,0x26,
    0x15,0x01,0x00,0x00,0x00,0x00,0x02,0xfb,0x01,
    0x15,0x01,0x00,0x00,0x00,0x00,0x02,0x93,0xf4,
    0x15,0x01,0x00,0x00,0x00,0x00,0x02,0x94,0xee,
    0x39,0x01,0x00,0x00,0x00,0x00,0x05,0x9a,0x26,0x4c,0x26,0x26,
    0x39,0x01,0x00,0x00,0x00,0x00,0x05,0x9b,0x0f,0x0f,0x0f,0x0f,
    0x39,0x01,0x00,0x00,0x00,0x00,0x05,0x9c,0xad,0x2c,0xad,0xad,
    0x39,0x01,0x00,0x00,0x00,0x00,0x05,0x9d,0x10,0x0f,0x10,0x10,
    0x39,0x01,0x00,0x00,0x00,0x00,0x05,0x9e,0x19,0x98,0x19,0x19,
    0x15,0x01,0x00,0x00,0x00,0x00,0x02,0xff,0x23,
    0x15,0x01,0x00,0x00,0x00,0x00,0x02,0xfb,0x01,
    0x15,0x01,0x00,0x00,0x00,0x00,0x02,0x89,0xa4,
    0x15,0x01,0x00,0x00,0x00,0x00,0x02,0xff,0xe0,
    0x15,0x01,0x00,0x00,0x00,0x00,0x02,0xfb,0x01,
    0x15,0x01,0x00,0x00,0x00,0x00,0x02,0xbb,0x00,
    0x15,0x01,0x00,0x00,0x00,0x00,0x02,0xff,0xf0,
    0x15,0x01,0x00,0x00,0x00,0x00,0x02,0xfb,0x01,
    0x15,0x01,0x00,0x00,0x00,0x00,0x02,0xe6,0x02,
    0x15,0x01,0x00,0x00,0x00,0x00,0x02,0xff,0x27,
    0x15,0x01,0x00,0x00,0x00,0x00,0x02,0xfb,0x01,
    0x15,0x01,0x00,0x00,0x00,0x00,0x02,0xd0,0x33,
    0x15,0x01,0x00,0x00,0x00,0x00,0x02,0xd1,0x05,
    0x15,0x01,0x00,0x00,0x00,0x00,0x02,0xde,0x41,
    0x15,0x01,0x00,0x00,0x00,0x00,0x02,0xdf,0x00,
    0x15,0x01,0x00,0x00,0x00,0x00,0x02,0xff,0x25,
    0x15,0x01,0x00,0x00,0x00,0x00,0x02,0xfb,0x01,
    0x15,0x01,0x00,0x00,0x00,0x00,0x02,0x19,0x1f,
    0x15,0x01,0x00,0x00,0x00,0x00,0x02,0x1c,0x10,
    0x15,0x01,0x00,0x00,0x00,0x00,0x02,0xff,0x10,
    0x15,0x01,0x00,0x00,0x00,0x00,0x02,0xfb,0x01,
    0x39,0x01,0x00,0x00,0x00,0x00,0x0a,0x3b,0x03,0xe0,0x1a,0x04,0x04,0x00,0x80,0x36,0xa1,
    0x15,0x01,0x00,0x00,0x00,0x00,0x02,0x60,0x00,
    0x39,0x01,0x00,0x00,0x00,0x00,0x03,0x90,0x03,0x00,
    0x39,0x01,0x00,0x00,0x00,0x00,0x11,0x91,0xab,0xa8,0x00,0x1e,0xd2,0x00,0x00,0x00,0x03,0x68,0x00,0x0c,0x03,0x97,0x02,0x17,
    0x39,0x01,0x00,0x00,0x00,0x00,0x03,0x92,0x10,0xf0,
    0x39,0x01,0x00,0x00,0x00,0x00,0x03,0xb2,0x91,0x80,
    0x15,0x01,0x00,0x00,0x00,0x00,0x02,0xb3,0x40,
    0x05,0x01,0x00,0x00,0x78,0x00,0x01,0x11,
    0x05,0x01,0x00,0x00,0x14,0x00,0x01,0x29
};

/*
 * Exact 128-byte VESA DSC 1.2 Picture Parameter Set (MIPI DT = 0x0A) for CSOT NT36536
 * (3504x2190, 10-bpc, 8-bpp 3:1 DSC, slice 876x30, block_pred=1, convert_rgb=1).
 * Reconstructed bit-for-bit from live Android 16 DSC_0 encoder registers (0x0ae81130..0x0ae8119b)
 * and verified against stock msm_drm.ko sde_dsc_create_pps_buf_cmd (0x125b48) & DSI0 +0x04c = 0x84.
 */
static const uint8_t kTb376fcNt36536DscPps[128] = {
    0x12,0x00,0x00,0xab,0x30,0x80,0x08,0x8e,0x0d,0xb0,0x00,0x1e,0x03,0x6c,0x03,0x6c,
    0x02,0x00,0x02,0xdb,0x00,0x20,0x03,0x68,0x00,0x0c,0x00,0x0d,0x03,0x97,0x02,0x17,
    0x18,0x00,0x10,0xf0,0x07,0x10,0x20,0x00,0x06,0x0f,0x0f,0x33,0x0e,0x1c,0x2a,0x38,
    0x46,0x54,0x62,0x69,0x70,0x77,0x79,0x7b,0x7d,0x7e,0x02,0x02,0x22,0x00,0x2a,0x40,
    0x2a,0xbe,0x3a,0xfc,0x3a,0xfa,0x3a,0xf8,0x3b,0x38,0x3b,0x78,0x3b,0xb6,0x4b,0xb6,
    0x4b,0xf4,0x4b,0xf4,0x6c,0x34,0x84,0x74,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00
};

/*
 * Exact stock msm_drm.ko dsi_panel_power_on (0x174d08..0x174ee0) WAKE-ONLY GPIO 14 reset pulse:
 *   running.dts:29857 qcom,mdss-dsi-reset-sequence = <0 11 1 1 0 3 1 10> + 10 ms settle (0x174ed4).
 * HARD SAFETY INVARIANT: NEVER called on sleep (refuses if state == AWAKE)!
 * NEVER touches VDDI (GPIO 58), VEEN (GPIO 10), VDDP (GPIO 11), or TP_RST (GPIO 189).
 */
static inline void tb376fc_disp_ulps_pulse_gpio14_reset_wake_only(
    Tb376fcDispUlpsState *st,
    const Tb376fcDispUlpsHwOps *ops) {
    if (!st || !ops || !ops->rdResetGpio || !ops->wrResetGpio) {
        return;
    }
    if (st->state == TB376FC_DISP_ULPS_STATE_AWAKE) {
        st->orderViolations += 1U;
        return;
    }
    const uint32_t cfg = ops->rdResetGpio(ops->ctx, TB376FC_DISP_TLMM_REG_CFG);
    ops->wrResetGpio(ops->ctx, TB376FC_DISP_TLMM_REG_CFG,
                     (cfg & ~TB376FC_DISP_TLMM_CFG_FUNC_MASK) | TB376FC_DISP_TLMM_CFG_OE_BIT);
    if (ops->dsbSy) ops->dsbSy(ops->ctx);

    /* <0 11 1 1 0 3 1 10> + 10 ms post-reset settle before nvt_update_firmware_work */
    ops->wrResetGpio(ops->ctx, TB376FC_DISP_TLMM_REG_IN_OUT, 0U);
    if (ops->dsbSy) ops->dsbSy(ops->ctx);
    if (ops->sleepMs) ops->sleepMs(ops->ctx, 11U);

    ops->wrResetGpio(ops->ctx, TB376FC_DISP_TLMM_REG_IN_OUT, TB376FC_DISP_TLMM_IO_OUT_BIT);
    if (ops->dsbSy) ops->dsbSy(ops->ctx);
    if (ops->sleepMs) ops->sleepMs(ops->ctx, 1U);

    ops->wrResetGpio(ops->ctx, TB376FC_DISP_TLMM_REG_IN_OUT, 0U);
    if (ops->dsbSy) ops->dsbSy(ops->ctx);
    if (ops->sleepMs) ops->sleepMs(ops->ctx, 3U);

    ops->wrResetGpio(ops->ctx, TB376FC_DISP_TLMM_REG_IN_OUT, TB376FC_DISP_TLMM_IO_OUT_BIT);
    if (ops->dsbSy) ops->dsbSy(ops->ctx);
    if (ops->sleepMs) ops->sleepMs(ops->ctx, 10U);

    if (ops->sleepMs) ops->sleepMs(ops->ctx, 10U);
}

/* Exact stock msm_drm.ko dsi_ctrl_hw_cmn_soft_reset (0x14c160..0x14c21c) on DSI0 & DSI1 */
static inline void tb376fc_disp_ulps_dsi_soft_reset(const Tb376fcDispUlpsHwOps *ops) {
    if (!ops || !ops->rdDsi || !ops->wrDsi) {
        return;
    }
    uint32_t savedCtrl[2] = {0U, 0U};
    uint32_t savedClk[2]  = {0U, 0U};
    for (uint32_t dsiIdx = 0U; dsiIdx < 2U; ++dsiIdx) {
        savedCtrl[dsiIdx] = ops->rdDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_CTRL);
        ops->wrDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_CTRL, savedCtrl[dsiIdx] & ~UINT32_C(0x7));
    }
    if (ops->dsbSt) ops->dsbSt(ops->ctx);
    for (uint32_t dsiIdx = 0U; dsiIdx < 2U; ++dsiIdx) {
        savedClk[dsiIdx] = ops->rdDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_CLK_CTRL);
        ops->wrDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_CLK_CTRL, savedClk[dsiIdx] | TB376FC_DSI_CLK_CTRL_RESET_OR_VAL);
    }
    if (ops->dsbSt) ops->dsbSt(ops->ctx);
    for (uint32_t dsiIdx = 0U; dsiIdx < 2U; ++dsiIdx) {
        ops->wrDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_SOFT_RESET, 1U);
    }
    if (ops->dsbSy) ops->dsbSy(ops->ctx);
    if (ops->delayUs) ops->delayUs(ops->ctx, 10U);
    for (uint32_t dsiIdx = 0U; dsiIdx < 2U; ++dsiIdx) {
        ops->wrDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_SOFT_RESET, 0U);
    }
    if (ops->dsbSy) ops->dsbSy(ops->ctx);
    for (uint32_t dsiIdx = 0U; dsiIdx < 2U; ++dsiIdx) {
        ops->wrDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_CLK_CTRL, savedClk[dsiIdx]);
    }
    if (ops->dsbSt) ops->dsbSt(ops->ctx);
    for (uint32_t dsiIdx = 0U; dsiIdx < 2U; ++dsiIdx) {
        ops->wrDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_CTRL, savedCtrl[dsiIdx]);
    }
    if (ops->dsbSy) ops->dsbSy(ops->ctx);
}

/* Exact msm_drm.ko dsi_ctrl_hw_cmn_reset_cmd_fifo (0x14d1b0) + host_setup CLK_CTRL/TRIG_CTRL */
static inline void tb376fc_disp_ulps_prepare_cmd_fifo(const Tb376fcDispUlpsHwOps *ops) {
    if (!ops || !ops->rdDsi || !ops->wrDsi) {
        return;
    }
    for (uint32_t dsiIdx = 0U; dsiIdx < 2U; ++dsiIdx) {
        ops->wrDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_CLK_CTRL, TB376FC_DSI_CLK_CTRL_ACTIVE_VAL);
        const uint32_t trig = ops->rdDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_TRIG_CTRL);
        ops->wrDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_TRIG_CTRL,
                   (trig & TB376FC_DSI_TRIG_CTRL_SW_KEEP_MASK) | TB376FC_DSI_TRIG_CTRL_SW_VAL);
        ops->wrDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_TPG_MAIN_CTRL, 0U);
        ops->wrDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_CMD_FIFO_RESET, 1U);
    }
    if (ops->dsbSy) ops->dsbSy(ops->ctx);
    if (ops->delayUs) ops->delayUs(ops->ctx, 100U);
    for (uint32_t dsiIdx = 0U; dsiIdx < 2U; ++dsiIdx) {
        ops->wrDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_CMD_FIFO_RESET, 0U);
    }
    if (ops->dsbSy) ops->dsbSy(ops->ctx);
}

/*
 * Transmit one MIPI DSI command (0x05 short0 / 0x15 short1 / 0x39 long) in Dual-DSI
 * Broadcast LP CMD FIFO mode (verified byte-for-byte against stock msm_drm.ko
 * dsi_host_transfer_sub @ 0x15b4b0..0x15b634 & dsi_ctrl_hw_cmn_kickoff_fifo_command @ 0x14d058):
 *   - DSI1 (slave):  +0x03c = BROADCAST_EN | EMBEDDED | LP (0x94000000), armed FIRST via DSI1 +0x090 = 1
 *   - DSI0 (master): +0x03c = BROADCAST_EN | BROADCAST_MASTER | EMBEDDED | LP (0xd4000000), triggered SECOND via DSI0 +0x090 = 1
 *   - Clears +0x390 BIT(1) so FIFO runs in embedded mode; polls BOTH DSI0 & DSI1 DONE.
 */
static inline int tb376fc_disp_ulps_tx_dcs_broadcast(
    Tb376fcDispUlpsState *st,
    const Tb376fcDispUlpsHwOps *ops,
    uint8_t dt,
    const uint8_t *payload,
    uint32_t payloadLen,
    uint32_t waitMs) {
    if (!st || !ops || !ops->rdDsi || !ops->wrDsi || !payload || payloadLen == 0U || payloadLen > 128U) {
        return TB376FC_DISP_ULPS_ERR_PARAM;
    }
    /* Hard ordering invariant: NEVER transmit DCS while RPMh released, ULPS active, or MDP parked! */
    if (st->rpmhReleased != 0U || st->dsiUlps != 0U || st->mdpClkParked != 0U) {
        st->orderViolations += 1U;
        return TB376FC_DISP_ULPS_ERR_BAD_ORDER;
    }

    uint32_t words[34];
    uint32_t wordCount = 0U;
    uint32_t totalLen = 4U;

    if (dt == TB376FC_MIPI_DT_DCS_SHORT_0) {
        words[0] = tb376fc_disp_ulps_encode_dcs_short0_word(payload[0]);
        wordCount = 1U;
        totalLen = 4U;
    } else if (dt == TB376FC_MIPI_DT_DCS_SHORT_1 && payloadLen >= 2U) {
        words[0] = (uint32_t)payload[0] |
                   ((uint32_t)payload[1] << 8) |
                   ((uint32_t)TB376FC_MIPI_DT_DCS_SHORT_1 << 16) |
                   ((uint32_t)TB376FC_DSI_QCOM_EMBED_LAST_FLAG << 24);
        wordCount = 1U;
        totalLen = 4U;
    } else if (dt == TB376FC_MIPI_DT_DCS_LONG || dt == TB376FC_MIPI_DT_PPS) {
        const uint32_t paddedPayload = (payloadLen + 3U) & ~UINT32_C(3);
        const uint32_t payWords = paddedPayload >> 2;
        words[0] = (payloadLen & UINT32_C(0xff)) |
                   (((payloadLen >> 8) & UINT32_C(0xff)) << 8) |
                   ((uint32_t)dt << 16) |
                   ((uint32_t)(TB376FC_DSI_QCOM_EMBED_LAST_FLAG | TB376FC_DSI_QCOM_EMBED_LONG_FLAG) << 24);
        for (uint32_t w = 0U; w < payWords; ++w) {
            uint32_t v = 0U;
            for (uint32_t b = 0U; b < 4U; ++b) {
                const uint32_t idx = (w << 2) + b;
                const uint32_t byteVal = (idx < payloadLen) ? (uint32_t)payload[idx] : UINT32_C(0xff);
                v |= (byteVal << (b << 3));
            }
            words[1U + w] = v;
        }
        wordCount = 1U + payWords;
        totalLen = 4U + paddedPayload;
    } else {
        return TB376FC_DISP_ULPS_ERR_PARAM;
    }

    for (uint32_t dsiIdx = 0U; dsiIdx < 2U; ++dsiIdx) {
        const uint32_t origCtrl = ops->rdDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_CTRL);
        if ((origCtrl & TB376FC_DSI_CTRL_EN) == 0U) {
            return TB376FC_DISP_ULPS_ERR_DSI_DISABLED;
        }
        ops->wrDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_CLK_CTRL, TB376FC_DSI_CLK_CTRL_ACTIVE_VAL);
        const uint32_t trig = ops->rdDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_TRIG_CTRL);
        ops->wrDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_TRIG_CTRL,
                   (trig & TB376FC_DSI_TRIG_CTRL_SW_KEEP_MASK) | TB376FC_DSI_TRIG_CTRL_SW_VAL);
        bool idle = false;
        for (uint32_t i = 0U; i < 400U; ++i) {
            if ((ops->rdDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_STATUS) & TB376FC_DSI_STATUS_CMD_BUSY_MASK) == 0U) {
                idle = true;
                break;
            }
            if (ops->delayUs) ops->delayUs(ops->ctx, 25U);
        }
        if (!idle) {
            st->lastFailStep = 1U + dsiIdx;
            st->lastFailDoneMask = 0U;
            st->lastFailDsi0St = ops->rdDsi(ops->ctx, 0U, TB376FC_DSI_REG_STATUS);
            st->lastFailDsi1St = ops->rdDsi(ops->ctx, 1U, TB376FC_DSI_REG_STATUS);
            st->lastFailDsi0Int = ops->rdDsi(ops->ctx, 0U, TB376FC_DSI_REG_INT_CTRL);
            st->lastFailDsi1Int = ops->rdDsi(ops->ctx, 1U, TB376FC_DSI_REG_INT_CTRL);
            return TB376FC_DISP_ULPS_ERR_DCS_TIMEOUT;
        }
        if ((origCtrl & TB376FC_DSI_CTRL_CMD_MODE_EN) == 0U) {
            ops->wrDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_CTRL, origCtrl | TB376FC_DSI_CTRL_CMD_MODE_EN);
            if (ops->dsbSt) ops->dsbSt(ops->ctx);
        }
        const uint32_t intPre = ops->rdDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_INT_CTRL);
        ops->wrDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_INT_CTRL,
                   (intPre & TB376FC_DSI_INT_PRESERVE_MASK) | TB376FC_DSI_INT_CMD_DMA_DONE);
    }

    /* Load FIFOs & DMA_CTRL on BOTH DSI1 (slave) and DSI0 (master) before triggering */
    for (int s = 1; s >= 0; --s) {
        const uint32_t dsiIdx = (uint32_t)s;
        ops->wrDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_TPG_MAIN_CTRL, TB376FC_DSI_TPG_FIFO_TX_VAL);
        for (uint32_t w = 0U; w < wordCount; ++w) {
            ops->wrDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_TPG_CMD_FIFO, words[w]);
        }
        if ((totalLen & UINT32_C(4)) != 0U) {
            ops->wrDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_TPG_CMD_FIFO, 0U); /* 8-byte FIFO alignment pad */
        }
        const uint32_t dmaCtrlPre = ops->rdDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_CMD_DMA_CTRL);
        uint32_t dmaCtrlVal = (dmaCtrlPre & TB376FC_DSI_DMA_CTRL_KEEP_MASK) |
                              TB376FC_DSI_DMA_CTRL_BCAST_EN |
                              TB376FC_DSI_DMA_CTRL_EMBEDDED |
                              TB376FC_DSI_DMA_CTRL_LP_MODE;
        if (dsiIdx == 0U) {
            dmaCtrlVal |= TB376FC_DSI_DMA_CTRL_BCAST_MASTER;
        }
        ops->wrDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_CMD_DMA_CTRL, dmaCtrlVal);
        const uint32_t dmaCtrl2 = ops->rdDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_CMD_DMA_CTRL2);
        ops->wrDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_CMD_DMA_CTRL2, dmaCtrl2 & ~TB376FC_DSI_DMA_CTRL2_NON_EMBEDDED);
        ops->wrDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_DMA_CMD_LEN, totalLen);
        if (ops->dsbSt) ops->dsbSt(ops->ctx);
    }

    /* Exact msm_drm.ko dsi_host_transfer_sub (0x15b61c -> 0x15b634):
     *   1. Arm broadcast slave DSI1 (+0x090 = 1) so DSI1 waits for DSI0's hardware broadcast strobe!
     *   2. Trigger broadcast master DSI0 (+0x090 = 1) to fire BOTH DSI0 and DSI1 in lockstep! */
    ops->wrDsi(ops->ctx, 1U, TB376FC_DSI_REG_CMD_DMA_SW_TRIG, 1U);
    if (ops->dsbSy) ops->dsbSy(ops->ctx);
    ops->wrDsi(ops->ctx, 0U, TB376FC_DSI_REG_CMD_DMA_SW_TRIG, 1U);
    if (ops->dsbSy) ops->dsbSy(ops->ctx);

    /* Poll CMD_MODE_DMA_DONE and CMD_BUSY == 0 on BOTH DSI0 and DSI1 */
    bool done0 = false;
    bool done1 = false;
    for (uint32_t i = 0U; i < 2000U; ++i) {
        if (!done0) {
            const uint32_t intSt = ops->rdDsi(ops->ctx, 0U, TB376FC_DSI_REG_INT_CTRL);
            const uint32_t stReg = ops->rdDsi(ops->ctx, 0U, TB376FC_DSI_REG_STATUS);
            if ((intSt & TB376FC_DSI_INT_CMD_DMA_DONE) != 0U &&
                (stReg & TB376FC_DSI_STATUS_CMD_BUSY_MASK) == 0U) {
                done0 = true;
            }
        }
        if (!done1) {
            const uint32_t intSt = ops->rdDsi(ops->ctx, 1U, TB376FC_DSI_REG_INT_CTRL);
            const uint32_t stReg = ops->rdDsi(ops->ctx, 1U, TB376FC_DSI_REG_STATUS);
            if ((intSt & TB376FC_DSI_INT_CMD_DMA_DONE) != 0U &&
                (stReg & TB376FC_DSI_STATUS_CMD_BUSY_MASK) == 0U) {
                done1 = true;
            }
        }
        if (done0 && done1) {
            break;
        }
        if (ops->delayUs) ops->delayUs(ops->ctx, 25U);
    }

    if (!done0 || !done1) {
        st->lastFailStep = 3U;
        st->lastFailDoneMask = (done0 ? 1U : 0U) | (done1 ? 2U : 0U);
        st->lastFailDsi0St = ops->rdDsi(ops->ctx, 0U, TB376FC_DSI_REG_STATUS);
        st->lastFailDsi1St = ops->rdDsi(ops->ctx, 1U, TB376FC_DSI_REG_STATUS);
        st->lastFailDsi0Int = ops->rdDsi(ops->ctx, 0U, TB376FC_DSI_REG_INT_CTRL);
        st->lastFailDsi1Int = ops->rdDsi(ops->ctx, 1U, TB376FC_DSI_REG_INT_CTRL);
    }

    for (uint32_t dsiIdx = 0U; dsiIdx < 2U; ++dsiIdx) {
        const uint32_t intPost = ops->rdDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_INT_CTRL);
        ops->wrDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_INT_CTRL,
                   (intPost & TB376FC_DSI_INT_PRESERVE_MASK) | TB376FC_DSI_INT_CMD_DMA_DONE);
        ops->wrDsi(ops->ctx, dsiIdx, TB376FC_DSI_REG_TPG_MAIN_CTRL, TB376FC_DSI_TPG_IDLE_VAL);
    }
    if (ops->dsbSt) ops->dsbSt(ops->ctx);

    if (waitMs > 0U && ops->sleepMs) {
        ops->sleepMs(ops->ctx, waitMs);
    }
    return (done0 && done1) ? TB376FC_DISP_ULPS_OK : TB376FC_DISP_ULPS_ERR_DCS_TIMEOUT;
}

static inline int tb376fc_disp_ulps_tx_dcs_short0_dual(
    Tb376fcDispUlpsState *st,
    const Tb376fcDispUlpsHwOps *ops,
    uint8_t dcsCmd,
    uint32_t waitMs) {
    return tb376fc_disp_ulps_tx_dcs_broadcast(st, ops, TB376FC_MIPI_DT_DCS_SHORT_0, &dcsCmd, 1U, waitMs);
}

/* Transmit full 42-command CSOT NT36536 on-command table (ending in 0x11 [120ms] -> 0x29 [20ms]) */
static inline int tb376fc_disp_ulps_tx_nt36536_on_cmds(
    Tb376fcDispUlpsState *st,
    const Tb376fcDispUlpsHwOps *ops) {
    size_t pos = 0U;
    const size_t total = sizeof(kTb376fcNt36536OnCmdStream);
    while (pos + 7U <= total) {
        const uint8_t dt = kTb376fcNt36536OnCmdStream[pos + 0U];
        const uint32_t waitMs = (uint32_t)kTb376fcNt36536OnCmdStream[pos + 4U];
        const uint32_t dlen = ((uint32_t)kTb376fcNt36536OnCmdStream[pos + 5U] << 8) |
                              (uint32_t)kTb376fcNt36536OnCmdStream[pos + 6U];
        pos += 7U;
        if (dlen == 0U || pos + dlen > total) {
            return TB376FC_DISP_ULPS_ERR_PARAM;
        }
        int rc = tb376fc_disp_ulps_tx_dcs_broadcast(st, ops, dt, &kTb376fcNt36536OnCmdStream[pos], dlen, waitMs);
        if (rc != TB376FC_DISP_ULPS_OK) {
            return rc;
        }
        pos += dlen;
    }
    return TB376FC_DISP_ULPS_OK;
}

/*
 * Stop INTF_1 (and INTF_2 only if originally enabled) & switch DSI0/1 from Video to CMD mode
 * (exact stock msm_drm.ko dsi_display_disable sequence BEFORE DCS 0x28/0x10).
 */
static inline int tb376fc_disp_ulps_stop_intf(
    Tb376fcDispUlpsState *st,
    const Tb376fcDispUlpsHwOps *ops) {
    if (!st || !ops || !ops->rdIntf || !ops->wrIntf || !ops->rdDsi || !ops->wrDsi) {
        return TB376FC_DISP_ULPS_ERR_PARAM;
    }
    /* Save clean video-mode DSI_CTRL (CMD_MODE_EN cleared, matching Android 16 0x000001f3!) */
    st->savedDsiCtrl[0] = ops->rdDsi(ops->ctx, 0U, TB376FC_DSI_REG_CTRL) & ~TB376FC_DSI_CTRL_CMD_MODE_EN;
    st->savedDsiCtrl[1] = ops->rdDsi(ops->ctx, 1U, TB376FC_DSI_REG_CTRL) & ~TB376FC_DSI_CTRL_CMD_MODE_EN;
    st->savedIntf2TimingEn = ops->rdIntf(ops->ctx, 1U, TB376FC_INTF_REG_TIMING_EN) & UINT32_C(1);

    uint32_t tok = 0U;
    if (ops->irqDisable) tok = ops->irqDisable(ops->ctx);
    ops->wrIntf(ops->ctx, 0U, TB376FC_INTF_REG_TIMING_EN, 0U);
    if (st->savedIntf2TimingEn != 0U) {
        ops->wrIntf(ops->ctx, 1U, TB376FC_INTF_REG_TIMING_EN, 0U);
    }
    if (ops->dsbSy) ops->dsbSy(ops->ctx);
    if (ops->irqRestore) ops->irqRestore(ops->ctx, tok);

    /* Wait for INTF_1/2 active status & DSI0/1 video engine idle (bounded <= 25 ms) */
    bool idle = false;
    for (uint32_t i = 0U; i < 250U; ++i) {
        const uint32_t i0 = ops->rdIntf(ops->ctx, 0U, TB376FC_INTF_REG_STATUS) & 1U;
        const uint32_t i1 = ops->rdIntf(ops->ctx, 1U, TB376FC_INTF_REG_STATUS) & 1U;
        const uint32_t v0 = ops->rdDsi(ops->ctx, 0U, TB376FC_DSI_REG_STATUS) & TB376FC_DSI_STATUS_VID_BUSY_BIT;
        const uint32_t v1 = ops->rdDsi(ops->ctx, 1U, TB376FC_DSI_REG_STATUS) & TB376FC_DSI_STATUS_VID_BUSY_BIT;
        if (i0 == 0U && i1 == 0U && v0 == 0U && v1 == 0U) {
            idle = true;
            break;
        }
        if (ops->delayUs) ops->delayUs(ops->ctx, 100U);
    }

    /* Switch DSI0/1 to Video engine OFF, soft-reset DSI video state machine if needed, then CMD engine ON */
    for (uint32_t idx = 0U; idx < 2U; ++idx) {
        const uint32_t ctrl = ops->rdDsi(ops->ctx, idx, TB376FC_DSI_REG_CTRL);
        ops->wrDsi(ops->ctx, idx, TB376FC_DSI_REG_CTRL, ctrl & ~TB376FC_DSI_CTRL_VID_MODE_EN);
    }
    if (ops->dsbSy) ops->dsbSy(ops->ctx);
    tb376fc_disp_ulps_dsi_soft_reset(ops);
    for (uint32_t idx = 0U; idx < 2U; ++idx) {
        const uint32_t ctrl = ops->rdDsi(ops->ctx, idx, TB376FC_DSI_REG_CTRL);
        ops->wrDsi(ops->ctx, idx, TB376FC_DSI_REG_CTRL,
                   (ctrl & ~TB376FC_DSI_CTRL_VID_MODE_EN) | TB376FC_DSI_CTRL_CMD_MODE_EN);
    }
    if (ops->dsbSy) ops->dsbSy(ops->ctx);
    st->intfStopped = 1U;
    return idle ? TB376FC_DISP_ULPS_OK : TB376FC_DISP_ULPS_ERR_INTF_TIMEOUT;
}

/*
 * Re-enable DSI0/1 video mode (CMD_MODE_EN=0 -> 0x1f3) & Split-Display INTF_1 timing engine
 * (NEVER write INTF2 +0x000 = 1 when savedIntf2TimingEn == 0, matching Android 16!).
 */
static inline int tb376fc_disp_ulps_start_intf(
    Tb376fcDispUlpsState *st,
    const Tb376fcDispUlpsHwOps *ops) {
    if (!st || !ops || !ops->rdIntf || !ops->wrIntf || !ops->rdDsi || !ops->wrDsi || !ops->wrCtl0) {
        return TB376FC_DISP_ULPS_ERR_PARAM;
    }
    const uint32_t preFc = ops->rdIntf(ops->ctx, 0U, TB376FC_INTF_REG_FRAME_COUNT);
    const uint32_t base0 = (st->savedDsiCtrl[0] != 0U)
                               ? st->savedDsiCtrl[0]
                               : ops->rdDsi(ops->ctx, 0U, TB376FC_DSI_REG_CTRL);
    const uint32_t base1 = (st->savedDsiCtrl[1] != 0U)
                               ? st->savedDsiCtrl[1]
                               : ops->rdDsi(ops->ctx, 1U, TB376FC_DSI_REG_CTRL);
    const uint32_t ctrl0 = (base0 & ~TB376FC_DSI_CTRL_CMD_MODE_EN) | TB376FC_DSI_CTRL_EN | TB376FC_DSI_CTRL_VID_MODE_EN;
    const uint32_t ctrl1 = (base1 & ~TB376FC_DSI_CTRL_CMD_MODE_EN) | TB376FC_DSI_CTRL_EN | TB376FC_DSI_CTRL_VID_MODE_EN;

    uint32_t tok = 0U;
    if (ops->irqDisable) tok = ops->irqDisable(ops->ctx);
    ops->wrDsi(ops->ctx, 0U, TB376FC_DSI_REG_CTRL, ctrl0);
    ops->wrDsi(ops->ctx, 1U, TB376FC_DSI_REG_CTRL, ctrl1);
    if (ops->dsbSt) ops->dsbSt(ops->ctx);
    ops->wrIntf(ops->ctx, 0U, TB376FC_INTF_REG_TIMING_EN, 1U);
    if (st->savedIntf2TimingEn != 0U) {
        ops->wrIntf(ops->ctx, 1U, TB376FC_INTF_REG_TIMING_EN, 1U);
    }
    if (ops->dsbSt) ops->dsbSt(ops->ctx);
    ops->wrCtl0(ops->ctx, TB376FC_CTL0_REG_INTF_FLUSH, TB376FC_CTL0_INTF12_MASK);
    ops->wrCtl0(ops->ctx, TB376FC_CTL0_REG_FLUSH, TB376FC_CTL0_ACTIVE_FLUSH_MASK);
    if (ops->dsbSy) ops->dsbSy(ops->ctx);
    if (ops->irqRestore) ops->irqRestore(ops->ctx, tok);

    st->intfStopped = 0U;

    /* Wait 1 VSync frame boundary (bounded <= 25 ms) so scanout is live before Backlight ON */
    for (uint32_t i = 0U; i < 25U; ++i) {
        const uint32_t fc = ops->rdIntf(ops->ctx, 0U, TB376FC_INTF_REG_FRAME_COUNT);
        if (fc != preFc) {
            break;
        }
        if (ops->sleepMs) ops->sleepMs(ops->ctx, 1U);
    }
    return TB376FC_DISP_ULPS_OK;
}

/*
 * Enter DSI_PHY0/1 D-PHY ULPS (exact stock msm_drm.ko dsi_display_set_ulps @ 0x15d388 +
 * dsi_phy_hw_v5_0_ulps_request @ 0x13f50c / v7_2 @ 0x140d40):
 *   - SM8735P uses PHY-driven ULPS EXCLUSIVELY (NEVER touch DSI_CTRL_LANE_CTRL +0x0ac!).
 *   - NT36536 is D-PHY (phy_type == 0): NEVER set C-PHY-only CMN_CTRL2 +0x1b4 |= 0x4!
 */
static inline int tb376fc_disp_ulps_enter_phy_ulps(
    Tb376fcDispUlpsState *st,
    const Tb376fcDispUlpsHwOps *ops) {
    if (!st || !ops || !ops->rdPhy || !ops->wrPhy) {
        return TB376FC_DISP_ULPS_ERR_PARAM;
    }

    /* DSI_PHY0 + DSI_PHY1 D-PHY ULPS request (+0x0a4 = 0x1f, 100 us, save & zero +0x214) */
    for (uint32_t idx = 0U; idx < 2U; ++idx) {
        st->savedPhyLn0Cfg[idx] = ops->rdPhy(ops->ctx, idx, TB376FC_PHY_REG_LN0_CFG1);
        ops->wrPhy(ops->ctx, idx, TB376FC_PHY_REG_LANE_CTRL1, TB376FC_PHY_ULPS_ALL_LANES);
    }
    if (ops->dsbSt) ops->dsbSt(ops->ctx);
    if (ops->delayUs) ops->delayUs(ops->ctx, TB376FC_DSI_ULPS_ENTER_US);
    for (uint32_t idx = 0U; idx < 2U; ++idx) {
        ops->wrPhy(ops->ctx, idx, TB376FC_PHY_REG_LN0_CFG1, 0U);
    }
    if (ops->dsbSy) ops->dsbSy(ops->ctx);

    st->dsiUlps = 1U;
    st->ulpsEntries += 1U;
    if (ops->setDsiUlps) {
        ops->setDsiUlps(ops->ctx, 1U);
    }
    return TB376FC_DISP_ULPS_OK;
}

/*
 * Exit DSI_PHY0/1 D-PHY ULPS (exact stock msm_drm.ko dsi_phy_hw_v5_0_ulps_exit @ 0x13f6e8 /
 * v7_2 @ 0x140f1c):
 *   - Restore +0x214, write +0x0a8 = 0x1f, wait 1000 us, clear +0x0a4/+0x0a8, pulse +0x0ac = 0x1f -> 0,
 *     wait 100 us, toggle resync FIFO +0x01c (0 -> 1). NEVER touch DSI_CTRL +0x0ac or C-PHY +0x1b4!
 */
static inline int tb376fc_disp_ulps_exit_phy_ulps(
    Tb376fcDispUlpsState *st,
    const Tb376fcDispUlpsHwOps *ops) {
    if (!st || !ops || !ops->rdPhy || !ops->wrPhy) {
        return TB376FC_DISP_ULPS_ERR_PARAM;
    }

    /* 1. DSI_PHY0 + DSI_PHY1 D-PHY ULPS exit */
    for (uint32_t idx = 0U; idx < 2U; ++idx) {
        ops->wrPhy(ops->ctx, idx, TB376FC_PHY_REG_LN0_CFG1, st->savedPhyLn0Cfg[idx]);
        ops->wrPhy(ops->ctx, idx, TB376FC_PHY_REG_LANE_CTRL2, TB376FC_PHY_ULPS_ALL_LANES);
    }
    if (ops->dsbSt) ops->dsbSt(ops->ctx);
    if (ops->delayUs) ops->delayUs(ops->ctx, TB376FC_DSI_ULPS_EXIT_WAKEUP_US);
    for (uint32_t idx = 0U; idx < 2U; ++idx) {
        ops->wrPhy(ops->ctx, idx, TB376FC_PHY_REG_LANE_CTRL1, 0U);
        ops->wrPhy(ops->ctx, idx, TB376FC_PHY_REG_LANE_CTRL2, 0U);
        ops->wrPhy(ops->ctx, idx, TB376FC_PHY_REG_LANE_CTRL3, TB376FC_PHY_ULPS_ALL_LANES);
        ops->wrPhy(ops->ctx, idx, TB376FC_PHY_REG_LANE_CTRL3, 0U);
    }
    if (ops->dsbSt) ops->dsbSt(ops->ctx);
    if (ops->delayUs) ops->delayUs(ops->ctx, TB376FC_DSI_ULPS_EXIT_SETTLE_US);

    /* 2. Toggle PHY0/1 resync FIFO (0 -> 1 on +0x01c, exact dsi_phy_hw_v5_0_toggle_resync_fifo) */
    for (uint32_t idx = 0U; idx < 2U; ++idx) {
        ops->wrPhy(ops->ctx, idx, TB376FC_PHY_REG_RBUF_CTRL, 0U);
    }
    if (ops->dsbSt) ops->dsbSt(ops->ctx);
    for (uint32_t idx = 0U; idx < 2U; ++idx) {
        ops->wrPhy(ops->ctx, idx, TB376FC_PHY_REG_RBUF_CTRL, 1U);
    }
    if (ops->dsbSy) ops->dsbSy(ops->ctx);

    st->dsiUlps = 0U;
    st->ulpsExits += 1U;
    if (ops->setDsiUlps) {
        ops->setDsiUlps(ops->ctx, 0U);
    }
    return TB376FC_DISP_ULPS_OK;
}

/* Switch DISP_CC_MDSS_MDP_CLK_SRC between 600 MHz (PLL0/3) and XO (19.2 MHz) */
static inline int tb376fc_disp_ulps_set_mdp_clk_xo(
    Tb376fcDispUlpsState *st,
    const Tb376fcDispUlpsHwOps *ops,
    bool parkToXo) {
    if (!st || !ops || !ops->rdDispCc || !ops->wrDispCc) {
        return TB376FC_DISP_ULPS_ERR_PARAM;
    }
    const uint32_t curCfg = ops->rdDispCc(ops->ctx, TB376FC_DISPCC_REG_MDP_CFG_RCGR);
    uint32_t targetCfg = curCfg;
    if (parkToXo) {
        st->savedMdpCfgRcgr = curCfg;
        targetCfg = (curCfg & ~TB376FC_DISPCC_RCG_SRC_DIV_MASK) | TB376FC_DISPCC_MDP_SRC_DIV_XO;
    } else {
        const uint32_t restoreBits = (st->savedMdpCfgRcgr != 0U)
                                         ? (st->savedMdpCfgRcgr & TB376FC_DISPCC_RCG_SRC_DIV_MASK)
                                         : TB376FC_DISPCC_MDP_SRC_DIV_600MHZ;
        targetCfg = (curCfg & ~TB376FC_DISPCC_RCG_SRC_DIV_MASK) |
                    ((restoreBits == TB376FC_DISPCC_MDP_SRC_DIV_XO) ? TB376FC_DISPCC_MDP_SRC_DIV_600MHZ : restoreBits);
    }
    ops->wrDispCc(ops->ctx, TB376FC_DISPCC_REG_MDP_CFG_RCGR, targetCfg);
    const uint32_t cmd = ops->rdDispCc(ops->ctx, TB376FC_DISPCC_REG_MDP_CMD_RCGR);
    ops->wrDispCc(ops->ctx, TB376FC_DISPCC_REG_MDP_CMD_RCGR, cmd | TB376FC_DISPCC_RCG_UPDATE_BIT);
    if (ops->dsbSy) ops->dsbSy(ops->ctx);

    bool ok = false;
    for (uint32_t i = 0U; i < 500U; ++i) {
        if ((ops->rdDispCc(ops->ctx, TB376FC_DISPCC_REG_MDP_CMD_RCGR) & TB376FC_DISPCC_RCG_UPDATE_BIT) == 0U) {
            ok = true;
            break;
        }
        if (ops->delayUs) ops->delayUs(ops->ctx, 1U);
    }
    if (ok) {
        st->mdpClkParked = parkToXo ? 1U : 0U;
    }
    return ok ? TB376FC_DISP_ULPS_OK : TB376FC_DISP_ULPS_ERR_CLK_FAIL;
}

/* Release display-exclusive RPMh votes ONLY (mmcx.lvl, MC0, SH0, MM0 — NEVER ldob2/ldob4/mxc.lvl!) */
static inline int tb376fc_disp_ulps_release_rpmh_exclusive(
    Tb376fcDispUlpsState *st,
    const Tb376fcDispUlpsHwOps *ops) {
    if (!st || !ops || !ops->rpmhSendCmd) {
        return TB376FC_DISP_ULPS_ERR_PARAM;
    }
    /* Lower mmcx.lvl to MIN_SVS (1) preserving DSI0/1 + PHY0/1 regs; drop MC0/SH0/MM0 to keepalive floor (X=1, Y=1)! */
    int rc = tb376fc_disp_ulps_rpmh_send_release(st, ops, TB376FC_DISP_RPMH_MMCX_LVL, TB376FC_DISP_RPMH_MMCX_MIN_SVS, true);
    if (rc != TB376FC_DISP_ULPS_OK) return rc;
    rc = tb376fc_disp_ulps_rpmh_send_release(st, ops, TB376FC_DISP_RPMH_BCM_MC0, TB376FC_DISP_RPMH_BCM_FLOOR_COMMIT, true);
    if (rc != TB376FC_DISP_ULPS_OK) return rc;
    rc = tb376fc_disp_ulps_rpmh_send_release(st, ops, TB376FC_DISP_RPMH_BCM_SH0, TB376FC_DISP_RPMH_BCM_FLOOR_COMMIT, true);
    if (rc != TB376FC_DISP_ULPS_OK) return rc;
    rc = tb376fc_disp_ulps_rpmh_send_release(st, ops, TB376FC_DISP_RPMH_BCM_MM0, TB376FC_DISP_RPMH_BCM_FLOOR_COMMIT, true);
    if (rc != TB376FC_DISP_ULPS_OK) return rc;

    st->rpmhReleased = 1U;
    st->rpmhReleases += 1U;
    return TB376FC_DISP_ULPS_OK;
}

/*
 * Master Sleep Orchestrator (exact / / forward ordering):
 *   1. Backlight OFF
 *   2. tb376fc_touch_on_display_sleep() (STRICTLY while DSI is still active!)
 *   3. tb376fc_display_dcs_asleep = 1
 *   4. NT36536 DCS 0x28 (16 ms) -> DCS 0x10 (120 ms)
 *   5. Stop INTF_1/2 timing engine & clear DSI0/1 video engine
 *   6. [Stage 3A-2 only]: DSI0/1 + DSI_PHY0/1 ULPS (tb376fc_display_dsi_ulps = 1) ->
 *      DISP_CC MDP_CLK -> XO -> release display-exclusive RPMh votes
 */
static inline int tb376fc_disp_ulps_enter_sleep(
    Tb376fcDispUlpsState *st,
    const Tb376fcDispUlpsHwOps *ops) {
    if (!st || !ops) {
        return TB376FC_DISP_ULPS_ERR_PARAM;
    }
    if (st->stage == TB376FC_DISP_A1_STAGE_OFF) {
        return TB376FC_DISP_ULPS_OK;
    }
    if (st->state != TB376FC_DISP_ULPS_STATE_AWAKE) {
        return TB376FC_DISP_ULPS_OK; /* Idempotent */
    }

    /* Step 1: Backlight OFF */
    if (ops->setBacklight) {
        ops->setBacklight(ops->ctx, 0U);
    }

    /* Step 2: Touch TDDI sleep hook STRICTLY while DSI is still active & dcs_asleep == 0 */
    if (ops->touchOnSleep) {
        ops->touchOnSleep(ops->ctx);
    }

    /* Step 3: Publish dcs_asleep = 1 AFTER touchOnSleep returns */
    st->dcsAsleep = 1U;
    if (ops->setDcsAsleep) {
        ops->setDcsAsleep(ops->ctx, 1U);
    }

    /* Step 4: Stop INTF_1 timing engine & switch DSI0/1 to LP CMD mode (exact dsi_display_disable!) */
    int intfRc = tb376fc_disp_ulps_stop_intf(st, ops);
    if (intfRc != TB376FC_DISP_ULPS_OK) {
        st->errors += 1U;
    }
    tb376fc_disp_ulps_prepare_cmd_fifo(ops);

    /* Step 5: NT36536 Panel-Off DCS 0x28 (+16 ms) -> DCS 0x10 (+120 ms) in Dual-DSI Broadcast LP mode */
    int rc = tb376fc_disp_ulps_tx_dcs_short0_dual(st, ops, TB376FC_MIPI_DCS_DISPLAY_OFF, TB376FC_NT36536_DELAY_DISP_OFF_MS);
    if (rc != TB376FC_DISP_ULPS_OK) {
        st->errors += 1U;
        st->state = TB376FC_DISP_ULPS_STATE_DCS_ASLEEP;
        st->dcsSleeps += 1U;
        return rc;
    }
    rc = tb376fc_disp_ulps_tx_dcs_short0_dual(st, ops, TB376FC_MIPI_DCS_SLEEP_IN, TB376FC_NT36536_DELAY_SLEEP_IN_MS);
    if (rc != TB376FC_DISP_ULPS_OK) {
        st->errors += 1U;
        st->state = TB376FC_DISP_ULPS_STATE_DCS_ASLEEP;
        st->dcsSleeps += 1U;
        return rc;
    }
    st->state = TB376FC_DISP_ULPS_STATE_DCS_ASLEEP;
    st->dcsSleeps += 1U;

    /* Stage 3A-1 (a1-tier == 31) stops cleanly here (no ULPS, no MDP_CLK drop, no RPMh release) */
    if (st->stage != TB376FC_DISP_A1_STAGE_3A2 || intfRc != TB376FC_DISP_ULPS_OK) {
        return intfRc;
    }

    /* Step 6 (Stage 3A-2): Enter DSI0/1 + DSI_PHY0/1 ULPS */
    int ulpsRc = tb376fc_disp_ulps_enter_phy_ulps(st, ops);
    if (ulpsRc != TB376FC_DISP_ULPS_OK) {
        st->errors += 1U;
        return ulpsRc;
    }

    /* Step 7 (Stage 3A-2): Park DISP_CC_MDSS_MDP_CLK_SRC -> XO BEFORE releasing mmcx.lvl! */
    int clkRc = tb376fc_disp_ulps_set_mdp_clk_xo(st, ops, true);
    if (clkRc != TB376FC_DISP_ULPS_OK) {
        st->errors += 1U;
        st->state = TB376FC_DISP_ULPS_STATE_ULPS_RPMH_OFF;
        return clkRc;
    }

    /* Step 8 (Stage 3A-2): Release display-exclusive RPMh votes ONLY (mmcx/MC0/SH0/MM0) */
    int rpmhRc = tb376fc_disp_ulps_release_rpmh_exclusive(st, ops);
    if (rpmhRc != TB376FC_DISP_ULPS_OK) {
        st->errors += 1U;
    }
    st->state = TB376FC_DISP_ULPS_STATE_ULPS_RPMH_OFF;
    return rpmhRc;
}

/*
 * Master Wake Orchestrator (exact / / reverse ordering):
 *   1. [If RPMh released / 3A-1]: Restore Display RPMh floor + MDP_CLK=600 MHz STRICTLY BEFORE ULPS exit & DCS!
 *   2. [If ULPS entered]: Exit DSI_PHY0/1 + DSI0/1 ULPS + resync FIFO (tb376fc_display_dsi_ulps = 0) STRICTLY BEFORE DCS!
 *   3. NT36536 DCS 0x11 (+120 ms) -> DCS 0x29 (+20 ms)
 *   4. Re-enable DSI0/1 video mode & INTF_1/2 start + CTL0 flush + 1-frame settle
 *   5. Restore GC LUT + ProMotion + panel_powered
 *   6. Backlight ON
 *   7. Clear tb376fc_display_dcs_asleep = 0 STRICTLY BEFORE calling tb376fc_touch_on_display_wake()
 *   8. Call tb376fc_touch_on_display_wake()
 */
static inline int tb376fc_disp_ulps_exit_wake(
    Tb376fcDispUlpsState *st,
    const Tb376fcDispUlpsHwOps *ops) {
    if (!st || !ops) {
        return TB376FC_DISP_ULPS_ERR_PARAM;
    }
    if (st->stage == TB376FC_DISP_A1_STAGE_OFF || st->state == TB376FC_DISP_ULPS_STATE_AWAKE) {
        return TB376FC_DISP_ULPS_OK;
    }

    int firstErr = TB376FC_DISP_ULPS_OK;

    /* Step 1: Restore Display RPMh floor STRICTLY BEFORE MDP_CLK restore, ULPS exit & DCS! */
    if (ops->rpmhRestoreFloor) {
        int rc = ops->rpmhRestoreFloor(ops->ctx);
        if (rc != 0) {
            st->errors += 1U;
            if (firstErr == TB376FC_DISP_ULPS_OK) firstErr = TB376FC_DISP_ULPS_ERR_RPMH_FAIL;
        } else {
            st->rpmhRestores += 1U;
        }
    }
    st->rpmhReleased = 0U;

    /* Restore DISP_CC_MDSS_MDP_CLK_SRC back to 600 MHz BEFORE ULPS exit & DCS */
    if (st->mdpClkParked != 0U) {
        int rc = tb376fc_disp_ulps_set_mdp_clk_xo(st, ops, false);
        if (rc != TB376FC_DISP_ULPS_OK) {
            st->errors += 1U;
            if (firstErr == TB376FC_DISP_ULPS_OK) firstErr = rc;
            st->mdpClkParked = 0U;
        }
    }

    /* Step 2: Exit DSI_PHY0/1 + DSI0/1 ULPS (sets dsi_ulps = 0) STRICTLY BEFORE DCS! */
    if (st->dsiUlps != 0U) {
        int rc = tb376fc_disp_ulps_exit_phy_ulps(st, ops);
        if (rc != TB376FC_DISP_ULPS_OK) {
            st->errors += 1U;
            if (firstErr == TB376FC_DISP_ULPS_OK) firstErr = rc;
        }
    }

    /* Step 2.5: Exact stock msm_drm.ko dsi_panel_power_on (0x174d08..0x174ee4):
     *   2.5a. Quiesce Touch LPWG GPIO 176 latch BEFORE pulsing GPIO 14 (prevents reset-edge SPI race)
     *   2.5b. Wake-only GPIO 14 reset pulse <0 11 1 1 0 3 1 10> + 10 ms settle (clean NT36536 TDDI POR!)
     *   2.5c. Reload NT36536 TDDI firmware over SPI (nvt_update_firmware_work @ 0x174ee4) STRICTLY BEFORE on-cmds! */
    if (ops->touchPreReset) {
        ops->touchPreReset(ops->ctx);
    }
    tb376fc_disp_ulps_pulse_gpio14_reset_wake_only(st, ops);
    if (ops->touchPostResetFwLoad) {
        ops->touchPostResetFwLoad(ops->ctx);
    }

    /* Step 3: Exact stock msm_drm.ko dsi_display_enable (0x165e3c -> 0x165f7c -> 0x165ee4 -> 0x165f24):
     *   3a. Full 42-cmd CSOT NT36536 on-command (0x11 [120ms] -> 0x29 [20ms]) in pure CMD LP mode (VID_MODE_EN=0)
     *   3b. Reset CMD FIFO + transmit 128-byte VESA DSC 1.2 PPS (MIPI DT = 0x0A, DMA_CMD_LEN = 0x84) STILL in pure CMD LP mode (VID_MODE_EN=0)!
     *   3c. Soft-reset DSI0/1 controllers (0x14c160) & toggle DSI_PHY0/1 resync FIFO (+0x01c 0->1) before enabling Video Mode! */
    {
        tb376fc_disp_ulps_prepare_cmd_fifo(ops);
        int rcOn = tb376fc_disp_ulps_tx_nt36536_on_cmds(st, ops);
        if (rcOn != TB376FC_DISP_ULPS_OK) {
            st->errors += 1U;
            if (firstErr == TB376FC_DISP_ULPS_OK) firstErr = rcOn;
        }
        tb376fc_disp_ulps_prepare_cmd_fifo(ops);
        int rcPps = tb376fc_disp_ulps_tx_dcs_broadcast(
            st, ops, TB376FC_MIPI_DT_PPS, kTb376fcNt36536DscPps, sizeof(kTb376fcNt36536DscPps), 2U);
        if (rcPps != TB376FC_DISP_ULPS_OK) {
            st->errors += 1U;
            if (firstErr == TB376FC_DISP_ULPS_OK) firstErr = rcPps;
        }
        tb376fc_disp_ulps_dsi_soft_reset(ops);
        if (ops->wrPhy) {
            for (uint32_t idx = 0U; idx < 2U; ++idx) {
                ops->wrPhy(ops->ctx, idx, TB376FC_PHY_REG_RBUF_CTRL, 0U);
            }
            if (ops->dsbSt) ops->dsbSt(ops->ctx);
            for (uint32_t idx = 0U; idx < 2U; ++idx) {
                ops->wrPhy(ops->ctx, idx, TB376FC_PHY_REG_RBUF_CTRL, 1U);
            }
            if (ops->dsbSy) ops->dsbSy(ops->ctx);
        }
    }

    /* Step 4: Start INTF_1/2 + DSI0/1 video mode + CTL0 flush */
    if (st->intfStopped != 0U) {
        int rc = tb376fc_disp_ulps_start_intf(st, ops);
        if (rc != TB376FC_DISP_ULPS_OK) {
            st->errors += 1U;
            if (firstErr == TB376FC_DISP_ULPS_OK) firstErr = rc;
        }
    }

    /* Step 5: Restore GC LUT + ProMotion + panel_powered */
    if (ops->restoreGcAndPromotion) {
        ops->restoreGcAndPromotion(ops->ctx);
    }

    /* Step 6: Backlight ON */
    if (ops->setBacklight) {
        ops->setBacklight(ops->ctx, 1U);
    }

    /* Step 7: Clear tb376fc_display_dcs_asleep = 0 STRICTLY BEFORE calling touchOnWake()! */
    st->dcsAsleep = 0U;
    st->state = TB376FC_DISP_ULPS_STATE_AWAKE;
    st->dcsWakes += 1U;
    if (ops->setDcsAsleep) {
        ops->setDcsAsleep(ops->ctx, 0U);
    }

    /* Step 8: Wake Touch TDDI */
    if (ops->touchOnWake) {
        ops->touchOnWake(ops->ctx);
    }

    return firstErr;
}

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_DISP_ULPS_H */
