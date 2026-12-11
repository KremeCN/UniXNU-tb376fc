// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host C++17 ASan+UBSan unit test suite for Tier-3A:
//   NT36536 DCS 0x28/0x10 + INTF_1/2 Stop + DSI0/1 & DSI_PHY0/1 ULPS +
//   Display-Exclusive RPMh Release + Touch<->Display Hook Contract.

#include "Tb376fcDispUlps.h"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

namespace {

static int gChecks = 0;

#define CHECK(cond)                                                              \
    do {                                                                         \
        ++gChecks;                                                               \
        if (!(cond)) {                                                           \
            std::fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, #cond); \
            std::exit(1);                                                        \
        }                                                                        \
    } while (0)

struct FakeDisplayHw {
    uint32_t dsi[2][256]    = {};
    uint32_t phy[2][256]    = {};
    uint32_t intf[2][256]   = {};
    uint32_t ctl0[256]      = {};
    uint32_t dispCc[16384]  = {};

    uint32_t liveBacklight  = 1U;
    uint32_t liveDcsAsleep  = 0U;
    uint32_t liveDsiUlps    = 0U;
    uint32_t irqDepth       = 0U;
    bool     forceDcsHang   = false;

    uint32_t lastFifoWord[2]     = {0U, 0U};
    uint32_t fifoWordsWritten[2] = {0U, 0U};
    uint32_t dsiWrites           = 0U;
    uint32_t phyWrites           = 0U;
    uint32_t intfWrites          = 0U;
    uint32_t dispCcWrites        = 0U;
    uint32_t rpmhCmdCount        = 0U;

    /* Hook-time invariant snapshots */
    uint32_t touchSleepSawDcsAsleep = 99U;
    uint32_t touchSleepSawDsiUlps   = 99U;
    uint32_t touchSleepSawBacklight = 99U;
    uint32_t touchSleepSawIntfEn    = 99U;
    uint32_t touchSleepSawDsiVidEn  = 99U;

    uint32_t touchWakeSawDcsAsleep  = 99U;
    uint32_t touchWakeSawDsiUlps    = 99U;
    uint32_t touchWakeSawBacklight  = 99U;
    uint32_t touchWakeSawIntfEn     = 99U;
    uint32_t touchWakeSawDsiVidEn   = 99U;

    std::vector<std::string> events;
    std::vector<uint32_t>    rpmhAddrs;
    std::vector<uint32_t>    rpmhData;

    void resetLiveAwake() {
        for (int i = 0; i < 2; ++i) {
            for (int r = 0; r < 256; ++r) {
                dsi[i][r] = 0U;
                phy[i][r] = 0U;
                intf[i][r] = 0U;
            }
            dsi[i][TB376FC_DSI_REG_CTRL >> 2]          = 0x000001f3U; /* EN|VID|LANES */
            dsi[i][TB376FC_DSI_REG_STATUS >> 2]        = TB376FC_DSI_STATUS_VID_BUSY_BIT;
            dsi[i][TB376FC_DSI_REG_CMD_DMA_CTRL >> 2]  = (i == 0) ? 0xd4000000U : 0x94000000U;
            dsi[i][TB376FC_DSI_REG_LANE_STATUS >> 2]   = 0x00001f00U; /* Active, not ULPS */
            dsi[i][TB376FC_DSI_REG_LANE_CTRL >> 2]     = TB376FC_DSI_LANE_CTRL_CLK_HS_FORCE;
            dsi[i][TB376FC_DSI_REG_INT_CTRL >> 2]      = 0x02010000U;
            dsi[i][TB376FC_DSI_REG_TPG_MAIN_CTRL >> 2] = TB376FC_DSI_TPG_IDLE_VAL;

            phy[i][TB376FC_PHY_REG_RBUF_CTRL >> 2]     = 1U;
            phy[i][TB376FC_PHY_REG_CMN_CTRL2 >> 2]     = 0x00000020U;
            phy[i][TB376FC_PHY_REG_LN0_CFG1 >> 2]      = (i == 0) ? 0x0000005aU : 0x0000006bU;

            intf[i][TB376FC_INTF_REG_TIMING_EN >> 2]   = (i == 0) ? 1U : 0U; /* Split-Display: INTF2 slave = 0 */
            intf[i][TB376FC_INTF_REG_FRAME_COUNT >> 2] = 100U;
            intf[i][TB376FC_INTF_REG_STATUS >> 2]      = 1U;
        }
        for (int r = 0; r < 256; ++r) ctl0[r] = 0U;
        dispCc[TB376FC_DISPCC_REG_MDP_CBCR >> 2]     = 0x00000001U;
        dispCc[TB376FC_DISPCC_REG_MDP_CMD_RCGR >> 2] = 0x00000000U;
        dispCc[TB376FC_DISPCC_REG_MDP_CFG_RCGR >> 2] = TB376FC_DISPCC_MDP_CFG_600MHZ_VAL;

        liveBacklight = 1U;
        liveDcsAsleep = 0U;
        liveDsiUlps   = 0U;
        irqDepth      = 0U;
        forceDcsHang  = false;
        dsiWrites = phyWrites = intfWrites = dispCcWrites = rpmhCmdCount = 0U;
        lastFifoWord[0] = lastFifoWord[1] = 0U;
        fifoWordsWritten[0] = fifoWordsWritten[1] = 0U;
        events.clear();
        rpmhAddrs.clear();
        rpmhData.clear();
    }
};

static uint32_t fakeRdDsi(void *ctx, uint32_t idx, uint32_t off) {
    auto *hw = static_cast<FakeDisplayHw *>(ctx);
    CHECK(idx < 2U && (off >> 2) < 256U);
    return hw->dsi[idx][off >> 2];
}

static void fakeWrDsi(void *ctx, uint32_t idx, uint32_t off, uint32_t val) {
    auto *hw = static_cast<FakeDisplayHw *>(ctx);
    CHECK(idx < 2U && (off >> 2) < 256U);
    hw->dsiWrites++;
    if (off == TB376FC_DSI_REG_INT_CTRL) {
        if ((val & TB376FC_DSI_INT_CMD_DMA_DONE) != 0U) {
            hw->dsi[idx][off >> 2] = val & ~TB376FC_DSI_INT_CMD_DMA_DONE;
            return;
        }
    }
    hw->dsi[idx][off >> 2] = val;
    if (off == TB376FC_DSI_REG_TPG_CMD_FIFO) {
        if (hw->fifoWordsWritten[idx] == 0U) {
            hw->lastFifoWord[idx] = val;
        }
        hw->fifoWordsWritten[idx]++;
    } else if (off == TB376FC_DSI_REG_TPG_MAIN_CTRL && val == TB376FC_DSI_TPG_FIFO_TX_VAL) {
        hw->fifoWordsWritten[idx] = 0U;
    } else if (off == TB376FC_DSI_REG_CMD_DMA_SW_TRIG && val == 1U) {
        if (idx == 1U) {
            /* Exact msm_drm.ko dsi_host_transfer_sub (0x15b61c): slave DSI1 MUST arm BEFORE master DSI0! */
            CHECK((hw->dsi[1][TB376FC_DSI_REG_CMD_DMA_CTRL >> 2] & TB376FC_DSI_DMA_CTRL_BCAST_EN) != 0U);
            CHECK((hw->dsi[1][TB376FC_DSI_REG_CMD_DMA_CTRL >> 2] & TB376FC_DSI_DMA_CTRL_BCAST_MASTER) == 0U);
            CHECK((hw->dsi[1][TB376FC_DSI_REG_TRIG_CTRL >> 2] & 0x000F000FU) == TB376FC_DSI_TRIG_CTRL_SW_VAL);
            CHECK(hw->dsi[1][TB376FC_DSI_REG_CLK_CTRL >> 2] == TB376FC_DSI_CLK_CTRL_ACTIVE_VAL);
            return;
        }
        CHECK(idx == 0U);
        /* Master DSI0 fires BOTH DSI0 and armed slave DSI1 (0x15b634) in lockstep! */
        CHECK(hw->dsi[1][TB376FC_DSI_REG_CMD_DMA_SW_TRIG >> 2] == 1U);
        hw->dsi[1][TB376FC_DSI_REG_CMD_DMA_SW_TRIG >> 2] = 0U;
        for (uint32_t d = 0U; d < 2U; ++d) {
            CHECK((hw->dsi[d][TB376FC_DSI_REG_TRIG_CTRL >> 2] & 0x000F000FU) == TB376FC_DSI_TRIG_CTRL_SW_VAL);
            CHECK(hw->dsi[d][TB376FC_DSI_REG_CLK_CTRL >> 2] == TB376FC_DSI_CLK_CTRL_ACTIVE_VAL);
            const uint32_t len = hw->dsi[d][TB376FC_DSI_REG_DMA_CMD_LEN >> 2];
            const uint32_t expWords = (len >> 2) + ((len & 4U) ? 1U : 0U);
            CHECK(len >= 4U && (len & 3U) == 0U);
            CHECK(hw->fifoWordsWritten[d] == expWords);
            const uint32_t dmaCtrl = hw->dsi[d][TB376FC_DSI_REG_CMD_DMA_CTRL >> 2];
            CHECK((dmaCtrl & TB376FC_DSI_DMA_CTRL_BCAST_EN) != 0U);
            CHECK((dmaCtrl & TB376FC_DSI_DMA_CTRL_EMBEDDED) != 0U);
            CHECK((dmaCtrl & TB376FC_DSI_DMA_CTRL_LP_MODE) != 0U);
            if (d == 0U) {
                CHECK((dmaCtrl & TB376FC_DSI_DMA_CTRL_BCAST_MASTER) != 0U);
            } else {
                CHECK((dmaCtrl & TB376FC_DSI_DMA_CTRL_BCAST_MASTER) == 0U);
            }
            CHECK((hw->dsi[d][TB376FC_DSI_REG_CMD_DMA_CTRL2 >> 2] & TB376FC_DSI_DMA_CTRL2_NON_EMBEDDED) == 0U);
            const uint8_t dt = static_cast<uint8_t>((hw->lastFifoWord[d] >> 16) & 0xFFU);
            const uint8_t cmd = static_cast<uint8_t>(hw->lastFifoWord[d] & 0xFFU);
            char buf[64];
            if (dt == TB376FC_MIPI_DT_DCS_SHORT_0) {
                std::snprintf(buf, sizeof(buf), "DCS_TX:dsi%u:0x%02x", d, static_cast<unsigned>(cmd));
            } else {
                std::snprintf(buf, sizeof(buf), "DCS_TX:dsi%u:dt0x%02x", d, static_cast<unsigned>(dt));
            }
            hw->events.emplace_back(buf);
            if (!hw->forceDcsHang) {
                hw->dsi[d][TB376FC_DSI_REG_INT_CTRL >> 2] |= TB376FC_DSI_INT_CMD_DMA_DONE;
            }
        }
    } else if (off == TB376FC_DSI_REG_LANE_CTRL) {
        if ((val & TB376FC_DSI_LANE_ALL_MASK) == TB376FC_DSI_LANE_ALL_MASK) {
            hw->dsi[idx][TB376FC_DSI_REG_LANE_STATUS >> 2] &= ~TB376FC_DSI_LANE_STATUS_ULPS_MASK;
            hw->events.emplace_back(idx == 0U ? "DSI0_CTRL_ULPS_ENTER" : "DSI1_CTRL_ULPS_ENTER");
        } else if (((val >> 8) & TB376FC_DSI_LANE_ALL_MASK) == TB376FC_DSI_LANE_ALL_MASK) {
            hw->dsi[idx][TB376FC_DSI_REG_LANE_STATUS >> 2] |= TB376FC_DSI_LANE_STATUS_ULPS_MASK;
            hw->events.emplace_back(idx == 0U ? "DSI0_CTRL_ULPS_EXIT" : "DSI1_CTRL_ULPS_EXIT");
        }
    }
}

static uint32_t fakeRdPhy(void *ctx, uint32_t idx, uint32_t off) {
    auto *hw = static_cast<FakeDisplayHw *>(ctx);
    CHECK(idx < 2U && (off >> 2) < 256U);
    return hw->phy[idx][off >> 2];
}

static void fakeWrPhy(void *ctx, uint32_t idx, uint32_t off, uint32_t val) {
    auto *hw = static_cast<FakeDisplayHw *>(ctx);
    CHECK(idx < 2U && (off >> 2) < 256U);
    hw->phyWrites++;
    hw->phy[idx][off >> 2] = val;
    if (off == TB376FC_PHY_REG_LANE_CTRL1 && val == TB376FC_PHY_ULPS_ALL_LANES) {
        hw->events.emplace_back(idx == 0U ? "PHY0_ULPS_ENTER" : "PHY1_ULPS_ENTER");
    } else if (off == TB376FC_PHY_REG_LANE_CTRL2 && val == TB376FC_PHY_ULPS_ALL_LANES) {
        hw->events.emplace_back(idx == 0U ? "PHY0_ULPS_EXIT" : "PHY1_ULPS_EXIT");
    }
}

static uint32_t fakeRdIntf(void *ctx, uint32_t idx, uint32_t off) {
    auto *hw = static_cast<FakeDisplayHw *>(ctx);
    CHECK(idx < 2U && (off >> 2) < 256U);
    if (off == TB376FC_INTF_REG_FRAME_COUNT && hw->intf[idx][TB376FC_INTF_REG_TIMING_EN >> 2] != 0U) {
        hw->intf[idx][off >> 2] += 1U;
    }
    return hw->intf[idx][off >> 2];
}

static void fakeWrIntf(void *ctx, uint32_t idx, uint32_t off, uint32_t val) {
    auto *hw = static_cast<FakeDisplayHw *>(ctx);
    CHECK(idx < 2U && (off >> 2) < 256U);
    hw->intfWrites++;
    hw->intf[idx][off >> 2] = val;
    if (off == TB376FC_INTF_REG_TIMING_EN) {
        CHECK(idx == 0U); /* Split-Display: NEVER write INTF2 TIMING_EN when originally 0! */
        hw->intf[0][TB376FC_INTF_REG_STATUS >> 2] = (val != 0U) ? 1U : 0U;
        hw->intf[1][TB376FC_INTF_REG_STATUS >> 2] = (val != 0U) ? 1U : 0U;
        if (val == 0U) {
            hw->dsi[0][TB376FC_DSI_REG_STATUS >> 2] &= ~TB376FC_DSI_STATUS_VID_BUSY_BIT;
            hw->dsi[1][TB376FC_DSI_REG_STATUS >> 2] &= ~TB376FC_DSI_STATUS_VID_BUSY_BIT;
            hw->events.emplace_back("INTF1_STOP");
        } else {
            hw->dsi[0][TB376FC_DSI_REG_STATUS >> 2] |= TB376FC_DSI_STATUS_VID_BUSY_BIT;
            hw->dsi[1][TB376FC_DSI_REG_STATUS >> 2] |= TB376FC_DSI_STATUS_VID_BUSY_BIT;
            hw->events.emplace_back("INTF1_START");
        }
    }
}

static uint32_t fakeRdCtl0(void *ctx, uint32_t off) {
    auto *hw = static_cast<FakeDisplayHw *>(ctx);
    CHECK((off >> 2) < 256U);
    return hw->ctl0[off >> 2];
}

static void fakeWrCtl0(void *ctx, uint32_t off, uint32_t val) {
    auto *hw = static_cast<FakeDisplayHw *>(ctx);
    CHECK((off >> 2) < 256U);
    hw->ctl0[off >> 2] = val;
    if (off == TB376FC_CTL0_REG_FLUSH) {
        hw->events.emplace_back("CTL0_FLUSH");
    }
}

static uint32_t fakeRdDispCc(void *ctx, uint32_t off) {
    auto *hw = static_cast<FakeDisplayHw *>(ctx);
    CHECK((off >> 2) < 16384U);
    return hw->dispCc[off >> 2];
}

static void fakeWrDispCc(void *ctx, uint32_t off, uint32_t val) {
    auto *hw = static_cast<FakeDisplayHw *>(ctx);
    CHECK((off >> 2) < 16384U);
    hw->dispCcWrites++;
    if (off == TB376FC_DISPCC_REG_MDP_CMD_RCGR && (val & TB376FC_DISPCC_RCG_UPDATE_BIT) != 0U) {
        hw->dispCc[off >> 2] = val & ~TB376FC_DISPCC_RCG_UPDATE_BIT;
        const uint32_t cfg = hw->dispCc[TB376FC_DISPCC_REG_MDP_CFG_RCGR >> 2];
        if ((cfg & TB376FC_DISPCC_RCG_SRC_DIV_MASK) == TB376FC_DISPCC_MDP_SRC_DIV_XO) {
            hw->events.emplace_back("MDP_CLK_XO");
        } else {
            hw->events.emplace_back("MDP_CLK_600M");
        }
        return;
    }
    hw->dispCc[off >> 2] = val;
}

static int fakeRpmhSendCmd(void *ctx, uint32_t addr, uint32_t data, bool wait) {
    (void)wait;
    auto *hw = static_cast<FakeDisplayHw *>(ctx);
    hw->rpmhCmdCount++;
    hw->rpmhAddrs.push_back(addr);
    hw->rpmhData.push_back(data);
    char buf[64];
    std::snprintf(buf, sizeof(buf), "RPMH_REL:0x%05x=0x%x", addr, data);
    hw->events.emplace_back(buf);
    return 0;
}

static int fakeRpmhRestoreFloor(void *ctx) {
    auto *hw = static_cast<FakeDisplayHw *>(ctx);
    hw->events.emplace_back("RPMH_RESTORE");
    return 0;
}

static void fakeSetBacklight(void *ctx, uint32_t on) {
    auto *hw = static_cast<FakeDisplayHw *>(ctx);
    hw->liveBacklight = on ? 1U : 0U;
    hw->events.emplace_back(on ? "BL_ON" : "BL_OFF");
}

static void fakeTouchOnSleep(void *ctx) {
    auto *hw = static_cast<FakeDisplayHw *>(ctx);
    hw->touchSleepSawDcsAsleep = hw->liveDcsAsleep;
    hw->touchSleepSawDsiUlps   = hw->liveDsiUlps;
    hw->touchSleepSawBacklight = hw->liveBacklight;
    hw->touchSleepSawIntfEn    = hw->intf[0][TB376FC_INTF_REG_TIMING_EN >> 2];
    hw->touchSleepSawDsiVidEn  = (hw->dsi[0][TB376FC_DSI_REG_CTRL >> 2] & TB376FC_DSI_CTRL_VID_MODE_EN) ? 1U : 0U;
    hw->events.emplace_back("TOUCH_SLEEP");
}

static void fakeTouchOnWake(void *ctx) {
    auto *hw = static_cast<FakeDisplayHw *>(ctx);
    hw->touchWakeSawDcsAsleep = hw->liveDcsAsleep;
    hw->touchWakeSawDsiUlps   = hw->liveDsiUlps;
    hw->touchWakeSawBacklight = hw->liveBacklight;
    hw->touchWakeSawIntfEn    = hw->intf[0][TB376FC_INTF_REG_TIMING_EN >> 2];
    hw->touchWakeSawDsiVidEn  = (hw->dsi[0][TB376FC_DSI_REG_CTRL >> 2] & TB376FC_DSI_CTRL_VID_MODE_EN) ? 1U : 0U;
    hw->events.emplace_back("TOUCH_WAKE");
}

static void fakeSetDcsAsleep(void *ctx, uint32_t val) {
    auto *hw = static_cast<FakeDisplayHw *>(ctx);
    hw->liveDcsAsleep = val ? 1U : 0U;
    hw->events.emplace_back(val ? "DCS_ASLEEP_1" : "DCS_ASLEEP_0");
}

static void fakeSetDsiUlps(void *ctx, uint32_t val) {
    auto *hw = static_cast<FakeDisplayHw *>(ctx);
    hw->liveDsiUlps = val ? 1U : 0U;
    hw->events.emplace_back(val ? "DSI_ULPS_1" : "DSI_ULPS_0");
}

static void fakeRestoreGcPromo(void *ctx) {
    auto *hw = static_cast<FakeDisplayHw *>(ctx);
    hw->events.emplace_back("GC_PROMO_RESTORE");
}

static void fakeDsb(void *) {}
static void fakeDelayUs(void *, uint32_t) {}
static void fakeSleepMs(void *ctx, uint32_t ms) {
    auto *hw = static_cast<FakeDisplayHw *>(ctx);
    if (ms >= 16U) {
        char buf[32];
        std::snprintf(buf, sizeof(buf), "SLEEP_MS:%u", ms);
        hw->events.emplace_back(buf);
    }
}
static uint32_t fakeIrqDisable(void *ctx) {
    auto *hw = static_cast<FakeDisplayHw *>(ctx);
    hw->irqDepth++;
    return 1U;
}
static void fakeIrqRestore(void *ctx, uint32_t) {
    auto *hw = static_cast<FakeDisplayHw *>(ctx);
    CHECK(hw->irqDepth > 0U);
    hw->irqDepth--;
}

static Tb376fcDispUlpsHwOps makeOps(FakeDisplayHw *hw) {
    Tb376fcDispUlpsHwOps ops = {};
    ops.ctx                   = hw;
    ops.rdDsi                 = fakeRdDsi;
    ops.wrDsi                 = fakeWrDsi;
    ops.rdPhy                 = fakeRdPhy;
    ops.wrPhy                 = fakeWrPhy;
    ops.rdIntf                = fakeRdIntf;
    ops.wrIntf                = fakeWrIntf;
    ops.rdCtl0                = fakeRdCtl0;
    ops.wrCtl0                = fakeWrCtl0;
    ops.rdDispCc              = fakeRdDispCc;
    ops.wrDispCc              = fakeWrDispCc;
    ops.rpmhSendCmd           = fakeRpmhSendCmd;
    ops.rpmhRestoreFloor      = fakeRpmhRestoreFloor;
    ops.setBacklight          = fakeSetBacklight;
    ops.touchOnSleep          = fakeTouchOnSleep;
    ops.touchOnWake           = fakeTouchOnWake;
    ops.setDcsAsleep          = fakeSetDcsAsleep;
    ops.setDsiUlps            = fakeSetDsiUlps;
    ops.restoreGcAndPromotion = fakeRestoreGcPromo;
    ops.dsbSt                 = fakeDsb;
    ops.dsbSy                 = fakeDsb;
    ops.delayUs               = fakeDelayUs;
    ops.sleepMs               = fakeSleepMs;
    ops.irqDisable            = fakeIrqDisable;
    ops.irqRestore            = fakeIrqRestore;
    return ops;
}

static int findEventIdx(const std::vector<std::string> &ev, const std::string &needle) {
    for (size_t i = 0; i < ev.size(); ++i) {
        if (ev[i] == needle) return static_cast<int>(i);
    }
    return -1;
}

static void testSuite1BootArgAndLegacyFallback() {
    /* Boot-arg tier -> stage decoding */
    CHECK(tb376fc_disp_a1_resolve_stage(false, 0U, false, 1U) == TB376FC_DISP_A1_STAGE_OFF);
    CHECK(tb376fc_disp_a1_resolve_stage(true,  0U, false, 1U) == TB376FC_DISP_A1_STAGE_OFF);
    CHECK(tb376fc_disp_a1_resolve_stage(true,  1U, false, 1U) == TB376FC_DISP_A1_STAGE_OFF);
    CHECK(tb376fc_disp_a1_resolve_stage(true,  2U, false, 1U) == TB376FC_DISP_A1_STAGE_OFF);
    CHECK(tb376fc_disp_a1_resolve_stage(true, 31U, false, 1U) == TB376FC_DISP_A1_STAGE_3A1);
    CHECK(tb376fc_disp_a1_resolve_stage(true, 32U, false, 1U) == TB376FC_DISP_A1_STAGE_3A2);
    CHECK(tb376fc_disp_a1_resolve_stage(true,  3U, false, 1U) == TB376FC_DISP_A1_STAGE_3A2);
    CHECK(tb376fc_disp_a1_resolve_stage(true,  4U, false, 1U) == TB376FC_DISP_A1_STAGE_3A2);
    CHECK(tb376fc_disp_a1_resolve_stage(true, 32U, true,  0U) == TB376FC_DISP_A1_STAGE_OFF);

    /* a1-tier <= 2 -> exact / fallback: ZERO Tier-3A HW mutations or hooks */
    FakeDisplayHw hw;
    hw.resetLiveAwake();
    Tb376fcDispUlpsState st;
    tb376fc_disp_ulps_init(&st, TB376FC_DISP_A1_STAGE_OFF);
    Tb376fcDispUlpsHwOps ops = makeOps(&hw);

    CHECK(tb376fc_disp_ulps_enter_sleep(&st, &ops) == TB376FC_DISP_ULPS_OK);
    CHECK(tb376fc_disp_ulps_exit_wake(&st, &ops) == TB376FC_DISP_ULPS_OK);
    CHECK(hw.events.empty());
    CHECK(hw.dsiWrites == 0U && hw.phyWrites == 0U && hw.intfWrites == 0U &&
          hw.dispCcWrites == 0U && hw.rpmhCmdCount == 0U);
    CHECK(st.dcsAsleep == 0U && st.dsiUlps == 0U && st.state == TB376FC_DISP_ULPS_STATE_AWAKE);
}

static void testSuite2Stage3A1OrderingAndTouchContract() {
    FakeDisplayHw hw;
    hw.resetLiveAwake();
    Tb376fcDispUlpsState st;
    tb376fc_disp_ulps_init(&st, TB376FC_DISP_A1_STAGE_3A1);
    Tb376fcDispUlpsHwOps ops = makeOps(&hw);

    /* Exact DCS short0 packet encoding verification */
    CHECK(tb376fc_disp_ulps_encode_dcs_short0_word(TB376FC_MIPI_DCS_DISPLAY_OFF) == 0x80050028U);
    CHECK(tb376fc_disp_ulps_encode_dcs_short0_word(TB376FC_MIPI_DCS_SLEEP_IN)    == 0x80050010U);
    CHECK(tb376fc_disp_ulps_encode_dcs_short0_word(TB376FC_MIPI_DCS_SLEEP_OUT)   == 0x80050011U);
    CHECK(tb376fc_disp_ulps_encode_dcs_short0_word(TB376FC_MIPI_DCS_DISPLAY_ON)  == 0x80050029U);

    /* ---- SLEEP (Stage 3A-1) ---- */
    CHECK(tb376fc_disp_ulps_enter_sleep(&st, &ops) == TB376FC_DISP_ULPS_OK);
    CHECK(st.state == TB376FC_DISP_ULPS_STATE_DCS_ASLEEP);
    CHECK(hw.liveDcsAsleep == 1U);
    CHECK(hw.liveDsiUlps == 0U);      /* NO ULPS in Stage 3A-1 */
    CHECK(hw.phyWrites == 0U);        /* NO PHY writes in Stage 3A-1 */
    CHECK(hw.dispCcWrites == 0U);     /* NO MDP_CLK XO in Stage 3A-1 */
    CHECK(hw.rpmhCmdCount == 0U);     /* NO RPMh release in Stage 3A-1 */
    CHECK(hw.irqDepth == 0U);

    /* Touch hook saw Backlight OFF, DSI STILL ACTIVE, dcs_asleep==0, dsi_ulps==0! */
    CHECK(hw.touchSleepSawBacklight == 0U);
    CHECK(hw.touchSleepSawDcsAsleep == 0U);
    CHECK(hw.touchSleepSawDsiUlps == 0U);
    CHECK(hw.touchSleepSawIntfEn == 1U);
    CHECK(hw.touchSleepSawDsiVidEn == 1U);

    /* Verify exact msm_drm.ko sleep ordering: BL_OFF < TOUCH_SLEEP < DCS_ASLEEP_1 < INTF1_STOP < DCS 0x28 < 16ms < DCS 0x10 < 120ms */
    const int iBlOff    = findEventIdx(hw.events, "BL_OFF");
    const int iTouchSlp = findEventIdx(hw.events, "TOUCH_SLEEP");
    const int iDcs1     = findEventIdx(hw.events, "DCS_ASLEEP_1");
    const int iIntf1Stp = findEventIdx(hw.events, "INTF1_STOP");
    const int iDcs28_0  = findEventIdx(hw.events, "DCS_TX:dsi0:0x28");
    const int iDcs28_1  = findEventIdx(hw.events, "DCS_TX:dsi1:0x28");
    const int iWait16   = findEventIdx(hw.events, "SLEEP_MS:16");
    const int iDcs10_0  = findEventIdx(hw.events, "DCS_TX:dsi0:0x10");
    const int iDcs10_1  = findEventIdx(hw.events, "DCS_TX:dsi1:0x10");
    const int iWait120  = findEventIdx(hw.events, "SLEEP_MS:120");

    CHECK(iBlOff >= 0 && iTouchSlp > iBlOff);
    CHECK(iDcs1 > iTouchSlp && iIntf1Stp > iDcs1);
    CHECK(iDcs28_0 > iIntf1Stp && iDcs28_1 > iDcs28_0 && iWait16 > iDcs28_1);
    CHECK(iDcs10_0 > iWait16 && iDcs10_1 > iDcs10_0 && iWait120 > iDcs10_1);
    CHECK(findEventIdx(hw.events, "DSI_ULPS_1") == -1);
    CHECK(findEventIdx(hw.events, "PHY0_ULPS_ENTER") == -1);

    /* ---- WAKE (Stage 3A-1) ---- */
    hw.events.clear();
    CHECK(tb376fc_disp_ulps_exit_wake(&st, &ops) == TB376FC_DISP_ULPS_OK);
    CHECK(st.state == TB376FC_DISP_ULPS_STATE_AWAKE);
    CHECK(hw.liveDcsAsleep == 0U && hw.liveDsiUlps == 0U && hw.liveBacklight == 1U);
    CHECK(hw.irqDepth == 0U);
    /* DSI_CTRL MUST restore clean 0x1f3 (VID_MODE_EN=1, CMD_MODE_EN=0) and INTF2 TIMING_EN MUST stay 0! */
    CHECK(hw.dsi[0][TB376FC_DSI_REG_CTRL >> 2] == 0x000001f3U);
    CHECK(hw.dsi[1][TB376FC_DSI_REG_CTRL >> 2] == 0x000001f3U);
    CHECK(hw.intf[0][TB376FC_INTF_REG_TIMING_EN >> 2] == 1U);
    CHECK(hw.intf[1][TB376FC_INTF_REG_TIMING_EN >> 2] == 0U);

    /* Touch wake hook saw dcs_asleep==0, dsi_ulps==0, BL_ON, INTF1/2 running! */
    CHECK(hw.touchWakeSawDcsAsleep == 0U);
    CHECK(hw.touchWakeSawDsiUlps == 0U);
    CHECK(hw.touchWakeSawBacklight == 1U);
    CHECK(hw.touchWakeSawIntfEn == 1U);
    CHECK(hw.touchWakeSawDsiVidEn == 1U);

    const int wRpmh     = findEventIdx(hw.events, "RPMH_RESTORE");
    const int wOn15     = findEventIdx(hw.events, "DCS_TX:dsi0:dt0x15");
    const int wOn39     = findEventIdx(hw.events, "DCS_TX:dsi0:dt0x39");
    const int wDcs11_0  = findEventIdx(hw.events, "DCS_TX:dsi0:0x11");
    const int wDcs11_1  = findEventIdx(hw.events, "DCS_TX:dsi1:0x11");
    const int wWait120  = findEventIdx(hw.events, "SLEEP_MS:120");
    const int wDcs29_0  = findEventIdx(hw.events, "DCS_TX:dsi0:0x29");
    const int wDcs29_1  = findEventIdx(hw.events, "DCS_TX:dsi1:0x29");
    const int wWait20   = findEventIdx(hw.events, "SLEEP_MS:20");
    const int wIntf1    = findEventIdx(hw.events, "INTF1_START");
    const int wCtlFl    = findEventIdx(hw.events, "CTL0_FLUSH");
    const int wGcPromo  = findEventIdx(hw.events, "GC_PROMO_RESTORE");
    const int wBlOn     = findEventIdx(hw.events, "BL_ON");
    const int wDcs0     = findEventIdx(hw.events, "DCS_ASLEEP_0");
    const int wTouchWk  = findEventIdx(hw.events, "TOUCH_WAKE");

    CHECK(wRpmh >= 0 && wOn15 > wRpmh && wOn39 > wOn15 && wDcs11_0 > wOn39 && wDcs11_1 > wDcs11_0 && wWait120 > wDcs11_1);
    CHECK(wDcs29_0 > wWait120 && wDcs29_1 > wDcs29_0 && wWait20 > wDcs29_1);
    CHECK(wIntf1 > wWait20 && wCtlFl > wIntf1);
    CHECK(wGcPromo > wCtlFl && wBlOn > wGcPromo);
    CHECK(wDcs0 > wBlOn && wTouchWk > wDcs0);
}

static void testSuite3Stage3A2FullUlpsRpmhAndExactReverseWake() {
    FakeDisplayHw hw;
    hw.resetLiveAwake();
    Tb376fcDispUlpsState st;
    tb376fc_disp_ulps_init(&st, TB376FC_DISP_A1_STAGE_3A2);
    Tb376fcDispUlpsHwOps ops = makeOps(&hw);

    /* ---- SLEEP (Stage 3A-2) ---- */
    CHECK(tb376fc_disp_ulps_enter_sleep(&st, &ops) == TB376FC_DISP_ULPS_OK);
    CHECK(st.state == TB376FC_DISP_ULPS_STATE_ULPS_RPMH_OFF);
    CHECK(hw.liveDcsAsleep == 1U && hw.liveDsiUlps == 1U);
    CHECK(st.mdpClkParked == 1U && st.rpmhReleased == 1U);

    /* Verify DSI_PHY0/1 D-PHY ULPS register mutations (NO C-PHY +0x1b4 clamp, NO DSI_CTRL +0x0ac!) */
    CHECK((hw.phy[0][TB376FC_PHY_REG_CMN_CTRL2 >> 2] & TB376FC_PHY_CMN_CTRL2_ULPS_CLAMP) == 0U);
    CHECK((hw.phy[1][TB376FC_PHY_REG_CMN_CTRL2 >> 2] & TB376FC_PHY_CMN_CTRL2_ULPS_CLAMP) == 0U);
    CHECK(hw.phy[0][TB376FC_PHY_REG_LANE_CTRL1 >> 2] == TB376FC_PHY_ULPS_ALL_LANES);
    CHECK(hw.phy[1][TB376FC_PHY_REG_LANE_CTRL1 >> 2] == TB376FC_PHY_ULPS_ALL_LANES);
    CHECK(hw.dsi[0][TB376FC_DSI_REG_LANE_CTRL >> 2]  == TB376FC_DSI_LANE_CTRL_CLK_HS_FORCE);
    CHECK(hw.dsi[1][TB376FC_DSI_REG_LANE_CTRL >> 2]  == TB376FC_DSI_LANE_CTRL_CLK_HS_FORCE);
    CHECK(hw.phy[0][TB376FC_PHY_REG_LN0_CFG1 >> 2] == 0U);
    CHECK(hw.phy[1][TB376FC_PHY_REG_LN0_CFG1 >> 2] == 0U);
    CHECK(hw.dispCc[TB376FC_DISPCC_REG_MDP_CFG_RCGR >> 2] == TB376FC_DISPCC_MDP_CFG_XO_VAL);

    /* Verify ONLY display-exclusive RPMh votes lowered (mmcx->MIN_SVS=1; MC0/SH0/MM0->keepalive floor 0x60004001) */
    CHECK(hw.rpmhAddrs.size() == 4U);
    CHECK(hw.rpmhAddrs[0] == TB376FC_DISP_RPMH_MMCX_LVL && hw.rpmhData[0] == TB376FC_DISP_RPMH_MMCX_MIN_SVS);
    CHECK(hw.rpmhAddrs[1] == TB376FC_DISP_RPMH_BCM_MC0  && hw.rpmhData[1] == TB376FC_DISP_RPMH_BCM_FLOOR_COMMIT);
    CHECK(hw.rpmhAddrs[2] == TB376FC_DISP_RPMH_BCM_SH0  && hw.rpmhData[2] == TB376FC_DISP_RPMH_BCM_FLOOR_COMMIT);
    CHECK(hw.rpmhAddrs[3] == TB376FC_DISP_RPMH_BCM_MM0  && hw.rpmhData[3] == TB376FC_DISP_RPMH_BCM_FLOOR_COMMIT);

    /* Verify exact sleep sequence including INTF1_STOP -> DCS 0x10 -> PHY-only ULPS -> MDP_CLK_XO -> RPMH_REL */
    const int sIntf1   = findEventIdx(hw.events, "INTF1_STOP");
    const int sDcs10   = findEventIdx(hw.events, "DCS_TX:dsi0:0x10");
    const int sDsiUlps = findEventIdx(hw.events, "DSI0_CTRL_ULPS_ENTER");
    const int sPhyUlps = findEventIdx(hw.events, "PHY0_ULPS_ENTER");
    const int sUlps1   = findEventIdx(hw.events, "DSI_ULPS_1");
    const int sClkXo   = findEventIdx(hw.events, "MDP_CLK_XO");
    const int sRpmh0   = findEventIdx(hw.events, "RPMH_REL:0x30080=0x1");
    CHECK(sIntf1 >= 0 && sDcs10 > sIntf1 && sDsiUlps == -1 && sPhyUlps > sDcs10);
    CHECK(sUlps1 > sPhyUlps && sClkXo > sUlps1 && sRpmh0 > sClkXo);

    /* ---- WAKE (Stage 3A-2 exact reverse!) ---- */
    hw.events.clear();
    CHECK(tb376fc_disp_ulps_exit_wake(&st, &ops) == TB376FC_DISP_ULPS_OK);
    CHECK(st.state == TB376FC_DISP_ULPS_STATE_AWAKE);
    CHECK(hw.liveDcsAsleep == 0U && hw.liveDsiUlps == 0U && hw.liveBacklight == 1U);
    CHECK(st.mdpClkParked == 0U && st.rpmhReleased == 0U);

    /* Verify saved DSI_PHY0/1 LN0_CFG1, CMN_CTRL2 untouched, LANE_CTRL, resync FIFO, DSI LANE_CTRL bit24 untouched, and MDP_CLK 600M restored! */
    CHECK((hw.phy[0][TB376FC_PHY_REG_CMN_CTRL2 >> 2] & TB376FC_PHY_CMN_CTRL2_ULPS_CLAMP) == 0U);
    CHECK((hw.phy[1][TB376FC_PHY_REG_CMN_CTRL2 >> 2] & TB376FC_PHY_CMN_CTRL2_ULPS_CLAMP) == 0U);
    CHECK(hw.phy[0][TB376FC_PHY_REG_LN0_CFG1 >> 2] == 0x0000005aU);
    CHECK(hw.phy[1][TB376FC_PHY_REG_LN0_CFG1 >> 2] == 0x0000006bU);
    CHECK(hw.phy[0][TB376FC_PHY_REG_LANE_CTRL1 >> 2] == 0U);
    CHECK(hw.phy[0][TB376FC_PHY_REG_LANE_CTRL2 >> 2] == 0U);
    CHECK(hw.phy[0][TB376FC_PHY_REG_LANE_CTRL3 >> 2] == 0U);
    CHECK(hw.phy[0][TB376FC_PHY_REG_RBUF_CTRL >> 2]  == 1U);
    CHECK(hw.dsi[0][TB376FC_DSI_REG_LANE_CTRL >> 2]  == TB376FC_DSI_LANE_CTRL_CLK_HS_FORCE);
    CHECK(hw.dsi[1][TB376FC_DSI_REG_LANE_CTRL >> 2]  == TB376FC_DSI_LANE_CTRL_CLK_HS_FORCE);
    CHECK(hw.dispCc[TB376FC_DISPCC_REG_MDP_CFG_RCGR >> 2] == TB376FC_DISPCC_MDP_CFG_600MHZ_VAL);

    /* Strict reverse order: RPMH_RESTORE < MDP_CLK_600M < PHY_EXIT < DSI_ULPS_0 < DCS 0x11 < 120ms < DCS 0x29 < INTF_START < GC_PROMO < BL_ON < DCS_ASLEEP_0 < TOUCH_WAKE */
    const int wRpmh    = findEventIdx(hw.events, "RPMH_RESTORE");
    const int wClk600  = findEventIdx(hw.events, "MDP_CLK_600M");
    const int wPhyExit = findEventIdx(hw.events, "PHY0_ULPS_EXIT");
    const int wDsiExit = findEventIdx(hw.events, "DSI0_CTRL_ULPS_EXIT");
    const int wUlps0   = findEventIdx(hw.events, "DSI_ULPS_0");
    const int wDcs11   = findEventIdx(hw.events, "DCS_TX:dsi0:0x11");
    const int wWait120 = findEventIdx(hw.events, "SLEEP_MS:120");
    const int wDcs29   = findEventIdx(hw.events, "DCS_TX:dsi0:0x29");
    const int wIntf1   = findEventIdx(hw.events, "INTF1_START");
    const int wGcPromo = findEventIdx(hw.events, "GC_PROMO_RESTORE");
    const int wBlOn    = findEventIdx(hw.events, "BL_ON");
    const int wDcs0    = findEventIdx(hw.events, "DCS_ASLEEP_0");
    const int wTouchWk = findEventIdx(hw.events, "TOUCH_WAKE");

    CHECK(wRpmh >= 0 && wClk600 > wRpmh && wPhyExit > wClk600);
    CHECK(wDsiExit == -1 && wUlps0 > wPhyExit && wDcs11 > wUlps0);
    CHECK(wWait120 > wDcs11 && wDcs29 > wWait120 && wIntf1 > wDcs29);
    CHECK(wGcPromo > wIntf1 && wBlOn > wGcPromo && wDcs0 > wBlOn && wTouchWk > wDcs0);
}

static void testSuite4RpmhAndUlpsBeforeDcsInvariant() {
    FakeDisplayHw hw;
    hw.resetLiveAwake();
    Tb376fcDispUlpsState st;
    tb376fc_disp_ulps_init(&st, TB376FC_DISP_A1_STAGE_3A2);
    Tb376fcDispUlpsHwOps ops = makeOps(&hw);

    /* Attempt DCS while RPMh is still released -> MUST REJECT with 0 DSI writes! */
    st.rpmhReleased = 1U;
    CHECK(tb376fc_disp_ulps_tx_dcs_short0_dual(&st, &ops, TB376FC_MIPI_DCS_SLEEP_OUT, 0U) == TB376FC_DISP_ULPS_ERR_BAD_ORDER);
    CHECK(hw.dsiWrites == 0U && st.orderViolations >= 1U);

    /* Attempt DCS while DSI ULPS is still active -> MUST REJECT with 0 DSI writes! */
    st.rpmhReleased = 0U;
    st.dsiUlps = 1U;
    CHECK(tb376fc_disp_ulps_tx_dcs_short0_dual(&st, &ops, TB376FC_MIPI_DCS_SLEEP_OUT, 0U) == TB376FC_DISP_ULPS_ERR_BAD_ORDER);
    CHECK(hw.dsiWrites == 0U);

    /* Attempt DCS while MDP_CLK is still parked at XO -> MUST REJECT with 0 DSI writes! */
    st.dsiUlps = 0U;
    st.mdpClkParked = 1U;
    CHECK(tb376fc_disp_ulps_tx_dcs_short0_dual(&st, &ops, TB376FC_MIPI_DCS_SLEEP_OUT, 0U) == TB376FC_DISP_ULPS_ERR_BAD_ORDER);
    CHECK(hw.dsiWrites == 0U);

    /* Once RPMh restored + MDP_CLK restored + ULPS exited -> DCS succeeds! */
    st.mdpClkParked = 0U;
    CHECK(tb376fc_disp_ulps_tx_dcs_short0_dual(&st, &ops, TB376FC_MIPI_DCS_SLEEP_OUT, 0U) == TB376FC_DISP_ULPS_OK);
    CHECK(hw.dsiWrites > 0U);
}

static void testSuite5ForbiddenSharedRailsAndPhysicalFirewall() {
    FakeDisplayHw hw;
    hw.resetLiveAwake();
    Tb376fcDispUlpsState st;
    tb376fc_disp_ulps_init(&st, TB376FC_DISP_A1_STAGE_3A2);
    Tb376fcDispUlpsHwOps ops = makeOps(&hw);

    /* ALL shared rails MUST be structurally rejected with 0 RPMh commands sent! */
    const uint32_t forbiddenRails[] = {
        TB376FC_DISP_RPMH_FORBIDDEN_LDOB2,   /* 0x40500 shared UFS/USB/DSI/DP/CSIPHY */
        TB376FC_DISP_RPMH_FORBIDDEN_LDOB4,   /* 0x40e00 shared UFS/USB/DSI/DP/CSIPHY */
        TB376FC_DISP_RPMH_FORBIDDEN_MXC_LVL, /* 0x300a0 shared SoC/VPU/Camera */
        TB376FC_DISP_RPMH_FORBIDDEN_VRM_MXC, /* 0x43600 vrm.mxc */
        TB376FC_DISP_RPMH_FORBIDDEN_MX_LVL,  /* 0x30010 shared Audio/Tier-4 */
        TB376FC_DISP_RPMH_FORBIDDEN_CX_LVL,  /* 0x30000 Tier-4 */
        TB376FC_DISP_RPMH_FORBIDDEN_XO_LVL,  /* 0x300e0 Tier-4 */
        UINT32_C(0x00040400),                /* ldob1 */
        UINT32_C(0x00050010),                /* SN0 */
        UINT32_C(0xdeadbeef)
    };
    for (uint32_t addr : forbiddenRails) {
        CHECK(!tb376fc_disp_ulps_is_allowed_release_rpmh(addr));
        CHECK(tb376fc_disp_ulps_rpmh_send_release(&st, &ops, addr, 0U, true) == TB376FC_DISP_ULPS_ERR_FORBIDDEN_RAIL);
    }
    CHECK(hw.rpmhCmdCount == 0U);
    CHECK(st.forbiddenRejects == sizeof(forbiddenRails) / sizeof(forbiddenRails[0]));

    /* ONLY display-exclusive allowlist passes */
    CHECK(tb376fc_disp_ulps_is_allowed_release_rpmh(TB376FC_DISP_RPMH_MMCX_LVL));
    CHECK(tb376fc_disp_ulps_is_allowed_release_rpmh(TB376FC_DISP_RPMH_BCM_MC0));
    CHECK(tb376fc_disp_ulps_is_allowed_release_rpmh(TB376FC_DISP_RPMH_BCM_SH0));
    CHECK(tb376fc_disp_ulps_is_allowed_release_rpmh(TB376FC_DISP_RPMH_BCM_MM0));

    /* Forbidden PA firewall: disp_rdump, splash, TLMM [0x0f000000..0x0f200000), high DRAM, wraparound */
    CHECK(tb376fc_disp_ulps_is_forbidden_pa(UINT64_C(0xfc800000), 0x1000ULL));
    CHECK(tb376fc_disp_ulps_is_forbidden_pa(UINT64_C(0xfcfff000), 0x2000ULL));
    CHECK(tb376fc_disp_ulps_is_forbidden_pa(UINT64_C(0x0f000000), 0x1000ULL));
    CHECK(tb376fc_disp_ulps_is_forbidden_pa(UINT64_C(0x0f0ff000), 0x2000ULL));
    CHECK(tb376fc_disp_ulps_is_forbidden_pa(UINT64_C(0x0f102000), 0x1000ULL)); /* BL_EN */
    CHECK(tb376fc_disp_ulps_is_forbidden_pa(UINT64_C(0x0f10a000), 0x1000ULL)); /* VEEN */
    CHECK(tb376fc_disp_ulps_is_forbidden_pa(UINT64_C(0x0f10b000), 0x1000ULL)); /* VDDP */
    CHECK(tb376fc_disp_ulps_is_forbidden_pa(UINT64_C(0x0f13a000), 0x1000ULL)); /* VDDI */
    CHECK(tb376fc_disp_ulps_is_forbidden_pa(UINT64_C(0x0f1bd000), 0x1000ULL)); /* TP_RST */
    CHECK(tb376fc_disp_ulps_is_forbidden_pa(TB376FC_DISP_PA_GPIO14_RESET, 0x2000ULL)); /* Oversized */
    CHECK(!tb376fc_disp_ulps_is_forbidden_pa(TB376FC_DISP_PA_GPIO14_RESET, 0x1000ULL)); /* Exact GPIO14 wake reset */
    CHECK(tb376fc_disp_ulps_is_forbidden_pa(UINT64_C(0x9f4110000), 0x1000ULL));
    CHECK(tb376fc_disp_ulps_is_forbidden_pa(UINT64_C(0x0ae94000), 0ULL));
    CHECK(tb376fc_disp_ulps_is_forbidden_pa(UINT64_MAX - 0x100ULL, 0x1000ULL));

    /* All legitimate Display / DSI / PHY / DISP_CC / APPS_RSC PAs pass */
    CHECK(!tb376fc_disp_ulps_is_forbidden_pa(TB376FC_DISP_PA_CTL0, 0x1000ULL));
    CHECK(!tb376fc_disp_ulps_is_forbidden_pa(TB376FC_DISP_PA_INTF1, 0x1000ULL));
    CHECK(!tb376fc_disp_ulps_is_forbidden_pa(TB376FC_DISP_PA_INTF2, 0x1000ULL));
    CHECK(!tb376fc_disp_ulps_is_forbidden_pa(TB376FC_DISP_PA_DSI0, 0x1000ULL));
    CHECK(!tb376fc_disp_ulps_is_forbidden_pa(TB376FC_DISP_PA_DSI_PHY0, 0x1000ULL));
    CHECK(!tb376fc_disp_ulps_is_forbidden_pa(TB376FC_DISP_PA_DSI1, 0x1000ULL));
    CHECK(!tb376fc_disp_ulps_is_forbidden_pa(TB376FC_DISP_PA_DSI_PHY1, 0x1000ULL));
    CHECK(!tb376fc_disp_ulps_is_forbidden_pa(TB376FC_DISP_PA_DISP_CC, 0x10000ULL));
    CHECK(!tb376fc_disp_ulps_is_forbidden_pa(TB376FC_DISP_PA_APPS_RSC_DRV2, 0x10000ULL));
}

static void testSuite6IdempotencyCyclesAndFailSafeRecovery() {
    FakeDisplayHw hw;
    hw.resetLiveAwake();
    Tb376fcDispUlpsState st;
    tb376fc_disp_ulps_init(&st, TB376FC_DISP_A1_STAGE_3A2);
    Tb376fcDispUlpsHwOps ops = makeOps(&hw);

    /* 10 consecutive full Stage 3A-2 sleep/wake cycles + idempotency checks */
    for (uint32_t c = 0U; c < 10U; ++c) {
        CHECK(tb376fc_disp_ulps_enter_sleep(&st, &ops) == TB376FC_DISP_ULPS_OK);
        /* Second enter_sleep while asleep is an idempotent no-op */
        const size_t evAfterSleep = hw.events.size();
        CHECK(tb376fc_disp_ulps_enter_sleep(&st, &ops) == TB376FC_DISP_ULPS_OK);
        CHECK(hw.events.size() == evAfterSleep);

        CHECK(tb376fc_disp_ulps_exit_wake(&st, &ops) == TB376FC_DISP_ULPS_OK);
        /* Second exit_wake while awake is an idempotent no-op */
        const size_t evAfterWake = hw.events.size();
        CHECK(tb376fc_disp_ulps_exit_wake(&st, &ops) == TB376FC_DISP_ULPS_OK);
        CHECK(hw.events.size() == evAfterWake);

        CHECK(hw.phy[0][TB376FC_PHY_REG_LN0_CFG1 >> 2] == 0x0000005aU);
        CHECK(hw.phy[1][TB376FC_PHY_REG_LN0_CFG1 >> 2] == 0x0000006bU);
    }
    CHECK(st.dcsSleeps == 10U && st.dcsWakes == 10U);
    CHECK(st.ulpsEntries == 10U && st.ulpsExits == 10U);
    CHECK(st.rpmhReleases == 10U && st.rpmhRestores == 10U);
    CHECK(st.errors == 0U && st.orderViolations == 0U);

    /* Fail-safe: DCS timeout aborts BEFORE ULPS/RPMh release, and wake recovers cleanly */
    hw.resetLiveAwake();
    tb376fc_disp_ulps_init(&st, TB376FC_DISP_A1_STAGE_3A2);
    hw.forceDcsHang = true;
    CHECK(tb376fc_disp_ulps_enter_sleep(&st, &ops) == TB376FC_DISP_ULPS_ERR_DCS_TIMEOUT);
    CHECK(st.dsiUlps == 0U && st.rpmhReleased == 0U && hw.liveDsiUlps == 0U);
    CHECK(st.errors == 1U);

    hw.forceDcsHang = false;
    CHECK(tb376fc_disp_ulps_exit_wake(&st, &ops) == TB376FC_DISP_ULPS_OK);
    CHECK(st.state == TB376FC_DISP_ULPS_STATE_AWAKE && hw.liveDcsAsleep == 0U && hw.liveBacklight == 1U);

    /* RC6: Verify sleep teardown transitions liveDcsAsleep 0->1 BEFORE DCS/ULPS completes
     * (so keeping panel_powered=1 until tb376fc_disp_ulps_enter_sleep returns gives an unambiguous
     * sleep-in-progress window), and clears liveDcsAsleep 1->0 cleanly on wake. */
    hw.resetLiveAwake();
    tb376fc_disp_ulps_init(&st, TB376FC_DISP_A1_STAGE_3A2);
    CHECK(hw.liveDcsAsleep == 0U);
    CHECK(tb376fc_disp_ulps_enter_sleep(&st, &ops) == TB376FC_DISP_ULPS_OK);
    CHECK(hw.liveDcsAsleep == 1U && hw.liveDsiUlps == 1U && hw.liveBacklight == 0U);
    const int dcsAsleepIdx = findEventIdx(hw.events, "DCS_ASLEEP_1");
    const int dcsOffIdx = findEventIdx(hw.events, "DCS_TX:dsi0:0x28");
    const int dcsSlpIdx = findEventIdx(hw.events, "DCS_TX:dsi0:0x10");
    CHECK(dcsAsleepIdx >= 0 && dcsAsleepIdx < dcsOffIdx && dcsOffIdx < dcsSlpIdx);
    CHECK(tb376fc_disp_ulps_exit_wake(&st, &ops) == TB376FC_DISP_ULPS_OK);
    CHECK(hw.liveDcsAsleep == 0U && hw.liveDsiUlps == 0U && hw.liveBacklight == 1U);
}

} // namespace

int main() {
    testSuite1BootArgAndLegacyFallback();
    testSuite2Stage3A1OrderingAndTouchContract();
    testSuite3Stage3A2FullUlpsRpmhAndExactReverseWake();
    testSuite4RpmhAndUlpsBeforeDcsInvariant();
    testSuite5ForbiddenSharedRailsAndPhysicalFirewall();
    testSuite6IdempotencyCyclesAndFailSafeRecovery();
    std::printf("PASS [test_disp_ulps]: 6/6 suites (%d checks, ASan+UBSan clean)\n", gChecks);
    return 0;
}
