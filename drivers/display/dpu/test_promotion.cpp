// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan unit test suite for Lenovo TB376FC (W1-A2):
// Adaptive Pure-VFP ProMotion (60<->120 Hz + Stylus 120 Hz Boost + 30 Hz opt-in)
// & Synchronized VSync PLL Re-Anchor + Underrun/Skew Auto-Fallback Watchdog.
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "Tb376fcDisplayCore.h"
#include "Tb376fcDpuPcc.h"
#include "Tb376fcProMotion.h"

namespace {

static int gPassed = 0;

static void check(bool cond, const char *msg, int line) {
    if (!cond) {
        std::fprintf(stderr, "FAIL [line %d]: %s\n", line, msg);
        std::exit(1);
    }
}
#define CHECK(expr) check((expr), #expr, __LINE__)

struct MockDpuHw {
    uint32_t dsi[2][0x400 / 4];
    uint32_t intf[2][0x500 / 4];
    uint32_t ctl0[0x200 / 4];
    uint32_t irqMaskCalls;
    uint32_t irqRestoreCalls;
    uint32_t delayUsTotal;
    uint32_t dsbStCalls;
    uint32_t dsbSyCalls;
    bool     irqMasked;
    uint32_t lineStepPerRead;

    void reset() {
        std::memset(this, 0, sizeof(*this));
        // Seed initial 120 Hz H-timing & V-timing + PCC/GC DSPP flush sentinel
        for (uint32_t i = 0; i < 2; ++i) {
            dsi[i][0x024 / 4]  = 0x024f003fU; // DSI_VIDEO_MODE_ACTIVE_H (MUST NOT CHANGE)
            dsi[i][0x028 / 4]  = 0x08c40036U; // DSI_VIDEO_MODE_ACTIVE_V (MUST NOT CHANGE)
            dsi[i][0x02c / 4]  = TB376FC_PROMO_DSI_TOT_120HZ;
            intf[i][0x000 / 4] = 1U;
            intf[i][0x004 / 4] = 0x80800000U;
            intf[i][0x008 / 4] = 0x02700010U; // INTF_HSYNC_CTL (MUST NOT CHANGE)
            intf[i][0x00c / 4] = TB376FC_PROMO_INTF_VP_120HZ;
            intf[i][0x028 / 4] = 0x01d80036U; // INTF_DISPLAY_HCTL (MUST NOT CHANGE)
            intf[i][0x0ac / 4] = 100U;        // INTF_FRAME_COUNT
            intf[i][0x0b0 / 4] = 900U;        // INTF_LINE_COUNT (safe mid-active)
            intf[i][0x170 / 4] = TB376FC_PROMO_INTF_PFS_120HZ;
            intf[i][0x420 / 4] = TB376FC_PROMO_INTF_DR_120HZ;
        }
        // Plant DSPP0/1 flush sentinel to verify ProMotion NEVER touches DSPP PCC/GC!
        ctl0[TB376FC_DPU_CTL_DSPP0_FL_OFF / 4] = 0x00000030U;
        ctl0[TB376FC_DPU_CTL_DSPP1_FL_OFF / 4] = 0x00000030U;
    }

    static uint32_t rdDsi(void *ctx, uint32_t idx, uint32_t off) {
        auto *m = static_cast<MockDpuHw *>(ctx);
        return (idx < 2U && (off >> 2) < (0x400 / 4)) ? m->dsi[idx][off >> 2] : 0U;
    }
    static void wrDsi(void *ctx, uint32_t idx, uint32_t off, uint32_t val) {
        auto *m = static_cast<MockDpuHw *>(ctx);
        if (idx < 2U && (off >> 2) < (0x400 / 4)) m->dsi[idx][off >> 2] = val;
    }
    static uint32_t rdIntf(void *ctx, uint32_t idx, uint32_t off) {
        auto *m = static_cast<MockDpuHw *>(ctx);
        if (idx >= 2U || (off >> 2) >= (0x500 / 4)) return 0U;
        uint32_t v = m->intf[idx][off >> 2];
        if (off == TB376FC_PROMO_INTF_REG_LCNT && m->lineStepPerRead > 0U && idx == 0U) {
            m->intf[0][off >> 2] = (v + m->lineStepPerRead) % 2440U;
        }
        return v;
    }
    static void wrIntf(void *ctx, uint32_t idx, uint32_t off, uint32_t val) {
        auto *m = static_cast<MockDpuHw *>(ctx);
        if (idx < 2U && (off >> 2) < (0x500 / 4)) m->intf[idx][off >> 2] = val;
    }
    static uint32_t rdCtl0(void *ctx, uint32_t off) {
        auto *m = static_cast<MockDpuHw *>(ctx);
        return ((off >> 2) < (0x200 / 4)) ? m->ctl0[off >> 2] : 0U;
    }
    static void wrCtl0(void *ctx, uint32_t off, uint32_t val) {
        auto *m = static_cast<MockDpuHw *>(ctx);
        if ((off >> 2) < (0x200 / 4)) m->ctl0[off >> 2] = val;
    }
    static void dsbSt(void *ctx) { static_cast<MockDpuHw *>(ctx)->dsbStCalls++; }
    static void dsbSy(void *ctx) { static_cast<MockDpuHw *>(ctx)->dsbSyCalls++; }
    static void delayUs(void *ctx, uint32_t us) { static_cast<MockDpuHw *>(ctx)->delayUsTotal += us; }
    static uint32_t irqDisable(void *ctx) {
        auto *m = static_cast<MockDpuHw *>(ctx);
        m->irqMaskCalls++;
        const uint32_t prev = m->irqMasked ? 0U : 1U;
        m->irqMasked = true;
        return prev;
    }
    static void irqRestore(void *ctx, uint32_t tok) {
        auto *m = static_cast<MockDpuHw *>(ctx);
        m->irqRestoreCalls++;
        m->irqMasked = (tok == 0U);
    }

    Tb376fcPromoHwOps ops() {
        Tb376fcPromoHwOps o = {
            this, rdDsi, wrDsi, rdIntf, wrIntf, rdCtl0, wrCtl0,
            dsbSt, dsbSy, delayUs, irqDisable, irqRestore
        };
        return o;
    }
};

// Test 1: Pure-VFP 30/60/120 Hz register exact hex parity + opt-in 144 Hz custom descriptor
static void test_timing_tables() {
    Tb376fcPromoVfpTiming t120 = {}, t60 = {}, t30 = {}, tBad = {};
    CHECK(tb376fc_promo_get_vfp_timing(120U, &t120));
    CHECK(t120.htotalPclk == 624U && t120.vtotal == 2440U && t120.isPureVfp == 1U);
    CHECK(t120.dsiTotal == 0x0987026fU);
    CHECK(t120.intfVp   == 0x00173b80U);
    CHECK(t120.intfPfs  == 0x00173911U);
    CHECK(t120.intfDr   == 0x00000987U);
    CHECK(t120.intfVp   == t120.htotalPclk * t120.vtotal);
    CHECK(t120.intfDr   == t120.vtotal - 1U);
    CHECK(t120.dsiTotal == (((t120.vtotal - 1U) << 16) | (t120.htotalPclk - 1U)));

    CHECK(tb376fc_promo_get_vfp_timing(60U, &t60));
    CHECK(t60.htotalPclk == 624U && t60.vtotal == 4880U && t60.isPureVfp == 1U);
    CHECK(t60.dsiTotal == 0x130f026fU);
    CHECK(t60.intfVp   == 0x002e7700U);
    CHECK(t60.intfPfs  == 0x002e7491U);
    CHECK(t60.intfDr   == 0x0000130fU);
    CHECK(t60.intfVp   == t60.htotalPclk * t60.vtotal);

    CHECK(tb376fc_promo_get_vfp_timing(30U, &t30));
    CHECK(t30.htotalPclk == 624U && t30.vtotal == 9760U && t30.isPureVfp == 1U);
    CHECK(t30.dsiTotal == 0x261f026fU);
    CHECK(t30.intfVp   == 0x005cee00U);
    CHECK(t30.intfPfs  == 0x005ceb91U);
    CHECK(t30.intfDr   == 0x0000261fU);
    CHECK(t30.intfVp   == t30.htotalPclk * t30.vtotal);

    // 144 Hz MUST NEVER be accepted as Pure-VFP!
    CHECK(!tb376fc_promo_get_vfp_timing(144U, &tBad));
    CHECK(!tb376fc_promo_get_vfp_timing(90U, &tBad));
    CHECK(!tb376fc_promo_get_vfp_timing(0U, &tBad));

    // Opt-in experimental 144 Hz custom descriptor parity check
    Tb376fcPromoCustom144Timing c144 = {};
    tb376fc_promo_get_144hz_custom_timing(&c144);
    CHECK(c144.hz == 144U && c144.isPureVfp == 0U);
    CHECK(c144.htotalPclk == 560U && c144.vtotal == 2270U);
    CHECK(c144.dsiTotal == 0x08dd022fU);
    CHECK(c144.intfVp   == 0x001365a0U);
    CHECK(c144.intfVp   == c144.htotalPclk * c144.vtotal);
    CHECK(c144.intfDisplayVStart == 54U * c144.htotalPclk);
    CHECK(c144.intfDisplayVEnd   == 2244U * c144.htotalPclk - 1U);
    CHECK(c144.intfPfs  == 0x00136371U);
    CHECK(c144.intfPfs  == c144.intfVp - (c144.htotalPclk - 1U));
    CHECK(c144.intfDr   == 0x000008ddU);
    CHECK(c144.reqMdpClkMhz == 660U && c144.reqMmcxLvl == 7U);
    CHECK(c144.pll0LVal == 0x00440067U && c144.pll0AlphaVal == 0x00002000U);
    ++gPassed;
}

// Test 2: Safe mid-active line window & circular skew
static void test_safe_window_and_skew() {
    CHECK(!tb376fc_promo_line_in_safe_window(0U, 2440U));
    CHECK(!tb376fc_promo_line_in_safe_window(349U, 2440U));
    CHECK(tb376fc_promo_line_in_safe_window(350U, 2440U));
    CHECK(tb376fc_promo_line_in_safe_window(2050U, 2440U));
    CHECK(!tb376fc_promo_line_in_safe_window(2051U, 2440U));
    CHECK(!tb376fc_promo_line_in_safe_window(2439U, 2440U));

    CHECK(tb376fc_promo_line_in_safe_window(350U, 4880U));
    CHECK(tb376fc_promo_line_in_safe_window(4490U, 4880U));
    CHECK(!tb376fc_promo_line_in_safe_window(4491U, 4880U));

    CHECK(tb376fc_promo_line_in_safe_window(9370U, 9760U));
    CHECK(!tb376fc_promo_line_in_safe_window(9371U, 9760U));

    // Circular wrap skew across VTotal rollover
    CHECK(tb376fc_promo_circular_skew(2439U, 0U, 2440U) == 1U);
    CHECK(tb376fc_promo_circular_skew(2U, 2438U, 2440U) == 4U);
    CHECK(tb376fc_promo_circular_skew(1000U, 1005U, 2440U) == 5U);
    ++gPassed;
}

// Test 3: Hysteresis FSM (wake hold -> idle drop to 60 -> 1 Hz cursor zero ping-pong -> touch boost -> flip burst)
static void test_hysteresis_and_cursor_stability() {
    Tb376fcPromoState st = {};
    tb376fc_promo_init(&st, TB376FC_PROMO_MODE_60_120, 120U, 1U, 1000ULL, nullptr);
    CHECK(st.fsmState == TB376FC_PROMO_STATE_HIGH_120);

    Tb376fcPromoInputs in = {};
    Tb376fcPromoDecision dec = {};
    in.panelPowered = 1U;

    // During 2500 ms minHighDwellMs (DISP-PACING-04, > 2000 ms wake hold), MUST stay at 120 Hz
    in.nowMs = 3499ULL;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 0U && dec.targetHz == 120U);

    // At 3500 ms (>= 2500 ms minHighDwellMs, >= 2000 ms wake hold, >= 1500 ms touch hold, >= 1000 ms flip idle): drop to 60 Hz!
    in.nowMs = 3500ULL;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 60U && dec.reason == TB376FC_PROMO_REASON_IDLE_DROP);
    tb376fc_promo_on_switch_committed(&st, 60U, dec.reason, 10U, 0U, 0U, in.nowMs);
    st.dbClearPending = 0U;
    CHECK(st.currentHz == 60U && st.fsmState == TB376FC_PROMO_STATE_LOW_60 && st.switchesTo60 == 1U);

    // Simulate 10 seconds of 1 Hz cursor blinks (single flip every 1000 ms): ZERO ping-pong!
    for (uint32_t s = 1; s <= 10; ++s) {
        in.nowMs = 3500ULL + s * 1000ULL;
        in.flipCount = s;
        tb376fc_promo_step(&st, &in, &dec);
        CHECK(dec.needSwitch == 0U && dec.targetHz == 60U);
    }

    // Also simulate 2 Hz caret blink (500 ms): ZERO ping-pong at 60 Hz!
    for (uint32_t k = 1; k <= 6; ++k) {
        in.nowMs += 500ULL;
        in.flipCount += 1U;
        tb376fc_promo_step(&st, &in, &dec);
        CHECK(dec.needSwitch == 0U && dec.targetHz == 60U);
    }

    // Now fire a touch event -> immediate (< 1 frame) ramp-up to 120 Hz!
    in.nowMs += 16ULL;
    in.touchSeq = 1U;
    in.touchCount = 1U;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 120U && dec.reason == TB376FC_PROMO_REASON_TOUCH);
    tb376fc_promo_on_switch_committed(&st, 120U, dec.reason, 50U, 0U, 0U, in.nowMs);
    st.dbClearPending = 0U;
    CHECK(st.switchesTo120 == 1U);

    // Lift finger: MUST hold 120 Hz for full 2500 ms minHighDwellMs (DISP-PACING-04)
    in.touchCount = 0U;
    in.nowMs += 2499ULL;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 0U && dec.targetHz == 120U);

    in.nowMs += 1ULL; // 2500 ms dwell & >= 1500 ms post-touch & >= 1000 ms flip idle -> drop back to 60 Hz
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 60U);
    tb376fc_promo_on_switch_committed(&st, 60U, dec.reason, 80U, 0U, 0U, in.nowMs);
    st.dbClearPending = 0U;

    // Flip burst (>= 2 flips within 40 ms) without touch -> immediate ramp to 120 Hz!
    in.nowMs += 100ULL;
    in.flipCount += 1U;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 0U);
    in.nowMs += 16ULL;
    in.flipCount += 1U;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 120U && dec.reason == TB376FC_PROMO_REASON_FLIP_BURST);
    ++gPassed;
}

// Test 4: Steady 30 fps video playback ramps down 120 -> 60 Hz after 16 consecutive slow frames
static void test_steady_30fps_video_rampdown() {
    Tb376fcPromoState st = {};
    tb376fc_promo_init(&st, TB376FC_PROMO_MODE_60_120, 120U, 1U, 0ULL, nullptr);
    Tb376fcPromoInputs in = {};
    Tb376fcPromoDecision dec = {};
    in.panelPowered = 1U;

    // Advance past 2500 ms minHighDwellMs with 30 fps flips every 33 ms (~76 frames = 2508 ms)
    bool droppedForVideo = false;
    for (uint32_t f = 1; f <= 85; ++f) {
        in.nowMs = f * 33ULL;
        in.flipCount = f;
        tb376fc_promo_step(&st, &in, &dec);
        if (dec.needSwitch == 1U) {
            CHECK(dec.targetHz == 60U);
            CHECK(dec.reason == TB376FC_PROMO_REASON_LOW_FPS_VID);
            CHECK(in.nowMs >= 2500ULL);
            tb376fc_promo_on_switch_committed(&st, 60U, dec.reason, f, 0U, 0U, in.nowMs);
            st.dbClearPending = 0U;
            droppedForVideo = true;
            break;
        }
    }
    CHECK(droppedForVideo);
    // Continue 60 frames (2 s) of steady 30 fps playback at 60 Hz (even with +/-4 ms jitter: 29..37 ms):
    // MUST stay rock-solid at 60 Hz with ZERO ping-pong back to 120 Hz!
    for (uint32_t k = 0; k < 60; ++k) {
        const uint64_t jitteredDt = (k & 1U) ? 29ULL : 37ULL;
        in.nowMs += jitteredDt;
        in.flipCount += 1U;
        tb376fc_promo_step(&st, &in, &dec);
        CHECK(dec.needSwitch == 0U && dec.targetHz == 60U && st.currentHz == 60U);
    }
    // Now a 60 fps UI animation starts (2 flips 16 ms apart) -> immediate ramp back to 120 Hz!
    in.nowMs += 16ULL;
    in.flipCount += 1U;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 120U && dec.reason == TB376FC_PROMO_REASON_FLIP_BURST);
    ++gPassed;
}

// Test 5: AP501U Stylus 120 Hz Boost (W1-S1 tb376fc_touch_stylus_active synergy)
static void test_stylus_120hz_boost() {
    Tb376fcPromoState st = {};
    tb376fc_promo_init(&st, TB376FC_PROMO_MODE_30_60_120, 120U, 1U, 0ULL, nullptr);
    Tb376fcPromoInputs in = {};
    Tb376fcPromoDecision dec = {};
    in.panelPowered = 1U;

    // Idle down to 60 Hz at 2500 ms (minHighDwellMs)
    in.nowMs = 2500ULL;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 60U);
    tb376fc_promo_on_switch_committed(&st, 60U, dec.reason, 10U, 0U, 0U, in.nowMs);
    st.dbClearPending = 0U;

    // Stylus hovers (stylusActive == 1, touchCount == 0) -> instant 120 Hz boost!
    in.nowMs = 3000ULL;
    in.stylusActive = 1U;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 120U && dec.reason == TB376FC_PROMO_REASON_STYLUS);
    tb376fc_promo_on_switch_committed(&st, 120U, dec.reason, 20U, 0U, 0U, in.nowMs);
    st.dbClearPending = 0U;
    CHECK(st.stylusBoosts == 1U);

    // Keep stylus hovering for 10 seconds with zero flips: MUST stay locked at 120 Hz!
    for (uint32_t t = 1; t <= 10; ++t) {
        in.nowMs = 3000ULL + t * 1000ULL;
        in.stylusActive = 1U;
        tb376fc_promo_step(&st, &in, &dec);
        CHECK(dec.needSwitch == 0U && dec.targetHz == 120U && st.currentHz == 120U);
    }

    // Stylus exits range: MUST hold 120 Hz for 1500 ms stylusHoldMs, then decay to 60 Hz
    in.stylusActive = 0U;
    in.nowMs += 1499ULL;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 0U && dec.targetHz == 120U);

    in.nowMs += 1ULL;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 60U);
    tb376fc_promo_on_switch_committed(&st, 60U, dec.reason, 60U, 0U, 0U, in.nowMs);
    st.dbClearPending = 0U;

    // Mode 2 static reading -> drops 60 -> 30 Hz after 5000 ms quiet
    in.nowMs += 5000ULL;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 30U && dec.reason == TB376FC_PROMO_REASON_STATIC_30);
    tb376fc_promo_on_switch_committed(&st, 30U, dec.reason, 90U, 0U, 0U, in.nowMs);
    st.dbClearPending = 0U;
    CHECK(st.switchesTo30 == 1U && st.fsmState == TB376FC_PROMO_STATE_LOW_30);

    // Stylus enters hover from 30 Hz -> jumps directly 30 -> 120 Hz!
    in.nowMs += 33ULL;
    in.stylusActive = 1U;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 120U && dec.reason == TB376FC_PROMO_REASON_STYLUS);
    tb376fc_promo_on_switch_committed(&st, 120U, dec.reason, 95U, 0U, 0U, in.nowMs);
    CHECK(st.stylusBoosts == 2U);
    ++gPassed;
}

// Test 6: Kill-switch (mode 0) & serialization against swapInFlight / dbClearPending (zero dropped boosts)
static void test_killswitch_and_deferred_serialization() {
    // Mode 0 kill-switch: stays fixed 120 Hz forever
    Tb376fcPromoState st0 = {};
    tb376fc_promo_init(&st0, TB376FC_PROMO_MODE_OFF, 120U, 1U, 0ULL, nullptr);
    Tb376fcPromoInputs in = {};
    Tb376fcPromoDecision dec = {};
    in.panelPowered = 1U;
    in.nowMs = 60000ULL;
    tb376fc_promo_step(&st0, &in, &dec);
    CHECK(dec.needSwitch == 0U && dec.targetHz == 120U && st0.fsmState == TB376FC_PROMO_STATE_OFF);

    // Mode 1: deferred boost when swapInFlight == 1 MUST NOT be dropped after finger lifts!
    Tb376fcPromoState st1 = {};
    tb376fc_promo_init(&st1, TB376FC_PROMO_MODE_60_120, 120U, 1U, 0ULL, nullptr);
    in.nowMs = 3000ULL;
    tb376fc_promo_step(&st1, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 60U);
    tb376fc_promo_on_switch_committed(&st1, 60U, dec.reason, 10U, 0U, 0U, in.nowMs);

    // Touch arrives while BOTH dbClearPending==1 AND swapInFlight==1
    in.nowMs = 3020ULL;
    in.touchSeq = 1U;
    in.touchCount = 1U;
    in.swapInFlight = 1U;
    tb376fc_promo_step(&st1, &in, &dec);
    CHECK(dec.needSwitch == 0U && dec.deferredBusy == 1U && dec.targetHz == 120U);
    CHECK(st1.pendingTargetHz == 120U && st1.pendingReason == TB376FC_PROMO_REASON_TOUCH);

    // Next tick: finger already lifted (touchCount=0, touchSeq unchanged), dbClear & swap now clear!
    in.nowMs = 3060ULL;
    in.touchCount = 0U;
    in.swapInFlight = 0U;
    st1.dbClearPending = 0U;
    tb376fc_promo_step(&st1, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 120U && dec.reason == TB376FC_PROMO_REASON_TOUCH);

    // Test explicit tb376fc_promo_on_switch_deferred (if hw_commit_vfp rolled past safe window)
    tb376fc_promo_on_switch_deferred(&st1, 120U, TB376FC_PROMO_REASON_TOUCH);
    in.nowMs = 3076ULL;
    tb376fc_promo_step(&st1, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 120U);
    ++gPassed;
}

// Test 7: Mock DPU hardware commit + Phase B DB clear (H-timing & DSPP PCC/GC 0x30 untouched!)
static void test_hw_commit_and_db_clear() {
    MockDpuHw hw;
    hw.reset();
    Tb376fcPromoHwOps ops = hw.ops();
    const uint32_t cfg[2] = { 0x80800000U, 0x80800000U };

    // First verify safe window wait works when line starts in VBlank rollover (line=2420)
    hw.intf[0][TB376FC_PROMO_INTF_REG_LCNT / 4] = 2420U;
    hw.lineStepPerRead = 200U; // Advances past 0 into line 380 within 2 reads
    uint32_t anchor = 0U;
    CHECK(tb376fc_promo_hw_commit_vfp(&ops, 2440U, 60U, cfg, 6U, &anchor));
    CHECK(anchor == 100U);
    CHECK(!hw.irqMasked && hw.irqMaskCalls == hw.irqRestoreCalls && hw.irqMaskCalls >= 1U);

    // Verify ONLY the 4 VFP registers + DB/FLUSH + CTL0_INTF/CTL0_FLUSH updated
    for (uint32_t i = 0; i < 2; ++i) {
        CHECK(hw.dsi[i][TB376FC_PROMO_DSI_REG_TDB_MODE / 4] == 1U);
        CHECK(hw.dsi[i][TB376FC_PROMO_DSI_REG_TOTAL / 4]    == TB376FC_PROMO_DSI_TOT_60HZ);
        CHECK(hw.dsi[i][TB376FC_PROMO_DSI_REG_TFLUSH / 4]   == 1U);
        CHECK(hw.intf[i][TB376FC_PROMO_INTF_REG_VP / 4]     == TB376FC_PROMO_INTF_VP_60HZ);
        CHECK(hw.intf[i][TB376FC_PROMO_INTF_REG_PFS / 4]    == TB376FC_PROMO_INTF_PFS_60HZ);
        CHECK(hw.intf[i][TB376FC_PROMO_INTF_REG_DR / 4]     == TB376FC_PROMO_INTF_DR_60HZ);
        CHECK(hw.intf[i][TB376FC_PROMO_INTF_REG_CFG / 4]    == 0x80800000U);
        // H-timing and Active-V MUST be 100% untouched!
        CHECK(hw.dsi[i][0x024 / 4]  == 0x024f003fU);
        CHECK(hw.dsi[i][0x028 / 4]  == 0x08c40036U);
        CHECK(hw.intf[i][0x008 / 4] == 0x02700010U);
        CHECK(hw.intf[i][0x028 / 4] == 0x01d80036U);
    }
    CHECK(hw.ctl0[TB376FC_PROMO_CTL0_REG_INTF_FL / 4] == 0x6U);
    CHECK(hw.ctl0[TB376FC_PROMO_CTL0_REG_FLUSH / 4]   == 0x80000003U);
    // CRITICAL -Final invariant: DSPP0/1 PCC+GC (0x30) MUST be completely untouched!
    CHECK(hw.ctl0[TB376FC_DPU_CTL_DSPP0_FL_OFF / 4] == 0x00000030U);
    CHECK(hw.ctl0[TB376FC_DPU_CTL_DSPP1_FL_OFF / 4] == 0x00000030U);

    // Phase B: DB clear MUST NOT happen while CTL0_FLUSH is still pending or < 3 frames elapsed
    Tb376fcPromoState st = {};
    tb376fc_promo_init(&st, TB376FC_PROMO_MODE_60_120, 120U, 1U, 0ULL, nullptr);
    tb376fc_promo_on_switch_committed(&st, 60U, TB376FC_PROMO_REASON_IDLE_DROP, anchor, 0U, 0U, 3000ULL);
    uint32_t skew = 99U;
    CHECK(!tb376fc_promo_hw_try_finish_db_clear(&ops, &st, 4880U, &skew));
    hw.ctl0[TB376FC_PROMO_CTL0_REG_FLUSH / 4] = 0U; // VSync latched
    hw.intf[0][TB376FC_PROMO_INTF_REG_FCNT / 4] = anchor + 2U; // Only 2 frames
    CHECK(!tb376fc_promo_hw_try_finish_db_clear(&ops, &st, 4880U, &skew));

    // At frame anchor + 3 with 1-line dual-DSI skew -> clears DB_MODE=0 and reports skew=1
    hw.lineStepPerRead = 0U;
    hw.intf[0][TB376FC_PROMO_INTF_REG_FCNT / 4] = anchor + 3U;
    hw.intf[0][TB376FC_PROMO_INTF_REG_LCNT / 4] = 1200U;
    hw.intf[1][TB376FC_PROMO_INTF_REG_LCNT / 4] = 1201U;
    CHECK(tb376fc_promo_hw_try_finish_db_clear(&ops, &st, 4880U, &skew));
    CHECK(st.dbClearPending == 0U && skew == 1U);
    CHECK(hw.dsi[0][TB376FC_PROMO_DSI_REG_TDB_MODE / 4] == 0U);
    CHECK(hw.dsi[1][TB376FC_PROMO_DSI_REG_TDB_MODE / 4] == 0U);
    ++gPassed;
}

// Test 8: 1,000 simulated 60<->120 Hz (and 30<->120 Hz) VSync PLL re-anchor transitions
// Verifies 0 PLL unlock spikes (period inside [95%, 105%]), hwHaveLastSample==0, and < 200 us jitter!
static void test_pll_reanchor_1000_transitions() {
    const uint64_t tps = 19200000ULL; // SM8735 19.2 MHz CNTPCT
    // Simulate a panel crystal with +0.18% real frequency offset (120.216 Hz / 60.108 Hz / 30.054 Hz)
    const double lineTicksReal = (double)tps / (120.216 * 2440.0);
    uint32_t curHz = 120U;
    uint32_t hwVtotal = 2440U;
    uint32_t hwLatchLine = 15U;
    uint64_t vsyncInterval = tps / 120ULL;
    uint64_t hwPeriodTicks = (uint64_t)(lineTicksReal * 2440.0 + 0.5);
    uint64_t nowTicks = 10000000ULL;
    uint32_t unlockSpikes = 0U;
    uint64_t maxPhaseJitterUs = 0ULL;

    const uint32_t seq[4] = { 60U, 120U, 30U, 120U };
    for (uint32_t step = 0; step < 1000U; ++step) {
        const uint32_t nextHz = seq[step & 3U];
        const uint32_t curLine = 400U + ((step * 173U) % (hwVtotal - 850U));
        const uint32_t oldVtotal = hwVtotal;
        const uint64_t oldPeriod = hwPeriodTicks;

        Tb376fcPromoPllAnchor anc = {};
        CHECK(tb376fc_promo_reanchor_pll(oldVtotal, oldPeriod, hwLatchLine, nextHz, tps, nowTicks, curLine, &anc));
        CHECK(anc.hwHaveLastSample == 0U);
        CHECK(anc.vsyncHz == nextHz);

        // Verify scaled period stays strictly inside the +/-5% PLL lock window
        const uint64_t lo = (anc.vsyncInterval * 95ULL) / 100ULL;
        const uint64_t hi = (anc.vsyncInterval * 105ULL) / 100ULL;
        if (anc.hwPeriodTicks < lo || anc.hwPeriodTicks > hi) {
            unlockSpikes++;
        }

        // Advance physical hardware scanline to anc.vsyncNext (Frame N ends at oldVtotal, Frame N+1 uses anc.hwVtotal)
        const double dtTicks = (double)(anc.vsyncNext - nowTicks);
        const double totalLinesAdvanced = dtTicks / lineTicksReal;
        const double remOldLines = (double)(oldVtotal - curLine);
        double landedLine = 0.0;
        if (totalLinesAdvanced < remOldLines) {
            landedLine = (double)curLine + totalLinesAdvanced;
        } else {
            double afterRollover = totalLinesAdvanced - remOldLines;
            while (afterRollover >= (double)anc.hwVtotal) afterRollover -= (double)anc.hwVtotal;
            landedLine = afterRollover;
        }
        // Compute circular distance in lines from anc.hwLatchLine
        double errLines = landedLine - (double)anc.hwLatchLine;
        const double halfVt = (double)anc.hwVtotal * 0.5;
        if (errLines >= halfVt) errLines -= (double)anc.hwVtotal;
        if (errLines < -halfVt) errLines += (double)anc.hwVtotal;
        if (errLines < 0.0) errLines = -errLines;
        const uint64_t jitterUs = (uint64_t)((errLines * lineTicksReal * 1000000.0) / (double)tps + 0.5);
        if (jitterUs > maxPhaseJitterUs) maxPhaseJitterUs = jitterUs;

        // Also test near-end wraparound latch line (4 lines before VSync rollover) on odd steps
        if ((step & 1U) == 0U) {
            Tb376fcPromoPllAnchor ancWrap = {};
            const uint32_t preRollLatch = oldVtotal - 4U;
            CHECK(tb376fc_promo_reanchor_pll(oldVtotal, oldPeriod, preRollLatch, nextHz, tps, nowTicks, curLine, &ancWrap));
            CHECK(ancWrap.hwLatchLine == ancWrap.hwVtotal - 4U);
        }

        curHz = nextHz;
        hwVtotal = anc.hwVtotal;
        hwLatchLine = anc.hwLatchLine;
        vsyncInterval = anc.vsyncInterval;
        hwPeriodTicks = anc.hwPeriodTicks;
        nowTicks = anc.vsyncNext;
        (void)curHz;
        (void)vsyncInterval;
    }
    CHECK(unlockSpikes == 0U);
    CHECK(maxPhaseJitterUs < 200ULL);
    ++gPassed;
}

// Test 9: Watchdog auto-fallback latches fixed 120 Hz permanently on underrun OR skew > 4
static void test_watchdog_auto_fallback() {
    // 9a: Underrun delta triggers permanent fault latch (survives sleep/wake!)
    Tb376fcPromoState st = {};
    tb376fc_promo_init(&st, TB376FC_PROMO_MODE_60_120, 120U, 1U, 0ULL, nullptr);
    tb376fc_promo_on_switch_committed(&st, 60U, TB376FC_PROMO_REASON_IDLE_DROP, 10U, 0U, 0U, 3000ULL);
    CHECK(!tb376fc_promo_watchdog_check(&st, 0U, 0U, 2U)); // Clean!
    CHECK(tb376fc_promo_watchdog_check(&st, 1U, 0U, 0U));  // Underrun on INTF1 -> FAULT!
    CHECK(st.faultLatched == 1U && st.faults == 1U && st.fsmState == TB376FC_PROMO_STATE_FAULTED);

    // Sleep + wake MUST keep faultLatched == 1 and refuse to drop back to 60 Hz!
    tb376fc_promo_on_power_change(&st, 0U, 4000ULL);
    tb376fc_promo_on_power_change(&st, 1U, 5000ULL);
    CHECK(st.faultLatched == 1U && st.fsmState == TB376FC_PROMO_STATE_FAULTED);
    Tb376fcPromoInputs in = {};
    Tb376fcPromoDecision dec = {};
    in.panelPowered = 1U;
    in.nowMs = 20000ULL;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 0U && dec.targetHz == 120U);

    // 9b: Dual-DSI skew > 4 lines triggers permanent fault latch
    Tb376fcPromoState st2 = {};
    tb376fc_promo_init(&st2, TB376FC_PROMO_MODE_60_120, 120U, 1U, 0ULL, nullptr);
    tb376fc_promo_on_switch_committed(&st2, 60U, TB376FC_PROMO_REASON_IDLE_DROP, 20U, 0U, 0U, 3000ULL);
    CHECK(!tb376fc_promo_watchdog_check(&st2, 0U, 0U, 4U)); // Skew == 4 is max allowed
    CHECK(tb376fc_promo_watchdog_check(&st2, 0U, 0U, 5U));  // Skew == 5 -> FAULT!
    CHECK(st2.faultLatched == 1U && st2.faults == 1U);
    ++gPassed;
}

// Test 10: Sleep / wake power-change interlock + external boost + backlight boost
static void test_power_and_aux_boosts() {
    Tb376fcPromoState st = {};
    tb376fc_promo_init(&st, TB376FC_PROMO_MODE_60_120, 120U, 1U, 0ULL, nullptr);
    Tb376fcPromoInputs in = {};
    Tb376fcPromoDecision dec = {};
    in.panelPowered = 1U;
    in.nowMs = 3000ULL;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 60U);
    tb376fc_promo_on_switch_committed(&st, 60U, dec.reason, 10U, 0U, 0U, in.nowMs);
    st.dbClearPending = 0U;

    // External boost wakes 60 -> 120 Hz immediately
    in.nowMs = 3200ULL;
    in.externalBoostSeq = 1U;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 120U && dec.reason == TB376FC_PROMO_REASON_EXT_BOOST);
    tb376fc_promo_on_switch_committed(&st, 120U, dec.reason, 15U, 0U, 0U, in.nowMs);
    st.dbClearPending = 0U;

    // Sleep transitions to STANDBY cleanly and clears pending DB state
    in.nowMs = 4000ULL;
    in.panelPowered = 0U;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(st.fsmState == TB376FC_PROMO_STATE_STANDBY && st.dbClearPending == 0U && dec.needSwitch == 0U);

    // Wake restores HIGH_120 with fresh 2500 ms minHighDwellMs (DISP-PACING-04, > 2000 ms wake hold)
    in.nowMs = 10000ULL;
    in.panelPowered = 1U;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(st.fsmState == TB376FC_PROMO_STATE_HIGH_120 && st.currentHz == 120U && dec.needSwitch == 0U);

    in.nowMs = 12499ULL;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 0U);

    in.nowMs = 12500ULL;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 60U);
    tb376fc_promo_on_switch_committed(&st, 60U, dec.reason, 25U, 0U, 0U, in.nowMs);
    st.dbClearPending = 0U;

    // Backlight slider change wakes 60 -> 120 Hz for smooth brightness ramp
    in.nowMs = 13000ULL;
    in.blReqCount = 1U;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 120U && dec.reason == TB376FC_PROMO_REASON_BACKLIGHT);
    ++gPassed;
}

// Test 11: Standalone workloop timer cadence (vs=0 RenderServer path!) + 0 wakeups in sleep/off/faulted
static void test_standalone_timer_cadence() {
    Tb376fcPromoState st = {};
    // Mode 0 -> timer completely stopped (0 ms)
    tb376fc_promo_init(&st, TB376FC_PROMO_MODE_OFF, 120U, 1U, 0ULL, nullptr);
    CHECK(tb376fc_promo_next_poll_ms(&st, false) == 0U);
    CHECK(tb376fc_promo_next_poll_ms(&st, true) == 0U);

    // Mode 1 awake at 120 Hz -> 50 ms lightweight idle check
    tb376fc_promo_init(&st, TB376FC_PROMO_MODE_60_120, 120U, 1U, 0ULL, nullptr);
    CHECK(tb376fc_promo_next_poll_ms(&st, false) == 50U);
    // Safe-window deferred retry -> 3 ms (> 2.52 ms VBlank rollover)
    CHECK(tb376fc_promo_next_poll_ms(&st, true) == 3U);

    // Committed switch to 60 Hz with dbClearPending=1 -> 25 ms Phase B check
    tb376fc_promo_on_switch_committed(&st, 60U, TB376FC_PROMO_REASON_IDLE_DROP, 10U, 0U, 0U, 3000ULL);
    CHECK(tb376fc_promo_next_poll_ms(&st, false) == 25U);

    // Once DB cleared at 60 Hz awake -> 16 ms (< 1 frame stylus/touch boost latency)
    st.dbClearPending = 0U;
    CHECK(tb376fc_promo_next_poll_ms(&st, false) == 16U);

    // Sleep -> 0 ms (ZERO timer wakeups during standby!)
    tb376fc_promo_on_power_change(&st, 0U, 4000ULL);
    CHECK(tb376fc_promo_next_poll_ms(&st, false) == 0U);

    // Wake -> back to 50 ms at 120 Hz
    tb376fc_promo_on_power_change(&st, 1U, 10000ULL);
    CHECK(tb376fc_promo_next_poll_ms(&st, false) == 50U);

    // Watchdog fault with pending DB clear -> 25 ms to finish DB clear, then 0 ms permanently!
    CHECK(tb376fc_promo_watchdog_check(&st, 1U, 0U, 0U));
    st.dbClearPending = 1U;
    CHECK(tb376fc_promo_next_poll_ms(&st, false) == 25U);
    st.dbClearPending = 0U;
    CHECK(tb376fc_promo_next_poll_ms(&st, false) == 0U);
    ++gPassed;
}

// Test 12: Rev5 live-silicon regression — Novatek finger-up/palm-cancel leaves native_touch_count==1
// with native_touch_ids[0]==0; verify post-sleep -> touch down -> lift -> idle cleanly drops to 60 Hz!
static void test_post_sleep_finger_lift_idle_drop() {
    // Verify active finger counter ignores lifted/cancelled slots (tipDown=0 -> id=0)
    const int idsDown[10] = { 1, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
    const int idsUp[10]   = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
    const int idsTwo[10]  = { 3, 0, 7, 0, 0, 0, 0, 0, 0, 0 };
    CHECK(tb376fc_promo_count_active_fingers(1U, idsDown, 10U) == 1U);
    CHECK(tb376fc_promo_count_active_fingers(1U, idsUp, 10U)   == 0U);
    CHECK(tb376fc_promo_count_active_fingers(3U, idsTwo, 10U)  == 2U);
    CHECK(tb376fc_promo_count_active_fingers(0U, idsDown, 10U) == 0U);
    CHECK(tb376fc_promo_count_active_fingers(1U, nullptr, 10U) == 0U);

    Tb376fcPromoState st = {};
    tb376fc_promo_init(&st, TB376FC_PROMO_MODE_60_120, 120U, 1U, 0ULL, nullptr);
    Tb376fcPromoInputs in = {};
    Tb376fcPromoDecision dec = {};
    in.panelPowered = 1U;

    // Pre-sleep idle -> 60 Hz -> sleep -> wake (120 Hz)
    in.nowMs = 3000ULL;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 60U);
    tb376fc_promo_on_switch_committed(&st, 60U, dec.reason, 10U, 0U, 0U, in.nowMs);
    st.dbClearPending = 0U;

    tb376fc_promo_on_power_change(&st, 0U, 4000ULL);
    tb376fc_promo_on_power_change(&st, 1U, 10000ULL);

    // Post-wake touch down (reportedCount=1, ids[0]=1) at t=11000 -> stays 120 Hz
    in.nowMs = 11000ULL;
    in.touchSeq = 2U;
    in.touchCount = tb376fc_promo_count_active_fingers(1U, idsDown, 10U);
    CHECK(in.touchCount == 1U);
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 0U && st.currentHz == 120U);

    // Finger lifts (Novatek still reports contactCount=1, but ids[0]==0!) at t=11200
    in.nowMs = 11200ULL;
    in.touchSeq = 4U;
    in.touchCount = tb376fc_promo_count_active_fingers(1U, idsUp, 10U);
    CHECK(in.touchCount == 0U);
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 0U);

    // Idle for 1500 ms post-lift (past 12000 ms wake hold too) -> MUST drop back to 60 Hz!
    in.nowMs = 12700ULL;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 60U && dec.reason == TB376FC_PROMO_REASON_IDLE_DROP);
    tb376fc_promo_on_switch_committed(&st, 60U, dec.reason, 50U, 0U, 0U, in.nowMs);
    st.dbClearPending = 0U;

    // Post-sleep stylus hover from 60 Hz -> immediate 120 Hz boost with STYLUS reason!
    in.nowMs = 13000ULL;
    in.stylusActive = 1U;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 120U && dec.reason == TB376FC_PROMO_REASON_STYLUS);
    tb376fc_promo_on_switch_committed(&st, 120U, dec.reason, 60U, 0U, 0U, in.nowMs);
    st.dbClearPending = 0U;
    CHECK(st.stylusBoosts == 1U);

    // Stylus exits -> holds 120 Hz at +1500 ms (anti-ping-pong 2500 ms minHighDwellMs), drops at +2500 ms!
    in.nowMs = 14500ULL;
    in.stylusActive = 0U;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 0U && st.currentHz == 120U);

    in.nowMs = 15500ULL;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 60U);
    ++gPassed;
}

// Test 13: DISP-PACING-03 (VBLANK_GUARD_LINES=24 -> 82 us < 100 us spin budget across 120/60/30 Hz)
//          & DISP-PACING-04 (MIN_HIGH_DWELL_MS=2500 eliminates 120<->60 Hz scroll/read ping-pong)
struct MockVblankFlipHw {
    uint32_t vtotal;
    uint32_t frame;
    uint32_t line;
    uint64_t timeUs;
    uint64_t startTimeUs;
    uint32_t startLine;
    uint32_t irqMasks;
    uint32_t irqRestores;
    bool     irqMasked;
    uint32_t vig0Iova;
    uint32_t vig1Iova;
    uint32_t flushMask;
    uint32_t preFrame;

    static bool readCounters(void *ctx, uint32_t *outFrame, uint32_t *outLine) {
        auto *m = static_cast<MockVblankFlipHw *>(ctx);
        // Pure-VFP line period is constant 3.415 us/line across 120/60/30 Hz!
        const uint64_t dtUs = m->timeUs - m->startTimeUs;
        const uint32_t advLines = static_cast<uint32_t>((dtUs * 1000ULL) / 3415ULL);
        const uint32_t total = m->startLine + advLines;
        m->frame = 100U + (total / m->vtotal);
        m->line = total % m->vtotal;
        *outFrame = m->frame;
        *outLine = m->line;
        return true;
    }
    static uint64_t nowUs(void *ctx) { return static_cast<MockVblankFlipHw *>(ctx)->timeUs; }
    static void delayUs(void *ctx, uint32_t us) { static_cast<MockVblankFlipHw *>(ctx)->timeUs += us; }
    static uint32_t irqMask(void *ctx) {
        auto *m = static_cast<MockVblankFlipHw *>(ctx);
        m->irqMasks++;
        const uint32_t prev = m->irqMasked ? 0U : 1U;
        m->irqMasked = true;
        return prev;
    }
    static void irqRestore(void *ctx, uint32_t prev) {
        auto *m = static_cast<MockVblankFlipHw *>(ctx);
        m->irqRestores++;
        m->irqMasked = (prev == 0U);
    }
    static uint32_t readFrame(void *ctx) { return static_cast<MockVblankFlipHw *>(ctx)->frame; }
    static void wrVig0(void *ctx, uint32_t iova, uint32_t) { static_cast<MockVblankFlipHw *>(ctx)->vig0Iova = iova; }
    static void wrVig1(void *ctx, uint32_t iova, uint32_t) { static_cast<MockVblankFlipHw *>(ctx)->vig1Iova = iova; }
    static void wrFlush(void *ctx, uint32_t mask) { static_cast<MockVblankFlipHw *>(ctx)->flushMask = mask; }
};

static void test_disp_pacing_03_04_vblank_guard_and_dwell() {
    // 13a. DISP-PACING-03: 24-line guard finishes inside 100 us spin cap across 120/60/30 Hz!
    CHECK(TB376FC_DISP_VBLANK_GUARD_LINES == 24U);
    CHECK(TB376FC_DISP_VBLANK_SPIN_MAX_US == 100U);
    const uint32_t vtotals[3] = { 2440U, 4880U, 9760U };
    for (uint32_t vtotal : vtotals) {
        // Worst-case entry right at dangerStart = vtotal - 24 (full 24 lines = 81.96 us to rollover!)
        MockVblankFlipHw m = {};
        m.vtotal = vtotal;
        m.startTimeUs = 50000ULL;
        m.timeUs = 50000ULL;
        m.startLine = vtotal - TB376FC_DISP_VBLANK_GUARD_LINES;
        const Tb376fcDispFlipOps ops = {
            &m, MockVblankFlipHw::readCounters, MockVblankFlipHw::nowUs,
            MockVblankFlipHw::delayUs, MockVblankFlipHw::irqMask, MockVblankFlipHw::irqRestore,
            MockVblankFlipHw::readFrame, MockVblankFlipHw::wrVig0, MockVblankFlipHw::wrVig1,
            MockVblankFlipHw::wrFlush
        };
        Tb376fcDispFlipDiag diag = {};
        tb376fcDispFlipAtomicWithVblankGuard(
            &ops, 0x80100000U, 14016U, vtotal,
            TB376FC_DISP_VBLANK_GUARD_LINES, TB376FC_DISP_VBLANK_SPIN_MAX_US, &diag);
        CHECK(diag.spun && !diag.timedOut);
        CHECK(diag.spinUs >= 80U && diag.spinUs <= 90U);
        CHECK(diag.exitLine < 4U);
        CHECK(!m.irqMasked && m.irqMasks == 1U && m.irqRestores == 1U);
        CHECK(m.vig0Iova == 0x80100000U && m.vig1Iova == 0x80100000U && m.flushMask == 0x3U);

        // Safe mid-active line outside guard window -> ZERO spin!
        MockVblankFlipHw safe = {};
        safe.vtotal = vtotal;
        safe.startTimeUs = 60000ULL;
        safe.timeUs = 60000ULL;
        safe.startLine = vtotal - TB376FC_DISP_VBLANK_GUARD_LINES - 1U;
        Tb376fcDispFlipDiag sdiag = {};
        const Tb376fcDispFlipOps sops = {
            &safe, MockVblankFlipHw::readCounters, MockVblankFlipHw::nowUs,
            MockVblankFlipHw::delayUs, MockVblankFlipHw::irqMask, MockVblankFlipHw::irqRestore,
            MockVblankFlipHw::readFrame, MockVblankFlipHw::wrVig0, MockVblankFlipHw::wrVig1,
            MockVblankFlipHw::wrFlush
        };
        tb376fcDispFlipAtomicWithVblankGuard(
            &sops, 0x80200000U, 14016U, vtotal,
            TB376FC_DISP_VBLANK_GUARD_LINES, TB376FC_DISP_VBLANK_SPIN_MAX_US, &sdiag);
        CHECK(!sdiag.spun && !sdiag.timedOut && sdiag.spinUs == 0U);
    }

    // 13b. DISP-PACING-04: MIN_HIGH_DWELL_MS=2500 prevents 60->120->60 ping-pong on brief
    //      scroll/reading pauses while preserving idle 60 Hz & 30 Hz power savings!
    CHECK(TB376FC_PROMO_MIN_HIGH_DWELL_MS == 2500U);
    Tb376fcPromoState st = {};
    tb376fc_promo_init(&st, TB376FC_PROMO_MODE_30_60_120, 120U, 1U, 0ULL, nullptr);
    Tb376fcPromoInputs in = {};
    Tb376fcPromoDecision dec = {};
    in.panelPowered = 1U;

    // First idle down cleanly to 60 Hz at t=2500 ms
    in.nowMs = 2500ULL;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 60U && dec.reason == TB376FC_PROMO_REASON_IDLE_DROP);
    tb376fc_promo_on_switch_committed(&st, 60U, dec.reason, 10U, 0U, 0U, in.nowMs);
    st.dbClearPending = 0U;

    // Brief touch flick boosts 60 -> 120 Hz at t=3000 ms
    in.nowMs = 3000ULL;
    in.touchSeq = 1U;
    in.touchCount = 1U;
    in.flipCount = 1U;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 120U && dec.reason == TB376FC_PROMO_REASON_TOUCH);
    tb376fc_promo_on_switch_committed(&st, 120U, dec.reason, 20U, 0U, 0U, in.nowMs);
    st.dbClearPending = 0U;
    in.touchCount = 0U;

    // Reading pause of 1800 ms (past old 1500 ms dwell & touchHoldMs): MUST stay at 120 Hz (0 ping-pong!)
    in.nowMs = 4800ULL;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 0U && st.currentHz == 120U);

    // Still locked at 120 Hz at +2499 ms (t=5499 ms), drops cleanly to 60 Hz at +2500 ms (t=5500 ms)!
    in.nowMs = 5499ULL;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 0U && st.currentHz == 120U);

    in.nowMs = 5500ULL;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 60U && dec.reason == TB376FC_PROMO_REASON_IDLE_DROP);
    tb376fc_promo_on_switch_committed(&st, 60U, dec.reason, 40U, 0U, 0U, in.nowMs);
    st.dbClearPending = 0U;

    // Static reading -> drops 60 -> 30 Hz once static30HoldMs (5000 ms post-touch/flip) & dwell60Ok elapse!
    in.nowMs = 8000ULL;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 30U && dec.reason == TB376FC_PROMO_REASON_STATIC_30);
    ++gPassed;
}

// Test 14: PROMO-SLEEP-01 — dim-to-sleep fade (640 -> 441 -> 14 -> 0) and ambient dim-down at 60 Hz
//          MUST NOT bounce 60 Hz -> 120 Hz (rsn=5), while brightening (14 -> 640), wake ramp
//          (0 -> 14 -> 640), and touch slider drag down still boost cleanly to 120 Hz!
static void test_promo_sleep_01_bl_dim_filter() {
    Tb376fcPromoState st = {};
    Tb376fcPromoBlFilter flt = {};
    tb376fc_promo_init(&st, TB376FC_PROMO_MODE_60_120, 120U, 1U, 0ULL, nullptr);
    Tb376fcPromoInputs in = {};
    Tb376fcPromoDecision dec = {};
    in.panelPowered = 1U;

    // 14a. First sample at 640 initializes cleanly without spuriously advancing brightSeq
    uint32_t hwWr = 10U;
    in.nowMs = 100ULL;
    in.blReqCount = tb376fc_promo_filter_bl_bright_seq(&flt, 1U, hwWr, 640U);
    CHECK(in.blReqCount == 0U && flt.initialized == 1U && flt.lastLevel == 640U);
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 0U && st.currentHz == 120U);

    // Idle down to 60 Hz at t=3000 ms
    in.nowMs = 3000ULL;
    in.blReqCount = tb376fc_promo_filter_bl_bright_seq(&flt, 1U, hwWr, 640U);
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 60U && dec.reason == TB376FC_PROMO_REASON_IDLE_DROP);
    tb376fc_promo_on_switch_committed(&st, 60U, dec.reason, 10U, 0U, 0U, in.nowMs);
    st.dbClearPending = 0U;

    // 14b. Dim-to-sleep fade (640 -> 441 -> 14 -> 0) and duplicate-level write at 60 Hz: ZERO rsn=5 bounce!
    const uint32_t dimSteps[4] = { 441U, 441U, 14U, 0U };
    for (uint32_t i = 0U; i < 4U; ++i) {
        hwWr += 1U;
        in.nowMs += 50ULL;
        in.blReqCount = tb376fc_promo_filter_bl_bright_seq(&flt, 1U, hwWr, dimSteps[i]);
        CHECK(in.blReqCount == 0U);
        tb376fc_promo_step(&st, &in, &dec);
        CHECK(dec.needSwitch == 0U && st.currentHz == 60U && dec.reason == TB376FC_PROMO_REASON_NONE);
    }

    // 14c. Panel powers off -> filter resets lastLevel=0 cleanly (both via explicit sleep hook & panelPowered=0)
    tb376fc_promo_on_power_change(&st, 0U, 3500ULL);
    tb376fc_promo_bl_filter_on_sleep(&flt);
    CHECK(flt.lastLevel == 0U);
    // Also verify panelPowered=0 path resets lastLevel=0 even if lastLevel was non-zero
    flt.lastLevel = 500U;
    CHECK(tb376fc_promo_filter_bl_bright_seq(&flt, 0U, hwWr, 500U) == 0U);
    CHECK(flt.lastLevel == 0U);

    // 14d. Wake ramp (0 -> 14 -> 640): counts as brightening!
    tb376fc_promo_on_power_change(&st, 1U, 10000ULL);
    hwWr += 1U;
    const uint32_t wakeSeq1 = tb376fc_promo_filter_bl_bright_seq(&flt, 1U, hwWr, 14U);
    CHECK(wakeSeq1 == 1U && flt.lastLevel == 14U);
    hwWr += 1U;
    const uint32_t wakeSeq2 = tb376fc_promo_filter_bl_bright_seq(&flt, 1U, hwWr, 640U);
    CHECK(wakeSeq2 == 2U && flt.lastLevel == 640U);

    // Sync state and settle back to 60 Hz after wake dwell
    in.panelPowered = 1U;
    in.nowMs = 10100ULL;
    in.blReqCount = wakeSeq2;
    tb376fc_promo_step(&st, &in, &dec);
    in.nowMs = 13000ULL;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 60U);
    tb376fc_promo_on_switch_committed(&st, 60U, dec.reason, 20U, 0U, 0U, in.nowMs);
    st.dbClearPending = 0U;

    // 14e. Ambient dim-down (640 -> 14) stays 60 Hz, then brightening (14 -> 640) boosts 60 -> 120 Hz (rsn=5)!
    hwWr += 1U;
    in.nowMs = 13500ULL;
    in.blReqCount = tb376fc_promo_filter_bl_bright_seq(&flt, 1U, hwWr, 14U);
    CHECK(in.blReqCount == wakeSeq2);
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 0U && st.currentHz == 60U);

    hwWr += 1U;
    in.nowMs = 13600ULL;
    in.blReqCount = tb376fc_promo_filter_bl_bright_seq(&flt, 1U, hwWr, 640U);
    CHECK(in.blReqCount == wakeSeq2 + 1U);
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 120U && dec.reason == TB376FC_PROMO_REASON_BACKLIGHT);
    tb376fc_promo_on_switch_committed(&st, 120U, dec.reason, 30U, 0U, 0U, in.nowMs);
    st.dbClearPending = 0U;

    // 14f. Settle back to 60 Hz, then touch Control Center slider drag DOWN (640 -> 200): boosts via rsn=1 TOUCH!
    in.nowMs = 17000ULL;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 60U);
    tb376fc_promo_on_switch_committed(&st, 60U, dec.reason, 40U, 0U, 0U, in.nowMs);
    st.dbClearPending = 0U;

    hwWr += 1U;
    in.nowMs = 17200ULL;
    in.touchSeq = 1U;
    in.touchCount = 1U;
    in.blReqCount = tb376fc_promo_filter_bl_bright_seq(&flt, 1U, hwWr, 200U);
    CHECK(in.blReqCount == wakeSeq2 + 1U); // Dimming didn't advance brightSeq
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 120U && dec.reason == TB376FC_PROMO_REASON_TOUCH);
    ++gPassed;
}

// Test 15: External DP Mirroring 60 Hz Clamp & Unplug 120 Hz Auto-Resume
static void test_dp_ext_mirror_60hz_clamp() {
    Tb376fcPromoState st = {};
    tb376fc_promo_init(&st, TB376FC_PROMO_MODE_60_120, 120U, 1U, 0ULL, nullptr);
    Tb376fcPromoInputs in = {};
    Tb376fcPromoDecision dec = {};
    in.panelPowered = 1U;

    // 15a. At 120 Hz during active touch/flip burst, DP mirror attaches -> serialized while swapInFlight=1,
    //      then clamps smoothly to 60 Hz with TB376FC_PROMO_REASON_EXT_MIRROR once idle window opens!
    in.nowMs = 1000ULL;
    in.touchSeq = 1U;
    in.touchCount = 1U;
    in.flipCount = 10U;
    in.swapInFlight = 1U;
    in.extDisplayActive = 1U;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 0U && dec.deferredBusy == 1U && dec.targetHz == 60U &&
          dec.reason == TB376FC_PROMO_REASON_EXT_MIRROR);

    in.nowMs = 1010ULL;
    in.swapInFlight = 0U;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 60U && dec.reason == TB376FC_PROMO_REASON_EXT_MIRROR);
    tb376fc_promo_on_switch_committed(&st, 60U, dec.reason, 50U, 0U, 0U, in.nowMs);
    st.dbClearPending = 0U;
    CHECK(st.currentHz == 60U && st.fsmState == TB376FC_PROMO_STATE_LOW_60);

    // 15b. While extDisplayActive=1, touch + stylus + flip burst + backlight brighten NEVER boost to 120 Hz!
    in.nowMs = 1020ULL;
    in.touchSeq = 2U;
    in.touchCount = 2U;
    in.stylusActive = 1U;
    in.externalBoostSeq = 1U;
    in.blReqCount = 1U;
    in.flipCount = 20U;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 0U && dec.targetHz == 60U && st.currentHz == 60U);

    // 15c. Sleep -> Wake while DP remains attached: wake resets to 120 Hz, next tick immediately re-clamps to 60 Hz!
    in.nowMs = 5000ULL;
    in.panelPowered = 0U;
    in.touchCount = 0U;
    in.stylusActive = 0U;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 0U && st.panelWasPowered == 0U);

    in.nowMs = 6000ULL;
    in.panelPowered = 1U;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 0U && st.currentHz == 120U);

    in.nowMs = 6010ULL;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 60U && dec.reason == TB376FC_PROMO_REASON_EXT_MIRROR);
    tb376fc_promo_on_switch_committed(&st, 60U, dec.reason, 60U, 0U, 0U, in.nowMs);
    st.dbClearPending = 0U;

    // 15d. Unplug DP (extDisplayActive=0) after wake-hold expires: stays 60 Hz while idle,
    //      then resumes 120 Hz boost immediately on touch!
    in.nowMs = 9000ULL;
    in.extDisplayActive = 0U;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 0U && st.currentHz == 60U);

    in.nowMs = 9020ULL;
    in.touchSeq = 3U;
    in.touchCount = 1U;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 120U && dec.reason == TB376FC_PROMO_REASON_TOUCH);
    tb376fc_promo_on_switch_committed(&st, 120U, dec.reason, 70U, 0U, 0U, in.nowMs);
    st.dbClearPending = 0U;

    // 15e. Mode 2 (30/60/120): if panel was at 30 Hz when DP attaches, smoothly boosts 30 -> 60 Hz and holds 60 Hz!
    Tb376fcPromoState st30 = {};
    tb376fc_promo_init(&st30, TB376FC_PROMO_MODE_30_60_120, 120U, 1U, 0ULL, nullptr);
    st30.currentHz = 30U;
    st30.fsmState = TB376FC_PROMO_STATE_LOW_30;
    Tb376fcPromoInputs in30 = {};
    in30.nowMs = 20000ULL;
    in30.panelPowered = 1U;
    in30.extDisplayActive = 1U;
    tb376fc_promo_step(&st30, &in30, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 60U && dec.reason == TB376FC_PROMO_REASON_EXT_MIRROR);
    tb376fc_promo_on_switch_committed(&st30, 60U, dec.reason, 80U, 0U, 0U, in30.nowMs);
    st30.dbClearPending = 0U;
    in30.nowMs = 30000ULL; // long idle must NOT drop 60 -> 30 Hz while mirroring!
    tb376fc_promo_step(&st30, &in30, &dec);
    CHECK(dec.needSwitch == 0U && dec.targetHz == 60U && st30.currentHz == 60U);

    ++gPassed;
}

// 16. Rotation Parity (disp0 == dispext0): kRequestTransform (req + 616 + 4*layer)
void test_dp_disp0_swap_transform_parity() {
    static_assert(TB376FC_SWAP_REQ_TRANSFORM_OFF == 616U,
                  "24A446 IOMFB swap_submit transform[] offset must be 616");
    static_assert(TB376FC_SWAP_REQ_TRANSFORM_MASK == 0x7U,
                  "transform enum mask must match dispext0 (0x7)");

    CHECK(tb376fc_swap_req_layer_transform_off(0U) == 616U);
    CHECK(tb376fc_swap_req_layer_transform_off(1U) == 620U);
    CHECK(tb376fc_swap_req_layer_transform_off(2U) == 624U);
    CHECK(tb376fc_swap_req_layer_transform_off(3U) == 628U);

    // Identity transform (0) allowed, even if unrelated upper bits are set.
    CHECK(tb376fc_swap_req_decode_transform(0U) == 0U);
    CHECK(tb376fc_swap_req_transform_allowed(0U) == 1U);
    CHECK(tb376fc_swap_req_decode_transform(0xfffffff8U) == 0U);
    CHECK(tb376fc_swap_req_transform_allowed(0xfffffff8U) == 1U);

    // Every non-zero 3-bit rotation/flip transform (1..7) must be rejected so
    // WindowServer/QuartzCore falls back to GPU composition.
    for (uint32_t tr = 1U; tr <= 7U; ++tr) {
        CHECK(tb376fc_swap_req_decode_transform(tr) == tr);
        CHECK(tb376fc_swap_req_transform_allowed(tr) == 0U);
        const uint32_t withUpper = 0xabcd0000U | tr;
        CHECK(tb376fc_swap_req_decode_transform(withUpper) == tr);
        CHECK(tb376fc_swap_req_transform_allowed(withUpper) == 0U);
    }

    // Verify packed SwapRequest extraction for layer 0 and layer 1 independently.
    uint8_t fakeReq[700];
    std::memset(fakeReq, 0, sizeof(fakeReq));
    const uint32_t trLayer0 = 0U;
    const uint32_t trLayer1 = 3U; // e.g. Rotate180 / FlipH|FlipV
    std::memcpy(fakeReq + tb376fc_swap_req_layer_transform_off(0U), &trLayer0, 4U);
    std::memcpy(fakeReq + tb376fc_swap_req_layer_transform_off(1U), &trLayer1, 4U);

    uint32_t rd0 = 0U, rd1 = 0U;
    std::memcpy(&rd0, fakeReq + tb376fc_swap_req_layer_transform_off(0U), 4U);
    std::memcpy(&rd1, fakeReq + tb376fc_swap_req_layer_transform_off(1U), 4U);
    CHECK(tb376fc_swap_req_transform_allowed(rd0) == 1U);
    CHECK(tb376fc_swap_req_decode_transform(rd1) == 3U);
    CHECK(tb376fc_swap_req_transform_allowed(rd1) == 0U);

    ++gPassed;
}

static void test_hw_scanline_2stage_latch_timer() {
    // 1. Uncalibrated or invalid inputs ALWAYS fail closed to 100 us fine polling.
    CHECK(tb376fcDispComputeLatchNextDelayUs(500U, 2400U, 2440U, 8333U, false) == 100U);
    CHECK(tb376fcDispComputeLatchNextDelayUs(500U, 2400U, 0U, 8333U, true) == 100U);
    CHECK(tb376fcDispComputeLatchNextDelayUs(2440U, 2400U, 2440U, 8333U, true) == 100U);
    CHECK(tb376fcDispComputeLatchNextDelayUs(500U, 2440U, 2440U, 8333U, true) == 100U);
    CHECK(tb376fcDispComputeLatchNextDelayUs(500U, 2400U, 2440U, 1000U, true) == 100U);
    CHECK(tb376fcDispComputeLatchNextDelayUs(500U, 2400U, 2440U, 1100U, true) == 100U);

    // 2. 120 Hz (vtotal=2440, periodUs=8333, latchLine=2400):
    //    - Mid-frame (curLine=500): remLines=1900, remUs=6488 -> 5888 us coarse sleep.
    CHECK(tb376fcDispComputeLatchNextDelayUs(500U, 2400U, 2440U, 8333U, true) == 5888U);
    //    - Approaching latchLine (remUs <= 800 us): fine poll 100 us.
    CHECK(tb376fcDispComputeLatchNextDelayUs(2200U, 2400U, 2440U, 8333U, true) == 100U);
    CHECK(tb376fcDispComputeLatchNextDelayUs(2400U, 2400U, 2440U, 8333U, true) == 100U);
    //    - Just past latchLine (within 300 us post-edge jitter window): fine poll 100 us!
    CHECK(tb376fcDispComputeLatchNextDelayUs(2405U, 2400U, 2440U, 8333U, true) == 100U);
    CHECK(tb376fcDispComputeLatchNextDelayUs(2430U, 2400U, 2440U, 8333U, true) == 100U);
    CHECK(tb376fcDispComputeLatchNextDelayUs(20U, 2400U, 2440U, 8333U, true) == 100U);
    //    - Well past latchLine across wraparound (curLine=100, ~478 us past edge):
    //      remLines=2300, remUs=7854 -> 7254 us coarse sleep (<= 8333 - 800 = 7533).
    const uint32_t wrap120 = tb376fcDispComputeLatchNextDelayUs(100U, 2400U, 2440U, 8333U, true);
    CHECK(wrap120 == 7254U);
    CHECK(wrap120 <= (8333U - TB376FC_DISP_LATCH_GUARD_MARGIN_US));

    // 3. 60 Hz (vtotal=4880, periodUs=16667, latchLine=4800):
    const uint32_t mid60 = tb376fcDispComputeLatchNextDelayUs(1000U, 4800U, 4880U, 16667U, true);
    CHECK(mid60 == 12378U);
    CHECK(mid60 <= (16667U - TB376FC_DISP_LATCH_GUARD_MARGIN_US));
    //    - Near 60 Hz approach (curLine=4600, remLines=200, remUs=683 <= 800): fine poll 100 us.
    CHECK(tb376fcDispComputeLatchNextDelayUs(4600U, 4800U, 4880U, 16667U, true) == 100U);
    //    - Just past 60 Hz edge (curLine=4820, ~68 us past edge): fine poll 100 us.
    CHECK(tb376fcDispComputeLatchNextDelayUs(4820U, 4800U, 4880U, 16667U, true) == 100U);
    //    - Wraparound well past 60 Hz edge (curLine=200, remLines=4600, remUs=15710): 15110 us.
    const uint32_t wrap60 = tb376fcDispComputeLatchNextDelayUs(200U, 4800U, 4880U, 16667U, true);
    CHECK(wrap60 == 15110U);
    CHECK(wrap60 <= (16667U - TB376FC_DISP_LATCH_GUARD_MARGIN_US));

    // 4. Exhaustive sweep across every scanline at 120 Hz & 60 Hz: verify strict bounds
    //    and confirm >= 85% of scanlines select a coarse sleep (> 100 us) that lands
    //    at least 600 us before latchLine without ever overshooting vblank!
    uint32_t coarse120 = 0U;
    for (uint32_t ln = 0U; ln < 2440U; ++ln) {
        const uint32_t d = tb376fcDispComputeLatchNextDelayUs(ln, 2400U, 2440U, 8333U, true);
        CHECK(d >= 100U && d <= (8333U - TB376FC_DISP_LATCH_GUARD_MARGIN_US));
        if (d > 100U) {
            const uint32_t remLines = (2400U >= ln) ? (2400U - ln) : (2440U - (ln - 2400U));
            const uint32_t remUs = static_cast<uint32_t>((static_cast<uint64_t>(remLines) * 8333ULL) / 2440ULL);
            CHECK(d + TB376FC_DISP_LATCH_LEAD_US <= remUs);
            ++coarse120;
        }
    }
    // 1100 us out of 8333 us is fine-poll (~13.2%), leaving ~86.8% coarse!
    CHECK(coarse120 >= 2080U && coarse120 <= 2160U);

    ++gPassed;
}

// Test 18: Apps RSC DRV2 Active TCS sender hardening (20 us post-TRIGGER delay,
// positive completion check against stale IDLE, full teardown, and RMW IRQ enable).
struct MockDispRpmhHw {
    uint32_t rscId;
    uint32_t irqEn;
    uint32_t irqSt;
    uint32_t irqClrWrites;
    uint32_t ctrl[2];
    uint32_t status[2];
    uint32_t cmdEn[2];
    uint32_t waitCmpl[2];
    uint32_t cmdStat[2][4];
    bool     triggered;
    bool     sawPostTriggerDelayBeforeFirstStatusPoll;
    bool     prematureCmdEnClear;
    bool     peerSetBit2WhileInFlight;
    uint32_t delayUsAfterTrigger;
    uint32_t pollsAfterTrigger;
    uint32_t chosenSlot;

    static uint32_t rd32(void *ctx, uint32_t off) {
        auto *m = static_cast<MockDispRpmhHw *>(ctx);
        if (off == 0x0U) return m->rscId;
        const uint32_t base = TB376FC_DISP_APPS_RSC_TCS_OFFSET;
        if (off == base + 0x000U) return m->irqEn;
        if (off == base + 0x004U) return m->irqSt;
        for (uint32_t t = 0U; t < 2U; ++t) {
            const uint32_t tb = base + (t * TB376FC_DISP_APPS_RSC_TCS_DISTANCE);
            if (off == tb + 0x020U) return m->waitCmpl[t];
            if (off == tb + 0x024U) return m->ctrl[t];
            if (off == tb + 0x028U) {
                if (m->triggered && t == m->chosenSlot) {
                    if (m->pollsAfterTrigger == 0U && m->delayUsAfterTrigger >= 20U) {
                        m->sawPostTriggerDelayBeforeFirstStatusPoll = true;
                    }
                    m->pollsAfterTrigger += 1U;
                    // Simulate stale IDLE=1 on poll #1 with CMD_STAT=ISSUED, then COMPL+IRQ on poll #3!
                    // Real SM8735P RSC v3.0 sets COMPL only for wait-flagged commands.
                    if (m->pollsAfterTrigger >= 3U) {
                        for (uint32_t c = 0U; c < 4U; ++c) {
                            if ((m->cmdEn[t] & (UINT32_C(1) << c)) != 0U) {
                                m->cmdStat[t][c] = TB376FC_DISP_RPMH_CMD_STAT_ISSUED |
                                    (((m->waitCmpl[t] & (UINT32_C(1) << c)) != 0U) ? TB376FC_DISP_RPMH_CMD_STAT_COMPL : 0U);
                            }
                        }
                        m->irqSt |= (UINT32_C(1) << t);
                    }
                }
                return m->status[t];
            }
            if (off == tb + 0x02cU) return m->cmdEn[t];
            for (uint32_t c = 0U; c < 4U; ++c) {
                if (off == tb + 0x040U + (c * 0x018U)) return m->cmdStat[t][c];
            }
        }
        return 0U;
    }

    static void wr32(void *ctx, uint32_t off, uint32_t val) {
        auto *m = static_cast<MockDispRpmhHw *>(ctx);
        const uint32_t base = TB376FC_DISP_APPS_RSC_TCS_OFFSET;
        if (off == base + 0x000U) { m->irqEn = val; return; }
        if (off == base + 0x008U) { m->irqSt &= ~val; m->irqClrWrites += 1U; return; }
        for (uint32_t t = 0U; t < 2U; ++t) {
            const uint32_t tb = base + (t * TB376FC_DISP_APPS_RSC_TCS_DISTANCE);
            if (off == tb + 0x020U) { m->waitCmpl[t] = val; return; }
            if (off == tb + 0x024U) {
                m->ctrl[t] = val;
                if ((val & TB376FC_DISP_RPMH_TCS_CTRL_TRIGGER) != 0U) {
                    m->triggered = true;
                    m->chosenSlot = t;
                    m->status[t] = 0x1U; // Stale IDLE=1 immediately after TRIGGER!
                    m->cmdStat[t][0] = TB376FC_DISP_RPMH_CMD_STAT_ISSUED;
                    m->cmdStat[t][1] = TB376FC_DISP_RPMH_CMD_STAT_ISSUED;
                    // Simulate a concurrent peer driver enabling TCS 2 IRQ bit mid-transaction
                    if (!m->peerSetBit2WhileInFlight) {
                        m->irqEn |= UINT32_C(0x4);
                        m->peerSetBit2WhileInFlight = true;
                    }
                }
                return;
            }
            if (off == tb + 0x02cU) {
                if (m->triggered && t == m->chosenSlot && val == 0U && m->pollsAfterTrigger < 3U) {
                    m->prematureCmdEnClear = true;
                }
                m->cmdEn[t] = val;
                return;
            }
        }
    }

    static void delayUs(void *ctx, uint32_t us) {
        auto *m = static_cast<MockDispRpmhHw *>(ctx);
        if (m->triggered) {
            m->delayUsAfterTrigger += us;
        }
    }
};

static void test_display_rpmh_active_tcs_hardening() {
    MockDispRpmhHw hw = {};
    hw.rscId = UINT32_C(0x00030000); // SM8735P RSC v3.0
    hw.irqEn = UINT32_C(0x3);        // TCS 0 & 1 IRQs enabled initially
    // Slot 0 has stale TRIGGER=1 while Slot 1 is cleanly IDLE && TRIGGER==0 -> MUST pick Slot 1!
    hw.status[0] = 0x1U;
    hw.ctrl[0]   = TB376FC_DISP_RPMH_TCS_CTRL_TRIGGER;
    hw.status[1] = 0x1U;
    hw.ctrl[1]   = 0U;

    const Tb376fcDispMmioOps io = { &hw, MockDispRpmhHw::rd32, MockDispRpmhHw::wr32, MockDispRpmhHw::delayUs };
    const Tb376fcDispRpmhCmd cmds[2] = {
        { TB376FC_DISP_CMDDB_ARC_MMCX_LVL, TB376FC_DISP_RPMH_ARC_MMCX_NOM_L1, true },
        { TB376FC_DISP_CMDDB_ARC_MX_LVL,   TB376FC_DISP_RPMH_ARC_MX_TURBO,    true },
    };
    uint32_t chosen = 0xffffffffU, rscId = 0U;
    CHECK(tb376fcDispRpmhSendActiveTcs(&io, cmds, 2U, 200U, &chosen, &rscId));
    CHECK(chosen == 1U && rscId == UINT32_C(0x00030000));
    CHECK(hw.sawPostTriggerDelayBeforeFirstStatusPoll);
    CHECK(!hw.prematureCmdEnClear);
    CHECK(hw.pollsAfterTrigger >= 3U);
    // Full teardown: TRIGGER, SYNC_MODE, CMD_EN, and WAIT_FOR_CMPL all cleared cleanly!
    CHECK((hw.ctrl[1] & (TB376FC_DISP_RPMH_TCS_CTRL_TRIGGER | TB376FC_DISP_RPMH_TCS_CTRL_SYNC_MODE)) == 0U);
    CHECK(hw.cmdEn[1] == 0U && hw.waitCmpl[1] == 0U);
    // RMW IRQ restore MUST preserve peer bit 2 while restoring slot 1 bit!
    CHECK(hw.irqEn == UINT32_C(0x7));
    CHECK(hw.irqSt == 0U && hw.irqClrWrites >= 2U);

    // Mixed wait=false + wait=true batch MUST succeed when fire-and-forget stays ISSUED (COMPL=0)
    MockDispRpmhHw hwMix = {};
    hwMix.rscId = UINT32_C(0x00030000);
    hwMix.status[0] = 0x1U;
    hwMix.status[1] = 0x1U;
    const Tb376fcDispMmioOps ioMix = { &hwMix, MockDispRpmhHw::rd32, MockDispRpmhHw::wr32, MockDispRpmhHw::delayUs };
    const Tb376fcDispRpmhCmd mixCmds[2] = {
        { TB376FC_DISP_CMDDB_BCM_SH0, 0x60004001U, false },
        { TB376FC_DISP_CMDDB_BCM_MC0, 0x60004001U, true  },
    };
    chosen = 0xffffffffU;
    CHECK(tb376fcDispRpmhSendActiveTcs(&ioMix, mixCmds, 2U, 200U, &chosen, &rscId));
    CHECK(chosen == 0U);
    CHECK(hwMix.cmdStat[0][0] == TB376FC_DISP_RPMH_CMD_STAT_ISSUED);
    CHECK(hwMix.cmdStat[0][1] == (TB376FC_DISP_RPMH_CMD_STAT_ISSUED | TB376FC_DISP_RPMH_CMD_STAT_COMPL));
    CHECK(hwMix.cmdEn[0] == 0U && hwMix.waitCmpl[0] == 0U);

    ++gPassed;
}

static uint32_t gDispDrv2Locks = 0U;
static uint32_t gDispDrv2Unlocks = 0U;
static int32_t  gDispDrv2Depth = 0;

static void test_fbcap_sysctl_verify_gate_and_cmds() {
    // Verify DRV2 weak lock fired cleanly & stayed balanced across both calls in test 18
    CHECK(gDispDrv2Locks == 2U && gDispDrv2Unlocks == 2U && gDispDrv2Depth == 0);

    // Strictly fail-closed unless BOTH tb376fc-fbcap=1 AND tb376fc-e2e-probe=1
    CHECK(!tb376fcDispFbCapSysctlAllowed(0U, 0U));
    CHECK(!tb376fcDispFbCapSysctlAllowed(1U, 0U));
    CHECK(!tb376fcDispFbCapSysctlAllowed(0U, 1U));
    CHECK(!tb376fcDispFbCapSysctlAllowed(2U, 1U));
    CHECK(!tb376fcDispFbCapSysctlAllowed(1U, 2U));
    CHECK( tb376fcDispFbCapSysctlAllowed(1U, 1U));

    uint32_t tag = 99U;
    CHECK(tb376fcDispFbCapSysctlDecodeCmd(-1, &tag) == TB376FC_DISP_FBCAP_CMD_INIT && tag == 0U);
    CHECK(tb376fcDispFbCapSysctlDecodeCmd(-2, &tag) == TB376FC_DISP_FBCAP_CMD_FINALIZE && tag == 0U);
    CHECK(tb376fcDispFbCapSysctlDecodeCmd(0, &tag) == TB376FC_DISP_FBCAP_CMD_CAPTURE && tag == 0U);
    CHECK(tb376fcDispFbCapSysctlDecodeCmd(60, &tag) == TB376FC_DISP_FBCAP_CMD_CAPTURE && tag == 60U);
    CHECK(tb376fcDispFbCapSysctlDecodeCmd(67, &tag) == TB376FC_DISP_FBCAP_CMD_CAPTURE && tag == 67U);
    CHECK(tb376fcDispFbCapSysctlDecodeCmd(255, &tag) == TB376FC_DISP_FBCAP_CMD_CAPTURE && tag == 255U);
    CHECK(tb376fcDispFbCapSysctlDecodeCmd(-3, &tag) == TB376FC_DISP_FBCAP_CMD_INVALID);
    CHECK(tb376fcDispFbCapSysctlDecodeCmd(256, &tag) == TB376FC_DISP_FBCAP_CMD_INVALID);
    CHECK(tb376fcDispFbCapSysctlDecodeCmd(INT32_MIN, &tag) == TB376FC_DISP_FBCAP_CMD_INVALID);
    CHECK(tb376fcDispFbCapSysctlDecodeCmd(INT32_MAX, &tag) == TB376FC_DISP_FBCAP_CMD_INVALID);
    CHECK(tb376fcDispFbCapSysctlDecodeCmd(64, nullptr) == TB376FC_DISP_FBCAP_CMD_CAPTURE);

    ++gPassed;
}

static void test_post_latch_boost_and_touch_wake_arming() {
    Tb376fcPromoState st = {};
    tb376fc_promo_init(&st, TB376FC_PROMO_MODE_60_120, 120U, 1U, 1000ULL, nullptr);

    // Steady 120 Hz internal-only: neither touch-wake interrupt nor post-latch step should arm!
    CHECK(!tb376fc_promo_should_arm_boost_wake(&st, 0U));
    CHECK(!tb376fc_promo_should_step_post_latch(&st, 0U, 1U, 5U, 1U, 5U, 10U));

    // External DP active at 120 Hz: post-latch clamp runs, boost wake stays off.
    CHECK(!tb376fc_promo_should_arm_boost_wake(&st, 1U));
    CHECK( tb376fc_promo_should_step_post_latch(&st, 1U, 0U, 0U, 0U, 0U, 0U));

    // Drop to 60 Hz after idle
    Tb376fcPromoInputs in = {};
    Tb376fcPromoDecision dec = {};
    in.nowMs = 4500ULL;
    in.panelPowered = 1U;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 60U);
    tb376fc_promo_on_switch_committed(&st, 60U, dec.reason, 10U, 0U, 0U, in.nowMs);
    st.dbClearPending = 0U;

    // Idle at 60 Hz: boost wake arms; post-latch step stays quiet when nothing changed.
    CHECK( tb376fc_promo_should_arm_boost_wake(&st, 0U));
    CHECK(!tb376fc_promo_should_arm_boost_wake(&st, 1U));
    CHECK(!tb376fc_promo_should_step_post_latch(&st, 0U, 0U, 0U, 0U, 0U, 0U));

    // Touch, stylus, external boost, pending 120 Hz, or new flip all trigger post-latch step at 60 Hz.
    CHECK(tb376fc_promo_should_step_post_latch(&st, 0U, 1U, 0U, 0U, 0U, 0U));
    CHECK(tb376fc_promo_should_step_post_latch(&st, 0U, 0U, 1U, 0U, 0U, 0U));
    CHECK(tb376fc_promo_should_step_post_latch(&st, 0U, 0U, 0U, 1U, 0U, 0U));
    CHECK(tb376fc_promo_should_step_post_latch(&st, 0U, 0U, 0U, 0U, 1U, 0U));
    CHECK(tb376fc_promo_should_step_post_latch(&st, 0U, 0U, 0U, 0U, 0U, 1U));

    // Continuous 60 Hz animation burst under dpu-early=1 (swapInFlight=1 on promoTick):
    // Frame 1 & Frame 2 arrive 16 ms apart; post-latch step (swapInFlight=0) MUST boost to 120 Hz
    // by Frame 2 instead of starving at 60 Hz for the entire animation!
    in.nowMs = 5000ULL;
    in.flipCount = 1U;
    in.swapInFlight = 1U;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 0U && st.currentHz == 60U);

    // Frame 2: promoTick sees swapInFlight=1 and defers, then latchTick runs post-latch step
    in.nowMs = 5016ULL;
    in.flipCount = 2U;
    in.swapInFlight = 1U;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 0U && dec.deferredBusy == 1U && st.pendingTargetHz == 120U);

    CHECK(tb376fc_promo_should_step_post_latch(&st, 0U, 0U, 0U, 0U, 0U, in.flipCount));
    in.swapInFlight = 0U;
    tb376fc_promo_step(&st, &in, &dec);
    CHECK(dec.needSwitch == 1U && dec.targetHz == 120U && dec.reason == TB376FC_PROMO_REASON_FLIP_BURST);
    tb376fc_promo_on_switch_committed(&st, 120U, dec.reason, 20U, 0U, 0U, in.nowMs);
    CHECK(!tb376fc_promo_should_arm_boost_wake(&st, 0U));

    // Steady 30 fps video (33 ms cadence) at 60 Hz: post-latch step checks flips cleanly
    // without spuriously boosting to 120 Hz.
    st.currentHz = 60U;
    st.fsmState = TB376FC_PROMO_STATE_LOW_60;
    st.dbClearPending = 0U;
    st.pendingTargetHz = 0U;
    st.holdUntilMs = 0ULL;
    st.burstFlipAccum = 0U;
    st.burstWindowStartMs = 0ULL;
    uint64_t t = 9000ULL;
    for (uint32_t f = 3U; f <= 8U; ++f) {
        t += 33ULL;
        in.nowMs = t;
        in.flipCount = f;
        in.swapInFlight = 0U;
        tb376fc_promo_step(&st, &in, &dec);
        CHECK(dec.needSwitch == 0U && st.currentHz == 60U);
    }

    // Panel sleep / faulted / off states strictly disarm both helpers.
    tb376fc_promo_on_power_change(&st, 0U, t + 100ULL);
    CHECK(!tb376fc_promo_should_arm_boost_wake(&st, 0U));
    CHECK(!tb376fc_promo_should_step_post_latch(&st, 0U, 1U, 99U, 1U, 99U, 99U));

    ++gPassed;
}

} // namespace

extern "C" void tb376fc_rpmh_drv2_lock(void) {
    gDispDrv2Locks += 1U;
    gDispDrv2Depth += 1;
}

extern "C" void tb376fc_rpmh_drv2_unlock(void) {
    gDispDrv2Unlocks += 1U;
    gDispDrv2Depth -= 1;
}

int main() {
    test_timing_tables();
    test_safe_window_and_skew();
    test_hysteresis_and_cursor_stability();
    test_steady_30fps_video_rampdown();
    test_stylus_120hz_boost();
    test_killswitch_and_deferred_serialization();
    test_hw_commit_and_db_clear();
    test_pll_reanchor_1000_transitions();
    test_watchdog_auto_fallback();
    test_power_and_aux_boosts();
    test_standalone_timer_cadence();
    test_post_sleep_finger_lift_idle_drop();
    test_disp_pacing_03_04_vblank_guard_and_dwell();
    test_promo_sleep_01_bl_dim_filter();
    test_dp_ext_mirror_60hz_clamp();
    test_dp_disp0_swap_transform_parity();
    test_hw_scanline_2stage_latch_timer();
    test_display_rpmh_active_tcs_hardening();
    test_fbcap_sysctl_verify_gate_and_cmds();
    test_post_latch_boost_and_touch_wake_arming();
    std::printf("PASS [test_promotion]: %d/20 Adaptive ProMotion + VBlank Guard + 2-Stage Latch + RPMh + FBCAP host tests PASSED!\n", gPassed);
    return 0;
}
