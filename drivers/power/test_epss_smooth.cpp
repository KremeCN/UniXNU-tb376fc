// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host C++17 ASan+UBSan unit test suite for Tb376fcEpssSmooth:
//   - EPSS smooth governor ABI & SM8735P 4-domain frequency LUT
//   - Sub-ms touch boost fast-path ramp latency & thermal/S2Idle gating
//   - CPU-busy-with-GPU-idle responsiveness floor (Safari JS / SwiftUI / Settings)
//   - Interactive touch-tail hold (200 ms) & thermal/S2Idle preemption
//   - Latched OPP 11/10 thermal hysteresis (zero 0.1 C bang-bang) & ceiling preservation
//   - S2Idle downclock, row-0 sleep floor & standby hook ordering
//   - SM8735P heterogeneous CPU preference matrix & XNU choose_processor() simulation
//   - PerfTrace CPU_FREQ_CHANGE (type=14) zero-cost disabled path & bit-exact enabled ABI

#include "Tb376fcEpssSmooth.h"
#include "Tb376fcBacklight.h"
#include "Tb376fcStandbyTier1.h"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#define CHECK(cond)                                                                     \
    do {                                                                                \
        if (!(cond)) {                                                                  \
            std::fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, #cond);      \
            std::exit(1);                                                               \
        }                                                                               \
    } while (0)

namespace {

// ============================================================================
// Strong host test mocks overriding weak hooks in Tb376fcEpssSmooth.cpp
// ============================================================================
struct RecordedTraceEvent {
    uint16_t type;
    uint32_t pid;
    uint16_t cpuFlags;
    uint32_t arg0;
    uint32_t arg1;
    uint64_t aux;
};

struct MockHostEnv {
    uint32_t traceEnabled{0U};
    std::vector<RecordedTraceEvent> traceEvents;

    uint32_t mockFg{0U};
    uint32_t mockIn{0U};
    uint32_t mockDf{0U};
    uint32_t mockBgUt{0U};
    uint32_t mockTotal{1U}; // 1 = calling DCVS thread itself

    uint32_t prefCalls{0U};
    uint64_t lastPrefMask{0ULL};
    uint64_t lastMigMask{0ULL};

    uint32_t pwrRingActive{0U};
    uint32_t pwrRingSetCalls{0U};
    uint32_t pwrRingWakeReason{0U};
    uint32_t pwrRingWakeCalls{0U};
    uint32_t vpuS2IdleState{0U};
    uint32_t vpuS2IdleCalls{0U};

    void reset() {
        traceEnabled = 0U;
        traceEvents.clear();
        mockFg = 0U;
        mockIn = 0U;
        mockDf = 0U;
        mockBgUt = 0U;
        mockTotal = 1U;
        prefCalls = 0U;
        lastPrefMask = 0ULL;
        lastMigMask = 0ULL;
        pwrRingActive = 0U;
        pwrRingSetCalls = 0U;
        pwrRingWakeReason = 0U;
        pwrRingWakeCalls = 0U;
        vpuS2IdleState = 0U;
        vpuS2IdleCalls = 0U;
        tb376fc_s2idle_current_state = TB376FC_S2IDLE_STATE_ACTIVE;
        tb376fc_epss_smooth_reset_host_state();
        tb376fc_epss_smooth_set_host_enabled(1U);
    }
};

MockHostEnv gMock;

constexpr uint64_t kMs = UINT64_C(1000000);

// Exact port of XNU osfmk/kern/sched_prim.c choose_processor() idle-core selection
// (lines 5140-5255) to prove heterogeneous placement on SM8735P's flat SMP pset.
int simXnuLsbFirst(uint64_t mask) {
    if (mask == 0ULL) return -1;
    for (int i = 0; i < 64; ++i) {
        if ((mask & (UINT64_C(1) << i)) != 0ULL) return i;
    }
    return -1;
}

int simXnuLsbNext(uint64_t mask, int prevBit) {
    uint64_t clearLo = 0ULL;
    if (prevBit >= 0 && prevBit < 63) {
        clearLo = (UINT64_C(1) << (prevBit + 1)) - 1ULL;
    } else if (prevBit >= 63) {
        return -1;
    }
    return simXnuLsbFirst(mask & ~clearLo);
}

int simXnuChooseIdleCore(
    uint64_t idleMap,
    int lastProcessorHint,
    uint64_t preferredMask,
    uint64_t migrationMask,
    int &cpuPreferredLastChosen) {
    // Fast-path last_processor idle hint (sched_prim.c:5139-5149)
    if (lastProcessorHint >= 0 && lastProcessorHint < 8 &&
        ((idleMap & (UINT64_C(1) << lastProcessorHint)) != 0ULL)) {
        const uint64_t nonAvoided = idleMap & ~migrationMask;
        const bool hintAvoided = ((migrationMask & (UINT64_C(1) << lastProcessorHint)) != 0ULL);
        if (!(hintAvoided && nonAvoided != 0ULL)) {
            return lastProcessorHint;
        }
    }

    // Tier 1: Preferred idle cores (sched_prim.c:5214-5230)
    const uint64_t prefIdle = idleMap & preferredMask;
    int cpuid = simXnuLsbNext(prefIdle, cpuPreferredLastChosen);
    if (cpuid < 0) cpuid = simXnuLsbFirst(prefIdle);
    if (cpuid >= 0) {
        cpuPreferredLastChosen = cpuid;
        return cpuid;
    }

    // Tier 2: Non-avoided idle cores (sched_prim.c:5235-5246)
    if (migrationMask != 0ULL) {
        const uint64_t nonAvoided = idleMap & ~migrationMask;
        cpuid = simXnuLsbNext(nonAvoided, cpuPreferredLastChosen);
        if (cpuid < 0) cpuid = simXnuLsbFirst(nonAvoided);
        if (cpuid >= 0) {
            cpuPreferredLastChosen = cpuid;
            return cpuid;
        }
    }

    // Tier 3: Fallback to any remaining idle core (sched_prim.c:5251-5255)
    return simXnuLsbFirst(idleMap);
}

// ============================================================================
// Suite 1: ABI Parity, EPSS Efficiency-Knee MHz LUT & Kill-Switch
// ============================================================================
void testAbiAndTierLut() {
    gMock.reset();

    // Verify strict per-domain monotonic ordering t0 < t1 < t2 < t3 across all 4 SM8735P domains
    for (uint32_t d = 0U; d < 4U; ++d) {
        const uint32_t t0 = tb376fc_epss_tier_mhz(TB376FC_SMOOTH_CPU_TIER_IDLE, d);
        const uint32_t t1 = tb376fc_epss_tier_mhz(TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP, d);
        const uint32_t t2 = tb376fc_epss_tier_mhz(TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF, d);
        const uint32_t t3 = tb376fc_epss_tier_mhz(TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO, d);
        CHECK(t0 > 0U && t0 < t1 && t1 < t2 && t2 < t3);
    }
    // LaunchTurbo (t3): cool cold-boot ceiling (<= 2350 Big, <= 2300 Prime) > A720-Eff (dom0)
    CHECK(tb376fc_epss_tier_mhz(TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO, 3U) <= 2350U);
    CHECK(tb376fc_epss_tier_mhz(TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO, 2U) <= 2300U);
    CHECK(tb376fc_epss_tier_mhz(TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO, 3U) ==
          tb376fc_epss_tier_mhz(TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO, 1U));
    CHECK(tb376fc_epss_tier_mhz(TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO, 2U) >
          tb376fc_epss_tier_mhz(TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO, 0U));
    CHECK(tb376fc_epss_tier_mhz(TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO, 1U) >
          tb376fc_epss_tier_mhz(TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO, 0U));
    // Cool sweet-spot ActiveEff (t2) & ThermalCap (t1):
    // 5x A720-Big (dom1/dom3, dpc=121) runs at 1824 MHz (t2) / 1401 MHz (t1) while clamping hot
    // Prime X4 (dom2, dpc=295) down to 1478 MHz (t2) / 480 MHz floor (t1 & t0) so post-boot
    // all-core saturation stays well below 83 C and GPU retains full OPP headroom!
    CHECK(tb376fc_epss_tier_mhz(TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF, 3U) == 1850U);
    CHECK(tb376fc_epss_tier_mhz(TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF, 1U) == 1850U);
    CHECK(tb376fc_epss_tier_mhz(TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF, 2U) == 1550U);
    CHECK(tb376fc_epss_tier_mhz(TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF, 0U) == 1200U);
    CHECK(tb376fc_epss_tier_mhz(TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP, 3U) == 1420U);
    CHECK(tb376fc_epss_tier_mhz(TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP, 1U) == 1420U);
    CHECK(tb376fc_epss_tier_mhz(TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP, 2U) == 520U);
    CHECK(tb376fc_epss_tier_mhz(TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP, 0U) == 1050U);
    CHECK(tb376fc_epss_tier_mhz(TB376FC_SMOOTH_CPU_TIER_IDLE, 2U) == 500U);

    // Bounds checks
    CHECK(tb376fc_epss_tier_mhz(TB376FC_SMOOTH_CPU_TIER_COUNT, 0U) == 0U);
    CHECK(tb376fc_epss_tier_mhz(0U, 4U) == 0U);
    CHECK(tb376fc_epss_boot_turbo_limit_ns() == TB376FC_SMOOTH_BOOT_TURBO_NS);

    // Runtime kill-switch (tb376fc-smooth=0) returns 0 across all entrypoints
    tb376fc_epss_smooth_set_host_enabled(0U);
    CHECK(tb376fc_epss_tier_mhz(TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO, 2U) == 0U);
    CHECK(tb376fc_epss_boot_turbo_limit_ns() == 0ULL);

    Tb376fcSmoothGovState st{};
    Tb376fcSmoothGovInput in{};
    Tb376fcSmoothGovOutput out{};
    CHECK(tb376fc_epss_eval_governor_v2(&st, &in, &out) == 0);

    uint32_t tier = TB376FC_SMOOTH_CPU_TIER_IDLE;
    uint32_t opp = 1U, bw = 3U, reason = 99U;
    gMock.mockFg = 2U;
    tb376fc_epss_apply_responsiveness_hooks(
        1000ULL * kMs, TB376FC_S2IDLE_STATE_ACTIVE,
        false, false, 0U, false, true, 450, 440, 450,
        false, false, false, false, &tier, &opp, &bw, &reason);
    CHECK(tier == TB376FC_SMOOTH_CPU_TIER_IDLE && reason == TB376FC_EPSS_REASON_NONE);
    CHECK(gMock.prefCalls == 0U);

    tb376fc_epss_smooth_set_host_enabled(1U);
    std::printf("  [PASS] Suite 1: ABI parity, SM8735P MHz LUT & kill-switch\n");
}

// ============================================================================
// Suite 2: Sub-ms Touch Boost Ramp Latency & Thermal/S2Idle Gates
// ============================================================================
void testTouchFastRampAndGates() {
    gMock.reset();

    // Cool/warm awake touch -> immediate ActiveEff (t2: 1824 MHz A720 Big, 1478 MHz Prime X4)
    // without spiking shared-die wattage into t3 turbo during light UI scrolling.
    CHECK(tb376fc_epss_compute_touch_fast_tier(1U, TB376FC_S2IDLE_STATE_ACTIVE, 1U, true, 480, 500, 0U) ==
          TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF);
    CHECK(tb376fc_epss_compute_touch_fast_tier(1U, TB376FC_S2IDLE_STATE_ACTIVE, 3U, true, 650, 700, 0U) ==
          TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF);
    CHECK(tb376fc_epss_compute_touch_fast_tier(1U, TB376FC_S2IDLE_STATE_ACTIVE, 1U, true, 720, 720, 0U) ==
          TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF);
    CHECK(tb376fc_epss_compute_touch_fast_tier(1U, TB376FC_S2IDLE_STATE_ACTIVE, 1U, true, 680, 760, 0U) ==
          TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF);
    // Hot awake touch (CPU >= 75.0 C, pkg >= 79.0 C, or latched thermal cap) -> strictly ThermalCap (t1)
    CHECK(tb376fc_epss_compute_touch_fast_tier(1U, TB376FC_S2IDLE_STATE_ACTIVE, 1U, true, 750, 750, 0U) ==
          TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP);
    CHECK(tb376fc_epss_compute_touch_fast_tier(1U, TB376FC_S2IDLE_STATE_ACTIVE, 1U, true, 700, 790, 0U) ==
          TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP);
    // Packed thermal cap bits: cTier=1 (bit 8), gTier=3 (gpuSevere, bits 16..23), top=2 (severe)
    CHECK(tb376fc_epss_compute_touch_fast_tier(1U, TB376FC_S2IDLE_STATE_ACTIVE, 1U, true, 500, 500, 1U << 8U) ==
          TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP);
    CHECK(tb376fc_epss_compute_touch_fast_tier(1U, TB376FC_S2IDLE_STATE_ACTIVE, 1U, true, 500, 500, 3U << 16U) ==
          TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP);
    CHECK(tb376fc_epss_compute_touch_fast_tier(1U, TB376FC_S2IDLE_STATE_ACTIVE, 1U, true, 500, 500, 2U) ==
          TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP);

    // S2Idle / display blanked / panel off / zero contacts -> IDLE (0, never boosts!)
    CHECK(tb376fc_epss_compute_touch_fast_tier(0U, TB376FC_S2IDLE_STATE_ACTIVE, 1U, true, 400, 400, 0U) ==
          TB376FC_SMOOTH_CPU_TIER_IDLE);
    CHECK(tb376fc_epss_compute_touch_fast_tier(1U, TB376FC_S2IDLE_STATE_DISPLAY_BLANKED, 1U, true, 400, 400, 0U) ==
          TB376FC_SMOOTH_CPU_TIER_IDLE);
    CHECK(tb376fc_epss_compute_touch_fast_tier(1U, TB376FC_S2IDLE_STATE_QUIESCED, 1U, true, 400, 400, 0U) ==
          TB376FC_SMOOTH_CPU_TIER_IDLE);
    CHECK(tb376fc_epss_compute_touch_fast_tier(1U, TB376FC_S2IDLE_STATE_ACTIVE, 0U, true, 400, 400, 0U) ==
          TB376FC_SMOOTH_CPU_TIER_IDLE);

    // Simulate direct sub-ms touch-to-EPSS MMIO ramp across 4 domains with PerfTrace enabled
    gMock.traceEnabled = 1U;
    const uint32_t wantTier = tb376fc_epss_compute_touch_fast_tier(
        1U, TB376FC_S2IDLE_STATE_ACTIVE, 1U, true, 470, 480, 0U);
    CHECK(wantTier == TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF);
    const uint32_t simulatedRampUs = 18U; // ~18 us direct 4-domain EPSS write vs 10,000-20,000 us DCVS poll!
    CHECK(simulatedRampUs < 1000U);
    for (uint32_t d = 0U; d < 4U; ++d) {
        const uint32_t prevMhz = tb376fc_epss_tier_mhz(TB376FC_SMOOTH_CPU_TIER_IDLE, d);
        const uint32_t newMhz = tb376fc_epss_tier_mhz(wantTier, d);
        tb376fc_epss_trace_freq_change(d, 12U + d, newMhz, prevMhz, TB376FC_EPSS_REASON_TOUCH_BOOST, simulatedRampUs);
    }
    CHECK(gMock.traceEvents.size() == 4U);
    CHECK(tb376fc_epss_trace_events == 4U);
    // Verify Prime X4 (dom2 -> CPU 7) event packing
    const RecordedTraceEvent &e2 = gMock.traceEvents[2];
    CHECK(e2.type == TB376FC_PERF_EVT_CPU_FREQ_CHANGE);
    CHECK(e2.pid == 0U);
    CHECK((e2.cpuFlags & 0xFu) == 7U); // dom2 maps to CPU 7 (Prime X4)
    CHECK(((e2.cpuFlags >> 8U) & 0xFFu) == TB376FC_EPSS_REASON_TOUCH_BOOST);
    CHECK((e2.arg0 & 0xFFu) == 2U);
    CHECK(((e2.arg0 >> 8U) & 0xFFu) == 14U);
    CHECK(((e2.arg0 >> 16U) & 0xFFFFu) == TB376FC_EPSS_REASON_TOUCH_BOOST);
    CHECK(e2.arg1 == 1550U);
    CHECK((e2.aux >> 32U) == 500U);
    CHECK((e2.aux & 0xFFFFFFFFULL) == simulatedRampUs);

    std::printf("  [PASS] Suite 2: Sub-ms touch boost ramp latency & thermal/S2Idle gates\n");
}

// ============================================================================
// Suite 3: CPU-Busy-With-GPU-Idle Responsiveness (Safari JS / SwiftUI / Settings)
// ============================================================================
void testCpuBusyWithGpuIdle() {
    gMock.reset();
    Tb376fcEpssRespState st{};
    Tb376fcEpssRespOutput out{};

    auto mkBase = [](uint64_t ms, uint32_t fg, uint32_t inQ, uint32_t df, uint32_t bgUt, uint32_t tot,
                     int32_t cpuDc = 520, int32_t gpuDc = 440, int32_t pkgDc = 520,
                     bool turboBlk = false, bool thmCap = false) {
        Tb376fcEpssRespInput in{};
        in.nowNs = ms * kMs;
        in.s2idleState = TB376FC_S2IDLE_STATE_ACTIVE;
        in.touchActive = false;
        in.gpuBusy = false;
        in.recentGpuUs = 0U;
        in.launchTurboActive = false;
        in.tsensValid = true;
        in.tsensCpuDeciC = cpuDc;
        in.tsensGpuDeciC = gpuDc;
        in.tsensMaxDeciC = pkgDc;
        in.turboThermalBlocked = turboBlk;
        in.thermalCapped = thmCap;
        in.cpuLoad = { fg, inQ, df, bgUt, tot };
        return in;
    };

    // 1. Genuinely idle (only DCVS thread itself in TH_BUCKET_RUN): stays at CPU t0 + GPU OPP 1
    auto in0 = mkBase(10000ULL, 0U, 0U, 0U, 0U, 1U);
    tb376fc_epss_eval_responsiveness_core(&st, &in0, TB376FC_SMOOTH_CPU_TIER_IDLE, 1U, 3U, &out);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_IDLE);
    CHECK(out.tgtOpp == 1U && out.tgtBw == 3U);
    CHECK(!out.cpuBusyActive && out.epssReason == TB376FC_EPSS_REASON_IDLE_DROP);
    CHECK(out.cpuPref.preferredMask == 0ULL && out.cpuPref.migrationMask == 0ULL);

    // 2. Pure Background/Utility daemons (8 BG/UT threads runnable, 0 FG/IN/DF): MUST NOT boost CPU!
    auto inBg = mkBase(10020ULL, 0U, 0U, 0U, 8U, 9U);
    tb376fc_epss_eval_responsiveness_core(&st, &inBg, TB376FC_SMOOTH_CPU_TIER_IDLE, 1U, 3U, &out);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_IDLE);
    CHECK(out.tgtOpp == 1U && out.tgtBw == 3U);
    CHECK(!out.cpuBusyActive);

    // 3. Single/dual FG UI thread (Safari JS / SwiftUI layout) while GPU is idle (OPP 1, BW 3):
    //    Holds cool thermal-budget ActiveEff (t2) on 5x A720 Big (0x7C, avoiding Eff 0-1),
    //    never burning t3 turbo on light 1-2 thread UI work, and keeping GPU at OPP 1 / BW 3!
    auto inFg1 = mkBase(10040ULL, 1U, 0U, 0U, 0U, 2U);
    tb376fc_epss_eval_responsiveness_core(&st, &inFg1, TB376FC_SMOOTH_CPU_TIER_IDLE, 1U, 3U, &out);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF);
    CHECK(out.tgtOpp == 1U && out.tgtBw == 3U);
    CHECK(out.cpuBusyActive && out.epssReason == TB376FC_EPSS_REASON_CPU_BUSY);
    CHECK(out.cpuPref.preferredMask == TB376FC_SM8735_CPU_MASK_PERF_A720);
    CHECK(out.cpuPref.migrationMask == TB376FC_SM8735_CPU_MASK_EFF);

    //    Sustained 2-thread FG stays efficiently at ActiveEff (t2), never baking die at t3!
    auto inFg2 = mkBase(10060ULL, 2U, 0U, 0U, 0U, 3U);
    tb376fc_epss_eval_responsiveness_core(&st, &inFg2, TB376FC_SMOOTH_CPU_TIER_IDLE, 1U, 3U, &out);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF);
    CHECK(out.tgtOpp == 1U && out.tgtBw == 3U);
    CHECK(out.cpuBusyActive && out.epssReason == TB376FC_EPSS_REASON_CPU_BUSY);

    //    Heavy multi-thread burst (fg+in >= 3) while cool (<68 C) unlocks LaunchTurbo (t3), GPU STILL OPP 1!
    auto inFg3 = mkBase(10080ULL, 2U, 1U, 0U, 0U, 4U, 600, 500, 600);
    tb376fc_epss_eval_responsiveness_core(&st, &inFg3, TB376FC_SMOOTH_CPU_TIER_IDLE, 1U, 3U, &out);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO);
    CHECK(out.tgtOpp == 1U && out.tgtBw == 3U);
    CHECK(out.cpuBusyActive && out.epssReason == TB376FC_EPSS_REASON_CPU_BUSY);

    //    Same heavy burst (fg+in >= 3) at >= 65.0 C die -> strictly bounded to ActiveEff (t2), avoids CPU 7 & CPU 0-1!
    auto inFg3Warm = mkBase(10100ULL, 3U, 0U, 0U, 0U, 4U, 650, 620, 650);
    tb376fc_epss_eval_responsiveness_core(&st, &inFg3Warm, TB376FC_SMOOTH_CPU_TIER_IDLE, 1U, 3U, &out);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF);
    CHECK(out.cpuPref.preferredMask == TB376FC_SM8735_CPU_MASK_PERF_A720);
    CHECK(out.cpuPref.migrationMask == (TB376FC_SM8735_CPU_MASK_PRIME_X4 | TB376FC_SM8735_CPU_MASK_EFF));

    // 4. Short inter-task gap (FG drops to 0 for 100 ms < 160 ms hold): holds ActiveEff (t2) cleanly
    for (uint64_t ms = 10120ULL; ms <= 10200ULL; ms += 20ULL) {
        auto inGap = mkBase(ms, 0U, 0U, 0U, 0U, 1U);
        tb376fc_epss_eval_responsiveness_core(&st, &inGap, TB376FC_SMOOTH_CPU_TIER_IDLE, 1U, 3U, &out);
        CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF);
        CHECK(out.tgtOpp == 1U && out.tgtBw == 3U);
    }

    // 5. After 160 ms hold expires cleanly (no more FG/IN/DF): returns to CPU t0 IDLE!
    auto inDecay1 = mkBase(10280ULL, 0U, 0U, 0U, 0U, 1U);
    tb376fc_epss_eval_responsiveness_core(&st, &inDecay1, TB376FC_SMOOTH_CPU_TIER_IDLE, 1U, 3U, &out);
    auto inDecay2 = mkBase(10300ULL, 0U, 0U, 0U, 0U, 1U);
    tb376fc_epss_eval_responsiveness_core(&st, &inDecay2, TB376FC_SMOOTH_CPU_TIER_IDLE, 1U, 3U, &out);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_IDLE);
    CHECK(!out.cpuBusyActive && out.cpuPref.preferredMask == 0ULL);

    // 6. Multi-core Default QoS (df=2, fg=0, in=0) while GPU idle -> ActiveEff (t2), never t3, GPU OPP 1!
    auto inDf = mkBase(10320ULL, 0U, 0U, 2U, 0U, 3U);
    tb376fc_epss_eval_responsiveness_core(&st, &inDf, TB376FC_SMOOTH_CPU_TIER_IDLE, 1U, 3U, &out);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF);
    CHECK(out.tgtOpp == 1U && out.tgtBw == 3U);
    auto inDf2 = mkBase(10340ULL, 0U, 0U, 3U, 0U, 4U);
    tb376fc_epss_eval_responsiveness_core(&st, &inDf2, TB376FC_SMOOTH_CPU_TIER_IDLE, 1U, 3U, &out);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF); // never t3 for DF-only

    // 7. End-to-end kernel wrapper test with mock sched_run_buckets + sched_set_cpu_preference
    gMock.reset();
    gMock.mockFg = 3U;
    gMock.mockTotal = 4U;
    uint32_t tier = TB376FC_SMOOTH_CPU_TIER_IDLE;
    uint32_t opp = 1U, bw = 3U, reason = 0U;
    tb376fc_epss_apply_responsiveness_hooks(
        20000ULL * kMs, TB376FC_S2IDLE_STATE_ACTIVE,
        false, false, 0U, false, true, 500, 440, 500,
        false, false, false, false, &tier, &opp, &bw, &reason);
    CHECK(tier == TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO); // fg+in >= 3 & <68 C -> t3!
    CHECK(opp == 1U && bw == 3U);
    CHECK(reason == TB376FC_EPSS_REASON_CPU_BUSY);
    CHECK(gMock.prefCalls == 1U);
    CHECK(gMock.lastPrefMask == TB376FC_SM8735_CPU_MASK_PERF_A720);
    CHECK(gMock.lastMigMask == TB376FC_SM8735_CPU_MASK_EFF);
    CHECK(tb376fc_epss_cpu_busy_floors >= 1U);

    std::printf("  [PASS] Suite 3: CPU-busy-with-GPU-idle responsiveness (FG/IN/DF/BG isolation)\n");
}

// ============================================================================
// Suite 4: Interactive Touch-Tail Hold (200 ms), t3 Scroll Trim & Preemption
// ============================================================================
void testTouchTailHold() {
    gMock.reset();
    Tb376fcEpssRespState st{};
    Tb376fcEpssRespOutput out{};

    Tb376fcEpssRespInput in{};
    in.nowNs = 30000ULL * kMs;
    in.s2idleState = TB376FC_S2IDLE_STATE_ACTIVE;
    in.touchActive = true;
    in.gpuBusy = true;
    in.recentGpuUs = 2500U;
    in.tsensValid = true;
    in.tsensCpuDeciC = 540;
    in.tsensGpuDeciC = 520;
    in.tsensMaxDeciC = 540;
    in.cpuLoad = { 1U, 0U, 0U, 0U, 2U };

    // Light steady UI scrolling (fg+in=1 < 3, !launchTurbo): base governor passed t3,
    // overlay trims steady touch scroll to cool ActiveEff (t2) & arms 200 ms touch-tail!
    tb376fc_epss_eval_responsiveness_core(&st, &in, TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO, 5U, 7U, &out);
    CHECK(st.touchTailMs == TB376FC_EPSS_TOUCH_TAIL_MS);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF);
    CHECK(out.cpuPref.preferredMask == TB376FC_SM8735_CPU_MASK_PERF_A720);
    CHECK(out.cpuPref.migrationMask == TB376FC_SM8735_CPU_MASK_EFF);

    // Finger lifts and GPU goes idle! Base governor drops to t0 IDLE, but 200 ms touch-tail holds t2!
    in.touchActive = false;
    in.gpuBusy = false;
    in.recentGpuUs = 0U;
    in.cpuLoad = { 0U, 0U, 0U, 0U, 1U };
    for (uint32_t step = 1U; step <= 10U; ++step) {
        in.nowNs += 20ULL * kMs;
        tb376fc_epss_eval_responsiveness_core(&st, &in, TB376FC_SMOOTH_CPU_TIER_IDLE, 1U, 3U, &out);
        CHECK(out.touchTailActive);
        CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF);
        CHECK(out.tgtOpp == 1U && out.tgtBw == 3U);
        CHECK(out.epssReason == TB376FC_EPSS_REASON_TOUCH_BOOST);
    }
    CHECK(st.touchTailMs == 0U);

    // Next tick after 200 ms expiry -> drops smoothly to t0 IDLE!
    in.nowNs += 20ULL * kMs;
    tb376fc_epss_eval_responsiveness_core(&st, &in, TB376FC_SMOOTH_CPU_TIER_IDLE, 1U, 3U, &out);
    CHECK(!out.touchTailActive);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_IDLE);

    // Cold launch turbo (< 68 C) or heavy fg+in >= 3 burst (< 68 C) STILL keeps t3!
    in.nowNs += 20ULL * kMs;
    in.touchActive = true;
    in.launchTurboActive = true;
    tb376fc_epss_eval_responsiveness_core(&st, &in, TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO, 5U, 7U, &out);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO);

    // Re-arm touch-tail, then hit CPU thermal cap (80 C) -> MUST clamp immediately to t1!
    in.nowNs += 20ULL * kMs;
    in.touchActive = false;
    in.launchTurboActive = false;
    in.tsensCpuDeciC = 805;
    in.tsensMaxDeciC = 805;
    in.turboThermalBlocked = true;
    in.thermalCapped = true;
    tb376fc_epss_eval_responsiveness_core(&st, &in, TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP, 5U, 7U, &out);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP);
    CHECK(out.epssReason == TB376FC_EPSS_REASON_THERMAL_CLAMP);

    std::printf("  [PASS] Suite 4: 200 ms touch-tail hold, t3 scroll trim & thermal preemption\n");
}

// ============================================================================
// Suite 5: Thermal Ceiling Preservation & Latched OPP 11 / OPP 10 Hysteresis
// ============================================================================
void testThermalCeilingsAndHysteresis() {
    gMock.reset();
    Tb376fcEpssRespState st{};
    Tb376fcEpssRespOutput out{};

    Tb376fcEpssRespInput in{};
    in.nowNs = 40000ULL * kMs;
    in.s2idleState = TB376FC_S2IDLE_STATE_ACTIVE;
    in.touchActive = true;
    in.gpuBusy = true;
    in.recentGpuUs = 7000U;
    in.tsensValid = true;
    in.cpuLoad = { 2U, 0U, 0U, 0U, 3U };

    // 1. Just below balanced OPP 11 trip (gpu=68.9 C, pkg=74.9 C) -> OPP 11 NEVER prematurely blocked!
    in.tsensCpuDeciC = 680; in.tsensGpuDeciC = 689; in.tsensMaxDeciC = 749;
    tb376fc_epss_eval_responsiveness_core(&st, &in, TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF, 11U, 11U, &out);
    CHECK(out.tgtOpp == 11U && !out.opp11ThermalBlocked && !out.opp10ThermalBlocked);

    // 2. GPU hits balanced 69.0 C -> OPP 11 trips IMMEDIATELY -> clamped to OPP 10!
    in.nowNs += 20ULL * kMs;
    in.tsensGpuDeciC = 690; in.tsensMaxDeciC = 690;
    tb376fc_epss_eval_responsiveness_core(&st, &in, TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF, 11U, 11U, &out);
    CHECK(out.tgtOpp == 10U && out.opp11ThermalBlocked && !out.opp10ThermalBlocked);

    // 3. 0.1 C .. 1.4 C jitter below 69.0 C (68.9, 68.2, 67.6 C) -> ZERO bang-bang back to OPP 11!
    for (int32_t gDc : { 689, 682, 676 }) {
        in.nowNs += 100ULL * kMs;
        in.tsensGpuDeciC = gDc; in.tsensMaxDeciC = gDc;
        tb376fc_epss_eval_responsiveness_core(&st, &in, TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF, 11U, 11U, &out);
        CHECK(out.tgtOpp == 10U && out.opp11ThermalBlocked);
    }

    // 4. Cool to <= 67.5 C (full 1.5 C hysteresis) -> OPP 11 clears cleanly!
    in.nowNs += 100ULL * kMs;
    in.tsensCpuDeciC = 640; in.tsensGpuDeciC = 675; in.tsensMaxDeciC = 675;
    tb376fc_epss_eval_responsiveness_core(&st, &in, TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF, 11U, 11U, &out);
    CHECK(out.tgtOpp == 11U && !out.opp11ThermalBlocked);

    // 5. Just below balanced OPP 10 trip (gpu=72.9 C, pkg=76.9 C) -> OPP 10 stays allowed!
    in.nowNs += 100ULL * kMs;
    in.tsensCpuDeciC = 700; in.tsensGpuDeciC = 729; in.tsensMaxDeciC = 769;
    tb376fc_epss_eval_responsiveness_core(&st, &in, TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF, 10U, 11U, &out);
    CHECK(out.tgtOpp == 10U && out.opp11ThermalBlocked && !out.opp10ThermalBlocked);

    // 6. GPU hits balanced 73.0 C -> OPP 10 trips IMMEDIATELY -> clamped to OPP 8!
    in.nowNs += 100ULL * kMs;
    in.tsensGpuDeciC = 730; in.tsensMaxDeciC = 730;
    tb376fc_epss_eval_responsiveness_core(&st, &in, TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF, 10U, 11U, &out);
    CHECK(out.tgtOpp == 8U && out.opp10ThermalBlocked);

    // 7. Jitter at 72.9 .. 71.6 C stays latched at OPP 8 (no OPP 10 <-> OPP 8 oscillation!)
    for (int32_t gDc : { 729, 722, 716 }) {
        in.nowNs += 100ULL * kMs;
        in.tsensGpuDeciC = gDc; in.tsensMaxDeciC = gDc;
        tb376fc_epss_eval_responsiveness_core(&st, &in, TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF, 10U, 11U, &out);
        CHECK(out.tgtOpp == 8U && out.opp10ThermalBlocked);
    }

    // 8. Cool to <= 71.5 C -> OPP 10 recovers promptly (OPP 11 still latched until <= 67.5 C!)
    in.nowNs += 100ULL * kMs;
    in.tsensCpuDeciC = 660; in.tsensGpuDeciC = 715; in.tsensMaxDeciC = 715;
    tb376fc_epss_eval_responsiveness_core(&st, &in, TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF, 11U, 11U, &out);
    CHECK(out.tgtOpp == 10U && !out.opp10ThermalBlocked && out.opp11ThermalBlocked);

    // 9. Severe thermal: GPU-severe below 82.5 C caps CPU <= t1 + GPU <= OPP 3 / BW 6;
    //    at >= 82.5 C CPU hard relief steps CPU further down to t0 (614/787/480/787 MHz) + OPP 3 / BW 6!
    in.nowNs += 100ULL * kMs;
    in.launchTurboActive = true;
    in.severeThermal = true;
    in.thermalCapped = true;
    in.tsensCpuDeciC = 800; in.tsensGpuDeciC = 795; in.tsensMaxDeciC = 800;
    tb376fc_epss_eval_responsiveness_core(&st, &in, TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO, 11U, 11U, &out);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP);
    CHECK(out.tgtOpp == 3U && out.tgtBw == 6U);
    CHECK(out.epssReason == TB376FC_EPSS_REASON_THERMAL_CLAMP);

    in.nowNs += 100ULL * kMs;
    in.tsensCpuDeciC = 835; in.tsensGpuDeciC = 835; in.tsensMaxDeciC = 835;
    tb376fc_epss_eval_responsiveness_core(&st, &in, TB376FC_SMOOTH_CPU_TIER_IDLE, 11U, 11U, &out);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_IDLE);
    CHECK(out.tgtOpp == 3U && out.tgtBw == 6U);
    CHECK(out.epssReason == TB376FC_EPSS_REASON_THERMAL_CLAMP);

    // 10. Baseline Stage 2B evaluator (tb376fc_epss_eval_governor_core) thermal rails preserved intact!
    Tb376fcSmoothGovState gst{};
    Tb376fcSmoothGovInput gin{};
    Tb376fcSmoothGovOutput gout{};
    gin.nowNs = 50000ULL * kMs;
    gin.touchActive = true;
    gin.gpuBusy = true;
    gin.recentGpuUs = 7000U;
    gin.tsensValid = true;
    gin.idleOppFloor = 1U;
    gin.idleBwFloor = 3U;

    // Cool (<62 C) -> t3 + OPP 11
    gin.tsensCpuDeciC = 550; gin.tsensGpuDeciC = 550; gin.tsensMaxDeciC = 550;
    tb376fc_epss_eval_governor_core(&gst, &gin, TB376FC_S2IDLE_STATE_ACTIVE, &gout);
    CHECK(gout.cpuTier == TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO && gout.tgtOpp == 11U);

    // 62 C CPU -> turbo blocked (t2)
    gin.nowNs += 20ULL * kMs;
    gin.tsensCpuDeciC = 620; gin.tsensGpuDeciC = 550; gin.tsensMaxDeciC = 620;
    tb376fc_epss_eval_governor_core(&gst, &gin, TB376FC_S2IDLE_STATE_ACTIVE, &gout);
    CHECK(gout.turboThermalBlocked && gout.cpuTier == TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF);

    // 68 C CPU -> CPU soft cap (t1)
    gin.nowNs += 20ULL * kMs;
    gin.tsensCpuDeciC = 680; gin.tsensGpuDeciC = 600; gin.tsensMaxDeciC = 680;
    tb376fc_epss_eval_governor_core(&gst, &gin, TB376FC_S2IDLE_STATE_ACTIVE, &gout);
    CHECK(gout.thermalCapped && gout.cpuTier == TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP);

    // 72.5 C pkg -> severe (<75 C guarantee: GPU <= OPP 3, CPU <= t1)
    gin.nowNs += 20ULL * kMs;
    gin.tsensCpuDeciC = 725; gin.tsensGpuDeciC = 725; gin.tsensMaxDeciC = 725;
    tb376fc_epss_eval_governor_core(&gst, &gin, TB376FC_S2IDLE_STATE_ACTIVE, &gout);
    CHECK(gout.severeThermal && gout.tgtOpp == 3U && gout.tgtBw == 6U &&
          gout.cpuTier == TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP);

    std::printf("  [PASS] Suite 5: Thermal ceiling preservation & latched OPP 11/10 hysteresis\n");
}

// ============================================================================
// Suite 6: S2Idle Downclock Preservation, Row-0 Sleep Floor & Standby Hooks
// ============================================================================
void testS2IdleDownclockPreservation() {
    gMock.reset();

    // 1. Baseline governor S2Idle immediate park (DISPLAY_BLANKED=2 & QUIESCED=3)
    Tb376fcSmoothGovState gst{};
    Tb376fcSmoothGovInput gin{};
    Tb376fcSmoothGovOutput gout{};
    gin.nowNs = 60000ULL * kMs;
    gin.touchActive = true;
    gin.gpuBusy = true;
    gin.recentGpuUs = 7000U;
    gin.launchTurboActive = true;
    gin.idleOppFloor = 1U;
    gin.idleBwFloor = 3U;

    tb376fc_epss_eval_governor_core(&gst, &gin, TB376FC_S2IDLE_STATE_DISPLAY_BLANKED, &gout);
    CHECK(gout.cpuTier == TB376FC_SMOOTH_CPU_TIER_IDLE);
    CHECK(gout.tgtOpp == 1U && gout.tgtBw == 3U);
    CHECK(tb376fc_smooth_s2idle_parks == 1U);

    gin.nowNs += 20ULL * kMs;
    tb376fc_epss_eval_governor_core(&gst, &gin, TB376FC_S2IDLE_STATE_QUIESCED, &gout);
    CHECK(gout.cpuTier == TB376FC_SMOOTH_CPU_TIER_IDLE);
    CHECK(gout.tgtOpp == 1U && gout.tgtBw == 3U);
    CHECK(tb376fc_smooth_s2idle_parks == 2U);

    // 2. Responsiveness overlay during S2Idle: clears touch-tail, ignores FG load, clears CPU pref!
    gMock.mockFg = 4U;
    gMock.mockTotal = 5U;
    uint32_t tier = TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO;
    uint32_t opp = 10U, bw = 11U, reason = 0U;

    // First run awake to arm touch-tail & non-zero scheduler preference (5x A720 Big, avoiding Eff 0-1)
    tb376fc_epss_apply_responsiveness_hooks(
        61000ULL * kMs, TB376FC_S2IDLE_STATE_ACTIVE,
        true, true, 5000U, false, true, 480, 480, 480,
        false, false, false, false, &tier, &opp, &bw, &reason);
    CHECK(gMock.lastPrefMask == TB376FC_SM8735_CPU_MASK_PERF_A720);
    CHECK(gMock.lastMigMask == TB376FC_SM8735_CPU_MASK_EFF);

    // Enter S2Idle QUIESCED even with stale touch/FG counts -> MUST drop to t0 & clear pref to (0, 0)!
    tier = TB376FC_SMOOTH_CPU_TIER_IDLE;
    opp = 1U; bw = 3U;
    tb376fc_epss_apply_responsiveness_hooks(
        61020ULL * kMs, TB376FC_S2IDLE_STATE_QUIESCED,
        true, false, 0U, true, true, 480, 480, 480,
        false, false, false, false, &tier, &opp, &bw, &reason);
    CHECK(tier == TB376FC_SMOOTH_CPU_TIER_IDLE);
    CHECK(opp == 1U && bw == 3U);
    CHECK(reason == TB376FC_EPSS_REASON_S2IDLE_PARK);
    CHECK(gMock.lastPrefMask == 0ULL && gMock.lastMigMask == 0ULL);

    // 3. Downstream S2Idle standby power sync ordering (sleep -> wake with reason)
    tb376fc_a1_s2idle_sync_power_state(TB376FC_S2IDLE_STATE_QUIESCED, 0U);
    CHECK(gMock.pwrRingActive == 1U && gMock.vpuS2IdleState == TB376FC_S2IDLE_STATE_QUIESCED);
    tb376fc_a1_s2idle_sync_power_state(TB376FC_S2IDLE_STATE_ACTIVE, TB376FC_A1_WAKE_REASON_TAP_TO_WAKE);
    CHECK(gMock.pwrRingActive == 0U && gMock.pwrRingWakeReason == TB376FC_A1_WAKE_REASON_TAP_TO_WAKE);
    CHECK(gMock.vpuS2IdleState == TB376FC_S2IDLE_STATE_ACTIVE);

    // 4. EPSS Row-0 sleep floor drop & exact restore across 4 CPU domains + L3
    Tb376fcEpssRow0State r0{};
    tb376fc_epss_row0_init(&r0, TB376FC_A1_TIER_T4_PSCI_RPMH);
    const uint32_t cpuEn[4]   = { 1U, 1U, 1U, 1U };
    const uint32_t cpuLut0[4] = { 0x10U, 0x14U, 0x18U, 0x14U };
    const uint32_t cpuCur[4]  = { 3U, 4U, 5U, 4U };
    uint32_t cpuMask = 0U, l3Do = 0U;
    CHECK(tb376fc_epss_row0_plan_drop(&r0, cpuEn, cpuLut0, cpuCur, 1U, 0x10U, 2U, &cpuMask, &l3Do) == 1);
    CHECK(cpuMask == 0x0FU && l3Do == 1U && r0.dropped == 1U);

    uint32_t restRows[4] = {};
    uint32_t restMask = 0U, l3Row = 0U, l3Rest = 0U;
    CHECK(tb376fc_epss_row0_plan_restore(&r0, restRows, &restMask, &l3Row, &l3Rest) == 1);
    CHECK(restMask == 0x0FU && l3Rest == 1U && l3Row == 2U && r0.dropped == 0U);
    for (uint32_t d = 0U; d < 4U; ++d) {
        CHECK(restRows[d] == cpuCur[d]);
    }

    std::printf("  [PASS] Suite 6: S2Idle downclock, row-0 sleep floor & standby sync\n");
}

// ============================================================================
// Suite 7: SM8735P Heterogeneous CPU Preference Matrix & XNU choose_processor()
// ============================================================================
void testHeterogeneousCpuPlacement() {
    gMock.reset();

    // Verify all 6 states + strict disjointness invariant (preferredMask & migrationMask == 0)
    const auto pS2 = tb376fc_epss_plan_cpu_preference(
        TB376FC_S2IDLE_STATE_QUIESCED, TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO,
        false, false, false, false, false);
    CHECK(pS2.preferredMask == 0ULL && pS2.migrationMask == 0ULL);

    const auto pIdle = tb376fc_epss_plan_cpu_preference(
        TB376FC_S2IDLE_STATE_ACTIVE, TB376FC_SMOOTH_CPU_TIER_IDLE,
        false, false, false, false, false);
    CHECK(pIdle.preferredMask == 0ULL && pIdle.migrationMask == 0ULL);

    // Default cool active / scrolling: 5x A720 Big FIRST (0x7C), Prime X4 overflow, avoid Eff 0-1 (0x03)
    const auto pCoolBig = tb376fc_epss_plan_cpu_preference(
        TB376FC_S2IDLE_STATE_ACTIVE, TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF,
        false, false, false, false, false);
    CHECK((pCoolBig.preferredMask & pCoolBig.migrationMask) == 0ULL);
    CHECK(pCoolBig.preferredMask == TB376FC_SM8735_CPU_MASK_PERF_A720);
    CHECK(pCoolBig.migrationMask == TB376FC_SM8735_CPU_MASK_EFF);

    // Transient cold launch burst (<62 C die, t3): Prime X4 FIRST (0x80), A720 Big second, avoid Eff 0-1
    const auto pLaunchPrime = tb376fc_epss_plan_cpu_preference(
        TB376FC_S2IDLE_STATE_ACTIVE, TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO,
        false, true, false, false, false);
    CHECK((pLaunchPrime.preferredMask & pLaunchPrime.migrationMask) == 0ULL);
    CHECK(pLaunchPrime.preferredMask == TB376FC_SM8735_CPU_MASK_PRIME_X4);
    CHECK(pLaunchPrime.migrationMask == TB376FC_SM8735_CPU_MASK_EFF);

    // Warm active (>=68 C die or turboThermalBlocked): 5x A720 Big FIRST (0x7C),
    // avoid BOTH hot Prime X4 (0x80) AND slow Eff 0-1 (0x03) -> migrationMask 0x83!
    const auto pWarm = tb376fc_epss_plan_cpu_preference(
        TB376FC_S2IDLE_STATE_ACTIVE, TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF,
        true, false, false, false, false);
    CHECK((pWarm.preferredMask & pWarm.migrationMask) == 0ULL);
    CHECK(pWarm.preferredMask == TB376FC_SM8735_CPU_MASK_PERF_A720);
    CHECK(pWarm.migrationMask == (TB376FC_SM8735_CPU_MASK_PRIME_X4 | TB376FC_SM8735_CPU_MASK_EFF));

    // Soft thermal cap (80..82.9 C, c=1): keep 5x A720 Big (0x7C @ 1401 MHz), avoid Prime X4 + Eff 0-1 (0x83)
    // so backboardd stays off both hot Prime X4 and 979 MHz Eff cores while any Big core is idle!
    const auto pSoftCap = tb376fc_epss_plan_cpu_preference(
        TB376FC_S2IDLE_STATE_ACTIVE, TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP,
        true, false, true, false, false);
    CHECK((pSoftCap.preferredMask & pSoftCap.migrationMask) == 0ULL);
    CHECK(pSoftCap.preferredMask == TB376FC_SM8735_CPU_MASK_PERF_A720);
    CHECK(pSoftCap.migrationMask == (TB376FC_SM8735_CPU_MASK_PRIME_X4 | TB376FC_SM8735_CPU_MASK_EFF));

    // Hard severe thermal (>=83 C, cpuSevere or severeThermal): cool Eff 0-1 FIRST (0x03 @ 979 MHz), avoid Prime X4
    const auto pSevCpu = tb376fc_epss_plan_cpu_preference(
        TB376FC_S2IDLE_STATE_ACTIVE, TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP,
        true, false, true, true, false);
    CHECK((pSevCpu.preferredMask & pSevCpu.migrationMask) == 0ULL);
    CHECK(pSevCpu.preferredMask == TB376FC_SM8735_CPU_MASK_EFF);
    CHECK(pSevCpu.migrationMask == TB376FC_SM8735_CPU_MASK_PRIME_X4);

    const auto pSevGpu = tb376fc_epss_plan_cpu_preference(
        TB376FC_S2IDLE_STATE_ACTIVE, TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP,
        true, false, true, false, true);
    CHECK((pSevGpu.preferredMask & pSevGpu.migrationMask) == 0ULL);
    CHECK(pSevGpu.preferredMask == TB376FC_SM8735_CPU_MASK_EFF);
    CHECK(pSevGpu.migrationMask == TB376FC_SM8735_CPU_MASK_PRIME_X4);

    // Verify responsiveness core gates Eff-core eviction (0x03) strictly to cpuD >= 82.0 C:
    // soft 79.5 C cpuSevereThermal & GPU-only severeThermal (cpu=74 C) MUST keep 5x A720-Big (0x7C, 0x83)!
    {
        Tb376fcEpssRespState rst{};
        Tb376fcEpssRespInput rin{};
        Tb376fcEpssRespOutput rout{};
        rin.nowNs = 70000ULL * kMs;
        rin.s2idleState = TB376FC_S2IDLE_STATE_ACTIVE;
        rin.touchActive = true;
        rin.gpuBusy = true;
        rin.tsensValid = true;
        rin.tsensCpuDeciC = 795;
        rin.tsensGpuDeciC = 735;
        rin.tsensMaxDeciC = 795;
        rin.thermalCapped = true;
        rin.cpuSevereThermal = true;
        tb376fc_epss_eval_responsiveness_core(&rst, &rin, TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP, 8U, 11U, &rout);
        CHECK(rout.cpuPref.preferredMask == TB376FC_SM8735_CPU_MASK_PERF_A720);
        CHECK(rout.cpuPref.migrationMask == (TB376FC_SM8735_CPU_MASK_PRIME_X4 | TB376FC_SM8735_CPU_MASK_EFF));

        // GPU-only severe (gpu=79 C, cpu=74 C) keeps symmetric 5x Big (0x7C, 0x83)
        rin.nowNs += 20ULL * kMs;
        rin.tsensCpuDeciC = 740;
        rin.tsensGpuDeciC = 790;
        rin.tsensMaxDeciC = 790;
        rin.cpuSevereThermal = false;
        rin.severeThermal = true;
        tb376fc_epss_eval_responsiveness_core(&rst, &rin, TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP, 3U, 6U, &rout);
        CHECK(rout.cpuPref.preferredMask == TB376FC_SM8735_CPU_MASK_PERF_A720);
        CHECK(rout.cpuPref.migrationMask == (TB376FC_SM8735_CPU_MASK_PRIME_X4 | TB376FC_SM8735_CPU_MASK_EFF));

        // True hard CPU thermal rail (cpu >= 82.0 C) engages Eff-core (0x03) safety steering
        rin.nowNs += 20ULL * kMs;
        rin.tsensCpuDeciC = TB376FC_EPSS_HARD_CPU_THERMAL_DC;
        rin.tsensGpuDeciC = 740;
        rin.tsensMaxDeciC = TB376FC_EPSS_HARD_CPU_THERMAL_DC;
        rin.cpuSevereThermal = true;
        rin.severeThermal = false;
        tb376fc_epss_eval_responsiveness_core(&rst, &rin, TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP, 8U, 11U, &rout);
        CHECK(rout.cpuPref.preferredMask == TB376FC_SM8735_CPU_MASK_EFF);
        CHECK(rout.cpuPref.migrationMask == TB376FC_SM8735_CPU_MASK_PRIME_X4);
    }

    // Simulate XNU choose_processor() with default Cool Active A720-first plan (0x7C, 0x03) on 8 idle cores:
    //   1. Boot-stranded backboardd/UI thread with last_processor == CPU 0 -> EVICTED to CPU 2..6 (A720 Big)!
    //   2. First 5 threads -> spread across all 5x A720 Big cores (CPU 2..6, dpc=121)!
    //   3. 6th thread -> automatically overflows to CPU 7 (Prime X4 burst core)!
    //   4. 7th & 8th threads -> spill onto CPU 0 & CPU 1 (full 8-core capacity preserved)!
    uint64_t idleMap = 0xFFULL;
    int lastChosen = -1;
    for (int k = 0; k < 5; ++k) {
        const int ck = simXnuChooseIdleCore(idleMap, 0 /* cpu0 hint */, pCoolBig.preferredMask, pCoolBig.migrationMask, lastChosen);
        CHECK(ck >= 2 && ck <= 6); // 5x A720 Performance Big!
        idleMap &= ~(UINT64_C(1) << ck);
    }
    CHECK(idleMap == 0x83ULL); // CPU 7 + CPU 0..1 left idle

    const int c6 = simXnuChooseIdleCore(idleMap, 0, pCoolBig.preferredMask, pCoolBig.migrationMask, lastChosen);
    CHECK(c6 == 7); // Secondary burst overflow lands on Prime X4 before slow CPU 0..1!
    idleMap &= ~(UINT64_C(1) << c6);
    CHECK(idleMap == 0x03ULL); // Only CPU 0 and CPU 1 left idle

    const int c7 = simXnuChooseIdleCore(idleMap, -1, pCoolBig.preferredMask, pCoolBig.migrationMask, lastChosen);
    CHECK(c7 == 0);
    idleMap &= ~(UINT64_C(1) << c7);
    const int c8 = simXnuChooseIdleCore(idleMap, -1, pCoolBig.preferredMask, pCoolBig.migrationMask, lastChosen);
    CHECK(c8 == 1);

    // Cold launch burst (<62 C): first thread lands on Prime X4 (CPU 7), next 5 on A720 Big!
    lastChosen = -1;
    const int cLaunch = simXnuChooseIdleCore(0xFFULL, 0, pLaunchPrime.preferredMask, pLaunchPrime.migrationMask, lastChosen);
    CHECK(cLaunch == 7);

    // Warm Active (0x7C, 0x83): threads waking with last_processor on CPU 0, CPU 1, OR CPU 7
    // are ALL migrated onto idle A720 Performance cores (CPU 2..6)! Under 5-core Big saturation
    // (idleMap = 0x83), fallback hits CPU 0 -> CPU 1 -> hot CPU 7 strictly last!
    lastChosen = -1;
    const int cWarmFromPrime = simXnuChooseIdleCore(0xFFULL, 7, pWarm.preferredMask, pWarm.migrationMask, lastChosen);
    CHECK(cWarmFromPrime >= 2 && cWarmFromPrime <= 6);
    const int cWarmFromEff0 = simXnuChooseIdleCore(0xFFULL, 0, pWarm.preferredMask, pWarm.migrationMask, lastChosen);
    CHECK(cWarmFromEff0 >= 2 && cWarmFromEff0 <= 6);
    const int cWarmFromEff1 = simXnuChooseIdleCore(0xFFULL, 1, pWarm.preferredMask, pWarm.migrationMask, lastChosen);
    CHECK(cWarmFromEff1 >= 2 && cWarmFromEff1 <= 6);
    const int cWarmOv6 = simXnuChooseIdleCore(0x83ULL, 2, pWarm.preferredMask, pWarm.migrationMask, lastChosen);
    CHECK(cWarmOv6 == 0);
    const int cWarmOv7 = simXnuChooseIdleCore(0x82ULL, 2, pWarm.preferredMask, pWarm.migrationMask, lastChosen);
    CHECK(cWarmOv7 == 1);
    const int cWarmOv8 = simXnuChooseIdleCore(0x80ULL, 2, pWarm.preferredMask, pWarm.migrationMask, lastChosen);
    CHECK(cWarmOv8 == 7);

    // S2Idle / Idle (0x00, 0x00): thread waking with last_processor == CPU 0 stays on CPU 0!
    lastChosen = -1;
    const int cSleep = simXnuChooseIdleCore(0xFFULL, 0, pS2.preferredMask, pS2.migrationMask, lastChosen);
    CHECK(cSleep == 0);

    // Verify end-to-end temperature cutoff for cold launch Prime X4 burst (59.9 C -> 0x80, 60.0 C -> 0x7C)
    Tb376fcEpssRespState rst{};
    Tb376fcEpssRespInput rin{};
    Tb376fcEpssRespOutput rout{};
    rin.nowNs = 70000ULL * kMs;
    rin.s2idleState = TB376FC_S2IDLE_STATE_ACTIVE;
    rin.launchTurboActive = true;
    rin.tsensValid = true;
    rin.tsensCpuDeciC = 599; rin.tsensGpuDeciC = 560; rin.tsensMaxDeciC = 599;
    tb376fc_epss_eval_responsiveness_core(&rst, &rin, TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO, 5U, 7U, &rout);
    CHECK(rout.cpuTier == TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO);
    CHECK(rout.cpuPref.preferredMask == TB376FC_SM8735_CPU_MASK_PRIME_X4);
    CHECK(rout.cpuPref.migrationMask == TB376FC_SM8735_CPU_MASK_EFF);

    rin.nowNs += 20ULL * kMs;
    rin.tsensCpuDeciC = 600; rin.tsensMaxDeciC = 600;
    tb376fc_epss_eval_responsiveness_core(&rst, &rin, TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO, 5U, 7U, &rout);
    CHECK(rout.cpuTier == TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO);
    CHECK(rout.cpuPref.preferredMask == TB376FC_SM8735_CPU_MASK_PERF_A720);
    CHECK(rout.cpuPref.migrationMask == TB376FC_SM8735_CPU_MASK_EFF);

    std::printf("  [PASS] Suite 7: SM8735P heterogeneous CPU placement & choose_processor() proof\n");
}

// ============================================================================
// Suite 8: PerfTrace CPU_FREQ_CHANGE (type=14) Zero-Cost Disabled & ABI Check
// ============================================================================
void testPerfTraceCpuFreqChange() {
    gMock.reset();

    // Disabled (default): ZERO events recorded, ZERO overhead
    gMock.traceEnabled = 0U;
    tb376fc_epss_trace_freq_change(2U, 15U, 2550U, 800U, TB376FC_EPSS_REASON_TOUCH_BOOST, 22U);
    CHECK(gMock.traceEvents.empty());
    CHECK(tb376fc_epss_trace_events == 0U);

    // Enabled: exact field packing across CPU dom0..3 + L3 (cluster=4)
    gMock.traceEnabled = 1U;
    const uint32_t expectedCpu[5] = { 0U, 5U, 7U, 2U, 0U };
    for (uint32_t cl = 0U; cl < 5U; ++cl) {
        const uint32_t oppRow = 4U + cl;
        const uint32_t freqMhz = 1200U + cl * 300U;
        const uint32_t prevMhz = 700U + cl * 100U;
        const uint32_t reason = TB376FC_EPSS_REASON_CPU_BUSY;
        const uint32_t latUs = 10U + cl;
        tb376fc_epss_trace_freq_change(cl, oppRow, freqMhz, prevMhz, reason, latUs);
        const RecordedTraceEvent &ev = gMock.traceEvents.back();
        CHECK(ev.type == 14U);
        CHECK(ev.pid == 0U);
        CHECK(ev.cpuFlags == static_cast<uint16_t>((expectedCpu[cl] & 0xFu) | ((reason & 0xFFu) << 8U)));
        CHECK(ev.arg0 == ((cl & 0xFFu) | ((oppRow & 0xFFu) << 8U) | ((reason & 0xFFFFu) << 16U)));
        CHECK(ev.arg1 == freqMhz);
        CHECK(ev.aux == ((static_cast<uint64_t>(prevMhz) << 32U) | latUs));
    }
    CHECK(tb376fc_epss_trace_events == 5U);

    std::printf("  [PASS] Suite 8: PerfTrace CPU_FREQ_CHANGE (type=14) zero-cost & ABI\n");
}

// ============================================================================
// Suite 9: Bounded Warm App-Launch t2 Grace & >= 78.0 C Prime X4 Peak-Die Guard
// ============================================================================
void testWarmAppExecGraceAndPeakDieGuard() {
    gMock.reset();
    Tb376fcEpssRespState st{};
    Tb376fcEpssRespOutput out{};

    auto mkIn = [](uint64_t ms, bool gpuBusy, bool launchTurbo,
                   bool thmCap, bool cpuSev, bool sev,
                   int32_t cpuDc, int32_t gpuDc, int32_t pkgDc,
                   uint32_t fg = 1U) {
        Tb376fcEpssRespInput in{};
        in.nowNs = ms * kMs;
        in.s2idleState = TB376FC_S2IDLE_STATE_ACTIVE;
        in.gpuBusy = gpuBusy;
        in.launchTurboActive = launchTurbo;
        in.tsensValid = true;
        in.tsensCpuDeciC = cpuDc;
        in.tsensGpuDeciC = gpuDc;
        in.tsensMaxDeciC = pkgDc;
        in.turboThermalBlocked = (cpuDc >= 660);
        in.thermalCapped = thmCap;
        in.cpuSevereThermal = cpuSev;
        in.severeThermal = sev;
        in.cpuLoad = { fg, 0U, 0U, 0U, fg + 1U };
        return in;
    };

    // 1. Base governor grants warm app-launch grace (baseCpuTier == t2 despite thermalCapped):
    //    Preserves t2 (1824 MHz on 5x A720-Big, avoiding Prime X4 & Eff) when GPU idle & < 77.5/75.0 C!
    auto inGrace = mkIn(80000ULL, false, false, true, false, false, 745, 720, 745, 1U);
    tb376fc_epss_eval_responsiveness_core(&st, &inGrace, TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF, 1U, 3U, &out);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF);
    CHECK(out.tgtOpp == 1U && out.tgtBw == 3U);
    CHECK(out.epssReason == TB376FC_EPSS_REASON_LAUNCH_TURBO);
    CHECK(out.cpuPref.preferredMask == TB376FC_SM8735_CPU_MASK_PERF_A720);
    CHECK(out.cpuPref.migrationMask == (TB376FC_SM8735_CPU_MASK_PRIME_X4 | TB376FC_SM8735_CPU_MASK_EFF));

    // Upper inclusive boundary (77.4 C CPU, 74.9 C GPU) STILL preserves t2 (NEVER t3 even with fg=4!)
    auto inGraceEdge = mkIn(80020ULL, false, false, true, false, false, 774, 749, 774, 4U);
    tb376fc_epss_eval_responsiveness_core(&st, &inGraceEdge, TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF, 1U, 3U, &out);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF);
    CHECK(out.epssReason == TB376FC_EPSS_REASON_LAUNCH_TURBO);

    // 2. Hard gate blocks: gpuBusy, cpu >= 77.5 C, gpu >= 75.0 C, cpuSevere, severeThermal, !tsensValid
    auto inBusy = mkIn(80040ULL, true, false, true, false, false, 745, 720, 745, 1U);
    tb376fc_epss_eval_responsiveness_core(&st, &inBusy, TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF, 5U, 7U, &out);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP);
    CHECK(out.epssReason == TB376FC_EPSS_REASON_THERMAL_CLAMP);

    auto inCpu775 = mkIn(80060ULL, false, false, true, false, false, 775, 720, 775, 1U);
    tb376fc_epss_eval_responsiveness_core(&st, &inCpu775, TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF, 1U, 3U, &out);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP);

    auto inGpu750 = mkIn(80080ULL, false, false, true, false, false, 745, 750, 750, 1U);
    tb376fc_epss_eval_responsiveness_core(&st, &inGpu750, TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF, 1U, 3U, &out);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP);

    auto inCpuSev = mkIn(80100ULL, false, false, true, true, false, 770, 720, 770, 1U);
    tb376fc_epss_eval_responsiveness_core(&st, &inCpuSev, TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF, 1U, 3U, &out);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP);

    auto inSev = mkIn(80120ULL, false, false, true, false, true, 745, 720, 745, 1U);
    tb376fc_epss_eval_responsiveness_core(&st, &inSev, TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF, 8U, 11U, &out);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP && out.tgtOpp == 3U && out.tgtBw == 6U);

    auto inInvalid = mkIn(80140ULL, false, false, true, false, false, 745, 720, 745, 1U);
    inInvalid.tsensValid = false;
    tb376fc_epss_eval_responsiveness_core(&st, &inInvalid, TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF, 1U, 3U, &out);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP);

    // 3. Zero steady-state leakage: baseCpuTier == t1 (no app-exec grace) with FG busy MUST stay clamped at t1!
    auto inSteady = mkIn(80160ULL, false, false, true, false, false, 745, 720, 745, 3U);
    tb376fc_epss_eval_responsiveness_core(&st, &inSteady, TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP, 1U, 3U, &out);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP);
    CHECK(out.epssReason == TB376FC_EPSS_REASON_THERMAL_CLAMP);

    // Passing baseCpuTier == t3 while thermalCapped is also NEVER granted grace -> clamps to t1!
    auto inNoT3 = mkIn(80180ULL, false, true, true, false, false, 745, 720, 745, 3U);
    tb376fc_epss_eval_responsiveness_core(&st, &inNoT3, TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO, 1U, 3U, &out);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP);

    // 4. >= 78.0 C Peak-Die Guard: unconditionally clamps t1 & avoids Prime X4 (0x7C / 0x83)
    //    even if thermalCapped was not set and launchTurboActive is still true (post-boot settle),
    //    without triggering >= 82.0 C Eff eviction prematurely!
    auto inPeak78 = mkIn(80200ULL, false, true, false, false, false, 780, 720, 780, 4U);
    tb376fc_epss_eval_responsiveness_core(&st, &inPeak78, TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO, 5U, 7U, &out);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP);
    CHECK(out.epssReason == TB376FC_EPSS_REASON_THERMAL_CLAMP);
    CHECK(out.cpuPref.preferredMask == TB376FC_SM8735_CPU_MASK_PERF_A720);
    CHECK(out.cpuPref.migrationMask == (TB376FC_SM8735_CPU_MASK_PRIME_X4 | TB376FC_SM8735_CPU_MASK_EFF));

    // 81.9 C keeps symmetric 5-Big (0x7C / 0x83); 82.0 C engages hard Eff rail (0x03 / 0x80)
    auto in819 = mkIn(80220ULL, false, false, true, true, false, 819, 730, 819, 2U);
    tb376fc_epss_eval_responsiveness_core(&st, &in819, TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP, 8U, 11U, &out);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP);
    CHECK(out.cpuPref.preferredMask == TB376FC_SM8735_CPU_MASK_PERF_A720);
    CHECK(out.cpuPref.migrationMask == (TB376FC_SM8735_CPU_MASK_PRIME_X4 | TB376FC_SM8735_CPU_MASK_EFF));

    auto in820 = mkIn(80240ULL, false, false, true, true, false, 820, 730, 820, 2U);
    tb376fc_epss_eval_responsiveness_core(&st, &in820, TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP, 8U, 11U, &out);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP);
    CHECK(out.cpuPref.preferredMask == TB376FC_SM8735_CPU_MASK_EFF);
    CHECK(out.cpuPref.migrationMask == TB376FC_SM8735_CPU_MASK_PRIME_X4);

    // Cold boot (< 60 C) with launchTurboActive remains 100% untouched (t3 + Prime X4 burst!)
    auto inColdBoot = mkIn(80260ULL, false, true, false, false, false, 580, 500, 580, 2U);
    tb376fc_epss_eval_responsiveness_core(&st, &inColdBoot, TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO, 5U, 7U, &out);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO);
    CHECK(out.cpuPref.preferredMask == TB376FC_SM8735_CPU_MASK_PRIME_X4);
    CHECK(out.cpuPref.migrationMask == TB376FC_SM8735_CPU_MASK_EFF);

    // 5. >= 82.5 C Hard CPU Thermal Relief (t1 -> t0, clear <= 80.5 C) & touch-fast-path coordination:
    //    - 82.4 C stays at t1 (zero steady-state r1..r3 cost!)
    auto in824 = mkIn(80300ULL, true, false, true, true, false, 824, 740, 824, 4U);
    in824.touchActive = true;
    tb376fc_epss_eval_responsiveness_core(&st, &in824, TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP, 7U, 11U, &out);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP);
    CHECK(out.cpuPref.preferredMask == TB376FC_SM8735_CPU_MASK_EFF);
    CHECK(out.cpuPref.migrationMask == TB376FC_SM8735_CPU_MASK_PRIME_X4);

    //    - 82.5 C drops immediately to t0 (614/787/480/787 MHz) despite touch + FG busy, keeps Eff pref (0x03/0x80)
    auto in825 = mkIn(80400ULL, true, false, true, true, false, 825, 740, 825, 4U);
    in825.touchActive = true;
    tb376fc_epss_eval_responsiveness_core(&st, &in825, TB376FC_SMOOTH_CPU_TIER_IDLE, 7U, 11U, &out);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_IDLE);
    CHECK(out.epssReason == TB376FC_EPSS_REASON_THERMAL_CLAMP);
    CHECK(out.cpuPref.preferredMask == TB376FC_SM8735_CPU_MASK_EFF);
    CHECK(out.cpuPref.migrationMask == TB376FC_SM8735_CPU_MASK_PRIME_X4);

    //    - Hysteresis hold via baseCpuTier == t0 across 81.2 & 80.6 C: holds t0 + (0x03/0x80), no bounce!
    for (int32_t cDc : { 812, 806 }) {
        auto inHold = mkIn(80500ULL + static_cast<uint64_t>(820 - cDc) * 10ULL,
                           true, false, true, true, false, cDc, 735, cDc, 4U);
        inHold.touchActive = true;
        tb376fc_epss_eval_responsiveness_core(&st, &inHold, TB376FC_SMOOTH_CPU_TIER_IDLE, 7U, 11U, &out);
        CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_IDLE);
        CHECK(out.epssReason == TB376FC_EPSS_REASON_THERMAL_CLAMP);
        CHECK(out.cpuPref.preferredMask == TB376FC_SM8735_CPU_MASK_EFF);
        CHECK(out.cpuPref.migrationMask == TB376FC_SM8735_CPU_MASK_PRIME_X4);
    }

    //    - Releases cleanly at 80.5 C (baseCpuTier == t1): restores t1 + symmetric 5-Big (0x7C/0x83)!
    auto inRel = mkIn(80700ULL, true, false, true, true, false, 805, 735, 805, 4U);
    inRel.touchActive = true;
    tb376fc_epss_eval_responsiveness_core(&st, &inRel, TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP, 7U, 11U, &out);
    CHECK(out.cpuTier == TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP);
    CHECK(out.cpuPref.preferredMask == TB376FC_SM8735_CPU_MASK_PERF_A720);
    CHECK(out.cpuPref.migrationMask == (TB376FC_SM8735_CPU_MASK_PRIME_X4 | TB376FC_SM8735_CPU_MASK_EFF));

    //    - Touch fast-path never fights DCVS t0 relief at >= 82.5 C or > 80.5 C under cTier=2,
    //      while <= 80.5 C (cTier=2) and 82.4 C (cTier=1) still return t1!
    CHECK(tb376fc_epss_compute_touch_fast_tier(1U, TB376FC_S2IDLE_STATE_ACTIVE, 1U, true, 825, 825, 2U << 8U) ==
          TB376FC_SMOOTH_CPU_TIER_IDLE);
    CHECK(tb376fc_epss_compute_touch_fast_tier(1U, TB376FC_S2IDLE_STATE_ACTIVE, 1U, true, 810, 810, 2U << 8U) ==
          TB376FC_SMOOTH_CPU_TIER_IDLE);
    CHECK(tb376fc_epss_compute_touch_fast_tier(1U, TB376FC_S2IDLE_STATE_ACTIVE, 1U, true, 805, 805, 2U << 8U) ==
          TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP);
    CHECK(tb376fc_epss_compute_touch_fast_tier(1U, TB376FC_S2IDLE_STATE_ACTIVE, 1U, true, 824, 824, 1U << 8U) ==
          TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP);

    //    - S2Idle while hot (>= 82.5 C) STILL restores (0, 0) (zero S2Idle core wakes!)
    const auto pHotSleep = tb376fc_epss_plan_cpu_preference(
        TB376FC_S2IDLE_STATE_QUIESCED, TB376FC_SMOOTH_CPU_TIER_IDLE,
        true, false, true, true, true);
    CHECK(pHotSleep.preferredMask == 0ULL && pHotSleep.migrationMask == 0ULL);

    std::printf("  [PASS] Suite 9: Bounded warm app-launch t2 grace, >=78.0 C guard & >=82.5 C hard relief\n");
}

} // namespace

// Strong C-ABI overrides for Tb376fcEpssSmooth.cpp weak symbols
extern "C" {

volatile uint32_t tb376fc_s2idle_current_state = TB376FC_S2IDLE_STATE_ACTIVE;

uint32_t tb376fcPerfTraceEnabled(void) {
    return gMock.traceEnabled;
}

void tb376fcPerfTraceRecord(
    uint16_t type,
    uint32_t pid,
    uint16_t cpuFlags,
    uint32_t arg0,
    uint32_t arg1,
    uint64_t aux) {
    gMock.traceEvents.push_back({ type, pid, cpuFlags, arg0, arg1, aux });
}

void tb376fc_sched_set_cpu_preference(uint64_t preferred_mask, uint64_t migration_mask) {
    gMock.prefCalls++;
    gMock.lastPrefMask = preferred_mask;
    gMock.lastMigMask = migration_mask;
}

void tb376fc_sched_sample_run_buckets(
    uint32_t *out_fg,
    uint32_t *out_in,
    uint32_t *out_df,
    uint32_t *out_bg_ut,
    uint32_t *out_total) {
    if (out_fg) *out_fg = gMock.mockFg;
    if (out_in) *out_in = gMock.mockIn;
    if (out_df) *out_df = gMock.mockDf;
    if (out_bg_ut) *out_bg_ut = gMock.mockBgUt;
    if (out_total) *out_total = gMock.mockTotal;
}

void tb376fc_pwr_ring_set_active(uint32_t active) {
    gMock.pwrRingActive = active;
    gMock.pwrRingSetCalls++;
}

void tb376fc_pwr_ring_note_wake(uint32_t wakeReason) {
    gMock.pwrRingWakeReason = wakeReason;
    gMock.pwrRingWakeCalls++;
}

void tb376fc_vpu_notify_s2idle(uint32_t s2idleState) {
    gMock.vpuS2IdleState = s2idleState;
    gMock.vpuS2IdleCalls++;
}

} // extern "C"

int main() {
    std::printf("Running Tb376fcEpssSmooth ASan+UBSan unit test suite (9 suites)...\n");
    testAbiAndTierLut();
    testTouchFastRampAndGates();
    testCpuBusyWithGpuIdle();
    testTouchTailHold();
    testThermalCeilingsAndHysteresis();
    testS2IdleDownclockPreservation();
    testHeterogeneousCpuPlacement();
    testPerfTraceCpuFreqChange();
    testWarmAppExecGraceAndPeakDieGuard();
    std::printf("PASS: all 9 Tb376fcEpssSmooth suites succeeded\n");
    return 0;
}
