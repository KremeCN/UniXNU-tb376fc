// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan unit test suite for Tb376fcDispPacing.h:
//   1. Wrap-safe 32-bit fence arithmetic
//   2. Per-surface write-fence selection (zero overshoot to frame N+1 + 120 Hz sim)
//   3. Multi-pass blur late-write protection (initial late pass, mid-wait promotion,
//      unsubmitted-CB fail-closed guard, FALLBACK_GLOBAL, recovery_epoch, 2-ring, wrap)
//   4. Hardware-anchored VBlank phase alignment, initial deadline snap, period EMA,
//      and coarse-overshoot latch calibration rejection
//   5. VBlank-deadline-aware fence backup poll scheduling
//   6. Early-retire invariants across Modes 0, 1, 2, 3
//   7. PerfTrace DPU event 11/12/13 bit-packing & ABI layout verification
//   8. DPU LLCC scanout KMD notification policy & first-map-only lifecycle
//   9. XNU timer-slop-compensated coarse latch scheduling (120/60/30 Hz sweep)

#include <cstdint>
#include <cstdio>
#include <cstdlib>

#include "Tb376fcDispPacing.h"
#include "Tb376fcDpuLlcc.h"

namespace {

static int gFailures = 0;
static uint64_t gChecks = 0;

#define CHECK(cond)                                                                      \
    do {                                                                                 \
        ++gChecks;                                                                       \
        if (!(cond)) {                                                                   \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);         \
            ++gFailures;                                                                 \
        }                                                                                \
    } while (0)

static void test_wrap_safe_fence_math() {
    CHECK(tb376fcDispFenceReached(100U, 100U));
    CHECK(tb376fcDispFenceReached(101U, 100U));
    CHECK(!tb376fcDispFenceReached(99U, 100U));
    CHECK(tb376fcDispFenceIsNewer(101U, 100U));
    CHECK(!tb376fcDispFenceIsNewer(100U, 100U));
    CHECK(!tb376fcDispFenceIsNewer(99U, 100U));

    // 32-bit wraparound across 0xFFFFFFFF -> 0x00000001
    CHECK(tb376fcDispFenceReached(1U, 0xFFFFFFFFU));
    CHECK(!tb376fcDispFenceReached(0xFFFFFFFFU, 1U));
    CHECK(tb376fcDispFenceIsNewer(2U, 0xFFFFFFFEU));
    CHECK(!tb376fcDispFenceIsNewer(0xFFFFFFFEU, 2U));

    // Half-space boundary 0x7FFFFFFF -> 0x80000000
    CHECK(tb376fcDispFenceIsNewer(0x80000000U, 0x7FFFFFFFU));
    CHECK(tb376fcDispFenceReached(0x80000000U, 0x7FFFFFFFU));

    // Max non-zero helper
    CHECK(tb376fcDispFenceMaxNonZero(0U, 50U) == 50U);
    CHECK(tb376fcDispFenceMaxNonZero(50U, 0U) == 50U);
    CHECK(tb376fcDispFenceMaxNonZero(0U, 0U) == 0U);
    CHECK(tb376fcDispFenceMaxNonZero(0xFFFFFFFEU, 3U) == 3U);
    CHECK(tb376fcDispFenceMaxNonZero(3U, 0xFFFFFFFEU) == 3U);
}

static void test_per_surface_no_overshoot_to_next_frame() {
    // Case A: Frame N wrote S0 at fence=100 (already retired), while Frame N+1
    // already submitted fences 101 and 102 targeting S1 (still in flight).
    Tb376fcDispSwapFenceState st{};
    tb376fcDispSwapFenceReset(&st);
    NativeAdrenoSurfaceFenceInfo sfi{};
    sfi.global_submitted = 102U;
    sfi.global_retired   = 100U;
    sfi.ring_done[0]     = 100U;
    sfi.ring_done[1]     = 100U;
    sfi.surf_target[0]   = 100U;
    sfi.surf_target[1]   = 0U;
    sfi.recovery_epoch   = 1U;
    sfi.detail_state     = 2U;
    sfi.flags            = TB376FC_DISP_SFI_FLAG_MATCHED_R0;

    bool ready = false;
    uint32_t watch = 0U;
    tb376fcDispSwapFenceEvaluate(
        &st, true, &sfi,
        /*hasPrevSlotFence=*/true, /*prevSlotFence=*/95U,
        /*hasValFloor=*/true, /*valFloor=*/100U,
        sfi.global_submitted, sfi.global_retired,
        &ready, &watch);
    CHECK(ready);
    CHECK(watch == 100U);
    CHECK(st.captured == 1U);
    CHECK(st.usingSurface == 1U);
    CHECK(st.fallbackGlobal == 0U);
    CHECK(st.savedOvershoot == 1U);
    CHECK(st.caughtLatePass == 0U);

    // Case B: Frame N on S0 (fence=100) still in flight (retired=99), Frame N+1
    // on S1 (fence=101, 102) also in flight. Must wait ONLY for 100, NOT 102!
    tb376fcDispSwapFenceReset(&st);
    sfi.global_submitted = 102U;
    sfi.global_retired   = 99U;
    sfi.ring_done[0]     = 99U;
    sfi.ring_done[1]     = 99U;
    sfi.surf_target[0]   = 100U;

    tb376fcDispSwapFenceEvaluate(
        &st, true, &sfi, true, 95U, true, 100U,
        sfi.global_submitted, sfi.global_retired, &ready, &watch);
    CHECK(!ready);
    CHECK(watch == 100U);
    CHECK(st.usingSurface == 1U);
    CHECK(st.savedOvershoot == 1U);

    // Frame N+2 writes S2 at fence=103 while S0 retires at 100 -> S0 flips immediately!
    sfi.global_submitted = 103U;
    sfi.global_retired   = 100U;
    sfi.ring_done[0]     = 100U;
    sfi.ring_done[1]     = 100U;
    sfi.surf_target[0]   = 100U;
    tb376fcDispSwapFenceEvaluate(
        &st, true, &sfi, true, 95U, false, 0U,
        sfi.global_submitted, sfi.global_retired, &ready, &watch);
    CHECK(ready);
    CHECK(watch == 100U);
    CHECK(st.promotedLateSurfaceWrite == 0U);

    // Case C: Multi-frame 3-surface pipelined 120 Hz simulation comparing global vs per-surface.
    // Every frame takes 5 ms on GPU (period = 8.33 ms), and RenderServer submits frame N+1
    // 2 ms after frame N while frame N waits behind frame N-1's latch.
    uint32_t prevSlotFence[3] = { 0U, 0U, 0U };
    bool hasPrevSlot[3]       = { false, false, false };
    uint32_t globalOvershoots = 0U;
    uint32_t surfOvershoots   = 0U;
    for (uint32_t frame = 1U; frame <= 30U; ++frame) {
        const uint32_t slot = frame % 3U;
        const uint32_t fN   = frame * 2U;       // Frame N final write to slot
        const uint32_t fN1  = (frame + 1U) * 2U; // Frame N+1 already submitted to (slot+1)%3
        const uint32_t ret  = fN;                // Frame N is DONE; Frame N+1 still running

        // Global selector overshoots to fN1 every single frame!
        bool dummyLate = false;
        const uint32_t globTgt = tb376fcDispSelectSwapFenceTarget(fN1, true, fN, &dummyLate);
        if (!tb376fcDispFenceReached(ret, globTgt)) {
            ++globalOvershoots;
        }

        // Per-surface selector picks exact fN and flips immediately on every frame!
        Tb376fcDispSwapFenceState sfSt{};
        tb376fcDispSwapFenceReset(&sfSt);
        NativeAdrenoSurfaceFenceInfo sfInfo{};
        sfInfo.global_submitted = fN1;
        sfInfo.global_retired   = ret;
        sfInfo.ring_done[0]     = ret;
        sfInfo.ring_done[1]     = ret;
        sfInfo.surf_target[0]   = fN;
        sfInfo.recovery_epoch   = 1U;
        sfInfo.flags            = TB376FC_DISP_SFI_FLAG_MATCHED_R0;
        bool sfReady = false;
        uint32_t sfWatch = 0U;
        tb376fcDispSwapFenceEvaluate(
            &sfSt, true, &sfInfo, hasPrevSlot[slot], prevSlotFence[slot],
            true, fN, fN1, ret, &sfReady, &sfWatch);
        CHECK(sfReady);
        CHECK(sfWatch == fN);
        CHECK(sfSt.usingSurface == 1U);
        CHECK(sfSt.savedOvershoot == 1U);
        if (!sfReady) ++surfOvershoots;
        prevSlotFence[slot] = sfWatch;
        hasPrevSlot[slot]   = true;
    }
    CHECK(globalOvershoots == 30U);
    CHECK(surfOvershoots == 0U);
}

static void test_multipass_blur_and_fail_closed_guards() {
    // 3a. Multi-pass blur: Pass 1 (valFloor=100) wrote blur intermediate, Pass 2 (fence=101)
    //     wrote S0 AFTER validateSwap and BEFORE kickOnce, while Frame N+1 wrote S1 at 102.
    Tb376fcDispSwapFenceState st{};
    tb376fcDispSwapFenceReset(&st);
    NativeAdrenoSurfaceFenceInfo sfi{};
    sfi.global_submitted = 102U;
    sfi.global_retired   = 100U;
    sfi.ring_done[0]     = 100U;
    sfi.ring_done[1]     = 100U;
    sfi.surf_target[0]   = 101U;
    sfi.recovery_epoch   = 1U;
    sfi.flags            = TB376FC_DISP_SFI_FLAG_MATCHED_R0;

    bool ready = false;
    uint32_t watch = 0U;
    tb376fcDispSwapFenceEvaluate(
        &st, true, &sfi, true, 95U, true, 100U,
        sfi.global_submitted, sfi.global_retired, &ready, &watch);
    CHECK(!ready); // MUST wait for late blur pass 101!
    CHECK(watch == 101U);
    CHECK(st.usingSurface == 1U);
    CHECK(st.caughtLatePass == 1U);
    CHECK(st.savedOvershoot == 1U); // Did NOT overshoot to 102!

    // 3b. Dynamic mid-wait late blur promotion:
    //     S0 initial write at 100 (in flight, retired=99). While waiting, Pass 2 writing S0
    //     arrives at 101 AND Frame N+1 writing S1 arrives at 102!
    tb376fcDispSwapFenceReset(&st);
    sfi.global_submitted = 100U;
    sfi.global_retired   = 99U;
    sfi.ring_done[0]     = 99U;
    sfi.surf_target[0]   = 100U;
    tb376fcDispSwapFenceEvaluate(
        &st, true, &sfi, true, 95U, true, 100U,
        sfi.global_submitted, sfi.global_retired, &ready, &watch);
    CHECK(!ready);
    CHECK(watch == 100U);

    // Poll 2: 100 retired, BUT late blur pass 101 writing S0 arrived (+ N+1 on S1 at 102)!
    sfi.global_submitted = 102U;
    sfi.global_retired   = 100U;
    sfi.ring_done[0]     = 100U;
    sfi.surf_target[0]   = 101U;
    tb376fcDispSwapFenceEvaluate(
        &st, true, &sfi, true, 95U, false, 0U,
        sfi.global_submitted, sfi.global_retired, &ready, &watch);
    CHECK(!ready); // MUST NOT flip early — promoted to 101!
    CHECK(watch == 101U);
    CHECK(st.promotedLateSurfaceWrite == 1U);
    CHECK(st.usingSurface == 1U);

    // Poll 3: 101 retires while 102 (N+1) still in flight -> flips cleanly!
    sfi.global_retired = 101U;
    sfi.ring_done[0]   = 101U;
    tb376fcDispSwapFenceEvaluate(
        &st, true, &sfi, true, 95U, false, 0U,
        sfi.global_submitted, sfi.global_retired, &ready, &watch);
    CHECK(ready);
    CHECK(watch == 101U);

    // 3c. Unsubmitted final CB guard (surf_target still at prevSlotFence=95, or 0):
    //     MUST fail closed to global compositor fence (100)!
    tb376fcDispSwapFenceReset(&st);
    sfi.global_submitted = 100U;
    sfi.global_retired   = 99U;
    sfi.ring_done[0]     = 99U;
    sfi.surf_target[0]   = 95U; // stale write from 3 frames ago!
    tb376fcDispSwapFenceEvaluate(
        &st, true, &sfi, true, 95U, true, 98U,
        sfi.global_submitted, sfi.global_retired, &ready, &watch);
    CHECK(!ready);
    CHECK(st.usingSurface == 0U);
    CHECK(st.fallbackGlobal == 1U);
    CHECK(watch == 100U);
    CHECK(st.caughtLatePass == 1U);

    // Same when surf_target == 0 (never tracked / unsubmitted):
    tb376fcDispSwapFenceReset(&st);
    sfi.surf_target[0] = 0U;
    tb376fcDispSwapFenceEvaluate(
        &st, true, &sfi, false, 0U, true, 100U,
        sfi.global_submitted, sfi.global_retired, &ready, &watch);
    CHECK(!ready);
    CHECK(st.usingSurface == 0U);
    CHECK(st.fallbackGlobal == 1U);
    CHECK(watch == 100U);

    // 3d. KMD sets FALLBACK_GLOBAL (untracked/incomplete write manifest) -> fail closed!
    tb376fcDispSwapFenceReset(&st);
    sfi.global_submitted = 105U;
    sfi.global_retired   = 101U;
    sfi.ring_done[0]     = 101U;
    sfi.surf_target[0]   = 101U;
    sfi.flags            = TB376FC_DISP_SFI_FLAG_FALLBACK_GLOBAL | TB376FC_DISP_SFI_FLAG_MATCHED_R0;
    tb376fcDispSwapFenceEvaluate(
        &st, true, &sfi, true, 95U, true, 100U,
        sfi.global_submitted, sfi.global_retired, &ready, &watch);
    CHECK(!ready);
    CHECK(st.usingSurface == 0U);
    CHECK(st.fallbackGlobal == 1U);
    CHECK(watch == 105U);

    // 3e. GPU hang recovery mid-wait (recovery_epoch changes 1 -> 2) -> fail closed to global!
    tb376fcDispSwapFenceReset(&st);
    sfi.global_submitted = 205U;
    sfi.global_retired   = 200U;
    sfi.ring_done[0]     = 200U;
    sfi.surf_target[0]   = 201U;
    sfi.recovery_epoch   = 1U;
    sfi.flags            = TB376FC_DISP_SFI_FLAG_MATCHED_R0;
    tb376fcDispSwapFenceEvaluate(
        &st, true, &sfi, true, 195U, true, 200U,
        sfi.global_submitted, sfi.global_retired, &ready, &watch);
    CHECK(!ready && st.usingSurface == 1U && watch == 201U);

    sfi.recovery_epoch   = 2U; // recovery happened!
    sfi.global_submitted = 210U;
    sfi.global_retired   = 201U;
    sfi.ring_done[0]     = 201U;
    tb376fcDispSwapFenceEvaluate(
        &st, true, &sfi, true, 195U, false, 0U,
        sfi.global_submitted, sfi.global_retired, &ready, &watch);
    CHECK(!ready);
    CHECK(st.usingSurface == 0U);
    CHECK(st.fallbackGlobal == 1U);
    CHECK(watch == 210U);

    // 3f. Dual-ring (R0 + R1) surface writes + 32-bit wraparound across 0xFFFFFFFF -> 0x00000002
    tb376fcDispSwapFenceReset(&st);
    sfi.global_submitted = 4U;
    sfi.global_retired   = 0xFFFFFFFEU;
    sfi.ring_done[0]     = 1U;
    sfi.ring_done[1]     = 0xFFFFFFFFU;
    sfi.surf_target[0]   = 1U;
    sfi.surf_target[1]   = 2U;
    sfi.recovery_epoch   = 3U;
    sfi.flags            = TB376FC_DISP_SFI_FLAG_MATCHED_R0 | TB376FC_DISP_SFI_FLAG_MATCHED_R1;
    tb376fcDispSwapFenceEvaluate(
        &st, true, &sfi, true, 0xFFFFFFFAU, true, 0xFFFFFFFEU,
        sfi.global_submitted, sfi.global_retired, &ready, &watch);
    CHECK(!ready); // R0 done (1>=1), R1 pending (0xFFFFFFFF < 2)
    CHECK(watch == 2U);
    CHECK(st.usingSurface == 1U);
    CHECK(st.savedOvershoot == 1U);

    sfi.ring_done[1] = 2U;
    tb376fcDispSwapFenceEvaluate(
        &st, true, &sfi, true, 0xFFFFFFFAU, false, 0U,
        sfi.global_submitted, sfi.global_retired, &ready, &watch);
    CHECK(ready);
    CHECK(watch == 2U);
}

static void test_vblank_phase_alignment_and_period_ema() {
    const uint32_t vtotal   = 2440U;
    const uint32_t periodUs = 8333U;
    const uint64_t tps      = 19200000ULL;
    const uint64_t nomPer   = tps / 120ULL; // 160000 ticks

    // 4a. Signed circular delta & target line with +/- phase offset
    CHECK(tb376fcDispSignedCircularDelta(10U, 2430U, vtotal) == 20);
    CHECK(tb376fcDispSignedCircularDelta(2430U, 10U, vtotal) == -20);
    CHECK(tb376fcDispComputeTargetVsyncLine(2400U, 0, vtotal, periodUs) == 2400U);
    // -1000 us lead @ 8333 us / 2440 lines => -292 lines => 2108
    const uint32_t leadLine = tb376fcDispComputeTargetVsyncLine(2400U, -1000, vtotal, periodUs);
    CHECK(leadLine == 2108U);
    // +500 us phase across wraparound (2400 + 146 = 2546 -> 106)
    const uint32_t lagLine = tb376fcDispComputeTargetVsyncLine(2400U, 500, vtotal, periodUs);
    CHECK(lagLine == 106U);

    // 4b. Hardware-anchored VBlank timestamps eliminate workloop dispatch jitter
    uint64_t mono = 0ULL, cont = 0ULL;
    int32_t lineErr = 0;
    const uint64_t now0  = 100000000ULL;
    const uint64_t cont0 = 200000000ULL;

    // Exact hardware edge: 0 shift
    tb376fcDispComputeAnchoredVblankTimestamps(
        now0, cont0, 2400U, 2400U, vtotal, nomPer, true, 0ULL, &mono, &cont, &lineErr);
    CHECK(mono == now0 && cont == cont0 && lineErr == 0);

    // Software timer woke 122 lines (~416.7 us = 8000 ticks) LATE past line 2400 (wrapped to line 82)
    tb376fcDispComputeAnchoredVblankTimestamps(
        now0, cont0, 82U, 2400U, vtotal, nomPer, true, 0ULL, &mono, &cont, &lineErr);
    CHECK(lineErr == 122);
    CHECK(mono == now0 - 8000ULL);
    CHECK(cont == cont0 - 8000ULL);

    // Extreme scheduling stall (+1000 lines): shift clamped to period / 4 (40000 ticks)
    tb376fcDispComputeAnchoredVblankTimestamps(
        now0, cont0, 960U, 2400U, vtotal, nomPer, true, 0ULL, &mono, &cont, &lineErr);
    CHECK(lineErr == 1000);
    CHECK(mono == now0 - (nomPer / 4ULL));
    CHECK(cont == cont0 - (nomPer / 4ULL));

    // Early timer wakeup (-50 lines before target): NEVER shifts into the future!
    tb376fcDispComputeAnchoredVblankTimestamps(
        now0, cont0, 2350U, 2400U, vtotal, nomPer, true, 0ULL, &mono, &cont, &lineErr);
    CHECK(lineErr == -50);
    CHECK(mono == now0 && cont == cont0);

    // Strict monotonicity: anchored timestamp must never regress <= lastReportedTicks
    const uint64_t prevRep = now0 - 1000ULL;
    tb376fcDispComputeAnchoredVblankTimestamps(
        now0, cont0, 82U, 2400U, vtotal, nomPer, true, prevRep, &mono, &cont, &lineErr);
    CHECK(mono == prevRep + 1ULL);
    CHECK((now0 - mono) == (cont0 - cont));

    // 4c. Initial VSync deadline snaps immediately to hardware VBlank phase
    const uint64_t dlMid = tb376fcDispComputeInitialVsyncDeadline(
        now0, 1200U, 2400U, vtotal, nomPer, true);
    const uint64_t expMid = now0 + ((1200ULL * nomPer) / vtotal);
    CHECK(dlMid == expMid);

    // Too close (< period/4 = 610 lines): skips to next frame (remTicks + nomPer)
    const uint64_t dlClose = tb376fcDispComputeInitialVsyncDeadline(
        now0, 2300U, 2400U, vtotal, nomPer, true);
    const uint64_t expClose = now0 + ((100ULL * nomPer) / vtotal) + nomPer;
    CHECK(dlClose == expClose);

    // Fallback without hardware counters: now + nomPer
    CHECK(tb376fcDispComputeInitialVsyncDeadline(now0, 500U, 2400U, vtotal, nomPer, false) == now0 + nomPer);

    // 4d. Shared +/-5% 7/8 EMA period estimator (works from both vsyncTick and calibrateHwLatch!)
    // Simulate +0.18% panel crystal (true period = 159712 ticks instead of 160000) across 32-bit wrap
    uint64_t est = 0ULL;
    uint32_t fPrev = 0xFFFFFFFCU;
    uint32_t lPrev = 10U;
    uint64_t tPrev = 1000000ULL;
    for (uint32_t step = 0U; step < 16U; ++step) {
        const uint32_t fCur = fPrev + 1U;
        const uint32_t lCur = 10U;
        const uint64_t tCur = tPrev + 159712ULL;
        est = tb376fcDispEstimatePeriodTicks(fPrev, lPrev, tPrev, fCur, lCur, tCur, vtotal, nomPer, est);
        fPrev = fCur; lPrev = lCur; tPrev = tCur;
    }
    CHECK(est == 159712ULL);

    // Reject >5% outlier (e.g. sleep/wake pause or Hz switch before reanchor)
    const uint64_t estAfterOutlier = tb376fcDispEstimatePeriodTicks(
        fPrev, 10U, tPrev, fPrev + 1U, 10U, tPrev + 320000ULL, vtotal, nomPer, est);
    CHECK(estAfterOutlier == est);

    // 4e. Latch calibration guard: accept initial uncalibrated, reject coarse overshoot once calibrated
    CHECK(tb376fcDispShouldAcceptLatchCalibration(false, 5000U, 100U));
    CHECK(tb376fcDispShouldAcceptLatchCalibration(true, 100U, 100U));
    CHECK(tb376fcDispShouldAcceptLatchCalibration(true, 50U, 100U));
    CHECK(!tb376fcDispShouldAcceptLatchCalibration(true, 5888U, 100U));
}

static void test_vblank_deadline_fence_backup_poll() {
    const uint32_t vtotal   = 2440U;
    const uint32_t periodUs = 8333U;
    const uint32_t latchLn  = 2400U;
    const uint32_t guard    = 24U; // commitLine = 2376

    // Without IRQ wake: always 100 us fine poll
    CHECK(tb376fcDispComputeFenceBackupPollUs(false, 500U, latchLn, vtotal, periodUs, true, guard) == 100U);

    // Uncalibrated with IRQ wake: safe 1500 us backup
    CHECK(tb376fcDispComputeFenceBackupPollUs(true, 500U, latchLn, vtotal, periodUs, false, guard) == 1500U);

    // Far from commit deadline (curLine=500 -> rem=1876 lines = 6406 us): 1500 us
    CHECK(tb376fcDispComputeFenceBackupPollUs(true, 500U, latchLn, vtotal, periodUs, true, guard) == 1500U);

    // Approaching deadline window (curLine=1790 -> rem=586 lines = 2001 us): wakes smoothly at window start (~751 us)
    const uint32_t approach = tb376fcDispComputeFenceBackupPollUs(true, 1790U, latchLn, vtotal, periodUs, true, guard);
    CHECK(approach >= 250U && approach <= 1500U && approach < 1000U);

    // Inside final 1500 us deadline window: tightens to <= 250 us so coalesced IRQ never oversleeps past VBlank!
    const uint32_t near600 = tb376fcDispComputeFenceBackupPollUs(true, 2200U, latchLn, vtotal, periodUs, true, guard);
    CHECK(near600 == 250U);
    const uint32_t near300 = tb376fcDispComputeFenceBackupPollUs(true, 2288U, latchLn, vtotal, periodUs, true, guard);
    CHECK(near300 >= 100U && near300 <= 200U);
    const uint32_t near50  = tb376fcDispComputeFenceBackupPollUs(true, 2362U, latchLn, vtotal, periodUs, true, guard);
    CHECK(near50 == 100U);

    // Wraparound commitLine (hwLatchLine=10, guard=24 -> commitLine=2426, curLine=2410 -> rem=16 lines = 54 us)
    CHECK(tb376fcDispComputeFenceBackupPollUs(true, 2410U, 10U, vtotal, periodUs, true, guard) == 100U);
}

static void test_early_retire_invariants() {
    // Default early-retire mode must be Mode 1 (paired with KMD VBlank latch guard)
    static_assert(TB376FC_DISP_DEFAULT_EARLY_MODE == 1U,
                  "Default DPU early-retire mode must be 1 (post-GPU, KMD latch-guarded)");
    CHECK(tb376fcDispAllowEarlyMode1Policy(TB376FC_DISP_DEFAULT_EARLY_MODE, true, false, true, 0, 1, true));
    CHECK(!tb376fcDispAllowEarlyMode2Policy(TB376FC_DISP_DEFAULT_EARLY_MODE, true, false, 0, 1, true, 1U, true, 1U, 3000U, 3000U));

    // Mode 0: never early retires
    CHECK(!tb376fcDispAllowEarlyMode1Policy(0U, true, false, true, 0, 1, true));
    CHECK(!tb376fcDispAllowEarlyMode2Policy(0U, true, false, 0, 1, true, 1U, true, 1U, 3000U, 3000U));

    // Mode 1: allows post-GPU pre-latch only when pinned, different slot, useCountOk, !extDp
    CHECK(tb376fcDispAllowEarlyMode1Policy(1U, true, false, true, 0, 1, true));
    CHECK(!tb376fcDispAllowEarlyMode1Policy(1U, false, false, true, 0, 1, true));  // !useCountOk
    CHECK(!tb376fcDispAllowEarlyMode1Policy(1U, true, true, true, 0, 1, true));   // extDpActive
    CHECK(!tb376fcDispAllowEarlyMode1Policy(1U, true, false, false, 0, 1, true)); // !pinned
    CHECK(!tb376fcDispAllowEarlyMode1Policy(1U, true, false, true, 1, 1, true));  // same slot!
    CHECK(!tb376fcDispAllowEarlyMode1Policy(1U, true, false, true, -1, 0, false));// no shown slot
    CHECK(!tb376fcDispAllowEarlyMode2Policy(1U, true, false, 0, 1, true, 1U, true, 1U, 3000U, 3000U));

    // Mode 2: allows pre-GPU retire when safe, blocks on extDp / same slot / !useCountOk
    CHECK(tb376fcDispAllowEarlyMode2Policy(2U, true, false, 0, 1, true, 3U, false, 8U, 15000U, 15000U));
    CHECK(!tb376fcDispAllowEarlyMode2Policy(2U, true, true, 0, 1, true, 1U, true, 1U, 3000U, 3000U));
    CHECK(!tb376fcDispAllowEarlyMode2Policy(2U, true, false, 2, 2, true, 1U, true, 1U, 3000U, 3000U));
    CHECK(!tb376fcDispAllowEarlyMode2Policy(2U, false, false, 0, 1, true, 1U, true, 1U, 3000U, 3000U));

    // Mode 3: adaptive admission requires ALL 5 backpressure guards
    CHECK(tb376fcDispAllowEarlyMode2Policy(3U, true, false, 0, 1, true, 1U, true, 2U, 9500U, 8500U));
    CHECK(!tb376fcDispAllowEarlyMode2Policy(3U, true, false, 0, 1, true, 2U, true, 2U, 9500U, 8500U));  // depth>1
    CHECK(!tb376fcDispAllowEarlyMode2Policy(3U, true, false, 0, 1, true, 1U, false, 2U, 9500U, 8500U)); // no free slot
    CHECK(!tb376fcDispAllowEarlyMode2Policy(3U, true, false, 0, 1, true, 1U, true, 3U, 9500U, 8500U));  // out>2
    CHECK(!tb376fcDispAllowEarlyMode2Policy(3U, true, false, 0, 1, true, 1U, true, 2U, 9501U, 8500U));  // last>9500
    CHECK(!tb376fcDispAllowEarlyMode2Policy(3U, true, false, 0, 1, true, 1U, true, 2U, 9500U, 8501U));  // ema>8500
}

static void test_perf_trace_event_packing_and_abi() {
    static_assert(sizeof(NativeAdrenoSurfaceFenceInfo) == 36U,
                  "NativeAdrenoSurfaceFenceInfo ABI size must be 36 bytes");
    static_assert(TB376FC_DISP_PERF_EVT_VALIDATE == 11U, "DPU_VALIDATE must be 11");
    static_assert(TB376FC_DISP_PERF_EVT_FLIP_SUBMIT == 12U, "DPU_FLIP_SUBMIT must be 12");
    static_assert(TB376FC_DISP_PERF_EVT_LATCH == 13U, "DPU_LATCH must be 13");

    // Compact surface ID
    CHECK(tb376fcDispCompactSurfaceId(0ULL) == 0U);
    const uint32_t sid1 = tb376fcDispCompactSurfaceId(0xfffffe1234567890ULL);
    const uint32_t sid2 = tb376fcDispCompactSurfaceId(0xfffffe12345678a0ULL);
    CHECK(sid1 != 0U && sid2 != 0U && sid1 != sid2);

    // Event 11: DPU_VALIDATE
    const uint16_t vf = tb376fcDispPackValidateFlags(5U, true, 2U, 0U);
    CHECK((vf & 0x0FU) == 5U);
    CHECK((vf & 0x0100U) != 0U);
    CHECK(((vf >> 9U) & 0x0FU) == 2U);
    CHECK(((vf >> 13U) & 0x07U) == 0U);
    const uint64_t va = tb376fcDispPackValidateAux(sid1, 0x1234U, 1500U);
    CHECK((uint32_t)(va >> 32U) == sid1);
    CHECK((uint32_t)((va >> 16U) & 0xFFFFU) == 0x1234U);
    CHECK((uint32_t)(va & 0xFFFFU) == 1500U);

    // Event 12: DPU_FLIP_SUBMIT
    const uint16_t ff = tb376fcDispPackFlipFlags(3U, 2, 1U, true, true, false);
    CHECK((ff & 0x0FU) == 3U);
    CHECK(((ff >> 8U) & 0x07U) == 2U);
    CHECK(((ff >> 11U) & 0x03U) == 1U);
    CHECK((ff & 0x2000U) != 0U); // usedSurfaceFence
    CHECK((ff & 0x4000U) != 0U); // caughtLate
    CHECK((ff & 0x8000U) == 0U); // vblankSpun
    const uint64_t fa = tb376fcDispPackFlipAux(0x5678U, 2100U, 4760U);
    CHECK((uint32_t)(fa >> 48U) == 0x5678U);
    CHECK((uint32_t)((fa >> 32U) & 0xFFFFU) == 2100U);
    CHECK((uint32_t)(fa & 0xFFFFFFFFULL) == 4760U);

    // Event 13: DPU_LATCH (including negative signed phaseErrLines)
    const uint16_t lf = tb376fcDispPackLatchFlags(7U, 1, true, false, true);
    CHECK((lf & 0x0FU) == 7U);
    CHECK(((lf >> 8U) & 0x07U) == 1U);
    CHECK((lf & 0x0800U) != 0U); // wasEarly
    CHECK((lf & 0x1000U) == 0U); // timedOut
    CHECK((lf & 0x2000U) != 0U); // coarseUsed
    const uint64_t la = tb376fcDispPackLatchAux(2405U, -18, 3250U);
    CHECK((uint32_t)(la >> 48U) == 2405U);
    CHECK((int16_t)((la >> 32U) & 0xFFFFU) == -18);
    CHECK((uint32_t)(la & 0xFFFFFFFFULL) == 3250U);
}

// ============================================================================
// Suite 8: DPU LLCC Scanout KMD Notification Policy & First-Map Lifecycle
// ============================================================================
static void test_llcc_scanout_kmd_notify() {
    // 1. Fail-closed NONE on invalid map/count/pa0 regardless of LLCC state
    CHECK(tb376fcDispSelectScanoutKmdNotifyAction(false, 7500U, 0x8CCA44000ULL, false) ==
          TB376FC_DISP_SCANOUT_NOTIFY_NONE);
    CHECK(tb376fcDispSelectScanoutKmdNotifyAction(false, 7500U, 0x8CCA44000ULL, true) ==
          TB376FC_DISP_SCANOUT_NOTIFY_NONE);
    CHECK(tb376fcDispSelectScanoutKmdNotifyAction(true, 0U, 0x8CCA44000ULL, true) ==
          TB376FC_DISP_SCANOUT_NOTIFY_NONE);
    CHECK(tb376fcDispSelectScanoutKmdNotifyAction(true, 7500U, 0ULL, true) ==
          TB376FC_DISP_SCANOUT_NOTIFY_NONE);

    // 2. Exact split matching Tb376fcDpuLlcc.h:
    //    - LLCC off -> downgrade GPU PTE to NC (`tb376fc_a825_mark_dpu_scanout_pa`)
    //    - LLCC on  -> clear hasCacheable WITHOUT NC downgrade (`tb376fc_a825_mark_dpu_scanout_llcc_pa`)
    CHECK(tb376fc_dpu_llcc_should_downgrade_gpu_scanout(false));
    CHECK(!tb376fc_dpu_llcc_should_downgrade_gpu_scanout(true));
    CHECK(tb376fcDispSelectScanoutKmdNotifyAction(
              true, 7500U, 0x8CCA44000ULL,
              !tb376fc_dpu_llcc_should_downgrade_gpu_scanout(false)) ==
          TB376FC_DISP_SCANOUT_NOTIFY_DOWNGRADE_NC);
    CHECK(tb376fcDispSelectScanoutKmdNotifyAction(
              true, 7500U, 0x8CCA44000ULL,
              !tb376fc_dpu_llcc_should_downgrade_gpu_scanout(true)) ==
          TB376FC_DISP_SCANOUT_NOTIFY_LLCC_NO_CACHE);

    // 3. Simulated 4-slot directSlot() + KMD BO table under dpu-llcc=1:
    //    Scanout #2 (`0x8CCA44000`) starts with hasCacheable=true and attr=2 (WBWA-LLCC).
    //    Verify first-map calls `llcc_pa` exactly once, clears hasCacheable while preserving
    //    attr=2, eliminates subsequent per-frame 0x7102 flushes, and re-notifies only on eviction.
    struct MockKmdBo {
        uint64_t pa0;
        uint32_t mappedAttr; // 1 = NC, 2 = WBWA-LLCC
        bool hasCacheable;
        bool isDpuScanout;
        uint32_t initialFlushes;
        uint32_t perFrame0x7102Flushes;
    };
    MockKmdBo bos[5] = {
        {0x8C8000000ULL, 2U, false, false, 0U, 0U},
        {0x8CA000000ULL, 2U, false, false, 0U, 0U},
        {0x8CCA44000ULL, 2U, true,  false, 0U, 0U}, // Scanout #2: cacheable DRAM
        {0x8CE000000ULL, 2U, true,  false, 0U, 0U}, // Scanout #3: cacheable DRAM
        {0x8D0000000ULL, 2U, true,  false, 0U, 0U}, // Replacement surface on eviction
    };
    struct MockDirectSlot {
        uint64_t pa0;
        uint32_t used;
    };
    MockDirectSlot slots[4] = {};
    uint32_t directClock = 0U;
    uint32_t ncDowngradeCalls = 0U;
    uint32_t llccNotifyCalls = 0U;
    uint32_t llccMarksOk = 0U;

    auto mapDirectSlot = [&](int boIdx, bool llccActive) {
        ++directClock;
        const uint64_t pa0 = bos[boIdx].pa0;
        for (int k = 0; k < 4; ++k) {
            if (slots[k].pa0 == pa0) {
                slots[k].used = directClock;
                return k;
            }
        }
        int pick = 0;
        for (int k = 1; k < 4; ++k) {
            if (slots[k].pa0 == 0ULL || (slots[pick].pa0 != 0ULL && slots[k].used < slots[pick].used)) {
                pick = k;
            }
        }
        const uint32_t act = tb376fcDispSelectScanoutKmdNotifyAction(
            true, 7500U, pa0, !tb376fc_dpu_llcc_should_downgrade_gpu_scanout(llccActive));
        if (act == TB376FC_DISP_SCANOUT_NOTIFY_DOWNGRADE_NC) {
            ++ncDowngradeCalls;
            bos[boIdx].mappedAttr = 1U;
            if (bos[boIdx].hasCacheable) {
                bos[boIdx].hasCacheable = false;
                ++bos[boIdx].initialFlushes;
            }
            bos[boIdx].isDpuScanout = true;
        } else if (act == TB376FC_DISP_SCANOUT_NOTIFY_LLCC_NO_CACHE) {
            ++llccNotifyCalls;
            if (bos[boIdx].hasCacheable) {
                bos[boIdx].hasCacheable = false;
                ++bos[boIdx].initialFlushes;
            }
            bos[boIdx].isDpuScanout = true;
            ++llccMarksOk;
        }
        slots[pick] = {pa0, directClock};
        return pick;
    };

    // 24 steady-state frames cycling across 4 swapchain surfaces (dpu-llcc=1)
    for (int f = 0; f < 24; ++f) {
        const int idx = f % 4;
        (void)mapDirectSlot(idx, true);
        // Simulate subsequent Metal/Turnip 0x7102 finish flush: only runs if hasCacheable!
        if (bos[idx].hasCacheable) {
            ++bos[idx].perFrame0x7102Flushes;
        }
    }
    CHECK(ncDowngradeCalls == 0U);
    CHECK(llccNotifyCalls == 4U);
    CHECK(llccMarksOk == 4U);
    for (int i = 0; i < 4; ++i) {
        CHECK(bos[i].mappedAttr == 2U); // WBWA-LLCC strictly preserved!
        CHECK(!bos[i].hasCacheable);
        CHECK(bos[i].isDpuScanout);
        CHECK(bos[i].perFrame0x7102Flushes == 0U); // Zero per-frame 0x7102 storm!
    }
    CHECK(bos[0].initialFlushes == 0U);
    CHECK(bos[1].initialFlushes == 0U);
    CHECK(bos[2].initialFlushes == 1U); // Scanout #2 cleaned exactly once
    CHECK(bos[3].initialFlushes == 1U);

    // Evicting LRU slot for a 5th surface notifies exactly once more
    (void)mapDirectSlot(4, true);
    CHECK(llccNotifyCalls == 5U);
    CHECK(bos[4].mappedAttr == 2U);
    CHECK(!bos[4].hasCacheable);
    CHECK(bos[4].initialFlushes == 1U);

    // 4. Verify LLCC-disabled path (`dpu-llcc=0`) still downgrades to NC (`attr=1`)
    MockKmdBo ncBo = {0x8D2000000ULL, 2U, true, false, 0U, 0U};
    const uint32_t ncAct = tb376fcDispSelectScanoutKmdNotifyAction(
        true, 7500U, ncBo.pa0, !tb376fc_dpu_llcc_should_downgrade_gpu_scanout(false));
    CHECK(ncAct == TB376FC_DISP_SCANOUT_NOTIFY_DOWNGRADE_NC);
    CHECK(tb376fc_dpu_llcc_select_leaf_pte(false) == TB376FC_DPU_LEAF_NC_OSH);
    CHECK(tb376fc_dpu_llcc_select_leaf_pte(true) == TB376FC_DPU_LEAF_WBWA_ISH);
}

// ============================================================================
// Suite 9: XNU Timer-Slop-Compensated Coarse Latch Scheduling (120/60/30 Hz)
// ============================================================================
static void test_slop_safe_latch_scheduling() {
    // 1. Uncalibrated / invalid inputs fall back cleanly to 100 us fine poll
    CHECK(tb376fcDispComputeSlopSafeLatchDelayUs(100U, 8U, 2440U, 8333U, false) == 100U);
    CHECK(tb376fcDispComputeSlopSafeLatchDelayUs(100U, 8U, 0U, 8333U, true) == 100U);
    CHECK(tb376fcDispComputeSlopSafeLatchDelayUs(2440U, 8U, 2440U, 8333U, true) == 100U);
    CHECK(tb376fcDispComputeSlopSafeLatchDelayUs(100U, 8U, 2440U, 1000U, true) == 100U);

    // 2. Exhaustive scanline sweep across 120 Hz (8333 us), 60 Hz (16667 us), and 30 Hz (33333 us):
    //    For EVERY scanline that takes a coarse sleep (>100 us), verify that even under worst-case
    //    XNU TIMER_CALL_SYS_NORMAL coalescing slop (`delay + min(delay >> 3, 1000 us)`):
    //      (a) actual wakeup strictly precedes `hwLatchLine` by >= 500 us (0 VBlank overshoots!)
    //      (b) coarse sleep actually saves wakeups (delay >= 350 us at remUs > 900 us)
    const struct {
        uint32_t vtotal;
        uint32_t periodUs;
        uint32_t latchLine;
    } modes[3] = {
        {2440U,  8333U, 8U},
        {4880U, 16667U, 12U},
        {9760U, 33333U, 16U},
    };
    for (int m = 0; m < 3; ++m) {
        const uint32_t vtotal = modes[m].vtotal;
        const uint32_t periodUs = modes[m].periodUs;
        const uint32_t latchLine = modes[m].latchLine;
        uint32_t coarseHits = 0U;
        uint32_t overshoots = 0U;
        for (uint32_t ln = 0U; ln < vtotal; ++ln) {
            const uint32_t d = tb376fcDispComputeSlopSafeLatchDelayUs(
                ln, latchLine, vtotal, periodUs, true);
            const uint32_t remLines = (latchLine >= ln)
                ? (latchLine - ln)
                : (vtotal - (ln - latchLine));
            const uint32_t remUs = (uint32_t)(((uint64_t)remLines * periodUs) / vtotal);
            if (d > 100U) {
                ++coarseHits;
                const uint32_t worstWakeUs = d + tb376fcDispXnuKernelTimerMaxSlopUs(d);
                if (worstWakeUs + TB376FC_DISP_LATCH_SLOP_LEAD_US > remUs) {
                    ++overshoots;
                }
                if (worstWakeUs >= remUs) {
                    ++overshoots;
                }
            } else {
                // Fine zone must be either <= 900 us before VBlank or <= 300 us after VBlank
                CHECK(remUs <= TB376FC_DISP_LATCH_SLOP_MIN_REM_US ||
                      remUs > (periodUs - TB376FC_DISP_LATCH_SLOP_POST_EDGE_US));
            }
        }
        CHECK(coarseHits > (vtotal * 7U) / 10U);
        CHECK(overshoots == 0U);
    }

    // 3. Early-frame 120 Hz flip (`fln = 100`, `latchLine = 8`):
    //    remUs ~ 8018 us; sleepUs ~ 6682 us; worst-case +835 us slop = 7517 us (501 us BEFORE VBlank!)
    const uint32_t dEarly = tb376fcDispComputeSlopSafeLatchDelayUs(100U, 8U, 2440U, 8333U, true);
    CHECK(dEarly >= 6600U && dEarly <= 6750U);
    const uint32_t worstEarly = dEarly + tb376fcDispXnuKernelTimerMaxSlopUs(dEarly);
    CHECK(worstEarly <= 7520U); // Strictly >= 498 us before VBlank (vs 8474 us overshoot before!)

    // 4. Frame-rollover guard: if INTF1_FRAME_COUNT already advanced past latchPreFrame
    //    between flip() and armLatchTimer() (e.g. near-VBlank flip crossed VBlank during
    //    retireSwap() IPC so curLine is already +145 lines past VBlank), NEVER arm a
    //    multi-millisecond coarse sleep across the next full frame!
    CHECK(tb376fcDispComputeSlopSafeLatchDelayForFrameUs(
              43271U, 43271U, 100U, 8U, 2440U, 8333U, true) == dEarly);
    CHECK(tb376fcDispComputeSlopSafeLatchDelayForFrameUs(
              43272U, 43271U, 145U, 6U, 2440U, 8333U, true) == TB376FC_DISP_LATCH_FINE_POLL_US);
    CHECK(tb376fcDispComputeSlopSafeLatchDelayForFrameUs(
              0U, 0xFFFFFFFFU, 145U, 6U, 2440U, 8333U, true) == TB376FC_DISP_LATCH_FINE_POLL_US);
}

static void test_dpu_latch_guard_invariants() {
    static_assert(TB376FC_DISP_LATCH_GUARD_MAX_WAIT_US >= 35000U &&
                  TB376FC_DISP_LATCH_GUARD_MAX_WAIT_US <= 50000U,
                  "Latch guard max wait must cover 30 Hz (33.3 ms) while staying bounded");

    // 1. Only waits when ALL five gates hold: guardEnabled && isCompositor && ibCount>0 && gpuStarted && latchPending
    CHECK(tb376fcDispLatchGuardShouldWait(true, true, 1U, true, true));
    CHECK(tb376fcDispLatchGuardShouldWait(true, true, 12U, true, true));
    CHECK(!tb376fcDispLatchGuardShouldWait(false, true, 1U, true, true));  // kill-switch off
    CHECK(!tb376fcDispLatchGuardShouldWait(true, false, 1U, true, true));  // non-compositor app never waits
    CHECK(!tb376fcDispLatchGuardShouldWait(true, true, 0U, true, true));   // NOP/fence-only submit never waits
    CHECK(!tb376fcDispLatchGuardShouldWait(true, true, 1U, false, true));  // GPU stopped -> immediate wake
    CHECK(!tb376fcDispLatchGuardShouldWait(true, true, 1U, true, false));  // latch already cleared -> 0 wait

    // 2. Bounded remaining-deadline arithmetic (monotonic, wrap/clock-skew safe, zero underflow)
    CHECK(tb376fcDispLatchGuardRemainingUs(1000ULL, 1000ULL, 40000U) == 40000U);
    CHECK(tb376fcDispLatchGuardRemainingUs(1000ULL, 900ULL, 40000U) == 40000U);
    CHECK(tb376fcDispLatchGuardRemainingUs(1000ULL, 3500ULL, 40000U) == 37500U);
    CHECK(tb376fcDispLatchGuardRemainingUs(1000ULL, 40999ULL, 40000U) == 1U);
    CHECK(tb376fcDispLatchGuardRemainingUs(1000ULL, 41000ULL, 40000U) == 0U);
    CHECK(tb376fcDispLatchGuardRemainingUs(1000ULL, 999999ULL, 40000U) == 0U);
    CHECK(tb376fcDispLatchGuardRemainingUs(1000ULL, 1000ULL, 0U) == 0U);
}

static void test_disp_sync_vblank_abs_and_3surf_retire() {
    // 1. Mode flags: default (1) pairs post-GPU Mode 1 swap retirement + KMD
    //    per-surface VBlank latch guard with userspace 2-quanta client-server
    //    targetTimestamp == T_eval alignment (no IOMFB FrameInfo wait stall);
    //    mode 0 disables userspace alignment for baseline A/B;
    //    mode 2 enables diagnostic FrameInfo; mode 3 enables diagnostic pre-fence.
    CHECK(!tb376fcDispSyncFrameInfoEnabled(TB376FC_DISP_SYNC_MODE_OFF));
    CHECK(!tb376fcDispSyncPreFenceRetireEnabled(TB376FC_DISP_SYNC_MODE_OFF));
    CHECK(!tb376fcDispSyncFrameInfoEnabled(TB376FC_DISP_SYNC_MODE_DEFAULT));
    CHECK(!tb376fcDispSyncPreFenceRetireEnabled(TB376FC_DISP_SYNC_MODE_DEFAULT));
    CHECK(tb376fcDispSyncFrameInfoEnabled(TB376FC_DISP_SYNC_MODE_FRAMEINFO_ONLY));
    CHECK(!tb376fcDispSyncPreFenceRetireEnabled(TB376FC_DISP_SYNC_MODE_FRAMEINFO_ONLY));
    CHECK(tb376fcDispSyncFrameInfoEnabled(TB376FC_DISP_SYNC_MODE_PREFENCE));
    CHECK(tb376fcDispSyncPreFenceRetireEnabled(TB376FC_DISP_SYNC_MODE_PREFENCE));

    CHECK(tb376fcDispResolveEffectiveEarlyMode(TB376FC_DISP_SYNC_MODE_DEFAULT, false, 1U) == 1U);
    CHECK(tb376fcDispResolveEffectiveEarlyMode(TB376FC_DISP_SYNC_MODE_OFF, false, 1U) == 1U);
    CHECK(tb376fcDispResolveEffectiveEarlyMode(TB376FC_DISP_SYNC_MODE_FRAMEINFO_ONLY, false, 1U) == 1U);
    CHECK(tb376fcDispResolveEffectiveEarlyMode(TB376FC_DISP_SYNC_MODE_PREFENCE, false, 1U) == 1U);
    // Explicit tb376fc-dpu-early=0|1|2|3 override always wins
    CHECK(tb376fcDispResolveEffectiveEarlyMode(TB376FC_DISP_SYNC_MODE_DEFAULT, true, 0U) == 0U);
    CHECK(tb376fcDispResolveEffectiveEarlyMode(TB376FC_DISP_SYNC_MODE_DEFAULT, true, 1U) == 1U);
    CHECK(tb376fcDispResolveEffectiveEarlyMode(TB376FC_DISP_SYNC_MODE_DEFAULT, true, 2U) == 2U);
    CHECK(tb376fcDispResolveEffectiveEarlyMode(TB376FC_DISP_SYNC_MODE_OFF, true, 0U) == 0U);
    CHECK(tb376fcDispResolveEffectiveEarlyMode(TB376FC_DISP_SYNC_MODE_DEFAULT, true, 99U) == 1U);

    // 2. IOMFBDisplayRefresh words[4..5] (displayRefreshStep*) MUST stay untouched (0)
    //    so AppleInternalDisplay ([disp + 0x2a8] bits 4 & 8) keeps its 1/240 s quantum
    //    base and 2-quantum (8.333 ms = 120 Hz) active cadence instead of halving to 60 Hz!
    const uint64_t kLegacy24HzFixed = (UINT64_C(1) << 32U) / 24ULL;
    const uint64_t k120HzFixed      = (UINT64_C(1) << 32U) / 120ULL;
    const uint64_t k60HzFixed       = (UINT64_C(1) << 32U) / 60ULL;

    uint64_t words[6] = {
        k60HzFixed, 400000ULL,
        kLegacy24HzFixed, 1000000ULL,
        0ULL, 0ULL,
    };
    CHECK(tb376fcDispSyncQuantizeRefreshWords(
        words, 120U, 200000ULL, false, 0U, TB376FC_DISP_SYNC_MODE_DEFAULT));
    CHECK(words[0] == k120HzFixed && words[1] == 200000ULL);
    CHECK(words[2] == kLegacy24HzFixed && words[3] == 1000000ULL);
    CHECK(words[4] == 0ULL && words[5] == 0ULL);

    // Explicit fixed / vsync-fixed=1 locks words[2..3] while STILL keeping words[4..5] == 0
    CHECK(tb376fcDispSyncQuantizeRefreshWords(
        words, 120U, 200000ULL, false, 1U, TB376FC_DISP_SYNC_MODE_DEFAULT));
    CHECK(words[2] == k120HzFixed && words[3] == 200000ULL);
    CHECK(words[4] == 0ULL && words[5] == 0ULL);

    CHECK(tb376fcDispSyncQuantizeRefreshWords(
        words, 60U, 400000ULL, true, 0U, TB376FC_DISP_SYNC_MODE_OFF));
    CHECK(words[0] == k60HzFixed && words[1] == 400000ULL);
    CHECK(words[2] == k60HzFixed && words[3] == 400000ULL);
    CHECK(words[4] == 0ULL && words[5] == 0ULL);
    CHECK(!tb376fcDispSyncQuantizeRefreshWords(nullptr, 120U, 200000ULL, false, 0U, 1U));
    CHECK(!tb376fcDispSyncQuantizeRefreshWords(words, 30U, 800000ULL, false, 0U, 1U));

    // 3. 3-surface-preserving pre-fence retirement policy gates & boot-slot-0 proof
    //    Simulate ProgressUI on slot 0 (flips 1..4) followed by SpringBoard starting with
    //    only 2 pages {slot 1, slot 2} ping-ponging (flips 5..20): active count MUST NEVER
    //    reach 3 while only {slot 1, slot 2} flip, so CARenderServer expands to 3 pages!
    {
        uint32_t lastSeq[4] = { 4U, 0U, 0U, 0U };
        uint32_t flips[4]   = { 4U, 0U, 0U, 0U };
        const bool mapped[4] = { true, true, true, false };
        for (uint32_t tot = 5U; tot <= 24U; ++tot) {
            const uint32_t s = (tot & 1U) ? 1U : 2U;
            lastSeq[s] = tot;
            flips[s]  += 1U;
            uint32_t activeCnt = 0U;
            for (uint32_t k = 0U; k < 4U; ++k) {
                if (tb376fcDispIsActiveSwapchainSlot(mapped[k], tot, lastSeq[k], flips[k])) {
                    ++activeCnt;
                }
            }
            CHECK(activeCnt < 3U);
        }
        // Now CARenderServer allocates slot 3 and rotates {1, 2, 3}: once all 3 reach
        // flipsSinceMap >= 4 within the 8-flip window, activeCnt reaches 3 and stays 3
        // across arbitrary idle pauses (tot unchanged while user pauses on Home Screen).
        const bool mapped3[4] = { true, true, true, true };
        uint32_t tot = 24U;
        for (uint32_t step = 0U; step < 12U; ++step) {
            const uint32_t s = 1U + (step % 3U);
            ++tot;
            lastSeq[s] = tot;
            flips[s]  += 1U;
        }
        uint32_t activeAfter3 = 0U;
        for (uint32_t k = 0U; k < 4U; ++k) {
            if (tb376fcDispIsActiveSwapchainSlot(mapped3[k], tot, lastSeq[k], flips[k])) {
                ++activeAfter3;
            }
        }
        CHECK(activeAfter3 == 3U);
        CHECK(!tb376fcDispIsActiveSwapchainSlot(mapped3[0], tot, lastSeq[0], flips[0]));
    }
    CHECK(!tb376fcDispAllowSyncEarlyPreFence(
        TB376FC_DISP_SYNC_MODE_DEFAULT, 0U, true, false, 3U, 1, 2, true, 1U, true));
    CHECK(!tb376fcDispAllowSyncEarlyPreFence(
        TB376FC_DISP_SYNC_MODE_PREFENCE, 1U, true, false, 1U, 1, 2, true, 1U, true));
    CHECK(!tb376fcDispAllowSyncEarlyPreFence(
        TB376FC_DISP_SYNC_MODE_PREFENCE, 1U, true, false, 2U, 1, 2, true, 1U, true));
    // Diagnostic mode 3 activates pre-fence only once 3 active swapchain surfaces rotate
    CHECK(tb376fcDispAllowSyncEarlyPreFence(
        TB376FC_DISP_SYNC_MODE_PREFENCE, 1U, true, false, 3U, 1, 2, true, 1U, true));
    CHECK(tb376fcDispAllowSyncEarlyPreFence(
        TB376FC_DISP_SYNC_MODE_PREFENCE, 1U, true, false, 3U, 1, 2, true, 2U, true));
    // Rejects when disp-sync=0|1|2, dpu-early=0, extDP active, same slot, no idle 3rd slot, or depth > 2
    CHECK(!tb376fcDispAllowSyncEarlyPreFence(
        TB376FC_DISP_SYNC_MODE_OFF, 1U, true, false, 3U, 0, 1, true, 1U, true));
    CHECK(!tb376fcDispAllowSyncEarlyPreFence(
        TB376FC_DISP_SYNC_MODE_DEFAULT, 1U, true, false, 3U, 0, 1, true, 1U, true));
    CHECK(!tb376fcDispAllowSyncEarlyPreFence(
        TB376FC_DISP_SYNC_MODE_FRAMEINFO_ONLY, 1U, true, false, 3U, 0, 1, true, 1U, true));
    CHECK(!tb376fcDispAllowSyncEarlyPreFence(
        TB376FC_DISP_SYNC_MODE_PREFENCE, 0U, true, false, 3U, 0, 1, true, 1U, true));
    CHECK(!tb376fcDispAllowSyncEarlyPreFence(
        TB376FC_DISP_SYNC_MODE_PREFENCE, 1U, false, false, 3U, 0, 1, true, 1U, true));
    CHECK(!tb376fcDispAllowSyncEarlyPreFence(
        TB376FC_DISP_SYNC_MODE_PREFENCE, 1U, true, true, 3U, 0, 1, true, 1U, true));
    CHECK(!tb376fcDispAllowSyncEarlyPreFence(
        TB376FC_DISP_SYNC_MODE_PREFENCE, 1U, true, false, 3U, 1, 1, true, 1U, true));
    CHECK(!tb376fcDispAllowSyncEarlyPreFence(
        TB376FC_DISP_SYNC_MODE_PREFENCE, 1U, true, false, 3U, 0, 1, true, 1U, false));
    CHECK(!tb376fcDispAllowSyncEarlyPreFence(
        TB376FC_DISP_SYNC_MODE_PREFENCE, 1U, true, false, 3U, 0, 1, true, 3U, true));

    // 4. mach_absolute_time() anchored latch back-projection (24.0 MHz = 200,000 ticks @ 120 Hz)
    const uint64_t abs1 = 240000000ULL;
    // Latched +61 lines past hwLatchLine=10 out of 2440 -> back-shifts by 61*200000/2440 = 5000 ticks
    const uint64_t l1 = tb376fcDispComputeAnchoredLatchAbs(
        abs1, true, true, 71U, 10U, 2440U, 200000ULL, 0ULL);
    CHECK(l1 == abs1 - 5000ULL);
    CHECK(l1 <= abs1);

    // Large poll delay (+900 lines) clamps back-shift to period/4 = 50,000 ticks and stays > l1
    const uint64_t abs2 = abs1 + 200000ULL;
    const uint64_t l2 = tb376fcDispComputeAnchoredLatchAbs(
        abs2, true, true, 910U, 10U, 2440U, 200000ULL, l1);
    CHECK(l2 == abs2 - 50000ULL);
    CHECK(l2 > l1 && l2 <= abs2);

    // Monotonicity guard when called back-to-back within maxShift window
    const uint64_t l3 = tb376fcDispComputeAnchoredLatchAbs(
        l2 + 1000ULL, true, true, 910U, 10U, 2440U, 200000ULL, l2);
    CHECK(l3 == l2 + 1ULL);

    // 5. mach_absolute_time() swap fence timestamp resolution bounded within [issued, latch]
    const uint64_t issuedAbs = abs2 + 20000ULL;
    const uint64_t fenceAbs  = issuedAbs + 110000ULL;
    const uint64_t latchAbs  = fenceAbs + 40000ULL;
    CHECK(tb376fcDispResolveSwapFenceAbs(issuedAbs, fenceAbs, latchAbs) == fenceAbs);
    // Stale pre-swap fence timestamp clamps cleanly to latchAbs (>= issuedAbs)
    CHECK(tb376fcDispResolveSwapFenceAbs(issuedAbs, issuedAbs - 5000ULL, latchAbs) == latchAbs);
    // Fence timestamp slightly after back-projected latchAbs clamps cleanly to latchAbs
    CHECK(tb376fcDispResolveSwapFenceAbs(issuedAbs, latchAbs + 800ULL, latchAbs) == latchAbs);
}

} // namespace

int main() {
    test_wrap_safe_fence_math();
    test_per_surface_no_overshoot_to_next_frame();
    test_multipass_blur_and_fail_closed_guards();
    test_vblank_phase_alignment_and_period_ema();
    test_vblank_deadline_fence_backup_poll();
    test_early_retire_invariants();
    test_perf_trace_event_packing_and_abi();
    test_llcc_scanout_kmd_notify();
    test_slop_safe_latch_scheduling();
    test_dpu_latch_guard_invariants();
    test_disp_sync_vblank_abs_and_3surf_retire();

    if (gFailures != 0) {
        std::fprintf(stderr, "FAIL [test_dpu_pacing]: %d failures across %llu checks\n",
                     gFailures, static_cast<unsigned long long>(gChecks));
        return 1;
    }
    std::printf("PASS [test_dpu_pacing]: 11/11 suites (%llu checks, ASan+UBSan clean)\n",
                static_cast<unsigned long long>(gChecks));
    return 0;
}
