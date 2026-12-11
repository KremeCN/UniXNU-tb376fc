// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host C++17 ASan+UBSan Unit Tests for SLEEP-BL-FLASH-01:
//   - Soft wake hold at hw=14 (~2.05 nits) while publishing target to IODisplayParameters
//   - Instant CoreBrightness ramp cancel (14 -> 79 -> 640) with no-op I2C skip on hw=14
//   - Bounded 800 ms fallback restoring wakeFallbackLevel if CoreBrightness never drives it
//     (clears sync SDCard + SPI touch reload + CB IPC while staying < 1.5 s restore guard)
//   - Quick re-sleep mid-ramp (< 1.5 s) preserving savedRestoreLevel (640, not 79)
//   - Sleep-before-fallback safety (NEVER lights sleeping screen)
//   - Explicit user touch+slider drag override within 1.5 s
//   - Boot-arg kill-switch tb376fc-bl-wake-ramp=0 & bootAutoDimGuard / respring parity
#include <cassert>
#include <cstdint>
#include <cstdio>

#include "Tb376fcDisplayCore.h"

namespace {

uint32_t gChecks = 0U;
#define CHECK(expr) do { assert(expr); ++gChecks; } while (0)

constexpr uint64_t kMs = UINT64_C(1000000);
constexpr uint64_t kSec = UINT64_C(1000000000);

void initAwakeAt640(Tb376fcDispBacklightCoord *c, uint64_t *tNs, uint32_t *touchSeq) {
    *tNs = 1ULL * kSec;
    *touchSeq = 10U;
    tb376fcDispBlInit(c, 1372U, *tNs);
    tb376fcDispBlEnableBootAutoDimGuard(c, 1372U, *touchSeq);
    // Simulate post-ALS-unlock steady state at user/ALS brightness 640.
    c->userControlTaken = true;
    Tb376fcDispBlAction act{};
    *tNs += 15ULL * kSec;
    tb376fcDispBlOnSetRequestEx(c, 640U, true, *tNs, *touchSeq, false, 0U, &act);
    tb376fcDispBlCommit(c, &act, true, *tNs);
    *tNs += 1ULL * kSec;
    tb376fcDispBlOnSetRequestEx(c, 640U, true, *tNs, *touchSeq, false, 0U, &act);
    tb376fcDispBlCommit(c, &act, true, *tNs);
    CHECK(c->hwLevel == 640U);
    CHECK(c->savedRestoreLevel == 640U);
}

void test_wake_hold_and_corebrightness_ramp_cancel() {
    Tb376fcDispBacklightCoord c{};
    uint64_t tNs = 0ULL;
    uint32_t touchSeq = 0U;
    initAwakeAt640(&c, &tNs, &touchSeq);

    // 1. Sleep (1->0)
    Tb376fcDispBlAction act{};
    tNs += 1ULL * kSec;
    tb376fcDispBlOnPowerChangeWithTouch(&c, 0U, tNs, touchSeq, &act);
    tb376fcDispBlCommit(&c, &act, true, tNs);
    CHECK(!c.panelPowered);
    CHECK(c.hwLevel == 0U);
    CHECK(c.savedRestoreLevel == 640U);
    CHECK(act.publishLevel == 640U);
    CHECK(!act.armWakeFallback);

    // 2. Wake (0->1): MUST hold hardware at hw=14 (NO hw=640 flash!), publish 640, arm 800ms fallback!
    static_assert(TB376FC_DISP_BL_WAKE_FALLBACK_MS == 800U, "wake fallback must be 800 ms");
    static_assert(static_cast<uint64_t>(TB376FC_DISP_BL_WAKE_FALLBACK_MS) * kMs <
                      TB376FC_DISP_BL_WAKE_RESTORE_GUARD_NS,
                  "wake fallback must remain strictly below 1.5 s restore guard");
    CHECK(TB376FC_DISP_BL_WAKE_FALLBACK_MS == 800U);
    tNs += 8ULL * kSec;
    tb376fcDispBlOnPowerChangeWithTouch(&c, 1U, tNs, touchSeq, &act);
    tb376fcDispBlCommit(&c, &act, true, tNs);
    CHECK(c.panelPowered);
    CHECK(act.doHwWrite);
    CHECK(act.hwTargetLevel == TB376FC_DISP_BL_WAKE_HOLD_LEVEL);
    CHECK(c.hwLevel == 14U);
    CHECK(act.doPublishParams);
    CHECK(act.publishLevel == 640U);
    CHECK(act.notifyPoweredOn);
    CHECK(act.armWakeFallback);
    CHECK(act.wakeFallbackTarget == 640U);
    const uint32_t armedGen = act.wakeFallbackGen;
    CHECK(armedGen != 0U);
    CHECK(c.wakeHoldPending);

    // 3. CoreBrightness starts ramp with set lvl=14 (even with sliderPosChanged=true, touchMoved=false)
    tNs += 20ULL * kMs;
    const uint32_t prevSkips = c.hwSkippedNoop;
    tb376fcDispBlOnSetRequestEx(&c, 14U, true, tNs, touchSeq, true, 0x100U, &act);
    tb376fcDispBlCommit(&c, &act, true, tNs);
    CHECK(!c.wakeHoldPending);            // Cancelled fallback!
    CHECK(c.wakeHoldGen != armedGen);
    CHECK(!act.doHwWrite);                // Redundant hw=14 write skipped!
    CHECK(c.hwSkippedNoop == prevSkips + 1U);
    CHECK(c.savedRestoreLevel == 640U);   // Preserved!

    // 4. CoreBrightness mid-ramp step: set lvl=79
    tNs += 16ULL * kMs;
    tb376fcDispBlOnSetRequestEx(&c, 79U, true, tNs, touchSeq, true, 0x200U, &act);
    tb376fcDispBlCommit(&c, &act, true, tNs);
    CHECK(act.doHwWrite && act.hwTargetLevel == 79U);
    CHECK(c.hwLevel == 79U);
    CHECK(c.savedRestoreLevel == 640U);   // Still protected by 1.5s guard!

    // 5. CoreBrightness completes ramp: set lvl=640
    tNs += 150ULL * kMs;
    tb376fcDispBlOnSetRequestEx(&c, 640U, true, tNs, touchSeq, true, 0x400U, &act);
    tb376fcDispBlCommit(&c, &act, true, tNs);
    CHECK(act.doHwWrite && act.hwTargetLevel == 640U);
    CHECK(c.hwLevel == 640U);
    CHECK(c.savedRestoreLevel == 640U);
    CHECK(c.wakeFallbackLevel == 0U);

    // 6. Stale fallback thread waking at +800ms MUST be a pure no-op!
    tNs += static_cast<uint64_t>(TB376FC_DISP_BL_WAKE_FALLBACK_MS) * kMs;
    tb376fcDispBlOnWakeFallback(&c, armedGen, tNs, &act);
    CHECK(!act.doHwWrite);
    CHECK(c.wakeFallbacksApplied == 0U);

    // 7. regression: S2Idle wake with 450 ms delay (sync SDCard + SPI touch reload + CB IPC)
    //    MUST stay held at hw=14 until CB sends lvl=14 at +450ms (0 wake-fb flash!)
    tNs += 2ULL * kSec;
    tb376fcDispBlOnPowerChangeWithTouch(&c, 0U, tNs, touchSeq, &act);
    tb376fcDispBlCommit(&c, &act, true, tNs);
    tNs += 5ULL * kSec;
    tb376fcDispBlOnPowerChangeWithTouch(&c, 1U, tNs, touchSeq, &act);
    tb376fcDispBlCommit(&c, &act, true, tNs);
    CHECK(c.hwLevel == 14U && act.armWakeFallback && c.wakeHoldPending);
    const uint32_t lateCbGen = act.wakeFallbackGen;
    tNs += 450ULL * kMs;
    tb376fcDispBlOnSetRequestEx(&c, 14U, true, tNs, touchSeq, true, 0x101U, &act);
    tb376fcDispBlCommit(&c, &act, true, tNs);
    CHECK(!c.wakeHoldPending && !act.doHwWrite && c.hwLevel == 14U && c.savedRestoreLevel == 640U);
    tNs += 16ULL * kMs;
    tb376fcDispBlOnSetRequestEx(&c, 79U, true, tNs, touchSeq, true, 0x201U, &act);
    tb376fcDispBlCommit(&c, &act, true, tNs);
    CHECK(act.doHwWrite && c.hwLevel == 79U && c.savedRestoreLevel == 640U);
    tNs += 400ULL * kMs;
    tb376fcDispBlOnWakeFallback(&c, lateCbGen, tNs, &act);
    CHECK(!act.doHwWrite && c.wakeFallbacksApplied == 0U);
}

void test_800ms_bounded_fallback_restores_target() {
    Tb376fcDispBacklightCoord c{};
    uint64_t tNs = 0ULL;
    uint32_t touchSeq = 0U;
    initAwakeAt640(&c, &tNs, &touchSeq);

    Tb376fcDispBlAction act{};
    tNs += 1ULL * kSec;
    tb376fcDispBlOnPowerChangeWithTouch(&c, 0U, tNs, touchSeq, &act);
    tb376fcDispBlCommit(&c, &act, true, tNs);

    tNs += 5ULL * kSec;
    tb376fcDispBlOnPowerChangeWithTouch(&c, 1U, tNs, touchSeq, &act);
    tb376fcDispBlCommit(&c, &act, true, tNs);
    CHECK(c.hwLevel == 14U);
    CHECK(act.armWakeFallback);
    const uint32_t gen = act.wakeFallbackGen;

    // Wrong generation is ignored
    const uint64_t fbNs = static_cast<uint64_t>(TB376FC_DISP_BL_WAKE_FALLBACK_MS) * kMs;
    tb376fcDispBlOnWakeFallback(&c, gen + 99U, tNs + fbNs, &act);
    CHECK(!act.doHwWrite);
    CHECK(c.hwLevel == 14U);

    // CoreBrightness never arrives -> 800ms fallback restores hw=640!
    tNs += fbNs;
    tb376fcDispBlOnWakeFallback(&c, gen, tNs, &act);
    tb376fcDispBlCommit(&c, &act, true, tNs);
    CHECK(act.doHwWrite);
    CHECK(act.hwTargetLevel == 640U);
    CHECK(c.hwLevel == 640U);
    CHECK(c.logicalLevel == 640U);
    CHECK(c.savedRestoreLevel == 640U);
    CHECK(!c.wakeHoldPending);
    CHECK(c.wakeFallbacksApplied == 1U);

    // Duplicate fallback call is idempotent no-op
    tb376fcDispBlOnWakeFallback(&c, gen, tNs + 10ULL * kMs, &act);
    CHECK(!act.doHwWrite);
    CHECK(c.wakeFallbacksApplied == 1U);
}

void test_quick_resleep_mid_ramp_and_sleep_before_fallback() {
    Tb376fcDispBacklightCoord c{};
    uint64_t tNs = 0ULL;
    uint32_t touchSeq = 0U;
    initAwakeAt640(&c, &tNs, &touchSeq);

    Tb376fcDispBlAction act{};
    // Sleep 1 -> Wake 1
    tNs += 1ULL * kSec;
    tb376fcDispBlOnPowerChangeWithTouch(&c, 0U, tNs, touchSeq, &act);
    tb376fcDispBlCommit(&c, &act, true, tNs);
    tNs += 5ULL * kSec;
    tb376fcDispBlOnPowerChangeWithTouch(&c, 1U, tNs, touchSeq, &act);
    tb376fcDispBlCommit(&c, &act, true, tNs);
    const uint32_t gen1 = act.wakeFallbackGen;

    // Sleep BEFORE fallback fires (+50ms): fallback MUST NOT light sleeping panel!
    tNs += 50ULL * kMs;
    tb376fcDispBlOnPowerChangeWithTouch(&c, 0U, tNs, touchSeq, &act);
    tb376fcDispBlCommit(&c, &act, true, tNs);
    CHECK(!c.panelPowered && c.hwLevel == 0U && c.savedRestoreLevel == 640U);

    tb376fcDispBlOnWakeFallback(&c, gen1, tNs + 200ULL * kMs, &act);
    CHECK(!act.doHwWrite);
    CHECK(c.hwLevel == 0U);

    // Wake 2 -> CB ramps 14 -> 79 -> user immediately re-sleeps at +100ms!
    tNs += 3ULL * kSec;
    tb376fcDispBlOnPowerChangeWithTouch(&c, 1U, tNs, touchSeq, &act);
    tb376fcDispBlCommit(&c, &act, true, tNs);
    tNs += 20ULL * kMs;
    tb376fcDispBlOnSetRequestEx(&c, 14U, true, tNs, touchSeq, true, 0x10U, &act);
    tb376fcDispBlCommit(&c, &act, true, tNs);
    tNs += 30ULL * kMs;
    tb376fcDispBlOnSetRequestEx(&c, 79U, true, tNs, touchSeq, true, 0x20U, &act);
    tb376fcDispBlCommit(&c, &act, true, tNs);
    CHECK(c.hwLevel == 79U);
    CHECK(c.savedRestoreLevel == 640U);

    // Quick re-sleep at +100ms: savedRestoreLevel MUST remain 640 (NOT truncated to 79)!
    tNs += 50ULL * kMs;
    tb376fcDispBlOnPowerChangeWithTouch(&c, 0U, tNs, touchSeq, &act);
    tb376fcDispBlCommit(&c, &act, true, tNs);
    CHECK(c.hwLevel == 0U);
    CHECK(c.savedRestoreLevel == 640U);

    // Wake 3 -> explicit user touch+slider drag down to 200 within 1.5s -> MUST honor user!
    tNs += 3ULL * kSec;
    tb376fcDispBlOnPowerChangeWithTouch(&c, 1U, tNs, touchSeq, &act);
    tb376fcDispBlCommit(&c, &act, true, tNs);
    // Establish initial sliderPos first (if not already) then touch+drag
    tNs += 200ULL * kMs;
    touchSeq += 5U;
    tb376fcDispBlOnSetRequestEx(&c, 200U, true, tNs, touchSeq, true, 0x999U, &act);
    tb376fcDispBlCommit(&c, &act, true, tNs);
    CHECK(c.hwLevel == 200U);
    CHECK(c.wakeFallbackLevel == 0U);
    CHECK(c.savedRestoreLevel == 200U);
    // Sleep now saves user's chosen 200
    tNs += 200ULL * kMs;
    tb376fcDispBlOnPowerChangeWithTouch(&c, 0U, tNs, touchSeq, &act);
    tb376fcDispBlCommit(&c, &act, true, tNs);
    CHECK(c.savedRestoreLevel == 200U);
}

void test_killswitch_bootguard_lowtarget_and_respring() {
    // 1. Kill-switch tb376fc-bl-wake-ramp=0 restores immediate hw=640
    {
        Tb376fcDispBacklightCoord c{};
        uint64_t tNs = 0ULL;
        uint32_t touchSeq = 0U;
        initAwakeAt640(&c, &tNs, &touchSeq);
        tb376fcDispBlSetWakeSoftRamp(&c, false);

        Tb376fcDispBlAction act{};
        tNs += 1ULL * kSec;
        tb376fcDispBlOnPowerChangeWithTouch(&c, 0U, tNs, touchSeq, &act);
        tb376fcDispBlCommit(&c, &act, true, tNs);
        tNs += 5ULL * kSec;
        tb376fcDispBlOnPowerChangeWithTouch(&c, 1U, tNs, touchSeq, &act);
        tb376fcDispBlCommit(&c, &act, true, tNs);
        CHECK(act.doHwWrite && act.hwTargetLevel == 640U);
        CHECK(!act.armWakeFallback);
        CHECK(c.hwLevel == 640U);
    }

    // 2. Boot auto-dim guard still active (userControlTaken == false) -> restores bootFloor directly
    {
        Tb376fcDispBacklightCoord c{};
        uint64_t tNs = 1ULL * kSec;
        uint32_t touchSeq = 0U;
        tb376fcDispBlInit(&c, 1372U, tNs);
        tb376fcDispBlEnableBootAutoDimGuard(&c, 1372U, touchSeq);
        CHECK(!c.userControlTaken);

        Tb376fcDispBlAction act{};
        tNs += 2ULL * kSec;
        tb376fcDispBlOnPowerChangeWithTouch(&c, 0U, tNs, touchSeq, &act);
        tb376fcDispBlCommit(&c, &act, true, tNs);
        tNs += 2ULL * kSec;
        tb376fcDispBlOnPowerChangeWithTouch(&c, 1U, tNs, touchSeq, &act);
        tb376fcDispBlCommit(&c, &act, true, tNs);
        CHECK(act.doHwWrite && act.hwTargetLevel == 1372U);
        CHECK(!act.armWakeFallback);
    }

    // 3. Low target (== 14) -> writes 14 without arming unnecessary fallback
    {
        Tb376fcDispBacklightCoord c{};
        uint64_t tNs = 0ULL;
        uint32_t touchSeq = 0U;
        initAwakeAt640(&c, &tNs, &touchSeq);
        Tb376fcDispBlAction act{};
        tNs += 2ULL * kSec;
        touchSeq += 3U;
        tb376fcDispBlOnSetRequestEx(&c, 14U, true, tNs, touchSeq, true, 0x01U, &act);
        tb376fcDispBlCommit(&c, &act, true, tNs);
        tNs += 2ULL * kSec;
        tb376fcDispBlOnSetRequestEx(&c, 14U, true, tNs, touchSeq, false, 0U, &act);
        tb376fcDispBlCommit(&c, &act, true, tNs);
        CHECK(c.savedRestoreLevel == 14U);
        tNs += 1ULL * kSec;
        tb376fcDispBlOnPowerChangeWithTouch(&c, 0U, tNs, touchSeq, &act);
        tb376fcDispBlCommit(&c, &act, true, tNs);
        tNs += 2ULL * kSec;
        tb376fcDispBlOnPowerChangeWithTouch(&c, 1U, tNs, touchSeq, &act);
        tb376fcDispBlCommit(&c, &act, true, tNs);
        CHECK(act.doHwWrite && act.hwTargetLevel == 14U);
        CHECK(!act.armWakeFallback);
    }

    // 4. Client reopen (respring) during wake-hold cancels pending fallback cleanly
    {
        Tb376fcDispBacklightCoord c{};
        uint64_t tNs = 0ULL;
        uint32_t touchSeq = 0U;
        initAwakeAt640(&c, &tNs, &touchSeq);
        Tb376fcDispBlAction act{};
        tNs += 1ULL * kSec;
        tb376fcDispBlOnPowerChangeWithTouch(&c, 0U, tNs, touchSeq, &act);
        tb376fcDispBlCommit(&c, &act, true, tNs);
        tNs += 2ULL * kSec;
        tb376fcDispBlOnPowerChangeWithTouch(&c, 1U, tNs, touchSeq, &act);
        tb376fcDispBlCommit(&c, &act, true, tNs);
        const uint32_t gen = act.wakeFallbackGen;
        CHECK(c.wakeHoldPending);

        tNs += 20ULL * kMs;
        tb376fcDispBlOnClientReopen(&c, true, tNs, touchSeq, &act);
        tb376fcDispBlCommit(&c, &act, true, tNs);
        CHECK(!c.wakeHoldPending);
        CHECK(c.wakeHoldGen != gen);

        tb376fcDispBlOnWakeFallback(
            &c, gen, tNs + static_cast<uint64_t>(TB376FC_DISP_BL_WAKE_FALLBACK_MS) * kMs, &act);
        CHECK(!act.doHwWrite);
    }
}

}  // namespace

int main() {
    test_wake_hold_and_corebrightness_ramp_cancel();
    test_800ms_bounded_fallback_restores_target();
    test_quick_resleep_mid_ramp_and_sleep_before_fallback();
    test_killswitch_bootguard_lowtarget_and_respring();
    std::printf("PASS [test_bl_wake_ramp]: 4/4 suites (%u checks, ASan+UBSan clean)\n", gChecks);
    return 0;
}
