// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host C++17 ASan+UBSan unit test suite for Native Tap-to-Wake + Smart Cover Interlock.
#include "Tb376fcTapWake.h"

#include <cassert>
#include <cstdio>

int main() {
    Tb376fcTapWakeState st{};
    uint32_t dur = 0U;

    // 1. Single-tap wake: post-sleep guard blocks early tap (<700ms), accepts clean tap after guard
    tb376fcTapWakeInit(&st, TB376FC_TAP_WAKE_SINGLE);
    tb376fcTapWakeSyncPower(&st, true, 1000ULL);
    tb376fcTapWakeSyncPower(&st, false, 2000ULL); // Panel turned off at t=2000ms

    // Early tap at 2100..2160ms must be blocked by 700ms post-sleep guard
    assert(!tb376fcTapWakeStep(&st, false, false, 1U, 1500U, 1000U, 2100ULL, &dur));
    assert(!tb376fcTapWakeStep(&st, false, false, 0U, 1500U, 1000U, 2160ULL, &dur));
    assert(st.wakeCount == 0U);

    // Smart cover CLOSED interlock blocks tap even after guard window!
    assert(!tb376fcTapWakeStep(&st, false, true, 1U, 1500U, 1000U, 3000ULL, &dur));
    assert(!tb376fcTapWakeStep(&st, false, true, 0U, 1500U, 1000U, 3060ULL, &dur));
    assert(st.wakeCount == 0U && st.coverBlockedCount >= 1U);

    // Swipe (>140px movement) rejected
    assert(!tb376fcTapWakeStep(&st, false, false, 1U, 1000U, 1000U, 3200ULL, &dur));
    assert(!tb376fcTapWakeStep(&st, false, false, 1U, 1250U, 1000U, 3240ULL, &dur));
    assert(!tb376fcTapWakeStep(&st, false, false, 0U, 1250U, 1000U, 3280ULL, &dur));
    assert(st.wakeCount == 0U);

    // Long press (>350ms) rejected
    assert(!tb376fcTapWakeStep(&st, false, false, 1U, 1000U, 1000U, 3400ULL, &dur));
    assert(!tb376fcTapWakeStep(&st, false, false, 0U, 1000U, 1000U, 3850ULL, &dur));
    assert(st.wakeCount == 0U);

    // Multi-finger palm touch rejected
    assert(!tb376fcTapWakeStep(&st, false, false, 1U, 1000U, 1000U, 4000ULL, &dur));
    assert(!tb376fcTapWakeStep(&st, false, false, 2U, 1000U, 1000U, 4020ULL, &dur));
    assert(!tb376fcTapWakeStep(&st, false, false, 1U, 1000U, 1000U, 4040ULL, &dur));
    assert(!tb376fcTapWakeStep(&st, false, false, 0U, 1000U, 1000U, 4060ULL, &dur));
    assert(st.wakeCount == 0U);

    // Clean single tap (65ms, 12px drift) -> WAKES!
    assert(!tb376fcTapWakeStep(&st, false, false, 1U, 1700U, 1100U, 4200ULL, &dur));
    assert(!tb376fcTapWakeStep(&st, false, false, 1U, 1712U, 1105U, 4230ULL, &dur));
    assert(tb376fcTapWakeStep(&st, false, false, 0U, 1712U, 1105U, 4265ULL, &dur));
    assert(dur == 65U && st.wakeCount == 1U);

    // Cooldown (1200ms) blocks immediate second wake
    assert(!tb376fcTapWakeStep(&st, false, false, 1U, 1700U, 1100U, 4500ULL, &dur));
    assert(!tb376fcTapWakeStep(&st, false, false, 0U, 1700U, 1100U, 4560ULL, &dur));
    assert(st.wakeCount == 1U);

    // 2. Double-tap wake mode
    tb376fcTapWakeInit(&st, TB376FC_TAP_WAKE_DOUBLE);
    tb376fcTapWakeSyncPower(&st, false, 1000ULL);
    // First tap does not wake
    assert(!tb376fcTapWakeStep(&st, false, false, 1U, 1600U, 1000U, 2000ULL, &dur));
    assert(!tb376fcTapWakeStep(&st, false, false, 0U, 1600U, 1000U, 2050ULL, &dur));
    assert(st.wakeCount == 0U);
    // Second tap within 450ms & 220px wakes!
    assert(!tb376fcTapWakeStep(&st, false, false, 1U, 1640U, 1020U, 2200ULL, &dur));
    assert(tb376fcTapWakeStep(&st, false, false, 0U, 1640U, 1020U, 2260ULL, &dur));
    assert(st.wakeCount == 1U && dur == 60U);

    // 3. OFF mode never wakes
    tb376fcTapWakeInit(&st, TB376FC_TAP_WAKE_OFF);
    tb376fcTapWakeSyncPower(&st, false, 1000ULL);
    assert(!tb376fcTapWakeStep(&st, false, false, 1U, 1600U, 1000U, 2000ULL, &dur));
    assert(!tb376fcTapWakeStep(&st, false, false, 0U, 1600U, 1000U, 2050ULL, &dur));
    assert(st.wakeCount == 0U);

    // 4. Post-cover-open holdoff suppresses competing tap-to-wake pulses until holdoff ends
    tb376fcTapWakeInit(&st, TB376FC_TAP_WAKE_SINGLE);
    tb376fcTapWakeSyncPower(&st, false, 1000ULL);
    assert(!tb376fcTapWakeStepEx(&st, false, false, true, 1U, 1600U, 1000U, 2000ULL, &dur));
    assert(!tb376fcTapWakeStepEx(&st, false, false, true, 0U, 1600U, 1000U, 2050ULL, &dur));
    assert(st.wakeCount == 0U && st.coverHoldoffBlockedCount == 1U);
    // Lifting a finger that touched down during holdoff must not trigger a stale wake once holdoff clears
    assert(!tb376fcTapWakeStepEx(&st, false, false, true, 1U, 1600U, 1000U, 2550ULL, &dur));
    assert(!tb376fcTapWakeStepEx(&st, false, false, false, 0U, 1600U, 1000U, 2610ULL, &dur));
    assert(st.wakeCount == 0U && st.coverHoldoffBlockedCount == 2U);
    // Fresh clean tap after holdoff ends wakes normally
    assert(!tb376fcTapWakeStepEx(&st, false, false, false, 1U, 1600U, 1000U, 2700ULL, &dur));
    assert(tb376fcTapWakeStepEx(&st, false, false, false, 0U, 1600U, 1000U, 2760ULL, &dur));
    assert(st.wakeCount == 1U && dur == 60U);

    std::printf("PASS [test_tap_wake]: all 9 Tap-to-Wake, SmartCover interlock & cover-open holdoff assertions passed!\n");
    return 0;
}
