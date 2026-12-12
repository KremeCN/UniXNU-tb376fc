// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735 / TUNAP)
// Stage 2B — EPSS CPU + Adreno 825 DCVS Interactive Boost & Proactive <75C Thermal Guard

#include "Tb376fcEpssSmooth.h"
#include "Tb376fcBacklight.h"
#include "Tb376fcStandbyTier1.h"

#ifndef TB376FC_RTC_HOST_TEST
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <pexpert/pexpert.h>
extern "C" {
extern volatile uint32_t native_legacy_direct[14] __attribute__((weak_import));
extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
/* Weak fallback overridden by strong definition in libtb376fc_sensors.a */
__attribute__((weak)) uint32_t tb376fc_hid2_consume_hall_wake_hint(void) {
    return 0U;
}
}
#endif

extern "C" {
extern void tb376fc_pwr_ring_set_active(uint32_t active);
extern void tb376fc_pwr_ring_note_wake(uint32_t wakeReason);
extern void tb376fc_vpu_notify_s2idle(uint32_t s2idleState);
}

extern "C" {

volatile uint32_t tb376fc_smooth_enabled      = 1U;
volatile uint32_t tb376fc_smooth_eval_count   = 0U;
volatile uint32_t tb376fc_smooth_touch_boosts = 0U;
volatile uint32_t tb376fc_smooth_idle_drops   = 0U;
volatile uint32_t tb376fc_smooth_thm_clamps   = 0U;
volatile uint32_t tb376fc_smooth_s2idle_parks = 0U;
volatile int32_t  tb376fc_smooth_peak_deci_c  = 0;
volatile uint32_t tb376fc_epss_row0_drops     = 0U;
volatile uint32_t tb376fc_epss_row0_restores  = 0U;
volatile uint32_t tb376fc_epss_row0_active    = 0U;

} // extern "C"

namespace {

// SM8735P (TSMC N3E) Stage 2B efficiency-knee EPSS target frequencies (MHz)
// [Idle, ThermalCap, ActiveEff, LaunchTurbo] x [dom0(Little), dom1(A720-56), dom2(X4-7), dom3(A720-24)]
// Trims the upper N3E voltage-wall knee vs baseline (1800/2550/2800/2650 -> 1650/2350/2550/2400),
// cutting peak CPU package power ~25% while keeping sustained 120 Hz UI & touch bursts snappy.
constexpr uint32_t kSmoothEpssTierMhz[TB376FC_SMOOTH_CPU_TIER_COUNT][4] = {
    {  700U,  800U,  800U,  800U }, // t0 Idle (>= 500ms or S2Idle): ~614/787 MHz LUT rows
    { 1050U, 1300U, 1400U, 1300U }, // t1 ThermalCap (>= 68 C CPU or >= 72.5 C pkg): rapid cool-down
    { 1350U, 1900U, 2050U, 1900U }, // t2 ActiveEff (sustained 120 Hz desktop + compositor)
    { 1650U, 2350U, 2550U, 2400U }, // t3 LaunchTurbo (< 62 C interactive touch / app launch burst)
};

#ifndef TB376FC_RTC_HOST_TEST
volatile uint32_t gSmoothBootInit = 0U; // 0 = uninit, 1 = disabled, 2 = enabled
volatile uint32_t gA1EpssInit     = 0U; // 0 = uninit, 1 = initialized
IOLock           *gA1SyncLock     = nullptr;
uint32_t          gA1SyncLockInit = 0U; // 0 = uninit, 1 = allocating, 2 = ready
volatile uint32_t gA1RingActive   = 0U;
volatile uint32_t gA1ParkTicksAct = 0U;
Tb376fcEpssRow0State gA1EpssRow0  = {};
vm_offset_t gA1EpssCpuVa[4]       = { 0U, 0U, 0U, 0U };
vm_offset_t gA1EpssL3Va           = 0U;
uint32_t gA1EpssMapped            = 0U;

static inline uint32_t a1EpssRd32(vm_offset_t base, uint32_t off) {
    const uint32_t v = *reinterpret_cast<const volatile uint32_t *>(base + off);
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb ld" ::: "memory");
#endif
    return v;
}

static inline void a1EpssWr32(vm_offset_t base, uint32_t off, uint32_t val) {
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb st" ::: "memory");
#endif
    *reinterpret_cast<volatile uint32_t *>(base + off) = val;
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

static IOLock *ensureA1SyncLock(void) {
    if (__atomic_load_n(&gA1SyncLockInit, __ATOMIC_ACQUIRE) == 2U) {
        return gA1SyncLock;
    }
    uint32_t exp = 0U;
    if (__atomic_compare_exchange_n(
            &gA1SyncLockInit, &exp, 1U, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        gA1SyncLock = IOLockAlloc();
        __atomic_store_n(&gA1SyncLockInit, (gA1SyncLock != nullptr) ? 2U : 0U, __ATOMIC_RELEASE);
        return gA1SyncLock;
    }
    while (__atomic_load_n(&gA1SyncLockInit, __ATOMIC_ACQUIRE) == 1U) {
        IOSleep(1U);
    }
    return gA1SyncLock;
}

static void a1EpssEnsureInitLocked(void) {
    if (__atomic_load_n(&gA1EpssInit, __ATOMIC_ACQUIRE) != 0U) {
        return;
    }
    const uint32_t tier = tb376fc_a1_parse_tier_from_bootargs(PE_boot_args());
    tb376fc_epss_row0_init(&gA1EpssRow0, tier);
    __atomic_store_n(&gA1EpssInit, 1U, __ATOMIC_RELEASE);
}

static void a1EpssEnsureMappedLocked(void) {
    if (gA1EpssMapped != 0U) {
        return;
    }
    static const uint64_t kCpuPa[4] = {
        TB376FC_EPSS_CPU_DOM0_PA,
        TB376FC_EPSS_CPU_DOM1_PA,
        TB376FC_EPSS_CPU_DOM2_PA,
        TB376FC_EPSS_CPU_DOM3_PA,
    };
    for (uint32_t d = 0U; d < 4U; ++d) {
        gA1EpssCpuVa[d] = ml_io_map(static_cast<vm_offset_t>(kCpuPa[d]), 0x1000U);
    }
    gA1EpssL3Va = ml_io_map(static_cast<vm_offset_t>(TB376FC_EPSS_L3_BASE_PA), 0x1000U);
    gA1EpssMapped = 1U;
}
#endif

uint32_t resolveSmoothEnabled() {
#ifdef TB376FC_RTC_HOST_TEST
    return __atomic_load_n(&tb376fc_smooth_enabled, __ATOMIC_ACQUIRE) ? 1U : 0U;
#else
    const uint32_t st = __atomic_load_n(&gSmoothBootInit, __ATOMIC_ACQUIRE);
    if (st != 0U) {
        return (st == 2U) ? 1U : 0U;
    }
    uint32_t want = 1U;
    (void)PE_parse_boot_argn("tb376fc-smooth", &want, sizeof(want));
    const uint32_t en = (want != 0U) ? 1U : 0U;
    const uint32_t targetSt = en ? 2U : 1U;
    uint32_t exp = 0U;
    if (__atomic_compare_exchange_n(&gSmoothBootInit, &exp, targetSt, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        __atomic_store_n(&tb376fc_smooth_enabled, en, __ATOMIC_RELEASE);
        IOLog("[tb376fc-smooth] stage2b en=%u thm=(t3<62C cpu<68C gpu<70C sev<72.5C) idle=(250/500ms) turbo=225s\n",
              static_cast<unsigned>(en));
    }
    return (__atomic_load_n(&gSmoothBootInit, __ATOMIC_ACQUIRE) == 2U) ? 1U : 0U;
#endif
}

} // namespace

extern "C" {

#ifdef TB376FC_RTC_HOST_TEST
void tb376fc_epss_smooth_set_host_enabled(uint32_t enabled) {
    __atomic_store_n(&tb376fc_smooth_enabled, enabled ? 1U : 0U, __ATOMIC_RELEASE);
}
#endif

void tb376fc_epss_eval_governor_core(
    Tb376fcSmoothGovState *st,
    const Tb376fcSmoothGovInput *in,
    uint32_t s2idleState,
    Tb376fcSmoothGovOutput *out) {
    if (!st || !in || !out) return;

    __atomic_fetch_add(&tb376fc_smooth_eval_count, 1U, __ATOMIC_RELAXED);

    uint32_t dtMs = 20U;
    if (st->lastTickNs != 0ULL && in->nowNs >= st->lastTickNs) {
        const uint64_t rawMs = (in->nowNs - st->lastTickNs) / 1000000ULL;
        dtMs = (rawMs > 500ULL) ? 500U : static_cast<uint32_t>(rawMs);
    }
    st->lastTickNs = in->nowNs;

    // 1. Proactive SM8735P <75C TSENS thermal guard with smooth hysteresis (zero bang-bang!)
    int32_t cpuD = in->tsensMaxDeciC;
    int32_t gpuD = in->tsensMaxDeciC;
    int32_t pkgD = in->tsensMaxDeciC;
    if (in->tsensValid) {
        cpuD = (in->tsensCpuDeciC > 0) ? in->tsensCpuDeciC : in->tsensMaxDeciC;
        gpuD = (in->tsensGpuDeciC > 0) ? in->tsensGpuDeciC : in->tsensMaxDeciC;
        pkgD = (in->tsensMaxDeciC > 0) ? in->tsensMaxDeciC : ((cpuD > gpuD) ? cpuD : gpuD);

        const int32_t prevPk = __atomic_load_n(&tb376fc_smooth_peak_deci_c, __ATOMIC_RELAXED);
        if (pkgD > prevPk) {
            __atomic_store_n(&tb376fc_smooth_peak_deci_c, pkgD, __ATOMIC_RELAXED);
        }

        if (cpuD >= TB376FC_SMOOTH_TURBO_BLOCK_CPU_DC || pkgD >= TB376FC_SMOOTH_TURBO_BLOCK_PKG_DC) {
            st->turboThermalBlocked = true;
        } else if (cpuD <= TB376FC_SMOOTH_TURBO_CLEAR_CPU_DC && pkgD <= TB376FC_SMOOTH_TURBO_CLEAR_PKG_DC) {
            st->turboThermalBlocked = false;
        }

        if (cpuD >= TB376FC_SMOOTH_CPU_CAP_ON_DC) {
            st->thermalCapped = true;
        } else if (cpuD <= TB376FC_SMOOTH_CPU_CAP_OFF_DC) {
            st->thermalCapped = false;
        }

        if (gpuD >= TB376FC_SMOOTH_GPU_CAP_ON_DC) {
            st->gpuThermalCapped = true;
        } else if (gpuD <= TB376FC_SMOOTH_GPU_CAP_OFF_DC) {
            st->gpuThermalCapped = false;
        }

        if (pkgD >= TB376FC_SMOOTH_SEVERE_ON_DC) {
            st->severeThermal = true;
        } else if (pkgD <= TB376FC_SMOOTH_SEVERE_OFF_DC) {
            st->severeThermal = false;
        }
    }

    const uint32_t idleOpp = (in->idleOppFloor >= 1U && in->idleOppFloor <= 5U) ? in->idleOppFloor : 1U;
    const uint32_t idleBw  = (in->idleBwFloor >= 1U && in->idleBwFloor <= 6U) ? in->idleBwFloor : 3U;

    // 2. Stage 2D S2Idle immediate park: blanked/quiesced display drops GPU->OPP1 & CPU->Idle immediately!
    if (s2idleState == TB376FC_S2IDLE_STATE_DISPLAY_BLANKED ||
        s2idleState == TB376FC_S2IDLE_STATE_QUIESCED) {
        st->idleMs = TB376FC_SMOOTH_IDLE_COOL_MS;
        st->heavyHoldMs = 0U;
        st->curOpp = idleOpp;
        st->curBw = idleBw;
        out->tgtOpp = idleOpp;
        out->tgtBw = idleBw;
        out->cpuTier = TB376FC_SMOOTH_CPU_TIER_IDLE;
        out->turboThermalBlocked = st->turboThermalBlocked;
        out->thermalCapped = st->thermalCapped;
        out->gpuThermalCapped = st->gpuThermalCapped;
        out->severeThermal = st->severeThermal;
        __atomic_fetch_add(&tb376fc_smooth_s2idle_parks, 1U, __ATOMIC_RELAXED);
        return;
    }

    const uint32_t turboTier = st->turboThermalBlocked
        ? TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF
        : TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO;

    uint32_t tgtOpp = st->curOpp ? st->curOpp : 5U;
    uint32_t tgtBw  = st->curBw ? st->curBw : 7U;
    uint32_t cpuTier = TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF;

    const bool active = in->touchActive || in->gpuBusy || (in->recentGpuUs > 0U);
    if (active) {
        const bool wasIdle = (st->idleMs >= TB376FC_SMOOTH_IDLE_TRANS_MS || st->curOpp < 5U);
        st->idleMs = 0U;

        // Interactive HID touch burst: grant immediate CPU turbo (when cool <62C) + snappier GPU boost!
        if (in->touchActive) {
            cpuTier = turboTier;
            if (wasIdle) {
                __atomic_fetch_add(&tb376fc_smooth_touch_boosts, 1U, __ATOMIC_RELAXED);
            }
        } else {
            cpuTier = in->launchTurboActive ? turboTier : TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF;
        }

        // Thermal-aware 120 Hz (8333 us) frame budget boost:
        //   Touch gestures use tighter latency thresholds (3000 / 4800 / 6500 us) so scrolling never hitches;
        //   Background/compositor frames use (3400 / 5000 / 6500 us).
        //   Upper voltage-wall OPPs (10/11) are strictly gated below 63-66 C to keep steady tsens < 75 C.
        const uint32_t thOpp8  = in->touchActive ? 3000U : 3400U;
        const uint32_t thOpp10 = in->touchActive ? 4800U : 5000U;
        const uint32_t thOpp11 = 6500U;

        const bool allowOpp11 = !in->tsensValid ||
            (gpuD < TB376FC_SMOOTH_GPU_OPP11_CEIL_DC && pkgD < TB376FC_SMOOTH_GPU_OPP11_PKG_CEIL_DC);
        const bool allowOpp10 = !in->tsensValid ||
            (gpuD < TB376FC_SMOOTH_GPU_OPP10_CEIL_DC && pkgD < TB376FC_SMOOTH_GPU_OPP10_PKG_CEIL_DC);
        const bool allowOpp8  = !in->tsensValid || (gpuD < TB376FC_SMOOTH_GPU_CAP_ON_DC);

        uint32_t reqOpp = 5U;
        uint32_t reqBw  = 7U;
        if (in->recentGpuUs > thOpp11 && allowOpp11) {
            reqOpp = 11U; reqBw = 11U;
        } else if (in->recentGpuUs > thOpp10 && allowOpp10) {
            reqOpp = 10U; reqBw = 11U;
        } else if (in->recentGpuUs > thOpp8 && allowOpp8) {
            reqOpp = 8U; reqBw = 9U;
        }

        const uint32_t holdRefreshUs = (st->curOpp >= 10U) ? 4400U : 3200U;
        if (reqOpp > 5U && reqOpp >= st->curOpp) {
            st->heavyHoldMs = TB376FC_SMOOTH_HEAVY_HOLD_MS;
            tgtOpp = reqOpp;
            tgtBw  = reqBw;
        } else if (st->curOpp > 5U && in->recentGpuUs > holdRefreshUs) {
            st->heavyHoldMs = TB376FC_SMOOTH_HEAVY_HOLD_MS;
            tgtOpp = st->curOpp;
            tgtBw  = st->curBw;
        } else if (st->curOpp > 5U) {
            if (st->heavyHoldMs > 0U) {
                tgtOpp = st->curOpp;
                tgtBw  = st->curBw;
                st->heavyHoldMs = (st->heavyHoldMs > dtMs) ? (st->heavyHoldMs - dtMs) : 0U;
            } else if (st->curOpp > 8U) {
                // Smooth 1-tier active step-down: OPP 10/11 -> OPP 8 (937 MHz)
                tgtOpp = 8U;
                tgtBw  = 9U;
                st->heavyHoldMs = TB376FC_SMOOTH_STEPDOWN_HOLD_MS;
            } else {
                tgtOpp = 5U;
                tgtBw  = 7U;
                st->heavyHoldMs = 0U;
            }
        } else {
            tgtOpp = 5U;
            tgtBw  = 7U;
            st->heavyHoldMs = 0U;
        }
    } else {
        // Aggressive idle ramp-down: shed heat rapidly between bursts!
        const uint32_t prevIdleMs = st->idleMs;
        if (st->idleMs < 60000U) {
            const uint32_t nxt = st->idleMs + dtMs;
            st->idleMs = (nxt > 60000U) ? 60000U : nxt;
        }
        st->heavyHoldMs = (st->heavyHoldMs > dtMs) ? (st->heavyHoldMs - dtMs) : 0U;

        // During cold boot / launch turbo (when GPU is idle while launchd/SpringBoard are CPU-bound!),
        // NEVER collapse CPU to t0 (614/787 MHz) at 62 C — instead step smoothly t3 -> t2 (and t1 >= 68 C),
        // keeping cold boot at ~50-55s while GPU stays ice-cool at OPP 1 (264 MHz) and pk < 75 C!
        bool coldBootFloor = false;
#ifndef TB376FC_RTC_HOST_TEST
        if (!in->launchTurboActive && in->nowNs < UINT64_C(240000000000) && &native_legacy_direct != nullptr) {
            const uint32_t flips = __atomic_load_n(&native_legacy_direct[0], __ATOMIC_RELAXED);
            if (flips < 60U) {
                coldBootFloor = true;
            }
        }
#endif

        if (st->idleMs >= TB376FC_SMOOTH_IDLE_COOL_MS) {
            if (prevIdleMs < TB376FC_SMOOTH_IDLE_COOL_MS) {
                __atomic_fetch_add(&tb376fc_smooth_idle_drops, 1U, __ATOMIC_RELAXED);
            }
            st->heavyHoldMs = 0U;
            if (in->launchTurboActive) {
                cpuTier = turboTier; // t3 (<62C) -> t2 (62..68C) -> t1 (>=68C) via thermal guard below
            } else if (coldBootFloor) {
                cpuTier = TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF;
            } else {
                cpuTier = TB376FC_SMOOTH_CPU_TIER_IDLE;
            }
            tgtOpp = idleOpp;
            tgtBw  = idleBw;
        } else if (st->idleMs >= TB376FC_SMOOTH_IDLE_TRANS_MS) {
            st->heavyHoldMs = 0U;
            cpuTier = in->launchTurboActive ? turboTier : TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF;
            tgtOpp = 3U;
            tgtBw  = 6U;
        } else {
            // Brief inter-frame gap (< 250ms): keep compositor smooth without overshoot
            cpuTier = in->launchTurboActive ? turboTier : TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF;
            if (st->heavyHoldMs > 0U && st->curOpp > 5U) {
                tgtOpp = st->curOpp;
                tgtBw  = st->curBw;
            } else {
                tgtOpp = (st->curOpp > 5U) ? 5U : (st->curOpp ? st->curOpp : 5U);
                tgtBw  = (tgtOpp <= 3U) ? 6U : 7U;
            }
        }
    }

    // 3. Enforce proactive thermal ceilings unconditionally (never exceed <75C envelope!)
    bool clampedNow = false;
    if (st->severeThermal) {
        if (tgtOpp > 3U) { tgtOpp = 3U; clampedNow = true; }
        if (tgtBw > 6U)  { tgtBw  = 6U; }
        if (cpuTier > TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP) {
            cpuTier = TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP;
            clampedNow = true;
        }
    } else {
        if (st->thermalCapped && cpuTier > TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP) {
            cpuTier = TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP;
            clampedNow = true;
        }
        if (st->gpuThermalCapped) {
            if (tgtOpp > 5U) { tgtOpp = 5U; clampedNow = true; }
            if (tgtBw > 7U)  { tgtBw  = 7U; }
        } else if (in->tsensValid) {
            // Step GPU down off voltage-wall OPPs before hitting gpuThermalCapped (70 C)
            if ((gpuD >= TB376FC_SMOOTH_GPU_OPP10_CEIL_DC || pkgD >= TB376FC_SMOOTH_GPU_OPP10_PKG_CEIL_DC) &&
                tgtOpp > 8U) {
                tgtOpp = 8U;
                tgtBw  = 9U;
                clampedNow = true;
            } else if ((gpuD >= TB376FC_SMOOTH_GPU_OPP11_CEIL_DC || pkgD >= TB376FC_SMOOTH_GPU_OPP11_PKG_CEIL_DC) &&
                       tgtOpp > 10U) {
                tgtOpp = 10U;
                tgtBw  = 11U;
                clampedNow = true;
            }
        }
    }
    if (clampedNow) {
        __atomic_fetch_add(&tb376fc_smooth_thm_clamps, 1U, __ATOMIC_RELAXED);
    }

    st->curOpp = tgtOpp;
    st->curBw  = tgtBw;
    out->tgtOpp = tgtOpp;
    out->tgtBw  = tgtBw;
    out->cpuTier = cpuTier;
    out->turboThermalBlocked = st->turboThermalBlocked;
    out->thermalCapped = st->thermalCapped;
    out->gpuThermalCapped = st->gpuThermalCapped;
    out->severeThermal = st->severeThermal;
}

void tb376fc_a1_s2idle_sync_power_state(uint32_t s2idleState, uint32_t wakeReason) {
#ifdef TB376FC_RTC_HOST_TEST
    const bool isSleep = (s2idleState == TB376FC_S2IDLE_STATE_DISPLAY_BLANKED ||
                          s2idleState == TB376FC_S2IDLE_STATE_QUIESCED);
    if (isSleep) {
        tb376fc_pwr_ring_set_active(1U);
        tb376fc_vpu_notify_s2idle(s2idleState);
    } else {
        if (wakeReason != 0U) {
            tb376fc_pwr_ring_note_wake(wakeReason);
        }
        tb376fc_pwr_ring_set_active(0U);
        tb376fc_vpu_notify_s2idle(s2idleState);
    }
#else
    const uint32_t fastS2 = __atomic_load_n(&tb376fc_s2idle_current_state, __ATOMIC_ACQUIRE);
    const bool fastSleep = (fastS2 == TB376FC_S2IDLE_STATE_DISPLAY_BLANKED ||
                            fastS2 == TB376FC_S2IDLE_STATE_QUIESCED);
    if (!fastSleep && wakeReason == 0U &&
        __atomic_load_n(&gA1EpssInit, __ATOMIC_ACQUIRE) != 0U &&
        __atomic_load_n(&gA1RingActive, __ATOMIC_ACQUIRE) == 0U &&
        __atomic_load_n(&tb376fc_epss_row0_active, __ATOMIC_ACQUIRE) == 0U &&
        __atomic_load_n(&gA1ParkTicksAct, __ATOMIC_ACQUIRE) == 0U) {
        return;
    }

    IOLock *syncLk = ensureA1SyncLock();
    if (!syncLk) {
        return;
    }

    uint32_t logDropMask = 0U;
    uint32_t logDropL3 = 0U;
    uint32_t logDropCnt = 0U;
    bool didDrop = false;
    uint32_t logRestMask = 0U;
    uint32_t logRestL3 = 0U;
    uint32_t logRestCnt = 0U;
    bool didRestore = false;

    IOLockLock(syncLk);
    a1EpssEnsureInitLocked();
    // Re-sample the live S2Idle state under syncLk so a delayed caller never delivers
    // an out-of-order sleep notification after wake (or vice versa).
    const uint32_t curS2 = __atomic_load_n(&tb376fc_s2idle_current_state, __ATOMIC_ACQUIRE);
    const bool isSleep = (curS2 == TB376FC_S2IDLE_STATE_DISPLAY_BLANKED ||
                          curS2 == TB376FC_S2IDLE_STATE_QUIESCED);
    bool notifySleep = false;
    bool notifyWake = false;

    if (isSleep) {
        if (__atomic_load_n(&gA1RingActive, __ATOMIC_ACQUIRE) == 0U) {
            __atomic_store_n(&gA1RingActive, 1U, __ATOMIC_RELEASE);
            notifySleep = true;
        }
        if (gA1EpssRow0.tier1_enabled != 0U &&
            curS2 == TB376FC_S2IDLE_STATE_QUIESCED &&
            gA1EpssRow0.dropped == 0U) {
            gA1EpssRow0.sleep_park_ticks++;
            __atomic_store_n(&gA1ParkTicksAct, 1U, __ATOMIC_RELEASE);
            if (gA1EpssRow0.sleep_park_ticks >= 2U) {
                a1EpssEnsureMappedLocked();
                uint32_t cpuEn[4] = { 0U, 0U, 0U, 0U };
                uint32_t cpuLut0[4] = { 0U, 0U, 0U, 0U };
                uint32_t cpuCur[4] = { 0U, 0U, 0U, 0U };
                for (uint32_t d = 0U; d < 4U; ++d) {
                    if (gA1EpssCpuVa[d] != 0U) {
                        cpuEn[d] = a1EpssRd32(gA1EpssCpuVa[d], TB376FC_EPSS_REG_ENABLE);
                        cpuLut0[d] = a1EpssRd32(gA1EpssCpuVa[d], TB376FC_EPSS_REG_LUT_BASE);
                        cpuCur[d] = a1EpssRd32(gA1EpssCpuVa[d], TB376FC_EPSS_REG_CPU_PERF_STATE);
                    }
                }
                uint32_t l3En = 0U, l3Lut0 = 0U, l3Cur = 0U;
                if (gA1EpssL3Va != 0U) {
                    l3En = a1EpssRd32(gA1EpssL3Va, TB376FC_EPSS_REG_ENABLE);
                    l3Lut0 = a1EpssRd32(gA1EpssL3Va, TB376FC_EPSS_REG_LUT_BASE);
                    l3Cur = a1EpssRd32(gA1EpssL3Va, TB376FC_EPSS_REG_L3_SHARED_PERF);
                }
                uint32_t cpuMask = 0U, l3Do = 0U;
                if (tb376fc_epss_row0_plan_drop(
                        &gA1EpssRow0, cpuEn, cpuLut0, cpuCur, l3En, l3Lut0, l3Cur,
                        &cpuMask, &l3Do) != 0) {
                    for (uint32_t d = 0U; d < 4U; ++d) {
                        if ((cpuMask & (1U << d)) != 0U && gA1EpssCpuVa[d] != 0U) {
                            a1EpssWr32(gA1EpssCpuVa[d], TB376FC_EPSS_REG_CPU_PERF_STATE,
                                       TB376FC_EPSS_SLEEP_TARGET_ROW);
                        }
                    }
                    if (l3Do != 0U && gA1EpssL3Va != 0U) {
                        a1EpssWr32(gA1EpssL3Va, TB376FC_EPSS_REG_L3_SHARED_PERF,
                                   TB376FC_EPSS_SLEEP_TARGET_ROW);
                    }
                    __atomic_store_n(&tb376fc_epss_row0_active, 1U, __ATOMIC_RELEASE);
                    __atomic_store_n(&tb376fc_epss_row0_drops, gA1EpssRow0.drop_count, __ATOMIC_RELEASE);
                    didDrop = true;
                    logDropMask = cpuMask;
                    logDropL3 = l3Do;
                    logDropCnt = gA1EpssRow0.drop_count;
                }
            }
        }
    } else {
        if (gA1EpssRow0.dropped != 0U) {
            uint32_t restRows[4] = { 0U, 0U, 0U, 0U };
            uint32_t cpuMask = 0U, l3Row = 0U, l3Do = 0U;
            if (tb376fc_epss_row0_plan_restore(
                    &gA1EpssRow0, restRows, &cpuMask, &l3Row, &l3Do) != 0) {
                for (uint32_t d = 0U; d < 4U; ++d) {
                    if ((cpuMask & (1U << d)) != 0U && gA1EpssCpuVa[d] != 0U) {
                        a1EpssWr32(gA1EpssCpuVa[d], TB376FC_EPSS_REG_CPU_PERF_STATE, restRows[d]);
                    }
                }
                if (l3Do != 0U && gA1EpssL3Va != 0U) {
                    a1EpssWr32(gA1EpssL3Va, TB376FC_EPSS_REG_L3_SHARED_PERF, l3Row);
                }
                __atomic_store_n(&tb376fc_epss_row0_active, 0U, __ATOMIC_RELEASE);
                __atomic_store_n(&tb376fc_epss_row0_restores, gA1EpssRow0.restore_count, __ATOMIC_RELEASE);
                didRestore = true;
                logRestMask = cpuMask;
                logRestL3 = l3Do;
                logRestCnt = gA1EpssRow0.restore_count;
            }
        }
        gA1EpssRow0.sleep_park_ticks = 0U;
        __atomic_store_n(&gA1ParkTicksAct, 0U, __ATOMIC_RELEASE);
        if (__atomic_load_n(&gA1RingActive, __ATOMIC_ACQUIRE) != 0U) {
            __atomic_store_n(&gA1RingActive, 0U, __ATOMIC_RELEASE);
            notifyWake = true;
        }
    }

    // Dispatch downstream sleep/wake hooks while holding syncLk so SmartBattery, Camera,
    // and VPU strictly observe transitions in serialized order.
    if (notifySleep) {
        tb376fc_pwr_ring_set_active(1U);
        tb376fc_vpu_notify_s2idle(curS2);
    } else if (notifyWake) {
        const bool callerWasAwake = (s2idleState != TB376FC_S2IDLE_STATE_DISPLAY_BLANKED &&
                                     s2idleState != TB376FC_S2IDLE_STATE_QUIESCED);
        uint32_t effWake = callerWasAwake ? wakeReason : 0U;
        if (effWake == 0U && tb376fc_hid2_consume_hall_wake_hint() != 0U) {
            effWake = TB376FC_A1_WAKE_REASON_HALL_COVER;
        }
        if (effWake == 0U) {
            effWake = TB376FC_A1_WAKE_REASON_POWER_KEY;
        }
        tb376fc_pwr_ring_note_wake(effWake);
        tb376fc_pwr_ring_set_active(0U);
        tb376fc_vpu_notify_s2idle(curS2);
    }
    IOLockUnlock(syncLk);

    if (didDrop) {
        IOLog("[tb376fc-epss-a1] row0 drop cpu=0x%x l3=%u n=%u\n",
              static_cast<unsigned>(logDropMask), static_cast<unsigned>(logDropL3),
              static_cast<unsigned>(logDropCnt));
    }
    if (didRestore) {
        IOLog("[tb376fc-epss-a1] row0 restore cpu=0x%x l3=%u n=%u\n",
              static_cast<unsigned>(logRestMask), static_cast<unsigned>(logRestL3),
              static_cast<unsigned>(logRestCnt));
    }
#endif
}

int tb376fc_epss_eval_governor_v2(
    Tb376fcSmoothGovState *st,
    const Tb376fcSmoothGovInput *in,
    Tb376fcSmoothGovOutput *out) {
    if (!st || !in || !out) return 0;
    if (resolveSmoothEnabled() == 0U) {
        return 0; // Runtime kill-switch tb376fc-smooth=0 -> fall back to baseline governor
    }
    const uint32_t s2State = __atomic_load_n(&tb376fc_s2idle_current_state, __ATOMIC_ACQUIRE);
    tb376fc_a1_s2idle_sync_power_state(s2State, 0U);
    tb376fc_epss_eval_governor_core(st, in, s2State, out);
    return 1;
}

uint32_t tb376fc_epss_tier_mhz(uint32_t tier, uint32_t domain) {
    if (resolveSmoothEnabled() == 0U) return 0U;
    if (tier >= TB376FC_SMOOTH_CPU_TIER_COUNT || domain >= 4U) return 0U;
    return kSmoothEpssTierMhz[tier][domain];
}

uint64_t tb376fc_epss_boot_turbo_limit_ns(void) {
    if (resolveSmoothEnabled() == 0U) return 0ULL;
    return TB376FC_SMOOTH_BOOT_TURBO_NS;
}

} // extern "C"
