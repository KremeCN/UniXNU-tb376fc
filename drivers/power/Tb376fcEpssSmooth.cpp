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

/* Weak PerfTrace fallbacks overridden by strong definitions in libtb376fc_common.a */
__attribute__((weak)) uint32_t tb376fcPerfTraceEnabled(void) {
    return 0U;
}
__attribute__((weak)) void tb376fcPerfTraceRecord(
    uint16_t type,
    uint32_t pid,
    uint16_t cpuFlags,
    uint32_t arg0,
    uint32_t arg1,
    uint64_t aux) {
    (void)type; (void)pid; (void)cpuFlags; (void)arg0; (void)arg1; (void)aux;
}

/* Weak XNU scheduler bridge fallbacks overridden by osfmk/arm64/machine_routines.c */
__attribute__((weak)) void tb376fc_sched_set_cpu_preference(
    uint64_t preferred_mask,
    uint64_t migration_mask) {
    (void)preferred_mask; (void)migration_mask;
}
__attribute__((weak)) void tb376fc_sched_sample_run_buckets(
    uint32_t *out_fg,
    uint32_t *out_in,
    uint32_t *out_df,
    uint32_t *out_bg_ut,
    uint32_t *out_total) {
    if (out_fg) *out_fg = 0U;
    if (out_in) *out_in = 0U;
    if (out_df) *out_df = 0U;
    if (out_bg_ut) *out_bg_ut = 0U;
    if (out_total) *out_total = 0U;
}
}

extern "C" {

volatile uint32_t tb376fc_smooth_enabled        = 1U;
volatile uint32_t tb376fc_smooth_eval_count     = 0U;
volatile uint32_t tb376fc_smooth_touch_boosts   = 0U;
volatile uint32_t tb376fc_smooth_idle_drops     = 0U;
volatile uint32_t tb376fc_smooth_thm_clamps     = 0U;
volatile uint32_t tb376fc_smooth_s2idle_parks   = 0U;
volatile int32_t  tb376fc_smooth_peak_deci_c    = 0;
volatile uint32_t tb376fc_epss_row0_drops       = 0U;
volatile uint32_t tb376fc_epss_row0_restores    = 0U;
volatile uint32_t tb376fc_epss_row0_active      = 0U;
volatile uint32_t tb376fc_epss_cpu_busy_floors  = 0U;
volatile uint32_t tb376fc_epss_touch_fast_ramps = 0U;
volatile uint32_t tb376fc_epss_pref_switches    = 0U;
volatile uint32_t tb376fc_epss_trace_events     = 0U;

} // extern "C"

namespace {

// SM8735P (TSMC N3E) thermal-sweet-spot EPSS target frequencies (MHz)
// [Idle, ThermalCap, ActiveEff, LaunchTurbo] x [dom0(A720-eff 0-1), dom1(A720-big 5-6), dom2(Prime X4 7), dom3(A720-big 2-4)]
// Silicon-calibrated for sustained 120 Hz + GPU OPP 10-11 thermal headroom (chassis ~35 C):
//   - t2 ActiveEff runs 5x A720-Big (dom1/dom3, dpc=121) at the cool 1824 MHz knee (row 11) while
//     clamping hot Prime X4 (dom2, dpc=295) down to 1478 MHz (row 7, -45% X4 power on tsens0 s1..3)
//     and Eff (dom0) to ~1075-1190 MHz -> keeps die cool (cap=0) and GPU OPP avg >= 9.7!
//   - t1 ThermalCap (75-81.9 C soft cap) steps 5x A720-Big symmetrically to 1401 MHz (row 7) and caps
//     avoided Prime X4 (dom2, dpc=295) down to its 480 MHz LUT floor (row 0) to bound post-boot
//     all-core saturation peak die well below 83 C while keeping (0x7C, 0x83) 5-Big placement through
//     81.9 C and (0x03, 0x80) Eff eviction strictly on the >=82 C hard rail.
//   - t3 LaunchTurbo (< 68 C cold boot / fg+in >= 3 burst) caps <= 2323 MHz Big / <= 2300 MHz Prime
//     so boot never spikes shared-die thermal peaks.
constexpr uint32_t kSmoothEpssTierMhz[TB376FC_SMOOTH_CPU_TIER_COUNT][4] = {
    {  700U,  800U,  500U,  800U }, // t0 Idle (>= 500ms or S2Idle): 614 / 787 / 480 / 787 MHz
    { 1050U, 1420U,  520U, 1420U }, // t1 ThermalCap (75..81.9 C): 979 / 1401 / 480 / 1401 MHz
    { 1200U, 1850U, 1550U, 1850U }, // t2 ActiveEff (120 Hz cool UI): ~1075-1190 / 1824 / 1478 / 1824 MHz
    { 1650U, 2350U, 2300U, 2350U }, // t3 LaunchTurbo (< 68 C burst): 1632 / 2323 / ~2169-2284 / 2323 MHz
};

constexpr int32_t kEpssWarmAppGraceMaxCpuDc = 775; // < 77.5 C CPU ceiling for bounded warm app-launch t2 grace
constexpr int32_t kEpssWarmAppGraceMaxGpuDc = 750; // < 75.0 C GPU ceiling for bounded warm app-launch t2 grace
constexpr int32_t kEpssPeakDieGuardCpuDc    = 780; // >= 78.0 C CPU -> unconditional t1 peak-die guard (Prime X4 480 MHz)
constexpr int32_t kEpssHardReliefOnCpuDc    = 825; // >= 82.5 C CPU -> step t1 -> t0 (614/787/480/787 MHz) for <85 C rail
constexpr int32_t kEpssHardReliefOffCpuDc   = 805; // <= 80.5 C CPU -> release hard relief back to t1 (-2.0 C hysteresis)

#ifndef TB376FC_RTC_HOST_TEST
volatile uint32_t gSmoothBootInit = 0U; // 0 = uninit, 1 = disabled, 2 = enabled
volatile uint32_t gA1EpssInit     = 0U; // 0 = uninit, 1 = initialized
IOLock           *gA1SyncLock     = nullptr;
uint32_t          gA1SyncLockInit = 0U; // 0 = uninit, 1 = allocating, 2 = ready
IOLock           *gEpssTierLock     = nullptr;
uint32_t          gEpssTierLockInit = 0U; // 0 = uninit, 1 = allocating, 2 = ready
volatile uint32_t gA1RingActive   = 0U;
volatile uint32_t gA1ParkTicksAct = 0U;
Tb376fcEpssRow0State gA1EpssRow0  = {};
Tb376fcEpssRespState gEpssRespSt  = {};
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

static IOLock *ensureEpssTierLock(void) {
    if (__atomic_load_n(&gEpssTierLockInit, __ATOMIC_ACQUIRE) == 2U) {
        return gEpssTierLock;
    }
    uint32_t expected = 0U;
    if (__atomic_compare_exchange_n(
            &gEpssTierLockInit, &expected, 1U, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        gEpssTierLock = IOLockAlloc();
        __atomic_store_n(&gEpssTierLockInit, (gEpssTierLock != nullptr) ? 2U : 0U, __ATOMIC_RELEASE);
        return gEpssTierLock;
    }
    while (__atomic_load_n(&gEpssTierLockInit, __ATOMIC_ACQUIRE) == 1U) {
        IOSleep(1U);
    }
    return gEpssTierLock;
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
static Tb376fcEpssRespState gHostRespSt = {};

void tb376fc_epss_smooth_set_host_enabled(uint32_t enabled) {
    __atomic_store_n(&tb376fc_smooth_enabled, enabled ? 1U : 0U, __ATOMIC_RELEASE);
}

void tb376fc_epss_smooth_reset_host_state(void) {
    gHostRespSt = {};
    __atomic_store_n(&tb376fc_smooth_eval_count, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_smooth_touch_boosts, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_smooth_idle_drops, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_smooth_thm_clamps, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_smooth_s2idle_parks, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_smooth_peak_deci_c, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_epss_cpu_busy_floors, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_epss_touch_fast_ramps, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_epss_pref_switches, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_epss_trace_events, 0U, __ATOMIC_RELEASE);
}
#endif

void tb376fc_epss_trace_freq_change(
    uint32_t cluster,
    uint32_t oppRow,
    uint32_t freqMhz,
    uint32_t prevFreqMhz,
    uint32_t reason,
    uint32_t rampLatUs) {
    if (tb376fcPerfTraceEnabled() == 0U) {
        return;
    }
    uint32_t cpuIdx = 0U;
    switch (cluster) {
        case 0U: cpuIdx = 0U; break; // dom0: CPU 0-1 (A720-eff)
        case 1U: cpuIdx = 5U; break; // dom1: CPU 5-6 (A720-big)
        case 2U: cpuIdx = 7U; break; // dom2: CPU 7   (Cortex-X4 prime)
        case 3U: cpuIdx = 2U; break; // dom3: CPU 2-4 (A720-big)
        default: cpuIdx = 0U; break; // 4: L3 shared
    }
    const uint16_t cpuFlags = static_cast<uint16_t>(
        (cpuIdx & 0xFu) | ((reason & 0xFFu) << 8U));
    const uint32_t arg0 = (cluster & 0xFFu) |
                          ((oppRow & 0xFFu) << 8U) |
                          ((reason & 0xFFFFu) << 16U);
    const uint64_t aux = (static_cast<uint64_t>(prevFreqMhz) << 32U) |
                         static_cast<uint64_t>(rampLatUs);
    tb376fcPerfTraceRecord(TB376FC_PERF_EVT_CPU_FREQ_CHANGE, 0U, cpuFlags, arg0, freqMhz, aux);
    __atomic_fetch_add(&tb376fc_epss_trace_events, 1U, __ATOMIC_RELAXED);
}

void tb376fc_epss_tier_lock(void) {
#ifndef TB376FC_RTC_HOST_TEST
    IOLock *lk = ensureEpssTierLock();
    if (lk != nullptr) {
        IOLockLock(lk);
    }
#endif
}

void tb376fc_epss_tier_unlock(void) {
#ifndef TB376FC_RTC_HOST_TEST
    IOLock *lk = __atomic_load_n(&gEpssTierLock, __ATOMIC_ACQUIRE);
    if (lk != nullptr) {
        IOLockUnlock(lk);
    }
#endif
}

uint32_t tb376fc_epss_compute_touch_fast_tier(
    uint32_t panelOn,
    uint32_t s2idleState,
    uint32_t activeContacts,
    bool     tsensValid,
    int32_t  tsensCpuDeciC,
    int32_t  tsensMaxDeciC,
    uint32_t packedThermalCapState) {
    const bool isSleep = (panelOn == 0U ||
                          s2idleState == TB376FC_S2IDLE_STATE_DISPLAY_BLANKED ||
                          s2idleState == TB376FC_S2IDLE_STATE_QUIESCED);
    if (isSleep || activeContacts == 0U) {
        return TB376FC_SMOOTH_CPU_TIER_IDLE;
    }

    const uint32_t top   = packedThermalCapState & 0xFFU;
    const uint32_t cTier = (packedThermalCapState >> 8U) & 0xFFU;
    const uint32_t gTier = (packedThermalCapState >> 16U) & 0xFFU;

    const int32_t cpuD = (tsensCpuDeciC > 0) ? tsensCpuDeciC : tsensMaxDeciC;
    const int32_t pkgD = (tsensMaxDeciC > 0) ? tsensMaxDeciC : cpuD;

    if (tsensValid && (cpuD >= kEpssHardReliefOnCpuDc ||
                       (cTier >= 2U && cpuD > kEpssHardReliefOffCpuDc))) {
        // Hard CPU peak-die relief (>= 82.5 C, or cooling through > 80.5 C under cpuSevere):
        // do NOT fast-ramp CPU back up to t1 on 120 Hz touch interrupts while DCVS holds t0!
        return TB376FC_SMOOTH_CPU_TIER_IDLE;
    }
    if (top >= 2U || cTier >= 1U || gTier >= 3U ||
        (tsensValid && (cpuD >= 750 || pkgD >= 790))) {
        return TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP;
    }
    // Default interactive touch fast-path ramps straight to ActiveEff (t2: 1824 MHz A720 Big,
    // 1478 MHz Prime X4) in <50 us without spiking shared-die wattage into t3 turbo on light scroll.
    return TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF;
}

Tb376fcEpssCpuPrefPlan tb376fc_epss_plan_cpu_preference(
    uint32_t s2idleState,
    uint32_t cpuTier,
    bool     warmAvoidPrime,
    bool     coolPrimeBurst,
    bool     thermalCapped,
    bool     cpuSevereThermal,
    bool     severeThermal) {
    Tb376fcEpssCpuPrefPlan plan = { 0ULL, 0ULL };
    const bool isSleep = (s2idleState == TB376FC_S2IDLE_STATE_DISPLAY_BLANKED ||
                          s2idleState == TB376FC_S2IDLE_STATE_QUIESCED);
    if (isSleep) {
        // S2Idle: always restore vanilla XNU placement (CPU 0-1 dpc=100, zero S2Idle core wakes).
        return plan;
    }
    if (severeThermal || cpuSevereThermal) {
        // Hard severe thermal (>= 82.0 C or >= 82.5 C hard t0 relief): steer wakeups onto cool dpc=100
        // Eff cores (CPU 0-1) and off hot Prime X4 (CPU 7) to strictly enforce the < 85 C safety envelope.
        plan.preferredMask = TB376FC_SM8735_CPU_MASK_EFF;
        plan.migrationMask = TB376FC_SM8735_CPU_MASK_PRIME_X4;
        return plan;
    }
    if (cpuTier == TB376FC_SMOOTH_CPU_TIER_IDLE) {
        // Cool awake idle: restore vanilla XNU placement (CPU 0-1 dpc=100).
        return plan;
    }
    if (warmAvoidPrime || thermalCapped || cpuTier <= TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP) {
        // Warm / soft thermal cap (68..82.9 C): keep UI distributed across 5x A720 Big cores (dpc=121,
        // 1401 MHz at t1 / 1824 MHz at t2) while actively steering wakeups & migrations off BOTH hot
        // Prime X4 (CPU 7, dpc=295) AND slow Eff cores (CPU 0-1, 979-1190 MHz). Under 5-core saturation
        // XNU falls back to idle_map via lsb_first (CPU 0, CPU 1, then CPU 7 last).
        plan.preferredMask = TB376FC_SM8735_CPU_MASK_PERF_A720;
        plan.migrationMask = TB376FC_SM8735_CPU_MASK_PRIME_X4 | TB376FC_SM8735_CPU_MASK_EFF;
        return plan;
    }
    if (coolPrimeBurst && cpuTier >= TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO) {
        // Cold launch burst (<62 C die): Tier 1 = CPU 7 (Prime X4), Tier 2 = CPU 2..6 (A720 Big), avoid CPU 0..1.
        plan.preferredMask = TB376FC_SM8735_CPU_MASK_PRIME_X4;
        plan.migrationMask = TB376FC_SM8735_CPU_MASK_EFF;
        return plan;
    }
    // Default cool active / interactive scrolling (thermal-budget-aware):
    // Tier 1 = CPU 2..6 (5x A720 Big, dpc=121, 1824 MHz t2), Tier 2 = CPU 7 (Prime X4 burst/overflow),
    // Tier 3 = CPU 0..1 (avoided so backboardd & UI threads stay off slow A720-eff without baking CPU 7!).
    plan.preferredMask = TB376FC_SM8735_CPU_MASK_PERF_A720;
    plan.migrationMask = TB376FC_SM8735_CPU_MASK_EFF;
    return plan;
}

void tb376fc_epss_eval_responsiveness_core(
    Tb376fcEpssRespState *st,
    const Tb376fcEpssRespInput *in,
    uint32_t baseCpuTier,
    uint32_t baseTgtOpp,
    uint32_t baseTgtBw,
    Tb376fcEpssRespOutput *out) {
    if (!st || !in || !out) return;

    uint32_t dtMs = 20U;
    if (st->lastTickNs != 0ULL && in->nowNs >= st->lastTickNs) {
        const uint64_t rawMs = (in->nowNs - st->lastTickNs) / 1000000ULL;
        dtMs = (rawMs > 500ULL) ? 500U : static_cast<uint32_t>(rawMs);
    }
    st->lastTickNs = in->nowNs;

    const int32_t cpuD = in->tsensValid
        ? ((in->tsensCpuDeciC > 0) ? in->tsensCpuDeciC : in->tsensMaxDeciC) : 0;
    const int32_t gpuD = in->tsensValid
        ? ((in->tsensGpuDeciC > 0) ? in->tsensGpuDeciC : in->tsensMaxDeciC) : 0;
    const int32_t pkgD = in->tsensValid
        ? ((in->tsensMaxDeciC > 0) ? in->tsensMaxDeciC : ((cpuD > gpuD) ? cpuD : gpuD)) : 0;

    // 1. Latched 1.5 C hysteresis on exact baseline OPP 11 (74/80 C) and OPP 10 (78/82 C) gates.
    //    Upper trip thresholds are NEVER tightened below baseline nor relaxed above baseline;
    //    only upward re-entry requires 1.5 C cooling margin (eliminates 0.1 C LSB bang-bang without
    //    prolonged GPU lock-down at OPP 8).
    if (in->tsensValid) {
        if (gpuD >= TB376FC_EPSS_OPP11_TRIP_GPU_DC || pkgD >= TB376FC_EPSS_OPP11_TRIP_PKG_DC) {
            st->opp11ThermalBlocked = true;
        } else if (gpuD <= (TB376FC_EPSS_OPP11_TRIP_GPU_DC - TB376FC_EPSS_OPP_HYST_MARGIN_DC) &&
                   pkgD <= (TB376FC_EPSS_OPP11_TRIP_PKG_DC - TB376FC_EPSS_OPP_HYST_MARGIN_DC)) {
            st->opp11ThermalBlocked = false;
        }

        if (gpuD >= TB376FC_EPSS_OPP10_TRIP_GPU_DC || pkgD >= TB376FC_EPSS_OPP10_TRIP_PKG_DC) {
            st->opp10ThermalBlocked = true;
        } else if (gpuD <= (TB376FC_EPSS_OPP10_TRIP_GPU_DC - TB376FC_EPSS_OPP_HYST_MARGIN_DC) &&
                   pkgD <= (TB376FC_EPSS_OPP10_TRIP_PKG_DC - TB376FC_EPSS_OPP_HYST_MARGIN_DC)) {
            st->opp10ThermalBlocked = false;
        }
    }

    const bool isSleep = (in->s2idleState == TB376FC_S2IDLE_STATE_DISPLAY_BLANKED ||
                          in->s2idleState == TB376FC_S2IDLE_STATE_QUIESCED);
    if (isSleep) {
        st->touchTailMs = 0U;
        st->cpuBusyHoldMs = 0U;
        st->fgBusyStreak = 0U;
        st->prevTouchActive = false;
        out->cpuTier = TB376FC_SMOOTH_CPU_TIER_IDLE;
        out->tgtOpp = baseTgtOpp;
        out->tgtBw = baseTgtBw;
        out->epssReason = TB376FC_EPSS_REASON_S2IDLE_PARK;
        out->cpuBusyActive = false;
        out->touchTailActive = false;
        out->opp11ThermalBlocked = st->opp11ThermalBlocked;
        out->opp10ThermalBlocked = st->opp10ThermalBlocked;
        out->cpuPref = tb376fc_epss_plan_cpu_preference(
            in->s2idleState, TB376FC_SMOOTH_CPU_TIER_IDLE,
            in->turboThermalBlocked, false,
            in->thermalCapped, in->cpuSevereThermal,
            in->severeThermal);
        return;
    }

    uint32_t cpuTier = baseCpuTier;
    uint32_t tgtOpp = baseTgtOpp;
    uint32_t tgtBw = baseTgtBw;

    // Shared-die thermal budget: reserve CPU t3 turbo strictly for heavy multi-thread bursts
    // (fg+in >= 3) or launch turbo AND strictly below 68.0 C die temperature so Adreno 825
    // retains full thermal headroom for OPP 10 (1100 MHz) and OPP 11 (1150 MHz).
    const bool dieWarmForTurbo = in->turboThermalBlocked ||
        (in->tsensValid && (cpuD >= TB376FC_EPSS_TURBO_ALLOW_DIE_DC ||
                            pkgD >= TB376FC_EPSS_TURBO_ALLOW_DIE_DC));
    const uint32_t fgIn = in->cpuLoad.fgRunnable + in->cpuLoad.inRunnable;
    const bool heavyFgBurst = (fgIn >= TB376FC_EPSS_FG_TURBO_MIN_THREADS);
    const bool allowCpuTurbo = !dieWarmForTurbo && (in->launchTurboActive || heavyFgBurst);

    // Trim steady light touch scrolling & >=68 C warm die from t3 -> t2 (1824 MHz A720 Big),
    // while preserving t3 for cold boot / launch turbo, heavy fg+in >= 3 bursts, and cool non-touch appExecBoost.
    if (cpuTier > TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF) {
        if (dieWarmForTurbo || (!allowCpuTurbo && in->touchActive)) {
            cpuTier = TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF;
        }
    }

    // 2. Interactive touch-tail hold (200 ms across finger lift -> tap dispatch / scroll decel):
    //    Holds ActiveEff (t2) so tap/flick follow-through never collapses to t0 IDLE without burning t3 watts.
    bool touchTailActive = false;
    if (in->touchActive) {
        st->touchTailMs = TB376FC_EPSS_TOUCH_TAIL_MS;
        st->prevTouchActive = true;
    } else if (st->touchTailMs > 0U) {
        touchTailActive = true;
        if (cpuTier < TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF) {
            cpuTier = TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF;
        }
        st->touchTailMs = (st->touchTailMs > dtMs) ? (st->touchTailMs - dtMs) : 0U;
        if (st->touchTailMs == 0U) {
            st->prevTouchActive = false;
        }
    } else {
        st->prevTouchActive = false;
    }

    // 3. CPU-busy responsiveness floor independent of GPU busy (prevents 614/787 MHz collapse
    //    during Safari JS, SwiftUI/UIKit layout, Settings navigation, or Maps decode).
    //    Defaults to ActiveEff (t2); unlocks LaunchTurbo (t3) ONLY on heavy multi-thread bursts
    //    (fg+in >= 3) while die < 68.0 C. Strictly CPU-only: NEVER raises GPU OPP/BW, ignores BG/UT!
    bool cpuBusyActive = false;
    bool liftedByCpuLoad = false;
    {
        const uint32_t otherRun = (in->cpuLoad.totalRunnable > 1U)
            ? (in->cpuLoad.totalRunnable - 1U) : 0U;
        const uint32_t nonBgOther = (otherRun > in->cpuLoad.bgUtRunnable)
            ? (otherRun - in->cpuLoad.bgUtRunnable) : 0U;

        const bool fgNow = (fgIn >= 1U);
        const bool dfMultiNow = (in->cpuLoad.dfRunnable >= TB376FC_EPSS_DF_BUSY_MIN_THREADS) ||
                                (nonBgOther >= TB376FC_EPSS_TOTAL_BUSY_MIN_OTHER);

        uint32_t busyFloor = TB376FC_SMOOTH_CPU_TIER_IDLE;
        if (fgNow) {
            if (st->fgBusyStreak < 100U) {
                st->fgBusyStreak++;
            }
            st->cpuBusyHoldMs = TB376FC_EPSS_CPU_BUSY_HOLD_MS;
            cpuBusyActive = true;
            busyFloor = (heavyFgBurst && !dieWarmForTurbo)
                ? static_cast<uint32_t>(TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO)
                : static_cast<uint32_t>(TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF);
        } else if (dfMultiNow) {
            st->fgBusyStreak = 0U;
            st->cpuBusyHoldMs = TB376FC_EPSS_CPU_BUSY_HOLD_MS;
            cpuBusyActive = true;
            busyFloor = TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF;
        } else {
            st->fgBusyStreak = 0U;
            if (st->cpuBusyHoldMs > 0U) {
                cpuBusyActive = true;
                busyFloor = TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF;
                st->cpuBusyHoldMs = (st->cpuBusyHoldMs > dtMs) ? (st->cpuBusyHoldMs - dtMs) : 0U;
            }
        }

        if (busyFloor > cpuTier) {
            cpuTier = busyFloor;
            liftedByCpuLoad = true;
        }
    }

    // 4. Unconditional thermal ceilings (applied LAST so no responsiveness lift can ever exceed safety bounds!)
    //    - Hard CPU peak-die relief (>= 82.5 C, clears <= 80.5 C via baseCpuTier == t0 handoff):
    //      steps 5x A720-Big 1401 -> 787 MHz & 2x Eff 979 -> 614 MHz (t0, Prime X4 stays 480 MHz)
    //      to arrest post-boot all-core saturation spikes well below the 85.0 C safety rail without
    //      ever triggering during steady-state (< 82.5 C) workloads.
    //    - Peak-die guard (>= 78.0 C CPU): unconditionally clamps CPU <= ThermalCap (t1, pinning
    //      Prime X4 dom2 to its 480 MHz floor) and steers wakeups off Prime X4 even during boot tail.
    //    - Bounded warm app-launch t2 grace: preserves ActiveEff (t2, NEVER t3) ONLY when the base
    //      governor explicitly passed t2 across soft thermalCapped during the first <= 1500 ms of
    //      appExecBoost AND GPU is idle with CPU < 77.5 C and GPU < 75.0 C.
    const bool cpuPeakDieGuard = in->tsensValid && (cpuD >= kEpssPeakDieGuardCpuDc);
    const bool cpuHardThermalRelief = in->tsensValid && (
        (cpuD >= kEpssHardReliefOnCpuDc) ||
        (baseCpuTier == TB376FC_SMOOTH_CPU_TIER_IDLE &&
         (in->cpuSevereThermal || in->thermalCapped) &&
         cpuD > kEpssHardReliefOffCpuDc));
    const bool warmAppExecGrace =
        (baseCpuTier == TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF) &&
        in->thermalCapped &&
        !in->severeThermal &&
        !in->cpuSevereThermal &&
        !cpuPeakDieGuard &&
        !cpuHardThermalRelief &&
        !in->gpuBusy &&
        in->tsensValid &&
        (cpuD < kEpssWarmAppGraceMaxCpuDc) &&
        (gpuD < kEpssWarmAppGraceMaxGpuDc);

    bool thermallyClamped = false;
    if (in->severeThermal) {
        const uint32_t maxCpu = cpuHardThermalRelief
            ? static_cast<uint32_t>(TB376FC_SMOOTH_CPU_TIER_IDLE)
            : static_cast<uint32_t>(TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP);
        if (cpuTier > maxCpu) {
            cpuTier = maxCpu;
            thermallyClamped = true;
        }
        if (tgtOpp > 3U) { tgtOpp = 3U; thermallyClamped = true; }
        if (tgtBw > 6U)  { tgtBw  = 6U; }
    } else {
        if (cpuHardThermalRelief) {
            if (cpuTier > TB376FC_SMOOTH_CPU_TIER_IDLE) {
                cpuTier = TB376FC_SMOOTH_CPU_TIER_IDLE;
                thermallyClamped = true;
            }
        } else if ((in->thermalCapped || in->cpuSevereThermal || cpuPeakDieGuard) &&
                   cpuTier > TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP) {
            if (warmAppExecGrace) {
                if (cpuTier > TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF) {
                    cpuTier = TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF;
                    thermallyClamped = true;
                }
            } else {
                cpuTier = TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP;
                thermallyClamped = true;
            }
        } else if (in->turboThermalBlocked && cpuTier > TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF) {
            cpuTier = TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF;
            thermallyClamped = true;
        }
        if (st->opp10ThermalBlocked && tgtOpp > 8U) {
            tgtOpp = 8U;
            if (tgtBw > 11U) tgtBw = 11U;
            thermallyClamped = true;
        } else if (st->opp11ThermalBlocked && tgtOpp > 10U) {
            tgtOpp = 10U;
            thermallyClamped = true;
        }
    }

    if (liftedByCpuLoad && !thermallyClamped) {
        __atomic_fetch_add(&tb376fc_epss_cpu_busy_floors, 1U, __ATOMIC_RELAXED);
    }

    // 5. Classify transition reason for PerfTrace CPU_FREQ_CHANGE
    uint32_t reason = TB376FC_EPSS_REASON_GPU_ACTIVE;
    if (warmAppExecGrace) {
        reason = TB376FC_EPSS_REASON_LAUNCH_TURBO;
    } else if (thermallyClamped || in->severeThermal || in->thermalCapped ||
               in->cpuSevereThermal || cpuPeakDieGuard || cpuHardThermalRelief) {
        reason = TB376FC_EPSS_REASON_THERMAL_CLAMP;
    } else if (cpuTier == TB376FC_SMOOTH_CPU_TIER_IDLE) {
        reason = TB376FC_EPSS_REASON_IDLE_DROP;
    } else if (in->touchActive || touchTailActive) {
        reason = TB376FC_EPSS_REASON_TOUCH_BOOST;
    } else if (in->launchTurboActive) {
        reason = TB376FC_EPSS_REASON_LAUNCH_TURBO;
    } else if (cpuBusyActive && !in->gpuBusy && in->recentGpuUs == 0U) {
        reason = TB376FC_EPSS_REASON_CPU_BUSY;
    }

    const bool coolPrimeBurst = in->launchTurboActive &&
        (cpuTier >= TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO) &&
        !dieWarmForTurbo &&
        !cpuPeakDieGuard &&
        !cpuHardThermalRelief &&
        (!in->tsensValid || (cpuD < TB376FC_EPSS_PRIME_COOL_DIE_DC &&
                             pkgD < TB376FC_EPSS_PRIME_COOL_DIE_DC));

    out->cpuTier = cpuTier;
    out->tgtOpp = tgtOpp;
    out->tgtBw = tgtBw;
    out->epssReason = reason;
    out->cpuBusyActive = cpuBusyActive;
    out->touchTailActive = touchTailActive;
    out->opp11ThermalBlocked = st->opp11ThermalBlocked;
    out->opp10ThermalBlocked = st->opp10ThermalBlocked;
    // Gate Eff-core eviction (preferredMask=0x03) strictly to the true hard CPU safety rail (>= 82.0 C)
    // or active >= 82.5 C hard relief cool-down so soft 79 C cpuSevereThermal (cleared at 76.5 C) and
    // GPU-only severeThermal retain symmetric 5x A720-Big placement (0x7C, migrationMask=0x83).
    const bool hardCpuThermal = in->tsensValid &&
        (cpuD >= TB376FC_EPSS_HARD_CPU_THERMAL_DC || cpuHardThermalRelief);
    out->cpuPref = tb376fc_epss_plan_cpu_preference(
        in->s2idleState, cpuTier,
        dieWarmForTurbo || cpuPeakDieGuard, coolPrimeBurst,
        in->thermalCapped || in->cpuSevereThermal || in->severeThermal || cpuPeakDieGuard,
        hardCpuThermal,
        false);
}

void tb376fc_epss_apply_responsiveness_hooks(
    uint64_t  nowNs,
    uint32_t  s2idleState,
    bool      touchActive,
    bool      gpuBusy,
    uint32_t  recentGpuUs,
    bool      launchTurboActive,
    bool      tsensValid,
    int32_t   tsensCpuDeciC,
    int32_t   tsensGpuDeciC,
    int32_t   tsensMaxDeciC,
    bool      turboThermalBlocked,
    bool      thermalCapped,
    bool      cpuSevereThermal,
    bool      severeThermal,
    uint32_t *ioCpuTier,
    uint32_t *ioTgtOpp,
    uint32_t *ioTgtBw,
    uint32_t *outReason) {
    if (!ioCpuTier || !ioTgtOpp || !ioTgtBw) return;
    if (resolveSmoothEnabled() == 0U) {
        if (outReason) *outReason = TB376FC_EPSS_REASON_NONE;
        return;
    }

    Tb376fcEpssRespState *st = nullptr;
#ifdef TB376FC_RTC_HOST_TEST
    st = &gHostRespSt;
#else
    st = &gEpssRespSt;
#endif

    Tb376fcEpssRespInput in = {};
    in.nowNs = nowNs;
    in.s2idleState = s2idleState;
    in.touchActive = touchActive;
    in.gpuBusy = gpuBusy;
    in.recentGpuUs = recentGpuUs;
    in.launchTurboActive = launchTurboActive;
    in.tsensValid = tsensValid;
    in.tsensCpuDeciC = tsensCpuDeciC;
    in.tsensGpuDeciC = tsensGpuDeciC;
    in.tsensMaxDeciC = tsensMaxDeciC;
    in.turboThermalBlocked = turboThermalBlocked;
    in.thermalCapped = thermalCapped;
    in.cpuSevereThermal = cpuSevereThermal;
    in.severeThermal = severeThermal;

    if (s2idleState != TB376FC_S2IDLE_STATE_DISPLAY_BLANKED &&
        s2idleState != TB376FC_S2IDLE_STATE_QUIESCED) {
        tb376fc_sched_sample_run_buckets(
            &in.cpuLoad.fgRunnable,
            &in.cpuLoad.inRunnable,
            &in.cpuLoad.dfRunnable,
            &in.cpuLoad.bgUtRunnable,
            &in.cpuLoad.totalRunnable);
    }

    Tb376fcEpssRespOutput out = {};
    tb376fc_epss_eval_responsiveness_core(st, &in, *ioCpuTier, *ioTgtOpp, *ioTgtBw, &out);

    *ioCpuTier = out.cpuTier;
    *ioTgtOpp = out.tgtOpp;
    *ioTgtBw = out.tgtBw;
    if (outReason) {
        *outReason = out.epssReason;
    }

    if (out.cpuPref.preferredMask != st->lastPreferredMask ||
        out.cpuPref.migrationMask != st->lastMigrationMask) {
        st->lastPreferredMask = out.cpuPref.preferredMask;
        st->lastMigrationMask = out.cpuPref.migrationMask;
        tb376fc_sched_set_cpu_preference(out.cpuPref.preferredMask, out.cpuPref.migrationMask);
        __atomic_fetch_add(&tb376fc_epss_pref_switches, 1U, __ATOMIC_RELAXED);
    }
}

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
            cpuTier = in->launchTurboActive ? turboTier
                                            : static_cast<uint32_t>(TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF);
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
            cpuTier = in->launchTurboActive ? turboTier
                                            : static_cast<uint32_t>(TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF);
            tgtOpp = 3U;
            tgtBw  = 6U;
        } else {
            // Brief inter-frame gap (< 250ms): keep compositor smooth without overshoot
            cpuTier = in->launchTurboActive ? turboTier
                                            : static_cast<uint32_t>(TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF);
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
                            const uint32_t row0Mhz = ((cpuLut0[d] & 0xffU) * 192U) / 10U;
                            tb376fc_epss_trace_freq_change(
                                d, TB376FC_EPSS_SLEEP_TARGET_ROW, row0Mhz, 0U,
                                TB376FC_EPSS_REASON_S2IDLE_PARK, 0U);
                        }
                    }
                    if (l3Do != 0U && gA1EpssL3Va != 0U) {
                        a1EpssWr32(gA1EpssL3Va, TB376FC_EPSS_REG_L3_SHARED_PERF,
                                   TB376FC_EPSS_SLEEP_TARGET_ROW);
                        const uint32_t l3Row0Mhz = ((l3Lut0 & 0xffU) * 192U) / 10U;
                        tb376fc_epss_trace_freq_change(
                            4U, TB376FC_EPSS_SLEEP_TARGET_ROW, l3Row0Mhz, 0U,
                            TB376FC_EPSS_REASON_S2IDLE_PARK, 0U);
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
                        const uint32_t lutEntry = a1EpssRd32(
                            gA1EpssCpuVa[d], TB376FC_EPSS_REG_LUT_BASE + 4U * restRows[d]);
                        const uint32_t restMhz = ((lutEntry & 0xffU) * 192U) / 10U;
                        tb376fc_epss_trace_freq_change(
                            d, restRows[d], restMhz, 0U,
                            TB376FC_EPSS_REASON_S2IDLE_RESTORE, 0U);
                    }
                }
                if (l3Do != 0U && gA1EpssL3Va != 0U) {
                    a1EpssWr32(gA1EpssL3Va, TB376FC_EPSS_REG_L3_SHARED_PERF, l3Row);
                    const uint32_t l3LutEntry = a1EpssRd32(
                        gA1EpssL3Va, TB376FC_EPSS_REG_LUT_BASE + 4U * l3Row);
                    const uint32_t l3RestMhz = ((l3LutEntry & 0xffU) * 192U) / 10U;
                    tb376fc_epss_trace_freq_change(
                        4U, l3Row, l3RestMhz, 0U,
                        TB376FC_EPSS_REASON_S2IDLE_RESTORE, 0U);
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
