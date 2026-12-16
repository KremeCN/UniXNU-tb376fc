/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735 / TUNAP)
 * Stage 2B — EPSS CPU + Adreno 825 DCVS Interactive Boost & Proactive <75C Thermal Guard
 *
 * Strictly freestanding C11 / C++17 compatible, -mgeneral-regs-only (0 FP/SIMD),
 * zero WC-unsafe builtins (write-combining safe), zero __mod_init_func.
 *
 * ABI Contract:
 *   Tb376fcSmoothGovInput, Tb376fcSmoothGovState, and Tb376fcSmoothGovOutput are
 *   guaranteed layout-identical to A825GovInput, A825GovState, and A825GovOutput
 *   in Tb376fcAdreno825Internal.h (verified by compile-time static_assert in host tests).
 *
 * Integration with libtb376fc_gpu_kmd.a (zero MMIO race, single owner):
 *   Tb376fcAdreno825Core.cpp invokes these C-ABI hooks via __attribute__((weak))
 *   fallbacks so KMD links cleanly with standalone power/backlight archives.
 *   Runtime kill-switch: boot-arg `tb376fc-smooth=0` returns 0 so KMD falls back to baseline governor policy.
 */

#ifndef TB376FC_EPSS_SMOOTH_H
#define TB376FC_EPSS_SMOOTH_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* CPU EPSS tiers (must match A825CpuTier in Tb376fcAdreno825Internal.h) */
enum {
    TB376FC_SMOOTH_CPU_TIER_IDLE        = 0U,
    TB376FC_SMOOTH_CPU_TIER_THERMAL_CAP = 1U,
    TB376FC_SMOOTH_CPU_TIER_ACTIVE_EFF  = 2U,
    TB376FC_SMOOTH_CPU_TIER_LAUNCH_TURBO = 3U,
    TB376FC_SMOOTH_CPU_TIER_COUNT       = 4U
};

/* Layout-identical to A825GovInput */
typedef struct Tb376fcSmoothGovInput {
    uint64_t nowNs;
    bool     touchActive;
    bool     gpuBusy;
    uint32_t recentGpuUs;
    bool     launchTurboActive;
    bool     tsensValid;
    int32_t  tsensMaxDeciC;
    int32_t  tsensCpuDeciC;
    int32_t  tsensGpuDeciC;
    uint32_t idleOppFloor;
    uint32_t idleBwFloor;
} Tb376fcSmoothGovInput;

/* Layout-identical to A825GovState */
typedef struct Tb376fcSmoothGovState {
    uint64_t lastTickNs;
    uint32_t idleMs;
    uint32_t heavyHoldMs;
    uint32_t curOpp;
    uint32_t curBw;
    bool     turboThermalBlocked;
    bool     thermalCapped;
    bool     gpuThermalCapped;
    bool     severeThermal;
} Tb376fcSmoothGovState;

/* Layout-identical to A825GovOutput */
typedef struct Tb376fcSmoothGovOutput {
    uint32_t tgtOpp;
    uint32_t tgtBw;
    uint32_t cpuTier;
    bool     turboThermalBlocked;
    bool     thermalCapped;
    bool     gpuThermalCapped;
    bool     severeThermal;
} Tb376fcSmoothGovOutput;

/* Stage 2B thermal guard thresholds (deci-Celsius, calibrated from on-device silicon telemetry) */
#define TB376FC_SMOOTH_TURBO_BLOCK_CPU_DC    620   /* 62.0 C CPU -> step t3 -> t2 */
#define TB376FC_SMOOTH_TURBO_BLOCK_PKG_DC    640   /* 64.0 C pkg -> step t3 -> t2 */
#define TB376FC_SMOOTH_TURBO_CLEAR_CPU_DC    560   /* 56.0 C CPU hysteresis clear */
#define TB376FC_SMOOTH_TURBO_CLEAR_PKG_DC    580   /* 58.0 C pkg hysteresis clear */

#define TB376FC_SMOOTH_CPU_CAP_ON_DC         680   /* 68.0 C CPU -> cap <= t1 (ThermalCap) */
#define TB376FC_SMOOTH_CPU_CAP_OFF_DC        620   /* 62.0 C CPU hysteresis clear */

#define TB376FC_SMOOTH_GPU_OPP11_CEIL_DC     630   /* 63.0 C GPU max for OPP 11 (1150 MHz) */
#define TB376FC_SMOOTH_GPU_OPP11_PKG_CEIL_DC 650   /* 65.0 C pkg max for OPP 11 */
#define TB376FC_SMOOTH_GPU_OPP10_CEIL_DC     660   /* 66.0 C GPU max for OPP 10 (1100 MHz) */
#define TB376FC_SMOOTH_GPU_OPP10_PKG_CEIL_DC 680   /* 68.0 C pkg max for OPP 10 */

#define TB376FC_SMOOTH_GPU_CAP_ON_DC         700   /* 70.0 C GPU -> cap <= OPP 5 (688 MHz, BW 7) */
#define TB376FC_SMOOTH_GPU_CAP_OFF_DC        640   /* 64.0 C GPU hysteresis clear */

#define TB376FC_SMOOTH_SEVERE_ON_DC          725   /* 72.5 C pkg -> cap GPU <= OPP 3, CPU <= t1 (<75C guarantee!) */
#define TB376FC_SMOOTH_SEVERE_OFF_DC         670   /* 67.0 C pkg hysteresis clear */

/* Timing constants (ms) */
#define TB376FC_SMOOTH_HEAVY_HOLD_MS         400U  /* Reduced from 1200ms -> cuts idle heat tail */
#define TB376FC_SMOOTH_STEPDOWN_HOLD_MS      200U  /* Gradual 1-tier step-down hold */
#define TB376FC_SMOOTH_IDLE_TRANS_MS         250U  /* Drop to OPP 3 (510 MHz) after 250ms idle */
#define TB376FC_SMOOTH_IDLE_COOL_MS          500U  /* Drop to OPP 1 (264 MHz) + CPU t0 after 500ms idle */
#define TB376FC_SMOOTH_BOOT_TURBO_NS         UINT64_C(225000000000) /* 225s mach_time (~180s wall@24MHz); KMD auto-clamps +4s once flips>=100 */

/* OPP 11/10 smooth hysteresis thresholds (deci-Celsius; matches balanced KMD thermal ladder) */
#define TB376FC_EPSS_OPP11_TRIP_GPU_DC       690   /* 69.0 C GPU max for OPP 11 */
#define TB376FC_EPSS_OPP11_TRIP_PKG_DC       750   /* 75.0 C pkg max for OPP 11 */
#define TB376FC_EPSS_OPP10_TRIP_GPU_DC       730   /* 73.0 C GPU max for OPP 10 */
#define TB376FC_EPSS_OPP10_TRIP_PKG_DC       770   /* 77.0 C pkg max for OPP 10 */
#define TB376FC_EPSS_OPP_HYST_MARGIN_DC      15    /* 1.5 C clear margin below trip: eliminates 0.1 C LSB bang-bang without starving GPU */

/* Thermal-budget-aware interactive & CPU-busy-with-GPU-idle responsiveness constants */
#define TB376FC_EPSS_TURBO_ALLOW_DIE_DC      650   /* 65.0 C die ceiling for CPU t3 turbo (cooler daily chassis + GPU headroom) */
#define TB376FC_EPSS_PRIME_COOL_DIE_DC       600   /* 60.0 C max die temp for transient launch-burst Prime X4 preference */
#define TB376FC_EPSS_TOUCH_TAIL_MS           200U  /* Hold CPU ActiveEff (t2) across tap/lift -> layout/decel handoff */
#define TB376FC_EPSS_CPU_BUSY_HOLD_MS        160U  /* Hold CPU ActiveEff (t2) across short JS/UI inter-task gaps */
#define TB376FC_EPSS_FG_TURBO_MIN_THREADS    3U    /* Heavy multi-thread FG+IN burst required to unlock CPU t3 turbo */
#define TB376FC_EPSS_DF_BUSY_MIN_THREADS     2U    /* Multi-threaded Default QoS threshold for ActiveEff floor */
#define TB376FC_EPSS_TOTAL_BUSY_MIN_OTHER    3U    /* Non-self runnable threads threshold for ActiveEff floor */

/* SM8735P 8-core bitmasks (CPU 0-1: dom0 A720-eff, CPU 2-4: dom3 A720-big, CPU 5-6: dom1 A720-big, CPU 7: dom2 Prime X4) */
#define TB376FC_SM8735_CPU_MASK_EFF          UINT64_C(0x03) /* CPU 0, 1 */
#define TB376FC_SM8735_CPU_MASK_PERF_A720    UINT64_C(0x7C) /* CPU 2, 3, 4, 5, 6 */
#define TB376FC_SM8735_CPU_MASK_PRIME_X4     UINT64_C(0x80) /* CPU 7 */
#define TB376FC_SM8735_CPU_MASK_ALL_FAST     UINT64_C(0xFC) /* CPU 2..7 */

/* PerfTrace event type & reason codes for CPU_FREQ_CHANGE */
#define TB376FC_PERF_EVT_CPU_FREQ_CHANGE     UINT16_C(14)

enum {
    TB376FC_EPSS_REASON_NONE           = 0U,
    TB376FC_EPSS_REASON_INIT           = 1U,
    TB376FC_EPSS_REASON_TOUCH_BOOST    = 2U,
    TB376FC_EPSS_REASON_CPU_BUSY       = 3U,
    TB376FC_EPSS_REASON_GPU_ACTIVE     = 4U,
    TB376FC_EPSS_REASON_LAUNCH_TURBO   = 5U,
    TB376FC_EPSS_REASON_THERMAL_CLAMP  = 6U,
    TB376FC_EPSS_REASON_IDLE_DROP      = 7U,
    TB376FC_EPSS_REASON_S2IDLE_PARK    = 8U,
    TB376FC_EPSS_REASON_S2IDLE_RESTORE = 9U,
    TB376FC_EPSS_REASON_BOOT_LIFT      = 10U
};

/* XNU live run-queue bucket sample (read via tb376fc_sched_sample_run_buckets) */
typedef struct Tb376fcEpssCpuLoadSample {
    uint32_t fgRunnable;    /* TH_BUCKET_SHARE_FG (UI/backboardd/SpringBoard/foreground apps) */
    uint32_t inRunnable;    /* TH_BUCKET_SHARE_IN (user-initiated tasks) */
    uint32_t dfRunnable;    /* TH_BUCKET_SHARE_DF (default QoS workers) */
    uint32_t bgUtRunnable;  /* TH_BUCKET_SHARE_UT + TH_BUCKET_SHARE_BG (excluded from boost) */
    uint32_t totalRunnable; /* TH_BUCKET_RUN (includes calling DCVS kernel thread -> subtract 1) */
} Tb376fcEpssCpuLoadSample;

/* Heterogeneous CPU preference decision for XNU choose_processor() */
typedef struct Tb376fcEpssCpuPrefPlan {
    uint64_t preferredMask;
    uint64_t migrationMask;
} Tb376fcEpssCpuPrefPlan;

/* Persistent state for responsiveness overlay (CPU-busy floor, touch-tail, OPP 11/10 hysteresis) */
typedef struct Tb376fcEpssRespState {
    uint64_t lastTickNs;
    uint32_t touchTailMs;
    uint32_t cpuBusyHoldMs;
    uint32_t fgBusyStreak;
    bool     prevTouchActive;
    bool     opp11ThermalBlocked;
    bool     opp10ThermalBlocked;
    uint64_t lastPreferredMask;
    uint64_t lastMigrationMask;
} Tb376fcEpssRespState;

/* Inputs to the pure responsiveness evaluator */
typedef struct Tb376fcEpssRespInput {
    uint64_t nowNs;
    uint32_t s2idleState;
    bool     touchActive;
    bool     gpuBusy;
    uint32_t recentGpuUs;
    bool     launchTurboActive;
    bool     tsensValid;
    int32_t  tsensCpuDeciC;
    int32_t  tsensGpuDeciC;
    int32_t  tsensMaxDeciC;
    bool     turboThermalBlocked;
    bool     thermalCapped;
    bool     cpuSevereThermal;
    bool     severeThermal;
    Tb376fcEpssCpuLoadSample cpuLoad;
} Tb376fcEpssRespInput;

/* Outputs from the pure responsiveness evaluator */
typedef struct Tb376fcEpssRespOutput {
    uint32_t cpuTier;
    uint32_t tgtOpp;
    uint32_t tgtBw;
    uint32_t epssReason;
    bool     cpuBusyActive;
    bool     touchTailActive;
    bool     opp11ThermalBlocked;
    bool     opp10ThermalBlocked;
    Tb376fcEpssCpuPrefPlan cpuPref;
} Tb376fcEpssRespOutput;

/* Observable EPSS telemetry counters */
extern volatile uint32_t tb376fc_smooth_enabled;
extern volatile uint32_t tb376fc_smooth_eval_count;
extern volatile uint32_t tb376fc_smooth_touch_boosts;
extern volatile uint32_t tb376fc_smooth_idle_drops;
extern volatile uint32_t tb376fc_smooth_thm_clamps;
extern volatile uint32_t tb376fc_smooth_s2idle_parks;
extern volatile int32_t  tb376fc_smooth_peak_deci_c;
extern volatile uint32_t tb376fc_epss_cpu_busy_floors;
extern volatile uint32_t tb376fc_epss_touch_fast_ramps;
extern volatile uint32_t tb376fc_epss_pref_switches;
extern volatile uint32_t tb376fc_epss_trace_events;

/* Pure-core evaluator (takes explicit s2idleState for deterministic host unit testing) */
void tb376fc_epss_eval_governor_core(
    Tb376fcSmoothGovState *st,
    const Tb376fcSmoothGovInput *in,
    uint32_t s2idleState,
    Tb376fcSmoothGovOutput *out);

/* Pure-core touch fast-path tier calculator (strictly S2Idle-safe & thermally bounded) */
uint32_t tb376fc_epss_compute_touch_fast_tier(
    uint32_t panelOn,
    uint32_t s2idleState,
    uint32_t activeContacts,
    bool     tsensValid,
    int32_t  tsensCpuDeciC,
    int32_t  tsensMaxDeciC,
    uint32_t packedThermalCapState);

/* Hard CPU die thermal rail (deci-C) above which wakeups are steered to cool Eff cores (0x03). */
#define TB376FC_EPSS_HARD_CPU_THERMAL_DC        820

/* Pure-core SM8735P thermal-budget-aware heterogeneous CPU preference planner */
Tb376fcEpssCpuPrefPlan tb376fc_epss_plan_cpu_preference(
    uint32_t s2idleState,
    uint32_t cpuTier,
    bool     warmAvoidPrime,
    bool     coolPrimeBurst,
    bool     thermalCapped,
    bool     cpuSevereThermal,
    bool     severeThermal);

/* Pure-core responsiveness overlay: CPU-busy floor, touch-tail hold, OPP 11/10 hysteresis & core pref */
void tb376fc_epss_eval_responsiveness_core(
    Tb376fcEpssRespState *st,
    const Tb376fcEpssRespInput *in,
    uint32_t baseCpuTier,
    uint32_t baseTgtOpp,
    uint32_t baseTgtBw,
    Tb376fcEpssRespOutput *out);

/* Kernel C-ABI hooks invoked by Tb376fcAdreno825{Core,Service}.cpp (returns 1 if handled, 0 if disabled) */
int      tb376fc_epss_eval_governor_v2(
    Tb376fcSmoothGovState *st,
    const Tb376fcSmoothGovInput *in,
    Tb376fcSmoothGovOutput *out);
uint32_t tb376fc_epss_tier_mhz(uint32_t tier, uint32_t domain);
uint64_t tb376fc_epss_boot_turbo_limit_ns(void);
void     tb376fc_a1_s2idle_sync_power_state(uint32_t s2idleState, uint32_t wakeReason);

/* Kernel C-ABI responsiveness overlay, MMIO tier lock & PerfTrace emitter */
void     tb376fc_epss_apply_responsiveness_hooks(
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
    uint32_t *outReason);
void     tb376fc_epss_tier_lock(void);
void     tb376fc_epss_tier_unlock(void);
void     tb376fc_epss_trace_freq_change(
    uint32_t cluster,
    uint32_t oppRow,
    uint32_t freqMhz,
    uint32_t prevFreqMhz,
    uint32_t reason,
    uint32_t rampLatUs);
void     tb376fc_epss_notify_touch_boost(uint32_t activeContacts);

#ifdef TB376FC_RTC_HOST_TEST
void     tb376fc_epss_smooth_set_host_enabled(uint32_t enabled);
void     tb376fc_epss_smooth_reset_host_state(void);
#endif

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_EPSS_SMOOTH_H */
