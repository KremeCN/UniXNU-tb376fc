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

/* Observable Stage 2B telemetry counters */
extern volatile uint32_t tb376fc_smooth_enabled;
extern volatile uint32_t tb376fc_smooth_eval_count;
extern volatile uint32_t tb376fc_smooth_touch_boosts;
extern volatile uint32_t tb376fc_smooth_idle_drops;
extern volatile uint32_t tb376fc_smooth_thm_clamps;
extern volatile uint32_t tb376fc_smooth_s2idle_parks;
extern volatile int32_t  tb376fc_smooth_peak_deci_c;

/* Pure-core evaluator (takes explicit s2idleState for deterministic host unit testing) */
void tb376fc_epss_eval_governor_core(
    Tb376fcSmoothGovState *st,
    const Tb376fcSmoothGovInput *in,
    uint32_t s2idleState,
    Tb376fcSmoothGovOutput *out);

/* Kernel C-ABI hooks invoked by Tb376fcAdreno825Core.cpp (returns 1 if handled, 0 if disabled) */
int      tb376fc_epss_eval_governor_v2(
    Tb376fcSmoothGovState *st,
    const Tb376fcSmoothGovInput *in,
    Tb376fcSmoothGovOutput *out);
uint32_t tb376fc_epss_tier_mhz(uint32_t tier, uint32_t domain);
uint64_t tb376fc_epss_boot_turbo_limit_ns(void);

#ifdef TB376FC_RTC_HOST_TEST
void     tb376fc_epss_smooth_set_host_enabled(uint32_t enabled);
#endif

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_EPSS_SMOOTH_H */
