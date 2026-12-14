/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735 / TUNAP)
 * Deterministic Touch Performance Benchmark Gesture Engine
 *
 * Strictly freestanding ISO C11 (-pedantic) + C++17 compatible:
 *   - Zero floating-point / SIMD instructions (-mgeneral-regs-only safe)
 *   - Zero dynamic allocations or static mutable state
 *   - Zero screenshots, zero network traffic, zero audio triggers
 *   - Shared identically by arm64e XNU Tb376fcNovatekTouchService and
 *     host ASan+UBSan unit tests.
 *
 * Coordinate space:
 *   Upright landscape panel pixels [0..vpW-1] x [0..vpH-1] (default 3504x2190),
 *   matching Tb376fcNovatekTouchService::emitHidReportEx() before display-rotation
 *   and 0..10000 HID logical mapping.
 *
 * CMD_SWIPE (0x86) Performance Benchmark Profiles:
 *   profile=5  : Full deterministic 5-scenario suite (Scenarios 1..5 in order;
 *                opens Settings via Dock[0] before Scenario 5 outside timing
 *                markers and returns Home after Scenario 5).
 *   profile=6  : Pure-surface 5-scenario suite (Scenarios 1..5 with zero app
 *                launches).
 *   profile=10 : Scenario 1 (HOME_SWIPE)       ~15s continuous left/right swipes
 *   profile=11 : Scenario 2 (CONTROL_CENTER)   ~10s top-right blur pull + scrub
 *   profile=12 : Scenario 3 (TODAY_VIEW)       ~10s Today View open + widget scroll
 *   profile=13 : Scenario 4 (MULTITASK_SWITCH) ~10s App Switcher drag-hold + scrub
 *   profile=14 : Scenario 5 (VERTICAL_SCROLL)  ~15s continuous vertical list scroll
 *   profile=15 : Scenario 6 (PINCH_PAN)        ~12s 2-finger pinch zoom + pan
 */
#ifndef TB376FC_BENCH_GESTURES_H
#define TB376FC_BENCH_GESTURES_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * Profile IDs (CMD_SWIPE 0x86 1-byte payload; 1..4 remain legacy/verify)
 * ============================================================================ */
#define TB376FC_BENCH_PROFILE_FULL_SUITE        UINT32_C(5)
#define TB376FC_BENCH_PROFILE_PURE_SUITE        UINT32_C(6)
#define TB376FC_BENCH_PROFILE_HOME_SWIPE        UINT32_C(10)
#define TB376FC_BENCH_PROFILE_CONTROL_CENTER    UINT32_C(11)
#define TB376FC_BENCH_PROFILE_TODAY_VIEW        UINT32_C(12)
#define TB376FC_BENCH_PROFILE_MULTITASK_SWITCH  UINT32_C(13)
#define TB376FC_BENCH_PROFILE_VERTICAL_SCROLL   UINT32_C(14)
#define TB376FC_BENCH_PROFILE_PINCH_PAN         UINT32_C(15)

/* ============================================================================
 * Canonical Scenario IDs (emitted in SCENARIO_MARKER arg0)
 * ============================================================================ */
#define TB376FC_BENCH_SCENARIO_NONE             UINT32_C(0)
#define TB376FC_BENCH_SCENARIO_HOME_SWIPE       UINT32_C(1)
#define TB376FC_BENCH_SCENARIO_CONTROL_CENTER   UINT32_C(2)
#define TB376FC_BENCH_SCENARIO_TODAY_VIEW       UINT32_C(3)
#define TB376FC_BENCH_SCENARIO_MULTITASK_SWITCH UINT32_C(4)
#define TB376FC_BENCH_SCENARIO_VERTICAL_SCROLL  UINT32_C(5)
#define TB376FC_BENCH_SCENARIO_PINCH_PAN        UINT32_C(6)
#define TB376FC_BENCH_SCENARIO_MAX              UINT32_C(6)

/* ============================================================================
 * Perf Trace Event ABI Constants (matches Tb376fcPerfTrace.h)
 * ============================================================================ */
#define TB376FC_BENCH_PERF_EVT_TOUCH_REPORT     UINT16_C(1)
#define TB376FC_BENCH_PERF_EVT_SCENARIO_MARKER  UINT16_C(16)
#define TB376FC_BENCH_MARKER_INSTANT            UINT32_C(0)
#define TB376FC_BENCH_MARKER_START              UINT32_C(1)
#define TB376FC_BENCH_MARKER_END                UINT32_C(2)
#define TB376FC_BENCH_MARKER_PHASE              UINT32_C(3)

/* Phase Sub-Marker IDs (packed in SCENARIO_MARKER aux[7:0] when arg1 == PHASE) */
#define TB376FC_BENCH_PHASE_NONE                UINT8_C(0)
#define TB376FC_BENCH_PHASE_DOWN                UINT8_C(1)
#define TB376FC_BENCH_PHASE_DRAG                UINT8_C(2)
#define TB376FC_BENCH_PHASE_CONSTANT_HOLD       UINT8_C(3)
#define TB376FC_BENCH_PHASE_RELEASE             UINT8_C(4)
#define TB376FC_BENCH_PHASE_INERTIA             UINT8_C(5)
#define TB376FC_BENCH_PHASE_TRANSITION          UINT8_C(6)
#define TB376FC_BENCH_PHASE_IDLE                UINT8_C(7)

/* Scenario-scoped Substep IDs (packed in SCENARIO_MARKER aux[15:8]) */
#define TB376FC_BENCH_SUBSTEP_NONE              UINT8_C(0)
/* Scenario 1 (HOME_SWIPE) */
#define TB376FC_BENCH_SUBSTEP_HOME_LIVE_OSC     UINT8_C(1)
#define TB376FC_BENCH_SUBSTEP_HOME_FLIP_LEFT    UINT8_C(2)
#define TB376FC_BENCH_SUBSTEP_HOME_FLIP_RIGHT   UINT8_C(3)
/* Scenario 2 (CONTROL_CENTER) */
#define TB376FC_BENCH_SUBSTEP_CC_OPEN_DRAG      UINT8_C(1)
#define TB376FC_BENCH_SUBSTEP_CC_LIVE_SCRUB     UINT8_C(2)
#define TB376FC_BENCH_SUBSTEP_CC_DISMISS        UINT8_C(3)
/* Scenario 3 (TODAY_VIEW) */
#define TB376FC_BENCH_SUBSTEP_TODAY_OPEN        UINT8_C(1)
#define TB376FC_BENCH_SUBSTEP_TODAY_SCRUB       UINT8_C(2)
#define TB376FC_BENCH_SUBSTEP_TODAY_FLICK_UP    UINT8_C(3)
#define TB376FC_BENCH_SUBSTEP_TODAY_FLICK_DOWN  UINT8_C(4)
#define TB376FC_BENCH_SUBSTEP_TODAY_RETURN_LEFT UINT8_C(5)
/* Scenario 4 (MULTITASK_SWITCH) */
#define TB376FC_BENCH_SUBSTEP_MT_ASCENT         UINT8_C(1)
#define TB376FC_BENCH_SUBSTEP_MT_EASE_OUT       UINT8_C(2)
#define TB376FC_BENCH_SUBSTEP_MT_HOLD           UINT8_C(3)
#define TB376FC_BENCH_SUBSTEP_MT_SCRUB          UINT8_C(4)
#define TB376FC_BENCH_SUBSTEP_MT_DISMISS_TAP    UINT8_C(5)
#define TB376FC_BENCH_SUBSTEP_MT_DISMISS_SWIPE  UINT8_C(6)
/* Scenario 5 (VERTICAL_SCROLL) */
#define TB376FC_BENCH_SUBSTEP_VSCROLL_OSC_UP    UINT8_C(1)
#define TB376FC_BENCH_SUBSTEP_VSCROLL_OSC_DOWN  UINT8_C(2)
#define TB376FC_BENCH_SUBSTEP_VSCROLL_FLICK_UP  UINT8_C(3)
#define TB376FC_BENCH_SUBSTEP_VSCROLL_FLICK_DOWN UINT8_C(4)
/* Scenario 6 (PINCH_PAN) */
#define TB376FC_BENCH_SUBSTEP_PINCH_ZOOM        UINT8_C(1)
#define TB376FC_BENCH_SUBSTEP_PAN_2F            UINT8_C(2)
#define TB376FC_BENCH_SUBSTEP_PAN_1F_DIAMOND    UINT8_C(3)
/* Unscoped suite transitions (scenarioId == 0) */
#define TB376FC_BENCH_SUBSTEP_SUITE_SETTLE      UINT8_C(1)
#define TB376FC_BENCH_SUBSTEP_SUITE_HOME_RETURN UINT8_C(2)
#define TB376FC_BENCH_SUBSTEP_SUITE_SETTINGS_TAP UINT8_C(3)

/* Phase flags (packed in SCENARIO_MARKER aux[63:48]) */
#define TB376FC_BENCH_PHASE_FLAG_EDGE_SWIPE     UINT16_C(0x0001)
#define TB376FC_BENCH_PHASE_FLAG_DIR_NEG        UINT16_C(0x0002)

/* Deterministic 64-bit FNV-1a coordinate digest constants */
#define TB376FC_BENCH_DIGEST_INIT               UINT64_C(0xCBF29CE484222325)
#define TB376FC_BENCH_DIGEST_PRIME              UINT64_C(0x00000100000001B3)

/* ============================================================================
 * Touch Event Status & Panel Geometry Defaults
 * ============================================================================ */
#define TB376FC_BENCH_TOUCH_ENTER               UINT8_C(1)
#define TB376FC_BENCH_TOUCH_MOVE                UINT8_C(2)
#define TB376FC_BENCH_TOUCH_RELEASE             UINT8_C(3)

#define TB376FC_BENCH_DEFAULT_VP_W              UINT32_C(3504)
#define TB376FC_BENCH_DEFAULT_VP_H              UINT32_C(2190)
#define TB376FC_BENCH_DPU_SCALE_MODE1_W         UINT32_C(2560)
#define TB376FC_BENCH_DPU_SCALE_MODE1_H         UINT32_C(1600)
#define TB376FC_BENCH_DPU_SCALE_MODE2_W         UINT32_C(2880)
#define TB376FC_BENCH_DPU_SCALE_MODE2_H         UINT32_C(1800)
#define TB376FC_BENCH_STEP_MS                   UINT32_C(8)
#define TB376FC_BENCH_STEP_120HZ_US             UINT32_C(8333)
#define TB376FC_BENCH_INTER_SCENARIO_SETTLE_MS  UINT32_C(600)
#define TB376FC_BENCH_HOME_RETURN_SETTLE_MS     UINT32_C(650)
#define TB376FC_BENCH_SETTINGS_OPEN_SETTLE_MS   UINT32_C(1600)
#define TB376FC_BENCH_SETTINGS_CLOSE_SETTLE_MS  UINT32_C(850)

/* Measured iPadOS @2x fixed point-space Dock[0] (Settings) icon geometry on the
 * 8-item Dock (Settings, Safari, Files, Notes, Photos, Calculator | Downloads,
 * App Library; icon 136x136 px = 68x68 pt, stride 175 px = 87.5 pt):
 *   - 3504x2190 logical: box x=[1052..1187], y=[1999..2134], center (1119.5, 2066.5)
 *   - 2880x1800 logical: box x=[ 740.. 875], y=[1609..1744], center ( 807.5, 1676.5)
 *   - 2560x1600 logical: box x=[ 580.. 715], y=[1409..1544], center ( 647.5, 1476.5)
 * Anchored at (dispW/2 - 632, dispH - 124) in logical @2x pixels (0.5 px error,
 * >=67 px margin on all 4 sides), then mapped to touch viewport (vpW, vpH). */
#define TB376FC_BENCH_DOCK_SETTINGS_DX_FROM_MID_PX INT32_C(632)
#define TB376FC_BENCH_DOCK_SETTINGS_DY_FROM_BOT_PX INT32_C(124)
#define TB376FC_BENCH_DOCK_SETTINGS_X              INT32_C(1120)
#define TB376FC_BENCH_DOCK_SETTINGS_Y              INT32_C(2066)
/* Landscape Settings left root sidebar (~14% of viewport width; always scrollable) */
#define TB376FC_BENCH_SETTINGS_SIDEBAR_X_PCT    UINT32_C(14)

typedef struct Tb376fcBenchContact {
    uint8_t slot;
    uint8_t trackingId;
    uint8_t status;
    uint8_t tipDown;
    uint16_t x;
    uint16_t y;
} Tb376fcBenchContact;

typedef struct Tb376fcBenchPacer {
    uint64_t nextDeadlineTicks;
    uint64_t stepTicks;
    uint32_t stepMs;
    uint32_t stepUs;
    uint32_t resyncCount;
    uint32_t lateStepCount;
    uint8_t active;
} Tb376fcBenchPacer;

typedef struct Tb376fcBenchOps {
    void *ctx;
    uint32_t vpW;
    uint32_t vpH;
    void (*emitFrame)(
        void *ctx,
        const Tb376fcBenchContact *contacts,
        uint8_t count,
        uint8_t edgeSwipe);
    void (*sleepMs)(void *ctx, uint32_t ms);
    int (*shouldStop)(void *ctx);
    void (*emitMarker)(void *ctx, uint32_t scenarioId, uint32_t action, uint64_t aux);
    /* Optional absolute-deadline pacing hooks (e.g. mach_absolute_time /
     * nanoseconds_to_absolutetime / clock_delay_until on XNU). When all three
     * are non-NULL, active gesture steps pace at exact deadline cadence
     * (8333 us = 120.00 Hz for stepMs == 8) without cumulative coalescing drift. */
    uint64_t (*nowTicks)(void *ctx);
    uint64_t (*usToTicks)(void *ctx, uint32_t us);
    void (*delayUntil)(void *ctx, uint64_t deadlineTicks);
    /* Optional logical display resolution (e.g. 2880x1800 or 2560x1600 when
     * DPU QSEED4 scaler is active while physical touch viewport vpW x vpH stays
     * 3504x2190). When 0 or <1000, defaults to vpW x vpH. */
    uint32_t dispW;
    uint32_t dispH;
} Tb376fcBenchOps;

typedef struct Tb376fcBenchRunStats {
    uint32_t profile;
    uint32_t scenariosRun;
    uint32_t framesEmitted;
    uint32_t multiTouchFrames;
    uint32_t edgeSwipeFrames;
    uint32_t markersEmitted;
    uint32_t phaseMarkersEmitted;
    uint32_t simulatedMs;
    uint32_t pacedSteps;
    uint32_t pacerResyncs;
    uint32_t pacerLateSteps;
    uint32_t aborted;
    int32_t dockSettingsX;
    int32_t dockSettingsY;
    uint64_t coordDigest;
    uint64_t scenarioCoordDigest;
} Tb376fcBenchRunStats;

typedef struct Tb376fcBenchRuntime {
    const Tb376fcBenchOps *ops;
    Tb376fcBenchRunStats *stats;
    uint32_t vpW;
    uint32_t vpH;
    uint32_t dispW;
    uint32_t dispH;
    uint32_t profileId;
    uint32_t currentScenarioId;
    uint8_t nextTid;
    uint8_t inScenario;
    uint32_t scenarioStartMs;
} Tb376fcBenchRuntime;

/* ============================================================================
 * Pure Metadata & Encoding Helpers
 * ============================================================================ */
static inline int tb376fcBenchIsSupportedProfile(uint32_t profile) {
    if (profile == TB376FC_BENCH_PROFILE_FULL_SUITE ||
        profile == TB376FC_BENCH_PROFILE_PURE_SUITE ||
        (profile >= TB376FC_BENCH_PROFILE_HOME_SWIPE &&
         profile <= TB376FC_BENCH_PROFILE_PINCH_PAN)) {
        return 1;
    }
    return 0;
}

static inline uint32_t tb376fcBenchProfileToScenario(uint32_t profile) {
    switch (profile) {
        case TB376FC_BENCH_PROFILE_HOME_SWIPE:
            return TB376FC_BENCH_SCENARIO_HOME_SWIPE;
        case TB376FC_BENCH_PROFILE_CONTROL_CENTER:
            return TB376FC_BENCH_SCENARIO_CONTROL_CENTER;
        case TB376FC_BENCH_PROFILE_TODAY_VIEW:
            return TB376FC_BENCH_SCENARIO_TODAY_VIEW;
        case TB376FC_BENCH_PROFILE_MULTITASK_SWITCH:
            return TB376FC_BENCH_SCENARIO_MULTITASK_SWITCH;
        case TB376FC_BENCH_PROFILE_VERTICAL_SCROLL:
            return TB376FC_BENCH_SCENARIO_VERTICAL_SCROLL;
        case TB376FC_BENCH_PROFILE_PINCH_PAN:
            return TB376FC_BENCH_SCENARIO_PINCH_PAN;
        default:
            return TB376FC_BENCH_SCENARIO_NONE;
    }
}

static inline const char *tb376fcBenchScenarioName(uint32_t scenarioId) {
    switch (scenarioId) {
        case TB376FC_BENCH_SCENARIO_HOME_SWIPE:
            return "HOME_SWIPE";
        case TB376FC_BENCH_SCENARIO_CONTROL_CENTER:
            return "CONTROL_CENTER";
        case TB376FC_BENCH_SCENARIO_TODAY_VIEW:
            return "TODAY_VIEW";
        case TB376FC_BENCH_SCENARIO_MULTITASK_SWITCH:
            return "MULTITASK_SWITCH";
        case TB376FC_BENCH_SCENARIO_VERTICAL_SCROLL:
            return "VERTICAL_SCROLL";
        case TB376FC_BENCH_SCENARIO_PINCH_PAN:
            return "PINCH_PAN";
        default:
            return "UNKNOWN";
    }
}

static inline uint32_t tb376fcBenchScenarioNominalMs(uint32_t scenarioId) {
    switch (scenarioId) {
        case TB376FC_BENCH_SCENARIO_HOME_SWIPE:
            return UINT32_C(14816);
        case TB376FC_BENCH_SCENARIO_CONTROL_CENTER:
            return UINT32_C(9752);
        case TB376FC_BENCH_SCENARIO_TODAY_VIEW:
            return UINT32_C(10000);
        case TB376FC_BENCH_SCENARIO_MULTITASK_SWITCH:
            return UINT32_C(10185);
        case TB376FC_BENCH_SCENARIO_VERTICAL_SCROLL:
            return UINT32_C(15008);
        case TB376FC_BENCH_SCENARIO_PINCH_PAN:
            return UINT32_C(11832);
        default:
            return UINT32_C(0);
    }
}

static inline uint32_t tb376fcBenchPackTouchArg0(uint16_t x, uint16_t y) {
    return (((uint32_t)x) << 16U) | ((uint32_t)y);
}

static inline uint32_t tb376fcBenchPackTouchArg1(
    uint8_t contactCount,
    uint8_t activeCount,
    uint8_t firstStatus,
    uint8_t edgeSwipe) {
    return (((uint32_t)contactCount) << 24U) |
           (((uint32_t)activeCount) << 16U) |
           (((uint32_t)firstStatus) << 8U) |
           ((uint32_t)(edgeSwipe ? 1U : 0U));
}

static inline uint16_t tb376fcBenchClampCoord(int32_t v, uint32_t limit) {
    if (limit == 0U) {
        return UINT16_C(0);
    }
    if (v < 0) {
        return UINT16_C(0);
    }
    if ((uint32_t)v >= limit) {
        return (uint16_t)(limit - 1U);
    }
    return (uint16_t)v;
}

static inline int32_t tb376fcBenchLerp(int32_t a, int32_t b, uint32_t step, uint32_t totalSteps) {
    if (totalSteps == 0U || step >= totalSteps) {
        return b;
    }
    return a + (int32_t)(((int64_t)(b - a) * (int64_t)step) / (int64_t)totalSteps);
}

static inline uint64_t tb376fcBenchPackPhaseAux(
    uint8_t phaseId,
    uint8_t substep,
    uint16_t repIndex,
    uint16_t profileId,
    uint16_t flags) {
    return (uint64_t)phaseId |
           ((uint64_t)substep << 8U) |
           ((uint64_t)repIndex << 16U) |
           ((uint64_t)profileId << 32U) |
           ((uint64_t)flags << 48U);
}

static inline uint8_t tb376fcBenchPhaseFromAux(uint64_t aux) {
    return (uint8_t)(aux & UINT64_C(0xFF));
}

static inline uint8_t tb376fcBenchSubstepFromAux(uint64_t aux) {
    return (uint8_t)((aux >> 8U) & UINT64_C(0xFF));
}

static inline uint16_t tb376fcBenchRepFromAux(uint64_t aux) {
    return (uint16_t)((aux >> 16U) & UINT64_C(0xFFFF));
}

static inline uint16_t tb376fcBenchProfileFromAux(uint64_t aux) {
    return (uint16_t)((aux >> 32U) & UINT64_C(0xFFFF));
}

static inline uint16_t tb376fcBenchFlagsFromAux(uint64_t aux) {
    return (uint16_t)((aux >> 48U) & UINT64_C(0xFFFF));
}

static inline const char *tb376fcBenchPhaseName(uint8_t phaseId) {
    switch (phaseId) {
        case TB376FC_BENCH_PHASE_DOWN:
            return "DOWN";
        case TB376FC_BENCH_PHASE_DRAG:
            return "DRAG";
        case TB376FC_BENCH_PHASE_CONSTANT_HOLD:
            return "CONSTANT_HOLD";
        case TB376FC_BENCH_PHASE_RELEASE:
            return "RELEASE";
        case TB376FC_BENCH_PHASE_INERTIA:
            return "INERTIA";
        case TB376FC_BENCH_PHASE_TRANSITION:
            return "TRANSITION";
        case TB376FC_BENCH_PHASE_IDLE:
            return "IDLE";
        default:
            return "NONE";
    }
}

static inline uint64_t tb376fcBenchDigestUpdateU32(uint64_t h, uint32_t v) {
    uint32_t i = 0U;
    for (i = 0U; i < 4U; ++i) {
        h ^= (uint64_t)((v >> (i * 8U)) & UINT32_C(0xFF));
        h *= TB376FC_BENCH_DIGEST_PRIME;
    }
    return h;
}

/* Resolve logical display resolution from boot-args (mirrors NativeLegacyDisplay
 * tb376fc-dpu-scale + dpu-scanout=2 + relocReady logic; benchmark-only). */
static inline void tb376fcBenchResolveLogicalDisplayDims(
    uint32_t dpuScaleArg,
    uint32_t dpuScanoutArg,
    uint32_t relocReady,
    uint32_t fallbackW,
    uint32_t fallbackH,
    uint32_t *outW,
    uint32_t *outH) {
    uint32_t w = (fallbackW >= 1000U) ? fallbackW : TB376FC_BENCH_DEFAULT_VP_W;
    uint32_t h = (fallbackH >= 1000U) ? fallbackH : TB376FC_BENCH_DEFAULT_VP_H;
    if (relocReady != 0U && dpuScanoutArg == 2U) {
        if (dpuScaleArg == 1U) {
            w = TB376FC_BENCH_DPU_SCALE_MODE1_W;
            h = TB376FC_BENCH_DPU_SCALE_MODE1_H;
        } else if (dpuScaleArg == 2U) {
            w = TB376FC_BENCH_DPU_SCALE_MODE2_W;
            h = TB376FC_BENCH_DPU_SCALE_MODE2_H;
        }
    }
    if (outW) {
        *outW = w;
    }
    if (outH) {
        *outH = h;
    }
}

/* Compute Settings (Dock[0]) icon center in logical @2x display pixels. */
static inline void tb376fcBenchComputeDockSettingsLogical(
    uint32_t dispW,
    uint32_t dispH,
    int32_t *outLogicalX,
    int32_t *outLogicalY) {
    const uint32_t effW = (dispW >= 1000U) ? dispW : TB376FC_BENCH_DEFAULT_VP_W;
    const uint32_t effH = (dispH >= 1000U) ? dispH : TB376FC_BENCH_DEFAULT_VP_H;
    const int32_t rawX = (int32_t)(effW / 2U) - TB376FC_BENCH_DOCK_SETTINGS_DX_FROM_MID_PX;
    const int32_t rawY = (int32_t)effH - TB376FC_BENCH_DOCK_SETTINGS_DY_FROM_BOT_PX;
    if (outLogicalX) {
        *outLogicalX = (int32_t)tb376fcBenchClampCoord(rawX, effW);
    }
    if (outLogicalY) {
        *outLogicalY = (int32_t)tb376fcBenchClampCoord(rawY, effH);
    }
}

/* Compute Settings (Dock[0]) touch target in touch-viewport (vpW x vpH) pixels
 * for an active logical display of (dispW x dispH). When dispW/dispH are 0,
 * assumes disp == vp. Never modifies real touch transforms. */
static inline void tb376fcBenchComputeDockSettingsTouch(
    uint32_t dispW,
    uint32_t dispH,
    uint32_t vpW,
    uint32_t vpH,
    int32_t *outTouchX,
    int32_t *outTouchY) {
    const uint32_t effVpW = (vpW >= 1000U) ? vpW : TB376FC_BENCH_DEFAULT_VP_W;
    const uint32_t effVpH = (vpH >= 1000U) ? vpH : TB376FC_BENCH_DEFAULT_VP_H;
    const uint32_t effDispW = (dispW >= 1000U) ? dispW : effVpW;
    const uint32_t effDispH = (dispH >= 1000U) ? dispH : effVpH;
    int32_t lx = 0;
    int32_t ly = 0;
    int32_t tx = 0;
    int32_t ty = 0;
    tb376fcBenchComputeDockSettingsLogical(effDispW, effDispH, &lx, &ly);
    if (effDispW == effVpW && effDispH == effVpH) {
        tx = lx;
        ty = ly;
    } else {
        tx = (int32_t)((((int64_t)lx * (int64_t)effVpW) + (int64_t)(effDispW / 2U)) /
                       (int64_t)effDispW);
        ty = (int32_t)((((int64_t)ly * (int64_t)effVpH) + (int64_t)(effDispH / 2U)) /
                       (int64_t)effDispH);
    }
    if (outTouchX) {
        *outTouchX = (int32_t)tb376fcBenchClampCoord(tx, effVpW);
    }
    if (outTouchY) {
        *outTouchY = (int32_t)tb376fcBenchClampCoord(ty, effVpH);
    }
}

/* ============================================================================
 * Deadline-Tracked Gesture Step Pacer (120.00 Hz = 8333 us for stepMs == 8)
 * ============================================================================ */
static inline uint32_t tb376fcBenchStepMsToUs(uint32_t stepMs) {
    if (stepMs == TB376FC_BENCH_STEP_MS) {
        return TB376FC_BENCH_STEP_120HZ_US;
    }
    return stepMs * UINT32_C(1000);
}

static inline void tb376fcBenchPacerStart(
    Tb376fcBenchPacer *pacer,
    uint64_t nowTicks,
    uint64_t stepTicks,
    uint32_t stepMs,
    uint32_t stepUs) {
    if (!pacer) {
        return;
    }
    pacer->nextDeadlineTicks = nowTicks;
    pacer->stepTicks = stepTicks;
    pacer->stepMs = stepMs;
    pacer->stepUs = stepUs;
    pacer->resyncCount = 0U;
    pacer->lateStepCount = 0U;
    pacer->active = (stepTicks != 0ULL) ? UINT8_C(1) : UINT8_C(0);
}

/* Advance deadline by one step. Resyncs nextDeadlineTicks = nowTicks if we
 * fell more than 2 steps behind schedule. Returns 1 if deadline > nowTicks
 * (caller should invoke clock_delay_until(*outDeadlineTicks)), else 0. */
static inline int tb376fcBenchPacerNextDeadline(
    Tb376fcBenchPacer *pacer,
    uint64_t nowTicks,
    uint64_t *outDeadlineTicks) {
    uint64_t twoSteps = 0ULL;
    uint64_t target = 0ULL;
    if (!pacer || pacer->active == 0U || pacer->stepTicks == 0ULL) {
        if (outDeadlineTicks) {
            *outDeadlineTicks = nowTicks;
        }
        return 0;
    }
    twoSteps = (pacer->stepTicks <= (UINT64_MAX / UINT64_C(2)))
                   ? (pacer->stepTicks * UINT64_C(2))
                   : UINT64_MAX;
    if (nowTicks > pacer->nextDeadlineTicks &&
        (nowTicks - pacer->nextDeadlineTicks) > twoSteps) {
        pacer->nextDeadlineTicks = nowTicks;
        pacer->resyncCount += 1U;
    }
    target = (pacer->nextDeadlineTicks <= (UINT64_MAX - pacer->stepTicks))
                 ? (pacer->nextDeadlineTicks + pacer->stepTicks)
                 : UINT64_MAX;
    pacer->nextDeadlineTicks = target;
    if (outDeadlineTicks) {
        *outDeadlineTicks = target;
    }
    if (nowTicks >= target) {
        pacer->lateStepCount += 1U;
        return 0;
    }
    return 1;
}

/* ============================================================================
 * Internal Gesture Primitives (always pair ENTER -> MOVE -> RELEASE cleanly)
 * ============================================================================ */
static inline int tb376fcBenchCheckStop(Tb376fcBenchRuntime *rt) {
    if (!rt || !rt->ops) {
        return 1;
    }
    if (rt->ops->shouldStop && rt->ops->shouldStop(rt->ops->ctx) != 0) {
        if (rt->stats) {
            rt->stats->aborted = 1U;
        }
        return 1;
    }
    return 0;
}

static inline void tb376fcBenchSleep(Tb376fcBenchRuntime *rt, uint32_t totalMs) {
    uint32_t rem = totalMs;
    if (!rt || !rt->ops) {
        return;
    }
    while (rem > 0U && !tb376fcBenchCheckStop(rt)) {
        const uint32_t chunk = (rem > 100U) ? 100U : rem;
        if (rt->ops->sleepMs) {
            rt->ops->sleepMs(rt->ops->ctx, chunk);
        }
        if (rt->stats) {
            rt->stats->simulatedMs += chunk;
        }
        rem -= chunk;
    }
}

static inline void tb376fcBenchPacerBegin(
    Tb376fcBenchRuntime *rt,
    Tb376fcBenchPacer *pacer,
    uint32_t stepMs) {
    const uint32_t stepUs = tb376fcBenchStepMsToUs(stepMs);
    if (!pacer) {
        return;
    }
    if (rt && rt->ops && rt->ops->nowTicks && rt->ops->usToTicks && rt->ops->delayUntil) {
        const uint64_t now = rt->ops->nowTicks(rt->ops->ctx);
        const uint64_t stepTicks = rt->ops->usToTicks(rt->ops->ctx, stepUs);
        tb376fcBenchPacerStart(pacer, now, stepTicks, stepMs, stepUs);
    } else {
        tb376fcBenchPacerStart(pacer, UINT64_C(0), UINT64_C(0), stepMs, stepUs);
    }
}

static inline void tb376fcBenchPacerWait(Tb376fcBenchRuntime *rt, Tb376fcBenchPacer *pacer) {
    if (!rt || !rt->ops || !pacer || tb376fcBenchCheckStop(rt)) {
        return;
    }
    if (pacer->active != 0U && rt->ops->nowTicks && rt->ops->delayUntil) {
        const uint32_t prevResync = pacer->resyncCount;
        const uint32_t prevLate = pacer->lateStepCount;
        uint64_t dl = UINT64_C(0);
        const uint64_t now = rt->ops->nowTicks(rt->ops->ctx);
        if (tb376fcBenchPacerNextDeadline(pacer, now, &dl) != 0) {
            rt->ops->delayUntil(rt->ops->ctx, dl);
        }
        if (rt->stats) {
            rt->stats->simulatedMs += pacer->stepMs;
            rt->stats->pacedSteps += 1U;
            if (pacer->resyncCount > prevResync) {
                rt->stats->pacerResyncs += (pacer->resyncCount - prevResync);
            }
            if (pacer->lateStepCount > prevLate) {
                rt->stats->pacerLateSteps += (pacer->lateStepCount - prevLate);
            }
        }
    } else {
        tb376fcBenchSleep(rt, pacer->stepMs);
    }
}

static inline uint8_t tb376fcBenchAllocTid(Tb376fcBenchRuntime *rt) {
    const uint8_t tid = rt->nextTid;
    rt->nextTid = (rt->nextTid >= 9U) ? UINT8_C(1) : (uint8_t)(rt->nextTid + 1U);
    return tid;
}

static inline void tb376fcBenchEmitMarker(
    Tb376fcBenchRuntime *rt,
    uint32_t scenarioId,
    uint32_t action,
    uint64_t aux) {
    if (!rt || !rt->ops) {
        return;
    }
    if (rt->ops->emitMarker) {
        rt->ops->emitMarker(rt->ops->ctx, scenarioId, action, aux);
    }
    if (rt->stats) {
        rt->stats->markersEmitted += 1U;
    }
}

static inline void tb376fcBenchEmitPhase(
    Tb376fcBenchRuntime *rt,
    uint8_t phaseId,
    uint8_t substep,
    uint16_t repIndex,
    uint16_t flags) {
    uint64_t aux = UINT64_C(0);
    if (!rt || !rt->ops) {
        return;
    }
    aux = tb376fcBenchPackPhaseAux(
        phaseId,
        substep,
        repIndex,
        (uint16_t)(rt->profileId & UINT32_C(0xFFFF)),
        flags);
    if (rt->ops->emitMarker) {
        rt->ops->emitMarker(rt->ops->ctx, rt->currentScenarioId, TB376FC_BENCH_MARKER_PHASE, aux);
    }
    if (rt->stats) {
        rt->stats->phaseMarkersEmitted += 1U;
    }
}

static inline void tb376fcBenchEmitRaw(
    Tb376fcBenchRuntime *rt,
    const Tb376fcBenchContact *contacts,
    uint8_t count,
    uint8_t edgeSwipe) {
    if (!rt || !rt->ops || !rt->ops->emitFrame || !contacts || count == 0U) {
        return;
    }
    rt->ops->emitFrame(rt->ops->ctx, contacts, count, edgeSwipe);
    if (rt->stats) {
        uint8_t activeCount = UINT8_C(0);
        uint8_t i = UINT8_C(0);
        uint32_t a0 = UINT32_C(0);
        uint32_t a1 = UINT32_C(0);
        for (i = UINT8_C(0); i < count; ++i) {
            if (contacts[i].tipDown != UINT8_C(0)) {
                activeCount = (uint8_t)(activeCount + UINT8_C(1));
            }
        }
        a0 = tb376fcBenchPackTouchArg0(contacts[0].x, contacts[0].y);
        a1 = tb376fcBenchPackTouchArg1(count, activeCount, contacts[0].status, edgeSwipe);
        rt->stats->coordDigest = tb376fcBenchDigestUpdateU32(rt->stats->coordDigest, a0);
        rt->stats->coordDigest = tb376fcBenchDigestUpdateU32(rt->stats->coordDigest, a1);
        if (rt->inScenario != UINT8_C(0)) {
            rt->stats->scenarioCoordDigest =
                tb376fcBenchDigestUpdateU32(rt->stats->scenarioCoordDigest, a0);
            rt->stats->scenarioCoordDigest =
                tb376fcBenchDigestUpdateU32(rt->stats->scenarioCoordDigest, a1);
        }
        rt->stats->framesEmitted += 1U;
        if (count >= 2U) {
            rt->stats->multiTouchFrames += 1U;
        }
        if (edgeSwipe != 0U) {
            rt->stats->edgeSwipeFrames += 1U;
        }
    }
}

static inline void tb376fcBenchEmitSingle(
    Tb376fcBenchRuntime *rt,
    uint8_t tid,
    int32_t x,
    int32_t y,
    uint8_t status,
    uint8_t tipDown,
    uint8_t edgeSwipe) {
    Tb376fcBenchContact c;
    c.slot = UINT8_C(0);
    c.trackingId = tid;
    c.status = status;
    c.tipDown = tipDown ? UINT8_C(1) : UINT8_C(0);
    c.x = tb376fcBenchClampCoord(x, rt->vpW);
    c.y = tb376fcBenchClampCoord(y, rt->vpH);
    tb376fcBenchEmitRaw(rt, &c, UINT8_C(1), edgeSwipe);
}

static inline void tb376fcBenchEmitDual(
    Tb376fcBenchRuntime *rt,
    int32_t x0,
    int32_t y0,
    int32_t x1,
    int32_t y1,
    uint8_t status,
    uint8_t tipDown) {
    Tb376fcBenchContact c[2];
    c[0].slot = UINT8_C(0);
    c[0].trackingId = UINT8_C(1);
    c[0].status = status;
    c[0].tipDown = tipDown ? UINT8_C(1) : UINT8_C(0);
    c[0].x = tb376fcBenchClampCoord(x0, rt->vpW);
    c[0].y = tb376fcBenchClampCoord(y0, rt->vpH);

    c[1].slot = UINT8_C(1);
    c[1].trackingId = UINT8_C(2);
    c[1].status = status;
    c[1].tipDown = tipDown ? UINT8_C(1) : UINT8_C(0);
    c[1].x = tb376fcBenchClampCoord(x1, rt->vpW);
    c[1].y = tb376fcBenchClampCoord(y1, rt->vpH);

    /* Multi-finger gestures never assert edgeSwipe. */
    tb376fcBenchEmitRaw(rt, c, UINT8_C(2), UINT8_C(0));
}

static inline void tb376fcBenchTapEx(
    Tb376fcBenchRuntime *rt,
    int32_t tx,
    int32_t ty,
    uint8_t substep,
    uint16_t repIndex) {
    Tb376fcBenchPacer pacer;
    uint32_t h = 0U;
    uint8_t tid = 0U;
    if (tb376fcBenchCheckStop(rt)) {
        return;
    }
    tid = tb376fcBenchAllocTid(rt);
    tb376fcBenchPacerBegin(rt, &pacer, TB376FC_BENCH_STEP_MS);
    tb376fcBenchEmitPhase(rt, TB376FC_BENCH_PHASE_DOWN, substep, repIndex, UINT16_C(0));
    tb376fcBenchEmitSingle(rt, tid, tx, ty, TB376FC_BENCH_TOUCH_ENTER, UINT8_C(1), UINT8_C(0));
    if (!tb376fcBenchCheckStop(rt)) {
        tb376fcBenchEmitPhase(rt, TB376FC_BENCH_PHASE_CONSTANT_HOLD, substep, repIndex, UINT16_C(0));
    }
    for (h = 0U; h < 4U; ++h) {
        tb376fcBenchPacerWait(rt, &pacer);
        if (tb376fcBenchCheckStop(rt)) {
            break;
        }
        tb376fcBenchEmitSingle(rt, tid, tx, ty, TB376FC_BENCH_TOUCH_MOVE, UINT8_C(1), UINT8_C(0));
    }
    if (!tb376fcBenchCheckStop(rt)) {
        tb376fcBenchPacerWait(rt, &pacer);
    }
    tb376fcBenchEmitPhase(rt, TB376FC_BENCH_PHASE_RELEASE, substep, repIndex, UINT16_C(0));
    tb376fcBenchEmitSingle(rt, tid, tx, ty, TB376FC_BENCH_TOUCH_RELEASE, UINT8_C(0), UINT8_C(0));
}

static inline void tb376fcBenchTap(Tb376fcBenchRuntime *rt, int32_t tx, int32_t ty) {
    tb376fcBenchTapEx(rt, tx, ty, TB376FC_BENCH_SUBSTEP_NONE, UINT16_C(0));
}

static inline void tb376fcBenchDragEx(
    Tb376fcBenchRuntime *rt,
    int32_t x0,
    int32_t y0,
    int32_t x1,
    int32_t y1,
    uint32_t steps,
    uint32_t stepMs,
    uint8_t edgeSwipe,
    uint8_t substep,
    uint16_t repIndex) {
    Tb376fcBenchPacer pacer;
    uint32_t s = 0U;
    int32_t curX = x0;
    int32_t curY = y0;
    uint8_t tid = 0U;
    const uint16_t flags =
        (uint16_t)((edgeSwipe != UINT8_C(0) ? TB376FC_BENCH_PHASE_FLAG_EDGE_SWIPE : UINT16_C(0)) |
                   (((x1 < x0) || (x1 == x0 && y1 < y0))
                        ? TB376FC_BENCH_PHASE_FLAG_DIR_NEG
                        : UINT16_C(0)));
    const uint8_t movePhase = (x0 == x1 && y0 == y1)
                                  ? TB376FC_BENCH_PHASE_CONSTANT_HOLD
                                  : TB376FC_BENCH_PHASE_DRAG;
    if (tb376fcBenchCheckStop(rt)) {
        return;
    }
    tid = tb376fcBenchAllocTid(rt);
    tb376fcBenchPacerBegin(rt, &pacer, stepMs);
    tb376fcBenchEmitPhase(rt, TB376FC_BENCH_PHASE_DOWN, substep, repIndex, flags);
    tb376fcBenchEmitSingle(rt, tid, x0, y0, TB376FC_BENCH_TOUCH_ENTER, UINT8_C(1), edgeSwipe);
    tb376fcBenchPacerWait(rt, &pacer);
    if (steps > 0U && !tb376fcBenchCheckStop(rt)) {
        tb376fcBenchEmitPhase(rt, movePhase, substep, repIndex, flags);
    }
    for (s = 1U; s <= steps; ++s) {
        if (tb376fcBenchCheckStop(rt)) {
            break;
        }
        curX = tb376fcBenchLerp(x0, x1, s, steps);
        curY = tb376fcBenchLerp(y0, y1, s, steps);
        tb376fcBenchEmitSingle(rt, tid, curX, curY, TB376FC_BENCH_TOUCH_MOVE, UINT8_C(1), edgeSwipe);
        tb376fcBenchPacerWait(rt, &pacer);
    }
    tb376fcBenchEmitPhase(rt, TB376FC_BENCH_PHASE_RELEASE, substep, repIndex, flags);
    tb376fcBenchEmitSingle(rt, tid, curX, curY, TB376FC_BENCH_TOUCH_RELEASE, UINT8_C(0), edgeSwipe);
}

static inline void tb376fcBenchDrag(
    Tb376fcBenchRuntime *rt,
    int32_t x0,
    int32_t y0,
    int32_t x1,
    int32_t y1,
    uint32_t steps,
    uint32_t stepMs,
    uint8_t edgeSwipe) {
    tb376fcBenchDragEx(
        rt, x0, y0, x1, y1, steps, stepMs, edgeSwipe,
        TB376FC_BENCH_SUBSTEP_NONE, UINT16_C(0));
}

static inline void tb376fcBenchLiveOscEx(
    Tb376fcBenchRuntime *rt,
    int32_t x0,
    int32_t y0,
    int32_t x1,
    int32_t y1,
    int32_t x2,
    int32_t y2,
    uint32_t pullSteps,
    uint32_t oscCycles,
    uint32_t oscSteps,
    uint32_t stepMs,
    uint8_t edgeSwipe,
    uint8_t substepPull,
    uint8_t substepOsc,
    uint16_t repIndex) {
    Tb376fcBenchPacer pacer;
    uint32_t s = 0U;
    uint32_t c = 0U;
    int32_t curX = x0;
    int32_t curY = y0;
    uint8_t tid = 0U;
    const uint16_t flagsPull =
        (uint16_t)((edgeSwipe != UINT8_C(0) ? TB376FC_BENCH_PHASE_FLAG_EDGE_SWIPE : UINT16_C(0)) |
                   (((x1 < x0) || (x1 == x0 && y1 < y0))
                        ? TB376FC_BENCH_PHASE_FLAG_DIR_NEG
                        : UINT16_C(0)));
    const uint16_t flagsOsc =
        (edgeSwipe != UINT8_C(0)) ? TB376FC_BENCH_PHASE_FLAG_EDGE_SWIPE : UINT16_C(0);
    if (tb376fcBenchCheckStop(rt)) {
        return;
    }
    tid = tb376fcBenchAllocTid(rt);
    tb376fcBenchPacerBegin(rt, &pacer, stepMs);
    tb376fcBenchEmitPhase(rt, TB376FC_BENCH_PHASE_DOWN, substepPull, repIndex, flagsPull);
    tb376fcBenchEmitSingle(rt, tid, x0, y0, TB376FC_BENCH_TOUCH_ENTER, UINT8_C(1), edgeSwipe);
    tb376fcBenchPacerWait(rt, &pacer);
    if (pullSteps > 0U && !tb376fcBenchCheckStop(rt)) {
        tb376fcBenchEmitPhase(rt, TB376FC_BENCH_PHASE_DRAG, substepPull, repIndex, flagsPull);
    }
    for (s = 1U; s <= pullSteps; ++s) {
        if (tb376fcBenchCheckStop(rt)) {
            break;
        }
        curX = tb376fcBenchLerp(x0, x1, s, pullSteps);
        curY = tb376fcBenchLerp(y0, y1, s, pullSteps);
        tb376fcBenchEmitSingle(rt, tid, curX, curY, TB376FC_BENCH_TOUCH_MOVE, UINT8_C(1), edgeSwipe);
        tb376fcBenchPacerWait(rt, &pacer);
    }
    if (oscCycles > 0U && oscSteps > 0U && !tb376fcBenchCheckStop(rt) &&
        (substepOsc != substepPull || pullSteps == 0U)) {
        tb376fcBenchEmitPhase(rt, TB376FC_BENCH_PHASE_DRAG, substepOsc, repIndex, flagsOsc);
    }
    for (c = 0U; c < oscCycles && !tb376fcBenchCheckStop(rt); ++c) {
        for (s = 1U; s <= oscSteps; ++s) {
            if (tb376fcBenchCheckStop(rt)) {
                break;
            }
            curX = tb376fcBenchLerp(x1, x2, s, oscSteps);
            curY = tb376fcBenchLerp(y1, y2, s, oscSteps);
            tb376fcBenchEmitSingle(rt, tid, curX, curY, TB376FC_BENCH_TOUCH_MOVE, UINT8_C(1), edgeSwipe);
            tb376fcBenchPacerWait(rt, &pacer);
        }
        for (s = 1U; s <= oscSteps; ++s) {
            if (tb376fcBenchCheckStop(rt)) {
                break;
            }
            curX = tb376fcBenchLerp(x2, x1, s, oscSteps);
            curY = tb376fcBenchLerp(y2, y1, s, oscSteps);
            tb376fcBenchEmitSingle(rt, tid, curX, curY, TB376FC_BENCH_TOUCH_MOVE, UINT8_C(1), edgeSwipe);
            tb376fcBenchPacerWait(rt, &pacer);
        }
    }
    tb376fcBenchEmitPhase(rt, TB376FC_BENCH_PHASE_RELEASE, substepOsc, repIndex, flagsOsc);
    tb376fcBenchEmitSingle(rt, tid, curX, curY, TB376FC_BENCH_TOUCH_RELEASE, UINT8_C(0), edgeSwipe);
}

static inline void tb376fcBenchLiveOsc(
    Tb376fcBenchRuntime *rt,
    int32_t x0,
    int32_t y0,
    int32_t x1,
    int32_t y1,
    int32_t x2,
    int32_t y2,
    uint32_t pullSteps,
    uint32_t oscCycles,
    uint32_t oscSteps,
    uint32_t stepMs,
    uint8_t edgeSwipe) {
    tb376fcBenchLiveOscEx(
        rt, x0, y0, x1, y1, x2, y2, pullSteps, oscCycles, oscSteps, stepMs, edgeSwipe,
        TB376FC_BENCH_SUBSTEP_NONE, TB376FC_BENCH_SUBSTEP_NONE, UINT16_C(0));
}

static inline void tb376fcBenchReturnHome(Tb376fcBenchRuntime *rt, uint32_t settleMs) {
    const int32_t cx = (int32_t)(rt->vpW / 2U);
    const int32_t botY = (rt->vpH > 24U) ? (int32_t)(rt->vpH - 24U) : (int32_t)(rt->vpH - 1U);
    const int32_t topY = (int32_t)(rt->vpH / 4U);
    if (tb376fcBenchCheckStop(rt)) {
        return;
    }
    tb376fcBenchDragEx(
        rt, cx, botY, cx, topY, 22U, TB376FC_BENCH_STEP_MS, UINT8_C(1),
        TB376FC_BENCH_SUBSTEP_SUITE_HOME_RETURN, UINT16_C(0));
    if (settleMs > 0U && !tb376fcBenchCheckStop(rt)) {
        tb376fcBenchEmitPhase(
            rt, TB376FC_BENCH_PHASE_TRANSITION, TB376FC_BENCH_SUBSTEP_SUITE_HOME_RETURN,
            UINT16_C(0),
            (uint16_t)(TB376FC_BENCH_PHASE_FLAG_EDGE_SWIPE | TB376FC_BENCH_PHASE_FLAG_DIR_NEG));
        tb376fcBenchSleep(rt, settleMs);
    }
}

/* ============================================================================
 * Scenario Implementations (1..6)
 * ============================================================================ */

/* Scenario 1 (HOME_SWIPE, ~14.8s): Continuous left/right Home swipes + flips */
static inline void tb376fcBenchExecHomeSwipe(Tb376fcBenchRuntime *rt) {
    const int32_t xLeft = (int32_t)((rt->vpW * 18U) / 100U);
    const int32_t xRight = (int32_t)((rt->vpW * 82U) / 100U);
    const int32_t cy = (int32_t)(rt->vpH / 2U);
    uint32_t i = 0U;

    /* Part A: 2 continuous interactive horizontal drag passes (~8.1s) */
    for (i = 0U; i < 2U && !tb376fcBenchCheckStop(rt); ++i) {
        tb376fcBenchLiveOscEx(
            rt, xRight, cy, xLeft, cy, xRight, cy,
            40U, 4U, 55U, TB376FC_BENCH_STEP_MS, UINT8_C(0),
            TB376FC_BENCH_SUBSTEP_HOME_LIVE_OSC, TB376FC_BENCH_SUBSTEP_HOME_LIVE_OSC,
            (uint16_t)i);
        if (!tb376fcBenchCheckStop(rt)) {
            tb376fcBenchEmitPhase(
                rt, TB376FC_BENCH_PHASE_INERTIA, TB376FC_BENCH_SUBSTEP_HOME_LIVE_OSC,
                (uint16_t)i, UINT16_C(0));
        }
        tb376fcBenchSleep(rt, 200U);
    }

    /* Part B: 6 left/right page-flip pairs (~6.7s), returning cleanly to Page 0 */
    for (i = 0U; i < 6U && !tb376fcBenchCheckStop(rt); ++i) {
        tb376fcBenchDragEx(
            rt, xRight, cy, xLeft, cy, 24U, TB376FC_BENCH_STEP_MS, UINT8_C(0),
            TB376FC_BENCH_SUBSTEP_HOME_FLIP_LEFT, (uint16_t)i);
        if (!tb376fcBenchCheckStop(rt)) {
            tb376fcBenchEmitPhase(
                rt, TB376FC_BENCH_PHASE_INERTIA, TB376FC_BENCH_SUBSTEP_HOME_FLIP_LEFT,
                (uint16_t)i, TB376FC_BENCH_PHASE_FLAG_DIR_NEG);
        }
        tb376fcBenchSleep(rt, 360U);
        if (tb376fcBenchCheckStop(rt)) {
            break;
        }
        tb376fcBenchDragEx(
            rt, xLeft, cy, xRight, cy, 24U, TB376FC_BENCH_STEP_MS, UINT8_C(0),
            TB376FC_BENCH_SUBSTEP_HOME_FLIP_RIGHT, (uint16_t)i);
        if (!tb376fcBenchCheckStop(rt)) {
            tb376fcBenchEmitPhase(
                rt, TB376FC_BENCH_PHASE_INERTIA, TB376FC_BENCH_SUBSTEP_HOME_FLIP_RIGHT,
                (uint16_t)i, UINT16_C(0));
        }
        tb376fcBenchSleep(rt, 360U);
    }
}

/* Scenario 2 (CONTROL_CENTER, ~9.8s): Top-right pull, live blur scrub, dismiss */
static inline void tb376fcBenchExecControlCenter(Tb376fcBenchRuntime *rt) {
    const int32_t cx = (int32_t)(rt->vpW / 2U);
    const int32_t ccX = (rt->vpW > 180U) ? (int32_t)(rt->vpW - 180U) : cx;
    const int32_t ccTopY = INT32_C(20);
    const int32_t ccPullY = (int32_t)((rt->vpH * 62U) / 100U);
    const int32_t ccOscY = (int32_t)((rt->vpH * 30U) / 100U);
    const int32_t botY = (rt->vpH > 24U) ? (int32_t)(rt->vpH - 24U) : (int32_t)(rt->vpH - 1U);
    const int32_t dismissY = (int32_t)((rt->vpH * 30U) / 100U);
    uint32_t rep = 0U;

    for (rep = 0U; rep < 4U && !tb376fcBenchCheckStop(rt); ++rep) {
        tb376fcBenchLiveOscEx(
            rt, ccX, ccTopY, ccX, ccPullY, ccX, ccOscY,
            35U, 2U, 32U, TB376FC_BENCH_STEP_MS, UINT8_C(1),
            TB376FC_BENCH_SUBSTEP_CC_OPEN_DRAG, TB376FC_BENCH_SUBSTEP_CC_LIVE_SCRUB,
            (uint16_t)rep);
        if (!tb376fcBenchCheckStop(rt)) {
            tb376fcBenchEmitPhase(
                rt, TB376FC_BENCH_PHASE_TRANSITION, TB376FC_BENCH_SUBSTEP_CC_LIVE_SCRUB,
                (uint16_t)rep, TB376FC_BENCH_PHASE_FLAG_EDGE_SWIPE);
        }
        tb376fcBenchSleep(rt, 350U);
        if (tb376fcBenchCheckStop(rt)) {
            break;
        }
        tb376fcBenchDragEx(
            rt, cx, botY, cx, dismissY, 26U, TB376FC_BENCH_STEP_MS, UINT8_C(1),
            TB376FC_BENCH_SUBSTEP_CC_DISMISS, (uint16_t)rep);
        if (!tb376fcBenchCheckStop(rt)) {
            tb376fcBenchEmitPhase(
                rt, TB376FC_BENCH_PHASE_TRANSITION, TB376FC_BENCH_SUBSTEP_CC_DISMISS,
                (uint16_t)rep,
                (uint16_t)(TB376FC_BENCH_PHASE_FLAG_EDGE_SWIPE | TB376FC_BENCH_PHASE_FLAG_DIR_NEG));
        }
        tb376fcBenchSleep(rt, 560U);
    }
}

/* Scenario 3 (TODAY_VIEW, ~10.0s): Swipe right to Today View, scroll widgets, back */
static inline void tb376fcBenchExecTodayView(Tb376fcBenchRuntime *rt) {
    const int32_t xLeft = (int32_t)((rt->vpW * 18U) / 100U);
    const int32_t xRight = (int32_t)((rt->vpW * 82U) / 100U);
    const int32_t cy = (int32_t)(rt->vpH / 2U);
    const int32_t widX = (int32_t)((rt->vpW * 24U) / 100U);
    const int32_t widTopY = (int32_t)((rt->vpH * 22U) / 100U);
    const int32_t widBotY = (int32_t)((rt->vpH * 80U) / 100U);
    uint32_t rep = 0U;

    for (rep = 0U; rep < 2U && !tb376fcBenchCheckStop(rt); ++rep) {
        /* Open Today View via rightward swipe from Home Page 0 */
        tb376fcBenchDragEx(
            rt, xLeft, cy, xRight, cy, 34U, TB376FC_BENCH_STEP_MS, UINT8_C(0),
            TB376FC_BENCH_SUBSTEP_TODAY_OPEN, (uint16_t)rep);
        if (!tb376fcBenchCheckStop(rt)) {
            tb376fcBenchEmitPhase(
                rt, TB376FC_BENCH_PHASE_TRANSITION, TB376FC_BENCH_SUBSTEP_TODAY_OPEN,
                (uint16_t)rep, UINT16_C(0));
        }
        tb376fcBenchSleep(rt, 650U);
        if (tb376fcBenchCheckStop(rt)) {
            break;
        }

        /* Continuous widget column vertical scrub */
        tb376fcBenchLiveOscEx(
            rt, widX, widBotY, widX, widTopY, widX, widBotY,
            30U, 3U, 34U, TB376FC_BENCH_STEP_MS, UINT8_C(0),
            TB376FC_BENCH_SUBSTEP_TODAY_SCRUB, TB376FC_BENCH_SUBSTEP_TODAY_SCRUB,
            (uint16_t)rep);
        if (!tb376fcBenchCheckStop(rt)) {
            tb376fcBenchEmitPhase(
                rt, TB376FC_BENCH_PHASE_INERTIA, TB376FC_BENCH_SUBSTEP_TODAY_SCRUB,
                (uint16_t)rep, UINT16_C(0));
        }
        tb376fcBenchSleep(rt, 250U);
        if (tb376fcBenchCheckStop(rt)) {
            break;
        }

        /* Brisk up/down widget flick pair */
        tb376fcBenchDragEx(
            rt, widX, widBotY, widX, widTopY, 24U, TB376FC_BENCH_STEP_MS, UINT8_C(0),
            TB376FC_BENCH_SUBSTEP_TODAY_FLICK_UP, (uint16_t)rep);
        if (!tb376fcBenchCheckStop(rt)) {
            tb376fcBenchEmitPhase(
                rt, TB376FC_BENCH_PHASE_INERTIA, TB376FC_BENCH_SUBSTEP_TODAY_FLICK_UP,
                (uint16_t)rep, TB376FC_BENCH_PHASE_FLAG_DIR_NEG);
        }
        tb376fcBenchSleep(rt, 320U);
        if (tb376fcBenchCheckStop(rt)) {
            break;
        }
        tb376fcBenchDragEx(
            rt, widX, widTopY, widX, widBotY, 24U, TB376FC_BENCH_STEP_MS, UINT8_C(0),
            TB376FC_BENCH_SUBSTEP_TODAY_FLICK_DOWN, (uint16_t)rep);
        if (!tb376fcBenchCheckStop(rt)) {
            tb376fcBenchEmitPhase(
                rt, TB376FC_BENCH_PHASE_INERTIA, TB376FC_BENCH_SUBSTEP_TODAY_FLICK_DOWN,
                (uint16_t)rep, UINT16_C(0));
        }
        tb376fcBenchSleep(rt, 320U);
        if (tb376fcBenchCheckStop(rt)) {
            break;
        }

        /* Swipe left back to Home Screen Page 0 */
        tb376fcBenchDragEx(
            rt, xRight, cy, xLeft, cy, 34U, TB376FC_BENCH_STEP_MS, UINT8_C(0),
            TB376FC_BENCH_SUBSTEP_TODAY_RETURN_LEFT, (uint16_t)rep);
        if (!tb376fcBenchCheckStop(rt)) {
            tb376fcBenchEmitPhase(
                rt, TB376FC_BENCH_PHASE_TRANSITION, TB376FC_BENCH_SUBSTEP_TODAY_RETURN_LEFT,
                (uint16_t)rep, TB376FC_BENCH_PHASE_FLAG_DIR_NEG);
        }
        tb376fcBenchSleep(rt, 620U);
    }
}

/* Scenario 4 (MULTITASK_SWITCH, ~10.2s): Bottom drag-and-hold App Switcher, scrub, dismiss */
static inline void tb376fcBenchExecMultitaskSwitch(Tb376fcBenchRuntime *rt) {
    const int32_t cx = (int32_t)(rt->vpW / 2U);
    const int32_t cy = (int32_t)(rt->vpH / 2U);
    const int32_t yStart = (rt->vpH > 15U) ? (int32_t)(rt->vpH - 15U) : (int32_t)(rt->vpH - 1U);
    const int32_t yMid = (int32_t)((rt->vpH * 76U) / 100U);
    const int32_t yHold = (int32_t)((rt->vpH * 73U) / 100U);
    const int32_t botY = (rt->vpH > 24U) ? (int32_t)(rt->vpH - 24U) : (int32_t)(rt->vpH - 1U);
    const int32_t scrubL = (int32_t)((rt->vpW * 22U) / 100U);
    const int32_t scrubR = (int32_t)((rt->vpW * 78U) / 100U);
    const int32_t dismissTapY = INT32_C(85);
    const uint16_t kEdgeNegFlags =
        (uint16_t)(TB376FC_BENCH_PHASE_FLAG_EDGE_SWIPE | TB376FC_BENCH_PHASE_FLAG_DIR_NEG);
    uint32_t rep = 0U;

    for (rep = 0U; rep < 3U && !tb376fcBenchCheckStop(rt); ++rep) {
        Tb376fcBenchPacer pacer;
        uint8_t tid = tb376fcBenchAllocTid(rt);
        uint32_t s = 0U;
        int32_t curY = yStart;

        /* Controlled bottom-edge ascent + quadratic ease-out into stationary hold */
        tb376fcBenchPacerBegin(rt, &pacer, TB376FC_BENCH_STEP_MS);
        tb376fcBenchEmitPhase(
            rt, TB376FC_BENCH_PHASE_DOWN, TB376FC_BENCH_SUBSTEP_MT_ASCENT,
            (uint16_t)rep, kEdgeNegFlags);
        tb376fcBenchEmitSingle(rt, tid, cx, yStart, TB376FC_BENCH_TOUCH_ENTER, UINT8_C(1), UINT8_C(1));
        tb376fcBenchPacerWait(rt, &pacer);
        if (!tb376fcBenchCheckStop(rt)) {
            tb376fcBenchEmitPhase(
                rt, TB376FC_BENCH_PHASE_DRAG, TB376FC_BENCH_SUBSTEP_MT_ASCENT,
                (uint16_t)rep, kEdgeNegFlags);
        }
        for (s = 1U; s <= 32U; ++s) {
            if (tb376fcBenchCheckStop(rt)) {
                break;
            }
            curY = tb376fcBenchLerp(yStart, yMid, s, 32U);
            tb376fcBenchEmitSingle(rt, tid, cx, curY, TB376FC_BENCH_TOUCH_MOVE, UINT8_C(1), UINT8_C(1));
            tb376fcBenchPacerWait(rt, &pacer);
        }
        if (!tb376fcBenchCheckStop(rt)) {
            tb376fcBenchEmitPhase(
                rt, TB376FC_BENCH_PHASE_DRAG, TB376FC_BENCH_SUBSTEP_MT_EASE_OUT,
                (uint16_t)rep, kEdgeNegFlags);
        }
        for (s = 1U; s <= 14U && !tb376fcBenchCheckStop(rt); ++s) {
            const int32_t rem = (int32_t)(14U - s);
            curY = yHold + (int32_t)(((int64_t)(yMid - yHold) * (int64_t)rem * (int64_t)rem) / 196LL);
            tb376fcBenchEmitSingle(rt, tid, cx, curY, TB376FC_BENCH_TOUCH_MOVE, UINT8_C(1), UINT8_C(1));
            tb376fcBenchPacerWait(rt, &pacer);
        }
        if (!tb376fcBenchCheckStop(rt)) {
            tb376fcBenchEmitPhase(
                rt, TB376FC_BENCH_PHASE_CONSTANT_HOLD, TB376FC_BENCH_SUBSTEP_MT_HOLD,
                (uint16_t)rep, TB376FC_BENCH_PHASE_FLAG_EDGE_SWIPE);
        }
        for (s = 0U; s < 52U && !tb376fcBenchCheckStop(rt); ++s) {
            tb376fcBenchEmitSingle(rt, tid, cx, curY, TB376FC_BENCH_TOUCH_MOVE, UINT8_C(1), UINT8_C(1));
            tb376fcBenchPacerWait(rt, &pacer);
        }
        tb376fcBenchEmitPhase(
            rt, TB376FC_BENCH_PHASE_RELEASE, TB376FC_BENCH_SUBSTEP_MT_HOLD,
            (uint16_t)rep, TB376FC_BENCH_PHASE_FLAG_EDGE_SWIPE);
        tb376fcBenchEmitSingle(rt, tid, cx, curY, TB376FC_BENCH_TOUCH_RELEASE, UINT8_C(0), UINT8_C(1));
        if (!tb376fcBenchCheckStop(rt)) {
            tb376fcBenchEmitPhase(
                rt, TB376FC_BENCH_PHASE_TRANSITION, TB376FC_BENCH_SUBSTEP_MT_HOLD,
                (uint16_t)rep, TB376FC_BENCH_PHASE_FLAG_EDGE_SWIPE);
        }
        tb376fcBenchSleep(rt, 550U);
        if (tb376fcBenchCheckStop(rt)) {
            break;
        }

        /* Scrub horizontally across App Switcher cards */
        tb376fcBenchLiveOscEx(
            rt, scrubR, cy, scrubL, cy, scrubR, cy,
            28U, 1U, 30U, TB376FC_BENCH_STEP_MS, UINT8_C(0),
            TB376FC_BENCH_SUBSTEP_MT_SCRUB, TB376FC_BENCH_SUBSTEP_MT_SCRUB,
            (uint16_t)rep);
        if (!tb376fcBenchCheckStop(rt)) {
            tb376fcBenchEmitPhase(
                rt, TB376FC_BENCH_PHASE_INERTIA, TB376FC_BENCH_SUBSTEP_MT_SCRUB,
                (uint16_t)rep, UINT16_C(0));
        }
        tb376fcBenchSleep(rt, 280U);
        if (tb376fcBenchCheckStop(rt)) {
            break;
        }

        /* Dismiss App Switcher cleanly back to Home Screen */
        tb376fcBenchTapEx(rt, cx, dismissTapY, TB376FC_BENCH_SUBSTEP_MT_DISMISS_TAP, (uint16_t)rep);
        if (!tb376fcBenchCheckStop(rt)) {
            tb376fcBenchEmitPhase(
                rt, TB376FC_BENCH_PHASE_TRANSITION, TB376FC_BENCH_SUBSTEP_MT_DISMISS_TAP,
                (uint16_t)rep, UINT16_C(0));
        }
        tb376fcBenchSleep(rt, 380U);
        if (tb376fcBenchCheckStop(rt)) {
            break;
        }
        tb376fcBenchDragEx(
            rt, cx, botY, cx, (int32_t)(rt->vpH / 4U), 22U, 7U, UINT8_C(1),
            TB376FC_BENCH_SUBSTEP_MT_DISMISS_SWIPE, (uint16_t)rep);
        if (!tb376fcBenchCheckStop(rt)) {
            tb376fcBenchEmitPhase(
                rt, TB376FC_BENCH_PHASE_TRANSITION, TB376FC_BENCH_SUBSTEP_MT_DISMISS_SWIPE,
                (uint16_t)rep, kEdgeNegFlags);
        }
        tb376fcBenchSleep(rt, 480U);
    }
}

/* Scenario 5 (VERTICAL_SCROLL, ~15.0s): Deterministic landscape Settings left
 * root sidebar scroll (~14% viewport width) with balanced alternating up/down
 * sweeps so scroll position never parks at end-of-list on a static detail pane. */
static inline void tb376fcBenchExecVerticalScroll(Tb376fcBenchRuntime *rt) {
    const int32_t scrollX =
        (int32_t)((rt->vpW * TB376FC_BENCH_SETTINGS_SIDEBAR_X_PCT) / 100U);
    const int32_t scrollTopY = (int32_t)((rt->vpH * 20U) / 100U);
    const int32_t scrollBotY = (int32_t)((rt->vpH * 82U) / 100U);
    uint32_t i = 0U;

    /* Part A: 2 balanced continuous finger-tracking vertical oscillation passes (~7.5s).
     * Pass 0 pulls upward (scrolls down list) + oscillates; Pass 1 pulls downward
     * (scrolls back up) + oscillates so net vertical displacement across Part A is 0. */
    for (i = 0U; i < 2U && !tb376fcBenchCheckStop(rt); ++i) {
        const int32_t yStart = (i == 0U) ? scrollBotY : scrollTopY;
        const int32_t yPull = (i == 0U) ? scrollTopY : scrollBotY;
        const uint8_t sub = (i == 0U)
                                ? TB376FC_BENCH_SUBSTEP_VSCROLL_OSC_UP
                                : TB376FC_BENCH_SUBSTEP_VSCROLL_OSC_DOWN;
        const uint16_t inertiaFlags = (i == 0U) ? TB376FC_BENCH_PHASE_FLAG_DIR_NEG : UINT16_C(0);
        tb376fcBenchLiveOscEx(
            rt, scrollX, yStart, scrollX, yPull, scrollX, yStart,
            35U, 4U, 50U, TB376FC_BENCH_STEP_MS, UINT8_C(0),
            sub, sub, (uint16_t)i);
        if (!tb376fcBenchCheckStop(rt)) {
            tb376fcBenchEmitPhase(
                rt, TB376FC_BENCH_PHASE_INERTIA, sub, (uint16_t)i, inertiaFlags);
        }
        tb376fcBenchSleep(rt, 240U);
    }

    /* Part B: 8 balanced brisk up/down momentum flick pairs (~7.5s) */
    for (i = 0U; i < 8U && !tb376fcBenchCheckStop(rt); ++i) {
        tb376fcBenchDragEx(
            rt, scrollX, scrollBotY, scrollX, scrollTopY, 22U, TB376FC_BENCH_STEP_MS, UINT8_C(0),
            TB376FC_BENCH_SUBSTEP_VSCROLL_FLICK_UP, (uint16_t)i);
        if (!tb376fcBenchCheckStop(rt)) {
            tb376fcBenchEmitPhase(
                rt, TB376FC_BENCH_PHASE_INERTIA, TB376FC_BENCH_SUBSTEP_VSCROLL_FLICK_UP,
                (uint16_t)i, TB376FC_BENCH_PHASE_FLAG_DIR_NEG);
        }
        tb376fcBenchSleep(rt, 288U);
        if (tb376fcBenchCheckStop(rt)) {
            break;
        }
        tb376fcBenchDragEx(
            rt, scrollX, scrollTopY, scrollX, scrollBotY, 22U, TB376FC_BENCH_STEP_MS, UINT8_C(0),
            TB376FC_BENCH_SUBSTEP_VSCROLL_FLICK_DOWN, (uint16_t)i);
        if (!tb376fcBenchCheckStop(rt)) {
            tb376fcBenchEmitPhase(
                rt, TB376FC_BENCH_PHASE_INERTIA, TB376FC_BENCH_SUBSTEP_VSCROLL_FLICK_DOWN,
                (uint16_t)i, UINT16_C(0));
        }
        tb376fcBenchSleep(rt, 288U);
    }
}

/* Scenario 6 (PINCH_PAN, ~11.8s): 2-finger pinch zoom in/out + 2f/1f pan for Maps/Freeform */
static inline void tb376fcBenchExecPinchPan(Tb376fcBenchRuntime *rt) {
    const int32_t cx = (int32_t)(rt->vpW / 2U);
    const int32_t cy = (int32_t)(rt->vpH / 2U);
    const int32_t dxMin = (int32_t)((rt->vpW * 6U) / 100U);
    const int32_t dyMin = (int32_t)((rt->vpH * 6U) / 100U);
    const int32_t dxMax = (int32_t)((rt->vpW * 24U) / 100U);
    const int32_t dyMax = (int32_t)((rt->vpH * 24U) / 100U);
    const int32_t panDx = (int32_t)((rt->vpW * 20U) / 100U);
    const int32_t panDy = (int32_t)((rt->vpH * 18U) / 100U);
    const int32_t dualSep = (int32_t)((rt->vpW * 5U) / 100U);
    uint32_t rep = 0U;

    for (rep = 0U; rep < 3U && !tb376fcBenchCheckStop(rt); ++rep) {
        uint32_t c = 0U;
        uint32_t s = 0U;
        int32_t curDx = dxMin;
        int32_t curDy = dyMin;

        /* 1. Continuous 2-finger diagonal pinch-out / pinch-in (2 cycles) */
        {
            Tb376fcBenchPacer pacer;
            tb376fcBenchPacerBegin(rt, &pacer, TB376FC_BENCH_STEP_MS);
            tb376fcBenchEmitPhase(
                rt, TB376FC_BENCH_PHASE_DOWN, TB376FC_BENCH_SUBSTEP_PINCH_ZOOM,
                (uint16_t)rep, UINT16_C(0));
            tb376fcBenchEmitDual(
                rt, cx - curDx, cy - curDy, cx + curDx, cy + curDy,
                TB376FC_BENCH_TOUCH_ENTER, UINT8_C(1));
            tb376fcBenchPacerWait(rt, &pacer);
            if (!tb376fcBenchCheckStop(rt)) {
                tb376fcBenchEmitPhase(
                    rt, TB376FC_BENCH_PHASE_DRAG, TB376FC_BENCH_SUBSTEP_PINCH_ZOOM,
                    (uint16_t)rep, UINT16_C(0));
            }
            for (c = 0U; c < 2U && !tb376fcBenchCheckStop(rt); ++c) {
                for (s = 1U; s <= 45U; ++s) {
                    if (tb376fcBenchCheckStop(rt)) {
                        break;
                    }
                    curDx = tb376fcBenchLerp(dxMin, dxMax, s, 45U);
                    curDy = tb376fcBenchLerp(dyMin, dyMax, s, 45U);
                    tb376fcBenchEmitDual(
                        rt, cx - curDx, cy - curDy, cx + curDx, cy + curDy,
                        TB376FC_BENCH_TOUCH_MOVE, UINT8_C(1));
                    tb376fcBenchPacerWait(rt, &pacer);
                }
                for (s = 1U; s <= 45U; ++s) {
                    if (tb376fcBenchCheckStop(rt)) {
                        break;
                    }
                    curDx = tb376fcBenchLerp(dxMax, dxMin, s, 45U);
                    curDy = tb376fcBenchLerp(dyMax, dyMin, s, 45U);
                    tb376fcBenchEmitDual(
                        rt, cx - curDx, cy - curDy, cx + curDx, cy + curDy,
                        TB376FC_BENCH_TOUCH_MOVE, UINT8_C(1));
                    tb376fcBenchPacerWait(rt, &pacer);
                }
            }
            tb376fcBenchEmitPhase(
                rt, TB376FC_BENCH_PHASE_RELEASE, TB376FC_BENCH_SUBSTEP_PINCH_ZOOM,
                (uint16_t)rep, UINT16_C(0));
            tb376fcBenchEmitDual(
                rt, cx - curDx, cy - curDy, cx + curDx, cy + curDy,
                TB376FC_BENCH_TOUCH_RELEASE, UINT8_C(0));
        }
        if (!tb376fcBenchCheckStop(rt)) {
            tb376fcBenchEmitPhase(
                rt, TB376FC_BENCH_PHASE_INERTIA, TB376FC_BENCH_SUBSTEP_PINCH_ZOOM,
                (uint16_t)rep, UINT16_C(0));
        }
        tb376fcBenchSleep(rt, 250U);
        if (tb376fcBenchCheckStop(rt)) {
            break;
        }

        /* 2. 2-finger diagonal pan out and back */
        {
            Tb376fcBenchPacer pacer;
            const int32_t xStart = cx - (panDx / 2);
            const int32_t yStart = cy - (panDy / 2);
            const int32_t xEnd = cx + (panDx / 2);
            const int32_t yEnd = cy + (panDy / 2);
            int32_t px = xStart;
            int32_t py = yStart;
            tb376fcBenchPacerBegin(rt, &pacer, TB376FC_BENCH_STEP_MS);
            tb376fcBenchEmitPhase(
                rt, TB376FC_BENCH_PHASE_DOWN, TB376FC_BENCH_SUBSTEP_PAN_2F,
                (uint16_t)rep, UINT16_C(0));
            tb376fcBenchEmitDual(
                rt, px - dualSep, py, px + dualSep, py,
                TB376FC_BENCH_TOUCH_ENTER, UINT8_C(1));
            tb376fcBenchPacerWait(rt, &pacer);
            if (!tb376fcBenchCheckStop(rt)) {
                tb376fcBenchEmitPhase(
                    rt, TB376FC_BENCH_PHASE_DRAG, TB376FC_BENCH_SUBSTEP_PAN_2F,
                    (uint16_t)rep, UINT16_C(0));
            }
            for (s = 1U; s <= 40U; ++s) {
                if (tb376fcBenchCheckStop(rt)) {
                    break;
                }
                px = tb376fcBenchLerp(xStart, xEnd, s, 40U);
                py = tb376fcBenchLerp(yStart, yEnd, s, 40U);
                tb376fcBenchEmitDual(
                    rt, px - dualSep, py, px + dualSep, py,
                    TB376FC_BENCH_TOUCH_MOVE, UINT8_C(1));
                tb376fcBenchPacerWait(rt, &pacer);
            }
            for (s = 1U; s <= 40U && !tb376fcBenchCheckStop(rt); ++s) {
                px = tb376fcBenchLerp(xEnd, xStart, s, 40U);
                py = tb376fcBenchLerp(yEnd, yStart, s, 40U);
                tb376fcBenchEmitDual(
                    rt, px - dualSep, py, px + dualSep, py,
                    TB376FC_BENCH_TOUCH_MOVE, UINT8_C(1));
                tb376fcBenchPacerWait(rt, &pacer);
            }
            tb376fcBenchEmitPhase(
                rt, TB376FC_BENCH_PHASE_RELEASE, TB376FC_BENCH_SUBSTEP_PAN_2F,
                (uint16_t)rep, UINT16_C(0));
            tb376fcBenchEmitDual(
                rt, px - dualSep, py, px + dualSep, py,
                TB376FC_BENCH_TOUCH_RELEASE, UINT8_C(0));
            if (!tb376fcBenchCheckStop(rt)) {
                tb376fcBenchEmitPhase(
                    rt, TB376FC_BENCH_PHASE_INERTIA, TB376FC_BENCH_SUBSTEP_PAN_2F,
                    (uint16_t)rep, UINT16_C(0));
            }
            tb376fcBenchSleep(rt, 220U);
        }
        if (tb376fcBenchCheckStop(rt)) {
            break;
        }

        /* 3. Continuous 1-finger diamond pan loop (keeps canvas centered overall) */
        {
            Tb376fcBenchPacer pacer;
            const int32_t vx[5] = { cx - panDx, cx, cx + panDx, cx, cx - panDx };
            const int32_t vy[5] = { cy, cy - panDy, cy, cy + panDy, cy };
            uint8_t tid = tb376fcBenchAllocTid(rt);
            int32_t curX = vx[0];
            int32_t curY = vy[0];
            uint32_t leg = 0U;
            tb376fcBenchPacerBegin(rt, &pacer, TB376FC_BENCH_STEP_MS);
            tb376fcBenchEmitPhase(
                rt, TB376FC_BENCH_PHASE_DOWN, TB376FC_BENCH_SUBSTEP_PAN_1F_DIAMOND,
                (uint16_t)rep, UINT16_C(0));
            tb376fcBenchEmitSingle(rt, tid, curX, curY, TB376FC_BENCH_TOUCH_ENTER, UINT8_C(1), UINT8_C(0));
            tb376fcBenchPacerWait(rt, &pacer);
            if (!tb376fcBenchCheckStop(rt)) {
                tb376fcBenchEmitPhase(
                    rt, TB376FC_BENCH_PHASE_DRAG, TB376FC_BENCH_SUBSTEP_PAN_1F_DIAMOND,
                    (uint16_t)rep, UINT16_C(0));
            }
            for (leg = 0U; leg < 4U && !tb376fcBenchCheckStop(rt); ++leg) {
                for (s = 1U; s <= 35U; ++s) {
                    if (tb376fcBenchCheckStop(rt)) {
                        break;
                    }
                    curX = tb376fcBenchLerp(vx[leg], vx[leg + 1U], s, 35U);
                    curY = tb376fcBenchLerp(vy[leg], vy[leg + 1U], s, 35U);
                    tb376fcBenchEmitSingle(rt, tid, curX, curY, TB376FC_BENCH_TOUCH_MOVE, UINT8_C(1), UINT8_C(0));
                    tb376fcBenchPacerWait(rt, &pacer);
                }
            }
            tb376fcBenchEmitPhase(
                rt, TB376FC_BENCH_PHASE_RELEASE, TB376FC_BENCH_SUBSTEP_PAN_1F_DIAMOND,
                (uint16_t)rep, UINT16_C(0));
            tb376fcBenchEmitSingle(rt, tid, curX, curY, TB376FC_BENCH_TOUCH_RELEASE, UINT8_C(0), UINT8_C(0));
            if (!tb376fcBenchCheckStop(rt)) {
                tb376fcBenchEmitPhase(
                    rt, TB376FC_BENCH_PHASE_INERTIA, TB376FC_BENCH_SUBSTEP_PAN_1F_DIAMOND,
                    (uint16_t)rep, UINT16_C(0));
            }
            tb376fcBenchSleep(rt, 250U);
        }
    }
}

/* ============================================================================
 * Public Scenario & Profile Dispatchers
 * ============================================================================ */
static inline int tb376fcBenchRunScenarioInternal(
    Tb376fcBenchRuntime *rt,
    uint32_t scenarioId,
    uint32_t profileId) {
    uint32_t startMs = 0U;
    uint32_t elapsedMs = 0U;
    uint64_t startAux = 0ULL;
    uint64_t endAux = 0ULL;
    if (!rt || scenarioId < TB376FC_BENCH_SCENARIO_HOME_SWIPE ||
        scenarioId > TB376FC_BENCH_SCENARIO_MAX) {
        return -1;
    }
    if (tb376fcBenchCheckStop(rt)) {
        return 0;
    }
    startMs = rt->stats ? rt->stats->simulatedMs : 0U;
    rt->scenarioStartMs = startMs;
    rt->currentScenarioId = scenarioId;
    rt->inScenario = UINT8_C(1);
    startAux = (((uint64_t)profileId) << 32U) | (uint64_t)tb376fcBenchScenarioNominalMs(scenarioId);
    tb376fcBenchEmitMarker(rt, scenarioId, TB376FC_BENCH_MARKER_START, startAux);

    switch (scenarioId) {
        case TB376FC_BENCH_SCENARIO_HOME_SWIPE:
            tb376fcBenchExecHomeSwipe(rt);
            break;
        case TB376FC_BENCH_SCENARIO_CONTROL_CENTER:
            tb376fcBenchExecControlCenter(rt);
            break;
        case TB376FC_BENCH_SCENARIO_TODAY_VIEW:
            tb376fcBenchExecTodayView(rt);
            break;
        case TB376FC_BENCH_SCENARIO_MULTITASK_SWITCH:
            tb376fcBenchExecMultitaskSwitch(rt);
            break;
        case TB376FC_BENCH_SCENARIO_VERTICAL_SCROLL:
            tb376fcBenchExecVerticalScroll(rt);
            break;
        case TB376FC_BENCH_SCENARIO_PINCH_PAN:
            tb376fcBenchExecPinchPan(rt);
            break;
        default:
            rt->inScenario = UINT8_C(0);
            rt->currentScenarioId = TB376FC_BENCH_SCENARIO_NONE;
            return -1;
    }

    elapsedMs = (rt->stats && rt->stats->simulatedMs >= startMs)
                    ? (rt->stats->simulatedMs - startMs)
                    : 0U;
    endAux = (((uint64_t)((rt->stats && rt->stats->aborted) ? 1U : 0U)) << 56U) |
             (((uint64_t)profileId) << 32U) |
             (uint64_t)elapsedMs;
    tb376fcBenchEmitMarker(rt, scenarioId, TB376FC_BENCH_MARKER_END, endAux);
    rt->inScenario = UINT8_C(0);
    rt->currentScenarioId = TB376FC_BENCH_SCENARIO_NONE;
    if (rt->stats) {
        rt->stats->scenariosRun += 1U;
    }
    return 0;
}

static inline int tb376fcBenchRunProfile(
    const Tb376fcBenchOps *ops,
    uint32_t profile,
    Tb376fcBenchRunStats *statsOut) {
    Tb376fcBenchRunStats localStats;
    Tb376fcBenchRuntime rt;
    uint32_t singleScenario = TB376FC_BENCH_SCENARIO_NONE;

    localStats.profile = profile;
    localStats.scenariosRun = 0U;
    localStats.framesEmitted = 0U;
    localStats.multiTouchFrames = 0U;
    localStats.edgeSwipeFrames = 0U;
    localStats.markersEmitted = 0U;
    localStats.phaseMarkersEmitted = 0U;
    localStats.simulatedMs = 0U;
    localStats.pacedSteps = 0U;
    localStats.pacerResyncs = 0U;
    localStats.pacerLateSteps = 0U;
    localStats.aborted = 0U;
    localStats.dockSettingsX = 0;
    localStats.dockSettingsY = 0;
    localStats.coordDigest = TB376FC_BENCH_DIGEST_INIT;
    localStats.scenarioCoordDigest = TB376FC_BENCH_DIGEST_INIT;

    if (!ops || !ops->emitFrame || !tb376fcBenchIsSupportedProfile(profile)) {
        if (statsOut) {
            *statsOut = localStats;
        }
        return -1;
    }

    rt.ops = ops;
    rt.stats = &localStats;
    rt.vpW = (ops->vpW >= 1000U) ? ops->vpW : TB376FC_BENCH_DEFAULT_VP_W;
    rt.vpH = (ops->vpH >= 1000U) ? ops->vpH : TB376FC_BENCH_DEFAULT_VP_H;
    rt.dispW = (ops->dispW >= 1000U) ? ops->dispW : rt.vpW;
    rt.dispH = (ops->dispH >= 1000U) ? ops->dispH : rt.vpH;
    rt.profileId = profile;
    rt.currentScenarioId = TB376FC_BENCH_SCENARIO_NONE;
    rt.nextTid = UINT8_C(1);
    rt.inScenario = UINT8_C(0);
    rt.scenarioStartMs = 0U;

    tb376fcBenchComputeDockSettingsTouch(
        rt.dispW, rt.dispH, rt.vpW, rt.vpH,
        &localStats.dockSettingsX, &localStats.dockSettingsY);

    singleScenario = tb376fcBenchProfileToScenario(profile);
    if (singleScenario != TB376FC_BENCH_SCENARIO_NONE) {
        (void)tb376fcBenchRunScenarioInternal(&rt, singleScenario, profile);
    } else if (profile == TB376FC_BENCH_PROFILE_FULL_SUITE ||
               profile == TB376FC_BENCH_PROFILE_PURE_SUITE) {
        const uint32_t kSuiteOrder[5] = {
            TB376FC_BENCH_SCENARIO_HOME_SWIPE,
            TB376FC_BENCH_SCENARIO_CONTROL_CENTER,
            TB376FC_BENCH_SCENARIO_TODAY_VIEW,
            TB376FC_BENCH_SCENARIO_MULTITASK_SWITCH,
            TB376FC_BENCH_SCENARIO_VERTICAL_SCROLL
        };
        uint32_t idx = 0U;
        for (idx = 0U; idx < 5U && !tb376fcBenchCheckStop(&rt); ++idx) {
            const uint32_t sid = kSuiteOrder[idx];
            if (sid == TB376FC_BENCH_SCENARIO_VERTICAL_SCROLL &&
                profile == TB376FC_BENCH_PROFILE_FULL_SUITE) {
                /* Deterministically return to Home Screen + settle before tapping Dock[0]. */
                tb376fcBenchReturnHome(&rt, TB376FC_BENCH_HOME_RETURN_SETTLE_MS);
                if (!tb376fcBenchCheckStop(&rt)) {
                    /* Open offline Settings via fixed point-space Dock[0] outside Scenario 5 timing markers. */
                    int32_t dockX = 0;
                    int32_t dockY = 0;
                    tb376fcBenchComputeDockSettingsTouch(
                        rt.dispW, rt.dispH, rt.vpW, rt.vpH, &dockX, &dockY);
                    tb376fcBenchTapEx(
                        &rt, dockX, dockY,
                        TB376FC_BENCH_SUBSTEP_SUITE_SETTINGS_TAP, (uint16_t)idx);
                    if (!tb376fcBenchCheckStop(&rt)) {
                        tb376fcBenchEmitPhase(
                            &rt, TB376FC_BENCH_PHASE_TRANSITION,
                            TB376FC_BENCH_SUBSTEP_SUITE_SETTINGS_TAP,
                            (uint16_t)idx, UINT16_C(0));
                    }
                    tb376fcBenchSleep(&rt, TB376FC_BENCH_SETTINGS_OPEN_SETTLE_MS);
                }
            }
            if (tb376fcBenchCheckStop(&rt)) {
                break;
            }
            (void)tb376fcBenchRunScenarioInternal(&rt, sid, profile);
            if (sid == TB376FC_BENCH_SCENARIO_VERTICAL_SCROLL &&
                profile == TB376FC_BENCH_PROFILE_FULL_SUITE &&
                !tb376fcBenchCheckStop(&rt)) {
                /* Return cleanly to Home Screen after Scenario 5 END marker. */
                tb376fcBenchReturnHome(&rt, TB376FC_BENCH_SETTINGS_CLOSE_SETTLE_MS);
            } else if (idx + 1U < 5U && !tb376fcBenchCheckStop(&rt)) {
                tb376fcBenchEmitPhase(
                    &rt, TB376FC_BENCH_PHASE_IDLE,
                    TB376FC_BENCH_SUBSTEP_SUITE_SETTLE,
                    (uint16_t)idx, UINT16_C(0));
                tb376fcBenchSleep(&rt, TB376FC_BENCH_INTER_SCENARIO_SETTLE_MS);
            }
        }
    }

    if (statsOut) {
        *statsOut = localStats;
    }
    return 0;
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* TB376FC_BENCH_GESTURES_H */
