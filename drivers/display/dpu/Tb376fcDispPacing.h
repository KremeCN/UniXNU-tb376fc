/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / DPU 9.2)
 * Display Frame Pacing, Per-Surface Write-Fence Selection, VBlank Phase
 * Alignment, Early-Retire Policy, and PerfTrace Event Packing Core.
 *
 * Strictly freestanding ISO C11 (-pedantic) + C++17 compatible:
 *   - 0 FP/SIMD (-mgeneral-regs-only safe)
 *   - 0 dynamic allocation, 0 libc builtins
 *   - 0 impact on NativeLegacyDisplay class layout (file-scope POD state only)
 */
#ifndef TB376FC_DISP_PACING_H
#define TB376FC_DISP_PACING_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "Tb376fcDisplayCore.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 1. Per-Surface Write-Fence ABI & Multi-Pass Blur-Safe Selection Engine
 * ============================================================================ */
#ifndef NATIVE_ADRENO_SURFACE_FENCE_INFO_DEFINED
#define NATIVE_ADRENO_SURFACE_FENCE_INFO_DEFINED 1
struct NativeAdrenoSurfaceFenceInfo {
    uint32_t global_submitted;
    uint32_t global_retired;
    uint32_t ring_done[2];
    uint32_t surf_target[2];   /* highest submitted fence writing this surface per ring (0 = none) */
    uint32_t recovery_epoch;   /* increments on GPU recovery -> force fail-closed global fallback */
    uint32_t detail_state;     /* 0=notpub, 1=trylock_busy, 2=ok, 3=unknown */
    uint32_t flags;            /* bit0=fallback_global, bit1=matched_r0, bit2=matched_r1, bit3=preempt */
};
#endif

#define TB376FC_DISP_SFI_FLAG_FALLBACK_GLOBAL  (UINT32_C(1) << 0)
#define TB376FC_DISP_SFI_FLAG_MATCHED_R0       (UINT32_C(1) << 1)
#define TB376FC_DISP_SFI_FLAG_MATCHED_R1       (UINT32_C(1) << 2)
#define TB376FC_DISP_SFI_FLAG_PREEMPT_ON       (UINT32_C(1) << 3)

typedef struct Tb376fcDispSwapFenceState {
    uint32_t targetFence;
    uint32_t ringTarget[2];
    uint32_t recoveryEpoch;
    uint8_t  captured;
    uint8_t  usingSurface;
    uint8_t  caughtLatePass;
    uint8_t  promotedLateSurfaceWrite;
    uint8_t  fallbackGlobal;
    uint8_t  savedOvershoot;
    uint8_t  reserved[2];
} Tb376fcDispSwapFenceState;

static inline bool tb376fcDispFenceReached(uint32_t retired, uint32_t target) {
    return (int32_t)(retired - target) >= 0;
}

static inline bool tb376fcDispFenceIsNewer(uint32_t a, uint32_t b) {
    return (int32_t)(a - b) > 0;
}

static inline uint32_t tb376fcDispFenceMaxNonZero(uint32_t a, uint32_t b) {
    if (a == 0U) return b;
    if (b == 0U) return a;
    return tb376fcDispFenceIsNewer(a, b) ? a : b;
}

static inline void tb376fcDispSwapFenceReset(Tb376fcDispSwapFenceState *st) {
    if (st == NULL) return;
    st->targetFence              = 0U;
    st->ringTarget[0]            = 0U;
    st->ringTarget[1]            = 0U;
    st->recoveryEpoch            = 0U;
    st->captured                 = 0U;
    st->usingSurface             = 0U;
    st->caughtLatePass           = 0U;
    st->promotedLateSurfaceWrite = 0U;
    st->fallbackGlobal           = 0U;
    st->savedOvershoot           = 0U;
    st->reserved[0]              = 0U;
    st->reserved[1]              = 0U;
}

/*
 * Evaluate GPU write completion for a pending swap targeting a specific IOSurface.
 *
 * Guarantees:
 *   1. No fence overshoot to frame N+1: when KMD provides complete per-surface
 *      write tracking (FALLBACK_GLOBAL == 0) and a new write fence targeting THIS
 *      surface has arrived (surfMax > prevSlotFence), waits ONLY on this surface's
 *      write fence rather than global clientLastFence.
 *   2. Multi-pass blur correctness:
 *      (a) If no new write targeting THIS surface has reached KMD yet (surfMax == 0
 *          or surfMax <= prevSlotFence, e.g. final blur CB still on async Metal
 *          encode thread), fails closed to monotonic global compositor fence.
 *      (b) While waiting for an earlier write to THIS surface, if a newer late
 *          blur/composite write targeting THIS EXACT surface arrives, promotes
 *          targetFence dynamically without being affected by N+1 writes to other
 *          surfaces.
 *      (c) If GPU recovery occurs mid-wait (recovery_epoch changes) or KMD reports
 *          FALLBACK_GLOBAL, fails closed to global compositor fence.
 */
static inline void tb376fcDispSwapFenceEvaluate(
    Tb376fcDispSwapFenceState *st,
    bool hasSurfaceInfo,
    const struct NativeAdrenoSurfaceFenceInfo *sfi,
    bool hasPrevSlotFence,
    uint32_t prevSlotFence,
    bool hasValFloor,
    uint32_t valFloor,
    uint32_t globalSubmitted,
    uint32_t globalRetired,
    bool *outReady,
    uint32_t *outWatchTarget) {
    bool ready = false;
    uint32_t watchTarget = globalSubmitted;

    if (st == NULL) {
        ready = tb376fcDispFenceReached(globalRetired, globalSubmitted);
        if (outReady != NULL) *outReady = ready;
        if (outWatchTarget != NULL) *outWatchTarget = watchTarget;
        return;
    }

    if (st->captured == 0U) {
        bool canUseSurface = false;
        uint32_t surfMax = 0U;
        if (hasSurfaceInfo && sfi != NULL &&
            (sfi->flags & TB376FC_DISP_SFI_FLAG_FALLBACK_GLOBAL) == 0U) {
            surfMax = tb376fcDispFenceMaxNonZero(sfi->surf_target[0], sfi->surf_target[1]);
            if (surfMax != 0U &&
                (!hasPrevSlotFence || tb376fcDispFenceIsNewer(surfMax, prevSlotFence))) {
                canUseSurface = true;
            }
        }

        if (canUseSurface) {
            st->captured       = 1U;
            st->usingSurface   = 1U;
            st->fallbackGlobal = 0U;
            st->ringTarget[0]  = sfi->surf_target[0];
            st->ringTarget[1]  = sfi->surf_target[1];
            st->targetFence    = surfMax;
            st->recoveryEpoch  = sfi->recovery_epoch;
            if (hasValFloor && tb376fcDispFenceIsNewer(surfMax, valFloor)) {
                st->caughtLatePass = 1U;
            }
            if (tb376fcDispFenceIsNewer(globalSubmitted, surfMax)) {
                st->savedOvershoot = 1U;
            }
        } else {
            bool caughtLate = false;
            const uint32_t tgt = tb376fcDispSelectSwapFenceTarget(
                globalSubmitted, hasValFloor, valFloor, &caughtLate);
            st->captured       = 1U;
            st->usingSurface   = 0U;
            st->fallbackGlobal = 1U;
            st->ringTarget[0]  = 0U;
            st->ringTarget[1]  = 0U;
            st->targetFence    = tgt;
            st->caughtLatePass = caughtLate ? 1U : 0U;
            st->recoveryEpoch  = (hasSurfaceInfo && sfi != NULL) ? sfi->recovery_epoch : 0U;
        }
    } else if (st->usingSurface != 0U) {
        if (!hasSurfaceInfo || sfi == NULL ||
            (sfi->flags & TB376FC_DISP_SFI_FLAG_FALLBACK_GLOBAL) != 0U ||
            sfi->recovery_epoch != st->recoveryEpoch) {
            st->usingSurface   = 0U;
            st->fallbackGlobal = 1U;
            st->targetFence    = tb376fcDispFenceMaxNonZero(st->targetFence, globalSubmitted);
        } else {
            for (unsigned r = 0U; r < 2U; ++r) {
                const uint32_t sf = sfi->surf_target[r];
                if (sf != 0U &&
                    (st->ringTarget[r] == 0U || tb376fcDispFenceIsNewer(sf, st->ringTarget[r]))) {
                    st->ringTarget[r]            = sf;
                    st->promotedLateSurfaceWrite = 1U;
                    st->caughtLatePass           = 1U;
                }
            }
            st->targetFence = tb376fcDispFenceMaxNonZero(st->ringTarget[0], st->ringTarget[1]);
        }
    }

    if (st->usingSurface != 0U && hasSurfaceInfo && sfi != NULL) {
        const bool r0Ok = (st->ringTarget[0] == 0U) ||
                          tb376fcDispFenceReached(sfi->ring_done[0], st->ringTarget[0]);
        const bool r1Ok = (st->ringTarget[1] == 0U) ||
                          tb376fcDispFenceReached(sfi->ring_done[1], st->ringTarget[1]);
        ready = r0Ok && r1Ok;
    } else {
        ready = tb376fcDispFenceReached(globalRetired, st->targetFence);
    }

    watchTarget = st->targetFence;
    if (outReady != NULL) *outReady = ready;
    if (outWatchTarget != NULL) *outWatchTarget = watchTarget;
}

/* ============================================================================
 * 2. Hardware-Anchored VBlank Phase Alignment & Period Estimation
 * ============================================================================ */
static inline int64_t tb376fcDispSignedCircularDelta(uint32_t a, uint32_t b, uint32_t mod) {
    if (mod == 0U) return 0;
    int64_t d = (int64_t)a - (int64_t)b;
    const int64_t half = (int64_t)(mod / 2U);
    if (d >= half) d -= (int64_t)mod;
    if (d < -half) d += (int64_t)mod;
    return d;
}

static inline uint32_t tb376fcDispComputeTargetVsyncLine(
    uint32_t hwLatchLine,
    int32_t vsyncPhaseUs,
    uint32_t hwVtotal,
    uint32_t periodUs) {
    if (hwVtotal == 0U) return 0U;
    const uint32_t baseLine = hwLatchLine % hwVtotal;
    if (periodUs == 0U || vsyncPhaseUs == 0) {
        return baseLine;
    }
    int64_t phaseLines = ((int64_t)vsyncPhaseUs * (int64_t)hwVtotal) / (int64_t)periodUs;
    phaseLines %= (int64_t)hwVtotal;
    int64_t targetSigned = (int64_t)baseLine + phaseLines;
    while (targetSigned < 0) targetSigned += (int64_t)hwVtotal;
    return (uint32_t)(targetSigned % (int64_t)hwVtotal);
}

/*
 * Back-project a software timer wakeup (nowTicks, contNowTicks) onto the exact
 * physical DPU VBlank/target line read from INTF1_LINE_COUNT.
 *
 * Only shifts backward (when software dispatch occurred after the hardware edge,
 * clamped to <= periodTicks / 4) and enforces strict monotonicity (> lastReportedTicks).
 */
static inline void tb376fcDispComputeAnchoredVblankTimestamps(
    uint64_t nowTicks,
    uint64_t contNowTicks,
    uint32_t curLine,
    uint32_t targetLine,
    uint32_t hwVtotal,
    uint64_t periodTicks,
    bool calibrated,
    uint64_t lastReportedTicks,
    uint64_t *outMonoTicks,
    uint64_t *outContTicks,
    int32_t *outLineErr) {
    uint64_t mono = nowTicks;
    uint64_t cont = contNowTicks;
    int32_t err = 0;

    if (calibrated && hwVtotal > 0U && periodTicks > 0ULL &&
        curLine < hwVtotal && targetLine < hwVtotal) {
        const int64_t lineErr = tb376fcDispSignedCircularDelta(curLine, targetLine, hwVtotal);
        err = (int32_t)lineErr;
        if (lineErr > 0) {
            uint64_t shiftTicks = ((uint64_t)lineErr * periodTicks) / (uint64_t)hwVtotal;
            const uint64_t maxShift = periodTicks / 4ULL;
            if (shiftTicks > maxShift) {
                shiftTicks = maxShift;
            }
            if (shiftTicks > mono) {
                shiftTicks = 0ULL;
            }
            if (shiftTicks > cont) {
                shiftTicks = cont;
            }
            if (lastReportedTicks > 0ULL && (mono - shiftTicks) <= lastReportedTicks) {
                if (nowTicks > lastReportedTicks) {
                    const uint64_t clampedMono = lastReportedTicks + 1ULL;
                    shiftTicks = nowTicks - clampedMono;
                    if (shiftTicks > cont) shiftTicks = 0ULL;
                } else {
                    shiftTicks = 0ULL;
                }
            }
            mono = nowTicks - shiftTicks;
            cont = contNowTicks - shiftTicks;
        }
    }

    if (outMonoTicks != NULL) *outMonoTicks = mono;
    if (outContTicks != NULL) *outContTicks = cont;
    if (outLineErr != NULL) *outLineErr = err;
}

/*
 * Compute an immediate hardware-phase-snapped initial VSync timer deadline
 * for armVsync() so cold boot and display wake lock to physical VBlank on
 * tick #1 instead of spending 4-8 frames pulling in from a random phase.
 */
static inline uint64_t tb376fcDispComputeInitialVsyncDeadline(
    uint64_t nowTicks,
    uint32_t curLine,
    uint32_t targetLine,
    uint32_t hwVtotal,
    uint64_t periodTicks,
    bool hwCountersValid) {
    if (!hwCountersValid || hwVtotal == 0U || periodTicks == 0ULL ||
        curLine >= hwVtotal || targetLine >= hwVtotal) {
        return nowTicks + periodTicks;
    }
    const uint32_t remLines = (targetLine >= curLine)
        ? (targetLine - curLine)
        : (hwVtotal - (curLine - targetLine));
    uint64_t remTicks = ((uint64_t)remLines * periodTicks) / (uint64_t)hwVtotal;
    const uint64_t minLead = periodTicks / 4ULL;
    if (remTicks < minLead) {
        remTicks += periodTicks;
    }
    return nowTicks + remTicks;
}

/*
 * Shared +/-5% sanity-checked 7/8 EMA hardware refresh period estimator
 * callable from both vsyncTick() and calibrateHwLatch() (so hwPeriodTicks
 * stays locked to the physical DSI/INTF1 oscillator even when no selector-72
 * vsync client is registered).
 */
static inline uint64_t tb376fcDispEstimatePeriodTicks(
    uint32_t prevFrame,
    uint32_t prevLine,
    uint64_t prevTicks,
    uint32_t curFrame,
    uint32_t curLine,
    uint64_t curTicks,
    uint32_t hwVtotal,
    uint64_t nominalInterval,
    uint64_t prevPeriodTicks) {
    if (hwVtotal == 0U || nominalInterval == 0ULL || curTicks <= prevTicks ||
        prevLine >= hwVtotal || curLine >= hwVtotal) {
        return prevPeriodTicks;
    }
    const uint32_t dFrames = curFrame - prevFrame;
    if (dFrames > 16U) {
        return prevPeriodTicks;
    }
    const int64_t dLinesSigned =
        ((int64_t)dFrames * (int64_t)hwVtotal) + (int64_t)curLine - (int64_t)prevLine;
    const uint64_t dt = curTicks - prevTicks;
    if (dLinesSigned < (int64_t)(hwVtotal / 2U) ||
        dLinesSigned > (int64_t)((uint64_t)hwVtotal * 16ULL) ||
        dt >= (UINT64_C(1) << 44)) {
        return prevPeriodTicks;
    }
    const uint64_t meas = (dt * (uint64_t)hwVtotal) / (uint64_t)dLinesSigned;
    const uint64_t lo = (nominalInterval * 95ULL) / 100ULL;
    const uint64_t hi = (nominalInterval * 105ULL) / 100ULL;
    if (meas < lo || meas > hi) {
        return prevPeriodTicks;
    }
    return (prevPeriodTicks != 0ULL) ? ((prevPeriodTicks * 7ULL + meas + 4ULL) / 8ULL) : meas;
}

/*
 * Reject multi-millisecond coarse-sleep overshoot samples from corrupting
 * hwLatchLine once initial fine-poll calibration has converged.
 */
static inline bool tb376fcDispShouldAcceptLatchCalibration(
    bool hwLatchCalibrated,
    uint32_t lastPollDelayUs,
    uint32_t finePollUs) {
    if (!hwLatchCalibrated) {
        return true;
    }
    return lastPollDelayUs <= finePollUs;
}

/* ============================================================================
 * 3. VBlank-Deadline-Aware Fence Backup Poll Scheduler
 * ============================================================================ */
#define TB376FC_DISP_FENCE_FINE_POLL_US        UINT32_C(100)
#define TB376FC_DISP_FENCE_IRQ_BACKUP_MAX_US   UINT32_C(1500)
#define TB376FC_DISP_FENCE_DEADLINE_WINDOW_US  UINT32_C(1500)
#define TB376FC_DISP_FENCE_DEADLINE_POLL_US    UINT32_C(250)

static inline uint32_t tb376fcDispComputeFenceBackupPollUs(
    bool hasIrqWake,
    uint32_t curLine,
    uint32_t hwLatchLine,
    uint32_t hwVtotal,
    uint32_t periodUs,
    bool calibrated,
    uint32_t guardLines) {
    if (!hasIrqWake) {
        return TB376FC_DISP_FENCE_FINE_POLL_US;
    }
    if (!calibrated || hwVtotal == 0U ||
        periodUs <= TB376FC_DISP_FENCE_DEADLINE_WINDOW_US ||
        curLine >= hwVtotal || hwLatchLine >= hwVtotal) {
        return TB376FC_DISP_FENCE_IRQ_BACKUP_MAX_US;
    }
    const uint32_t g = guardLines % hwVtotal;
    const uint32_t commitLine = (hwLatchLine >= g)
        ? (hwLatchLine - g)
        : (hwVtotal - (g - hwLatchLine));
    const uint32_t remLines = (commitLine >= curLine)
        ? (commitLine - curLine)
        : (hwVtotal - (curLine - commitLine));
    const uint64_t remUs = ((uint64_t)remLines * (uint64_t)periodUs) / (uint64_t)hwVtotal;
    if (remUs <= (uint64_t)TB376FC_DISP_FENCE_DEADLINE_WINDOW_US) {
        uint32_t halfRem = (uint32_t)(remUs / 2ULL);
        if (halfRem < TB376FC_DISP_FENCE_FINE_POLL_US) {
            return TB376FC_DISP_FENCE_FINE_POLL_US;
        }
        if (halfRem > TB376FC_DISP_FENCE_DEADLINE_POLL_US) {
            return TB376FC_DISP_FENCE_DEADLINE_POLL_US;
        }
        return halfRem;
    }
    if (remUs <= (uint64_t)(TB376FC_DISP_FENCE_DEADLINE_WINDOW_US + TB376FC_DISP_FENCE_IRQ_BACKUP_MAX_US)) {
        const uint32_t toWindow = (uint32_t)(remUs - (uint64_t)(TB376FC_DISP_FENCE_DEADLINE_WINDOW_US - TB376FC_DISP_FENCE_DEADLINE_POLL_US));
        if (toWindow < TB376FC_DISP_FENCE_DEADLINE_POLL_US) {
            return TB376FC_DISP_FENCE_DEADLINE_POLL_US;
        }
        if (toWindow > TB376FC_DISP_FENCE_IRQ_BACKUP_MAX_US) {
            return TB376FC_DISP_FENCE_IRQ_BACKUP_MAX_US;
        }
        return toWindow;
    }
    return TB376FC_DISP_FENCE_IRQ_BACKUP_MAX_US;
}

/* ============================================================================
 * 4. Early-Retire Policy Decision Helpers (Modes 0 / 1 / 2 / 3)
 * ============================================================================ */
static inline bool tb376fcDispAllowEarlyMode1Policy(
    uint32_t earlyMode,
    bool useCountOk,
    bool extDpActive,
    bool pinned,
    int shownSlot,
    int newSlot,
    bool hasShownSurface) {
    if (earlyMode < 1U || !useCountOk || extDpActive || !pinned) {
        return false;
    }
    if (shownSlot < 0 || newSlot < 0 || shownSlot == newSlot || !hasShownSurface) {
        return false;
    }
    return true;
}

static inline bool tb376fcDispAllowEarlyMode2Policy(
    uint32_t earlyMode,
    bool useCountOk,
    bool extDpActive,
    int shownSlot,
    int newSlot,
    bool hasShownSurface,
    uint32_t validatedDepth,
    bool hasFreeOtherSlot,
    uint32_t lastFenceOutstanding,
    uint32_t lastFrameGpuWaitUs,
    uint32_t emaGpuWaitUs) {
    if (!useCountOk || extDpActive) {
        return false;
    }
    if (shownSlot < 0 || newSlot < 0 || shownSlot == newSlot || !hasShownSurface) {
        return false;
    }
    if (earlyMode == 2U) {
        return true;
    }
    if (earlyMode != 3U) {
        return false;
    }
    return (validatedDepth <= 1U) &&
           hasFreeOtherSlot &&
           (lastFenceOutstanding <= 2U) &&
           (lastFrameGpuWaitUs <= 9500U) &&
           (emaGpuWaitUs <= 8500U);
}

/* ============================================================================
 * 5. PerfTrace Binary Ring Packing Helpers (DPU Events 11, 12, 13)
 *    Locked against Tb376fcPerfTrace ABI (zero overhead when disabled).
 * ============================================================================ */
#define TB376FC_DISP_PERF_EVT_VALIDATE    UINT16_C(11)
#define TB376FC_DISP_PERF_EVT_FLIP_SUBMIT UINT16_C(12)
#define TB376FC_DISP_PERF_EVT_LATCH       UINT16_C(13)

static inline uint32_t tb376fcDispCompactSurfaceId(uint64_t surfaceKey) {
    if (surfaceKey == 0ULL) return 0U;
    uint64_t x = surfaceKey ^ (surfaceKey >> 33U);
    x *= UINT64_C(0xff51afd7ed558ccd);
    x ^= (x >> 33U);
    const uint32_t id = (uint32_t)(x & UINT64_C(0xffffffff));
    return (id != 0U) ? id : 1U;
}

static inline uint16_t tb376fcDispPackValidateFlags(
    uint32_t cpuId,
    bool accepted,
    uint32_t valDepth,
    uint32_t reason) {
    return (uint16_t)((cpuId & 0x0FU) |
                      (accepted ? 0x0100U : 0U) |
                      ((valDepth & 0x0FU) << 9U) |
                      ((reason & 0x07U) << 13U));
}

static inline uint64_t tb376fcDispPackValidateAux(
    uint32_t surfaceId32,
    uint32_t dpuFrameCount,
    uint32_t scanline) {
    return ((uint64_t)surfaceId32 << 32U) |
           ((uint64_t)(dpuFrameCount & 0xFFFFU) << 16U) |
           (uint64_t)(scanline & 0xFFFFU);
}

static inline uint16_t tb376fcDispPackFlipFlags(
    uint32_t cpuId,
    int slot,
    uint32_t earlyMode,
    bool usedSurfaceFence,
    bool caughtLate,
    bool vblankSpun) {
    const uint32_t slotBits = (slot >= 0) ? ((uint32_t)slot & 0x07U) : 0x07U;
    return (uint16_t)((cpuId & 0x0FU) |
                      (slotBits << 8U) |
                      ((earlyMode & 0x03U) << 11U) |
                      (usedSurfaceFence ? 0x2000U : 0U) |
                      (caughtLate ? 0x4000U : 0U) |
                      (vblankSpun ? 0x8000U : 0U));
}

static inline uint64_t tb376fcDispPackFlipAux(
    uint32_t dpuFrameCount,
    uint32_t scanline,
    uint32_t gpuWaitUs) {
    return ((uint64_t)(dpuFrameCount & 0xFFFFU) << 48U) |
           ((uint64_t)(scanline & 0xFFFFU) << 32U) |
           (uint64_t)gpuWaitUs;
}

static inline uint16_t tb376fcDispPackLatchFlags(
    uint32_t cpuId,
    int shownSlot,
    bool wasEarly,
    bool timedOut,
    bool coarseUsed) {
    const uint32_t slotBits = (shownSlot >= 0) ? ((uint32_t)shownSlot & 0x07U) : 0x07U;
    return (uint16_t)((cpuId & 0x0FU) |
                      (slotBits << 8U) |
                      (wasEarly ? 0x0800U : 0U) |
                      (timedOut ? 0x1000U : 0U) |
                      (coarseUsed ? 0x2000U : 0U));
}

static inline uint64_t tb376fcDispPackLatchAux(
    uint32_t scanline,
    int32_t phaseErrLines,
    uint32_t latchWaitUs) {
    int32_t clampedErr = phaseErrLines;
    if (clampedErr > 32767) clampedErr = 32767;
    if (clampedErr < -32768) clampedErr = -32768;
    const uint16_t err16 = (uint16_t)(int16_t)clampedErr;
    return ((uint64_t)(scanline & 0xFFFFU) << 48U) |
           ((uint64_t)err16 << 32U) |
           (uint64_t)latchWaitUs;
}

/* ============================================================================
 * 6. DPU LLCC Scanout KMD Notification Policy
 * ============================================================================
 * When APPS_SMMU CB2 maps a new scanout surface in `directSlot()`:
 *   - LLCC disabled (`dpu-llcc == 0`): call `tb376fc_a825_mark_dpu_scanout_pa`
 *     to downgrade GPU PTE to NC (`attr=1`), clear `hasCacheable`, and flush once.
 *   - LLCC active (`dpu-llcc != 0`): call `tb376fc_a825_mark_dpu_scanout_llcc_pa`
 *     to clear `hasCacheable` + perform one initial clean/invalidate WITHOUT
 *     downgrading GPU PTE `attr=2` (WBWA-LLCC), preventing per-frame `0x7102`
 *     `dc civac` storms on cacheable scanout buffers while keeping CB2 WBWA+ISH
 *     coherent with GPU LLCC writes.
 */
enum {
    TB376FC_DISP_SCANOUT_NOTIFY_NONE          = 0U,
    TB376FC_DISP_SCANOUT_NOTIFY_DOWNGRADE_NC  = 1U,
    TB376FC_DISP_SCANOUT_NOTIFY_LLCC_NO_CACHE = 2U
};

static inline uint32_t tb376fcDispSelectScanoutKmdNotifyAction(
    bool mapPagesOk,
    uint32_t pageCount,
    uint64_t pa0,
    bool llccActive) {
    if (!mapPagesOk || pageCount == 0U || pa0 == 0ULL) {
        return TB376FC_DISP_SCANOUT_NOTIFY_NONE;
    }
    return llccActive ? TB376FC_DISP_SCANOUT_NOTIFY_LLCC_NO_CACHE
                      : TB376FC_DISP_SCANOUT_NOTIFY_DOWNGRADE_NC;
}

/* ============================================================================
 * 7. XNU Timer-Slop-Compensated Coarse Latch Delay
 * ============================================================================
 * XNU IOTimerEventSource::setTimeoutUS() schedules a kernel thread_call with
 * TIMER_CALL_SYS_NORMAL urgency, to which osfmk/arm/arm_timer.c applies
 * coalescing slop: `slop = min(delay >> 3, 1000 us)` (+12.5%, capped at 1 ms).
 * On early-frame 120 Hz flips (remUs ~ 6..8.3 ms), that +750..940 us slop
 * exceeded the naive 600 us lead, waking latchTimer +270..437 us AFTER VBlank
 * (dpu_latch_wait up to 8.74 ms). Pre-compensating for the exact XNU >> 3 /
 * 1000 us slop ceiling guarantees the coarse sleep always lands inside the
 * ~500 us pre-VBlank fine-poll approach window across 120 / 60 / 30 Hz.
 */
#define TB376FC_DISP_XNU_KT_SLOP_SHIFT       UINT32_C(3)    /* +12.5% (delay >> 3) */
#define TB376FC_DISP_XNU_KT_SLOP_MAX_US      UINT32_C(1000) /* 1 ms max KT slop */
#define TB376FC_DISP_LATCH_SLOP_LEAD_US      UINT32_C(500)  /* Pre-VBlank fine window */
#define TB376FC_DISP_LATCH_SLOP_MIN_REM_US   UINT32_C(900)  /* Min remUs for coarse sleep */
#define TB376FC_DISP_LATCH_SLOP_POST_EDGE_US UINT32_C(300)  /* Post-VBlank jitter fine zone */

static inline uint32_t tb376fcDispXnuKernelTimerMaxSlopUs(uint32_t delayUs) {
    const uint32_t slop = delayUs >> TB376FC_DISP_XNU_KT_SLOP_SHIFT;
    return (slop > TB376FC_DISP_XNU_KT_SLOP_MAX_US) ? TB376FC_DISP_XNU_KT_SLOP_MAX_US : slop;
}

static inline uint32_t tb376fcDispComputeSlopSafeLatchDelayUs(
    uint32_t curLine,
    uint32_t latchLine,
    uint32_t vtotal,
    uint32_t periodUs,
    bool calibrated) {
    if (!calibrated || vtotal == 0U ||
        periodUs <= (TB376FC_DISP_LATCH_SLOP_MIN_REM_US + TB376FC_DISP_LATCH_SLOP_POST_EDGE_US) ||
        curLine >= vtotal || latchLine >= vtotal) {
        return TB376FC_DISP_LATCH_FINE_POLL_US;
    }
    const uint32_t remLines = (latchLine >= curLine)
        ? (latchLine - curLine)
        : (vtotal - (curLine - latchLine));
    const uint64_t remUs64 = ((uint64_t)remLines * (uint64_t)periodUs) / (uint64_t)vtotal;
    if (remUs64 <= (uint64_t)TB376FC_DISP_LATCH_SLOP_MIN_REM_US) {
        return TB376FC_DISP_LATCH_FINE_POLL_US;
    }
    if (remUs64 > (uint64_t)(periodUs - TB376FC_DISP_LATCH_SLOP_POST_EDGE_US)) {
        return TB376FC_DISP_LATCH_FINE_POLL_US;
    }
    const uint64_t budgetUs = remUs64 - (uint64_t)TB376FC_DISP_LATCH_SLOP_LEAD_US;
    /* Solve s + min(s >> 3, 1000) <= budgetUs:
     *   - For budgetUs >= 9000 us, s >= 8000 us so slop saturates at 1000 us -> s = budgetUs - 1000.
     *   - For budgetUs <  9000 us, slop = s >> 3 <= s/8 -> s = (budgetUs * 8) / 9. */
    uint64_t sleepUs = (budgetUs >= (UINT64_C(9) * (uint64_t)TB376FC_DISP_XNU_KT_SLOP_MAX_US))
        ? (budgetUs - (uint64_t)TB376FC_DISP_XNU_KT_SLOP_MAX_US)
        : ((budgetUs * UINT64_C(8)) / UINT64_C(9));
    if (sleepUs < (uint64_t)TB376FC_DISP_LATCH_FINE_POLL_US) {
        return TB376FC_DISP_LATCH_FINE_POLL_US;
    }
    return (uint32_t)sleepUs;
}

/*
 * Frame-aware wrapper for armLatchTimer(): if INTF1_FRAME_COUNT already advanced past
 * latchPreFrame (e.g. a near-VBlank flip already crossed VBlank during retireSwap() IPC
 * before armLatchTimer() ran), never arm a coarse sleep across the next full frame!
 */
static inline uint32_t tb376fcDispComputeSlopSafeLatchDelayForFrameUs(
    uint32_t curFrame,
    uint32_t preFlipFrame,
    uint32_t curLine,
    uint32_t latchLine,
    uint32_t vtotal,
    uint32_t periodUs,
    bool calibrated) {
    if (curFrame != preFlipFrame) {
        return TB376FC_DISP_LATCH_FINE_POLL_US;
    }
    return tb376fcDispComputeSlopSafeLatchDelayUs(
        curLine, latchLine, vtotal, periodUs, calibrated);
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* TB376FC_DISP_PACING_H */
