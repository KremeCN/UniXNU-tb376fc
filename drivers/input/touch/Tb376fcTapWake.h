/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / Novatek NT36536)
 * Stage 3A — Pure-Integer Tap-to-Wake State Machine with Smart-Cover Interlock.
 *
 * Freestanding C11 -pedantic & C++17 compatible, 0 FP/SIMD, 0 dynamic allocation.
 */
#ifndef TB376FC_TAP_WAKE_H
#define TB376FC_TAP_WAKE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    TB376FC_TAP_WAKE_OFF    = 0U,
    TB376FC_TAP_WAKE_SINGLE = 1U, /* Default: native iPadOS single-tap wake */
    TB376FC_TAP_WAKE_DOUBLE = 2U  /* Optional: double-tap wake (tb376fc-tap-wake=2) */
};

#define TB376FC_TAP_WAKE_POST_SLEEP_GUARD_MS  UINT64_C(700)
#define TB376FC_TAP_WAKE_COOLDOWN_MS          UINT64_C(1200)
#define TB376FC_TAP_WAKE_COVER_OPEN_HOLDOFF_MS UINT64_C(600)
#define TB376FC_TAP_WAKE_MIN_MS              UINT64_C(10)
#define TB376FC_TAP_WAKE_MAX_MS              UINT64_C(350)
#define TB376FC_TAP_WAKE_MAX_MOVE_PX         UINT32_C(140)
#define TB376FC_TAP_WAKE_DOUBLE_GAP_MS       UINT64_C(450)
#define TB376FC_TAP_WAKE_DOUBLE_DIST_PX      UINT32_C(220)

typedef struct Tb376fcTapWakeState {
    uint32_t mode;
    uint8_t  panelWasPowered;
    uint8_t  tapActive;
    uint8_t  movedTooFar;
    uint8_t  multiFingerTainted;
    uint8_t  waitSecondTap;
    uint8_t  reserved[3];
    uint16_t downX;
    uint16_t downY;
    uint16_t firstTapX;
    uint16_t firstTapY;
    uint64_t panelOffSinceMs;
    uint64_t downMs;
    uint64_t firstTapUpMs;
    uint64_t lastWakeMs;
    uint32_t wakeCount;
    uint32_t coverBlockedCount;
    uint32_t coverHoldoffBlockedCount;
} Tb376fcTapWakeState;

static inline uint32_t tb376fcTapWakeAbsDiffU16(uint16_t a, uint16_t b) {
    return (a >= b) ? (uint32_t)(a - b) : (uint32_t)(b - a);
}

static inline void tb376fcTapWakeInit(Tb376fcTapWakeState *st, uint32_t mode) {
    if (!st) return;
    st->mode = (mode <= TB376FC_TAP_WAKE_DOUBLE) ? mode : TB376FC_TAP_WAKE_SINGLE;
    st->panelWasPowered = 1U;
    st->tapActive = 0U;
    st->movedTooFar = 0U;
    st->multiFingerTainted = 0U;
    st->waitSecondTap = 0U;
    st->reserved[0] = 0U;
    st->reserved[1] = 0U;
    st->reserved[2] = 0U;
    st->downX = 0U;
    st->downY = 0U;
    st->firstTapX = 0U;
    st->firstTapY = 0U;
    st->panelOffSinceMs = 0ULL;
    st->downMs = 0ULL;
    st->firstTapUpMs = 0ULL;
    st->lastWakeMs = 0ULL;
    st->wakeCount = 0U;
    st->coverBlockedCount = 0U;
    st->coverHoldoffBlockedCount = 0U;
}

static inline void tb376fcTapWakeSyncPower(Tb376fcTapWakeState *st, bool panelPowered, uint64_t nowMs) {
    if (!st) return;
    if (panelPowered) {
        st->panelWasPowered = 1U;
        st->tapActive = 0U;
        st->movedTooFar = 0U;
        st->multiFingerTainted = 0U;
        st->waitSecondTap = 0U;
    } else if (st->panelWasPowered != 0U) {
        st->panelWasPowered = 0U;
        st->panelOffSinceMs = nowMs;
        st->tapActive = 0U;
        st->movedTooFar = 0U;
        st->multiFingerTainted = 0U;
        st->waitSecondTap = 0U;
    }
}

static inline bool tb376fcTapWakeStepEx(
    Tb376fcTapWakeState *st,
    bool panelPowered,
    bool coverClosed,
    bool coverOpenHoldoff,
    uint8_t activeFingers,
    uint16_t x,
    uint16_t y,
    uint64_t nowMs,
    uint32_t *outDurMs) {
    if (!st) return false;
    if (outDurMs) *outDurMs = 0U;

    tb376fcTapWakeSyncPower(st, panelPowered, nowMs);
    if (panelPowered || st->mode == TB376FC_TAP_WAKE_OFF) {
        return false;
    }
    if (coverClosed) {
        if (activeFingers > 0U && !st->tapActive) {
            st->coverBlockedCount++;
        }
        st->tapActive = 0U;
        st->movedTooFar = 0U;
        st->waitSecondTap = 0U;
        return false;
    }
    if (coverOpenHoldoff) {
        if (activeFingers > 0U && !st->tapActive) {
            st->coverHoldoffBlockedCount++;
        }
        st->tapActive = 0U;
        st->movedTooFar = 0U;
        st->waitSecondTap = 0U;
        return false;
    }
    if (nowMs < st->panelOffSinceMs + TB376FC_TAP_WAKE_POST_SLEEP_GUARD_MS) {
        st->tapActive = 0U;
        st->waitSecondTap = 0U;
        return false;
    }
    if (st->lastWakeMs != 0ULL && nowMs < st->lastWakeMs + TB376FC_TAP_WAKE_COOLDOWN_MS) {
        st->tapActive = 0U;
        st->waitSecondTap = 0U;
        return false;
    }

    if (activeFingers > 1U) {
        st->multiFingerTainted = 1U;
        st->tapActive = 0U;
        st->movedTooFar = 0U;
        st->waitSecondTap = 0U;
        return false;
    }

    if (activeFingers == 1U) {
        if (st->multiFingerTainted != 0U) {
            return false;
        }
        if (st->tapActive == 0U) {
            st->tapActive = 1U;
            st->movedTooFar = 0U;
            st->downMs = nowMs;
            st->downX = x;
            st->downY = y;
        } else {
            if (tb376fcTapWakeAbsDiffU16(x, st->downX) > TB376FC_TAP_WAKE_MAX_MOVE_PX ||
                tb376fcTapWakeAbsDiffU16(y, st->downY) > TB376FC_TAP_WAKE_MAX_MOVE_PX) {
                st->movedTooFar = 1U;
            }
        }
        return false;
    }

    /* activeFingers == 0U: all fingers lifted */
    st->multiFingerTainted = 0U;
    if (st->tapActive == 0U) {
        return false;
    }
    st->tapActive = 0U;
    const uint64_t dur = (nowMs >= st->downMs) ? (nowMs - st->downMs) : 0ULL;
    if (st->movedTooFar != 0U || dur < TB376FC_TAP_WAKE_MIN_MS || dur > TB376FC_TAP_WAKE_MAX_MS) {
        st->waitSecondTap = 0U;
        return false;
    }

    if (st->mode == TB376FC_TAP_WAKE_SINGLE) {
        st->lastWakeMs = nowMs;
        st->wakeCount++;
        if (outDurMs) *outDurMs = (uint32_t)dur;
        return true;
    }

    /* TB376FC_TAP_WAKE_DOUBLE */
    if (st->waitSecondTap != 0U &&
        nowMs >= st->firstTapUpMs &&
        (nowMs - st->firstTapUpMs) <= TB376FC_TAP_WAKE_DOUBLE_GAP_MS &&
        tb376fcTapWakeAbsDiffU16(st->downX, st->firstTapX) <= TB376FC_TAP_WAKE_DOUBLE_DIST_PX &&
        tb376fcTapWakeAbsDiffU16(st->downY, st->firstTapY) <= TB376FC_TAP_WAKE_DOUBLE_DIST_PX) {
        st->waitSecondTap = 0U;
        st->lastWakeMs = nowMs;
        st->wakeCount++;
        if (outDurMs) *outDurMs = (uint32_t)dur;
        return true;
    }

    st->waitSecondTap = 1U;
    st->firstTapUpMs = nowMs;
    st->firstTapX = st->downX;
    st->firstTapY = st->downY;
    return false;
}

static inline bool tb376fcTapWakeStep(
    Tb376fcTapWakeState *st,
    bool panelPowered,
    bool coverClosed,
    uint8_t activeFingers,
    uint16_t x,
    uint16_t y,
    uint64_t nowMs,
    uint32_t *outDurMs) {
    return tb376fcTapWakeStepEx(
        st, panelPowered, coverClosed, false, activeFingers, x, y, nowMs, outDurMs);
}

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_TAP_WAKE_H */
