// SPDX-License-Identifier: BSD-2-Clause-Patent
// Touch Reliability Core (Host-testable + XNU arm64e -mgeneral-regs-only):
//   1. Exact TB376FC fullscreen physical dimensions (278.0 x 174.0 mm @ 320 PPI)
//      replacing the stale 1590-row GOP 126.6 mm height, plus symmetric 0..10000
//      logical range so 90/270-deg rotation incurs zero horizontal quantization loss.
//   2. Rotation-aligned coordinate transform (display-rotation=0/90/180/270) shared
//      identically by real Novatek NT36536 SPI fingers and automated profile=3.
//   3. Adaptive integer-only stationary-hold deadband + deceleration settle +
//      lift-off roll-off guard eliminating ±3..8px capacitive wobble velocity spikes
//      during App Switcher bottom drag-and-hold without adding lag to fast swipes.
//   4. Fullscreen bezel edge-swipe zone (replacing stale 1590-row y >= 1450 zone).
#ifndef TB376FC_TOUCH_FILTER_FILTER_H
#define TB376FC_TOUCH_FILTER_FILTER_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Symmetric high-precision HID logical range (0..10000 -> ~0.35px X, ~0.22px Y)
#define TB376FC_TOUCH_FILTER_HID_LOG_MAX      10000U
// Measured CSOT NT36536 panel physical dimensions (3504x2190 @ 320 DPI -> 278.0 x 174.0 mm)
// Encoded in 0.01 cm (Unit=0x11 cm, UnitExponent=-2=0x0e).
#define TB376FC_TOUCH_FILTER_PHYS_LONG_01MM   2780U
#define TB376FC_TOUCH_FILTER_PHYS_SHORT_01MM  1740U
// IOFixed (16.16 mm) values for IOHIDEventDriver SurfaceDimensions property
#define TB376FC_TOUCH_FILTER_SDIM_LONG_FIXED  (278U << 16)
#define TB376FC_TOUCH_FILTER_SDIM_SHORT_FIXED (174U << 16)

// Fullscreen edge-swipe bezel trigger bands (in 3504x2190 upright screen pixels):
// - Bottom: bottom 115 px (57.5 pt = 9.1 mm), covering Home Indicator (y=2166..2178)
//   and bottom bezel thumb landings while staying strictly below Spacebar center (y=2062).
// - Top: top 90 px (45 pt = 7.1 mm), covering Control Center & Notification Center pull-downs.
static inline int tb376fcTouchFilterIsEdgeStart(uint32_t startY, uint32_t vpH) {
    const uint32_t effH = (vpH >= 1000U) ? vpH : 2190U;
    const uint32_t botZone = (effH > 115U) ? (effH - 115U) : 1450U;
    const uint32_t topZone = 90U;
    return (startY >= botZone || startY <= topZone) ? 1 : 0;
}

// Build single-finger Touch Screen (0x0D/0x04, Report ID 1, 8-byte report) descriptor
// with accurate fullscreen physical dimensions and symmetric logical range.
static inline int tb376fcTouchFilterBuildHidReportDescriptor(
    uint16_t logMaxX,
    uint16_t logMaxY,
    uint16_t physMaxX01Mm,
    uint16_t physMaxY01Mm,
    uint8_t *buf,
    size_t bufCap,
    size_t *outLen) {
    if (!buf || !outLen || logMaxX == 0U || logMaxY == 0U ||
        physMaxX01Mm == 0U || physMaxY01Mm == 0U) {
        return -1;
    }
    const uint8_t desc[] = {
        0x05U, 0x0dU,                                          // Usage Page (Digitizers)
        0x09U, 0x04U,                                          // Usage (Touch Screen)
        0xa1U, 0x01U,                                          // Collection (Application)
        0x85U, 0x01U,                                          //   Report ID (1)
        0x05U, 0x0dU,                                          //   Usage Page (Digitizers)
        0x09U, 0x22U,                                          //   Usage (Finger)
        0xa1U, 0x00U,                                          //   Collection (Physical)
        0x09U, 0x42U,                                          //     Usage (Tip Switch)
        0x09U, 0x32U,                                          //     Usage (In Range)
        0x09U, 0x47U,                                          //     Usage (Confidence)
        0x15U, 0x00U,                                          //     Logical Minimum (0)
        0x25U, 0x01U,                                          //     Logical Maximum (1)
        0x75U, 0x01U,                                          //     Report Size (1)
        0x95U, 0x03U,                                          //     Report Count (3)
        0x81U, 0x02U,                                          //     Input (Data, Var, Abs)
        0x75U, 0x05U,                                          //     Report Size (5)
        0x95U, 0x01U,                                          //     Report Count (1)
        0x81U, 0x03U,                                          //     Input (Const, Var, Abs)
        0x09U, 0x51U,                                          //     Usage (Contact Identifier)
        0x25U, 0x7fU,                                          //     Logical Maximum (127)
        0x75U, 0x08U,                                          //     Report Size (8)
        0x95U, 0x01U,                                          //     Report Count (1)
        0x81U, 0x02U,                                          //     Input (Data, Var, Abs)
        0x05U, 0x01U,                                          //     Usage Page (Generic Desktop)
        0x55U, 0x0eU,                                          //     Unit Exponent (-2: 0.01 cm)
        0x65U, 0x11U,                                          //     Unit (cm, SI Linear)
        0x35U, 0x00U,                                          //     Physical Minimum (0)
        0x46U, (uint8_t)(physMaxX01Mm & 0xffU), (uint8_t)(physMaxX01Mm >> 8),
        0x09U, 0x30U,                                          //     Usage (X)
        0x15U, 0x00U,                                          //     Logical Minimum (0)
        0x26U, (uint8_t)(logMaxX & 0xffU), (uint8_t)(logMaxX >> 8),
        0x75U, 0x10U,                                          //     Report Size (16)
        0x95U, 0x01U,                                          //     Report Count (1)
        0x81U, 0x02U,                                          //     Input (Data, Var, Abs)
        0x46U, (uint8_t)(physMaxY01Mm & 0xffU), (uint8_t)(physMaxY01Mm >> 8),
        0x09U, 0x31U,                                          //     Usage (Y)
        0x15U, 0x00U,                                          //     Logical Minimum (0)
        0x26U, (uint8_t)(logMaxY & 0xffU), (uint8_t)(logMaxY >> 8),
        0x81U, 0x02U,                                          //     Input (Data, Var, Abs)
        0x55U, 0x00U,                                          //     Unit Exponent (0)
        0x65U, 0x00U,                                          //     Unit (None)
        0x35U, 0x00U,                                          //     Physical Minimum (0)
        0x45U, 0x00U,                                          //     Physical Maximum (0)
        0xc0U,                                                 //   End Collection (Physical)
        0x05U, 0x0dU,                                          //   Usage Page (Digitizers)
        0x09U, 0x54U,                                          //   Usage (Contact Count)
        0x15U, 0x00U,                                          //   Logical Minimum (0)
        0x25U, 0x0aU,                                          //   Logical Maximum (10)
        0x75U, 0x08U,                                          //   Report Size (8)
        0x95U, 0x01U,                                          //   Report Count (1)
        0x81U, 0x02U,                                          //   Input (Data, Var, Abs)
        0xc0U                                                  // End Collection (Application)
    };
    if (bufCap < sizeof(desc)) {
        return -8;
    }
    for (size_t i = 0U; i < sizeof(desc); ++i) {
        buf[i] = desc[i];
    }
    *outLen = sizeof(desc);
    return 0;
}

// Map upright screen coordinates (sx in [0..vpW-1], sy in [0..vpH-1]) into HID logical
// coordinates (hx in [0..logMaxX], hy in [0..logMaxY]) compensating for backboardd's
// display-rotation (270 -> nativeRotation=1 90 CCW: (u,v)->(v,1-u); 90 -> 90 CW: (1-v,u)).
static inline void tb376fcTouchFilterMapScreenToHid(
    uint32_t sx,
    uint32_t sy,
    uint32_t vpW,
    uint32_t vpH,
    uint32_t dispRot,
    uint32_t logMaxX,
    uint32_t logMaxY,
    uint16_t *outHx,
    uint16_t *outHy) {
    const uint32_t maxX = (vpW > 1U) ? (vpW - 1U) : 3503U;
    const uint32_t maxY = (vpH > 1U) ? (vpH - 1U) : 2189U;
    const uint32_t cx = (sx <= maxX) ? sx : maxX;
    const uint32_t cy = (sy <= maxY) ? sy : maxY;
    uint32_t hx = 0U;
    uint32_t hy = 0U;
    if (dispRot == 270U) {
        // Inverse of backboardd (u, v) -> (v, 1 - u): u_in = 1 - v_scr, v_in = u_scr
        hx = ((maxY - cy) * logMaxX + (maxY / 2U)) / maxY;
        hy = (cx * logMaxY + (maxX / 2U)) / maxX;
    } else if (dispRot == 90U) {
        // Inverse of backboardd (u, v) -> (1 - v, u): u_in = v_scr, v_in = 1 - u_scr
        hx = (cy * logMaxX + (maxY / 2U)) / maxY;
        hy = ((maxX - cx) * logMaxY + (maxX / 2U)) / maxX;
    } else if (dispRot == 180U) {
        hx = ((maxX - cx) * logMaxX + (maxX / 2U)) / maxX;
        hy = ((maxY - cy) * logMaxY + (maxY / 2U)) / maxY;
    } else {
        hx = (cx * logMaxX + (maxX / 2U)) / maxX;
        hy = (cy * logMaxY + (maxY / 2U)) / maxY;
    }
    if (hx > logMaxX) hx = logMaxX;
    if (hy > logMaxY) hy = logMaxY;
    *outHx = (uint16_t)hx;
    *outHy = (uint16_t)hy;
}

// Pure-integer adaptive stationary-hold deadband + keepalive dither + release roll-off guard.
// Zero FP/SIMD instructions, zero dynamic allocation, O(1) per HID frame.
// Key insight proven on live SM8735 iPadOS 26 (24A446):
//   - Suppressing ALL HID reports during a bottom drag-and-hold starves IOHIDEventDriver /
//     SpringBoard of low-velocity touchesMoved events, so SBFluidSwitcherGestureManager never
//     fires its pause-to-App-Switcher recognizer and sends the app to Home on lift!
//   - Conversely, raw +-4..10px capacitive thumb wobble injects high velocity spikes that ALSO
//     defeat pause detection.
//   - Solution: clamp raw +-12px wobble onto rock-solid (anchorX, anchorY), and during holdLocked
//     emit a periodic keepalive report every 3rd tick (~24ms) with a +-1 HID-unit (0.22px = 0.11pt
//     = 4.5 pt/s, 50x below App Switcher pause threshold!) alternating bit so IOHIDElementPrivate
//     dispatches continuous 0-velocity timestamped touch samples throughout the hold!
typedef struct Tb376fcTouchFilterHoldFilter {
    uint8_t  active;
    uint8_t  trackingId;
    uint8_t  holdLocked;
    uint8_t  slowTicks;
    uint16_t holdTicks;
    uint8_t  keepalivePhase;
    uint8_t  reserved0;
    int32_t  anchorX;
    int32_t  anchorY;
    int32_t  filtX16;
    int32_t  filtY16;
    int32_t  lastRawX;
    int32_t  lastRawY;
    uint32_t suppressedCount;
    uint32_t holdEntries;
    uint32_t keepaliveEmits;
} Tb376fcTouchFilterHoldFilter;

static inline void tb376fcTouchFilterFilterReset(Tb376fcTouchFilterHoldFilter *st) {
    if (!st) return;
    st->active = 0U;
    st->trackingId = 0U;
    st->holdLocked = 0U;
    st->slowTicks = 0U;
    st->holdTicks = 0U;
    st->keepalivePhase = 0U;
    st->anchorX = 0;
    st->anchorY = 0;
    st->filtX16 = 0;
    st->filtY16 = 0;
    st->lastRawX = 0;
    st->lastRawY = 0;
}

static inline int32_t tb376fcTouchFilterAbsI32(int32_t v) {
    return (v < 0) ? -v : v;
}

// Process one single-finger screen-space contact (rawX, rawY, tipDown, trackingId).
// Writes filtered screen-space (outX, outY) and optional sub-pixel keepalive dither bit
// (*outKeepaliveDither in {0, 1}, applied as +-1 HID unit = 0.11pt on hx so IOHIDElementPrivate
// never drops stationary hold frames).
// Returns 1 if caller should emit HID report, 0 if suppressed (between 24ms keepalive ticks).
static inline int tb376fcTouchFilterFilterStepEx(
    Tb376fcTouchFilterHoldFilter *st,
    uint8_t trackingId,
    uint8_t tipDown,
    int32_t rawX,
    int32_t rawY,
    int32_t *outX,
    int32_t *outY,
    uint8_t *outKeepaliveDither) {
    if (outKeepaliveDither) {
        *outKeepaliveDither = 0U;
    }
    if (!st || !outX || !outY) {
        return 1;
    }

    // Touch Lift (RELEASE): always emit the exact last stable anchor coordinate
    // so thumb lift roll-off NEVER injects a false downward velocity spike into UIKit!
    if (tipDown == 0U) {
        if (st->active != 0U) {
            *outX = st->anchorX;
            *outY = st->anchorY;
        } else {
            *outX = rawX;
            *outY = rawY;
        }
        tb376fcTouchFilterFilterReset(st);
        return 1;
    }

    // Touch Down (ENTER) or new trackingId: zero-lag immediate passthrough!
    if (st->active == 0U || st->trackingId != trackingId) {
        st->active = 1U;
        st->trackingId = trackingId;
        st->holdLocked = 0U;
        st->slowTicks = 0U;
        st->holdTicks = 0U;
        st->keepalivePhase = 0U;
        st->anchorX = rawX;
        st->anchorY = rawY;
        st->filtX16 = rawX << 4;
        st->filtY16 = rawY << 4;
        st->lastRawX = rawX;
        st->lastRawY = rawY;
        *outX = rawX;
        *outY = rawY;
        return 1;
    }

    // Active Move (tipDown == 1, continuing same contact):
    const int32_t dxAnc = tb376fcTouchFilterAbsI32(rawX - st->anchorX);
    const int32_t dyAnc = tb376fcTouchFilterAbsI32(rawY - st->anchorY);
    const int32_t distAnc = (dxAnc > dyAnc) ? dxAnc : dyAnc;

    const int32_t stepX = tb376fcTouchFilterAbsI32(rawX - st->lastRawX);
    const int32_t stepY = tb376fcTouchFilterAbsI32(rawY - st->lastRawY);
    const int32_t stepMax = (stepX > stepY) ? stepX : stepY;
    st->lastRawX = rawX;
    st->lastRawY = rawY;

    // 1. If hold-locked: absorb all micro-jitter within +-12 px (+-6 pt = +-0.95 mm),
    //    emitting a rock-solid anchor keepalive every 3rd tick (~24ms) with alternating
    //    +-1 HID-unit (0.11pt) dither so SpringBoard's pause-to-App-Switcher detector
    //    continuously sees ~0.0 pt/s velocity!
    if (st->holdLocked != 0U) {
        if (distAnc <= 12) {
            *outX = st->anchorX;
            *outY = st->anchorY;
            st->holdTicks++;
            if ((st->holdTicks % 3U) == 0U) {
                st->keepalivePhase ^= 1U;
                st->keepaliveEmits++;
                if (outKeepaliveDither) {
                    *outKeepaliveDither = st->keepalivePhase;
                }
                return 1;
            }
            st->suppressedCount++;
            return 0;
        }
        // Genuine user movement broke out of hold deadband: unlock cleanly with zero stickiness!
        st->holdLocked = 0U;
        st->slowTicks = 0U;
        st->holdTicks = 0U;
        st->anchorX = rawX;
        st->anchorY = rawY;
        st->filtX16 = rawX << 4;
        st->filtY16 = rawY << 4;
        *outX = rawX;
        *outY = rawY;
        return 1;
    }

    // 2. Active motion (> 8 px away from anchor): 100% zero-lag direct tracking!
    (void)stepMax;
    if (distAnc > 8) {
        st->slowTicks = 0U;
        st->anchorX = rawX;
        st->anchorY = rawY;
        st->filtX16 = rawX << 4;
        st->filtY16 = rawY << 4;
        *outX = rawX;
        *outY = rawY;
        return 1;
    }

    // 3. Decelerating / stationary hold entry (distAnc <= 8):
    //    Update gentle 1/4 integer EMA and step at most +-1px/frame for 2 settle ticks
    //    so UIKit's velocity integrator decays cleanly to ~0 pt/s even after an abrupt stop,
    //    then lock into holdLocked on tick >= 3 (emitting an immediate 0-velocity anchor frame)!
    if (st->slowTicks < 64U) {
        st->slowTicks++;
    }
    st->filtX16 += ((rawX << 4) - st->filtX16) >> 2;
    st->filtY16 += ((rawY << 4) - st->filtY16) >> 2;

    if (st->slowTicks >= 3U) {
        st->holdLocked = 1U;
        st->holdTicks = 0U;
        st->holdEntries++;
        st->keepalivePhase ^= 1U;
        st->keepaliveEmits++;
        *outX = st->anchorX;
        *outY = st->anchorY;
        if (outKeepaliveDither) {
            *outKeepaliveDither = st->keepalivePhase;
        }
        return 1;
    }

    // Settle ticks 1..2: clamp movement to <= 1 px toward EMA center
    int32_t targetX = (st->filtX16 + 8) >> 4;
    int32_t targetY = (st->filtY16 + 8) >> 4;
    int32_t nx = st->anchorX;
    int32_t ny = st->anchorY;
    if (targetX > nx) nx++;
    else if (targetX < nx) nx--;
    if (targetY > ny) ny++;
    else if (targetY < ny) ny--;

    if (nx == st->anchorX && ny == st->anchorY) {
        st->keepalivePhase ^= 1U;
        *outX = st->anchorX;
        *outY = st->anchorY;
        if (outKeepaliveDither) {
            *outKeepaliveDither = st->keepalivePhase;
        }
        return 1;
    }
    st->anchorX = nx;
    st->anchorY = ny;
    *outX = nx;
    *outY = ny;
    return 1;
}

static inline int tb376fcTouchFilterFilterStep(
    Tb376fcTouchFilterHoldFilter *st,
    uint8_t trackingId,
    uint8_t tipDown,
    int32_t rawX,
    int32_t rawY,
    int32_t *outX,
    int32_t *outY) {
    return tb376fcTouchFilterFilterStepEx(st, trackingId, tipDown, rawX, rawY, outX, outY, (uint8_t *)0);
}

#ifdef __cplusplus
}
#endif

#endif  // TB376FC_TOUCH_FILTER_FILTER_H
