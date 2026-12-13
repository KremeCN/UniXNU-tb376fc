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
#define TB376FC_TOUCH_FILTER_HID_LOG_MAX        10000U
// 10-finger Parallel Mode Touch Screen (0x0D/0x04) HID report layout constants
#define TB376FC_TOUCH_FILTER_MAX_CONTACTS       10U
#define TB376FC_TOUCH_FILTER_HID_REPORT_ID      1U
#define TB376FC_TOUCH_FILTER_HID_FINGER_BYTES   6U
#define TB376FC_TOUCH_FILTER_HID_REPORT_BYTES \
    (1U + (TB376FC_TOUCH_FILTER_MAX_CONTACTS * TB376FC_TOUCH_FILTER_HID_FINGER_BYTES) + 1U)
#define TB376FC_TOUCH_FILTER_HID_FLAG_TIP       0x01U
#define TB376FC_TOUCH_FILTER_HID_FLAG_RANGE     0x02U
#define TB376FC_TOUCH_FILTER_HID_FLAG_CONF      0x04U
// Measured CSOT NT36536 panel physical dimensions (3504x2190 @ 320 DPI -> 278.0 x 174.0 mm)
// Encoded in 0.01 cm (Unit=0x11 cm, UnitExponent=-2=0x0e).
#define TB376FC_TOUCH_FILTER_PHYS_LONG_01MM     2780U
#define TB376FC_TOUCH_FILTER_PHYS_SHORT_01MM    1740U
// IOFixed (16.16 mm) values for IOHIDEventDriver SurfaceDimensions property
#define TB376FC_TOUCH_FILTER_SDIM_LONG_FIXED    (278U << 16)
#define TB376FC_TOUCH_FILTER_SDIM_SHORT_FIXED   (174U << 16)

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

// Build Parallel Mode Multi-Touch Screen (0x0D/0x04, Report ID 1) HID descriptor with
// `fingerSlots` (1..10) Finger (0x22) Physical collections, accurate fullscreen physical
// dimensions, symmetric logical range, Confidence (0x47), Contact Identifier (0x51), and
// Contact Count (0x54).
// Verified against 24A446 IOHIDEventDriver:
//   - parseDigitizerElement (0xfffffe000a2135a8) + parseDigitizerTransducerElement (0xfffffe000a215538):
//     each distinct Finger (0x22) Physical/Logical collection with X(0x30) yields one
//     DigitizerTransducer in _digitizer.transducers (tr=fingerSlots).
//   - setDigitizerProperties (0xfffffe000a216190): DigitizerCollectionDispatch=true enables
//     handleDigitizerCollectionReport (0xfffffe000a21d230), emitting 1 atomic Collection
//     IOHIDEvent with N child transducer events per report.
//   - createDigitizerTransducerEventForReport (0xfffffe000a21e158): Confidence(0x47)==0
//     natively maps that specific child to TransducerType=3 (Hand/Palm) while leaving
//     Confidence==1 siblings as TransducerType=2 (Finger).
static inline int tb376fcTouchFilterBuildMultiTouchHidReportDescriptor(
    uint16_t logMaxX,
    uint16_t logMaxY,
    uint16_t physMaxX01Mm,
    uint16_t physMaxY01Mm,
    uint32_t fingerSlots,
    uint8_t *buf,
    size_t bufCap,
    size_t *outLen) {
    if (!buf || !outLen || logMaxX == 0U || logMaxY == 0U ||
        physMaxX01Mm == 0U || physMaxY01Mm == 0U ||
        fingerSlots == 0U || fingerSlots > TB376FC_TOUCH_FILTER_MAX_CONTACTS) {
        return -1;
    }
    const uint8_t header[] = {
        0x05U, 0x0dU,                                          // Usage Page (Digitizers)
        0x09U, 0x04U,                                          // Usage (Touch Screen)
        0xa1U, 0x01U,                                          // Collection (Application)
        0x85U, TB376FC_TOUCH_FILTER_HID_REPORT_ID              //   Report ID (1)
    };
    const uint8_t finger[] = {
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
        0x15U, 0x00U,                                          //     Logical Minimum (0)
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
        0xc0U                                                  //   End Collection (Physical)
    };
    const uint8_t footer[] = {
        0x05U, 0x0dU,                                          //   Usage Page (Digitizers)
        0x09U, 0x54U,                                          //   Usage (Contact Count)
        0x15U, 0x00U,                                          //   Logical Minimum (0)
        0x25U, (uint8_t)fingerSlots,                           //   Logical Maximum (fingerSlots)
        0x75U, 0x08U,                                          //   Report Size (8)
        0x95U, 0x01U,                                          //   Report Count (1)
        0x81U, 0x02U,                                          //   Input (Data, Var, Abs)
        0xc0U                                                  // End Collection (Application)
    };
    const size_t total = sizeof(header) +
                         ((size_t)fingerSlots * sizeof(finger)) +
                         sizeof(footer);
    if (bufCap < total) {
        return -8;
    }
    size_t pos = 0U;
    for (size_t i = 0U; i < sizeof(header); ++i) {
        buf[pos++] = header[i];
    }
    for (uint32_t s = 0U; s < fingerSlots; ++s) {
        for (size_t i = 0U; i < sizeof(finger); ++i) {
            buf[pos++] = finger[i];
        }
    }
    for (size_t i = 0U; i < sizeof(footer); ++i) {
        buf[pos++] = footer[i];
    }
    *outLen = pos;
    return 0;
}

// Single-finger Touch Screen descriptor helper (delegates to the shared Parallel Mode builder).
static inline int tb376fcTouchFilterBuildHidReportDescriptor(
    uint16_t logMaxX,
    uint16_t logMaxY,
    uint16_t physMaxX01Mm,
    uint16_t physMaxY01Mm,
    uint8_t *buf,
    size_t bufCap,
    size_t *outLen) {
    return tb376fcTouchFilterBuildMultiTouchHidReportDescriptor(
        logMaxX, logMaxY, physMaxX01Mm, physMaxY01Mm, 1U, buf, bufCap, outLen);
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
// Key insight proven on live SM8735 iPadOS 27 (24A446):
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

typedef struct Tb376fcTouchFilterHidContact {
    uint8_t  trackingId;  // 1..10 (permanently bound to HID slot trackingId - 1)
    uint8_t  tipDown;     // 1 = active contact, 0 = lifted/cancelled contact
    uint8_t  palmCancel;  // 1 = emit Confidence=0 (24A446 TransducerType=3 Hand/Palm)
    uint8_t  reserved;
    uint16_t x;           // screen px before mapping; HID logical [0..logMaxX] after mapping
    uint16_t y;           // screen px before mapping; HID logical [0..logMaxY] after mapping
} Tb376fcTouchFilterHidContact;

// Isolate single-finger stationary-hold filtering from multi-touch & palm-cancel frames.
// When contactCount == 1 and not palm-cancelled, applies adaptive hold deadband + 24ms keepalive
// dither + release roll-off guard so Lock Screen long-press and App Switcher pause behave identically.
// For 2+ simultaneous contacts or any palm-cancel frame, resets holdFilter and passes all contacts
// through with zero suppression and zero dither (preventing pinch/zoom jitter or dropped fingers).
// Returns 1 if caller should emit the HID report, 0 if suppressed during single-finger steady hold.
static inline int tb376fcTouchFilterStepMultiTouchHold(
    Tb376fcTouchFilterHoldFilter *holdFilter,
    uint32_t holdFilterEnabled,
    uint32_t vpW,
    uint32_t vpH,
    Tb376fcTouchFilterHidContact *contacts,
    uint8_t contactCount,
    uint8_t *outKeepaliveDither) {
    if (outKeepaliveDither) {
        *outKeepaliveDither = 0U;
    }
    if (!contacts || contactCount == 0U) {
        return 1;
    }
    if (holdFilterEnabled == 0U || !holdFilter) {
        return 1;
    }
    uint8_t anyPalmCancel = 0U;
    const uint8_t n = (contactCount <= TB376FC_TOUCH_FILTER_MAX_CONTACTS)
                          ? contactCount
                          : (uint8_t)TB376FC_TOUCH_FILTER_MAX_CONTACTS;
    for (uint8_t i = 0U; i < n; ++i) {
        if (contacts[i].palmCancel != 0U) {
            anyPalmCancel = 1U;
            break;
        }
    }
    if (n != 1U || anyPalmCancel != 0U) {
        tb376fcTouchFilterFilterReset(holdFilter);
        return 1;
    }

    int32_t fx = (int32_t)contacts[0].x;
    int32_t fy = (int32_t)contacts[0].y;
    const uint8_t tid = (contacts[0].trackingId != 0U) ? contacts[0].trackingId : 1U;
    const int shouldEmit = tb376fcTouchFilterFilterStepEx(
        holdFilter,
        tid,
        contacts[0].tipDown,
        (int32_t)contacts[0].x,
        (int32_t)contacts[0].y,
        &fx,
        &fy,
        outKeepaliveDither);
    if (fx < 0) fx = 0;
    if (fy < 0) fy = 0;
    const uint32_t maxXClamp = (vpW > 1U) ? (vpW - 1U) : 3503U;
    const uint32_t maxYClamp = (vpH > 1U) ? (vpH - 1U) : 2189U;
    if ((uint32_t)fx > maxXClamp) fx = (int32_t)maxXClamp;
    if ((uint32_t)fy > maxYClamp) fy = (int32_t)maxYClamp;
    contacts[0].x = (uint16_t)fx;
    contacts[0].y = (uint16_t)fy;
    return shouldEmit;
}

// Map all contacts from upright screen space into HID logical space for dispRot, applying
// sub-pixel +-1 HID-unit keepalive dither strictly to a single active non-palm contact.
static inline void tb376fcTouchFilterMapContactsToHid(
    Tb376fcTouchFilterHidContact *contacts,
    uint8_t contactCount,
    uint32_t vpW,
    uint32_t vpH,
    uint32_t dispRot,
    uint32_t logMaxX,
    uint32_t logMaxY,
    uint8_t keepaliveDither) {
    if (!contacts || contactCount == 0U) {
        return;
    }
    const uint8_t n = (contactCount <= TB376FC_TOUCH_FILTER_MAX_CONTACTS)
                          ? contactCount
                          : (uint8_t)TB376FC_TOUCH_FILTER_MAX_CONTACTS;
    for (uint8_t i = 0U; i < n; ++i) {
        uint16_t hx = 0U;
        uint16_t hy = 0U;
        tb376fcTouchFilterMapScreenToHid(
            contacts[i].x,
            contacts[i].y,
            vpW, vpH, dispRot,
            logMaxX, logMaxY,
            &hx, &hy);
        if (n == 1U && i == 0U && keepaliveDither != 0U &&
            contacts[0].palmCancel == 0U && contacts[0].tipDown != 0U) {
            hx = (hx > 0U) ? (uint16_t)(hx - 1U) : (uint16_t)(hx + 1U);
        }
        contacts[i].x = hx;
        contacts[i].y = hy;
    }
}

// Pack up to 10 simultaneous active/lifted/palm-cancelled contacts into a 62-byte Parallel Mode
// HID Input Report (Report ID 1 + 10 fixed 6-byte Finger slots + 1-byte Contact Count).
// Fixed slot binding (slot = trackingId - 1) keeps Contact Identifier permanent per transducer
// and keeps idle slots at Confidence=1 (0x04), matching 24A446 IOHIDEventDriver's
// createDigitizerTransducerEventForReport (0xfffffe000a21e158):
//   - Zero TransducerState overload or phantom id=0 allocations
//   - Zero spurious child events on idle slots (lastTouch==0 && newTouch==0 && newRange==0 -> drop)
//   - Per-contact Confidence=0 (flags=0x00) cleanly sets TransducerType=3 (Hand/Palm) ONLY on
//     palm-cancelled contacts without disturbing concurrent active fingers in the same report.
static inline int tb376fcTouchFilterBuildMultiTouchInputReport(
    const Tb376fcTouchFilterHidContact *contacts,
    uint8_t contactCount,
    uint8_t *buf,
    size_t bufCap,
    size_t *outLen) {
    if (!buf || !outLen || contactCount > TB376FC_TOUCH_FILTER_MAX_CONTACTS ||
        (contactCount > 0U && !contacts)) {
        return -1;
    }
    if (bufCap < TB376FC_TOUCH_FILTER_HID_REPORT_BYTES) {
        return -8;
    }

    buf[0] = TB376FC_TOUCH_FILTER_HID_REPORT_ID;
    for (uint8_t s = 0U; s < TB376FC_TOUCH_FILTER_MAX_CONTACTS; ++s) {
        const size_t off = 1U + ((size_t)s * TB376FC_TOUCH_FILTER_HID_FINGER_BYTES);
        buf[off + 0U] = TB376FC_TOUCH_FILTER_HID_FLAG_CONF;  // Idle: Tip=0, InRange=0, Confidence=1
        buf[off + 1U] = (uint8_t)(s + 1U);                   // Fixed Contact Identifier (1..10)
        buf[off + 2U] = 0U;
        buf[off + 3U] = 0U;
        buf[off + 4U] = 0U;
        buf[off + 5U] = 0U;
    }

    uint32_t seenMask = 0U;
    uint8_t reportedCount = 0U;
    for (uint8_t i = 0U; i < contactCount; ++i) {
        const Tb376fcTouchFilterHidContact *c = &contacts[i];
        if (c->trackingId < 1U || c->trackingId > TB376FC_TOUCH_FILTER_MAX_CONTACTS) {
            continue;
        }
        const uint8_t slot = (uint8_t)(c->trackingId - 1U);
        const uint32_t bit = (UINT32_C(1) << slot);
        if ((seenMask & bit) != 0U) {
            continue;
        }
        seenMask |= bit;

        const size_t off = 1U + ((size_t)slot * TB376FC_TOUCH_FILTER_HID_FINGER_BYTES);
        uint8_t flags = TB376FC_TOUCH_FILTER_HID_FLAG_CONF;  // Normal lift: Tip=0, InRange=0, Conf=1
        if (c->palmCancel != 0U) {
            flags = 0x00U;  // Palm cancel: Tip=0, InRange=0, Confidence=0 -> TransducerType=3 (Hand)
        } else if (c->tipDown != 0U) {
            flags = (uint8_t)(TB376FC_TOUCH_FILTER_HID_FLAG_TIP |
                              TB376FC_TOUCH_FILTER_HID_FLAG_RANGE |
                              TB376FC_TOUCH_FILTER_HID_FLAG_CONF);  // Active: 0x07
        }
        buf[off + 0U] = flags;
        buf[off + 1U] = c->trackingId;
        buf[off + 2U] = (uint8_t)(c->x & 0xffU);
        buf[off + 3U] = (uint8_t)(c->x >> 8U);
        buf[off + 4U] = (uint8_t)(c->y & 0xffU);
        buf[off + 5U] = (uint8_t)(c->y >> 8U);
        reportedCount++;
    }

    buf[TB376FC_TOUCH_FILTER_HID_REPORT_BYTES - 1U] = reportedCount;
    *outLen = TB376FC_TOUCH_FILTER_HID_REPORT_BYTES;
    return 0;
}

#ifdef __cplusplus
}
#endif

#endif  // TB376FC_TOUCH_FILTER_FILTER_H
