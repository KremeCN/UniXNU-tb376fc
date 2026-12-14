/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / Novatek NT36536)
 * Active Stylus Core (Lenovo AP501U / Native iPadOS 27 Apple Pencil).
 *
 * Pure-integer freestanding C11 -pedantic & C++17 header:
 *   - 0 FP/SIMD instructions, 0 dynamic allocation, 0 STL
 *   - NT36536 13-byte pen sub-packet parser (1-indexed pktBuf[66..78], all 11 bug fixes)
 *   - Continuous 3D hover height conversion (live AP501U ABS_DISTANCE=23..138 -> mm Q16.16)
 *   - Sub-pixel Portrait coordinate mapper + +-80 deg Q16.16 tiltXY -> (Altitude, Azimuth) LUT
 *   - 2-level Digitizer IOHIDEvent EventMask transition state machine + 250ms watchdog + Cancel
 *   - BLE HOGP Report ID 3 (17EF:617F) gesture mapper + 80ms Squeeze pulse + SPI barrel fallback
 *   - Layer-1 deterministic palm rejection FSM (zero stuck touches)
 *   - 3-Hall magnetic pen-dock debouncer FSM (GPIO 157/78/129 active-LOW, 50ms debounce)
 *   - NT36536 HOST_CMD (0x130950) encoder & 20x1ms ack poller
 */
#ifndef TB376FC_STYLUS_H
#define TB376FC_STYLUS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* --- NT36536 1-Indexed Event Buffer & Pen Sub-Packet Constants --- */
#define TB376FC_STYLUS_PKT_BUF_LEN            109U
#define TB376FC_STYLUS_PEN_OFFSET             66U   /* 1-indexed pktBuf[66..78] == 0-indexed payload[65..77] */
#define TB376FC_STYLUS_PEN_LEN                13U

#define TB376FC_STYLUS_FMT_IDLE               0x00U
#define TB376FC_STYLUS_FMT_PEN                0x01U
#define TB376FC_STYLUS_FMT_RUBBER             0x02U
#define TB376FC_STYLUS_FMT_MAC                0xF0U
#define TB376FC_STYLUS_FMT_ID                 0xF1U
#define TB376FC_STYLUS_FMT_EXIT               0xFFU

#define TB376FC_STYLUS_RAW_MAX_X              21900U /* 2190.0 px (174.0 mm portrait short axis, 0.1 px/unit) */
#define TB376FC_STYLUS_RAW_MAX_Y              35040U /* 3504.0 px (278.0 mm portrait long axis, 0.1 px/unit) */
#define TB376FC_STYLUS_PANEL_SHORT_PX         2190U
#define TB376FC_STYLUS_PANEL_LONG_PX          3504U

#define TB376FC_STYLUS_PRESSURE_MAX           4095U  /* 12-bit default (haptics=0) */
#define TB376FC_STYLUS_MAX_PRESSURE_GRAMS     500U   /* AccurateMaxDigitizerPressureValue = 500 -> maxForce 4.167 */
#define TB376FC_STYLUS_MIN_TOUCH_PRESSURE_Q16 0x1000 /* 0.0625 g floor while Touch=1 */
#define TB376FC_STYLUS_MAX_HOVER_MM           12U    /* MaxHoverHeight = 12 mm */
#define TB376FC_STYLUS_MIN_HOVER_MM_Q16       (1 << 16)
#define TB376FC_STYLUS_MAX_HOVER_MM_Q16       (12 << 16)
#define TB376FC_STYLUS_FALLBACK_HOVER_MM_Q16  (4 << 16) /* Fallback ONLY when binary dist==1 */
#define TB376FC_STYLUS_TILT_MIN_DEG           (-80)  /* Widened for live AP501U (-64/+57 deg) */
#define TB376FC_STYLUS_TILT_MAX_DEG           80

#define TB376FC_STYLUS_BATT_INVALID           0xAAU  /* 170 = STYLUS_INVALID_BATTERY */
#define TB376FC_STYLUS_BATT_UNKNOWN           0xFFU  /* 255 = STYLUS_UNKNOWN_BATTERY */
#define TB376FC_STYLUS_PEN_TYPE_PICASSO       2U     /* AP501U / Lenovo Tab Pen Plus */

/* --- NT36536 Host SPI Command Constants (EVENT_MAP_HOST_CMD = 0x130950) --- */
#define TB376FC_STYLUS_HOST_CMD_ADDR          0x130950U
#define TB376FC_STYLUS_HOST_CMD_SUPPORT_PEN   0x7BU
#define TB376FC_STYLUS_HOST_CMD_HAPTICS       0x7CU
#define TB376FC_STYLUS_HOST_CMD_WAKEUP        0x7DU
#define TB376FC_STYLUS_HOST_CMD_ATTACHED      0x7EU
#define TB376FC_STYLUS_HOST_CMD_PEN_ID        0x7AU
#define TB376FC_STYLUS_HOST_CMD_ACK_RETRIES   20U
#define TB376FC_STYLUS_HOST_CMD_ACK_POLL_US   1000U

/* --- Timers & Thresholds (Binary-Verified: iPadOS 27 24A446 ApplePencilSessionFilter & ZUXOS Android 16) --- */
#define TB376FC_STYLUS_INACTIVITY_WATCHDOG_MS    UINT64_C(250)
#define TB376FC_STYLUS_PROMO_TAIL_NS             UINT64_C(250000000)
#define TB376FC_STYLUS_PALM_TIP_GRACE_MS         UINT64_C(200)   /* 24A446 MTFireflyManager::liftOffTimeoutMs (0xc8) */
#define TB376FC_STYLUS_PALM_HOVER_GRACE_MS       UINT64_C(200)   /* 24A446 MTFireflyManager::hoverTimeoutMs (0xc8) */
#define TB376FC_STYLUS_PALM_SESSION_MS           UINT64_C(10000) /* 10s active stylus writing session window */
#define TB376FC_STYLUS_PALM_SESSION_DEFER_MS     UINT64_C(36)    /* 36ms pre-hover palm roll-in holdback (session only) */
#define TB376FC_STYLUS_PALM_AREA_HARD_DEFAULT    28U             /* NT36536 touchMajor (0..255) BigPalm threshold (always) */
#define TB376FC_STYLUS_PALM_AREA_SESSION_DEFAULT 18U             /* NT36536 touchMajor threshold during 10s stylus session */
#define TB376FC_STYLUS_POST_INK_DTAP_SUPPRESS_MS UINT64_C(90)    /* 24A446 MTPencilGestureEventCombinator 90,000 us */
#define TB376FC_STYLUS_SPI_BTN_DEBOUNCE_MS       UINT64_C(250)
#define TB376FC_STYLUS_SPI_BTN_MIN_TAP_MS        UINT64_C(10)
#define TB376FC_STYLUS_SPI_SQUEEZE_HOLD_MS       UINT64_C(350)
#define TB376FC_STYLUS_BLE_SQUEEZE_PULSE_MS      UINT64_C(80)
#define TB376FC_STYLUS_DOCK_DEBOUNCE_MS          UINT64_C(50)
#define TB376FC_STYLUS_DOCK_POST_INIT_SETTLE_MS  UINT64_C(20)    /* Settle after 7B/04/02 before 7E (avoids resume rc=-3) */

/* --- Read-Only TLMM Magnetic Pen-Dock Hall Sensor Registers (Active-LOW) --- */
#define TB376FC_STYLUS_HALL_PEN1_GPIO         157U
#define TB376FC_STYLUS_HALL_PEN2_GPIO         78U
#define TB376FC_STYLUS_HALL_PEN3_GPIO         129U
#define TB376FC_STYLUS_HALL_PEN1_PHYS         UINT64_C(0x0f19d004)
#define TB376FC_STYLUS_HALL_PEN2_PHYS         UINT64_C(0x0f14e004)
#define TB376FC_STYLUS_HALL_PEN3_PHYS         UINT64_C(0x0f181004)

/* --- BLE HOGP Report ID 3 (VID=17EF PID=617F) Gesture Bitmask --- */
#define TB376FC_STYLUS_BLE_BIT_SINGLE         0x01U
#define TB376FC_STYLUS_BLE_BIT_DOUBLE         0x02U
#define TB376FC_STYLUS_BLE_BIT_TRIPLE         0x04U
#define TB376FC_STYLUS_BLE_BIT_LONG           0x08U
#define TB376FC_STYLUS_BLE_MASK_ALL           0x0FU

/* --- iPadOS 27 (24A446) IOHIDEvent Constants & KASLR-Safe Offsets --- */
#define TB376FC_HID_EVT_TYPE_DIGITIZER        0x0BU
#define TB376FC_HID_EVT_TYPE_GENERIC_GESTURE  0x27U
#define TB376FC_HID_GESTURE_TYPE_TAP          0U
#define TB376FC_HID_GESTURE_TYPE_SQUEEZE      5U
#define TB376FC_HID_PHASE_BEGAN               0x01U
#define TB376FC_HID_PHASE_ENDED               0x04U

#define TB376FC_HID_DIG_TRANSDUCER_STYLUS     0
#define TB376FC_HID_DIG_TRANSDUCER_HAND       3
#define TB376FC_HID_DIG_ORIENTATION_POLAR     1U
#define TB376FC_HID_DIG_STYLUS_INDEX          1
#define TB376FC_HID_DIG_STYLUS_IDENTITY       2
#define TB376FC_HID_DIG_QUALITY_Q16           65536  /* 1.0 */
#define TB376FC_HID_DIG_DENSITY_Q16           65536  /* 1.0 */
#define TB376FC_HID_DIG_RADIUS_Q16            98304  /* 1.5 mm */

#define TB376FC_HID_DIG_EVT_RANGE             0x0001U
#define TB376FC_HID_DIG_EVT_TOUCH             0x0002U
#define TB376FC_HID_DIG_EVT_POSITION          0x0004U
#define TB376FC_HID_DIG_EVT_ATTRIBUTE         0x0020U
#define TB376FC_HID_DIG_EVT_CANCEL            0x0080U
#define TB376FC_HID_DIG_EVT_FROM_EDGE_TIP     0x0800U

#define TB376FC_HID_FIELD_DIG_X               0x000B0000U
#define TB376FC_HID_FIELD_DIG_Y               0x000B0001U
#define TB376FC_HID_FIELD_DIG_Z               0x000B0002U
#define TB376FC_HID_FIELD_DIG_BUTTON_MASK     0x000B0003U
#define TB376FC_HID_FIELD_DIG_TRANSDUCER_TYPE 0x000B0004U
#define TB376FC_HID_FIELD_DIG_INDEX           0x000B0005U
#define TB376FC_HID_FIELD_DIG_IDENTITY        0x000B0006U
#define TB376FC_HID_FIELD_DIG_EVENT_MASK      0x000B0007U
#define TB376FC_HID_FIELD_DIG_RANGE           0x000B0008U
#define TB376FC_HID_FIELD_DIG_TOUCH           0x000B0009U
#define TB376FC_HID_FIELD_DIG_PRESSURE        0x000B000AU
#define TB376FC_HID_FIELD_DIG_AUX_PRESSURE    0x000B000BU
#define TB376FC_HID_FIELD_DIG_TWIST           0x000B000CU
#define TB376FC_HID_FIELD_DIG_ALTITUDE        0x000B000FU
#define TB376FC_HID_FIELD_DIG_AZIMUTH         0x000B0010U
#define TB376FC_HID_FIELD_DIG_QUALITY         0x000B0011U
#define TB376FC_HID_FIELD_DIG_DENSITY         0x000B0012U
#define TB376FC_HID_FIELD_DIG_MAJOR_RADIUS    0x000B0014U
#define TB376FC_HID_FIELD_DIG_MINOR_RADIUS    0x000B0015U
#define TB376FC_HID_FIELD_DIG_DISPLAY_INTEG   0x000B0016U
#define TB376FC_HID_FIELD_DIG_CHILD_EVT_MASK  0x000B0018U
#define TB376FC_HID_FIELD_DIG_COLLECTION      0x000B0019U

#define TB376FC_HID_FIELD_GESTURE_TYPE        0x00270000U
#define TB376FC_HID_FIELD_GESTURE_TAP_COUNT   0x00270001U

/* Verified 24A446 IOHIDFamily.__TEXT_EXEC deltas relative to IOHIDEventDriver::dispatchEvent (vt[198]) */
#define TB376FC_IOHID_EVT_WITH_TYPE_DELTA       UINT64_C(0x0DB8) /* 0xfffffe000a1e5c44 + 0x0db8 = 0x0a1e69fc */
#define TB376FC_IOHID_EVT_GENERIC_GESTURE_DELTA UINT64_C(0x29F4) /* 0xfffffe000a1e5c44 + 0x29f4 = 0x0a1e8638 */
#define TB376FC_ARM64_INSN_BTI_C                UINT32_C(0xD503245F)
#define TB376FC_ARM64_INSN_PACIBSP              UINT32_C(0xD503237F)

/* IOHIDEvent vtable slots & PAC IA addr-diversified discriminators (24A446 verified) */
#define TB376FC_IOHID_EVT_SLOT_RELEASE          5U
#define TB376FC_IOHID_EVT_DIV_RELEASE           0x3A87U
#define TB376FC_IOHID_EVT_SLOT_APPEND_CHILD     15U
#define TB376FC_IOHID_EVT_DIV_APPEND_CHILD      0x2C9EU
#define TB376FC_IOHID_EVT_SLOT_SET_TIMESTAMP    17U
#define TB376FC_IOHID_EVT_DIV_SET_TIMESTAMP     0x3419U
#define TB376FC_IOHID_EVT_SLOT_SET_PHASE        21U
#define TB376FC_IOHID_EVT_DIV_SET_PHASE         0xF647U
#define TB376FC_IOHID_EVT_SLOT_SET_INT          24U
#define TB376FC_IOHID_EVT_DIV_SET_INT           0x130EU
#define TB376FC_IOHID_EVT_SLOT_SET_FIXED        26U
#define TB376FC_IOHID_EVT_DIV_SET_FIXED         0x6E23U

#define TB376FC_STYLUS_PASSIVE_HID_DESC_LEN     49U
#define TB376FC_STYLUS_PALM_MAX_FINGERS         10U

/* Verified 49-byte passive 0x0D/0x20 Stylus HID descriptor (NEVER fed via handleReport!).
 * Wrapping Physical Usage(0x20) inside Application Usage(0x20) satisfies BOTH IOHIDInterface
 * (PrimaryUsagePage=0x0D, PrimaryUsage=0x20) and IOHIDEventDriver::parseDigitizerElement. */
static const uint8_t kTb376fcStylusPassiveHidDesc[TB376FC_STYLUS_PASSIVE_HID_DESC_LEN] = {
    0x05U, 0x0DU,             /* Usage Page (Digitizers) */
    0x09U, 0x20U,             /* Usage (Stylus) */
    0xA1U, 0x01U,             /* Collection (Application) */
    0x09U, 0x20U,             /*   Usage (Stylus) */
    0xA1U, 0x00U,             /*   Collection (Physical) */
    0x09U, 0x42U,             /*     Usage (Tip Switch) */
    0x09U, 0x32U,             /*     Usage (In Range) */
    0x15U, 0x00U,             /*     Logical Minimum (0) */
    0x25U, 0x01U,             /*     Logical Maximum (1) */
    0x75U, 0x01U,             /*     Report Size (1) */
    0x95U, 0x02U,             /*     Report Count (2) */
    0x81U, 0x02U,             /*     Input (Data, Var, Abs) */
    0x75U, 0x06U,             /*     Report Size (6) */
    0x95U, 0x01U,             /*     Report Count (1) */
    0x81U, 0x03U,             /*     Input (Const) */
    0x05U, 0x01U,             /*     Usage Page (Generic Desktop) */
    0x09U, 0x30U,             /*     Usage (X) */
    0x09U, 0x31U,             /*     Usage (Y) */
    0x15U, 0x00U,             /*     Logical Minimum (0) */
    0x26U, 0x10U, 0x27U,      /*     Logical Maximum (10000) */
    0x75U, 0x10U,             /*     Report Size (16) */
    0x95U, 0x02U,             /*     Report Count (2) */
    0x81U, 0x02U,             /*     Input (Data, Var, Abs) */
    0xC0U,                    /*   End Collection (Physical) */
    0xC0U                     /* End Collection (Application) */
};

/* --- Boot-Arg Configuration --- */
enum Tb376fcStylusInitMode {
    TB376FC_STYLUS_INIT_SKIP   = 0U,
    TB376FC_STYLUS_INIT_ACTIVE = 1U, /* Default: [0x7B,0x01] + [0x7B,0x04,0x02] */
    TB376FC_STYLUS_INIT_STOCK  = 2U  /* Stock Boot_Update_Firmware: [0x7B,0x00] */
};

enum Tb376fcStylusBtnMapMode {
    TB376FC_STYLUS_BTN_MAP_BOTH   = 0U, /* Default: BLE bit0|bit1 -> Double-Tap, bit3 -> Squeeze */
    TB376FC_STYLUS_BTN_MAP_DOUBLE = 1U, /* BLE bit1 only -> Double-Tap, bit3 -> Squeeze */
    TB376FC_STYLUS_BTN_MAP_SINGLE = 2U  /* BLE bit0 only -> Double-Tap, bit3 -> Squeeze */
};

typedef struct Tb376fcStylusConfig {
    uint32_t enabled;    /* tb376fc-stylus (default 1; 0 = instant kill-switch) */
    uint32_t initMode;   /* tb376fc-stylus-init (0|1|2, default 1) */
    uint32_t palmMode;   /* tb376fc-stylus-palm (0|1, default 1) */
    uint32_t btnMap;     /* tb376fc-stylus-btn-map (0|1|2, default 0) */
    uint32_t tiltFlip;        /* tb376fc-stylus-tilt-flip (0..3, default 0; bit0=-tx, bit1=-ty) */
    uint32_t spiSqueeze;      /* tb376fc-stylus-squeeze (0|1, default 0; SPI-only hold fallback) */
    uint32_t palmAreaHard;    /* tb376fc-stylus-palm-area (0=off, 1..255, default 28; unconditional BigPalm) */
    uint32_t palmAreaSession; /* tb376fc-stylus-palm-sarea (0=off, 1..255, default 18; 10s stylus-session) */
} Tb376fcStylusConfig;

static inline Tb376fcStylusConfig tb376fcStylusDefaultConfig(void) {
    Tb376fcStylusConfig cfg;
    cfg.enabled = 1U;
    cfg.initMode = TB376FC_STYLUS_INIT_ACTIVE;
    cfg.palmMode = 1U;
    cfg.btnMap = TB376FC_STYLUS_BTN_MAP_BOTH;
    cfg.tiltFlip = 0U;
    cfg.spiSqueeze = 0U;
    cfg.palmAreaHard = TB376FC_STYLUS_PALM_AREA_HARD_DEFAULT;
    cfg.palmAreaSession = TB376FC_STYLUS_PALM_AREA_SESSION_DEFAULT;
    return cfg;
}

static inline void tb376fcStylusSanitizeConfig(Tb376fcStylusConfig *cfg) {
    if (!cfg) {
        return;
    }
    cfg->enabled = (cfg->enabled != 0U) ? 1U : 0U;
    if (cfg->initMode > TB376FC_STYLUS_INIT_STOCK) {
        cfg->initMode = TB376FC_STYLUS_INIT_ACTIVE;
    }
    cfg->palmMode = (cfg->palmMode != 0U) ? 1U : 0U;
    if (cfg->btnMap > TB376FC_STYLUS_BTN_MAP_SINGLE) {
        cfg->btnMap = TB376FC_STYLUS_BTN_MAP_BOTH;
    }
    cfg->tiltFlip &= 0x03U;
    cfg->spiSqueeze = (cfg->spiSqueeze != 0U) ? 1U : 0U;
    if (cfg->palmAreaHard > 255U) {
        cfg->palmAreaHard = 255U;
    }
    if (cfg->palmAreaSession > 255U) {
        cfg->palmAreaSession = 255U;
    }
}

static inline bool tb376fcStylusApplyBootArg(Tb376fcStylusConfig *cfg,
                                             const char *key,
                                             uint32_t val) {
    if (!cfg || !key) {
        return false;
    }
    if (strcmp(key, "tb376fc-stylus") == 0) {
        cfg->enabled = (val != 0U) ? 1U : 0U;
    } else if (strcmp(key, "tb376fc-stylus-init") == 0) {
        cfg->initMode = val;
    } else if (strcmp(key, "tb376fc-stylus-palm") == 0) {
        cfg->palmMode = (val != 0U) ? 1U : 0U;
    } else if (strcmp(key, "tb376fc-stylus-btn-map") == 0) {
        cfg->btnMap = val;
    } else if (strcmp(key, "tb376fc-stylus-tilt-flip") == 0) {
        cfg->tiltFlip = val;
    } else if (strcmp(key, "tb376fc-stylus-squeeze") == 0) {
        cfg->spiSqueeze = (val != 0U) ? 1U : 0U;
    } else if (strcmp(key, "tb376fc-stylus-palm-area") == 0) {
        cfg->palmAreaHard = val;
    } else if (strcmp(key, "tb376fc-stylus-palm-sarea") == 0) {
        cfg->palmAreaSession = val;
    } else {
        return false;
    }
    tb376fcStylusSanitizeConfig(cfg);
    return true;
}

/* --- NT36536 13-Byte Pen Packet Parser (All 11 Hardware Spec Fixes) --- */
typedef enum Tb376fcStylusPktKind {
    TB376FC_STYLUS_PKT_INVALID = 0,
    TB376FC_STYLUS_PKT_IDLE    = 1,
    TB376FC_STYLUS_PKT_COORD   = 2,
    TB376FC_STYLUS_PKT_OOB     = 3,
    TB376FC_STYLUS_PKT_EXIT    = 4,
    TB376FC_STYLUS_PKT_MAC     = 5,
    TB376FC_STYLUS_PKT_ID      = 6
} Tb376fcStylusPktKind;

typedef struct Tb376fcStylusParsedPacket {
    Tb376fcStylusPktKind kind;
    uint8_t formatId;
    uint8_t toolType;     /* 0x01 pen, 0x02 rubber */
    uint8_t inRange;      /* (distance | pressure) != 0 */
    uint8_t tipDown;      /* (pressure != 0) ONLY — never OR in touchInfo */
    uint8_t barrelBtn1;   /* pktBuf[77] bit 0 (non-BLE fallback) */
    uint8_t barrelBtn2;   /* pktBuf[77] bit 1 */
    uint8_t touchInfo;    /* pktBuf[77] bits [7:2] (FW diag only) */
    uint8_t batteryValid; /* 1 iff rawBatt <= 100 (ignores 0xAA/0xFF) */
    uint8_t batteryPct;   /* 0..100 when batteryValid==1 */
    int8_t  tiltX;        /* clamped [-80..+80] deg, native Portrait X */
    int8_t  tiltY;        /* clamped [-80..+80] deg, native Portrait Y */
    uint16_t rawX;        /* 0..21900 (0.1 px) */
    uint16_t rawY;        /* 0..35040 (0.1 px) */
    uint16_t pressure;    /* 0..4095 (12-bit) */
    uint16_t distance;    /* live continuous 23..138 (2.3..13.8 mm), 0 on touch */
    uint8_t mac[6];       /* 0xF0 reversed BLE MAC pktBuf[72..67] */
    uint32_t penSn;       /* 0xF1 22-bit serial number */
    uint16_t penVid;      /* 0xF1 16-bit VID */
    uint16_t penPid;      /* 0xF1 16-bit PID */
    uint8_t penType;      /* 0xF1 pktBuf[75] (2 = Picasso / AP501U) */
} Tb376fcStylusParsedPacket;

static inline uint16_t tb376fcStylusBe16(const uint8_t *p) {
    return (uint16_t)(((uint16_t)p[0] << 8U) | (uint16_t)p[1]);
}

static inline int8_t tb376fcStylusClampTiltDeg(int8_t rawDeg) {
    if (rawDeg < TB376FC_STYLUS_TILT_MIN_DEG) {
        return (int8_t)TB376FC_STYLUS_TILT_MIN_DEG;
    }
    if (rawDeg > TB376FC_STYLUS_TILT_MAX_DEG) {
        return (int8_t)TB376FC_STYLUS_TILT_MAX_DEG;
    }
    return rawDeg;
}

/* Parse 1-indexed 109-byte NT36536 event buffer (pktBuf[0]==0x00, pen at pktBuf[66..78]).
 * Never validates a bogus pen tail checksum at pktBuf[79]. */
static inline Tb376fcStylusPktKind tb376fcStylusParsePacket(
    const uint8_t *pktBuf,
    size_t pktLen,
    Tb376fcStylusParsedPacket *out) {
    if (!out) {
        return TB376FC_STYLUS_PKT_INVALID;
    }
    memset(out, 0, sizeof(*out));
    if (!pktBuf || pktLen < TB376FC_STYLUS_PKT_BUF_LEN || pktBuf[0] != 0x00U) {
        out->kind = TB376FC_STYLUS_PKT_INVALID;
        return out->kind;
    }

    const uint8_t fmt = pktBuf[TB376FC_STYLUS_PEN_OFFSET];
    out->formatId = fmt;

    if (fmt == TB376FC_STYLUS_FMT_PEN || fmt == TB376FC_STYLUS_FMT_RUBBER) {
        const uint16_t rawX = tb376fcStylusBe16(pktBuf + 67U);
        const uint16_t rawY = tb376fcStylusBe16(pktBuf + 69U);
        if (rawX > TB376FC_STYLUS_RAW_MAX_X || rawY > TB376FC_STYLUS_RAW_MAX_Y) {
            /* Drop corrupted OOB frame — never clamp to bezel edge! */
            out->rawX = rawX;
            out->rawY = rawY;
            out->kind = TB376FC_STYLUS_PKT_OOB;
            return out->kind;
        }
        uint16_t rawP = tb376fcStylusBe16(pktBuf + 71U);
        if (rawP > TB376FC_STYLUS_PRESSURE_MAX) {
            rawP = TB376FC_STYLUS_PRESSURE_MAX;
        }
        const int8_t tx = tb376fcStylusClampTiltDeg((int8_t)pktBuf[73]);
        const int8_t ty = tb376fcStylusClampTiltDeg((int8_t)pktBuf[74]);
        const uint16_t dist = tb376fcStylusBe16(pktBuf + 75U);
        const uint8_t btnByte = pktBuf[77];
        const uint8_t rawBatt = pktBuf[78];

        out->kind = TB376FC_STYLUS_PKT_COORD;
        out->toolType = fmt;
        out->rawX = rawX;
        out->rawY = rawY;
        out->pressure = rawP;
        out->tiltX = tx;
        out->tiltY = ty;
        out->distance = dist;
        out->tipDown = (rawP != 0U) ? 1U : 0U;
        out->inRange = ((dist | rawP) != 0U) ? 1U : 0U;
        out->barrelBtn1 = (uint8_t)(btnByte & 0x01U);
        out->barrelBtn2 = (uint8_t)((btnByte >> 1U) & 0x01U);
        out->touchInfo = (uint8_t)((btnByte >> 2U) & 0x3FU);
        if (rawBatt <= 100U) {
            out->batteryValid = 1U;
            out->batteryPct = rawBatt;
        } else {
            out->batteryValid = 0U;
            out->batteryPct = 0U;
        }
        return out->kind;
    }

    if (fmt == TB376FC_STYLUS_FMT_EXIT) {
        out->kind = TB376FC_STYLUS_PKT_EXIT;
        return out->kind;
    }

    if (fmt == TB376FC_STYLUS_FMT_MAC) {
        out->kind = TB376FC_STYLUS_PKT_MAC;
        /* Reversed wire order: pktBuf[72..67] -> mac[0..5] */
        out->mac[0] = pktBuf[72];
        out->mac[1] = pktBuf[71];
        out->mac[2] = pktBuf[70];
        out->mac[3] = pktBuf[69];
        out->mac[4] = pktBuf[68];
        out->mac[5] = pktBuf[67];
        return out->kind;
    }

    if (fmt == TB376FC_STYLUS_FMT_ID) {
        const uint8_t b0 = pktBuf[67];
        const uint8_t b1 = pktBuf[68];
        const uint8_t b2 = pktBuf[69];
        const uint8_t b3 = pktBuf[70];
        const uint8_t b4 = pktBuf[71];
        const uint8_t b5 = pktBuf[72];
        const uint8_t b6 = pktBuf[73];
        const uint8_t b8 = pktBuf[75];
        const uint8_t vidLo = (uint8_t)((b2 >> 6U) | ((b3 & 0x3FU) << 2U));
        const uint8_t vidHi = (uint8_t)((b3 >> 6U) | ((b4 & 0x3FU) << 2U));
        const uint8_t pidLo = (uint8_t)((b4 >> 6U) | ((b5 & 0x3FU) << 2U));
        const uint8_t pidHi = (uint8_t)((b5 >> 6U) | ((b6 & 0x3FU) << 2U));

        out->kind = TB376FC_STYLUS_PKT_ID;
        out->penSn = (uint32_t)b0 | ((uint32_t)b1 << 8U) | (((uint32_t)(b2 & 0x3FU)) << 16U);
        out->penVid = (uint16_t)((uint16_t)vidLo | ((uint16_t)vidHi << 8U));
        out->penPid = (uint16_t)((uint16_t)pidLo | ((uint16_t)pidHi << 8U));
        out->penType = b8;
        return out->kind;
    }

    out->kind = TB376FC_STYLUS_PKT_IDLE;
    return out->kind;
}

/* --- NT36536 HOST_CMD (0x130950) Encoder & Bus Handshake --- */
typedef int (*Tb376fcStylusBusWriteFn)(void *ctx, uint32_t addr, const uint8_t *data, size_t len);
typedef int (*Tb376fcStylusBusRead8Fn)(void *ctx, uint32_t addr, uint8_t *outVal);
typedef void (*Tb376fcStylusBusDelayUsFn)(void *ctx, uint32_t us);

static inline size_t tb376fcStylusEncodeSupportPenCmd(uint8_t val, uint8_t outBuf[4]) {
    if (!outBuf) return 0U;
    outBuf[0] = TB376FC_STYLUS_HOST_CMD_SUPPORT_PEN;
    outBuf[1] = (val <= 3U) ? val : 0U;
    return 2U;
}

static inline size_t tb376fcStylusEncodePenTypeCmd(uint8_t penType, uint8_t outBuf[4]) {
    if (!outBuf) return 0U;
    outBuf[0] = TB376FC_STYLUS_HOST_CMD_SUPPORT_PEN;
    outBuf[1] = 0x04U;
    outBuf[2] = penType;
    return 3U;
}

static inline size_t tb376fcStylusEncodeDockCmd(uint8_t penDocked, uint8_t outBuf[4]) {
    if (!outBuf) return 0U;
    outBuf[0] = TB376FC_STYLUS_HOST_CMD_ATTACHED;
    outBuf[1] = (penDocked != 0U) ? 1U : 0U;
    return 2U;
}

/* Writes cmd[0..cmdLen-1] to 0x130950 and polls 0x130950 up to 20 x 1 ms for 0x00 ack.
 * Returns 0 on ack, -1 on bad args, -2 on write/read IO error, -3 on ack timeout. */
static inline int tb376fcStylusSendHostCmd(
    void *ctx,
    Tb376fcStylusBusWriteFn writeFn,
    Tb376fcStylusBusRead8Fn read8Fn,
    Tb376fcStylusBusDelayUsFn delayUsFn,
    const uint8_t *cmd,
    size_t cmdLen,
    uint32_t *outAckPolls) {
    if (outAckPolls) {
        *outAckPolls = 0U;
    }
    if (!writeFn || !read8Fn || !cmd || cmdLen == 0U || cmdLen > 8U) {
        return -1;
    }
    if (writeFn(ctx, TB376FC_STYLUS_HOST_CMD_ADDR, cmd, cmdLen) != 0) {
        return -2;
    }
    for (uint32_t i = 0U; i < TB376FC_STYLUS_HOST_CMD_ACK_RETRIES; ++i) {
        if (delayUsFn) {
            delayUsFn(ctx, TB376FC_STYLUS_HOST_CMD_ACK_POLL_US);
        }
        uint8_t ack = 0xFFU;
        if (read8Fn(ctx, TB376FC_STYLUS_HOST_CMD_ADDR, &ack) != 0) {
            return -2;
        }
        if (outAckPolls) {
            *outAckPolls = i + 1U;
        }
        if (ack == 0x00U) {
            return 0;
        }
        /* Stock nvt_touch.ko nvt_cmd_store (0x90d8..0x9128) re-writes the command if FW has
         * overwritten/reinitialized 0x130950 during a boot/REK boundary without consuming it. */
        if (ack != cmd[0] && (i + 1U) < TB376FC_STYLUS_HOST_CMD_ACK_RETRIES) {
            if (writeFn(ctx, TB376FC_STYLUS_HOST_CMD_ADDR, cmd, cmdLen) != 0) {
                return -2;
            }
        }
    }
    return -3;
}

/* --- Sub-Pixel Coordinates, Pressure, Continuous 3D Hover Z & Pure-Integer Tilt->Polar --- */
static inline void tb376fcStylusMapCoordsQ16(
    uint16_t rawX,
    uint16_t rawY,
    uint32_t dispRot,
    bool fullPanel,
    uint32_t vpW,
    uint32_t vpH,
    uint32_t topOffset,
    int32_t *outXQ16,
    int32_t *outYQ16,
    uint16_t *outDispX,
    uint16_t *outDispY) {
    const uint32_t cx = (rawX > TB376FC_STYLUS_RAW_MAX_X) ? TB376FC_STYLUS_RAW_MAX_X : (uint32_t)rawX;
    const uint32_t cy = (rawY > TB376FC_STYLUS_RAW_MAX_Y) ? TB376FC_STYLUS_RAW_MAX_Y : (uint32_t)rawY;

    uint32_t px = (cx * TB376FC_STYLUS_PANEL_SHORT_PX) / TB376FC_STYLUS_RAW_MAX_X;
    if (px >= TB376FC_STYLUS_PANEL_SHORT_PX) px = TB376FC_STYLUS_PANEL_SHORT_PX - 1U;
    uint32_t py = (cy * TB376FC_STYLUS_PANEL_LONG_PX) / TB376FC_STYLUS_RAW_MAX_Y;
    if (py >= TB376FC_STYLUS_PANEL_LONG_PX) py = TB376FC_STYLUS_PANEL_LONG_PX - 1U;

    const uint32_t dispX = py;                                          /* [0..3503], left -> right */
    const uint32_t dispY = (TB376FC_STYLUS_PANEL_SHORT_PX - 1U) - px;   /* [0..2189], top  -> bottom */
    if (outDispX) *outDispX = (uint16_t)dispX;
    if (outDispY) *outDispY = (uint16_t)dispY;

    int32_t xQ16 = 0;
    int32_t yQ16 = 0;
    if (fullPanel && dispRot == 270U) {
        /* Full 0.1 px native Portrait sub-pixel precision (no intermediate 1 px truncation!) */
        xQ16 = (int32_t)(((uint64_t)cx * UINT64_C(65536) + UINT64_C(10950)) / UINT64_C(21900));
        yQ16 = (int32_t)(((uint64_t)cy * UINT64_C(65536) + UINT64_C(17520)) / UINT64_C(35040));
    } else {
        const uint32_t effW = (vpW >= 1000U) ? vpW : TB376FC_STYLUS_PANEL_LONG_PX;
        const uint32_t effH = (vpH >= 1000U) ? vpH : TB376FC_STYLUS_PANEL_SHORT_PX;
        const uint32_t maxX = (effW > 1U) ? (effW - 1U) : 3503U;
        const uint32_t maxY = (effH > 1U) ? (effH - 1U) : 2189U;
        uint32_t sx = (dispX <= maxX) ? dispX : maxX;
        uint32_t sy = 0U;
        if (fullPanel) {
            sy = (dispY <= maxY) ? dispY : maxY;
        } else if (dispY >= topOffset) {
            const uint32_t relY = dispY - topOffset;
            sy = (relY <= maxY) ? relY : maxY;
        }
        if (dispRot == 270U) {
            xQ16 = (int32_t)(((uint64_t)(maxY - sy) * UINT64_C(65536) + (maxY / 2U)) / maxY);
            yQ16 = (int32_t)(((uint64_t)sx * UINT64_C(65536) + (maxX / 2U)) / maxX);
        } else if (dispRot == 90U) {
            xQ16 = (int32_t)(((uint64_t)sy * UINT64_C(65536) + (maxY / 2U)) / maxY);
            yQ16 = (int32_t)(((uint64_t)(maxX - sx) * UINT64_C(65536) + (maxX / 2U)) / maxX);
        } else if (dispRot == 180U) {
            xQ16 = (int32_t)(((uint64_t)(maxX - sx) * UINT64_C(65536) + (maxX / 2U)) / maxX);
            yQ16 = (int32_t)(((uint64_t)(maxY - sy) * UINT64_C(65536) + (maxY / 2U)) / maxY);
        } else {
            xQ16 = (int32_t)(((uint64_t)sx * UINT64_C(65536) + (maxX / 2U)) / maxX);
            yQ16 = (int32_t)(((uint64_t)sy * UINT64_C(65536) + (maxY / 2U)) / maxY);
        }
    }
    if (xQ16 < 0) xQ16 = 0;
    if (xQ16 > 65536) xQ16 = 65536;
    if (yQ16 < 0) yQ16 = 0;
    if (yQ16 > 65536) yQ16 = 65536;
    if (outXQ16) *outXQ16 = xQ16;
    if (outYQ16) *outYQ16 = yQ16;
}

static inline int32_t tb376fcStylusPressureToQ16(uint16_t pressure) {
    if (pressure == 0U) {
        return 0;
    }
    const uint64_t p = (pressure > TB376FC_STYLUS_PRESSURE_MAX)
                           ? (uint64_t)TB376FC_STYLUS_PRESSURE_MAX
                           : (uint64_t)pressure;
    const uint64_t maxGramsQ16 = ((uint64_t)TB376FC_STYLUS_MAX_PRESSURE_GRAMS) << 16U;
    int32_t q = (int32_t)((p * maxGramsQ16 + UINT64_C(2047)) / UINT64_C(4095));
    if (q < TB376FC_STYLUS_MIN_TOUCH_PRESSURE_Q16) {
        q = TB376FC_STYLUS_MIN_TOUCH_PRESSURE_Q16;
    }
    if (q > (int32_t)maxGramsQ16) {
        q = (int32_t)maxGramsQ16;
    }
    return q;
}

/* Continuous 3D hover height conversion (live AP501U ABS_DISTANCE = 23..138 -> 2.3..12.0 mm).
 * Returns 0 on touchdown (pressure > 0), 4.0 mm fallback ONLY if binary dist==1. */
static inline int32_t tb376fcStylusHoverDistanceToMmQ16(uint16_t distance, uint16_t pressure) {
    if (pressure > 0U || distance == 0U) {
        return 0;
    }
    if (distance == 1U) {
        return TB376FC_STYLUS_FALLBACK_HOVER_MM_Q16;
    }
    uint64_t zQ16 = ((uint64_t)distance * UINT64_C(65536)) / UINT64_C(10);
    if (zQ16 < (uint64_t)TB376FC_STYLUS_MIN_HOVER_MM_Q16) {
        zQ16 = (uint64_t)TB376FC_STYLUS_MIN_HOVER_MM_Q16;
    }
    if (zQ16 > (uint64_t)TB376FC_STYLUS_MAX_HOVER_MM_Q16) {
        zQ16 = (uint64_t)TB376FC_STYLUS_MAX_HOVER_MM_Q16;
    }
    return (int32_t)zQ16;
}

/* --- Pure-Integer Q16.16 TiltXY -> (Altitude, Azimuth) Conversion (490 B ROM, <0.004 deg err) --- */
#define TB376FC_STYLUS_PI_Q16      205887 /* round(pi * 65536) */
#define TB376FC_STYLUS_PI_HALF_Q16 102944 /* round((pi/2) * 65536) */
#define TB376FC_STYLUS_TWO_PI_Q16  411775 /* round((2*pi) * 65536) */

static const uint16_t kTb376fcStylusAtanLutQ16[65] = {
        0U,  1024U,  2047U,  3070U,  4091U,  5110U,  6126U,  7140U,
     8150U,  9156U, 10158U, 11155U, 12147U, 13133U, 14114U, 15088U,
    16055U, 17015U, 17968U, 18913U, 19850U, 20779U, 21699U, 22610U,
    23512U, 24406U, 25289U, 26163U, 27028U, 27882U, 28727U, 29561U,
    30386U, 31200U, 32003U, 32797U, 33580U, 34353U, 35115U, 35867U,
    36608U, 37340U, 38060U, 38771U, 39472U, 40162U, 40842U, 41512U,
    42172U, 42823U, 43464U, 44095U, 44716U, 45328U, 45931U, 46525U,
    47109U, 47685U, 48251U, 48809U, 49359U, 49899U, 50432U, 50956U,
    51472U
};

static const uint32_t kTb376fcStylusTanLutQ16[90] = {
          0U,    1144U,    2289U,    3435U,    4583U,    5734U,    6888U,    8047U,    9210U,   10380U,
      11556U,   12739U,   13930U,   15130U,   16340U,   17560U,   18792U,   20036U,   21294U,   22566U,
      23853U,   25157U,   26478U,   27818U,   29179U,   30560U,   31964U,   33392U,   34846U,   36327U,
      37837U,   39378U,   40951U,   42560U,   44205U,   45889U,   47615U,   49385U,   51202U,   53070U,
      54991U,   56970U,   59009U,   61113U,   63287U,   65536U,   67865U,   70279U,   72785U,   75391U,
      78103U,   80930U,   83882U,   86969U,   90203U,   93595U,   97161U,  100917U,  104880U,  109070U,
     113512U,  118230U,  123255U,  128622U,  134369U,  140542U,  147196U,  154393U,  162207U,  170727U,
     180059U,  190330U,  201699U,  214359U,  228551U,  244584U,  262851U,  283868U,  308323U,  337153U,
     371673U,  413778U,  466313U,  533748U,  623533U,  749080U,  937208U, 1250501U, 1876705U, 3754555U
};

static inline uint32_t tb376fcStylusIsqrt64(uint64_t n) {
    if (n == 0ULL) {
        return 0U;
    }
    uint64_t bit = UINT64_C(1) << 62U;
    while (bit > n) {
        bit >>= 2U;
    }
    uint64_t res = 0ULL;
    while (bit != 0ULL) {
        if (n >= res + bit) {
            n -= res + bit;
            res = (res >> 1U) + bit;
        } else {
            res >>= 1U;
        }
        bit >>= 2U;
    }
    return (uint32_t)res;
}

static inline int32_t tb376fcStylusAtanOctantQ16(uint64_t y, uint64_t x) {
    /* Precondition: 0 <= y <= x, x > 0 */
    const uint32_t t = (uint32_t)((y << 16U) / x);
    const uint32_t idx = t >> 10U;
    if (idx >= 64U) {
        return (int32_t)kTb376fcStylusAtanLutQ16[64];
    }
    const uint32_t frac = t & 0x3FFU;
    const uint32_t a0 = (uint32_t)kTb376fcStylusAtanLutQ16[idx];
    const uint32_t a1 = (uint32_t)kTb376fcStylusAtanLutQ16[idx + 1U];
    return (int32_t)(a0 + (((a1 - a0) * frac + 512U) >> 10U));
}

static inline int32_t tb376fcStylusAtan2PosQ16(int32_t y, int32_t x) {
    if (x == 0 && y == 0) {
        return 0;
    }
    const uint64_t ax = (x < 0) ? (uint64_t)(-(int64_t)x) : (uint64_t)x;
    const uint64_t ay = (y < 0) ? (uint64_t)(-(int64_t)y) : (uint64_t)y;
    const int32_t ang = (ay <= ax)
                            ? tb376fcStylusAtanOctantQ16(ay, ax)
                            : (TB376FC_STYLUS_PI_HALF_Q16 - tb376fcStylusAtanOctantQ16(ax, ay));
    if (x >= 0 && y >= 0) return ang;
    if (x < 0 && y >= 0)  return TB376FC_STYLUS_PI_Q16 - ang;
    if (x < 0 && y < 0)   return TB376FC_STYLUS_PI_Q16 + ang;
    return (ang > 0) ? (TB376FC_STYLUS_TWO_PI_Q16 - ang) : 0;
}

/* Map NT36536 native Portrait (rawTiltX, rawTiltY) to Portrait CADisplay (txPort, tyPort)
 * without 90-degree double-rotation when display-rotation == 270. */
static inline void tb376fcStylusMapTiltToPortrait(
    int8_t rawTiltX,
    int8_t rawTiltY,
    uint32_t dispRot,
    uint32_t tiltFlip,
    int32_t *outTxPort,
    int32_t *outTyPort) {
    const int32_t rx = (int32_t)tb376fcStylusClampTiltDeg(rawTiltX);
    const int32_t ry = (int32_t)tb376fcStylusClampTiltDeg(rawTiltY);
    int32_t txPort = rx;
    int32_t tyPort = ry;
    if (dispRot != 270U) {
        /* Convert native Portrait sensor tilt to upright landscape (txScr=+ry, tyScr=-rx),
         * then apply display-rotation table. */
        const int32_t txScr = ry;
        const int32_t tyScr = -rx;
        if (dispRot == 0U) {
            txPort = txScr;
            tyPort = tyScr;
        } else if (dispRot == 90U) {
            txPort = tyScr;
            tyPort = -txScr;
        } else if (dispRot == 180U) {
            txPort = -txScr;
            tyPort = -tyScr;
        }
    }
    if ((tiltFlip & 1U) != 0U) txPort = -txPort;
    if ((tiltFlip & 2U) != 0U) tyPort = -tyPort;
    if (outTxPort) *outTxPort = txPort;
    if (outTyPort) *outTyPort = tyPort;
}

static inline void tb376fcStylusTiltToPolarQ16(
    int32_t txPortDeg,
    int32_t tyPortDeg,
    int32_t *outAltQ16,
    int32_t *outAzimQ16) {
    if (txPortDeg < -89) txPortDeg = -89;
    if (txPortDeg > 89)  txPortDeg = 89;
    if (tyPortDeg < -89) tyPortDeg = -89;
    if (tyPortDeg > 89)  tyPortDeg = 89;

    const uint32_t absTx = (txPortDeg < 0) ? (uint32_t)(-txPortDeg) : (uint32_t)txPortDeg;
    const uint32_t absTy = (tyPortDeg < 0) ? (uint32_t)(-tyPortDeg) : (uint32_t)tyPortDeg;
    int32_t dx = (int32_t)kTb376fcStylusTanLutQ16[absTx];
    if (txPortDeg < 0) dx = -dx;
    int32_t dy = (int32_t)kTb376fcStylusTanLutQ16[absTy];
    if (tyPortDeg < 0) dy = -dy;

    const uint64_t r2 = (uint64_t)((int64_t)dx * (int64_t)dx) +
                        (uint64_t)((int64_t)dy * (int64_t)dy);
    const uint32_t r = tb376fcStylusIsqrt64(r2);
    if (r == 0U) {
        if (outAltQ16) *outAltQ16 = 0;
        if (outAzimQ16) *outAzimQ16 = 0;
        return;
    }
    const int32_t alt = (r <= 65536U)
                            ? tb376fcStylusAtanOctantQ16((uint64_t)r, UINT64_C(65536))
                            : (TB376FC_STYLUS_PI_HALF_Q16 -
                               tb376fcStylusAtanOctantQ16(UINT64_C(65536), (uint64_t)r));
    /* Portrait CADisplay (+X right, +Y down) -> HID Azimuth CCW from +X: atan2(-dy, +dx) */
    const int32_t az = tb376fcStylusAtan2PosQ16(-dy, dx);
    if (outAltQ16) *outAltQ16 = alt;
    if (outAzimQ16) *outAzimQ16 = az;
}

/* --- Stylus Digitizer EventMask State Machine --- */
typedef struct Tb376fcStylusHidEvent {
    uint8_t  emit;
    uint8_t  range;
    uint8_t  touch;
    uint8_t  reserved;
    uint32_t eventMask;
    int32_t  xQ16;
    int32_t  yQ16;
    int32_t  zMmQ16;
    int32_t  pressureQ16;
    int32_t  altitudeQ16;
    int32_t  azimuthQ16;
    uint16_t dispX;
    uint16_t dispY;
} Tb376fcStylusHidEvent;

typedef struct Tb376fcStylusState {
    uint8_t  inRange;
    uint8_t  tipDown;
    uint8_t  toolType;
    uint8_t  batteryValid;
    uint8_t  batteryPct;
    uint8_t  macValid;
    uint8_t  idValid;
    uint8_t  penType;
    uint8_t  mac[6];
    uint16_t penVid;
    uint16_t penPid;
    uint32_t penSn;
    int32_t  lastXQ16;
    int32_t  lastYQ16;
    uint16_t lastDispX;
    uint16_t lastDispY;
    uint64_t lastActiveMs;
    uint64_t lastActiveNs;
    uint32_t coordFrames;
    uint32_t oobDrops;
    uint32_t watchdogExits;
    uint32_t cancels;
} Tb376fcStylusState;

static inline void tb376fcStylusStateInit(Tb376fcStylusState *st) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
}

static inline void tb376fcStylusBuildExitEvent(Tb376fcStylusState *st,
                                               bool isCancel,
                                               Tb376fcStylusHidEvent *outEv) {
    memset(outEv, 0, sizeof(*outEv));
    if (!st || (st->inRange == 0U && st->tipDown == 0U)) {
        return;
    }
    uint32_t mask = TB376FC_HID_DIG_EVT_RANGE;
    if (st->tipDown != 0U) {
        mask |= TB376FC_HID_DIG_EVT_TOUCH;
    }
    if (isCancel) {
        mask |= TB376FC_HID_DIG_EVT_CANCEL;
    }
    outEv->emit = 1U;
    outEv->range = 0U;
    outEv->touch = 0U;
    outEv->eventMask = mask;
    outEv->xQ16 = st->lastXQ16;
    outEv->yQ16 = st->lastYQ16;
    outEv->zMmQ16 = 0;
    outEv->pressureQ16 = 0;
    outEv->altitudeQ16 = 0;
    outEv->azimuthQ16 = 0;
    outEv->dispX = st->lastDispX;
    outEv->dispY = st->lastDispY;

    st->inRange = 0U;
    st->tipDown = 0U;
}

static inline void tb376fcStylusStepPacket(
    Tb376fcStylusState *st,
    const Tb376fcStylusConfig *cfg,
    const Tb376fcStylusParsedPacket *pkt,
    uint32_t dispRot,
    bool fullPanel,
    uint32_t vpW,
    uint32_t vpH,
    uint32_t topOffset,
    uint64_t nowMs,
    uint64_t nowNs,
    Tb376fcStylusHidEvent *outEv) {
    if (!outEv) return;
    memset(outEv, 0, sizeof(*outEv));
    if (!st || !pkt) return;

    const uint32_t tiltFlip = cfg ? cfg->tiltFlip : 0U;

    if (pkt->kind == TB376FC_STYLUS_PKT_MAC) {
        memcpy(st->mac, pkt->mac, 6U);
        st->macValid = 1U;
        return;
    }
    if (pkt->kind == TB376FC_STYLUS_PKT_ID) {
        st->penSn = pkt->penSn;
        st->penVid = pkt->penVid;
        st->penPid = pkt->penPid;
        st->penType = pkt->penType;
        st->idValid = 1U;
        return;
    }
    if (pkt->kind == TB376FC_STYLUS_PKT_OOB) {
        st->oobDrops++;
        return;
    }
    if (pkt->kind == TB376FC_STYLUS_PKT_EXIT) {
        if (st->inRange != 0U || st->tipDown != 0U) {
            tb376fcStylusBuildExitEvent(st, false, outEv);
            st->lastActiveMs = nowMs;
            st->lastActiveNs = nowNs;
        }
        return;
    }
    if (pkt->kind != TB376FC_STYLUS_PKT_COORD) {
        return; /* TB376FC_STYLUS_PKT_IDLE / INVALID: no-op */
    }

    if (pkt->batteryValid != 0U) {
        st->batteryValid = 1U;
        st->batteryPct = pkt->batteryPct;
    }
    st->toolType = pkt->toolType;
    st->coordFrames++;

    /* Edge case: format 0x01/0x02 with distance==0 && pressure==0 means out-of-range! */
    if (pkt->inRange == 0U) {
        if (st->inRange != 0U || st->tipDown != 0U) {
            tb376fcStylusBuildExitEvent(st, false, outEv);
            st->lastActiveMs = nowMs;
            st->lastActiveNs = nowNs;
        }
        return;
    }

    int32_t xQ16 = 0;
    int32_t yQ16 = 0;
    uint16_t dispX = 0U;
    uint16_t dispY = 0U;
    tb376fcStylusMapCoordsQ16(pkt->rawX, pkt->rawY, dispRot, fullPanel,
                              vpW, vpH, topOffset, &xQ16, &yQ16, &dispX, &dispY);

    int32_t txPort = 0;
    int32_t tyPort = 0;
    tb376fcStylusMapTiltToPortrait(pkt->tiltX, pkt->tiltY, dispRot, tiltFlip, &txPort, &tyPort);
    int32_t altQ16 = 0;
    int32_t azimQ16 = 0;
    tb376fcStylusTiltToPolarQ16(txPort, tyPort, &altQ16, &azimQ16);

    const uint8_t newRange = 1U;
    const uint8_t newTouch = (pkt->tipDown != 0U) ? 1U : 0U;
    const int32_t zMmQ16 = tb376fcStylusHoverDistanceToMmQ16(pkt->distance, pkt->pressure);
    const int32_t pQ16 = tb376fcStylusPressureToQ16(pkt->pressure);

    uint32_t mask = TB376FC_HID_DIG_EVT_POSITION | TB376FC_HID_DIG_EVT_ATTRIBUTE;
    if (newRange != st->inRange) {
        mask |= TB376FC_HID_DIG_EVT_RANGE;
    }
    if (newTouch != st->tipDown) {
        mask |= TB376FC_HID_DIG_EVT_TOUCH;
    }

    outEv->emit = 1U;
    outEv->range = newRange;
    outEv->touch = newTouch;
    outEv->eventMask = mask;
    outEv->xQ16 = xQ16;
    outEv->yQ16 = yQ16;
    outEv->zMmQ16 = zMmQ16;
    outEv->pressureQ16 = pQ16;
    outEv->altitudeQ16 = altQ16;
    outEv->azimuthQ16 = azimQ16;
    outEv->dispX = dispX;
    outEv->dispY = dispY;

    st->inRange = newRange;
    st->tipDown = newTouch;
    st->lastXQ16 = xQ16;
    st->lastYQ16 = yQ16;
    st->lastDispX = dispX;
    st->lastDispY = dispY;
    st->lastActiveMs = nowMs;
    st->lastActiveNs = nowNs;
}

static inline void tb376fcStylusCheckWatchdog(
    Tb376fcStylusState *st,
    uint64_t nowMs,
    Tb376fcStylusHidEvent *outEv) {
    if (!outEv) return;
    memset(outEv, 0, sizeof(*outEv));
    if (!st || (st->inRange == 0U && st->tipDown == 0U)) {
        return;
    }
    if (nowMs >= st->lastActiveMs &&
        (nowMs - st->lastActiveMs) >= TB376FC_STYLUS_INACTIVITY_WATCHDOG_MS) {
        tb376fcStylusBuildExitEvent(st, false, outEv);
        st->watchdogExits++;
    }
}

static inline void tb376fcStylusCancel(
    Tb376fcStylusState *st,
    Tb376fcStylusHidEvent *outEv) {
    if (!outEv) return;
    memset(outEv, 0, sizeof(*outEv));
    if (!st || (st->inRange == 0U && st->tipDown == 0U)) {
        return;
    }
    tb376fcStylusBuildExitEvent(st, true, outEv);
    st->cancels++;
}

static inline uint32_t tb376fcStylusIsPromoActive(
    uint32_t inRange,
    uint64_t lastActivityNs,
    uint64_t nowNs) {
    if (inRange != 0U) {
        return 1U;
    }
    if (lastActivityNs != 0ULL && nowNs >= lastActivityNs &&
        (nowNs - lastActivityNs) < TB376FC_STYLUS_PROMO_TAIL_NS) {
        return 1U;
    }
    return 0U;
}

/* --- Barrel Button Gesture FSM (BLE HOGP Report ID 3 Primary + SPI Fallback) --- */
typedef struct Tb376fcStylusGestureAction {
    uint8_t emitDoubleTap;    /* 0x27, type=0, tapCount=2, phase=0x04 (Ended) */
    uint8_t emitSqueezeBegan; /* 0x27, type=5, phase=0x01 (Began) */
    uint8_t emitSqueezeEnded; /* 0x27, type=5, phase=0x04 (Ended) */
    uint8_t reserved;
} Tb376fcStylusGestureAction;

typedef struct Tb376fcStylusBtnState {
    uint8_t  bleSqueezeActive;
    uint8_t  spiPrevDown;
    uint8_t  spiSqueezeActive;
    uint8_t  reserved;
    uint64_t bleSqueezeStartMs;
    uint64_t spiDownMs;
    uint64_t lastSpiTapMs;
    uint32_t bleDoubleTaps;
    uint32_t bleSqueezes;
    uint32_t spiDoubleTaps;
    uint32_t spiSqueezes;
} Tb376fcStylusBtnState;

static inline void tb376fcStylusBtnInit(Tb376fcStylusBtnState *st) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
}

/* Process BLE HOGP Report ID 3 gesture bitmask (0x01 single, 0x02 double, 0x04 triple, 0x08 long).
 * Works both off-screen and while hovering! */
static inline void tb376fcStylusBtnStepBle(
    Tb376fcStylusBtnState *st,
    const Tb376fcStylusConfig *cfg,
    uint8_t bleMask,
    uint64_t nowMs,
    Tb376fcStylusGestureAction *outAct) {
    if (!outAct) return;
    memset(outAct, 0, sizeof(*outAct));
    if (!st) return;

    const uint8_t m = (uint8_t)(bleMask & TB376FC_STYLUS_BLE_MASK_ALL);
    if (m == 0U) {
        return;
    }
    const uint32_t mapMode = cfg ? cfg->btnMap : TB376FC_STYLUS_BTN_MAP_BOTH;
    bool triggerDoubleTap = false;
    if (mapMode == TB376FC_STYLUS_BTN_MAP_BOTH) {
        triggerDoubleTap = ((m & (TB376FC_STYLUS_BLE_BIT_SINGLE | TB376FC_STYLUS_BLE_BIT_DOUBLE)) != 0U);
    } else if (mapMode == TB376FC_STYLUS_BTN_MAP_DOUBLE) {
        triggerDoubleTap = ((m & TB376FC_STYLUS_BLE_BIT_DOUBLE) != 0U);
    } else if (mapMode == TB376FC_STYLUS_BTN_MAP_SINGLE) {
        triggerDoubleTap = ((m & TB376FC_STYLUS_BLE_BIT_SINGLE) != 0U);
    }
    if (triggerDoubleTap) {
        outAct->emitDoubleTap = 1U;
        st->bleDoubleTaps++;
    }
    if ((m & TB376FC_STYLUS_BLE_BIT_LONG) != 0U) {
        if (st->bleSqueezeActive == 0U) {
            st->bleSqueezeActive = 1U;
            outAct->emitSqueezeBegan = 1U;
            st->bleSqueezes++;
        }
        st->bleSqueezeStartMs = nowMs;
    }
}

/* Periodic tick to complete the 80 ms BLE Squeeze pulse (Began -> Ended). */
static inline void tb376fcStylusBtnTick(
    Tb376fcStylusBtnState *st,
    uint64_t nowMs,
    Tb376fcStylusGestureAction *outAct) {
    if (!outAct) return;
    memset(outAct, 0, sizeof(*outAct));
    if (!st || st->bleSqueezeActive == 0U) {
        return;
    }
    if (nowMs >= st->bleSqueezeStartMs &&
        (nowMs - st->bleSqueezeStartMs) >= TB376FC_STYLUS_BLE_SQUEEZE_PULSE_MS) {
        st->bleSqueezeActive = 0U;
        outAct->emitSqueezeEnded = 1U;
    }
}

/* Secondary fallback: SPI pktBuf[77] bit 0 barrel button (for non-BLE pens). */
static inline void tb376fcStylusBtnStepSpi(
    Tb376fcStylusBtnState *st,
    const Tb376fcStylusConfig *cfg,
    uint8_t barrelBtn1,
    uint8_t inRange,
    uint64_t nowMs,
    Tb376fcStylusGestureAction *outAct) {
    if (!outAct) return;
    memset(outAct, 0, sizeof(*outAct));
    if (!st) return;

    const uint32_t spiSqueeze = cfg ? cfg->spiSqueeze : 0U;
    const uint8_t down = (inRange != 0U && barrelBtn1 != 0U) ? 1U : 0U;

    if (spiSqueeze == 0U) {
        if (down != 0U && st->spiPrevDown == 0U) {
            if (st->lastSpiTapMs == 0ULL ||
                (nowMs >= st->lastSpiTapMs &&
                 (nowMs - st->lastSpiTapMs) >= TB376FC_STYLUS_SPI_BTN_DEBOUNCE_MS)) {
                outAct->emitDoubleTap = 1U;
                st->lastSpiTapMs = nowMs;
                st->spiDoubleTaps++;
            }
        }
        if (st->spiSqueezeActive != 0U && down == 0U) {
            st->spiSqueezeActive = 0U;
            outAct->emitSqueezeEnded = 1U;
        }
        st->spiPrevDown = down;
        return;
    }

    /* Optional SPI squeeze mode: short tap (<350 ms, >=10 ms) -> Double-Tap; hold >=350 ms -> Squeeze */
    if (down != 0U && st->spiPrevDown == 0U) {
        st->spiDownMs = nowMs;
        st->spiSqueezeActive = 0U;
    } else if (down != 0U && st->spiPrevDown != 0U) {
        if (st->spiSqueezeActive == 0U &&
            nowMs >= st->spiDownMs &&
            (nowMs - st->spiDownMs) >= TB376FC_STYLUS_SPI_SQUEEZE_HOLD_MS) {
            st->spiSqueezeActive = 1U;
            outAct->emitSqueezeBegan = 1U;
            st->spiSqueezes++;
        }
    } else if (down == 0U && st->spiPrevDown != 0U) {
        if (st->spiSqueezeActive != 0U) {
            st->spiSqueezeActive = 0U;
            outAct->emitSqueezeEnded = 1U;
        } else if (inRange != 0U && nowMs >= st->spiDownMs) {
            const uint64_t holdMs = nowMs - st->spiDownMs;
            if (holdMs >= TB376FC_STYLUS_SPI_BTN_MIN_TAP_MS &&
                holdMs < TB376FC_STYLUS_SPI_SQUEEZE_HOLD_MS &&
                (st->lastSpiTapMs == 0ULL ||
                 (nowMs >= st->lastSpiTapMs &&
                  (nowMs - st->lastSpiTapMs) >= TB376FC_STYLUS_SPI_BTN_DEBOUNCE_MS))) {
                outAct->emitDoubleTap = 1U;
                st->lastSpiTapMs = nowMs;
                st->spiDoubleTaps++;
            }
        }
    }
    st->spiPrevDown = down;
}

/* --- Layer-1 Deterministic Palm Rejection FSM (Hover + Tip + BigPalm Area + Pre-Hover Defer) --- */
#define TB376FC_STYLUS_PALM_RSN_NONE          0U
#define TB376FC_STYLUS_PALM_RSN_STYLUS_ACTIVE 1U /* Hover or tip-down active */
#define TB376FC_STYLUS_PALM_RSN_GRACE         2U /* Within 200ms tip/hover grace */
#define TB376FC_STYLUS_PALM_RSN_BIG_AREA      3U /* Unconditional BigPalm touchMajor >= palmAreaHard */
#define TB376FC_STYLUS_PALM_RSN_SESSION_AREA  4U /* Active 10s stylus-session touchMajor >= palmAreaSession */
#define TB376FC_STYLUS_PALM_RSN_SESSION_DEFER 5U /* Dropped during 36ms pre-hover roll-in holdback */

typedef struct Tb376fcStylusPalmContact {
    uint8_t  trackingId; /* 1..10 */
    uint8_t  tipDown;    /* 1=down/move, 0=lift/cancel */
    uint8_t  origIdx;    /* caller index */
    uint8_t  cancelled;  /* 1 if synthetically cancelled (emit Confidence=0 + Cancel 0x80 + Hand 3) */
    uint8_t  area;       /* NT36536 touchMajor (0..255 from pktBuf[off+5]) */
    uint8_t  reason;     /* TB376FC_STYLUS_PALM_RSN_* */
    uint8_t  reserved[2];
} Tb376fcStylusPalmContact;

typedef struct Tb376fcStylusPalmState {
    uint64_t fingerFirstDownMs[TB376FC_STYLUS_PALM_MAX_FINGERS];
    uint8_t  pendingPeakArea[TB376FC_STYLUS_PALM_MAX_FINGERS];
    uint8_t  stylusWasInRange;
    uint8_t  stylusWasTipDown;
    uint32_t deliveredDownMask;
    uint32_t suppressedMask;
    uint32_t pendingMask;
    uint64_t stylusRangeEnterMs;
    uint64_t stylusRangeExitMs;
    uint64_t stylusTipDownMs;
    uint64_t stylusTipUpMs;
    uint64_t stylusLastActiveMs;
    uint32_t suppressedCount;
    uint32_t cancelledCount;
    uint32_t areaRejectedCount;
    uint32_t deferRejectedCount;
} Tb376fcStylusPalmState;

static inline void tb376fcStylusPalmInit(Tb376fcStylusPalmState *st) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
}

static inline void tb376fcStylusPalmReset(Tb376fcStylusPalmState *st) {
    if (!st) return;
    memset(st->fingerFirstDownMs, 0, sizeof(st->fingerFirstDownMs));
    memset(st->pendingPeakArea, 0, sizeof(st->pendingPeakArea));
    st->deliveredDownMask = 0U;
    st->suppressedMask = 0U;
    st->pendingMask = 0U;
    st->stylusWasInRange = 0U;
    st->stylusWasTipDown = 0U;
    st->stylusRangeEnterMs = 0ULL;
    st->stylusRangeExitMs = 0ULL;
    st->stylusTipDownMs = 0ULL;
    st->stylusTipUpMs = 0ULL;
    st->stylusLastActiveMs = 0ULL;
}

/* Keep hover/tip/session timestamps accurate even on stylus-only frames (zero fingers). */
static inline void tb376fcStylusPalmSyncStylus(
    Tb376fcStylusPalmState *st,
    uint8_t stylusInRange,
    uint8_t stylusTipDown,
    uint64_t nowMs) {
    if (!st) return;
    const uint8_t tipNow = (stylusTipDown != 0U) ? 1U : 0U;
    const uint8_t rangeNow = (stylusInRange != 0U || tipNow != 0U) ? 1U : 0U;

    if (rangeNow != 0U) {
        st->stylusLastActiveMs = nowMs;
    }

    if (rangeNow != 0U && st->stylusWasInRange == 0U) {
        st->stylusWasInRange = 1U;
        st->stylusRangeEnterMs = nowMs;
    } else if (rangeNow == 0U && st->stylusWasInRange != 0U) {
        st->stylusWasInRange = 0U;
        st->stylusRangeExitMs = nowMs;
    }

    if (tipNow != 0U && st->stylusWasTipDown == 0U) {
        st->stylusWasTipDown = 1U;
        st->stylusTipDownMs = nowMs;
    } else if (tipNow == 0U && st->stylusWasTipDown != 0U) {
        st->stylusWasTipDown = 0U;
        st->stylusTipUpMs = nowMs;
    }
}

static inline void tb376fcStylusPalmFilterStep(
    Tb376fcStylusPalmState *st,
    const Tb376fcStylusConfig *cfg,
    uint8_t stylusInRange,
    uint8_t stylusTipDown,
    uint64_t nowMs,
    const Tb376fcStylusPalmContact *inContacts,
    uint8_t inCount,
    Tb376fcStylusPalmContact *outContacts,
    uint8_t *outCount,
    uint32_t *outSuppressedDelta) {
    if (outCount) *outCount = 0U;
    if (outSuppressedDelta) *outSuppressedDelta = 0U;
    if (!st || !inContacts || !outContacts || !outCount) {
        return;
    }

    tb376fcStylusPalmSyncStylus(st, stylusInRange, stylusTipDown, nowMs);
    const uint8_t tipNow = (stylusTipDown != 0U) ? 1U : 0U;
    const uint8_t rangeNow = (stylusInRange != 0U || tipNow != 0U) ? 1U : 0U;

    const uint32_t palmEnabled = (cfg && cfg->palmMode != 0U) ? 1U : 0U;
    const uint32_t areaHard = cfg ? cfg->palmAreaHard : TB376FC_STYLUS_PALM_AREA_HARD_DEFAULT;
    const uint32_t areaSess = cfg ? cfg->palmAreaSession : TB376FC_STYLUS_PALM_AREA_SESSION_DEFAULT;
    const bool inTipGrace = (tipNow == 0U && st->stylusTipUpMs != 0ULL &&
                             nowMs >= st->stylusTipUpMs &&
                             (nowMs - st->stylusTipUpMs) < TB376FC_STYLUS_PALM_TIP_GRACE_MS);
    const bool inHoverGrace = (rangeNow == 0U && st->stylusRangeExitMs != 0ULL &&
                               nowMs >= st->stylusRangeExitMs &&
                               (nowMs - st->stylusRangeExitMs) < TB376FC_STYLUS_PALM_HOVER_GRACE_MS);
    const bool inStylusSession = (palmEnabled != 0U) &&
                                 ((rangeNow != 0U) || (tipNow != 0U) ||
                                  (st->stylusLastActiveMs != 0ULL &&
                                   nowMs >= st->stylusLastActiveMs &&
                                   (nowMs - st->stylusLastActiveMs) < TB376FC_STYLUS_PALM_SESSION_MS));
    /* Suppress ALL new finger downs while hovering, touching, or within 200 ms tip/hover grace! */
    const bool suppressNew = (palmEnabled != 0U) &&
                             ((rangeNow != 0U) || (tipNow != 0U) || inTipGrace || inHoverGrace);

    uint8_t nOut = 0U;
    uint32_t supDelta = 0U;
    uint32_t seenMask = 0U;
    const uint8_t nIn = (inCount <= TB376FC_STYLUS_PALM_MAX_FINGERS)
                            ? inCount
                            : (uint8_t)TB376FC_STYLUS_PALM_MAX_FINGERS;

    for (uint8_t i = 0U; i < nIn; ++i) {
        const Tb376fcStylusPalmContact c = inContacts[i];
        if (c.trackingId < 1U || c.trackingId > TB376FC_STYLUS_PALM_MAX_FINGERS) {
            continue;
        }
        const uint32_t idx = (uint32_t)(c.trackingId - 1U);
        const uint32_t bit = (UINT32_C(1) << idx);
        if ((seenMask & bit) != 0U) {
            continue;
        }
        seenMask |= bit;

        if (palmEnabled == 0U) {
            st->suppressedMask &= ~bit;
            st->pendingMask &= ~bit;
            st->pendingPeakArea[idx] = 0U;
            if (c.tipDown != 0U) {
                if ((st->deliveredDownMask & bit) == 0U) {
                    st->fingerFirstDownMs[idx] = nowMs;
                    st->deliveredDownMask |= bit;
                }
            } else {
                st->deliveredDownMask &= ~bit;
                st->fingerFirstDownMs[idx] = 0ULL;
            }
            outContacts[nOut] = c;
            outContacts[nOut].cancelled = 0U;
            outContacts[nOut].reason = TB376FC_STYLUS_PALM_RSN_NONE;
            nOut++;
            continue;
        }

        const bool isBigPalm = (areaHard != 0U) && ((uint32_t)c.area >= areaHard);
        const bool isSessionPalm = inStylusSession && (areaSess != 0U) && ((uint32_t)c.area >= areaSess);

        if (c.tipDown != 0U) {
            if ((st->suppressedMask & bit) != 0U) {
                supDelta++;
                continue;
            }
            if ((st->deliveredDownMask & bit) != 0U) {
                /* Unconditional cancel on stylus hover/tip OR palm-area roll-in expansion:
                 * caller emits Confidence=0 + Cancel(0x80) + ChildEventMask(0x80) + Hand(3). */
                if (rangeNow != 0U || tipNow != 0U || isBigPalm || isSessionPalm) {
                    Tb376fcStylusPalmContact cancelC = c;
                    cancelC.tipDown = 0U;
                    cancelC.cancelled = 1U;
                    cancelC.reason = (rangeNow != 0U || tipNow != 0U)
                                         ? (uint8_t)TB376FC_STYLUS_PALM_RSN_STYLUS_ACTIVE
                                         : (isBigPalm ? (uint8_t)TB376FC_STYLUS_PALM_RSN_BIG_AREA
                                                      : (uint8_t)TB376FC_STYLUS_PALM_RSN_SESSION_AREA);
                    outContacts[nOut++] = cancelC;
                    st->deliveredDownMask &= ~bit;
                    st->suppressedMask |= bit;
                    st->cancelledCount++;
                    if (isBigPalm || isSessionPalm) {
                        st->areaRejectedCount++;
                    }
                    supDelta++;
                    continue;
                }
                outContacts[nOut] = c;
                outContacts[nOut].cancelled = 0U;
                outContacts[nOut].reason = TB376FC_STYLUS_PALM_RSN_NONE;
                nOut++;
                continue;
            }
            if ((st->pendingMask & bit) != 0U) {
                /* Pre-hover / roll-in holdback during active 10 s stylus session:
                 * if stylus enters hover OR area expands to palm size within 36 ms,
                 * silently promote to suppressedMask so iPadOS never sees Touch Began! */
                if (c.area > st->pendingPeakArea[idx]) {
                    st->pendingPeakArea[idx] = c.area;
                }
                const bool peakIsPalm = (areaHard != 0U && (uint32_t)st->pendingPeakArea[idx] >= areaHard) ||
                                        (inStylusSession && areaSess != 0U &&
                                         (uint32_t)st->pendingPeakArea[idx] >= areaSess);
                if (suppressNew || isBigPalm || isSessionPalm || peakIsPalm) {
                    st->pendingMask &= ~bit;
                    st->suppressedMask |= bit;
                    st->deferRejectedCount++;
                    if (isBigPalm || isSessionPalm || peakIsPalm) {
                        st->areaRejectedCount++;
                    }
                    supDelta++;
                    continue;
                }
                if (nowMs >= st->fingerFirstDownMs[idx] &&
                    (nowMs - st->fingerFirstDownMs[idx]) >= TB376FC_STYLUS_PALM_SESSION_DEFER_MS) {
                    /* Survived 36 ms clean & small -> genuine fingertip tap/scroll/zoom! */
                    st->pendingMask &= ~bit;
                    st->deliveredDownMask |= bit;
                    outContacts[nOut] = c;
                    outContacts[nOut].cancelled = 0U;
                    outContacts[nOut].reason = TB376FC_STYLUS_PALM_RSN_NONE;
                    nOut++;
                }
                continue;
            }
            /* Brand-new finger landing */
            if (suppressNew || isBigPalm || isSessionPalm) {
                st->suppressedMask |= bit;
                st->fingerFirstDownMs[idx] = nowMs;
                if (isBigPalm || isSessionPalm) {
                    st->areaRejectedCount++;
                }
                supDelta++;
                continue;
            }
            if (inStylusSession) {
                /* Hold new small contacts for 36 ms during active 10s stylus session
                 * to catch pre-hover landings and frame-1->frame-4 palm roll-in expansion! */
                st->pendingMask |= bit;
                st->fingerFirstDownMs[idx] = nowMs;
                st->pendingPeakArea[idx] = c.area;
                continue;
            }
            st->deliveredDownMask |= bit;
            st->fingerFirstDownMs[idx] = nowMs;
            outContacts[nOut] = c;
            outContacts[nOut].cancelled = 0U;
            outContacts[nOut].reason = TB376FC_STYLUS_PALM_RSN_NONE;
            nOut++;
        } else {
            /* Physical finger lift */
            st->fingerFirstDownMs[idx] = 0ULL;
            st->pendingPeakArea[idx] = 0U;
            if ((st->suppressedMask & bit) != 0U) {
                st->suppressedMask &= ~bit;
                continue;
            }
            if ((st->pendingMask & bit) != 0U) {
                /* Brief <36 ms brush during active stylus session: drop before reaching iPadOS! */
                st->pendingMask &= ~bit;
                st->deferRejectedCount++;
                supDelta++;
                continue;
            }
            if ((st->deliveredDownMask & bit) != 0U) {
                st->deliveredDownMask &= ~bit;
                outContacts[nOut] = c;
                if (rangeNow != 0U || tipNow != 0U || inTipGrace || inHoverGrace) {
                    /* Even if NT36536 FW dropped the resting palm on pen approach, emit a true
                     * palm cancel (Confidence=0 + Hand(3) + Cancel 0x80) so PencilKit undoes any dot! */
                    outContacts[nOut].cancelled = 1U;
                    outContacts[nOut].reason = (rangeNow != 0U || tipNow != 0U)
                                                   ? (uint8_t)TB376FC_STYLUS_PALM_RSN_STYLUS_ACTIVE
                                                   : (uint8_t)TB376FC_STYLUS_PALM_RSN_GRACE;
                    st->cancelledCount++;
                } else {
                    outContacts[nOut].cancelled = 0U;
                    outContacts[nOut].reason = TB376FC_STYLUS_PALM_RSN_NONE;
                }
                nOut++;
            }
        }
    }

    st->suppressedCount += supDelta;
    *outCount = nOut;
    if (outSuppressedDelta) {
        *outSuppressedDelta = supDelta;
    }
}

/* Exact Apple 24A446 MTPencilGestureEventCombinator (0x1b810): 90 ms post-ink double-tap suppression. */
static inline bool tb376fcStylusIsDoubleTapSuppressedPostInk(
    const Tb376fcStylusPalmState *st,
    uint8_t stylusTipDown,
    uint64_t nowMs) {
    if (stylusTipDown != 0U) {
        return true;
    }
    if (st && st->stylusTipUpMs != 0ULL && nowMs >= st->stylusTipUpMs &&
        (nowMs - st->stylusTipUpMs) < TB376FC_STYLUS_POST_INK_DTAP_SUPPRESS_MS) {
        return true;
    }
    return false;
}

/* --- 3-Hall Magnetic Pen-Dock Debouncer FSM (GPIO 157 / 78 / 129, Active-LOW + Power-Up Arming) --- */
typedef struct Tb376fcStylusDockState {
    uint8_t  initialized;
    uint8_t  armed;           /* 0 until first stable 50ms raw==(1,1,1) proves sensor_vddio is up! */
    uint8_t  armPending;
    uint8_t  stableDocked;
    uint8_t  candidateDocked;
    uint8_t  pending;
    uint8_t  reserved[2];
    uint64_t armSinceMs;
    uint64_t candidateSinceMs;
    uint32_t transitions;
    uint32_t glitchesRejected;
} Tb376fcStylusDockState;

/* Active-LOW: any of pen1(157), pen2(78), pen3(129) == 0 -> docked (1). */
static inline uint8_t tb376fcStylusDockRawFromLevels(
    uint32_t pen1InOutVal,
    uint32_t pen2InOutVal,
    uint32_t pen3InOutVal) {
    return (((pen1InOutVal & 1U) == 0U) ||
            ((pen2InOutVal & 1U) == 0U) ||
            ((pen3InOutVal & 1U) == 0U)) ? 1U : 0U;
}

static inline uint8_t tb376fcStylusDockAllHigh(
    uint32_t pen1InOutVal,
    uint32_t pen2InOutVal,
    uint32_t pen3InOutVal) {
    return (((pen1InOutVal & 1U) != 0U) &&
            ((pen2InOutVal & 1U) != 0U) &&
            ((pen3InOutVal & 1U) != 0U)) ? 1U : 0U;
}

static inline void tb376fcStylusDockInitUnarmed(Tb376fcStylusDockState *st) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
    st->initialized = 1U;
    st->armed = 0U;
    st->stableDocked = 0U;
}

static inline void tb376fcStylusDockInit(Tb376fcStylusDockState *st,
                                         uint8_t initialDocked,
                                         uint64_t nowMs) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
    st->initialized = 1U;
    st->armed = 1U;
    st->stableDocked = (initialDocked != 0U) ? 1U : 0U;
    st->candidateDocked = st->stableDocked;
    st->candidateSinceMs = nowMs;
}

static inline void tb376fcStylusDockStep(Tb376fcStylusDockState *st,
                                         uint8_t rawDocked,
                                         uint64_t nowMs,
                                         uint8_t *outChanged,
                                         uint8_t *outStableDocked) {
    if (outChanged) *outChanged = 0U;
    if (!st) {
        if (outStableDocked) *outStableDocked = 0U;
        return;
    }
    const uint8_t sample = (rawDocked != 0U) ? 1U : 0U;
    if (st->initialized == 0U) {
        tb376fcStylusDockInit(st, sample, nowMs);
        if (outStableDocked) *outStableDocked = st->stableDocked;
        return;
    }
    if (st->armed == 0U) {
        if (outStableDocked) *outStableDocked = 0U;
        return;
    }
    if (sample == st->stableDocked) {
        if (st->pending != 0U) {
            st->pending = 0U;
            st->candidateDocked = st->stableDocked;
            st->glitchesRejected++;
        }
    } else if (st->pending == 0U || sample != st->candidateDocked) {
        if (st->pending != 0U) {
            st->glitchesRejected++;
        }
        st->pending = 1U;
        st->candidateDocked = sample;
        st->candidateSinceMs = nowMs;
    } else if (nowMs >= st->candidateSinceMs &&
               (nowMs - st->candidateSinceMs) >= TB376FC_STYLUS_DOCK_DEBOUNCE_MS) {
        st->stableDocked = st->candidateDocked;
        st->pending = 0U;
        st->transitions++;
        if (outChanged) *outChanged = 1U;
    }
    if (outStableDocked) {
        *outStableDocked = st->stableDocked;
    }
}

/* Full 3-Hall step with power-up arming: suppresses pre-sensor_vddio raw=(0,0,0) false dock
 * until raw==(1,1,1) is observed stably for 50 ms, then runs normal 50 ms debounced dock/undock. */
static inline void tb376fcStylusDockStepLevels(Tb376fcStylusDockState *st,
                                               uint32_t pen1InOutVal,
                                               uint32_t pen2InOutVal,
                                               uint32_t pen3InOutVal,
                                               uint64_t nowMs,
                                               uint8_t *outChanged,
                                               uint8_t *outStableDocked,
                                               uint8_t *outJustArmed) {
    if (outChanged) *outChanged = 0U;
    if (outJustArmed) *outJustArmed = 0U;
    if (!st) {
        if (outStableDocked) *outStableDocked = 0U;
        return;
    }
    if (st->initialized == 0U) {
        tb376fcStylusDockInitUnarmed(st);
    }
    if (st->armed == 0U) {
        const uint8_t allHigh = tb376fcStylusDockAllHigh(pen1InOutVal, pen2InOutVal, pen3InOutVal);
        if (allHigh != 0U) {
            if (st->armPending == 0U) {
                st->armPending = 1U;
                st->armSinceMs = nowMs;
            } else if (nowMs >= st->armSinceMs &&
                       (nowMs - st->armSinceMs) >= TB376FC_STYLUS_DOCK_DEBOUNCE_MS) {
                st->armed = 1U;
                st->armPending = 0U;
                st->stableDocked = 0U;
                st->candidateDocked = 0U;
                st->pending = 0U;
                if (outJustArmed) *outJustArmed = 1U;
            }
        } else {
            if (st->armPending != 0U) {
                st->armPending = 0U;
                st->glitchesRejected++;
            }
        }
        if (outStableDocked) *outStableDocked = 0U;
        return;
    }

    const uint8_t rawDocked = tb376fcStylusDockRawFromLevels(pen1InOutVal, pen2InOutVal, pen3InOutVal);
    tb376fcStylusDockStep(st, rawDocked, nowMs, outChanged, outStableDocked);
}

/* Gate for dispatching NT36536 dock SPI command (0x7E) strictly inside pollActiveLock_:
 * blocks SPI writes when display sleep is pending, LPWG SPI is silenced, or stylus 0x7B
 * resume init has not yet run + settled for TB376FC_STYLUS_DOCK_POST_INIT_SETTLE_MS. */
static inline uint8_t tb376fcStylusShouldDispatchDockSpi(
    uint8_t dockCmdPending,
    uint8_t dockArmed,
    uint8_t spiReady,
    uint8_t liveAwake,
    uint8_t dispSleepPending,
    uint8_t spiSilenced,
    uint8_t reinitPending,
    uint64_t nowMs,
    uint64_t lastInitMs) {
    if (dockCmdPending == 0U || dockArmed == 0U || spiReady == 0U ||
        liveAwake == 0U || dispSleepPending != 0U || spiSilenced != 0U ||
        reinitPending != 0U) {
        return 0U;
    }
    if (lastInitMs != 0ULL &&
        (nowMs < lastInitMs || (nowMs - lastInitMs) < TB376FC_STYLUS_DOCK_POST_INIT_SETTLE_MS)) {
        return 0U;
    }
    return 1U;
}

/* Split a microsecond bus delay into yielding sleep ms (>= 1000 us) + short spin us (< 1000 us)
 * so host-command ACK polling never busy-spins CPUs for 20..40 ms while holding locks. */
static inline void tb376fcStylusSplitDelayUs(
    uint32_t us,
    uint32_t *outSleepMs,
    uint32_t *outSpinUs) {
    if (outSleepMs) {
        *outSleepMs = us / 1000U;
    }
    if (outSpinUs) {
        *outSpinUs = us % 1000U;
    }
}

/* Gate BLE stylus barrel/squeeze gestures strictly to live-awake display state so an accidental
 * click during S2Idle sleep neither wakes pollThread_ nor latches a phantom gesture on wake. */
static inline uint8_t tb376fcStylusShouldAcceptBleGesture(
    uint8_t gestureMask,
    uint8_t displayLiveAwake) {
    if (displayLiveAwake == 0U) {
        return 0U;
    }
    return ((gestureMask & TB376FC_STYLUS_BLE_MASK_ALL) != 0U) ? 1U : 0U;
}

/* Returns 1 once stylus driver discovery & SurfaceDimensions sync are complete, including the
 * terminal fail-closed state where an attached IOHIDEventDriver failed the BTI+PACIBSP ABI
 * prologue check (stops permanent 1 Hz IORegistry churn & preserves 0 Hz S2Idle deep sleep). */
static inline uint8_t tb376fcStylusIsSyncComplete(
    uint8_t hasEventDriver,
    uint8_t abiOk,
    uint8_t sdimSynced) {
    if (hasEventDriver == 0U) {
        return 0U;
    }
    if (abiOk == 0U) {
        return 1U;
    }
    return (sdimSynced != 0U) ? 1U : 0U;
}

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_STYLUS_H */
