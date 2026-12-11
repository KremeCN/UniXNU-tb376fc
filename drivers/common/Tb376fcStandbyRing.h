/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP)
 * 24 KiB Static BSS CRC-32 Standby Telemetry Ring ("PWR1")
 *
 * Freestanding ISO C11 (-pedantic) + C++17 header:
 *   - 0 floating-point / SIMD instructions (pure integer IEEE 802.3 CRC-32)
 *   - 0 dynamic allocations (fixed 512 x 48 B = 24,576 B = 24 KiB BSS storage)
 *   - 0 WC-unsafe libc builtins (_memcpy/_memset/_bzero avoided via volatile byte loops)
 *   - Exact C ABI exported by libTb376fcSmartBattery.a for W1-A1T1 USB DebugLog
 *     CMD_PWR_RING_PULL (0x89) and S2Idle sleep/wake hooks.
 */
#ifndef TB376FC_STANDBY_RING_H
#define TB376FC_STANDBY_RING_H

#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 1. Wire Format & Ring Capacity Constants ("PWR1", 24 KiB Static BSS)
 * ============================================================================ */
#define TB376FC_PWR_RING_MAGIC              UINT32_C(0x31525750) /* "PWR1" LE */
#define TB376FC_PWR_RING_VERSION            UINT16_C(1)
#define TB376FC_PWR_RING_HEADER_BYTES       UINT32_C(32)
#define TB376FC_PWR_RING_SAMPLE_BYTES       UINT32_C(48)
#define TB376FC_PWR_RING_CAPACITY           UINT32_C(512)        /* 512 * 48 = 24576 B */
#define TB376FC_PWR_RING_STORAGE_BYTES      UINT32_C(24576)      /* 24 KiB */
#define TB376FC_PWR_RING_MAX_SERIAL_BYTES   (TB376FC_PWR_RING_HEADER_BYTES + TB376FC_PWR_RING_STORAGE_BYTES)
#define TB376FC_PWR_RING_DEFAULT_TICK_HZ    UINT64_C(19200000)   /* SM8735P CNTVCT 19.2 MHz */
#define TB376FC_PWR_RING_UNPLUG_VBUS_MV     UINT32_C(1000)       /* < 1000 mV proves true unplug */

/* Sample flags bitfield (Tb376fcStandbySample.flags) */
#define TB376FC_RING_FLAG_USB_ONLINE        UINT16_C(1u << 0)
#define TB376FC_RING_FLAG_PANEL_ON          UINT16_C(1u << 1)
#define TB376FC_RING_FLAG_DSI_ULPS          UINT16_C(1u << 2)
#define TB376FC_RING_FLAG_GPU_SLUMBER       UINT16_C(1u << 3)
#define TB376FC_RING_FLAG_WIFI_PS           UINT16_C(1u << 4)
#define TB376FC_RING_FLAG_VPU_OFF           UINT16_C(1u << 5)
#define TB376FC_RING_FLAG_PSCI_IDLE         UINT16_C(1u << 6)
#define TB376FC_RING_FLAG_USB_SUSPENDED     UINT16_C(1u << 7)
#define TB376FC_RING_FLAG_RING_ACTIVE       UINT16_C(1u << 8)
#define TB376FC_RING_FLAG_VALID             UINT16_C(1u << 9)
#define TB376FC_RING_FLAG_WAKE_EDGE         UINT16_C(1u << 10)

/* Header flags bitfield (Tb376fcStandbyRingHeader.flags) */
#define TB376FC_RING_HDR_FLAG_ACTIVE        UINT32_C(1u << 0)
#define TB376FC_RING_HDR_FLAG_WRAPPED       UINT32_C(1u << 1)
#define TB376FC_RING_HDR_FLAG_TRUNCATED     UINT32_C(1u << 2)
#define TB376FC_RING_HDR_FLAG_LOG_ENABLED   UINT32_C(1u << 3)

/* Wake reason codes recorded via tb376fc_pwr_ring_note_wake() */
#define TB376FC_WAKE_REASON_NONE            UINT32_C(0)
#define TB376FC_WAKE_REASON_POWER_KEY       UINT32_C(1)
#define TB376FC_WAKE_REASON_TAP_TO_WAKE     UINT32_C(2)
#define TB376FC_WAKE_REASON_HALL_COVER      UINT32_C(3)
#define TB376FC_WAKE_REASON_USB_PLUGIN      UINT32_C(4)
#define TB376FC_WAKE_REASON_RTC_ALARM       UINT32_C(5)
#define TB376FC_WAKE_REASON_HID_INPUT       UINT32_C(6)

/* ============================================================================
 * 2. Exact Fixed-Layout Record & Wire Header Structures (0 Implicit Padding)
 * ============================================================================ */
typedef struct Tb376fcStandbySample {
    uint64_t cntvct_ticks;    /* [0..7]   Monotonic hardware timestamp (19.2 MHz CNTVCT) */
    int32_t  ibat_ma;         /* [8..11]  Signed battery current mA (+charge / -discharge) */
    uint32_t vbat_mv;         /* [12..15] Battery voltage mV */
    uint32_t soc_centipct;    /* [16..19] State of charge 0..10000 (0.00%..100.00%) */
    int32_t  batt_temp_dc;    /* [20..23] Battery temp (centi-degC, unified 0.01 C) */
    int32_t  tsens_max_dc;    /* [24..27] Peak SoC TSENS temp (deci-degC, 0.1 C) */
    uint32_t usb_vbus_mv;     /* [28..31] USB VBUS mV (< 1000 mV proves true unplug) */
    uint16_t flags;           /* [32..33] TB376FC_RING_FLAG_* bitmask */
    uint8_t  dfps_hz;         /* [34]     Active display refresh rate (0=sleep, 30/60/120) */
    uint8_t  gpu_opp;         /* [35]     GPU OPP index (0=slumber) */
    uint8_t  cpu_tier;        /* [36]     EPSS CPU tier (0..3, 0xFF=min floor) */
    uint8_t  s2idle_state;    /* [37]     S2Idle state machine (0..4) */
    uint16_t irq_delta_wakes; /* [38..39] Wake/event counter delta since last sample */
    uint8_t  a1_tier;         /* [40]     Active tb376fc-a1-tier (0..4) */
    uint8_t  s2park;          /* [41]     1 when parked in S2Idle, 0 when awake */
    uint16_t wake_reason;     /* [42..43] Last wake reason code */
    uint32_t crc32;           /* [44..47] IEEE 802.3 CRC-32 over wire bytes [0..43] */
} Tb376fcStandbySample;

typedef struct Tb376fcStandbyRingHeader {
    uint32_t magic;            /* [0..3]   TB376FC_PWR_RING_MAGIC ("PWR1") */
    uint16_t version;          /* [4..5]   TB376FC_PWR_RING_VERSION (1) */
    uint16_t record_size;      /* [6..7]   TB376FC_PWR_RING_SAMPLE_BYTES (48) */
    uint32_t total_written;    /* [8..11]  Monotonic total samples pushed */
    uint32_t record_count;     /* [12..15] Number of 48B samples following header */
    uint32_t flags;            /* [16..19] TB376FC_RING_HDR_FLAG_* */
    uint32_t last_wake_reason; /* [20..23] Most recent tb376fc_pwr_ring_note_wake() */
    uint32_t payload_crc32;    /* [24..27] IEEE CRC-32 over record_count * 48 bytes */
    uint32_t header_crc32;     /* [28..31] IEEE CRC-32 over header bytes [0..27] */
} Tb376fcStandbyRingHeader;

typedef struct Tb376fcStandbyRing {
    Tb376fcStandbySample slots[TB376FC_PWR_RING_CAPACITY]; /* Exactly 24,576 B (24 KiB) */
    uint32_t total_written;
    uint32_t active;
    uint32_t log_enabled;
    uint32_t last_wake_reason;
    uint32_t wake_events;
    uint32_t reserved;
} Tb376fcStandbyRing;

typedef struct Tb376fcStandbySummary {
    uint32_t sample_count;
    uint32_t unplugged_count;
    uint32_t steady_count;
    uint32_t crc_errors;
    uint32_t duration_s;
    int32_t  ibat_avg_ma;
    int32_t  ibat_min_ma;
    int32_t  ibat_max_ma;
    uint32_t vbat_start_mv;
    uint32_t vbat_end_mv;
    uint32_t soc_start_centipct;
    uint32_t soc_end_centipct;
    int32_t  tsens_max_dc;
    uint32_t total_wakes;
} Tb376fcStandbySummary;

#ifdef __cplusplus
static_assert(sizeof(Tb376fcStandbySample) == TB376FC_PWR_RING_SAMPLE_BYTES,
              "Tb376fcStandbySample must be exactly 48 bytes");
static_assert(sizeof(Tb376fcStandbyRingHeader) == TB376FC_PWR_RING_HEADER_BYTES,
              "Tb376fcStandbyRingHeader must be exactly 32 bytes");
#else
_Static_assert(sizeof(Tb376fcStandbySample) == TB376FC_PWR_RING_SAMPLE_BYTES,
               "Tb376fcStandbySample must be exactly 48 bytes");
_Static_assert(sizeof(Tb376fcStandbyRingHeader) == TB376FC_PWR_RING_HEADER_BYTES,
               "Tb376fcStandbyRingHeader must be exactly 32 bytes");
#endif

/* ============================================================================
 * 3. Pure-Integer Little-Endian Helpers & IEEE 802.3 CRC-32 (0 FP/SIMD, 0 libc)
 * ============================================================================ */
static inline void tb376fc_ring_zero_volatile(void *dst, size_t n) {
    volatile uint8_t *p = (volatile uint8_t *)dst;
    size_t i = 0U;
    for (i = 0U; i < n; ++i) {
        p[i] = 0U;
    }
}

static inline void tb376fc_ring_copy_volatile(void *dst, const void *src, size_t n) {
    volatile uint8_t *d = (volatile uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    size_t i = 0U;
    for (i = 0U; i < n; ++i) {
        d[i] = s[i];
    }
}

static inline uint16_t tb376fc_ring_rd16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8U));
}

static inline uint32_t tb376fc_ring_rd32(const uint8_t *p) {
    return ((uint32_t)p[0]) |
           ((uint32_t)p[1] << 8U) |
           ((uint32_t)p[2] << 16U) |
           ((uint32_t)p[3] << 24U);
}

static inline uint64_t tb376fc_ring_rd64(const uint8_t *p) {
    return ((uint64_t)tb376fc_ring_rd32(p)) |
           (((uint64_t)tb376fc_ring_rd32(p + 4U)) << 32U);
}

static inline void tb376fc_ring_wr16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xffU);
    p[1] = (uint8_t)((v >> 8U) & 0xffU);
}

static inline void tb376fc_ring_wr32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xffU);
    p[1] = (uint8_t)((v >> 8U) & 0xffU);
    p[2] = (uint8_t)((v >> 16U) & 0xffU);
    p[3] = (uint8_t)((v >> 24U) & 0xffU);
}

static inline void tb376fc_ring_wr64(uint8_t *p, uint64_t v) {
    tb376fc_ring_wr32(p, (uint32_t)(v & UINT64_C(0xffffffff)));
    tb376fc_ring_wr32(p + 4U, (uint32_t)((v >> 32U) & UINT64_C(0xffffffff)));
}

/* Pure integer IEEE 802.3 CRC-32 (reflected polynomial 0xEDB88320, init/xorout 0xFFFFFFFF). */
static inline uint32_t tb376fc_standby_crc32_update(
    uint32_t crc_state,
    const uint8_t *data,
    size_t len) {
    uint32_t crc = crc_state;
    size_t i = 0U;
    if (!data) {
        return crc;
    }
    for (i = 0U; i < len; ++i) {
        uint32_t bit = 0U;
        crc ^= (uint32_t)data[i];
        for (bit = 0U; bit < 8U; ++bit) {
            const uint32_t mask = (uint32_t)(0U - (crc & 1U));
            crc = (crc >> 1U) ^ (UINT32_C(0xedb88320) & mask);
        }
    }
    return crc;
}

static inline uint32_t tb376fc_standby_crc32(const uint8_t *data, size_t len) {
    return ~tb376fc_standby_crc32_update(UINT32_C(0xffffffff), data, len);
}

/* ============================================================================
 * 4. Sample Serialization, Verification & Ring Operations
 * ============================================================================ */
static inline void tb376fc_standby_sample_encode(
    const Tb376fcStandbySample *s,
    uint8_t out_bytes[TB376FC_PWR_RING_SAMPLE_BYTES]) {
    if (!s || !out_bytes) {
        return;
    }
    tb376fc_ring_wr64(out_bytes + 0U, s->cntvct_ticks);
    tb376fc_ring_wr32(out_bytes + 8U, (uint32_t)s->ibat_ma);
    tb376fc_ring_wr32(out_bytes + 12U, s->vbat_mv);
    tb376fc_ring_wr32(out_bytes + 16U, s->soc_centipct);
    tb376fc_ring_wr32(out_bytes + 20U, (uint32_t)s->batt_temp_dc);
    tb376fc_ring_wr32(out_bytes + 24U, (uint32_t)s->tsens_max_dc);
    tb376fc_ring_wr32(out_bytes + 28U, s->usb_vbus_mv);
    tb376fc_ring_wr16(out_bytes + 32U, s->flags);
    out_bytes[34] = s->dfps_hz;
    out_bytes[35] = s->gpu_opp;
    out_bytes[36] = s->cpu_tier;
    out_bytes[37] = s->s2idle_state;
    tb376fc_ring_wr16(out_bytes + 38U, s->irq_delta_wakes);
    out_bytes[40] = s->a1_tier;
    out_bytes[41] = s->s2park;
    tb376fc_ring_wr16(out_bytes + 42U, s->wake_reason);
    tb376fc_ring_wr32(out_bytes + 44U, s->crc32);
}

static inline void tb376fc_standby_sample_decode(
    const uint8_t in_bytes[TB376FC_PWR_RING_SAMPLE_BYTES],
    Tb376fcStandbySample *out_s) {
    if (!in_bytes || !out_s) {
        return;
    }
    out_s->cntvct_ticks    = tb376fc_ring_rd64(in_bytes + 0U);
    out_s->ibat_ma         = (int32_t)tb376fc_ring_rd32(in_bytes + 8U);
    out_s->vbat_mv         = tb376fc_ring_rd32(in_bytes + 12U);
    out_s->soc_centipct    = tb376fc_ring_rd32(in_bytes + 16U);
    out_s->batt_temp_dc    = (int32_t)tb376fc_ring_rd32(in_bytes + 20U);
    out_s->tsens_max_dc    = (int32_t)tb376fc_ring_rd32(in_bytes + 24U);
    out_s->usb_vbus_mv     = tb376fc_ring_rd32(in_bytes + 28U);
    out_s->flags           = tb376fc_ring_rd16(in_bytes + 32U);
    out_s->dfps_hz         = in_bytes[34];
    out_s->gpu_opp         = in_bytes[35];
    out_s->cpu_tier        = in_bytes[36];
    out_s->s2idle_state    = in_bytes[37];
    out_s->irq_delta_wakes = tb376fc_ring_rd16(in_bytes + 38U);
    out_s->a1_tier         = in_bytes[40];
    out_s->s2park          = in_bytes[41];
    out_s->wake_reason     = tb376fc_ring_rd16(in_bytes + 42U);
    out_s->crc32           = tb376fc_ring_rd32(in_bytes + 44U);
}

static inline uint32_t tb376fc_standby_sample_compute_crc(const Tb376fcStandbySample *s) {
    uint8_t raw[TB376FC_PWR_RING_SAMPLE_BYTES];
    if (!s) {
        return 0U;
    }
    tb376fc_standby_sample_encode(s, raw);
    return tb376fc_standby_crc32(raw, TB376FC_PWR_RING_SAMPLE_BYTES - 4U);
}

static inline void tb376fc_standby_sample_finalize(Tb376fcStandbySample *s) {
    if (!s) {
        return;
    }
    s->flags = (uint16_t)(s->flags | TB376FC_RING_FLAG_VALID);
    s->crc32 = tb376fc_standby_sample_compute_crc(s);
}

static inline bool tb376fc_standby_sample_verify(const Tb376fcStandbySample *s) {
    if (!s) {
        return false;
    }
    return tb376fc_standby_sample_compute_crc(s) == s->crc32;
}

static inline void tb376fc_standby_ring_init(Tb376fcStandbyRing *ring) {
    if (!ring) {
        return;
    }
    tb376fc_ring_zero_volatile(ring, sizeof(*ring));
}

static inline void tb376fc_standby_ring_push(
    Tb376fcStandbyRing *ring,
    const Tb376fcStandbySample *sample) {
    Tb376fcStandbySample tmp;
    uint32_t idx = 0U;
    if (!ring || !sample) {
        return;
    }
    tb376fc_ring_copy_volatile(&tmp, sample, sizeof(tmp));
    tb376fc_standby_sample_finalize(&tmp);
    idx = ring->total_written & (TB376FC_PWR_RING_CAPACITY - 1U);
    tb376fc_ring_copy_volatile(&ring->slots[idx], &tmp, sizeof(tmp));
    ring->total_written++;
}

static inline uint32_t tb376fc_standby_ring_count(const Tb376fcStandbyRing *ring) {
    if (!ring) {
        return 0U;
    }
    return (ring->total_written > TB376FC_PWR_RING_CAPACITY)
               ? TB376FC_PWR_RING_CAPACITY
               : ring->total_written;
}

/*
 * Serializes "PWR1" header (32 B) + newest chronological CRC-32 records (48 B each)
 * into outBuf[0..outCap-1] with strict bounds & truncation safety.
 * Returns total bytes written (32 + N*48 <= outCap), or 0 if ring is empty / outCap < 80.
 */
static inline uint32_t tb376fc_standby_ring_serialize(
    const Tb376fcStandbyRing *ring,
    uint8_t *outBuf,
    uint32_t outCap) {
    uint32_t stored = 0U;
    uint32_t max_fit = 0U;
    uint32_t emit_count = 0U;
    uint32_t start_seq = 0U;
    uint32_t hdr_flags = 0U;
    uint32_t payload_crc = UINT32_C(0xffffffff);
    uint32_t hdr_crc = 0U;
    uint32_t i = 0U;

    if (!ring || !outBuf) {
        return 0U;
    }
    if (outCap < (TB376FC_PWR_RING_HEADER_BYTES + TB376FC_PWR_RING_SAMPLE_BYTES)) {
        return 0U;
    }
    stored = tb376fc_standby_ring_count(ring);
    if (stored == 0U) {
        return 0U;
    }

    max_fit = (outCap - TB376FC_PWR_RING_HEADER_BYTES) / TB376FC_PWR_RING_SAMPLE_BYTES;
    emit_count = (stored <= max_fit) ? stored : max_fit;
    if (emit_count == 0U) {
        return 0U;
    }

    /* Emit the newest emit_count samples in oldest-to-newest chronological order. */
    start_seq = ring->total_written - emit_count;
    for (i = 0U; i < emit_count; ++i) {
        const uint32_t slot_idx = (start_seq + i) & (TB376FC_PWR_RING_CAPACITY - 1U);
        uint8_t *dst = outBuf + TB376FC_PWR_RING_HEADER_BYTES + (i * TB376FC_PWR_RING_SAMPLE_BYTES);
        tb376fc_standby_sample_encode(&ring->slots[slot_idx], dst);
        payload_crc = tb376fc_standby_crc32_update(payload_crc, dst, TB376FC_PWR_RING_SAMPLE_BYTES);
    }
    payload_crc = ~payload_crc;

    if (ring->active != 0U) {
        hdr_flags |= TB376FC_RING_HDR_FLAG_ACTIVE;
    }
    if (ring->total_written > TB376FC_PWR_RING_CAPACITY) {
        hdr_flags |= TB376FC_RING_HDR_FLAG_WRAPPED;
    }
    if (emit_count < stored) {
        hdr_flags |= TB376FC_RING_HDR_FLAG_TRUNCATED;
    }
    if (ring->log_enabled != 0U) {
        hdr_flags |= TB376FC_RING_HDR_FLAG_LOG_ENABLED;
    }

    tb376fc_ring_wr32(outBuf + 0U, TB376FC_PWR_RING_MAGIC);
    tb376fc_ring_wr16(outBuf + 4U, TB376FC_PWR_RING_VERSION);
    tb376fc_ring_wr16(outBuf + 6U, (uint16_t)TB376FC_PWR_RING_SAMPLE_BYTES);
    tb376fc_ring_wr32(outBuf + 8U, ring->total_written);
    tb376fc_ring_wr32(outBuf + 12U, emit_count);
    tb376fc_ring_wr32(outBuf + 16U, hdr_flags);
    tb376fc_ring_wr32(outBuf + 20U, ring->last_wake_reason);
    tb376fc_ring_wr32(outBuf + 24U, payload_crc);
    hdr_crc = tb376fc_standby_crc32(outBuf, TB376FC_PWR_RING_HEADER_BYTES - 4U);
    tb376fc_ring_wr32(outBuf + 28U, hdr_crc);

    return TB376FC_PWR_RING_HEADER_BYTES + (emit_count * TB376FC_PWR_RING_SAMPLE_BYTES);
}

static inline bool tb376fc_standby_ring_parse_header(
    const uint8_t *buf,
    uint32_t len,
    Tb376fcStandbyRingHeader *out_hdr) {
    Tb376fcStandbyRingHeader h;
    uint32_t calc_crc = 0U;
    if (!buf || !out_hdr || len < TB376FC_PWR_RING_HEADER_BYTES) {
        return false;
    }
    h.magic            = tb376fc_ring_rd32(buf + 0U);
    h.version          = tb376fc_ring_rd16(buf + 4U);
    h.record_size      = tb376fc_ring_rd16(buf + 6U);
    h.total_written    = tb376fc_ring_rd32(buf + 8U);
    h.record_count     = tb376fc_ring_rd32(buf + 12U);
    h.flags            = tb376fc_ring_rd32(buf + 16U);
    h.last_wake_reason = tb376fc_ring_rd32(buf + 20U);
    h.payload_crc32    = tb376fc_ring_rd32(buf + 24U);
    h.header_crc32     = tb376fc_ring_rd32(buf + 28U);

    if (h.magic != TB376FC_PWR_RING_MAGIC ||
        h.version != TB376FC_PWR_RING_VERSION ||
        h.record_size != TB376FC_PWR_RING_SAMPLE_BYTES ||
        h.record_count > TB376FC_PWR_RING_CAPACITY) {
        return false;
    }
    calc_crc = tb376fc_standby_crc32(buf, TB376FC_PWR_RING_HEADER_BYTES - 4U);
    if (calc_crc != h.header_crc32) {
        return false;
    }
    tb376fc_ring_copy_volatile(out_hdr, &h, sizeof(h));
    return true;
}

static inline bool tb376fc_standby_ring_verify_blob(
    const uint8_t *buf,
    uint32_t len,
    Tb376fcStandbyRingHeader *out_hdr) {
    Tb376fcStandbyRingHeader h;
    uint32_t payload_bytes = 0U;
    uint32_t calc_payload_crc = 0U;
    uint32_t i = 0U;

    if (!tb376fc_standby_ring_parse_header(buf, len, &h)) {
        return false;
    }
    payload_bytes = h.record_count * TB376FC_PWR_RING_SAMPLE_BYTES;
    if (len < TB376FC_PWR_RING_HEADER_BYTES + payload_bytes) {
        return false;
    }
    calc_payload_crc = tb376fc_standby_crc32(buf + TB376FC_PWR_RING_HEADER_BYTES, payload_bytes);
    if (calc_payload_crc != h.payload_crc32) {
        return false;
    }
    for (i = 0U; i < h.record_count; ++i) {
        Tb376fcStandbySample s;
        const uint8_t *rec = buf + TB376FC_PWR_RING_HEADER_BYTES + (i * TB376FC_PWR_RING_SAMPLE_BYTES);
        tb376fc_standby_sample_decode(rec, &s);
        if (!tb376fc_standby_sample_verify(&s)) {
            return false;
        }
    }
    if (out_hdr) {
        tb376fc_ring_copy_volatile(out_hdr, &h, sizeof(h));
    }
    return true;
}

/*
 * Computes pure-integer standby summary over a serialized PWR1 blob.
 * When unplug_only is true, averages ibat_ma over samples with usb_vbus_mv < 1000 mV
 * inside [T0 + trim_head_s, Tend - trim_tail_s] (falling back to all unplugged samples
 * if the window is shorter than trim_head_s + trim_tail_s).
 */
static inline bool tb376fc_standby_ring_compute_summary(
    const uint8_t *buf,
    uint32_t len,
    uint64_t tick_hz,
    uint32_t trim_head_s,
    uint32_t trim_tail_s,
    bool unplug_only,
    Tb376fcStandbySummary *out_sum) {
    Tb376fcStandbyRingHeader h;
    uint64_t eff_hz = (tick_hz > 0ULL) ? tick_hz : TB376FC_PWR_RING_DEFAULT_TICK_HZ;
    uint64_t t_first = 0ULL;
    uint64_t t_last = 0ULL;
    bool have_time = false;
    int64_t steady_sum = 0;
    int64_t fallback_sum = 0;
    uint32_t fallback_cnt = 0U;
    int32_t fb_min = INT32_MAX;
    int32_t fb_max = INT32_MIN;
    int32_t st_min = INT32_MAX;
    int32_t st_max = INT32_MIN;
    int32_t peak_tsens = INT32_MIN;
    uint32_t i = 0U;

    if (!out_sum) {
        return false;
    }
    tb376fc_ring_zero_volatile(out_sum, sizeof(*out_sum));
    if (!tb376fc_standby_ring_parse_header(buf, len, &h)) {
        return false;
    }
    if (h.record_count == 0U ||
        len < TB376FC_PWR_RING_HEADER_BYTES + (h.record_count * TB376FC_PWR_RING_SAMPLE_BYTES)) {
        return false;
    }

    /* Pass 1: discover valid time bounds, endpoints, CRC errors, and fallback stats. */
    for (i = 0U; i < h.record_count; ++i) {
        Tb376fcStandbySample s;
        const uint8_t *rec = buf + TB376FC_PWR_RING_HEADER_BYTES + (i * TB376FC_PWR_RING_SAMPLE_BYTES);
        tb376fc_standby_sample_decode(rec, &s);
        if (!tb376fc_standby_sample_verify(&s)) {
            out_sum->crc_errors++;
            continue;
        }
        out_sum->sample_count++;
        if (s.tsens_max_dc > peak_tsens) {
            peak_tsens = s.tsens_max_dc;
        }
        out_sum->total_wakes += (uint32_t)s.irq_delta_wakes;

        const bool is_unplugged = (s.usb_vbus_mv < TB376FC_PWR_RING_UNPLUG_VBUS_MV) &&
                                  ((s.flags & TB376FC_RING_FLAG_USB_ONLINE) == 0U);
        if (is_unplugged) {
            out_sum->unplugged_count++;
        }
        if (unplug_only && !is_unplugged) {
            continue;
        }
        if (!have_time) {
            t_first = s.cntvct_ticks;
            out_sum->vbat_start_mv = s.vbat_mv;
            out_sum->soc_start_centipct = s.soc_centipct;
            have_time = true;
        }
        t_last = s.cntvct_ticks;
        out_sum->vbat_end_mv = s.vbat_mv;
        out_sum->soc_end_centipct = s.soc_centipct;
        fallback_sum += (int64_t)s.ibat_ma;
        fallback_cnt++;
        if (s.ibat_ma < fb_min) fb_min = s.ibat_ma;
        if (s.ibat_ma > fb_max) fb_max = s.ibat_ma;
    }

    if (out_sum->sample_count == 0U || !have_time || fallback_cnt == 0U) {
        return false;
    }
    if (t_last >= t_first) {
        out_sum->duration_s = (uint32_t)((t_last - t_first) / eff_hz);
    }
    out_sum->tsens_max_dc = (peak_tsens == INT32_MIN) ? 0 : peak_tsens;

    /* Pass 2: compute trimmed steady-state window [t_first + trim_head, t_last - trim_tail]. */
    if (out_sum->duration_s > (trim_head_s + trim_tail_s)) {
        const uint64_t win_lo = t_first + ((uint64_t)trim_head_s * eff_hz);
        const uint64_t win_hi = t_last - ((uint64_t)trim_tail_s * eff_hz);
        for (i = 0U; i < h.record_count; ++i) {
            Tb376fcStandbySample s;
            const uint8_t *rec = buf + TB376FC_PWR_RING_HEADER_BYTES + (i * TB376FC_PWR_RING_SAMPLE_BYTES);
            tb376fc_standby_sample_decode(rec, &s);
            if (!tb376fc_standby_sample_verify(&s)) {
                continue;
            }
            if (unplug_only &&
                (s.usb_vbus_mv >= TB376FC_PWR_RING_UNPLUG_VBUS_MV ||
                 (s.flags & TB376FC_RING_FLAG_USB_ONLINE) != 0U)) {
                continue;
            }
            if (s.cntvct_ticks >= win_lo && s.cntvct_ticks <= win_hi) {
                steady_sum += (int64_t)s.ibat_ma;
                out_sum->steady_count++;
                if (s.ibat_ma < st_min) st_min = s.ibat_ma;
                if (s.ibat_ma > st_max) st_max = s.ibat_ma;
            }
        }
    }

    if (out_sum->steady_count > 0U) {
        out_sum->ibat_avg_ma = (int32_t)(steady_sum / (int64_t)out_sum->steady_count);
        out_sum->ibat_min_ma = st_min;
        out_sum->ibat_max_ma = st_max;
    } else {
        out_sum->steady_count = fallback_cnt;
        out_sum->ibat_avg_ma = (int32_t)(fallback_sum / (int64_t)fallback_cnt);
        out_sum->ibat_min_ma = fb_min;
        out_sum->ibat_max_ma = fb_max;
    }
    return true;
}

/* ============================================================================
 * 4b. Subsystem Telemetry Snapshot Mapping (Lock-Free Weak-Global Feed)
 * ============================================================================ */
typedef struct Tb376fcStandbySubsysSnap {
    uint8_t  has_panel_powered; /* 1 when tb376fc_display_panel_powered is linked */
    uint8_t  panel_powered;     /* 1 = panel powered */
    uint8_t  has_dcs_asleep;    /* 1 when tb376fc_display_dcs_asleep is linked */
    uint8_t  dcs_asleep;        /* 1 = panel in DCS sleep */
    uint8_t  dsi_ulps;          /* 1 = DSI ULPS active */
    uint8_t  has_dfps_hz;       /* 1 when tb376fc_dfps_active_hz is linked */
    uint8_t  dfps_hz;           /* clamped active display Hz (0..240) */
    uint8_t  gpu_slumber;       /* 1 = GPU slumber / CX collapsed */
    uint8_t  gpu_opp;           /* active GPU OPP index (0 = slumber/unknown) */
    uint8_t  wifi_ps;           /* 1 = Wi-Fi WMI-PS or SLEEP_DEEP active */
    uint8_t  has_vpu_state;     /* 1 when tb376fc_iris_vpu_fw_booted is linked */
    uint8_t  vpu_fw_booted;     /* 1 = VPU booted/on, 0 = VPU collapsed/off */
    uint8_t  has_psci_idle;     /* 1 when tb376fc_psci_pc_ok is linked */
    uint8_t  psci_idle_active;  /* 1 = Core-PC entered since previous sample */
    uint16_t psci_wake_delta;   /* clamped Core-PC wake delta since previous sample */
    uint8_t  usb_suspended;     /* 1 = USB peripheral suspended / detached */
    uint8_t  has_s2idle_state;  /* 1 when tb376fc_s2idle_current_state is linked */
    uint8_t  s2idle_state;      /* live S2Idle FSM state (0..4) */
    uint8_t  has_epss_row0;     /* 1 when tb376fc_epss_row0_active is linked */
    uint8_t  epss_row0_active;  /* 1 = EPSS Row 0 min floor */
} Tb376fcStandbySubsysSnap;

static inline void tb376fc_standby_apply_subsys(
    Tb376fcStandbySample *s,
    const Tb376fcStandbySubsysSnap *snap,
    uint8_t usb_online,
    uint8_t ring_active,
    uint8_t a1_tier) {
    uint16_t fl = 0U;
    uint8_t panel_on;
    uint8_t s2_state;
    if (!s) {
        return;
    }
    if (usb_online != 0U) {
        fl = (uint16_t)(fl | TB376FC_RING_FLAG_USB_ONLINE);
    }
    if (snap && snap->has_panel_powered != 0U) {
        panel_on = (snap->panel_powered != 0U &&
                    (snap->has_dcs_asleep == 0U || snap->dcs_asleep == 0U)) ? 1U : 0U;
    } else if (snap && snap->has_dcs_asleep != 0U) {
        panel_on = (snap->dcs_asleep == 0U) ? 1U : 0U;
    } else {
        panel_on = (ring_active == 0U) ? 1U : 0U;
    }
    if (panel_on != 0U) {
        fl = (uint16_t)(fl | TB376FC_RING_FLAG_PANEL_ON);
    }
    if (snap && snap->dsi_ulps != 0U) {
        fl = (uint16_t)(fl | TB376FC_RING_FLAG_DSI_ULPS);
    }
    if (snap && snap->gpu_slumber != 0U) {
        fl = (uint16_t)(fl | TB376FC_RING_FLAG_GPU_SLUMBER);
    }
    if (snap && snap->wifi_ps != 0U) {
        fl = (uint16_t)(fl | TB376FC_RING_FLAG_WIFI_PS);
    }
    if (snap && snap->has_vpu_state != 0U && snap->vpu_fw_booted == 0U) {
        fl = (uint16_t)(fl | TB376FC_RING_FLAG_VPU_OFF);
    }
    if (snap && snap->has_psci_idle != 0U && snap->psci_idle_active != 0U) {
        fl = (uint16_t)(fl | TB376FC_RING_FLAG_PSCI_IDLE);
    }
    if (snap && snap->usb_suspended != 0U) {
        fl = (uint16_t)(fl | TB376FC_RING_FLAG_USB_SUSPENDED);
    }
    s->flags = fl;

    if (panel_on == 0U || (snap && snap->dsi_ulps != 0U)) {
        s->dfps_hz = 0U;
    } else if (snap && snap->has_dfps_hz != 0U && snap->dfps_hz != 0U) {
        s->dfps_hz = snap->dfps_hz;
    } else {
        s->dfps_hz = 120U;
    }

    s->gpu_opp = (snap && snap->gpu_slumber == 0U) ? snap->gpu_opp : 0U;

    if (snap && snap->has_epss_row0 != 0U) {
        s->cpu_tier = (snap->epss_row0_active != 0U) ? 0xffU : 0U;
    } else {
        s->cpu_tier = (ring_active != 0U) ? 0xffU : 0U;
    }

    if (snap && snap->has_s2idle_state != 0U) {
        s2_state = snap->s2idle_state;
    } else {
        s2_state = (ring_active != 0U) ? 4U : 0U;
    }
    s->s2idle_state = s2_state;
    s->irq_delta_wakes = (snap && snap->has_psci_idle != 0U) ? snap->psci_wake_delta : 0U;
    s->a1_tier = a1_tier;
    if (snap && snap->has_s2idle_state != 0U) {
        s->s2park = ((ring_active != 0U) || (s2_state == 2U) || (s2_state == 3U)) ? 1U : 0U;
    } else {
        s->s2park = (ring_active != 0U) ? 1U : 0U;
    }
}

/* ============================================================================
 * 5. Exact C ABI Exported by libTb376fcSmartBattery.a (for W1-A1T1)
 * ============================================================================ */
uint32_t tb376fc_pwr_ring_pull(uint8_t *outBuf, uint32_t outCap);
void tb376fc_pwr_ring_set_active(uint32_t active);
void tb376fc_pwr_ring_note_wake(uint32_t wakeReason);
void tb376fc_pwr_ring_reset(void);
void tb376fc_pwr_ring_push_sample(const Tb376fcStandbySample *sample);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* TB376FC_STANDBY_RING_H */
