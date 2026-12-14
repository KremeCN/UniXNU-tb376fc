// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP)
// ST LSM6DSV IMU Auto-Rotation Driver (ADSP QSH QRTR/QMI +
// LSM6DSV SPI Codec + Pure-Integer IEEE-754 1g Gravity & 4-Way Orientation
// Hysteresis + IOHID/CoreMotion Bridge + Stationary Automated Test Injection).
#include "Tb376fcImu.h"
#include "../sensors/Tb376fcAlsColor.h"
#include "Tb376fcImuFastRpc.h"
#include "Tb376fcImuAppsStd.h"

#if !defined(TB376FC_IMU_HOST_TEST) || !TB376FC_IMU_HOST_TEST
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOService.h>
#include <kern/clock.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
extern "C" {
extern kmod_info_t g_kernel_kmod_info;
typedef void (*thread_continue_t)(void *param, wait_result_t wres);
kern_return_t kernel_thread_start(thread_continue_t continuation, void *parameter, thread_t *new_thread);
void thread_deallocate(thread_t thread);
kern_return_t thread_terminate(thread_t thread);
thread_t current_thread(void);
uint64_t mach_absolute_time(void);
void absolutetime_to_nanoseconds(uint64_t abstime, uint64_t *result);

/* Weak non-destructive ADSP GLINK mux + CB11 SMMU hooks (strong in Tb376fcAudio) */
bool tb376fc_audio_mux_is_ready(void) __attribute__((weak_import));
int  tb376fc_audio_mux_glink_open(const char *channel_name, uint32_t owner_filter, uint16_t *out_lcid) __attribute__((weak_import));
int  tb376fc_audio_mux_glink_send(uint16_t lcid, const void *payload, uint32_t payload_len) __attribute__((weak_import));
int  tb376fc_audio_mux_glink_recv(uint16_t lcid, uint32_t owner_filter, void *out_buf, uint32_t out_cap, uint32_t *out_len) __attribute__((weak_import));
int  tb376fc_audio_lpass_smmu_map_dma(uint64_t pa, uint32_t bytes, uint32_t *out_iova) __attribute__((weak_import));

/* Weak Sensors/Orientation/Hall IOHID bridge (strong in Tb376fcSensorsAndPeripherals) */
int  tb376fc_hid2_feed_qsh_glink_rx(const uint8_t *pkt, size_t len) __attribute__((weak_import));
int  tb376fc_hid2_feed_hall_state(int closed, uint32_t source) __attribute__((weak_import));
int  tb376fc_hid2_read_live_hall_gpio_closed(uint8_t *outClosed);
}
#endif

extern "C" {
__attribute__((weak, visibility("hidden"))) const uint8_t tb376fc_qsh_reg_blob[8] = { 0u };
__attribute__((weak, visibility("hidden"))) const uint64_t tb376fc_qsh_reg_bytes = 0ull;

volatile uint32_t tb376fc_imu_mode               = static_cast<uint32_t>(TB376FC_IMU_MODE_OFF);
volatile int32_t  tb376fc_imu_status             = TB376FC_IMU_ERR_DISABLED;
volatile uint32_t tb376fc_imu_active_source      = static_cast<uint32_t>(TB376FC_IMU_SRC_NONE);
volatile uint32_t tb376fc_imu_live_samples       = 0u;
volatile uint32_t tb376fc_imu_injected_samples   = 0u;
volatile uint32_t tb376fc_imu_orient_transitions = 0u;
volatile uint32_t tb376fc_imu_stationary_1g_ok   = 0u;
volatile uint32_t tb376fc_imu_gravity_mag_mg     = 0u;
volatile int32_t  tb376fc_imu_last_ax_mg         = 0;
volatile int32_t  tb376fc_imu_last_ay_mg         = 0;
volatile int32_t  tb376fc_imu_last_az_mg         = 0;
volatile uint32_t tb376fc_imu_last_orient        = TB376FC_IMU_ORIENT_LANDSCAPE_LEFT;
volatile uint32_t tb376fc_imu_qrtr_sns_found     = 0u;
volatile uint32_t tb376fc_imu_hid2_fed_count     = 0u;
}

namespace {

static inline void imuZeroMem(void *dst, size_t n) {
    volatile uint8_t *p = static_cast<volatile uint8_t *>(dst);
    for (size_t i = 0u; i < n; ++i) p[i] = 0u;
}

static inline void imuCopyMem(void *dst, const void *src, size_t n) {
    volatile uint8_t *d = static_cast<volatile uint8_t *>(dst);
    const uint8_t *s = static_cast<const uint8_t *>(src);
    for (size_t i = 0u; i < n; ++i) d[i] = s[i];
}

static inline size_t imuStrLen(const char *s) {
    if (!s) return 0u;
    size_t n = 0u;
    while (s[n] != '\0') ++n;
    return n;
}

static inline bool imuTokEq(const char *s, size_t len, const char *lit) {
    size_t i = 0u;
    while (lit[i] != '\0') {
        if (i >= len || s[i] != lit[i]) return false;
        ++i;
    }
    return i == len;
}

static inline bool imuTokStartsWith(const char *s, size_t len, const char *prefix) {
    size_t i = 0u;
    while (prefix[i] != '\0') {
        if (i >= len || s[i] != prefix[i]) return false;
        ++i;
    }
    return true;
}

static inline bool imuIsWs(char c) {
    return c == ' ' || c == '\t' || c == '\n' || c == '\r';
}

static inline uint16_t rdLe16(const uint8_t *p) {
    return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8));
}

static inline uint32_t rdLe32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

static inline uint64_t rdLe64(const uint8_t *p) {
    return static_cast<uint64_t>(rdLe32(p)) | (static_cast<uint64_t>(rdLe32(p + 4u)) << 32);
}

static inline void wrLe16(uint8_t *p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
}

static inline void wrLe32(uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    p[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    p[3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

static inline void wrLe64(uint8_t *p, uint64_t v) {
    wrLe32(p, static_cast<uint32_t>(v & 0xFFFFFFFFull));
    wrLe32(p + 4u, static_cast<uint32_t>((v >> 32) & 0xFFFFFFFFull));
}

static inline int32_t absI32(int32_t v) {
    return (v < 0) ? ((v == INT32_MIN) ? INT32_MAX : -v) : v;
}

static inline bool rangesOverlap(uint64_t a0, uint64_t a1, uint64_t b0, uint64_t b1) {
    return (a0 < b1) && (b0 < a1);
}

/* Pure-integer IEEE-754 binary32 -> scaled signed integer (scale_x1000 / 1000) */
static int f32ScaledToI32(uint32_t bits, uint64_t scaleX1000, int32_t maxAbs, int32_t *outVal) {
    if (!outVal) return TB376FC_IMU_ERR_ARG;
    const uint32_t sign = (bits >> 31) & 1u;
    const uint32_t exp  = (bits >> 23) & 0xFFu;
    const uint32_t frac = bits & 0x7FFFFFu;
    if (exp == 0xFFu) return TB376FC_IMU_ERR_RANGE; /* NaN / Inf */
    if (exp == 0u) {
        *outVal = 0;
        return TB376FC_IMU_OK;
    }
    const int32_t shift = static_cast<int32_t>(exp) - 150; /* value = mant * 2^shift */
    if (shift > 12) return TB376FC_IMU_ERR_RANGE;
    const uint64_t mant = (1ull << 23) | static_cast<uint64_t>(frac);
    const uint64_t prod = mant * scaleX1000; /* <= 2^24 * 1.02e8 < 2^51 */
    uint64_t mag = 0ull;
    if (shift >= 0) {
        const uint64_t sh = prod << static_cast<uint32_t>(shift);
        mag = (sh + 500ull) / 1000ull;
    } else {
        const uint32_t rsh = static_cast<uint32_t>(-shift);
        if (rsh >= 63u) {
            mag = 0ull;
        } else {
            const uint64_t rounded = (prod + (1ull << (rsh - 1u))) >> rsh;
            mag = (rounded + 500ull) / 1000ull;
        }
    }
    if (mag > static_cast<uint64_t>(maxAbs)) return TB376FC_IMU_ERR_RANGE;
    const int32_t signedVal = sign ? -static_cast<int32_t>(mag) : static_cast<int32_t>(mag);
    *outVal = signedVal;
    return TB376FC_IMU_OK;
}

/* Minimal freestanding Protobuf wire helpers */
struct PbWriter {
    uint8_t *buf;
    size_t   cap;
    size_t   pos;
    bool     overflow;

    void putByte(uint8_t b) {
        if (pos < cap) {
            buf[pos++] = b;
        } else {
            overflow = true;
        }
    }

    void putVarint(uint64_t v) {
        do {
            uint8_t b = static_cast<uint8_t>(v & 0x7Full);
            v >>= 7;
            if (v != 0ull) b |= 0x80u;
            putByte(b);
        } while (v != 0ull);
    }

    void putTag(uint32_t field, uint32_t wireType) {
        putVarint((static_cast<uint64_t>(field) << 3) | static_cast<uint64_t>(wireType & 7u));
    }

    void putFixed32(uint32_t field, uint32_t v) {
        putTag(field, 5u);
        uint8_t tmp[4];
        wrLe32(tmp, v);
        for (size_t i = 0u; i < 4u; ++i) putByte(tmp[i]);
    }

    void putFixed64(uint32_t field, uint64_t v) {
        putTag(field, 1u);
        uint8_t tmp[8];
        wrLe64(tmp, v);
        for (size_t i = 0u; i < 8u; ++i) putByte(tmp[i]);
    }

    void putBytes(uint32_t field, const void *data, size_t len) {
        putTag(field, 2u);
        putVarint(static_cast<uint64_t>(len));
        const uint8_t *s = static_cast<const uint8_t *>(data);
        for (size_t i = 0u; i < len; ++i) putByte(s[i]);
    }
};

struct PbReader {
    const uint8_t *buf;
    size_t         len;
    size_t         pos;

    bool eof() const { return pos >= len; }

    bool getVarint(uint64_t *out) {
        uint64_t v = 0ull;
        uint32_t shift = 0u;
        while (pos < len && shift < 64u) {
            const uint8_t b = buf[pos++];
            v |= static_cast<uint64_t>(b & 0x7Fu) << shift;
            if ((b & 0x80u) == 0u) {
                *out = v;
                return true;
            }
            shift += 7u;
        }
        return false;
    }

    bool getFixed32(uint32_t *out) {
        if (len - pos < 4u) return false;
        *out = rdLe32(buf + pos);
        pos += 4u;
        return true;
    }

    bool getFixed64(uint64_t *out) {
        if (len - pos < 8u) return false;
        *out = rdLe64(buf + pos);
        pos += 8u;
        return true;
    }

    bool getBytes(const uint8_t **outPtr, size_t *outLen) {
        uint64_t n = 0ull;
        if (!getVarint(&n) || n > static_cast<uint64_t>(len - pos)) return false;
        *outPtr = buf + pos;
        *outLen = static_cast<size_t>(n);
        pos += static_cast<size_t>(n);
        return true;
    }

    bool skip(uint32_t wireType) {
        uint64_t dummy64 = 0ull;
        uint32_t dummy32 = 0u;
        const uint8_t *p = nullptr;
        size_t n = 0u;
        switch (wireType) {
            case 0u: return getVarint(&dummy64);
            case 1u: return getFixed64(&dummy64);
            case 2u: return getBytes(&p, &n);
            case 5u: return getFixed32(&dummy32);
            default: return false;
        }
    }
};

/* Parse sns_std_suid submessage: field 1 = fixed64 suid_low, field 2 = fixed64 suid_high */
static bool parsePbSuid(const uint8_t *data, size_t len, uint64_t *outLo, uint64_t *outHi) {
    PbReader r{data, len, 0u};
    bool hasLo = false, hasHi = false;
    uint64_t lo = 0ull, hi = 0ull;
    while (!r.eof()) {
        uint64_t tag = 0ull;
        if (!r.getVarint(&tag)) return false;
        const uint32_t field = static_cast<uint32_t>(tag >> 3);
        const uint32_t wt    = static_cast<uint32_t>(tag & 7u);
        if (field == 1u && wt == 1u) {
            if (!r.getFixed64(&lo)) return false;
            hasLo = true;
        } else if (field == 2u && wt == 1u) {
            if (!r.getFixed64(&hi)) return false;
            hasHi = true;
        } else {
            if (!r.skip(wt)) return false;
        }
    }
    if (!hasLo && !hasHi) return false;
    *outLo = lo;
    *outHi = hi;
    return true;
}

/* Parse sns_suid_event: field 1 = string data_type, field 2 = repeated sns_std_suid suid */
static bool parsePbSuidEvent(
    const uint8_t *data, size_t len,
    char *outType, size_t typeCap,
    uint64_t *outLo, uint64_t *outHi) {
    PbReader r{data, len, 0u};
    bool gotType = false, gotSuid = false;
    while (!r.eof()) {
        uint64_t tag = 0ull;
        if (!r.getVarint(&tag)) return false;
        const uint32_t field = static_cast<uint32_t>(tag >> 3);
        const uint32_t wt    = static_cast<uint32_t>(tag & 7u);
        if (field == 1u && wt == 2u) {
            const uint8_t *p = nullptr;
            size_t n = 0u;
            if (!r.getBytes(&p, &n)) return false;
            const size_t cpy = (n + 1u < typeCap) ? n : (typeCap - 1u);
            imuCopyMem(outType, p, cpy);
            outType[cpy] = '\0';
            gotType = true;
        } else if (field == 2u && wt == 2u && !gotSuid) {
            const uint8_t *p = nullptr;
            size_t n = 0u;
            if (!r.getBytes(&p, &n)) return false;
            if (parsePbSuid(p, n, outLo, outHi)) gotSuid = true;
        } else {
            if (!r.skip(wt)) return false;
        }
    }
    return gotType && gotSuid;
}

/* Parse sns_std_sensor_event: field 1 = repeated float data (packed OR unpacked), field 2 = status */
static bool parsePbStdSensorEvent(
    const uint8_t *data, size_t len,
    uint32_t outF32[3], uint32_t *outCount) {
    PbReader r{data, len, 0u};
    uint32_t cnt = 0u;
    while (!r.eof()) {
        uint64_t tag = 0ull;
        if (!r.getVarint(&tag)) return false;
        const uint32_t field = static_cast<uint32_t>(tag >> 3);
        const uint32_t wt    = static_cast<uint32_t>(tag & 7u);
        if (field == 1u && wt == 5u) {
            uint32_t v = 0u;
            if (!r.getFixed32(&v)) return false;
            if (cnt < 3u) outF32[cnt++] = v;
        } else if (field == 1u && wt == 2u) {
            const uint8_t *p = nullptr;
            size_t n = 0u;
            if (!r.getBytes(&p, &n) || (n & 3u) != 0u) return false;
            for (size_t off = 0u; off + 4u <= n && cnt < 3u; off += 4u) {
                outF32[cnt++] = rdLe32(p + off);
            }
        } else {
            if (!r.skip(wt)) return false;
        }
    }
    *outCount = cnt;
    return cnt >= 1u;
}

/* Parse sns_hall_event (msg_id=770): field 1 = varint hall_event_type (1=NEAR/closed, 0 or 2=FAR/open) */
static bool parsePbHallEvent(const uint8_t *data, size_t len, uint32_t *outEventType) {
    PbReader r{data, len, 0u};
    bool got = false;
    uint32_t evType = 0u;
    while (!r.eof()) {
        uint64_t tag = 0ull;
        if (!r.getVarint(&tag)) return false;
        const uint32_t field = static_cast<uint32_t>(tag >> 3);
        const uint32_t wt    = static_cast<uint32_t>(tag & 7u);
        if (field == 1u && wt == 0u) {
            uint64_t v = 0ull;
            if (!r.getVarint(&v)) return false;
            evType = static_cast<uint32_t>(v);
            got = true;
        } else {
            if (!r.skip(wt)) return false;
        }
    }
    if (outEventType) *outEventType = evType;
    return got;
}

/* Build QMI header + single TLV (0x01) carrying protobuf sns_client_request_msg */
static size_t wrapQmiSnsClientReq(
    uint16_t txnId,
    const uint8_t *pbPayload, size_t pbLen,
    uint8_t *outQmi, size_t outCap) {
    /* QMI header = 7B (type=0, txn16, msg_id=0x0020, msg_len16)
     * TLV 0x01 = 1B type + 2B len + 2B byte-array-count16 (QMI variable payload) OR raw payload
     * Per Qualcomm sns_client_api_v01: TLV 0x01 is payload_len(u16) + payload[payload_len] */
    const size_t tlvValLen = 2u + pbLen;
    const size_t msgLen    = 3u + tlvValLen;
    const size_t totalLen  = 7u + msgLen;
    if (!outQmi || totalLen > outCap || pbLen > 512u) return 0u;
    outQmi[0] = TB376FC_IMU_QMI_TYPE_REQ;
    wrLe16(outQmi + 1u, txnId);
    wrLe16(outQmi + 3u, TB376FC_IMU_QMI_MSG_SNS_REQ);
    wrLe16(outQmi + 5u, static_cast<uint16_t>(msgLen));
    outQmi[7] = TB376FC_IMU_QMI_TLV_PAYLOAD;
    wrLe16(outQmi + 8u, static_cast<uint16_t>(tlvValLen));
    wrLe16(outQmi + 10u, static_cast<uint16_t>(pbLen));
    imuCopyMem(outQmi + 12u, pbPayload, pbLen);
    return totalLen;
}

}  // namespace

/* ========================================================================= */
/* Public Pure-Core Freestanding Functions                                   */
/* ========================================================================= */
extern "C" bool tb376fc_imu_is_forbidden_pa(uint64_t pa, uint64_t byte_len) {
    if (byte_len == 0ull || pa < 0x00100000ull) return true;
    if (byte_len > UINT64_MAX - pa) return true;
    const uint64_t end = pa + byte_len;
    if (rangesOverlap(pa, end, TB376FC_IMU_FORBID_TLMM_BASE, TB376FC_IMU_FORBID_TLMM_END)) return true;
    if (rangesOverlap(pa, end, TB376FC_IMU_FORBID_DISP_BASE, TB376FC_IMU_FORBID_DISP_END)) return true;
    if (rangesOverlap(pa, end, TB376FC_IMU_FORBID_HIBANK_BASE, TB376FC_IMU_FORBID_HIBANK_END)) return true;
    return false;
}

extern "C" int tb376fc_imu_resolve_boot_mode(const char *boot_args, uint32_t *out_test_rot) {
    if (out_test_rot) *out_test_rot = 0u;
    int mode = static_cast<int>(TB376FC_IMU_MODE_AUTO);
    if (!boot_args) return mode;
    const char *p = boot_args;
    while (*p != '\0') {
        while (*p != '\0' && imuIsWs(*p)) ++p;
        if (*p == '\0') break;
        const char *s = p;
        while (*p != '\0' && !imuIsWs(*p)) ++p;
        const size_t len = static_cast<size_t>(p - s);
        if (imuTokEq(s, len, "tb376fc-imu=0")) {
            mode = static_cast<int>(TB376FC_IMU_MODE_OFF);
        } else if (imuTokEq(s, len, "tb376fc-imu=1")) {
            mode = static_cast<int>(TB376FC_IMU_MODE_AUTO);
        } else if (imuTokEq(s, len, "tb376fc-imu=2")) {
            mode = static_cast<int>(TB376FC_IMU_MODE_PROBE_SPI);
        } else if (out_test_rot && imuTokStartsWith(s, len, "tb376fc-imu-test-rot=")) {
            const size_t pref = 21u;
            if (len == pref + 1u && s[pref] >= '2' && s[pref] <= '7') {
                *out_test_rot = static_cast<uint32_t>(s[pref] - '0');
            }
        }
    }
    return mode;
}

extern "C" int tb376fc_imu_f32_mps2_to_ug(uint32_t f32_bits, int32_t *out_ug) {
    /* 1 m/s^2 = 101971.621 ug -> scaleX1000 = 101971621, max 16g = 16000000 ug */
    return f32ScaledToI32(f32_bits, UINT64_C(101971621), 16000000, out_ug);
}

extern "C" int tb376fc_imu_f32_rads_to_mdps(uint32_t f32_bits, int32_t *out_mdps) {
    /* 1 rad/s = 57295.780 mdps -> scaleX1000 = 57295780, max 4000 dps = 4000000 mdps */
    return f32ScaledToI32(f32_bits, UINT64_C(57295780), 4000000, out_mdps);
}

extern "C" uint32_t tb376fc_imu_isqrt64(uint64_t v) {
    uint64_t res = 0ull;
    uint64_t bit = 1ull << 62;
    while (bit > v) bit >>= 2;
    while (bit != 0ull) {
        if (v >= res + bit) {
            v -= res + bit;
            res = (res >> 1) + bit;
        } else {
            res >>= 1;
        }
        bit >>= 2;
    }
    return static_cast<uint32_t>(res);
}

extern "C" bool tb376fc_imu_verify_gravity_1g(
    int32_t ax_ug, int32_t ay_ug, int32_t az_ug,
    uint32_t *out_mag_mg) {
    const int64_t xMg = static_cast<int64_t>(ax_ug / 1000);
    const int64_t yMg = static_cast<int64_t>(ay_ug / 1000);
    const int64_t zMg = static_cast<int64_t>(az_ug / 1000);
    const uint64_t sumSq = static_cast<uint64_t>(xMg * xMg) +
                           static_cast<uint64_t>(yMg * yMg) +
                           static_cast<uint64_t>(zMg * zMg);
    const uint32_t mag = tb376fc_imu_isqrt64(sumSq);
    if (out_mag_mg) *out_mag_mg = mag;
    return (mag >= TB376FC_IMU_GRAV_1G_MIN_MG) && (mag <= TB376FC_IMU_GRAV_1G_MAX_MG);
}

extern "C" int tb376fc_imu_lsm6dsv_decode_raw(
    const uint8_t raw12[12],
    uint8_t fs_xl_g,
    uint16_t fs_g_dps,
    bool apply_tb376fc_orient,
    bool apply_fac_cal,
    Tb376fcImuSample *out_sample) {
    if (!raw12 || !out_sample) return TB376FC_IMU_ERR_ARG;

    /* Sensitivity in ug/LSB for LSM6DSV accel */
    int32_t ugPerLsb = 0;
    switch (fs_xl_g) {
        case 2u:  ugPerLsb = 61;  break;
        case 4u:  ugPerLsb = 122; break;
        case 8u:  ugPerLsb = 244; break;
        case 16u: ugPerLsb = 488; break;
        default:  return TB376FC_IMU_ERR_ARG;
    }

    /* Sensitivity in udps/LSB for LSM6DSV gyro (divide by 1000 for mdps) */
    int32_t udpsPerLsb = 0;
    switch (fs_g_dps) {
        case 125u:  udpsPerLsb = 4375;   break;
        case 250u:  udpsPerLsb = 8750;   break;
        case 500u:  udpsPerLsb = 17500;  break;
        case 1000u: udpsPerLsb = 35000;  break;
        case 2000u: udpsPerLsb = 70000;  break;
        case 4000u: udpsPerLsb = 140000; break;
        default:    return TB376FC_IMU_ERR_ARG;
    }

    imuZeroMem(out_sample, sizeof(*out_sample));
    const int16_t gx = static_cast<int16_t>(rdLe16(raw12 + 0u));
    const int16_t gy = static_cast<int16_t>(rdLe16(raw12 + 2u));
    const int16_t gz = static_cast<int16_t>(rdLe16(raw12 + 4u));
    const int16_t ax = static_cast<int16_t>(rdLe16(raw12 + 6u));
    const int16_t ay = static_cast<int16_t>(rdLe16(raw12 + 8u));
    const int16_t az = static_cast<int16_t>(rdLe16(raw12 + 10u));

    int32_t aUg[3] = {
        static_cast<int32_t>(static_cast<int64_t>(ax) * ugPerLsb),
        static_cast<int32_t>(static_cast<int64_t>(ay) * ugPerLsb),
        static_cast<int32_t>(static_cast<int64_t>(az) * ugPerLsb),
    };
    int32_t gMdps[3] = {
        static_cast<int32_t>((static_cast<int64_t>(gx) * udpsPerLsb) / 1000),
        static_cast<int32_t>((static_cast<int64_t>(gy) * udpsPerLsb) / 1000),
        static_cast<int32_t>((static_cast<int64_t>(gz) * udpsPerLsb) / 1000),
    };

    if (apply_tb376fc_orient) {
        /* Verified lun0_persist.img bonito_lsm6dsv_0_platform.orient: (-x, -y, +z) */
        aUg[0]   = -aUg[0];
        aUg[1]   = -aUg[1];
        gMdps[0] = -gMdps[0];
        gMdps[1] = -gMdps[1];
    }
    if (apply_fac_cal) {
        aUg[0] -= TB376FC_LSM6DSV_FAC_BIAS_X_UG;
        aUg[1] -= TB376FC_LSM6DSV_FAC_BIAS_Y_UG;
        aUg[2] -= TB376FC_LSM6DSV_FAC_BIAS_Z_UG;
    }

    for (size_t i = 0u; i < 3u; ++i) {
        out_sample->accel_ug[i]  = aUg[i];
        out_sample->gyro_mdps[i] = gMdps[i];
    }
    out_sample->has_accel = 1u;
    out_sample->has_gyro  = 1u;
    out_sample->source    = static_cast<uint8_t>(TB376FC_IMU_SRC_DIRECT_SPI);
    out_sample->stationary_1g = tb376fc_imu_verify_gravity_1g(
        aUg[0], aUg[1], aUg[2], &out_sample->gravity_mag_mg) ? 1u : 0u;
    out_sample->orientation = tb376fc_imu_orient_classify_instant(
        aUg[0] / 1000, aUg[1] / 1000, aUg[2] / 1000);
    return TB376FC_IMU_OK;
}

extern "C" void tb376fc_imu_orient_init(
    Tb376fcImuOrientFilter *flt, uint8_t initial_orient, uint64_t debounce_ms) {
    if (!flt) return;
    imuZeroMem(flt, sizeof(*flt));
    flt->stable_orient = (initial_orient >= TB376FC_IMU_ORIENT_AMBIGUOUS &&
                          initial_orient <= TB376FC_IMU_ORIENT_FACE_DOWN)
                             ? initial_orient
                             : static_cast<uint8_t>(TB376FC_IMU_ORIENT_LANDSCAPE_LEFT);
    flt->debounce_ms = debounce_ms;
    flt->initialized = 1u;
}

extern "C" uint8_t tb376fc_imu_orient_classify_instant(int32_t ax_mg, int32_t ay_mg, int32_t az_mg) {
    const int32_t ax = absI32(ax_mg);
    const int32_t ay = absI32(ay_mg);
    const int32_t az = absI32(az_mg);
    /* Matches Tb376fcSensorsAndPeripherals.cpp axis convention:
     *   Portrait            (2): y <= -650 mg (ax <= 450, az <= 450)
     *   PortraitUpsideDown  (3): y >= +650 mg
     *   LandscapeLeft       (4): x <= -650 mg (default upright landscape on TB376FC)
     *   LandscapeRight      (5): x >= +650 mg
     *   FaceUp              (6): z <= -650 mg
     *   FaceDown            (7): z >= +650 mg */
    if (ax >= TB376FC_IMU_ORIENT_DOM_MIN_MG &&
        ay <= TB376FC_IMU_ORIENT_SEC_MAX_MG &&
        az <= TB376FC_IMU_ORIENT_SEC_MAX_MG) {
        return (ax_mg < 0)
                   ? static_cast<uint8_t>(TB376FC_IMU_ORIENT_LANDSCAPE_LEFT)
                   : static_cast<uint8_t>(TB376FC_IMU_ORIENT_LANDSCAPE_RIGHT);
    }
    if (ay >= TB376FC_IMU_ORIENT_DOM_MIN_MG &&
        ax <= TB376FC_IMU_ORIENT_SEC_MAX_MG &&
        az <= TB376FC_IMU_ORIENT_SEC_MAX_MG) {
        return (ay_mg < 0)
                   ? static_cast<uint8_t>(TB376FC_IMU_ORIENT_PORTRAIT)
                   : static_cast<uint8_t>(TB376FC_IMU_ORIENT_PORTRAIT_UPSIDE_DOWN);
    }
    if (az >= TB376FC_IMU_ORIENT_DOM_MIN_MG &&
        ax <= TB376FC_IMU_ORIENT_SEC_MAX_MG &&
        ay <= TB376FC_IMU_ORIENT_SEC_MAX_MG) {
        return (az_mg >= 0)
                   ? static_cast<uint8_t>(TB376FC_IMU_ORIENT_FACE_UP)
                   : static_cast<uint8_t>(TB376FC_IMU_ORIENT_FACE_DOWN);
    }
    return static_cast<uint8_t>(TB376FC_IMU_ORIENT_AMBIGUOUS);
}

extern "C" uint8_t tb376fc_imu_orient_step(
    Tb376fcImuOrientFilter *flt,
    int32_t ax_mg, int32_t ay_mg, int32_t az_mg,
    uint64_t now_ms,
    bool immediate,
    int *out_changed) {
    if (out_changed) *out_changed = 0;
    if (!flt) return static_cast<uint8_t>(TB376FC_IMU_ORIENT_AMBIGUOUS);
    if (!flt->initialized) {
        tb376fc_imu_orient_init(flt, static_cast<uint8_t>(TB376FC_IMU_ORIENT_LANDSCAPE_LEFT),
                                    TB376FC_IMU_ORIENT_DEBOUNCE_MS);
    }
    flt->samples_processed += 1u;
    const uint8_t instant = tb376fc_imu_orient_classify_instant(ax_mg, ay_mg, az_mg);
    /* Only commit unambiguous non-flat orientations (or explicit face up/down) with hysteresis */
    if (instant == TB376FC_IMU_ORIENT_AMBIGUOUS) {
        flt->has_candidate = 0u;
        return flt->stable_orient;
    }
    if (instant == flt->stable_orient) {
        flt->has_candidate = 0u;
        return flt->stable_orient;
    }
    if (immediate || flt->debounce_ms == 0ull) {
        flt->stable_orient = instant;
        flt->has_candidate = 0u;
        flt->transitions += 1u;
        if (out_changed) *out_changed = 1;
        return flt->stable_orient;
    }
    if (!flt->has_candidate || flt->candidate_orient != instant) {
        flt->candidate_orient   = instant;
        flt->candidate_since_ms = now_ms;
        flt->has_candidate      = 1u;
        return flt->stable_orient;
    }
    if (now_ms >= flt->candidate_since_ms &&
        (now_ms - flt->candidate_since_ms) >= flt->debounce_ms) {
        flt->stable_orient = instant;
        flt->has_candidate = 0u;
        flt->transitions += 1u;
        if (out_changed) *out_changed = 1;
    }
    return flt->stable_orient;
}

extern "C" int tb376fc_imu_orient_to_gravity_mg(uint8_t orient, int32_t out_mg[3]) {
    if (!out_mg) return TB376FC_IMU_ERR_ARG;
    out_mg[0] = 0; out_mg[1] = 0; out_mg[2] = 0;
    switch (orient) {
        case TB376FC_IMU_ORIENT_PORTRAIT:            out_mg[1] = -1000; return TB376FC_IMU_OK;
        case TB376FC_IMU_ORIENT_PORTRAIT_UPSIDE_DOWN:out_mg[1] =  1000; return TB376FC_IMU_OK;
        case TB376FC_IMU_ORIENT_LANDSCAPE_LEFT:      out_mg[0] = -1000; return TB376FC_IMU_OK;
        case TB376FC_IMU_ORIENT_LANDSCAPE_RIGHT:     out_mg[0] =  1000; return TB376FC_IMU_OK;
        case TB376FC_IMU_ORIENT_FACE_UP:             out_mg[2] =  1000; return TB376FC_IMU_OK;
        case TB376FC_IMU_ORIENT_FACE_DOWN:           out_mg[2] = -1000; return TB376FC_IMU_OK;
        default: return TB376FC_IMU_ERR_ARG;
    }
}

/* ========================================================================= */
/* QRTR v1/v3 + QMI SNS_CLIENT_SVC (0x190) + QSH Protobuf Wire Codec         */
/* ========================================================================= */
extern "C" void tb376fc_imu_qrtr_init(Tb376fcImuQrtrState *st) {
    if (!st) return;
    imuZeroMem(st, sizeof(*st));
    st->hdr_ver    = 1u;
    st->qmi_txn_id = 1u;
}

extern "C" size_t tb376fc_imu_qrtr_pack(
    uint8_t hdr_ver,
    uint32_t src_node, uint32_t src_port,
    uint32_t dst_node, uint32_t dst_port,
    uint32_t pkt_type,
    const void *payload, size_t payload_len,
    uint8_t *out_buf, size_t out_cap) {
    if (!out_buf || (payload_len > 0u && !payload)) return 0u;
    if (payload_len > (SIZE_MAX - 35u)) return 0u;
    const size_t alignedPl = (payload_len + 3u) & ~static_cast<size_t>(3u);
    if (hdr_ver == 3u) {
        const size_t total = 16u + alignedPl;
        if (total > out_cap) return 0u;
        imuZeroMem(out_buf, total);
        out_buf[0] = 3u;
        out_buf[1] = static_cast<uint8_t>(pkt_type & 0xFFu);
        out_buf[2] = 0u;
        out_buf[3] = 0u;
        wrLe32(out_buf + 4u, static_cast<uint32_t>(payload_len));
        wrLe16(out_buf + 8u, static_cast<uint16_t>(src_node & 0xFFFFu));
        wrLe16(out_buf + 10u, static_cast<uint16_t>(src_port & 0xFFFFu));
        wrLe16(out_buf + 12u, static_cast<uint16_t>(dst_node & 0xFFFFu));
        wrLe16(out_buf + 14u, static_cast<uint16_t>(dst_port & 0xFFFFu));
        if (payload_len > 0u) imuCopyMem(out_buf + 16u, payload, payload_len);
        return total;
    }
    const size_t total = 32u + alignedPl;
    if (total > out_cap) return 0u;
    imuZeroMem(out_buf, total);
    wrLe32(out_buf + 0u,  1u);
    wrLe32(out_buf + 4u,  pkt_type);
    wrLe32(out_buf + 8u,  src_node);
    wrLe32(out_buf + 12u, src_port);
    wrLe32(out_buf + 16u, 0u); /* confirm_rx */
    wrLe32(out_buf + 20u, static_cast<uint32_t>(payload_len));
    wrLe32(out_buf + 24u, dst_node);
    wrLe32(out_buf + 28u, dst_port);
    if (payload_len > 0u) imuCopyMem(out_buf + 32u, payload, payload_len);
    return total;
}

extern "C" int tb376fc_imu_qrtr_unpack(
    const uint8_t *frame, size_t frame_len,
    uint8_t *out_ver, uint32_t *out_pkt_type,
    uint32_t *out_src_node, uint32_t *out_src_port,
    uint32_t *out_dst_node, uint32_t *out_dst_port,
    bool *out_confirm_rx,
    const uint8_t **out_payload, size_t *out_payload_len) {
    if (!frame || frame_len < 16u || (frame_len & 3u) != 0u) return TB376FC_IMU_ERR_FORMAT;
    const uint8_t ver = frame[0];
    if (ver == 3u) {
        const uint8_t pktType = frame[1];
        const uint8_t flags   = frame[2];
        const uint8_t optLen  = frame[3];
        const uint32_t sz     = rdLe32(frame + 4u);
        const size_t hdrLen   = 16u + static_cast<size_t>(optLen);
        const size_t alnSz    = (static_cast<size_t>(sz) + 3u) & ~static_cast<size_t>(3u);
        if (hdrLen > frame_len || hdrLen + alnSz > frame_len) return TB376FC_IMU_ERR_FORMAT;
        uint32_t sNode = rdLe16(frame + 8u);
        uint32_t sPort = rdLe16(frame + 10u);
        uint32_t dNode = rdLe16(frame + 12u);
        uint32_t dPort = rdLe16(frame + 14u);
        if (sPort == 0xFFFEu || sPort == 0xFFFFu) sPort = TB376FC_IMU_QRTR_PORT_CTRL;
        if (dPort == 0xFFFEu || dPort == 0xFFFFu) dPort = TB376FC_IMU_QRTR_PORT_CTRL;
        if (out_ver) *out_ver = 3u;
        if (out_pkt_type) *out_pkt_type = pktType;
        if (out_src_node) *out_src_node = sNode;
        if (out_src_port) *out_src_port = sPort;
        if (out_dst_node) *out_dst_node = dNode;
        if (out_dst_port) *out_dst_port = dPort;
        if (out_confirm_rx) *out_confirm_rx = ((flags & 1u) != 0u);
        if (out_payload) *out_payload = frame + hdrLen;
        if (out_payload_len) *out_payload_len = sz;
        return TB376FC_IMU_OK;
    }
    if (ver == 1u && frame_len >= 32u && rdLe32(frame) == 1u) {
        const uint32_t pktType   = rdLe32(frame + 4u);
        const uint32_t sNode     = rdLe32(frame + 8u);
        const uint32_t sPort     = rdLe32(frame + 12u);
        const uint32_t confirmRx = rdLe32(frame + 16u);
        const uint32_t sz        = rdLe32(frame + 20u);
        const uint32_t dNode     = rdLe32(frame + 24u);
        const uint32_t dPort     = rdLe32(frame + 28u);
        const size_t alnSz       = (static_cast<size_t>(sz) + 3u) & ~static_cast<size_t>(3u);
        if (32u + alnSz > frame_len) return TB376FC_IMU_ERR_FORMAT;
        if (out_ver) *out_ver = 1u;
        if (out_pkt_type) *out_pkt_type = pktType;
        if (out_src_node) *out_src_node = sNode;
        if (out_src_port) *out_src_port = sPort;
        if (out_dst_node) *out_dst_node = dNode;
        if (out_dst_port) *out_dst_port = dPort;
        if (out_confirm_rx) *out_confirm_rx = (confirmRx != 0u);
        if (out_payload) *out_payload = frame + 32u;
        if (out_payload_len) *out_payload_len = sz;
        return TB376FC_IMU_OK;
    }
    return TB376FC_IMU_ERR_FORMAT;
}

extern "C" size_t tb376fc_imu_qrtr_build_ctrl_hello(uint8_t hdr_ver, uint8_t *out_buf, size_t out_cap) {
    uint8_t ctrl[20];
    imuZeroMem(ctrl, sizeof(ctrl));
    wrLe32(ctrl + 0u, TB376FC_IMU_QRTR_CMD_HELLO);
    return tb376fc_imu_qrtr_pack(
        hdr_ver, TB376FC_IMU_QRTR_LOCAL_NODE, TB376FC_IMU_QRTR_PORT_CTRL,
        0xFFFFFFFFu, TB376FC_IMU_QRTR_PORT_CTRL,
        TB376FC_IMU_QRTR_CMD_HELLO, ctrl, sizeof(ctrl), out_buf, out_cap);
}

extern "C" size_t tb376fc_imu_qrtr_build_ctrl_lookup(
    uint8_t hdr_ver, uint32_t service_id, uint32_t ver_inst,
    uint8_t *out_buf, size_t out_cap) {
    uint8_t ctrl[20];
    imuZeroMem(ctrl, sizeof(ctrl));
    wrLe32(ctrl + 0u,  TB376FC_IMU_QRTR_CMD_NEW_LOOKUP);
    wrLe32(ctrl + 4u,  service_id);
    wrLe32(ctrl + 8u,  ver_inst);
    wrLe32(ctrl + 12u, TB376FC_IMU_QRTR_LOCAL_NODE);
    wrLe32(ctrl + 16u, TB376FC_IMU_QRTR_LOCAL_PORT);
    return tb376fc_imu_qrtr_pack(
        hdr_ver, TB376FC_IMU_QRTR_LOCAL_NODE, TB376FC_IMU_QRTR_PORT_CTRL,
        0u, TB376FC_IMU_QRTR_PORT_CTRL,
        TB376FC_IMU_QRTR_CMD_NEW_LOOKUP, ctrl, sizeof(ctrl), out_buf, out_cap);
}

extern "C" size_t tb376fc_imu_qrtr_build_ctrl_resume_tx(
    uint8_t hdr_ver, uint32_t client_node, uint32_t client_port,
    uint32_t peer_node, uint32_t peer_port,
    uint8_t *out_buf, size_t out_cap) {
    uint8_t ctrl[20];
    imuZeroMem(ctrl, sizeof(ctrl));
    wrLe32(ctrl + 0u, TB376FC_IMU_QRTR_CMD_RESUME_TX);
    wrLe32(ctrl + 4u, client_node);
    wrLe32(ctrl + 8u, client_port);
    return tb376fc_imu_qrtr_pack(
        hdr_ver, TB376FC_IMU_QRTR_LOCAL_NODE, TB376FC_IMU_QRTR_PORT_CTRL,
        peer_node, peer_port,
        TB376FC_IMU_QRTR_CMD_RESUME_TX, ctrl, sizeof(ctrl), out_buf, out_cap);
}

extern "C" size_t tb376fc_imu_qsh_build_suid_req(
    uint16_t qmi_txn_id, const char *data_type,
    uint8_t *out_qmi, size_t out_cap) {
    if (!data_type || !out_qmi) return 0u;
    const size_t dtLen = imuStrLen(data_type);
    if (dtLen == 0u || dtLen > 32u) return 0u;

    /* Inner sns_suid_req: field 1 = string data_type, field 2 = bool register_updates(1) */
    uint8_t suidReqBuf[48];
    PbWriter wInner{suidReqBuf, sizeof(suidReqBuf), 0u, false};
    wInner.putBytes(1u, data_type, dtLen);
    wInner.putTag(2u, 0u);
    wInner.putVarint(1ull);

    /* sns_std_request: field 2 = bytes payload (sns_suid_req) */
    uint8_t stdReqBuf[64];
    PbWriter wStd{stdReqBuf, sizeof(stdReqBuf), 0u, false};
    wStd.putBytes(2u, suidReqBuf, wInner.pos);

    /* sns_std_suid (SUID lookup sensor): field 1 = fixed64 lo, field 2 = fixed64 hi */
    uint8_t suidBuf[24];
    PbWriter wSuid{suidBuf, sizeof(suidBuf), 0u, false};
    wSuid.putFixed64(1u, TB376FC_QSH_SUID_LOOKUP_LO);
    wSuid.putFixed64(2u, TB376FC_QSH_SUID_LOOKUP_HI);

    /* sns_client_request_msg (proto2):
     *   field 1 = sns_std_suid suid
     *   field 2 = fixed32 msg_id (512 = SNS_SUID_MSGID_SNS_SUID_REQ)
     *   field 3 = suspend_config susp_config (REQUIRED! proc=0 APSS, delivery=0 WAKEUP)
     *   field 4 = sns_std_request request */
    const uint8_t suspBuf[4] = { 0x08u, 0x00u, 0x10u, 0x00u };
    uint8_t msgBuf[144];
    PbWriter wMsg{msgBuf, sizeof(msgBuf), 0u, false};
    wMsg.putBytes(1u, suidBuf, wSuid.pos);
    wMsg.putFixed32(2u, TB376FC_QSH_MSGID_SUID_REQ);
    wMsg.putBytes(3u, suspBuf, sizeof(suspBuf));
    wMsg.putBytes(4u, stdReqBuf, wStd.pos);
    if (wInner.overflow || wStd.overflow || wSuid.overflow || wMsg.overflow) return 0u;

    return wrapQmiSnsClientReq(qmi_txn_id, msgBuf, wMsg.pos, out_qmi, out_cap);
}

extern "C" size_t tb376fc_imu_qsh_build_sensor_cfg_req(
    uint16_t qmi_txn_id, uint64_t suid_lo, uint64_t suid_hi,
    uint32_t sample_rate_f32_bits,
    uint8_t *out_qmi, size_t out_cap) {
    if (!out_qmi) return 0u;

    /* sns_std_sensor_config: field 1 = float sample_rate (fixed32) */
    uint8_t cfgBuf[16];
    PbWriter wCfg{cfgBuf, sizeof(cfgBuf), 0u, false};
    wCfg.putFixed32(1u, sample_rate_f32_bits);

    /* sns_std_request: field 2 = bytes payload (sns_std_sensor_config) */
    uint8_t stdReqBuf[32];
    PbWriter wStd{stdReqBuf, sizeof(stdReqBuf), 0u, false};
    wStd.putBytes(2u, cfgBuf, wCfg.pos);

    /* sns_std_suid */
    uint8_t suidBuf[24];
    PbWriter wSuid{suidBuf, sizeof(suidBuf), 0u, false};
    wSuid.putFixed64(1u, suid_lo);
    wSuid.putFixed64(2u, suid_hi);

    /* sns_client_request_msg: field 1=suid, field 2=msg_id(513), field 3=susp_config, field 4=request */
    const uint8_t suspBuf[4] = { 0x08u, 0x00u, 0x10u, 0x00u };
    uint8_t msgBuf[112];
    PbWriter wMsg{msgBuf, sizeof(msgBuf), 0u, false};
    wMsg.putBytes(1u, suidBuf, wSuid.pos);
    wMsg.putFixed32(2u, TB376FC_QSH_MSGID_STD_SENSOR_CFG);
    wMsg.putBytes(3u, suspBuf, sizeof(suspBuf));
    wMsg.putBytes(4u, stdReqBuf, wStd.pos);
    if (wCfg.overflow || wStd.overflow || wSuid.overflow || wMsg.overflow) return 0u;

    return wrapQmiSnsClientReq(qmi_txn_id, msgBuf, wMsg.pos, out_qmi, out_cap);
}

extern "C" int tb376fc_imu_f32_to_mlux(uint32_t f32_bits, uint32_t *out_mlux) {
    if (!out_mlux) return TB376FC_IMU_ERR_ARG;
    const uint32_t sign = (f32_bits >> 31) & 1u;
    const uint32_t exp  = (f32_bits >> 23) & 0xFFu;
    const uint32_t frac = f32_bits & 0x7FFFFFu;
    if (exp == 0xFFu) return TB376FC_IMU_ERR_RANGE; /* NaN / Inf */
    if (sign != 0u || exp == 0u) {
        *out_mlux = 0u;
        return TB376FC_IMU_OK;
    }
    const int32_t shift = static_cast<int32_t>(exp) - 150;
    if (shift > 20) {
        *out_mlux = 200000000u;
        return TB376FC_IMU_OK;
    }
    const uint64_t mant = (1ull << 23) | static_cast<uint64_t>(frac);
    const uint64_t prod = mant * 1000ull;
    uint64_t val = 0ull;
    if (shift >= 0) {
        val = prod << static_cast<uint32_t>(shift);
    } else {
        const uint32_t rsh = static_cast<uint32_t>(-shift);
        if (rsh < 63u) {
            val = (prod + (1ull << (rsh - 1u))) >> rsh;
        }
    }
    if (val > 200000000ull) val = 200000000ull;
    *out_mlux = static_cast<uint32_t>(val);
    return TB376FC_IMU_OK;
}

extern "C" size_t tb376fc_imu_qsh_build_on_change_cfg_req(
    uint16_t qmi_txn_id, uint64_t suid_lo, uint64_t suid_hi,
    uint8_t *out_qmi, size_t out_cap) {
    if (!out_qmi) return 0u;

    /* sns_std_suid */
    uint8_t suidBuf[24];
    PbWriter wSuid{suidBuf, sizeof(suidBuf), 0u, false};
    wSuid.putFixed64(1u, suid_lo);
    wSuid.putFixed64(2u, suid_hi);

    /* sns_client_request_msg: field 1=suid, field 2=msg_id(514=ON_CHANGE_CONFIG), field 3=susp_config, field 4=empty request */
    const uint8_t suspBuf[4] = { 0x08u, 0x00u, 0x10u, 0x00u };
    const uint8_t emptyReq[1] = { 0u };
    uint8_t msgBuf[96];
    PbWriter wMsg{msgBuf, sizeof(msgBuf), 0u, false};
    wMsg.putBytes(1u, suidBuf, wSuid.pos);
    wMsg.putFixed32(2u, TB376FC_QSH_MSGID_STD_ON_CHANGE_CFG);
    wMsg.putBytes(3u, suspBuf, sizeof(suspBuf));
    wMsg.putBytes(4u, emptyReq, 0u);
    if (wSuid.overflow || wMsg.overflow) return 0u;

    return wrapQmiSnsClientReq(qmi_txn_id, msgBuf, wMsg.pos, out_qmi, out_cap);
}

extern "C" size_t tb376fc_imu_qsh_build_disable_req(
    uint16_t qmi_txn_id, uint64_t suid_lo, uint64_t suid_hi,
    uint8_t *out_qmi, size_t out_cap) {
    if (!out_qmi) return 0u;
    uint8_t suidBuf[24];
    PbWriter wSuid{suidBuf, sizeof(suidBuf), 0u, false};
    wSuid.putFixed64(1u, suid_lo);
    wSuid.putFixed64(2u, suid_hi);

    const uint8_t suspBuf[4] = { 0x08u, 0x00u, 0x10u, 0x00u };
    const uint8_t emptyReq[1] = { 0u };
    uint8_t msgBuf[96];
    PbWriter wMsg{msgBuf, sizeof(msgBuf), 0u, false};
    wMsg.putBytes(1u, suidBuf, wSuid.pos);
    wMsg.putFixed32(2u, TB376FC_QSH_MSGID_DISABLE_REQ);
    wMsg.putBytes(3u, suspBuf, sizeof(suspBuf));
    wMsg.putBytes(4u, emptyReq, 0u);
    if (wSuid.overflow || wMsg.overflow) return 0u;

    return wrapQmiSnsClientReq(qmi_txn_id, msgBuf, wMsg.pos, out_qmi, out_cap);
}

extern "C" int tb376fc_imu_qsh_parse_qmi_ind(
    const uint8_t *qmi_pkt, size_t qmi_len,
    Tb376fcImuQrtrState *st,
    Tb376fcImuSample *out_sample,
    bool *out_got_suid,
    bool *out_got_sample) {
    if (out_got_suid) *out_got_suid = false;
    if (out_got_sample) *out_got_sample = false;
    if (!qmi_pkt || qmi_len < 7u || !st || !out_sample) return TB376FC_IMU_ERR_ARG;

    const uint8_t qType   = qmi_pkt[0];
    const uint16_t msgId  = rdLe16(qmi_pkt + 3u);
    const uint16_t msgLen = rdLe16(qmi_pkt + 5u);
    if (static_cast<size_t>(7u + msgLen) > qmi_len) return TB376FC_IMU_ERR_FORMAT;
    if (qType != TB376FC_IMU_QMI_TYPE_IND ||
        (msgId != TB376FC_IMU_QMI_MSG_SNS_IND && msgId != UINT16_C(0x0022))) {
        return TB376FC_IMU_ERR_NOT_FOUND;
    }

    /* Locate TLV 0x02 (sns_client_report_ind_msg_v01.payload): u16 len + protobuf bytes */
    const uint8_t *pb = nullptr;
    size_t pbLen = 0u;
    size_t off = 7u;
    const size_t end = 7u + static_cast<size_t>(msgLen);
    while (off + 3u <= end) {
        const uint8_t t = qmi_pkt[off];
        const uint16_t l = rdLe16(qmi_pkt + off + 1u);
        off += 3u;
        if (off + static_cast<size_t>(l) > end) return TB376FC_IMU_ERR_FORMAT;
        if (t == TB376FC_IMU_QMI_TLV_IND_PAYLOAD && l >= 2u) {
            const uint16_t arrLen16 = rdLe16(qmi_pkt + off);
            if (static_cast<size_t>(2u + arrLen16) == static_cast<size_t>(l) && arrLen16 > 0u) {
                pb    = qmi_pkt + off + 2u;
                pbLen = arrLen16;
                break;
            }
            if (l >= 4u) {
                const uint32_t arrLen32 = rdLe32(qmi_pkt + off);
                if (static_cast<size_t>(4u + arrLen32) == static_cast<size_t>(l) && arrLen32 > 0u) {
                    pb    = qmi_pkt + off + 4u;
                    pbLen = arrLen32;
                    break;
                }
            }
            if (static_cast<size_t>(2u + arrLen16) <= static_cast<size_t>(l) && arrLen16 > 0u) {
                pb    = qmi_pkt + off + 2u;
                pbLen = arrLen16;
                break;
            }
            pb    = qmi_pkt + off;
            pbLen = l;
            break;
        }
        off += l;
    }
    if (!pb || pbLen == 0u) return TB376FC_IMU_ERR_FORMAT;

    /* Parse sns_client_event_msg:
     *   field 1 = sns_std_suid suid
     *   field 2 = repeated sns_client_event { field 1=msg_id(fixed32/varint), field 2=ts(fixed64/varint), field 3=payload(bytes) } */
    uint64_t srcLo = 0ull, srcHi = 0ull;
    bool hasSrcSuid = false;
    bool gotSuid = false, gotSample = false;

    PbReader rOuter{pb, pbLen, 0u};
    while (!rOuter.eof()) {
        uint64_t tag = 0ull;
        if (!rOuter.getVarint(&tag)) return TB376FC_IMU_ERR_FORMAT;
        const uint32_t field = static_cast<uint32_t>(tag >> 3);
        const uint32_t wt    = static_cast<uint32_t>(tag & 7u);
        if (field == 1u && wt == 2u) {
            const uint8_t *p = nullptr;
            size_t n = 0u;
            if (!rOuter.getBytes(&p, &n)) return TB376FC_IMU_ERR_FORMAT;
            hasSrcSuid = parsePbSuid(p, n, &srcLo, &srcHi);
        } else if (field == 2u && wt == 2u) {
            const uint8_t *evBytes = nullptr;
            size_t evLen = 0u;
            if (!rOuter.getBytes(&evBytes, &evLen)) return TB376FC_IMU_ERR_FORMAT;

            PbReader rEv{evBytes, evLen, 0u};
            uint32_t evMsgId = 0u;
            uint64_t evTs    = 0ull;
            const uint8_t *evPl = nullptr;
            size_t evPlLen = 0u;
            while (!rEv.eof()) {
                uint64_t etag = 0ull;
                if (!rEv.getVarint(&etag)) return TB376FC_IMU_ERR_FORMAT;
                const uint32_t ef = static_cast<uint32_t>(etag >> 3);
                const uint32_t ew = static_cast<uint32_t>(etag & 7u);
                if (ef == 1u && ew == 5u) {
                    if (!rEv.getFixed32(&evMsgId)) return TB376FC_IMU_ERR_FORMAT;
                } else if (ef == 1u && ew == 0u) {
                    uint64_t v = 0ull;
                    if (!rEv.getVarint(&v)) return TB376FC_IMU_ERR_FORMAT;
                    evMsgId = static_cast<uint32_t>(v);
                } else if (ef == 2u && ew == 1u) {
                    if (!rEv.getFixed64(&evTs)) return TB376FC_IMU_ERR_FORMAT;
                } else if (ef == 2u && ew == 0u) {
                    if (!rEv.getVarint(&evTs)) return TB376FC_IMU_ERR_FORMAT;
                } else if (ef == 3u && ew == 2u) {
                    if (!rEv.getBytes(&evPl, &evPlLen)) return TB376FC_IMU_ERR_FORMAT;
                } else {
                    if (!rEv.skip(ew)) return TB376FC_IMU_ERR_FORMAT;
                }
            }

            if (evMsgId == TB376FC_QSH_MSGID_SUID_EVENT && evPl && evPlLen > 0u) {
                char dtype[32];
                imuZeroMem(dtype, sizeof(dtype));
                uint64_t lo = 0ull, hi = 0ull;
                if (parsePbSuidEvent(evPl, evPlLen, dtype, sizeof(dtype), &lo, &hi)) {
                    const size_t dlen = imuStrLen(dtype);
                    if (imuTokEq(dtype, dlen, "accel")) {
                        st->accel_suid.lo    = lo;
                        st->accel_suid.hi    = hi;
                        st->accel_suid.valid = 1u;
                        gotSuid = true;
                    } else if (imuTokEq(dtype, dlen, "gyro")) {
                        st->gyro_suid.lo    = lo;
                        st->gyro_suid.hi    = hi;
                        st->gyro_suid.valid = 1u;
                        gotSuid = true;
                    } else if (imuTokEq(dtype, dlen, "ambient_light")) {
                        st->als_suid.lo    = lo;
                        st->als_suid.hi    = hi;
                        st->als_suid.valid = 1u;
                        gotSuid = true;
                    } else if (imuTokEq(dtype, dlen, "hall")) {
                        st->hall_suid.lo    = lo;
                        st->hall_suid.hi    = hi;
                        st->hall_suid.valid = 1u;
                        gotSuid = true;
                    } else if (imuTokEq(dtype, dlen, "rgb")) {
                        st->rgb_suid.lo     = lo;
                        st->rgb_suid.hi     = hi;
                        st->rgb_suid.valid  = 1u;
                        gotSuid = true;
                    }
                }
            } else if (evMsgId == TB376FC_QSH_MSGID_HALL_EVENT && evPl && evPlLen > 0u && hasSrcSuid &&
                       st->hall_suid.valid && srcLo == st->hall_suid.lo && srcHi == st->hall_suid.hi) {
                uint32_t evType = 0u;
                if (parsePbHallEvent(evPl, evPlLen, &evType)) {
                    out_sample->has_hall      = 1u;
                    out_sample->hall_closed   = (evType == 1u) ? 1u : 0u; /* NEAR=1 -> closed; FAR=0 or 2 -> open */
                    out_sample->hall_raw_type = evType;
                    out_sample->source        = static_cast<uint8_t>(TB376FC_IMU_SRC_ADSP_QSH);
                    out_sample->timestamp_ns  = evTs;
                    st->hall_events_decoded  += 1u;
                    st->qsh_events_decoded   += 1u;
                    gotSample = true;
                }
            } else if (evMsgId == TB376FC_QSH_MSGID_STD_SENSOR_EVENT && evPl && evPlLen > 0u && hasSrcSuid) {
                uint32_t f32[3] = {0u, 0u, 0u};
                uint32_t cnt = 0u;
                if (parsePbStdSensorEvent(evPl, evPlLen, f32, &cnt)) {
                    if (cnt >= 3u && st->accel_suid.valid && srcLo == st->accel_suid.lo && srcHi == st->accel_suid.hi) {
                        int32_t ug[3] = {0, 0, 0};
                        if (tb376fc_imu_f32_mps2_to_ug(f32[0], &ug[0]) == TB376FC_IMU_OK &&
                            tb376fc_imu_f32_mps2_to_ug(f32[1], &ug[1]) == TB376FC_IMU_OK &&
                            tb376fc_imu_f32_mps2_to_ug(f32[2], &ug[2]) == TB376FC_IMU_OK) {
                            out_sample->accel_ug[0]  = ug[0];
                            out_sample->accel_ug[1]  = ug[1];
                            out_sample->accel_ug[2]  = ug[2];
                            out_sample->has_accel    = 1u;
                            out_sample->source       = static_cast<uint8_t>(TB376FC_IMU_SRC_ADSP_QSH);
                            out_sample->timestamp_ns = evTs;
                            out_sample->stationary_1g = tb376fc_imu_verify_gravity_1g(
                                ug[0], ug[1], ug[2], &out_sample->gravity_mag_mg) ? 1u : 0u;
                            out_sample->orientation = tb376fc_imu_orient_classify_instant(
                                ug[0] / 1000, ug[1] / 1000, ug[2] / 1000);
                            st->qsh_events_decoded += 1u;
                            gotSample = true;
                        }
                    } else if (cnt >= 3u && st->gyro_suid.valid && srcLo == st->gyro_suid.lo && srcHi == st->gyro_suid.hi) {
                        int32_t mdps[3] = {0, 0, 0};
                        if (tb376fc_imu_f32_rads_to_mdps(f32[0], &mdps[0]) == TB376FC_IMU_OK &&
                            tb376fc_imu_f32_rads_to_mdps(f32[1], &mdps[1]) == TB376FC_IMU_OK &&
                            tb376fc_imu_f32_rads_to_mdps(f32[2], &mdps[2]) == TB376FC_IMU_OK) {
                            out_sample->gyro_mdps[0] = mdps[0];
                            out_sample->gyro_mdps[1] = mdps[1];
                            out_sample->gyro_mdps[2] = mdps[2];
                            out_sample->has_gyro     = 1u;
                            out_sample->source       = static_cast<uint8_t>(TB376FC_IMU_SRC_ADSP_QSH);
                            out_sample->timestamp_ns = evTs;
                            st->qsh_events_decoded += 1u;
                            gotSample = true;
                        }
                    } else if (cnt >= 1u && st->als_suid.valid && srcLo == st->als_suid.lo && srcHi == st->als_suid.hi) {
                        uint32_t mlux = 0u;
                        if (tb376fc_imu_f32_to_mlux(f32[0], &mlux) == TB376FC_IMU_OK) {
                            uint32_t rawM = 0u, f2M = 0u;
                            if (cnt >= 2u) (void)tb376fc_imu_f32_to_mlux(f32[1], &rawM);
                            if (cnt >= 3u) (void)tb376fc_imu_f32_to_mlux(f32[2], &f2M);
                            out_sample->als_mlux     = mlux;
                            out_sample->als_raw      = rawM / 1000u;
                            out_sample->als_f2       = f2M / 1000u;
                            out_sample->als_cnt      = static_cast<uint8_t>(cnt);
                            out_sample->has_als      = 1u;
                            out_sample->source       = static_cast<uint8_t>(TB376FC_IMU_SRC_ADSP_QSH);
                            out_sample->timestamp_ns = evTs;
                            st->als_events_decoded  += 1u;
                            st->qsh_events_decoded  += 1u;
                            gotSample = true;
                        }
                    } else if (cnt >= 3u && st->rgb_suid.valid && srcLo == st->rgb_suid.lo && srcHi == st->rgb_suid.hi) {
                        uint32_t rM = 0u, gM = 0u, bM = 0u;
                        if (tb376fc_imu_f32_to_mlux(f32[0], &rM) == TB376FC_IMU_OK &&
                            tb376fc_imu_f32_to_mlux(f32[1], &gM) == TB376FC_IMU_OK &&
                            tb376fc_imu_f32_to_mlux(f32[2], &bM) == TB376FC_IMU_OK) {
                            out_sample->rgb_raw[0]   = rM;
                            out_sample->rgb_raw[1]   = gM;
                            out_sample->rgb_raw[2]   = bM;
                            out_sample->has_rgb      = 1u;
                            out_sample->source       = static_cast<uint8_t>(TB376FC_IMU_SRC_ADSP_QSH);
                            out_sample->timestamp_ns = evTs;
                            st->rgb_events_decoded  += 1u;
                            st->qsh_events_decoded  += 1u;
                            gotSample = true;
                        }
                    } else if (cnt >= 1u && st->hall_suid.valid && srcLo == st->hall_suid.lo && srcHi == st->hall_suid.hi) {
                        uint32_t valM = 0u;
                        if (tb376fc_imu_f32_to_mlux(f32[0], &valM) == TB376FC_IMU_OK) {
                            out_sample->has_hall      = 1u;
                            out_sample->hall_closed   = (valM >= 500u && valM <= 1500u) ? 1u : 0u;
                            out_sample->hall_raw_type = valM / 1000u;
                            out_sample->source        = static_cast<uint8_t>(TB376FC_IMU_SRC_ADSP_QSH);
                            out_sample->timestamp_ns  = evTs;
                            st->hall_events_decoded  += 1u;
                            st->qsh_events_decoded   += 1u;
                            gotSample = true;
                        }
                    }
                }
            }
        } else {
            if (!rOuter.skip(wt)) return TB376FC_IMU_ERR_FORMAT;
        }
    }

    if (out_got_suid) *out_got_suid = gotSuid;
    if (out_got_sample) *out_got_sample = gotSample;
    return (gotSuid || gotSample) ? TB376FC_IMU_OK : TB376FC_IMU_ERR_NOT_FOUND;
}

/* ========================================================================= */
/* QSH2 Wire Packet Builder (CRC16-CCITT, matches Tb376fcSensorsAndPeripherals) */
/* ========================================================================= */
extern "C" uint16_t tb376fc_imu_crc16_ccitt(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFFu;
    if (!data) return crc;
    for (size_t i = 0u; i < len; ++i) {
        crc ^= static_cast<uint16_t>(static_cast<uint16_t>(data[i]) << 8);
        for (uint32_t b = 0u; b < 8u; ++b) {
            if ((crc & 0x8000u) != 0u) {
                crc = static_cast<uint16_t>((crc << 1) ^ 0x1021u);
            } else {
                crc = static_cast<uint16_t>(crc << 1);
            }
        }
    }
    return crc;
}

extern "C" int tb376fc_imu_encode_qsh2_imu(
    const Tb376fcImuSample *sample,
    uint32_t seq,
    uint8_t out_pkt[TB376FC_IMU_QSH2_IMU_PKT_BYTES]) {
    if (!sample || !out_pkt) return TB376FC_IMU_ERR_ARG;
    uint8_t flags = 0u;
    if (sample->has_accel) flags |= TB376FC_IMU_QSH2_FLAG_ACCEL;
    if (sample->has_gyro)  flags |= TB376FC_IMU_QSH2_FLAG_GYRO;
    if (flags == 0u) return TB376FC_IMU_ERR_ARG;

    imuZeroMem(out_pkt, TB376FC_IMU_QSH2_IMU_PKT_BYTES);
    /* Header: magic(4) ver(1) msgType(1) sensorFlags(1) res0(1) payloadBytes(2) crc16(2) seq(4) */
    wrLe32(out_pkt + 0u,  TB376FC_IMU_QSH2_MAGIC);
    out_pkt[4] = TB376FC_IMU_QSH2_VERSION;
    out_pkt[5] = TB376FC_IMU_QSH2_MSG_IMU;
    out_pkt[6] = flags;
    out_pkt[7] = 0u;
    wrLe16(out_pkt + 8u,  static_cast<uint16_t>(TB376FC_IMU_QSH2_IMU_PL_BYTES));
    wrLe16(out_pkt + 10u, 0u); /* CRC placeholder */
    wrLe32(out_pkt + 12u, seq);

    /* Payload (24B): accelUg[3] + gyroMdps[3] */
    wrLe32(out_pkt + 16u, static_cast<uint32_t>(sample->accel_ug[0]));
    wrLe32(out_pkt + 20u, static_cast<uint32_t>(sample->accel_ug[1]));
    wrLe32(out_pkt + 24u, static_cast<uint32_t>(sample->accel_ug[2]));
    wrLe32(out_pkt + 28u, static_cast<uint32_t>(sample->gyro_mdps[0]));
    wrLe32(out_pkt + 32u, static_cast<uint32_t>(sample->gyro_mdps[1]));
    wrLe32(out_pkt + 36u, static_cast<uint32_t>(sample->gyro_mdps[2]));

    /* Exact Tb376fcSensorsAndPeripherals.cpp:1193 CRC16 over 16B header (crc=0) + 24B payload */
    const uint16_t crc = tb376fc_imu_crc16_ccitt(out_pkt, TB376FC_IMU_QSH2_IMU_PKT_BYTES);
    wrLe16(out_pkt + 10u, crc);
    return TB376FC_IMU_OK;
}

extern "C" int tb376fc_imu_encode_qsh2_als(
    uint32_t illuminance_mlux,
    uint16_t color_temp_k,
    uint16_t cx_1e4,
    uint16_t cy_1e4,
    uint32_t seq,
    uint8_t out_pkt[TB376FC_IMU_QSH2_ALS_PKT_BYTES]) {
    if (!out_pkt) return TB376FC_IMU_ERR_ARG;
    imuZeroMem(out_pkt, TB376FC_IMU_QSH2_ALS_PKT_BYTES);
    wrLe32(out_pkt + 0u,  TB376FC_IMU_QSH2_MAGIC);
    out_pkt[4] = TB376FC_IMU_QSH2_VERSION;
    out_pkt[5] = TB376FC_IMU_QSH2_MSG_ALS;
    out_pkt[6] = TB376FC_IMU_QSH2_FLAG_ALS;
    out_pkt[7] = 0u;
    wrLe16(out_pkt + 8u,  static_cast<uint16_t>(TB376FC_IMU_QSH2_ALS_PL_BYTES));
    wrLe16(out_pkt + 10u, 0u);
    wrLe32(out_pkt + 12u, seq);

    /* Payload (12B): Tb376fcHid2QshAlsPayload { u32 mlux, u16 cctK, u16 cx, u16 cy, u16 res } */
    wrLe32(out_pkt + 16u, illuminance_mlux);
    wrLe16(out_pkt + 20u, color_temp_k);
    wrLe16(out_pkt + 22u, cx_1e4);
    wrLe16(out_pkt + 24u, cy_1e4);
    wrLe16(out_pkt + 26u, 0u);

    const uint16_t crc = tb376fc_imu_crc16_ccitt(out_pkt, TB376FC_IMU_QSH2_ALS_PKT_BYTES);
    wrLe16(out_pkt + 10u, crc);
    return TB376FC_IMU_OK;
}

/* ========================================================================= */
/* Kernel Runtime & TB376FCImuService (IOKit)                                */
/* ========================================================================= */
#if !defined(TB376FC_IMU_HOST_TEST) || !TB376FC_IMU_HOST_TEST

class TB376FCImuService : public IOService {
    OSDeclareDefaultStructors(TB376FCImuService)
    IOLock  *pubLock_{nullptr};
    uint64_t lastPubSeq_{0ull};
public:
    bool init(OSDictionary *dict = nullptr) override;
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    void free() override;
    IOReturn setProperties(OSObject *properties) override;
    void publishStatsGated(uint64_t seq, const Tb376fcImuStats &st);
};

OSDefineMetaClassAndStructors(TB376FCImuService, IOService)

namespace {

enum ImuFrpcState : uint32_t {
    kFrpcIdle = 0u,
    kFrpcWaitAttach = 1u,
    kFrpcWaitInit2 = 2u,
    kFrpcWaitOpenDl = 3u,
    kFrpcWaitRegDl = 4u,
    kFrpcRunning = 5u,
    kFrpcFailed = 6u,
};

struct ImuRuntime {
    IOLock                   *lock;
    IOLock                   *sleepLock;
    volatile uint32_t         started;
    volatile uint32_t         stopping;
    volatile uint32_t         workerExited;
    volatile uint32_t         activeCallers;
    thread_t                  workerThread;
    uint32_t                  mode;
    uint32_t                  testRotBootArg;
    volatile uint32_t         injectActive;
    int32_t                   injectAccelMg[3];
    volatile uint32_t         qsh2Seq;
    uint64_t                  pubSeq;
    uint64_t                  lastStatsPubMs;
    uint8_t                   statsPublished;
    uint64_t                  lastDriSampleMs;
    uint8_t                   driSampled;
    uint16_t                  ipcrtrLcid;
    uint16_t                  fastrpcLcid;
    bool                      fastrpcProbed;
    /* SMMU CB11-shared (SID 0x1004/0x80 + 0x1044/0x20 -> AudioP11 NS CB11) + FastRPC sscrpcd */
    IODeviceMemory           *smmuMem;
    IOMemoryMap              *smmuMap;
    uintptr_t                 smmuVa;
    uint64_t                  smmuPageSize;
    uint32_t                  smmuGlobalPages;
    uint32_t                  smmuRetries;
    bool                      smmuReady;
    bool                      smmuFailed;
    IOBufferMemoryDescriptor *dmaDesc;
    uint8_t                  *dmaVa;
    uint64_t                  dmaPa;
    uint32_t                  dmaIova;
    uint32_t                  frpcState;
    uint64_t                  frpcStartMs;
    uint64_t                  frpcNextSeq;
    uint64_t                  frpcCtrlCtx;
    uint64_t                  frpcListCtx;
    uint8_t                   frpcListNeedRepost;
    uint32_t                  frpcListRepostRetries;
    uint32_t                  frpcListPendingCtx;
    int32_t                   frpcListPendingRc;
    uint32_t                  frpcListPendingOutLen;
    uint32_t                  frpcDlHandle;
    uint32_t                  frpcListVer; /* 1=adsp_listener1(h=7), 0=adsp_listener(h=3) */
    uint32_t                  frpcDlVer;   /* 1=remotectl1(h=8)+v1 URI, 0=remotectl(h=0)+v0 */
    uint64_t                  frpcUpMs;
    uint32_t                  frpcLastLogCalls;
    uint32_t                  frpcDiagStage;
    uint32_t                  frpcMaxReqLen;
    uint32_t                  suidRetryCount;
    uint32_t                  alsRetryCount;
    uint64_t                  lastSuidReqMs;
    uint64_t                  lastAlsReqMs;
    uint64_t                  alsSubMs;
    uint32_t                  lastAlsLoggedLux;
    uint32_t                  alsLogCount;
    uint64_t                  lastAlsHidMs;
    uint32_t                  lastAlsHidMlux;
    uint32_t                  lastAlsHidCctK;
    uint8_t                   alsHidHasSent;
    uint8_t                   hallResumeDrainActive;
    uint8_t                   hallResumeDrainTicks;
    uint32_t                  rgbLogCount;
    uint32_t                  gyroLogCount;
    uint32_t                  rawLogCount;
    uint32_t                  lastRgbCctK;
    uint32_t                  lastRgbCx;
    uint32_t                  lastRgbCy;
    uint8_t                   hasLiveRgb;
    uint8_t                   standbyPaused;
    uint8_t                   standbyEnabled;
    uint8_t                   standbyInit;
    volatile uint32_t         wakePending;
    uint64_t                  panelOffSinceMs;
    Tb376fcImuQrtrState    qrtr;
    Tb376fcImuOrientFilter orientFlt;
    Tb376fcImuSample       lastSample;
    Tb376fcImuStats        stats;
    TB376FCImuService        *service;
    IOMemoryMap              *driMap;
    uint32_t                  lastDriLevel;
    uint8_t                   rxBuf[1024];
    uint8_t                   frpcRxBuf[512];
};

static ImuRuntime gImuRt = {};
static tb376fc_imu_apps_std::Server gImuAppsStd = {};
static volatile uint32_t gImuMetaInitDone = 0u;

static inline bool imuEnterExternal(void) {
    __atomic_fetch_add(&gImuRt.activeCallers, 1u, __ATOMIC_SEQ_CST);
    if (__atomic_load_n(&gImuRt.started, __ATOMIC_SEQ_CST) == 0u ||
        __atomic_load_n(&gImuRt.stopping, __ATOMIC_SEQ_CST) != 0u) {
        __atomic_fetch_sub(&gImuRt.activeCallers, 1u, __ATOMIC_RELEASE);
        return false;
    }
    return true;
}

static inline void imuLeaveExternal(void) {
    __atomic_fetch_sub(&gImuRt.activeCallers, 1u, __ATOMIC_RELEASE);
}

extern "C" {
extern volatile uint32_t tb376fc_display_panel_powered __attribute__((weak_import));
}

static bool imuStandbyEnabled(void) {
    if (!gImuRt.standbyInit) {
        unsigned v = 1u;
        (void)PE_parse_boot_argn("tb376fc-standby", &v, sizeof(v));
        gImuRt.standbyEnabled = (v != 0u) ? 1u : 0u;
        gImuRt.standbyInit = 1u;
    }
    return gImuRt.standbyEnabled != 0u;
}

static void imuSendDisableSuid(const Tb376fcImuSuid &suid) {
    if (!suid.valid || !gImuRt.qrtr.sns_client_found || gImuRt.ipcrtrLcid == 0u) return;
    uint8_t qmi[160], pkt[256];
    const size_t qlen = tb376fc_imu_qsh_build_disable_req(
        ++gImuRt.qrtr.qmi_txn_id, suid.lo, suid.hi, qmi, sizeof(qmi));
    const size_t plen = tb376fc_imu_qrtr_pack(
        gImuRt.qrtr.hdr_ver, TB376FC_IMU_QRTR_LOCAL_NODE,
        TB376FC_IMU_QRTR_LOCAL_PORT, gImuRt.qrtr.sns_node, gImuRt.qrtr.sns_port,
        TB376FC_IMU_QRTR_CMD_DATA, qmi, qlen, pkt, sizeof(pkt));
    if (plen > 0u) {
        (void)tb376fc_audio_mux_glink_send(gImuRt.ipcrtrLcid, pkt, static_cast<uint32_t>(plen));
    }
}

static void imuSendStreamSub(const Tb376fcImuSuid &suid, uint32_t rateF32) {
    if (!suid.valid || !gImuRt.qrtr.sns_client_found || gImuRt.ipcrtrLcid == 0u) return;
    uint8_t qmi[160], pkt[256];
    const size_t qlen = tb376fc_imu_qsh_build_sensor_cfg_req(
        ++gImuRt.qrtr.qmi_txn_id, suid.lo, suid.hi, rateF32, qmi, sizeof(qmi));
    const size_t plen = tb376fc_imu_qrtr_pack(
        gImuRt.qrtr.hdr_ver, TB376FC_IMU_QRTR_LOCAL_NODE,
        TB376FC_IMU_QRTR_LOCAL_PORT, gImuRt.qrtr.sns_node, gImuRt.qrtr.sns_port,
        TB376FC_IMU_QRTR_CMD_DATA, qmi, qlen, pkt, sizeof(pkt));
    if (plen > 0u) {
        (void)tb376fc_audio_mux_glink_send(gImuRt.ipcrtrLcid, pkt, static_cast<uint32_t>(plen));
    }
}

static void imuSendOnChangeSub(const Tb376fcImuSuid &suid) {
    if (!suid.valid || !gImuRt.qrtr.sns_client_found || gImuRt.ipcrtrLcid == 0u) return;
    uint8_t qmi[160], pkt[256];
    const size_t qlen = tb376fc_imu_qsh_build_on_change_cfg_req(
        ++gImuRt.qrtr.qmi_txn_id, suid.lo, suid.hi, qmi, sizeof(qmi));
    const size_t plen = tb376fc_imu_qrtr_pack(
        gImuRt.qrtr.hdr_ver, TB376FC_IMU_QRTR_LOCAL_NODE,
        TB376FC_IMU_QRTR_LOCAL_PORT, gImuRt.qrtr.sns_node, gImuRt.qrtr.sns_port,
        TB376FC_IMU_QRTR_CMD_DATA, qmi, qlen, pkt, sizeof(pkt));
    if (plen > 0u) {
        (void)tb376fc_audio_mux_glink_send(gImuRt.ipcrtrLcid, pkt, static_cast<uint32_t>(plen));
    }
}

static void imuSyncStandbyQshStreams(uint64_t nowMs) {
    if (!imuStandbyEnabled()) return;
    const bool panelOn = (&tb376fc_display_panel_powered != nullptr)
        ? (__atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) != 0u)
        : true;
    const bool qshReady = (gImuRt.qrtr.sns_client_found && gImuRt.ipcrtrLcid != 0u);
    if (!panelOn) {
        if (gImuRt.panelOffSinceMs == 0ull) {
            gImuRt.panelOffSinceMs = nowMs;
        }
        // Debounce 2000 ms after sleep so quick lock/unlock does not churn ADSP subscriptions.
        // NEVER disable hall_suid so Smart Cover open/close stays armed on ADSP/GPIO.
        // Pause GLINK polling once sensors are subscribed OR FastRPC init completed/failed so
        // Audio Tier-4 200 ms hold expires cleanly in S2Idle.
        const bool anySub = (gImuRt.qrtr.accel_subscribed || gImuRt.qrtr.gyro_subscribed || gImuRt.qrtr.als_subscribed);
        const bool frpcSettled = (gImuRt.frpcState == kFrpcRunning || gImuRt.frpcState == kFrpcFailed);
        if (!gImuRt.standbyPaused && nowMs >= gImuRt.panelOffSinceMs + 2000ull && (anySub || frpcSettled)) {
            if (qshReady) {
                if (gImuRt.qrtr.accel_subscribed) imuSendDisableSuid(gImuRt.qrtr.accel_suid);
                if (gImuRt.qrtr.gyro_subscribed)  imuSendDisableSuid(gImuRt.qrtr.gyro_suid);
                if (gImuRt.qrtr.als_subscribed)   imuSendDisableSuid(gImuRt.qrtr.als_suid);
                if (gImuRt.qrtr.rgb_subscribed)   imuSendDisableSuid(gImuRt.qrtr.rgb_suid);
            }
            gImuRt.standbyPaused = 1u;
            IOLog("[tb376fc-imu] standby-pause (accel/gyro/als paused, glink=0, sleep=indef)\n");
        }
    } else {
        gImuRt.panelOffSinceMs = 0ull;
        if (gImuRt.standbyPaused) {
            if (qshReady) {
                if (gImuRt.qrtr.accel_subscribed) imuSendStreamSub(gImuRt.qrtr.accel_suid, TB376FC_QSH_FLOAT32_20HZ);
                if (gImuRt.qrtr.gyro_subscribed)  imuSendStreamSub(gImuRt.qrtr.gyro_suid, TB376FC_QSH_FLOAT32_20HZ);
                if (gImuRt.qrtr.als_subscribed) {
                    if (gImuRt.qrtr.als_fallback_sent) {
                        imuSendStreamSub(gImuRt.qrtr.als_suid, TB376FC_QSH_FLOAT32_2HZ);
                    } else {
                        imuSendOnChangeSub(gImuRt.qrtr.als_suid);
                    }
                }
                if (gImuRt.qrtr.rgb_subscribed)   imuSendOnChangeSub(gImuRt.qrtr.rgb_suid);
            }
            gImuRt.standbyPaused = 0u;
            gImuRt.alsHidHasSent = 0u;
            gImuRt.hallResumeDrainActive = 1u;
            gImuRt.hallResumeDrainTicks = 0u;
            IOLog("[tb376fc-imu] standby-resume (accel/gyro/als restored, glink=1)\n");
        }
    }
}

static inline uint64_t imuNowMs(void) {
    uint64_t ns = 0ull;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000ull;
}

static uint32_t sampleDriGpioRo(void) {
    if (!gImuRt.driMap) return 0u;
    const volatile uint32_t *reg =
        reinterpret_cast<const volatile uint32_t *>(gImuRt.driMap->getVirtualAddress() + 0x004u);
    return (*reg) & 1u;
}

static void logImuGate3Vector(int32_t axMg, int32_t ayMg, int32_t azMg, uint32_t src, uint32_t ori) {
    const uint32_t axA = static_cast<uint32_t>(absI32(axMg));
    const uint32_t ayA = static_cast<uint32_t>(absI32(ayMg));
    const uint32_t azA = static_cast<uint32_t>(absI32(azMg));
    IOLog("[tb376fc-imu] ax=%s%u.%02u ay=%s%u.%02u az=%s%u.%02u src=%u ori=%u\n",
          (axMg < 0) ? "-" : "", static_cast<unsigned>(axA / 1000u), static_cast<unsigned>((axA % 1000u) / 10u),
          (ayMg < 0) ? "-" : "", static_cast<unsigned>(ayA / 1000u), static_cast<unsigned>((ayA % 1000u) / 10u),
          (azMg < 0) ? "-" : "", static_cast<unsigned>(azA / 1000u), static_cast<unsigned>((azA % 1000u) / 10u),
          static_cast<unsigned>(src), static_cast<unsigned>(ori));
}

static void pushSampleToHid2(const Tb376fcImuSample &s, bool immediateOrient) {
    /* Gyro-only QSH indication: forward directly without clobbering accel/orientation filter */
    if (!s.has_accel && s.has_gyro) {
        const uint32_t seq = __atomic_add_fetch(&gImuRt.qsh2Seq, 1u, __ATOMIC_RELAXED);
        IOLock *lk = __atomic_load_n(&gImuRt.lock, __ATOMIC_ACQUIRE);
        if (lk) IOLockLock(lk);
        gImuRt.stats.last_gyro_mdps[0] = s.gyro_mdps[0];
        gImuRt.stats.last_gyro_mdps[1] = s.gyro_mdps[1];
        gImuRt.stats.last_gyro_mdps[2] = s.gyro_mdps[2];
        if (lk) IOLockUnlock(lk);
        uint8_t pkt[TB376FC_IMU_QSH2_IMU_PKT_BYTES];
        if (tb376fc_imu_encode_qsh2_imu(&s, seq, pkt) == TB376FC_IMU_OK &&
            &tb376fc_hid2_feed_qsh_glink_rx != nullptr) {
            if (tb376fc_hid2_feed_qsh_glink_rx(pkt, sizeof(pkt)) == 0) {
                const uint32_t fed = __atomic_add_fetch(&tb376fc_imu_hid2_fed_count, 1u, __ATOMIC_RELAXED);
                if (lk) IOLockLock(lk);
                gImuRt.stats.hid2_fed_count = fed;
                if (lk) IOLockUnlock(lk);
            }
        }
        return;
    }

    const uint64_t nowMs = imuNowMs();
    int changed = 0;
    const int32_t axMg = s.accel_ug[0] / 1000;
    const int32_t ayMg = s.accel_ug[1] / 1000;
    const int32_t azMg = s.accel_ug[2] / 1000;
    uint32_t magMg = 0u;
    const bool grav1g = tb376fc_imu_verify_gravity_1g(s.accel_ug[0], s.accel_ug[1], s.accel_ug[2], &magMg);

    uint8_t stableOrient = TB376FC_IMU_ORIENT_LANDSCAPE_LEFT;
    const uint32_t seq = __atomic_add_fetch(&gImuRt.qsh2Seq, 1u, __ATOMIC_RELAXED);
    uint64_t pubSeq = 0ull;
    Tb376fcImuStats snap;
    imuZeroMem(&snap, sizeof(snap));
    TB376FCImuService *svcRef = nullptr;

    IOLock *lk = __atomic_load_n(&gImuRt.lock, __ATOMIC_ACQUIRE);
    if (lk) IOLockLock(lk);
    stableOrient = tb376fc_imu_orient_step(&gImuRt.orientFlt, axMg, ayMg, azMg, nowMs, immediateOrient, &changed);
    gImuRt.lastSample = s;
    gImuRt.lastSample.gravity_mag_mg = magMg;
    gImuRt.lastSample.stationary_1g  = grav1g ? 1u : 0u;
    gImuRt.lastSample.orientation    = stableOrient;

    gImuRt.stats.active_source      = s.source;
    gImuRt.stats.gravity_mag_mg     = magMg;
    gImuRt.stats.stationary_1g_ok   = grav1g ? 1u : 0u;
    gImuRt.stats.last_accel_mg[0]   = axMg;
    gImuRt.stats.last_accel_mg[1]   = ayMg;
    gImuRt.stats.last_accel_mg[2]   = azMg;
    gImuRt.stats.last_gyro_mdps[0]  = s.gyro_mdps[0];
    gImuRt.stats.last_gyro_mdps[1]  = s.gyro_mdps[1];
    gImuRt.stats.last_gyro_mdps[2]  = s.gyro_mdps[2];
    gImuRt.stats.last_orientation   = stableOrient;
    gImuRt.stats.orient_transitions = gImuRt.orientFlt.transitions;
    if (s.source == TB376FC_IMU_SRC_SW_INJECT) {
        gImuRt.stats.injected_samples += 1u;
    } else if (s.source != TB376FC_IMU_SRC_NONE) {
        gImuRt.stats.live_samples += 1u;
    }
    snap = gImuRt.stats;
    const bool doPublishStats =
        (tb376fc_imu_should_publish_stats(
             s.source, changed, gImuRt.stats.live_samples,
             gImuRt.statsPublished, gImuRt.lastStatsPubMs, nowMs) != 0);
    if (doPublishStats && gImuRt.service) {
        gImuRt.statsPublished = 1u;
        gImuRt.lastStatsPubMs = nowMs;
        pubSeq = ++gImuRt.pubSeq;
        svcRef = gImuRt.service;
        svcRef->retain();
    }
    if (lk) IOLockUnlock(lk);

    __atomic_store_n(&tb376fc_imu_active_source, snap.active_source, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_imu_live_samples, snap.live_samples, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_imu_injected_samples, snap.injected_samples, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_imu_orient_transitions, snap.orient_transitions, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_imu_stationary_1g_ok, snap.stationary_1g_ok, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_imu_gravity_mag_mg, snap.gravity_mag_mg, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_imu_last_ax_mg, axMg, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_imu_last_ay_mg, ayMg, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_imu_last_az_mg, azMg, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_imu_last_orient, stableOrient, __ATOMIC_RELEASE);

    /* Forward to live IOHID orientation/accel device if linked */
    uint8_t pkt[TB376FC_IMU_QSH2_IMU_PKT_BYTES];
    if (tb376fc_imu_encode_qsh2_imu(&s, seq, pkt) == TB376FC_IMU_OK &&
        &tb376fc_hid2_feed_qsh_glink_rx != nullptr) {
        if (tb376fc_hid2_feed_qsh_glink_rx(pkt, sizeof(pkt)) == 0) {
            const uint32_t fed = __atomic_add_fetch(&tb376fc_imu_hid2_fed_count, 1u, __ATOMIC_RELAXED);
            snap.hid2_fed_count = fed;
            if (lk) IOLockLock(lk);
            gImuRt.stats.hid2_fed_count = fed;
            if (lk) IOLockUnlock(lk);
        }
    }

    const bool isLive = (s.source == TB376FC_IMU_SRC_ADSP_QSH || s.source == TB376FC_IMU_SRC_DIRECT_SPI);
    const bool logLive = isLive && (changed || (snap.live_samples <= 5u) || ((snap.live_samples % 200u) == 0u));
    if (logLive || (s.source == TB376FC_IMU_SRC_SW_INJECT)) {
        if (isLive) {
            logImuGate3Vector(axMg, ayMg, azMg, s.source, stableOrient);
        }
        if (s.source == TB376FC_IMU_SRC_SW_INJECT) {
            IOLog("[tb376fc-imu] rot_inject=1 orient_changed=%d ori=%u |g|=%umg fed=%u\n",
                  changed ? 1 : 0, static_cast<unsigned>(stableOrient),
                  static_cast<unsigned>(magMg), static_cast<unsigned>(snap.hid2_fed_count));
        } else {
            IOLog("[tb376fc-imu] src=%u a=(%d,%d,%d)mg |g|=%umg 1g=%u ori=%u chg=%d n=%u\n",
                  static_cast<unsigned>(s.source),
                  static_cast<int>(axMg), static_cast<int>(ayMg), static_cast<int>(azMg),
                  static_cast<unsigned>(magMg), static_cast<unsigned>(grav1g ? 1u : 0u),
                  static_cast<unsigned>(stableOrient), changed,
                  static_cast<unsigned>(snap.live_samples));
        }
    }

    if (svcRef) {
        svcRef->publishStatsGated(pubSeq, snap);
        svcRef->release();
    }
}

/* ========================================================================= */
/* SMMU CB13 (compute-cb@2, SID 0x1004/0x80 + 0x1044/0x20) + FastRPC sscrpcd */
/* ========================================================================= */
static inline void imuDsbSy(void) {
#if defined(__arm64__) || defined(__aarch64__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

static void imuCacheCleanInv(const void *va, size_t bytes) {
    if (!va || bytes == 0u) return;
#if defined(__arm64__) || defined(__aarch64__)
    uint64_t ctr = 0ull;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    uintptr_t line = static_cast<uintptr_t>(4u) << ((ctr >> 16) & 15u);
    if (line < 4u || line > 4096u) line = 64u;
    uintptr_t addr = reinterpret_cast<uintptr_t>(va) & ~(line - 1u);
    const uintptr_t end = reinterpret_cast<uintptr_t>(va) + bytes;
    while (addr < end) {
        __asm__ volatile("dc civac, %0" :: "r"(addr) : "memory");
        addr += line;
    }
    imuDsbSy();
#endif
}

static inline uint32_t imuSmmuRd32(uint64_t off) {
    return *reinterpret_cast<volatile uint32_t *>(gImuRt.smmuVa + static_cast<uintptr_t>(off));
}

static inline void imuSmmuWr32(uint64_t off, uint32_t val) {
    *reinterpret_cast<volatile uint32_t *>(gImuRt.smmuVa + static_cast<uintptr_t>(off)) = val;
    imuDsbSy();
}

static inline bool imuSmrSlotLocked(int32_t s) {
    return s == 0 || s == 2 || s == 3 || s == 5 || s == 6 || s == 60 || s == 61;
}

static bool imuAllocContig36(size_t bytes, IOBufferMemoryDescriptor **outDesc, void **outVa, uint64_t *outPa) {
    *outDesc = nullptr;
    *outVa = nullptr;
    *outPa = 0ull;
    IOBufferMemoryDescriptor *d = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task,
        static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous),
        bytes, 0x0000000FFFFFF000ULL);
    if (!d) return false;
    if (d->prepare() != kIOReturnSuccess) {
        d->release();
        return false;
    }
    IOByteCount segLen = 0u;
    const addr64_t pa = d->getPhysicalSegment(0u, &segLen, kIOMemoryMapperNone);
    void *va = d->getBytesNoCopy();
    if (!va || pa == 0ull || segLen < bytes || (pa & 0xFFFull) != 0ull ||
        pa >= 0x1000000000ull || tb376fc_imu_is_forbidden_pa(pa, bytes)) {
        d->complete();
        d->release();
        return false;
    }
    imuZeroMem(va, bytes);
    *outDesc = d;
    *outVa = va;
    *outPa = pa;
    return true;
}

static constexpr uint32_t kSmmuBankSharedCb11 = 11u; /* AudioP11 verified NS LPASS QTB CB11 */

static void checkImuSmmuCb11Faults(uint32_t *outSgfsr, uint32_t *outCbFsr) {
    if (outSgfsr) *outSgfsr = 0u;
    if (outCbFsr) *outCbFsr = 0u;
    if (!gImuRt.smmuVa || gImuRt.smmuPageSize < 0x1000ull) return;
    const uint64_t cbOff = (static_cast<uint64_t>(gImuRt.smmuGlobalPages) + kSmmuBankSharedCb11) * gImuRt.smmuPageSize;
    if (cbOff + gImuRt.smmuPageSize > tb376fc_imu_frpc::kSmmuSize) return;
    if (outSgfsr) *outSgfsr = imuSmmuRd32(0x048ull);
    if (outCbFsr) *outCbFsr = imuSmmuRd32(cbOff + 0x058ull);
}

static void imuCleanupSmmuResourcesOnFailure(void) {
    gImuRt.smmuVa = 0u;
    if (gImuRt.smmuMap) {
        gImuRt.smmuMap->release();
        gImuRt.smmuMap = nullptr;
    }
    if (gImuRt.smmuMem) {
        gImuRt.smmuMem->release();
        gImuRt.smmuMem = nullptr;
    }
    /* Only free dmaDesc if it was never mapped into AudioP11 CB11; once dmaIova != 0,
     * keep backing RAM pinned so CB11 PTEs can never alias freed memory. */
    if (gImuRt.dmaDesc && gImuRt.dmaIova == 0u) {
        gImuRt.dmaDesc->complete();
        gImuRt.dmaDesc->release();
        gImuRt.dmaDesc = nullptr;
        gImuRt.dmaVa = nullptr;
        gImuRt.dmaPa = 0ull;
    }
}

static bool initAndBindImuSmmuOnCb11(void) {
    if (gImuRt.smmuReady) return true;
    if (gImuRt.smmuFailed) return false;
    if (&tb376fc_audio_lpass_smmu_map_dma == nullptr) {
        gImuRt.smmuFailed = true;
        return false;
    }

    if (!gImuRt.dmaDesc) {
        void *dmaVaRaw = nullptr;
        if (!imuAllocContig36(tb376fc_imu_frpc::kSmmuDmaBytes, &gImuRt.dmaDesc, &dmaVaRaw, &gImuRt.dmaPa)) {
            gImuRt.smmuFailed = true;
            IOLog("[tb376fc-imu] smmu_cb11 dma alloc failed\n");
            return false;
        }
        gImuRt.dmaVa = static_cast<uint8_t *>(dmaVaRaw);
    }

    /* Map 256 KiB DMA buffer into AudioP11's verified NS CB11 (zero CB13/TZ access!) */
    if (gImuRt.dmaIova == 0u) {
        uint32_t iova = 0u;
        const int mrc = tb376fc_audio_lpass_smmu_map_dma(gImuRt.dmaPa, tb376fc_imu_frpc::kSmmuDmaBytes, &iova);
        if (mrc != 0 || iova == 0u) {
            if (++gImuRt.smmuRetries >= 60u) {
                gImuRt.smmuFailed = true;
                imuCleanupSmmuResourcesOnFailure();
                IOLog("[tb376fc-imu] smmu_cb11 map_dma fail rc=%d\n", mrc);
            }
            return false;
        }
        gImuRt.dmaIova = iova;
        imuCacheCleanInv(gImuRt.dmaVa, tb376fc_imu_frpc::kSmmuDmaBytes);
    }

    if (!gImuRt.smmuMem) {
        gImuRt.smmuMem = IODeviceMemory::withRange(
            static_cast<IOPhysicalAddress>(tb376fc_imu_frpc::kSmmuBase),
            static_cast<IOPhysicalLength>(tb376fc_imu_frpc::kSmmuSize));
        if (!gImuRt.smmuMem) {
            gImuRt.smmuFailed = true;
            imuCleanupSmmuResourcesOnFailure();
            return false;
        }
        gImuRt.smmuMap = gImuRt.smmuMem->map(kIOMapAnywhere | kIOMapInhibitCache);
        if (!gImuRt.smmuMap) {
            gImuRt.smmuFailed = true;
            imuCleanupSmmuResourcesOnFailure();
            return false;
        }
        gImuRt.smmuVa = static_cast<uintptr_t>(gImuRt.smmuMap->getVirtualAddress());
    }
    if (!gImuRt.smmuVa) {
        gImuRt.smmuFailed = true;
        imuCleanupSmmuResourcesOnFailure();
        return false;
    }

    /* Read ONLY verified NS GR0 registers (SCR0/IDR0/IDR1/SGFSR/SMR/S2CR); NEVER touch CB13! */
    const uint32_t scr0 = imuSmmuRd32(0x000ull);
    const uint32_t idr0 = imuSmmuRd32(0x020ull);
    const uint32_t idr1 = imuSmmuRd32(0x024ull);
    const uint32_t sgfsr0 = imuSmmuRd32(0x048ull);
    const uint32_t numSmrg = idr0 & 0xFFu;
    const uint32_t exidsCap = (idr0 >> 8) & 1u;
    const uint32_t exids = (exidsCap != 0u && (scr0 & (1u << 3)) != 0u) ? 1u : 0u;
    gImuRt.smmuPageSize = UINT64_C(1) << (((idr1 & (1u << 31)) != 0u) ? 16u : 12u);
    gImuRt.smmuGlobalPages = 1u << (((idr1 >> 28) & 7u) + 1u);
    if (numSmrg <= 16u || sgfsr0 != 0u) {
        gImuRt.smmuFailed = true;
        imuCleanupSmmuResourcesOnFailure();
        IOLog("[tb376fc-imu] smmu_cb11 gr0 bad smrg=%u sgfsr=0x%x\n",
              static_cast<unsigned>(numSmrg), static_cast<unsigned>(sgfsr0));
        return false;
    }

    /* Bind compute-cb@2 SIDs (<0x1004 0x80>, <0x1044 0x20>) via two FREE GR0 SMR slots -> CB11.
     * Pass 1 scans ALL 0..numSmrg-1 for existing exact or overlapping SMR matches first so we
     * never install a duplicate/overlapping entry (which raises ARM SMMUv2 SGFSR.SMC).
     * Pass 2 allocates free unlocked slots from 55..9. */
    const uint32_t sids[2] = { tb376fc_imu_frpc::kSmmuSidSns0, tb376fc_imu_frpc::kSmmuSidSns1 };
    const uint32_t msks[2] = { tb376fc_imu_frpc::kSmmuMaskSns0, tb376fc_imu_frpc::kSmmuMaskSns1 };
    const uint32_t sidFieldMask = (exids != 0u) ? 0xFFFFu : 0x7FFFu;
    int32_t slot[2] = {-1, -1};

    for (uint32_t k = 0u; k < 2u; ++k) {
        const uint32_t wantSid = sids[k] & sidFieldMask;
        const uint32_t wantMsk = msks[k] & sidFieldMask;
        for (uint32_t s = 0u; s < numSmrg; ++s) {
            const int32_t si = static_cast<int32_t>(s);
            const uint32_t smr = imuSmmuRd32(0x800ull + 4ull * s);
            const uint32_t s2cr = imuSmmuRd32(0xC00ull + 4ull * s);
            const bool valid = (exids != 0u) ? ((s2cr & (1u << 10)) != 0u) : ((smr & (1u << 31)) != 0u);
            if (!valid) continue;
            const uint32_t id = smr & sidFieldMask;
            const uint32_t msk = (smr >> 16) & sidFieldMask;
            if (id == wantSid && msk == wantMsk) {
                if (imuSmrSlotLocked(si) || si == slot[0] || slot[k] >= 0) {
                    gImuRt.smmuFailed = true;
                    imuCleanupSmmuResourcesOnFailure();
                    IOLog("[tb376fc-imu] smmu_cb11 conflicting exact smr slot=%d k=%u\n",
                          static_cast<int>(si), static_cast<unsigned>(k));
                    return false;
                }
                slot[k] = si;
                continue;
            }
            if (((id ^ wantSid) & ~(msk | wantMsk) & sidFieldMask) == 0u) {
                gImuRt.smmuFailed = true;
                imuCleanupSmmuResourcesOnFailure();
                IOLog("[tb376fc-imu] smmu_cb11 overlapping smr slot=%d id=0x%x msk=0x%x want=0x%x/0x%x\n",
                      static_cast<int>(si), static_cast<unsigned>(id), static_cast<unsigned>(msk),
                      static_cast<unsigned>(wantSid), static_cast<unsigned>(wantMsk));
                return false;
            }
        }
    }

    const uint32_t scanTop = (numSmrg > 56u) ? 56u : numSmrg;
    for (uint32_t k = 0u; k < 2u; ++k) {
        if (slot[k] >= 0) continue;
        for (uint32_t s = scanTop; s > 8u; ) {
            --s;
            const int32_t si = static_cast<int32_t>(s);
            if (imuSmrSlotLocked(si) || si == slot[0] || si == slot[1]) continue;
            const uint32_t smr = imuSmmuRd32(0x800ull + 4ull * s);
            const uint32_t s2cr = imuSmmuRd32(0xC00ull + 4ull * s);
            const bool valid = (exids != 0u) ? ((s2cr & (1u << 10)) != 0u) : ((smr & (1u << 31)) != 0u);
            if (!valid) {
                slot[k] = si;
                break;
            }
        }
    }
    if (slot[0] < 0 || slot[1] < 0 || slot[0] == slot[1]) {
        gImuRt.smmuFailed = true;
        imuCleanupSmmuResourcesOnFailure();
        IOLog("[tb376fc-imu] smmu_cb11 no free smr slots (%d,%d)\n",
              static_cast<int>(slot[0]), static_cast<int>(slot[1]));
        return false;
    }

    for (uint32_t k = 0u; k < 2u; ++k) {
        const uint32_t sl = static_cast<uint32_t>(slot[k]);
        const uint32_t smrVal = exids
            ? (((msks[k] & 0xFFFFu) << 16) | (sids[k] & 0xFFFFu))
            : ((1u << 31) | ((msks[k] & 0x7FFFu) << 16) | (sids[k] & 0x7FFFu));
        const uint32_t s2crVal = (exids ? (1u << 10) : 0u) | kSmmuBankSharedCb11;
        if (imuSmmuRd32(0x800ull + 4ull * sl) == smrVal &&
            imuSmmuRd32(0xC00ull + 4ull * sl) == s2crVal) {
            continue;
        }
        if (exids != 0u) {
            /* QSMMU-500 EXID order: disable EXIDVALID -> write SMR -> enable EXIDVALID. */
            imuSmmuWr32(0xC00ull + 4ull * sl, kSmmuBankSharedCb11);
            imuSmmuWr32(0x800ull + 4ull * sl, smrVal);
            imuSmmuWr32(0xC00ull + 4ull * sl, s2crVal);
        } else {
            /* ARM SMMUv2 order: disable SMR.VALID -> write S2CR -> enable SMR.VALID. */
            imuSmmuWr32(0x800ull + 4ull * sl, 0u);
            imuSmmuWr32(0xC00ull + 4ull * sl, s2crVal);
            imuSmmuWr32(0x800ull + 4ull * sl, smrVal);
        }
    }

    uint32_t sgfsr = 0u, cbFsr = 0u;
    checkImuSmmuCb11Faults(&sgfsr, &cbFsr);
    gImuRt.smmuReady = (sgfsr == 0u && (cbFsr & 0xC00001FEu) == 0u);
    gImuRt.smmuFailed = !gImuRt.smmuReady;
    if (gImuRt.smmuFailed) {
        imuCleanupSmmuResourcesOnFailure();
    }
    IOLog("[tb376fc-imu] smmu_cb11 ok=%u slots=(%d,%d) exids=%u iova=0x%x sgfsr=0x%x fsr=0x%x\n",
          gImuRt.smmuReady ? 1u : 0u, static_cast<int>(slot[0]), static_cast<int>(slot[1]),
          static_cast<unsigned>(exids), static_cast<unsigned>(gImuRt.dmaIova),
          static_cast<unsigned>(sgfsr), static_cast<unsigned>(cbFsr));
    return gImuRt.smmuReady;
}

/* DMA layout inside 256 KiB buffer (IOVA 0x81000000):
 *   Slot 0 (Listener next2): meta=0x00000, in0=0x01000, in1=0x02000(36K), out0=0x0B000, out1=0x0C000(36K)
 *   Slot 1 (Control RPCs):   meta=0x20000, in0=0x21000, in1=0x22000,      out0=0x23000, out1=0x24000 */
static constexpr uint32_t kSlot0MetaOff = 0x00000u;
static constexpr uint32_t kSlot0In0Off  = 0x01000u;
static constexpr uint32_t kSlot0In1Off  = 0x02000u;
static constexpr uint32_t kSlot0Out0Off = 0x0B000u;
static constexpr uint32_t kSlot0Out1Off = 0x0C000u;
static constexpr uint32_t kSlot0BufCap  = 0x09000u; /* 36 KiB */
static constexpr uint32_t kSlot1MetaOff = 0x20000u;
static constexpr uint32_t kSlot1In0Off  = 0x21000u;
static constexpr uint32_t kSlot1In1Off  = 0x22000u;
static constexpr uint32_t kSlot1Out0Off = 0x23000u;
static constexpr uint32_t kSlot1Out1Off = 0x24000u;

static uint64_t frpcSendInvokeSlot(
    uint32_t metaOff, uint32_t flushLen, uint32_t pid, uint32_t tid,
    uint32_t handle, uint32_t sc,
    const tb376fc_imu_frpc::BufDesc *bufs, uint32_t bufCount) {
    const uint64_t ctx = tb376fc_imu_frpc::makeSensorsCtx(++gImuRt.frpcNextSeq);
    uint8_t msg[tb376fc_imu_frpc::kSmqMsgBytes];
    if (!tb376fc_imu_frpc::buildSmqInvoke(
            gImuRt.dmaVa + metaOff, gImuRt.dmaIova + metaOff,
            pid, tid, ctx, handle, sc, bufs, bufCount, msg)) {
        return 0ull;
    }
    imuCacheCleanInv(gImuRt.dmaVa + metaOff, flushLen);
    int rc = -1;
    for (uint32_t tries = 0u; tries < 5u; ++tries) {
        rc = tb376fc_audio_mux_glink_send(gImuRt.fastrpcLcid, msg, sizeof(msg));
        if (rc == 0) return ctx;
        IOSleep(5u);
    }
    IOLog("[tb376fc-imu] frpc tx fail rc=%d h=0x%x sc=0x%x\n",
          rc, static_cast<unsigned>(handle), static_cast<unsigned>(sc));
    return 0ull;
}

static bool frpcPostListenerNext2(uint32_t prevCtx, int32_t prevResult, uint32_t outBufsLen) {
    uint8_t *in0 = gImuRt.dmaVa + kSlot0In0Off;
    tb376fc_imu_frpc::wr32(in0 + 0u, prevCtx);
    tb376fc_imu_frpc::wr32(in0 + 4u, static_cast<uint32_t>(prevResult));
    tb376fc_imu_frpc::wr32(in0 + 8u, outBufsLen);
    tb376fc_imu_frpc::wr32(in0 + 12u, kSlot0BufCap);
    imuZeroMem(gImuRt.dmaVa + kSlot0Out0Off, 16u);

    tb376fc_imu_frpc::BufDesc b[4] = {
        { gImuRt.dmaIova + kSlot0In0Off,  16u },
        { gImuRt.dmaIova + kSlot0In1Off,  outBufsLen },
        { gImuRt.dmaIova + kSlot0Out0Off, 16u },
        { gImuRt.dmaIova + kSlot0Out1Off, kSlot0BufCap },
    };
    const uint32_t hdl = (gImuRt.frpcListVer == 1u)
        ? tb376fc_imu_frpc::kHandleListener1
        : tb376fc_imu_frpc::kHandleListener;
    const uint32_t sc = (gImuRt.frpcListVer == 1u)
        ? tb376fc_imu_frpc::kScListener1Next2
        : tb376fc_imu_frpc::kScListenerNext2;
    const uint64_t ctx = frpcSendInvokeSlot(
        kSlot0MetaOff, 0x15000u,
        tb376fc_imu_frpc::kClientPid, tb376fc_imu_frpc::kTidListener,
        hdl, sc, b, 4u);
    if (ctx == 0ull) return false;
    gImuRt.frpcListCtx = ctx;
    return true;
}

static bool frpcSendRemotectlOpen(uint32_t ver, const char *uri) {
    const uint32_t len = static_cast<uint32_t>(imuStrLen(uri)) + 1u;
    uint8_t *in0 = gImuRt.dmaVa + kSlot1In0Off;
    uint8_t *in1 = gImuRt.dmaVa + kSlot1In1Off;
    tb376fc_imu_frpc::wr32(in0 + 0u, len);
    tb376fc_imu_frpc::wr32(in0 + 4u, 255u);
    imuZeroMem(in1, 256u);
    imuCopyMem(in1, uri, len);
    imuZeroMem(gImuRt.dmaVa + kSlot1Out0Off, 16u);
    imuZeroMem(gImuRt.dmaVa + kSlot1Out1Off, 256u);

    tb376fc_imu_frpc::BufDesc b[4] = {
        { gImuRt.dmaIova + kSlot1In0Off,  8u },
        { gImuRt.dmaIova + kSlot1In1Off,  len },
        { gImuRt.dmaIova + kSlot1Out0Off, 8u },
        { gImuRt.dmaIova + kSlot1Out1Off, 255u },
    };
    const uint32_t hdl = (ver == 1u)
        ? tb376fc_imu_frpc::kHandleRemotectl1
        : tb376fc_imu_frpc::kHandleRemotectl;
    const uint32_t sc = (ver == 1u)
        ? tb376fc_imu_frpc::kScRemotectl1Open
        : tb376fc_imu_frpc::kScRemotectlOpen;
    const uint64_t ctx = frpcSendInvokeSlot(
        kSlot1MetaOff, 0x6000u,
        tb376fc_imu_frpc::kClientPid, tb376fc_imu_frpc::kTidCtrl,
        hdl, sc, b, 4u);
    if (ctx == 0ull) return false;
    gImuRt.frpcCtrlCtx = ctx;
    return true;
}

static bool pollAdspFastRpcSlice(void) {
    if (&tb376fc_audio_mux_is_ready == nullptr ||
        &tb376fc_audio_mux_glink_open == nullptr ||
        &tb376fc_audio_mux_glink_send == nullptr ||
        &tb376fc_audio_mux_glink_recv == nullptr) {
        return false;
    }
    if (!tb376fc_audio_mux_is_ready()) return false;
    if (gImuRt.frpcState == kFrpcFailed) return false;

    if (gImuRt.fastrpcLcid == 0u) {
        if (!gImuRt.fastrpcProbed) {
            gImuRt.fastrpcProbed = true;
            uint16_t flcid = 0u;
            const int frc = tb376fc_audio_mux_glink_open("fastrpcglink-apps-dsp", 0u, &flcid);
            gImuRt.fastrpcLcid = (frc == 0) ? flcid : 0u;
            IOLog("[tb376fc-imu] fastrpc_glink rc=%d lcid=%u\n", frc, static_cast<unsigned>(flcid));
        }
        if (gImuRt.fastrpcLcid == 0u) return false;
    }

    if (!gImuRt.smmuReady) {
        if (!initAndBindImuSmmuOnCb11()) {
            if (gImuRt.smmuFailed) gImuRt.frpcState = kFrpcFailed;
            return false;
        }
        gImuAppsStd.init();
    }

    bool busy = false;
    const uint64_t frpcNowMs = imuNowMs();
    if (gImuRt.frpcState == kFrpcIdle) {
        if (gImuRt.frpcStartMs == 0ull) {
            gImuRt.frpcStartMs = frpcNowMs;
        }
        /* Step 1: INIT_ATTACH_SNS (pid=0 kernel invoke, handle=1, sc=0x00010000, in[0]={u32 clientPid}) */
        tb376fc_imu_frpc::wr32(gImuRt.dmaVa + kSlot1In0Off, tb376fc_imu_frpc::kClientPid);
        tb376fc_imu_frpc::BufDesc b[1] = {
            { gImuRt.dmaIova + kSlot1In0Off, 4u },
        };
        const uint64_t ctx = frpcSendInvokeSlot(
            kSlot1MetaOff, 0x3000u, 0u, tb376fc_imu_frpc::kTidCtrl,
            tb376fc_imu_frpc::kHandleInitAttach, tb376fc_imu_frpc::kScInitAttach, b, 1u);
        if (ctx != 0ull) {
            gImuRt.frpcCtrlCtx = ctx;
            gImuRt.frpcState = kFrpcWaitAttach;
            busy = true;
        } else if (frpcNowMs >= gImuRt.frpcStartMs + TB376FC_IMU_FRPC_HANDSHAKE_TIMEOUT_MS) {
            gImuRt.frpcState = kFrpcFailed;
            IOLog("[tb376fc-imu] frpc attach tx timeout -> failed\n");
        }
        return busy;
    }

    if (tb376fc_imu_frpc_handshake_timed_out(
            gImuRt.frpcState, gImuRt.frpcStartMs, frpcNowMs,
            TB376FC_IMU_FRPC_HANDSHAKE_TIMEOUT_MS) != 0) {
        IOLog("[tb376fc-imu] frpc handshake timeout st=%u -> failed\n",
              static_cast<unsigned>(gImuRt.frpcState));
        gImuRt.frpcCtrlCtx = 0ull;
        gImuRt.frpcState = kFrpcFailed;
        return false;
    }

    if (gImuRt.frpcListNeedRepost != 0u && gImuRt.frpcListCtx == 0ull) {
        if (frpcPostListenerNext2(
                gImuRt.frpcListPendingCtx, gImuRt.frpcListPendingRc, gImuRt.frpcListPendingOutLen)) {
            gImuRt.frpcListNeedRepost = 0u;
            gImuRt.frpcListRepostRetries = 0u;
            busy = true;
        } else if (++gImuRt.frpcListRepostRetries >= 20u) {
            gImuRt.frpcListNeedRepost = 0u;
            IOLog("[tb376fc-imu] frpc next2 repost exhausted\n");
            if (gImuRt.frpcState != kFrpcRunning) {
                gImuRt.frpcState = kFrpcFailed;
                return false;
            }
        }
    }

    for (uint32_t iter = 0u; iter < 16u; ++iter) {
        uint32_t rxLen = 0u;
        if (tb376fc_audio_mux_glink_recv(
                gImuRt.fastrpcLcid, 0u, gImuRt.frpcRxBuf, sizeof(gImuRt.frpcRxBuf), &rxLen) != 0 ||
            rxLen == 0u) {
            break;
        }
        busy = true;
        if (rxLen < tb376fc_imu_frpc::kSmqRspMinBytes) continue;
        uint64_t rspCtx = 0ull;
        int32_t rspRc = 0;
        if (!tb376fc_imu_frpc::parseSmqResponse(gImuRt.frpcRxBuf, rxLen, &rspCtx, &rspRc)) continue;
        if (rspCtx == 0xABCDABCDull) continue;

        /* Slot 0: adsp_listener_next2 reverse-RPC request from ADSP sensorspd */
        if (gImuRt.frpcListCtx != 0ull && rspCtx == gImuRt.frpcListCtx) {
            gImuRt.frpcListCtx = 0ull;
            if (rspRc != 0) {
                IOLog("[tb376fc-imu] frpc next2 err rc=%d (reposting)\n", static_cast<int>(rspRc));
                if (!frpcPostListenerNext2(0u, -1, 0u)) {
                    gImuRt.frpcListNeedRepost = 1u;
                    gImuRt.frpcListPendingCtx = 0u;
                    gImuRt.frpcListPendingRc = -1;
                    gImuRt.frpcListPendingOutLen = 0u;
                }
                continue;
            }
            imuCacheCleanInv(gImuRt.dmaVa + kSlot0Out0Off, 0xA000u);
            const uint8_t *o0 = gImuRt.dmaVa + kSlot0Out0Off;
            const uint32_t revCtx = tb376fc_imu_frpc::rd32(o0 + 0u);
            const uint32_t revHdl = tb376fc_imu_frpc::rd32(o0 + 4u);
            const uint32_t revSc  = tb376fc_imu_frpc::rd32(o0 + 8u);
            const uint32_t reqLen = tb376fc_imu_frpc::rd32(o0 + 12u);
            if (reqLen > gImuRt.frpcMaxReqLen) gImuRt.frpcMaxReqLen = reqLen;
            const uint32_t inLen  = (reqLen <= kSlot0BufCap) ? reqLen : kSlot0BufCap;
            uint32_t outBufsLen = 0u;
            const int32_t dispRc = gImuAppsStd.dispatch(
                revHdl, revSc, gImuRt.dmaVa + kSlot0Out1Off, inLen,
                gImuRt.dmaVa + kSlot0In1Off, kSlot0BufCap, &outBufsLen);
            const uint32_t replyOutLen = (dispRc == 0) ? outBufsLen : 0u;
            if (!frpcPostListenerNext2(revCtx, dispRc, replyOutLen)) {
                gImuRt.frpcListNeedRepost = 1u;
                gImuRt.frpcListPendingCtx = revCtx;
                gImuRt.frpcListPendingRc = dispRc;
                gImuRt.frpcListPendingOutLen = replyOutLen;
            }

            const uint32_t tc = gImuAppsStd.totalCalls;
            if (tc == 1u || tc == 25u || tc == 150u || tc == 500u || tc == 1000u ||
                (tc >= gImuRt.frpcLastLogCalls + 500u)) {
                gImuRt.frpcLastLogCalls = tc;
                IOLog("[tb376fc-imu] frpc apps_std calls=%u ok=%u miss=%u rd=%u st=%u dir=%u unk=%u\n",
                      static_cast<unsigned>(tc), static_cast<unsigned>(gImuAppsStd.openOk),
                      static_cast<unsigned>(gImuAppsStd.openMiss), static_cast<unsigned>(gImuAppsStd.readCalls),
                      static_cast<unsigned>(gImuAppsStd.statCalls), static_cast<unsigned>(gImuAppsStd.dirCalls),
                      static_cast<unsigned>(gImuAppsStd.unknownCalls));
            }
            continue;
        }

        /* Slot 1: Control handshake state machine */
        if (gImuRt.frpcCtrlCtx != 0ull && rspCtx == gImuRt.frpcCtrlCtx) {
            gImuRt.frpcCtrlCtx = 0ull;
            imuCacheCleanInv(gImuRt.dmaVa + kSlot1Out0Off, 0x2000u);
            if (gImuRt.frpcState == kFrpcWaitAttach) {
                IOLog("[tb376fc-imu] frpc attach rc=%d\n", static_cast<int>(rspRc));
                if (rspRc != 0) { gImuRt.frpcState = kFrpcFailed; break; }
                /* Match libsdsprpc.so: try adsp_listener1_init2 (h=7, sc=0x05000000) first, fallback h=3 */
                gImuRt.frpcListVer = 1u;
                const uint64_t ctx = frpcSendInvokeSlot(
                    kSlot1MetaOff, 0x1000u,
                    tb376fc_imu_frpc::kClientPid, tb376fc_imu_frpc::kTidCtrl,
                    tb376fc_imu_frpc::kHandleListener1, tb376fc_imu_frpc::kScListener1Init2, nullptr, 0u);
                if (ctx != 0ull) {
                    gImuRt.frpcCtrlCtx = ctx;
                    gImuRt.frpcState = kFrpcWaitInit2;
                } else {
                    gImuRt.frpcState = kFrpcFailed;
                    break;
                }
            } else if (gImuRt.frpcState == kFrpcWaitInit2) {
                IOLog("[tb376fc-imu] frpc init2 v=%u rc=%d (0x%x)\n",
                      static_cast<unsigned>(gImuRt.frpcListVer), static_cast<int>(rspRc),
                      static_cast<unsigned>(rspRc));
                if (rspRc != 0) {
                    if (gImuRt.frpcListVer == 1u) {
                        gImuRt.frpcListVer = 0u;
                        const uint64_t ctx = frpcSendInvokeSlot(
                            kSlot1MetaOff, 0x1000u,
                            tb376fc_imu_frpc::kClientPid, tb376fc_imu_frpc::kTidCtrl,
                            tb376fc_imu_frpc::kHandleListener, tb376fc_imu_frpc::kScListenerInit2, nullptr, 0u);
                        if (ctx != 0ull) { gImuRt.frpcCtrlCtx = ctx; }
                        else { gImuRt.frpcState = kFrpcFailed; }
                    } else {
                        gImuRt.frpcState = kFrpcFailed;
                    }
                    break;
                }
                /* Start Slot 0 listener BEFORE opening adsp_default_listener so ADSP can call back immediately! */
                if (!frpcPostListenerNext2(0u, -1, 0u)) {
                    gImuRt.frpcListNeedRepost = 1u;
                    gImuRt.frpcListPendingCtx = 0u;
                    gImuRt.frpcListPendingRc = -1;
                    gImuRt.frpcListPendingOutLen = 0u;
                }
                /* Match libssc_default_listener.so: try V1 remotectl1(h=8) + libadsp_default_listener1_skel.so first */
                gImuRt.frpcDlVer = 1u;
                if (frpcSendRemotectlOpen(
                        1u, "file:///libadsp_default_listener1_skel.so?adsp_default_listener1_skel_handle_invoke&_modver=1.0")) {
                    gImuRt.frpcState = kFrpcWaitOpenDl;
                } else {
                    gImuRt.frpcState = kFrpcFailed;
                    break;
                }
            } else if (gImuRt.frpcState == kFrpcWaitOpenDl) {
                const uint32_t dlH   = tb376fc_imu_frpc::rd32(gImuRt.dmaVa + kSlot1Out0Off + 0u);
                const int32_t  dlErr = static_cast<int32_t>(tb376fc_imu_frpc::rd32(gImuRt.dmaVa + kSlot1Out0Off + 4u));
                char dlStr[48];
                tb376fc_imu_apps_std::copyCStr(dlStr, sizeof(dlStr), gImuRt.dmaVa + kSlot1Out1Off, 47u);
                IOLog("[tb376fc-imu] frpc open_dl v=%u rc=%d h=0x%x dlerr=%d s=%s\n",
                      static_cast<unsigned>(gImuRt.frpcDlVer), static_cast<int>(rspRc),
                      static_cast<unsigned>(dlH), static_cast<int>(dlErr), dlStr[0] ? dlStr : "-");
                if (rspRc == 0 && dlErr == 0) {
                    gImuRt.frpcDlHandle = dlH;
                    const uint32_t regSc = (gImuRt.frpcDlVer == 1u)
                        ? tb376fc_imu_frpc::kScDefaultRegV1
                        : tb376fc_imu_frpc::kScDefaultRegV0;
                    const uint64_t ctx = frpcSendInvokeSlot(
                        kSlot1MetaOff, 0x1000u,
                        tb376fc_imu_frpc::kClientPid, tb376fc_imu_frpc::kTidCtrl,
                        dlH, regSc, nullptr, 0u);
                    if (ctx != 0ull) {
                        gImuRt.frpcCtrlCtx = ctx;
                        gImuRt.frpcState = kFrpcWaitRegDl;
                    } else {
                        gImuRt.frpcState = kFrpcFailed;
                        break;
                    }
                } else if (gImuRt.frpcDlVer == 1u) {
                    gImuRt.frpcDlVer = 0u;
                    if (!frpcSendRemotectlOpen(0u, "adsp_default_listener")) {
                        gImuRt.frpcState = kFrpcFailed;
                        break;
                    }
                } else {
                    gImuRt.frpcState = kFrpcFailed;
                }
            } else if (gImuRt.frpcState == kFrpcWaitRegDl) {
                IOLog("[tb376fc-imu] frpc reg_dl v=%u rc=%d (SSCRPCD UP)\n",
                      static_cast<unsigned>(gImuRt.frpcDlVer), static_cast<int>(rspRc));
                gImuRt.frpcUpMs = imuNowMs();
                gImuRt.frpcState = (rspRc == 0) ? kFrpcRunning : kFrpcFailed;
            }
        }
    }

    if (gImuRt.frpcState == kFrpcRunning && gImuRt.frpcUpMs != 0ull && gImuRt.frpcDiagStage < 2u) {
        const uint64_t upAge = imuNowMs() - gImuRt.frpcUpMs;
        const bool fire0 = (gImuRt.frpcDiagStage == 0u && upAge >= 3000ull);
        const bool fire1 = (gImuRt.frpcDiagStage == 1u && upAge >= 10000ull && !gImuRt.qrtr.accel_suid.valid);
        if (fire0 || fire1) {
            ++gImuRt.frpcDiagStage;
            uint32_t sgfsr = 0u, cbFsr = 0u;
            checkImuSmmuCb11Faults(&sgfsr, &cbFsr);
            IOLog("[tb376fc-imu] frpc sum#%u calls=%u ok=%u miss=%u rd=%u st=%u dir=%u unk=%u\n",
                  static_cast<unsigned>(gImuRt.frpcDiagStage),
                  static_cast<unsigned>(gImuAppsStd.totalCalls), static_cast<unsigned>(gImuAppsStd.openOk),
                  static_cast<unsigned>(gImuAppsStd.openMiss), static_cast<unsigned>(gImuAppsStd.readCalls),
                  static_cast<unsigned>(gImuAppsStd.statCalls), static_cast<unsigned>(gImuAppsStd.dirCalls),
                  static_cast<unsigned>(gImuAppsStd.unknownCalls));
            IOLog("[tb376fc-imu] frpc diag mod=%.32s unk=(%x,%x) req=%u fsr=%x\n",
                  gImuAppsStd.lastModName[0] ? gImuAppsStd.lastModName : "-",
                  static_cast<unsigned>(gImuAppsStd.lastUnknownHandle),
                  static_cast<unsigned>(gImuAppsStd.lastUnknownSc),
                  static_cast<unsigned>(gImuRt.frpcMaxReqLen),
                  static_cast<unsigned>(cbFsr));
            if (gImuAppsStd.openMiss > 0u) {
                IOLog("[tb376fc-imu] frpc miss m1=%.48s m2=%.48s\n",
                      gImuAppsStd.firstMissPath[0] ? gImuAppsStd.firstMissPath : "-",
                      gImuAppsStd.lastMissPath[0] ? gImuAppsStd.lastMissPath : "-");
            }
        }
    }
    return busy;
}

static void sendOneQshSuidQuery(const char *dtype) {
    if (!gImuRt.qrtr.sns_client_found || gImuRt.ipcrtrLcid == 0u || !dtype) return;
    uint8_t qmi[160], pkt[256];
    const size_t qlen = tb376fc_imu_qsh_build_suid_req(
        ++gImuRt.qrtr.qmi_txn_id, dtype, qmi, sizeof(qmi));
    const size_t plen = tb376fc_imu_qrtr_pack(
        gImuRt.qrtr.hdr_ver, TB376FC_IMU_QRTR_LOCAL_NODE,
        TB376FC_IMU_QRTR_LOCAL_PORT, gImuRt.qrtr.sns_node, gImuRt.qrtr.sns_port,
        TB376FC_IMU_QRTR_CMD_DATA, qmi, qlen, pkt, sizeof(pkt));
    if (plen > 0u) {
        (void)tb376fc_audio_mux_glink_send(gImuRt.ipcrtrLcid, pkt, static_cast<uint32_t>(plen));
    }
}

static void sendQshSuidQueries(void) {
    if (!gImuRt.qrtr.sns_client_found || gImuRt.ipcrtrLcid == 0u) return;
    // Goodix GS6155 ambient_light ALREADY carries calibrated lux (f0) + CCT in Kelvin (f1).
    static const char *const kTypes[5] = { "accel", "gyro", "hall", "ambient_light", "registry" };
    for (uint32_t i = 0u; i < 5u; ++i) {
        sendOneQshSuidQuery(kTypes[i]);
        IOSleep(10u);
    }
    gImuRt.lastSuidReqMs = imuNowMs();
}

static void pollAdspQshQrtrSlice(void) {
    if (&tb376fc_audio_mux_is_ready == nullptr ||
        &tb376fc_audio_mux_glink_open == nullptr ||
        &tb376fc_audio_mux_glink_send == nullptr ||
        &tb376fc_audio_mux_glink_recv == nullptr) {
        return;
    }
    if (!tb376fc_audio_mux_is_ready()) return;

    if (gImuRt.ipcrtrLcid == 0u) {
        uint16_t lcid = 0u;
        if (tb376fc_audio_mux_glink_open(TB376FC_IMU_GLINK_CH_IPCRTR, 0u, &lcid) == 0 && lcid != 0u) {
            gImuRt.ipcrtrLcid = lcid;
            IOLog("[tb376fc-imu] ADSP GLINK IPCRTR open lcid=%u\n", static_cast<unsigned>(lcid));
            uint8_t hello[64];
            const size_t hlen = tb376fc_imu_qrtr_build_ctrl_hello(1u, hello, sizeof(hello));
            if (hlen > 0u) {
                (void)tb376fc_audio_mux_glink_send(lcid, hello, static_cast<uint32_t>(hlen));
                gImuRt.qrtr.tx_packets += 1u;
            }
            uint8_t lkp[64];
            const size_t llen = tb376fc_imu_qrtr_build_ctrl_lookup(
                1u, TB376FC_IMU_QMI_SVC_SNS_CLIENT, 0u, lkp, sizeof(lkp));
            if (llen > 0u) {
                (void)tb376fc_audio_mux_glink_send(lcid, lkp, static_cast<uint32_t>(llen));
                gImuRt.qrtr.tx_packets += 1u;
            }
        }
        return;
    }

    /* Once sscrpcd is UP, re-query SUIDs up to 3 times if accel SUID hasn't arrived yet */
    if (gImuRt.qrtr.sns_client_found && !gImuRt.qrtr.accel_suid.valid &&
        gImuRt.frpcState == kFrpcRunning && gImuRt.suidRetryCount < 3u) {
        const uint64_t nowMs = imuNowMs();
        if (nowMs >= gImuRt.frpcUpMs + 1000ull && nowMs >= gImuRt.lastSuidReqMs + 2500ull) {
            ++gImuRt.suidRetryCount;
            sendQshSuidQueries();
            IOLog("[tb376fc-imu] SUID re-query #%u after SSCRPCD UP\n",
                  static_cast<unsigned>(gImuRt.suidRetryCount));
        }
    }

    /* Independently re-query ambient_light & rgb after SSCRPCD UP if ALS SUID hasn't arrived yet */
    if (gImuRt.qrtr.sns_client_found && !gImuRt.qrtr.als_suid.valid &&
        gImuRt.frpcState == kFrpcRunning && gImuRt.alsRetryCount < 3u) {
        const uint64_t nowMs = imuNowMs();
        if (nowMs >= gImuRt.frpcUpMs + 2000ull && nowMs >= gImuRt.lastAlsReqMs + 3000ull) {
            ++gImuRt.alsRetryCount;
            gImuRt.lastAlsReqMs = nowMs;
            sendOneQshSuidQuery("ambient_light");
            IOLog("[tb376fc-als] SUID re-query #%u after SSCRPCD UP\n",
                  static_cast<unsigned>(gImuRt.alsRetryCount));
        }
    }

    /* If ambient_light subscribed via ON_CHANGE (514) produced 0 events after 3.5s, fallback to 2 Hz streaming (513) */
    if (gImuRt.qrtr.als_suid.valid && gImuRt.qrtr.als_subscribed && !gImuRt.qrtr.als_fallback_sent &&
        gImuRt.qrtr.als_events_decoded == 0u && gImuRt.alsSubMs != 0ull &&
        imuNowMs() >= gImuRt.alsSubMs + 3500ull) {
        gImuRt.qrtr.als_fallback_sent = 1u;
        uint8_t qmi[160], pkt[256];
        const size_t qlen = tb376fc_imu_qsh_build_sensor_cfg_req(
            ++gImuRt.qrtr.qmi_txn_id, gImuRt.qrtr.als_suid.lo, gImuRt.qrtr.als_suid.hi,
            TB376FC_QSH_FLOAT32_2HZ, qmi, sizeof(qmi));
        const size_t plen = tb376fc_imu_qrtr_pack(
            gImuRt.qrtr.hdr_ver, TB376FC_IMU_QRTR_LOCAL_NODE,
            TB376FC_IMU_QRTR_LOCAL_PORT, gImuRt.qrtr.sns_node, gImuRt.qrtr.sns_port,
            TB376FC_IMU_QRTR_CMD_DATA, qmi, qlen, pkt, sizeof(pkt));
        if (plen > 0u) {
            (void)tb376fc_audio_mux_glink_send(gImuRt.ipcrtrLcid, pkt, static_cast<uint32_t>(plen));
            IOLog("[tb376fc-als] fallback streaming cfg 2Hz sent\n");
        }
    }

    const uint32_t maxMsgs = gImuRt.hallResumeDrainActive
        ? TB376FC_IMU_QRTR_RX_SLICE_RESUME
        : TB376FC_IMU_QRTR_RX_SLICE_NORMAL;
    uint32_t rxCount = 0u;
    uint32_t hallBurstCount = 0u;
    uint8_t  hallLastClosed = 0u;

    for (uint32_t n = 0u; n < maxMsgs; ++n) {
        uint32_t rxLen = 0u;
        if (tb376fc_audio_mux_glink_recv(gImuRt.ipcrtrLcid, 0u, gImuRt.rxBuf, sizeof(gImuRt.rxBuf), &rxLen) != 0 || rxLen == 0u) {
            break;
        }
        rxCount += 1u;
        gImuRt.qrtr.rx_packets += 1u;
        uint8_t ver = 1u;
        uint32_t pktType = 0u, sNode = 0u, sPort = 0u, dNode = 0u, dPort = 0u;
        bool confirmRx = false;
        const uint8_t *pl = nullptr;
        size_t plLen = 0u;
        if (tb376fc_imu_qrtr_unpack(gImuRt.rxBuf, rxLen, &ver, &pktType, &sNode, &sPort, &dNode, &dPort,
                                         &confirmRx, &pl, &plLen) != TB376FC_IMU_OK) {
            continue;
        }
        gImuRt.qrtr.hdr_ver = ver;

        if (pktType == TB376FC_IMU_QRTR_CMD_HELLO) {
            gImuRt.qrtr.hello_seen = 1u;
        } else if (pktType == TB376FC_IMU_QRTR_CMD_NEW_LOOKUP && plLen >= 20u) {
            static uint32_t sLkpLogCnt = 0u;
            if (sLkpLogCnt < 6u) {
                ++sLkpLogCnt;
                IOLog("[tb376fc-imu] qrtr lookup svc=0x%x vi=0x%x n=%u p=%u\n",
                      static_cast<unsigned>(rdLe32(pl + 4u)), static_cast<unsigned>(rdLe32(pl + 8u)),
                      static_cast<unsigned>(rdLe32(pl + 12u)), static_cast<unsigned>(rdLe32(pl + 16u)));
            }
        } else if (pktType == TB376FC_IMU_QRTR_CMD_NEW_SERVER && plLen >= 20u) {
            const uint32_t svc     = rdLe32(pl + 4u);
            const uint32_t verInst = rdLe32(pl + 8u);
            const uint32_t node    = rdLe32(pl + 12u);
            const uint32_t port    = rdLe32(pl + 16u);
            if (svc == TB376FC_IMU_QMI_SVC_SNS_CLIENT && !gImuRt.qrtr.sns_client_found) {
                gImuRt.qrtr.sns_client_found = 1u;
                gImuRt.qrtr.sns_node         = node;
                gImuRt.qrtr.sns_port         = port;
                gImuRt.qrtr.sns_ver_inst     = verInst;
                if (IOLock *lk = __atomic_load_n(&gImuRt.lock, __ATOMIC_ACQUIRE)) {
                    IOLockLock(lk);
                    gImuRt.stats.qrtr_sns_found = 1u;
                    IOLockUnlock(lk);
                }
                __atomic_store_n(&tb376fc_imu_qrtr_sns_found, 1u, __ATOMIC_RELEASE);
                IOLog("[tb376fc-imu] QRTR SNS_CLIENT svc=0x190 node=%u port=%u v=%u\n",
                      static_cast<unsigned>(node), static_cast<unsigned>(port), static_cast<unsigned>(ver));
                sendQshSuidQueries();
            }
        } else if (pktType == TB376FC_IMU_QRTR_CMD_DATA && plLen >= 7u) {
            if (confirmRx) {
                uint8_t rtx[64];
                const size_t rlen = tb376fc_imu_qrtr_build_ctrl_resume_tx(
                    ver, dNode, dPort, sNode, TB376FC_IMU_QRTR_PORT_CTRL, rtx, sizeof(rtx));
                if (rlen > 0u) (void)tb376fc_audio_mux_glink_send(gImuRt.ipcrtrLcid, rtx, static_cast<uint32_t>(rlen));
            }
            Tb376fcImuSample samp;
            imuZeroMem(&samp, sizeof(samp));
            bool gotSuid = false, gotSample = false;
            const int qrc = tb376fc_imu_qsh_parse_qmi_ind(pl, plLen, &gImuRt.qrtr, &samp, &gotSuid, &gotSample);
            static uint32_t sQmiLogCnt = 0u;
            if (sQmiLogCnt < 6u || gotSuid) {
                ++sQmiLogCnt;
                const uint32_t w0 = (plLen >= 11u) ? rdLe32(pl + 7u)  : 0u;
                const uint32_t w1 = (plLen >= 27u) ? rdLe32(pl + 23u) : 0u;
                const uint32_t w2 = (plLen >= 47u) ? rdLe32(pl + 43u) : 0u;
                const uint32_t w3 = (plLen >= 67u) ? rdLe32(pl + 63u) : 0u;
                IOLog("[tb376fc-imu] qmi rx#%u t=%u id=0x%x len=%u rc=%d suid=%u w=(%08x,%08x,%08x,%08x)\n",
                      static_cast<unsigned>(sQmiLogCnt), static_cast<unsigned>(pl[0]),
                      static_cast<unsigned>(rdLe16(pl + 3u)), static_cast<unsigned>(plLen),
                      qrc, gotSuid ? 1u : 0u,
                      static_cast<unsigned>(w0), static_cast<unsigned>(w1),
                      static_cast<unsigned>(w2), static_cast<unsigned>(w3));
            }
            if (qrc == TB376FC_IMU_OK) {
                if (gotSuid && gImuRt.qrtr.accel_suid.valid && !gImuRt.qrtr.accel_subscribed) {
                    uint8_t qmi[160], pkt[256];
                    const size_t qlen = tb376fc_imu_qsh_build_sensor_cfg_req(
                        ++gImuRt.qrtr.qmi_txn_id, gImuRt.qrtr.accel_suid.lo, gImuRt.qrtr.accel_suid.hi,
                        TB376FC_QSH_FLOAT32_20HZ, qmi, sizeof(qmi));
                    const size_t plen = tb376fc_imu_qrtr_pack(ver, TB376FC_IMU_QRTR_LOCAL_NODE,
                        TB376FC_IMU_QRTR_LOCAL_PORT, gImuRt.qrtr.sns_node, gImuRt.qrtr.sns_port,
                        TB376FC_IMU_QRTR_CMD_DATA, qmi, qlen, pkt, sizeof(pkt));
                    if (plen > 0u) {
                        (void)tb376fc_audio_mux_glink_send(gImuRt.ipcrtrLcid, pkt, static_cast<uint32_t>(plen));
                        gImuRt.qrtr.accel_subscribed = 1u;
                        IOLog("[tb376fc-imu] subscribed accel SUID 20Hz lo=0x%llx\n",
                              static_cast<unsigned long long>(gImuRt.qrtr.accel_suid.lo));
                    }
                }
                if (gotSuid && gImuRt.qrtr.gyro_suid.valid && !gImuRt.qrtr.gyro_subscribed) {
                    uint8_t qmi[160], pkt[256];
                    const size_t qlen = tb376fc_imu_qsh_build_sensor_cfg_req(
                        ++gImuRt.qrtr.qmi_txn_id, gImuRt.qrtr.gyro_suid.lo, gImuRt.qrtr.gyro_suid.hi,
                        TB376FC_QSH_FLOAT32_20HZ, qmi, sizeof(qmi));
                    const size_t plen = tb376fc_imu_qrtr_pack(ver, TB376FC_IMU_QRTR_LOCAL_NODE,
                        TB376FC_IMU_QRTR_LOCAL_PORT, gImuRt.qrtr.sns_node, gImuRt.qrtr.sns_port,
                        TB376FC_IMU_QRTR_CMD_DATA, qmi, qlen, pkt, sizeof(pkt));
                    if (plen > 0u) {
                        (void)tb376fc_audio_mux_glink_send(gImuRt.ipcrtrLcid, pkt, static_cast<uint32_t>(plen));
                        gImuRt.qrtr.gyro_subscribed = 1u;
                        IOLog("[tb376fc-imu] subscribed gyro SUID 20Hz\n");
                    }
                }
                if (gotSuid && gImuRt.qrtr.als_suid.valid && !gImuRt.qrtr.als_subscribed) {
                    uint8_t qmi[160], pkt[256];
                    const size_t qlen = tb376fc_imu_qsh_build_on_change_cfg_req(
                        ++gImuRt.qrtr.qmi_txn_id, gImuRt.qrtr.als_suid.lo, gImuRt.qrtr.als_suid.hi,
                        qmi, sizeof(qmi));
                    const size_t plen = tb376fc_imu_qrtr_pack(ver, TB376FC_IMU_QRTR_LOCAL_NODE,
                        TB376FC_IMU_QRTR_LOCAL_PORT, gImuRt.qrtr.sns_node, gImuRt.qrtr.sns_port,
                        TB376FC_IMU_QRTR_CMD_DATA, qmi, qlen, pkt, sizeof(pkt));
                    if (plen > 0u) {
                        (void)tb376fc_audio_mux_glink_send(gImuRt.ipcrtrLcid, pkt, static_cast<uint32_t>(plen));
                        gImuRt.qrtr.als_subscribed = 1u;
                        gImuRt.alsSubMs = imuNowMs();
                        IOLog("[tb376fc-als] subscribed ambient_light SUID on-change lo=0x%llx\n",
                              static_cast<unsigned long long>(gImuRt.qrtr.als_suid.lo));
                    }
                }
                if (gotSuid && gImuRt.qrtr.hall_suid.valid && !gImuRt.qrtr.hall_subscribed) {
                    uint8_t qmi[160], pkt[256];
                    const size_t qlen = tb376fc_imu_qsh_build_on_change_cfg_req(
                        ++gImuRt.qrtr.qmi_txn_id, gImuRt.qrtr.hall_suid.lo, gImuRt.qrtr.hall_suid.hi,
                        qmi, sizeof(qmi));
                    const size_t plen = tb376fc_imu_qrtr_pack(ver, TB376FC_IMU_QRTR_LOCAL_NODE,
                        TB376FC_IMU_QRTR_LOCAL_PORT, gImuRt.qrtr.sns_node, gImuRt.qrtr.sns_port,
                        TB376FC_IMU_QRTR_CMD_DATA, qmi, qlen, pkt, sizeof(pkt));
                    if (plen > 0u) {
                        (void)tb376fc_audio_mux_glink_send(gImuRt.ipcrtrLcid, pkt, static_cast<uint32_t>(plen));
                        gImuRt.qrtr.hall_subscribed = 1u;
                        IOLog("[tb376fc-hall] subscribed QSH hall SUID on-change lo=0x%llx\n",
                              static_cast<unsigned long long>(gImuRt.qrtr.hall_suid.lo));
                    }
                }
                if (gotSuid && gImuRt.qrtr.rgb_suid.valid && !gImuRt.qrtr.rgb_subscribed) {
                    imuSendOnChangeSub(gImuRt.qrtr.rgb_suid);
                    gImuRt.qrtr.rgb_subscribed = 1u;
                    IOLog("[tb376fc-rgb] subscribed QSH rgb SUID on-change lo=0x%llx\n",
                          static_cast<unsigned long long>(gImuRt.qrtr.rgb_suid.lo));
                }
                if (gotSample && samp.has_accel &&
                    __atomic_load_n(&gImuRt.injectActive, __ATOMIC_ACQUIRE) == 0u) {
                    /* Convert Android QSH proper-acceleration (+Y Portrait, +X LandLeft, +Z FaceUp)
                     * to iPadOS Tb376fcSensorsAndPeripherals gravity (-Y Portrait, -X LandLeft, +Z FaceUp) */
                    const int32_t rxMg = samp.accel_ug[0] / 1000;
                    const int32_t ryMg = samp.accel_ug[1] / 1000;
                    const int32_t rzMg = samp.accel_ug[2] / 1000;
                    samp.accel_ug[0] = -samp.accel_ug[0];
                    samp.accel_ug[1] = -samp.accel_ug[1];
                    if (gImuRt.rawLogCount < 5u) {
                        ++gImuRt.rawLogCount;
                        IOLog("[tb376fc-imu] qsh raw=(%d,%d,%d)mg map=(%d,%d,%d)mg n=%u\n",
                              static_cast<int>(rxMg), static_cast<int>(ryMg), static_cast<int>(rzMg),
                              static_cast<int>(samp.accel_ug[0] / 1000),
                              static_cast<int>(samp.accel_ug[1] / 1000),
                              static_cast<int>(samp.accel_ug[2] / 1000),
                              static_cast<unsigned>(gImuRt.rawLogCount));
                    }
                    pushSampleToHid2(samp, false);
                }
                if (gotSample && samp.has_gyro && !samp.has_accel &&
                    __atomic_load_n(&gImuRt.injectActive, __ATOMIC_ACQUIRE) == 0u) {
                    /* Match (-x, -y, +z) body axis convention used for accel */
                    samp.gyro_mdps[0] = -samp.gyro_mdps[0];
                    samp.gyro_mdps[1] = -samp.gyro_mdps[1];
                    if (gImuRt.gyroLogCount < 3u) {
                        ++gImuRt.gyroLogCount;
                        IOLog("[tb376fc-imu] qsh gyro=(%d,%d,%d)mdps n=%u\n",
                              static_cast<int>(samp.gyro_mdps[0]),
                              static_cast<int>(samp.gyro_mdps[1]),
                              static_cast<int>(samp.gyro_mdps[2]),
                              static_cast<unsigned>(gImuRt.gyroLogCount));
                    }
                    pushSampleToHid2(samp, false);
                }
                if (gotSample && samp.has_rgb) {
                    uint32_t cx = 3324u, cy = 3410u, cctK = 5500u;
                    tb376fc_als_rgb_to_xy_cct(samp.rgb_raw[0], samp.rgb_raw[1], samp.rgb_raw[2], &cx, &cy, &cctK);
                    gImuRt.lastRgbCx = cx;
                    gImuRt.lastRgbCy = cy;
                    gImuRt.lastRgbCctK = cctK;
                    gImuRt.hasLiveRgb = 1u;
                    if (gImuRt.rgbLogCount < 6u) {
                        ++gImuRt.rgbLogCount;
                        IOLog("[tb376fc-rgb] rgb=(%u,%u,%u) cct=%uK xy=(%u,%u) n=%u\n",
                              static_cast<unsigned>(samp.rgb_raw[0]),
                              static_cast<unsigned>(samp.rgb_raw[1]),
                              static_cast<unsigned>(samp.rgb_raw[2]),
                              static_cast<unsigned>(cctK), static_cast<unsigned>(cx), static_cast<unsigned>(cy),
                              static_cast<unsigned>(gImuRt.qrtr.rgb_events_decoded));
                    }
                }
                if (gotSample && samp.has_als) {
                    // Verified on TB376FC Goodix GS6155 silicon & persist bonito_gs6155.json.gs6155_platform.als.fac_cal:
                    //   f32[0] = calibrated lux, f32[1] (als_raw) = factory-calibrated CCT in Kelvin!
                    //   Factory lux_threshold1 = 4.4707 lux (~4500 mlux): below 5.0 lux, dark-current noise
                    //   swings CCT wildly (2200..10000K). Only update EMA when lux >= 5.0 (samp.als_mlux >= 5000u),
                    //   holding last valid chromaticity (or neutral D65 6500K before first lit sample).
                    uint32_t rawCct = 0u;
                    if (samp.als_mlux >= 5000u && samp.als_raw >= 1800u && samp.als_raw <= 12000u) {
                        rawCct = samp.als_raw;
                        if (rawCct < 2200u) rawCct = 2200u;
                        if (rawCct > 9000u) rawCct = 9000u;
                    }
                    uint32_t cctK = 6500u;
                    if (rawCct != 0u) {
                        if (gImuRt.lastRgbCctK == 0u) {
                            gImuRt.lastRgbCctK = rawCct;
                        } else {
                            gImuRt.lastRgbCctK = (gImuRt.lastRgbCctK * 3u + rawCct + 2u) / 4u;
                        }
                        cctK = gImuRt.lastRgbCctK;
                    } else if (gImuRt.lastRgbCctK != 0u) {
                        cctK = gImuRt.lastRgbCctK;
                    }
                    uint32_t cx10k = 3135u, cy10k = 3237u;
                    tb376fc_als_cct_to_xy10000(cctK, &cx10k, &cy10k);
                    const uint64_t alsNowMs = imuNowMs();
                    if (tb376fc_imu_als_should_push(
                            gImuRt.standbyPaused,
                            gImuRt.alsHidHasSent,
                            gImuRt.lastAlsHidMlux,
                            gImuRt.lastAlsHidCctK,
                            gImuRt.lastAlsHidMs,
                            samp.als_mlux,
                            cctK,
                            alsNowMs) != 0) {
                        uint8_t alsPkt[TB376FC_IMU_QSH2_ALS_PKT_BYTES];
                        const uint32_t seq = __atomic_add_fetch(&gImuRt.qsh2Seq, 1u, __ATOMIC_RELAXED);
                        if (tb376fc_imu_encode_qsh2_als(samp.als_mlux, cctK, cx10k, cy10k, seq, alsPkt) == TB376FC_IMU_OK &&
                            &tb376fc_hid2_feed_qsh_glink_rx != nullptr) {
                            if (tb376fc_hid2_feed_qsh_glink_rx(alsPkt, sizeof(alsPkt)) == 0) {
                                gImuRt.alsHidHasSent  = 1u;
                                gImuRt.lastAlsHidMlux = samp.als_mlux;
                                gImuRt.lastAlsHidCctK = cctK;
                                gImuRt.lastAlsHidMs   = alsNowMs;
                            }
                        }
                    }
                    const uint32_t lux = (samp.als_mlux + 500u) / 1000u;
                    const uint32_t diff = (lux >= gImuRt.lastAlsLoggedLux)
                        ? (lux - gImuRt.lastAlsLoggedLux) : (gImuRt.lastAlsLoggedLux - lux);
                    if (gImuRt.alsLogCount < 6u || diff >= 25u) {
                        gImuRt.lastAlsLoggedLux = lux;
                        ++gImuRt.alsLogCount;
                        IOLog("[tb376fc-als] lux=%u raw=%u cct=%uK xy=(%u,%u) n=%u\n",
                              static_cast<unsigned>(lux),
                              static_cast<unsigned>(samp.als_raw),
                              static_cast<unsigned>(cctK),
                              static_cast<unsigned>(cx10k), static_cast<unsigned>(cy10k),
                              static_cast<unsigned>(gImuRt.qrtr.als_events_decoded));
                    }
                }
                if (gotSample && samp.has_hall) {
                    hallBurstCount += 1u;
                    hallLastClosed = samp.hall_closed ? 1u : 0u;
                    if (hallBurstCount <= 2u || !gImuRt.hallResumeDrainActive) {
                        IOLog("[tb376fc-hall] qsh ev=%u raw_type=%u closed=%u\n",
                              static_cast<unsigned>(gImuRt.qrtr.hall_events_decoded),
                              static_cast<unsigned>(samp.hall_raw_type),
                              static_cast<unsigned>(samp.hall_closed));
                    }
                }
            }
        }
    }

    const bool wasResumeDrain = (gImuRt.hallResumeDrainActive != 0u);
    if (gImuRt.hallResumeDrainActive) {
        gImuRt.hallResumeDrainTicks += 1u;
        if (rxCount < maxMsgs || gImuRt.hallResumeDrainTicks >= TB376FC_IMU_RESUME_DRAIN_MAX_TICKS) {
            gImuRt.hallResumeDrainActive = 0u;
            gImuRt.hallResumeDrainTicks = 0u;
        }
    }

    if (hallBurstCount > 0u) {
        uint8_t gpioClosed = 0u;
        const int gpioValid = (tb376fc_hid2_read_live_hall_gpio_closed(&gpioClosed) == 0) ? 1 : 0;
        Tb376fcImuQshHallBurst burst{};
        if (tb376fc_imu_reconcile_qsh_hall_burst(
                hallBurstCount, hallLastClosed, gpioValid, gpioClosed, &burst) != 0) {
            if (burst.event_count > 1u || burst.gpio_overrode != 0u || wasResumeDrain) {
                IOLog("[tb376fc-hall] qsh-coalesce drop=%u qsh=%u gpio135=%d eff=%u ovr=%u\n",
                      static_cast<unsigned>(burst.event_count - 1u),
                      static_cast<unsigned>(burst.last_qsh_closed),
                      gpioValid ? static_cast<int>(gpioClosed) : -1,
                      static_cast<unsigned>(burst.effective_closed),
                      static_cast<unsigned>(burst.gpio_overrode));
            }
            if (&tb376fc_hid2_feed_hall_state != nullptr) {
                (void)tb376fc_hid2_feed_hall_state(burst.effective_closed ? 1 : 0, 1u);
            }
        }
    }
}

extern "C" void tb376fc_imu_static_init(void) __asm__("__GLOBAL__sub_I_Tb376fcImu.cpp");

static void imuWorkerMain(void *, wait_result_t) {
    bool bootInjectDone = false;
    bool gate3RestoreDone = false;
    uint32_t periphGate = 0u;
    (void)PE_parse_boot_argn("tb376fc-periph-gate", &periphGate, static_cast<int>(sizeof(periphGate)));
    const uint64_t bootMs = imuNowMs();

    /* Deferred TLMM GPIO 136 RO map + safe OSMetaClass registration (AFTER USB console is live) */
    IOLog("[tb376fc-imu] worker init step=meta+gpio mode=%u gate=%u test_rot=%u\n",
          static_cast<unsigned>(gImuRt.mode), static_cast<unsigned>(periphGate),
          static_cast<unsigned>(gImuRt.testRotBootArg));
    IOSleep(100u);

    if (!tb376fc_imu_is_forbidden_pa(0x0F188000ull, 0x1000ull)) {
        IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress(
            static_cast<IOPhysicalAddress>(0x0F188000ull), 0x1000u, kIODirectionIn);
        if (md) {
            gImuRt.driMap = md->map(kIOMapInhibitCache | kIOMapReadOnly);
            md->release();
        }
    }
    gImuRt.lastDriLevel = sampleDriGpioRo();
    if (IOLock *lk = __atomic_load_n(&gImuRt.lock, __ATOMIC_ACQUIRE)) {
        IOLockLock(lk);
        gImuRt.stats.dri_gpio_level = gImuRt.lastDriLevel;
        IOLockUnlock(lk);
    }

    bool metaOk = false;
    if (__atomic_load_n(&gImuRt.stopping, __ATOMIC_ACQUIRE) == 0u) {
        if (__atomic_exchange_n(&gImuMetaInitDone, 1u, __ATOMIC_ACQ_REL) == 0u) {
            void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
            if (handle) {
                if (OSMetaClass::checkModLoad(handle)) {
                    tb376fc_imu_static_init();
                }
                const bool good = OSMetaClass::checkModLoad(handle);
                const OSReturn prc = OSMetaClass::postModLoad(handle);
                metaOk = (good && prc == kOSReturnSuccess);
                if (!metaOk) {
                    IOLog("[tb376fc-imu] postModLoad failed good=%d rc=0x%x\n",
                          good ? 1 : 0, static_cast<unsigned>(prc));
                }
            }
        } else {
            metaOk = true;
        }
    }
    if (metaOk && __atomic_load_n(&gImuRt.stopping, __ATOMIC_ACQUIRE) == 0u) {
        IOService *root = IOService::getResourceService();
        if (root) {
            TB376FCImuService *svc = OSTypeAlloc(TB376FCImuService);
            if (svc) {
                if (svc->init() && svc->attach(root) && svc->start(root)) {
                    Tb376fcImuStats initSnap;
                    imuZeroMem(&initSnap, sizeof(initSnap));
                    uint64_t initSeq = 0ull;
                    IOLock *lk = __atomic_load_n(&gImuRt.lock, __ATOMIC_ACQUIRE);
                    if (lk) IOLockLock(lk);
                    gImuRt.service = svc; /* transfers creator's +1 ref; released on stop */
                    initSnap = gImuRt.stats;
                    initSeq = ++gImuRt.pubSeq;
                    if (lk) IOLockUnlock(lk);
                    svc->publishStatsGated(initSeq, initSnap);
                } else {
                    if (svc->getProvider() == root) {
                        svc->detach(root);
                    }
                    svc->release();
                }
            }
        }
    }

    IOLog("[tb376fc-imu] worker active mode=%u gate=%u test_rot=%u dri=%u svc=%u\n",
          static_cast<unsigned>(gImuRt.mode), static_cast<unsigned>(periphGate),
          static_cast<unsigned>(gImuRt.testRotBootArg),
          static_cast<unsigned>(gImuRt.lastDriLevel),
          gImuRt.service ? 1u : 0u);

    while (__atomic_load_n(&gImuRt.stopping, __ATOMIC_ACQUIRE) == 0u) {
        /* Standby Power: sync standby state FIRST so standbyPaused==1 skips ALL ADSP GLINK
         * polling (FastRPC + QSH IPCRTR) and lets Audio Tier-4 200ms hold expire cleanly! */
        imuSyncStandbyQshStreams(imuNowMs());

        uint32_t pollGlink = 1u;
        (void)tb376fc_imu_worker_poll_plan(
            0u, gImuRt.standbyPaused, gImuRt.qrtr.accel_subscribed, &pollGlink);

        bool frpcBusy = false;
        if (pollGlink != 0u) {
            const uint64_t driNowMs = imuNowMs();
            if (tb376fc_imu_should_sample_dri_gpio(
                    gImuRt.qrtr.accel_subscribed, gImuRt.driSampled,
                    gImuRt.lastDriSampleMs, driNowMs) != 0) {
                gImuRt.driSampled = 1u;
                gImuRt.lastDriSampleMs = driNowMs;
                gImuRt.lastDriLevel = sampleDriGpioRo();
                if (IOLock *lk = __atomic_load_n(&gImuRt.lock, __ATOMIC_ACQUIRE)) {
                    IOLockLock(lk);
                    gImuRt.stats.dri_gpio_level = gImuRt.lastDriLevel;
                    IOLockUnlock(lk);
                }
            }

            frpcBusy = pollAdspFastRpcSlice();
            pollAdspQshQrtrSlice();
            imuSyncStandbyQshStreams(imuNowMs());
        }

        /* Explicit tb376fc-imu-test-rot=<N> override (or Gate 3 fallback ONLY if 0 live samples arrived) */
        const uint64_t elapsed = imuNowMs() - bootMs;
        if (!bootInjectDone && elapsed >= 18000ull) {
            const uint32_t liveNow = __atomic_load_n(&tb376fc_imu_live_samples, __ATOMIC_ACQUIRE);
            const uint32_t targetRot =
                (gImuRt.testRotBootArg >= TB376FC_IMU_ORIENT_PORTRAIT &&
                 gImuRt.testRotBootArg <= TB376FC_IMU_ORIENT_FACE_DOWN)
                    ? gImuRt.testRotBootArg
                    : ((periphGate == 3u && liveNow == 0u) ? static_cast<uint32_t>(TB376FC_IMU_ORIENT_PORTRAIT) : 0u);
            if (targetRot != 0u) {
                bootInjectDone = true;
                (void)tb376fc_imu_inject_orientation(static_cast<uint8_t>(targetRot));
            }
        }
        if (bootInjectDone && !gate3RestoreDone && periphGate == 3u && gImuRt.testRotBootArg == 0u &&
            elapsed >= 22000ull) {
            gate3RestoreDone = true;
            (void)tb376fc_imu_inject_orientation(static_cast<uint8_t>(TB376FC_IMU_ORIENT_LANDSCAPE_LEFT));
            tb376fc_imu_clear_injection();
        }

        const uint32_t sleepMs = tb376fc_imu_worker_poll_plan(
            frpcBusy ? 1u : 0u,
            gImuRt.standbyPaused,
            gImuRt.qrtr.accel_subscribed,
            &pollGlink);
        if (gImuRt.sleepLock && sleepMs >= 200u) {
            const uint32_t bootTimerPending =
                ((!bootInjectDone && (gImuRt.testRotBootArg != 0u || periphGate == 3u)) ||
                 (bootInjectDone && !gate3RestoreDone && periphGate == 3u && gImuRt.testRotBootArg == 0u))
                    ? 1u : 0u;
            IOLockLock(gImuRt.sleepLock);
            const uint32_t hasPanelSym = (&tb376fc_display_panel_powered != nullptr) ? 1u : 0u;
            const uint32_t panelOnLocked = hasPanelSym
                ? ((__atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) != 0u) ? 1u : 0u)
                : 1u;
            if (__atomic_load_n(&gImuRt.stopping, __ATOMIC_ACQUIRE) == 0u &&
                __atomic_exchange_n(&gImuRt.wakePending, 0u, __ATOMIC_ACQ_REL) == 0u &&
                hasPanelSym != 0u && panelOnLocked == 0u) {
                if (tb376fc_imu_should_sleep_indefinitely(
                        gImuRt.standbyPaused, hasPanelSym, panelOnLocked, bootTimerPending) != 0) {
                    (void)IOLockSleep(gImuRt.sleepLock, const_cast<uint32_t *>(&gImuRt.stopping), THREAD_UNINT);
                } else {
                    uint64_t deadline = 0ull;
                    clock_interval_to_deadline(sleepMs, kMillisecondScale, &deadline);
                    (void)IOLockSleepDeadline(gImuRt.sleepLock, const_cast<uint32_t *>(&gImuRt.stopping), deadline, THREAD_UNINT);
                }
            }
            __atomic_store_n(&gImuRt.wakePending, 0u, __ATOMIC_RELEASE);
            IOLockUnlock(gImuRt.sleepLock);
        } else {
            IOSleep(sleepMs);
        }
    }
    __atomic_store_n(&gImuRt.workerExited, 1u, __ATOMIC_RELEASE);
    (void)thread_terminate(current_thread());
}

}  // namespace

bool TB376FCImuService::init(OSDictionary *dict) {
    if (!IOService::init(dict)) return false;
    pubLock_ = IOLockAlloc();
    if (!pubLock_) return false;
    lastPubSeq_ = 0ull;
    setProperty("ImuChip", "ST LSM6DSV");
    setProperty("ImuBus", "SSC_QUP_0_SE_2 SPI 9.6MHz / ADSP QSH IPCRTR");
    setProperty("ImuOrientMatrix", "(-x,-y,+z)");
    return true;
}

bool TB376FCImuService::start(IOService *provider) {
    if (!IOService::start(provider)) return false;
    registerService();
    return true;
}

void TB376FCImuService::stop(IOService *provider) {
    TB376FCImuService *drop = nullptr;
    IOLock *lk = __atomic_load_n(&gImuRt.lock, __ATOMIC_ACQUIRE);
    if (lk) IOLockLock(lk);
    if (gImuRt.service == this) {
        drop = gImuRt.service;
        gImuRt.service = nullptr;
    }
    if (lk) IOLockUnlock(lk);
    IOService::stop(provider);
    if (drop) drop->release();
}

void TB376FCImuService::free() {
    if (pubLock_) {
        IOLockFree(pubLock_);
        pubLock_ = nullptr;
    }
    IOService::free();
}

void TB376FCImuService::publishStatsGated(uint64_t seq, const Tb376fcImuStats &st) {
    if (!pubLock_) return;
    IOLockLock(pubLock_);
    if (seq > lastPubSeq_) {
        lastPubSeq_ = seq;
        setProperty("ImuMode", static_cast<uint64_t>(st.mode), 32u);
        setProperty("ImuSource", static_cast<uint64_t>(st.active_source), 32u);
        setProperty("GravityMagMg", static_cast<uint64_t>(st.gravity_mag_mg), 32u);
        setProperty("Stationary1gOk", st.stationary_1g_ok != 0u);
        setProperty("AccelMgX", static_cast<uint64_t>(static_cast<int64_t>(st.last_accel_mg[0])), 32u);
        setProperty("AccelMgY", static_cast<uint64_t>(static_cast<int64_t>(st.last_accel_mg[1])), 32u);
        setProperty("AccelMgZ", static_cast<uint64_t>(static_cast<int64_t>(st.last_accel_mg[2])), 32u);
        setProperty("Orientation", static_cast<uint64_t>(st.last_orientation), 32u);
        setProperty("OrientTransitions", static_cast<uint64_t>(st.orient_transitions), 32u);
        setProperty("LiveSamples", static_cast<uint64_t>(st.live_samples), 32u);
        setProperty("InjectedSamples", static_cast<uint64_t>(st.injected_samples), 32u);
        setProperty("QrtrSnsFound", st.qrtr_sns_found != 0u);
        setProperty("Hid2FedCount", static_cast<uint64_t>(st.hid2_fed_count), 32u);
        setProperty("DriGpio136Level", static_cast<uint64_t>(st.dri_gpio_level), 32u);
    }
    IOLockUnlock(pubLock_);
}

IOReturn TB376FCImuService::setProperties(OSObject *properties) {
    OSDictionary *dict = OSDynamicCast(OSDictionary, properties);
    if (!dict) return kIOReturnBadArgument;

    if (OSBoolean *clrB = OSDynamicCast(OSBoolean, dict->getObject("ClearInjection"))) {
        if (clrB->getValue()) {
            tb376fc_imu_clear_injection();
            return kIOReturnSuccess;
        }
    }
    if (OSNumber *oriN = OSDynamicCast(OSNumber, dict->getObject("InjectOrientation"))) {
        const uint32_t ori = oriN->unsigned32BitValue();
        if (ori == 0u) {
            tb376fc_imu_clear_injection();
            return kIOReturnSuccess;
        }
        return (tb376fc_imu_inject_orientation(static_cast<uint8_t>(ori)) == TB376FC_IMU_OK)
                   ? kIOReturnSuccess
                   : kIOReturnBadArgument;
    }
    OSNumber *nx = OSDynamicCast(OSNumber, dict->getObject("InjectAccelMgX"));
    OSNumber *ny = OSDynamicCast(OSNumber, dict->getObject("InjectAccelMgY"));
    OSNumber *nz = OSDynamicCast(OSNumber, dict->getObject("InjectAccelMgZ"));
    if (nx && ny && nz) {
        const int32_t ax = static_cast<int32_t>(nx->unsigned32BitValue());
        const int32_t ay = static_cast<int32_t>(ny->unsigned32BitValue());
        const int32_t az = static_cast<int32_t>(nz->unsigned32BitValue());
        return (tb376fc_imu_inject_accel_mg(ax, ay, az) == TB376FC_IMU_OK)
                   ? kIOReturnSuccess
                   : kIOReturnBadArgument;
    }
    return IOService::setProperties(properties);
}

extern "C" void tb376fc_imu_static_init(void) __asm__("__GLOBAL__sub_I_Tb376fcImu.cpp");

extern "C" int tb376fc_imu_probe(void) {
    const char *ba = PE_boot_args();
    uint32_t testRot = 0u;
    const int mode = tb376fc_imu_resolve_boot_mode(ba, &testRot);
    __atomic_store_n(&tb376fc_imu_mode, static_cast<uint32_t>(mode), __ATOMIC_RELEASE);
    if (mode == static_cast<int>(TB376FC_IMU_MODE_OFF)) {
        __atomic_store_n(&tb376fc_imu_status, TB376FC_IMU_ERR_DISABLED, __ATOMIC_RELEASE);
        return TB376FC_IMU_ERR_DISABLED;
    }
    /* Read-only probe of TLMM GPIO 136 (LSM6DSV DRI interrupt pin) */
    if (!tb376fc_imu_is_forbidden_pa(0x0F188000ull, 0x1000ull)) {
        IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress(
            static_cast<IOPhysicalAddress>(0x0F188000ull), 0x1000u, kIODirectionIn);
        if (md) {
            IOMemoryMap *mp = md->map(kIOMapInhibitCache | kIOMapReadOnly);
            if (mp) {
                const volatile uint32_t *reg =
                    reinterpret_cast<const volatile uint32_t *>(mp->getVirtualAddress() + 0x004u);
                gImuRt.lastDriLevel = (*reg) & 1u;
                mp->release();
            }
            md->release();
        }
    }
    IOLog("[tb376fc-imu] probe ok chip=LSM6DSV mode=%d dri136=%u\n",
          mode, static_cast<unsigned>(gImuRt.lastDriLevel));
    __atomic_store_n(&tb376fc_imu_status, TB376FC_IMU_OK, __ATOMIC_RELEASE);
    return TB376FC_IMU_OK;
}

extern "C" int tb376fc_imu_start(void) {
    if (__atomic_exchange_n(&gImuRt.started, 1u, __ATOMIC_ACQ_REL) != 0u) {
        return TB376FC_IMU_OK;
    }
    const char *ba = PE_boot_args();
    uint32_t testRot = 0u;
    const int mode = tb376fc_imu_resolve_boot_mode(ba, &testRot);
    __atomic_store_n(&tb376fc_imu_mode, static_cast<uint32_t>(mode), __ATOMIC_RELEASE);
    if (mode == static_cast<int>(TB376FC_IMU_MODE_OFF)) {
        __atomic_store_n(&tb376fc_imu_status, TB376FC_IMU_ERR_DISABLED, __ATOMIC_RELEASE);
        __atomic_store_n(&gImuRt.started, 0u, __ATOMIC_RELEASE);
        return TB376FC_IMU_ERR_DISABLED;
    }

    IOLock *lk = IOLockAlloc();
    IOLock *sl = IOLockAlloc();
    if (!lk || !sl) {
        if (sl) IOLockFree(sl);
        if (lk) IOLockFree(lk);
        __atomic_store_n(&tb376fc_imu_status, TB376FC_IMU_ERR_IO, __ATOMIC_RELEASE);
        __atomic_store_n(&gImuRt.started, 0u, __ATOMIC_RELEASE);
        IOLog("[tb376fc-imu] ERROR: failed to allocate locks\n");
        return TB376FC_IMU_ERR_IO;
    }
    __atomic_store_n(&gImuRt.lock, lk, __ATOMIC_RELEASE);
    __atomic_store_n(&gImuRt.sleepLock, sl, __ATOMIC_RELEASE);
    __atomic_store_n(&gImuRt.wakePending, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gImuRt.stopping, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gImuRt.workerExited, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gImuRt.injectActive, 0u, __ATOMIC_RELEASE);
    gImuRt.workerThread   = nullptr;
    gImuRt.mode           = static_cast<uint32_t>(mode);
    gImuRt.testRotBootArg = testRot;
    gImuRt.frpcStartMs    = 0ull;
    gImuRt.frpcListNeedRepost = 0u;
    gImuRt.frpcListRepostRetries = 0u;
    gImuRt.stats.mode     = static_cast<uint32_t>(mode);
    gImuRt.stats.status   = TB376FC_IMU_OK;
    tb376fc_imu_qrtr_init(&gImuRt.qrtr);
    tb376fc_imu_orient_init(&gImuRt.orientFlt,
                                static_cast<uint8_t>(TB376FC_IMU_ORIENT_LANDSCAPE_LEFT),
                                TB376FC_IMU_ORIENT_DEBOUNCE_MS);

    /* Spawn worker asynchronously; all TLMM GPIO MMIO + OSMetaClass registration happens inside worker */
    thread_t th = nullptr;
    if (kernel_thread_start(imuWorkerMain, nullptr, &th) != KERN_SUCCESS || !th) {
        __atomic_store_n(&gImuRt.workerExited, 1u, __ATOMIC_RELEASE);
        __atomic_store_n(&gImuRt.stopping, 1u, __ATOMIC_SEQ_CST);
        while (__atomic_load_n(&gImuRt.activeCallers, __ATOMIC_ACQUIRE) != 0u) {
            IOSleep(1u);
        }
        __atomic_store_n(&gImuRt.sleepLock, nullptr, __ATOMIC_RELEASE);
        __atomic_store_n(&gImuRt.lock, nullptr, __ATOMIC_RELEASE);
        IOLockFree(sl);
        IOLockFree(lk);
        __atomic_store_n(&tb376fc_imu_status, TB376FC_IMU_ERR_IO, __ATOMIC_RELEASE);
        __atomic_store_n(&gImuRt.started, 0u, __ATOMIC_RELEASE);
        IOLog("[tb376fc-imu] ERROR: kernel_thread_start failed\n");
        return TB376FC_IMU_ERR_IO;
    }
    gImuRt.workerThread = th;
    __atomic_store_n(&tb376fc_imu_status, TB376FC_IMU_OK, __ATOMIC_RELEASE);
    return TB376FC_IMU_OK;
}

extern "C" void tb376fc_imu_stop(void) {
    if (__atomic_load_n(&gImuRt.started, __ATOMIC_ACQUIRE) == 0u) {
        return;
    }
    if (__atomic_exchange_n(&gImuRt.stopping, 1u, __ATOMIC_SEQ_CST) != 0u) {
        return;
    }
    IOLock *sl = __atomic_load_n(&gImuRt.sleepLock, __ATOMIC_ACQUIRE);
    if (sl) {
        IOLockLock(sl);
        __atomic_store_n(&gImuRt.wakePending, 1u, __ATOMIC_RELEASE);
        IOLockWakeup(sl, const_cast<uint32_t *>(&gImuRt.stopping), false);
        IOLockUnlock(sl);
    }

    while (__atomic_load_n(&gImuRt.workerExited, __ATOMIC_ACQUIRE) == 0u) {
        if (sl) {
            IOLockLock(sl);
            __atomic_store_n(&gImuRt.wakePending, 1u, __ATOMIC_RELEASE);
            IOLockWakeup(sl, const_cast<uint32_t *>(&gImuRt.stopping), false);
            IOLockUnlock(sl);
        }
        IOSleep(2u);
    }
    if (gImuRt.workerThread) {
        thread_deallocate(gImuRt.workerThread);
        gImuRt.workerThread = nullptr;
    }

    while (__atomic_load_n(&gImuRt.activeCallers, __ATOMIC_ACQUIRE) != 0u) {
        IOSleep(1u);
    }

    TB376FCImuService *svc = nullptr;
    IOLock *lk = __atomic_load_n(&gImuRt.lock, __ATOMIC_ACQUIRE);
    if (lk) IOLockLock(lk);
    svc = gImuRt.service;
    gImuRt.service = nullptr;
    if (lk) IOLockUnlock(lk);
    if (svc) {
        svc->terminate(kIOServiceRequired | kIOServiceSynchronous);
        if (IOService *prov = svc->getProvider()) {
            svc->stop(prov);
            svc->detach(prov);
        }
        svc->release();
    }

    if (gImuRt.driMap) {
        gImuRt.driMap->release();
        gImuRt.driMap = nullptr;
    }
    imuCleanupSmmuResourcesOnFailure();
    gImuRt.smmuReady = false;

    __atomic_store_n(&gImuRt.sleepLock, nullptr, __ATOMIC_RELEASE);
    __atomic_store_n(&gImuRt.lock, nullptr, __ATOMIC_RELEASE);
    if (sl) IOLockFree(sl);
    if (lk) IOLockFree(lk);
    __atomic_store_n(&gImuRt.started, 0u, __ATOMIC_RELEASE);
}

extern "C" void tb376fc_imu_notify_wake(void) {
    if (!imuEnterExternal()) return;
    IOLock *sl = __atomic_load_n(&gImuRt.sleepLock, __ATOMIC_ACQUIRE);
    if (sl) {
        IOLockLock(sl);
        __atomic_store_n(&gImuRt.wakePending, 1u, __ATOMIC_RELEASE);
        IOLockWakeup(sl, const_cast<uint32_t *>(&gImuRt.stopping), false);
        IOLockUnlock(sl);
    }
    imuLeaveExternal();
}

extern "C" int tb376fc_imu_get_stats(Tb376fcImuStats *out_stats) {
    if (!out_stats) return TB376FC_IMU_ERR_ARG;
    if (!imuEnterExternal()) return TB376FC_IMU_ERR_DISABLED;
    IOLock *lk = __atomic_load_n(&gImuRt.lock, __ATOMIC_ACQUIRE);
    if (lk) IOLockLock(lk);
    *out_stats = gImuRt.stats;
    if (lk) IOLockUnlock(lk);
    imuLeaveExternal();
    return TB376FC_IMU_OK;
}

extern "C" int tb376fc_imu_inject_accel_mg(int32_t ax_mg, int32_t ay_mg, int32_t az_mg) {
    if (absI32(ax_mg) > 16000 || absI32(ay_mg) > 16000 || absI32(az_mg) > 16000) {
        return TB376FC_IMU_ERR_RANGE;
    }
    if (!imuEnterExternal()) return TB376FC_IMU_ERR_DISABLED;
    IOLock *lk = __atomic_load_n(&gImuRt.lock, __ATOMIC_ACQUIRE);
    if (lk) IOLockLock(lk);
    __atomic_store_n(&gImuRt.injectActive, 1u, __ATOMIC_RELEASE);
    gImuRt.injectAccelMg[0] = ax_mg;
    gImuRt.injectAccelMg[1] = ay_mg;
    gImuRt.injectAccelMg[2] = az_mg;
    if (lk) IOLockUnlock(lk);

    Tb376fcImuSample s;
    imuZeroMem(&s, sizeof(s));
    s.accel_ug[0] = ax_mg * 1000;
    s.accel_ug[1] = ay_mg * 1000;
    s.accel_ug[2] = az_mg * 1000;
    s.has_accel   = 1u;
    s.has_gyro    = 0u;
    s.source      = static_cast<uint8_t>(TB376FC_IMU_SRC_SW_INJECT);
    pushSampleToHid2(s, true);
    imuLeaveExternal();
    return TB376FC_IMU_OK;
}

extern "C" int tb376fc_imu_inject_orientation(uint8_t orient) {
    int32_t mg[3] = {0, 0, 0};
    const int rc = tb376fc_imu_orient_to_gravity_mg(orient, mg);
    if (rc != TB376FC_IMU_OK) return rc;
    return tb376fc_imu_inject_accel_mg(mg[0], mg[1], mg[2]);
}

extern "C" void tb376fc_imu_clear_injection(void) {
    if (!imuEnterExternal()) return;
    IOLock *lk = __atomic_load_n(&gImuRt.lock, __ATOMIC_ACQUIRE);
    if (lk) IOLockLock(lk);
    __atomic_store_n(&gImuRt.injectActive, 0u, __ATOMIC_RELEASE);
    if (lk) IOLockUnlock(lk);
    imuLeaveExternal();
    IOLog("[tb376fc-imu] injection cleared; resumed live IMU\n");
}

#else /* TB376FC_IMU_HOST_TEST */

static Tb376fcImuOrientFilter gHostFlt = {};
static Tb376fcImuStats gHostStats = {};

extern "C" int tb376fc_imu_probe(void) { return TB376FC_IMU_OK; }
extern "C" int tb376fc_imu_start(void) {
    tb376fc_imu_orient_init(&gHostFlt, TB376FC_IMU_ORIENT_LANDSCAPE_LEFT, 0ull);
    return TB376FC_IMU_OK;
}
extern "C" void tb376fc_imu_stop(void) {}
extern "C" void tb376fc_imu_notify_wake(void) {}
extern "C" int tb376fc_imu_get_stats(Tb376fcImuStats *out_stats) {
    if (!out_stats) return TB376FC_IMU_ERR_ARG;
    *out_stats = gHostStats;
    return TB376FC_IMU_OK;
}
extern "C" int tb376fc_imu_inject_accel_mg(int32_t ax_mg, int32_t ay_mg, int32_t az_mg) {
    if (absI32(ax_mg) > 16000 || absI32(ay_mg) > 16000 || absI32(az_mg) > 16000) {
        return TB376FC_IMU_ERR_RANGE;
    }
    uint32_t mag = 0u;
    const bool ok1g = tb376fc_imu_verify_gravity_1g(ax_mg * 1000, ay_mg * 1000, az_mg * 1000, &mag);
    int chg = 0;
    const uint8_t ori = tb376fc_imu_orient_step(&gHostFlt, ax_mg, ay_mg, az_mg, 0ull, true, &chg);
    gHostStats.active_source      = TB376FC_IMU_SRC_SW_INJECT;
    gHostStats.injected_samples  += 1u;
    gHostStats.gravity_mag_mg     = mag;
    gHostStats.stationary_1g_ok   = ok1g ? 1u : 0u;
    gHostStats.last_accel_mg[0]   = ax_mg;
    gHostStats.last_accel_mg[1]   = ay_mg;
    gHostStats.last_accel_mg[2]   = az_mg;
    gHostStats.last_orientation   = ori;
    gHostStats.orient_transitions = gHostFlt.transitions;
    tb376fc_imu_last_orient   = ori;
    tb376fc_imu_gravity_mag_mg = mag;
    tb376fc_imu_stationary_1g_ok = ok1g ? 1u : 0u;
    tb376fc_imu_injected_samples = gHostStats.injected_samples;
    return TB376FC_IMU_OK;
}
extern "C" int tb376fc_imu_inject_orientation(uint8_t orient) {
    int32_t mg[3] = {0, 0, 0};
    const int rc = tb376fc_imu_orient_to_gravity_mg(orient, mg);
    if (rc != TB376FC_IMU_OK) return rc;
    return tb376fc_imu_inject_accel_mg(mg[0], mg[1], mg[2]);
}
extern "C" void tb376fc_imu_clear_injection(void) {
    gHostStats.active_source = TB376FC_IMU_SRC_NONE;
}

#endif /* TB376FC_IMU_HOST_TEST */
