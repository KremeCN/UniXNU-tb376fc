/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP)
 * ST LSM6DSV IMU Auto-Rotation Driver (ADSP QSH QRTR/QMI +
 * Guarded SSC QUPv3 SPI Codec + Pure-Integer 1g Gravity & 4-Way Orientation
 * Filter + IOHID/CoreMotion Bridge + Stationary Automated Test Injection Hook).
 *
 * Verified strictly against:
 *   - backup/device/lun0_persist.img:/sensors/registry/registry/bonito_lsm6dsv_0_factory.json.*
 *   - firmware bundle: audio/adsp_dtb.b01 (SSC_QUP_0@0x07900000, SE2@0x07988000, qsh_process)
 *   - backup/device/lun4_modem_b.img::/image/adsp.b09 & adsp.b23 (lsm6dsv, SNS_CLIENT_SVC, sns_registry)
 *   - drivers/sensors/sensors/Tb376fcSensorsAndPeripherals.h
 *
 * Freestanding C11 -pedantic header (0 FP/SIMD, 0 libc mem builtins).
 */
#ifndef TB376FC_IMU_H
#define TB376FC_IMU_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================= */
/* 1. Return Codes & Boot Modes                                              */
/* ========================================================================= */
enum {
    TB376FC_IMU_OK               = 0,
    TB376FC_IMU_ERR_ARG          = -1,
    TB376FC_IMU_ERR_DISABLED     = -2,
    TB376FC_IMU_ERR_FORBIDDEN_PA = -3,
    TB376FC_IMU_ERR_FORMAT       = -4,
    TB376FC_IMU_ERR_NO_SPACE     = -5,
    TB376FC_IMU_ERR_NOT_FOUND    = -6,
    TB376FC_IMU_ERR_NOT_READY    = -7,
    TB376FC_IMU_ERR_RANGE        = -8,
    TB376FC_IMU_ERR_IO           = -9,
    TB376FC_IMU_ERR_CRC          = -10
};

typedef enum Tb376fcImuMode {
    TB376FC_IMU_MODE_OFF         = 0, /* tb376fc-imu=0 */
    TB376FC_IMU_MODE_AUTO        = 1, /* default / tb376fc-imu=1: ADSP QSH QRTR + SW test hook */
    TB376FC_IMU_MODE_PROBE_SPI   = 2  /* tb376fc-imu=2: ADSP QSH + opt-in guarded SSC SPI RO probe */
} Tb376fcImuMode;

typedef enum Tb376fcImuSource {
    TB376FC_IMU_SRC_NONE         = 0,
    TB376FC_IMU_SRC_ADSP_QSH     = 1, /* Live ST LSM6DSV via ADSP QSH IPCRTR/QRTR/QMI */
    TB376FC_IMU_SRC_DIRECT_SPI   = 2, /* Live ST LSM6DSV via SSC_QUP_0_SE_2 SPI */
    TB376FC_IMU_SRC_SW_INJECT    = 3  /* Stationary automated verification injection hook */
} Tb376fcImuSource;

/* ========================================================================= */
/* 2. Verified SM8735P / TB376FC LSM6DSV Hardware Constants                  */
/* ========================================================================= */
#define TB376FC_IMU_SSC_QUP0_BASE        UINT64_C(0x07900000)
#define TB376FC_IMU_SSC_QUP0_SIZE        UINT64_C(0x00100000)
#define TB376FC_IMU_SSC_QUP0_SE2_BASE    UINT64_C(0x07988000) /* bus_instance=3, SPI */
#define TB376FC_IMU_SSC_QUP0_SE2_SIZE    UINT64_C(0x00004000)
#define TB376FC_IMU_SSC_TLMM_BASE        UINT64_C(0x075C0000)
#define TB376FC_IMU_SSC_TLMM_SIZE        UINT64_C(0x00030000)
#define TB376FC_IMU_TLMM_BACKED_BASE     UINT64_C(0x0F100000)
#define TB376FC_IMU_TLMM_BACKED_END      UINT64_C(0x0FC00000)
#define TB376FC_IMU_DRI_TLMM_GPIO        UINT32_C(136)
#define TB376FC_IMU_DRI_TLMM_IN_OUT_PA   UINT64_C(0x0F188004)
#define TB376FC_IMU_SPI_MAX_KHZ          UINT32_C(9600)
#define TB376FC_IMU_SPI_CS               UINT32_C(0)

/* Forbidden physical windows (Iron Law) */
#define TB376FC_IMU_FORBID_TLMM_BASE     UINT64_C(0x0F000000)
#define TB376FC_IMU_FORBID_TLMM_END      UINT64_C(0x0F100000)
#define TB376FC_IMU_FORBID_DISP_BASE     UINT64_C(0xFC800000)
#define TB376FC_IMU_FORBID_DISP_END      UINT64_C(0xFD000000)
#define TB376FC_IMU_FORBID_HIBANK_BASE   UINT64_C(0x9F4110000)
#define TB376FC_IMU_FORBID_HIBANK_END    UINT64_C(0xA00000000)

/* ST LSM6DSV Registers & WHO_AM_I */
#define TB376FC_LSM6DSV_REG_WHO_AM_I         UINT8_C(0x0F)
#define TB376FC_LSM6DSV_WHO_AM_I_VAL         UINT8_C(0x70)
#define TB376FC_LSM6DSO_WHO_AM_I_VAL         UINT8_C(0x6C)
#define TB376FC_LSM6DSV_REG_CTRL1_XL         UINT8_C(0x10)
#define TB376FC_LSM6DSV_REG_CTRL2_G          UINT8_C(0x11)
#define TB376FC_LSM6DSV_REG_CTRL3_C          UINT8_C(0x12)
#define TB376FC_LSM6DSV_REG_CTRL6_C          UINT8_C(0x15)
#define TB376FC_LSM6DSV_REG_CTRL8_XL         UINT8_C(0x17)
#define TB376FC_LSM6DSV_REG_STATUS_REG       UINT8_C(0x1E)
#define TB376FC_LSM6DSV_REG_OUT_TEMP_L       UINT8_C(0x20)
#define TB376FC_LSM6DSV_REG_OUTX_L_G         UINT8_C(0x22)
#define TB376FC_LSM6DSV_REG_OUTX_L_A         UINT8_C(0x28)
#define TB376FC_LSM6DSV_SPI_READ_BIT         UINT8_C(0x80)

/* Factory accel bias from lun0_persist.img (m/s^2 converted to micro-g: / 9.80665) */
#define TB376FC_LSM6DSV_FAC_BIAS_X_UG        ((int32_t)1098)
#define TB376FC_LSM6DSV_FAC_BIAS_Y_UG        ((int32_t)-10309)
#define TB376FC_LSM6DSV_FAC_BIAS_Z_UG        ((int32_t)-6283)

/* ========================================================================= */
/* 3. ADSP GLINK IPCRTR / QRTR / QMI SNS_CLIENT_SVC & QSH2 Constants         */
/* ========================================================================= */
#define TB376FC_IMU_GLINK_CH_IPCRTR      "IPCRTR"
#define TB376FC_IMU_QRTR_PORT_CTRL       UINT32_C(0xFFFFFFFE)
#define TB376FC_IMU_QRTR_LOCAL_NODE      UINT32_C(1)
#define TB376FC_IMU_QRTR_LOCAL_PORT      UINT32_C(0x4101)
#define TB376FC_IMU_QRTR_REG_PORT        UINT32_C(0x4102)
#define TB376FC_IMU_QRTR_CMD_DATA        UINT32_C(1)
#define TB376FC_IMU_QRTR_CMD_HELLO       UINT32_C(2)
#define TB376FC_IMU_QRTR_CMD_BYE         UINT32_C(3)
#define TB376FC_IMU_QRTR_CMD_NEW_SERVER  UINT32_C(4)
#define TB376FC_IMU_QRTR_CMD_DEL_SERVER  UINT32_C(5)
#define TB376FC_IMU_QRTR_CMD_DEL_CLIENT  UINT32_C(6)
#define TB376FC_IMU_QRTR_CMD_RESUME_TX   UINT32_C(7)
#define TB376FC_IMU_QRTR_CMD_NEW_LOOKUP  UINT32_C(10)

#define TB376FC_IMU_QMI_SVC_SNS_CLIENT   UINT32_C(0x0190) /* 400 */
#define TB376FC_IMU_QMI_SVC_SNS_REGISTRY UINT32_C(0x0191) /* 401 */
#define TB376FC_IMU_QMI_TYPE_REQ         UINT8_C(0x00)
#define TB376FC_IMU_QMI_TYPE_RESP        UINT8_C(0x02)
#define TB376FC_IMU_QMI_TYPE_IND         UINT8_C(0x04)
#define TB376FC_IMU_QMI_MSG_SNS_REQ      UINT16_C(0x0020)
#define TB376FC_IMU_QMI_MSG_SNS_IND      UINT16_C(0x0021)
#define TB376FC_IMU_QMI_TLV_PAYLOAD      UINT8_C(0x01)
#define TB376FC_IMU_QMI_TLV_CLIENT_ID    UINT8_C(0x01)
#define TB376FC_IMU_QMI_TLV_IND_PAYLOAD  UINT8_C(0x02)

/* QSH Protobuf Sensor Message IDs & SUID Lookup Constants */
#define TB376FC_QSH_SUID_LOOKUP_LO           UINT64_C(0xABABABABABABABAB)
#define TB376FC_QSH_SUID_LOOKUP_HI           UINT64_C(0xABABABABABABABAB)
#define TB376FC_QSH_MSGID_SUID_REQ           UINT32_C(512)
#define TB376FC_QSH_MSGID_SUID_EVENT         UINT32_C(768)
#define TB376FC_QSH_MSGID_STD_SENSOR_CFG     UINT32_C(513)
#define TB376FC_QSH_MSGID_STD_ON_CHANGE_CFG  UINT32_C(514)
#define TB376FC_QSH_MSGID_HALL_EVENT         UINT32_C(770)
#define TB376FC_QSH_MSGID_STD_SENSOR_EVENT   UINT32_C(1025)
#define TB376FC_QSH_MSGID_DISABLE_REQ        UINT32_C(10)
#define TB376FC_QSH_FLOAT32_50HZ             UINT32_C(0x42480000) /* 50.0f */
#define TB376FC_QSH_FLOAT32_20HZ             UINT32_C(0x41A00000) /* 20.0f */
#define TB376FC_QSH_FLOAT32_2HZ              UINT32_C(0x40000000) /* 2.0f  */

/* QSH2 Wire Packet Compatibility (matches Tb376fcSensorsAndPeripherals.h) */
#define TB376FC_IMU_QSH2_MAGIC           UINT32_C(0x51534832) /* "QSH2" */
#define TB376FC_IMU_QSH2_VERSION         UINT8_C(1)
#define TB376FC_IMU_QSH2_MSG_IMU         UINT8_C(2)
#define TB376FC_IMU_QSH2_MSG_ALS         UINT8_C(3)
#define TB376FC_IMU_QSH2_FLAG_ACCEL      UINT8_C(1U << 0)
#define TB376FC_IMU_QSH2_FLAG_GYRO       UINT8_C(1U << 1)
#define TB376FC_IMU_QSH2_FLAG_ALS        UINT8_C(1U << 2)
#define TB376FC_IMU_QSH2_HDR_BYTES       UINT32_C(16)
#define TB376FC_IMU_QSH2_IMU_PL_BYTES    UINT32_C(24)
#define TB376FC_IMU_QSH2_IMU_PKT_BYTES   UINT32_C(40)
#define TB376FC_IMU_QSH2_ALS_PL_BYTES    UINT32_C(12)
#define TB376FC_IMU_QSH2_ALS_PKT_BYTES   UINT32_C(28)

/* Orientation Enum (matches TB376FC_HID2_ORIENT_* in Tb376fcSensorsAndPeripherals.h) */
enum {
    TB376FC_IMU_ORIENT_AMBIGUOUS            = 1U,
    TB376FC_IMU_ORIENT_PORTRAIT             = 2U,
    TB376FC_IMU_ORIENT_PORTRAIT_UPSIDE_DOWN = 3U,
    TB376FC_IMU_ORIENT_LANDSCAPE_LEFT       = 4U,
    TB376FC_IMU_ORIENT_LANDSCAPE_RIGHT      = 5U,
    TB376FC_IMU_ORIENT_FACE_UP              = 6U,
    TB376FC_IMU_ORIENT_FACE_DOWN            = 7U
};

/* Stationary ~1g gravity verification bounds (in milli-g) */
#define TB376FC_IMU_GRAV_1G_MIN_MG       UINT32_C(850)
#define TB376FC_IMU_GRAV_1G_MAX_MG       UINT32_C(1150)
#define TB376FC_IMU_ORIENT_DOM_MIN_MG    ((int32_t)650)
#define TB376FC_IMU_ORIENT_SEC_MAX_MG    ((int32_t)450)
#define TB376FC_IMU_ORIENT_DEBOUNCE_MS   UINT64_C(250)

/* Standby Power (IMU-SENS-SLEEP-01): 15000 ms S2Idle sleep cadence (0 ADSP GLINK polling,
 * 0.067 Hz, -87% wakeups vs 2000 ms) with instant wakeup via tb376fc_imu_notify_wake(). */
#define TB376FC_IMU_STANDBY_SLEEP_MS     UINT32_C(15000)

/* ALS HID deadband throttle (stops 5.3 Hz dark-room ADC wakeup spam to backboardd):
 *   - Suppressed while standby_paused != 0
 *   - Pushes immediately on first sample (has_sent == 0), OR
 *     |mlux - last_mlux| >= max(100 mlux, 5% of last_mlux)
 *       (i.e. d_mlux >= 100 && d_mlux * 20 >= last_mlux: suppresses sub-0.1-lux dark noise
 *        and sub-5% bright-room jitter while keeping full 0.1-lux dark-room responsiveness!), OR
 *     |cct_k - last_cct_k| >= 150 K, OR
 *     (now_ms - last_sent_ms) >= 3000 ms awake keepalive. */
#define TB376FC_IMU_ALS_DEADBAND_MLUX    UINT32_C(100)
#define TB376FC_IMU_ALS_DEADBAND_CCT_K   UINT32_C(150)
#define TB376FC_IMU_ALS_KEEPALIVE_MS     UINT64_C(3000)

static inline int tb376fc_imu_als_should_push(
    uint32_t standby_paused,
    uint32_t has_sent,
    uint32_t last_mlux,
    uint32_t last_cct_k,
    uint64_t last_sent_ms,
    uint32_t cur_mlux,
    uint32_t cur_cct_k,
    uint64_t now_ms) {
    uint32_t d_mlux = 0U;
    uint32_t d_cct = 0U;
    if (standby_paused != 0U) {
        return 0;
    }
    if (has_sent == 0U) {
        return 1;
    }
    d_mlux = (cur_mlux >= last_mlux) ? (cur_mlux - last_mlux) : (last_mlux - cur_mlux);
    if (d_mlux >= TB376FC_IMU_ALS_DEADBAND_MLUX &&
        ((uint64_t)d_mlux * UINT64_C(20)) >= (uint64_t)last_mlux) {
        return 1;
    }
    d_cct = (cur_cct_k >= last_cct_k) ? (cur_cct_k - last_cct_k) : (last_cct_k - cur_cct_k);
    if (d_cct >= TB376FC_IMU_ALS_DEADBAND_CCT_K) {
        return 1;
    }
    if (now_ms < last_sent_ms || (now_ms - last_sent_ms) >= TB376FC_IMU_ALS_KEEPALIVE_MS) {
        return 1;
    }
    return 0;
}

/* Pure freestanding worker cadence & ADSP GLINK gate helper:
 * When standby_paused != 0, sets *out_poll_glink = 0 (skips BOTH FastRPC and QSH
 * IPCRTR glink_recv so Audio T4 200 ms hold expires and RPMh cx/mx/xo rails drop)
 * and returns TB376FC_IMU_STANDBY_SLEEP_MS (15000 ms). */
static inline uint32_t tb376fc_imu_worker_poll_plan(
    uint32_t frpc_busy,
    uint32_t standby_paused,
    uint32_t accel_subscribed,
    uint32_t *out_poll_glink) {
    if (standby_paused != 0U) {
        if (out_poll_glink) {
            *out_poll_glink = 0U;
        }
        return TB376FC_IMU_STANDBY_SLEEP_MS;
    }
    if (out_poll_glink) {
        *out_poll_glink = 1U;
    }
    if (frpc_busy != 0U) {
        return UINT32_C(2);
    }
    return (accel_subscribed != 0U) ? UINT32_C(20) : UINT32_C(50);
}

/* S2Idle 0 Hz park predicate: once standby_paused == 1, display panel is off,
 * display symbol is linked (NativeLegacyDisplay calls tb376fc_imu_notify_wake()
 * on every wake path), and no boot-test timer is pending, imuWorkerMain() can
 * safely enter indefinite IOLockSleep (0 Hz, 0 kernel timers) until display wake
 * or tb376fc_imu_stop(). */
static inline int tb376fc_imu_should_sleep_indefinitely(
    uint32_t standby_paused,
    uint32_t has_panel_sym,
    uint32_t panel_powered,
    uint32_t boot_timer_pending) {
    return (standby_paused != 0U &&
            has_panel_sym != 0U &&
            panel_powered == 0U &&
            boot_timer_pending == 0U) ? 1 : 0;
}

/* FastRPC control handshake timeout guard: prevents a wedged kFrpcWait* state
 * from blocking S2Idle standby-pause forever (state 1..4 = WaitAttach..WaitRegDl). */
#define TB376FC_IMU_FRPC_HANDSHAKE_TIMEOUT_MS UINT64_C(10000)

static inline int tb376fc_imu_frpc_handshake_timed_out(
    uint32_t frpc_state,
    uint64_t start_ms,
    uint64_t now_ms,
    uint64_t timeout_ms) {
    if (frpc_state < 1U || frpc_state > 4U) {
        return 0;
    }
    if (start_ms == 0ULL || timeout_ms == 0ULL || now_ms < start_ms) {
        return 0;
    }
    return ((now_ms - start_ms) >= timeout_ms) ? 1 : 0;
}

/* Pure freestanding diagnostic IORegistry publish & DRI GPIO136 sampling cadence helpers:
 * CoreMotion/SpringBoard consume HID reports (not TB376FCImuService IORegistry properties),
 * so steady-state live QSH 20 Hz accel samples throttle the 14x setProperty() diagnostic update
 * to 1 Hz (immediate on orientation change, first 5 samples, or SW_INJECT), and live QSH
 * throttles diagnostic TLMM GPIO136 MMIO reads from 50 Hz to 1 Hz. */
#define TB376FC_IMU_STATS_PUB_INTERVAL_MS UINT64_C(1000)
#define TB376FC_IMU_DRI_LIVE_INTERVAL_MS  UINT64_C(1000)

static inline int tb376fc_imu_should_publish_stats(
    uint32_t source,
    int orient_changed,
    uint32_t live_samples,
    uint8_t has_published,
    uint64_t last_pub_ms,
    uint64_t now_ms) {
    if (has_published == 0U || orient_changed != 0 ||
        source == TB376FC_IMU_SRC_SW_INJECT || live_samples <= 5U) {
        return 1;
    }
    if (now_ms < last_pub_ms || (now_ms - last_pub_ms) >= TB376FC_IMU_STATS_PUB_INTERVAL_MS) {
        return 1;
    }
    return 0;
}

static inline int tb376fc_imu_should_sample_dri_gpio(
    uint32_t qsh_accel_subscribed,
    uint8_t has_sampled,
    uint64_t last_sample_ms,
    uint64_t now_ms) {
    if (qsh_accel_subscribed == 0U || has_sampled == 0U) {
        return 1;
    }
    if (now_ms < last_sample_ms || (now_ms - last_sample_ms) >= TB376FC_IMU_DRI_LIVE_INTERVAL_MS) {
        return 1;
    }
    return 0;
}

/* ========================================================================= */
/* 4. Data Structures                                                        */
/* ========================================================================= */
typedef struct Tb376fcImuSample {
    int32_t  accel_ug[3];   /* X, Y, Z in micro-g (1g = 1,000,000 ug) */
    int32_t  gyro_mdps[3];  /* X, Y, Z in milli-deg/s */
    uint8_t  has_accel;
    uint8_t  has_gyro;
    uint8_t  source;        /* Tb376fcImuSource */
    uint8_t  has_als;
    uint64_t timestamp_ns;
    uint32_t gravity_mag_mg;
    uint8_t  stationary_1g;
    uint8_t  orientation;
    uint8_t  has_hall;
    uint8_t  hall_closed;
    uint32_t als_mlux;      /* GS6155 illuminance in milli-lux */
    uint32_t als_raw;       /* GS6155 ch1 (CCT / raw count) */
    uint32_t hall_raw_type; /* sns_hall_event_type raw enum */
    uint32_t als_f2;        /* GS6155 optional ch2 (milli-units / 1000) */
    uint8_t  als_cnt;
    uint8_t  has_rgb;
    uint8_t  reserved_pad[2];
    uint32_t rgb_raw[3];    /* Optional QSH rgb sensor R, G, B (milli-units) */
} Tb376fcImuSample;

typedef struct Tb376fcImuOrientFilter {
    uint8_t  stable_orient;
    uint8_t  candidate_orient;
    uint8_t  has_candidate;
    uint8_t  initialized;
    uint64_t candidate_since_ms;
    uint64_t debounce_ms;
    uint32_t transitions;
    uint32_t samples_processed;
} Tb376fcImuOrientFilter;

typedef struct Tb376fcImuSuid {
    uint64_t lo;
    uint64_t hi;
    uint8_t  valid;
    uint8_t  reserved[7];
} Tb376fcImuSuid;

typedef struct Tb376fcImuQrtrState {
    uint8_t  hdr_ver;       /* 1 (32B v1) or 3 (16B v3) */
    uint8_t  hello_seen;
    uint8_t  sns_client_found;
    uint8_t  accel_subscribed;
    uint8_t  gyro_subscribed;
    uint8_t  als_subscribed;
    uint8_t  hall_subscribed;
    uint8_t  als_fallback_sent;
    uint32_t sns_node;
    uint32_t sns_port;
    uint32_t sns_ver_inst;
    uint16_t qmi_txn_id;
    uint16_t reserved1;
    Tb376fcImuSuid accel_suid;
    Tb376fcImuSuid gyro_suid;
    Tb376fcImuSuid als_suid;
    Tb376fcImuSuid hall_suid;
    Tb376fcImuSuid rgb_suid;
    uint8_t  rgb_subscribed;
    uint8_t  reserved_qrtr[3];
    uint32_t rgb_events_decoded;
    uint32_t rx_packets;
    uint32_t tx_packets;
    uint32_t qsh_events_decoded;
    uint32_t registry_reqs_served;
    uint32_t als_events_decoded;
    uint32_t hall_events_decoded;
} Tb376fcImuQrtrState;

typedef struct Tb376fcImuStats {
    uint32_t mode;
    int32_t  status;
    uint32_t active_source;
    uint32_t live_samples;
    uint32_t injected_samples;
    uint32_t orient_transitions;
    uint32_t stationary_1g_ok;
    uint32_t gravity_mag_mg;
    int32_t  last_accel_mg[3];
    int32_t  last_gyro_mdps[3];
    uint32_t last_orientation;
    uint32_t qrtr_sns_found;
    uint32_t hid2_fed_count;
    uint32_t dri_gpio_level;
} Tb376fcImuStats;

/* ========================================================================= */
/* 5. Pure Freestanding Core APIs (Host-Testable & Kernel-Safe)              */
/* ========================================================================= */
bool     tb376fc_imu_is_forbidden_pa(uint64_t pa, uint64_t byte_len);
int      tb376fc_imu_resolve_boot_mode(const char *boot_args, uint32_t *out_test_rot);

/* Pure-integer IEEE-754 binary32 decoders (0 FP/SIMD instructions!) */
int      tb376fc_imu_f32_mps2_to_ug(uint32_t f32_bits, int32_t *out_ug);
int      tb376fc_imu_f32_rads_to_mdps(uint32_t f32_bits, int32_t *out_mdps);
int      tb376fc_imu_f32_to_mlux(uint32_t f32_bits, uint32_t *out_mlux);

/* ST LSM6DSV raw 12-byte burst decoder (OUTX_L_G..OUTZ_H_A) + TB376FC (-x,-y,+z) orient + fac_cal */
int      tb376fc_imu_lsm6dsv_decode_raw(
             const uint8_t raw12[12],
             uint8_t fs_xl_g,
             uint16_t fs_g_dps,
             bool apply_tb376fc_orient,
             bool apply_fac_cal,
             Tb376fcImuSample *out_sample);

/* Integer gravity magnitude & 4-way orientation hysteresis filter */
uint32_t tb376fc_imu_isqrt64(uint64_t v);
bool     tb376fc_imu_verify_gravity_1g(
             int32_t ax_ug, int32_t ay_ug, int32_t az_ug,
             uint32_t *out_mag_mg);
void     tb376fc_imu_orient_init(Tb376fcImuOrientFilter *flt, uint8_t initial_orient, uint64_t debounce_ms);
uint8_t  tb376fc_imu_orient_classify_instant(int32_t ax_mg, int32_t ay_mg, int32_t az_mg);
uint8_t  tb376fc_imu_orient_step(
             Tb376fcImuOrientFilter *flt,
             int32_t ax_mg, int32_t ay_mg, int32_t az_mg,
             uint64_t now_ms,
             bool immediate,
             int *out_changed);
int      tb376fc_imu_orient_to_gravity_mg(uint8_t orient, int32_t out_mg[3]);

/* QRTR v1/v3 + QMI SNS_CLIENT_SVC (0x190) + QSH Protobuf Wire Codec */
void     tb376fc_imu_qrtr_init(Tb376fcImuQrtrState *st);
size_t   tb376fc_imu_qrtr_pack(
             uint8_t hdr_ver,
             uint32_t src_node, uint32_t src_port,
             uint32_t dst_node, uint32_t dst_port,
             uint32_t pkt_type,
             const void *payload, size_t payload_len,
             uint8_t *out_buf, size_t out_cap);
int      tb376fc_imu_qrtr_unpack(
             const uint8_t *frame, size_t frame_len,
             uint8_t *out_ver, uint32_t *out_pkt_type,
             uint32_t *out_src_node, uint32_t *out_src_port,
             uint32_t *out_dst_node, uint32_t *out_dst_port,
             bool *out_confirm_rx,
             const uint8_t **out_payload, size_t *out_payload_len);
size_t   tb376fc_imu_qrtr_build_ctrl_hello(uint8_t hdr_ver, uint8_t *out_buf, size_t out_cap);
size_t   tb376fc_imu_qrtr_build_ctrl_lookup(
             uint8_t hdr_ver, uint32_t service_id, uint32_t ver_inst,
             uint8_t *out_buf, size_t out_cap);
size_t   tb376fc_imu_qrtr_build_ctrl_resume_tx(
             uint8_t hdr_ver, uint32_t client_node, uint32_t client_port,
             uint32_t peer_node, uint32_t peer_port,
             uint8_t *out_buf, size_t out_cap);

size_t   tb376fc_imu_qsh_build_suid_req(
             uint16_t qmi_txn_id, const char *data_type,
             uint8_t *out_qmi, size_t out_cap);
size_t   tb376fc_imu_qsh_build_sensor_cfg_req(
             uint16_t qmi_txn_id, uint64_t suid_lo, uint64_t suid_hi,
             uint32_t sample_rate_f32_bits,
             uint8_t *out_qmi, size_t out_cap);
size_t   tb376fc_imu_qsh_build_on_change_cfg_req(
             uint16_t qmi_txn_id, uint64_t suid_lo, uint64_t suid_hi,
             uint8_t *out_qmi, size_t out_cap);
int      tb376fc_imu_qsh_parse_qmi_ind(
             const uint8_t *qmi_pkt, size_t qmi_len,
             Tb376fcImuQrtrState *st,
             Tb376fcImuSample *out_sample,
             bool *out_got_suid,
             bool *out_got_sample);

/* QSH2 Wire Packet Builder (CRC16-CCITT, feeds tb376fc_hid2_feed_qsh_glink_rx) */
uint16_t tb376fc_imu_crc16_ccitt(const uint8_t *data, size_t len);
int      tb376fc_imu_encode_qsh2_imu(
             const Tb376fcImuSample *sample,
             uint32_t seq,
             uint8_t out_pkt[TB376FC_IMU_QSH2_IMU_PKT_BYTES]);
int      tb376fc_imu_encode_qsh2_als(
             uint32_t illuminance_mlux,
             uint16_t color_temp_k,
             uint16_t cx_1e4,
             uint16_t cy_1e4,
             uint32_t seq,
             uint8_t out_pkt[TB376FC_IMU_QSH2_ALS_PKT_BYTES]);

/* ========================================================================= */
/* 6. Kernel Runtime Entrypoints, Test Injection Hook & Exported Telemetry   */
/* ========================================================================= */
extern volatile uint32_t tb376fc_imu_mode;
extern volatile int32_t  tb376fc_imu_status;
extern volatile uint32_t tb376fc_imu_active_source;
extern volatile uint32_t tb376fc_imu_live_samples;
extern volatile uint32_t tb376fc_imu_injected_samples;
extern volatile uint32_t tb376fc_imu_orient_transitions;
extern volatile uint32_t tb376fc_imu_stationary_1g_ok;
extern volatile uint32_t tb376fc_imu_gravity_mag_mg;
extern volatile int32_t  tb376fc_imu_last_ax_mg;
extern volatile int32_t  tb376fc_imu_last_ay_mg;
extern volatile int32_t  tb376fc_imu_last_az_mg;
extern volatile uint32_t tb376fc_imu_last_orient;
extern volatile uint32_t tb376fc_imu_qrtr_sns_found;
extern volatile uint32_t tb376fc_imu_hid2_fed_count;

int      tb376fc_imu_probe(void);
int      tb376fc_imu_start(void);
void     tb376fc_imu_stop(void);
void     tb376fc_imu_notify_wake(void);
int      tb376fc_imu_get_stats(Tb376fcImuStats *out_stats);

/* Software test injection hook (stationary automated rotation verification) */
int      tb376fc_imu_inject_accel_mg(int32_t ax_mg, int32_t ay_mg, int32_t az_mg);
int      tb376fc_imu_inject_orientation(uint8_t orient);
void     tb376fc_imu_clear_injection(void);

/* LID-WAKE-01: Coalesce queued QSH hall indications on standby-resume and
 * reconcile against live RO TLMM GPIO135 (GPIO135 ALWAYS WINS when valid/armed,
 * even if the ADSP GLINK RX ring is truncated across poll ticks). */
#define TB376FC_IMU_QRTR_RX_SLICE_NORMAL   8U
#define TB376FC_IMU_QRTR_RX_SLICE_RESUME   32U
#define TB376FC_IMU_RESUME_DRAIN_MAX_TICKS 5U

typedef struct Tb376fcImuQshHallBurst {
    uint32_t event_count;      /* Number of QSH hall indications decoded in this burst */
    uint8_t  last_qsh_closed;  /* Closed state of the last QSH hall indication in burst */
    uint8_t  effective_closed; /* Final state fed to hid2 after GPIO135 reconciliation */
    uint8_t  gpio_overrode;    /* 1 if live GPIO135 disagreed with last_qsh_closed */
    uint8_t  reserved;
} Tb376fcImuQshHallBurst;

static inline int tb376fc_imu_reconcile_qsh_hall_burst(
    uint32_t burst_event_count,
    uint8_t last_qsh_closed,
    int gpio_valid,
    uint8_t gpio_closed,
    Tb376fcImuQshHallBurst *out) {
    if (burst_event_count == 0U) {
        if (out) {
            out->event_count = 0U;
            out->last_qsh_closed = 0U;
            out->effective_closed = 0U;
            out->gpio_overrode = 0U;
            out->reserved = 0U;
        }
        return 0;
    }
    const uint8_t normQsh = last_qsh_closed ? 1U : 0U;
    const uint8_t normGpio = gpio_closed ? 1U : 0U;
    const uint8_t eff = (gpio_valid != 0) ? normGpio : normQsh;
    const uint8_t ovr = (gpio_valid != 0 && normGpio != normQsh) ? 1U : 0U;
    if (out) {
        out->event_count = burst_event_count;
        out->last_qsh_closed = normQsh;
        out->effective_closed = eff;
        out->gpio_overrode = ovr;
        out->reserved = 0U;
    }
    return 1;
}

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_IMU_H */
