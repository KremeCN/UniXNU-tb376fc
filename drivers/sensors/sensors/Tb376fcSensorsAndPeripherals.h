/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735 / TUNAP)
 * Sensors & HID Peripherals — iPadOS 27.0.1 (24A446) XNU Kernel Driver:
 *   1. Read-Only Folio Smart-Cover & Magnetic Pen-Dock Hall Sensor IOHIDDevice (0 HW writes)
 *   2. Novatek NT36536 Active Stylus Digitizer (0x0D/0x02 Pen) Frame Decoder & IOHIDDevice
 *   3. Pluggable QSH/GLINK 3D Accel + 3D Gyro + Orientation + ALS IOHIDDevice (HW_ABSENT fail-closed)
 *   4. Lenovo Pogo-Pin Magnetic Keyboard + Trackpad RO Probe & HID Translator (HW_ABSENT fail-closed)
 *
 * Strictly freestanding C11 (-std=c11 -pedantic) & C++17 compatible, -mgeneral-regs-only (0 FP/SIMD).
 * STRICT 24A446 INVARIANT: Consumer Menu (0x0C / 0x40) is NEVER declared in any HID report descriptor.
 */

#ifndef TB376FC_SENSORS_AND_PERIPHERALS_H
#define TB376FC_SENSORS_AND_PERIPHERALS_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Status and error codes */
enum {
    TB376FC_HID2_OK                  = 0,
    TB376FC_HID2_ERR_BAD_ARG         = -1,
    TB376FC_HID2_ERR_DISABLED        = -2,
    TB376FC_HID2_ERR_FORBIDDEN_PA    = -3,
    TB376FC_HID2_ERR_FORBIDDEN_USAGE = -4,
    TB376FC_HID2_ERR_IO              = -5,
    TB376FC_HID2_ERR_BAD_DESC        = -6,
    TB376FC_HID2_ERR_BAD_MAGIC       = -7,
    TB376FC_HID2_ERR_BAD_VERSION     = -8,
    TB376FC_HID2_ERR_TRUNCATED       = -9,
    TB376FC_HID2_ERR_BAD_CHECKSUM    = -10,
    TB376FC_HID2_ERR_OUT_OF_RANGE    = -11,
    TB376FC_HID2_ERR_HW_ABSENT       = -12
};

/* Boot-arg modes (fail-closed OFF default; PROBE_RO overrides ACTIVE) */
enum {
    TB376FC_HID2_MODE_OFF      = 0,
    TB376FC_HID2_MODE_PROBE_RO = 1,
    TB376FC_HID2_MODE_ACTIVE   = 2
};

/* Verified SM8735 physical address windows & forbidden regions */
#define TB376FC_HID2_TLMM_UNBACKED_BASE      0x0f000000ULL
#define TB376FC_HID2_TLMM_UNBACKED_SIZE      0x00100000ULL
#define TB376FC_HID2_TLMM_PHYS_BASE          0x0f100000ULL
#define TB376FC_HID2_TLMM_PHYS_SIZE          0x00b00000ULL
#define TB376FC_HID2_TLMM_GPIO_STRIDE        0x00001000ULL
#define TB376FC_HID2_TLMM_GPIO_COUNT         192U
#define TB376FC_HID2_TLMM_CFG_OFF            0x000U
#define TB376FC_HID2_TLMM_IN_OUT_OFF         0x004U
#define TB376FC_HID2_TLMM_GPIO_IN_BIT        0x1U

#define TB376FC_HID2_DISP_RDUMP_BASE         0xfc800000ULL
#define TB376FC_HID2_DISP_RDUMP_SIZE         0x00800000ULL
#define TB376FC_HID2_HIGH_CRASH_BASE         0x9f4110000ULL
#define TB376FC_HID2_HIGH_CRASH_END          0xa00000000ULL

/* Verified Hall & Pogo TLMM GPIO indices from running.dts & gpio-debug.txt */
#define TB376FC_HID2_GPIO_FOLIO_HALL         135U /* novatek,hall-gpio (idle=0 open, 1=closed) */
#define TB376FC_HID2_GPIO_PEN1_HALL          157U /* hall,pen1-gpios   (idle=1, active-low=0)  */
#define TB376FC_HID2_GPIO_PEN2_HALL          78U  /* hall,pen2-gpios   (idle=1, active-low=0)  */
#define TB376FC_HID2_GPIO_PEN3_HALL          129U /* hall,pen3-gpios   (idle=1, active-low=0)  */
#define TB376FC_HID2_GPIO_POGO_PLUG          167U /* hall,pogo-gpios / lenovo_kb plug-gpios (active-low) */
#define TB376FC_HID2_GPIO_POGO_WAKE          76U  /* lenovo_kb uart-wake-gpios */
#define TB376FC_HID2_GPIO_POGO_PWR_EN        79U  /* lenovo_kb power-en-gpios  */
#define TB376FC_HID2_GPIO_POGO_PUPD          180U /* lenovo_kb pupd-gpios      */
#define TB376FC_HID2_GPIO_POGO_UART_TX       46U  /* qupv3_se15_4uart tx       */
#define TB376FC_HID2_GPIO_POGO_UART_RX       47U  /* qupv3_se15_4uart rx       */

/* Verified QUPv3_2 SE7 (qupv3_se15_4uart) Pogo UART MMIO */
#define TB376FC_HID2_POGO_UART_SE_PHYS       0x0089c000ULL
#define TB376FC_HID2_POGO_UART_SE_SIZE       0x00004000ULL
#define TB376FC_HID2_GENI_STATUS_OFF         0x040U
#define TB376FC_HID2_GENI_FW_REV_RO_OFF      0x068U
#define TB376FC_HID2_GENI_RX_FIFO_STATUS_OFF 0x804U

/* Verified HID Usage Pages & Usages (24A446 IOHIDFamily / AppleHIDUsageTables) */
#define TB376FC_HID2_PAGE_GENERIC_DESKTOP    0x0001U
#define TB376FC_HID2_PAGE_DEVICE_CONTROLS    0x0006U
#define TB376FC_HID2_PAGE_KEYBOARD           0x0007U
#define TB376FC_HID2_PAGE_BUTTON             0x0009U
#define TB376FC_HID2_PAGE_CONSUMER           0x000CU
#define TB376FC_HID2_PAGE_DIGITIZER          0x000DU
#define TB376FC_HID2_PAGE_SENSOR             0x0020U
#define TB376FC_HID2_PAGE_APPLE_VENDOR       0xFF00U
#define TB376FC_HID2_PAGE_APPLE_SMART_COVER  0xFF09U /* 24A446 backboardd BKSmartCoverHIDEventProcessor */
#define TB376FC_HID2_PAGE_APPLE_MOTION       0xFF0CU
#define TB376FC_HID2_PAGE_APPLE_SENSOR       0xFF15U

/* Forbidden 24A446 backboardd Consumer Menu usage */
#define TB376FC_HID2_FORBIDDEN_CONSUMER_MENU 0x0040U

/* Descriptor sizes & report byte sizes */
#define TB376FC_HID2_HALL_DESC_BYTES         31U
#define TB376FC_HID2_HALL_REPORT_ID          1U
#define TB376FC_HID2_HALL_REPORT_BYTES       2U

#define TB376FC_HID2_STYLUS_DESC_BYTES       110U
#define TB376FC_HID2_STYLUS_REPORT_ID        2U
#define TB376FC_HID2_STYLUS_REPORT_BYTES     13U

#define TB376FC_HID2_QSH_DESC_BYTES          145U
#define TB376FC_HID2_QSH_REPORT_ID_ACCEL     1U
#define TB376FC_HID2_QSH_ACCEL_REPORT_BYTES  8U
#define TB376FC_HID2_QSH_REPORT_ID_GYRO      2U
#define TB376FC_HID2_QSH_GYRO_REPORT_BYTES   13U
#define TB376FC_HID2_QSH_REPORT_ID_ALS       3U
#define TB376FC_HID2_QSH_ALS_REPORT_BYTES    11U

/* baseline AppleVendor Accelerometer (0xFF00/0x03) + 0x20/0x73 Accel3D + 0xFF0C (0x64..0x6A) Orientation + 0x20/0x030E Feature */
#define TB376FC_HID2_ORIENT_ACCEL_DESC_BYTES   95U
#define TB376FC_HID2_ORIENT_ACCEL_REPORT_ID    1U
#define TB376FC_HID2_ORIENT_ACCEL_REPORT_BYTES 8U
#define TB376FC_HID2_ORIENT_USAGE_BASE         0x64U /* kHIDUsage_AppleVendorMotion_DeviceOrientationTypeAmbiguous */
#define TB376FC_HID2_ORIENT_USAGE_MAX          0x6AU /* kHIDUsage_AppleVendorMotion_DeviceOrientationTypeFaceDown  */

/* CoreMotion CLOrientationNotifier DeviceOrientation HID Device (0x0020/0x008A -> 0xFF0C 0x64..0x6A + 0xFF15/0x0002 8B ts + 0x20/0x030E Feature) */
#define TB376FC_HID2_USAGE_SNSR_DEVICE_ORIENT   0x008AU /* kHIDUsage_Snsr_Orientation_DeviceOrientation */
#define TB376FC_HID2_DEVICE_ORIENT_DESC_BYTES   86U
#define TB376FC_HID2_DEVICE_ORIENT_REPORT_ID    1U
#define TB376FC_HID2_DEVICE_ORIENT_REPORT_BYTES 10U

/* CoreMotion CLGyro AppleVendor Gyro HID Device (0xFF00/0x09 -> 0x20/0x76 Gyrometer 3D + 0x20/0x030E Feature) */
#define TB376FC_HID2_ORIENT_GYRO_DESC_BYTES     70U
#define TB376FC_HID2_ORIENT_GYRO_REPORT_ID      1U
#define TB376FC_HID2_ORIENT_GYRO_REPORT_BYTES   7U
#define TB376FC_HID2_SENSOR_PROP_FEATURE_ID     1U

/* Dedicated AppleVendor Ambient Light Sensor HID Device (0xFF00/0x04 -> 0x20/0x41 ALS + 0x20/0x030E Feature) */
#define TB376FC_HID2_ALS_DESC_BYTES             83U
#define TB376FC_HID2_ALS_REPORT_ID              1U
#define TB376FC_HID2_ALS_REPORT_BYTES           11U

#define TB376FC_HID2_POGO_DESC_BYTES         153U
#define TB376FC_HID2_POGO_REPORT_ID_KBD      1U
#define TB376FC_HID2_POGO_KBD_REPORT_BYTES   9U
#define TB376FC_HID2_POGO_REPORT_ID_MEDIA    2U
#define TB376FC_HID2_POGO_MEDIA_REPORT_BYTES 2U
#define TB376FC_HID2_POGO_REPORT_ID_TPAD     3U
#define TB376FC_HID2_POGO_TPAD_REPORT_BYTES  7U

/* Hall SmartCover bitmask (Usage Page 0xFF06) */
enum {
    TB376FC_HID2_HALL_BIT_COVER_CLOSED = (1U << 0), /* Usage 0x01 Open/Close */
    TB376FC_HID2_HALL_BIT_FLAP1_CLOSED = (1U << 1), /* Usage 0x02 Flap1      */
    TB376FC_HID2_HALL_BIT_FOLIO_ATTACH = (1U << 2), /* Usage 0x03 Attach     */
    TB376FC_HID2_HALL_BIT_PEN1_DOCKED  = (1U << 3), /* Usage 0x10 Pen1       */
    TB376FC_HID2_HALL_BIT_PEN2_DOCKED  = (1U << 4), /* Usage 0x11 Pen2       */
    TB376FC_HID2_HALL_BIT_PEN3_DOCKED  = (1U << 5)  /* Usage 0x12 Pen3       */
};

/* NT36536 Active Stylus geometry & constants */
#define TB376FC_HID2_NT36536_CASCADE_BYTES   108U
#define TB376FC_HID2_NT36536_PEN_OFFSET      66U
#define TB376FC_HID2_NT36536_PEN_BYTES       13U
#define TB376FC_HID2_NT36536_RAW_X_MAX       21900U
#define TB376FC_HID2_NT36536_RAW_Y_MAX       35040U
#define TB376FC_HID2_PANEL_WIDTH             3504U
#define TB376FC_HID2_PANEL_FULL_HEIGHT       2190U
#define TB376FC_HID2_PANEL_SAFE_TOP_OFFSET   600U
#define TB376FC_HID2_PANEL_SAFE_HEIGHT       1590U
#define TB376FC_HID2_STYLUS_PRESSURE_MAX     4095U
#define TB376FC_HID2_STYLUS_TILT_MIN         (-90)
#define TB376FC_HID2_STYLUS_TILT_MAX         90
#define TB376FC_HID2_STYLUS_HOVER_Z_MAX      1023U

enum {
    TB376FC_HID2_VIEWPORT_SAFE_GOP   = 0,
    TB376FC_HID2_VIEWPORT_FULL_PANEL = 1
};

enum {
    TB376FC_HID2_STYLUS_SW_TIP       = (1U << 0),
    TB376FC_HID2_STYLUS_SW_BARREL    = (1U << 1),
    TB376FC_HID2_STYLUS_SW_INVERT    = (1U << 2),
    TB376FC_HID2_STYLUS_SW_ERASER    = (1U << 3),
    TB376FC_HID2_STYLUS_SW_IN_RANGE  = (1U << 4),
    TB376FC_HID2_STYLUS_SW_BARREL2   = (1U << 5)
};

/* QSH / GLINK sensor bridge wire framing (Track-3 compatible) */
#define TB376FC_HID2_QSH_MAGIC               0x51534832U /* "QSH2" */
#define TB376FC_HID2_QSH_VERSION             1U
#define TB376FC_HID2_QSH_ADSP_REMOTE_PID     2U
#define TB376FC_HID2_QSH_ACCEL_MAX_UG        16000000    /* +-16g in micro-g */
#define TB376FC_HID2_QSH_GYRO_MAX_MDPS       4000000     /* +-4000 deg/s in mdeg/s */
#define TB376FC_HID2_QSH_ALS_MAX_MLUX        200000000U  /* 200,000 lux in milli-lux */
#define TB376FC_HID2_QSH_SENTINEL_I32        0x7fffffff

enum {
    TB376FC_HID2_QSH_MSG_DISCOVERY = 1,
    TB376FC_HID2_QSH_MSG_IMU       = 2,
    TB376FC_HID2_QSH_MSG_ALS       = 3,
    TB376FC_HID2_QSH_MSG_COMBINED  = 4
};

enum {
    TB376FC_HID2_QSH_FLAG_ACCEL = (1U << 0),
    TB376FC_HID2_QSH_FLAG_GYRO  = (1U << 1),
    TB376FC_HID2_QSH_FLAG_ALS   = (1U << 2)
};

/* AppleVendorMotion (0xFF0C) device orientation enum matching 24A446 IOHIDEventDriver */
enum {
    TB376FC_HID2_ORIENT_AMBIGUOUS            = 1U,
    TB376FC_HID2_ORIENT_PORTRAIT             = 2U,
    TB376FC_HID2_ORIENT_PORTRAIT_UPSIDE_DOWN = 3U,
    TB376FC_HID2_ORIENT_LANDSCAPE_LEFT       = 4U,
    TB376FC_HID2_ORIENT_LANDSCAPE_RIGHT      = 5U,
    TB376FC_HID2_ORIENT_FACE_UP              = 6U,
    TB376FC_HID2_ORIENT_FACE_DOWN            = 7U
};

/* Pogo keyboard / trackpad framing */
#define TB376FC_HID2_POGO_SYNC0              0x5AU
#define TB376FC_HID2_POGO_SYNC1              0xA5U
#define TB376FC_HID2_POGO_MAX_PAYLOAD        32U
#define TB376FC_HID2_POGO_KRO_COUNT          6U

enum {
    TB376FC_HID2_POGO_PKT_DOCK_HELLO = 0x01U,
    TB376FC_HID2_POGO_PKT_KEY_STATE  = 0x02U,
    TB376FC_HID2_POGO_PKT_TRACKPAD   = 0x03U
};

enum {
    TB376FC_HID2_MEDIA_BRIGHTNESS_UP   = (1U << 0), /* 0x0C / 0x006F */
    TB376FC_HID2_MEDIA_BRIGHTNESS_DOWN = (1U << 1), /* 0x0C / 0x0070 */
    TB376FC_HID2_MEDIA_PLAY_PAUSE      = (1U << 2), /* 0x0C / 0x00CD */
    TB376FC_HID2_MEDIA_MUTE            = (1U << 3), /* 0x0C / 0x00E2 */
    TB376FC_HID2_MEDIA_VOL_UP          = (1U << 4), /* 0x0C / 0x00E9 */
    TB376FC_HID2_MEDIA_VOL_DOWN        = (1U << 5), /* 0x0C / 0x00EA */
    TB376FC_HID2_MEDIA_SPOTLIGHT       = (1U << 6)  /* 0x0C / 0x0221 */
};

/* Read-only MMIO callback table (structurally read-only: NO write callback exists) */
typedef struct Tb376fcHid2RoMmioOps {
    void *ctx;
    int (*read32)(void *ctx, uint64_t physAddr, uint32_t *outVal);
} Tb376fcHid2RoMmioOps;

/* HID report descriptor validation summary */
typedef struct Tb376fcHid2DescInfo {
    uint32_t collectionDepthMax;
    uint32_t applicationCollections;
    uint32_t reportIdCount;
    uint32_t totalInputBits;
    uint32_t consumerMenuDetected;
} Tb376fcHid2DescInfo;

/* Default folio magnetic Hall debounce durations (asymmetric to filter hinge chatter) */
#define TB376FC_HID2_HALL_DEBOUNCE_OPEN_MS   60U
#define TB376FC_HID2_HALL_DEBOUNCE_CLOSE_MS  80U

/* 1. Hall / Smart-Cover & Pen-Dock state */
typedef struct Tb376fcHid2HallConfig {
    uint32_t folioGpio;
    uint8_t  folioActiveLow;
    uint8_t  enablePenHallCluster;
    uint16_t reserved;
    uint32_t debounceMs;
    uint32_t closeDebounceMs;
} Tb376fcHid2HallConfig;

typedef struct Tb376fcHid2HallSample {
    uint8_t  folioRawLevel;
    uint8_t  pen1RawLevel;
    uint8_t  pen2RawLevel;
    uint8_t  pen3RawLevel;
    uint8_t  pogoRawLevel;
    uint8_t  rawMask;
    uint16_t reserved;
    uint32_t folioCfgReg;
} Tb376fcHid2HallSample;

typedef struct Tb376fcHid2HallState {
    Tb376fcHid2HallConfig cfg;
    uint8_t  initialized;
    uint8_t  stableMask;
    uint8_t  candidateMask;
    uint8_t  pendingCandidate;
    uint64_t candidateSinceMs;
    uint32_t transitionCount;
    uint32_t glitchRejectedCount;
    uint32_t sampleCount;
} Tb376fcHid2HallState;

/* 2. Novatek NT36536 Active Stylus decoded frame */
typedef struct Tb376fcHid2StylusFrame {
    uint8_t  penFormatId;
    uint8_t  inRange;
    uint8_t  tipSwitch;
    uint8_t  barrelSwitch;
    uint8_t  barrelSwitch2;
    uint8_t  invert;
    uint8_t  eraser;
    uint8_t  switchMask;
    uint16_t rawX;
    uint16_t rawY;
    uint16_t x;
    uint16_t y;
    uint16_t pressure;
    int8_t   tiltX;
    int8_t   tiltY;
    uint16_t hoverDistance;
    uint8_t  batteryPct;
    uint8_t  clampedToSafeViewport;
} Tb376fcHid2StylusFrame;

/* 3. Pluggable QSH / GLINK Accel + Gyro + ALS bridge structs */
typedef struct Tb376fcHid2QshWireHeader {
    uint32_t magic;
    uint8_t  version;
    uint8_t  msgType;
    uint8_t  sensorFlags;
    uint8_t  reserved0;
    uint16_t payloadBytes;
    uint16_t crc16;
    uint32_t seq;
} Tb376fcHid2QshWireHeader;

typedef struct Tb376fcHid2QshImuPayload {
    int32_t accelUgX;
    int32_t accelUgY;
    int32_t accelUgZ;
    int32_t gyroMdpsX;
    int32_t gyroMdpsY;
    int32_t gyroMdpsZ;
} Tb376fcHid2QshImuPayload;

typedef struct Tb376fcHid2QshAlsPayload {
    uint32_t illuminanceMlux;
    uint16_t colorTempK;
    uint16_t chromaticityX1e4;
    uint16_t chromaticityY1e4;
    uint16_t reserved;
} Tb376fcHid2QshAlsPayload;

typedef struct Tb376fcHid2QshState {
    uint8_t  initialized;
    uint8_t  livePresent;
    uint8_t  discoveredMask;
    uint8_t  hasAccel;
    uint8_t  hasGyro;
    uint8_t  hasAls;
    uint8_t  orientation;
    uint8_t  reserved;
    int16_t  accelMgX;
    int16_t  accelMgY;
    int16_t  accelMgZ;
    int16_t  pad0;
    int32_t  gyroMdpsX;
    int32_t  gyroMdpsY;
    int32_t  gyroMdpsZ;
    uint32_t illuminanceLux;
    uint16_t colorTempK;
    uint16_t chromaticityX1e4;
    uint16_t chromaticityY1e4;
    uint16_t pad1;
    uint32_t lastSeq;
    uint32_t validPackets;
    uint32_t rejectedPackets;
    uint32_t illuminanceMlux;
} Tb376fcHid2QshState;

/* 4. Pogo-Pin Magnetic Keyboard + Trackpad probe & stream translator */
typedef struct Tb376fcHid2PogoProbeReport {
    int      status;
    uint8_t  plugRawLevel;
    uint8_t  physicallyDocked;
    uint8_t  wakeRawLevel;
    uint8_t  powerEnRawLevel;
    uint8_t  pupdRawLevel;
    uint8_t  uartTxRawLevel;
    uint8_t  uartRxRawLevel;
    uint8_t  uartInspected;
    uint32_t uartFwRevRo;
    uint32_t uartGeniStatus;
} Tb376fcHid2PogoProbeReport;

typedef struct Tb376fcHid2PogoState {
    uint8_t  initialized;
    uint8_t  physicallyDocked;
    uint8_t  handshakeComplete;
    uint8_t  hasTrackpad;
    uint16_t accessoryHwId;
    uint16_t accessoryFwVer;
    /* Byte-stream deframer */
    uint8_t  rxStage;
    uint8_t  rxPktType;
    uint8_t  rxExpectedLen;
    uint8_t  rxCollectedLen;
    uint8_t  rxPayload[TB376FC_HID2_POGO_MAX_PAYLOAD];
    /* Latest decoded HID reports */
    uint8_t  kbdDirty;
    uint8_t  mediaDirty;
    uint8_t  tpadDirty;
    uint8_t  modifiers;
    uint8_t  keycodes[TB376FC_HID2_POGO_KRO_COUNT];
    uint8_t  mediaMask;
    uint8_t  tpadButtons;
    int16_t  tpadDx;
    int16_t  tpadDy;
    int8_t   tpadWheel;
    uint8_t  pad0;
    uint32_t framesOk;
    uint32_t framesBadCrc;
    uint32_t forbiddenMenuFiltered;
} Tb376fcHid2PogoState;

/* Unified RO hardware probe snapshot */
typedef struct Tb376fcHid2ProbeSummary {
    int                        mode;
    int                        hallStatus;
    int                        pogoStatus;
    int                        qshStatus;
    Tb376fcHid2HallSample      hallSample;
    Tb376fcHid2PogoProbeReport pogoReport;
} Tb376fcHid2ProbeSummary;

/* Immutable HID report descriptors (Consumer Menu 0x0C/0x40 strictly ABSENT) */
extern const uint8_t tb376fc_hid2_hall_report_descriptor[TB376FC_HID2_HALL_DESC_BYTES];
extern const uint8_t tb376fc_hid2_stylus_report_descriptor[TB376FC_HID2_STYLUS_DESC_BYTES];            /* SAFE_GOP Y max = 1589 (0x0635) */
extern const uint8_t tb376fc_hid2_stylus_full_panel_report_descriptor[TB376FC_HID2_STYLUS_DESC_BYTES]; /* FULL_PANEL Y max = 2189 (0x088D) */
extern const uint8_t tb376fc_hid2_qsh_report_descriptor[TB376FC_HID2_QSH_DESC_BYTES];
extern const uint8_t tb376fc_hid2_orient_accel_report_descriptor[TB376FC_HID2_ORIENT_ACCEL_DESC_BYTES];
extern const uint8_t tb376fc_hid2_device_orient_report_descriptor[TB376FC_HID2_DEVICE_ORIENT_DESC_BYTES];
extern const uint8_t tb376fc_hid2_orient_gyro_report_descriptor[TB376FC_HID2_ORIENT_GYRO_DESC_BYTES];
extern const uint8_t tb376fc_hid2_als_report_descriptor[TB376FC_HID2_ALS_DESC_BYTES];
extern const uint8_t tb376fc_hid2_pogo_report_descriptor[TB376FC_HID2_POGO_DESC_BYTES];

/* Observable telemetry globals */
extern volatile uint32_t tb376fc_hid2_boot_mode;
extern volatile int      tb376fc_hid2_last_probe_rc;
extern volatile uint32_t tb376fc_hid2_hall_mask;
extern volatile uint32_t tb376fc_hid2_hall_reports_sent;
extern volatile uint32_t tb376fc_hid2_stylus_reports_sent;
extern volatile uint32_t tb376fc_hid2_qsh_live_present;
extern volatile uint32_t tb376fc_hid2_qsh_reports_sent;
extern volatile uint32_t tb376fc_hid2_qsh_last_lux;
extern volatile uint32_t tb376fc_hid2_qsh_last_orient;
extern volatile uint32_t tb376fc_hid2_pogo_docked;
extern volatile uint32_t tb376fc_hid2_pogo_reports_sent;
extern volatile uint32_t tb376fc_hid2_disp_rot;
extern volatile uint32_t tb376fc_hid2_orient_pulses;

/* Safety, boot-arg & descriptor validation APIs */
int      tb376fc_hid2_resolve_boot_mode(int hasActiveArg, uint32_t activeVal,
                                        int hasProbeArg, uint32_t probeVal);
int      tb376fc_hid2_resolve_boot_mode_ext(int hasActiveArg, uint32_t activeVal,
                                           int hasProbeArg, uint32_t probeVal);
uint32_t tb376fc_hid2_orientation_to_apple_usage(uint8_t orient);
void     tb376fc_hid2_orientation_to_gravity_mg(uint8_t orient,
                                                int16_t *outAxMg,
                                                int16_t *outAyMg,
                                                int16_t *outAzMg);
uint8_t  tb376fc_hid2_default_orient_for_disp_rot(uint32_t dispRotDeg);
int      tb376fc_hid2_build_orient_accel_report(int16_t axMg, int16_t ayMg, int16_t azMg,
                                                uint8_t orient,
                                                uint8_t outReport[TB376FC_HID2_ORIENT_ACCEL_REPORT_BYTES]);
int      tb376fc_hid2_build_device_orient_report(uint8_t orient,
                                                 uint8_t outReport[TB376FC_HID2_DEVICE_ORIENT_REPORT_BYTES]);
int      tb376fc_hid2_build_device_orient_report_ts(uint8_t orient,
                                                    uint64_t sensorTs,
                                                    uint8_t outReport[TB376FC_HID2_DEVICE_ORIENT_REPORT_BYTES]);
int      tb376fc_hid2_build_orient_gyro_report(int16_t gxMdps, int16_t gyMdps, int16_t gzMdps,
                                               uint8_t outReport[TB376FC_HID2_ORIENT_GYRO_REPORT_BYTES]);
int      tb376fc_hid2_is_forbidden_phys_range(uint64_t physAddr, uint64_t byteLen);
int      tb376fc_hid2_tlmm_gpio_phys(uint32_t gpioNum, uint32_t regOff, uint64_t *outPhys);
int      tb376fc_hid2_validate_report_descriptor(const uint8_t *desc, size_t len,
                                                 Tb376fcHid2DescInfo *outInfo);

/* 1. Hall / Smart-Cover & Pen-Dock APIs */
Tb376fcHid2HallConfig tb376fc_hid2_hall_default_config(void);
int      tb376fc_hid2_hall_sample_ro(const Tb376fcHid2RoMmioOps *ops,
                                     const Tb376fcHid2HallConfig *cfg,
                                     Tb376fcHid2HallSample *outSample);
int      tb376fc_hid2_hall_init(Tb376fcHid2HallState *st,
                                const Tb376fcHid2HallConfig *cfg,
                                uint8_t initialMask,
                                uint64_t nowMs);
int      tb376fc_hid2_hall_step(Tb376fcHid2HallState *st,
                                uint8_t sampledMask,
                                uint64_t nowMs,
                                int *outChanged,
                                uint8_t *outStableMask);
int      tb376fc_hid2_hall_build_report(uint8_t stableMask,
                                        uint8_t outReport[TB376FC_HID2_HALL_REPORT_BYTES]);
int      tb376fc_hid2_hall_build_resync_open_reports(
                                        uint8_t stableMask,
                                        uint8_t outClosedReport[TB376FC_HID2_HALL_REPORT_BYTES],
                                        uint8_t outOpenReport[TB376FC_HID2_HALL_REPORT_BYTES]);

/* 2. Novatek NT36536 Active Stylus APIs */
const uint8_t *tb376fc_hid2_stylus_descriptor_for_viewport(int viewportMode, size_t *outLen);
uint8_t  tb376fc_hid2_stylus_compute_checksum(const uint8_t *bytes, size_t lenWithoutCsum);
int      tb376fc_hid2_stylus_verify_checksum(const uint8_t *bytes, size_t totalLen);
int      tb376fc_hid2_stylus_decode_subpacket(const uint8_t *subpkt, size_t len,
                                              int viewportMode,
                                              Tb376fcHid2StylusFrame *outFrame);
int      tb376fc_hid2_stylus_decode_nt36536_packet(const uint8_t *cascadePkt, size_t len,
                                                   int viewportMode, int verifyTouchCsum,
                                                   Tb376fcHid2StylusFrame *outFrame);
int      tb376fc_hid2_stylus_build_report(const Tb376fcHid2StylusFrame *frame,
                                          uint8_t outReport[TB376FC_HID2_STYLUS_REPORT_BYTES]);

/* 3. Pluggable QSH / GLINK Accel + Gyro + ALS APIs */
uint16_t tb376fc_hid2_crc16_ccitt(const uint8_t *data, size_t len);
uint8_t  tb376fc_hid2_compute_orientation(int16_t accelMgX, int16_t accelMgY,
                                          int16_t accelMgZ, uint8_t prevOrient);
void     tb376fc_hid2_qsh_init(Tb376fcHid2QshState *st);
int      tb376fc_hid2_qsh_encode_packet(uint8_t msgType, uint8_t sensorFlags, uint32_t seq,
                                        const void *payload, uint16_t payloadBytes,
                                        uint8_t *outBuf, size_t outCap, size_t *outLen);
int      tb376fc_hid2_qsh_feed_frame(Tb376fcHid2QshState *st,
                                     const uint8_t *pkt, size_t pktLen);
int      tb376fc_hid2_qsh_build_accel_report(const Tb376fcHid2QshState *st,
                                             uint8_t outReport[TB376FC_HID2_QSH_ACCEL_REPORT_BYTES]);
int      tb376fc_hid2_qsh_build_gyro_report(const Tb376fcHid2QshState *st,
                                            uint8_t outReport[TB376FC_HID2_QSH_GYRO_REPORT_BYTES]);
int      tb376fc_hid2_qsh_build_als_report(const Tb376fcHid2QshState *st,
                                           uint8_t outReport[TB376FC_HID2_QSH_ALS_REPORT_BYTES]);
int      tb376fc_hid2_build_als_device_report(uint32_t lux, uint16_t colorTempK,
                                              uint16_t cx1e4, uint16_t cy1e4,
                                              uint8_t outReport[TB376FC_HID2_ALS_REPORT_BYTES]);
int      tb376fc_hid2_feed_hall_state(int closed, uint32_t source);

/* 4. Pogo-Pin Magnetic Keyboard + Trackpad APIs */
uint8_t  tb376fc_hid2_crc8(const uint8_t *data, size_t len);
int      tb376fc_hid2_pogo_probe_ro(const Tb376fcHid2RoMmioOps *tlmmOps,
                                    const Tb376fcHid2RoMmioOps *uartOps,
                                    Tb376fcHid2PogoProbeReport *outReport);
void     tb376fc_hid2_pogo_init(Tb376fcHid2PogoState *st);
void     tb376fc_hid2_pogo_set_plug_state(Tb376fcHid2PogoState *st, int physicallyDocked);
static inline int tb376fc_hid2_pogo_should_adopt_device(
    uint8_t physicallyDocked,
    uint8_t handshakeComplete,
    uint8_t hasExistingDev) {
    return (physicallyDocked != 0U && handshakeComplete != 0U && hasExistingDev == 0U) ? 1 : 0;
}
int      tb376fc_hid2_pogo_encode_frame(uint8_t pktType,
                                        const uint8_t *payload, uint8_t payloadLen,
                                        uint8_t *outBuf, size_t outCap, size_t *outLen);
int      tb376fc_hid2_pogo_feed_bytes(Tb376fcHid2PogoState *st,
                                      const uint8_t *bytes, size_t len);
int      tb376fc_hid2_pogo_build_kbd_report(const Tb376fcHid2PogoState *st,
                                            uint8_t outReport[TB376FC_HID2_POGO_KBD_REPORT_BYTES]);
int      tb376fc_hid2_pogo_build_media_report(const Tb376fcHid2PogoState *st,
                                              uint8_t outReport[TB376FC_HID2_POGO_MEDIA_REPORT_BYTES]);
int      tb376fc_hid2_pogo_build_trackpad_report(const Tb376fcHid2PogoState *st,
                                                 uint8_t outReport[TB376FC_HID2_POGO_TPAD_REPORT_BYTES]);

/* Unified RO probe & XNU kernel entrypoints */
int      tb376fc_hid2_run_probe_ro(const Tb376fcHid2RoMmioOps *tlmmOps,
                                   const Tb376fcHid2RoMmioOps *uartOps,
                                   const Tb376fcHid2QshState *qshOpt,
                                   Tb376fcHid2ProbeSummary *outSummary);
int      tb376fc_hid2_ensure_registered(void);
int      tb376fc_hid2_probe(void);
int      tb376fc_hid2_apply_display_rotation_dt(void);
int      tb376fc_hid2_start(void);
void     tb376fc_hid2_stop(void);
void     tb376fc_hid2_notify_wake(void);
int      tb376fc_hid2_poll_standby_hall_gpio(void);
int      tb376fc_hid2_read_live_hall_gpio_closed(uint8_t *outClosed);
uint32_t tb376fc_hid2_consume_hall_wake_hint(void);
uint32_t tb376fc_hid2_smart_cover_open_holdoff_active(void);
int      tb376fc_hid2_feed_stylus_nt36536(const uint8_t *cascadePkt, size_t len);
int      tb376fc_hid2_feed_qsh_glink_rx(const uint8_t *pkt, size_t len);
int      tb376fc_hid2_feed_pogo_uart_rx(const uint8_t *bytes, size_t len);

/* Standby poll cadence when the display is off (15000 ms interruptible deadline,
 * woken immediately via tb376fc_hid2_notify_wake()). */
#define TB376FC_HID2_STANDBY_SLEEP_MS            15000U

/* Smart-cover power-key hold (80 ms -> 60 ms debounced HID press after 20 ms key debounce)
 * and wake-reason hint validity window into the power telemetry ring. */
#define TB376FC_HID2_HALL_POWER_HOLD_MS          80U
#define TB376FC_HID2_HALL_WAKE_HINT_WINDOW_MS    5000U

/* Native-first smart-cover open wake and close lock timing parameters:
 *   - 850 ms open fallback clears deep-idle + display ULPS bringup latency cleanly
 *   - 1200 ms bounded holdoff cap while display wake is already in progress
 *   - +250 ms retry (up to 3 retries = 750 ms span > 600 ms key wake cooldown) on cooldown (-11)
 *   - 600 ms post-cover-open touch wake holdoff to prevent competing tap-wake pulses
 *   - 600 ms native-first close fallback when display remains powered and cover stays closed
 *   - 250 ms awake GPIO135 reconciliation debounce when QSH Hall is active */
#define TB376FC_HID2_OPEN_FALLBACK_DELAY_MS      850U
#define TB376FC_HID2_OPEN_FALLBACK_FASTPOLL_MS   100U
#define TB376FC_HID2_OPEN_RETRY_WINDOW_MS        1500U
#define TB376FC_HID2_OPEN_WAKE_HOLD_MAX_MS       1200U
#define TB376FC_HID2_OPEN_COOLDOWN_RETRY_MS      250U
#define TB376FC_HID2_OPEN_COOLDOWN_MAX_RETRIES   3U
#define TB376FC_HID2_OPEN_TOUCH_HOLDOFF_MS       600U
#define TB376FC_HID2_CLOSE_FALLBACK_DELAY_MS     600U
#define TB376FC_HID2_AWAKE_GPIO_RECONCILE_MS     250U
#define TB376FC_HID2_HALL_POWER_COOLDOWN_MS      500U
#define TB376FC_HID2_ERR_POWER_COOLDOWN          (-11)

enum {
    TB376FC_HID2_OPEN_WAKE_ACT_NONE            = 0U,
    TB376FC_HID2_OPEN_WAKE_ACT_RESYNC_OPEN_HID = (1U << 0),
    TB376FC_HID2_OPEN_WAKE_ACT_INJECT_POWER    = (1U << 1)
};

typedef struct Tb376fcHid2HallRailState {
    uint8_t folioArmed;
    uint8_t hallRailVerified;
    uint8_t gpio135SeenOpen;
    uint8_t hallPowerArmed;
} Tb376fcHid2HallRailState;

typedef struct Tb376fcHid2OpenWakeState {
    uint8_t  fallbackArmed;
    uint8_t  retryRemaining;
    uint8_t  sawPanelOff;
    uint8_t  cooldownRetriesLeft;
    uint8_t  injectPendingCommit;
    uint8_t  wakeHoldActive;
    uint8_t  reserved[2];
    uint64_t openEdgeMs;
    uint64_t fallbackAtMs;
    uint64_t retryDeadlineMs;
    uint64_t wakeHoldSinceMs;
} Tb376fcHid2OpenWakeState;

typedef struct Tb376fcHid2CloseLockState {
    uint8_t  fallbackArmed;
    uint8_t  reserved[7];
    uint64_t closeEdgeMs;
    uint64_t fallbackAtMs;
} Tb376fcHid2CloseLockState;

static inline int tb376fc_hid2_hall_cover_bit_changed(
    uint8_t prevMask,
    uint8_t nextMask) {
    return (((prevMask ^ nextMask) & TB376FC_HID2_HALL_BIT_COVER_CLOSED) != 0U) ? 1 : 0;
}

static inline uint32_t tb376fc_hid2_hall_required_debounce_ms(
    const Tb376fcHid2HallConfig *cfg,
    uint8_t curMask,
    uint8_t candMask) {
    const uint32_t openMs = (cfg && cfg->debounceMs > 0U)
        ? cfg->debounceMs
        : (uint32_t)TB376FC_HID2_HALL_DEBOUNCE_OPEN_MS;
    const uint32_t closeMs = (cfg && cfg->closeDebounceMs > 0U)
        ? cfg->closeDebounceMs
        : openMs;
    const uint8_t curClosed = (curMask & TB376FC_HID2_HALL_BIT_COVER_CLOSED) ? 1U : 0U;
    const uint8_t candClosed = (candMask & TB376FC_HID2_HALL_BIT_COVER_CLOSED) ? 1U : 0U;
    if (curClosed == 0U && candClosed != 0U) {
        return closeMs;
    }
    return openMs;
}

static inline uint32_t tb376fc_hid2_is_cover_open_holdoff_active(
    uint64_t lastCoverOpenMs,
    uint64_t nowMs) {
    if (lastCoverOpenMs == 0ULL || nowMs < lastCoverOpenMs) {
        return 0U;
    }
    return ((nowMs - lastCoverOpenMs) < (uint64_t)TB376FC_HID2_OPEN_TOUCH_HOLDOFF_MS) ? 1U : 0U;
}

static inline void tb376fc_hid2_hall_rail_init_from_boot(
    Tb376fcHid2HallRailState *st,
    int tlmmOk,
    uint8_t folioRawLevel,
    uint8_t folioActiveLow) {
    const uint8_t openRawLevel = folioActiveLow ? 1U : 0U;
    const uint8_t bootOpen = (tlmmOk != 0 && folioRawLevel == openRawLevel) ? 1U : 0U;
    if (!st) {
        return;
    }
    st->folioArmed       = bootOpen;
    st->hallRailVerified = bootOpen;
    st->gpio135SeenOpen  = bootOpen;
    st->hallPowerArmed   = bootOpen;
}

static inline void tb376fc_hid2_hall_rail_on_gpio_level(
    Tb376fcHid2HallRailState *st,
    uint8_t folioRawLevel,
    uint8_t folioActiveLow,
    uint8_t *outBecameArmed) {
    const uint8_t openRawLevel = folioActiveLow ? 1U : 0U;
    if (outBecameArmed) {
        *outBecameArmed = 0U;
    }
    if (!st) {
        return;
    }
    if (folioRawLevel == openRawLevel) {
        st->gpio135SeenOpen  = 1U;
        st->hallRailVerified = 1U;
        if (st->folioArmed == 0U) {
            st->folioArmed     = 1U;
            st->hallPowerArmed = 1U;
            if (outBecameArmed) {
                *outBecameArmed = 1U;
            }
        }
    }
}

static inline void tb376fc_hid2_hall_rail_on_qsh_event(
    Tb376fcHid2HallRailState *st) {
    if (!st) {
        return;
    }
    /* Receiving a live QSH Hall sample proves sensor_vddio is powered even when the
     * device booted with the cover closed (gpio135SeenOpen stays 0 until first open). */
    st->hallRailVerified = 1U;
    st->folioArmed       = 1U;
    st->hallPowerArmed   = 1U;
}

static inline int tb376fc_hid2_hall_can_trust_gpio135(
    const Tb376fcHid2HallRailState *st) {
    if (!st) {
        return 0;
    }
    return (st->folioArmed != 0U && st->hallRailVerified != 0U) ? 1 : 0;
}

static inline void tb376fc_hid2_hall_boot_arm_state(
    int tlmmOk,
    uint8_t folioRawLevel,
    uint8_t folioActiveLow,
    uint8_t *outFolioArmed,
    uint8_t *outGpio135SeenOpen,
    uint8_t *outHallPowerArmed) {
    Tb376fcHid2HallRailState st;
    tb376fc_hid2_hall_rail_init_from_boot(&st, tlmmOk, folioRawLevel, folioActiveLow);
    if (outFolioArmed) {
        *outFolioArmed = st.folioArmed;
    }
    if (outGpio135SeenOpen) {
        *outGpio135SeenOpen = st.gpio135SeenOpen;
    }
    if (outHallPowerArmed) {
        *outHallPowerArmed = st.hallPowerArmed;
    }
}

static inline int tb376fc_hid2_should_hid2_poll_standby_hall(
    uint32_t panelOn,
    uint32_t qshHallLive,
    uint32_t folioArmed,
    uint32_t s2idleState) {
    if (panelOn != 0U || qshHallLive == 0U || folioArmed == 0U) {
        return 0;
    }
    return (s2idleState < 2U) ? 1 : 0;
}

static inline uint32_t tb376fc_hid2_is_disp_sleep_in_progress(
    uint32_t panelOn,
    uint32_t dcsAsleep,
    uint32_t s2idleState) {
    if (panelOn != 0U && (dcsAsleep != 0U || s2idleState >= 2U)) {
        return 1U;
    }
    return 0U;
}

static inline void tb376fc_hid2_open_wake_on_close(Tb376fcHid2OpenWakeState *st) {
    if (!st) {
        return;
    }
    st->fallbackArmed       = 0U;
    st->retryRemaining      = 0U;
    st->sawPanelOff         = 0U;
    st->cooldownRetriesLeft = 0U;
    st->injectPendingCommit = 0U;
    st->wakeHoldActive      = 0U;
    st->reserved[0]         = 0U;
    st->reserved[1]         = 0U;
    st->openEdgeMs          = 0ULL;
    st->fallbackAtMs        = 0ULL;
    st->retryDeadlineMs     = 0ULL;
    st->wakeHoldSinceMs     = 0ULL;
}

static inline void tb376fc_hid2_open_wake_on_open(
    Tb376fcHid2OpenWakeState *st,
    uint32_t panelOn,
    uint32_t dispSleepInProgress,
    uint64_t nowMs) {
    if (!st) {
        return;
    }
    st->openEdgeMs          = nowMs;
    st->retryDeadlineMs     = nowMs + (uint64_t)TB376FC_HID2_OPEN_RETRY_WINDOW_MS;
    st->cooldownRetriesLeft = TB376FC_HID2_OPEN_COOLDOWN_MAX_RETRIES;
    st->injectPendingCommit = 0U;
    st->wakeHoldActive      = 0U;
    st->wakeHoldSinceMs     = 0ULL;
    st->reserved[0]         = 0U;
    st->reserved[1]         = 0U;
    if (panelOn == 0U && dispSleepInProgress == 0U) {
        st->sawPanelOff   = 1U;
        st->fallbackArmed = 1U;
        st->fallbackAtMs  = nowMs + (uint64_t)TB376FC_HID2_OPEN_FALLBACK_DELAY_MS;
        st->retryRemaining = 0U;
    } else {
        st->sawPanelOff    = 0U;
        st->fallbackArmed  = 0U;
        st->fallbackAtMs   = 0ULL;
        st->retryRemaining = 1U;
    }
}

static inline uint32_t tb376fc_hid2_open_wake_is_active(const Tb376fcHid2OpenWakeState *st) {
    if (!st) {
        return 0U;
    }
    return (st->fallbackArmed != 0U || st->retryRemaining > 0U) ? 1U : 0U;
}

static inline uint32_t tb376fc_hid2_open_wake_poll(
    Tb376fcHid2OpenWakeState *st,
    uint32_t coverClosed,
    uint32_t liveGpioClosedPause,
    uint32_t panelOn,
    uint32_t dispSleepInProgress,
    uint32_t dispWakeInProgress,
    uint64_t lastHallPowerMs,
    uint64_t nowMs,
    uint32_t *outNeedFastPoll) {
    if (outNeedFastPoll) {
        *outNeedFastPoll = 0U;
    }
    if (!st || (st->fallbackArmed == 0U && st->retryRemaining == 0U)) {
        return TB376FC_HID2_OPEN_WAKE_ACT_NONE;
    }
    if (coverClosed != 0U) {
        tb376fc_hid2_open_wake_on_close(st);
        return TB376FC_HID2_OPEN_WAKE_ACT_NONE;
    }
    if (panelOn != 0U && dispSleepInProgress == 0U) {
        if (st->sawPanelOff != 0U) {
            tb376fc_hid2_open_wake_on_close(st);
        } else if (nowMs > st->retryDeadlineMs) {
            st->retryRemaining = 0U;
        } else if (st->retryRemaining > 0U && outNeedFastPoll) {
            *outNeedFastPoll = 1U;
        }
        return TB376FC_HID2_OPEN_WAKE_ACT_NONE;
    }
    if (dispSleepInProgress != 0U) {
        if (nowMs > st->retryDeadlineMs) {
            tb376fc_hid2_open_wake_on_close(st);
        } else if (outNeedFastPoll) {
            *outNeedFastPoll = 1U;
        }
        return TB376FC_HID2_OPEN_WAKE_ACT_NONE;
    }
    if (liveGpioClosedPause != 0U) {
        return TB376FC_HID2_OPEN_WAKE_ACT_NONE;
    }

    st->sawPanelOff = 1U;

    /* Hold off while DSI/DPU panel wake is already executing so a trailing fallback
     * power press or resync report never races an in-flight display bringup. */
    if (dispWakeInProgress != 0U) {
        if (st->wakeHoldActive == 0U) {
            st->wakeHoldActive  = 1U;
            st->wakeHoldSinceMs = nowMs;
        }
        if (nowMs >= st->wakeHoldSinceMs &&
            (nowMs - st->wakeHoldSinceMs) < (uint64_t)TB376FC_HID2_OPEN_WAKE_HOLD_MAX_MS) {
            if (outNeedFastPoll) {
                *outNeedFastPoll = 1U;
            }
            return TB376FC_HID2_OPEN_WAKE_ACT_NONE;
        }
    } else {
        st->wakeHoldActive  = 0U;
        st->wakeHoldSinceMs = 0ULL;
    }

    {
        const int cooldownOk =
            (lastHallPowerMs == 0ULL) ||
            (nowMs >= lastHallPowerMs + (uint64_t)TB376FC_HID2_HALL_POWER_COOLDOWN_MS);

        if (st->retryRemaining > 0U) {
            if (nowMs > st->retryDeadlineMs) {
                st->retryRemaining = 0U;
                return TB376FC_HID2_OPEN_WAKE_ACT_NONE;
            }
            if (!cooldownOk) {
                if (outNeedFastPoll) {
                    *outNeedFastPoll = 1U;
                }
                return TB376FC_HID2_OPEN_WAKE_ACT_NONE;
            }
            st->retryRemaining      = 0U;
            st->fallbackArmed       = 1U;
            st->fallbackAtMs        = nowMs + (uint64_t)TB376FC_HID2_OPEN_FALLBACK_DELAY_MS;
            st->cooldownRetriesLeft = TB376FC_HID2_OPEN_COOLDOWN_MAX_RETRIES;
            st->injectPendingCommit = 0U;
            if (st->fallbackAtMs + 250ULL > st->retryDeadlineMs) {
                st->retryDeadlineMs = st->fallbackAtMs + 250ULL;
            }
            if (outNeedFastPoll) {
                *outNeedFastPoll = 1U;
            }
            return TB376FC_HID2_OPEN_WAKE_ACT_RESYNC_OPEN_HID;
        }

        if (st->fallbackArmed != 0U) {
            if (st->injectPendingCommit != 0U) {
                if (outNeedFastPoll) {
                    *outNeedFastPoll = 1U;
                }
                return TB376FC_HID2_OPEN_WAKE_ACT_NONE;
            }
            /* Evaluate fallbackAtMs before retryDeadlineMs so a delayed standby tick while
             * the cover stays open and panel stays off always completes fallback wake. */
            if (nowMs >= st->fallbackAtMs) {
                if (!cooldownOk) {
                    if (outNeedFastPoll) {
                        *outNeedFastPoll = 1U;
                    }
                    return TB376FC_HID2_OPEN_WAKE_ACT_NONE;
                }
                /* Keep fallback armed until commit_inject observes the injector return code. */
                st->injectPendingCommit = 1U;
                if (outNeedFastPoll) {
                    *outNeedFastPoll = 1U;
                }
                return TB376FC_HID2_OPEN_WAKE_ACT_INJECT_POWER;
            }
            if (outNeedFastPoll) {
                *outNeedFastPoll = 1U;
            }
        }
    }
    return TB376FC_HID2_OPEN_WAKE_ACT_NONE;
}

static inline void tb376fc_hid2_open_wake_commit_inject(
    Tb376fcHid2OpenWakeState *st,
    int injectRc,
    uint64_t nowMs,
    uint32_t *outNeedFastPoll) {
    if (outNeedFastPoll) {
        *outNeedFastPoll = 0U;
    }
    if (!st) {
        return;
    }
    if (injectRc == TB376FC_HID2_ERR_POWER_COOLDOWN &&
        st->fallbackArmed != 0U &&
        st->cooldownRetriesLeft > 0U) {
        st->injectPendingCommit = 0U;
        st->cooldownRetriesLeft = (uint8_t)(st->cooldownRetriesLeft - 1U);
        st->fallbackAtMs        = nowMs + (uint64_t)TB376FC_HID2_OPEN_COOLDOWN_RETRY_MS;
        if (outNeedFastPoll) {
            *outNeedFastPoll = 1U;
        }
        return;
    }
    tb376fc_hid2_open_wake_on_close(st);
}

static inline void tb376fc_hid2_open_wake_defer_inject(
    Tb376fcHid2OpenWakeState *st,
    uint32_t dispWakeInProgress,
    uint64_t nowMs,
    uint32_t *outNeedFastPoll) {
    if (outNeedFastPoll) {
        *outNeedFastPoll = 0U;
    }
    if (!st) {
        return;
    }
    st->injectPendingCommit = 0U;
    if (st->fallbackArmed == 0U) {
        return;
    }
    if (dispWakeInProgress != 0U) {
        if (st->wakeHoldActive == 0U) {
            st->wakeHoldActive  = 1U;
            st->wakeHoldSinceMs = nowMs;
        }
        if (outNeedFastPoll) {
            *outNeedFastPoll = 1U;
        }
        return;
    }
    tb376fc_hid2_open_wake_on_close(st);
}

static inline void tb376fc_hid2_close_lock_disarm(Tb376fcHid2CloseLockState *st) {
    uint32_t i = 0U;
    if (!st) {
        return;
    }
    st->fallbackArmed = 0U;
    for (i = 0U; i < 7U; ++i) {
        st->reserved[i] = 0U;
    }
    st->closeEdgeMs  = 0ULL;
    st->fallbackAtMs = 0ULL;
}

static inline void tb376fc_hid2_close_lock_on_close(
    Tb376fcHid2CloseLockState *st,
    uint32_t panelOn,
    uint32_t dispSleepInProgress,
    uint64_t nowMs) {
    if (!st) {
        return;
    }
    if (panelOn != 0U && dispSleepInProgress == 0U) {
        st->fallbackArmed = 1U;
        st->closeEdgeMs   = nowMs;
        st->fallbackAtMs  = nowMs + (uint64_t)TB376FC_HID2_CLOSE_FALLBACK_DELAY_MS;
    } else {
        tb376fc_hid2_close_lock_disarm(st);
    }
}

static inline uint32_t tb376fc_hid2_close_lock_is_active(const Tb376fcHid2CloseLockState *st) {
    if (!st) {
        return 0U;
    }
    return (st->fallbackArmed != 0U) ? 1U : 0U;
}

static inline uint32_t tb376fc_hid2_close_lock_poll(
    Tb376fcHid2CloseLockState *st,
    uint32_t coverClosed,
    uint32_t liveGpioOpenPause,
    uint32_t panelOn,
    uint32_t dispSleepInProgress,
    uint64_t lastHallPowerMs,
    uint64_t nowMs,
    uint32_t *outNeedFastPoll) {
    if (outNeedFastPoll) {
        *outNeedFastPoll = 0U;
    }
    if (!st || st->fallbackArmed == 0U) {
        return 0U;
    }
    if (coverClosed == 0U || panelOn == 0U || dispSleepInProgress != 0U) {
        tb376fc_hid2_close_lock_disarm(st);
        return 0U;
    }
    if (liveGpioOpenPause != 0U) {
        return 0U;
    }
    if (nowMs >= st->fallbackAtMs) {
        const int cooldownOk =
            (lastHallPowerMs == 0ULL) ||
            (nowMs >= lastHallPowerMs + (uint64_t)TB376FC_HID2_HALL_POWER_COOLDOWN_MS);
        if (!cooldownOk) {
            if (outNeedFastPoll) {
                *outNeedFastPoll = 1U;
            }
            return 0U;
        }
        tb376fc_hid2_close_lock_disarm(st);
        return 1U;
    }
    if (outNeedFastPoll) {
        *outNeedFastPoll = 1U;
    }
    return 0U;
}

enum {
    TB376FC_HID2_STANDBY_HALL_IDLE    = 0,
    TB376FC_HID2_STANDBY_HALL_PENDING = 1,
    TB376FC_HID2_STANDBY_HALL_CHANGED = 2
};

typedef struct Tb376fcHid2StandbyHallState {
    uint8_t  pending;
    uint8_t  candidate;
    uint8_t  reserved[6];
    uint64_t sinceMs;
} Tb376fcHid2StandbyHallState;

/* Standby RO GPIO135 cover-state debounce independent of QSH Hall delivery.
 * Updates only bit 0 (COVER_CLOSED) and clears bit 1 (FLAP1_CLOSED) on open so
 * pen-dock / folio-attach edges can never spuriously wake the display. */
static inline int tb376fc_hid2_standby_hall_step(
    Tb376fcHid2StandbyHallState *s,
    uint8_t currentStableMask,
    uint8_t gpioClosed,
    uint64_t nowMs,
    uint32_t debounceMs,
    uint8_t *outNextMask,
    uint8_t *outNewClosed) {
    const uint8_t curClosed =
        (currentStableMask & TB376FC_HID2_HALL_BIT_COVER_CLOSED) ? 1U : 0U;
    const uint8_t normGpio = gpioClosed ? 1U : 0U;
    if (outNextMask) {
        *outNextMask = currentStableMask;
    }
    if (outNewClosed) {
        *outNewClosed = curClosed;
    }
    if (!s) {
        return TB376FC_HID2_STANDBY_HALL_IDLE;
    }
    if (normGpio == curClosed) {
        s->pending = 0U;
        s->candidate = curClosed;
        s->sinceMs = 0ULL;
        return TB376FC_HID2_STANDBY_HALL_IDLE;
    }
    if (!s->pending || s->candidate != normGpio) {
        s->pending = 1U;
        s->candidate = normGpio;
        s->sinceMs = nowMs;
        if (debounceMs > 0U) {
            return TB376FC_HID2_STANDBY_HALL_PENDING;
        }
    }
    if (nowMs >= s->sinceMs &&
        (nowMs - s->sinceMs) >= (uint64_t)debounceMs) {
        const uint8_t nextMask = normGpio
            ? (uint8_t)(currentStableMask | TB376FC_HID2_HALL_BIT_COVER_CLOSED)
            : (uint8_t)(currentStableMask &
                        (uint8_t)~(TB376FC_HID2_HALL_BIT_COVER_CLOSED |
                                   TB376FC_HID2_HALL_BIT_FLAP1_CLOSED));
        s->pending = 0U;
        s->candidate = normGpio;
        s->sinceMs = 0ULL;
        if (outNextMask) {
            *outNextMask = nextMask;
        }
        if (outNewClosed) {
            *outNewClosed = normGpio;
        }
        return TB376FC_HID2_STANDBY_HALL_CHANGED;
    }
    return TB376FC_HID2_STANDBY_HALL_PENDING;
}

/* Continuous awake GPIO135 reconciliation when QSH Hall is active: reconciles bit 0
 * if live RO GPIO135 continuously disagrees with stableMask for >= 250 ms. */
static inline int tb376fc_hid2_awake_hall_reconcile_step(
    Tb376fcHid2StandbyHallState *s,
    uint8_t currentStableMask,
    uint8_t gpioClosed,
    uint64_t nowMs,
    uint8_t *outNextMask,
    uint8_t *outNewClosed) {
    return tb376fc_hid2_standby_hall_step(
        s,
        currentStableMask,
        gpioClosed,
        nowMs,
        TB376FC_HID2_AWAKE_GPIO_RECONCILE_MS,
        outNextMask,
        outNewClosed);
}

static inline uint32_t tb376fc_hid2_hall_wake_hint_consume_state(
    uint8_t *pendingFlag,
    uint64_t hintMs,
    uint64_t nowMs) {
    if (!pendingFlag || *pendingFlag == 0U) {
        return 0U;
    }
    *pendingFlag = 0U;
    if (nowMs >= hintMs &&
        (nowMs - hintMs) <= (uint64_t)TB376FC_HID2_HALL_WAKE_HINT_WINDOW_MS) {
        return 1U;
    }
    return 0U;
}

/* Awake housekeeping cadence & redundant-IMU suppression thresholds */
#define TB376FC_HID2_AWAKE_POLL_BASE_MS          20U
#define TB376FC_HID2_AWAKE_POLL_QSH_GPIO_HALL_MS 50U
#define TB376FC_HID2_AWAKE_POLL_QSH_LIVE_MS      100U
#define TB376FC_HID2_LIVE_QSH_FRESH_MS           250U

static inline uint32_t tb376fc_hid2_standby_poll_sleep_ms(
    uint32_t panel_on,
    uint32_t standby_enabled,
    uint32_t awake_period_ms) {
    if (panel_on == 0U && standby_enabled != 0U) {
        return TB376FC_HID2_STANDBY_SLEEP_MS;
    }
    return (awake_period_ms > 0U) ? awake_period_ms : TB376FC_HID2_AWAKE_POLL_BASE_MS;
}

static inline uint32_t tb376fc_hid2_poll_sleep_ms_ex(
    uint32_t panel_on,
    uint32_t standby_enabled,
    uint32_t awake_period_ms,
    uint32_t qsh_live,
    uint32_t qsh_hall_live,
    uint32_t drv_props_synced,
    uint32_t rearm_pending) {
    if (panel_on == 0U && standby_enabled != 0U) {
        return TB376FC_HID2_STANDBY_SLEEP_MS;
    }
    const uint32_t base_ms = (awake_period_ms > 0U) ? awake_period_ms : TB376FC_HID2_AWAKE_POLL_BASE_MS;
    if (qsh_live != 0U && drv_props_synced != 0U && rearm_pending == 0U) {
        const uint32_t target = (qsh_hall_live != 0U)
            ? TB376FC_HID2_AWAKE_POLL_QSH_LIVE_MS
            : TB376FC_HID2_AWAKE_POLL_QSH_GPIO_HALL_MS;
        return (target > base_ms) ? target : base_ms;
    }
    return base_ms;
}

static inline uint32_t tb376fc_hid2_poll_sleep_ms_open_wake(
    uint32_t panel_on,
    uint32_t standby_enabled,
    uint32_t awake_period_ms,
    uint32_t qsh_live,
    uint32_t qsh_hall_live,
    uint32_t drv_props_synced,
    uint32_t rearm_pending,
    uint32_t open_wake_active) {
    uint32_t sleep_ms = tb376fc_hid2_poll_sleep_ms_ex(
        panel_on, standby_enabled, awake_period_ms,
        qsh_live, qsh_hall_live, drv_props_synced, rearm_pending);
    if (open_wake_active != 0U && sleep_ms > TB376FC_HID2_OPEN_FALLBACK_FASTPOLL_MS) {
        sleep_ms = TB376FC_HID2_OPEN_FALLBACK_FASTPOLL_MS;
    }
    return sleep_ms;
}

/* S2Idle 0 Hz park predicate: during S2Idle (panel_on == 0, standby_enabled != 0) with
 * no open-wake fallback active and display symbol linked (NativeLegacyDisplay calls
 * tb376fc_hid2_notify_wake() on every wake path, while SpmiKeys owns standby Hall GPIO135),
 * hid2PollThreadMain() can safely park in indefinite IOLockSleep (0 Hz, 0 kernel timers). */
static inline int tb376fc_hid2_should_sleep_indefinitely(
    uint32_t has_panel_sym,
    uint32_t panel_on,
    uint32_t standby_enabled,
    uint32_t open_wake_active) {
    return (has_panel_sym != 0U &&
            panel_on == 0U &&
            standby_enabled != 0U &&
            open_wake_active == 0U) ? 1 : 0;
}

static inline int tb376fc_hid2_should_emit_synth_live_imu(
    uint32_t qsh_live,
    uint64_t last_qsh_imu_ms,
    uint64_t now_ms) {
    if (qsh_live == 0U || last_qsh_imu_ms == 0ULL) {
        return 1;
    }
    if (now_ms >= last_qsh_imu_ms &&
        (now_ms - last_qsh_imu_ms) <= (uint64_t)TB376FC_HID2_LIVE_QSH_FRESH_MS) {
        return 0;
    }
    return 1;
}

/* Gate QSH IORegistry telemetry property writes on actual state change (ALS sample,
 * orientation change, or initial live publish) so 20 Hz accel + 20 Hz gyro streaming
 * never allocates redundant OSNumbers or takes ioLock_ on unchanged/gyro-only frames. */
static inline int tb376fc_hid2_should_publish_qsh_telemetry(
    int send_als,
    int send_accel,
    int orient_changed,
    uint8_t has_published) {
    if (send_als != 0) {
        return 1;
    }
    if (send_accel != 0 && (orient_changed != 0 || has_published == 0U)) {
        return 1;
    }
    return 0;
}

/* Boot-Flat Orientation Resolver:
 * When the Pad boots flat or on a low stand (FaceUp=6 / FaceDown=7 / Ambiguous=1 / 0),
 * backboardd must still receive an initial 4-way orientation matching display-boot-rotation
 * (0x67 LandscapeLeft for display-rotation=270) instead of FaceUp(0x69), otherwise
 * AVCaptureDeviceRotationCoordinator maps FaceUp -> 0 deg refAngle -> 90 deg CW in Code Scanner.
 * As soon as any real 4-way orientation (Portrait..LandscapeRight) is observed, *ioSeenNonFlat
 * latches to 1 so real FaceUp/FaceDown reports pass through natively thereafter. */
static inline uint8_t tb376fc_hid2_resolve_boot_orient(
    uint8_t rawOrient,
    uint8_t defaultOrient,
    uint8_t *ioSeenNonFlat) {
    const uint8_t safeDefault =
        (defaultOrient >= TB376FC_HID2_ORIENT_PORTRAIT &&
         defaultOrient <= TB376FC_HID2_ORIENT_LANDSCAPE_RIGHT)
            ? defaultOrient
            : (uint8_t)TB376FC_HID2_ORIENT_LANDSCAPE_LEFT;
    if (rawOrient >= TB376FC_HID2_ORIENT_PORTRAIT &&
        rawOrient <= TB376FC_HID2_ORIENT_LANDSCAPE_RIGHT) {
        if (ioSeenNonFlat != NULL) {
            *ioSeenNonFlat = 1U;
        }
        return rawOrient;
    }
    if (ioSeenNonFlat != NULL && *ioSeenNonFlat != 0U) {
        return rawOrient;
    }
    return safeDefault;
}

/* Post-SpringBoard Orientation Sync State Machine:
 * SpringBoard's SBTraitsEmbeddedDisplayPipelineManager reads rawOrientation BEFORE calling
 * -[BKSAccelerometer setOrientationEventsEnabled:YES], and backboardd's BKOrientationManager
 * deduplicates identical rawOrientation updates (3 == 3). If rawOrientation transitions 0 -> 3
 * before SpringBoard registers notify_register_dispatch, SpringBoard stays on (current=0, nonFlat=3)
 * and _SBTraitsSceneParticipantDelegateOrientationChangeInspector skips updating Portrait-only
 * scenes (BarcodeScanner), leaving angleFromHostReferenceUprightDirection == 0 deg (90 deg CW).
 * A bounded 2-shot FaceUp (0x69) -> targetOrient pulse (+8s / +20s after DeviceOrient setReport)
 * forces a real rawOrientation edge (3 -> 5 -> 3) with zero Portrait flash and 0 mW idle cost. */
#define TB376FC_HID2_SB_SYNC_SHOT0_DELAY_MS  8000U
#define TB376FC_HID2_SB_SYNC_SHOT1_DELAY_MS  20000U
#define TB376FC_HID2_SB_SYNC_MAX_SHOTS       2U

typedef struct Tb376fcHid2SbOrientSyncState {
    uint64_t armMs;
    uint8_t  enabled;
    uint8_t  armed;
    uint8_t  nextShot;
    uint8_t  done;
    uint32_t reserved;
} Tb376fcHid2SbOrientSyncState;

static inline int tb376fc_hid2_is_nonflat_orient(uint8_t orient) {
    return (orient >= TB376FC_HID2_ORIENT_PORTRAIT &&
            orient <= TB376FC_HID2_ORIENT_LANDSCAPE_RIGHT) ? 1 : 0;
}

static inline void tb376fc_hid2_sb_sync_init(
    Tb376fcHid2SbOrientSyncState *st,
    uint8_t enabled) {
    if (st == NULL) {
        return;
    }
    st->armMs    = 0ULL;
    st->enabled  = (enabled != 0U) ? 1U : 0U;
    st->armed    = 0U;
    st->nextShot = 0U;
    st->done     = 0U;
    st->reserved = 0U;
}

static inline void tb376fc_hid2_sb_sync_arm(
    Tb376fcHid2SbOrientSyncState *st,
    uint64_t nowMs) {
    if (st == NULL || st->enabled == 0U) {
        return;
    }
    st->armMs    = nowMs;
    st->armed    = 1U;
    st->nextShot = 0U;
    st->done     = 0U;
}

static inline void tb376fc_hid2_sb_sync_on_real_orient_change(
    Tb376fcHid2SbOrientSyncState *st,
    uint8_t prevOrient,
    uint8_t newOrient,
    uint64_t nowMs) {
    if (st == NULL || st->enabled == 0U || st->armed == 0U || st->done != 0U) {
        return;
    }
    if (nowMs < st->armMs) {
        return;
    }
    if (tb376fc_hid2_is_nonflat_orient(prevOrient) != 0 &&
        tb376fc_hid2_is_nonflat_orient(newOrient) != 0 &&
        prevOrient != newOrient) {
        st->done = 1U;
    }
}

static inline int tb376fc_hid2_sb_sync_poll_due(
    Tb376fcHid2SbOrientSyncState *st,
    uint64_t nowMs,
    uint32_t panelOn,
    uint32_t qshLive,
    uint32_t *outShotIdx,
    uint32_t *outDtMs) {
    if (outShotIdx != NULL) {
        *outShotIdx = 0U;
    }
    if (outDtMs != NULL) {
        *outDtMs = 0U;
    }
    if (st == NULL || st->enabled == 0U || st->armed == 0U || st->done != 0U) {
        return 0;
    }
    if (st->nextShot >= TB376FC_HID2_SB_SYNC_MAX_SHOTS) {
        st->done = 1U;
        return 0;
    }
    if (panelOn == 0U || qshLive == 0U) {
        /* Panel asleep or QSH not yet live: keep shot pending until next awake tick. */
        return 0;
    }
    const uint64_t dt = (nowMs >= st->armMs) ? (nowMs - st->armMs) : 0ULL;
    const uint64_t delayMs = (st->nextShot == 0U)
        ? (uint64_t)TB376FC_HID2_SB_SYNC_SHOT0_DELAY_MS
        : (uint64_t)TB376FC_HID2_SB_SYNC_SHOT1_DELAY_MS;
    if (dt < delayMs) {
        return 0;
    }
    const uint32_t shot = (uint32_t)st->nextShot;
    if (st->nextShot == 0U && dt >= (uint64_t)TB376FC_HID2_SB_SYNC_SHOT1_DELAY_MS) {
        /* Late wake past both milestones: emit one catch-up sync pulse and complete cleanly. */
        st->nextShot = TB376FC_HID2_SB_SYNC_MAX_SHOTS;
        st->done = 1U;
    } else {
        st->nextShot = (uint8_t)(st->nextShot + 1U);
        if (st->nextShot >= TB376FC_HID2_SB_SYNC_MAX_SHOTS) {
            st->done = 1U;
        }
    }
    if (outShotIdx != NULL) {
        *outShotIdx = shot;
    }
    if (outDtMs != NULL) {
        *outDtMs = (dt > 0xFFFFFFFFULL) ? 0xFFFFFFFFU : (uint32_t)dt;
    }
    return 1;
}

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_SENSORS_AND_PERIPHERALS_H */
