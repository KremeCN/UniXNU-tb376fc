/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP, Titan 975)
 * iPadOS 27.0.1 (24A446, xnu-12377.121.6, arm64e)
 *
 * Shared Kernel <-> Userspace Camera IPC ABI Header.
 *
 * Shared single source of truth included by BOTH:
 *   - XNU kernel driver (`Tb376fcCameraService` / `Tb376fcCameraUserClient`)
 *   - Userspace CMIOExtension daemon (`Tb376fcCameraExtension`)
 *
 * Strict ISO C11 `-pedantic`, C++17, and Objective-C++ compatible:
 *   - Fixed-width integer types only (0 FP/SIMD, 0 libc dependencies)
 *   - Explicit natural 8-byte alignment & padding on every struct
 *   - Exact compile-time sizeof checks across arm64e & x86_64
 */
#ifndef TB376FC_CAMERA_IPC_H
#define TB376FC_CAMERA_IPC_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(__cplusplus)
#define TB376FC_CAM_IPC_STATIC_ASSERT(cond, msg) static_assert((cond), msg)
#elif defined(__STDC_VERSION__) && (__STDC_VERSION__ >= 201112L)
#define TB376FC_CAM_IPC_STATIC_ASSERT(cond, msg) _Static_assert((cond), msg)
#else
#define TB376FC_CAM_IPC_STATIC_ASSERT(cond, msg) typedef char tb376fc_cam_ipc_sa_##__LINE__[(cond) ? 1 : -1]
#endif

/* ============================================================================
 * IOKit Service / UserClient Identity & Ring Constants
 * ============================================================================ */
#define TB376FC_CAM_IPC_SERVICE_NAME        "Tb376fcCameraService"
#define TB376FC_CAM_IPC_USERCLIENT_NAME     "Tb376fcCameraUserClient"
#define TB376FC_CAM_IPC_ABI_VERSION         UINT32_C(0x00010002)  /* v1.2 (6-slot phase-locked ring) */

#define TB376FC_CAM_IPC_RING_MAGIC          UINT32_C(0x47524d43)  /* 'CMRG' */
#define TB376FC_CAM_IPC_FRAME_MAGIC         UINT32_C(0x30315243)  /* 'CR10' */

#define TB376FC_CAM_IPC_RING_SLOTS          UINT32_C(6)           /* 6-buffer continuous RDI ring (133 ms consumer window) */
#define TB376FC_CAM_IPC_RING_HEADER_BYTES   UINT32_C(16384)       /* 16 KiB XNU page-aligned header */
#define TB376FC_CAM_IPC_MEM_TYPE_RING       UINT32_C(0)           /* IOConnectMapMemory64 type */

#define TB376FC_CAM_IPC_IDLE_TIMEOUT_MS     UINT32_C(2000)        /* Hard 2.0 s idle auto-poweroff */
#define TB376FC_CAM_IPC_THERMAL_CUTOFF_DC   INT32_C(550)          /* 55.0 degC hard cutoff */
#define TB376FC_CAM_IPC_BLACK_LEVEL_RAW10   UINT32_C(64)          /* 10-bit black pedestal */
#define TB376FC_CAM_IPC_WHITE_LEVEL_RAW10   UINT32_C(1023)        /* 10-bit white ceiling */

/* Known silicon-verified sensor IDs */
#define TB376FC_CAM_IPC_SENSOR_ID_GC08A8        UINT16_C(0x08a8)  /* Front 8MP Sunwin GC08A8 */
#define TB376FC_CAM_IPC_SENSOR_ID_OV13B10_QTECH UINT16_C(0x0d42)  /* Rear 13MP Q-Tech OV13B10 */
#define TB376FC_CAM_IPC_SENSOR_ID_OV13B10_TXD   UINT16_C(0x0d43)  /* Rear 13MP TXD OV13B10 */
#define TB376FC_CAM_IPC_SENSOR_ID_TPG13         UINT16_C(0x0104)  /* Titan 975 TPG13 synthetic */

/* ============================================================================
 * RAW10 Pixel Layout, Stride & Preferred Debayer Output Geometry
 * ============================================================================
 *
 * MIPI CSI-2 RAW10 (DT = 0x2B) packed 4 pixels into 5 bytes per row:
 *   byte[0] = P0[9:2]
 *   byte[1] = P1[9:2]
 *   byte[2] = P2[9:2]
 *   byte[3] = P3[9:2]
 *   byte[4] = (P3[1:0] << 6) | (P2[1:0] << 4) | (P1[1:0] << 2) | P0[1:0]
 *
 * Both Front GC08A8 (0x0101=0x00) and Rear OV13B10 (0x3820=0x88, 0x3811=0x0f)
 * output RGGB Bayer order (verified colorFilterArrangement=0 in TB376FC vendor_a):
 *   Row 2y:   R  G  R  G ...
 *   Row 2y+1: G  B  G  B ...
 *
 * Real-time Metal/NEON userspace ISP guidance (2x2 Bayer quad -> half-res NV12):
 *   - Front GC08A8 3264x2448 RAW10 (stride 4080 B) -> 1632x1224 NV12 @ 30 fps
 *   - Rear OV13B10 Mode 1 (16:9 crop) 4208x2368 RAW10 (stride 5264 B) -> 1920x1080 NV12 @ 30 fps
 *     (2x2 quad = 2104x1184 -> crop/scale 1920x1080; 24% less DMA bandwidth than Mode 0)
 *   - Rear OV13B10 Mode 0 (full 4:3) 4208x3120 RAW10 (stride 5264 B) -> 2104x1560 NV12 @ 30 fps
 */
#define TB376FC_CAM_IPC_FRONT_RAW_W         UINT32_C(3264)
#define TB376FC_CAM_IPC_FRONT_RAW_H         UINT32_C(2448)
#define TB376FC_CAM_IPC_FRONT_RAW_STRIDE    UINT32_C(4080)        /* 3264 * 5 / 4 = 4080 B (16B aligned) */
#define TB376FC_CAM_IPC_FRONT_FRAME_BYTES   UINT32_C(9987840)     /* 4080 * 2448 */
#define TB376FC_CAM_IPC_FRONT_SLOT_STRIDE   UINT32_C(9994240)     /* 0x988000 (16 KiB page aligned) */
#define TB376FC_CAM_IPC_FRONT_OUT_W         UINT32_C(1632)        /* 2x2 Bayer quad debayer width */
#define TB376FC_CAM_IPC_FRONT_OUT_H         UINT32_C(1224)        /* 2x2 Bayer quad debayer height */

#define TB376FC_CAM_IPC_REAR_RAW_W          UINT32_C(4208)
#define TB376FC_CAM_IPC_REAR_4X3_RAW_H      UINT32_C(3120)
#define TB376FC_CAM_IPC_REAR_16X9_RAW_H     UINT32_C(2368)
#define TB376FC_CAM_IPC_REAR_RAW_STRIDE     UINT32_C(5264)        /* ceil(4208*5/4, 16) = 5264 B */
#define TB376FC_CAM_IPC_REAR_4X3_BYTES      UINT32_C(16423680)    /* 5264 * 3120 */
#define TB376FC_CAM_IPC_REAR_4X3_SLOT       UINT32_C(16433152)    /* 0xfac000 (16 KiB aligned) */
#define TB376FC_CAM_IPC_REAR_4X3_OUT_W      UINT32_C(2104)
#define TB376FC_CAM_IPC_REAR_4X3_OUT_H      UINT32_C(1560)
#define TB376FC_CAM_IPC_REAR_16X9_BYTES     UINT32_C(12465152)    /* 5264 * 2368 */
#define TB376FC_CAM_IPC_REAR_16X9_SLOT      UINT32_C(12468224)    /* 0xbe4000 (16 KiB aligned) */
#define TB376FC_CAM_IPC_REAR_16X9_OUT_W     UINT32_C(1920)        /* 1080p target from 2104x1184 quad */
#define TB376FC_CAM_IPC_REAR_16X9_OUT_H     UINT32_C(1080)
#define TB376FC_CAM_IPC_REAR_4K_OUT_W       UINT32_C(3840)        /* 4K UHD 16:9 from 4208x2368 RAW10 */
#define TB376FC_CAM_IPC_REAR_4K_OUT_H       UINT32_C(2160)

#define TB376FC_CAM_IPC_TPG_RAW_W           UINT32_C(640)
#define TB376FC_CAM_IPC_TPG_RAW_H           UINT32_C(480)
#define TB376FC_CAM_IPC_TPG_RAW_STRIDE      UINT32_C(800)         /* 640 * 5 / 4 = 800 B */
#define TB376FC_CAM_IPC_TPG_FRAME_BYTES     UINT32_C(384000)      /* 800 * 480 */
#define TB376FC_CAM_IPC_TPG_SLOT_STRIDE     UINT32_C(393216)      /* 0x60000 (16 KiB aligned) */

/* ============================================================================
 * 8 External Method Selectors (IOConnectCallStructMethod)
 * ============================================================================ */
typedef enum Tb376fcCamIpcSelector {
    TB376FC_CAM_SEL_OPEN_POWER_ON   = 0,  /* in: OpenReq, out: OpenResp */
    TB376FC_CAM_SEL_CLOSE_POWER_OFF = 1,  /* in: CloseReq (optional), out: CloseResp */
    TB376FC_CAM_SEL_SET_MODE        = 2,  /* in: ModeReq, out: ModeResp */
    TB376FC_CAM_SEL_MAP_RING        = 3,  /* in: none, out: RingInfo (+ IOConnectMapMemory64 type 0) */
    TB376FC_CAM_SEL_DEQUEUE_FRAME   = 4,  /* in: DequeueReq, out: FrameMeta */
    TB376FC_CAM_SEL_SET_AE_GAIN     = 5,  /* in: AeGainReq, out: AeGainResp */
    TB376FC_CAM_SEL_E2E_LOG         = 6,  /* in: E2eLogReq (0mW diagnostic log; no-op when e2e-probe=0) */
    TB376FC_CAM_SEL_SET_FOCUS       = 7,  /* in: FocusReq, out: FocusResp (Rear GT9772 VCM DAC) */
    TB376FC_CAM_SEL_COUNT           = 8
} Tb376fcCamIpcSelector;

typedef enum Tb376fcCamIpcSensorSlot {
    TB376FC_CAM_SLOT_FRONT = 0,  /* Front 8MP GC08A8 (CSIPHY0, CCI0 M1) */
    TB376FC_CAM_SLOT_REAR  = 1,  /* Rear 13MP OV13B10 (CSIPHY3, CCI0 M0) */
    TB376FC_CAM_SLOT_TPG   = 2   /* Titan 975 TPG13 synthetic color-bars (0 sensor power) */
} Tb376fcCamIpcSensorSlot;

typedef enum Tb376fcCamIpcModeId {
    TB376FC_CAM_MODE_FULL_4X3  = 0,  /* Front 3264x2448 -> 1632x1224; Rear 4208x3120 -> 2104x1560 */
    TB376FC_CAM_MODE_CROP_16X9 = 1   /* Rear 4208x2368 -> 1920x1080; Front 3264x2448 -> 1632x1224 */
} Tb376fcCamIpcModeId;

typedef enum Tb376fcCamIpcPixelFormat {
    TB376FC_CAM_PIXFMT_MIPI_RAW10 = 0x2B
} Tb376fcCamIpcPixelFormat;

typedef enum Tb376fcCamIpcBayerOrder {
    TB376FC_CAM_BAYER_RGGB = 0,
    TB376FC_CAM_BAYER_GRBG = 1,
    TB376FC_CAM_BAYER_GBRG = 2,
    TB376FC_CAM_BAYER_BGGR = 3
} Tb376fcCamIpcBayerOrder;

typedef enum Tb376fcCamIpcRingState {
    TB376FC_CAM_RING_STATE_CLOSED    = 0,
    TB376FC_CAM_RING_STATE_STREAMING = 1,
    TB376FC_CAM_RING_STATE_ERROR     = 2
} Tb376fcCamIpcRingState;

/* Request & frame bitflags */
#define TB376FC_CAM_IPC_FLAG_COLOR_BAR        (UINT32_C(1) << 0)  /* Enable sensor color-bar test pattern */
#define TB376FC_CAM_IPC_FLAG_DROPPED_BEFORE   (UINT32_C(1) << 1)  /* 1+ frames dropped before this frame */
#define TB376FC_CAM_IPC_FLAG_AE_UPDATED       (UINT32_C(1) << 2)  /* Pending AE/gain applied before frame */
#define TB376FC_CAM_IPC_FLAG_THERMAL_WARN     (UINT32_C(1) << 3)  /* SoC temp >= 50.0 degC (cutoff 55.0 degC) */
#define TB376FC_CAM_IPC_FLAG_NONBLOCK         (UINT32_C(1) << 4)  /* DequeueFrame: return immediately if no new frame */
#define TB376FC_CAM_IPC_FLAG_FOCUS_UPDATED    (UINT32_C(1) << 5)  /* Pending VCM focus DAC applied before frame */

/* ============================================================================
 * Shared Mode Descriptor & Frame Metadata Header
 * ============================================================================ */
typedef struct Tb376fcCamIpcModeDesc {
    uint32_t sensor_slot;          /* Tb376fcCamIpcSensorSlot */
    uint32_t mode_id;              /* Tb376fcCamIpcModeId */
    uint32_t raw_width;            /* Active RAW10 pixels per row */
    uint32_t raw_height;           /* Active RAW10 rows per frame */
    uint32_t raw_stride;           /* Row stride in bytes (16B aligned) */
    uint32_t raw_frame_bytes;      /* raw_stride * raw_height */
    uint32_t pixel_format;         /* TB376FC_CAM_PIXFMT_MIPI_RAW10 (0x2B) */
    uint32_t bayer_order;          /* Tb376fcCamIpcBayerOrder (0 = RGGB) */
    uint32_t preferred_out_width;  /* Recommended userspace debayer NV12 width */
    uint32_t preferred_out_height; /* Recommended userspace debayer NV12 height */
    uint32_t fps_num;              /* Frame rate numerator (e.g. 30) */
    uint32_t fps_den;              /* Frame rate denominator (e.g. 1) */
    uint32_t black_level;          /* 10-bit black pedestal (64) */
    uint32_t white_level;          /* 10-bit max code (1023) */
    uint32_t sensor_roll_deg;      /* Physical sensor mount rotation (270 front, 90 rear, 0 TPG) */
    uint32_t flags;                /* TB376FC_CAM_IPC_FLAG_* */
} Tb376fcCamIpcModeDesc;
TB376FC_CAM_IPC_STATIC_ASSERT(sizeof(Tb376fcCamIpcModeDesc) == 64U, "Tb376fcCamIpcModeDesc must be 64 bytes");

typedef struct Tb376fcCamIpcFrameMeta {
    uint32_t magic;                /* TB376FC_CAM_IPC_FRAME_MAGIC ('CR10') */
    uint32_t abi_version;          /* TB376FC_CAM_IPC_ABI_VERSION */
    uint64_t seq;                  /* 1-based monotonic frame sequence number */
    uint64_t timestamp_ns;         /* Monotonic mach_absolute_time in nanoseconds at frame EOF */
    uint32_t slot_index;           /* Ring slot index [0..3] */
    uint32_t slot_offset;          /* Byte offset from mapped ring base VA to RAW10 frame data */
    uint32_t payload_bytes;        /* Valid RAW10 bytes in slot (= raw_stride * raw_height) */
    uint32_t raw_stride;           /* Row stride in bytes */
    uint32_t raw_width;            /* RAW10 width in pixels */
    uint32_t raw_height;           /* RAW10 height in pixels */
    uint32_t exposure_lines;       /* Applied coarse exposure in sensor lines */
    uint32_t exposure_us;          /* Applied exposure in microseconds */
    uint32_t gain_x256;            /* Applied analog gain in Q8.8 fixed-point (256 = 1.0x) */
    uint16_t sensor_id;            /* Hardware chip ID (0x08a8, 0x0d42, 0x0d43, 0x0104) */
    uint16_t sensor_slot;          /* Tb376fcCamIpcSensorSlot */
    uint32_t bayer_order;          /* Tb376fcCamIpcBayerOrder (0 = RGGB) */
    uint32_t flags;                /* TB376FC_CAM_IPC_FLAG_* */
    uint32_t dropped_frames;       /* Cumulative dropped frame count */
    int32_t  temp_deci_c;          /* SoC peak TSENS temperature in deci-degC */
    uint32_t smmu_fsr;             /* APPS_SMMU CB_FSR snapshot (0xC00001FE fault bits == 0) */
    uint32_t line_time_ns;         /* Sensor row period in nanoseconds (for AE math) */
    uint32_t black_level;          /* 10-bit black level (64) */
    uint32_t reserved0;
} Tb376fcCamIpcFrameMeta;
TB376FC_CAM_IPC_STATIC_ASSERT(sizeof(Tb376fcCamIpcFrameMeta) == 96U, "Tb376fcCamIpcFrameMeta must be 96 bytes");

/* Mapped at byte offset 0 of the shared ring memory (first page of TB376FC_CAM_IPC_MEM_TYPE_RING) */
typedef struct Tb376fcCamIpcRingHeader {
    uint32_t magic;                /* TB376FC_CAM_IPC_RING_MAGIC ('CMRG') */
    uint32_t abi_version;          /* TB376FC_CAM_IPC_ABI_VERSION */
    uint32_t slot_count;           /* TB376FC_CAM_IPC_RING_SLOTS (4) */
    uint32_t header_bytes;         /* TB376FC_CAM_IPC_RING_HEADER_BYTES (16384) */
    uint32_t slot_stride_bytes;    /* 16 KiB-aligned byte stride between slots */
    uint32_t ring_total_bytes;     /* header_bytes + slot_count * slot_stride_bytes */
    uint32_t active_state;         /* Tb376fcCamIpcRingState */
    int32_t  last_error;           /* 0 = OK, negative = TB376FC_CAM_ERR_* */
    uint64_t latest_seq;           /* Latest completed frame seq (0 if none yet) */
    uint64_t frames_captured;      /* Total completed frames in this open session */
    uint64_t frames_dropped;       /* Total frames dropped or skipped */
    uint32_t latest_slot;          /* Ring slot [0..5] holding latest_seq */
    uint32_t slot_gen[TB376FC_CAM_IPC_RING_SLOTS]; /* Odd while DMA/updating, even when stable */
    uint32_t reserved[3];
    Tb376fcCamIpcModeDesc  mode;
    Tb376fcCamIpcFrameMeta slots[TB376FC_CAM_IPC_RING_SLOTS];
} Tb376fcCamIpcRingHeader;
TB376FC_CAM_IPC_STATIC_ASSERT(sizeof(Tb376fcCamIpcRingHeader) == 736U, "Tb376fcCamIpcRingHeader must be 736 bytes");

/* ============================================================================
 * External Method Request / Response Structs (Selectors 0..5)
 * ============================================================================ */

/* Selector 0: TB376FC_CAM_SEL_OPEN_POWER_ON */
typedef struct Tb376fcCamIpcOpenReq {
    uint32_t abi_version;          /* Must be TB376FC_CAM_IPC_ABI_VERSION (or 0 for default) */
    uint32_t sensor_slot;          /* Tb376fcCamIpcSensorSlot */
    uint32_t mode_id;              /* Tb376fcCamIpcModeId */
    uint32_t fps_num;              /* Requested fps (0 or 30 -> 30 fps; 15 -> 15 fps) */
    uint32_t flags;                /* TB376FC_CAM_IPC_FLAG_COLOR_BAR etc. */
    uint32_t reserved[3];
} Tb376fcCamIpcOpenReq;
TB376FC_CAM_IPC_STATIC_ASSERT(sizeof(Tb376fcCamIpcOpenReq) == 32U, "Tb376fcCamIpcOpenReq must be 32 bytes");

typedef struct Tb376fcCamIpcOpenResp {
    uint32_t abi_version;
    int32_t  status;               /* 0 = OK, negative = TB376FC_CAM_ERR_* */
    uint16_t sensor_id;            /* Verified hardware chip ID */
    int16_t  smmu_cb;              /* Dynamically bound APPS_SMMU NS CB index */
    uint32_t power_refcount;       /* Active power refcount (>= 1 on success) */
    int32_t  temp_deci_c;          /* Peak TSENS temp at open */
    uint32_t slot_count;           /* 4 */
    uint32_t header_bytes;         /* 16384 */
    uint32_t slot_stride_bytes;    /* Per-slot byte stride */
    uint32_t ring_total_bytes;     /* Total mapping size for IOConnectMapMemory64 */
    uint32_t mem_type;             /* TB376FC_CAM_IPC_MEM_TYPE_RING (0) */
    uint32_t reserved[2];
    Tb376fcCamIpcModeDesc mode;
} Tb376fcCamIpcOpenResp;
TB376FC_CAM_IPC_STATIC_ASSERT(sizeof(Tb376fcCamIpcOpenResp) == 112U, "Tb376fcCamIpcOpenResp must be 112 bytes");

/* Selector 1: TB376FC_CAM_SEL_CLOSE_POWER_OFF */
typedef struct Tb376fcCamIpcCloseReq {
    uint32_t abi_version;
    uint32_t flags;
    uint32_t reserved[2];
} Tb376fcCamIpcCloseReq;
TB376FC_CAM_IPC_STATIC_ASSERT(sizeof(Tb376fcCamIpcCloseReq) == 16U, "Tb376fcCamIpcCloseReq must be 16 bytes");

typedef struct Tb376fcCamIpcCloseResp {
    uint32_t abi_version;
    int32_t  status;               /* 0 = OK */
    uint32_t audit_all_off;        /* 1 = hardware readback audit confirmed all rails/MCLK/GDSC OFF */
    uint32_t power_refcount;       /* 0 when fully powered down */
    uint64_t frames_captured;
    uint64_t frames_dropped;
} Tb376fcCamIpcCloseResp;
TB376FC_CAM_IPC_STATIC_ASSERT(sizeof(Tb376fcCamIpcCloseResp) == 32U, "Tb376fcCamIpcCloseResp must be 32 bytes");

/* Selector 2: TB376FC_CAM_SEL_SET_MODE */
typedef struct Tb376fcCamIpcModeReq {
    uint32_t abi_version;
    uint32_t sensor_slot;          /* Tb376fcCamIpcSensorSlot */
    uint32_t mode_id;              /* Tb376fcCamIpcModeId */
    uint32_t fps_num;              /* 0/30 -> 30 fps, 15 -> 15 fps */
    uint32_t flags;                /* TB376FC_CAM_IPC_FLAG_COLOR_BAR etc. */
    uint32_t reserved[3];
} Tb376fcCamIpcModeReq;
TB376FC_CAM_IPC_STATIC_ASSERT(sizeof(Tb376fcCamIpcModeReq) == 32U, "Tb376fcCamIpcModeReq must be 32 bytes");

typedef struct Tb376fcCamIpcModeResp {
    uint32_t abi_version;
    int32_t  status;               /* 0 = OK */
    uint32_t slot_count;           /* 4 */
    uint32_t header_bytes;         /* 16384 */
    uint32_t slot_stride_bytes;
    uint32_t ring_total_bytes;
    uint16_t sensor_id;            /* Expected or verified chip ID */
    uint16_t reserved16;
    uint32_t reserved0;
    Tb376fcCamIpcModeDesc mode;
} Tb376fcCamIpcModeResp;
TB376FC_CAM_IPC_STATIC_ASSERT(sizeof(Tb376fcCamIpcModeResp) == 96U, "Tb376fcCamIpcModeResp must be 96 bytes");

/* Selector 3: TB376FC_CAM_SEL_MAP_RING */
typedef struct Tb376fcCamIpcRingInfo {
    uint32_t magic;                /* TB376FC_CAM_IPC_RING_MAGIC */
    uint32_t abi_version;
    uint32_t mem_type;             /* TB376FC_CAM_IPC_MEM_TYPE_RING (0) */
    uint32_t slot_count;           /* 4 */
    uint32_t header_bytes;         /* 16384 */
    uint32_t slot_stride_bytes;
    uint32_t ring_total_bytes;
    uint32_t active_state;         /* Tb376fcCamIpcRingState */
    uint32_t slot_offsets[TB376FC_CAM_IPC_RING_SLOTS]; /* Byte offsets of slots 0..5 */
    uint16_t sensor_id;
    int16_t  smmu_cb;
    uint32_t reserved[1];
    Tb376fcCamIpcModeDesc mode;
} Tb376fcCamIpcRingInfo;
TB376FC_CAM_IPC_STATIC_ASSERT(sizeof(Tb376fcCamIpcRingInfo) == 128U, "Tb376fcCamIpcRingInfo must be 128 bytes");

/* Selector 4: TB376FC_CAM_SEL_DEQUEUE_FRAME */
typedef struct Tb376fcCamIpcDequeueReq {
    uint32_t abi_version;
    uint32_t timeout_ms;           /* Bounded wait (clamped to <= 1500 ms; 0 = poll/default 100 ms) */
    uint64_t last_seq;             /* Wait for a frame with seq > last_seq */
    uint32_t flags;                /* TB376FC_CAM_IPC_FLAG_NONBLOCK */
    uint32_t reserved0;
} Tb376fcCamIpcDequeueReq;
TB376FC_CAM_IPC_STATIC_ASSERT(sizeof(Tb376fcCamIpcDequeueReq) == 24U, "Tb376fcCamIpcDequeueReq must be 24 bytes");

/* Selector 5: TB376FC_CAM_SEL_SET_AE_GAIN */
typedef struct Tb376fcCamIpcAeGainReq {
    uint32_t abi_version;
    uint32_t exposure_lines;       /* Coarse integration lines (0 = derive from exposure_us or keep current) */
    uint32_t exposure_us;          /* Used only if exposure_lines == 0 (0 = keep current) */
    uint32_t gain_x256;            /* Analog gain Q8.8 (256 = 1.0x; 0 = keep current; max 4096 GC / 3968 OV) */
    uint32_t flags;                /* Reserved (0) */
    uint32_t reserved[3];
} Tb376fcCamIpcAeGainReq;
TB376FC_CAM_IPC_STATIC_ASSERT(sizeof(Tb376fcCamIpcAeGainReq) == 32U, "Tb376fcCamIpcAeGainReq must be 32 bytes");

typedef struct Tb376fcCamIpcAeGainResp {
    uint32_t abi_version;
    int32_t  status;               /* 0 = OK */
    uint32_t applied_exposure_lines;
    uint32_t applied_exposure_us;
    uint32_t applied_gain_x256;
    uint32_t min_exposure_lines;
    uint32_t max_exposure_lines;
    uint32_t min_gain_x256;        /* 256 (1.0x) */
    uint32_t max_gain_x256;        /* 4096 (16.0x GC08A8) or 3968 (15.5x OV13B10) */
    uint32_t line_time_ns;
    uint32_t vts_lines;
    uint32_t reserved0;
} Tb376fcCamIpcAeGainResp;
TB376FC_CAM_IPC_STATIC_ASSERT(sizeof(Tb376fcCamIpcAeGainResp) == 48U, "Tb376fcCamIpcAeGainResp must be 48 bytes");

/* Selector 6: TB376FC_CAM_SEL_E2E_LOG
 * Strict 0 mW (never touches camera rails/clocks/MMIO/power). Silent kIOReturnSuccess
 * no-op when `tb376fc-e2e-probe=0`; when `tb376fc-e2e-probe=1`, routes sanitized
 * ASCII through the shared `kern_exec.o` `[e2e]` rate-limiter & 0x8D E2ER ring. */
#define TB376FC_CAM_IPC_E2E_LOG_MAX_TEXT    UINT32_C(151)

typedef struct Tb376fcCamIpcE2eLogReq {
    uint32_t length;       /* Payload bytes (0..151; kernel clamps to sizeof(text)) */
    uint32_t flags;        /* Reserved = 0 */
    char     text[152];    /* ASCII payload, NUL-terminated */
} Tb376fcCamIpcE2eLogReq;
TB376FC_CAM_IPC_STATIC_ASSERT(sizeof(Tb376fcCamIpcE2eLogReq) == 160U, "Tb376fcCamIpcE2eLogReq must be 160 bytes");

/* Selector 7: TB376FC_CAM_SEL_SET_FOCUS (additive, backwards-compatible with ABI v1.2) */
#define TB376FC_CAM_IPC_FOCUS_FLAG_QUERY_ONLY (UINT32_C(1) << 0) /* Read vcm_ready/vcm_dac without writing */
#define TB376FC_CAM_IPC_FOCUS_FLAG_RAW_RANGE  (UINT32_C(1) << 1) /* Allow full [0..1023] instead of [180..579] */

typedef struct Tb376fcCamIpcFocusReq {
    uint32_t abi_version;  /* TB376FC_CAM_IPC_ABI_VERSION (or 0) */
    uint32_t dac;          /* Requested GT9772 DAC [180..579] (or [0..1023] with RAW_RANGE) */
    uint32_t flags;        /* TB376FC_CAM_IPC_FOCUS_FLAG_* */
    uint32_t reserved0;
} Tb376fcCamIpcFocusReq;
TB376FC_CAM_IPC_STATIC_ASSERT(sizeof(Tb376fcCamIpcFocusReq) == 16U, "Tb376fcCamIpcFocusReq must be 16 bytes");

typedef struct Tb376fcCamIpcFocusResp {
    uint32_t abi_version;
    int32_t  status;       /* 0 = OK, negative = TB376FC_CAM_ERR_* */
    uint32_t applied_dac;  /* Current/staged GT9772 DAC */
    uint32_t min_dac;      /* 180 (Infinity / Far) */
    uint32_t max_dac;      /* 579 (Macro / Near) */
    uint32_t vcm_ready;    /* 1 if GT9772 ACKed & powered, 0 otherwise */
} Tb376fcCamIpcFocusResp;
TB376FC_CAM_IPC_STATIC_ASSERT(sizeof(Tb376fcCamIpcFocusResp) == 24U, "Tb376fcCamIpcFocusResp must be 24 bytes");

/* Rate-limit routine UserClient attach IOLog (keeps first attach proof while suppressing
 * per-message IPC log-client churn; real open/setmode/error paths log independently). */
static inline int tb376fc_cam_should_log_uc_attach(uint32_t client_id) {
    return (client_id == 1U) ? 1 : 0;
}

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_CAMERA_IPC_H */
