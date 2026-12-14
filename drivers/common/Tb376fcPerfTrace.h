/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP)
 * End-to-End Frame Performance Trace Binary Ring ABI ("PRF1")
 *
 * Strictly freestanding ISO C11 (-pedantic) + C++17 compatible:
 *   - Compiled with -mgeneral-regs-only, 0 FP/SIMD instructions, 0 dc zva
 *   - 0 libc builtins (_memcpy/_memset/_bzero avoided via explicit loops)
 *   - 0 bytes heap allocation & single relaxed atomic check when disabled
 *   - Lazy 8 MiB ring allocation ONLY when enabled via tb376fc-perf-trace=1
 *     boot-arg or runtime USB debug control command (CMD_PERF_CTRL 0x8E "PRFE")
 */
#ifndef TB376FC_PERF_TRACE_H
#define TB376FC_PERF_TRACE_H

#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 1. Locked Binary Wire Format Constants ("PRF1")
 * ============================================================================ */
#define TB376FC_PERF_TRACE_MAGIC            UINT32_C(0x50524631) /* 'PRF1' */
#define TB376FC_PERF_TRACE_VERSION          UINT32_C(1)
#define TB376FC_PERF_TRACE_HEADER_BYTES     UINT32_C(64)
#define TB376FC_PERF_TRACE_EVENT_BYTES      UINT32_C(32)
#define TB376FC_PERF_TRACE_RING_CAPACITY    UINT32_C(262144)     /* 262144 * 32 B = 8 MiB (lazy diag-only) */
#define TB376FC_PERF_TRACE_RING_MASK        (TB376FC_PERF_TRACE_RING_CAPACITY - UINT32_C(1))
#define TB376FC_PERF_TRACE_RING_BYTES       (TB376FC_PERF_TRACE_RING_CAPACITY * TB376FC_PERF_TRACE_EVENT_BYTES)
#define TB376FC_PERF_TRACE_MAX_TOTAL_BYTES  (TB376FC_PERF_TRACE_HEADER_BYTES + TB376FC_PERF_TRACE_RING_BYTES)
#define TB376FC_PERF_TRACE_TIMEBASE_HZ      UINT32_C(24000000)   /* 24.0 MHz mach_absolute_time */
#define TB376FC_PERF_TRACE_GPU_CLK_HZ       UINT32_C(19200000)   /* 19.2 MHz GPU always-on clock */

/* Return codes */
enum {
    TB376FC_PERF_OK              = 0,
    TB376FC_PERF_ERR_ARG         = -1,
    TB376FC_PERF_ERR_UNSUPPORTED = -2,
    TB376FC_PERF_ERR_NOMEM       = -3,
    TB376FC_PERF_ERR_BUSY        = -4
};

/* Header flags (Tb376fcPerfHeader.flags) */
#define TB376FC_PERF_HDR_FLAG_ENABLED       (UINT32_C(1) << 0)
#define TB376FC_PERF_HDR_FLAG_ALLOCATED     (UINT32_C(1) << 1)
#define TB376FC_PERF_HDR_FLAG_WRAPPED       (UINT32_C(1) << 2)
#define TB376FC_PERF_HDR_FLAG_BOOT_ARG      (UINT32_C(1) << 3)
#define TB376FC_PERF_HDR_FLAG_LEAN          (UINT32_C(1) << 4)
#define TB376FC_PERF_FLAG_LEAN              TB376FC_PERF_HDR_FLAG_LEAN

/* Trace capture modes (tb376fc_perf_is_enabled / tb376fcPerfTraceEnabled) */
#define TB376FC_PERF_MODE_OFF               UINT32_C(0)
#define TB376FC_PERF_MODE_FULL              UINT32_C(1)
#define TB376FC_PERF_MODE_LEAN              UINT32_C(2)

/* KMD 0x7104 32-bit status word layout: 0 in OFF/LEAN; bit0=1 | (captureGen24<<8) in FULL */
#define TB376FC_PERF_STATUS_FULL_BIT        UINT32_C(0x00000001)
#define TB376FC_PERF_STATUS_GEN_SHIFT       UINT32_C(8)
#define TB376FC_PERF_STATUS_GEN_MASK        UINT32_C(0x00FFFFFF)

/* Event cpuFlags bitfield layout (Tb376fcPerfEvent.cpuFlags) */
#define TB376FC_PERF_CPU_MASK               UINT16_C(0x000F)     /* Bits [3:0]: CPU ID 0..15 */
#define TB376FC_PERF_FLAG_IRQ_CTX           UINT16_C(0x0010)     /* Bit 4: emitted in IRQ context */
#define TB376FC_PERF_FLAG_GPU_CLK           UINT16_C(0x0020)     /* Bit 5: aux duration in 19.2 MHz ticks */
#define TB376FC_PERF_FLAG_END               UINT16_C(0x0040)     /* Bit 6: span end marker */
#define TB376FC_PERF_FLAG_BEGIN             UINT16_C(0x0080)     /* Bit 7: span begin marker */
#define TB376FC_PERF_SUBFLAGS_SHIFT         UINT16_C(8)          /* Bits [15:8]: event-specific flags */

/* RenderPass stats sub-flags (OR into cpuFlags for TB376FC_PERF_EVT_RENDER_PASS_STATS) */
#define TB376FC_PERF_RP_FLAG_GMEM           UINT16_C(0x0100)     /* Bit 8: tiled GMEM render pass */
#define TB376FC_PERF_RP_FLAG_SYSMEM         UINT16_C(0x0200)     /* Bit 9: direct SYSMEM fallback */
#define TB376FC_PERF_RP_FLAG_LOAD           UINT16_C(0x0400)     /* Bit 10: GMEM load emitted */
#define TB376FC_PERF_RP_FLAG_STORE          UINT16_C(0x0800)     /* Bit 11: GMEM store emitted */
#define TB376FC_PERF_RP_FLAG_AGGREGATED     UINT16_C(0x1000)     /* Bit 12: per-CB aggregated RP summary (arg1=[31:16]=gmem,[15:0]=passes) */

/* RenderPass GPU span V2 per-pass sub-flags (cpuFlags[15:8] for TB376FC_PERF_EVT_RENDER_PASS_GPU_SPAN) */
#define TB376FC_PERF_RP_FLAG_UBWC_COLOR     UINT16_C(0x1000)     /* Bit 12: color0 uses UBWC (V2 span) */
#define TB376FC_PERF_RP_FLAG_BLEND_EN       UINT16_C(0x2000)     /* Bit 13: color blend enabled (V2 span) */
#define TB376FC_PERF_RP_FLAG_HAS_DEPTH      UINT16_C(0x4000)     /* Bit 14: depth/stencil attachment (V2 span) */
#define TB376FC_PERF_RP_FLAG_PASS_FLAGS_V2  UINT16_C(0x8000)     /* Bit 15: V2 per-pass flags present */

/* Metal / M2V sub-flags (OR into cpuFlags[15:8] for METAL_COMMIT / METAL_WUS_WAIT / M2V_ENCODE_DONE / METAL_CPU_DETAIL) */
#define TB376FC_PERF_M2V_FLAG_SPLIT_V2        UINT16_C(0x0100)   /* Bit 8: split CPU/queue/wall timing format */
#define TB376FC_PERF_M2V_FLAG_COMPOSITOR      UINT16_C(0x0200)   /* Bit 9: RenderServer / backboardd process */
#define TB376FC_PERF_M2V_FLAG_ASYNC_ENC       UINT16_C(0x0400)   /* Bit 10: encoded via async EncodeThread */
#define TB376FC_PERF_M2V_FLAG_TRUE_THREAD_CPU UINT16_C(0x0800)   /* Bit 11: true kernel thread_info(THREAD_EXTENDED_INFO) CPU time */
#define TB376FC_PERF_M2V_FLAG_WALL_DETAIL     UINT16_C(0x1000)   /* Bit 12: companion METAL_CPU_DETAIL wall-active & preempt record */

/* Metal CB <-> KMD fence bind sub-flags (OR into cpuFlags[15:8] for TB376FC_PERF_EVT_METAL_CB_FENCE_BIND) */
#define TB376FC_PERF_BIND_FLAG_COALESCED      UINT16_C(0x0100)   /* Bit 8: >1 unique Metal CBs shared this Vulkan submit */

/* Shader/RT metadata sub-flags (OR into cpuFlags for TB376FC_PERF_EVT_SHADER_META) */
#define TB376FC_PERF_SHADER_FLAG_STATIC_V2      UINT16_C(0x0080) /* Bit 7: V2 strictly static IR3 metadata */
#define TB376FC_PERF_SHADER_FLAG_GMEM           UINT16_C(0x0100) /* Bit 8: tiled GMEM render pass (legacy V1) */
#define TB376FC_PERF_SHADER_FLAG_HAS_DEPTH      UINT16_C(0x0200) /* Bit 9: depth/stencil attachment present */
#define TB376FC_PERF_SHADER_FLAG_BLEND_EN       UINT16_C(0x0400) /* Bit 10: color blend enabled on heaviest FS draw */
#define TB376FC_PERF_SHADER_FLAG_HAS_SPILLS     UINT16_C(0x0800) /* Bit 11: private memory spills present (pvtmem > 0) */
#define TB376FC_PERF_SHADER_FLAG_LOAD_OP_LOAD   UINT16_C(0x1000) /* Bit 12: color/depth loadOp == LOAD */
#define TB376FC_PERF_SHADER_FLAG_STORE_OP_STORE UINT16_C(0x2000) /* Bit 13: color/depth storeOp == STORE */
#define TB376FC_PERF_SHADER_FLAG_IS_COMPUTE     UINT16_C(0x4000) /* Bit 14: compute shader metadata */
#define TB376FC_PERF_SHADER_FLAG_UBWC_COLOR     UINT16_C(0x8000) /* Bit 15: color0 attachment uses UBWC */

/* Scenario marker IDs (arg0 for TB376FC_PERF_EVT_SCENARIO_MARKER) */
#define TB376FC_PERF_SCENARIO_UNSCOPED         UINT32_C(0)
#define TB376FC_PERF_SCENARIO_HOME_SWIPE       UINT32_C(1)
#define TB376FC_PERF_SCENARIO_CONTROL_CENTER   UINT32_C(2)
#define TB376FC_PERF_SCENARIO_TODAY_VIEW       UINT32_C(3)
#define TB376FC_PERF_SCENARIO_MULTITASK_SWITCH UINT32_C(4)
#define TB376FC_PERF_SCENARIO_VERTICAL_SCROLL  UINT32_C(5)
#define TB376FC_PERF_SCENARIO_PINCH_PAN        UINT32_C(6)

/* Scenario marker actions (arg1 for TB376FC_PERF_EVT_SCENARIO_MARKER) */
#define TB376FC_PERF_SCENARIO_INSTANT       UINT32_C(0)
#define TB376FC_PERF_SCENARIO_START         UINT32_C(1)
#define TB376FC_PERF_SCENARIO_STOP          UINT32_C(2)
#define TB376FC_PERF_SCENARIO_PHASE         UINT32_C(3)

/* Phase sub-marker IDs (aux[7:0] when arg1 == TB376FC_PERF_SCENARIO_PHASE) */
#define TB376FC_PERF_PHASE_NONE             UINT8_C(0)
#define TB376FC_PERF_PHASE_DOWN             UINT8_C(1)
#define TB376FC_PERF_PHASE_DRAG             UINT8_C(2)
#define TB376FC_PERF_PHASE_CONSTANT_HOLD    UINT8_C(3)
#define TB376FC_PERF_PHASE_RELEASE          UINT8_C(4)
#define TB376FC_PERF_PHASE_INERTIA          UINT8_C(5)
#define TB376FC_PERF_PHASE_TRANSITION       UINT8_C(6)
#define TB376FC_PERF_PHASE_IDLE             UINT8_C(7)

/* Scenario-specific substep IDs (aux[15:8] when arg1 == TB376FC_PERF_SCENARIO_PHASE) */
#define TB376FC_PERF_SUBSTEP_NONE           UINT8_C(0)
#define TB376FC_PERF_SUBSTEP_CC_OPEN_DRAG   UINT8_C(1)
#define TB376FC_PERF_SUBSTEP_CC_LIVE_SCRUB  UINT8_C(2)
#define TB376FC_PERF_SUBSTEP_CC_DISMISS     UINT8_C(3)
#define TB376FC_PERF_SUBSTEP_TV_OPEN        UINT8_C(1)
#define TB376FC_PERF_SUBSTEP_TV_SCRUB       UINT8_C(2)
#define TB376FC_PERF_SUBSTEP_TV_FLICK_UP    UINT8_C(3)
#define TB376FC_PERF_SUBSTEP_TV_FLICK_DOWN  UINT8_C(4)
#define TB376FC_PERF_SUBSTEP_TV_RETURN_LEFT UINT8_C(5)
#define TB376FC_PERF_SUBSTEP_MT_ASCENT      UINT8_C(1)
#define TB376FC_PERF_SUBSTEP_MT_EASE_OUT    UINT8_C(2)
#define TB376FC_PERF_SUBSTEP_MT_HOLD        UINT8_C(3)
#define TB376FC_PERF_SUBSTEP_MT_SCRUB       UINT8_C(4)
#define TB376FC_PERF_SUBSTEP_MT_DISMISS_TAP UINT8_C(5)
#define TB376FC_PERF_SUBSTEP_MT_DISMISS_SWP UINT8_C(6)

/* Phase sub-marker flags (aux[63:48]) */
#define TB376FC_PERF_PHASE_FLAG_EDGE_SWIPE  UINT16_C(0x0001)
#define TB376FC_PERF_PHASE_FLAG_DIRECTION   UINT16_C(0x0002)

/* ============================================================================
 * 2. USB DebugLog Wire Constants (CMD_PERF_CTRL 0x8E / CMD_PERF_PULL 0x8F)
 * ============================================================================ */
#define TB376FC_USBDBG_CMD_PERF_CTRL        UINT8_C(0x8E)        /* 4B payload: PRF0/PRFR/PRFE/PRFD/PRFL */
#define TB376FC_USBDBG_CMD_PERF_PULL        UINT8_C(0x8F)        /* 4B "PRFP" or 8B "PRFP"+le32 off */
#define TB376FC_USBDBG_PKT_PERF_DATA        UINT8_C(0x0B)        /* [le32 offset][up to 3520B data] */
#define TB376FC_USBDBG_PERF_PULL_FLAG_LAST  UINT8_C(0x80)        /* Set on final chunk / EOF */
#define TB376FC_USBDBG_PERF_PULL_MAX_DATA   UINT32_C(3520)       /* Fits 3584B TX DMA & avoids ZLP */

enum {
    TB376FC_PERF_CTRL_INVALID     = 0U,
    TB376FC_PERF_CTRL_HEADER      = 1U, /* "PRF0" */
    TB376FC_PERF_CTRL_RESET       = 2U, /* "PRFR" */
    TB376FC_PERF_CTRL_ENABLE      = 3U, /* "PRFE" */
    TB376FC_PERF_CTRL_DISABLE     = 4U, /* "PRFD" */
    TB376FC_PERF_CTRL_ENABLE_LEAN = 5U  /* "PRFL" */
};

/* ============================================================================
 * 3. Locked Event Types (uint16_t)
 * ============================================================================ */
typedef enum Tb376fcPerfEventType {
    TB376FC_PERF_EVT_NONE              = 0u,
    TB376FC_PERF_EVT_TOUCH_REPORT      = 1u,
    TB376FC_PERF_EVT_HID_DISPATCH      = 2u,
    TB376FC_PERF_EVT_METAL_COMMIT      = 3u,
    TB376FC_PERF_EVT_METAL_WUS_WAIT    = 4u,
    TB376FC_PERF_EVT_M2V_ENCODE_DONE   = 5u,
    TB376FC_PERF_EVT_KMD_SUBMIT_ENTER  = 6u,
    TB376FC_PERF_EVT_KMD_LOCK_ACQUIRED = 7u,
    TB376FC_PERF_EVT_KMD_RB_WRITE      = 8u,
    TB376FC_PERF_EVT_GPU_EXEC_SPAN     = 9u,
    TB376FC_PERF_EVT_FENCE_IRQ         = 10u,
    TB376FC_PERF_EVT_DPU_VALIDATE      = 11u,
    TB376FC_PERF_EVT_DPU_FLIP_SUBMIT   = 12u,
    TB376FC_PERF_EVT_DPU_LATCH         = 13u,
    TB376FC_PERF_EVT_CPU_FREQ_CHANGE   = 14u,
    TB376FC_PERF_EVT_RENDER_PASS_STATS = 15u,
    TB376FC_PERF_EVT_SCENARIO_MARKER      = 16u,
    TB376FC_PERF_EVT_METAL_CPU_DETAIL     = 17u,
    TB376FC_PERF_EVT_RENDER_PASS_GPU_SPAN = 18u,
    TB376FC_PERF_EVT_THERMAL_SAMPLE       = 19u,
    TB376FC_PERF_EVT_METAL_CB_FENCE_BIND  = 20u,
    TB376FC_PERF_EVT_SHADER_META          = 21u,
    TB376FC_PERF_EVT_MAX                  = 21u
} Tb376fcPerfEventType;

/* ============================================================================
 * 4. Locked Fixed-Layout Structures (Exact 32 B Event, Exact 64 B Header)
 * ============================================================================ */
typedef struct Tb376fcPerfEvent {
    uint64_t tsTicks;   /* [0..7]   Monotonic timestamp (24 MHz mach_absolute_time) */
    uint32_t pid;       /* [8..11]  Process ID (0 for kernel/IRQ) */
    uint16_t type;      /* [12..13] Tb376fcPerfEventType */
    uint16_t cpuFlags;  /* [14..15] [3:0]=cpuId, [7:4]=ctxFlags, [15:8]=subFlags */
    uint32_t arg0;      /* [16..19] Event-specific argument 0 (e.g. frame/fence seq) */
    uint32_t arg1;      /* [20..23] Event-specific argument 1 */
    uint64_t aux;       /* [24..31] Event-specific 64-bit auxiliary payload */
} Tb376fcPerfEvent;

typedef struct Tb376fcPerfHeader {
    uint32_t magic;        /* [0..3]   TB376FC_PERF_TRACE_MAGIC (0x50524631) */
    uint32_t version;      /* [4..7]   TB376FC_PERF_TRACE_VERSION (1) */
    uint32_t headerBytes;  /* [8..11]  64 */
    uint32_t eventBytes;   /* [12..15] 32 */
    uint32_t timebaseHz;   /* [16..19] 24000000 */
    uint32_t gpuClkHz;     /* [20..23] 19200000 */
    uint32_t ringCap;      /* [24..27] 262144 */
    uint32_t count;        /* [28..31] Valid events currently retained (<= ringCap) */
    uint64_t totalWritten; /* [32..39] Total events committed since reset */
    uint64_t dropped;      /* [40..47] Overwritten (wrap) + contended drops */
    uint64_t startSeq;     /* [48..55] Sequence number of oldest retained event */
    uint32_t flags;        /* [56..59] TB376FC_PERF_HDR_FLAG_* */
    uint32_t reserved;     /* [60..63] Reserved, always 0 */
} Tb376fcPerfHeader;

#ifdef __cplusplus
static_assert(sizeof(Tb376fcPerfEvent) == TB376FC_PERF_TRACE_EVENT_BYTES,
              "Tb376fcPerfEvent must be exactly 32 bytes");
static_assert(sizeof(Tb376fcPerfHeader) == TB376FC_PERF_TRACE_HEADER_BYTES,
              "Tb376fcPerfHeader must be exactly 64 bytes");
#else
_Static_assert(sizeof(Tb376fcPerfEvent) == TB376FC_PERF_TRACE_EVENT_BYTES,
               "Tb376fcPerfEvent must be exactly 32 bytes");
_Static_assert(sizeof(Tb376fcPerfHeader) == TB376FC_PERF_TRACE_HEADER_BYTES,
               "Tb376fcPerfHeader must be exactly 64 bytes");
#endif

/* ============================================================================
 * 5. Pure-Integer Little-Endian Codec & Timestamp Conversion Helpers
 *    (0 FP/SIMD, 0 libc builtins, overflow-safe for >500 years uptime)
 * ============================================================================ */
static inline void tb376fc_perf_put_le16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & UINT16_C(0xFF));
    p[1] = (uint8_t)((v >> 8U) & UINT16_C(0xFF));
}

static inline void tb376fc_perf_put_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & UINT32_C(0xFF));
    p[1] = (uint8_t)((v >> 8U) & UINT32_C(0xFF));
    p[2] = (uint8_t)((v >> 16U) & UINT32_C(0xFF));
    p[3] = (uint8_t)((v >> 24U) & UINT32_C(0xFF));
}

static inline void tb376fc_perf_put_le64(uint8_t *p, uint64_t v) {
    tb376fc_perf_put_le32(p, (uint32_t)(v & UINT64_C(0xFFFFFFFF)));
    tb376fc_perf_put_le32(p + 4U, (uint32_t)((v >> 32U) & UINT64_C(0xFFFFFFFF)));
}

static inline uint16_t tb376fc_perf_get_le16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8U));
}

static inline uint32_t tb376fc_perf_get_le32(const uint8_t *p) {
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8U) |
           ((uint32_t)p[2] << 16U) |
           ((uint32_t)p[3] << 24U);
}

static inline uint64_t tb376fc_perf_get_le64(const uint8_t *p) {
    return (uint64_t)tb376fc_perf_get_le32(p) |
           ((uint64_t)tb376fc_perf_get_le32(p + 4U) << 32U);
}

static inline void tb376fc_perf_init_empty_header(Tb376fcPerfHeader *hdr) {
    if (!hdr) {
        return;
    }
    hdr->magic        = TB376FC_PERF_TRACE_MAGIC;
    hdr->version      = TB376FC_PERF_TRACE_VERSION;
    hdr->headerBytes  = TB376FC_PERF_TRACE_HEADER_BYTES;
    hdr->eventBytes   = TB376FC_PERF_TRACE_EVENT_BYTES;
    hdr->timebaseHz   = TB376FC_PERF_TRACE_TIMEBASE_HZ;
    hdr->gpuClkHz     = TB376FC_PERF_TRACE_GPU_CLK_HZ;
    hdr->ringCap      = TB376FC_PERF_TRACE_RING_CAPACITY;
    hdr->count        = 0U;
    hdr->totalWritten = 0ULL;
    hdr->dropped      = 0ULL;
    hdr->startSeq     = 0ULL;
    hdr->flags        = 0U;
    hdr->reserved     = 0U;
}

static inline void tb376fc_perf_encode_header(
    const Tb376fcPerfHeader *hdr,
    uint8_t out[TB376FC_PERF_TRACE_HEADER_BYTES]) {
    if (!hdr || !out) {
        return;
    }
    tb376fc_perf_put_le32(out + 0U,  hdr->magic);
    tb376fc_perf_put_le32(out + 4U,  hdr->version);
    tb376fc_perf_put_le32(out + 8U,  hdr->headerBytes);
    tb376fc_perf_put_le32(out + 12U, hdr->eventBytes);
    tb376fc_perf_put_le32(out + 16U, hdr->timebaseHz);
    tb376fc_perf_put_le32(out + 20U, hdr->gpuClkHz);
    tb376fc_perf_put_le32(out + 24U, hdr->ringCap);
    tb376fc_perf_put_le32(out + 28U, hdr->count);
    tb376fc_perf_put_le64(out + 32U, hdr->totalWritten);
    tb376fc_perf_put_le64(out + 40U, hdr->dropped);
    tb376fc_perf_put_le64(out + 48U, hdr->startSeq);
    tb376fc_perf_put_le32(out + 56U, hdr->flags);
    tb376fc_perf_put_le32(out + 60U, hdr->reserved);
}

static inline int tb376fc_perf_decode_header(
    const uint8_t in[TB376FC_PERF_TRACE_HEADER_BYTES],
    Tb376fcPerfHeader *out) {
    if (!in || !out) {
        return TB376FC_PERF_ERR_ARG;
    }
    out->magic        = tb376fc_perf_get_le32(in + 0U);
    out->version      = tb376fc_perf_get_le32(in + 4U);
    out->headerBytes  = tb376fc_perf_get_le32(in + 8U);
    out->eventBytes   = tb376fc_perf_get_le32(in + 12U);
    out->timebaseHz   = tb376fc_perf_get_le32(in + 16U);
    out->gpuClkHz     = tb376fc_perf_get_le32(in + 20U);
    out->ringCap      = tb376fc_perf_get_le32(in + 24U);
    out->count        = tb376fc_perf_get_le32(in + 28U);
    out->totalWritten = tb376fc_perf_get_le64(in + 32U);
    out->dropped      = tb376fc_perf_get_le64(in + 40U);
    out->startSeq     = tb376fc_perf_get_le64(in + 48U);
    out->flags        = tb376fc_perf_get_le32(in + 56U);
    out->reserved     = tb376fc_perf_get_le32(in + 60U);
    if (out->magic != TB376FC_PERF_TRACE_MAGIC ||
        out->version != TB376FC_PERF_TRACE_VERSION ||
        out->headerBytes != TB376FC_PERF_TRACE_HEADER_BYTES ||
        out->eventBytes != TB376FC_PERF_TRACE_EVENT_BYTES ||
        out->timebaseHz == 0U ||
        out->gpuClkHz == 0U ||
        out->ringCap == 0U ||
        out->count > out->ringCap) {
        return TB376FC_PERF_ERR_ARG;
    }
    return TB376FC_PERF_OK;
}

static inline void tb376fc_perf_encode_event(
    const Tb376fcPerfEvent *ev,
    uint8_t out[TB376FC_PERF_TRACE_EVENT_BYTES]) {
    if (!ev || !out) {
        return;
    }
    tb376fc_perf_put_le64(out + 0U,  ev->tsTicks);
    tb376fc_perf_put_le32(out + 8U,  ev->pid);
    tb376fc_perf_put_le16(out + 12U, ev->type);
    tb376fc_perf_put_le16(out + 14U, ev->cpuFlags);
    tb376fc_perf_put_le32(out + 16U, ev->arg0);
    tb376fc_perf_put_le32(out + 20U, ev->arg1);
    tb376fc_perf_put_le64(out + 24U, ev->aux);
}

static inline void tb376fc_perf_decode_event(
    const uint8_t in[TB376FC_PERF_TRACE_EVENT_BYTES],
    Tb376fcPerfEvent *out) {
    if (!in || !out) {
        return;
    }
    out->tsTicks  = tb376fc_perf_get_le64(in + 0U);
    out->pid      = tb376fc_perf_get_le32(in + 8U);
    out->type     = tb376fc_perf_get_le16(in + 12U);
    out->cpuFlags = tb376fc_perf_get_le16(in + 14U);
    out->arg0     = tb376fc_perf_get_le32(in + 16U);
    out->arg1     = tb376fc_perf_get_le32(in + 20U);
    out->aux      = tb376fc_perf_get_le64(in + 24U);
}

/* Pure-integer timestamp conversions (24 MHz Apple timebase & 19.2 MHz GPU clock) */
static inline uint64_t tb376fc_perf_ticks24m_to_ns(uint64_t ticks) {
    const uint64_t sec = ticks / UINT64_C(24000000);
    const uint64_t rem = ticks % UINT64_C(24000000);
    return sec * UINT64_C(1000000000) + (rem * UINT64_C(125)) / UINT64_C(3);
}

static inline uint64_t tb376fc_perf_ticks24m_to_us(uint64_t ticks) {
    return ticks / UINT64_C(24);
}

static inline uint64_t tb376fc_perf_ticks19m2_to_ns(uint64_t ticks) {
    const uint64_t sec = ticks / UINT64_C(19200000);
    const uint64_t rem = ticks % UINT64_C(19200000);
    return sec * UINT64_C(1000000000) + (rem * UINT64_C(625)) / UINT64_C(12);
}

static inline uint64_t tb376fc_perf_ticks19m2_to_us(uint64_t ticks) {
    const uint64_t sec = ticks / UINT64_C(19200000);
    const uint64_t rem = ticks % UINT64_C(19200000);
    return sec * UINT64_C(1000000) + (rem * UINT64_C(5)) / UINT64_C(96);
}

static inline uint64_t tb376fc_perf_gpu19m2_to_ticks24m(uint64_t gpuTicks) {
    const uint64_t q = gpuTicks / UINT64_C(4);
    const uint64_t r = gpuTicks % UINT64_C(4);
    return q * UINT64_C(5) + (r * UINT64_C(5)) / UINT64_C(4);
}

static inline uint64_t tb376fc_perf_ticks24m_to_gpu19m2(uint64_t cpuTicks) {
    const uint64_t q = cpuTicks / UINT64_C(5);
    const uint64_t r = cpuTicks % UINT64_C(5);
    return q * UINT64_C(4) + (r * UINT64_C(4)) / UINT64_C(5);
}

static inline uint64_t tb376fc_perf_ticks_to_ns(uint64_t ticks, uint32_t hz) {
    if (hz == 0U) {
        return 0ULL;
    }
    if (hz == TB376FC_PERF_TRACE_TIMEBASE_HZ) {
        return tb376fc_perf_ticks24m_to_ns(ticks);
    }
    if (hz == TB376FC_PERF_TRACE_GPU_CLK_HZ) {
        return tb376fc_perf_ticks19m2_to_ns(ticks);
    }
    {
        const uint64_t h = (uint64_t)hz;
        const uint64_t sec = ticks / h;
        const uint64_t rem = ticks % h;
        return sec * UINT64_C(1000000000) + (rem * UINT64_C(1000000000)) / h;
    }
}

static inline uint64_t tb376fc_perf_ticks_to_us(uint64_t ticks, uint32_t hz) {
    if (hz == 0U) {
        return 0ULL;
    }
    if (hz == TB376FC_PERF_TRACE_TIMEBASE_HZ) {
        return tb376fc_perf_ticks24m_to_us(ticks);
    }
    if (hz == TB376FC_PERF_TRACE_GPU_CLK_HZ) {
        return tb376fc_perf_ticks19m2_to_us(ticks);
    }
    {
        const uint64_t h = (uint64_t)hz;
        const uint64_t sec = ticks / h;
        const uint64_t rem = ticks % h;
        return sec * UINT64_C(1000000) + (rem * UINT64_C(1000000)) / h;
    }
}

/* RenderPass stats packing helpers (type = TB376FC_PERF_EVT_RENDER_PASS_STATS) */
static inline uint32_t tb376fc_perf_pack_rp_dims(uint16_t width, uint16_t height) {
    return ((uint32_t)width << 16U) | (uint32_t)height;
}

static inline uint64_t tb376fc_perf_pack_rp_aux(
    uint16_t drawCalls,
    uint16_t tileCount,
    uint32_t gmemBytes) {
    return (uint64_t)drawCalls |
           ((uint64_t)tileCount << 16U) |
           ((uint64_t)gmemBytes << 32U);
}

/* Thermal sample packing helpers (type = TB376FC_PERF_EVT_THERMAL_SAMPLE) */
static inline uint32_t tb376fc_perf_pack_thermal_arg0(
    uint16_t cpuDeciC,
    uint16_t gpuDeciC) {
    return ((uint32_t)cpuDeciC << 16U) | (uint32_t)gpuDeciC;
}

static inline uint32_t tb376fc_perf_pack_thermal_arg1(
    uint16_t peakDeciC,
    uint8_t capMask,
    uint8_t gpuOpp) {
    return ((uint32_t)peakDeciC << 16U) |
           ((uint32_t)capMask << 8U) |
           (uint32_t)gpuOpp;
}

static inline uint64_t tb376fc_perf_pack_thermal_aux(
    uint16_t battDeciC,
    uint16_t epssTier) {
    return ((uint64_t)battDeciC << 16U) | (uint64_t)epssTier;
}

/* Metal CB <-> KMD fence bind packing helper (type = TB376FC_PERF_EVT_METAL_CB_FENCE_BIND) */
static inline uint64_t tb376fc_perf_pack_cb_fence_bind_aux(
    uint32_t vkCmdBufCount,
    uint16_t cbIndexInSubmit,
    uint16_t uniqueCbCountInSubmit) {
    return (uint64_t)vkCmdBufCount |
           ((uint64_t)cbIndexInSubmit << 32U) |
           ((uint64_t)uniqueCbCountInSubmit << 48U);
}

/* Shader/RT metadata packing helpers (type = TB376FC_PERF_EVT_SHADER_META) */
static inline uint32_t tb376fc_perf_pack_shader_meta_arg0(
    uint16_t sig12,
    uint16_t fsInstrs,
    uint8_t fsTexCat5) {
    const uint32_t instrClamped = (fsInstrs > 4095U) ? 4095U : (uint32_t)fsInstrs;
    return (uint32_t)(sig12 & UINT16_C(0x0FFF)) |
           (instrClamped << 12U) |
           ((uint32_t)fsTexCat5 << 24U);
}

static inline uint32_t tb376fc_perf_pack_shader_meta_arg1(
    uint8_t fsMaxReg,
    uint8_t fsMaxHalfReg,
    uint8_t fsMaxWaves,
    uint8_t colorFmt8) {
    return (uint32_t)fsMaxReg |
           ((uint32_t)fsMaxHalfReg << 8U) |
           ((uint32_t)fsMaxWaves << 16U) |
           ((uint32_t)colorFmt8 << 24U);
}

static inline uint64_t tb376fc_perf_pack_shader_meta_aux(
    uint16_t fsSstall,
    uint16_t fsSystall,
    uint16_t pvtmemBytes,
    uint8_t numSamp,
    uint16_t blake3Hash16) {
    const uint64_t sstallClamped = (fsSstall > 4095U) ? UINT64_C(4095) : (uint64_t)fsSstall;
    const uint64_t systallClamped = (fsSystall > 4095U) ? UINT64_C(4095) : (uint64_t)fsSystall;
    return sstallClamped |
           (systallClamped << 12U) |
           ((uint64_t)pvtmemBytes << 24U) |
           ((uint64_t)numSamp << 40U) |
           ((uint64_t)blake3Hash16 << 48U);
}

/* KMD 0x7104 status & capture-generation packing helpers */
static inline uint32_t tb376fc_perf_pack_kmd_status(uint32_t mode, uint32_t captureGen) {
    if (mode != TB376FC_PERF_MODE_FULL) {
        return UINT32_C(0);
    }
    return TB376FC_PERF_STATUS_FULL_BIT |
           ((captureGen & TB376FC_PERF_STATUS_GEN_MASK) << TB376FC_PERF_STATUS_GEN_SHIFT);
}

static inline uint32_t tb376fc_perf_status_is_full(uint32_t status) {
    return ((status & TB376FC_PERF_STATUS_FULL_BIT) != UINT32_C(0)) ? UINT32_C(1) : UINT32_C(0);
}

static inline uint32_t tb376fc_perf_status_capture_gen(uint32_t status) {
    return (status >> TB376FC_PERF_STATUS_GEN_SHIFT) & TB376FC_PERF_STATUS_GEN_MASK;
}

/* Phase sub-marker aux packing/unpacking helpers (arg1 == TB376FC_PERF_SCENARIO_PHASE) */
static inline uint64_t tb376fc_perf_pack_phase_aux(
    uint8_t phaseId,
    uint8_t substep,
    uint16_t repIndex,
    uint16_t profileId,
    uint16_t flags) {
    return (uint64_t)phaseId |
           ((uint64_t)substep << 8U) |
           ((uint64_t)repIndex << 16U) |
           ((uint64_t)profileId << 32U) |
           ((uint64_t)flags << 48U);
}

static inline uint8_t tb376fc_perf_phase_unpack_id(uint64_t aux) {
    return (uint8_t)(aux & UINT64_C(0xFF));
}

static inline uint8_t tb376fc_perf_phase_unpack_substep(uint64_t aux) {
    return (uint8_t)((aux >> 8U) & UINT64_C(0xFF));
}

static inline uint16_t tb376fc_perf_phase_unpack_rep(uint64_t aux) {
    return (uint16_t)((aux >> 16U) & UINT64_C(0xFFFF));
}

static inline uint16_t tb376fc_perf_phase_unpack_profile(uint64_t aux) {
    return (uint16_t)((aux >> 32U) & UINT64_C(0xFFFF));
}

static inline uint16_t tb376fc_perf_phase_unpack_flags(uint64_t aux) {
    return (uint16_t)((aux >> 48U) & UINT64_C(0xFFFF));
}

/* ============================================================================
 * 5b. USB DebugLog 0x8E / 0x8F Wire Framing Helpers (Pure C11, 0 Heap)
 * ============================================================================ */
typedef struct Tb376fcPerfPullCursor {
    uint32_t active;
    uint32_t offset;
    uint32_t total_bytes;
    uint32_t chunks_emitted;
} Tb376fcPerfPullCursor;

typedef uint32_t (*Tb376fcPerfReadChunkFn)(uint32_t byteOffset, uint8_t *dst, uint32_t cap);

static inline uint32_t tb376fc_perf_ctrl_parse_cmd(
    const uint8_t *payload,
    uint16_t payload_len) {
    if (!payload || payload_len != 4U) {
        return TB376FC_PERF_CTRL_INVALID;
    }
    if (payload[0] != (uint8_t)'P' || payload[1] != (uint8_t)'R' || payload[2] != (uint8_t)'F') {
        return TB376FC_PERF_CTRL_INVALID;
    }
    if (payload[3] == (uint8_t)'0') {
        return TB376FC_PERF_CTRL_HEADER;
    }
    if (payload[3] == (uint8_t)'R') {
        return TB376FC_PERF_CTRL_RESET;
    }
    if (payload[3] == (uint8_t)'E') {
        return TB376FC_PERF_CTRL_ENABLE;
    }
    if (payload[3] == (uint8_t)'D') {
        return TB376FC_PERF_CTRL_DISABLE;
    }
    if (payload[3] == (uint8_t)'L') {
        return TB376FC_PERF_CTRL_ENABLE_LEAN;
    }
    return TB376FC_PERF_CTRL_INVALID;
}

static inline int tb376fc_perf_pull_parse_req(
    const uint8_t *payload,
    uint16_t payload_len,
    uint32_t *out_start_offset) {
    if (!payload || (payload_len != 4U && payload_len != 8U)) {
        return 0;
    }
    if (payload[0] != (uint8_t)'P' || payload[1] != (uint8_t)'R' ||
        payload[2] != (uint8_t)'F' || payload[3] != (uint8_t)'P') {
        return 0;
    }
    if (out_start_offset) {
        *out_start_offset = (payload_len == 8U) ? tb376fc_perf_get_le32(payload + 4U) : 0U;
    }
    return 1;
}

static inline void tb376fc_perf_pull_encode_reply(
    int ok,
    uint32_t total_bytes,
    uint8_t out_reply[8],
    uint8_t *out_is_error) {
    if (!out_reply) {
        return;
    }
    if (ok != 0 && total_bytes >= TB376FC_PERF_TRACE_HEADER_BYTES &&
        total_bytes <= TB376FC_PERF_TRACE_MAX_TOTAL_BYTES) {
        out_reply[0] = (uint8_t)'O';
        out_reply[1] = (uint8_t)'K';
        out_reply[2] = (uint8_t)'P';
        out_reply[3] = (uint8_t)'P';
        tb376fc_perf_put_le32(out_reply + 4U, total_bytes);
        if (out_is_error) *out_is_error = 0U;
    } else {
        out_reply[0] = (uint8_t)'N';
        out_reply[1] = (uint8_t)'O';
        out_reply[2] = (uint8_t)'P';
        out_reply[3] = (uint8_t)'P';
        tb376fc_perf_put_le32(out_reply + 4U, total_bytes);
        if (out_is_error) *out_is_error = 1U;
    }
}

static inline void tb376fc_perf_pull_begin(
    Tb376fcPerfPullCursor *cur,
    uint32_t start_offset,
    uint32_t total_bytes) {
    if (!cur) {
        return;
    }
    cur->chunks_emitted = 0U;
    if (total_bytes >= TB376FC_PERF_TRACE_HEADER_BYTES &&
        total_bytes <= TB376FC_PERF_TRACE_MAX_TOTAL_BYTES &&
        start_offset < total_bytes) {
        cur->offset = start_offset;
        cur->total_bytes = total_bytes;
        cur->active = 1U;
    } else {
        cur->offset = 0U;
        cur->total_bytes = 0U;
        cur->active = 0U;
    }
}

static inline int tb376fc_perf_pull_next_chunk(
    Tb376fcPerfPullCursor *cur,
    Tb376fcPerfReadChunkFn read_fn,
    uint32_t usbdbg_hdr_bytes,
    uint32_t tx_avail_payload_bytes,
    uint8_t *out_chunk,
    uint32_t out_chunk_cap,
    uint32_t *out_payload_len,
    uint8_t *out_flags) {
    uint32_t max_take = TB376FC_USBDBG_PERF_PULL_MAX_DATA;
    uint32_t rem = 0U;
    uint32_t take = 0U;
    uint32_t got = 0U;
    int is_last = 0;

    if (out_payload_len) *out_payload_len = 0U;
    if (out_flags) *out_flags = 0U;
    if (!cur || !read_fn || !out_chunk || out_chunk_cap < 5U || tx_avail_payload_bytes < 5U) {
        return 0;
    }
    if (cur->active == 0U || cur->offset >= cur->total_bytes ||
        cur->total_bytes > TB376FC_PERF_TRACE_MAX_TOTAL_BYTES) {
        cur->active = 0U;
        return 0;
    }
    if (out_chunk_cap - 4U < max_take) {
        max_take = out_chunk_cap - 4U;
    }
    if (tx_avail_payload_bytes - 4U < max_take) {
        max_take = tx_avail_payload_bytes - 4U;
    }
    rem = cur->total_bytes - cur->offset;
    take = (rem > max_take) ? max_take : rem;

    /* Never emit an exact 512-byte USB2 HS MPS multiple (avoids ZLP ambiguity). */
    if (((usbdbg_hdr_bytes + 4U + take) & 511U) == 0U && take > 1U) {
        take -= 1U;
    }

    got = read_fn(cur->offset, out_chunk + 4U, take);
    if (got == 0U) {
        cur->active = 0U;
        return 0;
    }
    if (((usbdbg_hdr_bytes + 4U + got) & 511U) == 0U && got > 1U) {
        got -= 1U;
    }

    tb376fc_perf_put_le32(out_chunk, cur->offset);
    cur->offset += got;
    cur->chunks_emitted++;
    is_last = (cur->offset >= cur->total_bytes) ? 1 : 0;
    if (is_last) {
        cur->active = 0U;
    }
    if (out_payload_len) *out_payload_len = 4U + got;
    if (out_flags) *out_flags = is_last ? TB376FC_USBDBG_PERF_PULL_FLAG_LAST : 0U;
    return 1;
}

/* ============================================================================
 * 6. Runtime Kernel / Host Ring API
 * ============================================================================ */
typedef uint64_t (*Tb376fcPerfTimestampFn)(void *ctx);

/* Boot-arg initializer: parses tb376fc-perf-trace=1 and lazily allocates ring. */
void tb376fc_perf_init_boot(void);

/* Fast relaxed atomic check (0 = disabled, 1 = enabled). */
uint32_t tb376fc_perf_is_enabled(void);

/* Enable (allocates 8 MiB ring lazily on first enable) or disable tracing.
 * Disabling preserves already-captured events for tear-free USB pull. */
int tb376fc_perf_set_enabled(uint32_t enable);

/* Reset/clear ring counters and active pull snapshot (does not free ring). */
void tb376fc_perf_reset(void);

/* Lock-free fast-path disabled check; spin-safe bounded-CAS ring emit. */
void tb376fc_perf_emit(
    uint16_t type,
    uint32_t pid,
    uint16_t cpuFlags,
    uint32_t arg0,
    uint32_t arg1,
    uint64_t aux);

/* Emit with caller-supplied monotonic 24 MHz timestamp. */
void tb376fc_perf_emit_at(
    uint64_t tsTicks,
    uint16_t type,
    uint32_t pid,
    uint16_t cpuFlags,
    uint32_t arg0,
    uint32_t arg1,
    uint64_t aux);

/* Cross-subsystem camelCase hook aliases (strong exports overriding weak driver stubs). */
void tb376fcPerfTraceRecord(
    uint16_t type,
    uint32_t pid,
    uint16_t cpuFlags,
    uint32_t arg0,
    uint32_t arg1,
    uint64_t aux);

void tb376fcPerfTraceRecordAt(
    uint64_t tsTicks,
    uint16_t type,
    uint32_t pid,
    uint16_t cpuFlags,
    uint32_t arg0,
    uint32_t arg1,
    uint64_t aux);

uint32_t tb376fcPerfTraceEnabled(void);
uint32_t tb376fcPerfTraceKmdStatus(void);

/* Snapshot current 64-byte trace header (valid even when disabled/unallocated). */
int tb376fc_perf_snapshot_header(Tb376fcPerfHeader *outHdr);

/* Prepare/pin a consistent snapshot for USB streaming pull from startOffset.
 * Returns TB376FC_PERF_OK and writes total serialized byte length to outTotalBytes. */
int tb376fc_perf_pull_prepare(uint32_t startOffset, uint32_t *outTotalBytes);

/* Total serialized byte length (64 + count * 32) of the current pull snapshot. */
uint32_t tb376fc_perf_snapshot_total_bytes(void);

/* Read a chunk of [Tb376fcPerfHeader][Tb376fcPerfEvent...] at arbitrary byteOffset.
 * Calling with byteOffset == 0 refreshes the snapshot cursor unless pinned by
 * tb376fc_perf_pull_prepare(0, ...), guaranteeing consistent header + payload. */
uint32_t tb376fc_perf_read_chunk(uint32_t byteOffset, uint8_t *dst, uint32_t cap);

#if defined(TB376FC_PERF_HOST_TEST) && TB376FC_PERF_HOST_TEST
/* Host-test only hooks for deterministic timestamps and clean leak-free teardown. */
void tb376fc_perf_set_timestamp_hook(Tb376fcPerfTimestampFn fn, void *ctx);
void tb376fc_perf_host_shutdown(void);
#endif

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* TB376FC_PERF_TRACE_H */
