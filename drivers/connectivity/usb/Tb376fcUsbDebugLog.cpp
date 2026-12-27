// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735 / TUNAP)
// Live USB Debuglog over SM8735 DWC3.1 Interface 1 Bulk EP 0x02 (OUT) / 0x82 (IN)
#include "Tb376fcUsbDebugLog.h"
#include "Tb376fcAudioTap.h"
#include "Tb376fcPerfTrace.h"
#include "Tb376fcStandbyTier1.h"
#include "Tb376fcStandbyAudioPower.h"

#if !defined(TB376FC_USB_HOST_TEST) || !TB376FC_USB_HOST_TEST
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <kern/task.h>
#include <pexpert/pexpert.h>
#endif

// ============================================================================
// Exported Diagnostic Telemetry Globals (No C++ Global Constructors)
// ============================================================================
extern "C" {
volatile uint32_t tb376fc_usb_dbg_mode = 0u;
volatile int tb376fc_usb_dbg_status = TB376FC_USBDBG_ERR_DISABLED;
volatile uint64_t tb376fc_usb_dbg_tx_frames = 0ull;
volatile uint64_t tb376fc_usb_dbg_rx_cmds = 0ull;
volatile uint64_t tb376fc_usb_dbg_ring_written = 0ull;
volatile uint64_t tb376fc_usb_dbg_ring_dropped = 0ull;
volatile uint32_t tb376fc_usb_dbg_smmu_faults = 0u;
volatile uint32_t tb376fc_usb_reboot_req = 0u;
volatile uint32_t tb376fc_usb_swipe_req = 0u;
volatile uint32_t tb376fc_usb_swipe_done = 0u;
volatile uint32_t tb376fc_usb_pwrkey_req = 0u;
extern uint8_t * volatile tb376fc_cache_buf __attribute__((weak_import));
extern volatile uint32_t tb376fc_cache_ready __attribute__((weak_import));
extern volatile uint32_t tb376fc_cache_arm __attribute__((weak_import));
extern volatile uint32_t tb376fc_cache_pull_busy __attribute__((weak_import));
/* Weak stub for 24 KiB standby telemetry ring pull (strongly overridden by
 * Tb376fcSmartBattery when linked; guarantees clean standalone archive links). */
__attribute__((weak)) uint32_t tb376fc_pwr_ring_pull(uint8_t *outBuf, uint32_t outCap) {
    (void)outBuf;
    (void)outCap;
    return 0u;
}
/* Weak stub for unified OTG + DP Alt-Mode 6 KiB diagnostic ring pull (strongly
 * overridden by Tb376fcUsbOtg when linked; keeps standalone archive links clean). */
__attribute__((weak)) uint32_t tb376fc_otg_ring_pull(uint8_t *outBuf, uint32_t outCap) {
    (void)outBuf;
    (void)outCap;
    return 0u;
}
/* Weak stub for Audio 5s PCM + 256-period startup tap pull (strongly overridden by
 * Tb376fcAudio when linked; keeps standalone archive links clean). */
__attribute__((weak)) uint32_t tb376fc_audio_tap_pull(uint8_t *outBuf, uint32_t outCap) {
    (void)outBuf;
    (void)outCap;
    return 0u;
}
/* Weak stub for direct GPU autoloop 0 Hz wake on USB CMD_REBOOT (strongly overridden by
 * Tb376fcAdreno825Service when linked; keeps standalone USB archive & host links clean). */
__attribute__((weak)) void tb376fc_a825_wake_autoloop(void) {}
/* Weak stub for touch poll 0 Hz S2Idle wake on USB CMD_SWIPE (strongly overridden by
 * Tb376fcNovatekTouch when linked; keeps standalone USB archive & host links clean). */
__attribute__((weak)) void tb376fc_touch_wake_poll(void) {}
/* Weak stub for E2E 128-entry CRC-32 ring pull (strongly overridden by
 * boot-exec-opt/overlays/kern_exec.o when linked; keeps standalone archive links clean). */
__attribute__((weak)) uint32_t tb376fc_e2e_ring_pull(uint8_t *outBuf, uint32_t outCap) {
    (void)outBuf;
    (void)outCap;
    return 0u;
}
/* Weak stubs for PRF1 end-to-end performance trace ring (strongly overridden by
 * drivers/common/Tb376fcPerfTrace.c when linked; keeps standalone archive links clean). */
__attribute__((weak)) int tb376fc_perf_set_enabled(uint32_t enable) {
    (void)enable;
    return TB376FC_PERF_ERR_UNSUPPORTED;
}
__attribute__((weak)) void tb376fc_perf_reset(void) {}
__attribute__((weak)) int tb376fc_perf_snapshot_header(Tb376fcPerfHeader *outHdr) {
    if (!outHdr) {
        return TB376FC_PERF_ERR_ARG;
    }
    tb376fc_perf_init_empty_header(outHdr);
    return TB376FC_PERF_OK;
}
__attribute__((weak)) int tb376fc_perf_pull_prepare(uint32_t startOffset, uint32_t *outTotalBytes) {
    if (!outTotalBytes) {
        return TB376FC_PERF_ERR_ARG;
    }
    *outTotalBytes = TB376FC_PERF_TRACE_HEADER_BYTES;
    return (startOffset < TB376FC_PERF_TRACE_HEADER_BYTES)
        ? TB376FC_PERF_OK
        : TB376FC_PERF_ERR_ARG;
}
__attribute__((weak)) uint32_t tb376fc_perf_read_chunk(uint32_t byteOffset, uint8_t *dst, uint32_t cap) {
    if (!dst || cap == 0u || byteOffset >= TB376FC_PERF_TRACE_HEADER_BYTES) {
        return 0u;
    }
    Tb376fcPerfHeader hdr;
    uint8_t wire[TB376FC_PERF_TRACE_HEADER_BYTES];
    tb376fc_perf_init_empty_header(&hdr);
    tb376fc_perf_encode_header(&hdr, wire);
    const uint32_t avail = TB376FC_PERF_TRACE_HEADER_BYTES - byteOffset;
    const uint32_t take = (cap < avail) ? cap : avail;
    for (uint32_t i = 0u; i < take; ++i) {
        dst[i] = wire[byteOffset + i];
    }
    return take;
}
}
static uint32_t gUsbCachePullActive = 0u;
static uint32_t gUsbCachePullOff = 0u;
static uint32_t gUsbCachePullTotal = 0u;
static uint8_t *gUsbCachePullBuf = nullptr;
static uint8_t gUsbCacheChunkBuf[3544];
static constexpr uint32_t kUsbPwrChunkBufBytes = 3544u;
static Tb376fcPwrRingPullCursor gUsbPwrPullCur = { 0u, 0u, 0u, 0u };
static uint8_t *gUsbPwrRingBuf = nullptr;
static uint8_t *gUsbPwrChunkBuf = nullptr;
static Tb376fcOtgRingPullCursor gUsbOtgPullCur = { 0u, 0u, 0u, 0u };
static uint8_t *gUsbOtgRingBuf = nullptr;
static Tb376fcAudioTapPullCursor gUsbAudPullCur = { 0u, 0u, 0u, 0u };
static uint8_t *gUsbAudTapBuf = nullptr;
struct Tb376fcUsbE2ePullCtx {
    Tb376fcE2eRingPullCursor cur;
    uint8_t buf[TB376FC_E2E_RING_PULL_BUF_CAP];
};
static Tb376fcUsbE2ePullCtx *gUsbE2ePull = nullptr;
struct Tb376fcUsbPerfPullCtx {
    Tb376fcPerfPullCursor cur;
};
static Tb376fcUsbPerfPullCtx *gUsbPerfPull = nullptr;

static void resetCachePullState(void) {
    gUsbCachePullActive = 0u;
    gUsbCachePullOff = 0u;
    gUsbCachePullTotal = 0u;
    gUsbCachePullBuf = nullptr;
    gUsbPwrPullCur.active = 0u;
    gUsbOtgPullCur.active = 0u;
    gUsbAudPullCur.active = 0u;
    if (gUsbE2ePull != nullptr) {
        gUsbE2ePull->cur.active = 0u;
    }
    if (gUsbPerfPull != nullptr) {
        gUsbPerfPull->cur.active = 0u;
    }
    if (&tb376fc_cache_pull_busy != nullptr) {
        __atomic_store_n(&tb376fc_cache_pull_busy, 0u, __ATOMIC_RELEASE);
    }
}
extern "C" {
}

namespace {

static inline void zeroBytes(void *dst, size_t n) {
    uint8_t *p = static_cast<uint8_t *>(dst);
    for (size_t i = 0u; i < n; ++i) {
        p[i] = 0u;
    }
}

static inline void copyBytes(void *dst, const void *src, size_t n) {
    uint8_t *d = static_cast<uint8_t *>(dst);
    const uint8_t *s = static_cast<const uint8_t *>(src);
    for (size_t i = 0u; i < n; ++i) {
        d[i] = s[i];
    }
}

/* Lazy heap allocation for CMD_PWR_RING_PULL (0x89) staging buffers so
 * Tb376fcUsbNetDbg adds <= 32 B to prelink __DATA (vs ~28 KiB static BSS). */
static bool ensureUsbPwrPullBufs(void) {
#if !defined(TB376FC_USB_HOST_TEST) || !TB376FC_USB_HOST_TEST
    if (gUsbPwrRingBuf == nullptr) {
        uint8_t *buf = static_cast<uint8_t *>(IOMallocData(TB376FC_PWR_RING_PULL_BUF_CAP));
        if (buf == nullptr) {
            return false;
        }
        zeroBytes(buf, TB376FC_PWR_RING_PULL_BUF_CAP);
        gUsbPwrRingBuf = buf;
    }
    if (gUsbPwrChunkBuf == nullptr) {
        uint8_t *buf = static_cast<uint8_t *>(IOMallocData(kUsbPwrChunkBufBytes));
        if (buf == nullptr) {
            return false;
        }
        zeroBytes(buf, kUsbPwrChunkBufBytes);
        gUsbPwrChunkBuf = buf;
    }
#else
    static uint8_t sHostPwrRingBuf[TB376FC_PWR_RING_PULL_BUF_CAP];
    static uint8_t sHostPwrChunkBuf[kUsbPwrChunkBufBytes];
    if (gUsbPwrRingBuf == nullptr) {
        gUsbPwrRingBuf = sHostPwrRingBuf;
    }
    if (gUsbPwrChunkBuf == nullptr) {
        gUsbPwrChunkBuf = sHostPwrChunkBuf;
    }
#endif
    return (gUsbPwrRingBuf != nullptr) && (gUsbPwrChunkBuf != nullptr);
}

/* Lazy heap allocation for CMD_OTG_RING_PULL (0x8B) staging buffer; shares
 * gUsbPwrChunkBuf so __DATA delta stays <= +64 B total (limit +128 B). */
static bool ensureUsbOtgPullBufs(void) {
#if !defined(TB376FC_USB_HOST_TEST) || !TB376FC_USB_HOST_TEST
    if (gUsbOtgRingBuf == nullptr) {
        uint8_t *buf = static_cast<uint8_t *>(IOMallocData(TB376FC_OTG_RING_PULL_BUF_CAP));
        if (buf == nullptr) {
            return false;
        }
        zeroBytes(buf, TB376FC_OTG_RING_PULL_BUF_CAP);
        gUsbOtgRingBuf = buf;
    }
    if (gUsbPwrChunkBuf == nullptr) {
        uint8_t *buf = static_cast<uint8_t *>(IOMallocData(kUsbPwrChunkBufBytes));
        if (buf == nullptr) {
            return false;
        }
        zeroBytes(buf, kUsbPwrChunkBufBytes);
        gUsbPwrChunkBuf = buf;
    }
#else
    static uint8_t sHostOtgRingBuf[TB376FC_OTG_RING_PULL_BUF_CAP];
    static uint8_t sHostOtgChunkBuf[kUsbPwrChunkBufBytes];
    if (gUsbOtgRingBuf == nullptr) {
        gUsbOtgRingBuf = sHostOtgRingBuf;
    }
    if (gUsbPwrChunkBuf == nullptr) {
        gUsbPwrChunkBuf = sHostOtgChunkBuf;
    }
#endif
    return (gUsbOtgRingBuf != nullptr) && (gUsbPwrChunkBuf != nullptr);
}

/* Lazy heap allocation for CMD_AUDIO_TAP_PULL (0x8C) 82 KiB staging buffer; shares
 * gUsbPwrChunkBuf so __DATA delta stays <= +88 B total (limit +128 B). */
static bool ensureUsbAudPullBufs(void) {
#if !defined(TB376FC_USB_HOST_TEST) || !TB376FC_USB_HOST_TEST
    if (gUsbAudTapBuf == nullptr) {
        uint8_t *buf = static_cast<uint8_t *>(IOMallocData(TB376FC_AUDIO_TAP_PULL_BUF_CAP));
        if (buf == nullptr) {
            return false;
        }
        zeroBytes(buf, TB376FC_AUDIO_TAP_PULL_BUF_CAP);
        gUsbAudTapBuf = buf;
    }
    if (gUsbPwrChunkBuf == nullptr) {
        uint8_t *buf = static_cast<uint8_t *>(IOMallocData(kUsbPwrChunkBufBytes));
        if (buf == nullptr) {
            return false;
        }
        zeroBytes(buf, kUsbPwrChunkBufBytes);
        gUsbPwrChunkBuf = buf;
    }
#else
    static uint8_t sHostAudTapBuf[TB376FC_AUDIO_TAP_PULL_BUF_CAP];
    static uint8_t sHostAudChunkBuf[kUsbPwrChunkBufBytes];
    if (gUsbAudTapBuf == nullptr) {
        gUsbAudTapBuf = sHostAudTapBuf;
    }
    if (gUsbPwrChunkBuf == nullptr) {
        gUsbPwrChunkBuf = sHostAudChunkBuf;
    }
#endif
    return (gUsbAudTapBuf != nullptr) && (gUsbPwrChunkBuf != nullptr);
}

/* Lazy heap allocation for CMD_E2E_RING_PULL (0x8D) cursor + 23 KiB staging buffer;
 * packs cursor inside heap ctx and shares gUsbPwrChunkBuf so __DATA delta is +8 B (96 B <= 128 B). */
static bool ensureUsbE2ePullBufs(void) {
#if !defined(TB376FC_USB_HOST_TEST) || !TB376FC_USB_HOST_TEST
    if (gUsbE2ePull == nullptr) {
        Tb376fcUsbE2ePullCtx *ctx = static_cast<Tb376fcUsbE2ePullCtx *>(IOMallocData(sizeof(Tb376fcUsbE2ePullCtx)));
        if (ctx == nullptr) {
            return false;
        }
        zeroBytes(ctx, sizeof(Tb376fcUsbE2ePullCtx));
        gUsbE2ePull = ctx;
    }
    if (gUsbPwrChunkBuf == nullptr) {
        uint8_t *buf = static_cast<uint8_t *>(IOMallocData(kUsbPwrChunkBufBytes));
        if (buf == nullptr) {
            return false;
        }
        zeroBytes(buf, kUsbPwrChunkBufBytes);
        gUsbPwrChunkBuf = buf;
    }
#else
    static Tb376fcUsbE2ePullCtx sHostE2ePull;
    static uint8_t sHostE2eChunkBuf[kUsbPwrChunkBufBytes];
    if (gUsbE2ePull == nullptr) {
        gUsbE2ePull = &sHostE2ePull;
    }
    if (gUsbPwrChunkBuf == nullptr) {
        gUsbPwrChunkBuf = sHostE2eChunkBuf;
    }
#endif
    return (gUsbE2ePull != nullptr) && (gUsbPwrChunkBuf != nullptr);
}

/* Lazy heap allocation for CMD_PERF_PULL (0x8F) cursor; packs cursor inside
 * heap ctx and shares gUsbPwrChunkBuf so __DATA delta is +8 B (104 B <= 128 B). */
static bool ensureUsbPerfPullBufs(void) {
#if !defined(TB376FC_USB_HOST_TEST) || !TB376FC_USB_HOST_TEST
    if (gUsbPerfPull == nullptr) {
        Tb376fcUsbPerfPullCtx *ctx = static_cast<Tb376fcUsbPerfPullCtx *>(IOMallocData(sizeof(Tb376fcUsbPerfPullCtx)));
        if (ctx == nullptr) {
            return false;
        }
        zeroBytes(ctx, sizeof(Tb376fcUsbPerfPullCtx));
        gUsbPerfPull = ctx;
    }
    if (gUsbPwrChunkBuf == nullptr) {
        uint8_t *buf = static_cast<uint8_t *>(IOMallocData(kUsbPwrChunkBufBytes));
        if (buf == nullptr) {
            return false;
        }
        zeroBytes(buf, kUsbPwrChunkBufBytes);
        gUsbPwrChunkBuf = buf;
    }
#else
    static Tb376fcUsbPerfPullCtx sHostPerfPull;
    static uint8_t sHostPerfChunkBuf[kUsbPwrChunkBufBytes];
    if (gUsbPerfPull == nullptr) {
        gUsbPerfPull = &sHostPerfPull;
    }
    if (gUsbPwrChunkBuf == nullptr) {
        gUsbPwrChunkBuf = sHostPerfChunkBuf;
    }
#endif
    return (gUsbPerfPull != nullptr) && (gUsbPwrChunkBuf != nullptr);
}

static inline void writeLe16(uint8_t *p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xffu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xffu);
}

static inline void writeLe32(uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xffu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xffu);
    p[2] = static_cast<uint8_t>((v >> 16) & 0xffu);
    p[3] = static_cast<uint8_t>((v >> 24) & 0xffu);
}

static inline void writeLe64(uint8_t *p, uint64_t v) {
    writeLe32(p, static_cast<uint32_t>(v & 0xffffffffull));
    writeLe32(p + 4, static_cast<uint32_t>((v >> 32) & 0xffffffffull));
}

static inline uint16_t readLe16(const uint8_t *p) {
    return static_cast<uint16_t>(
        static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8));
}

static inline uint32_t readLe32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

static inline uint64_t readLe64(const uint8_t *p) {
    return static_cast<uint64_t>(readLe32(p)) |
           (static_cast<uint64_t>(readLe32(p + 4)) << 32);
}

static inline bool rangesOverlap(uint64_t aBegin, uint64_t aLen, uint64_t bBegin, uint64_t bEnd) {
    if (aLen == 0ull || aLen - 1ull > UINT64_MAX - aBegin) {
        return true;
    }
    const uint64_t aEnd = aBegin + aLen;
    return (aBegin < bEnd) && (aEnd > bBegin);
}

static inline bool isPowerOfTwoU32(uint32_t v) {
    return v != 0u && (v & (v - 1u)) == 0u;
}

static inline bool isEngineSmmuFaulted(const Tb376fcDwc3Engine *engine) {
    if (!engine) {
        return true;
    }
    if (engine->faulted) {
        return true;
    }
    if (engine->lastSgfsr != 0u ||
        (engine->lastCbFsr & TB376FC_USBDBG_SMMU_CB_FSR_FAULT_MASK) != 0u) {
        return true;
    }
    return false;
}

static uint64_t getNowTicks(const Tb376fcUsbDbgSession *session) {
    if (session && session->getTimestamp) {
        return session->getTimestamp(session->timestampCtx);
    }
    return 0ull;
}

static void queueCmdReply(
    Tb376fcUsbDbgSession *session,
    uint8_t flags,
    const uint8_t *payload,
    uint16_t len) {
    if (!session) {
        return;
    }
    if (len > sizeof(session->pendingReplyBuf)) {
        len = static_cast<uint16_t>(sizeof(session->pendingReplyBuf));
        flags |= TB376FC_USBDBG_FLAG_TRUNCATED;
    }
    session->pendingReplyType = TB376FC_USBDBG_PKT_CMD_REPLY;
    session->pendingReplyFlags = flags;
    session->pendingReplyLen = len;
    if (len > 0u && payload) {
        copyBytes(session->pendingReplyBuf, payload, len);
    }
    session->pendingReplyValid = true;
}

static void handleIncomingCommand(
    Tb376fcUsbDbgSession *session,
    const Tb376fcUsbDbgFrameHeader *hdr,
    const uint8_t *payload) {
    session->rxCmdsProcessed += 1ull;
    switch (hdr->type) {
        case TB376FC_USBDBG_CMD_PING: {
            static const uint8_t kPong[4] = { 'P', 'O', 'N', 'G' };
            if (hdr->payloadLen > 0u && hdr->payloadLen <= 240u && payload) {
                uint8_t reply[244];
                copyBytes(reply, kPong, 4u);
                copyBytes(reply + 4u, payload, hdr->payloadLen);
                queueCmdReply(session, 0u, reply, static_cast<uint16_t>(4u + hdr->payloadLen));
            } else {
                queueCmdReply(session, 0u, kPong, 4u);
            }
            break;
        }
        case TB376FC_USBDBG_CMD_STATUS: {
            uint8_t statusPayload[40];
            zeroBytes(statusPayload, sizeof(statusPayload));
            writeLe64(statusPayload + 0u, __atomic_load_n(&session->ring.totalWritten, __ATOMIC_ACQUIRE));
            writeLe64(statusPayload + 8u, __atomic_load_n(&session->ring.droppedBytes, __ATOMIC_ACQUIRE));
            writeLe64(statusPayload + 16u, session->txFramesSent);
            writeLe64(statusPayload + 24u, session->rxCmdsProcessed);
            writeLe32(statusPayload + 32u, session->smmuFaultCount);
            statusPayload[36] = session->minLogLevel;
            statusPayload[37] = static_cast<uint8_t>(__atomic_load_n(&session->ring.panicFlag, __ATOMIC_ACQUIRE) ? 1u : 0u);
            writeLe16(statusPayload + 38u, static_cast<uint16_t>(tb376fcUsbDbgRingUsed(&session->ring) & 0xffffu));
            queueCmdReply(session, 0u, statusPayload, static_cast<uint16_t>(sizeof(statusPayload)));
            break;
        }
        case TB376FC_USBDBG_CMD_FLUSH: {
            static const uint8_t kOk[2] = { 'O', 'K' };
            session->flushRequested = true;
            queueCmdReply(session, 0u, kOk, 2u);
            break;
        }
        case TB376FC_USBDBG_CMD_SET_LEVEL: {
            if (hdr->payloadLen == 1u && payload && payload[0] <= TB376FC_USBDBG_LVL_DEBUG) {
                session->minLogLevel = payload[0];
                uint8_t ok[3] = { 'O', 'K', payload[0] };
                queueCmdReply(session, 0u, ok, 3u);
            } else {
                static const uint8_t kErr[3] = { 'E', 'R', 'R' };
                queueCmdReply(session, TB376FC_USBDBG_FLAG_REPLY_ERROR, kErr, 3u);
            }
            break;
        }
        case 0x85u: {  // CMD_REBOOT (requires 4-byte magic RBT1)
            if (hdr->payloadLen == 4u && payload &&
                payload[0] == 'R' && payload[1] == 'B' && payload[2] == 'T' && payload[3] == '1') {
                __atomic_store_n(&tb376fc_usb_reboot_req, 1u, __ATOMIC_RELEASE);
                tb376fc_a825_wake_autoloop();
                static const uint8_t kOkRb[4] = { 'O', 'K', 'R', 'B' };
                queueCmdReply(session, 0u, kOkRb, 4u);
            } else {
                static const uint8_t kErr[3] = { 'E', 'R', 'R' };
                queueCmdReply(session, TB376FC_USBDBG_FLAG_REPLY_ERROR, kErr, 3u);
            }
            break;
        }
        case 0x86u: {  // CMD_SWIPE (1-byte profile 1..15)
            if (hdr->payloadLen == 1u && payload &&
                payload[0] >= 1u && payload[0] <= TB376FC_USBDBG_SWIPE_MAX_PROFILE) {
                __atomic_store_n(&tb376fc_usb_swipe_req, static_cast<uint32_t>(payload[0]), __ATOMIC_RELEASE);
                tb376fc_touch_wake_poll();
                uint8_t okSw[5] = { 'O', 'K', 'S', 'W', payload[0] };
                queueCmdReply(session, 0u, okSw, 5u);
            } else {
                static const uint8_t kErr[3] = { 'E', 'R', 'R' };
                queueCmdReply(session, TB376FC_USBDBG_FLAG_REPLY_ERROR, kErr, 3u);
            }
            break;
        }
        case 0x87u: {  // CMD_CACHE_ARM (magic ARM1)
            if (hdr->payloadLen == 4u && payload &&
                payload[0] == 'A' && payload[1] == 'R' && payload[2] == 'M' && payload[3] == '1') {
                uint32_t rdy = 0u;
                if (&tb376fc_cache_arm != nullptr) {
                    __atomic_store_n(&tb376fc_cache_arm, 1u, __ATOMIC_RELEASE);
                }
                if (&tb376fc_cache_ready != nullptr) {
                    rdy = __atomic_load_n(&tb376fc_cache_ready, __ATOMIC_ACQUIRE);
                }
                uint8_t rep[8] = { 'O', 'K', 'A', 'R', 0, 0, 0, 0 };
                writeLe32(rep + 4u, rdy);
                queueCmdReply(session, 0u, rep, 8u);
            } else {
                static const uint8_t kErr[3] = { 'E', 'R', 'R' };
                queueCmdReply(session, TB376FC_USBDBG_FLAG_REPLY_ERROR, kErr, 3u);
            }
            break;
        }
        case 0x88u: {  // CMD_CACHE_PULL (magic PUL1)
            if (hdr->payloadLen == 4u && payload &&
                payload[0] == 'P' && payload[1] == 'U' && payload[2] == 'L' && payload[3] == '1') {
                // Publish pull_busy BEFORE sampling tb376fc_cache_ready / tb376fc_cache_buf so
                // concurrent producers cannot free or replace the cache buffer mid-capture.
                if (&tb376fc_cache_pull_busy != nullptr) {
                    __atomic_store_n(&tb376fc_cache_pull_busy, 1u, __ATOMIC_SEQ_CST);
                }
                const uint32_t rdy = (&tb376fc_cache_ready != nullptr)
                    ? __atomic_load_n(&tb376fc_cache_ready, __ATOMIC_ACQUIRE) : 0u;
                uint8_t *buf = (&tb376fc_cache_buf != nullptr)
                    ? __atomic_load_n(&tb376fc_cache_buf, __ATOMIC_ACQUIRE) : nullptr;
                if (rdy > 0u && buf != nullptr) {
                    gUsbCachePullBuf = buf;
                    gUsbCachePullOff = 0u;
                    gUsbCachePullTotal = rdy;
                    gUsbCachePullActive = 1u;
                    uint8_t rep[8] = { 'O', 'K', 'P', 'L', 0, 0, 0, 0 };
                    writeLe32(rep + 4u, rdy);
                    queueCmdReply(session, 0u, rep, 8u);
                } else {
                    resetCachePullState();
                    uint8_t rep[8] = { 'N', 'O', 'P', 'L', 0, 0, 0, 0 };
                    queueCmdReply(session, TB376FC_USBDBG_FLAG_REPLY_ERROR, rep, 8u);
                }
            } else {
                static const uint8_t kErr[3] = { 'E', 'R', 'R' };
                queueCmdReply(session, TB376FC_USBDBG_FLAG_REPLY_ERROR, kErr, 3u);
            }
            break;
        }
        case TB376FC_USBDBG_CMD_PWR_RING_PULL: {  // 0x89 CMD_PWR_RING_PULL (magic PWR1)
            if (tb376fc_pwr_ring_pull_is_valid_req(payload, hdr->payloadLen) != 0) {
                const uint32_t got = ensureUsbPwrPullBufs()
                    ? tb376fc_pwr_ring_pull(gUsbPwrRingBuf, TB376FC_PWR_RING_PULL_BUF_CAP)
                    : 0u;
                uint8_t rep[8];
                uint8_t isErr = 0u;
                tb376fc_pwr_ring_pull_encode_reply(got, rep, &isErr);
                if (isErr == 0u) {
                    tb376fc_pwr_ring_pull_begin(&gUsbPwrPullCur, got);
                    queueCmdReply(session, 0u, rep, 8u);
                } else {
                    tb376fc_pwr_ring_pull_begin(&gUsbPwrPullCur, 0u);
                    queueCmdReply(session, TB376FC_USBDBG_FLAG_REPLY_ERROR, rep, 8u);
                }
            } else {
                static const uint8_t kErr[3] = { 'E', 'R', 'R' };
                queueCmdReply(session, TB376FC_USBDBG_FLAG_REPLY_ERROR, kErr, 3u);
            }
            break;
        }
        case TB376FC_USBDBG_CMD_PWRKEY: {  // 0x8A CMD_PWRKEY (4-byte magic "KEY1", reply "OKKY")
            uint8_t rep[4];
            uint16_t repLen = 0u;
            uint8_t isErr = 0u;
            const int valid = tb376fc_pwrkey_is_valid_req(payload, hdr->payloadLen);
            if (valid != 0) {
                __atomic_store_n(&tb376fc_usb_pwrkey_req, 1u, __ATOMIC_RELEASE);
            }
            tb376fc_pwrkey_encode_reply(valid, rep, &repLen, &isErr);
            queueCmdReply(session, isErr ? TB376FC_USBDBG_FLAG_REPLY_ERROR : 0u, rep, repLen);
            break;
        }
        case TB376FC_USBDBG_CMD_OTG_RING_PULL: {  // 0x8B CMD_OTG_RING_PULL (magic "OTGR", reply "OKOG"/"NOOG")
            if (tb376fc_otg_ring_pull_is_valid_req(payload, hdr->payloadLen) != 0) {
                const uint32_t got = ensureUsbOtgPullBufs()
                    ? tb376fc_otg_ring_pull(gUsbOtgRingBuf, TB376FC_OTG_RING_PULL_BUF_CAP)
                    : 0u;
                uint8_t rep[8];
                uint8_t isErr = 0u;
                tb376fc_otg_ring_pull_encode_reply(got, rep, &isErr);
                if (isErr == 0u) {
                    tb376fc_otg_ring_pull_begin(&gUsbOtgPullCur, got);
                    queueCmdReply(session, 0u, rep, 8u);
                } else {
                    tb376fc_otg_ring_pull_begin(&gUsbOtgPullCur, 0u);
                    queueCmdReply(session, TB376FC_USBDBG_FLAG_REPLY_ERROR, rep, 8u);
                }
            } else {
                static const uint8_t kErr[3] = { 'E', 'R', 'R' };
                queueCmdReply(session, TB376FC_USBDBG_FLAG_REPLY_ERROR, kErr, 3u);
            }
            break;
        }
        case TB376FC_USBDBG_CMD_AUDIO_TAP_PULL: {  // 0x8C CMD_AUDIO_TAP_PULL (magic "AUDT", reply "OKAU"/"NOAU")
            if (tb376fc_audio_tap_pull_is_valid_req(payload, hdr->payloadLen) != 0) {
                const uint32_t got = ensureUsbAudPullBufs()
                    ? tb376fc_audio_tap_pull(gUsbAudTapBuf, TB376FC_AUDIO_TAP_PULL_BUF_CAP)
                    : 0u;
                uint8_t rep[8];
                uint8_t isErr = 0u;
                tb376fc_audio_tap_pull_encode_reply(got, rep, &isErr);
                if (isErr == 0u) {
                    tb376fc_audio_tap_pull_begin(&gUsbAudPullCur, got);
                    queueCmdReply(session, 0u, rep, 8u);
                } else {
                    tb376fc_audio_tap_pull_begin(&gUsbAudPullCur, 0u);
                    queueCmdReply(session, TB376FC_USBDBG_FLAG_REPLY_ERROR, rep, 8u);
                }
            } else {
                static const uint8_t kErr[3] = { 'E', 'R', 'R' };
                queueCmdReply(session, TB376FC_USBDBG_FLAG_REPLY_ERROR, kErr, 3u);
            }
            break;
        }
        case TB376FC_USBDBG_CMD_E2E_RING_PULL: {  // 0x8D CMD_E2E_RING_PULL (magic "E2ER", reply "OKE2"/"NOE2")
            if (tb376fc_e2e_ring_pull_is_valid_req(payload, hdr->payloadLen) != 0) {
                const uint32_t got = ensureUsbE2ePullBufs()
                    ? tb376fc_e2e_ring_pull(gUsbE2ePull->buf, TB376FC_E2E_RING_PULL_BUF_CAP)
                    : 0u;
                uint8_t rep[8];
                uint8_t isErr = 0u;
                tb376fc_e2e_ring_pull_encode_reply(got, rep, &isErr);
                if (isErr == 0u && gUsbE2ePull != nullptr) {
                    tb376fc_e2e_ring_pull_begin(&gUsbE2ePull->cur, got);
                    queueCmdReply(session, 0u, rep, 8u);
                } else {
                    if (gUsbE2ePull != nullptr) {
                        tb376fc_e2e_ring_pull_begin(&gUsbE2ePull->cur, 0u);
                    }
                    queueCmdReply(session, TB376FC_USBDBG_FLAG_REPLY_ERROR, rep, 8u);
                }
            } else {
                static const uint8_t kErr[3] = { 'E', 'R', 'R' };
                queueCmdReply(session, TB376FC_USBDBG_FLAG_REPLY_ERROR, kErr, 3u);
            }
            break;
        }
        case TB376FC_USBDBG_CMD_PERF_CTRL: {  // 0x8E CMD_PERF_CTRL (PRF0/PRFR/PRFE/PRFD)
            const uint32_t sub = tb376fc_perf_ctrl_parse_cmd(payload, hdr->payloadLen);
            if (sub == TB376FC_PERF_CTRL_HEADER) {
                Tb376fcPerfHeader perfHdr;
                if (tb376fc_perf_snapshot_header(&perfHdr) == TB376FC_PERF_OK) {
                    uint8_t rep[4u + TB376FC_PERF_TRACE_HEADER_BYTES];
                    rep[0] = 'O'; rep[1] = 'K'; rep[2] = 'P'; rep[3] = '0';
                    tb376fc_perf_encode_header(&perfHdr, rep + 4u);
                    queueCmdReply(session, 0u, rep, static_cast<uint16_t>(sizeof(rep)));
                } else {
                    static const uint8_t kNoP0[4] = { 'N', 'O', 'P', '0' };
                    queueCmdReply(session, TB376FC_USBDBG_FLAG_REPLY_ERROR, kNoP0, 4u);
                }
            } else if (sub == TB376FC_PERF_CTRL_RESET) {
                if (gUsbPerfPull != nullptr) {
                    gUsbPerfPull->cur.active = 0u;
                }
                tb376fc_perf_reset();
                Tb376fcPerfHeader perfHdr;
                if (tb376fc_perf_snapshot_header(&perfHdr) != TB376FC_PERF_OK) {
                    tb376fc_perf_init_empty_header(&perfHdr);
                }
                uint8_t rep[4u + TB376FC_PERF_TRACE_HEADER_BYTES];
                rep[0] = 'O'; rep[1] = 'K'; rep[2] = 'P'; rep[3] = 'R';
                tb376fc_perf_encode_header(&perfHdr, rep + 4u);
                queueCmdReply(session, 0u, rep, static_cast<uint16_t>(sizeof(rep)));
            } else if (sub == TB376FC_PERF_CTRL_ENABLE) {
                const int rc = tb376fc_perf_set_enabled(1u);
                if (rc == TB376FC_PERF_OK) {
                    Tb376fcPerfHeader perfHdr;
                    if (tb376fc_perf_snapshot_header(&perfHdr) != TB376FC_PERF_OK) {
                        tb376fc_perf_init_empty_header(&perfHdr);
                    }
                    uint8_t rep[4u + TB376FC_PERF_TRACE_HEADER_BYTES];
                    rep[0] = 'O'; rep[1] = 'K'; rep[2] = 'P'; rep[3] = 'E';
                    tb376fc_perf_encode_header(&perfHdr, rep + 4u);
                    queueCmdReply(session, 0u, rep, static_cast<uint16_t>(sizeof(rep)));
                } else {
                    uint8_t rep[8] = { 'N', 'O', 'P', 'E', 0u, 0u, 0u, 0u };
                    writeLe32(rep + 4u, static_cast<uint32_t>(rc));
                    queueCmdReply(session, TB376FC_USBDBG_FLAG_REPLY_ERROR, rep, 8u);
                }
            } else if (sub == TB376FC_PERF_CTRL_ENABLE_LEAN) {
                const int rc = tb376fc_perf_set_enabled(TB376FC_PERF_MODE_LEAN);
                if (rc == TB376FC_PERF_OK) {
                    Tb376fcPerfHeader perfHdr;
                    if (tb376fc_perf_snapshot_header(&perfHdr) != TB376FC_PERF_OK) {
                        tb376fc_perf_init_empty_header(&perfHdr);
                    }
                    uint8_t rep[4u + TB376FC_PERF_TRACE_HEADER_BYTES];
                    rep[0] = 'O'; rep[1] = 'K'; rep[2] = 'P'; rep[3] = 'L';
                    tb376fc_perf_encode_header(&perfHdr, rep + 4u);
                    queueCmdReply(session, 0u, rep, static_cast<uint16_t>(sizeof(rep)));
                } else {
                    uint8_t rep[8] = { 'N', 'O', 'P', 'L', 0u, 0u, 0u, 0u };
                    writeLe32(rep + 4u, static_cast<uint32_t>(rc));
                    queueCmdReply(session, TB376FC_USBDBG_FLAG_REPLY_ERROR, rep, 8u);
                }
            } else if (sub == TB376FC_PERF_CTRL_DISABLE) {
                (void)tb376fc_perf_set_enabled(0u);
                Tb376fcPerfHeader perfHdr;
                if (tb376fc_perf_snapshot_header(&perfHdr) != TB376FC_PERF_OK) {
                    tb376fc_perf_init_empty_header(&perfHdr);
                }
                uint8_t rep[4u + TB376FC_PERF_TRACE_HEADER_BYTES];
                rep[0] = 'O'; rep[1] = 'K'; rep[2] = 'P'; rep[3] = 'D';
                tb376fc_perf_encode_header(&perfHdr, rep + 4u);
                queueCmdReply(session, 0u, rep, static_cast<uint16_t>(sizeof(rep)));
            } else {
                static const uint8_t kErr[3] = { 'E', 'R', 'R' };
                queueCmdReply(session, TB376FC_USBDBG_FLAG_REPLY_ERROR, kErr, 3u);
            }
            break;
        }
        case TB376FC_USBDBG_CMD_PERF_PULL: {  // 0x8F CMD_PERF_PULL ("PRFP" [+ optional le32 startOffset])
            uint32_t startOff = 0u;
            if (tb376fc_perf_pull_parse_req(payload, hdr->payloadLen, &startOff) != 0) {
                uint32_t totalBytes = 0u;
                int prepOk = 0;
                if (ensureUsbPerfPullBufs()) {
                    prepOk = (tb376fc_perf_pull_prepare(startOff, &totalBytes) == TB376FC_PERF_OK) ? 1 : 0;
                }
                uint8_t rep[8];
                uint8_t isErr = 0u;
                tb376fc_perf_pull_encode_reply(prepOk, totalBytes, rep, &isErr);
                if (isErr == 0u && gUsbPerfPull != nullptr) {
                    tb376fc_perf_pull_begin(&gUsbPerfPull->cur, startOff, totalBytes);
                    queueCmdReply(session, 0u, rep, 8u);
                } else {
                    if (gUsbPerfPull != nullptr) {
                        tb376fc_perf_pull_begin(&gUsbPerfPull->cur, 0u, 0u);
                    }
                    queueCmdReply(session, TB376FC_USBDBG_FLAG_REPLY_ERROR, rep, 8u);
                }
            } else {
                static const uint8_t kErr[3] = { 'E', 'R', 'R' };
                queueCmdReply(session, TB376FC_USBDBG_FLAG_REPLY_ERROR, kErr, 3u);
            }
            break;
        }
        default: {
            static const uint8_t kUnk[3] = { 'U', 'N', 'K' };
            queueCmdReply(session, TB376FC_USBDBG_FLAG_REPLY_ERROR, kUnk, 3u);
            break;
        }
    }
}

static int armRxOutIfIdle(Tb376fcUsbDbgSession *session) {
    if (!session || !session->initialized || !session->attached || !session->engine) {
        return TB376FC_USBDBG_ERR_STATE;
    }
    if (session->readOnlyMode) {
        return TB376FC_USBDBG_ERR_READONLY;
    }
    if (session->rxArmed || !session->engine->configured) {
        return TB376FC_USBDBG_OK;
    }
    if (isEngineSmmuFaulted(session->engine)) {
        session->faulted = true;
        session->smmuFaultCount += 1u;
        return TB376FC_USBDBG_ERR_SMMU_FAULT;
    }
    if (!tb376fcUsbDbgValidateDmaRange(session->rxBufPhys, session->rxBufBytes, 64ull)) {
        return TB376FC_USBDBG_ERR_DMA_BOUNDS;
    }
    const uint32_t tag = ++session->nextRxTag;
    const int rc = tb376fcDwc3SubmitBulkOut(
        session->engine,
        TB376FC_USB_PHY_EP_DBG_OUT,
        session->rxBufVirt,
        session->rxBufPhys,
        session->rxBufBytes,
        tag);
    if (rc == TB376FC_USB_OK) {
        session->rxArmed = true;
        return TB376FC_USBDBG_OK;
    }
    if (rc == TB376FC_USB_ERR_SMMU_FAULT) {
        session->faulted = true;
        session->smmuFaultCount += 1u;
        return TB376FC_USBDBG_ERR_SMMU_FAULT;
    }
    if (rc == TB376FC_USB_ERR_NOT_CONFIGURED) {
        return TB376FC_USBDBG_ERR_NOT_CONFIGURED;
    }
    return TB376FC_USBDBG_ERR_BUSY;
}

static int submitNextTxIfIdle(Tb376fcUsbDbgSession *session) {
    if (!session || !session->initialized || !session->attached || !session->engine) {
        return TB376FC_USBDBG_ERR_STATE;
    }
    if (session->readOnlyMode) {
        return TB376FC_USBDBG_ERR_READONLY;
    }
    if (session->txInFlight || !session->engine->configured) {
        return TB376FC_USBDBG_OK;
    }
    if (isEngineSmmuFaulted(session->engine)) {
        session->faulted = true;
        session->smmuFaultCount += 1u;
        return TB376FC_USBDBG_ERR_SMMU_FAULT;
    }
    if (!tb376fcUsbDbgValidateDmaRange(session->txBufPhys, session->txBufBytes, 64ull)) {
        return TB376FC_USBDBG_ERR_DMA_BOUNDS;
    }

    if (session->txPendingFrameBytes > 0u) {
        if (session->txPendingFrameBytes > session->txBufBytes) {
            session->txPendingFrameBytes = 0u;
            return TB376FC_USBDBG_ERR_STATE;
        }
        const uint32_t retryTag = ++session->nextTxTag;
        const int retryRc = tb376fcDwc3SubmitBulkIn(
            session->engine,
            TB376FC_USB_PHY_EP_DBG_IN,
            session->txBufVirt,
            session->txBufPhys,
            session->txPendingFrameBytes,
            retryTag);
        if (retryRc == TB376FC_USB_OK) {
            session->txPendingFrameBytes = 0u;
            session->txInFlight = true;
            return TB376FC_USBDBG_OK;
        }
        if (retryRc == TB376FC_USB_ERR_SMMU_FAULT) {
            session->txPendingFrameBytes = 0u;
            session->faulted = true;
            session->smmuFaultCount += 1u;
            return TB376FC_USBDBG_ERR_SMMU_FAULT;
        }
        if (retryRc == TB376FC_USB_ERR_NOT_CONFIGURED) {
            return TB376FC_USBDBG_ERR_NOT_CONFIGURED;
        }
        return TB376FC_USBDBG_ERR_BUSY;
    }

    Tb376fcUsbDbgFrameHeader hdr;
    zeroBytes(&hdr, sizeof(hdr));
    hdr.magic = TB376FC_USBDBG_MAGIC;
    hdr.version = TB376FC_USBDBG_PROTO_VERSION;
    hdr.timestamp = getNowTicks(session);

    const uint8_t *payloadPtr = nullptr;
    uint8_t scratch[TB376FC_USBDBG_DEFAULT_MAX_PAYLOAD];
    uint32_t payloadLen = 0u;
    bool havePacket = false;

    const uint64_t curDropped = __atomic_load_n(&session->ring.droppedBytes, __ATOMIC_ACQUIRE);

    if (session->pendingReplyValid) {
        hdr.type = session->pendingReplyType;
        hdr.level = TB376FC_USBDBG_LVL_INFO;
        hdr.flags = session->pendingReplyFlags;
        payloadPtr = session->pendingReplyBuf;
        payloadLen = session->pendingReplyLen;
        session->pendingReplyValid = false;
        havePacket = true;
    } else if (curDropped > session->lastReportedDroppedBytes) {
        const uint64_t delta = curDropped - session->lastReportedDroppedBytes;
        const uint64_t dropWrites = __atomic_load_n(&session->ring.droppedWrites, __ATOMIC_ACQUIRE);
        writeLe64(scratch + 0u, curDropped);
        writeLe64(scratch + 8u, delta);
        writeLe64(scratch + 16u, dropWrites);
        hdr.type = TB376FC_USBDBG_PKT_DROP_NOTICE;
        hdr.level = TB376FC_USBDBG_LVL_WARN;
        hdr.flags = TB376FC_USBDBG_FLAG_DROPPED_BEFORE;
        payloadPtr = scratch;
        payloadLen = 24u;
        session->lastReportedDroppedBytes = curDropped;
        havePacket = true;
    } else {
        uint32_t maxChunk = session->maxPayloadBytes;
        if (maxChunk > sizeof(scratch)) {
            maxChunk = static_cast<uint32_t>(sizeof(scratch));
        }
        const uint32_t popped = tb376fcUsbDbgRingPop(&session->ring, scratch, maxChunk);
        if (popped > 0u) {
            const bool isPanic = (__atomic_load_n(&session->ring.panicFlag, __ATOMIC_ACQUIRE) != 0u);
            hdr.type = isPanic ? TB376FC_USBDBG_PKT_PANIC_FLUSH : TB376FC_USBDBG_PKT_LOG_DATA;
            hdr.level = isPanic ? TB376FC_USBDBG_LVL_EMERG : TB376FC_USBDBG_LVL_INFO;
            hdr.flags = isPanic ? TB376FC_USBDBG_FLAG_PANIC : 0u;
            payloadPtr = scratch;
            payloadLen = popped;
            havePacket = true;
        }
    }

    if (!havePacket && gUsbCachePullActive != 0u) {
        uint8_t *cbuf = (&tb376fc_cache_buf != nullptr)
            ? __atomic_load_n(&tb376fc_cache_buf, __ATOMIC_ACQUIRE) : nullptr;
        const uint32_t curRdy = (&tb376fc_cache_ready != nullptr)
            ? __atomic_load_n(&tb376fc_cache_ready, __ATOMIC_ACQUIRE) : 0u;
        const uint32_t txAvail = (session->txBufBytes > TB376FC_USBDBG_HEADER_BYTES + 4u)
            ? (session->txBufBytes - TB376FC_USBDBG_HEADER_BYTES - 4u)
            : 0u;
        if (!cbuf || cbuf != gUsbCachePullBuf || curRdy < gUsbCachePullTotal ||
            gUsbCachePullOff >= gUsbCachePullTotal || txAvail == 0u) {
            resetCachePullState();
        } else {
            const uint32_t rem = gUsbCachePullTotal - gUsbCachePullOff;
            const uint32_t maxChunk = (txAvail > 3520u) ? 3520u : txAvail;
            uint32_t take = (rem > maxChunk) ? maxChunk : rem;
            if (((TB376FC_USBDBG_HEADER_BYTES + 4u + take) & 511u) == 0u && take > 1u) {
                take -= 1u;  // never emit an exact 512B multiple (avoids USB ZLP)
            }
            writeLe32(gUsbCacheChunkBuf, gUsbCachePullOff);
            copyBytes(gUsbCacheChunkBuf + 4u, cbuf + gUsbCachePullOff, take);
            gUsbCachePullOff += take;
            const bool isLast = (gUsbCachePullOff >= gUsbCachePullTotal);
            hdr.type = 0x06u;  // PKT_CACHE_DATA
            hdr.level = TB376FC_USBDBG_LVL_INFO;
            hdr.flags = isLast ? 0x80u : 0x00u;
            payloadPtr = gUsbCacheChunkBuf;
            payloadLen = 4u + take;
            havePacket = true;
            if (isLast) {
                resetCachePullState();
            }
        }
    }
    if (!havePacket && gUsbPwrPullCur.active != 0u) {
        if (gUsbPwrRingBuf == nullptr || gUsbPwrChunkBuf == nullptr) {
            gUsbPwrPullCur.active = 0u;
        } else {
            uint32_t chunkLen = 0u;
            uint8_t chunkFlags = 0u;
            if (tb376fc_pwr_ring_pull_next_chunk(
                    &gUsbPwrPullCur, gUsbPwrRingBuf, TB376FC_USBDBG_HEADER_BYTES,
                    gUsbPwrChunkBuf, kUsbPwrChunkBufBytes,
                    &chunkLen, &chunkFlags) != 0) {
                hdr.type = TB376FC_USBDBG_PKT_PWR_RING_DATA;  // 0x07 PKT_PWR_RING_DATA
                hdr.level = TB376FC_USBDBG_LVL_INFO;
                hdr.flags = chunkFlags;
                payloadPtr = gUsbPwrChunkBuf;
                payloadLen = chunkLen;
                havePacket = true;
            }
        }
    }
    if (!havePacket && gUsbOtgPullCur.active != 0u) {
        if (gUsbOtgRingBuf == nullptr || gUsbPwrChunkBuf == nullptr) {
            gUsbOtgPullCur.active = 0u;
        } else {
            uint32_t chunkLen = 0u;
            uint8_t chunkFlags = 0u;
            if (tb376fc_otg_ring_pull_next_chunk(
                    &gUsbOtgPullCur, gUsbOtgRingBuf, TB376FC_USBDBG_HEADER_BYTES,
                    gUsbPwrChunkBuf, kUsbPwrChunkBufBytes,
                    &chunkLen, &chunkFlags) != 0) {
                hdr.type = TB376FC_USBDBG_PKT_OTG_RING_DATA;  // 0x08 PKT_OTG_RING_DATA
                hdr.level = TB376FC_USBDBG_LVL_INFO;
                hdr.flags = chunkFlags;
                payloadPtr = gUsbPwrChunkBuf;
                payloadLen = chunkLen;
                havePacket = true;
            }
        }
    }
    if (!havePacket && gUsbAudPullCur.active != 0u) {
        if (gUsbAudTapBuf == nullptr || gUsbPwrChunkBuf == nullptr) {
            gUsbAudPullCur.active = 0u;
        } else {
            uint32_t chunkLen = 0u;
            uint8_t chunkFlags = 0u;
            if (tb376fc_audio_tap_pull_next_chunk(
                    &gUsbAudPullCur, gUsbAudTapBuf, TB376FC_USBDBG_HEADER_BYTES,
                    gUsbPwrChunkBuf, kUsbPwrChunkBufBytes,
                    &chunkLen, &chunkFlags) != 0) {
                hdr.type = TB376FC_USBDBG_PKT_AUDIO_TAP_DATA;  // 0x09 PKT_AUDIO_TAP_DATA
                hdr.level = TB376FC_USBDBG_LVL_INFO;
                hdr.flags = chunkFlags;
                payloadPtr = gUsbPwrChunkBuf;
                payloadLen = chunkLen;
                havePacket = true;
            }
        }
    }
    if (!havePacket && gUsbE2ePull != nullptr && gUsbE2ePull->cur.active != 0u) {
        if (gUsbPwrChunkBuf == nullptr) {
            gUsbE2ePull->cur.active = 0u;
        } else {
            uint32_t chunkLen = 0u;
            uint8_t chunkFlags = 0u;
            if (tb376fc_e2e_ring_pull_next_chunk(
                    &gUsbE2ePull->cur, gUsbE2ePull->buf, TB376FC_USBDBG_HEADER_BYTES,
                    gUsbPwrChunkBuf, kUsbPwrChunkBufBytes,
                    &chunkLen, &chunkFlags) != 0) {
                hdr.type = TB376FC_USBDBG_PKT_E2E_RING_DATA;  // 0x0A PKT_E2E_RING_DATA
                hdr.level = TB376FC_USBDBG_LVL_INFO;
                hdr.flags = chunkFlags;
                payloadPtr = gUsbPwrChunkBuf;
                payloadLen = chunkLen;
                havePacket = true;
            }
        }
    }
    if (!havePacket && gUsbPerfPull != nullptr && gUsbPerfPull->cur.active != 0u) {
        if (gUsbPwrChunkBuf == nullptr || session->txBufBytes <= TB376FC_USBDBG_HEADER_BYTES + 4u) {
            gUsbPerfPull->cur.active = 0u;
        } else {
            uint32_t chunkLen = 0u;
            uint8_t chunkFlags = 0u;
            const uint32_t txAvailPayload = session->txBufBytes - TB376FC_USBDBG_HEADER_BYTES;
            if (tb376fc_perf_pull_next_chunk(
                    &gUsbPerfPull->cur,
                    tb376fc_perf_read_chunk,
                    TB376FC_USBDBG_HEADER_BYTES,
                    txAvailPayload,
                    gUsbPwrChunkBuf,
                    kUsbPwrChunkBufBytes,
                    &chunkLen,
                    &chunkFlags) != 0) {
                hdr.type = TB376FC_USBDBG_PKT_PERF_DATA;  // 0x0B PKT_PERF_DATA
                hdr.level = TB376FC_USBDBG_LVL_INFO;
                hdr.flags = chunkFlags;
                payloadPtr = gUsbPwrChunkBuf;
                payloadLen = chunkLen;
                havePacket = true;
            }
        }
    }
    if (!havePacket) {
        session->flushRequested = false;
        return TB376FC_USBDBG_OK;
    }

    hdr.seq = ++session->nextTxSeq;
    hdr.payloadLen = static_cast<uint16_t>(payloadLen);
    uint32_t frameBytes = 0u;
    int encRc = tb376fcUsbDbgEncodeFrame(&hdr, payloadPtr, session->txBufVirt, session->txBufBytes, &frameBytes);
    if (encRc != TB376FC_USBDBG_OK) {
        return encRc;
    }
    // Stage encoded frame before Bulk IN submission so ERR_BUSY / transient errors
    // retry the exact frame instead of silently dropping replies or pull EOF chunks.
    session->txPendingFrameBytes = frameBytes;

    const uint32_t tag = ++session->nextTxTag;
    const int rc = tb376fcDwc3SubmitBulkIn(
        session->engine,
        TB376FC_USB_PHY_EP_DBG_IN,
        session->txBufVirt,
        session->txBufPhys,
        frameBytes,
        tag);
    if (rc == TB376FC_USB_OK) {
        session->txPendingFrameBytes = 0u;
        session->txInFlight = true;
        return TB376FC_USBDBG_OK;
    }
    if (rc == TB376FC_USB_ERR_SMMU_FAULT) {
        session->txPendingFrameBytes = 0u;
        session->faulted = true;
        session->smmuFaultCount += 1u;
        return TB376FC_USBDBG_ERR_SMMU_FAULT;
    }
    if (rc == TB376FC_USB_ERR_NOT_CONFIGURED) {
        return TB376FC_USBDBG_ERR_NOT_CONFIGURED;
    }
    return TB376FC_USBDBG_ERR_BUSY;
}

}  // namespace

// ============================================================================
// Shared Bulk Completion Router
// ============================================================================
extern "C" void tb376fcUsbBulkRouterInit(Tb376fcUsbBulkRouter *router) {
    if (!router) {
        return;
    }
    zeroBytes(router, sizeof(*router));
}

extern "C" int tb376fcUsbBulkRouterSetHandler(
    Tb376fcUsbBulkRouter *router,
    uint32_t phyEp,
    Tb376fcDwc3BulkCompleteFn fn,
    void *ctx) {
    if (!router || phyEp < TB376FC_USB_PHY_EP_MUX_OUT || phyEp > TB376FC_USB_PHY_EP_DBG_IN) {
        return TB376FC_USBDBG_ERR_ARG;
    }
    const uint32_t idx = phyEp - TB376FC_USB_PHY_EP_MUX_OUT;
    router->handlers[idx] = fn;
    router->ctxs[idx] = ctx;
    return TB376FC_USBDBG_OK;
}

extern "C" void tb376fcUsbBulkRouterDispatch(void *routerCtx, const Tb376fcDwc3BulkCompletion *comp) {
    if (!routerCtx || !comp) {
        return;
    }
    Tb376fcUsbBulkRouter *router = static_cast<Tb376fcUsbBulkRouter *>(routerCtx);
    if (comp->phyEp < TB376FC_USB_PHY_EP_MUX_OUT || comp->phyEp > TB376FC_USB_PHY_EP_DBG_IN) {
        return;
    }
    const uint32_t idx = comp->phyEp - TB376FC_USB_PHY_EP_MUX_OUT;
    if (router->handlers[idx]) {
        router->handlers[idx](router->ctxs[idx], comp);
    }
}

extern "C" int tb376fcUsbBulkRouterAttach(Tb376fcUsbBulkRouter *router, Tb376fcDwc3Engine *engine) {
    if (!router || !engine) {
        return TB376FC_USBDBG_ERR_ARG;
    }
    tb376fcDwc3SetBulkCallback(engine, tb376fcUsbBulkRouterDispatch, router);
    return TB376FC_USBDBG_OK;
}

// ============================================================================
// DMA Bounds & CRC-32 Helpers
// ============================================================================
extern "C" bool tb376fcUsbDbgValidateDmaRange(uint64_t physAddr, uint64_t bytes, uint64_t alignment) {
    if (!tb376fcDwc3ValidateDmaRange(physAddr, bytes, alignment)) {
        return false;
    }
    // Explicitly reinforce both forbidden SM8735/TB376FC physical ranges:
    // 1. disp_rdump_region [0xfc800000, 0xfd000000)
    // 2. High-DRAM reserved top [0x9f4110000, 0xa00000000)
    if (rangesOverlap(physAddr, bytes, TB376FC_USB_DISP_RDUMP_BEGIN, TB376FC_USB_DISP_RDUMP_END)) {
        return false;
    }
    if (rangesOverlap(physAddr, bytes, TB376FC_USBDBG_HIGH_DRAM_RESV_BEGIN, TB376FC_USBDBG_HIGH_DRAM_RESV_END)) {
        return false;
    }
    return true;
}

extern "C" uint32_t tb376fcUsbDbgCrc32Update(uint32_t crcInit, const uint8_t *data, size_t len) {
    uint32_t crc = crcInit;
    if (!data || len == 0u) {
        return crc;
    }
    for (size_t i = 0u; i < len; ++i) {
        crc ^= static_cast<uint32_t>(data[i]);
        for (int b = 0; b < 8; ++b) {
            const uint32_t mask = static_cast<uint32_t>(-static_cast<int32_t>(crc & 1u));
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return crc;
}

extern "C" uint32_t tb376fcUsbDbgCrc32(const uint8_t *data, size_t len) {
    return ~tb376fcUsbDbgCrc32Update(0xFFFFFFFFu, data, len);
}

// ============================================================================
// Lock-Free Kernel Ring Buffer
// ============================================================================
extern "C" int tb376fcUsbDbgRingInit(Tb376fcUsbDbgRing *ring, uint8_t *storage, uint32_t capacity) {
    if (!ring || !storage || capacity < TB376FC_USBDBG_MIN_RING_BYTES ||
        capacity > (UINT32_C(1) << 24) || !isPowerOfTwoU32(capacity)) {
        return TB376FC_USBDBG_ERR_ARG;
    }
    zeroBytes(ring, sizeof(*ring));
    zeroBytes(storage, capacity);
    ring->storage = storage;
    ring->capacity = capacity;
    ring->mask = capacity - 1u;
    ring->initialized = true;
    return TB376FC_USBDBG_OK;
}

extern "C" uint32_t tb376fcUsbDbgRingUsed(const Tb376fcUsbDbgRing *ring) {
    if (!ring || !ring->initialized) {
        return 0u;
    }
    const uint64_t wPos = __atomic_load_n(&ring->writePos, __ATOMIC_ACQUIRE);
    const uint64_t rPos = __atomic_load_n(&ring->readPos, __ATOMIC_ACQUIRE);
    if (wPos < rPos) {
        return 0u;
    }
    const uint64_t diff = wPos - rPos;
    return (diff > ring->capacity) ? ring->capacity : static_cast<uint32_t>(diff);
}

extern "C" uint32_t tb376fcUsbDbgRingFree(const Tb376fcUsbDbgRing *ring) {
    if (!ring || !ring->initialized) {
        return 0u;
    }
    const uint32_t used = tb376fcUsbDbgRingUsed(ring);
    return (used >= ring->capacity) ? 0u : (ring->capacity - used);
}

extern "C" int tb376fcUsbDbgRingWrite(Tb376fcUsbDbgRing *ring, const uint8_t *data, uint32_t len) {
    if (!ring || !ring->initialized || !ring->storage) {
        return TB376FC_USBDBG_ERR_STATE;
    }
    if (len == 0u) {
        return TB376FC_USBDBG_OK;
    }
    if (!data) {
        return TB376FC_USBDBG_ERR_ARG;
    }

    // Bounded lock-free producer claim (never spin-deadlocks in IRQ or panic context).
    bool claimed = false;
    for (uint32_t attempt = 0u; attempt < 32u; ++attempt) {
        uint32_t expected = 0u;
        if (__atomic_compare_exchange_n(
                &ring->writerClaim, &expected, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
            claimed = true;
            break;
        }
    }
    if (!claimed) {
        __atomic_fetch_add(&ring->contendedDrops, 1ull, __ATOMIC_RELAXED);
        __atomic_fetch_add(&ring->droppedWrites, 1ull, __ATOMIC_RELAXED);
        __atomic_fetch_add(&ring->droppedBytes, static_cast<uint64_t>(len), __ATOMIC_RELAXED);
        return TB376FC_USBDBG_ERR_BUSY;
    }

    const uint64_t wPos = __atomic_load_n(&ring->writePos, __ATOMIC_RELAXED);
    const uint64_t rPos = __atomic_load_n(&ring->readPos, __ATOMIC_ACQUIRE);
    const uint64_t used = (wPos >= rPos) ? (wPos - rPos) : static_cast<uint64_t>(ring->capacity);
    const uint64_t freeSpace = (used < ring->capacity) ? (static_cast<uint64_t>(ring->capacity) - used) : 0ull;

    int rc = TB376FC_USBDBG_OK;
    if (static_cast<uint64_t>(len) > freeSpace) {
        __atomic_fetch_add(&ring->droppedWrites, 1ull, __ATOMIC_RELAXED);
        __atomic_fetch_add(&ring->droppedBytes, static_cast<uint64_t>(len), __ATOMIC_RELAXED);
        rc = TB376FC_USBDBG_ERR_FULL;
    } else {
        const uint32_t wIdx = static_cast<uint32_t>(wPos & static_cast<uint64_t>(ring->mask));
        const uint32_t toEnd = ring->capacity - wIdx;
        if (len < toEnd) {
            copyBytes(ring->storage + wIdx, data, len);
        } else {
            copyBytes(ring->storage + wIdx, data, toEnd);
            const uint32_t second = len - toEnd;
            if (second > 0u) {
                copyBytes(ring->storage, data + toEnd, second);
            }
            ring->wrapCount += 1u;
        }
        __atomic_fetch_add(&ring->totalWritten, static_cast<uint64_t>(len), __ATOMIC_RELAXED);
        // Publish payload bytes to consumer with release semantics.
        __atomic_store_n(&ring->writePos, wPos + static_cast<uint64_t>(len), __ATOMIC_RELEASE);
    }

    __atomic_store_n(&ring->writerClaim, 0u, __ATOMIC_RELEASE);
    return rc;
}

extern "C" uint32_t tb376fcUsbDbgRingPop(Tb376fcUsbDbgRing *ring, uint8_t *outBuf, uint32_t maxBytes) {
    if (!ring || !ring->initialized || !ring->storage || !outBuf || maxBytes == 0u) {
        return 0u;
    }
    const uint64_t rPos = __atomic_load_n(&ring->readPos, __ATOMIC_RELAXED);
    const uint64_t wPos = __atomic_load_n(&ring->writePos, __ATOMIC_ACQUIRE);
    if (wPos <= rPos) {
        return 0u;
    }
    uint64_t avail = wPos - rPos;
    if (avail > ring->capacity) {
        avail = ring->capacity;
    }
    const uint32_t toRead = (avail < maxBytes) ? static_cast<uint32_t>(avail) : maxBytes;
    const uint32_t rIdx = static_cast<uint32_t>(rPos & static_cast<uint64_t>(ring->mask));
    const uint32_t toEnd = ring->capacity - rIdx;
    if (toRead <= toEnd) {
        copyBytes(outBuf, ring->storage + rIdx, toRead);
    } else {
        copyBytes(outBuf, ring->storage + rIdx, toEnd);
        copyBytes(outBuf + toEnd, ring->storage, toRead - toEnd);
    }
    __atomic_fetch_add(&ring->totalRead, static_cast<uint64_t>(toRead), __ATOMIC_RELAXED);
    __atomic_store_n(&ring->readPos, rPos + static_cast<uint64_t>(toRead), __ATOMIC_RELEASE);
    return toRead;
}

extern "C" void tb376fcUsbDbgRingMarkPanic(Tb376fcUsbDbgRing *ring) {
    if (!ring || !ring->initialized) {
        return;
    }
    __atomic_store_n(&ring->panicFlag, 1u, __ATOMIC_RELEASE);
}

// ============================================================================
// Framed Packetizer (TDBG v1)
// ============================================================================
extern "C" int tb376fcUsbDbgEncodeFrame(
    const Tb376fcUsbDbgFrameHeader *hdr,
    const uint8_t *payload,
    uint8_t *outBuf,
    uint32_t outCap,
    uint32_t *outFrameLen) {
    if (!hdr || !outBuf || !outFrameLen) {
        return TB376FC_USBDBG_ERR_ARG;
    }
    if (hdr->payloadLen > TB376FC_USBDBG_ABS_MAX_PAYLOAD) {
        return TB376FC_USBDBG_ERR_ARG;
    }
    if (hdr->payloadLen > 0u && !payload) {
        return TB376FC_USBDBG_ERR_ARG;
    }
    const uint32_t totalLen = TB376FC_USBDBG_HEADER_BYTES + static_cast<uint32_t>(hdr->payloadLen);
    if (outCap < totalLen) {
        return TB376FC_USBDBG_ERR_TOO_SMALL;
    }

    const uint32_t magic = (hdr->magic != 0u) ? hdr->magic : TB376FC_USBDBG_MAGIC;
    const uint8_t ver = (hdr->version != 0u) ? hdr->version : TB376FC_USBDBG_PROTO_VERSION;

    writeLe32(outBuf + 0u, magic);
    outBuf[4] = ver;
    outBuf[5] = hdr->type;
    outBuf[6] = hdr->level;
    outBuf[7] = hdr->flags;
    writeLe32(outBuf + 8u, hdr->seq);
    writeLe64(outBuf + 12u, hdr->timestamp);
    writeLe16(outBuf + 20u, hdr->payloadLen);
    writeLe16(outBuf + 22u, 0u);

    if (hdr->payloadLen > 0u) {
        copyBytes(outBuf + TB376FC_USBDBG_HEADER_BYTES, payload, hdr->payloadLen);
    }

    uint32_t crc = tb376fcUsbDbgCrc32Update(0xFFFFFFFFu, outBuf, 24u);
    if (hdr->payloadLen > 0u) {
        crc = tb376fcUsbDbgCrc32Update(crc, outBuf + TB376FC_USBDBG_HEADER_BYTES, hdr->payloadLen);
    }
    writeLe32(outBuf + 24u, ~crc);

    *outFrameLen = totalLen;
    return TB376FC_USBDBG_OK;
}

extern "C" int tb376fcUsbDbgDecodeFrame(
    const uint8_t *inBuf,
    uint32_t inLen,
    Tb376fcUsbDbgFrameHeader *outHdr,
    const uint8_t **outPayload,
    uint32_t *outConsumed) {
    if (!inBuf || !outHdr) {
        return TB376FC_USBDBG_ERR_ARG;
    }
    if (inLen < TB376FC_USBDBG_HEADER_BYTES) {
        return TB376FC_USBDBG_ERR_MALFORMED;
    }

    Tb376fcUsbDbgFrameHeader hdr;
    zeroBytes(&hdr, sizeof(hdr));
    hdr.magic = readLe32(inBuf + 0u);
    hdr.version = inBuf[4];
    hdr.type = inBuf[5];
    hdr.level = inBuf[6];
    hdr.flags = inBuf[7];
    hdr.seq = readLe32(inBuf + 8u);
    hdr.timestamp = readLe64(inBuf + 12u);
    hdr.payloadLen = readLe16(inBuf + 20u);
    hdr.reserved = readLe16(inBuf + 22u);
    hdr.crc32 = readLe32(inBuf + 24u);

    if (hdr.magic != TB376FC_USBDBG_MAGIC ||
        hdr.version != TB376FC_USBDBG_PROTO_VERSION ||
        hdr.reserved != 0u ||
        hdr.payloadLen > TB376FC_USBDBG_ABS_MAX_PAYLOAD) {
        return TB376FC_USBDBG_ERR_MALFORMED;
    }

    const uint32_t totalLen = TB376FC_USBDBG_HEADER_BYTES + static_cast<uint32_t>(hdr.payloadLen);
    if (inLen < totalLen) {
        return TB376FC_USBDBG_ERR_MALFORMED;
    }

    uint32_t crc = tb376fcUsbDbgCrc32Update(0xFFFFFFFFu, inBuf, 24u);
    if (hdr.payloadLen > 0u) {
        crc = tb376fcUsbDbgCrc32Update(crc, inBuf + TB376FC_USBDBG_HEADER_BYTES, hdr.payloadLen);
    }
    if (~crc != hdr.crc32) {
        return TB376FC_USBDBG_ERR_BAD_CRC;
    }

    *outHdr = hdr;
    if (outPayload) {
        *outPayload = (hdr.payloadLen > 0u) ? (inBuf + TB376FC_USBDBG_HEADER_BYTES) : nullptr;
    }
    if (outConsumed) {
        *outConsumed = totalLen;
    }
    return TB376FC_USBDBG_OK;
}

// ============================================================================
// Strictly Read-Only Probe (ZERO MMIO WRITES)
// ============================================================================
extern "C" int tb376fcUsbDbgProbeReadOnly(const Tb376fcDwc3Ops *ops, Tb376fcUsbDbgProbeResult *out) {
    if (!ops || !ops->read32 || !out) {
        return TB376FC_USBDBG_ERR_ARG;
    }
    zeroBytes(out, sizeof(*out));

    // Enforce strictly read-only hardware invariant: strip write32 unconditionally.
    Tb376fcDwc3Ops roOps = *ops;
    roOps.write32 = nullptr;

    const int prc = tb376fcDwc3Probe(&roOps, &out->dwc3);
    out->smmuCbFsrClean =
        (out->dwc3.smmu.sgfsr == 0u) &&
        ((out->dwc3.smmu.matchedCbFsr & TB376FC_USBDBG_SMMU_CB_FSR_FAULT_MASK) == 0u);
    out->debugEndpointsPresent = (out->dwc3.core.numEps >= TB376FC_USB_NUM_ACTIVE_PHY_EPS);
    out->readyForActive =
        (prc == TB376FC_USB_OK) &&
        out->dwc3.activeTakeoverReady &&
        out->smmuCbFsrClean &&
        out->debugEndpointsPresent;

    if (prc == TB376FC_USB_ERR_SMMU_FAULT || !out->smmuCbFsrClean) {
        out->status = TB376FC_USBDBG_ERR_SMMU_FAULT;
        return out->status;
    }
    if (prc != TB376FC_USB_OK) {
        out->status = TB376FC_USBDBG_ERR_MMIO;
        return out->status;
    }
    out->status = TB376FC_USBDBG_OK;
    return TB376FC_USBDBG_OK;
}

// ============================================================================
// Active Live Debuglog Session
// ============================================================================
extern "C" int tb376fcUsbDbgInit(
    Tb376fcUsbDbgSession *session,
    uint8_t *ringStorage,
    uint32_t ringCapacity,
    uint8_t *txBufVirt,
    uint64_t txBufPhys,
    uint32_t txBufBytes,
    uint8_t *rxBufVirt,
    uint64_t rxBufPhys,
    uint32_t rxBufBytes) {
    if (!session || !ringStorage || !txBufVirt || !rxBufVirt) {
        return TB376FC_USBDBG_ERR_ARG;
    }
    if (txBufBytes < TB376FC_USBDBG_HEADER_BYTES + 64u ||
        rxBufBytes < TB376FC_USBDBG_HEADER_BYTES + 16u) {
        return TB376FC_USBDBG_ERR_TOO_SMALL;
    }
    if (!tb376fcUsbDbgValidateDmaRange(txBufPhys, txBufBytes, 64ull) ||
        !tb376fcUsbDbgValidateDmaRange(rxBufPhys, rxBufBytes, 64ull)) {
        return TB376FC_USBDBG_ERR_DMA_BOUNDS;
    }

    zeroBytes(session, sizeof(*session));
    const int ringRc = tb376fcUsbDbgRingInit(&session->ring, ringStorage, ringCapacity);
    if (ringRc != TB376FC_USBDBG_OK) {
        return ringRc;
    }

    session->txBufVirt = txBufVirt;
    session->txBufPhys = txBufPhys;
    session->txBufBytes = txBufBytes;
    uint32_t maxPay = txBufBytes - TB376FC_USBDBG_HEADER_BYTES;
    if (maxPay > TB376FC_USBDBG_DEFAULT_MAX_PAYLOAD) {
        maxPay = TB376FC_USBDBG_DEFAULT_MAX_PAYLOAD;
    }
    session->maxPayloadBytes = maxPay;

    session->rxBufVirt = rxBufVirt;
    session->rxBufPhys = rxBufPhys;
    session->rxBufBytes = rxBufBytes;
    session->minLogLevel = TB376FC_USBDBG_LVL_DEBUG;
    __atomic_store_n(&session->initialized, true, __ATOMIC_RELEASE);
    return TB376FC_USBDBG_OK;
}

extern "C" void tb376fcUsbDbgSetTimestampHook(
    Tb376fcUsbDbgSession *session,
    Tb376fcUsbDbgTimestampFn fn,
    void *ctx) {
    if (!session) {
        return;
    }
    session->getTimestamp = fn;
    session->timestampCtx = ctx;
}

extern "C" int tb376fcUsbDbgAttachEngine(
    Tb376fcUsbDbgSession *session,
    Tb376fcDwc3Engine *engine,
    Tb376fcUsbBulkRouter *router) {
    if (!session || !session->initialized || !engine) {
        return TB376FC_USBDBG_ERR_ARG;
    }
    if (session->readOnlyMode) {
        return TB376FC_USBDBG_ERR_READONLY;
    }
    if (!engine->cfg.enableDebugInterface) {
        return TB376FC_USBDBG_ERR_DISABLED;
    }
    if (isEngineSmmuFaulted(engine)) {
        session->faulted = true;
        session->smmuFaultCount += 1u;
        return TB376FC_USBDBG_ERR_SMMU_FAULT;
    }

    session->engine = engine;
    session->router = router;
    session->attached = true;
    session->txInFlight = false;
    session->rxArmed = false;
    session->txPendingFrameBytes = 0u;
    session->boundConfigGen = engine->configGeneration;

    if (router) {
        (void)tb376fcUsbBulkRouterSetHandler(router, TB376FC_USB_PHY_EP_DBG_OUT, tb376fcUsbDbgOnBulkComplete, session);
        (void)tb376fcUsbBulkRouterSetHandler(router, TB376FC_USB_PHY_EP_DBG_IN, tb376fcUsbDbgOnBulkComplete, session);
        (void)tb376fcUsbBulkRouterAttach(router, engine);
    } else {
        tb376fcDwc3SetBulkCallback(engine, tb376fcUsbDbgOnBulkComplete, session);
    }
    return TB376FC_USBDBG_OK;
}

extern "C" int tb376fcUsbDbgWrite(
    Tb376fcUsbDbgSession *session,
    uint8_t level,
    const char *data,
    uint32_t len) {
    if (!session || !__atomic_load_n(&session->initialized, __ATOMIC_ACQUIRE)) {
        return TB376FC_USBDBG_ERR_STATE;
    }
    if (len == 0u) {
        return TB376FC_USBDBG_OK;
    }
    if (!data) {
        return TB376FC_USBDBG_ERR_ARG;
    }
    if (level > session->minLogLevel) {
        return TB376FC_USBDBG_OK;
    }
    return tb376fcUsbDbgRingWrite(&session->ring, reinterpret_cast<const uint8_t *>(data), len);
}

extern "C" void tb376fcUsbDbgOnBulkComplete(void *sessionCtx, const Tb376fcDwc3BulkCompletion *comp) {
    if (!sessionCtx || !comp) {
        return;
    }
    Tb376fcUsbDbgSession *session = static_cast<Tb376fcUsbDbgSession *>(sessionCtx);
    if (!session->initialized || !session->attached) {
        return;
    }

    if (comp->phyEp == TB376FC_USB_PHY_EP_DBG_IN) {
        session->txInFlight = false;
        if (comp->status == TB376FC_USB_OK) {
            session->txFramesSent += 1ull;
            session->txBytesSent += static_cast<uint64_t>(comp->actualBytes);
        }
        if (!session->faulted && session->engine && session->engine->configured) {
            (void)submitNextTxIfIdle(session);
        }
        return;
    }

    if (comp->phyEp == TB376FC_USB_PHY_EP_DBG_OUT) {
        session->rxArmed = false;
        if (comp->status == TB376FC_USB_OK && comp->actualBytes >= TB376FC_USBDBG_HEADER_BYTES &&
            comp->actualBytes <= session->rxBufBytes) {
            Tb376fcUsbDbgFrameHeader hdr;
            const uint8_t *payload = nullptr;
            uint32_t consumed = 0u;
            const int decRc = tb376fcUsbDbgDecodeFrame(
                session->rxBufVirt, comp->actualBytes, &hdr, &payload, &consumed);
            if (decRc == TB376FC_USBDBG_OK && (hdr.type & 0x80u) != 0u) {
                handleIncomingCommand(session, &hdr, payload);
            } else {
                session->rxMalformed += 1ull;
            }
        } else if (comp->status == TB376FC_USB_OK && comp->actualBytes > 0u) {
            session->rxMalformed += 1ull;
        }
        if (!session->faulted && session->engine && session->engine->configured) {
            (void)armRxOutIfIdle(session);
            (void)submitNextTxIfIdle(session);
        }
    }
}

extern "C" int tb376fcUsbDbgPoll(Tb376fcUsbDbgSession *session) {
    if (!session || !__atomic_load_n(&session->initialized, __ATOMIC_ACQUIRE)) {
        return TB376FC_USBDBG_ERR_STATE;
    }
    if (session->readOnlyMode) {
        return TB376FC_USBDBG_ERR_READONLY;
    }
    if (session->faulted) {
        return TB376FC_USBDBG_ERR_SMMU_FAULT;
    }
    if (!session->attached || !session->engine) {
        return TB376FC_USBDBG_OK;
    }
    if (isEngineSmmuFaulted(session->engine)) {
        resetCachePullState();
        session->txPendingFrameBytes = 0u;
        session->faulted = true;
        session->smmuFaultCount += 1u;
        return TB376FC_USBDBG_ERR_SMMU_FAULT;
    }
    if (session->boundConfigGen != session->engine->configGeneration) {
        resetCachePullState();
        session->txPendingFrameBytes = 0u;
        session->txInFlight = false;
        session->rxArmed = false;
        session->boundConfigGen = session->engine->configGeneration;
    }
    if (!session->engine->configured) {
        resetCachePullState();
        session->txPendingFrameBytes = 0u;
        session->txInFlight = false;
        session->rxArmed = false;
        return TB376FC_USBDBG_ERR_NOT_CONFIGURED;
    }

    int rc = armRxOutIfIdle(session);
    if (rc != TB376FC_USBDBG_OK) {
        return rc;
    }
    return submitNextTxIfIdle(session);
}

extern "C" void tb376fcUsbDbgDetach(Tb376fcUsbDbgSession *session) {
    resetCachePullState();
    if (!session) {
        return;
    }
    if (session->router) {
        (void)tb376fcUsbBulkRouterSetHandler(session->router, TB376FC_USB_PHY_EP_DBG_OUT, nullptr, nullptr);
        (void)tb376fcUsbBulkRouterSetHandler(session->router, TB376FC_USB_PHY_EP_DBG_IN, nullptr, nullptr);
    }
    session->engine = nullptr;
    session->router = nullptr;
    session->attached = false;
    session->txInFlight = false;
    session->rxArmed = false;
    session->txPendingFrameBytes = 0u;
    session->boundConfigGen = 0u;
}

// ============================================================================
// XNU arm64e Kernel Integration (Boot-Arg Gated, Fail-Closed OFF Default)
// ============================================================================
#if !defined(TB376FC_USB_HOST_TEST) || !TB376FC_USB_HOST_TEST

namespace {

struct DbgRoWindow {
    uint64_t physBase;
    uint64_t bytes;
    IODeviceMemory *mem;
    IOMemoryMap *map;
    uintptr_t virt;
};

struct DbgRoMmioCtx {
    DbgRoWindow gcc;
    DbgRoWindow smmu;
    DbgRoWindow dwc3;
    DbgRoWindow qscratch;
};

static uint8_t gDbgRingBuf[TB376FC_USBDBG_DEFAULT_RING_BYTES];
static Tb376fcUsbDbgSession gDbgSession;
static Tb376fcUsbDbgProbeResult gDbgLastProbe;
static IOBufferMemoryDescriptor *gDbgDmaDesc = nullptr;

static bool mapRoWindow(uint64_t pa, uint64_t bytes, DbgRoWindow *w) {
    w->physBase = pa;
    w->bytes = bytes;
    w->mem = IODeviceMemory::withRange(static_cast<IOPhysicalAddress>(pa), static_cast<IOPhysicalLength>(bytes));
    if (!w->mem) {
        return false;
    }
    w->map = w->mem->map(kIOMapAnywhere | kIOMapInhibitCache);
    if (!w->map) {
        OSSafeReleaseNULL(w->mem);
        return false;
    }
    w->virt = static_cast<uintptr_t>(w->map->getVirtualAddress());
    if (!w->virt || w->map->getLength() < bytes) {
        OSSafeReleaseNULL(w->map);
        OSSafeReleaseNULL(w->mem);
        w->virt = 0u;
        return false;
    }
    return true;
}

static void unmapRoWindow(DbgRoWindow *w) {
    w->virt = 0u;
    OSSafeReleaseNULL(w->map);
    OSSafeReleaseNULL(w->mem);
}

static int dbgRoRead32(void *rawCtx, uint64_t pa, uint32_t *outVal) {
    const DbgRoMmioCtx *ctx = static_cast<const DbgRoMmioCtx *>(rawCtx);
    if (!ctx || !outVal) {
        return -1;
    }
    if (rangesOverlap(pa, 4ull, TB376FC_USB_DISP_RDUMP_BEGIN, TB376FC_USB_DISP_RDUMP_END) ||
        rangesOverlap(pa, 4ull, TB376FC_USBDBG_HIGH_DRAM_RESV_BEGIN, TB376FC_USBDBG_HIGH_DRAM_RESV_END)) {
        return -1;
    }
    const DbgRoWindow *wins[4] = { &ctx->gcc, &ctx->smmu, &ctx->dwc3, &ctx->qscratch };
    for (unsigned i = 0u; i < 4u; ++i) {
        const DbgRoWindow *w = wins[i];
        if (!w->virt || pa < w->physBase) {
            continue;
        }
        const uint64_t off = pa - w->physBase;
        if (off <= w->bytes - 4ull && (off & 3ull) == 0ull) {
            *outVal = *reinterpret_cast<volatile uint32_t *>(w->virt + static_cast<uintptr_t>(off));
            return 0;
        }
    }
    return -1;
}

static uint64_t xnuTimestampHook(void * /*ctx*/) {
    return mach_absolute_time();
}

static bool isProbeBootArgSet(void) {
    uint32_t probeArg = 0u;
    return PE_parse_boot_argn("tb376fc-usb-dbg-probe", &probeArg, sizeof(probeArg)) && probeArg == 1u;
}

static bool isActiveBootArgSet(void) {
    uint32_t activeArg = 0u;
    return PE_parse_boot_argn("tb376fc-usb-dbg", &activeArg, sizeof(activeArg)) && activeArg == 1u;
}

static void syncDbgTelemetry(void) {
    tb376fc_usb_dbg_tx_frames = gDbgSession.txFramesSent;
    tb376fc_usb_dbg_rx_cmds = gDbgSession.rxCmdsProcessed;
    tb376fc_usb_dbg_ring_written = __atomic_load_n(&gDbgSession.ring.totalWritten, __ATOMIC_ACQUIRE);
    tb376fc_usb_dbg_ring_dropped = __atomic_load_n(&gDbgSession.ring.droppedBytes, __ATOMIC_ACQUIRE);
    tb376fc_usb_dbg_smmu_faults = gDbgSession.smmuFaultCount;
}

static void releaseDbgDma(void) {
    if (gDbgDmaDesc) {
        (void)gDbgDmaDesc->complete();
        OSSafeReleaseNULL(gDbgDmaDesc);
    }
}

}  // namespace

extern "C" int tb376fc_usb_dbg_probe(void) {
    if (!isProbeBootArgSet()) {
        return TB376FC_USBDBG_ERR_DISABLED;
    }
    tb376fc_usb_dbg_mode = 1u;

    DbgRoMmioCtx mmio;
    zeroBytes(&mmio, sizeof(mmio));
    if (!mapRoWindow(TB376FC_USB_GCC_BASE, TB376FC_USB_GCC_WINDOW, &mmio.gcc) ||
        !mapRoWindow(TB376FC_USB_APPS_SMMU_BASE, TB376FC_USB_APPS_SMMU_WINDOW, &mmio.smmu) ||
        !mapRoWindow(TB376FC_USB_DWC3_BASE, TB376FC_USB_DWC3_WINDOW, &mmio.dwc3) ||
        !mapRoWindow(TB376FC_USB_QSCRATCH_PAGE_BASE, TB376FC_USB_QSCRATCH_PAGE_WINDOW, &mmio.qscratch)) {
        unmapRoWindow(&mmio.qscratch);
        unmapRoWindow(&mmio.dwc3);
        unmapRoWindow(&mmio.smmu);
        unmapRoWindow(&mmio.gcc);
        tb376fc_usb_dbg_status = TB376FC_USBDBG_ERR_MMIO;
        return TB376FC_USBDBG_ERR_MMIO;
    }

    Tb376fcDwc3Ops roOps;
    zeroBytes(&roOps, sizeof(roOps));
    roOps.ctx = &mmio;
    roOps.read32 = dbgRoRead32;
    roOps.write32 = nullptr;  // Strictly RO: 0 MMIO writes guaranteed.

    const int rc = tb376fcUsbDbgProbeReadOnly(&roOps, &gDbgLastProbe);
    unmapRoWindow(&mmio.qscratch);
    unmapRoWindow(&mmio.dwc3);
    unmapRoWindow(&mmio.smmu);
    unmapRoWindow(&mmio.gcc);

    tb376fc_usb_dbg_status = rc;
    IOLog("[tb376fc-usb-dbg] RO probe status=%d snpsid=0x%08x eps=%u smmu_clean=%u ready=%u\n",
          rc,
          static_cast<unsigned>(gDbgLastProbe.dwc3.core.gsnpsid),
          static_cast<unsigned>(gDbgLastProbe.dwc3.core.numEps),
          gDbgLastProbe.smmuCbFsrClean ? 1u : 0u,
          gDbgLastProbe.readyForActive ? 1u : 0u);
    return rc;
}

extern "C" int tb376fc_usb_dbg_start(void) {
    // Strictly enforce RO probe precedence: if tb376fc-usb-dbg-probe=1 is set, refuse active mode.
    if (isProbeBootArgSet()) {
        return tb376fc_usb_dbg_probe();
    }
    if (!isActiveBootArgSet()) {
        tb376fc_usb_dbg_mode = 0u;
        tb376fc_usb_dbg_status = TB376FC_USBDBG_ERR_DISABLED;
        return TB376FC_USBDBG_ERR_DISABLED;
    }

    tb376fc_usb_dbg_mode = 2u;
    releaseDbgDma();

    const IOOptionBits opts =
        static_cast<IOOptionBits>(kIODirectionInOut) |
        static_cast<IOOptionBits>(kIOMemoryMapperNone) |
        static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous);
    IOBufferMemoryDescriptor *desc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, opts, TB376FC_USB_DMA_PAGE_BYTES, TB376FC_USB_DMA_PAGE_MASK);
    if (!desc) {
        tb376fc_usb_dbg_status = TB376FC_USBDBG_ERR_NOMEM;
        return TB376FC_USBDBG_ERR_NOMEM;
    }
    if (desc->prepare() != kIOReturnSuccess) {
        desc->release();
        tb376fc_usb_dbg_status = TB376FC_USBDBG_ERR_NOMEM;
        return TB376FC_USBDBG_ERR_NOMEM;
    }
    IOByteCount segLen = 0u;
    const addr64_t phys = desc->getPhysicalSegment(0u, &segLen, kIOMemoryMapperNone);
    uint8_t *virt = static_cast<uint8_t *>(desc->getBytesNoCopy());
    if (!virt || segLen < TB376FC_USB_DMA_PAGE_BYTES ||
        !tb376fcUsbDbgValidateDmaRange(static_cast<uint64_t>(phys), TB376FC_USB_DMA_PAGE_BYTES, 64ull)) {
        (void)desc->complete();
        desc->release();
        tb376fc_usb_dbg_status = TB376FC_USBDBG_ERR_DMA_BOUNDS;
        return TB376FC_USBDBG_ERR_DMA_BOUNDS;
    }

    gDbgDmaDesc = desc;
    // Partition 4 KiB DMA page: +0x000 RX bounce (512B), +0x200 TX bounce (3584B).
    const int rc = tb376fcUsbDbgInit(
        &gDbgSession,
        gDbgRingBuf,
        TB376FC_USBDBG_DEFAULT_RING_BYTES,
        virt + TB376FC_USBDBG_DMA_BUF_BYTES,
        static_cast<uint64_t>(phys) + TB376FC_USBDBG_DMA_BUF_BYTES,
        TB376FC_USB_DMA_PAGE_BYTES - TB376FC_USBDBG_DMA_BUF_BYTES,
        virt,
        static_cast<uint64_t>(phys),
        TB376FC_USBDBG_DMA_BUF_BYTES);
    if (rc != TB376FC_USBDBG_OK) {
        releaseDbgDma();
        tb376fc_usb_dbg_status = rc;
        return rc;
    }

    tb376fcUsbDbgSetTimestampHook(&gDbgSession, xnuTimestampHook, nullptr);
    __atomic_store_n(&tb376fc_usb_dbg_mode, 2u, __ATOMIC_RELEASE);
    tb376fc_usb_dbg_status = TB376FC_USBDBG_OK;
    syncDbgTelemetry();
    IOLog("[tb376fc-usb-dbg] active ring=%uB dma_pa=0x%llx ep=0x02/0x82\n",
          static_cast<unsigned>(TB376FC_USBDBG_DEFAULT_RING_BYTES),
          static_cast<unsigned long long>(phys));
    return TB376FC_USBDBG_OK;
}

extern "C" int tb376fc_usb_dbg_bind_engine(Tb376fcDwc3Engine *engine, Tb376fcUsbBulkRouter *router) {
    if (__atomic_load_n(&tb376fc_usb_dbg_mode, __ATOMIC_ACQUIRE) != 2u ||
        !__atomic_load_n(&gDbgSession.initialized, __ATOMIC_ACQUIRE)) {
        return TB376FC_USBDBG_ERR_DISABLED;
    }
    const int rc = tb376fcUsbDbgAttachEngine(&gDbgSession, engine, router);
    syncDbgTelemetry();
    return rc;
}

extern "C" int tb376fc_usb_dbg_write(uint8_t level, const char *data, uint32_t len) {
    if (__atomic_load_n(&tb376fc_usb_dbg_mode, __ATOMIC_ACQUIRE) != 2u ||
        !__atomic_load_n(&gDbgSession.initialized, __ATOMIC_ACQUIRE)) {
        return TB376FC_USBDBG_ERR_DISABLED;
    }
    const int rc = tb376fcUsbDbgWrite(&gDbgSession, level, data, len);
    syncDbgTelemetry();
    return rc;
}

extern "C" int tb376fc_usb_dbg_poll(void) {
    if (__atomic_load_n(&tb376fc_usb_dbg_mode, __ATOMIC_ACQUIRE) != 2u ||
        !__atomic_load_n(&gDbgSession.initialized, __ATOMIC_ACQUIRE)) {
        return TB376FC_USBDBG_ERR_DISABLED;
    }
    const int rc = tb376fcUsbDbgPoll(&gDbgSession);
    syncDbgTelemetry();
    return rc;
}

extern "C" int tb376fc_usb_dbg_stop(void) {
    __atomic_store_n(&tb376fc_usb_dbg_mode, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gDbgSession.initialized, false, __ATOMIC_RELEASE);
    tb376fcUsbDbgDetach(&gDbgSession);
    releaseDbgDma();
    tb376fc_usb_dbg_status = TB376FC_USBDBG_ERR_DISABLED;
    syncDbgTelemetry();
    return TB376FC_USBDBG_OK;
}

#else  // TB376FC_USB_HOST_TEST

extern "C" int tb376fc_usb_dbg_probe(void) {
    return TB376FC_USBDBG_ERR_DISABLED;
}

extern "C" int tb376fc_usb_dbg_start(void) {
    return TB376FC_USBDBG_ERR_DISABLED;
}

extern "C" int tb376fc_usb_dbg_bind_engine(Tb376fcDwc3Engine *engine, Tb376fcUsbBulkRouter *router) {
    (void)engine;
    (void)router;
    return TB376FC_USBDBG_ERR_DISABLED;
}

extern "C" int tb376fc_usb_dbg_write(uint8_t level, const char *data, uint32_t len) {
    (void)level;
    (void)data;
    (void)len;
    return TB376FC_USBDBG_ERR_DISABLED;
}

extern "C" int tb376fc_usb_dbg_poll(void) {
    return TB376FC_USBDBG_ERR_DISABLED;
}

extern "C" int tb376fc_usb_dbg_stop(void) {
    return TB376FC_USBDBG_ERR_DISABLED;
}

#endif  // TB376FC_USB_HOST_TEST
