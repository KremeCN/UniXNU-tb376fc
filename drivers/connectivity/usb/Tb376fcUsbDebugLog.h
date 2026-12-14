// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735 / TUNAP)
// Live USB Debuglog over SM8735 DWC3.1 Interface 1 Bulk EP 0x02 (OUT) / 0x82 (IN)
//
// Layers cleanly on top of Tb376fcDwc3Usb.{h,cpp} (05ac:12a8, 480 Mbps HS / 5 Gbps SS).
//
// Safety posture:
//   - Fail-closed OFF by default.
//   - Boot-arg precedence: tb376fc-usb-dbg-probe=1 (strictly RO, write32=nullptr, 0 MMIO writes)
//     always overrides tb376fc-usb-dbg=1.
//   - Enforces 36-bit DMA ceiling (anoc_1_qtb) and hard exclusion of both
//     disp_rdump_region [0xfc800000, 0xfd000000) and High-DRAM reserved top [0x9f4110000, 0xa00000000).
//   - Enforces SM8735 QSMMU-500 CB_FSR fault mask 0xC00001FEU (ignores permanent bit 10 FSR_FORMAT).
#ifndef TB376FC_USB_DEBUG_LOG_H
#define TB376FC_USB_DEBUG_LOG_H

#include <stddef.h>
#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#include "Tb376fcDwc3Usb.h"

#ifdef __cplusplus
extern "C" {
#endif

// ---------------------------------------------------------------------------
// Error / status codes
// ---------------------------------------------------------------------------
enum {
    TB376FC_USBDBG_OK = 0,
    TB376FC_USBDBG_ERR_ARG = -1,
    TB376FC_USBDBG_ERR_DISABLED = -2,
    TB376FC_USBDBG_ERR_STATE = -3,
    TB376FC_USBDBG_ERR_DMA_BOUNDS = -4,
    TB376FC_USBDBG_ERR_FULL = -5,
    TB376FC_USBDBG_ERR_EMPTY = -6,
    TB376FC_USBDBG_ERR_MALFORMED = -7,
    TB376FC_USBDBG_ERR_BAD_CRC = -8,
    TB376FC_USBDBG_ERR_TOO_SMALL = -9,
    TB376FC_USBDBG_ERR_SMMU_FAULT = -10,
    TB376FC_USBDBG_ERR_BUSY = -11,
    TB376FC_USBDBG_ERR_NOT_CONFIGURED = -12,
    TB376FC_USBDBG_ERR_READONLY = -13,
    TB376FC_USBDBG_ERR_MMIO = -14,
    TB376FC_USBDBG_ERR_NOMEM = -15
};

// ---------------------------------------------------------------------------
// Hardware Safety Constants (SM8735 / TB376FC Iron Laws)
// ---------------------------------------------------------------------------
#define TB376FC_USBDBG_SMMU_CB_FSR_FAULT_MASK  UINT32_C(0xC00001FE)
#define TB376FC_USBDBG_HIGH_DRAM_RESV_BEGIN    UINT64_C(0x9f4110000)
#define TB376FC_USBDBG_HIGH_DRAM_RESV_END      UINT64_C(0xa00000000)

// ---------------------------------------------------------------------------
// TDBG Wire Protocol v1 Constants (Bulk EP 0x82 IN / 0x02 OUT)
// ---------------------------------------------------------------------------
#define TB376FC_USBDBG_MAGIC                   UINT32_C(0x47424454)  // "TDBG" little-endian
#define TB376FC_USBDBG_PROTO_VERSION           UINT8_C(1)
#define TB376FC_USBDBG_HEADER_BYTES            UINT32_C(28)

// Default payload cap keeps header(28) + payload(480) = 508 bytes (< 512B USB2 HS MPS)
// so every Bulk IN debug frame naturally terminates as a short USB packet without ZLP.
#define TB376FC_USBDBG_DEFAULT_MAX_PAYLOAD     UINT32_C(480)
#define TB376FC_USBDBG_ABS_MAX_PAYLOAD         UINT32_C(4068)
#define TB376FC_USBDBG_MIN_RING_BYTES          UINT32_C(256)
#define TB376FC_USBDBG_DEFAULT_RING_BYTES      UINT32_C(65536)
#define TB376FC_USBDBG_DMA_BUF_BYTES           UINT32_C(512)

// Packet types: 0x01..0x7f = Device -> Host (EP 0x82 IN), 0x80..0xff = Host -> Device (EP 0x02 OUT)
enum {
    TB376FC_USBDBG_PKT_LOG_DATA = 0x01,
    TB376FC_USBDBG_PKT_HEARTBEAT = 0x02,
    TB376FC_USBDBG_PKT_CMD_REPLY = 0x03,
    TB376FC_USBDBG_PKT_PANIC_FLUSH = 0x04,
    TB376FC_USBDBG_PKT_DROP_NOTICE = 0x05,

    TB376FC_USBDBG_CMD_PING = 0x81,
    TB376FC_USBDBG_CMD_STATUS = 0x82,
    TB376FC_USBDBG_CMD_FLUSH = 0x83,
    TB376FC_USBDBG_CMD_SET_LEVEL = 0x84
};

#ifndef TB376FC_USBDBG_SWIPE_MAX_PROFILE
#define TB376FC_USBDBG_SWIPE_MAX_PROFILE       UINT8_C(15)
#endif
#ifndef TB376FC_USBDBG_CMD_PERF_CTRL
#define TB376FC_USBDBG_CMD_PERF_CTRL           UINT8_C(0x8E)
#endif
#ifndef TB376FC_USBDBG_CMD_PERF_PULL
#define TB376FC_USBDBG_CMD_PERF_PULL           UINT8_C(0x8F)
#endif
#ifndef TB376FC_USBDBG_PKT_PERF_DATA
#define TB376FC_USBDBG_PKT_PERF_DATA           UINT8_C(0x0B)
#endif

// Severity levels (syslog-compatible)
enum {
    TB376FC_USBDBG_LVL_EMERG = 0,
    TB376FC_USBDBG_LVL_ALERT = 1,
    TB376FC_USBDBG_LVL_CRIT = 2,
    TB376FC_USBDBG_LVL_ERR = 3,
    TB376FC_USBDBG_LVL_WARN = 4,
    TB376FC_USBDBG_LVL_NOTICE = 5,
    TB376FC_USBDBG_LVL_INFO = 6,
    TB376FC_USBDBG_LVL_DEBUG = 7
};

// Header flags
#define TB376FC_USBDBG_FLAG_TRUNCATED          UINT8_C(1u << 0)
#define TB376FC_USBDBG_FLAG_PANIC              UINT8_C(1u << 1)
#define TB376FC_USBDBG_FLAG_DROPPED_BEFORE     UINT8_C(1u << 2)
#define TB376FC_USBDBG_FLAG_REPLY_ERROR        UINT8_C(1u << 3)

// ---------------------------------------------------------------------------
// Shared Bulk Completion Router (coexists EP 0x01/0x81 NCM & EP 0x02/0x82 Debug)
// ---------------------------------------------------------------------------
typedef struct {
    Tb376fcDwc3BulkCompleteFn handlers[4];  // indexed by (phyEp - TB376FC_USB_PHY_EP_MUX_OUT)
    void *ctxs[4];
} Tb376fcUsbBulkRouter;

void tb376fcUsbBulkRouterInit(Tb376fcUsbBulkRouter *router);
int tb376fcUsbBulkRouterSetHandler(
    Tb376fcUsbBulkRouter *router,
    uint32_t phyEp,
    Tb376fcDwc3BulkCompleteFn fn,
    void *ctx);
int tb376fcUsbBulkRouterAttach(Tb376fcUsbBulkRouter *router, Tb376fcDwc3Engine *engine);
void tb376fcUsbBulkRouterDispatch(void *routerCtx, const Tb376fcDwc3BulkCompletion *comp);

// ---------------------------------------------------------------------------
// Decoded Wire Frame Header (28-byte little-endian on the wire)
// ---------------------------------------------------------------------------
typedef struct {
    uint32_t magic;
    uint8_t version;
    uint8_t type;
    uint8_t level;
    uint8_t flags;
    uint32_t seq;
    uint64_t timestamp;
    uint16_t payloadLen;
    uint16_t reserved;
    uint32_t crc32;
} Tb376fcUsbDbgFrameHeader;

// ---------------------------------------------------------------------------
// Lock-Free Kernel Ring Buffer
// ---------------------------------------------------------------------------
typedef struct {
    uint8_t *storage;
    uint32_t capacity;
    uint32_t mask;
    uint64_t writePos;
    uint64_t readPos;
    uint32_t writerClaim;
    uint64_t totalWritten;
    uint64_t totalRead;
    uint64_t droppedBytes;
    uint64_t droppedWrites;
    uint64_t contendedDrops;
    uint32_t wrapCount;
    uint32_t panicFlag;
    bool initialized;
} Tb376fcUsbDbgRing;

// ---------------------------------------------------------------------------
// Live USB Debuglog Session (Layered over DWC3 EP 0x02 OUT / 0x82 IN)
// ---------------------------------------------------------------------------
typedef uint64_t (*Tb376fcUsbDbgTimestampFn)(void *ctx);

typedef struct {
    Tb376fcUsbDbgRing ring;
    Tb376fcDwc3Engine *engine;
    Tb376fcUsbBulkRouter *router;

    uint8_t *txBufVirt;
    uint64_t txBufPhys;
    uint32_t txBufBytes;
    uint32_t maxPayloadBytes;
    uint32_t txPendingFrameBytes;

    uint8_t *rxBufVirt;
    uint64_t rxBufPhys;
    uint32_t rxBufBytes;

    Tb376fcUsbDbgTimestampFn getTimestamp;
    void *timestampCtx;

    bool initialized;
    bool attached;
    bool readOnlyMode;
    bool faulted;
    bool txInFlight;
    bool rxArmed;
    bool flushRequested;

    uint8_t minLogLevel;
    uint32_t nextTxSeq;
    uint32_t nextTxTag;
    uint32_t nextRxTag;
    uint64_t lastReportedDroppedBytes;

    bool pendingReplyValid;
    uint8_t pendingReplyType;
    uint8_t pendingReplyFlags;
    uint16_t pendingReplyLen;
    uint8_t pendingReplyBuf[256];

    uint64_t txFramesSent;
    uint64_t txBytesSent;
    uint64_t rxCmdsProcessed;
    uint64_t rxMalformed;
    uint32_t smmuFaultCount;
    uint32_t boundConfigGen;
} Tb376fcUsbDbgSession;

// ---------------------------------------------------------------------------
// Read-Only Probe Result
// ---------------------------------------------------------------------------
typedef struct {
    int status;
    Tb376fcDwc3ProbeResult dwc3;
    bool smmuCbFsrClean;
    bool debugEndpointsPresent;
    bool readyForActive;
} Tb376fcUsbDbgProbeResult;

// ---------------------------------------------------------------------------
// Core Pure C/C++ API (host-testable + arm64e XNU)
// ---------------------------------------------------------------------------
bool tb376fcUsbDbgValidateDmaRange(uint64_t physAddr, uint64_t bytes, uint64_t alignment);
uint32_t tb376fcUsbDbgCrc32Update(uint32_t crcInit, const uint8_t *data, size_t len);
uint32_t tb376fcUsbDbgCrc32(const uint8_t *data, size_t len);

// Lock-free ring buffer API
int tb376fcUsbDbgRingInit(Tb376fcUsbDbgRing *ring, uint8_t *storage, uint32_t capacity);
int tb376fcUsbDbgRingWrite(Tb376fcUsbDbgRing *ring, const uint8_t *data, uint32_t len);
uint32_t tb376fcUsbDbgRingPop(Tb376fcUsbDbgRing *ring, uint8_t *outBuf, uint32_t maxBytes);
uint32_t tb376fcUsbDbgRingUsed(const Tb376fcUsbDbgRing *ring);
uint32_t tb376fcUsbDbgRingFree(const Tb376fcUsbDbgRing *ring);
void tb376fcUsbDbgRingMarkPanic(Tb376fcUsbDbgRing *ring);

// Framed packetizer API
int tb376fcUsbDbgEncodeFrame(
    const Tb376fcUsbDbgFrameHeader *hdr,
    const uint8_t *payload,
    uint8_t *outBuf,
    uint32_t outCap,
    uint32_t *outFrameLen);
int tb376fcUsbDbgDecodeFrame(
    const uint8_t *inBuf,
    uint32_t inLen,
    Tb376fcUsbDbgFrameHeader *outHdr,
    const uint8_t **outPayload,
    uint32_t *outConsumed);

// Read-only hardware probe (strictly ZERO MMIO writes)
int tb376fcUsbDbgProbeReadOnly(const Tb376fcDwc3Ops *ops, Tb376fcUsbDbgProbeResult *out);

// Active Debuglog Session lifecycle
int tb376fcUsbDbgInit(
    Tb376fcUsbDbgSession *session,
    uint8_t *ringStorage,
    uint32_t ringCapacity,
    uint8_t *txBufVirt,
    uint64_t txBufPhys,
    uint32_t txBufBytes,
    uint8_t *rxBufVirt,
    uint64_t rxBufPhys,
    uint32_t rxBufBytes);
void tb376fcUsbDbgSetTimestampHook(
    Tb376fcUsbDbgSession *session,
    Tb376fcUsbDbgTimestampFn fn,
    void *ctx);
int tb376fcUsbDbgAttachEngine(
    Tb376fcUsbDbgSession *session,
    Tb376fcDwc3Engine *engine,
    Tb376fcUsbBulkRouter *router);
int tb376fcUsbDbgWrite(
    Tb376fcUsbDbgSession *session,
    uint8_t level,
    const char *data,
    uint32_t len);
int tb376fcUsbDbgPoll(Tb376fcUsbDbgSession *session);
void tb376fcUsbDbgOnBulkComplete(void *sessionCtx, const Tb376fcDwc3BulkCompletion *comp);
void tb376fcUsbDbgDetach(Tb376fcUsbDbgSession *session);

// ---------------------------------------------------------------------------
// XNU Boot-Arg Gated Entrypoints & Telemetry Globals
// Boot-args: tb376fc-usb-dbg-probe=1 (strictly RO, takes precedence)
//            tb376fc-usb-dbg=1       (active streaming, OFF by default)
// ---------------------------------------------------------------------------
extern volatile uint32_t tb376fc_usb_dbg_mode;
extern volatile int tb376fc_usb_dbg_status;
extern volatile uint64_t tb376fc_usb_dbg_tx_frames;
extern volatile uint64_t tb376fc_usb_dbg_rx_cmds;
extern volatile uint64_t tb376fc_usb_dbg_ring_written;
extern volatile uint64_t tb376fc_usb_dbg_ring_dropped;
extern volatile uint32_t tb376fc_usb_dbg_smmu_faults;

int tb376fc_usb_dbg_probe(void);
int tb376fc_usb_dbg_start(void);
int tb376fc_usb_dbg_bind_engine(Tb376fcDwc3Engine *engine, Tb376fcUsbBulkRouter *router);
int tb376fc_usb_dbg_write(uint8_t level, const char *data, uint32_t len);
int tb376fc_usb_dbg_poll(void);
int tb376fc_usb_dbg_stop(void);

#ifdef __cplusplus
}
#endif

#endif  // TB376FC_USB_DEBUG_LOG_H
